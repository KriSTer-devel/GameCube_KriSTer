// flipper_gx_tex.sv — 100% PL GameCube Flipper Fast Texture Unit (Phase 19 Wave 1 / S3)
// Supports ALL commercial Nintendo GameCube formats natively in PL RTL:
//   I4 (0), I8 (1), IA4 (2), IA8 (3), RGB565 (4), RGB5A3 (5), RGBA8 (6), CI4 (8), CI8 (9), CMPR/S3TC (14)!
// Phase 19 / S3 upgrades:
//   - 64 KB 2-Way Set-Associative, 256-Bit Wide BRAM Tile Cache (2 x 1024 x 256b = 16 RAMB36E2 + 2 RAMB36E2 tags)
//   - 20-bit invalidation epoch (zero wrap aliasing on BP_TEX_INVAL 0x66)
//   - Single 4-beat 64-bit ARLEN=3 (32B) HP2 burst tile fill (with single-word fallback when dma_burst_cap=0)
//   - Parallel 2x2 Bilinear sampling: 1-cycle 256-bit tile read -> 4x parallel format decode + 4-port TDP TLUT BRAM
//     -> 2-stage pipelined DSP48E2 4-tap blend (~5 cycles/bilinear hit vs 30-50 cycles!)
//   - Exact non-PoT REPEAT/MIRROR coordinate wrapping across all 4 bilinear taps
//   - Hardware Mipmap LOD selection (TX_SETMODE1 0x84..0x87 / 0xA4..0xA7 + TX_SETMODE0 min_filter & lodbias)
`timescale 1ns / 1ps

// 32 KB (1024 x 256-bit) Single-Way Full-Tile BRAM (8 x RAMB36E2 in 1024x32 mode)
module tex_cache_way_bram (
    input  logic         clk,
    input  logic         en,
    input  logic         we,
    input  logic [9:0]   addr,   // 1024 tiles x 32B (256-bit) = 32 KB
    input  logic [255:0] wdata,
    output logic [255:0] rdata
);
    (* ram_style = "block" *) logic [255:0] mem [0:1023];
    always_ff @(posedge clk) begin
        if (en) begin
            if (we) mem[addr] <= wdata;
            rdata <= mem[addr];
        end
    end
endmodule

// 1024 x 32-bit Tag BRAM per way (1 x RAMB36E2): {valid[31], epoch[30:11], tag[10:1], 1'b0}
module tex_tag_way_bram (
    input  logic        clk,
    input  logic        en,
    input  logic        we,
    input  logic [9:0]  addr,
    input  logic [31:0] wdata,
    output logic [31:0] rdata
);
    (* ram_style = "block" *) logic [31:0] mem [0:1023];
    always_ff @(posedge clk) begin
        if (en) begin
            if (we) mem[addr] <= wdata;
            rdata <= mem[addr];
        end
    end
endmodule

// 16 KB (8192 x 16-bit) True Dual-Port TLUT BRAM (4 x RAMB36E2 — TEX-1 Port-A mux fixes 2x duplication!)
module tex_tlut_dp_bram (
    input  logic        clk,
    input  logic        we,
    input  logic [12:0] waddr,
    input  logic [15:0] wdata,
    input  logic        en_a,
    input  logic [12:0] addr_a,
    output logic [15:0] rdata_a,
    input  logic        en_b,
    input  logic [12:0] addr_b,
    output logic [15:0] rdata_b
);
    (* ram_style = "block" *) logic [15:0] mem [0:8191];
    wire [12:0] pa = we ? waddr : addr_a;
    always_ff @(posedge clk) begin
        if (we || en_a) begin
            if (we) mem[pa] <= wdata;
            rdata_a <= mem[pa];
        end
    end
    always_ff @(posedge clk) begin
        if (en_b)
            rdata_b <= mem[addr_b];
    end
endmodule

// 1024 x 1-bit Synchronous PLRU BRAM (1 x RAMB18E2 — TEX-4 replaces 1,024 FFs + 1024:1 mux!)
module tex_lru_bram (
    input  logic       clk,
    input  logic       we,
    input  logic [9:0] waddr,
    input  logic       wdata,
    input  logic       ren,
    input  logic [9:0] raddr,
    output logic       rdata
);
    (* ram_style = "block" *) logic mem [0:1023];
    initial begin
        for (int k = 0; k < 1024; k = k + 1) mem[k] = 1'b0;
    end
    always_ff @(posedge clk) begin
        if (we)  mem[waddr] <= wdata;
        if (ren) rdata      <= mem[raddr];
    end
endmodule

// GX-P2: 128x25 SDP BRAM (1x RAMB18E2) for Precomputed 8x11 Mipmap Byte Offsets
module tex_mip_lut_bram (
    input  logic        clk,
    input  logic        we,
    input  logic [6:0]  waddr,
    input  logic [24:0] wdata,
    input  logic        ren,
    input  logic [6:0]  raddr,
    output logic [24:0] rdata
);
    (* ram_style = "block" *) logic [24:0] mem [0:127];
    always_ff @(posedge clk) begin
        if (we)  mem[waddr] <= wdata;
        if (ren) rdata      <= mem[raddr];
    end
endmodule

module flipper_gx_tex (
    input  logic        clk,
    input  logic        rst_n,

    // BP Register Write Bus
    input  logic        bp_we,
    input  logic [7:0]  bp_reg,
    input  logic [23:0] bp_val,

    // Texel Fetch Request (from flipper_gx_tev, Q20.4 sub-texel coordinates!)
    input  logic        req_valid,
    input  logic [2:0]  req_map,
    input  logic signed [23:0] req_u, // Signed Q20.4 texel coord ([23:4]=int, [3:0]=frac)
    input  logic signed [23:0] req_v,
    input  logic [3:0]  req_lod = 4'd0, // Coarse integer mipmap LOD estimate [0..10]
    output logic        resp_valid,
    output logic [7:0]  resp_r, resp_g, resp_b, resp_a,
    output logic        tex_busy,
    output logic        req_ready,

    // All 8 TexMap dimensions (for UV -> texel scaling in XF)
    output logic [7:0][10:0] map_width,
    output logic [7:0][10:0] map_height,

    // MEM1 DMA Read Port (arbitrated into flipper_mi Master 2 / HP2 with ARLEN=3 32B burst support!)
    output logic        dma_req,
    output logic        dma_burst,
    output logic [24:0] dma_addr,
    input  logic        dma_ready,
    input  logic [31:0] dma_rdata,
    input  logic        dma_burst_cap   = 1'b0,
    input  logic [63:0] dma_rdata64     = 64'd0,
    input  logic        dma_burst_valid = 1'b0,
    input  logic [1:0]  dma_burst_idx   = 2'd0,
    output logic [4:0]  dbg_tex_st
);

    // -------------------------------------------------------------------------
    // BP Texture Map Registers (Maps 0..7)
    // -------------------------------------------------------------------------
    logic [23:0] tx_mode0  [0:7]; // 0x80..0x83, 0xA0..0xA3 (wrap_s=[1:0], wrap_t=[3:2], mag=[4], min=[7:5], lodbias=[16:9])
    logic [23:0] tx_mode1  [0:7]; // 0x84..0x87, 0xA4..0xA7 (min_lod=[7:0], max_lod=[15:8], Q4.4)
    logic [23:0] tx_image0 [0:7]; // 0x88..0x8B, 0xA8..0xAB (w-1=[9:0], h-1=[19:10], fmt=[23:20])
    logic [23:0] tx_image3 [0:7]; // 0x94..0x97, 0xB4..0xB7 (base >> 5)
    logic [23:0] tx_tlut   [0:7]; // 0x98..0x9B, 0xB8..0xBB (tmem_off=[9:0], tlut_fmt=[11:10])
    logic [23:0] bp_tlut_addr;    // 0x64 (RAM addr >> 5)

    genvar gm;
    generate
        for (gm = 0; gm < 8; gm = gm + 1) begin : gen_map_dims
            assign map_width[gm]  = {1'b0, tx_image0[gm][9:0]}   + 11'd1;
            assign map_height[gm] = {1'b0, tx_image0[gm][19:10]} + 11'd1;
        end
    endgenerate

    // 20-bit invalidation epoch (instant 1-cycle cache flush on BP_TEX_INVAL, zero wrap aliasing!)
    logic [19:0] cache_epoch;

    // 2-Way Set-Associative PLRU replacement bit in 1 x RAMB18E2 (TEX-4)
    logic        lru_we, lru_wdata, lru_ren, lru_rdata;
    logic [9:0]  lru_waddr, lru_raddr;

    tex_lru_bram u_lru_bram (
        .clk(clk), .we(lru_we), .waddr(lru_waddr), .wdata(lru_wdata),
        .ren(lru_ren), .raddr(lru_raddr), .rdata(lru_rdata)
    );

    // Pending TLUT load command & Pending Texel Request
    logic        tlut_load_pend;
    logic        req_pend;
    logic [2:0]  req_pend_map;
    logic signed [23:0] req_pend_u, req_pend_v;
    logic [3:0]  req_pend_lod;
    logic [12:0] tlut_dst_idx;
    logic [12:0] tlut_words_rem;
    logic [24:0] tlut_src_addr;

    // -------------------------------------------------------------------------
    // 64 KB 2-Way 256-Bit Cache BRAMs + Tag BRAMs + 4-Port TDP TLUT BRAMs
    // -------------------------------------------------------------------------
    logic         tc0_en, tc0_we, tc1_en, tc1_we;
    logic [9:0]   tc_addr;
    logic [255:0] tc_wdata, tc0_rdata, tc1_rdata;

    tex_cache_way_bram u_tc0 (
        .clk(clk), .en(tc0_en), .we(tc0_we), .addr(tc_addr), .wdata(tc_wdata), .rdata(tc0_rdata)
    );
    tex_cache_way_bram u_tc1 (
        .clk(clk), .en(tc1_en), .we(tc1_we), .addr(tc_addr), .wdata(tc_wdata), .rdata(tc1_rdata)
    );

    logic        tt0_en, tt0_we, tt1_en, tt1_we;
    logic [9:0]  tt_addr;
    logic [31:0] tt_wdata, tt0_rdata, tt1_rdata;

    tex_tag_way_bram u_tt0 (
        .clk(clk), .en(tt0_en), .we(tt0_we), .addr(tt_addr), .wdata(tt_wdata), .rdata(tt0_rdata)
    );
    tex_tag_way_bram u_tt1 (
        .clk(clk), .en(tt1_en), .we(tt1_we), .addr(tt_addr), .wdata(tt_wdata), .rdata(tt1_rdata)
    );

    logic        tl_we, tl_rd_en;
    logic [12:0] tl_waddr;
    logic [15:0] tl_wdata;
    logic [12:0] tl_raddr0, tl_raddr1;
    logic [15:0] tl_rdata0, tl_rdata1;

    // TEX-1 + TEX-2: Single 4x RAMB36E2 True Dual-Port TLUT BRAM (reclaims 12.0 RAMB36E2 total!)
    tex_tlut_dp_bram u_tl01 (
        .clk(clk), .we(tl_we), .waddr(tl_waddr), .wdata(tl_wdata),
        .en_a(tl_rd_en), .addr_a(tl_raddr0), .rdata_a(tl_rdata0),
        .en_b(tl_rd_en), .addr_b(tl_raddr1), .rdata_b(tl_rdata1)
    );

    // -------------------------------------------------------------------------
    // Color & Tile Decode Helpers (4-way parallelizable, pure combinational)
    // -------------------------------------------------------------------------
    function automatic logic [23:0] rgb565_to_888(input logic [15:0] w);
        rgb565_to_888 = {w[15:11], w[15:13], w[10:5], w[10:9], w[4:0], w[4:2]};
    endfunction

    function automatic logic [31:0] decode_rgb5a3(input logic [15:0] w);
        if (w[15])
            decode_rgb5a3 = {w[14:10], w[14:12], w[9:5], w[9:7], w[4:0], w[4:2], 8'hFF};
        else
            decode_rgb5a3 = {w[11:8], w[11:8], w[7:4], w[7:4], w[3:0], w[3:0], w[14:12], w[14:12], w[14:13]};
    endfunction

    function automatic logic [31:0] decode_tlut_entry(input logic [1:0] tfmt, input logic [15:0] w);
        case (tfmt)
            2'd0:    decode_tlut_entry = {w[7:0], w[7:0], w[7:0], w[15:8]}; // IA8
            2'd1:    decode_tlut_entry = {rgb565_to_888(w), 8'hFF};          // RGB565
            default: decode_tlut_entry = decode_rgb5a3(w);                  // RGB5A3
        endcase
    endfunction

    // Extract 1 decoded RGBA32 texel (or {24'd0, ci8} for CI4/CI8; or {ar16, gb16} halfword for RGBA8) from a 256-bit tile
    function automatic logic [31:0] decode_tap_from_tile(
        input logic [255:0] tile,
        input logic [3:0]   fmt,
        input logic [2:0]   bx,
        input logic [2:0]   by
    );
        logic [2:0]  widx;
        logic [1:0]  sub_blk;
        logic [31:0] w, w0, w1;
        logic [7:0]  b_sel;
        logic [3:0]  nib;
        logic [15:0] h_sel, cmpr_c0, cmpr_c1;
        logic [23:0] rgb0, rgb1, rgb_out;
        logic [1:0]  cmpr_idx;
        logic [7:0]  cmpr_a;
        begin
            case (fmt)
                4'h0: begin // I4 (8x8, 32B)
                    w     = tile[{by, 5'd0} +: 32];
                    b_sel = 8'(w >> ((3 - bx[2:1]) * 8));
                    nib   = bx[0] ? b_sel[3:0] : b_sel[7:4];
                    decode_tap_from_tile = {nib, nib, nib, nib, nib, nib, nib, nib};
                end
                4'h1: begin // I8 (8x4, 32B)
                    widx  = {by[1:0], bx[2]};
                    w     = tile[{widx, 5'd0} +: 32];
                    b_sel = 8'(w >> ((3 - bx[1:0]) * 8));
                    decode_tap_from_tile = {b_sel, b_sel, b_sel, b_sel};
                end
                4'h2: begin // IA4 (8x4, 32B)
                    widx  = {by[1:0], bx[2]};
                    w     = tile[{widx, 5'd0} +: 32];
                    b_sel = 8'(w >> ((3 - bx[1:0]) * 8));
                    decode_tap_from_tile = {b_sel[3:0], b_sel[3:0], b_sel[3:0], b_sel[3:0],
                                            b_sel[3:0], b_sel[3:0], b_sel[7:4], b_sel[7:4]};
                end
                4'h3: begin // IA8 (4x4, 32B)
                    widx  = {by[1:0], bx[1]};
                    w     = tile[{widx, 5'd0} +: 32];
                    h_sel = bx[0] ? w[15:0] : w[31:16];
                    decode_tap_from_tile = {h_sel[7:0], h_sel[7:0], h_sel[7:0], h_sel[15:8]};
                end
                4'h4: begin // RGB565 (4x4, 32B)
                    widx  = {by[1:0], bx[1]};
                    w     = tile[{widx, 5'd0} +: 32];
                    h_sel = bx[0] ? w[15:0] : w[31:16];
                    decode_tap_from_tile = {rgb565_to_888(h_sel), 8'hFF};
                end
                4'h5: begin // RGB5A3 (4x4, 32B)
                    widx  = {by[1:0], bx[1]};
                    w     = tile[{widx, 5'd0} +: 32];
                    h_sel = bx[0] ? w[15:0] : w[31:16];
                    decode_tap_from_tile = decode_rgb5a3(h_sel);
                end
                4'h6: begin // RGBA8 (4x4, 64B = 32B AR + 32B GB): return {16'd0, h_sel}
                    widx  = {by[1:0], bx[1]};
                    w     = tile[{widx, 5'd0} +: 32];
                    h_sel = bx[0] ? w[15:0] : w[31:16];
                    decode_tap_from_tile = {16'd0, h_sel};
                end
                4'h8: begin // CI4 (8x8, 32B): return {24'd0, 4'd0, nib}
                    w     = tile[{by, 5'd0} +: 32];
                    b_sel = 8'(w >> ((3 - bx[2:1]) * 8));
                    nib   = bx[0] ? b_sel[3:0] : b_sel[7:4];
                    decode_tap_from_tile = {28'd0, nib};
                end
                4'h9: begin // CI8 (8x4, 32B): return {24'd0, byte}
                    widx  = {by[1:0], bx[2]};
                    w     = tile[{widx, 5'd0} +: 32];
                    b_sel = 8'(w >> ((3 - bx[1:0]) * 8));
                    decode_tap_from_tile = {24'd0, b_sel};
                end
                4'hE: begin // CMPR/S3TC (8x8, 32B = 4x 4x4 sub-blocks, both words in 1 tile!)
                    sub_blk  = {by[2], bx[2]};
                    w0       = tile[{sub_blk, 1'b0, 5'd0} +: 32];
                    w1       = tile[{sub_blk, 1'b1, 5'd0} +: 32];
                    cmpr_c0  = w0[31:16];
                    cmpr_c1  = w0[15:0];
                    b_sel    = 8'(w1 >> ((3 - by[1:0]) * 8));
                    cmpr_idx = 2'(b_sel >> ((3 - bx[1:0]) * 2));
                    rgb0     = rgb565_to_888(cmpr_c0);
                    rgb1     = rgb565_to_888(cmpr_c1);
                    cmpr_a   = 8'hFF;
                    if (cmpr_c0 > cmpr_c1) begin
                        case (cmpr_idx)
                            2'd0: rgb_out = rgb0;
                            2'd1: rgb_out = rgb1;
                            2'd2: rgb_out = {
                                8'((12'd5 * rgb0[23:16] + 12'd3 * rgb1[23:16]) >> 3),
                                8'((12'd5 * rgb0[15:8]  + 12'd3 * rgb1[15:8])  >> 3),
                                8'((12'd5 * rgb0[7:0]   + 12'd3 * rgb1[7:0])   >> 3)
                            };
                            2'd3: rgb_out = {
                                8'((12'd3 * rgb0[23:16] + 12'd5 * rgb1[23:16]) >> 3),
                                8'((12'd3 * rgb0[15:8]  + 12'd5 * rgb1[15:8])  >> 3),
                                8'((12'd3 * rgb0[7:0]   + 12'd5 * rgb1[7:0])   >> 3)
                            };
                        endcase
                    end else begin
                        case (cmpr_idx)
                            2'd0: rgb_out = rgb0;
                            2'd1: rgb_out = rgb1;
                            2'd2: rgb_out = {
                                8'((9'(rgb0[23:16]) + 9'(rgb1[23:16])) >> 1),
                                8'((9'(rgb0[15:8])  + 9'(rgb1[15:8]))  >> 1),
                                8'((9'(rgb0[7:0])   + 9'(rgb1[7:0]))   >> 1)
                            };
                            2'd3: begin
                                rgb_out = {
                                    8'((9'(rgb0[23:16]) + 9'(rgb1[23:16])) >> 1),
                                    8'((9'(rgb0[15:8])  + 9'(rgb1[15:8]))  >> 1),
                                    8'((9'(rgb0[7:0])   + 9'(rgb1[7:0]))   >> 1)
                                };
                                cmpr_a = 8'h00;
                            end
                        endcase
                    end
                    decode_tap_from_tile = {rgb_out, cmpr_a};
                end
                default: decode_tap_from_tile = 32'hFFFF_FFFF;
            endcase
        end
    endfunction

    // Check if non-PoT REPEAT/MIRROR coordinate lies outside fast range [-dim, 2*dim)
    function automatic logic needs_wrap_fold(
        input logic signed [19:0] c,
        input logic [10:0]        dim,
        input logic [1:0]         mode
    );
        logic is_pot;
        logic signed [19:0] dim_s, dim2_s;
        begin
            is_pot = ((dim & (dim - 11'd1)) == 11'd0);
            dim_s  = $signed({9'd0, dim});
            dim2_s = $signed({8'd0, dim, 1'b0});
            needs_wrap_fold = (mode != 2'd0) && !is_pot && ((c < -dim_s) || (c >= dim2_s));
        end
    endfunction

    // UV Wrap Helper (0: CLAMP, 1: REPEAT, 2: MIRROR) — exact for both PoT and non-PoT textures!
    function automatic logic [9:0] wrap_coord(
        input logic signed [19:0] c,
        input logic [10:0]        dim,
        input logic [1:0]         mode
    );
        logic [10:0] mask, rem;
        logic        is_pot;
        logic        is_neg, is_ge;
        logic [10:0] c_lo, add_v, sub_v, mir_neg, mir_hi;
        begin
            mask    = dim - 11'd1;
            is_pot  = ((dim & mask) == 11'd0);
            is_neg  = c[19];
            is_ge   = (!is_neg) && (c[18:0] >= {8'd0, dim});
            c_lo    = c[10:0];
            add_v   = c_lo + dim;
            sub_v   = c_lo - dim;
            mir_neg = ~c_lo;
            mir_hi  = {dim[9:0], 1'b0} + (~c_lo);
            if (mode == 2'd0) begin
                if (is_neg)      wrap_coord = 10'd0;
                else if (is_ge)  wrap_coord = mask[9:0];
                else             wrap_coord = c_lo[9:0];
            end else if (is_pot) begin
                if (mode == 2'd2) begin
                    rem = c_lo & mask;
                    if ((c_lo & dim) != 11'd0)
                        wrap_coord = mask[9:0] - rem[9:0];
                    else
                        wrap_coord = rem[9:0];
                end else begin
                    wrap_coord = c_lo[9:0] & mask[9:0];
                end
            end else if (mode == 2'd2) begin
                if (is_neg)      wrap_coord = mir_neg[9:0];
                else if (is_ge)  wrap_coord = mir_hi[9:0];
                else             wrap_coord = c_lo[9:0];
            end else begin
                if (is_neg)      wrap_coord = add_v[9:0];
                else if (is_ge)  wrap_coord = sub_v[9:0];
                else             wrap_coord = c_lo[9:0];
            end
        end
    endfunction

    // Byte-swap 64-bit little-endian AXI beat into {BE_word1, BE_word0}
    function automatic logic [63:0] bswap_beat64(input logic [63:0] d);
        bswap_beat64 = {
            d[39:32], d[47:40], d[55:48], d[63:56],
            d[7:0],   d[15:8],  d[23:16], d[31:24]
        };
    endfunction


    // -------------------------------------------------------------------------
    // GX-P2: Background Precomputed 8x11 Mipmap Byte-Offset Table (RAMB18E2 SDP)
    // Eliminates Batch 6 #6/#8 timing paths and all runtime TS_MIP_OFF bubbles!
    // -------------------------------------------------------------------------
    logic        mip_lut_we;
    logic [6:0]  mip_lut_waddr;
    logic [24:0] mip_lut_wdata;
    logic        mip_lut_ren;
    logic [6:0]  mip_lut_raddr;
    logic [24:0] mip_lut_rdata;

    tex_mip_lut_bram u_mip_lut (
        .clk   (clk),
        .we    (mip_lut_we),
        .waddr (mip_lut_waddr),
        .wdata (mip_lut_wdata),
        .ren   (mip_lut_ren),
        .raddr (mip_lut_raddr),
        .rdata (mip_lut_rdata)
    );

    logic [7:0]  mip_dirty;
    logic        mip_active;
    logic        mip_phase; // 0: DSP multiply mtx*mty, 1: write LUT & accumulate
    logic [2:0]  mip_m;
    logic [3:0]  mip_lvl;
    logic [24:0] mip_acc;
    (* use_dsp = "yes" *) logic [21:0] mip_prod;

    logic [10:0] mip_w0_c, mip_h0_c, mip_mw_c, mip_mh_c, mip_mtx_c, mip_mty_c;
    logic [3:0]  mip_fmt_c;
    always_comb begin
        mip_w0_c  = {1'b0, tx_image0[mip_m][9:0]}   + 11'd1;
        mip_h0_c  = {1'b0, tx_image0[mip_m][19:10]} + 11'd1;
        mip_fmt_c = tx_image0[mip_m][23:20];
        mip_mw_c  = mip_w0_c >> mip_lvl; if (mip_mw_c == 11'd0) mip_mw_c = 11'd1;
        mip_mh_c  = mip_h0_c >> mip_lvl; if (mip_mh_c == 11'd0) mip_mh_c = 11'd1;
        case (mip_fmt_c)
            4'h0, 4'h8, 4'hE: begin mip_mtx_c = (mip_mw_c + 11'd7) >> 3; mip_mty_c = (mip_mh_c + 11'd7) >> 3; end
            4'h1, 4'h2, 4'h9: begin mip_mtx_c = (mip_mw_c + 11'd7) >> 3; mip_mty_c = (mip_mh_c + 11'd3) >> 2; end
            default:          begin mip_mtx_c = (mip_mw_c + 11'd3) >> 2; mip_mty_c = (mip_mh_c + 11'd3) >> 2; end
        endcase
        mip_lut_we    = mip_active && mip_phase;
        mip_lut_waddr = {mip_m, mip_lvl};
        mip_lut_wdata = mip_acc;
    end

    // Reset-free DSP48E2 for background mip offset multiply (0 DPIR-2!)
    always_ff @(posedge clk) begin
        if (mip_active && !mip_phase)
            mip_prod <= {11'd0, mip_mtx_c} * {11'd0, mip_mty_c};
    end

    // -------------------------------------------------------------------------
    // GX-P2: 7-Stage II=1 Streaming Texture Pipeline + Stall-and-Replay Slow Path
    //   Ingress -> T0 (LOD/Half-Texel + mip_lut rd)
    //           -> T1 (PoT Wrap + DSP48E2 row0/row1) [non-PoT fold stalls here]
    //           -> T2 (Tile PA + BRAM Cache/Tag/LRU rd)
    //           -> T3 (Tag Check + Way Select) [miss / cross-tile / RGBA8 / CI stalls here]
    //           -> T4 (4-Tap Parallel Decode)
    //           -> T5 (16x Reset-Free DSP48E2 Bilinear Multiply)
    //           -> T6 (4-Tap Sum + Round -> resp_valid)
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        SLOW_IDLE,
        SLOW_NEXT_TILE,
        SLOW_TAG_CHK,
        SLOW_DECODE,
        SLOW_FILL_WAIT,
        SLOW_FILL_DECODE,
        SLOW_TLUT_RD,
        SLOW_TLUT_CAP,
        SLOW_EMIT,
        SLOW_TLUT_DMA_REQ,
        SLOW_TLUT_DMA_W0,
        SLOW_TLUT_DMA_W1
    } slow_st_t;

    (* MAX_FANOUT = 128 *) slow_st_t slow_st;

    // Pipeline stage valid bits (async reset)
    logic t0_v, t1_v, t2_v, t3_v, t4_v, t5_v;
    logic fold_active;

    // T0 registers (LOD, dims, bilinear coords)
    logic [2:0]         t0_map;
    logic [3:0]         t0_fmt, t0_lod;
    logic [10:0]        t0_tw, t0_th;
    logic               t0_b_en;
    logic signed [19:0] t0_b_u0, t0_b_v0;
    logic [3:0]         t0_b_fu, t0_b_fv;

    // Non-PoT wrap fold state (stalls T0->T1 only on rare non-PoT out-of-range coords)
    logic [3:0]         fold_done;
    logic [9:0]         fold_res [0:3];
    logic [1:0]         fold_which;
    logic               fold_neg, fold_mirror;
    logic [10:0]        fold_dim;
    logic [11:0]        fold_period;
    logic [19:0]        fold_rem;
    logic [4:0]         fold_sh;

    // T1 registers (wrapped tile coords, DSP row multiply, weights)
    logic [2:0]         t1_map;
    logic [3:0]         t1_fmt;
    logic               t1_b_en, t1_same_tx, t1_same_ty;
    logic [7:0]         t1_tx0, t1_tx1;
    logic [24:0]        t1_base_pa;
    logic [2:0]         t1_bx [0:3];
    logic [2:0]         t1_by [0:3];
    logic [8:0]         t1_bw [0:3];
    (* use_dsp = "yes" *) logic [18:0] t1_row0, t1_row1;

    // T2 registers (tile PAs + metadata while BRAM read is in flight)
    logic [2:0]         t2_map;
    logic [3:0]         t2_fmt;
    logic               t2_b_en, t2_same_tx, t2_same_ty;
    logic [24:0]        t2_pa00, t2_pa10, t2_pa01, t2_pa11;
    logic [2:0]         t2_bx [0:3];
    logic [2:0]         t2_by [0:3];
    logic [8:0]         t2_bw [0:3];

    // T3 registers (fast-path hit tile ready for 4-tap decode)
    logic [3:0]         t3_fmt;
    logic [255:0]       t3_tile;
    logic [2:0]         t3_bx [0:3];
    logic [2:0]         t3_by [0:3];
    logic [8:0]         t3_bw [0:3];

    // T4 registers (4 decoded RGBA taps ready for DSP bilinear multiply)
    logic [7:0]         t4_r [0:3];
    logic [7:0]         t4_g [0:3];
    logic [7:0]         t4_b [0:3];
    logic [7:0]         t4_a [0:3];
    logic [8:0]         t4_bw [0:3];

    // T5 registers (16x reset-free DSP48E2 bilinear products, 0 DPIR-2!)
    (* use_dsp = "yes" *) logic [15:0] bp_r0, bp_r1, bp_r2, bp_r3;
    (* use_dsp = "yes" *) logic [15:0] bp_g0, bp_g1, bp_g2, bp_g3;
    (* use_dsp = "yes" *) logic [15:0] bp_b0, bp_b1, bp_b2, bp_b3;
    (* use_dsp = "yes" *) logic [15:0] bp_a0, bp_a1, bp_a2, bp_a3;

    // Slow-path working state (cache miss / cross-tile / RGBA8 / CI4 / CI8 / TLUT DMA)
    logic [2:0]         s_map;
    logic [3:0]         s_fmt;
    logic               s_b_en;
    logic [2:0]         s_bx [0:3];
    logic [2:0]         s_by [0:3];
    logic [8:0]         s_bw [0:3];
    logic [7:0]         s_tap_r [0:3];
    logic [7:0]         s_tap_g [0:3];
    logic [7:0]         s_tap_b [0:3];
    logic [7:0]         s_tap_a [0:3];
    logic [7:0]         s_ci    [0:3];
    logic [24:0]        s_pa_list   [0:3];
    logic [3:0]         s_mask_list [0:3];
    logic [1:0]         s_pass_cnt, s_pass_idx;
    logic [24:0]        s_cur_pa;
    logic [3:0]         s_cur_mask;
    logic               s_rgba8_pass2;
    logic               s_dec_hi;
    logic [255:0]       s_tile_r;
    logic               fill_way;
    logic [2:0]         fill_word;
    logic [255:0]       fill_buf;
    logic [31:0]        tlut_word_lat;

    // -------------------------------------------------------------------------
    // Combinational Logic: Ingress LOD, T0 Wrap, T1 Tile PA, T2 Tag Check, Shared 4-Tap Decode
    // -------------------------------------------------------------------------
    logic [2:0]         in_map_c;
    logic signed [23:0] in_u_c, in_v_c, in_umip_c, in_vmip_c, in_uadj_c, in_vadj_c;
    logic [3:0]         in_lod_c, in_sel_lod_c;
    logic               in_mip_en_c, in_bilin_c, in_mip_block_c;
    logic signed [9:0]  in_bias_q4_c, in_sum_q4_c, in_clamp_q4_c;
    logic [10:0]        in_w0_c, in_h0_c, in_wl_c, in_hl_c;

    always_comb begin
        in_map_c = req_pend ? req_pend_map : req_map;
        in_u_c   = req_pend ? req_pend_u   : req_u;
        in_v_c   = req_pend ? req_pend_v   : req_v;
        in_lod_c = req_pend ? req_pend_lod : req_lod;

        in_mip_en_c = (tx_mode0[in_map_c][6:5] != 2'b00) && (tx_mode1[in_map_c][15:0] != 16'd0);
        if (in_mip_en_c) begin
            in_bias_q4_c = {{3{tx_mode0[in_map_c][16]}}, tx_mode0[in_map_c][16:10]};
            in_sum_q4_c  = $signed({2'b00, in_lod_c, 4'd0}) + in_bias_q4_c;
            if (in_sum_q4_c < $signed({2'b00, tx_mode1[in_map_c][7:0]}))
                in_clamp_q4_c = $signed({2'b00, tx_mode1[in_map_c][7:0]});
            else if (in_sum_q4_c > $signed({2'b00, tx_mode1[in_map_c][15:8]}))
                in_clamp_q4_c = $signed({2'b00, tx_mode1[in_map_c][15:8]});
            else
                in_clamp_q4_c = in_sum_q4_c;
            in_sel_lod_c = (in_clamp_q4_c <= 10'sd0) ? 4'd0 :
                           (((in_clamp_q4_c + 10'sd8) >>> 4) > 10'sd10) ? 4'd10 :
                           4'((in_clamp_q4_c + 10'sd8) >>> 4);
        end else begin
            in_bias_q4_c  = 10'sd0;
            in_sum_q4_c   = 10'sd0;
            in_clamp_q4_c = 10'sd0;
            in_sel_lod_c  = 4'd0;
        end

        in_mip_block_c = (in_sel_lod_c != 4'd0) && mip_dirty[in_map_c];

        in_w0_c = {1'b0, tx_image0[in_map_c][9:0]}   + 11'd1;
        in_h0_c = {1'b0, tx_image0[in_map_c][19:10]} + 11'd1;
        in_wl_c = in_w0_c >> in_sel_lod_c; if (in_wl_c == 11'd0) in_wl_c = 11'd1;
        in_hl_c = in_h0_c >> in_sel_lod_c; if (in_hl_c == 11'd0) in_hl_c = 11'd1;

        in_umip_c  = in_u_c >>> in_sel_lod_c;
        in_vmip_c  = in_v_c >>> in_sel_lod_c;
        in_bilin_c = tx_mode0[in_map_c][4] || tx_mode0[in_map_c][7];
        in_uadj_c  = in_umip_c - 24'sd8;
        in_vadj_c  = in_vmip_c - 24'sd8;
    end

    // T0 -> T1 combinational wrap
    logic signed [19:0] u1_raw_c, v1_raw_c;
    logic               need_fold_u0, need_fold_u1, need_fold_v0, need_fold_v1, any_fold;
    logic [9:0]         wu0_c, wu1_c, wv0_c, wv1_c;
    logic [7:0]         tx0_c, tx1_c, ty0_c, ty1_c;
    logic [2:0]         bx0_c, bx1_c, by0_c, by1_c;
    logic [10:0]        tiles_x_c;
    logic [24:0]        t0_mip_off_c, base_mip_pa_c;
    logic               same_tx_c, same_ty_c;

    // T1 -> T2 combinational tile PA
    logic [24:0]        pa_00_c, pa_10_c, pa_01_c, pa_11_c;

    always_comb begin
        u1_raw_c     = t0_b_u0 + 20'sd1;
        v1_raw_c     = t0_b_v0 + 20'sd1;
        need_fold_u0 = !fold_done[0] && needs_wrap_fold(t0_b_u0,  t0_tw, tx_mode0[t0_map][1:0]);
        need_fold_u1 = t0_b_en && !fold_done[1] && needs_wrap_fold(u1_raw_c, t0_tw, tx_mode0[t0_map][1:0]);
        need_fold_v0 = !fold_done[2] && needs_wrap_fold(t0_b_v0,  t0_th, tx_mode0[t0_map][3:2]);
        need_fold_v1 = t0_b_en && !fold_done[3] && needs_wrap_fold(v1_raw_c, t0_th, tx_mode0[t0_map][3:2]);
        any_fold     = need_fold_u0 || need_fold_u1 || need_fold_v0 || need_fold_v1;

        wu0_c = fold_done[0] ? fold_res[0] : wrap_coord(t0_b_u0,  t0_tw, tx_mode0[t0_map][1:0]);
        wu1_c = t0_b_en ? (fold_done[1] ? fold_res[1] : wrap_coord(u1_raw_c, t0_tw, tx_mode0[t0_map][1:0])) : wu0_c;
        wv0_c = fold_done[2] ? fold_res[2] : wrap_coord(t0_b_v0,  t0_th, tx_mode0[t0_map][3:2]);
        wv1_c = t0_b_en ? (fold_done[3] ? fold_res[3] : wrap_coord(v1_raw_c, t0_th, tx_mode0[t0_map][3:2])) : wv0_c;

        t0_mip_off_c  = (t0_lod == 4'd0) ? 25'd0 : mip_lut_rdata;
        base_mip_pa_c = {tx_image3[t0_map][19:0], 5'b00000} + t0_mip_off_c;

        case (t0_fmt)
            4'h0, 4'h8, 4'hE: begin
                tiles_x_c = (t0_tw + 11'd7) >> 3;
                tx0_c = {1'b0, wu0_c[9:3]}; tx1_c = {1'b0, wu1_c[9:3]};
                ty0_c = {1'b0, wv0_c[9:3]}; ty1_c = {1'b0, wv1_c[9:3]};
                bx0_c = wu0_c[2:0]; bx1_c = wu1_c[2:0];
                by0_c = wv0_c[2:0]; by1_c = wv1_c[2:0];
            end
            4'h1, 4'h2, 4'h9: begin
                tiles_x_c = (t0_tw + 11'd7) >> 3;
                tx0_c = {1'b0, wu0_c[9:3]}; tx1_c = {1'b0, wu1_c[9:3]};
                ty0_c = wv0_c[9:2]; ty1_c = wv1_c[9:2];
                bx0_c = wu0_c[2:0]; bx1_c = wu1_c[2:0];
                by0_c = {1'b0, wv0_c[1:0]}; by1_c = {1'b0, wv1_c[1:0]};
            end
            default: begin
                tiles_x_c = (t0_tw + 11'd3) >> 2;
                tx0_c = wu0_c[9:2]; tx1_c = wu1_c[9:2];
                ty0_c = wv0_c[9:2]; ty1_c = wv1_c[9:2];
                bx0_c = {1'b0, wu0_c[1:0]}; bx1_c = {1'b0, wu1_c[1:0]};
                by0_c = {1'b0, wv0_c[1:0]}; by1_c = {1'b0, wv1_c[1:0]};
            end
        endcase
        same_tx_c = !t0_b_en || (tx0_c == tx1_c);
        same_ty_c = !t0_b_en || (ty0_c == ty1_c);

        if (t1_fmt == 4'h6) begin
            pa_00_c = t1_base_pa + ({t1_row0 + {11'd0, t1_tx0}, 6'd0});
            pa_10_c = t1_base_pa + ({t1_row0 + {11'd0, t1_tx1}, 6'd0});
            pa_01_c = t1_base_pa + ({t1_row1 + {11'd0, t1_tx0}, 6'd0});
            pa_11_c = t1_base_pa + ({t1_row1 + {11'd0, t1_tx1}, 6'd0});
        end else begin
            pa_00_c = t1_base_pa + ({1'b0, t1_row0 + {11'd0, t1_tx0}, 5'd0});
            pa_10_c = t1_base_pa + ({1'b0, t1_row0 + {11'd0, t1_tx1}, 5'd0});
            pa_01_c = t1_base_pa + ({1'b0, t1_row1 + {11'd0, t1_tx0}, 5'd0});
            pa_11_c = t1_base_pa + ({1'b0, t1_row1 + {11'd0, t1_tx1}, 5'd0});
        end
    end

    // Tag check (shared between T2 fast-path and SLOW_TAG_CHK!)
    wire        slow_active   = (slow_st != SLOW_IDLE);
    wire [24:0] tag_chk_pa    = slow_active ? s_cur_pa : t2_pa00;
    wire [31:0] expected_tag  = {1'b1, cache_epoch, tag_chk_pa[24:15], 1'b0};
    wire        hit_way0      = (tt0_rdata == expected_tag);
    wire        hit_way1      = (tt1_rdata == expected_tag);
    wire        hit_any       = hit_way0 || hit_way1;
    wire        way0_valid    = (tt0_rdata[31:11] == {1'b1, cache_epoch});
    wire        way1_valid    = (tt1_rdata[31:11] == {1'b1, cache_epoch});

    wire        t2_fast_ok    = hit_any && (!t2_b_en || (t2_same_tx && t2_same_ty)) &&
                                (t2_fmt != 4'h6) && (t2_fmt != 4'h8) && (t2_fmt != 4'h9);
    wire        t3_enter_slow = t2_v && !slow_active && !t2_fast_ok;
    wire        t3_stall      = slow_active || t3_enter_slow;
    wire        fold_stall    = fold_active || (t0_v && any_fold);
    wire        t0_stall      = fold_stall || t3_stall;
    wire        pipe_empty    = !t0_v && !t1_v && !t2_v && !t3_v && !t4_v && !t5_v && !slow_active && !fold_active;

    wire        in_can_accept = !t0_stall && !tlut_load_pend && !in_mip_block_c;
    assign      req_ready     = in_can_accept && !req_pend;
    wire        in_fire       = (req_pend || req_valid) && in_can_accept;
    assign      tex_busy      = !pipe_empty || tlut_load_pend || req_pend;
    assign      dbg_tex_st    = {slow_active, slow_st};

    assign      mip_lut_ren   = in_fire;
    assign      mip_lut_raddr = {in_map_c, in_sel_lod_c};

    // Shared 4-Tap Decoder (t3_v and SLOW_DECODE/SLOW_FILL_DECODE are strictly mutually exclusive!)
    logic [1:0] dec_idx_a, dec_idx_b;
    logic       dec_en_a,  dec_en_b;
    always_comb begin
        case (s_cur_mask)
            4'b1111: begin
                dec_idx_a = s_dec_hi ? 2'd2 : 2'd0;
                dec_idx_b = s_dec_hi ? 2'd3 : 2'd1;
                dec_en_a  = 1'b1; dec_en_b = 1'b1;
            end
            4'b0011: begin dec_idx_a = 2'd0; dec_idx_b = 2'd1; dec_en_a = 1'b1; dec_en_b = 1'b1; end
            4'b1100: begin dec_idx_a = 2'd2; dec_idx_b = 2'd3; dec_en_a = 1'b1; dec_en_b = 1'b1; end
            4'b0101: begin dec_idx_a = 2'd0; dec_idx_b = 2'd2; dec_en_a = 1'b1; dec_en_b = 1'b1; end
            4'b1010: begin dec_idx_a = 2'd1; dec_idx_b = 2'd3; dec_en_a = 1'b1; dec_en_b = 1'b1; end
            4'b0001: begin dec_idx_a = 2'd0; dec_idx_b = 2'd0; dec_en_a = 1'b1; dec_en_b = 1'b0; end
            4'b0010: begin dec_idx_a = 2'd1; dec_idx_b = 2'd1; dec_en_a = 1'b1; dec_en_b = 1'b0; end
            4'b0100: begin dec_idx_a = 2'd2; dec_idx_b = 2'd2; dec_en_a = 1'b1; dec_en_b = 1'b0; end
            default: begin dec_idx_a = 2'd3; dec_idx_b = 2'd3; dec_en_a = 1'b1; dec_en_b = 1'b0; end
        endcase
    end

    wire [255:0] s_active_tile = (slow_st == SLOW_FILL_DECODE) ? fill_buf : s_tile_r;
    wire [255:0] dec_tile      = t3_v ? t3_tile : s_active_tile;
    wire [3:0]   dec_fmt       = t3_v ? t3_fmt  : s_fmt;
    wire [2:0]   dec_bx0       = t3_v ? t3_bx[0] : s_bx[dec_idx_a];
    wire [2:0]   dec_by0       = t3_v ? t3_by[0] : s_by[dec_idx_a];
    wire [2:0]   dec_bx1       = t3_v ? t3_bx[1] : s_bx[dec_idx_b];
    wire [2:0]   dec_by1       = t3_v ? t3_by[1] : s_by[dec_idx_b];
    wire [2:0]   dec_bx2       = t3_v ? t3_bx[2] : s_bx[2];
    wire [2:0]   dec_by2       = t3_v ? t3_by[2] : s_by[2];
    wire [2:0]   dec_bx3       = t3_v ? t3_bx[3] : s_bx[3];
    wire [2:0]   dec_by3       = t3_v ? t3_by[3] : s_by[3];

    wire [31:0]  dec_tap_0     = decode_tap_from_tile(dec_tile, dec_fmt, dec_bx0, dec_by0);
    wire [31:0]  dec_tap_1     = decode_tap_from_tile(dec_tile, dec_fmt, dec_bx1, dec_by1);
    wire [31:0]  dec_tap_2     = decode_tap_from_tile(dec_tile, dec_fmt, dec_bx2, dec_by2);
    wire [31:0]  dec_tap_3     = decode_tap_from_tile(dec_tile, dec_fmt, dec_bx3, dec_by3);
    wire         s_dec_4tap    = (s_cur_mask == 4'b1111) && (s_fmt != 4'h8) && (s_fmt != 4'h9);

    wire [31:0]  tlut_rgba_a   = decode_tlut_entry(tx_tlut[s_map][11:10], tl_rdata0);
    wire [31:0]  tlut_rgba_b   = decode_tlut_entry(tx_tlut[s_map][11:10], tl_rdata1);

    // Cache fill tile assembly
    logic [255:0] fill_complete_tile;
    always_comb begin
        fill_complete_tile = fill_buf;
        if (dma_burst_cap)
            fill_complete_tile[{dma_burst_idx, 6'd0} +: 64] = bswap_beat64(dma_rdata64);
        else
            fill_complete_tile[{fill_word, 5'd0} +: 32] = dma_rdata;
    end

    wire fill_write_now = (slow_st == SLOW_FILL_WAIT) && dma_ready && (dma_burst_cap || (fill_word == 3'd7));

    // Combinational BRAM read/write control (strictly FF->BRAM, zero BRAM->BRAM paths!)
    always_comb begin
        tc0_en    = 1'b0; tc0_we = 1'b0;
        tc1_en    = 1'b0; tc1_we = 1'b0;
        tt0_en    = 1'b0; tt0_we = 1'b0;
        tt1_en    = 1'b0; tt1_we = 1'b0;
        tc_addr   = s_cur_pa[14:5];
        tt_addr   = s_cur_pa[14:5];
        tc_wdata  = fill_complete_tile;
        tt_wdata  = expected_tag;
        lru_ren   = 1'b0;
        lru_raddr = s_cur_pa[14:5];
        lru_we    = ((t2_v && !slow_active && hit_any) || ((slow_st == SLOW_TAG_CHK) && hit_any)) || fill_write_now;
        lru_waddr = tag_chk_pa[14:5];
        lru_wdata = fill_write_now ? ~fill_way : hit_way0;

        if (!slow_active && t1_v) begin
            // Speculative/streaming BRAM read for T1 (pure FF->BRAM, zero BRAM->BRAM path!)
            tc0_en    = 1'b1; tc1_en = 1'b1;
            tt0_en    = 1'b1; tt1_en = 1'b1;
            lru_ren   = 1'b1;
            tc_addr   = pa_00_c[14:5];
            tt_addr   = pa_00_c[14:5];
            lru_raddr = pa_00_c[14:5];
        end else if (slow_st == SLOW_NEXT_TILE) begin
            tc0_en    = 1'b1; tc1_en = 1'b1;
            tt0_en    = 1'b1; tt1_en = 1'b1;
            lru_ren   = 1'b1;
            tc_addr   = s_cur_pa[14:5];
            tt_addr   = s_cur_pa[14:5];
            lru_raddr = s_cur_pa[14:5];
        end else if (fill_write_now) begin
            tc_addr = s_cur_pa[14:5];
            tt_addr = s_cur_pa[14:5];
            if (!fill_way) begin
                tc0_en = 1'b1; tc0_we = 1'b1;
                tt0_en = 1'b1; tt0_we = 1'b1;
            end else begin
                tc1_en = 1'b1; tc1_we = 1'b1;
                tt1_en = 1'b1; tt1_we = 1'b1;
            end
        end
    end

    // Combinational TLUT BRAM control
    wire [12:0] tlut_base_off = {tx_tlut[s_map][4:0], 8'd0};
    always_comb begin
        tl_we     = 1'b0;
        tl_waddr  = tlut_dst_idx;
        tl_wdata  = 16'd0;
        tl_rd_en  = 1'b0;
        tl_raddr0 = tlut_base_off + {5'd0, s_ci[dec_idx_a]};
        tl_raddr1 = tlut_base_off + {5'd0, s_ci[dec_idx_b]};
        if (slow_st == SLOW_TLUT_DMA_W0 && dma_ready) begin
            tl_we    = 1'b1;
            tl_waddr = tlut_dst_idx;
            tl_wdata = dma_rdata[31:16];
        end else if (slow_st == SLOW_TLUT_DMA_W1) begin
            tl_we    = 1'b1;
            tl_waddr = tlut_dst_idx + 13'd1;
            tl_wdata = tlut_word_lat[15:0];
        end else if (slow_st == SLOW_TLUT_RD) begin
            tl_rd_en = 1'b1;
        end
    end

    // -------------------------------------------------------------------------
    // Reset-Free Datapath & Pipelined DSP48E2 Registers (0 DPIR-2!)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        // T0 datapath
        if (in_fire) begin
            t0_map  <= in_map_c;
            t0_fmt  <= tx_image0[in_map_c][23:20];
            t0_lod  <= in_sel_lod_c;
            t0_tw   <= in_wl_c;
            t0_th   <= in_hl_c;
            t0_b_en <= in_bilin_c;
            if (in_bilin_c) begin
                t0_b_u0 <= in_uadj_c[23:4];
                t0_b_v0 <= in_vadj_c[23:4];
                t0_b_fu <= in_uadj_c[3:0];
                t0_b_fv <= in_vadj_c[3:0];
            end else begin
                t0_b_u0 <= in_umip_c[23:4];
                t0_b_v0 <= in_vmip_c[23:4];
                t0_b_fu <= 4'd0;
                t0_b_fv <= 4'd0;
            end
        end

        // T1 datapath (PoT wrap + reset-free DSP48E2 row multiply)
        if (!t3_stall && t0_v && !fold_active && !any_fold) begin
            logic [4:0] wx0_t, wx1_t, wy0_t, wy1_t;
            t1_map     <= t0_map;
            t1_fmt     <= t0_fmt;
            t1_b_en    <= t0_b_en;
            t1_same_tx <= same_tx_c;
            t1_same_ty <= same_ty_c;
            t1_tx0     <= tx0_c;
            t1_tx1     <= tx1_c;
            t1_base_pa <= base_mip_pa_c;
            t1_row0    <= {11'd0, ty0_c} * {8'd0, tiles_x_c};
            t1_row1    <= {11'd0, ty1_c} * {8'd0, tiles_x_c};
            t1_bx[0]   <= bx0_c; t1_by[0] <= by0_c;
            t1_bx[1]   <= bx1_c; t1_by[1] <= by0_c;
            t1_bx[2]   <= bx0_c; t1_by[2] <= by1_c;
            t1_bx[3]   <= bx1_c; t1_by[3] <= by1_c;
            wx0_t = 5'd16 - {1'b0, t0_b_fu};
            wx1_t = {1'b0, t0_b_fu};
            wy0_t = 5'd16 - {1'b0, t0_b_fv};
            wy1_t = {1'b0, t0_b_fv};
            t1_bw[0] <= t0_b_en ? (9'(wx0_t) * 9'(wy0_t)) : 9'd256;
            t1_bw[1] <= t0_b_en ? (9'(wx1_t) * 9'(wy0_t)) : 9'd0;
            t1_bw[2] <= t0_b_en ? (9'(wx0_t) * 9'(wy1_t)) : 9'd0;
            t1_bw[3] <= t0_b_en ? (9'(wx1_t) * 9'(wy1_t)) : 9'd0;
        end

        // T2 datapath (Tile PA + metadata while BRAM read is in flight)
        if (!t3_stall && t1_v) begin
            t2_map     <= t1_map;
            t2_fmt     <= t1_fmt;
            t2_b_en    <= t1_b_en;
            t2_same_tx <= t1_same_tx;
            t2_same_ty <= t1_same_ty;
            t2_pa00    <= pa_00_c;
            t2_pa10    <= pa_10_c;
            t2_pa01    <= pa_01_c;
            t2_pa11    <= pa_11_c;
            for (int k = 0; k < 4; k = k + 1) begin
                t2_bx[k] <= t1_bx[k];
                t2_by[k] <= t1_by[k];
                t2_bw[k] <= t1_bw[k];
            end
        end

        // T3 datapath (Fast-path hit tile capture)
        if (t2_v && !slow_active && t2_fast_ok) begin
            t3_fmt  <= t2_fmt;
            t3_tile <= hit_way0 ? tc0_rdata : tc1_rdata;
            for (int k = 0; k < 4; k = k + 1) begin
                t3_bx[k] <= t2_bx[k];
                t3_by[k] <= t2_by[k];
                t3_bw[k] <= t2_bw[k];
            end
        end

        // Slow-path entry capture from T2
        if (t3_enter_slow) begin
            s_map  <= t2_map;
            s_fmt  <= t2_fmt;
            s_b_en <= t2_b_en;
            for (int k = 0; k < 4; k = k + 1) begin
                s_bx[k] <= t2_bx[k];
                s_by[k] <= t2_by[k];
                s_bw[k] <= t2_bw[k];
            end
            s_pa_list[0] <= t2_pa00;
            if (!t2_b_en) begin
                s_mask_list[0] <= 4'b0001;
            end else if (t2_same_tx && t2_same_ty) begin
                s_mask_list[0] <= 4'b1111;
            end else if (!t2_same_tx && t2_same_ty) begin
                s_mask_list[0] <= 4'b0101;
                s_pa_list[1]   <= t2_pa10; s_mask_list[1] <= 4'b1010;
            end else if (t2_same_tx && !t2_same_ty) begin
                s_mask_list[0] <= 4'b0011;
                s_pa_list[1]   <= t2_pa01; s_mask_list[1] <= 4'b1100;
            end else begin
                s_mask_list[0] <= 4'b0001;
                s_pa_list[1]   <= t2_pa10; s_mask_list[1] <= 4'b0010;
                s_pa_list[2]   <= t2_pa01; s_mask_list[2] <= 4'b0100;
                s_pa_list[3]   <= t2_pa11; s_mask_list[3] <= 4'b1000;
            end
            if (hit_any)
                s_tile_r <= hit_way0 ? tc0_rdata : tc1_rdata;
        end

        // Slow-path tag check hit tile capture
        if (slow_st == SLOW_TAG_CHK && hit_any)
            s_tile_r <= hit_way0 ? tc0_rdata : tc1_rdata;

        // Slow-path fill buffer capture
        if (slow_st == SLOW_FILL_WAIT) begin
            if (dma_burst_cap) begin
                if (dma_burst_valid)
                    fill_buf[{dma_burst_idx, 6'd0} +: 64] <= bswap_beat64(dma_rdata64);
                if (dma_ready)
                    fill_buf <= fill_complete_tile;
            end else if (dma_ready) begin
                if (fill_word == 3'd7)
                    fill_buf <= fill_complete_tile;
                else
                    fill_buf[{fill_word, 5'd0} +: 32] <= dma_rdata;
            end
        end

        // Slow-path decode capture
        if (slow_st == SLOW_DECODE || slow_st == SLOW_FILL_DECODE) begin
            if (s_fmt == 4'h8 || s_fmt == 4'h9) begin
                if (dec_en_a) s_ci[dec_idx_a] <= dec_tap_0[7:0];
                if (dec_en_b) s_ci[dec_idx_b] <= dec_tap_1[7:0];
            end else if (s_fmt == 4'h6 && !s_rgba8_pass2) begin
                if (dec_en_a) begin s_tap_a[dec_idx_a] <= dec_tap_0[15:8]; s_tap_r[dec_idx_a] <= dec_tap_0[7:0]; end
                if (dec_en_b) begin s_tap_a[dec_idx_b] <= dec_tap_1[15:8]; s_tap_r[dec_idx_b] <= dec_tap_1[7:0]; end
                if (s_dec_4tap) begin
                    s_tap_a[2] <= dec_tap_2[15:8]; s_tap_r[2] <= dec_tap_2[7:0];
                    s_tap_a[3] <= dec_tap_3[15:8]; s_tap_r[3] <= dec_tap_3[7:0];
                end
            end else if (s_fmt == 4'h6) begin
                if (dec_en_a) begin s_tap_g[dec_idx_a] <= dec_tap_0[15:8]; s_tap_b[dec_idx_a] <= dec_tap_0[7:0]; end
                if (dec_en_b) begin s_tap_g[dec_idx_b] <= dec_tap_1[15:8]; s_tap_b[dec_idx_b] <= dec_tap_1[7:0]; end
                if (s_dec_4tap) begin
                    s_tap_g[2] <= dec_tap_2[15:8]; s_tap_b[2] <= dec_tap_2[7:0];
                    s_tap_g[3] <= dec_tap_3[15:8]; s_tap_b[3] <= dec_tap_3[7:0];
                end
            end else begin
                if (dec_en_a) begin
                    s_tap_r[dec_idx_a] <= dec_tap_0[31:24]; s_tap_g[dec_idx_a] <= dec_tap_0[23:16];
                    s_tap_b[dec_idx_a] <= dec_tap_0[15:8];  s_tap_a[dec_idx_a] <= dec_tap_0[7:0];
                end
                if (dec_en_b) begin
                    s_tap_r[dec_idx_b] <= dec_tap_1[31:24]; s_tap_g[dec_idx_b] <= dec_tap_1[23:16];
                    s_tap_b[dec_idx_b] <= dec_tap_1[15:8];  s_tap_a[dec_idx_b] <= dec_tap_1[7:0];
                end
                if (s_dec_4tap) begin
                    s_tap_r[2] <= dec_tap_2[31:24]; s_tap_g[2] <= dec_tap_2[23:16];
                    s_tap_b[2] <= dec_tap_2[15:8];  s_tap_a[2] <= dec_tap_2[7:0];
                    s_tap_r[3] <= dec_tap_3[31:24]; s_tap_g[3] <= dec_tap_3[23:16];
                    s_tap_b[3] <= dec_tap_3[15:8];  s_tap_a[3] <= dec_tap_3[7:0];
                end
            end
        end

        if (slow_st == SLOW_TLUT_CAP) begin
            if (dec_en_a) begin
                s_tap_r[dec_idx_a] <= tlut_rgba_a[31:24]; s_tap_g[dec_idx_a] <= tlut_rgba_a[23:16];
                s_tap_b[dec_idx_a] <= tlut_rgba_a[15:8];  s_tap_a[dec_idx_a] <= tlut_rgba_a[7:0];
            end
            if (dec_en_b) begin
                s_tap_r[dec_idx_b] <= tlut_rgba_b[31:24]; s_tap_g[dec_idx_b] <= tlut_rgba_b[23:16];
                s_tap_b[dec_idx_b] <= tlut_rgba_b[15:8];  s_tap_a[dec_idx_b] <= tlut_rgba_b[7:0];
            end
        end

        // T4 datapath (Fast-path 4-tap decode OR Slow-path completed 4 taps)
        if (t3_v) begin
            t4_r[0] <= dec_tap_0[31:24]; t4_g[0] <= dec_tap_0[23:16]; t4_b[0] <= dec_tap_0[15:8]; t4_a[0] <= dec_tap_0[7:0];
            t4_r[1] <= dec_tap_1[31:24]; t4_g[1] <= dec_tap_1[23:16]; t4_b[1] <= dec_tap_1[15:8]; t4_a[1] <= dec_tap_1[7:0];
            t4_r[2] <= dec_tap_2[31:24]; t4_g[2] <= dec_tap_2[23:16]; t4_b[2] <= dec_tap_2[15:8]; t4_a[2] <= dec_tap_2[7:0];
            t4_r[3] <= dec_tap_3[31:24]; t4_g[3] <= dec_tap_3[23:16]; t4_b[3] <= dec_tap_3[15:8]; t4_a[3] <= dec_tap_3[7:0];
            for (int k = 0; k < 4; k = k + 1) t4_bw[k] <= t3_bw[k];
        end else if (slow_st == SLOW_EMIT) begin
            for (int k = 0; k < 4; k = k + 1) begin
                t4_r[k]  <= s_tap_r[k];
                t4_g[k]  <= s_tap_g[k];
                t4_b[k]  <= s_tap_b[k];
                t4_a[k]  <= s_tap_a[k];
                t4_bw[k] <= s_bw[k];
            end
        end

        // T5 datapath (16x Reset-Free DSP48E2 Bilinear Multiply)
        if (t4_v) begin
            bp_r0 <= {8'd0, t4_r[0]} * {7'd0, t4_bw[0]};
            bp_r1 <= {8'd0, t4_r[1]} * {7'd0, t4_bw[1]};
            bp_r2 <= {8'd0, t4_r[2]} * {7'd0, t4_bw[2]};
            bp_r3 <= {8'd0, t4_r[3]} * {7'd0, t4_bw[3]};
            bp_g0 <= {8'd0, t4_g[0]} * {7'd0, t4_bw[0]};
            bp_g1 <= {8'd0, t4_g[1]} * {7'd0, t4_bw[1]};
            bp_g2 <= {8'd0, t4_g[2]} * {7'd0, t4_bw[2]};
            bp_g3 <= {8'd0, t4_g[3]} * {7'd0, t4_bw[3]};
            bp_b0 <= {8'd0, t4_b[0]} * {7'd0, t4_bw[0]};
            bp_b1 <= {8'd0, t4_b[1]} * {7'd0, t4_bw[1]};
            bp_b2 <= {8'd0, t4_b[2]} * {7'd0, t4_bw[2]};
            bp_b3 <= {8'd0, t4_b[3]} * {7'd0, t4_bw[3]};
            bp_a0 <= {8'd0, t4_a[0]} * {7'd0, t4_bw[0]};
            bp_a1 <= {8'd0, t4_a[1]} * {7'd0, t4_bw[1]};
            bp_a2 <= {8'd0, t4_a[2]} * {7'd0, t4_bw[2]};
            bp_a3 <= {8'd0, t4_a[3]} * {7'd0, t4_bw[3]};
        end
    end

    // -------------------------------------------------------------------------
    // Main Control / FSM / BP Registers (Async Reset)
    // -------------------------------------------------------------------------
    integer i;
    wire  [2:0] m_idx = {bp_reg[5], bp_reg[1:0]};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            slow_st        <= SLOW_IDLE;
            t0_v           <= 1'b0; t1_v <= 1'b0; t2_v <= 1'b0;
            t3_v           <= 1'b0; t4_v <= 1'b0; t5_v <= 1'b0;
            fold_active    <= 1'b0;
            fold_done      <= 4'd0;
            fold_which     <= 2'd0; fold_neg <= 1'b0; fold_mirror <= 1'b0;
            fold_dim       <= 11'd1; fold_period <= 12'd1; fold_rem <= 20'd0; fold_sh <= 5'd0;
            for (i = 0; i < 4; i = i + 1) fold_res[i] <= 10'd0;
            mip_dirty      <= 8'hFF;
            mip_active     <= 1'b0;
            mip_phase      <= 1'b0;
            mip_m          <= 3'd0;
            mip_lvl        <= 4'd0;
            mip_acc        <= 25'd0;
            cache_epoch    <= 20'd1;
            bp_tlut_addr   <= 24'd0;
            tlut_load_pend <= 1'b0;
            req_pend       <= 1'b0;
            req_pend_map   <= 3'd0;
            req_pend_u     <= 24'sd0;
            req_pend_v     <= 24'sd0;
            req_pend_lod   <= 4'd0;
            tlut_dst_idx   <= 13'd0;
            tlut_words_rem <= 13'd0;
            tlut_src_addr  <= 25'd0;
            for (i = 0; i < 8; i = i + 1) begin
                tx_mode0[i]  <= 24'd0;
                tx_mode1[i]  <= 24'd0;
                tx_image0[i] <= 24'h400000;
                tx_image3[i] <= 24'd0;
                tx_tlut[i]   <= 24'd0;
            end
            dma_req        <= 1'b0; dma_burst <= 1'b0; dma_addr <= 25'd0;
            resp_valid     <= 1'b0; resp_r <= 8'hFF; resp_g <= 8'hFF; resp_b <= 8'hFF; resp_a <= 8'hFF;
            s_pass_cnt     <= 2'd0; s_pass_idx <= 2'd0;
            s_cur_pa       <= 25'd0; s_cur_mask <= 4'd0;
            s_rgba8_pass2  <= 1'b0; s_dec_hi <= 1'b0;
            fill_way       <= 1'b0; fill_word <= 3'd0; tlut_word_lat <= 32'd0;
        end else begin
            // -----------------------------------------------------------------
            // 1. Background Mipmap Offset Table Builder (8x11 entries, DSP48E2)
            // -----------------------------------------------------------------
            if (mip_active) begin
                if (!mip_phase) begin
                    mip_phase <= 1'b1;
                end else begin
                    mip_phase <= 1'b0;
                    if (mip_fmt_c == 4'h6)
                        mip_acc <= mip_acc + {mip_prod[18:0], 6'd0};
                    else
                        mip_acc <= mip_acc + {1'b0, mip_prod[18:0], 5'd0};
                    if (mip_lvl == 4'd10) begin
                        mip_active       <= 1'b0;
                        mip_dirty[mip_m] <= 1'b0;
                    end else begin
                        mip_lvl <= mip_lvl + 4'd1;
                    end
                end
            end else if (mip_dirty != 8'd0) begin
                logic [2:0] pick_m;
                pick_m = mip_dirty[0] ? 3'd0 : mip_dirty[1] ? 3'd1 :
                         mip_dirty[2] ? 3'd2 : mip_dirty[3] ? 3'd3 :
                         mip_dirty[4] ? 3'd4 : mip_dirty[5] ? 3'd5 :
                         mip_dirty[6] ? 3'd6 : 3'd7;
                mip_active <= 1'b1;
                mip_phase  <= 1'b0;
                mip_m      <= pick_m;
                mip_lvl    <= 4'd0;
                mip_acc    <= 25'd0;
            end

            // -----------------------------------------------------------------
            // 2. BP Texture Register Writes
            // -----------------------------------------------------------------
            if (bp_we) begin
                if (bp_reg == 8'h64) begin
                    bp_tlut_addr <= bp_val;
                end else if (bp_reg == 8'h65) begin
                    tlut_load_pend <= 1'b1;
                    tlut_dst_idx   <= {bp_val[4:0], 8'd0};
                    tlut_words_rem <= {bp_val[19:10], 3'b000};
                    tlut_src_addr  <= {bp_tlut_addr[19:0], 5'b00000};
                end else if (bp_reg == 8'h66) begin
                    cache_epoch <= (cache_epoch == 20'hF_FFFF) ? 20'd1 : (cache_epoch + 20'd1);
                end else if ((bp_reg >= 8'h80 && bp_reg <= 8'h9B) || (bp_reg >= 8'hA0 && bp_reg <= 8'hBB)) begin
                    case (bp_reg[4:2])
                        3'b000: tx_mode0[m_idx]  <= bp_val;
                        3'b001: tx_mode1[m_idx]  <= bp_val;
                        3'b010: begin
                            tx_image0[m_idx] <= bp_val;
                            mip_dirty[m_idx] <= 1'b1;
                            if (mip_active && mip_m == m_idx)
                                mip_active <= 1'b0;
                        end
                        3'b101: tx_image3[m_idx] <= bp_val;
                        3'b110: tx_tlut[m_idx]   <= bp_val;
                        default: ;
                    endcase
                end
            end

            // -----------------------------------------------------------------
            // 3. Ingress / req_pend (backwards-compatible with non-ready TBs)
            // -----------------------------------------------------------------
            if (in_fire) begin
                req_pend <= 1'b0;
            end else if (req_valid && !req_ready) begin
                req_pend     <= 1'b1;
                req_pend_map <= req_map;
                req_pend_u   <= req_u;
                req_pend_v   <= req_v;
                req_pend_lod <= req_lod;
            end

            // -----------------------------------------------------------------
            // 4. Upstream Pipeline Valid Control (T0 -> T1 -> T2)
            // -----------------------------------------------------------------
            if (!t0_stall)
                t0_v <= in_fire;

            if (!t3_stall) begin
                if (t0_v && !fold_active && !any_fold) begin
                    t1_v      <= 1'b1;
                    fold_done <= 4'd0;
                end else begin
                    t1_v      <= 1'b0;
                end
                t2_v <= t1_v;
            end else if (t3_enter_slow) begin
                // T2 pixel moves into slow_st; T1 and T0 stay frozen
                t2_v <= 1'b0;
            end

            // Non-PoT Wrap Fold Micro-FSM (at T0 -> T1 boundary)
            if (fold_active) begin
                logic [29:0] p_sh;
                logic [19:0] rem_nxt;
                logic [11:0] mod_v;
                logic [9:0]  res_v;
                p_sh    = {18'd0, fold_period} << fold_sh;
                rem_nxt = ({10'd0, fold_rem} >= p_sh) ? (fold_rem - p_sh[19:0]) : fold_rem;
                fold_rem <= rem_nxt;
                if (fold_sh == 5'd0) begin
                    mod_v = (fold_neg && (rem_nxt[11:0] != 12'd0)) ? (fold_period - rem_nxt[11:0]) : rem_nxt[11:0];
                    if (fold_mirror && (mod_v >= {1'b0, fold_dim}))
                        res_v = 10'(fold_period - 12'd1 - mod_v);
                    else
                        res_v = mod_v[9:0];
                    fold_res[fold_which]  <= res_v;
                    fold_done[fold_which] <= 1'b1;
                    fold_active           <= 1'b0;
                end else begin
                    fold_sh <= fold_sh - 5'd1;
                end
            end else if (!t3_stall && t0_v && any_fold) begin
                fold_active <= 1'b1;
                fold_sh     <= 5'd17;
                if (need_fold_u0) begin
                    fold_which  <= 2'd0;
                    fold_neg    <= t0_b_u0[19];
                    fold_mirror <= (tx_mode0[t0_map][1:0] == 2'd2);
                    fold_dim    <= t0_tw;
                    fold_period <= (tx_mode0[t0_map][1:0] == 2'd2) ? {t0_tw, 1'b0} : {1'b0, t0_tw};
                    fold_rem    <= t0_b_u0[19] ? (~t0_b_u0 + 20'd1) : t0_b_u0;
                end else if (need_fold_u1) begin
                    fold_which  <= 2'd1;
                    fold_neg    <= u1_raw_c[19];
                    fold_mirror <= (tx_mode0[t0_map][1:0] == 2'd2);
                    fold_dim    <= t0_tw;
                    fold_period <= (tx_mode0[t0_map][1:0] == 2'd2) ? {t0_tw, 1'b0} : {1'b0, t0_tw};
                    fold_rem    <= u1_raw_c[19] ? (~u1_raw_c + 20'd1) : u1_raw_c;
                end else if (need_fold_v0) begin
                    fold_which  <= 2'd2;
                    fold_neg    <= t0_b_v0[19];
                    fold_mirror <= (tx_mode0[t0_map][3:2] == 2'd2);
                    fold_dim    <= t0_th;
                    fold_period <= (tx_mode0[t0_map][3:2] == 2'd2) ? {t0_th, 1'b0} : {1'b0, t0_th};
                    fold_rem    <= t0_b_v0[19] ? (~t0_b_v0 + 20'd1) : t0_b_v0;
                end else begin
                    fold_which  <= 2'd3;
                    fold_neg    <= v1_raw_c[19];
                    fold_mirror <= (tx_mode0[t0_map][3:2] == 2'd2);
                    fold_dim    <= t0_th;
                    fold_period <= (tx_mode0[t0_map][3:2] == 2'd2) ? {t0_th, 1'b0} : {1'b0, t0_th};
                    fold_rem    <= v1_raw_c[19] ? (~v1_raw_c + 20'd1) : v1_raw_c;
                end
            end

            // -----------------------------------------------------------------
            // 5. Downstream Free-Running Pipeline (T3 -> T4 -> T5 -> T6/resp)
            // -----------------------------------------------------------------
            t3_v <= t2_v && !slow_active && t2_fast_ok;
            t4_v <= t3_v || (slow_st == SLOW_EMIT);
            t5_v <= t4_v;

            resp_valid <= t5_v;
            if (t5_v) begin
                logic [16:0] sr, sg, sb, sa;
                sr = {1'b0, bp_r0} + {1'b0, bp_r1} + {1'b0, bp_r2} + {1'b0, bp_r3} + 17'd128;
                sg = {1'b0, bp_g0} + {1'b0, bp_g1} + {1'b0, bp_g2} + {1'b0, bp_g3} + 17'd128;
                sb = {1'b0, bp_b0} + {1'b0, bp_b1} + {1'b0, bp_b2} + {1'b0, bp_b3} + 17'd128;
                sa = {1'b0, bp_a0} + {1'b0, bp_a1} + {1'b0, bp_a2} + {1'b0, bp_a3} + 17'd128;
                resp_r <= sr[15:8];
                resp_g <= sg[15:8];
                resp_b <= sb[15:8];
                resp_a <= sa[15:8];
            end

            // -----------------------------------------------------------------
            // 6. Slow-Path Micro-FSM (Miss Fill / Cross-Tile / RGBA8 / CI / TLUT DMA)
            // -----------------------------------------------------------------
            case (slow_st)
                SLOW_IDLE: begin
                    if (tlut_load_pend && pipe_empty) begin
                        tlut_load_pend <= 1'b0;
                        if (tlut_words_rem != 13'd0)
                            slow_st <= SLOW_TLUT_DMA_REQ;
                    end else if (t3_enter_slow) begin
                        s_pass_idx    <= 2'd0;
                        s_cur_pa      <= t2_pa00;
                        s_rgba8_pass2 <= 1'b0;
                        s_dec_hi      <= 1'b0;
                        if (!t2_b_en) begin
                            s_pass_cnt <= 2'd0; s_cur_mask <= 4'b0001;
                        end else if (t2_same_tx && t2_same_ty) begin
                            s_pass_cnt <= 2'd0; s_cur_mask <= 4'b1111;
                        end else if (!t2_same_tx && t2_same_ty) begin
                            s_pass_cnt <= 2'd1; s_cur_mask <= 4'b0101;
                        end else if (t2_same_tx && !t2_same_ty) begin
                            s_pass_cnt <= 2'd1; s_cur_mask <= 4'b0011;
                        end else begin
                            s_pass_cnt <= 2'd3; s_cur_mask <= 4'b0001;
                        end

                        if (hit_any) begin
                            slow_st <= SLOW_DECODE;
                        end else begin
                            fill_way  <= !way0_valid ? 1'b0 : !way1_valid ? 1'b1 : lru_rdata;
                            fill_word <= 3'd0;
                            dma_req   <= 1'b1;
                            dma_burst <= dma_burst_cap;
                            dma_addr  <= {t2_pa00[24:5], 5'b00000};
                            slow_st   <= SLOW_FILL_WAIT;
                        end
                    end
                end

                SLOW_NEXT_TILE: begin
                    s_dec_hi <= 1'b0;
                    slow_st  <= SLOW_TAG_CHK;
                end

                SLOW_TAG_CHK: begin
                    if (hit_any) begin
                        s_dec_hi <= 1'b0;
                        slow_st  <= SLOW_DECODE;
                    end else begin
                        fill_way  <= !way0_valid ? 1'b0 : !way1_valid ? 1'b1 : lru_rdata;
                        fill_word <= 3'd0;
                        dma_req   <= 1'b1;
                        dma_burst <= dma_burst_cap;
                        dma_addr  <= {s_cur_pa[24:5], 5'b00000};
                        slow_st   <= SLOW_FILL_WAIT;
                    end
                end

                SLOW_FILL_WAIT: begin
                    if (dma_burst_cap) begin
                        if (dma_ready) begin
                            dma_req   <= 1'b0;
                            dma_burst <= 1'b0;
                            s_dec_hi  <= 1'b0;
                            slow_st   <= SLOW_FILL_DECODE;
                        end
                    end else if (dma_ready) begin
                        if (fill_word == 3'd7) begin
                            dma_req   <= 1'b0;
                            dma_burst <= 1'b0;
                            s_dec_hi  <= 1'b0;
                            slow_st   <= SLOW_FILL_DECODE;
                        end else begin
                            fill_word <= fill_word + 3'd1;
                            dma_addr  <= {s_cur_pa[24:5], 5'b00000} + {20'd0, fill_word + 3'd1, 2'b00};
                        end
                    end
                end

                SLOW_DECODE,
                SLOW_FILL_DECODE: begin
                    if (s_fmt == 4'h8 || s_fmt == 4'h9) begin
                        // CI4/CI8: the 2-port TLUT cannot decode 4 taps at once. When all 4 bilinear
                        // taps share one tile (mask 1111), take a second decode cycle with s_dec_hi=1
                        // so s_ci[2]/s_ci[3] are captured before the TLUT lookups (else they hold
                        // stale indices from an earlier pixel).
                        if ((s_cur_mask == 4'b1111) && !s_dec_hi) begin
                            s_dec_hi <= 1'b1;
                        end else begin
                            s_dec_hi <= 1'b0;
                            slow_st  <= SLOW_TLUT_RD;
                        end
                    end else if ((s_cur_mask == 4'b1111) && !s_dec_hi && !s_dec_4tap) begin
                        s_dec_hi <= 1'b1;
                    end else begin
                        s_dec_hi <= 1'b0;
                        if (s_fmt == 4'h6 && !s_rgba8_pass2) begin
                            s_rgba8_pass2 <= 1'b1;
                            s_cur_pa      <= s_pa_list[s_pass_idx] + 25'd32;
                            slow_st       <= SLOW_NEXT_TILE;
                        end else if (s_pass_idx < s_pass_cnt) begin
                            logic [1:0] nxt_p;
                            nxt_p         = s_pass_idx + 2'd1;
                            s_pass_idx    <= nxt_p;
                            s_rgba8_pass2 <= 1'b0;
                            s_cur_pa      <= s_pa_list[nxt_p];
                            s_cur_mask    <= s_mask_list[nxt_p];
                            slow_st       <= SLOW_NEXT_TILE;
                        end else begin
                            slow_st       <= SLOW_EMIT;
                        end
                    end
                end

                SLOW_TLUT_RD: begin
                    slow_st <= SLOW_TLUT_CAP;
                end

                SLOW_TLUT_CAP: begin
                    if ((s_cur_mask == 4'b1111) && !s_dec_hi) begin
                        s_dec_hi <= 1'b1;
                        slow_st  <= SLOW_TLUT_RD;
                    end else begin
                        s_dec_hi <= 1'b0;
                        if (s_pass_idx < s_pass_cnt) begin
                            logic [1:0] nxt_p;
                            nxt_p      = s_pass_idx + 2'd1;
                            s_pass_idx <= nxt_p;
                            s_cur_pa   <= s_pa_list[nxt_p];
                            s_cur_mask <= s_mask_list[nxt_p];
                            slow_st    <= SLOW_NEXT_TILE;
                        end else begin
                            slow_st    <= SLOW_EMIT;
                        end
                    end
                end

                SLOW_EMIT: begin
                    slow_st <= SLOW_IDLE;
                end

                SLOW_TLUT_DMA_REQ: begin
                    dma_req   <= 1'b1;
                    dma_burst <= 1'b0;
                    dma_addr  <= tlut_src_addr;
                    slow_st   <= SLOW_TLUT_DMA_W0;
                end

                SLOW_TLUT_DMA_W0: begin
                    if (dma_ready) begin
                        dma_req       <= 1'b0;
                        tlut_word_lat <= dma_rdata;
                        slow_st       <= SLOW_TLUT_DMA_W1;
                    end
                end

                SLOW_TLUT_DMA_W1: begin
                    tlut_dst_idx  <= tlut_dst_idx + 13'd2;
                    tlut_src_addr <= tlut_src_addr + 25'd4;
                    if (tlut_words_rem <= 13'd1)
                        slow_st <= SLOW_IDLE;
                    else begin
                        tlut_words_rem <= tlut_words_rem - 13'd1;
                        slow_st        <= SLOW_TLUT_DMA_REQ;
                    end
                end

                default: slow_st <= SLOW_IDLE;
            endcase
        end
    end

endmodule
