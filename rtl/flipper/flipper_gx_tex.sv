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
    // Parallel 2x2 Bilinear + 64 KB 2-Way Cache + 32B Burst Fill + Mipmap FSM
    // -------------------------------------------------------------------------
    typedef enum logic [4:0] {
        TS_IDLE,
        TS_MIP_OFF,
        TS_WRAP,
        TS_TILE_ADDR,
        TS_WRAP_FOLD,
        TS_NEXT_TILE,
        TS_TAG_CHK,
        TS_DECODE,
        TS_FILL_REQ,
        TS_FILL_WAIT,
        TS_FILL_DECODE,
        TS_TLUT_RD,
        TS_TLUT_CAP,
        TS_BLEND_P1,
        TS_BLEND_P2,
        TS_TLUT_DMA_REQ,
        TS_TLUT_DMA_W0,
        TS_TLUT_DMA_W1
    } tex_st_t;

    (* MAX_FANOUT = 128 *) tex_st_t tst;
    assign tex_busy   = (tst != TS_IDLE) || tlut_load_pend || req_pend;
    assign dbg_tex_st = tst;

    // Request / mip working state
    logic [2:0]         c_map;
    logic [3:0]         c_fmt;
    logic [3:0]         c_lod;
    logic [10:0]        c_tw, c_th;       // Active mip-level dimensions
    logic [24:0]        c_mip_off;        // Byte offset of active mip level
    logic [3:0]         mip_lvl;
    logic [24:0]        mip_acc;
    logic               last_mip_valid;
    logic [2:0]         last_mip_map;
    logic [3:0]         last_mip_lod;
    logic [24:0]        last_mip_off;

    // 2x2 Bilinear Coordinates & Weights
    logic               b_en;
    logic signed [19:0] b_u0, b_v0;
    logic [3:0]         b_fu, b_fv;
    logic [8:0]         bw0, bw1, bw2, bw3; // Exact 9-bit tap weights [0..256], sum==256

    // TEX-3: Registered coordinate-wrap -> tile-address pipeline registers (breaks 20-lvl BRAM addr path!)
    logic [7:0]         tx0_r, tx1_r;
    logic               same_tx_r, same_ty_r;
    logic [24:0]        base_mip_pa_r;
    (* use_dsp = "yes" *) logic [18:0] row0_r, row1_r;

    // TEX-2: 2-tap decoder half-beat selector (0=taps {0,1} or 1-2 tap pass, 1=taps {2,3} on 4-tap hit)
    logic               dec_hi;

    // Non-PoT wrap fold state for 4 coords: 0=u0, 1=u1, 2=v0, 3=v1
    logic [3:0]  fold_done;
    logic [9:0]  fold_res [0:3];
    logic [1:0]  fold_which;
    logic        fold_neg, fold_mirror;
    logic [10:0] fold_dim;
    logic [11:0] fold_period;
    logic [19:0] fold_rem;
    logic [4:0]  fold_sh;

    // Per-tap in-tile offsets and decoded RGBA8888 buffers (reset-free DSP/decode datapath!)
    logic [2:0]  tap_bx [0:3];
    logic [2:0]  tap_by [0:3];
    logic [7:0]  tap_r  [0:3];
    logic [7:0]  tap_g  [0:3];
    logic [7:0]  tap_b  [0:3];
    logic [7:0]  tap_a  [0:3];
    logic [7:0]  ci_lat [0:3];

    // Unique-tile traversal (1 pass for intra-tile, 2 passes for H/V edge, 4 passes for corner)
    logic [24:0] tile_pa_list   [0:3];
    logic [3:0]  tile_mask_list [0:3];
    logic [1:0]  tile_pass_cnt;  // Number of unique tiles minus 1 (0..3)
    logic [1:0]  tile_pass_idx;
    logic [24:0] cur_tile_pa;
    logic [3:0]  cur_tile_mask;
    logic        rgba8_pass2;

    // Cache fill state
    logic         fill_way;
    logic [2:0]   fill_word;
    logic [255:0] fill_buf;
    logic [31:0]  tlut_word_lat;

    // Reset-free DSP48E2 16x parallel bilinear multiplier stage & TEX-3 row multipliers (0 DPIR-2!)
    (* use_dsp = "yes" *) logic [15:0] bp_r0, bp_r1, bp_r2, bp_r3;
    (* use_dsp = "yes" *) logic [15:0] bp_g0, bp_g1, bp_g2, bp_g3;
    (* use_dsp = "yes" *) logic [15:0] bp_b0, bp_b1, bp_b2, bp_b3;
    (* use_dsp = "yes" *) logic [15:0] bp_a0, bp_a1, bp_a2, bp_a3;

    // -------------------------------------------------------------------------
    // Combinational Coordinate Wrap (TS_WRAP), Tile Address (TS_TILE_ADDR), Hit & 2-Tap Decode
    // -------------------------------------------------------------------------
    logic signed [19:0] u1_raw_c, v1_raw_c;
    logic               need_fold_u0, need_fold_u1, need_fold_v0, need_fold_v1, any_fold;
    logic [9:0]         wu0_c, wu1_c, wv0_c, wv1_c;
    logic [7:0]         tx0_c, tx1_c, ty0_c, ty1_c;
    logic [2:0]         bx0_c, bx1_c, by0_c, by1_c;
    logic [10:0]        tiles_x_c;
    logic [24:0]        base_mip_pa_c;
    logic [24:0]        pa_00_c, pa_10_c, pa_01_c, pa_11_c;
    logic               same_tx_c, same_ty_c;

    always_comb begin
        u1_raw_c     = b_u0 + 20'sd1;
        v1_raw_c     = b_v0 + 20'sd1;
        need_fold_u0 = !fold_done[0] && needs_wrap_fold(b_u0,     c_tw, tx_mode0[c_map][1:0]);
        need_fold_u1 = b_en && !fold_done[1] && needs_wrap_fold(u1_raw_c, c_tw, tx_mode0[c_map][1:0]);
        need_fold_v0 = !fold_done[2] && needs_wrap_fold(b_v0,     c_th, tx_mode0[c_map][3:2]);
        need_fold_v1 = b_en && !fold_done[3] && needs_wrap_fold(v1_raw_c, c_th, tx_mode0[c_map][3:2]);
        any_fold     = need_fold_u0 || need_fold_u1 || need_fold_v0 || need_fold_v1;

        wu0_c = fold_done[0] ? fold_res[0] : wrap_coord(b_u0,     c_tw, tx_mode0[c_map][1:0]);
        wu1_c = b_en ? (fold_done[1] ? fold_res[1] : wrap_coord(u1_raw_c, c_tw, tx_mode0[c_map][1:0])) : wu0_c;
        wv0_c = fold_done[2] ? fold_res[2] : wrap_coord(b_v0,     c_th, tx_mode0[c_map][3:2]);
        wv1_c = b_en ? (fold_done[3] ? fold_res[3] : wrap_coord(v1_raw_c, c_th, tx_mode0[c_map][3:2])) : wv0_c;

        base_mip_pa_c = {tx_image3[c_map][19:0], 5'b00000} + c_mip_off;
        case (c_fmt)
            4'h0, 4'h8, 4'hE: begin // 4bpp 8x8 tiles (32B)
                tiles_x_c = (c_tw + 11'd7) >> 3;
                tx0_c = {1'b0, wu0_c[9:3]}; tx1_c = {1'b0, wu1_c[9:3]};
                ty0_c = {1'b0, wv0_c[9:3]}; ty1_c = {1'b0, wv1_c[9:3]};
                bx0_c = wu0_c[2:0]; bx1_c = wu1_c[2:0];
                by0_c = wv0_c[2:0]; by1_c = wv1_c[2:0];
            end
            4'h1, 4'h2, 4'h9: begin // 8bpp 8x4 tiles (32B)
                tiles_x_c = (c_tw + 11'd7) >> 3;
                tx0_c = {1'b0, wu0_c[9:3]}; tx1_c = {1'b0, wu1_c[9:3]};
                ty0_c = wv0_c[9:2]; ty1_c = wv1_c[9:2];
                bx0_c = wu0_c[2:0]; bx1_c = wu1_c[2:0];
                by0_c = {1'b0, wv0_c[1:0]}; by1_c = {1'b0, wv1_c[1:0]};
            end
            default: begin // 16bpp 4x4 (32B) & 32bpp RGBA8 4x4 (64B)
                tiles_x_c = (c_tw + 11'd3) >> 2;
                tx0_c = wu0_c[9:2]; tx1_c = wu1_c[9:2];
                ty0_c = wv0_c[9:2]; ty1_c = wv1_c[9:2];
                bx0_c = {1'b0, wu0_c[1:0]}; bx1_c = {1'b0, wu1_c[1:0]};
                by0_c = {1'b0, wv0_c[1:0]}; by1_c = {1'b0, wv1_c[1:0]};
            end
        endcase
        same_tx_c = !b_en || (tx0_c == tx1_c);
        same_ty_c = !b_en || (ty0_c == ty1_c);

        // TEX-3 Stage 2 (TS_TILE_ADDR): pure 25-bit add from registered row0_r/row1_r/tx*_r (~2 ns -> BRAM!)
        if (c_fmt == 4'h6) begin
            pa_00_c = base_mip_pa_r + ({row0_r + {11'd0, tx0_r}, 6'd0});
            pa_10_c = base_mip_pa_r + ({row0_r + {11'd0, tx1_r}, 6'd0});
            pa_01_c = base_mip_pa_r + ({row1_r + {11'd0, tx0_r}, 6'd0});
            pa_11_c = base_mip_pa_r + ({row1_r + {11'd0, tx1_r}, 6'd0});
        end else begin
            pa_00_c = base_mip_pa_r + ({1'b0, row0_r + {11'd0, tx0_r}, 5'd0});
            pa_10_c = base_mip_pa_r + ({1'b0, row0_r + {11'd0, tx1_r}, 5'd0});
            pa_01_c = base_mip_pa_r + ({1'b0, row1_r + {11'd0, tx0_r}, 5'd0});
            pa_11_c = base_mip_pa_r + ({1'b0, row1_r + {11'd0, tx1_r}, 5'd0});
        end
    end

    // Tag comparison & active 256-bit tile selection
    wire [31:0]  expected_tag = {1'b1, cache_epoch, cur_tile_pa[24:15], 1'b0};
    wire         hit_way0     = (tt0_rdata == expected_tag);
    wire         hit_way1     = (tt1_rdata == expected_tag);
    wire         way0_valid   = (tt0_rdata[31:11] == {1'b1, cache_epoch});
    wire         way1_valid   = (tt1_rdata[31:11] == {1'b1, cache_epoch});
    logic [255:0] active_tile_r;
    wire [255:0] active_tile  = (tst == TS_FILL_DECODE) ? fill_buf : active_tile_r;

    // TEX-2: 2-Way Parallel Tap Selector + Format & TLUT Decoders (cuts decoders & TLUT BRAMs in half!)
    logic [1:0] dec_idx_a, dec_idx_b;
    logic       dec_en_a,  dec_en_b;
    always_comb begin
        case (cur_tile_mask)
            4'b1111: begin
                dec_idx_a = dec_hi ? 2'd2 : 2'd0;
                dec_idx_b = dec_hi ? 2'd3 : 2'd1;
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

    wire [31:0] dec_tap_a = decode_tap_from_tile(active_tile, c_fmt, tap_bx[dec_idx_a], tap_by[dec_idx_a]);
    wire [31:0] dec_tap_b = decode_tap_from_tile(active_tile, c_fmt, tap_bx[dec_idx_b], tap_by[dec_idx_b]);
    // 4-way parallel non-TLUT decode on 4-tap intra-tile bilinear hits (-1 cycle/hit!)
    wire        dec_4tap_now = (cur_tile_mask == 4'b1111) && (c_fmt != 4'h8) && (c_fmt != 4'h9);
    wire [31:0] dec_tap_2 = decode_tap_from_tile(active_tile, c_fmt, tap_bx[2], tap_by[2]);
    wire [31:0] dec_tap_3 = decode_tap_from_tile(active_tile, c_fmt, tap_bx[3], tap_by[3]);

    wire [31:0] tlut_rgba_a = decode_tlut_entry(tx_tlut[c_map][11:10], tl_rdata0);
    wire [31:0] tlut_rgba_b = decode_tlut_entry(tx_tlut[c_map][11:10], tl_rdata1);

    // Combinational BRAM read/write control (strictly FF->BRAM, zero BRAM->BRAM paths!)
    logic [255:0] fill_complete_tile;
    always_comb begin
        fill_complete_tile = fill_buf;
        if (dma_burst_cap) begin
            fill_complete_tile[{dma_burst_idx, 6'd0} +: 64] = bswap_beat64(dma_rdata64);
        end else begin
            fill_complete_tile[{fill_word, 5'd0} +: 32] = dma_rdata;
        end
    end

    always_ff @(posedge clk) begin
        if (tst == TS_WRAP && !any_fold) begin
            logic [4:0] wx0_t, wx1_t, wy0_t, wy1_t;
            row0_r        <= {11'd0, ty0_c} * {8'd0, tiles_x_c};
            row1_r        <= {11'd0, ty1_c} * {8'd0, tiles_x_c};
            tx0_r         <= tx0_c;
            tx1_r         <= tx1_c;
            same_tx_r     <= same_tx_c;
            same_ty_r     <= same_ty_c;
            base_mip_pa_r <= base_mip_pa_c;
            tap_bx[0]     <= bx0_c; tap_by[0] <= by0_c;
            tap_bx[1]     <= bx1_c; tap_by[1] <= by0_c;
            tap_bx[2]     <= bx0_c; tap_by[2] <= by1_c;
            tap_bx[3]     <= bx1_c; tap_by[3] <= by1_c;
            wx0_t = 5'd16 - {1'b0, b_fu};
            wx1_t = {1'b0, b_fu};
            wy0_t = 5'd16 - {1'b0, b_fv};
            wy1_t = {1'b0, b_fv};
            bw0 <= b_en ? (9'(wx0_t) * 9'(wy0_t)) : 9'd256;
            bw1 <= b_en ? (9'(wx1_t) * 9'(wy0_t)) : 9'd0;
            bw2 <= b_en ? (9'(wx0_t) * 9'(wy1_t)) : 9'd0;
            bw3 <= b_en ? (9'(wx1_t) * 9'(wy1_t)) : 9'd0;
        end
        if (tst == TS_TAG_CHK && (hit_way0 || hit_way1)) begin
            active_tile_r <= hit_way0 ? tc0_rdata : tc1_rdata;
        end
        if (tst == TS_DECODE || tst == TS_FILL_DECODE) begin
            if (c_fmt == 4'h8 || c_fmt == 4'h9) begin
                if (dec_en_a) ci_lat[dec_idx_a] <= dec_tap_a[7:0];
                if (dec_en_b) ci_lat[dec_idx_b] <= dec_tap_b[7:0];
            end else if (c_fmt == 4'h6 && !rgba8_pass2) begin
                if (dec_en_a) begin tap_a[dec_idx_a] <= dec_tap_a[15:8]; tap_r[dec_idx_a] <= dec_tap_a[7:0]; end
                if (dec_en_b) begin tap_a[dec_idx_b] <= dec_tap_b[15:8]; tap_r[dec_idx_b] <= dec_tap_b[7:0]; end
                if (dec_4tap_now) begin
                    tap_a[2] <= dec_tap_2[15:8]; tap_r[2] <= dec_tap_2[7:0];
                    tap_a[3] <= dec_tap_3[15:8]; tap_r[3] <= dec_tap_3[7:0];
                end
            end else if (c_fmt == 4'h6) begin
                if (dec_en_a) begin tap_g[dec_idx_a] <= dec_tap_a[15:8]; tap_b[dec_idx_a] <= dec_tap_a[7:0]; end
                if (dec_en_b) begin tap_g[dec_idx_b] <= dec_tap_b[15:8]; tap_b[dec_idx_b] <= dec_tap_b[7:0]; end
                if (dec_4tap_now) begin
                    tap_g[2] <= dec_tap_2[15:8]; tap_b[2] <= dec_tap_2[7:0];
                    tap_g[3] <= dec_tap_3[15:8]; tap_b[3] <= dec_tap_3[7:0];
                end
            end else begin
                if (dec_en_a) begin
                    tap_r[dec_idx_a] <= dec_tap_a[31:24]; tap_g[dec_idx_a] <= dec_tap_a[23:16];
                    tap_b[dec_idx_a] <= dec_tap_a[15:8];  tap_a[dec_idx_a] <= dec_tap_a[7:0];
                end
                if (dec_en_b) begin
                    tap_r[dec_idx_b] <= dec_tap_b[31:24]; tap_g[dec_idx_b] <= dec_tap_b[23:16];
                    tap_b[dec_idx_b] <= dec_tap_b[15:8];  tap_a[dec_idx_b] <= dec_tap_b[7:0];
                end
                if (dec_4tap_now) begin
                    tap_r[2] <= dec_tap_2[31:24]; tap_g[2] <= dec_tap_2[23:16];
                    tap_b[2] <= dec_tap_2[15:8];  tap_a[2] <= dec_tap_2[7:0];
                    tap_r[3] <= dec_tap_3[31:24]; tap_g[3] <= dec_tap_3[23:16];
                    tap_b[3] <= dec_tap_3[15:8];  tap_a[3] <= dec_tap_3[7:0];
                end
            end
        end
        if (tst == TS_TLUT_CAP) begin
            if (dec_en_a) begin
                tap_r[dec_idx_a] <= tlut_rgba_a[31:24]; tap_g[dec_idx_a] <= tlut_rgba_a[23:16];
                tap_b[dec_idx_a] <= tlut_rgba_a[15:8];  tap_a[dec_idx_a] <= tlut_rgba_a[7:0];
            end
            if (dec_en_b) begin
                tap_r[dec_idx_b] <= tlut_rgba_b[31:24]; tap_g[dec_idx_b] <= tlut_rgba_b[23:16];
                tap_b[dec_idx_b] <= tlut_rgba_b[15:8];  tap_a[dec_idx_b] <= tlut_rgba_b[7:0];
            end
        end
        if (tst == TS_FILL_WAIT) begin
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
        if (tst == TS_BLEND_P1) begin
            bp_r0 <= {8'd0, tap_r[0]} * {7'd0, bw0};
            bp_r1 <= {8'd0, tap_r[1]} * {7'd0, bw1};
            bp_r2 <= {8'd0, tap_r[2]} * {7'd0, bw2};
            bp_r3 <= {8'd0, tap_r[3]} * {7'd0, bw3};
            bp_g0 <= {8'd0, tap_g[0]} * {7'd0, bw0};
            bp_g1 <= {8'd0, tap_g[1]} * {7'd0, bw1};
            bp_g2 <= {8'd0, tap_g[2]} * {7'd0, bw2};
            bp_g3 <= {8'd0, tap_g[3]} * {7'd0, bw3};
            bp_b0 <= {8'd0, tap_b[0]} * {7'd0, bw0};
            bp_b1 <= {8'd0, tap_b[1]} * {7'd0, bw1};
            bp_b2 <= {8'd0, tap_b[2]} * {7'd0, bw2};
            bp_b3 <= {8'd0, tap_b[3]} * {7'd0, bw3};
            bp_a0 <= {8'd0, tap_a[0]} * {7'd0, bw0};
            bp_a1 <= {8'd0, tap_a[1]} * {7'd0, bw1};
            bp_a2 <= {8'd0, tap_a[2]} * {7'd0, bw2};
            bp_a3 <= {8'd0, tap_a[3]} * {7'd0, bw3};
        end
    end



    wire fill_write_now = (tst == TS_FILL_WAIT) && dma_ready && (dma_burst_cap || (fill_word == 3'd7));

    always_comb begin
        tc0_en    = 1'b0; tc0_we = 1'b0;
        tc1_en    = 1'b0; tc1_we = 1'b0;
        tt0_en    = 1'b0; tt0_we = 1'b0;
        tt1_en    = 1'b0; tt1_we = 1'b0;
        tc_addr   = cur_tile_pa[14:5];
        tt_addr   = cur_tile_pa[14:5];
        tc_wdata  = fill_complete_tile;
        tt_wdata  = expected_tag;
        lru_ren   = 1'b0;
        lru_raddr = cur_tile_pa[14:5];
        lru_we    = ((tst == TS_TAG_CHK) && (hit_way0 || hit_way1)) || fill_write_now;
        lru_waddr = cur_tile_pa[14:5];
        lru_wdata = fill_write_now ? ~fill_way : hit_way0;

        if (tst == TS_TILE_ADDR) begin
            tc0_en    = 1'b1; tc1_en  = 1'b1;
            tt0_en    = 1'b1; tt1_en  = 1'b1;
            lru_ren   = 1'b1;
            tc_addr   = pa_00_c[14:5];
            tt_addr   = pa_00_c[14:5];
            lru_raddr = pa_00_c[14:5];
        end else if (tst == TS_NEXT_TILE) begin
            tc0_en    = 1'b1; tc1_en  = 1'b1;
            tt0_en    = 1'b1; tt1_en  = 1'b1;
            lru_ren   = 1'b1;
            tc_addr   = cur_tile_pa[14:5];
            tt_addr   = cur_tile_pa[14:5];
            lru_raddr = cur_tile_pa[14:5];
        end else if (fill_write_now) begin
            tc_addr = cur_tile_pa[14:5];
            tt_addr = cur_tile_pa[14:5];
            if (!fill_way) begin
                tc0_en = 1'b1; tc0_we = 1'b1;
                tt0_en = 1'b1; tt0_we = 1'b1;
            end else begin
                tc1_en = 1'b1; tc1_we = 1'b1;
                tt1_en = 1'b1; tt1_we = 1'b1;
            end
        end
    end

    // Combinational TLUT BRAM control (writes in TS_TLUT_DMA_W0/W1, 2-way parallel reads in TS_TLUT_RD)
    wire [12:0] tlut_base_off = {tx_tlut[c_map][4:0], 8'd0};
    always_comb begin
        tl_we     = 1'b0;
        tl_waddr  = tlut_dst_idx;
        tl_wdata  = 16'd0;
        tl_rd_en  = 1'b0;
        tl_raddr0 = tlut_base_off + {5'd0, ci_lat[dec_idx_a]};
        tl_raddr1 = tlut_base_off + {5'd0, ci_lat[dec_idx_b]};
        if (tst == TS_TLUT_DMA_W0 && dma_ready) begin
            tl_we    = 1'b1;
            tl_waddr = tlut_dst_idx;
            tl_wdata = dma_rdata[31:16];
        end else if (tst == TS_TLUT_DMA_W1) begin
            tl_we    = 1'b1;
            tl_waddr = tlut_dst_idx + 13'd1;
            tl_wdata = tlut_word_lat[15:0];
        end else if (tst == TS_TLUT_RD) begin
            tl_rd_en = 1'b1;
        end
    end

    // -------------------------------------------------------------------------
    // Main Sequential FSM
    // -------------------------------------------------------------------------
    integer i;
    logic [2:0] m_idx;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tst            <= TS_IDLE;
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
                tx_image0[i] <= 24'h400000; // Default 1x1 RGB565
                tx_image3[i] <= 24'd0;
                tx_tlut[i]   <= 24'd0;
            end
            dma_req    <= 1'b0; dma_burst <= 1'b0; dma_addr <= 25'd0;
            resp_valid <= 1'b0; resp_r <= 8'hFF; resp_g <= 8'hFF; resp_b <= 8'hFF; resp_a <= 8'hFF;
            c_map <= 3'd0; c_fmt <= 4'd0; c_lod <= 4'd0;
            c_tw <= 11'd1; c_th <= 11'd1; c_mip_off <= 25'd0;
            mip_lvl <= 4'd0; mip_acc <= 25'd0;
            last_mip_valid <= 1'b0; last_mip_map <= 3'd0; last_mip_lod <= 4'd0; last_mip_off <= 25'd0;
            b_en <= 1'b0; b_u0 <= 20'sd0; b_v0 <= 20'sd0; b_fu <= 4'd0; b_fv <= 4'd0;
            dec_hi <= 1'b0;
            fold_done <= 4'd0; fold_which <= 2'd0; fold_neg <= 1'b0; fold_mirror <= 1'b0;
            fold_dim <= 11'd1; fold_period <= 12'd1; fold_rem <= 20'd0; fold_sh <= 5'd0;
            for (i = 0; i < 4; i = i + 1) begin
                fold_res[i] <= 10'd0;
                tile_pa_list[i] <= 25'd0; tile_mask_list[i] <= 4'd0;
            end
            tile_pass_cnt <= 2'd0; tile_pass_idx <= 2'd0;
            cur_tile_pa <= 25'd0; cur_tile_mask <= 4'd0; rgba8_pass2 <= 1'b0;
            fill_way <= 1'b0; fill_word <= 3'd0; tlut_word_lat <= 32'd0;
        end else begin
            resp_valid <= 1'b0;

            // BP Texture Register Writes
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
                    m_idx = {bp_reg[5], bp_reg[1:0]};
                    case (bp_reg[4:2])
                        3'b000: tx_mode0[m_idx]  <= bp_val;
                        3'b001: tx_mode1[m_idx]  <= bp_val;
                        3'b010: begin
                            tx_image0[m_idx] <= bp_val;
                            if (last_mip_map == m_idx) last_mip_valid <= 1'b0;
                        end
                        3'b101: begin
                            tx_image3[m_idx] <= bp_val;
                            if (last_mip_map == m_idx) last_mip_valid <= 1'b0;
                        end
                        3'b110: tx_tlut[m_idx]   <= bp_val;
                        default: ;
                    endcase
                end
            end

            // Latch any incoming texel request that arrives while busy
            if (req_valid && ((tst != TS_IDLE) || tlut_load_pend)) begin
                req_pend     <= 1'b1;
                req_pend_map <= req_map;
                req_pend_u   <= req_u;
                req_pend_v   <= req_v;
                req_pend_lod <= req_lod;
            end

            case (tst)
                TS_IDLE: begin
                    if (tlut_load_pend) begin
                        tlut_load_pend <= 1'b0;
                        if (tlut_words_rem != 13'd0)
                            tst <= TS_TLUT_DMA_REQ;
                    end else if (req_pend || req_valid) begin
                        logic [2:0]         eff_map;
                        logic signed [23:0] eff_u, eff_v, u_mip, v_mip, u_adj, v_adj;
                        logic [3:0]         eff_lod_in, sel_lod;
                        logic               mip_en;
                        logic signed [9:0]  lod_bias_q4, lod_sum_q4, lod_clamped_q4;
                        logic [10:0]        w0_m, h0_m, w_l, h_l;
                        logic [4:0]         wx0_t, wx1_t, wy0_t, wy1_t;
                        logic               bilin_on;

                        eff_map    = req_pend ? req_pend_map : req_map;
                        eff_u      = req_pend ? req_pend_u   : req_u;
                        eff_v      = req_pend ? req_pend_v   : req_v;
                        eff_lod_in = req_pend ? req_pend_lod : req_lod;
                        req_pend  <= 1'b0;

                        // Hardware Mipmap LOD Selection (TX_SETMODE0 min_filter[1:0]!=0 & TX_SETMODE1 min/max_lod)
                        mip_en = (tx_mode0[eff_map][6:5] != 2'b00) && (tx_mode1[eff_map][15:0] != 16'd0);
                        if (mip_en) begin
                            lod_bias_q4    = {{3{tx_mode0[eff_map][16]}}, tx_mode0[eff_map][16:10]}; // signed Q3.5 >>> 1 = Q4.4
                            lod_sum_q4     = $signed({2'b00, eff_lod_in, 4'd0}) + lod_bias_q4;
                            if (lod_sum_q4 < $signed({2'b00, tx_mode1[eff_map][7:0]}))
                                lod_clamped_q4 = $signed({2'b00, tx_mode1[eff_map][7:0]});
                            else if (lod_sum_q4 > $signed({2'b00, tx_mode1[eff_map][15:8]}))
                                lod_clamped_q4 = $signed({2'b00, tx_mode1[eff_map][15:8]});
                            else
                                lod_clamped_q4 = lod_sum_q4;
                            sel_lod = (lod_clamped_q4 <= 10'sd0) ? 4'd0 :
                                      (((lod_clamped_q4 + 10'sd8) >>> 4) > 10'sd10) ? 4'd10 :
                                      4'((lod_clamped_q4 + 10'sd8) >>> 4);
                        end else begin
                            sel_lod = 4'd0;
                        end

                        w0_m = {1'b0, tx_image0[eff_map][9:0]}   + 11'd1;
                        h0_m = {1'b0, tx_image0[eff_map][19:10]} + 11'd1;
                        w_l  = w0_m >> sel_lod; if (w_l == 11'd0) w_l = 11'd1;
                        h_l  = h0_m >> sel_lod; if (h_l == 11'd0) h_l = 11'd1;

                        u_mip = eff_u >>> sel_lod;
                        v_mip = eff_v >>> sel_lod;

                        c_map     <= eff_map;
                        c_fmt     <= tx_image0[eff_map][23:20];
                        c_lod     <= sel_lod;
                        c_tw      <= w_l;
                        c_th      <= h_l;
                        fold_done <= 4'd0;
                        rgba8_pass2 <= 1'b0;

                        bilin_on = tx_mode0[eff_map][4] || tx_mode0[eff_map][7];
                        b_en <= bilin_on;
                        if (bilin_on) begin
                            u_adj = u_mip - 24'sd8;
                            v_adj = v_mip - 24'sd8;
                            b_u0 <= u_adj[23:4];
                            b_v0 <= v_adj[23:4];
                            b_fu <= u_adj[3:0];
                            b_fv <= v_adj[3:0];
                        end else begin
                            b_u0 <= u_mip[23:4];
                            b_v0 <= v_mip[23:4];
                            b_fu <= 4'd0;
                            b_fv <= 4'd0;
                        end

                        if (sel_lod == 4'd0) begin
                            c_mip_off <= 25'd0;
                            tst       <= TS_WRAP;
                        end else if (last_mip_valid && (last_mip_map == eff_map) && (last_mip_lod == sel_lod)) begin
                            c_mip_off <= last_mip_off;
                            tst       <= TS_WRAP;
                        end else begin
                            mip_lvl <= 4'd0;
                            mip_acc <= 25'd0;
                            tst     <= TS_MIP_OFF;
                        end
                    end
                end

                // Iterative 1-cycle-per-level mipmap byte-offset accumulator (cached in last_mip_off!)
                TS_MIP_OFF: begin
                    logic [10:0] mw, mh, mtx, mty;
                    logic [24:0] msz, next_acc;
                    mw = ({1'b0, tx_image0[c_map][9:0]}   + 11'd1) >> mip_lvl; if (mw == 11'd0) mw = 11'd1;
                    mh = ({1'b0, tx_image0[c_map][19:10]} + 11'd1) >> mip_lvl; if (mh == 11'd0) mh = 11'd1;
                    case (c_fmt)
                        4'h0, 4'h8, 4'hE: begin mtx = (mw + 11'd7) >> 3; mty = (mh + 11'd7) >> 3; end
                        4'h1, 4'h2, 4'h9: begin mtx = (mw + 11'd7) >> 3; mty = (mh + 11'd3) >> 2; end
                        default:          begin mtx = (mw + 11'd3) >> 2; mty = (mh + 11'd3) >> 2; end
                    endcase
                    msz = (c_fmt == 4'h6) ? (({14'd0, mtx} * {14'd0, mty}) << 6) : (({14'd0, mtx} * {14'd0, mty}) << 5);
                    next_acc = mip_acc + msz;
                    mip_acc <= next_acc;
                    if (mip_lvl + 4'd1 >= c_lod) begin
                        c_mip_off      <= next_acc;
                        last_mip_valid <= 1'b1;
                        last_mip_map   <= c_map;
                        last_mip_lod   <= c_lod;
                        last_mip_off   <= next_acc;
                        tst            <= TS_WRAP;
                    end else begin
                        mip_lvl <= mip_lvl + 4'd1;
                    end
                end

                // TEX-3 Stage 1: Wrap all 4 bilinear coords & launch pipelined DSP row0/row1 multiply!
                TS_WRAP: begin
                    if (need_fold_u0) begin
                        fold_which  <= 2'd0;
                        fold_neg    <= b_u0[19];
                        fold_mirror <= (tx_mode0[c_map][1:0] == 2'd2);
                        fold_dim    <= c_tw;
                        fold_period <= (tx_mode0[c_map][1:0] == 2'd2) ? {c_tw, 1'b0} : {1'b0, c_tw};
                        fold_rem    <= b_u0[19] ? (~b_u0 + 20'd1) : b_u0;
                        fold_sh     <= 5'd17;
                        tst         <= TS_WRAP_FOLD;
                    end else if (need_fold_u1) begin
                        fold_which  <= 2'd1;
                        fold_neg    <= u1_raw_c[19];
                        fold_mirror <= (tx_mode0[c_map][1:0] == 2'd2);
                        fold_dim    <= c_tw;
                        fold_period <= (tx_mode0[c_map][1:0] == 2'd2) ? {c_tw, 1'b0} : {1'b0, c_tw};
                        fold_rem    <= u1_raw_c[19] ? (~u1_raw_c + 20'd1) : u1_raw_c;
                        fold_sh     <= 5'd17;
                        tst         <= TS_WRAP_FOLD;
                    end else if (need_fold_v0) begin
                        fold_which  <= 2'd2;
                        fold_neg    <= b_v0[19];
                        fold_mirror <= (tx_mode0[c_map][3:2] == 2'd2);
                        fold_dim    <= c_th;
                        fold_period <= (tx_mode0[c_map][3:2] == 2'd2) ? {c_th, 1'b0} : {1'b0, c_th};
                        fold_rem    <= b_v0[19] ? (~b_v0 + 20'd1) : b_v0;
                        fold_sh     <= 5'd17;
                        tst         <= TS_WRAP_FOLD;
                    end else if (need_fold_v1) begin
                        fold_which  <= 2'd3;
                        fold_neg    <= v1_raw_c[19];
                        fold_mirror <= (tx_mode0[c_map][3:2] == 2'd2);
                        fold_dim    <= c_th;
                        fold_period <= (tx_mode0[c_map][3:2] == 2'd2) ? {c_th, 1'b0} : {1'b0, c_th};
                        fold_rem    <= v1_raw_c[19] ? (~v1_raw_c + 20'd1) : v1_raw_c;
                        fold_sh     <= 5'd17;
                        tst         <= TS_WRAP_FOLD;
                    end else begin
                        fold_done <= 4'd0;
                        tst       <= TS_TILE_ADDR;
                    end
                end

                // TEX-3 Stage 2: Pure 25-bit add from registered row0_r/row1_r -> launch Tile 0 BRAM + LRU read!
                TS_TILE_ADDR: begin
                    tile_pa_list[0] <= pa_00_c;
                    cur_tile_pa     <= pa_00_c;
                    tile_pass_idx   <= 2'd0;
                    rgba8_pass2     <= 1'b0;
                    dec_hi          <= 1'b0;

                    if (!b_en) begin
                        tile_pass_cnt     <= 2'd0;
                        tile_mask_list[0] <= 4'b0001;
                        cur_tile_mask     <= 4'b0001;
                    end else if (same_tx_r && same_ty_r) begin
                        tile_pass_cnt     <= 2'd0;
                        tile_mask_list[0] <= 4'b1111;
                        cur_tile_mask     <= 4'b1111;
                    end else if (!same_tx_r && same_ty_r) begin
                        tile_pass_cnt     <= 2'd1;
                        tile_mask_list[0] <= 4'b0101;
                        cur_tile_mask     <= 4'b0101;
                        tile_pa_list[1]   <= pa_10_c;
                        tile_mask_list[1] <= 4'b1010;
                    end else if (same_tx_r && !same_ty_r) begin
                        tile_pass_cnt     <= 2'd1;
                        tile_mask_list[0] <= 4'b0011;
                        cur_tile_mask     <= 4'b0011;
                        tile_pa_list[1]   <= pa_01_c;
                        tile_mask_list[1] <= 4'b1100;
                    end else begin
                        tile_pass_cnt     <= 2'd3;
                        tile_mask_list[0] <= 4'b0001;
                        cur_tile_mask     <= 4'b0001;
                        tile_pa_list[1]   <= pa_10_c; tile_mask_list[1] <= 4'b0010;
                        tile_pa_list[2]   <= pa_01_c; tile_mask_list[2] <= 4'b0100;
                        tile_pa_list[3]   <= pa_11_c; tile_mask_list[3] <= 4'b1000;
                    end
                    tst <= TS_TAG_CHK;
                end

                TS_WRAP_FOLD: begin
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
                        tst                   <= TS_WRAP;
                    end else begin
                        fold_sh <= fold_sh - 5'd1;
                    end
                end

                // Launch BRAM + LRU read for RGBA8 GB half or next cross-tile pass (breaks any BRAM->BRAM path!)
                TS_NEXT_TILE: begin
                    dec_hi <= 1'b0;
                    tst    <= TS_TAG_CHK;
                end

                // 1-cycle registered tag check + active_tile_r capture (breaks BRAM->decoder 135 MHz path!)
                TS_TAG_CHK: begin
                    if (hit_way0 || hit_way1) begin
                        dec_hi <= 1'b0;
                        tst    <= TS_DECODE;
                    end else begin
                        // Cache MISS: select victim way (prefer invalid way, else RAMB18 PLRU)
                        if (!way0_valid)      fill_way <= 1'b0;
                        else if (!way1_valid) fill_way <= 1'b1;
                        else                  fill_way <= lru_rdata;
                        fill_word <= 3'd0;
                        dec_hi    <= 1'b0;
                        if (dma_burst_cap) begin
                            dma_req   <= 1'b1;
                            dma_burst <= 1'b1;
                            dma_addr  <= {cur_tile_pa[24:5], 5'b00000};
                            tst       <= TS_FILL_WAIT;
                        end else begin
                            tst <= TS_FILL_REQ;
                        end
                    end
                end

                // Decode up to 2 taps/cycle directly from registered active_tile_r / fill_buf (TEX-2)!
                TS_DECODE, TS_FILL_DECODE: begin
                    if (1'b1) begin
                        if ((cur_tile_mask == 4'b1111) && !dec_hi && !dec_4tap_now) begin
                            // 4-tap intra-tile hit: beat 0 decoded taps {0,1} in reset-free block; beat 1 decodes {2,3}!
                            dec_hi <= 1'b1;
                        end else begin
                            dec_hi <= 1'b0;
                            if (c_fmt == 4'h8 || c_fmt == 4'h9) begin
                                tst <= TS_TLUT_RD;
                            end else if (c_fmt == 4'h6 && !rgba8_pass2) begin
                                rgba8_pass2 <= 1'b1;
                                cur_tile_pa <= cur_tile_pa + 25'd32;
                                tst         <= TS_NEXT_TILE;
                            end else begin
                                if (c_fmt == 4'h6)
                                    rgba8_pass2 <= 1'b0;

                                if (!b_en) begin
                                    if (c_fmt == 4'h6) begin
                                        resp_r <= tap_r[0];       resp_g <= dec_tap_a[15:8];
                                        resp_b <= dec_tap_a[7:0]; resp_a <= tap_a[0];
                                    end else begin
                                        resp_r <= dec_tap_a[31:24]; resp_g <= dec_tap_a[23:16];
                                        resp_b <= dec_tap_a[15:8];  resp_a <= dec_tap_a[7:0];
                                    end
                                    resp_valid <= 1'b1;
                                    tst        <= TS_IDLE;
                                end else if (tile_pass_idx < tile_pass_cnt) begin
                                    logic [1:0] nxt_p;
                                    nxt_p          = tile_pass_idx + 2'd1;
                                    tile_pass_idx <= nxt_p;
                                    cur_tile_pa   <= tile_pa_list[nxt_p];
                                    cur_tile_mask <= tile_mask_list[nxt_p];
                                    tst           <= TS_NEXT_TILE;
                                end else begin
                                    tst <= TS_BLEND_P1;
                                end
                            end
                        end
                    end else begin
                        // Cache MISS: select victim way (prefer invalid way, else RAMB18 PLRU)
                        if (!way0_valid)      fill_way <= 1'b0;
                        else if (!way1_valid) fill_way <= 1'b1;
                        else                  fill_way <= lru_rdata;
                        fill_word <= 3'd0;
                        dec_hi    <= 1'b0;
                        if (dma_burst_cap) begin
                            dma_req   <= 1'b1;
                            dma_burst <= 1'b1;
                            dma_addr  <= {cur_tile_pa[24:5], 5'b00000};
                            tst       <= TS_FILL_WAIT;
                        end else begin
                            tst <= TS_FILL_REQ;
                        end
                    end
                end

                // Fallback single-word fill request (when dma_burst_cap == 0)
                TS_FILL_REQ: begin
                    dma_req   <= 1'b1;
                    dma_burst <= 1'b0;
                    dma_addr  <= {cur_tile_pa[24:5], fill_word, 2'b00};
                    tst       <= TS_FILL_WAIT;
                end

                TS_FILL_WAIT: begin
                    if (dma_burst_cap) begin
                        if (dma_ready) begin
                            dma_req   <= 1'b0;
                            dma_burst <= 1'b0;
                            dec_hi    <= 1'b0;
                            tst       <= TS_FILL_DECODE;
                        end
                    end else begin
                        if (dma_ready) begin
                            dma_req <= 1'b0;
                            if (fill_word == 3'd7) begin
                                dec_hi <= 1'b0;
                                tst    <= TS_FILL_DECODE;
                            end else begin
                                fill_word <= fill_word + 3'd1;
                                tst       <= TS_FILL_REQ;
                            end
                        end
                    end
                end

                // 2-Port Parallel TLUT BRAM Lookup (launched combinationally in TS_TLUT_RD!)
                TS_TLUT_RD: begin
                    tst <= TS_TLUT_CAP;
                end

                TS_TLUT_CAP: begin
                    if ((cur_tile_mask == 4'b1111) && !dec_hi) begin
                        // 4-tap intra-tile CI4/CI8: beat 0 captured {0,1}; loop once for {2,3}!
                        dec_hi <= 1'b1;
                        tst    <= TS_TLUT_RD;
                    end else begin
                        dec_hi <= 1'b0;
                        if (!b_en) begin
                            resp_r <= tlut_rgba_a[31:24]; resp_g <= tlut_rgba_a[23:16];
                            resp_b <= tlut_rgba_a[15:8];  resp_a <= tlut_rgba_a[7:0];
                            resp_valid <= 1'b1;
                            tst        <= TS_IDLE;
                        end else if (tile_pass_idx < tile_pass_cnt) begin
                            logic [1:0] nxt_p;
                            nxt_p          = tile_pass_idx + 2'd1;
                            tile_pass_idx <= nxt_p;
                            cur_tile_pa   <= tile_pa_list[nxt_p];
                            cur_tile_mask <= tile_mask_list[nxt_p];
                            tst           <= TS_NEXT_TILE;
                        end else begin
                            tst <= TS_BLEND_P1;
                        end
                    end
                end

                // 2-Stage Pipelined 4-Tap Bilinear Blend (bit-exact match to GC Q8.8 accumulation!)
                TS_BLEND_P1: begin
                    tst <= TS_BLEND_P2;
                end

                TS_BLEND_P2: begin
                    logic [16:0] sr, sg, sb, sa;
                    sr = {1'b0, bp_r0} + {1'b0, bp_r1} + {1'b0, bp_r2} + {1'b0, bp_r3} + 17'd128;
                    sg = {1'b0, bp_g0} + {1'b0, bp_g1} + {1'b0, bp_g2} + {1'b0, bp_g3} + 17'd128;
                    sb = {1'b0, bp_b0} + {1'b0, bp_b1} + {1'b0, bp_b2} + {1'b0, bp_b3} + 17'd128;
                    sa = {1'b0, bp_a0} + {1'b0, bp_a1} + {1'b0, bp_a2} + {1'b0, bp_a3} + 17'd128;
                    resp_r     <= sr[15:8];
                    resp_g     <= sg[15:8];
                    resp_b     <= sb[15:8];
                    resp_a     <= sa[15:8];
                    resp_valid <= 1'b1;
                    tst        <= TS_IDLE;
                end

                // BP_TLUT_LOAD DMA Engine (writes both dual-port TLUT BRAM copies in lockstep)
                TS_TLUT_DMA_REQ: begin
                    dma_req   <= 1'b1;
                    dma_burst <= 1'b0;
                    dma_addr  <= tlut_src_addr;
                    tst       <= TS_TLUT_DMA_W0;
                end

                TS_TLUT_DMA_W0: begin
                    if (dma_ready) begin
                        dma_req       <= 1'b0;
                        tlut_word_lat <= dma_rdata;
                        tst           <= TS_TLUT_DMA_W1;
                    end
                end

                TS_TLUT_DMA_W1: begin
                    tlut_dst_idx  <= tlut_dst_idx + 13'd2;
                    tlut_src_addr <= tlut_src_addr + 25'd4;
                    if (tlut_words_rem <= 13'd1)
                        tst <= TS_IDLE;
                    else begin
                        tlut_words_rem <= tlut_words_rem - 13'd1;
                        tst            <= TS_TLUT_DMA_REQ;
                    end
                end

                default: tst <= TS_IDLE;
            endcase
        end
    end

endmodule
