// flipper_gx_tex.sv — 100% PL GameCube Flipper Fast Texture Unit (Batch 10a / GX-T1)
// Supports ALL commercial Nintendo GameCube formats natively in PL RTL:
//   I4 (0), I8 (1), IA4 (2), IA8 (3), RGB565 (4), RGB5A3 (5), RGBA8 (6), CI4 (8), CI8 (9), CMPR/S3TC (14)!
// Batch 10a / GX-T1 upgrades:
//   - 4R1W Dual-TDP Mirrored 64 KB Tile Cache + Tag BRAM with DO_REG=1 output register stage (T2B):
//       Copy 0 serves Ports 0 & 1; Copy 1 serves Ports 2 & 3; fill_write_now broadcasts identically to both copies.
//   - 32B formats (fmt != 6): 100% of same-tile, H/V cross-tile, AND 4-tile corner hits execute at II=1!
//   - RGBA8 (fmt == 6): same-tile & H/V cross-tile hits execute at II=1; 4-tile corners use a 2-beat micro-split at T1->T2.
//   - 4-Port Mirrored TLUT BRAM (u_tl01 + u_tl23) with inline stage T4B so CI4/CI8 hits execute at II=1 with uniform latency.
//   - Unified Replay-on-Miss FSM: deletes legacy SLOW_DECODE/SLOW_FILL_DECODE/SLOW_TLUT_*/SLOW_EMIT slow-path FSM;
//       re-checks tags before every sequential fill (never installs duplicate PA in both ways, pins co-resident set taps).
//   - 135 MHz Timing Fix (#2 chip critical path eliminated): T2B->T3 does only tag compare + 2:1 way-select + 64-bit word
//       extraction (t3_word[0:3]); T4 decodes from 64-bit regs; T4B resolves TLUT; T5 feeds 16x reset-free DSP48E2s directly.
`timescale 1ns / 1ps

// 32 KB (1024 x 256-bit) True Dual-Port Tile BRAM with DO_REG=1 (8 x RAMB36E2 in 1024x36 TDP NO_CHANGE mode)
module tex_cache_way_tdp_bram (
    input  logic         clk,
    input  logic         en_a,
    input  logic         we_a,
    input  logic [9:0]   addr_a,
    input  logic [255:0] wdata_a,
    input  logic         oreg_ce_a,
    output logic [255:0] rdata_a,
    input  logic         en_b,
    input  logic [9:0]   addr_b,
    input  logic         oreg_ce_b,
    output logic [255:0] rdata_b
);
    (* ram_style = "block" *) logic [255:0] mem [0:1023];
    logic [255:0] rd_a_s0, rd_b_s0;

    always_ff @(posedge clk) begin
        if (en_a) begin
            if (we_a) mem[addr_a] <= wdata_a;
            else      rd_a_s0     <= mem[addr_a];
        end
        if (oreg_ce_a)
            rdata_a <= rd_a_s0;
    end

    always_ff @(posedge clk) begin
        if (en_b)
            rd_b_s0 <= mem[addr_b];
        if (oreg_ce_b)
            rdata_b <= rd_b_s0;
    end
endmodule

// 1024 x 32-bit True Dual-Port Tag BRAM with DO_REG=1 (1 x RAMB36E2 TDP NO_CHANGE mode):
// Format: {valid[31], epoch[30:11], tag[10:1], 1'b0}
module tex_tag_way_tdp_bram (
    input  logic        clk,
    input  logic        en_a,
    input  logic        we_a,
    input  logic [9:0]  addr_a,
    input  logic [31:0] wdata_a,
    input  logic        oreg_ce_a,
    output logic [31:0] rdata_a,
    input  logic        en_b,
    input  logic [9:0]  addr_b,
    input  logic        oreg_ce_b,
    output logic [31:0] rdata_b
);
    (* ram_style = "block" *) logic [31:0] mem [0:1023];
    logic [31:0] rd_a_s0, rd_b_s0;

    always_ff @(posedge clk) begin
        if (en_a) begin
            if (we_a) mem[addr_a] <= wdata_a;
            else      rd_a_s0     <= mem[addr_a];
        end
        if (oreg_ce_a)
            rdata_a <= rd_a_s0;
    end

    always_ff @(posedge clk) begin
        if (en_b)
            rd_b_s0 <= mem[addr_b];
        if (oreg_ce_b)
            rdata_b <= rd_b_s0;
    end
endmodule

// 16 KB (8192 x 16-bit) True Dual-Port TLUT BRAM (4 x RAMB36E2 in TDP NO_CHANGE mode)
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
            else    rdata_a <= mem[pa];
        end
    end
    always_ff @(posedge clk) begin
        if (en_b)
            rdata_b <= mem[addr_b];
    end
endmodule

// 1024 x 1-bit Synchronous PLRU BRAM (1 x RAMB18E2 SDP)
module tex_lru_bram (
    input  logic       clk,
    input  logic       we,
    input  logic [9:0] waddr,
    input  logic       wdata,
    input  logic       ren,
    input  logic [9:0] raddr,
    output logic       rdata
);
    (* ram_style = "distributed" *) logic mem [0:1023]; // RAM-R3: -0.5 BRAM36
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
    (* ram_style = "distributed" *) logic [24:0] mem [0:127]; // RAM-R4: -0.5 BRAM36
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

    // 2-Way Set-Associative PLRU replacement bit in 1 x RAMB18E2 (registered hit update -> zero BRAM->BRAM paths!)
    logic        lru_we, lru_wdata, lru_ren, lru_rdata;
    logic [9:0]  lru_waddr, lru_raddr;
    logic        lru_upd_v, lru_upd_way;
    logic [9:0]  lru_upd_addr;

    tex_lru_bram u_lru_bram (
        .clk(clk), .we(lru_we), .waddr(lru_waddr), .wdata(lru_wdata),
        .ren(lru_ren), .raddr(lru_raddr), .rdata(lru_rdata)
    );

    // Pending TLUT load command & 4-entry Registered Ingress Skid FIFO (Batch 11a: Pure-FF req_ready!)
    logic               tlut_load_pend;
    logic [2:0]         sk_map [0:3];
    logic signed [23:0] sk_u   [0:3];
    logic signed [23:0] sk_v   [0:3];
    logic [3:0]         sk_lod [0:3];
    logic [1:0]         sk_wr_ptr, sk_rd_ptr;
    logic [2:0]         sk_cnt;
    (* MAX_FANOUT = 32 *) logic req_ready_r;
    logic [12:0] tlut_dst_idx;
    logic [12:0] tlut_words_rem;
    logic [24:0] tlut_src_addr;

    // -------------------------------------------------------------------------
    // GX-T1: 4R1W Dual-TDP Mirrored 64 KB Tile Cache + Tag BRAMs (DO_REG=1)
    //   Copy 0 serves Ports 0 (A) & 1 (B); Copy 1 serves Ports 2 (A) & 3 (B).
    //   fill_write_now broadcasts identically to Port A of both copies!
    // -------------------------------------------------------------------------
    logic         tc0_c0_en_a, tc0_c0_we_a, tc0_c0_oreg_a, tc0_c0_en_b, tc0_c0_oreg_b;
    logic         tc0_c1_en_a, tc0_c1_we_a, tc0_c1_oreg_a, tc0_c1_en_b, tc0_c1_oreg_b;
    logic         tc1_c0_en_a, tc1_c0_we_a, tc1_c0_oreg_a, tc1_c0_en_b, tc1_c0_oreg_b;
    logic         tc1_c1_en_a, tc1_c1_we_a, tc1_c1_oreg_a, tc1_c1_en_b, tc1_c1_oreg_b;
    logic [9:0]   bram_addr_p0, bram_addr_p1, bram_addr_p2, bram_addr_p3;
    logic [255:0] tc_wdata;
    logic [255:0] tc0_rdata [0:3];
    logic [255:0] tc1_rdata [0:3];

    tex_cache_way_tdp_bram u_tc0_c0 (
        .clk(clk),
        .en_a(tc0_c0_en_a), .we_a(tc0_c0_we_a), .addr_a(bram_addr_p0), .wdata_a(tc_wdata),
        .oreg_ce_a(tc0_c0_oreg_a), .rdata_a(tc0_rdata[0]),
        .en_b(tc0_c0_en_b), .addr_b(bram_addr_p1),
        .oreg_ce_b(tc0_c0_oreg_b), .rdata_b(tc0_rdata[1])
    );
    tex_cache_way_tdp_bram u_tc0_c1 (
        .clk(clk),
        .en_a(tc0_c1_en_a), .we_a(tc0_c1_we_a), .addr_a(bram_addr_p2), .wdata_a(tc_wdata),
        .oreg_ce_a(tc0_c1_oreg_a), .rdata_a(tc0_rdata[2]),
        .en_b(tc0_c1_en_b), .addr_b(bram_addr_p3),
        .oreg_ce_b(tc0_c1_oreg_b), .rdata_b(tc0_rdata[3])
    );
    tex_cache_way_tdp_bram u_tc1_c0 (
        .clk(clk),
        .en_a(tc1_c0_en_a), .we_a(tc1_c0_we_a), .addr_a(bram_addr_p0), .wdata_a(tc_wdata),
        .oreg_ce_a(tc1_c0_oreg_a), .rdata_a(tc1_rdata[0]),
        .en_b(tc1_c0_en_b), .addr_b(bram_addr_p1),
        .oreg_ce_b(tc1_c0_oreg_b), .rdata_b(tc1_rdata[1])
    );
    tex_cache_way_tdp_bram u_tc1_c1 (
        .clk(clk),
        .en_a(tc1_c1_en_a), .we_a(tc1_c1_we_a), .addr_a(bram_addr_p2), .wdata_a(tc_wdata),
        .oreg_ce_a(tc1_c1_oreg_a), .rdata_a(tc1_rdata[2]),
        .en_b(tc1_c1_en_b), .addr_b(bram_addr_p3),
        .oreg_ce_b(tc1_c1_oreg_b), .rdata_b(tc1_rdata[3])
    );

    logic        tt0_c0_en_a, tt0_c0_we_a, tt0_c0_oreg_a, tt0_c0_en_b, tt0_c0_oreg_b;
    logic        tt0_c1_en_a, tt0_c1_we_a, tt0_c1_oreg_a, tt0_c1_en_b, tt0_c1_oreg_b;
    logic        tt1_c0_en_a, tt1_c0_we_a, tt1_c0_oreg_a, tt1_c0_en_b, tt1_c0_oreg_b;
    logic        tt1_c1_en_a, tt1_c1_we_a, tt1_c1_oreg_a, tt1_c1_en_b, tt1_c1_oreg_b;
    logic [31:0] tt_wdata;
    logic [31:0] tt0_rdata [0:3];
    logic [31:0] tt1_rdata [0:3];

    tex_tag_way_tdp_bram u_tt0_c0 (
        .clk(clk),
        .en_a(tt0_c0_en_a), .we_a(tt0_c0_we_a), .addr_a(bram_addr_p0), .wdata_a(tt_wdata),
        .oreg_ce_a(tt0_c0_oreg_a), .rdata_a(tt0_rdata[0]),
        .en_b(tt0_c0_en_b), .addr_b(bram_addr_p1),
        .oreg_ce_b(tt0_c0_oreg_b), .rdata_b(tt0_rdata[1])
    );
    tex_tag_way_tdp_bram u_tt0_c1 (
        .clk(clk),
        .en_a(tt0_c1_en_a), .we_a(tt0_c1_we_a), .addr_a(bram_addr_p2), .wdata_a(tt_wdata),
        .oreg_ce_a(tt0_c1_oreg_a), .rdata_a(tt0_rdata[2]),
        .en_b(tt0_c1_en_b), .addr_b(bram_addr_p3),
        .oreg_ce_b(tt0_c1_oreg_b), .rdata_b(tt0_rdata[3])
    );
    tex_tag_way_tdp_bram u_tt1_c0 (
        .clk(clk),
        .en_a(tt1_c0_en_a), .we_a(tt1_c0_we_a), .addr_a(bram_addr_p0), .wdata_a(tt_wdata),
        .oreg_ce_a(tt1_c0_oreg_a), .rdata_a(tt1_rdata[0]),
        .en_b(tt1_c0_en_b), .addr_b(bram_addr_p1),
        .oreg_ce_b(tt1_c0_oreg_b), .rdata_b(tt1_rdata[1])
    );
    tex_tag_way_tdp_bram u_tt1_c1 (
        .clk(clk),
        .en_a(tt1_c1_en_a), .we_a(tt1_c1_we_a), .addr_a(bram_addr_p2), .wdata_a(tt_wdata),
        .oreg_ce_a(tt1_c1_oreg_a), .rdata_a(tt1_rdata[2]),
        .en_b(tt1_c1_en_b), .addr_b(bram_addr_p3),
        .oreg_ce_b(tt1_c1_oreg_b), .rdata_b(tt1_rdata[3])
    );

    // GX-T1: 4-Port Mirrored TLUT BRAM (u_tl01 + u_tl23 = 8 x RAMB36E2; writes broadcast identically to both!)
    logic        tl_we, tl_rd_en;
    logic [12:0] tl_waddr;
    logic [15:0] tl_wdata;
    logic [12:0] tl_raddr [0:3];
    logic [15:0] tl_rdata [0:3];

    tex_tlut_dp_bram u_tl01 (
        .clk(clk), .we(tl_we), .waddr(tl_waddr), .wdata(tl_wdata),
        .en_a(tl_rd_en), .addr_a(tl_raddr[0]), .rdata_a(tl_rdata[0]),
        .en_b(tl_rd_en), .addr_b(tl_raddr[1]), .rdata_b(tl_rdata[1])
    );
    tex_tlut_dp_bram u_tl23 (
        .clk(clk), .we(tl_we), .waddr(tl_waddr), .wdata(tl_wdata),
        .en_a(tl_rd_en), .addr_a(tl_raddr[2]), .rdata_a(tl_rdata[2]),
        .en_b(tl_rd_en), .addr_b(tl_raddr[3]), .rdata_b(tl_rdata[3])
    );

    // -------------------------------------------------------------------------
    // Color & Narrow 64-Bit Sub-Block Tile Decode Helpers (135 MHz Timing-Clean)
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

    // T2B->T3 helper: extract 64-bit sub-block from 256-bit tile (4:1 mux = 1 LUT6 level!)
    function automatic logic [63:0] extract_word64(
        input logic [255:0] tile,
        input logic [3:0]   fmt,
        input logic [2:0]   bx,
        input logic [2:0]   by
    );
        logic [1:0] qidx;
        begin
            case (fmt)
                4'h0, 4'h8: qidx = by[2:1];          // I4, CI4: 8x8 -> 32b/row, 64b holds 2 rows
                4'hE:       qidx = {by[2], bx[2]};   // CMPR: 4x 64-bit sub-blocks
                default:    qidx = by[1:0];          // I8, IA4, IA8, RGB565, RGB5A3, CI8: 4 rows x 64b
            endcase
            extract_word64 = tile[{qidx, 6'd0} +: 64];
        end
    endfunction

    // T2B->T3 helper: extract 16-bit halfword from 256-bit RGBA8 AR or GB tile
    function automatic logic [15:0] extract_h16(
        input logic [255:0] tile,
        input logic [2:0]   bx,
        input logic [2:0]   by
    );
        logic [3:0] hidx;
        begin
            hidx        = {by[1:0], bx[1], ~bx[0]};
            extract_h16 = tile[{hidx, 4'd0} +: 16];
        end
    endfunction

    // T3 helper: extract 8-bit CI4/CI8 index from registered 64-bit sub-block (for T3->T4 TLUT BRAM read)
    function automatic logic [7:0] extract_ci8_from_word64(
        input logic [63:0] w64,
        input logic        is_ci4,
        input logic [2:0]  bx,
        input logic [2:0]  by
    );
        logic [31:0] w;
        logic [7:0]  b_sel;
        logic [3:0]  nib;
        begin
            if (is_ci4) begin
                w     = by[0] ? w64[63:32] : w64[31:0];
                b_sel = 8'(w >> ((3 - bx[2:1]) * 8));
                nib   = bx[0] ? b_sel[3:0] : b_sel[7:4];
                extract_ci8_from_word64 = {4'd0, nib};
            end else begin
                w     = bx[2] ? w64[63:32] : w64[31:0];
                b_sel = 8'(w >> ((3 - bx[1:0]) * 8));
                extract_ci8_from_word64 = b_sel;
            end
        end
    endfunction

    // T3->T4 helper: decode 1 RGBA32 texel from a narrow registered 64-bit sub-block word
    function automatic logic [31:0] decode_tap_from_word64(
        input logic [63:0] w64,
        input logic [3:0]  fmt,
        input logic [2:0]  bx,
        input logic [2:0]  by
    );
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
                    w     = by[0] ? w64[63:32] : w64[31:0];
                    b_sel = 8'(w >> ((3 - bx[2:1]) * 8));
                    nib   = bx[0] ? b_sel[3:0] : b_sel[7:4];
                    decode_tap_from_word64 = {nib, nib, nib, nib, nib, nib, nib, nib};
                end
                4'h1: begin // I8 (8x4, 32B)
                    w     = bx[2] ? w64[63:32] : w64[31:0];
                    b_sel = 8'(w >> ((3 - bx[1:0]) * 8));
                    decode_tap_from_word64 = {b_sel, b_sel, b_sel, b_sel};
                end
                4'h2: begin // IA4 (8x4, 32B)
                    w     = bx[2] ? w64[63:32] : w64[31:0];
                    b_sel = 8'(w >> ((3 - bx[1:0]) * 8));
                    decode_tap_from_word64 = {b_sel[3:0], b_sel[3:0], b_sel[3:0], b_sel[3:0],
                                              b_sel[3:0], b_sel[3:0], b_sel[7:4], b_sel[7:4]};
                end
                4'h3: begin // IA8 (4x4, 32B)
                    w     = bx[1] ? w64[63:32] : w64[31:0];
                    h_sel = bx[0] ? w[15:0] : w[31:16];
                    decode_tap_from_word64 = {h_sel[7:0], h_sel[7:0], h_sel[7:0], h_sel[15:8]};
                end
                4'h4: begin // RGB565 (4x4, 32B)
                    w     = bx[1] ? w64[63:32] : w64[31:0];
                    h_sel = bx[0] ? w[15:0] : w[31:16];
                    decode_tap_from_word64 = {rgb565_to_888(h_sel), 8'hFF};
                end
                4'h5: begin // RGB5A3 (4x4, 32B)
                    w     = bx[1] ? w64[63:32] : w64[31:0];
                    h_sel = bx[0] ? w[15:0] : w[31:16];
                    decode_tap_from_word64 = decode_rgb5a3(h_sel);
                end
                4'h6: begin // RGBA8 (already assembled {R,G,B,A} in T2B->T3)
                    decode_tap_from_word64 = w64[31:0];
                end
                4'hE: begin // CMPR/S3TC (8x8, 32B = 4x 64-bit sub-blocks)
                    w0       = w64[31:0];
                    w1       = w64[63:32];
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
                    decode_tap_from_word64 = {rgb_out, cmpr_a};
                end
                default: decode_tap_from_word64 = 32'hFFFF_FFFF;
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

    // Priority encoder for 4-bit miss mask
    function automatic logic [1:0] first_set4(input logic [3:0] m);
        if (m[0])      first_set4 = 2'd0;
        else if (m[1]) first_set4 = 2'd1;
        else if (m[2]) first_set4 = 2'd2;
        else           first_set4 = 2'd3;
    endfunction

    // -------------------------------------------------------------------------
    // GX-P2: Background Precomputed 8x11 Mipmap Byte-Offset Table (RAMB18E2 SDP)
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
    // GX-T1: 9-Stage II=1 Unified Streaming Texture Pipeline + Replay-on-Miss FSM
    //   Ingress -> T0  (LOD/Half-Texel + mip_lut rd)
    //           -> T1  (PoT Wrap + DSP48E2 row0/row1) [non-PoT fold / RGBA8 4-tile corner beat-split]
    //           -> T2  (4-Port BRAM array read into rd_s0)
    //           -> T2B (4-Port BRAM DO_REG=1 output + Tag Compare + Way Mux + 64b Word Extract) [miss stalls here]
    //           -> T3  (64-Bit Registered Sub-Block Words -> 4-Tap Decode + 4-Port TLUT BRAM rd)
    //           -> T4  (Decoded Non-CI RGBA / TLUT 4-Tap Lookup + Unpack)
    //           -> T4B (Uniform Registered RGBA Taps ready for DSP48E2)
    //           -> T5  (16x Reset-Free DSP48E2 Bilinear Multiply)
    //           -> T6  (4-Tap Sum + Round -> resp_valid)
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        MISS_IDLE         = 4'd0,
        MISS_TAG_RD       = 4'd1,
        MISS_TAG_WAIT     = 4'd2,
        MISS_TAG_CHK      = 4'd3,
        MISS_FILL_WAIT    = 4'd4,
        MISS_REPLAY_0     = 4'd5,
        MISS_REPLAY_1     = 4'd6,
        MISS_TLUT_DMA_REQ = 4'd9,
        MISS_TLUT_DMA_W0  = 4'd10,
        MISS_TLUT_DMA_W1  = 4'd11
    } miss_st_t;

    (* MAX_FANOUT = 128 *) miss_st_t miss_st;

    // Pipeline stage valid bits (async reset)
    logic t0a_v, t0_v, t1_v, t2_v, t2b_v, t3_v, t4_v, t4b_v, t5_v;
    logic fold_active;
    logic t1_rgba8_beat; // 0 = beat 0 (top row), 1 = beat 1 (bottom row) for 4-tile RGBA8 corners

    // T0A registers (Batch 11a: precomputed/registered LOD & MIP lookup inputs -> 0-lvl BRAM addr!)
    logic [2:0]         t0a_map;
    logic [3:0]         t0a_fmt, t0a_sel_lod;
    logic [10:0]        t0a_w0, t0a_h0;
    logic signed [23:0] t0a_u, t0a_v_coord;
    logic               t0a_bilin;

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

    // T2 registers (BRAM array read in flight -> rd_s0)
    logic [2:0]         t2_map;
    logic [3:0]         t2_fmt;
    logic               t2_same_tx;
    logic [1:0]         t2_rgba8_c; // 0=normal, 1=RGBA8 corner beat0 (top), 2=RGBA8 corner beat1 (bot)
    logic [3:0]         t2_p_need;
    logic [24:0]        t2_pa [0:3];
    logic [2:0]         t2_bx [0:3];
    logic [2:0]         t2_by [0:3];
    logic [8:0]         t2_bw [0:3];

    // T2B registers (BRAM DO_REG=1 output valid -> Tag compare + Way select + 64b extract)
    logic [2:0]         t2b_map;
    logic [3:0]         t2b_fmt;
    logic               t2b_same_tx;
    logic [1:0]         t2b_rgba8_c;
    logic [3:0]         t2b_p_need;
    logic [24:0]        t2b_pa [0:3];
    logic [2:0]         t2b_bx [0:3];
    logic [2:0]         t2b_by [0:3];
    logic [8:0]         t2b_bw [0:3];

    // Saved top-row RGBA8 taps across 2-beat 4-tile RGBA8 corner micro-split
    logic [31:0]        rgba8_save0, rgba8_save1;

    // T3 registers (narrow 64-bit sub-block words per tap -> 4-tap decode + 4-port TLUT read)
    logic [2:0]         t3_map;
    logic [3:0]         t3_fmt;
    logic [63:0]        t3_word [0:3];
    logic [2:0]         t3_bx   [0:3];
    logic [2:0]         t3_by   [0:3];
    logic [8:0]         t3_bw   [0:3];

    // T4 registers (non-CI decoded RGBA while 4-port TLUT BRAM outputs tl_rdata[0:3] for CI4/CI8)
    logic               t4_is_ci;
    logic [1:0]         t4_tlut_fmt;
    logic [7:0]         t4_r [0:3];
    logic [7:0]         t4_g [0:3];
    logic [7:0]         t4_b [0:3];
    logic [7:0]         t4_a [0:3];
    logic [8:0]         t4_bw [0:3];

    // T4B registers (uniform registered RGBA taps feeding 16x DSP48E2 bilinear multiply with 0 logic levels!)
    logic [7:0]         t4b_r [0:3];
    logic [7:0]         t4b_g [0:3];
    logic [7:0]         t4b_b [0:3];
    logic [7:0]         t4b_a [0:3];
    logic [8:0]         t4b_bw [0:3];

    // T5 registers (16x reset-free DSP48E2 bilinear products, 0 DPIR-2!)
    (* use_dsp = "yes" *) logic [15:0] bp_r0, bp_r1, bp_r2, bp_r3;
    (* use_dsp = "yes" *) logic [15:0] bp_g0, bp_g1, bp_g2, bp_g3;
    (* use_dsp = "yes" *) logic [15:0] bp_b0, bp_b1, bp_b2, bp_b3;
    (* use_dsp = "yes" *) logic [15:0] bp_a0, bp_a1, bp_a2, bp_a3;

    // Unified Miss-Fill / TLUT-DMA working state
    logic [3:0]         m_rem_mask;
    logic [24:0]        m_cur_pa;
    logic               m_lru_r;
    logic               fill_way;
    logic [2:0]         fill_word;
    logic [255:0]       fill_buf;
    logic [31:0]        tlut_word_lat;

    // -------------------------------------------------------------------------
    // Combinational Logic: Skid-Head LOD Precompute, T0A Shift/MIP, T0 Wrap, T1 Tile PAs
    // -------------------------------------------------------------------------
    logic [2:0]         in_map_c;
    logic [3:0]         in_lod_c, in_sel_lod_c;
    logic               in_mip_en_c;
    logic signed [9:0]  in_bias_q4_c, in_sum_q4_c, in_clamp_q4_c;

    logic [10:0]        t0a_wl_c, t0a_hl_c;
    logic signed [23:0] t0a_umip_c, t0a_vmip_c, t0a_uadj_c, t0a_vadj_c;
    logic               t0a_mip_block_c;

    always_comb begin
        in_map_c = sk_map[sk_rd_ptr];
        in_lod_c = sk_lod[sk_rd_ptr];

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

        // T0A -> T0: pure FF inputs (0 LOD/clamp logic before shifts or u_mip_lut!)
        t0a_mip_block_c = (t0a_sel_lod != 4'd0) && mip_dirty[t0a_map];
        t0a_wl_c        = t0a_w0 >> t0a_sel_lod; if (t0a_wl_c == 11'd0) t0a_wl_c = 11'd1;
        t0a_hl_c        = t0a_h0 >> t0a_sel_lod; if (t0a_hl_c == 11'd0) t0a_hl_c = 11'd1;
        t0a_umip_c      = t0a_u       >>> t0a_sel_lod;
        t0a_vmip_c      = t0a_v_coord >>> t0a_sel_lod;
        t0a_uadj_c      = t0a_umip_c - 24'sd8;
        t0a_vadj_c      = t0a_vmip_c - 24'sd8;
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

    // T1 -> T2 combinational tile PAs + 4-Port Assignment
    logic [24:0]        pa_00_c, pa_10_c, pa_01_c, pa_11_c;
    logic [24:0]        pa_00_gb_c, pa_10_gb_c, pa_01_gb_c, pa_11_gb_c;
    logic [24:0]        t1_port_pa [0:3];
    logic [3:0]         t1_p_need;
    wire                t1_is_rgba8_corner = (t1_fmt == 4'h6) && t1_b_en && !t1_same_tx && !t1_same_ty;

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
        pa_00_gb_c = {pa_00_c[24:5] + 20'd1, 5'd0};
        pa_10_gb_c = {pa_10_c[24:5] + 20'd1, 5'd0};
        pa_01_gb_c = {pa_01_c[24:5] + 20'd1, 5'd0};
        pa_11_gb_c = {pa_11_c[24:5] + 20'd1, 5'd0};

        // 4-Port Cache Read Assignment in T1
        if (t1_fmt != 4'h6) begin
            t1_port_pa[0] = pa_00_c;
            t1_port_pa[1] = pa_10_c;
            t1_port_pa[2] = pa_01_c;
            t1_port_pa[3] = pa_11_c;
            if (!t1_b_en || (t1_same_tx && t1_same_ty))
                t1_p_need = 4'b0001;
            else if (!t1_same_tx && t1_same_ty)
                t1_p_need = 4'b0011;
            else if (t1_same_tx && !t1_same_ty)
                t1_p_need = 4'b0101;
            else
                t1_p_need = 4'b1111;
        end else begin
            // RGBA8: Ports 0/1 = AR/GB, Ports 2/3 = other AR/GB
            if (!t1_b_en || (t1_same_tx && t1_same_ty)) begin
                t1_port_pa[0] = pa_00_c; t1_port_pa[1] = pa_00_gb_c;
                t1_port_pa[2] = pa_00_c; t1_port_pa[3] = pa_00_gb_c;
                t1_p_need     = 4'b0011;
            end else if (!t1_same_tx && t1_same_ty) begin
                t1_port_pa[0] = pa_00_c; t1_port_pa[1] = pa_00_gb_c;
                t1_port_pa[2] = pa_10_c; t1_port_pa[3] = pa_10_gb_c;
                t1_p_need     = 4'b1111;
            end else if (t1_same_tx && !t1_same_ty) begin
                t1_port_pa[0] = pa_00_c; t1_port_pa[1] = pa_00_gb_c;
                t1_port_pa[2] = pa_01_c; t1_port_pa[3] = pa_01_gb_c;
                t1_p_need     = 4'b1111;
            end else if (!t1_rgba8_beat) begin
                // 4-tile RGBA8 corner Beat 0: Top Row (00, 10)
                t1_port_pa[0] = pa_00_c; t1_port_pa[1] = pa_00_gb_c;
                t1_port_pa[2] = pa_10_c; t1_port_pa[3] = pa_10_gb_c;
                t1_p_need     = 4'b1111;
            end else begin
                // 4-tile RGBA8 corner Beat 1: Bottom Row (01, 11)
                t1_port_pa[0] = pa_01_c; t1_port_pa[1] = pa_01_gb_c;
                t1_port_pa[2] = pa_11_c; t1_port_pa[3] = pa_11_gb_c;
                t1_p_need     = 4'b1111;
            end
        end
    end

    // -------------------------------------------------------------------------
    // T2B: 4-Port Parallel Tag Compare + Way Select + 64-Bit Word Extraction
    // -------------------------------------------------------------------------
    wire        miss_active = (miss_st != MISS_IDLE);
    logic [31:0] p_exp_tag [0:3];
    logic [3:0]  p_hit0, p_hit1, p_hit;
    logic [255:0] p_tile [0:3];
    logic [63:0]  t2b_w64_32b [0:3];
    logic [15:0]  ar_t0, gb_t0, ar_t1, gb_t1, ar_t2, gb_t2, ar_t3, gb_t3;
    logic [31:0]  rgba8_tap [0:3];

    always_comb begin
        for (int p = 0; p < 4; p = p + 1) begin
            p_exp_tag[p] = {1'b1, cache_epoch, t2b_pa[p][24:15], 1'b0};
            p_hit0[p]    = (tt0_rdata[p] == p_exp_tag[p]);
            p_hit1[p]    = (tt1_rdata[p] == p_exp_tag[p]);
            p_hit[p]     = p_hit0[p] || p_hit1[p];
            p_tile[p]    = p_hit0[p] ? tc0_rdata[p] : tc1_rdata[p];
            t2b_w64_32b[p] = extract_word64(p_tile[p], t2b_fmt, t2b_bx[p], t2b_by[p]);
        end

        // RGBA8 halfword extraction per tap (uses clean symmetry: tap0=P0/1, tap3=P2/3, tap1/2 mux on t2b_same_tx)
        ar_t0 = extract_h16(p_tile[0], t2b_bx[0], t2b_by[0]);
        gb_t0 = extract_h16(p_tile[1], t2b_bx[0], t2b_by[0]);
        ar_t1 = t2b_same_tx ? extract_h16(p_tile[0], t2b_bx[1], t2b_by[1])
                            : extract_h16(p_tile[2], t2b_bx[1], t2b_by[1]);
        gb_t1 = t2b_same_tx ? extract_h16(p_tile[1], t2b_bx[1], t2b_by[1])
                            : extract_h16(p_tile[3], t2b_bx[1], t2b_by[1]);
        ar_t2 = t2b_same_tx ? extract_h16(p_tile[2], t2b_bx[2], t2b_by[2])
                            : extract_h16(p_tile[0], t2b_bx[2], t2b_by[2]);
        gb_t2 = t2b_same_tx ? extract_h16(p_tile[3], t2b_bx[2], t2b_by[2])
                            : extract_h16(p_tile[1], t2b_bx[2], t2b_by[2]);
        ar_t3 = extract_h16(p_tile[2], t2b_bx[3], t2b_by[3]);
        gb_t3 = extract_h16(p_tile[3], t2b_bx[3], t2b_by[3]);

        rgba8_tap[0] = {ar_t0[7:0], gb_t0[15:8], gb_t0[7:0], ar_t0[15:8]};
        rgba8_tap[1] = {ar_t1[7:0], gb_t1[15:8], gb_t1[7:0], ar_t1[15:8]};
        rgba8_tap[2] = {ar_t2[7:0], gb_t2[15:8], gb_t2[7:0], ar_t2[15:8]};
        rgba8_tap[3] = {ar_t3[7:0], gb_t3[15:8], gb_t3[7:0], ar_t3[15:8]};
    end

    wire [3:0]  t2b_miss_mask  = (~p_hit) & t2b_p_need;
    wire        t2b_all_hit    = (t2b_miss_mask == 4'd0);
    wire        t2b_miss       = t2b_v && !miss_active && !t2b_all_hit;
    wire        t2b_stall      = miss_active || t2b_miss;
    wire        t1_corner_hold = t1_v && t1_is_rgba8_corner && !t1_rgba8_beat;
    wire        t1_stall       = t2b_stall || t1_corner_hold;
    wire        fold_stall     = fold_active || (t0_v && any_fold);
    wire        t0_stall       = t1_stall || fold_stall;
    wire        pipe_core_empty = !t0a_v && !t0_v && !t1_v && !t2_v && !t2b_v && !t3_v && !t4_v && !t4b_v && !t5_v &&
                                  !t1_rgba8_beat && !miss_active && !fold_active;
    wire        pipe_empty     = pipe_core_empty && (sk_cnt == 3'd0);

    wire        t0a_fire       = t0a_v && !t0_stall && !t0a_mip_block_c;
    wire        t0a_can_accept = (!t0a_v || t0a_fire) && !tlut_load_pend;
    wire        sk_push        = req_valid;
    wire        sk_pop         = (sk_cnt != 3'd0) && t0a_can_accept;

    // Pure-FF req_ready: completely breaks TEX -> TEV combinational path!
    assign      req_ready      = req_ready_r;
    assign      tex_busy       = !pipe_empty || tlut_load_pend;
    assign      dbg_tex_st     = {miss_active, miss_st};

    // Pure-FF BRAM address for u_mip_lut (t0a_map & t0a_sel_lod are registered FFs!)
    assign      mip_lut_ren    = t0a_fire;
    assign      mip_lut_raddr  = {t0a_map, t0a_sel_lod};

    // Miss-fill tag re-check & co-resident tile way-pinning (zero duplicate fills, zero livelock!)
    wire [31:0] m_exp_tag = {1'b1, cache_epoch, m_cur_pa[24:15], 1'b0};
    wire        m_hit0    = (tt0_rdata[0] == m_exp_tag);
    wire        m_hit1    = (tt1_rdata[0] == m_exp_tag);
    wire        m_hit_any = m_hit0 || m_hit1;
    wire        m_w0_val  = (tt0_rdata[0][31:11] == {1'b1, cache_epoch});
    wire        m_w1_val  = (tt1_rdata[0][31:11] == {1'b1, cache_epoch});

    logic       pin_way0, pin_way1;
    always_comb begin
        pin_way0 = 1'b0;
        pin_way1 = 1'b0;
        for (int q = 0; q < 4; q = q + 1) begin
            if (t2b_p_need[q] && (t2b_pa[q][14:5] == m_cur_pa[14:5])) begin
                if (tt0_rdata[0] == {1'b1, cache_epoch, t2b_pa[q][24:15], 1'b0})
                    pin_way0 = 1'b1;
                if (tt1_rdata[0] == {1'b1, cache_epoch, t2b_pa[q][24:15], 1'b0})
                    pin_way1 = 1'b1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // T3 -> T4: Parallel 4-Tap Decode from Registered 64-Bit Sub-Blocks + 4-Port TLUT Lookup
    // -------------------------------------------------------------------------
    wire        t3_is_ci = (t3_fmt == 4'h8) || (t3_fmt == 4'h9);
    logic [31:0] dec_tap [0:3];
    logic [7:0]  t3_ci   [0:3];
    logic [31:0] t4_tlut_rgba [0:3];

    always_comb begin
        for (int k = 0; k < 4; k = k + 1) begin
            dec_tap[k]      = decode_tap_from_word64(t3_word[k], t3_fmt, t3_bx[k], t3_by[k]);
            t3_ci[k]        = extract_ci8_from_word64(t3_word[k], (t3_fmt == 4'h8), t3_bx[k], t3_by[k]);
            t4_tlut_rgba[k] = decode_tlut_entry(t4_tlut_fmt, tl_rdata[k]);
        end
    end

    // -------------------------------------------------------------------------
    // Cache Fill Tile Assembly & Pure FF->BRAM Control (Zero BRAM->BRAM Paths!)
    // -------------------------------------------------------------------------
    logic [255:0] fill_complete_tile;
    always_comb begin
        fill_complete_tile = fill_buf;
        if (dma_burst_cap)
            fill_complete_tile[{dma_burst_idx, 6'd0} +: 64] = bswap_beat64(dma_rdata64);
        else
            fill_complete_tile[{fill_word, 5'd0} +: 32] = dma_rdata;
    end

    wire fill_write_now = (miss_st == MISS_FILL_WAIT) && dma_ready && (dma_burst_cap || (fill_word == 3'd7));

    always_comb begin
        tc0_c0_en_a = 1'b0; tc0_c0_we_a = 1'b0; tc0_c0_oreg_a = 1'b0; tc0_c0_en_b = 1'b0; tc0_c0_oreg_b = 1'b0;
        tc0_c1_en_a = 1'b0; tc0_c1_we_a = 1'b0; tc0_c1_oreg_a = 1'b0; tc0_c1_en_b = 1'b0; tc0_c1_oreg_b = 1'b0;
        tc1_c0_en_a = 1'b0; tc1_c0_we_a = 1'b0; tc1_c0_oreg_a = 1'b0; tc1_c0_en_b = 1'b0; tc1_c0_oreg_b = 1'b0;
        tc1_c1_en_a = 1'b0; tc1_c1_we_a = 1'b0; tc1_c1_oreg_a = 1'b0; tc1_c1_en_b = 1'b0; tc1_c1_oreg_b = 1'b0;

        tt0_c0_en_a = 1'b0; tt0_c0_we_a = 1'b0; tt0_c0_oreg_a = 1'b0; tt0_c0_en_b = 1'b0; tt0_c0_oreg_b = 1'b0;
        tt0_c1_en_a = 1'b0; tt0_c1_we_a = 1'b0; tt0_c1_oreg_a = 1'b0; tt0_c1_en_b = 1'b0; tt0_c1_oreg_b = 1'b0;
        tt1_c0_en_a = 1'b0; tt1_c0_we_a = 1'b0; tt1_c0_oreg_a = 1'b0; tt1_c0_en_b = 1'b0; tt1_c0_oreg_b = 1'b0;
        tt1_c1_en_a = 1'b0; tt1_c1_we_a = 1'b0; tt1_c1_oreg_a = 1'b0; tt1_c1_en_b = 1'b0; tt1_c1_oreg_b = 1'b0;

        bram_addr_p0 = m_cur_pa[14:5];
        bram_addr_p1 = m_cur_pa[14:5];
        bram_addr_p2 = m_cur_pa[14:5];
        bram_addr_p3 = m_cur_pa[14:5];
        tc_wdata     = fill_complete_tile;
        tt_wdata     = m_exp_tag;

        lru_ren   = 1'b0;
        lru_raddr = m_cur_pa[14:5];
        lru_we    = fill_write_now || lru_upd_v;
        lru_waddr = fill_write_now ? m_cur_pa[14:5] : lru_upd_addr;
        lru_wdata = fill_write_now ? ~fill_way      : lru_upd_way;

        case (miss_st)
            MISS_IDLE: begin
                // Pure FF->BRAM speculative streaming reads (T1 -> rd_s0, T2 -> DO_REG rdata)
                bram_addr_p0 = t1_port_pa[0][14:5];
                bram_addr_p1 = t1_port_pa[1][14:5];
                bram_addr_p2 = t1_port_pa[2][14:5];
                bram_addr_p3 = t1_port_pa[3][14:5];

                tc0_c0_en_a = t1_v; tc0_c0_en_b = t1_v;
                tc0_c1_en_a = t1_v; tc0_c1_en_b = t1_v;
                tc1_c0_en_a = t1_v; tc1_c0_en_b = t1_v;
                tc1_c1_en_a = t1_v; tc1_c1_en_b = t1_v;

                tt0_c0_en_a = t1_v; tt0_c0_en_b = t1_v;
                tt0_c1_en_a = t1_v; tt0_c1_en_b = t1_v;
                tt1_c0_en_a = t1_v; tt1_c0_en_b = t1_v;
                tt1_c1_en_a = t1_v; tt1_c1_en_b = t1_v;

                tc0_c0_oreg_a = t2_v; tc0_c0_oreg_b = t2_v;
                tc0_c1_oreg_a = t2_v; tc0_c1_oreg_b = t2_v;
                tc1_c0_oreg_a = t2_v; tc1_c0_oreg_b = t2_v;
                tc1_c1_oreg_a = t2_v; tc1_c1_oreg_b = t2_v;

                tt0_c0_oreg_a = t2_v; tt0_c0_oreg_b = t2_v;
                tt0_c1_oreg_a = t2_v; tt0_c1_oreg_b = t2_v;
                tt1_c0_oreg_a = t2_v; tt1_c0_oreg_b = t2_v;
                tt1_c1_oreg_a = t2_v; tt1_c1_oreg_b = t2_v;
            end

            MISS_TAG_RD: begin
                // Re-check tag + read LRU for m_cur_pa on Copy 0 Port A
                bram_addr_p0 = m_cur_pa[14:5];
                tt0_c0_en_a  = 1'b1;
                tt1_c0_en_a  = 1'b1;
                lru_ren      = 1'b1;
                lru_raddr    = m_cur_pa[14:5];
            end

            MISS_TAG_WAIT: begin
                // Advance Tag DO_REG for MISS_TAG_CHK
                tt0_c0_oreg_a = 1'b1;
                tt1_c0_oreg_a = 1'b1;
            end

            MISS_FILL_WAIT: begin
                if (fill_write_now) begin
                    // Broadcast atomic fill write to BOTH Copy 0 & Copy 1 on Port A (en_b=0!)
                    bram_addr_p0 = m_cur_pa[14:5];
                    bram_addr_p2 = m_cur_pa[14:5];
                    if (!fill_way) begin
                        tc0_c0_en_a = 1'b1; tc0_c0_we_a = 1'b1;
                        tc0_c1_en_a = 1'b1; tc0_c1_we_a = 1'b1;
                        tt0_c0_en_a = 1'b1; tt0_c0_we_a = 1'b1;
                        tt0_c1_en_a = 1'b1; tt0_c1_we_a = 1'b1;
                    end else begin
                        tc1_c0_en_a = 1'b1; tc1_c0_we_a = 1'b1;
                        tc1_c1_en_a = 1'b1; tc1_c1_we_a = 1'b1;
                        tt1_c0_en_a = 1'b1; tt1_c0_we_a = 1'b1;
                        tt1_c1_en_a = 1'b1; tt1_c1_we_a = 1'b1;
                    end
                end
            end

            MISS_REPLAY_0: begin
                // Replay cycle 0: read all 4 ports for T2B (P0) into rd_s0
                bram_addr_p0 = t2b_pa[0][14:5];
                bram_addr_p1 = t2b_pa[1][14:5];
                bram_addr_p2 = t2b_pa[2][14:5];
                bram_addr_p3 = t2b_pa[3][14:5];

                tc0_c0_en_a = 1'b1; tc0_c0_en_b = 1'b1;
                tc0_c1_en_a = 1'b1; tc0_c1_en_b = 1'b1;
                tc1_c0_en_a = 1'b1; tc1_c0_en_b = 1'b1;
                tc1_c1_en_a = 1'b1; tc1_c1_en_b = 1'b1;

                tt0_c0_en_a = 1'b1; tt0_c0_en_b = 1'b1;
                tt0_c1_en_a = 1'b1; tt0_c1_en_b = 1'b1;
                tt1_c0_en_a = 1'b1; tt1_c0_en_b = 1'b1;
                tt1_c1_en_a = 1'b1; tt1_c1_en_b = 1'b1;
            end

            MISS_REPLAY_1: begin
                // Replay cycle 1: advance P0 to DO_REG AND re-read T2 (P1) into rd_s0!
                bram_addr_p0 = t2_pa[0][14:5];
                bram_addr_p1 = t2_pa[1][14:5];
                bram_addr_p2 = t2_pa[2][14:5];
                bram_addr_p3 = t2_pa[3][14:5];

                tc0_c0_en_a = t2_v; tc0_c0_en_b = t2_v;
                tc0_c1_en_a = t2_v; tc0_c1_en_b = t2_v;
                tc1_c0_en_a = t2_v; tc1_c0_en_b = t2_v;
                tc1_c1_en_a = t2_v; tc1_c1_en_b = t2_v;

                tt0_c0_en_a = t2_v; tt0_c0_en_b = t2_v;
                tt0_c1_en_a = t2_v; tt0_c1_en_b = t2_v;
                tt1_c0_en_a = t2_v; tt1_c0_en_b = t2_v;
                tt1_c1_en_a = t2_v; tt1_c1_en_b = t2_v;

                tc0_c0_oreg_a = 1'b1; tc0_c0_oreg_b = 1'b1;
                tc0_c1_oreg_a = 1'b1; tc0_c1_oreg_b = 1'b1;
                tc1_c0_oreg_a = 1'b1; tc1_c0_oreg_b = 1'b1;
                tc1_c1_oreg_a = 1'b1; tc1_c1_oreg_b = 1'b1;

                tt0_c0_oreg_a = 1'b1; tt0_c0_oreg_b = 1'b1;
                tt0_c1_oreg_a = 1'b1; tt0_c1_oreg_b = 1'b1;
                tt1_c0_oreg_a = 1'b1; tt1_c0_oreg_b = 1'b1;
                tt1_c1_oreg_a = 1'b1; tt1_c1_oreg_b = 1'b1;
            end

            default: ;
        endcase
    end

    // Combinational 4-Port Mirrored TLUT BRAM Control (writes broadcast identically to u_tl01 & u_tl23)
    always_comb begin
        tl_we       = 1'b0;
        tl_waddr    = tlut_dst_idx;
        tl_wdata    = 16'd0;
        tl_rd_en    = 1'b0;
        tl_raddr[0] = {tx_tlut[t3_map][4:0], t3_ci[0]};
        tl_raddr[1] = {tx_tlut[t3_map][4:0], t3_ci[1]};
        tl_raddr[2] = {tx_tlut[t3_map][4:0], t3_ci[2]};
        tl_raddr[3] = {tx_tlut[t3_map][4:0], t3_ci[3]};

        if (miss_st == MISS_TLUT_DMA_W0 && dma_ready) begin
            tl_we    = 1'b1;
            tl_waddr = tlut_dst_idx;
            tl_wdata = dma_rdata[31:16];
        end else if (miss_st == MISS_TLUT_DMA_W1) begin
            tl_we    = 1'b1;
            tl_waddr = tlut_dst_idx + 13'd1;
            tl_wdata = tlut_word_lat[15:0];
        end else if (t3_v && t3_is_ci) begin
            tl_rd_en = 1'b1;
        end
    end

    // -------------------------------------------------------------------------
    // Reset-Free Datapath & Pipelined DSP48E2 Registers (0 DPIR-2!)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        // Skid FIFO write (accepts every registered tex_req_valid pulse cleanly!)
        if (sk_push) begin
            sk_map[sk_wr_ptr] <= req_map;
            sk_u[sk_wr_ptr]   <= req_u;
            sk_v[sk_wr_ptr]   <= req_v;
            sk_lod[sk_wr_ptr] <= req_lod;
        end

        // T0A datapath (register precomputed LOD & base dims from skid head)
        if (sk_pop) begin
            t0a_map     <= in_map_c;
            t0a_fmt     <= tx_image0[in_map_c][23:20];
            t0a_sel_lod <= in_sel_lod_c;
            t0a_w0      <= {1'b0, tx_image0[in_map_c][9:0]}   + 11'd1;
            t0a_h0      <= {1'b0, tx_image0[in_map_c][19:10]} + 11'd1;
            t0a_u       <= sk_u[sk_rd_ptr];
            t0a_v_coord <= sk_v[sk_rd_ptr];
            t0a_bilin   <= tx_mode0[in_map_c][4] || tx_mode0[in_map_c][7];
        end

        // T0 datapath (shifted dims & bilinear coords; u_mip_lut read issues on same edge!)
        if (t0a_fire) begin
            t0_map  <= t0a_map;
            t0_fmt  <= t0a_fmt;
            t0_lod  <= t0a_sel_lod;
            t0_tw   <= t0a_wl_c;
            t0_th   <= t0a_hl_c;
            t0_b_en <= t0a_bilin;
            if (t0a_bilin) begin
                t0_b_u0 <= t0a_uadj_c[23:4];
                t0_b_v0 <= t0a_vadj_c[23:4];
                t0_b_fu <= t0a_uadj_c[3:0];
                t0_b_fv <= t0a_vadj_c[3:0];
            end else begin
                t0_b_u0 <= t0a_umip_c[23:4];
                t0_b_v0 <= t0a_vmip_c[23:4];
                t0_b_fu <= 4'd0;
                t0_b_fv <= 4'd0;
            end
        end

        // T1 datapath (PoT wrap + reset-free DSP48E2 row multiply)
        if (!t1_stall && t0_v && !fold_active && !any_fold) begin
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

        // T2 datapath (4-port BRAM array read in flight)
        if (!t2b_stall && t1_v) begin
            t2_map     <= t1_map;
            t2_fmt     <= t1_fmt;
            t2_same_tx <= t1_same_tx;
            t2_rgba8_c <= t1_is_rgba8_corner ? (t1_rgba8_beat ? 2'd2 : 2'd1) : 2'd0;
            t2_p_need  <= t1_p_need;
            for (int k = 0; k < 4; k = k + 1) begin
                t2_pa[k] <= t1_port_pa[k];
                t2_bx[k] <= t1_bx[k];
                t2_by[k] <= t1_by[k];
                t2_bw[k] <= t1_bw[k];
            end
        end

        // T2B datapath (4-port BRAM DO_REG=1 registered output stage)
        if (!t2b_stall && t2_v) begin
            t2b_map     <= t2_map;
            t2b_fmt     <= t2_fmt;
            t2b_same_tx <= t2_same_tx;
            t2b_rgba8_c <= t2_rgba8_c;
            t2b_p_need  <= t2_p_need;
            for (int k = 0; k < 4; k = k + 1) begin
                t2b_pa[k] <= t2_pa[k];
                t2b_bx[k] <= t2_bx[k];
                t2b_by[k] <= t2_by[k];
                t2b_bw[k] <= t2_bw[k];
            end
        end

        // Registered hit LRU update data (FF->BRAM, zero BRAM->BRAM paths!)
        if (t2b_v && !miss_active && t2b_all_hit) begin
            lru_upd_addr <= t2b_pa[0][14:5];
            lru_upd_way  <= p_hit0[0];
        end

        // T3 datapath (narrow 64-bit extracted sub-block words per tap)
        if (t2b_v && !miss_active && t2b_all_hit) begin
            if (t2b_rgba8_c == 2'd1) begin
                // RGBA8 4-tile corner Beat 0: save top-row taps 0 & 1
                rgba8_save0 <= rgba8_tap[0];
                rgba8_save1 <= rgba8_tap[1];
            end else begin
                t3_map <= t2b_map;
                t3_fmt <= t2b_fmt;
                for (int k = 0; k < 4; k = k + 1) begin
                    t3_bx[k] <= t2b_bx[k];
                    t3_by[k] <= t2b_by[k];
                    t3_bw[k] <= t2b_bw[k];
                end
                if (t2b_fmt != 4'h6) begin
                    for (int k = 0; k < 4; k = k + 1)
                        t3_word[k] <= t2b_w64_32b[k];
                end else if (t2b_rgba8_c == 2'd2) begin
                    t3_word[0] <= {32'd0, rgba8_save0};
                    t3_word[1] <= {32'd0, rgba8_save1};
                    t3_word[2] <= {32'd0, rgba8_tap[2]};
                    t3_word[3] <= {32'd0, rgba8_tap[3]};
                end else begin
                    for (int k = 0; k < 4; k = k + 1)
                        t3_word[k] <= {32'd0, rgba8_tap[k]};
                end
            end
        end

        // Miss-fill LRU capture & 256-bit tile buffer assembly
        if (miss_st == MISS_TAG_WAIT)
            m_lru_r <= lru_rdata;

        if (miss_st == MISS_FILL_WAIT) begin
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

        // T4 datapath (4-tap decode from narrow 64-bit words while TLUT BRAM reads in parallel for CI4/CI8)
        if (t3_v) begin
            t4_is_ci    <= t3_is_ci;
            t4_tlut_fmt <= tx_tlut[t3_map][11:10];
            for (int k = 0; k < 4; k = k + 1) begin
                t4_r[k]  <= dec_tap[k][31:24];
                t4_g[k]  <= dec_tap[k][23:16];
                t4_b[k]  <= dec_tap[k][15:8];
                t4_a[k]  <= dec_tap[k][7:0];
                t4_bw[k] <= t3_bw[k];
            end
        end

        // T4B datapath (inline 4-port TLUT resolution for CI4/CI8; unmodified passthrough for non-CI)
        if (t4_v) begin
            for (int k = 0; k < 4; k = k + 1) begin
                t4b_r[k]  <= t4_is_ci ? t4_tlut_rgba[k][31:24] : t4_r[k];
                t4b_g[k]  <= t4_is_ci ? t4_tlut_rgba[k][23:16] : t4_g[k];
                t4b_b[k]  <= t4_is_ci ? t4_tlut_rgba[k][15:8]  : t4_b[k];
                t4b_a[k]  <= t4_is_ci ? t4_tlut_rgba[k][7:0]   : t4_a[k];
                t4b_bw[k] <= t4_bw[k];
            end
        end

        // T5 datapath (16x Reset-Free DSP48E2 Bilinear Multiply — pure FF->DSP48E2, 0 DPIR-2!)
        if (t4b_v) begin
            bp_r0 <= {8'd0, t4b_r[0]} * {7'd0, t4b_bw[0]};
            bp_r1 <= {8'd0, t4b_r[1]} * {7'd0, t4b_bw[1]};
            bp_r2 <= {8'd0, t4b_r[2]} * {7'd0, t4b_bw[2]};
            bp_r3 <= {8'd0, t4b_r[3]} * {7'd0, t4b_bw[3]};
            bp_g0 <= {8'd0, t4b_g[0]} * {7'd0, t4b_bw[0]};
            bp_g1 <= {8'd0, t4b_g[1]} * {7'd0, t4b_bw[1]};
            bp_g2 <= {8'd0, t4b_g[2]} * {7'd0, t4b_bw[2]};
            bp_g3 <= {8'd0, t4b_g[3]} * {7'd0, t4b_bw[3]};
            bp_b0 <= {8'd0, t4b_b[0]} * {7'd0, t4b_bw[0]};
            bp_b1 <= {8'd0, t4b_b[1]} * {7'd0, t4b_bw[1]};
            bp_b2 <= {8'd0, t4b_b[2]} * {7'd0, t4b_bw[2]};
            bp_b3 <= {8'd0, t4b_b[3]} * {7'd0, t4b_bw[3]};
            bp_a0 <= {8'd0, t4b_a[0]} * {7'd0, t4b_bw[0]};
            bp_a1 <= {8'd0, t4b_a[1]} * {7'd0, t4b_bw[1]};
            bp_a2 <= {8'd0, t4b_a[2]} * {7'd0, t4b_bw[2]};
            bp_a3 <= {8'd0, t4b_a[3]} * {7'd0, t4b_bw[3]};
        end
    end

    // -------------------------------------------------------------------------
    // Main Control / Unified Replay-on-Miss FSM / BP Registers (Async Reset)
    // -------------------------------------------------------------------------
    integer i;
    wire [2:0] m_idx = {bp_reg[5], bp_reg[1:0]};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            miss_st        <= MISS_IDLE;
            t0a_v          <= 1'b0;
            t0_v           <= 1'b0; t1_v <= 1'b0; t2_v <= 1'b0; t2b_v <= 1'b0;
            t3_v           <= 1'b0; t4_v <= 1'b0; t4b_v <= 1'b0; t5_v <= 1'b0;
            t1_rgba8_beat  <= 1'b0;
            lru_upd_v      <= 1'b0;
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
            sk_wr_ptr      <= 2'd0;
            sk_rd_ptr      <= 2'd0;
            sk_cnt         <= 3'd0;
            req_ready_r    <= 1'b1;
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
            m_rem_mask     <= 4'd0; m_cur_pa <= 25'd0;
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
            // 3. 4-Entry Registered Ingress Skid Buffer + Pure-FF req_ready_r
            //    Invariant: sk_cnt + req_valid + req_ready_r <= 4 (0 overflow!)
            // -----------------------------------------------------------------
            if (sk_push) sk_wr_ptr <= sk_wr_ptr + 2'd1;
            if (sk_pop)  sk_rd_ptr <= sk_rd_ptr + 2'd1;
            case ({sk_push, sk_pop})
                2'b10:   sk_cnt <= sk_cnt + 3'd1;
                2'b01:   sk_cnt <= sk_cnt - 3'd1;
                default: ;
            endcase
            req_ready_r <= (sk_cnt <= 3'd1);

            // -----------------------------------------------------------------
            // 4. Upstream Pipeline Valid Control (T0A -> T0 -> T1 -> T2 -> T2B)
            // -----------------------------------------------------------------
            if (sk_pop)
                t0a_v <= 1'b1;
            else if (t0a_fire)
                t0a_v <= 1'b0;

            if (!t0_stall)
                t0_v <= t0a_fire;

            if (!t1_stall) begin
                if (t0_v && !fold_active && !any_fold) begin
                    t1_v      <= 1'b1;
                    fold_done <= 4'd0;
                end else begin
                    t1_v      <= 1'b0;
                end
            end

            if (!t2b_stall) begin
                t2_v  <= t1_v;
                t2b_v <= t2_v;
                if (t1_v && t1_is_rgba8_corner)
                    t1_rgba8_beat <= ~t1_rgba8_beat;
                else if (t1_v)
                    t1_rgba8_beat <= 1'b0;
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
            end else if (!t1_stall && t0_v && any_fold) begin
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
            // 5. Downstream Free-Running Pipeline (T3 -> T4 -> T4B -> T5 -> T6/resp)
            // -----------------------------------------------------------------
            lru_upd_v  <= t2b_v && !miss_active && t2b_all_hit;
            t3_v       <= t2b_v && !miss_active && t2b_all_hit && (t2b_rgba8_c != 2'd1);
            t4_v       <= t3_v;
            t4b_v      <= t4_v;
            t5_v       <= t4b_v;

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
            // 6. Unified Replay-on-Miss + TLUT DMA Micro-FSM
            // -----------------------------------------------------------------
            case (miss_st)
                MISS_IDLE: begin
                    if (tlut_load_pend && pipe_core_empty) begin
                        tlut_load_pend <= 1'b0;
                        if (tlut_words_rem != 13'd0)
                            miss_st <= MISS_TLUT_DMA_REQ;
                    end else if (t2b_miss) begin
                        logic [1:0] fp;
                        fp          = first_set4(t2b_miss_mask);
                        m_cur_pa   <= t2b_pa[fp];
                        m_rem_mask <= t2b_miss_mask & ~(4'd1 << fp);
                        miss_st    <= MISS_TAG_RD;
                    end
                end

                MISS_TAG_RD: begin
                    miss_st <= MISS_TAG_WAIT;
                end

                MISS_TAG_WAIT: begin
                    miss_st <= MISS_TAG_CHK;
                end

                MISS_TAG_CHK: begin
                    if (m_hit_any) begin
                        // Tile already installed by an earlier port in this miss burst (never duplicate!)
                        if (m_rem_mask != 4'd0) begin
                            logic [1:0] np;
                            np          = first_set4(m_rem_mask);
                            m_cur_pa   <= t2b_pa[np];
                            m_rem_mask <= m_rem_mask & ~(4'd1 << np);
                            miss_st    <= MISS_TAG_RD;
                        end else begin
                            miss_st    <= MISS_REPLAY_0;
                        end
                    end else begin
                        // Pin any way holding another needed tile of T2B in the same set (0 livelock!)
                        if (pin_way0)       fill_way <= 1'b1;
                        else if (pin_way1)  fill_way <= 1'b0;
                        else if (!m_w0_val) fill_way <= 1'b0;
                        else if (!m_w1_val) fill_way <= 1'b1;
                        else                fill_way <= m_lru_r;
                        fill_word <= 3'd0;
                        dma_req   <= 1'b1;
                        dma_burst <= dma_burst_cap;
                        dma_addr  <= {m_cur_pa[24:5], 5'b00000};
                        miss_st   <= MISS_FILL_WAIT;
                    end
                end

                MISS_FILL_WAIT: begin
                    if (dma_burst_cap) begin
                        if (dma_ready) begin
                            dma_req   <= 1'b0;
                            dma_burst <= 1'b0;
                            if (m_rem_mask != 4'd0) begin
                                logic [1:0] np;
                                np          = first_set4(m_rem_mask);
                                m_cur_pa   <= t2b_pa[np];
                                m_rem_mask <= m_rem_mask & ~(4'd1 << np);
                                miss_st    <= MISS_TAG_RD;
                            end else begin
                                miss_st    <= MISS_REPLAY_0;
                            end
                        end
                    end else if (dma_ready) begin
                        if (fill_word == 3'd7) begin
                            dma_req   <= 1'b0;
                            dma_burst <= 1'b0;
                            if (m_rem_mask != 4'd0) begin
                                logic [1:0] np;
                                np          = first_set4(m_rem_mask);
                                m_cur_pa   <= t2b_pa[np];
                                m_rem_mask <= m_rem_mask & ~(4'd1 << np);
                                miss_st    <= MISS_TAG_RD;
                            end else begin
                                miss_st    <= MISS_REPLAY_0;
                            end
                        end else begin
                            fill_word <= fill_word + 3'd1;
                            dma_addr  <= {m_cur_pa[24:5], 5'b00000} + {20'd0, fill_word + 3'd1, 2'b00};
                        end
                    end
                end

                MISS_REPLAY_0: begin
                    miss_st <= MISS_REPLAY_1;
                end

                MISS_REPLAY_1: begin
                    miss_st <= MISS_IDLE;
                end

                MISS_TLUT_DMA_REQ: begin
                    dma_req   <= 1'b1;
                    dma_burst <= 1'b0;
                    dma_addr  <= tlut_src_addr;
                    miss_st   <= MISS_TLUT_DMA_W0;
                end

                MISS_TLUT_DMA_W0: begin
                    if (dma_ready) begin
                        dma_req       <= 1'b0;
                        tlut_word_lat <= dma_rdata;
                        miss_st       <= MISS_TLUT_DMA_W1;
                    end
                end

                MISS_TLUT_DMA_W1: begin
                    tlut_dst_idx  <= tlut_dst_idx + 13'd2;
                    tlut_src_addr <= tlut_src_addr + 25'd4;
                    if (tlut_words_rem <= 13'd1)
                        miss_st <= MISS_IDLE;
                    else begin
                        tlut_words_rem <= tlut_words_rem - 13'd1;
                        miss_st        <= MISS_TLUT_DMA_REQ;
                    end
                end

                default: miss_st <= MISS_IDLE;
            endcase
        end
    end

endmodule
