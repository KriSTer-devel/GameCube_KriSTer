// flipper_gx_tex.sv — 100% PL GameCube Flipper Texture Unit (BRAM Tile Cache + TLUT + 2x2 Bilinear + Full Format Decoder)
// Supports ALL commercial Nintendo GameCube formats natively in PL RTL:
//   I4 (0), I8 (1), IA4 (2), IA8 (3), RGB565 (4), RGB5A3 (5), RGBA8 (6), CI4 (8), CI8 (9), CMPR/S3TC (14)!
// Phase 3 upgrades:
//   - All 8 texture map descriptors (TEX0..TEX7) & dimensions exported for multi-texture XF/TEV
//   - Q12.4 sub-texel coordinates with authentic 2x2 bilinear filtering (TX_SETMODE0 mag/min linear)
//   - Proper CLAMP / REPEAT / MIRROR wrapping on all 4 bilinear taps
// Includes:
//   - 16 KB Direct-Mapped BRAM Texture Tile Cache (512 x 32-byte tiles = 4 RAMB36E2 + 0.5 RAMB36E2 tags)
//   - 16 KB BRAM TLUT / Palette RAM (8192 x 16-bit = 4 RAMB36E2, loaded via BP_TLUT_LOAD 0x65)
`timescale 1ns / 1ps

module tex_cache_bram (
    input  logic        clk,
    input  logic        en,
    input  logic        we,
    input  logic [11:0] addr,   // 512 tiles x 8 words (32B) = 4096 x 32-bit = 16 KB (4 RAMB36E2)
    input  logic [31:0] wdata,
    output logic [31:0] rdata
);
    (* ram_style = "block" *) logic [31:0] mem [0:4095];
    always_ff @(posedge clk) begin
        if (en) begin
            if (we) mem[addr] <= wdata;
            rdata <= mem[addr];
        end
    end
endmodule

module tex_tag_bram (
    input  logic        clk,
    input  logic        en,
    input  logic        we,
    input  logic [8:0]  addr,   // 512 entries x 16-bit (valid + 11-bit tag + 4-bit epoch)
    input  logic [15:0] wdata,
    output logic [15:0] rdata
);
    (* ram_style = "block" *) logic [15:0] mem [0:511];
    always_ff @(posedge clk) begin
        if (en) begin
            if (we) mem[addr] <= wdata;
            rdata <= mem[addr];
        end
    end
endmodule

module tex_tlut_bram (
    input  logic        clk,
    input  logic        en,
    input  logic        we,
    input  logic [12:0] addr,   // 8192 x 16-bit = 16 KB (4 RAMB36E2)
    input  logic [15:0] wdata,
    output logic [15:0] rdata
);
    (* ram_style = "block" *) logic [15:0] mem [0:8191];
    always_ff @(posedge clk) begin
        if (en) begin
            if (we) mem[addr] <= wdata;
            rdata <= mem[addr];
        end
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
    output logic        resp_valid,
    output logic [7:0]  resp_r, resp_g, resp_b, resp_a,
    output logic        tex_busy,

    // All 8 TexMap dimensions (for UV -> texel scaling in XF)
    output logic [7:0][10:0] map_width,
    output logic [7:0][10:0] map_height,

    // MEM1 DMA Read Port (arbitrated into flipper_mi Master 2)
    output logic        dma_req,
    output logic [24:0] dma_addr,
    input  logic        dma_ready,
    input  logic [31:0] dma_rdata,
    output logic [4:0]  dbg_tex_st
);

    // -------------------------------------------------------------------------
    // BP Texture Map Registers (Maps 0..7)
    // -------------------------------------------------------------------------
    logic [23:0] tx_mode0  [0:7]; // 0x80..0x83, 0xA0..0xA3 (wrap_s=[1:0], wrap_t=[3:2], mag=[4], min=[7:5])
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

    // 4-bit invalidation epoch (instant 1-cycle cache flush on BP_TEX_INVAL!)
    logic [3:0] cache_epoch;

    // Pending TLUT load command & Pending Texel Request (never drop req_valid during TLUT DMA!)
    logic        tlut_load_pend;
    logic        req_pend;
    logic [2:0]  req_pend_map;
    logic signed [23:0] req_pend_u, req_pend_v;
    logic [12:0] tlut_dst_idx;
    logic [12:0] tlut_words_rem; // 32-bit words (each holds 2x 16-bit palette entries, up to 16KB GX_BIGTLUT)
    logic [24:0] tlut_src_addr;

    // BRAM Instances
    logic        tc_en, tc_we;
    logic [11:0] tc_addr;
    logic [31:0] tc_wdata, tc_rdata;
    tex_cache_bram u_tc (.clk(clk), .en(tc_en), .we(tc_we), .addr(tc_addr), .wdata(tc_wdata), .rdata(tc_rdata));

    logic        tt_en, tt_we;
    logic [8:0]  tt_addr;
    logic [15:0] tt_wdata, tt_rdata;
    tex_tag_bram u_tt (.clk(clk), .en(tt_en), .we(tt_we), .addr(tt_addr), .wdata(tt_wdata), .rdata(tt_rdata));

    logic        tl_en, tl_we;
    logic [12:0] tl_addr;
    logic [15:0] tl_wdata, tl_rdata;
    tex_tlut_bram u_tl (.clk(clk), .en(tl_en), .we(tl_we), .addr(tl_addr), .wdata(tl_wdata), .rdata(tl_rdata));

    // -------------------------------------------------------------------------
    // Color Decode Helpers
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

    // UV Wrap Helper (0: CLAMP, 1: REPEAT, 2: MIRROR)
    function automatic logic [9:0] wrap_coord(
        input logic signed [19:0] c,
        input logic [10:0]        dim,
        input logic [1:0]         mode
    );
        logic [10:0] mask, rem;
        begin
            mask = dim - 11'd1;
            if (mode == 2'd0) begin
                if (c < 20'sd0)                     wrap_coord = 10'd0;
                else if (c >= $signed({9'd0, dim})) wrap_coord = mask[9:0];
                else                                wrap_coord = c[9:0];
            end else if (mode == 2'd2) begin
                // Mirror (power-of-2 fast path, handles negative c cleanly via two's complement)
                rem = c[10:0] & mask;
                if ((c & $signed({9'd0, dim})) != 20'sd0)
                    wrap_coord = mask[9:0] - rem[9:0];
                else
                    wrap_coord = rem[9:0];
            end else begin
                // Repeat (power-of-2 mask)
                wrap_coord = c[9:0] & mask[9:0];
            end
        end
    endfunction

    // -------------------------------------------------------------------------
    // Texture Sampler (Nearest + 2x2 Bilinear) & TLUT Loader FSM
    // -------------------------------------------------------------------------
    typedef enum logic [4:0] {
        TS_IDLE,
        TS_LAUNCH_TAP,
        TS_TAG_W,
        TS_TAG_CHK,
        TS_FILL_REQ,
        TS_FILL_WAIT,
        TS_READ_W0,
        TS_W0_W,
        TS_CAP_W0,
        TS_W1_W,
        TS_CAP_W1,
        TS_TLUT_W,
        TS_TLUT_CAP,
        TS_TAP_COMMIT,
        TS_TLUT_DMA_REQ,
        TS_TLUT_DMA_W0,
        TS_TLUT_DMA_W1
    } tex_st_t;

    tex_st_t tst;
    assign tex_busy   = (tst != TS_IDLE) || tlut_load_pend || req_pend;
    assign dbg_tex_st = tst;

    logic [2:0]         c_map;
    logic [3:0]         c_fmt;
    logic [9:0]         c_u, c_v;
    logic [2:0]         c_bx, c_by;
    logic [24:0]        c_tile_pa;
    logic [2:0]         fill_word;
    logic [31:0]        w0_lat, w1_lat;
    logic               rgba8_pass2;
    logic [15:0]        rgba8_ar;
    logic [31:0]        tlut_word_lat;

    // 2x2 Bilinear State
    logic               b_en;
    logic [1:0]         b_tap;      // 0=(0,0), 1=(1,0), 2=(0,1), 3=(1,1)
    logic signed [19:0] b_u0, b_v0; // Integer base texel coords (Q20.0)
    logic [3:0]         b_fu, b_fv; // 4-bit fractional weights [0..15]
    logic [16:0]        b_acc_r, b_acc_g, b_acc_b, b_acc_a; // Q8.8 weighted accumulators
    logic [7:0]         tap_r, tap_g, tap_b, tap_a;

    // Decode helper temps
    logic [10:0] tw, th, tiles_x;
    logic [9:0]  wu, wv;
    logic [7:0]  tx_i, ty_i;
    logic [24:0] base_pa, tile_off;
    logic [3:0]  fmt_d;
    logic [2:0]  sub_blk, word_idx0, word_idx1;
    logic [7:0]  b_sel;
    logic [3:0]  nib;
    logic [15:0] h_sel, cmpr_c0, cmpr_c1;
    logic [23:0] rgb0, rgb1, rgb_out;
    logic [1:0]  cmpr_idx;
    logic [7:0]  cmpr_a;
    logic [31:0] rgba_tmp;
    logic [7:0]  ci_val;
    logic [12:0] tlut_base_off;
    logic [2:0]  m_idx;
    logic signed [23:0] u_adj, v_adj;
    logic signed [19:0] tap_u, tap_v;
    logic [4:0]  wx, wy;
    logic [8:0]  w_tap;
    logic [16:0] nr, ng, nb, na;

    integer i;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tst            <= TS_IDLE;
            cache_epoch    <= 4'd1;
            bp_tlut_addr   <= 24'd0;
            tlut_load_pend <= 1'b0;
            req_pend       <= 1'b0;
            req_pend_map   <= 3'd0;
            req_pend_u     <= 24'sd0;
            req_pend_v     <= 24'sd0;
            tlut_dst_idx   <= 13'd0;
            tlut_words_rem <= 13'd0;
            tlut_src_addr  <= 25'd0;
            for (i = 0; i < 8; i = i + 1) begin
                tx_mode0[i]  <= 24'd0;
                tx_image0[i] <= 24'h400000; // Default 1x1 RGB565
                tx_image3[i] <= 24'd0;
                tx_tlut[i]   <= 24'd0;
            end
            tc_en <= 0; tc_we <= 0; tc_addr <= 0; tc_wdata <= 0;
            tt_en <= 0; tt_we <= 0; tt_addr <= 0; tt_wdata <= 0;
            tl_en <= 0; tl_we <= 0; tl_addr <= 0; tl_wdata <= 0;
            dma_req <= 0; dma_addr <= 0;
            resp_valid <= 0; resp_r <= 8'hFF; resp_g <= 8'hFF; resp_b <= 8'hFF; resp_a <= 8'hFF;
            c_map <= 0; c_fmt <= 0; c_u <= 0; c_v <= 0; c_bx <= 0; c_by <= 0;
            c_tile_pa <= 0; fill_word <= 0; w0_lat <= 0; w1_lat <= 0;
            rgba8_pass2 <= 0; rgba8_ar <= 0; tlut_word_lat <= 0;
            b_en <= 0; b_tap <= 0; b_u0 <= 0; b_v0 <= 0; b_fu <= 0; b_fv <= 0;
            b_acc_r <= 0; b_acc_g <= 0; b_acc_b <= 0; b_acc_a <= 0;
            tap_r <= 8'hFF; tap_g <= 8'hFF; tap_b <= 8'hFF; tap_a <= 8'hFF;
        end else begin
            tc_en      <= 1'b0; tc_we <= 1'b0;
            tt_en      <= 1'b0; tt_we <= 1'b0;
            tl_en      <= 1'b0; tl_we <= 1'b0;
            resp_valid <= 1'b0;

            // BP Texture Register Writes
            if (bp_we) begin
                if (bp_reg == 8'h64) begin
                    bp_tlut_addr <= bp_val;
                end else if (bp_reg == 8'h65) begin
                    // BP_TLUT_LOAD: [9:0]=tmem_off (in 512B blocks -> 256x16b entries), [19:10]=count (in 32B blocks -> 8x32b words)
                    tlut_load_pend <= 1'b1;
                    tlut_dst_idx   <= {bp_val[4:0], 8'd0};
                    tlut_words_rem <= {bp_val[19:10], 3'b000};
                    tlut_src_addr  <= {bp_tlut_addr[19:0], 5'b00000};
                end else if (bp_reg == 8'h66) begin
                    // BP_TEX_INVAL: bump 4-bit epoch (never 0) -> instant cache invalidation!
                    cache_epoch <= (cache_epoch == 4'hF) ? 4'd1 : (cache_epoch + 4'd1);
                end else if ((bp_reg >= 8'h80 && bp_reg <= 8'h9B) || (bp_reg >= 8'hA0 && bp_reg <= 8'hBB)) begin
                    m_idx = {bp_reg[5], bp_reg[1:0]}; // 0x80..9B -> maps 0..3, 0xA0..BB -> maps 4..7
                    case (bp_reg[4:2])
                        3'b000: tx_mode0[m_idx]  <= bp_val;
                        3'b010: tx_image0[m_idx] <= bp_val;
                        3'b101: tx_image3[m_idx] <= bp_val;
                        3'b110: tx_tlut[m_idx]   <= bp_val;
                        default: ;
                    endcase
                end
            end

            // Latch any incoming texel request that arrives while TLUT DMA or a tap is active
            if (req_valid && ((tst != TS_IDLE) || tlut_load_pend)) begin
                req_pend     <= 1'b1;
                req_pend_map <= req_map;
                req_pend_u   <= req_u;
                req_pend_v   <= req_v;
            end

            case (tst)
                TS_IDLE: begin
                    if (tlut_load_pend) begin
                        tlut_load_pend <= 1'b0;
                        if (tlut_words_rem != 13'd0)
                            tst <= TS_TLUT_DMA_REQ;
                    end else if (req_pend || req_valid) begin
                        logic [2:0]         eff_map;
                        logic signed [23:0] eff_u, eff_v;
                        eff_map = req_pend ? req_pend_map : req_map;
                        eff_u   = req_pend ? req_pend_u   : req_u;
                        eff_v   = req_pend ? req_pend_v   : req_v;
                        req_pend <= 1'b0;
                        c_map   <= eff_map;
                        c_fmt   <= tx_image0[eff_map][23:20];
                        b_tap   <= 2'd0;
                        b_acc_r <= 17'd0; b_acc_g <= 17'd0; b_acc_b <= 17'd0; b_acc_a <= 17'd0;
                        // TX_SETMODE0: bit 4 = mag_filter (1=LINEAR), bit 7 = min_filter[2] (1=LINEAR)
                        if (tx_mode0[eff_map][4] || tx_mode0[eff_map][7]) begin
                            // 2x2 Bilinear: subtract 0.5 texel (-8 in Q20.4) for exact texel-center sampling
                            u_adj = eff_u - 24'sd8;
                            v_adj = eff_v - 24'sd8;
                            b_en  <= 1'b1;
                            b_u0  <= u_adj[23:4];
                            b_v0  <= v_adj[23:4];
                            b_fu  <= u_adj[3:0];
                            b_fv  <= v_adj[3:0];
                        end else begin
                            // Nearest-Neighbor: integer texel floor(Q20.4)
                            b_en  <= 1'b0;
                            b_u0  <= eff_u[23:4];
                            b_v0  <= eff_v[23:4];
                            b_fu  <= 4'd0;
                            b_fv  <= 4'd0;
                        end
                        tst <= TS_LAUNCH_TAP;
                    end
                end

                TS_LAUNCH_TAP: begin
                    rgba8_pass2 <= 1'b0;
                    tw    = {1'b0, tx_image0[c_map][9:0]}   + 11'd1;
                    th    = {1'b0, tx_image0[c_map][19:10]} + 11'd1;
                    fmt_d = c_fmt;
                    tap_u = b_u0 + {19'd0, b_tap[0]};
                    tap_v = b_v0 + {19'd0, b_tap[1]};
                    wu    = wrap_coord(tap_u, tw, tx_mode0[c_map][1:0]);
                    wv    = wrap_coord(tap_v, th, tx_mode0[c_map][3:2]);
                    c_u  <= wu; c_v <= wv;

                    base_pa = {tx_image3[c_map][19:0], 5'b00000};
                    case (fmt_d)
                        4'h0, 4'h8, 4'hE: begin // 4bpp 8x8 tiles (32B): I4, CI4, CMPR
                            tiles_x  = (tw + 11'd7) >> 3;
                            tx_i     = wu[9:3];
                            ty_i     = wv[9:3];
                            c_bx     <= wu[2:0];
                            c_by     <= wv[2:0];
                            tile_off = ({17'd0, ty_i} * {14'd0, tiles_x} + {17'd0, tx_i}) << 5;
                        end
                        4'h1, 4'h2, 4'h9: begin // 8bpp 8x4 tiles (32B): I8, IA4, CI8
                            tiles_x  = (tw + 11'd7) >> 3;
                            tx_i     = wu[9:3];
                            ty_i     = wv[9:2];
                            c_bx     <= wu[2:0];
                            c_by     <= {1'b0, wv[1:0]};
                            tile_off = ({17'd0, ty_i} * {14'd0, tiles_x} + {17'd0, tx_i}) << 5;
                        end
                        4'h6: begin // 32bpp RGBA8 4x4 tiles (64B: 32B AR + 32B GB)
                            tiles_x  = (tw + 11'd3) >> 2;
                            tx_i     = wu[9:2];
                            ty_i     = wv[9:2];
                            c_bx     <= {1'b0, wu[1:0]};
                            c_by     <= {1'b0, wv[1:0]};
                            tile_off = ({17'd0, ty_i} * {14'd0, tiles_x} + {17'd0, tx_i}) << 6;
                        end
                        default: begin // 16bpp 4x4 tiles (32B): IA8, RGB565, RGB5A3
                            tiles_x  = (tw + 11'd3) >> 2;
                            tx_i     = wu[9:2];
                            ty_i     = wv[9:2];
                            c_bx     <= {1'b0, wu[1:0]};
                            c_by     <= {1'b0, wv[1:0]};
                            tile_off = ({17'd0, ty_i} * {14'd0, tiles_x} + {17'd0, tx_i}) << 5;
                        end
                    endcase

                    c_tile_pa <= base_pa + tile_off;
                    tt_en     <= 1'b1;
                    tt_we     <= 1'b0;
                    tt_addr   <= 9'((base_pa + tile_off) >> 5);
                    tst       <= TS_TAG_W;
                end

                TS_TAG_W: tst <= TS_TAG_CHK;

                TS_TAG_CHK: begin
                    if (tt_rdata == {1'b1, cache_epoch, c_tile_pa[24:14]}) begin
                        tst <= TS_READ_W0;
                    end else begin
                        fill_word <= 3'd0;
                        tst       <= TS_FILL_REQ;
                    end
                end

                TS_FILL_REQ: begin
                    dma_req  <= 1'b1;
                    dma_addr <= {c_tile_pa[24:5], fill_word, 2'b00};
                    tst      <= TS_FILL_WAIT;
                end

                TS_FILL_WAIT: begin
                    if (dma_ready) begin
                        dma_req  <= 1'b0;
                        tc_en    <= 1'b1;
                        tc_we    <= 1'b1;
                        tc_addr  <= {c_tile_pa[13:5], fill_word};
                        tc_wdata <= dma_rdata;
                        if (fill_word == 3'd7) begin
                            tt_en    <= 1'b1;
                            tt_we    <= 1'b1;
                            tt_addr  <= c_tile_pa[13:5];
                            tt_wdata <= {1'b1, cache_epoch, c_tile_pa[24:14]};
                            tst      <= TS_READ_W0;
                        end else begin
                            fill_word <= fill_word + 3'd1;
                            tst       <= TS_FILL_REQ;
                        end
                    end
                end

                TS_READ_W0: begin
                    case (c_fmt)
                        4'hE: begin
                            sub_blk   = {1'b0, c_by[2], c_bx[2]};
                            word_idx0 = {sub_blk[1:0], 1'b0};
                        end
                        4'h0, 4'h8: word_idx0 = c_by;
                        4'h1, 4'h2, 4'h9: word_idx0 = {c_by[1:0], c_bx[2]};
                        default: word_idx0 = {c_by[1:0], c_bx[1]};
                    endcase
                    tc_en   <= 1'b1;
                    tc_we   <= 1'b0;
                    tc_addr <= {c_tile_pa[13:5], word_idx0};
                    tst     <= TS_W0_W;
                end

                TS_W0_W: tst <= TS_CAP_W0;

                TS_CAP_W0: begin
                    w0_lat <= tc_rdata;
                    if (c_fmt == 4'hE) begin
                        sub_blk   = {1'b0, c_by[2], c_bx[2]};
                        word_idx1 = {sub_blk[1:0], 1'b1};
                        tc_en     <= 1'b1;
                        tc_we     <= 1'b0;
                        tc_addr   <= {c_tile_pa[13:5], word_idx1};
                        tst       <= TS_W1_W;
                    end else begin
                        case (c_fmt)
                            4'h0: begin // I4
                                b_sel = 8'(tc_rdata >> ((3 - c_bx[2:1]) * 8));
                                nib   = c_bx[0] ? b_sel[3:0] : b_sel[7:4];
                                tap_r <= {nib, nib}; tap_g <= {nib, nib}; tap_b <= {nib, nib}; tap_a <= {nib, nib};
                                tst   <= TS_TAP_COMMIT;
                            end
                            4'h1: begin // I8
                                b_sel = 8'(tc_rdata >> ((3 - c_bx[1:0]) * 8));
                                tap_r <= b_sel; tap_g <= b_sel; tap_b <= b_sel; tap_a <= b_sel;
                                tst   <= TS_TAP_COMMIT;
                            end
                            4'h2: begin // IA4
                                b_sel = 8'(tc_rdata >> ((3 - c_bx[1:0]) * 8));
                                tap_r <= {b_sel[3:0], b_sel[3:0]}; tap_g <= {b_sel[3:0], b_sel[3:0]};
                                tap_b <= {b_sel[3:0], b_sel[3:0]}; tap_a <= {b_sel[7:4], b_sel[7:4]};
                                tst   <= TS_TAP_COMMIT;
                            end
                            4'h3: begin // IA8
                                h_sel = c_bx[0] ? tc_rdata[15:0] : tc_rdata[31:16];
                                tap_r <= h_sel[7:0]; tap_g <= h_sel[7:0]; tap_b <= h_sel[7:0]; tap_a <= h_sel[15:8];
                                tst   <= TS_TAP_COMMIT;
                            end
                            4'h4: begin // RGB565
                                h_sel = c_bx[0] ? tc_rdata[15:0] : tc_rdata[31:16];
                                rgb0  = rgb565_to_888(h_sel);
                                tap_r <= rgb0[23:16]; tap_g <= rgb0[15:8]; tap_b <= rgb0[7:0]; tap_a <= 8'hFF;
                                tst   <= TS_TAP_COMMIT;
                            end
                            4'h5: begin // RGB5A3
                                h_sel    = c_bx[0] ? tc_rdata[15:0] : tc_rdata[31:16];
                                rgba_tmp = decode_rgb5a3(h_sel);
                                tap_r <= rgba_tmp[31:24]; tap_g <= rgba_tmp[23:16];
                                tap_b <= rgba_tmp[15:8];  tap_a <= rgba_tmp[7:0];
                                tst   <= TS_TAP_COMMIT;
                            end
                            4'h6: begin // RGBA8
                                h_sel = c_bx[0] ? tc_rdata[15:0] : tc_rdata[31:16];
                                if (!rgba8_pass2) begin
                                    rgba8_ar    <= h_sel;
                                    rgba8_pass2 <= 1'b1;
                                    c_tile_pa   <= c_tile_pa + 25'd32;
                                    tt_en       <= 1'b1;
                                    tt_we       <= 1'b0;
                                    tt_addr     <= 9'((c_tile_pa + 25'd32) >> 5);
                                    tst         <= TS_TAG_W;
                                end else begin
                                    tap_a <= rgba8_ar[15:8]; tap_r <= rgba8_ar[7:0];
                                    tap_g <= h_sel[15:8];    tap_b <= h_sel[7:0];
                                    tst   <= TS_TAP_COMMIT;
                                end
                            end
                            4'h8, 4'h9: begin // CI4 / CI8 -> TLUT BRAM lookup!
                                if (c_fmt == 4'h8) begin
                                    b_sel  = 8'(tc_rdata >> ((3 - c_bx[2:1]) * 8));
                                    ci_val = {4'd0, c_bx[0] ? b_sel[3:0] : b_sel[7:4]};
                                end else begin
                                    ci_val = 8'(tc_rdata >> ((3 - c_bx[1:0]) * 8));
                                end
                                tlut_base_off = {tx_tlut[c_map][4:0], 8'd0};
                                tl_en   <= 1'b1;
                                tl_we   <= 1'b0;
                                tl_addr <= tlut_base_off + {5'd0, ci_val};
                                tst     <= TS_TLUT_W;
                            end
                            default: begin
                                tap_r <= 8'hFF; tap_g <= 8'hFF; tap_b <= 8'hFF; tap_a <= 8'hFF;
                                tst   <= TS_TAP_COMMIT;
                            end
                        endcase
                    end
                end

                TS_W1_W: tst <= TS_CAP_W1;

                TS_CAP_W1: begin
                    cmpr_c0  = w0_lat[31:16];
                    cmpr_c1  = w0_lat[15:0];
                    b_sel    = 8'(tc_rdata >> ((3 - c_by[1:0]) * 8));
                    cmpr_idx = 2'(b_sel >> ((3 - c_bx[1:0]) * 2));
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
                                cmpr_a  = 8'h00;
                            end
                        endcase
                    end
                    tap_r <= rgb_out[23:16]; tap_g <= rgb_out[15:8]; tap_b <= rgb_out[7:0]; tap_a <= cmpr_a;
                    tst   <= TS_TAP_COMMIT;
                end

                TS_TLUT_W: tst <= TS_TLUT_CAP;

                TS_TLUT_CAP: begin
                    rgba_tmp = decode_tlut_entry(tx_tlut[c_map][11:10], tl_rdata);
                    tap_r <= rgba_tmp[31:24]; tap_g <= rgba_tmp[23:16];
                    tap_b <= rgba_tmp[15:8];  tap_a <= rgba_tmp[7:0];
                    tst   <= TS_TAP_COMMIT;
                end

                // Commit decoded tap: emit directly for NEAREST, or accumulate 4 taps for 2x2 BILINEAR!
                TS_TAP_COMMIT: begin
                    if (!b_en) begin
                        resp_r <= tap_r; resp_g <= tap_g; resp_b <= tap_b; resp_a <= tap_a;
                        resp_valid <= 1'b1;
                        tst        <= TS_IDLE;
                    end else begin
                        wx    = b_tap[0] ? {1'b0, b_fu} : (5'd16 - {1'b0, b_fu});
                        wy    = b_tap[1] ? {1'b0, b_fv} : (5'd16 - {1'b0, b_fv});
                        w_tap = 9'(wx) * 9'(wy); // [0..256], sum over 4 taps == 256
                        nr    = b_acc_r + ({9'd0, tap_r} * {8'd0, w_tap});
                        ng    = b_acc_g + ({9'd0, tap_g} * {8'd0, w_tap});
                        nb    = b_acc_b + ({9'd0, tap_b} * {8'd0, w_tap});
                        na    = b_acc_a + ({9'd0, tap_a} * {8'd0, w_tap});
                        b_acc_r <= nr; b_acc_g <= ng; b_acc_b <= nb; b_acc_a <= na;
                        if (b_tap == 2'd3) begin
                            resp_r <= 8'((nr + 17'd128) >> 8);
                            resp_g <= 8'((ng + 17'd128) >> 8);
                            resp_b <= 8'((nb + 17'd128) >> 8);
                            resp_a <= 8'((na + 17'd128) >> 8);
                            resp_valid <= 1'b1;
                            tst        <= TS_IDLE;
                        end else begin
                            b_tap <= b_tap + 2'd1;
                            tst   <= TS_LAUNCH_TAP;
                        end
                    end
                end

                // BP_TLUT_LOAD DMA Engine
                TS_TLUT_DMA_REQ: begin
                    dma_req  <= 1'b1;
                    dma_addr <= tlut_src_addr;
                    tst      <= TS_TLUT_DMA_W0;
                end

                TS_TLUT_DMA_W0: begin
                    if (dma_ready) begin
                        dma_req       <= 1'b0;
                        tlut_word_lat <= dma_rdata;
                        tl_en         <= 1'b1;
                        tl_we         <= 1'b1;
                        tl_addr       <= tlut_dst_idx;
                        tl_wdata      <= dma_rdata[31:16];
                        tst           <= TS_TLUT_DMA_W1;
                    end
                end

                TS_TLUT_DMA_W1: begin
                    tl_en    <= 1'b1;
                    tl_we    <= 1'b1;
                    tl_addr  <= tlut_dst_idx + 13'd1;
                    tl_wdata <= tlut_word_lat[15:0];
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
