// flipper_gx_efb.sv — 100% PL GameCube 2 MB EFB in 56×URAM288 + Rasterizer + TEV/TEX + PE Blend + XFB Copy + CPU EFB Peek/Poke
// Architecture:
//   - Full 640×528×48-bit (RGB888 + Z24) native EFB in 56×URAM288 (4 banks × 7 pairs)
//   - Triangle rasterizer with Gouraud RGBA, Z24 depth, and Q12.4 UV barycentric interpolation
//   - Integrated 16-stage programmable TEV (flipper_gx_tev) + Multi-format BRAM Texture Unit (flipper_gx_tex)
//   - Authentic Flipper PE Alpha Blending (BP_BLEND 0x41) + Logic Ops + Z Compare (BP_ZMODE 0x40)
//   - Hardware EFB -> XFB BT.601 YUY2 copy engine with optional simultaneous clear
//   - Direct CPU EFB peek/poke port (0xC800_0000 color / 0xC840_0000 Z)
`timescale 1ns / 1ps

module efb_uram_bank #(
    parameter int DEPTH = 28672 // 7 × 4096 rows = 7 URAM288
) (
    input  logic        clk,
    input  logic        en,
    input  logic [8:0]  we,     // 9 byte-write enables for 72-bit word
    input  logic [14:0] addr,
    input  logic [71:0] wdata,
    output logic [71:0] rdata
);
    (* ram_style = "ultra" *) logic [71:0] mem [0:DEPTH-1];
    logic [71:0] rd_stage0;

    always_ff @(posedge clk) begin
        if (en) begin
            for (int b = 0; b < 9; b++) begin
                if (we[b]) mem[addr][b*8 +: 8] <= wdata[b*8 +: 8];
            end
            rd_stage0 <= mem[addr];
        end
        rdata <= rd_stage0;
    end
endmodule

module flipper_gx_efb
    import gc_types_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,

    // BP Register Write Snoop (for BP_BLEND 0x41)
    input  logic        bp_we,
    input  logic [7:0]  bp_reg,
    input  logic [23:0] bp_val,

    // Triangle Input from CP/XF
    input  logic        tri_valid,
    output logic        tri_ready,
    input  gx_tri_t     tri_in,

    // TEV Handshake (to flipper_gx_tev)
    output logic        tev_pix_valid,
    output logic [7:0]  tev_ras_r, tev_ras_g, tev_ras_b, tev_ras_a,
    output logic signed [15:0] tev_u_texel,
    output logic signed [15:0] tev_v_texel,
    input  logic        tev_out_valid,
    input  logic        tev_out_alpha_pass,
    input  logic [7:0]  tev_out_r, tev_out_g, tev_out_b, tev_out_a,
    input  logic [23:0] tev_out_ztex,

    // BP Rasterizer Config
    input  logic        bp_z_enable,
    input  logic [2:0]  bp_z_func,
    input  logic        bp_z_update,
    input  logic        bp_color_update,
    input  logic [1:0]  bp_cull_mode,
    input  logic [9:0]  bp_scissor_x0,
    input  logic [9:0]  bp_scissor_y0,
    input  logic [9:0]  bp_scissor_x1,
    input  logic [9:0]  bp_scissor_y1,

    // Copy / Clear Command from CP
    input  logic        copy_start,
    input  logic        copy_to_xfb,
    input  logic        copy_clear,
    input  logic [9:0]  copy_src_x,
    input  logic [9:0]  copy_src_y,
    input  logic [9:0]  copy_w,
    input  logic [9:0]  copy_h,
    input  logic [24:0] copy_dst_addr,
    input  logic [15:0] copy_stride,
    input  logic [7:0]  clear_r,
    input  logic [7:0]  clear_g,
    input  logic [7:0]  clear_b,
    input  logic [23:0] clear_z,
    output logic        efb_busy,

    // Direct CPU EFB Peek/Poke Port (0xC800_0000..0xC87F_FFFF)
    input  logic        cpu_efb_req,
    input  logic        cpu_efb_we,
    input  logic [23:0] cpu_efb_addr,
    input  logic [31:0] cpu_efb_wdata,
    output logic        cpu_efb_ready,
    output logic [31:0] cpu_efb_rdata,

    // MEM1 DMA Write Port -> flipper_mi Master 1 (EFB -> XFB YUY2)
    output logic        dma_req,
    output logic        dma_we,
    output logic [24:0] dma_addr,
    output logic [31:0] dma_wdata,
    input  logic        dma_ready
);

    // -------------------------------------------------------------------------
    // BP_BLEND (0x41) Register
    // -------------------------------------------------------------------------
    logic [23:0] bp_blend_reg;
    logic        bp_zcomp_before_tex; // BP 0x43[6]: 1=Early-Z, 0=Late-Z (after alpha/ztex)
    logic [2:0]  bp_pe_fmt;           // BP 0x43[2:0]: 3 = Z24 copy mode
    logic [1:0]  bp_ztex_op;          // BP 0xF5[3:2]: 0=DISABLE, 1=ADD, 2=REPLACE
    logic [8:0]  bp_copy_yscale;      // BP 0x4E[8:0]: 256 / y_scale (default 256 = 1.0x)
    logic [3:0]  bp_copy_fmt;         // BP 0x52 {bit3, bits[6:4]}: EFB->Tex format
    logic        bp_copy_half;        // BP 0x52[9]: 2x2 downsample
    logic        bp_copy_ys_en;       // BP 0x52[10]: enable Y-scale on EFB->XFB
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bp_blend_reg        <= 24'h00_0008; // color_upd=1, blend_en=0
            bp_zcomp_before_tex <= 1'b1;
            bp_pe_fmt           <= 3'd0;
            bp_ztex_op          <= 2'd0;
            bp_copy_yscale      <= 9'd256;
            bp_copy_fmt         <= 4'd6;
            bp_copy_half        <= 1'b0;
            bp_copy_ys_en       <= 1'b0;
        end else if (bp_we) begin
            if (bp_reg == BP_BLEND) bp_blend_reg        <= bp_val;
            if (bp_reg == 8'h43) begin
                bp_pe_fmt           <= bp_val[2:0];
                bp_zcomp_before_tex <= bp_val[6];
            end
            if (bp_reg == 8'h4E)    bp_copy_yscale      <= bp_val[8:0];
            if (bp_reg == 8'h52) begin
                bp_copy_fmt         <= {bp_val[3], bp_val[6:4]};
                bp_copy_half        <= bp_val[9];
                bp_copy_ys_en       <= bp_val[10];
            end
            if (bp_reg == 8'hF5)    bp_ztex_op          <= bp_val[3:2];
        end
    end
    wire       blend_en    = bp_blend_reg[0];
    wire       blend_sub   = bp_blend_reg[11];
    wire [2:0] blend_dst_f = bp_blend_reg[7:5];
    wire [2:0] blend_src_f = bp_blend_reg[10:8];

    // -------------------------------------------------------------------------
    // 56 × URAM288 Native 640×528×48-bit EFB Storage (4 Banks × 7 Pairs)
    // -------------------------------------------------------------------------
    logic        uram_en;
    logic        uram_wr_color;
    logic        uram_wr_z;
    logic [9:0]  uram_x;
    logic [9:0]  uram_y;
    logic [23:0] uram_wcolor;
    logic [23:0] uram_wz;

    wire [1:0]  bank_sel  = uram_x[1:0];
    wire [7:0]  x_group   = uram_x[9:2];
    logic [7:0] y_div3;
    logic [1:0] row_sub;
    always_comb begin
        y_div3  = 8'((18'(uram_y) * 18'd342) >> 10);
        row_sub = 2'(uram_y - (10'(y_div3) * 10'd3));
        if (uram_y >= (10'(y_div3) * 10'd3 + 10'd3)) begin
            y_div3  = y_div3 + 8'd1;
            row_sub = 2'(uram_y - (10'(y_div3) * 10'd3));
        end
    end
    wire [14:0] bank_addr = {y_div3, 7'd0} + {2'b00, y_div3, 5'd0} + {7'd0, x_group};

    logic [8:0]  we_lo, we_hi;
    logic [71:0] wr_lo, wr_hi;
    always_comb begin
        we_lo = 9'd0; we_hi = 9'd0;
        wr_lo = 72'd0; wr_hi = 72'd0;
        case (row_sub)
            2'd0: begin
                wr_lo[23:0]  = uram_wcolor;
                wr_lo[47:24] = uram_wz;
                we_lo[2:0]   = {3{uram_wr_color}};
                we_lo[5:3]   = {3{uram_wr_z}};
            end
            2'd1: begin
                wr_lo[71:48] = uram_wcolor;
                wr_hi[23:0]  = uram_wz;
                we_lo[8:6]   = {3{uram_wr_color}};
                we_hi[2:0]   = {3{uram_wr_z}};
            end
            default: begin
                wr_hi[47:24] = uram_wcolor;
                wr_hi[71:48] = uram_wz;
                we_hi[5:3]   = {3{uram_wr_color}};
                we_hi[8:6]   = {3{uram_wr_z}};
            end
        endcase
    end

    logic [71:0] bank_rd_lo [0:3];
    logic [71:0] bank_rd_hi [0:3];
    genvar gi;
    generate
        for (gi = 0; gi < 4; gi = gi + 1) begin : gen_efb_bank
            wire b_en = uram_en && (bank_sel == gi[1:0]);
            efb_uram_bank #(.DEPTH(28672)) u_lo (
                .clk(clk), .en(b_en), .we(b_en ? we_lo : 9'd0),
                .addr(bank_addr), .wdata(wr_lo), .rdata(bank_rd_lo[gi])
            );
            efb_uram_bank #(.DEPTH(28672)) u_hi (
                .clk(clk), .en(b_en), .we(b_en ? we_hi : 9'd0),
                .addr(bank_addr), .wdata(wr_hi), .rdata(bank_rd_hi[gi])
            );
        end
    endgenerate

    logic [1:0] bank_d1, bank_d2, sub_d1, sub_d2;
    always_ff @(posedge clk) begin
        bank_d1 <= bank_sel; bank_d2 <= bank_d1;
        sub_d1  <= row_sub;  sub_d2  <= sub_d1;
    end

    wire [143:0] rd_word144 = {bank_rd_hi[bank_d2], bank_rd_lo[bank_d2]};
    logic [47:0] rd_pix48;
    always_comb begin
        case (sub_d2)
            2'd0:    rd_pix48 = rd_word144[47:0];
            2'd1:    rd_pix48 = rd_word144[95:48];
            default: rd_pix48 = rd_word144[143:96];
        endcase
    end
    wire [23:0] rd_color24 = rd_pix48[23:0];
    wire [23:0] rd_z24     = rd_pix48[47:24];

    // -------------------------------------------------------------------------
    // Helpers: BT.601 RGB->YCbCr, Z Compare, PE Alpha Blending
    // -------------------------------------------------------------------------
    function automatic logic [7:0] clamp8_s(input logic signed [18:0] v);
        if (v < 19'sd0)        clamp8_s = 8'd0;
        else if (v > 19'sd255) clamp8_s = 8'd255;
        else                   clamp8_s = v[7:0];
    endfunction

    function automatic logic [23:0] rgb_to_ycbcr(input logic [23:0] rgb);
        logic signed [18:0] r, g, b, y, cb, cr;
        begin
            r  = $signed({11'd0, rgb[23:16]});
            g  = $signed({11'd0, rgb[15:8]});
            b  = $signed({11'd0, rgb[7:0]});
            // Pure shift-add BT.601 RGB->YCbCr (bit-exact to 66/129/25, -38/-74/112, 112/-94/-18; 0 DSP48E2 -> eliminates DRC AVAL-321/DSPS-2!)
            y  = ((((r <<< 6) + (r <<< 1)) + ((g <<< 7) + g) + ((b <<< 4) + (b <<< 3) + b) + 19'sd128) >>> 8) + 19'sd16;
            cb = (((-((r <<< 5) + (r <<< 2) + (r <<< 1)) - ((g <<< 6) + (g <<< 3) + (g <<< 1)) + ((b <<< 7) - (b <<< 4))) + 19'sd128) >>> 8) + 19'sd128;
            cr = (((((r <<< 7) - (r <<< 4)) - ((g <<< 6) + (g <<< 4) + (g <<< 3) + (g <<< 2) + (g <<< 1)) - ((b <<< 4) + (b <<< 1))) + 19'sd128) >>> 8) + 19'sd128;
            rgb_to_ycbcr = {clamp8_s(y), clamp8_s(cb), clamp8_s(cr)};
        end
    endfunction

    function automatic logic z_compare(input logic [2:0] fn, input logic [23:0] z_new, input logic [23:0] z_old);
        case (fn)
            3'd0: z_compare = 1'b0;
            3'd1: z_compare = (z_new <  z_old);
            3'd2: z_compare = (z_new == z_old);
            3'd3: z_compare = (z_new <= z_old);
            3'd4: z_compare = (z_new >  z_old);
            3'd5: z_compare = (z_new != z_old);
            3'd6: z_compare = (z_new >= z_old);
            3'd7: z_compare = 1'b1;
        endcase
    endfunction

    function automatic logic [8:0] blend_factor_ch(
        input logic [2:0] f,
        input logic [7:0] other_c,
        input logic [7:0] src_a
    );
        case (f)
            3'd0: blend_factor_ch = 9'd0;                        // ZERO
            3'd1: blend_factor_ch = 9'd256;                      // ONE
            3'd2: blend_factor_ch = {1'b0, other_c} + {8'd0, other_c[7]}; // SRCCLR/DSTCLR
            3'd3: blend_factor_ch = 9'd256 - ({1'b0, other_c} + {8'd0, other_c[7]});
            3'd4: blend_factor_ch = {1'b0, src_a} + {8'd0, src_a[7]}; // SRCALPHA
            3'd5: blend_factor_ch = 9'd256 - ({1'b0, src_a} + {8'd0, src_a[7]}); // INVSRCALPHA
            3'd6: blend_factor_ch = 9'd256;                      // DSTALPHA (opaque EFB RGB8)
            3'd7: blend_factor_ch = 9'd0;                        // INVDSTALPHA
        endcase
    endfunction

    function automatic logic [7:0] blend_ch(
        input logic [7:0] sc,
        input logic [7:0] dc,
        input logic [7:0] sa,
        input logic       en,
        input logic       sub,
        input logic [2:0] sf,
        input logic [2:0] df
    );
        logic [8:0] sfac, dfac;
        logic signed [18:0] s_term, d_term, res;
        begin
            if (!en) begin
                blend_ch = sc;
            end else if (sub) begin
                res = $signed({11'd0, dc}) - $signed({11'd0, sc});
                blend_ch = clamp8_s(res);
            end else begin
                sfac   = blend_factor_ch(sf, dc, sa);
                dfac   = blend_factor_ch(df, sc, sa);
                s_term = $signed({2'b00, 17'(sc) * 17'(sfac)});
                d_term = $signed({2'b00, 17'(dc) * 17'(dfac)});
                res    = (s_term + d_term + 19'sd128) >>> 8;
                blend_ch = clamp8_s(res);
            end
        end
    endfunction

    // -------------------------------------------------------------------------
    // Main EFB Rasterizer + TEV + Blend + Copy + CPU Peek/Poke FSM
    // -------------------------------------------------------------------------
    // Pure-LUT 8-bit linear blend for EFB->XFB Y-scale (0 DSP48E2; exact (a+b+1)>>1 at f=128)
    function automatic logic [7:0] lerp8_u(input logic [7:0] a, input logic [7:0] b, input logic [7:0] f);
        logic [16:0] inv_f, prod;
        begin
            inv_f   = 17'd256 - {9'd0, f};
            prod    = ({9'd0, a} * inv_f) + ({9'd0, b} * {9'd0, f}) + 17'd128;
            lerp8_u = prod[15:8];
        end
    endfunction

    typedef enum logic [4:0] {
        ST_IDLE,
        ST_TRI_SETUP,
        ST_TRI_DIV,
        ST_TRI_STEP,
        ST_TRI_INTERP,
        ST_TRI_ZREAD_W1,
        ST_TRI_ZREAD_W2,
        ST_TRI_TEV_WAIT,
        ST_TRI_BLEND_WR,
        ST_COPY_RD0,
        ST_COPY_RD1,
        ST_COPY_W0,
        ST_COPY_CAP0,
        ST_COPY_CAP1,
        ST_COPY_BRD0,
        ST_COPY_BRD1,
        ST_COPY_BW0,
        ST_COPY_BCAP0,
        ST_COPY_BCAP1,
        ST_COPY_PACK_DMA,
        ST_COPY_DMA_WAIT,
        ST_TCOPY_RD,
        ST_TCOPY_W1,
        ST_TCOPY_W2,
        ST_TCOPY_CAP,
        ST_TCOPY_DMA,
        ST_CLEAR_ONLY,
        ST_CPU_RD_W1,
        ST_CPU_RD_W2,
        ST_CPU_RD_W3
    } efb_state_t;

    efb_state_t st;

    assign tri_ready = (st == ST_IDLE) && !copy_start && !cpu_efb_req;
    assign efb_busy  = (st != ST_IDLE);

    // Latched Triangle Vertices
    logic signed [15:0] vx0, vy0, vx1, vy1, vx2, vy2;
    logic [23:0]        vz0, vz1, vz2;
    logic [7:0]         vr0, vg0, vb0, va0, vr1, vg1, vb1, va1, vr2, vg2, vb2, va2;
    logic signed [15:0] vu0, vv0, vu1, vv1, vu2, vv2; // Q12.4 texels
    logic [9:0]         min_x, max_x, min_y, max_y;
    logic [9:0]         px, py;

    // Edge Equations & Reciprocal Divider
    logic signed [31:0] area2;
    logic [31:0]        inv_area;
    logic [5:0]         div_cnt;
    logic [31:0]        div_num, div_den, div_rem, div_q;
    logic signed [31:0] e0_row, e1_row, e2_row;
    logic signed [31:0] e0_cur, e1_cur, e2_cur;
    logic signed [31:0] de0_dx, de1_dx, de2_dx;
    logic               e0_tl, e1_tl, e2_tl;
    logic signed [31:0] de0_dy, de1_dy, de2_dy;

    // Interpolated Pixel Values (exact-width DSP48E2 mapped — zero dead PCIN cascades!)
    logic [23:0]        e0_u24, e1_u24;
    logic [55:0]        u0_mul, u1_mul;
    logic [16:0]        u0_q16, u1_q16, u2_q16;
    logic [16:0]        u0_tmp, u1_tmp;
    logic signed [17:0] u0_s18, u1_s18, u2_s18;
    logic [24:0]        rc0, rc1, rc2, gc0, gc1, gc2, bc0, bc1, bc2, ac0, ac1, ac2;
    logic [40:0]        zc0, zc1, zc2;
    logic signed [33:0] up0, up1, up2, vp0, vp1, vp2;
    logic [7:0]         ras_r_reg, ras_g_reg, ras_b_reg, ras_a_reg;
    logic [23:0]        pix_z_new, pix_z_final;
    logic signed [15:0] pix_u_int, pix_v_int;
    logic [23:0]        dst_rgb_lat, dst_z_lat;
    logic [7:0]         tev_r_lat, tev_g_lat, tev_b_lat, tev_a_lat;

    // Copy / Clear State
    logic        c_to_xfb, c_clear;
    logic [9:0]  c_x0, c_y0, c_w, c_h, c_cx, c_cy;
    logic [24:0] c_row_addr, c_cur_addr;
    logic [15:0] c_stride;
    logic [23:0] c_clr_rgb, c_clr_z;
    logic [23:0] yuv0, yuv1, byuv0, byuv1;
    logic [7:0]  prev_cb, prev_cr, prev_bcb, prev_bcr;
    logic [31:0] yuyv_top_lat;
    logic [8:0]  c_ys_step;
    logic [17:0] c_yacc, c_yacc_max;
    logic [3:0]  c_tex_fmt;
    logic        c_tex_half, c_tex_z, c_rgba8_gb;
    logic [9:0]  c_out_w, c_out_h, c_tx, c_ty;
    logic [2:0]  c_sx;
    logic [1:0]  c_sy, c_pack_cnt;
    logic [31:0] c_pack_w;
    // Scratch combinational vars for Y-Scale & Texture Copy
    logic [9:0]  cb3_t, cr3_t, sx_efb, sy_efb, tw_v;
    logic [31:0] yuyv_cur, next_pack;
    logic [7:0]  tc_pr, tc_pg, tc_pb, tc_py;
    logic [15:0] tc_h16;
    logic [23:0] tc_ycc;
    logic        tc_8bpp, tc_wfull;
    logic [2:0]  tw_m1;
    logic        cpu_is_z_lat;

    logic signed [31:0] a2_tmp;
    logic signed [15:0] bx0, bx1, by0, by1;
    logic signed [31:0] abs_area;
    logic signed [31:0] e0_t, e1_t, e2_t;
    logic [23:0]        c_pix0, c_pix1;
    logic [8:0]         cb_avg, cr_avg;
    logic               inside_tri;
    logic               z_pass, early_z_en, late_z_pass;
    logic [23:0]        late_z_val;
    logic signed [33:0] u_sum, v_sum;
    logic [9:0]         cpu_x, cpu_y;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= ST_IDLE;
            uram_en <= 1'b0; uram_wr_color <= 1'b0; uram_wr_z <= 1'b0;
            uram_x <= 10'd0; uram_y <= 10'd0; uram_wcolor <= 24'd0; uram_wz <= 24'd0;
            dma_req <= 1'b0; dma_we <= 1'b0; dma_addr <= 25'd0; dma_wdata <= 32'd0;
            tev_pix_valid <= 1'b0;
            tev_ras_r <= 8'd0; tev_ras_g <= 8'd0; tev_ras_b <= 8'd0; tev_ras_a <= 8'hFF;
            tev_u_texel <= 16'sd0; tev_v_texel <= 16'sd0;
            cpu_efb_ready <= 1'b0; cpu_efb_rdata <= 32'd0; cpu_is_z_lat <= 1'b0;
            vx0 <= 0; vy0 <= 0; vx1 <= 0; vy1 <= 0; vx2 <= 0; vy2 <= 0;
            vz0 <= 0; vz1 <= 0; vz2 <= 0;
            vr0 <= 0; vg0 <= 0; vb0 <= 0; va0 <= 8'hFF;
            vr1 <= 0; vg1 <= 0; vb1 <= 0; va1 <= 8'hFF;
            vr2 <= 0; vg2 <= 0; vb2 <= 0; va2 <= 8'hFF;
            vu0 <= 0; vv0 <= 0; vu1 <= 0; vv1 <= 0; vu2 <= 0; vv2 <= 0;
            min_x <= 0; max_x <= 0; min_y <= 0; max_y <= 0; px <= 0; py <= 0;
            area2 <= 0; inv_area <= 0; div_cnt <= 0;
            div_num <= 0; div_den <= 1; div_rem <= 0; div_q <= 0;
            e0_row <= 0; e1_row <= 0; e2_row <= 0;
            e0_cur <= 0; e1_cur <= 0; e2_cur <= 0;
            de0_dx <= 0; de1_dx <= 0; de2_dx <= 0;
            de0_dy <= 0; de1_dy <= 0; de2_dy <= 0;
            e0_tl  <= 1'b1; e1_tl <= 1'b1; e2_tl <= 1'b1;
            u0_q16 <= 17'd0; u1_q16 <= 17'd0; u2_q16 <= 17'd0;
            ras_r_reg <= 0; ras_g_reg <= 0; ras_b_reg <= 0; ras_a_reg <= 8'hFF;
            pix_z_new <= 0; pix_z_final <= 0; pix_u_int <= 0; pix_v_int <= 0;
            dst_rgb_lat <= 0; dst_z_lat <= 0;
            tev_r_lat <= 0; tev_g_lat <= 0; tev_b_lat <= 0; tev_a_lat <= 8'hFF;
            c_to_xfb <= 0; c_clear <= 0; c_x0 <= 0; c_y0 <= 0; c_w <= 0; c_h <= 0;
            c_cx <= 0; c_cy <= 0; c_row_addr <= 0; c_cur_addr <= 0; c_stride <= 0;
            c_clr_rgb <= 0; c_clr_z <= 0; yuv0 <= 0; yuv1 <= 0; byuv0 <= 0; byuv1 <= 0;
            prev_cb <= 8'd128; prev_cr <= 8'd128; prev_bcb <= 8'd128; prev_bcr <= 8'd128;
            yuyv_top_lat <= 32'd0; c_ys_step <= 9'd256; c_yacc <= 18'd0; c_yacc_max <= 18'd0;
            c_tex_fmt <= 4'd6; c_tex_half <= 1'b0; c_tex_z <= 1'b0; c_rgba8_gb <= 1'b0;
            c_out_w <= 10'd0; c_out_h <= 10'd0; c_tx <= 10'd0; c_ty <= 10'd0;
            c_sx <= 3'd0; c_sy <= 2'd0; c_pack_cnt <= 2'd0; c_pack_w <= 32'd0;
        end else begin
            uram_en       <= 1'b0;
            uram_wr_color <= 1'b0;
            uram_wr_z     <= 1'b0;
            tev_pix_valid <= 1'b0;
            cpu_efb_ready <= 1'b0;

            case (st)
                ST_IDLE: begin
                    dma_req <= 1'b0;
                    if (cpu_efb_req && !cpu_efb_ready) begin
                        cpu_x = cpu_efb_addr[11:2];
                        cpu_y = cpu_efb_addr[21:12];
                        cpu_is_z_lat <= cpu_efb_addr[22];
                        if (cpu_x >= 10'd640 || cpu_y >= 10'd528) begin
                            cpu_efb_rdata <= 32'd0;
                            cpu_efb_ready <= 1'b1;
                        end else if (cpu_efb_we) begin
                            uram_en       <= 1'b1;
                            uram_x        <= cpu_x;
                            uram_y        <= cpu_y;
                            uram_wr_color <= !cpu_efb_addr[22];
                            uram_wr_z     <=  cpu_efb_addr[22];
                            uram_wcolor   <= cpu_efb_wdata[23:0];
                            uram_wz       <= cpu_efb_wdata[23:0];
                            cpu_efb_ready <= 1'b1;
                        end else begin
                            uram_en <= 1'b1;
                            uram_x  <= cpu_x;
                            uram_y  <= cpu_y;
                            st      <= ST_CPU_RD_W1;
                        end
                    end else if (copy_start) begin
                        c_to_xfb   <= copy_to_xfb;
                        c_clear    <= copy_clear;
                        c_x0       <= copy_src_x;
                        c_y0       <= copy_src_y;
                        c_w        <= (copy_w == 10'd0) ? 10'd640 : copy_w;
                        c_h        <= (copy_h == 10'd0) ? 10'd480 : copy_h;
                        c_cx       <= 10'd0;
                        c_cy       <= 10'd0;
                        c_row_addr <= copy_dst_addr;
                        c_cur_addr <= copy_dst_addr;
                        c_stride   <= copy_stride;
                        c_clr_rgb  <= {clear_r, clear_g, clear_b};
                        c_clr_z    <= clear_z;
                        c_yacc     <= 18'd0;
                        c_yacc_max <= {((copy_h == 10'd0) ? 10'd479 : (copy_h - 10'd1)), 8'd0};
                        c_ys_step  <= (bp_copy_ys_en && (bp_copy_yscale != 9'd0) && (bp_copy_yscale < 9'd256))
                                      ? bp_copy_yscale : 9'd256;
                        c_tex_fmt  <= bp_copy_fmt;
                        c_tex_half <= bp_copy_half;
                        c_tex_z    <= (bp_pe_fmt == 3'd3);
                        c_rgba8_gb <= 1'b0;
                        c_out_w    <= bp_copy_half ? (((copy_w == 10'd0) ? 10'd640 : copy_w) >> 1)
                                                   :  ((copy_w == 10'd0) ? 10'd640 : copy_w);
                        c_out_h    <= bp_copy_half ? (((copy_h == 10'd0) ? 10'd480 : copy_h) >> 1)
                                                   :  ((copy_h == 10'd0) ? 10'd480 : copy_h);
                        c_tx       <= 10'd0; c_ty <= 10'd0; c_sx <= 3'd0; c_sy <= 2'd0;
                        c_pack_cnt <= 2'd0;  c_pack_w <= 32'd0;
                        if (copy_to_xfb)                   st <= ST_COPY_RD0;
                        else if (copy_dst_addr != 25'd0)    st <= ST_TCOPY_RD;
                        else if (copy_clear)               st <= ST_CLEAR_ONLY;
                        else                               st <= ST_IDLE;
                    end else if (tri_valid) begin
                        vx0 <= tri_in.x0; vy0 <= tri_in.y0; vz0 <= tri_in.z0;
                        vr0 <= tri_in.r0; vg0 <= tri_in.g0; vb0 <= tri_in.b0; va0 <= tri_in.a0;
                        vu0 <= tri_in.u0; vv0 <= tri_in.v0;
                        vx1 <= tri_in.x1; vy1 <= tri_in.y1; vz1 <= tri_in.z1;
                        vr1 <= tri_in.r1; vg1 <= tri_in.g1; vb1 <= tri_in.b1; va1 <= tri_in.a1;
                        vu1 <= tri_in.u1; vv1 <= tri_in.v1;
                        vx2 <= tri_in.x2; vy2 <= tri_in.y2; vz2 <= tri_in.z2;
                        vr2 <= tri_in.r2; vg2 <= tri_in.g2; vb2 <= tri_in.b2; va2 <= tri_in.a2;
                        vu2 <= tri_in.u2; vv2 <= tri_in.v2;
                        st  <= ST_TRI_SETUP;
                    end
                end

                ST_CPU_RD_W1: st <= ST_CPU_RD_W2;
                ST_CPU_RD_W2: st <= ST_CPU_RD_W3;
                ST_CPU_RD_W3: begin
                    cpu_efb_rdata <= cpu_is_z_lat ? {8'h00, rd_z24} : {8'hFF, rd_color24};
                    cpu_efb_ready <= 1'b1;
                    st            <= ST_IDLE;
                end

                ST_TRI_SETUP: begin
                    a2_tmp = (32'(vx1 - vx0) * 32'(vy2 - vy0)) - (32'(vy1 - vy0) * 32'(vx2 - vx0));
                    area2 <= a2_tmp;
                    if (a2_tmp == 32'sd0 ||
                        (bp_cull_mode == 2'd3) ||
                        // Authentic Flipper BP 0x00[15:14] (SDK cm2hw[]={0,2,1,3}): 1=cull CCW (<0), 2=cull CW (>0)
                        (bp_cull_mode == 2'd1 && a2_tmp < 32'sd0) ||
                        (bp_cull_mode == 2'd2 && a2_tmp > 32'sd0)) begin
                        st <= ST_IDLE;
                    end else begin
                        bx0 = vx0; if (vx1 < bx0) bx0 = vx1; if (vx2 < bx0) bx0 = vx2;
                        bx1 = vx0; if (vx1 > bx1) bx1 = vx1; if (vx2 > bx1) bx1 = vx2;
                        by0 = vy0; if (vy1 < by0) by0 = vy1; if (vy2 < by0) by0 = vy2;
                        by1 = vy0; if (vy1 > by1) by1 = vy1; if (vy2 > by1) by1 = vy2;

                        if (bx0 < $signed({6'd0, bp_scissor_x0})) bx0 = $signed({6'd0, bp_scissor_x0});
                        if (by0 < $signed({6'd0, bp_scissor_y0})) by0 = $signed({6'd0, bp_scissor_y0});
                        if (bx1 > $signed({6'd0, bp_scissor_x1})) bx1 = $signed({6'd0, bp_scissor_x1});
                        if (by1 > $signed({6'd0, bp_scissor_y1})) by1 = $signed({6'd0, bp_scissor_y1});
                        if (bx0 < 16'sd0) bx0 = 16'sd0;
                        if (by0 < 16'sd0) by0 = 16'sd0;
                        if (bx1 >= 16'sd640) bx1 = 16'sd639;
                        if (by1 >= 16'sd528) by1 = 16'sd527;

                        if (bx0 > bx1 || by0 > by1) begin
                            st <= ST_IDLE;
                        end else begin
                            min_x <= bx0[9:0]; max_x <= bx1[9:0];
                            min_y <= by0[9:0]; max_y <= by1[9:0];
                            px    <= bx0[9:0]; py    <= by0[9:0];

                            if (a2_tmp > 32'sd0) begin
                                de0_dx <= 32'(vy1 - vy2); de0_dy <= 32'(vx2 - vx1);
                                de1_dx <= 32'(vy2 - vy0); de1_dy <= 32'(vx0 - vx2);
                                de2_dx <= 32'(vy0 - vy1); de2_dy <= 32'(vx1 - vx0);
                                e0_t = (32'(vx2 - vx1) * 32'(by0 - vy1)) - (32'(vy2 - vy1) * 32'(bx0 - vx1));
                                e1_t = (32'(vx0 - vx2) * 32'(by0 - vy2)) - (32'(vy0 - vy2) * 32'(bx0 - vx2));
                                e2_t = (32'(vx1 - vx0) * 32'(by0 - vy0)) - (32'(vy1 - vy0) * 32'(bx0 - vx0));
                                abs_area = a2_tmp;
                            end else begin
                                de0_dx <= 32'(vy2 - vy1); de0_dy <= 32'(vx1 - vx2);
                                de1_dx <= 32'(vy0 - vy2); de1_dy <= 32'(vx2 - vx0);
                                de2_dx <= 32'(vy1 - vy0); de2_dy <= 32'(vx0 - vx1);
                                e0_t = -((32'(vx2 - vx1) * 32'(by0 - vy1)) - (32'(vy2 - vy1) * 32'(bx0 - vx1)));
                                e1_t = -((32'(vx0 - vx2) * 32'(by0 - vy2)) - (32'(vy0 - vy2) * 32'(bx0 - vx2)));
                                e2_t = -((32'(vx1 - vx0) * 32'(by0 - vy0)) - (32'(vy1 - vy0) * 32'(bx0 - vx0)));
                                abs_area = -a2_tmp;
                            end
                            e0_row <= e0_t; e1_row <= e1_t; e2_row <= e2_t;
                            e0_cur <= e0_t; e1_cur <= e1_t; e2_cur <= e2_t;

                            div_num <= 32'h8000_0000;
                            div_den <= abs_area;
                            div_rem <= 32'd0;
                            div_q   <= 32'd0;
                            div_cnt <= 6'd32;
                            st      <= ST_TRI_DIV;
                        end
                    end
                end

                ST_TRI_DIV: begin
                    logic [32:0] rem_next;
                    rem_next = {div_rem, div_num[31]};
                    if (rem_next >= {1'b0, div_den}) begin
                        div_rem <= rem_next[31:0] - div_den;
                        div_q   <= {div_q[30:0], 1'b1};
                    end else begin
                        div_rem <= rem_next[31:0];
                        div_q   <= {div_q[30:0], 1'b0};
                    end
                    div_num <= {div_num[30:0], 1'b0};
                    if (div_cnt == 6'd1) begin
                        inv_area <= (rem_next >= {1'b0, div_den}) ? {div_q[30:0], 1'b1} : {div_q[30:0], 1'b0};
                        // Authentic Top-Left Fill Rule (excludes bottom/right edges -> 0 font bleed & 0 double-blend seams!)
                        e0_tl    <= (!de0_dx[31] && (de0_dx != 32'd0)) || ((de0_dx == 32'd0) && !de0_dy[31] && (de0_dy != 32'd0));
                        e1_tl    <= (!de1_dx[31] && (de1_dx != 32'd0)) || ((de1_dx == 32'd0) && !de1_dy[31] && (de1_dy != 32'd0));
                        e2_tl    <= (!de2_dx[31] && (de2_dx != 32'd0)) || ((de2_dx == 32'd0) && !de2_dy[31] && (de2_dy != 32'd0));
                        st       <= ST_TRI_STEP;
                    end else begin
                        div_cnt <= div_cnt - 6'd1;
                    end
                end

                ST_TRI_STEP: begin
                    inside_tri = ((!e0_cur[31]) && (e0_tl || (e0_cur != 32'd0))) &&
                                 ((!e1_cur[31]) && (e1_tl || (e1_cur != 32'd0))) &&
                                 ((!e2_cur[31]) && (e2_tl || (e2_cur != 32'd0)));
                    if (inside_tri) begin
                        // Start 2-cycle URAM read of (px, py) to get Z24 and DstRGB24!
                        uram_en <= 1'b1;
                        uram_x  <= px;
                        uram_y  <= py;
                        st      <= ST_TRI_INTERP;
                    end else begin
                        if (px >= max_x) begin
                            if (py >= max_y) st <= ST_IDLE;
                            else begin
                                py     <= py + 10'd1;
                                px     <= min_x;
                                e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy;
                                e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy;
                            end
                        end else begin
                            px     <= px + 10'd1;
                            e0_cur <= e0_cur + de0_dx; e1_cur <= e1_cur + de1_dx; e2_cur <= e2_cur + de2_dx;
                        end
                    end
                end

                // Cycle 1 after URAM read: Stage 1 barycentric weights (exact 24x32 -> registered u0/u1/u2_q16)
                ST_TRI_INTERP: begin
                    e0_u24 = e0_cur[23:0];
                    e1_u24 = e1_cur[23:0];
                    u0_mul = e0_u24 * inv_area;
                    u1_mul = e1_u24 * inv_area;
                    u0_tmp = (u0_mul[55:15] > 41'd65536) ? 17'd65536 : u0_mul[31:15];
                    u1_tmp = (u1_mul[55:15] > 41'd65536) ? 17'd65536 : u1_mul[31:15];
                    u0_q16 <= u0_tmp;
                    u1_q16 <= u1_tmp;
                    u2_q16 <= ((u0_tmp + u1_tmp) >= 17'd65536) ? 17'd0 : (17'd65536 - u0_tmp - u1_tmp);
                    st     <= ST_TRI_ZREAD_W1;
                end

                // Cycle 2 after URAM read: Stage 2 attribute interpolation (exact 17x8, 17x24, 18x16 DSP48E2 -> 0 extra latency!)
                ST_TRI_ZREAD_W1: begin
                    rc0 = u0_q16 * vr0; rc1 = u1_q16 * vr1; rc2 = u2_q16 * vr2;
                    gc0 = u0_q16 * vg0; gc1 = u1_q16 * vg1; gc2 = u2_q16 * vg2;
                    bc0 = u0_q16 * vb0; bc1 = u1_q16 * vb1; bc2 = u2_q16 * vb2;
                    ac0 = u0_q16 * va0; ac1 = u1_q16 * va1; ac2 = u2_q16 * va2;
                    zc0 = u0_q16 * vz0; zc1 = u1_q16 * vz1; zc2 = u2_q16 * vz2;
                    ras_r_reg <= 8'((rc0 + rc1 + rc2) >> 16);
                    ras_g_reg <= 8'((gc0 + gc1 + gc2) >> 16);
                    ras_b_reg <= 8'((bc0 + bc1 + bc2) >> 16);
                    ras_a_reg <= 8'((ac0 + ac1 + ac2) >> 16);
                    pix_z_new <= 24'((zc0 + zc1 + zc2) >> 16);

                    // Exact signed 18-bit x 16-bit -> 34-bit (single DSP48E2 per product, zero dead cascades!)
                    u0_s18 = $signed({1'b0, u0_q16});
                    u1_s18 = $signed({1'b0, u1_q16});
                    u2_s18 = $signed({1'b0, u2_q16});
                    up0 = u0_s18 * vu0; up1 = u1_s18 * vu1; up2 = u2_s18 * vu2;
                    vp0 = u0_s18 * vv0; vp1 = u1_s18 * vv1; vp2 = u2_s18 * vv2;
                    u_sum = up0 + up1 + up2;
                    v_sum = vp0 + vp1 + vp2;
                    pix_u_int <= u_sum[33:20] == 14'd0 ? 16'sd0 : $signed({{2{u_sum[33]}}, u_sum[33:20]});
                    pix_v_int <= v_sum[33:20] == 14'd0 ? 16'sd0 : $signed({{2{v_sum[33]}}, v_sum[33:20]});
                    st        <= ST_TRI_ZREAD_W2;
                end

                // Cycle 3 after URAM read: URAM rdata is now valid! Perform early Z test & launch TEV!
                ST_TRI_ZREAD_W2: begin
                    dst_rgb_lat <= rd_color24;
                    dst_z_lat   <= rd_z24;
                    early_z_en  = bp_zcomp_before_tex && (bp_ztex_op == 2'd0);
                    z_pass      = !early_z_en || !bp_z_enable || z_compare(bp_z_func, pix_z_new, rd_z24);
                    if (z_pass) begin
                        tev_pix_valid <= 1'b1;
                        tev_ras_r     <= ras_r_reg;
                        tev_ras_g     <= ras_g_reg;
                        tev_ras_b     <= ras_b_reg;
                        tev_ras_a     <= ras_a_reg;
                        tev_u_texel   <= pix_u_int;
                        tev_v_texel   <= pix_v_int;
                        st            <= ST_TRI_TEV_WAIT;
                    end else begin
                        // Early Z reject -> advance pixel immediately!
                        if (px >= max_x) begin
                            if (py >= max_y) st <= ST_IDLE;
                            else begin
                                py     <= py + 10'd1;
                                px     <= min_x;
                                e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy;
                                e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy;
                                st     <= ST_TRI_STEP;
                            end
                        end else begin
                            px     <= px + 10'd1;
                            e0_cur <= e0_cur + de0_dx; e1_cur <= e1_cur + de1_dx; e2_cur <= e2_cur + de2_dx;
                            st     <= ST_TRI_STEP;
                        end
                    end
                end

                ST_TRI_TEV_WAIT: begin
                    if (tev_out_valid) begin
                        case (bp_ztex_op)
                            2'd1:   late_z_val = pix_z_new + tev_out_ztex;
                            2'd2:   late_z_val = tev_out_ztex;
                            default: late_z_val = pix_z_new;
                        endcase
                        early_z_en  = bp_zcomp_before_tex && (bp_ztex_op == 2'd0);
                        late_z_pass = early_z_en || !bp_z_enable || z_compare(bp_z_func, late_z_val, dst_z_lat);
                        if (tev_out_alpha_pass && late_z_pass) begin
                            tev_r_lat   <= tev_out_r;
                            tev_g_lat   <= tev_out_g;
                            tev_b_lat   <= tev_out_b;
                            tev_a_lat   <= tev_out_a;
                            pix_z_final <= late_z_val;
                            st          <= ST_TRI_BLEND_WR;
                        end else begin
                            // Alpha Test reject -> advance pixel!
                            if (px >= max_x) begin
                                if (py >= max_y) st <= ST_IDLE;
                                else begin
                                    py     <= py + 10'd1;
                                    px     <= min_x;
                                    e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy;
                                    e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy;
                                    st     <= ST_TRI_STEP;
                                end
                            end else begin
                                px     <= px + 10'd1;
                                e0_cur <= e0_cur + de0_dx; e1_cur <= e1_cur + de1_dx; e2_cur <= e2_cur + de2_dx;
                                st     <= ST_TRI_STEP;
                            end
                        end
                    end
                end

                ST_TRI_BLEND_WR: begin
                    uram_en       <= 1'b1;
                    uram_x        <= px;
                    uram_y        <= py;
                    uram_wr_color <= bp_color_update;
                    uram_wr_z     <= bp_z_update && bp_z_enable;
                    uram_wcolor   <= {
                        blend_ch(tev_r_lat, dst_rgb_lat[23:16], tev_a_lat, blend_en, blend_sub, blend_src_f, blend_dst_f),
                        blend_ch(tev_g_lat, dst_rgb_lat[15:8],  tev_a_lat, blend_en, blend_sub, blend_src_f, blend_dst_f),
                        blend_ch(tev_b_lat, dst_rgb_lat[7:0],   tev_a_lat, blend_en, blend_sub, blend_src_f, blend_dst_f)
                    };
                    uram_wz       <= pix_z_final;

                    if (px >= max_x) begin
                        if (py >= max_y) st <= ST_IDLE;
                        else begin
                            py     <= py + 10'd1;
                            px     <= min_x;
                            e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy;
                            e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy;
                            st     <= ST_TRI_STEP;
                        end
                    end else begin
                        px     <= px + 10'd1;
                        e0_cur <= e0_cur + de0_dx; e1_cur <= e1_cur + de1_dx; e2_cur <= e2_cur + de2_dx;
                        st     <= ST_TRI_STEP;
                    end
                end

                // ---- EFB -> XFB YUY2 Copy Engine (3-tap chroma + BP 0x4E Y-Scale!) ----
                ST_COPY_RD0: begin
                    uram_en <= 1'b1; uram_x <= c_x0 + c_cx; uram_y <= c_y0 + c_yacc[17:8];
                    st <= ST_COPY_RD1;
                end
                ST_COPY_RD1: begin
                    uram_en <= 1'b1; uram_x <= c_x0 + c_cx + 10'd1; uram_y <= c_y0 + c_yacc[17:8];
                    st <= ST_COPY_W0;
                end
                ST_COPY_W0: st <= ST_COPY_CAP0;
                ST_COPY_CAP0: begin
                    c_pix0 = rd_color24;
                    yuv0  <= rgb_to_ycbcr(c_pix0);
                    if (c_clear && (c_ys_step == 9'd256)) begin
                        uram_en <= 1'b1; uram_x <= c_x0 + c_cx; uram_y <= c_y0 + c_yacc[17:8];
                        uram_wr_color <= 1'b1; uram_wr_z <= 1'b1;
                        uram_wcolor <= c_clr_rgb; uram_wz <= c_clr_z;
                    end
                    st <= ST_COPY_CAP1;
                end
                ST_COPY_CAP1: begin
                    c_pix1 = rd_color24;
                    yuv1  <= rgb_to_ycbcr(c_pix1);
                    if (c_clear && (c_ys_step == 9'd256)) begin
                        uram_en <= 1'b1; uram_x <= c_x0 + c_cx + 10'd1; uram_y <= c_y0 + c_yacc[17:8];
                        uram_wr_color <= 1'b1; uram_wr_z <= 1'b1;
                        uram_wcolor <= c_clr_rgb; uram_wz <= c_clr_z;
                    end
                    if (c_yacc[7:0] != 8'd0 && (c_yacc[17:8] + 10'd1 < c_h))
                        st <= ST_COPY_BRD0;
                    else
                        st <= ST_COPY_PACK_DMA;
                end
                ST_COPY_BRD0: begin
                    cb3_t = {2'd0, (c_cx == 10'd0) ? yuv0[15:8] : prev_cb} + {1'b0, yuv0[15:8], 1'b0} + {2'd0, yuv1[15:8]};
                    cr3_t = {2'd0, (c_cx == 10'd0) ? yuv0[7:0]  : prev_cr} + {1'b0, yuv0[7:0],  1'b0} + {2'd0, yuv1[7:0]};
                    yuyv_top_lat <= {yuv0[23:16], cb3_t[9:2], yuv1[23:16], cr3_t[9:2]};
                    prev_cb <= yuv1[15:8];
                    prev_cr <= yuv1[7:0];
                    uram_en <= 1'b1; uram_x <= c_x0 + c_cx; uram_y <= c_y0 + c_yacc[17:8] + 10'd1;
                    st <= ST_COPY_BRD1;
                end
                ST_COPY_BRD1: begin
                    uram_en <= 1'b1; uram_x <= c_x0 + c_cx + 10'd1; uram_y <= c_y0 + c_yacc[17:8] + 10'd1;
                    st <= ST_COPY_BW0;
                end
                ST_COPY_BW0: st <= ST_COPY_BCAP0;
                ST_COPY_BCAP0: begin
                    byuv0 <= rgb_to_ycbcr(rd_color24);
                    st    <= ST_COPY_BCAP1;
                end
                ST_COPY_BCAP1: begin
                    byuv1 <= rgb_to_ycbcr(rd_color24);
                    st    <= ST_COPY_PACK_DMA;
                end
                ST_COPY_PACK_DMA: begin
                    if (c_yacc[7:0] != 8'd0 && (c_yacc[17:8] + 10'd1 < c_h)) begin
                        cb3_t = {2'd0, (c_cx == 10'd0) ? byuv0[15:8] : prev_bcb} + {1'b0, byuv0[15:8], 1'b0} + {2'd0, byuv1[15:8]};
                        cr3_t = {2'd0, (c_cx == 10'd0) ? byuv0[7:0]  : prev_bcr} + {1'b0, byuv0[7:0],  1'b0} + {2'd0, byuv1[7:0]};
                        yuyv_cur = {byuv0[23:16], cb3_t[9:2], byuv1[23:16], cr3_t[9:2]};
                        prev_bcb <= byuv1[15:8];
                        prev_bcr <= byuv1[7:0];
                        dma_wdata <= {
                            lerp8_u(yuyv_top_lat[31:24], yuyv_cur[31:24], c_yacc[7:0]),
                            lerp8_u(yuyv_top_lat[23:16], yuyv_cur[23:16], c_yacc[7:0]),
                            lerp8_u(yuyv_top_lat[15:8],  yuyv_cur[15:8],  c_yacc[7:0]),
                            lerp8_u(yuyv_top_lat[7:0],   yuyv_cur[7:0],   c_yacc[7:0])
                        };
                    end else begin
                        cb3_t = {2'd0, (c_cx == 10'd0) ? yuv0[15:8] : prev_cb} + {1'b0, yuv0[15:8], 1'b0} + {2'd0, yuv1[15:8]};
                        cr3_t = {2'd0, (c_cx == 10'd0) ? yuv0[7:0]  : prev_cr} + {1'b0, yuv0[7:0],  1'b0} + {2'd0, yuv1[7:0]};
                        prev_cb   <= yuv1[15:8];
                        prev_cr   <= yuv1[7:0];
                        dma_wdata <= {yuv0[23:16], cb3_t[9:2], yuv1[23:16], cr3_t[9:2]};
                    end
                    dma_req   <= 1'b1;
                    dma_we    <= 1'b1;
                    dma_addr  <= c_cur_addr;
                    st        <= ST_COPY_DMA_WAIT;
                end
                ST_COPY_DMA_WAIT: begin
                    if (dma_ready) begin
                        dma_req <= 1'b0;
                        if (c_cx + 10'd2 >= c_w) begin
                            if (c_yacc + {9'd0, c_ys_step} > c_yacc_max) begin
                                if (c_clear && (c_ys_step != 9'd256)) begin
                                    c_cx <= 10'd0; c_cy <= 10'd0;
                                    st   <= ST_CLEAR_ONLY;
                                end else begin
                                    st <= ST_IDLE;
                                end
                            end else begin
                                c_yacc     <= c_yacc + {9'd0, c_ys_step};
                                c_cx       <= 10'd0;
                                c_row_addr <= c_row_addr + {9'd0, c_stride};
                                c_cur_addr <= c_row_addr + {9'd0, c_stride};
                                st         <= ST_COPY_RD0;
                            end
                        end else begin
                            c_cx       <= c_cx + 10'd2;
                            c_cur_addr <= c_cur_addr + 25'd4;
                            st         <= ST_COPY_RD0;
                        end
                    end
                end

                // ---- EFB -> Texture Copy Engine (RGBA8 / RGB565 / RGB5A3 / I8 / IA8 + HALF + Z24!) ----
                ST_TCOPY_RD: begin
                    sx_efb = c_x0 + (c_tex_half ? {c_tx[8:0] + {6'd0, c_sx}, 1'b0} : (c_tx + {7'd0, c_sx}));
                    sy_efb = c_y0 + (c_tex_half ? {c_ty[8:0] + {7'd0, c_sy}, 1'b0} : (c_ty + {8'd0, c_sy}));
                    uram_en <= 1'b1;
                    uram_x  <= (sx_efb >= 10'd640) ? 10'd639 : sx_efb;
                    uram_y  <= (sy_efb >= 10'd528) ? 10'd527 : sy_efb;
                    st      <= ST_TCOPY_W1;
                end
                ST_TCOPY_W1: st <= ST_TCOPY_W2;
                ST_TCOPY_W2: st <= ST_TCOPY_CAP;
                ST_TCOPY_CAP: begin
                    tc_pr   = c_tex_z ? rd_z24[23:16] : rd_color24[23:16];
                    tc_pg   = c_tex_z ? rd_z24[15:8]  : rd_color24[15:8];
                    tc_pb   = c_tex_z ? rd_z24[7:0]   : rd_color24[7:0];
                    tc_ycc  = rgb_to_ycbcr(rd_color24);
                    tc_py   = c_tex_z ? rd_z24[23:16] : tc_ycc[23:16];
                    tc_8bpp = (c_tex_fmt[2:0] == 3'd1);
                    case (c_tex_fmt[2:0])
                        3'd3:   tc_h16 = {8'hFF, tc_py};
                        3'd4:   tc_h16 = {tc_pr[7:3], tc_pg[7:2], tc_pb[7:3]};
                        3'd5:   tc_h16 = {1'b1, tc_pr[7:3], tc_pg[7:3], tc_pb[7:3]};
                        default: tc_h16 = c_rgba8_gb ? {tc_pg, tc_pb} : {8'hFF, tc_pr};
                    endcase
                    if (tc_8bpp) begin
                        next_pack = {c_pack_w[23:0], tc_py};
                        tc_wfull  = (c_pack_cnt == 2'd3);
                    end else begin
                        next_pack = {c_pack_w[15:0], tc_h16};
                        tc_wfull  = c_pack_cnt[0];
                    end
                    c_pack_w <= next_pack;
                    if (tc_wfull) begin
                        c_pack_cnt <= 2'd0;
                        dma_req    <= 1'b1;
                        dma_we     <= 1'b1;
                        dma_addr   <= c_cur_addr;
                        dma_wdata  <= next_pack;
                        st         <= ST_TCOPY_DMA;
                    end else begin
                        c_pack_cnt <= c_pack_cnt + 2'd1;
                        c_sx       <= c_sx + 3'd1;
                        st         <= ST_TCOPY_RD;
                    end
                end
                ST_TCOPY_DMA: begin
                    if (dma_ready) begin
                        dma_req    <= 1'b0;
                        c_cur_addr <= c_cur_addr + 25'd4;
                        tw_m1 = (c_tex_fmt[2:0] == 3'd1) ? 3'd7 : 3'd3;
                        tw_v  = (c_tex_fmt[2:0] == 3'd1) ? 10'd8 : 10'd4;
                        if (c_sx >= tw_m1) begin
                            c_sx <= 3'd0;
                            if (c_sy == 2'd3) begin
                                c_sy <= 2'd0;
                                if ((c_tex_fmt[2:0] == 3'd6) && !c_rgba8_gb) begin
                                    c_rgba8_gb <= 1'b1;
                                    st         <= ST_TCOPY_RD;
                                end else begin
                                    c_rgba8_gb <= 1'b0;
                                    if (c_tx + tw_v >= c_out_w) begin
                                        if (c_ty + 10'd4 >= c_out_h) begin
                                            if (c_clear) begin
                                                c_cx <= 10'd0; c_cy <= 10'd0;
                                                st   <= ST_CLEAR_ONLY;
                                            end else begin
                                                st <= ST_IDLE;
                                            end
                                        end else begin
                                            c_tx       <= 10'd0;
                                            c_ty       <= c_ty + 10'd4;
                                            c_row_addr <= c_row_addr + {9'd0, c_stride};
                                            c_cur_addr <= c_row_addr + {9'd0, c_stride};
                                            st         <= ST_TCOPY_RD;
                                        end
                                    end else begin
                                        c_tx <= c_tx + tw_v;
                                        st   <= ST_TCOPY_RD;
                                    end
                                end
                            end else begin
                                c_sy <= c_sy + 2'd1;
                                st   <= ST_TCOPY_RD;
                            end
                        end else begin
                            c_sx <= c_sx + 3'd1;
                            st   <= ST_TCOPY_RD;
                        end
                    end
                end

                ST_CLEAR_ONLY: begin
                    uram_en       <= 1'b1;
                    uram_x        <= c_x0 + c_cx;
                    uram_y        <= c_y0 + c_cy;
                    uram_wr_color <= 1'b1;
                    uram_wr_z     <= 1'b1;
                    uram_wcolor   <= c_clr_rgb;
                    uram_wz       <= c_clr_z;
                    if (c_cx + 10'd1 >= c_w) begin
                        if (c_cy + 10'd1 >= c_h) st <= ST_IDLE;
                        else begin c_cy <= c_cy + 10'd1; c_cx <= 10'd0; end
                    end else begin
                        c_cx <= c_cx + 10'd1;
                    end
                end

                default: st <= ST_IDLE;
            endcase
        end
    end

endmodule
