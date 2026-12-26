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
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            bp_blend_reg <= 24'h00_0008; // color_upd=1, blend_en=0
        else if (bp_we && bp_reg == BP_BLEND)
            bp_blend_reg <= bp_val;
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
    genvar g;
    generate
        for (g = 0; g < 4; g = g + 1) begin : gen_efb_bank
            wire b_en = uram_en && (bank_sel == g[1:0]);
            efb_uram_bank #(.DEPTH(28672)) u_lo (
                .clk(clk), .en(b_en), .we(b_en ? we_lo : 9'd0),
                .addr(bank_addr), .wdata(wr_lo), .rdata(bank_rd_lo[g])
            );
            efb_uram_bank #(.DEPTH(28672)) u_hi (
                .clk(clk), .en(b_en), .we(b_en ? we_hi : 9'd0),
                .addr(bank_addr), .wdata(wr_hi), .rdata(bank_rd_hi[g])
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
            y  = (( 19'sd66 * r + 19'sd129 * g +  19'sd25 * b + 19'sd128) >>> 8) + 19'sd16;
            cb = ((-19'sd38 * r -  19'sd74 * g + 19'sd112 * b + 19'sd128) >>> 8) + 19'sd128;
            cr = ((19'sd112 * r -  19'sd94 * g -  19'sd18 * b + 19'sd128) >>> 8) + 19'sd128;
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
        ST_COPY_PACK_DMA,
        ST_COPY_DMA_WAIT,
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
    logic signed [31:0] de0_dy, de1_dy, de2_dy;

    // Interpolated Pixel Values (DSP48E2 mapped)
    (* use_dsp = "yes" *) logic [47:0] u0_mul, u1_mul;
    logic [16:0]        u0_q16, u1_q16, u2_q16;
    logic [7:0]         ras_r_reg, ras_g_reg, ras_b_reg, ras_a_reg;
    logic [23:0]        pix_z_new;
    logic signed [15:0] pix_u_int, pix_v_int;
    logic [23:0]        dst_rgb_lat, dst_z_lat;
    logic [7:0]         tev_r_lat, tev_g_lat, tev_b_lat, tev_a_lat;

    // Copy / Clear State
    logic        c_to_xfb, c_clear;
    logic [9:0]  c_x0, c_y0, c_w, c_h, c_cx, c_cy;
    logic [24:0] c_row_addr, c_cur_addr;
    logic [15:0] c_stride;
    logic [23:0] c_clr_rgb, c_clr_z;
    logic [23:0] yuv0, yuv1;
    logic        cpu_is_z_lat;

    logic signed [31:0] a2_tmp;
    logic signed [15:0] bx0, bx1, by0, by1;
    logic signed [31:0] abs_area;
    logic signed [31:0] e0_t, e1_t, e2_t;
    logic [23:0]        c_pix0, c_pix1;
    logic [8:0]         cb_avg, cr_avg;
    logic               inside_tri;
    logic               z_pass;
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
            ras_r_reg <= 0; ras_g_reg <= 0; ras_b_reg <= 0; ras_a_reg <= 8'hFF;
            pix_z_new <= 0; pix_u_int <= 0; pix_v_int <= 0;
            dst_rgb_lat <= 0; dst_z_lat <= 0;
            tev_r_lat <= 0; tev_g_lat <= 0; tev_b_lat <= 0; tev_a_lat <= 8'hFF;
            c_to_xfb <= 0; c_clear <= 0; c_x0 <= 0; c_y0 <= 0; c_w <= 0; c_h <= 0;
            c_cx <= 0; c_cy <= 0; c_row_addr <= 0; c_cur_addr <= 0; c_stride <= 0;
            c_clr_rgb <= 0; c_clr_z <= 0; yuv0 <= 0; yuv1 <= 0;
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
                        if (copy_to_xfb)      st <= ST_COPY_RD0;
                        else if (copy_clear)  st <= ST_CLEAR_ONLY;
                        else                  st <= ST_IDLE;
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
                        st       <= ST_TRI_STEP;
                    end else begin
                        div_cnt <= div_cnt - 6'd1;
                    end
                end

                ST_TRI_STEP: begin
                    inside_tri = (!e0_cur[31]) && (!e1_cur[31]) && (!e2_cur[31]);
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

                // Cycle 1 after URAM read: barycentric interpolation (RGBA, Z24, UV)
                ST_TRI_INTERP: begin
                    u0_mul = {16'd0, e0_cur} * {16'd0, inv_area};
                    u1_mul = {16'd0, e1_cur} * {16'd0, inv_area};
                    u0_q16 = (u0_mul[47:15] > 33'd65536) ? 17'd65536 : u0_mul[31:15];
                    u1_q16 = (u1_mul[47:15] > 33'd65536) ? 17'd65536 : u1_mul[31:15];
                    u2_q16 = ((u0_q16 + u1_q16) >= 17'd65536) ? 17'd0 : (17'd65536 - u0_q16 - u1_q16);

                    ras_r_reg <= 8'((25'(u0_q16)*vr0 + 25'(u1_q16)*vr1 + 25'(u2_q16)*vr2) >> 16);
                    ras_g_reg <= 8'((25'(u0_q16)*vg0 + 25'(u1_q16)*vg1 + 25'(u2_q16)*vg2) >> 16);
                    ras_b_reg <= 8'((25'(u0_q16)*vb0 + 25'(u1_q16)*vb1 + 25'(u2_q16)*vb2) >> 16);
                    ras_a_reg <= 8'((25'(u0_q16)*va0 + 25'(u1_q16)*va1 + 25'(u2_q16)*va2) >> 16);
                    pix_z_new <= 24'((41'(u0_q16)*vz0 + 41'(u1_q16)*vz1 + 41'(u2_q16)*vz2) >> 16);

                    // Barycentric UV interpolation (Q12.4 -> integer texel via >>> 20)
                    u_sum = ($signed({17'd0, u0_q16}) * $signed({{18{vu0[15]}}, vu0})) +
                            ($signed({17'd0, u1_q16}) * $signed({{18{vu1[15]}}, vu1})) +
                            ($signed({17'd0, u2_q16}) * $signed({{18{vu2[15]}}, vu2}));
                    v_sum = ($signed({17'd0, u0_q16}) * $signed({{18{vv0[15]}}, vv0})) +
                            ($signed({17'd0, u1_q16}) * $signed({{18{vv1[15]}}, vv1})) +
                            ($signed({17'd0, u2_q16}) * $signed({{18{vv2[15]}}, vv2}));
                    pix_u_int <= u_sum[33:20] == 14'd0 ? 16'sd0 : $signed({{2{u_sum[33]}}, u_sum[33:20]});
                    pix_v_int <= v_sum[33:20] == 14'd0 ? 16'sd0 : $signed({{2{v_sum[33]}}, v_sum[33:20]});

                    st <= ST_TRI_ZREAD_W1;
                end

                // Cycle 2 after URAM read: URAM OREG_A captures rdata on this edge
                ST_TRI_ZREAD_W1: st <= ST_TRI_ZREAD_W2;

                // Cycle 3 after URAM read: URAM rdata is now valid! Perform early Z test & launch TEV!
                ST_TRI_ZREAD_W2: begin
                    dst_rgb_lat <= rd_color24;
                    dst_z_lat   <= rd_z24;
                    z_pass = !bp_z_enable || z_compare(bp_z_func, pix_z_new, rd_z24);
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
                        if (tev_out_alpha_pass) begin
                            tev_r_lat <= tev_out_r;
                            tev_g_lat <= tev_out_g;
                            tev_b_lat <= tev_out_b;
                            tev_a_lat <= tev_out_a;
                            st        <= ST_TRI_BLEND_WR;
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
                    uram_wz       <= pix_z_new;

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

                // ---- EFB -> XFB YUY2 Copy Engine ----
                ST_COPY_RD0: begin
                    uram_en <= 1'b1; uram_x <= c_x0 + c_cx; uram_y <= c_y0 + c_cy;
                    st <= ST_COPY_RD1;
                end
                ST_COPY_RD1: begin
                    uram_en <= 1'b1; uram_x <= c_x0 + c_cx + 10'd1; uram_y <= c_y0 + c_cy;
                    st <= ST_COPY_W0;
                end
                ST_COPY_W0: st <= ST_COPY_CAP0;
                ST_COPY_CAP0: begin
                    c_pix0 = rd_color24;
                    yuv0  <= rgb_to_ycbcr(c_pix0);
                    if (c_clear) begin
                        uram_en <= 1'b1; uram_x <= c_x0 + c_cx; uram_y <= c_y0 + c_cy;
                        uram_wr_color <= 1'b1; uram_wr_z <= 1'b1;
                        uram_wcolor <= c_clr_rgb; uram_wz <= c_clr_z;
                    end
                    st <= ST_COPY_CAP1;
                end
                ST_COPY_CAP1: begin
                    c_pix1 = rd_color24;
                    yuv1  <= rgb_to_ycbcr(c_pix1);
                    if (c_clear) begin
                        uram_en <= 1'b1; uram_x <= c_x0 + c_cx + 10'd1; uram_y <= c_y0 + c_cy;
                        uram_wr_color <= 1'b1; uram_wr_z <= 1'b1;
                        uram_wcolor <= c_clr_rgb; uram_wz <= c_clr_z;
                    end
                    st <= ST_COPY_PACK_DMA;
                end
                ST_COPY_PACK_DMA: begin
                    cb_avg    = {1'b0, yuv0[15:8]} + {1'b0, yuv1[15:8]};
                    cr_avg    = {1'b0, yuv0[7:0]}  + {1'b0, yuv1[7:0]};
                    dma_req   <= 1'b1;
                    dma_we    <= 1'b1;
                    dma_addr  <= c_cur_addr;
                    dma_wdata <= {yuv0[23:16], cb_avg[8:1], yuv1[23:16], cr_avg[8:1]};
                    st        <= ST_COPY_DMA_WAIT;
                end
                ST_COPY_DMA_WAIT: begin
                    if (dma_ready) begin
                        dma_req <= 1'b0;
                        if (c_cx + 10'd2 >= c_w) begin
                            if (c_cy + 10'd1 >= c_h) st <= ST_IDLE;
                            else begin
                                c_cy       <= c_cy + 10'd1;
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
