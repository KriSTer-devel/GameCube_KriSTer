// flipper_gx_efb.sv — 100% PL GameCube Flipper Embedded Frame Buffer (2 MB = 640x528 x 48-bit)
// Mapped natively onto 56 of KV260's 64 UltraRAM (URAM288) blocks via 3-row vertical strip packing:
//   4 interleaved banks x 28,672 words (7 URAM288 cascade) x 2 lanes (144 bits = 3 x 48-bit pixels)
//   = 56 URAM288 EXACTLY, with native 9-bit byte write enables allowing independent 1-cycle
//   RGB8 (3 bytes) and Z24 (3 bytes) updates with ZERO read-modify-write!
//
// Integrates:
//   1. Hardware EFB Clear Engine
//   2. Hardware Z24 Depth-Tested Gouraud-Shaded 3D Triangle Rasterizer (DSP48E2 barycentric)
//   3. Hardware BT.601 RGB888 -> YUY2 (4:2:2) EFB-to-XFB Copy + Atomic Clear DMA Engine
`timescale 1ns / 1ps

module efb_uram_bank #(
    parameter int DEPTH = 28672 // 7 x 4096 = 7 URAM288 blocks
) (
    input  logic        clk,
    input  logic        en,
    input  logic [8:0]  we,
    input  logic [14:0] addr,
    input  logic [71:0] wdata,
    output logic [71:0] rdata
);
    (* ram_style = "ultra" *) logic [71:0] mem [0:DEPTH-1];
    logic [71:0] mem_pipe;

    integer b;
    always_ff @(posedge clk) begin
        if (en) begin
            for (b = 0; b < 9; b = b + 1) begin
                if (we[b])
                    mem[addr][b*8 +: 8] <= wdata[b*8 +: 8];
            end
            mem_pipe <= mem[addr];
        end
        rdata <= mem_pipe; // 2-cycle registered URAM output (OREG_A)
    end
endmodule

module flipper_gx_efb
    import gc_types_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,

    // Triangle Input from GX CP/XF
    input  logic        tri_valid,
    output logic        tri_ready,
    input  gx_tri_t     tri_in,

    // BP Pipeline State
    input  logic        bp_z_enable,
    input  logic [2:0]  bp_z_func,      // 0:NEVER 1:LESS 2:EQ 3:LEQ 4:GT 5:NEQ 6:GEQ 7:ALWAYS
    input  logic        bp_z_update,
    input  logic        bp_color_update,
    input  logic [1:0]  bp_cull_mode,   // 0:NONE 1:FRONT 2:BACK 3:ALL
    input  logic [9:0]  bp_scissor_x0,
    input  logic [9:0]  bp_scissor_y0,
    input  logic [9:0]  bp_scissor_x1,
    input  logic [9:0]  bp_scissor_y1,

    // BP Copy / Clear Command Interface
    input  logic        copy_start,
    input  logic        copy_to_xfb,    // BP_COPY[14]
    input  logic        copy_clear,     // BP_COPY[11]
    input  logic [9:0]  copy_src_x,
    input  logic [9:0]  copy_src_y,
    input  logic [9:0]  copy_w,         // width in pixels (1..640)
    input  logic [9:0]  copy_h,         // height in pixels (1..528)
    input  logic [24:0] copy_dst_addr,  // MEM1 byte address (BP_COPY_DST << 5)
    input  logic [15:0] copy_stride,    // MEM1 stride in bytes (BP_COPY_STRIDE << 5)
    input  logic [7:0]  clear_r,
    input  logic [7:0]  clear_g,
    input  logic [7:0]  clear_b,
    input  logic [23:0] clear_z,
    output logic        efb_busy,

    // MEM1 DMA Write Port (to flipper_mi Master 1)
    output logic        dma_req,
    output logic        dma_we,
    output logic [24:0] dma_addr,
    output logic [31:0] dma_wdata,
    input  logic        dma_ready
);

    // -------------------------------------------------------------------------
    // 56-URAM288 Native 640x528x48b On-Chip EFB (4 banks x 2 lanes x 7 URAM288)
    // -------------------------------------------------------------------------
    logic [9:0]  mem_x;
    logic [9:0]  mem_y;
    logic        mem_en;
    logic        mem_we_color;
    logic        mem_we_z;
    logic [23:0] mem_wcolor;
    logic [23:0] mem_wz;

    // Exact floor(y / 3) for y in 0..2047: (y * 1366) >> 12
    wire [21:0] y_mul3    = {12'd0, mem_y} * 22'd1366;
    wire [7:0]  row_grp   = y_mul3[19:12];               // 0..175
    wire [1:0]  row_sub   = mem_y[1:0] - (row_grp[1:0] + {row_grp[0], 1'b0}); // exact y - 3*row_grp mod 4
    wire [1:0]  bank_sel  = row_grp[1:0];                // 0..3 interleaved
    wire [5:0]  local_grp = row_grp[7:2];                // 0..43
    wire [14:0] bank_addr = ({local_grp, 9'd0}) + ({2'd0, local_grp, 7'd0}) + {5'd0, mem_x}; // 0..28,159

    // Expand 48-bit pixel & byte-write enables into 144-bit {hi[71:0], lo[71:0]}
    logic [71:0] wr_lo, wr_hi;
    logic [8:0]  we_lo, we_hi;
    always_comb begin
        wr_lo = 72'd0; wr_hi = 72'd0;
        we_lo = 9'd0;  we_hi = 9'd0;
        case (row_sub)
            2'd0: begin
                wr_lo[23:0]  = mem_wcolor;
                wr_lo[47:24] = mem_wz;
                we_lo[2:0]   = {3{mem_we_color}};
                we_lo[5:3]   = {3{mem_we_z}};
            end
            2'd1: begin
                wr_lo[71:48] = mem_wcolor;
                wr_hi[23:0]  = mem_wz;
                we_lo[8:6]   = {3{mem_we_color}};
                we_hi[2:0]   = {3{mem_we_z}};
            end
            default: begin // 2'd2
                wr_hi[47:24] = mem_wcolor;
                wr_hi[71:48] = mem_wz;
                we_hi[5:3]   = {3{mem_we_color}};
                we_hi[8:6]   = {3{mem_we_z}};
            end
        endcase
    end

    logic [71:0] bank_rd_lo [0:3];
    logic [71:0] bank_rd_hi [0:3];

    genvar g;
    generate
        for (g = 0; g < 4; g = g + 1) begin : gen_efb_bank
            wire b_en = mem_en && (bank_sel == g[1:0]);
            efb_uram_bank #(.DEPTH(28672)) u_lo (
                .clk   (clk),
                .en    (b_en),
                .we    (b_en ? we_lo : 9'd0),
                .addr  (bank_addr),
                .wdata (wr_lo),
                .rdata (bank_rd_lo[g])
            );
            efb_uram_bank #(.DEPTH(28672)) u_hi (
                .clk   (clk),
                .en    (b_en),
                .we    (b_en ? we_hi : 9'd0),
                .addr  (bank_addr),
                .wdata (wr_hi),
                .rdata (bank_rd_hi[g])
            );
        end
    endgenerate

    // Pipeline bank_sel & row_sub by 2 cycles to match efb_uram_bank 2-cycle read latency
    logic [1:0] bank_d1, bank_d2;
    logic [1:0] sub_d1, sub_d2;
    always_ff @(posedge clk) begin
        bank_d1 <= bank_sel;
        bank_d2 <= bank_d1;
        sub_d1  <= row_sub;
        sub_d2  <= sub_d1;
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
    // BT.601 Studio-Range RGB888 -> YCbCr Helper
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

    function automatic logic z_compare(
        input logic [2:0]  fn,
        input logic [23:0] z_new,
        input logic [23:0] z_old
    );
        case (fn)
            3'd0: z_compare = 1'b0;              // NEVER
            3'd1: z_compare = (z_new <  z_old);  // LESS
            3'd2: z_compare = (z_new == z_old);  // EQUAL
            3'd3: z_compare = (z_new <= z_old);  // LEQUAL
            3'd4: z_compare = (z_new >  z_old);  // GREATER
            3'd5: z_compare = (z_new != z_old);  // NEQUAL
            3'd6: z_compare = (z_new >= z_old);  // GEQUAL
            3'd7: z_compare = 1'b1;              // ALWAYS
        endcase
    endfunction

    // -------------------------------------------------------------------------
    // Main EFB Rasterizer & EFB->XFB Copy State Machine
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_IDLE,
        ST_TRI_SETUP,
        ST_TRI_DIV,
        ST_TRI_STEP,
        ST_TRI_INTERP,
        ST_TRI_ZREAD_W1,
        ST_TRI_ZTEST_WR,
        ST_COPY_RD0,
        ST_COPY_RD1,
        ST_COPY_W0,
        ST_COPY_CAP0,
        ST_COPY_CAP1,
        ST_COPY_PACK_DMA,
        ST_COPY_DMA_WAIT,
        ST_CLEAR_ONLY
    } efb_state_t;

    efb_state_t st;

    assign tri_ready = (st == ST_IDLE) && !copy_start;
    assign efb_busy  = (st != ST_IDLE);

    // Latched Triangle Vertices
    logic signed [15:0] vx0, vy0, vx1, vy1, vx2, vy2;
    logic [23:0]        vz0, vz1, vz2;
    logic [7:0]         vr0, vg0, vb0, vr1, vg1, vb1, vr2, vg2, vb2;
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
    logic [23:0]        pix_rgb_new;
    logic [23:0]        pix_z_new;

    // Copy / Clear State
    logic        c_to_xfb, c_clear;
    logic [9:0]  c_src_x, c_src_y, c_w, c_h;
    logic [9:0]  c_x, c_y;
    logic [24:0] c_dst_line, c_dst_cur;
    logic [15:0] c_stride;
    logic [23:0] c_rgb0, c_rgb1;
    logic [23:0] c_clr_rgb, c_clr_z;

    // Combinational helpers
    logic signed [31:0] a2_calc;
    logic signed [15:0] bx_min, bx_max, by_min, by_max;
    logic [32:0]        div_sub;
    logic [23:0]        ycc0, ycc1;
    logic [8:0]         cb_sum, cr_sum;
    logic [24:0]        r_acc, g_acc, b_acc;
    logic [40:0]        z_acc;
    logic [9:0]         sc_x1_c, sc_y1_c;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st          <= ST_IDLE;
            mem_en      <= 1'b0;
            mem_we_color<= 1'b0;
            mem_we_z    <= 1'b0;
            mem_x       <= 10'd0;
            mem_y       <= 10'd0;
            mem_wcolor  <= 24'd0;
            mem_wz      <= 24'd0;
            dma_req     <= 1'b0;
            dma_we      <= 1'b1;
            dma_addr    <= 25'd0;
            dma_wdata   <= 32'd0;
            vx0 <= 0; vy0 <= 0; vx1 <= 0; vy1 <= 0; vx2 <= 0; vy2 <= 0;
            vz0 <= 0; vz1 <= 0; vz2 <= 0;
            vr0 <= 0; vg0 <= 0; vb0 <= 0;
            vr1 <= 0; vg1 <= 0; vb1 <= 0;
            vr2 <= 0; vg2 <= 0; vb2 <= 0;
            min_x <= 0; max_x <= 0; min_y <= 0; max_y <= 0;
            px <= 0; py <= 0;
            area2 <= 0; inv_area <= 0;
            div_cnt <= 0; div_num <= 0; div_den <= 0; div_rem <= 0; div_q <= 0;
            e0_row <= 0; e1_row <= 0; e2_row <= 0;
            e0_cur <= 0; e1_cur <= 0; e2_cur <= 0;
            de0_dx <= 0; de1_dx <= 0; de2_dx <= 0;
            de0_dy <= 0; de1_dy <= 0; de2_dy <= 0;
            u0_mul <= 0; u1_mul <= 0;
            u0_q16 <= 0; u1_q16 <= 0; u2_q16 <= 0;
            pix_rgb_new <= 0; pix_z_new <= 0;
            c_to_xfb <= 0; c_clear <= 0;
            c_src_x <= 0; c_src_y <= 0; c_w <= 0; c_h <= 0;
            c_x <= 0; c_y <= 0;
            c_dst_line <= 0; c_dst_cur <= 0; c_stride <= 0;
            c_rgb0 <= 0; c_rgb1 <= 0;
            c_clr_rgb <= 0; c_clr_z <= 0;
        end else begin
            mem_en       <= 1'b0;
            mem_we_color <= 1'b0;
            mem_we_z     <= 1'b0;

            case (st)
                ST_IDLE: begin
                    if (copy_start) begin
                        c_to_xfb   <= copy_to_xfb;
                        c_clear    <= copy_clear;
                        c_src_x    <= copy_src_x;
                        c_src_y    <= copy_src_y;
                        c_w        <= (copy_w == 10'd0) ? 10'd640 : copy_w;
                        c_h        <= (copy_h == 10'd0) ? 10'd480 : copy_h;
                        c_x        <= 10'd0;
                        c_y        <= 10'd0;
                        c_dst_line <= copy_dst_addr;
                        c_dst_cur  <= copy_dst_addr;
                        c_stride   <= (copy_stride == 16'd0) ? 16'd1280 : copy_stride;
                        c_clr_rgb  <= {clear_r, clear_g, clear_b};
                        c_clr_z    <= clear_z;
                        if (copy_to_xfb)
                            st <= ST_COPY_RD0;
                        else if (copy_clear)
                            st <= ST_CLEAR_ONLY;
                    end else if (tri_valid) begin
                        vx0 <= tri_in.x0; vy0 <= tri_in.y0; vz0 <= tri_in.z0;
                        vr0 <= tri_in.r0; vg0 <= tri_in.g0; vb0 <= tri_in.b0;
                        vx1 <= tri_in.x1; vy1 <= tri_in.y1; vz1 <= tri_in.z1;
                        vr1 <= tri_in.r1; vg1 <= tri_in.g1; vb1 <= tri_in.b1;
                        vx2 <= tri_in.x2; vy2 <= tri_in.y2; vz2 <= tri_in.z2;
                        vr2 <= tri_in.r2; vg2 <= tri_in.g2; vb2 <= tri_in.b2;
                        st  <= ST_TRI_SETUP;
                    end
                end

                // -------------------------------------------------------------
                // TRIANGLE SETUP & BOUNDING BOX
                // -------------------------------------------------------------
                ST_TRI_SETUP: begin
                    a2_calc = ($signed(vx1) - $signed(vx0)) * ($signed(vy2) - $signed(vy0))
                            - ($signed(vy1) - $signed(vy0)) * ($signed(vx2) - $signed(vx0));

                    // Compute clamped bounding box
                    bx_min = (vx0 < vx1) ? ((vx0 < vx2) ? vx0 : vx2) : ((vx1 < vx2) ? vx1 : vx2);
                    bx_max = (vx0 > vx1) ? ((vx0 > vx2) ? vx0 : vx2) : ((vx1 > vx2) ? vx1 : vx2);
                    by_min = (vy0 < vy1) ? ((vy0 < vy2) ? vy0 : vy2) : ((vy1 < vy2) ? vy1 : vy2);
                    by_max = (vy0 > vy1) ? ((vy0 > vy2) ? vy0 : vy2) : ((vy1 > vy2) ? vy1 : vy2);

                    sc_x1_c = (bp_scissor_x1 >= 10'd640) ? 10'd639 : bp_scissor_x1;
                    sc_y1_c = (bp_scissor_y1 >= 10'd528) ? 10'd527 : bp_scissor_y1;

                    if (bx_min < $signed({6'd0, bp_scissor_x0})) bx_min = $signed({6'd0, bp_scissor_x0});
                    if (by_min < $signed({6'd0, bp_scissor_y0})) by_min = $signed({6'd0, bp_scissor_y0});
                    if (bx_max > $signed({6'd0, sc_x1_c}))       bx_max = $signed({6'd0, sc_x1_c});
                    if (by_max > $signed({6'd0, sc_y1_c}))       by_max = $signed({6'd0, sc_y1_c});

                    if (a2_calc == 32'sd0 || bp_cull_mode == 2'd3 ||
                        (bp_cull_mode == 2'd1 && a2_calc > 0) ||
                        (bp_cull_mode == 2'd2 && a2_calc < 0) ||
                        bx_min > bx_max || by_min > by_max) begin
                        st <= ST_IDLE;
                    end else begin
                        min_x <= bx_min[9:0];
                        max_x <= bx_max[9:0];
                        min_y <= by_min[9:0];
                        max_y <= by_max[9:0];
                        px    <= bx_min[9:0];
                        py    <= by_min[9:0];

                        if (a2_calc < 32'sd0) begin
                            // Swap v1 <-> v2 so winding area is positive
                            vx1 <= vx2; vy1 <= vy2; vz1 <= vz2;
                            vr1 <= vr2; vg1 <= vg2; vb1 <= vb2;
                            vx2 <= vx1; vy2 <= vy1; vz2 <= vz1;
                            vr2 <= vr1; vg2 <= vg1; vb2 <= vb1;
                            area2   <= -a2_calc;
                            div_den <= -a2_calc;
                        end else begin
                            area2   <= a2_calc;
                            div_den <= a2_calc;
                        end

                        // Start 32-cycle reciprocal: (2^30) / area2
                        div_num <= 32'h4000_0000;
                        div_rem <= 32'd0;
                        div_q   <= 32'd0;
                        div_cnt <= 6'd32;
                        st      <= ST_TRI_DIV;
                    end
                end

                ST_TRI_DIV: begin
                    if (div_cnt > 6'd0) begin
                        div_sub = {div_rem, div_num[31]} - {1'b0, div_den};
                        if (!div_sub[32]) begin
                            div_rem <= div_sub[31:0];
                            div_q   <= {div_q[30:0], 1'b1};
                        end else begin
                            div_rem <= {div_rem[30:0], div_num[31]};
                            div_q   <= {div_q[30:0], 1'b0};
                        end
                        div_num <= {div_num[30:0], 1'b0};
                        div_cnt <= div_cnt - 6'd1;
                    end else begin
                        inv_area <= div_q;
                        // Initial edge values at (min_x, min_y)
                        e0_row <= ($signed(vx2) - $signed(vx1)) * ($signed({6'd0, min_y}) - $signed(vy1))
                                - ($signed(vy2) - $signed(vy1)) * ($signed({6'd0, min_x}) - $signed(vx1));
                        e1_row <= ($signed(vx0) - $signed(vx2)) * ($signed({6'd0, min_y}) - $signed(vy2))
                                - ($signed(vy0) - $signed(vy2)) * ($signed({6'd0, min_x}) - $signed(vx2));
                        e2_row <= ($signed(vx1) - $signed(vx0)) * ($signed({6'd0, min_y}) - $signed(vy0))
                                - ($signed(vy1) - $signed(vy0)) * ($signed({6'd0, min_x}) - $signed(vx0));

                        e0_cur <= ($signed(vx2) - $signed(vx1)) * ($signed({6'd0, min_y}) - $signed(vy1))
                                - ($signed(vy2) - $signed(vy1)) * ($signed({6'd0, min_x}) - $signed(vx1));
                        e1_cur <= ($signed(vx0) - $signed(vx2)) * ($signed({6'd0, min_y}) - $signed(vy2))
                                - ($signed(vy0) - $signed(vy2)) * ($signed({6'd0, min_x}) - $signed(vx2));
                        e2_cur <= ($signed(vx1) - $signed(vx0)) * ($signed({6'd0, min_y}) - $signed(vy0))
                                - ($signed(vy1) - $signed(vy0)) * ($signed({6'd0, min_x}) - $signed(vx0));

                        de0_dx <= $signed(vy1) - $signed(vy2);
                        de1_dx <= $signed(vy2) - $signed(vy0);
                        de2_dx <= $signed(vy0) - $signed(vy1);
                        de0_dy <= $signed(vx2) - $signed(vx1);
                        de1_dy <= $signed(vx0) - $signed(vx2);
                        de2_dy <= $signed(vx1) - $signed(vx0);

                        st <= ST_TRI_STEP;
                    end
                end

                // -------------------------------------------------------------
                // RASTERIZE BOUNDING BOX
                // -------------------------------------------------------------
                ST_TRI_STEP: begin
                    if (e0_cur >= 32'sd0 && e1_cur >= 32'sd0 && e2_cur >= 32'sd0) begin
                        // Inside triangle! Kick off URAM read (for Z-test) AND barycentric multiply in parallel!
                        mem_en       <= 1'b1;
                        mem_we_color <= 1'b0;
                        mem_we_z     <= 1'b0;
                        mem_x        <= px;
                        mem_y        <= py;

                        u0_mul <= {16'd0, e0_cur} * {16'd0, inv_area};
                        u1_mul <= {16'd0, e1_cur} * {16'd0, inv_area};
                        st     <= ST_TRI_INTERP;
                    end else begin
                        // Outside: advance immediately (1 pixel/cycle fast reject!)
                        if (px == max_x) begin
                            if (py == max_y) begin
                                st <= ST_IDLE;
                            end else begin
                                px     <= min_x;
                                py     <= py + 10'd1;
                                e0_row <= e0_row + de0_dy;
                                e1_row <= e1_row + de1_dy;
                                e2_row <= e2_row + de2_dy;
                                e0_cur <= e0_row + de0_dy;
                                e1_cur <= e1_row + de1_dy;
                                e2_cur <= e2_row + de2_dy;
                            end
                        end else begin
                            px     <= px + 10'd1;
                            e0_cur <= e0_cur + de0_dx;
                            e1_cur <= e1_cur + de1_dx;
                            e2_cur <= e2_cur + de2_dx;
                        end
                    end
                end

                ST_TRI_INTERP: begin
                    // Cycle 1 after mem_en: compute Q16 weights
                    u0_q16 <= (u0_mul[30:14] > 17'd65536) ? 17'd65536 : u0_mul[30:14];
                    u1_q16 <= (u1_mul[30:14] > 17'd65536) ? 17'd65536 : u1_mul[30:14];
                    if (u0_mul[30:14] + u1_mul[30:14] >= 17'd65536)
                        u2_q16 <= 17'd0;
                    else
                        u2_q16 <= 17'd65536 - u0_mul[30:14] - u1_mul[30:14];
                    st <= ST_TRI_ZREAD_W1;
                end

                ST_TRI_ZREAD_W1: begin
                    // Cycle 2 after mem_en: URAM rd_z24 is ready on NEXT cycle; interpolate RGB & Z now
                    r_acc = (u0_q16 * vr0) + (u1_q16 * vr1) + (u2_q16 * vr2);
                    g_acc = (u0_q16 * vg0) + (u1_q16 * vg1) + (u2_q16 * vg2);
                    b_acc = (u0_q16 * vb0) + (u1_q16 * vb1) + (u2_q16 * vb2);
                    z_acc = ({24'd0, u0_q16} * {17'd0, vz0})
                          + ({24'd0, u1_q16} * {17'd0, vz1})
                          + ({24'd0, u2_q16} * {17'd0, vz2});
                    pix_rgb_new <= {
                        (r_acc[24:16] > 9'd255) ? 8'd255 : r_acc[23:16],
                        (g_acc[24:16] > 9'd255) ? 8'd255 : g_acc[23:16],
                        (b_acc[24:16] > 9'd255) ? 8'd255 : b_acc[23:16]
                    };
                    pix_z_new <= (z_acc[40]) ? 24'hFF_FFFF : z_acc[39:16];
                    st        <= ST_TRI_ZTEST_WR;
                end

                ST_TRI_ZTEST_WR: begin
                    // rd_z24 is now valid! Evaluate Z-test and write directly to EFB URAM byte lanes!
                    if (!bp_z_enable || z_compare(bp_z_func, pix_z_new, rd_z24)) begin
                        mem_en       <= 1'b1;
                        mem_we_color <= bp_color_update;
                        mem_we_z     <= bp_z_enable && bp_z_update;
                        mem_x        <= px;
                        mem_y        <= py;
                        mem_wcolor   <= pix_rgb_new;
                        mem_wz       <= pix_z_new;
                    end

                    // Advance pixel
                    if (px == max_x) begin
                        if (py == max_y) begin
                            st <= ST_IDLE;
                        end else begin
                            px     <= min_x;
                            py     <= py + 10'd1;
                            e0_row <= e0_row + de0_dy;
                            e1_row <= e1_row + de1_dy;
                            e2_row <= e2_row + de2_dy;
                            e0_cur <= e0_row + de0_dy;
                            e1_cur <= e1_row + de1_dy;
                            e2_cur <= e2_row + de2_dy;
                            st     <= ST_TRI_STEP;
                        end
                    end else begin
                        px     <= px + 10'd1;
                        e0_cur <= e0_cur + de0_dx;
                        e1_cur <= e1_cur + de1_dx;
                        e2_cur <= e2_cur + de2_dx;
                        st     <= ST_TRI_STEP;
                    end
                end

                // -------------------------------------------------------------
                // STANDALONE EFB CLEAR ENGINE (1 pixel/cycle)
                // -------------------------------------------------------------
                ST_CLEAR_ONLY: begin
                    mem_en       <= 1'b1;
                    mem_we_color <= 1'b1;
                    mem_we_z     <= 1'b1;
                    mem_x        <= c_src_x + c_x;
                    mem_y        <= c_src_y + c_y;
                    mem_wcolor   <= c_clr_rgb;
                    mem_wz       <= c_clr_z;

                    if (c_x + 10'd1 >= c_w) begin
                        c_x <= 10'd0;
                        if (c_y + 10'd1 >= c_h) begin
                            st <= ST_IDLE;
                        end else begin
                            c_y <= c_y + 10'd1;
                        end
                    end else begin
                        c_x <= c_x + 10'd1;
                    end
                end

                // -------------------------------------------------------------
                // EFB -> XFB BT.601 RGB888 TO YUY2 (4:2:2) DMA COPY + ATOMIC CLEAR
                // -------------------------------------------------------------
                ST_COPY_RD0: begin
                    // Cycle T: issue URAM read for even pixel (c_x)
                    mem_en       <= 1'b1;
                    mem_we_color <= 1'b0;
                    mem_we_z     <= 1'b0;
                    mem_x        <= c_src_x + c_x;
                    mem_y        <= c_src_y + c_y;
                    st           <= ST_COPY_RD1;
                end

                ST_COPY_RD1: begin
                    // Cycle T+1: even pixel enters URAM; issue read for odd pixel (c_x + 1)
                    mem_en       <= 1'b1;
                    mem_we_color <= 1'b0;
                    mem_we_z     <= 1'b0;
                    mem_x        <= c_src_x + c_x + 10'd1;
                    mem_y        <= c_src_y + c_y;
                    st           <= ST_COPY_W0;
                end

                ST_COPY_W0: begin
                    // Cycle T+2: even pixel moves mem_pipe->rdata, odd pixel enters URAM
                    st <= ST_COPY_CAP0;
                end

                ST_COPY_CAP0: begin
                    // Cycle T+3: even pixel rd_color24 is valid!
                    c_rgb0 <= rd_color24;
                    if (c_clear) begin
                        mem_en       <= 1'b1;
                        mem_we_color <= 1'b1;
                        mem_we_z     <= 1'b1;
                        mem_x        <= c_src_x + c_x;
                        mem_y        <= c_src_y + c_y;
                        mem_wcolor   <= c_clr_rgb;
                        mem_wz       <= c_clr_z;
                    end
                    st <= ST_COPY_CAP1;
                end

                ST_COPY_CAP1: begin
                    // Cycle T+4: odd pixel rd_color24 is valid!
                    c_rgb1 <= rd_color24;
                    if (c_clear) begin
                        mem_en       <= 1'b1;
                        mem_we_color <= 1'b1;
                        mem_we_z     <= 1'b1;
                        mem_x        <= c_src_x + c_x + 10'd1;
                        mem_y        <= c_src_y + c_y;
                        mem_wcolor   <= c_clr_rgb;
                        mem_wz       <= c_clr_z;
                    end
                    st <= ST_COPY_PACK_DMA;
                end

                ST_COPY_PACK_DMA: begin
                    ycc0   = rgb_to_ycbcr(c_rgb0);
                    ycc1   = rgb_to_ycbcr(c_rgb1);
                    cb_sum = {1'b0, ycc0[15:8]} + {1'b0, ycc1[15:8]};
                    cr_sum = {1'b0, ycc0[7:0]}  + {1'b0, ycc1[7:0]};
                    dma_req   <= 1'b1;
                    dma_we    <= 1'b1;
                    dma_addr  <= c_dst_cur;
                    dma_wdata <= {ycc0[23:16], cb_sum[8:1], ycc1[23:16], cr_sum[8:1]}; // {Y0, Cb, Y1, Cr}
                    st        <= ST_COPY_DMA_WAIT;
                end

                ST_COPY_DMA_WAIT: begin
                    if (dma_ready) begin
                        dma_req <= 1'b0;
                        if (c_x + 10'd2 >= c_w) begin
                            c_x <= 10'd0;
                            if (c_y + 10'd1 >= c_h) begin
                                st <= ST_IDLE;
                            end else begin
                                c_y        <= c_y + 10'd1;
                                c_dst_line <= c_dst_line + {9'd0, c_stride};
                                c_dst_cur  <= c_dst_line + {9'd0, c_stride};
                                st         <= ST_COPY_RD0;
                            end
                        end else begin
                            c_x       <= c_x + 10'd2;
                            c_dst_cur <= c_dst_cur + 25'd4;
                            st        <= ST_COPY_RD0;
                        end
                    end
                end

                default: st <= ST_IDLE;
            endcase
        end
    end

endmodule
