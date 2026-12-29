// flipper_gx_xf.sv — 100% PL GameCube Flipper Transform & Lighting Engine (XF)
// Phase 20 / S5 Pipelined Geometry Upgrade:
//   - 4-bank 128-bit/cycle xf_ram (gx_xf_ram4, 4xRAMB18 = 2 RAMB36): fetches any 4 consecutive
//     floats at arbitrary alignment in 1 single cycle (Pos/Tex/PostTex/Normal/Light)!
//   - 4-wide pipelined DSP48E2 FP32 Dot-Product / Vector Engine (4x gx_fp32_mul + 3x gx_fp32_add):
//     1 dot4/cycle throughput (8-cycle latency), 4 muls/2 cyc, 2 adds/3 cyc, reset-free DSP regs!
//   - Fast BRAM LUT + 1-NR DSP48E2 Reciprocal (2048x17, max 2 ULP, 5 cyc) & RSQRT (1024x17, 6 cyc),
//     running concurrently with projection so 1/cw has 0 exposed latency!
//   - Priority-encoded lighting channel loop (ctz8) + CP->XF sideband BP shadow (0xFF3x/FF59/FF8x)
//     for strict ordering with CP's depth-8 Triangle + State-Delta FIFO.
`timescale 1ns / 1ps

// -----------------------------------------------------------------------------
// 4-Bank Synchronous BRAM for XF Matrix / Normal / Light Memory (1024 x 32b = 2 RAMB36)
// Arbitrary-alignment 4-float/cycle read via bank-offset lookahead + 4-way barrel rotate.
// -----------------------------------------------------------------------------
module gx_xf_ram4 (
    input  logic        clk,
    input  logic        we,
    input  logic [9:0]  waddr,
    input  logic [31:0] wdata,
    input  logic [9:0]  raddr,
    output logic [31:0] rdata0,
    output logic [31:0] rdata1,
    output logic [31:0] rdata2,
    output logic [31:0] rdata3
);
    (* ram_style = "block" *) logic [31:0] bank0 [0:255];
    (* ram_style = "block" *) logic [31:0] bank1 [0:255];
    (* ram_style = "block" *) logic [31:0] bank2 [0:255];
    (* ram_style = "block" *) logic [31:0] bank3 [0:255];

    initial begin
        for (int k = 0; k < 256; k = k + 1) begin
            bank0[k] = 32'd0; bank1[k] = 32'd0; bank2[k] = 32'd0; bank3[k] = 32'd0;
        end
        // PosMtx 0 (0, 5, 10) = Identity
        bank0[0]   = 32'h3F80_0000; bank1[1]   = 32'h3F80_0000; bank2[2]   = 32'h3F80_0000;
        // TexMtx 60 (240, 245, 250) = Identity
        bank0[60]  = 32'h3F80_0000; bank1[61]  = 32'h3F80_0000; bank2[62]  = 32'h3F80_0000;
        // NrmMtx 0 (256, 260, 264) = Identity
        bank0[64]  = 32'h3F80_0000; bank0[65]  = 32'h3F80_0000; bank0[66]  = 32'h3F80_0000;
        // PostTexMtx 61 (756, 761, 766) = Identity
        bank0[189] = 32'h3F80_0000; bank1[190] = 32'h3F80_0000; bank2[191] = 32'h3F80_0000;
    end

    wire [7:0] r_row    = raddr[9:2];
    wire [1:0] r_off    = raddr[1:0];
    wire [7:0] r_row_p1 = r_row + 8'd1;

    wire [7:0] ra0 = (r_off > 2'd0) ? r_row_p1 : r_row;
    wire [7:0] ra1 = (r_off > 2'd1) ? r_row_p1 : r_row;
    wire [7:0] ra2 = (r_off > 2'd2) ? r_row_p1 : r_row;
    wire [7:0] ra3 = r_row;

    logic [31:0] q0, q1, q2, q3;
    logic [1:0]  off_d1;

    always_ff @(posedge clk) begin
        if (we) begin
            case (waddr[1:0])
                2'd0: bank0[waddr[9:2]] <= wdata;
                2'd1: bank1[waddr[9:2]] <= wdata;
                2'd2: bank2[waddr[9:2]] <= wdata;
                2'd3: bank3[waddr[9:2]] <= wdata;
            endcase
        end
        q0     <= bank0[ra0];
        q1     <= bank1[ra1];
        q2     <= bank2[ra2];
        q3     <= bank3[ra3];
        off_d1 <= r_off;
    end

    always_comb begin
        case (off_d1)
            2'd0: begin rdata0 = q0; rdata1 = q1; rdata2 = q2; rdata3 = q3; end
            2'd1: begin rdata0 = q1; rdata1 = q2; rdata2 = q3; rdata3 = q0; end
            2'd2: begin rdata0 = q2; rdata1 = q3; rdata2 = q0; rdata3 = q1; end
            2'd3: begin rdata0 = q3; rdata1 = q0; rdata2 = q1; rdata3 = q2; end
        endcase
    end
endmodule

// -----------------------------------------------------------------------------
// 2-Stage Pipelined DSP48E2 IEEE-754 FP32 Multiplier (reset-free DSP datapath!)
// -----------------------------------------------------------------------------
module gx_fp32_mul (
    input  logic        clk,
    input  logic [31:0] a,
    input  logic [31:0] b,
    output logic [31:0] res
);
    logic        s1_sign, s1_zero;
    logic [9:0]  s1_exp; // unsigned 10-bit biased (+256 offset? use two's complement bit[9]=sign)
    (* use_dsp = "yes" *) logic [47:0] s1_prod;

    always_ff @(posedge clk) begin
        // Stage 1: DSP48E2 24x24 unsigned mantissa multiply + exponent sum
        s1_sign <= a[31] ^ b[31];
        s1_zero <= (a[30:23] == 8'd0) || (b[30:23] == 8'd0);
        s1_exp  <= {2'b00, a[30:23]} + {2'b00, b[30:23]} - 10'd127;
        s1_prod <= {1'b1, a[22:0]} * {1'b1, b[22:0]};

        // Stage 2: Normalize & clamp
        if (s1_zero) begin
            res <= {s1_sign, 31'd0};
        end else if (s1_prod[47]) begin
            logic [9:0] ne;
            ne = s1_exp + 10'd1;
            if (ne[9] || ne == 10'd0) res <= {s1_sign, 31'd0};
            else if (ne >= 10'd255)   res <= {s1_sign, 8'hFE, 23'h7FFFFF};
            else                      res <= {s1_sign, ne[7:0], s1_prod[46:24]};
        end else begin
            if (s1_exp[9] || s1_exp == 10'd0) res <= {s1_sign, 31'd0};
            else if (s1_exp >= 10'd255)       res <= {s1_sign, 8'hFE, 23'h7FFFFF};
            else                              res <= {s1_sign, s1_exp[7:0], s1_prod[45:23]};
        end
    end
endmodule

// -----------------------------------------------------------------------------
// 3-Stage Pipelined IEEE-754 FP32 Adder (<= 6 LUT levels/stage for 162 MHz!)
// -----------------------------------------------------------------------------
module gx_fp32_add (
    input  logic        clk,
    input  logic [31:0] a,
    input  logic [31:0] b,
    output logic [31:0] res
);
    // Stage 1 regs
    logic        s1_sign, s1_sub, s1_zero;
    logic [7:0]  s1_exp;
    logic [27:0] s1_ma, s1_mb;
    // Stage 2 regs
    logic        s2_sign;
    logic [9:0]  s2_exp;
    logic [27:0] s2_sum;

    function automatic logic [4:0] clz28_u(input logic [27:0] v);
        logic [4:0] c;
        integer k;
        begin
            c = 5'd28;
            for (k = 0; k < 28; k = k + 1)
                if (v[k]) c = 5'(27 - k);
            clz28_u = c;
        end
    endfunction

    always_ff @(posedge clk) begin
        // Stage 1: Exponent compare & mantissa right-shift alignment
        begin
            logic [7:0]  ea, eb, ediff;
            logic [23:0] ma24, mb24;
            logic        a_lt_b;
            logic [27:0] big_m, sml_m, sml_sh;
            ea     = a[30:23];
            eb     = b[30:23];
            ma24   = (ea == 8'd0) ? 24'd0 : {1'b1, a[22:0]};
            mb24   = (eb == 8'd0) ? 24'd0 : {1'b1, b[22:0]};
            a_lt_b = (ea < eb) || ((ea == eb) && (ma24 < mb24));
            if (a_lt_b) begin
                s1_sign <= b[31];
                s1_exp  <= eb;
                big_m   = {1'b0, mb24, 3'b000};
                sml_m   = {1'b0, ma24, 3'b000};
                ediff   = eb - ea;
            end else begin
                s1_sign <= a[31];
                s1_exp  <= ea;
                big_m   = {1'b0, ma24, 3'b000};
                sml_m   = {1'b0, mb24, 3'b000};
                ediff   = ea - eb;
            end
            sml_sh  = (ediff >= 8'd28) ? 28'd0 : (sml_m >> ediff[4:0]);
            s1_ma   <= big_m;
            s1_mb   <= sml_sh;
            s1_sub  <= a[31] ^ b[31];
            s1_zero <= (ea == 8'd0) && (eb == 8'd0);
        end

        // Stage 2: 28-bit mantissa add/sub
        if (s1_zero) begin
            s2_sum  <= 28'd0;
            s2_sign <= 1'b0;
            s2_exp  <= 10'd0;
        end else if (s1_sub) begin
            s2_sum  <= s1_ma - s1_mb;
            s2_sign <= s1_sign;
            s2_exp  <= {2'b00, s1_exp};
        end else begin
            s2_sum  <= s1_ma + s1_mb;
            s2_sign <= s1_sign;
            s2_exp  <= {2'b00, s1_exp};
        end

        // Stage 3: CLZ + left-shift normalize + pack
        if (s2_sum == 28'd0) begin
            res <= 32'd0;
        end else if (s2_sum[27]) begin
            logic [9:0] ne;
            ne = s2_exp + 10'd1;
            if (ne >= 10'd255) res <= {s2_sign, 8'hFE, 23'h7FFFFF};
            else               res <= {s2_sign, ne[7:0], s2_sum[26:4]};
        end else begin
            logic [4:0]  lz, sh;
            logic [27:0] norm_m;
            logic [9:0]  ne;
            lz     = clz28_u(s2_sum);
            sh     = lz - 5'd1;
            norm_m = s2_sum << sh;
            ne     = s2_exp - {5'd0, sh};
            if (ne[9] || ne == 10'd0) res <= {s2_sign, 31'd0};
            else if (ne >= 10'd255)   res <= {s2_sign, 8'hFE, 23'h7FFFFF};
            else                      res <= {s2_sign, ne[7:0], norm_m[25:3]};
        end
    end
endmodule

// -----------------------------------------------------------------------------
// Fast BRAM LUT + 1-Step Newton-Raphson DSP48E2 FP32 RCP (5 cyc) & RSQRT (6 cyc)
//   RCP:   2048x17 BRAM (1 RAMB36E2) -> max error <= 2 ULP over all 2^23 mantissas!
//   RSQRT: 1024x17 BRAM (1 RAMB18E2) -> ~17.1-bit accuracy (100x better than Quake!)
// -----------------------------------------------------------------------------
module gx_xf_rcp_rsq (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        start,
    input  logic        is_rsq,
    input  logic [31:0] din,
    output logic        done,
    output logic [31:0] res
);
    wire [10:0] rcp_raddr = din[22:12];
    wire [9:0]  rsq_raddr = {~din[23], din[22:14]};
    logic [16:0] rcp_y0_q, rsq_y0_q;

    gx_xf_rcp_rom u_rcp_rom (.clk(clk), .addr(rcp_raddr), .rdata(rcp_y0_q));
    gx_xf_rsq_rom u_rsq_rom (.clk(clk), .addr(rsq_raddr), .rdata(rsq_y0_q));

    typedef enum logic [2:0] {
        R_IDLE,
        R_MUL1,
        R_RSQ_M,
        R_SUB,
        R_MUL2,
        R_PACK
    } rcp_st_t;

    rcp_st_t     rst;
    logic        r_is_rsq, r_sign, r_odd;
    logic [7:0]  r_exp;
    logic [8:0]  r_base_e;
    logic [23:0] r_mant;
    logic [16:0] r_y0;
    logic [23:0] r_t;

    // XF-3: Single shared reset-free DSP48E2 multiply register (24b x 17b -> 41b; saves 2 DSP48E2s!)
    (* use_dsp = "yes" *) logic [40:0] dsp_prod;

    wire [16:0] y0_sel = r_is_rsq ? rsq_y0_q : rcp_y0_q;
    wire [16:0] ysq17  = 17'((dsp_prod[33:0] + 34'h0_0001_0000) >> 17);

    always_ff @(posedge clk) begin
        if (rst == R_MUL1) begin
            if (r_is_rsq) dsp_prod <= {7'd0, y0_sel} * y0_sel;
            else          dsp_prod <= r_mant * y0_sel;
        end else if (rst == R_RSQ_M) begin
            dsp_prod <= r_mant * ysq17;
        end else if (rst == R_MUL2) begin
            dsp_prod <= r_t * r_y0;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst      <= R_IDLE;
            done     <= 1'b0;
            res      <= 32'd0;
            r_is_rsq <= 1'b0; r_sign <= 1'b0; r_odd <= 1'b0;
            r_exp    <= 8'd0; r_base_e <= 9'd0; r_mant <= 24'd0;
            r_y0     <= 17'd0; r_t <= 24'd0;
        end else begin
            done <= 1'b0;
            case (rst)
                R_IDLE: begin
                    if (start) begin
                        logic [7:0] e_in;
                        logic [22:0] m_in;
                        logic       odd_in;
                        logic [9:0] ne_exact;
                        e_in   = din[30:23];
                        m_in   = din[22:0];
                        odd_in = ~e_in[0];
                        r_is_rsq <= is_rsq;
                        r_sign   <= din[31];
                        r_exp    <= e_in;
                        r_odd    <= odd_in;
                        r_base_e <= 9'((10'd381 + {9'd0, odd_in} - {2'b00, e_in}) >> 1);
                        r_mant   <= {1'b1, m_in};
                        if (e_in == 8'd0 || (is_rsq && din[31])) begin
                            res  <= 32'd0;
                            done <= 1'b1;
                        end else if (!is_rsq && (m_in == 23'd0)) begin
                            ne_exact = 10'd254 - {2'b00, e_in};
                            if (ne_exact[9] || ne_exact == 10'd0) res <= {din[31], 31'd0};
                            else if (ne_exact >= 10'd255)         res <= {din[31], 8'hFE, 23'h7FFFFF};
                            else                                  res <= {din[31], ne_exact[7:0], 23'd0};
                            done <= 1'b1;
                        end else if (is_rsq && !odd_in && (m_in == 23'd0)) begin
                            logic [8:0] be;
                            be   = 9'((10'd381 - {2'b00, e_in}) >> 1);
                            res  <= {1'b0, be[7:0], 23'd0};
                            done <= 1'b1;
                        end else begin
                            rst <= R_MUL1;
                        end
                    end
                end

                R_MUL1: begin
                    r_y0 <= y0_sel;
                    rst  <= r_is_rsq ? R_RSQ_M : R_SUB;
                end

                R_RSQ_M: begin
                    rst <= R_SUB;
                end

                R_SUB: begin
                    if (r_is_rsq) begin
                        logic [23:0] p_half;
                        p_half = r_odd ? 24'((dsp_prod + 41'h000_0001_0000) >> 17)
                                       : 24'((dsp_prod + 41'h000_0002_0000) >> 18);
                        r_t <= 24'hC0_0000 - p_half;
                    end else begin
                        logic [23:0] p_q23;
                        p_q23 = 24'((dsp_prod + 41'h000_0001_0000) >> 17);
                        r_t <= 24'h00_0000 - p_q23; // (2^24 - p_q23) mod 2^24 == exact 24-bit unsigned!
                    end
                    rst <= R_MUL2;
                end

                R_MUL2: begin
                    rst <= R_PACK;
                end

                R_PACK: begin
                    logic [9:0]  ne;
                    logic [22:0] nm;
                    if (dsp_prod[40]) begin
                        nm = 23'((dsp_prod + 41'h000_0001_0000) >> 17);
                        ne = r_is_rsq ? {1'b0, r_base_e} : (10'd254 - {2'b00, r_exp});
                    end else begin
                        logic [41:0] y1_r;
                        y1_r = {1'b0, dsp_prod} + 42'h000_0000_8000;
                        if (y1_r[40]) begin
                            nm = 23'd0;
                            ne = r_is_rsq ? {1'b0, r_base_e} : (10'd254 - {2'b00, r_exp});
                        end else begin
                            nm = y1_r[38:16];
                            ne = r_is_rsq ? ({1'b0, r_base_e} - 10'd1) : (10'd253 - {2'b00, r_exp});
                        end
                    end
                    if (ne[9] || ne == 10'd0) res <= {r_is_rsq ? 1'b0 : r_sign, 31'd0};
                    else if (ne >= 10'd255)   res <= {r_is_rsq ? 1'b0 : r_sign, 8'hFE, 23'h7FFFFF};
                    else                      res <= {r_is_rsq ? 1'b0 : r_sign, ne[7:0], nm};
                    done <= 1'b1;
                    rst  <= R_IDLE;
                end

                default: rst <= R_IDLE;
            endcase
        end
    end
endmodule

module flipper_gx_xf
    import gc_types_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,

    // XF Register / Matrix RAM Write Bus (from flipper_gx_cp GXC_LOAD_XF & LOAD_INDX)
    input  logic        xf_we,
    input  logic [15:0] xf_addr,
    input  logic [31:0] xf_wdata,

    // BP Snoop (for SU_SSIZE0..7 / SU_TSIZE0..7 texture coordinate scaling & SCISSOR_OFFSET)
    input  logic        bp_we,
    input  logic [7:0]  bp_reg,
    input  logic [23:0] bp_val,

    // Fallback TexMap 0..7 dimensions (used when SU_SSIZE/TSIZE hasn't been programmed yet)
    input  logic [7:0][10:0] map_width,
    input  logic [7:0][10:0] map_height,

    // Raw Vertex Stream In (from CP Vertex Loader)
    input  logic        vtx_in_valid,
    output logic        vtx_in_ready,
    input  gx_vtx_in_t  vtx_in,

    // Transformed Vertex Out (to CP Primitive Assembler & Near-Plane Clipper)
    output logic        vtx_out_valid,
    input  logic        vtx_out_ready,
    output gx_vtx_out_t vtx_out,

    // 5-Plane Homogeneous Edge Clipping Port (from CP Primitive Assembler; shares FP32 engine!)
    input  logic        clip_req_valid,
    input  logic [2:0]  clip_plane,
    input  gx_vtx_out_t clip_v_in,
    input  gx_vtx_out_t clip_v_out,
    output logic        clip_resp_valid,
    output gx_vtx_out_t clip_v_res,

    output logic        xf_busy,
    output logic        xf_vp_loaded_out,
    output logic [7:0]  dbg_xf_st
);

    // -------------------------------------------------------------------------
    // 4-Bank XF Matrix / Normal / Light BRAM (4 floats/cycle, any alignment!)
    // -------------------------------------------------------------------------
    wire        xf_ram_we    = xf_we && ((xf_addr < 16'h0100) ||
                                         (xf_addr >= 16'h0400 && xf_addr < 16'h0480) ||
                                         (xf_addr >= 16'h0500 && xf_addr < 16'h0600) ||
                                         (xf_addr >= 16'h0600 && xf_addr < 16'h0680));
    wire [9:0]  xf_ram_waddr = (xf_addr < 16'h0100) ? {2'b00, xf_addr[7:0]} :
                               (xf_addr < 16'h0500) ? {3'b010, xf_addr[6:0]} :
                               (xf_addr < 16'h0600) ? {2'b10, xf_addr[7:0]} :
                                                       {3'b011, xf_addr[6:0]};
    logic [9:0]  xf_ram_raddr;
    logic [31:0] xf_q0, xf_q1, xf_q2, xf_q3;

    gx_xf_ram4 u_xf_ram (
        .clk    (clk),
        .we     (xf_ram_we),
        .waddr  (xf_ram_waddr),
        .wdata  (xf_wdata),
        .raddr  (xf_ram_raddr),
        .rdata0 (xf_q0),
        .rdata1 (xf_q1),
        .rdata2 (xf_q2),
        .rdata3 (xf_q3)
    );

    // -------------------------------------------------------------------------
    // XF Architectural Registers + Frontend Sideband BP Mirrors
    // -------------------------------------------------------------------------
    logic [3:0]  xf_num_chans;
    logic [3:0]  xf_num_texgens;
    logic [31:0] xf_amb0, xf_amb1;
    logic [31:0] xf_mat0, xf_mat1;
    logic [31:0] xf_col0_ctrl, xf_col1_ctrl;
    logic [31:0] xf_alp0_ctrl, xf_alp1_ctrl;
    logic [31:0] xf_mtx_idx_a, xf_mtx_idx_b;
    logic [31:0] vp_wd, vp_ht, vp_zrange, vp_xorig, vp_yorig, vp_zfar;
    logic [31:0] proj_p [0:5];
    logic        proj_ortho;
    logic [31:0] xf_texmtx_info  [0:7];
    logic [31:0] xf_postmtx_info [0:7];
    logic        xf_dualtex_en;
    logic        xf_vp_loaded;

    logic [7:0]  su_scale_valid;
    logic [15:0] su_ssize_m1 [0:7];
    logic [15:0] su_tsize_m1 [0:7];
    logic [31:0] neg_sc_off_x, neg_sc_off_y; // XF-1: Precomputed on BP 0x59 / 0xFF59 write!
    logic [7:0]  xf_map_dim_valid;
    logic [10:0] xf_map_w [0:7];
    logic [10:0] xf_map_h [0:7];

    // Forward declarations for shared u16_to_fp32 (2 copies instead of 4!)
    logic [31:0] u2f_out0, u2f_out1;
    wire         sc_wr_xf = xf_we && !xf_ram_we && (xf_addr == 16'hFF59);
    wire         sc_wr_bp = bp_we && (bp_reg == 8'h59);
    wire [9:0]   sc_wr_x  = sc_wr_xf ? xf_wdata[9:0]   : bp_val[9:0];
    wire [9:0]   sc_wr_y  = sc_wr_xf ? xf_wdata[19:10] : bp_val[19:10];

    integer i;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xf_num_chans    <= 4'd1;
            xf_num_texgens  <= 4'd1;
            xf_amb0         <= 32'h0000_00FF;
            xf_amb1         <= 32'h0000_00FF;
            xf_mat0         <= 32'hFFFF_FFFF;
            xf_mat1         <= 32'hFFFF_FFFF;
            xf_col0_ctrl    <= 32'h0000_0001;
            xf_col1_ctrl    <= 32'h0000_0001;
            xf_alp0_ctrl    <= 32'h0000_0001;
            xf_alp1_ctrl    <= 32'h0000_0001;
            xf_mtx_idx_a    <= 32'h3CF3_CF00;
            xf_mtx_idx_b    <= 32'h00F3_CF3C;
            vp_wd           <= 32'h43A0_0000;
            vp_ht           <= 32'hC370_0000;
            vp_zrange       <= 32'h4B7F_FFFF;
            vp_xorig        <= 32'h4425_8000;
            vp_yorig        <= 32'h4411_8000;
            vp_zfar         <= 32'h4B7F_FFFF;
            for (i = 0; i < 6; i = i + 1) proj_p[i] <= 32'd0;
            proj_p[0]       <= 32'h3F80_0000;
            proj_p[2]       <= 32'h3F80_0000;
            proj_p[4]       <= 32'h3F80_0000;
            proj_ortho      <= 1'b1;
            xf_dualtex_en   <= 1'b0;
            for (i = 0; i < 8; i = i + 1) begin
                xf_texmtx_info[i]  <= {21'd0, 4'(5 + i), 7'd0};
                xf_postmtx_info[i] <= 32'd61;
                su_ssize_m1[i]     <= 16'd63;
                su_tsize_m1[i]     <= 16'd63;
                xf_map_w[i]        <= 11'd64;
                xf_map_h[i]        <= 11'd64;
            end
            su_scale_valid   <= 8'd0;
            xf_map_dim_valid <= 8'd0;
            neg_sc_off_x     <= 32'hC3AB_0000; // -342.0f (default bp_sc_off = 171 * 2)
            neg_sc_off_y     <= 32'hC3AB_0000;
            xf_vp_loaded     <= 1'b0;
        end else begin
            if (xf_we && !xf_ram_we) begin
                if (xf_addr[15:4] == 12'hFF3) begin
                    // CP->XF frontend sideband for BP 0x30..0x3F (SU_SSIZE/TSIZE)
                    if (xf_addr[0] == 1'b0)
                        su_ssize_m1[xf_addr[3:1]] <= xf_wdata[15:0];
                    else
                        su_tsize_m1[xf_addr[3:1]] <= xf_wdata[15:0];
                    su_scale_valid[xf_addr[3:1]] <= 1'b1;
                end else if (xf_addr == 16'hFF59) begin
                    // CP->XF frontend sideband for BP 0x59 (SCISSOR_OFFSET, precomputed FP32!)
                    neg_sc_off_x <= (xf_wdata[9:0]   == 10'd0) ? 32'd0 : {1'b1, u2f_out0[30:0]};
                    neg_sc_off_y <= (xf_wdata[19:10] == 10'd0) ? 32'd0 : {1'b1, u2f_out1[30:0]};
                end else if (xf_addr[15:3] == 13'h1FF0) begin
                    // CP->XF frontend sideband for BP 0x88..0x8B / 0xA8..0xAB (TexMap dims fallback)
                    xf_map_w[xf_addr[2:0]]        <= {1'b0, xf_wdata[9:0]}   + 11'd1;
                    xf_map_h[xf_addr[2:0]]        <= {1'b0, xf_wdata[19:10]} + 11'd1;
                    xf_map_dim_valid[xf_addr[2:0]] <= 1'b1;
                end else begin
                    case (xf_addr)
                        16'h1009: xf_num_chans    <= xf_wdata[3:0];
                        16'h100A: xf_amb0         <= xf_wdata;
                        16'h100B: xf_amb1         <= xf_wdata;
                        16'h100C: xf_mat0         <= xf_wdata;
                        16'h100D: xf_mat1         <= xf_wdata;
                        16'h100E: xf_col0_ctrl    <= xf_wdata;
                        16'h100F: xf_col1_ctrl    <= xf_wdata;
                        16'h1010: xf_alp0_ctrl    <= xf_wdata;
                        16'h1011: xf_alp1_ctrl    <= xf_wdata;
                        16'h1012: xf_dualtex_en   <= xf_wdata[0];
                        16'h1018: xf_mtx_idx_a    <= xf_wdata;
                        16'h1019: xf_mtx_idx_b    <= xf_wdata;
                        16'h101A: begin vp_wd     <= xf_wdata; xf_vp_loaded <= 1'b1; end
                        16'h101B: begin vp_ht     <= xf_wdata; xf_vp_loaded <= 1'b1; end
                        16'h101C: begin vp_zrange <= xf_wdata; xf_vp_loaded <= 1'b1; end
                        16'h101D: begin vp_xorig  <= xf_wdata; xf_vp_loaded <= 1'b1; end
                        16'h101E: begin vp_yorig  <= xf_wdata; xf_vp_loaded <= 1'b1; end
                        16'h101F: begin vp_zfar   <= xf_wdata; xf_vp_loaded <= 1'b1; end
                        16'h1020: begin proj_p[0] <= xf_wdata; xf_vp_loaded <= 1'b1; end
                        16'h1021: begin proj_p[1] <= xf_wdata; xf_vp_loaded <= 1'b1; end
                        16'h1022: begin proj_p[2] <= xf_wdata; xf_vp_loaded <= 1'b1; end
                        16'h1023: begin proj_p[3] <= xf_wdata; xf_vp_loaded <= 1'b1; end
                        16'h1024: begin proj_p[4] <= xf_wdata; xf_vp_loaded <= 1'b1; end
                        16'h1025: begin proj_p[5] <= xf_wdata; xf_vp_loaded <= 1'b1; end
                        16'h1026: begin proj_ortho <= xf_wdata[0]; xf_vp_loaded <= 1'b1; end
                        16'h103F: xf_num_texgens  <= xf_wdata[3:0];
                        16'h1040, 16'h1041, 16'h1042, 16'h1043,
                        16'h1044, 16'h1045, 16'h1046, 16'h1047:
                            xf_texmtx_info[xf_addr[2:0]] <= xf_wdata;
                        16'h1050, 16'h1051, 16'h1052, 16'h1053,
                        16'h1054, 16'h1055, 16'h1056, 16'h1057:
                            xf_postmtx_info[xf_addr[2:0]] <= xf_wdata;
                        default: ;
                    endcase
                end
            end

            // Direct BP snoop retained for standalone unit testbenches (CP routes 0x30..3F/0x59 via 0xFFxx)
            if (bp_we && bp_reg >= 8'h30 && bp_reg <= 8'h3F) begin
                if (bp_reg[0] == 1'b0)
                    su_ssize_m1[bp_reg[3:1]] <= bp_val[15:0];
                else
                    su_tsize_m1[bp_reg[3:1]] <= bp_val[15:0];
                su_scale_valid[bp_reg[3:1]] <= 1'b1;
            end else if (bp_we && bp_reg == 8'h59) begin
                neg_sc_off_x <= (bp_val[9:0]   == 10'd0) ? 32'd0 : {1'b1, u2f_out0[30:0]};
                neg_sc_off_y <= (bp_val[19:10] == 10'd0) ? 32'd0 : {1'b1, u2f_out1[30:0]};
            end
        end
    end

    // -------------------------------------------------------------------------
    // Unified 4-Wide Pipelined DSP48E2 FP32 Dot / Vector Engine
    //   OP_DOT4: 4x MUL (2 cyc) -> 2x ADD (3 cyc) -> 1x ADD (3 cyc) = 8 cyc lat, 1/cyc throughput
    //   OP_MUL4: 4x MUL (2 cyc) -> mul4_done + m_res[0..3]
    //   OP_ADD2: 2x ADD (3 cyc) -> add2_done + a01_res, a23_res
    // -------------------------------------------------------------------------
    typedef enum logic [4:0] {
        PT_NONE   = 5'd0,
        PT_VX     = 5'd1,
        PT_VY     = 5'd2,
        PT_VZ     = 5'd3,
        PT_CX     = 5'd4,
        PT_CY     = 5'd5,
        PT_CZ     = 5'd6,
        PT_SX     = 5'd7,
        PT_SY     = 5'd8,
        PT_SZ     = 5'd9,
        PT_TU     = 5'd10,
        PT_TV     = 5'd11,
        PT_TQ     = 5'd12,
        PT_ENX    = 5'd13,
        PT_ENY    = 5'd14,
        PT_ENZ    = 5'd15,
        PT_DIST2  = 5'd16,
        PT_ADEN   = 5'd17,
        PT_LDOT   = 5'd18,
        PT_LSUB0  = 5'd19,
        PT_LSUB1  = 5'd20,
        PT_CDIFF0 = 5'd21,
        PT_CDIFF1 = 5'd22,
        PT_CADD0  = 5'd23,
        PT_CADD1  = 5'd24
    } pipe_tag_t;

    logic        v_mul_en, v_mul_to_dot;
    pipe_tag_t   v_mul_tag;
    logic [31:0] v_ma0, v_ma1, v_ma2, v_ma3;
    logic [31:0] v_mb0, v_mb1, v_mb2, v_mb3;

    logic        v_add_en;
    pipe_tag_t   v_add_tag;
    logic [31:0] v_aa0, v_ab0, v_aa1, v_ab1;

    logic [31:0] m_res0, m_res1, m_res2, m_res3;
    gx_fp32_mul u_mul0 (.clk(clk), .a(v_ma0), .b(v_mb0), .res(m_res0));
    gx_fp32_mul u_mul1 (.clk(clk), .a(v_ma1), .b(v_mb1), .res(m_res1));
    gx_fp32_mul u_mul2 (.clk(clk), .a(v_ma2), .b(v_mb2), .res(m_res2));
    gx_fp32_mul u_mul3 (.clk(clk), .a(v_ma3), .b(v_mb3), .res(m_res3));

    logic        m_v0, m_v1, m_dot0, m_dot1;
    pipe_tag_t   m_tag0, m_tag1;
    wire         mul4_done = m_v1 && !m_dot1;
    wire         dot_to_a0 = m_v1 &&  m_dot1;

    wire [31:0]  add01_a_in = v_add_en ? v_aa0 : m_res0;
    wire [31:0]  add01_b_in = v_add_en ? v_ab0 : m_res1;
    wire [31:0]  add23_a_in = v_add_en ? v_aa1 : m_res2;
    wire [31:0]  add23_b_in = v_add_en ? v_ab1 : m_res3;

    logic [31:0] a01_res, a23_res;
    gx_fp32_add u_add01 (.clk(clk), .a(add01_a_in), .b(add01_b_in), .res(a01_res));
    gx_fp32_add u_add23 (.clk(clk), .a(add23_a_in), .b(add23_b_in), .res(a23_res));

    logic        a_v0, a_v1, a_v2, a_dot0, a_dot1, a_dot2;
    pipe_tag_t   a_tag0, a_tag1, a_tag2;
    wire         add2_done = a_v2 && !a_dot2;
    wire         dot_to_b0 = a_v2 &&  a_dot2;

    logic [31:0] dot_res;
    gx_fp32_add u_add_fin (.clk(clk), .a(a01_res), .b(a23_res), .res(dot_res));

    logic        b_v0, b_v1, b_v2;
    pipe_tag_t   b_tag0, b_tag1, b_tag2;
    wire         dot_done = b_v2;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m_v0 <= 1'b0; m_v1 <= 1'b0; m_dot0 <= 1'b0; m_dot1 <= 1'b0;
            m_tag0 <= PT_NONE; m_tag1 <= PT_NONE;
            a_v0 <= 1'b0; a_v1 <= 1'b0; a_v2 <= 1'b0;
            a_dot0 <= 1'b0; a_dot1 <= 1'b0; a_dot2 <= 1'b0;
            a_tag0 <= PT_NONE; a_tag1 <= PT_NONE; a_tag2 <= PT_NONE;
            b_v0 <= 1'b0; b_v1 <= 1'b0; b_v2 <= 1'b0;
            b_tag0 <= PT_NONE; b_tag1 <= PT_NONE; b_tag2 <= PT_NONE;
        end else begin
            m_v0   <= v_mul_en;
            m_dot0 <= v_mul_to_dot;
            m_tag0 <= v_mul_tag;
            m_v1   <= m_v0;
            m_dot1 <= m_dot0;
            m_tag1 <= m_tag0;

            a_v0   <= v_add_en || dot_to_a0;
            a_dot0 <= v_add_en ? 1'b0 : dot_to_a0;
            a_tag0 <= v_add_en ? v_add_tag : m_tag1;
            a_v1   <= a_v0;
            a_dot1 <= a_dot0;
            a_tag1 <= a_tag0;
            a_v2   <= a_v1;
            a_dot2 <= a_dot1;
            a_tag2 <= a_tag1;

            b_v0   <= dot_to_b0;
            b_tag0 <= a_tag2;
            b_v1   <= b_v0;
            b_tag1 <= b_tag0;
            b_v2   <= b_v1;
            b_tag2 <= b_tag1;
        end
    end

    // Dedicated Fast RCP / RSQRT Unit (runs concurrently with dot4 pipeline!)
    logic        rcp_start, rcp_is_rsq, rcp_done;
    logic [31:0] rcp_in, rcp_res;

    gx_xf_rcp_rsq u_rcp_rsq (
        .clk    (clk),
        .rst_n  (rst_n),
        .start  (rcp_start),
        .is_rsq (rcp_is_rsq),
        .din    (rcp_in),
        .done   (rcp_done),
        .res    (rcp_res)
    );

    // -------------------------------------------------------------------------
    // Helper Functions (identical to Phase 19 — Vivado 2024.1 safe)
    // -------------------------------------------------------------------------
    function automatic logic [2:0] ctz8(input logic [7:0] m);
        logic [2:0] idx;
        integer k;
        begin
            idx = 3'd0;
            for (k = 7; k >= 0; k = k - 1)
                if (m[k]) idx = k[2:0];
            ctz8 = idx;
        end
    endfunction

    function automatic logic signed [25:0] fp32_to_fixed(input logic [31:0] f, input logic [3:0] frac_bits);
        logic        s;
        logic [7:0]  e;
        logic [23:0] m;
        logic signed [9:0] sh;
        logic [47:0] mag;
        logic signed [25:0] val;
        begin
            s = f[31];
            e = f[30:23];
            m = {1'b1, f[22:0]};
            if (e == 8'd0) begin
                fp32_to_fixed = 26'sd0;
            end else begin
                sh = $signed({2'b00, e}) - 10'sd150 + $signed({6'd0, frac_bits});
                if (sh >= 10'sd24) begin
                    mag = 48'h0000_01FF_FFFF;
                end else if (sh >= 10'sd0) begin
                    mag = ({24'd0, m} << sh[4:0]);
                end else if (sh > -10'sd24) begin
                    mag = ({24'd0, m} >> (-sh));
                end else begin
                    mag = 48'd0;
                end
                if (mag > 48'h0000_01FF_FFFF) mag = 48'h0000_01FF_FFFF;
                val = $signed({1'b0, mag[24:0]});
                fp32_to_fixed = s ? -val : val;
            end
        end
    endfunction

    // Exact 4-level Q8 [0..256] clamp converter (bit-exact with fp32_to_fixed(f, 8) clamped to [0..256])
    function automatic logic [8:0] fp32_to_q8_clamp(input logic [31:0] f);
        logic [2:0] rsh;
        logic [7:0] sh;
        begin
            rsh = 3'(8'd126 - f[30:23]);
            sh  = {1'b1, f[22:16]} >> rsh;
            if (f[31] || (f[30:23] < 8'd119))
                fp32_to_q8_clamp = 9'd0;
            else if (f[30:23] >= 8'd127)
                fp32_to_q8_clamp = 9'd256;
            else
                fp32_to_q8_clamp = {1'b0, sh};
        end
    endfunction

    function automatic logic [31:0] u16_to_fp32(input logic [15:0] u);
        logic [3:0] msb;
        logic [23:0] shifted;
        integer b;
        begin
            if (u == 16'd0) begin
                u16_to_fp32 = 32'd0;
            end else begin
                msb = 4'd0;
                for (b = 0; b < 16; b = b + 1)
                    if (u[b]) msb = b[3:0];
                shifted = ({8'd0, u} << (5'd23 - {1'b0, msb}));
                u16_to_fp32 = {1'b0, 8'd127 + {4'd0, msb}, shifted[22:0]};
            end
        end
    endfunction

    function automatic logic [7:0] lerp8_finish(input logic [7:0] a, input logic signed [18:0] diff_prod);
        logic signed [18:0] p;
        begin
            p = $signed({3'b000, a, 8'h80}) + diff_prod;
            lerp8_finish = p[15:8];
        end
    endfunction

    function automatic logic signed [23:0] lerps24_finish(input logic signed [23:0] a, input logic signed [34:0] diff_prod);
        logic signed [34:0] p;
        begin
            p = $signed({{3{a[23]}}, a, 8'h80}) + diff_prod;
            lerps24_finish = p[31:8];
        end
    endfunction

    function automatic logic [31:0] fp32_mul4(input logic [31:0] a);
        if (a[30:23] == 8'd0)
            fp32_mul4 = 32'd0;
        else if (a[30:23] >= 8'd253)
            fp32_mul4 = {a[31], 8'hFE, 23'h7FFFFF};
        else
            fp32_mul4 = {a[31], a[30:23] + 8'd2, a[22:0]};
    endfunction

    // -------------------------------------------------------------------------
    // Pipelined Transform, Lighting, Multi-TexGen & 5-Plane Clipper FSM
    // -------------------------------------------------------------------------
    typedef enum logic [6:0] {
        X_IDLE,
        // ModelView 3x4 (3 consecutive dot4 issues -> ~10 cycles total!)
        X_MV0, X_MV1, X_MV2, X_MV_WAIT,
        // Projection (3 consecutive dot4 issues, overlapped with 1/cw RCP!)
        X_PRJ0, X_PRJ1, X_PRJ2, X_PRJ_WAIT,
        // Perspective NDC + Near-Plane Check
        X_NDC_WAIT,
        // Viewport (3 consecutive dot4 issues -> ~10 cycles total!)
        X_VP0, X_VP1, X_VP2, X_VP_WAIT,
        // Multi-TexGen 0..7
        X_TC_START, X_TC_P_PRE, X_TC_CHK, X_TC_ROW1, X_TC_ROW2, X_TC_WAIT,
        X_TC_DIV_RCP, X_TC_DIV_MUL, X_TC_STORE, X_TC_STORE2,
        // Normal 3x3 (3 consecutive dot4 issues!)
        X_NRM0, X_NRM1, X_NRM2, X_NRM_WAIT,
        // 4-Channel Priority-Encoded Lighting (split X_LGT_F2I -> X_LGT_ACCUM -> X_LGT_ACCUM2 for 135 MHz!)
        X_LGT_CHAN_INIT, X_LGT_NEXT, X_LGT_VEC, X_LGT_COL,
        X_LGT_SUB1, X_LGT_SUB_WAIT, X_LGT_DIST2, X_LGT_DIST2_WAIT,
        X_LGT_RSQ_WAIT, X_LGT_ATT_D, X_LGT_ATT_WAIT,
        X_LGT_DOT_WAIT, X_LGT_DOT_M1, X_LGT_DOT_M2,
        X_LGT_F2I, X_LGT_ACCUM, X_LGT_ACCUM2,
        // Emit & SRTG (shares 2x fp32_to_fixed & 4-lane DSP48E2!)
        X_EMIT, X_EMIT2, X_EMIT3, X_EMIT_SRTG, X_EMIT_SRTG2,
        // 5-Plane Homogeneous Edge Clipping (pipelined lerps24_q8 & shared vout_reg!)
        X_CL_DADB, X_CL_DEN, X_CL_RCP, X_CL_T,
        X_CL_DIFF1, X_CL_DIFF_WAIT, X_CL_MUL_WAIT,
        X_CL_ADD1, X_CL_ADD_WAIT, X_CL_RCP_W, X_CL_NDC_WAIT,
        X_CL_EMIT, X_CL_EMIT2, X_CL_EMIT3, X_CL_EMIT_TC
    } xf_st_t;

    (* MAX_FANOUT = 128 *) xf_st_t xst;
    (* MAX_FANOUT = 32 *)  logic   f2i_is_tc_store_q;
    logic signed [25:0]            tc_f2i_u_q, tc_f2i_v_q;
    gx_vtx_in_t  vin;
    gx_vtx_out_t vout_reg; // XF-4: Shared between vtx_out and clip_v_res (disjoint in time -> saves 665 FFs!)
    logic        vout_valid_reg;

    // 5-plane edge clip working regs
    logic        is_clip_mode;
    logic [2:0]  cl_plane;
    gx_vtx_out_t cl_a, cl_b;
    logic [31:0] cl_da, cl_db, cl_t;
    logic [8:0]  cl_tq8;
    logic [31:0] cl_dx, cl_dy, cl_mz, cl_mw;

    // Vertex working regs
    logic [7:0]  pm_base, tm_base, ptm_base;
    logic [6:0]  nm_base;
    logic [31:0] vx, vy, vz;
    logic [31:0] cx, cy, cz, cw, inv_w;
    logic        inv_w_ready, clip_in_reg;
    logic [31:0] ndc_x, ndc_y, ndc_z;
    logic [31:0] sx_f, sy_f, sz_f;
    logic [31:0] tu_f, tv_f, tq_f;
    logic        tc_proj, tc_dual, tc_in_post;
    logic [2:0]  tc_idx;
    logic [31:0] tc_src_u, tc_src_v, tc_src_z;
    logic [31:0] u_scale_f, v_scale_f;
    logic [31:0] enx, eny, enz;
    logic [31:0] ldx, ldy, ldz, l_col_r, l_dist2, l_rsq_y, l_atten, l_k0, l_k1, l_k2, l_dot_tmp;
    logic        l_is_spec, l_use_atten, l_atten_pending;
    logic [1:0]  l_chan;
    logic [2:0]  l_idx;
    logic [7:0]  l_mask;
    logic [8:0]  dot_clamped_r;
    logic [10:0] lit0_r, lit0_g, lit0_b, lit0_a, lit1_r, lit1_g, lit1_b, lit1_a;
    logic [7:0]  mat0_r, mat0_g, mat0_b, mat0_a;
    logic [7:0]  mat1_r, mat1_g, mat1_b, mat1_a;

    wire [31:0] cur_col_ctrl = (l_chan == 2'd0) ? xf_col0_ctrl :
                               (l_chan == 2'd1) ? xf_col1_ctrl :
                               (l_chan == 2'd2) ? xf_alp0_ctrl : xf_alp1_ctrl;
    wire [3:0]  active_texgens = (xf_num_texgens == 4'd0) ? 4'd1 : (xf_num_texgens > 4'd8 ? 4'd8 : xf_num_texgens);
    wire        any_srtg = (xf_texmtx_info[0][6:4] == 3'd2 || xf_texmtx_info[0][6:4] == 3'd3) ||
                           (xf_texmtx_info[1][6:4] == 3'd2 || xf_texmtx_info[1][6:4] == 3'd3) ||
                           (xf_texmtx_info[2][6:4] == 3'd2 || xf_texmtx_info[2][6:4] == 3'd3) ||
                           (xf_texmtx_info[3][6:4] == 3'd2 || xf_texmtx_info[3][6:4] == 3'd3) ||
                           (xf_texmtx_info[4][6:4] == 3'd2 || xf_texmtx_info[4][6:4] == 3'd3) ||
                           (xf_texmtx_info[5][6:4] == 3'd2 || xf_texmtx_info[5][6:4] == 3'd3) ||
                           (xf_texmtx_info[6][6:4] == 3'd2 || xf_texmtx_info[6][6:4] == 3'd3) ||
                           (xf_texmtx_info[7][6:4] == 3'd2 || xf_texmtx_info[7][6:4] == 3'd3);

    wire [2:0]  next_l_idx = ctz8(l_mask);
    wire [1:0]  tc_bank    = tc_in_post ? 2'b10 : 2'b00;
    wire [7:0]  tc_base    = tc_in_post ? ptm_base : tm_base;

    assign vtx_in_ready     = (xst == X_IDLE) && !vout_valid_reg;
    assign vtx_out_valid    = vout_valid_reg;
    assign vtx_out          = vout_reg;
    assign clip_v_res       = vout_reg;
    assign xf_busy          = (xst != X_IDLE) || vout_valid_reg;
    assign dbg_xf_st        = {1'd0, xst};
    assign xf_vp_loaded_out = xf_vp_loaded;

    // XF-1: Shared 2-Lane u16_to_fp32 (shared across BP 0x59/0xFF59 precompute & X_TC_START)
    wire [15:0] u_sc_i_c = su_scale_valid[tc_idx]   ? (su_ssize_m1[tc_idx] + 16'd1) :
                           xf_map_dim_valid[tc_idx] ? {5'd0, xf_map_w[tc_idx]} :
                                                      {5'd0, map_width[tc_idx]};
    wire [15:0] v_sc_i_c = su_scale_valid[tc_idx]   ? (su_tsize_m1[tc_idx] + 16'd1) :
                           xf_map_dim_valid[tc_idx] ? {5'd0, xf_map_h[tc_idx]} :
                                                      {5'd0, map_height[tc_idx]};
    wire [15:0] u2f_in0  = (sc_wr_xf || sc_wr_bp) ? {5'd0, sc_wr_x, 1'b0} : u_sc_i_c;
    wire [15:0] u2f_in1  = (sc_wr_xf || sc_wr_bp) ? {5'd0, sc_wr_y, 1'b0} : v_sc_i_c;
    assign u2f_out0 = u16_to_fp32(u2f_in0);
    assign u2f_out1 = u16_to_fp32(u2f_in1);

    // XF-1: Shared 2-Lane fp32_to_fixed (collapses 10 copies -> 2 copies!)
    logic [31:0] f2i_in0, f2i_in1;
    logic [3:0]  f2i_frac0, f2i_frac1;
    always_comb begin
        f2i_in0   = sx_f; f2i_frac0 = 4'd0;
        f2i_in1   = f2i_is_tc_store_q ? m_res1 : sy_f;
        f2i_frac1 = f2i_is_tc_store_q ? 4'd4   : 4'd0;
        if (f2i_is_tc_store_q) begin
            f2i_in0   = m_res0;
            f2i_frac0 = 4'd4;
        end else if ((xst == X_EMIT2) || (xst == X_CL_EMIT2)) begin
            f2i_in0   = sz_f;
            f2i_frac0 = 4'd0;
        end else begin
            f2i_in0   = sx_f;
            f2i_frac0 = 4'd0;
        end
    end
    wire signed [25:0] f2i_out0 = fp32_to_fixed(f2i_in0, f2i_frac0);
    wire signed [25:0] f2i_out1 = fp32_to_fixed(f2i_in1, f2i_frac1);

    // XF-2: Shared 4-Lane Reset-Free Pipelined DSP48E2 Unit (32 muls -> 4 DSP48E2s, PREG=1, 0 DPIR-2!)
    // Serves X_LGT_ACCUM, X_EMIT/2, X_EMIT_SRTG, X_CL_EMIT/2/3, and X_CL_EMIT_TC!
    logic signed [24:0] dsp_a0, dsp_a1, dsp_a2, dsp_a3;
    logic signed [17:0] dsp_b0, dsp_b1, dsp_b2, dsp_b3;
    (* use_dsp = "yes" *) logic signed [42:0] dsp_p0, dsp_p1, dsp_p2, dsp_p3;

    always_comb begin
        logic [8:0] fl_r, fl_g, fl_b, fl_a;
        logic [2:0] cl_tc_n;
        logic [7:0] srtg_r, srtg_g;
        fl_r = 9'd0; fl_g = 9'd0; fl_b = 9'd0; fl_a = 9'd0;
        cl_tc_n = 3'd0;
        srtg_r = 8'd0; srtg_g = 8'd0;
        dsp_a0 = 25'sd0; dsp_a1 = 25'sd0; dsp_a2 = 25'sd0; dsp_a3 = 25'sd0;
        dsp_b0 = 18'sd0; dsp_b1 = 18'sd0; dsp_b2 = 18'sd0; dsp_b3 = 18'sd0;
        case (xst)
            X_LGT_ACCUM: begin
                dsp_a0 = $signed({17'd0, l_col_r[31:24]}); dsp_b0 = $signed({9'd0, dot_clamped_r});
                dsp_a1 = $signed({17'd0, l_col_r[23:16]}); dsp_b1 = $signed({9'd0, dot_clamped_r});
                dsp_a2 = $signed({17'd0, l_col_r[15:8]});  dsp_b2 = $signed({9'd0, dot_clamped_r});
                dsp_a3 = $signed({17'd0, l_col_r[7:0]});   dsp_b3 = $signed({9'd0, dot_clamped_r});
            end
            X_EMIT: begin
                fl_r = (lit0_r > 11'd255) ? 9'd256 : ({1'b0, lit0_r[7:0]} + 9'd1);
                fl_g = (lit0_g > 11'd255) ? 9'd256 : ({1'b0, lit0_g[7:0]} + 9'd1);
                fl_b = (lit0_b > 11'd255) ? 9'd256 : ({1'b0, lit0_b[7:0]} + 9'd1);
                fl_a = (lit0_a > 11'd255) ? 9'd256 : ({1'b0, lit0_a[7:0]} + 9'd1);
                dsp_a0 = $signed({17'd0, mat0_r}); dsp_b0 = $signed({9'd0, fl_r});
                dsp_a1 = $signed({17'd0, mat0_g}); dsp_b1 = $signed({9'd0, fl_g});
                dsp_a2 = $signed({17'd0, mat0_b}); dsp_b2 = $signed({9'd0, fl_b});
                dsp_a3 = $signed({17'd0, mat0_a}); dsp_b3 = $signed({9'd0, fl_a});
            end
            X_EMIT2: begin
                fl_r = (lit1_r > 11'd255) ? 9'd256 : ({1'b0, lit1_r[7:0]} + 9'd1);
                fl_g = (lit1_g > 11'd255) ? 9'd256 : ({1'b0, lit1_g[7:0]} + 9'd1);
                fl_b = (lit1_b > 11'd255) ? 9'd256 : ({1'b0, lit1_b[7:0]} + 9'd1);
                fl_a = (lit1_a > 11'd255) ? 9'd256 : ({1'b0, lit1_a[7:0]} + 9'd1);
                dsp_a0 = $signed({17'd0, mat1_r}); dsp_b0 = $signed({9'd0, fl_r});
                dsp_a1 = $signed({17'd0, mat1_g}); dsp_b1 = $signed({9'd0, fl_g});
                dsp_a2 = $signed({17'd0, mat1_b}); dsp_b2 = $signed({9'd0, fl_b});
                dsp_a3 = $signed({17'd0, mat1_a}); dsp_b3 = $signed({9'd0, fl_a});
            end
            X_EMIT_SRTG: begin
                srtg_r = (xf_texmtx_info[tc_idx][6:4] == 3'd2) ? vout_reg.r : vout_reg.r1;
                srtg_g = (xf_texmtx_info[tc_idx][6:4] == 3'd2) ? vout_reg.g : vout_reg.g1;
                dsp_a0 = $signed({17'd0, srtg_r}); dsp_b0 = $signed({2'b00, u_sc_i_c});
                dsp_a1 = $signed({17'd0, srtg_g}); dsp_b1 = $signed({2'b00, v_sc_i_c});
            end
            X_CL_EMIT: begin
                dsp_a0 = $signed({17'd0, cl_b.r}) - $signed({17'd0, cl_a.r}); dsp_b0 = $signed({9'd0, cl_tq8});
                dsp_a1 = $signed({17'd0, cl_b.g}) - $signed({17'd0, cl_a.g}); dsp_b1 = $signed({9'd0, cl_tq8});
                dsp_a2 = $signed({17'd0, cl_b.b}) - $signed({17'd0, cl_a.b}); dsp_b2 = $signed({9'd0, cl_tq8});
                dsp_a3 = $signed({17'd0, cl_b.a}) - $signed({17'd0, cl_a.a}); dsp_b3 = $signed({9'd0, cl_tq8});
            end
            X_CL_EMIT2: begin
                dsp_a0 = $signed({17'd0, cl_b.r1}) - $signed({17'd0, cl_a.r1}); dsp_b0 = $signed({9'd0, cl_tq8});
                dsp_a1 = $signed({17'd0, cl_b.g1}) - $signed({17'd0, cl_a.g1}); dsp_b1 = $signed({9'd0, cl_tq8});
                dsp_a2 = $signed({17'd0, cl_b.b1}) - $signed({17'd0, cl_a.b1}); dsp_b2 = $signed({9'd0, cl_tq8});
                dsp_a3 = $signed({17'd0, cl_b.a1}) - $signed({17'd0, cl_a.a1}); dsp_b3 = $signed({9'd0, cl_tq8});
            end
            X_CL_EMIT3, X_CL_EMIT_TC: begin
                cl_tc_n = (xst == X_CL_EMIT3) ? 3'd0 : (tc_idx + 3'd1);
                dsp_a0 = $signed({cl_b.u[cl_tc_n][23], cl_b.u[cl_tc_n]}) - $signed({cl_a.u[cl_tc_n][23], cl_a.u[cl_tc_n]});
                dsp_a1 = $signed({cl_b.v[cl_tc_n][23], cl_b.v[cl_tc_n]}) - $signed({cl_a.v[cl_tc_n][23], cl_a.v[cl_tc_n]});
                dsp_b0 = $signed({9'd0, cl_tq8});
                dsp_b1 = $signed({9'd0, cl_tq8});
            end
            default: ;
        endcase
    end

    always_ff @(posedge clk) begin
        dsp_p0 <= dsp_a0 * dsp_b0;
        dsp_p1 <= dsp_a1 * dsp_b1;
        dsp_p2 <= dsp_a2 * dsp_b2;
        dsp_p3 <= dsp_a3 * dsp_b3;
    end

    // 4-Bank BRAM Lookahead Address Mux (1 cycle ahead of consumption!)
    always_comb begin
        xf_ram_raddr = 10'd0;
        case (xst)
            X_IDLE:         xf_ram_raddr = {2'b00, vtx_in.pos_mtx, 2'b00};
            X_MV0:          xf_ram_raddr = {2'b00, pm_base + 8'd4};
            X_MV1:          xf_ram_raddr = {2'b00, pm_base + 8'd8};
            X_TC_START:     xf_ram_raddr = {2'b00, vin.tex_mtx[tc_idx], 2'b00};
            X_TC_P_PRE:     xf_ram_raddr = {2'b10, ptm_base};
            X_TC_CHK:       xf_ram_raddr = {tc_bank, tc_base + 8'd4};
            X_TC_ROW1:      xf_ram_raddr = {tc_bank, tc_base + 8'd8};
            X_TC_STORE,
            X_TC_STORE2:    xf_ram_raddr = {3'b010, nm_base};
            X_NRM0:         xf_ram_raddr = {3'b010, nm_base + 7'd3};
            X_NRM1:         xf_ram_raddr = {3'b010, nm_base + 7'd6};
            X_LGT_NEXT:     xf_ram_raddr = (cur_col_ctrl[10:9] == 2'b01) ? {3'b011, next_l_idx, 4'd13}
                                                                         : {3'b011, next_l_idx, 4'd10};
            X_LGT_VEC:      xf_ram_raddr = {3'b011, l_idx, 4'd3};
            X_LGT_SUB_WAIT: xf_ram_raddr = {3'b011, l_idx, 4'd7};
            default:        xf_ram_raddr = 10'd0;
        endcase
    end

    logic [3:0] tc_src_sel;
    integer     k_tc;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xst               <= X_IDLE;
            f2i_is_tc_store_q <= 1'b0;
            tc_f2i_u_q        <= 26'sd0;
            tc_f2i_v_q        <= 26'sd0;
            vout_valid_reg    <= 1'b0;
            vout_reg        <= '0;
            clip_resp_valid <= 1'b0;
            is_clip_mode    <= 1'b0;
            cl_plane        <= 3'd0;
            cl_a <= '0; cl_b <= '0; cl_da <= 32'd0; cl_db <= 32'd0; cl_t <= 32'd0; cl_tq8 <= 9'd0;
            cl_dx <= 32'd0; cl_dy <= 32'd0; cl_mz <= 32'd0; cl_mw <= 32'd0;
            v_mul_en <= 1'b0; v_mul_to_dot <= 1'b0; v_mul_tag <= PT_NONE;
            v_ma0 <= 32'd0; v_ma1 <= 32'd0; v_ma2 <= 32'd0; v_ma3 <= 32'd0;
            v_mb0 <= 32'd0; v_mb1 <= 32'd0; v_mb2 <= 32'd0; v_mb3 <= 32'd0;
            v_add_en <= 1'b0; v_add_tag <= PT_NONE;
            v_aa0 <= 32'd0; v_ab0 <= 32'd0; v_aa1 <= 32'd0; v_ab1 <= 32'd0;
            rcp_start <= 1'b0; rcp_is_rsq <= 1'b0; rcp_in <= 32'd0;
            vin  <= '0;
            pm_base <= 8'd0; tm_base <= 8'd0; ptm_base <= 8'd0; nm_base <= 7'd0;
            vx <= 32'd0; vy <= 32'd0; vz <= 32'd0;
            cx <= 32'd0; cy <= 32'd0; cz <= 32'd0; cw <= 32'h3F80_0000; inv_w <= 32'h3F80_0000;
            inv_w_ready <= 1'b1; clip_in_reg <= 1'b1;
            ndc_x <= 32'd0; ndc_y <= 32'd0; ndc_z <= 32'd0;
            sx_f <= 32'd0; sy_f <= 32'd0; sz_f <= 32'd0;
            tu_f <= 32'd0; tv_f <= 32'd0; tq_f <= 32'h3F80_0000;
            tc_proj <= 1'b0; tc_dual <= 1'b0; tc_in_post <= 1'b0;
            tc_idx <= 3'd0; tc_src_u <= 32'd0; tc_src_v <= 32'd0; tc_src_z <= 32'h3F80_0000;
            u_scale_f <= 32'h4280_0000; v_scale_f <= 32'h4280_0000;
            enx <= 32'd0; eny <= 32'd0; enz <= 32'h3F80_0000;
            ldx <= 32'd0; ldy <= 32'd0; ldz <= 32'd0; l_col_r <= 32'd0;
            l_dist2 <= 32'd0; l_rsq_y <= 32'h3F80_0000; l_atten <= 32'h3F80_0000;
            l_k0 <= 32'h3F80_0000; l_k1 <= 32'd0; l_k2 <= 32'd0; l_dot_tmp <= 32'd0;
            l_is_spec <= 1'b0; l_use_atten <= 1'b0; l_atten_pending <= 1'b0;
            l_chan <= 2'd0; l_idx <= 3'd0; l_mask <= 8'd0; dot_clamped_r <= 9'd0;
            lit0_r <= 11'd255; lit0_g <= 11'd255; lit0_b <= 11'd255; lit0_a <= 11'd255;
            lit1_r <= 11'd255; lit1_g <= 11'd255; lit1_b <= 11'd255; lit1_a <= 11'd255;
            mat0_r <= 8'hFF; mat0_g <= 8'hFF; mat0_b <= 8'hFF; mat0_a <= 8'hFF;
            mat1_r <= 8'hFF; mat1_g <= 8'hFF; mat1_b <= 8'hFF; mat1_a <= 8'hFF;
        end else begin
            v_mul_en        <= 1'b0;
            v_mul_to_dot    <= 1'b0;
            v_add_en        <= 1'b0;
            rcp_start       <= 1'b0;
            clip_resp_valid <= 1'b0;

            if (vout_valid_reg && vtx_out_ready)
                vout_valid_reg <= 1'b0;

            // Global Dot4 Pipeline Result Capture (concurrent with FSM state sequencing!)
            if (dot_done) begin
                case (b_tag2)
                    PT_VX:    vx   <= dot_res;
                    PT_VY:    vy   <= dot_res;
                    PT_VZ:    vz   <= dot_res;
                    PT_CX:    cx   <= dot_res;
                    PT_CY:    cy   <= dot_res;
                    PT_CZ:    cz   <= dot_res;
                    PT_SX:    sx_f <= dot_res;
                    PT_SY:    sy_f <= dot_res;
                    PT_SZ:    sz_f <= dot_res;
                    PT_TU:    tu_f <= dot_res;
                    PT_TV:    tv_f <= dot_res;
                    PT_TQ:    tq_f <= dot_res;
                    PT_ENX:   enx  <= dot_res;
                    PT_ENY:   eny  <= dot_res;
                    PT_ENZ:   enz  <= dot_res;
                    PT_DIST2: l_dist2 <= dot_res;
                    default: ;
                endcase
            end

            // Capture background RCP result when overlapped with Projection or Lighting dot!
            if (rcp_done) begin
                if (xst == X_PRJ0 || xst == X_PRJ1 || xst == X_PRJ2 || xst == X_PRJ_WAIT) begin
                    inv_w       <= rcp_res;
                    inv_w_ready <= 1'b1;
                end else if (xst == X_LGT_DOT_WAIT && l_atten_pending) begin
                    l_atten         <= rcp_res;
                    l_atten_pending <= 1'b0;
                end
            end

            case (xst)
                X_IDLE: begin
                    if (clip_req_valid) begin
                        // Compute BOTH cl_da (lane 0) and cl_db (lane 1) in parallel!
                        is_clip_mode <= 1'b1;
                        cl_plane     <= clip_plane;
                        cl_a         <= clip_v_in;
                        cl_b         <= clip_v_out;
                        v_add_en     <= 1'b1;
                        v_add_tag    <= PT_NONE;
                        case (clip_plane)
                            3'd1: begin
                                v_aa0 <= clip_v_in.cx;             v_ab0 <= fp32_mul4(clip_v_in.cw);
                                v_aa1 <= clip_v_out.cx;            v_ab1 <= fp32_mul4(clip_v_out.cw);
                            end
                            3'd2: begin
                                v_aa0 <= fp32_mul4(clip_v_in.cw);  v_ab0 <= {~clip_v_in.cx[31], clip_v_in.cx[30:0]};
                                v_aa1 <= fp32_mul4(clip_v_out.cw); v_ab1 <= {~clip_v_out.cx[31], clip_v_out.cx[30:0]};
                            end
                            3'd3: begin
                                v_aa0 <= clip_v_in.cy;             v_ab0 <= fp32_mul4(clip_v_in.cw);
                                v_aa1 <= clip_v_out.cy;            v_ab1 <= fp32_mul4(clip_v_out.cw);
                            end
                            3'd4: begin
                                v_aa0 <= fp32_mul4(clip_v_in.cw);  v_ab0 <= {~clip_v_in.cy[31], clip_v_in.cy[30:0]};
                                v_aa1 <= fp32_mul4(clip_v_out.cw); v_ab1 <= {~clip_v_out.cy[31], clip_v_out.cy[30:0]};
                            end
                            default: begin
                                v_aa0 <= clip_v_in.cz;             v_ab0 <= clip_v_in.cw;
                                v_aa1 <= clip_v_out.cz;            v_ab1 <= clip_v_out.cw;
                            end
                        endcase
                        xst <= X_CL_DADB;
                    end else if (vtx_in_valid && !vout_valid_reg) begin
                        is_clip_mode <= 1'b0;
                        vin          <= vtx_in;
                        if (vtx_in.is_raw_screen) begin
                            vout_reg         <= '0;
                            vout_reg.x       <= $signed(vtx_in.pos_x[15:0]);
                            vout_reg.y       <= $signed(vtx_in.pos_y[15:0]);
                            vout_reg.z       <= vtx_in.pos_z[23:0];
                            vout_reg.cw      <= 32'h3F80_0000;
                            vout_reg.inv_w   <= 32'h3F80_0000;
                            vout_reg.clip_in <= 1'b1;
                            vout_reg.r       <= vtx_in.r;  vout_reg.g  <= vtx_in.g;
                            vout_reg.b       <= vtx_in.b;  vout_reg.a  <= vtx_in.a;
                            vout_reg.r1      <= vtx_in.r1; vout_reg.g1 <= vtx_in.g1;
                            vout_reg.b1      <= vtx_in.b1; vout_reg.a1 <= vtx_in.a1;
                            for (k_tc = 0; k_tc < 8; k_tc = k_tc + 1) begin
                                vout_reg.u[k_tc] <= $signed(vtx_in.tex_u[k_tc][23:0]);
                                vout_reg.v[k_tc] <= $signed(vtx_in.tex_v[k_tc][23:0]);
                            end
                            vout_valid_reg <= 1'b1;
                        end else begin
                            pm_base <= {vtx_in.pos_mtx, 2'b00};
                            nm_base <= 7'(vtx_in.pos_mtx * 3);
                            mat0_r  <= xf_col0_ctrl[0] ? vtx_in.r  : xf_mat0[31:24];
                            mat0_g  <= xf_col0_ctrl[0] ? vtx_in.g  : xf_mat0[23:16];
                            mat0_b  <= xf_col0_ctrl[0] ? vtx_in.b  : xf_mat0[15:8];
                            mat0_a  <= xf_alp0_ctrl[0] ? vtx_in.a  : xf_mat0[7:0];
                            mat1_r  <= xf_col1_ctrl[0] ? vtx_in.r1 : xf_mat1[31:24];
                            mat1_g  <= xf_col1_ctrl[0] ? vtx_in.g1 : xf_mat1[23:16];
                            mat1_b  <= xf_col1_ctrl[0] ? vtx_in.b1 : xf_mat1[15:8];
                            mat1_a  <= xf_alp1_ctrl[0] ? vtx_in.a1 : xf_mat1[7:0];
                            vout_reg <= '0;
                            xst      <= X_MV0;
                        end
                    end
                end

                // ---- ModelView 3x4: 3 back-to-back 4-wide dot4 issues! ----
                X_MV0: begin
                    v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_VX;
                    v_ma0 <= xf_q0; v_ma1 <= xf_q1; v_ma2 <= xf_q2; v_ma3 <= xf_q3;
                    v_mb0 <= vin.pos_x; v_mb1 <= vin.pos_y; v_mb2 <= vin.pos_z; v_mb3 <= 32'h3F80_0000;
                    xst <= X_MV1;
                end
                X_MV1: begin
                    v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_VY;
                    v_ma0 <= xf_q0; v_ma1 <= xf_q1; v_ma2 <= xf_q2; v_ma3 <= xf_q3;
                    v_mb0 <= vin.pos_x; v_mb1 <= vin.pos_y; v_mb2 <= vin.pos_z; v_mb3 <= 32'h3F80_0000;
                    xst <= X_MV2;
                end
                X_MV2: begin
                    v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_VZ;
                    v_ma0 <= xf_q0; v_ma1 <= xf_q1; v_ma2 <= xf_q2; v_ma3 <= xf_q3;
                    v_mb0 <= vin.pos_x; v_mb1 <= vin.pos_y; v_mb2 <= vin.pos_z; v_mb3 <= 32'h3F80_0000;
                    xst <= X_MV_WAIT;
                end
                X_MV_WAIT: begin
                    if (dot_done && b_tag2 == PT_VZ) begin
                        if (proj_ortho) begin
                            cw          <= 32'h3F80_0000;
                            inv_w       <= 32'h3F80_0000;
                            inv_w_ready <= 1'b1;
                            clip_in_reg <= 1'b1;
                        end else begin
                            logic [31:0] cw_val;
                            cw_val      = {~dot_res[31], dot_res[30:0]};
                            cw          <= cw_val;
                            inv_w_ready <= 1'b0;
                            // Launch 1/cw RCP in parallel with Projection (0 exposed cycles!)
                            rcp_start   <= 1'b1;
                            rcp_is_rsq  <= 1'b0;
                            rcp_in      <= (cw_val[31] || cw_val[30:23] < 8'd113) ? 32'h3C23_D70A : cw_val;
                        end
                        xst <= X_PRJ0;
                    end
                end

                // ---- Projection: 3 back-to-back dot4 issues (overlapped with 1/cw RCP!) ----
                X_PRJ0: begin
                    v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_CX;
                    v_ma0 <= proj_p[0]; v_ma1 <= proj_p[1]; v_ma2 <= 32'd0; v_ma3 <= 32'd0;
                    v_mb0 <= vx;        v_mb1 <= proj_ortho ? 32'h3F80_0000 : vz; v_mb2 <= 32'd0; v_mb3 <= 32'd0;
                    xst <= X_PRJ1;
                end
                X_PRJ1: begin
                    v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_CY;
                    v_ma0 <= proj_p[2]; v_ma1 <= proj_p[3]; v_ma2 <= 32'd0; v_ma3 <= 32'd0;
                    v_mb0 <= vy;        v_mb1 <= proj_ortho ? 32'h3F80_0000 : vz; v_mb2 <= 32'd0; v_mb3 <= 32'd0;
                    xst <= X_PRJ2;
                end
                X_PRJ2: begin
                    v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_CZ;
                    v_ma0 <= proj_p[4]; v_ma1 <= proj_p[5]; v_ma2 <= 32'd0; v_ma3 <= 32'd0;
                    v_mb0 <= vz;        v_mb1 <= 32'h3F80_0000; v_mb2 <= 32'd0; v_mb3 <= 32'd0;
                    xst <= X_PRJ_WAIT;
                end
                X_PRJ_WAIT: begin
                    if (dot_done && b_tag2 == PT_CZ) begin
                        if (proj_ortho) begin
                            ndc_x <= cx;
                            ndc_y <= cy;
                            ndc_z <= dot_res;
                            xst   <= X_VP0;
                        end else begin
                            // Parallel 3-wide NDC multiply (2 cyc) + near-plane cz+cw check (3 cyc)!
                            v_mul_en <= 1'b1; v_mul_to_dot <= 1'b0; v_mul_tag <= PT_NONE;
                            v_ma0 <= cx;    v_ma1 <= cy;    v_ma2 <= dot_res; v_ma3 <= 32'd0;
                            v_mb0 <= inv_w; v_mb1 <= inv_w; v_mb2 <= inv_w;   v_mb3 <= 32'd0;
                            v_add_en  <= 1'b1; v_add_tag <= PT_NONE;
                            v_aa0 <= dot_res; v_ab0 <= cw;
                            v_aa1 <= 32'd0;   v_ab1 <= 32'd0;
                            xst <= X_NDC_WAIT;
                        end
                    end
                end

                X_NDC_WAIT: begin
                    if (mul4_done) begin
                        ndc_x <= m_res0;
                        ndc_y <= m_res1;
                        ndc_z <= m_res2;
                    end
                    if (add2_done) begin
                        clip_in_reg <= (!a01_res[31] || (a01_res[30:0] == 31'd0)) && (!cw[31]) && (cw[30:23] >= 8'd113);
                        xst <= X_VP0;
                    end
                end

                // ---- Viewport Transform (shared by normal XF & near-plane clipper!) ----
                // Associativity matches Phase 19: (ndc * scale) + (orig - sc_off)
                X_VP0: begin
                    v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_SX;
                    v_ma0 <= ndc_x; v_ma1 <= 32'd0; v_ma2 <= vp_xorig;     v_ma3 <= neg_sc_off_x;
                    v_mb0 <= vp_wd; v_mb1 <= 32'd0; v_mb2 <= 32'h3F80_0000; v_mb3 <= 32'h3F80_0000;
                    xst <= X_VP1;
                end
                X_VP1: begin
                    v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_SY;
                    v_ma0 <= ndc_y; v_ma1 <= 32'd0; v_ma2 <= vp_yorig;     v_ma3 <= neg_sc_off_y;
                    v_mb0 <= vp_ht; v_mb1 <= 32'd0; v_mb2 <= 32'h3F80_0000; v_mb3 <= 32'h3F80_0000;
                    xst <= X_VP2;
                end
                X_VP2: begin
                    v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_SZ;
                    v_ma0 <= ndc_z;     v_ma1 <= 32'd0; v_ma2 <= vp_zfar;      v_ma3 <= 32'd0;
                    v_mb0 <= vp_zrange; v_mb1 <= 32'd0; v_mb2 <= 32'h3F80_0000; v_mb3 <= 32'd0;
                    xst <= X_VP_WAIT;
                end
                X_VP_WAIT: begin
                    if (dot_done && b_tag2 == PT_SZ) begin
                        tc_idx <= 3'd0;
                        xst    <= is_clip_mode ? X_CL_EMIT : X_TC_START;
                    end
                end

                // ---- Multi-TexCoord0..7 Transform + STQ + DualTex + Parallel Scale ----
                X_TC_START: begin
                    tm_base    <= {vin.tex_mtx[tc_idx], 2'b00};
                    ptm_base   <= {xf_postmtx_info[tc_idx][5:0], 2'b00};
                    tc_proj    <= xf_texmtx_info[tc_idx][1];
                    tc_dual    <= xf_dualtex_en && (xf_postmtx_info[tc_idx][5:0] != 6'd61);
                    tc_in_post <= 1'b0;
                    u_scale_f  <= u2f_out0;
                    v_scale_f  <= u2f_out1;
                    tc_src_sel  = xf_texmtx_info[tc_idx][10:7];
                    case (tc_src_sel)
                        4'd0: begin tc_src_u <= vin.pos_x; tc_src_v <= vin.pos_y; tc_src_z <= xf_texmtx_info[tc_idx][2] ? vin.pos_z : 32'h3F80_0000; end
                        4'd1: begin tc_src_u <= vin.nrm_x; tc_src_v <= vin.nrm_y; tc_src_z <= xf_texmtx_info[tc_idx][2] ? vin.nrm_z : 32'h3F80_0000; end
                        default: begin
                            tc_src_u <= vin.tex_u[tc_src_sel >= 4'd5 && tc_src_sel <= 4'd12 ? 3'(tc_src_sel - 4'd5) : tc_idx];
                            tc_src_v <= vin.tex_v[tc_src_sel >= 4'd5 && tc_src_sel <= 4'd12 ? 3'(tc_src_sel - 4'd5) : tc_idx];
                            tc_src_z <= 32'h3F80_0000;
                        end
                    endcase
                    xst <= X_TC_CHK;
                end

                X_TC_P_PRE: begin
                    xst <= X_TC_CHK;
                end

                X_TC_CHK: begin
                    if (!tc_in_post && (vin.tex_mtx[tc_idx] == 6'd60)) begin
                        tu_f <= tc_src_u;
                        tv_f <= tc_src_v;
                        tq_f <= tc_src_z;
                        if (tc_dual) begin
                            tc_in_post <= 1'b1;
                            xst        <= X_TC_P_PRE;
                        end else begin
                            v_mul_en <= 1'b1; v_mul_to_dot <= 1'b0; v_mul_tag <= PT_NONE;
                            v_ma0 <= tc_src_u;  v_ma1 <= tc_src_v;  v_ma2 <= 32'd0; v_ma3 <= 32'd0;
                            v_mb0 <= u_scale_f; v_mb1 <= v_scale_f; v_mb2 <= 32'd0; v_mb3 <= 32'd0;
                            f2i_is_tc_store_q <= 1'b1;
                            xst <= X_TC_STORE;
                        end
                    end else begin
                        v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_TU;
                        v_ma0 <= xf_q0; v_ma1 <= xf_q1; v_ma2 <= xf_q2; v_ma3 <= xf_q3;
                        v_mb0 <= tc_src_u; v_mb1 <= tc_src_v; v_mb2 <= tc_src_z; v_mb3 <= 32'h3F80_0000;
                        xst <= X_TC_ROW1;
                    end
                end

                X_TC_ROW1: begin
                    v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_TV;
                    v_ma0 <= xf_q0; v_ma1 <= xf_q1; v_ma2 <= xf_q2; v_ma3 <= xf_q3;
                    v_mb0 <= tc_src_u; v_mb1 <= tc_src_v; v_mb2 <= tc_src_z; v_mb3 <= 32'h3F80_0000;
                    xst <= (tc_proj || tc_in_post) ? X_TC_ROW2 : X_TC_WAIT;
                end

                X_TC_ROW2: begin
                    v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_TQ;
                    v_ma0 <= xf_q0; v_ma1 <= xf_q1; v_ma2 <= xf_q2; v_ma3 <= xf_q3;
                    v_mb0 <= tc_src_u; v_mb1 <= tc_src_v; v_mb2 <= tc_src_z; v_mb3 <= 32'h3F80_0000;
                    xst <= X_TC_WAIT;
                end

                X_TC_WAIT: begin
                    if (dot_done && ((tc_proj || tc_in_post) ? (b_tag2 == PT_TQ) : (b_tag2 == PT_TV))) begin
                        if (tc_dual && !tc_in_post) begin
                            tc_in_post <= 1'b1;
                            tc_src_u   <= tu_f;
                            tc_src_v   <= tc_proj ? tv_f : dot_res;
                            tc_src_z   <= tc_proj ? dot_res : 32'h3F80_0000;
                            xst        <= X_TC_P_PRE;
                        end else if ((tc_proj || tc_in_post) && (dot_res[30:23] != 8'd0)) begin
                            rcp_start  <= 1'b1;
                            rcp_is_rsq <= 1'b0;
                            rcp_in     <= dot_res;
                            xst        <= X_TC_DIV_RCP;
                        end else begin
                            v_mul_en <= 1'b1; v_mul_to_dot <= 1'b0; v_mul_tag <= PT_NONE;
                            v_ma0 <= tu_f;      v_ma1 <= (tc_proj || tc_in_post) ? tv_f : dot_res;
                            v_ma2 <= 32'd0;     v_ma3 <= 32'd0;
                            v_mb0 <= u_scale_f; v_mb1 <= v_scale_f;
                            v_mb2 <= 32'd0;     v_mb3 <= 32'd0;
                            f2i_is_tc_store_q <= 1'b1;
                            xst <= X_TC_STORE;
                        end
                    end
                end

                X_TC_DIV_RCP: begin
                    if (rcp_done) begin
                        v_mul_en <= 1'b1; v_mul_to_dot <= 1'b0; v_mul_tag <= PT_NONE;
                        v_ma0 <= tu_f;    v_ma1 <= tv_f;    v_ma2 <= 32'd0; v_ma3 <= 32'd0;
                        v_mb0 <= rcp_res; v_mb1 <= rcp_res; v_mb2 <= 32'd0; v_mb3 <= 32'd0;
                        xst <= X_TC_DIV_MUL;
                    end
                end

                X_TC_DIV_MUL: begin
                    if (mul4_done) begin
                        v_mul_en <= 1'b1; v_mul_to_dot <= 1'b0; v_mul_tag <= PT_NONE;
                        v_ma0 <= m_res0;    v_ma1 <= m_res1;    v_ma2 <= 32'd0; v_ma3 <= 32'd0;
                        v_mb0 <= u_scale_f; v_mb1 <= v_scale_f; v_mb2 <= 32'd0; v_mb3 <= 32'd0;
                        f2i_is_tc_store_q <= 1'b1;
                        xst <= X_TC_STORE;
                    end
                end

                X_TC_STORE: begin
                    if (mul4_done) begin
                        tc_f2i_u_q        <= f2i_out0;
                        tc_f2i_v_q        <= f2i_out1;
                        f2i_is_tc_store_q <= 1'b0;
                        xst               <= X_TC_STORE2;
                    end
                end

                X_TC_STORE2: begin
                    if (tc_f2i_u_q < -26'sd8388608)     vout_reg.u[tc_idx] <= 24'h80_0000;
                    else if (tc_f2i_u_q > 26'sd8388607) vout_reg.u[tc_idx] <= 24'h7F_FFFF;
                    else                                vout_reg.u[tc_idx] <= tc_f2i_u_q[23:0];
                    if (tc_f2i_v_q < -26'sd8388608)     vout_reg.v[tc_idx] <= 24'h80_0000;
                    else if (tc_f2i_v_q > 26'sd8388607) vout_reg.v[tc_idx] <= 24'h7F_FFFF;
                    else                                vout_reg.v[tc_idx] <= tc_f2i_v_q[23:0];
                    if ({1'b0, tc_idx} + 4'd1 < active_texgens) begin
                        tc_idx <= tc_idx + 3'd1;
                        xst    <= X_TC_START;
                    end else begin
                        lit0_r <= 11'd255; lit0_g <= 11'd255; lit0_b <= 11'd255; lit0_a <= 11'd255;
                        lit1_r <= 11'd255; lit1_g <= 11'd255; lit1_b <= 11'd255; lit1_a <= 11'd255;
                        if (!xf_col0_ctrl[1] && !xf_col1_ctrl[1] && !xf_alp0_ctrl[1] && !xf_alp1_ctrl[1])
                            xst <= X_EMIT;
                        else
                            xst <= X_NRM0;
                    end
                end

                // ---- Normal Transform 3x3: 3 back-to-back dot4 issues! ----
                X_NRM0: begin
                    v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_ENX;
                    v_ma0 <= xf_q0; v_ma1 <= xf_q1; v_ma2 <= xf_q2; v_ma3 <= 32'd0;
                    v_mb0 <= vin.nrm_x; v_mb1 <= vin.nrm_y; v_mb2 <= vin.nrm_z; v_mb3 <= 32'd0;
                    xst <= X_NRM1;
                end
                X_NRM1: begin
                    v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_ENY;
                    v_ma0 <= xf_q0; v_ma1 <= xf_q1; v_ma2 <= xf_q2; v_ma3 <= 32'd0;
                    v_mb0 <= vin.nrm_x; v_mb1 <= vin.nrm_y; v_mb2 <= vin.nrm_z; v_mb3 <= 32'd0;
                    xst <= X_NRM2;
                end
                X_NRM2: begin
                    v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_ENZ;
                    v_ma0 <= xf_q0; v_ma1 <= xf_q1; v_ma2 <= xf_q2; v_ma3 <= 32'd0;
                    v_mb0 <= vin.nrm_x; v_mb1 <= vin.nrm_y; v_mb2 <= vin.nrm_z; v_mb3 <= 32'd0;
                    xst <= X_NRM_WAIT;
                end
                X_NRM_WAIT: begin
                    if (dot_done && b_tag2 == PT_ENZ) begin
                        if (xf_col0_ctrl[1])      l_chan <= 2'd0;
                        else if (xf_col1_ctrl[1]) l_chan <= 2'd1;
                        else if (xf_alp0_ctrl[1]) l_chan <= 2'd2;
                        else                      l_chan <= 2'd3;
                        xst <= X_LGT_CHAN_INIT;
                    end
                end

                // ---- 4-Channel Priority-Encoded Hardware Lighting ----
                X_LGT_CHAN_INIT: begin
                    case (l_chan)
                        2'd0: begin
                            lit0_r <= xf_col0_ctrl[6] ? {3'd0, vin.r}  : {3'd0, xf_amb0[31:24]};
                            lit0_g <= xf_col0_ctrl[6] ? {3'd0, vin.g}  : {3'd0, xf_amb0[23:16]};
                            lit0_b <= xf_col0_ctrl[6] ? {3'd0, vin.b}  : {3'd0, xf_amb0[15:8]};
                            l_mask <= {xf_col0_ctrl[14:11], xf_col0_ctrl[5:2]};
                        end
                        2'd1: begin
                            lit1_r <= xf_col1_ctrl[6] ? {3'd0, vin.r1} : {3'd0, xf_amb1[31:24]};
                            lit1_g <= xf_col1_ctrl[6] ? {3'd0, vin.g1} : {3'd0, xf_amb1[23:16]};
                            lit1_b <= xf_col1_ctrl[6] ? {3'd0, vin.b1} : {3'd0, xf_amb1[15:8]};
                            l_mask <= {xf_col1_ctrl[14:11], xf_col1_ctrl[5:2]};
                        end
                        2'd2: begin
                            lit0_a <= xf_alp0_ctrl[6] ? {3'd0, vin.a}  : {3'd0, xf_amb0[7:0]};
                            l_mask <= {xf_alp0_ctrl[14:11], xf_alp0_ctrl[5:2]};
                        end
                        default: begin
                            lit1_a <= xf_alp1_ctrl[6] ? {3'd0, vin.a1} : {3'd0, xf_amb1[7:0]};
                            l_mask <= {xf_alp1_ctrl[14:11], xf_alp1_ctrl[5:2]};
                        end
                    endcase
                    xst <= X_LGT_NEXT;
                end

                X_LGT_NEXT: begin
                    if (l_mask == 8'd0) begin
                        if ((l_chan < 2'd1) && xf_col1_ctrl[1])      begin l_chan <= 2'd1; xst <= X_LGT_CHAN_INIT; end
                        else if ((l_chan < 2'd2) && xf_alp0_ctrl[1]) begin l_chan <= 2'd2; xst <= X_LGT_CHAN_INIT; end
                        else if ((l_chan < 2'd3) && xf_alp1_ctrl[1]) begin l_chan <= 2'd3; xst <= X_LGT_CHAN_INIT; end
                        else                                         xst <= X_EMIT;
                    end else begin
                        l_idx           <= next_l_idx;
                        l_mask          <= l_mask & ~(8'd1 << next_l_idx);
                        l_is_spec       <= (cur_col_ctrl[10:9] == 2'b01);
                        l_use_atten     <= (cur_col_ctrl[10:9] == 2'b11);
                        l_atten         <= 32'h3F80_0000;
                        l_atten_pending <= 1'b0;
                        xst             <= X_LGT_VEC;
                    end
                end

                X_LGT_VEC: begin
                    ldx <= l_is_spec ? {~xf_q0[31], xf_q0[30:0]} : xf_q0;
                    ldy <= l_is_spec ? {~xf_q1[31], xf_q1[30:0]} : xf_q1;
                    ldz <= l_is_spec ? {~xf_q2[31], xf_q2[30:0]} : xf_q2;
                    xst <= X_LGT_COL;
                end

                X_LGT_COL: begin
                    l_col_r <= xf_q0;
                    if (l_is_spec) begin
                        l_rsq_y  <= 32'h3F80_0000;
                        v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_LDOT;
                        v_ma0 <= enx; v_ma1 <= eny; v_ma2 <= enz; v_ma3 <= 32'd0;
                        v_mb0 <= ldx; v_mb1 <= ldy; v_mb2 <= ldz; v_mb3 <= 32'd0;
                        xst <= X_LGT_DOT_WAIT;
                    end else begin
                        v_add_en <= 1'b1; v_add_tag <= PT_LSUB0;
                        v_aa0 <= ldx; v_ab0 <= {~vx[31], vx[30:0]};
                        v_aa1 <= ldy; v_ab1 <= {~vy[31], vy[30:0]};
                        xst <= X_LGT_SUB1;
                    end
                end

                X_LGT_SUB1: begin
                    v_add_en <= 1'b1; v_add_tag <= PT_LSUB1;
                    v_aa0 <= ldz; v_ab0 <= {~vz[31], vz[30:0]};
                    v_aa1 <= 32'd0; v_ab1 <= 32'd0;
                    xst <= X_LGT_SUB_WAIT;
                end

                X_LGT_SUB_WAIT: begin
                    if (add2_done && a_tag2 == PT_LSUB0) begin
                        ldx <= a01_res;
                        ldy <= a23_res;
                    end
                    if (add2_done && a_tag2 == PT_LSUB1) begin
                        ldz <= a01_res;
                        xst <= X_LGT_DIST2;
                    end
                end

                X_LGT_DIST2: begin
                    l_k0 <= xf_q0; l_k1 <= xf_q1; l_k2 <= xf_q2;
                    v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_DIST2;
                    v_ma0 <= ldx; v_ma1 <= ldy; v_ma2 <= ldz; v_ma3 <= 32'd0;
                    v_mb0 <= ldx; v_mb1 <= ldy; v_mb2 <= ldz; v_mb3 <= 32'd0;
                    xst <= X_LGT_DIST2_WAIT;
                end

                X_LGT_DIST2_WAIT: begin
                    if (dot_done && b_tag2 == PT_DIST2) begin
                        if (dot_res[30:23] == 8'd0) begin
                            l_rsq_y  <= 32'd0;
                            v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_LDOT;
                            v_ma0 <= enx; v_ma1 <= eny; v_ma2 <= enz; v_ma3 <= 32'd0;
                            v_mb0 <= ldx; v_mb1 <= ldy; v_mb2 <= ldz; v_mb3 <= 32'd0;
                            xst <= X_LGT_DOT_WAIT;
                        end else begin
                            rcp_start  <= 1'b1;
                            rcp_is_rsq <= 1'b1;
                            rcp_in     <= dot_res;
                            xst        <= X_LGT_RSQ_WAIT;
                        end
                    end
                end

                X_LGT_RSQ_WAIT: begin
                    if (rcp_done) begin
                        l_rsq_y <= rcp_res;
                        if (l_use_atten) begin
                            v_mul_en <= 1'b1; v_mul_to_dot <= 1'b0; v_mul_tag <= PT_NONE;
                            v_ma0 <= l_dist2; v_ma1 <= 32'd0; v_ma2 <= 32'd0; v_ma3 <= 32'd0;
                            v_mb0 <= rcp_res; v_mb1 <= 32'd0; v_mb2 <= 32'd0; v_mb3 <= 32'd0;
                            xst <= X_LGT_ATT_D;
                        end else begin
                            v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_LDOT;
                            v_ma0 <= enx; v_ma1 <= eny; v_ma2 <= enz; v_ma3 <= 32'd0;
                            v_mb0 <= ldx; v_mb1 <= ldy; v_mb2 <= ldz; v_mb3 <= 32'd0;
                            xst <= X_LGT_DOT_WAIT;
                        end
                    end
                end

                X_LGT_ATT_D: begin
                    if (mul4_done) begin
                        v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_ADEN;
                        v_ma0 <= l_k0; v_ma1 <= l_k1;   v_ma2 <= l_k2;    v_ma3 <= 32'd0;
                        v_mb0 <= 32'h3F80_0000; v_mb1 <= m_res0; v_mb2 <= l_dist2; v_mb3 <= 32'd0;
                        xst <= X_LGT_ATT_WAIT;
                    end
                end

                X_LGT_ATT_WAIT: begin
                    if (dot_done && b_tag2 == PT_ADEN) begin
                        if (dot_res[31] || dot_res[30:23] < 8'd127) begin
                            l_atten         <= 32'h3F80_0000;
                            l_atten_pending <= 1'b0;
                        end else begin
                            rcp_start       <= 1'b1;
                            rcp_is_rsq      <= 1'b0;
                            rcp_in          <= dot_res;
                            l_atten_pending <= 1'b1;
                        end
                        // Overlap dot(N, L) with attenuation RCP!
                        v_mul_en <= 1'b1; v_mul_to_dot <= 1'b1; v_mul_tag <= PT_LDOT;
                        v_ma0 <= enx; v_ma1 <= eny; v_ma2 <= enz; v_ma3 <= 32'd0;
                        v_mb0 <= ldx; v_mb1 <= ldy; v_mb2 <= ldz; v_mb3 <= 32'd0;
                        xst <= X_LGT_DOT_WAIT;
                    end
                end

                X_LGT_DOT_WAIT: begin
                    if (dot_done && b_tag2 == PT_LDOT) begin
                        v_mul_en <= 1'b1; v_mul_to_dot <= 1'b0; v_mul_tag <= PT_NONE;
                        v_ma0 <= dot_res; v_ma1 <= 32'd0; v_ma2 <= 32'd0; v_ma3 <= 32'd0;
                        v_mb0 <= l_rsq_y; v_mb1 <= 32'd0; v_mb2 <= 32'd0; v_mb3 <= 32'd0;
                        xst <= X_LGT_DOT_M1;
                    end
                end

                X_LGT_DOT_M1: begin
                    if (mul4_done) begin
                        if (l_use_atten) begin
                            v_mul_en <= 1'b1; v_mul_to_dot <= 1'b0; v_mul_tag <= PT_NONE;
                            v_ma0 <= m_res0;  v_ma1 <= 32'd0; v_ma2 <= 32'd0; v_ma3 <= 32'd0;
                            v_mb0 <= l_atten; v_mb1 <= 32'd0; v_mb2 <= 32'd0; v_mb3 <= 32'd0;
                            xst <= X_LGT_DOT_M2;
                        end else begin
                            l_dot_tmp <= m_res0;
                            xst       <= X_LGT_F2I;
                        end
                    end
                end

                X_LGT_DOT_M2: begin
                    if (mul4_done) begin
                        l_dot_tmp <= m_res0;
                        xst       <= X_LGT_F2I;
                    end
                end

                // Split 25-level X_LGT_ACCUM into X_LGT_F2I (4-lvl Q8 clamp) -> X_LGT_ACCUM (DSP PREG) -> X_LGT_ACCUM2!
                X_LGT_F2I: begin
                    dot_clamped_r <= (cur_col_ctrl[8:7] == 2'd0) ? 9'd256 : fp32_to_q8_clamp(l_dot_tmp);
                    xst <= X_LGT_ACCUM;
                end

                X_LGT_ACCUM: begin
                    // Shared 4-lane DSP48E2 multiplies l_col_r[r,g,b,a] * dot_clamped_r on this edge!
                    xst <= X_LGT_ACCUM2;
                end

                X_LGT_ACCUM2: begin
                    case (l_chan)
                        2'd0: begin
                            lit0_r <= lit0_r + {3'd0, dsp_p0[15:8]};
                            lit0_g <= lit0_g + {3'd0, dsp_p1[15:8]};
                            lit0_b <= lit0_b + {3'd0, dsp_p2[15:8]};
                        end
                        2'd1: begin
                            lit1_r <= lit1_r + {3'd0, dsp_p0[15:8]};
                            lit1_g <= lit1_g + {3'd0, dsp_p1[15:8]};
                            lit1_b <= lit1_b + {3'd0, dsp_p2[15:8]};
                        end
                        2'd2: lit0_a <= lit0_a + {3'd0, dsp_p3[15:8]};
                        default: lit1_a <= lit1_a + {3'd0, dsp_p3[15:8]};
                    endcase
                    xst <= X_LGT_NEXT;
                end

                // ---- Emit Transformed Vertex (shares 2x fp32_to_fixed & 4-lane DSP48E2!) ----
                X_EMIT: begin
                    if (f2i_out0 < -26'sd8192)     vout_reg.x <= -16'sd8192;
                    else if (f2i_out0 > 26'sd8191) vout_reg.x <=  16'sd8191;
                    else                           vout_reg.x <= f2i_out0[15:0];

                    if (f2i_out1 < -26'sd8192)     vout_reg.y <= -16'sd8192;
                    else if (f2i_out1 > 26'sd8191) vout_reg.y <=  16'sd8191;
                    else                           vout_reg.y <= f2i_out1[15:0];

                    vout_reg.cx      <= cx;
                    vout_reg.cy      <= cy;
                    vout_reg.cz      <= cz;
                    vout_reg.cw      <= cw;
                    vout_reg.inv_w   <= inv_w;
                    vout_reg.clip_in <= clip_in_reg;
                    // Shared 4-lane DSP48E2 multiplies mat0 * (lit0 + 1) on this edge!
                    xst <= X_EMIT2;
                end

                X_EMIT2: begin
                    if (f2i_out0 < 26'sd0)             vout_reg.z <= 24'h00_0000;
                    else if (f2i_out0 > 26'sd16777215) vout_reg.z <= 24'hFF_FFFF;
                    else                               vout_reg.z <= f2i_out0[23:0];

                    vout_reg.r <= dsp_p0[15:8]; vout_reg.g <= dsp_p1[15:8];
                    vout_reg.b <= dsp_p2[15:8]; vout_reg.a <= dsp_p3[15:8];
                    // Shared 4-lane DSP48E2 multiplies mat1 * (lit1 + 1) on this edge!
                    xst <= X_EMIT3;
                end

                X_EMIT3: begin
                    vout_reg.r1 <= dsp_p0[15:8]; vout_reg.g1 <= dsp_p1[15:8];
                    vout_reg.b1 <= dsp_p2[15:8]; vout_reg.a1 <= dsp_p3[15:8];
                    if (any_srtg) begin
                        tc_idx <= 3'd0;
                        xst    <= X_EMIT_SRTG;
                    end else begin
                        vout_valid_reg <= 1'b1;
                        xst            <= X_IDLE;
                    end
                end

                X_EMIT_SRTG: begin
                    if (xf_texmtx_info[tc_idx][6:4] == 3'd2 || xf_texmtx_info[tc_idx][6:4] == 3'd3) begin
                        // Shared DSP48E2 lanes 0..1 compute srtg_r * u_sc_i_c and srtg_g * v_sc_i_c!
                        xst <= X_EMIT_SRTG2;
                    end else if (tc_idx == 3'd7) begin
                        vout_valid_reg <= 1'b1;
                        xst            <= X_IDLE;
                    end else begin
                        tc_idx <= tc_idx + 3'd1;
                    end
                end

                X_EMIT_SRTG2: begin
                    vout_reg.u[tc_idx] <= dsp_p0[27:4];
                    vout_reg.v[tc_idx] <= dsp_p1[27:4];
                    if (tc_idx == 3'd7) begin
                        vout_valid_reg <= 1'b1;
                        xst            <= X_IDLE;
                    end else begin
                        tc_idx <= tc_idx + 3'd1;
                        xst    <= X_EMIT_SRTG;
                    end
                end

                // ---- Shared Pipelined 5-Plane Homogeneous Edge Clipping ----
                X_CL_DADB: begin
                    if (add2_done) begin
                        cl_da    <= a01_res;
                        cl_db    <= a23_res;
                        v_add_en <= 1'b1; v_add_tag <= PT_NONE;
                        v_aa0 <= a01_res; v_ab0 <= {~a23_res[31], a23_res[30:0]};
                        v_aa1 <= 32'd0;   v_ab1 <= 32'd0;
                        xst <= X_CL_DEN;
                    end
                end

                X_CL_DEN: begin
                    if (add2_done) begin
                        rcp_start  <= 1'b1;
                        rcp_is_rsq <= 1'b0;
                        rcp_in     <= (a01_res[30:23] < 8'd100) ? 32'h3F80_0000 : a01_res;
                        xst        <= X_CL_RCP;
                    end
                end

                X_CL_RCP: begin
                    if (rcp_done) begin
                        v_mul_en <= 1'b1; v_mul_to_dot <= 1'b0; v_mul_tag <= PT_NONE;
                        v_ma0 <= cl_da;   v_ma1 <= 32'd0; v_ma2 <= 32'd0; v_ma3 <= 32'd0;
                        v_mb0 <= rcp_res; v_mb1 <= 32'd0; v_mb2 <= 32'd0; v_mb3 <= 32'd0;
                        xst <= X_CL_T;
                    end
                end

                X_CL_T: begin
                    if (mul4_done) begin
                        if (m_res0[31])                        cl_t <= 32'h0000_0000;
                        else if (m_res0[30:0] > 31'h3F80_0000) cl_t <= 32'h3F80_0000;
                        else                                   cl_t <= m_res0;
                        cl_tq8 <= fp32_to_q8_clamp(m_res0);
                        v_add_en <= 1'b1; v_add_tag <= PT_CDIFF0;
                        v_aa0 <= cl_b.cx; v_ab0 <= {~cl_a.cx[31], cl_a.cx[30:0]};
                        v_aa1 <= cl_b.cy; v_ab1 <= {~cl_a.cy[31], cl_a.cy[30:0]};
                        xst <= X_CL_DIFF1;
                    end
                end

                X_CL_DIFF1: begin
                    v_add_en <= 1'b1; v_add_tag <= PT_CDIFF1;
                    v_aa0 <= cl_b.cz; v_ab0 <= {~cl_a.cz[31], cl_a.cz[30:0]};
                    v_aa1 <= cl_b.cw; v_ab1 <= {~cl_a.cw[31], cl_a.cw[30:0]};
                    xst <= X_CL_DIFF_WAIT;
                end

                X_CL_DIFF_WAIT: begin
                    if (add2_done && a_tag2 == PT_CDIFF0) begin
                        cl_dx <= a01_res;
                        cl_dy <= a23_res;
                    end
                    if (add2_done && a_tag2 == PT_CDIFF1) begin
                        v_mul_en <= 1'b1; v_mul_to_dot <= 1'b0; v_mul_tag <= PT_NONE;
                        v_ma0 <= cl_dx; v_ma1 <= cl_dy; v_ma2 <= a01_res; v_ma3 <= a23_res;
                        v_mb0 <= cl_t;  v_mb1 <= cl_t;  v_mb2 <= cl_t;    v_mb3 <= cl_t;
                        xst <= X_CL_MUL_WAIT;
                    end
                end

                X_CL_MUL_WAIT: begin
                    if (mul4_done) begin
                        cl_mz    <= m_res2;
                        cl_mw    <= m_res3;
                        v_add_en <= 1'b1; v_add_tag <= PT_CADD0;
                        v_aa0 <= cl_a.cx; v_ab0 <= m_res0;
                        v_aa1 <= cl_a.cy; v_ab1 <= m_res1;
                        xst <= X_CL_ADD1;
                    end
                end

                X_CL_ADD1: begin
                    v_add_en <= 1'b1; v_add_tag <= PT_CADD1;
                    v_aa0 <= cl_a.cz; v_ab0 <= cl_mz;
                    v_aa1 <= cl_a.cw; v_ab1 <= cl_mw;
                    xst <= X_CL_ADD_WAIT;
                end

                X_CL_ADD_WAIT: begin
                    if (add2_done && a_tag2 == PT_CADD0) begin
                        cx <= a01_res;
                        cy <= a23_res;
                    end
                    if (add2_done && a_tag2 == PT_CADD1) begin
                        logic [31:0] cw_safe;
                        cz        <= a01_res;
                        cw_safe    = (a23_res[31] || a23_res[30:23] < 8'd113) ? 32'h3C23_D70A : a23_res;
                        cw        <= cw_safe;
                        rcp_start <= 1'b1;
                        rcp_is_rsq <= 1'b0;
                        rcp_in    <= cw_safe;
                        xst       <= X_CL_RCP_W;
                    end
                end

                X_CL_RCP_W: begin
                    if (rcp_done) begin
                        inv_w    <= rcp_res;
                        v_mul_en <= 1'b1; v_mul_to_dot <= 1'b0; v_mul_tag <= PT_NONE;
                        v_ma0 <= cx;      v_ma1 <= cy;      v_ma2 <= cz;      v_ma3 <= 32'd0;
                        v_mb0 <= rcp_res; v_mb1 <= rcp_res; v_mb2 <= rcp_res; v_mb3 <= 32'd0;
                        xst <= X_CL_NDC_WAIT;
                    end
                end

                X_CL_NDC_WAIT: begin
                    if (mul4_done) begin
                        ndc_x <= m_res0;
                        ndc_y <= m_res1;
                        ndc_z <= m_res2;
                        xst   <= X_VP0;
                    end
                end

                X_CL_EMIT: begin
                    if (f2i_out0 < -26'sd8192)     vout_reg.x <= -16'sd8192;
                    else if (f2i_out0 > 26'sd8191) vout_reg.x <=  16'sd8191;
                    else                           vout_reg.x <= f2i_out0[15:0];

                    if (f2i_out1 < -26'sd8192)     vout_reg.y <= -16'sd8192;
                    else if (f2i_out1 > 26'sd8191) vout_reg.y <=  16'sd8191;
                    else                           vout_reg.y <= f2i_out1[15:0];

                    vout_reg.cx      <= cx;
                    vout_reg.cy      <= cy;
                    vout_reg.cz      <= cz;
                    vout_reg.cw      <= cw;
                    vout_reg.inv_w   <= inv_w;
                    vout_reg.clip_in <= 1'b1;
                    // Shared 4-lane DSP48E2 computes COLOR0 lerp products on this edge!
                    xst <= X_CL_EMIT2;
                end

                X_CL_EMIT2: begin
                    if (f2i_out0 < 26'sd0)             vout_reg.z <= 24'h00_0000;
                    else if (f2i_out0 > 26'sd16777215) vout_reg.z <= 24'hFF_FFFF;
                    else                               vout_reg.z <= f2i_out0[23:0];

                    vout_reg.r <= lerp8_finish(cl_a.r, dsp_p0[18:0]);
                    vout_reg.g <= lerp8_finish(cl_a.g, dsp_p1[18:0]);
                    vout_reg.b <= lerp8_finish(cl_a.b, dsp_p2[18:0]);
                    vout_reg.a <= lerp8_finish(cl_a.a, dsp_p3[18:0]);
                    tc_idx     <= 3'd0;
                    // Shared 4-lane DSP48E2 computes COLOR1 lerp products on this edge!
                    xst <= X_CL_EMIT3;
                end

                X_CL_EMIT3: begin
                    vout_reg.r1 <= lerp8_finish(cl_a.r1, dsp_p0[18:0]);
                    vout_reg.g1 <= lerp8_finish(cl_a.g1, dsp_p1[18:0]);
                    vout_reg.b1 <= lerp8_finish(cl_a.b1, dsp_p2[18:0]);
                    vout_reg.a1 <= lerp8_finish(cl_a.a1, dsp_p3[18:0]);
                    // Shared DSP48E2 lanes 0..1 compute TC 0 lerps24 products on this edge!
                    xst <= X_CL_EMIT_TC;
                end

                X_CL_EMIT_TC: begin
                    vout_reg.u[tc_idx] <= lerps24_finish(cl_a.u[tc_idx], dsp_p0[34:0]);
                    vout_reg.v[tc_idx] <= lerps24_finish(cl_a.v[tc_idx], dsp_p1[34:0]);
                    if (tc_idx == 3'd7) begin
                        clip_resp_valid <= 1'b1;
                        is_clip_mode    <= 1'b0;
                        xst             <= X_IDLE;
                    end else begin
                        // Shared DSP48E2 lanes 0..1 pipeline TC (tc_idx + 1) on this edge!
                        tc_idx <= tc_idx + 3'd1;
                    end
                end

                default: xst <= X_IDLE;
            endcase
        end
    end

endmodule
// Auto-generated 2048x17 RCP LUT (1 RAMB36E2) & 1024x17 RSQRT LUT (1 RAMB18E2)
module gx_xf_rcp_rom (
    input  logic        clk,
    input  logic [10:0] addr,
    output logic [16:0] rdata
);
    (* rom_style = "block" *) logic [16:0] rom [0:2047];
    initial begin
        rom[0]=17'h1FFE0; rom[1]=17'h1FFA0; rom[2]=17'h1FF60; rom[3]=17'h1FF20; rom[4]=17'h1FEE1; rom[5]=17'h1FEA1; rom[6]=17'h1FE61; rom[7]=17'h1FE22;
        rom[8]=17'h1FDE2; rom[9]=17'h1FDA3; rom[10]=17'h1FD63; rom[11]=17'h1FD24; rom[12]=17'h1FCE5; rom[13]=17'h1FCA6; rom[14]=17'h1FC67; rom[15]=17'h1FC27;
        rom[16]=17'h1FBE8; rom[17]=17'h1FBA9; rom[18]=17'h1FB6B; rom[19]=17'h1FB2C; rom[20]=17'h1FAED; rom[21]=17'h1FAAE; rom[22]=17'h1FA70; rom[23]=17'h1FA31;
        rom[24]=17'h1F9F3; rom[25]=17'h1F9B4; rom[26]=17'h1F976; rom[27]=17'h1F937; rom[28]=17'h1F8F9; rom[29]=17'h1F8BB; rom[30]=17'h1F87D; rom[31]=17'h1F83F;
        rom[32]=17'h1F800; rom[33]=17'h1F7C3; rom[34]=17'h1F785; rom[35]=17'h1F747; rom[36]=17'h1F709; rom[37]=17'h1F6CB; rom[38]=17'h1F68D; rom[39]=17'h1F650;
        rom[40]=17'h1F612; rom[41]=17'h1F5D5; rom[42]=17'h1F597; rom[43]=17'h1F55A; rom[44]=17'h1F51D; rom[45]=17'h1F4DF; rom[46]=17'h1F4A2; rom[47]=17'h1F465;
        rom[48]=17'h1F428; rom[49]=17'h1F3EB; rom[50]=17'h1F3AE; rom[51]=17'h1F371; rom[52]=17'h1F334; rom[53]=17'h1F2F7; rom[54]=17'h1F2BA; rom[55]=17'h1F27E;
        rom[56]=17'h1F241; rom[57]=17'h1F204; rom[58]=17'h1F1C8; rom[59]=17'h1F18C; rom[60]=17'h1F14F; rom[61]=17'h1F113; rom[62]=17'h1F0D6; rom[63]=17'h1F09A;
        rom[64]=17'h1F05E; rom[65]=17'h1F022; rom[66]=17'h1EFE6; rom[67]=17'h1EFAA; rom[68]=17'h1EF6E; rom[69]=17'h1EF32; rom[70]=17'h1EEF6; rom[71]=17'h1EEBA;
        rom[72]=17'h1EE7F; rom[73]=17'h1EE43; rom[74]=17'h1EE07; rom[75]=17'h1EDCC; rom[76]=17'h1ED90; rom[77]=17'h1ED55; rom[78]=17'h1ED19; rom[79]=17'h1ECDE;
        rom[80]=17'h1ECA3; rom[81]=17'h1EC68; rom[82]=17'h1EC2C; rom[83]=17'h1EBF1; rom[84]=17'h1EBB6; rom[85]=17'h1EB7B; rom[86]=17'h1EB40; rom[87]=17'h1EB05;
        rom[88]=17'h1EACB; rom[89]=17'h1EA90; rom[90]=17'h1EA55; rom[91]=17'h1EA1A; rom[92]=17'h1E9E0; rom[93]=17'h1E9A5; rom[94]=17'h1E96B; rom[95]=17'h1E930;
        rom[96]=17'h1E8F6; rom[97]=17'h1E8BC; rom[98]=17'h1E881; rom[99]=17'h1E847; rom[100]=17'h1E80D; rom[101]=17'h1E7D3; rom[102]=17'h1E799; rom[103]=17'h1E75F;
        rom[104]=17'h1E725; rom[105]=17'h1E6EB; rom[106]=17'h1E6B1; rom[107]=17'h1E677; rom[108]=17'h1E63D; rom[109]=17'h1E604; rom[110]=17'h1E5CA; rom[111]=17'h1E590;
        rom[112]=17'h1E557; rom[113]=17'h1E51D; rom[114]=17'h1E4E4; rom[115]=17'h1E4AB; rom[116]=17'h1E471; rom[117]=17'h1E438; rom[118]=17'h1E3FF; rom[119]=17'h1E3C6;
        rom[120]=17'h1E38D; rom[121]=17'h1E353; rom[122]=17'h1E31A; rom[123]=17'h1E2E2; rom[124]=17'h1E2A9; rom[125]=17'h1E270; rom[126]=17'h1E237; rom[127]=17'h1E1FE;
        rom[128]=17'h1E1C6; rom[129]=17'h1E18D; rom[130]=17'h1E154; rom[131]=17'h1E11C; rom[132]=17'h1E0E3; rom[133]=17'h1E0AB; rom[134]=17'h1E072; rom[135]=17'h1E03A;
        rom[136]=17'h1E002; rom[137]=17'h1DFCA; rom[138]=17'h1DF91; rom[139]=17'h1DF59; rom[140]=17'h1DF21; rom[141]=17'h1DEE9; rom[142]=17'h1DEB1; rom[143]=17'h1DE79;
        rom[144]=17'h1DE42; rom[145]=17'h1DE0A; rom[146]=17'h1DDD2; rom[147]=17'h1DD9A; rom[148]=17'h1DD63; rom[149]=17'h1DD2B; rom[150]=17'h1DCF3; rom[151]=17'h1DCBC;
        rom[152]=17'h1DC84; rom[153]=17'h1DC4D; rom[154]=17'h1DC16; rom[155]=17'h1DBDE; rom[156]=17'h1DBA7; rom[157]=17'h1DB70; rom[158]=17'h1DB39; rom[159]=17'h1DB02;
        rom[160]=17'h1DACB; rom[161]=17'h1DA93; rom[162]=17'h1DA5D; rom[163]=17'h1DA26; rom[164]=17'h1D9EF; rom[165]=17'h1D9B8; rom[166]=17'h1D981; rom[167]=17'h1D94A;
        rom[168]=17'h1D914; rom[169]=17'h1D8DD; rom[170]=17'h1D8A7; rom[171]=17'h1D870; rom[172]=17'h1D83A; rom[173]=17'h1D803; rom[174]=17'h1D7CD; rom[175]=17'h1D797;
        rom[176]=17'h1D760; rom[177]=17'h1D72A; rom[178]=17'h1D6F4; rom[179]=17'h1D6BE; rom[180]=17'h1D688; rom[181]=17'h1D652; rom[182]=17'h1D61C; rom[183]=17'h1D5E6;
        rom[184]=17'h1D5B0; rom[185]=17'h1D57A; rom[186]=17'h1D544; rom[187]=17'h1D50E; rom[188]=17'h1D4D9; rom[189]=17'h1D4A3; rom[190]=17'h1D46E; rom[191]=17'h1D438;
        rom[192]=17'h1D403; rom[193]=17'h1D3CD; rom[194]=17'h1D398; rom[195]=17'h1D362; rom[196]=17'h1D32D; rom[197]=17'h1D2F8; rom[198]=17'h1D2C3; rom[199]=17'h1D28D;
        rom[200]=17'h1D258; rom[201]=17'h1D223; rom[202]=17'h1D1EE; rom[203]=17'h1D1B9; rom[204]=17'h1D184; rom[205]=17'h1D14F; rom[206]=17'h1D11B; rom[207]=17'h1D0E6;
        rom[208]=17'h1D0B1; rom[209]=17'h1D07C; rom[210]=17'h1D048; rom[211]=17'h1D013; rom[212]=17'h1CFDE; rom[213]=17'h1CFAA; rom[214]=17'h1CF76; rom[215]=17'h1CF41;
        rom[216]=17'h1CF0D; rom[217]=17'h1CED8; rom[218]=17'h1CEA4; rom[219]=17'h1CE70; rom[220]=17'h1CE3C; rom[221]=17'h1CE08; rom[222]=17'h1CDD3; rom[223]=17'h1CD9F;
        rom[224]=17'h1CD6B; rom[225]=17'h1CD37; rom[226]=17'h1CD04; rom[227]=17'h1CCD0; rom[228]=17'h1CC9C; rom[229]=17'h1CC68; rom[230]=17'h1CC34; rom[231]=17'h1CC01;
        rom[232]=17'h1CBCD; rom[233]=17'h1CB99; rom[234]=17'h1CB66; rom[235]=17'h1CB32; rom[236]=17'h1CAFF; rom[237]=17'h1CACC; rom[238]=17'h1CA98; rom[239]=17'h1CA65;
        rom[240]=17'h1CA32; rom[241]=17'h1C9FE; rom[242]=17'h1C9CB; rom[243]=17'h1C998; rom[244]=17'h1C965; rom[245]=17'h1C932; rom[246]=17'h1C8FF; rom[247]=17'h1C8CC;
        rom[248]=17'h1C899; rom[249]=17'h1C866; rom[250]=17'h1C833; rom[251]=17'h1C800; rom[252]=17'h1C7CE; rom[253]=17'h1C79B; rom[254]=17'h1C768; rom[255]=17'h1C736;
        rom[256]=17'h1C703; rom[257]=17'h1C6D1; rom[258]=17'h1C69E; rom[259]=17'h1C66C; rom[260]=17'h1C639; rom[261]=17'h1C607; rom[262]=17'h1C5D5; rom[263]=17'h1C5A2;
        rom[264]=17'h1C570; rom[265]=17'h1C53E; rom[266]=17'h1C50C; rom[267]=17'h1C4DA; rom[268]=17'h1C4A8; rom[269]=17'h1C476; rom[270]=17'h1C444; rom[271]=17'h1C412;
        rom[272]=17'h1C3E0; rom[273]=17'h1C3AE; rom[274]=17'h1C37C; rom[275]=17'h1C34B; rom[276]=17'h1C319; rom[277]=17'h1C2E7; rom[278]=17'h1C2B6; rom[279]=17'h1C284;
        rom[280]=17'h1C253; rom[281]=17'h1C221; rom[282]=17'h1C1F0; rom[283]=17'h1C1BE; rom[284]=17'h1C18D; rom[285]=17'h1C15C; rom[286]=17'h1C12A; rom[287]=17'h1C0F9;
        rom[288]=17'h1C0C8; rom[289]=17'h1C097; rom[290]=17'h1C066; rom[291]=17'h1C035; rom[292]=17'h1C004; rom[293]=17'h1BFD3; rom[294]=17'h1BFA2; rom[295]=17'h1BF71;
        rom[296]=17'h1BF40; rom[297]=17'h1BF0F; rom[298]=17'h1BEDE; rom[299]=17'h1BEAE; rom[300]=17'h1BE7D; rom[301]=17'h1BE4C; rom[302]=17'h1BE1C; rom[303]=17'h1BDEB;
        rom[304]=17'h1BDBA; rom[305]=17'h1BD8A; rom[306]=17'h1BD5A; rom[307]=17'h1BD29; rom[308]=17'h1BCF9; rom[309]=17'h1BCC8; rom[310]=17'h1BC98; rom[311]=17'h1BC68;
        rom[312]=17'h1BC38; rom[313]=17'h1BC08; rom[314]=17'h1BBD7; rom[315]=17'h1BBA7; rom[316]=17'h1BB77; rom[317]=17'h1BB47; rom[318]=17'h1BB17; rom[319]=17'h1BAE8;
        rom[320]=17'h1BAB8; rom[321]=17'h1BA88; rom[322]=17'h1BA58; rom[323]=17'h1BA28; rom[324]=17'h1B9F9; rom[325]=17'h1B9C9; rom[326]=17'h1B999; rom[327]=17'h1B96A;
        rom[328]=17'h1B93A; rom[329]=17'h1B90B; rom[330]=17'h1B8DB; rom[331]=17'h1B8AC; rom[332]=17'h1B87C; rom[333]=17'h1B84D; rom[334]=17'h1B81E; rom[335]=17'h1B7EE;
        rom[336]=17'h1B7BF; rom[337]=17'h1B790; rom[338]=17'h1B761; rom[339]=17'h1B732; rom[340]=17'h1B703; rom[341]=17'h1B6D4; rom[342]=17'h1B6A5; rom[343]=17'h1B676;
        rom[344]=17'h1B647; rom[345]=17'h1B618; rom[346]=17'h1B5E9; rom[347]=17'h1B5BA; rom[348]=17'h1B58B; rom[349]=17'h1B55D; rom[350]=17'h1B52E; rom[351]=17'h1B4FF;
        rom[352]=17'h1B4D1; rom[353]=17'h1B4A2; rom[354]=17'h1B474; rom[355]=17'h1B445; rom[356]=17'h1B417; rom[357]=17'h1B3E8; rom[358]=17'h1B3BA; rom[359]=17'h1B38C;
        rom[360]=17'h1B35D; rom[361]=17'h1B32F; rom[362]=17'h1B301; rom[363]=17'h1B2D3; rom[364]=17'h1B2A5; rom[365]=17'h1B276; rom[366]=17'h1B248; rom[367]=17'h1B21A;
        rom[368]=17'h1B1EC; rom[369]=17'h1B1BE; rom[370]=17'h1B191; rom[371]=17'h1B163; rom[372]=17'h1B135; rom[373]=17'h1B107; rom[374]=17'h1B0D9; rom[375]=17'h1B0AC;
        rom[376]=17'h1B07E; rom[377]=17'h1B050; rom[378]=17'h1B023; rom[379]=17'h1AFF5; rom[380]=17'h1AFC7; rom[381]=17'h1AF9A; rom[382]=17'h1AF6D; rom[383]=17'h1AF3F;
        rom[384]=17'h1AF12; rom[385]=17'h1AEE4; rom[386]=17'h1AEB7; rom[387]=17'h1AE8A; rom[388]=17'h1AE5D; rom[389]=17'h1AE2F; rom[390]=17'h1AE02; rom[391]=17'h1ADD5;
        rom[392]=17'h1ADA8; rom[393]=17'h1AD7B; rom[394]=17'h1AD4E; rom[395]=17'h1AD21; rom[396]=17'h1ACF4; rom[397]=17'h1ACC7; rom[398]=17'h1AC9A; rom[399]=17'h1AC6D;
        rom[400]=17'h1AC41; rom[401]=17'h1AC14; rom[402]=17'h1ABE7; rom[403]=17'h1ABBA; rom[404]=17'h1AB8E; rom[405]=17'h1AB61; rom[406]=17'h1AB35; rom[407]=17'h1AB08;
        rom[408]=17'h1AADC; rom[409]=17'h1AAAF; rom[410]=17'h1AA83; rom[411]=17'h1AA56; rom[412]=17'h1AA2A; rom[413]=17'h1A9FE; rom[414]=17'h1A9D1; rom[415]=17'h1A9A5;
        rom[416]=17'h1A979; rom[417]=17'h1A94D; rom[418]=17'h1A921; rom[419]=17'h1A8F4; rom[420]=17'h1A8C8; rom[421]=17'h1A89C; rom[422]=17'h1A870; rom[423]=17'h1A844;
        rom[424]=17'h1A818; rom[425]=17'h1A7ED; rom[426]=17'h1A7C1; rom[427]=17'h1A795; rom[428]=17'h1A769; rom[429]=17'h1A73D; rom[430]=17'h1A712; rom[431]=17'h1A6E6;
        rom[432]=17'h1A6BA; rom[433]=17'h1A68F; rom[434]=17'h1A663; rom[435]=17'h1A638; rom[436]=17'h1A60C; rom[437]=17'h1A5E1; rom[438]=17'h1A5B5; rom[439]=17'h1A58A;
        rom[440]=17'h1A55E; rom[441]=17'h1A533; rom[442]=17'h1A508; rom[443]=17'h1A4DD; rom[444]=17'h1A4B1; rom[445]=17'h1A486; rom[446]=17'h1A45B; rom[447]=17'h1A430;
        rom[448]=17'h1A405; rom[449]=17'h1A3DA; rom[450]=17'h1A3AF; rom[451]=17'h1A384; rom[452]=17'h1A359; rom[453]=17'h1A32E; rom[454]=17'h1A303; rom[455]=17'h1A2D8;
        rom[456]=17'h1A2AD; rom[457]=17'h1A282; rom[458]=17'h1A258; rom[459]=17'h1A22D; rom[460]=17'h1A202; rom[461]=17'h1A1D8; rom[462]=17'h1A1AD; rom[463]=17'h1A183;
        rom[464]=17'h1A158; rom[465]=17'h1A12D; rom[466]=17'h1A103; rom[467]=17'h1A0D9; rom[468]=17'h1A0AE; rom[469]=17'h1A084; rom[470]=17'h1A059; rom[471]=17'h1A02F;
        rom[472]=17'h1A005; rom[473]=17'h19FDB; rom[474]=17'h19FB0; rom[475]=17'h19F86; rom[476]=17'h19F5C; rom[477]=17'h19F32; rom[478]=17'h19F08; rom[479]=17'h19EDE;
        rom[480]=17'h19EB4; rom[481]=17'h19E8A; rom[482]=17'h19E60; rom[483]=17'h19E36; rom[484]=17'h19E0C; rom[485]=17'h19DE2; rom[486]=17'h19DB9; rom[487]=17'h19D8F;
        rom[488]=17'h19D65; rom[489]=17'h19D3B; rom[490]=17'h19D12; rom[491]=17'h19CE8; rom[492]=17'h19CBE; rom[493]=17'h19C95; rom[494]=17'h19C6B; rom[495]=17'h19C42;
        rom[496]=17'h19C18; rom[497]=17'h19BEF; rom[498]=17'h19BC5; rom[499]=17'h19B9C; rom[500]=17'h19B73; rom[501]=17'h19B49; rom[502]=17'h19B20; rom[503]=17'h19AF7;
        rom[504]=17'h19ACE; rom[505]=17'h19AA5; rom[506]=17'h19A7B; rom[507]=17'h19A52; rom[508]=17'h19A29; rom[509]=17'h19A00; rom[510]=17'h199D7; rom[511]=17'h199AE;
        rom[512]=17'h19985; rom[513]=17'h1995C; rom[514]=17'h19933; rom[515]=17'h1990A; rom[516]=17'h198E2; rom[517]=17'h198B9; rom[518]=17'h19890; rom[519]=17'h19867;
        rom[520]=17'h1983F; rom[521]=17'h19816; rom[522]=17'h197ED; rom[523]=17'h197C5; rom[524]=17'h1979C; rom[525]=17'h19774; rom[526]=17'h1974B; rom[527]=17'h19723;
        rom[528]=17'h196FA; rom[529]=17'h196D2; rom[530]=17'h196A9; rom[531]=17'h19681; rom[532]=17'h19659; rom[533]=17'h19630; rom[534]=17'h19608; rom[535]=17'h195E0;
        rom[536]=17'h195B8; rom[537]=17'h1958F; rom[538]=17'h19567; rom[539]=17'h1953F; rom[540]=17'h19517; rom[541]=17'h194EF; rom[542]=17'h194C7; rom[543]=17'h1949F;
        rom[544]=17'h19477; rom[545]=17'h1944F; rom[546]=17'h19427; rom[547]=17'h193FF; rom[548]=17'h193D8; rom[549]=17'h193B0; rom[550]=17'h19388; rom[551]=17'h19360;
        rom[552]=17'h19339; rom[553]=17'h19311; rom[554]=17'h192E9; rom[555]=17'h192C2; rom[556]=17'h1929A; rom[557]=17'h19272; rom[558]=17'h1924B; rom[559]=17'h19223;
        rom[560]=17'h191FC; rom[561]=17'h191D5; rom[562]=17'h191AD; rom[563]=17'h19186; rom[564]=17'h1915E; rom[565]=17'h19137; rom[566]=17'h19110; rom[567]=17'h190E9;
        rom[568]=17'h190C1; rom[569]=17'h1909A; rom[570]=17'h19073; rom[571]=17'h1904C; rom[572]=17'h19025; rom[573]=17'h18FFE; rom[574]=17'h18FD7; rom[575]=17'h18FB0;
        rom[576]=17'h18F89; rom[577]=17'h18F62; rom[578]=17'h18F3B; rom[579]=17'h18F14; rom[580]=17'h18EED; rom[581]=17'h18EC6; rom[582]=17'h18E9F; rom[583]=17'h18E79;
        rom[584]=17'h18E52; rom[585]=17'h18E2B; rom[586]=17'h18E04; rom[587]=17'h18DDE; rom[588]=17'h18DB7; rom[589]=17'h18D90; rom[590]=17'h18D6A; rom[591]=17'h18D43;
        rom[592]=17'h18D1D; rom[593]=17'h18CF6; rom[594]=17'h18CD0; rom[595]=17'h18CA9; rom[596]=17'h18C83; rom[597]=17'h18C5D; rom[598]=17'h18C36; rom[599]=17'h18C10;
        rom[600]=17'h18BEA; rom[601]=17'h18BC4; rom[602]=17'h18B9D; rom[603]=17'h18B77; rom[604]=17'h18B51; rom[605]=17'h18B2B; rom[606]=17'h18B05; rom[607]=17'h18ADF;
        rom[608]=17'h18AB9; rom[609]=17'h18A93; rom[610]=17'h18A6D; rom[611]=17'h18A47; rom[612]=17'h18A21; rom[613]=17'h189FB; rom[614]=17'h189D5; rom[615]=17'h189AF;
        rom[616]=17'h18989; rom[617]=17'h18963; rom[618]=17'h1893E; rom[619]=17'h18918; rom[620]=17'h188F2; rom[621]=17'h188CC; rom[622]=17'h188A7; rom[623]=17'h18881;
        rom[624]=17'h1885C; rom[625]=17'h18836; rom[626]=17'h18810; rom[627]=17'h187EB; rom[628]=17'h187C5; rom[629]=17'h187A0; rom[630]=17'h1877B; rom[631]=17'h18755;
        rom[632]=17'h18730; rom[633]=17'h1870A; rom[634]=17'h186E5; rom[635]=17'h186C0; rom[636]=17'h1869B; rom[637]=17'h18675; rom[638]=17'h18650; rom[639]=17'h1862B;
        rom[640]=17'h18606; rom[641]=17'h185E1; rom[642]=17'h185BC; rom[643]=17'h18597; rom[644]=17'h18571; rom[645]=17'h1854C; rom[646]=17'h18527; rom[647]=17'h18503;
        rom[648]=17'h184DE; rom[649]=17'h184B9; rom[650]=17'h18494; rom[651]=17'h1846F; rom[652]=17'h1844A; rom[653]=17'h18425; rom[654]=17'h18401; rom[655]=17'h183DC;
        rom[656]=17'h183B7; rom[657]=17'h18392; rom[658]=17'h1836E; rom[659]=17'h18349; rom[660]=17'h18325; rom[661]=17'h18300; rom[662]=17'h182DB; rom[663]=17'h182B7;
        rom[664]=17'h18292; rom[665]=17'h1826E; rom[666]=17'h18249; rom[667]=17'h18225; rom[668]=17'h18201; rom[669]=17'h181DC; rom[670]=17'h181B8; rom[671]=17'h18194;
        rom[672]=17'h1816F; rom[673]=17'h1814B; rom[674]=17'h18127; rom[675]=17'h18103; rom[676]=17'h180DF; rom[677]=17'h180BA; rom[678]=17'h18096; rom[679]=17'h18072;
        rom[680]=17'h1804E; rom[681]=17'h1802A; rom[682]=17'h18006; rom[683]=17'h17FE2; rom[684]=17'h17FBE; rom[685]=17'h17F9A; rom[686]=17'h17F76; rom[687]=17'h17F52;
        rom[688]=17'h17F2E; rom[689]=17'h17F0B; rom[690]=17'h17EE7; rom[691]=17'h17EC3; rom[692]=17'h17E9F; rom[693]=17'h17E7C; rom[694]=17'h17E58; rom[695]=17'h17E34;
        rom[696]=17'h17E11; rom[697]=17'h17DED; rom[698]=17'h17DC9; rom[699]=17'h17DA6; rom[700]=17'h17D82; rom[701]=17'h17D5F; rom[702]=17'h17D3B; rom[703]=17'h17D18;
        rom[704]=17'h17CF4; rom[705]=17'h17CD1; rom[706]=17'h17CAD; rom[707]=17'h17C8A; rom[708]=17'h17C67; rom[709]=17'h17C43; rom[710]=17'h17C20; rom[711]=17'h17BFD;
        rom[712]=17'h17BDA; rom[713]=17'h17BB6; rom[714]=17'h17B93; rom[715]=17'h17B70; rom[716]=17'h17B4D; rom[717]=17'h17B2A; rom[718]=17'h17B07; rom[719]=17'h17AE4;
        rom[720]=17'h17AC1; rom[721]=17'h17A9E; rom[722]=17'h17A7B; rom[723]=17'h17A58; rom[724]=17'h17A35; rom[725]=17'h17A12; rom[726]=17'h179EF; rom[727]=17'h179CC;
        rom[728]=17'h179A9; rom[729]=17'h17986; rom[730]=17'h17964; rom[731]=17'h17941; rom[732]=17'h1791E; rom[733]=17'h178FB; rom[734]=17'h178D9; rom[735]=17'h178B6;
        rom[736]=17'h17893; rom[737]=17'h17871; rom[738]=17'h1784E; rom[739]=17'h1782C; rom[740]=17'h17809; rom[741]=17'h177E7; rom[742]=17'h177C4; rom[743]=17'h177A2;
        rom[744]=17'h1777F; rom[745]=17'h1775D; rom[746]=17'h1773A; rom[747]=17'h17718; rom[748]=17'h176F6; rom[749]=17'h176D3; rom[750]=17'h176B1; rom[751]=17'h1768F;
        rom[752]=17'h1766D; rom[753]=17'h1764A; rom[754]=17'h17628; rom[755]=17'h17606; rom[756]=17'h175E4; rom[757]=17'h175C2; rom[758]=17'h175A0; rom[759]=17'h1757E;
        rom[760]=17'h1755C; rom[761]=17'h1753A; rom[762]=17'h17518; rom[763]=17'h174F6; rom[764]=17'h174D4; rom[765]=17'h174B2; rom[766]=17'h17490; rom[767]=17'h1746E;
        rom[768]=17'h1744C; rom[769]=17'h1742A; rom[770]=17'h17409; rom[771]=17'h173E7; rom[772]=17'h173C5; rom[773]=17'h173A3; rom[774]=17'h17382; rom[775]=17'h17360;
        rom[776]=17'h1733E; rom[777]=17'h1731D; rom[778]=17'h172FB; rom[779]=17'h172D9; rom[780]=17'h172B8; rom[781]=17'h17296; rom[782]=17'h17275; rom[783]=17'h17253;
        rom[784]=17'h17232; rom[785]=17'h17210; rom[786]=17'h171EF; rom[787]=17'h171CE; rom[788]=17'h171AC; rom[789]=17'h1718B; rom[790]=17'h17169; rom[791]=17'h17148;
        rom[792]=17'h17127; rom[793]=17'h17106; rom[794]=17'h170E4; rom[795]=17'h170C3; rom[796]=17'h170A2; rom[797]=17'h17081; rom[798]=17'h17060; rom[799]=17'h1703F;
        rom[800]=17'h1701D; rom[801]=17'h16FFC; rom[802]=17'h16FDB; rom[803]=17'h16FBA; rom[804]=17'h16F99; rom[805]=17'h16F78; rom[806]=17'h16F57; rom[807]=17'h16F36;
        rom[808]=17'h16F16; rom[809]=17'h16EF5; rom[810]=17'h16ED4; rom[811]=17'h16EB3; rom[812]=17'h16E92; rom[813]=17'h16E71; rom[814]=17'h16E51; rom[815]=17'h16E30;
        rom[816]=17'h16E0F; rom[817]=17'h16DEE; rom[818]=17'h16DCE; rom[819]=17'h16DAD; rom[820]=17'h16D8C; rom[821]=17'h16D6C; rom[822]=17'h16D4B; rom[823]=17'h16D2B;
        rom[824]=17'h16D0A; rom[825]=17'h16CEA; rom[826]=17'h16CC9; rom[827]=17'h16CA9; rom[828]=17'h16C88; rom[829]=17'h16C68; rom[830]=17'h16C47; rom[831]=17'h16C27;
        rom[832]=17'h16C07; rom[833]=17'h16BE6; rom[834]=17'h16BC6; rom[835]=17'h16BA6; rom[836]=17'h16B85; rom[837]=17'h16B65; rom[838]=17'h16B45; rom[839]=17'h16B25;
        rom[840]=17'h16B04; rom[841]=17'h16AE4; rom[842]=17'h16AC4; rom[843]=17'h16AA4; rom[844]=17'h16A84; rom[845]=17'h16A64; rom[846]=17'h16A44; rom[847]=17'h16A24;
        rom[848]=17'h16A04; rom[849]=17'h169E4; rom[850]=17'h169C4; rom[851]=17'h169A4; rom[852]=17'h16984; rom[853]=17'h16964; rom[854]=17'h16944; rom[855]=17'h16924;
        rom[856]=17'h16905; rom[857]=17'h168E5; rom[858]=17'h168C5; rom[859]=17'h168A5; rom[860]=17'h16885; rom[861]=17'h16866; rom[862]=17'h16846; rom[863]=17'h16826;
        rom[864]=17'h16807; rom[865]=17'h167E7; rom[866]=17'h167C7; rom[867]=17'h167A8; rom[868]=17'h16788; rom[869]=17'h16769; rom[870]=17'h16749; rom[871]=17'h1672A;
        rom[872]=17'h1670A; rom[873]=17'h166EB; rom[874]=17'h166CB; rom[875]=17'h166AC; rom[876]=17'h1668C; rom[877]=17'h1666D; rom[878]=17'h1664E; rom[879]=17'h1662E;
        rom[880]=17'h1660F; rom[881]=17'h165F0; rom[882]=17'h165D1; rom[883]=17'h165B1; rom[884]=17'h16592; rom[885]=17'h16573; rom[886]=17'h16554; rom[887]=17'h16535;
        rom[888]=17'h16515; rom[889]=17'h164F6; rom[890]=17'h164D7; rom[891]=17'h164B8; rom[892]=17'h16499; rom[893]=17'h1647A; rom[894]=17'h1645B; rom[895]=17'h1643C;
        rom[896]=17'h1641D; rom[897]=17'h163FE; rom[898]=17'h163DF; rom[899]=17'h163C0; rom[900]=17'h163A1; rom[901]=17'h16382; rom[902]=17'h16364; rom[903]=17'h16345;
        rom[904]=17'h16326; rom[905]=17'h16307; rom[906]=17'h162E8; rom[907]=17'h162CA; rom[908]=17'h162AB; rom[909]=17'h1628C; rom[910]=17'h1626E; rom[911]=17'h1624F;
        rom[912]=17'h16230; rom[913]=17'h16212; rom[914]=17'h161F3; rom[915]=17'h161D5; rom[916]=17'h161B6; rom[917]=17'h16197; rom[918]=17'h16179; rom[919]=17'h1615A;
        rom[920]=17'h1613C; rom[921]=17'h1611E; rom[922]=17'h160FF; rom[923]=17'h160E1; rom[924]=17'h160C2; rom[925]=17'h160A4; rom[926]=17'h16086; rom[927]=17'h16067;
        rom[928]=17'h16049; rom[929]=17'h1602B; rom[930]=17'h1600C; rom[931]=17'h15FEE; rom[932]=17'h15FD0; rom[933]=17'h15FB2; rom[934]=17'h15F94; rom[935]=17'h15F75;
        rom[936]=17'h15F57; rom[937]=17'h15F39; rom[938]=17'h15F1B; rom[939]=17'h15EFD; rom[940]=17'h15EDF; rom[941]=17'h15EC1; rom[942]=17'h15EA3; rom[943]=17'h15E85;
        rom[944]=17'h15E67; rom[945]=17'h15E49; rom[946]=17'h15E2B; rom[947]=17'h15E0D; rom[948]=17'h15DEF; rom[949]=17'h15DD1; rom[950]=17'h15DB3; rom[951]=17'h15D95;
        rom[952]=17'h15D78; rom[953]=17'h15D5A; rom[954]=17'h15D3C; rom[955]=17'h15D1E; rom[956]=17'h15D00; rom[957]=17'h15CE3; rom[958]=17'h15CC5; rom[959]=17'h15CA7;
        rom[960]=17'h15C8A; rom[961]=17'h15C6C; rom[962]=17'h15C4E; rom[963]=17'h15C31; rom[964]=17'h15C13; rom[965]=17'h15BF6; rom[966]=17'h15BD8; rom[967]=17'h15BBB;
        rom[968]=17'h15B9D; rom[969]=17'h15B80; rom[970]=17'h15B62; rom[971]=17'h15B45; rom[972]=17'h15B27; rom[973]=17'h15B0A; rom[974]=17'h15AEC; rom[975]=17'h15ACF;
        rom[976]=17'h15AB2; rom[977]=17'h15A94; rom[978]=17'h15A77; rom[979]=17'h15A5A; rom[980]=17'h15A3C; rom[981]=17'h15A1F; rom[982]=17'h15A02; rom[983]=17'h159E5;
        rom[984]=17'h159C8; rom[985]=17'h159AA; rom[986]=17'h1598D; rom[987]=17'h15970; rom[988]=17'h15953; rom[989]=17'h15936; rom[990]=17'h15919; rom[991]=17'h158FC;
        rom[992]=17'h158DF; rom[993]=17'h158C2; rom[994]=17'h158A5; rom[995]=17'h15888; rom[996]=17'h1586B; rom[997]=17'h1584E; rom[998]=17'h15831; rom[999]=17'h15814;
        rom[1000]=17'h157F7; rom[1001]=17'h157DA; rom[1002]=17'h157BD; rom[1003]=17'h157A0; rom[1004]=17'h15784; rom[1005]=17'h15767; rom[1006]=17'h1574A; rom[1007]=17'h1572D;
        rom[1008]=17'h15710; rom[1009]=17'h156F4; rom[1010]=17'h156D7; rom[1011]=17'h156BA; rom[1012]=17'h1569E; rom[1013]=17'h15681; rom[1014]=17'h15664; rom[1015]=17'h15648;
        rom[1016]=17'h1562B; rom[1017]=17'h1560F; rom[1018]=17'h155F2; rom[1019]=17'h155D6; rom[1020]=17'h155B9; rom[1021]=17'h1559D; rom[1022]=17'h15580; rom[1023]=17'h15564;
        rom[1024]=17'h15547; rom[1025]=17'h1552B; rom[1026]=17'h1550E; rom[1027]=17'h154F2; rom[1028]=17'h154D6; rom[1029]=17'h154B9; rom[1030]=17'h1549D; rom[1031]=17'h15481;
        rom[1032]=17'h15464; rom[1033]=17'h15448; rom[1034]=17'h1542C; rom[1035]=17'h1540F; rom[1036]=17'h153F3; rom[1037]=17'h153D7; rom[1038]=17'h153BB; rom[1039]=17'h1539F;
        rom[1040]=17'h15383; rom[1041]=17'h15366; rom[1042]=17'h1534A; rom[1043]=17'h1532E; rom[1044]=17'h15312; rom[1045]=17'h152F6; rom[1046]=17'h152DA; rom[1047]=17'h152BE;
        rom[1048]=17'h152A2; rom[1049]=17'h15286; rom[1050]=17'h1526A; rom[1051]=17'h1524E; rom[1052]=17'h15232; rom[1053]=17'h15216; rom[1054]=17'h151FA; rom[1055]=17'h151DE;
        rom[1056]=17'h151C3; rom[1057]=17'h151A7; rom[1058]=17'h1518B; rom[1059]=17'h1516F; rom[1060]=17'h15153; rom[1061]=17'h15138; rom[1062]=17'h1511C; rom[1063]=17'h15100;
        rom[1064]=17'h150E4; rom[1065]=17'h150C9; rom[1066]=17'h150AD; rom[1067]=17'h15091; rom[1068]=17'h15076; rom[1069]=17'h1505A; rom[1070]=17'h1503E; rom[1071]=17'h15023;
        rom[1072]=17'h15007; rom[1073]=17'h14FEC; rom[1074]=17'h14FD0; rom[1075]=17'h14FB5; rom[1076]=17'h14F99; rom[1077]=17'h14F7E; rom[1078]=17'h14F62; rom[1079]=17'h14F47;
        rom[1080]=17'h14F2B; rom[1081]=17'h14F10; rom[1082]=17'h14EF4; rom[1083]=17'h14ED9; rom[1084]=17'h14EBE; rom[1085]=17'h14EA2; rom[1086]=17'h14E87; rom[1087]=17'h14E6C;
        rom[1088]=17'h14E50; rom[1089]=17'h14E35; rom[1090]=17'h14E1A; rom[1091]=17'h14DFF; rom[1092]=17'h14DE3; rom[1093]=17'h14DC8; rom[1094]=17'h14DAD; rom[1095]=17'h14D92;
        rom[1096]=17'h14D77; rom[1097]=17'h14D5C; rom[1098]=17'h14D40; rom[1099]=17'h14D25; rom[1100]=17'h14D0A; rom[1101]=17'h14CEF; rom[1102]=17'h14CD4; rom[1103]=17'h14CB9;
        rom[1104]=17'h14C9E; rom[1105]=17'h14C83; rom[1106]=17'h14C68; rom[1107]=17'h14C4D; rom[1108]=17'h14C32; rom[1109]=17'h14C17; rom[1110]=17'h14BFC; rom[1111]=17'h14BE1;
        rom[1112]=17'h14BC6; rom[1113]=17'h14BAC; rom[1114]=17'h14B91; rom[1115]=17'h14B76; rom[1116]=17'h14B5B; rom[1117]=17'h14B40; rom[1118]=17'h14B26; rom[1119]=17'h14B0B;
        rom[1120]=17'h14AF0; rom[1121]=17'h14AD5; rom[1122]=17'h14ABB; rom[1123]=17'h14AA0; rom[1124]=17'h14A85; rom[1125]=17'h14A6B; rom[1126]=17'h14A50; rom[1127]=17'h14A35;
        rom[1128]=17'h14A1B; rom[1129]=17'h14A00; rom[1130]=17'h149E6; rom[1131]=17'h149CB; rom[1132]=17'h149B0; rom[1133]=17'h14996; rom[1134]=17'h1497B; rom[1135]=17'h14961;
        rom[1136]=17'h14946; rom[1137]=17'h1492C; rom[1138]=17'h14911; rom[1139]=17'h148F7; rom[1140]=17'h148DD; rom[1141]=17'h148C2; rom[1142]=17'h148A8; rom[1143]=17'h1488D;
        rom[1144]=17'h14873; rom[1145]=17'h14859; rom[1146]=17'h1483F; rom[1147]=17'h14824; rom[1148]=17'h1480A; rom[1149]=17'h147F0; rom[1150]=17'h147D5; rom[1151]=17'h147BB;
        rom[1152]=17'h147A1; rom[1153]=17'h14787; rom[1154]=17'h1476D; rom[1155]=17'h14752; rom[1156]=17'h14738; rom[1157]=17'h1471E; rom[1158]=17'h14704; rom[1159]=17'h146EA;
        rom[1160]=17'h146D0; rom[1161]=17'h146B6; rom[1162]=17'h1469C; rom[1163]=17'h14682; rom[1164]=17'h14668; rom[1165]=17'h1464E; rom[1166]=17'h14634; rom[1167]=17'h1461A;
        rom[1168]=17'h14600; rom[1169]=17'h145E6; rom[1170]=17'h145CC; rom[1171]=17'h145B2; rom[1172]=17'h14598; rom[1173]=17'h1457E; rom[1174]=17'h14564; rom[1175]=17'h1454B;
        rom[1176]=17'h14531; rom[1177]=17'h14517; rom[1178]=17'h144FD; rom[1179]=17'h144E3; rom[1180]=17'h144CA; rom[1181]=17'h144B0; rom[1182]=17'h14496; rom[1183]=17'h1447C;
        rom[1184]=17'h14463; rom[1185]=17'h14449; rom[1186]=17'h1442F; rom[1187]=17'h14416; rom[1188]=17'h143FC; rom[1189]=17'h143E2; rom[1190]=17'h143C9; rom[1191]=17'h143AF;
        rom[1192]=17'h14396; rom[1193]=17'h1437C; rom[1194]=17'h14363; rom[1195]=17'h14349; rom[1196]=17'h14330; rom[1197]=17'h14316; rom[1198]=17'h142FD; rom[1199]=17'h142E3;
        rom[1200]=17'h142CA; rom[1201]=17'h142B0; rom[1202]=17'h14297; rom[1203]=17'h1427D; rom[1204]=17'h14264; rom[1205]=17'h1424B; rom[1206]=17'h14231; rom[1207]=17'h14218;
        rom[1208]=17'h141FF; rom[1209]=17'h141E5; rom[1210]=17'h141CC; rom[1211]=17'h141B3; rom[1212]=17'h1419A; rom[1213]=17'h14180; rom[1214]=17'h14167; rom[1215]=17'h1414E;
        rom[1216]=17'h14135; rom[1217]=17'h1411B; rom[1218]=17'h14102; rom[1219]=17'h140E9; rom[1220]=17'h140D0; rom[1221]=17'h140B7; rom[1222]=17'h1409E; rom[1223]=17'h14085;
        rom[1224]=17'h1406C; rom[1225]=17'h14053; rom[1226]=17'h1403A; rom[1227]=17'h14021; rom[1228]=17'h14008; rom[1229]=17'h13FEF; rom[1230]=17'h13FD6; rom[1231]=17'h13FBD;
        rom[1232]=17'h13FA4; rom[1233]=17'h13F8B; rom[1234]=17'h13F72; rom[1235]=17'h13F59; rom[1236]=17'h13F40; rom[1237]=17'h13F27; rom[1238]=17'h13F0E; rom[1239]=17'h13EF5;
        rom[1240]=17'h13EDD; rom[1241]=17'h13EC4; rom[1242]=17'h13EAB; rom[1243]=17'h13E92; rom[1244]=17'h13E79; rom[1245]=17'h13E61; rom[1246]=17'h13E48; rom[1247]=17'h13E2F;
        rom[1248]=17'h13E16; rom[1249]=17'h13DFE; rom[1250]=17'h13DE5; rom[1251]=17'h13DCC; rom[1252]=17'h13DB4; rom[1253]=17'h13D9B; rom[1254]=17'h13D82; rom[1255]=17'h13D6A;
        rom[1256]=17'h13D51; rom[1257]=17'h13D39; rom[1258]=17'h13D20; rom[1259]=17'h13D08; rom[1260]=17'h13CEF; rom[1261]=17'h13CD7; rom[1262]=17'h13CBE; rom[1263]=17'h13CA6;
        rom[1264]=17'h13C8D; rom[1265]=17'h13C75; rom[1266]=17'h13C5C; rom[1267]=17'h13C44; rom[1268]=17'h13C2B; rom[1269]=17'h13C13; rom[1270]=17'h13BFB; rom[1271]=17'h13BE2;
        rom[1272]=17'h13BCA; rom[1273]=17'h13BB2; rom[1274]=17'h13B99; rom[1275]=17'h13B81; rom[1276]=17'h13B69; rom[1277]=17'h13B50; rom[1278]=17'h13B38; rom[1279]=17'h13B20;
        rom[1280]=17'h13B08; rom[1281]=17'h13AEF; rom[1282]=17'h13AD7; rom[1283]=17'h13ABF; rom[1284]=17'h13AA7; rom[1285]=17'h13A8F; rom[1286]=17'h13A76; rom[1287]=17'h13A5E;
        rom[1288]=17'h13A46; rom[1289]=17'h13A2E; rom[1290]=17'h13A16; rom[1291]=17'h139FE; rom[1292]=17'h139E6; rom[1293]=17'h139CE; rom[1294]=17'h139B6; rom[1295]=17'h1399E;
        rom[1296]=17'h13986; rom[1297]=17'h1396E; rom[1298]=17'h13956; rom[1299]=17'h1393E; rom[1300]=17'h13926; rom[1301]=17'h1390E; rom[1302]=17'h138F6; rom[1303]=17'h138DE;
        rom[1304]=17'h138C6; rom[1305]=17'h138AE; rom[1306]=17'h13896; rom[1307]=17'h1387F; rom[1308]=17'h13867; rom[1309]=17'h1384F; rom[1310]=17'h13837; rom[1311]=17'h1381F;
        rom[1312]=17'h13808; rom[1313]=17'h137F0; rom[1314]=17'h137D8; rom[1315]=17'h137C0; rom[1316]=17'h137A9; rom[1317]=17'h13791; rom[1318]=17'h13779; rom[1319]=17'h13762;
        rom[1320]=17'h1374A; rom[1321]=17'h13732; rom[1322]=17'h1371B; rom[1323]=17'h13703; rom[1324]=17'h136EB; rom[1325]=17'h136D4; rom[1326]=17'h136BC; rom[1327]=17'h136A5;
        rom[1328]=17'h1368D; rom[1329]=17'h13676; rom[1330]=17'h1365E; rom[1331]=17'h13647; rom[1332]=17'h1362F; rom[1333]=17'h13618; rom[1334]=17'h13600; rom[1335]=17'h135E9;
        rom[1336]=17'h135D1; rom[1337]=17'h135BA; rom[1338]=17'h135A2; rom[1339]=17'h1358B; rom[1340]=17'h13574; rom[1341]=17'h1355C; rom[1342]=17'h13545; rom[1343]=17'h1352D;
        rom[1344]=17'h13516; rom[1345]=17'h134FF; rom[1346]=17'h134E8; rom[1347]=17'h134D0; rom[1348]=17'h134B9; rom[1349]=17'h134A2; rom[1350]=17'h1348A; rom[1351]=17'h13473;
        rom[1352]=17'h1345C; rom[1353]=17'h13445; rom[1354]=17'h1342E; rom[1355]=17'h13416; rom[1356]=17'h133FF; rom[1357]=17'h133E8; rom[1358]=17'h133D1; rom[1359]=17'h133BA;
        rom[1360]=17'h133A3; rom[1361]=17'h1338C; rom[1362]=17'h13375; rom[1363]=17'h1335D; rom[1364]=17'h13346; rom[1365]=17'h1332F; rom[1366]=17'h13318; rom[1367]=17'h13301;
        rom[1368]=17'h132EA; rom[1369]=17'h132D3; rom[1370]=17'h132BC; rom[1371]=17'h132A5; rom[1372]=17'h1328E; rom[1373]=17'h13277; rom[1374]=17'h13261; rom[1375]=17'h1324A;
        rom[1376]=17'h13233; rom[1377]=17'h1321C; rom[1378]=17'h13205; rom[1379]=17'h131EE; rom[1380]=17'h131D7; rom[1381]=17'h131C0; rom[1382]=17'h131AA; rom[1383]=17'h13193;
        rom[1384]=17'h1317C; rom[1385]=17'h13165; rom[1386]=17'h1314F; rom[1387]=17'h13138; rom[1388]=17'h13121; rom[1389]=17'h1310A; rom[1390]=17'h130F4; rom[1391]=17'h130DD;
        rom[1392]=17'h130C6; rom[1393]=17'h130B0; rom[1394]=17'h13099; rom[1395]=17'h13082; rom[1396]=17'h1306C; rom[1397]=17'h13055; rom[1398]=17'h1303E; rom[1399]=17'h13028;
        rom[1400]=17'h13011; rom[1401]=17'h12FFB; rom[1402]=17'h12FE4; rom[1403]=17'h12FCE; rom[1404]=17'h12FB7; rom[1405]=17'h12FA1; rom[1406]=17'h12F8A; rom[1407]=17'h12F74;
        rom[1408]=17'h12F5D; rom[1409]=17'h12F47; rom[1410]=17'h12F30; rom[1411]=17'h12F1A; rom[1412]=17'h12F03; rom[1413]=17'h12EED; rom[1414]=17'h12ED6; rom[1415]=17'h12EC0;
        rom[1416]=17'h12EAA; rom[1417]=17'h12E93; rom[1418]=17'h12E7D; rom[1419]=17'h12E67; rom[1420]=17'h12E50; rom[1421]=17'h12E3A; rom[1422]=17'h12E24; rom[1423]=17'h12E0D;
        rom[1424]=17'h12DF7; rom[1425]=17'h12DE1; rom[1426]=17'h12DCB; rom[1427]=17'h12DB5; rom[1428]=17'h12D9E; rom[1429]=17'h12D88; rom[1430]=17'h12D72; rom[1431]=17'h12D5C;
        rom[1432]=17'h12D46; rom[1433]=17'h12D2F; rom[1434]=17'h12D19; rom[1435]=17'h12D03; rom[1436]=17'h12CED; rom[1437]=17'h12CD7; rom[1438]=17'h12CC1; rom[1439]=17'h12CAB;
        rom[1440]=17'h12C95; rom[1441]=17'h12C7F; rom[1442]=17'h12C69; rom[1443]=17'h12C53; rom[1444]=17'h12C3D; rom[1445]=17'h12C27; rom[1446]=17'h12C11; rom[1447]=17'h12BFB;
        rom[1448]=17'h12BE5; rom[1449]=17'h12BCF; rom[1450]=17'h12BB9; rom[1451]=17'h12BA3; rom[1452]=17'h12B8D; rom[1453]=17'h12B77; rom[1454]=17'h12B61; rom[1455]=17'h12B4B;
        rom[1456]=17'h12B35; rom[1457]=17'h12B20; rom[1458]=17'h12B0A; rom[1459]=17'h12AF4; rom[1460]=17'h12ADE; rom[1461]=17'h12AC8; rom[1462]=17'h12AB2; rom[1463]=17'h12A9D;
        rom[1464]=17'h12A87; rom[1465]=17'h12A71; rom[1466]=17'h12A5B; rom[1467]=17'h12A46; rom[1468]=17'h12A30; rom[1469]=17'h12A1A; rom[1470]=17'h12A05; rom[1471]=17'h129EF;
        rom[1472]=17'h129D9; rom[1473]=17'h129C4; rom[1474]=17'h129AE; rom[1475]=17'h12998; rom[1476]=17'h12983; rom[1477]=17'h1296D; rom[1478]=17'h12958; rom[1479]=17'h12942;
        rom[1480]=17'h1292C; rom[1481]=17'h12917; rom[1482]=17'h12901; rom[1483]=17'h128EC; rom[1484]=17'h128D6; rom[1485]=17'h128C1; rom[1486]=17'h128AB; rom[1487]=17'h12896;
        rom[1488]=17'h12880; rom[1489]=17'h1286B; rom[1490]=17'h12855; rom[1491]=17'h12840; rom[1492]=17'h1282B; rom[1493]=17'h12815; rom[1494]=17'h12800; rom[1495]=17'h127EA;
        rom[1496]=17'h127D5; rom[1497]=17'h127C0; rom[1498]=17'h127AA; rom[1499]=17'h12795; rom[1500]=17'h12780; rom[1501]=17'h1276A; rom[1502]=17'h12755; rom[1503]=17'h12740;
        rom[1504]=17'h1272A; rom[1505]=17'h12715; rom[1506]=17'h12700; rom[1507]=17'h126EB; rom[1508]=17'h126D5; rom[1509]=17'h126C0; rom[1510]=17'h126AB; rom[1511]=17'h12696;
        rom[1512]=17'h12681; rom[1513]=17'h1266B; rom[1514]=17'h12656; rom[1515]=17'h12641; rom[1516]=17'h1262C; rom[1517]=17'h12617; rom[1518]=17'h12602; rom[1519]=17'h125ED;
        rom[1520]=17'h125D8; rom[1521]=17'h125C3; rom[1522]=17'h125AD; rom[1523]=17'h12598; rom[1524]=17'h12583; rom[1525]=17'h1256E; rom[1526]=17'h12559; rom[1527]=17'h12544;
        rom[1528]=17'h1252F; rom[1529]=17'h1251A; rom[1530]=17'h12505; rom[1531]=17'h124F0; rom[1532]=17'h124DC; rom[1533]=17'h124C7; rom[1534]=17'h124B2; rom[1535]=17'h1249D;
        rom[1536]=17'h12488; rom[1537]=17'h12473; rom[1538]=17'h1245E; rom[1539]=17'h12449; rom[1540]=17'h12434; rom[1541]=17'h12420; rom[1542]=17'h1240B; rom[1543]=17'h123F6;
        rom[1544]=17'h123E1; rom[1545]=17'h123CC; rom[1546]=17'h123B7; rom[1547]=17'h123A3; rom[1548]=17'h1238E; rom[1549]=17'h12379; rom[1550]=17'h12364; rom[1551]=17'h12350;
        rom[1552]=17'h1233B; rom[1553]=17'h12326; rom[1554]=17'h12312; rom[1555]=17'h122FD; rom[1556]=17'h122E8; rom[1557]=17'h122D4; rom[1558]=17'h122BF; rom[1559]=17'h122AA;
        rom[1560]=17'h12296; rom[1561]=17'h12281; rom[1562]=17'h1226D; rom[1563]=17'h12258; rom[1564]=17'h12243; rom[1565]=17'h1222F; rom[1566]=17'h1221A; rom[1567]=17'h12206;
        rom[1568]=17'h121F1; rom[1569]=17'h121DD; rom[1570]=17'h121C8; rom[1571]=17'h121B4; rom[1572]=17'h1219F; rom[1573]=17'h1218B; rom[1574]=17'h12176; rom[1575]=17'h12162;
        rom[1576]=17'h1214D; rom[1577]=17'h12139; rom[1578]=17'h12125; rom[1579]=17'h12110; rom[1580]=17'h120FC; rom[1581]=17'h120E7; rom[1582]=17'h120D3; rom[1583]=17'h120BF;
        rom[1584]=17'h120AA; rom[1585]=17'h12096; rom[1586]=17'h12082; rom[1587]=17'h1206D; rom[1588]=17'h12059; rom[1589]=17'h12045; rom[1590]=17'h12030; rom[1591]=17'h1201C;
        rom[1592]=17'h12008; rom[1593]=17'h11FF4; rom[1594]=17'h11FDF; rom[1595]=17'h11FCB; rom[1596]=17'h11FB7; rom[1597]=17'h11FA3; rom[1598]=17'h11F8F; rom[1599]=17'h11F7A;
        rom[1600]=17'h11F66; rom[1601]=17'h11F52; rom[1602]=17'h11F3E; rom[1603]=17'h11F2A; rom[1604]=17'h11F16; rom[1605]=17'h11F02; rom[1606]=17'h11EED; rom[1607]=17'h11ED9;
        rom[1608]=17'h11EC5; rom[1609]=17'h11EB1; rom[1610]=17'h11E9D; rom[1611]=17'h11E89; rom[1612]=17'h11E75; rom[1613]=17'h11E61; rom[1614]=17'h11E4D; rom[1615]=17'h11E39;
        rom[1616]=17'h11E25; rom[1617]=17'h11E11; rom[1618]=17'h11DFD; rom[1619]=17'h11DE9; rom[1620]=17'h11DD5; rom[1621]=17'h11DC1; rom[1622]=17'h11DAD; rom[1623]=17'h11D99;
        rom[1624]=17'h11D85; rom[1625]=17'h11D71; rom[1626]=17'h11D5E; rom[1627]=17'h11D4A; rom[1628]=17'h11D36; rom[1629]=17'h11D22; rom[1630]=17'h11D0E; rom[1631]=17'h11CFA;
        rom[1632]=17'h11CE7; rom[1633]=17'h11CD3; rom[1634]=17'h11CBF; rom[1635]=17'h11CAB; rom[1636]=17'h11C97; rom[1637]=17'h11C84; rom[1638]=17'h11C70; rom[1639]=17'h11C5C;
        rom[1640]=17'h11C48; rom[1641]=17'h11C35; rom[1642]=17'h11C21; rom[1643]=17'h11C0D; rom[1644]=17'h11BF9; rom[1645]=17'h11BE6; rom[1646]=17'h11BD2; rom[1647]=17'h11BBE;
        rom[1648]=17'h11BAB; rom[1649]=17'h11B97; rom[1650]=17'h11B84; rom[1651]=17'h11B70; rom[1652]=17'h11B5C; rom[1653]=17'h11B49; rom[1654]=17'h11B35; rom[1655]=17'h11B22;
        rom[1656]=17'h11B0E; rom[1657]=17'h11AFA; rom[1658]=17'h11AE7; rom[1659]=17'h11AD3; rom[1660]=17'h11AC0; rom[1661]=17'h11AAC; rom[1662]=17'h11A99; rom[1663]=17'h11A85;
        rom[1664]=17'h11A72; rom[1665]=17'h11A5E; rom[1666]=17'h11A4B; rom[1667]=17'h11A37; rom[1668]=17'h11A24; rom[1669]=17'h11A11; rom[1670]=17'h119FD; rom[1671]=17'h119EA;
        rom[1672]=17'h119D6; rom[1673]=17'h119C3; rom[1674]=17'h119B0; rom[1675]=17'h1199C; rom[1676]=17'h11989; rom[1677]=17'h11976; rom[1678]=17'h11962; rom[1679]=17'h1194F;
        rom[1680]=17'h1193C; rom[1681]=17'h11928; rom[1682]=17'h11915; rom[1683]=17'h11902; rom[1684]=17'h118EE; rom[1685]=17'h118DB; rom[1686]=17'h118C8; rom[1687]=17'h118B5;
        rom[1688]=17'h118A1; rom[1689]=17'h1188E; rom[1690]=17'h1187B; rom[1691]=17'h11868; rom[1692]=17'h11855; rom[1693]=17'h11841; rom[1694]=17'h1182E; rom[1695]=17'h1181B;
        rom[1696]=17'h11808; rom[1697]=17'h117F5; rom[1698]=17'h117E2; rom[1699]=17'h117CF; rom[1700]=17'h117BB; rom[1701]=17'h117A8; rom[1702]=17'h11795; rom[1703]=17'h11782;
        rom[1704]=17'h1176F; rom[1705]=17'h1175C; rom[1706]=17'h11749; rom[1707]=17'h11736; rom[1708]=17'h11723; rom[1709]=17'h11710; rom[1710]=17'h116FD; rom[1711]=17'h116EA;
        rom[1712]=17'h116D7; rom[1713]=17'h116C4; rom[1714]=17'h116B1; rom[1715]=17'h1169E; rom[1716]=17'h1168B; rom[1717]=17'h11678; rom[1718]=17'h11665; rom[1719]=17'h11652;
        rom[1720]=17'h1163F; rom[1721]=17'h1162C; rom[1722]=17'h1161A; rom[1723]=17'h11607; rom[1724]=17'h115F4; rom[1725]=17'h115E1; rom[1726]=17'h115CE; rom[1727]=17'h115BB;
        rom[1728]=17'h115A8; rom[1729]=17'h11596; rom[1730]=17'h11583; rom[1731]=17'h11570; rom[1732]=17'h1155D; rom[1733]=17'h1154B; rom[1734]=17'h11538; rom[1735]=17'h11525;
        rom[1736]=17'h11512; rom[1737]=17'h114FF; rom[1738]=17'h114ED; rom[1739]=17'h114DA; rom[1740]=17'h114C7; rom[1741]=17'h114B5; rom[1742]=17'h114A2; rom[1743]=17'h1148F;
        rom[1744]=17'h1147D; rom[1745]=17'h1146A; rom[1746]=17'h11457; rom[1747]=17'h11445; rom[1748]=17'h11432; rom[1749]=17'h1141F; rom[1750]=17'h1140D; rom[1751]=17'h113FA;
        rom[1752]=17'h113E8; rom[1753]=17'h113D5; rom[1754]=17'h113C2; rom[1755]=17'h113B0; rom[1756]=17'h1139D; rom[1757]=17'h1138B; rom[1758]=17'h11378; rom[1759]=17'h11366;
        rom[1760]=17'h11353; rom[1761]=17'h11341; rom[1762]=17'h1132E; rom[1763]=17'h1131C; rom[1764]=17'h11309; rom[1765]=17'h112F7; rom[1766]=17'h112E4; rom[1767]=17'h112D2;
        rom[1768]=17'h112C0; rom[1769]=17'h112AD; rom[1770]=17'h1129B; rom[1771]=17'h11288; rom[1772]=17'h11276; rom[1773]=17'h11263; rom[1774]=17'h11251; rom[1775]=17'h1123F;
        rom[1776]=17'h1122C; rom[1777]=17'h1121A; rom[1778]=17'h11208; rom[1779]=17'h111F5; rom[1780]=17'h111E3; rom[1781]=17'h111D1; rom[1782]=17'h111BE; rom[1783]=17'h111AC;
        rom[1784]=17'h1119A; rom[1785]=17'h11188; rom[1786]=17'h11175; rom[1787]=17'h11163; rom[1788]=17'h11151; rom[1789]=17'h1113F; rom[1790]=17'h1112C; rom[1791]=17'h1111A;
        rom[1792]=17'h11108; rom[1793]=17'h110F6; rom[1794]=17'h110E4; rom[1795]=17'h110D1; rom[1796]=17'h110BF; rom[1797]=17'h110AD; rom[1798]=17'h1109B; rom[1799]=17'h11089;
        rom[1800]=17'h11077; rom[1801]=17'h11065; rom[1802]=17'h11052; rom[1803]=17'h11040; rom[1804]=17'h1102E; rom[1805]=17'h1101C; rom[1806]=17'h1100A; rom[1807]=17'h10FF8;
        rom[1808]=17'h10FE6; rom[1809]=17'h10FD4; rom[1810]=17'h10FC2; rom[1811]=17'h10FB0; rom[1812]=17'h10F9E; rom[1813]=17'h10F8C; rom[1814]=17'h10F7A; rom[1815]=17'h10F68;
        rom[1816]=17'h10F56; rom[1817]=17'h10F44; rom[1818]=17'h10F32; rom[1819]=17'h10F20; rom[1820]=17'h10F0E; rom[1821]=17'h10EFC; rom[1822]=17'h10EEA; rom[1823]=17'h10ED8;
        rom[1824]=17'h10EC6; rom[1825]=17'h10EB4; rom[1826]=17'h10EA3; rom[1827]=17'h10E91; rom[1828]=17'h10E7F; rom[1829]=17'h10E6D; rom[1830]=17'h10E5B; rom[1831]=17'h10E49;
        rom[1832]=17'h10E37; rom[1833]=17'h10E26; rom[1834]=17'h10E14; rom[1835]=17'h10E02; rom[1836]=17'h10DF0; rom[1837]=17'h10DDE; rom[1838]=17'h10DCD; rom[1839]=17'h10DBB;
        rom[1840]=17'h10DA9; rom[1841]=17'h10D97; rom[1842]=17'h10D86; rom[1843]=17'h10D74; rom[1844]=17'h10D62; rom[1845]=17'h10D51; rom[1846]=17'h10D3F; rom[1847]=17'h10D2D;
        rom[1848]=17'h10D1B; rom[1849]=17'h10D0A; rom[1850]=17'h10CF8; rom[1851]=17'h10CE6; rom[1852]=17'h10CD5; rom[1853]=17'h10CC3; rom[1854]=17'h10CB2; rom[1855]=17'h10CA0;
        rom[1856]=17'h10C8E; rom[1857]=17'h10C7D; rom[1858]=17'h10C6B; rom[1859]=17'h10C59; rom[1860]=17'h10C48; rom[1861]=17'h10C36; rom[1862]=17'h10C25; rom[1863]=17'h10C13;
        rom[1864]=17'h10C02; rom[1865]=17'h10BF0; rom[1866]=17'h10BDF; rom[1867]=17'h10BCD; rom[1868]=17'h10BBC; rom[1869]=17'h10BAA; rom[1870]=17'h10B99; rom[1871]=17'h10B87;
        rom[1872]=17'h10B76; rom[1873]=17'h10B64; rom[1874]=17'h10B53; rom[1875]=17'h10B41; rom[1876]=17'h10B30; rom[1877]=17'h10B1E; rom[1878]=17'h10B0D; rom[1879]=17'h10AFC;
        rom[1880]=17'h10AEA; rom[1881]=17'h10AD9; rom[1882]=17'h10AC7; rom[1883]=17'h10AB6; rom[1884]=17'h10AA5; rom[1885]=17'h10A93; rom[1886]=17'h10A82; rom[1887]=17'h10A71;
        rom[1888]=17'h10A5F; rom[1889]=17'h10A4E; rom[1890]=17'h10A3D; rom[1891]=17'h10A2B; rom[1892]=17'h10A1A; rom[1893]=17'h10A09; rom[1894]=17'h109F8; rom[1895]=17'h109E6;
        rom[1896]=17'h109D5; rom[1897]=17'h109C4; rom[1898]=17'h109B3; rom[1899]=17'h109A1; rom[1900]=17'h10990; rom[1901]=17'h1097F; rom[1902]=17'h1096E; rom[1903]=17'h1095D;
        rom[1904]=17'h1094B; rom[1905]=17'h1093A; rom[1906]=17'h10929; rom[1907]=17'h10918; rom[1908]=17'h10907; rom[1909]=17'h108F6; rom[1910]=17'h108E4; rom[1911]=17'h108D3;
        rom[1912]=17'h108C2; rom[1913]=17'h108B1; rom[1914]=17'h108A0; rom[1915]=17'h1088F; rom[1916]=17'h1087E; rom[1917]=17'h1086D; rom[1918]=17'h1085C; rom[1919]=17'h1084B;
        rom[1920]=17'h1083A; rom[1921]=17'h10829; rom[1922]=17'h10817; rom[1923]=17'h10806; rom[1924]=17'h107F5; rom[1925]=17'h107E4; rom[1926]=17'h107D3; rom[1927]=17'h107C2;
        rom[1928]=17'h107B1; rom[1929]=17'h107A0; rom[1930]=17'h10790; rom[1931]=17'h1077F; rom[1932]=17'h1076E; rom[1933]=17'h1075D; rom[1934]=17'h1074C; rom[1935]=17'h1073B;
        rom[1936]=17'h1072A; rom[1937]=17'h10719; rom[1938]=17'h10708; rom[1939]=17'h106F7; rom[1940]=17'h106E6; rom[1941]=17'h106D5; rom[1942]=17'h106C5; rom[1943]=17'h106B4;
        rom[1944]=17'h106A3; rom[1945]=17'h10692; rom[1946]=17'h10681; rom[1947]=17'h10670; rom[1948]=17'h10660; rom[1949]=17'h1064F; rom[1950]=17'h1063E; rom[1951]=17'h1062D;
        rom[1952]=17'h1061C; rom[1953]=17'h1060C; rom[1954]=17'h105FB; rom[1955]=17'h105EA; rom[1956]=17'h105D9; rom[1957]=17'h105C9; rom[1958]=17'h105B8; rom[1959]=17'h105A7;
        rom[1960]=17'h10597; rom[1961]=17'h10586; rom[1962]=17'h10575; rom[1963]=17'h10564; rom[1964]=17'h10554; rom[1965]=17'h10543; rom[1966]=17'h10532; rom[1967]=17'h10522;
        rom[1968]=17'h10511; rom[1969]=17'h10501; rom[1970]=17'h104F0; rom[1971]=17'h104DF; rom[1972]=17'h104CF; rom[1973]=17'h104BE; rom[1974]=17'h104AD; rom[1975]=17'h1049D;
        rom[1976]=17'h1048C; rom[1977]=17'h1047C; rom[1978]=17'h1046B; rom[1979]=17'h1045B; rom[1980]=17'h1044A; rom[1981]=17'h1043A; rom[1982]=17'h10429; rom[1983]=17'h10419;
        rom[1984]=17'h10408; rom[1985]=17'h103F7; rom[1986]=17'h103E7; rom[1987]=17'h103D7; rom[1988]=17'h103C6; rom[1989]=17'h103B6; rom[1990]=17'h103A5; rom[1991]=17'h10395;
        rom[1992]=17'h10384; rom[1993]=17'h10374; rom[1994]=17'h10363; rom[1995]=17'h10353; rom[1996]=17'h10342; rom[1997]=17'h10332; rom[1998]=17'h10322; rom[1999]=17'h10311;
        rom[2000]=17'h10301; rom[2001]=17'h102F1; rom[2002]=17'h102E0; rom[2003]=17'h102D0; rom[2004]=17'h102BF; rom[2005]=17'h102AF; rom[2006]=17'h1029F; rom[2007]=17'h1028E;
        rom[2008]=17'h1027E; rom[2009]=17'h1026E; rom[2010]=17'h1025E; rom[2011]=17'h1024D; rom[2012]=17'h1023D; rom[2013]=17'h1022D; rom[2014]=17'h1021C; rom[2015]=17'h1020C;
        rom[2016]=17'h101FC; rom[2017]=17'h101EC; rom[2018]=17'h101DB; rom[2019]=17'h101CB; rom[2020]=17'h101BB; rom[2021]=17'h101AB; rom[2022]=17'h1019B; rom[2023]=17'h1018A;
        rom[2024]=17'h1017A; rom[2025]=17'h1016A; rom[2026]=17'h1015A; rom[2027]=17'h1014A; rom[2028]=17'h10139; rom[2029]=17'h10129; rom[2030]=17'h10119; rom[2031]=17'h10109;
        rom[2032]=17'h100F9; rom[2033]=17'h100E9; rom[2034]=17'h100D9; rom[2035]=17'h100C9; rom[2036]=17'h100B9; rom[2037]=17'h100A8; rom[2038]=17'h10098; rom[2039]=17'h10088;
        rom[2040]=17'h10078; rom[2041]=17'h10068; rom[2042]=17'h10058; rom[2043]=17'h10048; rom[2044]=17'h10038; rom[2045]=17'h10028; rom[2046]=17'h10018; rom[2047]=17'h10008;
    end
    always_ff @(posedge clk) begin
        rdata <= rom[addr];
    end
endmodule

module gx_xf_rsq_rom (
    input  logic        clk,
    input  logic [9:0]  addr,
    output logic [16:0] rdata
);
    (* rom_style = "block" *) logic [16:0] rom [0:1023];
    initial begin
        rom[0]=17'h1FFC0; rom[1]=17'h1FF40; rom[2]=17'h1FEC1; rom[3]=17'h1FE42; rom[4]=17'h1FDC4; rom[5]=17'h1FD46; rom[6]=17'h1FCC8; rom[7]=17'h1FC4A;
        rom[8]=17'h1FBCD; rom[9]=17'h1FB51; rom[10]=17'h1FAD4; rom[11]=17'h1FA58; rom[12]=17'h1F9DD; rom[13]=17'h1F961; rom[14]=17'h1F8E7; rom[15]=17'h1F86C;
        rom[16]=17'h1F7F2; rom[17]=17'h1F778; rom[18]=17'h1F6FE; rom[19]=17'h1F685; rom[20]=17'h1F60C; rom[21]=17'h1F594; rom[22]=17'h1F51C; rom[23]=17'h1F4A4;
        rom[24]=17'h1F42C; rom[25]=17'h1F3B5; rom[26]=17'h1F33E; rom[27]=17'h1F2C8; rom[28]=17'h1F252; rom[29]=17'h1F1DC; rom[30]=17'h1F166; rom[31]=17'h1F0F1;
        rom[32]=17'h1F07C; rom[33]=17'h1F008; rom[34]=17'h1EF93; rom[35]=17'h1EF1F; rom[36]=17'h1EEAC; rom[37]=17'h1EE39; rom[38]=17'h1EDC6; rom[39]=17'h1ED53;
        rom[40]=17'h1ECE1; rom[41]=17'h1EC6F; rom[42]=17'h1EBFD; rom[43]=17'h1EB8B; rom[44]=17'h1EB1A; rom[45]=17'h1EAA9; rom[46]=17'h1EA39; rom[47]=17'h1E9C9;
        rom[48]=17'h1E959; rom[49]=17'h1E8E9; rom[50]=17'h1E87A; rom[51]=17'h1E80B; rom[52]=17'h1E79C; rom[53]=17'h1E72E; rom[54]=17'h1E6C0; rom[55]=17'h1E652;
        rom[56]=17'h1E5E4; rom[57]=17'h1E577; rom[58]=17'h1E50A; rom[59]=17'h1E49D; rom[60]=17'h1E431; rom[61]=17'h1E3C5; rom[62]=17'h1E359; rom[63]=17'h1E2EE;
        rom[64]=17'h1E282; rom[65]=17'h1E217; rom[66]=17'h1E1AD; rom[67]=17'h1E142; rom[68]=17'h1E0D8; rom[69]=17'h1E06E; rom[70]=17'h1E004; rom[71]=17'h1DF9B;
        rom[72]=17'h1DF32; rom[73]=17'h1DEC9; rom[74]=17'h1DE61; rom[75]=17'h1DDF8; rom[76]=17'h1DD90; rom[77]=17'h1DD29; rom[78]=17'h1DCC1; rom[79]=17'h1DC5A;
        rom[80]=17'h1DBF3; rom[81]=17'h1DB8C; rom[82]=17'h1DB26; rom[83]=17'h1DAC0; rom[84]=17'h1DA5A; rom[85]=17'h1D9F4; rom[86]=17'h1D98F; rom[87]=17'h1D92A;
        rom[88]=17'h1D8C5; rom[89]=17'h1D860; rom[90]=17'h1D7FC; rom[91]=17'h1D798; rom[92]=17'h1D734; rom[93]=17'h1D6D0; rom[94]=17'h1D66D; rom[95]=17'h1D609;
        rom[96]=17'h1D5A6; rom[97]=17'h1D544; rom[98]=17'h1D4E1; rom[99]=17'h1D47F; rom[100]=17'h1D41D; rom[101]=17'h1D3BC; rom[102]=17'h1D35A; rom[103]=17'h1D2F9;
        rom[104]=17'h1D298; rom[105]=17'h1D237; rom[106]=17'h1D1D7; rom[107]=17'h1D176; rom[108]=17'h1D116; rom[109]=17'h1D0B6; rom[110]=17'h1D057; rom[111]=17'h1CFF7;
        rom[112]=17'h1CF98; rom[113]=17'h1CF39; rom[114]=17'h1CEDB; rom[115]=17'h1CE7C; rom[116]=17'h1CE1E; rom[117]=17'h1CDC0; rom[118]=17'h1CD62; rom[119]=17'h1CD05;
        rom[120]=17'h1CCA7; rom[121]=17'h1CC4A; rom[122]=17'h1CBED; rom[123]=17'h1CB91; rom[124]=17'h1CB34; rom[125]=17'h1CAD8; rom[126]=17'h1CA7C; rom[127]=17'h1CA20;
        rom[128]=17'h1C9C5; rom[129]=17'h1C969; rom[130]=17'h1C90E; rom[131]=17'h1C8B3; rom[132]=17'h1C858; rom[133]=17'h1C7FE; rom[134]=17'h1C7A4; rom[135]=17'h1C749;
        rom[136]=17'h1C6F0; rom[137]=17'h1C696; rom[138]=17'h1C63C; rom[139]=17'h1C5E3; rom[140]=17'h1C58A; rom[141]=17'h1C531; rom[142]=17'h1C4D8; rom[143]=17'h1C480;
        rom[144]=17'h1C428; rom[145]=17'h1C3D0; rom[146]=17'h1C378; rom[147]=17'h1C320; rom[148]=17'h1C2C9; rom[149]=17'h1C271; rom[150]=17'h1C21A; rom[151]=17'h1C1C4;
        rom[152]=17'h1C16D; rom[153]=17'h1C116; rom[154]=17'h1C0C0; rom[155]=17'h1C06A; rom[156]=17'h1C014; rom[157]=17'h1BFBE; rom[158]=17'h1BF69; rom[159]=17'h1BF14;
        rom[160]=17'h1BEBE; rom[161]=17'h1BE6A; rom[162]=17'h1BE15; rom[163]=17'h1BDC0; rom[164]=17'h1BD6C; rom[165]=17'h1BD18; rom[166]=17'h1BCC4; rom[167]=17'h1BC70;
        rom[168]=17'h1BC1C; rom[169]=17'h1BBC9; rom[170]=17'h1BB76; rom[171]=17'h1BB22; rom[172]=17'h1BAD0; rom[173]=17'h1BA7D; rom[174]=17'h1BA2A; rom[175]=17'h1B9D8;
        rom[176]=17'h1B986; rom[177]=17'h1B934; rom[178]=17'h1B8E2; rom[179]=17'h1B890; rom[180]=17'h1B83F; rom[181]=17'h1B7EE; rom[182]=17'h1B79C; rom[183]=17'h1B74C;
        rom[184]=17'h1B6FB; rom[185]=17'h1B6AA; rom[186]=17'h1B65A; rom[187]=17'h1B60A; rom[188]=17'h1B5B9; rom[189]=17'h1B56A; rom[190]=17'h1B51A; rom[191]=17'h1B4CA;
        rom[192]=17'h1B47B; rom[193]=17'h1B42C; rom[194]=17'h1B3DD; rom[195]=17'h1B38E; rom[196]=17'h1B33F; rom[197]=17'h1B2F0; rom[198]=17'h1B2A2; rom[199]=17'h1B254;
        rom[200]=17'h1B206; rom[201]=17'h1B1B8; rom[202]=17'h1B16A; rom[203]=17'h1B11D; rom[204]=17'h1B0CF; rom[205]=17'h1B082; rom[206]=17'h1B035; rom[207]=17'h1AFE8;
        rom[208]=17'h1AF9B; rom[209]=17'h1AF4F; rom[210]=17'h1AF02; rom[211]=17'h1AEB6; rom[212]=17'h1AE6A; rom[213]=17'h1AE1E; rom[214]=17'h1ADD2; rom[215]=17'h1AD86;
        rom[216]=17'h1AD3B; rom[217]=17'h1ACF0; rom[218]=17'h1ACA4; rom[219]=17'h1AC59; rom[220]=17'h1AC0E; rom[221]=17'h1ABC4; rom[222]=17'h1AB79; rom[223]=17'h1AB2F;
        rom[224]=17'h1AAE4; rom[225]=17'h1AA9A; rom[226]=17'h1AA50; rom[227]=17'h1AA07; rom[228]=17'h1A9BD; rom[229]=17'h1A973; rom[230]=17'h1A92A; rom[231]=17'h1A8E1;
        rom[232]=17'h1A898; rom[233]=17'h1A84F; rom[234]=17'h1A806; rom[235]=17'h1A7BD; rom[236]=17'h1A775; rom[237]=17'h1A72D; rom[238]=17'h1A6E4; rom[239]=17'h1A69C;
        rom[240]=17'h1A654; rom[241]=17'h1A60D; rom[242]=17'h1A5C5; rom[243]=17'h1A57E; rom[244]=17'h1A536; rom[245]=17'h1A4EF; rom[246]=17'h1A4A8; rom[247]=17'h1A461;
        rom[248]=17'h1A41A; rom[249]=17'h1A3D4; rom[250]=17'h1A38D; rom[251]=17'h1A347; rom[252]=17'h1A301; rom[253]=17'h1A2BA; rom[254]=17'h1A275; rom[255]=17'h1A22F;
        rom[256]=17'h1A1E9; rom[257]=17'h1A1A3; rom[258]=17'h1A15E; rom[259]=17'h1A119; rom[260]=17'h1A0D4; rom[261]=17'h1A08F; rom[262]=17'h1A04A; rom[263]=17'h1A005;
        rom[264]=17'h19FC0; rom[265]=17'h19F7C; rom[266]=17'h19F38; rom[267]=17'h19EF3; rom[268]=17'h19EAF; rom[269]=17'h19E6B; rom[270]=17'h19E28; rom[271]=17'h19DE4;
        rom[272]=17'h19DA0; rom[273]=17'h19D5D; rom[274]=17'h19D1A; rom[275]=17'h19CD7; rom[276]=17'h19C93; rom[277]=17'h19C51; rom[278]=17'h19C0E; rom[279]=17'h19BCB;
        rom[280]=17'h19B89; rom[281]=17'h19B46; rom[282]=17'h19B04; rom[283]=17'h19AC2; rom[284]=17'h19A80; rom[285]=17'h19A3E; rom[286]=17'h199FC; rom[287]=17'h199BA;
        rom[288]=17'h19979; rom[289]=17'h19937; rom[290]=17'h198F6; rom[291]=17'h198B5; rom[292]=17'h19874; rom[293]=17'h19833; rom[294]=17'h197F2; rom[295]=17'h197B2;
        rom[296]=17'h19771; rom[297]=17'h19730; rom[298]=17'h196F0; rom[299]=17'h196B0; rom[300]=17'h19670; rom[301]=17'h19630; rom[302]=17'h195F0; rom[303]=17'h195B0;
        rom[304]=17'h19571; rom[305]=17'h19531; rom[306]=17'h194F2; rom[307]=17'h194B3; rom[308]=17'h19473; rom[309]=17'h19434; rom[310]=17'h193F5; rom[311]=17'h193B7;
        rom[312]=17'h19378; rom[313]=17'h19339; rom[314]=17'h192FB; rom[315]=17'h192BD; rom[316]=17'h1927E; rom[317]=17'h19240; rom[318]=17'h19202; rom[319]=17'h191C4;
        rom[320]=17'h19186; rom[321]=17'h19149; rom[322]=17'h1910B; rom[323]=17'h190CE; rom[324]=17'h19090; rom[325]=17'h19053; rom[326]=17'h19016; rom[327]=17'h18FD9;
        rom[328]=17'h18F9C; rom[329]=17'h18F5F; rom[330]=17'h18F23; rom[331]=17'h18EE6; rom[332]=17'h18EAA; rom[333]=17'h18E6D; rom[334]=17'h18E31; rom[335]=17'h18DF5;
        rom[336]=17'h18DB9; rom[337]=17'h18D7D; rom[338]=17'h18D41; rom[339]=17'h18D05; rom[340]=17'h18CCA; rom[341]=17'h18C8E; rom[342]=17'h18C53; rom[343]=17'h18C17;
        rom[344]=17'h18BDC; rom[345]=17'h18BA1; rom[346]=17'h18B66; rom[347]=17'h18B2B; rom[348]=17'h18AF0; rom[349]=17'h18AB6; rom[350]=17'h18A7B; rom[351]=17'h18A40;
        rom[352]=17'h18A06; rom[353]=17'h189CC; rom[354]=17'h18992; rom[355]=17'h18958; rom[356]=17'h1891E; rom[357]=17'h188E4; rom[358]=17'h188AA; rom[359]=17'h18870;
        rom[360]=17'h18837; rom[361]=17'h187FD; rom[362]=17'h187C4; rom[363]=17'h1878A; rom[364]=17'h18751; rom[365]=17'h18718; rom[366]=17'h186DF; rom[367]=17'h186A6;
        rom[368]=17'h1866D; rom[369]=17'h18635; rom[370]=17'h185FC; rom[371]=17'h185C4; rom[372]=17'h1858B; rom[373]=17'h18553; rom[374]=17'h1851B; rom[375]=17'h184E2;
        rom[376]=17'h184AA; rom[377]=17'h18472; rom[378]=17'h1843B; rom[379]=17'h18403; rom[380]=17'h183CB; rom[381]=17'h18394; rom[382]=17'h1835C; rom[383]=17'h18325;
        rom[384]=17'h182ED; rom[385]=17'h182B6; rom[386]=17'h1827F; rom[387]=17'h18248; rom[388]=17'h18211; rom[389]=17'h181DA; rom[390]=17'h181A4; rom[391]=17'h1816D;
        rom[392]=17'h18136; rom[393]=17'h18100; rom[394]=17'h180CA; rom[395]=17'h18093; rom[396]=17'h1805D; rom[397]=17'h18027; rom[398]=17'h17FF1; rom[399]=17'h17FBB;
        rom[400]=17'h17F85; rom[401]=17'h17F4F; rom[402]=17'h17F1A; rom[403]=17'h17EE4; rom[404]=17'h17EAF; rom[405]=17'h17E79; rom[406]=17'h17E44; rom[407]=17'h17E0F;
        rom[408]=17'h17DDA; rom[409]=17'h17DA5; rom[410]=17'h17D70; rom[411]=17'h17D3B; rom[412]=17'h17D06; rom[413]=17'h17CD1; rom[414]=17'h17C9D; rom[415]=17'h17C68;
        rom[416]=17'h17C34; rom[417]=17'h17BFF; rom[418]=17'h17BCB; rom[419]=17'h17B97; rom[420]=17'h17B63; rom[421]=17'h17B2F; rom[422]=17'h17AFB; rom[423]=17'h17AC7;
        rom[424]=17'h17A93; rom[425]=17'h17A5F; rom[426]=17'h17A2C; rom[427]=17'h179F8; rom[428]=17'h179C5; rom[429]=17'h17991; rom[430]=17'h1795E; rom[431]=17'h1792B;
        rom[432]=17'h178F8; rom[433]=17'h178C5; rom[434]=17'h17892; rom[435]=17'h1785F; rom[436]=17'h1782C; rom[437]=17'h177F9; rom[438]=17'h177C7; rom[439]=17'h17794;
        rom[440]=17'h17762; rom[441]=17'h1772F; rom[442]=17'h176FD; rom[443]=17'h176CB; rom[444]=17'h17698; rom[445]=17'h17666; rom[446]=17'h17634; rom[447]=17'h17602;
        rom[448]=17'h175D1; rom[449]=17'h1759F; rom[450]=17'h1756D; rom[451]=17'h1753B; rom[452]=17'h1750A; rom[453]=17'h174D8; rom[454]=17'h174A7; rom[455]=17'h17476;
        rom[456]=17'h17444; rom[457]=17'h17413; rom[458]=17'h173E2; rom[459]=17'h173B1; rom[460]=17'h17380; rom[461]=17'h1734F; rom[462]=17'h1731F; rom[463]=17'h172EE;
        rom[464]=17'h172BD; rom[465]=17'h1728D; rom[466]=17'h1725C; rom[467]=17'h1722C; rom[468]=17'h171FC; rom[469]=17'h171CB; rom[470]=17'h1719B; rom[471]=17'h1716B;
        rom[472]=17'h1713B; rom[473]=17'h1710B; rom[474]=17'h170DB; rom[475]=17'h170AB; rom[476]=17'h1707B; rom[477]=17'h1704C; rom[478]=17'h1701C; rom[479]=17'h16FED;
        rom[480]=17'h16FBD; rom[481]=17'h16F8E; rom[482]=17'h16F5E; rom[483]=17'h16F2F; rom[484]=17'h16F00; rom[485]=17'h16ED1; rom[486]=17'h16EA2; rom[487]=17'h16E73;
        rom[488]=17'h16E44; rom[489]=17'h16E15; rom[490]=17'h16DE6; rom[491]=17'h16DB8; rom[492]=17'h16D89; rom[493]=17'h16D5B; rom[494]=17'h16D2C; rom[495]=17'h16CFE;
        rom[496]=17'h16CCF; rom[497]=17'h16CA1; rom[498]=17'h16C73; rom[499]=17'h16C45; rom[500]=17'h16C17; rom[501]=17'h16BE9; rom[502]=17'h16BBB; rom[503]=17'h16B8D;
        rom[504]=17'h16B5F; rom[505]=17'h16B31; rom[506]=17'h16B04; rom[507]=17'h16AD6; rom[508]=17'h16AA9; rom[509]=17'h16A7B; rom[510]=17'h16A4E; rom[511]=17'h16A21;
        rom[512]=17'h169DD; rom[513]=17'h16982; rom[514]=17'h16928; rom[515]=17'h168CF; rom[516]=17'h16875; rom[517]=17'h1681C; rom[518]=17'h167C3; rom[519]=17'h1676A;
        rom[520]=17'h16712; rom[521]=17'h166BA; rom[522]=17'h16662; rom[523]=17'h1660A; rom[524]=17'h165B3; rom[525]=17'h1655C; rom[526]=17'h16505; rom[527]=17'h164AE;
        rom[528]=17'h16458; rom[529]=17'h16401; rom[530]=17'h163AC; rom[531]=17'h16356; rom[532]=17'h16300; rom[533]=17'h162AB; rom[534]=17'h16256; rom[535]=17'h16201;
        rom[536]=17'h161AD; rom[537]=17'h16159; rom[538]=17'h16105; rom[539]=17'h160B1; rom[540]=17'h1605D; rom[541]=17'h1600A; rom[542]=17'h15FB7; rom[543]=17'h15F64;
        rom[544]=17'h15F11; rom[545]=17'h15EBF; rom[546]=17'h15E6D; rom[547]=17'h15E1B; rom[548]=17'h15DC9; rom[549]=17'h15D78; rom[550]=17'h15D26; rom[551]=17'h15CD5;
        rom[552]=17'h15C84; rom[553]=17'h15C34; rom[554]=17'h15BE3; rom[555]=17'h15B93; rom[556]=17'h15B43; rom[557]=17'h15AF3; rom[558]=17'h15AA4; rom[559]=17'h15A54;
        rom[560]=17'h15A05; rom[561]=17'h159B6; rom[562]=17'h15968; rom[563]=17'h15919; rom[564]=17'h158CB; rom[565]=17'h1587D; rom[566]=17'h1582F; rom[567]=17'h157E1;
        rom[568]=17'h15794; rom[569]=17'h15747; rom[570]=17'h156FA; rom[571]=17'h156AD; rom[572]=17'h15660; rom[573]=17'h15614; rom[574]=17'h155C7; rom[575]=17'h1557B;
        rom[576]=17'h1552F; rom[577]=17'h154E4; rom[578]=17'h15498; rom[579]=17'h1544D; rom[580]=17'h15402; rom[581]=17'h153B7; rom[582]=17'h1536C; rom[583]=17'h15322;
        rom[584]=17'h152D8; rom[585]=17'h1528E; rom[586]=17'h15244; rom[587]=17'h151FA; rom[588]=17'h151B0; rom[589]=17'h15167; rom[590]=17'h1511E; rom[591]=17'h150D5;
        rom[592]=17'h1508C; rom[593]=17'h15043; rom[594]=17'h14FFB; rom[595]=17'h14FB3; rom[596]=17'h14F6B; rom[597]=17'h14F23; rom[598]=17'h14EDB; rom[599]=17'h14E94;
        rom[600]=17'h14E4C; rom[601]=17'h14E05; rom[602]=17'h14DBE; rom[603]=17'h14D77; rom[604]=17'h14D31; rom[605]=17'h14CEA; rom[606]=17'h14CA4; rom[607]=17'h14C5E;
        rom[608]=17'h14C18; rom[609]=17'h14BD2; rom[610]=17'h14B8C; rom[611]=17'h14B47; rom[612]=17'h14B02; rom[613]=17'h14ABD; rom[614]=17'h14A78; rom[615]=17'h14A33;
        rom[616]=17'h149EE; rom[617]=17'h149AA; rom[618]=17'h14966; rom[619]=17'h14922; rom[620]=17'h148DE; rom[621]=17'h1489A; rom[622]=17'h14856; rom[623]=17'h14813;
        rom[624]=17'h147D0; rom[625]=17'h1478D; rom[626]=17'h1474A; rom[627]=17'h14707; rom[628]=17'h146C4; rom[629]=17'h14682; rom[630]=17'h1463F; rom[631]=17'h145FD;
        rom[632]=17'h145BB; rom[633]=17'h14579; rom[634]=17'h14538; rom[635]=17'h144F6; rom[636]=17'h144B5; rom[637]=17'h14474; rom[638]=17'h14433; rom[639]=17'h143F2;
        rom[640]=17'h143B1; rom[641]=17'h14370; rom[642]=17'h14330; rom[643]=17'h142EF; rom[644]=17'h142AF; rom[645]=17'h1426F; rom[646]=17'h1422F; rom[647]=17'h141F0;
        rom[648]=17'h141B0; rom[649]=17'h14171; rom[650]=17'h14131; rom[651]=17'h140F2; rom[652]=17'h140B3; rom[653]=17'h14074; rom[654]=17'h14036; rom[655]=17'h13FF7;
        rom[656]=17'h13FB9; rom[657]=17'h13F7B; rom[658]=17'h13F3C; rom[659]=17'h13EFE; rom[660]=17'h13EC1; rom[661]=17'h13E83; rom[662]=17'h13E45; rom[663]=17'h13E08;
        rom[664]=17'h13DCB; rom[665]=17'h13D8E; rom[666]=17'h13D51; rom[667]=17'h13D14; rom[668]=17'h13CD7; rom[669]=17'h13C9A; rom[670]=17'h13C5E; rom[671]=17'h13C22;
        rom[672]=17'h13BE5; rom[673]=17'h13BA9; rom[674]=17'h13B6D; rom[675]=17'h13B32; rom[676]=17'h13AF6; rom[677]=17'h13ABA; rom[678]=17'h13A7F; rom[679]=17'h13A44;
        rom[680]=17'h13A09; rom[681]=17'h139CE; rom[682]=17'h13993; rom[683]=17'h13958; rom[684]=17'h1391D; rom[685]=17'h138E3; rom[686]=17'h138A8; rom[687]=17'h1386E;
        rom[688]=17'h13834; rom[689]=17'h137FA; rom[690]=17'h137C0; rom[691]=17'h13787; rom[692]=17'h1374D; rom[693]=17'h13713; rom[694]=17'h136DA; rom[695]=17'h136A1;
        rom[696]=17'h13668; rom[697]=17'h1362F; rom[698]=17'h135F6; rom[699]=17'h135BD; rom[700]=17'h13585; rom[701]=17'h1354C; rom[702]=17'h13514; rom[703]=17'h134DB;
        rom[704]=17'h134A3; rom[705]=17'h1346B; rom[706]=17'h13433; rom[707]=17'h133FC; rom[708]=17'h133C4; rom[709]=17'h1338C; rom[710]=17'h13355; rom[711]=17'h1331E;
        rom[712]=17'h132E7; rom[713]=17'h132AF; rom[714]=17'h13278; rom[715]=17'h13242; rom[716]=17'h1320B; rom[717]=17'h131D4; rom[718]=17'h1319E; rom[719]=17'h13167;
        rom[720]=17'h13131; rom[721]=17'h130FB; rom[722]=17'h130C5; rom[723]=17'h1308F; rom[724]=17'h13059; rom[725]=17'h13023; rom[726]=17'h12FEE; rom[727]=17'h12FB8;
        rom[728]=17'h12F83; rom[729]=17'h12F4E; rom[730]=17'h12F19; rom[731]=17'h12EE3; rom[732]=17'h12EAF; rom[733]=17'h12E7A; rom[734]=17'h12E45; rom[735]=17'h12E10;
        rom[736]=17'h12DDC; rom[737]=17'h12DA7; rom[738]=17'h12D73; rom[739]=17'h12D3F; rom[740]=17'h12D0B; rom[741]=17'h12CD7; rom[742]=17'h12CA3; rom[743]=17'h12C6F;
        rom[744]=17'h12C3C; rom[745]=17'h12C08; rom[746]=17'h12BD4; rom[747]=17'h12BA1; rom[748]=17'h12B6E; rom[749]=17'h12B3B; rom[750]=17'h12B08; rom[751]=17'h12AD5;
        rom[752]=17'h12AA2; rom[753]=17'h12A6F; rom[754]=17'h12A3C; rom[755]=17'h12A0A; rom[756]=17'h129D7; rom[757]=17'h129A5; rom[758]=17'h12973; rom[759]=17'h12941;
        rom[760]=17'h1290F; rom[761]=17'h128DD; rom[762]=17'h128AB; rom[763]=17'h12879; rom[764]=17'h12847; rom[765]=17'h12816; rom[766]=17'h127E4; rom[767]=17'h127B3;
        rom[768]=17'h12782; rom[769]=17'h12751; rom[770]=17'h12720; rom[771]=17'h126EF; rom[772]=17'h126BE; rom[773]=17'h1268D; rom[774]=17'h1265C; rom[775]=17'h1262C;
        rom[776]=17'h125FB; rom[777]=17'h125CB; rom[778]=17'h1259A; rom[779]=17'h1256A; rom[780]=17'h1253A; rom[781]=17'h1250A; rom[782]=17'h124DA; rom[783]=17'h124AA;
        rom[784]=17'h1247A; rom[785]=17'h1244B; rom[786]=17'h1241B; rom[787]=17'h123EC; rom[788]=17'h123BC; rom[789]=17'h1238D; rom[790]=17'h1235E; rom[791]=17'h1232F;
        rom[792]=17'h12300; rom[793]=17'h122D1; rom[794]=17'h122A2; rom[795]=17'h12273; rom[796]=17'h12244; rom[797]=17'h12216; rom[798]=17'h121E7; rom[799]=17'h121B9;
        rom[800]=17'h1218A; rom[801]=17'h1215C; rom[802]=17'h1212E; rom[803]=17'h12100; rom[804]=17'h120D2; rom[805]=17'h120A4; rom[806]=17'h12076; rom[807]=17'h12048;
        rom[808]=17'h1201B; rom[809]=17'h11FED; rom[810]=17'h11FC0; rom[811]=17'h11F92; rom[812]=17'h11F65; rom[813]=17'h11F38; rom[814]=17'h11F0B; rom[815]=17'h11EDE;
        rom[816]=17'h11EB1; rom[817]=17'h11E84; rom[818]=17'h11E57; rom[819]=17'h11E2A; rom[820]=17'h11DFD; rom[821]=17'h11DD1; rom[822]=17'h11DA4; rom[823]=17'h11D78;
        rom[824]=17'h11D4C; rom[825]=17'h11D1F; rom[826]=17'h11CF3; rom[827]=17'h11CC7; rom[828]=17'h11C9B; rom[829]=17'h11C6F; rom[830]=17'h11C43; rom[831]=17'h11C18;
        rom[832]=17'h11BEC; rom[833]=17'h11BC0; rom[834]=17'h11B95; rom[835]=17'h11B69; rom[836]=17'h11B3E; rom[837]=17'h11B13; rom[838]=17'h11AE7; rom[839]=17'h11ABC;
        rom[840]=17'h11A91; rom[841]=17'h11A66; rom[842]=17'h11A3B; rom[843]=17'h11A10; rom[844]=17'h119E6; rom[845]=17'h119BB; rom[846]=17'h11990; rom[847]=17'h11966;
        rom[848]=17'h1193B; rom[849]=17'h11911; rom[850]=17'h118E7; rom[851]=17'h118BC; rom[852]=17'h11892; rom[853]=17'h11868; rom[854]=17'h1183E; rom[855]=17'h11814;
        rom[856]=17'h117EA; rom[857]=17'h117C0; rom[858]=17'h11797; rom[859]=17'h1176D; rom[860]=17'h11744; rom[861]=17'h1171A; rom[862]=17'h116F1; rom[863]=17'h116C7;
        rom[864]=17'h1169E; rom[865]=17'h11675; rom[866]=17'h1164C; rom[867]=17'h11622; rom[868]=17'h115F9; rom[869]=17'h115D1; rom[870]=17'h115A8; rom[871]=17'h1157F;
        rom[872]=17'h11556; rom[873]=17'h1152E; rom[874]=17'h11505; rom[875]=17'h114DC; rom[876]=17'h114B4; rom[877]=17'h1148C; rom[878]=17'h11463; rom[879]=17'h1143B;
        rom[880]=17'h11413; rom[881]=17'h113EB; rom[882]=17'h113C3; rom[883]=17'h1139B; rom[884]=17'h11373; rom[885]=17'h1134B; rom[886]=17'h11323; rom[887]=17'h112FC;
        rom[888]=17'h112D4; rom[889]=17'h112AC; rom[890]=17'h11285; rom[891]=17'h1125E; rom[892]=17'h11236; rom[893]=17'h1120F; rom[894]=17'h111E8; rom[895]=17'h111C0;
        rom[896]=17'h11199; rom[897]=17'h11172; rom[898]=17'h1114B; rom[899]=17'h11124; rom[900]=17'h110FE; rom[901]=17'h110D7; rom[902]=17'h110B0; rom[903]=17'h1108A;
        rom[904]=17'h11063; rom[905]=17'h1103C; rom[906]=17'h11016; rom[907]=17'h10FF0; rom[908]=17'h10FC9; rom[909]=17'h10FA3; rom[910]=17'h10F7D; rom[911]=17'h10F57;
        rom[912]=17'h10F31; rom[913]=17'h10F0B; rom[914]=17'h10EE5; rom[915]=17'h10EBF; rom[916]=17'h10E99; rom[917]=17'h10E73; rom[918]=17'h10E4D; rom[919]=17'h10E28;
        rom[920]=17'h10E02; rom[921]=17'h10DDD; rom[922]=17'h10DB7; rom[923]=17'h10D92; rom[924]=17'h10D6D; rom[925]=17'h10D47; rom[926]=17'h10D22; rom[927]=17'h10CFD;
        rom[928]=17'h10CD8; rom[929]=17'h10CB3; rom[930]=17'h10C8E; rom[931]=17'h10C69; rom[932]=17'h10C44; rom[933]=17'h10C1F; rom[934]=17'h10BFB; rom[935]=17'h10BD6;
        rom[936]=17'h10BB1; rom[937]=17'h10B8D; rom[938]=17'h10B68; rom[939]=17'h10B44; rom[940]=17'h10B1F; rom[941]=17'h10AFB; rom[942]=17'h10AD7; rom[943]=17'h10AB3;
        rom[944]=17'h10A8E; rom[945]=17'h10A6A; rom[946]=17'h10A46; rom[947]=17'h10A22; rom[948]=17'h109FE; rom[949]=17'h109DB; rom[950]=17'h109B7; rom[951]=17'h10993;
        rom[952]=17'h1096F; rom[953]=17'h1094C; rom[954]=17'h10928; rom[955]=17'h10904; rom[956]=17'h108E1; rom[957]=17'h108BE; rom[958]=17'h1089A; rom[959]=17'h10877;
        rom[960]=17'h10854; rom[961]=17'h10830; rom[962]=17'h1080D; rom[963]=17'h107EA; rom[964]=17'h107C7; rom[965]=17'h107A4; rom[966]=17'h10781; rom[967]=17'h1075E;
        rom[968]=17'h1073C; rom[969]=17'h10719; rom[970]=17'h106F6; rom[971]=17'h106D3; rom[972]=17'h106B1; rom[973]=17'h1068E; rom[974]=17'h1066C; rom[975]=17'h10649;
        rom[976]=17'h10627; rom[977]=17'h10605; rom[978]=17'h105E2; rom[979]=17'h105C0; rom[980]=17'h1059E; rom[981]=17'h1057C; rom[982]=17'h1055A; rom[983]=17'h10538;
        rom[984]=17'h10516; rom[985]=17'h104F4; rom[986]=17'h104D2; rom[987]=17'h104B0; rom[988]=17'h1048E; rom[989]=17'h1046D; rom[990]=17'h1044B; rom[991]=17'h10429;
        rom[992]=17'h10408; rom[993]=17'h103E6; rom[994]=17'h103C5; rom[995]=17'h103A3; rom[996]=17'h10382; rom[997]=17'h10361; rom[998]=17'h10340; rom[999]=17'h1031E;
        rom[1000]=17'h102FD; rom[1001]=17'h102DC; rom[1002]=17'h102BB; rom[1003]=17'h1029A; rom[1004]=17'h10279; rom[1005]=17'h10258; rom[1006]=17'h10237; rom[1007]=17'h10216;
        rom[1008]=17'h101F6; rom[1009]=17'h101D5; rom[1010]=17'h101B4; rom[1011]=17'h10194; rom[1012]=17'h10173; rom[1013]=17'h10153; rom[1014]=17'h10132; rom[1015]=17'h10112;
        rom[1016]=17'h100F1; rom[1017]=17'h100D1; rom[1018]=17'h100B1; rom[1019]=17'h10090; rom[1020]=17'h10070; rom[1021]=17'h10050; rom[1022]=17'h10030; rom[1023]=17'h10010;
    end
    always_ff @(posedge clk) begin
        rdata <= rom[addr];
    end
endmodule
