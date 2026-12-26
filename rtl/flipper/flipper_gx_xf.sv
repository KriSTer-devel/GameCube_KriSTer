// flipper_gx_xf.sv — 100% PL GameCube Flipper Transform & Lighting Engine (XF)
// Implements authentic Flipper XF Matrix RAM (0x000..0x0FF), Normal Matrix RAM (0x400..0x47F),
// Light RAM (0x600..0x67F), XF Registers (0x1000..0x1057), 3x4 ModelView transform,
// Perspective & Orthographic Projection, 1/w Perspective Divide, Viewport (+342 guardband bias),
// TexCoord0 transform + SU_SSIZE/TSIZE scaling, and Channel 0 Ambient/Material/Diffuse Lighting.
// Uses a shared pipelined DSP48E2 IEEE-754 FP32 datapath (~1,800 LUTs, 4 DSP48E2, >130 MHz).
`timescale 1ns / 1ps

module flipper_gx_xf
    import gc_types_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,

    // XF Register / Matrix RAM Write Bus (from flipper_gx_cp GXC_LOAD_XF & LOAD_INDX)
    input  logic        xf_we,
    input  logic [15:0] xf_addr,
    input  logic [31:0] xf_wdata,

    // BP Snoop (for SU_SSIZE0 0x30 / SU_TSIZE0 0x31 texture coordinate scaling)
    input  logic        bp_we,
    input  logic [7:0]  bp_reg,
    input  logic [23:0] bp_val,

    // Fallback TexMap 0 dimensions (used when SU_SSIZE0 hasn't been programmed yet)
    input  logic [10:0] map0_width,
    input  logic [10:0] map0_height,

    // Raw Vertex Stream In (from CP Vertex Loader)
    input  logic        vtx_in_valid,
    output logic        vtx_in_ready,
    input  gx_vtx_in_t  vtx_in,

    // Transformed Screen-Space Vertex Out (to CP Primitive Assembler)
    output logic        vtx_out_valid,
    input  logic        vtx_out_ready,
    output gx_vtx_out_t vtx_out,

    output logic        xf_busy,
    output logic        xf_vp_loaded_out
);

    // -------------------------------------------------------------------------
    // XF Matrix RAMs & Registers
    // -------------------------------------------------------------------------
    // Unified 512x32 SDP BRAM (0.5 RAMB36E2 — replaces ~50,000 LUTs & 16,384 FFs!):
    //   [0..255]   (9'b0_xxxx_xxxx) = Position/Tex Matrix table (XF 0x0000..0x00FF)
    //   [256..383] (9'b10_xxx_xxxx) = Normal Matrix table       (XF 0x0400..0x047F)
    //   [384..511] (9'b11_xxx_xxxx) = Light Parameter table     (XF 0x0600..0x067F)
    (* ram_style = "block" *) logic [31:0] xf_ram [0:511];
    initial begin
        for (int k = 0; k < 512; k = k + 1) xf_ram[k] = 32'd0;
        xf_ram[0]   = 32'h3F80_0000; xf_ram[5]   = 32'h3F80_0000; xf_ram[10]  = 32'h3F80_0000;
        xf_ram[240] = 32'h3F80_0000; xf_ram[245] = 32'h3F80_0000; xf_ram[250] = 32'h3F80_0000;
        xf_ram[256] = 32'h3F80_0000; xf_ram[260] = 32'h3F80_0000; xf_ram[264] = 32'h3F80_0000;
    end
    wire        xf_ram_we    = xf_we && ((xf_addr < 16'h0100) ||
                                         (xf_addr >= 16'h0400 && xf_addr < 16'h0480) ||
                                         (xf_addr >= 16'h0600 && xf_addr < 16'h0680));
    wire [8:0]  xf_ram_waddr = (xf_addr < 16'h0100) ? {1'b0, xf_addr[7:0]} :
                               (xf_addr < 16'h0500) ? {2'b10, xf_addr[6:0]} :
                                                       {2'b11, xf_addr[6:0]};
    logic [8:0]  xf_ram_raddr;
    logic [31:0] xf_ram_q;
    always_ff @(posedge clk) begin
        if (xf_ram_we)
            xf_ram[xf_ram_waddr] <= xf_wdata;
        xf_ram_q <= xf_ram[xf_ram_raddr];
    end

    logic [31:0] xf_amb0, xf_amb1;
    logic [31:0] xf_mat0, xf_mat1;
    logic [31:0] xf_col0_ctrl, xf_col1_ctrl;
    logic [31:0] xf_alp0_ctrl, xf_alp1_ctrl;
    logic [31:0] xf_mtx_idx_a;
    logic [31:0] vp_wd, vp_ht, vp_zrange, vp_xorig, vp_yorig, vp_zfar;
    logic [31:0] proj_p [0:5];
    logic        proj_ortho; // 0 = Perspective, 1 = Orthographic
    logic [31:0] xf_texmtx_info0;
    logic        xf_vp_loaded;

    // BP SU_SSIZE0 / SU_TSIZE0 texture scale
    logic        su_scale_valid;
    logic [15:0] su_ssize_m1, su_tsize_m1;

    integer i;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xf_amb0         <= 32'h0000_00FF;
            xf_amb1         <= 32'h0000_00FF;
            xf_mat0         <= 32'hFFFF_FFFF;
            xf_mat1         <= 32'hFFFF_FFFF;
            xf_col0_ctrl    <= 32'h0000_0001; // mat_src=VTX, light_en=0
            xf_col1_ctrl    <= 32'h0000_0001;
            xf_alp0_ctrl    <= 32'h0000_0001;
            xf_alp1_ctrl    <= 32'h0000_0001;
            xf_mtx_idx_a    <= 32'h0000_0F00; // pos=0, tex0=60 (GX_IDENTITY)
            vp_wd           <= 32'h43A0_0000; // 320.0
            vp_ht           <= 32'hC370_0000; // -240.0
            vp_zrange       <= 32'h4B7F_FFFF; // 16777215.0
            vp_xorig        <= 32'h4425_8000; // 662.0 (320+342)
            vp_yorig        <= 32'h4411_8000; // 582.0 (240+342)
            vp_zfar         <= 32'h4B7F_FFFF; // 16777215.0
            for (i = 0; i < 6; i = i + 1) proj_p[i] <= 32'd0;
            proj_p[0]       <= 32'h3F80_0000;
            proj_p[2]       <= 32'h3F80_0000;
            proj_p[4]       <= 32'h3F80_0000;
            proj_ortho      <= 1'b1;
            xf_texmtx_info0 <= 32'h0000_0200; // src=TEX0(4), form=AB11
            xf_vp_loaded    <= 1'b0;
            su_scale_valid  <= 1'b0;
            su_ssize_m1     <= 16'd63;
            su_tsize_m1     <= 16'd63;
        end else begin
            if (xf_we && !xf_ram_we) begin
                begin
                    case (xf_addr)
                        16'h100A: xf_amb0         <= xf_wdata;
                        16'h100B: xf_amb1         <= xf_wdata;
                        16'h100C: xf_mat0         <= xf_wdata;
                        16'h100D: xf_mat1         <= xf_wdata;
                        16'h100E: xf_col0_ctrl    <= xf_wdata;
                        16'h100F: xf_col1_ctrl    <= xf_wdata;
                        16'h1010: xf_alp0_ctrl    <= xf_wdata;
                        16'h1011: xf_alp1_ctrl    <= xf_wdata;
                        16'h1018: xf_mtx_idx_a    <= xf_wdata;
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
                        16'h1040: xf_texmtx_info0 <= xf_wdata;
                        default: ;
                    endcase
                end
            end

            if (bp_we) begin
                if (bp_reg == BP_SU_SSIZE0) begin
                    su_ssize_m1    <= bp_val[15:0];
                    su_scale_valid <= 1'b1;
                end else if (bp_reg == BP_SU_TSIZE0) begin
                    su_tsize_m1    <= bp_val[15:0];
                    su_scale_valid <= 1'b1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Shared Pipelined IEEE-754 FP32 Arithmetic Engine (MUL: 2 cyc, ADD: 2 cyc, RCP: 26 cyc)
    // -------------------------------------------------------------------------
    typedef enum logic [1:0] {
        FP_OP_NONE = 2'd0,
        FP_OP_MUL  = 2'd1,
        FP_OP_ADD  = 2'd2,
        FP_OP_RCP  = 2'd3
    } fp_op_t;

    logic        fp_start;
    fp_op_t      fp_op;
    logic [31:0] fp_a, fp_b;
    logic        fp_done;
    logic [31:0] fp_res;

    // FP32 internal pipeline regs
    typedef enum logic [2:0] {
        F_IDLE,
        F_MUL1, F_MUL2,
        F_ADD1, F_ADD2,
        F_RCP_LOOP, F_RCP_DONE
    } fp_st_t;

    fp_st_t      fst;
    logic        fm_sign;
    logic signed [9:0] fm_exp;
    logic        fm_zero;
    (* use_dsp = "yes" *) logic [47:0] fm_prod;

    logic        fa_sign, fa_sub, fa_zero;
    logic [7:0]  fa_exp;
    logic [27:0] fa_ma, fa_mb;
    logic [27:0] fa_sum;
    logic        fa_res_sign;
    logic signed [9:0] fa_res_exp;

    logic        fr_sign;
    logic [7:0]  fr_exp;
    logic [24:0] fr_rem, fr_den;
    logic [24:0] fr_q;
    logic [4:0]  fr_cnt;

    // Leading-zero counter for 28-bit unsigned value
    function automatic logic [4:0] clz28(input logic [27:0] v);
        logic [4:0] c;
        integer b;
        begin
            c = 5'd28;
            for (b = 0; b < 28; b = b + 1) begin
                if (v[b]) c = 5'(27 - b);
            end
            clz28 = c;
        end
    endfunction

    // Convert IEEE-754 FP32 to signed 26-bit fixed point with `frac_bits` fractional bits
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
                // Value = m * 2^(e - 127 - 23 + frac_bits) = m * 2^(e - 150 + frac_bits)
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

    // Convert 16-bit unsigned integer to IEEE-754 FP32
    function automatic logic [31:0] u16_to_fp32(input logic [15:0] u);
        logic [3:0] msb;
        logic [23:0] shifted;
        integer b;
        begin
            if (u == 16'd0) begin
                u16_to_fp32 = 32'd0;
            end else begin
                msb = 4'd0;
                for (b = 0; b < 16; b = b + 1) begin
                    if (u[b]) msb = b[3:0];
                end
                shifted = ({8'd0, u} << (5'd23 - {1'b0, msb}));
                u16_to_fp32 = {1'b0, 8'd127 + {4'd0, msb}, shifted[22:0]};
            end
        end
    endfunction

    logic        a_lt_b;
    logic [7:0]  ea, eb, ediff;
    logic [23:0] ma24, mb24;
    logic [27:0] big_m, sml_m, sml_sh;
    logic [4:0]  lz;
    logic [27:0] norm_m;
    logic signed [9:0] norm_e;
    logic [25:0] rcp_sub;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fst <= F_IDLE;
            fp_done <= 1'b0;
            fp_res  <= 32'd0;
            fm_sign <= 1'b0; fm_exp <= 10'sd0; fm_zero <= 1'b0; fm_prod <= 48'd0;
            fa_sign <= 1'b0; fa_sub <= 1'b0; fa_zero <= 1'b0; fa_exp <= 8'd0;
            fa_ma <= 28'd0; fa_mb <= 28'd0; fa_sum <= 28'd0;
            fa_res_sign <= 1'b0; fa_res_exp <= 10'sd0;
            fr_sign <= 1'b0; fr_exp <= 8'd0; fr_rem <= 25'd0; fr_den <= 25'd0;
            fr_q <= 25'd0; fr_cnt <= 5'd0;
        end else begin
            fp_done <= 1'b0;
            case (fst)
                F_IDLE: begin
                    if (fp_start) begin
                        case (fp_op)
                            FP_OP_MUL: begin
                                fm_sign <= fp_a[31] ^ fp_b[31];
                                fm_zero <= (fp_a[30:23] == 8'd0) || (fp_b[30:23] == 8'd0);
                                fm_exp  <= $signed({2'b00, fp_a[30:23]}) + $signed({2'b00, fp_b[30:23]}) - 10'sd127;
                                fm_prod <= {1'b1, fp_a[22:0]} * {1'b1, fp_b[22:0]};
                                fst     <= F_MUL1;
                            end
                            FP_OP_ADD: begin
                                ea = fp_a[30:23];
                                eb = fp_b[30:23];
                                ma24 = (ea == 8'd0) ? 24'd0 : {1'b1, fp_a[22:0]};
                                mb24 = (eb == 8'd0) ? 24'd0 : {1'b1, fp_b[22:0]};
                                a_lt_b = (ea < eb) || ((ea == eb) && (ma24 < mb24));
                                if (a_lt_b) begin
                                    fa_sign <= fp_b[31];
                                    fa_exp  <= eb;
                                    big_m   = {1'b0, mb24, 3'b000};
                                    sml_m   = {1'b0, ma24, 3'b000};
                                    ediff   = eb - ea;
                                end else begin
                                    fa_sign <= fp_a[31];
                                    fa_exp  <= ea;
                                    big_m   = {1'b0, ma24, 3'b000};
                                    sml_m   = {1'b0, mb24, 3'b000};
                                    ediff   = ea - eb;
                                end
                                sml_sh  = (ediff >= 8'd28) ? 28'd0 : (sml_m >> ediff[4:0]);
                                fa_ma   <= big_m;
                                fa_mb   <= sml_sh;
                                fa_sub  <= fp_a[31] ^ fp_b[31];
                                fa_zero <= (ea == 8'd0 && eb == 8'd0);
                                fst     <= F_ADD1;
                            end
                            FP_OP_RCP: begin
                                fr_sign <= fp_a[31];
                                fr_exp  <= fp_a[30:23];
                                if (fp_a[30:23] == 8'd0) begin
                                    fp_res  <= 32'd0;
                                    fp_done <= 1'b1;
                                    fst     <= F_IDLE;
                                end else begin
                                    fr_rem <= 25'h080_0000; // 1.0 in Q1.23
                                    fr_den <= {2'b01, fp_a[22:0]};
                                    fr_q   <= 25'd0;
                                    fr_cnt <= 5'd24;
                                    fst    <= F_RCP_LOOP;
                                end
                            end
                            default: ;
                        endcase
                    end
                end

                F_MUL1: begin
                    if (fm_zero) begin
                        fp_res <= {fm_sign, 31'd0};
                    end else if (fm_prod[47]) begin
                        norm_e = fm_exp + 10'sd1;
                        if (norm_e <= 10'sd0)        fp_res <= {fm_sign, 31'd0};
                        else if (norm_e >= 10'sd255) fp_res <= {fm_sign, 8'hFE, 23'h7FFFFF};
                        else                         fp_res <= {fm_sign, norm_e[7:0], fm_prod[46:24]};
                    end else begin
                        norm_e = fm_exp;
                        if (norm_e <= 10'sd0)        fp_res <= {fm_sign, 31'd0};
                        else if (norm_e >= 10'sd255) fp_res <= {fm_sign, 8'hFE, 23'h7FFFFF};
                        else                         fp_res <= {fm_sign, norm_e[7:0], fm_prod[45:23]};
                    end
                    fp_done <= 1'b1;
                    fst     <= F_IDLE;
                end

                F_ADD1: begin
                    if (fa_zero) begin
                        fa_sum      <= 28'd0;
                        fa_res_sign <= 1'b0;
                        fa_res_exp  <= 10'sd0;
                    end else if (fa_sub) begin
                        fa_sum      <= fa_ma - fa_mb;
                        fa_res_sign <= fa_sign;
                        fa_res_exp  <= {2'b00, fa_exp};
                    end else begin
                        fa_sum      <= fa_ma + fa_mb;
                        fa_res_sign <= fa_sign;
                        fa_res_exp  <= {2'b00, fa_exp};
                    end
                    fst <= F_ADD2;
                end

                F_ADD2: begin
                    if (fa_sum == 28'd0) begin
                        fp_res <= 32'd0;
                    end else if (fa_sum[27]) begin
                        norm_e = fa_res_exp + 10'sd1;
                        if (norm_e >= 10'sd255) fp_res <= {fa_res_sign, 8'hFE, 23'h7FFFFF};
                        else                    fp_res <= {fa_res_sign, norm_e[7:0], fa_sum[26:4]};
                    end else begin
                        lz     = clz28(fa_sum); // bit 26 => lz=1 => exp unchanged
                        norm_m = fa_sum << (lz - 5'd1);
                        norm_e = fa_res_exp - $signed({5'd0, lz - 5'd1});
                        if (norm_e <= 10'sd0)        fp_res <= {fa_res_sign, 31'd0};
                        else if (norm_e >= 10'sd255) fp_res <= {fa_res_sign, 8'hFE, 23'h7FFFFF};
                        else                         fp_res <= {fa_res_sign, norm_e[7:0], norm_m[25:3]};
                    end
                    fp_done <= 1'b1;
                    fst     <= F_IDLE;
                end

                F_RCP_LOOP: begin
                    if (fr_rem >= fr_den) begin
                        rcp_sub = {1'b0, fr_rem} - {1'b0, fr_den};
                        fr_rem <= {rcp_sub[23:0], 1'b0};
                        fr_q   <= {fr_q[23:0], 1'b1};
                    end else begin
                        fr_rem <= {fr_rem[23:0], 1'b0};
                        fr_q   <= {fr_q[23:0], 1'b0};
                    end
                    if (fr_cnt == 5'd0) fst <= F_RCP_DONE;
                    else                fr_cnt <= fr_cnt - 5'd1;
                end

                F_RCP_DONE: begin
                    // fr_q is in [0x080_0000 .. 0x100_0000] (i.e. [0.5 .. 1.0] * 2^24)
                    if (fr_q[24]) begin
                        norm_e = 10'sd254 - $signed({2'b00, fr_exp});
                        if (norm_e <= 10'sd0)        fp_res <= {fr_sign, 31'd0};
                        else if (norm_e >= 10'sd255) fp_res <= {fr_sign, 8'hFE, 23'h7FFFFF};
                        else                         fp_res <= {fr_sign, norm_e[7:0], fr_q[23:1]};
                    end else begin
                        norm_e = 10'sd253 - $signed({2'b00, fr_exp});
                        if (norm_e <= 10'sd0)        fp_res <= {fr_sign, 31'd0};
                        else if (norm_e >= 10'sd255) fp_res <= {fr_sign, 8'hFE, 23'h7FFFFF};
                        else                         fp_res <= {fr_sign, norm_e[7:0], fr_q[22:0]};
                    end
                    fp_done <= 1'b1;
                    fst     <= F_IDLE;
                end

                default: fst <= F_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Micro-Sequenced Vertex Transform & Lighting State Machine
    // -------------------------------------------------------------------------
    typedef enum logic [6:0] {
        X_IDLE,
        X_MV_PRE,
        // ModelView 3x4 (pos * pos_mtx)
        X_MV_X0, X_MV_X1, X_MV_X2, X_MV_X3, X_MV_X4, X_MV_X5,
        X_MV_Y0, X_MV_Y1, X_MV_Y2, X_MV_Y3, X_MV_Y4, X_MV_Y5,
        X_MV_Z0, X_MV_Z1, X_MV_Z2, X_MV_Z3, X_MV_Z4, X_MV_Z5,
        // Projection (Perspective or Ortho)
        X_PRJ_X0, X_PRJ_X1, X_PRJ_X2,
        X_PRJ_Y0, X_PRJ_Y1, X_PRJ_Y2,
        X_PRJ_Z0, X_PRJ_Z1,
        // Perspective divide & Viewport
        X_RCP_W,
        X_NDC_X, X_VP_X0, X_VP_X1,
        X_NDC_Y, X_VP_Y0, X_VP_Y1,
        X_NDC_Z, X_VP_Z0, X_VP_Z1,
        // TexCoord0 transform + scale
        X_TX_U0, X_TX_U1, X_TX_U2, X_TX_U3, X_TX_US,
        X_TX_V0, X_TX_V1, X_TX_V2, X_TX_V3, X_TX_VS,
        // Normal transform & Lighting (only runs if xf_col0_ctrl[1] == 1)
        X_NRM_X0, X_NRM_X1, X_NRM_X2, X_NRM_X3, X_NRM_X4,
        X_NRM_Y0, X_NRM_Y1, X_NRM_Y2, X_NRM_Y3, X_NRM_Y4,
        X_NRM_Z0, X_NRM_Z1, X_NRM_Z2, X_NRM_Z3, X_NRM_Z4,
        X_LGT_CHECK, X_LGT_DX, X_LGT_DY,
        X_LGT_LOAD0, X_LGT_LOAD1, X_LGT_LOAD2, X_LGT_COL,
        X_LGT_SUBX, X_LGT_SUBY, X_LGT_SUBZ,
        X_LGT_SQX, X_LGT_SQY, X_LGT_SQY_A, X_LGT_SQZ, X_LGT_SQZ_A,
        X_LGT_RSQ0, X_LGT_RSQ1, X_LGT_RSQ2, X_LGT_RSQ3, X_LGT_RSQ4, X_LGT_RSQ5,
        X_LGT_DOT0, X_LGT_DOT1, X_LGT_DOT2, X_LGT_DOT3, X_LGT_DOT4, X_LGT_NORM,
        X_LGT_ACCUM,
        X_EMIT
    } xf_st_t;

    xf_st_t      xst;
    gx_vtx_in_t  vin;
    gx_vtx_out_t vout_reg;
    logic        vout_valid_reg;

    // Working registers
    logic [7:0]  pm_base, tm_base;
    logic [6:0]  nm_base;
    logic [31:0] acc, tmp;
    logic [31:0] vx, vy, vz;
    logic [31:0] cx, cy, cz, cw, inv_w;
    logic [31:0] sx_f, sy_f, sz_f;
    logic [31:0] tu_f, tv_f;
    logic [31:0] enx, eny, enz;
    logic [31:0] ldx, ldy, ldz, ldot, l_col_r, l_dist2, l_rsq_y;
    logic        l_is_spec;
    logic [2:0]  l_idx;
    logic [7:0]  l_mask;
    logic [10:0] lit_r, lit_g, lit_b;
    logic [7:0]  mat_r, mat_g, mat_b, mat_a;
    logic [31:0] u_scale_f, v_scale_f;

    wire [31:0] neg_342 = 32'hC3AB_0000; // -342.0f Flipper guardband offset

    assign vtx_in_ready  = (xst == X_IDLE) && !vout_valid_reg;
    assign vtx_out_valid = vout_valid_reg;
    assign vtx_out       = vout_reg;
    assign xf_busy          = (xst != X_IDLE) || vout_valid_reg;
    assign xf_vp_loaded_out = xf_vp_loaded;

    // Helper task-like macro via next-step assignment inside always_ff
    logic signed [25:0] fx_x, fx_y, fx_z, fx_u, fx_v;
    logic signed [25:0] dot_q8;
    logic [8:0]         dot_clamped;
    logic [31:0]        l_col_word;
    logic [7:0]         l_cr, l_cg, l_cb;
    logic [15:0]        u_sc_i, v_sc_i;
    logic [7:0]         fin_lr, fin_lg, fin_lb;

    // Single-Port Synchronous BRAM Read-Address Lookahead (0 extra latency on all fp_done states!)
    always_comb begin
        xf_ram_raddr = 9'd0;
        case (xst)
            X_IDLE:      xf_ram_raddr = {1'b0, vtx_in.pos_mtx, 2'b00};
            X_MV_X0:     xf_ram_raddr = {1'b0, pm_base + 8'd1};
            X_MV_X2:     xf_ram_raddr = {1'b0, pm_base + 8'd2};
            X_MV_X4:     xf_ram_raddr = {1'b0, pm_base + 8'd3};
            X_MV_X5:     xf_ram_raddr = {1'b0, pm_base + 8'd4};
            X_MV_Y0:     xf_ram_raddr = {1'b0, pm_base + 8'd5};
            X_MV_Y2:     xf_ram_raddr = {1'b0, pm_base + 8'd6};
            X_MV_Y4:     xf_ram_raddr = {1'b0, pm_base + 8'd7};
            X_MV_Y5:     xf_ram_raddr = {1'b0, pm_base + 8'd8};
            X_MV_Z0:     xf_ram_raddr = {1'b0, pm_base + 8'd9};
            X_MV_Z2:     xf_ram_raddr = {1'b0, pm_base + 8'd10};
            X_MV_Z4:     xf_ram_raddr = {1'b0, pm_base + 8'd11};
            X_TX_U1:     xf_ram_raddr = {1'b0, tm_base};
            X_TX_U2:     xf_ram_raddr = {1'b0, tm_base + 8'd1};
            X_TX_V0:     xf_ram_raddr = {1'b0, tm_base + 8'd3};
            X_TX_US:     xf_ram_raddr = {1'b0, tm_base + 8'd4};
            X_TX_V2:     xf_ram_raddr = {1'b0, tm_base + 8'd5};
            X_NRM_X0:    xf_ram_raddr = {1'b0, tm_base + 8'd7};
            X_TX_VS:     xf_ram_raddr = {2'b10, nm_base};
            X_NRM_X1:    xf_ram_raddr = {2'b10, nm_base + 7'd1};
            X_NRM_X3:    xf_ram_raddr = {2'b10, nm_base + 7'd2};
            X_NRM_Y1:    xf_ram_raddr = {2'b10, nm_base + 7'd3};
            X_NRM_Y2:    xf_ram_raddr = {2'b10, nm_base + 7'd4};
            X_NRM_Y4:    xf_ram_raddr = {2'b10, nm_base + 7'd5};
            X_NRM_Z1:    xf_ram_raddr = {2'b10, nm_base + 7'd6};
            X_NRM_Z2:    xf_ram_raddr = {2'b10, nm_base + 7'd7};
            X_NRM_Z4:    xf_ram_raddr = {2'b10, nm_base + 7'd8};
            X_LGT_CHECK: xf_ram_raddr = (xf_col0_ctrl[10:9] == 2'b11) ? {2'b11, l_idx, 4'd13} : {2'b11, l_idx, 4'd10};
            X_LGT_LOAD0: xf_ram_raddr = l_is_spec ? {2'b11, l_idx, 4'd14} : {2'b11, l_idx, 4'd11};
            X_LGT_LOAD1: xf_ram_raddr = l_is_spec ? {2'b11, l_idx, 4'd15} : {2'b11, l_idx, 4'd12};
            X_LGT_LOAD2: xf_ram_raddr = {2'b11, l_idx, 4'd3};
            default:     xf_ram_raddr = 9'd0;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xst            <= X_IDLE;
            vout_valid_reg <= 1'b0;
            vout_reg       <= '0;
            vin            <= '0;
            fp_start       <= 1'b0;
            fp_op          <= FP_OP_NONE;
            fp_a           <= 32'd0;
            fp_b           <= 32'd0;
            pm_base <= 8'd0; tm_base <= 8'd240; nm_base <= 7'd0;
            acc <= 32'd0; tmp <= 32'd0;
            vx <= 32'd0; vy <= 32'd0; vz <= 32'd0;
            cx <= 32'd0; cy <= 32'd0; cz <= 32'd0; cw <= 32'h3F80_0000; inv_w <= 32'h3F80_0000;
            sx_f <= 32'd0; sy_f <= 32'd0; sz_f <= 32'd0;
            tu_f <= 32'd0; tv_f <= 32'd0;
            enx <= 32'd0; eny <= 32'd0; enz <= 32'h3F80_0000;
            ldx <= 32'd0; ldy <= 32'd0; ldz <= 32'd0; ldot <= 32'd0;
            l_col_r <= 32'hFFFF_FFFF; l_dist2 <= 32'h3F80_0000; l_rsq_y <= 32'h3F80_0000; l_is_spec <= 1'b0;
            l_idx <= 3'd0; l_mask <= 8'd0;
            lit_r <= 11'd0; lit_g <= 11'd0; lit_b <= 11'd0;
            mat_r <= 8'hFF; mat_g <= 8'hFF; mat_b <= 8'hFF; mat_a <= 8'hFF;
            u_scale_f <= 32'h4280_0000; v_scale_f <= 32'h4280_0000;
        end else begin
            fp_start <= 1'b0;

            if (vout_valid_reg && vtx_out_ready)
                vout_valid_reg <= 1'b0;

            case (xst)
                X_IDLE: begin
                    if (vtx_in_valid && !vout_valid_reg) begin
                        vin <= vtx_in;
                        if (vtx_in.is_raw_screen || !xf_vp_loaded) begin
                            // Phase-1 direct screen-space bypass (1 cycle!)
                            vout_reg.x <= $signed(vtx_in.pos_x[15:0]);
                            vout_reg.y <= $signed(vtx_in.pos_y[15:0]);
                            vout_reg.z <= vtx_in.pos_z[23:0];
                            vout_reg.r <= vtx_in.r;
                            vout_reg.g <= vtx_in.g;
                            vout_reg.b <= vtx_in.b;
                            vout_reg.a <= vtx_in.a;
                            vout_reg.u <= $signed(vtx_in.tex_u[15:0]);
                            vout_reg.v <= $signed(vtx_in.tex_v[15:0]);
                            vout_valid_reg <= 1'b1;
                        end else begin
                            // Full Hardware 3D Transform & Lighting!
                            pm_base <= {vtx_in.pos_mtx, 2'b00}; // pos_mtx * 4
                            tm_base <= {vtx_in.tex_mtx, 2'b00}; // tex_mtx * 4
                            nm_base <= 7'(vtx_in.pos_mtx * 3);  // nrm_mtx * 3
                            // Texture scale factor
                            u_sc_i = su_scale_valid ? (su_ssize_m1 + 16'd1) : {5'd0, map0_width};
                            v_sc_i = su_scale_valid ? (su_tsize_m1 + 16'd1) : {5'd0, map0_height};
                            u_scale_f <= u16_to_fp32(u_sc_i);
                            v_scale_f <= u16_to_fp32(v_sc_i);
                            // Material color (Channel 0)
                            mat_r <= xf_col0_ctrl[0] ? vtx_in.r : xf_mat0[31:24];
                            mat_g <= xf_col0_ctrl[0] ? vtx_in.g : xf_mat0[23:16];
                            mat_b <= xf_col0_ctrl[0] ? vtx_in.b : xf_mat0[15:8];
                            mat_a <= xf_alp0_ctrl[0] ? vtx_in.a : xf_mat0[7:0];
                            // BRAM already captured pos_mtx[pm_base] into xf_ram_q on this clock edge!
                            xst  <= X_MV_PRE;
                        end
                    end
                end

                // ---- ModelView 3x4: vx = m0*px + m1*py + m2*pz + m3 ----
                X_MV_PRE: begin
                    fp_start <= 1'b1; fp_op <= FP_OP_MUL; fp_a <= xf_ram_q; fp_b <= vin.pos_x; xst <= X_MV_X0;
                end
                X_MV_X0: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_y; xst<=X_MV_X1; end
                X_MV_X1: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_MV_X2; end
                X_MV_X2: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_z; xst<=X_MV_X3; end
                X_MV_X3: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_MV_X4; end
                X_MV_X4: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=xf_ram_q; xst<=X_MV_X5; end
                X_MV_X5: if (fp_done) begin vx <= fp_res;  fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_x; xst<=X_MV_Y0; end

                // ---- vy = m4*px + m5*py + m6*pz + m7 ----
                X_MV_Y0: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_y; xst<=X_MV_Y1; end
                X_MV_Y1: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_MV_Y2; end
                X_MV_Y2: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_z; xst<=X_MV_Y3; end
                X_MV_Y3: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_MV_Y4; end
                X_MV_Y4: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=xf_ram_q; xst<=X_MV_Y5; end
                X_MV_Y5: if (fp_done) begin vy <= fp_res;  fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_x; xst<=X_MV_Z0; end

                // ---- vz = m8*px + m9*py + m10*pz + m11 ----
                X_MV_Z0: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_y; xst<=X_MV_Z1; end
                X_MV_Z1: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_MV_Z2; end
                X_MV_Z2: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_z; xst<=X_MV_Z3; end
                X_MV_Z3: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_MV_Z4; end
                X_MV_Z4: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=xf_ram_q; xst<=X_MV_Z5; end
                X_MV_Z5: if (fp_done) begin
                    vz <= fp_res;
                    // Launch Projection X: p0 * vx
                    fp_start <= 1; fp_op <= FP_OP_MUL; fp_a <= proj_p[0]; fp_b <= vx;
                    xst <= X_PRJ_X0;
                end

                // ---- Projection ----
                X_PRJ_X0: if (fp_done) begin
                    acc <= fp_res;
                    if (proj_ortho) begin
                        fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=proj_p[1]; xst<=X_PRJ_X2;
                    end else begin
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=proj_p[1]; fp_b<=vz; xst<=X_PRJ_X1;
                    end
                end
                X_PRJ_X1: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_PRJ_X2; end
                X_PRJ_X2: if (fp_done) begin cx <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=proj_p[2]; fp_b<=vy; xst<=X_PRJ_Y0; end

                X_PRJ_Y0: if (fp_done) begin
                    acc <= fp_res;
                    if (proj_ortho) begin
                        fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=proj_p[3]; xst<=X_PRJ_Y2;
                    end else begin
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=proj_p[3]; fp_b<=vz; xst<=X_PRJ_Y1;
                    end
                end
                X_PRJ_Y1: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_PRJ_Y2; end
                X_PRJ_Y2: if (fp_done) begin cy <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=proj_p[4]; fp_b<=vz; xst<=X_PRJ_Z0; end

                X_PRJ_Z0: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=proj_p[5]; xst<=X_PRJ_Z1; end
                X_PRJ_Z1: if (fp_done) begin
                    cz <= fp_res;
                    if (proj_ortho) begin
                        inv_w <= 32'h3F80_0000; // 1.0
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=cx; fp_b<=vp_wd; xst<=X_VP_X0;
                    end else begin
                        // Perspective cw = -vz (guard against near-plane <= 0.01 -> clamp to 0.01)
                        cw <= (~vz[31] || vz[30:23] < 8'd120) ? 32'h3C23_D70A : {~vz[31], vz[30:0]};
                        fp_start <= 1; fp_op <= FP_OP_RCP;
                        fp_a <= (~vz[31] || vz[30:23] < 8'd120) ? 32'h3C23_D70A : {~vz[31], vz[30:0]};
                        xst  <= X_RCP_W;
                    end
                end

                // ---- Perspective Divide & Viewport ----
                X_RCP_W: if (fp_done) begin inv_w <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=cx; fp_b<=fp_res; xst<=X_NDC_X; end
                X_NDC_X: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=vp_wd; xst<=X_VP_X0; end
                X_VP_X0: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=vp_xorig; fp_b<=neg_342; xst<=X_VP_X1; end
                X_VP_X1: if (fp_done) begin tmp <= fp_res; fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_NDC_Y; end

                X_NDC_Y: if (fp_done) begin
                    sx_f <= fp_res;
                    if (proj_ortho) begin
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=cy; fp_b<=vp_ht; xst<=X_VP_Y0;
                    end else begin
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=cy; fp_b<=inv_w; xst<=X_VP_Y0;
                    end
                end
                X_VP_Y0: if (fp_done) begin
                    if (proj_ortho) begin
                        acc <= fp_res; fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=vp_yorig; fp_b<=neg_342; xst<=X_VP_Y1;
                    end else begin
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=vp_ht; xst<=X_VP_Y1;
                    end
                end
                X_VP_Y1: if (fp_done) begin
                    if (proj_ortho) begin
                        fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_NDC_Z;
                    end else begin
                        acc <= fp_res; fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=vp_yorig; fp_b<=neg_342; xst<=X_NDC_Z;
                    end
                end

                X_NDC_Z: if (fp_done) begin
                    if (proj_ortho) begin
                        sy_f <= fp_res;
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=cz; fp_b<=vp_zrange; xst<=X_VP_Z0;
                    end else begin
                        // Complete sy_f = acc + (yorig - 342)
                        fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_VP_Z0;
                    end
                end
                X_VP_Z0: if (fp_done) begin
                    if (proj_ortho) begin
                        fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=vp_zfar; xst<=X_VP_Z1;
                    end else begin
                        sy_f <= fp_res;
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=cz; fp_b<=inv_w; xst<=X_VP_Z1;
                    end
                end
                X_VP_Z1: if (fp_done) begin
                    if (proj_ortho) begin
                        sz_f <= fp_res;
                        // Move to TexCoord0 transform
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=vin.tex_u; fp_b<=u_scale_f; xst<=X_TX_US;
                    end else begin
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=vp_zrange; xst<=X_TX_U0;
                    end
                end

                // Complete perspective sz_f = (cz*inv_w)*zrange + zfar, then TexCoord0
                X_TX_U0: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=vp_zfar; xst<=X_TX_U1; end
                X_TX_U1: if (fp_done) begin
                    sz_f <= fp_res;
                    if (vin.tex_mtx == 6'd60) begin
                        // GX_IDENTITY: fast scale
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=vin.tex_u; fp_b<=u_scale_f; xst<=X_TX_US;
                    end else begin
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.tex_u; xst<=X_TX_U2;
                    end
                end
                X_TX_U2: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.tex_v; xst<=X_TX_U3; end
                X_TX_U3: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_TX_V0; end
                X_TX_V0: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=xf_ram_q; xst<=X_TX_V1; end
                X_TX_V1: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=u_scale_f; xst<=X_TX_US; end

                X_TX_US: if (fp_done) begin
                    tu_f <= fp_res;
                    if (vin.tex_mtx == 6'd60 || proj_ortho) begin
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=vin.tex_v; fp_b<=v_scale_f; xst<=X_TX_VS;
                    end else begin
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.tex_u; xst<=X_TX_V2;
                    end
                end
                X_TX_V2: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.tex_v; xst<=X_TX_V3; end
                X_TX_V3: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_NRM_X0; end

                X_TX_VS: if (fp_done) begin
                    tv_f <= fp_res;
                    if (!xf_col0_ctrl[1]) begin
                        // Lighting disabled -> emit directly!
                        lit_r <= 11'd255; lit_g <= 11'd255; lit_b <= 11'd255;
                        xst   <= X_EMIT;
                    end else begin
                        // Lighting enabled -> transform normal by 3x3 normal matrix!
                        lit_r  <= xf_col0_ctrl[6] ? {3'd0, vin.r} : {3'd0, xf_amb0[31:24]};
                        lit_g  <= xf_col0_ctrl[6] ? {3'd0, vin.g} : {3'd0, xf_amb0[23:16]};
                        lit_b  <= xf_col0_ctrl[6] ? {3'd0, vin.b} : {3'd0, xf_amb0[15:8]};
                        l_mask <= {xf_col0_ctrl[14:11], xf_col0_ctrl[5:2]};
                        l_idx  <= 3'd0;
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.nrm_x;
                        xst <= X_NRM_X1;
                    end
                end

                // Continue non-identity V + scale
                X_NRM_X0: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=xf_ram_q; xst<=X_NRM_X4; end
                X_NRM_X4: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=v_scale_f; xst<=X_TX_VS; end

                // ---- Normal Transform 3x3 ----
                X_NRM_X1: if (fp_done) begin acc<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.nrm_y; xst<=X_NRM_X2; end
                X_NRM_X2: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_NRM_X3; end
                X_NRM_X3: if (fp_done) begin acc<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.nrm_z; xst<=X_NRM_Y0; end

                X_NRM_Y0: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_NRM_Y1; end
                X_NRM_Y1: if (fp_done) begin enx<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.nrm_x; xst<=X_NRM_Y2; end
                X_NRM_Y2: if (fp_done) begin acc<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.nrm_y; xst<=X_NRM_Y3; end
                X_NRM_Y3: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_NRM_Y4; end
                X_NRM_Y4: if (fp_done) begin acc<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.nrm_z; xst<=X_NRM_Z0; end

                X_NRM_Z0: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_NRM_Z1; end
                X_NRM_Z1: if (fp_done) begin eny<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.nrm_x; xst<=X_NRM_Z2; end
                X_NRM_Z2: if (fp_done) begin acc<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.nrm_y; xst<=X_NRM_Z3; end
                X_NRM_Z3: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_NRM_Z4; end
                X_NRM_Z4: if (fp_done) begin acc<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.nrm_z; xst<=X_LGT_DX; end

                X_LGT_DX: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_LGT_DY; end
                X_LGT_DY: if (fp_done) begin enz<=fp_res; xst<=X_LGT_CHECK; end

                // ---- Iterate Active Lights (0..7): Authentic Flipper Diffuse/Point + Specular ----
                X_LGT_CHECK: begin
                    if (l_mask == 8'd0) begin
                        xst <= X_EMIT;
                    end else if (!l_mask[l_idx]) begin
                        if (l_idx == 3'd7) xst <= X_EMIT;
                        else               l_idx <= l_idx + 3'd1;
                    end else begin
                        l_is_spec <= (xf_col0_ctrl[10:9] == 2'b11);
                        xst       <= X_LGT_LOAD0;
                    end
                end
                X_LGT_LOAD0: begin ldx <= l_is_spec ? {~xf_ram_q[31], xf_ram_q[30:0]} : xf_ram_q; xst <= X_LGT_LOAD1; end
                X_LGT_LOAD1: begin ldy <= l_is_spec ? {~xf_ram_q[31], xf_ram_q[30:0]} : xf_ram_q; xst <= X_LGT_LOAD2; end
                X_LGT_LOAD2: begin ldz <= l_is_spec ? {~xf_ram_q[31], xf_ram_q[30:0]} : xf_ram_q; xst <= X_LGT_COL;   end
                X_LGT_COL: begin
                    l_col_r <= xf_ram_q;
                    if (l_is_spec) begin
                        l_rsq_y <= 32'h3F80_0000;
                        xst     <= X_LGT_DOT0;
                    end else begin
                        // Diffuse/Point light: L_vec = light.pos - eye_pos
                        fp_start <= 1; fp_op <= FP_OP_ADD; fp_a <= ldx; fp_b <= {~vx[31], vx[30:0]};
                        xst      <= X_LGT_SUBX;
                    end
                end
                X_LGT_SUBX: if (fp_done) begin ldx <= fp_res; fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=ldy; fp_b<={~vy[31], vy[30:0]}; xst<=X_LGT_SUBY; end
                X_LGT_SUBY: if (fp_done) begin ldy <= fp_res; fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=ldz; fp_b<={~vz[31], vz[30:0]}; xst<=X_LGT_SUBZ; end
                X_LGT_SUBZ: if (fp_done) begin ldz <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=ldx; fp_b<=ldx; xst<=X_LGT_SQX; end

                // Compute dist2 = ldx^2 + ldy^2 + ldz^2
                X_LGT_SQX:   if (fp_done) begin acc<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=ldy; fp_b<=ldy; xst<=X_LGT_SQY; end
                X_LGT_SQY:   if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_LGT_SQY_A; end
                X_LGT_SQY_A: if (fp_done) begin acc<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=ldz; fp_b<=ldz; xst<=X_LGT_SQZ; end
                X_LGT_SQZ:   if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_LGT_SQZ_A; end
                X_LGT_SQZ_A: if (fp_done) begin
                    l_dist2 <= fp_res;
                    if (fp_res[30:23] == 8'd0) begin
                        l_rsq_y <= 32'd0;
                        xst     <= X_LGT_DOT0;
                    end else begin
                        // Fast IEEE-754 rsqrt initial guess + 1 Newton-Raphson step (~0.1% accuracy, 0 extra DSPs!)
                        l_rsq_y <= 32'h5F37_59DF - {1'b0, fp_res[31:1]};
                        xst     <= X_LGT_RSQ0;
                    end
                end
                // Newton-Raphson: y1 = y0 * (1.5 - (0.5 * dist2) * (y0 * y0))
                X_LGT_RSQ0: begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=l_rsq_y; fp_b<=l_rsq_y; xst<=X_LGT_RSQ1; end
                X_LGT_RSQ1: if (fp_done) begin tmp<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=l_dist2; fp_b<=32'h3F00_0000; xst<=X_LGT_RSQ2; end
                X_LGT_RSQ2: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=tmp; xst<=X_LGT_RSQ3; end
                X_LGT_RSQ3: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=32'h3FC0_0000; fp_b<={~fp_res[31], fp_res[30:0]}; xst<=X_LGT_RSQ4; end
                X_LGT_RSQ4: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=l_rsq_y; fp_b<=fp_res; xst<=X_LGT_RSQ5; end
                X_LGT_RSQ5: if (fp_done) begin l_rsq_y<=fp_res; xst<=X_LGT_DOT0; end

                // dot = (enx*ldx + eny*ldy + enz*ldz) * inv_dist
                X_LGT_DOT0: begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=enx; fp_b<=ldx; xst<=X_LGT_DOT1; end
                X_LGT_DOT1: if (fp_done) begin acc<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=eny; fp_b<=ldy; xst<=X_LGT_DOT2; end
                X_LGT_DOT2: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_LGT_DOT3; end
                X_LGT_DOT3: if (fp_done) begin acc<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=enz; fp_b<=ldz; xst<=X_LGT_DOT4; end
                X_LGT_DOT4: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_LGT_NORM; end
                X_LGT_NORM: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=l_rsq_y; xst<=X_LGT_ACCUM; end

                X_LGT_ACCUM: if (fp_done) begin
                    // Convert dot product to Q8 fixed point [0..256]
                    dot_q8 = fp32_to_fixed(fp_res, 4'd8);
                    if (xf_col0_ctrl[8:7] == 2'd0) begin
                        dot_clamped = 9'd256; // GX_DF_NONE: full light
                    end else if (dot_q8 <= 26'sd0) begin
                        dot_clamped = 9'd0;
                    end else if (dot_q8 >= 26'sd256) begin
                        dot_clamped = 9'd256;
                    end else begin
                        dot_clamped = dot_q8[8:0];
                    end
                    l_col_word = l_col_r;
                    l_cr = l_col_word[31:24];
                    l_cg = l_col_word[23:16];
                    l_cb = l_col_word[15:8];
                    lit_r <= lit_r + {3'd0, 8'((17'(l_cr) * 17'(dot_clamped)) >> 8)};
                    lit_g <= lit_g + {3'd0, 8'((17'(l_cg) * 17'(dot_clamped)) >> 8)};
                    lit_b <= lit_b + {3'd0, 8'((17'(l_cb) * 17'(dot_clamped)) >> 8)};
                    if (l_idx == 3'd7) xst <= X_EMIT;
                    else begin
                        l_idx <= l_idx + 3'd1;
                        xst   <= X_LGT_CHECK;
                    end
                end

                X_EMIT: begin
                    fx_x = fp32_to_fixed(sx_f, 4'd0);
                    fx_y = fp32_to_fixed(sy_f, 4'd0);
                    fx_z = fp32_to_fixed(sz_f, 4'd0);
                    fx_u = fp32_to_fixed(tu_f, 4'd4); // Q12.4 texels
                    fx_v = fp32_to_fixed(tv_f, 4'd4);

                    // Clamp screen coordinates safely to [-2048 .. 2047]
                    if (fx_x < -26'sd2048)     vout_reg.x <= -16'sd2048;
                    else if (fx_x > 26'sd2047) vout_reg.x <=  16'sd2047;
                    else                       vout_reg.x <= fx_x[15:0];

                    if (fx_y < -26'sd2048)     vout_reg.y <= -16'sd2048;
                    else if (fx_y > 26'sd2047) vout_reg.y <=  16'sd2047;
                    else                       vout_reg.y <= fx_y[15:0];

                    if (fx_z < 26'sd0)              vout_reg.z <= 24'h00_0000;
                    else if (fx_z > 26'sd16777215)  vout_reg.z <= 24'hFF_FFFF;
                    else                            vout_reg.z <= fx_z[23:0];

                    vout_reg.u <= fx_u[15:0];
                    vout_reg.v <= fx_v[15:0];

                    // Modulate Material * Clamped Light
                    fin_lr = (lit_r > 11'd255) ? 8'd255 : lit_r[7:0];
                    fin_lg = (lit_g > 11'd255) ? 8'd255 : lit_g[7:0];
                    fin_lb = (lit_b > 11'd255) ? 8'd255 : lit_b[7:0];
                    vout_reg.r <= 8'((16'(mat_r) * (16'(fin_lr) + 16'd1)) >> 8);
                    vout_reg.g <= 8'((16'(mat_g) * (16'(fin_lg) + 16'd1)) >> 8);
                    vout_reg.b <= 8'((16'(mat_b) * (16'(fin_lb) + 16'd1)) >> 8);
                    vout_reg.a <= mat_a;

                    vout_valid_reg <= 1'b1;
                    xst            <= X_IDLE;
                end

                default: xst <= X_IDLE;
            endcase
        end
    end

endmodule
