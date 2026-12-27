// flipper_gx_xf.sv — 100% PL GameCube Flipper Transform & Lighting Engine (XF)
// Phase 3 upgrades:
//   - Clip-space (cx, cy, cz, cw) + 1/w output + near-plane clip_in flag
//   - Shared FP32 near-plane edge intersection & viewport projection port for CP clipper
//   - Multi-TexCoord (TEXCOORD0..7) transform & SU_SSIZE/TSIZE[0..7] scaling
//   - Dual-channel hardware lighting (COLOR0/ALPHA0 + COLOR1/ALPHA1) with directional,
//     point, specular, and distance attenuation (k0 + k1*d + k2*d^2)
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

    // BP Snoop (for SU_SSIZE0..7 / SU_TSIZE0..7 texture coordinate scaling)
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
    input  logic [2:0]  clip_plane, // 0: Near (cz+cw), 1: Left (cx+4w), 2: Right (4w-cx), 3: Bottom (cy+4w), 4: Top (4w-cy)
    input  gx_vtx_out_t clip_v_in,
    input  gx_vtx_out_t clip_v_out,
    output logic        clip_resp_valid,
    output gx_vtx_out_t clip_v_res,

    output logic        xf_busy,
    output logic        xf_vp_loaded_out,
    output logic [7:0]  dbg_xf_st
);

    // -------------------------------------------------------------------------
    // XF Matrix RAMs & Registers
    // -------------------------------------------------------------------------
    (* ram_style = "block" *) logic [31:0] xf_ram [0:1023];
    initial begin
        for (int k = 0; k < 1024; k = k + 1) xf_ram[k] = 32'd0;
        xf_ram[0]   = 32'h3F80_0000; xf_ram[5]   = 32'h3F80_0000; xf_ram[10]  = 32'h3F80_0000;
        xf_ram[240] = 32'h3F80_0000; xf_ram[245] = 32'h3F80_0000; xf_ram[250] = 32'h3F80_0000;
        xf_ram[256] = 32'h3F80_0000; xf_ram[260] = 32'h3F80_0000; xf_ram[264] = 32'h3F80_0000;
        xf_ram[756] = 32'h3F80_0000; xf_ram[761] = 32'h3F80_0000; xf_ram[766] = 32'h3F80_0000;
    end
    wire        xf_ram_we    = xf_we && ((xf_addr < 16'h0100) ||
                                         (xf_addr >= 16'h0400 && xf_addr < 16'h0480) ||
                                         (xf_addr >= 16'h0500 && xf_addr < 16'h0600) ||
                                         (xf_addr >= 16'h0600 && xf_addr < 16'h0680));
    wire [9:0]  xf_ram_waddr = (xf_addr < 16'h0100) ? {2'b00, xf_addr[7:0]} :
                               (xf_addr < 16'h0500) ? {3'b010, xf_addr[6:0]} :
                               (xf_addr < 16'h0600) ? {2'b10, xf_addr[7:0]} :
                                                       {3'b011, xf_addr[6:0]};
    logic [9:0]  xf_ram_raddr;
    logic [31:0] xf_ram_q;
    always_ff @(posedge clk) begin
        if (xf_ram_we)
            xf_ram[xf_ram_waddr] <= xf_wdata;
        xf_ram_q <= xf_ram[xf_ram_raddr];
    end

    logic [3:0]  xf_num_chans;
    logic [3:0]  xf_num_texgens;
    logic [31:0] xf_amb0, xf_amb1;
    logic [31:0] xf_mat0, xf_mat1;
    logic [31:0] xf_col0_ctrl, xf_col1_ctrl;
    logic [31:0] xf_alp0_ctrl, xf_alp1_ctrl;
    logic [31:0] xf_mtx_idx_a, xf_mtx_idx_b;
    logic [31:0] vp_wd, vp_ht, vp_zrange, vp_xorig, vp_yorig, vp_zfar;
    logic [31:0] proj_p [0:5];
    logic        proj_ortho; // 0 = Perspective, 1 = Orthographic
    logic [31:0] xf_texmtx_info  [0:7];
    logic [31:0] xf_postmtx_info [0:7];
    logic        xf_dualtex_en;
    logic        xf_vp_loaded;

    // BP SU_SSIZE0..7 / SU_TSIZE0..7 texture scale (BP 0x30..0x3F) & SCISSOR_OFFSET (BP 0x59)
    logic [7:0]  su_scale_valid;
    logic [15:0] su_ssize_m1 [0:7];
    logic [15:0] su_tsize_m1 [0:7];
    logic [9:0]  bp_sc_off_x, bp_sc_off_y;

    integer i;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xf_num_chans    <= 4'd1;
            xf_num_texgens  <= 4'd1;
            xf_amb0         <= 32'h0000_00FF;
            xf_amb1         <= 32'h0000_00FF;
            xf_mat0         <= 32'hFFFF_FFFF;
            xf_mat1         <= 32'hFFFF_FFFF;
            xf_col0_ctrl    <= 32'h0000_0001; // mat_src=VTX, light_en=0
            xf_col1_ctrl    <= 32'h0000_0001;
            xf_alp0_ctrl    <= 32'h0000_0001;
            xf_alp1_ctrl    <= 32'h0000_0001;
            xf_mtx_idx_a    <= 32'h3CF3_CF00; // pos=0, tex0..3=60 (GX_IDENTITY)
            xf_mtx_idx_b    <= 32'h00F3_CF3C; // tex4..7=60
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
            xf_dualtex_en <= 1'b0;
            for (i = 0; i < 8; i = i + 1) begin
                xf_texmtx_info[i]  <= {21'd0, 4'(5 + i), 7'd0}; // src=TEXi (XF sourcerow 5..12 = TEX0..TEX7), form=AB11
                xf_postmtx_info[i] <= 32'd61;                   // GX_PTIDENTITY
                su_ssize_m1[i]     <= 16'd63;
                su_tsize_m1[i]     <= 16'd63;
            end
            su_scale_valid  <= 8'd0;
            bp_sc_off_x     <= 10'd171; // Default Flipper 342px guardband offset (171 * 2)
            bp_sc_off_y     <= 10'd171;
            xf_vp_loaded    <= 1'b0;
        end else begin
            if (xf_we && !xf_ram_we) begin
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

            if (bp_we && bp_reg >= 8'h30 && bp_reg <= 8'h3F) begin
                if (bp_reg[0] == 1'b0)
                    su_ssize_m1[bp_reg[3:1]] <= bp_val[15:0];
                else
                    su_tsize_m1[bp_reg[3:1]] <= bp_val[15:0];
                su_scale_valid[bp_reg[3:1]] <= 1'b1;
            end else if (bp_we && bp_reg == 8'h59) begin
                bp_sc_off_x <= bp_val[9:0];
                bp_sc_off_y <= bp_val[19:10];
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
    // Micro-Sequenced Vertex Transform, Lighting, Multi-TexGen & Near-Plane Clipper
    // -------------------------------------------------------------------------
    typedef enum logic [7:0] {
        X_IDLE,
        X_MV_PRE,
        // ModelView 3x4 (pos * pos_mtx)
        X_MV_X0, X_MV_X1, X_MV_X2, X_MV_X3, X_MV_X4, X_MV_X5,
        X_MV_Y0, X_MV_Y1, X_MV_Y2, X_MV_Y3, X_MV_Y4, X_MV_Y5,
        X_MV_Z0, X_MV_Z1, X_MV_Z2, X_MV_Z3, X_MV_Z4, X_MV_Z5,
        // Projection (Perspective or Ortho) & Clip-Space Near-Plane Check
        X_PRJ_X0, X_PRJ_X1, X_PRJ_X2,
        X_PRJ_Y0, X_PRJ_Y1, X_PRJ_Y2,
        X_PRJ_Z0, X_PRJ_Z1, X_CLIP_CHK,
        // Perspective divide & Viewport (shared with Near-Plane Clipper!)
        X_RCP_W,
        X_NDC_X, X_VP_X0, X_VP_X1,
        X_NDC_Y, X_VP_Y0, X_VP_Y1,
        X_NDC_Z, X_VP_Z0, X_VP_Z1, X_VP_Z2,
        // Multi-TexCoord0..7 transform + scale loop
        X_TC_START, X_TC_P_PRE,
        X_TC_U0, X_TC_U1, X_TC_U2, X_TC_U2B, X_TC_U2C, X_TC_U3, X_TC_U4,
        X_TC_V0, X_TC_V1, X_TC_V2, X_TC_V2B, X_TC_V2C, X_TC_V3, X_TC_V4,
        X_TC_Q0, X_TC_Q1, X_TC_Q2, X_TC_Q2B, X_TC_Q2C, X_TC_Q3, X_TC_Q4,
        X_TC_DIV_Q, X_TC_DIV_U, X_TC_DIV_V,
        X_TC_US, X_TC_VS,
        // Normal transform & Dual-Channel Lighting (COLOR0 + COLOR1 + Distance Atten)
        X_NRM_X1, X_NRM_X2, X_NRM_X3,
        X_NRM_Y0, X_NRM_Y1, X_NRM_Y2, X_NRM_Y3, X_NRM_Y4,
        X_NRM_Z0, X_NRM_Z1, X_NRM_Z2, X_NRM_Z3, X_NRM_Z4,
        X_LGT_DX, X_LGT_DY,
        X_LGT_CHAN_INIT, X_LGT_CHECK,
        X_LGT_LOAD0, X_LGT_LOAD1, X_LGT_LOAD2, X_LGT_COL,
        X_LGT_SUBX, X_LGT_SUBY, X_LGT_SUBZ,
        X_LGT_SQX, X_LGT_SQY, X_LGT_SQY_A, X_LGT_SQZ, X_LGT_SQZ_A,
        X_LGT_RSQ0, X_LGT_RSQ1, X_LGT_RSQ2, X_LGT_RSQ3, X_LGT_RSQ4, X_LGT_RSQ5,
        X_LGT_ATT_K0, X_LGT_ATT_K1, X_LGT_ATT_K2, X_LGT_ATT_D, X_LGT_ATT_K1M, X_LGT_ATT_K1A, X_LGT_ATT_K2M, X_LGT_ATT_K2A, X_LGT_ATT_RCP,
        X_LGT_DOT0, X_LGT_DOT1, X_LGT_DOT2, X_LGT_DOT3, X_LGT_DOT4, X_LGT_NORM, X_LGT_ATT_MUL,
        X_LGT_ACCUM,
        X_EMIT, X_EMIT_SRTG,
        // Near-Plane Edge Clipping Sub-FSM (reuses shared FP32 engine + X_RCP_W..X_VP_Z2!)
        X_CL_DA, X_CL_DB, X_CL_DEN, X_CL_RCP, X_CL_T,
        X_CL_DX, X_CL_MX, X_CL_AX,
        X_CL_DY, X_CL_MY, X_CL_AY,
        X_CL_DZ, X_CL_MZ, X_CL_AZ,
        X_CL_DW, X_CL_MW, X_CL_AW,
        X_CL_EMIT, X_CL_EMIT_TC
    } xf_st_t;

    xf_st_t      xst;
    gx_vtx_in_t  vin;
    gx_vtx_out_t vout_reg;
    logic        vout_valid_reg;

    // 5-plane edge clip working registers
    logic        is_clip_mode;
    logic [2:0]  cl_plane;
    gx_vtx_out_t cl_a, cl_b;
    logic [31:0] cl_da, cl_db, cl_t;
    logic [8:0]  cl_tq8;

    // Working registers
    logic [7:0]  pm_base, tm_base, ptm_base;
    logic [31:0] tq_f, inv_q;
    logic        tc_proj, tc_dual, tc_in_post;
    logic [6:0]  nm_base;
    logic [31:0] acc, tmp;
    logic [31:0] vx, vy, vz;
    logic [31:0] cx, cy, cz, cw, inv_w;
    logic        clip_in_reg;
    logic [31:0] sx_f, sy_f, sz_f;
    logic [31:0] tu_f, tv_f;
    logic [2:0]  tc_idx;
    logic [31:0] tc_src_u, tc_src_v, tc_src_z;
    logic        tc_vs_scaled;
    logic [31:0] enx, eny, enz;
    logic [31:0] ldx, ldy, ldz, l_col_r, l_dist2, l_rsq_y, l_atten, l_k0, l_k1, l_k2;
    logic        l_is_spec, l_use_atten;
    logic [1:0]  l_chan; // 0 = COLOR0, 1 = COLOR1, 2 = ALPHA0, 3 = ALPHA1
    logic [2:0]  l_idx;
    logic [7:0]  l_mask;
    logic [10:0] lit0_r, lit0_g, lit0_b, lit0_a, lit1_r, lit1_g, lit1_b, lit1_a;
    logic [7:0]  mat0_r, mat0_g, mat0_b, mat0_a;
    logic [7:0]  mat1_r, mat1_g, mat1_b, mat1_a;
    logic [31:0] u_scale_f, v_scale_f;

    wire [31:0] sc_off_x_fp  = u16_to_fp32({5'd0, bp_sc_off_x, 1'b0});
    wire [31:0] sc_off_y_fp  = u16_to_fp32({5'd0, bp_sc_off_y, 1'b0});
    wire [31:0] neg_sc_off_x = (bp_sc_off_x == 10'd0) ? 32'd0 : {1'b1, sc_off_x_fp[30:0]};
    wire [31:0] neg_sc_off_y = (bp_sc_off_y == 10'd0) ? 32'd0 : {1'b1, sc_off_y_fp[30:0]};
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

    assign vtx_in_ready     = (xst == X_IDLE) && !vout_valid_reg;
    assign vtx_out_valid    = vout_valid_reg;
    assign vtx_out          = vout_reg;
    assign xf_busy          = (xst != X_IDLE) || vout_valid_reg;
    assign dbg_xf_st        = xst;
    assign xf_vp_loaded_out = xf_vp_loaded;

    logic signed [25:0] fx_x, fx_y, fx_z, fx_u, fx_v;
    logic signed [25:0] dot_q8;
    logic [8:0]         dot_clamped;
    logic [31:0]        l_col_word;
    logic [7:0]         l_cr, l_cg, l_cb, l_ca;
    logic [15:0]        u_sc_i, v_sc_i;
    logic [7:0]         fin_lr, fin_lg, fin_lb, fin_la;
    logic [3:0]         tc_src_sel;

    function automatic logic [7:0] lerp8_q8(input logic [7:0] a, input logic [7:0] b, input logic [8:0] t);
        logic [16:0] inv_t, p;
        begin
            inv_t    = 17'd256 - {8'd0, t};
            p        = ({9'd0, a} * inv_t) + ({9'd0, b} * {8'd0, t}) + 17'd128;
            lerp8_q8 = p[15:8];
        end
    endfunction

    function automatic logic signed [23:0] lerps24_q8(input logic signed [23:0] a, input logic signed [23:0] b, input logic [8:0] t);
        logic signed [24:0] d;
        logic signed [34:0] prod, p;
        begin
            d          = $signed({b[23], b}) - $signed({a[23], a});
            prod       = d * $signed({1'b0, t});
            p          = ($signed({{3{a[23]}}, a, 8'd0})) + prod + 35'sd128;
            lerps24_q8 = p[31:8];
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

    // Single-Port Synchronous BRAM Read-Address Lookahead
    wire [1:0] tc_bank = tc_in_post ? 2'b10 : 2'b00;
    wire [7:0] tc_base = tc_in_post ? ptm_base : tm_base;
    always_comb begin
        xf_ram_raddr = 10'd0;
        case (xst)
            X_IDLE:        xf_ram_raddr = {2'b00, vtx_in.pos_mtx, 2'b00};
            X_MV_X0:       xf_ram_raddr = {2'b00, pm_base + 8'd1};
            X_MV_X2:       xf_ram_raddr = {2'b00, pm_base + 8'd2};
            X_MV_X4:       xf_ram_raddr = {2'b00, pm_base + 8'd3};
            X_MV_X5:       xf_ram_raddr = {2'b00, pm_base + 8'd4};
            X_MV_Y0:       xf_ram_raddr = {2'b00, pm_base + 8'd5};
            X_MV_Y2:       xf_ram_raddr = {2'b00, pm_base + 8'd6};
            X_MV_Y4:       xf_ram_raddr = {2'b00, pm_base + 8'd7};
            X_MV_Y5:       xf_ram_raddr = {2'b00, pm_base + 8'd8};
            X_MV_Z0:       xf_ram_raddr = {2'b00, pm_base + 8'd9};
            X_MV_Z2:       xf_ram_raddr = {2'b00, pm_base + 8'd10};
            X_MV_Z4:       xf_ram_raddr = {2'b00, pm_base + 8'd11};
            X_TC_START:    xf_ram_raddr = {2'b00, vin.tex_mtx[tc_idx], 2'b00};
            X_TC_P_PRE:    xf_ram_raddr = {2'b10, ptm_base};
            X_TC_U1:       xf_ram_raddr = {tc_bank, tc_base + 8'd1};
            X_TC_U2B:      xf_ram_raddr = {tc_bank, tc_base + 8'd2};
            X_TC_U3:       xf_ram_raddr = {tc_bank, tc_base + 8'd3};
            X_TC_U4:       xf_ram_raddr = {tc_bank, tc_base + 8'd4};
            X_TC_V1:       xf_ram_raddr = {tc_bank, tc_base + 8'd5};
            X_TC_V2B:      xf_ram_raddr = {tc_bank, tc_base + 8'd6};
            X_TC_V3:       xf_ram_raddr = {tc_bank, tc_base + 8'd7};
            X_TC_V4:       xf_ram_raddr = {tc_bank, tc_base + 8'd8};
            X_TC_Q1:       xf_ram_raddr = {tc_bank, tc_base + 8'd9};
            X_TC_Q2B:      xf_ram_raddr = {tc_bank, tc_base + 8'd10};
            X_TC_Q3:       xf_ram_raddr = {tc_bank, tc_base + 8'd11};
            X_TC_VS:       xf_ram_raddr = {3'b010, nm_base};
            X_NRM_X1:      xf_ram_raddr = {3'b010, nm_base + 7'd1};
            X_NRM_X3:      xf_ram_raddr = {3'b010, nm_base + 7'd2};
            X_NRM_Y1:      xf_ram_raddr = {3'b010, nm_base + 7'd3};
            X_NRM_Y2:      xf_ram_raddr = {3'b010, nm_base + 7'd4};
            X_NRM_Y4:      xf_ram_raddr = {3'b010, nm_base + 7'd5};
            X_NRM_Z1:      xf_ram_raddr = {3'b010, nm_base + 7'd6};
            X_NRM_Z2:      xf_ram_raddr = {3'b010, nm_base + 7'd7};
            X_NRM_Z4:      xf_ram_raddr = {3'b010, nm_base + 7'd8};
            X_LGT_CHECK:   xf_ram_raddr = (cur_col_ctrl[10:9] == 2'b01) ? {3'b011, l_idx, 4'd13} : {3'b011, l_idx, 4'd10};
            X_LGT_LOAD0:   xf_ram_raddr = l_is_spec ? {3'b011, l_idx, 4'd14} : {3'b011, l_idx, 4'd11};
            X_LGT_LOAD1:   xf_ram_raddr = l_is_spec ? {3'b011, l_idx, 4'd15} : {3'b011, l_idx, 4'd12};
            X_LGT_LOAD2:   xf_ram_raddr = {3'b011, l_idx, 4'd3};
            X_LGT_RSQ5:    xf_ram_raddr = {3'b011, l_idx, 4'd7}; // k0
            X_LGT_ATT_K0:  xf_ram_raddr = {3'b011, l_idx, 4'd8}; // k1
            X_LGT_ATT_K1:  xf_ram_raddr = {3'b011, l_idx, 4'd9}; // k2
            default:       xf_ram_raddr = 10'd0;
        endcase
    end

    integer k_tc;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xst             <= X_IDLE;
            vout_valid_reg  <= 1'b0;
            vout_reg        <= '0;
            clip_resp_valid <= 1'b0;
            clip_v_res      <= '0;
            is_clip_mode    <= 1'b0;
            cl_plane        <= 3'd0;
            cl_a <= '0; cl_b <= '0; cl_da <= 32'd0; cl_db <= 32'd0; cl_t <= 32'd0; cl_tq8 <= 9'd0;
            fp_start        <= 1'b0;
            fp_op           <= FP_OP_MUL;
            fp_a <= 32'd0; fp_b <= 32'd0;
            vin  <= '0;
            pm_base <= 8'd0; tm_base <= 8'd0; nm_base <= 7'd0;
            acc <= 32'd0; tmp <= 32'd0;
            vx <= 32'd0; vy <= 32'd0; vz <= 32'd0;
            cx <= 32'd0; cy <= 32'd0; cz <= 32'd0; cw <= 32'h3F80_0000; inv_w <= 32'h3F80_0000;
            clip_in_reg <= 1'b1;
            sx_f <= 32'd0; sy_f <= 32'd0; sz_f <= 32'd0;
            tu_f <= 32'd0; tv_f <= 32'd0;
            tc_idx <= 3'd0; tc_src_u <= 32'd0; tc_src_v <= 32'd0; tc_src_z <= 32'h3F80_0000; tc_vs_scaled <= 1'b0;
            enx <= 32'd0; eny <= 32'd0; enz <= 32'h3F80_0000;
            ldx <= 32'd0; ldy <= 32'd0; ldz <= 32'd0; l_col_r <= 32'd0;
            l_dist2 <= 32'd0; l_rsq_y <= 32'h3F80_0000; l_atten <= 32'h3F80_0000;
            l_k0 <= 32'h3F80_0000; l_k1 <= 32'd0; l_k2 <= 32'd0;
            l_is_spec <= 1'b0; l_use_atten <= 1'b0; l_chan <= 2'd0;
            l_idx <= 3'd0; l_mask <= 8'd0;
            lit0_r <= 11'd255; lit0_g <= 11'd255; lit0_b <= 11'd255; lit0_a <= 11'd255;
            lit1_r <= 11'd255; lit1_g <= 11'd255; lit1_b <= 11'd255; lit1_a <= 11'd255;
            mat0_r <= 8'hFF; mat0_g <= 8'hFF; mat0_b <= 8'hFF; mat0_a <= 8'hFF;
            mat1_r <= 8'hFF; mat1_g <= 8'hFF; mat1_b <= 8'hFF; mat1_a <= 8'hFF;
            u_scale_f <= 32'h4280_0000; v_scale_f <= 32'h4280_0000;
        end else begin
            fp_start        <= 1'b0;
            clip_resp_valid <= 1'b0;

            if (vout_valid_reg && vtx_out_ready)
                vout_valid_reg <= 1'b0;

            case (xst)
                X_IDLE: begin
                    if (clip_req_valid) begin
                        // 5-plane homogeneous edge clip request from CP:
                        //   0: Near (cz + cw), 1: Left (cx + 4*cw), 2: Right (4*cw - cx),
                        //   3: Bottom (cy + 4*cw), 4: Top (4*cw - cy)
                        is_clip_mode <= 1'b1;
                        cl_plane     <= clip_plane;
                        cl_a         <= clip_v_in;
                        cl_b         <= clip_v_out;
                        fp_start     <= 1'b1; fp_op <= FP_OP_ADD;
                        case (clip_plane)
                            3'd1: begin fp_a <= clip_v_in.cx;             fp_b <= fp32_mul4(clip_v_in.cw); end
                            3'd2: begin fp_a <= fp32_mul4(clip_v_in.cw);  fp_b <= {~clip_v_in.cx[31], clip_v_in.cx[30:0]}; end
                            3'd3: begin fp_a <= clip_v_in.cy;             fp_b <= fp32_mul4(clip_v_in.cw); end
                            3'd4: begin fp_a <= fp32_mul4(clip_v_in.cw);  fp_b <= {~clip_v_in.cy[31], clip_v_in.cy[30:0]}; end
                            default: begin fp_a <= clip_v_in.cz;          fp_b <= clip_v_in.cw; end
                        endcase
                        xst          <= X_CL_DA;
                    end else if (vtx_in_valid && !vout_valid_reg) begin
                        is_clip_mode <= 1'b0;
                        vin          <= vtx_in;
                        if (vtx_in.is_raw_screen) begin
                            // Phase-1 legacy direct screen-space vertex bypass (1-cycle!)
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
                            // Material colors (Channel 0 & Channel 1)
                            mat0_r <= xf_col0_ctrl[0] ? vtx_in.r  : xf_mat0[31:24];
                            mat0_g <= xf_col0_ctrl[0] ? vtx_in.g  : xf_mat0[23:16];
                            mat0_b <= xf_col0_ctrl[0] ? vtx_in.b  : xf_mat0[15:8];
                            mat0_a <= xf_alp0_ctrl[0] ? vtx_in.a  : xf_mat0[7:0];
                            mat1_r <= xf_col1_ctrl[0] ? vtx_in.r1 : xf_mat1[31:24];
                            mat1_g <= xf_col1_ctrl[0] ? vtx_in.g1 : xf_mat1[23:16];
                            mat1_b <= xf_col1_ctrl[0] ? vtx_in.b1 : xf_mat1[15:8];
                            mat1_a <= xf_alp1_ctrl[0] ? vtx_in.a1 : xf_mat1[7:0];
                            vout_reg <= '0;
                            xst      <= X_MV_PRE;
                        end
                    end
                end

                // ---- ModelView 3x4 ----
                X_MV_PRE: begin fp_start <= 1'b1; fp_op <= FP_OP_MUL; fp_a <= xf_ram_q; fp_b <= vin.pos_x; xst <= X_MV_X0; end
                X_MV_X0: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_y; xst<=X_MV_X1; end
                X_MV_X1: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_MV_X2; end
                X_MV_X2: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_z; xst<=X_MV_X3; end
                X_MV_X3: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_MV_X4; end
                X_MV_X4: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=xf_ram_q; xst<=X_MV_X5; end
                X_MV_X5: if (fp_done) begin vx <= fp_res;  fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_x; xst<=X_MV_Y0; end

                X_MV_Y0: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_y; xst<=X_MV_Y1; end
                X_MV_Y1: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_MV_Y2; end
                X_MV_Y2: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_z; xst<=X_MV_Y3; end
                X_MV_Y3: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_MV_Y4; end
                X_MV_Y4: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=xf_ram_q; xst<=X_MV_Y5; end
                X_MV_Y5: if (fp_done) begin vy <= fp_res;  fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_x; xst<=X_MV_Z0; end

                X_MV_Z0: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_y; xst<=X_MV_Z1; end
                X_MV_Z1: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_MV_Z2; end
                X_MV_Z2: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=vin.pos_z; xst<=X_MV_Z3; end
                X_MV_Z3: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_MV_Z4; end
                X_MV_Z4: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=xf_ram_q; xst<=X_MV_Z5; end
                X_MV_Z5: if (fp_done) begin
                    vz <= fp_res;
                    fp_start <= 1; fp_op <= FP_OP_MUL; fp_a <= proj_p[0]; fp_b <= vx;
                    xst <= X_PRJ_X0;
                end

                // ---- Projection & Near-Plane Clip Flag ----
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
                        cw          <= 32'h3F80_0000;
                        inv_w       <= 32'h3F80_0000;
                        clip_in_reg <= 1'b1;
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=cx; fp_b<=vp_wd; xst<=X_VP_X0;
                    end else begin
                        // Authentic clip-space cw = -vz (unclamped for near-plane clipper!)
                        cw       <= {~vz[31], vz[30:0]};
                        fp_start <= 1; fp_op <= FP_OP_ADD;
                        fp_a     <= fp_res;
                        fp_b     <= {~vz[31], vz[30:0]};
                        xst      <= X_CLIP_CHK;
                    end
                end

                X_CLIP_CHK: if (fp_done) begin
                    // Inside near plane iff (cz + cw >= 0) && (cw > ~6e-5)
                    clip_in_reg <= (!fp_res[31] || (fp_res[30:0] == 31'd0)) && (!cw[31]) && (cw[30:23] >= 8'd113);
                    // Guard reciprocal input if vertex is behind near plane (clipper will re-project clipped verts)
                    fp_start <= 1; fp_op <= FP_OP_RCP;
                    fp_a     <= (cw[31] || cw[30:23] < 8'd113) ? 32'h3C23_D70A : cw;
                    xst      <= X_RCP_W;
                end

                // ---- Perspective Divide & Viewport (shared by normal XF & near-plane clipper) ----
                X_RCP_W: if (fp_done) begin inv_w <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=cx; fp_b<=fp_res; xst<=X_NDC_X; end
                X_NDC_X: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=vp_wd; xst<=X_VP_X0; end
                X_VP_X0: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=vp_xorig; fp_b<=neg_sc_off_x; xst<=X_VP_X1; end
                X_VP_X1: if (fp_done) begin tmp <= fp_res; fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_NDC_Y; end

                X_NDC_Y: if (fp_done) begin
                    sx_f <= fp_res;
                    if (proj_ortho && !is_clip_mode) begin
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=cy; fp_b<=vp_ht; xst<=X_VP_Y0;
                    end else begin
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=cy; fp_b<=inv_w; xst<=X_VP_Y0;
                    end
                end
                X_VP_Y0: if (fp_done) begin
                    if (proj_ortho && !is_clip_mode) begin
                        acc <= fp_res; fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=vp_yorig; fp_b<=neg_sc_off_y; xst<=X_VP_Y1;
                    end else begin
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=vp_ht; xst<=X_VP_Y1;
                    end
                end
                X_VP_Y1: if (fp_done) begin
                    if (proj_ortho && !is_clip_mode) begin
                        fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_NDC_Z;
                    end else begin
                        acc <= fp_res; fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=vp_yorig; fp_b<=neg_sc_off_y; xst<=X_NDC_Z;
                    end
                end

                X_NDC_Z: if (fp_done) begin
                    if (proj_ortho && !is_clip_mode) begin
                        sy_f <= fp_res;
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=cz; fp_b<=vp_zrange; xst<=X_VP_Z0;
                    end else begin
                        fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_VP_Z0;
                    end
                end
                X_VP_Z0: if (fp_done) begin
                    if (proj_ortho && !is_clip_mode) begin
                        fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=vp_zfar; xst<=X_VP_Z2;
                    end else begin
                        sy_f <= fp_res;
                        fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=cz; fp_b<=inv_w; xst<=X_VP_Z1;
                    end
                end
                X_VP_Z1: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=vp_zrange; xst<=X_VP_Z2; end
                X_VP_Z2: if (fp_done) begin
                    if (proj_ortho && !is_clip_mode) begin
                        sz_f   <= fp_res;
                        tc_idx <= 3'd0;
                        xst    <= X_TC_START;
                    end else begin
                        fp_start <= 1; fp_op <= FP_OP_ADD; fp_a <= fp_res; fp_b <= vp_zfar;
                        tc_idx   <= 3'd0;
                        xst      <= is_clip_mode ? X_CL_EMIT : X_TC_START;
                    end
                end

                // ---- Multi-TexCoord0..7 Transform + STQ + DualTex + Scale Loop (Dolphin TransformUnit.cpp) ----
                X_TC_START: begin
                    if (tc_idx == 3'd0 && !proj_ortho && !fp_done) begin
                        // Wait for sz_f addition from X_VP_Z2
                    end else begin
                        if (tc_idx == 3'd0 && !proj_ortho) sz_f <= fp_res;
                        tm_base      <= {vin.tex_mtx[tc_idx], 2'b00};
                        ptm_base     <= {xf_postmtx_info[tc_idx][5:0], 2'b00};
                        tc_proj      <= xf_texmtx_info[tc_idx][1];
                        tc_dual      <= xf_dualtex_en && (xf_postmtx_info[tc_idx][5:0] != 6'd61);
                        tc_in_post   <= 1'b0;
                        tc_vs_scaled <= 1'b0;
                        u_sc_i        = su_scale_valid[tc_idx] ? (su_ssize_m1[tc_idx] + 16'd1) : {5'd0, map_width[tc_idx]};
                        v_sc_i        = su_scale_valid[tc_idx] ? (su_tsize_m1[tc_idx] + 16'd1) : {5'd0, map_height[tc_idx]};
                        u_scale_f    <= u16_to_fp32(u_sc_i);
                        v_scale_f    <= u16_to_fp32(v_sc_i);
                        tc_src_sel    = xf_texmtx_info[tc_idx][10:7];
                        case (tc_src_sel)
                            // Dolphin TransformUnit.cpp: SourceRow::Geom uses object-space vin.x/y/z (NOT view-space vx/vy/vz!)
                            4'd0: begin tc_src_u <= vin.pos_x; tc_src_v <= vin.pos_y; tc_src_z <= xf_texmtx_info[tc_idx][2] ? vin.pos_z : 32'h3F80_0000; end
                            4'd1: begin tc_src_u <= vin.nrm_x; tc_src_v <= vin.nrm_y; tc_src_z <= xf_texmtx_info[tc_idx][2] ? vin.nrm_z : 32'h3F80_0000; end
                            default: begin
                                tc_src_u <= vin.tex_u[tc_src_sel >= 4'd5 && tc_src_sel <= 4'd12 ? 3'(tc_src_sel - 4'd5) : tc_idx];
                                tc_src_v <= vin.tex_v[tc_src_sel >= 4'd5 && tc_src_sel <= 4'd12 ? 3'(tc_src_sel - 4'd5) : tc_idx];
                                tc_src_z <= 32'h3F80_0000;
                            end
                        endcase
                        xst <= X_TC_U0;
                    end
                end

                // 1-cycle BRAM lookahead for DualTex post-matrix [ptm_base + 0]
                X_TC_P_PRE: begin
                    xst <= X_TC_U0;
                end

                X_TC_U0: begin
                    if (!tc_in_post && (vin.tex_mtx[tc_idx] == 6'd60)) begin
                        tu_f <= tc_src_u;
                        tv_f <= tc_src_v;
                        tq_f <= tc_src_z;
                        if (tc_dual) begin
                            tc_in_post <= 1'b1;
                            xst        <= X_TC_P_PRE;
                        end else begin
                            fp_start <= 1; fp_op <= FP_OP_MUL; fp_a <= tc_src_u; fp_b <= u_scale_f;
                            xst      <= X_TC_US;
                        end
                    end else begin
                        fp_start <= 1; fp_op <= FP_OP_MUL; fp_a <= xf_ram_q; fp_b <= tc_src_u;
                        xst      <= X_TC_U1;
                    end
                end
                X_TC_U1:  if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=tc_src_v; xst<=X_TC_U2; end
                X_TC_U2:  if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_TC_U2B; end
                X_TC_U2B: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=tc_src_z; xst<=X_TC_U2C; end
                X_TC_U2C: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_TC_U3; end
                X_TC_U3:  if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=xf_ram_q; xst<=X_TC_U4; end
                X_TC_U4:  if (fp_done) begin tu_f <= fp_res; xst <= X_TC_V0; end

                X_TC_V0:  begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=tc_src_u; xst<=X_TC_V1; end
                X_TC_V1:  if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=tc_src_v; xst<=X_TC_V2; end
                X_TC_V2:  if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_TC_V2B; end
                X_TC_V2B: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=tc_src_z; xst<=X_TC_V2C; end
                X_TC_V2C: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_TC_V3; end
                X_TC_V3:  if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=xf_ram_q; xst<=X_TC_V4; end
                X_TC_V4:  if (fp_done) begin
                    tv_f <= fp_res;
                    if (tc_proj || tc_in_post) begin
                        xst <= X_TC_Q0;
                    end else if (tc_dual) begin
                        tc_in_post <= 1'b1;
                        tc_src_u   <= tu_f;
                        tc_src_v   <= fp_res;
                        tc_src_z   <= 32'h3F80_0000;
                        xst        <= X_TC_P_PRE;
                    end else begin
                        fp_start <= 1; fp_op <= FP_OP_MUL; fp_a <= tu_f; fp_b <= u_scale_f;
                        xst      <= X_TC_US;
                    end
                end

                // Row 2 (Q) for STQ projective texgen or DualTex 3x4 post-transform matrix
                X_TC_Q0:  begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=tc_src_u; xst<=X_TC_Q1; end
                X_TC_Q1:  if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=tc_src_v; xst<=X_TC_Q2; end
                X_TC_Q2:  if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_TC_Q2B; end
                X_TC_Q2B: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=xf_ram_q; fp_b<=tc_src_z; xst<=X_TC_Q2C; end
                X_TC_Q2C: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_TC_Q3; end
                X_TC_Q3:  if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=fp_res; fp_b<=xf_ram_q; xst<=X_TC_Q4; end
                X_TC_Q4:  if (fp_done) begin
                    tq_f <= fp_res;
                    if (tc_dual && !tc_in_post) begin
                        tc_in_post <= 1'b1;
                        tc_src_u   <= tu_f;
                        tc_src_v   <= tv_f;
                        tc_src_z   <= fp_res;
                        xst        <= X_TC_P_PRE;
                    end else if (fp_res[30:23] == 8'd0) begin
                        // Q == 0: pass un-divided (s, t) directly to scale (matches Dolphin TransformUnit)
                        fp_start <= 1; fp_op <= FP_OP_MUL; fp_a <= tu_f; fp_b <= u_scale_f;
                        xst      <= X_TC_US;
                    end else begin
                        fp_start <= 1; fp_op <= FP_OP_RCP; fp_a <= fp_res;
                        xst      <= X_TC_DIV_Q;
                    end
                end
                X_TC_DIV_Q: if (fp_done) begin
                    inv_q    <= fp_res;
                    fp_start <= 1; fp_op <= FP_OP_MUL; fp_a <= tu_f; fp_b <= fp_res;
                    xst      <= X_TC_DIV_U;
                end
                X_TC_DIV_U: if (fp_done) begin
                    tu_f     <= fp_res;
                    fp_start <= 1; fp_op <= FP_OP_MUL; fp_a <= tv_f; fp_b <= inv_q;
                    xst      <= X_TC_DIV_V;
                end
                X_TC_DIV_V: if (fp_done) begin
                    tv_f     <= fp_res;
                    fp_start <= 1; fp_op <= FP_OP_MUL; fp_a <= tu_f; fp_b <= u_scale_f;
                    xst      <= X_TC_US;
                end

                X_TC_US: if (fp_done) begin
                    tu_f     <= fp_res;
                    fp_start <= 1; fp_op <= FP_OP_MUL; fp_a <= tv_f; fp_b <= v_scale_f;
                    xst      <= X_TC_VS;
                end

                X_TC_VS: if (fp_done) begin
                    fx_u = fp32_to_fixed(tu_f,   4'd4);
                    fx_v = fp32_to_fixed(fp_res, 4'd4);
                    if (fx_u < -26'sd8388608)     vout_reg.u[tc_idx] <= 24'h80_0000;
                    else if (fx_u > 26'sd8388607) vout_reg.u[tc_idx] <= 24'h7F_FFFF;
                    else                          vout_reg.u[tc_idx] <= fx_u[23:0];
                    if (fx_v < -26'sd8388608)     vout_reg.v[tc_idx] <= 24'h80_0000;
                    else if (fx_v > 26'sd8388607) vout_reg.v[tc_idx] <= 24'h7F_FFFF;
                    else                          vout_reg.v[tc_idx] <= fx_v[23:0];
                    if ({1'b0, tc_idx} + 4'd1 < active_texgens) begin
                        tc_idx <= tc_idx + 3'd1;
                        xst    <= X_TC_START;
                    end else begin
                        lit0_r <= 11'd255; lit0_g <= 11'd255; lit0_b <= 11'd255; lit0_a <= 11'd255;
                        lit1_r <= 11'd255; lit1_g <= 11'd255; lit1_b <= 11'd255; lit1_a <= 11'd255;
                        if (!xf_col0_ctrl[1] && !xf_col1_ctrl[1] && !xf_alp0_ctrl[1] && !xf_alp1_ctrl[1]) begin
                            xst <= X_EMIT;
                        end else begin
                            fp_start <= 1; fp_op <= FP_OP_MUL; fp_a <= xf_ram_q; fp_b <= vin.nrm_x;
                            xst      <= X_NRM_X1;
                        end
                    end
                end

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
                X_LGT_DY: if (fp_done) begin
                    enz    <= fp_res;
                    if (xf_col0_ctrl[1])      l_chan <= 2'd0;
                    else if (xf_col1_ctrl[1]) l_chan <= 2'd1;
                    else if (xf_alp0_ctrl[1]) l_chan <= 2'd2;
                    else                      l_chan <= 2'd3;
                    xst    <= X_LGT_CHAN_INIT;
                end

                // ---- 4-Channel Lighting Loop (COLOR0, COLOR1, ALPHA0, ALPHA1) ----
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
                    l_idx <= 3'd0;
                    xst   <= X_LGT_CHECK;
                end

                X_LGT_CHECK: begin
                    if (l_mask == 8'd0) begin
                        if ((l_chan < 2'd1) && xf_col1_ctrl[1])      begin l_chan <= 2'd1; xst <= X_LGT_CHAN_INIT; end
                        else if ((l_chan < 2'd2) && xf_alp0_ctrl[1]) begin l_chan <= 2'd2; xst <= X_LGT_CHAN_INIT; end
                        else if ((l_chan < 2'd3) && xf_alp1_ctrl[1]) begin l_chan <= 2'd3; xst <= X_LGT_CHAN_INIT; end
                        else                                         xst <= X_EMIT;
                    end else if (!l_mask[l_idx]) begin
                        if (l_idx == 3'd7) begin
                            if ((l_chan < 2'd1) && xf_col1_ctrl[1])      begin l_chan <= 2'd1; xst <= X_LGT_CHAN_INIT; end
                            else if ((l_chan < 2'd2) && xf_alp0_ctrl[1]) begin l_chan <= 2'd2; xst <= X_LGT_CHAN_INIT; end
                            else if ((l_chan < 2'd3) && xf_alp1_ctrl[1]) begin l_chan <= 2'd3; xst <= X_LGT_CHAN_INIT; end
                            else                                         xst <= X_EMIT;
                        end else begin
                            l_idx <= l_idx + 3'd1;
                        end
                    end else begin
                        // Flipper XF_COLORxCNTRL: bit 9 = attn_en, bit 10 = attn_sel (0=SPEC, 1=SPOT/DIST)
                        l_is_spec   <= (cur_col_ctrl[10:9] == 2'b01);
                        l_use_atten <= (cur_col_ctrl[10:9] == 2'b11);
                        l_atten     <= 32'h3F80_0000;
                        xst         <= X_LGT_LOAD0;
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
                        fp_start <= 1; fp_op <= FP_OP_ADD; fp_a <= ldx; fp_b <= {~vx[31], vx[30:0]};
                        xst      <= X_LGT_SUBX;
                    end
                end
                X_LGT_SUBX: if (fp_done) begin ldx <= fp_res; fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=ldy; fp_b<={~vy[31], vy[30:0]}; xst<=X_LGT_SUBY; end
                X_LGT_SUBY: if (fp_done) begin ldy <= fp_res; fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=ldz; fp_b<={~vz[31], vz[30:0]}; xst<=X_LGT_SUBZ; end
                X_LGT_SUBZ: if (fp_done) begin ldz <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=ldx; fp_b<=ldx; xst<=X_LGT_SQX; end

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
                        l_rsq_y <= 32'h5F37_59DF - {1'b0, fp_res[31:1]};
                        xst     <= X_LGT_RSQ0;
                    end
                end
                X_LGT_RSQ0: begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=l_rsq_y; fp_b<=l_rsq_y; xst<=X_LGT_RSQ1; end
                X_LGT_RSQ1: if (fp_done) begin tmp<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=l_dist2; fp_b<=32'h3F00_0000; xst<=X_LGT_RSQ2; end
                X_LGT_RSQ2: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=tmp; xst<=X_LGT_RSQ3; end
                X_LGT_RSQ3: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=32'h3FC0_0000; fp_b<={~fp_res[31], fp_res[30:0]}; xst<=X_LGT_RSQ4; end
                X_LGT_RSQ4: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=l_rsq_y; fp_b<=fp_res; xst<=X_LGT_RSQ5; end
                X_LGT_RSQ5: if (fp_done) begin
                    l_rsq_y <= fp_res;
                    if (l_use_atten) xst <= X_LGT_ATT_K0;
                    else             xst <= X_LGT_DOT0;
                end

                // Point light distance attenuation: 1 / (k0 + k1*dist + k2*dist2)
                // Load k0, k1, k2 in 3 consecutive 1-cycle states before FP ops so xf_ram_q is never clobbered!
                X_LGT_ATT_K0:  begin l_k0 <= xf_ram_q; xst <= X_LGT_ATT_K1; end
                X_LGT_ATT_K1:  begin l_k1 <= xf_ram_q; xst <= X_LGT_ATT_K2; end
                X_LGT_ATT_K2:  begin l_k2 <= xf_ram_q; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=l_dist2; fp_b<=l_rsq_y; xst<=X_LGT_ATT_D; end
                X_LGT_ATT_D:   if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=l_k1; fp_b<=fp_res; xst<=X_LGT_ATT_K1M; end
                X_LGT_ATT_K1M: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=l_k0; fp_b<=fp_res; xst<=X_LGT_ATT_K1A; end
                X_LGT_ATT_K1A: if (fp_done) begin acc <= fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=l_k2; fp_b<=l_dist2; xst<=X_LGT_ATT_K2M; end
                X_LGT_ATT_K2M: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_LGT_ATT_K2A; end
                X_LGT_ATT_K2A: if (fp_done) begin
                    if (fp_res[31] || fp_res[30:23] < 8'd127) begin
                        l_atten <= 32'h3F80_0000;
                        xst     <= X_LGT_DOT0;
                    end else begin
                        fp_start <= 1; fp_op <= FP_OP_RCP; fp_a <= fp_res; xst <= X_LGT_ATT_RCP;
                    end
                end
                X_LGT_ATT_RCP: if (fp_done) begin l_atten <= fp_res; xst <= X_LGT_DOT0; end

                // dot = (enx*ldx + eny*ldy + enz*ldz) * inv_dist * l_atten
                X_LGT_DOT0: begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=enx; fp_b<=ldx; xst<=X_LGT_DOT1; end
                X_LGT_DOT1: if (fp_done) begin acc<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=eny; fp_b<=ldy; xst<=X_LGT_DOT2; end
                X_LGT_DOT2: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_LGT_DOT3; end
                X_LGT_DOT3: if (fp_done) begin acc<=fp_res; fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=enz; fp_b<=ldz; xst<=X_LGT_DOT4; end
                X_LGT_DOT4: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=acc; fp_b<=fp_res; xst<=X_LGT_NORM; end
                X_LGT_NORM: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=l_rsq_y; xst<=X_LGT_ATT_MUL; end
                X_LGT_ATT_MUL: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=l_atten; xst<=X_LGT_ACCUM; end

                X_LGT_ACCUM: if (fp_done) begin
                    dot_q8 = fp32_to_fixed(fp_res, 4'd8);
                    if (cur_col_ctrl[8:7] == 2'd0) begin
                        dot_clamped = 9'd256;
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
                    l_ca = l_col_word[7:0];
                    case (l_chan)
                        2'd0: begin
                            lit0_r <= lit0_r + {3'd0, 8'((17'(l_cr) * 17'(dot_clamped)) >> 8)};
                            lit0_g <= lit0_g + {3'd0, 8'((17'(l_cg) * 17'(dot_clamped)) >> 8)};
                            lit0_b <= lit0_b + {3'd0, 8'((17'(l_cb) * 17'(dot_clamped)) >> 8)};
                        end
                        2'd1: begin
                            lit1_r <= lit1_r + {3'd0, 8'((17'(l_cr) * 17'(dot_clamped)) >> 8)};
                            lit1_g <= lit1_g + {3'd0, 8'((17'(l_cg) * 17'(dot_clamped)) >> 8)};
                            lit1_b <= lit1_b + {3'd0, 8'((17'(l_cb) * 17'(dot_clamped)) >> 8)};
                        end
                        2'd2: begin
                            lit0_a <= lit0_a + {3'd0, 8'((17'(l_ca) * 17'(dot_clamped)) >> 8)};
                        end
                        default: begin
                            lit1_a <= lit1_a + {3'd0, 8'((17'(l_ca) * 17'(dot_clamped)) >> 8)};
                        end
                    endcase
                    if (l_idx == 3'd7) begin
                        if ((l_chan < 2'd1) && xf_col1_ctrl[1])      begin l_chan <= 2'd1; xst <= X_LGT_CHAN_INIT; end
                        else if ((l_chan < 2'd2) && xf_alp0_ctrl[1]) begin l_chan <= 2'd2; xst <= X_LGT_CHAN_INIT; end
                        else if ((l_chan < 2'd3) && xf_alp1_ctrl[1]) begin l_chan <= 2'd3; xst <= X_LGT_CHAN_INIT; end
                        else                                         xst <= X_EMIT;
                    end else begin
                        l_idx <= l_idx + 3'd1;
                        xst   <= X_LGT_CHECK;
                    end
                end

                X_EMIT: begin
                    logic [7:0] out_r0, out_g0, out_b0, out_a0;
                    logic [7:0] out_r1, out_g1, out_b1, out_a1;
                    fx_x = fp32_to_fixed(sx_f, 4'd0);
                    fx_y = fp32_to_fixed(sy_f, 4'd0);
                    fx_z = fp32_to_fixed(sz_f, 4'd0);

                    if (fx_x < -26'sd8192)     vout_reg.x <= -16'sd8192;
                    else if (fx_x > 26'sd8191) vout_reg.x <=  16'sd8191;
                    else                       vout_reg.x <= fx_x[15:0];

                    if (fx_y < -26'sd8192)     vout_reg.y <= -16'sd8192;
                    else if (fx_y > 26'sd8191) vout_reg.y <=  16'sd8191;
                    else                       vout_reg.y <= fx_y[15:0];

                    if (fx_z < 26'sd0)              vout_reg.z <= 24'h00_0000;
                    else if (fx_z > 26'sd16777215)  vout_reg.z <= 24'hFF_FFFF;
                    else                            vout_reg.z <= fx_z[23:0];

                    vout_reg.cx      <= cx;
                    vout_reg.cy      <= cy;
                    vout_reg.cz      <= cz;
                    vout_reg.cw      <= cw;
                    vout_reg.inv_w   <= inv_w;
                    vout_reg.clip_in <= clip_in_reg;

                    fin_lr   = (lit0_r > 11'd255) ? 8'd255 : lit0_r[7:0];
                    fin_lg   = (lit0_g > 11'd255) ? 8'd255 : lit0_g[7:0];
                    fin_lb   = (lit0_b > 11'd255) ? 8'd255 : lit0_b[7:0];
                    fin_la   = (lit0_a > 11'd255) ? 8'd255 : lit0_a[7:0];
                    out_r0   = 8'((16'(mat0_r) * (16'(fin_lr) + 16'd1)) >> 8);
                    out_g0   = 8'((16'(mat0_g) * (16'(fin_lg) + 16'd1)) >> 8);
                    out_b0   = 8'((16'(mat0_b) * (16'(fin_lb) + 16'd1)) >> 8);
                    out_a0   = 8'((16'(mat0_a) * (16'(fin_la) + 16'd1)) >> 8);
                    vout_reg.r <= out_r0; vout_reg.g <= out_g0; vout_reg.b <= out_b0; vout_reg.a <= out_a0;

                    fin_lr   = (lit1_r > 11'd255) ? 8'd255 : lit1_r[7:0];
                    fin_lg   = (lit1_g > 11'd255) ? 8'd255 : lit1_g[7:0];
                    fin_lb   = (lit1_b > 11'd255) ? 8'd255 : lit1_b[7:0];
                    fin_la   = (lit1_a > 11'd255) ? 8'd255 : lit1_a[7:0];
                    out_r1   = 8'((16'(mat1_r) * (16'(fin_lr) + 16'd1)) >> 8);
                    out_g1   = 8'((16'(mat1_g) * (16'(fin_lg) + 16'd1)) >> 8);
                    out_b1   = 8'((16'(mat1_b) * (16'(fin_lb) + 16'd1)) >> 8);
                    out_a1   = 8'((16'(mat1_a) * (16'(fin_la) + 16'd1)) >> 8);
                    vout_reg.r1 <= out_r1; vout_reg.g1 <= out_g1; vout_reg.b1 <= out_b1; vout_reg.a1 <= out_a1;

                    if (any_srtg) begin
                        tc_idx <= 3'd0;
                        xst    <= X_EMIT_SRTG;
                    end else begin
                        vout_valid_reg <= 1'b1;
                        xst            <= X_IDLE;
                    end
                end

                // Sequential GX_TG_SRTG (shares 1 multiplier pair across tc_idx=0..7 instead of 32 DSPs!)
                X_EMIT_SRTG: begin
                    logic [15:0] su_k, sv_k;
                    logic [7:0]  sr_c, sg_c;
                    logic [23:0] srtg_u, srtg_v;
                    if (xf_texmtx_info[tc_idx][6:4] == 3'd2 || xf_texmtx_info[tc_idx][6:4] == 3'd3) begin
                        su_k = su_scale_valid[tc_idx] ? (su_ssize_m1[tc_idx] + 16'd1) : {5'd0, map_width[tc_idx]};
                        sv_k = su_scale_valid[tc_idx] ? (su_tsize_m1[tc_idx] + 16'd1) : {5'd0, map_height[tc_idx]};
                        sr_c = (xf_texmtx_info[tc_idx][6:4] == 3'd2) ? vout_reg.r  : vout_reg.r1;
                        sg_c = (xf_texmtx_info[tc_idx][6:4] == 3'd2) ? vout_reg.g  : vout_reg.g1;
                        srtg_u = (24'(sr_c) * 24'(su_k)) >> 4;
                        srtg_v = (24'(sg_c) * 24'(sv_k)) >> 4;
                        vout_reg.u[tc_idx] <= srtg_u;
                        vout_reg.v[tc_idx] <= srtg_v;
                    end
                    if (tc_idx == 3'd7) begin
                        vout_valid_reg <= 1'b1;
                        xst            <= X_IDLE;
                    end else begin
                        tc_idx <= tc_idx + 3'd1;
                    end
                end

                // ---- Shared FP32 5-Plane Edge Clipping Sub-FSM ----
                X_CL_DA: if (fp_done) begin
                    cl_da <= fp_res;
                    fp_start <= 1; fp_op <= FP_OP_ADD;
                    case (cl_plane)
                        3'd1: begin fp_a <= cl_b.cx;            fp_b <= fp32_mul4(cl_b.cw); end
                        3'd2: begin fp_a <= fp32_mul4(cl_b.cw); fp_b <= {~cl_b.cx[31], cl_b.cx[30:0]}; end
                        3'd3: begin fp_a <= cl_b.cy;            fp_b <= fp32_mul4(cl_b.cw); end
                        3'd4: begin fp_a <= fp32_mul4(cl_b.cw); fp_b <= {~cl_b.cy[31], cl_b.cy[30:0]}; end
                        default: begin fp_a <= cl_b.cz;         fp_b <= cl_b.cw; end
                    endcase
                    xst <= X_CL_DB;
                end
                X_CL_DB: if (fp_done) begin
                    cl_db <= fp_res;
                    fp_start <= 1; fp_op <= FP_OP_ADD; fp_a <= cl_da; fp_b <= {~fp_res[31], fp_res[30:0]}; xst <= X_CL_DEN;
                end
                X_CL_DEN: if (fp_done) begin
                    fp_start <= 1; fp_op <= FP_OP_RCP;
                    fp_a     <= (fp_res[30:23] < 8'd100) ? 32'h3F80_0000 : fp_res;
                    xst      <= X_CL_RCP;
                end
                X_CL_RCP: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=cl_da; fp_b<=fp_res; xst<=X_CL_T; end
                X_CL_T: if (fp_done) begin
                    if (fp_res[31])                         cl_t <= 32'h0000_0000;
                    else if (fp_res[30:0] > 31'h3F80_0000)  cl_t <= 32'h3F80_0000;
                    else                                    cl_t <= fp_res;
                    dot_q8 = fp32_to_fixed(fp_res, 4'd8);
                    cl_tq8 <= (dot_q8 <= 26'sd0) ? 9'd0 : (dot_q8 >= 26'sd256) ? 9'd256 : dot_q8[8:0];
                    fp_start <= 1; fp_op <= FP_OP_ADD; fp_a <= cl_b.cx; fp_b <= {~cl_a.cx[31], cl_a.cx[30:0]}; xst <= X_CL_DX;
                end
                X_CL_DX: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=cl_t; xst<=X_CL_MX; end
                X_CL_MX: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=cl_a.cx; fp_b<=fp_res; xst<=X_CL_AX; end
                X_CL_AX: if (fp_done) begin cx<=fp_res; fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=cl_b.cy; fp_b<={~cl_a.cy[31], cl_a.cy[30:0]}; xst<=X_CL_DY; end

                X_CL_DY: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=cl_t; xst<=X_CL_MY; end
                X_CL_MY: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=cl_a.cy; fp_b<=fp_res; xst<=X_CL_AY; end
                X_CL_AY: if (fp_done) begin cy<=fp_res; fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=cl_b.cz; fp_b<={~cl_a.cz[31], cl_a.cz[30:0]}; xst<=X_CL_DZ; end

                X_CL_DZ: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=cl_t; xst<=X_CL_MZ; end
                X_CL_MZ: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=cl_a.cz; fp_b<=fp_res; xst<=X_CL_AZ; end
                X_CL_AZ: if (fp_done) begin cz<=fp_res; fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=cl_b.cw; fp_b<={~cl_a.cw[31], cl_a.cw[30:0]}; xst<=X_CL_DW; end

                X_CL_DW: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_MUL; fp_a<=fp_res; fp_b<=cl_t; xst<=X_CL_MW; end
                X_CL_MW: if (fp_done) begin fp_start<=1; fp_op<=FP_OP_ADD; fp_a<=cl_a.cw; fp_b<=fp_res; xst<=X_CL_AW; end
                X_CL_AW: if (fp_done) begin
                    logic [31:0] cw_safe;
                    cw_safe   = (fp_res[31] || fp_res[30:23] < 8'd113) ? 32'h3C23_D70A : fp_res;
                    cw       <= cw_safe;
                    fp_start <= 1; fp_op <= FP_OP_RCP;
                    fp_a     <= cw_safe;
                    xst      <= X_RCP_W;
                end

                X_CL_EMIT: if (fp_done) begin
                    fx_x = fp32_to_fixed(sx_f,   4'd0);
                    fx_y = fp32_to_fixed(sy_f,   4'd0);
                    fx_z = fp32_to_fixed(fp_res, 4'd0);

                    if (fx_x < -26'sd8192)     clip_v_res.x <= -16'sd8192;
                    else if (fx_x > 26'sd8191) clip_v_res.x <=  16'sd8191;
                    else                       clip_v_res.x <= fx_x[15:0];

                    if (fx_y < -26'sd8192)     clip_v_res.y <= -16'sd8192;
                    else if (fx_y > 26'sd8191) clip_v_res.y <=  16'sd8191;
                    else                       clip_v_res.y <= fx_y[15:0];

                    if (fx_z < 26'sd0)              clip_v_res.z <= 24'h00_0000;
                    else if (fx_z > 26'sd16777215)  clip_v_res.z <= 24'hFF_FFFF;
                    else                            clip_v_res.z <= fx_z[23:0];

                    clip_v_res.cx      <= cx;
                    clip_v_res.cy      <= cy;
                    clip_v_res.cz      <= cz;
                    clip_v_res.cw      <= cw;
                    clip_v_res.inv_w   <= inv_w;
                    clip_v_res.clip_in <= 1'b1;

                    clip_v_res.r  <= lerp8_q8(cl_a.r,  cl_b.r,  cl_tq8);
                    clip_v_res.g  <= lerp8_q8(cl_a.g,  cl_b.g,  cl_tq8);
                    clip_v_res.b  <= lerp8_q8(cl_a.b,  cl_b.b,  cl_tq8);
                    clip_v_res.a  <= lerp8_q8(cl_a.a,  cl_b.a,  cl_tq8);
                    clip_v_res.r1 <= lerp8_q8(cl_a.r1, cl_b.r1, cl_tq8);
                    clip_v_res.g1 <= lerp8_q8(cl_a.g1, cl_b.g1, cl_tq8);
                    clip_v_res.b1 <= lerp8_q8(cl_a.b1, cl_b.b1, cl_tq8);
                    clip_v_res.a1 <= lerp8_q8(cl_a.a1, cl_b.a1, cl_tq8);
                    tc_idx        <= 3'd0;
                    xst           <= X_CL_EMIT_TC;
                end

                // Sequential UV lerp loop (tc_idx=0..7) -> 2 DSPs instead of 32 combinational DSPs!
                X_CL_EMIT_TC: begin
                    clip_v_res.u[tc_idx] <= lerps24_q8(cl_a.u[tc_idx], cl_b.u[tc_idx], cl_tq8);
                    clip_v_res.v[tc_idx] <= lerps24_q8(cl_a.v[tc_idx], cl_b.v[tc_idx], cl_tq8);
                    if (tc_idx == 3'd7) begin
                        clip_resp_valid <= 1'b1;
                        is_clip_mode    <= 1'b0;
                        xst             <= X_IDLE;
                    end else begin
                        tc_idx <= tc_idx + 3'd1;
                    end
                end

                default: xst <= X_IDLE;
            endcase
        end
    end

endmodule
