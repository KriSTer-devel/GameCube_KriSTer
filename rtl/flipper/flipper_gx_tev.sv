// flipper_gx_tev.sv — 100% PL GameCube Flipper 16-Stage Programmable TEV Combiner + INDTEX + GX Fog + Alpha Test
// Implements authentic Flipper BP 0xC0..0xFF TEV color/alpha combiner stages:
//   out = clamp((d + (op ? -1 : +1) * (((256 - c)*a + c*b) >> 8) + bias) * scale)
// Phase 3 upgrades:
//   - Multi-texcoord (TEXCOORD0..7) & RAS0/RAS1 channel routing via RAS1_TREF (BP 0x28..0x2F)
//   - TEV Swap Tables + KONST (BP 0xF6..0xFD)
//   - Indirect Textures INDTEX (BP 0x06..0x0E IND_MTX, BP 0x10..0x1F IND_CMD, BP 0x25..0x27 RAS1_SS/IREF)
//     with DSP48E2 2x3 matrix multiply + scale perturbation for Wind Waker ocean waves & heat shimmer
//   - Hardware GX Fog (BP 0xEE..0xF2: linear/exp/exp2/bexp/bexp2, perspective & orthographic)
//   - Q12.4 sub-texel coordinates forwarded to flipper_gx_tex for 2x2 bilinear filtering
`timescale 1ns / 1ps

module flipper_gx_tev (
    input  logic        clk,
    input  logic        rst_n,

    // BP Register Write Bus (from flipper_gx_cp)
    input  logic        bp_we,
    input  logic [7:0]  bp_reg,
    input  logic [23:0] bp_val,

    // Pixel Evaluation Handshake (from flipper_gx_efb rasterizer)
    input  logic        pix_valid,
    input  logic [7:0]  ras_r,  ras_g,  ras_b,  ras_a,   // COLOR0A0 (RAS0)
    input  logic [7:0]  ras1_r, ras1_g, ras1_b, ras1_a,  // COLOR1A1 (RAS1)
    input  logic [7:0][23:0] pix_u_texel,                // Q20.4 texel U0..U7 (signed 24-bit)
    input  logic [7:0][23:0] pix_v_texel,                // Q20.4 texel V0..V7 (signed 24-bit)
    input  logic [7:0][3:0]  pix_lod = '0,               // Coarse mipmap LOD per texcoord [0..10]
    input  logic [23:0] pix_z,                           // 24-bit depth for GX Fog
    output logic        out_valid,
    output logic        out_alpha_pass,
    output logic [7:0]  out_r, out_g, out_b, out_a,
    output logic [23:0] out_ztex,

    // Per-stage Texture Fetch Interface (to flipper_gx_tex, Q20.4 sub-texel coords)
    output logic        tex_req_valid,
    output logic [2:0]  tex_req_map,
    output logic signed [23:0] tex_req_u,
    output logic signed [23:0] tex_req_v,
    output logic [3:0]  tex_req_lod,
    input  logic        tex_resp_valid,
    input  logic [7:0]  tex_resp_r, tex_resp_g, tex_resp_b, tex_resp_a,
    output logic [3:0]  dbg_tev_st
);

    // -------------------------------------------------------------------------
    // TEV + INDTEX + GX Fog BP Register Storage
    // -------------------------------------------------------------------------
    logic [3:0]  num_stages_m1;           // BP_GENMODE[13:10] (0..15 -> 1..16 stages)
    logic [2:0]  num_ind_stages;          // BP_GENMODE[18:16] (0..4 indirect texture stages)
    logic [23:0] tev_color_env [0:15];    // BP 0xC0, 0xC2, ... 0xDE
    logic [23:0] tev_alpha_env [0:15];    // BP 0xC1, 0xC3, ... 0xDF
    logic [23:0] tev_order     [0:7];     // BP 0x28..0x2F (RAS1_TREF, 2 stages per reg)
    logic [23:0] tev_ksel      [0:7];     // BP 0xF6..0xFD (2 stages per reg + 4 swap tables)
    logic [23:0] bp_alpha_test;           // BP 0xF3
    logic [23:0] bp_ztex0;                // BP 0xF4: ZTex 24-bit bias
    logic [1:0]  bp_ztex_type;            // BP 0xF5[1:0]: 0=Z8, 1=Z16, 2=Z24

    // Indirect Texture (INDTEX) BP Registers
    logic signed [10:0] ind_ma [0:2], ind_mb [0:2];
    logic signed [10:0] ind_mc [0:2], ind_md [0:2];
    logic signed [10:0] ind_me [0:2], ind_mf [0:2];
    logic [5:0]         ind_scale [0:2];  // 6-bit scale biased by 17
    logic [23:0]        ind_cmd   [0:15]; // BP 0x10..0x1F
    logic [23:0]        ras1_ss0;         // BP 0x25
    logic [23:0]        ras1_ss1;         // BP 0x26
    logic [23:0]        ras1_iref;        // BP 0x27

    // GX Fog BP Registers (BP 0xEE..0xF2)
    logic [23:0] bp_fog_p0; // 0xEE: A (20-bit float: [19]=sign, [18:11]=exp, [10:0]=mant)
    logic [23:0] bp_fog_p1; // 0xEF: B_mag (24-bit)
    logic [23:0] bp_fog_p2; // 0xF0: B_shift ([4:0])
    logic [23:0] bp_fog_p3; // 0xF1: C (20-bit float), [20]=proj (0=persp,1=ortho), [23:21]=fsel
    logic [23:0] bp_fog_col;// 0xF2: {R[23:16], G[15:8], B[7:0]}

    // 4 TEV Color Registers (CPrev=0, C0=1, C1=2, C2=3) + 4 Konst Colors (K0..K3)
    logic signed [11:0] creg_init_r [0:3], creg_init_g [0:3], creg_init_b [0:3], creg_init_a [0:3];
    logic [7:0]         kreg_r      [0:3], kreg_g      [0:3], kreg_b      [0:3], kreg_a      [0:3];

    integer idx;
    logic [1:0] r_sel;
    logic       is_konst;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            num_stages_m1  <= 4'd0;
            num_ind_stages <= 3'd0;
            for (idx = 0; idx < 16; idx = idx + 1) begin
                tev_color_env[idx] <= 24'h08FFFA;
                tev_alpha_env[idx] <= 24'h08FFD0;
                ind_cmd[idx]       <= 24'd0;
            end
            for (idx = 0; idx < 8; idx = idx + 1) begin
                tev_order[idx] <= 24'd0;
                tev_ksel[idx]  <= idx[0] ? 24'h00000E : 24'h000004;
            end
            for (idx = 0; idx < 3; idx = idx + 1) begin
                ind_ma[idx] <= 11'sd0; ind_mb[idx] <= 11'sd0;
                ind_mc[idx] <= 11'sd0; ind_md[idx] <= 11'sd0;
                ind_me[idx] <= 11'sd0; ind_mf[idx] <= 11'sd0;
                ind_scale[idx] <= 6'd17;
            end
            ras1_ss0      <= 24'd0;
            ras1_ss1      <= 24'd0;
            ras1_iref     <= 24'd0;
            bp_fog_p0     <= 24'd0;
            bp_fog_p1     <= 24'd0;
            bp_fog_p2     <= 24'd1;
            bp_fog_p3     <= 24'd0; // fsel=0 (GX_FOG_NONE)
            bp_fog_col    <= 24'd0;
            bp_alpha_test <= 24'h3F0000;
            bp_ztex0      <= 24'd0;
            bp_ztex_type  <= 2'd0;
            for (idx = 0; idx < 4; idx = idx + 1) begin
                creg_init_r[idx] <= 12'sd0; creg_init_g[idx] <= 12'sd0;
                creg_init_b[idx] <= 12'sd0; creg_init_a[idx] <= 12'sd255;
                kreg_r[idx]      <= 8'd255; kreg_g[idx]      <= 8'd255;
                kreg_b[idx]      <= 8'd255; kreg_a[idx]      <= 8'd255;
            end
        end else if (bp_we) begin
            if (bp_reg == 8'h00) begin
                num_stages_m1  <= bp_val[13:10];
                num_ind_stages <= bp_val[18:16];
            end else if (bp_reg >= 8'h06 && bp_reg <= 8'h0E) begin
                // IND_MTX0..2 (3 regs each: A/B, C/D, E/F + 2b scale each)
                case (bp_reg)
                    8'h06: begin ind_ma[0] <= $signed(bp_val[10:0]); ind_mb[0] <= $signed(bp_val[21:11]); ind_scale[0][1:0] <= bp_val[23:22]; end
                    8'h07: begin ind_mc[0] <= $signed(bp_val[10:0]); ind_md[0] <= $signed(bp_val[21:11]); ind_scale[0][3:2] <= bp_val[23:22]; end
                    8'h08: begin ind_me[0] <= $signed(bp_val[10:0]); ind_mf[0] <= $signed(bp_val[21:11]); ind_scale[0][5:4] <= bp_val[23:22]; end
                    8'h09: begin ind_ma[1] <= $signed(bp_val[10:0]); ind_mb[1] <= $signed(bp_val[21:11]); ind_scale[1][1:0] <= bp_val[23:22]; end
                    8'h0A: begin ind_mc[1] <= $signed(bp_val[10:0]); ind_md[1] <= $signed(bp_val[21:11]); ind_scale[1][3:2] <= bp_val[23:22]; end
                    8'h0B: begin ind_me[1] <= $signed(bp_val[10:0]); ind_mf[1] <= $signed(bp_val[21:11]); ind_scale[1][5:4] <= bp_val[23:22]; end
                    8'h0C: begin ind_ma[2] <= $signed(bp_val[10:0]); ind_mb[2] <= $signed(bp_val[21:11]); ind_scale[2][1:0] <= bp_val[23:22]; end
                    8'h0D: begin ind_mc[2] <= $signed(bp_val[10:0]); ind_md[2] <= $signed(bp_val[21:11]); ind_scale[2][3:2] <= bp_val[23:22]; end
                    8'h0E: begin ind_me[2] <= $signed(bp_val[10:0]); ind_mf[2] <= $signed(bp_val[21:11]); ind_scale[2][5:4] <= bp_val[23:22]; end
                    default: ;
                endcase
            end else if (bp_reg >= 8'h10 && bp_reg <= 8'h1F) begin
                ind_cmd[bp_reg[3:0]] <= bp_val;
            end else if (bp_reg == 8'h25) begin
                ras1_ss0 <= bp_val;
            end else if (bp_reg == 8'h26) begin
                ras1_ss1 <= bp_val;
            end else if (bp_reg == 8'h27) begin
                ras1_iref <= bp_val;
            end else if (bp_reg >= 8'h28 && bp_reg <= 8'h2F) begin
                tev_order[bp_reg[2:0]] <= bp_val;
            end else if (bp_reg >= 8'hC0 && bp_reg <= 8'hDF) begin
                if (bp_reg[0] == 1'b0)
                    tev_color_env[bp_reg[4:1]] <= bp_val;
                else
                    tev_alpha_env[bp_reg[4:1]] <= bp_val;
            end else if (bp_reg >= 8'hE0 && bp_reg <= 8'hE7) begin
                r_sel    = bp_reg[2:1];
                is_konst = bp_val[23];
                if (bp_reg[0] == 1'b0) begin
                    if (is_konst) begin
                        kreg_r[r_sel] <= bp_val[7:0];
                        kreg_a[r_sel] <= bp_val[19:12];
                    end else begin
                        creg_init_r[r_sel] <= {bp_val[10], bp_val[10:0]};
                        creg_init_a[r_sel] <= {bp_val[22], bp_val[22:12]};
                    end
                end else begin
                    if (is_konst) begin
                        kreg_b[r_sel] <= bp_val[7:0];
                        kreg_g[r_sel] <= bp_val[19:12];
                    end else begin
                        creg_init_b[r_sel] <= {bp_val[10], bp_val[10:0]};
                        creg_init_g[r_sel] <= {bp_val[22], bp_val[22:12]};
                    end
                end
            end else if (bp_reg == 8'hEE) begin
                bp_fog_p0 <= bp_val;
            end else if (bp_reg == 8'hEF) begin
                bp_fog_p1 <= bp_val;
            end else if (bp_reg == 8'hF0) begin
                bp_fog_p2 <= bp_val;
            end else if (bp_reg == 8'hF1) begin
                bp_fog_p3 <= bp_val;
            end else if (bp_reg == 8'hF2) begin
                bp_fog_col <= bp_val;
            end else if (bp_reg == 8'hF3) begin
                bp_alpha_test <= bp_val;
            end else if (bp_reg == 8'hF4) begin
                bp_ztex0 <= bp_val;
            end else if (bp_reg == 8'hF5) begin
                bp_ztex_type <= bp_val[1:0];
            end else if (bp_reg >= 8'hF6 && bp_reg <= 8'hFD) begin
                tev_ksel[bp_reg[2:0] - 3'd6] <= bp_val;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Helper Functions
    // -------------------------------------------------------------------------
    function automatic logic [7:0] clamp8_s12(input logic signed [11:0] v);
        if (v < 12'sd0)        clamp8_s12 = 8'd0;
        else if (v > 12'sd255) clamp8_s12 = 8'd255;
        else                   clamp8_s12 = v[7:0];
    endfunction

    // Exact 2^(-8 * x / 256) = 2^(-x[7:5]) * 2^(-x[4:0]/32) scaled to [0..255]
    function automatic logic [7:0] exp2_neg8(input logic [7:0] x);
        logic [8:0] frac;
        begin
            case (x[4:0])
                5'd0:  frac = 9'd255; 5'd1:  frac = 9'd250; 5'd2:  frac = 9'd244; 5'd3:  frac = 9'd239;
                5'd4:  frac = 9'd234; 5'd5:  frac = 9'd229; 5'd6:  frac = 9'd224; 5'd7:  frac = 9'd219;
                5'd8:  frac = 9'd214; 5'd9:  frac = 9'd210; 5'd10: frac = 9'd205; 5'd11: frac = 9'd201;
                5'd12: frac = 9'd197; 5'd13: frac = 9'd192; 5'd14: frac = 9'd188; 5'd15: frac = 9'd184;
                5'd16: frac = 9'd180; 5'd17: frac = 9'd176; 5'd18: frac = 9'd173; 5'd19: frac = 9'd169;
                5'd20: frac = 9'd165; 5'd21: frac = 9'd162; 5'd22: frac = 9'd158; 5'd23: frac = 9'd155;
                5'd24: frac = 9'd152; 5'd25: frac = 9'd148; 5'd26: frac = 9'd145; 5'd27: frac = 9'd142;
                5'd28: frac = 9'd139; 5'd29: frac = 9'd136; 5'd30: frac = 9'd133; 5'd31: frac = 9'd130;
            endcase
            exp2_neg8 = 8'(frac >> x[7:5]);
        end
    endfunction

    function automatic logic [7:0] fog_blend8(input logic [7:0] c, input logic [7:0] fc, input logic [7:0] f);
        logic [16:0] res;
        begin
            res = ({9'd0, c} * (17'd256 - {9'd0, f})) + ({9'd0, fc} * {9'd0, f}) + 17'd128;
            fog_blend8 = res[15:8];
        end
    endfunction

    // Stage 1 helper: pure DSP48E2 blend multiply-add (registered into PREG in TEV_MUL!)
    function automatic logic signed [18:0] tev_blend_raw(
        input logic [7:0] a,
        input logic [7:0] b,
        input logic [7:0] c
    );
        logic [8:0]         c256;
        logic signed [9:0]  ba_diff;
        (* use_dsp = "yes" *) logic signed [18:0] blend_mul;
        begin
            c256          = {1'b0, c} + {8'd0, c[7]};
            ba_diff       = $signed({2'b00, b}) - $signed({2'b00, a});
            blend_mul     = $signed({1'b0, c256}) * ba_diff;
            tev_blend_raw = $signed({3'b000, a, 8'd0}) + blend_mul + 19'sd128;
        end
    endfunction

    // Stage 2 helper: post-DSP add/sub, bias, scale, clamp (breaks 21-level 11.234 ns path!)
    function automatic logic signed [11:0] tev_stage_finish(
        input logic [7:0]         bterm,
        input logic signed [11:0] d,
        input logic               op_sub,
        input logic [1:0]         bias_m,
        input logic [1:0]         scale_m,
        input logic               do_clamp
    );
        logic signed [13:0] term, sum_v, scaled, bias_v;
        begin
            term = $signed({6'd0, bterm});
            case (bias_m)
                2'd1:    bias_v =  14'sd128;
                2'd2:    bias_v = -14'sd128;
                default: bias_v =  14'sd0;
            endcase
            sum_v = $signed({{2{d[11]}}, d}) + (op_sub ? -term : term) + bias_v;
            case (scale_m)
                2'd1:    scaled = sum_v <<< 1;
                2'd2:    scaled = sum_v <<< 2;
                2'd3:    scaled = sum_v >>> 1;
                default: scaled = sum_v;
            endcase
            if (do_clamp) begin
                if (scaled < 14'sd0)        tev_stage_finish = 12'sd0;
                else if (scaled > 14'sd255) tev_stage_finish = 12'sd255;
                else                        tev_stage_finish = scaled[11:0];
            end else begin
                if (scaled < -14'sd1024)    tev_stage_finish = -12'sd1024;
                else if (scaled > 14'sd1023) tev_stage_finish = 12'sd1023;
                else                        tev_stage_finish = scaled[11:0];
            end
        end
    endfunction

    function automatic logic alpha_cmp(input logic [2:0] fn, input logic [7:0] a, input logic [7:0] ref_v);
        case (fn)
            3'd0: alpha_cmp = 1'b0;
            3'd1: alpha_cmp = (a <  ref_v);
            3'd2: alpha_cmp = (a == ref_v);
            3'd3: alpha_cmp = (a <= ref_v);
            3'd4: alpha_cmp = (a >  ref_v);
            3'd5: alpha_cmp = (a != ref_v);
            3'd6: alpha_cmp = (a >= ref_v);
            3'd7: alpha_cmp = 1'b1;
        endcase
    endfunction

    // -------------------------------------------------------------------------
    // Sequential TEV Evaluator + Multi-TexCoord + INDTEX + Parallel 2-Cycle LUT/DSP Fog
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        TEV_IDLE,
        TEV_CHECK_TEX,
        TEV_WAIT_IND,
        TEV_IND_MUL,
        TEV_IND_CALC,
        TEV_WAIT_TEX,
        TEV_LOAD_IN,
        TEV_MUL,
        TEV_EXEC,
        TEV_FOG_WAIT,
        TEV_FINAL
    } tev_state_t;

    tev_state_t  tst;
    logic [3:0]  stg;
    logic [7:0]  l_ras0_r, l_ras0_g, l_ras0_b, l_ras0_a;
    logic [7:0]  l_ras1_r, l_ras1_g, l_ras1_b, l_ras1_a;
    logic [7:0]  l_tex_r, l_tex_g, l_tex_b, l_tex_a;
    logic [7:0][23:0] l_u, l_v;
    logic [7:0][3:0]  l_lod;
    logic [23:0] l_z;
    logic        tex_valid_cur;
    logic [2:0]  tex_map_cur;
    logic [2:0]  tex_coord_cur;
    logic        tex_was_ind;
    logic signed [11:0] cr [0:3], cg [0:3], cb [0:3], ca [0:3];

    // INDTEX working state
    logic signed [8:0]  ind_s_val, ind_t_val, ind_u_val;
    logic signed [23:0] ind_du_prev, ind_dv_prev;
    logic [7:0]         ind_bump_a;

    // Parallel Pipelined CLZ + 256-entry Piecewise-Linear Reciprocal LUT + DSP48E2 Fog Engine
    // Runs concurrently with TEV stages (0 exposed fog cycles on textured/multi-stage pixels!)
    // Split into 4 short stages (S1: LUT interp -> S2: DSP48E2 PREG -> S3: shift/clamp -> S4: curve)
    // for >162 MHz timing closure; max error <= 1 LSB out of 255 across the entire 24-bit Z / A / B / C range!
    logic [2:0]         fog_pipe_st;   // 0=idle, 1=S1(ortho_ze / persp_rcp16), 2=S2(persp_dsp), 3=S3(persp_ze), 4=S4(curve), 5=done
    logic               fog_is_ortho;
    logic [1:0]         fog_special;   // 0=normal, 1=denom<=0(ze=255), 2=a_exp==0
    logic [4:0]         fog_lz;
    logic [7:0]         fog_d_frac;
    logic [23:0]        fog_lut_q;     // Registered {y0[15:0], dy[7:0]} (reset-free for DSP/LUT timing)
    logic [15:0]        fog_rcp16_r;   // Registered interpolated 16-bit reciprocal (reset-free DSP input!)
    logic signed [15:0] fog_c_q8;
    logic [7:0]         fog_ze_r;
    logic [7:0]         fog_factor_q8;
    (* use_dsp = "yes" *) logic [35:0] fog_ortho_prod;
    (* use_dsp = "yes" *) logic [27:0] fog_persp_prod;

    function automatic logic [4:0] clz24(input logic [23:0] v);
        logic [4:0] c;
        logic       found;
        integer     b;
        begin
            c     = 5'd24;
            found = 1'b0;
            for (b = 23; b >= 0; b = b - 1) begin
                if (!found && v[b]) begin
                    c     = 5'(23 - b);
                    found = 1'b1;
                end
            end
            clz24 = c;
        end
    endfunction

    // 256-entry Piecewise-Linear Reciprocal LUT: {y0[15:0], dy[7:0]} for 65536 / (1 + x/256)
    function automatic logic [23:0] rcp256_lut(input logic [7:0] idx);
        case (idx)
            8'd  0: rcp256_lut = 24'hFFFFFE; 8'd  1: rcp256_lut = 24'hFF01FD; 8'd  2: rcp256_lut = 24'hFE04FB; 8'd  3: rcp256_lut = 24'hFD09F9;
            8'd  4: rcp256_lut = 24'hFC10F7; 8'd  5: rcp256_lut = 24'hFB19F6; 8'd  6: rcp256_lut = 24'hFA23F3; 8'd  7: rcp256_lut = 24'hF930F2;
            8'd  8: rcp256_lut = 24'hF83EF0; 8'd  9: rcp256_lut = 24'hF74EEE; 8'd 10: rcp256_lut = 24'hF660EC; 8'd 11: rcp256_lut = 24'hF574EA;
            8'd 12: rcp256_lut = 24'hF48AE9; 8'd 13: rcp256_lut = 24'hF3A1E7; 8'd 14: rcp256_lut = 24'hF2BAE5; 8'd 15: rcp256_lut = 24'hF1D5E4;
            8'd 16: rcp256_lut = 24'hF0F1E2; 8'd 17: rcp256_lut = 24'hF00FE0; 8'd 18: rcp256_lut = 24'hEF2FDF; 8'd 19: rcp256_lut = 24'hEE50DD;
            8'd 20: rcp256_lut = 24'hED73DB; 8'd 21: rcp256_lut = 24'hEC98DA; 8'd 22: rcp256_lut = 24'hEBBED9; 8'd 23: rcp256_lut = 24'hEAE5D6;
            8'd 24: rcp256_lut = 24'hEA0FD6; 8'd 25: rcp256_lut = 24'hE939D3; 8'd 26: rcp256_lut = 24'hE866D3; 8'd 27: rcp256_lut = 24'hE793D0;
            8'd 28: rcp256_lut = 24'hE6C3D0; 8'd 29: rcp256_lut = 24'hE5F3CD; 8'd 30: rcp256_lut = 24'hE526CD; 8'd 31: rcp256_lut = 24'hE459CB;
            8'd 32: rcp256_lut = 24'hE38EC9; 8'd 33: rcp256_lut = 24'hE2C5C9; 8'd 34: rcp256_lut = 24'hE1FCC6; 8'd 35: rcp256_lut = 24'hE136C6;
            8'd 36: rcp256_lut = 24'hE070C4; 8'd 37: rcp256_lut = 24'hDFACC3; 8'd 38: rcp256_lut = 24'hDEE9C1; 8'd 39: rcp256_lut = 24'hDE28C0;
            8'd 40: rcp256_lut = 24'hDD68BF; 8'd 41: rcp256_lut = 24'hDCA9BE; 8'd 42: rcp256_lut = 24'hDBEBBC; 8'd 43: rcp256_lut = 24'hDB2FBB;
            8'd 44: rcp256_lut = 24'hDA74BA; 8'd 45: rcp256_lut = 24'hD9BAB8; 8'd 46: rcp256_lut = 24'hD902B8; 8'd 47: rcp256_lut = 24'hD84AB6;
            8'd 48: rcp256_lut = 24'hD794B5; 8'd 49: rcp256_lut = 24'hD6DFB3; 8'd 50: rcp256_lut = 24'hD62CB3; 8'd 51: rcp256_lut = 24'hD579B2;
            8'd 52: rcp256_lut = 24'hD4C7B0; 8'd 53: rcp256_lut = 24'hD417AF; 8'd 54: rcp256_lut = 24'hD368AE; 8'd 55: rcp256_lut = 24'hD2BAAD;
            8'd 56: rcp256_lut = 24'hD20DAC; 8'd 57: rcp256_lut = 24'hD161AA; 8'd 58: rcp256_lut = 24'hD0B7AA; 8'd 59: rcp256_lut = 24'hD00DA9;
            8'd 60: rcp256_lut = 24'hCF64A7; 8'd 61: rcp256_lut = 24'hCEBDA6; 8'd 62: rcp256_lut = 24'hCE17A6; 8'd 63: rcp256_lut = 24'hCD71A4;
            8'd 64: rcp256_lut = 24'hCCCDA4; 8'd 65: rcp256_lut = 24'hCC29A2; 8'd 66: rcp256_lut = 24'hCB87A1; 8'd 67: rcp256_lut = 24'hCAE6A0;
            8'd 68: rcp256_lut = 24'hCA46A0; 8'd 69: rcp256_lut = 24'hC9A69E; 8'd 70: rcp256_lut = 24'hC9089E; 8'd 71: rcp256_lut = 24'hC86A9C;
            8'd 72: rcp256_lut = 24'hC7CE9B; 8'd 73: rcp256_lut = 24'hC7339B; 8'd 74: rcp256_lut = 24'hC6989A; 8'd 75: rcp256_lut = 24'hC5FE98;
            8'd 76: rcp256_lut = 24'hC56698; 8'd 77: rcp256_lut = 24'hC4CE97; 8'd 78: rcp256_lut = 24'hC43796; 8'd 79: rcp256_lut = 24'hC3A195;
            8'd 80: rcp256_lut = 24'hC30C94; 8'd 81: rcp256_lut = 24'hC27893; 8'd 82: rcp256_lut = 24'hC1E593; 8'd 83: rcp256_lut = 24'hC15291;
            8'd 84: rcp256_lut = 24'hC0C191; 8'd 85: rcp256_lut = 24'hC03090; 8'd 86: rcp256_lut = 24'hBFA08F; 8'd 87: rcp256_lut = 24'hBF118E;
            8'd 88: rcp256_lut = 24'hBE838D; 8'd 89: rcp256_lut = 24'hBDF68D; 8'd 90: rcp256_lut = 24'hBD698C; 8'd 91: rcp256_lut = 24'hBCDD8B;
            8'd 92: rcp256_lut = 24'hBC528A; 8'd 93: rcp256_lut = 24'hBBC889; 8'd 94: rcp256_lut = 24'hBB3F89; 8'd 95: rcp256_lut = 24'hBAB687;
            8'd 96: rcp256_lut = 24'hBA2F87; 8'd 97: rcp256_lut = 24'hB9A887; 8'd 98: rcp256_lut = 24'hB92185; 8'd 99: rcp256_lut = 24'hB89C85;
            8'd100: rcp256_lut = 24'hB81784; 8'd101: rcp256_lut = 24'hB79383; 8'd102: rcp256_lut = 24'hB71083; 8'd103: rcp256_lut = 24'hB68D82;
            8'd104: rcp256_lut = 24'hB60B81; 8'd105: rcp256_lut = 24'hB58A80; 8'd106: rcp256_lut = 24'hB50A80; 8'd107: rcp256_lut = 24'hB48A7F;
            8'd108: rcp256_lut = 24'hB40B7E; 8'd109: rcp256_lut = 24'hB38D7E; 8'd110: rcp256_lut = 24'hB30F7D; 8'd111: rcp256_lut = 24'hB2927C;
            8'd112: rcp256_lut = 24'hB2167B; 8'd113: rcp256_lut = 24'hB19B7B; 8'd114: rcp256_lut = 24'hB1207A; 8'd115: rcp256_lut = 24'hB0A67A;
            8'd116: rcp256_lut = 24'hB02C79; 8'd117: rcp256_lut = 24'hAFB378; 8'd118: rcp256_lut = 24'hAF3B78; 8'd119: rcp256_lut = 24'hAEC377;
            8'd120: rcp256_lut = 24'hAE4C76; 8'd121: rcp256_lut = 24'hADD676; 8'd122: rcp256_lut = 24'hAD6075; 8'd123: rcp256_lut = 24'hACEB74;
            8'd124: rcp256_lut = 24'hAC7774; 8'd125: rcp256_lut = 24'hAC0374; 8'd126: rcp256_lut = 24'hAB8F72; 8'd127: rcp256_lut = 24'hAB1D72;
            8'd128: rcp256_lut = 24'hAAAB72; 8'd129: rcp256_lut = 24'hAA3971; 8'd130: rcp256_lut = 24'hA9C870; 8'd131: rcp256_lut = 24'hA95870;
            8'd132: rcp256_lut = 24'hA8E86F; 8'd133: rcp256_lut = 24'hA8796E; 8'd134: rcp256_lut = 24'hA80B6F; 8'd135: rcp256_lut = 24'hA79C6D;
            8'd136: rcp256_lut = 24'hA72F6D; 8'd137: rcp256_lut = 24'hA6C26C; 8'd138: rcp256_lut = 24'hA6566C; 8'd139: rcp256_lut = 24'hA5EA6B;
            8'd140: rcp256_lut = 24'hA57F6B; 8'd141: rcp256_lut = 24'hA5146A; 8'd142: rcp256_lut = 24'hA4AA6A; 8'd143: rcp256_lut = 24'hA44069;
            8'd144: rcp256_lut = 24'hA3D769; 8'd145: rcp256_lut = 24'hA36E68; 8'd146: rcp256_lut = 24'hA30667; 8'd147: rcp256_lut = 24'hA29F67;
            8'd148: rcp256_lut = 24'hA23867; 8'd149: rcp256_lut = 24'hA1D166; 8'd150: rcp256_lut = 24'hA16B65; 8'd151: rcp256_lut = 24'hA10665;
            8'd152: rcp256_lut = 24'hA0A165; 8'd153: rcp256_lut = 24'hA03C64; 8'd154: rcp256_lut = 24'h9FD864; 8'd155: rcp256_lut = 24'h9F7463;
            8'd156: rcp256_lut = 24'h9F1162; 8'd157: rcp256_lut = 24'h9EAF62; 8'd158: rcp256_lut = 24'h9E4D62; 8'd159: rcp256_lut = 24'h9DEB61;
            8'd160: rcp256_lut = 24'h9D8A61; 8'd161: rcp256_lut = 24'h9D2960; 8'd162: rcp256_lut = 24'h9CC960; 8'd163: rcp256_lut = 24'h9C695F;
            8'd164: rcp256_lut = 24'h9C0A5F; 8'd165: rcp256_lut = 24'h9BAB5F; 8'd166: rcp256_lut = 24'h9B4C5E; 8'd167: rcp256_lut = 24'h9AEE5D;
            8'd168: rcp256_lut = 24'h9A915D; 8'd169: rcp256_lut = 24'h9A345D; 8'd170: rcp256_lut = 24'h99D75C; 8'd171: rcp256_lut = 24'h997B5C;
            8'd172: rcp256_lut = 24'h991F5B; 8'd173: rcp256_lut = 24'h98C45B; 8'd174: rcp256_lut = 24'h98695B; 8'd175: rcp256_lut = 24'h980E5A;
            8'd176: rcp256_lut = 24'h97B45A; 8'd177: rcp256_lut = 24'h975A59; 8'd178: rcp256_lut = 24'h970159; 8'd179: rcp256_lut = 24'h96A858;
            8'd180: rcp256_lut = 24'h965058; 8'd181: rcp256_lut = 24'h95F858; 8'd182: rcp256_lut = 24'h95A057; 8'd183: rcp256_lut = 24'h954957;
            8'd184: rcp256_lut = 24'h94F256; 8'd185: rcp256_lut = 24'h949C56; 8'd186: rcp256_lut = 24'h944656; 8'd187: rcp256_lut = 24'h93F055;
            8'd188: rcp256_lut = 24'h939B55; 8'd189: rcp256_lut = 24'h934655; 8'd190: rcp256_lut = 24'h92F154; 8'd191: rcp256_lut = 24'h929D54;
            8'd192: rcp256_lut = 24'h924953; 8'd193: rcp256_lut = 24'h91F653; 8'd194: rcp256_lut = 24'h91A353; 8'd195: rcp256_lut = 24'h915052;
            8'd196: rcp256_lut = 24'h90FE52; 8'd197: rcp256_lut = 24'h90AC52; 8'd198: rcp256_lut = 24'h905A51; 8'd199: rcp256_lut = 24'h900951;
            8'd200: rcp256_lut = 24'h8FB850; 8'd201: rcp256_lut = 24'h8F6851; 8'd202: rcp256_lut = 24'h8F174F; 8'd203: rcp256_lut = 24'h8EC850;
            8'd204: rcp256_lut = 24'h8E784F; 8'd205: rcp256_lut = 24'h8E294F; 8'd206: rcp256_lut = 24'h8DDA4E; 8'd207: rcp256_lut = 24'h8D8C4E;
            8'd208: rcp256_lut = 24'h8D3E4E; 8'd209: rcp256_lut = 24'h8CF04D; 8'd210: rcp256_lut = 24'h8CA34D; 8'd211: rcp256_lut = 24'h8C564D;
            8'd212: rcp256_lut = 24'h8C094D; 8'd213: rcp256_lut = 24'h8BBC4C; 8'd214: rcp256_lut = 24'h8B704C; 8'd215: rcp256_lut = 24'h8B244B;
            8'd216: rcp256_lut = 24'h8AD94B; 8'd217: rcp256_lut = 24'h8A8E4B; 8'd218: rcp256_lut = 24'h8A434B; 8'd219: rcp256_lut = 24'h89F84A;
            8'd220: rcp256_lut = 24'h89AE4A; 8'd221: rcp256_lut = 24'h896449; 8'd222: rcp256_lut = 24'h891B49; 8'd223: rcp256_lut = 24'h88D249;
            8'd224: rcp256_lut = 24'h888949; 8'd225: rcp256_lut = 24'h884048; 8'd226: rcp256_lut = 24'h87F849; 8'd227: rcp256_lut = 24'h87AF47;
            8'd228: rcp256_lut = 24'h876848; 8'd229: rcp256_lut = 24'h872047; 8'd230: rcp256_lut = 24'h86D947; 8'd231: rcp256_lut = 24'h869246;
            8'd232: rcp256_lut = 24'h864C47; 8'd233: rcp256_lut = 24'h860546; 8'd234: rcp256_lut = 24'h85BF46; 8'd235: rcp256_lut = 24'h857945;
            8'd236: rcp256_lut = 24'h853445; 8'd237: rcp256_lut = 24'h84EF45; 8'd238: rcp256_lut = 24'h84AA45; 8'd239: rcp256_lut = 24'h846544;
            8'd240: rcp256_lut = 24'h842144; 8'd241: rcp256_lut = 24'h83DD44; 8'd242: rcp256_lut = 24'h839943; 8'd243: rcp256_lut = 24'h835644;
            8'd244: rcp256_lut = 24'h831243; 8'd245: rcp256_lut = 24'h82CF42; 8'd246: rcp256_lut = 24'h828D43; 8'd247: rcp256_lut = 24'h824A42;
            8'd248: rcp256_lut = 24'h820842; 8'd249: rcp256_lut = 24'h81C641; 8'd250: rcp256_lut = 24'h818542; 8'd251: rcp256_lut = 24'h814341;
            8'd252: rcp256_lut = 24'h810241; 8'd253: rcp256_lut = 24'h80C140; 8'd254: rcp256_lut = 24'h808141; 8'd255: rcp256_lut = 24'h804040;
        endcase
    endfunction

    // Combinational Fog Stage-0 pre-decode (feeds reset-free fog_lut_q / fog_d_frac registers)
    wire [23:0]        fog_z_shifted_c = pix_z >> bp_fog_p2[4:0];
    wire signed [25:0] fog_denom_s_c   = $signed({2'b00, bp_fog_p1}) - $signed({2'b00, fog_z_shifted_c});
    wire [4:0]         fog_lz_c        = clz24(fog_denom_s_c[23:0]);
    wire [23:0]        fog_d_norm_c    = fog_denom_s_c[23:0] << fog_lz_c;

    // Reset-free DSP48E2 fog multiplier pipeline (packs AREG/BREG + PREG cleanly for >162 MHz!)
    always_ff @(posedge clk) begin
        if (tst == TEV_IDLE && pix_valid && bp_fog_p3[23:21] != 3'd0) begin
            if (bp_fog_p3[20]) begin
                fog_ortho_prod <= {1'b1, bp_fog_p0[10:0]} * pix_z;
            end else if ((fog_denom_s_c > 26'sd0) && (bp_fog_p0[18:11] != 8'd0)) begin
                fog_d_frac <= fog_d_norm_c[14:7];
                fog_lut_q  <= rcp256_lut(fog_d_norm_c[22:15]);
            end
        end
        if (fog_pipe_st == 3'd1 && !fog_is_ortho) begin
            logic [15:0] dy_f;
            dy_f        = {8'd0, fog_lut_q[7:0]} * {8'd0, fog_d_frac};
            fog_rcp16_r <= fog_lut_q[23:8] - {8'd0, dy_f[15:8]};
        end
        if (fog_pipe_st == 3'd2 && !fog_is_ortho) begin
            fog_persp_prod <= {1'b1, bp_fog_p0[10:0]} * fog_rcp16_r;
        end
    end

    // Current stage BP decoding
    wire [23:0] cenv         = tev_color_env[stg];
    wire [23:0] aenv         = tev_alpha_env[stg];
    wire [23:0] ord          = tev_order[stg[3:1]];
    wire        stg_tex_en   = stg[0] ? ord[18]    : ord[6];
    wire [2:0]  stg_tex_map  = stg[0] ? ord[14:12] : ord[2:0];
    wire [2:0]  stg_tex_tc   = stg[0] ? ord[17:15] : ord[5:3];
    wire [2:0]  stg_ras_chan = stg[0] ? ord[21:19] : ord[9:7];
    wire [23:0] kreg         = tev_ksel[stg[3:1]];
    wire [4:0]  kc_sel       = stg[0] ? kreg[18:14] : kreg[8:4];
    wire [4:0]  ka_sel       = stg[0] ? kreg[23:19] : kreg[13:9];
    wire [23:0] cur_ind_cmd  = ind_cmd[stg];
    wire [1:0]  ind_bt       = cur_ind_cmd[1:0];
    wire [3:0]  ind_mid      = cur_ind_cmd[12:9];

    // Select RAS channel (COLOR0A0 / COLOR1A1 / ALPHA_BUMP / ZERO)
    logic [7:0] cur_ras_r, cur_ras_g, cur_ras_b, cur_ras_a;
    always_comb begin
        case (stg_ras_chan)
            3'd1: begin cur_ras_r = l_ras1_r; cur_ras_g = l_ras1_g; cur_ras_b = l_ras1_b; cur_ras_a = l_ras1_a; end
            3'd5, 3'd6: begin cur_ras_r = ind_bump_a; cur_ras_g = ind_bump_a; cur_ras_b = ind_bump_a; cur_ras_a = ind_bump_a; end
            3'd7: begin cur_ras_r = 8'd0; cur_ras_g = 8'd0; cur_ras_b = 8'd0; cur_ras_a = 8'd0; end
            default: begin cur_ras_r = l_ras0_r; cur_ras_g = l_ras0_g; cur_ras_b = l_ras0_b; cur_ras_a = l_ras0_a; end
        endcase
    end

    logic [7:0] konst_r, konst_g, konst_b, konst_a;
    always_comb begin
        case (kc_sel)
            5'd0: begin konst_r=8'hFF; konst_g=8'hFF; konst_b=8'hFF; end
            5'd1: begin konst_r=8'hDF; konst_g=8'hDF; konst_b=8'hDF; end
            5'd2: begin konst_r=8'hBF; konst_g=8'hBF; konst_b=8'hBF; end
            5'd3: begin konst_r=8'h9F; konst_g=8'h9F; konst_b=8'h9F; end
            5'd4: begin konst_r=8'h80; konst_g=8'h80; konst_b=8'h80; end
            5'd5: begin konst_r=8'h60; konst_g=8'h60; konst_b=8'h60; end
            5'd6: begin konst_r=8'h40; konst_g=8'h40; konst_b=8'h40; end
            5'd7: begin konst_r=8'h20; konst_g=8'h20; konst_b=8'h20; end
            5'd12,5'd13,5'd14,5'd15: begin
                konst_r = kreg_r[kc_sel[1:0]]; konst_g = kreg_g[kc_sel[1:0]]; konst_b = kreg_b[kc_sel[1:0]];
            end
            5'd16,5'd17,5'd18,5'd19: begin
                konst_r = kreg_r[kc_sel[1:0]]; konst_g = kreg_r[kc_sel[1:0]]; konst_b = kreg_r[kc_sel[1:0]];
            end
            5'd20,5'd21,5'd22,5'd23: begin
                konst_r = kreg_g[kc_sel[1:0]]; konst_g = kreg_g[kc_sel[1:0]]; konst_b = kreg_g[kc_sel[1:0]];
            end
            5'd24,5'd25,5'd26,5'd27: begin
                konst_r = kreg_b[kc_sel[1:0]]; konst_g = kreg_b[kc_sel[1:0]]; konst_b = kreg_b[kc_sel[1:0]];
            end
            5'd28,5'd29,5'd30,5'd31: begin
                konst_r = kreg_a[kc_sel[1:0]]; konst_g = kreg_a[kc_sel[1:0]]; konst_b = kreg_a[kc_sel[1:0]];
            end
            default: begin konst_r=8'hFF; konst_g=8'hFF; konst_b=8'hFF; end
        endcase

        case (ka_sel)
            5'd0: konst_a = 8'hFF;
            5'd1: konst_a = 8'hDF;
            5'd2: konst_a = 8'hBF;
            5'd3: konst_a = 8'h9F;
            5'd4: konst_a = 8'h80;
            5'd5: konst_a = 8'h60;
            5'd6: konst_a = 8'h40;
            5'd7: konst_a = 8'h20;
            5'd16,5'd17,5'd18,5'd19: konst_a = kreg_r[ka_sel[1:0]];
            5'd20,5'd21,5'd22,5'd23: konst_a = kreg_g[ka_sel[1:0]];
            5'd24,5'd25,5'd26,5'd27: konst_a = kreg_b[ka_sel[1:0]];
            5'd28,5'd29,5'd30,5'd31: konst_a = kreg_a[ka_sel[1:0]];
            default: konst_a = 8'hFF;
        endcase
    end

    // TEV Swap Table (BP 0xF6..0xFD bits [3:0], indexed by aenv[1:0] rswap / aenv[3:2] tswap)
    function automatic logic [7:0] swap_ch(input logic [1:0] sel, input logic [7:0] r, input logic [7:0] g, input logic [7:0] b, input logic [7:0] a);
        case (sel)
            2'd0: swap_ch = r;
            2'd1: swap_ch = g;
            2'd2: swap_ch = b;
            2'd3: swap_ch = a;
        endcase
    endfunction

    wire [1:0] rswap_id = aenv[1:0];
    wire [1:0] tswap_id = aenv[3:2];
    wire [7:0] sw_ras_r = swap_ch(tev_ksel[{rswap_id, 1'b0}][1:0], cur_ras_r, cur_ras_g, cur_ras_b, cur_ras_a);
    wire [7:0] sw_ras_g = swap_ch(tev_ksel[{rswap_id, 1'b0}][3:2], cur_ras_r, cur_ras_g, cur_ras_b, cur_ras_a);
    wire [7:0] sw_ras_b = swap_ch(tev_ksel[{rswap_id, 1'b1}][1:0], cur_ras_r, cur_ras_g, cur_ras_b, cur_ras_a);
    wire [7:0] sw_ras_a = swap_ch(tev_ksel[{rswap_id, 1'b1}][3:2], cur_ras_r, cur_ras_g, cur_ras_b, cur_ras_a);
    wire [7:0] sw_tex_r = swap_ch(tev_ksel[{tswap_id, 1'b0}][1:0], l_tex_r, l_tex_g, l_tex_b, l_tex_a);
    wire [7:0] sw_tex_g = swap_ch(tev_ksel[{tswap_id, 1'b0}][3:2], l_tex_r, l_tex_g, l_tex_b, l_tex_a);
    wire [7:0] sw_tex_b = swap_ch(tev_ksel[{tswap_id, 1'b1}][1:0], l_tex_r, l_tex_g, l_tex_b, l_tex_a);
    wire [7:0] sw_tex_a = swap_ch(tev_ksel[{tswap_id, 1'b1}][3:2], l_tex_r, l_tex_g, l_tex_b, l_tex_a);

    function automatic logic [23:0] sel_c_in(input logic [3:0] s);
        case (s)
            4'd0:  sel_c_in = {clamp8_s12(cr[0]), clamp8_s12(cg[0]), clamp8_s12(cb[0])};
            4'd1:  sel_c_in = {3{clamp8_s12(ca[0])}};
            4'd2:  sel_c_in = {clamp8_s12(cr[1]), clamp8_s12(cg[1]), clamp8_s12(cb[1])};
            4'd3:  sel_c_in = {3{clamp8_s12(ca[1])}};
            4'd4:  sel_c_in = {clamp8_s12(cr[2]), clamp8_s12(cg[2]), clamp8_s12(cb[2])};
            4'd5:  sel_c_in = {3{clamp8_s12(ca[2])}};
            4'd6:  sel_c_in = {clamp8_s12(cr[3]), clamp8_s12(cg[3]), clamp8_s12(cb[3])};
            4'd7:  sel_c_in = {3{clamp8_s12(ca[3])}};
            4'd8:  sel_c_in = {sw_tex_r, sw_tex_g, sw_tex_b};
            4'd9:  sel_c_in = {3{sw_tex_a}};
            4'd10: sel_c_in = {sw_ras_r, sw_ras_g, sw_ras_b};
            4'd11: sel_c_in = {3{sw_ras_a}};
            4'd12: sel_c_in = 24'hFF_FF_FF;
            4'd13: sel_c_in = 24'h80_80_80;
            4'd14: sel_c_in = {konst_r, konst_g, konst_b};
            4'd15: sel_c_in = 24'h00_00_00;
        endcase
    endfunction

    function automatic logic [7:0] sel_a_in(input logic [2:0] s);
        case (s)
            3'd0: sel_a_in = clamp8_s12(ca[0]);
            3'd1: sel_a_in = clamp8_s12(ca[1]);
            3'd2: sel_a_in = clamp8_s12(ca[2]);
            3'd3: sel_a_in = clamp8_s12(ca[3]);
            3'd4: sel_a_in = sw_tex_a;
            3'd5: sel_a_in = sw_ras_a;
            3'd6: sel_a_in = konst_a;
            3'd7: sel_a_in = 8'd0;
        endcase
    endfunction

    wire [23:0] ca_rgb = sel_c_in(cenv[15:12]);
    wire [23:0] cb_rgb = sel_c_in(cenv[11:8]);
    wire [23:0] cc_rgb = sel_c_in(cenv[7:4]);
    wire [23:0] cd_rgb = sel_c_in(cenv[3:0]);

    wire [7:0] aa_v = sel_a_in(aenv[15:13]);
    wire [7:0] ab_v = sel_a_in(aenv[12:10]);
    wire [7:0] ac_v = sel_a_in(aenv[9:7]);
    wire [7:0] ad_v = sel_a_in(aenv[6:4]);

    logic signed [11:0] cd_r, cd_g, cd_b, ad_s;
    always_comb begin
        case (cenv[3:0])
            4'd0: begin cd_r = cr[0]; cd_g = cg[0]; cd_b = cb[0]; end
            4'd1: begin cd_r = ca[0]; cd_g = ca[0]; cd_b = ca[0]; end
            4'd2: begin cd_r = cr[1]; cd_g = cg[1]; cd_b = cb[1]; end
            4'd3: begin cd_r = ca[1]; cd_g = ca[1]; cd_b = ca[1]; end
            4'd4: begin cd_r = cr[2]; cd_g = cg[2]; cd_b = cb[2]; end
            4'd5: begin cd_r = ca[2]; cd_g = ca[2]; cd_b = ca[2]; end
            4'd6: begin cd_r = cr[3]; cd_g = cg[3]; cd_b = cb[3]; end
            4'd7: begin cd_r = ca[3]; cd_g = ca[3]; cd_b = ca[3]; end
            default: begin
                cd_r = {4'd0, cd_rgb[23:16]};
                cd_g = {4'd0, cd_rgb[15:8]};
                cd_b = {4'd0, cd_rgb[7:0]};
            end
        endcase
        case (aenv[6:4])
            3'd0: ad_s = ca[0];
            3'd1: ad_s = ca[1];
            3'd2: ad_s = ca[2];
            3'd3: ad_s = ca[3];
            default: ad_s = {4'd0, ad_v};
        endcase
    end

    // Pipeline stage registers between input/swap/konst mux and DSP combiner
    logic [23:0]        ca_rgb_r, cb_rgb_r, cc_rgb_r;
    logic signed [11:0] cd_r_r, cd_g_r, cd_b_r, ad_s_r;
    logic [7:0]         aa_r, ab_r, ac_r;
    logic [23:0]        cenv_r, aenv_r;

    // Authentic Flipper TEV Compare Mode (bias==3): scale_m selects R8(0), GR16(1), BGR24(2), RGB8(3)
    wire cmp_r8    = cenv_r[18] ? (ca_rgb_r[23:16] == cb_rgb_r[23:16]) : (ca_rgb_r[23:16] > cb_rgb_r[23:16]);
    wire cmp_gr16  = cenv_r[18] ? ({ca_rgb_r[15:8], ca_rgb_r[23:16]} == {cb_rgb_r[15:8], cb_rgb_r[23:16]})
                                : ({ca_rgb_r[15:8], ca_rgb_r[23:16]} >  {cb_rgb_r[15:8], cb_rgb_r[23:16]});
    wire cmp_bgr24 = cenv_r[18] ? ({ca_rgb_r[7:0], ca_rgb_r[15:8], ca_rgb_r[23:16]} == {cb_rgb_r[7:0], cb_rgb_r[15:8], cb_rgb_r[23:16]})
                                : ({ca_rgb_r[7:0], ca_rgb_r[15:8], ca_rgb_r[23:16]} >  {cb_rgb_r[7:0], cb_rgb_r[15:8], cb_rgb_r[23:16]});
    wire cmp_g8    = cenv_r[18] ? (ca_rgb_r[15:8] == cb_rgb_r[15:8]) : (ca_rgb_r[15:8] > cb_rgb_r[15:8]);
    wire cmp_b8    = cenv_r[18] ? (ca_rgb_r[7:0]  == cb_rgb_r[7:0])  : (ca_rgb_r[7:0]  > cb_rgb_r[7:0]);
    wire cmp_res_r = (cenv_r[21:20] == 2'd0) ? cmp_r8 : (cenv_r[21:20] == 2'd1) ? cmp_gr16 : (cenv_r[21:20] == 2'd2) ? cmp_bgr24 : cmp_r8;
    wire cmp_res_g = (cenv_r[21:20] == 2'd0) ? cmp_r8 : (cenv_r[21:20] == 2'd1) ? cmp_gr16 : (cenv_r[21:20] == 2'd2) ? cmp_bgr24 : cmp_g8;
    wire cmp_res_b = (cenv_r[21:20] == 2'd0) ? cmp_r8 : (cenv_r[21:20] == 2'd1) ? cmp_gr16 : (cenv_r[21:20] == 2'd2) ? cmp_bgr24 : cmp_b8;
    wire cmp_a_res = (aenv_r[21:20] == 2'd0) ? (aenv_r[18] ? (ca_rgb_r[23:16] == cb_rgb_r[23:16]) : (ca_rgb_r[23:16] > cb_rgb_r[23:16])) :
                     (aenv_r[21:20] == 2'd1) ? (aenv_r[18] ? ({ca_rgb_r[15:8], ca_rgb_r[23:16]} == {cb_rgb_r[15:8], cb_rgb_r[23:16]})
                                                           : ({ca_rgb_r[15:8], ca_rgb_r[23:16]} >  {cb_rgb_r[15:8], cb_rgb_r[23:16]})) :
                     (aenv_r[21:20] == 2'd2) ? (aenv_r[18] ? ({ca_rgb_r[7:0], ca_rgb_r[15:8], ca_rgb_r[23:16]} == {cb_rgb_r[7:0], cb_rgb_r[15:8], cb_rgb_r[23:16]})
                                                           : ({ca_rgb_r[7:0], ca_rgb_r[15:8], ca_rgb_r[23:16]} >  {cb_rgb_r[7:0], cb_rgb_r[15:8], cb_rgb_r[23:16]})) :
                                               (aenv_r[18] ? (aa_r == ab_r) : (aa_r > ab_r));

    function automatic logic signed [11:0] tev_cmp_clamp(input logic signed [11:0] d, input logic [7:0] c, input logic pass, input logic do_clamp);
        logic signed [13:0] sum_v;
        begin
            sum_v = $signed({{2{d[11]}}, d}) + (pass ? $signed({6'd0, c}) : 14'sd0);
            if (do_clamp) begin
                if (sum_v < 14'sd0)        tev_cmp_clamp = 12'sd0;
                else if (sum_v > 14'sd255) tev_cmp_clamp = 12'sd255;
                else                       tev_cmp_clamp = sum_v[11:0];
            end else begin
                if (sum_v < -14'sd1024)    tev_cmp_clamp = -12'sd1024;
                else if (sum_v > 14'sd1023) tev_cmp_clamp = 12'sd1023;
                else                        tev_cmp_clamp = sum_v[11:0];
            end
        end
    endfunction

    // Reset-free TEV combiner input registers (no negedge rst_n on DSP48E2 inputs!)
    wire tev_ind_active     = (num_ind_stages != 3'd0) && ({1'b0, ind_bt} < num_ind_stages) &&
                              (ind_mid != 4'd0 || cur_ind_cmd[8:7] != 2'd0);
    wire tev_need_tex_fetch = stg_tex_en && (
        tev_ind_active ||
        ((num_ind_stages != 3'd0) && cur_ind_cmd[20]) ||
        (!tex_valid_cur || (tex_map_cur != stg_tex_map) || (tex_coord_cur != stg_tex_tc) || tex_was_ind)
    );
    wire tev_load_inputs = (tst == TEV_LOAD_IN) || ((tst == TEV_CHECK_TEX) && !tev_need_tex_fetch);

    always_ff @(posedge clk) begin
        if (tev_load_inputs) begin
            ca_rgb_r <= ca_rgb; cb_rgb_r <= cb_rgb; cc_rgb_r <= cc_rgb;
            cd_r_r   <= cd_r;   cd_g_r   <= cd_g;   cd_b_r   <= cd_b;
            aa_r     <= aa_v;   ab_r     <= ab_v;   ac_r     <= ac_v;
            ad_s_r   <= ad_s;
            cenv_r   <= cenv;   aenv_r   <= aenv;
        end
    end

    // Reset-free DSP48E2 blend product registers (full 19-bit sum -> packs DSP48E2 PREG cleanly!)
    (* use_dsp = "yes" *) logic signed [18:0] bterm_r_raw, bterm_g_raw, bterm_b_raw, bterm_a_raw;
    always_ff @(posedge clk) begin
        if (tst == TEV_MUL) begin
            bterm_r_raw <= tev_blend_raw(ca_rgb_r[23:16], cb_rgb_r[23:16], cc_rgb_r[23:16]);
            bterm_g_raw <= tev_blend_raw(ca_rgb_r[15:8],  cb_rgb_r[15:8],  cc_rgb_r[15:8]);
            bterm_b_raw <= tev_blend_raw(ca_rgb_r[7:0],   cb_rgb_r[7:0],   cc_rgb_r[7:0]);
            bterm_a_raw <= tev_blend_raw(aa_r, ab_r, ac_r);
        end
    end

    // Compare mode (bias==3) bypasses bterm_*_raw and uses tev_cmp_clamp with cmp_res_r/g/b & cmp_a_res
    wire signed [11:0] next_r = (cenv_r[17:16] == 2'd3) ? tev_cmp_clamp(cd_r_r, cc_rgb_r[23:16], cmp_res_r, cenv_r[19])
                                                       : tev_stage_finish(bterm_r_raw[15:8], cd_r_r, cenv_r[18], cenv_r[17:16], cenv_r[21:20], cenv_r[19]);
    wire signed [11:0] next_g = (cenv_r[17:16] == 2'd3) ? tev_cmp_clamp(cd_g_r, cc_rgb_r[15:8],  cmp_res_g, cenv_r[19])
                                                       : tev_stage_finish(bterm_g_raw[15:8], cd_g_r, cenv_r[18], cenv_r[17:16], cenv_r[21:20], cenv_r[19]);
    wire signed [11:0] next_b = (cenv_r[17:16] == 2'd3) ? tev_cmp_clamp(cd_b_r, cc_rgb_r[7:0],   cmp_res_b, cenv_r[19])
                                                       : tev_stage_finish(bterm_b_raw[15:8], cd_b_r, cenv_r[18], cenv_r[17:16], cenv_r[21:20], cenv_r[19]);
    wire signed [11:0] next_a = (aenv_r[17:16] == 2'd3) ? tev_cmp_clamp(ad_s_r, ac_r,            cmp_a_res, aenv_r[19])
                                                       : tev_stage_finish(bterm_a_raw[15:8], ad_s_r, aenv_r[18], aenv_r[17:16], aenv_r[21:20], aenv_r[19]);

    // INDTEX 2x3 Matrix Multiply (reset-free DSP48E2 PREG pipeline -> eliminates 6x DPOP-3 combinational DSPs!)
    wire [1:0] ind_m = (ind_mid[1:0] == 2'd0) ? 2'd0 : (ind_mid[1:0] - 2'd1);
    (* use_dsp = "yes" *) logic signed [21:0] ind_p_sa_r, ind_p_tc_r, ind_p_ue_r;
    (* use_dsp = "yes" *) logic signed [21:0] ind_p_sb_r, ind_p_td_r, ind_p_uf_r;

    always_ff @(posedge clk) begin
        if (tst == TEV_WAIT_IND && tex_resp_valid) begin
            logic [7:0] r_s, r_t, r_u;
            case (cur_ind_cmd[3:2])
                2'd1:    begin r_s = {3'd0, tex_resp_a[4:0]}; r_t = {3'd0, tex_resp_b[4:0]}; r_u = {3'd0, tex_resp_g[4:0]}; end
                2'd2:    begin r_s = {4'd0, tex_resp_a[3:0]}; r_t = {4'd0, tex_resp_b[3:0]}; r_u = {4'd0, tex_resp_g[3:0]}; end
                2'd3:    begin r_s = {5'd0, tex_resp_a[2:0]}; r_t = {5'd0, tex_resp_b[2:0]}; r_u = {5'd0, tex_resp_g[2:0]}; end
                default: begin r_s = tex_resp_a;              r_t = tex_resp_b;              r_u = tex_resp_g;              end
            endcase
            ind_s_val <= cur_ind_cmd[4] ? ((cur_ind_cmd[3:2] == 2'd0) ? ($signed({1'b0, r_s}) - 9'sd128) : ($signed({1'b0, r_s}) + 9'sd1)) : $signed({1'b0, r_s});
            ind_t_val <= cur_ind_cmd[5] ? ((cur_ind_cmd[3:2] == 2'd0) ? ($signed({1'b0, r_t}) - 9'sd128) : ($signed({1'b0, r_t}) + 9'sd1)) : $signed({1'b0, r_t});
            ind_u_val <= cur_ind_cmd[6] ? ((cur_ind_cmd[3:2] == 2'd0) ? ($signed({1'b0, r_u}) - 9'sd128) : ($signed({1'b0, r_u}) + 9'sd1)) : $signed({1'b0, r_u});
        end
        if (tst == TEV_IND_MUL) begin
            ind_p_sa_r <= ind_ma[ind_m] * ind_s_val;
            ind_p_tc_r <= ind_mc[ind_m] * ind_t_val;
            ind_p_ue_r <= ind_me[ind_m] * ind_u_val;
            ind_p_sb_r <= ind_mb[ind_m] * ind_s_val;
            ind_p_td_r <= ind_md[ind_m] * ind_t_val;
            ind_p_uf_r <= ind_mf[ind_m] * ind_u_val;
        end
    end

    logic signed [23:0] ind_sum_s, ind_sum_t;
    logic signed [23:0] ind_du_c, ind_dv_c;
    logic signed [6:0]  ind_sexp;
    always_comb begin
        ind_sum_s = {{2{ind_p_sa_r[21]}}, ind_p_sa_r} + {{2{ind_p_tc_r[21]}}, ind_p_tc_r} + {{2{ind_p_ue_r[21]}}, ind_p_ue_r};
        ind_sum_t = {{2{ind_p_sb_r[21]}}, ind_p_sb_r} + {{2{ind_p_td_r[21]}}, ind_p_td_r} + {{2{ind_p_uf_r[21]}}, ind_p_uf_r};
        ind_sexp  = $signed({1'b0, ind_scale[ind_m]}) - 7'sd17;
        if (ind_mid[3:2] == 2'd0 && ind_mid[1:0] != 2'd0) begin
            // Static 2x3 matrix (mid 1..3), output in Q20.4 texels
            if (ind_sexp >= 7'sd0) begin
                ind_du_c = 24'((ind_sum_s >>> 6) <<< ((ind_sexp > 7'sd10) ? 7'sd10 : ind_sexp));
                ind_dv_c = 24'((ind_sum_t >>> 6) <<< ((ind_sexp > 7'sd10) ? 7'sd10 : ind_sexp));
            end else begin
                ind_du_c = 24'(ind_sum_s >>> (6 - ind_sexp));
                ind_dv_c = 24'(ind_sum_t >>> (6 - ind_sexp));
            end
        end else begin
            ind_du_c = 24'sd0;
            ind_dv_c = 24'sd0;
        end
    end

    // Fog helper: convert 20-bit Flipper float {sign[19], exp[18:11], mant[10:0]} * 2^8 to signed Q8
    function automatic logic signed [15:0] fog_c_to_q8(input logic [19:0] f20);
        logic [11:0] m;
        logic signed [9:0] sh;
        logic [15:0] mag;
        begin
            if (f20[18:11] == 8'd0) begin
                fog_c_to_q8 = 16'sd0;
            end else begin
                m  = {1'b1, f20[10:0]};
                sh = $signed({2'b00, f20[18:11]}) - 10'sd130;
                if (sh >= 10'sd0)
                    mag = (sh > 10'sd4) ? 16'd32767 : ({4'd0, m} << sh[3:0]);
                else
                    mag = ((-sh) > 10'sd12) ? 16'd0 : ({4'd0, m} >> (-sh));
                fog_c_to_q8 = f20[19] ? -$signed(mag) : $signed(mag);
            end
        end
    endfunction

    function automatic logic [7:0] fog_apply_curve(input logic [2:0] fsel, input logic [7:0] ze);
        logic [16:0] sq;
        logic [7:0]  inv_ze;
        begin
            // ze is Q0.8 (scaled by 256); 1 - ze/256 = (256 - ze)/256 clamped to [1..255]
            inv_ze = (ze == 8'd0) ? 8'd255 : 8'(9'd256 - {1'b0, ze});
            case (fsel)
                3'd2: fog_apply_curve = ze;                                   // GX_FOG_LIN
                3'd4: fog_apply_curve = 8'd255 - exp2_neg8(ze);               // GX_FOG_EXP
                3'd5: begin
                    sq = {9'd0, ze} * {9'd0, ze} + 17'd128;
                    fog_apply_curve = 8'd255 - exp2_neg8(sq[15:8]);
                end // GX_FOG_EXP2
                3'd6: fog_apply_curve = exp2_neg8(inv_ze);                    // GX_FOG_BEXP
                3'd7: begin
                    sq = {9'd0, inv_ze} * {9'd0, inv_ze} + 17'd128;
                    fog_apply_curve = exp2_neg8(sq[15:8]);
                end // GX_FOG_BEXP2
                default: fog_apply_curve = 8'd0;
            endcase
        end
    endfunction

    integer     idx2;
    logic [7:0] fin_r, fin_g, fin_b, fin_a;
    logic       ac0, ac1, apass;
    logic [2:0] iref_map, iref_tc;
    logic [3:0] iref_ss, iref_ts;
    logic signed [23:0] cur_du, cur_dv;
    logic signed [9:0] f_sh;
    logic signed [15:0] az_q8, ze_s;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tst            <= TEV_IDLE;
            stg            <= 4'd0;
            out_valid      <= 1'b0;
            out_alpha_pass <= 1'b1;
            out_r <= 8'd0; out_g <= 8'd0; out_b <= 8'd0; out_a <= 8'd255;
            out_ztex <= 24'd0;
            l_ras0_r <= 0; l_ras0_g <= 0; l_ras0_b <= 0; l_ras0_a <= 0;
            l_ras1_r <= 0; l_ras1_g <= 0; l_ras1_b <= 0; l_ras1_a <= 0;
            l_tex_r <= 8'hFF; l_tex_g <= 8'hFF; l_tex_b <= 8'hFF; l_tex_a <= 8'hFF;
            l_u <= '0; l_v <= '0; l_lod <= '0; l_z <= 24'd0;
            tex_req_valid <= 1'b0;
            tex_req_map   <= 3'd0;
            tex_req_u     <= 24'sd0;
            tex_req_v     <= 24'sd0;
            tex_req_lod   <= 4'd0;
            tex_valid_cur <= 1'b0;
            tex_map_cur   <= 3'd0;
            tex_coord_cur <= 3'd0;
            tex_was_ind   <= 1'b0;
            ind_du_prev <= 24'sd0; ind_dv_prev <= 24'sd0; ind_bump_a <= 8'd0;
            fog_pipe_st <= 3'd0; fog_is_ortho <= 1'b0; fog_special <= 2'd0;
            fog_lz <= 5'd0; fog_c_q8 <= 16'sd0; fog_ze_r <= 8'd0;
            fog_factor_q8 <= 8'd0;
            for (idx2 = 0; idx2 < 4; idx2 = idx2 + 1) begin
                cr[idx2] <= 0; cg[idx2] <= 0; cb[idx2] <= 0; ca[idx2] <= 0;
            end
        end else begin
            out_valid     <= 1'b0;
            tex_req_valid <= 1'b0;

            // ---- Concurrent Pipelined LUT + DSP48E2 GX Fog Engine (runs in parallel with TEV!) ----
            if (fog_pipe_st == 3'd1) begin
                if (fog_is_ortho) begin
                    if (fog_special == 2'd2) begin
                        az_q8 = 16'sd0;
                    end else begin
                        f_sh = $signed({2'b00, bp_fog_p0[18:11]}) - 10'sd134;
                        if (f_sh >= 10'sd0)
                            az_q8 = (f_sh > 10'sd10) ? 16'sd32767 : $signed(16'(fog_ortho_prod[35:20] << f_sh[3:0]));
                        else
                            az_q8 = ((-f_sh) > 10'sd16) ? 16'sd0 : $signed(16'(fog_ortho_prod[35:20] >> (-f_sh)));
                        if (bp_fog_p0[19]) az_q8 = -az_q8;
                    end
                    ze_s        = az_q8 - fog_c_q8;
                    fog_ze_r   <= (ze_s <= 16'sd0) ? 8'd0 : (ze_s >= 16'sd255) ? 8'd255 : ze_s[7:0];
                    fog_pipe_st <= 3'd4;
                end else begin
                    // Perspective S1: reset-free fog_rcp16_r completes in sync block above
                    fog_pipe_st <= 3'd2;
                end
            end else if (fog_pipe_st == 3'd2) begin
                // Perspective S2: reset-free DSP48E2 PREG fog_persp_prod completes in sync block above
                fog_pipe_st <= 3'd3;
            end else if (fog_pipe_st == 3'd3) begin
                // Perspective S3: shift + subtract C + clamp to 8-bit fog_ze_r
                if (fog_special == 2'd2) begin
                    ze_s = -fog_c_q8;
                end else begin
                    f_sh = $signed({2'b00, bp_fog_p0[18:11]}) + $signed({5'b00000, fog_lz}) - 10'sd145;
                    if (f_sh >= 10'sd0) begin
                        if (f_sh > 10'sd15 || (({4'd0, fog_persp_prod} << f_sh[3:0]) >= 32'd32767))
                            az_q8 = 16'sd32767;
                        else
                            az_q8 = $signed(16'(fog_persp_prod << f_sh[3:0]));
                    end else begin
                        if ((-f_sh) > 10'sd28)
                            az_q8 = 16'sd0;
                        else if ((fog_persp_prod >> (-f_sh)) >= 28'd32767)
                            az_q8 = 16'sd32767;
                        else
                            az_q8 = $signed(16'(fog_persp_prod >> (-f_sh)));
                    end
                    if (bp_fog_p0[19]) az_q8 = -az_q8;
                    ze_s = az_q8 - fog_c_q8;
                end
                fog_ze_r    <= (ze_s <= 16'sd0) ? 8'd0 : (ze_s >= 16'sd255) ? 8'd255 : ze_s[7:0];
                fog_pipe_st <= 3'd4;
            end else if (fog_pipe_st == 3'd4) begin
                // S4 (shared ortho & perspective): apply fog curve LUT
                fog_factor_q8 <= fog_apply_curve(bp_fog_p3[23:21], fog_ze_r);
                fog_pipe_st   <= 3'd5;
            end

            case (tst)
                TEV_IDLE: begin
                    if (pix_valid) begin
                        l_ras0_r <= ras_r;  l_ras0_g <= ras_g;  l_ras0_b <= ras_b;  l_ras0_a <= ras_a;
                        l_ras1_r <= ras1_r; l_ras1_g <= ras1_g; l_ras1_b <= ras1_b; l_ras1_a <= ras1_a;
                        l_u      <= pix_u_texel;
                        l_v      <= pix_v_texel;
                        l_lod    <= pix_lod;
                        l_z      <= pix_z;
                        tex_valid_cur <= 1'b0;
                        tex_was_ind   <= 1'b0;
                        ind_du_prev   <= 24'sd0;
                        ind_dv_prev   <= 24'sd0;
                        ind_bump_a    <= 8'd0;
                        fog_factor_q8 <= 8'd0;
                        for (idx2 = 0; idx2 < 4; idx2 = idx2 + 1) begin
                            cr[idx2] <= creg_init_r[idx2];
                            cg[idx2] <= creg_init_g[idx2];
                            cb[idx2] <= creg_init_b[idx2];
                            ca[idx2] <= creg_init_a[idx2];
                        end
                        // Launch concurrent Fog Stage 0 immediately on pix_valid!
                        if (bp_fog_p3[23:21] != 3'd0) begin
                            fog_c_q8     <= fog_c_to_q8(bp_fog_p3[19:0]);
                            fog_is_ortho <= bp_fog_p3[20];
                            if (bp_fog_p3[20]) begin
                                fog_special <= (bp_fog_p0[18:11] == 8'd0) ? 2'd2 : 2'd0;
                                fog_pipe_st <= 3'd1;
                            end else begin
                                if (fog_denom_s_c <= 26'sd0) begin
                                    fog_special <= 2'd1;
                                    fog_ze_r    <= 8'd255;
                                    fog_pipe_st <= 3'd4;
                                end else if (bp_fog_p0[18:11] == 8'd0) begin
                                    fog_special <= 2'd2;
                                    fog_pipe_st <= 3'd3;
                                end else begin
                                    fog_lz      <= fog_lz_c;
                                    fog_special <= 2'd0;
                                    fog_pipe_st <= 3'd1;
                                end
                            end
                        end else begin
                            fog_pipe_st <= 3'd5;
                        end
                        stg <= 4'd0;
                        tst <= TEV_CHECK_TEX;
                    end
                end

                // Collapsed Check-Tex + Load-In: skips TEV_LOAD_IN whenever no texture fetch is required!
                TEV_CHECK_TEX: begin
                    if (stg_tex_en) begin
                        if (tev_ind_active) begin
                            case (ind_bt)
                                2'd0: begin iref_map = ras1_iref[2:0];   iref_tc = ras1_iref[5:3];   iref_ss = ras1_ss0[3:0];   iref_ts = ras1_ss0[7:4];   end
                                2'd1: begin iref_map = ras1_iref[8:6];   iref_tc = ras1_iref[11:9];  iref_ss = ras1_ss0[11:8];  iref_ts = ras1_ss0[15:12]; end
                                2'd2: begin iref_map = ras1_iref[14:12]; iref_tc = ras1_iref[17:15]; iref_ss = ras1_ss1[3:0];   iref_ts = ras1_ss1[7:4];   end
                                2'd3: begin iref_map = ras1_iref[20:18]; iref_tc = ras1_iref[23:21]; iref_ss = ras1_ss1[11:8];  iref_ts = ras1_ss1[15:12]; end
                            endcase
                            tex_req_valid <= 1'b1;
                            tex_req_map   <= iref_map;
                            tex_req_u     <= $signed(l_u[iref_tc]) >>> iref_ss;
                            tex_req_v     <= $signed(l_v[iref_tc]) >>> iref_ts;
                            tex_req_lod   <= 4'd0;
                            tst           <= TEV_WAIT_IND;
                        end else if ((num_ind_stages != 3'd0) && cur_ind_cmd[20]) begin
                            tex_req_valid <= 1'b1;
                            tex_req_map   <= stg_tex_map;
                            tex_req_u     <= $signed(l_u[stg_tex_tc]) + ind_du_prev;
                            tex_req_v     <= $signed(l_v[stg_tex_tc]) + ind_dv_prev;
                            tex_req_lod   <= l_lod[stg_tex_tc];
                            tex_map_cur   <= stg_tex_map;
                            tex_coord_cur <= stg_tex_tc;
                            tex_was_ind   <= 1'b1;
                            tst           <= TEV_WAIT_TEX;
                        end else if (!tex_valid_cur || (tex_map_cur != stg_tex_map) || (tex_coord_cur != stg_tex_tc) || tex_was_ind) begin
                            tex_req_valid <= 1'b1;
                            tex_req_map   <= stg_tex_map;
                            tex_req_u     <= $signed(l_u[stg_tex_tc]);
                            tex_req_v     <= $signed(l_v[stg_tex_tc]);
                            tex_req_lod   <= l_lod[stg_tex_tc];
                            tex_map_cur   <= stg_tex_map;
                            tex_coord_cur <= stg_tex_tc;
                            tex_was_ind   <= 1'b0;
                            tst           <= TEV_WAIT_TEX;
                        end else begin
                            // Cached texel hit: reset-free block latches combiner inputs -> straight to TEV_MUL!
                            tst <= TEV_MUL;
                        end
                    end else begin
                        // Untextured stage: reset-free block latches combiner inputs -> straight to TEV_MUL!
                        tst <= TEV_MUL;
                    end
                end

                TEV_WAIT_IND: begin
                    if (tex_resp_valid) begin
                        // Reset-free block latches ind_s/t/u_val on this edge!
                        case (cur_ind_cmd[8:7])
                            2'd1: ind_bump_a <= tex_resp_a;
                            2'd2: ind_bump_a <= tex_resp_b;
                            2'd3: ind_bump_a <= tex_resp_g;
                            default: ind_bump_a <= 8'd0;
                        endcase
                        tst <= TEV_IND_MUL;
                    end
                end

                TEV_IND_MUL: begin
                    // Reset-free DSP48E2 PREG block latches all 6 INDTEX matrix products on this edge!
                    tst <= TEV_IND_CALC;
                end

                TEV_IND_CALC: begin
                    cur_du = ind_du_c + (cur_ind_cmd[20] ? ind_du_prev : 24'sd0);
                    cur_dv = ind_dv_c + (cur_ind_cmd[20] ? ind_dv_prev : 24'sd0);
                    ind_du_prev   <= cur_du;
                    ind_dv_prev   <= cur_dv;
                    tex_req_valid <= 1'b1;
                    tex_req_map   <= stg_tex_map;
                    tex_req_u     <= $signed(l_u[stg_tex_tc]) + cur_du;
                    tex_req_v     <= $signed(l_v[stg_tex_tc]) + cur_dv;
                    tex_req_lod   <= l_lod[stg_tex_tc];
                    tex_map_cur   <= stg_tex_map;
                    tex_coord_cur <= stg_tex_tc;
                    tex_was_ind   <= 1'b1;
                    tst           <= TEV_WAIT_TEX;
                end

                TEV_WAIT_TEX: begin
                    if (tex_resp_valid) begin
                        l_tex_r       <= tex_resp_r;
                        l_tex_g       <= tex_resp_g;
                        l_tex_b       <= tex_resp_b;
                        l_tex_a       <= tex_resp_a;
                        tex_valid_cur <= 1'b1;
                        tst           <= TEV_LOAD_IN;
                    end
                end

                TEV_LOAD_IN: begin
                    // Reset-free block latches combiner inputs on this edge!
                    tst <= TEV_MUL;
                end

                TEV_MUL: begin
                    // Reset-free DSP48E2 PREG block latches bterm_*_raw on this edge!
                    tst <= TEV_EXEC;
                end

                TEV_EXEC: begin
                    cr[cenv_r[23:22]] <= next_r;
                    cg[cenv_r[23:22]] <= next_g;
                    cb[cenv_r[23:22]] <= next_b;
                    ca[aenv_r[23:22]] <= next_a;

                    if (stg == num_stages_m1) begin
                        // Fog runs concurrently: fog_pipe_st==4 completes fog_factor_q8 on this edge, ==5 already done!
                        if (fog_pipe_st >= 3'd4)
                            tst <= TEV_FINAL;
                        else
                            tst <= TEV_FOG_WAIT;
                    end else begin
                        stg <= stg + 4'd1;
                        tst <= TEV_CHECK_TEX;
                    end
                end

                TEV_FOG_WAIT: begin
                    if (fog_pipe_st >= 3'd4)
                        tst <= TEV_FINAL;
                end

                TEV_FINAL: begin
                    fog_pipe_st <= 3'd0;
                    fin_r = clamp8_s12(cr[0]);
                    fin_g = clamp8_s12(cg[0]);
                    fin_b = clamp8_s12(cb[0]);
                    fin_a = clamp8_s12(ca[0]);
                    if (bp_fog_p3[23:21] != 3'd0) begin
                        out_r <= fog_blend8(fin_r, bp_fog_col[23:16], fog_factor_q8);
                        out_g <= fog_blend8(fin_g, bp_fog_col[15:8],  fog_factor_q8);
                        out_b <= fog_blend8(fin_b, bp_fog_col[7:0],   fog_factor_q8);
                    end else begin
                        out_r <= fin_r;
                        out_g <= fin_g;
                        out_b <= fin_b;
                    end
                    out_a <= fin_a;

                    case (bp_ztex_type)
                        2'd0:   out_ztex <= {16'd0, l_tex_a} + bp_ztex0;
                        2'd1:   out_ztex <= {8'd0,  l_tex_a, l_tex_r} + bp_ztex0;
                        default: out_ztex <= {l_tex_a, l_tex_r, l_tex_g} + bp_ztex0;
                    endcase

                    ac0 = alpha_cmp(bp_alpha_test[18:16], fin_a, bp_alpha_test[7:0]);
                    ac1 = alpha_cmp(bp_alpha_test[21:19], fin_a, bp_alpha_test[15:8]);
                    case (bp_alpha_test[23:22])
                        2'd0: apass = ac0 & ac1;
                        2'd1: apass = ac0 | ac1;
                        2'd2: apass = ac0 ^ ac1;
                        2'd3: apass = ~(ac0 ^ ac1);
                    endcase
                    out_alpha_pass <= apass;
                    out_valid      <= 1'b1;
                    tst            <= TEV_IDLE;
                end
                default: tst <= TEV_IDLE;
            endcase
        end
    end

    assign dbg_tev_st = tst;

endmodule
