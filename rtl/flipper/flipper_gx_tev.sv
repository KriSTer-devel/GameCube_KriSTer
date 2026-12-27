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
    input  logic        tex_resp_valid,
    input  logic [7:0]  tex_resp_r, tex_resp_g, tex_resp_b, tex_resp_a,
    output logic [3:0]  dbg_tev_st
);

    // -------------------------------------------------------------------------
    // TEV + INDTEX + GX Fog BP Register Storage
    // -------------------------------------------------------------------------
    logic [3:0]  num_stages_m1;           // BP_GENMODE[13:10] (0..15 -> 1..16 stages)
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
            num_stages_m1 <= 4'd0;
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
                num_stages_m1 <= bp_val[13:10];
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

    function automatic logic signed [11:0] tev_stage_calc(
        input logic [7:0]         a,
        input logic [7:0]         b,
        input logic [7:0]         c,
        input logic signed [11:0] d,
        input logic               op_sub,
        input logic [1:0]         bias_m,
        input logic [1:0]         scale_m,
        input logic               do_clamp
    );
        logic [8:0]         c256;
        logic signed [9:0]  ba_diff;
        (* use_dsp = "yes" *) logic signed [18:0] blend_mul;
        logic signed [18:0] blend_raw;
        logic signed [13:0] term, sum_v, scaled, bias_v;
        logic               cmp_pass;
        begin
            if (bias_m == 2'd3) begin
                cmp_pass = op_sub ? (a == b) : (a > b);
                sum_v    = $signed({{2{d[11]}}, d}) + (cmp_pass ? $signed({6'd0, c}) : 14'sd0);
                scaled   = sum_v;
            end else begin
                c256      = {1'b0, c} + {8'd0, c[7]};
                ba_diff   = $signed({2'b00, b}) - $signed({2'b00, a});
                blend_mul = $signed({1'b0, c256}) * ba_diff;
                blend_raw = $signed({3'b000, a, 8'd0}) + blend_mul + 19'sd128;
                term      = $signed({6'd0, blend_raw[15:8]});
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
            end
            if (do_clamp) begin
                if (scaled < 14'sd0)        tev_stage_calc = 12'sd0;
                else if (scaled > 14'sd255) tev_stage_calc = 12'sd255;
                else                        tev_stage_calc = scaled[11:0];
            end else begin
                if (scaled < -14'sd1024)    tev_stage_calc = -12'sd1024;
                else if (scaled > 14'sd1023) tev_stage_calc = 12'sd1023;
                else                        tev_stage_calc = scaled[11:0];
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
    // Sequential TEV Evaluator + Multi-TexCoord + INDTEX + GX Fog
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        TEV_IDLE,
        TEV_CHECK_TEX,
        TEV_WAIT_IND,
        TEV_IND_CALC,
        TEV_WAIT_TEX,
        TEV_LOAD_IN,
        TEV_EXEC,
        TEV_FOG_SETUP,
        TEV_FOG_DIV,
        TEV_FINAL
    } tev_state_t;

    tev_state_t  tst;
    logic [3:0]  stg;
    logic [7:0]  l_ras0_r, l_ras0_g, l_ras0_b, l_ras0_a;
    logic [7:0]  l_ras1_r, l_ras1_g, l_ras1_b, l_ras1_a;
    logic [7:0]  l_tex_r, l_tex_g, l_tex_b, l_tex_a;
    logic [7:0][23:0] l_u, l_v;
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

    // Fog working state
    logic [31:0] fog_div_num;
    logic [24:0] fog_div_den, fog_div_rem;
    logic [19:0] fog_div_q;
    logic [4:0]  fog_div_cnt;
    logic [7:0]  fog_factor_q8;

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
            4'd2: begin cd_r = cr[1]; cd_g = cg[1]; cd_b = cb[1]; end
            4'd4: begin cd_r = cr[2]; cd_g = cg[2]; cd_b = cb[2]; end
            4'd6: begin cd_r = cr[3]; cd_g = cg[3]; cd_b = cb[3]; end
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

    wire signed [11:0] next_r = (cenv_r[17:16] == 2'd3) ? tev_cmp_clamp(cd_r_r, cc_rgb_r[23:16], cmp_res_r, cenv_r[19])
                                                       : tev_stage_calc(ca_rgb_r[23:16], cb_rgb_r[23:16], cc_rgb_r[23:16], cd_r_r, cenv_r[18], cenv_r[17:16], cenv_r[21:20], cenv_r[19]);
    wire signed [11:0] next_g = (cenv_r[17:16] == 2'd3) ? tev_cmp_clamp(cd_g_r, cc_rgb_r[15:8],  cmp_res_g, cenv_r[19])
                                                       : tev_stage_calc(ca_rgb_r[15:8],  cb_rgb_r[15:8],  cc_rgb_r[15:8],  cd_g_r, cenv_r[18], cenv_r[17:16], cenv_r[21:20], cenv_r[19]);
    wire signed [11:0] next_b = (cenv_r[17:16] == 2'd3) ? tev_cmp_clamp(cd_b_r, cc_rgb_r[7:0],   cmp_res_b, cenv_r[19])
                                                       : tev_stage_calc(ca_rgb_r[7:0],   cb_rgb_r[7:0],   cc_rgb_r[7:0],   cd_b_r, cenv_r[18], cenv_r[17:16], cenv_r[21:20], cenv_r[19]);
    wire signed [11:0] next_a = (aenv_r[17:16] == 2'd3) ? tev_cmp_clamp(ad_s_r, ac_r,            cmp_a_res, aenv_r[19])
                                                       : tev_stage_calc(aa_r, ab_r, ac_r, ad_s_r, aenv_r[18], aenv_r[17:16], aenv_r[21:20], aenv_r[19]);

    // INDTEX 2x3 Matrix Multiply (DSP48E2)
    logic [1:0] ind_m;
    (* use_dsp = "yes" *) logic signed [21:0] ind_p_sa, ind_p_tc, ind_p_ue;
    (* use_dsp = "yes" *) logic signed [21:0] ind_p_sb, ind_p_td, ind_p_uf;
    logic signed [23:0] ind_sum_s, ind_sum_t;
    logic signed [23:0] ind_du_c, ind_dv_c;
    logic signed [6:0]  ind_sexp;
    always_comb begin
        ind_m     = (ind_mid[1:0] == 2'd0) ? 2'd0 : (ind_mid[1:0] - 2'd1);
        ind_p_sa  = ind_ma[ind_m] * ind_s_val;
        ind_p_tc  = ind_mc[ind_m] * ind_t_val;
        ind_p_ue  = ind_me[ind_m] * ind_u_val;
        ind_p_sb  = ind_mb[ind_m] * ind_s_val;
        ind_p_td  = ind_md[ind_m] * ind_t_val;
        ind_p_uf  = ind_mf[ind_m] * ind_u_val;
        ind_sum_s = {{2{ind_p_sa[21]}}, ind_p_sa} + {{2{ind_p_tc[21]}}, ind_p_tc} + {{2{ind_p_ue[21]}}, ind_p_ue};
        ind_sum_t = {{2{ind_p_sb[21]}}, ind_p_sb} + {{2{ind_p_td[21]}}, ind_p_td} + {{2{ind_p_uf[21]}}, ind_p_uf};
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
        logic [15:0] sq;
        logic [7:0]  inv_ze;
        begin
            inv_ze = 8'd255 - ze;
            case (fsel)
                3'd2: fog_apply_curve = ze;                                   // GX_FOG_LIN
                3'd4: fog_apply_curve = 8'd255 - exp2_neg8(ze);               // GX_FOG_EXP
                3'd5: begin sq = ze * ze; fog_apply_curve = 8'd255 - exp2_neg8(sq[15:8]); end // GX_FOG_EXP2
                3'd6: fog_apply_curve = exp2_neg8(inv_ze);                    // GX_FOG_BEXP
                3'd7: begin sq = inv_ze * inv_ze; fog_apply_curve = exp2_neg8(sq[15:8]); end  // GX_FOG_BEXP2
                default: fog_apply_curve = 8'd0;
            endcase
        end
    endfunction

    integer     idx2;
    logic [7:0] fin_r, fin_g, fin_b, fin_a;
    logic       ac0, ac1, apass;
    logic [2:0] iref_map, iref_tc;
    logic [3:0] iref_ss, iref_ts;
    logic [7:0] raw_s, raw_t, raw_u;
    logic signed [23:0] cur_du, cur_dv;
    logic [23:0] z_shifted;
    logic signed [25:0] fog_denom_s;
    (* use_dsp = "yes" *) logic [35:0] ortho_prod;
    logic signed [9:0] f_sh;
    logic signed [15:0] az_q8, ze_s;
    logic [7:0]  ze_clamped;
    logic [25:0] f_rem_next;
    logic [19:0] f_q_final;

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
            l_u <= '0; l_v <= '0; l_z <= 24'd0;
            tex_req_valid <= 1'b0;
            tex_req_map   <= 3'd0;
            tex_req_u     <= 24'sd0;
            tex_req_v     <= 24'sd0;
            tex_valid_cur <= 1'b0;
            tex_map_cur   <= 3'd0;
            tex_coord_cur <= 3'd0;
            tex_was_ind   <= 1'b0;
            ind_s_val <= 9'sd0; ind_t_val <= 9'sd0; ind_u_val <= 9'sd0;
            ind_du_prev <= 24'sd0; ind_dv_prev <= 24'sd0; ind_bump_a <= 8'd0;
            fog_div_num <= 32'd0; fog_div_den <= 25'd1; fog_div_rem <= 25'd0;
            fog_div_q <= 20'd0; fog_div_cnt <= 5'd0; fog_factor_q8 <= 8'd0;
            ca_rgb_r <= 24'd0; cb_rgb_r <= 24'd0; cc_rgb_r <= 24'd0;
            cd_r_r <= 12'sd0; cd_g_r <= 12'sd0; cd_b_r <= 12'sd0; ad_s_r <= 12'sd0;
            aa_r <= 8'd0; ab_r <= 8'd0; ac_r <= 8'd0;
            cenv_r <= 24'd0; aenv_r <= 24'd0;
            for (idx2 = 0; idx2 < 4; idx2 = idx2 + 1) begin
                cr[idx2] <= 0; cg[idx2] <= 0; cb[idx2] <= 0; ca[idx2] <= 0;
            end
        end else begin
            out_valid     <= 1'b0;
            tex_req_valid <= 1'b0;

            case (tst)
                TEV_IDLE: begin
                    if (pix_valid) begin
                        l_ras0_r <= ras_r;  l_ras0_g <= ras_g;  l_ras0_b <= ras_b;  l_ras0_a <= ras_a;
                        l_ras1_r <= ras1_r; l_ras1_g <= ras1_g; l_ras1_b <= ras1_b; l_ras1_a <= ras1_a;
                        l_u      <= pix_u_texel;
                        l_v      <= pix_v_texel;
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
                        stg <= 4'd0;
                        tst <= TEV_CHECK_TEX;
                    end
                end

                TEV_CHECK_TEX: begin
                    if (stg_tex_en) begin
                        if (ind_mid != 4'd0 || cur_ind_cmd[8:7] != 2'd0) begin
                            // Indirect Texture Fetch first (RAS1_IREF + RAS1_SS0/1)!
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
                            tst           <= TEV_WAIT_IND;
                        end else if (cur_ind_cmd[20]) begin
                            // Reuse previous stage's indirect offset (mid=0, fb_addprev=1)
                            tex_req_valid <= 1'b1;
                            tex_req_map   <= stg_tex_map;
                            tex_req_u     <= $signed(l_u[stg_tex_tc]) + ind_du_prev;
                            tex_req_v     <= $signed(l_v[stg_tex_tc]) + ind_dv_prev;
                            tex_map_cur   <= stg_tex_map;
                            tex_coord_cur <= stg_tex_tc;
                            tex_was_ind   <= 1'b1;
                            tst           <= TEV_WAIT_TEX;
                        end else if (!tex_valid_cur || (tex_map_cur != stg_tex_map) || (tex_coord_cur != stg_tex_tc) || tex_was_ind) begin
                            tex_req_valid <= 1'b1;
                            tex_req_map   <= stg_tex_map;
                            tex_req_u     <= $signed(l_u[stg_tex_tc]);
                            tex_req_v     <= $signed(l_v[stg_tex_tc]);
                            tex_map_cur   <= stg_tex_map;
                            tex_coord_cur <= stg_tex_tc;
                            tex_was_ind   <= 1'b0;
                            tst           <= TEV_WAIT_TEX;
                        end else begin
                            tst <= TEV_LOAD_IN;
                        end
                    end else begin
                        tst <= TEV_LOAD_IN;
                    end
                end

                TEV_WAIT_IND: begin
                    if (tex_resp_valid) begin
                        // Flipper INDTEX channel order: S = A, T = B, U = G
                        case (cur_ind_cmd[3:2])
                            2'd1: begin raw_s = {3'd0, tex_resp_a[4:0]}; raw_t = {3'd0, tex_resp_b[4:0]}; raw_u = {3'd0, tex_resp_g[4:0]}; end
                            2'd2: begin raw_s = {4'd0, tex_resp_a[3:0]}; raw_t = {4'd0, tex_resp_b[3:0]}; raw_u = {4'd0, tex_resp_g[3:0]}; end
                            2'd3: begin raw_s = {5'd0, tex_resp_a[2:0]}; raw_t = {5'd0, tex_resp_b[2:0]}; raw_u = {5'd0, tex_resp_g[2:0]}; end
                            default: begin raw_s = tex_resp_a; raw_t = tex_resp_b; raw_u = tex_resp_g; end
                        endcase
                        // Apply Flipper bias (for 8-bit fmt==0, bias is -128; for 5/4/3-bit, bias is +1)
                        ind_s_val <= cur_ind_cmd[4] ? ((cur_ind_cmd[3:2] == 2'd0) ? ($signed({1'b0, raw_s}) - 9'sd128) : ($signed({1'b0, raw_s}) + 9'sd1)) : $signed({1'b0, raw_s});
                        ind_t_val <= cur_ind_cmd[5] ? ((cur_ind_cmd[3:2] == 2'd0) ? ($signed({1'b0, raw_t}) - 9'sd128) : ($signed({1'b0, raw_t}) + 9'sd1)) : $signed({1'b0, raw_t});
                        ind_u_val <= cur_ind_cmd[6] ? ((cur_ind_cmd[3:2] == 2'd0) ? ($signed({1'b0, raw_u}) - 9'sd128) : ($signed({1'b0, raw_u}) + 9'sd1)) : $signed({1'b0, raw_u});
                        case (cur_ind_cmd[8:7])
                            2'd1: ind_bump_a <= tex_resp_a;
                            2'd2: ind_bump_a <= tex_resp_b;
                            2'd3: ind_bump_a <= tex_resp_g;
                            default: ind_bump_a <= 8'd0;
                        endcase
                        tst <= TEV_IND_CALC;
                    end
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
                    ca_rgb_r <= ca_rgb; cb_rgb_r <= cb_rgb; cc_rgb_r <= cc_rgb;
                    cd_r_r   <= cd_r;   cd_g_r   <= cd_g;   cd_b_r   <= cd_b;
                    aa_r     <= aa_v;   ab_r     <= ab_v;   ac_r     <= ac_v;
                    ad_s_r   <= ad_s;
                    cenv_r   <= cenv;   aenv_r   <= aenv;
                    tst      <= TEV_EXEC;
                end

                TEV_EXEC: begin
                    cr[cenv_r[23:22]] <= next_r;
                    cg[cenv_r[23:22]] <= next_g;
                    cb[cenv_r[23:22]] <= next_b;
                    ca[aenv_r[23:22]] <= next_a;

                    if (stg == num_stages_m1) begin
                        if (bp_fog_p3[23:21] != 3'd0)
                            tst <= TEV_FOG_SETUP;
                        else
                            tst <= TEV_FINAL;
                    end else begin
                        stg <= stg + 4'd1;
                        tst <= TEV_CHECK_TEX;
                    end
                end

                // ---- GX Hardware Fog Evaluation (BP 0xEE..0xF2) ----
                TEV_FOG_SETUP: begin
                    if (bp_fog_p3[20]) begin
                        // Orthographic Fog: ze = A * (z / 2^24) - C
                        if (bp_fog_p0[18:11] == 8'd0) begin
                            az_q8 = 16'sd0;
                        end else begin
                            ortho_prod = {1'b1, bp_fog_p0[10:0]} * l_z; // 12b x 24b = 36b
                            f_sh       = $signed({2'b00, bp_fog_p0[18:11]}) - 10'sd134;
                            if (f_sh >= 10'sd0)
                                az_q8 = (f_sh > 10'sd10) ? 16'sd32767 : $signed(16'(ortho_prod[35:20] << f_sh[3:0]));
                            else
                                az_q8 = ((-f_sh) > 10'sd16) ? 16'sd0 : $signed(16'(ortho_prod[35:20] >> (-f_sh)));
                            if (bp_fog_p0[19]) az_q8 = -az_q8;
                        end
                        ze_s = az_q8 - fog_c_to_q8(bp_fog_p3[19:0]);
                        ze_clamped = (ze_s <= 16'sd0) ? 8'd0 : (ze_s >= 16'sd255) ? 8'd255 : ze_s[7:0];
                        fog_factor_q8 <= fog_apply_curve(bp_fog_p3[23:21], ze_clamped);
                        tst           <= TEV_FINAL;
                    end else begin
                        // Authentic Flipper Perspective Fog: ze = A_f / ((b_mag - (z >> b_shift)) / 2^24) - C
                        z_shifted   = l_z >> bp_fog_p2[4:0];
                        fog_denom_s = $signed({2'b00, bp_fog_p1}) - $signed({2'b00, z_shifted});
                        if (fog_denom_s <= 26'sd0) begin
                            fog_factor_q8 <= fog_apply_curve(bp_fog_p3[23:21], 8'd255);
                            tst           <= TEV_FINAL;
                        end else if (bp_fog_p0[18:11] == 8'd0) begin
                            ze_s          = -fog_c_to_q8(bp_fog_p3[19:0]);
                            ze_clamped    = (ze_s <= 16'sd0) ? 8'd0 : (ze_s >= 16'sd255) ? 8'd255 : ze_s[7:0];
                            fog_factor_q8 <= fog_apply_curve(bp_fog_p3[23:21], ze_clamped);
                            tst           <= TEV_FINAL;
                        end else begin
                            // Restoring divide: ({1'b1, a_mant} << 20) / fog_denom_s[24:0] (20 iterations)
                            fog_div_num <= {1'b1, bp_fog_p0[10:0], 20'd0};
                            fog_div_den <= fog_denom_s[24:0];
                            fog_div_rem <= 25'd0;
                            fog_div_q   <= 20'd0;
                            fog_div_cnt <= 5'd31;
                            tst         <= TEV_FOG_DIV;
                        end
                    end
                end

                TEV_FOG_DIV: begin
                    f_rem_next = {fog_div_rem, fog_div_num[31]};
                    if (f_rem_next >= {1'b0, fog_div_den}) begin
                        fog_div_rem <= f_rem_next[24:0] - fog_div_den;
                        f_q_final    = fog_div_q[19] ? 20'hFFFFF : {fog_div_q[18:0], 1'b1};
                    end else begin
                        fog_div_rem <= f_rem_next[24:0];
                        f_q_final    = fog_div_q[19] ? 20'hFFFFF : {fog_div_q[18:0], 1'b0};
                    end
                    fog_div_q   <= f_q_final;
                    fog_div_num <= {fog_div_num[30:0], 1'b0};
                    if (fog_div_cnt == 5'd0) begin
                        f_sh = $signed({2'b00, bp_fog_p0[18:11]}) - 10'sd126;
                        if (f_sh >= 10'sd0) begin
                            if (f_sh > 10'sd8 || (({12'd0, f_q_final} << f_sh[3:0]) >= 32'd32767))
                                az_q8 = 16'sd32767;
                            else
                                az_q8 = $signed(16'(f_q_final << f_sh[3:0]));
                        end else begin
                            if ((-f_sh) > 10'sd19)
                                az_q8 = 16'sd0;
                            else if ((f_q_final >> (-f_sh)) >= 20'd32767)
                                az_q8 = 16'sd32767;
                            else
                                az_q8 = $signed(16'(f_q_final >> (-f_sh)));
                        end
                        if (bp_fog_p0[19]) az_q8 = -az_q8;
                        ze_s          = az_q8 - fog_c_to_q8(bp_fog_p3[19:0]);
                        ze_clamped    = (ze_s <= 16'sd0) ? 8'd0 : (ze_s >= 16'sd255) ? 8'd255 : ze_s[7:0];
                        fog_factor_q8 <= fog_apply_curve(bp_fog_p3[23:21], ze_clamped);
                        tst           <= TEV_FINAL;
                    end else begin
                        fog_div_cnt <= fog_div_cnt - 5'd1;
                    end
                end

                TEV_FINAL: begin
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

                    // Authentic Flipper Z-Texture (BP 0xF4/0xF5) from last TEV stage texel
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
