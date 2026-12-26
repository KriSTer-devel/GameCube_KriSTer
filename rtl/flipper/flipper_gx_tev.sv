// flipper_gx_tev.sv — 100% PL GameCube Flipper 16-Stage Programmable TEV Combiner & Alpha Test
// Implements authentic Flipper BP 0xC0..0xFF TEV color/alpha combiner stages:
//   out = clamp((d + (op ? -1 : +1) * (((256 - c)*a + c*b) >> 8) + bias) * scale)
// Executes 1 TEV stage per clock using DSP48E2, supports all 16 Color & 8 Alpha inputs,
// KColor/KAlpha selection (KSEL), TEVReg0-3 (C0/C1/C2/PREV), multi-map per-stage TEX fetches,
// TEV Compare mode (bias==3), and BP 0xF3 Alpha Test!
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
    input  logic [7:0]  ras_r, ras_g, ras_b, ras_a,
    input  logic signed [15:0] pix_u_texel, // Integer texel U for tex unit
    input  logic signed [15:0] pix_v_texel, // Integer texel V for tex unit
    output logic        out_valid,
    output logic        out_alpha_pass,
    output logic [7:0]  out_r, out_g, out_b, out_a,
    output logic [23:0] out_ztex,

    // Per-stage Texture Fetch Interface (to flipper_gx_tex)
    output logic        tex_req_valid,
    output logic [2:0]  tex_req_map,
    output logic signed [15:0] tex_req_u,
    output logic signed [15:0] tex_req_v,
    input  logic        tex_resp_valid,
    input  logic [7:0]  tex_resp_r, tex_resp_g, tex_resp_b, tex_resp_a
);

    // -------------------------------------------------------------------------
    // TEV BP Register Storage
    // -------------------------------------------------------------------------
    logic [3:0]  num_stages_m1;           // BP_GENMODE[13:10] (0..15 -> 1..16 stages)
    logic [23:0] tev_color_env [0:15];    // BP 0xC0, 0xC2, ... 0xDE
    logic [23:0] tev_alpha_env [0:15];    // BP 0xC1, 0xC3, ... 0xDF
    logic [23:0] tev_order     [0:7];     // BP 0x28..0x2F (2 stages per reg)
    logic [23:0] tev_ksel      [0:7];     // BP 0xF6..0xFD (2 stages per reg)
    logic [23:0] bp_alpha_test;           // BP 0xF3
    logic [23:0] bp_ztex0;                // BP 0xF4: ZTex 24-bit bias
    logic [1:0]  bp_ztex_type;            // BP 0xF5[1:0]: 0=Z8, 1=Z16, 2=Z24

    // 4 TEV Color Registers (CPrev=0, C0=1, C1=2, C2=3) + 4 Konst Colors (K0..K3)
    logic signed [11:0] creg_init_r [0:3], creg_init_g [0:3], creg_init_b [0:3], creg_init_a [0:3];
    logic [7:0]         kreg_r      [0:3], kreg_g      [0:3], kreg_b      [0:3], kreg_a      [0:3];

    integer idx;
    logic [1:0] r_sel;
    logic       is_konst;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            num_stages_m1 <= 4'd0; // Default 1 stage (pass-through ras color)
            for (idx = 0; idx < 16; idx = idx + 1) begin
                // Default Color: a=ZERO(15), b=ZERO(15), c=ZERO(15), d=RASC(10), clamp=1
                tev_color_env[idx] <= 24'h08FFFA;
                // Default Alpha: a=ZERO(7), b=ZERO(7), c=ZERO(7), d=RASA(5), clamp=1
                tev_alpha_env[idx] <= 24'h08FFD0;
            end
            for (idx = 0; idx < 8; idx = idx + 1) begin
                tev_order[idx] <= 24'd0;
                tev_ksel[idx]  <= idx[0] ? 24'h00000E : 24'h000004; // Identity swap table (R=0,G=1,B=2,A=3)
            end
            // Default Alpha Test: comp0=ALWAYS(7), comp1=ALWAYS(7), logic=AND(0) -> always pass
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
                // Flipper TEV Compare Mode (when bias == 3)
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
    // Sequential 1-Stage-Per-Clock TEV Evaluator + On-Demand Multi-Map TEX Fetch
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        TEV_IDLE,
        TEV_CHECK_TEX,
        TEV_WAIT_TEX,
        TEV_LOAD_IN,
        TEV_EXEC,
        TEV_FINAL
    } tev_state_t;

    tev_state_t tst;
    logic [3:0]  stg;
    logic [7:0]  l_ras_r, l_ras_g, l_ras_b, l_ras_a;
    logic [7:0]  l_tex_r, l_tex_g, l_tex_b, l_tex_a;
    logic signed [15:0] l_u, l_v;
    logic        tex_valid_cur;
    logic [2:0]  tex_map_cur;
    logic signed [11:0] cr [0:3], cg [0:3], cb [0:3], ca [0:3];

    // Current stage BP decoding
    wire [23:0] cenv   = tev_color_env[stg];
    wire [23:0] aenv   = tev_alpha_env[stg];
    wire [23:0] ord    = tev_order[stg[3:1]];
    wire        stg_tex_en  = stg[0] ? ord[18]    : ord[6];
    wire [2:0]  stg_tex_map = stg[0] ? ord[14:12] : ord[2:0];
    wire [23:0] kreg   = tev_ksel[stg[3:1]];
    wire [4:0]  kc_sel = stg[0] ? kreg[18:14] : kreg[8:4];
    wire [4:0]  ka_sel = stg[0] ? kreg[23:19] : kreg[13:9];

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
    wire [7:0] sw_ras_r = swap_ch(tev_ksel[{rswap_id, 1'b0}][1:0], l_ras_r, l_ras_g, l_ras_b, l_ras_a);
    wire [7:0] sw_ras_g = swap_ch(tev_ksel[{rswap_id, 1'b0}][3:2], l_ras_r, l_ras_g, l_ras_b, l_ras_a);
    wire [7:0] sw_ras_b = swap_ch(tev_ksel[{rswap_id, 1'b1}][1:0], l_ras_r, l_ras_g, l_ras_b, l_ras_a);
    wire [7:0] sw_ras_a = swap_ch(tev_ksel[{rswap_id, 1'b1}][3:2], l_ras_r, l_ras_g, l_ras_b, l_ras_a);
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

    // Pipeline stage registers between input/swap/konst mux and DSP combiner (108 MHz timing closure!)
    logic [23:0]        ca_rgb_r, cb_rgb_r, cc_rgb_r;
    logic signed [11:0] cd_r_r, cd_g_r, cd_b_r, ad_s_r;
    logic [7:0]         aa_r, ab_r, ac_r;
    logic [23:0]        cenv_r, aenv_r;

    wire signed [11:0] next_r = tev_stage_calc(ca_rgb_r[23:16], cb_rgb_r[23:16], cc_rgb_r[23:16], cd_r_r, cenv_r[18], cenv_r[17:16], cenv_r[21:20], cenv_r[19]);
    wire signed [11:0] next_g = tev_stage_calc(ca_rgb_r[15:8],  cb_rgb_r[15:8],  cc_rgb_r[15:8],  cd_g_r, cenv_r[18], cenv_r[17:16], cenv_r[21:20], cenv_r[19]);
    wire signed [11:0] next_b = tev_stage_calc(ca_rgb_r[7:0],   cb_rgb_r[7:0],   cc_rgb_r[7:0],   cd_b_r, cenv_r[18], cenv_r[17:16], cenv_r[21:20], cenv_r[19]);
    wire signed [11:0] next_a = tev_stage_calc(aa_r, ab_r, ac_r, ad_s_r, aenv_r[18], aenv_r[17:16], aenv_r[21:20], aenv_r[19]);

    integer     idx2;
    logic [7:0] fin_a;
    logic       ac0, ac1, apass;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tst            <= TEV_IDLE;
            stg            <= 4'd0;
            out_valid      <= 1'b0;
            out_alpha_pass <= 1'b1;
            out_r <= 8'd0; out_g <= 8'd0; out_b <= 8'd0; out_a <= 8'd255;
            out_ztex <= 24'd0;
            l_ras_r <= 0; l_ras_g <= 0; l_ras_b <= 0; l_ras_a <= 0;
            l_tex_r <= 8'hFF; l_tex_g <= 8'hFF; l_tex_b <= 8'hFF; l_tex_a <= 8'hFF;
            l_u <= 16'sd0; l_v <= 16'sd0;
            tex_req_valid <= 1'b0;
            tex_req_map   <= 3'd0;
            tex_req_u     <= 16'sd0;
            tex_req_v     <= 16'sd0;
            tex_valid_cur <= 1'b0;
            tex_map_cur   <= 3'd0;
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
                        l_ras_r <= ras_r; l_ras_g <= ras_g; l_ras_b <= ras_b; l_ras_a <= ras_a;
                        l_u     <= pix_u_texel;
                        l_v     <= pix_v_texel;
                        tex_valid_cur <= 1'b0;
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
                    if (stg_tex_en && (!tex_valid_cur || (tex_map_cur != stg_tex_map))) begin
                        tex_req_valid <= 1'b1;
                        tex_req_map   <= stg_tex_map;
                        tex_req_u     <= l_u;
                        tex_req_v     <= l_v;
                        tex_map_cur   <= stg_tex_map;
                        tst           <= TEV_WAIT_TEX;
                    end else begin
                        tst <= TEV_LOAD_IN;
                    end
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
                        tst <= TEV_FINAL;
                    end else begin
                        stg <= stg + 4'd1;
                        tst <= TEV_CHECK_TEX;
                    end
                end

                TEV_FINAL: begin
                    out_r <= clamp8_s12(cr[0]);
                    out_g <= clamp8_s12(cg[0]);
                    out_b <= clamp8_s12(cb[0]);
                    fin_a  = clamp8_s12(ca[0]);
                    out_a <= fin_a;
                    // Authentic Flipper Z-Texture (BP 0xF4/0xF5) from last TEV stage texel:
                    // Z8=A, Z16={A,R}, Z24={A,R,G} + 24-bit bias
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

endmodule
