// gekko_fpu_ps.sv — Gekko IEEE-754 Single-Precision & Paired-Singles FPU
// 32 x 64-bit FPR file (ps0 = [63:32], ps1 = [31:0]), FPSCR, dual-lane DSP48E2-mapped
// FP32 multiply-add datapath supporting both PowerPC FP32 (op 59/63) and Gekko PS (op 4).
`timescale 1ns / 1ps

module gekko_fpu_ps (
    input  logic        clk,
    input  logic        rst_n,

    // Instruction Issue Interface from gekko_cpu
    input  logic        req_valid,
    input  logic [5:0]  req_opcd,     // Primary opcode: 4 (PS), 59 (FP32), 63 (FP64/Misc)
    input  logic [9:0]  req_xo,       // Extended opcode (bits [10:1])
    input  logic [4:0]  req_frd,      // Target FPR (or CR field in bits [4:2] for cmp)
    input  logic [4:0]  req_fra,
    input  logic [4:0]  req_frb,
    input  logic [4:0]  req_frc,
    input  logic        req_rc,

    // Direct FPR Load/Store Port (lfs/lfd/stfs/stfd/psq_l/psq_st)
    input  logic        fpr_wr_en,
    input  logic [4:0]  fpr_wr_idx,
    input  logic [63:0] fpr_wr_data,
    input  logic [4:0]  fpr_rd_idx,
    output logic [63:0] fpr_rd_data,

    // Result Interface back to gekko_cpu
    output logic        resp_valid,
    output logic        resp_cr_we,
    output logic [2:0]  resp_cr_field,
    output logic [3:0]  resp_cr_val,
    output logic [31:0] fpscr_out
);

    // 32 x 64-bit FPRs: ps0 in [63:32], ps1 in [31:0]
    logic [63:0] fpr [0:31];
    logic [31:0] fpscr;

    assign fpr_rd_data = fpr[fpr_rd_idx];
    assign fpscr_out   = fpscr;

    // -------------------------------------------------------------------------
    // Synthesizable IEEE-754 Single-Precision (FP32) Helpers
    // -------------------------------------------------------------------------
    function automatic logic [31:0] fp32_mul_core(
        input logic [31:0] a,
        input logic [31:0] b,
        input logic [47:0] prod
    );
        logic        sa, sb, sr;
        logic [7:0]  ea, eb;
        logic signed [10:0] exp_s;
        logic [22:0] mant;
        logic        r_bit, sticky, r_inc;
        logic [24:0] mant_r;
        begin
            sa = a[31]; sb = b[31];
            ea = a[30:23]; eb = b[30:23];
            sr = sa ^ sb;

            if (ea == 8'hFF || eb == 8'hFF) begin
                if ((ea == 8'hFF && a[22:0] != 0) || (eb == 8'hFF && b[22:0] != 0) ||
                    (ea == 8'hFF && eb == 0) || (eb == 8'hFF && ea == 0))
                    fp32_mul_core = 32'h7FC0_0000; // qNaN
                else
                    fp32_mul_core = {sr, 8'hFF, 23'd0};
            end else if (ea == 8'd0 || eb == 8'd0) begin
                fp32_mul_core = {sr, 31'd0};
            end else begin
                if (prod[47]) begin
                    exp_s  = $signed({3'b0, ea}) + $signed({3'b0, eb}) - 11'sd126;
                    mant   = prod[46:24];
                    r_bit  = prod[23];
                    sticky = |prod[22:0];
                end else begin
                    exp_s  = $signed({3'b0, ea}) + $signed({3'b0, eb}) - 11'sd127;
                    mant   = prod[45:23];
                    r_bit  = prod[22];
                    sticky = |prod[21:0];
                end

                r_inc  = r_bit && (sticky || mant[0]);
                mant_r = {2'b01, mant} + {24'd0, r_inc};
                if (mant_r[24]) begin
                    exp_s  = exp_s + 11'sd1;
                    mant   = mant_r[23:1];
                end else begin
                    mant   = mant_r[22:0];
                end

                if (exp_s <= 11'sd0)
                    fp32_mul_core = {sr, 31'd0};
                else if (exp_s >= 11'sd255)
                    fp32_mul_core = {sr, 8'hFF, 23'd0};
                else
                    fp32_mul_core = {sr, exp_s[7:0], mant};
            end
        end
    endfunction

    function automatic logic [31:0] fp32_add_core(
        input logic [31:0] a,
        input logic [31:0] b
    );
        logic        sa, sb, s_big, s_sml;
        logic [7:0]  ea, eb, e_big, e_sml;
        logic [22:0] fa, fb, f_big, f_sml;
        logic [26:0] m_big, m_sml, m_aligned;
        logic [7:0]  ediff;
        logic        sticky;
        logic [27:0] sum_m;
        logic [26:0] norm_m;
        logic signed [10:0] e_res;
        logic [4:0]  lz;
        logic        found_one;
        logic        r_bit, s_bit, r_inc;
        logic [24:0] mant_r;
        integer      k;
        begin
            sa = a[31]; ea = a[30:23]; fa = a[22:0];
            sb = b[31]; eb = b[30:23]; fb = b[22:0];

            if (ea == 8'hFF || eb == 8'hFF) begin
                if ((ea == 8'hFF && fa != 0) || (eb == 8'hFF && fb != 0))
                    fp32_add_core = 32'h7FC0_0000;
                else if (ea == 8'hFF && eb == 8'hFF && (sa != sb))
                    fp32_add_core = 32'h7FC0_0000;
                else if (ea == 8'hFF)
                    fp32_add_core = a;
                else
                    fp32_add_core = b;
            end else if (ea == 8'd0 && eb == 8'd0) begin
                fp32_add_core = {sa & sb, 31'd0};
            end else if (ea == 8'd0) begin
                fp32_add_core = b;
            end else if (eb == 8'd0) begin
                fp32_add_core = a;
            end else begin
                if ({ea, fa} >= {eb, fb}) begin
                    s_big = sa; e_big = ea; f_big = fa;
                    s_sml = sb; e_sml = eb; f_sml = fb;
                end else begin
                    s_big = sb; e_big = eb; f_big = fb;
                    s_sml = sa; e_sml = ea; f_sml = fa;
                end

                m_big = {1'b1, f_big, 3'b000};
                m_sml = {1'b1, f_sml, 3'b000};
                ediff = e_big - e_sml;

                if (ediff >= 8'd27) begin
                    m_aligned = 27'd1; // purely sticky
                end else begin
                    sticky = 1'b0;
                    for (k = 0; k < 27; k = k + 1) begin
                        if (k < ediff && m_sml[k]) sticky = 1'b1;
                    end
                    m_aligned = (m_sml >> ediff);
                    m_aligned[0] = m_aligned[0] | sticky;
                end

                if (s_big == s_sml) begin
                    sum_m = {1'b0, m_big} + {1'b0, m_aligned};
                    if (sum_m[27]) begin
                        e_res  = $signed({3'b0, e_big}) + 11'sd1;
                        norm_m = {sum_m[27:2], sum_m[1] | sum_m[0]};
                    end else begin
                        e_res  = $signed({3'b0, e_big});
                        norm_m = sum_m[26:0];
                    end
                end else begin
                    sum_m = {1'b0, m_big} - {1'b0, m_aligned};
                    if (sum_m[26:0] == 27'd0) begin
                        fp32_add_core = 32'd0;
                        e_res  = 11'sd0;
                        norm_m = 27'd0;
                    end else begin
                        lz        = 5'd0;
                        found_one = 1'b0;
                        for (k = 26; k >= 0; k = k - 1) begin
                            if (!found_one) begin
                                if (sum_m[k])
                                    found_one = 1'b1;
                                else
                                    lz = lz + 5'd1;
                            end
                        end
                        norm_m = sum_m[26:0] << lz;
                        e_res  = $signed({3'b0, e_big}) - $signed({6'b0, lz});
                    end
                end

                if (norm_m == 27'd0 || e_res <= 11'sd0) begin
                    fp32_add_core = 32'd0;
                end else begin
                    r_bit  = norm_m[2];
                    s_bit  = norm_m[1] | norm_m[0];
                    r_inc  = r_bit && (s_bit || norm_m[3]);
                    mant_r = {1'b0, norm_m[26:3]} + {24'd0, r_inc};
                    if (mant_r[24]) begin
                        e_res  = e_res + 11'sd1;
                        fp32_add_core = (e_res >= 11'sd255) ? {s_big, 8'hFF, 23'd0}
                                                            : {s_big, e_res[7:0], mant_r[23:1]};
                    end else begin
                        fp32_add_core = (e_res >= 11'sd255) ? {s_big, 8'hFF, 23'd0}
                                                            : {s_big, e_res[7:0], mant_r[22:0]};
                    end
                end
            end
        end
    endfunction

    function automatic logic [3:0] fp32_cmp(
        input logic [31:0] a,
        input logic [31:0] b
    );
        logic a_nan, b_nan, a_zero, b_zero;
        logic [30:0] amag, bmag;
        begin
            a_nan  = (a[30:23] == 8'hFF) && (a[22:0] != 0);
            b_nan  = (b[30:23] == 8'hFF) && (b[22:0] != 0);
            a_zero = (a[30:0] == 31'd0);
            b_zero = (b[30:0] == 31'd0);
            amag   = a[30:0];
            bmag   = b[30:0];
            if (a_nan || b_nan)
                fp32_cmp = 4'b0001; // Unordered
            else if (a_zero && b_zero)
                fp32_cmp = 4'b0010; // Equal
            else if (a[31] != b[31])
                fp32_cmp = a[31] ? 4'b1000 : 4'b0100; // Neg < Pos
            else if (amag == bmag)
                fp32_cmp = 4'b0010;
            else if (a[31] == 1'b0)
                fp32_cmp = (amag < bmag) ? 4'b1000 : 4'b0100;
            else
                fp32_cmp = (amag > bmag) ? 4'b1000 : 4'b0100;
        end
    endfunction

    // -------------------------------------------------------------------------
    // Stage 1: Operand Fetch + Dual-Lane 24x24 DSP48E2 Mantissa Multiply
    // -------------------------------------------------------------------------
    logic        s1_valid;
    logic [5:0]  s1_opcd;
    logic [9:0]  s1_xo;
    logic [4:0]  s1_frd;
    logic        s1_rc;
    logic [31:0] s1_a0, s1_a1, s1_b0, s1_b1, s1_c0, s1_c1;
    (* use_dsp = "yes" *) logic [47:0] s1_prod0, s1_prod1;

    wire [63:0] raw_a = fpr[req_fra];
    wire [63:0] raw_b = fpr[req_frb];
    wire [63:0] raw_c = fpr[req_frc];

    // Select C lane for scalar broadcast ops (ps_muls0/1, ps_madds0/1)
    logic [31:0] mul_c0, mul_c1;
    always_comb begin
        mul_c0 = raw_c[63:32];
        mul_c1 = raw_c[31:0];
        if (req_opcd == 6'd4) begin
            case (req_xo[4:0])
                5'd12, 5'd14: begin // ps_muls0, ps_madds0
                    mul_c0 = raw_c[63:32];
                    mul_c1 = raw_c[63:32];
                end
                5'd13, 5'd15: begin // ps_muls1, ps_madds1
                    mul_c0 = raw_c[31:0];
                    mul_c1 = raw_c[31:0];
                end
                default: ;
            endcase
        end
    end

    wire [23:0] ma0 = {1'b1, raw_a[54:32]};
    wire [23:0] ma1 = {1'b1, raw_a[22:0]};
    wire [23:0] mc0 = {1'b1, mul_c0[22:0]};
    wire [23:0] mc1 = {1'b1, mul_c1[22:0]};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            s1_valid <= 1'b0;
            s1_opcd  <= '0;
            s1_xo    <= '0;
            s1_frd   <= '0;
            s1_rc    <= 1'b0;
            s1_a0    <= '0; s1_a1 <= '0;
            s1_b0    <= '0; s1_b1 <= '0;
            s1_c0    <= '0; s1_c1 <= '0;
            s1_prod0 <= '0; s1_prod1 <= '0;
        end else begin
            s1_valid <= req_valid;
            if (req_valid) begin
                s1_opcd  <= req_opcd;
                s1_xo    <= req_xo;
                s1_frd   <= req_frd;
                s1_rc    <= req_rc;
                s1_a0    <= raw_a[63:32];
                s1_a1    <= raw_a[31:0];
                s1_b0    <= raw_b[63:32];
                s1_b1    <= raw_b[31:0];
                s1_c0    <= mul_c0;
                s1_c1    <= mul_c1;
                s1_prod0 <= {24'd0, ma0} * {24'd0, mc0};
                s1_prod1 <= {24'd0, ma1} * {24'd0, mc1};
            end
        end
    end

    // -------------------------------------------------------------------------
    // Stage 2: Normalize Mul + Add/Sub/Merge/Cmp + Writeback
    // -------------------------------------------------------------------------
    logic [31:0] p0, p1;
    logic [31:0] res0, res1;
    logic        write_fpr;
    logic        write_cr;
    logic [2:0]  cr_fld;
    logic [3:0]  cr_val;

    always_comb begin
        p0        = fp32_mul_core(s1_a0, s1_c0, s1_prod0);
        p1        = fp32_mul_core(s1_a1, s1_c1, s1_prod1);
        res0      = 32'd0;
        res1      = 32'd0;
        write_fpr = 1'b0;
        write_cr  = 1'b0;
        cr_fld    = s1_frd[4:2];
        cr_val    = 4'b0000;

        if (s1_opcd == 6'd4) begin
            // Gekko Paired-Singles (Primary Opcode 4)
            case (s1_xo[4:0])
                5'd10: begin // ps_sum0: ps0 = a0 + b1, ps1 = c1
                    res0 = fp32_add_core(s1_a0, s1_b1);
                    res1 = s1_c1;
                    write_fpr = 1'b1;
                end
                5'd11: begin // ps_sum1: ps0 = c0, ps1 = a0 + b1
                    res0 = s1_c0;
                    res1 = fp32_add_core(s1_a0, s1_b1);
                    write_fpr = 1'b1;
                end
                5'd12, 5'd13, 5'd25: begin // ps_muls0, ps_muls1, ps_mul
                    res0 = p0;
                    res1 = p1;
                    write_fpr = 1'b1;
                end
                5'd14, 5'd15, 5'd29: begin // ps_madds0, ps_madds1, ps_madd
                    res0 = fp32_add_core(p0, s1_b0);
                    res1 = fp32_add_core(p1, s1_b1);
                    write_fpr = 1'b1;
                end
                5'd20: begin // ps_sub
                    res0 = fp32_add_core(s1_a0, {~s1_b0[31], s1_b0[30:0]});
                    res1 = fp32_add_core(s1_a1, {~s1_b1[31], s1_b1[30:0]});
                    write_fpr = 1'b1;
                end
                5'd21: begin // ps_add
                    res0 = fp32_add_core(s1_a0, s1_b0);
                    res1 = fp32_add_core(s1_a1, s1_b1);
                    write_fpr = 1'b1;
                end
                5'd23: begin // ps_sel: (a >= 0) ? c : b
                    res0 = (!s1_a0[31] || s1_a0[30:0] == 0) ? s1_c0 : s1_b0;
                    res1 = (!s1_a1[31] || s1_a1[30:0] == 0) ? s1_c1 : s1_b1;
                    write_fpr = 1'b1;
                end
                5'd28: begin // ps_msub: a*c - b
                    res0 = fp32_add_core(p0, {~s1_b0[31], s1_b0[30:0]});
                    res1 = fp32_add_core(p1, {~s1_b1[31], s1_b1[30:0]});
                    write_fpr = 1'b1;
                end
                5'd30: begin // ps_nmsub: -(a*c - b)
                    res0 = fp32_add_core(p0, {~s1_b0[31], s1_b0[30:0]});
                    res1 = fp32_add_core(p1, {~s1_b1[31], s1_b1[30:0]});
                    res0[31] = ~res0[31];
                    res1[31] = ~res1[31];
                    write_fpr = 1'b1;
                end
                5'd31: begin // ps_nmadd: -(a*c + b)
                    res0 = fp32_add_core(p0, s1_b0);
                    res1 = fp32_add_core(p1, s1_b1);
                    res0[31] = ~res0[31];
                    res1[31] = ~res1[31];
                    write_fpr = 1'b1;
                end
                default: begin
                    // 10-bit XO paired-singles ops
                    case (s1_xo)
                        10'd0, 10'd32: begin // ps_cmpu0 / ps_cmpo0
                            write_cr = 1'b1;
                            cr_val   = fp32_cmp(s1_a0, s1_b0);
                        end
                        10'd64, 10'd96: begin // ps_cmpu1 / ps_cmpo1
                            write_cr = 1'b1;
                            cr_val   = fp32_cmp(s1_a1, s1_b1);
                        end
                        10'd40: begin // ps_neg
                            res0 = {~s1_b0[31], s1_b0[30:0]};
                            res1 = {~s1_b1[31], s1_b1[30:0]};
                            write_fpr = 1'b1;
                        end
                        10'd72: begin // ps_mr
                            res0 = s1_b0;
                            res1 = s1_b1;
                            write_fpr = 1'b1;
                        end
                        10'd136: begin // ps_nabs
                            res0 = {1'b1, s1_b0[30:0]};
                            res1 = {1'b1, s1_b1[30:0]};
                            write_fpr = 1'b1;
                        end
                        10'd264: begin // ps_abs
                            res0 = {1'b0, s1_b0[30:0]};
                            res1 = {1'b0, s1_b1[30:0]};
                            write_fpr = 1'b1;
                        end
                        10'd528: begin // ps_merge00
                            res0 = s1_a0; res1 = s1_b0; write_fpr = 1'b1;
                        end
                        10'd560: begin // ps_merge01
                            res0 = s1_a0; res1 = s1_b1; write_fpr = 1'b1;
                        end
                        10'd592: begin // ps_merge10
                            res0 = s1_a1; res1 = s1_b0; write_fpr = 1'b1;
                        end
                        10'd624: begin // ps_merge11
                            res0 = s1_a1; res1 = s1_b1; write_fpr = 1'b1;
                        end
                        default: ;
                    endcase
                end
            endcase
        end else if (s1_opcd == 6'd59) begin
            // Single-Precision FP (op 59): result placed in ps0 and duplicated to ps1 (Gekko spec)
            case (s1_xo[4:0])
                5'd20: begin // fsubs
                    res0 = fp32_add_core(s1_a0, {~s1_b0[31], s1_b0[30:0]});
                    res1 = res0; write_fpr = 1'b1;
                end
                5'd21: begin // fadds
                    res0 = fp32_add_core(s1_a0, s1_b0);
                    res1 = res0; write_fpr = 1'b1;
                end
                5'd25: begin // fmuls
                    res0 = p0;
                    res1 = res0; write_fpr = 1'b1;
                end
                5'd28: begin // fmsubs
                    res0 = fp32_add_core(p0, {~s1_b0[31], s1_b0[30:0]});
                    res1 = res0; write_fpr = 1'b1;
                end
                5'd29: begin // fmadds
                    res0 = fp32_add_core(p0, s1_b0);
                    res1 = res0; write_fpr = 1'b1;
                end
                5'd30: begin // fnmsubs
                    res0 = fp32_add_core(p0, {~s1_b0[31], s1_b0[30:0]});
                    res0[31] = ~res0[31];
                    res1 = res0; write_fpr = 1'b1;
                end
                5'd31: begin // fnmadds
                    res0 = fp32_add_core(p0, s1_b0);
                    res0[31] = ~res0[31];
                    res1 = res0; write_fpr = 1'b1;
                end
                default: ;
            endcase
        end else if (s1_opcd == 6'd63) begin
            // Floating-Point Misc / Compare (op 63)
            case (s1_xo)
                10'd0, 10'd32: begin // fcmpu / fcmpo
                    write_cr = 1'b1;
                    cr_val   = fp32_cmp(s1_a0, s1_b0);
                end
                10'd40: begin // fneg
                    res0 = {~s1_b0[31], s1_b0[30:0]}; res1 = s1_b1; write_fpr = 1'b1;
                end
                10'd72: begin // fmr
                    res0 = s1_b0; res1 = s1_b1; write_fpr = 1'b1;
                end
                10'd136: begin // fnabs
                    res0 = {1'b1, s1_b0[30:0]}; res1 = s1_b1; write_fpr = 1'b1;
                end
                10'd264: begin // fabs
                    res0 = {1'b0, s1_b0[30:0]}; res1 = s1_b1; write_fpr = 1'b1;
                end
                10'd583: begin // mffs
                    res0 = 32'd0; res1 = fpscr; write_fpr = 1'b1;
                end
                default: begin
                    // Allow FP32 fallback for op63 short-form ALU (fadd/fsub/fmul/fmadd)
                    case (s1_xo[4:0])
                        5'd20: begin res0 = fp32_add_core(s1_a0, {~s1_b0[31], s1_b0[30:0]}); res1 = s1_a1; write_fpr = 1'b1; end
                        5'd21: begin res0 = fp32_add_core(s1_a0, s1_b0); res1 = s1_a1; write_fpr = 1'b1; end
                        5'd25: begin res0 = p0; res1 = s1_a1; write_fpr = 1'b1; end
                        5'd29: begin res0 = fp32_add_core(p0, s1_b0); res1 = s1_a1; write_fpr = 1'b1; end
                        default: ;
                    endcase
                end
            endcase
        end
    end

    integer idx;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (idx = 0; idx < 32; idx = idx + 1)
                fpr[idx] <= 64'd0;
            fpscr         <= 32'd0;
            resp_valid    <= 1'b0;
            resp_cr_we    <= 1'b0;
            resp_cr_field <= 3'd0;
            resp_cr_val   <= 4'd0;
        end else begin
            resp_valid <= s1_valid;
            resp_cr_we <= 1'b0;

            if (fpr_wr_en) begin
                fpr[fpr_wr_idx] <= fpr_wr_data;
            end

            if (s1_valid) begin
                if (write_fpr) begin
                    fpr[s1_frd] <= {res0, res1};
                end
                if (write_cr) begin
                    resp_cr_we    <= 1'b1;
                    resp_cr_field <= cr_fld;
                    resp_cr_val   <= cr_val;
                    fpscr[15:12]  <= cr_val;
                end else if (s1_rc) begin
                    resp_cr_we    <= 1'b1;
                    resp_cr_field <= 3'd1; // CR1 updated on FP Rc=1
                    resp_cr_val   <= fpscr[31:28];
                end
            end
        end
    end

endmodule
