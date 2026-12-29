// gekko_fpu_ps.sv — Commercial-Grade Pipelined IEEE-754 FP64 + FP32 + Gekko Paired-Singles FPU
// Stores 32 FPRs as true Gekko architecture: fpr_ps0[63:0] (full IEEE-754 Double) + fpr_ps1[31:0] (FP32).
// Deeply pipelined multi-cycle FSM keeps every stage < 6 ns (closing >= 108-162 MHz on KV260!)
// while supporting full op 63 (FP64), op 59 (FP32), and op 4 (Gekko Paired-Singles).
`timescale 1ns / 1ps

module gekko_fpu_ps (
    input  logic        clk,
    input  logic        rst_n,

    // Instruction Issue Interface from gekko_cpu
    input  logic        req_valid,
    input  logic [5:0]  req_opcd,     // 4 (PS), 59 (FP32), 63 (FP64/Misc)
    input  logic [9:0]  req_xo,       // Extended opcode insn[10:1]
    input  logic [4:0]  req_frd,      // Target FPR (or CR field in [4:2] for cmp/mcrfs)
    input  logic [4:0]  req_fra,
    input  logic [4:0]  req_frb,
    input  logic [4:0]  req_frc,
    input  logic [7:0]  req_fm,       // Field mask for mtfsf (insn[24:17])
    input  logic [3:0]  req_imm,      // Imm for mtfsfi (insn[15:12])
    input  logic        req_rc,

    // Direct FPR Load/Store Port (lfs/lfd/psq_l/stfs/stfd/stfiwx/psq_st)
    input  logic        fpr_wr_en,
    input  logic [1:0]  fpr_wr_mode,  // 0: lfs (f32->ps0&ps1), 1: lfd (f64->ps0), 2: psq_l ({f32,f32}->ps0,ps1)
    input  logic [4:0]  fpr_wr_idx,
    input  logic [63:0] fpr_wr_data,
    input  logic [4:0]  fpr_rd_idx,
    output logic [63:0] fpr_rd_ps0,     // Raw 64-bit IEEE-754 double (for stfd / stfiwx)
    output logic [31:0] fpr_rd_ps0_f32, // Rounded FP32 of ps0 (for stfs / psq_st)
    output logic [31:0] fpr_rd_ps1_f32, // FP32 ps1 (for psq_st)

    // Result Interface back to gekko_cpu
    output logic        resp_valid,
    output logic        resp_cr_we,
    output logic [2:0]  resp_cr_field,
    output logic [3:0]  resp_cr_val,
    output logic [31:0] fpscr_out,

    // Wave 2 / B10-F1/F2 Pipelined & Async Issue / Scoreboard Interface
    output logic        fpu_can_accept_pipe,
    output logic        fpu_can_accept_nonpipe,
    output logic        fpu_can_accept_async,
    output logic        fpu_can_accept_fast_mv,
    output logic        fpu_pipe_busy,
    output logic [31:0] fpu_pending_mask,
    output logic [31:0] fpu_pipe_pending_mask,
    output logic [31:0] fpu_byp_pending_mask,
    output logic [31:0] fpr_ps0_exact_f32,
    output logic        fpu_cr_pending,
    output logic [3:0]  fpu_fast_cmp_val,
    output logic        fpu_resp_ex_cr_done,
    output logic        fpu_wr_f32_exact
);

    // -------------------------------------------------------------------------
    // Architectural FPR Bank: ps0 (64-bit IEEE-754 Double), ps1 (32-bit Single)
    // Plus shadow fpr_ps0_f32 (32x32b LUTRAM) for zero-latency dual-lane PS/FP32 issue!
    // -------------------------------------------------------------------------
    (* ram_style = "distributed" *) logic [63:0] fpr_ps0     [0:31];
    (* ram_style = "distributed" *) logic [31:0] fpr_ps0_f32 [0:31];
    (* ram_style = "distributed" *) logic [31:0] fpr_ps1     [0:31];
    logic [31:0] fpr_ps0_exact_f32_r;
    logic [31:0] fpr_ps0_exact_f32_out_r; // Pure-FF exact_f32 tracker with retiring p5 folded in!
    initial begin
        fpr_ps0_exact_f32_r     = 32'hFFFF_FFFF;
        fpr_ps0_exact_f32_out_r = 32'hFFFF_FFFF;
        for (int ii = 0; ii < 32; ii = ii + 1) begin
            fpr_ps0[ii]     = 64'd0;
            fpr_ps0_f32[ii] = 32'd0;
            fpr_ps1[ii]     = 32'd0;
        end
    end
    logic [31:0] fpscr;

    assign fpscr_out      = fpscr;

    // -------------------------------------------------------------------------
    // Exact IEEE-754 FP32 <-> FP64 Conversion Helpers (flat binary-tree CLZ, <2 ns)
    // -------------------------------------------------------------------------
    function automatic logic [63:0] fp32_to_fp64(input logic [31:0] f);
        logic        s;
        logic [7:0]  e;
        logic [22:0] m;
        logic [10:0] e64;
        logic [31:0] m32;
        logic [15:0] v16;
        logic [7:0]  v8;
        logic [3:0]  v4;
        logic [1:0]  v2;
        logic [4:0]  lz;
        logic [22:0] m_norm;
        begin
            s = f[31]; e = f[30:23]; m = f[22:0];
            if (e == 8'hFF) begin
                fp32_to_fp64 = {s, 11'h7FF, m, 29'd0};
            end else if (e == 8'd0) begin
                if (m == 23'd0) begin
                    fp32_to_fp64 = {s, 63'd0};
                end else begin
                    // Subnormal FP32 -> normal FP64 (flat 5-level binary-tree CLZ)
                    m32   = {m, 9'd0};
                    lz[4] = ~(|m32[31:16]);
                    v16   = lz[4] ? m32[15:0] : m32[31:16];
                    lz[3] = ~(|v16[15:8]);
                    v8    = lz[3] ? v16[7:0]  : v16[15:8];
                    lz[2] = ~(|v8[7:4]);
                    v4    = lz[2] ? v8[3:0]   : v8[7:4];
                    lz[1] = ~(|v4[3:2]);
                    v2    = lz[1] ? v4[1:0]   : v4[3:2];
                    lz[0] = ~v2[1];
                    m_norm = m << (lz + 5'd1);
                    e64    = 11'd896 - {6'd0, lz};
                    fp32_to_fp64 = {s, e64, m_norm, 29'd0};
                end
            end else begin
                e64 = {3'd0, e} + 11'd896; // 1023 - 127 = 896
                fp32_to_fp64 = {s, e64, m, 29'd0};
            end
        end
    endfunction

    function automatic logic [31:0] fp64_to_fp32(input logic [63:0] d);
        logic        s;
        logic [10:0] e;
        logic [51:0] m;
        logic signed [12:0] e32;
        logic [22:0] m32;
        logic        r_bit, sticky, r_inc;
        logic [24:0] mr;
        begin
            s = d[63]; e = d[62:52]; m = d[51:0];
            if (e == 11'h7FF) begin
                if (m != 52'd0)
                    fp64_to_fp32 = {s, 8'hFF, 1'b1, m[50:29]}; // qNaN
                else
                    fp64_to_fp32 = {s, 8'hFF, 23'd0};
            end else if (e == 11'd0) begin
                fp64_to_fp32 = {s, 31'd0};
            end else begin
                e32    = $signed({2'b0, e}) - 13'sd896;
                m32    = m[51:29];
                r_bit  = m[28];
                sticky = |m[27:0];
                r_inc  = r_bit && (sticky || m32[0]);
                mr     = {2'b01, m32} + {24'd0, r_inc};
                if (mr[24]) begin
                    e32 = e32 + 13'sd1;
                    m32 = mr[23:1];
                end else begin
                    m32 = mr[22:0];
                end
                if (e32 <= 13'sd0)
                    fp64_to_fp32 = {s, 31'd0};
                else if (e32 >= 13'sd255)
                    fp64_to_fp32 = {s, 8'hFF, 23'd0};
                else
                    fp64_to_fp32 = {s, e32[7:0], m32};
            end
        end
    endfunction

    // Fast normal-only FP32 -> FP64 expander for fp64_to_fp32() outputs (which never emit subnormals!).
    // Breaks the 11.958 ns Phase 17 #1 critical path (fp64_to_fp32 -> fp32_to_fp64 false mux chain!).
    function automatic logic [63:0] fp32_norm_to_fp64(input logic [31:0] f);
        logic        s;
        logic [7:0]  e;
        logic [22:0] m;
        begin
            s = f[31]; e = f[30:23]; m = f[22:0];
            if (e == 8'hFF)
                fp32_norm_to_fp64 = {s, 11'h7FF, m, 29'd0};
            else if (e == 8'd0)
                fp32_norm_to_fp64 = {s, 63'd0};
            else
                fp32_norm_to_fp64 = {s, {3'd0, e} + 11'd896, m, 29'd0};
        end
    endfunction

    // -------------------------------------------------------------------------
    // FP64 & FP32 Compare Helpers (fp32_cmp avoids converting PS1 operands to FP64!)
    // -------------------------------------------------------------------------
    function automatic logic [3:0] fp64_cmp(input logic [63:0] a, input logic [63:0] b);
        logic a_nan, b_nan, a_zero, b_zero;
        begin
            a_nan  = (a[62:52] == 11'h7FF) && (a[51:0] != 52'd0);
            b_nan  = (b[62:52] == 11'h7FF) && (b[51:0] != 52'd0);
            a_zero = (a[62:0] == 63'd0);
            b_zero = (b[62:0] == 63'd0);
            if (a_nan || b_nan)        fp64_cmp = 4'b0001; // Unordered
            else if (a_zero && b_zero) fp64_cmp = 4'b0010; // Equal
            else if (a[63] != b[63])   fp64_cmp = a[63] ? 4'b1000 : 4'b0100;
            else if (a[62:0] == b[62:0]) fp64_cmp = 4'b0010;
            else if (!a[63])           fp64_cmp = (a[62:0] < b[62:0]) ? 4'b1000 : 4'b0100;
            else                       fp64_cmp = (a[62:0] > b[62:0]) ? 4'b1000 : 4'b0100;
        end
    endfunction

    function automatic logic [3:0] fp32_cmp(input logic [31:0] a, input logic [31:0] b);
        logic a_nan, b_nan, a_zero, b_zero;
        begin
            a_nan  = (a[30:23] == 8'hFF) && (a[22:0] != 23'd0);
            b_nan  = (b[30:23] == 8'hFF) && (b[22:0] != 23'd0);
            a_zero = (a[30:0] == 31'd0);
            b_zero = (b[30:0] == 31'd0);
            if (a_nan || b_nan)          fp32_cmp = 4'b0001; // Unordered
            else if (a_zero && b_zero)   fp32_cmp = 4'b0010; // Equal
            else if (a[31] != b[31])     fp32_cmp = a[31] ? 4'b1000 : 4'b0100;
            else if (a[30:0] == b[30:0]) fp32_cmp = 4'b0010;
            else if (!a[31])             fp32_cmp = (a[30:0] < b[30:0]) ? 4'b1000 : 4'b0100;
            else                         fp32_cmp = (a[30:0] > b[30:0]) ? 4'b1000 : 4'b0100;
        end
    endfunction

    // GK-5: Shared 256 x 22-bit Block ROM (1 x RAMB18E2) for fres/ps_res (0..127) & frsqrte/ps_rsqrte (128..255)
    // Read synchronously during FS_DECODE_LANE -> ready in FS_DECODE_EXEC with 0 extra cycles!
    (* ram_style = "block" *) logic [21:0] fpu_lut_rom [0:255];
    initial begin
        // 0..127: fres_lut (128-entry PWL reciprocal: {y0[13:0], dy[7:0]}, err ~1.18e-4)
        fpu_lut_rom[  0]=22'h3FFFFD; fpu_lut_rom[  1]=22'h3F02FA; fpu_lut_rom[  2]=22'h3E08F6; fpu_lut_rom[  3]=22'h3D12F3;
        fpu_lut_rom[  4]=22'h3C1FEF; fpu_lut_rom[  5]=22'h3B30EB; fpu_lut_rom[  6]=22'h3A45E8; fpu_lut_rom[  7]=22'h395DE5;
        fpu_lut_rom[  8]=22'h3878E1; fpu_lut_rom[  9]=22'h3797DD; fpu_lut_rom[ 10]=22'h36BADB; fpu_lut_rom[ 11]=22'h35DFD8;
        fpu_lut_rom[ 12]=22'h3507D4; fpu_lut_rom[ 13]=22'h3433D2; fpu_lut_rom[ 14]=22'h3361CE; fpu_lut_rom[ 15]=22'h3293CC;
        fpu_lut_rom[ 16]=22'h31C7C9; fpu_lut_rom[ 17]=22'h30FEC6; fpu_lut_rom[ 18]=22'h3038C3; fpu_lut_rom[ 19]=22'h2F75C1;
        fpu_lut_rom[ 20]=22'h2EB4BE; fpu_lut_rom[ 21]=22'h2DF6BC; fpu_lut_rom[ 22]=22'h2D3AB9; fpu_lut_rom[ 23]=22'h2C81B7;
        fpu_lut_rom[ 24]=22'h2BCAB4; fpu_lut_rom[ 25]=22'h2B16B2; fpu_lut_rom[ 26]=22'h2A64B0; fpu_lut_rom[ 27]=22'h29B4AD;
        fpu_lut_rom[ 28]=22'h2907AC; fpu_lut_rom[ 29]=22'h285BA9; fpu_lut_rom[ 30]=22'h27B2A7; fpu_lut_rom[ 31]=22'h270BA5;
        fpu_lut_rom[ 32]=22'h2666A2; fpu_lut_rom[ 33]=22'h25C4A1; fpu_lut_rom[ 34]=22'h25239F; fpu_lut_rom[ 35]=22'h24849D;
        fpu_lut_rom[ 36]=22'h23E79B; fpu_lut_rom[ 37]=22'h234C99; fpu_lut_rom[ 38]=22'h22B397; fpu_lut_rom[ 39]=22'h221C96;
        fpu_lut_rom[ 40]=22'h218694; fpu_lut_rom[ 41]=22'h20F292; fpu_lut_rom[ 42]=22'h206090; fpu_lut_rom[ 43]=22'h1FD08F;
        fpu_lut_rom[ 44]=22'h1F418C; fpu_lut_rom[ 45]=22'h1EB58C; fpu_lut_rom[ 46]=22'h1E298A; fpu_lut_rom[ 47]=22'h1D9F88;
        fpu_lut_rom[ 48]=22'h1D1786; fpu_lut_rom[ 49]=22'h1C9185; fpu_lut_rom[ 50]=22'h1C0C84; fpu_lut_rom[ 51]=22'h1B8882;
        fpu_lut_rom[ 52]=22'h1B0681; fpu_lut_rom[ 53]=22'h1A857F; fpu_lut_rom[ 54]=22'h1A067E; fpu_lut_rom[ 55]=22'h19887D;
        fpu_lut_rom[ 56]=22'h190B7B; fpu_lut_rom[ 57]=22'h18907A; fpu_lut_rom[ 58]=22'h181679; fpu_lut_rom[ 59]=22'h179D77;
        fpu_lut_rom[ 60]=22'h172676; fpu_lut_rom[ 61]=22'h16B075; fpu_lut_rom[ 62]=22'h163B73; fpu_lut_rom[ 63]=22'h15C873;
        fpu_lut_rom[ 64]=22'h155571; fpu_lut_rom[ 65]=22'h14E470; fpu_lut_rom[ 66]=22'h14746F; fpu_lut_rom[ 67]=22'h14056D;
        fpu_lut_rom[ 68]=22'h13986D; fpu_lut_rom[ 69]=22'h132B6C; fpu_lut_rom[ 70]=22'h12BF6A; fpu_lut_rom[ 71]=22'h125569;
        fpu_lut_rom[ 72]=22'h11EC69; fpu_lut_rom[ 73]=22'h118367; fpu_lut_rom[ 74]=22'h111C66; fpu_lut_rom[ 75]=22'h10B666;
        fpu_lut_rom[ 76]=22'h105064; fpu_lut_rom[ 77]=22'h0FEC63; fpu_lut_rom[ 78]=22'h0F8963; fpu_lut_rom[ 79]=22'h0F2661;
        fpu_lut_rom[ 80]=22'h0EC561; fpu_lut_rom[ 81]=22'h0E645F; fpu_lut_rom[ 82]=22'h0E055F; fpu_lut_rom[ 83]=22'h0DA65E;
        fpu_lut_rom[ 84]=22'h0D485C; fpu_lut_rom[ 85]=22'h0CEC5C; fpu_lut_rom[ 86]=22'h0C905C; fpu_lut_rom[ 87]=22'h0C345A;
        fpu_lut_rom[ 88]=22'h0BDA59; fpu_lut_rom[ 89]=22'h0B8159; fpu_lut_rom[ 90]=22'h0B2858; fpu_lut_rom[ 91]=22'h0AD057;
        fpu_lut_rom[ 92]=22'h0A7956; fpu_lut_rom[ 93]=22'h0A2356; fpu_lut_rom[ 94]=22'h09CD54; fpu_lut_rom[ 95]=22'h097954;
        fpu_lut_rom[ 96]=22'h092554; fpu_lut_rom[ 97]=22'h08D152; fpu_lut_rom[ 98]=22'h087F52; fpu_lut_rom[ 99]=22'h082D51;
        fpu_lut_rom[100]=22'h07DC50; fpu_lut_rom[101]=22'h078C50; fpu_lut_rom[102]=22'h073C4F; fpu_lut_rom[103]=22'h06ED4E;
        fpu_lut_rom[104]=22'h069F4E; fpu_lut_rom[105]=22'h06514D; fpu_lut_rom[106]=22'h06044C; fpu_lut_rom[107]=22'h05B84C;
        fpu_lut_rom[108]=22'h056C4B; fpu_lut_rom[109]=22'h05214A; fpu_lut_rom[110]=22'h04D74A; fpu_lut_rom[111]=22'h048D49;
        fpu_lut_rom[112]=22'h044448; fpu_lut_rom[113]=22'h03FC48; fpu_lut_rom[114]=22'h03B447; fpu_lut_rom[115]=22'h036D47;
        fpu_lut_rom[116]=22'h032646; fpu_lut_rom[117]=22'h02E046; fpu_lut_rom[118]=22'h029A45; fpu_lut_rom[119]=22'h025544;
        fpu_lut_rom[120]=22'h021144; fpu_lut_rom[121]=22'h01CD44; fpu_lut_rom[122]=22'h018943; fpu_lut_rom[123]=22'h014642;
        fpu_lut_rom[124]=22'h010442; fpu_lut_rom[125]=22'h00C241; fpu_lut_rom[126]=22'h008141; fpu_lut_rom[127]=22'h004040;
        // 128..255: rsqrt_lut (128-entry 1/sqrt(x) 12-bit mantissa in bits [11:0])
        fpu_lut_rom[128]=22'h000FE0; fpu_lut_rom[129]=22'h000FA2; fpu_lut_rom[130]=22'h000F65; fpu_lut_rom[131]=22'h000F29;
        fpu_lut_rom[132]=22'h000EEF; fpu_lut_rom[133]=22'h000EB5; fpu_lut_rom[134]=22'h000E7D; fpu_lut_rom[135]=22'h000E46;
        fpu_lut_rom[136]=22'h000E10; fpu_lut_rom[137]=22'h000DDB; fpu_lut_rom[138]=22'h000DA7; fpu_lut_rom[139]=22'h000D73;
        fpu_lut_rom[140]=22'h000D41; fpu_lut_rom[141]=22'h000D0F; fpu_lut_rom[142]=22'h000CDF; fpu_lut_rom[143]=22'h000CAF;
        fpu_lut_rom[144]=22'h000C80; fpu_lut_rom[145]=22'h000C51; fpu_lut_rom[146]=22'h000C24; fpu_lut_rom[147]=22'h000BF7;
        fpu_lut_rom[148]=22'h000BCB; fpu_lut_rom[149]=22'h000B9F; fpu_lut_rom[150]=22'h000B75; fpu_lut_rom[151]=22'h000B4B;
        fpu_lut_rom[152]=22'h000B21; fpu_lut_rom[153]=22'h000AF9; fpu_lut_rom[154]=22'h000AD1; fpu_lut_rom[155]=22'h000AA9;
        fpu_lut_rom[156]=22'h000A83; fpu_lut_rom[157]=22'h000A5D; fpu_lut_rom[158]=22'h000A37; fpu_lut_rom[159]=22'h000A12;
        fpu_lut_rom[160]=22'h0009EE; fpu_lut_rom[161]=22'h0009CA; fpu_lut_rom[162]=22'h0009A7; fpu_lut_rom[163]=22'h000985;
        fpu_lut_rom[164]=22'h000963; fpu_lut_rom[165]=22'h000941; fpu_lut_rom[166]=22'h000920; fpu_lut_rom[167]=22'h0008FF;
        fpu_lut_rom[168]=22'h0008DF; fpu_lut_rom[169]=22'h0008C0; fpu_lut_rom[170]=22'h0008A0; fpu_lut_rom[171]=22'h000882;
        fpu_lut_rom[172]=22'h000863; fpu_lut_rom[173]=22'h000845; fpu_lut_rom[174]=22'h000828; fpu_lut_rom[175]=22'h00080B;
        fpu_lut_rom[176]=22'h0007EE; fpu_lut_rom[177]=22'h0007D2; fpu_lut_rom[178]=22'h0007B6; fpu_lut_rom[179]=22'h00079B;
        fpu_lut_rom[180]=22'h000780; fpu_lut_rom[181]=22'h000765; fpu_lut_rom[182]=22'h00074A; fpu_lut_rom[183]=22'h000730;
        fpu_lut_rom[184]=22'h000716; fpu_lut_rom[185]=22'h0006FD; fpu_lut_rom[186]=22'h0006E4; fpu_lut_rom[187]=22'h0006CB;
        fpu_lut_rom[188]=22'h0006B3; fpu_lut_rom[189]=22'h00069B; fpu_lut_rom[190]=22'h000683; fpu_lut_rom[191]=22'h00066B;
        fpu_lut_rom[192]=22'h000654; fpu_lut_rom[193]=22'h000629; fpu_lut_rom[194]=22'h0005FE; fpu_lut_rom[195]=22'h0005D4;
        fpu_lut_rom[196]=22'h0005AB; fpu_lut_rom[197]=22'h000582; fpu_lut_rom[198]=22'h00055B; fpu_lut_rom[199]=22'h000534;
        fpu_lut_rom[200]=22'h00050E; fpu_lut_rom[201]=22'h0004E9; fpu_lut_rom[202]=22'h0004C4; fpu_lut_rom[203]=22'h0004A0;
        fpu_lut_rom[204]=22'h00047D; fpu_lut_rom[205]=22'h00045A; fpu_lut_rom[206]=22'h000438; fpu_lut_rom[207]=22'h000416;
        fpu_lut_rom[208]=22'h0003F5; fpu_lut_rom[209]=22'h0003D5; fpu_lut_rom[210]=22'h0003B5; fpu_lut_rom[211]=22'h000396;
        fpu_lut_rom[212]=22'h000377; fpu_lut_rom[213]=22'h000359; fpu_lut_rom[214]=22'h00033B; fpu_lut_rom[215]=22'h00031E;
        fpu_lut_rom[216]=22'h000301; fpu_lut_rom[217]=22'h0002E5; fpu_lut_rom[218]=22'h0002C9; fpu_lut_rom[219]=22'h0002AE;
        fpu_lut_rom[220]=22'h000293; fpu_lut_rom[221]=22'h000278; fpu_lut_rom[222]=22'h00025E; fpu_lut_rom[223]=22'h000244;
        fpu_lut_rom[224]=22'h00022B; fpu_lut_rom[225]=22'h000212; fpu_lut_rom[226]=22'h0001F9; fpu_lut_rom[227]=22'h0001E1;
        fpu_lut_rom[228]=22'h0001C9; fpu_lut_rom[229]=22'h0001B2; fpu_lut_rom[230]=22'h00019A; fpu_lut_rom[231]=22'h000184;
        fpu_lut_rom[232]=22'h00016D; fpu_lut_rom[233]=22'h000157; fpu_lut_rom[234]=22'h000141; fpu_lut_rom[235]=22'h00012C;
        fpu_lut_rom[236]=22'h000117; fpu_lut_rom[237]=22'h000102; fpu_lut_rom[238]=22'h0000ED; fpu_lut_rom[239]=22'h0000D9;
        fpu_lut_rom[240]=22'h0000C5; fpu_lut_rom[241]=22'h0000B1; fpu_lut_rom[242]=22'h00009E; fpu_lut_rom[243]=22'h00008B;
        fpu_lut_rom[244]=22'h000078; fpu_lut_rom[245]=22'h000066; fpu_lut_rom[246]=22'h000053; fpu_lut_rom[247]=22'h000041;
        fpu_lut_rom[248]=22'h000030; fpu_lut_rom[249]=22'h00001E; fpu_lut_rom[250]=22'h00000D; fpu_lut_rom[251]=22'h000000;
        fpu_lut_rom[252]=22'h000000; fpu_lut_rom[253]=22'h000000; fpu_lut_rom[254]=22'h000000; fpu_lut_rom[255]=22'h000000;
    end

    // -------------------------------------------------------------------------
    // Pipelined Unified IEEE-754 FP64/FP32/PS Execution FSM (B10-F2 Async!)
    // -------------------------------------------------------------------------
    typedef enum logic [4:0] {
        FS_IDLE,
        FS_DECODE_LANE,
        FS_DECODE_LA1,
        FS_DECODE_EXEC,
        FS_MUL_P1,
        FS_MUL_P2,
        FS_MUL_SUM,
        FS_MUL_NORM1,
        FS_MUL_NORM2,
        FS_ADD_PREP,
        FS_ADD_ALIGN,
        FS_ADD_SUM,
        FS_ADD_CLZ,
        FS_ADD_NORM,
        FS_DIV_LOOP,
        FS_DIV_NORM,
        FS_LANE_DONE,
        FS_WB,
        FS_CTIW,
        FS_CTIW_SHIFT,
        FS_CTIW_WB,
        FS_FRSP
    } fpu_st_t;

    fpu_st_t fst;

    // Batch 11a: Registered async FP64 writeback staging (breaks Path #10: lane_res -> fp64_to_fp32 -> LUTRAM!)
    logic [63:0] wb_ps0_r;
    logic [31:0] wb_ps0_f32_r, wb_ps1_r;
    logic        wb_ps1_we_r, wb_exact_r;

    // Latched request fields
    logic [5:0]  r_opcd;
    logic [9:0]  r_xo;
    logic [4:0]  r_frd;
    logic [7:0]  r_fm;
    logic [3:0]  r_imm;
    logic        r_rc;
    logic        r_is_ps;
    logic        r_is_f32;
    logic        r_lane;       // 0 = ps0 / scalar, 1 = ps1
    logic [63:0] r_b0;
    logic [31:0] r_a1, r_b1;

    // Active scalar FP64 operands for current lane
    logic [63:0] op_a, op_b, op_c;
    logic [63:0] lane_res;
    logic [31:0] ps0_res_f32;
    logic        do_fma;       // After MUL, continue into ADD with op_b
    logic        sub_b;        // Flip sign of op_b in ADD
    logic        neg_final;    // Flip sign of final result (nmadd/nmsub)

    // B10-F2: Parallel Reset-Free 6-DSP48E2 53x53 FP64 Multiplier (MREG=1, PREG=1, 0 DPIR-2!)
    logic        m_sign;
    logic signed [12:0] m_exp;
    logic        m_special;
    logic [63:0] m_special_val;
    (* use_dsp = "yes" *) logic signed [44:0] m_m00, m_m01, m_m02, m_m10, m_m11, m_m12; // MREG=1 (reset-free!)
    logic signed [44:0] m_p00, m_p01, m_p02, m_p10, m_p11, m_p12;                       // PREG=1 (reset-free!)
    logic [54:0]  m_top55; // Bits [105:51] of implicit-1 + c51 top terms
    logic [105:0] prod106;
    // FS_MUL_NORM1 -> FS_MUL_NORM2 pipeline registers (cuts -2.204 ns timing path!)
    logic signed [12:0] m_norm_exp;
    logic [51:0] m_norm_frac;
    logic        m_norm_rbit, m_norm_sticky;

    // Pipelined FP64 Adder registers (B9-7 2-stage barrel align & norm!)
    logic [63:0] add_x, add_y;
    logic        a_s_big, a_s_sml;
    logic [10:0] a_e_big;
    logic signed [12:0] a_e_cur;
    logic [55:0] a_m_big, a_m_sml;
    logic [10:0] a_ediff;
    logic        a_special;
    logic [63:0] a_special_val;
    logic [56:0] a_sum;
    logic        a_is_zero;

    // B10-F2: Radix-4 IEEE-754 FP64/FP32 Divider registers (2 bits/cycle: 14 cyc fdivs, 28 cyc fdiv!)
    logic        d_sign;
    logic signed [12:0] d_exp;
    logic [5:0]  d_cnt;
    logic [55:0] d_rem;
    logic [55:0] d_den;
    logic [55:0] d_den3;
    logic [55:0] d_quot;

    // Scratch vars for combinational calc inside always_ff
    logic [51:0] m_frac_t;
    logic        r_bit_t, sticky_t, r_inc_t;
    logic [53:0] m_rnd_t;
    logic signed [12:0] e_tmp;
    logic [63:0] res_fp64;
    logic [31:0] res_fp32;
    logic [10:0] rs_e;
    integer      k;

    // Shared pipeline metadata across 5 stages (Batch 11a: split Stage 4 into 4a LZC + 4b shift/round/pack!)
    logic       p1_v, p2_v, p3_v, p4_v, p5_v;
    logic [4:0] p1_frd, p2_frd, p3_frd, p4_frd, p5_frd;
    logic       p1_rc,  p2_rc,  p3_rc,  p4_rc,  p5_rc;
    logic       p1_f32, p2_f32, p3_f32, p4_f32, p5_f32; // 1 = op59 duplicate lane0 -> ps0 & ps1
    logic [31:0] p5_res [0:1];
    wire  [63:0] p5_res0_d64 = fp32_norm_to_fp64(p5_res[0]);

    // Batch 11a: Pure-FF 32-bit pending masks & busy/CR flags (eliminates r_frd -> 5->32 decode!)
    logic [31:0] fpu_pending_mask_r, fpu_byp_pending_mask_r;
    logic        fpu_pipe_busy_r, fpu_cr_pending_r;

    // Raw FPR LUTRAM reads
    wire [63:0] ra_ps0_w     = fpr_ps0[req_fra];
    wire [63:0] rb_ps0_w     = fpr_ps0[req_frb];
    wire [63:0] rc_ps0_w     = fpr_ps0[req_frc];
    wire [31:0] ra_ps0_f32_w = fpr_ps0_f32[req_fra];
    wire [31:0] rb_ps0_f32_w = fpr_ps0_f32[req_frb];
    wire [31:0] rc_ps0_f32_w = fpr_ps0_f32[req_frc];
    wire [31:0] ra_ps1_w     = fpr_ps1[req_fra];
    wire [31:0] rb_ps1_w     = fpr_ps1[req_frb];
    wire [31:0] rc_ps1_w     = fpr_ps1[req_frc];

    wire [31:0] wr_f32_in  = (fpr_wr_mode == 2'd0) ? fpr_wr_data[31:0] : fpr_wr_data[63:32];
    wire [31:0] wr_lfd_f32 = fp64_to_fp32(fpr_wr_data);
    wire [10:0] wr_lfd_e   = fpr_wr_data[62:52];
    wire        wr_lfd_exact_f32 = (fpr_wr_data[28:0] == 29'd0) &&
                                   ((wr_lfd_e == 11'd0 && fpr_wr_data[51:0] == 52'd0) ||
                                    (wr_lfd_e == 11'h7FF) ||
                                    (wr_lfd_e >= 11'd897 && wr_lfd_e <= 11'd1150));
    wire        wr_f32_exact     = (wr_f32_in[30:23] != 8'd0) || (wr_f32_in[22:0] == 23'd0);
    // Fast 2-LUT normal-exponent check for EX bypass guard (cuts 23-bit mantissa compare off Path #4!)
    wire        wr_f32_exp_nz    = (fpr_wr_mode == 2'd0) ? (fpr_wr_data[30:23] != 8'd0) : (fpr_wr_data[62:55] != 8'd0);
    assign      fpu_wr_f32_exact = wr_f32_exp_nz;
    // Fast 0.4 ns normal-only FP32->FP64 expander for fpr_wr_en bypass (subnormal/zero FP32 stalls 1 cyc in EX!)
    wire [63:0] wr_ps0_byp_fast  = (fpr_wr_mode == 2'd1) ? fpr_wr_data : fp32_norm_to_fp64(wr_f32_in);

    // B10-F1: Store Read Port with direct p5_res -> store & fpr_wr_en -> store bypasses!
    wire rd_hit_wr     = fpr_wr_en && (fpr_wr_idx == fpr_rd_idx);
    wire rd_hit_wr_f32 = rd_hit_wr && (fpr_wr_mode != 2'd1);
    wire rd_hit_p5     = p5_v && (p5_frd == fpr_rd_idx);

    assign fpr_rd_ps0     = rd_hit_wr     ? wr_ps0_byp_fast :
                            rd_hit_p5     ? p5_res0_d64     : fpr_ps0[fpr_rd_idx];
    assign fpr_rd_ps0_f32 = rd_hit_wr_f32 ? wr_f32_in       :
                            rd_hit_p5     ? p5_res[0]       : fpr_ps0_f32[fpr_rd_idx];
    assign fpr_rd_ps1_f32 = rd_hit_wr_f32 ? fpr_wr_data[31:0] :
                            rd_hit_p5     ? (p5_f32 ? p5_res[0] : p5_res[1]) : fpr_ps1[fpr_rd_idx];

    // Pure-FF exact-FP32 tracker (eliminates fpr_wr_mode -> 32b decode -> 32:1 mux on Path #4!)
    assign fpr_ps0_exact_f32 = fpr_ps0_exact_f32_out_r;

    // B10-F1: Bypassed FPU S0 / Fast-Cmp / Async-FSM Operand Reads (p5 -> S0 & fpr_wr_en -> S0!)
    wire [31:0] ra_f32_byp = (fpr_wr_en && (fpr_wr_mode != 2'd1) && (fpr_wr_idx == req_fra)) ? wr_f32_in :
                             (p5_v && (p5_frd == req_fra))                                  ? p5_res[0] : ra_ps0_f32_w;
    wire [31:0] rb_f32_byp = (fpr_wr_en && (fpr_wr_mode != 2'd1) && (fpr_wr_idx == req_frb)) ? wr_f32_in :
                             (p5_v && (p5_frd == req_frb))                                  ? p5_res[0] : rb_ps0_f32_w;
    wire [31:0] rc_f32_byp = (fpr_wr_en && (fpr_wr_mode != 2'd1) && (fpr_wr_idx == req_frc)) ? wr_f32_in :
                             (p5_v && (p5_frd == req_frc))                                  ? p5_res[0] : rc_ps0_f32_w;
    wire [31:0] ra_ps1_byp = (fpr_wr_en && (fpr_wr_mode != 2'd1) && (fpr_wr_idx == req_fra)) ? fpr_wr_data[31:0] :
                             (p5_v && (p5_frd == req_fra))                                  ? (p5_f32 ? p5_res[0] : p5_res[1]) : ra_ps1_w;
    wire [31:0] rb_ps1_byp = (fpr_wr_en && (fpr_wr_mode != 2'd1) && (fpr_wr_idx == req_frb)) ? fpr_wr_data[31:0] :
                             (p5_v && (p5_frd == req_frb))                                  ? (p5_f32 ? p5_res[0] : p5_res[1]) : rb_ps1_w;
    wire [31:0] rc_ps1_byp = (fpr_wr_en && (fpr_wr_mode != 2'd1) && (fpr_wr_idx == req_frc)) ? fpr_wr_data[31:0] :
                             (p5_v && (p5_frd == req_frc))                                  ? (p5_f32 ? p5_res[0] : p5_res[1]) : rc_ps1_w;
    wire [63:0] ra_ps0_byp = (fpr_wr_en && (fpr_wr_idx == req_fra)) ? wr_ps0_byp_fast :
                             (p5_v && (p5_frd == req_fra))          ? p5_res0_d64     : ra_ps0_w;
    wire [63:0] rb_ps0_byp = (fpr_wr_en && (fpr_wr_idx == req_frb)) ? wr_ps0_byp_fast :
                             (p5_v && (p5_frd == req_frb))          ? p5_res0_d64     : rb_ps0_w;
    wire [63:0] rc_ps0_byp = (fpr_wr_en && (fpr_wr_idx == req_frc)) ? wr_ps0_byp_fast :
                             (p5_v && (p5_frd == req_frc))          ? p5_res0_d64     : rc_ps0_w;

    // 1 shared fp64_to_fp32 unit for FSM (LANE_DONE, FRSP)
    wire [63:0] f64_to_f32_in   = (fst == FS_LANE_DONE) ? lane_res : r_b0;
    wire [31:0] f64_to_f32_w    = fp64_to_fp32(f64_to_f32_in);
    wire [63:0] f64_to_f32_d64  = fp32_norm_to_fp64(f64_to_f32_w);

    // 2 decoupled fp32_to_fp64 converters so async FP64 FSM lane-1 NEVER conflicts with fpr_wr_en/fast_mv!
    wire [31:0] f32_wr_conv_in  = fpr_wr_en ? wr_f32_in : ra_ps1_w;
    wire [63:0] f32_to_f64_wr   = fp32_to_fp64(f32_wr_conv_in);
    wire [31:0] f32_fsm_conv_in = (fst == FS_DECODE_LA1) ? r_a1 : r_b1;
    wire [63:0] f32_to_f64_fsm  = fp32_to_fp64(f32_fsm_conv_in);

    // Shared fres / rsqrt RAMB18E2 ROM synchronous read during FS_DECODE_LANE
    wire [63:0] lut_op_b  = (r_is_ps && r_lane) ? f32_to_f64_fsm : op_b;
    wire [7:0]  lut_raddr = (r_xo[4:0] == 5'd26) ? {1'b1, ~lut_op_b[52], lut_op_b[51:46]}
                                                 : {1'b0,  lut_op_b[51:45]};
    logic [21:0] lut_rdata;
    always_ff @(posedge clk) begin
        if (fst == FS_DECODE_LANE)
            lut_rdata <= fpu_lut_rom[lut_raddr];
    end

    // B10-F1: Dedicated 1-cycle Non-Draining Fast Compare Unit (supports op=63 fcmpu/fcmpo & op=4 ps_cmp*)
    wire        fast_cmp_use_ps1 = (req_opcd == 6'd4) && (req_xo == 10'd64 || req_xo == 10'd96);
    wire [3:0]  fast_cmp_res_w   = fast_cmp_use_ps1 ? fp32_cmp(ra_ps1_byp, rb_ps1_byp)
                                                    : fp64_cmp(ra_ps0_byp, rb_ps0_byp);
    assign      fpu_fast_cmp_val = fast_cmp_res_w;

    // =========================================================================
    // B10-F1/F2: Request Classification & 4-Stage Dual-Lane FMA Engine
    //   - Fast Compare (1-cyc, non-draining): op63 fcmpu/fcmpo, op4 ps_cmp*
    //   - Fast Move/Sign/Merge (1-cyc, non-draining, exact & non-exact 64-bit!):
    //       op63 fmr/fneg/fabs/fnabs, op4 ps_mr/neg/abs/nabs/merge00..11
    //   - 4-Stage Dual-Lane FMA: op4 A-form & exact op59 A-form
    //   - Serializing FPSCR ops: mffs/mtfsf/mtfsb*/mtfsfi/mcrfs
    //   - Async Non-Blocking FP64 FSM: op63 arith/frsp/fctiw*/fdiv, non-exact op59, op4 div/res/rsqrte
    // =========================================================================
    wire [4:0] req_xo5 = req_xo[4:0];
    wire req_is_fast_cmp = ((req_opcd == 6'd63) && (req_xo == 10'd0 || req_xo == 10'd32)) ||
                           ((req_opcd == 6'd4)  && (req_xo == 10'd0 || req_xo == 10'd32 || req_xo == 10'd64 || req_xo == 10'd96));
    wire req_is_fast_mv  = ((req_opcd == 6'd63) && (req_xo == 10'd40 || req_xo == 10'd72 || req_xo == 10'd136 || req_xo == 10'd264)) ||
                           ((req_opcd == 6'd4)  && (req_xo == 10'd40 || req_xo == 10'd72 || req_xo == 10'd136 || req_xo == 10'd264 ||
                                                    req_xo == 10'd528 || req_xo == 10'd560 || req_xo == 10'd592 || req_xo == 10'd624));
    wire req_is_fpscr_op = (req_opcd == 6'd63) && (
        req_xo == 10'd38 || req_xo == 10'd64 || req_xo == 10'd70 ||
        req_xo == 10'd134 || req_xo == 10'd583 || req_xo == 10'd711
    );
    wire req_is_ps_pipe = (req_opcd == 6'd4) && (
        req_xo5 == 5'd10 || req_xo5 == 5'd11 || req_xo5 == 5'd12 || req_xo5 == 5'd13 ||
        req_xo5 == 5'd14 || req_xo5 == 5'd15 || req_xo5 == 5'd20 || req_xo5 == 5'd21 ||
        req_xo5 == 5'd23 || req_xo5 == 5'd25 || req_xo5 == 5'd28 || req_xo5 == 5'd29 ||
        req_xo5 == 5'd30 || req_xo5 == 5'd31
    );
    // Op 59 (fadds/fsubs/fmuls/fmadds/etc.) operates on 64-bit FP64 FPRs in PowerPC Gekko
    // (critical for CodeWarrior int->float via lfd 0x43300000_xxxxxxxx + fsubs!).
    // Matches gekko_cpu ex_f32_needs_fp64 cleanly using pure FF fpr_ps0_exact_f32_out_r + normal lfs/psq_l match!
    wire req_f32_uses_b = (req_xo5 != 5'd25);
    wire req_f32_uses_c = (req_xo5 != 5'd20) && (req_xo5 != 5'd21);
    wire req_wr_exact_b = fpr_wr_en && (fpr_wr_mode != 2'd1);
    wire req_fra_exact  = fpr_ps0_exact_f32_out_r[req_fra] || (req_wr_exact_b && (fpr_wr_idx == req_fra));
    wire req_frb_exact  = fpr_ps0_exact_f32_out_r[req_frb] || (req_wr_exact_b && (fpr_wr_idx == req_frb));
    wire req_frc_exact  = fpr_ps0_exact_f32_out_r[req_frc] || (req_wr_exact_b && (fpr_wr_idx == req_frc));
    wire req_f32_exact  = req_fra_exact &&
                          (!req_f32_uses_b || req_frb_exact) &&
                          (!req_f32_uses_c || req_frc_exact);
    wire req_is_f32_pipe = (req_opcd == 6'd59) && req_f32_exact && (
        req_xo5 == 5'd20 || req_xo5 == 5'd21 || req_xo5 == 5'd25 ||
        req_xo5 == 5'd28 || req_xo5 == 5'd29 || req_xo5 == 5'd30 || req_xo5 == 5'd31
    );
    wire req_is_pipe_op = req_is_ps_pipe || req_is_f32_pipe;
    wire req_is_fsm_op  = !req_is_pipe_op && !req_is_fast_mv && !req_is_fast_cmp && !req_is_fpscr_op;

    wire pipe_any_v       = p1_v | p2_v | p3_v | p4_v | p5_v;
    wire fp64_wb_active   = (fst == FS_WB) || (fst == FS_CTIW_WB);
    // FPR write port priority: fpr_wr_en > fp64_wb_active > p5_v > fast_mv (zero starvation!)
    wire pipe_stall       = (fpr_wr_en || fp64_wb_active) && p5_v;

    assign fpu_can_accept_pipe    = !pipe_stall;
    assign fpu_can_accept_async   = (fst == FS_IDLE);
    assign fpu_can_accept_fast_mv = !fpr_wr_en && !p5_v && !fp64_wb_active;
    assign fpu_can_accept_nonpipe = (fst == FS_IDLE) && !pipe_any_v;
    assign fpu_pipe_busy          = fpu_pipe_busy_r;
    assign fpu_cr_pending         = fpu_cr_pending_r;

    wire pipe_issue     = req_valid && req_is_pipe_op  && !pipe_stall;
    wire fast_cmp_issue = req_valid && req_is_fast_cmp;
    wire fast_mv_issue  = req_valid && req_is_fast_mv  && fpu_can_accept_fast_mv;
    wire fpscr_issue    = req_valid && req_is_fpscr_op && (fst == FS_IDLE) && !pipe_any_v && !fpr_wr_en;
    wire fsm_issue      = req_valid && req_is_fsm_op   && (fst == FS_IDLE);

    // Batch 11a: Pure-FF 32-bit in-flight FPR scoreboards (0 combinational 5->32 decoders on output!)
    assign fpu_pending_mask      = fpu_pending_mask_r;
    assign fpu_byp_pending_mask  = fpu_byp_pending_mask_r;
    assign fpu_pipe_pending_mask = pipe_stall ? fpu_pending_mask_r : fpu_byp_pending_mask_r;

    // Lane 0 & Lane 1 Issue Operand Routing (combinational at S0, with p4 & fpr_wr_en bypass!)
    logic [31:0] ln_a [0:1], ln_b [0:1], ln_c [0:1];
    logic        ln_no_add [0:1], ln_sub_b [0:1], ln_neg_fin [0:1];
    logic        ln_byp_en [0:1];
    logic [31:0] ln_byp_val [0:1];

    function automatic logic [31:0] fp32_sel(input logic [31:0] a, input logic [31:0] b, input logic [31:0] c);
        begin
            if ((a[30:23] == 8'hFF && a[22:0] != 23'd0) || (a[31] && a[30:0] != 31'd0))
                fp32_sel = b;
            else
                fp32_sel = c;
        end
    endfunction

    always_comb begin
        // Default: standard paired-single FMA (a * c + b)
        ln_a[0] = ra_f32_byp; ln_b[0] = rb_f32_byp; ln_c[0] = rc_f32_byp;
        ln_a[1] = ra_ps1_byp; ln_b[1] = rb_ps1_byp; ln_c[1] = rc_ps1_byp;
        ln_no_add[0]  = 1'b0; ln_no_add[1]  = 1'b0;
        ln_sub_b[0]   = 1'b0; ln_sub_b[1]   = 1'b0;
        ln_neg_fin[0] = 1'b0; ln_neg_fin[1] = 1'b0;
        ln_byp_en[0]  = 1'b0; ln_byp_en[1]  = 1'b0;
        ln_byp_val[0] = 32'd0; ln_byp_val[1] = 32'd0;

        case (req_xo5)
            5'd10: begin // ps_sum0: ps0 = a0 + b1, ps1 = c1
                ln_a[0] = ra_f32_byp; ln_b[0] = rb_ps1_byp; ln_c[0] = 32'h3F80_0000;
                ln_byp_en[1] = 1'b1; ln_byp_val[1] = rc_ps1_byp;
            end
            5'd11: begin // ps_sum1: ps0 = c0, ps1 = a0 + b1
                ln_byp_en[0] = 1'b1; ln_byp_val[0] = rc_f32_byp;
                ln_a[1] = ra_f32_byp; ln_b[1] = rb_ps1_byp; ln_c[1] = 32'h3F80_0000;
            end
            5'd12: begin // ps_muls0: ps0 = a0 * c0, ps1 = a1 * c0
                ln_c[1] = rc_f32_byp;
                ln_no_add[0] = 1'b1; ln_no_add[1] = 1'b1;
            end
            5'd13: begin // ps_muls1: ps0 = a0 * c1, ps1 = a1 * c1
                ln_c[0] = rc_ps1_byp;
                ln_no_add[0] = 1'b1; ln_no_add[1] = 1'b1;
            end
            5'd14: begin // ps_madds0: ps0 = a0*c0 + b0, ps1 = a1*c0 + b1
                ln_c[1] = rc_f32_byp;
            end
            5'd15: begin // ps_madds1: ps0 = a0*c1 + b0, ps1 = a1*c1 + b1
                ln_c[0] = rc_ps1_byp;
            end
            5'd20: begin // ps_sub / fsubs: a * 1.0 - b
                ln_c[0] = 32'h3F80_0000; ln_c[1] = 32'h3F80_0000;
                ln_sub_b[0] = 1'b1; ln_sub_b[1] = 1'b1;
            end
            5'd21: begin // ps_add / fadds: a * 1.0 + b
                ln_c[0] = 32'h3F80_0000; ln_c[1] = 32'h3F80_0000;
            end
            5'd23: begin // ps_sel
                ln_byp_en[0] = 1'b1; ln_byp_val[0] = fp32_sel(ra_f32_byp, rb_f32_byp, rc_f32_byp);
                ln_byp_en[1] = 1'b1; ln_byp_val[1] = fp32_sel(ra_ps1_byp, rb_ps1_byp, rc_ps1_byp);
            end
            5'd25: begin // ps_mul / fmuls
                ln_no_add[0] = 1'b1; ln_no_add[1] = 1'b1;
            end
            5'd28: begin // ps_msub / fmsubs: a*c - b
                ln_sub_b[0] = 1'b1; ln_sub_b[1] = 1'b1;
            end
            5'd29: begin // ps_madd / fmadds: a*c + b
            end
            5'd30: begin // ps_nmsub / fnmsubs: -(a*c - b)
                ln_sub_b[0] = 1'b1; ln_sub_b[1] = 1'b1;
                ln_neg_fin[0] = 1'b1; ln_neg_fin[1] = 1'b1;
            end
            5'd31: begin // ps_nmadd / fnmadds: -(a*c + b)
                ln_neg_fin[0] = 1'b1; ln_neg_fin[1] = 1'b1;
            end
            default: ;
        endcase
    end

    // Dual-Lane 5-Stage Pipelined IEEE-754 Single-Rounding FP32 FMA (Stage 4a LZC + Stage 4b Shift/Round/Pack)
    // Plus synchronous next-state update for registered 32-bit pending masks & busy/CR flags!
    wire       fsm_done_now   = ((fst == FS_WB) || (fst == FS_CTIW_WB)) && !fpr_wr_en;
    wire       fsm_active_nxt = (fst == FS_IDLE) ? fsm_issue : !fsm_done_now;
    wire [4:0] fsm_frd_nxt    = (fst == FS_IDLE) ? req_frd   : r_frd;

    wire       p1_vn = pipe_stall ? p1_v   : pipe_issue;
    wire [4:0] p1_dn = pipe_stall ? p1_frd : req_frd;
    wire       p1_rn = pipe_stall ? p1_rc  : req_rc;
    wire       p2_vn = pipe_stall ? p2_v   : p1_v;
    wire [4:0] p2_dn = pipe_stall ? p2_frd : p1_frd;
    wire       p2_rn = pipe_stall ? p2_rc  : p1_rc;
    wire       p3_vn = pipe_stall ? p3_v   : p2_v;
    wire [4:0] p3_dn = pipe_stall ? p3_frd : p2_frd;
    wire       p3_rn = pipe_stall ? p3_rc  : p2_rc;
    wire       p4_vn = pipe_stall ? p4_v   : p3_v;
    wire [4:0] p4_dn = pipe_stall ? p4_frd : p3_frd;
    wire       p4_rn = pipe_stall ? p4_rc  : p3_rc;
    wire       p5_vn = pipe_stall ? p5_v   : p4_v;
    wire [4:0] p5_dn = pipe_stall ? p5_frd : p4_frd;
    wire       p5_rn = pipe_stall ? p5_rc  : p4_rc;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            p1_v <= 1'b0; p2_v <= 1'b0; p3_v <= 1'b0; p4_v <= 1'b0; p5_v <= 1'b0;
            p1_frd <= 5'd0; p2_frd <= 5'd0; p3_frd <= 5'd0; p4_frd <= 5'd0; p5_frd <= 5'd0;
            p1_rc  <= 1'b0; p2_rc  <= 1'b0; p3_rc  <= 1'b0; p4_rc  <= 1'b0; p5_rc  <= 1'b0;
            p1_f32 <= 1'b0; p2_f32 <= 1'b0; p3_f32 <= 1'b0; p4_f32 <= 1'b0; p5_f32 <= 1'b0;
            fpu_pending_mask_r     <= 32'd0;
            fpu_byp_pending_mask_r <= 32'd0;
            fpu_pipe_busy_r        <= 1'b0;
            fpu_cr_pending_r       <= 1'b0;
        end else begin
            logic [31:0] byp_m_nxt, pend_m_nxt;
            if (!pipe_stall) begin
                p1_v   <= pipe_issue;
                p1_frd <= req_frd;
                p1_rc  <= req_rc;
                p1_f32 <= req_is_f32_pipe;

                p2_v   <= p1_v;   p2_frd <= p1_frd; p2_rc  <= p1_rc;  p2_f32 <= p1_f32;
                p3_v   <= p2_v;   p3_frd <= p2_frd; p3_rc  <= p2_rc;  p3_f32 <= p2_f32;
                p4_v   <= p3_v;   p4_frd <= p3_frd; p4_rc  <= p3_rc;  p4_f32 <= p3_f32;
                p5_v   <= p4_v;   p5_frd <= p4_frd; p5_rc  <= p4_rc;  p5_f32 <= p4_f32;
            end

            byp_m_nxt = 32'd0;
            if (p1_vn)          byp_m_nxt[p1_dn]       = 1'b1;
            if (p2_vn)          byp_m_nxt[p2_dn]       = 1'b1;
            if (p3_vn)          byp_m_nxt[p3_dn]       = 1'b1;
            if (p4_vn)          byp_m_nxt[p4_dn]       = 1'b1;
            if (fsm_active_nxt) byp_m_nxt[fsm_frd_nxt] = 1'b1;
            pend_m_nxt = byp_m_nxt;
            if (p5_vn)          pend_m_nxt[p5_dn]      = 1'b1;

            fpu_byp_pending_mask_r <= byp_m_nxt;
            fpu_pending_mask_r     <= pend_m_nxt;
            fpu_pipe_busy_r        <= p1_vn | p2_vn | p3_vn | p4_vn | p5_vn | fsm_active_nxt;
            fpu_cr_pending_r       <= (p1_vn && p1_rn) || (p2_vn && p2_rn) || (p3_vn && p3_rn) ||
                                      (p4_vn && p4_rn) || (p5_vn && p5_rn);
        end
    end

    genvar g_ln;
    generate
        for (g_ln = 0; g_ln < 2; g_ln = g_ln + 1) begin : gen_fma_lane
            // --- Stage 1: DSP48E2 24x24 partial products (reset-free -> MREG/PREG!) ---
            (* use_dsp = "yes" *) logic [40:0] s1_p_lo; // 24 x 17 unsigned -> 1 DSP48E2
            (* use_dsp = "yes" *) logic [30:0] s1_p_hi; // 24 x 7  unsigned -> 1 DSP48E2
            logic        s1_p_sign, s1_p_zero, s1_p_inf, s1_p_nan;
            logic signed [10:0] s1_p_exp;
            logic        s1_b_sign, s1_b_zero, s1_b_inf, s1_b_nan;
            logic [7:0]  s1_b_exp;
            logic [22:0] s1_b_frac;
            logic        s1_no_add, s1_neg_fin, s1_byp_en;
            logic [31:0] s1_byp_val;

            wire [31:0] ia = ln_a[g_ln];
            wire [31:0] ib = ln_b[g_ln];
            wire [31:0] ic = ln_c[g_ln];
            wire        ia_zero = (ia[30:23] == 8'd0);
            wire        ic_zero = (ic[30:23] == 8'd0);
            wire        ib_zero = (ib[30:23] == 8'd0) || ln_no_add[g_ln];
            wire        ia_inf  = (ia[30:23] == 8'hFF) && (ia[22:0] == 23'd0);
            wire        ic_inf  = (ic[30:23] == 8'hFF) && (ic[22:0] == 23'd0);
            wire        ib_inf  = (ib[30:23] == 8'hFF) && (ib[22:0] == 23'd0) && !ln_no_add[g_ln];
            wire        ia_nan  = (ia[30:23] == 8'hFF) && (ia[22:0] != 23'd0);
            wire        ic_nan  = (ic[30:23] == 8'hFF) && (ic[22:0] != 23'd0);
            wire        ib_nan  = (ib[30:23] == 8'hFF) && (ib[22:0] != 23'd0) && !ln_no_add[g_ln];
            wire [23:0] ia_m24  = {1'b1, ia[22:0]};
            wire [23:0] ic_m24  = {1'b1, ic[22:0]};

            // Reset-free DSP48E2 multiply registers (enables MREG/PREG packing!)
            always_ff @(posedge clk) begin
                if (!pipe_stall) begin
                    s1_p_lo <= ia_m24 * ic_m24[16:0];
                    s1_p_hi <= ia_m24 * ic_m24[23:17];
                end
            end

            always_ff @(posedge clk) begin
                if (!pipe_stall) begin
                    s1_p_sign  <= ia[31] ^ ic[31];
                    s1_p_nan   <= ia_nan || ic_nan || (ia_inf && ic_zero) || (ic_inf && ia_zero);
                    s1_p_inf   <= (ia_inf || ic_inf) && !(ia_nan || ic_nan || (ia_inf && ic_zero) || (ic_inf && ia_zero));
                    s1_p_zero  <= (ia_zero || ic_zero) && !(ia_nan || ic_nan || ia_inf || ic_inf);
                    s1_p_exp   <= $signed({3'b000, ia[30:23]}) + $signed({3'b000, ic[30:23]}) - 11'sd127;
                    s1_b_sign  <= ib[31] ^ ln_sub_b[g_ln];
                    s1_b_zero  <= ib_zero;
                    s1_b_inf   <= ib_inf;
                    s1_b_nan   <= ib_nan;
                    s1_b_exp   <= ib[30:23];
                    s1_b_frac  <= ib[22:0];
                    s1_no_add  <= ln_no_add[g_ln];
                    s1_neg_fin <= ln_neg_fin[g_ln];
                    s1_byp_en  <= ln_byp_en[g_ln];
                    s1_byp_val <= ln_byp_val[g_ln];
                end
            end

            // --- Stage 2: Product recombine + Exponent compare / Operand swap ---
            logic        s2_special, s2_neg_fin;
            logic [31:0] s2_special_val;
            logic        s2_big_s, s2_sml_s;
            logic signed [10:0] s2_big_e;
            logic [47:0] s2_big_m, s2_sml_m;
            logic [5:0]  s2_ediff;

            wire [47:0] s1_prod48 = {7'd0, s1_p_lo} + {s1_p_hi, 17'd0};
            wire [47:0] s1_pm48   = s1_prod48[47] ? s1_prod48 : {s1_prod48[46:0], 1'b0};
            wire signed [10:0] s1_pe = s1_prod48[47] ? (s1_p_exp + 11'sd1) : s1_p_exp;
            wire signed [10:0] s1_be = $signed({3'b000, s1_b_exp});
            wire [47:0] s1_bm48   = {1'b1, s1_b_frac, 24'd0};

            always_ff @(posedge clk) begin
                if (!pipe_stall) begin
                    logic signed [10:0] ediff_raw;
                    s2_neg_fin <= s1_byp_en ? 1'b0 : s1_neg_fin;
                    s2_special <= 1'b0;
                    s2_special_val <= 32'd0;
                    s2_big_s <= 1'b0; s2_sml_s <= 1'b0; s2_big_e <= 11'sd0;
                    s2_big_m <= 48'd0; s2_sml_m <= 48'd0; s2_ediff <= 6'd0;

                    if (s1_byp_en) begin
                        s2_special     <= 1'b1;
                        s2_special_val <= s1_byp_val;
                    end else if (s1_p_nan || s1_b_nan || (s1_p_inf && s1_b_inf && (s1_p_sign != s1_b_sign))) begin
                        s2_special     <= 1'b1;
                        s2_special_val <= 32'h7FC0_0000;
                    end else if (s1_p_inf) begin
                        s2_special     <= 1'b1;
                        s2_special_val <= {s1_p_sign, 8'hFF, 23'd0};
                    end else if (s1_b_inf) begin
                        s2_special     <= 1'b1;
                        s2_special_val <= {s1_b_sign, 8'hFF, 23'd0};
                    end else if (s1_p_zero && s1_b_zero) begin
                        s2_special     <= 1'b1;
                        s2_special_val <= {s1_no_add ? s1_p_sign : (s1_p_sign & s1_b_sign), 31'd0};
                    end else if (s1_p_zero) begin
                        s2_special     <= 1'b1;
                        s2_special_val <= {s1_b_sign, s1_b_exp, s1_b_frac};
                    end else if (s1_b_zero) begin
                        s2_big_s <= s1_p_sign; s2_sml_s <= s1_p_sign;
                        s2_big_e <= s1_pe;
                        s2_big_m <= s1_pm48;
                        s2_sml_m <= 48'd0;
                        s2_ediff <= 6'd0;
                    end else if ((s1_pe > s1_be) || ((s1_pe == s1_be) && (s1_pm48 >= s1_bm48))) begin
                        ediff_raw = s1_pe - s1_be;
                        s2_big_s <= s1_p_sign; s2_sml_s <= s1_b_sign;
                        s2_big_e <= s1_pe;
                        s2_big_m <= s1_pm48;
                        s2_sml_m <= s1_bm48;
                        s2_ediff <= (ediff_raw >= 11'sd51) ? 6'd51 : ediff_raw[5:0];
                    end else begin
                        ediff_raw = s1_be - s1_pe;
                        s2_big_s <= s1_b_sign; s2_sml_s <= s1_p_sign;
                        s2_big_e <= s1_be;
                        s2_big_m <= s1_bm48;
                        s2_sml_m <= s1_pm48;
                        s2_ediff <= (ediff_raw >= 11'sd51) ? 6'd51 : ediff_raw[5:0];
                    end
                end
            end

            // --- Stage 3: Alignment right-shift + Sticky bit + 51-bit Add/Sub (B10-F1 4-stage FMA!) ---
            logic        s3_special, s3_neg_fin, s3_sign, s3_is_zero;
            logic [31:0] s3_special_val;
            logic signed [10:0] s3_exp;
            logic [51:0] s3_sum;

            always_ff @(posedge clk) begin
                if (!pipe_stall) begin
                    logic [50:0] big51, sml51, sh0, sh1, sh2, sh3, sh4, sh5, sml_al;
                    logic        st0, st1, st2, st3, st4, st5, eff_sub;
                    logic [51:0] sum_c;
                    big51   = {s2_big_m, 3'b000};
                    sml51   = {s2_sml_m, 3'b000};
                    eff_sub = (s2_big_s != s2_sml_s);

                    if (s2_sml_m == 48'd0) begin
                        sml_al = 51'd0;
                    end else if (s2_ediff >= 6'd51) begin
                        sml_al = 51'd1;
                    end else begin
                        // Logarithmic shift-with-sticky (deletes 51-bit sticky mask barrel shifter + subtractor!)
                        sh0 = s2_ediff[5] ? {32'd0, sml51[50:32]} : sml51;
                        st0 = s2_ediff[5] & (|sml51[31:0]);
                        sh1 = s2_ediff[4] ? {16'd0, sh0[50:16]}   : sh0;
                        st1 = st0 | (s2_ediff[4] & (|sh0[15:0]));
                        sh2 = s2_ediff[3] ? {8'd0,  sh1[50:8]}    : sh1;
                        st2 = st1 | (s2_ediff[3] & (|sh1[7:0]));
                        sh3 = s2_ediff[2] ? {4'd0,  sh2[50:4]}    : sh2;
                        st3 = st2 | (s2_ediff[2] & (|sh2[3:0]));
                        sh4 = s2_ediff[1] ? {2'd0,  sh3[50:2]}    : sh3;
                        st4 = st3 | (s2_ediff[1] & (|sh3[1:0]));
                        sh5 = s2_ediff[0] ? {1'd0,  sh4[50:1]}    : sh4;
                        st5 = st4 | (s2_ediff[0] & sh4[0]);
                        sml_al = {sh5[50:1], sh5[0] | st5};
                    end
                    sum_c = eff_sub ? ({1'b0, big51} - {1'b0, sml_al})
                                    : ({1'b0, big51} + {1'b0, sml_al});

                    s3_special     <= s2_special;
                    s3_special_val <= s2_special_val;
                    s3_neg_fin     <= s2_neg_fin;
                    s3_sign        <= s2_big_s;
                    s3_exp         <= s2_big_e;
                    s3_sum         <= sum_c;
                    s3_is_zero     <= (sum_c == 52'd0);
                end
            end

            // --- Stage 4a: Flat 6-Level Binary-Tree LZC Only (Batch 11a FMA Stage-4 Split!) ---
            logic        s4a_special, s4a_neg_fin, s4a_sign, s4a_is_zero;
            logic [31:0] s4a_special_val;
            logic signed [10:0] s4a_exp;
            logic [51:0] s4a_sum;
            logic [5:0]  s4a_lzc;

            always_ff @(posedge clk) begin
                if (!pipe_stall) begin
                    logic [63:0] z64;
                    logic [31:0] z32;
                    logic [15:0] z16;
                    logic [7:0]  z8;
                    logic [3:0]  z4;
                    logic [1:0]  z2;
                    logic [5:0]  lzc;

                    z64    = {s3_sum[50:0], 13'd0};
                    lzc[5] = ~(|z64[63:32]);
                    z32    = lzc[5] ? z64[31:0] : z64[63:32];
                    lzc[4] = ~(|z32[31:16]);
                    z16    = lzc[4] ? z32[15:0] : z32[31:16];
                    lzc[3] = ~(|z16[15:8]);
                    z8     = lzc[3] ? z16[7:0]  : z16[15:8];
                    lzc[2] = ~(|z8[7:4]);
                    z4     = lzc[2] ? z8[3:0]   : z8[7:4];
                    lzc[1] = ~(|z4[3:2]);
                    z2     = lzc[1] ? z4[1:0]   : z4[3:2];
                    lzc[0] = ~z2[1];

                    s4a_lzc         <= (s3_sum[50:0] == 51'd0) ? 6'd51 : lzc;
                    s4a_special     <= s3_special;
                    s4a_special_val <= s3_special_val;
                    s4a_neg_fin     <= s3_neg_fin;
                    s4a_sign        <= s3_sign;
                    s4a_exp         <= s3_exp;
                    s4a_sum         <= s3_sum;
                    s4a_is_zero     <= s3_is_zero;
                end
            end

            // --- Stage 4b: Left-Shift + Sticky + Round-to-Nearest-Even + Pack FP32 -> p5_res ---
            always_ff @(posedge clk) begin
                if (!pipe_stall) begin
                    logic signed [10:0] e_norm;
                    logic [50:0] m_norm;
                    logic [22:0] frac23;
                    logic        rb, st, rinc, s_out;
                    logic [24:0] mr25;
                    logic        sp_is_nan;

                    sp_is_nan = (s4a_special_val[30:23] == 8'hFF) && (s4a_special_val[22:0] != 23'd0);
                    if (s4a_special) begin
                        p5_res[g_ln] <= (s4a_neg_fin && !sp_is_nan)
                                        ? {~s4a_special_val[31], s4a_special_val[30:0]}
                                        : s4a_special_val;
                    end else if (s4a_is_zero) begin
                        p5_res[g_ln] <= {s4a_neg_fin, 31'd0};
                    end else begin
                        if (s4a_sum[51]) begin
                            e_norm = s4a_exp + 11'sd1;
                            m_norm = {s4a_sum[51:2], s4a_sum[1] | s4a_sum[0]};
                        end else begin
                            e_norm = s4a_exp - $signed({5'd0, s4a_lzc});
                            m_norm = s4a_sum[50:0] << s4a_lzc;
                        end
                        frac23 = m_norm[49:27];
                        rb     = m_norm[26];
                        st     = |m_norm[25:0];
                        rinc   = rb && (st || frac23[0]);
                        mr25   = {2'b01, frac23} + {24'd0, rinc};
                        if (mr25[24]) begin
                            e_norm = e_norm + 11'sd1;
                            frac23 = mr25[23:1];
                        end else begin
                            frac23 = mr25[22:0];
                        end
                        s_out = s4a_sign ^ s4a_neg_fin;
                        if (e_norm <= 11'sd0)
                            p5_res[g_ln] <= {s_out, 31'd0};
                        else if (e_norm >= 11'sd255)
                            p5_res[g_ln] <= {s_out, 8'hFF, 23'd0};
                        else
                            p5_res[g_ln] <= {s_out, e_norm[7:0], frac23};
                    end
                end
            end
        end
    endgenerate

    // Reset-free single-write-port LUTRAM driver for fpr_ps0[0:31], fpr_ps0_f32[0:31] & fpr_ps1[0:31]
    // Priority: fpr_wr_en > fp64_wb_active > p4_v > fast_mv/mffs (zero starvation, 0 mem_stall in data mux!)
    logic        ps0_we, ps1_we;
    logic [4:0]  ps0_widx, ps1_widx;
    logic [63:0] ps0_wdata;
    logic [63:0] ctiw_res;
    logic [31:0] ps0_f32_wdata;
    logic        ps0_exact_wdata;
    logic [31:0] ps1_wdata;

    always_comb begin
        ps0_we          = 1'b0; ps0_widx = 5'd0; ps0_wdata = 64'd0; ps0_f32_wdata = 32'd0;
        ps0_exact_wdata = 1'b0;
        ps1_we          = 1'b0; ps1_widx = 5'd0; ps1_wdata = 32'd0;

        if (fpr_wr_en) begin
            ps0_we          = 1'b1;
            ps0_widx        = fpr_wr_idx;
            ps0_wdata       = (fpr_wr_mode == 2'd1) ? fpr_wr_data : f32_to_f64_wr;
            ps0_f32_wdata   = (fpr_wr_mode == 2'd1) ? wr_lfd_f32  : wr_f32_in;
            ps0_exact_wdata = (fpr_wr_mode == 2'd1) ? wr_lfd_exact_f32 : wr_f32_exact;
            if (fpr_wr_mode != 2'd1) begin
                ps1_we    = 1'b1;
                ps1_widx  = fpr_wr_idx;
                ps1_wdata = fpr_wr_data[31:0];
            end
        end else if (fp64_wb_active) begin
            // Batch 11a: Pure-FF registered writeback for FS_WB & FS_CTIW_WB (breaks Path #10!)
            ps0_we   = 1'b1;
            ps0_widx = r_frd;
            ps1_widx = r_frd;
            if (fst == FS_CTIW_WB) begin
                ps0_wdata       = ctiw_res;
                ps0_f32_wdata   = 32'h7FC0_0000;
                ps0_exact_wdata = 1'b0;
            end else begin
                ps0_wdata       = wb_ps0_r;
                ps0_f32_wdata   = wb_ps0_f32_r;
                ps0_exact_wdata = wb_exact_r;
                ps1_we          = wb_ps1_we_r;
                ps1_wdata       = wb_ps1_r;
            end
        end else if (p5_v) begin
            // Dual-lane 5-stage pipelined PS / FP32 FMA writeback (1-cycle throughput!)
            ps0_we          = 1'b1;
            ps0_widx        = p5_frd;
            ps0_wdata       = p5_res0_d64;
            ps0_f32_wdata   = p5_res[0];
            ps0_exact_wdata = 1'b1;
            ps1_we          = 1'b1;
            ps1_widx        = p5_frd;
            ps1_wdata       = p5_f32 ? p5_res[0] : p5_res[1];
        end else begin
            // B10-F1: 1-cycle non-draining FP Move/Sign/Merge (exact & non-exact 64-bit!) & mffs
            // Data & index muxed directly from req_* FFs; only 1-bit WE depends on req_valid!
            ps0_widx = req_frd;
            ps1_widx = req_frd;
            if (req_opcd == 6'd63) begin
                case (req_xo)
                    10'd40: begin // fneg
                        ps0_we = fast_mv_issue; ps0_wdata = {~rb_ps0_w[63], rb_ps0_w[62:0]};
                        ps0_f32_wdata = {~rb_ps0_f32_w[31], rb_ps0_f32_w[30:0]};
                        ps0_exact_wdata = fpr_ps0_exact_f32_r[req_frb];
                    end
                    10'd72: begin // fmr
                        ps0_we = fast_mv_issue; ps0_wdata = rb_ps0_w;
                        ps0_f32_wdata = rb_ps0_f32_w;
                        ps0_exact_wdata = fpr_ps0_exact_f32_r[req_frb];
                    end
                    10'd136: begin // fnabs
                        ps0_we = fast_mv_issue; ps0_wdata = {1'b1, rb_ps0_w[62:0]};
                        ps0_f32_wdata = {1'b1, rb_ps0_f32_w[30:0]};
                        ps0_exact_wdata = fpr_ps0_exact_f32_r[req_frb];
                    end
                    10'd264: begin // fabs
                        ps0_we = fast_mv_issue; ps0_wdata = {1'b0, rb_ps0_w[62:0]};
                        ps0_f32_wdata = {1'b0, rb_ps0_f32_w[30:0]};
                        ps0_exact_wdata = fpr_ps0_exact_f32_r[req_frb];
                    end
                    10'd583: begin // mffs
                        ps0_we = fpscr_issue; ps0_wdata = {32'hFFF8_0000, fpscr};
                        ps0_f32_wdata = 32'h7FC0_0000;
                        ps0_exact_wdata = 1'b0;
                    end
                    default: ;
                endcase
            end else if (req_opcd == 6'd4) begin
                ps0_we = fast_mv_issue;
                ps1_we = fast_mv_issue;
                case (req_xo)
                    10'd40: begin // ps_neg
                        ps0_wdata = {~rb_ps0_w[63], rb_ps0_w[62:0]};
                        ps0_f32_wdata = {~rb_ps0_f32_w[31], rb_ps0_f32_w[30:0]};
                        ps0_exact_wdata = fpr_ps0_exact_f32_r[req_frb];
                        ps1_wdata = {~rb_ps1_w[31], rb_ps1_w[30:0]};
                    end
                    10'd72: begin // ps_mr
                        ps0_wdata = rb_ps0_w;
                        ps0_f32_wdata = rb_ps0_f32_w;
                        ps0_exact_wdata = fpr_ps0_exact_f32_r[req_frb];
                        ps1_wdata = rb_ps1_w;
                    end
                    10'd136: begin // ps_nabs
                        ps0_wdata = {1'b1, rb_ps0_w[62:0]};
                        ps0_f32_wdata = {1'b1, rb_ps0_f32_w[30:0]};
                        ps0_exact_wdata = fpr_ps0_exact_f32_r[req_frb];
                        ps1_wdata = {1'b1, rb_ps1_w[30:0]};
                    end
                    10'd264: begin // ps_abs
                        ps0_wdata = {1'b0, rb_ps0_w[62:0]};
                        ps0_f32_wdata = {1'b0, rb_ps0_f32_w[30:0]};
                        ps0_exact_wdata = fpr_ps0_exact_f32_r[req_frb];
                        ps1_wdata = {1'b0, rb_ps1_w[30:0]};
                    end
                    10'd528: begin // ps_merge00
                        ps0_wdata = ra_ps0_w;
                        ps0_f32_wdata = ra_ps0_f32_w;
                        ps0_exact_wdata = fpr_ps0_exact_f32_r[req_fra];
                        ps1_wdata = rb_ps0_f32_w;
                    end
                    10'd560: begin // ps_merge01
                        ps0_wdata = ra_ps0_w;
                        ps0_f32_wdata = ra_ps0_f32_w;
                        ps0_exact_wdata = fpr_ps0_exact_f32_r[req_fra];
                        ps1_wdata = rb_ps1_w;
                    end
                    10'd592: begin // ps_merge10
                        ps0_wdata = f32_to_f64_wr;
                        ps0_f32_wdata = ra_ps1_w;
                        ps0_exact_wdata = (ra_ps1_w[30:23] != 8'd0) || (ra_ps1_w[22:0] == 23'd0);
                        ps1_wdata = rb_ps0_f32_w;
                    end
                    10'd624: begin // ps_merge11
                        ps0_wdata = f32_to_f64_wr;
                        ps0_f32_wdata = ra_ps1_w;
                        ps0_exact_wdata = (ra_ps1_w[30:23] != 8'd0) || (ra_ps1_w[22:0] == 23'd0);
                        ps1_wdata = rb_ps1_w;
                    end
                    default: begin
                        ps0_we = 1'b0; ps1_we = 1'b0;
                    end
                endcase
            end
        end
    end

    always_ff @(posedge clk) begin
        if (ps0_we) begin
            fpr_ps0[ps0_widx]     <= ps0_wdata;
            fpr_ps0_f32[ps0_widx] <= ps0_f32_wdata;
        end
        if (ps1_we) fpr_ps1[ps1_widx] <= ps1_wdata;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fpr_ps0_exact_f32_r     <= 32'hFFFF_FFFF;
            fpr_ps0_exact_f32_out_r <= 32'hFFFF_FFFF;
        end else begin
            logic [31:0] nxt_exact, nxt_out;
            nxt_exact = fpr_ps0_exact_f32_r;
            if (ps0_we)
                nxt_exact[ps0_widx] = ps0_exact_wdata;
            nxt_out = nxt_exact;
            if (p5_vn)
                nxt_out[p5_dn] = 1'b1;
            fpr_ps0_exact_f32_r     <= nxt_exact;
            fpr_ps0_exact_f32_out_r <= nxt_out;
        end
    end

    // B10-F2: Parallel Reset-Free 6-DSP48E2 53x53 FP64 Multiplier (MREG=1, PREG=1, 0 DPIR-2!)
    // Exact decomposition: A = 2^52 + a_hi*2^26 + a_lo, C = 2^52 + c51*2^51 + c2*2^34 + c1*2^17 + c0
    // 6 parallel 26u x 17u DSP48E2s (27s x 18s with MREG=1 & PREG=1, reset-free!) + 3:2 CSA -> 106-bit CPA!
    logic [105:0] mul_csa_sum;
    always_comb begin
        logic [105:0] t_a, t_b, t_c, t_d, t_top;
        logic [105:0] s1, c1, s2, c2, s3, c3;
        t_a   = {20'd0, m_p11[42:0], m_p00[42:0]};
        t_b   = {3'd0,  m_p12[42:0], m_p01[42:0], 17'd0};
        t_c   = {29'd0, m_p02[42:0], 34'd0};
        t_d   = {37'd0, m_p10[42:0], 26'd0};
        t_top = {m_top55, 51'd0};

        s1 = t_a ^ t_b ^ t_c;
        c1 = ((t_a & t_b) | (t_b & t_c) | (t_a & t_c)) << 1;
        s2 = s1 ^ c1 ^ t_d;
        c2 = ((s1 & c1) | (c1 & t_d) | (s1 & t_d)) << 1;
        s3 = s2 ^ c2 ^ t_top;
        c3 = ((s2 & c2) | (c2 & t_top) | (s2 & t_top)) << 1;
        mul_csa_sum = s3 + c3;
    end

    // Reset-free datapath registers feeding DSP48E2 (MREG=1, PREG=1) / RAMB18E2 (0 reset fanout!)
    always_ff @(posedge clk) begin
        // 6 parallel reset-free DSP48E2s: MREG=1 (m_m*) + PREG=1 (m_p*) -> >300 MHz, 0 DPIR-2!
        m_m00 <= $signed({1'b0, op_a[25:0]})  * $signed({1'b0, op_c[16:0]});
        m_m01 <= $signed({1'b0, op_a[25:0]})  * $signed({1'b0, op_c[33:17]});
        m_m02 <= $signed({1'b0, op_a[25:0]})  * $signed({1'b0, op_c[50:34]});
        m_m10 <= $signed({1'b0, op_a[51:26]}) * $signed({1'b0, op_c[16:0]});
        m_m11 <= $signed({1'b0, op_a[51:26]}) * $signed({1'b0, op_c[33:17]});
        m_m12 <= $signed({1'b0, op_a[51:26]}) * $signed({1'b0, op_c[50:34]});
        m_p00 <= m_m00;
        m_p01 <= m_m01;
        m_p02 <= m_m02;
        m_p10 <= m_m10;
        m_p11 <= m_m11;
        m_p12 <= m_m12;

        if (fst == FS_IDLE) begin
            // Unconditionally track bypassed EX operands while IDLE (0 req_valid/mem_stall on wide CE!)
            r_b0 <= rb_ps0_byp;
            r_a1 <= ra_ps1_byp;
            r_b1 <= rb_ps1_byp;
            op_a <= ra_ps0_byp;
            op_b <= rb_ps0_byp;
            op_c <= rc_ps0_byp;
        end else if (fst == FS_DECODE_LANE) begin
            if (r_is_ps && r_lane) begin
                op_b <= f32_to_f64_fsm;
            end
        end else if (fst == FS_DECODE_LA1) begin
            op_a <= f32_to_f64_fsm;
        end else if (fst == FS_MUL_P1) begin
            m_top55 <= {1'b0, 1'b1, op_c[51:0], 1'b0} +
                       {2'b00, op_a[51:0], 1'b0} +
                       (op_c[51] ? {3'b000, op_a[51:0]} : 55'd0);
        end else if (fst == FS_MUL_SUM) begin
            prod106 <= mul_csa_sum;
        end else if (fst == FS_LANE_DONE && (!r_is_ps || r_lane)) begin
            if (r_is_ps) begin
                wb_ps0_r     <= fp32_norm_to_fp64(ps0_res_f32);
                wb_ps0_f32_r <= ps0_res_f32;
                wb_ps1_r     <= f64_to_f32_w;
                wb_ps1_we_r  <= 1'b1;
                wb_exact_r   <= 1'b1;
            end else if (r_is_f32) begin
                wb_ps0_r     <= f64_to_f32_d64;
                wb_ps0_f32_r <= f64_to_f32_w;
                wb_ps1_r     <= f64_to_f32_w;
                wb_ps1_we_r  <= 1'b1;
                wb_exact_r   <= 1'b1;
            end else begin
                wb_ps0_r     <= lane_res;
                wb_ps0_f32_r <= f64_to_f32_w;
                wb_ps1_r     <= 32'd0;
                wb_ps1_we_r  <= 1'b0;
                wb_exact_r   <= 1'b0;
            end
        end else if (fst == FS_FRSP) begin
            wb_ps0_r     <= f64_to_f32_d64;
            wb_ps0_f32_r <= f64_to_f32_w;
            wb_ps1_r     <= f64_to_f32_w;
            wb_ps1_we_r  <= 1'b1;
            wb_exact_r   <= 1'b1;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fpscr               <= 32'd0;
            fst                 <= FS_IDLE;
            resp_valid          <= 1'b0;
            resp_cr_we          <= 1'b0;
            resp_cr_field       <= 3'd0;
            resp_cr_val         <= 4'd0;
            fpu_resp_ex_cr_done <= 1'b0;
            r_opcd <= 0; r_xo <= 0; r_frd <= 0; r_fm <= 0; r_imm <= 0; r_rc <= 0;
            r_is_ps <= 0; r_is_f32 <= 0; r_lane <= 0;
            lane_res <= 0; ps0_res_f32 <= 0;
            do_fma <= 0; sub_b <= 0; neg_final <= 0;
            m_sign <= 0; m_exp <= 0; m_special <= 0; m_special_val <= 0;
            m_norm_exp <= 0; m_norm_frac <= 0; m_norm_rbit <= 0; m_norm_sticky <= 0;
            add_x <= 0; add_y <= 0;
            a_s_big <= 0; a_s_sml <= 0; a_e_big <= 0; a_e_cur <= 0;
            a_m_big <= 0; a_m_sml <= 0; a_ediff <= 0;
            a_special <= 0; a_special_val <= 0; a_sum <= 0; a_is_zero <= 0;
            d_sign <= 0; d_exp <= 0; d_cnt <= 0; d_rem <= 0; d_den <= 0; d_den3 <= 0; d_quot <= 0;
            ctiw_res <= 0;
        end else begin
            resp_valid          <= 1'b0;
            resp_cr_we          <= 1'b0;
            fpu_resp_ex_cr_done <= 1'b0;

            // Dual-lane 5-stage pipelined PS / FP32 FMA completion pulse (FPR updated on this clock edge!)
            if (p5_v && !pipe_stall) begin
                resp_valid <= 1'b1;
                if (p5_rc) begin
                    resp_cr_we          <= 1'b1;
                    resp_cr_field       <= 3'd1;
                    resp_cr_val         <= fpscr[31:28];
                    fpu_resp_ex_cr_done <= 1'b0;
                end
            end

            // B10-F1: Non-draining 1-cycle Fast Compare (runs concurrently with FMA pipe & async FP64 FSM!)
            if (fast_cmp_issue) begin
                fpscr[15:12] <= fast_cmp_res_w;
                if (!(p5_v && !pipe_stall && p5_rc)) begin
                    resp_valid          <= 1'b1;
                    resp_cr_we          <= 1'b1;
                    resp_cr_field       <= req_frd[4:2];
                    resp_cr_val         <= fast_cmp_res_w;
                    fpu_resp_ex_cr_done <= 1'b1;
                end
            end

            // B10-F1: Non-draining 1-cycle Fast Move/Sign/Merge (FPR write occurs in LUTRAM block above!)
            if (fast_mv_issue) begin
                resp_valid <= 1'b1;
                if (req_rc) begin
                    resp_cr_we          <= 1'b1;
                    resp_cr_field       <= 3'd1;
                    resp_cr_val         <= fpscr[31:28];
                    fpu_resp_ex_cr_done <= 1'b1;
                end
            end

            case (fst)
                // -------------------------------------------------------------
                // IDLE: Handle serializing FPSCR ops & launch Async FP64/FP32/PS FSM ops directly!
                // -------------------------------------------------------------
                FS_IDLE: begin
                    if (fpscr_issue) begin
                        case (req_xo)
                            10'd583: begin // mffs
                                if (req_rc) begin resp_cr_we <= 1'b1; resp_cr_field <= 3'd1; resp_cr_val <= fpscr[31:28]; end
                                resp_valid <= 1'b1;
                            end
                            10'd711: begin // mtfsf
                                for (k = 0; k < 8; k = k + 1) begin
                                    if (req_fm[7 - k])
                                        fpscr[31 - 4*k -: 4] <= rb_ps0_w[31 - 4*k -: 4];
                                end
                                if (req_rc) begin
                                    resp_cr_we    <= 1'b1;
                                    resp_cr_field <= 3'd1;
                                    resp_cr_val   <= req_fm[7] ? rb_ps0_w[31:28] : fpscr[31:28];
                                end
                                resp_valid <= 1'b1;
                            end
                            10'd38: begin // mtfsb1
                                fpscr[31 - req_frd] <= 1'b1;
                                if (req_rc) begin
                                    resp_cr_we    <= 1'b1;
                                    resp_cr_field <= 3'd1;
                                    resp_cr_val   <= fpscr[31:28] | ((req_frd < 5'd4) ? (4'b1000 >> req_frd[1:0]) : 4'b0000);
                                end
                                resp_valid <= 1'b1;
                            end
                            10'd70: begin // mtfsb0
                                fpscr[31 - req_frd] <= 1'b0;
                                if (req_rc) begin
                                    resp_cr_we    <= 1'b1;
                                    resp_cr_field <= 3'd1;
                                    resp_cr_val   <= fpscr[31:28] & ~((req_frd < 5'd4) ? (4'b1000 >> req_frd[1:0]) : 4'b0000);
                                end
                                resp_valid <= 1'b1;
                            end
                            10'd134: begin // mtfsfi
                                fpscr[31 - 4*req_frd[4:2] -: 4] <= req_imm;
                                if (req_rc) begin
                                    resp_cr_we    <= 1'b1;
                                    resp_cr_field <= 3'd1;
                                    resp_cr_val   <= (req_frd[4:2] == 3'd0) ? req_imm : fpscr[31:28];
                                end
                                resp_valid <= 1'b1;
                            end
                            10'd64: begin // mcrfs
                                resp_cr_we    <= 1'b1;
                                resp_cr_field <= req_frd[4:2];
                                resp_cr_val   <= fpscr[31 - 4*req_fra[4:2] -: 4];
                                resp_valid    <= 1'b1;
                            end
                            default: resp_valid <= 1'b1;
                        endcase
                    end else if (fsm_issue) begin
                        r_opcd    <= req_opcd;
                        r_xo      <= req_xo;
                        r_frd     <= req_frd;
                        r_fm      <= req_fm;
                        r_imm     <= req_imm;
                        r_rc      <= req_rc;
                        r_is_ps   <= (req_opcd == 6'd4);
                        r_is_f32  <= (req_opcd == 6'd59) || (req_opcd == 6'd4);
                        r_lane    <= 1'b0;
                        do_fma    <= 1'b0;
                        sub_b     <= 1'b0;
                        neg_final <= 1'b0;

                        // B10-F2: Direct launch (merges FS_DECODE_LANE + FS_DECODE_EXEC for lane 0!)
                        if (req_opcd == 6'd63 && req_xo == 10'd12) begin
                            fst <= FS_FRSP;
                        end else if (req_opcd == 6'd63 && (req_xo == 10'd14 || req_xo == 10'd15)) begin
                            fst <= FS_CTIW;
                        end else case (req_xo5)
                            5'd21: begin // fadd / non-exact fadds
                                add_x <= ra_ps0_byp;
                                add_y <= rb_ps0_byp;
                                fst   <= FS_ADD_PREP;
                            end
                            5'd20: begin // fsub / non-exact fsubs
                                add_x <= ra_ps0_byp;
                                add_y <= {~rb_ps0_byp[63], rb_ps0_byp[62:0]};
                                fst   <= FS_ADD_PREP;
                            end
                            5'd25: begin // fmul / non-exact fmuls
                                fst <= FS_MUL_P1;
                            end
                            5'd29: begin // fmadd / non-exact fmadds
                                do_fma <= 1'b1;
                                fst    <= FS_MUL_P1;
                            end
                            5'd28: begin // fmsub / non-exact fmsubs
                                do_fma <= 1'b1;
                                sub_b  <= 1'b1;
                                fst    <= FS_MUL_P1;
                            end
                            5'd30: begin // fnmsub / non-exact fnmsubs
                                do_fma    <= 1'b1;
                                sub_b     <= 1'b1;
                                neg_final <= 1'b1;
                                fst       <= FS_MUL_P1;
                            end
                            5'd31: begin // fnmadd / non-exact fnmadds
                                do_fma    <= 1'b1;
                                neg_final <= 1'b1;
                                fst       <= FS_MUL_P1;
                            end
                            5'd18, 5'd23: begin // fdiv / fdivs / ps_div / fsel
                                fst <= FS_DECODE_EXEC;
                            end
                            default: begin // fres / frsqrte / ps_res / ps_rsqrte (need 1-cyc BRAM ROM read)
                                fst <= FS_DECODE_LANE;
                            end
                        endcase
                    end
                end

                // -------------------------------------------------------------
                // DECODE LANE: Used for fres/frsqrte BRAM ROM read & PS lane 1 conversion
                // -------------------------------------------------------------
                FS_DECODE_LANE: begin
                    do_fma    <= 1'b0;
                    sub_b     <= 1'b0;
                    neg_final <= 1'b0;
                    if (r_is_ps && r_lane && (r_xo[4:0] == 5'd18))
                        fst <= FS_DECODE_LA1; // Convert r_a1 via dedicated FSM fp32_to_fp64 for ps_div lane 1
                    else
                        fst <= FS_DECODE_EXEC;
                end

                FS_DECODE_LA1: begin
                    fst <= FS_DECODE_EXEC;
                end

                FS_DECODE_EXEC: begin
                    case (r_xo[4:0])
                        5'd21: begin // fadd (FP64)
                            add_x <= op_a;
                            add_y <= op_b;
                            fst   <= FS_ADD_PREP;
                        end
                        5'd20: begin // fsub (FP64)
                            add_x <= op_a;
                            add_y <= {~op_b[63], op_b[62:0]};
                            fst   <= FS_ADD_PREP;
                        end
                        5'd23: begin // fsel (FP64): (a >= 0.0) ? c : b (NaN -> b)
                            if ((op_a[62:52] == 11'h7FF && op_a[51:0] != 0) || (op_a[63] && op_a[62:0] != 0))
                                lane_res <= op_b;
                            else
                                lane_res <= op_c;
                            fst <= FS_LANE_DONE;
                        end
                        5'd25: begin // fmul (FP64)
                            fst <= FS_MUL_P1;
                        end
                        5'd29: begin // fmadd (FP64)
                            do_fma <= 1'b1;
                            fst    <= FS_MUL_P1;
                        end
                        5'd28: begin // fmsub (FP64)
                            do_fma <= 1'b1;
                            sub_b  <= 1'b1;
                            fst    <= FS_MUL_P1;
                        end
                        5'd30: begin // fnmsub (FP64)
                            do_fma    <= 1'b1;
                            sub_b     <= 1'b1;
                            neg_final <= 1'b1;
                            fst       <= FS_MUL_P1;
                        end
                        5'd31: begin // fnmadd (FP64)
                            do_fma    <= 1'b1;
                            neg_final <= 1'b1;
                            fst       <= FS_MUL_P1;
                        end
                        5'd18: begin // B10-F2: Radix-4 fdiv / fdivs / ps_div (14 cyc FP32, 28 cyc FP64!)
                            d_sign <= op_a[63] ^ op_b[63];
                            if ((op_a[62:52] == 11'h7FF && op_a[51:0] != 0) ||
                                (op_b[62:52] == 11'h7FF && op_b[51:0] != 0) ||
                                (op_a[62:0] == 0 && op_b[62:0] == 0) ||
                                (op_a[62:52] == 11'h7FF && op_b[62:52] == 11'h7FF)) begin
                                lane_res <= 64'h7FF8_0000_0000_0000; // qNaN
                                fst      <= FS_LANE_DONE;
                            end else if (op_b[62:0] == 0 || op_a[62:52] == 11'h7FF) begin
                                lane_res <= {op_a[63] ^ op_b[63], 11'h7FF, 52'd0}; // Inf
                                fst      <= FS_LANE_DONE;
                            end else if (op_a[62:0] == 0 || op_b[62:52] == 11'h7FF) begin
                                lane_res <= {op_a[63] ^ op_b[63], 63'd0}; // 0
                                fst      <= FS_LANE_DONE;
                            end else begin
                                d_exp  <= $signed({2'b0, op_a[62:52]}) - $signed({2'b0, op_b[62:52]}) + 13'sd1023;
                                d_rem  <= {3'b000, 1'b1, op_a[51:0]};
                                d_den  <= {3'b000, 1'b1, op_b[51:0]};
                                d_den3 <= {3'b000, 1'b1, op_b[51:0]} + {2'b00, 1'b1, op_b[51:0], 1'b0};
                                d_quot <= 56'd0;
                                d_cnt  <= r_is_f32 ? 6'd14 : 6'd28;
                                fst    <= FS_DIV_LOOP;
                            end
                        end
                        5'd24: begin // fres / ps_res: 1-cycle PWL reciprocal from shared RAMB18E2 ROM!
                            if (op_b[62:52] == 11'h7FF && op_b[51:0] != 52'd0) begin
                                lane_res <= 64'h7FF8_0000_0000_0000; // qNaN
                            end else if (op_b[62:0] == 63'd0) begin
                                lane_res <= {op_b[63], 11'h7FF, 52'd0}; // +/-Inf
                            end else if (op_b[62:52] == 11'h7FF) begin
                                lane_res <= {op_b[63], 63'd0}; // +/-0.0
                            end else if (op_b[51:0] == 52'd0) begin
                                logic signed [12:0] re_p2;
                                re_p2 = 13'sd2046 - $signed({2'b00, op_b[62:52]});
                                if (re_p2 <= 13'sd0)        lane_res <= {op_b[63], 63'd0};
                                else if (re_p2 >= 13'sd2047) lane_res <= {op_b[63], 11'h7FF, 52'd0};
                                else                         lane_res <= {op_b[63], re_p2[10:0], 52'd0};
                            end else begin
                                logic signed [12:0] re_n;
                                logic [21:0] fl_v;
                                logic [14:0] fl_df;
                                logic [13:0] fl_m14;
                                re_n   = 13'sd2045 - $signed({2'b00, op_b[62:52]});
                                fl_v   = lut_rdata;
                                fl_df  = {7'd0, fl_v[7:0]} * {8'd0, op_b[44:38]};
                                fl_m14 = (fl_v[21:8] > {6'd0, fl_df[14:7]}) ? (fl_v[21:8] - {6'd0, fl_df[14:7]}) : 14'd0;
                                if (re_n <= 13'sd0)         lane_res <= {op_b[63], 63'd0};
                                else if (re_n >= 13'sd2047) lane_res <= {op_b[63], 11'h7FF, 52'd0};
                                else                        lane_res <= {op_b[63], re_n[10:0], fl_m14, 38'd0};
                            end
                            fst <= FS_LANE_DONE;
                        end
                        5'd26: begin // frsqrte / ps_rsqrte: 1/sqrt(op_b) from shared RAMB18E2 ROM!
                            if (op_b[62:0] == 0) begin
                                lane_res <= {op_b[63], 11'h7FF, 52'd0};
                            end else if (op_b[63] || (op_b[62:52] == 11'h7FF && op_b[51:0] != 0)) begin
                                lane_res <= 64'h7FF8_0000_0000_0000;
                            end else if (op_b[62:52] == 11'h7FF) begin
                                lane_res <= 64'd0;
                            end else begin
                                rs_e     = 11'd1534 - {1'b0, op_b[62:53]} - {10'd0, op_b[52]};
                                lane_res <= {1'b0, rs_e, lut_rdata[11:0], 40'd0};
                            end
                            fst <= FS_LANE_DONE;
                        end
                        default: begin
                            lane_res <= 64'd0;
                            fst      <= FS_LANE_DONE;
                        end
                    endcase
                end

                // -------------------------------------------------------------
                // PARALLEL 6-DSP48E2 53x53 FP64 MULTIPLIER (MREG=1, PREG=1) + 2-STAGE NORMALIZE
                // -------------------------------------------------------------
                FS_MUL_P1: begin
                    m_sign    <= op_a[63] ^ op_c[63];
                    m_special <= 1'b0;
                    if ((op_a[62:52] == 11'h7FF && op_a[51:0] != 0) ||
                        (op_c[62:52] == 11'h7FF && op_c[51:0] != 0) ||
                        (op_a[62:52] == 11'h7FF && op_c[62:0] == 0) ||
                        (op_c[62:52] == 11'h7FF && op_a[62:0] == 0)) begin
                        m_special     <= 1'b1;
                        m_special_val <= 64'h7FF8_0000_0000_0000;
                        fst           <= FS_MUL_NORM2;
                    end else if (op_a[62:52] == 11'h7FF || op_c[62:52] == 11'h7FF) begin
                        m_special     <= 1'b1;
                        m_special_val <= {op_a[63] ^ op_c[63], 11'h7FF, 52'd0};
                        fst           <= FS_MUL_NORM2;
                    end else if (op_a[62:52] == 11'd0 || op_c[62:52] == 11'd0) begin
                        m_special     <= 1'b1;
                        m_special_val <= {op_a[63] ^ op_c[63], 63'd0};
                        fst           <= FS_MUL_NORM2;
                    end else begin
                        m_exp <= $signed({2'b0, op_a[62:52]}) + $signed({2'b0, op_c[62:52]}) - 13'sd1023;
                        fst   <= FS_MUL_P2;
                    end
                end

                FS_MUL_P2: begin
                    // DSP48E2 PREG pipeline stage (m_p00..m_p12 <= m_m00..m_m12)
                    fst <= FS_MUL_SUM;
                end

                FS_MUL_SUM: begin
                    // 3:2 CSA + 106-bit CPA stage (prod106 <= mul_csa_sum)
                    fst <= FS_MUL_NORM1;
                end

                // GK-5: Split FS_MUL_NORM -> NORM1 (shift + sticky) / NORM2 (round + pack)
                FS_MUL_NORM1: begin
                    if (prod106[105]) begin
                        m_norm_exp    <= m_exp + 13'sd1;
                        m_norm_frac   <= prod106[104:53];
                        m_norm_rbit   <= prod106[52];
                        m_norm_sticky <= |prod106[51:0];
                    end else begin
                        m_norm_exp    <= m_exp;
                        m_norm_frac   <= prod106[103:52];
                        m_norm_rbit   <= prod106[51];
                        m_norm_sticky <= |prod106[50:0];
                    end
                    fst <= FS_MUL_NORM2;
                end

                FS_MUL_NORM2: begin
                    if (m_special) begin
                        res_fp64 = m_special_val;
                    end else begin
                        r_inc_t = m_norm_rbit && (m_norm_sticky || m_norm_frac[0]);
                        m_rnd_t = {2'b01, m_norm_frac} + {53'd0, r_inc_t};
                        if (m_rnd_t[53]) begin
                            e_tmp    = m_norm_exp + 13'sd1;
                            m_frac_t = m_rnd_t[52:1];
                        end else begin
                            e_tmp    = m_norm_exp;
                            m_frac_t = m_rnd_t[51:0];
                        end
                        if (e_tmp <= 13'sd0)
                            res_fp64 = {m_sign, 63'd0};
                        else if (e_tmp >= 13'sd2047)
                            res_fp64 = {m_sign, 11'h7FF, 52'd0};
                        else
                            res_fp64 = {m_sign, e_tmp[10:0], m_frac_t};
                    end

                    if (do_fma) begin
                        add_x <= res_fp64;
                        add_y <= sub_b ? {~op_b[63], op_b[62:0]} : op_b;
                        fst   <= FS_ADD_PREP;
                    end else begin
                        lane_res <= res_fp64;
                        fst      <= FS_LANE_DONE;
                    end
                end

                // -------------------------------------------------------------
                // ITERATIVE-SHIFT FP64 ADDER (saves ~1.2K LUTs on rare op 63!)
                // -------------------------------------------------------------
                FS_ADD_PREP: begin
                    a_special <= 1'b0;
                    if ((add_x[62:52] == 11'h7FF && add_x[51:0] != 0) ||
                        (add_y[62:52] == 11'h7FF && add_y[51:0] != 0) ||
                        (add_x[62:52] == 11'h7FF && add_y[62:52] == 11'h7FF && (add_x[63] != add_y[63]))) begin
                        a_special     <= 1'b1;
                        a_special_val <= 64'h7FF8_0000_0000_0000;
                    end else if (add_x[62:52] == 11'h7FF) begin
                        a_special     <= 1'b1;
                        a_special_val <= add_x;
                    end else if (add_y[62:52] == 11'h7FF) begin
                        a_special     <= 1'b1;
                        a_special_val <= add_y;
                    end else if (add_x[62:52] == 11'd0 && add_y[62:52] == 11'd0) begin
                        a_special     <= 1'b1;
                        a_special_val <= {add_x[63] & add_y[63], 63'd0};
                    end else if (add_x[62:52] == 11'd0) begin
                        a_special     <= 1'b1;
                        a_special_val <= add_y;
                    end else if (add_y[62:52] == 11'd0) begin
                        a_special     <= 1'b1;
                        a_special_val <= add_x;
                    end else if (add_x[62:0] >= add_y[62:0]) begin
                        a_s_big <= add_x[63]; a_e_big <= add_x[62:52]; a_m_big <= {1'b1, add_x[51:0], 3'b000};
                        a_s_sml <= add_y[63];                          a_m_sml <= {1'b1, add_y[51:0], 3'b000};
                        a_ediff <= add_x[62:52] - add_y[62:52];
                    end else begin
                        a_s_big <= add_y[63]; a_e_big <= add_y[62:52]; a_m_big <= {1'b1, add_y[51:0], 3'b000};
                        a_s_sml <= add_x[63];                          a_m_sml <= {1'b1, add_x[51:0], 3'b000};
                        a_ediff <= add_y[62:52] - add_x[62:52];
                    end
                    fst <= FS_ADD_ALIGN;
                end

                FS_ADD_ALIGN: begin
                    // B9-7: 2-stage 56-bit barrel right-shifter with exact sticky OR-reduction (1-2 cyc max!)
                    if (a_special) begin
                        lane_res <= neg_final ? {~a_special_val[63], a_special_val[62:0]} : a_special_val;
                        fst      <= FS_LANE_DONE;
                    end else if (a_ediff >= 11'd56) begin
                        a_m_sml <= 56'd1; // purely sticky
                        fst     <= FS_ADD_SUM;
                    end else if (a_ediff[5:3] != 3'd0) begin
                        case (a_ediff[5:3])
                            3'd1: a_m_sml <= { 8'd0, a_m_sml[55:9],  a_m_sml[8]  | (|a_m_sml[7:0])};
                            3'd2: a_m_sml <= {16'd0, a_m_sml[55:17], a_m_sml[16] | (|a_m_sml[15:0])};
                            3'd3: a_m_sml <= {24'd0, a_m_sml[55:25], a_m_sml[24] | (|a_m_sml[23:0])};
                            3'd4: a_m_sml <= {32'd0, a_m_sml[55:33], a_m_sml[32] | (|a_m_sml[31:0])};
                            3'd5: a_m_sml <= {40'd0, a_m_sml[55:41], a_m_sml[40] | (|a_m_sml[39:0])};
                            3'd6: a_m_sml <= {48'd0, a_m_sml[55:49], a_m_sml[48] | (|a_m_sml[47:0])};
                            default: a_m_sml <= 56'd1;
                        endcase
                        a_ediff <= {8'd0, a_ediff[2:0]};
                        if (a_ediff[2:0] == 3'd0) fst <= FS_ADD_SUM;
                    end else if (a_ediff[2:0] != 3'd0) begin
                        case (a_ediff[2:0])
                            3'd1: a_m_sml <= {1'd0, a_m_sml[55:2], a_m_sml[1] | a_m_sml[0]};
                            3'd2: a_m_sml <= {2'd0, a_m_sml[55:3], a_m_sml[2] | (|a_m_sml[1:0])};
                            3'd3: a_m_sml <= {3'd0, a_m_sml[55:4], a_m_sml[3] | (|a_m_sml[2:0])};
                            3'd4: a_m_sml <= {4'd0, a_m_sml[55:5], a_m_sml[4] | (|a_m_sml[3:0])};
                            3'd5: a_m_sml <= {5'd0, a_m_sml[55:6], a_m_sml[5] | (|a_m_sml[4:0])};
                            3'd6: a_m_sml <= {6'd0, a_m_sml[55:7], a_m_sml[6] | (|a_m_sml[5:0])};
                            3'd7: a_m_sml <= {7'd0, a_m_sml[55:8], a_m_sml[7] | (|a_m_sml[6:0])};
                            default: ;
                        endcase
                        a_ediff <= 11'd0;
                        fst     <= FS_ADD_SUM;
                    end else begin
                        fst <= FS_ADD_SUM;
                    end
                end

                FS_ADD_SUM: begin
                    a_e_cur <= $signed({2'b0, a_e_big});
                    if (a_s_big == a_s_sml)
                        a_sum <= {1'b0, a_m_big} + {1'b0, a_m_sml};
                    else
                        a_sum <= {1'b0, a_m_big} - {1'b0, a_m_sml};
                    fst <= FS_ADD_CLZ;
                end

                FS_ADD_CLZ: begin
                    // B9-7: 2-stage 56-bit barrel left-normalizer (1-2 cyc max!)
                    if (a_sum == 57'd0) begin
                        a_is_zero <= 1'b1;
                        fst       <= FS_ADD_NORM;
                    end else if (a_sum[56]) begin
                        a_sum     <= {1'b0, a_sum[56:2], a_sum[1] | a_sum[0]};
                        a_e_cur   <= a_e_cur + 13'sd1;
                        a_is_zero <= 1'b0;
                        fst       <= FS_ADD_NORM;
                    end else if (a_sum[55]) begin
                        a_is_zero <= 1'b0;
                        fst       <= FS_ADD_NORM;
                    end else if (a_sum[55:48] == 8'd0) begin
                        a_is_zero <= 1'b0;
                        if      (a_sum[55:8]  == 48'd0) begin a_sum <= {1'b0, a_sum[7:0],  48'd0}; a_e_cur <= a_e_cur - 13'sd48; end
                        else if (a_sum[55:16] == 40'd0) begin a_sum <= {1'b0, a_sum[15:0], 40'd0}; a_e_cur <= a_e_cur - 13'sd40; end
                        else if (a_sum[55:24] == 32'd0) begin a_sum <= {1'b0, a_sum[23:0], 32'd0}; a_e_cur <= a_e_cur - 13'sd32; end
                        else if (a_sum[55:32] == 24'd0) begin a_sum <= {1'b0, a_sum[31:0], 24'd0}; a_e_cur <= a_e_cur - 13'sd24; end
                        else if (a_sum[55:40] == 16'd0) begin a_sum <= {1'b0, a_sum[39:0], 16'd0}; a_e_cur <= a_e_cur - 13'sd16; end
                        else                            begin a_sum <= {1'b0, a_sum[47:0],  8'd0}; a_e_cur <= a_e_cur - 13'sd8;  end
                    end else begin
                        a_is_zero <= 1'b0;
                        if      (a_sum[54]) begin a_sum <= {1'b0, a_sum[54:0], 1'd0}; a_e_cur <= a_e_cur - 13'sd1; end
                        else if (a_sum[53]) begin a_sum <= {1'b0, a_sum[53:0], 2'd0}; a_e_cur <= a_e_cur - 13'sd2; end
                        else if (a_sum[52]) begin a_sum <= {1'b0, a_sum[52:0], 3'd0}; a_e_cur <= a_e_cur - 13'sd3; end
                        else if (a_sum[51]) begin a_sum <= {1'b0, a_sum[51:0], 4'd0}; a_e_cur <= a_e_cur - 13'sd4; end
                        else if (a_sum[50]) begin a_sum <= {1'b0, a_sum[50:0], 5'd0}; a_e_cur <= a_e_cur - 13'sd5; end
                        else if (a_sum[49]) begin a_sum <= {1'b0, a_sum[49:0], 6'd0}; a_e_cur <= a_e_cur - 13'sd6; end
                        else                begin a_sum <= {1'b0, a_sum[48:0], 7'd0}; a_e_cur <= a_e_cur - 13'sd7; end
                        fst <= FS_ADD_NORM;
                    end
                end

                FS_ADD_NORM: begin
                    if (a_is_zero) begin
                        res_fp64 = 64'd0;
                    end else if (a_e_cur <= 13'sd0) begin
                        res_fp64 = {a_s_big, 63'd0};
                    end else begin
                        r_bit_t  = a_sum[2];
                        sticky_t = a_sum[1] | a_sum[0];
                        r_inc_t  = r_bit_t && (sticky_t || a_sum[3]);
                        m_rnd_t  = {1'b0, a_sum[55:3]} + {53'd0, r_inc_t};
                        if (m_rnd_t[53]) begin
                            e_tmp    = a_e_cur + 13'sd1;
                            m_frac_t = m_rnd_t[52:1];
                        end else begin
                            e_tmp    = a_e_cur;
                            m_frac_t = m_rnd_t[51:0];
                        end
                        res_fp64 = (e_tmp >= 13'sd2047) ? {a_s_big, 11'h7FF, 52'd0}
                                                        : {a_s_big, e_tmp[10:0], m_frac_t};
                    end
                    lane_res <= neg_final ? {~res_fp64[63], res_fp64[62:0]} : res_fp64;
                    fst      <= FS_LANE_DONE;
                end

                // -------------------------------------------------------------
                // B10-F2: RADIX-4 IEEE-754 FP64/FP32 DIVIDER (2 bits/cycle!)
                // -------------------------------------------------------------
                FS_DIV_LOOP: begin
                    if (d_cnt > 6'd0) begin
                        logic [55:0] r2x;
                        logic [56:0] sub1, sub2, sub3;
                        r2x  = {d_rem[54:0], 1'b0};
                        sub1 = {1'b0, r2x} - {1'b0, d_den};
                        sub2 = {1'b0, r2x} - {1'b0, d_den[54:0], 1'b0};
                        sub3 = {1'b0, r2x} - {1'b0, d_den3};
                        if (!sub3[56]) begin
                            d_rem  <= {sub3[54:0], 1'b0};
                            d_quot <= {d_quot[53:0], 2'b11};
                        end else if (!sub2[56]) begin
                            d_rem  <= {sub2[54:0], 1'b0};
                            d_quot <= {d_quot[53:0], 2'b10};
                        end else if (!sub1[56]) begin
                            d_rem  <= {sub1[54:0], 1'b0};
                            d_quot <= {d_quot[53:0], 2'b01};
                        end else begin
                            d_rem  <= {r2x[54:0], 1'b0};
                            d_quot <= {d_quot[53:0], 2'b00};
                        end
                        d_cnt <= d_cnt - 6'd1;
                    end else begin
                        fst <= FS_DIV_NORM;
                    end
                end

                FS_DIV_NORM: begin
                    if (r_is_f32) begin
                        logic [22:0] m23_t;
                        logic [24:0] mr24_t;
                        // 14 Radix-4 iterations produce 28 quotient bits d_quot[27:0]
                        if (d_quot[27]) begin
                            e_tmp    = d_exp;
                            m23_t    = d_quot[26:4];
                            r_bit_t  = d_quot[3];
                            sticky_t = (|d_quot[2:0]) | (|d_rem);
                        end else begin
                            e_tmp    = d_exp - 13'sd1;
                            m23_t    = d_quot[25:3];
                            r_bit_t  = d_quot[2];
                            sticky_t = (|d_quot[1:0]) | (|d_rem);
                        end
                        r_inc_t = r_bit_t && (sticky_t || m23_t[0]);
                        mr24_t  = {2'b01, m23_t} + {24'd0, r_inc_t};
                        if (mr24_t[24]) begin
                            e_tmp = e_tmp + 13'sd1;
                            m23_t = mr24_t[23:1];
                        end else begin
                            m23_t = mr24_t[22:0];
                        end
                        if (e_tmp <= 13'sd0)
                            lane_res <= {d_sign, 63'd0};
                        else if (e_tmp >= 13'sd2047)
                            lane_res <= {d_sign, 11'h7FF, 52'd0};
                        else
                            lane_res <= {d_sign, e_tmp[10:0], m23_t, 29'd0};
                    end else begin
                        if (d_quot[55]) begin
                            e_tmp    = d_exp;
                            m_frac_t = d_quot[54:3];
                            r_bit_t  = d_quot[2];
                            sticky_t = d_quot[1] | d_quot[0] | (|d_rem);
                        end else begin
                            e_tmp    = d_exp - 13'sd1;
                            m_frac_t = d_quot[53:2];
                            r_bit_t  = d_quot[1];
                            sticky_t = d_quot[0] | (|d_rem);
                        end
                        r_inc_t = r_bit_t && (sticky_t || m_frac_t[0]);
                        m_rnd_t = {2'b01, m_frac_t} + {53'd0, r_inc_t};
                        if (m_rnd_t[53]) begin
                            e_tmp    = e_tmp + 13'sd1;
                            m_frac_t = m_rnd_t[52:1];
                        end else begin
                            m_frac_t = m_rnd_t[51:0];
                        end
                        if (e_tmp <= 13'sd0)
                            lane_res <= {d_sign, 63'd0};
                        else if (e_tmp >= 13'sd2047)
                            lane_res <= {d_sign, 11'h7FF, 52'd0};
                        else
                            lane_res <= {d_sign, e_tmp[10:0], m_frac_t};
                    end
                    fst <= FS_LANE_DONE;
                end

                // -------------------------------------------------------------
                // Batch 11a: Split LANE DONE -> FS_WB (breaks Path #10: fp64_to_fp32 -> LUTRAM!)
                // -------------------------------------------------------------
                FS_LANE_DONE: begin
                    if (r_is_ps && (r_lane == 1'b0)) begin
                        res_fp32     = f64_to_f32_w;
                        ps0_res_f32 <= res_fp32;
                        r_lane      <= 1'b1;
                        fst         <= FS_DECODE_LANE;
                    end else begin
                        fst <= FS_WB;
                    end
                end

                FS_FRSP: begin
                    fst <= FS_WB;
                end

                FS_WB: begin
                    if (!fpr_wr_en) begin
                        if (r_rc) begin
                            resp_cr_we          <= 1'b1;
                            resp_cr_field       <= 3'd1;
                            resp_cr_val         <= fpscr[31:28];
                            fpu_resp_ex_cr_done <= 1'b0;
                        end
                        resp_valid <= 1'b1;
                        fst        <= FS_IDLE;
                    end
                end

                FS_CTIW: begin
                    // B10-F2: 2-stage barrel-shift fp64->i32 (3 cycles total!)
                    if (r_b0[62:52] == 11'h7FF) begin
                        ctiw_res <= {32'hFFF8_0000, (r_b0[51:0] != 52'd0 || r_b0[63]) ? 32'h8000_0000 : 32'h7FFF_FFFF};
                        fst      <= FS_CTIW_WB;
                    end else if (r_b0[62:52] < 11'd1022) begin
                        ctiw_res <= {32'hFFF8_0000, 32'd0};
                        fst      <= FS_CTIW_WB;
                    end else if (r_b0[62:52] == 11'd1022) begin
                        if ((r_xo != 10'd15) && (r_b0[51:0] != 52'd0))
                            ctiw_res <= {32'hFFF8_0000, r_b0[63] ? 32'hFFFF_FFFF : 32'd1};
                        else
                            ctiw_res <= {32'hFFF8_0000, 32'd0};
                        fst <= FS_CTIW_WB;
                    end else if (r_b0[62:52] >= 11'd1054) begin
                        ctiw_res <= {32'hFFF8_0000, r_b0[63] ? 32'h8000_0000 : 32'h7FFF_FFFF};
                        fst      <= FS_CTIW_WB;
                    end else begin
                        // Stage 1 (coarse 8-bit barrel shift): sh = 1075 - e in [22..52], c = sh[5:3] in [2..6]
                        logic [55:0] v0;
                        logic [10:0] sh_raw;
                        v0     = {1'b0, 1'b1, r_b0[51:0], 2'b00};
                        sh_raw = 11'd1075 - r_b0[62:52];
                        case (sh_raw[5:3])
                            3'd2:    a_m_sml <= {16'd0, v0[55:17], v0[16] | (|v0[15:0])};
                            3'd3:    a_m_sml <= {24'd0, v0[55:25], v0[24] | (|v0[23:0])};
                            3'd4:    a_m_sml <= {32'd0, v0[55:33], v0[32] | (|v0[31:0])};
                            3'd5:    a_m_sml <= {40'd0, v0[55:41], v0[40] | (|v0[39:0])};
                            default: a_m_sml <= {48'd0, v0[55:49], v0[48] | (|v0[47:0])};
                        endcase
                        a_ediff <= {8'd0, sh_raw[2:0]};
                        fst     <= FS_CTIW_SHIFT;
                    end
                end

                FS_CTIW_SHIFT: begin
                    // Stage 2 (fine 0..7 barrel shift + round-to-nearest-even + sign/clamp -> FS_CTIW_WB)
                    logic [55:0] m_fin;
                    logic [31:0] mag_t, i32_t;
                    case (a_ediff[2:0])
                        3'd0: m_fin = a_m_sml;
                        3'd1: m_fin = {1'd0, a_m_sml[55:2], a_m_sml[1] | a_m_sml[0]};
                        3'd2: m_fin = {2'd0, a_m_sml[55:3], a_m_sml[2] | (|a_m_sml[1:0])};
                        3'd3: m_fin = {3'd0, a_m_sml[55:4], a_m_sml[3] | (|a_m_sml[2:0])};
                        3'd4: m_fin = {4'd0, a_m_sml[55:5], a_m_sml[4] | (|a_m_sml[3:0])};
                        3'd5: m_fin = {5'd0, a_m_sml[55:6], a_m_sml[5] | (|a_m_sml[4:0])};
                        3'd6: m_fin = {6'd0, a_m_sml[55:7], a_m_sml[6] | (|a_m_sml[5:0])};
                        default: m_fin = {7'd0, a_m_sml[55:8], a_m_sml[7] | (|a_m_sml[6:0])};
                    endcase
                    mag_t = m_fin[33:2];
                    if ((r_xo != 10'd15) && m_fin[1] && (m_fin[0] || mag_t[0]))
                        mag_t = mag_t + 32'd1;
                    if (r_b0[63])
                        i32_t = (~mag_t) + 32'd1;
                    else if (mag_t[31])
                        i32_t = 32'h7FFF_FFFF;
                    else
                        i32_t = mag_t;
                    ctiw_res <= {32'hFFF8_0000, i32_t};
                    fst      <= FS_CTIW_WB;
                end

                FS_CTIW_WB: begin
                    if (!fpr_wr_en) begin
                        if (r_rc) begin
                            resp_cr_we          <= 1'b1;
                            resp_cr_field       <= 3'd1;
                            resp_cr_val         <= fpscr[31:28];
                            fpu_resp_ex_cr_done <= 1'b0;
                        end
                        resp_valid <= 1'b1;
                        fst        <= FS_IDLE;
                    end
                end

                default: fst <= FS_IDLE;
            endcase
        end
    end

endmodule
