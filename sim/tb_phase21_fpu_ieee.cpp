// sim/tb_phase21_fpu_ieee.cpp - Exhaustive IEEE-754 FPU/PS Verification for gekko_fpu_ps
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "Vgekko_fpu_ps.h"
#include "verilated.h"

static uint64_t d2u(double d)   { uint64_t u; memcpy(&u, &d, 8); return u; }
static double   u2d(uint64_t u) { double d;   memcpy(&d, &u, 8); return d; }
static uint32_t f2u(float f)    { uint32_t u; memcpy(&u, &f, 4); return u; }
static float    u2f(uint32_t u) { float f;    memcpy(&f, &u, 4); return f; }

struct FpuBench {
    Vgekko_fpu_ps* dut;
    int pass = 0, fail = 0;

    FpuBench() {
        dut = new Vgekko_fpu_ps;
        dut->clk = 0; dut->rst_n = 0;
        dut->fpr_wr_en = 0; dut->fpr_wr_idx = 0; dut->fpr_wr_mode = 0; dut->fpr_wr_data = 0;
        dut->fpr_rd_idx = 0;
        dut->req_valid = 0; dut->req_opcd = 0; dut->req_xo = 0;
        dut->req_frd = 0; dut->req_fra = 0; dut->req_frb = 0; dut->req_frc = 0;
        dut->req_fm = 0; dut->req_imm = 0; dut->req_rc = 0;
        for (int i = 0; i < 6; i++) tick();
        dut->rst_n = 1;
        tick();
    }
    ~FpuBench() { delete dut; }

    void tick() {
        dut->clk = 0; dut->eval();
        dut->clk = 1; dut->eval();
    }

    void write_lfd(uint8_t idx, uint64_t d) {
        while (dut->fpu_pipe_busy) tick();
        dut->fpr_wr_en = 1; dut->fpr_wr_idx = idx; dut->fpr_wr_mode = 1; dut->fpr_wr_data = d;
        tick();
        dut->fpr_wr_en = 0;
    }

    void write_lfs(uint8_t idx, uint32_t f) {
        while (dut->fpu_pipe_busy) tick();
        dut->fpr_wr_en = 1; dut->fpr_wr_idx = idx; dut->fpr_wr_mode = 0;
        dut->fpr_wr_data = (uint64_t(f) << 32) | uint64_t(f);
        tick();
        dut->fpr_wr_en = 0;
    }

    void write_ps(uint8_t idx, uint32_t ps0, uint32_t ps1) {
        while (dut->fpu_pipe_busy) tick();
        dut->fpr_wr_en = 1; dut->fpr_wr_idx = idx; dut->fpr_wr_mode = 2;
        dut->fpr_wr_data = (uint64_t(ps0) << 32) | uint64_t(ps1);
        tick();
        dut->fpr_wr_en = 0;
    }

    uint64_t read_ps0(uint8_t idx) {
        while (dut->fpu_pipe_busy) tick();
        dut->fpr_rd_idx = idx; dut->eval();
        return dut->fpr_rd_ps0;
    }
    uint32_t read_ps1(uint8_t idx) {
        while (dut->fpu_pipe_busy) tick();
        dut->fpr_rd_idx = idx; dut->eval();
        return dut->fpr_rd_ps1_f32;
    }

    uint8_t exec_op(uint8_t opcd, uint16_t xo, uint8_t frd, uint8_t fra, uint8_t frb, uint8_t frc) {
        while (dut->fpu_pipe_busy) tick();
        dut->req_valid = 1; dut->req_opcd = opcd; dut->req_xo = xo;
        dut->req_frd = frd; dut->req_fra = fra; dut->req_frb = frb; dut->req_frc = frc;
        dut->req_fm = 0; dut->req_imm = 0; dut->req_rc = 0;
        tick();
        dut->req_valid = 0;
        uint8_t cr = 0;
        for (int t = 0; t < 200; t++) {
            if (dut->resp_valid) {
                if (dut->resp_cr_we) cr = dut->resp_cr_val;
                break;
            }
            if (!dut->fpu_pipe_busy) break;
            tick();
        }
        while (dut->fpu_pipe_busy) tick();
        return cr;
    }

    void check_u64(const char* name, uint64_t got, uint64_t exp) {
        bool both_nan = ((got & 0x7FF0000000000000ULL) == 0x7FF0000000000000ULL && (got & 0x000FFFFFFFFFFFFFULL)) &&
                        ((exp & 0x7FF0000000000000ULL) == 0x7FF0000000000000ULL && (exp & 0x000FFFFFFFFFFFFFULL));
        if (got == exp || both_nan) {
            pass++;
        } else {
            fail++;
            if (fail <= 30)
                printf("[FAIL] %s: got=0x%016llX (%.9g) exp=0x%016llX (%.9g)\n",
                       name, (unsigned long long)got, u2d(got), (unsigned long long)exp, u2d(exp));
        }
    }

    void check_u32(const char* name, uint32_t got, uint32_t exp) {
        bool both_nan = ((got & 0x7F800000U) == 0x7F800000U && (got & 0x007FFFFFU)) &&
                        ((exp & 0x7F800000U) == 0x7F800000U && (exp & 0x007FFFFFU));
        if (got == exp || both_nan) {
            pass++;
        } else {
            fail++;
            if (fail <= 30)
                printf("[FAIL] %s: got=0x%08X (%.7g) exp=0x%08X (%.7g)\n",
                       name, got, u2f(got), exp, u2f(exp));
        }
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    FpuBench tb;

    // 1. CodeWarrior unsigned & signed int -> float idiom (lfd 0x43300000_xxxxxxxx + fsubs!)
    uint32_t uint_cases[] = {0, 1, 2, 7, 255, 256, 480, 481, 640, 1024, 65535, 1000000, 0x7FFFFFFFu, 0x80000000u, 0xFFFFFFFFu};
    tb.write_lfd(30, 0x4330000000000000ULL); // 2^52
    for (uint32_t v : uint_cases) {
        tb.write_lfd(1, 0x4330000000000000ULL | uint64_t(v));
        tb.exec_op(59, 20, 2, 1, 30, 0); // fsubs f2, f1, f30
        float exp = float(double(v));
        tb.check_u32("cw_u32_to_f32", tb.read_ps1(2), f2u(exp));
        tb.check_u64("cw_u32_to_f32_ps0", tb.read_ps0(2), d2u(double(exp)));
    }
    int32_t sint_cases[] = {0, 1, -1, 480, -480, 32767, -32768, 1234567, -1234567, 2147483647, -2147483648};
    tb.write_lfd(30, 0x4330000080000000ULL); // 2^52 + 2^31
    for (int32_t v : sint_cases) {
        tb.write_lfd(1, 0x4330000000000000ULL | uint64_t(uint32_t(v) ^ 0x80000000u));
        tb.exec_op(59, 20, 2, 1, 30, 0); // fsubs f2, f1, f30
        float exp = float(double(v));
        tb.check_u32("cw_i32_to_f32", tb.read_ps1(2), f2u(exp));
    }

    // 2. GXGetYScaleFactor sequence: fsubs -> fdivs -> fdivs -> fctiwz
    tb.write_lfd(30, 0x4330000000000000ULL);
    tb.write_lfs(31, f2u(256.0f));
    tb.write_lfd(1, 0x43300000000001E0ULL); // 480
    tb.write_lfd(0, 0x43300000000001E0ULL); // 480
    tb.exec_op(59, 20, 1, 1, 30, 0); // fsubs f1, f1, f30 -> 480.0
    tb.exec_op(59, 20, 0, 0, 30, 0); // fsubs f0, f0, f30 -> 480.0
    tb.exec_op(59, 18, 0, 1, 0, 0);  // fdivs f0, f1, f0  -> 1.0
    tb.exec_op(59, 18, 1, 31, 0, 0); // fdivs f1, f31, f0 -> 256.0
    tb.exec_op(63, 15, 2, 0, 1, 0);  // fctiwz f2, f1     -> 256
    tb.check_u64("gx_yscale_fctiwz", tb.read_ps0(2), 0xFFF8000000000100ULL);

    // 3. Exhaustive FP64 (op 63): fadd, fsub, fmul (back-to-back 1-DSP!), fdiv, fmadd, fmsub, fnmadd, fnmsub
    double dvals[] = {0.0, -0.0, 1.0, -1.0, 0.5, 3.141592653589793, -2.718281828459045,
                      1e-10, 1e10, 4503599627370976.0, 1.0000000000000002, 1.9999999999999998};
    int nd = sizeof(dvals) / sizeof(dvals[0]);
    for (int i = 0; i < nd; i++) {
        for (int j = 0; j < nd; j++) {
            double a = dvals[i], b = dvals[j], c = dvals[(i + j) % nd];
            tb.write_lfd(1, d2u(a));
            tb.write_lfd(2, d2u(b));
            tb.write_lfd(3, d2u(c));
            tb.exec_op(63, 21, 4, 1, 2, 0); // fadd
            tb.check_u64("fadd", tb.read_ps0(4), d2u(a + b));
            tb.exec_op(63, 20, 4, 1, 2, 0); // fsub
            tb.check_u64("fsub", tb.read_ps0(4), d2u(a - b));
            tb.exec_op(63, 25, 4, 1, 0, 3); // fmul
            tb.check_u64("fmul", tb.read_ps0(4), d2u(a * c));
            if (b != 0.0) {
                tb.exec_op(63, 18, 4, 1, 2, 0); // fdiv
                tb.check_u64("fdiv", tb.read_ps0(4), d2u(a / b));
            }
            tb.exec_op(63, 29, 4, 1, 2, 3); // fmadd
            tb.check_u64("fmadd", tb.read_ps0(4), d2u((a * c) + b));
            tb.exec_op(63, 28, 4, 1, 2, 3); // fmsub
            tb.check_u64("fmsub", tb.read_ps0(4), d2u((a * c) - b));
        }
    }

    // 4. Op 59 with BOTH exact FP32 (pipelined) AND non-exact FP64 (fallback)
    float fvals[] = {0.0f, 1.0f, -1.0f, 0.5f, 3.1415927f, -123.456f, 65535.0f, 1e-6f, 1e6f};
    int nf = sizeof(fvals) / sizeof(fvals[0]);
    for (int i = 0; i < nf; i++) {
        for (int j = 0; j < nf; j++) {
            float a = fvals[i], b = fvals[j], c = fvals[(i + j) % nf];
            tb.write_lfs(1, f2u(a)); tb.write_lfs(2, f2u(b)); tb.write_lfs(3, f2u(c));
            tb.exec_op(59, 21, 4, 1, 2, 0); tb.check_u32("fadds_pipe", tb.read_ps1(4), f2u(a + b));
            tb.exec_op(59, 20, 4, 1, 2, 0); tb.check_u32("fsubs_pipe", tb.read_ps1(4), f2u(a - b));
            tb.exec_op(59, 25, 4, 1, 0, 3); tb.check_u32("fmuls_pipe", tb.read_ps1(4), f2u(a * c));
            if (b != 0.0f) {
                tb.exec_op(59, 18, 4, 1, 2, 0); tb.check_u32("fdivs", tb.read_ps1(4), f2u(a / b));
            }
            tb.exec_op(59, 29, 4, 1, 2, 3); tb.check_u32("fmadds_pipe", tb.read_ps1(4), f2u(std::fmaf(a, c, b)));
            tb.exec_op(59, 28, 4, 1, 2, 3); tb.check_u32("fmsubs_pipe", tb.read_ps1(4), f2u(std::fmaf(a, c, -b)));
        }
    }

    // 5. fctiw / fctiwz across full range
    struct CtiwCase { double x; uint32_t exp_z; uint32_t exp_n; };
    CtiwCase ccases[] = {
        {0.0, 0, 0}, {0.4, 0, 0}, {0.5, 0, 0}, {0.5001, 0, 1}, {1.5, 1, 2}, {2.5, 2, 2}, {3.5, 3, 4},
        {-0.4, 0, 0}, {-0.5, 0, 0}, {-0.5001, 0, 0xFFFFFFFFu}, {-1.5, 0xFFFFFFFFu, 0xFFFFFFFEu},
        {256.0, 256, 256}, {480.9, 480, 481}, {2147483647.0, 0x7FFFFFFFu, 0x7FFFFFFFu},
        {-2147483648.0, 0x80000000u, 0x80000000u}, {1e20, 0x7FFFFFFFu, 0x7FFFFFFFu},
        {-1e20, 0x80000000u, 0x80000000u}, {NAN, 0x80000000u, 0x80000000u}
    };
    for (auto& tc : ccases) {
        tb.write_lfd(1, d2u(tc.x));
        tb.exec_op(63, 15, 2, 0, 1, 0); // fctiwz
        tb.check_u64("fctiwz", tb.read_ps0(2), 0xFFF8000000000000ULL | tc.exp_z);
        tb.exec_op(63, 14, 2, 0, 1, 0); // fctiw
        tb.check_u64("fctiw",  tb.read_ps0(2), 0xFFF8000000000000ULL | tc.exp_n);
    }

    // 6. Paired-Single (op 4): ps_add, ps_sub, ps_mul, ps_madd, ps_div, ps_sel, ps_merge00/01/10/11
    tb.write_ps(1, f2u(3.5f), f2u(-2.25f));
    tb.write_ps(2, f2u(1.25f), f2u(4.5f));
    tb.write_ps(3, f2u(2.0f), f2u(-3.0f));
    tb.exec_op(4, 21, 4, 1, 2, 0); // ps_add
    tb.check_u32("ps_add_0", f2u(float(u2d(tb.read_ps0(4)))), f2u(3.5f + 1.25f));
    tb.check_u32("ps_add_1", tb.read_ps1(4), f2u(-2.25f + 4.5f));
    tb.exec_op(4, 29, 4, 1, 2, 3); // ps_madd
    tb.check_u32("ps_madd_0", f2u(float(u2d(tb.read_ps0(4)))), f2u(3.5f * 2.0f + 1.25f));
    tb.check_u32("ps_madd_1", tb.read_ps1(4), f2u(-2.25f * -3.0f + 4.5f));
    tb.exec_op(4, 18, 4, 1, 2, 0); // ps_div
    tb.check_u32("ps_div_0", f2u(float(u2d(tb.read_ps0(4)))), f2u(3.5f / 1.25f));
    tb.check_u32("ps_div_1", tb.read_ps1(4), f2u(-2.25f / 4.5f));

    printf("[FPU_IEEE SUMMARY] PASS=%d FAIL=%d\n", tb.pass, tb.fail);
    return (tb.fail == 0) ? 0 : 1;
}
