#include <cstdio>
#include "verilated.h"
#include "Vtb_phase10_unit.h"

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vtb_phase10_unit dut;
    dut.rst_n = 0;
    for (int i = 0; i < 4; ++i) { dut.clk = 0; dut.eval(); dut.clk = 1; dut.eval(); }
    dut.rst_n = 1;
    for (int cyc = 0; cyc < 5000 && !dut.done; ++cyc) {
        dut.clk = 0; dut.eval();
        dut.clk = 1; dut.eval();
    }
    if (!dut.done) { std::printf("[FAIL] Timeout waiting for Phase 10 unit tests\n"); return 1; }
    std::printf("Phase 10 Unit Suite: %u PASS, %u FAIL\n", dut.pass_cnt, dut.fail_cnt);
    return (dut.fail_cnt == 0 && dut.pass_cnt == 4) ? 0 : 1;
}
