#include <cstdio>
#include "Vtb_phase11_unit.h"
#include "verilated.h"

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vtb_phase11_unit* top = new Vtb_phase11_unit;
    top->rst_n = 0; top->clk = 0;
    for (int i = 0; i < 6; i++) { top->clk ^= 1; top->eval(); }
    top->rst_n = 1;
    for (int cyc = 0; cyc < 10000 && !top->done; cyc++) {
        top->clk = 1; top->eval();
        top->clk = 0; top->eval();
    }
    printf("Phase 11 Unit Summary: PASS=%u FAIL=%u done=%u\n",
           (unsigned)top->pass_cnt, (unsigned)top->fail_cnt, (unsigned)top->done);
    int rc = (top->done && top->fail_cnt == 0 && top->pass_cnt == 7) ? 0 : 1;
    delete top;
    return rc;
}
