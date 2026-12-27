// sim/tb_phase14_soft_reset.cpp — Phase 14 Verilator Gate: Soft-Reset (gc_rst_n) L2 URAM Invalidation
#include <cstdint>
#include <cstdio>
#include <vector>
#include "Vgamecube_top.h"
#include "verilated.h"
#include "common/axi4_ddr4_model.hpp"

namespace ppc {
    static inline uint32_t addis(int rd, int ra, int16_t simm) { return (15u<<26)|(rd<<21)|(ra<<16)|uint16_t(simm); }
    static inline uint32_t ori(int ra, int rs, uint16_t uimm) { return (24u<<26)|(rs<<21)|(ra<<16)|uimm; }
    static inline uint32_t stw(int rs, int16_t d, int ra) { return (36u<<26)|(rs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t lwz(int rd, int16_t d, int ra) { return (32u<<26)|(rd<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t dcbst(int ra, int rb) { return (31u<<26)|(ra<<16)|(rb<<11)|(54u<<1); }
    static inline uint32_t sync_op() { return (31u<<26)|(598u<<1); }
    static inline uint32_t b(int32_t rel) { return (18u<<26)|(uint32_t(rel)&0x03FFFFFCu); }
    static inline void emit_li32(std::vector<uint32_t>& c, int rd, uint32_t v) {
        c.push_back(addis(rd, 0, int16_t(v >> 16)));
        c.push_back(ori(rd, rd, uint16_t(v & 0xFFFFu)));
    }
}

static void copy_hp0_to_sig(Vgamecube_top* d, Axi4PortSignals& s) {
    s.awid=d->m_axi_awid; s.awaddr=d->m_axi_awaddr; s.awlen=d->m_axi_awlen; s.awsize=d->m_axi_awsize; s.awburst=d->m_axi_awburst; s.awvalid=d->m_axi_awvalid;
    s.wdata=d->m_axi_wdata; s.wstrb=d->m_axi_wstrb; s.wlast=d->m_axi_wlast; s.wvalid=d->m_axi_wvalid; s.bready=d->m_axi_bready;
    s.arid=d->m_axi_arid; s.araddr=d->m_axi_araddr; s.arlen=d->m_axi_arlen; s.arsize=d->m_axi_arsize; s.arburst=d->m_axi_arburst; s.arvalid=d->m_axi_arvalid; s.rready=d->m_axi_rready;
}
static void copy_sig_to_hp0(const Axi4PortSignals& s, Vgamecube_top* d) {
    d->m_axi_awready=s.awready; d->m_axi_wready=s.wready; d->m_axi_bid=s.bid; d->m_axi_bresp=s.bresp; d->m_axi_bvalid=s.bvalid;
    d->m_axi_arready=s.arready; d->m_axi_rid=s.rid; d->m_axi_rresp=s.rresp; d->m_axi_rdata=s.rdata; d->m_axi_rlast=s.rlast; d->m_axi_rvalid=s.rvalid;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Axi4MemBacking mem;
    Axi4Ddr4Port hp0("HP0_CPU", mem, 15);
    Axi4Ddr4Port hp2("HP2_GX",  mem, 15);
    Axi4Ddr4Port hp3("HP3_DMA", mem, 15);

    std::vector<uint32_t> code;
    using namespace ppc;
    emit_li32(code, 20, 0x80010000u);
    emit_li32(code, 21, 0x80002000u);
    code.push_back(lwz(3, 0, 21));
    code.push_back(stw(3, 4, 20));
    emit_li32(code, 4, 0xCAFE14B0u);
    code.push_back(stw(4, 0, 20));
    code.push_back(dcbst(0, 20));
    code.push_back(sync_op());
    code.push_back(b(0));

    for (size_t i = 0; i < code.size(); i++) mem.write32_be(0x40003100u + uint32_t(i * 4), code[i]);
    mem.write32_be(0x40002000u, 0xDEADBEEFu);

    Vgamecube_top* dut = new Vgamecube_top;
    dut->clk = 0; dut->rst_n = 0; dut->cpu_enable = 0; dut->boot_pc = 0x80003100u;

    auto step = [&]() {
        Axi4PortSignals s0{}, s2{}, s3{};
        dut->clk = 0; dut->eval();
        copy_hp0_to_sig(dut, s0);
        hp0.drive_outputs(s0); hp2.drive_outputs(s2); hp3.drive_outputs(s3);
        copy_sig_to_hp0(s0, dut);
        dut->eval();
        dut->clk = 1; dut->eval();
        hp0.on_posedge(s0); hp2.on_posedge(s2); hp3.on_posedge(s3);
    };

    // --- BOOT 1 ---
    for (int i = 0; i < 16; i++) step();
    dut->rst_n = 1; dut->cpu_enable = 1;
    uint64_t cyc1 = 0;
    while (cyc1 < 200000 && mem.read32_be(0x40010000u) != 0xCAFE14B0u) { step(); cyc1++; }
    uint32_t boot1_val = mem.read32_be(0x40010004u);

    // --- SOFT RESET (gc_rst_n pulse, NO re-instantiation!) ---
    dut->rst_n = 0; dut->cpu_enable = 0;
    for (int i = 0; i < 16; i++) step();
    mem.write32_be(0x40002000u, 0xCAFE1414u);
    mem.write32_be(0x40010000u, 0x00000000u);
    mem.write32_be(0x40010004u, 0x00000000u);
    dut->rst_n = 1; dut->cpu_enable = 1;

    // --- BOOT 2 ---
    uint64_t cyc2 = 0;
    while (cyc2 < 200000 && mem.read32_be(0x40010000u) != 0xCAFE14B0u) { step(); cyc2++; }
    uint32_t boot2_val = mem.read32_be(0x40010004u);

    bool ok = (boot1_val == 0xDEADBEEFu) && (boot2_val == 0xCAFE1414u);
    printf("Phase 14 Soft-Reset Gate: boot1=0x%08X (cyc=%llu) boot2=0x%08X (cyc=%llu) -> %s\n",
           boot1_val, (unsigned long long)cyc1, boot2_val, (unsigned long long)cyc2, ok ? "PASS" : "FAIL");
    delete dut;
    return ok ? 0 : 1;
}

