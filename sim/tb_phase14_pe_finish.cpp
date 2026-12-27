// sim/tb_phase14_pe_finish.cpp — Phase 14 Verilator Gate: 1000+ GXDrawDone (PE_FINISH) Frames
// Stresses:
//  - Real PPC750CXe CPU writing WGP (0xCC008000) linked CP Ring FIFO (HP2 single-port ordering!)
//  - 1000 frames of BP_DRAW_DONE (0x61 0x45000002) + GXFlush (32B WGP pad) wrapping a 4KB ring ~8x
//  - 15-cycle ZynqMP DDR4 latency on HP0/HP2/HP3
//  - Verifies 0 hangs, 1000/1000 PE_FINISH IRQs delivered, and WGP bursts go on HP2 (NOT HP3)!
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include "Vgamecube_top.h"
#include "verilated.h"
#include "common/axi4_ddr4_model.hpp"

namespace ppc {
    static inline uint32_t addi(int rd, int ra, int16_t simm) { return (14u<<26)|(rd<<21)|(ra<<16)|uint16_t(simm); }
    static inline uint32_t addis(int rd, int ra, int16_t simm) { return (15u<<26)|(rd<<21)|(ra<<16)|uint16_t(simm); }
    static inline uint32_t ori(int ra, int rs, uint16_t uimm) { return (24u<<26)|(rs<<21)|(ra<<16)|uimm; }
    static inline uint32_t andi_rc(int ra, int rs, uint16_t uimm) { return (28u<<26)|(rs<<21)|(ra<<16)|uimm; }
    static inline uint32_t stw(int rs, int16_t d, int ra) { return (36u<<26)|(rs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t sth(int rs, int16_t d, int ra) { return (44u<<26)|(rs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t lwz(int rd, int16_t d, int ra) { return (32u<<26)|(rd<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t dcbst(int ra, int rb) { return (31u<<26)|(ra<<16)|(rb<<11)|(54u<<1); }
    static inline uint32_t sync_op() { return (31u<<26)|(598u<<1); }
    static inline uint32_t mtspr(int spr, int rs) {
        uint32_t s = ((spr & 0x1F) << 5) | ((spr >> 5) & 0x1F);
        return (31u<<26)|(rs<<21)|(s<<11)|(467u<<1);
    }
    static inline uint32_t beq(int16_t rel) { return (16u<<26)|(12u<<21)|(2u<<16)|(uint16_t(rel)&0xFFFCu); }
    static inline uint32_t bdnz(int16_t rel) { return (16u<<26)|(16u<<21)|(uint16_t(rel)&0xFFFCu); }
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
static void copy_hp2_to_sig(Vgamecube_top* d, Axi4PortSignals& s) {
    s.awid=d->m_axi_gx_awid; s.awaddr=d->m_axi_gx_awaddr; s.awlen=d->m_axi_gx_awlen; s.awsize=d->m_axi_gx_awsize; s.awburst=d->m_axi_gx_awburst; s.awvalid=d->m_axi_gx_awvalid;
    s.wdata=d->m_axi_gx_wdata; s.wstrb=d->m_axi_gx_wstrb; s.wlast=d->m_axi_gx_wlast; s.wvalid=d->m_axi_gx_wvalid; s.bready=d->m_axi_gx_bready;
    s.arid=d->m_axi_gx_arid; s.araddr=d->m_axi_gx_araddr; s.arlen=d->m_axi_gx_arlen; s.arsize=d->m_axi_gx_arsize; s.arburst=d->m_axi_gx_arburst; s.arvalid=d->m_axi_gx_arvalid; s.rready=d->m_axi_gx_rready;
}
static void copy_sig_to_hp2(const Axi4PortSignals& s, Vgamecube_top* d) {
    d->m_axi_gx_awready=s.awready; d->m_axi_gx_wready=s.wready; d->m_axi_gx_bid=s.bid; d->m_axi_gx_bresp=s.bresp; d->m_axi_gx_bvalid=s.bvalid;
    d->m_axi_gx_arready=s.arready; d->m_axi_gx_rid=s.rid; d->m_axi_gx_rresp=s.rresp; d->m_axi_gx_rdata=s.rdata; d->m_axi_gx_rlast=s.rlast; d->m_axi_gx_rvalid=s.rvalid;
}
static void copy_hp3_to_sig(Vgamecube_top* d, Axi4PortSignals& s) {
    s.awid=d->m_axi_dma_awid; s.awaddr=d->m_axi_dma_awaddr; s.awlen=d->m_axi_dma_awlen; s.awsize=d->m_axi_dma_awsize; s.awburst=d->m_axi_dma_awburst; s.awvalid=d->m_axi_dma_awvalid;
    s.wdata=d->m_axi_dma_wdata; s.wstrb=d->m_axi_dma_wstrb; s.wlast=d->m_axi_dma_wlast; s.wvalid=d->m_axi_dma_wvalid; s.bready=d->m_axi_dma_bready;
    s.arid=d->m_axi_dma_arid; s.araddr=d->m_axi_dma_araddr; s.arlen=d->m_axi_dma_arlen; s.arsize=d->m_axi_dma_arsize; s.arburst=d->m_axi_dma_arburst; s.arvalid=d->m_axi_dma_arvalid; s.rready=d->m_axi_dma_rready;
}
static void copy_sig_to_hp3(const Axi4PortSignals& s, Vgamecube_top* d) {
    d->m_axi_dma_awready=s.awready; d->m_axi_dma_wready=s.wready; d->m_axi_dma_bid=s.bid; d->m_axi_dma_bresp=s.bresp; d->m_axi_dma_bvalid=s.bvalid;
    d->m_axi_dma_arready=s.arready; d->m_axi_dma_rid=s.rid; d->m_axi_dma_rresp=s.rresp; d->m_axi_dma_rdata=s.rdata; d->m_axi_dma_rlast=s.rlast; d->m_axi_dma_rvalid=s.rvalid;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    constexpr int NUM_FRAMES = 1000;
    Axi4MemBacking mem;
    Axi4Ddr4Port hp0("HP0_CPU", mem, 15);
    Axi4Ddr4Port hp2("HP2_GX",  mem, 15);
    Axi4Ddr4Port hp3("HP3_DMA", mem, 15);

    std::vector<uint32_t> code;
    using namespace ppc;
    emit_li32(code, 20, 0x80010000u);
    emit_li32(code, 21, 0xCC000000u);
    emit_li32(code, 22, 0xCC001000u);
    emit_li32(code, 23, 0xCC003000u);
    emit_li32(code, 24, 0xCC008000u);

    // Setup Linked CP + PI Ring FIFO: 0x0010_0000 .. 0x0010_0FE0 (4KB ring, wraps ~8x over 1000 frames!)
    emit_li32(code, 3, 0x00100000u);
    code.push_back(stw(3, 0x0C, 23)); // PI_FIFO_BASE
    code.push_back(stw(3, 0x14, 23)); // PI_FIFO_WP
    emit_li32(code, 4, 0x00100FE0u);
    code.push_back(stw(4, 0x10, 23)); // PI_FIFO_END

    code.push_back(addi(5, 0, 0x0000));
    code.push_back(addi(6, 0, 0x0010));
    code.push_back(addi(7, 0, 0x0FE0));
    code.push_back(sth(5, 0x20, 21)); code.push_back(sth(6, 0x22, 21)); // CP_BASE
    code.push_back(sth(7, 0x24, 21)); code.push_back(sth(6, 0x26, 21)); // CP_END
    code.push_back(sth(5, 0x34, 21)); code.push_back(sth(6, 0x36, 21)); // CP_WPTR
    code.push_back(sth(5, 0x38, 21)); code.push_back(sth(6, 0x3A, 21)); // CP_RPTR

    // Enable PE_FINISH IRQ (PE_SR = 0x000E) & CP linked read (CP_CR = 0x0011)
    code.push_back(addi(3, 0, 0x000E));
    code.push_back(sth(3, 0x0A, 22));
    code.push_back(addi(3, 0, 0x0011));
    code.push_back(sth(3, 0x02, 21));

    emit_li32(code, 8, 0x61450000u);
    emit_li32(code, 9, 0x02000000u);
    code.push_back(addi(10, 0, 0));
    code.push_back(addi(11, 0, 0x000A));
    code.push_back(addi(12, 0, 0));
    emit_li32(code, 3, NUM_FRAMES);
    code.push_back(mtspr(9, 3)); // CTR

    size_t loop_start = code.size();
    code.push_back(stw(8,  0, 24));
    code.push_back(stw(9,  0, 24));
    code.push_back(stw(10, 0, 24));
    code.push_back(stw(10, 0, 24));
    code.push_back(stw(10, 0, 24));
    code.push_back(stw(10, 0, 24));
    code.push_back(stw(10, 0, 24));
    code.push_back(stw(10, 0, 24));

    size_t poll_start = code.size();
    code.push_back(lwz(13, 0x00, 23)); // PI_INTSR
    code.push_back(andi_rc(13, 13, 0x0400));
    code.push_back(beq(int16_t((int(poll_start) - int(code.size())) * 4)));

    code.push_back(sth(11, 0x0A, 22)); // PE_SR clear finish
    code.push_back(addi(12, 12, 1));
    code.push_back(stw(12, 0x04, 20));
    code.push_back(bdnz(int16_t((int(loop_start) - int(code.size())) * 4)));

    emit_li32(code, 3, 0xCAFE1401u);
    code.push_back(stw(3, 0x00, 20));
    code.push_back(dcbst(0, 20));
    code.push_back(sync_op());
    code.push_back(b(0));

    for (size_t i = 0; i < code.size(); i++) mem.write32_be(0x40003100u + uint32_t(i * 4), code[i]);

    Vgamecube_top* dut = new Vgamecube_top;
    dut->clk = 0; dut->rst_n = 0; dut->cpu_enable = 0; dut->boot_pc = 0x80003100u;

    uint64_t hp2_wgp_writes = 0, hp3_wgp_writes = 0;
    auto step = [&]() {
        Axi4PortSignals s0{}, s2{}, s3{};
        dut->clk = 0; dut->eval();
        copy_hp0_to_sig(dut, s0); copy_hp2_to_sig(dut, s2); copy_hp3_to_sig(dut, s3);
        hp0.drive_outputs(s0); hp2.drive_outputs(s2); hp3.drive_outputs(s3);
        copy_sig_to_hp0(s0, dut); copy_sig_to_hp2(s2, dut); copy_sig_to_hp3(s3, dut);
        dut->eval();
        if (s2.awvalid && s2.awready && s2.awaddr >= 0x40100000u && s2.awaddr < 0x40101000u) hp2_wgp_writes++;
        if (s3.awvalid && s3.awready && s3.awaddr >= 0x40100000u && s3.awaddr < 0x40101000u) hp3_wgp_writes++;
        dut->clk = 1; dut->eval();
        hp0.on_posedge(s0); hp2.on_posedge(s2); hp3.on_posedge(s3);
    };

    for (int i = 0; i < 16; i++) step();
    dut->rst_n = 1;
    dut->cpu_enable = 1;

    uint64_t cyc = 0;
    constexpr uint64_t MAX_CYC = 2000000;
    bool done = false;
    while (cyc < MAX_CYC) {
        step(); cyc++;
        if ((cyc & 0x3FF) == 0 && mem.read32_be(0x40010000u) == 0xCAFE1401u) { done = true; break; }
    }

    uint32_t magic = mem.read32_be(0x40010000u);
    uint32_t frames = mem.read32_be(0x40010004u);
    uint64_t axi_err = hp0.proto_errors + hp2.proto_errors + hp3.proto_errors;
    bool ok = done && (frames == NUM_FRAMES) && (hp2_wgp_writes >= NUM_FRAMES) && (hp3_wgp_writes == 0) && (axi_err == 0);
    printf("Phase 14 PE_FINISH Gate: magic=0x%08X frames=%u/%d hp2_wgp_wr=%llu hp3_wgp_wr=%llu axi_err=%llu cyc=%llu -> %s\n",
           magic, frames, NUM_FRAMES,
           (unsigned long long)hp2_wgp_writes, (unsigned long long)hp3_wgp_writes,
           (unsigned long long)axi_err, (unsigned long long)cyc, ok ? "PASS" : "FAIL");
    delete dut;
    return ok ? 0 : 1;
}

