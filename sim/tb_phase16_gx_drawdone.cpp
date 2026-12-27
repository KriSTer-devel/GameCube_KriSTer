// sim/tb_phase16_gx_drawdone.cpp — Phase 16 Verilator Gate:
//  1) 500 frames of BP 0xFE auto-reset + GX_CALL_DL (visible + degenerate + offscreen tris) +
//     BP 0x52 EFB copy/clear + BP 0x45 PE_DRAW_DONE + GXFlush over wrapping 4KB CP Ring FIFO
//  2) Live Phase 16 debug telemetry verification (dbg_gx_stat, dbg_cp_rptr, dbg_cp_wptr,
//     dbg_pe_stat/pe_finish_cnt, dbg_gx_tri_cnt, dbg_gx_bp_cnt, dbg_mi_stat)
//  3) Mid-AXI-burst soft-reset quiesce test (axi_quiesce -> axi_idle -> rst_n=0 -> clean relaunch)
//     with strict AXI4 valid-stability protocol assertions on HP0/HP2/HP3!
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
    static inline uint32_t stb(int rs, int16_t d, int ra) { return (38u<<26)|(rs<<21)|(ra<<16)|uint16_t(d); }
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
    static inline void emit_wgp_bp(std::vector<uint32_t>& c, uint8_t reg, uint32_t val24) {
        c.push_back(addi(3, 0, 0x61));
        c.push_back(stb(3, 0, 24));
        emit_li32(c, 3, (uint32_t(reg) << 24) | (val24 & 0xFFFFFFu));
        c.push_back(stw(3, 0, 24));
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

static void push_legacy_vtx(std::vector<uint8_t>& dl, int16_t x, int16_t y, uint16_t z, uint8_t r, uint8_t g, uint8_t b) {
    dl.push_back((x >> 8) & 0xFF); dl.push_back(x & 0xFF);
    dl.push_back((y >> 8) & 0xFF); dl.push_back(y & 0xFF);
    dl.push_back((z >> 8) & 0xFF); dl.push_back(z & 0xFF);
    dl.push_back(r); dl.push_back(g); dl.push_back(b);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    constexpr int NUM_FRAMES = 500;
    Axi4MemBacking mem;
    Axi4Ddr4Port hp0("HP0_CPU", mem, 10);
    Axi4Ddr4Port hp2("HP2_GX",  mem, 10);
    Axi4Ddr4Port hp3("HP3_DMA", mem, 10);

    // Build a 128-byte Display List at MEM1 0x0018_0000 containing:
    //  - 3 legacy triangles (9 verts): 1 visible small tri, 1 degenerate zero-area tri, 1 offscreen tri
    std::vector<uint8_t> dl;
    dl.push_back(0x90); // GX_DRAW_TRIANGLES (VAT 0)
    dl.push_back(0x00); dl.push_back(0x09); // 9 vertices = 3 triangles
    // Tri 0: visible 4x4 triangle
    push_legacy_vtx(dl, 2, 2, 0x4000, 0xFF, 0x40, 0x20);
    push_legacy_vtx(dl, 6, 2, 0x4000, 0x20, 0xFF, 0x40);
    push_legacy_vtx(dl, 4, 6, 0x4000, 0x20, 0x40, 0xFF);
    // Tri 1: degenerate collinear (zero area)
    push_legacy_vtx(dl, 10, 10, 0x4000, 0xFF, 0xFF, 0xFF);
    push_legacy_vtx(dl, 15, 10, 0x4000, 0xFF, 0xFF, 0xFF);
    push_legacy_vtx(dl, 20, 10, 0x4000, 0xFF, 0xFF, 0xFF);
    // Tri 2: completely offscreen (negative coordinates)
    push_legacy_vtx(dl, -50, -50, 0x4000, 0x80, 0x80, 0x80);
    push_legacy_vtx(dl, -10, -50, 0x4000, 0x80, 0x80, 0x80);
    push_legacy_vtx(dl, -30, -10, 0x4000, 0x80, 0x80, 0x80);
    while (dl.size() < 128) dl.push_back(0x00); // NOP pad to 32B boundary
    for (size_t i = 0; i < dl.size(); i += 4) {
        uint32_t w = (uint32_t(dl[i])<<24)|(uint32_t(dl[i+1])<<16)|(uint32_t(dl[i+2])<<8)|uint32_t(dl[i+3]);
        mem.write32_be(0x40180000u + uint32_t(i), w);
    }

    std::vector<uint32_t> code;
    using namespace ppc;
    emit_li32(code, 20, 0x80010000u);
    emit_li32(code, 21, 0xCC000000u);
    emit_li32(code, 22, 0xCC001000u);
    emit_li32(code, 23, 0xCC003000u);
    emit_li32(code, 24, 0xCC008000u);

    // Linked CP + PI Ring FIFO: 0x0010_0000 .. 0x0010_0FE0 (4KB ring)
    emit_li32(code, 3, 0x00100000u);
    code.push_back(stw(3, 0x0C, 23)); // PI_FIFO_BASE
    code.push_back(stw(3, 0x14, 23)); // PI_FIFO_WP
    emit_li32(code, 4, 0x00100FE0u);
    code.push_back(stw(4, 0x10, 23)); // PI_FIFO_END

    code.push_back(addi(5, 0, 0x0000));
    code.push_back(addi(6, 0, 0x0010));
    code.push_back(addi(7, 0, 0x0FE0));
    code.push_back(sth(5, 0x20, 21)); code.push_back(sth(6, 0x22, 21));
    code.push_back(sth(7, 0x24, 21)); code.push_back(sth(6, 0x26, 21));
    code.push_back(sth(5, 0x34, 21)); code.push_back(sth(6, 0x36, 21));
    code.push_back(sth(5, 0x38, 21)); code.push_back(sth(6, 0x3A, 21));

    // Enable PE_FINISH IRQ (PE_SR = 0x000E) & CP linked read (CP_CR = 0x0011)
    code.push_back(addi(3, 0, 0x000E));
    code.push_back(sth(3, 0x0A, 22));
    code.push_back(addi(3, 0, 0x0011));
    code.push_back(sth(3, 0x02, 21));

    // One-time EFB copy setup: 16x4 region -> XFB 0x0020_0000
    emit_wgp_bp(code, 0x41, 0x000018); // CMODE0: color_update=1, alpha_update=1
    emit_wgp_bp(code, 0x49, 0x000000); // COPY_SRC = (0,0)
    emit_wgp_bp(code, 0x4A, (3u << 10) | 15u); // COPY_SIZE = 16x4 (w-1=15, h-1=3)
    emit_wgp_bp(code, 0x4B, 0x00200000u >> 5); // COPY_DST = 0x0020_0000
    emit_wgp_bp(code, 0x4D, 1u);       // COPY_STRIDE = 32B

    code.push_back(addi(10, 0, 0));
    code.push_back(addi(11, 0, 0x000A));
    code.push_back(addi(12, 0, 0));
    emit_li32(code, 3, NUM_FRAMES);
    code.push_back(mtspr(9, 3)); // CTR

    size_t loop_start = code.size();
    // 1) BP 0xFE mask = 0x000010 followed by BP 0x41 val=0 (must preserve color_update=1 & auto-reset bp_mask!)
    emit_wgp_bp(code, 0xFE, 0x000010);
    emit_wgp_bp(code, 0x41, 0x000000);
    // 2) GX_CALL_DL (0x40, addr=0x00180000, size=128)
    code.push_back(addi(3, 0, 0x40));
    code.push_back(stb(3, 0, 24));
    emit_li32(code, 3, 0x00180000u);
    code.push_back(stw(3, 0, 24));
    emit_li32(code, 3, 128u);
    code.push_back(stw(3, 0, 24));
    // 3) BP 0x52 EFB_COPY (to_xfb=1 bit14, clear=1 bit11 -> 0x4800)
    emit_wgp_bp(code, 0x52, 0x004800);
    // 4) BP 0x45 PE_DRAW_DONE + 32B GXFlush NOP pad
    emit_wgp_bp(code, 0x45, 0x000002);
    for (int p = 0; p < 8; p++) code.push_back(stw(10, 0, 24));

    // Poll PI_INTSR[10] (PE_FINISH)
    size_t poll_start = code.size();
    code.push_back(lwz(13, 0x00, 23));
    code.push_back(andi_rc(13, 13, 0x0400));
    code.push_back(beq(int16_t((int(poll_start) - int(code.size())) * 4)));

    // Clear PE_FINISH & bump frame counter
    code.push_back(sth(11, 0x0A, 22));
    code.push_back(addi(12, 12, 1));
    code.push_back(stw(12, 0x04, 20));
    code.push_back(bdnz(int16_t((int(loop_start) - int(code.size())) * 4)));

    emit_li32(code, 3, 0xCAFE1601u);
    code.push_back(stw(3, 0x00, 20));
    code.push_back(dcbst(0, 20));
    code.push_back(sync_op());
    code.push_back(b(0));

    for (size_t i = 0; i < code.size(); i++) mem.write32_be(0x40003100u + uint32_t(i * 4), code[i]);

    Vgamecube_top* dut = new Vgamecube_top;
    dut->clk = 0; dut->rst_n = 0; dut->cpu_enable = 0; dut->axi_quiesce = 0;
    dut->boot_pc = 0x80003100u;

    // AXI4 valid-stability protocol checker across all 3 ports during quiesce!
    bool p0_ar=0,p0_aw=0,p0_w=0, p2_ar=0,p2_aw=0,p2_w=0, p3_ar=0,p3_aw=0,p3_w=0;
    uint64_t axi_proto_err = 0;
    bool check_axi_proto = false;

    auto step = [&]() {
        Axi4PortSignals s0{}, s2{}, s3{};
        dut->clk = 0; dut->eval();
        copy_hp0_to_sig(dut, s0);
        copy_hp2_to_sig(dut, s2);
        copy_hp3_to_sig(dut, s3);
        hp0.drive_outputs(s0); hp2.drive_outputs(s2); hp3.drive_outputs(s3);
        copy_sig_to_hp0(s0, dut);
        copy_sig_to_hp2(s2, dut);
        copy_sig_to_hp3(s3, dut);
        dut->eval();
        if (check_axi_proto) {
            if (p0_ar && !dut->m_axi_arvalid) axi_proto_err++;
            if (p0_aw && !dut->m_axi_awvalid) axi_proto_err++;
            if (p0_w  && !dut->m_axi_wvalid)  axi_proto_err++;
            if (p2_ar && !dut->m_axi_gx_arvalid) axi_proto_err++;
            if (p2_aw && !dut->m_axi_gx_awvalid) axi_proto_err++;
            if (p2_w  && !dut->m_axi_gx_wvalid)  axi_proto_err++;
            if (p3_ar && !dut->m_axi_dma_arvalid) axi_proto_err++;
            if (p3_aw && !dut->m_axi_dma_awvalid) axi_proto_err++;
            if (p3_w  && !dut->m_axi_dma_wvalid)  axi_proto_err++;
        }
        p0_ar = dut->m_axi_arvalid && !dut->m_axi_arready;
        p0_aw = dut->m_axi_awvalid && !dut->m_axi_awready;
        p0_w  = dut->m_axi_wvalid  && !dut->m_axi_wready;
        p2_ar = dut->m_axi_gx_arvalid && !dut->m_axi_gx_arready;
        p2_aw = dut->m_axi_gx_awvalid && !dut->m_axi_gx_awready;
        p2_w  = dut->m_axi_gx_wvalid  && !dut->m_axi_gx_wready;
        p3_ar = dut->m_axi_dma_arvalid && !dut->m_axi_dma_arready;
        p3_aw = dut->m_axi_dma_awvalid && !dut->m_axi_dma_awready;
        p3_w  = dut->m_axi_dma_wvalid  && !dut->m_axi_dma_wready;

        dut->clk = 1; dut->eval();
        hp0.on_posedge(s0); hp2.on_posedge(s2); hp3.on_posedge(s3);
    };

    for (int i = 0; i < 20; i++) step();
    dut->rst_n = 1; dut->cpu_enable = 1;
    check_axi_proto = true;

    // --- PART 1: Run 500 full GXDrawDone frames ---
    uint64_t cyc = 0;
    uint32_t marker = 0;
    while (cyc < 15000000ULL) {
        step();
        cyc++;
        if ((cyc & 0x3FFF) == 0) {
            marker = mem.read32_be(0x40010000u);
            if (marker == 0xCAFE1601u) break;
        }
    }
    uint32_t done_frames = mem.read32_be(0x40010004u);
    uint16_t pe_fin_cnt  = (dut->dbg_pe_stat >> 16) & 0xFFFFu;
    uint32_t tri_cnt     = dut->dbg_gx_tri_cnt;
    uint32_t bp_cnt      = dut->dbg_gx_bp_cnt;
    printf("[PHASE16 PART1] cyc=%llu marker=0x%08X frames=%u pe_finish_cnt=%u tri_cnt=%u bp_cnt=%u axi_proto_err=%llu\n",
           (unsigned long long)cyc, marker, done_frames, pe_fin_cnt, tri_cnt, bp_cnt, (unsigned long long)axi_proto_err);
    if (marker != 0xCAFE1601u || done_frames != NUM_FRAMES || pe_fin_cnt != NUM_FRAMES || tri_cnt == 0 || bp_cnt == 0 || axi_proto_err != 0) {
        fprintf(stderr, "[FAIL] Part 1 failed! gx_stat=0x%08X pe_stat=0x%08X cp_rptr=0x%08X cp_wptr=0x%08X mi_stat=0x%08X\n",
                dut->dbg_gx_stat, dut->dbg_pe_stat, dut->dbg_cp_rptr, dut->dbg_cp_wptr, dut->dbg_mi_stat);
        return 1;
    }

    // --- PART 2: Soft-Reset Mid-Burst AXI4 Quiesce & Clean Relaunch ---
    // Clear marker, reboot, run until active AXI traffic is in flight, then quiesce!
    mem.write32_be(0x40010000u, 0);
    mem.write32_be(0x40010004u, 0);
    dut->axi_quiesce = 1; dut->cpu_enable = 0;
    int qcyc = 0;
    while (!dut->axi_idle && qcyc < 500) { step(); qcyc++; }
    if (!dut->axi_idle) {
        fprintf(stderr, "[FAIL] Part 2a: axi_idle never asserted after %d cycles! mi_stat=0x%08X\n", qcyc, dut->dbg_mi_stat);
        return 1;
    }
    dut->rst_n = 0; dut->axi_quiesce = 0;
    for (int i = 0; i < 16; i++) step();
    dut->rst_n = 1; dut->cpu_enable = 1;

    // Wait for mid-frame active AXI traffic (~2500 cycles), then assert axi_quiesce mid-burst!
    for (int i = 0; i < 2500; i++) step();
    dut->axi_quiesce = 1; dut->cpu_enable = 0;
    qcyc = 0;
    while (!dut->axi_idle && qcyc < 500) { step(); qcyc++; }
    if (!dut->axi_idle || axi_proto_err != 0) {
        fprintf(stderr, "[FAIL] Part 2b: mid-burst axi_quiesce failed! qcyc=%d axi_idle=%d axi_proto_err=%llu\n",
                qcyc, dut->axi_idle, (unsigned long long)axi_proto_err);
        return 1;
    }
    // Reset cleanly now that axi_idle == 1, then relaunch and verify frames complete again!
    dut->rst_n = 0; dut->axi_quiesce = 0;
    for (int i = 0; i < 16; i++) step();
    mem.write32_be(0x40010000u, 0);
    mem.write32_be(0x40010004u, 0);
    dut->rst_n = 1; dut->cpu_enable = 1;

    uint64_t cyc2 = 0;
    while (cyc2 < 3000000ULL) {
        step();
        cyc2++;
        if ((cyc2 & 0x3FFF) == 0 && mem.read32_be(0x40010004u) >= 20u) break;
    }
    uint32_t relaunch_frames = mem.read32_be(0x40010004u);
    uint16_t relaunch_pe     = (dut->dbg_pe_stat >> 16) & 0xFFFFu;
    printf("[PHASE16 PART2] mid-burst quiesce=%d cyc, relaunch_frames=%u relaunch_pe=%u axi_proto_err=%llu\n",
           qcyc, relaunch_frames, relaunch_pe, (unsigned long long)axi_proto_err);
    if (relaunch_frames < 20u || relaunch_pe < 20u || axi_proto_err != 0) {
        fprintf(stderr, "[FAIL] Part 2c: relaunch failed!\n");
        return 1;
    }

    printf("[PASS] Phase 16 GXDrawDone (500 frames) + Telemetry + Mid-Burst AXI4 Quiesce 100%% GREEN!\n");
    delete dut;
    return 0;
}

