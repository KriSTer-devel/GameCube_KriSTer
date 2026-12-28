// sim/tb_phase13_speed.cpp
// Phase 13 Wave B Shift-Left Verification & 15-Cycle DDR4 CPI Benchmark
// Tests full gamecube_top (ENABLE_VI_DMA=0, 108 MHz dividers) under 15-cycle ZynqMP HP0/HP2/HP3 DDR4:
//   (a) Pipelined mul*/mulhw*/mullw + Rc=1 CR0 + OE=1 XER SO/OV exactness
//   (b) Tag-checked snoops & store coherency (no tag-blind I$ nukes + icbi self-modifying code)
//   (c) Back-to-back 8-entry posted writes + 32B ARLEN=3 burst fills
//   (d) ENABLE_VI_DMA=0 HP2 starvation == 0% while VI beam/VCT/HCT/XFB descriptor stay active
//   (e) Measures & prints CPI & MIPS @ 108.000 MHz under realistic 15-cycle DDR4 latency!

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include "Vgamecube_top.h"
#include "verilated.h"
#include "common/axi4_ddr4_model.hpp"

// Minimal PowerPC 750CXe Big-Endian Assembler Helpers
namespace ppc {
    static inline uint32_t addi(int rd, int ra, int16_t simm) {
        return (14u << 26) | (rd << 21) | (ra << 16) | (static_cast<uint16_t>(simm));
    }
    static inline uint32_t addis(int rd, int ra, int16_t simm) {
        return (15u << 26) | (rd << 21) | (ra << 16) | (static_cast<uint16_t>(simm));
    }
    static inline uint32_t ori(int ra, int rs, uint16_t uimm) {
        return (24u << 26) | (rs << 21) | (ra << 16) | uimm;
    }
    static inline uint32_t mulli(int rd, int ra, int16_t simm) {
        return (7u << 26) | (rd << 21) | (ra << 16) | (static_cast<uint16_t>(simm));
    }
    static inline uint32_t mullw(int rd, int ra, int rb, bool oe, bool rc) {
        return (31u << 26) | (rd << 21) | (ra << 16) | (rb << 11) | (oe ? (1u << 10) : 0) | (235u << 1) | (rc ? 1u : 0);
    }
    static inline uint32_t mulhw(int rd, int ra, int rb, bool rc) {
        return (31u << 26) | (rd << 21) | (ra << 16) | (rb << 11) | (75u << 1) | (rc ? 1u : 0);
    }
    static inline uint32_t mulhwu(int rd, int ra, int rb, bool rc) {
        return (31u << 26) | (rd << 21) | (ra << 16) | (rb << 11) | (11u << 1) | (rc ? 1u : 0);
    }
    static inline uint32_t add(int rd, int ra, int rb, bool rc = false) {
        return (31u << 26) | (rd << 21) | (ra << 16) | (rb << 11) | (266u << 1) | (rc ? 1u : 0);
    }
    static inline uint32_t xor_op(int ra, int rs, int rb) {
        return (31u << 26) | (rs << 21) | (ra << 16) | (rb << 11) | (316u << 1);
    }
    static inline uint32_t mfcr(int rd) {
        return (31u << 26) | (rd << 21) | (19u << 1);
    }
    static inline uint32_t mfspr(int rd, int spr) {
        uint32_t s = ((spr & 0x1F) << 5) | ((spr >> 5) & 0x1F);
        return (31u << 26) | (rd << 21) | (s << 11) | (339u << 1);
    }
    static inline uint32_t mtspr(int spr, int rs) {
        uint32_t s = ((spr & 0x1F) << 5) | ((spr >> 5) & 0x1F);
        return (31u << 26) | (rs << 21) | (s << 11) | (467u << 1);
    }
    static inline uint32_t stw(int rs, int16_t d, int ra) {
        return (36u << 26) | (rs << 21) | (ra << 16) | static_cast<uint16_t>(d);
    }
    static inline uint32_t sth(int rs, int16_t d, int ra) {
        return (44u << 26) | (rs << 21) | (ra << 16) | static_cast<uint16_t>(d);
    }
    static inline uint32_t lwz(int rd, int16_t d, int ra) {
        return (32u << 26) | (rd << 21) | (ra << 16) | static_cast<uint16_t>(d);
    }
    static inline uint32_t lhz(int rd, int16_t d, int ra) {
        return (40u << 26) | (rd << 21) | (ra << 16) | static_cast<uint16_t>(d);
    }
    static inline uint32_t dcbst(int ra, int rb) {
        return (31u << 26) | (ra << 16) | (rb << 11) | (54u << 1);
    }
    static inline uint32_t icbi(int ra, int rb) {
        return (31u << 26) | (ra << 16) | (rb << 11) | (982u << 1);
    }
    static inline uint32_t sync_op()  { return (31u << 26) | (598u << 1); }
    static inline uint32_t isync_op() { return (19u << 26) | (150u << 1); }
    static inline uint32_t blr()      { return (19u << 26) | (20u << 21) | (16u << 1); }
    static inline uint32_t bctrl()    { return (19u << 26) | (20u << 21) | (528u << 1) | 1u; }
    static inline uint32_t bdnz(int32_t rel_bytes) {
        return (16u << 26) | (16u << 21) | (static_cast<uint32_t>(rel_bytes) & 0xFFFCu);
    }
    static inline uint32_t b(int32_t rel_bytes) {
        return (18u << 26) | (static_cast<uint32_t>(rel_bytes) & 0x03FFFFFCu);
    }
    static inline void emit_li32(std::vector<uint32_t>& code, int rd, uint32_t val) {
        code.push_back(addis(rd, 0, static_cast<int16_t>(val >> 16)));
        code.push_back(ori(rd, rd, static_cast<uint16_t>(val & 0xFFFFu)));
    }
}

static void copy_hp0_to_sig(Vgamecube_top* d, Axi4PortSignals& s) {
    s.awid = d->m_axi_awid; s.awaddr = d->m_axi_awaddr; s.awlen = d->m_axi_awlen;
    s.awsize = d->m_axi_awsize; s.awburst = d->m_axi_awburst; s.awvalid = d->m_axi_awvalid;
    s.wdata = d->m_axi_wdata; s.wstrb = d->m_axi_wstrb; s.wlast = d->m_axi_wlast; s.wvalid = d->m_axi_wvalid;
    s.bready = d->m_axi_bready;
    s.arid = d->m_axi_arid; s.araddr = d->m_axi_araddr; s.arlen = d->m_axi_arlen;
    s.arsize = d->m_axi_arsize; s.arburst = d->m_axi_arburst; s.arvalid = d->m_axi_arvalid;
    s.rready = d->m_axi_rready;
}
static void copy_sig_to_hp0(const Axi4PortSignals& s, Vgamecube_top* d) {
    d->m_axi_awready = s.awready; d->m_axi_wready = s.wready;
    d->m_axi_bid = s.bid; d->m_axi_bresp = s.bresp; d->m_axi_bvalid = s.bvalid;
    d->m_axi_arready = s.arready;
    d->m_axi_rid = s.rid; d->m_axi_rresp = s.rresp; d->m_axi_rdata = s.rdata;
    d->m_axi_rlast = s.rlast; d->m_axi_rvalid = s.rvalid;
}

static void copy_hp2_to_sig(Vgamecube_top* d, Axi4PortSignals& s) {
    s.awid = d->m_axi_gx_awid; s.awaddr = d->m_axi_gx_awaddr; s.awlen = d->m_axi_gx_awlen;
    s.awsize = d->m_axi_gx_awsize; s.awburst = d->m_axi_gx_awburst; s.awvalid = d->m_axi_gx_awvalid;
    s.wdata = d->m_axi_gx_wdata; s.wstrb = d->m_axi_gx_wstrb; s.wlast = d->m_axi_gx_wlast; s.wvalid = d->m_axi_gx_wvalid;
    s.bready = d->m_axi_gx_bready;
    s.arid = d->m_axi_gx_arid; s.araddr = d->m_axi_gx_araddr; s.arlen = d->m_axi_gx_arlen;
    s.arsize = d->m_axi_gx_arsize; s.arburst = d->m_axi_gx_arburst; s.arvalid = d->m_axi_gx_arvalid;
    s.rready = d->m_axi_gx_rready;
}
static void copy_sig_to_hp2(const Axi4PortSignals& s, Vgamecube_top* d) {
    d->m_axi_gx_awready = s.awready; d->m_axi_gx_wready = s.wready;
    d->m_axi_gx_bid = s.bid; d->m_axi_gx_bresp = s.bresp; d->m_axi_gx_bvalid = s.bvalid;
    d->m_axi_gx_arready = s.arready;
    d->m_axi_gx_rid = s.rid; d->m_axi_gx_rresp = s.rresp; d->m_axi_gx_rdata = s.rdata;
    d->m_axi_gx_rlast = s.rlast; d->m_axi_gx_rvalid = s.rvalid;
}

static void copy_hp3_to_sig(Vgamecube_top* d, Axi4PortSignals& s) {
    s.awid = d->m_axi_dma_awid; s.awaddr = d->m_axi_dma_awaddr; s.awlen = d->m_axi_dma_awlen;
    s.awsize = d->m_axi_dma_awsize; s.awburst = d->m_axi_dma_awburst; s.awvalid = d->m_axi_dma_awvalid;
    s.wdata = d->m_axi_dma_wdata; s.wstrb = d->m_axi_dma_wstrb; s.wlast = d->m_axi_dma_wlast; s.wvalid = d->m_axi_dma_wvalid;
    s.bready = d->m_axi_dma_bready;
    s.arid = d->m_axi_dma_arid; s.araddr = d->m_axi_dma_araddr; s.arlen = d->m_axi_dma_arlen;
    s.arsize = d->m_axi_dma_arsize; s.arburst = d->m_axi_dma_arburst; s.arvalid = d->m_axi_dma_arvalid;
    s.rready = d->m_axi_dma_rready;
}
static void copy_sig_to_hp3(const Axi4PortSignals& s, Vgamecube_top* d) {
    d->m_axi_dma_awready = s.awready; d->m_axi_dma_wready = s.wready;
    d->m_axi_dma_bid = s.bid; d->m_axi_dma_bresp = s.bresp; d->m_axi_dma_bvalid = s.bvalid;
    d->m_axi_dma_arready = s.arready;
    d->m_axi_dma_rid = s.rid; d->m_axi_dma_rresp = s.rresp; d->m_axi_dma_rdata = s.rdata;
    d->m_axi_dma_rlast = s.rlast; d->m_axi_dma_rvalid = s.rvalid;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    constexpr uint32_t DDR_LAT = 15;
    Axi4MemBacking mem;
    Axi4Ddr4Port hp0("HP0_CPU", mem, DDR_LAT);
    Axi4Ddr4Port hp2("HP2_GX_VI", mem, DDR_LAT);
    Axi4Ddr4Port hp3("HP3_DMA", mem, DDR_LAT);

    // -------------------------------------------------------------------------
    // Build Big-Endian PPC750CXe Test Program @ 0x8000_3100 (PA 0x0000_3100)
    // Results mailbox @ 0x8001_0000 (PA 0x0001_0000):
    //   [0x00] = 0xCAFE1300 completion magic
    //   [0x04..0x3C] = multiply / CR0 / XER / coherency / posted-write / VI results
    // -------------------------------------------------------------------------
    std::vector<uint32_t> code;
    using namespace ppc;

    // r20 = results base 0x8001_0000
    emit_li32(code, 20, 0x80010000u);
    code.push_back(addi(0, 0, 0));
    code.push_back(mtspr(1, 0)); // XER = 0

    // --- (a) Pipelined Multiply + Rc=1 CR0 + OE=1 XER SO/OV ---
    // 1) mulli: 0x12345678 * (-5) = 0xA4FB_50A8
    emit_li32(code, 3, 0x12345678u);
    code.push_back(mulli(4, 3, -5));
    code.push_back(stw(4, 0x04, 20));

    // 2) mullwo. (no overflow): 1000 * (-2000) = -2000000 (0xFFE1_7B80), CR0=0x8 (LT), XER=0
    code.push_back(addi(3, 0, 1000));
    code.push_back(addi(4, 0, -2000));
    code.push_back(mullw(5, 3, 4, true, true));
    code.push_back(mfcr(6));
    code.push_back(mfspr(7, 1)); // XER
    code.push_back(stw(5, 0x08, 20));
    code.push_back(stw(6, 0x0C, 20));
    code.push_back(stw(7, 0x10, 20));

    // 3) mullwo. (overflow!): 0x00010000 * 0x00010000 = 0 (OV=1, SO=1), CR0=0x3 (EQ|SO), XER=0xC0000000
    emit_li32(code, 3, 0x00010000u);
    code.push_back(mullw(5, 3, 3, true, true));
    code.push_back(mfcr(6));
    code.push_back(mfspr(7, 1));
    code.push_back(stw(5, 0x14, 20));
    code.push_back(stw(6, 0x18, 20));
    code.push_back(stw(7, 0x1C, 20));

    // 4) mullwo. (no overflow, sticky SO stays 1!): 3 * 7 = 21, CR0=0x5 (GT|SO), XER=0x80000000
    code.push_back(addi(3, 0, 3));
    code.push_back(addi(4, 0, 7));
    code.push_back(mullw(5, 3, 4, true, true));
    code.push_back(mfcr(6));
    code.push_back(mfspr(7, 1));
    code.push_back(stw(5, 0x20, 20));
    code.push_back(stw(6, 0x24, 20));
    code.push_back(stw(7, 0x28, 20));

    // 5) mulhw. & mulhwu. (with sticky SO=1 -> CR0=0x5 GT|SO)
    emit_li32(code, 3, 0x40000000u);
    code.push_back(mulhw(5, 3, 3, true)); // 0x10000000
    code.push_back(mfcr(6));
    code.push_back(stw(5, 0x2C, 20));
    code.push_back(stw(6, 0x30, 20));

    emit_li32(code, 3, 0x80000000u);
    code.push_back(mulhwu(5, 3, 3, true)); // 0x40000000
    code.push_back(mfcr(6));
    code.push_back(stw(5, 0x34, 20));
    code.push_back(stw(6, 0x38, 20));

    // --- (b) Self-modifying code + tag-checked store coherency ---
    // Write a tiny 2-insn subroutine at 0x8000_3500: li r10, 0x1234; blr
    emit_li32(code, 21, 0x80003500u);
    emit_li32(code, 8, addi(10, 0, 0x1234));
    emit_li32(code, 9, blr());
    code.push_back(stw(8, 0, 21));
    code.push_back(stw(9, 4, 21));
    code.push_back(dcbst(0, 21));
    code.push_back(sync_op());
    code.push_back(icbi(0, 21));
    code.push_back(isync_op());
    code.push_back(mtspr(9, 21)); // CTR = 0x80003500
    code.push_back(bctrl());
    code.push_back(stw(10, 0x3C, 20)); // Expect 0x1234

    // --- (c) Back-to-back 8-entry posted writes + 32B ARLEN=3 burst reads ---
    emit_li32(code, 22, 0x80040000u);
    for (int i = 0; i < 16; i++) {
        code.push_back(addi(11, 0, 0x100 + i));
        code.push_back(stw(11, i * 4, 22));
    }
    // Cold reads from 0x8005_0000 (pre-filled in DDR4 -> triggers ARLEN=3 32B bursts!)
    emit_li32(code, 23, 0x80050000u);
    code.push_back(addi(12, 0, 0)); // checksum
    code.push_back(addi(13, 0, 64)); // 64 words = 256 bytes = 8 cache lines
    code.push_back(mtspr(9, 13));    // CTR = 64
    // Loop: lwz r14, 0(r23); add r12, r12, r14; addi r23, r23, 4; bdnz -12
    code.push_back(lwz(14, 0, 23));
    code.push_back(add(12, 12, 14));
    code.push_back(addi(23, 23, 4));
    code.push_back(bdnz(-12));
    code.push_back(stw(12, 0x40, 20)); // Expect sum of 1..64 = 2080

    // Read back the 16 posted writes and sum them
    code.push_back(addi(12, 0, 0));
    for (int i = 0; i < 16; i++) {
        code.push_back(lwz(14, i * 4, 22));
        code.push_back(add(12, 12, 14));
    }
    code.push_back(stw(12, 0x44, 20)); // Expect sum(0x100..0x10F) = 4216

    // --- (d) Enable Flipper VI (0xCC00_2000) with XFB @ 0x0010_0000 ---
    emit_li32(code, 24, 0xCC002000u);
    // TFBL = 0x1000_0000 | (0x0010_0000 >> 5) = 0x1000_8000 (poff=1 -> 0x0010_0000)
    emit_li32(code, 15, 0x10008000u);
    code.push_back(stw(15, 0x1C, 24));
    code.push_back(addi(15, 0, 0x0001)); // VI_DCR = ENB
    code.push_back(sth(15, 0x02, 24));

    // --- (e) Hot Mixed Workload Benchmark Loop (ALU + Branch + L1D Load/Store + Mul) ---
    // Runs 256 iterations (~3,000+ instructions) while VI is enabled -> measures realistic CPI!
    emit_li32(code, 25, 0x80040000u);
    code.push_back(addi(16, 0, 0));
    code.push_back(addi(17, 0, 256));
    code.push_back(mtspr(9, 17)); // CTR = 256
    size_t bench_loop_start = code.size();
    code.push_back(lwz(14, 0, 25));
    code.push_back(lwz(15, 4, 25));
    code.push_back(add(16, 16, 14));
    code.push_back(xor_op(16, 16, 15));
    code.push_back(addi(14, 14, 1));
    code.push_back(addi(15, 15, 3));
    code.push_back(stw(14, 8, 25));
    code.push_back(stw(15, 12, 25));
    code.push_back(mulli(18, 14, 3));
    code.push_back(add(16, 16, 18));
    code.push_back(addi(16, 16, 7));
    int32_t rel = -static_cast<int32_t>((code.size() - bench_loop_start) * 4);
    code.push_back(bdnz(rel));
    code.push_back(stw(16, 0x48, 20));

    // Read VI_VCT (0xCC00_202C) & VI_HCT (0xCC00_202E) to prove VI beam counters are alive!
    code.push_back(lhz(18, 0x2C, 24));
    code.push_back(lhz(19, 0x2E, 24));
    code.push_back(stw(18, 0x4C, 20));
    code.push_back(stw(19, 0x50, 20));

    // Write completion magic 0xCAFE_1300 to 0x8001_0000 and flush all 3 mailbox cache lines (+0x20, +0x40, then +0x00)
    emit_li32(code, 3, 0xCAFE1300u);
    code.push_back(stw(3, 0x00, 20));
    code.push_back(addi(21, 20, 0x20));
    code.push_back(addi(22, 20, 0x40));
    code.push_back(dcbst(0, 21));
    code.push_back(dcbst(0, 22));
    code.push_back(dcbst(0, 20));
    code.push_back(sync_op());
    // Halt loop
    code.push_back(b(0));

    // Load program into MEM1 @ PA 0x0000_3100 (DDR4 0x4000_3100)
    for (size_t i = 0; i < code.size(); i++) {
        mem.write32_be(0x40003100u + static_cast<uint32_t>(i * 4), code[i]);
    }
    // Pre-fill cold read test array @ PA 0x0005_0000 with 1..64
    for (uint32_t i = 0; i < 64; i++) {
        mem.write32_be(0x40050000u + i * 4, i + 1);
    }

    // Instantiate DUT
    Vgamecube_top* dut = new Vgamecube_top;
    dut->rst_n = 0;
    dut->cpu_enable = 0;
    dut->boot_pc = 0x80003100u;
    dut->clk = 0;

    Axi4PortSignals s0{}, s2{}, s3{};

    auto step = [&]() {
        // Falling edge -> combinational settle -> drive AXI slave outputs
        dut->clk = 0;
        dut->eval();
        copy_hp0_to_sig(dut, s0);
        copy_hp2_to_sig(dut, s2);
        copy_hp3_to_sig(dut, s3);
        hp0.drive_outputs(s0);
        hp2.drive_outputs(s2);
        hp3.drive_outputs(s3);
        copy_sig_to_hp0(s0, dut);
        copy_sig_to_hp2(s2, dut);
        copy_sig_to_hp3(s3, dut);
        dut->eval();

        // Rising edge
        dut->clk = 1;
        dut->eval();
        // Sample AXI signals for slave FSM on posedge
        hp0.on_posedge(s0);
        hp2.on_posedge(s2);
        hp3.on_posedge(s3);
    };

    for (int i = 0; i < 10; i++) step();
    dut->rst_n = 1;
    dut->cpu_enable = 1;

    uint64_t total_cycles = 0;
    uint64_t total_insns  = 0;
    uint64_t vi_en_cycles = 0;
    bool     done         = false;

    const uint64_t MAX_CYCLES = 200000;
    for (uint64_t c = 0; c < MAX_CYCLES; c++) {
        step();
        total_cycles++;
        if (dut->dbg_retired) total_insns++;
        if (dut->vi_xfb_en)   vi_en_cycles++;
        if (mem.read32_be(0x40010000u) == 0xCAFE1300u && c > 2000) {
            done = true;
            // Run 200 more cycles to let any trailing posted writes drain
            for (int k = 0; k < 200; k++) step();
            break;
        }
    }

    int fails = 0;
    auto check_eq = [&](const char* label, uint32_t got, uint32_t exp) {
        if (got != exp) {
            std::printf("  [FAIL] %-32s got=0x%08X exp=0x%08X\n", label, got, exp);
            fails++;
        } else {
            std::printf("  [PASS] %-32s = 0x%08X\n", label, got);
        }
    };

    std::printf("=== Phase 13 Wave B Speed & Coherency Verification (15-Cycle DDR4) ===\n");
    if (!done) {
        std::printf("  [FAIL] Program did not complete within %llu cycles (PC=0x%08X)\n",
                    (unsigned long long)MAX_CYCLES, dut->dbg_pc);
        fails++;
    }

    // (a) Pipelined Multiply + CR0 + XER SO/OV checks
    check_eq("mulli 0x12345678 * -5",     mem.read32_be(0x40010004u), 0xA4FA4FA8u);
    check_eq("mullwo. 1000 * -2000",      mem.read32_be(0x40010008u), 0xFFE17B80u);
    check_eq("mullwo. CR0 (LT)",          mem.read32_be(0x4001000Cu) >> 28, 0x8u);
    check_eq("mullwo. XER (no ovf)",      mem.read32_be(0x40010010u), 0x00000000u);
    check_eq("mullwo. ovf 0x10000^2",     mem.read32_be(0x40010014u), 0x00000000u);
    check_eq("mullwo. ovf CR0 (EQ|SO)",   mem.read32_be(0x40010018u) >> 28, 0x3u);
    check_eq("mullwo. ovf XER (SO|OV)",   mem.read32_be(0x4001001Cu), 0xC0000000u);
    check_eq("mullwo. 3*7 sticky SO",     mem.read32_be(0x40010020u), 21u);
    check_eq("mullwo. 3*7 CR0 (GT|SO)",   mem.read32_be(0x40010024u) >> 28, 0x5u);
    check_eq("mullwo. 3*7 XER (SO only)", mem.read32_be(0x40010028u), 0x80000000u);
    check_eq("mulhw. 0x40000000^2",       mem.read32_be(0x4001002Cu), 0x10000000u);
    check_eq("mulhw. CR0 (GT|SO)",        mem.read32_be(0x40010030u) >> 28, 0x5u);
    check_eq("mulhwu. 0x80000000^2",      mem.read32_be(0x40010034u), 0x40000000u);
    check_eq("mulhwu. CR0 (GT|SO)",       mem.read32_be(0x40010038u) >> 28, 0x5u);

    // (b) Store + icbi coherency
    check_eq("Self-modifying icbi+isync", mem.read32_be(0x4001003Cu), 0x1234u);

    // (c) 32B ARLEN=3 burst reads + 8-entry posted writes
    check_eq("Cold 32B burst sum(1..64)", mem.read32_be(0x40010040u), 2080u);
    check_eq("Posted-write sum(256..271)",mem.read32_be(0x40010044u), 4216u);

    if (hp0.ar_burst_count == 0) {
        std::printf("  [FAIL] HP0 ARLEN=3 burst count == 0!\n");
        fails++;
    } else {
        std::printf("  [PASS] HP0 ARLEN=3 32B bursts       = %llu (total AR=%llu)\n",
                    (unsigned long long)hp0.ar_burst_count, (unsigned long long)hp0.ar_count);
    }

    if (hp0.max_out_wr < 2) {
        std::printf("  [FAIL] HP0 pipelined writes max_out_wr=%llu (<2)!\n",
                    (unsigned long long)hp0.max_out_wr);
        fails++;
    } else {
        std::printf("  [PASS] HP0 max outstanding writes   = %llu (total AW=%llu)\n",
                    (unsigned long long)hp0.max_out_wr, (unsigned long long)hp0.aw_count);
    }

    // (d) ENABLE_VI_DMA=0 HP2 Starvation == 0% while VI beam/XFB stays active
    uint32_t vi_vct = mem.read32_be(0x4001004Cu);
    uint32_t vi_hct = mem.read32_be(0x40010050u);
    double hp2_starve_pct = (vi_en_cycles > 0) ? (100.0 * hp2.busy_cycles / vi_en_cycles) : 0.0;
    if (vi_en_cycles == 0 || (vi_vct == 0 && vi_hct == 0)) {
        std::printf("  [FAIL] VI not active (vi_en_cycles=%llu, VCT=%u, HCT=%u)\n",
                    (unsigned long long)vi_en_cycles, vi_vct, vi_hct);
        fails++;
    } else if (hp2.ar_count != 0) {
        std::printf("  [FAIL] ENABLE_VI_DMA=0 leaked %llu HP2 reads (starve=%.2f%%)!\n",
                    (unsigned long long)hp2.ar_count, hp2_starve_pct);
        fails++;
    } else {
        std::printf("  [PASS] ENABLE_VI_DMA=0 HP2 Starve   = %.2f%% (VI_EN=%llu cyc, VCT=%u, HCT=%u)\n",
                    hp2_starve_pct, (unsigned long long)vi_en_cycles, vi_vct, vi_hct);
    }

    // AXI4 protocol zero-tolerance check
    uint64_t total_axi_err = hp0.proto_errors + hp2.proto_errors + hp3.proto_errors;
    if (total_axi_err != 0) {
        std::printf("  [FAIL] AXI4 protocol errors = %llu\n", (unsigned long long)total_axi_err);
        fails++;
    } else {
        std::printf("  [PASS] AXI4 Protocol Assertions     = 0 errors\n");
    }

    // (e) Measured CPI & MIPS @ 108 MHz under 15-cycle DDR4
    double cpi = (total_insns > 0) ? (static_cast<double>(total_cycles) / static_cast<double>(total_insns)) : 999.0;
    double mips_108 = (cpi > 0.0) ? (108.0 / cpi) : 0.0;
    double mips_81  = (cpi > 0.0) ? (81.0  / cpi) : 0.0;
    std::printf("\n[CPI REPORT] %llu cycles | %llu insns | CPI = %.2f | %.1f MIPS @ 108 MHz (%.1f MIPS @ 81 MHz)\n",
                (unsigned long long)total_cycles, (unsigned long long)total_insns, cpi, mips_108, mips_81);

    delete dut;
    if (fails == 0) {
        std::printf("ALL PHASE 13 SPEED TESTS PASSED!\n");
        return 0;
    } else {
        std::printf("PHASE 13 SPEED TESTS FAILED (%d failures)\n", fails);
        return 1;
    }
}
