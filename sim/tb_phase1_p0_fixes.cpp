// tb_phase1_p0_fixes.cpp — Verilator Testbench for Phase 1 P0 Hardware-Accuracy Fixes
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "verilated.h"
#include "Vgamecube_top.h"

static constexpr uint32_t DDR_MEM1_BASE  = 0x40000000u;
static constexpr uint32_t MEM1_SIZE      = 24u * 1024u * 1024u;
static constexpr uint32_t DDR_ARAM_BASE  = 0x42000000u;
static constexpr uint32_t ARAM_SIZE      = 16u * 1024u * 1024u;
static constexpr uint32_t DDR_MCARD_BASE = 0x43000000u;
static constexpr uint32_t MCARD_SIZE     = 2u * 1024u * 1024u;

struct AxiMem {
    std::vector<uint8_t> mem, aram, mcard;
    struct Port {
        bool ar_p = false, aw_p = false, w_p = false, b_p = false;
        uint32_t ar_addr = 0, aw_addr = 0;
        uint64_t w_data = 0; uint8_t w_strb = 0;
    } p_cpu, p_gx, p_dma;

    AxiMem() : mem(MEM1_SIZE, 0), aram(ARAM_SIZE, 0), mcard(MCARD_SIZE, 0xFF) {}

    bool load_bin(const std::string& path, uint32_t off) {
        std::ifstream f(path, std::ios::binary | std::ios::ate);
        if (!f.good()) return false;
        std::streamsize sz = f.tellg();
        f.seekg(0, std::ios::beg);
        f.read(reinterpret_cast<char*>(mem.data() + off), sz);
        return true;
    }

    uint64_t read64(uint32_t a) {
        uint64_t v = 0;
        if (a >= DDR_MCARD_BASE && a < DDR_MCARD_BASE + MCARD_SIZE) {
            uint32_t o = (a - DDR_MCARD_BASE) & ~7u;
            for (int i = 0; i < 8; ++i) v |= (uint64_t)mcard[o + i] << (i * 8);
            return v;
        }
        if (a >= DDR_ARAM_BASE && a < DDR_ARAM_BASE + ARAM_SIZE) {
            uint32_t o = (a - DDR_ARAM_BASE) & ~7u;
            for (int i = 0; i < 8; ++i) v |= (uint64_t)aram[o + i] << (i * 8);
            return v;
        }
        uint32_t o = ((a >= DDR_MEM1_BASE) ? (a - DDR_MEM1_BASE) : a) & ~7u;
        if (o >= MEM1_SIZE) o %= MEM1_SIZE;
        for (int i = 0; i < 8; ++i) v |= (uint64_t)mem[o + i] << (i * 8);
        return v;
    }

    void write64(uint32_t a, uint64_t d, uint8_t s) {
        if (a >= DDR_MCARD_BASE && a < DDR_MCARD_BASE + MCARD_SIZE) {
            uint32_t o = (a - DDR_MCARD_BASE) & ~7u;
            for (int i = 0; i < 8; ++i) if (s & (1u << i)) mcard[o + i] = (d >> (i * 8)) & 0xFFu;
            return;
        }
        if (a >= DDR_ARAM_BASE && a < DDR_ARAM_BASE + ARAM_SIZE) {
            uint32_t o = (a - DDR_ARAM_BASE) & ~7u;
            for (int i = 0; i < 8; ++i) if (s & (1u << i)) aram[o + i] = (d >> (i * 8)) & 0xFFu;
            return;
        }
        uint32_t o = ((a >= DDR_MEM1_BASE) ? (a - DDR_MEM1_BASE) : a) & ~7u;
        if (o >= MEM1_SIZE) o %= MEM1_SIZE;
        for (int i = 0; i < 8; ++i) if (s & (1u << i)) mem[o + i] = (d >> (i * 8)) & 0xFFu;
    }

    void step_one(Port& p,
        uint8_t& arready, uint8_t arvalid, uint32_t araddr, uint8_t& rvalid, uint64_t& rdata, uint8_t& rlast, uint8_t& rresp, uint8_t rready,
        uint8_t& awready, uint8_t awvalid, uint32_t awaddr, uint8_t& wready, uint8_t wvalid, uint64_t wdata, uint8_t wstrb,
        uint8_t& bvalid, uint8_t& bresp, uint8_t bready) {
        arready = !p.ar_p; awready = !p.aw_p; wready = !p.w_p;
        if (arvalid && arready) { p.ar_p = true; p.ar_addr = araddr; }
        if (p.ar_p) {
            rvalid = 1; rdata = read64(p.ar_addr); rlast = 1; rresp = 0;
            if (rready) p.ar_p = false;
        } else { rvalid = 0; }
        if (awvalid && awready) { p.aw_p = true; p.aw_addr = awaddr; }
        if (wvalid  && wready)  { p.w_p  = true; p.w_data  = wdata; p.w_strb = wstrb; }
        if (p.aw_p && p.w_p && !p.b_p) {
            write64(p.aw_addr, p.w_data, p.w_strb);
            p.aw_p = false; p.w_p = false; p.b_p = true;
        }
        bvalid = p.b_p ? 1 : 0; bresp = 0;
        if (p.b_p && bready) p.b_p = false;
    }
    void step(Vgamecube_top* top) {
        step_one(p_cpu, top->m_axi_arready, top->m_axi_arvalid, top->m_axi_araddr, top->m_axi_rvalid, top->m_axi_rdata, top->m_axi_rlast, top->m_axi_rresp, top->m_axi_rready,
                 top->m_axi_awready, top->m_axi_awvalid, top->m_axi_awaddr, top->m_axi_wready, top->m_axi_wvalid, top->m_axi_wdata, top->m_axi_wstrb,
                 top->m_axi_bvalid, top->m_axi_bresp, top->m_axi_bready);
        step_one(p_gx,  top->m_axi_gx_arready, top->m_axi_gx_arvalid, top->m_axi_gx_araddr, top->m_axi_gx_rvalid, top->m_axi_gx_rdata, top->m_axi_gx_rlast, top->m_axi_gx_rresp, top->m_axi_gx_rready,
                 top->m_axi_gx_awready, top->m_axi_gx_awvalid, top->m_axi_gx_awaddr, top->m_axi_gx_wready, top->m_axi_gx_wvalid, top->m_axi_gx_wdata, top->m_axi_gx_wstrb,
                 top->m_axi_gx_bvalid, top->m_axi_gx_bresp, top->m_axi_gx_bready);
        step_one(p_dma, top->m_axi_dma_arready, top->m_axi_dma_arvalid, top->m_axi_dma_araddr, top->m_axi_dma_rvalid, top->m_axi_dma_rdata, top->m_axi_dma_rlast, top->m_axi_dma_rresp, top->m_axi_dma_rready,
                 top->m_axi_dma_awready, top->m_axi_dma_awvalid, top->m_axi_dma_awaddr, top->m_axi_dma_wready, top->m_axi_dma_wvalid, top->m_axi_dma_wdata, top->m_axi_dma_wstrb,
                 top->m_axi_dma_bvalid, top->m_axi_dma_bresp, top->m_axi_dma_bready);
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 2) { fprintf(stderr, "Usage: %s <phase1_p0_test.bin>\n", argv[0]); return 1; }

    Vgamecube_top* top = new Vgamecube_top();
    AxiMem axi;
    if (!axi.load_bin(argv[1], 0x3100)) { fprintf(stderr, "Failed to load %s\n", argv[1]); return 1; }

    // Reset
    top->rst_n = 0;
    top->cpu_enable = 0;
    top->boot_pc = 0x80003100u;
    top->pad0_connected = 1;
    top->pad0_buttons = 0;
    top->pad0_stick_x = 128; top->pad0_stick_y = 128;
    top->pad0_cstick_x = 128; top->pad0_cstick_y = 128;
    top->pad0_trig_l = 0; top->pad0_trig_r = 0;
    top->di_host_read_done = 0;
    top->rom_load_we = 0;
    top->font_load_we = 0;

    auto tick = [&]() {
        top->clk = 0; top->eval();
        axi.step(top);
        top->clk = 1; top->eval();
    };

    for (int i = 0; i < 10; ++i) tick();
    top->rst_n = 1;

    // Preload sentinel 0xF007BA11 into IPL Font BRAM at byte offset 0x001FFE00 (past 8KB 0x001FEF00!)
    // Offset from 0x1FCF00 = 0x2F00 -> word index = 0x2F00 / 4 = 0xBC0 (3008 < 4096)
    top->font_load_we   = 1;
    top->font_load_addr = (0x001FFE00u - 0x001FCF00u) >> 2;
    top->font_load_data = 0xF007BA11u;
    tick();
    top->font_load_we = 0;

    // Also pre-dirty Slot A MemCard sector 0 word 0 with 0x12345678 so SECTOR_ERASE proves it becomes 0xFFFFFFFF
    axi.mcard[0] = 0x12; axi.mcard[1] = 0x34; axi.mcard[2] = 0x56; axi.mcard[3] = 0x78;

    top->cpu_enable = 1;
    bool di_serviced = false;
    uint64_t cyc = 0;
    for (; cyc < 500000; ++cyc) {
        top->di_host_read_done = 0;
        if (top->di_host_read_req && !di_serviced) {
            uint32_t dst = top->di_host_mem_addr & 0x01FFFFFFu;
            // Write fresh data 0x12345678 directly into DDR4 behind PL's back!
            axi.mem[dst+0] = 0x12; axi.mem[dst+1] = 0x34;
            axi.mem[dst+2] = 0x56; axi.mem[dst+3] = 0x78;
            top->di_host_read_done = 1;
            di_serviced = true;
        }
        tick();
        if (top->dbg_halted) break;
    }

    uint32_t pass = top->dbg_r3;
    uint32_t fail = top->dbg_r4;
    uint32_t first_fail = top->dbg_r5;
    bool sector0_erased = (axi.mcard[0] == 0xFF && axi.mcard[1] == 0xFF && axi.mcard[2] == 0xFF && axi.mcard[3] == 0xFF);
    bool card_page_ok   = (axi.mcard[0x200] == 0x5A && axi.mcard[0x203] == 0x00 &&
                           axi.mcard[0x27C] == 0x5A && axi.mcard[0x27F] == 0x1F);

    printf("=== PHASE 1 P0 VERILATOR REGRESSION ===\n");
    printf("  Cycles: %llu | Halted: %d | PC: 0x%08X\n", (unsigned long long)cyc, (int)top->dbg_halted, top->dbg_pc);
    printf("  PPC Tests: PASS=%u FAIL=%u FIRST_FAIL=0x%08X\n", pass, fail, first_fail);
    printf("  MemCard DDR4 Sector0 Erased (0xFF): %s\n", sector0_erased ? "PASS" : "FAIL");
    printf("  MemCard DDR4 Page@0x200 Written:    %s\n", card_page_ok ? "PASS" : "FAIL");

    delete top;
    bool ok = top && (pass == 26) && (fail == 0) && (first_fail == 0xCAFEBABEu) && sector0_erased && card_page_ok;
    printf("  OVERALL VERDICT: %s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
