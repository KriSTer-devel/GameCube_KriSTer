// tb_phase3_gx_windwaker.cpp — Phase 3 Flipper GX Wind Waker Hardware Accuracy Testbench
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <fstream>
#include <string>
#include <vector>

#include "verilated.h"
#include "Vgamecube_top.h"

static constexpr uint32_t DDR_MEM1_BASE = 0x40000000u;
static constexpr uint32_t MEM1_SIZE     = 24u * 1024u * 1024u;

struct AxiMem {
    std::vector<uint8_t> mem;
    struct Port {
        bool ar_pend = false, aw_pend = false, w_pend = false, b_pend = false;
        uint32_t ar_addr = 0, aw_addr = 0;
        uint64_t w_data = 0;
        uint8_t  w_strb = 0;
    } p_cpu, p_gx, p_dma;

    AxiMem() : mem(MEM1_SIZE, 0) {}

    bool load_bin(const std::string& path) {
        std::ifstream f(path, std::ios::binary | std::ios::ate);
        if (!f) return false;
        size_t sz = static_cast<size_t>(f.tellg());
        f.seekg(0);
        f.read(reinterpret_cast<char*>(mem.data()), sz);
        return true;
    }

    uint32_t rd_be32(uint32_t off) const {
        return (uint32_t(mem[off]) << 24) | (uint32_t(mem[off+1]) << 16) |
               (uint32_t(mem[off+2]) << 8) | uint32_t(mem[off+3]);
    }

    void tick_one(Port& p,
        uint8_t& arready, uint8_t arvalid, uint32_t araddr, uint8_t& rvalid, uint64_t& rdata, uint8_t& rresp, uint8_t& rlast, uint8_t rready,
        uint8_t& awready, uint8_t awvalid, uint32_t awaddr, uint8_t& wready, uint8_t wvalid, uint64_t wdata, uint8_t wstrb,
        uint8_t& bvalid, uint8_t& bresp, uint8_t bready) {
        arready = !p.ar_pend;
        if (arvalid && arready) { p.ar_pend = true; p.ar_addr = araddr; }
        if (p.ar_pend) {
            uint64_t d = 0;
            uint32_t off = (p.ar_addr - DDR_MEM1_BASE) & ~7u;
            if (p.ar_addr >= DDR_MEM1_BASE && off + 8 <= MEM1_SIZE)
                for (int i = 0; i < 8; ++i) d |= (uint64_t(mem[off + i]) << (i * 8));
            rvalid = 1; rdata = d; rresp = 0; rlast = 1;
            if (rready) p.ar_pend = false;
        } else { rvalid = 0; }
        awready = !p.aw_pend;
        if (awvalid && awready) { p.aw_pend = true; p.aw_addr = awaddr; }
        wready = !p.w_pend;
        if (wvalid && wready) { p.w_pend = true; p.w_data = wdata; p.w_strb = wstrb; }
        if (p.aw_pend && p.w_pend && !p.b_pend) {
            uint32_t off = (p.aw_addr - DDR_MEM1_BASE) & ~7u;
            if (p.aw_addr >= DDR_MEM1_BASE && off + 8 <= MEM1_SIZE)
                for (int i = 0; i < 8; ++i) if (p.w_strb & (1u << i)) mem[off + i] = uint8_t((p.w_data >> (i * 8)) & 0xFFu);
            p.aw_pend = false; p.w_pend = false; p.b_pend = true;
        }
        bvalid = p.b_pend ? 1 : 0; bresp = 0;
        if (p.b_pend && bready) p.b_pend = false;
    }
    void tick(Vgamecube_top* dut) {
        tick_one(p_cpu, dut->m_axi_arready, dut->m_axi_arvalid, dut->m_axi_araddr, dut->m_axi_rvalid, dut->m_axi_rdata, dut->m_axi_rresp, dut->m_axi_rlast, dut->m_axi_rready,
                 dut->m_axi_awready, dut->m_axi_awvalid, dut->m_axi_awaddr, dut->m_axi_wready, dut->m_axi_wvalid, dut->m_axi_wdata, dut->m_axi_wstrb,
                 dut->m_axi_bvalid, dut->m_axi_bresp, dut->m_axi_bready);
        tick_one(p_gx,  dut->m_axi_gx_arready, dut->m_axi_gx_arvalid, dut->m_axi_gx_araddr, dut->m_axi_gx_rvalid, dut->m_axi_gx_rdata, dut->m_axi_gx_rresp, dut->m_axi_gx_rlast, dut->m_axi_gx_rready,
                 dut->m_axi_gx_awready, dut->m_axi_gx_awvalid, dut->m_axi_gx_awaddr, dut->m_axi_gx_wready, dut->m_axi_gx_wvalid, dut->m_axi_gx_wdata, dut->m_axi_gx_wstrb,
                 dut->m_axi_gx_bvalid, dut->m_axi_gx_bresp, dut->m_axi_gx_bready);
        tick_one(p_dma, dut->m_axi_dma_arready, dut->m_axi_dma_arvalid, dut->m_axi_dma_araddr, dut->m_axi_dma_rvalid, dut->m_axi_dma_rdata, dut->m_axi_dma_rresp, dut->m_axi_dma_rlast, dut->m_axi_dma_rready,
                 dut->m_axi_dma_awready, dut->m_axi_dma_awvalid, dut->m_axi_dma_awaddr, dut->m_axi_dma_wready, dut->m_axi_dma_wvalid, dut->m_axi_dma_wdata, dut->m_axi_dma_wstrb,
                 dut->m_axi_dma_bvalid, dut->m_axi_dma_bresp, dut->m_axi_dma_bready);
    }
};

static inline int ch_a(uint32_t px) { return (px >> 24) & 0xFF; }
static inline int ch_r(uint32_t px) { return (px >> 16) & 0xFF; }
static inline int ch_g(uint32_t px) { return (px >>  8) & 0xFF; }
static inline int ch_b(uint32_t px) { return (px >>  0) & 0xFF; }

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 2) {
        std::fprintf(stderr, "Usage: %s <phase3_gx_test.bin>\n", argv[0]);
        return 2;
    }
    AxiMem mem;
    if (!mem.load_bin(argv[1])) {
        std::fprintf(stderr, "Failed to load %s\n", argv[1]);
        return 2;
    }

    auto* dut = new Vgamecube_top;
    dut->rst_n = 0;
    dut->cpu_enable = 0;
    dut->boot_pc = 0x80003100u;
    dut->pad0_connected = 1;
    dut->pad0_buttons = 0;
    dut->pad0_stick_x = 128; dut->pad0_stick_y = 128;
    dut->pad0_cstick_x = 128; dut->pad0_cstick_y = 128;
    dut->pad0_trig_l = 0; dut->pad0_trig_r = 0;
    dut->di_host_read_done = 0;
    dut->rom_load_we = 0;
    dut->font_load_we = 0;

    auto tick = [&]() {
        dut->clk = 0; dut->eval();
        mem.tick(dut);
        dut->clk = 1; dut->eval();
    };
    for (int i = 0; i < 16; ++i) tick();
    dut->rst_n = 1;
    for (int i = 0; i < 4; ++i) tick();
    dut->cpu_enable = 1;

    constexpr uint64_t MAX_CYCLES = 12000000ULL;
    uint64_t cyc = 0;
    for (; cyc < MAX_CYCLES; ++cyc) {
        tick();
        if (dut->dbg_halted) break;
    }

    std::printf("=== PHASE 3 WIND WAKER FLIPPER GX VERIFICATION ===\n");
    std::printf("  Cycles: %llu | Halted: %d | PC: 0x%08X | r3: 0x%08X\n",
                (unsigned long long)cyc, int(dut->dbg_halted), dut->dbg_pc, dut->dbg_r3);

    int pass = 0, fail = 0;
    auto check = [&](const char* name, bool ok, const std::string& detail) {
        std::printf("  [%s] %-42s %s\n", ok ? "PASS" : "FAIL", name, detail.c_str());
        if (ok) pass++; else fail++;
    };

    check("PPC Program Halted Cleanly", dut->dbg_halted && dut->dbg_r3 == 0xCAFEBABEu,
          "r3=" + std::to_string(dut->dbg_r3));

    uint32_t res[9];
    for (int i = 0; i < 9; ++i) res[i] = mem.rd_be32(0x00300000u + i * 4u);

    // Test 1A: Perspective-correct 1/w midpoint (affine would be G~128, persp is G~224)
    {
        int g = ch_g(res[0]);
        char buf[128];
        std::snprintf(buf, sizeof(buf), "px=0x%08X (G=%d, exp >=200 vs affine 128)", res[0], g);
        check("1A. Perspective-Correct 1/w TexCoord", g >= 200 && g <= 248, buf);
    }

    // Test 1B: Near-plane frustum clipping (cyan rendered cleanly, 0-in red culled)
    {
        int r = ch_r(res[1]), g = ch_g(res[1]), b = ch_b(res[1]);
        char buf[128];
        std::snprintf(buf, sizeof(buf), "px=0x%08X (RGB=%d,%d,%d exp 0,240,255)", res[1], r, g, b);
        check("1B. Near-Plane Clip (2in/1in + 0in Cull)", r <= 4 && g >= 230 && b >= 245, buf);
    }

    // Test 2: XF Dual-Channel Lighting (COLOR0+COLOR1) + Multi-Texture (TEX5+TEX1)
    {
        int r = ch_r(res[2]), g = ch_g(res[2]), b = ch_b(res[2]);
        char buf[128];
        std::snprintf(buf, sizeof(buf), "px=0x%08X (RGB=%d,%d,%d exp ~236,195,59)", res[2], r, g, b);
        check("2. XF Dual-Light + Multi-Tex (TEX0+1)",
              std::abs(r - 236) <= 10 && std::abs(g - 195) <= 10 && std::abs(b - 59) <= 10, buf);
    }

    // Test 3: INDTEX Wave-Perturbed (s,t) Lookup (base 32,32 -> perturbed 96,160)
    {
        int r = ch_r(res[3]), g = ch_g(res[3]), b = ch_b(res[3]);
        char buf[128];
        std::snprintf(buf, sizeof(buf), "px=0x%08X (RGB=%d,%d,%d exp 96,160,200)", res[3], r, g, b);
        check("3. INDTEX Wave-Perturbed (s,t) Lookup",
              std::abs(r - 96) <= 16 && std::abs(g - 160) <= 16 && b == 200, buf);
    }

    // Test 4A: TEV Swap Table (R<->B: 240,40,16 -> 16,40,240)
    {
        int r = ch_r(res[4]), g = ch_g(res[4]), b = ch_b(res[4]);
        char buf[128];
        std::snprintf(buf, sizeof(buf), "px=0x%08X (RGB=%d,%d,%d exp 16,40,240)", res[4], r, g, b);
        check("4A. TEV Swap Table (R<->B Remap)", r == 16 && g == 40 && b == 240, buf);
    }

    // Test 4B: GX Linear Horizon Fog (50% blend of 0,100,0 toward 200,220,240 -> ~100,160,120)
    {
        int r = ch_r(res[5]), g = ch_g(res[5]), b = ch_b(res[5]);
        char buf[128];
        std::snprintf(buf, sizeof(buf), "px=0x%08X (RGB=%d,%d,%d exp ~100,160,120)", res[5], r, g, b);
        check("4B. GX Linear Horizon Fog Blend",
              std::abs(r - 100) <= 10 && std::abs(g - 160) <= 10 && std::abs(b - 120) <= 10, buf);
    }

    // Test 5: 2x2 Bilinear Filtering Smoothness vs Nearest-Neighbor
    {
        int nr = ch_r(res[6]);
        int br = ch_r(res[7]);
        char buf[128];
        std::snprintf(buf, sizeof(buf), "nearest_R=%d (exp 0 or 255), bilinear_R=%d (exp 96..160)", nr, br);
        check("5. 2x2 Bilinear Filtering vs Nearest",
              (nr == 0 || nr == 255) && (br >= 96 && br <= 160), buf);
    }

    // Test 6A: Full 8-bit EFB Alpha Channel Peek
    {
        char buf[128];
        std::snprintf(buf, sizeof(buf), "peek=0x%08X (exp 0xAB123456)", res[8]);
        check("6A. Full 8-bit EFB Alpha BRAM Peek", res[8] == 0xAB123456u, buf);
    }

    // Test 6B: EFB->Texture GX_TF_RGBA8 in DDR4 MEM1 @ 0x0020_0000
    // First 32B of tile 0 = 16x {A=0xAB, R=0x12}, next 32B = 16x {G=0x34, B=0x56}
    {
        uint32_t ar0 = mem.rd_be32(0x00200000u);
        uint32_t gb0 = mem.rd_be32(0x00200020u);
        char buf[128];
        std::snprintf(buf, sizeof(buf), "AR0=0x%08X (exp 0xAB12AB12), GB0=0x%08X (exp 0x34563456)", ar0, gb0);
        check("6B. EFB->TEX GX_TF_RGBA8 DDR4 Copy",
              ar0 == 0xAB12AB12u && gb0 == 0x34563456u, buf);
    }

    // Test 6C: EFB->Texture GX_CTF_A8 in DDR4 MEM1 @ 0x0021_0000
    {
        uint32_t a0 = mem.rd_be32(0x00210000u);
        uint32_t a1 = mem.rd_be32(0x0021001Cu);
        char buf[128];
        std::snprintf(buf, sizeof(buf), "A8[0]=0x%08X A8[7]=0x%08X (exp 0xABABABAB)", a0, a1);
        check("6C. EFB->TEX GX_CTF_A8 DDR4 Copy",
              a0 == 0xABABABABu && a1 == 0xABABABABu, buf);
    }

    std::printf("  PHASE 3 SUMMARY: PASS=%d FAIL=%d -> %s\n",
                pass, fail, (fail == 0) ? "PASS" : "FAIL");
    delete dut;
    return (fail == 0) ? 0 : 1;
}
