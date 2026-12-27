// tb_phase6_video_audio.cpp — Phase 6 End-to-End Video (GP FIFO Wrap + +342 Scissor + IA8 Red Quad -> XFB) & Audio (AI DMA -> DP IEC 60958) Test
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "verilated.h"
#include "Vgamecube_top.h"

static constexpr uint32_t DDR_MEM1_BASE = 0x40000000u;
static constexpr uint32_t MEM1_SIZE     = 4u * 1024u * 1024u;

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
        if (sz > mem.size()) sz = mem.size();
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
        tick_one(p_gx, dut->m_axi_gx_arready, dut->m_axi_gx_arvalid, dut->m_axi_gx_araddr, dut->m_axi_gx_rvalid, dut->m_axi_gx_rdata, dut->m_axi_gx_rresp, dut->m_axi_gx_rlast, dut->m_axi_gx_rready,
                 dut->m_axi_gx_awready, dut->m_axi_gx_awvalid, dut->m_axi_gx_awaddr, dut->m_axi_gx_wready, dut->m_axi_gx_wvalid, dut->m_axi_gx_wdata, dut->m_axi_gx_wstrb,
                 dut->m_axi_gx_bvalid, dut->m_axi_gx_bresp, dut->m_axi_gx_bready);
        tick_one(p_dma, dut->m_axi_dma_arready, dut->m_axi_dma_arvalid, dut->m_axi_dma_araddr, dut->m_axi_dma_rvalid, dut->m_axi_dma_rdata, dut->m_axi_dma_rresp, dut->m_axi_dma_rlast, dut->m_axi_dma_rready,
                 dut->m_axi_dma_awready, dut->m_axi_dma_awvalid, dut->m_axi_dma_awaddr, dut->m_axi_dma_wready, dut->m_axi_dma_wvalid, dut->m_axi_dma_wdata, dut->m_axi_dma_wstrb,
                 dut->m_axi_dma_bvalid, dut->m_axi_dma_bresp, dut->m_axi_dma_bready);
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 2) { fprintf(stderr, "Usage: %s <phase6_test.bin>\n", argv[0]); return 1; }

    AxiMem axi;
    if (!axi.load_bin(argv[1])) { fprintf(stderr, "Failed to load %s\n", argv[1]); return 1; }

    Vgamecube_top* dut = new Vgamecube_top;
    dut->clk = 0; dut->rst_n = 0; dut->cpu_enable = 1; dut->boot_pc = 0x80003100u;
    dut->pad0_connected = 1; dut->pad0_buttons = 0;
    dut->pad0_stick_x = 128; dut->pad0_stick_y = 128;
    dut->pad0_cstick_x = 128; dut->pad0_cstick_y = 128;
    dut->pad0_trig_l = 0; dut->pad0_trig_r = 0;
    dut->di_host_read_done = 0;
    dut->rom_load_we = 0; dut->font_load_we = 0;

    auto step = [&]() {
        dut->clk = 0; dut->eval();
        axi.tick(dut);
        dut->clk = 1; dut->eval();
    };

    for (int i = 0; i < 16; ++i) step();
    dut->rst_n = 1;

    bool done = false;
    int audio_ok_cnt = 0;
    int16_t last_l = 0, last_r = 0;
    const uint64_t MAX_CYC = 6000000;
    for (uint64_t c = 0; c < MAX_CYC; ++c) {
        step();
        if (dut->audio_valid) {
            int16_t l = (int16_t)dut->audio_l;
            int16_t r = (int16_t)dut->audio_r;
            if (l == 12000 && r == -12000) { audio_ok_cnt++; last_l = l; last_r = r; }
        }
        if ((c & 0x3FFu) == 0 && !done && axi.rd_be32(0x2000) == 0x50483621u) {
            done = true;
        }
        if (done && audio_ok_cnt >= 8) break;
    }

    uint32_t magic = axi.rd_be32(0x2000);
    uint32_t intsr = axi.rd_be32(0x2004);
    uint32_t rwdist = axi.rd_be32(0x2008);

    // Check XFB @ 0x00100000: inside Nintendo-logo quad (x=200, y=220 -> row 220, pair 100)
    // and outside quad (x=20, y=20 -> should be black 0x10801080!)
    uint32_t xfb_in  = axi.rd_be32(0x00100000u + 220u * 1280u + 200u * 2u);
    uint32_t xfb_out = axi.rd_be32(0x00100000u +  20u * 1280u +  20u * 2u);
    uint32_t xfb_ci8        = axi.rd_be32(0x00100000u + 316u * 1280u + 170u * 2u);
    uint32_t xfb_cull_cw    = axi.rd_be32(0x00100000u +  70u * 1280u + 450u * 2u); // CW front-facing blue w/ CULL_BACK -> MUST RENDER
    uint32_t xfb_cull_ccw   = axi.rd_be32(0x00100000u + 330u * 1280u + 450u * 2u); // CCW back-facing red w/ CULL_BACK -> MUST CULL
    uint32_t xfb_cull_front = axi.rd_be32(0x00100000u + 330u * 1280u +  50u * 2u); // CW front-facing red w/ CULL_FRONT -> MUST CULL
    uint32_t xfb_lit_spot   = axi.rd_be32(0x00100000u +  50u * 1280u +  60u * 2u); // Phase 9 GX_AF_SPOT lit tri -> MUST BE BRIGHT CYAN-GREEN
    uint8_t y0 = (xfb_in >> 24) & 0xFF, cb = (xfb_in >> 16) & 0xFF, y1 = (xfb_in >> 8) & 0xFF, cr = xfb_in & 0xFF;
    uint8_t yc = (xfb_ci8 >> 24) & 0xFF, cbc = (xfb_ci8 >> 16) & 0xFF, crc = xfb_ci8 & 0xFF;
    uint8_t cbb = (xfb_cull_cw >> 16) & 0xFF;
    uint8_t yl  = (xfb_lit_spot >> 24) & 0xFF;

    bool pass_wrap   = (magic == 0x50483621u) && ((intsr & 0x0400u) != 0) && (rwdist <= 32);
    bool pass_video  = (y0 > 0x30 && y1 > 0x30 && cr > 0xC0 && cb < 0x70) && (xfb_out == 0x10801080u);
    bool pass_ci8    = (xfb_ci8 != 0x10801080u) && (yc > 0x60 && cbc < 0x60 && crc < 0x60);
    bool pass_cull   = (xfb_cull_cw != 0x10801080u && cbb > 0xC0) && (xfb_cull_ccw == 0x10801080u) && (xfb_cull_front == 0x10801080u);
    bool pass_vi_xfb = (dut->vi_xfb_en == 1) && (dut->vi_xfb_tfbl == 0x00100000u);
    bool pass_audio  = (audio_ok_cnt >= 8) && (last_l == 12000) && (last_r == -12000);
    bool pass_spot   = (xfb_lit_spot != 0x10801080u) && (yl > 0x70);
    bool all_pass    = pass_wrap && pass_video && pass_ci8 && pass_cull && pass_vi_xfb && pass_audio && pass_spot;

    printf("=== PHASE 6 VIDEO + AUDIO + GP FIFO WRAP VERIFICATION ===\n");
    printf("  1) GP FIFO Wrap (unaligned END=0x800FC) + PE_FINISH IRQ: %s (magic=0x%08X INTSR=0x%08X RW_DIST=%u)\n",
           pass_wrap ? "PASS" : "FAIL", magic, intsr, rwdist);
    printf("  2) +342 Scissor + Red IA8 Quad (133..509,188..292) -> XFB: %s (in=0x%08X Y=%u Cb=%u Cr=%u, out=0x%08X)\n",
           pass_video ? "PASS" : "FAIL", xfb_in, y0, cb, cr, xfb_out);
    printf("  3) VI_TFBL Latch for HP1 DP Scaler:                      %s (en=%u tfbl=0x%07X)\n",
           pass_vi_xfb ? "PASS" : "FAIL", dut->vi_xfb_en, dut->vi_xfb_tfbl);
    printf("  4) CI8 BP[65] TLUT DMA + Palette Quad (no deadlock):     %s (ci8=0x%08X Y=%u Cb=%u Cr=%u)\n",
           pass_ci8 ? "PASS" : "FAIL", xfb_ci8, yc, cbc, crc);
    printf("  5) AI DMA (HP3) -> 48kHz Stereo PCM Audio Output:        %s (samples=%d L=%d R=%d)\n",
           pass_audio ? "PASS" : "FAIL", audio_ok_cnt, last_l, last_r);
    printf("  6) Phase 8 GX_CULL_BACK/FRONT Winding (CW=front):        %s (cw=0x%08X ccw=0x%08X front=0x%08X)\n",
           pass_cull ? "PASS" : "FAIL", xfb_cull_cw, xfb_cull_ccw, xfb_cull_front);
    printf("  7) Phase 9 GX_AF_SPOT Lighting (col_ctrl[10:9]=2'b11):   %s (lit=0x%08X Y=%u)\n",
           pass_spot ? "PASS" : "FAIL", xfb_lit_spot, yl);
    printf("  [PHASE 6 VERDICT]: %s\n", all_pass ? "PASS" : "FAIL");
    delete dut;
    return all_pass ? 0 : 1;
}
