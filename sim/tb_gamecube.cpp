// tb_gamecube.cpp — Shift-Left Verilator C++ Testbench for GameCube_KriSTer (100% PL)
// Implements 24 MB byte-invariant synchronous AXI4 MEM1 slave model, EXI UART logger,
// live GC Pad 0 stimulus, Gate 0 ISA suite runner, and Gate 1/2 640x480 VI frame grabber!
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "Vgamecube_top.h"
#include "verilated.h"

static constexpr uint32_t MEM1_SIZE = 24 * 1024 * 1024;
static constexpr uint32_t DDR_BASE  = 0x40000000u;

struct Axi4Mem1Model {
    std::vector<uint8_t> ram;
    bool ar_pending = false;
    uint32_t ar_addr = 0;
    bool r_valid = false;
    uint64_t r_data = 0;

    bool aw_got = false;
    bool w_got  = false;
    uint32_t aw_addr = 0;
    uint64_t w_data  = 0;
    uint8_t  w_strb  = 0;
    bool b_valid = false;

    uint64_t reads  = 0;
    uint64_t writes = 0;

    Axi4Mem1Model() : ram(MEM1_SIZE, 0) {}

    bool load_bin(const std::string& path, uint32_t offset = 0) {
        std::ifstream f(path, std::ios::binary);
        if (!f) return false;
        f.seekg(0, std::ios::end);
        size_t sz = (size_t)f.tellg();
        f.seekg(0, std::ios::beg);
        if (offset + sz > ram.size()) return false;
        f.read(reinterpret_cast<char*>(ram.data() + offset), sz);
        return true;
    }

    void drive(Vgamecube_top* dut) {
        dut->m_axi_arready = (!ar_pending && !r_valid) ? 1 : 0;
        dut->m_axi_rvalid  = r_valid ? 1 : 0;
        dut->m_axi_rdata   = r_data;
        dut->m_axi_rresp   = 0;
        dut->m_axi_rid     = 0;
        dut->m_axi_rlast   = r_valid ? 1 : 0;

        dut->m_axi_awready = (!aw_got && !b_valid) ? 1 : 0;
        dut->m_axi_wready  = (!w_got  && !b_valid) ? 1 : 0;
        dut->m_axi_bvalid  = b_valid ? 1 : 0;
        dut->m_axi_bid     = 0;
        dut->m_axi_bresp   = 0;
    }

    // Synchronous slave state transition sampled on posedge clk
    void on_posedge(Vgamecube_top* dut) {
        // Sample pre-edge handshakes
        bool ar_hs = dut->m_axi_arvalid && dut->m_axi_arready;
        bool r_hs  = dut->m_axi_rvalid  && dut->m_axi_rready;
        bool aw_hs = dut->m_axi_awvalid && dut->m_axi_awready;
        bool w_hs  = dut->m_axi_wvalid  && dut->m_axi_wready;
        bool b_hs  = dut->m_axi_bvalid  && dut->m_axi_bready;

        uint32_t s_araddr = dut->m_axi_araddr;
        uint32_t s_awaddr = dut->m_axi_awaddr;
        uint64_t s_wdata  = dut->m_axi_wdata;
        uint8_t  s_wstrb  = dut->m_axi_wstrb;

        if (r_hs) r_valid = false;
        if (ar_hs) {
            uint32_t off = (s_araddr - DDR_BASE) & ~7u;
            uint64_t val = 0;
            if (off + 8 <= MEM1_SIZE) std::memcpy(&val, &ram[off], 8);
            r_data  = val;
            r_valid = true;
            reads++;
        }

        if (b_hs) b_valid = false;
        if (aw_hs) { aw_got = true; aw_addr = s_awaddr; }
        if (w_hs)  { w_got  = true; w_data  = s_wdata; w_strb = s_wstrb; }

        if (aw_got && w_got) {
            uint32_t off = (aw_addr - DDR_BASE) & ~7u;
            if (off + 8 <= MEM1_SIZE) {
                for (int b = 0; b < 8; b++) {
                    if (w_strb & (1u << b))
                        ram[off + b] = (uint8_t)((w_data >> (b * 8)) & 0xFFu);
                }
            }
            aw_got  = false;
            w_got   = false;
            b_valid = true;
            writes++;
        }
    }
};

static void step_cycle(Vgamecube_top* dut, Axi4Mem1Model& mem) {
    // Drive slave outputs established from previous clock edge
    mem.drive(dut);
    dut->clk = 0;
    dut->eval();

    // Sample slave handshakes right before rising edge, then clock DUT!
    mem.on_posedge(dut);
    dut->clk = 1;
    dut->eval();
}

static bool run_isa_gate0(const std::string& bin_path) {
    printf("\n=== [GATE 0] Gekko PPC750CXe + FPU/Paired-Singles + Flipper MMIO Suite ===\n");
    Vgamecube_top dut;
    Axi4Mem1Model mem;
    if (!mem.load_bin(bin_path, 0)) {
        fprintf(stderr, "ERROR: Failed to load %s\n", bin_path.c_str());
        return false;
    }

    dut.rst_n          = 0;
    dut.cpu_enable     = 0;
    dut.pad0_connected = 1;
    dut.pad0_buttons   = 0x1234;
    dut.pad0_stick_x   = 0x80;
    dut.pad0_stick_y   = 0x80;
    dut.pad0_cstick_x  = 0x80;
    dut.pad0_cstick_y  = 0x80;
    dut.pad0_trig_l    = 0x00;
    dut.pad0_trig_r    = 0x00;
    dut.di_host_read_done = 0;

    for (int i = 0; i < 10; i++) step_cycle(&dut, mem);
    dut.rst_n      = 1;
    dut.cpu_enable = 1;

    std::string uart_log;
    uint64_t retired = 0;
    uint64_t cycles  = 0;
    const uint64_t MAX_CYCLES = 200000;

    while (!dut.dbg_halted && cycles < MAX_CYCLES) {
        step_cycle(&dut, mem);
        cycles++;
        if (dut.dbg_retired) retired++;
        if (dut.uart_valid) uart_log.push_back((char)dut.uart_char);
    }

    printf("  Cycles: %llu | Retired Insns: %llu | AXI Reads: %llu | AXI Writes: %llu\n",
           (unsigned long long)cycles, (unsigned long long)retired,
           (unsigned long long)mem.reads, (unsigned long long)mem.writes);
    printf("  EXI UART Log: %s", uart_log.empty() ? "(none)\n" : uart_log.c_str());
    printf("  Result: PASS=%u FAIL=%u SENTINEL/FIRST_FAIL=0x%08X (halted=%d pc=0x%08X)\n",
           dut.dbg_r3, dut.dbg_r4, dut.dbg_r5, (int)dut.dbg_halted, dut.dbg_pc);

    bool ok = dut.dbg_halted && (dut.dbg_r4 == 0) && (dut.dbg_r5 == 0xCAFEBABEu) && (dut.dbg_r3 >= 54);
    printf("  [GATE 0 VERDICT]: %s (%u/%u tests passed)\n", ok ? "PASS" : "FAIL", dut.dbg_r3, dut.dbg_r3 + dut.dbg_r4);
    return ok;
}

static bool run_gx_vi_gate12(const std::string& bin_path, const std::string& out_ppm) {
    printf("\n=== [GATE 1 & 2] 100% PL GameCube GX 3D Z24 + 56-URAM EFB -> XFB YUY2 -> VI 640x480 ===\n");
    Vgamecube_top dut;
    Axi4Mem1Model mem;
    if (!mem.load_bin(bin_path, 0)) {
        fprintf(stderr, "ERROR: Failed to load %s\n", bin_path.c_str());
        return false;
    }

    dut.rst_n          = 0;
    dut.cpu_enable     = 0;
    dut.pad0_connected = 1;
    dut.pad0_buttons   = 0x0100;
    dut.pad0_stick_x   = 0x80;
    dut.pad0_stick_y   = 0x80;
    dut.pad0_cstick_x  = 0x80;
    dut.pad0_cstick_y  = 0x80;
    dut.pad0_trig_l    = 0x00;
    dut.pad0_trig_r    = 0x00;
    dut.di_host_read_done = 0;

    for (int i = 0; i < 10; i++) step_cycle(&dut, mem);
    dut.rst_n      = 1;
    dut.cpu_enable = 1;

    std::string uart_log;
    uint64_t cycles  = 0;
    uint64_t retired = 0;
    const uint64_t MAX_RENDER_CYCLES = 12000000;

    while (!dut.dbg_halted && cycles < MAX_RENDER_CYCLES) {
        step_cycle(&dut, mem);
        cycles++;
        if (dut.dbg_retired) retired++;
        if (dut.uart_valid) uart_log.push_back((char)dut.uart_char);
    }

    printf("  Render+Copy Cycles: %llu | Retired Insns: %llu | r3=0x%08X r4=0x%08X r5=0x%08X\n",
           (unsigned long long)cycles, (unsigned long long)retired,
           dut.dbg_r3, dut.dbg_r4, dut.dbg_r5);
    printf("  EXI UART Log:\n%s", uart_log.c_str());
    if (!dut.dbg_halted || dut.dbg_r3 != 0x6C697665u || dut.dbg_r5 != 0xCAFEBABEu) {
        fprintf(stderr, "ERROR: GX 3D program did not reach GX_3D_XFB_READY cleanly (pc=0x%08X)\n", dut.dbg_pc);
        return false;
    }

    // Sync to start of next clean VI frame, then capture one full 640x480 frame via flipper_vi!
    while (!dut.vid_frame_done && cycles < MAX_RENDER_CYCLES + 4000000) {
        step_cycle(&dut, mem);
        cycles++;
    }

    std::vector<uint8_t> fb(640 * 480 * 3, 0);
    uint64_t active_pixels = 0;
    uint64_t hsync_edges   = 0;
    uint64_t vsync_edges   = 0;
    bool prev_hs = false, prev_vs = false;

    while (cycles < MAX_RENDER_CYCLES + 8000000) {
        step_cycle(&dut, mem);
        cycles++;
        if (dut.vid_pix_ce) {
            if (dut.vid_hsync && !prev_hs) hsync_edges++;
            if (dut.vid_vsync && !prev_vs) vsync_edges++;
            prev_hs = dut.vid_hsync;
            prev_vs = dut.vid_vsync;

            if (dut.vid_de && dut.vid_x < 640 && dut.vid_y < 480) {
                size_t idx = ((size_t)dut.vid_y * 640 + (size_t)dut.vid_x) * 3;
                fb[idx + 0] = dut.vid_r;
                fb[idx + 1] = dut.vid_g;
                fb[idx + 2] = dut.vid_b;
                active_pixels++;
            }
        }
        if (dut.vid_frame_done) break;
    }

    std::ofstream ppm(out_ppm, std::ios::binary);
    ppm << "P6\n640 480\n255\n";
    ppm.write(reinterpret_cast<const char*>(fb.data()), fb.size());
    ppm.close();

    auto px = [&](int x, int y, int& r, int& g, int& b) {
        size_t idx = ((size_t)y * 640 + (size_t)x) * 3;
        r = fb[idx]; g = fb[idx + 1]; b = fb[idx + 2];
    };

    int r, g, b;
    px(110, 220, r, g, b);
    bool z_occl_ok = (g > 180 && b > 140 && r < 40);
    printf("  Probe Z24 Occlusion (110,220) [expect Cyan-Emerald in front of Red]: RGB=(%d,%d,%d) -> %s\n",
           r, g, b, z_occl_ok ? "PASS" : "FAIL");

    px(112, 295, r, g, b);
    bool far_tri_ok = (r > 190 && g < 110);
    printf("  Probe Far Triangle Tip (112,295) [expect Crimson-Gold]: RGB=(%d,%d,%d) -> %s\n",
           r, g, b, far_tri_ok ? "PASS" : "FAIL");

    px(320, 166, r, g, b);
    bool cube_ok = (r > 190 && g > 180 && b > 235);
    printf("  Probe 3D GameCube Core (320,166) [expect Bright Lavender]: RGB=(%d,%d,%d) -> %s\n",
           r, g, b, cube_ok ? "PASS" : "FAIL");

    px(530, 230, r, g, b);
    bool gouraud_ok = (r > 60 && g > 60 && b > 60);
    printf("  Probe RGB Gouraud Center (530,230) [expect Smooth Blend]: RGB=(%d,%d,%d) -> %s\n",
           r, g, b, gouraud_ok ? "PASS" : "FAIL");

    px(55, 442, r, g, b);
    bool sw_red = (r > 240 && g < 15 && b < 15);
    px(130, 442, r, g, b);
    bool sw_grn = (g > 240 && r < 15 && b < 15);
    px(205, 442, r, g, b);
    bool sw_blu = (b > 240 && r < 15 && g < 15);
    px(580, 442, r, g, b);
    bool sw_purp = (r > 90 && r < 125 && g > 75 && g < 105 && b > 190 && b < 220);
    printf("  Probe BT.601 Swatches (R/G/B/GC-Purple): %s/%s/%s/%s (GC-Purple RGB=%d,%d,%d)\n",
           sw_red ? "OK" : "BAD", sw_grn ? "OK" : "BAD", sw_blu ? "OK" : "BAD", sw_purp ? "OK" : "BAD", r, g, b);

    bool timing_ok = (active_pixels == 640u * 480u) && (hsync_edges == 525u) && (vsync_edges == 1u);
    printf("  VI 640x480p Timing: active_pixels=%llu (expect 307200), HSYNC=%llu (expect 525), VSYNC=%llu (expect 1) -> %s\n",
           (unsigned long long)active_pixels, (unsigned long long)hsync_edges,
           (unsigned long long)vsync_edges, timing_ok ? "PASS" : "FAIL");
    printf("  Total AXI4 MEM1 Traffic: Reads=%llu, Writes=%llu\n",
           (unsigned long long)mem.reads, (unsigned long long)mem.writes);

    bool ok = timing_ok && z_occl_ok && far_tri_ok && cube_ok && gouraud_ok && sw_red && sw_grn && sw_blu && sw_purp;
    printf("  [GATE 1 & 2 VERDICT]: %s (Saved %s)\n", ok ? "PASS" : "FAIL", out_ppm.c_str());
    return ok;
}


static bool run_sprintB_gate2b(const std::string& bin_path, const std::string& out_ppm) {
    printf("\n=== [GATE 2B — SPRINT B] 100%% PL XF 3D + CMPR/RGB5A3 TEX + TEV + PE Alpha Blend + CPU EFB ===\n");
    Vgamecube_top dut;
    Axi4Mem1Model mem;
    if (!mem.load_bin(bin_path, 0x00003100u)) return false;

    dut.clk = 0; dut.rst_n = 0; dut.cpu_enable = 0;
    dut.pad0_connected = 1; dut.pad0_buttons = 0;
    dut.pad0_stick_x = 128; dut.pad0_stick_y = 128;
    dut.pad0_cstick_x = 128; dut.pad0_cstick_y = 128;
    dut.pad0_trig_l = 0; dut.pad0_trig_r = 0;
    dut.di_host_read_done = 0;

    for (int i = 0; i < 16; ++i) step_cycle(&dut, mem);
    dut.rst_n = 1; dut.cpu_enable = 1;

    std::string uart_log;
    uint64_t cycles = 0, retired = 0;
    const uint64_t MAX_C = 18000000;
    while (cycles < MAX_C) {
        step_cycle(&dut, mem);
        cycles++;
        if (dut.dbg_retired) retired++;
        if (dut.uart_valid) uart_log.push_back((char)dut.uart_char);
        if (dut.dbg_halted && dut.dbg_r3 == 0x6C697665u) break;
    }

    printf("  Render+Copy Cycles: %llu | Retired Insns: %llu | r3=0x%08X r4(CPU_EFB_PEEK)=0x%08X r5=0x%08X\n",
           (unsigned long long)cycles, (unsigned long long)retired,
           dut.dbg_r3, dut.dbg_r4, dut.dbg_r5);
    printf("  EXI UART Log:\n%s", uart_log.c_str());
    if (!dut.dbg_halted || dut.dbg_r3 != 0x6C697665u || dut.dbg_r5 != 0xCAFEBABEu) {
        fprintf(stderr, "ERROR: Sprint B demo did not finish cleanly (pc=0x%08X)\n", dut.dbg_pc);
        return false;
    }

    while (!dut.vid_frame_done && cycles < MAX_C + 4000000) {
        step_cycle(&dut, mem); cycles++;
    }
    std::vector<uint8_t> fb(640 * 480 * 3, 0);
    uint64_t active_pixels = 0;
    while (cycles < MAX_C + 8000000) {
        step_cycle(&dut, mem); cycles++;
        if (dut.vid_pix_ce && dut.vid_de && dut.vid_x < 640 && dut.vid_y < 480) {
            size_t idx = ((size_t)dut.vid_y * 640 + (size_t)dut.vid_x) * 3;
            fb[idx] = dut.vid_r; fb[idx+1] = dut.vid_g; fb[idx+2] = dut.vid_b;
            active_pixels++;
        }
        if (dut.vid_frame_done) break;
    }

    std::ofstream ppm(out_ppm, std::ios::binary);
    ppm << "P6\n640 480\n255\n";
    ppm.write(reinterpret_cast<const char*>(fb.data()), fb.size());
    ppm.close();

    auto px = [&](int x, int y, int& r, int& g, int& b) {
        size_t idx = ((size_t)y * 640 + (size_t)x) * 3;
        r = fb[idx]; g = fb[idx+1]; b = fb[idx+2];
    };
    int r, g, b;
    bool efb_peek_ok = (dut.dbg_r4 == 0xFFFFD020u);
    printf("  Probe CPU Direct EFB Peek (0xC8000000): 0x%08X (expect 0xFFFFD020) -> %s\n",
           dut.dbg_r4, efb_peek_ok ? "PASS" : "FAIL");
    px(36, 36, r, g, b);
    bool poke_vis_ok = (r > 220 && g > 180 && b < 70);
    printf("  Probe CPU EFB Poke Gold Badge (36,36): RGB=(%d,%d,%d) -> %s\n",
           r, g, b, poke_vis_ok ? "PASS" : "FAIL");
    px(265, 220, r, g, b);
    printf("  Probe CMPR Front Face (265,220): RGB=(%d,%d,%d)\n", r, g, b);
    px(320, 145, r, g, b);
    printf("  Probe CMPR Top Face (320,145): RGB=(%d,%d,%d)\n", r, g, b);
    px(385, 220, r, g, b);
    printf("  Probe RGB5A3 Right Face (385,220): RGB=(%d,%d,%d)\n", r, g, b);
    px(265, 340, r, g, b);
    printf("  Probe Alpha-Blended HUD over Cube (265,340): RGB=(%d,%d,%d)\n", r, g, b);
    px(150, 360, r, g, b);
    printf("  Probe Alpha-Blended HUD over Ocean (150,360): RGB=(%d,%d,%d)\n", r, g, b);

    // Count distinct non-background pixels to prove 3D textured cube + HUD actually rendered!
    int non_bg = 0, cyan_green = 0, gold_px = 0, hud_px = 0;
    for (int y = 0; y < 480; ++y) {
        for (int x = 0; x < 640; ++x) {
            px(x, y, r, g, b);
            if (std::abs(r - 12) + std::abs(g - 20) + std::abs(b - 52) > 25) non_bg++;
            if (x > 330 && x < 460 && y > 130 && y < 320 && g > 90 && b > 90) cyan_green++;
            if (x > 180 && x < 380 && y > 90 && y < 300 && r > 140 && g > 110 && b < 90) gold_px++;
            if (y > 320 && y < 410 && x > 100 && x < 540 && (r > 90 || g > 90)) hud_px++;
        }
    }
    printf("  Pixel Coverage: non_bg=%d, CMPR_gold=%d, RGB5A3_emerald=%d, AlphaHUD=%d\n",
           non_bg, gold_px, cyan_green, hud_px);
    bool ok = efb_peek_ok && poke_vis_ok && (active_pixels == 307200) &&
              (non_bg > 40000) && (gold_px > 1000) && (cyan_green > 1000) && (hud_px > 20000);
    printf("  [GATE 2B SPRINT B VERDICT]: %s (Saved %s)\n", ok ? "PASS" : "FAIL", out_ppm.c_str());
    return ok;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 4) {
        fprintf(stderr, "Usage: %s <isa_test.bin> <gc_3d_demo.bin> <out_frame.ppm> [sprintB.bin sprintB.ppm]\n", argv[0]);
        return 2;
    }
    bool g0  = run_isa_gate0(argv[1]);
    bool g12 = run_gx_vi_gate12(argv[2], argv[3]);
    bool g2b = true;
    if (argc >= 6) {
        g2b = run_sprintB_gate2b(argv[4], argv[5]);
    }
    printf("\n=============================================================\n");
    printf("  GAMECUBE_KRISTER SHIFT-LEFT SUMMARY: GATE0=%s  GATE1+2=%s  GATE2B=%s\n",
           g0 ? "PASS" : "FAIL", g12 ? "PASS" : "FAIL", g2b ? "PASS" : "FAIL");
    printf("=============================================================\n");
    return (g0 && g12 && g2b) ? 0 : 1;
}
