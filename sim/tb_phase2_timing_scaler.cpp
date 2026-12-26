// tb_phase2_timing_scaler.cpp — Phase 2 Hardware Verification Suite:
//   1. Real-Hardware NTSC Lockstep Timing:
//      - VI NTSC 480p frame period == 1,351,350 cycles @ 81.000 MHz (59.940060 Hz exact, 0.0000% err)
//      - Gekko Time Base == 675,675 ticks/frame (40.500000 MHz exact, 0.0000% err)
//      - Flipper AI fractional 48 kHz == 1687.500 cyc/sample (48,000.000 Hz exact)
//      - Flipper AI fractional 32 kHz == 2531.250 cyc/sample (32,000.000 Hz exact)
//   2. Gekko CPI / IPC Benchmark (ALU+mul+branch & Wind-Waker Paired-Singles+Locked Cache)
//   3. kv260_gc_dp_scaler 2-BRAM (4-Line) Direct-DDR4 YUV422->RGB888 640x480->1080p60 Scanout
//      + strict 0x4000_0000..0x417F_FFFF DDR4 aperture clamp verification!
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <vector>
#include "verilated.h"
#include "Vgamecube_top.h"
#include "Vkv260_gc_dp_scaler.h"
#include "Vflipper_ai.h"

static constexpr uint32_t MEM1_SIZE = 24u * 1024u * 1024u;
static constexpr uint32_t DDR_BASE  = 0x40000000u;

static inline uint32_t rd_be32(const std::vector<uint8_t>& mem, uint32_t off) {
    return (uint32_t(mem[off]) << 24) | (uint32_t(mem[off + 1]) << 16) |
           (uint32_t(mem[off + 2]) << 8) | uint32_t(mem[off + 3]);
}

// ============================================================================
// Test 1 & 2: gamecube_top Timing Lockstep + Gekko IPC Benchmark
// ============================================================================
static bool run_gamecube_timing_and_ipc(const char* bench_bin) {
    printf("\n=== [PHASE 2 TEST 1 & 2] Gekko IPC Benchmark + Exact NTSC Timing Lockstep ===\n");
    std::vector<uint8_t> mem1(MEM1_SIZE, 0);
    FILE* f = fopen(bench_bin, "rb");
    if (!f) { fprintf(stderr, "Cannot open %s\n", bench_bin); return false; }
    fseek(f, 0, SEEK_END);
    size_t sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fread(mem1.data() + 0x3100, 1, sz, f) != sz) { fclose(f); return false; }
    fclose(f);

    Vgamecube_top* dut = new Vgamecube_top;
    dut->clk = 0; dut->rst_n = 0; dut->cpu_enable = 0; dut->boot_pc = 0x80003100u;
    dut->m_axi_awready = 1; dut->m_axi_wready = 1; dut->m_axi_bvalid = 0; dut->m_axi_bresp = 0; dut->m_axi_bid = 0;
    dut->m_axi_arready = 1; dut->m_axi_rvalid = 0; dut->m_axi_rdata = 0; dut->m_axi_rlast = 0; dut->m_axi_rresp = 0; dut->m_axi_rid = 0;
    dut->m_axi_gx_awready = 1; dut->m_axi_gx_wready = 1; dut->m_axi_gx_bvalid = 0; dut->m_axi_gx_bresp = 0; dut->m_axi_gx_bid = 0;
    dut->m_axi_gx_arready = 1; dut->m_axi_gx_rvalid = 0; dut->m_axi_gx_rdata = 0; dut->m_axi_gx_rlast = 0; dut->m_axi_gx_rresp = 0; dut->m_axi_gx_rid = 0;
    dut->m_axi_dma_awready = 1; dut->m_axi_dma_wready = 1; dut->m_axi_dma_bvalid = 0; dut->m_axi_dma_bresp = 0; dut->m_axi_dma_bid = 0;
    dut->m_axi_dma_arready = 1; dut->m_axi_dma_rvalid = 0; dut->m_axi_dma_rdata = 0; dut->m_axi_dma_rlast = 0; dut->m_axi_dma_rresp = 0; dut->m_axi_dma_rid = 0;
    dut->pad0_connected = 1; dut->pad0_buttons = 0;
    dut->pad0_stick_x = 128; dut->pad0_stick_y = 128; dut->pad0_cstick_x = 128; dut->pad0_cstick_y = 128;
    dut->pad0_trig_l = 0; dut->pad0_trig_r = 0;
    dut->di_host_read_done = 0;
    dut->rom_load_we = 0; dut->font_load_we = 0;

    bool axi_rd_pend = false; uint32_t axi_rd_addr = 0;
    bool axi_aw_pend = false, axi_w_pend = false;
    uint32_t axi_aw_addr = 0; uint64_t axi_w_data = 0; uint8_t axi_w_strb = 0;
    bool axi_b_pend = false;
    bool aperture_ok = true;

    auto step = [&]() {
        dut->clk = 0; dut->eval();
        // Sample AXI handshakes BEFORE rising edge!
        bool r_hs  = dut->m_axi_rvalid  && dut->m_axi_rready;
        bool ar_hs = dut->m_axi_arvalid && dut->m_axi_arready;
        uint32_t ar_a = dut->m_axi_araddr;
        bool b_hs  = dut->m_axi_bvalid  && dut->m_axi_bready;
        bool aw_hs = dut->m_axi_awvalid && dut->m_axi_awready;
        uint32_t aw_a = dut->m_axi_awaddr;
        bool w_hs  = dut->m_axi_wvalid  && dut->m_axi_wready;
        uint64_t w_d = dut->m_axi_wdata;
        uint8_t  w_s = dut->m_axi_wstrb;

        dut->clk = 1; dut->eval();

        if (r_hs) { dut->m_axi_rvalid = 0; dut->m_axi_rlast = 0; }
        if (ar_hs) {
            axi_rd_addr = ar_a;
            if (axi_rd_addr < DDR_BASE || axi_rd_addr >= DDR_BASE + 0x04000000u) aperture_ok = false;
            axi_rd_pend = true;
        }
        if (axi_rd_pend && !dut->m_axi_rvalid) {
            uint64_t v = 0;
            if (axi_rd_addr >= DDR_BASE && axi_rd_addr < DDR_BASE + MEM1_SIZE) {
                uint32_t off = (axi_rd_addr - DDR_BASE) & ~7u;
                memcpy(&v, mem1.data() + off, 8);
            }
            dut->m_axi_rdata = v; dut->m_axi_rvalid = 1; dut->m_axi_rlast = 1;
            axi_rd_pend = false;
        }

        if (b_hs) dut->m_axi_bvalid = 0;
        if (aw_hs) {
            axi_aw_addr = aw_a; axi_aw_pend = true;
            if (axi_aw_addr < DDR_BASE || axi_aw_addr >= DDR_BASE + 0x04000000u) aperture_ok = false;
        }
        if (w_hs) { axi_w_data = w_d; axi_w_strb = w_s; axi_w_pend = true; }
        if (axi_aw_pend && axi_w_pend && !dut->m_axi_bvalid) {
            if (axi_aw_addr >= DDR_BASE && axi_aw_addr < DDR_BASE + MEM1_SIZE) {
                uint32_t off = (axi_aw_addr - DDR_BASE) & ~7u;
                for (int b = 0; b < 8; b++)
                    if (axi_w_strb & (1u << b)) mem1[off + b] = (axi_w_data >> (b * 8)) & 0xFF;
            }
            axi_aw_pend = false; axi_w_pend = false;
            dut->m_axi_bvalid = 1;
        }
    };

    for (int i = 0; i < 16; i++) step();
    dut->rst_n = 1;
    dut->cpu_enable = 1;

    // Part A: Run IPC benchmark until halt
    uint64_t bench_cyc = 0, bench_insns = 0;
    for (uint64_t c = 0; c < 100000; c++) {
        step();
        bench_cyc++;
        if (dut->dbg_retired) bench_insns++;
        if (dut->dbg_halted) break;
    }

    uint32_t r20 = rd_be32(mem1, 0x200);
    uint32_t r25 = rd_be32(mem1, 0x204);
    uint32_t alu_tb = rd_be32(mem1, 0x208);
    uint32_t ps0 = rd_be32(mem1, 0x210);
    uint32_t ps1 = rd_be32(mem1, 0x214);
    uint32_t ps_tb = rd_be32(mem1, 0x218);
    uint32_t r20_end = rd_be32(mem1, 0x21C);

    double alu_cyc = double(alu_tb) * 2.0; // TB runs at 81MHz/2
    double alu_cpi = alu_cyc / 1800.0;
    double alu_mips = 81.0 / alu_cpi;
    double ps_cyc = double(ps_tb) * 2.0;
    double ps_cpi = ps_cyc / 320.0; // 64 * 5 insns
    double ps_mips = 81.0 / ps_cpi;

    bool ipc_ok = (dut->dbg_halted == 1) && (dut->dbg_r3 == 0xCAFEBABEu) &&
                  (r20 == 1600u) && (r25 == 4800u) &&
                  (ps0 == 0x42060000u) && (ps1 == 0x41900000u) && (r20_end == 1664u) &&
                  aperture_ok;

    printf("  [IPC Bench] Halted=%d r3=0x%08X r20=%u r25=%u ps0=0x%08X ps1=0x%08X\n",
           dut->dbg_halted, dut->dbg_r3, r20, r25, ps0, ps1);
    printf("  [ALU+Mul+Br 1800 insns] %.0f cycles | CPI = %.3f | %.2f MIPS @ 81 MHz\n",
           alu_cyc, alu_cpi, alu_mips);
    printf("  [PS+LCache   320 insns] %.0f cycles | CPI = %.3f | %.2f MIPS @ 81 MHz\n",
           ps_cyc, ps_cpi, ps_mips);

    // Part B: Measure exact NTSC VI frame period & audio_valid 48 kHz rate over 2 frames!
    // Reset cleanly with cpu_enable=0 so we measure pure hardware VI + AI timing
    dut->rst_n = 0; dut->cpu_enable = 0;
    for (int i = 0; i < 8; i++) step();
    dut->rst_n = 1;

    uint64_t frame_done_c[3] = {0, 0, 0};
    int frames_seen = 0;
    uint64_t cyc = 0;
    // Run until we see 2 vid_frame_done pulses (2 full NTSC frames = 2,702,700 cycles)
    while (frames_seen < 2 && cyc < 3000000) {
        step();
        cyc++;
        if (dut->vid_frame_done) {
            frame_done_c[frames_seen++] = cyc;
        }
    }
    uint64_t vi_frame_cyc = (frames_seen >= 2) ? (frame_done_c[1] - frame_done_c[0]) : 0;
    double vi_hz = (vi_frame_cyc > 0) ? (81000000.0 / double(vi_frame_cyc)) : 0.0;
    double vi_err_pct = fabs(vi_hz - (60000.0 / 1001.0)) / (60000.0 / 1001.0) * 100.0;
    double tb_per_frame = double(vi_frame_cyc) / 2.0; // TB_CLK_DIV = 2

    bool timing_ok = (vi_frame_cyc == 1351350ull) && (vi_err_pct < 0.001) && (tb_per_frame == 675675.0);
    printf("  [VI NTSC Timing] Frame period = %llu cyc @ 81 MHz -> %.6f Hz (err=%.6f%%) | TB/frame = %.0f\n",
           (unsigned long long)vi_frame_cyc, vi_hz, vi_err_pct, tb_per_frame);

    delete dut;
    printf("  [TEST 1 & 2 VERDICT]: %s\n", (ipc_ok && timing_ok) ? "PASS" : "FAIL");
    return ipc_ok && timing_ok;
}

// ============================================================================
// Test 3: kv260_gc_dp_scaler 2-BRAM (4-Line) Direct-DDR4 YUV422->RGB888 1080p60
// ============================================================================
static bool run_dp_scaler_test() {
    printf("\n=== [PHASE 2 TEST 3] kv260_gc_dp_scaler 2-BRAM (4-Line) Direct-DDR4 1080p60 ===\n");
    std::vector<uint8_t> mem1(MEM1_SIZE, 0);
    const uint32_t xfb_off = 0x00100000u; // 1 MB into MEM1

    // Fill 640x480 YUY2 XFB with 4 vertical color bands (each 160px wide):
    //   x in [0..159]  : Pure White  (Y=235, Cb=128, Cr=128) -> RGB ~(255,255,255)
    //   x in [160..319]: Pure Red    (Y=81,  Cb=90,  Cr=240) -> RGB ~(254,0,0)
    //   x in [320..479]: Pure Green  (Y=145, Cb=54,  Cr=34)  -> RGB ~(0,255,1)
    //   x in [480..639]: Pure Blue   (Y=41,  Cb=240, Cr=110) -> RGB ~(0,0,255)
    const uint8_t bars[4][3] = {
        {235, 128, 128}, // White
        {81,   90, 240}, // Red
        {145,  54,  34}, // Green
        {41,  240, 110}, // Blue
    };
    for (int y = 0; y < 480; y++) {
        uint32_t row = xfb_off + y * 1280u;
        for (int p = 0; p < 320; p++) {
            int band = (p * 2) / 160;
            mem1[row + p * 4 + 0] = bars[band][0]; // Y0
            mem1[row + p * 4 + 1] = bars[band][1]; // Cb
            mem1[row + p * 4 + 2] = bars[band][0]; // Y1
            mem1[row + p * 4 + 3] = bars[band][2]; // Cr
        }
    }

    Vkv260_gc_dp_scaler* dp = new Vkv260_gc_dp_scaler;
    dp->clk_gc = 0; dp->rst_gc_n = 1; dp->vi_pix_ce = 0;
    dp->vi_hsync = 0; dp->vi_vsync = 0; dp->vi_de = 0; dp->vi_x = 0; dp->vi_y = 0;
    dp->vi_r = 0; dp->vi_g = 0; dp->vi_b = 0;
    dp->vi_xfb_en = 1;
    dp->vi_xfb_tfbl = xfb_off;
    dp->vi_xfb_bfbl = 0;
    dp->vi_xfb_stride = 1280;
    dp->vi_xfb_weave = 0;
    dp->vi_xfb_dbl = 0;
    dp->aud_valid = 0; dp->aud_l = 0; dp->aud_r = 0;
    dp->clk_dp = 0; dp->rst_dp = 1;
    dp->clk_aud = 0; dp->rst_aud = 1; dp->dp_aud_tready = 1;
    dp->m_axi_dp_arready = 1; dp->m_axi_dp_rvalid = 0; dp->m_axi_dp_rdata = 0;
    dp->m_axi_dp_rlast = 0; dp->m_axi_dp_rid = 0; dp->m_axi_dp_rresp = 0;

    bool burst_active = false;
    uint32_t burst_addr = 0;
    int burst_rem = 0;
    bool aperture_ok = true;
    uint64_t total_ar = 0, total_beats = 0;

    auto step_dp = [&]() {
        dp->clk_dp = 0; dp->eval();
        bool r_hs  = dp->m_axi_dp_rvalid  && dp->m_axi_dp_rready;
        bool ar_hs = dp->m_axi_dp_arvalid && dp->m_axi_dp_arready;
        uint32_t ar_a = dp->m_axi_dp_araddr;
        int      ar_l = int(dp->m_axi_dp_arlen) + 1;

        dp->clk_dp = 1; dp->eval();

        if (r_hs) {
            total_beats++;
            if (burst_rem <= 1) {
                dp->m_axi_dp_rvalid = 0;
                dp->m_axi_dp_rlast  = 0;
                burst_active = false;
            } else {
                burst_rem--;
                burst_addr += 8u;
                uint64_t v = 0;
                uint32_t off = (burst_addr - DDR_BASE) & ~7u;
                if (off + 8u <= MEM1_SIZE) memcpy(&v, mem1.data() + off, 8);
                dp->m_axi_dp_rdata  = v;
                dp->m_axi_dp_rlast  = (burst_rem == 1) ? 1 : 0;
            }
        }
        if (ar_hs && !burst_active) {
            total_ar++;
            if (ar_a < DDR_BASE || ar_a >= DDR_BASE + MEM1_SIZE) {
                aperture_ok = false;
                fprintf(stderr, "APERTURE VIOLATION: 0x%08X\n", ar_a);
            }
            burst_active = true;
            burst_addr   = ar_a;
            burst_rem    = ar_l;
            uint64_t v = 0;
            uint32_t off = (burst_addr - DDR_BASE) & ~7u;
            if (off + 8u <= MEM1_SIZE) memcpy(&v, mem1.data() + off, 8);
            dp->m_axi_dp_rdata  = v;
            dp->m_axi_dp_rvalid = 1;
            dp->m_axi_dp_rlast  = (burst_rem == 1) ? 1 : 0;
        }
    };

    for (int i = 0; i < 8; i++) step_dp();
    dp->rst_dp = 0;

    // Frame 0 latches vi_xfb_en/tfbl at its VSync (line 1084), then Frame 1 scans out the full 1080p60 image!
    // Run 2 full 1080p60 frames (2 * 2200 * 1125 = 4,950,000 cycles) and check Frame 1!
    uint64_t de_count = 0;
    uint64_t pillar_nonblack = 0;
    uint64_t white_ok = 0, red_ok = 0, green_ok = 0, blue_ok = 0;
    int vs_edges = 0;
    bool prev_vs = false, prev_de = false;
    int cur_x = 0, cur_y = 0;

    for (uint64_t c = 0; c < 4950000ull + 16ull; c++) {
        step_dp();
        bool vs = dp->dp_vsync;
        bool de = dp->dp_de;
        if (vs && !prev_vs) {
            vs_edges++;
            cur_y = 0;
        }
        if (vs_edges == 1) { // Measure Frame 1 (after VSync latched XFB descriptor!)
            if (de) {
                uint64_t px = dp->dp_pixel1;
                uint8_t r = (px >> 28) & 0xFF;
                uint8_t g = (px >> 16) & 0xFF;
                uint8_t b = (px >> 4)  & 0xFF;
                de_count++;
                if (cur_x < 240 || cur_x >= 1680) {
                    if (r != 0 || g != 0 || b != 0) pillar_nonblack++;
                } else {
                    int bx = cur_x - 240; // 0..1439 -> 4 bands of 360px
                    if (bx >= 10 && bx < 350 && r > 240 && g > 240 && b > 240) white_ok++;
                    if (bx >= 370 && bx < 710 && r > 240 && g < 15  && b < 15 ) red_ok++;
                    if (bx >= 730 && bx < 1070 && r < 15  && g > 240 && b < 15 ) green_ok++;
                    if (bx >= 1090 && bx < 1430 && r < 15  && g < 15  && b > 240) blue_ok++;
                }
                cur_x++;
            } else if (prev_de) {
                cur_x = 0;
                cur_y++;
            }
        }
        prev_vs = vs;
        prev_de = de;
    }

    // Expected active pixels = 1920*1080 = 2,073,600; each 340px band * 1080 lines = 367,200!
    bool dp_ok = aperture_ok && (de_count == 1920ull * 1080ull) && (pillar_nonblack == 0) &&
                 (white_ok == 340ull * 1080ull) && (red_ok == 340ull * 1080ull) &&
                 (green_ok == 340ull * 1080ull) && (blue_ok == 340ull * 1080ull) &&
                 (total_ar >= 480ull * 40ull) && (total_beats >= 480ull * 160ull);

    printf("  [DP 1080p60] active_px=%llu (exp 2073600) pillar_err=%llu | AXI bursts=%llu beats=%llu aperture_ok=%d\n",
           (unsigned long long)de_count, (unsigned long long)pillar_nonblack,
           (unsigned long long)total_ar, (unsigned long long)total_beats, aperture_ok ? 1 : 0);
    printf("  [YUV422->RGB888 Bars] White=%llu Red=%llu Green=%llu Blue=%llu (exp 367200 each)\n",
           (unsigned long long)white_ok, (unsigned long long)red_ok,
           (unsigned long long)green_ok, (unsigned long long)blue_ok);
    printf("  [TEST 3 VERDICT]: %s\n", dp_ok ? "PASS" : "FAIL");

    delete dp;
    return dp_ok;
}


// ============================================================================
// Test 4: flipper_ai Exact Fractional 48,000.000 Hz & 32,000.000 Hz Lockstep
// ============================================================================
static bool run_ai_timing_test() {
    printf("\n=== [PHASE 2 TEST 4] flipper_ai Fractional 48 kHz & 32 kHz Lockstep ===\n");
    Vflipper_ai* ai = new Vflipper_ai;
    ai->clk = 0; ai->rst_n = 0;
    ai->mmio_req = 0; ai->mmio_we = 0; ai->mmio_off = 0; ai->mmio_wdata = 0;
    auto tick = [&]() { ai->clk = 0; ai->eval(); ai->clk = 1; ai->eval(); };

    for (int i = 0; i < 4; i++) tick();
    ai->rst_n = 1;

    // 48 kHz (AICR[6] DSPSAMPLE_RATE = 0): measure 1000 sample ticks after first tick
    uint64_t t0 = 0, t1 = 0;
    int ticks = 0;
    for (uint64_t c = 1; c <= 2000000; c++) {
        tick();
        if (ai->ai_sample_tick) {
            if (ticks == 0) t0 = c;
            ticks++;
            if (ticks == 1001) { t1 = c; break; }
        }
    }
    uint64_t cyc_48k_1000 = t1 - t0; // Exact 1000 * 1687.5 = 1,687,500 cycles!
    double hz_48k = (cyc_48k_1000 > 0) ? (81000000.0 * 1000.0 / double(cyc_48k_1000)) : 0.0;

    // Switch to 32 kHz (AICR[6] = 1, AICR[0] PSTAT = 1, AICR[1] AFR = 1 for 48k stream)
    ai->mmio_req = 1; ai->mmio_we = 1; ai->mmio_off = 0; ai->mmio_wdata = (1u << 6) | 0x3u;
    tick();
    ai->mmio_req = 0; ai->mmio_we = 0;

    t0 = 0; t1 = 0; ticks = 0;
    for (uint64_t c = 1; c <= 3000000; c++) {
        tick();
        if (ai->ai_sample_tick) {
            if (ticks == 0) t0 = c;
            ticks++;
            if (ticks == 1001) { t1 = c; break; }
        }
    }
    uint64_t cyc_32k_1000 = t1 - t0; // Exact 1000 * 2531.25 = 2,531,250 cycles!
    double hz_32k = (cyc_32k_1000 > 0) ? (81000000.0 * 1000.0 / double(cyc_32k_1000)) : 0.0;

    bool ok = (cyc_48k_1000 == 1687500ull) && (cyc_32k_1000 == 2531250ull);
    printf("  [AI 48 kHz] 1000 samples = %llu cyc -> %.6f Hz (exp 1687500 cyc / 48000.000000 Hz)\n",
           (unsigned long long)cyc_48k_1000, hz_48k);
    printf("  [AI 32 kHz] 1000 samples = %llu cyc -> %.6f Hz (exp 2531250 cyc / 32000.000000 Hz)\n",
           (unsigned long long)cyc_32k_1000, hz_32k);
    printf("  [TEST 4 VERDICT]: %s\n", ok ? "PASS" : "FAIL");
    delete ai;
    return ok;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <phase2_bench.bin>\n", argv[0]);
        return 1;
    }
    bool ok12 = run_gamecube_timing_and_ipc(argv[1]);
    bool ok3  = run_dp_scaler_test();
    bool ok4  = run_ai_timing_test();
    printf("\n=== PHASE 2 OVERALL VERDICT: %s ===\n", (ok12 && ok3 && ok4) ? "PASS" : "FAIL");
    return (ok12 && ok3 && ok4) ? 0 : 1;
}
