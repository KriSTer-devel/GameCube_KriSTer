// sim/tb_phase15_sky_ocean.cpp — Phase 15 Verilator Gate:
// Tests GameCube NDC [-w, 0] projection + far-plane z=-w sky dome quad (vr_sky)
// + d_a_sea ocean quad with GX_CULL_BACK + BP 0xFE (BPMEM_BP_MASK) masked BP 0x41
// (GXSetAlphaUpdate(GX_FALSE)) & masked BP 0xF6 (TEV_KSEL) + TEV KCOLOR + INDTEX.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>
#include "Vtb_phase13_gx.h"
#include "verilated.h"

static uint32_t f2u(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }

class GxHarness {
public:
    Vtb_phase13_gx *top;
    uint64_t cycles = 0;
    GxHarness() {
        top = new Vtb_phase13_gx;
        top->clk = 0; top->rst_n = 0;
        top->fifo_valid = 0; top->fifo_byte = 0;
        top->cpu_efb_req = 0; top->cpu_efb_we = 0; top->cpu_efb_addr = 0; top->cpu_efb_wdata = 0;
        top->mem_wr_en = 0; top->mem_wr_waddr = 0; top->mem_wr_wdata = 0;
        for (int i = 0; i < 8; i++) tick();
        top->rst_n = 1;
        for (int i = 0; i < 4; i++) tick();
    }
    ~GxHarness() { delete top; }
    void tick() { top->clk = 1; top->eval(); top->clk = 0; top->eval(); cycles++; }
    void send_bytes(const std::vector<uint8_t> &buf) {
        size_t idx = 0; int guard = 0;
        while (idx < buf.size()) {
            top->fifo_valid = 1; top->fifo_byte = buf[idx];
            top->clk = 1; top->eval();
            bool popped = (top->fifo_ready != 0);
            top->clk = 0; top->eval(); cycles++;
            if (popped) { idx++; guard = 0; }
            else if (++guard > 5000000) { printf("TIMEOUT FIFO\n"); break; }
        }
        top->fifo_valid = 0; top->fifo_byte = 0;
    }
    void wait_idle(int max_cyc = 25000000) {
        for (int i = 0; i < 6; i++) tick();
        for (int i = 0; i < max_cyc; i++) { if (top->gx_idle) return; tick(); }
        printf("TIMEOUT gx_idle\n");
    }
    void efb_poke(uint32_t x, uint32_t y, bool is_z, uint32_t val) {
        top->cpu_efb_req = 1; top->cpu_efb_we = 1;
        top->cpu_efb_addr = (is_z ? (1u << 22) : 0u) | ((y & 0x3FFu) << 12) | ((x & 0x3FFu) << 2);
        top->cpu_efb_wdata = val;
        for (int i = 0; i < 100; i++) {
            top->clk = 1; top->eval(); bool rdy = (top->cpu_efb_ready != 0);
            top->clk = 0; top->eval(); cycles++; if (rdy) break;
        }
        top->cpu_efb_req = 0; top->cpu_efb_we = 0; tick();
    }
    uint32_t efb_peek(uint32_t x, uint32_t y, bool is_z) {
        top->cpu_efb_req = 1; top->cpu_efb_we = 0;
        top->cpu_efb_addr = (is_z ? (1u << 22) : 0u) | ((y & 0x3FFu) << 12) | ((x & 0x3FFu) << 2);
        uint32_t res = 0;
        for (int i = 0; i < 100; i++) {
            top->clk = 1; top->eval(); bool rdy = (top->cpu_efb_ready != 0);
            if (rdy) res = top->cpu_efb_rdata;
            top->clk = 0; top->eval(); cycles++;
            if (rdy) { top->cpu_efb_req = 0; tick(); return res; }
        }
        top->cpu_efb_req = 0; return res;
    }
};

static void push16(std::vector<uint8_t> &b, uint16_t v) { b.push_back(v >> 8); b.push_back(v & 0xFF); }
static void push32(std::vector<uint8_t> &b, uint32_t v) {
    b.push_back((v >> 24) & 0xFF); b.push_back((v >> 16) & 0xFF);
    b.push_back((v >> 8) & 0xFF);  b.push_back(v & 0xFF);
}
static void push_f32(std::vector<uint8_t> &b, float f) { push32(b, f2u(f)); }
static void push_bp(std::vector<uint8_t> &b, uint8_t reg, uint32_t val) {
    b.push_back(0x61); push32(b, ((uint32_t)reg << 24) | (val & 0xFFFFFFu));
}
static void push_cp(std::vector<uint8_t> &b, uint8_t reg, uint32_t val) {
    b.push_back(0x08); b.push_back(reg); push32(b, val);
}
static void push_xf(std::vector<uint8_t> &b, uint16_t addr, const std::vector<uint32_t> &words) {
    b.push_back(0x10); push16(b, (uint16_t)(words.size() - 1)); push16(b, addr);
    for (uint32_t w : words) push32(b, w);
}

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    GxHarness h;
    int fails = 0;

    // Clear test pixels to black + far Z (0xFFFFFF)
    for (uint32_t y = 100; y <= 380; y += 20)
        for (uint32_t x = 160; x <= 480; x += 20) {
            h.efb_poke(x, y, false, 0xFF000000u);
            h.efb_poke(x, y, true,  0x00FFFFFFu);
        }

    std::vector<uint8_t> cmd;

    // Setup GameCube perspective projection: fovY=60, aspect=640/480, near=5.0, far=100000.0
    float near_z = 5.0f, far_z = 100000.0f;
    float p0 = 1.0f / (std::tan(30.0f * 3.14159265f / 180.0f) * (640.0f / 480.0f));
    float p2 = 1.0f / std::tan(30.0f * 3.14159265f / 180.0f);
    float p4 = -near_z / (far_z - near_z);
    float p5 = -(far_z * near_z) / (far_z - near_z);

    // Identity ModelView matrix 0 (XF 0x0000..0x000B)
    push_xf(cmd, 0x0000, {
        f2u(1.0f), f2u(0.0f), f2u(0.0f), f2u(0.0f),
        f2u(0.0f), f2u(1.0f), f2u(0.0f), f2u(0.0f),
        f2u(0.0f), f2u(0.0f), f2u(1.0f), f2u(0.0f)
    });
    // Viewport: wd=320, ht=-240, zrange=16777215, xorig=662, yorig=582, zfar=16777215
    push_xf(cmd, 0x101A, {
        f2u(320.0f), f2u(-240.0f), f2u(16777215.0f),
        f2u(662.0f), f2u(582.0f),  f2u(16777215.0f)
    });
    // Projection (XF 0x1020..0x1026): Perspective (0)
    push_xf(cmd, 0x1020, { f2u(p0), f2u(0.0f), f2u(p2), f2u(0.0f), f2u(p4), f2u(p5), 0u });

    // CP VCD: POS=DIRECT (bits 10:9 = 1)
    push_cp(cmd, 0x50, (1u << 9));
    push_cp(cmd, 0x60, 0);
    // VAT0: POS_XYZ (bit0=1), POS_F32 (bits 3:1=4)
    push_cp(cmd, 0x70, 1u | (4u << 1));
    push_cp(cmd, 0x80, 0);
    push_cp(cmd, 0x90, 0);

    // BP: Scissor 0..639, 0..479 (with +342 offset -> 342..981, 342..821)
    push_bp(cmd, 0x20, ((342u + 260u) << 12) | (342u + 100u));
    push_bp(cmd, 0x21, ((342u + 380u) << 12) | (342u + 380u));
    push_bp(cmd, 0x59, (171u << 10) | 171u);
    // BP_GENMODE: 1 TEV stage (0), GX_CULL_BACK (hw=1 -> bits 15:14 = 1)
    push_bp(cmd, 0x00, (1u << 14));
    // BP_ZMODE: Z_EN=1, Z_FUNC=LEQUAL (3), Z_UPD=1
    push_bp(cmd, 0x40, 0x000017u);
    // BP_BLEND: color_update=1 (bit3), alpha_update=1 (bit4), blend=0
    push_bp(cmd, 0x41, 0x000018u);

    // === CRITICAL PHASE 15 TEST: BP 0xFE (BPMEM_BP_MASK) ===
    // Simulate J3D GXSetAlphaUpdate(GX_FALSE): mask = 0x000010 (bit4 ONLY), val = 0x000000!
    // WITHOUT BP 0xFE support, this wipes bit3 (color_update=0) and turns vr_sky BLACK!
    push_bp(cmd, 0xFE, 0x000010u);
    push_bp(cmd, 0x41, 0x000000u);

    // Set TEV KCOLOR0 = Wind Waker Sky Blue (R=0x38, G=0x98, B=0xF8, A=0xFF)
    push_bp(cmd, 0xE0, (1u << 23) | (0xFFu << 12) | 0x38u);
    push_bp(cmd, 0xE1, (1u << 23) | (0x98u << 12) | 0xF8u);

    // Use BP 0xFE to set ONLY kc_sel0 = 12 (KCOLOR0_RGB) in TEV_KSEL0 (0xF6) without wiping swap table!
    push_bp(cmd, 0xFE, 0x0001F0u);
    push_bp(cmd, 0xF6, (12u << 4));

    // TEV Stage 0: output = D = KONST (14), clamp=1, dest=CPREV(0)
    // cenv: a=15(0), b=15(0), c=15(0), d=14(KONST), clamp=1(bit19)
    push_bp(cmd, 0xC0, (1u << 19) | (15u << 12) | (15u << 8) | (15u << 4) | 14u);
    // aenv: a=7(0), b=7(0), c=7(0), d=6(KONST_A), clamp=1(bit19)
    push_bp(cmd, 0xC1, (1u << 19) | (7u << 13) | (7u << 10) | (7u << 7) | (6u << 4));

    // Draw Far-Plane Sky Dome Quad (vr_sky) at z = -99999.0 (near far plane, NDC z ≈ 0.0 -> z24 ≈ 0xFFFFFF)
    // CW in screen space (x right, y down -> y_eye up so top-left=(-X,+Y), top-right=(+X,+Y), bot-right=(+X,-Y), bot-left=(-X,-Y))
    cmd.push_back(0x80); // GX_QUADS | VAT0
    push16(cmd, 4);
    float sky_z = -99999.0f;
    float sky_s = 120000.0f;
    push_f32(cmd, -sky_s); push_f32(cmd,  sky_s); push_f32(cmd, sky_z);
    push_f32(cmd,  sky_s); push_f32(cmd,  sky_s); push_f32(cmd, sky_z);
    push_f32(cmd,  sky_s); push_f32(cmd, -sky_s); push_f32(cmd, sky_z);
    push_f32(cmd, -sky_s); push_f32(cmd, -sky_s); push_f32(cmd, sky_z);

    h.send_bytes(cmd); h.wait_idle(); printf("After sky: cycles=%llu, sky_px=0x%06X\n", (unsigned long long)h.cycles, h.efb_peek(320,120,false)&0xFFFFFFu); cmd.clear();
    // Now draw Great Sea Ocean Quad (d_a_sea) in lower half with KCOLOR1 = Deep Ocean Blue (0x10, 0x58, 0xD0)
    push_bp(cmd, 0xE2, (1u << 23) | (0xFFu << 12) | 0x10u);
    push_bp(cmd, 0xE3, (1u << 23) | (0x58u << 12) | 0xD0u);
    push_bp(cmd, 0xFE, 0x0001F0u);
    push_bp(cmd, 0xF6, (13u << 4)); // KCOLOR1_RGB

    cmd.push_back(0x80); // GX_QUADS | VAT0
    push16(cmd, 4);
    float sea_z = -500.0f;
    push_f32(cmd, -600.0f); push_f32(cmd,    0.0f); push_f32(cmd, sea_z);
    push_f32(cmd,  600.0f); push_f32(cmd,    0.0f); push_f32(cmd, sea_z);
    push_f32(cmd,  600.0f); push_f32(cmd, -600.0f); push_f32(cmd, sea_z);
    push_f32(cmd, -600.0f); push_f32(cmd, -600.0f); push_f32(cmd, sea_z);

    h.send_bytes(cmd);
    h.wait_idle();

    uint32_t sky_px = h.efb_peek(320, 120, false) & 0xFFFFFFu;
    uint32_t sea_px = h.efb_peek(320, 360, false) & 0xFFFFFFu;
    printf("Sky pixel (320,120) = 0x%06X (expected 0x3898F8)\n", sky_px);
    printf("Sea pixel (320,360) = 0x%06X (expected 0x1058D0)\n", sea_px);

    if (sky_px != 0x3898F8u) { printf("FAIL: Sky pixel mismatch!\n"); fails++; }
    else printf("[PASS] Far-plane vr_sky quad + BP 0xFE masked CMODE0 & KSEL rendered Sky Blue!\n");

    if (sea_px != 0x1058D0u) { printf("FAIL: Sea pixel mismatch!\n"); fails++; }
    else printf("[PASS] d_a_sea ocean quad + BP 0xFE masked KSEL1 rendered Ocean Blue!\n");

    if (fails == 0) printf("ALL PHASE 15 SKY/OCEAN GATES PASSED!\n");
    else printf("PHASE 15 SKY/OCEAN FAILED (%d errors)\n", fails);
    return fails ? 1 : 0;
}
