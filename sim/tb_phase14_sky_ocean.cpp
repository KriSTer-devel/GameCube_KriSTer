// sim/tb_phase14_sky_ocean.cpp — Phase 14 Verilator Gate: Sky Dome & Great Sea Ocean
// Tests:
//  1) Large frustum-straddling sky-dome & ocean triangles (|x|,|y| up to +/-12000) under GX_CULL_BACK/FRONT/NONE
//     (proves 32-bit signed area & edge setup fixes 17-bit multiply truncation wraparound!)
//  2) Behind-camera / w <= 0 near-plane straddling triangles (proves clamped cl_t & cw_safe
//     eliminate top-left white diagonal clipping artifact!)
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
    Vtb_phase13_gx* top;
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
    void send_bytes(const std::vector<uint8_t>& buf) {
        size_t idx = 0; int guard = 0;
        while (idx < buf.size()) {
            top->fifo_valid = 1; top->fifo_byte = buf[idx];
            top->clk = 1; top->eval();
            bool popped = (top->fifo_ready != 0);
            top->clk = 0; top->eval(); cycles++;
            if (popped) { idx++; guard = 0; }
            else if (++guard > 5000000) { printf("TIMEOUT feeding FIFO at %zu/%zu\n", idx, buf.size()); break; }
        }
        top->fifo_valid = 0; top->fifo_byte = 0;
    }
    void wait_idle(int max_cyc = 5000000) {
        for (int i = 0; i < 6; i++) tick();
        for (int i = 0; i < max_cyc; i++) { if (top->gx_idle) return; tick(); }
        printf("TIMEOUT waiting for gx_idle!\n");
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

static void push16(std::vector<uint8_t>& b, uint16_t v) { b.push_back((v >> 8) & 0xFF); b.push_back(v & 0xFF); }
static void push32(std::vector<uint8_t>& b, uint32_t v) {
    b.push_back((v >> 24) & 0xFF); b.push_back((v >> 16) & 0xFF);
    b.push_back((v >> 8) & 0xFF); b.push_back(v & 0xFF);
}
static void push_f32(std::vector<uint8_t>& b, float f) { push32(b, f2u(f)); }
static void push_bp(std::vector<uint8_t>& b, uint8_t reg, uint32_t val) {
    b.push_back(0x61); push32(b, (uint32_t(reg) << 24) | (val & 0xFFFFFFu));
}
static void push_cp(std::vector<uint8_t>& b, uint8_t reg, uint32_t val) {
    b.push_back(0x08); b.push_back(reg); push32(b, val);
}
static void push_xf(std::vector<uint8_t>& b, uint16_t addr, const std::vector<uint32_t>& vals) {
    b.push_back(0x10); push16(b, uint16_t(vals.size() - 1)); push16(b, addr);
    for (uint32_t v : vals) push32(b, v);
}

struct Vtx { float x, y, z; uint8_t r, g, b, a; };
static void push_tri(std::vector<uint8_t>& s, const Vtx& v0, const Vtx& v1, const Vtx& v2) {
    s.push_back(0x90); push16(s, 3);
    const Vtx* vs[3] = {&v0, &v1, &v2};
    for (int i = 0; i < 3; i++) {
        push_f32(s, vs[i]->x); push_f32(s, vs[i]->y); push_f32(s, vs[i]->z);
        s.push_back(vs[i]->r); s.push_back(vs[i]->g); s.push_back(vs[i]->b); s.push_back(vs[i]->a);
    }
}

static void setup_pipeline(std::vector<uint8_t>& s, uint32_t cull_hw) {
    push_xf(s, 0x0000, {
        f2u(1.0f), f2u(0.0f), f2u(0.0f), f2u(0.0f),
        f2u(0.0f), f2u(1.0f), f2u(0.0f), f2u(0.0f),
        f2u(0.0f), f2u(0.0f), f2u(1.0f), f2u(0.0f)
    });
    push_xf(s, 0x101A, {
        f2u(320.0f), f2u(-240.0f), f2u(16777215.0f),
        f2u(662.0f), f2u(582.0f),  f2u(16777215.0f)
    });
    float near = 5.0f, far = 20000.0f;
    float p4 = -near / (far - near);
    float p5 = -(far * near) / (far - near);
    push_xf(s, 0x1020, { f2u(1.0f), f2u(0.0f), f2u(1.3333333f), f2u(0.0f), f2u(p4), f2u(p5), 0u });
    push_xf(s, 0x1009, {1u});
    push_xf(s, 0x100E, {1u});
    push_xf(s, 0x1010, {1u});
    push_xf(s, 0x103F, {0u});
    // VCD: POS=DIRECT(1), CLR0=DIRECT(1)
    push_cp(s, 0x50, (1u << 9) | (1u << 13));
    push_cp(s, 0x60, 0u);
    uint32_t vat0_a = (1u << 0) | (4u << 1) | (5u << 14) | (1u << 30);
    push_cp(s, 0x70, vat0_a);
    push_bp(s, 0x00, (cull_hw & 3u) << 14); // GENMODE cull mode
    push_bp(s, 0x40, 0x000000); // Z off
    push_bp(s, 0x41, 0x000018); // color_upd=1, alpha_upd=1
    push_bp(s, 0xF3, 0x070000 | (7u << 16) | (7u << 19));
    push_bp(s, 0x20, 0x000000);
    push_bp(s, 0x21, (639u << 12) | 479u);
    push_bp(s, 0xEE, 0x000000);
    push_bp(s, 0xF1, 0x000000);
    push_bp(s, 0x28, (4u << 7));
    push_bp(s, 0xC0, (15u) | (15u << 4) | (15u << 8) | (10u << 12) | (1u << 19));
    push_bp(s, 0xC1, (7u) | (7u << 3) | (7u << 6) | (5u << 9) | (1u << 19));
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    GxHarness h;
    int pass = 0, fail = 0;

    // Sample points across sky (upper half) and ocean (lower half)
    const int pts[6][2] = {{40, 40}, {320, 60}, {600, 40}, {40, 400}, {320, 420}, {600, 400}};
    auto clear_pts = [&]() {
        for (int i = 0; i < 6; i++) h.efb_poke(pts[i][0], pts[i][1], false, 0xFF000000u);
        // Also clear top-left diagonal probe pixels
        for (int k = 0; k < 16; k++) h.efb_poke(k * 4, k * 4, false, 0xFF000000u);
        h.efb_poke(320, 240, false, 0xFF000000u);
    };

    // TEST 1: Huge Sky Dome (CW front-facing) with GX_CULL_BACK (hw=2)
    // Screen-space coords exceed +/-2000px so 17-bit multiply WOULD wrap and flip sign!
    clear_pts();
    {
        std::vector<uint8_t> s;
        setup_pipeline(s, 1u); // HW CULL_BACK
        // Huge triangle straddling frustum in upper half: sky blue (40, 150, 245)
        // With viewport ht=-240, CW in screen-space = CCW in view-space
        push_tri(s,
            {-9000.0f,  9000.0f, -1500.0f, 40, 150, 245, 255},
            { 9000.0f,  9000.0f, -1500.0f, 40, 150, 245, 255},
            {    0.0f, -9000.0f, -1500.0f, 40, 150, 245, 255}
        );
        h.send_bytes(s);
        h.wait_idle();
    }
    int sky_hits = 0;
    for (int i = 0; i < 3; i++) {
        uint32_t p = h.efb_peek(pts[i][0], pts[i][1], false);
        if ((p & 0xFFFFFFu) == 0x2896F5u) sky_hits++;
    }
    printf("[T1: Huge Sky Dome GX_CULL_BACK] sky_hits=%d/3 -> %s\n", sky_hits, sky_hits == 3 ? "PASS" : "FAIL");
    if (sky_hits == 3) pass++; else fail++;

    // TEST 2: Huge Great Sea Ocean straddling near-plane (z=+200 behind camera to z=-12000 far) with GX_CULL_NONE (hw=0)
    clear_pts();
    {
        std::vector<uint8_t> s;
        setup_pipeline(s, 0u); // HW CULL_NONE
        // Ocean teal (16, 130, 210) straddling z=+200 (behind camera, w=-200 < 0!) to z=-8000
        push_tri(s,
            {-6000.0f, -100.0f,  200.0f, 16, 130, 210, 255},
            { 6000.0f, -100.0f,  200.0f, 16, 130, 210, 255},
            {    0.0f, -100.0f, -8000.0f, 16, 130, 210, 255}
        );
        h.send_bytes(s);
        h.wait_idle();
    }
    int ocean_hits = 0;
    for (int i = 3; i < 6; i++) {
        uint32_t p = h.efb_peek(pts[i][0], pts[i][1], false);
        if ((p & 0xFFFFFFu) == 0x1082D2u) ocean_hits++;
    }
    // Verify ZERO white/ocean diagonal bleed into upper-left sky pixels (0..60, 0..60)!
    int diag_bleed = 0;
    for (int k = 0; k < 16; k++) {
        uint32_t p = h.efb_peek(k * 4, k * 4, false);
        if ((p & 0xFFFFFFu) != 0x000000u) diag_bleed++;
    }
    printf("[T2: Near-Plane Ocean Clip GX_CULL_NONE] ocean_hits=%d/3 diag_bleed=%d/16 -> %s\n",
           ocean_hits, diag_bleed, (ocean_hits == 3 && diag_bleed == 0) ? "PASS" : "FAIL");
    if (ocean_hits == 3 && diag_bleed == 0) pass++; else fail++;

    // TEST 3: Winding / Cull-Mode Symmetry (GX_CULL_BACK culls reversed huge tri; GX_CULL_FRONT draws it)
    clear_pts();
    {
        std::vector<uint8_t> s;
        setup_pipeline(s, 1u); // HW CULL_BACK: reversed winding should be culled
        push_tri(s,
            {-9000.0f,  9000.0f, -1500.0f, 255, 255, 255, 255},
            {    0.0f, -9000.0f, -1500.0f, 255, 255, 255, 255},
            { 9000.0f,  9000.0f, -1500.0f, 255, 255, 255, 255}
        );
        h.send_bytes(s);
        h.wait_idle();
    }
    uint32_t culled_px = h.efb_peek(320, 60, false) & 0xFFFFFFu;
    {
        std::vector<uint8_t> s;
        setup_pipeline(s, 2u); // HW CULL_FRONT: same reversed winding should draw!
        push_tri(s,
            {-9000.0f,  9000.0f, -1500.0f, 200, 220, 240, 255},
            {    0.0f, -9000.0f, -1500.0f, 200, 220, 240, 255},
            { 9000.0f,  9000.0f, -1500.0f, 200, 220, 240, 255}
        );
        h.send_bytes(s);
        h.wait_idle();
    }
    uint32_t drawn_px = h.efb_peek(320, 60, false) & 0xFFFFFFu;
    bool t3 = (culled_px == 0x000000u) && (drawn_px == 0xC8DCF0u);
    printf("[T3: Huge Tri Cull Symmetry] back_culled=%06X front_drawn=%06X -> %s\n",
           culled_px, drawn_px, t3 ? "PASS" : "FAIL");
    if (t3) pass++; else fail++;

    // TEST 4: Behind-camera white triangle (all z > 0, w < 0) -> must clip completely with 0 pixels drawn!
    clear_pts();
    {
        std::vector<uint8_t> s;
        setup_pipeline(s, 0u);
        push_tri(s,
            {-500.0f,  500.0f, 100.0f, 255, 255, 255, 255},
            { 500.0f,  500.0f, 100.0f, 255, 255, 255, 255},
            {   0.0f, -500.0f, 100.0f, 255, 255, 255, 255}
        );
        h.send_bytes(s);
        h.wait_idle();
    }
    int behind_bleed = 0;
    for (int k = 0; k < 16; k++) {
        if ((h.efb_peek(k * 4, k * 4, false) & 0xFFFFFFu) != 0) behind_bleed++;
    }
    if ((h.efb_peek(320, 240, false) & 0xFFFFFFu) != 0) behind_bleed++;
    printf("[T4: All-Behind-Camera Clip] bleed=%d -> %s\n", behind_bleed, behind_bleed == 0 ? "PASS" : "FAIL");
    if (behind_bleed == 0) pass++; else fail++;

    printf("Phase 14 Sky/Ocean Gate: PASS=%d FAIL=%d cycles=%llu\n", pass, fail, (unsigned long long)h.cycles);
    return fail ? 1 : 0;
}

