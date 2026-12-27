// tb_phase13_gx.cpp — Verilator Testbench for Phase 13 GX Sky Dome & Great Sea Ocean Fixes
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>
#include <algorithm>
#include "Vtb_phase13_gx.h"
#include "verilated.h"

static uint32_t f2u(float f) {
    uint32_t u;
    std::memcpy(&u, &f, 4);
    return u;
}

class GxHarness {
public:
    Vtb_phase13_gx* top;
    uint64_t cycles = 0;

    GxHarness() {
        top = new Vtb_phase13_gx;
        top->clk = 0;
        top->rst_n = 0;
        top->fifo_valid = 0;
        top->fifo_byte = 0;
        top->cpu_efb_req = 0;
        top->cpu_efb_we = 0;
        top->cpu_efb_addr = 0;
        top->cpu_efb_wdata = 0;
        top->mem_wr_en = 0;
        top->mem_wr_waddr = 0;
        top->mem_wr_wdata = 0;
        for (int i = 0; i < 8; i++) tick();
        top->rst_n = 1;
        for (int i = 0; i < 4; i++) tick();
    }

    ~GxHarness() { delete top; }

    void tick() {
        top->clk = 1; top->eval();
        top->clk = 0; top->eval();
        cycles++;
    }

    void mem_write32(uint32_t byte_addr, uint32_t val) {
        top->mem_wr_en = 1;
        top->mem_wr_waddr = (byte_addr >> 2) & 0x3FFFF;
        top->mem_wr_wdata = val;
        tick();
        top->mem_wr_en = 0;
    }

    void send_bytes(const std::vector<uint8_t>& buf) {
        size_t idx = 0;
        int guard = 0;
        while (idx < buf.size()) {
            top->fifo_valid = 1;
            top->fifo_byte = buf[idx];
            top->clk = 1; top->eval();
            bool popped = (top->fifo_ready != 0);
            top->clk = 0; top->eval();
            cycles++;
            if (popped) { idx++; guard = 0; }
            else if (++guard > 2000000) {
                printf("TIMEOUT feeding FIFO at byte %zu / %zu\n", idx, buf.size());
                break;
            }
        }
        top->fifo_valid = 0;
        top->fifo_byte = 0;
    }

    void wait_idle(int max_cyc = 2000000) {
        for (int i = 0; i < 6; i++) tick();
        for (int i = 0; i < max_cyc; i++) {
            if (top->gx_idle) return;
            tick();
        }
        printf("TIMEOUT waiting for gx_idle!\n");
    }

    void efb_poke(uint32_t x, uint32_t y, bool is_z, uint32_t val) {
        top->cpu_efb_req = 1;
        top->cpu_efb_we = 1;
        top->cpu_efb_addr = (is_z ? (1u << 22) : 0u) | ((y & 0x3FFu) << 12) | ((x & 0x3FFu) << 2);
        top->cpu_efb_wdata = val;
        for (int i = 0; i < 100; i++) {
            top->clk = 1; top->eval();
            bool rdy = (top->cpu_efb_ready != 0);
            top->clk = 0; top->eval();
            cycles++;
            if (rdy) break;
        }
        top->cpu_efb_req = 0;
        top->cpu_efb_we = 0;
        tick();
    }

    uint32_t efb_peek(uint32_t x, uint32_t y, bool is_z) {
        top->cpu_efb_req = 1;
        top->cpu_efb_we = 0;
        top->cpu_efb_addr = (is_z ? (1u << 22) : 0u) | ((y & 0x3FFu) << 12) | ((x & 0x3FFu) << 2);
        uint32_t res = 0;
        for (int i = 0; i < 100; i++) {
            top->clk = 1; top->eval();
            bool rdy = (top->cpu_efb_ready != 0);
            if (rdy) res = top->cpu_efb_rdata;
            top->clk = 0; top->eval();
            cycles++;
            if (rdy) {
                top->cpu_efb_req = 0;
                tick();
                return res;
            }
        }
        top->cpu_efb_req = 0;
        return res;
    }
};

// GX FIFO Stream Builder Helpers
static void push16(std::vector<uint8_t>& b, uint16_t v) {
    b.push_back((v >> 8) & 0xFF);
    b.push_back(v & 0xFF);
}
static void push32(std::vector<uint8_t>& b, uint32_t v) {
    b.push_back((v >> 24) & 0xFF);
    b.push_back((v >> 16) & 0xFF);
    b.push_back((v >> 8) & 0xFF);
    b.push_back(v & 0xFF);
}
static void push_f32(std::vector<uint8_t>& b, float f) { push32(b, f2u(f)); }
static void push_bp(std::vector<uint8_t>& b, uint8_t reg, uint32_t val) {
    b.push_back(0x61);
    push32(b, (uint32_t(reg) << 24) | (val & 0xFFFFFFu));
}
static void push_cp(std::vector<uint8_t>& b, uint8_t reg, uint32_t val) {
    b.push_back(0x08);
    b.push_back(reg);
    push32(b, val);
}
static void push_xf(std::vector<uint8_t>& b, uint16_t addr, const std::vector<uint32_t>& vals) {
    b.push_back(0x10);
    push16(b, uint16_t(vals.size() - 1));
    push16(b, addr);
    for (uint32_t v : vals) push32(b, v);
}

// Convert FP32 -> 20-bit Flipper fog float {sign[19], exp[18:11], mant[10:0]}
static uint32_t fp32_to_fog20(float f) {
    uint32_t u = f2u(f);
    return (u >> 12) & 0xFFFFFu;
}

// Push common 3D perspective pipeline setup (identity MV, persp near=5 far=10000, 640x480 VP)
static void setup_3d_pipeline(std::vector<uint8_t>& s) {
    // Identity Pos Matrix 0 (XF 0x0000..0x000B)
    push_xf(s, 0x0000, {
        f2u(1.0f), f2u(0.0f), f2u(0.0f), f2u(0.0f),
        f2u(0.0f), f2u(1.0f), f2u(0.0f), f2u(0.0f),
        f2u(0.0f), f2u(0.0f), f2u(1.0f), f2u(0.0f)
    });
    // Identity Tex Matrix 60 (XF 0x00F0..0x00FB)
    push_xf(s, 0x00F0, {
        f2u(1.0f), f2u(0.0f), f2u(0.0f), f2u(0.0f),
        f2u(0.0f), f2u(1.0f), f2u(0.0f), f2u(0.0f),
        f2u(0.0f), f2u(0.0f), f2u(1.0f), f2u(0.0f)
    });
    // Viewport: wd=320, ht=-240, zrange=16777215, xorig=662, yorig=582, zfar=16777215
    push_xf(s, 0x101A, {
        f2u(320.0f), f2u(-240.0f), f2u(16777215.0f),
        f2u(662.0f), f2u(582.0f),  f2u(16777215.0f)
    });
    // Perspective projection: near=5, far=10000, fov=90 deg (fx=1.0, fy=1.333333)
    float near = 5.0f, far = 10000.0f;
    float p4 = -near / (far - near);
    float p5 = -(far * near) / (far - near);
    push_xf(s, 0x1020, {
        f2u(1.0f), f2u(0.0f), f2u(1.3333333f), f2u(0.0f),
        f2u(p4), f2u(p5), 0u // 0 = perspective
    });
    // Color channel 0: matsrc=vertex (bit0=1), lighting off (bit1=0)
    push_xf(s, 0x1009, {1u}); // num_chans = 1
    push_xf(s, 0x100E, {1u}); // col0_ctrl: matsrc=vtx
    push_xf(s, 0x1010, {1u}); // alp0_ctrl: matsrc=vtx
    push_xf(s, 0x103F, {1u}); // num_texgens = 1
    // TexGen 0: regular 2x4 from TEX0 (src=4 -> bits[10:7]=4)
    push_xf(s, 0x1040, {(4u << 7)});

    // VCD: POS=DIRECT(1) [10:9], CLR0=DIRECT(1) [14:13], TEX0=DIRECT(1) hi[1:0]
    push_cp(s, 0x50, (1u << 9) | (1u << 13));
    push_cp(s, 0x60, 1u);
    // VAT0_A: POS XYZ(1), F32(4), CLR0 RGBA8(5), TEX0 ST(1), F32(4), ByteDequant=1 (bit30)
    uint32_t vat0_a = (1u << 0) | (4u << 1) | (5u << 14) | (1u << 21) | (4u << 22) | (1u << 30);
    push_cp(s, 0x70, vat0_a);

    // BP: Z off, Blend off, color_update=1, alpha_update=1, AlphaTest ALWAYS
    push_bp(s, 0x40, 0x000000); // ZMODE: z_enable=0
    push_bp(s, 0x41, 0x000018); // BLEND: color_upd=1, alpha_upd=1
    push_bp(s, 0xF3, 0x070000 | (7u << 16) | (7u << 19)); // ALPHACOMP: ALWAYS & ALWAYS
    push_bp(s, 0x20, 0x000000); // SCISSOR TL (x=0,y=0)
    push_bp(s, 0x21, (639u << 12) | 479u); // SCISSOR BR (x=639,y=479)
    push_bp(s, 0xEE, 0x000000);
    push_bp(s, 0xF1, 0x000000); // FOG OFF
    // TEV stage 0: PASSCLR (d = RASC=10, a=b=c=15 ZERO), clamp=1
    push_bp(s, 0x28, (4u << 7)); // TREF0: tex_en=0, ras_chan=COLOR0A0(4)
    push_bp(s, 0xC0, (15u) | (15u << 4) | (15u << 8) | (10u << 12) | (1u << 19));
    push_bp(s, 0xC1, (7u) | (7u << 3) | (7u << 6) | (5u << 9) | (1u << 19)); // d=RASA(5)
    push_bp(s, 0x10, 0x000000); // IND_CMD[0] off
}

struct Vtx {
    float x, y, z;
    uint8_t r, g, b, a;
    float u, v;
};

static void push_tri(std::vector<uint8_t>& s, const Vtx& v0, const Vtx& v1, const Vtx& v2) {
    s.push_back(0x90); // GX_TRIANGLES | VAT 0
    push16(s, 3);
    const Vtx* vs[3] = {&v0, &v1, &v2};
    for (int i = 0; i < 3; i++) {
        push_f32(s, vs[i]->x);
        push_f32(s, vs[i]->y);
        push_f32(s, vs[i]->z);
        s.push_back(vs[i]->r);
        s.push_back(vs[i]->g);
        s.push_back(vs[i]->b);
        s.push_back(vs[i]->a);
        push_f32(s, vs[i]->u);
        push_f32(s, vs[i]->v);
    }
}

// Helper: write a 64x64 RGB565 texture into MEM1 (4x4 tiles, 32 bytes/tile)
// Left half (x < 32) = color_l, Right half (x >= 32) = color_r
static void load_split_rgb565_64x64(GxHarness& h, uint32_t base_addr, uint16_t col_l, uint16_t col_r) {
    for (int ty = 0; ty < 16; ty++) {
        for (int tx = 0; tx < 16; tx++) {
            uint16_t c = (tx < 8) ? col_l : col_r;
            uint32_t w = (uint32_t(c) << 16) | c;
            uint32_t tile_addr = base_addr + (ty * 16 + tx) * 32;
            for (int wi = 0; wi < 8; wi++) {
                h.mem_write32(tile_addr + wi * 4, w);
            }
        }
    }
}

// Helper: write a 16x16 RGBA8 indirect bump texture into MEM1 (4x4 tiles, 64 bytes/tile)
// Constant (A=s_val, B=t_val, G=u_val)
static void load_const_rgba8_16x16(GxHarness& h, uint32_t base_addr, uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    uint32_t ar_w = (uint32_t(a) << 24) | (uint32_t(r) << 16) | (uint32_t(a) << 8) | r;
    uint32_t gb_w = (uint32_t(g) << 24) | (uint32_t(b) << 16) | (uint32_t(g) << 8) | b;
    for (int t = 0; t < 16; t++) {
        uint32_t tile_addr = base_addr + t * 64;
        for (int wi = 0; wi < 8; wi++) h.mem_write32(tile_addr + wi * 4, ar_w);
        for (int wi = 0; wi < 8; wi++) h.mem_write32(tile_addr + 32 + wi * 4, gb_w);
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    GxHarness h;
    int pass = 0, fail = 0;

    // -------------------------------------------------------------------------
    // TEST (a): BP_GENMODE[15:14] cm2hw[] = {0, 2, 1, 3}
    //   GX_CULL_BACK (2'd1) renders CW sky/ocean, culls CCW
    //   GX_CULL_FRONT (2'd2) renders CCW, culls CW
    // -------------------------------------------------------------------------
    {
        h.efb_poke(320, 240, false, 0xFF000000);
        h.efb_poke(360, 240, false, 0xFF000000);
        std::vector<uint8_t> s;
        setup_3d_pipeline(s);
        push_bp(s, 0x20, (300u << 12) | 220u); // Scissor [x=300..380, y=220..260]
        push_bp(s, 0x21, (380u << 12) | 260u);

        // BP_GENMODE[15:14] = 2'd1 (HW CULL_BACK = GXSetCullMode(GX_CULL_BACK))
        push_bp(s, 0x00, (1u << 14) | 1u); // cull=1(BACK), num_texgens=1
        // CW front-facing sky-blue triangle covering (320,240):
        // At z=-100: x=-20..+20 -> sx=256..384, y=+15..-15 -> sy=192..288
        // CW in +X right, +Y down: top-left(-20,+15) -> top-right(+20,+15) -> bottom(0,-15)
        Vtx cw0 = {-20.0f, +15.0f, -100.0f,  40, 140, 240, 255, 0, 0};
        Vtx cw1 = {+20.0f, +15.0f, -100.0f,  40, 140, 240, 255, 0, 0};
        Vtx cw2 = {  0.0f, -15.0f, -100.0f,  40, 140, 240, 255, 0, 0};
        push_tri(s, cw0, cw1, cw2);
        // Overlapping CCW back-facing RED triangle (must be CULLED!)
        Vtx ccw0 = {-20.0f, +15.0f, -100.0f, 255, 0, 0, 255, 0, 0};
        Vtx ccw1 = {  0.0f, -15.0f, -100.0f, 255, 0, 0, 255, 0, 0};
        Vtx ccw2 = {+20.0f, +15.0f, -100.0f, 255, 0, 0, 255, 0, 0};
        push_tri(s, ccw0, ccw1, ccw2);

        // Now BP_GENMODE[15:14] = 2'd2 (HW CULL_FRONT = GXSetCullMode(GX_CULL_FRONT))
        push_bp(s, 0x00, (2u << 14) | 1u); // cull=2(FRONT)
        // CW front-facing YELLOW triangle covering (320,240) (must be CULLED!)
        Vtx y0 = {-20.0f, +15.0f, -100.0f, 255, 255, 0, 255, 0, 0};
        Vtx y1 = {+20.0f, +15.0f, -100.0f, 255, 255, 0, 255, 0, 0};
        Vtx y2 = {  0.0f, -15.0f, -100.0f, 255, 255, 0, 255, 0, 0};
        push_tri(s, y0, y1, y2);
        // CCW back-facing ocean-cyan triangle covering (360,240) (must RENDER!)
        Vtx oc0 = {  0.0f, +15.0f, -100.0f, 20, 180, 220, 255, 0, 0};
        Vtx oc1 = {+15.0f, -15.0f, -100.0f, 20, 180, 220, 255, 0, 0};
        Vtx oc2 = {+30.0f, +15.0f, -100.0f, 20, 180, 220, 255, 0, 0};
        push_tri(s, oc0, oc1, oc2);

        h.send_bytes(s);
        h.wait_idle();

        uint32_t p_sky = h.efb_peek(320, 240, false);
        uint32_t p_oc  = h.efb_peek(360, 240, false);
        uint8_t sr = (p_sky >> 16) & 0xFF, sg = (p_sky >> 8) & 0xFF, sb = p_sky & 0xFF;
        uint8_t or_ = (p_oc >> 16) & 0xFF, og = (p_oc >> 8) & 0xFF, ob = p_oc & 0xFF;
        bool ok = (sr == 40 && sg == 140 && sb == 240) && (or_ == 20 && og == 180 && ob == 220);
        printf("[Test a: HW CullMode cm2hw] sky=(%u,%u,%u) oc=(%u,%u,%u) -> %s\n",
               sr, sg, sb, or_, og, ob, ok ? "PASS" : "FAIL");
        ok ? pass++ : fail++;
    }

    // -------------------------------------------------------------------------
    // TEST (b): Perspective Fog Denominator (b_mag - (z >> b_shift)) Exact Match
    // -------------------------------------------------------------------------
    {
        h.efb_poke(320, 240, false, 0xFF000000);
        std::vector<uint8_t> s;
        setup_3d_pipeline(s);
        push_bp(s, 0x20, (316u << 12) | 236u);
        push_bp(s, 0x21, (324u << 12) | 244u);
        push_bp(s, 0x00, (1u << 14) | 1u); // GX_CULL_BACK

        // Authentic Dolphin SDK GXSetFog(GX_FOG_PERSP_LIN, startz=1000, endz=6000, near=5, far=10000)
        float near = 5.0f, far = 10000.0f, startz = 1000.0f, endz = 6000.0f;
        float A = (far * near) / ((far - near) * (endz - startz));
        float B = far / (far - near);
        float C = startz / (endz - startz);
        int b_expn = 1;
        float B_mant = B;
        while (B_mant > 1.0f) { B_mant *= 0.5f; b_expn++; }
        uint32_t b_mag = (uint32_t)(B_mant * 8388638.0f);
        float A_f = A / (float)(1 << b_expn);

        push_bp(s, 0xEE, fp32_to_fog20(A_f));               // FOG_PARAM0 = A_f
        push_bp(s, 0xEF, b_mag & 0xFFFFFFu);                // FOG_PARAM1 = b_mag
        push_bp(s, 0xF0, b_expn & 0x1Fu);                   // FOG_PARAM2 = b_shift
        push_bp(s, 0xF1, (2u << 21) | fp32_to_fog20(C));    // FOG_PARAM3 = PERSP_LIN (fsel=2, ortho=0) | C
        push_bp(s, 0xF2, (160u << 16) | (210u << 8) | 245u);// FOG_COLOR = (160, 210, 245)

        // Flat triangle at vz = -3500 (exact midpoint of [1000, 6000] -> fog_factor = 0.50 -> 128/255)
        // Base color (0, 60, 120) -> blended with (160, 210, 245) at 50% => (80, 135, 182)
        Vtx f0 = {-500.0f, +500.0f, -3500.0f, 0, 60, 120, 255, 0, 0};
        Vtx f1 = {+500.0f, +500.0f, -3500.0f, 0, 60, 120, 255, 0, 0};
        Vtx f2 = {   0.0f, -500.0f, -3500.0f, 0, 60, 120, 255, 0, 0};
        push_tri(s, f0, f1, f2);

        h.send_bytes(s);
        h.wait_idle();

        uint32_t p = h.efb_peek(320, 240, false);
        int pr = (p >> 16) & 0xFF, pg = (p >> 8) & 0xFF, pb = p & 0xFF;
        bool ok = (std::abs(pr - 80) <= 4) && (std::abs(pg - 135) <= 4) && (std::abs(pb - 182) <= 4);
        printf("[Test b: Persp Fog] rgb=(%d,%d,%d) expected~(80,135,182) -> %s\n",
               pr, pg, pb, ok ? "PASS" : "FAIL");
        ok ? pass++ : fail++;
    }

    // -------------------------------------------------------------------------
    // TEST (c): Q20.4 Repeating Texcoords Beyond +/-2048 Texels Without Pinning
    // -------------------------------------------------------------------------
    {
        // Load 64x64 split RGB565 texture at MEM1 0x10000:
        // Left (u%64 < 32) = Blue (0, 96, 248) = 0x031F, Right (u%64 >= 32) = Green (0, 240, 64) = 0x0788
        load_split_rgb565_64x64(h, 0x10000, 0x031F, 0x0788);
        h.efb_poke(304, 240, false, 0xFF000000);
        h.efb_poke(336, 240, false, 0xFF000000);
        h.efb_poke(304, 250, false, 0xFF000000);
        h.efb_poke(336, 250, false, 0xFF000000);

        std::vector<uint8_t> s;
        setup_3d_pipeline(s);
        push_bp(s, 0x20, (296u << 12) | 236u);
        push_bp(s, 0x21, (344u << 12) | 254u);
        push_bp(s, 0x00, (1u << 14) | 1u); // GX_CULL_BACK, 1 texgen
        // Texture Map 0: 64x64 RGB565 (fmt=4), REPEAT S/T (mode0=0x05), nearest, base=0x10000>>5=0x800
        push_bp(s, 0x66, 0x000000); // TEX_INVAL
        push_bp(s, 0x80, 0x000005); // wrap_s=REPEAT(1), wrap_t=REPEAT(1), nearest
        push_bp(s, 0x88, (4u << 20) | (63u << 10) | 63u); // 64x64 RGB565
        push_bp(s, 0x94, 0x10000 >> 5);
        push_bp(s, 0x30, 63u); // SU_SSIZE0 = 63
        push_bp(s, 0x31, 63u); // SU_TSIZE0 = 63
        // TEV stage 0: output TEXC (d = TEXC=8, a=b=c=15)
        push_bp(s, 0x28, (1u << 6) | (4u << 7)); // tex_en=1, map=0, tc=0
        push_bp(s, 0xC0, (15u) | (15u << 4) | (15u << 8) | (8u << 12) | (1u << 19));

        // Quad spanning sx=288..352 (x=-10..+10 at z=-100) with u = 40.0..41.0 (2560..2624 texels > +2048!)
        Vtx q0 = {-10.0f, +10.0f, -100.0f, 255,255,255,255, 40.0f, 40.0f};
        Vtx q1 = {+10.0f, +10.0f, -100.0f, 255,255,255,255, 41.0f, 40.0f};
        Vtx q2 = {+10.0f, -10.0f, -100.0f, 255,255,255,255, 41.0f, 41.0f};
        Vtx q3 = {-10.0f, -10.0f, -100.0f, 255,255,255,255, 40.0f, 41.0f};
        push_tri(s, q0, q1, q2);
        push_tri(s, q0, q2, q3);

        // Negative beyond -2048: u = -40.0..-39.0 (-2560..-2496 texels) on lower strip (y=-2..-10 -> sy=246..272)
        Vtx n0 = {-10.0f, -2.0f, -100.0f, 255,255,255,255, -40.0f, -40.0f};
        Vtx n1 = {+10.0f, -2.0f, -100.0f, 255,255,255,255, -39.0f, -40.0f};
        Vtx n2 = {+10.0f, -10.0f,-100.0f, 255,255,255,255, -39.0f, -39.0f};
        Vtx n3 = {-10.0f, -10.0f,-100.0f, 255,255,255,255, -40.0f, -39.0f};
        push_tri(s, n0, n1, n2);
        push_tri(s, n0, n2, n3);

        h.send_bytes(s);
        h.wait_idle();

        uint32_t pl_p = h.efb_peek(304, 240, false); // u ~ 40.25 -> texel 2576 (%64=16 -> BLUE)
        uint32_t pr_p = h.efb_peek(336, 240, false); // u ~ 40.75 -> texel 2608 (%64=48 -> GREEN)
        uint32_t pl_n = h.efb_peek(304, 250, false); // u ~ -39.75 -> texel -2544 (&63=16 -> BLUE)
        uint32_t pr_n = h.efb_peek(336, 250, false); // u ~ -39.25 -> texel -2512 (&63=48 -> GREEN)
        bool ok = ((pl_p & 0xFF) > 200 && ((pl_p >> 8) & 0xFF) < 130) &&
                  (((pr_p >> 8) & 0xFF) > 200 && (pr_p & 0xFF) < 100) &&
                  ((pl_n & 0xFF) > 200 && ((pl_n >> 8) & 0xFF) < 130) &&
                  (((pr_n >> 8) & 0xFF) > 200 && (pr_n & 0xFF) < 100);
        printf("[Test c: Q20.4 >+/-2048] +L=%06X +R=%06X -L=%06X -R=%06X -> %s\n",
               pl_p & 0xFFFFFF, pr_p & 0xFFFFFF, pl_n & 0xFFFFFF, pr_n & 0xFFFFFF, ok ? "PASS" : "FAIL");
        ok ? pass++ : fail++;
    }

    // -------------------------------------------------------------------------
    // TEST (d): 5-Plane Homogeneous Guard-Band Clipping (Near + +/-4w X/Y)
    // -------------------------------------------------------------------------
    {
        h.efb_poke(320, 240, false, 0xFF000000);
        h.efb_poke(300, 230, false, 0xFF000000);
        h.efb_poke(340, 250, false, 0xFF000000);
        std::vector<uint8_t> s;
        setup_3d_pipeline(s);
        push_bp(s, 0x20, (290u << 12) | 220u);
        push_bp(s, 0x21, (350u << 12) | 260u);
        push_bp(s, 0x00, (1u << 14) | 1u); // GX_CULL_BACK

        // Huge foreground CW triangle crossing Near (z=+50) AND Left/Right/Bottom +-4w guard bands!
        Vtx g0 = {-2000.0f, +1000.0f,   +50.0f, 16, 160, 200, 255, 0, 0};
        Vtx g1 = {+2000.0f, +1000.0f,   +50.0f, 16, 160, 200, 255, 0, 0};
        Vtx g2 = {    0.0f, -4000.0f,  -500.0f, 16, 160, 200, 255, 0, 0};
        push_tri(s, g0, g1, g2);

        h.send_bytes(s);
        h.wait_idle();

        uint32_t p0 = h.efb_peek(320, 240, false) & 0xFFFFFF;
        uint32_t p1 = h.efb_peek(300, 230, false) & 0xFFFFFF;
        uint32_t p2 = h.efb_peek(340, 250, false) & 0xFFFFFF;
        bool ok = (p0 == 0x10A0C8) && (p1 == 0x10A0C8) && (p2 == 0x10A0C8);
        printf("[Test d: 5-Plane Guard-Band Clip] c=%06X tl=%06X br=%06X -> %s\n",
               p0, p1, p2, ok ? "PASS" : "FAIL");
        ok ? pass++ : fail++;
    }

    // -------------------------------------------------------------------------
    // TEST (e): EFB Clear-on-Copy Respects color_update / alpha_update / z_update
    //           (Authentic DOL-001 RGBA6_Z24 in 48b URAM + RGB8_Z24 alpha=0xFF)
    // -------------------------------------------------------------------------
    {
        // Switch PE_CONTROL (BP 0x43) to RGBA6_Z24 (fmt=1, zcomp_before_tex=1) to test independent alpha mask
        std::vector<uint8_t> s;
        push_bp(s, 0x43, 0x000041);
        h.send_bytes(s);
        h.wait_idle();

        h.efb_poke(16, 16, false, 0xAA30659A); // Exact 6-bit-expandable A=0xAA, RGB=0x30659A
        h.efb_poke(16, 16, true,  0x00123456); // Z=0x123456

        s.clear();
        // Pass 1: Z-only clear (color_upd=0, alpha_upd=0, z_upd=1)
        push_bp(s, 0x41, 0x000000); // BLEND: color_upd=0, alpha_upd=0
        push_bp(s, 0x40, 0x000017); // ZMODE: z_en=1, z_upd=1
        push_bp(s, 0x49, 0x000000); // COPY_SRC (0,0)
        push_bp(s, 0x4A, (31u << 10) | 31u); // COPY_SIZE 32x32
        push_bp(s, 0x4B, 0x000000); // COPY_DST = 0 (clear-only)
        push_bp(s, 0x4F, 0x000000); // CLEAR_AR = (0,0)
        push_bp(s, 0x50, 0x000000); // CLEAR_GB = (0,0)
        push_bp(s, 0x51, 0xFFFFFF); // CLEAR_Z  = 0xFFFFFF
        push_bp(s, 0x52, (1u << 11)); // PE_COPY_EXECUTE: clear=1, to_xfb=0

        h.send_bytes(s);
        h.wait_idle();

        uint32_t c1 = h.efb_peek(16, 16, false);
        uint32_t z1 = h.efb_peek(16, 16, true) & 0xFFFFFF;

        // Pass 2: Color-only clear in RGBA6_Z24 (color_upd=1, alpha_upd=0, z_upd=0)
        h.efb_poke(16, 16, true, 0x00555555);
        s.clear();
        push_bp(s, 0x41, 0x000008); // BLEND: color_upd=1, alpha_upd=0
        push_bp(s, 0x40, 0x000007); // ZMODE: z_en=1, z_upd=0
        push_bp(s, 0x52, (1u << 11)); // PE_COPY_EXECUTE: clear=1
        h.send_bytes(s);
        h.wait_idle();

        uint32_t c2 = h.efb_peek(16, 16, false);
        uint32_t z2 = h.efb_peek(16, 16, true) & 0xFFFFFF;

        // Pass 3: Switch back to RGB8_Z24 (BP 0x43 = 0x40) -> alpha ALWAYS reads back 0xFF!
        s.clear();
        push_bp(s, 0x43, 0x000040);
        h.send_bytes(s);
        h.wait_idle();
        h.efb_poke(16, 16, false, 0x12336699);
        uint32_t c3 = h.efb_peek(16, 16, false);

        bool ok = (c1 == 0xAA30659A) && (z1 == 0xFFFFFF) &&
                  (c2 == 0xAA000000) && (z2 == 0x555555) &&
                  (c3 == 0xFF336699);
        printf("[Test e: EFB Clear Masks + RGBA6/RGB8] p1=(%08X,Z=%06X) p2=(%08X,Z=%06X) rgb8=%08X -> %s\n",
               c1, z1, c2, z2, c3, ok ? "PASS" : "FAIL");
        ok ? pass++ : fail++;
    }

    // -------------------------------------------------------------------------
    // TEST (f): TEV INDTEX fb_addprev (mid=0, addprev=1) & TEX GX_BIGTLUT Bit 19
    // -------------------------------------------------------------------------
    {
        // 1) INDTEX fb_addprev:
        // Map 0 = 64x64 split RGB565 (left=BLUE 0x031F, right=GREEN 0x0788) at 0x10000
        // Map 1 = 16x16 RGBA8 constant (A=s=64, B=t=0, G=u=0) at 0x20000
        load_split_rgb565_64x64(h, 0x10000, 0x031F, 0x0788);
        load_const_rgba8_16x16(h, 0x20000, 0, 0, 0, 64);
        h.efb_poke(320, 240, false, 0xFF000000);

        std::vector<uint8_t> s;
        setup_3d_pipeline(s);
        push_bp(s, 0x20, (318u << 12) | 238u);
        push_bp(s, 0x21, (322u << 12) | 242u);
        // 2 TEV stages (num_stages_m1 = 1 -> bits[13:10]=1), 1 ind stage (1<<16), GX_CULL_BACK (1<<14), 1 texgen
        push_bp(s, 0x00, (1u << 16) | (1u << 14) | (1u << 10) | 1u);
        push_bp(s, 0x66, 0x000000); // TEX_INVAL
        // Map 0: 64x64 RGB565 repeat nearest
        push_bp(s, 0x80, 0x000005);
        push_bp(s, 0x88, (4u << 20) | (63u << 10) | 63u);
        push_bp(s, 0x94, 0x10000 >> 5);
        // Map 1: 16x16 RGBA8 (fmt=6) repeat nearest
        push_bp(s, 0x81, 0x000005);
        push_bp(s, 0x89, (6u << 20) | (15u << 10) | 15u);
        push_bp(s, 0x95, 0x20000 >> 5);
        push_bp(s, 0x30, 63u);
        push_bp(s, 0x31, 63u);

        // IND_MTX0: ma = +512 (0x200), scale = 17 + 0 = 17 (0x11 -> s_lo=1 in 0x06[23:22], s_mid=0 in 0x07, s_hi=1 in 0x08)
        // ind_sum_s = 512 * 64 = 32768 -> >>>6 = +512 in Q20.4 = +32 texels!
        push_bp(s, 0x06, (1u << 22) | 0x200u); // ma=512, mb=0, scale[1:0]=1
        push_bp(s, 0x07, (0u << 22));          // mc=0, md=0, scale[3:2]=0
        push_bp(s, 0x08, (1u << 22));          // me=0, mf=0, scale[5:4]=1 -> scale=0b010001=17
        push_bp(s, 0x25, 0x000000);            // RAS1_SS0: scale 1
        push_bp(s, 0x27, 0x000001);            // RAS1_IREF: ind0 map=1, tc=0
        // Stage 0: IND_CMD[0]: bt=0, mid=1 (bits[12:9]=1), addprev=0
        push_bp(s, 0x10, (1u << 9));
        // Stage 1: IND_CMD[1]: bt=0, mid=0, addprev=1 (bit20=1) -> must reuse +32 texel offset!
        push_bp(s, 0x11, (1u << 20));
        // TREF0: stage0 map=0 tc=0 tex_en=1; stage1 map=0 tc=0 tex_en=1
        push_bp(s, 0x28, ((1u << 6) | (4u << 7)) | (((1u << 6) | (4u << 7)) << 12));
        // Stage 0: output ZERO (so final result comes purely from Stage 1!)
        push_bp(s, 0xC0, (15u) | (15u << 4) | (15u << 8) | (15u << 12) | (1u << 19));
        push_bp(s, 0xC1, (7u) | (7u << 3) | (7u << 6) | (7u << 9) | (1u << 19));
        // Stage 1: output TEXC (d = 8)
        push_bp(s, 0xC2, (15u) | (15u << 4) | (15u << 8) | (8u << 12) | (1u << 19));
        push_bp(s, 0xC3, (7u) | (7u << 3) | (7u << 6) | (5u << 9) | (1u << 19));

        // Triangle with u = 0.125 (8 texels -> BLUE unperturbed, +32 = 40 texels -> GREEN with fb_addprev!)
        Vtx i0 = {-20.0f, +20.0f, -100.0f, 255,255,255,255, 0.125f, 0.125f};
        Vtx i1 = {+20.0f, +20.0f, -100.0f, 255,255,255,255, 0.125f, 0.125f};
        Vtx i2 = {  0.0f, -20.0f, -100.0f, 255,255,255,255, 0.125f, 0.125f};
        push_tri(s, i0, i1, i2);

        h.send_bytes(s);
        h.wait_idle();

        uint32_t p_ind = h.efb_peek(320, 240, false);
        bool ok_ind = (((p_ind >> 8) & 0xFF) > 200) && ((p_ind & 0xFF) < 100);

        // 2) TEX GX_BIGTLUT count bit 19 (count = 512 blocks = 16KB = 4096 32-bit DMA reads!)
        uint32_t dma_before = h.top->tex_dma_reads;
        s.clear();
        push_bp(s, 0x64, 0x30000 >> 5);       // TLUT src = 0x30000
        push_bp(s, 0x65, (512u << 10) | 0u);  // count = 512 (bit 19 = 1!), tmem_off = 0
        h.send_bytes(s);
        h.wait_idle();

        uint32_t dma_delta = h.top->tex_dma_reads - dma_before;
        uint32_t last_addr = h.top->tex_dma_last_addr;
        bool ok_tlut = (dma_delta == 4096u) && (last_addr == 0x30000u + 16380u);

        bool ok = ok_ind && ok_tlut;
        printf("[Test f: INDTEX fb_addprev & BIGTLUT] ind_rgb=%06X tlut_words=%u last_addr=0x%X -> %s\n",
               p_ind & 0xFFFFFF, dma_delta, last_addr, ok ? "PASS" : "FAIL");
        ok ? pass++ : fail++;
    }

    printf("Phase 13 GX Summary: PASS=%d FAIL=%d cycles=%llu\n",
           pass, fail, (unsigned long long)h.cycles);
    return (fail == 0 && pass == 6) ? 0 : 1;
}
