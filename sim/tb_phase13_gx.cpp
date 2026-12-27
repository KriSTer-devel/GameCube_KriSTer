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

    // -------------------------------------------------------------------------
    // TEST (g): S5 8 KB Indexed Vertex Cache + GXC_INVAL_VTX + Pipelined XF Lighting
    // -------------------------------------------------------------------------
    {
        // Populate 16 shared vertices in MEM1:
        //   0x40000: POS  3xF32 (stride 12)
        //   0x44000: NRM  3xF32 (stride 12) facing +Z (0, 0, +1)
        //   0x48000: CLR0 RGBA8 (stride 4)  initial = RED (240, 40, 20, 255)
        //   0x4C000: TEX0 2xF32 (stride 8)
        const uint32_t pos_base = 0x40000u;
        const uint32_t nrm_base = 0x44000u;
        const uint32_t clr_base = 0x48000u;
        const uint32_t tex_base = 0x4C000u;
        const float vx_tab[3] = {-20.0f, +20.0f,   0.0f};
        const float vy_tab[3] = {+20.0f, +20.0f, -20.0f};
        for (int vi = 0; vi < 16; vi++) {
            int c = vi % 3;
            h.mem_write32(pos_base + vi * 12 + 0, f2u(vx_tab[c]));
            h.mem_write32(pos_base + vi * 12 + 4, f2u(vy_tab[c]));
            h.mem_write32(pos_base + vi * 12 + 8, f2u(-100.0f));
            h.mem_write32(nrm_base + vi * 12 + 0, f2u(0.0f));
            h.mem_write32(nrm_base + vi * 12 + 4, f2u(0.0f));
            h.mem_write32(nrm_base + vi * 12 + 8, f2u(1.0f));
            h.mem_write32(clr_base + vi * 4,      0xF02814FFu); // (240, 40, 20, 255)
            h.mem_write32(tex_base + vi * 8 + 0,  f2u(0.25f));
            h.mem_write32(tex_base + vi * 8 + 4,  f2u(0.50f));
        }
        h.efb_poke(320, 240, false, 0xFF000000u);

        auto build_lit_indexed_batch = [&](std::vector<uint8_t>& s, bool setup_state, int ntris) {
            if (setup_state) {
                setup_3d_pipeline(s);
                push_bp(s, 0x20, (320u << 12) | 240u); // 2x2 scissor -> geometry-dominated!
                push_bp(s, 0x21, (321u << 12) | 241u);
                push_bp(s, 0x00, (1u << 14) | 1u);     // GX_CULL_BACK, 1 texgen
                // Normal matrix 0 (XF 0x0400..0x0408) = Identity
                push_xf(s, 0x0400, {
                    f2u(1.0f), f2u(0.0f), f2u(0.0f),
                    f2u(0.0f), f2u(1.0f), f2u(0.0f),
                    f2u(0.0f), f2u(0.0f), f2u(1.0f)
                });
                // Light 0 (XF 0x0600..0x060F): point light at (0, 0, 0) (dist=100), white color,
                // k0=1.0, k1=0.01, k2=0.0 -> denom = 1 + 1 = 2.0 -> atten = 0.5 -> ~50% brightness!
                push_xf(s, 0x0603, {0xFFFFFFFFu}); // Light 0 color = white
                push_xf(s, 0x0607, {f2u(1.0f), f2u(0.01f), f2u(0.0f), f2u(0.0f), f2u(0.0f), f2u(0.0f)});
                push_xf(s, 0x100A, {0x000000FFu}); // Ambient 0 = black
                // COL0_CTRL: matsrc=VTX(bit0=1), light_en=1(bit1=1), light0(bit2=1),
                //            diff_fn=CLAMP(bit8:7=2), attn_en=1(bit9=1), attn_sel=DIST(bit10=1)
                push_xf(s, 0x100E, {(1u << 0) | (1u << 1) | (1u << 2) | (2u << 7) | (1u << 9) | (1u << 10)});
                // CP Array base/stride for POS(0), NRM(1), CLR0(2), TEX0(4)
                push_cp(s, 0xA0, pos_base); push_cp(s, 0xB0, 12u);
                push_cp(s, 0xA1, nrm_base); push_cp(s, 0xB1, 12u);
                push_cp(s, 0xA2, clr_base); push_cp(s, 0xB2, 4u);
                push_cp(s, 0xA4, tex_base); push_cp(s, 0xB4, 8u);
                // VCD: POS=INDEX16(3), NRM=INDEX16(3), CLR0=INDEX16(3), TEX0=INDEX16(3)
                push_cp(s, 0x50, (3u << 9) | (3u << 11) | (3u << 13));
                push_cp(s, 0x60, 3u);
                // VAT0_A: POS XYZ F32, NRM XYZ F32(4<<10), CLR0 RGBA8(5<<14), TEX0 ST F32(4<<22)
                uint32_t vat0_a = (1u << 0) | (4u << 1) | (4u << 10) | (5u << 14) | (1u << 21) | (4u << 22) | (1u << 30);
                push_cp(s, 0x70, vat0_a);
            }
            s.push_back(0x90); // GX_TRIANGLES | VAT0
            push16(s, uint16_t(ntris * 3));
            for (int t = 0; t < ntris; t++) {
                uint16_t base_v = uint16_t((t % 5) * 3);
                for (int corner = 0; corner < 3; corner++) {
                    uint16_t idx = base_v + corner;
                    push16(s, idx); // POS
                    push16(s, idx); // NRM
                    push16(s, idx); // CLR0
                    push16(s, idx); // TEX0
                }
            }
        };

        // Pass 1: Cold vertex cache (24 tris = 72 indexed verts referencing 15 shared verts)
        std::vector<uint8_t> s1;
        s1.push_back(0x48); // GXC_INVAL_VTX
        build_lit_indexed_batch(s1, true, 24);
        uint32_t rd_before_cold = h.top->cp_mem_reads;
        h.send_bytes(s1);
        h.wait_idle();
        uint32_t rd_cold = h.top->cp_mem_reads - rd_before_cold;
        uint32_t lit_red = h.efb_peek(320, 240, false) & 0xFFFFFFu;

        // Pass 2: Warm vertex cache (exact same 24 tris = 72 indexed lit verts -> MUST be 0 MEM1 reads!)
        std::vector<uint8_t> s2;
        build_lit_indexed_batch(s2, false, 24);
        uint32_t rd_before_warm = h.top->cp_mem_reads;
        uint64_t cyc_before_lit = h.cycles;
        h.send_bytes(s2);
        h.wait_idle();
        uint64_t cyc_lit = h.cycles - cyc_before_lit;
        uint32_t rd_warm = h.top->cp_mem_reads - rd_before_warm;

        // Pass 3: Modify MEM1 vertex colors -> GREEN, emit GXC_INVAL_VTX (0x48), redraw 1 tri!
        for (int vi = 0; vi < 16; vi++)
            h.mem_write32(clr_base + vi * 4, 0x14F03CFFu); // (20, 240, 60, 255)
        std::vector<uint8_t> s3;
        s3.push_back(0x48); // GXC_INVAL_VTX
        build_lit_indexed_batch(s3, false, 1);
        uint32_t rd_before_inv = h.top->cp_mem_reads;
        h.send_bytes(s3);
        h.wait_idle();
        uint32_t rd_inv = h.top->cp_mem_reads - rd_before_inv;
        uint32_t lit_grn = h.efb_peek(320, 240, false) & 0xFFFFFFu;

        // Expected lit RED at 50% atten (~118, 19, 9) and lit GREEN at 50% atten (~9, 118, 29)
        int rr = (lit_red >> 16) & 0xFF, rg = (lit_red >> 8) & 0xFF, rb = lit_red & 0xFF;
        int gr = (lit_grn >> 16) & 0xFF, gg = (lit_grn >> 8) & 0xFF, gb = lit_grn & 0xFF;
        bool ok_red = (std::abs(rr - 118) <= 6) && (std::abs(rg - 20) <= 4) && (std::abs(rb - 10) <= 4);
        bool ok_grn = (std::abs(gr - 10) <= 4)  && (std::abs(gg - 118) <= 6) && (std::abs(gb - 30) <= 4);
        bool ok_vc  = (rd_cold > 0 && rd_cold <= 200) && (rd_warm == 0) && (rd_inv > 0);
        bool ok = ok_red && ok_grn && ok_vc;
        printf("[Test g: S5 8KB VCache + Inval + Lit XF] rd_cold=%u rd_warm=%u rd_inv=%u "
               "lit_red=(%d,%d,%d) lit_grn=(%d,%d,%d) lit_cyc/vtx=%.1f -> %s\n",
               rd_cold, rd_warm, rd_inv, rr, rg, rb, gr, gg, gb,
               double(cyc_lit) / 72.0, ok ? "PASS" : "FAIL");
        ok ? pass++ : fail++;
    }

    // -------------------------------------------------------------------------
    // TEST (h): S5 Depth-8 Tri+State-Delta FIFO Multi-Batch Order & Throughput
    // -------------------------------------------------------------------------
    {
        // Part 1: 8 rapid back-to-back batches with per-batch scissor + cull + KCOLOR0 changes!
        const uint32_t batch_rgb[8] = {
            0xE02020u, 0x20E020u, 0x2020E0u, 0xE0E020u,
            0x20E0E0u, 0xE020E0u, 0xF08020u, 0x8040F0u
        };
        for (int b = 0; b < 8; b++)
            h.efb_poke(80 + b * 60, 240, false, 0xFF000000u);

        std::vector<uint8_t> s;
        setup_3d_pipeline(s);
        // TEV stage 0: output KCOLOR0 (d=KONST=14, ksel0=12)
        push_bp(s, 0xFE, 0x0001F0u);
        push_bp(s, 0xF6, (12u << 4));
        push_bp(s, 0xC0, (1u << 19) | (15u << 12) | (15u << 8) | (15u << 4) | 14u);
        push_bp(s, 0xC1, (1u << 19) | (7u << 13) | (7u << 10) | (7u << 7) | (6u << 4));
        // VCD: POS=DIRECT(1) only; explicit BP 0x59 scissor offset = 171*2 = 342
        push_cp(s, 0x50, (1u << 9));
        push_cp(s, 0x60, 0u);
        push_cp(s, 0x70, (1u << 0) | (4u << 1));
        push_bp(s, 0x59, (171u << 10) | 171u);

        for (int b = 0; b < 8; b++) {
            uint32_t cx_px = 80 + b * 60;
            uint8_t r = (batch_rgb[b] >> 16) & 0xFF;
            uint8_t g = (batch_rgb[b] >> 8)  & 0xFF;
            uint8_t bl = batch_rgb[b] & 0xFF;
            uint32_t cull_hw = (b & 1) ? 2u : 1u; // alternate CULL_BACK / CULL_FRONT!
            push_bp(s, 0x20, ((342u + cx_px - 8u) << 12) | (342u + 232u));
            push_bp(s, 0x21, ((342u + cx_px + 8u) << 12) | (342u + 248u));
            push_bp(s, 0x00, (cull_hw << 14) | 1u);
            push_bp(s, 0xE0, (1u << 23) | (0xFFu << 12) | r);
            push_bp(s, 0xE1, (1u << 23) | (uint32_t(g) << 12) | bl);

            // Huge full-screen triangle: CW when cull_hw==1, CCW when cull_hw==2!
            s.push_back(0x90); push16(s, 3);
            if (cull_hw == 1u) {
                push_f32(s, -200.0f); push_f32(s, +200.0f); push_f32(s, -100.0f);
                push_f32(s, +200.0f); push_f32(s, +200.0f); push_f32(s, -100.0f);
                push_f32(s,    0.0f); push_f32(s, -200.0f); push_f32(s, -100.0f);
            } else {
                push_f32(s, -200.0f); push_f32(s, +200.0f); push_f32(s, -100.0f);
                push_f32(s,    0.0f); push_f32(s, -200.0f); push_f32(s, -100.0f);
                push_f32(s, +200.0f); push_f32(s, +200.0f); push_f32(s, -100.0f);
            }
        }
        uint64_t cyc_mb0 = h.cycles;
        h.send_bytes(s);
        h.wait_idle();
        uint64_t cyc_mb = h.cycles - cyc_mb0;

        int batch_ok = 0;
        for (int b = 0; b < 8; b++) {
            uint32_t px = h.efb_peek(80 + b * 60, 240, false) & 0xFFFFFFu;
            if (px == batch_rgb[b]) batch_ok++;
        }

        // Part 2: Geometry Throughput Micro-Benchmark (64-vertex 3D perspective TRISTRIP, 1x1 scissor)
        std::vector<uint8_t> s_setup;
        setup_3d_pipeline(s_setup);
        push_bp(s_setup, 0x59, (171u << 10) | 171u);
        push_bp(s_setup, 0x20, ((342u + 320u) << 12) | (342u + 240u));
        push_bp(s_setup, 0x21, ((342u + 320u) << 12) | (342u + 240u));
        push_bp(s_setup, 0x00, (1u << 14) | 1u);
        h.send_bytes(s_setup);
        h.wait_idle();

        std::vector<uint8_t> s_strip;
        s_strip.push_back(0x98); // GX_TRIANGLESTRIP | VAT0
        push16(s_strip, 64);
        for (int vi = 0; vi < 64; vi++) {
            float fx = -10.0f + 0.3f * vi;
            float fy = (vi & 1) ? -5.0f : +5.0f;
            push_f32(s_strip, fx); push_f32(s_strip, fy); push_f32(s_strip, -100.0f);
            s_strip.push_back(120); s_strip.push_back(180); s_strip.push_back(240); s_strip.push_back(255);
            push_f32(s_strip, 0.25f); push_f32(s_strip, 0.5f);
        }
        uint64_t cyc_g0 = h.cycles;
        h.send_bytes(s_strip);
        h.wait_idle();
        uint64_t cyc_geom = h.cycles - cyc_g0;
        double cyc_per_vtx = double(cyc_geom) / 64.0;

        bool ok = (batch_ok == 8) && (cyc_per_vtx < 95.0);
        printf("[Test h: S5 Depth-8 Tri+State FIFO & Throughput] batches=%d/8 mb_cyc=%llu "
               "strip64_cyc=%llu (%.1f cyc/vtx) -> %s\n",
               batch_ok, (unsigned long long)cyc_mb,
               (unsigned long long)cyc_geom, cyc_per_vtx, ok ? "PASS" : "FAIL");
        ok ? pass++ : fail++;
    }

    printf("Phase 13 GX Summary: PASS=%d FAIL=%d cycles=%llu\n",
           pass, fail, (unsigned long long)h.cycles);
    return (fail == 0 && pass == 8) ? 0 : 1;
}
