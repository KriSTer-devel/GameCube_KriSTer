// sim/tb_hybrid_bridge_logo.cpp — End-to-End Hybrid PS-Gekko Bridge -> PL Flipper GX Logo Proof
// Instantiates full gamecube_top with ENABLE_PL_GEKKO=0 (PL Gekko + 8-URAM L2 stripped out!),
// drives ALL Flipper MMIO, WGP GX command streams, and EFB peeks exclusively through the
// ps_gekko_bridge AXI4-Lite slave (ps_axi_*), with textures in shared MEM1 (0x4000_0000+)
// accessed by PL Flipper GX over HP2 (m_axi_gx_*), and verifies 0 pixel diffs against
// golden b9_gx_logo PPM frames!
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <vector>
#include <string>
#include <algorithm>
#include "Vgamecube_top.h"
#include "verilated.h"
#include "common/axi4_ddr4_model.hpp"
#include "../host/hybrid_jit_bridge.h"

static uint32_t f2u(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }

static void copy_hp0_to_sig(Vgamecube_top* d, Axi4PortSignals& s) {
    s.awid=d->m_axi_awid; s.awaddr=d->m_axi_awaddr; s.awlen=d->m_axi_awlen; s.awsize=d->m_axi_awsize; s.awburst=d->m_axi_awburst; s.awvalid=d->m_axi_awvalid;
    s.wdata=d->m_axi_wdata; s.wstrb=d->m_axi_wstrb; s.wlast=d->m_axi_wlast; s.wvalid=d->m_axi_wvalid; s.bready=d->m_axi_bready;
    s.arid=d->m_axi_arid; s.araddr=d->m_axi_araddr; s.arlen=d->m_axi_arlen; s.arsize=d->m_axi_arsize; s.arburst=d->m_axi_arburst; s.arvalid=d->m_axi_arvalid; s.rready=d->m_axi_rready;
}
static void copy_sig_to_hp0(const Axi4PortSignals& s, Vgamecube_top* d) {
    d->m_axi_awready=s.awready; d->m_axi_wready=s.wready; d->m_axi_bid=s.bid; d->m_axi_bresp=s.bresp; d->m_axi_bvalid=s.bvalid;
    d->m_axi_arready=s.arready; d->m_axi_rid=s.rid; d->m_axi_rresp=s.rresp; d->m_axi_rdata=s.rdata; d->m_axi_rlast=s.rlast; d->m_axi_rvalid=s.rvalid;
}
static void copy_hp2_to_sig(Vgamecube_top* d, Axi4PortSignals& s) {
    s.awid=d->m_axi_gx_awid; s.awaddr=d->m_axi_gx_awaddr; s.awlen=d->m_axi_gx_awlen; s.awsize=d->m_axi_gx_awsize; s.awburst=d->m_axi_gx_awburst; s.awvalid=d->m_axi_gx_awvalid;
    s.wdata=d->m_axi_gx_wdata; s.wstrb=d->m_axi_gx_wstrb; s.wlast=d->m_axi_gx_wlast; s.wvalid=d->m_axi_gx_wvalid; s.bready=d->m_axi_gx_bready;
    s.arid=d->m_axi_gx_arid; s.araddr=d->m_axi_gx_araddr; s.arlen=d->m_axi_gx_arlen; s.arsize=d->m_axi_gx_arsize; s.arburst=d->m_axi_gx_arburst; s.arvalid=d->m_axi_gx_arvalid; s.rready=d->m_axi_gx_rready;
}
static void copy_sig_to_hp2(const Axi4PortSignals& s, Vgamecube_top* d) {
    d->m_axi_gx_awready=s.awready; d->m_axi_gx_wready=s.wready; d->m_axi_gx_bid=s.bid; d->m_axi_gx_bresp=s.bresp; d->m_axi_gx_bvalid=s.bvalid;
    d->m_axi_gx_arready=s.arready; d->m_axi_gx_rid=s.rid; d->m_axi_gx_rresp=s.rresp; d->m_axi_gx_rdata=s.rdata; d->m_axi_gx_rlast=s.rlast; d->m_axi_gx_rvalid=s.rvalid;
}
static void copy_hp3_to_sig(Vgamecube_top* d, Axi4PortSignals& s) {
    s.awid=d->m_axi_dma_awid; s.awaddr=d->m_axi_dma_awaddr; s.awlen=d->m_axi_dma_awlen; s.awsize=d->m_axi_dma_awsize; s.awburst=d->m_axi_dma_awburst; s.awvalid=d->m_axi_dma_awvalid;
    s.wdata=d->m_axi_dma_wdata; s.wstrb=d->m_axi_dma_wstrb; s.wlast=d->m_axi_dma_wlast; s.wvalid=d->m_axi_dma_wvalid; s.bready=d->m_axi_dma_bready;
    s.arid=d->m_axi_dma_arid; s.araddr=d->m_axi_dma_araddr; s.arlen=d->m_axi_dma_arlen; s.arsize=d->m_axi_dma_arsize; s.arburst=d->m_axi_dma_arburst; s.arvalid=d->m_axi_dma_arvalid; s.rready=d->m_axi_dma_rready;
}
static void copy_sig_to_hp3(const Axi4PortSignals& s, Vgamecube_top* d) {
    d->m_axi_dma_awready=s.awready; d->m_axi_dma_wready=s.wready; d->m_axi_dma_bid=s.bid; d->m_axi_dma_bresp=s.bresp; d->m_axi_dma_bvalid=s.bvalid;
    d->m_axi_dma_arready=s.arready; d->m_axi_dma_rid=s.rid; d->m_axi_dma_rresp=s.rresp; d->m_axi_dma_rdata=s.rdata; d->m_axi_dma_rlast=s.rlast; d->m_axi_dma_rvalid=s.rvalid;
}

class HybridSimHarness {
public:
    Vgamecube_top* top;
    Axi4MemBacking mem;
    Axi4Ddr4Port hp0, hp2, hp3;
    uint64_t cycles = 0;

    HybridSimHarness() : hp0("HP0", mem, 10), hp2("HP2", mem, 10), hp3("HP3", mem, 10) {
        top = new Vgamecube_top;
        top->clk = 0; top->rst_n = 0; top->cpu_enable = 1; top->boot_pc = 0x80003100u;
        top->axi_quiesce = 0;
        top->ps_axi_awaddr = 0; top->ps_axi_awvalid = 0;
        top->ps_axi_wdata = 0; top->ps_axi_wstrb = 0; top->ps_axi_wvalid = 0;
        top->ps_axi_bready = 0;
        top->ps_axi_araddr = 0; top->ps_axi_arvalid = 0;
        top->ps_axi_rready = 0;
        top->pad0_connected = 1; top->pad0_buttons = 0;
        top->pad0_stick_x = 128; top->pad0_stick_y = 128;
        top->pad0_cstick_x = 128; top->pad0_cstick_y = 128;
        top->pad0_trig_l = 0; top->pad0_trig_r = 0;
        top->di_host_read_done = 0;
        top->rom_load_we = 0; top->font_load_we = 0;
        for (int i = 0; i < 16; i++) tick();
        top->rst_n = 1;
        for (int i = 0; i < 8; i++) tick();
    }
    ~HybridSimHarness() { delete top; }

    void tick() {
        Axi4PortSignals s0{}, s2{}, s3{};
        top->eval();
        copy_hp0_to_sig(top, s0); copy_hp2_to_sig(top, s2); copy_hp3_to_sig(top, s3);
        hp0.drive_outputs(s0); hp2.drive_outputs(s2); hp3.drive_outputs(s3);
        copy_sig_to_hp0(s0, top); copy_sig_to_hp2(s2, top); copy_sig_to_hp3(s3, top);
        top->eval();
        top->clk = 1; top->eval();
        copy_hp0_to_sig(top, s0); copy_hp2_to_sig(top, s2); copy_hp3_to_sig(top, s3);
        hp0.on_posedge(s0); hp2.on_posedge(s2); hp3.on_posedge(s3);
        top->clk = 0; top->eval();
        cycles++;
    }

    // AXI4-Lite Write to ps_gekko_bridge
    void ps_write(uint32_t off, uint32_t val, uint8_t wstrb = 0xF) {
        top->ps_axi_awaddr = off & 0xFFFFFu;
        top->ps_axi_awvalid = 1;
        top->ps_axi_wdata = val;
        top->ps_axi_wstrb = wstrb & 0xFu;
        top->ps_axi_wvalid = 1;
        top->ps_axi_bready = 1;
        bool aw_done = false, w_done = false;
        for (int guard = 0; guard < 1000000; guard++) {
            top->eval();
            if (!aw_done && top->ps_axi_awready) aw_done = true;
            if (!w_done  && top->ps_axi_wready)  w_done  = true;
            bool b_done = (top->ps_axi_bvalid != 0);
            tick();
            if (aw_done) top->ps_axi_awvalid = 0;
            if (w_done)  top->ps_axi_wvalid  = 0;
            if (b_done) {
                top->ps_axi_bready = 0;
                return;
            }
        }
        printf("ERROR: ps_write timeout at off=0x%05X\n", off);
        std::exit(1);
    }

    // AXI4-Lite Read from ps_gekko_bridge
    uint32_t ps_read(uint32_t off) {
        top->ps_axi_araddr = off & 0xFFFFFu;
        top->ps_axi_arvalid = 1;
        top->ps_axi_rready = 1;
        bool ar_done = false;
        for (int guard = 0; guard < 1000000; guard++) {
            top->eval();
            if (!ar_done && top->ps_axi_arready) ar_done = true;
            bool r_done = (top->ps_axi_rvalid != 0);
            uint32_t rdata = top->ps_axi_rdata;
            tick();
            if (ar_done) top->ps_axi_arvalid = 0;
            if (r_done) {
                top->ps_axi_rready = 0;
                return rdata;
            }
        }
        printf("ERROR: ps_read timeout at off=0x%05X\n", off);
        std::exit(1);
    }

    void mem_write32(uint32_t byte_addr, uint32_t val) {
        mem.write32_be(0x40000000u + byte_addr, val);
    }

    // Stream GX command bytes via PS bridge WGP (32-bit bursts + tail bytes)
    void send_wgp_bytes(const std::vector<uint8_t>& buf) {
        size_t i = 0;
        while (i + 4 <= buf.size()) {
            uint32_t w = (uint32_t(buf[i]) << 24) | (uint32_t(buf[i+1]) << 16) |
                         (uint32_t(buf[i+2]) << 8) | uint32_t(buf[i+3]);
            ps_write(GC_HYB_WGP_BURST + ((i & 0x3Cu)), w);
            i += 4;
        }
        while (i < buf.size()) {
            ps_write(GC_HYB_WGP_WR8, buf[i]);
            i++;
        }
    }

    void wait_gx_idle(int max_polls = 2000000) {
        for (int i = 0; i < 16; i++) tick();
        for (int p = 0; p < max_polls; p++) {
            uint32_t st = ps_read(GC_HYB_REG_STATUS);
            if (st & GC_HYB_STAT_GX_IDLE) return;
            for (int k = 0; k < 8; k++) tick();
        }
        printf("ERROR: wait_gx_idle timeout! status=0x%08X dbg_gx_stat=0x%08X\n",
               ps_read(GC_HYB_REG_STATUS), top->dbg_gx_stat);
        std::exit(1);
    }

    void efb_poke(uint32_t x, uint32_t y, uint32_t val) {
        ps_write(GC_HYB_REG_EFB_CTRL, 0);
        ps_write(GC_HYB_REG_EFB_ADDR, ((y & 0x3FFu) << 12) | ((x & 0x3FFu) << 2));
        ps_write(GC_HYB_REG_EFB_DATA, val);
    }

    uint32_t efb_peek(uint32_t x, uint32_t y, bool is_z = false) {
        ps_write(GC_HYB_REG_EFB_CTRL, 0);
        ps_write(GC_HYB_REG_EFB_ADDR, (is_z ? (1u << 22) : 0u) | ((y & 0x3FFu) << 12) | ((x & 0x3FFu) << 2));
        return ps_read(GC_HYB_REG_EFB_DATA);
    }
};

// ---------------- Exact b9_gx_logo stream & texture builders ----------------
static void push16(std::vector<uint8_t>& b, uint16_t v) { b.push_back((v >> 8) & 0xFF); b.push_back(v & 0xFF); }
static void push32(std::vector<uint8_t>& b, uint32_t v) { b.push_back((v >> 24) & 0xFF); b.push_back((v >> 16) & 0xFF); b.push_back((v >> 8) & 0xFF); b.push_back(v & 0xFF); }
static void push_f32(std::vector<uint8_t>& b, float f) { push32(b, f2u(f)); }
static void push_bp(std::vector<uint8_t>& b, uint8_t reg, uint32_t val) { b.push_back(0x61); push32(b, (uint32_t(reg) << 24) | (val & 0xFFFFFFu)); }
static void push_cp(std::vector<uint8_t>& b, uint8_t reg, uint32_t val) { b.push_back(0x08); b.push_back(reg); push32(b, val); }
static void push_xf(std::vector<uint8_t>& b, uint16_t addr, const std::vector<uint32_t>& vals) {
    b.push_back(0x10); push16(b, uint16_t(vals.size() - 1)); push16(b, addr);
    for (uint32_t v : vals) push32(b, v);
}
struct Vtx { float x, y, z; uint8_t r, g, b, a; float u, v; };
static void push_prim(std::vector<uint8_t>& s, uint8_t op, const std::vector<Vtx>& vs) {
    s.push_back(op); push16(s, uint16_t(vs.size()));
    for (auto& v : vs) {
        push_f32(s, v.x); push_f32(s, v.y); push_f32(s, v.z);
        s.push_back(v.r); s.push_back(v.g); s.push_back(v.b); s.push_back(v.a);
        push_f32(s, v.u); push_f32(s, v.v);
    }
}

struct RGBA { uint8_t r, g, b, a; };
static constexpr int TW = 256, TH = 256;
static RGBA pattern(int x, int y, int kind) {
    RGBA c = {70, 110, 250, 255};
    bool letter = ((y % 64) >= 12 && (y % 64) < 52 && (x % 48) >= 6 && (x % 48) < 40 &&
                  !((x % 48) >= 16 && (x % 48) < 30 && (y % 64) >= 22 && (y % 64) < 42));
    if (letter) {
        c = {uint8_t(200 + (x * 7 + y * 3) % 55), uint8_t((x * 5) % 40), uint8_t((y * 3) % 50), 255};
        if ((y % 64) < 16) c = {255, 120, 120, 255};
    }
    if (kind == 1) { c.r = uint8_t(x); c.g = uint8_t(y); c.b = uint8_t(x ^ y); c.a = uint8_t((x * 3 + y * 5) & 255); }
    if (kind == 2) { c.r = uint8_t(x * 13 + y * 7); c.g = uint8_t(x * 3 + y * 29); c.b = uint8_t(x * 17 ^ y * 11); c.a = uint8_t(128 + ((x + y) & 127)); }
    return c;
}
static uint16_t to565(RGBA c) { return uint16_t(((c.r >> 3) << 11) | ((c.g >> 2) << 5) | (c.b >> 3)); }

static void put_bytes(HybridSimHarness& h, uint32_t addr, const std::vector<uint8_t>& mem) {
    for (size_t i = 0; i < mem.size(); i += 4) {
        uint32_t w = (uint32_t(mem[i]) << 24) | (uint32_t(mem[i+1]) << 16) | (uint32_t(mem[i+2]) << 8) | mem[i+3];
        h.mem_write32(addr + i, w);
    }
}

static std::vector<uint8_t> encode_tex(int fmt, int kind, std::vector<uint16_t>& tlut) {
    std::vector<uint8_t> m;
    auto P = [&](int x, int y) { if (x >= TW) x = TW - 1; if (y >= TH) y = TH - 1; return pattern(x, y, kind); };
    if (fmt == 6) {
        for (int ty = 0; ty < TH; ty += 4) for (int tx = 0; tx < TW; tx += 4) {
            for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) { RGBA c = P(tx+x, ty+y); m.push_back(c.a); m.push_back(c.r); }
            for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) { RGBA c = P(tx+x, ty+y); m.push_back(c.g); m.push_back(c.b); }
        }
    } else if (fmt == 9) {
        tlut.clear();
        for (int i = 0; i < 256; i++) tlut.push_back(to565({uint8_t(i*37), uint8_t(i*91), uint8_t(i*17), 255}));
        auto idx = [&](int x, int y) { RGBA c = P(x, y); return int((c.r*3 + c.g*5 + c.b*7 + x + y) % 256); };
        for (int ty = 0; ty < TH; ty += 4) for (int tx = 0; tx < TW; tx += 8)
            for (int y = 0; y < 4; y++) for (int x = 0; x < 8; x++) m.push_back(uint8_t(idx(tx+x, ty+y)));
    } else if (fmt == 0xE) {
        for (int ty = 0; ty < TH; ty += 8) for (int tx = 0; tx < TW; tx += 8)
            for (int by = 0; by < 8; by += 4) for (int bx = 0; bx < 8; bx += 4) {
                int mn = 1e9, mx = -1; RGBA cmin = {0,0,0,255}, cmax = {0,0,0,255};
                for (int y = 0; y < 4; y++) for (int x = 0; x < 4; x++) {
                    RGBA c = P(tx+bx+x, ty+by+y); int l = c.r*3 + c.g*6 + c.b;
                    if (l < mn) { mn = l; cmin = c; } if (l > mx) { mx = l; cmax = c; }
                }
                uint16_t c0 = to565(cmax), c1 = to565(cmin);
                if (c0 < c1) std::swap(c0, c1);
                if (c0 == c1 && c0 < 0xFFFF) c0++;
                m.push_back(c0 >> 8); m.push_back(c0 & 255); m.push_back(c1 >> 8); m.push_back(c1 & 255);
                auto ex = [](uint16_t c, int& r, int& g, int& b) { r = ((c >> 11) & 31) << 3; g = ((c >> 5) & 63) << 2; b = (c & 31) << 3; };
                int pr[4], pg[4], pb[4];
                ex(c0, pr[0], pg[0], pb[0]); ex(c1, pr[1], pg[1], pb[1]);
                pr[2]=(2*pr[0]+pr[1])/3; pg[2]=(2*pg[0]+pg[1])/3; pb[2]=(2*pb[0]+pb[1])/3;
                pr[3]=(pr[0]+2*pr[1])/3; pg[3]=(pg[0]+2*pg[1])/3; pb[3]=(pb[0]+2*pb[1])/3;
                for (int y = 0; y < 4; y++) {
                    uint8_t row = 0;
                    for (int x = 0; x < 4; x++) {
                        RGBA c = P(tx+bx+x, ty+by+y);
                        int best = 0, bd = 1 << 30;
                        for (int k = 0; k < 4; k++) { int d = (c.r-pr[k])*(c.r-pr[k])+(c.g-pg[k])*(c.g-pg[k])+(c.b-pb[k])*(c.b-pb[k]); if (d < bd) { bd = d; best = k; } }
                        row |= uint8_t(best << (6 - 2*x));
                    }
                    m.push_back(row);
                }
            }
    }
    while (m.size() % 4) m.push_back(0);
    return m;
}

static void setup_common(std::vector<uint8_t>& s) {
    push_xf(s, 0x0000, { f2u(1.0f), f2u(0.0f), f2u(0.0f), f2u(0.0f), f2u(0.0f), f2u(1.0f), f2u(0.0f), f2u(0.0f), f2u(0.0f), f2u(0.0f), f2u(1.0f), f2u(0.0f) });
    push_xf(s, 0x00F0, { f2u(1.0f), f2u(0.0f), f2u(0.0f), f2u(0.0f), f2u(0.0f), f2u(1.0f), f2u(0.0f), f2u(0.0f), f2u(0.0f), f2u(0.0f), f2u(1.0f), f2u(0.0f) });
    push_xf(s, 0x101A, { f2u(320.0f), f2u(-240.0f), f2u(16777215.0f), f2u(662.0f), f2u(582.0f), f2u(16777215.0f) });
    push_xf(s, 0x1020, { f2u(1.0f), f2u(0.0f), f2u(1.3333333f), f2u(0.0f), f2u(-5.0f/9995.0f), f2u(-(10000.0f*5.0f)/9995.0f), 0u });
    push_xf(s, 0x1009, {1u}); push_xf(s, 0x100E, {1u}); push_xf(s, 0x1010, {1u});
    push_xf(s, 0x103F, {1u}); push_xf(s, 0x1040, {(4u << 7)});
    push_cp(s, 0x50, (1u << 9) | (1u << 13));
    push_cp(s, 0x60, 1u);
    push_cp(s, 0x70, (1u << 0) | (4u << 1) | (5u << 14) | (1u << 21) | (4u << 22) | (1u << 30));
    push_bp(s, 0x40, 0x000000);
    push_bp(s, 0x20, 0x000000);
    push_bp(s, 0x21, (639u << 12) | 479u);
    push_bp(s, 0xEE, 0x000000);
    push_bp(s, 0xF1, 0x000000);
}

struct Case { std::string name; int fmt; bool bilinear; bool blend; float scale; };

static int compare_ppm(const std::string& got_path, const std::string& golden_path) {
    FILE* fg = fopen(golden_path.c_str(), "rb");
    FILE* fb = fopen(got_path.c_str(), "rb");
    if (!fg || !fb) { printf("FAIL: cannot open %s or %s\n", got_path.c_str(), golden_path.c_str()); return -1; }
    std::vector<uint8_t> g(640*480*3 + 64), b(640*480*3 + 64);
    size_t ng = fread(g.data(), 1, g.size(), fg); fclose(fg);
    size_t nb = fread(b.data(), 1, b.size(), fb); fclose(fb);
    if (ng != nb) { printf("FAIL: size mismatch %zu vs %zu\n", nb, ng); return -1; }
    int diffs = 0;
    size_t hdr = 15; // "P6\n640 480\n255\n"
    for (size_t i = hdr; i + 2 < ng; i += 3) {
        if (g[i] != b[i] || g[i+1] != b[i+1] || g[i+2] != b[i+2]) diffs++;
    }
    return diffs;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    std::string outdir = (argc > 1) ? argv[1] : "/data/misterplex/kv260-cores/builds-gc/hybrid_lane";
    std::string goldendir = "/data/misterplex/kv260-cores/builds-gc/phase21_wave3/diag/b9_gx_logo/out";

    int total_fails = 0;

    // 1. Bridge CSR, 40.5 MHz Timebase, and Flipper MMIO pass-through test
    {
        HybridSimHarness h;
        uint32_t id = h.ps_read(GC_HYB_REG_ID);
        printf("[CSR] REG_BRIDGE_ID = 0x%08X (expect 0x%08X)\n", id, GC_HYB_MAGIC);
        if (id != GC_HYB_MAGIC) { printf("[FAIL] Bad BRIDGE_ID\n"); total_fails++; }

        uint32_t tb0 = h.ps_read(GC_HYB_REG_TB_LO);
        for (int i = 0; i < 400; i++) h.tick();
        uint32_t tb1 = h.ps_read(GC_HYB_REG_TB_LO);
        uint32_t dtb = tb1 - tb0;
        printf("[TB]  40.5MHz TB delta over 400 cyc @ TB_CLK_DIV=4: %u (expect ~100..104)\n", dtb);
        if (dtb < 98 || dtb > 110) { printf("[FAIL] TB rate wrong\n"); total_fails++; }

        // Flipper PI_INTMR (0xCC00_3004) 32-bit write + readback through ps_gekko_bridge
        h.ps_write(GC_HYB_MMIO32_OFF + 0x3004, 0x00001234u);
        uint32_t intmr = h.ps_read(GC_HYB_MMIO32_OFF + 0x3004);
        printf("[MMIO] PI_INTMR write 0x1234 -> read 0x%08X\n", intmr);
        if ((intmr & 0xFFFFu) != 0x1234u) { printf("[FAIL] PI_INTMR mismatch\n"); total_fails++; }
    }

    // 2. End-to-end GX Logo rendering through ps_gekko_bridge WGP -> gekko_wgp -> flipper_gx_cp -> EFB peek
    std::vector<Case> cases = {
        {"rgba8_bilin",   6,   true, false, 1.0f},
        {"ci8_bilin_bl",  9,   true, true,  1.0f},
        {"cmpr_bilin_bl", 0xE, true, true,  1.0f},
    };

    for (auto& cs : cases) {
        HybridSimHarness h;
        uint32_t texbase = 0x20000;
        std::vector<uint16_t> tlut;
        auto tex = encode_tex(cs.fmt, 0, tlut);
        put_bytes(h, texbase, tex);
        if (!tlut.empty()) {
            std::vector<uint8_t> tm;
            for (auto v : tlut) { tm.push_back(v >> 8); tm.push_back(v & 255); }
            put_bytes(h, 0x10000, tm);
        }

        std::vector<uint8_t> s;
        setup_common(s);
        // Blue background quad
        push_bp(s, 0x41, 0x000018); push_bp(s, 0xF3, 0x3F0000);
        push_bp(s, 0x00, (1u << 14) | 1u); push_bp(s, 0x28, (4u << 7));
        push_bp(s, 0xC0, (15u) | (15u << 4) | (15u << 8) | (10u << 12) | (1u << 19));
        push_bp(s, 0xC1, (7u) | (7u << 3) | (7u << 6) | (5u << 9) | (1u << 19));
        push_prim(s, 0x80, {{-100,100,-100,60,100,240,255,0,0}, {100,100,-100,60,100,240,255,0,0},
                            {100,-100,-100,60,100,240,255,0,0}, {-100,-100,-100,60,100,240,255,0,0}});

        // Texture setup
        push_bp(s, 0x66, 0x000000);
        uint32_t mode0 = cs.bilinear ? ((1u << 4) | (4u << 5)) : 0u;
        push_bp(s, 0x80, mode0);
        push_bp(s, 0x88, (uint32_t(cs.fmt) << 20) | (uint32_t(TH - 1) << 10) | uint32_t(TW - 1));
        push_bp(s, 0x94, texbase >> 5);
        push_bp(s, 0x30, TW - 1); push_bp(s, 0x31, TH - 1);
        if (!tlut.empty()) {
            push_bp(s, 0x64, 0x10000 >> 5);
            push_bp(s, 0x98, (1u << 10));
            push_bp(s, 0x65, (uint32_t(tlut.size() / 16) << 10));
        }
        push_bp(s, 0x41, cs.blend ? (0x000019u | (5u << 5) | (4u << 8)) : 0x000018u);
        push_bp(s, 0xF3, 0x3F0000);
        push_bp(s, 0x00, (1u << 14) | 1u);
        uint32_t tref0 = ((1u << 6) | (4u << 7)) | (((1u << 6) | (4u << 7)) << 12);
        push_bp(s, 0x28, tref0); push_bp(s, 0x29, tref0);
        push_bp(s, 0xC0, (15u) | (15u << 4) | (15u << 8) | (8u << 12) | (1u << 19));
        push_bp(s, 0xC1, (7u) | (7u << 3) | (7u << 6) | (4u << 9) | (1u << 19));
        float x0=-80, y0=80, x1=80, y1=-80, us=cs.scale/TW, vs=cs.scale/TH;
        push_prim(s, 0x80, {{x0,y0,-100,255,255,255,255,0,0}, {x1,y0,-100,255,255,255,255,(x1-x0)*us,0},
                            {x1,y1,-100,255,255,255,255,(x1-x0)*us,(y0-y1)*vs}, {x0,y1,-100,255,255,255,255,0,(y0-y1)*vs}});

        uint64_t cyc0 = h.cycles;
        h.send_wgp_bytes(s);
        h.wait_gx_idle();
        uint64_t render_cyc = h.cycles - cyc0;
        uint32_t wgp_cnt = h.ps_read(GC_HYB_REG_WGP_CNT);

        // Read back full 640x480 EFB through ps_gekko_bridge auto-increment EFB peek!
        std::string outpath = outdir + "/hybrid_" + cs.name + ".ppm";
        FILE* f = fopen(outpath.c_str(), "wb");
        fprintf(f, "P6\n640 480\n255\n");
        for (int y = 0; y < 480; y++) {
            h.ps_write(GC_HYB_REG_EFB_CTRL, 1); // auto-inc +4 per pixel
            h.ps_write(GC_HYB_REG_EFB_ADDR, (uint32_t(y) << 12));
            for (int x = 0; x < 640; x++) {
                uint32_t p = h.ps_read(GC_HYB_REG_EFB_DATA);
                uint8_t rgb[3] = {uint8_t(p >> 16), uint8_t(p >> 8), uint8_t(p)};
                fwrite(rgb, 1, 3, f);
            }
        }
        fclose(f);

        std::string golden = goldendir + "/golden_" + cs.name + ".ppm";
        int diffs = compare_ppm(outpath, golden);
        printf("[LOGO %s] render_cyc=%llu (%.3f ms @ 162MHz) wgp_writes=%u diffpx=%d -> %s\n",
               cs.name.c_str(), (unsigned long long)render_cyc, double(render_cyc) / 162000.0,
               wgp_cnt, diffs, (diffs == 0) ? "PASS" : "FAIL");
        if (diffs != 0) total_fails++;
    }

    printf("\nSUMMARY: HYBRID_BRIDGE_LOGO %s (fails=%d)\n", total_fails == 0 ? "PASSED" : "FAILED", total_fails);
    return total_fails == 0 ? 0 : 1;
}
