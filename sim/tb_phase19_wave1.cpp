// sim/tb_phase19_wave1.cpp — Phase 19 / Wave 1 Batch 2 Comprehensive Verilator Gate
// Runs on full gamecube_top (with realistic 10-cycle HP0/HP2/HP3 AXI4 DDR4):
//   TEST 1 (S4): 2-Cycle LUT Perspective & Ortho Fog Accuracy across full Z/A/B/C range
//                & ALL curve modes (LIN/EXP/EXP2/BEXP/BEXP2 + ORTHO_LIN), verifying max error <= 1 LSB/255,
//                plus 32x32 fogged quad throughput!
//   TEST 2 (S3): Parallel 2x2 Bilinear TEX Golden Accuracy across 6 GC formats
//                (RGB565 intra/cross-tile, RGB5A3 alpha+color, RGBA8 2-pass 64B tiles, IA8,
//                 CI8 + 4-port TLUT, CMPR/DXT1 4-color & 3-color) + Hardware Mipmap LOD (TX_SETMODE1)
//                + 32B ARLEN=3 HP2 burst tile fill & warm bilinear cycles/pixel speedup!
//   TEST 3 (S4): Early-Z-First Occlusion Rejection Speedup (< 5 cyc/px occluded pass vs ~25+ cyc/px)
//                & correctness (zero overwrite + late-Z alpha-test preservation)!
//   TEST 4 (S6): CPU Cache, Coherency, DI Range Invalidation & Fast FPU:
//                (4a) L2 cached-store write-update coherency (store -> evict L1D$ -> hit L2 w/ 0 DDR4 AR!)
//                (4b) L1 I$ 32B burst fill (8 insns in 1 ARLEN=3 burst, zero L1D$ pollution!)
//                (4c) dcbf/dcbi does NOT wipe L1 I$ (0 DDR4 AR on aliased code!)
//                (4d) Real-mode MEM1 (0x0005_0000) caching (1 cold burst across 64 loads!)
//                (4e) DI range invalidation invalidates target range WITHOUT evicting unrelated L1D$/L1I$!
//                (4f) Fast fres / ps_res LUT accuracy (< 1/4096 rel err) & cycle speedup + exact FP32 fdivs/ps_div!
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "Vgamecube_top.h"
#include "verilated.h"
#include "common/axi4_ddr4_model.hpp"

static inline uint32_t f2u(float f) {
    uint32_t u = 0;
    std::memcpy(&u, &f, 4);
    return u;
}
static inline float u2f(uint32_t u) {
    float f = 0.0f;
    std::memcpy(&f, &u, 4);
    return f;
}
static inline uint32_t fp32_to_fog20(float f) {
    return (f2u(f) >> 12) & 0xFFFFFu;
}
static inline double fog20_to_double(uint32_t f20) {
    uint32_t u = (f20 & 0xFFFFFu) << 12;
    return static_cast<double>(u2f(u));
}

// =============================================================================
// PPC750CXe Assembler Helpers
// =============================================================================
namespace ppc {
    static inline uint32_t addi(int rd, int ra, int16_t simm)   { return (14u<<26)|(rd<<21)|(ra<<16)|uint16_t(simm); }
    static inline uint32_t addis(int rd, int ra, int16_t simm)  { return (15u<<26)|(rd<<21)|(ra<<16)|uint16_t(simm); }
    static inline uint32_t ori(int ra, int rs, uint16_t uimm)   { return (24u<<26)|(rs<<21)|(ra<<16)|uimm; }
    static inline uint32_t andi_rc(int ra, int rs, uint16_t u)  { return (28u<<26)|(rs<<21)|(ra<<16)|u; }
    static inline uint32_t add(int rd, int ra, int rb)          { return (31u<<26)|(rd<<21)|(ra<<16)|(rb<<11)|(266u<<1); }
    static inline uint32_t subf(int rd, int ra, int rb)         { return (31u<<26)|(rd<<21)|(ra<<16)|(rb<<11)|(40u<<1); }
    static inline uint32_t lwz(int rd, int16_t d, int ra)       { return (32u<<26)|(rd<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t stw(int rs, int16_t d, int ra)       { return (36u<<26)|(rs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t sth(int rs, int16_t d, int ra)       { return (44u<<26)|(rs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t stb(int rs, int16_t d, int ra)       { return (38u<<26)|(rs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t lfs(int frd, int16_t d, int ra)      { return (48u<<26)|(frd<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t stfs(int frs, int16_t d, int ra)     { return (52u<<26)|(frs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t psq_l(int frd, int16_t d, int ra, int w, int i) {
        return (56u<<26)|(frd<<21)|(ra<<16)|((w&1)<<15)|((i&7)<<12)|(uint16_t(d)&0xFFFu);
    }
    static inline uint32_t psq_st(int frs, int16_t d, int ra, int w, int i) {
        return (60u<<26)|(frs<<21)|(ra<<16)|((w&1)<<15)|((i&7)<<12)|(uint16_t(d)&0xFFFu);
    }
    static inline uint32_t fres(int frd, int frb)               { return (59u<<26)|(frd<<21)|(frb<<11)|(24u<<1); }
    static inline uint32_t fdivs(int frd, int fra, int frb)     { return (59u<<26)|(frd<<21)|(fra<<16)|(frb<<11)|(18u<<1); }
    static inline uint32_t ps_res(int frd, int frb)             { return (4u<<26)|(frd<<21)|(frb<<11)|(24u<<1); }
    static inline uint32_t ps_div(int frd, int fra, int frb)    { return (4u<<26)|(frd<<21)|(fra<<16)|(frb<<11)|(18u<<1); }
    static inline uint32_t dcbf(int ra, int rb)                 { return (31u<<26)|(ra<<16)|(rb<<11)|(86u<<1); }
    static inline uint32_t dcbi(int ra, int rb)                 { return (31u<<26)|(ra<<16)|(rb<<11)|(470u<<1); }
    static inline uint32_t dcbst(int ra, int rb)                { return (31u<<26)|(ra<<16)|(rb<<11)|(54u<<1); }
    static inline uint32_t sync_op()                            { return (31u<<26)|(598u<<1); }
    static inline uint32_t mftb_lo(int rd)                      { uint32_t s = ((268u&31u)<<5)|((268u>>5)&31u); return (31u<<26)|(rd<<21)|(s<<11)|(371u<<1); }
    static inline uint32_t mtspr(int spr, int rs)               { uint32_t s = ((spr&31u)<<5)|((spr>>5)&31u); return (31u<<26)|(rs<<21)|(s<<11)|(467u<<1); }
    static inline uint32_t blr()                                { return (19u<<26)|(20u<<21)|(16u<<1); }
    static inline uint32_t bctrl()                              { return (19u<<26)|(20u<<21)|(528u<<1)|1u; }
    static inline uint32_t beq(int16_t rel)                     { return (16u<<26)|(12u<<21)|(2u<<16)|(uint16_t(rel)&0xFFFCu); }
    static inline uint32_t bdnz(int16_t rel)                    { return (16u<<26)|(16u<<21)|(uint16_t(rel)&0xFFFCu); }
    static inline uint32_t b(int32_t rel)                       { return (18u<<26)|(uint32_t(rel)&0x03FFFFFCu); }

    static inline void emit_li32(std::vector<uint32_t>& c, int rd, uint32_t v) {
        c.push_back(addis(rd, 0, int16_t(v >> 16)));
        c.push_back(ori(rd, rd, uint16_t(v & 0xFFFFu)));
    }
    // r24 = WGP 0xCC00_8000, r22 = PE 0xCC00_1000, r23 = PI 0xCC00_3000
    static inline void emit_wgp_u8(std::vector<uint32_t>& c, uint8_t b) {
        c.push_back(addi(3, 0, int16_t(b)));
        c.push_back(stb(3, 0, 24));
    }
    static inline void emit_wgp_u16(std::vector<uint32_t>& c, uint16_t v) {
        c.push_back(ori(3, 0, v));
        c.push_back(sth(3, 0, 24));
    }
    static inline void emit_wgp_u32(std::vector<uint32_t>& c, uint32_t v) {
        emit_li32(c, 3, v);
        c.push_back(stw(3, 0, 24));
    }
    static inline void emit_wgp_bp(std::vector<uint32_t>& c, uint8_t reg, uint32_t val24) {
        emit_wgp_u8(c, 0x61);
        emit_wgp_u32(c, (uint32_t(reg) << 24) | (val24 & 0xFFFFFFu));
    }
    static inline void emit_wgp_cp(std::vector<uint32_t>& c, uint8_t reg, uint32_t val) {
        emit_wgp_u8(c, 0x08);
        emit_wgp_u8(c, reg);
        emit_wgp_u32(c, val);
    }
    static inline void emit_wgp_xf(std::vector<uint32_t>& c, uint16_t addr, const std::vector<uint32_t>& vals) {
        emit_wgp_u8(c, 0x10);
        emit_wgp_u16(c, uint16_t(vals.size() - 1));
        emit_wgp_u16(c, addr);
        for (uint32_t v : vals) emit_wgp_u32(c, v);
    }
    static inline void emit_draw_done_and_wait(std::vector<uint32_t>& c) {
        emit_wgp_bp(c, 0x45, 0x000002); // BP_DRAW_DONE
        c.push_back(addi(10, 0, 0));
        for (int p = 0; p < 8; p++) c.push_back(stw(10, 0, 24)); // 32B GXFlush NOP pad
        size_t poll = c.size();
        c.push_back(lwz(13, 0x00, 23)); // PI_INTSR
        c.push_back(andi_rc(13, 13, 0x0400)); // PE_FINISH
        c.push_back(beq(int16_t((int(poll) - int(c.size())) * 4)));
        c.push_back(addi(11, 0, 0x000A));
        c.push_back(sth(11, 0x0A, 22)); // Clear PE_FINISH
    }
    static inline void emit_efb_peek(std::vector<uint32_t>& c, int rd, int x, int y, bool is_z) {
        uint32_t addr = 0xC8000000u | (is_z ? 0x00400000u : 0u) | (uint32_t(y) << 12) | (uint32_t(x) << 2);
        emit_li32(c, 14, addr);
        c.push_back(lwz(rd, 0, 14));
    }
    // Emit a Display List call (GX_CALL_DL = 0x40, addr, size) into WGP
    static inline void emit_call_dl(std::vector<uint32_t>& c, uint32_t dl_pa, uint32_t dl_size) {
        emit_wgp_u8(c, 0x40);
        emit_wgp_u32(c, dl_pa);
        emit_wgp_u32(c, dl_size);
    }
    // Signal a 15-bit checkpoint tag to uncached mailbox 0xC001_0000 using scratch r29 (2 insns, never clobbers r3!)
    static inline void emit_checkpoint(std::vector<uint32_t>& c, uint16_t tag) {
        c.push_back(addi(29, 0, int16_t(tag)));
        c.push_back(stw(29, 0x00, 27)); // r27 = 0xC001_0000 uncached mailbox!
    }
    // Pad code with NOPs to the next 32B I$ cache-line boundary (8 instructions)
    static inline void align_icache32(std::vector<uint32_t>& c) {
        while (c.size() & 7u) c.push_back(ori(0, 0, 0));
    }
}

// GX Display List Byte Stream Helpers (much faster than CPU emitting every vertex!)
struct DlBuilder {
    std::vector<uint8_t> b;
    void u8(uint8_t v)   { b.push_back(v); }
    void u16(uint16_t v) { b.push_back(v >> 8); b.push_back(v & 0xFF); }
    void u32(uint32_t v) { b.push_back(v >> 24); b.push_back((v >> 16) & 0xFF); b.push_back((v >> 8) & 0xFF); b.push_back(v & 0xFF); }
    void f32(float f)    { u32(f2u(f)); }
    void bp(uint8_t reg, uint32_t val) { u8(0x61); u32((uint32_t(reg) << 24) | (val & 0xFFFFFFu)); }
    void cp(uint8_t reg, uint32_t val) { u8(0x08); u8(reg); u32(val); }
    void xf(uint16_t addr, const std::vector<uint32_t>& vals) {
        u8(0x10); u16(uint16_t(vals.size() - 1)); u16(addr);
        for (uint32_t v : vals) u32(v);
    }
    // Emit a 2-triangle quad (6 vertices: XYZ F32 + RGBA8 + ST F32) in ortho or persp space
    void quad(float x0, float y0, float x1, float y1, float z,
              uint8_t r, uint8_t g, uint8_t bl, uint8_t a,
              float u0, float v0, float u1, float v1) {
        auto vtx = [&](float x, float y, float u, float v) {
            f32(x); f32(y); f32(z);
            u8(r); u8(g); u8(bl); u8(a);
            f32(u); f32(v);
        };
        u8(0x90); u16(6); // GX_TRIANGLES | VAT0
        vtx(x0, y0, u0, v0); vtx(x1, y0, u1, v0); vtx(x1, y1, u1, v1);
        vtx(x0, y0, u0, v0); vtx(x1, y1, u1, v1); vtx(x0, y1, u0, v1);
    }
    uint32_t flush_to_mem(Axi4MemBacking& mem, uint32_t mem1_pa) {
        while (b.size() & 31u) b.push_back(0x00); // 32B align
        for (size_t i = 0; i < b.size(); i += 4) {
            uint32_t w = (uint32_t(b[i])<<24)|(uint32_t(b[i+1])<<16)|(uint32_t(b[i+2])<<8)|uint32_t(b[i+3]);
            mem.write32_be(0x40000000u + mem1_pa + uint32_t(i), w);
        }
        return uint32_t(b.size());
    }
};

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

// =============================================================================
// Exact Double-Precision Reference Model for GC Fog
// =============================================================================
static uint8_t ref_fog_blend(uint8_t c, uint8_t fc, uint8_t f) {
    return uint8_t(((int(c) * (256 - int(f))) + (int(fc) * int(f)) + 128) >> 8);
}
static uint8_t ref_fog_factor_exact(uint32_t z24, uint32_t bp_ee, uint32_t bp_ef,
                                    uint32_t bp_f0, uint32_t bp_f1) {
    int fsel = (bp_f1 >> 21) & 7;
    bool is_ortho = ((bp_f1 >> 20) & 1) != 0;
    double A = fog20_to_double(bp_ee & 0xFFFFFu);
    double C = fog20_to_double(bp_f1 & 0xFFFFFu);
    double ze_f = 0.0;
    if (is_ortho) {
        double z_norm = double(z24) / 16777216.0;
        ze_f = A * z_norm - C;
    } else {
        double b_mag = double(bp_ef & 0xFFFFFFu);
        int b_shift = int(bp_f0 & 0x1Fu);
        double denom = b_mag - double(z24 >> b_shift);
        if (denom <= 0.0) {
            ze_f = (A < 0.0) ? 0.0 : 1.0;
        } else {
            double b_scaled = denom / 16777216.0; // 2^24 (matches A_f = A / 2^b_shift & z >> b_shift)
            ze_f = (A / b_scaled) - C;
        }
    }
    if (ze_f < 0.0) ze_f = 0.0;
    if (ze_f > 1.0) ze_f = 1.0;
    double curve = 0.0;
    switch (fsel) {
        case 2: curve = ze_f; break;
        case 4: curve = 1.0 - std::pow(2.0, -8.0 * ze_f); break;
        case 5: curve = 1.0 - std::pow(2.0, -8.0 * ze_f * ze_f); break;
        case 6: curve = std::pow(2.0, -8.0 * (1.0 - ze_f)); break;
        case 7: curve = std::pow(2.0, -8.0 * (1.0 - ze_f) * (1.0 - ze_f)); break;
        default: curve = 0.0; break;
    }
    int fi = int(std::lround(curve * 255.0));
    return uint8_t(std::clamp(fi, 0, 255));
}

// =============================================================================
// Texture Generation & Exact Q8.8 Bilinear Reference Helpers
// =============================================================================
struct RGBA { uint8_t r, g, b, a; };

static RGBA decode_rgb565(uint16_t p) {
    uint8_t r5 = (p >> 11) & 31, g6 = (p >> 5) & 63, b5 = p & 31;
    return { uint8_t((r5 << 3) | (r5 >> 2)), uint8_t((g6 << 2) | (g6 >> 4)), uint8_t((b5 << 3) | (b5 >> 2)), 255 };
}
static RGBA decode_rgb5a3(uint16_t p) {
    if (p & 0x8000u) {
        uint8_t r5 = (p >> 10) & 31, g5 = (p >> 5) & 31, b5 = p & 31;
        return { uint8_t((r5 << 3) | (r5 >> 2)), uint8_t((g5 << 3) | (g5 >> 2)), uint8_t((b5 << 3) | (b5 >> 2)), 255 };
    } else {
        uint8_t a3 = (p >> 12) & 7, r4 = (p >> 8) & 15, g4 = (p >> 4) & 15, b4 = p & 15;
        return { uint8_t((r4 << 4) | r4), uint8_t((g4 << 4) | g4), uint8_t((b4 << 4) | b4), uint8_t((a3 << 5) | (a3 << 2) | (a3 >> 1)) };
    }
}
static RGBA bilin_ref(RGBA t00, RGBA t10, RGBA t01, RGBA t11, int fu, int fv) {
    int wx0 = 16 - fu, wx1 = fu, wy0 = 16 - fv, wy1 = fv;
    int w0 = wx0 * wy0, w1 = wx1 * wy0, w2 = wx0 * wy1, w3 = wx1 * wy1;
    auto bch = [&](int c0, int c1, int c2, int c3) -> uint8_t {
        return uint8_t((c0 * w0 + c1 * w1 + c2 * w2 + c3 * w3 + 128) >> 8);
    };
    return {
        bch(t00.r, t10.r, t01.r, t11.r),
        bch(t00.g, t10.g, t01.g, t11.g),
        bch(t00.b, t10.b, t01.b, t11.b),
        bch(t00.a, t10.a, t01.a, t11.a)
    };
}

// Populate 16x16 tiled textures in MEM1 and store their exact pixel grids for bilinear verification
static RGBA tex_rgb565_grid[16][16];
static RGBA tex_rgb5a3_grid[16][16];
static RGBA tex_rgba8_grid[16][16];
static RGBA tex_ia8_grid[16][16];
static RGBA tex_ci8_grid[16][16];
static RGBA tex_cmpr_grid[16][16];

static void build_test_textures(Axi4MemBacking& mem) {
    // 1) RGB565 16x16 @ PA 0x0020_0000 (4x4 tiles, 32B/tile = 512B)
    for (int y = 0; y < 16; y++) {
        for (int x = 0; x < 16; x += 2) {
            auto mk = [](int px, int py) -> uint16_t {
                uint16_t r5 = uint16_t((px * 2) & 31);
                uint16_t g6 = uint16_t((py * 4) & 63);
                uint16_t b5 = uint16_t(((px + py) * 3) & 31);
                return uint16_t((r5 << 11) | (g6 << 5) | b5);
            };
            uint16_t p0 = mk(x, y), p1 = mk(x + 1, y);
            tex_rgb565_grid[y][x]     = decode_rgb565(p0);
            tex_rgb565_grid[y][x + 1] = decode_rgb565(p1);
            int tx = x >> 2, ty = y >> 2, bx = x & 3, by = y & 3;
            uint32_t off = uint32_t((ty * 4 + tx) * 32 + (by * 4 + bx) * 2);
            mem.write32_be(0x40200000u + off, (uint32_t(p0) << 16) | p1);
        }
    }

    // 2) RGB5A3 16x16 @ PA 0x0020_1000 (mix of opaque & alpha pixels across tile boundary)
    for (int y = 0; y < 16; y++) {
        for (int x = 0; x < 16; x += 2) {
            auto mk = [](int px, int py) -> uint16_t {
                if ((px + py) & 1) {
                    // Opaque RGB555
                    uint16_t r5 = uint16_t((px * 2 + 1) & 31);
                    uint16_t g5 = uint16_t((py * 2 + 1) & 31);
                    uint16_t b5 = uint16_t(31 - ((px + py) & 31));
                    return uint16_t(0x8000u | (r5 << 10) | (g5 << 5) | b5);
                } else {
                    // Translucent ARGB3444
                    uint16_t a3 = uint16_t(((px ^ py) & 7));
                    uint16_t r4 = uint16_t(px & 15);
                    uint16_t g4 = uint16_t(py & 15);
                    uint16_t b4 = uint16_t((px + py) & 15);
                    return uint16_t((a3 << 12) | (r4 << 8) | (g4 << 4) | b4);
                }
            };
            uint16_t p0 = mk(x, y), p1 = mk(x + 1, y);
            tex_rgb5a3_grid[y][x]     = decode_rgb5a3(p0);
            tex_rgb5a3_grid[y][x + 1] = decode_rgb5a3(p1);
            int tx = x >> 2, ty = y >> 2, bx = x & 3, by = y & 3;
            uint32_t off = uint32_t((ty * 4 + tx) * 32 + (by * 4 + bx) * 2);
            mem.write32_be(0x40201000u + off, (uint32_t(p0) << 16) | p1);
        }
    }

    // 3) RGBA8 16x16 @ PA 0x0020_2000 (4x4 tiles, 64B/tile: 32B AR + 32B GB!)
    for (int y = 0; y < 16; y++) {
        for (int x = 0; x < 16; x += 2) {
            auto mk = [](int px, int py) -> RGBA {
                return { uint8_t(px * 16 + 7), uint8_t(py * 16 + 3), uint8_t((px * 9 + py * 13) & 255), uint8_t(128 + ((px * 5 + py * 7) & 127)) };
            };
            RGBA c0 = mk(x, y), c1 = mk(x + 1, y);
            tex_rgba8_grid[y][x]     = c0;
            tex_rgba8_grid[y][x + 1] = c1;
            int tx = x >> 2, ty = y >> 2, bx = x & 3, by = y & 3;
            uint32_t tbase = uint32_t((ty * 4 + tx) * 64);
            uint32_t sub   = uint32_t((by * 4 + bx) * 2);
            uint32_t ar_w  = (uint32_t(c0.a) << 24) | (uint32_t(c0.r) << 16) | (uint32_t(c1.a) << 8) | c1.r;
            uint32_t gb_w  = (uint32_t(c0.g) << 24) | (uint32_t(c0.b) << 16) | (uint32_t(c1.g) << 8) | c1.b;
            mem.write32_be(0x40202000u + tbase + sub, ar_w);
            mem.write32_be(0x40202000u + tbase + 32 + sub, gb_w);
        }
    }

    // 4) IA8 16x16 @ PA 0x0020_3000 (4x4 tiles, 32B/tile, high byte=A, low byte=I)
    for (int y = 0; y < 16; y++) {
        for (int x = 0; x < 16; x += 2) {
            auto mk = [](int px, int py) -> uint16_t {
                uint8_t a = uint8_t(64 + px * 11);
                uint8_t i = uint8_t(16 + py * 14 + px * 3);
                return uint16_t((uint16_t(a) << 8) | i);
            };
            uint16_t p0 = mk(x, y), p1 = mk(x + 1, y);
            tex_ia8_grid[y][x]     = { uint8_t(p0 & 0xFF), uint8_t(p0 & 0xFF), uint8_t(p0 & 0xFF), uint8_t(p0 >> 8) };
            tex_ia8_grid[y][x + 1] = { uint8_t(p1 & 0xFF), uint8_t(p1 & 0xFF), uint8_t(p1 & 0xFF), uint8_t(p1 >> 8) };
            int tx = x >> 2, ty = y >> 2, bx = x & 3, by = y & 3;
            uint32_t off = uint32_t((ty * 4 + tx) * 32 + (by * 4 + bx) * 2);
            mem.write32_be(0x40203000u + off, (uint32_t(p0) << 16) | p1);
        }
    }

    // 5) CI8 16x16 @ PA 0x0020_4000 (8x4 tiles, 32B/tile) + 256-entry RGB565 TLUT @ PA 0x0020_5000
    uint16_t tlut[256];
    for (int i = 0; i < 256; i++) {
        uint16_t r5 = uint16_t((i * 3 + 5) & 31);
        uint16_t g6 = uint16_t((i * 5 + 11) & 63);
        uint16_t b5 = uint16_t((31 - (i & 31)) & 31);
        tlut[i] = uint16_t((r5 << 11) | (g6 << 5) | b5);
    }
    for (int i = 0; i < 256; i += 2) {
        mem.write32_be(0x40205000u + uint32_t(i * 2), (uint32_t(tlut[i]) << 16) | tlut[i + 1]);
    }
    for (int y = 0; y < 16; y++) {
        for (int x = 0; x < 16; x += 4) {
            uint8_t idx[4];
            for (int k = 0; k < 4; k++) {
                idx[k] = uint8_t((y * 16 + x + k) & 255);
                tex_ci8_grid[y][x + k] = decode_rgb565(tlut[idx[k]]);
            }
            int tx = x >> 3, ty = y >> 2, bx = x & 7, by = y & 3;
            uint32_t off = uint32_t((ty * 2 + tx) * 32 + by * 8 + bx);
            uint32_t w = (uint32_t(idx[0]) << 24) | (uint32_t(idx[1]) << 16) | (uint32_t(idx[2]) << 8) | idx[3];
            mem.write32_be(0x40204000u + off, w);
        }
    }

    // 6) CMPR/DXT1 16x16 @ PA 0x0020_6000 (2x2 tiles of 8x8, each tile = 4 sub-blocks of 4x4 = 32B)
    for (int ty = 0; ty < 2; ty++) {
        for (int tx = 0; tx < 2; tx++) {
            uint32_t tbase = 0x40206000u + uint32_t((ty * 2 + tx) * 32);
            for (int sb = 0; sb < 4; sb++) {
                int sbx = (sb & 1) * 4, sby = (sb >> 1) * 4;
                // Sub-block 0/2: 4-color (c0 > c1), Sub-block 1/3: 3-color + transparent (c0 <= c1)
                uint16_t c0 = (sb & 1) ? 0x18E3u : 0xF800u; // dark gray vs red
                uint16_t c1 = (sb & 1) ? 0xFFE0u : 0x001Fu; // yellow vs blue
                RGBA p0 = decode_rgb565(c0), p1 = decode_rgb565(c1);
                RGBA pal[4];
                pal[0] = p0; pal[1] = p1;
                if (c0 > c1) {
                    // Authentic GameCube Flipper CMPR 5/8 & 3/8 interpolation!
                    pal[2] = { uint8_t((5*p0.r + 3*p1.r) >> 3), uint8_t((5*p0.g + 3*p1.g) >> 3), uint8_t((5*p0.b + 3*p1.b) >> 3), 255 };
                    pal[3] = { uint8_t((3*p0.r + 5*p1.r) >> 3), uint8_t((3*p0.g + 5*p1.g) >> 3), uint8_t((3*p0.b + 5*p1.b) >> 3), 255 };
                } else {
                    // Authentic GameCube Flipper CMPR: idx==3 has RGB=(p0+p1)>>1, A=0!
                    pal[2] = { uint8_t((p0.r + p1.r) >> 1), uint8_t((p0.g + p1.g) >> 1), uint8_t((p0.b + p1.b) >> 1), 255 };
                    pal[3] = { uint8_t((p0.r + p1.r) >> 1), uint8_t((p0.g + p1.g) >> 1), uint8_t((p0.b + p1.b) >> 1), 0 };
                }
                uint32_t bits = 0;
                for (int r = 0; r < 4; r++) {
                    for (int c = 0; c < 4; c++) {
                        int sel = (r + c + sb) & 3;
                        bits = (bits << 2) | uint32_t(sel);
                        tex_cmpr_grid[ty * 8 + sby + r][tx * 8 + sbx + c] = pal[sel];
                    }
                }
                mem.write32_be(tbase + uint32_t(sb * 8 + 0), (uint32_t(c0) << 16) | c1);
                mem.write32_be(tbase + uint32_t(sb * 8 + 4), bits);
            }
        }
    }

    // 7) Mipmapped RGB565 16x16 @ PA 0x0020_7000:
    //    Mip 0 (16x16, 512B): solid RED   (0xF800 -> 255,0,0)
    //    Mip 1 ( 8x8,  128B): solid GREEN (0x07E0 -> 0,255,0)
    //    Mip 2 ( 4x4,   32B): solid BLUE  (0x001F -> 0,0,255)
    for (uint32_t i = 0; i < 512; i += 4) mem.write32_be(0x40207000u + i, 0xF800F800u);
    for (uint32_t i = 0; i < 128; i += 4) mem.write32_be(0x40207200u + i, 0x07E007E0u);
    for (uint32_t i = 0; i <  32; i += 4) mem.write32_be(0x40207280u + i, 0x001F001Fu);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    constexpr uint32_t DDR_LAT = 10;
    Axi4MemBacking mem;
    Axi4Ddr4Port hp0("HP0_CPU", mem, DDR_LAT);
    Axi4Ddr4Port hp2("HP2_GX",  mem, DDR_LAT);
    Axi4Ddr4Port hp3("HP3_DMA", mem, DDR_LAT);

    build_test_textures(mem);

    // =========================================================================
    // Build Display Lists in MEM1 @ 0x0018_0000+ for Tests 1, 2, 3
    // =========================================================================
    struct FogCase {
        const char* name;
        uint32_t bp_ee, bp_ef, bp_f0, bp_f1;
        float z_eye; // negative for perspective, or ortho z in [-1..0]
        bool is_ortho;
        int efb_x, efb_y;
    };
    std::vector<FogCase> fog_cases;

    auto add_persp_fog = [&](const char* name, float near_z, float far_z, float startz, float endz,
                             int fsel, float z_eye, int x, int y) {
        float A = (far_z * near_z) / ((far_z - near_z) * (endz - startz));
        float B = far_z / (far_z - near_z);
        float C = startz / (endz - startz);
        int b_expn = 1;
        float B_mant = B;
        while (B_mant > 1.0f) { B_mant *= 0.5f; b_expn++; }
        uint32_t b_mag = uint32_t(B_mant * 8388638.0f);
        float A_f = A / float(1 << b_expn);
        fog_cases.push_back({
            name,
            fp32_to_fog20(A_f),
            b_mag & 0xFFFFFFu,
            uint32_t(b_expn & 0x1F),
            (uint32_t(fsel) << 21) | fp32_to_fog20(C),
            z_eye, false, x, y
        });
    };

    // Sweep 1: Dolphin standard (near=5, far=10000, start=1000, end=6000) across 8 depths + all 5 curves
    const float depths1[8] = { -500.0f, -1000.0f, -1500.0f, -2500.0f, -3500.0f, -4500.0f, -5500.0f, -8000.0f };
    for (int i = 0; i < 8; i++)
        add_persp_fog("PERSP_LIN_std", 5.0f, 10000.0f, 1000.0f, 6000.0f, 2, depths1[i], 10 + i * 8, 10);
    add_persp_fog("PERSP_EXP",   5.0f, 10000.0f, 1000.0f, 6000.0f, 4, -2200.0f, 80, 10);
    add_persp_fog("PERSP_EXP2",  5.0f, 10000.0f, 1000.0f, 6000.0f, 5, -3000.0f, 88, 10);
    add_persp_fog("PERSP_BEXP",  5.0f, 10000.0f, 1000.0f, 6000.0f, 6, -4200.0f, 96, 10);
    add_persp_fog("PERSP_BEXP2", 5.0f, 10000.0f, 1000.0f, 6000.0f, 7, -3800.0f, 104, 10);

    // Sweep 2: Steep A/B ratio (near=1, far=5000, start=50, end=2000)
    const float depths2[4] = { -80.0f, -400.0f, -1100.0f, -1900.0f };
    for (int i = 0; i < 4; i++)
        add_persp_fog("PERSP_LIN_steep", 1.0f, 5000.0f, 50.0f, 2000.0f, 2, depths2[i], 10 + i * 8, 22);

    // Sweep 3: Wide range (near=10, far=50000, start=200, end=20000)
    const float depths3[4] = { -300.0f, -2500.0f, -10000.0f, -19500.0f };
    for (int i = 0; i < 4; i++)
        add_persp_fog("PERSP_LIN_wide", 10.0f, 50000.0f, 200.0f, 20000.0f, 2, depths3[i], 50 + i * 8, 22);

    // Sweep 4: Ortho fog (near=0, far=1, start=0.2, end=0.8 -> A = 1/(0.6), C = 0.2/0.6)
    const float depths4[4] = { -0.1f, -0.35f, -0.60f, -0.90f };
    for (int i = 0; i < 4; i++) {
        float A_o = 1.0f / (0.8f - 0.2f);
        float C_o = 0.2f / (0.8f - 0.2f);
        fog_cases.push_back({
            "ORTHO_LIN",
            fp32_to_fog20(A_o), 0u, 0u,
            (2u << 21) | (1u << 20) | fp32_to_fog20(C_o),
            depths4[i], true, 90 + i * 8, 22
        });
    }

    auto emit_common_setup = [](DlBuilder& dl, bool ortho, float near_z = 5.0f, float far_z = 10000.0f) {
        dl.bp(0x59, (171u << 10) | 171u); // SCISSOR_OFFSET -> (342,342)
        dl.bp(0x20, (342u << 12) | 342u);
        dl.bp(0x21, ((342u + 639u) << 12) | (342u + 479u));
        dl.bp(0x43, 0x000040); // RGB8_Z24, zcomp_before_tex=1
        dl.bp(0x41, 0x000018); // color_upd=1, alpha_upd=1
        dl.bp(0x40, 0x00001F); // ZMODE: z_en=1, z_func=ALWAYS(7), z_upd=1 (stores Z24 into EFB!)
        dl.bp(0xF3, (7u << 16) | (7u << 19)); // ALPHACOMP ALWAYS
        dl.bp(0x00, (0u << 14) | 1u); // CULL_NONE, 1 texgen, 1 tev stage, 0 ind stages
        dl.bp(0x10, 0x000000);
        dl.xf(0x0000, {
            f2u(1),f2u(0),f2u(0),f2u(0),
            f2u(0),f2u(1),f2u(0),f2u(0),
            f2u(0),f2u(0),f2u(1),f2u(0)
        });
        dl.xf(0x00F0, {
            f2u(1),f2u(0),f2u(0),f2u(0),
            f2u(0),f2u(1),f2u(0),f2u(0),
            f2u(0),f2u(0),f2u(1),f2u(0)
        });
        dl.xf(0x1009, {1u}); // num_chans=1
        dl.xf(0x100E, {1u}); // col0=vtx
        dl.xf(0x1010, {1u}); // alp0=vtx
        dl.xf(0x103F, {1u}); // num_texgens=1
        dl.xf(0x1040, {(4u << 7)}); // TexGen0 from TEX0
        dl.cp(0x50, (1u << 9) | (1u << 13)); // POS+CLR0 DIRECT
        dl.cp(0x60, 1u);                     // TEX0 DIRECT
        dl.cp(0x70, (1u<<0)|(4u<<1)|(5u<<14)|(1u<<21)|(4u<<22)|(1u<<30)); // XYZ F32, RGBA8, ST F32
        if (ortho) {
            dl.xf(0x101A, { f2u(320.0f), f2u(-240.0f), f2u(16777215.0f), f2u(662.0f), f2u(582.0f), f2u(16777215.0f) });
            // Ortho mapping pixel coords [0..640]x[0..480] -> NDC [-1..+1]x[+1..-1], z in [-1..0] -> [0..16777215]
            dl.xf(0x1020, { f2u(2.0f/640.0f), f2u(-1.0f), f2u(-2.0f/480.0f), f2u(1.0f), f2u(1.0f), f2u(0.0f), 1u });
        } else {
            dl.xf(0x101A, { f2u(320.0f), f2u(-240.0f), f2u(16777215.0f), f2u(662.0f), f2u(582.0f), f2u(16777215.0f) });
            float p4 = -near_z / (far_z - near_z);
            float p5 = -(far_z * near_z) / (far_z - near_z);
            dl.xf(0x1020, { f2u(1.0f), f2u(0.0f), f2u(1.3333333f), f2u(0.0f), f2u(p4), f2u(p5), 0u });
        }
    };

    // DL1a: All 24 Fog Accuracy Cases
    uint32_t dl1a_pa = 0x00180000u;
    DlBuilder dl1a;
    // TEV stage 0: PASSCLR (RASC), fog color = (255,255,255), vertex color = (0,0,0,255)
    // Wait: we use (20, 40, 60) -> fog color (220, 200, 240) AND (0,0,0)->(255,255,255)
    // Using vtx=(0,0,0) and fog_col=(255,255,255) makes R=G=B directly track fog factor f in [0..255]!
    for (size_t i = 0; i < fog_cases.size(); i++) {
        const auto& fc = fog_cases[i];
        if (i == 0)       emit_common_setup(dl1a, false, 5.0f, 10000.0f);
        else if (i == 12) emit_common_setup(dl1a, false, 1.0f, 5000.0f);
        else if (i == 16) emit_common_setup(dl1a, false, 10.0f, 50000.0f);
        else if (i == 20) emit_common_setup(dl1a, true);
        dl1a.bp(0x28, (4u << 7)); // TREF0: tex_en=0, COLOR0A0
        dl1a.bp(0xC0, (15u<<12)|(15u<<8)|(15u<<4)|(10u<<0)|(1u<<19)); // d=RASC
        dl1a.bp(0xC1, (7u<<13)|(7u<<10)|(7u<<7)|(5u<<4)|(1u<<19));    // d=RASA
        dl1a.bp(0xEE, fc.bp_ee);
        dl1a.bp(0xEF, fc.bp_ef);
        dl1a.bp(0xF0, fc.bp_f0);
        dl1a.bp(0xF1, fc.bp_f1);
        dl1a.bp(0xF2, 0xFFFFFFu); // FOG_COLOR = (255,255,255)
        // Draw a tiny 4x4 screen quad centered on (fc.efb_x, fc.efb_y)
        if (fc.is_ortho) {
            dl1a.quad(float(fc.efb_x - 2), float(fc.efb_y - 2), float(fc.efb_x + 2), float(fc.efb_y + 2),
                      fc.z_eye, 0, 0, 0, 255, 0, 0, 1, 1);
        } else {
            // Convert target screen (x,y) to eye coords at z_eye:
            // sx = 320 + 320 * (x_e / -z_e), sy = 240 - 240 * (1.3333333 * y_e / -z_e)
            float d = -fc.z_eye;
            float x0 = ((float(fc.efb_x - 2) - 320.0f) / 320.0f) * d;
            float x1 = ((float(fc.efb_x + 2) - 320.0f) / 320.0f) * d;
            float y0 = ((240.0f - float(fc.efb_y - 2)) / (240.0f * 1.3333333f)) * d;
            float y1 = ((240.0f - float(fc.efb_y + 2)) / (240.0f * 1.3333333f)) * d;
            dl1a.quad(x0, y0, x1, y1, fc.z_eye, 0, 0, 0, 255, 0, 0, 1, 1);
        }
    }
    uint32_t dl1a_sz = dl1a.flush_to_mem(mem, dl1a_pa);

    // DL1b: 32x32 (1024 px) Perspective-Fogged Quad for throughput measurement
    uint32_t dl1b_pa = 0x00188000u;
    DlBuilder dl1b;
    emit_common_setup(dl1b, false, 5.0f, 10000.0f);
    dl1b.bp(0x28, (4u << 7));
    dl1b.bp(0xC0, (15u<<12)|(15u<<8)|(15u<<4)|(10u<<0)|(1u<<19));
    dl1b.bp(0xC1, (7u<<13)|(7u<<10)|(7u<<7)|(5u<<4)|(1u<<19));
    dl1b.bp(0xEE, fog_cases[3].bp_ee);
    dl1b.bp(0xEF, fog_cases[3].bp_ef);
    dl1b.bp(0xF0, fog_cases[3].bp_f0);
    dl1b.bp(0xF1, fog_cases[3].bp_f1);
    dl1b.bp(0xF2, 0xA0D2F5u);
    {
        float d = 2500.0f;
        float x0 = ((100.0f - 320.0f) / 320.0f) * d;
        float x1 = ((132.0f - 320.0f) / 320.0f) * d;
        float y0 = ((240.0f - 100.0f) / (240.0f * 1.3333333f)) * d;
        float y1 = ((240.0f - 132.0f) / (240.0f * 1.3333333f)) * d;
        dl1b.quad(x0, y0, x1, y1, -d, 40, 120, 200, 255, 0, 0, 1, 1);
    }
    uint32_t dl1b_sz = dl1b.flush_to_mem(mem, dl1b_pa);

    // DL2a: 2x2 Bilinear TEX Accuracy across 6 formats + cross-tile + Mipmap LOD!
    // Use RGBA6_Z24? No, keep RGB8_Z24 for R/G/B check and also check Alpha via TEV (pass TEXA into RGB on a second quad or use RGBA6_Z24!).
    // Even better: use TEV stage 0 outputting TEXC to (x,y) AND a second quad outputting TEXA to R,G,B at (x, y+16)!
    // That tests ALL 4 channels R, G, B, A at full 8-bit precision in RGB8_Z24 EFB!
    struct TexCase {
        const char* name;
        uint32_t fmt;
        uint32_t pa;
        float u_texel, v_texel; // exact sub-texel coordinate in [0..16]
        const RGBA (*grid)[16];
        int efb_x, efb_y;
    };
    std::vector<TexCase> tex_cases = {
        { "RGB565_intra", 4, 0x00200000u, 1.75f, 2.25f, tex_rgb565_grid, 20,  60 },
        { "RGB565_xtile", 4, 0x00200000u, 4.00f, 4.00f, tex_rgb565_grid, 30,  60 }, // crosses 4x4 tile corner (3,3)-(4,4)!
        { "RGB5A3_xtile", 5, 0x00201000u, 3.75f, 4.25f, tex_rgb5a3_grid, 40,  60 },
        { "RGBA8_intra",  6, 0x00202000u, 1.25f, 1.75f, tex_rgba8_grid,  50,  60 },
        { "RGBA8_xtile",  6, 0x00202000u, 4.00f, 3.75f, tex_rgba8_grid,  60,  60 },
        { "IA8_xtile",    3, 0x00203000u, 3.875f,4.125f,tex_ia8_grid,    70,  60 },
        { "CI8_tlut",     9, 0x00204000u, 7.75f, 4.25f, tex_ci8_grid,    80,  60 }, // crosses 8x4 CI8 tile boundary!
        { "CMPR_dxt1",   14, 0x00206000u, 3.75f, 4.25f, tex_cmpr_grid,   90,  60 }, // crosses 4x4 CMPR sub-block (4-col + 3-col)!
    };

    uint32_t dl2a_pa = 0x00189000u;
    DlBuilder dl2a;
    emit_common_setup(dl2a, true);
    dl2a.bp(0xF1, 0x000000); // FOG OFF
    // Load 256-entry RGB565 TLUT from PA 0x0020_5000 into TMEM offset 0 (size=16 blocks of 16 entries = 256 entries)
    dl2a.bp(0x64, 0x00205000u >> 5);
    dl2a.bp(0x65, (16u << 10) | 0u); // 16 * 8 = 128 words = 256 x 16-bit entries at dst 0
    dl2a.bp(0x66, 0x000000); // BP_TEX_INVAL
    dl2a.bp(0x98, (1u << 10) | 0u); // TX_SETTLUT[0]: tlut_fmt=1 (RGB565), tmem_off=0

    for (const auto& tc : tex_cases) {
        // TX_SETMODE0[0] (0x80): wrap_s=REPEAT(1), wrap_t=REPEAT(1), mag=LINEAR(1), min=LINEAR(4 -> bit7=1)
        dl2a.bp(0x80, (1u << 0) | (1u << 2) | (1u << 4) | (4u << 5));
        dl2a.bp(0x84, 0x000000); // TX_SETMODE1[0]: no mipmaps
        dl2a.bp(0x88, (tc.fmt << 20) | (15u << 10) | 15u); // 16x16
        dl2a.bp(0x94, tc.pa >> 5);
        // Constant normalized UV across a 4x4 quad -> exact sub-texel coordinate (u_texel, v_texel)!
        float u_norm = tc.u_texel / 16.0f;
        float v_norm = tc.v_texel / 16.0f;
        // Pass 1: RGB output (TEV d = TEXC=8)
        dl2a.bp(0x28, (1u << 6) | (4u << 7)); // TREF0: tex_en=1, map=0, tc=0
        dl2a.bp(0xC0, (15u<<12)|(15u<<8)|(15u<<4)|(8u<<0)|(1u<<19)); // d=TEXC
        dl2a.bp(0xC1, (7u<<13)|(7u<<10)|(7u<<7)|(4u<<4)|(1u<<19));   // d=TEXA
        dl2a.quad(float(tc.efb_x - 1), float(tc.efb_y - 1), float(tc.efb_x + 2), float(tc.efb_y + 2),
                  -0.5f, 255, 255, 255, 255, u_norm, v_norm, u_norm, v_norm);
        // Pass 2: Alpha output routed into RGB (TEV d = TEXA=9) at (efb_x, efb_y + 16)
        dl2a.bp(0xC0, (15u<<12)|(15u<<8)|(15u<<4)|(9u<<0)|(1u<<19)); // d=TEXA -> RGB!
        dl2a.quad(float(tc.efb_x - 1), float(tc.efb_y + 15), float(tc.efb_x + 2), float(tc.efb_y + 18),
                  -0.5f, 255, 255, 255, 255, u_norm, v_norm, u_norm, v_norm);
    }

    // Mipmap LOD Test (0x0020_7000: 16x16 mip0=RED, 8x8 mip1=GREEN, 4x4 mip2=BLUE)
    // TX_SETMODE0: wrap=CLAMP, mag=NEAREST(0), min=LIN_MIP_LIN(6 -> bits[7:5]=6 so [6:5]=2'b11 != 0)
    dl2a.bp(0x80, (6u << 5));
    dl2a.bp(0x84, (0x20u << 8) | 0x00u); // min_lod=0.0, max_lod=2.0 (Q4.4: 0x20 = 2.0)
    dl2a.bp(0x88, (4u << 20) | (15u << 10) | 15u); // 16x16 RGB565
    dl2a.bp(0x94, 0x00207000u >> 5);
    dl2a.bp(0xC0, (15u<<12)|(15u<<8)|(15u<<4)|(8u<<0)|(1u<<19)); // d=TEXC
    // Quad A: 16x16 screen pixels sampling [0..1] UV -> dU/dx = 1.0 -> LOD=0 -> RED!
    dl2a.quad(120.0f, 60.0f, 136.0f, 76.0f, -0.5f, 255,255,255,255, 0.0f, 0.0f, 1.0f, 1.0f);
    // Quad B: 8x8 screen pixels sampling [0..1] UV -> dU/dx = 2.0 -> LOD=1 -> GREEN!
    dl2a.quad(144.0f, 60.0f, 152.0f, 68.0f, -0.5f, 255,255,255,255, 0.0f, 0.0f, 1.0f, 1.0f);
    // Quad C: 4x4 screen pixels sampling [0..1] UV -> dU/dx = 4.0 -> LOD=2 -> BLUE!
    dl2a.quad(160.0f, 60.0f, 164.0f, 64.0f, -0.5f, 255,255,255,255, 0.0f, 0.0f, 1.0f, 1.0f);
    uint32_t dl2a_sz = dl2a.flush_to_mem(mem, dl2a_pa);

    // DL2b: Warm 64x32 (2048 px) 2x2 Bilinear RGB565 Textured Quad for throughput benchmark!
    uint32_t dl2b_pa = 0x0018B000u;
    DlBuilder dl2b;
    emit_common_setup(dl2b, true);
    dl2b.bp(0xF1, 0x000000);
    dl2b.bp(0x80, (1u << 0) | (1u << 2) | (1u << 4) | (4u << 5)); // REPEAT + LINEAR
    dl2b.bp(0x84, 0x000000);
    dl2b.bp(0x88, (4u << 20) | (15u << 10) | 15u);
    dl2b.bp(0x94, 0x00200000u >> 5);
    dl2b.bp(0x28, (1u << 6) | (4u << 7));
    dl2b.bp(0xC0, (15u<<12)|(15u<<8)|(15u<<4)|(8u<<0)|(1u<<19));
    dl2b.bp(0xC1, (7u<<13)|(7u<<10)|(7u<<7)|(4u<<4)|(1u<<19));
    dl2b.quad(200.0f, 100.0f, 264.0f, 132.0f, -0.5f, 255,255,255,255, 0.0f, 0.0f, 1.0f, 1.0f);
    uint32_t dl2b_sz = dl2b.flush_to_mem(mem, dl2b_pa);

    // DL3a: Near 64x32 (2048 px) Green Quad at z = -0.8 (Z24 = 0x333333)
    uint32_t dl3a_pa = 0x0018C000u;
    DlBuilder dl3a;
    emit_common_setup(dl3a, true);
    dl3a.bp(0xF1, 0x000000);
    dl3a.bp(0x40, 0x000017); // z_en=1, z_func=LEQUAL(3), z_upd=1
    dl3a.bp(0x43, 0x000040); // zcomp_before_tex=1
    dl3a.bp(0x28, (4u << 7));
    dl3a.bp(0xC0, (15u<<12)|(15u<<8)|(15u<<4)|(10u<<0)|(1u<<19));
    dl3a.bp(0xC1, (7u<<13)|(7u<<10)|(7u<<7)|(5u<<4)|(1u<<19));
    // Clear 64x32 region at (200,200) to black, Z=0xFFFFFF first using ALWAYS at z=0.0
    dl3a.bp(0x40, 0x00001F); // ALWAYS
    dl3a.quad(200.0f, 200.0f, 264.0f, 232.0f, 0.0f, 0, 0, 0, 255, 0,0,1,1);
    // Draw near GREEN quad at z=-0.8 (Z24 = 0x333333)
    dl3a.bp(0x40, 0x000017); // LEQUAL
    dl3a.quad(200.0f, 200.0f, 264.0f, 232.0f, -0.8f, 0x10, 0xE0, 0x20, 255, 0,0,1,1);
    uint32_t dl3a_sz = dl3a.flush_to_mem(mem, dl3a_pa);

    // DL3b: Fully Occluded Far 64x32 (2048 px) Textured+Fogged RED Quad at z=-0.2 (Z24 = 0xCCCCCC > 0x333333)
    // Early-Z-first must reject ALL 2,048 pixels in ~1-2 cyc/px BEFORE TEX/TEV/Fog!
    uint32_t dl3b_pa = 0x0018D000u;
    DlBuilder dl3b;
    emit_common_setup(dl3b, true);
    dl3b.bp(0x40, 0x000017); // z_en=1, z_func=LEQUAL(3), z_upd=1
    dl3b.bp(0x43, 0x000040); // zcomp_before_tex=1 (Early-Z enabled!)
    dl3b.bp(0xEE, fog_cases[3].bp_ee);
    dl3b.bp(0xEF, fog_cases[3].bp_ef);
    dl3b.bp(0xF0, fog_cases[3].bp_f0);
    dl3b.bp(0xF1, fog_cases[3].bp_f1);
    dl3b.bp(0xF2, 0xFFFFFFu);
    dl3b.bp(0x80, (1u << 0) | (1u << 2) | (1u << 4) | (4u << 5));
    dl3b.bp(0x88, (4u << 20) | (15u << 10) | 15u);
    dl3b.bp(0x94, 0x00200000u >> 5);
    dl3b.bp(0x28, (1u << 6) | (4u << 7));
    dl3b.bp(0xC0, (15u<<12)|(15u<<8)|(15u<<4)|(8u<<0)|(1u<<19));
    dl3b.bp(0xC1, (7u<<13)|(7u<<10)|(7u<<7)|(4u<<4)|(1u<<19));
    dl3b.quad(200.0f, 200.0f, 264.0f, 232.0f, -0.2f, 255, 0, 0, 255, 0,0,1,1);
    uint32_t dl3b_sz = dl3b.flush_to_mem(mem, dl3b_pa);

    // DL3c: Late-Z Alpha-Test preservation (zcomp_before_tex=0, alpha test GEQUAL 128; draw translucent a=64 at z=-0.9 -> MUST fail alpha test and NOT overwrite Z or color!)
    uint32_t dl3c_pa = 0x0018E000u;
    DlBuilder dl3c;
    emit_common_setup(dl3c, true);
    dl3c.bp(0xF1, 0x000000);
    dl3c.bp(0x40, 0x000017); // LEQUAL
    dl3c.bp(0x43, 0x000000); // zcomp_before_tex=0 (Late-Z!)
    dl3c.bp(0xF3, (6u << 16) | (7u << 19) | 128u); // comp0=GEQUAL(6) ref0=128, comp1=ALWAYS, logic=AND(0)
    dl3c.bp(0x28, (4u << 7));
    dl3c.bp(0xC0, (15u<<12)|(15u<<8)|(15u<<4)|(10u<<0)|(1u<<19)); // d=RASC
    dl3c.bp(0xC1, (7u<<13)|(7u<<10)|(7u<<7)|(5u<<4)|(1u<<19));    // d=RASA!
    dl3c.quad(200.0f, 200.0f, 216.0f, 216.0f, -0.9f, 255, 0, 255, 64, 0,0,1,1); // alpha=64 < 128 -> REJECTED!
    uint32_t dl3c_sz = dl3c.flush_to_mem(mem, dl3c_pa);

    // =========================================================================
    // Prepare Test 4 Subroutines & Data in MEM1
    // =========================================================================
    // Test 4a data: 0x8006_0000 = 0xAABBCCDD, 0x8006_4000 = 0x55667788
    mem.write32_be(0x40060000u, 0xAABBCCDDu);
    mem.write32_be(0x40064000u, 0x55667788u);

    // Test 4b data: 0x8007_0000 = 0xCAFE4B01 (L1 index 0)
    mem.write32_be(0x40070000u, 0xCAFE4B01u);
    // Test 4b cold 8-insn subroutine at 0x8008_0000 (32B aligned, L1 index 0!):
    //   addi r3, r3, 1 (x7); blr
    for (int i = 0; i < 7; i++) mem.write32_be(0x40080000u + uint32_t(i * 4), ppc::addi(3, 3, 1));
    mem.write32_be(0x4008001Cu, ppc::blr());

    // Test 4c subroutine at 0x8008_1000 (L1 index 0x80): addi r3, r3, 5; blr
    mem.write32_be(0x40081000u, ppc::addi(3, 3, 5));
    mem.write32_be(0x40081004u, ppc::blr());
    mem.write32_be(0x40091000u, 0x12345678u); // Aliased data at same L1 index 0x80!

    // Test 4d real-mode data at PA 0x0005_0000
    mem.write32_be(0x40050000u, 0x00000007u);

    // Test 4e DI range invalidation data:
    //   Unrelated hot data @ 0x8007_2000 (index 0x100) = 0x77770001
    //   Unrelated hot code @ 0x8008_2000 (index 0x100): addi r3, r3, 11; blr
    //   DI target buffer   @ 0x8009_2000 (index 0x100) = 0xBAD0BAD0 (host DI DMA will overwrite w/ 0xFEEDD101!)
    mem.write32_be(0x40072000u, 0x77770001u);
    mem.write32_be(0x40082000u, ppc::addi(3, 3, 11));
    mem.write32_be(0x40082004u, ppc::blr());
    mem.write32_be(0x40092000u, 0xBAD0BAD0u);

    // Test 4f FPU inputs @ PA 0x000A_0000 (16 float pairs for fres/ps_res/fdivs/ps_div)
    const float fpu_x[16] = {
        1.0f, 2.0f, 0.5f, 3.14159265f, 7.5f, 13.37f, 100.0f, 1024.5f,
        0.125f, 0.03125f, 1e-4f, 65536.25f, -2.7182818f, -0.75f, -42.125f, 1.9999f
    };
    const float fpu_y[16] = {
        3.0f, 7.0f, 1.5f, 10.0f, -2.5f, 4.25f, 0.25f, 512.0f,
        9.0f, -0.5f, 2.5e-3f, 128.0f, 6.0f, -3.0f, 84.25f, 5.5f
    };
    for (int i = 0; i < 16; i++) {
        mem.write32_be(0x400A0000u + uint32_t(i * 4), f2u(fpu_x[i]));
        mem.write32_be(0x400A0040u + uint32_t(i * 4), f2u(fpu_y[i]));
    }

    // =========================================================================
    // Build Main PPC750CXe Test Program @ 0x8000_3100
    // =========================================================================
    std::vector<uint32_t> code;
    using namespace ppc;

    emit_li32(code, 20, 0x80010000u); // Cached results buffer
    emit_li32(code, 27, 0xC0010000u); // Uncached checkpoint mailbox (offset 0x00)
    emit_li32(code, 21, 0xCC000000u); // CP
    emit_li32(code, 22, 0xCC001000u); // PE
    emit_li32(code, 23, 0xCC003000u); // PI
    emit_li32(code, 24, 0xCC008000u); // WGP
    emit_li32(code, 25, 0xCC006000u); // DI

    // Setup Linked CP + PI 4KB Ring FIFO: 0x0010_0000 .. 0x0010_0FE0
    emit_li32(code, 3, 0x00100000u);
    code.push_back(stw(3, 0x0C, 23)); // PI_FIFO_BASE
    code.push_back(stw(3, 0x14, 23)); // PI_FIFO_WP
    emit_li32(code, 4, 0x00100FE0u);
    code.push_back(stw(4, 0x10, 23)); // PI_FIFO_END
    code.push_back(addi(5, 0, 0x0000));
    code.push_back(addi(6, 0, 0x0010));
    code.push_back(addi(7, 0, 0x0FE0));
    code.push_back(sth(5, 0x20, 21)); code.push_back(sth(6, 0x22, 21));
    code.push_back(sth(7, 0x24, 21)); code.push_back(sth(6, 0x26, 21));
    code.push_back(sth(5, 0x34, 21)); code.push_back(sth(6, 0x36, 21));
    code.push_back(sth(5, 0x38, 21)); code.push_back(sth(6, 0x3A, 21));
    code.push_back(addi(3, 0, 0x000E)); code.push_back(sth(3, 0x0A, 22)); // PE_SR
    code.push_back(addi(3, 0, 0x0011)); code.push_back(sth(3, 0x02, 21)); // CP_CR

    // --- TEST 1a: 24 Fog Accuracy Cases ---
    emit_call_dl(code, dl1a_pa, dl1a_sz);
    emit_draw_done_and_wait(code);
    // Peek RGB & Z24 for every fog case into 0xC001_0100+ (8 bytes/case)
    emit_li32(code, 28, 0xC0010100u);
    for (size_t i = 0; i < fog_cases.size(); i++) {
        emit_efb_peek(code, 3, fog_cases[i].efb_x, fog_cases[i].efb_y, false);
        emit_efb_peek(code, 4, fog_cases[i].efb_x, fog_cases[i].efb_y, true);
        code.push_back(stw(3, int16_t(i * 8 + 0), 28));
        code.push_back(stw(4, int16_t(i * 8 + 4), 28));
    }
    emit_checkpoint(code, 0x1001u);

    // --- TEST 1b: 32x32 Fog Throughput ---
    emit_checkpoint(code, 0x1002u);
    emit_call_dl(code, dl1b_pa, dl1b_sz);
    emit_draw_done_and_wait(code);
    emit_checkpoint(code, 0x1003u);

    // --- TEST 2a: 2x2 Bilinear TEX Accuracy across 6 Formats + Mipmap LOD ---
    emit_checkpoint(code, 0x2001u);
    emit_call_dl(code, dl2a_pa, dl2a_sz);
    emit_draw_done_and_wait(code);
    emit_li32(code, 28, 0xC0010400u);
    for (size_t i = 0; i < tex_cases.size(); i++) {
        emit_efb_peek(code, 3, tex_cases[i].efb_x, tex_cases[i].efb_y, false);      // RGB
        emit_efb_peek(code, 4, tex_cases[i].efb_x, tex_cases[i].efb_y + 16, false); // Alpha in RGB
        code.push_back(stw(3, int16_t(i * 8 + 0), 28));
        code.push_back(stw(4, int16_t(i * 8 + 4), 28));
    }
    // Peek mipmap quads A (128,68), B (148,64), C (162,62)
    emit_efb_peek(code, 3, 128, 68, false); code.push_back(stw(3, 0x80, 28));
    emit_efb_peek(code, 4, 148, 64, false); code.push_back(stw(4, 0x84, 28));
    emit_efb_peek(code, 5, 162, 62, false); code.push_back(stw(5, 0x88, 28));
    emit_checkpoint(code, 0x2002u);

    // --- TEST 2b: Warm 32x32 Bilinear Textured Quad Throughput ---
    emit_checkpoint(code, 0x2003u);
    emit_call_dl(code, dl2b_pa, dl2b_sz);
    emit_draw_done_and_wait(code);
    emit_checkpoint(code, 0x2004u);

    // --- TEST 3: Early-Z-First Occlusion Speedup & Late-Z Alpha-Test ---
    emit_call_dl(code, dl3a_pa, dl3a_sz);
    emit_draw_done_and_wait(code);
    emit_checkpoint(code, 0x3001u); // Start occluded pass timing!
    emit_call_dl(code, dl3b_pa, dl3b_sz);
    emit_draw_done_and_wait(code);
    emit_checkpoint(code, 0x3002u); // Stop occluded pass timing!
    emit_call_dl(code, dl3c_pa, dl3c_sz);
    emit_draw_done_and_wait(code);
    emit_li32(code, 28, 0xC0010500u);
    emit_efb_peek(code, 3, 208, 208, false); // Must still be GREEN (0x10E020)!
    emit_efb_peek(code, 4, 208, 208, true);  // Must still be near Z (~0x333333)!
    code.push_back(stw(3, 0x00, 28));
    code.push_back(stw(4, 0x04, 28));
    emit_checkpoint(code, 0x3003u);

    // --- TEST 4a: L2 Cached-Store Write-Update Coherency ---
    emit_li32(code, 16, 0x80060000u);
    emit_li32(code, 17, 0x80064000u); // +16KB -> evicts L1D$, preserves L2!
    code.push_back(lwz(3, 0, 16));    // Warm 0x8006_0000 in L1D$ + L2
    emit_li32(code, 4, 0x11223344u);
    code.push_back(stw(4, 0, 16));    // Write-update L1D$ + L2 + posted DDR4!
    code.push_back(lwz(5, 0, 17));    // Evict L1D$ index 0 (still in L2!)
    code.push_back(sync_op());        // Drain posted write
    align_icache32(code);             // All 5 insns below share 1 single 32B I$ line -> 0 I$ misses!
    emit_checkpoint(code, 0x4001u);   // 2 insns: Host snapshots hp0.ar_count HERE!
    code.push_back(lwz(6, 0, 16));    // 1 insn: MUST hit L2 (0 new HP0 AR!) and return 0x11223344!
    emit_checkpoint(code, 0x4002u);   // 2 insns: Host checks delta hp0.ar_count == 0!
    code.push_back(stw(6, 0x08, 28)); // Store readback @ 0xC001_0508

    // --- TEST 4b: L1 I$ 32B Burst Fill Without L1 D$ Pollution ---
    emit_li32(code, 16, 0x80070000u); // L1 index 0 data
    emit_li32(code, 17, 0x80080000u); // L1 index 0 cold 8-insn subroutine
    code.push_back(lwz(3, 0, 16));    // Warm 0x8007_0000 in L1D$
    code.push_back(addi(3, 0, 0));
    code.push_back(mtspr(9, 17));     // CTR = 0x8008_0000
    align_icache32(code);             // All 8 insns below share 1 single 32B I$ line -> 0 harness I$ misses!
    emit_checkpoint(code, 0x4011u);   // 2 insns: Snapshot hp0.ar_count & hp0.ar_burst_count!
    code.push_back(bctrl());          // 1 insn: Execute 8 cold insns -> MUST take ONLY 1 ARLEN=3 burst!
    emit_checkpoint(code, 0x4012u);   // 2 insns: Check delta ar_burst == 1, delta ar == 1!
    code.push_back(lwz(4, 0, 16));    // 1 insn: Read 0x8007_0000 -> MUST hit L1D$ (0 new HP0 AR!)
    emit_checkpoint(code, 0x4013u);   // 2 insns: Check delta ar == 0!
    code.push_back(stw(3, 0x0C, 28)); // Expect 7
    code.push_back(stw(4, 0x10, 28)); // Expect 0xCAFE4B01

    // --- TEST 4c: dcbf / dcbi Does NOT Wipe L1 I$ ---
    emit_li32(code, 16, 0x80081000u); // Hot code @ index 0x80
    emit_li32(code, 17, 0x80091000u); // Aliased data @ index 0x80
    code.push_back(addi(3, 0, 0));
    code.push_back(mtspr(9, 16));
    code.push_back(bctrl());          // Warm 0x8008_1000 into L1 I$! (r3 = 5)
    code.push_back(lwz(4, 0, 17));    // Warm 0x8009_1000 into L1 D$ + L2
    code.push_back(dcbf(0, 17));      // Flush D$ line at index 0x80 (MUST NOT wipe I$!)
    code.push_back(dcbi(0, 17));      // Inval D$ line at index 0x80 (MUST NOT wipe I$!)
    code.push_back(sync_op());
    code.push_back(mtspr(9, 16));
    align_icache32(code);             // All 5 insns below share 1 single 32B I$ line -> 0 harness I$ misses!
    emit_checkpoint(code, 0x4021u);   // 2 insns: Snapshot hp0.ar_count!
    code.push_back(bctrl());          // 1 insn: MUST hit L1 I$ with 0 new HP0 AR! (r3 = 10)
    emit_checkpoint(code, 0x4022u);   // 2 insns: Check delta ar == 0!
    code.push_back(stw(3, 0x14, 28)); // Expect 10

    // --- TEST 4d: Real-Mode MEM1 Caching (0x0005_0000) ---
    emit_li32(code, 16, 0x00050000u); // Real-mode MEM1 address!
    code.push_back(addi(3, 0, 0));
    code.push_back(addi(4, 0, 64));
    code.push_back(mtspr(9, 4));      // CTR = 64
    align_icache32(code);             // All 7 insns below share 1 single 32B I$ line!
    emit_checkpoint(code, 0x4031u);   // 2 insns: Snapshot hp0.ar_count!
    size_t rm_loop = code.size();
    code.push_back(lwz(5, 0, 16));    // 64 loads from 0x0005_0000 -> ONLY 1 cold burst!
    code.push_back(add(3, 3, 5));
    code.push_back(bdnz(int16_t((int(rm_loop) - int(code.size())) * 4)));
    emit_checkpoint(code, 0x4032u);   // 2 insns: Check delta ar == 1!
    code.push_back(stw(3, 0x18, 28)); // Expect 64 * 7 = 448

    // --- TEST 4e: DI Range Invalidation Preserves Unrelated L1D$/L1I$ ---
    emit_li32(code, 16, 0x80072000u); // Unrelated hot data @ index 0x100
    emit_li32(code, 17, 0x80082000u); // Unrelated hot code @ index 0x100
    emit_li32(code, 18, 0x80092000u); // DI DMA target @ index 0x100
    code.push_back(lwz(6, 0, 16));    // Warm unrelated data
    code.push_back(lwz(7, 0, 18));    // Warm DI target (reads old 0xBAD0BAD0 into L1D$ + L2!)
    code.push_back(addi(3, 0, 0));
    code.push_back(mtspr(9, 17));
    code.push_back(bctrl());          // Warm unrelated code (r3 = 11)
    // Trigger 64-byte DI 0xA8 Read Disc Data into PA 0x0009_2000!
    emit_li32(code, 4, 0xA8000000u); code.push_back(stw(4, 0x08, 25)); // DICMDBUF0 = 0xA8
    code.push_back(addi(4, 0, 0));   code.push_back(stw(4, 0x0C, 25)); // DICMDBUF1 = 0
    code.push_back(addi(4, 0, 64));  code.push_back(stw(4, 0x10, 25)); // DICMDBUF2 = 64
    emit_li32(code, 4, 0x00092000u); code.push_back(stw(4, 0x14, 25)); // DIMAR = 0x00092000
    code.push_back(addi(4, 0, 64));  code.push_back(stw(4, 0x18, 25)); // DILENGTH = 64
    code.push_back(addi(4, 0, 3));   code.push_back(stw(4, 0x1C, 25)); // DICR = TSTART|DMA
    // Poll DISR[4] (TCINT)
    size_t di_poll = code.size();
    code.push_back(lwz(4, 0x00, 25));
    code.push_back(andi_rc(4, 4, 0x0010));
    code.push_back(beq(int16_t((int(di_poll) - int(code.size())) * 4)));
    code.push_back(addi(4, 0, 0x0010)); code.push_back(stw(4, 0x00, 25)); // Clear TCINT
    code.push_back(mtspr(9, 17));
    align_icache32(code);             // All 6 insns below share 1 single 32B I$ line -> 0 harness I$ misses!
    emit_checkpoint(code, 0x4041u);   // 2 insns: Snapshot hp0.ar_count!
    code.push_back(lwz(6, 0, 16));    // 1 insn: Unrelated data @ index 0x100 -> MUST hit L1D$ (0 AR!)
    code.push_back(bctrl());          // 1 insn: Unrelated code @ index 0x100 -> MUST hit L1I$ (0 AR!, r3 = 22)
    emit_checkpoint(code, 0x4042u);   // 2 insns: Check delta ar == 0!
    code.push_back(lwz(7, 0, 18));    // DI target -> MUST miss L1/L2 & read new 0xFEEDD101!
    code.push_back(stw(6, 0x1C, 28)); // Expect 0x77770001
    code.push_back(stw(3, 0x20, 28)); // Expect 22
    code.push_back(stw(7, 0x24, 28)); // Expect 0xFEEDD101

    // --- TEST 4f: Fast fres / ps_res LUT Accuracy + Cycle Count + FP32 fdivs / ps_div ---
    emit_li32(code, 16, 0x800A0000u); // fpu_x[0..15]
    emit_li32(code, 17, 0x800A0040u); // fpu_y[0..15]
    emit_li32(code, 18, 0xC0010600u); // Uncached FPU output buffer:
                                      //  +0x00..0x3F: fres(x[i])
                                      //  +0x40..0x7F: ps_res(x[2k], x[2k+1])
                                      //  +0x80..0xBF: fdivs(y[i], x[i])
                                      //  +0xC0..0xFF: ps_div(y[2k..], x[2k..])
    // 1) fres accuracy across 16 values
    for (int i = 0; i < 16; i++) {
        code.push_back(lfs(1, int16_t(i * 4), 16));
        code.push_back(fres(2, 1));
        code.push_back(stfs(2, int16_t(i * 4), 18));
    }
    // 2) ps_res accuracy across 8 pairs (16 floats)
    for (int k = 0; k < 8; k++) {
        code.push_back(psq_l(1, int16_t(k * 8), 16, 0, 0));
        code.push_back(ps_res(2, 1));
        code.push_back(psq_st(2, int16_t(0x40 + k * 8), 18, 0, 0));
    }
    // 3) fdivs exact FP32 accuracy across 16 pairs
    for (int i = 0; i < 16; i++) {
        code.push_back(lfs(1, int16_t(i * 4), 17)); // y[i]
        code.push_back(lfs(2, int16_t(i * 4), 16)); // x[i]
        code.push_back(fdivs(3, 1, 2));             // y[i] / x[i]
        code.push_back(stfs(3, int16_t(0x80 + i * 4), 18));
    }
    // 4) ps_div exact FP32 accuracy across 8 pairs
    for (int k = 0; k < 8; k++) {
        code.push_back(psq_l(1, int16_t(k * 8), 17, 0, 0));
        code.push_back(psq_l(2, int16_t(k * 8), 16, 0, 0));
        code.push_back(ps_div(3, 1, 2));
        code.push_back(psq_st(3, int16_t(0xC0 + k * 8), 18, 0, 0));
    }
    // 5) Cycle-count benchmark: 32 back-to-back fres, 32 ps_res, 16 fdivs (pre-warmed in L1 I$!)
    code.push_back(lfs(1, 12, 16)); // 3.14159265f
    code.push_back(psq_l(4, 16, 16, 0, 0));
    code.push_back(lfs(5, 12, 17)); // 10.0f
    // Warm up loops once (1 iter), then time 32 iters!
    auto emit_fpu_bench = [&](uint32_t op_word, int iters, uint32_t ck_start, uint32_t ck_end) {
        // Warm 1 iter (brings loop into L1 I$)
        code.push_back(addi(3, 0, 1));
        code.push_back(mtspr(9, 3));
        // Execute once, then reset CTR=iters & signal start
        code.push_back(op_word);
        code.push_back(addi(3, 0, int16_t(iters)));
        code.push_back(mtspr(9, 3));
        emit_checkpoint(code, ck_start);
        size_t lp = code.size();
        code.push_back(op_word);
        code.push_back(bdnz(int16_t((int(lp) - int(code.size())) * 4)));
        emit_checkpoint(code, ck_end);
    };
    emit_fpu_bench(fres(2, 1),     32, 0x4051u, 0x4052u);
    emit_fpu_bench(ps_res(2, 4),   32, 0x4053u, 0x4054u);
    emit_fpu_bench(fdivs(2, 5, 1), 16, 0x4055u, 0x4056u);

    // Done!
    emit_li32(code, 29, 0xCAFE1902u);
    code.push_back(stw(29, 0x00, 27));
    code.push_back(b(0));

    for (size_t i = 0; i < code.size(); i++)
        mem.write32_be(0x40003100u + uint32_t(i * 4), code[i]);

    // =========================================================================
    // Instantiate & Run Full gamecube_top
    // =========================================================================
    Vgamecube_top* dut = new Vgamecube_top;
    dut->clk = 0; dut->rst_n = 0; dut->cpu_enable = 0; dut->axi_quiesce = 0;
    dut->di_host_read_done = 0;
    dut->boot_pc = 0x80003100u;

    uint64_t cyc = 0;
    uint32_t last_ck = 0;
    uint64_t fog_t0 = 0, fog_t1 = 0;
    uint64_t tex_t0 = 0, tex_t1 = 0, tex_hp2_bursts_0 = 0, tex_hp2_bursts_1 = 0;
    uint64_t ez_t0 = 0, ez_t1 = 0;
    uint64_t ar_4a_0 = 0, ar_4a_1 = 0;
    uint64_t ar_4b_0 = 0, ar_4b_1 = 0, ar_4b_2 = 0, burst_4b_0 = 0, burst_4b_1 = 0;
    uint64_t har_4b_0 = 0, har_4b_1 = 0, har_4b_2 = 0;
    uint64_t har_4d_0 = 0, har_4d_1 = 0;
    uint64_t harness_ar = 0;
    uint64_t ar_4c_0 = 0, ar_4c_1 = 0;
    uint64_t ar_4d_0 = 0, ar_4d_1 = 0;
    uint64_t ar_4e_0 = 0, ar_4e_1 = 0;
    uint64_t fres_t0 = 0, fres_t1 = 0, psres_t0 = 0, psres_t1 = 0, fdivs_t0 = 0, fdivs_t1 = 0;
    bool di_host_serviced = false;
    int di_delay = 0;

    auto step = [&]() {
        Axi4PortSignals s0{}, s2{}, s3{};
        dut->clk = 0; dut->eval();
        copy_hp0_to_sig(dut, s0); copy_hp2_to_sig(dut, s2); copy_hp3_to_sig(dut, s3);
        hp0.drive_outputs(s0); hp2.drive_outputs(s2); hp3.drive_outputs(s3);
        copy_sig_to_hp0(s0, dut); copy_sig_to_hp2(s2, dut); copy_sig_to_hp3(s3, dut);

        // Host DI DMA bridge service (writes 0xFEEDD101 into DDR4 target buffer & pulses di_host_read_done!)
        dut->di_host_read_done = 0;
        if (dut->di_host_read_req && !di_host_serviced) {
            if (++di_delay >= 4) {
                uint32_t dst_pa = dut->di_host_mem_addr & 0x01FFFFFFu;
                uint32_t len    = dut->di_host_length;
                for (uint32_t off = 0; off < len; off += 4)
                    mem.write32_be(0x40000000u + dst_pa + off, 0xFEEDD101u + (off >> 2));
                dut->di_host_read_done = 1;
                di_host_serviced = true;
            }
        }

        dut->eval();
        dut->clk = 1; dut->eval();
        hp0.on_posedge(s0); hp2.on_posedge(s2); hp3.on_posedge(s3);
        cyc++;
        // Harness text lives at PA 0x00003100. A pipelined IF can fetch the
        // next harness cache line before an uncached checkpoint store is visible.
        // Those fetches are not L1 D$ fills and not the subroutine/data bursts
        // that T4b/T4d are measuring.
        if (s0.arvalid && s0.arready) {
            uint32_t ara = (uint32_t)s0.araddr;
            if (ara >= 0x40003000u && ara < 0x40010000u) harness_ar++;
        }

        uint32_t ck = mem.read32_be(0x40010000u);
        if (ck != last_ck) {
            last_ck = ck;
            switch (ck) {
                case 0x1002u: fog_t0 = cyc; break;
                case 0x1003u: fog_t1 = cyc; break;
                case 0x2001u: tex_hp2_bursts_0 = hp2.ar_burst_count; break;
                case 0x2002u: tex_hp2_bursts_1 = hp2.ar_burst_count; break;
                case 0x2003u: tex_t0 = cyc; break;
                case 0x2004u: tex_t1 = cyc; break;
                case 0x3001u: ez_t0  = cyc; break;
                case 0x3002u: ez_t1  = cyc; break;
                case 0x4001u: ar_4a_0 = hp0.ar_count; break;
                case 0x4002u: ar_4a_1 = hp0.ar_count; break;
                case 0x4011u: ar_4b_0 = hp0.ar_count; burst_4b_0 = hp0.ar_burst_count; har_4b_0 = harness_ar; break;
                case 0x4012u: ar_4b_1 = hp0.ar_count; burst_4b_1 = hp0.ar_burst_count; har_4b_1 = harness_ar; break;
                case 0x4013u: ar_4b_2 = hp0.ar_count; har_4b_2 = harness_ar; break;
                case 0x4021u: ar_4c_0 = hp0.ar_count; break;
                case 0x4022u: ar_4c_1 = hp0.ar_count; break;
                case 0x4031u: ar_4d_0 = hp0.ar_count; har_4d_0 = harness_ar; break;
                case 0x4032u: ar_4d_1 = hp0.ar_count; har_4d_1 = harness_ar; break;
                case 0x4041u: ar_4e_0 = hp0.ar_count; break;
                case 0x4042u: ar_4e_1 = hp0.ar_count; break;
                case 0x4051u: fres_t0  = cyc; break;
                case 0x4052u: fres_t1  = cyc; break;
                case 0x4053u: psres_t0 = cyc; break;
                case 0x4054u: psres_t1 = cyc; break;
                case 0x4055u: fdivs_t0 = cyc; break;
                case 0x4056u: fdivs_t1 = cyc; break;
                default: break;
            }
        }
    };

    for (int i = 0; i < 16; i++) step();
    dut->rst_n = 1; dut->cpu_enable = 1;

    constexpr uint64_t MAX_CYC = 3000000ULL;
    while (cyc < MAX_CYC && last_ck != 0xCAFE1902u) step();

    int pass = 0, fail = 0;
    auto report = [&](const char* label, bool ok, const char* detail) {
        printf("[%s] %-42s %s\n", ok ? "PASS" : "FAIL", label, detail);
        if (ok) pass++; else fail++;
    };

    printf("=== Phase 19 / Wave 1 Batch 2 (S3 + S4 + S6) Full-SoC Verification ===\n");
    if (last_ck != 0xCAFE1902u) {
        printf("[FAIL] Simulation timed out at cyc=%llu last_ck=0x%08X pc=0x%08X\n",
               (unsigned long long)cyc, last_ck, dut->dbg_pc);
        delete dut;
        return 1;
    }

    // -------------------------------------------------------------------------
    // Check TEST 1: 2-Cycle LUT Fog Accuracy & Throughput
    // -------------------------------------------------------------------------
    {
        int max_err = 0;
        int bad_cnt = 0;
        for (size_t i = 0; i < fog_cases.size(); i++) {
            uint32_t rgb = mem.read32_be(0x40010100u + uint32_t(i * 8 + 0));
            uint32_t z24 = mem.read32_be(0x40010100u + uint32_t(i * 8 + 4)) & 0xFFFFFFu;
            uint8_t got_r = (rgb >> 16) & 0xFFu;
            uint8_t f_exp = ref_fog_factor_exact(z24, fog_cases[i].bp_ee, fog_cases[i].bp_ef,
                                                 fog_cases[i].bp_f0, fog_cases[i].bp_f1);
            uint8_t exp_r = ref_fog_blend(0, 255, f_exp);
            int err = std::abs(int(got_r) - int(exp_r));
            if (err > max_err) max_err = err;
            if (err > 1) {
                bad_cnt++;
                printf("    fog[%zu %s] z24=0x%06X got=%u exp=%u (f_exp=%u) err=%d\n",
                       i, fog_cases[i].name, z24, got_r, exp_r, f_exp, err);
            }
        }
        double fog_cpp = double(fog_t1 - fog_t0) / 1024.0;
        char buf[160];
        snprintf(buf, sizeof(buf), "cases=%zu max_err=%d LSB (<=1) | 32x32 quad=%llu cyc (%.2f cyc/px)",
                 fog_cases.size(), max_err, (unsigned long long)(fog_t1 - fog_t0), fog_cpp);
        report("T1: 2-Cycle LUT Fog Accuracy & Speed", (bad_cnt == 0 && max_err <= 1 && fog_cpp < 20.0), buf);
    }

    // -------------------------------------------------------------------------
    // Check TEST 2: Parallel 2x2 Bilinear TEX + 32B Burst + Mipmap LOD
    // -------------------------------------------------------------------------
    {
        int max_err = 0, bad_cnt = 0;
        for (size_t i = 0; i < tex_cases.size(); i++) {
            const auto& tc = tex_cases[i];
            uint32_t got_rgb = mem.read32_be(0x40010400u + uint32_t(i * 8 + 0));
            uint32_t got_alp = mem.read32_be(0x40010400u + uint32_t(i * 8 + 4));
            uint8_t gr = (got_rgb >> 16) & 0xFF, gg = (got_rgb >> 8) & 0xFF, gb = got_rgb & 0xFF;
            uint8_t ga = (got_alp >> 16) & 0xFF;

            // Exact Q20.4 bilinear coord (matches flipper_gx_tex u_adj = u - 0.5)
            int u_q4 = int(std::lround(tc.u_texel * 16.0f)) - 8;
            int v_q4 = int(std::lround(tc.v_texel * 16.0f)) - 8;
            int u0 = (u_q4 >> 4) & 15, v0 = (v_q4 >> 4) & 15;
            int u1 = (u0 + 1) & 15,    v1 = (v0 + 1) & 15;
            int fu = u_q4 & 15,        fv = v_q4 & 15;
            RGBA ref = bilin_ref(tc.grid[v0][u0], tc.grid[v0][u1], tc.grid[v1][u0], tc.grid[v1][u1], fu, fv);
            int er = std::abs(int(gr) - int(ref.r));
            int eg = std::abs(int(gg) - int(ref.g));
            int eb = std::abs(int(gb) - int(ref.b));
            int ea = std::abs(int(ga) - int(ref.a));
            int e  = std::max({er, eg, eb, ea});
            if (e > max_err) max_err = e;
            if (e > 2) {
                bad_cnt++;
                printf("    tex[%zu %s] got=(%u,%u,%u,%u) exp=(%u,%u,%u,%u) err=%d\n",
                       i, tc.name, gr, gg, gb, ga, ref.r, ref.g, ref.b, ref.a, e);
            }
        }
        uint32_t mip0 = mem.read32_be(0x40010480u) & 0xFFFFFFu; // RED   = 0xFF0000
        uint32_t mip1 = mem.read32_be(0x40010484u) & 0xFFFFFFu; // GREEN = 0x00FF00
        uint32_t mip2 = mem.read32_be(0x40010488u) & 0xFFFFFFu; // BLUE  = 0x0000FF
        bool mip_ok = (mip0 == 0xFF0000u) && (mip1 == 0x00FF00u) && (mip2 == 0x0000FFu);
        uint64_t tex_bursts = tex_hp2_bursts_1 - tex_hp2_bursts_0;
        double tex_cpp = double(tex_t1 - tex_t0) / 2048.0;
        char buf[200];
        snprintf(buf, sizeof(buf), "fmts=6 max_err=%d | mip=(%06X,%06X,%06X) | HP2 ARLEN=3=%llu | warm64x32=%.2f cyc/px",
                 max_err, mip0, mip1, mip2, (unsigned long long)tex_bursts, tex_cpp);
        report("T2: Parallel 2x2 Bilinear + Burst + Mip", (bad_cnt == 0 && mip_ok && tex_bursts >= 16 && tex_cpp < 25.0), buf);
    }

    // -------------------------------------------------------------------------
    // Check TEST 3: Early-Z-First Occlusion Speedup & Late-Z Alpha-Test
    // -------------------------------------------------------------------------
    {
        uint32_t ez_rgb = mem.read32_be(0x40010500u) & 0xFFFFFFu;
        uint32_t ez_z24 = mem.read32_be(0x40010504u) & 0xFFFFFFu;
        double ez_cpp = double(ez_t1 - ez_t0) / 2048.0;
        bool ez_ok = (ez_rgb == 0x10E020u) && (ez_z24 > 0x300000u && ez_z24 < 0x360000u) && (ez_cpp < 6.0);
        char buf[160];
        snprintf(buf, sizeof(buf), "rgb=0x%06X z=0x%06X | occluded 64x32=%llu cyc (%.2f cyc/px!)",
                 ez_rgb, ez_z24, (unsigned long long)(ez_t1 - ez_t0), ez_cpp);
        report("T3: Early-Z Occlusion Speedup & Late-Z", ez_ok, buf);
    }

    // -------------------------------------------------------------------------
    // Check TEST 4a..4f: S6 CPU Cache, Coherency, DI Range & Fast FPU
    // -------------------------------------------------------------------------
    {
        uint32_t v4a = mem.read32_be(0x40010508u);
        uint64_t dar_4a = ar_4a_1 - ar_4a_0;
        char buf[128];
        snprintf(buf, sizeof(buf), "val=0x%08X (exp 0x11223344) HP0_AR_delta=%llu (exp 0)",
                 v4a, (unsigned long long)dar_4a);
        report("T4a: L2 Store Write-Update Coherency", (v4a == 0x11223344u && dar_4a == 0), buf);
    }
    {
        uint32_t r3_4b  = mem.read32_be(0x4001050Cu);
        uint32_t dat_4b = mem.read32_be(0x40010510u);
        uint64_t dar_sub = (ar_4b_1 - ar_4b_0) - (har_4b_1 - har_4b_0);
        uint64_t db_sub  = burst_4b_1 - burst_4b_0;
        uint64_t dar_dat = (ar_4b_2 - ar_4b_1) - (har_4b_2 - har_4b_1);
        char buf[160];
        snprintf(buf, sizeof(buf), "r3=%u dat=0x%08X | 8-insn_AR=%llu (ARLEN3=%llu) | L1D_post_AR=%llu",
                 r3_4b, dat_4b, (unsigned long long)dar_sub, (unsigned long long)db_sub, (unsigned long long)dar_dat);
        report("T4b: L1 I$ 32B Burst & Zero L1D$ Pollut",
               (r3_4b == 7u && dat_4b == 0xCAFE4B01u && dar_sub == 1 && db_sub == 1 && dar_dat == 0), buf);
    }
    {
        uint32_t r3_4c = mem.read32_be(0x40010514u);
        uint64_t dar_4c = ar_4c_1 - ar_4c_0;
        char buf[128];
        snprintf(buf, sizeof(buf), "r3=%u (exp 10) HP0_AR_delta=%llu (exp 0)",
                 r3_4c, (unsigned long long)dar_4c);
        report("T4c: dcbf/dcbi Does NOT Wipe L1 I$", (r3_4c == 10u && dar_4c == 0), buf);
    }
    {
        uint32_t sum_4d = mem.read32_be(0x40010518u);
        uint64_t dar_4d = (ar_4d_1 - ar_4d_0) - (har_4d_1 - har_4d_0);
        char buf[128];
        snprintf(buf, sizeof(buf), "sum=%u (exp 448) 64x loads HP0_AR_delta=%llu (exp 1)",
                 sum_4d, (unsigned long long)dar_4d);
        report("T4d: Real-Mode MEM1 (0x0005_0000) Cache", (sum_4d == 448u && dar_4d == 1), buf);
    }
    {
        uint32_t d_unrel = mem.read32_be(0x4001051Cu);
        uint32_t c_unrel = mem.read32_be(0x40010520u);
        uint32_t d_di    = mem.read32_be(0x40010524u);
        uint64_t dar_4e  = ar_4e_1 - ar_4e_0;
        char buf[160];
        snprintf(buf, sizeof(buf), "unrel_d=0x%08X unrel_c=%u di_new=0x%08X unrel_AR=%llu (exp 0)",
                 d_unrel, c_unrel, d_di, (unsigned long long)dar_4e);
        report("T4e: DI Range Inval Preserves L1I$/L1D$",
               (d_unrel == 0x77770001u && c_unrel == 22u && d_di == 0xFEEDD101u && dar_4e == 0), buf);
    }
    {
        double max_fres_err = 0.0, max_psres_err = 0.0;
        int div_bad = 0;
        for (int i = 0; i < 16; i++) {
            float got_fres  = u2f(mem.read32_be(0x40010600u + uint32_t(i * 4)));
            float got_psres = u2f(mem.read32_be(0x40010640u + uint32_t(i * 4)));
            uint32_t got_fdivs = mem.read32_be(0x40010680u + uint32_t(i * 4));
            uint32_t got_psdiv = mem.read32_be(0x400106C0u + uint32_t(i * 4));
            double exact_inv = 1.0 / double(fpu_x[i]);
            double e1 = std::fabs(double(got_fres)  - exact_inv) / std::fabs(exact_inv);
            double e2 = std::fabs(double(got_psres) - exact_inv) / std::fabs(exact_inv);
            if (e1 > max_fres_err)  max_fres_err  = e1;
            if (e2 > max_psres_err) max_psres_err = e2;
            uint32_t exp_div = f2u(fpu_y[i] / fpu_x[i]);
            if (got_fdivs != exp_div || got_psdiv != exp_div) {
                div_bad++;
                printf("    div[%d] %.4f/%.4f got_fdivs=0x%08X got_psdiv=0x%08X exp=0x%08X\n",
                       i, fpu_y[i], fpu_x[i], got_fdivs, got_psdiv, exp_div);
            }
        }
        double fres_cyc  = double(fres_t1  - fres_t0)  / 32.0;
        double psres_cyc = double(psres_t1 - psres_t0) / 32.0;
        double fdivs_cyc = double(fdivs_t1 - fdivs_t0) / 16.0;
        constexpr double SPEC = 1.0 / 4096.0;
        bool fpu_ok = (max_fres_err < SPEC) && (max_psres_err < SPEC) && (div_bad == 0) &&
                      (fres_cyc < 14.0) && (psres_cyc < 16.0) && (fdivs_cyc < 42.0);
        char buf[200];
        snprintf(buf, sizeof(buf), "fres_err=%.2e ps_res_err=%.2e (<2.44e-4) div_bad=%d | cyc/op: fres=%.1f ps_res=%.1f fdivs=%.1f",
                 max_fres_err, max_psres_err, div_bad, fres_cyc, psres_cyc, fdivs_cyc);
        report("T4f: Fast fres/ps_res LUT + FP32 fdivs", fpu_ok, buf);
    }

    uint64_t proto_err = hp0.proto_errors + hp2.proto_errors + hp3.proto_errors;
    char pbuf[96];
    snprintf(pbuf, sizeof(pbuf), "HP0/HP2/HP3 AXI4 protocol errors = %llu", (unsigned long long)proto_err);
    report("T5: Zero AXI4 Protocol Errors", (proto_err == 0), pbuf);

    printf("\n=== PHASE 19 WAVE 1 BATCH 2 VERIFICATION: %d PASS, %d FAIL (total_cyc=%llu) ===\n",
           pass, fail, (unsigned long long)cyc);
    delete dut;
    return (fail == 0) ? 0 : 1;
}
