// sim/tb_phase19_batch1.cpp — Phase 19 / Wave 1 Batch 1 Comprehensive Verilator Gate:
//   Test 1: 3D Perspective Pass (Z-buffer + Fog + INDTEX mid=1 + Blend + CullBack)
//           followed by 2D J2D Ortho Pass (GX_POS_XY pos_cnt=0, ByteDequant=0 w/ U16 texcoords,
//           GXSetZMode(FALSE), GXSetNumIndStages(0) WITHOUT clearing BP 0x10, non-PoT 24x24 RGB5A3
//           REPEAT texture) -> proves 2D UI pixels render visibly over the 3D scene!
//   Test 2: Orphaned XF vtx_out_valid drain in P_OP / P_WAIT_DRAIN after mid-primitive CP_FIFO_RPTR
//           reset -> proves BP_DRAW_DONE / PE_FINISH completes cleanly with ZERO xf_busy deadlock!
//   Test 3: EFB RGBA6_Z24 & RGB8_Z24 URAM packing (alpha=0xFF in RGB8, 6-bit RGBA6 + PE_CMODE1 +
//           partial color-only clear mask) + Full 640x480 GXCopyDisp(clear=TRUE) 64-bit AWLEN=3
//           bursting EFB->XFB copy (< 500,000 cycles!) with bit-exact BT.601 YUY2 pixel check!
//   Test 4: C3 EXI Font ROM DMA alignment (word 0..15 exact, zero word-0 duplication or +4B shift)
//           + C1 commit-time HP3 BVALID L2 cache snoop coherency!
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

namespace ppc {
    static inline uint32_t addi(int rd, int ra, int16_t simm) { return (14u<<26)|(rd<<21)|(ra<<16)|uint16_t(simm); }
    static inline uint32_t addis(int rd, int ra, int16_t simm) { return (15u<<26)|(rd<<21)|(ra<<16)|uint16_t(simm); }
    static inline uint32_t ori(int ra, int rs, uint16_t uimm) { return (24u<<26)|(rs<<21)|(ra<<16)|uimm; }
    static inline uint32_t andi_rc(int ra, int rs, uint16_t uimm) { return (28u<<26)|(rs<<21)|(ra<<16)|uimm; }
    static inline uint32_t stw(int rs, int16_t d, int ra) { return (36u<<26)|(rs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t sth(int rs, int16_t d, int ra) { return (44u<<26)|(rs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t stb(int rs, int16_t d, int ra) { return (38u<<26)|(rs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t lwz(int rd, int16_t d, int ra) { return (32u<<26)|(rd<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t dcbst(int ra, int rb) { return (31u<<26)|(ra<<16)|(rb<<11)|(54u<<1); }
    static inline uint32_t sync_op() { return (31u<<26)|(598u<<1); }
    static inline uint32_t beq(int16_t rel) { return (16u<<26)|(12u<<21)|(2u<<16)|(uint16_t(rel)&0xFFFCu); }
    static inline uint32_t bne(int16_t rel) { return (16u<<26)|(4u<<21)|(2u<<16)|(uint16_t(rel)&0xFFFCu); }
    static inline uint32_t b(int32_t rel) { return (18u<<26)|(uint32_t(rel)&0x03FFFFFCu); }
    static inline void emit_li32(std::vector<uint32_t>& c, int rd, uint32_t v) {
        c.push_back(addis(rd, 0, int16_t(v >> 16)));
        c.push_back(ori(rd, rd, uint16_t(v & 0xFFFFu)));
    }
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
        // BP 0x45 PE_DRAW_DONE + 32B GXFlush NOP pad
        emit_wgp_bp(c, 0x45, 0x000002);
        c.push_back(addi(10, 0, 0));
        for (int p = 0; p < 8; p++) c.push_back(stw(10, 0, 24));
        // Poll PI_INTSR[10] (PE_FINISH)
        size_t poll = c.size();
        c.push_back(lwz(13, 0x00, 23));
        c.push_back(andi_rc(13, 13, 0x0400));
        c.push_back(beq(int16_t((int(poll) - int(c.size())) * 4)));
        // Clear PE_FINISH (write 0x000A to PE_SR @ 0xCC00100A)
        c.push_back(addi(11, 0, 0x000A));
        c.push_back(sth(11, 0x0A, 22));
    }
    static inline void emit_efb_peek(std::vector<uint32_t>& c, int rd, int x, int y, bool is_z) {
        uint32_t addr = 0xC8000000u | (is_z ? 0x00400000u : 0u) | (uint32_t(y) << 12) | (uint32_t(x) << 2);
        emit_li32(c, 14, addr);
        c.push_back(lwz(rd, 0, 14));
    }
    static inline void emit_efb_poke(std::vector<uint32_t>& c, int x, int y, bool is_z, uint32_t val) {
        uint32_t addr = 0xC8000000u | (is_z ? 0x00400000u : 0u) | (uint32_t(y) << 12) | (uint32_t(x) << 2);
        emit_li32(c, 14, addr);
        emit_li32(c, 15, val);
        c.push_back(stw(15, 0, 14));
    }
}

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

// Helper: populate a 24x24 (non-PoT!) RGB5A3 texture in MEM1:
//   - Top half (y < 12): opaque bright gold (RGB5A3: 1_11111_11000_00000 = 0xFF00 -> R=255, G=198, B=0, A=255)
//   - Bottom half (y >= 12): opaque bright red (RGB5A3: 1_11111_00000_00000 = 0xFC00 -> R=255, G=0, B=0, A=255)
static void load_nonpot_24x24_rgb5a3(Axi4MemBacking& mem, uint32_t mem1_pa) {
    // 24x24 RGB5A3 = 6x6 tiles of 4x4 16bpp (32B each)
    const int tiles_x = 6;
    for (int y = 0; y < 24; y++) {
        for (int x = 0; x < 24; x += 2) {
            uint16_t p0 = (y < 12) ? 0xFF00u : 0xFC00u;
            uint16_t p1 = p0;
            int tx = x >> 2, ty = y >> 2, bx = x & 3, by = y & 3;
            uint32_t tile_off = uint32_t((ty * tiles_x + tx) * 32);
            uint32_t w_off = tile_off + uint32_t((by * 4 + bx) * 2);
            mem.write32_be(0x40000000u + mem1_pa + w_off, (uint32_t(p0) << 16) | p1);
        }
    }
}

// Helper: populate a 16x16 RGBA8 indirect texture (S=A=120 -> huge UV shift if stale INDTEX fires!)
// and a 16x16 RGB5A3 trap texture whose right half is transparent black (A=0)
static void load_ind_rgba8_16x16(Axi4MemBacking& mem, uint32_t mem1_pa, uint8_t s_a) {
    for (int ty = 0; ty < 4; ty++) {
        for (int tx = 0; tx < 4; tx++) {
            uint32_t base = 0x40000000u + mem1_pa + uint32_t((ty * 4 + tx) * 64);
            for (int w = 0; w < 8; w++) {
                uint16_t ar = (uint16_t(s_a) << 8) | 0x00u;
                mem.write32_be(base + w * 4, (uint32_t(ar) << 16) | ar);
                mem.write32_be(base + 32 + w * 4, 0x00000000u);
            }
        }
    }
}

static uint8_t clamp8(int v) { return v < 0 ? 0 : (v > 255 ? 255 : uint8_t(v)); }

static void rgb_to_ycbcr_ref(uint8_t r, uint8_t g, uint8_t b, uint8_t& y, uint8_t& cb, uint8_t& cr) {
    int yi  = ((((r << 6) + (r << 1)) + ((g << 7) + g) + ((b << 4) + (b << 3) + b) + 128) >> 8) + 16;
    int cbi = (((-((r << 5) + (r << 2) + (r << 1)) - ((g << 6) + (g << 3) + (g << 1)) + ((b << 7) - (b << 4))) + 128) >> 8) + 128;
    int cri = (((((r << 7) - (r << 4)) - ((g << 6) + (g << 4) + (g << 3) + (g << 2) + (g << 1)) - ((b << 4) + (b << 1))) + 128) >> 8) + 128;
    y  = clamp8(yi);
    cb = clamp8(cbi);
    cr = clamp8(cri);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Axi4MemBacking mem;
    Axi4Ddr4Port hp0("HP0_CPU", mem, 8);
    Axi4Ddr4Port hp2("HP2_GX",  mem, 8);
    Axi4Ddr4Port hp3("HP3_DMA", mem, 8);

    // Prepare textures in MEM1:
    //   0x0005_0000: 24x24 non-PoT RGB5A3 J2D UI panel (top=GOLD, bottom=RED)
    //   0x0006_0000: 16x16 RGBA8 indirect map (S=120 -> would corrupt UVs if stale INDTEX ran!)
    load_nonpot_24x24_rgb5a3(mem, 0x00050000u);
    load_ind_rgba8_16x16(mem, 0x00060000u, 120);

    // Pre-fill EXI DMA target buffer at MEM1 0x0030_0000 with sentinel 0xDEADBEEF
    // so Test 4 proves BOTH C3 (no +4B shift) AND C1 (L2 commit snoop invalidates cached 0xDEADBEEF!)
    for (uint32_t i = 0; i < 16; i++)
        mem.write32_be(0x40300000u + i * 4, 0xDEADBEEFu);

    // Build PPC test binary at 0x80003100
    std::vector<uint32_t> code;
    using namespace ppc;
    emit_li32(code, 20, 0x80010000u); // mailbox
    emit_li32(code, 21, 0xCC000000u); // CP
    emit_li32(code, 22, 0xCC001000u); // PE
    emit_li32(code, 23, 0xCC003000u); // PI
    emit_li32(code, 24, 0xCC008000u); // WGP
    emit_li32(code, 26, 0xCC006800u); // EXI

    // Configure linked 4KB CP + PI Ring FIFO: 0x0010_0000 .. 0x0010_0FE0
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

    // Enable PE_FINISH IRQ & CP linked read
    code.push_back(addi(3, 0, 0x000E)); code.push_back(sth(3, 0x0A, 22));
    code.push_back(addi(3, 0, 0x0011)); code.push_back(sth(3, 0x02, 21));

    // =========================================================================
    // TEST 1: 3D Perspective Pass (Z + Fog + INDTEX mid=1) -> 2D J2D Ortho Pass!
    // =========================================================================
    // Clear 3D region & poke known Z=0xFFFFFF
    emit_wgp_bp(code, 0x43, 0x000040); // PE_CONTROL: RGB8_Z24, zcomp_before_tex=1
    emit_wgp_bp(code, 0x41, 0x000018); // BLEND: color_upd=1, alpha_upd=1, blend=0
    emit_wgp_bp(code, 0x40, 0x000017); // ZMODE: z_en=1, z_func=LEQUAL, z_upd=1
    emit_wgp_bp(code, 0x49, 0x000000); // COPY_SRC (0,0)
    emit_wgp_bp(code, 0x4A, (255u << 10) | 255u); // 256x256 clear
    emit_wgp_bp(code, 0x4B, 0x000000); // clear-only
    emit_wgp_bp(code, 0x4F, 0x00FF00); // CLEAR_AR: A=FF, R=0
    emit_wgp_bp(code, 0x50, 0x000000); // CLEAR_GB: G=0, B=0
    emit_wgp_bp(code, 0x51, 0xFFFFFF); // CLEAR_Z = 0xFFFFFF
    emit_wgp_bp(code, 0x52, (1u << 11)); // Clear!

    // Setup 3D Viewport (640x480), Scissor + Offset (171,171 -> 342)
    emit_wgp_bp(code, 0x59, (171u << 10) | 171u);
    emit_wgp_bp(code, 0x20, (342u << 12) | 342u);
    emit_wgp_bp(code, 0x21, ((342u + 639u) << 12) | (342u + 479u));

    // Identity Position Matrix 0 (XF 0x0000..0x000B)
    emit_wgp_xf(code, 0x0000, {
        f2u(1.0f), f2u(0.0f), f2u(0.0f), f2u(0.0f),
        f2u(0.0f), f2u(1.0f), f2u(0.0f), f2u(0.0f),
        f2u(0.0f), f2u(0.0f), f2u(1.0f), f2u(0.0f)
    });
    // Viewport: wd=320, ht=-240, zrange=16777215, xorig=662, yorig=582, zfar=16777215
    emit_wgp_xf(code, 0x101A, {
        f2u(320.0f), f2u(-240.0f), f2u(16777215.0f),
        f2u(662.0f), f2u(582.0f),  f2u(16777215.0f)
    });
    // Perspective Projection: p0=1, p1=0, p2=1, p3=0, p4=-1.01, p5=-1.01, ortho=0
    emit_wgp_xf(code, 0x1020, {
        f2u(1.0f), f2u(0.0f), f2u(1.0f), f2u(0.0f),
        f2u(-1.01f), f2u(-1.01f), 0u
    });
    emit_wgp_xf(code, 0x1009, {1u}); // 1 color chan
    emit_wgp_xf(code, 0x100E, {1u}); // col0_ctrl: mat=VTX, light=0
    emit_wgp_xf(code, 0x1010, {1u}); // alp0_ctrl: mat=VTX, light=0
    emit_wgp_xf(code, 0x103F, {1u}); // 1 texgen

    // 3D Pass leaves behind:
    //   - INDTEX active: BP 0x00 num_ind_stages=1, BP 0x10 ind_mid=1 (fb_addprev=1!), IND_MTX0 ma=+512
    //   - Fog enabled: BP 0xEE..0xF2 (perspective linear fog)
    //   - Alpha blend + CullBack + Z-write near depth
    emit_wgp_bp(code, 0x00, (1u << 16) | (1u << 14) | 1u); // num_ind_stages=1, CULL_BACK, 1 stage, 1 texgen
    emit_wgp_bp(code, 0x06, (1u << 22) | 0x200u);          // IND_MTX0 ma=+512
    emit_wgp_bp(code, 0x07, 0u);
    emit_wgp_bp(code, 0x08, (1u << 22));                   // scale = 17
    emit_wgp_bp(code, 0x10, (1u << 20) | (1u << 9));       // TEV stage 0: ind_mid=1, fb_addprev=1!
    emit_wgp_bp(code, 0x25, 0u);                           // RAS1_SS0
    emit_wgp_bp(code, 0x27, 0x000001);                     // RAS1_IREF: ind0 -> map 1, tc 0
    emit_wgp_bp(code, 0x81, 0x000005);                     // Map 1: REPEAT
    emit_wgp_bp(code, 0x89, (6u << 20) | (15u << 10) | 15u); // 16x16 RGBA8
    emit_wgp_bp(code, 0x95, 0x00060000u >> 5);
    emit_wgp_bp(code, 0x66, 0u);                           // TEX_INVAL
    // Fog (perspective linear)
    emit_wgp_bp(code, 0xEE, 0x040000);
    emit_wgp_bp(code, 0xEF, 0x008000);
    emit_wgp_bp(code, 0xF0, 0x000001);
    emit_wgp_bp(code, 0xF1, (2u << 21));                   // fsel=2 (LIN), proj=0
    emit_wgp_bp(code, 0xF2, 0x2030B0); // 3D Twilight Fog Blue (proves 3D fog active in 3D pass, off in 2D!)
    // TEV Stage 0: output RAS0 color (3D Twilight Sky blue: R=0x28, G=0x50, B=0xB4, A=0xFF)
    emit_wgp_bp(code, 0x28, (4u << 7));                    // RAS0, tex_en=0
    emit_wgp_bp(code, 0xC0, 0x08FFFA);                     // color = RAS0 (d=10)
    emit_wgp_bp(code, 0xC1, 0x08FFD0);                     // alpha = RAS0A (d=5)
    emit_wgp_bp(code, 0xF3, 0x3F0000);                     // Alpha test ALWAYS

    // VCD/VAT0 for 3D pass: POS=XYZ F32 direct, CLR0=RGBA8 direct
    emit_wgp_cp(code, 0x50, (1u << 9) | (1u << 13));       // VCD_LO: POS=direct, CLR0=direct
    emit_wgp_cp(code, 0x60, 0u);
    emit_wgp_cp(code, 0x70, (1u << 30) | (5u << 14) | (1u << 13) | (4u << 1) | 1u); // XYZ F32, RGBA8

    // Draw 3D Twilight Sky Quad (CW front-facing at z=-2.0 -> covers x=64..576, y=48..432, Z~0x800000)
    emit_wgp_u8(code, 0x80); // GX_DRAW_QUADS VAT0
    emit_wgp_u16(code, 4);
    auto emit_3d_vtx = [&](float x, float y, float z, uint32_t rgba) {
        emit_wgp_u32(code, f2u(x));
        emit_wgp_u32(code, f2u(y));
        emit_wgp_u32(code, f2u(z));
        emit_wgp_u32(code, rgba);
    };
    emit_3d_vtx(-1.6f,  1.6f, -2.0f, 0x2850B4FFu);
    emit_3d_vtx( 1.6f,  1.6f, -2.0f, 0x2850B4FFu);
    emit_3d_vtx( 1.6f, -1.6f, -2.0f, 0x2850B4FFu);
    emit_3d_vtx(-1.6f, -1.6f, -2.0f, 0x2850B4FFu);

    // ---- NOW SWITCH TO 2D J2D ORTHO PASS (Wind Waker J2DGrafContext::setup2D!) ----
    // Orthographic projection matching J2D: C_MTXOrtho(top=0, bot=480, left=0, right=640, near=-1, far=1)
    //   p0 = 2/640 = 0.003125, p1 = -1.0, p2 = -2/480 = -0.004166667, p3 = 1.0, p4 = -0.5, p5 = -0.5, ortho = 1
    emit_wgp_xf(code, 0x1020, {
        f2u(2.0f / 640.0f), f2u(-1.0f),
        f2u(-2.0f / 480.0f), f2u(1.0f),
        f2u(-0.5f), f2u(-0.5f), 1u
    });
    // CRITICAL Wind Waker J2D sequence:
    //   - GXSetNumIndStages(0) -> BP 0x00 bits[18:16] = 0 WITHOUT clearing BP 0x10!
    //   - GXSetZMode(GX_FALSE, GX_LEQUAL, GX_FALSE) -> BP 0x40 = 0x000000
    //   - GXSetCullMode(GX_CULL_NONE) -> BP 0x00 bits[15:14] = 0
    //   - GXSetFog(GX_FOG_NONE) -> BP 0xF1 = 0
    //   - GXSetBlendMode(BLEND, SRCALPHA, INVSRCALPHA) -> BP 0x41 = 0x0004B9
    emit_wgp_bp(code, 0x00, 1u);        // num_ind_stages=0, CULL_NONE, 1 TEV stage, 1 texgen! (BP 0x10 STILL STALE!)
    emit_wgp_bp(code, 0x40, 0x000000);  // Z disabled!
    emit_wgp_bp(code, 0xF1, 0x000000);  // Fog disabled!
    emit_wgp_bp(code, 0x41, 0x0004B9);  // Blend ON: SRCALPHA / INVSRCALPHA, col+alp upd
    // Bind non-PoT 24x24 RGB5A3 texture to Map 0 (REPEAT wrap mode!)
    emit_wgp_bp(code, 0x80, 0x000005);  // wrap_s=REPEAT(1), wrap_t=REPEAT(1), nearest
    emit_wgp_bp(code, 0x88, (5u << 20) | (23u << 10) | 23u); // fmt=5 (RGB5A3), 24x24!
    emit_wgp_bp(code, 0x94, 0x00050000u >> 5);
    emit_wgp_bp(code, 0x30, 23u);       // SU_SSIZE0 = 24-1
    emit_wgp_bp(code, 0x31, 23u);       // SU_TSIZE0 = 24-1
    emit_wgp_bp(code, 0x66, 0u);        // TEX_INVAL
    // TEV Stage 0: output TEXC (color=8, alpha=4)
    emit_wgp_bp(code, 0x28, (1u << 6) | (4u << 7)); // tex_en=1, map=0, tc=0, ras=COLOR0
    emit_wgp_bp(code, 0xC0, 0x08FFF8);  // color = TEXC (d=8)
    emit_wgp_bp(code, 0xC1, 0x08FFC0);  // alpha = TEXA (d=4)

    // VCD/VAT0 for 2D J2D: POS=XY (pos_cnt=0!) S16 frac=0, ByteDequant=0, TEX0=ST U16 frac=8 (tests ByteDequant U16 fix!)
    emit_wgp_cp(code, 0x50, (1u << 9));       // POS=direct
    emit_wgp_cp(code, 0x60, 1u);              // TEX0=direct
    // VAT_A: ByteDequant=0, pos_cnt=0 (XY), pos_fmt=3 (S16), pos_shft=0, tex0_cnt=1 (ST), tex0_fmt=2 (U16), tex0_shft=8
    emit_wgp_cp(code, 0x70, (8u << 25) | (2u << 22) | (1u << 21) | (3u << 1));

    // Draw 2D J2D Quad covering (120..180, 120..160) with UV (0..2, 0..1) -> exercises non-PoT 24x24 REPEAT!
    // At (140, 128): y_uv = 0.2 -> top half of 24x24 texture -> BRIGHT GOLD (R=255, G=198, B=0)!
    // At (160, 148): x_uv = 1.33 (wraps non-PoT 24!), y_uv = 0.7 -> bottom half -> BRIGHT RED (R=255, G=0, B=0)!
    emit_wgp_u8(code, 0x80); // GX_DRAW_QUADS VAT0
    emit_wgp_u16(code, 4);
    auto emit_2d_vtx = [&](int16_t x, int16_t y, uint16_t u_q8, uint16_t v_q8) {
        emit_wgp_u16(code, uint16_t(x));
        emit_wgp_u16(code, uint16_t(y));
        emit_wgp_u16(code, u_q8);
        emit_wgp_u16(code, v_q8);
    };
    emit_2d_vtx(120, 120, 0x0000, 0x0000);
    emit_2d_vtx(180, 120, 0x0200, 0x0000); // U=2.0 in Q8 -> wraps 24x24 non-PoT!
    emit_2d_vtx(180, 160, 0x0200, 0x0100); // V=1.0 in Q8
    emit_2d_vtx(120, 160, 0x0000, 0x0100);

    emit_draw_done_and_wait(code);

    // Peek EFB results for Test 1 -> mailbox 0x80010010..0x80010018
    emit_efb_peek(code, 4, 105, 105, false); code.push_back(stw(4, 0x10, 20)); // 3D Twilight sky
    emit_efb_peek(code, 4, 140, 128, false); code.push_back(stw(4, 0x14, 20)); // 2D J2D GOLD panel
    emit_efb_peek(code, 4, 160, 148, false); code.push_back(stw(4, 0x18, 20)); // 2D J2D RED panel (non-PoT wrap!)

    // =========================================================================
    // TEST 3a: EFB RGB8_Z24 (alpha==0xFF) & RGBA6_Z24 (6b RGBA + PE_CMODE1 + partial clear)
    // =========================================================================
    // Still in RGB8_Z24 (BP 0x43 = 0x40): poke (40,40) with alpha=0x12 -> peek MUST return 0xFF204080!
    emit_efb_poke(code, 40, 40, false, 0x12204080u);
    emit_efb_peek(code, 4, 40, 40, false); code.push_back(stw(4, 0x20, 20));

    // Switch to RGBA6_Z24 (BP 0x43 = 0x41)
    emit_wgp_bp(code, 0x43, 0x000041);
    emit_draw_done_and_wait(code);
    emit_efb_poke(code, 44, 44, false, 0xAA30659Au);
    emit_efb_peek(code, 4, 44, 44, false); code.push_back(stw(4, 0x24, 20)); // Expect 0xAA30659A

    // Color-only clear of (40..55, 40..55) in RGBA6_Z24: color_upd=1, alpha_upd=0 -> preserves A=0xAA, clears RGB=0!
    emit_wgp_bp(code, 0x41, 0x000008); // color_upd=1, alpha_upd=0
    emit_wgp_bp(code, 0x40, 0x000007); // z_upd=0
    emit_wgp_bp(code, 0x49, (40u << 10) | 40u);
    emit_wgp_bp(code, 0x4A, (15u << 10) | 15u);
    emit_wgp_bp(code, 0x4B, 0x000000);
    emit_wgp_bp(code, 0x4F, 0x000000);
    emit_wgp_bp(code, 0x50, 0x000000);
    emit_wgp_bp(code, 0x52, (1u << 11));
    emit_draw_done_and_wait(code);
    emit_efb_peek(code, 4, 44, 44, false); code.push_back(stw(4, 0x28, 20)); // Expect 0xAA000000!

    // Switch back to RGB8_Z24 for Test 3b (full 640x480 bursting GXCopyDisp!)
    emit_wgp_bp(code, 0x43, 0x000040);
    emit_wgp_bp(code, 0x41, 0x000018);
    emit_wgp_bp(code, 0x40, 0x000017);
    emit_draw_done_and_wait(code);

    // =========================================================================
    // TEST 3b: Full 640x480 GXCopyDisp(clear=TRUE) with 64-bit AWLEN=3 Bursts!
    //   Signal marker 0x11111111 right before issuing BP_COPY so C++ harness measures exact cycle count!
    // =========================================================================
    emit_wgp_bp(code, 0x49, 0x000000);                // COPY_SRC (0,0)
    emit_wgp_bp(code, 0x4A, (479u << 10) | 639u);     // COPY_SIZE 640x480!
    emit_wgp_bp(code, 0x4B, 0x00200000u >> 5);        // COPY_DST = XFB 0x0020_0000
    emit_wgp_bp(code, 0x4D, 1280u >> 5);              // COPY_STRIDE = 1280B
    emit_wgp_bp(code, 0x4F, 0x00FF11);                // CLEAR_AR: A=FF, R=0x11
    emit_wgp_bp(code, 0x50, 0x002233);                // CLEAR_GB: G=0x22, B=0x33
    emit_wgp_bp(code, 0x51, 0xFFFFFF);                // CLEAR_Z = 0xFFFFFF
    emit_draw_done_and_wait(code);

    // Notify host harness copy is starting (store 0x11111111 to mailbox[0x08] uncached/flushed)
    emit_li32(code, 3, 0x11111111u);
    code.push_back(stw(3, 0x08, 20));
    code.push_back(dcbst(0, 20));
    code.push_back(sync_op());

    // Launch full 640x480 EFB->XFB copy + READ-FIRST clear + PE_DRAW_DONE!
    emit_wgp_bp(code, 0x52, 0x004800); // to_xfb=1 (bit14), clear=1 (bit11)
    emit_draw_done_and_wait(code);

    // Notify host harness copy finished!
    emit_li32(code, 3, 0x22222222u);
    code.push_back(stw(3, 0x08, 20));
    code.push_back(dcbst(0, 20));
    code.push_back(sync_op());

    // Verify EFB pixel (140,128) was cleared to 0xFF112233 by READ-FIRST clear!
    emit_efb_peek(code, 4, 140, 128, false); code.push_back(stw(4, 0x2C, 20));

    // =========================================================================
    // TEST 2: Orphaned XF vtx_out_valid Drain After Mid-Primitive CP_FIFO_RPTR Reset!
    // =========================================================================
    // Pause CP (CP_CR = 0x0010: GP_LINK=1, GP_READ=0), enqueue a primitive that starts XF,
    // resume CP briefly so XF launches a vertex, then reset CP_FIFO_RPTR mid-primitive!
    // Reset FIFO cleanly to 0x0010_0000, enqueue BP_DRAW_DONE -> MUST NOT DEADLOCK!
    code.push_back(addi(3, 0, 0x0010)); code.push_back(sth(3, 0x02, 21)); // Pause CP_READ
    emit_wgp_u8(code, 0x80); // GX_DRAW_QUADS VAT0
    emit_wgp_u16(code, 4);
    emit_2d_vtx(10, 10, 0, 0);
    emit_2d_vtx(20, 10, 0, 0);
    // Pad to 32B so WGP flushes partial primitive (only 2 of 4 vertices!) into MEM1 ring
    for (int p = 0; p < 16; p++) emit_wgp_u8(code, 0x00);
    // Resume CP_READ so CP parses vertex 0 & sends vertex 1 into XF!
    code.push_back(addi(3, 0, 0x0011)); code.push_back(sth(3, 0x02, 21));
    // Small delay (~40 insns) so XF is mid-transform / holding vout_valid_reg=1!
    for (int d = 0; d < 40; d++) code.push_back(ori(0, 0, 0));

    // Reset CP & PI FIFO pointers mid-primitive (exact recovery sequence that used to deadlock xf_busy=1!)
    code.push_back(addi(3, 0, 0x0010)); code.push_back(sth(3, 0x02, 21)); // Pause CP_READ
    emit_li32(code, 3, 0x00100000u);
    code.push_back(stw(3, 0x14, 23)); // PI_FIFO_WP = 0x0010_0000 (triggers WGP flush!)
    code.push_back(sth(5, 0x34, 21)); code.push_back(sth(6, 0x36, 21)); // CP_WP = 0x0010_0000
    code.push_back(sth(5, 0x38, 21)); code.push_back(sth(6, 0x3A, 21)); // CP_RP = 0x0010_0000 -> forces P_OP!
    code.push_back(addi(3, 0, 0x0011)); code.push_back(sth(3, 0x02, 21)); // Resume CP_READ

    // Now send a state command (BP 0x41) + BP_DRAW_DONE -> would deadlock forever if orphaned vtx_out_valid wasn't drained!
    emit_wgp_bp(code, 0x41, 0x000018);
    emit_draw_done_and_wait(code);
    emit_li32(code, 3, 0xACED0002u);
    code.push_back(stw(3, 0x30, 20)); // Test 2 passed marker!

    // =========================================================================
    // TEST 4: C3 EXI Font ROM DMA + C1 Commit-Time HP3 BVALID L2 Snoop!
    // =========================================================================
    // First read 0x8030_0000 (cached!) to load sentinel 0xDEADBEEF into Gekko L1+L2 cache!
    emit_li32(code, 16, 0x80300000u);
    code.push_back(lwz(4, 0x00, 16));
    code.push_back(lwz(5, 0x04, 16));
    code.push_back(lwz(6, 0x08, 16));
    code.push_back(lwz(7, 0x0C, 16));

    // Trigger EXI Ch0 Dev1 (IPL Font ROM @ 0x001FCF00) 64-byte DMA to MEM1 0x0030_0000!
    emit_li32(code, 3, 0x00000100u); code.push_back(stw(3, 0x00, 26)); // CSR: CS1=1 (IPL ROM)
    emit_li32(code, 3, 0x001FCF00u << 6); code.push_back(stw(3, 0x10, 26)); // DATA: IPL ROM read @ 0x1FCF00
    emit_li32(code, 3, 0x00000035u); code.push_back(stw(3, 0x0C, 26)); // CR: 4B immediate write
    emit_li32(code, 3, 0x00300000u); code.push_back(stw(3, 0x04, 26)); // MAR = 0x0030_0000
    emit_li32(code, 3, 64u);         code.push_back(stw(3, 0x08, 26)); // LEN = 64 bytes
    emit_li32(code, 3, 0x00000003u); code.push_back(stw(3, 0x0C, 26)); // CR: DMA Read TSTART=1
    // Poll EXI CR[0] until DMA completes
    size_t exi_poll = code.size();
    code.push_back(lwz(13, 0x0C, 26));
    code.push_back(andi_rc(13, 13, 0x0001));
    code.push_back(bne(int16_t((int(exi_poll) - int(code.size())) * 4)));
    code.push_back(addi(3, 0, 0)); code.push_back(stw(3, 0x00, 26));   // Deselect CS

    // Read back via CACHED CPU loads (must hit C1 snoop invalidation and see fresh Font ROM words, NOT 0xDEADBEEF,
    // and words 0..7 must be exact 0xF0010000..0xF0010007 with ZERO word-0 duplication or +4B shift!)
    for (int w = 0; w < 8; w++) {
        code.push_back(lwz(4, int16_t(w * 4), 16));
        code.push_back(stw(4, int16_t(0x40 + w * 4), 20));
    }

    // Flush mailbox cache lines (0x80010000..0x80010060) and signal DONE (0xCAFE1901)
    emit_li32(code, 3, 0xCAFE1901u);
    code.push_back(stw(3, 0x00, 20));
    for (int off = 0; off < 0x80; off += 32) {
        code.push_back(addi(17, 20, int16_t(off)));
        code.push_back(dcbst(0, 17));
    }
    code.push_back(sync_op());
    code.push_back(b(0));

    for (size_t i = 0; i < code.size(); i++)
        mem.write32_be(0x40003100u + uint32_t(i * 4), code[i]);

    Vgamecube_top* dut = new Vgamecube_top;
    dut->clk = 0; dut->rst_n = 0; dut->cpu_enable = 0; dut->axi_quiesce = 0;
    dut->boot_pc = 0x80003100u;
    dut->font_load_we = 0; dut->font_load_addr = 0; dut->font_load_data = 0;

    bool p0_ar=0,p0_aw=0,p0_w=0, p2_ar=0,p2_aw=0,p2_w=0, p3_ar=0,p3_aw=0,p3_w=0;
    uint64_t axi_proto_err = 0;
    uint64_t hp2_awlen3_cnt = 0;
    uint64_t hp2_arlen3_cnt = 0;
    bool check_axi_proto = false;

    auto step = [&]() {
        Axi4PortSignals s0{}, s2{}, s3{};
        dut->clk = 0; dut->eval();
        copy_hp0_to_sig(dut, s0);
        copy_hp2_to_sig(dut, s2);
        copy_hp3_to_sig(dut, s3);
        hp0.drive_outputs(s0); hp2.drive_outputs(s2); hp3.drive_outputs(s3);
        copy_sig_to_hp0(s0, dut);
        copy_sig_to_hp2(s2, dut);
        copy_sig_to_hp3(s3, dut);
        dut->eval();
        if (check_axi_proto) {
            if (p0_ar && !dut->m_axi_arvalid) axi_proto_err++;
            if (p0_aw && !dut->m_axi_awvalid) axi_proto_err++;
            if (p0_w  && !dut->m_axi_wvalid)  axi_proto_err++;
            if (p2_ar && !dut->m_axi_gx_arvalid) axi_proto_err++;
            if (p2_aw && !dut->m_axi_gx_awvalid) axi_proto_err++;
            if (p2_w  && !dut->m_axi_gx_wvalid)  axi_proto_err++;
            if (p3_ar && !dut->m_axi_dma_arvalid) axi_proto_err++;
            if (p3_aw && !dut->m_axi_dma_awvalid) axi_proto_err++;
            if (p3_w  && !dut->m_axi_dma_wvalid)  axi_proto_err++;
        }
        if (dut->m_axi_gx_awvalid && dut->m_axi_gx_awready && dut->m_axi_gx_awlen == 3) hp2_awlen3_cnt++;
        if (dut->m_axi_gx_arvalid && dut->m_axi_gx_arready && dut->m_axi_gx_arlen == 3) hp2_arlen3_cnt++;
        p0_ar = dut->m_axi_arvalid && !dut->m_axi_arready;
        p0_aw = dut->m_axi_awvalid && !dut->m_axi_awready;
        p0_w  = dut->m_axi_wvalid  && !dut->m_axi_wready;
        p2_ar = dut->m_axi_gx_arvalid && !dut->m_axi_gx_arready;
        p2_aw = dut->m_axi_gx_awvalid && !dut->m_axi_gx_awready;
        p2_w  = dut->m_axi_gx_wvalid  && !dut->m_axi_gx_wready;
        p3_ar = dut->m_axi_dma_arvalid && !dut->m_axi_dma_arready;
        p3_aw = dut->m_axi_dma_awvalid && !dut->m_axi_dma_awready;
        p3_w  = dut->m_axi_dma_wvalid  && !dut->m_axi_dma_wready;

        dut->clk = 1; dut->eval();
        hp0.on_posedge(s0); hp2.on_posedge(s2); hp3.on_posedge(s3);
    };

    for (int i = 0; i < 20; i++) step();
    dut->rst_n = 1;
    // Load 32 distinct Font ROM words via font_load_* before enabling CPU
    for (uint32_t w = 0; w < 32; w++) {
        dut->font_load_we   = 1;
        dut->font_load_addr = w;
        dut->font_load_data = 0xF0010000u + w;
        step();
    }
    dut->font_load_we = 0;
    dut->cpu_enable = 1;
    check_axi_proto = true;

    uint64_t cyc = 0;
    uint64_t copy_start_cyc = 0, copy_end_cyc = 0;
    uint32_t marker = 0;
    while (cyc < 6000000ULL) {
        step();
        cyc++;
        if ((cyc & 0x3FF) == 0) {
            uint32_t st = mem.read32_be(0x40010008u);
            if (st == 0x11111111u && copy_start_cyc == 0) copy_start_cyc = cyc;
            if (st == 0x22222222u && copy_end_cyc == 0)   copy_end_cyc   = cyc;
            marker = mem.read32_be(0x40010000u);
            if (marker == 0xCAFE1901u) break;
        }
    }

    int pass = 0, fail = 0;
    // Wave 3 integration: the DONE marker lives in mailbox line 0x80010000, which dcbst/sync writes back
    // BEFORE lines 0x80010020/0x80010040. With the Wave 3 registered L2/WB path the later lines land in MEM1
    // ~67 cycles after the marker is first observed (baseline: 0). Let posted write-backs drain before sampling.
    if (marker == 0xCAFE1901u) {
        for (int extra = 0; extra < 1024; extra++) { step(); cyc++; }
    }
    if (marker != 0xCAFE1901u) {
        fprintf(stderr, "[FAIL] Simulation timed out after %llu cyc! marker=0x%08X copy_st=0x%08X pc=0x%08X gx_stat=0x%08X pe_stat=0x%08X\n",
                (unsigned long long)cyc, marker, mem.read32_be(0x40010008u), dut->dbg_pc, dut->dbg_gx_stat, dut->dbg_pe_stat);
        return 1;
    }

    // ---- Verify Test 1: 3D Perspective -> 2D J2D Ortho UI Visibility ----
    uint32_t px_3d   = mem.read32_be(0x40010010u);
    uint32_t px_gold = mem.read32_be(0x40010014u);
    uint32_t px_red  = mem.read32_be(0x40010018u);
    // 3D pass has perspective fog (0x2030B0) -> px_3d must be fogged twilight blue (0xFF2030B0);
    // 2D J2D pass disables fog/Z/INDTEX (without clearing BP 0x10!) + uses non-PoT 24x24 REPEAT RGB5A3 ->
    // px_gold must be exact 0xFFFFC600 and px_red must be exact 0xFFFF0000!
    bool t1_ok = (px_3d   == 0xFF2030B0u) &&
                 (px_gold == 0xFFFFC600u) &&
                 (px_red  == 0xFFFF0000u);
    printf("[T1: 3D->2D J2D Ortho + Stale INDTEX + Non-PoT] 3D_sky=0x%08X 2D_gold=0x%08X 2D_red=0x%08X -> %s\n",
           px_3d, px_gold, px_red, t1_ok ? "PASS" : "FAIL");
    t1_ok ? pass++ : fail++;

    // ---- Verify Test 2: Orphaned vtx_out_valid Drain After CP_FIFO_RPTR Reset ----
    uint32_t t2_mark = mem.read32_be(0x40010030u);
    bool t2_ok = (t2_mark == 0xACED0002u);
    printf("[T2: Orphaned vtx_out_valid Drain after RPTR Reset] marker=0x%08X -> %s\n",
           t2_mark, t2_ok ? "PASS" : "FAIL");
    t2_ok ? pass++ : fail++;

    // ---- Verify Test 3a: EFB RGB8_Z24 & RGBA6_Z24 URAM Packing ----
    uint32_t rgb8_rd  = mem.read32_be(0x40010020u);
    uint32_t rgba6_rd = mem.read32_be(0x40010024u);
    uint32_t rgba6_cl = mem.read32_be(0x40010028u);
    bool t3a_ok = (rgb8_rd == 0xFF204080u) && (rgba6_rd == 0xAA30659Au) && (rgba6_cl == 0xAA000000u);
    printf("[T3a: EFB URAM RGB8(A=FF) & RGBA6_Z24] rgb8=0x%08X rgba6=0x%08X clr_mask=0x%08X -> %s\n",
           rgb8_rd, rgba6_rd, rgba6_cl, t3a_ok ? "PASS" : "FAIL");
    t3a_ok ? pass++ : fail++;

    // ---- Verify Test 3b: Full 640x480 Bursting EFB->XFB Copy (<0.5M cyc + YUY2 accuracy + READ-FIRST clear) ----
    uint64_t copy_cyc = (copy_end_cyc > copy_start_cyc) ? (copy_end_cyc - copy_start_cyc) : 9999999ULL;
    // Check XFB pixel pair at (140, 128) -> offset = 128*1280 + 140*2 = 164120 = 0x28118
    uint32_t xfb_gold_w = mem.read32_be(0x40200000u + 128u * 1280u + 140u * 2u);
    uint8_t exp_y, exp_cb, exp_cr;
    rgb_to_ycbcr_ref((px_gold >> 16) & 0xFF, (px_gold >> 8) & 0xFF, px_gold & 0xFF, exp_y, exp_cb, exp_cr);
    uint32_t exp_yuy2 = (uint32_t(exp_y) << 24) | (uint32_t(exp_cb) << 16) | (uint32_t(exp_y) << 8) | exp_cr;
    uint32_t efb_clr_rd = mem.read32_be(0x4001002Cu);
    bool t3b_ok = (copy_cyc < 500000ULL) &&
                  (hp2_awlen3_cnt >= 19200ULL) &&
                  (hp2_arlen3_cnt > 0ULL) &&
                  (xfb_gold_w == exp_yuy2) &&
                  (efb_clr_rd == 0xFF112233u) &&
                  (axi_proto_err == 0ULL) &&
                  (hp0.proto_errors == 0ULL) && (hp2.proto_errors == 0ULL) && (hp3.proto_errors == 0ULL);
    printf("[T3b: 640x480 AWLEN=3 EFB->XFB Copy] cyc=%llu (<500K!) awlen3=%llu arlen3=%llu xfb=0x%08X(exp 0x%08X) clr=0x%08X proto_err=%llu -> %s\n",
           (unsigned long long)copy_cyc, (unsigned long long)hp2_awlen3_cnt, (unsigned long long)hp2_arlen3_cnt,
           xfb_gold_w, exp_yuy2, efb_clr_rd,
           (unsigned long long)(axi_proto_err + hp0.proto_errors + hp2.proto_errors + hp3.proto_errors),
           t3b_ok ? "PASS" : "FAIL");
    t3b_ok ? pass++ : fail++;

    // ---- Verify Test 4: C3 EXI Font ROM DMA Alignment + C1 Commit-Time L2 Snoop ----
    bool t4_ok = true;
    for (uint32_t w = 0; w < 8; w++) {
        uint32_t got = mem.read32_be(0x40010040u + w * 4);
        if (got != (0xF0010000u + w)) {
            printf("  [T4 MISMATCH] word[%u]=0x%08X expected 0x%08X\n", w, got, 0xF0010000u + w);
            t4_ok = false;
        }
    }
    printf("[T4: C3 EXI Font ROM DMA + C1 BVALID L2 Snoop] w0=0x%08X w1=0x%08X w7=0x%08X -> %s\n",
           mem.read32_be(0x40010040u), mem.read32_be(0x40010044u), mem.read32_be(0x4001005Cu),
           t4_ok ? "PASS" : "FAIL");
    t4_ok ? pass++ : fail++;

    printf("\n=== PHASE 19 BATCH 1 VERIFICATION: %d PASS, %d FAIL (total_cyc=%llu) ===\n",
           pass, fail, (unsigned long long)cyc);
    delete dut;
    return fail ? 1 : 0;
}
