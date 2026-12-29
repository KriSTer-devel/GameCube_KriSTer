// sim/tb_hybrid_b3_capture.cpp — B3 Wind Waker Multi-Scene GX/CP/PE/VI/WGP + MEM1 Capture Harness
// Compiled with ENABLE_PL_GEKKO=1. Boots /tmp/gc-media/windwaker_usa.iso and captures 3 self-contained
// complete-frame traces (PE_FINISH to PE_FINISH, with non-zero triangles, real textures, and XFB copy)
// into /data/misterplex/kv260-cores/builds-gc/hybrid_lane/b3_traces/:
//   1. logo   : Nintendo / Dolby logo frame
//   2. title  : 3D Wind Waker title screen frame
//   3. outset : Post-title START+A scene or heaviest 3D scene reached within wall-time budget (<= 7 min)
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include "Vgamecube_top.h"
#include "Vgamecube_top___024root.h"
#include "verilated.h"
#include "common/axi4_ddr4_model.hpp"
#include "common/b3_trace_format.hpp"

static constexpr uint32_t GC_MEM1_SIZE = B3_MEM1_SIZE;
static constexpr uint16_t PAD_BTN_A     = 0x0100u;
static constexpr uint16_t PAD_BTN_START = 0x1000u;

static uint32_t rd_be32(const uint8_t* p) {
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]);
}

static bool load_iso(FILE* iso_f, Axi4MemBacking& mem, uint32_t& entry_out) {
    uint8_t probe[0x440];
    if (fseek(iso_f, 0, SEEK_SET) != 0 || fread(probe, 1, sizeof(probe), iso_f) != sizeof(probe)) {
        fprintf(stderr, "Failed to read ISO header\n");
        return false;
    }
    uint32_t gc_magic = rd_be32(probe + 0x1C);
    if (gc_magic != 0xC2339F3Du) {
        fprintf(stderr, "Not a GC ISO (magic=0x%08X)\n", gc_magic);
        return false;
    }
    uint32_t dol_off  = rd_be32(probe + 0x420);
    uint32_t fst_off  = rd_be32(probe + 0x424);
    uint32_t fst_size = rd_be32(probe + 0x428);
    uint32_t fst_max  = rd_be32(probe + 0x42C);
    if (fst_max < fst_size) fst_max = fst_size;

    memcpy(mem.mem.data(), probe, 0x20);

    uint32_t fst_pa = (GC_MEM1_SIZE - ((fst_max + 0xFFu) & ~0xFFu)) & ~0x1Fu;
    if (fst_size > 0 && fst_pa + fst_size <= GC_MEM1_SIZE) {
        fseek(iso_f, fst_off, SEEK_SET);
        (void)fread(mem.mem.data() + fst_pa, 1, fst_size, iso_f);
    }
    uint32_t bi2_pa = (fst_pa - 0x2000u) & ~0x1Fu;
    fseek(iso_f, 0x0440, SEEK_SET);
    (void)fread(mem.mem.data() + bi2_pa, 1, 0x2000, iso_f);

    uint8_t hdr[0x100];
    fseek(iso_f, dol_off, SEEK_SET);
    if (fread(hdr, 1, sizeof(hdr), iso_f) != sizeof(hdr)) return false;
    uint32_t bss_addr = rd_be32(hdr + 0xD8);
    uint32_t bss_size = rd_be32(hdr + 0xDC);
    entry_out         = rd_be32(hdr + 0xE0);
    if (bss_size) {
        uint32_t pa = bss_addr & 0x01FFFFFFu;
        if (pa + bss_size <= GC_MEM1_SIZE) memset(mem.mem.data() + pa, 0, bss_size);
    }
    for (int i = 0; i < 18; i++) {
        uint32_t foff = rd_be32(hdr + i * 4);
        uint32_t addr = rd_be32(hdr + 0x48 + i * 4);
        uint32_t size = rd_be32(hdr + 0x90 + i * 4);
        if (!size) continue;
        uint32_t pa = addr & 0x01FFFFFFu;
        if (pa + size > GC_MEM1_SIZE) return false;
        fseek(iso_f, dol_off + foff, SEEK_SET);
        if (fread(mem.mem.data() + pa, 1, size, iso_f) != size) return false;
    }

    mem.write32_be(0x40000020u, 0x0D15EA5Eu);
    mem.write32_be(0x40000024u, 0x00000001u);
    mem.write32_be(0x40000028u, GC_MEM1_SIZE);
    mem.write32_be(0x4000002Cu, 0x00000001u);
    mem.write32_be(0x40000030u, 0x00000000u);
    mem.write32_be(0x40000034u, 0x80000000u | bi2_pa);
    mem.write32_be(0x40000038u, 0x80000000u | fst_pa);
    mem.write32_be(0x4000003Cu, fst_max);
    mem.write32_be(0x400000CCu, 0x00000000u);
    mem.write32_be(0x400000D0u, 0x01000000u);
    mem.write32_be(0x400000ECu, 0x81800000u);
    mem.write32_be(0x400000F0u, GC_MEM1_SIZE);
    mem.write32_be(0x400000F4u, 0x80000000u | bi2_pa);
    mem.write32_be(0x400000F8u, 162000000u);
    mem.write32_be(0x400000FCu, 486000000u);
    printf("[B3_CAP] Loaded ISO: DOL@0x%08X entry=0x%08X FST@0x%08X (%u B)\n",
           dol_off, entry_out, 0x80000000u | fst_pa, fst_size);
    return true;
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

static uint32_t scan_xfb_luma(const Axi4MemBacking& mem, uint32_t pa, uint32_t stride, uint32_t w, uint32_t h, uint32_t& max_y_out) {
    pa &= 0x01FFFFE0u;
    if (w == 0 || w > 640) w = 640;
    if (h == 0 || h > 528) h = 480;
    if (stride < w * 2u) stride = w * 2u;
    if (pa + h * stride > GC_MEM1_SIZE) { max_y_out = 0; return 0; }
    uint32_t nb = 0, my = 0;
    for (uint32_t y = 0; y < h; y += 2) {
        const uint8_t* row = mem.mem.data() + pa + y * stride;
        for (uint32_t x = 0; x < w * 2u; x += 4) {
            uint8_t y0 = row[x];
            uint8_t y1 = row[x + 2];
            if (y0 > 24 || y1 > 24) nb++;
            if (y0 > my) my = y0;
            if (y1 > my) my = y1;
        }
    }
    max_y_out = my;
    return nb;
}

// WGP command stream builders for preamble state restore
static void push16(std::vector<uint8_t>& b, uint16_t v) { b.push_back((v >> 8) & 0xFF); b.push_back(v & 0xFF); }
static void push32(std::vector<uint8_t>& b, uint32_t v) { b.push_back((v >> 24) & 0xFF); b.push_back((v >> 16) & 0xFF); b.push_back((v >> 8) & 0xFF); b.push_back(v & 0xFF); }
static void push_cp(std::vector<uint8_t>& b, uint8_t reg, uint32_t val) { b.push_back(0x08); b.push_back(reg); push32(b, val); }
static void push_bp(std::vector<uint8_t>& b, uint8_t reg, uint32_t val) { b.push_back(0x61); push32(b, (uint32_t(reg) << 24) | (val & 0xFFFFFFu)); }
static void push_xf_block(std::vector<uint8_t>& b, uint16_t addr, const uint32_t* vals, size_t n) {
    size_t off = 0;
    while (off < n) {
        size_t chunk = std::min<size_t>(16, n - off);
        b.push_back(0x10);
        push16(b, uint16_t(chunk - 1));
        push16(b, uint16_t(addr + off));
        for (size_t i = 0; i < chunk; i++) push32(b, vals[off + i]);
        off += chunk;
    }
}

struct GxShadowState {
    uint32_t bp_val[256]{};
    bool     bp_v[256]{};
    uint32_t bp_e0_c[8]{};
    bool     bp_e0_c_v[8]{};
    uint32_t bp_e0_k[8]{};
    bool     bp_e0_k_v[8]{};
    uint32_t bp_59_val = 0;
    bool     bp_59_v = false;
    uint32_t xf_scalar[96]{};
    bool     xf_scalar_v[96]{};

    void on_bp(uint8_t reg, uint32_t val) {
        if (reg >= 0xE0 && reg <= 0xE7) {
            if (val & 0x800000u) {
                bp_e0_k[reg - 0xE0]   = val & 0xFFFFFFu;
                bp_e0_k_v[reg - 0xE0] = true;
            } else {
                bp_e0_c[reg - 0xE0]   = val & 0xFFFFFFu;
                bp_e0_c_v[reg - 0xE0] = true;
            }
        } else {
            bp_val[reg] = val & 0xFFFFFFu;
            bp_v[reg]   = true;
        }
    }

    void on_xf(uint16_t addr, uint32_t val) {
        if (addr == 0xFF59u) {
            bp_59_val = val & 0xFFFFFFu;
            bp_59_v   = true;
        } else if (addr >= 0x1000u && addr < 0x1060u) {
            xf_scalar[addr - 0x1000u]   = val;
            xf_scalar_v[addr - 0x1000u] = true;
        }
    }
};

struct FrameRecorder {
    bool active = false;
    std::vector<uint8_t> mem1_snap;
    B3TraceData tr;
    std::vector<uint8_t> pending_wgp;
    std::vector<uint8_t> gx_rd_line_bits; // 24MB / 32B / 8 = 96 KB
    uint64_t start_cyc = 0;
    uint32_t start_tri = 0;
    uint32_t start_pe  = 0;
    uint32_t rel_pe_cnt = 0;
    uint64_t efb_busy_cyc = 0;
    uint64_t tex_busy_cyc = 0;
    uint64_t tex_dma_reqs = 0;
    uint32_t xfb_copies = 0;
    uint32_t last_xfb_dst = 0;
    uint32_t last_xfb_stride = 1280;
    uint32_t last_xfb_w = 640;
    uint32_t last_xfb_h = 480;
    uint32_t war_hazards = 0;

    FrameRecorder() : mem1_snap(GC_MEM1_SIZE, 0), gx_rd_line_bits((GC_MEM1_SIZE >> 5) / 8u, 0) {}

    void mark_gx_read(uint32_t pa) {
        uint32_t line = (pa & 0x01FFFFFFu) >> 5;
        if ((line >> 3) < gx_rd_line_bits.size())
            gx_rd_line_bits[line >> 3] |= uint8_t(1u << (line & 7u));
    }
    bool was_gx_read(uint32_t pa) const {
        uint32_t line = (pa & 0x01FFFFFFu) >> 5;
        if ((line >> 3) < gx_rd_line_bits.size())
            return (gx_rd_line_bits[line >> 3] & uint8_t(1u << (line & 7u))) != 0;
        return false;
    }
    void clear_gx_reads() {
        memset(gx_rd_line_bits.data(), 0, gx_rd_line_bits.size());
    }

    void flush_wgp_chunk() {
        if (pending_wgp.empty()) return;
        B3Event ev{};
        ev.type  = B3_EV_WGP_BYTES;
        ev.addr  = uint32_t(tr.payload.size());
        ev.val64 = uint64_t(pending_wgp.size());
        tr.payload.insert(tr.payload.end(), pending_wgp.begin(), pending_wgp.end());
        tr.events.push_back(ev);
        pending_wgp.clear();
    }

    void push_wgp_bytes(uint8_t sz, uint32_t data) {
        if (!active) return;
        if (sz == 1) {
            pending_wgp.push_back(uint8_t(data & 0xFFu));
        } else if (sz == 2) {
            pending_wgp.push_back(uint8_t((data >> 8) & 0xFFu));
            pending_wgp.push_back(uint8_t(data & 0xFFu));
        } else {
            pending_wgp.push_back(uint8_t((data >> 24) & 0xFFu));
            pending_wgp.push_back(uint8_t((data >> 16) & 0xFFu));
            pending_wgp.push_back(uint8_t((data >>  8) & 0xFFu));
            pending_wgp.push_back(uint8_t(data & 0xFFu));
        }
    }

    void push_wgp_flush() {
        if (!active) return;
        flush_wgp_chunk();
        B3Event ev{};
        ev.type = B3_EV_WGP_FLUSH;
        tr.events.push_back(ev);
    }

    void push_mmio16(uint16_t addr16, uint16_t val, bool wait_idle) {
        if (!active) return;
        flush_wgp_chunk();
        B3Event ev{};
        ev.type  = B3_EV_MMIO16;
        ev.flags = wait_idle ? 1u : 0u;
        ev.aux16 = addr16;
        ev.val64 = val;
        tr.events.push_back(ev);
    }

    void push_mmio32(uint16_t addr16, uint32_t val, bool wait_idle) {
        if (!active) return;
        flush_wgp_chunk();
        B3Event ev{};
        ev.type  = B3_EV_MMIO32;
        ev.flags = wait_idle ? 1u : 0u;
        ev.aux16 = addr16;
        ev.val64 = val;
        tr.events.push_back(ev);
    }

    void push_mem1_w64(uint32_t phys, uint64_t data64, uint8_t strb) {
        if (!active) return;
        if (phys < 0x40000000u || phys >= 0x40000000u + GC_MEM1_SIZE) return;
        if (tr.events.size() > 1500000u) { active = false; return; }
        flush_wgp_chunk();
        bool war = was_gx_read(phys - 0x40000000u);
        if (war) war_hazards++;
        B3Event ev{};
        ev.type  = B3_EV_MEM1_W64;
        ev.flags = strb;
        ev.aux16 = war ? 1u : 0u;
        ev.addr  = phys;
        ev.val64 = data64;
        tr.events.push_back(ev);
    }

    void push_mem1_blk(uint32_t phys, const uint8_t* data, uint32_t len) {
        if (!active || len == 0) return;
        if (phys < 0x40000000u || phys + len > 0x40000000u + GC_MEM1_SIZE) return;
        flush_wgp_chunk();
        B3Event ev{};
        ev.type  = B3_EV_MEM1_BLK;
        ev.addr  = phys;
        ev.val64 = (uint64_t(tr.payload.size()) << 32) | uint64_t(len);
        tr.payload.insert(tr.payload.end(), data, data + len);
        tr.events.push_back(ev);
    }

    void push_efb_wr(uint32_t addr24, uint32_t val32) {
        if (!active) return;
        flush_wgp_chunk();
        B3Event ev{};
        ev.type  = B3_EV_EFB_WR;
        ev.addr  = addr24 & 0x00FFFFFFu;
        ev.val64 = val32;
        tr.events.push_back(ev);
    }

    void push_pe_fin() {
        if (!active) return;
        flush_wgp_chunk();
        rel_pe_cnt++;
        B3Event ev{};
        ev.type  = B3_EV_WAIT_PE_FIN;
        ev.aux16 = uint16_t(rel_pe_cnt);
        tr.events.push_back(ev);
        clear_gx_reads();
    }

    void start_snapshot(Vgamecube_top* dut,
                        const Axi4MemBacking& mem,
                        const GxShadowState& sh,
                        uint64_t cyc,
                        uint32_t cur_pe_fin) {
        auto* r = dut->rootp;
        active = true;
        memcpy(mem1_snap.data(), mem.mem.data(), GC_MEM1_SIZE);
        tr = B3TraceData{};
        pending_wgp.clear();
        clear_gx_reads();

        start_cyc    = cyc;
        start_tri    = dut->dbg_gx_tri_cnt;
        start_pe     = cur_pe_fin;
        rel_pe_cnt   = 0;
        efb_busy_cyc = 0;
        tex_busy_cyc = 0;
        tex_dma_reqs = 0;
        xfb_copies   = 0;
        war_hazards  = 0;

        tr.hdr.live_pe_fin_start = cur_pe_fin;
        tr.hdr.clear_ar = r->gamecube_top__DOT__u_gx_cp__DOT__r_clear_ar;
        tr.hdr.clear_gb = r->gamecube_top__DOT__u_gx_cp__DOT__r_clear_gb;
        tr.hdr.clear_z  = r->gamecube_top__DOT__u_gx_cp__DOT__r_clear_z;

        // 1. Snapshot 16 KB TLUT BRAM (8192 x 16-bit big-endian)
        tr.tlut_data.resize(8192u * 2u);
        for (int i = 0; i < 8192; i++) {
            uint16_t v = r->gamecube_top__DOT__u_gx_tex__DOT__u_tl01__DOT__mem[i];
            tr.tlut_data[i * 2 + 0] = uint8_t(v >> 8);
            tr.tlut_data[i * 2 + 1] = uint8_t(v & 0xFFu);
        }

        // 2. Build WGP preamble (CP internal regs + XF RAM + XF scalars + BP regs + leftover ring_buf)
        auto& pw = tr.preamble_wgp;
        push_cp(pw, 0x30, r->gamecube_top__DOT__u_gx_cp__DOT__cp_matidx_a);
        push_cp(pw, 0x40, r->gamecube_top__DOT__u_gx_cp__DOT__cp_matidx_b);
        push_cp(pw, 0x50, r->gamecube_top__DOT__u_gx_cp__DOT__vcd_lo);
        push_cp(pw, 0x60, r->gamecube_top__DOT__u_gx_cp__DOT__vcd_hi);
        for (int i = 0; i < 8; i++) {
            push_cp(pw, uint8_t(0x70 + i), r->gamecube_top__DOT__u_gx_cp__DOT__vat_a[i]);
            push_cp(pw, uint8_t(0x80 + i), r->gamecube_top__DOT__u_gx_cp__DOT__vat_b[i]);
            push_cp(pw, uint8_t(0x90 + i), r->gamecube_top__DOT__u_gx_cp__DOT__vat_c[i]);
        }
        for (int i = 0; i < 16; i++) {
            push_cp(pw, uint8_t(0xA0 + i), r->gamecube_top__DOT__u_gx_cp__DOT__array_base[i]);
            push_cp(pw, uint8_t(0xB0 + i), r->gamecube_top__DOT__u_gx_cp__DOT__array_stride[i]);
        }

        // XF RAM: 0x0000..0x00FF (rows 0..63), 0x0400..0x047F (rows 64..95),
        //         0x0600..0x067F (rows 96..127), 0x0500..0x05FF (rows 128..191)
        auto read_xf_ram = [&](uint32_t row_base, uint32_t nwords) -> std::vector<uint32_t> {
            std::vector<uint32_t> out(nwords);
            for (uint32_t w = 0; w < nwords; w++) {
                uint32_t row = row_base + (w >> 2);
                uint32_t bk  = w & 3u;
                uint32_t val = 0;
                if (bk == 0)      val = r->gamecube_top__DOT__u_gx_xf__DOT__u_xf_ram__DOT__bank0[row];
                else if (bk == 1) val = r->gamecube_top__DOT__u_gx_xf__DOT__u_xf_ram__DOT__bank1[row];
                else if (bk == 2) val = r->gamecube_top__DOT__u_gx_xf__DOT__u_xf_ram__DOT__bank2[row];
                else              val = r->gamecube_top__DOT__u_gx_xf__DOT__u_xf_ram__DOT__bank3[row];
                out[w] = val;
            }
            return out;
        };
        {
            auto v0 = read_xf_ram(0, 256);   push_xf_block(pw, 0x0000, v0.data(), v0.size());
            auto v1 = read_xf_ram(64, 128);  push_xf_block(pw, 0x0400, v1.data(), v1.size());
            auto v2 = read_xf_ram(128, 256); push_xf_block(pw, 0x0500, v2.data(), v2.size());
            auto v3 = read_xf_ram(96, 128);  push_xf_block(pw, 0x0600, v3.data(), v3.size());
        }
        for (uint32_t i = 0; i < 96; i++) {
            if (sh.xf_scalar_v[i]) {
                uint32_t v = sh.xf_scalar[i];
                push_xf_block(pw, uint16_t(0x1000u + i), &v, 1);
            }
        }

        // BP registers
        push_bp(pw, 0xFE, 0xFFFFFFu);
        for (int reg = 0; reg < 256; reg++) {
            if (!sh.bp_v[reg]) continue;
            if (reg == 0x45 || reg == 0x47 || reg == 0x48 || reg == 0x52 ||
                reg == 0x64 || reg == 0x65 || reg == 0x66 || reg == 0xFE)
                continue;
            if (reg >= 0xE0 && reg <= 0xE7) continue;
            push_bp(pw, uint8_t(reg), sh.bp_val[reg]);
        }
        if (sh.bp_59_v) push_bp(pw, 0x59, sh.bp_59_val);
        for (int i = 0; i < 8; i++) {
            if (sh.bp_e0_c_v[i]) push_bp(pw, uint8_t(0xE0 + i), sh.bp_e0_c[i]);
            if (sh.bp_e0_k_v[i]) push_bp(pw, uint8_t(0xE0 + i), sh.bp_e0_k[i]);
        }
        // Invalidate texture caches at end of preamble so frame starts clean
        push_bp(pw, 0x66, 0x000000u);
        uint32_t saved_mask = r->gamecube_top__DOT__u_gx_cp__DOT__bp_mask & 0xFFFFFFu;
        if (saved_mask != 0xFFFFFFu) {
            push_bp(pw, 0xFE, saved_mask);
        }

        // Any leftover bytes already fetched into CP's 32B ring_buf at PE_FINISH
        uint32_t rbc = r->gamecube_top__DOT__u_gx_cp__DOT__ring_buf_cnt;
        uint32_t rdi = r->gamecube_top__DOT__u_gx_cp__DOT__ring_rd_idx;
        for (uint32_t i = 0; i < rbc && i < 32u; i++) {
            pw.push_back(r->gamecube_top__DOT__u_gx_cp__DOT__ring_buf[(rdi + i) & 31u]);
        }

        // 3. Initial MMIO setup (VI + PE + PI FIFO + CP FIFO + CP_CR)
        auto add_m16 = [&](uint16_t a, uint16_t v) { tr.init_mmio.push_back({a, 0, v}); };
        auto add_m32 = [&](uint16_t a, uint32_t v) { tr.init_mmio.push_back({a, 1, v}); };

        for (int i = 0; i < 64; i++) {
            add_m16(uint16_t(0x2000u + i * 2), r->gamecube_top__DOT__u_vi__DOT__reg_file[i]);
        }
        add_m16(0x1000u, r->gamecube_top__DOT__u_gx_cp__DOT__pe_zconf);
        add_m16(0x1002u, r->gamecube_top__DOT__u_gx_cp__DOT__pe_aconf);
        add_m16(0x1004u, r->gamecube_top__DOT__u_gx_cp__DOT__pe_dalpha);
        add_m16(0x1006u, r->gamecube_top__DOT__u_gx_cp__DOT__pe_amode);
        add_m16(0x1008u, r->gamecube_top__DOT__u_gx_cp__DOT__pe_aconf2);
        add_m16(0x100Au, uint16_t((r->gamecube_top__DOT__u_gx_cp__DOT__pe_icr & 0x3u) | 0xCu));

        add_m32(0x3004u, r->gamecube_top__DOT__u_pi__DOT__intmr);
        add_m32(0x300Cu, r->gamecube_top__DOT__u_pi__DOT__fifo_base);
        add_m32(0x3010u, r->gamecube_top__DOT__u_pi__DOT__fifo_end);
        add_m32(0x3014u, r->gamecube_top__DOT__u_pi__DOT__fifo_wptr);

        add_m16(0x0002u, 0x0000u); // Disable CP read while loading pointers
        add_m16(0x0020u, r->gamecube_top__DOT__u_gx_cp__DOT__cp_fifo_base_lo);
        add_m16(0x0022u, r->gamecube_top__DOT__u_gx_cp__DOT__cp_fifo_base_hi);
        add_m16(0x0024u, r->gamecube_top__DOT__u_gx_cp__DOT__cp_fifo_end_lo);
        add_m16(0x0026u, r->gamecube_top__DOT__u_gx_cp__DOT__cp_fifo_end_hi);
        add_m16(0x0028u, r->gamecube_top__DOT__u_gx_cp__DOT__cp_fifo_hiwm_lo);
        add_m16(0x002Au, r->gamecube_top__DOT__u_gx_cp__DOT__cp_fifo_hiwm_hi);
        add_m16(0x002Cu, r->gamecube_top__DOT__u_gx_cp__DOT__cp_fifo_lowm_lo);
        add_m16(0x002Eu, r->gamecube_top__DOT__u_gx_cp__DOT__cp_fifo_lowm_hi);
        add_m16(0x0034u, r->gamecube_top__DOT__u_gx_cp__DOT__cp_fifo_wptr_lo);
        add_m16(0x0036u, r->gamecube_top__DOT__u_gx_cp__DOT__cp_fifo_wptr_hi);
        add_m16(0x0038u, r->gamecube_top__DOT__u_gx_cp__DOT__cp_fifo_rptr_lo);
        add_m16(0x003Au, r->gamecube_top__DOT__u_gx_cp__DOT__cp_fifo_rptr_hi);
        add_m16(0x003Cu, r->gamecube_top__DOT__u_gx_cp__DOT__cp_fifo_bp_lo);
        add_m16(0x003Eu, r->gamecube_top__DOT__u_gx_cp__DOT__cp_fifo_bp_hi);
        add_m16(0x0002u, r->gamecube_top__DOT__u_gx_cp__DOT__cp_cr);

        // 4. Any partial bytes buffered inside u_wgp at PE_FINISH
        uint32_t wcnt = r->gamecube_top__DOT__u_wgp__DOT__count;
        uint32_t wrdp = r->gamecube_top__DOT__u_wgp__DOT__rd_ptr;
        for (uint32_t i = 0; i < wcnt && i < 256u; i++) {
            uint32_t p = (wrdp + i) & 255u;
            uint8_t b = 0;
            uint32_t bk = p & 3u, row = p >> 2;
            if (bk == 0)      b = r->gamecube_top__DOT__u_wgp__DOT__mem0[row];
            else if (bk == 1) b = r->gamecube_top__DOT__u_wgp__DOT__mem1[row];
            else if (bk == 2) b = r->gamecube_top__DOT__u_wgp__DOT__mem2[row];
            else              b = r->gamecube_top__DOT__u_wgp__DOT__mem3[row];
            tr.init_wgp_tail.push_back(b);
        }
    }

    bool save_scene(const std::string& out_dir,
                    const std::string& name,
                    const Axi4MemBacking& live_mem,
                    uint64_t end_cyc,
                    uint32_t end_tri,
                    uint32_t end_pe,
                    uint32_t flags) {
        flush_wgp_chunk();
        tr.hdr.scene_flags       = flags;
        tr.hdr.live_pe_fin_end   = end_pe;
        tr.hdr.live_tri_cnt      = end_tri - start_tri;
        tr.hdr.live_cyc          = end_cyc - start_cyc;
        tr.hdr.live_efb_busy     = efb_busy_cyc;
        tr.hdr.live_tex_busy     = tex_busy_cyc;
        tr.hdr.live_tex_dma_reqs = tex_dma_reqs;
        tr.hdr.xfb_dst_addr      = last_xfb_dst;
        tr.hdr.xfb_stride        = last_xfb_stride;
        tr.hdr.xfb_w             = last_xfb_w;
        tr.hdr.xfb_h             = last_xfb_h;
        tr.hdr.war_hazards       = war_hazards;

        std::string base = out_dir + "/" + name;
        if (!b3_write_trace(base, tr, mem1_snap.data())) {
            fprintf(stderr, "[B3_CAP] ERROR writing %s\n", base.c_str());
            return false;
        }
        uint32_t max_luma = 0;
        std::string live_ppm = base + "_live.ppm";
        uint32_t nb_rgb = b3_write_xfb_ppm(live_ppm, live_mem.mem.data(),
                                           last_xfb_dst, last_xfb_stride,
                                           last_xfb_w, last_xfb_h, &max_luma);
        printf("[B3_CAP] SAVED scene='%s' pe=%u->%u tris=%u cyc=%llu efb=%llu tex=%llu tex_dma=%llu events=%zu payload=%zuB war=%u xfb=0x%07X(%ux%u) nb_rgb=%u maxY=%u\n",
               name.c_str(), start_pe, end_pe, tr.hdr.live_tri_cnt,
               (unsigned long long)tr.hdr.live_cyc,
               (unsigned long long)efb_busy_cyc,
               (unsigned long long)tex_busy_cyc,
               (unsigned long long)tex_dma_reqs,
               tr.events.size(), tr.payload.size(), war_hazards,
               last_xfb_dst, last_xfb_w, last_xfb_h, nb_rgb, max_luma);
        fflush(stdout);
        return true;
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    const char* iso_path = (argc > 1) ? argv[1] : "/tmp/gc-media/windwaker_usa.iso";
    std::string out_dir  = (argc > 2) ? argv[2] : "/data/misterplex/kv260-cores/builds-gc/hybrid_lane/b3_traces";
    double max_wall_sec  = (argc > 3) ? atof(argv[3]) : 420.0; // 7.0 min default (<= 8 min budget)
    uint64_t max_cycs    = (argc > 4) ? strtoull(argv[4], nullptr, 0) : 2500000000ULL;

    const char* irom_path = "/tmp/gc-media/dsp_rom.bin";
    const char* drom_path = "/tmp/gc-media/dsp_coef.bin";
    const char* font_path = "/tmp/gc-media/font_western.bin";

    FILE* iso_f = fopen(iso_path, "rb");
    if (!iso_f) { perror(iso_path); return 2; }

    Axi4MemBacking mem;
    Axi4Ddr4Port hp0("HP0_CPU", mem, 1);
    Axi4Ddr4Port hp2("HP2_GX",  mem, 1);
    Axi4Ddr4Port hp3("HP3_DMA", mem, 1);

    uint32_t entry_pc = 0x80003140u;
    if (!load_iso(iso_f, mem, entry_pc)) return 2;

    Vgamecube_top* dut = new Vgamecube_top;
    auto* r = dut->rootp;
    dut->clk = 0; dut->rst_n = 0; dut->cpu_enable = 0; dut->axi_quiesce = 0;
    dut->boot_pc = entry_pc;
    dut->rom_load_we = 0; dut->rom_load_is_drom = 0; dut->rom_load_addr = 0; dut->rom_load_data = 0;
    dut->font_load_we = 0; dut->font_load_addr = 0; dut->font_load_data = 0;
    dut->di_host_read_done = 0;
    dut->pad0_connected = 1; dut->pad0_buttons = 0;
    dut->pad0_stick_x = 0x80; dut->pad0_stick_y = 0x80;
    dut->pad0_cstick_x = 0x80; dut->pad0_cstick_y = 0x80;
    dut->pad0_trig_l = 0; dut->pad0_trig_r = 0;
    dut->ps_axi_awaddr = 0; dut->ps_axi_awvalid = 0;
    dut->ps_axi_wdata = 0; dut->ps_axi_wstrb = 0; dut->ps_axi_wvalid = 0;
    dut->ps_axi_bready = 0;
    dut->ps_axi_araddr = 0; dut->ps_axi_arvalid = 0;
    dut->ps_axi_rready = 0;

    GxShadowState shadow;
    FrameRecorder rec;

    auto step_raw = [&]() {
        Axi4PortSignals s0{}, s2{}, s3{};
        dut->clk = 0; dut->eval();
        copy_hp0_to_sig(dut, s0); copy_hp2_to_sig(dut, s2); copy_hp3_to_sig(dut, s3);
        hp0.drive_outputs(s0); hp2.drive_outputs(s2); hp3.drive_outputs(s3);
        copy_sig_to_hp0(s0, dut); copy_sig_to_hp2(s2, dut); copy_sig_to_hp3(s3, dut);
        dut->eval();
        dut->clk = 1; dut->eval();
        hp0.on_posedge(s0); hp2.on_posedge(s2); hp3.on_posedge(s3);
    };

    for (int i = 0; i < 20; i++) step_raw();
    dut->rst_n = 1;
    for (int i = 0; i < 10; i++) step_raw();

    auto load_bram16 = [&](const char* path, bool is_drom) {
        FILE* f = fopen(path, "rb");
        if (!f) { perror(path); return; }
        std::vector<uint8_t> b(8192);
        size_t n = fread(b.data(), 1, b.size(), f);
        fclose(f);
        for (size_t i = 0; i + 2 <= n; i += 2) {
            dut->rom_load_we = 1;
            dut->rom_load_is_drom = is_drom ? 1 : 0;
            dut->rom_load_addr = uint16_t(i / 2);
            dut->rom_load_data = uint16_t((uint16_t(b[i]) << 8) | b[i + 1]);
            step_raw();
        }
        dut->rom_load_we = 0;
        step_raw();
        printf("[B3_CAP] Loaded %zu B from %s (drom=%d)\n", n, path, is_drom ? 1 : 0);
    };
    load_bram16(irom_path, false);
    load_bram16(drom_path, true);
    {
        FILE* f = fopen(font_path, "rb");
        if (f) {
            std::vector<uint8_t> b(16384);
            size_t n = fread(b.data(), 1, b.size(), f);
            fclose(f);
            for (size_t i = 0; i + 4 <= n; i += 4) {
                dut->font_load_we = 1;
                dut->font_load_addr = uint16_t(i / 4);
                dut->font_load_data = rd_be32(b.data() + i);
                step_raw();
            }
            dut->font_load_we = 0;
            step_raw();
            printf("[B3_CAP] Loaded %zu B from %s\n", n, font_path);
        }
    }

    dut->cpu_enable = 1;

    auto t_start = std::chrono::steady_clock::now();
    uint64_t cyc = 0, insns = 0, di_rds = 0;
    bool prev_di_req = false;
    bool prev_vfd = false;
    uint32_t vi_frames = 0;
    uint32_t prev_pe_fin = 0;
    uint32_t scene_changes = 0;

    bool got_logo = false;
    int  logo_bright_seen = 0;
    bool got_title = false;
    int  title_3d_seen = 0;
    uint32_t title_vi_frame = 0;
    uint32_t title_scene_changes = 0;

    bool got_outset = false;
    bool outset_is_post_sc = false;
    uint64_t best_outset_efb = 0;
    uint32_t best_outset_tris = 0;
    int post_sc_heavy_frames = 0;

    uint32_t game_frame_idx = 0;
    uint32_t prev_pe_tri    = 0;
    uint64_t ff_jumps = 0, ff_skipped_cyc = 0;

    // Dynamic idle-spin detector (2048-cycle window) for fast-forwarding pure VIWaitForRetrace idle gaps
    uint32_t idle_win_cyc = 0;
    uint32_t idle_min_pc  = 0xFFFFFFFFu, idle_max_pc = 0;
    uint32_t idle_act_cnt = 0;

    // Initial clk=0 settle so 2-eval loop starts with settled FF outputs
    dut->clk = 0;
    dut->eval();

    while (cyc < max_cycs) {
        // Handle Host DI ISO read
        dut->di_host_read_done = 0;
        if (dut->di_host_read_req && !prev_di_req) {
            uint64_t disc_off = uint64_t(dut->di_host_disc_off_words) << 2;
            uint32_t dst_pa   = dut->di_host_mem_addr & 0x01FFFFFFu;
            uint32_t len      = dut->di_host_length;
            if (len > 0 && dst_pa + len <= GC_MEM1_SIZE) {
                fseeko(iso_f, off_t(disc_off), SEEK_SET);
                size_t got = fread(mem.mem.data() + dst_pa, 1, len, iso_f);
                if (got < len) memset(mem.mem.data() + dst_pa + got, 0, len - got);
                if (rec.active) {
                    rec.push_mem1_blk(0x40000000u + dst_pa, mem.mem.data() + dst_pa, len);
                }
            }
            di_rds++;
            idle_act_cnt++;
            dut->di_host_read_done = 1;
        }
        prev_di_req = dut->di_host_read_req;

        // Automated GameCube controller inputs after Title is captured
        if (got_title) {
            uint32_t dv = vi_frames - title_vi_frame;
            uint16_t btns = 0;
            if (dv >= 4 && dv < 36) {
                // Press START periodically on 3D title screen to enter File Select
                uint32_t phase = (dv - 4) % 10;
                if (phase < 4) btns = PAD_BTN_START;
            } else if (dv >= 36) {
                // Alternate A and START to advance through MemCard create / Quest 1 / Name / Intro
                uint32_t slot = ((dv - 36) / 10) % 4;
                uint32_t ph   = (dv - 36) % 10;
                if (ph < 4) {
                    if (slot == 0 || slot == 1 || slot == 2) btns = PAD_BTN_A;
                    else                                     btns = PAD_BTN_START;
                }
            }
            dut->pad0_buttons = btns;
        }

        // Pre-posedge AXI slave drive (FF outputs already settled from clk=0 eval at end of prior cycle!)
        Axi4PortSignals s0{}, s2{}, s3{};
        copy_hp0_to_sig(dut, s0); copy_hp2_to_sig(dut, s2); copy_hp3_to_sig(dut, s3);
        hp0.drive_outputs(s0); hp2.drive_outputs(s2); hp3.drive_outputs(s3);
        copy_sig_to_hp0(s0, dut); copy_sig_to_hp2(s2, dut); copy_sig_to_hp3(s3, dut);

        // Always track shadow BP & XF scalar state (tiny cost)
        if (r->gamecube_top__DOT__u_gx_cp__DOT__bp_we) {
            shadow.on_bp(r->gamecube_top__DOT__u_gx_cp__DOT__bp_reg,
                         r->gamecube_top__DOT__u_gx_cp__DOT__bp_val);
        }
        if (r->gamecube_top__DOT__u_gx_cp__DOT__xf_we) {
            shadow.on_xf(r->gamecube_top__DOT__u_gx_cp__DOT__xf_addr,
                         r->gamecube_top__DOT__u_gx_cp__DOT__xf_wdata);
        }

        // Track activity for idle-VBlank fast-forward detector
        uint32_t gstat_pre = dut->dbg_gx_stat;
        bool gx_idle_pre = (((gstat_pre >> 27) & 0x1Fu) == 0) &&
                           (((gstat_pre >> 3) & 1u) == 0) &&
                           (((gstat_pre >> 2) & 1u) == 0) &&
                           (((gstat_pre >> 1) & 1u) == 0) &&
                           (((gstat_pre >> 5) & 0xFu) == 0) &&
                           (((gstat_pre >> 4) & 1u) == 0) &&
                           ((gstat_pre & 1u) == 0);
        if (!gx_idle_pre || s0.wvalid || s2.wvalid || s2.arvalid ||
            r->gamecube_top__DOT__u_wgp__DOT__do_push ||
            r->gamecube_top__DOT__u_dsp__DOT__ar_dma_req ||
            r->gamecube_top__DOT__sel_dsp || r->gamecube_top__DOT__sel_di ||
            r->gamecube_top__DOT__sel_exi || r->gamecube_top__DOT__sel_si ||
            r->gamecube_top__DOT__sel_cp  || r->gamecube_top__DOT__sel_pe) {
            idle_act_cnt++;
        }

        // Record events when frame recorder is active
        if (rec.active) {
            uint32_t gstat = gstat_pre;
            if ((gstat >> 3) & 1u) rec.efb_busy_cyc++;
            if ((gstat >> 1) & 1u) rec.tex_busy_cyc++;

            if (r->gamecube_top__DOT__u_gx_tex__DOT__dma_req &&
                r->gamecube_top__DOT__tex_dma_ready &&
                r->gamecube_top__DOT__u_gx_tex__DOT__dma_burst) {
                rec.tex_dma_reqs++;
            }
            if (r->gamecube_top__DOT__gx_rd_req && r->gamecube_top__DOT__gx_rd_owner != 0) {
                rec.mark_gx_read(r->gamecube_top__DOT__gx_rd_addr);
            }
            if (r->gamecube_top__DOT__u_gx_cp__DOT__copy_start &&
                r->gamecube_top__DOT__u_gx_cp__DOT__copy_to_xfb) {
                rec.xfb_copies++;
                rec.last_xfb_dst    = (r->gamecube_top__DOT__u_gx_cp__DOT__r_copy_dst & 0xFFFFFu) << 5;
                rec.last_xfb_stride = (r->gamecube_top__DOT__u_gx_cp__DOT__r_copy_stride & 0x3FFu) << 5;
                uint32_t csz        = r->gamecube_top__DOT__u_gx_cp__DOT__r_copy_size;
                rec.last_xfb_w      = (csz & 0x3FFu) + 1u;
                rec.last_xfb_h      = ((csz >> 10) & 0x3FFu) + 1u;
            }

            // Record CPU HP0 & DMA HP3 writes to MEM1 (handle simultaneous AW+W on empty aw_q!)
            if (s0.wvalid && s0.wready) {
                if (!hp0.aw_q.empty()) {
                    const auto& w = hp0.aw_q.front();
                    rec.push_mem1_w64(w.addr + uint32_t(w.beat) * 8u, s0.wdata, s0.wstrb);
                } else if (s0.awvalid && s0.awready) {
                    rec.push_mem1_w64(s0.awaddr & ~7u, s0.wdata, s0.wstrb);
                }
            }
            if (s3.wvalid && s3.wready) {
                if (!hp3.aw_q.empty()) {
                    const auto& w = hp3.aw_q.front();
                    rec.push_mem1_w64(w.addr + uint32_t(w.beat) * 8u, s3.wdata, s3.wstrb);
                } else if (s3.awvalid && s3.awready) {
                    rec.push_mem1_w64(s3.awaddr & ~7u, s3.wdata, s3.wstrb);
                }
            }

            // Record WGP pushes & explicit flush
            if (r->gamecube_top__DOT__u_wgp__DOT__do_push) {
                rec.push_wgp_bytes(r->gamecube_top__DOT__gen_pl_gekko__DOT__u_gekko__DOT__wgp_wr_size,
                                   r->gamecube_top__DOT__gen_pl_gekko__DOT__u_gekko__DOT__wgp_wr_data);
            }
            if (r->gamecube_top__DOT__gen_pl_gekko__DOT__u_gekko__DOT__wgp_flush) {
                rec.push_wgp_flush();
            }

            // Record CP/PE/VI/PI MMIO writes (sel_* already includes sub_req!)
            if (r->gamecube_top__DOT__gen_pl_gekko__DOT__u_gekko__DOT__bus_we &&
                (r->gamecube_top__DOT__sel_cp || r->gamecube_top__DOT__sel_pe ||
                 r->gamecube_top__DOT__sel_vi || r->gamecube_top__DOT__sel_pi)) {
                uint16_t off = r->gamecube_top__DOT__sub_off;
                if (r->gamecube_top__DOT__sel_cp) {
                    bool wait_i = gx_idle_pre && ((off & 0xFFu) == 0x02u || (off & 0xFFu) >= 0x20u);
                    rec.push_mmio16(uint16_t(0x0000u | off), r->gamecube_top__DOT__sub_wdata16, wait_i);
                } else if (r->gamecube_top__DOT__sel_pe) {
                    rec.push_mmio16(uint16_t(0x1000u | off), r->gamecube_top__DOT__sub_wdata16, false);
                } else if (r->gamecube_top__DOT__sel_vi) {
                    rec.push_mmio16(uint16_t(0x2000u | off), r->gamecube_top__DOT__sub_wdata16, false);
                } else if (r->gamecube_top__DOT__sel_pi) {
                    uint32_t widx = (off >> 2) & 0x3Fu;
                    if (widx == 1 || (widx >= 3 && widx <= 6)) {
                        bool wait_i = gx_idle_pre && (widx >= 3 && widx <= 6);
                        rec.push_mmio32(uint16_t(0x3000u | off),
                                        r->gamecube_top__DOT__gen_pl_gekko__DOT__u_gekko__DOT__bus_wdata,
                                        wait_i);
                    }
                }
            }

            // Record CPU EFB pokes (rare)
            if (r->gamecube_top__DOT__gen_pl_gekko__DOT__u_gekko__DOT__bus_req &&
                r->gamecube_top__DOT__gen_pl_gekko__DOT__u_gekko__DOT__bus_we &&
                r->gamecube_top__DOT__u_gx_efb__DOT__cpu_efb_ready) {
                uint32_t ba = r->gamecube_top__DOT__gen_pl_gekko__DOT__u_gekko__DOT__bus_addr;
                if ((ba >> 24) == 0xC8u || (ba >> 24) == 0x08u) {
                    rec.push_efb_wr(ba & 0x00FFFFFFu,
                                    r->gamecube_top__DOT__gen_pl_gekko__DOT__u_gekko__DOT__bus_wdata);
                }
            }
        }

        // 2-eval cycle: posedge clk=1 then negedge clk=0 (ready for next iteration!)
        dut->clk = 1; dut->eval();
        hp0.on_posedge(s0); hp2.on_posedge(s2); hp3.on_posedge(s3);
        dut->clk = 0; dut->eval();
        cyc++;

        if (dut->dbg_retired) {
            insns++;
            uint32_t pc = dut->dbg_pc;
            if (pc < idle_min_pc) idle_min_pc = pc;
            if (pc > idle_max_pc) idle_max_pc = pc;
            if (pc == 0x80006950u) {
                uint32_t pa = dut->dbg_r3 & 0x01FFFFFFu;
                char buf[129] = {0};
                for (int k = 0; k < 128; k++) {
                    uint8_t ch = (pa + k < GC_MEM1_SIZE) ? mem.mem[pa + k] : 0;
                    if (!ch) break;
                    buf[k] = (ch >= 32 && ch < 127) ? char(ch) : ' ';
                }
                if (strstr(buf, "sceneChange")) scene_changes++;
                printf("[OSReport cyc=%llu sc=%u] %s\n", (unsigned long long)cyc, scene_changes, buf);
                fflush(stdout);
            }
        }
        if (dut->vid_frame_done && !prev_vfd) vi_frames++;
        prev_vfd = dut->vid_frame_done;

        // Idle-VBlank fast-forward: ONLY after Logo is captured & recorder is idle (avoids waking DSP/audio early
        // during boot Yaz0 decode, then collapses all ~450 idle logo VI frames in seconds!).
        idle_win_cyc++;
        if (idle_win_cyc >= 512u) {
            bool can_ff = got_logo && !rec.active &&
                          (idle_act_cnt == 0) &&
                          (idle_max_pc >= idle_min_pc) && ((idle_max_pc - idle_min_pc) <= 32u) &&
                          ((r->gamecube_top__DOT__gen_pl_gekko__DOT__u_gekko__DOT__msr & 0x8000u) != 0) &&
                          ((r->gamecube_top__DOT__u_vi__DOT__reg_file[1] & 3u) == 1u) &&
                          (r->gamecube_top__DOT__u_vi__DOT__di_status == 0);
            if (can_ff) {
                uint16_t dcr = r->gamecube_top__DOT__u_vi__DOT__reg_file[1];
                bool vi_nin  = ((dcr >> 2) & 1u) != 0;
                uint32_t fmt = (dcr >> 8) & 3u;
                uint32_t h_tot = (fmt == 1u) ? 864u : 858u;
                uint32_t v_tot = (fmt == 1u) ? (vi_nin ? 626u : 625u) : (vi_nin ? 526u : 525u);
                uint32_t tot_pix = h_tot * v_tot;
                uint32_t cur_h   = r->gamecube_top__DOT__u_vi__DOT__h_cnt;
                uint32_t cur_v   = r->gamecube_top__DOT__u_vi__DOT__v_cnt;
                uint32_t cur_pos = cur_v * h_tot + cur_h;

                auto dist_to = [&](uint32_t tv, uint32_t th) -> uint32_t {
                    if (tv >= v_tot || th >= h_tot) return tot_pix;
                    uint32_t tpos = tv * h_tot + th;
                    return (tpos > cur_pos) ? (tpos - cur_pos) : (tot_pix - cur_pos + tpos);
                };

                // Find nearest VI event: vblank_pulse (v=479, h=h_tot-1), frame_done, or enabled DI0..DI3
                uint32_t min_dpix = dist_to(479u, h_tot - 1u);
                min_dpix = std::min(min_dpix, dist_to(v_tot - 1u, h_tot - 1u));
                for (int di = 0; di < 4; di++) {
                    uint16_t hi = r->gamecube_top__DOT__u_vi__DOT__reg_file[24 + di * 2];
                    uint16_t lo = r->gamecube_top__DOT__u_vi__DOT__reg_file[25 + di * 2];
                    if ((hi & 0x1000u) != 0) {
                        uint32_t v1 = hi & 0x3FFu;
                        uint32_t h1 = lo & 0x3FFu;
                        if (v1 >= 1u && h1 >= 1u) {
                            min_dpix = std::min(min_dpix, dist_to(v1 - 1u, h1 - 1u));
                        }
                    }
                }

                // Leave 4 pixel ticks so RTL hardware fires the event natively!
                if (min_dpix > 8u) {
                    uint32_t jump_pix = min_dpix - 4u;
                    // VI_PIX_DIV=3, TB_CLK_DIV=2 -> 3 cyc/pix, 1.5 TB ticks/pix
                    uint32_t jump_cyc = jump_pix * 3u;
                    uint32_t dec_now  = r->gamecube_top__DOT__gen_pl_gekko__DOT__u_gekko__DOT__dec;
                    uint32_t max_tb_jump = (dec_now > 64u) ? (dec_now - 32u) : 0u;
                    uint32_t jump_tb  = jump_cyc / 2u;
                    if (jump_tb > max_tb_jump) {
                        jump_tb  = max_tb_jump;
                        jump_cyc = jump_tb * 2u;
                        jump_pix = jump_cyc / 3u;
                    }
                    if (jump_pix > 8u) {
                        uint32_t new_pos = (cur_pos + jump_pix) % tot_pix;
                        r->gamecube_top__DOT__u_vi__DOT__v_cnt = uint16_t(new_pos / h_tot);
                        r->gamecube_top__DOT__u_vi__DOT__h_cnt = uint16_t(new_pos % h_tot);
                        r->gamecube_top__DOT__gen_pl_gekko__DOT__u_gekko__DOT__tb  += jump_tb;
                        r->gamecube_top__DOT__gen_pl_gekko__DOT__u_gekko__DOT__dec -= jump_tb;
                        ff_jumps++;
                        ff_skipped_cyc += jump_cyc;
                    }
                }
            }
            idle_win_cyc = 0;
            idle_min_pc  = 0xFFFFFFFFu;
            idle_max_pc  = 0;
            idle_act_cnt = 0;
        }

        // Check PE_FINISH boundary
        uint32_t cur_pe_fin = (dut->dbg_pe_stat >> 16) & 0xFFFFu;
        if (cur_pe_fin != prev_pe_fin) {
            prev_pe_fin = cur_pe_fin;
            uint32_t pe_dtris = dut->dbg_gx_tri_cnt - prev_pe_tri;
            prev_pe_tri = dut->dbg_gx_tri_cnt;

            if (!rec.active) {
                // Cheaply check if a real logo or 3D frame just appeared before arming full recorder!
                bool arm_now = false;
                if (!got_logo && cur_pe_fin >= 35 && dut->vi_xfb_en) {
                    uint32_t my = 0;
                    uint32_t nb = scan_xfb_luma(mem, dut->vi_xfb_tfbl, dut->vi_xfb_stride, 640, 480, my);
                    if (nb >= 2500 && my >= 65) arm_now = true;
                } else if (got_logo && !got_title && pe_dtris >= 200) {
                    arm_now = true;
                } else if (got_title && (pe_dtris >= 150 || scene_changes > title_scene_changes)) {
                    arm_now = true;
                }
                if (arm_now) {
                    rec.start_snapshot(dut, mem, shadow, cyc, cur_pe_fin);
                }
            } else {
                rec.push_pe_fin();
                uint32_t dtris = dut->dbg_gx_tri_cnt - rec.start_tri;
                // A complete game frame has at least 1 copy_to_xfb before PE_FINISH
                if (rec.xfb_copies > 0) {
                    game_frame_idx++;
                    uint32_t max_y = 0;
                    uint32_t nb = scan_xfb_luma(mem, rec.last_xfb_dst, rec.last_xfb_stride,
                                                rec.last_xfb_w, rec.last_xfb_h, max_y);

                    if (dtris >= 200 || (game_frame_idx % 10 == 0) || (!got_logo && nb >= 500)) {
                        double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
                        printf("[FRAME #%u t=%.1fs cyc=%lluM(ff=%lluM) pe=%u->%u sc=%u btns=0x%04X] tris=%u efb=%llu tex=%llu tdma=%llu xfb_cp=%u nb=%u maxY=%u\n",
                               game_frame_idx, elapsed, (unsigned long long)(cyc / 1000000ULL),
                               (unsigned long long)(ff_skipped_cyc / 1000000ULL),
                               rec.start_pe, cur_pe_fin, scene_changes, dut->pad0_buttons,
                               dtris, (unsigned long long)rec.efb_busy_cyc,
                               (unsigned long long)rec.tex_busy_cyc,
                               (unsigned long long)rec.tex_dma_reqs,
                               rec.xfb_copies, nb, max_y);
                        fflush(stdout);
                    }

                    // Scene 1: Logo (peak Nintendo red logo: BT.601 Y=73 for pure red R=220,G=0,B=0)
                    if (!got_logo && dtris > 0 && rec.tex_dma_reqs > 0 && nb >= 2500 && max_y >= 65) {
                        logo_bright_seen++;
                        if (logo_bright_seen >= 2) {
                            rec.save_scene(out_dir, "logo", mem, cyc, dut->dbg_gx_tri_cnt, cur_pe_fin, 1u);
                            got_logo = true;
                        }
                    }

                    // Scene 2: 3D Title screen (first steady bright 3D frame after fade-in)
                    if (got_logo && !got_title && dtris >= 1000 && rec.tex_dma_reqs > 0 && nb >= 5000 && max_y >= 60) {
                        title_3d_seen++;
                        if (title_3d_seen >= 4) {
                            rec.save_scene(out_dir, "title", mem, cyc, dut->dbg_gx_tri_cnt, cur_pe_fin, 2u);
                            got_title = true;
                            title_vi_frame = vi_frames;
                            title_scene_changes = scene_changes;
                        }
                    } else if (got_title && dtris >= 300 && rec.tex_dma_reqs > 0 && nb >= 3000 && max_y >= 50) {
                        // Scene 3: Post-title scene (after START/A) OR heaviest 3D scene reached
                        bool is_post_sc = (scene_changes > title_scene_changes);
                        bool should_save = false;
                        if (!got_outset) {
                            if (vi_frames >= title_vi_frame + 6 || is_post_sc) should_save = true;
                        } else if (is_post_sc && !outset_is_post_sc && dtris >= 500) {
                            should_save = true;
                        } else if (is_post_sc == outset_is_post_sc) {
                            if (rec.efb_busy_cyc > best_outset_efb + (best_outset_efb / 50u) ||
                                dtris > best_outset_tris + (best_outset_tris / 50u)) {
                                should_save = true;
                            }
                        }
                        if (should_save) {
                            rec.save_scene(out_dir, "outset", mem, cyc, dut->dbg_gx_tri_cnt, cur_pe_fin,
                                           is_post_sc ? 4u : 3u);
                            got_outset       = true;
                            outset_is_post_sc = is_post_sc;
                            best_outset_efb  = rec.efb_busy_cyc;
                            best_outset_tris = dtris;
                        }
                        if (is_post_sc && dtris >= 1000) {
                            post_sc_heavy_frames++;
                        }
                    }

                    // Keep recording only when actively capturing a target scene (0 overhead between logo & title!)
                    bool keep_rec = (!got_logo) || (got_logo && !got_title && dtris >= 200) ||
                                    (got_title && (dtris >= 150 || scene_changes > title_scene_changes));
                    if (keep_rec)
                        rec.start_snapshot(dut, mem, shadow, cyc, cur_pe_fin);
                    else
                        rec.active = false;
                } else if (rec.rel_pe_cnt >= 4) {
                    rec.active = false;
                }
            }
        }

        if ((cyc % 10000000ULL) == 0) {
            double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
            printf("[PROG cyc=%lluM(ff=%lluM,j=%llu) t=%.1fs rate=%.2fM/s] PC=0x%08X CPI=%.2f DI=%llu VI=%u PE=%u TRI=%u sc=%u got=(%d,%d,%d)\n",
                   (unsigned long long)(cyc / 1000000ULL),
                   (unsigned long long)(ff_skipped_cyc / 1000000ULL),
                   (unsigned long long)ff_jumps,
                   elapsed,
                   elapsed > 0.1 ? (double(cyc) / 1e6 / elapsed) : 0.0,
                   dut->dbg_pc, insns ? double(cyc) / double(insns) : 0.0,
                   (unsigned long long)di_rds, vi_frames, cur_pe_fin, dut->dbg_gx_tri_cnt,
                   scene_changes, got_logo ? 1 : 0, got_title ? 1 : 0, got_outset ? 1 : 0);
            fflush(stdout);
            if (got_logo && got_title && got_outset &&
                (post_sc_heavy_frames >= 4 || vi_frames >= title_vi_frame + 60)) {
                printf("[B3_CAP] Captured logo, title, and outset/heavy-3D (post_sc=%d, dv=%u); stopping cleanly.\n",
                       outset_is_post_sc ? 1 : 0, vi_frames - title_vi_frame);
                break;
            }
            if (elapsed >= max_wall_sec && got_logo && got_title && got_outset) {
                printf("[B3_CAP] Reached wall-time budget (%.1fs >= %.1fs) with all 3 scenes captured.\n", elapsed, max_wall_sec);
                break;
            }
            if (elapsed >= max_wall_sec + 240.0) {
                printf("[B3_CAP] Hard wall-time cap reached (%.1fs).\n", elapsed);
                break;
            }
        }
    }

    double total_sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    printf("[B3_CAP DONE] cyc=%llu wall=%.1fs got_logo=%d got_title=%d got_outset=%d (post_sc=%d best_tris=%u best_efb=%llu)\n",
           (unsigned long long)cyc, total_sec, got_logo ? 1 : 0, got_title ? 1 : 0,
           got_outset ? 1 : 0, outset_is_post_sc ? 1 : 0, best_outset_tris,
           (unsigned long long)best_outset_efb);
    fclose(iso_f);
    delete dut;
    return (got_logo && got_title && got_outset) ? 0 : 1;
}
