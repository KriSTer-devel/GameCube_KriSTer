// sim/tb_hybrid_b3_replay.cpp — B3/B3b 162 MHz Hybrid PS-Gekko GX-Only Replay & Benchmark Harness
// Compiled with ENABLE_PL_GEKKO=0 (PL Gekko + CPU L2 stripped out; ps_gekko_bridge active).
// Replays self-contained Wind Waker frame traces exclusively through ps_gekko_bridge (ps_axi_*)
// with zero CPU stalls at 162 MHz across configurable DDR4 latencies (lat=40 and lat=8).
#include <algorithm>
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
#include "../host/hybrid_jit_bridge.h"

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

static void push32_be(std::vector<uint8_t>& b, uint32_t v) {
    b.push_back((v >> 24) & 0xFF); b.push_back((v >> 16) & 0xFF);
    b.push_back((v >>  8) & 0xFF); b.push_back(v & 0xFF);
}
static void push_bp(std::vector<uint8_t>& b, uint8_t reg, uint32_t val) {
    b.push_back(0x61);
    push32_be(b, (uint32_t(reg) << 24) | (val & 0xFFFFFFu));
}

struct ReplayMetrics {
    std::string scene;
    uint32_t    lat = 0;
    uint64_t    cyc_per_frame = 0;
    uint64_t    efb_busy = 0;
    uint64_t    tex_busy = 0;
    uint64_t    tex_dma_reqs = 0;
    uint64_t    tex_tlut_reqs = 0;
    uint64_t    hp2_ar_cnt = 0;
    uint64_t    hp2_aw_cnt = 0;
    uint64_t    l2_hits = 0;
    uint64_t    l2_misses = 0;
    uint32_t    tri_cnt = 0;
    uint32_t    pe_fin_cnt = 0;
    uint32_t    nb_rgb = 0;
    uint32_t    max_luma = 0;
    int         diff_vs_ref = 0;
    uint64_t    proto_errors = 0;
    double      gx_fps = 0.0;
    bool        axprot_ok = false;
};

class B3ReplayHarness {
public:
    Vgamecube_top* top;
    Axi4MemBacking mem;
    Axi4Ddr4Port   hp0, hp2, hp3;
    uint64_t       cycles = 0;

    bool     measuring = false;
    uint64_t efb_busy_cyc = 0;
    uint64_t tex_busy_cyc = 0;
    uint64_t tex_dma_reqs = 0;
    uint64_t tex_tlut_reqs = 0;
    bool     prev_tex_dma_req = false;

    explicit B3ReplayHarness(uint32_t lat)
        : hp0("HP0", mem, lat), hp2("HP2", mem, lat), hp3("HP3", mem, lat) {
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
        top->rom_load_we = 0; top->rom_load_is_drom = 0; top->rom_load_addr = 0; top->rom_load_data = 0;
        top->font_load_we = 0; top->font_load_addr = 0; top->font_load_data = 0;
        for (int i = 0; i < 16; i++) tick();
        top->rst_n = 1;
        for (int i = 0; i < 8; i++) tick();
    }
    ~B3ReplayHarness() { delete top; }

    bool check_axprot_axcache() const {
        return (top->m_axi_awprot == 2u)     && (top->m_axi_arprot == 2u)     &&
               (top->m_axi_awcache == 15u)   && (top->m_axi_arcache == 15u)   &&
               (top->m_axi_gx_awprot == 2u)  && (top->m_axi_gx_arprot == 2u)  &&
               (top->m_axi_gx_awcache == 15u)&& (top->m_axi_gx_arcache == 15u)&&
               (top->m_axi_dma_awprot == 2u) && (top->m_axi_dma_arprot == 2u) &&
               (top->m_axi_dma_awcache == 15u)&&(top->m_axi_dma_arcache == 15u);
    }

    void tick() {
        Axi4PortSignals s0{}, s2{}, s3{};
        top->eval();
        copy_hp0_to_sig(top, s0); copy_hp2_to_sig(top, s2); copy_hp3_to_sig(top, s3);
        hp0.drive_outputs(s0); hp2.drive_outputs(s2); hp3.drive_outputs(s3);
        copy_sig_to_hp0(s0, top); copy_sig_to_hp2(s2, top); copy_sig_to_hp3(s3, top);
        top->eval();

        if (measuring) {
            uint32_t gstat = top->dbg_gx_stat;
            if ((gstat >> 3) & 1u) efb_busy_cyc++;
            if ((gstat >> 1) & 1u) tex_busy_cyc++;
            bool req = (top->rootp->gamecube_top__DOT__u_gx_tex__DOT__dma_req != 0);
            if (req && !prev_tex_dma_req) {
                if (top->rootp->gamecube_top__DOT__u_gx_tex__DOT__dma_burst)
                    tex_dma_reqs++;
                else
                    tex_tlut_reqs++;
            }
            prev_tex_dma_req = req;
        } else {
            prev_tex_dma_req = (top->rootp->gamecube_top__DOT__u_gx_tex__DOT__dma_req != 0);
        }

        // Sample PRE-POSEDGE master outputs + slave ready/valid before clocking!
        copy_hp0_to_sig(top, s0); copy_hp2_to_sig(top, s2); copy_hp3_to_sig(top, s3);
        top->clk = 1; top->eval();
        hp0.on_posedge(s0); hp2.on_posedge(s2); hp3.on_posedge(s3);
        top->clk = 0; top->eval();
        cycles++;
    }

    void ps_write(uint32_t off, uint32_t val, uint8_t wstrb = 0xFu) {
        top->ps_axi_awaddr  = off & 0xFFFFFu;
        top->ps_axi_awvalid = 1;
        top->ps_axi_wdata   = val;
        top->ps_axi_wstrb   = wstrb & 0xFu;
        top->ps_axi_wvalid  = 1;
        top->ps_axi_bready  = 1;
        bool aw_done = false, w_done = false;
        for (int guard = 0; guard < 50000000; guard++) {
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
        fprintf(stderr, "ERROR: ps_write timeout at off=0x%05X dbg_gx_stat=0x%08X cp_r=0x%07X cp_w=0x%07X\n",
                off, top->dbg_gx_stat, top->dbg_cp_rptr, top->dbg_cp_wptr);
        std::exit(1);
    }

    uint32_t ps_read(uint32_t off) {
        top->ps_axi_araddr  = off & 0xFFFFFu;
        top->ps_axi_arvalid = 1;
        top->ps_axi_rready  = 1;
        bool ar_done = false;
        for (int guard = 0; guard < 50000000; guard++) {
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
        fprintf(stderr, "ERROR: ps_read timeout at off=0x%05X\n", off);
        std::exit(1);
    }

    void send_wgp_bytes(const uint8_t* data, size_t len) {
        size_t i = 0;
        while (i + 4 <= len) {
            uint32_t w = (uint32_t(data[i]) << 24) | (uint32_t(data[i + 1]) << 16) |
                         (uint32_t(data[i + 2]) << 8) | uint32_t(data[i + 3]);
            ps_write(GC_HYB_WGP_BURST + (i & 0x3Cu), w);
            i += 4;
        }
        if (i + 2 <= len) {
            uint16_t hw = (uint16_t(data[i]) << 8) | uint16_t(data[i + 1]);
            ps_write(GC_HYB_WGP_WR16, hw);
            i += 2;
        }
        while (i < len) {
            ps_write(GC_HYB_WGP_WR8, data[i]);
            i++;
        }
    }

    bool is_gx_idle_now() const {
        uint32_t gstat = top->dbg_gx_stat;
        bool cp_idle = (((gstat >> 27) & 0x1Fu) == 0);
        bool efb_b   = (((gstat >> 3) & 1u) != 0);
        bool xf_b    = (((gstat >> 2) & 1u) != 0);
        bool tex_b   = (((gstat >> 1) & 1u) != 0);
        bool tev_b   = (((gstat >> 5) & 0xFu) != 0);
        bool dl_b    = (((gstat >> 4) & 1u) != 0);
        bool tri_b   = ((gstat & 1u) != 0);
        uint32_t wgp_lvl = (top->dbg_mi_stat >> 24) & 0xFFu;
        bool pi_en   = (top->rootp->gamecube_top__DOT__u_pi__DOT__fifo_end != 0);
        bool wgp_b   = pi_en ? ((wgp_lvl >= 32u) || (top->rootp->gamecube_top__DOT__u_wgp__DOT__dma_st != 0))
                             : (wgp_lvl != 0);
        bool ring_b  = ((top->dbg_cp_rptr & 0x1FFFFFFu) != (top->dbg_cp_wptr & 0x1FFFFFFu)) &&
                       (((top->dbg_pe_stat >> 8) & 1u) != 0);
        return cp_idle && !efb_b && !xf_b && !tex_b && !tev_b && !dl_b && !tri_b && !wgp_b && !ring_b;
    }

    void wait_gx_idle_bridge(int max_cycles = 60000000) {
        for (int i = 0; i < 8; i++) tick();
        for (int c = 0; c < max_cycles; c++) {
            if (is_gx_idle_now() && top->axi_idle) return;
            tick();
        }
        fprintf(stderr, "ERROR: wait_gx_idle_bridge timeout! dbg_gx_stat=0x%08X cp_r=0x%07X cp_w=0x%07X pe_stat=0x%08X\n",
                top->dbg_gx_stat, top->dbg_cp_rptr, top->dbg_cp_wptr, top->dbg_pe_stat);
        std::exit(1);
    }

    void wait_pe_finish_rel(uint16_t pe0, uint16_t target_rel, int max_cycles = 25000000) {
        for (int c = 0; c < max_cycles; c++) {
            uint16_t cur = uint16_t((top->dbg_pe_stat >> 16) & 0xFFFFu);
            if (uint16_t(cur - pe0) >= target_rel) return;
            if (c == 5000000 || c == 15000000) {
                fprintf(stderr, "[DBG_STUCK c=%d] pe_cur=%u pe0=%u target=%u gstat=0x%08X cp_r=0x%07X cp_w=0x%07X pe_stat=0x%08X mi_stat=0x%08X tri=%u\n",
                        c, cur, pe0, target_rel, top->dbg_gx_stat, top->dbg_cp_rptr, top->dbg_cp_wptr,
                        top->dbg_pe_stat, top->dbg_mi_stat, top->dbg_gx_tri_cnt);
            }
            tick();
        }
        fprintf(stderr, "ERROR: wait_pe_finish_rel(%u) timeout! pe_cur=%u pe0=%u dbg_gx_stat=0x%08X cp_r=0x%07X cp_w=0x%07X pe_stat=0x%08X mi_stat=0x%08X tri=%u\n",
                target_rel, (top->dbg_pe_stat >> 16) & 0xFFFFu, pe0,
                top->dbg_gx_stat, top->dbg_cp_rptr, top->dbg_cp_wptr,
                top->dbg_pe_stat, top->dbg_mi_stat, top->dbg_gx_tri_cnt);
        std::exit(1);
    }
};

static ReplayMetrics run_replay_scene(const std::string& trace_dir,
                                      const std::string& scene,
                                      uint32_t lat,
                                      const std::string& ppm_suffix,
                                      const std::string& ref_suffix,
                                      bool write_ppm,
                                      bool verbose) {
    ReplayMetrics m{};
    m.scene = scene;
    m.lat   = lat;

    B3TraceData tr;
    std::vector<uint8_t> mem1_snap;
    std::string base = trace_dir + "/" + scene;
    if (!b3_read_trace(base, tr, mem1_snap)) {
        fprintf(stderr, "[B3_REPLAY] Failed to read trace %s\n", base.c_str());
        std::exit(2);
    }

    B3ReplayHarness h(lat);
    m.axprot_ok = h.check_axprot_axcache();
    if (!m.axprot_ok) {
        fprintf(stderr, "[B3_REPLAY] FAIL: AxPROT/AxCACHE check failed! gx_arprot=%u gx_arcache=%u\n",
                h.top->m_axi_gx_arprot, h.top->m_axi_gx_arcache);
        std::exit(3);
    }

    // Verify bridge ID
    uint32_t bid = h.ps_read(GC_HYB_REG_ID);
    if (bid != GC_HYB_MAGIC) {
        fprintf(stderr, "[B3_REPLAY] FAIL: bad bridge ID 0x%08X\n", bid);
        std::exit(3);
    }

    // --- PREAMBLE STEP 1: Restore 16 KB TLUT BRAM via standard BP 0x64/0x65 ---
    if (verbose) fprintf(stderr, "[DBG] step1 TLUT (%zuB) cyc=%llu\n", tr.tlut_data.size(), (unsigned long long)h.cycles);
    if (tr.tlut_data.size() >= 32u) {
        memcpy(h.mem.mem.data(), tr.tlut_data.data(), tr.tlut_data.size());
        uint32_t blocks32 = uint32_t(tr.tlut_data.size() / 32u);
        std::vector<uint8_t> s;
        push_bp(s, 0xFE, 0xFFFFFFu);
        push_bp(s, 0x64, 0x000000u);
        push_bp(s, 0x65, (blocks32 << 10) | 0u);
        h.send_wgp_bytes(s.data(), s.size());
        h.wait_gx_idle_bridge();
    }

    // --- PREAMBLE STEP 2: Clear 640x528 EFB color+Z to captured clear values ---
    if (verbose) fprintf(stderr, "[DBG] step2 EFB_CLR cyc=%llu\n", (unsigned long long)h.cycles);
    {
        std::vector<uint8_t> s;
        push_bp(s, 0xFE, 0xFFFFFFu);
        push_bp(s, 0x49, 0x000000u);
        push_bp(s, 0x4A, (527u << 10) | 639u);
        push_bp(s, 0x4B, 0x000000u);
        push_bp(s, 0x4D, 40u);
        push_bp(s, 0x4F, tr.hdr.clear_ar);
        push_bp(s, 0x50, tr.hdr.clear_gb);
        push_bp(s, 0x51, tr.hdr.clear_z);
        push_bp(s, 0x52, (1u << 14) | (1u << 11) | (6u << 4));
        h.send_wgp_bytes(s.data(), s.size());
        h.wait_gx_idle_bridge();
    }

    // --- PREAMBLE STEP 3: Restore CP/XF/BP state + leftover ring_buf bytes ---
    if (verbose) fprintf(stderr, "[DBG] step3 PREAMBLE (%zuB) cyc=%llu\n", tr.preamble_wgp.size(), (unsigned long long)h.cycles);
    if (!tr.preamble_wgp.empty()) {
        h.send_wgp_bytes(tr.preamble_wgp.data(), tr.preamble_wgp.size());
        h.wait_gx_idle_bridge();
    }

    // --- PREAMBLE STEP 4: Load 24 MB MEM1 snapshot + Restore MMIO + WGP tail ---
    if (verbose) fprintf(stderr, "[DBG] step4 MEM1+MMIO (%zu) + tail (%zuB) cyc=%llu\n",
                         tr.init_mmio.size(), tr.init_wgp_tail.size(), (unsigned long long)h.cycles);
    memcpy(h.mem.mem.data(), mem1_snap.data(), B3_MEM1_SIZE);
    for (const auto& mm : tr.init_mmio) {
        if (mm.is32) h.ps_write(GC_HYB_MMIO32_OFF + mm.addr16, mm.val, 0xFu);
        else         h.ps_write(GC_HYB_MMIO16_OFF + mm.addr16, mm.val, 0x3u);
    }
    if (!tr.init_wgp_tail.empty()) {
        h.send_wgp_bytes(tr.init_wgp_tail.data(), tr.init_wgp_tail.size());
    }
    for (int i = 0; i < 8; i++) h.tick();
    if (verbose) fprintf(stderr, "[DBG] step5 TIMED EVENTS (%zu) cyc=%llu gstat=0x%08X cp_r=0x%07X cp_w=0x%07X pe=%u\n",
                         tr.events.size(), (unsigned long long)h.cycles, h.top->dbg_gx_stat,
                         h.top->dbg_cp_rptr, h.top->dbg_cp_wptr, (h.top->dbg_pe_stat >> 16) & 0xFFFFu);

    // --- TIMED FRAME REPLAY @ 162 MHz (zero CPU stalls, exact PE_FINISH-to-PE_FINISH single frame!) ---
    uint16_t target_pe_delta = uint16_t(tr.hdr.live_pe_fin_end - tr.hdr.live_pe_fin_start);
    if (target_pe_delta == 0) target_pe_delta = 1;
    uint64_t cyc0    = h.cycles;
    uint32_t tri0    = h.top->dbg_gx_tri_cnt;
    uint16_t pe0     = uint16_t((h.top->dbg_pe_stat >> 16) & 0xFFFFu);
    uint64_t ar0     = h.hp2.ar_count;
    uint64_t aw0     = h.hp2.aw_count;
#ifdef HAS_TEX_L2
    uint32_t l2_h0   = h.top->dbg_tex_l2_hits;
    uint32_t l2_m0   = h.top->dbg_tex_l2_misses;
#endif
    h.efb_busy_cyc   = 0;
    h.tex_busy_cyc   = 0;
    h.tex_dma_reqs   = 0;
    h.tex_tlut_reqs  = 0;
    h.measuring      = true;

    auto frame_pe_done = [&]() -> bool {
        uint16_t cur = uint16_t((h.top->dbg_pe_stat >> 16) & 0xFFFFu);
        return uint16_t(cur - pe0) >= target_pe_delta;
    };

    for (const auto& ev : tr.events) {
        if (frame_pe_done()) break;
        switch (ev.type) {
            case B3_EV_WGP_BYTES: {
                size_t off = ev.addr;
                size_t len = static_cast<size_t>(ev.val64);
                if (off + len <= tr.payload.size()) {
                    h.send_wgp_bytes(tr.payload.data() + off, len);
                }
                break;
            }
            case B3_EV_WGP_FLUSH:
                h.ps_write(GC_HYB_WGP_FLUSH, 1u);
                break;
            case B3_EV_MMIO16:
                if (ev.flags & 1u) h.wait_gx_idle_bridge();
                h.ps_write(GC_HYB_MMIO16_OFF + ev.aux16, uint32_t(ev.val64), 0x3u);
                break;
            case B3_EV_MMIO32:
                if (ev.flags & 1u) h.wait_gx_idle_bridge();
                h.ps_write(GC_HYB_MMIO32_OFF + ev.aux16, uint32_t(ev.val64), 0xFu);
                break;
            case B3_EV_MEM1_W64:
                if (ev.aux16 & 1u) h.wait_gx_idle_bridge();
                h.mem.write64_le_strb(ev.addr, ev.val64, ev.flags);
                break;
            case B3_EV_MEM1_BLK: {
                size_t off = static_cast<size_t>(ev.val64 >> 32);
                size_t len = static_cast<size_t>(ev.val64 & 0xFFFFFFFFu);
                uint32_t pa = ev.addr - 0x40000000u;
                if (pa + len <= B3_MEM1_SIZE && off + len <= tr.payload.size()) {
                    memcpy(h.mem.mem.data() + pa, tr.payload.data() + off, len);
                }
                break;
            }
            case B3_EV_WAIT_PE_FIN:
                if (verbose) fprintf(stderr, "[DBG] WAIT_PE_FIN target=%u cur_rel=%u cyc=%llu gstat=0x%08X cp_r=0x%07X cp_w=0x%07X\n",
                                     ev.aux16, uint16_t(((h.top->dbg_pe_stat >> 16) & 0xFFFFu) - pe0),
                                     (unsigned long long)h.cycles, h.top->dbg_gx_stat,
                                     h.top->dbg_cp_rptr, h.top->dbg_cp_wptr);
                h.wait_pe_finish_rel(pe0, ev.aux16);
                break;
            case B3_EV_EFB_WR:
                h.ps_write(GC_HYB_REG_EFB_CTRL, 0u);
                h.ps_write(GC_HYB_REG_EFB_ADDR, ev.addr & 0x00FFFFFFu);
                h.ps_write(GC_HYB_REG_EFB_DATA, uint32_t(ev.val64));
                break;
            default:
                break;
        }
    }

    // Ensure target PE_FINISH has fired (exact single-frame PE_FINISH-to-PE_FINISH boundary,
    // without draining pre-queued commands from Frame N+1!)
    h.wait_pe_finish_rel(pe0, target_pe_delta);
    h.measuring = false;

    m.cyc_per_frame = h.cycles - cyc0;
    m.efb_busy      = h.efb_busy_cyc;
    m.tex_busy      = h.tex_busy_cyc;
    m.tex_dma_reqs  = h.tex_dma_reqs;
    m.tex_tlut_reqs = h.tex_tlut_reqs;
    m.hp2_ar_cnt    = h.hp2.ar_count - ar0;
    m.hp2_aw_cnt    = h.hp2.aw_count - aw0;
    m.tri_cnt       = h.top->dbg_gx_tri_cnt - tri0;
    m.pe_fin_cnt    = uint16_t(((h.top->dbg_pe_stat >> 16) & 0xFFFFu) - pe0);
    m.proto_errors  = h.hp0.proto_errors + h.hp2.proto_errors + h.hp3.proto_errors;
    m.gx_fps        = (m.cyc_per_frame > 0) ? (162000000.0 / double(m.cyc_per_frame)) : 0.0;
#ifdef HAS_TEX_L2
    m.l2_hits       = uint32_t(h.top->dbg_tex_l2_hits - l2_h0);
    m.l2_misses     = uint32_t(h.top->dbg_tex_l2_misses - l2_m0);
#endif

    // Write replayed XFB PPM and compare against reference PPM (live or baseline)
    std::string ppm_path = base + ppm_suffix + ".ppm";
    if (write_ppm) {
        m.nb_rgb = b3_write_xfb_ppm(ppm_path, h.mem.mem.data(),
                                    tr.hdr.xfb_dst_addr, tr.hdr.xfb_stride,
                                    tr.hdr.xfb_w, tr.hdr.xfb_h, &m.max_luma);
    } else {
        std::string tmp_ppm = base + ppm_suffix + "_lat" + std::to_string(lat) + ".ppm";
        m.nb_rgb = b3_write_xfb_ppm(tmp_ppm, h.mem.mem.data(),
                                    tr.hdr.xfb_dst_addr, tr.hdr.xfb_stride,
                                    tr.hdr.xfb_w, tr.hdr.xfb_h, &m.max_luma);
        ppm_path = tmp_ppm;
    }

    if (!ref_suffix.empty()) {
        std::string ref_ppm = base + ref_suffix + ".ppm";
        m.diff_vs_ref = b3_compare_ppm(ppm_path, ref_ppm);
    }

    return m;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    bool verbose = false;
    std::string trace_dir   = "/data/misterplex/kv260-cores/builds-gc/hybrid_lane/b3_traces";
    std::string out_summary = "/data/misterplex/kv260-cores/builds-gc/hybrid_lane/b3_baseline.txt";
    std::string ppm_suffix  = "_replay";
    std::string ref_suffix  = "_live";
    std::vector<std::string> scenes = {"logo", "title", "outset"};
    std::vector<uint32_t>    lats   = {40u, 8u};

    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--trace-dir" && i + 1 < argc) trace_dir = argv[++i];
        else if (a == "--out" && i + 1 < argc) out_summary = argv[++i];
        else if (a == "--ppm-suffix" && i + 1 < argc) ppm_suffix = argv[++i];
        else if (a == "--ref-suffix" && i + 1 < argc) ref_suffix = argv[++i];
        else if (a == "--verbose") verbose = true;
        else if (a == "--scenes" && i + 1 < argc) {
            scenes.clear();
            std::string s = argv[++i];
            size_t p = 0;
            while (p < s.size()) {
                size_t c = s.find(',', p);
                if (c == std::string::npos) { scenes.push_back(s.substr(p)); break; }
                scenes.push_back(s.substr(p, c - p));
                p = c + 1;
            }
        } else if (a == "--lats" && i + 1 < argc) {
            lats.clear();
            std::string s = argv[++i];
            size_t p = 0;
            while (p < s.size()) {
                size_t c = s.find(',', p);
                if (c == std::string::npos) { lats.push_back(uint32_t(atoi(s.substr(p).c_str()))); break; }
                lats.push_back(uint32_t(atoi(s.substr(p, c - p).c_str())));
                p = c + 1;
            }
        }
    }

    std::vector<ReplayMetrics> results;
    for (const auto& sc : scenes) {
        for (size_t li = 0; li < lats.size(); li++) {
            uint32_t lat = lats[li];
            bool is_primary = (li == 0);
            auto m = run_replay_scene(trace_dir, sc, lat, ppm_suffix, ref_suffix, is_primary, verbose);
            results.push_back(m);
            double l2_hr = (m.l2_hits + m.l2_misses > 0)
                           ? (100.0 * double(m.l2_hits) / double(m.l2_hits + m.l2_misses))
                           : 0.0;
            printf("[B3_REPLAY scene=%-6s lat=%2u] cyc=%9llu fps=%6.2f efb=%9llu tex=%9llu tex_dma=%7llu hp2_ar=%7llu tris=%5u pe=%u nb=%6u maxY=%3u diff_ref=%d l2=%llu/%llu(%.1f%%) axprot=%s err=%llu\n",
                   m.scene.c_str(), m.lat,
                   (unsigned long long)m.cyc_per_frame, m.gx_fps,
                   (unsigned long long)m.efb_busy, (unsigned long long)m.tex_busy,
                   (unsigned long long)m.tex_dma_reqs, (unsigned long long)m.hp2_ar_cnt,
                   m.tri_cnt, m.pe_fin_cnt, m.nb_rgb, m.max_luma, m.diff_vs_ref,
                   (unsigned long long)m.l2_hits, (unsigned long long)m.l2_misses, l2_hr,
                   m.axprot_ok ? "OK" : "FAIL", (unsigned long long)m.proto_errors);
            fflush(stdout);
        }
    }

    FILE* fo = fopen(out_summary.c_str(), "w");
    if (fo) {
#ifdef HAS_TEX_L2
        fprintf(fo, "# B3b 162 MHz Hybrid PS-Gekko GX-Only Replay Results (WITH 256 KB 8-URAM GX TEX-L2)\n");
#else
        fprintf(fo, "# B3 162 MHz Hybrid PS-Gekko GX-Only Replay Baseline (NO TEX-L2)\n");
#endif
        fprintf(fo, "# Clock: 162.000 MHz | ENABLE_PL_GEKKO=0 | AXI_PROT=3'b010 | AXI_CACHE=4'b1111\n");
        fprintf(fo, "%-8s %4s %11s %8s %11s %11s %9s %9s %6s %8s %10s %10s %7s %8s\n",
                "scene", "lat", "cyc_frame", "gx_fps", "efb_busy", "tex_busy",
                "tex_dma", "hp2_ar", "tris", "nb_rgb", "l2_hits", "l2_misses", "l2_hr%", "diff_ref");
        for (const auto& m : results) {
            double l2_hr = (m.l2_hits + m.l2_misses > 0)
                           ? (100.0 * double(m.l2_hits) / double(m.l2_hits + m.l2_misses))
                           : 0.0;
            fprintf(fo, "%-8s %4u %11llu %8.2f %11llu %11llu %9llu %9llu %6u %8u %10llu %10llu %6.2f%% %8d\n",
                    m.scene.c_str(), m.lat,
                    (unsigned long long)m.cyc_per_frame, m.gx_fps,
                    (unsigned long long)m.efb_busy, (unsigned long long)m.tex_busy,
                    (unsigned long long)m.tex_dma_reqs, (unsigned long long)m.hp2_ar_cnt,
                    m.tri_cnt, m.nb_rgb,
                    (unsigned long long)m.l2_hits, (unsigned long long)m.l2_misses, l2_hr,
                    m.diff_vs_ref);
        }
        fclose(fo);
        printf("[B3_REPLAY] Wrote summary to %s\n", out_summary.c_str());
    }

    int fails = 0;
    for (const auto& m : results) {
        if (!m.axprot_ok || m.proto_errors != 0 || m.nb_rgb == 0 || m.tri_cnt == 0) fails++;
    }
    return fails == 0 ? 0 : 1;
}
