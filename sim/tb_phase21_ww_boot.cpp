// sim/tb_phase21_ww_boot.cpp — Wind Waker DOL Boot Verilator Regression & Stall Diagnostic
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "Vgamecube_top.h"
#include "Vgamecube_top___024root.h"
#include "verilated.h"
#include "common/axi4_ddr4_model.hpp"

static uint32_t rd_be32(const uint8_t* p) {
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]);
}

static bool load_dol(const char* path, Axi4MemBacking& mem, uint32_t& entry_out) {
    FILE* f = fopen(path, "rb");
    if (!f) { perror(path); return false; }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    std::vector<uint8_t> buf(sz);
    if (fread(buf.data(), 1, sz, f) != size_t(sz)) { fclose(f); return false; }
    fclose(f);

    uint32_t text_off[7], data_off[11], text_addr[7], data_addr[11], text_sz[7], data_sz[11];
    for (int i = 0; i < 7; i++)  text_off[i]  = rd_be32(buf.data() + 0x00 + i * 4);
    for (int i = 0; i < 11; i++) data_off[i]  = rd_be32(buf.data() + 0x1C + i * 4);
    for (int i = 0; i < 7; i++)  text_addr[i] = rd_be32(buf.data() + 0x48 + i * 4);
    for (int i = 0; i < 11; i++) data_addr[i] = rd_be32(buf.data() + 0x64 + i * 4);
    for (int i = 0; i < 7; i++)  text_sz[i]   = rd_be32(buf.data() + 0x90 + i * 4);
    for (int i = 0; i < 11; i++) data_sz[i]   = rd_be32(buf.data() + 0xAC + i * 4);
    uint32_t bss_addr = rd_be32(buf.data() + 0xD8);
    uint32_t bss_sz   = rd_be32(buf.data() + 0xDC);
    entry_out         = rd_be32(buf.data() + 0xE0);

    auto load_sec = [&](uint32_t off, uint32_t addr, uint32_t len) {
        if (!len) return;
        uint32_t pa = addr & 0x01FFFFFFu;
        for (uint32_t i = 0; i < len; i += 4) {
            uint32_t w = (off + i + 4 <= buf.size()) ? rd_be32(buf.data() + off + i) : 0;
            mem.write32_be(0x40000000u + pa + i, w);
        }
    };
    if (bss_sz) {
        uint32_t pa = bss_addr & 0x01FFFFFFu;
        for (uint32_t i = 0; i < bss_sz; i += 4) mem.write32_be(0x40000000u + pa + i, 0);
    }
    for (int i = 0; i < 7; i++)  load_sec(text_off[i], text_addr[i], text_sz[i]);
    for (int i = 0; i < 11; i++) load_sec(data_off[i], data_addr[i], data_sz[i]);

    // Authentic GameCube OS low-memory boot globals (matching ag_gc_host.c)
    mem.write32_be(0x40000020u, 0x0D15EA5Eu);
    mem.write32_be(0x40000024u, 0x00000001u);
    mem.write32_be(0x40000028u, 0x01800000u); // 24 MB MEM1
    mem.write32_be(0x4000002Cu, 0x00000001u); // Retail DOL-001
    mem.write32_be(0x40000030u, 0x00000000u); // ArenaLo=0
    mem.write32_be(0x40000034u, 0x817F0100u); // ArenaHi
    mem.write32_be(0x40000038u, 0x817F2100u); // FST Location
    mem.write32_be(0x4000003Cu, 0x0000DEE0u); // FST Max Size
    mem.write32_be(0x400000CCu, 0x00000000u); // NTSC
    mem.write32_be(0x400000D0u, 0x01000000u); // 16 MB ARAM
    mem.write32_be(0x400000ECu, 0x81800000u); // End of MEM1
    mem.write32_be(0x400000F0u, 0x01800000u); // Simulated MEM1
    mem.write32_be(0x400000F4u, 0x817F0100u); // BI2 ptr
    mem.write32_be(0x400000F8u, 162000000u);  // Bus clock
    mem.write32_be(0x40000000u, 0x475A4C45u);
    mem.write32_be(0x40000004u, 0x30310000u);
    mem.write32_be(0x4000001Cu, 0xC2339F3Du);
    mem.write32_be(0x400000FCu, 486000000u);
    mem.write32_be(0x417F0100u + 0x04, 0x01800000u);
    mem.write32_be(0x417F0100u + 0x18, 0x00000001u);
    mem.write32_be(0x417F2100u + 0x00, 0x01000000u);
    mem.write32_be(0x417F2100u + 0x04, 0x00000000u);
    mem.write32_be(0x417F2100u + 0x08, 0x00000001u);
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

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    const char* dol_path = (argc > 1) ? argv[1] : "/tmp/ww_main.dol";
    uint64_t target_insns = (argc > 2) ? strtoull(argv[2], nullptr, 0) : 5000000ULL;
    uint64_t max_cycs = (argc > 3) ? strtoull(argv[3], nullptr, 0) : 80000000ULL;

    Axi4MemBacking mem;
    Axi4Ddr4Port hp0("HP0_CPU", mem, 8);
    Axi4Ddr4Port hp2("HP2_GX",  mem, 8);
    Axi4Ddr4Port hp3("HP3_DMA", mem, 8);

    uint32_t entry_pc = 0x80003140u;
    if (!load_dol(dol_path, mem, entry_pc)) return 2;
    printf("[WW_BOOT] Loaded %s entry=0x%08X target_insns=%llu\n",
           dol_path, entry_pc, (unsigned long long)target_insns);

    Vgamecube_top* dut = new Vgamecube_top;
    dut->clk = 0; dut->rst_n = 0; dut->cpu_enable = 0; dut->axi_quiesce = 0;
    dut->boot_pc = entry_pc;
    dut->font_load_we = 0; dut->font_load_addr = 0; dut->font_load_data = 0; dut->di_host_read_done = 0;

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
        dut->clk = 1; dut->eval();
        hp0.on_posedge(s0); hp2.on_posedge(s2); hp3.on_posedge(s3);
    };

    for (int i = 0; i < 20; i++) step();
    dut->rst_n = 1;
    for (int i = 0; i < 10; i++) step();
    dut->cpu_enable = 1;

    uint64_t cyc = 0;
    uint64_t insns = 0;
    uint64_t stall_cycs = 0;
    uint64_t di_rds = 0;
    uint64_t gx_loop_hits = 0;
    bool prev_di_req = false;
    bool stalled = false;

    while (cyc < max_cycs) {
        dut->di_host_read_done = 0;
        if (dut->di_host_read_req && !prev_di_req) {
            di_rds++;
            printf("[DI_READ #%llu insns=%llu cyc=%llu] off_words=0x%08X mem=0x%08X len=0x%08X\n",
                   (unsigned long long)di_rds, (unsigned long long)insns, (unsigned long long)cyc,
                   dut->di_host_disc_off_words, dut->di_host_mem_addr, dut->di_host_length);
            dut->di_host_read_done = 1;
        }
        prev_di_req = dut->di_host_read_req;
        step();
        cyc++;
        if (dut->dbg_retired) {
            insns++;
            stall_cycs = 0;
            if (dut->dbg_pc == 0x80006950) {
                uint32_t pa = dut->dbg_r3 & 0x01FFFFFFu;
                char buf[129] = {0};
                for (int k = 0; k < 128; k++) {
                    uint32_t w = mem.read32_be(0x40000000u + ((pa + k) & ~3u));
                    uint8_t ch = (w >> ((3 - ((pa + k) & 3u)) * 8)) & 0xFF;
                    if (!ch) break;
                    buf[k] = (ch >= 32 && ch < 127) ? char(ch) : 32;
                }
                printf("[OSReport insns=%llu] %s\n", (unsigned long long)insns, buf);
            }
            if (dut->dbg_pc == 0x803237A4 || dut->dbg_pc == 0x80323924 || dut->dbg_pc == 0x80323944 ||
                dut->dbg_pc == 0x8032394C || dut->dbg_pc == 0x80323958 || dut->dbg_pc == 0x8032395C ||
                dut->dbg_pc == 0x80328E10 || dut->dbg_pc == 0x80328E58) {
                if (dut->dbg_pc == 0x80323924) gx_loop_hits++;
                if (gx_loop_hits <= 3) {
                    auto* r = dut->rootp;
                    printf("[GX_YSCALE hit=%llu insns=%llu] PC=0x%08X insn=0x%08X r3=0x%08X r4=0x%08X f0=%016llX(f32=%08X) f1=%016llX(f32=%08X) f30=%016llX(f32=%08X)\n",
                           (unsigned long long)gx_loop_hits, (unsigned long long)insns,
                           dut->dbg_pc, dut->dbg_insn, dut->dbg_r3, dut->dbg_r4,
                           (unsigned long long)r->gamecube_top__DOT__u_gekko__DOT__u_fpu_ps__DOT__fpr_ps0[0],
                           r->gamecube_top__DOT__u_gekko__DOT__u_fpu_ps__DOT__fpr_ps0_f32[0],
                           (unsigned long long)r->gamecube_top__DOT__u_gekko__DOT__u_fpu_ps__DOT__fpr_ps0[1],
                           r->gamecube_top__DOT__u_gekko__DOT__u_fpu_ps__DOT__fpr_ps0_f32[1],
                           (unsigned long long)r->gamecube_top__DOT__u_gekko__DOT__u_fpu_ps__DOT__fpr_ps0[30],
                           r->gamecube_top__DOT__u_gekko__DOT__u_fpu_ps__DOT__fpr_ps0_f32[30]);
                }
                if (gx_loop_hits >= 500) {
                    printf("[FAIL_LOOP] Infinite loop at 0x80323924 (hits=%llu, insns=%llu, cyc=%llu)\n",
                           (unsigned long long)gx_loop_hits, (unsigned long long)insns, (unsigned long long)cyc);
                    stalled = true;
                    break;
                }
            }
            if (0) {
                printf("[RETIRE %llu] cyc=%llu PC=0x%08X insn=0x%08X r3=0x%08X r4=0x%08X r5=0x%08X\n",
                       (unsigned long long)insns, (unsigned long long)cyc, dut->dbg_pc, dut->dbg_insn,
                       dut->dbg_r3, dut->dbg_r4, dut->dbg_r5);
            }
        } else {
            stall_cycs++;
            if (stall_cycs == 150000) {
                printf("[STALL] cyc=%llu PC=0x%08X insn=0x%08X insns=%llu r3=0x%08X r4=0x%08X r5=0x%08X halted=%u\n",
                       (unsigned long long)cyc, dut->dbg_pc, dut->dbg_insn, (unsigned long long)insns,
                       dut->dbg_r3, dut->dbg_r4, dut->dbg_r5, dut->dbg_halted);
                printf("  HP0 AXI: ar=%u/%u@0x%08X(len=%u) aw=%u/%u@0x%08X(len=%u) w=%u/%u r=%u/%u b=%u/%u\n",
                       dut->m_axi_arvalid, dut->m_axi_arready, dut->m_axi_araddr, dut->m_axi_arlen,
                       dut->m_axi_awvalid, dut->m_axi_awready, dut->m_axi_awaddr, dut->m_axi_awlen,
                       dut->m_axi_wvalid, dut->m_axi_wready,
                       dut->m_axi_rvalid, dut->m_axi_rready,
                       dut->m_axi_bvalid, dut->m_axi_bready);
                printf("  proto_err: hp0=%llu hp2=%llu hp3=%llu\n",
                       (unsigned long long)hp0.proto_errors, (unsigned long long)hp2.proto_errors, (unsigned long long)hp3.proto_errors);
                auto* r = dut->rootp;
                printf("  CPU pipe: if_v=%u(pc=0x%08X) skid=%u(pc=0x%08X) id_v=%u(pc=0x%08X) ex_v=%u(pc=0x%08X) mem_pc=0x%08X wb_v=%u(pc=0x%08X)\n",
                       r->gamecube_top__DOT__u_gekko__DOT__if_v, r->gamecube_top__DOT__u_gekko__DOT__if_pc,
                       r->gamecube_top__DOT__u_gekko__DOT__if_skid_v, r->gamecube_top__DOT__u_gekko__DOT__if_skid_pc,
                       r->gamecube_top__DOT__u_gekko__DOT__id_v, r->gamecube_top__DOT__u_gekko__DOT__id_pc,
                       r->gamecube_top__DOT__u_gekko__DOT__ex_v, r->gamecube_top__DOT__u_gekko__DOT__ex_pc,
                       r->gamecube_top__DOT__u_gekko__DOT__mem_pc,
                       r->gamecube_top__DOT__u_gekko__DOT__wb_v, r->gamecube_top__DOT__u_gekko__DOT__wb_pc);
                printf("  CPU stalls: mem_stall=%u ex_stall=%u id_stall=%u fpu_busy=%u ic_miss_req=%u(pc=0x%08X) ic_miss_flushed=%u\n",
                       r->gamecube_top__DOT__u_gekko__DOT__mem_stall, r->gamecube_top__DOT__u_gekko__DOT__ex_stall,
                       r->gamecube_top__DOT__u_gekko__DOT__id_stall, r->gamecube_top__DOT__u_gekko__DOT__fpu_busy_eff,
                       r->gamecube_top__DOT__u_gekko__DOT__ic_miss_req, r->gamecube_top__DOT__u_gekko__DOT__ic_miss_pc,
                       r->gamecube_top__DOT__u_gekko__DOT__ic_miss_flushed);
                printf("  CPU mm/wb: mm_st=%u mm_beat=%u mm_dc_bus_req=%u(we=%u,burst=%u,addr=0x%08X) wb_buf_cnt=%u wb_drain_widx=%u bus_req=%u(we=%u)\n",
                       r->gamecube_top__DOT__u_gekko__DOT__mm_st, r->gamecube_top__DOT__u_gekko__DOT__mm_beat,
                       r->gamecube_top__DOT__u_gekko__DOT__mm_dc_bus_req, r->gamecube_top__DOT__u_gekko__DOT__mm_dc_bus_we,
                       r->gamecube_top__DOT__u_gekko__DOT__mm_dc_bus_burst, r->gamecube_top__DOT__u_gekko__DOT__mm_dc_bus_addr,
                       r->gamecube_top__DOT__u_gekko__DOT__wb_buf_cnt, r->gamecube_top__DOT__u_gekko__DOT__wb_drain_widx,
                       r->gamecube_top__DOT__u_gekko__DOT__bus_req, r->gamecube_top__DOT__u_gekko__DOT__bus_we);
                printf("  L2: cpu_req=%u pw_cnt=%u pw_mi_active=%u pw_all_drained=%u mi_req=%u(we=%u,burst=%u,addr=0x%08X) l2_cpu_ready=%u wr_posted_busy=%u\n",
                       r->gamecube_top__DOT__l2_cpu_req,
                       r->gamecube_top__DOT__u_l2_cache__DOT__pw_cnt,
                       r->gamecube_top__DOT__u_l2_cache__DOT__pw_mi_active,
                       r->gamecube_top__DOT__u_l2_cache__DOT__pw_all_drained,
                       r->gamecube_top__DOT__u_l2_cache__DOT__mi_req,
                       r->gamecube_top__DOT__u_l2_cache__DOT__mi_we,
                       r->gamecube_top__DOT__u_l2_cache__DOT__mi_burst,
                       r->gamecube_top__DOT__u_l2_cache__DOT__mi_addr,
                       r->gamecube_top__DOT__u_l2_cache__DOT__cpu_ready,
                       r->gamecube_top__DOT__u_l2_cache__DOT__wr_posted_busy);
                printf("  MI HP0: cpu_st=%u cpu_b_cnt=%u cpu_wr_cam_v=0x%02X cpu_raw_hazard=%u cpu_ready=%u\n",
                       r->gamecube_top__DOT__u_mi__DOT__cpu_st,
                       r->gamecube_top__DOT__u_mi__DOT__cpu_b_cnt,
                       r->gamecube_top__DOT__u_mi__DOT__cpu_wr_cam_v,
                       r->gamecube_top__DOT__u_mi__DOT__cpu_raw_hazard,
                       r->gamecube_top__DOT__u_mi__DOT__cpu_ready);
                stalled = true;
                break;
            }
        }
        if ((cyc % 2000000ULL) == 0) {
            printf("[PROG] cyc=%llu PC=0x%08X insns=%llu CPI=%.2f DI_rds=%llu gx_loop=%llu\n",
                   (unsigned long long)cyc, dut->dbg_pc, (unsigned long long)insns,
                   insns ? double(cyc) / double(insns) : 0.0, (unsigned long long)di_rds, (unsigned long long)gx_loop_hits);
        }
        if (insns >= target_insns) {
            printf("[PASS] Reached %llu insns in %llu cyc (CPI=%.2f) PC=0x%08X DI_rds=%llu gx_loop=%llu proto_err=%llu\n",
                   (unsigned long long)insns, (unsigned long long)cyc, double(cyc) / double(insns), dut->dbg_pc,
                   (unsigned long long)di_rds, (unsigned long long)gx_loop_hits,
                   (unsigned long long)(hp0.proto_errors + hp2.proto_errors + hp3.proto_errors));
            break;
        }
    }

    delete dut;
    return stalled ? 1 : 0;
}
