// sim/tb_phase21_ww_full.cpp — Full-System Wind Waker ISO + DSP + Audio + XFB Verilator Harness
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "Vgamecube_top.h"
#include "Vgamecube_top___024root.h"
#include "verilated.h"
#include "common/axi4_ddr4_model.hpp"

static constexpr uint32_t GC_MEM1_SIZE = 24u * 1024u * 1024u;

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

    // Copy disc header 0x00..0x20
    memcpy(mem.mem.data(), probe, 0x20);

    // Load FST & BI2
    uint32_t fst_pa = (GC_MEM1_SIZE - ((fst_max + 0xFFu) & ~0xFFu)) & ~0x1Fu;
    if (fst_size > 0 && fst_pa + fst_size <= GC_MEM1_SIZE) {
        fseek(iso_f, fst_off, SEEK_SET);
        (void)fread(mem.mem.data() + fst_pa, 1, fst_size, iso_f);
    }
    uint32_t bi2_pa = (fst_pa - 0x2000u) & ~0x1Fu;
    fseek(iso_f, 0x0440, SEEK_SET);
    (void)fread(mem.mem.data() + bi2_pa, 1, 0x2000, iso_f);

    // Load DOL header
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

    // Authentic GameCube OS low-memory boot globals (matching ag_gc_host.c)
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
    printf("[WW_FULL] Loaded ISO: DOL@0x%08X entry=0x%08X FST@0x%08X (%u B) BI2@0x%08X\n",
           dol_off, entry_out, 0x80000000u | fst_pa, fst_size, 0x80000000u | bi2_pa);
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

static uint32_t check_xfb_nonblack(const Axi4MemBacking& mem, uint32_t tfbl, uint32_t& max_y_out, uint64_t& sum_y_out) {
    uint32_t pa = tfbl & 0x01FFFFE0u;
    if (pa + 640u * 480u * 2u > GC_MEM1_SIZE) { max_y_out = 0; sum_y_out = 0; return 0; }
    uint32_t nonblack = 0;
    uint32_t max_y = 0;
    uint64_t sum_y = 0;
    // Sample every 4th pixel for speed (YUY2: even bytes are Y0, Y1)
    for (uint32_t i = 0; i < 640u * 480u * 2u; i += 8) {
        uint8_t y0 = mem.mem[pa + i];
        uint8_t y1 = mem.mem[pa + i + 2];
        if (y0 > 24 || y1 > 24) nonblack++;
        if (y0 > max_y) max_y = y0;
        if (y1 > max_y) max_y = y1;
        sum_y += y0 + y1;
    }
    max_y_out = max_y;
    sum_y_out = sum_y;
    return nonblack;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    const char* iso_path  = (argc > 1) ? argv[1] : "/tmp/gc-media/windwaker_usa.iso";
    uint64_t max_cycs     = (argc > 2) ? strtoull(argv[2], nullptr, 0) : 120000000ULL;
    const char* irom_path = "/tmp/gc-media/dsp_rom.bin";
    const char* drom_path = "/tmp/gc-media/dsp_coef.bin";
    const char* font_path = "/tmp/gc-media/font_western.bin";

    FILE* iso_f = fopen(iso_path, "rb");
    if (!iso_f) { perror(iso_path); return 2; }

    Axi4MemBacking mem;
    Axi4Ddr4Port hp0("HP0_CPU", mem, 8);
    Axi4Ddr4Port hp2("HP2_GX",  mem, 8);
    Axi4Ddr4Port hp3("HP3_DMA", mem, 8);

    uint32_t entry_pc = 0x80003140u;
    if (!load_iso(iso_f, mem, entry_pc)) return 2;

    Vgamecube_top* dut = new Vgamecube_top;
    dut->clk = 0; dut->rst_n = 0; dut->cpu_enable = 0; dut->axi_quiesce = 0;
    dut->boot_pc = entry_pc;
    dut->rom_load_we = 0; dut->rom_load_is_drom = 0; dut->rom_load_addr = 0; dut->rom_load_data = 0;
    dut->font_load_we = 0; dut->font_load_addr = 0; dut->font_load_data = 0;
    dut->di_host_read_done = 0;
    dut->pad0_connected = 1; dut->pad0_buttons = 0;
    dut->pad0_stick_x = 0x80; dut->pad0_stick_y = 0x80;
    dut->pad0_cstick_x = 0x80; dut->pad0_cstick_y = 0x80;
    dut->pad0_trig_l = 0; dut->pad0_trig_r = 0;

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

    // Preload DSP IROM, DSP DROM, EXI Font (matching ag_gc_host.c)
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
            step();
        }
        dut->rom_load_we = 0;
        step();
        printf("[WW_FULL] Loaded %zu bytes from %s (drom=%d)\n", n, path, is_drom ? 1 : 0);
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
                step();
            }
            dut->font_load_we = 0;
            step();
            printf("[WW_FULL] Loaded %zu bytes from %s\n", n, font_path);
        }
    }

    dut->cpu_enable = 1;

    uint64_t cyc = 0, insns = 0, di_rds = 0, aud_cnt = 0, aud_nz = 0;
    uint32_t aud_peak = 0;
    bool prev_di_req = false;
    bool dsp_left_rom = false;
    uint32_t vi_frames = 0;
    bool prev_vfd = false;
    struct TraceEnt { uint64_t cyc, insns; uint32_t pc, insn, r3, r4, r5; };
    TraceEnt ring[256] = {};
    uint32_t ring_idx = 0;

    while (cyc < max_cycs) {
        dut->di_host_read_done = 0;
        if (dut->di_host_read_req && !prev_di_req) {
            uint64_t disc_off = uint64_t(dut->di_host_disc_off_words) << 2;
            uint32_t dst_pa   = dut->di_host_mem_addr & 0x01FFFFFFu;
            uint32_t len      = dut->di_host_length;
            if (len > 0 && dst_pa + len <= GC_MEM1_SIZE) {
                fseeko(iso_f, off_t(disc_off), SEEK_SET);
                size_t got = fread(mem.mem.data() + dst_pa, 1, len, iso_f);
                if (got < len) memset(mem.mem.data() + dst_pa + got, 0, len - got);
            }
            di_rds++;
            if (di_rds <= 45 || (di_rds % 20) == 0) {
                printf("[DI #%llu cyc=%llu insns=%llu] disc=0x%08llX dst=0x%08X len=0x%X\n",
                       (unsigned long long)di_rds, (unsigned long long)cyc, (unsigned long long)insns,
                       (unsigned long long)disc_off, dst_pa, len);
            }
            dut->di_host_read_done = 1;
        }
        prev_di_req = dut->di_host_read_req;

        step();
        cyc++;

        if (dut->dbg_retired) {
            insns++;
            ring[ring_idx & 255] = {cyc, insns, dut->dbg_pc, dut->dbg_insn, dut->dbg_r3, dut->dbg_r4, dut->dbg_r5};
            ring_idx++;
            if (di_rds >= 1 && dut->dbg_pc >= 0x00003100u && (dut->dbg_pc < 0x80000000u || dut->dbg_pc >= 0x81800000u)) {
                printf("[BAD_PC cyc=%llu insns=%llu DI=%llu] PC=0x%08X insn=0x%08X\n",
                       (unsigned long long)cyc, (unsigned long long)insns, (unsigned long long)di_rds,
                       dut->dbg_pc, dut->dbg_insn);
                auto* r = dut->rootp;
                printf("  LR=0x%08X CTR=0x%08X MSR=0x%08X SRR0=0x%08X SRR1=0x%08X r1=0x%08X\n",
                       r->gamecube_top__DOT__u_gekko__DOT__lr,
                       r->gamecube_top__DOT__u_gekko__DOT__ctr,
                       r->gamecube_top__DOT__u_gekko__DOT__msr,
                       r->gamecube_top__DOT__u_gekko__DOT__srr0,
                       r->gamecube_top__DOT__u_gekko__DOT__srr1,
                       r->gamecube_top__DOT__u_gekko__DOT__gpr[1]);
                printf("  --- Last 64 retired instructions ---\n");
                uint32_t start = (ring_idx > 140) ? (ring_idx - 140) : 0;
                for (uint32_t k = start; k < ring_idx; k++) {
                    auto& e = ring[k & 255];
                    printf("  [%llu] cyc=%llu PC=0x%08X insn=0x%08X r3=0x%08X r4=0x%08X r5=0x%08X\n",
                           (unsigned long long)e.insns, (unsigned long long)e.cyc, e.pc, e.insn, e.r3, e.r4, e.r5);
                }
                break;
            }
            if (dut->dbg_pc == 0x80006950) {
                uint32_t pa = dut->dbg_r3 & 0x01FFFFFFu;
                char buf[129] = {0};
                for (int k = 0; k < 128; k++) {
                    uint8_t ch = (pa + k < GC_MEM1_SIZE) ? mem.mem[pa + k] : 0;
                    if (!ch) break;
                    buf[k] = (ch >= 32 && ch < 127) ? char(ch) : ' ';
                }
                printf("[OSReport cyc=%llu insns=%llu] %s\n", (unsigned long long)cyc, (unsigned long long)insns, buf);
            }
        }
        if (dut->audio_valid) {
            aud_cnt++;
            int32_t al = int16_t(dut->audio_l);
            int32_t ar = int16_t(dut->audio_r);
            uint32_t p = uint32_t(al < 0 ? -al : al);
            uint32_t q = uint32_t(ar < 0 ? -ar : ar);
            if (p > aud_peak) aud_peak = p;
            if (q > aud_peak) aud_peak = q;
            if (al != 0 || ar != 0) aud_nz++;
        }
        if (!dsp_left_rom && dut->dbg_dsp_pc < 0x8000 && dut->dbg_dsp_insns > 10) {
            dsp_left_rom = true;
            printf("[DSP_BOOTED cyc=%llu insns=%llu] DSP_PC=0x%04X dsp_insns=%u\n",
                   (unsigned long long)cyc, (unsigned long long)insns, dut->dbg_dsp_pc, dut->dbg_dsp_insns);
        }
        if (dut->vid_frame_done && !prev_vfd) vi_frames++;
        prev_vfd = dut->vid_frame_done;

        if ((cyc % 10000000ULL) == 0) {
            uint32_t max_y = 0, nb = 0;
            uint64_t sum_y = 0;
            if (dut->vi_xfb_en) nb = check_xfb_nonblack(mem, dut->vi_xfb_tfbl, max_y, sum_y);
            uint32_t pe_fin = (dut->dbg_pe_stat >> 16) & 0xFFFFu;
            printf("[PROG cyc=%lluM] PC=0x%08X insns=%llu CPI=%.2f DI=%llu DSP_PC=0x%04X(ins=%u) AUD=%llu(nz=%llu,pk=%u) PE_FIN=%u TRI=%u VI_en=%u(tfbl=0x%07X,nb=%u,maxY=%u) err=%llu\n",
                   (unsigned long long)(cyc / 1000000ULL), dut->dbg_pc, (unsigned long long)insns,
                   insns ? double(cyc) / double(insns) : 0.0,
                   (unsigned long long)di_rds, dut->dbg_dsp_pc, dut->dbg_dsp_insns,
                   (unsigned long long)aud_cnt, (unsigned long long)aud_nz, aud_peak,
                   pe_fin, dut->dbg_gx_tri_cnt, dut->vi_xfb_en, dut->vi_xfb_tfbl, nb, max_y,
                   (unsigned long long)(hp0.proto_errors + hp2.proto_errors + hp3.proto_errors));
            fflush(stdout);
        }
    }

    uint32_t max_y = 0, nb = 0;
    uint64_t sum_y = 0;
    if (dut->vi_xfb_en) nb = check_xfb_nonblack(mem, dut->vi_xfb_tfbl, max_y, sum_y);
    uint32_t pe_fin = (dut->dbg_pe_stat >> 16) & 0xFFFFu;
    printf("[FINAL cyc=%llu] PC=0x%08X insns=%llu CPI=%.2f DI=%llu DSP_PC=0x%04X(left_rom=%d,ins=%u) AUD=%llu(nz=%llu,pk=%u) PE_FIN=%u TRI=%u VI_en=%u(tfbl=0x%07X,nb=%u,maxY=%u) err=%llu\n",
           (unsigned long long)cyc, dut->dbg_pc, (unsigned long long)insns,
           insns ? double(cyc) / double(insns) : 0.0,
           (unsigned long long)di_rds, dut->dbg_dsp_pc, dsp_left_rom ? 1 : 0, dut->dbg_dsp_insns,
           (unsigned long long)aud_cnt, (unsigned long long)aud_nz, aud_peak,
           pe_fin, dut->dbg_gx_tri_cnt, dut->vi_xfb_en, dut->vi_xfb_tfbl, nb, max_y,
           (unsigned long long)(hp0.proto_errors + hp2.proto_errors + hp3.proto_errors));
    fclose(iso_f);
    delete dut;
    return 0;
}
