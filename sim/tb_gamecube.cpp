// tb_gamecube.cpp — Verilator Shift-Left Verification Harness for GameCube_KriSTer (100% PL)
// Modes:
//   1) Default Regression: <isa_test.bin> <gc_3d_demo.bin> <frame.ppm> [sprintB.bin sprintB.ppm]
//   2) --hwtest <test.dol> [--max-cycles N]        : Runs official GameCube hw-test DOL (NGCT @ 0x80002000)
//   3) --dol    <app.dol>  [--out-ppm f.ppm] [--max-cycles N] [--frames K]
//   4) --iso    <game.iso> [--out-ppm f.ppm] [--max-cycles N] [--frames K] (Real GameCube ISO + live DI DMA!)
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>
#include <algorithm>
#include <unordered_map>

#include "verilated.h"
#include "Vgamecube_top.h"

static constexpr uint32_t DDR_MEM1_BASE = 0x40000000u;
static constexpr uint32_t MEM1_SIZE     = 24u * 1024u * 1024u; // 24 MB GameCube MEM1
static constexpr uint32_t DDR_ARAM_BASE  = 0x42000000u;
static constexpr uint32_t ARAM_SIZE      = 16u * 1024u * 1024u; // 16 MB GameCube ARAM
static constexpr uint32_t DDR_MCARD_BASE = 0x43000000u;
static constexpr uint32_t MCARD_SIZE     = 2u * 1024u * 1024u;  // 2 MB EXI Slot A MemCard

// -----------------------------------------------------------------------------
// Byte-Invariant 64-bit AXI4 Slave Model for 24 MB MEM1 (HP0) + 16 MB ARAM (HP1)
// -----------------------------------------------------------------------------
struct AxiPortState {
    bool     ar_pending = false;
    uint32_t ar_addr    = 0;
    bool     aw_pending = false;
    uint32_t aw_addr    = 0;
    bool     w_pending  = false;
    uint64_t w_data     = 0;
    uint8_t  w_strb     = 0;
    bool     b_pending  = false;
};
struct Axi4Mem1Model {
    std::vector<uint8_t> mem;
    std::vector<uint8_t> aram;
    std::vector<uint8_t> mcard;
    AxiPortState p_cpu, p_gx, p_dma;
    uint64_t reads      = 0;
    uint64_t writes     = 0;

    Axi4Mem1Model() : mem(MEM1_SIZE, 0), aram(ARAM_SIZE, 0), mcard(MCARD_SIZE, 0xFF) {}

    bool load_bin(const std::string& path, uint32_t offset = 0) {
        std::ifstream f(path, std::ios::binary | std::ios::ate);
        if (!f.good()) return false;
        std::streamsize sz = f.tellg();
        f.seekg(0, std::ios::beg);
        if (offset + sz > (std::streamsize)mem.size()) return false;
        f.read(reinterpret_cast<char*>(mem.data() + offset), sz);
        return true;
    }

    inline uint32_t rd_be32(uint32_t pa) const {
        if (pa + 4 > MEM1_SIZE) return 0;
        return ((uint32_t)mem[pa] << 24) | ((uint32_t)mem[pa+1] << 16) |
               ((uint32_t)mem[pa+2] << 8) | (uint32_t)mem[pa+3];
    }

    inline void wr_be32(uint32_t pa, uint32_t v) {
        if (pa + 4 > MEM1_SIZE) return;
        mem[pa]   = (v >> 24) & 0xFF;
        mem[pa+1] = (v >> 16) & 0xFF;
        mem[pa+2] = (v >> 8)  & 0xFF;
        mem[pa+3] = v & 0xFF;
    }

    inline void wr_be16(uint32_t pa, uint16_t v) {
        if (pa + 2 > MEM1_SIZE) return;
        mem[pa]   = (v >> 8) & 0xFF;
        mem[pa+1] = v & 0xFF;
    }

    uint64_t read64(uint32_t axi_addr) {
        reads++;
        uint64_t v = 0;
        if (axi_addr >= DDR_MCARD_BASE && axi_addr < DDR_MCARD_BASE + MCARD_SIZE) {
            uint32_t off = (axi_addr - DDR_MCARD_BASE) & ~7u;
            for (int i = 0; i < 8; ++i)
                if (off + i < MCARD_SIZE) v |= (uint64_t)mcard[off + i] << (i * 8);
            return v;
        }
        if (axi_addr >= DDR_ARAM_BASE && axi_addr < DDR_ARAM_BASE + ARAM_SIZE) {
            uint32_t off = (axi_addr - DDR_ARAM_BASE) & ~7u;
            for (int i = 0; i < 8; ++i)
                if (off + i < ARAM_SIZE) v |= (uint64_t)aram[off + i] << (i * 8);
            return v;
        }
        uint32_t off = (axi_addr >= DDR_MEM1_BASE) ? (axi_addr - DDR_MEM1_BASE) : axi_addr;
        off &= ~7u;
        if (off >= MEM1_SIZE) off %= MEM1_SIZE;
        for (int i = 0; i < 8; ++i)
            if (off + i < MEM1_SIZE) v |= (uint64_t)mem[off + i] << (i * 8);
        return v;
    }

    void write64(uint32_t axi_addr, uint64_t data, uint8_t strb) {
        writes++;
        if (axi_addr >= DDR_ARAM_BASE && axi_addr < DDR_ARAM_BASE + ARAM_SIZE) {
            uint32_t off = (axi_addr - DDR_ARAM_BASE) & ~7u;
            for (int i = 0; i < 8; ++i)
                if ((strb & (1u << i)) && (off + i < ARAM_SIZE))
                    aram[off + i] = (data >> (i * 8)) & 0xFF;
            return;
        }
        uint32_t off = (axi_addr >= DDR_MEM1_BASE) ? (axi_addr - DDR_MEM1_BASE) : axi_addr;
        off &= ~7u;
        if (off >= MEM1_SIZE) off %= MEM1_SIZE;
        for (int i = 0; i < 8; ++i)
            if ((strb & (1u << i)) && (off + i < MEM1_SIZE))
                mem[off + i] = (data >> (i * 8)) & 0xFF;
    }

    void drive_outputs(Vgamecube_top* dut) {
        auto drv = [&](AxiPortState& p, uint8_t& arready, uint8_t& rvalid, uint8_t& rid, uint8_t& rresp, uint8_t& rlast, uint64_t& rdata,
                       uint8_t& awready, uint8_t& wready, uint8_t& bvalid, uint8_t& bid, uint8_t& bresp) {
            arready = p.ar_pending ? 0 : 1;
            rvalid  = p.ar_pending ? 1 : 0;
            rid = 0; rresp = 0; rlast = 1;
            rdata   = p.ar_pending ? read64(p.ar_addr) : 0;
            awready = p.aw_pending ? 0 : 1;
            wready  = p.w_pending  ? 0 : 1;
            bvalid  = p.b_pending  ? 1 : 0;
            bid = 0; bresp = 0;
        };
        drv(p_cpu, dut->m_axi_arready, dut->m_axi_rvalid, dut->m_axi_rid, dut->m_axi_rresp, dut->m_axi_rlast, dut->m_axi_rdata,
            dut->m_axi_awready, dut->m_axi_wready, dut->m_axi_bvalid, dut->m_axi_bid, dut->m_axi_bresp);
        drv(p_gx,  dut->m_axi_gx_arready, dut->m_axi_gx_rvalid, dut->m_axi_gx_rid, dut->m_axi_gx_rresp, dut->m_axi_gx_rlast, dut->m_axi_gx_rdata,
            dut->m_axi_gx_awready, dut->m_axi_gx_wready, dut->m_axi_gx_bvalid, dut->m_axi_gx_bid, dut->m_axi_gx_bresp);
        drv(p_dma, dut->m_axi_dma_arready, dut->m_axi_dma_rvalid, dut->m_axi_dma_rid, dut->m_axi_dma_rresp, dut->m_axi_dma_rlast, dut->m_axi_dma_rdata,
            dut->m_axi_dma_awready, dut->m_axi_dma_wready, dut->m_axi_dma_bvalid, dut->m_axi_dma_bid, dut->m_axi_dma_bresp);
    }

    void sample_on_posedge(Vgamecube_top* dut) {
        auto smp = [&](AxiPortState& p, uint8_t rready, uint8_t arvalid, uint32_t araddr,
                       uint8_t bready, uint8_t awvalid, uint32_t awaddr, uint8_t wvalid, uint64_t wdata, uint8_t wstrb) {
            bool do_r_fin = p.ar_pending && rready;
            bool do_ar    = (!p.ar_pending) && arvalid;
            if (do_r_fin) p.ar_pending = false;
            if (do_ar) { p.ar_pending = true; p.ar_addr = araddr; }
            if (p.b_pending && bready) p.b_pending = false;
            if (!p.aw_pending && awvalid) { p.aw_pending = true; p.aw_addr = awaddr; }
            if (!p.w_pending  && wvalid)  { p.w_pending  = true; p.w_data  = wdata; p.w_strb = wstrb; }
            if (p.aw_pending && p.w_pending && !p.b_pending) {
                write64(p.aw_addr, p.w_data, p.w_strb);
                p.aw_pending = false; p.w_pending = false; p.b_pending = true;
            }
        };
        smp(p_cpu, dut->m_axi_rready, dut->m_axi_arvalid, dut->m_axi_araddr,
            dut->m_axi_bready, dut->m_axi_awvalid, dut->m_axi_awaddr, dut->m_axi_wvalid, dut->m_axi_wdata, dut->m_axi_wstrb);
        smp(p_gx,  dut->m_axi_gx_rready, dut->m_axi_gx_arvalid, dut->m_axi_gx_araddr,
            dut->m_axi_gx_bready, dut->m_axi_gx_awvalid, dut->m_axi_gx_awaddr, dut->m_axi_gx_wvalid, dut->m_axi_gx_wdata, dut->m_axi_gx_wstrb);
        smp(p_dma, dut->m_axi_dma_rready, dut->m_axi_dma_arvalid, dut->m_axi_dma_araddr,
            dut->m_axi_dma_bready, dut->m_axi_dma_awvalid, dut->m_axi_dma_awaddr, dut->m_axi_dma_wvalid, dut->m_axi_dma_wdata, dut->m_axi_dma_wstrb);
    }
};

// -----------------------------------------------------------------------------
// Dumb DI ISO Host Block-Storage Bridge (ZERO emulation — pure disk sector DMA!)
// -----------------------------------------------------------------------------
struct DiIsoHostBridge {
    std::ifstream iso;
    uint64_t iso_size = 0;
    uint64_t dma_reads = 0;
    uint64_t dma_bytes = 0;
    bool     prev_req  = false;

    bool open(const std::string& path) {
        iso.open(path, std::ios::binary | std::ios::ate);
        if (!iso.good()) return false;
        iso_size = (uint64_t)iso.tellg();
        iso.seekg(0, std::ios::beg);
        return true;
    }

    bool read_at(uint64_t off, uint8_t* dst, size_t len) {
        if (!iso.good() || off >= iso_size) return false;
        size_t avail = (size_t)std::min<uint64_t>(len, iso_size - off);
        iso.seekg((std::streamoff)off, std::ios::beg);
        iso.read(reinterpret_cast<char*>(dst), avail);
        if (avail < len) std::memset(dst + avail, 0, len - avail);
        return true;
    }

    void tick(Vgamecube_top* dut, Axi4Mem1Model& mem) {
        dut->di_host_read_done = 0;
        if (dut->di_host_read_req && !prev_req) {
            uint64_t disc_off = (uint64_t)dut->di_host_disc_off_words << 2;
            uint32_t mem_pa   = dut->di_host_mem_addr & 0x01FF'FFE0u;
            uint32_t len      = dut->di_host_length;
            if (len > 0 && mem_pa + len <= MEM1_SIZE && iso.is_open()) {
                read_at(disc_off, mem.mem.data() + mem_pa, len);
                dma_reads++;
                dma_bytes += len;
                if (dma_reads <= 20 || (dma_reads % 25) == 0) {
                    printf("  [DI-DMA #%llu] disc=0x%08llX -> MEM1=0x%08X len=%u bytes\n",
                           (unsigned long long)dma_reads, (unsigned long long)disc_off, mem_pa, len);
                }
            }
            dut->di_host_read_done = 1;
        }
        prev_req = (dut->di_host_read_req != 0);
    }
};

static inline void step_cycle(Vgamecube_top* dut, Axi4Mem1Model& mem, DiIsoHostBridge* di = nullptr) {
    if (di) di->tick(dut, mem);
    mem.drive_outputs(dut);
    dut->clk = 0;
    dut->eval();
    mem.sample_on_posedge(dut);
    dut->clk = 1;
    dut->eval();
}

static uint32_t rd_be32_buf(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

// Parse standard GameCube DOL binary from raw buffer into MEM1; returns entry PC and arena_lo
static bool load_dol_buffer(const uint8_t* buf, size_t sz, Axi4Mem1Model& mem,
                            uint32_t& entry_pc, uint32_t& max_end_pa) {
    if (sz < 0x100) return false;
    max_end_pa = 0x00004000u;
    // CRITICAL GameCube DOL spec: Zero BSS FIRST (it straddles .sdata/.sdata2!), THEN load sections on top!
    uint32_t bss_va  = rd_be32_buf(buf + 0xD8);
    uint32_t bss_len = rd_be32_buf(buf + 0xDC);
    if (bss_len > 0) {
        uint32_t bss_pa = bss_va & 0x01FFFFFFu;
        if (bss_pa + bss_len <= MEM1_SIZE) {
            std::memset(mem.mem.data() + bss_pa, 0, bss_len);
            if (bss_pa + bss_len > max_end_pa) max_end_pa = bss_pa + bss_len;
        }
    }
    // 7 text sections (0..6) + 11 data sections (7..17)
    for (int i = 0; i < 18; ++i) {
        uint32_t foff  = rd_be32_buf(buf + 0x00 + i * 4);
        uint32_t vaddr = rd_be32_buf(buf + 0x48 + i * 4);
        uint32_t slen  = rd_be32_buf(buf + 0x90 + i * 4);
        if (slen == 0) continue;
        uint32_t pa = vaddr & 0x01FFFFFFu;
        if (foff + slen > sz || pa + slen > MEM1_SIZE) {
            fprintf(stderr, "WARN: DOL sec %d out of bounds (foff=0x%X pa=0x%X len=0x%X)\n", i, foff, pa, slen);
            continue;
        }
        std::memcpy(mem.mem.data() + pa, buf + foff, slen);
        if (pa + slen > max_end_pa) max_end_pa = pa + slen;
    }
    entry_pc = rd_be32_buf(buf + 0xE0);
    max_end_pa = (max_end_pa + 0x1Fu) & ~0x1Fu;
    return true;
}

static void init_os_lowmem(Axi4Mem1Model& mem, uint32_t arena_lo_pa, uint32_t arena_hi_pa,
                           uint32_t fst_pa, uint32_t fst_sz, uint32_t bi2_pa) {
    // Standard Nintendo GameCube Dolphin OS Low-Memory Boot Globals (0x8000_0000..0x8000_30FF)
    mem.wr_be32(0x0020, 0x0D15EA5Eu);            // Boot magic
    mem.wr_be32(0x0024, 0x00000001u);            // Version
    mem.wr_be32(0x0028, MEM1_SIZE);              // Physical MEM1 size = 24 MB
    mem.wr_be32(0x002C, 0x00000001u);            // Console type = Retail HW1
    (void)arena_lo_pa;
    mem.wr_be32(0x0030, 0x00000000u);               // ArenaLo = 0 (authentic IPL: OSInit places above stack!)
    mem.wr_be32(0x0034, 0x80000000u | arena_hi_pa); // ArenaHi
    mem.wr_be32(0x0038, fst_pa ? (0x80000000u | fst_pa) : 0u); // FST Location
    mem.wr_be32(0x003C, fst_sz);                 // FST Max Length
    mem.wr_be32(0x00CC, 0x00000000u);            // VI TV Mode = NTSC (0)
    mem.wr_be32(0x00D0, 0x01000000u);            // ARAM size = 16 MB
    mem.wr_be32(0x00EC, 0x81800000u);            // Devkit boot / total RAM end
    mem.wr_be32(0x00F0, MEM1_SIZE);              // Simulated Memory Size = 24 MB
    mem.wr_be32(0x00F4, bi2_pa ? (0x80000000u | bi2_pa) : 0u); // DVD BI2 pointer
    mem.wr_be32(0x00F8, 162000000u);             // Bus Clock = 162 MHz
    mem.wr_be32(0x00FC, 486000000u);             // CPU Clock = 486 MHz
    mem.wr_be32(0x30D8, 0x00000000u);            // OSResetCode
    mem.wr_be16(0x30E6, 0x0000u);                // Progressive/EURGB60 flags
    // Default exception vectors: put `rfi` (0x4C000064) at standard vectors until OS installs handlers
    for (uint32_t v = 0x100; v <= 0x1700; v += 0x100) {
        if (mem.rd_be32(v) == 0) mem.wr_be32(v, 0x4C000064u);
    }
}

static void save_ppm(const std::string& path, const std::vector<uint8_t>& fb) {
    std::ofstream ppm(path, std::ios::binary);
    ppm << "P6\n640 480\n255\n";
    ppm.write(reinterpret_cast<const char*>(fb.data()), fb.size());
}

static void init_dut_defaults(Vgamecube_top& dut, uint32_t boot_pc = 0) {
    dut.clk = 0; dut.rst_n = 0; dut.cpu_enable = 0; dut.boot_pc = boot_pc;
    dut.pad0_connected = 1; dut.pad0_buttons = 0;
    dut.pad0_stick_x = 128; dut.pad0_stick_y = 128;
    dut.pad0_cstick_x = 128; dut.pad0_cstick_y = 128;
    dut.pad0_trig_l = 0; dut.pad0_trig_r = 0;
    dut.di_host_read_done = 0;
    dut.rom_load_we = 0; dut.rom_load_is_drom = 0; dut.rom_load_addr = 0; dut.rom_load_data = 0;
    dut.font_load_we = 0; dut.font_load_addr = 0; dut.font_load_data = 0;
}

static void preload_gc_roms(Vgamecube_top& dut, Axi4Mem1Model& mem) {
    // Load open-source DSP IROM (8 KB), DSP Coef DROM (4 KB), and Western Font (up to 8 KB) while in reset!
    auto load_dsp = [&](const char* path, bool is_drom) {
        std::ifstream f(path, std::ios::binary | std::ios::ate);
        if (!f.good()) return;
        size_t sz = (size_t)f.tellg();
        f.seekg(0);
        std::vector<uint8_t> b(sz);
        f.read(reinterpret_cast<char*>(b.data()), sz);
        size_t words = std::min<size_t>(sz / 2, is_drom ? 2048 : 4096);
        for (size_t i = 0; i < words; ++i) {
            dut.rom_load_we      = 1;
            dut.rom_load_is_drom = is_drom ? 1 : 0;
            dut.rom_load_addr    = (uint16_t)i;
            dut.rom_load_data    = ((uint16_t)b[i*2] << 8) | (uint16_t)b[i*2 + 1];
            step_cycle(&dut, mem);
        }
        dut.rom_load_we = 0;
    };
    auto load_font = [&](const char* path) {
        std::ifstream f(path, std::ios::binary | std::ios::ate);
        if (!f.good()) return;
        size_t sz = (size_t)f.tellg();
        f.seekg(0);
        std::vector<uint8_t> b((sz + 3) & ~3u, 0);
        f.read(reinterpret_cast<char*>(b.data()), sz);
        size_t words = std::min<size_t>(b.size() / 4, 2048);
        for (size_t i = 0; i < words; ++i) {
            dut.font_load_we   = 1;
            dut.font_load_addr = (uint16_t)i;
            dut.font_load_data = rd_be32_buf(b.data() + i * 4);
            step_cycle(&dut, mem);
        }
        dut.font_load_we = 0;
    };
    load_dsp("/tmp/gc-media/dsp_rom.bin",  false);
    load_dsp("/tmp/gc-media/dsp_coef.bin", true);
    load_font("/tmp/gc-media/font_western.bin");
}

// -----------------------------------------------------------------------------
// Gate 0 / Gate 1+2 / Gate 2B Regression Suites
// -----------------------------------------------------------------------------
static bool run_isa_gate0(const std::string& bin_path) {
    printf("\n=== [GATE 0] Gekko PPC750CXe + FPU/Paired-Singles + LC-DMA + Flipper MMIO Suite ===\n");
    Vgamecube_top dut;
    Axi4Mem1Model mem;
    if (!mem.load_bin(bin_path, 0)) {
        fprintf(stderr, "ERROR: Failed to load %s\n", bin_path.c_str());
        return false;
    }
    init_dut_defaults(dut, 0x80003100u);
    dut.pad0_buttons = 0x1234;
    for (int i = 0; i < 16; ++i) step_cycle(&dut, mem);
    dut.rst_n = 1; dut.cpu_enable = 1;

    std::string uart_log;
    uint64_t cycles = 0, retired = 0;
    while (cycles < 300000 && !dut.dbg_halted) {
        step_cycle(&dut, mem);
        cycles++;
        if (dut.dbg_retired) retired++;
        if (dut.uart_valid) uart_log.push_back((char)dut.uart_char);
    }

    printf("  Cycles: %llu | Retired Insns: %llu | AXI Reads: %llu | AXI Writes: %llu\n",
           (unsigned long long)cycles, (unsigned long long)retired,
           (unsigned long long)mem.reads, (unsigned long long)mem.writes);
    printf("  EXI UART Log: %s", uart_log.empty() ? "(none)\n" : uart_log.c_str());
    printf("  Result: PASS=%u FAIL=%u SENTINEL/FIRST_FAIL=0x%08X (halted=%d pc=0x%08X)\n",
           dut.dbg_r3, dut.dbg_r4, dut.dbg_r5, (int)dut.dbg_halted, dut.dbg_pc);

    bool ok = dut.dbg_halted && (dut.dbg_r4 == 0) && (dut.dbg_r5 == 0xCAFEBABEu) && (dut.dbg_r3 >= 65);
    printf("  [GATE 0 VERDICT]: %s (%u/%u tests passed)\n", ok ? "PASS" : "FAIL", dut.dbg_r3, dut.dbg_r3 + dut.dbg_r4);
    return ok;
}

static bool run_gx_vi_gate12(const std::string& bin_path, const std::string& out_ppm) {
    printf("\n=== [GATE 1 & 2] 100%% PL GameCube GX 3D Z24 + 56-URAM EFB -> XFB YUY2 -> VI 640x480 ===\n");
    Vgamecube_top dut;
    Axi4Mem1Model mem;
    if (!mem.load_bin(bin_path, 0)) return false;
    init_dut_defaults(dut, 0x80003100u);
    for (int i = 0; i < 16; ++i) step_cycle(&dut, mem);
    dut.rst_n = 1; dut.cpu_enable = 1;

    std::string uart_log;
    uint64_t cycles = 0, retired = 0;
    const uint64_t MAX_RENDER_CYCLES = 15000000;
    while (cycles < MAX_RENDER_CYCLES && !dut.dbg_halted) {
        step_cycle(&dut, mem);
        cycles++;
        if (dut.dbg_retired) retired++;
        if (dut.uart_valid) uart_log.push_back((char)dut.uart_char);
    }

    printf("  Render+Copy Cycles: %llu | Retired Insns: %llu | r3=0x%08X r4=0x%08X r5=0x%08X\n",
           (unsigned long long)cycles, (unsigned long long)retired, dut.dbg_r3, dut.dbg_r4, dut.dbg_r5);
    printf("  EXI UART Log:\n%s", uart_log.c_str());
    if (!dut.dbg_halted || dut.dbg_r3 != 0x6C697665u || dut.dbg_r5 != 0xCAFEBABEu) return false;

    while (!dut.vid_frame_done && cycles < MAX_RENDER_CYCLES + 4000000) { step_cycle(&dut, mem); cycles++; }
    std::vector<uint8_t> fb(640 * 480 * 3, 0);
    uint64_t active_pixels = 0, hsync_edges = 0, vsync_edges = 0;
    bool prev_hs = false, prev_vs = false;
    while (cycles < MAX_RENDER_CYCLES + 8000000) {
        step_cycle(&dut, mem); cycles++;
        if (dut.vid_pix_ce) {
            if (dut.vid_hsync && !prev_hs) hsync_edges++;
            if (dut.vid_vsync && !prev_vs) vsync_edges++;
            prev_hs = dut.vid_hsync; prev_vs = dut.vid_vsync;
            if (dut.vid_de && dut.vid_x < 640 && dut.vid_y < 480) {
                size_t idx = ((size_t)dut.vid_y * 640 + (size_t)dut.vid_x) * 3;
                fb[idx] = dut.vid_r; fb[idx+1] = dut.vid_g; fb[idx+2] = dut.vid_b;
                active_pixels++;
            }
        }
        if (dut.vid_frame_done) break;
    }
    save_ppm(out_ppm, fb);

    auto px = [&](int x, int y, int& r, int& g, int& b) {
        size_t idx = ((size_t)y * 640 + (size_t)x) * 3;
        r = fb[idx]; g = fb[idx+1]; b = fb[idx+2];
    };
    int r, g, b;
    px(110, 220, r, g, b); bool z_occl_ok = (g > 180 && b > 140 && r < 40);
    px(112, 295, r, g, b); bool far_tri_ok = (r > 190 && g < 110);
    px(320, 166, r, g, b); bool cube_ok = (r > 190 && g > 180 && b > 235);
    px(530, 230, r, g, b); bool gouraud_ok = (r > 60 && g > 60 && b > 60);
    px(55,  442, r, g, b); bool sw_red  = (r > 240 && g < 15 && b < 15);
    px(130, 442, r, g, b); bool sw_grn  = (g > 240 && r < 15 && b < 15);
    px(205, 442, r, g, b); bool sw_blu  = (b > 240 && r < 15 && g < 15);
    px(580, 442, r, g, b); bool sw_purp = (r > 90 && r < 125 && g > 75 && g < 105 && b > 190 && b < 220);
    bool timing_ok = (active_pixels == 307200u) && (hsync_edges == 525u || hsync_edges == 526u) && (vsync_edges == 1u);
    bool ok = timing_ok && z_occl_ok && far_tri_ok && cube_ok && gouraud_ok && sw_red && sw_grn && sw_blu && sw_purp;
    printf("  [GATE 1 & 2 VERDICT]: %s (active=%llu, HS=%llu, VS=%llu, saved %s)\n",
           ok ? "PASS" : "FAIL", (unsigned long long)active_pixels, (unsigned long long)hsync_edges,
           (unsigned long long)vsync_edges, out_ppm.c_str());
    return ok;
}

static bool run_sprintB_gate2b(const std::string& bin_path, const std::string& out_ppm) {
    printf("\n=== [GATE 2B — SPRINT B] 100%% PL XF 3D + CMPR/RGB5A3 TEX + TEV + PE Alpha Blend + CPU EFB ===\n");
    Vgamecube_top dut;
    Axi4Mem1Model mem;
    if (!mem.load_bin(bin_path, 0x00003100u)) return false;
    init_dut_defaults(dut, 0x80003100u);
    for (int i = 0; i < 16; ++i) step_cycle(&dut, mem);
    dut.rst_n = 1; dut.cpu_enable = 1;

    std::string uart_log;
    uint64_t cycles = 0, retired = 0;
    const uint64_t MAX_C = 18000000;
    while (cycles < MAX_C && !(dut.dbg_halted && dut.dbg_r3 == 0x6C697665u)) {
        step_cycle(&dut, mem); cycles++;
        if (dut.dbg_retired) retired++;
        if (dut.uart_valid) uart_log.push_back((char)dut.uart_char);
    }
    printf("  Render+Copy Cycles: %llu | Retired: %llu | CPU_EFB_PEEK=0x%08X\n",
           (unsigned long long)cycles, (unsigned long long)retired, dut.dbg_r4);
    if (!dut.dbg_halted || dut.dbg_r3 != 0x6C697665u || dut.dbg_r5 != 0xCAFEBABEu) return false;

    while (!dut.vid_frame_done && cycles < MAX_C + 4000000) { step_cycle(&dut, mem); cycles++; }
    std::vector<uint8_t> fb(640 * 480 * 3, 0);
    uint64_t active_pixels = 0;
    while (cycles < MAX_C + 8000000) {
        step_cycle(&dut, mem); cycles++;
        if (dut.vid_pix_ce && dut.vid_de && dut.vid_x < 640 && dut.vid_y < 480) {
            size_t idx = ((size_t)dut.vid_y * 640 + (size_t)dut.vid_x) * 3;
            fb[idx] = dut.vid_r; fb[idx+1] = dut.vid_g; fb[idx+2] = dut.vid_b;
            active_pixels++;
        }
        if (dut.vid_frame_done) break;
    }
    save_ppm(out_ppm, fb);

    auto px = [&](int x, int y, int& r, int& g, int& b) {
        size_t idx = ((size_t)y * 640 + (size_t)x) * 3;
        r = fb[idx]; g = fb[idx+1]; b = fb[idx+2];
    };
    int r, g, b;
    bool efb_peek_ok = (dut.dbg_r4 == 0xFFFFD020u);
    px(36, 36, r, g, b); bool poke_vis_ok = (r > 220 && g > 180 && b < 70);
    int non_bg = 0, cyan_green = 0, gold_px = 0, hud_px = 0;
    for (int y = 0; y < 480; ++y)
        for (int x = 0; x < 640; ++x) {
            px(x, y, r, g, b);
            if (std::abs(r - 12) + std::abs(g - 20) + std::abs(b - 52) > 25) non_bg++;
            if (x > 330 && x < 460 && y > 130 && y < 320 && g > 90 && b > 90) cyan_green++;
            if (x > 180 && x < 380 && y > 90 && y < 300 && r > 140 && g > 110 && b < 90) gold_px++;
            if (y > 320 && y < 410 && x > 100 && x < 540 && (r > 90 || g > 90)) hud_px++;
        }
    bool ok = efb_peek_ok && poke_vis_ok && (active_pixels == 307200) &&
              (non_bg > 40000) && (gold_px > 1000) && (cyan_green > 1000) && (hud_px > 20000);
    printf("  Pixel Coverage: non_bg=%d CMPR_gold=%d RGB5A3_emerald=%d AlphaHUD=%d | [GATE 2B]: %s\n",
           non_bg, gold_px, cyan_green, hud_px, ok ? "PASS" : "FAIL");
    return ok;
}

// -----------------------------------------------------------------------------
// Official nullGC Hardware Verification Test Runner (--hwtest <file.dol>)
// -----------------------------------------------------------------------------
static bool run_hwtest_dol(const std::string& dol_path, uint64_t max_cycles) {
    std::ifstream f(dol_path, std::ios::binary | std::ios::ate);
    if (!f.good()) { fprintf(stderr, "ERROR: cannot open %s\n", dol_path.c_str()); return false; }
    std::vector<uint8_t> buf((size_t)f.tellg());
    f.seekg(0); f.read(reinterpret_cast<char*>(buf.data()), buf.size());

    Axi4Mem1Model mem;
    uint32_t entry_pc = 0, arena_lo = 0;
    if (!load_dol_buffer(buf.data(), buf.size(), mem, entry_pc, arena_lo)) {
        fprintf(stderr, "ERROR: bad DOL %s\n", dol_path.c_str());
        return false;
    }
    init_os_lowmem(mem, arena_lo, 0x01700000u, 0, 0, 0);

    Vgamecube_top dut;
    init_dut_defaults(dut, entry_pc);
    for (int i = 0; i < 8; ++i) step_cycle(&dut, mem);
    preload_gc_roms(dut, mem);
    for (int i = 0; i < 8; ++i) step_cycle(&dut, mem);
    dut.rst_n = 1; dut.cpu_enable = 1;

    uint64_t cycles = 0, retired = 0;
    bool finished = false;
    uint32_t last_pc = 0;
    while (cycles < max_cycles) {
        step_cycle(&dut, mem);
        cycles++;
        if (dut.dbg_retired) { retired++; last_pc = dut.dbg_pc; }
        // Poll NGCT magic at 0x00002000 every 256 cycles
        if ((cycles & 0xFFu) == 0 && mem.rd_be32(0x2000) == 0x4E474354u) {
            finished = true;
            break;
        }
    }

    uint32_t magic  = mem.rd_be32(0x2000);
    uint32_t total  = mem.rd_be32(0x2004);
    uint32_t passed = mem.rd_be32(0x2008);
    uint32_t failed = mem.rd_be32(0x200C);
    uint32_t first  = mem.rd_be32(0x2010);

    printf("[HWTEST] %-28s | entry=0x%08X | cyc=%8llu insns=%7llu | ",
           dol_path.c_str(), entry_pc, (unsigned long long)cycles, (unsigned long long)retired);
    if (!finished) {
        printf("TIMEOUT (pc=0x%08X insn=0x%08X magic=0x%08X tot=%u pass=%u fail=%u)\n",
               last_pc, dut.dbg_insn, magic, total, passed, failed);
        return false;
    }
    bool ok = (failed == 0 && total > 0 && passed == total);
    printf("%s (%u/%u passed, fail=%u, first_fail_id=%u)\n",
           ok ? "PASS" : "FAIL", passed, total, failed, first);
    if (!ok) {
        uint32_t show = std::min<uint32_t>(failed, 8u);
        for (uint32_t i = 0; i < show; ++i) {
            uint32_t id  = mem.rd_be32(0x2020 + i * 12 + 0);
            uint32_t act = mem.rd_be32(0x2020 + i * 12 + 4);
            uint32_t exp = mem.rd_be32(0x2020 + i * 12 + 8);
            printf("    FAIL #%u: id=%u actual=0x%08X expected=0x%08X\n", i, id, act, exp);
        }
    }
    return ok;
}

// -----------------------------------------------------------------------------
// Real GameCube .dol / Retail .iso Boot & Frame Capture Runner (--dol / --iso)
// -----------------------------------------------------------------------------
static int run_gc_media(const std::string& path, bool is_iso,
                        const std::string& out_ppm, uint64_t max_cycles, int target_frames) {
    Axi4Mem1Model mem;
    DiIsoHostBridge di;
    uint32_t entry_pc = 0, arena_lo = 0, arena_hi = 0x017D0000u, fst_pa = 0, fst_sz = 0, bi2_pa = 0;

    if (is_iso) {
        if (!di.open(path)) { fprintf(stderr, "ERROR: cannot open ISO %s\n", path.c_str()); return 2; }
        uint8_t hdr[0x440];
        di.read_at(0, hdr, sizeof(hdr));
        char game_id[7] = {0}; std::memcpy(game_id, hdr, 6);
        uint32_t magic   = rd_be32_buf(hdr + 0x1C);
        uint32_t dol_off = rd_be32_buf(hdr + 0x420);
        uint32_t fst_off = rd_be32_buf(hdr + 0x424);
        fst_sz           = rd_be32_buf(hdr + 0x428);
        printf("\n=== [GAMECUBE ISO BOOT — 100%% PL RTL] %s ===\n", path.c_str());
        printf("  GameID: %s | Magic: 0x%08X | Title: %.60s\n", game_id, magic, (const char*)(hdr + 0x20));
        printf("  DOL offset: 0x%08X | FST offset: 0x%08X (size 0x%X)\n", dol_off, fst_off, fst_sz);

        // Copy Disc Header (0x0000..0x001F) into MEM1
        std::memcpy(mem.mem.data(), hdr, 0x20);
        // Load BI2 (0x2000 bytes from ISO 0x440) -> MEM1 0x017E0000
        bi2_pa = 0x017E0000u;
        di.read_at(0x440, mem.mem.data() + bi2_pa, 0x2000);
        // Load FST right below BI2 (aligned to 256B)
        fst_pa   = (bi2_pa - ((fst_sz + 0xFFu) & ~0xFFu));
        arena_hi = fst_pa;
        di.read_at(fst_off, mem.mem.data() + fst_pa, fst_sz);

        // Read main.dol header + sections directly from ISO
        uint8_t dol_hdr[0x100];
        di.read_at(dol_off, dol_hdr, 0x100);
        uint32_t dol_end = 0x100;
        for (int i = 0; i < 18; ++i) {
            uint32_t foff = rd_be32_buf(dol_hdr + i * 4);
            uint32_t slen = rd_be32_buf(dol_hdr + 0x90 + i * 4);
            if (slen && foff + slen > dol_end) dol_end = foff + slen;
        }
        std::vector<uint8_t> dol_buf(dol_end);
        di.read_at(dol_off, dol_buf.data(), dol_end);
        if (!load_dol_buffer(dol_buf.data(), dol_buf.size(), mem, entry_pc, arena_lo)) return 2;
        init_os_lowmem(mem, arena_lo, arena_hi, fst_pa, fst_sz, bi2_pa);
        printf("  Loaded main.dol (%u bytes) -> Entry=0x%08X | ArenaLo=0x%08X | ArenaHi/FST=0x%08X\n",
               dol_end, entry_pc, 0x80000000u | arena_lo, 0x80000000u | arena_hi);
    } else {
        std::ifstream f(path, std::ios::binary | std::ios::ate);
        if (!f.good()) { fprintf(stderr, "ERROR: cannot open DOL %s\n", path.c_str()); return 2; }
        std::vector<uint8_t> buf((size_t)f.tellg());
        f.seekg(0); f.read(reinterpret_cast<char*>(buf.data()), buf.size());
        if (!load_dol_buffer(buf.data(), buf.size(), mem, entry_pc, arena_lo)) return 2;
        init_os_lowmem(mem, arena_lo, arena_hi, 0, 0, 0);
        printf("\n=== [GAMECUBE DOL BOOT — 100%% PL RTL] %s ===\n", path.c_str());
        printf("  Entry=0x%08X | ArenaLo=0x%08X | ArenaHi=0x%08X\n",
               entry_pc, 0x80000000u | arena_lo, 0x80000000u | arena_hi);
    }

    Vgamecube_top dut;
    init_dut_defaults(dut, entry_pc);
    for (int i = 0; i < 8; ++i) step_cycle(&dut, mem, is_iso ? &di : nullptr);
    preload_gc_roms(dut, mem);
    for (int i = 0; i < 8; ++i) step_cycle(&dut, mem, is_iso ? &di : nullptr);
    dut.rst_n = 1; dut.cpu_enable = 1;

    std::vector<uint8_t> fb(640 * 480 * 3, 0);
    uint64_t cycles = 0, retired = 0, non_black_px = 0;
    int frames = 0;
    std::string uart_log;
    std::unordered_map<uint32_t, uint64_t> pc_hist;
    uint32_t pc_ring[64] = {0}, insn_ring[64] = {0}, r3_ring[64] = {0}, r4_ring[64] = {0}, r5_ring[64] = {0};
    int ring_pos = 0;
    bool dumped_halt = false;

    auto dump_str = [&](const char* tag, uint32_t va) {
        if ((va & 0xFE000000u) == 0x80000000u) {
            uint32_t pa = va & 0x01FFFFFFu;
            std::string st;
            for (int k = 0; k < 120 && pa + k < MEM1_SIZE; ++k) {
                char c = (char)mem.mem[pa + k];
                if (c == 0) break;
                if (c >= 32 && c < 127) st.push_back(c);
                else if (c == '\n') st += "\\n";
                else break;
            }
            if (st.size() >= 3) printf("    %s (0x%08X): \"%s\"\n", tag, va, st.c_str());
        }
    };

    while (cycles < max_cycles) {
        step_cycle(&dut, mem, is_iso ? &di : nullptr);
        cycles++;
        if (dut.dbg_retired) {
            retired++;
            pc_ring[ring_pos]   = dut.dbg_pc;
            insn_ring[ring_pos] = dut.dbg_insn;
            r3_ring[ring_pos]   = dut.dbg_r3;
            r4_ring[ring_pos]   = dut.dbg_r4;
            r5_ring[ring_pos]   = dut.dbg_r5;
            ring_pos = (ring_pos + 1) & 63;
            if ((retired & 0xFFu) == 0) pc_hist[dut.dbg_pc]++;
            // Passive telemetry: log Dolphin OSReport (0x80006950) & real-mode exception vectors (0x0100..0x1700)
            if (dut.dbg_pc == 0x80006950u) {
                uint32_t va = dut.dbg_r3;
                if ((va & 0xFE000000u) == 0x80000000u) {
                    uint32_t pa = va & 0x01FFFFFFu;
                    std::string msg;
                    for (int k = 0; k < 160 && pa + k < MEM1_SIZE && mem.mem[pa+k]; ++k)
                        msg.push_back((char)mem.mem[pa+k]);
                    auto rd_s = [&](uint32_t sva) -> std::string {
                        std::string out;
                        if ((sva & 0xFE000000u) == 0x80000000u) {
                            uint32_t spa = sva & 0x01FFFFFFu;
                            for (int j = 0; j < 140 && spa + j < MEM1_SIZE && mem.mem[spa+j]; ++j) {
                                char c = (char)mem.mem[spa+j];
                                if (c >= 32 && c < 127) out.push_back(c);
                            }
                        }
                        return out;
                    };
                    std::string s4 = rd_s(dut.dbg_r4), s5 = rd_s(dut.dbg_r5);
                    for (char& c : msg) if (c == '\n' || c == '\r') c = ' ';
                    printf("  [OSReport @ cyc=%llu] %s | r4=0x%08X%s%s r5=0x%08X%s%s\n",
                           (unsigned long long)cycles, msg.c_str(),
                           dut.dbg_r4, s4.empty() ? "" : " \"", s4.empty() ? "" : (s4 + "\"").c_str(),
                           dut.dbg_r5, s5.empty() ? "" : " \"", s5.empty() ? "" : (s5 + "\"").c_str());
                    fflush(stdout);
                }
            }
            static int sc_dumps = 0;
            if ((dut.dbg_pc & 0x7FFF00FFu) == 0 && (dut.dbg_pc & 0x0000FF00u) >= 0x0100u && (dut.dbg_pc & 0x0000FF00u) <= 0x1700u && dut.dbg_pc != 0x00000500u && dut.dbg_pc != 0x00000900u && (dut.dbg_pc != 0x00000C00u || sc_dumps++ < 2)) {
                printf("  [EXC VECTOR 0x%08X @ cyc=%llu insns=%llu r3=0x%08X r4=0x%08X]\n",
                       dut.dbg_pc, (unsigned long long)cycles, (unsigned long long)retired, dut.dbg_r3, dut.dbg_r4);
                printf("  Last 24 insns before EXC:\n");
                for (int k = 24; k > 0; --k) {
                    int idx = (ring_pos - k) & 63;
                    printf("    -%02d: PC=0x%08X insn=0x%08X r3=0x%08X r4=0x%08X r5=0x%08X\n",
                           k, pc_ring[idx], insn_ring[idx], r3_ring[idx], r4_ring[idx], r5_ring[idx]);
                }
                printf("  Handler bytes @ 0x%08X:", dut.dbg_pc);
                for (int w = 0; w < 8; ++w) printf(" %08X", mem.rd_be32((dut.dbg_pc & 0x01FFFFFFu) + w*4));
                printf("\n");
            }
            // Detect entry to DBExceptionDestination / __OSDBIntegrator / OSDefaultExceptionHandler / NULL-PC
            static bool dumped_dbexc = false;
            if (!dumped_dbexc && (dut.dbg_pc == 0x8030CFD8u || dut.dbg_pc == 0x8030D020u ||
                                  dut.dbg_pc == 0x00000060u || dut.dbg_pc == 0x80301E28u ||
                                  (dut.dbg_pc < 0x00000080u && cycles > 1000000ULL))) {
                dumped_dbexc = true;
                printf("\n  [TRAP/DBEXC ENTRY @ PC=0x%08X cyc=%llu insns=%llu r3=0x%08X r4=0x%08X r5=0x%08X]\n",
                       dut.dbg_pc, (unsigned long long)cycles, (unsigned long long)retired, dut.dbg_r3, dut.dbg_r4, dut.dbg_r5);
                printf("  Last 60 retired instructions BEFORE trap:\n");
                for (int k = 60; k > 0; --k) {
                    int idx = (ring_pos - k) & 63;
                    printf("    -%02d: PC=0x%08X insn=0x%08X r3=0x%08X r4=0x%08X r5=0x%08X\n",
                           k, pc_ring[idx], insn_ring[idx], r3_ring[idx], r4_ring[idx], r5_ring[idx]);
                }
                fflush(stdout);
            }
            // Detect Wind Waker PPCHalt (0x8030150C) or exception vectors (0x0100..0x1700)
            if (!dumped_halt && dut.dbg_pc == 0x8030150Cu) {
                dumped_halt = true;
                printf("\n  [WIND WAKER HIT PPCHalt @ 0x8030150C! cyc=%llu insns=%llu]\n",
                       (unsigned long long)cycles, (unsigned long long)retired);
                printf("  Last 48 retired instructions before PPCHalt:\n");
                for (int k = 48; k > 0; --k) {
                    int idx = (ring_pos - k) & 63;
                    printf("    -%02d: PC=0x%08X insn=0x%08X r3=0x%08X r4=0x%08X r5=0x%08X\n",
                           k, pc_ring[idx], insn_ring[idx], r3_ring[idx], r4_ring[idx], r5_ring[idx]);
                    dump_str("r3", r3_ring[idx]);
                    dump_str("r4", r4_ring[idx]);
                    dump_str("r5", r5_ring[idx]);
                }
                break;
            }
        }
        if (dut.uart_valid) {
            char c = (char)dut.uart_char;
            uart_log.push_back(c);
            putchar(c);
            fflush(stdout);
        }
        if (dut.vid_pix_ce && dut.vid_de && dut.vid_x < 640 && dut.vid_y < 480) {
            size_t idx = ((size_t)dut.vid_y * 640 + (size_t)dut.vid_x) * 3;
            fb[idx] = dut.vid_r; fb[idx+1] = dut.vid_g; fb[idx+2] = dut.vid_b;
            if (dut.vid_r > 8 || dut.vid_g > 8 || dut.vid_b > 8) non_black_px++;
        }
        if (dut.vid_frame_done) {
            frames++;
            printf("  [VI FRAME #%d] cyc=%llu insns=%llu pc=0x%08X non_black=%llu DI_reads=%llu\n",
                   frames, (unsigned long long)cycles, (unsigned long long)retired,
                   dut.dbg_pc, (unsigned long long)non_black_px, (unsigned long long)di.dma_reads);
            static uint64_t best_nb = 0;
            static int nb_saves = 0;
            if (!out_ppm.empty() && (non_black_px > 1000 || frames == target_frames)) {
                save_ppm(out_ppm, fb);
                printf("  -> Saved VI frame to %s (non_black=%llu)\n", out_ppm.c_str(), (unsigned long long)non_black_px);
                if (non_black_px > best_nb) {
                    best_nb = non_black_px;
                    save_ppm(out_ppm + ".best.ppm", fb);
                }
                if ((nb_saves % 10) == 0 && non_black_px > 1000) {
                    char fbuf[64];
                    snprintf(fbuf, sizeof(fbuf), ".f%04d.ppm", frames);
                    save_ppm(out_ppm + fbuf, fb);
                }
                if (non_black_px > 1000) nb_saves++;
            }
            if (frames >= target_frames) break;
            non_black_px = 0;
        }
        if ((cycles % 10000000ULL) == 0) {
            printf("  [PROGRESS] cyc=%lluM insns=%llu pc=0x%08X insn=0x%08X r3=0x%08X DI_reads=%llu\n",
                   (unsigned long long)(cycles / 1000000ULL), (unsigned long long)retired,
                   dut.dbg_pc, dut.dbg_insn, dut.dbg_r3, (unsigned long long)di.dma_reads);
            fflush(stdout);
        }
    }

    // Print top 8 hotspot PCs to instantly diagnose any polling loop!
    std::vector<std::pair<uint64_t, uint32_t>> hot;
    for (auto& kv : pc_hist) hot.push_back({kv.second, kv.first});
    std::sort(hot.rbegin(), hot.rend());
    printf("  === EXECUTION SUMMARY: cyc=%llu insns=%llu frames=%d DI_reads=%llu (%llu B) ===\n",
           (unsigned long long)cycles, (unsigned long long)retired, frames,
           (unsigned long long)di.dma_reads, (unsigned long long)di.dma_bytes);
    printf("  Top PC Hotspots (sampled /256 insns):\n");
    for (size_t i = 0; i < std::min<size_t>(hot.size(), 8); ++i) {
        uint32_t hpc = hot[i].second;
        uint32_t hins = mem.rd_be32(hpc & 0x01FF'FFFFu);
        printf("    #%zu: PC=0x%08X insn=0x%08X samples=%llu\n",
               i + 1, hpc, hins, (unsigned long long)hot[i].first);
    }
    return 0;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    if (argc >= 3 && std::string(argv[1]) == "--hwtest") {
        uint64_t max_c = 5000000;
        for (int i = 3; i + 1 < argc; i += 2)
            if (std::string(argv[i]) == "--max-cycles") max_c = std::strtoull(argv[i+1], nullptr, 0);
        return run_hwtest_dol(argv[2], max_c) ? 0 : 1;
    }
    if (argc >= 3 && (std::string(argv[1]) == "--dol" || std::string(argv[1]) == "--iso")) {
        bool is_iso = (std::string(argv[1]) == "--iso");
        std::string out_ppm;
        uint64_t max_c = 30000000;
        int frames = 4;
        for (int i = 3; i + 1 < argc; i += 2) {
            std::string k = argv[i];
            if (k == "--out-ppm") out_ppm = argv[i+1];
            else if (k == "--max-cycles") max_c = std::strtoull(argv[i+1], nullptr, 0);
            else if (k == "--frames") frames = std::atoi(argv[i+1]);
        }
        return run_gc_media(argv[2], is_iso, out_ppm, max_c, frames);
    }
    if (argc < 4) {
        fprintf(stderr, "Usage: %s <isa.bin> <demo.bin> <out.ppm> [sprintB.bin sprintB.ppm]\n", argv[0]);
        fprintf(stderr, "   or: %s --hwtest <test.dol> [--max-cycles N]\n", argv[0]);
        fprintf(stderr, "   or: %s --dol|--iso <path> [--out-ppm f.ppm] [--max-cycles N] [--frames K]\n", argv[0]);
        return 2;
    }
    bool g0  = run_isa_gate0(argv[1]);
    bool g12 = run_gx_vi_gate12(argv[2], argv[3]);
    bool g2b = true;
    if (argc >= 6) g2b = run_sprintB_gate2b(argv[4], argv[5]);
    printf("\n=============================================================\n");
    printf("  GAMECUBE_KRISTER SHIFT-LEFT SUMMARY: GATE0=%s  GATE1+2=%s  GATE2B=%s\n",
           g0 ? "PASS" : "FAIL", g12 ? "PASS" : "FAIL", g2b ? "PASS" : "FAIL");
    printf("=============================================================\n");
    return (g0 && g12 && g2b) ? 0 : 1;
}
