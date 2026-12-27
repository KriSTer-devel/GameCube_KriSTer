// tb_phase13_audio.cpp — Phase 13 Shift-Left Verilator Verification for Audio/DSP RTL Fixes
#include "Vtb_phase13_audio.h"
#include "verilated.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <set>
#include <vector>

static constexpr uint32_t MEM1_SIZE = 24 * 1024 * 1024;
static constexpr uint32_t ARAM_SIZE = 16 * 1024 * 1024;

struct AudioSim {
    Vtb_phase13_audio* dut;
    std::vector<uint8_t> mem1;
    std::vector<uint8_t> aram;
    uint64_t cycle = 0;
    bool aram_bit24_violation = false;
    uint32_t aram_reads = 0;
    uint32_t aram_writes = 0;

    // Audio capture for T6
    bool capture_audio = false;
    std::vector<int16_t> cap_l;
    std::vector<int16_t> cap_r;

    AudioSim() : mem1(MEM1_SIZE, 0), aram(ARAM_SIZE, 0) {
        dut = new Vtb_phase13_audio();
        dut->clk = 0;
        dut->rst_n = 0;
        dut->ai_mmio_req = 0;
        dut->ai_mmio_we = 0;
        dut->ai_mmio_off = 0;
        dut->ai_mmio_wdata = 0;
        dut->dsp_mmio_req = 0;
        dut->dsp_mmio_we = 0;
        dut->dsp_mmio_off = 0;
        dut->dsp_mmio_wdata = 0;
        dut->rom_load_we = 0;
        dut->rom_load_is_drom = 0;
        dut->rom_load_addr = 0;
        dut->rom_load_data = 0;
        dut->dma_ready = 0;
        dut->dma_rdata = 0;
    }

    ~AudioSim() { delete dut; }

    uint32_t read_be32(const std::vector<uint8_t>& buf, uint32_t addr) const {
        addr &= (uint32_t)(buf.size() - 4);
        return (uint32_t(buf[addr]) << 24) | (uint32_t(buf[addr + 1]) << 16) |
               (uint32_t(buf[addr + 2]) << 8) | uint32_t(buf[addr + 3]);
    }

    void write_be32(std::vector<uint8_t>& buf, uint32_t addr, uint32_t val) {
        addr &= (uint32_t)(buf.size() - 4);
        buf[addr]     = (val >> 24) & 0xFF;
        buf[addr + 1] = (val >> 16) & 0xFF;
        buf[addr + 2] = (val >> 8)  & 0xFF;
        buf[addr + 3] = val & 0xFF;
    }

    uint16_t read_be16(const std::vector<uint8_t>& buf, uint32_t addr) const {
        addr &= (uint32_t)(buf.size() - 2);
        return (uint16_t(buf[addr]) << 8) | uint16_t(buf[addr + 1]);
    }

    void write_be16(std::vector<uint8_t>& buf, uint32_t addr, uint16_t val) {
        addr &= (uint32_t)(buf.size() - 2);
        buf[addr]     = (val >> 8) & 0xFF;
        buf[addr + 1] = val & 0xFF;
    }

    void tick() {
        // Service DMA combinational/1-cycle response before rising edge
        dut->dma_ready = 0;
        dut->dma_rdata = 0;
        if (dut->dma_req) {
            uint32_t full_addr = dut->dma_addr;
            bool is_aram = (full_addr >> 25) & 1;
            if (is_aram) {
                if ((full_addr >> 24) & 1) {
                    aram_bit24_violation = true;
                }
                uint32_t off = full_addr & 0x00FF'FFFC;
                if (dut->dma_we) {
                    write_be32(aram, off, dut->dma_wdata);
                    aram_writes++;
                } else {
                    dut->dma_rdata = read_be32(aram, off);
                    aram_reads++;
                }
            } else {
                uint32_t off = full_addr & 0x01FF'FFFC;
                if (off < MEM1_SIZE) {
                    if (dut->dma_we) {
                        write_be32(mem1, off, dut->dma_wdata);
                    } else {
                        dut->dma_rdata = read_be32(mem1, off);
                    }
                }
            }
            dut->dma_ready = 1;
        }

        dut->clk = 1;
        dut->eval();
        if (capture_audio && dut->audio_valid) {
            cap_l.push_back((int16_t)dut->audio_l);
            cap_r.push_back((int16_t)dut->audio_r);
        }
        dut->clk = 0;
        dut->eval();
        cycle++;
    }

    void reset() {
        dut->rst_n = 0;
        for (int i = 0; i < 6; i++) tick();
        dut->rst_n = 1;
        for (int i = 0; i < 4; i++) tick();
    }

    void load_irom(const std::vector<uint16_t>& words, uint16_t base_off = 0) {
        for (size_t i = 0; i < words.size(); i++) {
            dut->rom_load_we = 1;
            dut->rom_load_is_drom = 0;
            dut->rom_load_addr = (base_off + i) & 0x0FFF;
            dut->rom_load_data = words[i];
            tick();
        }
        dut->rom_load_we = 0;
        tick();
    }

    void dsp_wr(uint16_t off, uint16_t val) {
        dut->dsp_mmio_req = 1;
        dut->dsp_mmio_we = 1;
        dut->dsp_mmio_off = off;
        dut->dsp_mmio_wdata = val;
        tick();
        dut->dsp_mmio_req = 0;
        dut->dsp_mmio_we = 0;
    }

    uint16_t dsp_rd(uint16_t off) {
        dut->dsp_mmio_req = 1;
        dut->dsp_mmio_we = 0;
        dut->dsp_mmio_off = off;
        dut->eval();
        uint16_t v = dut->dsp_mmio_rdata;
        tick();
        dut->dsp_mmio_req = 0;
        return v;
    }

    void ai_wr(uint16_t off, uint32_t val) {
        dut->ai_mmio_req = 1;
        dut->ai_mmio_we = 1;
        dut->ai_mmio_off = off;
        dut->ai_mmio_wdata = val;
        tick();
        dut->ai_mmio_req = 0;
        dut->ai_mmio_we = 0;
    }

    void start_dsp_irom() {
        // Assert reset + halted, then release halt (RESETV=0 -> boot 0x8000 IROM)
        dsp_wr(0x0A, 0x0005); // RES=1, HALT=1
        for (int i = 0; i < 8; i++) tick();
        dsp_wr(0x0A, 0x0150); // RES=0, HALT=0, DSPINTMSK=1, ARINTMSK=1, AIDINTMSK=1
    }

    bool wait_dsp_mail(uint32_t& out_mail, int max_cycles = 200000) {
        for (int i = 0; i < max_cycles; i++) {
            uint16_t hi = dsp_rd(0x04);
            if (hi & 0x8000) {
                uint16_t lo = dsp_rd(0x06);
                out_mail = (uint32_t(hi & 0x7FFF) << 16) | lo;
                return true;
            }
        }
        return false;
    }

    void send_cpu_mail(uint32_t mail) {
        dsp_wr(0x00, (mail >> 16) & 0xFFFF);
        dsp_wr(0x02, mail & 0xFFFF);
    }
};

// Tiny GC-DSP assembler helper
struct DspAsm {
    std::vector<uint16_t> code;
    uint16_t base = 0x8000;

    uint16_t pc() const { return base + (uint16_t)code.size(); }
    void emit(uint16_t w) { code.push_back(w); }
    void emit2(uint16_t w1, uint16_t w2) { code.push_back(w1); code.push_back(w2); }

    void nop() { emit(0x0000); }
    void halt() { emit(0x0021); }
    void lri(uint8_t r, uint16_t imm) { emit2(0x0080 | (r & 0x1F), imm); }
    void lr(uint8_t r, uint16_t addr) { emit2(0x00C0 | (r & 0x1F), addr); }
    void sr(uint16_t addr, uint8_t r) { emit2(0x00E0 | (r & 0x1F), addr); }
    void si(uint8_t imm8, uint16_t imm16) { emit2(0x1600 | imm8, imm16); }
    void bloop(uint8_t r, uint16_t end_addr) { emit2(0x0060 | (r & 0x1F), end_addr); }
    void bloopi(uint8_t cnt, uint16_t end_addr) { emit2(0x1100 | cnt, end_addr); }
    void jmp(uint16_t addr) { emit2(0x029F, addr); }
    void jlz(uint16_t addr) { emit2(0x029D, addr); }
    void jlnz(uint16_t addr) { emit2(0x029C, addr); }
    void andf(uint8_t d, uint16_t imm) { emit2(0x02A0 | ((d & 1) << 8), imm); }
    void lsrn() { emit(0x02CA); }
    void asrn() { emit(0x02CB); }
    void lsr(uint8_t d, uint8_t sh6) { emit(0x1440 | ((d & 1) << 8) | (sh6 & 0x3F)); }
    void asr(uint8_t d, uint8_t sh6) { emit(0x14C0 | ((d & 1) << 8) | (sh6 & 0x3F)); }
    void lrs(uint8_t r24_31, uint8_t off) { emit(0x2000 | (((r24_31 - 24) & 7) << 8) | off); }
    void srs(uint8_t off, uint8_t r28_31) { emit(0x2C00 | (((r28_31 - 28) & 3) << 8) | off); }
    void xorc(uint8_t d) { emit(0x3080 | ((d & 1) << 8)); }
    void andc(uint8_t d) { emit(0x3C00 | ((d & 1) << 8)); }
    void orc(uint8_t d)  { emit(0x3E00 | ((d & 1) << 8)); }
    void lsrnr(uint8_t d) { emit(0x3C80 | ((d & 1) << 8)); }
    void asrnr(uint8_t d) { emit(0x3E80 | ((d & 1) << 8)); }
    void movr(uint8_t d, uint8_t ax24_27, uint8_t ext = 0) {
        emit(0x6000 | (((ax24_27 - 24) & 3) << 9) | ((d & 1) << 8) | ext);
    }
    void movp(uint8_t d, uint8_t ext = 0) { emit(0x6E00 | ((d & 1) << 8) | ext); }
    void clr(uint8_t d, uint8_t ext = 0) { emit(0x8100 | ((d & 1) << 11) | ext); }
    void clrp() { emit(0x8400); }
    void m2() { emit(0x8A00); }
    void m0() { emit(0x8B00); }
    void set16() { emit(0x8E00); }
    void set40() { emit(0x8F00); }
    void nx(uint8_t ext) { emit(0x8000 | ext); }
    void mulc(uint8_t s, uint8_t t, uint8_t ext = 0) {
        emit(0xC000 | ((s & 1) << 12) | ((t & 1) << 11) | ext);
    }
    void mulcmv(uint8_t s, uint8_t t, uint8_t d, uint8_t ext = 0) {
        emit(0xC600 | ((s & 1) << 12) | ((t & 1) << 11) | ((d & 1) << 8) | ext);
    }
    void maddc(uint8_t s, uint8_t t, uint8_t ext = 0) {
        emit(0xE800 | ((s & 1) << 9) | ((t & 1) << 8) | ext);
    }
    void msubc(uint8_t s, uint8_t t, uint8_t ext = 0) {
        emit(0xEC00 | ((s & 1) << 9) | ((t & 1) << 8) | ext);
    }
    void addr(uint8_t d, uint8_t ax24_27, uint8_t ext = 0) {
        emit(0x4000 | (((ax24_27 - 24) & 3) << 9) | ((d & 1) << 8) | ext);
    }
    // Helper: emit DMA (dir_to_mem=0: MEM1->DRAM, 1: DRAM->MEM1) and wait completion
    void emit_dma_dram(bool to_mem, uint16_t dspa, uint32_t mem1_addr, uint16_t bytes) {
        si(0xC9, to_mem ? 0x0001 : 0x0000);
        si(0xCD, dspa);
        si(0xCE, (mem1_addr >> 16) & 0xFFFF);
        si(0xCF, mem1_addr & 0xFFFF);
        si(0xCB, bytes);
        uint16_t wait_pc = pc();
        lrs(30, 0xC9);
        andf(0, 0x0004);
        jlnz(wait_pc);
    }
    void emit_send_mail(uint16_t hi, uint16_t lo) {
        si(0xFC, hi);
        si(0xFD, lo);
    }
};

// Register constants
enum {
    R_AR0 = 0, R_AR1 = 1, R_AR2 = 2, R_AR3 = 3,
    R_IX0 = 4, R_IX1 = 5, R_IX2 = 6, R_IX3 = 7,
    R_AC0H = 16, R_AC1H = 17, R_CR = 18, R_SR = 19,
    R_AX0L = 24, R_AX1L = 25, R_AX0H = 26, R_AX1H = 27,
    R_AC0L = 28, R_AC1L = 29, R_AC0M = 30, R_AC1M = 31
};

// Build LS*/SL* EXT byte: 10dd_mn_xs
static inline uint8_t ext_ls_sl(uint8_t dd, bool m_ix3, bool n_ix0, bool is_sl, uint8_t ac_s) {
    return 0x80 | ((dd & 3) << 4) | (m_ix3 ? 8 : 0) | (n_ix0 ? 4 : 0) | (is_sl ? 2 : 0) | (ac_s & 1);
}

// ============================================================================
// T1: LS*/SL* Single-Port DRAM Integrity + ar0==ar3 Aliasing + 0xFFD3 ARAM Store
// ============================================================================
static bool run_t1_ls_sl(AudioSim& sim) {
    sim.reset();
    // Prepare MEM1 @ 0x00010000: 80-word ramp (src) at +0x000, sentinel 0xDEAD (dst) at +0x100
    const uint32_t MEM_SRC = 0x00010000;
    const uint32_t MEM_DST = 0x00010200;
    const uint32_t MEM_OUT = 0x00010400;
    for (int i = 0; i < 80; i++) {
        sim.write_be16(sim.mem1, MEM_SRC + i * 2, (uint16_t)(0x1000 + i));
        sim.write_be16(sim.mem1, MEM_DST + i * 2, 0xDEAD);
    }

    DspAsm a;
    a.lri(R_CR, 0x00FF);
    a.set16();
    // DMA src (80 words = 160B) -> DRAM 0x0100, dst (160B) -> DRAM 0x0200
    a.emit_dma_dram(false, 0x0100, MEM_SRC, 160);
    a.emit_dma_dram(false, 0x0200, MEM_DST, 160);

    // 1) 80-iteration BLOOP using LS (dd=2 -> ax0.h, s=0 -> ac0.m):
    //    Pre-load ax0.h from @0x0100, set ac0.m = 0x2000, then loop 80 times:
    //    Each iteration: MOVR $ac0, $ax0.h + LS $ax0.h, $ac0.m -> writes old ac0.m to @ar3, loads next @ar0 into ax0.h!
    //    Simpler & exact: set ac0.m = 0x3000 + iter? Better:
    //    Load @ar0 into ax0.h, store ac0.m into @ar3, and compute ac0.m = ax0.h + 0x0100!
    //    Let's do:
    //      ar0 = 0x0100, ar3 = 0x0200, ix0 = 1, ix3 = 1
    //      ac0.m = 0x55AA (initial value stored to 0x0200)
    //      Loop 80x:
    //        MOVR $ac0, $ax0.h | LS $ax0.h, $ac0.m  (iter 0 stores 0x55AA to 0x0200, loads 0x1000 into ax0.h, sets ac0 = old ax0.h)
    //    Even cleaner:
    //      LR $ax0.h, @0x0100
    //      ar0 = 0x0101, ar3 = 0x0200
    //      MOVR $ac0, $ax0.h (ac0.m = 0x1000)
    //      ADDI $ac0.m, 0x0100 (ac0.m = 0x1100)
    //      BLOOPI 80:
    //        NX | LS $ax0.h, $ac0.m  (stores ac0.m -> @ar3++, loads @ar0++ -> ax0.h)
    //        MOVR $ac0, $ax0.h
    //        ADDI $ac0.m, 0x0100
    //    Result: DRAM 0x0200+i == 0x1100 + i, DRAM 0x0100+i == 0x1000 + i (UNTOUCHED!)
    a.lr(R_AX0H, 0x0100);
    a.lri(R_AR0, 0x0101);
    a.lri(R_AR3, 0x0200);
    a.movr(0, R_AX0H);
    a.emit2(0x0200, 0x0100); // ADDI $ac0.m, 0x0100
    uint16_t loop_end = a.pc() + 2 + 4 - 1; // BLOOPI is 2 words; body: nx(1) + movr(1) + addi(2) = 4 words -> end is +5? Let's compute exact!
    // Wait: BLOOPI end_addr is the address of the LAST instruction of the loop (the 1st word of ADDI if 2-word? Let's check RTL!).
    // In flipper_dsp_core.sv line 1213: ((next_pc - 1) == st_mem[2][top]). For a 2-word instruction at pc, next_pc = pc+2, so next_pc-1 = pc+1!
    // For a 1-word instruction at pc, next_pc = pc+1, so next_pc-1 = pc!
    // Let's put a 1-word instruction (`MOVR` or `NOP`) at the end of the loop so end_addr == pc of that 1-word instruction!
    uint16_t bloop_idx = (uint16_t)a.code.size();
    a.bloopi(80, 0); // patched below
    a.nx(ext_ls_sl(2, false, false, false, 0)); // LS $ax0.h, $ac0.m (store ac0.m -> @ar3++, load @ar0++ -> ax0.h)
    a.movr(0, R_AX0H);
    a.emit2(0x0200, 0x0100); // ADDI $ac0.m, 0x0100
    uint16_t last_pc = a.pc();
    a.nop();
    a.code[bloop_idx + 1] = last_pc;

    // 2) Test SL ($ac1.m -> @ar0++, @ar3++ -> $ax1.h) with ar0=0x0300, ar3=0x0105
    a.lri(R_AR0, 0x0300);
    a.lri(R_AR3, 0x0105);
    a.lri(R_AC1M, 0xCAFE);
    a.nx(ext_ls_sl(3, false, false, true, 1)); // SL $ax1.h, $ac1.m: store 0xCAFE -> @0x0300, load @0x0105 (0x1005) -> ax1.h
    a.sr(0x0301, R_AX1H);

    // 3) Test ar0 == ar3 aliasing (read-before-write!): DRAM[0x0302] = 0xBEEF, ac0.m = 0x1234
    a.lri(R_AX0L, 0xBEEF);
    a.sr(0x0302, R_AX0L);
    a.lri(R_AR0, 0x0302);
    a.lri(R_AR3, 0x0302);
    a.lri(R_AC0M, 0x1234);
    a.nx(ext_ls_sl(2, false, false, false, 0)); // LS: must load OLD 0xBEEF into ax0.h AND write NEW 0x1234 into 0x0302
    a.sr(0x0303, R_AX0H);

    // 4) Test LS store to 0xFFD3 (raw ARAM write) with acc_curr = 0x8000_0040 (ARAM byte 0x80)
    a.si(0xD8, 0x8000); // ACCAH (bit 31=1 enables raw write)
    a.si(0xD9, 0x0040); // ACCAL (16-bit word offset 0x40 -> byte 0x80)
    a.lri(R_AR0, 0x0100);
    a.lri(R_AR3, 0xFFD3);
    a.lri(R_AC0M, 0xA55A);
    a.nx(ext_ls_sl(2, false, false, false, 0)); // LS: write 0xA55A to ARAM[0x80], load @0x0100 -> ax0.h

    // DMA DRAM 0x0100..0x0303 (0x204 words = 1032 bytes -> round to 1056 bytes) -> MEM_OUT
    a.emit_dma_dram(true, 0x0100, MEM_OUT, 1056);
    a.emit_send_mail(0x1111, 0x0001);
    a.halt();

    sim.load_irom(a.code);
    sim.start_dsp_irom();
    uint32_t mail = 0;
    if (!sim.wait_dsp_mail(mail) || mail != 0x11110001) {
        std::printf("T1 FAIL: timeout or bad mail 0x%08X (PC=0x%04X)\n", mail, sim.dut->dbg_dsp_pc);
        return false;
    }

    int err = 0;
    for (int i = 0; i < 80; i++) {
        uint16_t src_v = sim.read_be16(sim.mem1, MEM_OUT + i * 2);
        uint16_t dst_v = sim.read_be16(sim.mem1, MEM_OUT + 0x200 + i * 2);
        uint16_t exp_src = (uint16_t)(0x1000 + i);
        uint16_t exp_dst = (uint16_t)(0x1100 + i);
        if (src_v != exp_src) {
            if (err < 5) std::printf("T1 FAIL: src[%d] clobbered: got 0x%04X exp 0x%04X\n", i, src_v, exp_src);
            err++;
        }
        if (dst_v != exp_dst) {
            if (err < 5) std::printf("T1 FAIL: dst[%d] mismatch: got 0x%04X exp 0x%04X\n", i, dst_v, exp_dst);
            err++;
        }
    }
    uint16_t sl_dst = sim.read_be16(sim.mem1, MEM_OUT + 0x400 + 0); // DRAM 0x0300
    uint16_t sl_ld  = sim.read_be16(sim.mem1, MEM_OUT + 0x400 + 2); // DRAM 0x0301
    uint16_t al_wr  = sim.read_be16(sim.mem1, MEM_OUT + 0x400 + 4); // DRAM 0x0302
    uint16_t al_ld  = sim.read_be16(sim.mem1, MEM_OUT + 0x400 + 6); // DRAM 0x0303
    uint16_t ar_wr  = sim.read_be16(sim.aram, 0x80);
    if (sl_dst != 0xCAFE || sl_ld != 0x1005) {
        std::printf("T1 FAIL: SL mismatch: dst=0x%04X (exp CAFE) ld=0x%04X (exp 1005)\n", sl_dst, sl_ld);
        err++;
    }
    if (al_wr != 0x1234 || al_ld != 0xBEEF) {
        std::printf("T1 FAIL: ar0==ar3 alias mismatch: wr=0x%04X (exp 1234) ld=0x%04X (exp BEEF)\n", al_wr, al_ld);
        err++;
    }
    if (ar_wr != 0xA55A) {
        std::printf("T1 FAIL: 0xFFD3 raw ARAM write via LS mismatch: got 0x%04X (exp A55A)\n", ar_wr);
        err++;
    }

    if (err == 0) {
        std::printf("T1 PASS: LS*/SL* 80-word BLOOP src intact, dst written, SL ok, ar0==ar3 ok, 0xFFD3 ARAM ok\n");
        return true;
    }
    return false;
}

// ============================================================================
// T2: LSRN/ASRN Shift Direction & Full 16-bit Signed Shift Count
// ============================================================================
static bool run_t2_shifts(AudioSim& sim) {
    sim.reset();
    const uint32_t MEM_OUT = 0x00011000;
    DspAsm a;
    a.lri(R_CR, 0x00FF);
    a.set16();

    auto store_ac0 = [&](uint16_t base_addr) {
        a.sr(base_addr + 0, R_AC0H);
        a.sr(base_addr + 1, R_AC0M);
        a.sr(base_addr + 2, R_AC0L);
    };

    // Case 0: ASRN negative shift -4 on negative ac0 = 0xFF_8000_0000 (-32768 << 16)
    // Expected: arithmetic right shift by 4 -> 0xFF_F800_0000 (-2048 << 16), NO clipping!
    a.lri(R_AC0H, 0x00FF); a.lri(R_AC0M, 0x8000); a.lri(R_AC0L, 0x0000);
    a.lri(R_AC1M, (uint16_t)-4);
    a.asrn();
    store_ac0(0x0100);

    // Case 1: ASRN positive shift +4 on ac0 = 0x00_0123_4567
    // Expected: left shift by 4 -> 0x00_1234_5670
    a.lri(R_AC0H, 0x0000); a.lri(R_AC0M, 0x0123); a.lri(R_AC0L, 0x4567);
    a.lri(R_AC1M, 4);
    a.asrn();
    store_ac0(0x0103);

    // Case 2: LSRN negative shift -4 on ac0 = 0xFF_8000_0000
    // Expected: logical right shift by 4 -> 0x0F_F800_0000
    a.lri(R_AC0H, 0x00FF); a.lri(R_AC0M, 0x8000); a.lri(R_AC0L, 0x0000);
    a.lri(R_AC1M, (uint16_t)-4);
    a.lsrn();
    store_ac0(0x0106);

    // Case 3: ASRN shift = -128 (0xFF80) on negative ac0 = 0xFF_8000_0000
    // Expected: sign-fill 0xFF_FFFF_FFFF (NOT 7-bit wrap to 0!)
    a.lri(R_AC0H, 0x00FF); a.lri(R_AC0M, 0x8000); a.lri(R_AC0L, 0x0000);
    a.lri(R_AC1M, (uint16_t)-128);
    a.asrn();
    store_ac0(0x0109);

    // Case 4: LSRN shift = -128 (0xFF80) on ac0 = 0xFF_8000_0000
    // Expected: 0x00_0000_0000
    a.lri(R_AC0H, 0x00FF); a.lri(R_AC0M, 0x8000); a.lri(R_AC0L, 0x0000);
    a.lri(R_AC1M, (uint16_t)-128);
    a.lsrn();
    store_ac0(0x010C);

    // Case 5: ASRN shift = +40 on ac0 = 0x00_1234_5678 -> 0x00_0000_0000
    a.lri(R_AC0H, 0x0000); a.lri(R_AC0M, 0x1234); a.lri(R_AC0L, 0x5678);
    a.lri(R_AC1M, 40);
    a.asrn();
    store_ac0(0x010F);

    // Case 6: ASR $ac0, #0 (sh6==0 -> shift right 64 -> sign-fill) on negative ac0
    a.lri(R_AC0H, 0x00FF); a.lri(R_AC0M, 0x8000); a.lri(R_AC0L, 0x0001);
    a.asr(0, 0);
    store_ac0(0x0112);

    // Case 7: LSR $ac0, #0 (sh6==0 -> shift right 64 -> 0)
    a.lri(R_AC0H, 0x00FF); a.lri(R_AC0M, 0x8000); a.lri(R_AC0L, 0x0001);
    a.lsr(0, 0);
    store_ac0(0x0115);

    a.emit_dma_dram(true, 0x0100, MEM_OUT, 64);
    a.emit_send_mail(0x2222, 0x0002);
    a.halt();

    sim.load_irom(a.code);
    sim.start_dsp_irom();
    uint32_t mail = 0;
    if (!sim.wait_dsp_mail(mail) || mail != 0x22220002) {
        std::printf("T2 FAIL: timeout or bad mail 0x%08X\n", mail);
        return false;
    }

    auto read_ac = [&](int idx) -> uint64_t {
        uint16_t h = sim.read_be16(sim.mem1, MEM_OUT + (idx * 3 + 0) * 2) & 0xFF;
        uint16_t m = sim.read_be16(sim.mem1, MEM_OUT + (idx * 3 + 1) * 2);
        uint16_t l = sim.read_be16(sim.mem1, MEM_OUT + (idx * 3 + 2) * 2);
        return (uint64_t(h) << 32) | (uint64_t(m) << 16) | l;
    };

    const uint64_t exp[8] = {
        0xFFF8000000ULL, // ASRN -4 on 0xFF80000000
        0x0012345670ULL, // ASRN +4 on 0x0001234567
        0x0FF8000000ULL, // LSRN -4 on 0xFF80000000
        0xFFFFFFFFFFULL, // ASRN -128 on 0xFF80000000
        0x0000000000ULL, // LSRN -128 on 0xFF80000000
        0x0000000000ULL, // ASRN +40
        0xFFFFFFFFFFULL, // ASR #0 on negative
        0x0000000000ULL, // LSR #0
    };
    int err = 0;
    for (int i = 0; i < 8; i++) {
        uint64_t got = read_ac(i);
        if (got != exp[i]) {
            std::printf("T2 FAIL: case %d got 0x%010llX exp 0x%010llX\n",
                        i, (unsigned long long)got, (unsigned long long)exp[i]);
            err++;
        }
    }
    if (err == 0) {
        std::printf("T2 PASS: LSRN/ASRN (+4,-4,-128,+40) & LSR/ASR (#0) exact 40-bit results\n");
        return true;
    }
    return false;
}

// ============================================================================
// T3: XORC (0x3080), ANDC (0x3C00), ORC (0x3E00) Exact Decode
// ============================================================================
static bool run_t3_bitwise(AudioSim& sim) {
    sim.reset();
    const uint32_t MEM_OUT = 0x00012000;
    DspAsm a;
    a.lri(R_CR, 0x00FF);
    a.set16();

    // XORC: 0xAA55 ^ 0x0FF0 = 0xA5A5
    a.lri(R_AC0M, 0xAA55); a.lri(R_AC1M, 0x0FF0);
    a.xorc(0);
    a.sr(0x0100, R_AC0M);

    // ANDC: 0xAA55 & 0x0FF0 = 0x0A50
    a.lri(R_AC0M, 0xAA55); a.lri(R_AC1M, 0x0FF0);
    a.andc(0);
    a.sr(0x0101, R_AC0M);

    // ORC: 0xAA55 | 0x0FF0 = 0xAFF5
    a.lri(R_AC0M, 0xAA55); a.lri(R_AC1M, 0x0FF0);
    a.orc(0);
    a.sr(0x0102, R_AC0M);

    a.emit_dma_dram(true, 0x0100, MEM_OUT, 32);
    a.emit_send_mail(0x3333, 0x0003);
    a.halt();

    sim.load_irom(a.code);
    sim.start_dsp_irom();
    uint32_t mail = 0;
    if (!sim.wait_dsp_mail(mail) || mail != 0x33330003) {
        std::printf("T3 FAIL: timeout or bad mail 0x%08X\n", mail);
        return false;
    }

    uint16_t r_xor = sim.read_be16(sim.mem1, MEM_OUT + 0);
    uint16_t r_and = sim.read_be16(sim.mem1, MEM_OUT + 2);
    uint16_t r_or  = sim.read_be16(sim.mem1, MEM_OUT + 4);
    if (r_xor == 0xA5A5 && r_and == 0x0A50 && r_or == 0xAFF5) {
        std::printf("T3 PASS: XORC=0x%04X, ANDC=0x%04X, ORC=0x%04X\n", r_xor, r_and, r_or);
        return true;
    }
    std::printf("T3 FAIL: XORC=0x%04X(exp A5A5) ANDC=0x%04X(exp 0A50) ORC=0x%04X(exp AFF5)\n",
                r_xor, r_and, r_or);
    return false;
}

// ============================================================================
// T4: MULC* / MADDC / MSUBC SET40 Saturation
// ============================================================================
static bool run_t4_mulc_set40(AudioSim& sim) {
    sim.reset();
    const uint32_t MEM_OUT = 0x00013000;
    DspAsm a;
    a.lri(R_CR, 0x00FF);
    a.m2();    // fractional x2 mode (standard audio)
    a.set40(); // enable SET40 saturation!

    // Construct $ac0 = 40'h00_8000_0000 (+32768, exceeds signed 16-bit +32767!)
    a.lri(R_AC0M, 0x7FFF);
    a.emit2(0x0200, 0x0001); // ADDI $ac0.m, 1 -> ac0 = 0x00_8000_0000
    a.lri(R_AX0H, 0x4000);   // +0.5 in Q15

    // 1) MULC $ac0.m, $ax0.h: in SET40, ac0.m saturates to +32767 (0x7FFF).
    //    Product (M2 x2) = 2 * 0x7FFF * 0x4000 = 0x3FFF_8000 (POSITIVE! Without SET40 it would be -0x4000_0000!)
    a.mulc(0, 0);
    a.movp(1); // ac1 = prod
    a.sr(0x0100, R_AC1H);
    a.sr(0x0101, R_AC1M);
    a.sr(0x0102, R_AC1L);

    // 2) MADDC $ac0.m, $ax0.h: prod += +0x3FFF_8000 -> 0x7FFF_0000 (still POSITIVE)
    a.maddc(0, 0);
    a.movp(1);
    a.sr(0x0103, R_AC1H);
    a.sr(0x0104, R_AC1M);
    a.sr(0x0105, R_AC1L);

    // 3) MSUBC $ac0.m, $ax0.h: prod -= +0x3FFF_8000 -> back to 0x3FFF_8000
    a.msubc(0, 0);
    a.movp(1);
    a.sr(0x0106, R_AC1H);
    a.sr(0x0107, R_AC1M);
    a.sr(0x0108, R_AC1L);

    a.emit_dma_dram(true, 0x0100, MEM_OUT, 32);
    a.emit_send_mail(0x4444, 0x0004);
    a.halt();

    sim.load_irom(a.code);
    sim.start_dsp_irom();
    uint32_t mail = 0;
    if (!sim.wait_dsp_mail(mail) || mail != 0x44440004) {
        std::printf("T4 FAIL: timeout or bad mail 0x%08X\n", mail);
        return false;
    }

    auto read_ac = [&](int idx) -> uint64_t {
        uint16_t h = sim.read_be16(sim.mem1, MEM_OUT + (idx * 3 + 0) * 2) & 0xFF;
        uint16_t m = sim.read_be16(sim.mem1, MEM_OUT + (idx * 3 + 1) * 2);
        uint16_t l = sim.read_be16(sim.mem1, MEM_OUT + (idx * 3 + 2) * 2);
        return (uint64_t(h) << 32) | (uint64_t(m) << 16) | l;
    };

    uint64_t r_mulc  = read_ac(0);
    uint64_t r_maddc = read_ac(1);
    uint64_t r_msubc = read_ac(2);
    if (r_mulc == 0x003FFF8000ULL && r_maddc == 0x007FFF0000ULL && r_msubc == 0x003FFF8000ULL) {
        std::printf("T4 PASS: MULC=0x%010llX, MADDC=0x%010llX, MSUBC=0x%010llX (SET40 saturated)\n",
                    (unsigned long long)r_mulc, (unsigned long long)r_maddc, (unsigned long long)r_msubc);
        return true;
    }
    std::printf("T4 FAIL: MULC=0x%010llX MADDC=0x%010llX MSUBC=0x%010llX\n",
                (unsigned long long)r_mulc, (unsigned long long)r_maddc, (unsigned long long)r_msubc);
    return false;
}

// ============================================================================
// T5: Accelerator ADPCM -> PCM16 (0x000A) & PCM8 (0x0019) + ARAM bit-24 Mask
// ============================================================================
static bool run_t5_accelerator(AudioSim& sim) {
    sim.reset();
    sim.aram_bit24_violation = false;
    const uint32_t MEM_OUT = 0x00014000;

    // Populate ARAM:
    // 0x000000: ADPCM block (pred=0x02 -> c_idx=0, scale=4; nibbles=0x7F, 0x35)
    sim.aram[0] = 0x02; sim.aram[1] = 0x7F; sim.aram[2] = 0x35; sim.aram[3] = 0x00;
    // 0x000100: PCM16 samples: +12345 (0x3039), -20000 (0xB1E0), 0x7FFF, 0x8000
    sim.write_be16(sim.aram, 0x100, 0x3039);
    sim.write_be16(sim.aram, 0x102, 0xB1E0);
    sim.write_be16(sim.aram, 0x104, 0x7FFF);
    sim.write_be16(sim.aram, 0x106, 0x8000);
    // 0x000200: PCM8 signed samples: +127 (0x7F), -128 (0x80), -64 (0xC0), -1 (0xFF)
    sim.aram[0x200] = 0x7F;
    sim.aram[0x201] = 0x80;
    sim.aram[0x202] = 0xC0;
    sim.aram[0x203] = 0xFF;

    DspAsm a;
    a.lri(R_CR, 0x00FF);
    a.set16();

    // 1) Set large ADPCM coefficients & history, decode 2 ADPCM nibbles to pollute acc_yn1/acc_yn2/acc_coef
    a.si(0xA0, 0x0700); // coef0 c1 = +1792
    a.si(0xA1, 0xFC00); // coef0 c2 = -1024
    a.si(0xD1, 0x0000); // ACFMT = ADPCM
    a.si(0xD4, 0x0000); a.si(0xD5, 0x0002); // ACSA = nibble 2
    a.si(0xD6, 0x0000); a.si(0xD7, 0x000F); // ACEA
    a.si(0xD8, 0x0000); a.si(0xD9, 0x0002); // ACCA = nibble 2
    a.si(0xDA, 0x0004); // PRED_SCALE = c_idx 0, scale=16
    a.si(0xDB, 0x2000); // YN1 = +8192
    a.si(0xDC, 0x1000); // YN2 = +4096 (also clears acc_reads_stopped)
    a.lrs(R_AX0H, 0xDD); // ADPCM read 1
    a.lrs(R_AX0H, 0xDD); // ADPCM read 2

    // 2) Switch immediately to PCM16 (ACFMT=0x000A) WITH bit 24 set in byte address!
    //    For PCM16, byte_off = curr << 1, so curr = 0x0080_0080 -> byte_off = 0x0100_0100 (bit 24 == 1!),
    //    which MUST mask bit 24 to 0 -> ARAM byte 0x000100!
    a.si(0xD1, 0x000A); // PCM16
    a.si(0xD4, 0x0080); a.si(0xD5, 0x0080);
    a.si(0xD6, 0x0080); a.si(0xD7, 0x0090);
    a.si(0xD8, 0x0080); a.si(0xD9, 0x0080);
    a.si(0xDC, 0x1000); // leave YN2 non-zero & ensure reads enabled!
    a.lrs(R_AC0M, 0xDD); a.sr(0x0100, R_AC0M);
    a.lrs(R_AC0M, 0xDD); a.sr(0x0101, R_AC0M);
    a.lrs(R_AC0M, 0xDD); a.sr(0x0102, R_AC0M);
    a.lrs(R_AC0M, 0xDD); a.sr(0x0103, R_AC0M);

    // 3) Switch immediately to PCM8 (ACFMT=0x0019) WITH bit 24 set in byte address!
    //    For PCM8, byte_off = curr, so curr = 0x0100_0200 -> byte_off[24] == 1,
    //    which MUST mask bit 24 to 0 -> ARAM byte 0x000200!
    a.si(0xD1, 0x0019); // PCM8
    a.si(0xD4, 0x0100); a.si(0xD5, 0x0200);
    a.si(0xD6, 0x0100); a.si(0xD7, 0x0210);
    a.si(0xD8, 0x0100); a.si(0xD9, 0x0200);
    a.si(0xDC, 0x1000); // non-zero YN2
    a.lrs(R_AC0M, 0xDD); a.sr(0x0104, R_AC0M);
    a.lrs(R_AC0M, 0xDD); a.sr(0x0105, R_AC0M);
    a.lrs(R_AC0M, 0xDD); a.sr(0x0106, R_AC0M);
    a.lrs(R_AC0M, 0xDD); a.sr(0x0107, R_AC0M);

    a.emit_dma_dram(true, 0x0100, MEM_OUT, 32);
    a.emit_send_mail(0x5555, 0x0005);
    a.halt();

    sim.load_irom(a.code);
    sim.start_dsp_irom();
    uint32_t mail = 0;
    if (!sim.wait_dsp_mail(mail) || mail != 0x55550005) {
        std::printf("T5 FAIL: timeout or bad mail 0x%08X\n", mail);
        return false;
    }

    const uint16_t exp[8] = {
        0x3039, 0xB1E0, 0x7FFF, 0x8000, // PCM16 exact
        0x7F00, 0x8000, 0xC000, 0xFF00  // PCM8 signed << 8 exact
    };
    int err = 0;
    for (int i = 0; i < 8; i++) {
        uint16_t got = sim.read_be16(sim.mem1, MEM_OUT + i * 2);
        if (got != exp[i]) {
            std::printf("T5 FAIL: sample[%d] got 0x%04X exp 0x%04X\n", i, got, exp[i]);
            err++;
        }
    }
    if (sim.aram_bit24_violation) {
        std::printf("T5 FAIL: dma_addr[24] was 1 on ARAM access (MemCard alias!)\n");
        err++;
    }
    if (err == 0) {
        std::printf("T5 PASS: PCM16/PCM8 zero IIR leakage, signed PCM8 exact, dma_addr[24]==0\n");
        return true;
    }
    return false;
}

// ============================================================================
// T6: Startup AIDINT (0->1) + 64-Subframe 320B Multi-Buffer Audio Streaming
//     with Lag-80 (32kHz) / Lag-120 (48kHz) Autocorrelation & Spectral Check
// ============================================================================
static double compute_autocorr(const std::vector<int16_t>& x, int lag) {
    if ((int)x.size() <= lag + 16) return 1.0;
    double mean = 0.0;
    for (int16_t s : x) mean += s;
    mean /= x.size();
    double num = 0.0, den0 = 0.0, den1 = 0.0;
    for (size_t i = 0; i + lag < x.size(); i++) {
        double a = x[i] - mean;
        double b = x[i + lag] - mean;
        num  += a * b;
        den0 += a * a;
        den1 += b * b;
    }
    if (den0 < 1e-9 || den1 < 1e-9) return 1.0;
    return num / std::sqrt(den0 * den1);
}

static double compute_spectral_corr(const std::vector<int16_t>& x) {
    // Compare magnitude spectrum (bins 1..128) of first half vs second half
    size_t half = x.size() / 2;
    size_t N = std::min<size_t>(half, 2048);
    std::vector<double> m1(128, 0.0), m2(128, 0.0);
    for (int k = 1; k <= 128; k++) {
        double r1 = 0, i1 = 0, r2 = 0, i2 = 0;
        double w = 2.0 * M_PI * k / (double)N;
        for (size_t n = 0; n < N; n++) {
            double c = std::cos(w * n), s = std::sin(w * n);
            r1 += x[n] * c;        i1 -= x[n] * s;
            r2 += x[half + n] * c; i2 -= x[half + n] * s;
        }
        m1[k - 1] = std::sqrt(r1 * r1 + i1 * i1);
        m2[k - 1] = std::sqrt(r2 * r2 + i2 * i2);
    }
    double num = 0, d1 = 0, d2 = 0;
    for (int k = 0; k < 128; k++) {
        num += m1[k] * m2[k];
        d1  += m1[k] * m1[k];
        d2  += m2[k] * m2[k];
    }
    if (d1 < 1e-9 || d2 < 1e-9) return 1.0;
    return num / std::sqrt(d1 * d2);
}

static bool run_t6_streaming(AudioSim& sim) {
    sim.reset();
    sim.cap_l.clear();
    sim.cap_r.clear();
    sim.capture_audio = false;

    constexpr int NUM_SUBFRAMES = 64;
    constexpr int SAMPLES_PER_SUBFRAME = 80; // 320 bytes = 10 x 32B AI DMA blocks
    constexpr int TOTAL_SAMPLES = NUM_SUBFRAMES * SAMPLES_PER_SUBFRAME; // 5120 @ 32 kHz
    const uint32_t DAC_BUFS[3] = {0x00020000, 0x00020200, 0x00020400};

    // 1) Fill ARAM (starting at byte 0x0000) with swept multi-harmonic PCM16 waveform (300 Hz -> 1100 Hz)
    //    Stored as 16-bit mono samples in ARAM; mini-Zelda uCode reads via Accelerator, scales via ASRN (-1),
    //    applies MULC (SET40) volume, mixes into DRAM via LS, and DMAs 320B stereo to MEM1!
    double phase = 0.0;
    for (int i = 0; i < TOTAL_SAMPLES + 256; i++) {
        double t = (double)i / 32000.0;
        double f = 300.0 + 800.0 * ((double)i / (double)TOTAL_SAMPLES);
        phase += 2.0 * M_PI * f / 32000.0;
        double val = 22000.0 * (0.7 * std::sin(phase) + 0.3 * std::sin(2.3 * phase + 0.5));
        int16_t s = (int16_t)std::lround(val);
        sim.write_be16(sim.aram, (uint32_t)(i * 2), (uint16_t)s);
    }

    // Pre-fill DRAM stereo mix buffer via MEM1 zeros
    for (int b = 0; b < 3; b++) {
        for (int i = 0; i < 320; i += 4) sim.write_be32(sim.mem1, DAC_BUFS[b] + i, 0);
    }

    // 2) Build Mini-Zelda DSP uCode:
    //    Protocol per subframe:
    //      CPU sends mail1 = (0xA000 << 16) | aram_word_offset_lo16
    //      CPU sends mail2 = (mem1_dst_hi16 << 16) | mem1_dst_lo16
    //      DSP:
    //        - Sets Accelerator PCM16 at acc_curr = aram_word_offset_lo16
    //        - Loops 80 times using BLOOPI + Accelerator (0xFFDD) + ASRN (-1) + MULC (SET40) + LS into DRAM 0x0200..0x029F (L, R pairs)
    //        - DMAs 320 bytes from DRAM 0x0200 -> MEM1[mem1_dst]
    //        - Raises DSPINT (0xFFFB = 1) and loops waiting for next subframe mail!
    DspAsm a;
    a.lri(R_CR, 0x00FF);
    a.m2();
    a.set40();
    a.lri(R_AX0H, 0x6000); // volume = 0.75 in Q15 (with M2 x2)

    uint16_t main_loop = a.pc();
    // Wait mail1 (aram word offset)
    uint16_t w1 = a.pc();
    a.lrs(R_AC0M, 0xFE);
    a.andf(0, 0x8000);
    a.jlz(w1);
    a.lrs(R_AX1L, 0xFF); // ax1.l = aram word offset (clears cpu_mbox_valid)

    // Wait mail2 (mem1 dst addr: hi in 0xFE[14:0], lo in 0xFF)
    uint16_t w2 = a.pc();
    a.lrs(R_AC0M, 0xFE);
    a.andf(0, 0x8000);
    a.jlz(w2);
    a.lr(R_IX0, 0xFFFE); // ix0 = mem1_hi (bit 15 set, masked by reg_dsmah[8:0]!)
    a.lr(R_IX1, 0xFFFF); // ix1 = mem1_lo (clears cpu_mbox_valid)

    // Configure Accelerator PCM16
    a.si(0xD1, 0x000A); // PCM16
    a.si(0xD4, 0x0000); a.si(0xD5, 0x0000);
    a.si(0xD6, 0x000F); a.si(0xD7, 0xFFFF);
    a.si(0xD8, 0x0000);
    a.sr(0xFFD9, R_AX1L); // ACCAL = aram word offset
    a.si(0xDC, 0x0000);   // clear acc_reads_stopped

    // Mix 80 stereo samples into DRAM 0x0200..0x029F (160 words = 320 bytes):
    // Use AR3 = 0x0200 (store ptr), AR0 = 0x0100 (dummy scratch load ptr for LS!)
    a.lri(R_AR0, 0x0100);
    a.lri(R_AR3, 0x0200);
    a.lri(R_AC1M, (uint16_t)-1); // negative shift -1 for ASRN (attenuate by 2x, NOT clip!)

    uint16_t bl_idx = (uint16_t)a.code.size();
    a.bloopi(80, 0); // patched below
    a.lrs(R_AC0M, 0xDD);         // read PCM16 sample from ARAM via Accelerator (SET40 sign-extends!)
    a.asrn();                    // shift right by 1 (attenuate!)
    a.mulc(0, 0);                // prod = sat(ac0.m) * ax0.h (0.75)
    a.movp(0);                   // ac0 = scaled sample
    a.nx(ext_ls_sl(1, false, false, false, 0)); // LS $ax1.l, $ac0.m: store L -> @ar3++, load @ar0++ -> ax1.l
    uint16_t bl_end = a.pc();
    a.nx(ext_ls_sl(1, false, false, false, 0)); // LS $ax1.l, $ac0.m: store R -> @ar3++, load @ar0++ -> ax1.l
    a.code[bl_idx + 1] = bl_end;

    // DMA 320 bytes from DRAM 0x0200 -> MEM1[ix0:ix1]
    a.si(0xC9, 0x0001); // DRAM -> MEM1
    a.si(0xCD, 0x0200);
    a.sr(0xFFCE, R_IX0);
    a.sr(0xFFCF, R_IX1);
    a.si(0xCB, 320);
    uint16_t wd = a.pc();
    a.lrs(R_AC0M, 0xC9);
    a.andf(0, 0x0004);
    a.jlnz(wd);

    // Signal DSPINT (0xFFFB = 1)
    a.si(0xFB, 0x0001);
    a.jmp(main_loop);

    sim.load_irom(a.code);
    sim.start_dsp_irom();

    // Configure flipper_ai for 32 kHz (AICR bit 6 = 1)
    sim.ai_wr(0x00, 0x00000040);

    // 3) Check startup AIDINT on 0 -> 1 AI DMA enable!
    uint16_t csr_before = sim.dsp_rd(0x0A);
    if (csr_before & 0x0008) {
        std::printf("T6 FAIL: AIDINT already set before AI DMA enable (CSR=0x%04X)\n", csr_before);
        return false;
    }

    sim.dsp_wr(0x30, (DAC_BUFS[0] >> 16) & 0xFFFF);
    sim.dsp_wr(0x32, DAC_BUFS[0] & 0xFFFF);
    sim.dsp_wr(0x36, 0x800A); // Enable AI DMA, 10 blocks = 320 bytes = 80 samples!
    sim.tick();
    sim.tick();

    uint16_t csr_after = sim.dsp_rd(0x0A);
    if (!(csr_after & 0x0008)) {
        std::printf("T6 FAIL: Startup AIDINT did NOT fire on 0->1 AI DMA enable! (CSR=0x%04X)\n", csr_after);
        return false;
    }

    // 4) Run 64+ subframes: on every AIDINT, rotate AI_DMA_START to next buffer & kick DSP uCode
    sim.capture_audio = true;
    int aidint_cnt = 0;
    int dspint_cnt = 0;
    int next_buf = 1;
    int aram_word_off = 0;
    bool dsp_busy = false;
    uint32_t pending_mem_dst = 0;
    std::set<uint64_t> unique_buf_hashes;

    auto hash_buf = [&](uint32_t addr) -> uint64_t {
        uint64_t h = 1469598103934665603ULL;
        for (int i = 0; i < 320; i++) {
            h ^= sim.mem1[addr + i];
            h *= 1099511628211ULL;
        }
        return h;
    };

    const int MAX_CYC = 1200000;
    for (int cyc = 0; cyc < MAX_CYC && (int)sim.cap_l.size() < TOTAL_SAMPLES + 160; cyc++) {
        sim.tick();
        if (sim.dut->dsp_irq) {
            uint16_t csr = sim.dsp_rd(0x0A);
            if (csr & 0x0080) { // DSPINT
                // Clear DSPINT W1C (keep masks enabled!)
                sim.dsp_wr(0x0A, 0x01D0); // DSPINT W1C (bit7) + masks (bits 4,6,8)
                dspint_cnt++;
                dsp_busy = false;
                unique_buf_hashes.insert(hash_buf(pending_mem_dst));
            }
            if (csr & 0x0008) { // AIDINT
                // Clear AIDINT W1C
                sim.dsp_wr(0x0A, 0x0158); // AIDINT W1C (bit3) + masks (bits 4,6,8)
                aidint_cnt++;
                uint32_t play_buf = DAC_BUFS[next_buf];
                uint32_t render_buf = DAC_BUFS[(next_buf + 1) % 3];
                next_buf = (next_buf + 1) % 3;

                // Point AI DMA shadow start to play_buf (which DSP just finished rendering!)
                sim.dsp_wr(0x30, (play_buf >> 16) & 0xFFFF);
                sim.dsp_wr(0x32, play_buf & 0xFFFF);

                // Kick DSP to render next 80 samples into render_buf
                if (!dsp_busy) {
                    dsp_busy = true;
                    pending_mem_dst = render_buf;
                    sim.send_cpu_mail(0xA0000000u | (uint32_t)(aram_word_off & 0xFFFF));
                    // Wait a few cycles for DSP to consume mail1 before sending mail2
                    for (int w = 0; w < 200; w++) {
                        sim.tick();
                        if (!(sim.dsp_rd(0x00) & 0x8000)) break;
                    }
                    sim.send_cpu_mail(render_buf);
                    aram_word_off += SAMPLES_PER_SUBFRAME;
                }
            }
        }
    }

    // Discard first 2 startup silent buffers (160 samples) before evaluating live audio
    if ((int)sim.cap_l.size() < TOTAL_SAMPLES + 160) {
        std::printf("T6 FAIL: captured only %zu samples (expected >= %d), aidint=%d dspint=%d\n",
                    sim.cap_l.size(), TOTAL_SAMPLES + 160, aidint_cnt, dspint_cnt);
        return false;
    }
    std::vector<int16_t> pcm32(sim.cap_l.begin() + 160, sim.cap_l.begin() + 160 + TOTAL_SAMPLES);

    // Exact 2:3 linear resampler (32 kHz -> 48 kHz) matching ag_gc_host.c
    std::vector<int16_t> pcm48;
    pcm48.reserve((pcm32.size() * 3) / 2);
    for (size_t i = 0; i + 1 < pcm32.size(); i += 2) {
        int32_t s0 = pcm32[i];
        int32_t s1 = pcm32[i + 1];
        int32_t s2 = (i + 2 < pcm32.size()) ? pcm32[i + 2] : s1;
        pcm48.push_back((int16_t)s0);
        pcm48.push_back((int16_t)((s0 + 2 * s1) / 3));
        pcm48.push_back((int16_t)((2 * s1 + s2) / 3));
    }

    int32_t peak_abs = 0;
    for (int16_t s : pcm32) {
        int32_t a_v = std::abs((int32_t)s);
        if (a_v > peak_abs) peak_abs = a_v;
    }
    double ac80  = compute_autocorr(pcm32, 80);
    double ac120 = compute_autocorr(pcm48, 120);
    double scorr = compute_spectral_corr(pcm32);

    bool ok = true;
    if (peak_abs < 2000 || peak_abs > 28000) {
        std::printf("T6 FAIL: peak_abs=%d out of [2000, 28000]\n", peak_abs);
        ok = false;
    }
    if (std::fabs(ac80) >= 0.70 || std::fabs(ac120) >= 0.70) {
        std::printf("T6 FAIL: repeating buzz detected! ac80=%.4f ac120=%.4f\n", ac80, ac120);
        ok = false;
    }
    if (scorr >= 0.85) {
        std::printf("T6 FAIL: static spectrum! spectral_corr=%.4f\n", scorr);
        ok = false;
    }
    if (aidint_cnt < 64 || dspint_cnt < 64 || (int)unique_buf_hashes.size() < 64) {
        std::printf("T6 FAIL: IRQ/buffer accounting aidint=%d dspint=%d unique_bufs=%zu\n",
                    aidint_cnt, dspint_cnt, unique_buf_hashes.size());
        ok = false;
    }
    if (ok) {
        std::printf("T6 PASS: startup AIDINT=1, aidint=%d, dspint=%d, unique_bufs=%zu, peak=%d, ac80=%.4f, ac120=%.4f, spec_corr=%.4f\n",
                    aidint_cnt, dspint_cnt, unique_buf_hashes.size(), peak_abs, ac80, ac120, scorr);
    }
    return ok;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    AudioSim sim;

    int pass = 0, total = 6;
    if (run_t1_ls_sl(sim))       pass++;
    if (run_t2_shifts(sim))      pass++;
    if (run_t3_bitwise(sim))     pass++;
    if (run_t4_mulc_set40(sim))  pass++;
    if (run_t5_accelerator(sim)) pass++;
    if (run_t6_streaming(sim))   pass++;

    std::printf("\n=== Phase 13 Audio/DSP Suite: %d/%d PASSED ===\n", pass, total);
    return (pass == total) ? 0 : 1;
}
