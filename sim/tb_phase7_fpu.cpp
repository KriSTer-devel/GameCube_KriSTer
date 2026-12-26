// tb_phase7_fpu.cpp — Phase 7 FPU & Dolphin OS Lazy FPU Context Switch (MSR[FP]=0 -> 0x0800) Regression Test
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "verilated.h"
#include "Vgamecube_top.h"

static constexpr uint32_t DDR_MEM1_BASE = 0x40000000u;
static constexpr uint32_t MEM1_SIZE     = 2u * 1024u * 1024u;

struct AxiMem {
    std::vector<uint8_t> mem;
    struct Port {
        bool ar_pend = false, aw_pend = false, w_pend = false, b_pend = false;
        uint32_t ar_addr = 0, aw_addr = 0;
        uint64_t w_data = 0;
        uint8_t  w_strb = 0;
    } p_cpu, p_gx, p_dma;

    AxiMem() : mem(MEM1_SIZE, 0) {}

    void wr_be32(uint32_t off, uint32_t v) {
        mem[off + 0] = (v >> 24) & 0xFF;
        mem[off + 1] = (v >> 16) & 0xFF;
        mem[off + 2] = (v >>  8) & 0xFF;
        mem[off + 3] = (v >>  0) & 0xFF;
    }
    uint32_t rd_be32(uint32_t off) const {
        return (uint32_t(mem[off]) << 24) | (uint32_t(mem[off+1]) << 16) |
               (uint32_t(mem[off+2]) << 8) | uint32_t(mem[off+3]);
    }

    void tick_one(Port& p,
        uint8_t& arready, uint8_t arvalid, uint32_t araddr, uint8_t& rvalid, uint64_t& rdata, uint8_t& rresp, uint8_t& rlast, uint8_t rready,
        uint8_t& awready, uint8_t awvalid, uint32_t awaddr, uint8_t& wready, uint8_t wvalid, uint64_t wdata, uint8_t wstrb,
        uint8_t& bvalid, uint8_t& bresp, uint8_t bready) {
        arready = !p.ar_pend;
        if (arvalid && arready) { p.ar_pend = true; p.ar_addr = araddr; }
        if (p.ar_pend) {
            uint64_t d = 0;
            uint32_t off = (p.ar_addr - DDR_MEM1_BASE) & ~7u;
            if (p.ar_addr >= DDR_MEM1_BASE && off + 8 <= MEM1_SIZE)
                for (int i = 0; i < 8; ++i) d |= (uint64_t(mem[off + i]) << (i * 8));
            rvalid = 1; rdata = d; rresp = 0; rlast = 1;
            if (rready) p.ar_pend = false;
        } else { rvalid = 0; rdata = 0; rresp = 0; rlast = 0; }

        awready = !p.aw_pend && !p.b_pend;
        wready  = !p.w_pend  && !p.b_pend;
        if (awvalid && awready) { p.aw_pend = true; p.aw_addr = awaddr; }
        if (wvalid && wready)   { p.w_pend = true; p.w_data = wdata; p.w_strb = wstrb; }
        if (p.aw_pend && p.w_pend) {
            uint32_t off = (p.aw_addr - DDR_MEM1_BASE) & ~7u;
            if (p.aw_addr >= DDR_MEM1_BASE && off + 8 <= MEM1_SIZE)
                for (int i = 0; i < 8; ++i)
                    if (p.w_strb & (1u << i)) mem[off + i] = (p.w_data >> (i * 8)) & 0xFF;
            p.aw_pend = false; p.w_pend = false; p.b_pend = true;
        }
        bvalid = p.b_pend ? 1 : 0; bresp = 0;
        if (p.b_pend && bready) p.b_pend = false;
    }

    void tick(Vgamecube_top* dut) {
        tick_one(p_cpu,
                 dut->m_axi_arready, dut->m_axi_arvalid, dut->m_axi_araddr,
                 dut->m_axi_rvalid,  dut->m_axi_rdata,   dut->m_axi_rresp, dut->m_axi_rlast, dut->m_axi_rready,
                 dut->m_axi_awready, dut->m_axi_awvalid, dut->m_axi_awaddr,
                 dut->m_axi_wready,  dut->m_axi_wvalid,  dut->m_axi_wdata, dut->m_axi_wstrb,
                 dut->m_axi_bvalid,  dut->m_axi_bresp,   dut->m_axi_bready);
        tick_one(p_gx,
                 dut->m_axi_gx_arready,  dut->m_axi_gx_arvalid,  dut->m_axi_gx_araddr,
                 dut->m_axi_gx_rvalid,   dut->m_axi_gx_rdata,    dut->m_axi_gx_rresp,  dut->m_axi_gx_rlast,  dut->m_axi_gx_rready,
                 dut->m_axi_gx_awready,  dut->m_axi_gx_awvalid,  dut->m_axi_gx_awaddr,
                 dut->m_axi_gx_wready,   dut->m_axi_gx_wvalid,   dut->m_axi_gx_wdata,  dut->m_axi_gx_wstrb,
                 dut->m_axi_gx_bvalid,   dut->m_axi_gx_bresp,    dut->m_axi_gx_bready);
        tick_one(p_dma,
                 dut->m_axi_dma_arready, dut->m_axi_dma_arvalid, dut->m_axi_dma_araddr,
                 dut->m_axi_dma_rvalid,  dut->m_axi_dma_rdata,   dut->m_axi_dma_rresp, dut->m_axi_dma_rlast, dut->m_axi_dma_rready,
                 dut->m_axi_dma_awready, dut->m_axi_dma_awvalid, dut->m_axi_dma_awaddr,
                 dut->m_axi_dma_wready,  dut->m_axi_dma_wvalid,  dut->m_axi_dma_wdata, dut->m_axi_dma_wstrb,
                 dut->m_axi_dma_bvalid,  dut->m_axi_dma_bresp,   dut->m_axi_dma_bready);
    }
};

// PowerPC instruction encoders
static inline uint32_t ADDI(int rd, int ra, int16_t imm)  { return (14u<<26)|(rd<<21)|(ra<<16)|(uint16_t(imm)); }
static inline uint32_t ADDIS(int rd, int ra, int16_t imm) { return (15u<<26)|(rd<<21)|(ra<<16)|(uint16_t(imm)); }
static inline uint32_t ORI(int ra, int rs, uint16_t imm)  { return (24u<<26)|(rs<<21)|(ra<<16)|imm; }
static inline uint32_t LWZ(int rd, int ra, int16_t imm)   { return (32u<<26)|(rd<<21)|(ra<<16)|(uint16_t(imm)); }
static inline uint32_t STW(int rs, int ra, int16_t imm)   { return (36u<<26)|(rs<<21)|(ra<<16)|(uint16_t(imm)); }
static inline uint32_t LFS(int frd, int ra, int16_t imm)  { return (48u<<26)|(frd<<21)|(ra<<16)|(uint16_t(imm)); }
static inline uint32_t LFD(int frd, int ra, int16_t imm)  { return (50u<<26)|(frd<<21)|(ra<<16)|(uint16_t(imm)); }
static inline uint32_t STFD(int frs, int ra, int16_t imm) { return (54u<<26)|(frs<<21)|(ra<<16)|(uint16_t(imm)); }
static inline uint32_t FCMPO(int crf, int fra, int frb)   { return (63u<<26)|((crf<<2)<<21)|(fra<<16)|(frb<<11)|(32u<<1); }
static inline uint32_t BC(int bo, int bi, int16_t bd)     { return (16u<<26)|(bo<<21)|(bi<<16)|(uint16_t(bd) & 0xFFFCu); }
static inline uint32_t B(int32_t li)                      { return (18u<<26)|(uint32_t(li) & 0x03FFFFFCu); }
static inline uint32_t CMPWI(int crf, int ra, int16_t im) { return (11u<<26)|((crf<<2)<<21)|(ra<<16)|(uint16_t(im)); }
static inline uint32_t ANDC(int ra, int rs, int rb)       { return (31u<<26)|(rs<<21)|(ra<<16)|(rb<<11)|(60u<<1); }
static inline uint32_t MFMSR(int rd)                      { return (31u<<26)|(rd<<21)|(83u<<1); }
static inline uint32_t MTMSR(int rs)                      { return (31u<<26)|(rs<<21)|(146u<<1); }
static inline uint32_t MFSPR(int rd, int spr)             { int s = ((spr & 31)<<5)|((spr>>5)&31); return (31u<<26)|(rd<<21)|(s<<11)|(339u<<1); }
static inline uint32_t MTSPR(int spr, int rs)             { int s = ((spr & 31)<<5)|((spr>>5)&31); return (31u<<26)|(rs<<21)|(s<<11)|(467u<<1); }
static inline uint32_t ISYNC()                            { return (19u<<26)|(150u<<1); }
static inline uint32_t RFI()                              { return (19u<<26)|(50u<<1); }
static inline uint32_t DCBZ_L(int ra, int rb)             { return (4u<<26)|(ra<<16)|(rb<<11)|(1014u<<1); }
static inline uint32_t PS_ADD(int fd, int fa, int fb)     { return (4u<<26)|(fd<<21)|(fa<<16)|(fb<<11)|(21u<<1); }
static inline uint32_t HALT()                             { return 0x0FE00000u; } // twi 31,0,0

struct Emitter {
    AxiMem& axi;
    uint32_t pc;
    Emitter(AxiMem& a, uint32_t start) : axi(a), pc(start) {}
    void emit(uint32_t w) { axi.wr_be32(pc, w); pc += 4; }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    AxiMem axi;

    // Constants in MEM1 @ 0x2300
    axi.wr_be32(0x2300, 0xF49DC5AEu); // -1.0e32f
    axi.wr_be32(0x2304, 0x749DC5AEu); // +1.0e32f
    axi.wr_be32(0x2308, 0xC83E6B21u); // -194988.515625f (WW actor->current.pos.x)
    axi.wr_be32(0x230C, 0x44DD78E1u); // +1771.77746582f (WW actor->current.pos.y)
    axi.wr_be32(0x2310, 0x4898AEB6u); // +312693.6875f   (WW actor->current.pos.z)
    axi.wr_be32(0x2314, 0x749DC5AEu); // +1.0e32f (boundary fail)
    axi.wr_be32(0x2318, 0x7FC00000u); // qNaN (fail)
    axi.wr_be32(0x231C, 0x7F800000u); // +Inf (fail)
    axi.wr_be32(0x2320, 0x00000000u); // 0.0f (Thread B clobber)
    axi.wr_be32(0x2324, 0x3F800000u); // 1.0f (Thread B clobber)

    // -------------------------------------------------------------------------
    // Install 0x00000800 Floating-Point Unavailable Handler (Dolphin OS lazy FPU)
    // -------------------------------------------------------------------------
    {
        Emitter h(axi, 0x0800);
        h.emit(ADDI(20, 0, 0));           // r20 = 0 (real mode base)
        h.emit(LWZ(21, 20, 0x2000));      // trap_cnt++
        h.emit(ADDI(21, 21, 1));
        h.emit(STW(21, 20, 0x2000));
        h.emit(MFSPR(22, 26));            // SRR0 -> 0x2004
        h.emit(STW(22, 20, 0x2004));
        h.emit(MFSPR(23, 27));            // SRR1 -> 0x2008
        h.emit(STW(23, 20, 0x2008));

        // Enable MSR[FP]=1 inside handler to execute stfd/lfd
        h.emit(MFMSR(22));
        h.emit(ORI(22, 22, 0x2000));
        h.emit(MTMSR(22));
        h.emit(ISYNC());

        // If cur_fpu_owner (0x2010) != 0, save f0..f2
        h.emit(LWZ(21, 20, 0x2010));
        h.emit(CMPWI(0, 21, 0));
        h.emit(BC(12, 2, 16));            // beq +16 (skip 3 stfd)
        h.emit(STFD(0, 21, 0));
        h.emit(STFD(1, 21, 8));
        h.emit(STFD(2, 21, 16));

        // Switch owner to cur_thread (0x2014) and restore f0..f2
        h.emit(LWZ(21, 20, 0x2014));
        h.emit(STW(21, 20, 0x2010));
        h.emit(LFD(0, 21, 0));
        h.emit(LFD(1, 21, 8));
        h.emit(LFD(2, 21, 16));

        // Set SRR1[FP]=1 and return to faulting FP instruction
        h.emit(ORI(23, 23, 0x2000));
        h.emit(MTSPR(27, 23));
        h.emit(RFI());
    }

    // -------------------------------------------------------------------------
    // Main Test Program @ 0x80003100
    // -------------------------------------------------------------------------
    {
        Emitter p(axi, 0x3100);
        p.emit(ADDIS(2, 0, -32768));      // r2 = 0x80000000
        p.emit(ADDI(10, 0, 0x2000));      // r10 = 0x2000 (MSR[FP] mask)

        // TEST 1: Exact f_op_actor.cpp:701 on valid WW actor pos (-194988.5, 1771.8, 312693.7)
        p.emit(ADDI(3, 0, 0));            // r3 = 0 (fail default)
        p.emit(LFS(2, 2, 0x2300));        // f2 = -1.0e32f
        p.emit(LFS(1, 2, 0x2304));        // f1 = +1.0e32f
        // pos.x
        p.emit(LFS(0, 2, 0x2308));
        p.emit(FCMPO(0, 2, 0));
        p.emit(BC(4, 0, 52));             // bge -> t1_done
        p.emit(FCMPO(0, 0, 1));
        p.emit(BC(4, 0, 44));             // bge -> t1_done
        // pos.y
        p.emit(LFS(0, 2, 0x230C));
        p.emit(FCMPO(0, 2, 0));
        p.emit(BC(4, 0, 32));
        p.emit(FCMPO(0, 0, 1));
        p.emit(BC(4, 0, 24));
        // pos.z
        p.emit(LFS(0, 2, 0x2310));
        p.emit(FCMPO(0, 2, 0));
        p.emit(BC(4, 0, 12));
        p.emit(FCMPO(0, 0, 1));
        p.emit(BC(4, 0, 8));
        p.emit(ADDI(3, 0, 1));            // r3 = 1 (PASS)
        // t1_done:
        p.emit(STW(3, 2, 0x2020));

        // TEST 2: Out-of-range (+1e32f, qNaN, +Inf) must all fail (f0 < f1 == false -> bge taken)
        p.emit(ADDI(3, 0, 0));
        // +1.0e32f
        p.emit(LFS(0, 2, 0x2314));
        p.emit(FCMPO(0, 0, 1));
        p.emit(BC(12, 0, 36));            // blt -> t2_done (should NOT be <)
        // qNaN
        p.emit(LFS(0, 2, 0x2318));
        p.emit(FCMPO(0, 0, 1));
        p.emit(BC(12, 0, 24));
        // +Inf
        p.emit(LFS(0, 2, 0x231C));
        p.emit(FCMPO(0, 0, 1));
        p.emit(BC(12, 0, 12));
        p.emit(ADDI(3, 0, 1));            // r3 = 1 (PASS)
        // t2_done:
        p.emit(STW(3, 2, 0x2024));

        // TEST 3: Dolphin OS Lazy FPU Context Switch (MSR[FP]=0 -> 0x0800)
        // Thread A owns FPU (0x2100) and holds f2=-1e32, f1=+1e32, f0=-194988.5
        p.emit(ADDI(4, 0, 0x2100));
        p.emit(STW(4, 2, 0x2010));        // cur_fpu_owner = Thread A
        p.emit(STW(4, 2, 0x2014));        // cur_thread    = Thread A
        p.emit(LFS(2, 2, 0x2300));        // f2 = -1e32
        p.emit(LFS(1, 2, 0x2304));        // f1 = +1e32
        p.emit(LFS(0, 2, 0x2308));        // f0 = -194988.5

        // OS switches to Thread B (0x2200) with MSR[FP] = 0
        p.emit(ADDI(4, 0, 0x2200));
        p.emit(STW(4, 2, 0x2014));        // cur_thread = Thread B
        p.emit(MFMSR(5));
        p.emit(ANDC(5, 5, 10));           // clear MSR[FP] (0x2000)
        p.emit(MTMSR(5));
        p.emit(ISYNC());

        // Thread B touches FPRs -> MUST trap 0x0800 (#1), saving Thread A's f0..f2 first!
        p.emit(LFS(2, 2, 0x2320));        // f2 = 0.0f
        p.emit(LFS(1, 2, 0x2324));        // f1 = 1.0f
        p.emit(LFS(0, 2, 0x2324));        // f0 = 1.0f

        // OS switches back to Thread A (0x2100) with MSR[FP] = 0
        p.emit(ADDI(4, 0, 0x2100));
        p.emit(STW(4, 2, 0x2014));        // cur_thread = Thread A
        p.emit(MFMSR(5));
        p.emit(ANDC(5, 5, 10));           // clear MSR[FP]
        p.emit(MTMSR(5));
        p.emit(ISYNC());

        // Thread A resumes f_op_actor.cpp:701 -> MUST trap 0x0800 (#2), restoring Thread A's f0..f2!
        p.emit(ADDI(3, 0, 0));
        p.emit(FCMPO(0, 2, 0));           // -1e32 < -194988.5 ?
        p.emit(BC(4, 0, 16));             // bge -> t3_done
        p.emit(FCMPO(0, 0, 1));           // -194988.5 < +1e32 ?
        p.emit(BC(4, 0, 8));              // bge -> t3_done
        p.emit(ADDI(3, 0, 1));            // r3 = 1 (PASS)
        // t3_done:
        p.emit(STW(3, 2, 0x2028));

        // TEST 4: dcbz_l (op=4, xo=1014) with MSR[FP]=0 must NOT trap 0x0800
        p.emit(MFMSR(5));
        p.emit(ANDC(5, 5, 10));           // clear MSR[FP]
        p.emit(MTMSR(5));
        p.emit(ISYNC());
        p.emit(LWZ(6, 2, 0x2000));
        p.emit(STW(6, 2, 0x202C));        // traps_before_dcbz_l
        p.emit(ADDIS(7, 0, -8192));       // r7 = 0xE0000000 (Locked Cache)
        p.emit(DCBZ_L(0, 7));
        p.emit(LWZ(6, 2, 0x2000));
        p.emit(STW(6, 2, 0x2030));        // traps_after_dcbz_l (must equal traps_before)

        // TEST 5: ps_add (op=4, xo=21) with MSR[FP]=0 MUST trap 0x0800 (#3)
        p.emit(PS_ADD(0, 0, 0));

        // Done magic
        p.emit(ADDIS(8, 0, 0x5048));
        p.emit(ORI(8, 8, 0x3721));
        p.emit(STW(8, 2, 0x2034));
        p.emit(HALT());
    }

    Vgamecube_top* dut = new Vgamecube_top;
    dut->clk = 0; dut->rst_n = 0; dut->cpu_enable = 1; dut->boot_pc = 0x80003100u;
    dut->pad0_connected = 1; dut->pad0_buttons = 0;
    dut->pad0_stick_x = 128; dut->pad0_stick_y = 128;
    dut->pad0_cstick_x = 128; dut->pad0_cstick_y = 128;
    dut->pad0_trig_l = 0; dut->pad0_trig_r = 0;
    dut->di_host_read_done = 0;
    dut->rom_load_we = 0; dut->font_load_we = 0;

    auto step = [&]() {
        dut->clk = 0; dut->eval();
        axi.tick(dut);
        dut->clk = 1; dut->eval();
    };

    for (int i = 0; i < 16; ++i) step();
    dut->rst_n = 1;

    for (uint64_t c = 0; c < 500000; ++c) {
        step();
        if ((c & 0xFFu) == 0 && axi.rd_be32(0x2034) == 0x50483721u) break;
    }

    uint32_t trap_cnt   = axi.rd_be32(0x2000);
    uint32_t last_srr0  = axi.rd_be32(0x2004);
    uint32_t last_srr1  = axi.rd_be32(0x2008);
    uint32_t t1         = axi.rd_be32(0x2020);
    uint32_t t2         = axi.rd_be32(0x2024);
    uint32_t t3         = axi.rd_be32(0x2028);
    uint32_t tr_before  = axi.rd_be32(0x202C);
    uint32_t tr_after   = axi.rd_be32(0x2030);
    uint32_t magic      = axi.rd_be32(0x2034);

    bool p1 = (t1 == 1);
    bool p2 = (t2 == 1);
    bool p3 = (t3 == 1);
    bool p4 = (tr_before == 2 && tr_after == 2);
    bool p5 = (trap_cnt == 3 && magic == 0x50483721u && (last_srr1 & 0x2000u) == 0);
    bool all_pass = p1 && p2 && p3 && p4 && p5;

    printf("=== PHASE 7 FPU & LAZY FPU CONTEXT SWITCH (0x0800) VERIFICATION ===\n");
    printf("  1) f_op_actor.cpp:701 valid WW pos (-194988.5, 1771.8, 312693.7): %s (t1=%u)\n", p1?"PASS":"FAIL", t1);
    printf("  2) f_op_actor.cpp:701 out-of-range (+1e32f, qNaN, +Inf):          %s (t2=%u)\n", p2?"PASS":"FAIL", t2);
    printf("  3) Dolphin OS Lazy FPU Context Switch (MSR[FP]=0 -> 0x0800):      %s (t3=%u)\n", p3?"PASS":"FAIL", t3);
    printf("  4) dcbz_l (op=4, xo=1014) with MSR[FP]=0 does NOT trap:           %s (before=%u after=%u)\n", p4?"PASS":"FAIL", tr_before, tr_after);
    printf("  5) ps_add (op=4, xo=21) with MSR[FP]=0 traps 0x0800 & completes:  %s (traps=%u SRR0=0x%08X SRR1=0x%08X magic=0x%08X)\n",
           p5?"PASS":"FAIL", trap_cnt, last_srr0, last_srr1, magic);
    printf("  [PHASE 7 VERDICT]: %s\n", all_pass ? "PASS" : "FAIL");
    delete dut;
    return all_pass ? 0 : 1;
}
