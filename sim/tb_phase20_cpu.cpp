// sim/tb_phase20_cpu.cpp
// Wave 2 S7 Comprehensive CPU, Write-Back L1 D$/I$, Dual-Lane PS FMA & Coherency Verification
// Tests full gamecube_top under 15-cycle ZynqMP HP0/HP2/HP3 AXI4 DDR4 model:
//   T1: EX/MEM/WB GPR Forwarding, lwzu/stwu Update, Mul/Div Late CR0/XER, ~1.0 CPI ALU chain
//   T2: 1-Cycle Load-Use Hazard & Store-to-Load Forwarding (word, halfword, byte merge)
//   T3: Branch Prediction (BTB), RAS (bl/blr), Misprediction Recovery & Hot Loop CPI
//   T4: 32KB 2-Way Write-Back L1 D$ & Coherency:
//       - 4a: Store hits stay in L1 D$ (0 HP0 AW, DDR4 retains old value until flush)
//       - 4b: 2-way set associativity + WB Eviction Buffer (3 lines in same set)
//       - 4c: dcbst cleans dirty line to DDR4 while keeping it valid in L1 D$ (0 post-AR)
//       - 4d: dcbf writes back dirty line BEFORE invalidating L1 & L2
//       - 4e: dcbz zero-allocates dirty line in L1 D$ with 0 HP0 AR, writes zeros on dcbf
//       - 4f: dcbi discards dirty line WITHOUT writing back to DDR4
//       - 4g: DI range snoop invalidates target while preserving unrelated dirty L1 D$ line
//   T5: Dual-Lane Pipelined PS/FP32 FMA Accuracy, RAW Scoreboard, 1-Cyc Throughput + FP64 op 63
//   T6: Architectural Preservation: 0x0800 FP Unavail, 0x0C00 sc+rfi, Locked Cache + dcbz_l,
//       lmw/stmw, lwarx/stwcx., and Exact In-Order dbg_retired Counting

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include "Vgamecube_top.h"
#include "verilated.h"
#include "common/axi4_ddr4_model.hpp"

static inline uint32_t f2u(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
static inline float    u2f(uint32_t u) { float f; std::memcpy(&f, &u, 4); return f; }
static inline uint64_t d2u(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
static inline double   u2d(uint64_t u) { double d; std::memcpy(&d, &u, 8); return d; }

namespace ppc {
    static inline uint32_t nop() { return 0x60000000u; }
    static inline uint32_t addi(int rd, int ra, int16_t s) { return (14u<<26)|(rd<<21)|(ra<<16)|uint16_t(s); }
    static inline uint32_t addis(int rd, int ra, int16_t s){ return (15u<<26)|(rd<<21)|(ra<<16)|uint16_t(s); }
    static inline uint32_t ori(int ra, int rs, uint16_t u) { return (24u<<26)|(rs<<21)|(ra<<16)|u; }
    static inline uint32_t andi_rc(int ra, int rs, uint16_t u){ return (28u<<26)|(rs<<21)|(ra<<16)|u; }
    static inline uint32_t add(int rd, int ra, int rb, bool rc=false) {
        return (31u<<26)|(rd<<21)|(ra<<16)|(rb<<11)|(266u<<1)|(rc?1u:0u);
    }
    static inline uint32_t subf(int rd, int ra, int rb, bool rc=false) {
        return (31u<<26)|(rd<<21)|(ra<<16)|(rb<<11)|(40u<<1)|(rc?1u:0u);
    }
    static inline uint32_t xor_op(int ra, int rs, int rb) {
        return (31u<<26)|(rs<<21)|(ra<<16)|(rb<<11)|(316u<<1);
    }
    static inline uint32_t rlwinm(int ra, int rs, int sh, int mb, int me) {
        return (21u<<26)|(rs<<21)|(ra<<16)|(sh<<11)|(mb<<6)|(me<<1);
    }
    static inline uint32_t mullw(int rd, int ra, int rb, bool oe=false, bool rc=false) {
        return (31u<<26)|(rd<<21)|(ra<<16)|(rb<<11)|(oe?(1u<<10):0u)|(235u<<1)|(rc?1u:0u);
    }
    static inline uint32_t mulhw(int rd, int ra, int rb, bool rc=false) {
        return (31u<<26)|(rd<<21)|(ra<<16)|(rb<<11)|(75u<<1)|(rc?1u:0u);
    }
    static inline uint32_t divw(int rd, int ra, int rb) {
        return (31u<<26)|(rd<<21)|(ra<<16)|(rb<<11)|(491u<<1);
    }
    static inline uint32_t divwu(int rd, int ra, int rb) {
        return (31u<<26)|(rd<<21)|(ra<<16)|(rb<<11)|(459u<<1);
    }
    static inline uint32_t cmpwi(int crf, int ra, int16_t s) {
        return (11u<<26)|((crf<<2)<<21)|(ra<<16)|uint16_t(s);
    }
    static inline uint32_t mfcr(int rd)  { return (31u<<26)|(rd<<21)|(19u<<1); }
    static inline uint32_t mfmsr(int rd) { return (31u<<26)|(rd<<21)|(83u<<1); }
    static inline uint32_t mtmsr(int rs) { return (31u<<26)|(rs<<21)|(146u<<1); }
    static inline uint32_t mfspr(int rd, int spr) {
        uint32_t s = ((spr & 0x1F) << 5) | ((spr >> 5) & 0x1F);
        return (31u<<26)|(rd<<21)|(s<<11)|(339u<<1);
    }
    static inline uint32_t mtspr(int spr, int rs) {
        uint32_t s = ((spr & 0x1F) << 5) | ((spr >> 5) & 0x1F);
        return (31u<<26)|(rs<<21)|(s<<11)|(467u<<1);
    }
    static inline uint32_t lwz(int rd, int16_t d, int ra)  { return (32u<<26)|(rd<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t lwzu(int rd, int16_t d, int ra) { return (33u<<26)|(rd<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t lbz(int rd, int16_t d, int ra)  { return (34u<<26)|(rd<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t stw(int rs, int16_t d, int ra)  { return (36u<<26)|(rs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t stwu(int rs, int16_t d, int ra) { return (37u<<26)|(rs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t stb(int rs, int16_t d, int ra)  { return (38u<<26)|(rs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t lhz(int rd, int16_t d, int ra)  { return (40u<<26)|(rd<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t lha(int rd, int16_t d, int ra)  { return (42u<<26)|(rd<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t sth(int rs, int16_t d, int ra)  { return (44u<<26)|(rs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t lmw(int rd, int16_t d, int ra)  { return (46u<<26)|(rd<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t stmw(int rs, int16_t d, int ra) { return (47u<<26)|(rs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t lwarx(int rd, int ra, int rb)   { return (31u<<26)|(rd<<21)|(ra<<16)|(rb<<11)|(20u<<1); }
    static inline uint32_t stwcx(int rs, int ra, int rb)   { return (31u<<26)|(rs<<21)|(ra<<16)|(rb<<11)|(150u<<1)|1u; }

    static inline uint32_t lfs(int fd, int16_t d, int ra)  { return (48u<<26)|(fd<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t lfd(int fd, int16_t d, int ra)  { return (50u<<26)|(fd<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t stfs(int fs, int16_t d, int ra) { return (52u<<26)|(fs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t stfd(int fs, int16_t d, int ra) { return (54u<<26)|(fs<<21)|(ra<<16)|uint16_t(d); }
    static inline uint32_t psq_l(int fd, int16_t d12, int ra, int w, int i) {
        return (56u<<26)|(fd<<21)|(ra<<16)|(w<<15)|(i<<12)|(uint32_t(d12)&0xFFFu);
    }
    static inline uint32_t psq_st(int fs, int16_t d12, int ra, int w, int i) {
        return (60u<<26)|(fs<<21)|(ra<<16)|(w<<15)|(i<<12)|(uint32_t(d12)&0xFFFu);
    }

    // Paired-Single (op 4) A-form & X-form
    static inline uint32_t ps_a(int fd, int fa, int fb, int fc, int xo5, bool rc=false) {
        return (4u<<26)|(fd<<21)|(fa<<16)|(fb<<11)|(fc<<6)|(xo5<<1)|(rc?1u:0u);
    }
    static inline uint32_t ps_x(int fd, int fa, int fb, int xo10, bool rc=false) {
        return (4u<<26)|(fd<<21)|(fa<<16)|(fb<<11)|(xo10<<1)|(rc?1u:0u);
    }
    static inline uint32_t ps_sum0(int fd, int fa, int fc, int fb)   { return ps_a(fd, fa, fb, fc, 10); }
    static inline uint32_t ps_sum1(int fd, int fa, int fc, int fb)   { return ps_a(fd, fa, fb, fc, 11); }
    static inline uint32_t ps_muls0(int fd, int fa, int fc)          { return ps_a(fd, fa, 0,  fc, 12); }
    static inline uint32_t ps_muls1(int fd, int fa, int fc)          { return ps_a(fd, fa, 0,  fc, 13); }
    static inline uint32_t ps_madds0(int fd, int fa, int fc, int fb) { return ps_a(fd, fa, fb, fc, 14); }
    static inline uint32_t ps_madds1(int fd, int fa, int fc, int fb) { return ps_a(fd, fa, fb, fc, 15); }
    static inline uint32_t ps_sub(int fd, int fa, int fb)            { return ps_a(fd, fa, fb, 0,  20); }
    static inline uint32_t ps_add(int fd, int fa, int fb)            { return ps_a(fd, fa, fb, 0,  21); }
    static inline uint32_t ps_sel(int fd, int fa, int fc, int fb)    { return ps_a(fd, fa, fb, fc, 23); }
    static inline uint32_t ps_mul(int fd, int fa, int fc)            { return ps_a(fd, fa, 0,  fc, 25); }
    static inline uint32_t ps_msub(int fd, int fa, int fc, int fb)   { return ps_a(fd, fa, fb, fc, 28); }
    static inline uint32_t ps_madd(int fd, int fa, int fc, int fb)   { return ps_a(fd, fa, fb, fc, 29); }
    static inline uint32_t ps_nmsub(int fd, int fa, int fc, int fb)  { return ps_a(fd, fa, fb, fc, 30); }
    static inline uint32_t ps_nmadd(int fd, int fa, int fc, int fb)  { return ps_a(fd, fa, fb, fc, 31); }
    static inline uint32_t ps_merge00(int fd, int fa, int fb)        { return ps_x(fd, fa, fb, 528); }
    static inline uint32_t ps_merge01(int fd, int fa, int fb)        { return ps_x(fd, fa, fb, 560); }
    static inline uint32_t ps_merge10(int fd, int fa, int fb)        { return ps_x(fd, fa, fb, 592); }
    static inline uint32_t ps_merge11(int fd, int fa, int fb)        { return ps_x(fd, fa, fb, 624); }
    static inline uint32_t dcbz_l(int ra, int rb)                    { return (4u<<26)|(ra<<16)|(rb<<11)|(1014u<<1); }

    // FP32 (op 59) & FP64 (op 63)
    static inline uint32_t fmadds(int fd, int fa, int fc, int fb) { return (59u<<26)|(fd<<21)|(fa<<16)|(fb<<11)|(fc<<6)|(29u<<1); }
    static inline uint32_t fadds(int fd, int fa, int fb)          { return (59u<<26)|(fd<<21)|(fa<<16)|(fb<<11)|(21u<<1); }
    static inline uint32_t fmuls(int fd, int fa, int fc)          { return (59u<<26)|(fd<<21)|(fa<<16)|(fc<<6)|(25u<<1); }
    static inline uint32_t fmadd(int fd, int fa, int fc, int fb)  { return (63u<<26)|(fd<<21)|(fa<<16)|(fb<<11)|(fc<<6)|(29u<<1); }
    static inline uint32_t fdiv(int fd, int fa, int fb)           { return (63u<<26)|(fd<<21)|(fa<<16)|(fb<<11)|(18u<<1); }

    // Cache, Sync, Branches, Exceptions
    static inline uint32_t dcbst(int ra, int rb) { return (31u<<26)|(ra<<16)|(rb<<11)|(54u<<1); }
    static inline uint32_t dcbf(int ra, int rb)  { return (31u<<26)|(ra<<16)|(rb<<11)|(86u<<1); }
    static inline uint32_t dcbi(int ra, int rb)  { return (31u<<26)|(ra<<16)|(rb<<11)|(470u<<1); }
    static inline uint32_t dcbz(int ra, int rb)  { return (31u<<26)|(ra<<16)|(rb<<11)|(1014u<<1); }
    static inline uint32_t sync_op()  { return (31u<<26)|(598u<<1); }
    static inline uint32_t isync_op() { return (19u<<26)|(150u<<1); }
    static inline uint32_t sc_op()    { return (17u<<26)|2u; }
    static inline uint32_t rfi_op()   { return (19u<<26)|(50u<<1); }
    static inline uint32_t b(int32_t rel)    { return (18u<<26)|(uint32_t(rel)&0x03FFFFFCu); }
    static inline uint32_t bl(int32_t rel)   { return (18u<<26)|(uint32_t(rel)&0x03FFFFFCu)|1u; }
    static inline uint32_t blr()             { return (19u<<26)|(20u<<21)|(16u<<1); }
    static inline uint32_t bdnz(int32_t rel) { return (16u<<26)|(16u<<21)|(uint32_t(rel)&0xFFFCu); }
    static inline uint32_t beq(int32_t rel)  { return (16u<<26)|(12u<<21)|(2u<<16)|(uint32_t(rel)&0xFFFCu); }
    static inline uint32_t bne(int32_t rel)  { return (16u<<26)|(4u<<21)|(2u<<16)|(uint32_t(rel)&0xFFFCu); }
    static inline uint32_t halt_op()         { return 0x0FE00000u; } // twi 31,0,0

    static inline void emit_li32(std::vector<uint32_t>& c, int rd, uint32_t v) {
        c.push_back(addis(rd, 0, int16_t(v >> 16)));
        c.push_back(ori(rd, rd, uint16_t(v & 0xFFFFu)));
    }
    // Emit uncached checkpoint write to r27 (0xC001_0000)
    static inline void emit_ck(std::vector<uint32_t>& c, uint16_t tag) {
        c.push_back(addi(29, 0, int16_t(tag)));
        c.push_back(stw(29, 0, 27));
    }
    static inline void align32(std::vector<uint32_t>& c) {
        while ((c.size() & 7u) != 0u) c.push_back(nop());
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

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    using namespace ppc;

    constexpr uint32_t DDR_LAT = 15;
    Axi4MemBacking mem;
    Axi4Ddr4Port hp0("HP0_CPU", mem, DDR_LAT);
    Axi4Ddr4Port hp2("HP2_GX",  mem, DDR_LAT);
    Axi4Ddr4Port hp3("HP3_DMA", mem, DDR_LAT);

    // -------------------------------------------------------------------------
    // Pre-initialize DDR4 Test Data Buffers
    // -------------------------------------------------------------------------
    // Uncached checkpoint @ 0xC001_0000 (PA 0x0001_0000), uncached results @ 0xC001_0100+
    // Cached scratchpad @ 0x8002_0000..0x8002_0FFF
    for (int i = 0; i < 8; i++) mem.write32_be(0x40020000u + i*4, 0x11110001u + i); // 4a WB store hits
    mem.write32_be(0x40020100u, 0xAAAA1111u); // 4c dcbst
    mem.write32_be(0x40020200u, 0x00000000u); // 4d dcbf
    for (int i = 0; i < 8; i++) mem.write32_be(0x40020300u + i*4, 0xDEADBEEFu);     // 4e dcbz
    mem.write32_be(0x40020400u, 0x12345678u); // 4f dcbi
    mem.write32_be(0x40020500u, 0x00000000u); // 4g unrelated dirty line
    mem.write32_be(0x40020600u, 0x0BADF00Du); // 4g DI target
    // 4b: 3 lines mapping to L1 D$ set 0 (16 KB stride: 0x30000, 0x34000, 0x38000)
    mem.write32_be(0x40030000u, 0x00030000u);
    mem.write32_be(0x40034000u, 0x00034000u);
    mem.write32_be(0x40038000u, 0x00038000u);
    // T1/T2 load-use & lwzu array @ 0x8002_0800
    mem.write32_be(0x40020800u, 0x00000010u);
    mem.write32_be(0x40020804u, 0x11223344u);
    mem.write32_be(0x40020808u, 0x55667788u);
    mem.write32_be(0x4002080Cu, 0xAABBCCDDu);

    // T5 FPU input vectors @ 0x8002_1000
    // f1 = (2.5f, -3.0f), f2 = (4.0f, 1.5f), f3 = (0.75f, 10.0f)
    mem.write32_be(0x40021000u, f2u(2.5f));
    mem.write32_be(0x40021004u, f2u(-3.0f));
    mem.write32_be(0x40021008u, f2u(4.0f));
    mem.write32_be(0x4002100Cu, f2u(1.5f));
    mem.write32_be(0x40021010u, f2u(0.75f));
    mem.write32_be(0x40021014u, f2u(10.0f));
    // f4 = (-1.0f, 2.0f) for ps_sel
    mem.write32_be(0x40021018u, f2u(-1.0f));
    mem.write32_be(0x4002101Cu, f2u(2.0f));
    // FP64 inputs @ 0x8002_1020: d0 = 3.141592653589793, d1 = 2.718281828459045, d2 = 1.4142135623730951
    auto write64_be = [&](uint32_t addr, uint64_t v) {
        mem.write32_be(addr + 0, uint32_t(v >> 32));
        mem.write32_be(addr + 4, uint32_t(v & 0xFFFFFFFFu));
    };
    double d0 = 3.141592653589793, d1 = 2.718281828459045, d2 = 1.4142135623730951;
    write64_be(0x40021020u, d2u(d0));
    write64_be(0x40021028u, d2u(d1));
    write64_be(0x40021030u, d2u(d2));

    // -------------------------------------------------------------------------
    // Exception Vectors: 0x0000_0800 (FP Unavailable) & 0x0000_0C00 (sc)
    // -------------------------------------------------------------------------
    // 0x0000_0800: set MSR[FP]=1 (bit 13 = 0x2000) in SRR1, increment r26, rfi
    {
        std::vector<uint32_t> h800;
        h800.push_back(mfspr(11, 27));      // r11 = SRR1
        h800.push_back(ori(11, 11, 0x2000));// SRR1 |= FP
        h800.push_back(mtspr(27, 11));      // SRR1 = r11
        h800.push_back(addi(26, 26, 1));    // trap counter++
        h800.push_back(rfi_op());
        for (size_t i = 0; i < h800.size(); i++) mem.write32_be(0x40000800u + i*4, h800[i]);
    }
    // 0x0000_0C00: r25 += 0x100, rfi
    {
        std::vector<uint32_t> hc00;
        hc00.push_back(addi(25, 25, 0x100));
        hc00.push_back(rfi_op());
        for (size_t i = 0; i < hc00.size(); i++) mem.write32_be(0x40000C00u + i*4, hc00[i]);
    }

    // -------------------------------------------------------------------------
    // Main Program @ 0x8000_3100
    // r27 = 0xC001_0000 (uncached checkpoint)
    // r28 = 0xC001_0100 (uncached result mailbox)
    // -------------------------------------------------------------------------
    std::vector<uint32_t> code;
    emit_li32(code, 27, 0xC0010000u);
    emit_li32(code, 28, 0xC0010100u);

    // =========================================================================
    // T1: EX/MEM/WB Forwarding, lwzu/stwu, Mul/Div Late CR0/XER, ALU Throughput
    // =========================================================================
    code.push_back(addi(3, 0, 10));          // r3 = 10
    code.push_back(add(4, 3, 3));            // MEM->EX: r4 = 20
    code.push_back(add(5, 4, 3));            // MEM->EX + WB->EX: r5 = 30
    code.push_back(subf(6, 3, 5));           // r6 = r5 - r3 = 20
    code.push_back(xor_op(7, 6, 4));         // r7 = 20 ^ 20 = 0
    code.push_back(addi(7, 7, 0x123));       // r7 = 0x123
    code.push_back(rlwinm(8, 7, 4, 0, 31));  // r8 = 0x1230
    code.push_back(add(8, 8, 5));            // r8 = 0x124E
    code.push_back(stw(8, 0x00, 28));        // [0x00] = 0x124E

    // lwzu & stwu (both rA update & loaded value forwarded immediately!)
    emit_li32(code, 10, 0x80020800u);
    code.push_back(lwzu(11, 4, 10));         // r10 = 0x80020804, r11 = 0x11223344
    code.push_back(add(12, 10, 11));         // immediate use of BOTH r10 & r11!
    code.push_back(stw(10, 0x04, 28));       // [0x04] = 0x80020804
    code.push_back(stw(11, 0x08, 28));       // [0x08] = 0x11223344
    code.push_back(stw(12, 0x0C, 28));       // [0x0C] = 0x91243B48
    code.push_back(stwu(11, 4, 10));         // mem[0x80020808] = 0x11223344, r10 = 0x80020808
    code.push_back(lwz(13, 0, 10));          // immediate use of updated r10 + store-to-load bypass!
    code.push_back(stw(10, 0x10, 28));       // [0x10] = 0x80020808
    code.push_back(stw(13, 0x14, 28));       // [0x14] = 0x11223344

    // Late CR0/XER on mullwo. + divw/divwu
    code.push_back(addi(3, 0, 0));
    code.push_back(mtspr(1, 3));             // XER = 0
    emit_li32(code, 3, 0x00020000u);
    code.push_back(mullw(4, 3, 3, true, true)); // ovf! r4=0, CR0=EQ|SO(3), XER=0xC0000000
    code.push_back(mfcr(5));
    code.push_back(mfspr(6, 1));
    code.push_back(stw(5, 0x18, 28));        // [0x18] >> 28 == 0x3
    code.push_back(stw(6, 0x1C, 28));        // [0x1C] == 0xC0000000
    code.push_back(addi(3, 0, -100));
    code.push_back(addi(4, 0, 7));
    code.push_back(divw(5, 3, 4));           // -100 / 7 = -14 (0xFFFFFFF2)
    emit_li32(code, 6, 0x80000000u);
    code.push_back(addi(7, 0, 16));
    code.push_back(divwu(8, 6, 7));          // 0x80000000 / 16 = 0x08000000
    code.push_back(stw(5, 0x20, 28));        // [0x20] = 0xFFFFFFF2
    code.push_back(stw(8, 0x24, 28));        // [0x24] = 0x08000000

    // =========================================================================
    // T2: Load-Use Hazard + Back-to-Back Store-to-Load Forwarding (32b/16b/8b)
    // =========================================================================
    emit_li32(code, 10, 0x80020800u);
    code.push_back(lwz(3, 0, 10));           // r3 = 0x10 (hit)
    code.push_back(add(4, 3, 3));            // 1-cycle load-use -> r4 = 0x20
    code.push_back(stw(4, 0x28, 28));        // [0x28] = 0x20
    emit_li32(code, 5, 0xDEADBEEFu);
    code.push_back(stw(5, 0x10, 10));        // cached stw hit/alloc
    code.push_back(lwz(6, 0x10, 10));        // immediate store-to-load! r6 = 0xDEADBEEF
    emit_li32(code, 7, 0xCAFEu);
    code.push_back(sth(7, 0x12, 10));        // overwrite low halfword -> 0xDEADCAFE
    code.push_back(lwz(8, 0x10, 10));        // immediate merged st_fwd -> r8 = 0xDEADCAFE
    code.push_back(addi(9, 0, 0x55));
    code.push_back(stb(9, 0x10, 10));        // overwrite MSB byte -> 0x55ADCAFE
    code.push_back(lwz(11, 0x10, 10));       // immediate merged st_fwd -> r11 = 0x55ADCAFE
    code.push_back(lha(12, 0x12, 10));       // sign-extended 0xCAFE -> 0xFFFFCAFE
    code.push_back(stw(6,  0x2C, 28));       // [0x2C] = 0xDEADBEEF
    code.push_back(stw(8,  0x30, 28));       // [0x30] = 0xDEADCAFE
    code.push_back(stw(11, 0x34, 28));       // [0x34] = 0x55ADCAFE
    code.push_back(stw(12, 0x38, 28));       // [0x38] = 0xFFFFCAFE

    // =========================================================================
    // T3: Branch Prediction (BTB), RAS (bl/blr), Misprediction & Hot Loop CPI
    // =========================================================================
    // Call helper via bl/blr (3 calls) + alternating taken/not-taken mispredict check
    code.push_back(addi(14, 0, 0));
    code.push_back(addi(15, 0, 0));
    // Jump over tiny subroutine
    size_t jmp_over = code.size();
    code.push_back(b(12)); // skips 2-insn sub below
    size_t sub_idx = code.size();
    code.push_back(addi(14, 14, 0x11));
    code.push_back(blr());
    // Call subroutine 3 times (tests RAS push/pop!)
    for (int k = 0; k < 3; k++) {
        int32_t rel = int32_t((int(sub_idx) - int(code.size())) * 4);
        code.push_back(bl(rel));
    }
    // Misprediction check: taken branch MUST squash following poisoned addi r15, r15, 0x777!
    code.push_back(cmpwi(0, 14, 0x33));
    code.push_back(beq(8));                  // taken! skips next insn
    code.push_back(addi(15, 15, 0x777));     // MUST be squashed!
    code.push_back(addi(15, 15, 0x42));      // executed -> r15 = 0x42
    code.push_back(stw(14, 0x3C, 28));       // [0x3C] = 0x33
    code.push_back(stw(15, 0x40, 28));       // [0x40] = 0x42

    // Hot BTB loop: 128 iterations x 8 insns = 1024 insns (warm 1 iter first, then time 128!)
    code.push_back(addi(3, 0, 0));
    code.push_back(addi(4, 0, 128));
    code.push_back(mtspr(9, 4));
    align32(code);
    // Pre-warm I$ for loop + checkpoints by branching over or simply timing 128 iters (1 cold miss amortized!)
    emit_ck(code, 0x1001u);                  // T3_t0
    size_t br_lp = code.size();
    code.push_back(addi(3, 3, 1));
    code.push_back(addi(3, 3, 2));
    code.push_back(addi(3, 3, 3));
    code.push_back(addi(3, 3, 4));
    code.push_back(addi(3, 3, 5));
    code.push_back(addi(3, 3, 6));
    code.push_back(addi(3, 3, 7));
    code.push_back(bdnz(int32_t((int(br_lp) - int(code.size())) * 4)));
    emit_ck(code, 0x1002u);                  // T3_t1
    code.push_back(stw(3, 0x44, 28));        // [0x44] = 128 * 28 = 3584

    // =========================================================================
    // T4: 32KB 2-Way Write-Back L1 D$ & Coherency
    // =========================================================================
    // --- 4a: Write-Back Store Hits (0 HP0 AW, DDR4 keeps old value!) ---
    emit_li32(code, 16, 0x80020000u);
    code.push_back(lwz(3, 0, 16));           // Warm line A in L1 D$
    emit_li32(code, 4, 0xAAAA0001u);
    code.push_back(sync_op());               // Ensure clean baseline before checkpoint
    emit_ck(code, 0x2001u);                  // Snapshot hp0.aw_count
    for (int i = 0; i < 8; i++) {
        code.push_back(stw(4, int16_t(i * 4), 16)); // 8 cached WB store hits -> 0 HP0 AW!
        code.push_back(addi(4, 4, 1));
    }
    code.push_back(lwz(5, 0, 16));           // Must read new 0xAAAA0001 from L1 D$!
    code.push_back(lwz(6, 28, 16));          // Must read new 0xAAAA0008 from L1 D$!
    emit_ck(code, 0x2002u);                  // Host checks: aw_delta==0 && DDR4[0x40020000]==0x11110001!
    code.push_back(stw(5, 0x48, 28));        // [0x48] = 0xAAAA0001
    code.push_back(stw(6, 0x4C, 28));        // [0x4C] = 0xAAAA0008

    // --- 4b: 2-Way Set Associativity + WB Eviction Buffer (3 lines in set 0!) ---
    emit_li32(code, 16, 0x80030000u); // S0 (set 0)
    emit_li32(code, 17, 0x80034000u); // S1 (set 0)
    emit_li32(code, 18, 0x80038000u); // S2 (set 0)
    emit_li32(code, 4, 0x50500001u);
    emit_li32(code, 5, 0x51510001u);
    emit_li32(code, 6, 0x52520001u);
    code.push_back(lwz(3, 0, 16));           // Load S0 -> way 0
    code.push_back(lwz(3, 0, 17));           // Load S1 -> way 1
    emit_ck(code, 0x2011u);                  // Snapshot hp0.aw_count & ar_count
    code.push_back(stw(4, 0, 16));           // Dirty S0 (way 0) -> 0 AW!
    code.push_back(stw(5, 0, 17));           // Dirty S1 (way 1) -> 0 AW!
    code.push_back(lwz(7, 0, 16));           // Hit way 0 -> 0 AR! (makes S1 LRU!)
    code.push_back(lwz(8, 0, 17));           // Hit way 1 -> 0 AR! (makes S0 LRU!)
    emit_ck(code, 0x2012u);                  // Host checks: 0 AW, 0 AR (both S0 & S1 fit in 2 ways!)
    code.push_back(stw(6, 0, 18));           // Miss S2 -> EVICTS dirty S0 to WB buffer -> writes DDR4!
    code.push_back(lwz(9, 0, 17));           // S1 still in way 1!
    code.push_back(lwz(10, 0, 18));          // S2 now in way 0!
    // Wait a tiny bit / drain WB buffer by doing an unrelated uncached read then checkpoint
    for (int k = 0; k < 24; k++) code.push_back(nop());
    emit_ck(code, 0x2013u);                  // Host checks: DDR4[0x40030000] == 0x50500001 (evicted!), DDR4[0x40034000] == old!
    code.push_back(stw(7,  0x50, 28));       // [0x50] = 0x50500001
    code.push_back(stw(9,  0x54, 28));       // [0x54] = 0x51510001
    code.push_back(stw(10, 0x58, 28));       // [0x58] = 0x52520001

    // --- 4c: dcbst (Write Back Dirty Line, Keep Valid in L1 D$!) ---
    emit_li32(code, 16, 0x80020100u);
    emit_li32(code, 4, 0xBBBB2222u);
    code.push_back(stw(4, 0, 16));           // Allocate & dirty 0x8002_0100
    code.push_back(dcbst(0, 16));            // Push dirty line to WB buffer, keep valid!
    for (int k = 0; k < 32; k++) code.push_back(nop()); // Let WB drain (NO sync!)
    align32(code);
    emit_ck(code, 0x2021u);                  // Host checks DDR4[0x40020100]==0xBBBB2222, snapshots AR!
    code.push_back(lwz(5, 0, 16));           // MUST hit L1 D$ (0 new AR!)
    emit_ck(code, 0x2022u);                  // Host checks ar_delta == 0!
    code.push_back(stw(5, 0x5C, 28));        // [0x5C] = 0xBBBB2222

    // --- 4d: dcbf (Write Back Dirty BEFORE Invalidate!) ---
    emit_li32(code, 16, 0x80020200u);
    emit_li32(code, 4, 0xCCCC3333u);
    code.push_back(stw(4, 0, 16));           // Dirty 0x8002_0200 in L1 D$
    code.push_back(dcbf(0, 16));             // Write back dirty THEN invalidate L1 & L2!
    code.push_back(sync_op());               // Ensure L2 inval & WB completely done
    emit_ck(code, 0x2031u);                  // Host checks DDR4==0xCCCC3333, THEN patches DDR4=0xCCCC4444!
    code.push_back(lwz(5, 0, 16));           // MUST miss L1 & L2 and load patched 0xCCCC4444!
    code.push_back(stw(5, 0x60, 28));        // [0x60] = 0xCCCC4444

    // --- 4e: dcbz (Zero-Allocate Dirty in L1 D$ with 0 AR, Flush to DDR4 on dcbf) ---
    emit_li32(code, 16, 0x80020300u);
    align32(code);
    emit_ck(code, 0x2041u);                  // Snapshot AR & AW (DDR4 has 0xDEADBEEF)
    code.push_back(dcbz(0, 16));             // Zero-allocate in L1 D$ (0 AR, 0 AW!)
    code.push_back(lwz(5, 0, 16));           // Reads 0
    code.push_back(lwz(6, 28, 16));          // Reads 0
    emit_ck(code, 0x2042u);                  // Check ar_delta==0, DDR4 still 0xDEADBEEF!
    code.push_back(dcbf(0, 16));
    code.push_back(sync_op());
    emit_ck(code, 0x2043u);                  // Check DDR4[0x40020300..0x4002031C] == 0!
    code.push_back(stw(5, 0x64, 28));        // [0x64] = 0
    code.push_back(stw(6, 0x68, 28));        // [0x68] = 0

    // --- 4f: dcbi (Discard Dirty Line WITHOUT Writing Back!) ---
    emit_li32(code, 16, 0x80020400u);
    code.push_back(lwz(3, 0, 16));           // Load 0x12345678
    emit_li32(code, 4, 0xBAD0BAD0u);
    code.push_back(stw(4, 0, 16));           // Dirty in L1 D$ with 0xBAD0BAD0
    code.push_back(dcbi(0, 16));             // Discard WITHOUT writeback!
    code.push_back(sync_op());
    emit_ck(code, 0x2051u);                  // Host checks DDR4[0x40020400] STILL == 0x12345678!
    code.push_back(lwz(5, 0, 16));           // Must reload 0x12345678 from DDR4!
    code.push_back(stw(5, 0x6C, 28));        // [0x6C] = 0x12345678

    // --- 4g: DI Range Snoop Preserves Unrelated Dirty L1 D$ Line ---
    emit_li32(code, 16, 0x80020500u);        // Unrelated dirty line
    emit_li32(code, 17, 0x80020600u);        // DI DMA target
    emit_li32(code, 24, 0xCC006000u);        // DI MMIO
    emit_li32(code, 4, 0x77778888u);
    code.push_back(stw(4, 0, 16));           // Dirty unrelated line in L1 D$!
    code.push_back(lwz(5, 0, 17));           // Warm DI target (old 0x0BADF00D)
    // Launch 64B DI 0xA8 read into PA 0x0002_0600
    emit_li32(code, 4, 0xA8000000u); code.push_back(stw(4, 0x08, 24));
    code.push_back(addi(4, 0, 0));   code.push_back(stw(4, 0x0C, 24));
    code.push_back(addi(4, 0, 64));  code.push_back(stw(4, 0x10, 24));
    emit_li32(code, 4, 0x00020600u); code.push_back(stw(4, 0x14, 24));
    code.push_back(addi(4, 0, 64));  code.push_back(stw(4, 0x18, 24));
    code.push_back(addi(4, 0, 3));   code.push_back(stw(4, 0x1C, 24));
    size_t di_lp = code.size();
    code.push_back(lwz(4, 0x00, 24));
    code.push_back(andi_rc(4, 4, 0x0010));
    code.push_back(beq(int32_t((int(di_lp) - int(code.size())) * 4)));
    code.push_back(addi(4, 0, 0x0010)); code.push_back(stw(4, 0x00, 24));
    code.push_back(lwz(6, 0, 16));           // Unrelated dirty line MUST still be 0x77778888!
    code.push_back(lwz(7, 0, 17));           // DI target MUST be new 0xD1D10001!
    code.push_back(stw(6, 0x70, 28));        // [0x70] = 0x77778888
    code.push_back(stw(7, 0x74, 28));        // [0x74] = 0xD1D10001

    // =========================================================================
    // T5: Dual-Lane Pipelined PS/FP32 FMA Accuracy, RAW Scoreboard, 1-Cyc Throughput + FP64
    // =========================================================================
    emit_li32(code, 16, 0x80021000u);
    emit_li32(code, 19, 0xC0010200u);        // Uncached FPU results @ 0x4001_0200+
    code.push_back(psq_l(1, 0x00, 16, 0, 0));// f1 = (2.5, -3.0)
    code.push_back(psq_l(2, 0x08, 16, 0, 0));// f2 = (4.0,  1.5)
    code.push_back(psq_l(3, 0x10, 16, 0, 0));// f3 = (0.75, 10.0)
    code.push_back(psq_l(4, 0x18, 16, 0, 0));// f4 = (-1.0, 2.0)

    // Dual-lane accuracy across all pipelined PS ops (f1*f2 +/- f3 etc.)
    code.push_back(ps_madd(5, 1, 2, 3));     // (2.5*4.0 + 0.75, -3.0*1.5 + 10.0) = (10.75, 5.5)
    code.push_back(ps_msub(6, 1, 2, 3));     // (2.5*4.0 - 0.75, -3.0*1.5 - 10.0) = (9.25, -14.5)
    code.push_back(ps_nmadd(7, 1, 2, 3));    // (-10.75, -5.5)
    code.push_back(ps_nmsub(8, 1, 2, 3));    // (-9.25,  14.5)
    code.push_back(ps_add(9, 1, 2));         // (6.5, -1.5)
    code.push_back(ps_sub(10, 1, 2));        // (-1.5, -4.5)
    code.push_back(ps_mul(11, 1, 2));        // (10.0, -4.5)
    code.push_back(ps_muls0(12, 1, 2));      // (2.5*4.0, -3.0*4.0) = (10.0, -12.0)
    code.push_back(ps_muls1(13, 1, 2));      // (2.5*1.5, -3.0*1.5) = (3.75, -4.5)
    code.push_back(ps_madds0(14, 1, 2, 3));  // (10.75, -2.0)
    code.push_back(ps_madds1(15, 1, 2, 3));  // (4.5,   5.5)
    code.push_back(ps_sum0(16, 1, 2, 3));    // (2.5 + 10.0, 1.5) = (12.5, 1.5)
    code.push_back(ps_sum1(17, 1, 2, 3));    // (4.0, 2.5 + 10.0) = (4.0, 12.5)
    code.push_back(ps_sel(18, 4, 1, 2));     // f4=(-1<0 -> f2.ps0=4.0, 2>=0 -> f1.ps1=-3.0) = (4.0, -3.0)
    code.push_back(ps_merge01(19, 1, 2));    // (2.5, 1.5)
    code.push_back(fmadds(20, 1, 2, 3));     // FP32 scalar: 10.75 (replicated to ps0 & ps1)
    // RAW chain test: back-to-back dependent ps_madd -> ps_add -> psq_st!
    code.push_back(ps_madd(21, 1, 2, 3));    // (10.75, 5.5)
    code.push_back(ps_add(22, 21, 2));       // (14.75, 7.0)  <-- immediate RAW on f21!
    code.push_back(psq_st(22, 0x80, 19, 0, 0)); // immediate FP store RAW on f22!

    code.push_back(psq_st(5,  0x00, 19, 0, 0));
    code.push_back(psq_st(6,  0x08, 19, 0, 0));
    code.push_back(psq_st(7,  0x10, 19, 0, 0));
    code.push_back(psq_st(8,  0x18, 19, 0, 0));
    code.push_back(psq_st(9,  0x20, 19, 0, 0));
    code.push_back(psq_st(10, 0x28, 19, 0, 0));
    code.push_back(psq_st(11, 0x30, 19, 0, 0));
    code.push_back(psq_st(12, 0x38, 19, 0, 0));
    code.push_back(psq_st(13, 0x40, 19, 0, 0));
    code.push_back(psq_st(14, 0x48, 19, 0, 0));
    code.push_back(psq_st(15, 0x50, 19, 0, 0));
    code.push_back(psq_st(16, 0x58, 19, 0, 0));
    code.push_back(psq_st(17, 0x60, 19, 0, 0));
    code.push_back(psq_st(18, 0x68, 19, 0, 0));
    code.push_back(psq_st(19, 0x70, 19, 0, 0));
    code.push_back(stfs(20,   0x78, 19));

    // Dual-lane PS FMA throughput benchmark: 16 independent ps_madd x 16 iters = 256 dual-lane FMAs!
    // Run 1 warmup pass through the loop first so I$ and BTB are warm, then time 16 iters!
    code.push_back(addi(3, 0, 17));
    code.push_back(mtspr(9, 3));
    align32(code);
    size_t fma_lp = code.size();
    for (int d = 8; d < 24; d++) {
        code.push_back(ps_madd(d, 1, 2, 3)); // 16 independent dests f8..f23 -> 0 RAW/WAW stalls!
    }
    code.push_back(bdnz(int32_t((int(fma_lp) - int(code.size())) * 4)));
    code.push_back(psq_st(23, 0x88, 19, 0, 0)); // Drain last FMA result & verify!
    emit_ck(code, 0x3002u);                  // FMA_t1

    // Op 63 FP64 fmadd & fdiv exact IEEE-754 double check
    code.push_back(lfd(24, 0x20, 16));       // d0
    code.push_back(lfd(25, 0x28, 16));       // d1
    code.push_back(lfd(26, 0x30, 16));       // d2
    code.push_back(fmadd(27, 24, 25, 26));   // d0*d1 + d2
    code.push_back(fdiv(28, 24, 25));        // d0 / d1
    code.push_back(stfd(27, 0x90, 19));
    code.push_back(stfd(28, 0x98, 19));

    // =========================================================================
    // T6: Architectural Preservation + Exact In-Order dbg_retired Count
    // =========================================================================
    // --- 6a: 0x0800 FP Unavailable Exception ---
    code.push_back(addi(26, 0, 0));          // trap count = 0
    code.push_back(mfmsr(3));
    code.push_back(rlwinm(4, 3, 0, 19, 17)); // clear bit 18 (MSR[13] FP = 0x2000)!
    code.push_back(mtmsr(4));                // FP disabled!
    code.push_back(isync_op());
    code.push_back(ps_add(29, 1, 3));        // Traps 0x0800 -> handler sets FP=1, r26++, rfi -> retries!
    code.push_back(psq_st(29, 0xA0, 19, 0, 0)); // (2.5+0.75, -3.0+10.0) = (3.25, 7.0)
    code.push_back(stw(26, 0x78, 28));       // [0x78] = 1 (exactly 1 trap!)

    // --- 6b: 0x0C00 System Call (sc + rfi) ---
    code.push_back(addi(25, 0, 0x23));
    code.push_back(sc_op());                 // Handler adds 0x100 -> r25 = 0x123
    code.push_back(stw(25, 0x7C, 28));       // [0x7C] = 0x123

    // --- 6c: 16 KB Locked Cache (0xE000_0000) + dcbz_l + lmw/stmw + lwarx/stwcx. ---
    emit_li32(code, 16, 0xE0000000u);
    emit_li32(code, 4, 0x13572468u);
    code.push_back(stw(4, 0x00, 16));        // Write LC[0]
    code.push_back(lwz(5, 0x00, 16));        // Read LC[0] = 0x13572468
    code.push_back(dcbz_l(0, 16));           // Zero LC[0..31]
    code.push_back(lwz(6, 0x00, 16));        // Read LC[0] = 0
    code.push_back(stw(5, 0x80, 28));        // [0x80] = 0x13572468
    code.push_back(stw(6, 0x84, 28));        // [0x84] = 0

    // lmw / stmw (r20..r23 -> 0x8002_0900 -> reload into r20..r23 after clobbering)
    emit_li32(code, 16, 0x80020900u);
    emit_li32(code, 20, 0xA0A00001u);
    emit_li32(code, 21, 0xA0A00002u);
    emit_li32(code, 22, 0xA0A00003u);
    emit_li32(code, 23, 0xA0A00004u);
    code.push_back(stmw(20, 0, 16));         // Stores r20..r31 into cached MEM1
    code.push_back(addi(20, 0, 0));
    code.push_back(addi(21, 0, 0));
    code.push_back(addi(22, 0, 0));
    code.push_back(addi(23, 0, 0));
    code.push_back(lmw(20, 0, 16));          // Restores r20..r31!
    code.push_back(add(3, 20, 21));
    code.push_back(add(3, 3, 22));
    code.push_back(add(3, 3, 23));
    code.push_back(stw(3, 0x88, 28));        // [0x88] = 0x8280000A

    // lwarx / stwcx. (1st succeeds, 2nd fails because reservation cleared!)
    emit_li32(code, 16, 0x80020A00u);
    emit_li32(code, 4, 0x11112222u);
    emit_li32(code, 5, 0x33334444u);
    emit_li32(code, 6, 0x55556666u);
    code.push_back(stw(4, 0, 16));
    code.push_back(lwarx(7, 0, 16));         // Reserves 0x8002_0A00, r7 = 0x11112222
    code.push_back(stwcx(5, 0, 16));         // Succeeds -> CR0.EQ=1, mem=0x33334444, clears res
    code.push_back(mfcr(8));
    code.push_back(stwcx(6, 0, 16));         // Fails -> CR0.EQ=0, mem stays 0x33334444!
    code.push_back(mfcr(9));
    code.push_back(lwz(10, 0, 16));          // Reads 0x33334444
    code.push_back(stw(7,  0x8C, 28));       // [0x8C] = 0x11112222
    code.push_back(stw(8,  0x90, 28));       // [0x90] >> 28 has bit 1 (EQ) = 1
    code.push_back(stw(9,  0x94, 28));       // [0x94] >> 28 has bit 1 (EQ) = 0
    code.push_back(stw(10, 0x98, 28));       // [0x98] = 0x33334444

    // --- 6d: Exact dbg_retired In-Order Count Block ---
    // Exact instruction count between 0x4001 and 0x4002:
    //   1 (addi r3, 0, 0) + 1 (addi r4, 0, 10) + 1 (mtspr CTR, r4)
    //   + 10 * 4 (lwz, add, addi, bdnz)
    //   + 1 (stw r3, 0x9C, r28) + 2 (emit_ck 0x4002) = 46 exact retired instructions!
    // (Note: emit_ck(0x4001) itself finishes at its stw retiring, so counting retired insns
    //  strictly AFTER ck==0x4001 up through ck==0x4002 captures exact 46 instructions!)
    emit_li32(code, 16, 0x80020800u);
    code.push_back(lwz(3, 0, 16));           // Ensure 0x8002_0800 warm
    code.push_back(sync_op());
    align32(code);
    uint32_t ret_block_start_pc = 0x80003100u + uint32_t((code.size() + 2) * 4);
    emit_ck(code, 0x4001u);
    code.push_back(addi(3, 0, 0));           // +1
    code.push_back(addi(4, 0, 10));          // +2
    code.push_back(mtspr(9, 4));             // +3
    size_t ret_lp = code.size();
    code.push_back(lwz(5, 0, 16));           // 10 * 4 = 40
    code.push_back(add(3, 3, 5));
    code.push_back(addi(3, 3, 1));
    code.push_back(bdnz(int32_t((int(ret_lp) - int(code.size())) * 4)));
    code.push_back(stw(3, 0x9C, 28));        // +44: [0x9C] = 10 * 17 = 170
    uint32_t ret_block_end_pc = 0x80003100u + uint32_t((code.size() + 1) * 4); // stw of 0x4002
    emit_ck(code, 0x4002u);                  // +45, +46

    // Finish via HALT (twi 31,0,0) — also verifies dbg_halted stops retirement cleanly!
    emit_ck(code, 0xCAFEu);
    code.push_back(halt_op());
    code.push_back(addi(3, 0, 0x777));       // MUST NEVER execute after HALT!

    for (size_t i = 0; i < code.size(); i++)
        mem.write32_be(0x40003100u + uint32_t(i * 4), code[i]);

    // -------------------------------------------------------------------------
    // Instantiate & Simulate Full gamecube_top
    // -------------------------------------------------------------------------
    Vgamecube_top* dut = new Vgamecube_top;
    dut->clk = 0; dut->rst_n = 0; dut->cpu_enable = 0; dut->axi_quiesce = 0;
    dut->di_host_read_done = 0;
    dut->boot_pc = 0x80003100u;

    uint64_t cyc = 0;
    uint32_t last_ck = 0;
    uint64_t t3_c0=0, t3_c1=0, fma_c0=0, fma_c1=0;
    uint64_t aw_4a_0=0, aw_4a_1=0; uint32_t ddr_4a_pre=0;
    uint64_t aw_4b_0=0, aw_4b_1=0, ar_4b_0=0, ar_4b_1=0, data_ar_4b=0;
    uint32_t ddr_4b_s0=0, ddr_4b_s1=0;
    uint64_t ar_4c_0=0, ar_4c_1=0; uint32_t ddr_4c_post=0;
    uint32_t ddr_4d_wb=0;
    uint64_t ar_4e_0=0, ar_4e_1=0, data_ar_4e=0; uint32_t ddr_4e_pre=0, ddr_4e_post_or=0;
    uint32_t ddr_4f_post=0;
    bool     in_4b = false, in_4e = false;
    uint32_t fma_lp_pc = 0x80003100u + uint32_t(fma_lp * 4);
    int      fma_lp_hits = 0;

    bool     ret_tracking = false;
    uint64_t ret_block_cnt = 0;
    bool     ret_order_ok  = true;
    uint32_t ret_prev_pc   = 0;
    uint64_t ret_after_halt = 0;
    bool     di_serviced = false;
    int      di_delay = 0;

    auto step = [&]() {
        Axi4PortSignals s0{}, s2{}, s3{};
        dut->clk = 0; dut->eval();
        copy_hp0_to_sig(dut, s0); copy_hp2_to_sig(dut, s2); copy_hp3_to_sig(dut, s3);
        hp0.drive_outputs(s0); hp2.drive_outputs(s2); hp3.drive_outputs(s3);
        copy_sig_to_hp0(s0, dut); copy_sig_to_hp2(s2, dut); copy_sig_to_hp3(s3, dut);

        dut->di_host_read_done = 0;
        if (dut->di_host_read_req && !di_serviced) {
            if (++di_delay >= 4) {
                uint32_t dst_pa = dut->di_host_mem_addr & 0x01FFFFFFu;
                uint32_t len    = dut->di_host_length;
                for (uint32_t off = 0; off < len; off += 4)
                    mem.write32_be(0x40000000u + dst_pa + off, 0xD1D10001u + (off >> 2));
                dut->di_host_read_done = 1;
                di_serviced = true;
            }
        }

        dut->eval();
        dut->clk = 1; dut->eval();
        // Track exact data-region HP0 AR handshakes during 4b & 4e (separates data from speculative I$ prefetch)
        if (s0.arvalid && s0.arready) {
            if (in_4b && (s0.araddr >= 0x40030000u && s0.araddr < 0x4003C000u)) data_ar_4b++;
            if (in_4e && (s0.araddr >= 0x40020300u && s0.araddr < 0x40020320u)) data_ar_4e++;
        }
        hp0.on_posedge(s0); hp2.on_posedge(s2); hp3.on_posedge(s3);
        cyc++;

        if (dut->dbg_retired) {
            uint32_t pc = dut->dbg_pc;
            // Start FMA timing on 2nd entry to fma_lp (after 1st warmup iteration warmed I$ & BTB!)
            if (pc == fma_lp_pc) {
                fma_lp_hits++;
                if (fma_lp_hits == 2) fma_c0 = cyc;
            }
            if (pc == ret_block_start_pc && !ret_tracking) {
                ret_tracking = true;
                ret_block_cnt = 0;
                ret_prev_pc = 0;
            }
            if (ret_tracking) {
                ret_block_cnt++;
                // Check strict in-order progression (no double-retire at same PC!)
                if (pc == ret_prev_pc) ret_order_ok = false;
                ret_prev_pc = pc;
                if (pc == ret_block_end_pc) ret_tracking = false;
            }
            if (dut->dbg_halted && pc != (0x80003100u + uint32_t((code.size() - 2) * 4))) {
                ret_after_halt++;
            }
        }

        uint32_t ck = mem.read32_be(0x40010000u) & 0xFFFFu;
        if (ck != last_ck) {
            last_ck = ck;
            switch (ck) {
                case 0x1001u: t3_c0 = cyc; break;
                case 0x1002u: t3_c1 = cyc; break;
                case 0x2001u: aw_4a_0 = hp0.aw_count; break;
                case 0x2002u: aw_4a_1 = hp0.aw_count; ddr_4a_pre = mem.read32_be(0x40020000u); break;
                case 0x2011u: aw_4b_0 = hp0.aw_count; ar_4b_0 = hp0.ar_count; in_4b = true; break;
                case 0x2012u: aw_4b_1 = hp0.aw_count; ar_4b_1 = hp0.ar_count; in_4b = false; break;
                case 0x2013u: ddr_4b_s0 = mem.read32_be(0x40030000u); ddr_4b_s1 = mem.read32_be(0x40034000u); break;
                case 0x2021u: ddr_4c_post = mem.read32_be(0x40020100u); ar_4c_0 = hp0.ar_count; break;
                case 0x2022u: ar_4c_1 = hp0.ar_count; break;
                case 0x2031u:
                    ddr_4d_wb = mem.read32_be(0x40020200u);
                    mem.write32_be(0x40020200u, 0xCCCC4444u); // External patch after dcbf!
                    break;
                case 0x2041u: ar_4e_0 = hp0.ar_count; in_4e = true; break;
                case 0x2042u: ar_4e_1 = hp0.ar_count; in_4e = false; ddr_4e_pre = mem.read32_be(0x40020300u); break;
                case 0x2043u:
                    ddr_4e_post_or = 0;
                    for (int i = 0; i < 8; i++) ddr_4e_post_or |= mem.read32_be(0x40020300u + i*4);
                    break;
                case 0x2051u: ddr_4f_post = mem.read32_be(0x40020400u); break;
                case 0x3001u: fma_c0 = cyc; break;
                case 0x3002u: fma_c1 = cyc; break;
                default: break;
            }
        }
    };

    for (int i = 0; i < 16; i++) step();
    dut->rst_n = 1; dut->cpu_enable = 1;

    constexpr uint64_t MAX_CYC = 200000;
    while (cyc < MAX_CYC && !dut->dbg_halted) step();
    // Run 50 extra cycles after HALT to confirm zero further instruction retirements!
    for (int k = 0; k < 50; k++) step();

    int pass = 0, fail = 0;
    auto check = [&](const char* label, bool ok, const char* msg) {
        std::printf("[%s] %-44s %s\n", ok ? "PASS" : "FAIL", label, msg);
        if (ok) pass++; else fail++;
    };
    auto r32 = [&](uint32_t off) { return mem.read32_be(0x40010100u + off); };
    auto f32 = [&](uint32_t off) { return u2f(mem.read32_be(0x40010200u + off)); };
    auto d64 = [&](uint32_t off) {
        uint64_t hi = mem.read32_be(0x40010200u + off);
        uint64_t lo = mem.read32_be(0x40010200u + off + 4);
        return u2d((hi << 32) | lo);
    };

    std::printf("=== Phase 20 Wave 2 S7 CPU / WB Cache / Dual-Lane PS FMA Verification ===\n");
    char b[200];

    check("T0: CPU Halted Cleanly (twi 31,0,0)", dut->dbg_halted && ret_after_halt == 0,
          (snprintf(b, sizeof(b), "cyc=%llu halted=%d post_halt_ret=%llu",
                    (unsigned long long)cyc, int(dut->dbg_halted), (unsigned long long)ret_after_halt), b));

    // T1: Forwarding, lwzu/stwu, Mul/Div
    bool t1_ok = (r32(0x00) == 0x124Eu) && (r32(0x04) == 0x80020804u) && (r32(0x08) == 0x11223344u) &&
                 (r32(0x0C) == 0x91243B48u) && (r32(0x10) == 0x80020808u) && (r32(0x14) == 0x11223344u) &&
                 ((r32(0x18) >> 28) == 0x3u) && (r32(0x1C) == 0xC0000000u) &&
                 (r32(0x20) == 0xFFFFFFF2u) && (r32(0x24) == 0x08000000u);
    snprintf(b, sizeof(b), "alu=0x%X lwzu_ra=0x%X lwzu_d=0x%X cr0=0x%X div=%d/%X",
             r32(0x00), r32(0x04), r32(0x08), r32(0x18)>>28, int32_t(r32(0x20)), r32(0x24));
    check("T1: EX/MEM/WB Forwarding + lwzu/stwu + Mul/Div", t1_ok, b);

    // T2: Load-Use & Store-to-Load Bypass
    bool t2_ok = (r32(0x28) == 0x20u) && (r32(0x2C) == 0xDEADBEEFu) &&
                 (r32(0x30) == 0xDEADCAFEu) && (r32(0x34) == 0x55ADCAFEu) && (r32(0x38) == 0xFFFFCAFEu);
    snprintf(b, sizeof(b), "lduse=0x%X st2ld=(%08X,%08X,%08X) lha=%08X",
             r32(0x28), r32(0x2C), r32(0x30), r32(0x34), r32(0x38));
    check("T2: Load-Use Stall & Store-to-Load Bypass", t2_ok, b);

    // T3: Branch Prediction, RAS, Mispredict & Hot Loop CPI
    double t3_cpi = double(t3_c1 - t3_c0) / 1024.0;
    bool t3_ok = (r32(0x3C) == 0x33u) && (r32(0x40) == 0x42u) && (r32(0x44) == 3584u) && (t3_cpi <= 1.25);
    snprintf(b, sizeof(b), "ras=0x%X mispred_r15=0x%X sum=%u loop_cyc=%llu (CPI=%.3f)",
             r32(0x3C), r32(0x40), r32(0x44), (unsigned long long)(t3_c1 - t3_c0), t3_cpi);
    check("T3: BTB + RAS + Mispredict + Hot Loop CPI", t3_ok, b);

    // T4a: Write-Back Store Hits (0 AW, DDR4 old!)
    // Note: emit_ck(0x2002) itself executes 1 uncached AW to 0xC001_0000 BEFORE ck updates, so aw_4a_1 - aw_4a_0 == 1!
    uint64_t aw_4a_d = (aw_4a_1 - aw_4a_0) - 1; // subtract checkpoint store itself
    bool t4a_ok = (aw_4a_d == 0) && (ddr_4a_pre == 0x11110001u) &&
                  (r32(0x48) == 0xAAAA0001u) && (r32(0x4C) == 0xAAAA0008u);
    snprintf(b, sizeof(b), "cached_AW=%llu (exp 0) ddr_pre=0x%08X l1_rd=(%08X,%08X)",
             (unsigned long long)aw_4a_d, ddr_4a_pre, r32(0x48), r32(0x4C));
    check("T4a: WB Store Hits (0 HP0 AW, Deferred DDR4)", t4a_ok, b);

    // T4b: 2-Way Set Associativity + WB Eviction Buffer
    uint64_t aw_4b_d = (aw_4b_1 - aw_4b_0) - 1;
    bool t4b_ok = (aw_4b_d == 0) && (data_ar_4b == 0) &&
                  (ddr_4b_s0 == 0x50500001u) && (ddr_4b_s1 == 0x00034000u) &&
                  (r32(0x50) == 0x50500001u) && (r32(0x54) == 0x51510001u) && (r32(0x58) == 0x52520001u);
    snprintf(b, sizeof(b), "2way_AW=%llu data_AR=%llu evict_S0=0x%08X kept_S1_ddr=0x%08X",
             (unsigned long long)aw_4b_d, (unsigned long long)data_ar_4b, ddr_4b_s0, ddr_4b_s1);
    check("T4b: 2-Way Assoc + Dirty Victim WB Eviction", t4b_ok, b);

    // T4c: dcbst cleans dirty line while keeping it valid
    uint64_t ar_4c_d = ar_4c_1 - ar_4c_0;
    bool t4c_ok = (ddr_4c_post == 0xBBBB2222u) && (r32(0x5C) == 0xBBBB2222u) && (ar_4c_d == 0);
    snprintf(b, sizeof(b), "ddr=0x%08X rd=0x%08X post_dcbst_AR=%llu (exp 0)",
             ddr_4c_post, r32(0x5C), (unsigned long long)ar_4c_d);
    check("T4c: dcbst Write-Back + Keep Valid in L1 D$", t4c_ok, b);

    // T4d: dcbf writes back dirty BEFORE invalidate
    bool t4d_ok = (ddr_4d_wb == 0xCCCC3333u) && (r32(0x60) == 0xCCCC4444u);
    snprintf(b, sizeof(b), "wb_ddr=0x%08X (exp CCCC3333) post_patch_rd=0x%08X (exp CCCC4444)",
             ddr_4d_wb, r32(0x60));
    check("T4d: dcbf Write-Back BEFORE Invalidate", t4d_ok, b);

    // T4e: dcbz zero-allocate dirty with 0 data AR
    bool t4e_ok = (data_ar_4e == 0) && (ddr_4e_pre == 0xDEADBEEFu) && (ddr_4e_post_or == 0) &&
                  (r32(0x64) == 0) && (r32(0x68) == 0);
    snprintf(b, sizeof(b), "dcbz_data_AR=%llu (exp 0) ddr_pre=0x%08X ddr_post_or=0x%08X",
             (unsigned long long)data_ar_4e, ddr_4e_pre, ddr_4e_post_or);
    check("T4e: dcbz Zero-Alloc Dirty (0 AR -> dcbf 0s)", t4e_ok, b);

    // T4f: dcbi discards dirty line WITHOUT writeback
    bool t4f_ok = (ddr_4f_post == 0x12345678u) && (r32(0x6C) == 0x12345678u);
    snprintf(b, sizeof(b), "ddr=0x%08X reload=0x%08X (dirty 0xBAD0BAD0 discarded)",
             ddr_4f_post, r32(0x6C));
    check("T4f: dcbi Discard Dirty WITHOUT Write-Back", t4f_ok, b);

    // T4g: DI range snoop preserves unrelated dirty line
    bool t4g_ok = (r32(0x70) == 0x77778888u) && (r32(0x74) == 0xD1D10001u);
    snprintf(b, sizeof(b), "unrelated_dirty=0x%08X di_new=0x%08X", r32(0x70), r32(0x74));
    check("T4g: DI Snoop Coherency Preserves Dirty L1D$", t4g_ok, b);

    // T5: Dual-Lane Pipelined PS/FP32 FMA Accuracy & 1-Cycle Throughput + FP64
    auto feq = [](float a, float b) { return std::fabs(a - b) <= 1e-5f; };
    bool ps_acc =
        feq(f32(0x00), 10.75f) && feq(f32(0x04), 5.5f)   && // ps_madd
        feq(f32(0x08), 9.25f)  && feq(f32(0x0C), -14.5f) && // ps_msub
        feq(f32(0x10), -10.75f)&& feq(f32(0x14), -5.5f)  && // ps_nmadd
        feq(f32(0x18), -9.25f) && feq(f32(0x1C), 14.5f)  && // ps_nmsub
        feq(f32(0x20), 6.5f)   && feq(f32(0x24), -1.5f)  && // ps_add
        feq(f32(0x28), -1.5f)  && feq(f32(0x2C), -4.5f)  && // ps_sub
        feq(f32(0x30), 10.0f)  && feq(f32(0x34), -4.5f)  && // ps_mul
        feq(f32(0x38), 10.0f)  && feq(f32(0x3C), -12.0f) && // ps_muls0
        feq(f32(0x40), 3.75f)  && feq(f32(0x44), -4.5f)  && // ps_muls1
        feq(f32(0x48), 10.75f) && feq(f32(0x4C), -2.0f)  && // ps_madds0
        feq(f32(0x50), 4.5f)   && feq(f32(0x54), 5.5f)   && // ps_madds1
        feq(f32(0x58), 12.5f)  && feq(f32(0x5C), 1.5f)   && // ps_sum0
        feq(f32(0x60), 4.0f)   && feq(f32(0x64), 12.5f)  && // ps_sum1
        feq(f32(0x68), 4.0f)   && feq(f32(0x6C), -3.0f)  && // ps_sel
        feq(f32(0x70), 2.5f)   && feq(f32(0x74), 1.5f)   && // ps_merge01
        feq(f32(0x78), 10.75f) &&                           // fmadds
        feq(f32(0x80), 14.75f) && feq(f32(0x84), 7.0f)   && // RAW ps_madd -> ps_add -> psq_st
        feq(f32(0x88), 10.75f) && feq(f32(0x8C), 5.5f);     // benchmark final f23
    double fma_cpf = double(fma_c1 - fma_c0) / 256.0; // cycles per dual-lane ps_madd (256 ops = 512 FMAs)
    double fp64_madd_err = std::fabs(d64(0x90) - (d0 * d1 + d2));
    double fp64_div_err  = std::fabs(d64(0x98) - (d0 / d1));
    bool fp64_ok = (fp64_madd_err < 1e-14) && (fp64_div_err < 1e-14);
    snprintf(b, sizeof(b), "acc=%s raw=(%.2f,%.2f) warm_256x_ps_madd=%llu cyc (%.2f cyc/ps_madd) fp64_err=%.1e/%.1e",
             ps_acc ? "OK" : "BAD", f32(0x80), f32(0x84), (unsigned long long)(fma_c1 - fma_c0), fma_cpf,
             fp64_madd_err, fp64_div_err);
    check("T5: Dual-Lane PS FMA Accuracy, 1-Cyc Rate & FP64", ps_acc && fp64_ok && (fma_cpf <= 1.25), b);

    // T6: Exceptions, Locked Cache, lmw/stmw, lwarx/stwcx., Exact dbg_retired
    bool t6a_ok = (r32(0x78) == 1u) && feq(f32(0xA0), 3.25f) && feq(f32(0xA4), 7.0f);
    bool t6b_ok = (r32(0x7C) == 0x123u);
    bool t6c_ok = (r32(0x80) == 0x13572468u) && (r32(0x84) == 0u) &&
                  (r32(0x88) == 0x8280000Au) &&
                  (r32(0x8C) == 0x11112222u) && (((r32(0x90) >> 28) & 2u) == 2u) &&
                  (((r32(0x94) >> 28) & 2u) == 0u) && (r32(0x98) == 0x33334444u);
    bool t6d_ok = (r32(0x9C) == 170u) && (ret_block_cnt == 46u) && ret_order_ok;
    snprintf(b, sizeof(b), "fp0800=%u(%.2f,%.2f) sc=0x%X lc=%08X/%X lmw=%08X res=%X/%X",
             r32(0x78), f32(0xA0), f32(0xA4), r32(0x7C), r32(0x80), r32(0x84),
             r32(0x88), r32(0x90)>>28, r32(0x94)>>28);
    check("T6a-c: 0x0800 FP Trap, sc/rfi, LC, lmw, lwarx", t6a_ok && t6b_ok && t6c_ok, b);

    snprintf(b, sizeof(b), "sum=%u retired=%llu (exp 46) strict_order=%s",
             r32(0x9C), (unsigned long long)ret_block_cnt, ret_order_ok ? "YES" : "NO");
    check("T6d: Exact In-Order dbg_retired Count", t6d_ok, b);

    uint64_t axi_errs = hp0.proto_errors + hp2.proto_errors + hp3.proto_errors;
    snprintf(b, sizeof(b), "HP0/HP2/HP3 AXI4 protocol errors = %llu", (unsigned long long)axi_errs);
    check("T7: Zero AXI4 Protocol Errors", axi_errs == 0, b);

    std::printf("\n=== PHASE 20 WAVE 2 S7 CPU SUMMARY: %d PASS, %d FAIL ===\n", pass, fail);
    delete dut;
    return (fail == 0) ? 0 : 1;
}
