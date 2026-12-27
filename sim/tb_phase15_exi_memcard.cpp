// sim/tb_phase15_exi_memcard.cpp — Phase 15 Verilator Gate: EXI Slot A Memory Card
// Exercises full Dolphin SDK CARDProbeEx / CARDMountAsync / CARDRead / CARDErase / CARDWrite
// sequence against flipper_exi_dma.sv (ID 0x00000010, Status 0x41, 0x52 5B+4B dummy+512B DMA,
// 0xF1 8KB Sector Erase, 0xF2 128B Page Program, TCINT + deferred EXIINT on CS deselect).
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <vector>
#include "Vflipper_exi_dma.h"
#include "verilated.h"

static void gc_card_checksum(const uint8_t *buf, size_t len, uint16_t *out1, uint16_t *out2) {
    uint16_t c1 = 0, c2 = 0;
    for (size_t i = 0; i + 1 < len; i += 2) {
        uint16_t w = (uint16_t)(((uint16_t)buf[i] << 8) | buf[i + 1]);
        c1 = (uint16_t)(c1 + w);
        c2 = (uint16_t)(c2 + (uint16_t)(~w));
    }
    if (c1 == 0xFFFF) c1 = 0;
    if (c2 == 0xFFFF) c2 = 0;
    *out1 = c1; *out2 = c2;
}

class ExiHarness {
public:
    Vflipper_exi_dma *top;
    std::vector<uint8_t> mem1;
    std::vector<uint8_t> mcard;
    uint64_t cycles = 0;

    ExiHarness() : mem1(0x40000, 0), mcard(0x200000, 0xFF) {
        // Initialize formatted 251-block GameCube Memory Card Header at 0x0000
        std::memset(mcard.data(), 0x00, 0x200);
        const uint8_t serial[12] = {'G','C','K','R','I','S','T','E','R','2','5','1'};
        std::memcpy(mcard.data(), serial, 12);
        mcard[0x22] = 0x00; mcard[0x23] = 0x10; // 16 Mbit (2 MB, 251 blocks)
        uint16_t c1, c2;
        gc_card_checksum(mcard.data(), 0x01FC, &c1, &c2);
        mcard[0x01FC] = c1 >> 8; mcard[0x01FD] = c1 & 0xFF;
        mcard[0x01FE] = c2 >> 8; mcard[0x01FF] = c2 & 0xFF;

        top = new Vflipper_exi_dma;
        top->clk = 0; top->rst_n = 0;
        top->mmio_req = 0; top->mmio_we = 0; top->mmio_off = 0; top->mmio_wdata = 0;
        top->dma_ready = 0; top->dma_rdata = 0;
        top->font_load_we = 0; top->font_load_addr = 0; top->font_load_data = 0;
        for (int i = 0; i < 6; i++) tick();
        top->rst_n = 1;
        for (int i = 0; i < 4; i++) tick();
    }
    ~ExiHarness() { delete top; }

    void tick() {
        // Service 1-cycle behavioral DMA for MEM1 (addr[25]==0) and MemCard (addr[25:24]==2'b11)
        top->dma_ready = 0;
        if (top->dma_req) {
            uint32_t a = top->dma_addr;
            bool is_mc = ((a >> 24) & 3u) == 3u;
            uint32_t off = is_mc ? (a & 0x1FFFFCu) : (a & 0x3FFFCu);
            auto &buf = is_mc ? mcard : mem1;
            if (top->dma_we) {
                uint32_t w = top->dma_wdata;
                buf[off+0] = (w >> 24) & 0xFF; buf[off+1] = (w >> 16) & 0xFF;
                buf[off+2] = (w >> 8)  & 0xFF; buf[off+3] = w & 0xFF;
            } else {
                top->dma_rdata = ((uint32_t)buf[off+0] << 24) | ((uint32_t)buf[off+1] << 16) |
                                 ((uint32_t)buf[off+2] << 8)  | (uint32_t)buf[off+3];
            }
            top->dma_ready = 1;
        }
        top->clk = 1; top->eval();
        top->clk = 0; top->eval();
        cycles++;
    }

    void mmio_write(uint16_t off, uint32_t val) {
        top->mmio_req = 1; top->mmio_we = 1; top->mmio_off = off; top->mmio_wdata = val;
        tick();
        top->mmio_req = 0; top->mmio_we = 0;
        tick();
    }

    uint32_t mmio_read(uint16_t off) {
        top->mmio_req = 1; top->mmio_we = 0; top->mmio_off = off;
        top->eval();
        uint32_t v = top->mmio_rdata;
        top->mmio_req = 0;
        return v;
    }

    // EXI0 register offsets: 0x00=CSR, 0x04=MAR, 0x08=LEN, 0x0C=CR, 0x10=DATA
    void select_slot_a(bool exi_int_msk = false) {
        // CS=001 (bit7), TCINTMSK(bit2)=1, clear TCINT(bit3)
        uint32_t csr = (1u << 7) | (1u << 2) | (1u << 3) | (exi_int_msk ? 1u : 0u);
        mmio_write(0x00, csr);
    }
    void deselect_slot_a(bool exi_int_msk = false) {
        uint32_t csr = (1u << 2) | (exi_int_msk ? 1u : 0u);
        mmio_write(0x00, csr);
    }
    void wait_tc() {
        for (int i = 0; i < 20000; i++) {
            if ((mmio_read(0x0C) & 1u) == 0 && (mmio_read(0x00) & (1u << 3))) {
                // Ack TCINT
                uint32_t c = mmio_read(0x00);
                mmio_write(0x00, (c & ~((1u<<1)|(1u<<11))) | (1u << 3));
                return;
            }
            tick();
        }
        printf("ERROR: Timeout waiting for EXI TCINT!\n");
    }
    void imm_write(uint32_t data, int nbytes) {
        mmio_write(0x10, data);
        uint32_t cr = 1u | (1u << 2) | (((uint32_t)(nbytes - 1) & 3u) << 4);
        mmio_write(0x0C, cr);
        wait_tc();
    }
    uint32_t imm_read(int nbytes) {
        uint32_t cr = 1u | (0u << 2) | (((uint32_t)(nbytes - 1) & 3u) << 4);
        mmio_write(0x0C, cr);
        wait_tc();
        return mmio_read(0x10);
    }
    void dma_xfer(uint32_t mar, uint32_t len, bool is_write) {
        mmio_write(0x04, mar);
        mmio_write(0x08, len);
        uint32_t cr = 1u | (1u << 1) | ((is_write ? 1u : 0u) << 2);
        mmio_write(0x0C, cr);
        wait_tc();
    }
};

int main(int argc, char **argv) {
    Verilated::commandArgs(argc, argv);
    ExiHarness h;
    int fails = 0;

    // 1. Probe EXT bit (bit 12)
    uint32_t csr0 = h.mmio_read(0x00);
    if ((csr0 & (1u << 12)) == 0) { printf("FAIL: EXT bit not set (csr=0x%08X)\n", csr0); fails++; }
    else printf("[PASS] EXI0CSR.EXT = 1 (Slot A Card Inserted)\n");

    // 2. CARDProbeEx: GET_ID (0x00 0x00 -> 0x00000010)
    h.select_slot_a();
    h.imm_write(0x00000000, 2);
    uint32_t card_id = h.imm_read(4);
    h.deselect_slot_a();
    if (card_id != 0x00000010u) { printf("FAIL: GET_ID=0x%08X (expected 0x00000010)\n", card_id); fails++; }
    else printf("[PASS] CARDProbeEx GET_ID = 0x%08X (251-block / 2 MB)\n", card_id);

    // 3. __CARDReadStatus (0x83 0x00 -> 0x41 READY|UNLOCKED) + __CARDClearStatus (0x89)
    h.select_slot_a();
    h.imm_write(0x83000000, 2);
    uint32_t st = h.imm_read(1) >> 24;
    h.deselect_slot_a();
    if (st != 0x41u) { printf("FAIL: READ_STATUS=0x%02X (expected 0x41)\n", st); fails++; }
    else printf("[PASS] __CARDReadStatus = 0x%02X (READY | UNLOCKED)\n", st);

    h.select_slot_a();
    h.imm_write(0x89000000, 1);
    h.deselect_slot_a();

    // 4. __CARDEnableInterrupt (0x81 0x01)
    h.select_slot_a();
    h.imm_write(0x81010000, 2);
    h.deselect_slot_a();

    // 5. __CARDReadSegment (0x52 + 4B addr + 4B dummy EXI_WRITE + 512B DMA Read -> MEM1 @ 0x1000)
    h.select_slot_a();
    h.imm_write(0x52000000, 4); // cmd=0x52, ab0=0, ab1=0, ab2=0
    h.imm_write(0x00000000, 1); // ab3=0
    h.imm_write(0x00000000, 4); // 4 dummy latency bytes (must NOT clobber mc_addr!)
    h.dma_xfer(0x1000, 512, false);
    h.deselect_slot_a();
    if (std::memcmp(&h.mem1[0x1000], h.mcard.data(), 512) != 0) {
        printf("FAIL: 512B BLOCK_READ DMA mismatch!\n"); fails++;
    } else {
        printf("[PASS] __CARDReadSegment (0x52 + 4B dummy + 512B DMA -> MEM1) exact match!\n");
    }

    // 6. __CARDWritePage (0xF2 -> addr 0xA000, 128B DMA write) + verify deferred EXIINT on CS deselect!
    for (int i = 0; i < 128; i++) h.mem1[0x2000 + i] = (uint8_t)(0xA5 ^ i);
    // addr = 0x00A000 -> ab0=(0xA000>>17)=0, ab1=(0xA000>>9)&0xFF=0x50, ab2=0, ab3=0
    h.select_slot_a(true);
    h.imm_write(0xF2005000, 4);
    h.imm_write(0x00000000, 1);
    h.dma_xfer(0x2000, 128, true);
    uint32_t csr_before_desel = h.mmio_read(0x00);
    if (csr_before_desel & (1u << 1)) {
        printf("FAIL: EXIINT fired BEFORE CS deselect! (csr=0x%08X)\n", csr_before_desel); fails++;
    }
    h.deselect_slot_a(true);
    uint32_t csr_after_desel = h.mmio_read(0x00);
    if (!(csr_after_desel & (1u << 1)) || !h.top->exi_irq) {
        printf("FAIL: Deferred EXIINT did NOT fire on CS deselect! (csr=0x%08X, irq=%d)\n",
               csr_after_desel, (int)h.top->exi_irq);
        fails++;
    } else {
        printf("[PASS] __CARDWritePage (0xF2 128B DMA) + deferred EXIINT on CS deselect!\n");
    }
    // Ack EXIINT
    h.mmio_write(0x00, (1u << 1) | (1u << 0));

    // Read back 512B at 0xA000 via 0x52 and verify written 128B page
    h.select_slot_a();
    h.imm_write(0x52005000, 4);
    h.imm_write(0x00000000, 1);
    h.imm_write(0x00000000, 4);
    h.dma_xfer(0x3000, 512, false);
    h.deselect_slot_a();
    if (std::memcmp(&h.mem1[0x3000], &h.mem1[0x2000], 128) != 0) {
        printf("FAIL: Readback after PAGE_PROGRAM mismatch!\n"); fails++;
    } else {
        printf("[PASS] Readback after 0xF2 PAGE_PROGRAM matches all 128 bytes!\n");
    }

    // 7. __CARDEraseSector (0xF1 at 0xA000 -> 8 KB erased to 0xFF) + deferred EXIINT on deselect!
    h.select_slot_a(true);
    h.imm_write(0xF1005000, 3);
    uint32_t csr_er_pre = h.mmio_read(0x00);
    if (csr_er_pre & (1u << 1)) {
        printf("FAIL: Erase EXIINT fired BEFORE CS deselect!\n"); fails++;
    }
    h.deselect_slot_a(true);
    uint32_t csr_er_post = h.mmio_read(0x00);
    bool all_ff = true;
    for (int i = 0; i < 8192; i++) if (h.mcard[0xA000 + i] != 0xFF) { all_ff = false; break; }
    if (!all_ff || !(csr_er_post & (1u << 1))) {
        printf("FAIL: SECTOR_ERASE all_ff=%d exiint=%d\n", (int)all_ff, (int)((csr_er_post>>1)&1));
        fails++;
    } else {
        printf("[PASS] __CARDEraseSector (0xF1 8 KB -> 0xFF) + deferred EXIINT on CS deselect!\n");
    }

    if (fails == 0) printf("ALL PHASE 15 EXI MEMCARD GATES PASSED!\n");
    else printf("PHASE 15 EXI MEMCARD FAILED (%d errors)\n", fails);
    return fails ? 1 : 0;
}
