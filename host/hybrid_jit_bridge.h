/*
 * hybrid_jit_bridge.h — Userspace PS-Gekko <-> PL-Flipper Bridge ABI & Dolphin JitArm64 Adapter Interface
 *
 * LICENSE NOTICE (IMPORTANT FOR PUBLIC KriSTer-devel/GameCube_KriSTer REPO):
 *   This header and RTL bridge are original KriSTer code (MIT/BSD compatible).
 *   HOWEVER, Dolphin Emulator's JitArm64 (Source/Core/Core/PowerPC/JitArm64/) is licensed
 *   under GPL-2.0-or-later. Any host binary linking Dolphin's JitArm64 MUST be distributed
 *   under GPL-2.0-or-later (recommended: keep PL RTL in GameCube_KriSTer and host JIT in
 *   a dedicated GPL-2.0-or-later repo such as KriSTer-devel/GameCube_KriSTer_HybridHost,
 *   communicating solely across the clean Linux UIO / MMIO ABI defined in this header).
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* Reserved PL DDR4 window on KV260: 0x4000_0000 .. 0x5EFF_FFFF (3dfx owns 0x5F00_0000+) */
#define GC_HYB_MEM1_PHYS      0x40000000ULL
#define GC_HYB_MEM1_SIZE      0x01800000ULL /* 24 MB MEM1 */
#define GC_HYB_ARAM_PHYS      0x42000000ULL
#define GC_HYB_ARAM_SIZE      0x01000000ULL /* 16 MB ARAM */
#define GC_HYB_MCARD_PHYS     0x43000000ULL
#define GC_HYB_MCARD_SIZE     0x00200000ULL /*  2 MB EXI MemCard */

/* PS Bridge AXI4-Lite/AXI4 Register Map (matches rtl/flipper/ps_gekko_bridge.sv) */
#define GC_HYB_MMIO32_OFF     0x00000U
#define GC_HYB_MMIO16_OFF     0x10000U
#define GC_HYB_WGP_BASE       0x20000U
#define GC_HYB_WGP_WR32       (GC_HYB_WGP_BASE + 0x000U)
#define GC_HYB_WGP_WR16       (GC_HYB_WGP_BASE + 0x004U)
#define GC_HYB_WGP_WR8        (GC_HYB_WGP_BASE + 0x008U)
#define GC_HYB_WGP_FLUSH      (GC_HYB_WGP_BASE + 0x00CU)
#define GC_HYB_WGP_BURST      (GC_HYB_WGP_BASE + 0x010U) /* +0x010..+0x0FF write-combining alias */

#define GC_HYB_CSR_BASE       0x30000U
#define GC_HYB_REG_ID         (GC_HYB_CSR_BASE + 0x00U) /* "HYB1" = 0x48594231 */
#define GC_HYB_REG_STATUS     (GC_HYB_CSR_BASE + 0x04U)
#define GC_HYB_REG_TB_LO      (GC_HYB_CSR_BASE + 0x08U)
#define GC_HYB_REG_TB_HI      (GC_HYB_CSR_BASE + 0x0CU)
#define GC_HYB_REG_IRQ_MASK   (GC_HYB_CSR_BASE + 0x10U)
#define GC_HYB_REG_EFB_ADDR   (GC_HYB_CSR_BASE + 0x14U)
#define GC_HYB_REG_EFB_DATA   (GC_HYB_CSR_BASE + 0x18U)
#define GC_HYB_REG_EFB_CTRL   (GC_HYB_CSR_BASE + 0x1CU)
#define GC_HYB_REG_WGP_CNT    (GC_HYB_CSR_BASE + 0x20U)

#define GC_HYB_MAGIC          0x48594231U
#define GC_HYB_STAT_GX_IDLE   (1U << 16)
#define GC_HYB_STAT_WGP_BNE   (1U << 15)
#define GC_HYB_STAT_EXT_IRQ   (1U << 14)

/*
 * Abstract Flipper transport backend:
 *   - On KV260 hardware: backed by UIO mmap of ps_gekko_bridge (M_AXI_HPM0_FPD) + reserved MEM1
 *   - In Verilator co-sim: backed by Vgamecube_top #(ENABLE_PL_GEKKO=0) ps_axi_* + shared MEM1 array
 */
typedef struct gc_hybrid_ops {
    void     (*mmio_write32)(void *ctx, uint16_t off, uint32_t val);
    void     (*mmio_write16)(void *ctx, uint16_t off, uint16_t val);
    uint32_t (*mmio_read32)(void *ctx, uint16_t off);
    uint16_t (*mmio_read16)(void *ctx, uint16_t off);
    void     (*wgp_write32)(void *ctx, uint32_t be_word);
    void     (*wgp_write16)(void *ctx, uint16_t be_half);
    void     (*wgp_write8)(void *ctx, uint8_t byte);
    void     (*wgp_flush)(void *ctx);
    uint32_t (*efb_peek)(void *ctx, uint32_t x, uint32_t y, bool is_z);
    void     (*efb_poke)(void *ctx, uint32_t x, uint32_t y, uint32_t val);
    uint64_t (*read_tb)(void *ctx);
    uint32_t (*read_status)(void *ctx);
    /* Non-coherent HP0/HP2 cache maintenance hooks (no-op on HPC0 coherent or Verilator) */
    void     (*dcache_clean)(void *ctx, uint32_t mem1_off, size_t len);
    void     (*dcache_inval)(void *ctx, uint32_t mem1_off, size_t len);
} gc_hybrid_ops_t;

/* ARM64 userspace cache maintenance helpers (safe on EL0 when SCTLR_EL1.UCI=1, default on Linux) */
static inline void gc_arm64_dcache_clean_range(const void *addr, size_t len) {
#if defined(__aarch64__)
    uintptr_t p = (uintptr_t)addr & ~63ULL;
    uintptr_t end = (uintptr_t)addr + len;
    for (; p < end; p += 64) {
        __asm__ volatile("dc cvac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
#else
    (void)addr; (void)len;
#endif
}

static inline void gc_arm64_dcache_inval_range(void *addr, size_t len) {
#if defined(__aarch64__)
    uintptr_t p = (uintptr_t)addr & ~63ULL;
    uintptr_t end = (uintptr_t)addr + len;
    for (; p < end; p += 64) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
#else
    (void)addr; (void)len;
#endif
}
