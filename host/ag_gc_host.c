/*
 * ag_gc_host.c — Dumb Storage, Loader, DisplayPort Live Switcher, and USB Gamepad Bridge
 *                for GameCube_KriSTer (100% PL on AMD Kria KV260)
 *
 * STRICT 100% PL ARCHITECTURE:
 *   This daemon performs ZERO CPU, GPU, DSP, or console emulation on ARM!
 *   It ONLY performs:
 *     1) /proc/iomem safety verification that PL DDR4 aperture (0x40000000..0x43FFFFFF)
 *        does not overlap Linux System RAM.
 *     2) Safe ZynqMP PS clock/AXI-width setup (PL1 100 MHz enable, LPD HPM0 32-bit, HP0 64-bit).
 *     3) Optional BRAM preloading of open-source DSP IROM/DROM and EXI IPL Western Font.
 *     4) Initial .dol / .iso boot loader staging into PL 24 MB MEM1 (0x40000000) + BS2 globals.
 *     5) Releasing PL reset (REG_CTRL=1) so the 100% PL Gekko + Flipper runs autonomously,
 *        and switching ZynqMP DisplayPort (AV_BUF + V_BLEND) to PL Live Video + Audio
 *        with guaranteed fb0 restore on exit/Ctrl-C.
 *     6) Servicing dumb DVD sector DMA reads from .iso on PL flipper_di_dma request,
 *        forwarding /dev/input/js0 gamepad state to PL flipper_si, and logging EXI UART output.
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <fcntl.h>
#include <signal.h>
#include <errno.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/ioctl.h>
#include <pthread.h>
#include <sched.h>
#include <sound/asound.h>
#include <sys/ioctl.h>
#include <linux/joystick.h>
#include <linux/input-event-codes.h>

#define GC_MMIO_BASE       0x80000000UL
#define GC_MMIO_SIZE       0x4000UL
#define GC_DDR_BASE        0x40000000UL
#define GC_DDR_SIZE        0x04000000UL  /* 64 MB: 24 MB MEM1 + 16 MB ARAM + 2 MB MemCard + scratch */
#define GC_MEM1_SIZE       0x01800000UL  /* 24 MB */
#define GC_ARAM_OFF        0x02000000UL  /* 0x4200_0000: 16 MB ARAM */
#define GC_ARAM_SIZE       0x01000000UL  /* 16 MB */
#define GC_MCARD_OFF       0x03000000UL  /* 0x4300_0000: 2 MB EXI Slot A Memory Card (251 blocks) */
#define GC_MCARD_SIZE      0x00200000UL  /* 2 MB */

/* Standard Nintendo GameCube PADStatus button bitmask (matches flipper_si.sv Mode 3) */
#define GC_BTN_LEFT        (1U << 0)
#define GC_BTN_RIGHT       (1U << 1)
#define GC_BTN_DOWN        (1U << 2)
#define GC_BTN_UP          (1U << 3)
#define GC_BTN_Z           (1U << 4)
#define GC_BTN_R           (1U << 5)
#define GC_BTN_L           (1U << 6)
#define GC_BTN_A           (1U << 8)
#define GC_BTN_B           (1U << 9)
#define GC_BTN_X           (1U << 10)
#define GC_BTN_Y           (1U << 11)
#define GC_BTN_START       (1U << 12)
#define GC_MAGIC           0x47433236U   /* "GC26" */

/* ZynqMP PS Clocks, AXI Width (AFIFM), and DisplayPort Live Video/Audio registers */
#define CRL_APB_PHYS       0xFF5E0000UL
#define CRL_PL0_REF_CTRL   (0x0C0 / 4)
#define CRL_PL1_REF_CTRL   (0x0C4 / 4)
#define LPD_SLCR_AFI_PHYS  0xFF419000UL
#define AFIFM2_PHYS        0xFD380000UL  /* S_AXI_HP0_FPD */
#define AFIFM3_PHYS        0xFD390000UL  /* S_AXI_HP1_FPD (2-BRAM DP scaler) */
#define AFIFM4_PHYS        0xFD3A0000UL  /* S_AXI_HP2_FPD (Flipper GX + VI) */
#define AFIFM5_PHYS        0xFD3B0000UL  /* S_AXI_HP3_FPD (DSP/ARAM/AI/DI/MemCard) */
#define AFIFM_RDCTRL       (0x00 / 4)
#define AFIFM_WRCTRL       (0x14 / 4)

#define DP_TX_PHYS                 0xFD4A0000UL
#define DP_TX_LINK_BW_SET          (0x000 / 4)
#define DP_TX_AUDIO_CONTROL        (0x300 / 4)
#define DP_TX_AUDIO_CHANNELS       (0x304 / 4)
#define DP_TX_AUDIO_INFO_DATA0     (0x308 / 4)
#define DP_TX_M_AUD                (0x328 / 4)
#define DP_TX_N_AUD                (0x32C / 4)

#define V_BLEND_PHYS               0xFD4AA000UL
#define AV_BUF_PHYS                0xFD4AB000UL
#define AUD_MIXER_PHYS             0xFD4AC000UL
#define AUD_MIXER_VOLUME           (0x000 / 4)
#define AUD_MIXER_VOLUME_NO_SCALE  0x20002000U
#define AUD_MIXER_META_DATA        (0x004 / 4)
#define AUD_SOFT_RESET             (0xC00 / 4)
#define V_BLEND_SET_GLOBAL_ALPHA   (0x00C / 4)
#define V_BLEND_OUTPUT_VID_FMT     (0x014 / 4)
#define V_BLEND_LAYER0_CTRL        (0x018 / 4)
#define V_BLEND_LAYER1_CTRL        (0x01C / 4)
#define V_BLEND_IN1CSC_COEFF0      (0x044 / 4)
#define V_BLEND_IN1CSC_OFFSET0     (0x068 / 4)
#define V_BLEND_IN2CSC_COEFF0      (0x080 / 4)
#define V_BLEND_IN2CSC_OFFSET0     (0x0A4 / 4)
#define AV_BUF_OUTPUT              (0x070 / 4)
#define AV_BUF_CLK_SRC             (0x120 / 4)
#define AV_BUF_SRST_REG            (0x124 / 4)
#define AV_BUF_LIVE_VID_SF0        (0x218 / 4)
#define AV_BUF_LIVE_VID_CONFIG     (0x224 / 4)

/* AXI4-Lite Register Offsets (byte offsets / 4) */
#define REG_MAGIC          (0x00 / 4)
#define REG_CTRL           (0x04 / 4) /* [0]=gc_rst_n, [1]=di_done_pulse */
#define REG_STAT           (0x08 / 4) /* [0]=di_req, [1]=axi_err, [2]=dp_locked, [31:16]=vi_frames */
#define REG_DBG_PC         (0x0C / 4)
#define REG_DBG_INSNS      (0x10 / 4)
#define REG_DBG_R3         (0x14 / 4)
#define REG_DBG_DSP_PC     (0x18 / 4)
#define REG_BOOT_PC        (0x1C / 4)
#define REG_DI_OFF_WORDS   (0x20 / 4)
#define REG_DI_MEM_ADDR    (0x24 / 4)
#define REG_DI_LENGTH      (0x28 / 4)
#define REG_PAD0_LO        (0x30 / 4)
#define REG_PAD0_HI        (0x34 / 4)
#define REG_ROM_LOAD_ADDR  (0x40 / 4) /* [15:14]=0:IROM, 1:DROM, 2:EXI_FONT; [11:0]=word_addr */
#define REG_ROM_LOAD_DATA  (0x44 / 4)
#define REG_UART_FIFO      (0x48 / 4) /* [8]=valid, [7:0]=char */
#define REG_VI_DIM         (0x50 / 4) /* [31:16]=W, [15:0]=H */
#define REG_VI_CRC         (0x54 / 4)
#define REG_DBG_AUDIO      (0x58 / 4)
#define REG_AUD_FIFO_DATA  (0x5C / 4)
#define REG_AUD_FIFO_STAT  (0x60 / 4) /* [24:17]=pl_ovf, [16]=rate_32k, [11:0]=fifo_cnt */
#define REG_DBG_GX_STAT    (0x64 / 4) /* {cp_pst[4:0], efb_st[4:0], xf_st[7:0], tex_st[4:0], tev_st[3:0], dl, efb_b, xf_b, tex_b, tri_v} */
#define REG_DBG_CP_RPTR    (0x68 / 4)
#define REG_DBG_CP_WPTR    (0x6C / 4)
#define REG_DBG_PE_STAT    (0x70 / 4) /* {pe_finish_cnt[15:0], cp_cr[7:0], pe_icr[3:0], pend_fin, pend_cpy, pend_tok, ring_full} */
#define REG_DBG_GX_TRI_CNT (0x74 / 4)
#define REG_DBG_GX_BP_CNT  (0x78 / 4)
#define REG_DBG_MI_STAT    (0x7C / 4)

static volatile int g_run = 1;
static void on_sig(int s) { (void)s; g_run = 0; }

static inline uint32_t rd_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static inline void wr_be32(uint8_t *p, uint32_t v) {
    volatile uint8_t *vp = (volatile uint8_t *)p;
    vp[0] = (uint8_t)(v >> 24);
    vp[1] = (uint8_t)(v >> 16);
    vp[2] = (uint8_t)(v >> 8);
    vp[3] = (uint8_t)(v);
}


/* Safe Device-nGnRnE DDR4 accessors (avoids ARM64 dc zva / unaligned stp SIGBUS on /dev/mem O_SYNC) */
static void ddr_memset(uint8_t *dst, uint8_t val, size_t n) {
    size_t i = 0;
    while (i < n && (((uintptr_t)(dst + i)) & 3U) != 0) {
        ((volatile uint8_t *)dst)[i] = val;
        i++;
    }
    uint32_t w = (uint32_t)val | ((uint32_t)val << 8) | ((uint32_t)val << 16) | ((uint32_t)val << 24);
    volatile uint32_t *d32 = (volatile uint32_t *)(dst + i);
    size_t words = (n - i) >> 2;
    for (size_t j = 0; j < words; j++) d32[j] = w;
    i += words << 2;
    while (i < n) {
        ((volatile uint8_t *)dst)[i] = val;
        i++;
    }
}

static void ddr_memcpy_to(uint8_t *dst, const uint8_t *src, size_t n) {
    size_t i = 0;
    if ((((uintptr_t)dst | (uintptr_t)src) & 3U) == 0) {
        volatile uint32_t *d32 = (volatile uint32_t *)dst;
        const uint32_t *s32 = (const uint32_t *)src;
        size_t words = n >> 2;
        for (size_t j = 0; j < words; j++) d32[j] = s32[j];
        i = words << 2;
    }
    while (i < n) {
        ((volatile uint8_t *)dst)[i] = src[i];
        i++;
    }
}

static void ddr_memcpy_from(uint8_t *dst, const uint8_t *src, size_t n) {
    size_t i = 0;
    if ((((uintptr_t)dst | (uintptr_t)src) & 3U) == 0) {
        uint32_t *d32 = (uint32_t *)dst;
        const volatile uint32_t *s32 = (const volatile uint32_t *)src;
        size_t words = n >> 2;
        for (size_t j = 0; j < words; j++) d32[j] = s32[j];
        i = words << 2;
    }
    while (i < n) {
        dst[i] = ((const volatile uint8_t *)src)[i];
        i++;
    }
}

static ssize_t ddr_pread(int fd, uint8_t *dst, size_t len, off_t off) {
    static uint8_t bounce[65536];
    size_t done = 0;
    while (done < len) {
        size_t chunk = len - done;
        if (chunk > sizeof(bounce)) chunk = sizeof(bounce);
        ssize_t r = pread(fd, bounce, chunk, off + (off_t)done);
        if (r < 0) return done > 0 ? (ssize_t)done : -1;
        if (r == 0) break;
        ddr_memcpy_to(dst + done, bounce, (size_t)r);
        done += (size_t)r;
    }
    return (ssize_t)done;
}


/* Phase 5: 16 MB A53 DVD ISO RAM Read-Ahead Pre-Buffer (64 x 256 KB slots) */
#define ISO_CACHE_SLOTS   64U
#define ISO_CACHE_BLK_SH  18U /* 256 KB */
#define ISO_CACHE_BLK_SZ  (1U << ISO_CACHE_BLK_SH)
typedef struct {
    uint64_t tag;   /* block index, UINT64_MAX = invalid */
    size_t   valid; /* valid bytes loaded */
    uint8_t *buf;
} iso_cache_slot_t;
static iso_cache_slot_t g_iso_cache[ISO_CACHE_SLOTS];
static uint64_t g_iso_hits = 0, g_iso_misses = 0;

static void iso_cache_init(void) {
    for (uint32_t i = 0; i < ISO_CACHE_SLOTS; i++) {
        g_iso_cache[i].tag   = ~0ULL;
        g_iso_cache[i].valid = 0;
        g_iso_cache[i].buf   = (uint8_t *)malloc(ISO_CACHE_BLK_SZ);
    }
}
static void iso_cache_free(void) {
    for (uint32_t i = 0; i < ISO_CACHE_SLOTS; i++) {
        free(g_iso_cache[i].buf);
        g_iso_cache[i].buf = NULL;
    }
}
static ssize_t ddr_pread_cached(int fd, uint8_t *dst, size_t n, uint64_t off) {
    size_t done = 0;
    while (done < n) {
        uint64_t cur   = off + done;
        uint64_t blk   = cur >> ISO_CACHE_BLK_SH;
        uint32_t boff  = (uint32_t)(cur & (ISO_CACHE_BLK_SZ - 1U));
        uint32_t slot  = (uint32_t)(blk & (ISO_CACHE_SLOTS - 1U));
        iso_cache_slot_t *s = &g_iso_cache[slot];
        if (!s->buf) {
            ssize_t r = ddr_pread(fd, dst + done, n - done, (off_t)cur);
            return (r > 0) ? (ssize_t)(done + (size_t)r) : (ssize_t)done;
        }
        if (s->tag != blk) {
            ssize_t r = pread(fd, s->buf, ISO_CACHE_BLK_SZ, (off_t)(blk << ISO_CACHE_BLK_SH));
            s->tag   = blk;
            s->valid = (r > 0) ? (size_t)r : 0;
            g_iso_misses++;
        } else {
            g_iso_hits++;
        }
        if (boff >= s->valid) break;
        size_t avail = s->valid - boff;
        size_t chunk = (n - done < avail) ? (n - done) : avail;
        ddr_memcpy_to(dst + done, s->buf + boff, chunk);
        done += chunk;
    }
    return (ssize_t)done;
}

static ssize_t ddr_pwrite(int fd, const uint8_t *src, size_t len, off_t off) {
    static uint8_t bounce[65536];
    size_t done = 0;
    while (done < len) {
        size_t chunk = len - done;
        if (chunk > sizeof(bounce)) chunk = sizeof(bounce);
        ddr_memcpy_from(bounce, src + done, chunk);
        ssize_t w = pwrite(fd, bounce, chunk, off + (off_t)done);
        if (w < 0) return done > 0 ? (ssize_t)done : -1;
        if (w == 0) break;
        done += (size_t)w;
    }
    return (ssize_t)done;
}

static volatile uint32_t *map_page(int memfd, uint64_t phys) {
    void *p = mmap(NULL, 0x1000, PROT_READ | PROT_WRITE, MAP_SHARED, memfd, (off_t)phys);
    if (p == MAP_FAILED) {
        fprintf(stderr, "ERROR: mmap(0x%08llx) failed: %s\n", (unsigned long long)phys, strerror(errno));
        return NULL;
    }
    return (volatile uint32_t *)p;
}

/* Safe ZynqMP PS setup: enable PL1 100 MHz, LPD HPM0 32-bit, HP0 64-bit */
typedef struct {
    bool saved;
    uint32_t lpd_afi_fs;
    uint32_t fm_rd[4];
    uint32_t fm_wr[4];
} ps_axi_save_t;

static ps_axi_save_t g_axi_save = {0};

static void restore_ps_axi_widths(int memfd) {
    if (!g_axi_save.saved) return;
    static const off_t fm_addrs[4] = { AFIFM2_PHYS, AFIFM3_PHYS, AFIFM4_PHYS, AFIFM5_PHYS };
    for (int i = 0; i < 4; i++) {
        volatile uint32_t *fm = map_page(memfd, fm_addrs[i]);
        if (fm) {
            fm[AFIFM_RDCTRL] = g_axi_save.fm_rd[i];
            fm[AFIFM_WRCTRL] = g_axi_save.fm_wr[i];
            printf("[ag_gc_host] Restored AFIFM%d: RD=0x%08X WR=0x%08X\n",
                   i + 2, fm[AFIFM_RDCTRL], fm[AFIFM_WRCTRL]);
            munmap((void *)fm, 0x1000);
        }
    }
    volatile uint32_t *lpd_afi = map_page(memfd, LPD_SLCR_AFI_PHYS);
    if (lpd_afi) {
        lpd_afi[0] = g_axi_save.lpd_afi_fs;
        printf("[ag_gc_host] Restored LPD_SLCR.AFI_FS=0x%08X\n", lpd_afi[0]);
        munmap((void *)lpd_afi, 0x1000);
    }
    g_axi_save.saved = false;
}

static int configure_ps_for_pl(int memfd) {
    volatile uint32_t *crl = map_page(memfd, CRL_APB_PHYS);
    if (!crl) return -1;
    uint32_t pl0 = crl[CRL_PL0_REF_CTRL];
    uint32_t pl1 = crl[CRL_PL1_REF_CTRL];
    printf("[ag_gc_host] CRL_APB: PL0=0x%08X PL1=0x%08X\n", pl0, pl1);
    if ((pl1 & (1u << 24)) == 0) {
        uint32_t div0 = (pl1 >> 8) & 0x3Fu;
        uint32_t new_pl1 = (div0 == 0) ? 0x01010F00u : (pl1 | (1u << 24));
        crl[CRL_PL1_REF_CTRL] = new_pl1;
        usleep(1000);
        printf("[ag_gc_host] Enabled PL1_REF_CTRL=0x%08X (readback=0x%08X)\n", new_pl1, crl[CRL_PL1_REF_CTRL]);
    }
    munmap((void *)crl, 0x1000);

    volatile uint32_t *lpd_afi = map_page(memfd, LPD_SLCR_AFI_PHYS);
    if (!lpd_afi) return -1;
    uint32_t afi_fs = lpd_afi[0];
    g_axi_save.lpd_afi_fs = afi_fs;
    uint32_t new_afi_fs = afi_fs & ~(3u << 8); /* 32-bit M_AXI_HPM0_LPD */
    if (new_afi_fs != afi_fs) lpd_afi[0] = new_afi_fs;
    printf("[ag_gc_host] LPD_SLCR.AFI_FS: 0x%08X -> 0x%08X\n", afi_fs, lpd_afi[0]);
    munmap((void *)lpd_afi, 0x1000);

    volatile uint32_t *fm = map_page(memfd, AFIFM2_PHYS);
    if (!fm) return -1;
    uint32_t rd = fm[AFIFM_RDCTRL];
    uint32_t wr = fm[AFIFM_WRCTRL];
    g_axi_save.fm_rd[0] = rd; g_axi_save.fm_wr[0] = wr;
    fm[AFIFM_RDCTRL] = (rd & ~3u) | 1u; /* 64-bit S_AXI_HP0_FPD */
    fm[AFIFM_WRCTRL] = (wr & ~3u) | 1u;
    printf("[ag_gc_host] AFIFM2 (HP0 64-bit): RD=0x%08X->0x%08X WR=0x%08X->0x%08X\n",
           rd, fm[AFIFM_RDCTRL], wr, fm[AFIFM_WRCTRL]);
    munmap((void *)fm, 0x1000);

    volatile uint32_t *fm3 = map_page(memfd, AFIFM3_PHYS);
    if (!fm3) return -1;
    uint32_t rd3 = fm3[AFIFM_RDCTRL];
    uint32_t wr3 = fm3[AFIFM_WRCTRL];
    g_axi_save.fm_rd[1] = rd3; g_axi_save.fm_wr[1] = wr3;
    fm3[AFIFM_RDCTRL] = (rd3 & ~3u) | 1u; /* 64-bit S_AXI_HP1_FPD (DP scaler) */
    fm3[AFIFM_WRCTRL] = (wr3 & ~3u) | 1u;
    printf("[ag_gc_host] AFIFM3 (HP1 64-bit): RD=0x%08X->0x%08X WR=0x%08X->0x%08X\n",
           rd3, fm3[AFIFM_RDCTRL], wr3, fm3[AFIFM_WRCTRL]);
    munmap((void *)fm3, 0x1000);

    volatile uint32_t *fm4 = map_page(memfd, AFIFM4_PHYS);
    if (!fm4) return -1;
    uint32_t rd4 = fm4[AFIFM_RDCTRL];
    uint32_t wr4 = fm4[AFIFM_WRCTRL];
    g_axi_save.fm_rd[2] = rd4; g_axi_save.fm_wr[2] = wr4;
    fm4[AFIFM_RDCTRL] = (rd4 & ~3u) | 1u; /* 64-bit S_AXI_HP2_FPD (GX + VI) */
    fm4[AFIFM_WRCTRL] = (wr4 & ~3u) | 1u;
    printf("[ag_gc_host] AFIFM4 (HP2 64-bit): RD=0x%08X->0x%08X WR=0x%08X->0x%08X\n",
           rd4, fm4[AFIFM_RDCTRL], wr4, fm4[AFIFM_WRCTRL]);
    munmap((void *)fm4, 0x1000);

    volatile uint32_t *fm5 = map_page(memfd, AFIFM5_PHYS);
    if (!fm5) return -1;
    uint32_t rd5 = fm5[AFIFM_RDCTRL];
    uint32_t wr5 = fm5[AFIFM_WRCTRL];
    g_axi_save.fm_rd[3] = rd5; g_axi_save.fm_wr[3] = wr5;
    g_axi_save.saved = true;
    fm5[AFIFM_RDCTRL] = (rd5 & ~3u) | 1u; /* 64-bit S_AXI_HP3_FPD (DSP/ARAM/AI/DI) */
    fm5[AFIFM_WRCTRL] = (wr5 & ~3u) | 1u;
    printf("[ag_gc_host] AFIFM5 (HP3 64-bit): RD=0x%08X->0x%08X WR=0x%08X->0x%08X\n",
           rd5, fm5[AFIFM_RDCTRL], wr5, fm5[AFIFM_WRCTRL]);
    munmap((void *)fm5, 0x1000);

    usleep(10000);
    return 0;
}

typedef struct {
    bool active;
    volatile uint32_t *dptx;
    volatile uint32_t *blend;
    volatile uint32_t *avbuf;
    volatile uint32_t *aud;
    uint32_t aud_vol, aud_meta, aud_srst;
    uint32_t dp_aud_ctrl, dp_aud_ch, dp_m_aud, dp_n_aud, dp_aud_info[8];
    uint32_t av_output, av_clk_src, av_live_cfg, av_live_sf[3];
    uint32_t bl_alpha, bl_out_fmt, bl_l0_ctrl, bl_l1_ctrl;
    uint32_t bl_in1_coeff[9], bl_in1_off[3], bl_in2_coeff[9], bl_in2_off[3];
} dp_live_state_t;

static int dp_enable_live_video(int memfd, dp_live_state_t *s) {
    memset(s, 0, sizeof(*s));
    s->dptx  = map_page(memfd, DP_TX_PHYS);
    s->blend = map_page(memfd, V_BLEND_PHYS);
    s->avbuf = map_page(memfd, AV_BUF_PHYS);
    s->aud   = map_page(memfd, AUD_MIXER_PHYS);
    if (!s->dptx || !s->blend || !s->avbuf || !s->aud) return -1;
    s->aud_vol  = s->aud[AUD_MIXER_VOLUME];
    s->aud_meta = s->aud[AUD_MIXER_META_DATA];
    s->aud_srst = s->aud[AUD_SOFT_RESET];

    s->dp_aud_ctrl = s->dptx[DP_TX_AUDIO_CONTROL];
    s->dp_aud_ch   = s->dptx[DP_TX_AUDIO_CHANNELS];
    s->dp_m_aud    = s->dptx[DP_TX_M_AUD];
    s->dp_n_aud    = s->dptx[DP_TX_N_AUD];
    for (int i = 0; i < 8; i++) s->dp_aud_info[i] = s->dptx[DP_TX_AUDIO_INFO_DATA0 + i];

    s->av_output   = s->avbuf[AV_BUF_OUTPUT];
    s->av_clk_src  = s->avbuf[AV_BUF_CLK_SRC];
    s->av_live_cfg = s->avbuf[AV_BUF_LIVE_VID_CONFIG];
    for (int i = 0; i < 3; i++) s->av_live_sf[i] = s->avbuf[AV_BUF_LIVE_VID_SF0 + i];

    s->bl_alpha   = s->blend[V_BLEND_SET_GLOBAL_ALPHA];
    s->bl_out_fmt = s->blend[V_BLEND_OUTPUT_VID_FMT];
    s->bl_l0_ctrl = s->blend[V_BLEND_LAYER0_CTRL];
    s->bl_l1_ctrl = s->blend[V_BLEND_LAYER1_CTRL];
    for (int i = 0; i < 9; i++) s->bl_in1_coeff[i] = s->blend[V_BLEND_IN1CSC_COEFF0 + i];
    for (int i = 0; i < 3; i++) s->bl_in1_off[i]   = s->blend[V_BLEND_IN1CSC_OFFSET0 + i];
    for (int i = 0; i < 9; i++) s->bl_in2_coeff[i] = s->blend[V_BLEND_IN2CSC_COEFF0 + i];
    for (int i = 0; i < 3; i++) s->bl_in2_off[i]   = s->blend[V_BLEND_IN2CSC_OFFSET0 + i];

    s->avbuf[AV_BUF_SRST_REG] = 0x2u;
    s->avbuf[AV_BUF_CLK_SRC]  = 0x2u; /* PL live video clock, PS audio clock (ALSA zynqmp_dp_audio) */
    s->avbuf[AV_BUF_LIVE_VID_CONFIG] = 0x1u; /* RGB 8bpc */
    for (int i = 0; i < 3; i++) s->avbuf[AV_BUF_LIVE_VID_SF0 + i] = 0x10101u;
    s->avbuf[AV_BUF_OUTPUT] = 0x10u; /* VID1/2=PL live, AUD1=Memory (ALSA DPDMA pcmC0D0p) */

    s->blend[V_BLEND_OUTPUT_VID_FMT]   = 0x0u;
    s->blend[V_BLEND_LAYER0_CTRL]      = 0x2u;
    s->blend[V_BLEND_LAYER1_CTRL]      = 0x0u;
    s->blend[V_BLEND_SET_GLOBAL_ALPHA] = 0x1u;
    static const uint32_t id_csc[9] = { 0x1000, 0, 0,  0, 0x1000, 0,  0, 0, 0x1000 };
    for (int i = 0; i < 9; i++) {
        s->blend[V_BLEND_IN1CSC_COEFF0 + i] = id_csc[i];
        s->blend[V_BLEND_IN2CSC_COEFF0 + i] = 0;
    }
    for (int i = 0; i < 3; i++) {
        s->blend[V_BLEND_IN1CSC_OFFSET0 + i] = 0;
        s->blend[V_BLEND_IN2CSC_OFFSET0 + i] = 0;
    }

    usleep(1000);
    s->avbuf[AV_BUF_SRST_REG] = 0x0u;
    s->active = true;
    printf("[ag_gc_host] DisplayPort switched to PL Live Video + ALSA DPDMA Audio (AV_OUT=0x%08X CLK=0x%X)\n",
           s->avbuf[AV_BUF_OUTPUT], s->avbuf[AV_BUF_CLK_SRC]);
    return 0;
}

static void dp_restore_fb(dp_live_state_t *s) {
    if (!s->active) return;
    s->avbuf[AV_BUF_SRST_REG] = 0x2u;
    s->avbuf[AV_BUF_CLK_SRC]  = s->av_clk_src;
    s->avbuf[AV_BUF_LIVE_VID_CONFIG] = s->av_live_cfg;
    for (int i = 0; i < 3; i++) s->avbuf[AV_BUF_LIVE_VID_SF0 + i] = s->av_live_sf[i];
    s->avbuf[AV_BUF_OUTPUT] = s->av_output;

    s->blend[V_BLEND_OUTPUT_VID_FMT]   = s->bl_out_fmt;
    s->blend[V_BLEND_LAYER0_CTRL]      = s->bl_l0_ctrl;
    s->blend[V_BLEND_LAYER1_CTRL]      = s->bl_l1_ctrl;
    s->blend[V_BLEND_SET_GLOBAL_ALPHA] = s->bl_alpha;
    for (int i = 0; i < 9; i++) {
        s->blend[V_BLEND_IN1CSC_COEFF0 + i] = s->bl_in1_coeff[i];
        s->blend[V_BLEND_IN2CSC_COEFF0 + i] = s->bl_in2_coeff[i];
    }
    for (int i = 0; i < 3; i++) {
        s->blend[V_BLEND_IN1CSC_OFFSET0 + i] = s->bl_in1_off[i];
        s->blend[V_BLEND_IN2CSC_OFFSET0 + i] = s->bl_in2_off[i];
    }
    /* Audio registers remain owned by Linux zynqmp_dp_audio */
    usleep(1000);
    s->avbuf[AV_BUF_SRST_REG] = 0x0u;
    munmap((void *)s->dptx,  0x1000);
    munmap((void *)s->blend, 0x1000);
    munmap((void *)s->avbuf, 0x1000);
    munmap((void *)s->aud,   0x1000);
    s->active = false;
    printf("[ag_gc_host] DisplayPort cleanly restored to Linux fb0.\n");
}

/* ============================================================================
 * ALSA DPDMA (/dev/snd/pcmC0D0p) Real-Time Playback Thread (Zero libasound!)
 * Drains PL 2048-frame Stereo S16_LE PCM FIFO (0x5C/0x60) -> 48 kHz HDMI Audio.
 * Uses a 64-tap Kaiser-windowed polyphase sinc ASRC (no libm required) with
 * PI-controlled fractional clock-drift tracking: >82 dB ultrasonic anti-imaging
 * above 16 kHz for 32 kHz -> 48 kHz, zero sample drops, zero silence insertion.
 * ============================================================================ */
#define ALSA_PERIOD_FRAMES 384u
#define ALSA_PERIODS       8u
#define ALSA_BUFFER_FRAMES (ALSA_PERIOD_FRAMES * ALSA_PERIODS)
#define ALSA_START_PERIODS 4u  /* 1536 frames = 32 ms midpoint of 64 ms ALSA ring */

#define ASRC_TAPS          64u
#define ASRC_HALF          (ASRC_TAPS / 2u)
#define ASRC_PHASES        128u
#define ASRC_RING_SIZE     4096u
#define ASRC_RING_MASK     (ASRC_RING_SIZE - 1u)

typedef struct {
    volatile uint32_t *mmio;
    volatile bool      run;
    bool               started;
    pthread_t          tid;
    uint64_t           frames_written;
    uint32_t           xruns;
    uint32_t           host_ring_ovf;
    uint32_t           last_pl_ovf;
    bool               last_rate_32k;
    int                last_drift_ppm;
    int                rt_ok;
    const char        *wav_tap_path;
    uint64_t           wav_tap_frames;
} alsa_audio_ctx_t;

static double asrc_sqrt(double x) {
    if (x <= 0.0) return 0.0;
    double g = 0.5 * (x + 1.0);
    for (int i = 0; i < 10; i++) g = 0.5 * (g + x / g);
    return g;
}

static double asrc_bessel_i0(double x) {
    double s = 1.0, t = 1.0, y = 0.25 * x * x;
    for (int k = 1; k < 25; k++) {
        t *= y / ((double)k * (double)k);
        s += t;
        if (t < 1e-12 * s) break;
    }
    return s;
}

static double asrc_sin_pi(double x) {
    long k = (long)(x * 0.5 + (x >= 0.0 ? 0.5 : -0.5));
    x -= 2.0 * (double)k;
    if (x > 0.5)       x =  1.0 - x;
    else if (x < -0.5) x = -1.0 - x;
    double t = 3.14159265358979323846 * x;
    double t2 = t * t;
    return t * (1.0 - t2 / 6.0 * (1.0 - t2 / 20.0 * (1.0 - t2 / 42.0 *
               (1.0 - t2 / 72.0 * (1.0 - t2 / 110.0 * (1.0 - t2 / 156.0))))));
}

static void asrc_init_table(float tbl[ASRC_PHASES + 1u][ASRC_TAPS]) {
    const double beta = 8.0;
    const double fc = 0.468; /* 14.98 kHz @ 32 kHz: +-0.05 dB to 14 kHz, >82 dB stop >= 16.5 kHz */
    const double inv_i0 = 1.0 / asrc_bessel_i0(beta);
    for (uint32_t p = 0; p <= ASRC_PHASES; p++) {
        double frac = (double)p / (double)ASRC_PHASES;
        double sum = 0.0;
        double tmp[ASRC_TAPS];
        for (uint32_t m = 0; m < ASRC_TAPS; m++) {
            double u = ((double)m - (double)(ASRC_HALF - 1u)) - frac;
            double r = u / (double)ASRC_HALF;
            double w = (r <= -1.0 || r >= 1.0) ? 0.0
                     : asrc_bessel_i0(beta * asrc_sqrt(1.0 - r * r)) * inv_i0;
            double x = 2.0 * fc * u;
            double sinc = (x > -1e-12 && x < 1e-12) ? 1.0
                        : asrc_sin_pi(x) / (3.14159265358979323846 * x);
            tmp[m] = 2.0 * fc * sinc * w;
            sum += tmp[m];
        }
        double inv_sum = (sum != 0.0) ? (1.0 / sum) : 1.0;
        for (uint32_t m = 0; m < ASRC_TAPS; m++) {
            tbl[p][m] = (float)(tmp[m] * inv_sum);
        }
    }
}

static inline int16_t asrc_clamp16(float v) {
    int32_t iv = (v >= 0.0f) ? (int32_t)(v + 0.5f) : (int32_t)(v - 0.5f);
    if (iv >  32767) return  32767;
    if (iv < -32768) return -32768;
    return (int16_t)iv;
}

static void alsa_mask_set(struct snd_mask *m, unsigned int bit) {
    m->bits[bit / 32] |= (1u << (bit % 32));
}

static void alsa_interval_set(struct snd_interval *i, unsigned int val) {
    i->min = val; i->max = val; i->openmin = 0; i->openmax = 0; i->integer = 1; i->empty = 0;
}

static int alsa_open_pcm(void) {
    int fd = open("/dev/snd/pcmC0D0p", O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "[ag_gc_host] WARNING: open /dev/snd/pcmC0D0p failed: %s\n", strerror(errno));
        return -1;
    }
    struct snd_pcm_hw_params hp;
    memset(&hp, 0, sizeof(hp));
    for (int i = 0; i <= SNDRV_PCM_HW_PARAM_LAST_MASK - SNDRV_PCM_HW_PARAM_FIRST_MASK; i++)
        memset(hp.masks[i].bits, 0xFF, sizeof(hp.masks[i].bits));
    for (int i = 0; i <= SNDRV_PCM_HW_PARAM_LAST_INTERVAL - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL; i++) {
        hp.intervals[i].min = 0;
        hp.intervals[i].max = ~0u;
    }
    hp.rmask = ~0u;
    hp.cmask = 0;

    memset(&hp.masks[SNDRV_PCM_HW_PARAM_ACCESS - SNDRV_PCM_HW_PARAM_FIRST_MASK], 0, sizeof(struct snd_mask));
    alsa_mask_set(&hp.masks[SNDRV_PCM_HW_PARAM_ACCESS - SNDRV_PCM_HW_PARAM_FIRST_MASK], SNDRV_PCM_ACCESS_RW_INTERLEAVED);
    memset(&hp.masks[SNDRV_PCM_HW_PARAM_FORMAT - SNDRV_PCM_HW_PARAM_FIRST_MASK], 0, sizeof(struct snd_mask));
    alsa_mask_set(&hp.masks[SNDRV_PCM_HW_PARAM_FORMAT - SNDRV_PCM_HW_PARAM_FIRST_MASK], SNDRV_PCM_FORMAT_S16_LE);

    alsa_interval_set(&hp.intervals[SNDRV_PCM_HW_PARAM_CHANNELS - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL], 2);
    alsa_interval_set(&hp.intervals[SNDRV_PCM_HW_PARAM_RATE - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL], 48000);
    alsa_interval_set(&hp.intervals[SNDRV_PCM_HW_PARAM_PERIOD_SIZE - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL], ALSA_PERIOD_FRAMES);
    alsa_interval_set(&hp.intervals[SNDRV_PCM_HW_PARAM_PERIODS - SNDRV_PCM_HW_PARAM_FIRST_INTERVAL], ALSA_PERIODS);

    if (ioctl(fd, SNDRV_PCM_IOCTL_HW_PARAMS, &hp) < 0) {
        fprintf(stderr, "[ag_gc_host] WARNING: ALSA HW_PARAMS failed: %s\n", strerror(errno));
        close(fd);
        return -1;
    }
    struct snd_pcm_sw_params sp;
    memset(&sp, 0, sizeof(sp));
    sp.tstamp_mode = SNDRV_PCM_TSTAMP_NONE;
    sp.period_step = 1;
    sp.avail_min = ALSA_PERIOD_FRAMES;
    sp.start_threshold = ALSA_PERIOD_FRAMES * ALSA_START_PERIODS;
    sp.stop_threshold = ALSA_BUFFER_FRAMES;
    sp.boundary = ALSA_BUFFER_FRAMES * 1024u;
    if (ioctl(fd, SNDRV_PCM_IOCTL_SW_PARAMS, &sp) < 0 ||
        ioctl(fd, SNDRV_PCM_IOCTL_PREPARE) < 0) {
        fprintf(stderr, "[ag_gc_host] WARNING: ALSA SW_PARAMS/PREPARE failed: %s\n", strerror(errno));
        close(fd);
        return -1;
    }
    return fd;
}

static uint32_t asrc_drain_pl(alsa_audio_ctx_t *ctx, int16_t *ring_l, int16_t *ring_r,
                              uint64_t *wr_seq, uint64_t rd_seq, bool *is_32k_out) {
    uint32_t st = ctx->mmio[REG_AUD_FIFO_STAT];
    uint32_t cnt = st & 0xFFFu;
    bool is_32k = ((st >> 16) & 1u) != 0;
    ctx->last_rate_32k = is_32k;
    ctx->last_pl_ovf   = (st >> 17) & 0xFFu;
    *is_32k_out = is_32k;

    const uint64_t max_occ = ASRC_RING_SIZE - ASRC_HALF - 16u;
    uint64_t occ = *wr_seq - rd_seq;
    uint32_t space = (occ < max_occ) ? (uint32_t)(max_occ - occ) : 0u;
    uint32_t n = (cnt < space) ? cnt : space;
    if (cnt > space) ctx->host_ring_ovf++;

    for (uint32_t i = 0; i < n; i++) {
        uint32_t w = ctx->mmio[REG_AUD_FIFO_DATA];
        uint32_t idx = (uint32_t)(*wr_seq & ASRC_RING_MASK);
        ring_l[idx] = (int16_t)(w & 0xFFFFu);
        ring_r[idx] = (int16_t)(w >> 16);
        (*wr_seq)++;
    }
    return n;
}

static void wav_write_header(FILE *fp, uint64_t frames) {
    uint32_t data_bytes = (frames > 0x3FFFFFF0ULL) ? 0xFFFFFFC0u : (uint32_t)(frames * 4ULL);
    uint32_t riff_size  = data_bytes + 36u;
    uint8_t hdr[44] = {
        'R','I','F','F',
        (uint8_t)(riff_size & 0xFF), (uint8_t)((riff_size >> 8) & 0xFF),
        (uint8_t)((riff_size >> 16) & 0xFF), (uint8_t)((riff_size >> 24) & 0xFF),
        'W','A','V','E', 'f','m','t',' ',
        16,0,0,0, 1,0, 2,0,
        0x80,0xBB,0x00,0x00, /* 48000 Hz */
        0x00,0xEE,0x02,0x00, /* 192000 B/s */
        4,0, 16,0,
        'd','a','t','a',
        (uint8_t)(data_bytes & 0xFF), (uint8_t)((data_bytes >> 8) & 0xFF),
        (uint8_t)((data_bytes >> 16) & 0xFF), (uint8_t)((data_bytes >> 24) & 0xFF)
    };
    rewind(fp);
    (void)fwrite(hdr, 1, sizeof(hdr), fp);
}

static void *alsa_audio_thread(void *arg) {
    alsa_audio_ctx_t *ctx = (alsa_audio_ctx_t *)arg;
    struct sched_param sp_rt;
    sp_rt.sched_priority = 20;
    ctx->rt_ok = (pthread_setschedparam(pthread_self(), SCHED_RR, &sp_rt) == 0);

    int fd = alsa_open_pcm();
    if (fd < 0) return NULL;
    FILE *wav_fp = NULL;
    uint64_t wav_frames = 0;
    if (ctx->wav_tap_path && ctx->wav_tap_path[0]) {
        wav_fp = fopen(ctx->wav_tap_path, "wb");
        if (wav_fp) {
            setvbuf(wav_fp, NULL, _IOFBF, 65536);
            wav_write_header(wav_fp, 0);
            printf("[ag_gc_host] WAV source tap enabled: %s (48 kHz S16_LE stereo)\n", ctx->wav_tap_path);
        } else {
            fprintf(stderr, "[ag_gc_host] WARNING: failed to open WAV tap %s: %s\n", ctx->wav_tap_path, strerror(errno));
        }
    }
    printf("[ag_gc_host] ALSA /dev/snd/pcmC0D0p streaming 48 kHz stereo PCM from PL FIFO (%u-frame period x %u, 64-tap Kaiser-sinc ASRC)\n",
           ALSA_PERIOD_FRAMES, ALSA_PERIODS);

    static float asrc_tbl[ASRC_PHASES + 1u][ASRC_TAPS];
    asrc_init_table(asrc_tbl);

    uint32_t out_buf[ALSA_PERIOD_FRAMES];
    int16_t  ring_l[ASRC_RING_SIZE];
    int16_t  ring_r[ASRC_RING_SIZE];
    memset(ring_l, 0, sizeof(ring_l));
    memset(ring_r, 0, sizeof(ring_r));

    uint64_t wr_seq = ASRC_HALF;
    uint64_t rd_seq = ASRC_HALF;
    double   frac_pos = 0.0;
    double   pi_int = 0.0;
    uint32_t primed_periods = 0;
    bool     prev_32k = true;
    bool     rate_init = false;

    while (ctx->run) {
        bool is_32k = true;
        asrc_drain_pl(ctx, ring_l, ring_r, &wr_seq, rd_seq, &is_32k);
        if (!rate_init) {
            prev_32k = is_32k;
            rate_init = true;
        } else if (is_32k != prev_32k) {
            prev_32k = is_32k;
            pi_int = 0.0;
        }

        const double nom_step   = is_32k ? (2.0 / 3.0) : 1.0;
        const double target_in  = is_32k ? 512.0 : 768.0; /* 16 ms host ring cushion */
        const uint32_t per_in   = is_32k ? 260u : 390u;
        const uint32_t min_need = per_in + ASRC_HALF + 8u;
        uint64_t avail = wr_seq - rd_seq;

        /* On the last pre-fill period that starts ALSA, wait until the host ring
         * also holds target_in (16 ms) so steady-state starts centered with zero xrun. */
        uint32_t wait_need = (primed_periods == (ALSA_START_PERIODS - 1u))
                           ? (per_in + (uint32_t)target_in)
                           : min_need;

        if (avail < wait_need) {
            usleep(500);
            continue;
        }

        double adj = 0.0;
        if (primed_periods >= ALSA_START_PERIODS) {
            double err = (double)avail - (target_in + (double)(is_32k ? 256u : 384u));
            pi_int += err;
            if (pi_int >  200000.0) pi_int =  200000.0;
            if (pi_int < -200000.0) pi_int = -200000.0;
            adj = 1.5e-5 * err + 1.5e-7 * pi_int;
            if (adj >  0.005) adj =  0.005;
            if (adj < -0.005) adj = -0.005;
            ctx->last_drift_ppm = (int)(adj * 1e6 + (adj >= 0.0 ? 0.5 : -0.5));
        }
        double step = nom_step * (1.0 + adj);

        for (uint32_t n = 0; n < ALSA_PERIOD_FRAMES; n++) {
            double pf = frac_pos * (double)ASRC_PHASES;
            uint32_t pi = (uint32_t)pf;
            if (pi >= ASRC_PHASES) pi = ASRC_PHASES - 1u;
            float alpha = (float)(pf - (double)pi);
            const float *c0 = asrc_tbl[pi];
            const float *c1 = asrc_tbl[pi + 1u];
            uint64_t base = rd_seq - (ASRC_HALF - 1u);
            float acc_l = 0.0f, acc_r = 0.0f;
            for (uint32_t m = 0; m < ASRC_TAPS; m++) {
                float c = c0[m] + alpha * (c1[m] - c0[m]);
                uint32_t idx = (uint32_t)((base + m) & ASRC_RING_MASK);
                acc_l += c * (float)ring_l[idx];
                acc_r += c * (float)ring_r[idx];
            }
            int16_t ol = asrc_clamp16(acc_l);
            int16_t or_ = asrc_clamp16(acc_r);
            out_buf[n] = (uint16_t)ol | ((uint32_t)(uint16_t)or_ << 16);

            frac_pos += step;
            uint32_t adv = (uint32_t)frac_pos;
            rd_seq += adv;
            frac_pos -= (double)adv;
        }

        uint32_t off = 0;
        while (off < ALSA_PERIOD_FRAMES && ctx->run) {
            struct snd_xferi x;
            x.result = 0;
            x.buf = &out_buf[off];
            x.frames = ALSA_PERIOD_FRAMES - off;
            if (ioctl(fd, SNDRV_PCM_IOCTL_WRITEI_FRAMES, &x) < 0) {
                if (errno == EPIPE || errno == ESTRPIPE) {
                    ctx->xruns++;
                    ioctl(fd, SNDRV_PCM_IOCTL_PREPARE);
                    primed_periods = 0;
                    pi_int = 0.0;
                    off = 0;
                    continue;
                }
                if (errno == EINTR) continue;
                fprintf(stderr, "[ag_gc_host] WARNING: ALSA WRITEI_FRAMES error: %s\n", strerror(errno));
                ctx->run = false;
                break;
            }
            if (x.result > 0) {
                if (wav_fp) {
                    (void)fwrite(&out_buf[off], sizeof(uint32_t), (size_t)x.result, wav_fp);
                    wav_frames += (uint64_t)x.result;
                }
                off += (uint32_t)x.result;
                ctx->frames_written += (uint64_t)x.result;
            }
        }
        if (primed_periods < ALSA_START_PERIODS) primed_periods++;
    }
    if (wav_fp) {
        wav_write_header(wav_fp, wav_frames);
        fclose(wav_fp);
        ctx->wav_tap_frames = wav_frames;
    }
    ioctl(fd, SNDRV_PCM_IOCTL_DROP);
    close(fd);
    return NULL;
}

static int alsa_audio_start(alsa_audio_ctx_t *ctx, volatile uint32_t *mmio, const char *wav_tap_path) {
    memset(ctx, 0, sizeof(*ctx));
    ctx->mmio = mmio;
    ctx->wav_tap_path = wav_tap_path;
    ctx->run = true;
    if (pthread_create(&ctx->tid, NULL, alsa_audio_thread, ctx) != 0) {
        ctx->run = false;
        return -1;
    }
    ctx->started = true;
    return 0;
}

static void alsa_audio_stop(alsa_audio_ctx_t *ctx) {
    if (!ctx->started) return;
    /* Sample live PL audio status BEFORE caller resets PL (REG_CTRL=0 clears ovf & AICR!) */
    uint32_t st = ctx->mmio[REG_AUD_FIFO_STAT];
    uint32_t pl_ovf = (st >> 17) & 0xFFu;
    bool rate_32k = ((st >> 16) & 1u) != 0;
    ctx->run = false;
    pthread_join(ctx->tid, NULL);
    ctx->started = false;
    if (ctx->last_pl_ovf > pl_ovf) pl_ovf = ctx->last_pl_ovf;
    printf("[ag_gc_host] ALSA audio stopped: frames=%llu xruns=%u pl_fifo_ovf=%u host_ring_ovf=%u rate=%s drift_ppm=%+d rt_sched=%s\n",
           (unsigned long long)ctx->frames_written, ctx->xruns, pl_ovf, ctx->host_ring_ovf,
           rate_32k ? "32kHz->48kHz" : "48kHz",
           ctx->last_drift_ppm, ctx->rt_ok ? "ok" : "failed");
    if (ctx->wav_tap_path && ctx->wav_tap_path[0]) {
        printf("[ag_gc_host] WAV source tap closed: %s (frames=%llu, %.2f s)\n",
               ctx->wav_tap_path, (unsigned long long)ctx->wav_tap_frames, (double)ctx->wav_tap_frames / 48000.0);
    }
}

/* Verify 0x40000000..0x43FFFFFF does not overlap Linux System RAM */
static int check_iomem_safe(void) {
    FILE *f = fopen("/proc/iomem", "r");
    if (!f) {
        fprintf(stderr, "FATAL: cannot open /proc/iomem (%s); failing closed to protect Linux RAM!\n",
                strerror(errno));
        return -1;
    }
    char line[256];
    int overlap = 0;
    while (fgets(line, sizeof(line), f)) {
        if (!strstr(line, "System RAM")) continue;
        unsigned long long lo = 0, hi = 0;
        if (sscanf(line, " %llx-%llx", &lo, &hi) == 2) {
            if (lo < (GC_DDR_BASE + GC_DDR_SIZE) && hi >= GC_DDR_BASE) {
                fprintf(stderr, "FATAL: PL DDR4 0x%08lX..0x%08lX overlaps Linux System RAM %llx-%llx!\n",
                        GC_DDR_BASE, GC_DDR_BASE + GC_DDR_SIZE - 1, lo, hi);
                overlap = 1;
            }
        }
    }
    fclose(f);
    return overlap ? -1 : 0;
}

typedef struct {
    uint32_t entry_pc;
    uint32_t dol_off;
    uint32_t fst_off;
    uint32_t fst_size;
    uint32_t bss_end;
    char     game_id[8];
    char     title[65];
} gc_boot_info_t;

static int load_dol_into_mem1(int fd, uint32_t dol_off, uint8_t *mem1, gc_boot_info_t *info) {
    uint8_t hdr[0x100];
    if (pread(fd, hdr, sizeof(hdr), dol_off) != (ssize_t)sizeof(hdr)) {
        perror("pread DOL header");
        return -1;
    }
    uint32_t bss_addr = rd_be32(hdr + 0xD8);
    uint32_t bss_size = rd_be32(hdr + 0xDC);
    uint32_t entry    = rd_be32(hdr + 0xE0);
    uint32_t max_end  = 0x80003100U;

    /* Clear BSS FIRST: Dolphin SDK DOLs (incl. Wind Waker) have .bss straddling .sdata/.sdata2! */
    if (bss_size) {
        uint32_t pa = bss_addr & 0x01FFFFFFU;
        if (pa + bss_size <= GC_MEM1_SIZE)
            ddr_memset(mem1 + pa, 0, bss_size);
        if (bss_addr + bss_size > max_end) max_end = bss_addr + bss_size;
    }
    for (int i = 0; i < 18; i++) {
        uint32_t foff = rd_be32(hdr + i * 4);
        uint32_t addr = rd_be32(hdr + 0x48 + i * 4);
        uint32_t size = rd_be32(hdr + 0x90 + i * 4);
        if (!size) continue;
        uint32_t pa = addr & 0x01FFFFFFU;
        if (pa + size > GC_MEM1_SIZE) {
            fprintf(stderr, "ERROR: DOL section %d (0x%08X + 0x%X) exceeds 24 MB MEM1\n", i, addr, size);
            return -1;
        }
        ssize_t got = ddr_pread(fd, mem1 + pa, size, dol_off + foff);
        if (got != (ssize_t)size) {
            fprintf(stderr, "ERROR: short read on DOL section %d (%zd/%u)\n", i, got, size);
            return -1;
        }
        if (addr + size > max_end) max_end = addr + size;
    }
    info->entry_pc = entry;
    info->bss_end  = (max_end + 0x1FU) & ~0x1FU;
    return 0;
}

static int stage_media_into_mem1(int fd, const char *path, uint8_t *mem1, gc_boot_info_t *info) {
    memset(info, 0, sizeof(*info));
    ddr_memset(mem1, 0, 0x3100);

    struct stat st;
    if (fstat(fd, &st) != 0) { perror("fstat"); return -1; }

    uint8_t probe[0x440];
    ssize_t n = pread(fd, probe, sizeof(probe), 0);
    if (n < 0x100) { fprintf(stderr, "File too small: %s\n", path); return -1; }

    uint32_t gc_magic = (n >= 0x20) ? rd_be32(probe + 0x1C) : 0;
    bool is_iso = (gc_magic == 0xC2339F3DU);

    if (is_iso) {
        memcpy(info->game_id, probe, 6);
        memcpy(info->title, probe + 0x20, 64);
        info->dol_off  = rd_be32(probe + 0x420);
        info->fst_off  = rd_be32(probe + 0x424);
        info->fst_size = rd_be32(probe + 0x428);
        uint32_t fst_max = rd_be32(probe + 0x42C);
        if (fst_max < info->fst_size) fst_max = info->fst_size;

        ddr_memcpy_to(mem1, probe, 0x20);
        uint32_t fst_pa = (GC_MEM1_SIZE - ((fst_max + 0xFFU) & ~0xFFU)) & ~0x1FU;
        if (info->fst_size > 0 && fst_pa + info->fst_size <= GC_MEM1_SIZE) {
            if (ddr_pread(fd, mem1 + fst_pa, info->fst_size, info->fst_off) != (ssize_t)info->fst_size) {
                perror("pread FST");
                return -1;
            }
        }
        uint32_t bi2_pa = (fst_pa - 0x2000U) & ~0x1FU;
        (void)ddr_pread(fd, mem1 + bi2_pa, 0x2000, 0x0440);

        if (load_dol_into_mem1(fd, info->dol_off, mem1, info) != 0) return -1;

        wr_be32(mem1 + 0x0020, 0x0D15EA5EU);          /* Boot magic */
        wr_be32(mem1 + 0x0024, 0x00000001U);          /* Version */
        wr_be32(mem1 + 0x0028, GC_MEM1_SIZE);         /* Physical MEM1 = 24 MB */
        wr_be32(mem1 + 0x002C, 0x00000001U);          /* Console type: Retail DOL-001 */
        wr_be32(mem1 + 0x0030, 0x00000000U);          /* ArenaLo=0: authentic IPL; OSInit places above boot stack! */
        wr_be32(mem1 + 0x0034, 0x80000000U | bi2_pa); /* ArenaHi (below BI2/FST) */
        wr_be32(mem1 + 0x0038, 0x80000000U | fst_pa); /* FST Location */
        wr_be32(mem1 + 0x003C, fst_max);              /* FST Max Size */
        wr_be32(mem1 + 0x00CC, 0x00000000U);          /* VI TV Mode: NTSC */
        wr_be32(mem1 + 0x00D0, 0x01000000U);          /* ARAM Size: 16 MB */
        wr_be32(mem1 + 0x00EC, 0x81800000U);          /* End of MEM1 */
        wr_be32(mem1 + 0x00F0, GC_MEM1_SIZE);         /* Simulated MEM1 size */
        wr_be32(mem1 + 0x00F4, 0x80000000U | bi2_pa); /* DVD BI2 ptr */
        wr_be32(mem1 + 0x00F8, 162000000U);           /* Flipper Bus Clock = 162 MHz */
        wr_be32(mem1 + 0x00FC, 486000000U);           /* Gekko CPU Clock = 486 MHz */
        printf("[ag_gc_host] ISO %s (%s): DOL@0x%08X entry=0x%08X FST@0x%08X (%u B) ArenaHi=0x%08X\n",
               info->game_id, info->title, info->dol_off, info->entry_pc,
               0x80000000U | fst_pa, info->fst_size, 0x80000000U | bi2_pa);
    } else {
        strcpy(info->game_id, "DOL001");
        strncpy(info->title, path, 64);
        if (load_dol_into_mem1(fd, 0, mem1, info) != 0) return -1;
        wr_be32(mem1 + 0x0020, 0x0D15EA5EU);
        wr_be32(mem1 + 0x0028, GC_MEM1_SIZE);
        wr_be32(mem1 + 0x002C, 0x00000001U);
        wr_be32(mem1 + 0x0030, 0x00000000U);
        wr_be32(mem1 + 0x0034, 0x817FE000U);
        wr_be32(mem1 + 0x00CC, 0x00000000U);
        wr_be32(mem1 + 0x00D0, 0x01000000U);
        wr_be32(mem1 + 0x00F0, GC_MEM1_SIZE);
        wr_be32(mem1 + 0x00F8, 162000000U);
        wr_be32(mem1 + 0x00FC, 486000000U);
        printf("[ag_gc_host] DOL %s: entry=0x%08X\n", path, info->entry_pc);
    }
    return 0;
}

static void load_bram_file(volatile uint32_t *mmio, uint32_t target_sel, const char *path, int word_bytes) {
    if (!path || !*path) return;
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return; }
    uint8_t buf[8192];
    size_t n = fread(buf, 1, sizeof(buf), f);
    fclose(f);
    mmio[REG_ROM_LOAD_ADDR] = (target_sel << 14);
    for (size_t i = 0; i + (size_t)word_bytes <= n; i += (size_t)word_bytes) {
        uint32_t w = (word_bytes == 2)
            ? (((uint32_t)buf[i] << 8) | buf[i + 1])
            : rd_be32(buf + i);
        mmio[REG_ROM_LOAD_DATA] = w;
    }
    printf("[ag_gc_host] Loaded %zu bytes from %s -> BRAM target %u\n", n, path, target_sel);
}

static void gc_card_checksum(const uint8_t *buf, size_t len, uint16_t *out1, uint16_t *out2) {
    uint16_t c1 = 0, c2 = 0;
    for (size_t i = 0; i + 1 < len; i += 2) {
        uint16_t w = (uint16_t)(((uint16_t)buf[i] << 8) | buf[i + 1]);
        c1 = (uint16_t)(c1 + w);
        c2 = (uint16_t)(c2 + (uint16_t)(~w));
    }
    if (c1 == 0xFFFF) c1 = 0;
    if (c2 == 0xFFFF) c2 = 0;
    *out1 = c1;
    *out2 = c2;
}

static void init_formatted_memcard_2mb(uint8_t *ddr_mc) {
    /* Build a clean, Dolphin-SDK-compliant formatted 251-block (16 Mbit / 2 MB) NTSC-U Memory Card */
    uint8_t *tmp = (uint8_t *)malloc(0xA000); /* First 5 system blocks (40 KB) */
    if (!tmp) {
        ddr_memset(ddr_mc, 0xFF, GC_MCARD_SIZE);
        return;
    }
    memset(tmp, 0xFF, 0xA000);

    /* Block 0 (0x0000..0x01FF): Header (Dolphin SDK VerifyID-compliant serial = LCG(formatTime) + flashID[0]).
     * Unused header bytes (0x0026..0x01FB, incl. update counter at 0x01FA) must stay 0xFF, as on a
     * Nintendo-formatted card; zeroing them makes CARDMount flag the card as broken. */
    uint64_t format_time = 0x0000000030E00000ULL;
    for (int i = 0; i < 8; i++) tmp[0x0C + i] = (uint8_t)(format_time >> (56 - i * 8));
    uint64_t rnd = format_time;
    for (int i = 0; i < 12; i++) {
        rnd = (((rnd * 0x0000000041C64E6DULL) + 0x0000000000003039ULL) >> 16);
        tmp[0x00 + i] = (uint8_t)(rnd & 0xFFU); /* sramEx.flashID[0][i] == 0x00 */
        rnd = (((rnd * 0x0000000041C64E6DULL) + 0x0000000000003039ULL) >> 16) & 0x7FFFULL;
    }
    memset(tmp + 0x14, 0x00, 0x0E);     /* SRAM bias/language, DTV status, device id = 0 (as before) */
    tmp[0x22] = 0x00; tmp[0x23] = 0x10; /* sizeMb = 16 (251 blocks) */
    tmp[0x24] = 0x00; tmp[0x25] = 0x00; /* encoding = 0 (NTSC-U Windows-1252) */
    uint16_t hc1, hc2;
    gc_card_checksum(tmp, 0x01FC, &hc1, &hc2);
    tmp[0x01FC] = (uint8_t)(hc1 >> 8); tmp[0x01FD] = (uint8_t)hc1;
    tmp[0x01FE] = (uint8_t)(hc2 >> 8); tmp[0x01FF] = (uint8_t)hc2;

    /* Block 1 (0x2000) & Block 2 (0x4000): Empty Directory + DirBackup */
    for (int d = 0; d < 2; d++) {
        uint8_t *dir = tmp + (d == 0 ? 0x2000 : 0x4000);
        memset(dir, 0xFF, 0x2000);
        /* 0x1FC0..0x1FF9 is unused padding and must remain 0xFF (Dolphin Directory(): checksum 0xF003). */
        uint16_t upd = (uint16_t)d;
        dir[0x1FFA] = (uint8_t)(upd >> 8); dir[0x1FFB] = (uint8_t)upd;
        uint16_t dc1, dc2;
        gc_card_checksum(dir, 0x1FFC, &dc1, &dc2);
        dir[0x1FFC] = (uint8_t)(dc1 >> 8); dir[0x1FFD] = (uint8_t)dc1;
        dir[0x1FFE] = (uint8_t)(dc2 >> 8); dir[0x1FFF] = (uint8_t)dc2;
    }

    /* Block 3 (0x6000) & Block 4 (0x8000): Block Allocation Table (BAT) + BATBackup */
    for (int b = 0; b < 2; b++) {
        uint8_t *bat = tmp + (b == 0 ? 0x6000 : 0x8000);
        memset(bat, 0x00, 0x2000);
        uint16_t upd = (uint16_t)b;
        bat[0x0004] = (uint8_t)(upd >> 8); bat[0x0005] = (uint8_t)upd;
        bat[0x0006] = 0x00; bat[0x0007] = 251; /* freeBlocks = 251 */
        bat[0x0008] = 0x00; bat[0x0009] = 4;   /* lastAlloc = 4 */
        uint16_t bc1, bc2;
        gc_card_checksum(bat + 4, 0x1FFC, &bc1, &bc2);
        bat[0x0000] = (uint8_t)(bc1 >> 8); bat[0x0001] = (uint8_t)bc1;
        bat[0x0002] = (uint8_t)(bc2 >> 8); bat[0x0003] = (uint8_t)bc2;
    }

    ddr_memset(ddr_mc, 0xFF, GC_MCARD_SIZE);
    ddr_memcpy_to(ddr_mc, tmp, 0xA000);
    free(tmp);
}

int main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IONBF, 0);
    const char *media_path = NULL;
    const char *dsp_rom    = NULL;
    const char *dsp_coef   = NULL;
    const char *font_path  = NULL;
    const char *mcard_path = NULL;
    const char *pad_file   = NULL;
    const char *wav_tap    = getenv("GC_WAV_TAP");
    int selftest = 0;
    int run_secs = 0;
    int use_dp   = 1;

    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--selftest")) selftest = 1;
        else if (!strcmp(argv[i], "--no-dp")) use_dp = 0;
        else if (!strcmp(argv[i], "--media") && i + 1 < argc) media_path = argv[++i];
        else if (!strcmp(argv[i], "--dsp-rom") && i + 1 < argc) dsp_rom = argv[++i];
        else if (!strcmp(argv[i], "--dsp-coef") && i + 1 < argc) dsp_coef = argv[++i];
        else if (!strcmp(argv[i], "--font") && i + 1 < argc) font_path = argv[++i];
        else if (!strcmp(argv[i], "--memcard") && i + 1 < argc) mcard_path = argv[++i];
        else if (!strcmp(argv[i], "--pad-file") && i + 1 < argc) pad_file = argv[++i];
        else if (!strcmp(argv[i], "--wav-tap") && i + 1 < argc) wav_tap = argv[++i];
        else if (!strcmp(argv[i], "--seconds") && i + 1 < argc) run_secs = atoi(argv[++i]);
        else if (!media_path) media_path = argv[i];
    }
    if (!media_path) {
        fprintf(stderr, "Usage: %s [--selftest] [--no-dp] [--dsp-rom f] [--dsp-coef f] [--font f] [--memcard slotA.raw] [--wav-tap out.wav] [--seconds N] [--media] <game.iso|app.dol>\n", argv[0]);
        return 1;
    }

    int media_fd = open(media_path, O_RDONLY);
    if (media_fd < 0) { perror(media_path); return 1; }

    if (selftest) {
        uint8_t *sim_mem1 = calloc(1, GC_MEM1_SIZE);
        if (!sim_mem1) return 1;
        gc_boot_info_t info;
        int rc = stage_media_into_mem1(media_fd, media_path, sim_mem1, &info);
        if (rc == 0) {
            uint32_t first_insn = rd_be32(sim_mem1 + (info.entry_pc & 0x01FFFFFFU));
            printf("[SELFTEST PASS] GameID=%s Entry=0x%08X FirstInsn=0x%08X FST=0x%08X\n",
                   info.game_id, info.entry_pc, first_insn, rd_be32(sim_mem1 + 0x38));
        }
        free(sim_mem1);
        close(media_fd);
        return rc;
    }

    if (check_iomem_safe() != 0) return 2;

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);

    int mem_fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (mem_fd < 0) { perror("/dev/mem"); return 1; }

    if (configure_ps_for_pl(mem_fd) != 0) return 2;

    volatile uint32_t *mmio = mmap(NULL, GC_MMIO_SIZE, PROT_READ | PROT_WRITE, MAP_SHARED, mem_fd, GC_MMIO_BASE);
    uint8_t *ddr            = mmap(NULL, GC_DDR_SIZE,  PROT_READ | PROT_WRITE, MAP_SHARED, mem_fd, GC_DDR_BASE);
    if (mmio == MAP_FAILED || ddr == MAP_FAILED) { perror("mmap"); return 1; }

    uint32_t magic = mmio[REG_MAGIC];
    if (magic != GC_MAGIC) {
        fprintf(stderr, "ERROR: Expected GameCube_KriSTer magic 0x%08X at 0x%08lX, got 0x%08X\n",
                GC_MAGIC, GC_MMIO_BASE, magic);
        return 3;
    }

    /* Hold PL GameCube in reset while staging MEM1 + optional BRAMs */
    mmio[REG_CTRL] = 0;
    __sync_synchronize();

    /* Batch 5: Deterministically zero full 24 MB MEM1 + 16 MB ARAM (eliminates stale DDR4/ARAM across runs) */
    ddr_memset(ddr, 0, GC_MEM1_SIZE);
    ddr_memset(ddr + GC_ARAM_OFF, 0, GC_ARAM_SIZE);
    __sync_synchronize();
#if defined(__aarch64__)
    __asm__ volatile("dsb sy" ::: "memory");
#endif

    load_bram_file(mmio, 0, dsp_rom,   2);
    load_bram_file(mmio, 1, dsp_coef,  2);
    load_bram_file(mmio, 2, font_path, 4);

    /* Stage 2 MB EXI Slot A Memory Card at 0x4300_0000 (clean formatted 251-block card or --memcard) */
    init_formatted_memcard_2mb(ddr + GC_MCARD_OFF);
    printf("[ag_gc_host] Initialized clean formatted 251-block (2 MB) Slot A MemCard at 0x43000000\n");
    if (mcard_path) {
        int mc_fd = open(mcard_path, O_RDONLY);
        if (mc_fd >= 0) {
            ssize_t got = ddr_pread(mc_fd, ddr + GC_MCARD_OFF, GC_MCARD_SIZE, 0);
            close(mc_fd);
            printf("[ag_gc_host] Loaded %zd bytes into Slot A MemCard (0x43000000) from %s\n",
                   got > 0 ? got : 0, mcard_path);
        } else {
            printf("[ag_gc_host] New blank 2 MB Slot A MemCard initialized (will save to %s on exit)\n",
                   mcard_path);
        }
    }

    gc_boot_info_t info;
    if (stage_media_into_mem1(media_fd, media_path, ddr, &info) != 0) return 4;
    mmio[REG_BOOT_PC] = info.entry_pc;
    mmio[REG_PAD0_LO] = 0x00808080U;
    mmio[REG_PAD0_HI] = 0x80800000U;
    __sync_synchronize();

    dp_live_state_t dp_state;
    memset(&dp_state, 0, sizeof(dp_state));
    alsa_audio_ctx_t alsa_ctx;
    memset(&alsa_ctx, 0, sizeof(alsa_ctx));
    if (use_dp) (void)dp_enable_live_video(mem_fd, &dp_state);
    if (dp_state.active) alsa_audio_start(&alsa_ctx, mmio, wav_tap);

    /* Release reset: 100% PL GameCube runs autonomously! */
    mmio[REG_CTRL] = 1;
    printf("[ag_gc_host] Released PL GameCube reset (boot PC=0x%08X). Servicing dumb DI ISO DMA...\n", info.entry_pc);
    fflush(stdout);

    int js_fd = open("/dev/input/js0", O_RDONLY | O_NONBLOCK);
    uint16_t btn_map[KEY_MAX - BTN_MISC + 1];
    uint8_t  ax_map[ABS_CNT];
    bool     have_btn_map = false, have_ax_map = false;
    memset(btn_map, 0, sizeof(btn_map));
    memset(ax_map, 0, sizeof(ax_map));
    if (js_fd >= 0) {
        if (ioctl(js_fd, JSIOCGBTNMAP, btn_map) >= 0) have_btn_map = true;
        if (ioctl(js_fd, JSIOCGAXMAP,  ax_map)  >= 0) have_ax_map  = true;
    }
    uint32_t pad_btns_raw = 0;
    uint32_t pad_hat_btns = 0;
    uint8_t  sx = 128, sy = 128, cx = 128, cy = 128, lt = 0, rt = 0;
    iso_cache_init();
    uint64_t di_reads = 0;
    int ticks = 0;
    struct timespec ts_start, ts_last;
    clock_gettime(CLOCK_MONOTONIC, &ts_start);
    ts_last = ts_start;
    uint32_t frames0 = mmio[REG_STAT] >> 16;
    uint32_t prev_frames_raw = frames0;
    uint64_t frames_total = 0;

    while (g_run) {
        /* 1. Service PL flipper_di_dma ISO Read Request */
        uint32_t st = mmio[REG_STAT];
        if (st & 1U) {
            uint64_t disc_off = (uint64_t)mmio[REG_DI_OFF_WORDS] << 2;
            uint32_t dst_pa   = mmio[REG_DI_MEM_ADDR] & 0x01FFFFFFU;
            uint32_t len      = mmio[REG_DI_LENGTH];
            if (len > 0 && dst_pa + len <= GC_MEM1_SIZE) {
                ssize_t got = ddr_pread_cached(media_fd, ddr + dst_pa, len, disc_off);
                if (got < 0) got = 0;
                if ((uint32_t)got < len) ddr_memset(ddr + dst_pa + got, 0, len - (uint32_t)got);
            }
            __sync_synchronize();
#if defined(__aarch64__)
            __asm__ volatile("dsb sy" ::: "memory");
#endif
            mmio[REG_CTRL] = 3; /* di_done_pulse=1, gc_rst_n=1 */
            mmio[REG_CTRL] = 1;
            di_reads++;
        }

        /* 2. Drain EXI UART debug chars */
        for (int u = 0; u < 32; u++) {
            uint32_t uc = mmio[REG_UART_FIFO];
            if (!(uc & 0x100U)) break;
            putchar((int)(uc & 0xFFU));
            fflush(stdout);
        }

        /* 3. Forward USB HID gamepad (if connected) to PL flipper_si with authentic GC layout */
        if (js_fd >= 0 && !pad_file) {
            struct js_event ev;
            while (read(js_fd, &ev, sizeof(ev)) == (ssize_t)sizeof(ev)) {
                uint8_t t = ev.type & ~JS_EVENT_INIT;
                if (t == JS_EVENT_BUTTON) {
                    uint32_t gc_bit = 0;
                    if (have_btn_map) {
                        switch (btn_map[ev.number]) {
                            case BTN_SOUTH:      gc_bit = GC_BTN_A;     break;
                            case BTN_EAST:       gc_bit = GC_BTN_B;     break;
                            case BTN_WEST:       gc_bit = GC_BTN_X;     break;
                            case BTN_NORTH:      gc_bit = GC_BTN_Y;     break;
                            case BTN_TR:         gc_bit = GC_BTN_Z;     break;
                            case BTN_TL:
                            case BTN_TL2:        gc_bit = GC_BTN_L;     break;
                            case BTN_TR2:        gc_bit = GC_BTN_R;     break;
                            case BTN_START:      gc_bit = GC_BTN_START; break;
                            case BTN_DPAD_LEFT:  gc_bit = GC_BTN_LEFT;  break;
                            case BTN_DPAD_RIGHT: gc_bit = GC_BTN_RIGHT; break;
                            case BTN_DPAD_DOWN:  gc_bit = GC_BTN_DOWN;  break;
                            case BTN_DPAD_UP:    gc_bit = GC_BTN_UP;    break;
                            default: break;
                        }
                    } else {
                        /* XInput / standard Linux js0 fallback */
                        switch (ev.number) {
                            case 0: gc_bit = GC_BTN_A;     break;
                            case 1: gc_bit = GC_BTN_B;     break;
                            case 2: gc_bit = GC_BTN_X;     break;
                            case 3: gc_bit = GC_BTN_Y;     break;
                            case 4: gc_bit = GC_BTN_L;     break;
                            case 5: gc_bit = GC_BTN_Z;     break;
                            case 6: gc_bit = GC_BTN_R;     break;
                            case 7: gc_bit = GC_BTN_START; break;
                            default: break;
                        }
                    }
                    if (gc_bit) {
                        if (ev.value) pad_btns_raw |=  gc_bit;
                        else          pad_btns_raw &= ~gc_bit;
                    }
                } else if (t == JS_EVENT_AXIS) {
                    uint8_t v8 = (uint8_t)(((int32_t)ev.value + 32768) >> 8);
                    uint8_t code = (have_ax_map && ev.number < ABS_CNT) ? ax_map[ev.number] : 0xFFU;
                    if (have_ax_map) {
                        switch (code) {
                            case ABS_X:     sx = v8; break;
                            case ABS_Y:     sy = (uint8_t)(255 - v8); break;
                            case ABS_RX:    cx = v8; break;
                            case ABS_RY:    cy = (uint8_t)(255 - v8); break;
                            case ABS_Z:
                            case ABS_BRAKE: lt = v8; break;
                            case ABS_RZ:
                            case ABS_GAS:   rt = v8; break;
                            case ABS_HAT0X:
                                pad_hat_btns &= ~(GC_BTN_LEFT | GC_BTN_RIGHT);
                                if (ev.value < -16000)      pad_hat_btns |= GC_BTN_LEFT;
                                else if (ev.value > 16000)  pad_hat_btns |= GC_BTN_RIGHT;
                                break;
                            case ABS_HAT0Y:
                                pad_hat_btns &= ~(GC_BTN_UP | GC_BTN_DOWN);
                                if (ev.value < -16000)      pad_hat_btns |= GC_BTN_UP;
                                else if (ev.value > 16000)  pad_hat_btns |= GC_BTN_DOWN;
                                break;
                            default: break;
                        }
                    } else {
                        /* XInput fallback: 0=LX, 1=LY, 2=LT, 3=RX, 4=RY, 5=RT, 6=HatX, 7=HatY */
                        switch (ev.number) {
                            case 0: sx = v8; break;
                            case 1: sy = (uint8_t)(255 - v8); break;
                            case 2: lt = v8; break;
                            case 3: cx = v8; break;
                            case 4: cy = (uint8_t)(255 - v8); break;
                            case 5: rt = v8; break;
                            case 6:
                                pad_hat_btns &= ~(GC_BTN_LEFT | GC_BTN_RIGHT);
                                if (ev.value < -16000)      pad_hat_btns |= GC_BTN_LEFT;
                                else if (ev.value > 16000)  pad_hat_btns |= GC_BTN_RIGHT;
                                break;
                            case 7:
                                pad_hat_btns &= ~(GC_BTN_UP | GC_BTN_DOWN);
                                if (ev.value < -16000)      pad_hat_btns |= GC_BTN_UP;
                                else if (ev.value > 16000)  pad_hat_btns |= GC_BTN_DOWN;
                                break;
                            default: break;
                        }
                    }
                }
            }
            /* Authentic dual-stage GC L/R triggers: analog >= 200 also asserts digital click */
            uint32_t pad_btns = pad_btns_raw | pad_hat_btns;
            uint8_t  lt_out   = (pad_btns_raw & GC_BTN_L) ? 255U : lt;
            uint8_t  rt_out   = (pad_btns_raw & GC_BTN_R) ? 255U : rt;
            if (lt_out >= 200U) pad_btns |= GC_BTN_L;
            if (rt_out >= 200U) pad_btns |= GC_BTN_R;
            mmio[REG_PAD0_LO] = ((pad_btns & 0xFFFFU) << 16) | ((uint32_t)sx << 8) | sy;
            mmio[REG_PAD0_HI] = ((uint32_t)cx << 24) | ((uint32_t)cy << 16) | ((uint32_t)lt_out << 8) | rt_out;
        } else if (pad_file && (ticks % 10 == 0)) {
            static uint32_t last_pad_lo = 0x00808080U;
            static uint32_t last_pad_hi = 0x80800000U;
            FILE *pf = fopen(pad_file, "r");
            if (pf) {
                char pbuf[256];
                char *line = fgets(pbuf, sizeof(pbuf), pf);
                fclose(pf);
                if (line) {
                    /* Backwards-compatible --pad-file format:
                     *   buttons [stick_x stick_y [cstick_x cstick_y [trig_l trig_r]]]
                     * buttons: hex ("1000" or "0x1000")
                     * sticks/triggers: decimal OR 0x-hex ("0x10 0x80" or "16 128"), default 0x80 0x80 0x80 0x80 0 0 */
                    unsigned int vals[7] = { 0, 0x80, 0x80, 0x80, 0x80, 0, 0 };
                    int nf = 0;
                    char *p = line;
                    while (nf < 7) {
                        while (*p == 0x20 || *p == 0x09 || *p == 0x2C || *p == 0x0D || *p == 0x0A) p++;
                        if (!*p || *p == 0x23) break;
                        char *end = NULL;
                        unsigned long v = strtoul(p, &end, (nf == 0) ? 16 : 0);
                        if (end == p) break;
                        vals[nf++] = (unsigned int)v;
                        p = end;
                    }
                    if (nf >= 1) {
                        uint32_t plo = ((vals[0] & 0xFFFFU) << 16) | ((vals[1] & 0xFFU) << 8) | (vals[2] & 0xFFU);
                        uint32_t phi = ((vals[3] & 0xFFU) << 24) | ((vals[4] & 0xFFU) << 16) | ((vals[5] & 0xFFU) << 8) | (vals[6] & 0xFFU);
                        mmio[REG_PAD0_LO] = plo;
                        mmio[REG_PAD0_HI] = phi;
                        if (plo != last_pad_lo || phi != last_pad_hi) {
                            printf("[ag_gc_host] pad_file -> REG_PAD0_LO=0x%08X HI=0x%08X (stick=%u,%u readback=0x%08X)\n",
                                   plo, phi, vals[1] & 0xFFU, vals[2] & 0xFFU, mmio[REG_PAD0_LO]);
                            fflush(stdout);
                            last_pad_lo = plo;
                            last_pad_hi = phi;
                        }
                    }
                }
            }
        }

        usleep(500);
        ticks++;
        struct timespec ts_now;
        clock_gettime(CLOCK_MONOTONIC, &ts_now);
        double dt_last = (ts_now.tv_sec - ts_last.tv_sec) + (ts_now.tv_nsec - ts_last.tv_nsec) * 1e-9;
        if (dt_last >= 1.0) {
            double elapsed = (ts_now.tv_sec - ts_start.tv_sec) + (ts_now.tv_nsec - ts_start.tv_nsec) * 1e-9;
            uint32_t cur_fr = mmio[REG_STAT] >> 16;
            uint32_t df = (cur_fr - prev_frames_raw) & 0xFFFFU;
            frames_total += df;
            prev_frames_raw = cur_fr;
            double fps = (elapsed > 0.01) ? ((double)frames_total / elapsed) : 0.0;
            uint32_t dim = mmio[REG_VI_DIM];
            uint32_t aud_dbg = mmio[REG_DBG_AUDIO];
            uint32_t gx_st   = mmio[REG_DBG_GX_STAT];
            uint32_t pe_st   = mmio[REG_DBG_PE_STAT];
            uint32_t tri_cnt = mmio[REG_DBG_GX_TRI_CNT];
            printf("[ag_gc_host] t=%.1fs PC=0x%08X insns=%u DSP_PC=0x%04X VI=%ux%u frames=%llu (%.2f fps) crc=0x%08X AUD=%u/%u DI_rds=%llu (hit=%llu/%llu) GX=0x%08X PE_FIN=%u TRI=%u AXI_ERR=%u\n",
                   elapsed, mmio[REG_DBG_PC], mmio[REG_DBG_INSNS], mmio[REG_DBG_DSP_PC] & 0xFFFFU,
                   dim >> 16, dim & 0xFFFFU, (unsigned long long)frames_total, fps, mmio[REG_VI_CRC],
                   aud_dbg & 0xFFFFU, aud_dbg >> 16,
                   (unsigned long long)di_reads, (unsigned long long)g_iso_hits,
                   (unsigned long long)(g_iso_hits + g_iso_misses),
                   gx_st, (pe_st >> 16) & 0xFFFFU, tri_cnt, (st >> 1) & 1U);
            fflush(stdout);
            ts_last = ts_now;
            if (run_secs > 0 && elapsed >= (double)run_secs) break;
        }
    }

    /* Clean shutdown: stop ALSA while PL status regs are still live, then hold PL core in reset */
    alsa_audio_stop(&alsa_ctx);
    mmio[REG_CTRL] = 0;
    __sync_synchronize();
    for (int q = 0; q < 200; q++) {
        uint32_t qst = mmio[REG_STAT];
        if ((qst & (1U << 4)) && !(qst & (1U << 5))) break; /* gc_axi_idle (MI+DP) && !gc_core_rst_n */
        usleep(1000);
    }
    usleep(2000);
    restore_ps_axi_widths(mem_fd);
    if (mcard_path) {
        int mc_fd = open(mcard_path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (mc_fd >= 0) {
            ssize_t wr = ddr_pwrite(mc_fd, ddr + GC_MCARD_OFF, GC_MCARD_SIZE, 0);
            fsync(mc_fd);
            close(mc_fd);
            printf("[ag_gc_host] Saved %zd bytes from Slot A MemCard -> %s\n",
                   wr > 0 ? wr : 0, mcard_path);
        } else {
            perror("save memcard");
        }
    }
    if (dp_state.active) dp_restore_fb(&dp_state);

    iso_cache_free();
    if (js_fd >= 0) close(js_fd);
    munmap((void *)mmio, GC_MMIO_SIZE);
    munmap(ddr, GC_DDR_SIZE);
    close(mem_fd);
    close(media_fd);
    return 0;
}
