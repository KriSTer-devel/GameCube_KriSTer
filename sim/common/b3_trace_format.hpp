// sim/common/b3_trace_format.hpp — Self-Contained GX/CP/PE/VI/WGP + MEM1 Frame Trace Format for B3/B3b
#pragma once

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

static constexpr uint32_t B3_TRACE_MAGIC   = 0x42335452u; // "B3TR"
static constexpr uint32_t B3_TRACE_VERSION = 1u;
static constexpr uint32_t B3_MEM1_SIZE     = 24u * 1024u * 1024u;

enum B3EventType : uint8_t {
    B3_EV_WGP_BYTES   = 1, // addr = payload_off, val64 = byte_len
    B3_EV_WGP_FLUSH   = 2, // explicit WGP flush pulse
    B3_EV_MMIO16      = 3, // aux16 = addr16 (0x0xxx/1xxx/2xxx), val64 = val16, flags bit0 = wait_gx_idle
    B3_EV_MMIO32      = 4, // aux16 = addr16 (0x3xxx), val64 = val32, flags bit0 = wait_gx_idle
    B3_EV_MEM1_W64    = 5, // addr = phys (0x40000000+), flags = strb8 (wait_idle in aux16 bit0), val64 = data64
    B3_EV_MEM1_BLK    = 6, // addr = phys (0x40000000+), val64 = (payload_off << 32) | len
    B3_EV_WAIT_PE_FIN = 7, // aux16 = expected relative PE_FINISH count (1, 2, ...)
    B3_EV_EFB_WR      = 8  // addr = efb_addr24, val64 = val32
};

struct B3MmioInit {
    uint16_t addr16;
    uint16_t is32;
    uint32_t val;
};

struct B3Event {
    uint8_t  type;
    uint8_t  flags;
    uint16_t aux16;
    uint32_t addr;
    uint64_t val64;
};
static_assert(sizeof(B3Event) == 16, "B3Event must be 16 bytes");

struct B3TraceHeader {
    uint32_t magic;
    uint32_t version;
    uint32_t scene_flags;
    uint32_t live_pe_fin_start;
    uint32_t live_pe_fin_end;
    uint32_t live_tri_cnt;
    uint64_t live_cyc;
    uint64_t live_efb_busy;
    uint64_t live_tex_busy;
    uint64_t live_tex_dma_reqs;
    uint32_t xfb_dst_addr;
    uint32_t xfb_stride;
    uint32_t xfb_w;
    uint32_t xfb_h;
    uint32_t clear_ar;
    uint32_t clear_gb;
    uint32_t clear_z;
    uint32_t tlut_bytes;
    uint32_t preamble_wgp_bytes;
    uint32_t init_mmio_count;
    uint32_t init_wgp_tail_bytes;
    uint32_t event_count;
    uint32_t payload_bytes;
    uint32_t war_hazards;
};

struct B3TraceData {
    B3TraceHeader           hdr{};
    std::vector<uint8_t>    tlut_data;
    std::vector<uint8_t>    preamble_wgp;
    std::vector<B3MmioInit> init_mmio;
    std::vector<uint8_t>    init_wgp_tail;
    std::vector<B3Event>    events;
    std::vector<uint8_t>    payload;
};

static inline bool b3_write_trace(const std::string& base_path,
                                  const B3TraceData& tr,
                                  const uint8_t* mem1_24mb) {
    // 1. Write 24 MB MEM1 snapshot
    std::string mem_path = base_path + "_mem1.bin";
    FILE* fm = fopen(mem_path.c_str(), "wb");
    if (!fm) { perror(mem_path.c_str()); return false; }
    if (fwrite(mem1_24mb, 1, B3_MEM1_SIZE, fm) != B3_MEM1_SIZE) {
        fclose(fm);
        return false;
    }
    fclose(fm);

    // 2. Write trace binary
    std::string tr_path = base_path + ".b3tr";
    FILE* ft = fopen(tr_path.c_str(), "wb");
    if (!ft) { perror(tr_path.c_str()); return false; }

    B3TraceHeader h = tr.hdr;
    h.magic               = B3_TRACE_MAGIC;
    h.version             = B3_TRACE_VERSION;
    h.tlut_bytes          = static_cast<uint32_t>(tr.tlut_data.size());
    h.preamble_wgp_bytes  = static_cast<uint32_t>(tr.preamble_wgp.size());
    h.init_mmio_count     = static_cast<uint32_t>(tr.init_mmio.size());
    h.init_wgp_tail_bytes = static_cast<uint32_t>(tr.init_wgp_tail.size());
    h.event_count         = static_cast<uint32_t>(tr.events.size());
    h.payload_bytes       = static_cast<uint32_t>(tr.payload.size());

    bool ok = true;
    ok = ok && (fwrite(&h, sizeof(h), 1, ft) == 1);
    if (!tr.tlut_data.empty())
        ok = ok && (fwrite(tr.tlut_data.data(), 1, tr.tlut_data.size(), ft) == tr.tlut_data.size());
    if (!tr.preamble_wgp.empty())
        ok = ok && (fwrite(tr.preamble_wgp.data(), 1, tr.preamble_wgp.size(), ft) == tr.preamble_wgp.size());
    if (!tr.init_mmio.empty())
        ok = ok && (fwrite(tr.init_mmio.data(), sizeof(B3MmioInit), tr.init_mmio.size(), ft) == tr.init_mmio.size());
    if (!tr.init_wgp_tail.empty())
        ok = ok && (fwrite(tr.init_wgp_tail.data(), 1, tr.init_wgp_tail.size(), ft) == tr.init_wgp_tail.size());
    if (!tr.events.empty())
        ok = ok && (fwrite(tr.events.data(), sizeof(B3Event), tr.events.size(), ft) == tr.events.size());
    if (!tr.payload.empty())
        ok = ok && (fwrite(tr.payload.data(), 1, tr.payload.size(), ft) == tr.payload.size());
    fclose(ft);
    return ok;
}

static inline bool b3_read_trace(const std::string& base_path,
                                 B3TraceData& tr,
                                 std::vector<uint8_t>& mem1_out) {
    std::string mem_path = base_path + "_mem1.bin";
    FILE* fm = fopen(mem_path.c_str(), "rb");
    if (!fm) { perror(mem_path.c_str()); return false; }
    mem1_out.resize(B3_MEM1_SIZE);
    if (fread(mem1_out.data(), 1, B3_MEM1_SIZE, fm) != B3_MEM1_SIZE) {
        fclose(fm);
        return false;
    }
    fclose(fm);

    std::string tr_path = base_path + ".b3tr";
    FILE* ft = fopen(tr_path.c_str(), "rb");
    if (!ft) { perror(tr_path.c_str()); return false; }
    if (fread(&tr.hdr, sizeof(tr.hdr), 1, ft) != 1 ||
        tr.hdr.magic != B3_TRACE_MAGIC ||
        tr.hdr.version != B3_TRACE_VERSION) {
        fclose(ft);
        fprintf(stderr, "Bad B3 trace header in %s\n", tr_path.c_str());
        return false;
    }

    tr.tlut_data.resize(tr.hdr.tlut_bytes);
    tr.preamble_wgp.resize(tr.hdr.preamble_wgp_bytes);
    tr.init_mmio.resize(tr.hdr.init_mmio_count);
    tr.init_wgp_tail.resize(tr.hdr.init_wgp_tail_bytes);
    tr.events.resize(tr.hdr.event_count);
    tr.payload.resize(tr.hdr.payload_bytes);

    bool ok = true;
    if (!tr.tlut_data.empty())
        ok = ok && (fread(tr.tlut_data.data(), 1, tr.tlut_data.size(), ft) == tr.tlut_data.size());
    if (!tr.preamble_wgp.empty())
        ok = ok && (fread(tr.preamble_wgp.data(), 1, tr.preamble_wgp.size(), ft) == tr.preamble_wgp.size());
    if (!tr.init_mmio.empty())
        ok = ok && (fread(tr.init_mmio.data(), sizeof(B3MmioInit), tr.init_mmio.size(), ft) == tr.init_mmio.size());
    if (!tr.init_wgp_tail.empty())
        ok = ok && (fread(tr.init_wgp_tail.data(), 1, tr.init_wgp_tail.size(), ft) == tr.init_wgp_tail.size());
    if (!tr.events.empty())
        ok = ok && (fread(tr.events.data(), sizeof(B3Event), tr.events.size(), ft) == tr.events.size());
    if (!tr.payload.empty())
        ok = ok && (fread(tr.payload.data(), 1, tr.payload.size(), ft) == tr.payload.size());
    fclose(ft);
    return ok;
}

static inline uint8_t b3_clamp8(int v) {
    if (v < 0) return 0;
    if (v > 255) return 255;
    return static_cast<uint8_t>(v);
}

// Convert YUY2 XFB in MEM1 -> RGB888 PPM using exact flipper_vi.sv BT.601 studio-range matrix.
// Returns non-black pixel count (R>12 || G>12 || B>12).
static inline uint32_t b3_write_xfb_ppm(const std::string& ppm_path,
                                        const uint8_t* mem1,
                                        uint32_t xfb_pa,
                                        uint32_t stride_bytes,
                                        uint32_t w,
                                        uint32_t h,
                                        uint32_t* max_luma_out = nullptr) {
    if (w == 0 || w > 640) w = 640;
    if (h == 0 || h > 528) h = 480;
    if (stride_bytes < w * 2u) stride_bytes = w * 2u;
    xfb_pa &= 0x01FFFFE0u;

    FILE* f = fopen(ppm_path.c_str(), "wb");
    if (!f) { perror(ppm_path.c_str()); return 0; }
    fprintf(f, "P6\n%u %u\n255\n", w, h);

    std::vector<uint8_t> row(w * 3u, 0);
    uint32_t nonblack = 0;
    uint32_t max_y = 0;

    for (uint32_t y = 0; y < h; y++) {
        uint32_t row_off = xfb_pa + y * stride_bytes;
        for (uint32_t x = 0; x + 1 < w; x += 2) {
            uint32_t off = row_off + x * 2u;
            uint8_t y0 = 16, cb = 128, y1 = 16, cr = 128;
            if (off + 4u <= B3_MEM1_SIZE) {
                y0 = mem1[off + 0];
                cb = mem1[off + 1];
                y1 = mem1[off + 2];
                cr = mem1[off + 3];
            }
            if (y0 > max_y) max_y = y0;
            if (y1 > max_y) max_y = y1;

            int d = int(cb) - 128;
            int e = int(cr) - 128;
            int c0 = int(y0) - 16;
            int c1 = int(y1) - 16;

            uint8_t r0 = b3_clamp8((298 * c0 + 409 * e + 128) >> 8);
            uint8_t g0 = b3_clamp8((298 * c0 - 100 * d - 208 * e + 128) >> 8);
            uint8_t b0 = b3_clamp8((298 * c0 + 516 * d + 128) >> 8);

            uint8_t r1 = b3_clamp8((298 * c1 + 409 * e + 128) >> 8);
            uint8_t g1 = b3_clamp8((298 * c1 - 100 * d - 208 * e + 128) >> 8);
            uint8_t b1 = b3_clamp8((298 * c1 + 516 * d + 128) >> 8);

            row[(x + 0) * 3 + 0] = r0;
            row[(x + 0) * 3 + 1] = g0;
            row[(x + 0) * 3 + 2] = b0;
            row[(x + 1) * 3 + 0] = r1;
            row[(x + 1) * 3 + 1] = g1;
            row[(x + 1) * 3 + 2] = b1;

            if (r0 > 12 || g0 > 12 || b0 > 12) nonblack++;
            if (r1 > 12 || g1 > 12 || b1 > 12) nonblack++;
        }
        fwrite(row.data(), 1, row.size(), f);
    }
    fclose(f);
    if (max_luma_out) *max_luma_out = max_y;
    return nonblack;
}

static inline int b3_compare_ppm(const std::string& path_a, const std::string& path_b) {
    FILE* fa = fopen(path_a.c_str(), "rb");
    FILE* fb = fopen(path_b.c_str(), "rb");
    if (!fa || !fb) {
        if (fa) fclose(fa);
        if (fb) fclose(fb);
        return -1;
    }
    fseek(fa, 0, SEEK_END); long sa = ftell(fa); fseek(fa, 0, SEEK_SET);
    fseek(fb, 0, SEEK_END); long sb = ftell(fb); fseek(fb, 0, SEEK_SET);
    if (sa != sb || sa < 16) {
        fclose(fa); fclose(fb);
        return -2;
    }
    std::vector<uint8_t> a(static_cast<size_t>(sa)), b(static_cast<size_t>(sb));
    (void)fread(a.data(), 1, a.size(), fa); fclose(fa);
    (void)fread(b.data(), 1, b.size(), fb); fclose(fb);
    // Skip 3 newline-separated PPM header tokens
    size_t hdr = 0;
    int nl = 0;
    while (hdr < a.size() && nl < 3) {
        if (a[hdr] == '\n') nl++;
        hdr++;
    }
    int diffs = 0;
    for (size_t i = hdr; i + 2 < a.size(); i += 3) {
        if (a[i] != b[i] || a[i+1] != b[i+1] || a[i+2] != b[i+2]) diffs++;
    }
    return diffs;
}
