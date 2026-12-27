// sim/common/axi4_ddr4_model.hpp
// Realistic Configurable-Latency ZynqMP HP0-HP3 AXI4 DDR4 Slave Model (15-cycle default)
// Supports:
//   - Full AXI4 INCR bursts (ARLEN/AWLEN 0..255)
//   - Up to 16 outstanding pipelined reads and writes per port
//   - Zero-tolerance AXI4 protocol assertions (VALID stability, WLAST vs AWLEN, 4KB boundary, aperture)
//   - Per-port utilization, burst, outstanding-depth, and HP2 VI starvation telemetry
#pragma once

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

struct Axi4MemBacking {
    static constexpr uint32_t BASE_ADDR = 0x40000000u;
    static constexpr uint32_t SIZE_BYTES = 64u * 1024u * 1024u; // 0x4000_0000..0x43FF_FFFF (MEM1+ARAM+MCARD)

    std::vector<uint8_t> mem;

    Axi4MemBacking() : mem(SIZE_BYTES, 0) {}

    bool in_range(uint32_t addr, uint32_t len_bytes) const {
        if (addr < BASE_ADDR) return false;
        uint64_t off = static_cast<uint64_t>(addr - BASE_ADDR);
        return (off + len_bytes) <= SIZE_BYTES;
    }

    void write8(uint32_t addr, uint8_t v) {
        if (in_range(addr, 1)) mem[addr - BASE_ADDR] = v;
    }

    uint8_t read8(uint32_t addr) const {
        return in_range(addr, 1) ? mem[addr - BASE_ADDR] : 0;
    }

    void write32_be(uint32_t addr, uint32_t v) {
        write8(addr + 0, (v >> 24) & 0xFF);
        write8(addr + 1, (v >> 16) & 0xFF);
        write8(addr + 2, (v >>  8) & 0xFF);
        write8(addr + 3, (v >>  0) & 0xFF);
    }

    uint32_t read32_be(uint32_t addr) const {
        return (static_cast<uint32_t>(read8(addr + 0)) << 24) |
               (static_cast<uint32_t>(read8(addr + 1)) << 16) |
               (static_cast<uint32_t>(read8(addr + 2)) <<  8) |
               (static_cast<uint32_t>(read8(addr + 3)) <<  0);
    }

    uint64_t read64_le(uint32_t addr) const {
        uint64_t v = 0;
        for (int i = 0; i < 8; i++) {
            v |= static_cast<uint64_t>(read8(addr + i)) << (i * 8);
        }
        return v;
    }

    void write64_le_strb(uint32_t addr, uint64_t data, uint8_t strb) {
        for (int i = 0; i < 8; i++) {
            if ((strb >> i) & 1) {
                write8(addr + i, (data >> (i * 8)) & 0xFF);
            }
        }
    }
};

struct Axi4PortSignals {
    // AW
    uint8_t  awid;
    uint32_t awaddr;
    uint8_t  awlen;
    uint8_t  awsize;
    uint8_t  awburst;
    uint8_t  awvalid;
    uint8_t  awready;
    // W
    uint64_t wdata;
    uint8_t  wstrb;
    uint8_t  wlast;
    uint8_t  wvalid;
    uint8_t  wready;
    // B
    uint8_t  bid;
    uint8_t  bresp;
    uint8_t  bvalid;
    uint8_t  bready;
    // AR
    uint8_t  arid;
    uint32_t araddr;
    uint8_t  arlen;
    uint8_t  arsize;
    uint8_t  arburst;
    uint8_t  arvalid;
    uint8_t  arready;
    // R
    uint8_t  rid;
    uint8_t  rresp;
    uint64_t rdata;
    uint8_t  rlast;
    uint8_t  rvalid;
    uint8_t  rready;
};

class Axi4Ddr4Port {
public:
    std::string name;
    Axi4MemBacking& mem;
    uint32_t latency;

    // Telemetry
    uint64_t cyc              = 0;
    uint64_t ar_count         = 0;
    uint64_t ar_burst_count   = 0; // arlen > 0
    uint64_t aw_count         = 0;
    uint64_t r_beats          = 0;
    uint64_t w_beats          = 0;
    uint64_t max_out_wr       = 0;
    uint64_t max_out_rd       = 0;
    uint64_t busy_cycles      = 0;
    uint64_t proto_errors     = 0;

    Axi4Ddr4Port(const std::string& port_name, Axi4MemBacking& backing, uint32_t lat = 15)
        : name(port_name), mem(backing), latency(lat) {}

    struct ReadReq {
        uint8_t  id;
        uint32_t addr;
        uint8_t  len;
        uint8_t  beat;
        uint64_t ready_cyc;
    };

    struct WriteAw {
        uint8_t  id;
        uint32_t addr;
        uint8_t  len;
        uint8_t  beat;
    };

    struct WriteB {
        uint8_t  id;
        uint64_t ready_cyc;
    };

    std::deque<ReadReq> rd_q;
    std::deque<WriteAw> aw_q;
    std::deque<WriteB>  b_q;

    // Protocol stability trackers
    bool     prev_arvalid = false;
    uint32_t prev_araddr  = 0;
    uint8_t  prev_arlen   = 0;
    bool     prev_awvalid = false;
    uint32_t prev_awaddr  = 0;
    uint8_t  prev_awlen   = 0;
    bool     prev_wvalid  = false;
    uint64_t prev_wdata   = 0;
    uint8_t  prev_wstrb   = 0;
    uint8_t  prev_wlast   = 0;

    void report_err(const char* msg, uint32_t addr = 0) {
        if (proto_errors < 10) {
            std::fprintf(stderr, "[AXI4 ERROR][%s @ cyc %llu] %s (addr=0x%08X)\n",
                         name.c_str(), (unsigned long long)cyc, msg, addr);
        }
        proto_errors++;
    }

    // Call BEFORE posedge clk (drives slave outputs based on current state)
    void drive_outputs(Axi4PortSignals& s) {
        s.arready = (rd_q.size() < 16) ? 1 : 0;
        s.awready = (aw_q.size() < 16 && (aw_q.size() + b_q.size()) < 16) ? 1 : 0;
        s.wready  = (!aw_q.empty() || s.awvalid) ? 1 : 0;

        if (!rd_q.empty() && cyc >= rd_q.front().ready_cyc) {
            const ReadReq& r = rd_q.front();
            s.rvalid = 1;
            s.rid    = r.id;
            s.rresp  = 0;
            s.rdata  = mem.read64_le(r.addr + static_cast<uint32_t>(r.beat) * 8u);
            s.rlast  = (r.beat == r.len) ? 1 : 0;
        } else {
            s.rvalid = 0;
            s.rid    = 0;
            s.rresp  = 0;
            s.rdata  = 0;
            s.rlast  = 0;
        }

        if (!b_q.empty() && cyc >= b_q.front().ready_cyc) {
            s.bvalid = 1;
            s.bid    = b_q.front().id;
            s.bresp  = 0;
        } else {
            s.bvalid = 0;
            s.bid    = 0;
            s.bresp  = 0;
        }
    }

    // Call ON posedge clk (samples handshakes and advances queues)
    void on_posedge(const Axi4PortSignals& s) {
        // 1. Protocol stability checks
        if (prev_arvalid && !s.arvalid) report_err("ARVALID dropped before ARREADY", prev_araddr);
        if (prev_arvalid && (s.araddr != prev_araddr || s.arlen != prev_arlen))
            report_err("ARADDR/ARLEN changed while ARVALID stalled", s.araddr);
        if (prev_awvalid && !s.awvalid) report_err("AWVALID dropped before AWREADY", prev_awaddr);
        if (prev_awvalid && (s.awaddr != prev_awaddr || s.awlen != prev_awlen))
            report_err("AWADDR/AWLEN changed while AWVALID stalled", s.awaddr);
        if (prev_wvalid && !s.wvalid) report_err("WVALID dropped before WREADY", 0);
        if (prev_wvalid && (s.wdata != prev_wdata || s.wstrb != prev_wstrb || s.wlast != prev_wlast))
            report_err("WDATA/WSTRB/WLAST changed while WVALID stalled", 0);

        // 2. AR handshake
        if (s.arvalid && s.arready) {
            uint32_t bytes = (static_cast<uint32_t>(s.arlen) + 1u) * 8u;
            if (!mem.in_range(s.araddr, bytes))
                report_err("ARADDR outside 0x40000000..0x43FFFFFF aperture", s.araddr);
            if (((s.araddr & 0xFFFu) + bytes) > 4096u)
                report_err("AR burst crosses 4KB AXI boundary", s.araddr);
            ReadReq r;
            r.id        = s.arid;
            r.addr      = s.araddr & ~7u;
            r.len       = s.arlen;
            r.beat      = 0;
            r.ready_cyc = cyc + (latency > 0 ? latency : 1);
            rd_q.push_back(r);
            ar_count++;
            if (s.arlen > 0) ar_burst_count++;
            if (rd_q.size() > max_out_rd) max_out_rd = rd_q.size();
        }

        // 3. AW handshake
        if (s.awvalid && s.awready) {
            uint32_t bytes = (static_cast<uint32_t>(s.awlen) + 1u) * 8u;
            if (!mem.in_range(s.awaddr, bytes))
                report_err("AWADDR outside 0x40000000..0x43FFFFFF aperture", s.awaddr);
            if (((s.awaddr & 0xFFFu) + bytes) > 4096u)
                report_err("AW burst crosses 4KB AXI boundary", s.awaddr);
            WriteAw w;
            w.id   = s.awid;
            w.addr = s.awaddr & ~7u;
            w.len  = s.awlen;
            w.beat = 0;
            aw_q.push_back(w);
            aw_count++;
        }

        // 4. W handshake
        if (s.wvalid && s.wready) {
            if (aw_q.empty()) {
                report_err("W beat accepted with no pending AW", 0);
            } else {
                WriteAw& w = aw_q.front();
                mem.write64_le_strb(w.addr + static_cast<uint32_t>(w.beat) * 8u, s.wdata, s.wstrb);
                w_beats++;
                bool expect_last = (w.beat == w.len);
                if (static_cast<bool>(s.wlast) != expect_last)
                    report_err("WLAST mismatch vs AWLEN", w.addr);
                if (expect_last) {
                    WriteB b;
                    b.id        = w.id;
                    b.ready_cyc = cyc + (latency > 0 ? latency : 1);
                    b_q.push_back(b);
                    aw_q.pop_front();
                } else {
                    w.beat++;
                }
            }
        }

        // 5. R handshake
        if (s.rvalid && s.rready && !rd_q.empty() && cyc >= rd_q.front().ready_cyc) {
            r_beats++;
            if (rd_q.front().beat == rd_q.front().len) {
                rd_q.pop_front();
            } else {
                rd_q.front().beat++;
            }
        }

        // 6. B handshake
        if (s.bvalid && s.bready && !b_q.empty() && cyc >= b_q.front().ready_cyc) {
            b_q.pop_front();
        }

        uint64_t out_wr = aw_q.size() + b_q.size();
        if (out_wr > max_out_wr) max_out_wr = out_wr;
        if (!rd_q.empty() || !aw_q.empty() || !b_q.empty()) busy_cycles++;

        prev_arvalid = (s.arvalid && !s.arready);
        prev_araddr  = s.araddr;
        prev_arlen   = s.arlen;
        prev_awvalid = (s.awvalid && !s.awready);
        prev_awaddr  = s.awaddr;
        prev_awlen   = s.awlen;
        prev_wvalid  = (s.wvalid && !s.wready);
        prev_wdata   = s.wdata;
        prev_wstrb   = s.wstrb;
        prev_wlast   = s.wlast;

        cyc++;
    }
};
