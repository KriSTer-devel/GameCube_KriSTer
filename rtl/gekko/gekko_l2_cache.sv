// gekko_l2_cache.sv — 16 KB 1-Cycle BRAM L1 Data Cache + 8-Entry Posted Write FIFO +
//                     32-Byte Burst Refills + 256 KB 8-URAM288 L2 Cache (3-BRAM Tag Array)
// Phase 19 / Wave 1 S6 Upgrades:
//   - 3-RAMB36E2 l2_tag_bram (8192 x 11-bit {tag[6:0], valid[3:0]}) with 1-cycle write-to-read bypass:
//       * L2 cached stores perform 1-cycle pipelined tag-checked WRITE-UPDATE (no tag-blind nukes!)
//       * 32-entry full-tag (PA[24:3]) snoop_fifo performs 1-cycle/snoop tag-checked L2 snoops (+ overflow guard)
//       * 8-entry inval32_fifo prevents dropped back-to-back dcbi/dcbf (+ 1-cycle/line L2 clear)
//       * Early L2 miss detection in L2_RD_W1 (saves 2 cycles on every L2 miss)
//       * 4x faster RST_SWEEP_L2 (8,192 cycles vs 32,768 cycles)
//   - 32B L1 I$ Burst Fill (cpu_is_inst): bypasses L1 D$ (zero L1 D$ pollution!) and streams
//     4 x 64-bit beats directly to gekko_cpu L1 I$ on BOTH L2 hits and DDR4 ARLEN=3 misses!
//   - Range-based DI DMA invalidation: tag-checks L1 D$ and emits per-line di_ic_inval_en/addr
//     to gekko_cpu instead of blindly nuking 100% of L1 I$/D$ on small/medium DI transfers!
`timescale 1ns / 1ps

module l1_data_bram (
    input  logic        clk,
    input  logic        en,
    input  logic [7:0]  we,
    input  logic [10:0] addr,
    input  logic [63:0] wdata,
    output logic [63:0] rdata
);
    (* ram_style = "block" *) logic [63:0] mem [0:2047];
    integer b;
    always_ff @(posedge clk) begin
        if (en) begin
            for (b = 0; b < 8; b = b + 1) begin
                if (we[b])
                    mem[addr][b*8 +: 8] <= wdata[b*8 +: 8];
            end
            rdata <= mem[addr];
        end
    end
endmodule

module l2_uram_bank #(
    parameter int DEPTH = 16384 // 4 x 4096 = 4 URAM288 blocks
) (
    input  logic        clk,
    input  logic        en,
    input  logic [8:0]  we,
    input  logic [13:0] addr,
    input  logic [71:0] wdata,
    output logic [71:0] rdata
);
    (* ram_style = "ultra" *) logic [71:0] mem [0:DEPTH-1];
    logic [71:0] mem_pipe;
    integer b;
    always_ff @(posedge clk) begin
        if (en) begin
            for (b = 0; b < 9; b = b + 1) begin
                if (we[b])
                    mem[addr][b*8 +: 8] <= wdata[b*8 +: 8];
            end
            mem_pipe <= mem[addr];
        end
        rdata <= mem_pipe;
    end
endmodule

// 3 x RAMB36E2 Simple Dual-Port BRAM for L2 32B-Line Tag + 4-Slot Valid ({tag[6:0], valid[3:0]})
module l2_tag_bram (
    input  logic        clk,
    input  logic        we,
    input  logic [12:0] waddr,
    input  logic [10:0] wdata,
    input  logic        re,
    input  logic [12:0] raddr,
    output logic [10:0] rdata
);
    (* ram_style = "block" *) logic [10:0] mem [0:8191];
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        if (re) rdata <= mem[raddr];
    end
endmodule

// Dedicated reset-free 512 x 15-bit Distributed LUTRAM for L1 D-Cache metadata ({tag[10:0], wmask[3:0]})
module l1_meta_ram (
    input  logic        clk,
    input  logic        we,
    input  logic [8:0]  waddr,
    input  logic [14:0] wdata,
    input  logic [8:0]  raddr_a,
    output logic [14:0] rdata_a,
    input  logic [8:0]  raddr_b,
    output logic [14:0] rdata_b,
    input  logic [8:0]  raddr_c,
    output logic [14:0] rdata_c
);
    (* ram_style = "distributed" *) logic [14:0] mem [0:511];
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
    end
    assign rdata_a = mem[raddr_a];
    assign rdata_b = mem[raddr_b];
    assign rdata_c = mem[raddr_c];
endmodule

module gekko_l2_cache #(
    parameter bit RST_SWEEP_L2 = 1'b1
) (
    input  logic        clk,
    input  logic        rst_n,

    // CPU Side
    input  logic        cpu_req,
    input  logic        cpu_we,
    input  logic        cpu_cached,   // 1 for cached MEM1 (0x8000_0000 / real-mode 0x0000_0000), 0 uncached
    input  logic        cpu_is_inst = 1'b0, // 1 for L1 I$ fetch (bypass L1 D$, stream 4x64b burst!)
    input  logic [2:0]  cpu_size,     // 1, 2, or 4 bytes
    input  logic [24:0] cpu_addr,
    input  logic [31:0] cpu_wdata,
    output logic        cpu_ready,
    output logic [31:0] cpu_rdata,
    output logic        wr_posted_busy,

    // 32-Byte Burst Fill Stream directly to Gekko L1 I-Cache (4 x 64-bit beats)
    output logic        ic_burst_valid,
    output logic [1:0]  ic_burst_idx,
    output logic [63:0] ic_burst_data64,

    // CPU 32-Byte Data Cache-Line Invalidation (dcbi / dcbf)
    input  logic        cpu_inval_en,
    input  logic [24:0] cpu_inval_addr,

    // Flipper MI 8-Byte DMA Write Snoop Invalidation (32-entry full-tag FIFO + overflow guard)
    input  logic        snoop_inval_en,
    input  logic [24:0] snoop_inval_addr,

    // Host DI ISO DMA Range Cache Invalidation (tag-checked range inval for L1D$/L1I$ + L2$)
    input  logic        di_inval_req,
    input  logic [24:0] di_inval_addr,
    input  logic [24:0] di_inval_len,
    output logic        di_inval_done,
    output logic        di_ic_inval_en,
    output logic [24:5] di_ic_inval_addr,
    output logic        di_ic_inval_all,

    // Downstream Flipper MI CPU Port (32B Burst Cache Fill + Pipelined Writes)
    output logic        mi_req,
    output logic        mi_we,
    output logic        mi_burst,
    output logic [2:0]  mi_size,
    output logic [24:0] mi_addr,
    output logic [31:0] mi_wdata,
    input  logic        mi_ready,
    input  logic [31:0] mi_rdata,
    input  logic [63:0] mi_rdata64,
    input  logic        mi_burst_valid,
    input  logic [1:0]  mi_burst_idx,
    input  logic        mi_wr_outstanding
);

    // =========================================================================
    // 1. FSM & Core State Declarations
    // =========================================================================
    typedef enum logic [3:0] {
        L2_IDLE,
        L2_DI_INVAL,
        L2_L1_RD,
        L2_RD_W1,
        L2_RD_W2,
        L2_RD_CHK,
        L2_IC_B1,
        L2_IC_B2,
        L2_IC_B3,
        L2_MI_WAIT
    } l2_st_t;

    l2_st_t      st;
    logic [24:0] req_addr_r;
    logic [2:0]  req_size_r;
    logic        req_we_r;
    logic        req_spans_r;
    logic        req_fill_r;
    logic        req_is_inst_r;
    logic        req_snoop_hit_r;
    logic [3:0]  fill_v_mask;
    logic [31:0] inst_ret_word;

    // 8-Entry Posted Write FIFO (eliminates 14-18 cyc back-to-back store stalls!)
    logic [24:0] pw_addr  [0:7];
    logic [31:0] pw_wdata [0:7];
    logic [2:0]  pw_size  [0:7];
    logic [2:0]  pw_wptr, pw_rptr;
    logic [3:0]  pw_cnt;
    logic        pw_mi_active;

    wire         pw_empty       = (pw_cnt == 4'd0);
    wire         pw_full        = (pw_cnt == 4'd8);
    wire         pw_all_drained = pw_empty && !pw_mi_active;
    assign       wr_posted_busy = !pw_empty || pw_mi_active || mi_wr_outstanding;

    // 8-Entry CPU 32-Byte Invalidation FIFO (dcbi / dcbf -> zero drops!)
    logic [19:0] inv32_fifo [0:7]; // PA[24:5]
    logic [2:0]  inv32_wptr, inv32_rptr;
    logic [3:0]  inv32_cnt;
    logic        inv32_ovf_sweep;
    wire         inv32_empty = (inv32_cnt == 4'd0);
    wire         inv32_full  = (inv32_cnt == 4'd8);

    // 32-Entry Full-Tag Snoop FIFO (PA[24:3], 22 bits -> tag-checked L2 snoops + overflow guard!)
    logic [21:0] snoop_fifo [0:31];
    logic [4:0]  snoop_wptr, snoop_rptr;
    logic [5:0]  snoop_cnt;
    logic        snoop_ovf_sweep;
    wire         snoop_empty = (snoop_cnt == 6'd0);
    wire         snoop_full  = (snoop_cnt == 6'd32);

    // 1-Cycle Pipelined Tag-Checked Snoop Stage
    logic        snoop_chk_pend;
    logic [24:3] snoop_chk_pa;

    // 1-Cycle Pipelined Tag-Checked L2 Cached-Store Write-Update Stage
    logic        l2_upd_pend;
    logic [24:3] l2_upd_pa;
    logic [7:0]  l2_upd_be;
    logic [63:0] l2_upd_data;

    // Pending Host DI DMA / Soft-Reset / Overflow L2 Tag Sweep (1 x 32B line/cycle; max 8,192 cycles)
    logic        di_inv_pend;
    logic        di_inv_is_di;   // 1 = pulse di_inval_done on completion (not reset/overflow sweep)
    logic        di_inv_all_r;   // 1 = full L2 sweep (> 256 KB or reset/overflow); 0 = exact range
    logic [24:5] di_inv_pa;
    logic [13:0] di_inv_rem;

    // =========================================================================
    // 2. Helper Functions (Big-Endian 64-bit Pack / Unpack)
    // =========================================================================
    function automatic logic [71:0] pack_be_we(
        input logic [2:0]  off,
        input logic [2:0]  sz,
        input logic [31:0] wd
    );
        logic [7:0]  we_m;
        logic [63:0] d_m;
        begin
            we_m = 8'd0;
            d_m  = 64'd0;
            case (sz)
                3'd1: begin
                    we_m[off]          = 1'b1;
                    d_m[off*8 +: 8]    = wd[7:0];
                end
                3'd2: begin
                    we_m[off]              = 1'b1;
                    we_m[off + 3'd1]       = 1'b1;
                    d_m[off*8 +: 8]        = wd[15:8];
                    d_m[(off+3'd1)*8 +: 8] = wd[7:0];
                end
                default: begin
                    we_m[off]              = 1'b1;
                    we_m[off + 3'd1]       = 1'b1;
                    we_m[off + 3'd2]       = 1'b1;
                    we_m[off + 3'd3]       = 1'b1;
                    d_m[off*8 +: 8]        = wd[31:24];
                    d_m[(off+3'd1)*8 +: 8] = wd[23:16];
                    d_m[(off+3'd2)*8 +: 8] = wd[15:8];
                    d_m[(off+3'd3)*8 +: 8] = wd[7:0];
                end
            endcase
            pack_be_we = {we_m, d_m};
        end
    endfunction

    function automatic logic [31:0] unpack_be(
        input logic [2:0]  off,
        input logic [2:0]  sz,
        input logic [63:0] d
    );
        case (sz)
            3'd1: unpack_be = {24'd0, d[off*8 +: 8]};
            3'd2: unpack_be = {16'd0, d[off*8 +: 8], d[(off+3'd1)*8 +: 8]};
            default: unpack_be = {
                d[off*8 +: 8],
                d[(off+3'd1)*8 +: 8],
                d[(off+3'd2)*8 +: 8],
                d[(off+3'd3)*8 +: 8]
            };
        endcase
    endfunction

    wire spans_line = ({1'b0, cpu_addr[2:0]} + {1'b0, cpu_size}) > 4'd8;

    // =========================================================================
    // 3. 16 KB 1-Cycle Direct-Mapped L1 Data Cache (4 x RAMB36E2 + 512x15 LUTRAM)
    // =========================================================================
    logic        l1_en;
    logic [7:0]  l1_we;
    logic [10:0] l1_addr;
    logic [63:0] l1_wdata;
    logic [63:0] l1_rdata;

    l1_data_bram u_l1_data (
        .clk(clk), .en(l1_en), .we(l1_we), .addr(l1_addr), .wdata(l1_wdata), .rdata(l1_rdata)
    );

    logic [511:0] l1_line_valid;
    logic [14:0]  l1_meta_a, l1_meta_b, l1_meta_c;

    wire [8:0] l1_meta_raddr_a = cpu_inval_en ? cpu_inval_addr[13:5] : cpu_addr[13:5];
    wire [8:0] l1_meta_raddr_c = (st == L2_DI_INVAL) ? di_inv_pa[13:5] : req_addr_r[13:5];

    wire l2_data_hit_chk = (st == L2_RD_CHK) && !req_is_inst_r && !req_snoop_hit_r &&
                           u_rdata[71] && (u_rdata[70:64] == req_addr_r[24:18]) &&
                           !(snoop_inval_en && (snoop_inval_addr[24:3] == req_addr_r[24:3])) &&
                           !(cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5])) &&
                           !di_inval_req;
    wire l1_tag_we_l2 = l2_data_hit_chk;
    wire l1_tag_we_mi = (st == L2_MI_WAIT) && !req_is_inst_r && mi_burst_valid && req_fill_r &&
                        !(snoop_inval_en && (snoop_inval_addr[24:5] == req_addr_r[24:5])) &&
                        !(cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5])) &&
                        !di_inval_req;
    wire l1_meta_we   = l1_tag_we_l2 || l1_tag_we_mi;

    wire [3:0] l1_l2_wmask = (l1_line_valid[req_addr_r[13:5]] && (l1_meta_c[14:4] == req_addr_r[24:14]))
                             ? (l1_meta_c[3:0] | (4'd1 << req_addr_r[4:3]))
                             : (4'd1 << req_addr_r[4:3]);
    wire [3:0] l1_mi_wmask = (mi_burst_idx == 2'd0) ? 4'b0001 :
                             (mi_burst_idx == 2'd1) ? 4'b0011 :
                             (mi_burst_idx == 2'd2) ? 4'b0111 : 4'b1111;
    wire [14:0] l1_meta_wdata = {req_addr_r[24:14], l1_tag_we_l2 ? l1_l2_wmask : l1_mi_wmask};

    l1_meta_ram u_l1_meta (
        .clk     (clk),
        .we      (l1_meta_we),
        .waddr   (req_addr_r[13:5]),
        .wdata   (l1_meta_wdata),
        .raddr_a (l1_meta_raddr_a),
        .rdata_a (l1_meta_a),
        .raddr_b (snoop_inval_addr[13:5]),
        .rdata_b (l1_meta_b),
        .raddr_c (l1_meta_raddr_c),
        .rdata_c (l1_meta_c)
    );

    wire [10:0] cpu_l1_idx       = cpu_addr[13:3];
    wire        l1_hit_now       = !cpu_inval_en && l1_line_valid[cpu_addr[13:5]] &&
                                   (l1_meta_a[14:4] == cpu_addr[24:14]) &&
                                   l1_meta_a[cpu_addr[4:3]];
    wire        cpu_inval_l1_hit = cpu_inval_en && l1_line_valid[cpu_inval_addr[13:5]] &&
                                   (l1_meta_a[14:4] == cpu_inval_addr[24:14]);
    wire        snoop_l1_tag_hit = snoop_inval_en && l1_line_valid[snoop_inval_addr[13:5]] &&
                                   (l1_meta_b[14:4] == snoop_inval_addr[24:14]);
    wire        di_l1_tag_hit    = (st == L2_DI_INVAL) && !di_inv_all_r &&
                                   l1_line_valid[di_inv_pa[13:5]] &&
                                   (l1_meta_c[14:4] == di_inv_pa[24:14]);
    wire        snoop_hits_cpu   = snoop_inval_en && (snoop_inval_addr[24:3] == cpu_addr[24:3]);

    // =========================================================================
    // 4. 256 KB 8-URAM288 L2 Data Array + 3-RAMB36E2 32B-Line Tag BRAM
    // =========================================================================
    logic        u_en;
    logic [8:0]  u_we;
    logic [14:0] u_idx;     // PA[17:3]
    logic [71:0] u_wdata;
    logic [71:0] b0_rdata, b1_rdata;
    logic        bank_d1, bank_d2;

    wire b0_en = u_en && !u_idx[14];
    wire b1_en = u_en &&  u_idx[14];

    l2_uram_bank #(.DEPTH(16384)) u_bank0 (
        .clk(clk), .en(b0_en), .we(b0_en ? u_we : 9'd0), .addr(u_idx[13:0]), .wdata(u_wdata), .rdata(b0_rdata)
    );
    l2_uram_bank #(.DEPTH(16384)) u_bank1 (
        .clk(clk), .en(b1_en), .we(b1_en ? u_we : 9'd0), .addr(u_idx[13:0]), .wdata(u_wdata), .rdata(b1_rdata)
    );

    always_ff @(posedge clk) begin
        bank_d1 <= u_idx[14];
        bank_d2 <= bank_d1;
    end

    wire [71:0] u_rdata = bank_d2 ? b1_rdata : b0_rdata;

    // 3-BRAM L2 Tag Array + 1-Cycle Write-to-Read Bypass
    logic        l2_tag_we, l2_tag_re;
    logic [12:0] l2_tag_waddr, l2_tag_raddr;
    logic [10:0] l2_tag_wdata, l2_tag_rdata;
    logic        tag_byp_v;
    logic [10:0] tag_byp_data;

    l2_tag_bram u_l2_tag (
        .clk   (clk),
        .we    (l2_tag_we),
        .waddr (l2_tag_waddr),
        .wdata (l2_tag_wdata),
        .re    (l2_tag_re),
        .raddr (l2_tag_raddr),
        .rdata (l2_tag_rdata)
    );

    always_ff @(posedge clk) begin
        if (l2_tag_re) begin
            if (l2_tag_we && (l2_tag_waddr == l2_tag_raddr)) begin
                tag_byp_v    <= 1'b1;
                tag_byp_data <= l2_tag_wdata;
            end else begin
                tag_byp_v    <= 1'b0;
            end
        end
    end

    wire [10:0] l2_tag_eff = tag_byp_v ? tag_byp_data : l2_tag_rdata;

    // =========================================================================
    // 5. Combinational Priority, Tag BRAM Control & I$ Burst Output
    // =========================================================================
    wire inv32_pending = !inv32_empty || inv32_ovf_sweep || cpu_inval_en;
    wire sweep_pending = di_inv_pend || snoop_ovf_sweep || di_inval_req;
    wire idle_clear_for_cpu = (st == L2_IDLE) && !inv32_pending && !sweep_pending;

    // Pop 1 entry from inv32_fifo (after PW drain and pipeline idle)
    wire inv32_pop = (st == L2_IDLE) && !snoop_chk_pend && !l2_upd_pend && pw_all_drained &&
                     !inv32_empty && !inv32_ovf_sweep;

    // Pop 1 entry from snoop_fifo (runs at 1 snoop/cycle with back-to-back tag bypass!)
    wire snoop_pop = (st == L2_IDLE) && !l2_upd_pend && !inv32_pending && !sweep_pending && !snoop_empty;
    wire snoop_push = snoop_inval_en && !snoop_full;

    // Fast Path 1: 1-cycle L1 D$ Read Hit (data only — never for cpu_is_inst!)
    wire fp1_l1_rd = idle_clear_for_cpu && cpu_req && !cpu_ready && !snoop_hits_cpu &&
                     !cpu_we && !cpu_is_inst && cpu_cached && !spans_line && l1_hit_now;

    // Fast Path 2: 1-cycle Posted Write + Pipelined Tag-Checked L2 Write-Update
    wire fp2_cached_st = idle_clear_for_cpu && snoop_empty && !snoop_chk_pend &&
                         cpu_req && !cpu_ready && !snoop_hits_cpu &&
                         cpu_we && cpu_cached && !spans_line && !pw_full;

    // Slow Path: L2 Read Probe (L1 D$ miss or L1 I$ miss) or Uncached/Cross-Line op
    wire slow_cpu_go = idle_clear_for_cpu && snoop_empty && !snoop_chk_pend && !l2_upd_pend &&
                       pw_all_drained && cpu_req && !cpu_ready && !snoop_hits_cpu &&
                       !fp1_l1_rd && !fp2_cached_st;

    wire slow_uncached_st = slow_cpu_go && cpu_we && (!cpu_cached || spans_line);
    wire slow_l2_probe    = slow_cpu_go && !cpu_we && cpu_cached && !spans_line;

    // Cancel condition for active L2_MI_WAIT burst fill
    wire mi_fill_cancel_now = (st == L2_MI_WAIT) && req_fill_r && (
                                  di_inval_req ||
                                  (snoop_inval_en && (snoop_inval_addr[24:5] == req_addr_r[24:5])) ||
                                  (cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5]))
                              );

    wire [24:0] nxt_req_pa = req_addr_r + 25'd8;

    // L2 Tag BRAM Read Port Control (mutually exclusive: snoop_pop / fp2_cached_st / slow_l2_probe)
    always_comb begin
        l2_tag_re    = 1'b0;
        l2_tag_raddr = 13'd0;
        if (snoop_pop) begin
            l2_tag_re    = 1'b1;
            l2_tag_raddr = snoop_fifo[snoop_rptr][14:2]; // PA[17:5]
        end else if (fp2_cached_st || slow_l2_probe) begin
            l2_tag_re    = 1'b1;
            l2_tag_raddr = cpu_addr[17:5];
        end
    end

    // L2 Tag BRAM Write Port Control (5 mutually exclusive writers!)
    wire snoop_chk_hit = snoop_chk_pend &&
                         (l2_tag_eff[10:4] == snoop_chk_pa[24:18]) &&
                         l2_tag_eff[snoop_chk_pa[4:3]];
    wire l2_upd_hit    = l2_upd_pend &&
                         (l2_tag_eff[10:4] == l2_upd_pa[24:18]) &&
                         l2_tag_eff[l2_upd_pa[4:3]] &&
                         !(snoop_inval_en && (snoop_inval_addr[24:3] == l2_upd_pa)) &&
                         !(cpu_inval_en   && (cpu_inval_addr[24:5]   == l2_upd_pa[24:5])) &&
                         !di_inval_req;

    always_comb begin
        l2_tag_we    = 1'b0;
        l2_tag_waddr = 13'd0;
        l2_tag_wdata = 11'd0;
        if (snoop_chk_hit) begin
            l2_tag_we    = 1'b1;
            l2_tag_waddr = snoop_chk_pa[17:5];
            l2_tag_wdata = {l2_tag_eff[10:4], l2_tag_eff[3:0] & ~(4'd1 << snoop_chk_pa[4:3])};
        end else if (inv32_pop) begin
            l2_tag_we    = 1'b1;
            l2_tag_waddr = inv32_fifo[inv32_rptr][12:0]; // PA[17:5]
            l2_tag_wdata = 11'd0;
        end else if (st == L2_DI_INVAL) begin
            l2_tag_we    = 1'b1;
            l2_tag_waddr = di_inv_pa[17:5];
            l2_tag_wdata = 11'd0;
        end else if (slow_uncached_st) begin
            l2_tag_we    = 1'b1;
            l2_tag_waddr = cpu_addr[17:5];
            l2_tag_wdata = 11'd0;
        end else if (st == L2_MI_WAIT) begin
            if (mi_ready && req_we_r && req_spans_r) begin
                l2_tag_we    = 1'b1;
                l2_tag_waddr = nxt_req_pa[17:5];
                l2_tag_wdata = 11'd0;
            end else if (mi_fill_cancel_now) begin
                l2_tag_we    = 1'b1;
                l2_tag_waddr = req_addr_r[17:5];
                l2_tag_wdata = 11'd0;
            end else if (mi_burst_valid && req_fill_r) begin
                l2_tag_we    = 1'b1;
                l2_tag_waddr = req_addr_r[17:5];
                l2_tag_wdata = {req_addr_r[24:18], fill_v_mask | (4'd1 << mi_burst_idx)};
            end
        end
    end

    // L2 -> L1 I$ 4x64-bit Burst Stream (both L2 hit and DDR4 ARLEN=3 miss!)
    wire inst_snoop_coll_32b = req_snoop_hit_r || di_inval_req ||
                               (snoop_inval_en && (snoop_inval_addr[24:5] == req_addr_r[24:5])) ||
                               (cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5]));
    wire inst_l2_beat_ok = req_is_inst_r && !inst_snoop_coll_32b &&
                           u_rdata[71] && (u_rdata[70:64] == req_addr_r[24:18]);

    always_comb begin
        ic_burst_valid  = 1'b0;
        ic_burst_idx    = 2'd0;
        ic_burst_data64 = 64'd0;
        if (st == L2_MI_WAIT && req_is_inst_r && req_fill_r && mi_burst_valid && !mi_fill_cancel_now) begin
            ic_burst_valid  = 1'b1;
            ic_burst_idx    = mi_burst_idx;
            ic_burst_data64 = mi_rdata64;
        end else if (inst_l2_beat_ok) begin
            case (st)
                L2_RD_CHK: begin ic_burst_valid = 1'b1; ic_burst_idx = 2'd0; ic_burst_data64 = u_rdata[63:0]; end
                L2_IC_B1:  begin ic_burst_valid = 1'b1; ic_burst_idx = 2'd1; ic_burst_data64 = u_rdata[63:0]; end
                L2_IC_B2:  begin ic_burst_valid = 1'b1; ic_burst_idx = 2'd2; ic_burst_data64 = u_rdata[63:0]; end
                L2_IC_B3:  begin ic_burst_valid = 1'b1; ic_burst_idx = 2'd3; ic_burst_data64 = u_rdata[63:0]; end
                default: ;
            endcase
        end
    end

    // Combinational L1 D$ BRAM read/write control for true 1-cycle L1 latency (never touched by cpu_is_inst!)
    logic [71:0] pw_tmp;
    always_comb begin
        l1_en    = 1'b0;
        l1_we    = 8'd0;
        l1_addr  = 11'd0;
        l1_wdata = 64'd0;
        pw_tmp   = 72'd0;
        if (fp1_l1_rd) begin
            l1_en   = 1'b1;
            l1_we   = 8'd0;
            l1_addr = cpu_l1_idx;
        end else if (fp2_cached_st && l1_hit_now) begin
            pw_tmp   = pack_be_we(cpu_addr[2:0], cpu_size, cpu_wdata);
            l1_en    = 1'b1;
            l1_we    = pw_tmp[71:64];
            l1_addr  = cpu_l1_idx;
            l1_wdata = pw_tmp[63:0];
        end else if (l1_tag_we_l2) begin
            l1_en    = 1'b1;
            l1_we    = 8'hFF;
            l1_addr  = req_addr_r[13:3];
            l1_wdata = u_rdata[63:0];
        end else if (l1_tag_we_mi) begin
            l1_en    = 1'b1;
            l1_we    = 8'hFF;
            l1_addr  = {req_addr_r[13:5], mi_burst_idx};
            l1_wdata = mi_rdata64;
        end
    end

    // =========================================================================
    // 6. Main Sequential Control FSM
    // =========================================================================
    integer si;
    logic        l1_snoop_hit_cur;
    logic [71:0] st_pack_tmp;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st               <= L2_IDLE;
            l1_line_valid    <= 512'd0;
            u_en             <= 1'b0;
            u_we             <= 9'd0;
            u_idx            <= 15'd0;
            u_wdata          <= 72'd0;
            mi_req           <= 1'b0;
            mi_we            <= 1'b0;
            mi_burst         <= 1'b0;
            mi_size          <= 3'd4;
            mi_addr          <= 25'd0;
            mi_wdata         <= 32'd0;
            cpu_ready        <= 1'b0;
            cpu_rdata        <= 32'd0;
            req_addr_r       <= 25'd0;
            req_size_r       <= 3'd4;
            req_we_r         <= 1'b0;
            req_spans_r      <= 1'b0;
            req_fill_r       <= 1'b0;
            req_is_inst_r    <= 1'b0;
            req_snoop_hit_r  <= 1'b0;
            fill_v_mask      <= 4'd0;
            inst_ret_word    <= 32'd0;
            pw_wptr          <= 3'd0;
            pw_rptr          <= 3'd0;
            pw_cnt           <= 4'd0;
            pw_mi_active     <= 1'b0;
            for (si = 0; si < 8; si = si + 1) begin
                pw_addr[si]    <= 25'd0;
                pw_wdata[si]   <= 32'd0;
                pw_size[si]    <= 3'd4;
                inv32_fifo[si] <= 20'd0;
            end
            inv32_wptr       <= 3'd0;
            inv32_rptr       <= 3'd0;
            inv32_cnt        <= 4'd0;
            inv32_ovf_sweep  <= 1'b0;
            snoop_wptr       <= 5'd0;
            snoop_rptr       <= 5'd0;
            snoop_cnt        <= 6'd0;
            snoop_ovf_sweep  <= 1'b0;
            for (si = 0; si < 32; si = si + 1) snoop_fifo[si] <= 22'd0;
            snoop_chk_pend   <= 1'b0;
            snoop_chk_pa     <= 22'd0;
            l2_upd_pend      <= 1'b0;
            l2_upd_pa        <= 22'd0;
            l2_upd_be        <= 8'd0;
            l2_upd_data      <= 64'd0;
            di_inv_pend      <= RST_SWEEP_L2;
            di_inv_is_di     <= 1'b0;
            di_inv_all_r     <= RST_SWEEP_L2;
            di_inv_pa        <= 20'd0;
            di_inv_rem       <= RST_SWEEP_L2 ? 14'd8192 : 14'd0;
            di_inval_done    <= 1'b0;
            di_ic_inval_en   <= 1'b0;
            di_ic_inval_addr <= 20'd0;
            di_ic_inval_all  <= 1'b0;
        end else begin
            logic pw_push, pw_pop, inv32_push;
            pw_push          = 1'b0;
            pw_pop           = 1'b0;
            inv32_push       = 1'b0;
            cpu_ready        <= 1'b0;
            di_inval_done    <= 1'b0;
            di_ic_inval_en   <= 1'b0;
            di_ic_inval_all  <= 1'b0;
            u_en             <= 1'b0;
            u_we             <= 9'd0;
            snoop_chk_pend   <= 1'b0;
            l2_upd_pend      <= 1'b0;

            // -----------------------------------------------------------------
            // Background 8-Entry Posted Write FIFO -> Pipelined HP0 MI Drain
            // -----------------------------------------------------------------
            if (pw_mi_active) begin
                if (mi_ready) begin
                    if (!pw_empty) begin
                        mi_req       <= 1'b1;
                        mi_we        <= 1'b1;
                        mi_burst     <= 1'b0;
                        mi_addr      <= pw_addr[pw_rptr];
                        mi_size      <= pw_size[pw_rptr];
                        mi_wdata     <= pw_wdata[pw_rptr];
                        pw_rptr      <= pw_rptr + 3'd1;
                        pw_pop        = 1'b1;
                        pw_mi_active <= 1'b1;
                    end else begin
                        mi_req       <= 1'b0;
                        pw_mi_active <= 1'b0;
                    end
                end
            end else if (!pw_empty && (st != L2_MI_WAIT)) begin
                mi_req       <= 1'b1;
                mi_we        <= 1'b1;
                mi_burst     <= 1'b0;
                mi_addr      <= pw_addr[pw_rptr];
                mi_size      <= pw_size[pw_rptr];
                mi_wdata     <= pw_wdata[pw_rptr];
                pw_rptr      <= pw_rptr + 3'd1;
                pw_pop        = 1'b1;
                pw_mi_active <= 1'b1;
            end

            // -----------------------------------------------------------------
            // Pipelined 1-Cycle L2 Cached-Store Write-Update Execution (Tag Hit Only!)
            // -----------------------------------------------------------------
            if (l2_upd_hit) begin
                u_en    <= 1'b1;
                u_we    <= {1'b0, l2_upd_be}; // Byte-enable data-only update; preserves valid+tag byte[8]!
                u_idx   <= l2_upd_pa[17:3];
                u_wdata <= {8'd0, l2_upd_data};
            end

            // -----------------------------------------------------------------
            // DI Range Invalidation Request / Tag-Checked L1 D$ Coherency
            // -----------------------------------------------------------------
            if (di_inval_req) begin
                logic [24:0] di_lines_w;
                if (st == L2_MI_WAIT) req_fill_r <= 1'b0;
                if (st == L2_L1_RD || st == L2_RD_W1 || st == L2_RD_W2 || st == L2_RD_CHK ||
                    st == L2_IC_B1 || st == L2_IC_B2 || st == L2_IC_B3)
                    req_snoop_hit_r <= 1'b1;
                di_lines_w = (di_inval_len + {20'd0, di_inval_addr[4:0]} + 25'd31) >> 5;
                if (di_lines_w > 25'd8192 || (di_inv_pend && di_inv_all_r)) begin
                    // > 256 KB bulk load (or coinciding with full sweep): flush all L1D$/L1I$ + 8,192 L2 lines
                    l1_line_valid   <= 512'd0;
                    di_ic_inval_all <= 1'b1;
                    di_inv_pa       <= 20'd0;
                    di_inv_rem      <= 14'd8192;
                    di_inv_all_r    <= 1'b1;
                end else begin
                    // Range invalidation <= 256 KB: preserve unrelated L1D$/L1I$ lines via tag checks!
                    di_inv_pa       <= di_inval_addr[24:5];
                    di_inv_rem      <= (di_lines_w == 25'd0) ? 14'd1 : di_lines_w[13:0];
                    di_inv_all_r    <= 1'b0;
                end
                di_inv_pend  <= 1'b1;
                di_inv_is_di <= 1'b1;
            end else begin
                if (snoop_l1_tag_hit) begin
                    l1_line_valid[snoop_inval_addr[13:5]] <= 1'b0;
                end
                if (cpu_inval_l1_hit) begin
                    l1_line_valid[cpu_inval_addr[13:5]] <= 1'b0;
                end
                if (di_l1_tag_hit) begin
                    l1_line_valid[di_inv_pa[13:5]] <= 1'b0;
                end
            end

            // -----------------------------------------------------------------
            // 32-Entry Full-Tag Snoop FIFO Push/Pop + Overflow Guard
            // -----------------------------------------------------------------
            if (snoop_inval_en) begin
                if (!snoop_full) begin
                    snoop_fifo[snoop_wptr] <= snoop_inval_addr[24:3];
                    snoop_wptr             <= snoop_wptr + 5'd1;
                end else begin
                    snoop_ovf_sweep <= 1'b1;
                end
            end
            if (snoop_pop) begin
                snoop_rptr <= snoop_rptr + 5'd1;
            end
            case ({snoop_push, snoop_pop})
                2'b10: snoop_cnt <= snoop_cnt + 6'd1;
                2'b01: snoop_cnt <= snoop_cnt - 6'd1;
                default: ;
            endcase

            // -----------------------------------------------------------------
            // 8-Entry CPU 32B Invalidation FIFO Push/Pop + Overflow Guard
            // -----------------------------------------------------------------
            if (cpu_inval_en) begin
                if (!inv32_full) begin
                    inv32_fifo[inv32_wptr] <= cpu_inval_addr[24:5];
                    inv32_wptr             <= inv32_wptr + 3'd1;
                    inv32_push              = 1'b1;
                end else begin
                    inv32_ovf_sweep <= 1'b1;
                end
            end
            if (inv32_pop) begin
                inv32_rptr <= inv32_rptr + 3'd1;
            end
            case ({inv32_push, inv32_pop})
                2'b10: inv32_cnt <= inv32_cnt + 4'd1;
                2'b01: inv32_cnt <= inv32_cnt - 4'd1;
                default: ;
            endcase

            // -----------------------------------------------------------------
            // In-Flight Read / Fill Coherency Cancellation
            // -----------------------------------------------------------------
            if (snoop_inval_en) begin
                if (st == L2_MI_WAIT && (snoop_inval_addr[24:5] == req_addr_r[24:5])) begin
                    req_fill_r <= 1'b0;
                    if (!req_is_inst_r) l1_line_valid[req_addr_r[13:5]] <= 1'b0;
                end
                if ((st == L2_L1_RD || st == L2_RD_W1 || st == L2_RD_W2 || st == L2_RD_CHK ||
                     st == L2_IC_B1 || st == L2_IC_B2 || st == L2_IC_B3) &&
                    (req_is_inst_r ? (snoop_inval_addr[24:5] == req_addr_r[24:5])
                                   : (snoop_inval_addr[24:3] == req_addr_r[24:3])))
                    req_snoop_hit_r <= 1'b1;
            end
            if (cpu_inval_en && (cpu_inval_addr[24:5] == req_addr_r[24:5])) begin
                if (st == L2_MI_WAIT) begin
                    req_fill_r <= 1'b0;
                    if (!req_is_inst_r) l1_line_valid[req_addr_r[13:5]] <= 1'b0;
                end
                if (st == L2_L1_RD || st == L2_RD_W1 || st == L2_RD_W2 || st == L2_RD_CHK ||
                    st == L2_IC_B1 || st == L2_IC_B2 || st == L2_IC_B3)
                    req_snoop_hit_r <= 1'b1;
            end

            // -----------------------------------------------------------------
            // Main Cache FSM
            // -----------------------------------------------------------------
            case (st)
                L2_IDLE: begin
                    // Priority 1: Overflow sweeps / DI range invalidation / 32B dcbi/dcbf
                    if (!snoop_chk_pend && !l2_upd_pend && inv32_ovf_sweep && pw_all_drained) begin
                        inv32_ovf_sweep <= 1'b0;
                        inv32_cnt       <= 4'd0;
                        inv32_rptr      <= inv32_wptr;
                        di_inv_pa       <= 20'd0;
                        di_inv_rem      <= 14'd8192;
                        di_inv_all_r    <= 1'b1;
                        di_inv_is_di    <= 1'b0;
                        di_inv_pend     <= 1'b1;
                        st              <= L2_DI_INVAL;
                    end else if (inv32_pop) begin
                        // 1-cycle L2 tag clear handled combinationally via l2_tag_we!
                        st <= L2_IDLE;
                    end else if (!snoop_chk_pend && !l2_upd_pend && !inv32_pending && (di_inv_pend || snoop_ovf_sweep)) begin
                        if (!di_inv_pend && snoop_ovf_sweep) begin
                            snoop_ovf_sweep <= 1'b0;
                            di_inv_pa       <= 20'd0;
                            di_inv_rem      <= 14'd8192;
                            di_inv_all_r    <= 1'b1;
                            di_inv_is_di    <= 1'b0;
                            di_inv_pend     <= 1'b1;
                        end
                        st <= L2_DI_INVAL;
                    end else begin
                        // Drain 1 tag-checked L2 snoop per cycle (stage 1: read l2_tag_bram)
                        if (snoop_pop) begin
                            snoop_chk_pend <= 1'b1;
                            snoop_chk_pa   <= snoop_fifo[snoop_rptr];
                        end

                        if (fp1_l1_rd) begin
                            // FAST PATH 1: 1-cycle L1 D$ Read Hit (runs concurrently with snoops & L2 write-update!)
                            req_addr_r      <= cpu_addr;
                            req_size_r      <= cpu_size;
                            req_we_r        <= 1'b0;
                            req_spans_r     <= 1'b0;
                            req_is_inst_r   <= 1'b0;
                            req_snoop_hit_r <= 1'b0;
                            st              <= L2_L1_RD;
                        end else if (fp2_cached_st) begin
                            // FAST PATH 2: 1-cycle Posted Write + Pipelined Tag-Checked L2 Write-Update!
                            st_pack_tmp        = pack_be_we(cpu_addr[2:0], cpu_size, cpu_wdata);
                            l2_upd_pend        <= 1'b1;
                            l2_upd_pa          <= cpu_addr[24:3];
                            l2_upd_be          <= st_pack_tmp[71:64];
                            l2_upd_data        <= st_pack_tmp[63:0];
                            pw_addr[pw_wptr]   <= cpu_addr;
                            pw_wdata[pw_wptr]  <= cpu_wdata;
                            pw_size[pw_wptr]   <= cpu_size;
                            pw_wptr            <= pw_wptr + 3'd1;
                            pw_push             = 1'b1;
                            cpu_ready          <= 1'b1; // Retire CPU store in 1 cycle!
                        end else if (slow_cpu_go) begin
                            req_addr_r      <= cpu_addr;
                            req_size_r      <= cpu_size;
                            req_we_r        <= cpu_we;
                            req_spans_r     <= spans_line;
                            req_is_inst_r   <= cpu_is_inst;
                            req_snoop_hit_r <= 1'b0;
                            if (cpu_we || !cpu_cached || spans_line) begin
                                if (cpu_we) begin
                                    if (l1_line_valid[cpu_addr[13:5]] && (l1_meta_a[14:4] == cpu_addr[24:14]))
                                        l1_line_valid[cpu_addr[13:5]] <= 1'b0;
                                    if (spans_line) begin
                                        logic [24:0] nxt_pa;
                                        nxt_pa = cpu_addr + 25'd8;
                                        l1_line_valid[nxt_pa[13:5]] <= 1'b0;
                                    end
                                    // l2_tag_bram line clear driven combinationally by slow_uncached_st
                                end
                                req_fill_r <= 1'b0;
                                mi_req     <= 1'b1;
                                mi_we      <= cpu_we;
                                mi_burst   <= 1'b0;
                                mi_size    <= cpu_size;
                                mi_addr    <= cpu_addr;
                                mi_wdata   <= cpu_wdata;
                                st         <= L2_MI_WAIT;
                            end else begin
                                // Cached L1 miss (data or inst): probe 3-BRAM tag + 8-URAM288 L2!
                                // For instruction fetch, always read slot 0 first to stream all 4x64b beats on hit!
                                u_en  <= 1'b1;
                                u_we  <= 9'd0;
                                u_idx <= cpu_is_inst ? {cpu_addr[17:5], 2'd0} : cpu_addr[17:3];
                                st    <= L2_RD_W1;
                            end
                        end
                    end
                end

                L2_L1_RD: begin
                    l1_snoop_hit_cur = req_snoop_hit_r || di_inval_req ||
                                       (snoop_inval_en && (snoop_inval_addr[24:3] == req_addr_r[24:3])) ||
                                       (cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5]));
                    if (!l1_snoop_hit_cur) begin
                        cpu_rdata <= unpack_be(req_addr_r[2:0], req_size_r, l1_rdata);
                        cpu_ready <= 1'b1;
                    end
                    st <= L2_IDLE;
                end

                L2_DI_INVAL: begin
                    // l2_tag_bram[di_inv_pa[17:5]] <= 11'd0 driven combinationally; L1D$ tag-checked above
                    if (!di_inv_all_r && di_inv_is_di) begin
                        di_ic_inval_en   <= 1'b1;
                        di_ic_inval_addr <= di_inv_pa;
                    end
                    if (di_inv_rem <= 14'd1) begin
                        di_inv_pend   <= 1'b0;
                        di_inval_done <= di_inv_is_di;
                        di_inv_is_di  <= 1'b0;
                        di_inv_all_r  <= 1'b0;
                        st            <= L2_IDLE;
                    end else begin
                        di_inv_pa  <= di_inv_pa + 20'd1;
                        di_inv_rem <= di_inv_rem - 14'd1;
                    end
                end

                L2_RD_W1: begin
                    // l2_tag_eff is VALID right now -> Early L2 miss launch saves 2 cycles!
                    logic tag_hit_w1;
                    if (req_is_inst_r) begin
                        tag_hit_w1 = !inst_snoop_coll_32b &&
                                     (l2_tag_eff[10:4] == req_addr_r[24:18]) &&
                                     (l2_tag_eff[3:0]  == 4'b1111);
                    end else begin
                        tag_hit_w1 = !req_snoop_hit_r && !di_inval_req &&
                                     !(snoop_inval_en && (snoop_inval_addr[24:3] == req_addr_r[24:3])) &&
                                     !(cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5])) &&
                                     (l2_tag_eff[10:4] == req_addr_r[24:18]) &&
                                     l2_tag_eff[req_addr_r[4:3]];
                    end

                    if (!tag_hit_w1) begin
                        req_fill_r  <= 1'b1;
                        fill_v_mask <= 4'd0;
                        mi_req      <= 1'b1;
                        mi_we       <= 1'b0;
                        mi_burst    <= 1'b1; // 32-byte ARLEN=3 cache-line burst fill!
                        mi_size     <= req_size_r;
                        mi_addr     <= req_addr_r;
                        st          <= L2_MI_WAIT;
                    end else begin
                        if (req_is_inst_r) begin
                            // Pipeline slot 1 read from L2 URAM!
                            u_en  <= 1'b1;
                            u_we  <= 9'd0;
                            u_idx <= {req_addr_r[17:5], 2'd1};
                        end
                        st <= L2_RD_W2;
                    end
                end

                L2_RD_W2: begin
                    if (req_is_inst_r) begin
                        // Pipeline slot 2 read from L2 URAM!
                        u_en  <= 1'b1;
                        u_we  <= 9'd0;
                        u_idx <= {req_addr_r[17:5], 2'd2};
                    end
                    st <= L2_RD_CHK;
                end

                L2_RD_CHK: begin
                    if (req_is_inst_r) begin
                        if (inst_l2_beat_ok) begin
                            // Slot 0 streamed via ic_burst_valid; issue slot 3 read!
                            if (req_addr_r[4:3] == 2'd0)
                                inst_ret_word <= unpack_be(req_addr_r[2:0], 3'd4, u_rdata[63:0]);
                            u_en  <= 1'b1;
                            u_we  <= 9'd0;
                            u_idx <= {req_addr_r[17:5], 2'd3};
                            st    <= L2_IC_B1;
                        end else begin
                            req_fill_r  <= 1'b1;
                            fill_v_mask <= 4'd0;
                            mi_req      <= 1'b1;
                            mi_we       <= 1'b0;
                            mi_burst    <= 1'b1;
                            mi_size     <= req_size_r;
                            mi_addr     <= req_addr_r;
                            st          <= L2_MI_WAIT;
                        end
                    end else begin
                        if (l2_data_hit_chk) begin
                            l1_line_valid[req_addr_r[13:5]] <= 1'b1;
                            cpu_rdata <= unpack_be(req_addr_r[2:0], req_size_r, u_rdata[63:0]);
                            cpu_ready <= 1'b1;
                            st        <= L2_IDLE;
                        end else begin
                            req_fill_r  <= 1'b1;
                            fill_v_mask <= 4'd0;
                            mi_req      <= 1'b1;
                            mi_we       <= 1'b0;
                            mi_burst    <= 1'b1;
                            mi_size     <= req_size_r;
                            mi_addr     <= req_addr_r;
                            st          <= L2_MI_WAIT;
                        end
                    end
                end

                L2_IC_B1: begin
                    if (inst_l2_beat_ok) begin
                        if (req_addr_r[4:3] == 2'd1)
                            inst_ret_word <= unpack_be(req_addr_r[2:0], 3'd4, u_rdata[63:0]);
                        st <= L2_IC_B2;
                    end else begin
                        req_fill_r  <= 1'b1;
                        fill_v_mask <= 4'd0;
                        mi_req      <= 1'b1;
                        mi_we       <= 1'b0;
                        mi_burst    <= 1'b1;
                        mi_size     <= req_size_r;
                        mi_addr     <= req_addr_r;
                        st          <= L2_MI_WAIT;
                    end
                end

                L2_IC_B2: begin
                    if (inst_l2_beat_ok) begin
                        if (req_addr_r[4:3] == 2'd2)
                            inst_ret_word <= unpack_be(req_addr_r[2:0], 3'd4, u_rdata[63:0]);
                        st <= L2_IC_B3;
                    end else begin
                        req_fill_r  <= 1'b1;
                        fill_v_mask <= 4'd0;
                        mi_req      <= 1'b1;
                        mi_we       <= 1'b0;
                        mi_burst    <= 1'b1;
                        mi_size     <= req_size_r;
                        mi_addr     <= req_addr_r;
                        st          <= L2_MI_WAIT;
                    end
                end

                L2_IC_B3: begin
                    if (inst_l2_beat_ok) begin
                        cpu_rdata <= (req_addr_r[4:3] == 2'd3)
                                     ? unpack_be(req_addr_r[2:0], 3'd4, u_rdata[63:0])
                                     : inst_ret_word;
                        cpu_ready <= 1'b1;
                        st        <= L2_IDLE;
                    end else begin
                        req_fill_r  <= 1'b1;
                        fill_v_mask <= 4'd0;
                        mi_req      <= 1'b1;
                        mi_we       <= 1'b0;
                        mi_burst    <= 1'b1;
                        mi_size     <= req_size_r;
                        mi_addr     <= req_addr_r;
                        st          <= L2_MI_WAIT;
                    end
                end

                L2_MI_WAIT: begin
                    // Stream all 4 x 64-bit beats into L2 URAM (+ L1 D$ for data OR L1 I$ for inst!)
                    if (mi_burst_valid && req_fill_r && !mi_fill_cancel_now) begin
                        u_en        <= 1'b1;
                        u_we        <= 9'b1_1111_1111;
                        u_idx       <= {req_addr_r[17:5], mi_burst_idx};
                        u_wdata     <= {1'b1, req_addr_r[24:18], mi_rdata64};
                        fill_v_mask <= fill_v_mask | (4'd1 << mi_burst_idx);
                        if (!req_is_inst_r)
                            l1_line_valid[req_addr_r[13:5]] <= 1'b1;
                    end
                    if (mi_ready) begin
                        mi_req    <= 1'b0;
                        mi_burst  <= 1'b0;
                        cpu_rdata <= mi_rdata;
                        cpu_ready <= 1'b1;
                        st        <= L2_IDLE;
                    end
                end

                default: st <= L2_IDLE;
            endcase

            case ({pw_push, pw_pop})
                2'b10:   pw_cnt <= pw_cnt + 4'd1;
                2'b01:   pw_cnt <= pw_cnt - 4'd1;
                default: ;
            endcase
        end
    end

endmodule
