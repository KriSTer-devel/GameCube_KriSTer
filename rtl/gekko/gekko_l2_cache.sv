// gekko_l2_cache.sv — 256 KB 8-URAM288 L2 Cache (3-BRAM Tag Array) +
//                     16-Entry Posted Write FIFO + 32-Byte Burst Refills for L1 I$ & L1 D$
// Wave 2 S7 Upgrades:
//   - Removes redundant 16 KB direct-mapped L1 D$ (reclaims 4 RAMB36E2 + LUTRAM; L1 D$ is now
//     a 32 KB 2-way write-back write-allocate cache with BRAM tags inside gekko_cpu!)
//   - Streams 4 x 64-bit beats on ic_burst_valid/idx/data64 for BOTH L1 I$ and L1 D$ 32B fills
//     (on both L2 hits and DDR4 ARLEN=3 misses, zero new top-level ports!)
//   - Expands Posted Write FIFO from 8 -> 16 entries for zero-stall 32B dirty line write-backs
//   - Exact per-line DI range invalidation for all DI transfer lengths (never nukes unrelated
//     dirty lines in the write-back L1 D$!)
`timescale 1ns / 1ps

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
    (* ram_style = "ultra", cascade_height = 1 *) logic [71:0] mem [0:DEPTH-1];
    logic [71:0] mem_pipe;
    integer b;
    always_ff @(posedge clk) begin
        if (en) begin
            for (b = 0; b < 9; b = b + 1) begin
                if (we[b])
                    mem[addr][b*8 +: 8] <= wdata[b*8 +: 8];
            end
            mem_pipe <= mem[addr];
            rdata    <= mem_pipe;
        end
    end
endmodule

// 4 x RAMB36E2 Simple Dual-Port BRAM for L2 32B-Line Tag ({epoch[3:0], tag[6:0], valid[3:0]})
// 4-bit generation epoch gives 1-cycle zero-sweep reset & soft-reset invalidation!
module l2_tag_bram (
    input  logic        clk,
    input  logic        we,
    input  logic [12:0] waddr,
    input  logic [14:0] wdata,
    input  logic        re,
    input  logic [12:0] raddr,
    output logic [14:0] rdata
);
    (* ram_style = "block" *) logic [14:0] mem [0:8191];
    integer ti;
    initial begin
        for (ti = 0; ti < 8192; ti = ti + 1) mem[ti] = 15'd0;
    end
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        if (re) rdata <= mem[raddr];
    end
endmodule

module gekko_l2_cache #(
    parameter bit RST_SWEEP_L2 = 1'b1
) (
    input  logic        clk,
    input  logic        rst_n,

    // CPU Side
    input  logic        cpu_req,
    input  logic        cpu_we,
    input  logic        cpu_cached,         // 1 for cached MEM1 (32B line fill / write-update)
    input  logic        cpu_is_inst = 1'b0, // 1 for L1 I$ fetch, 0 for L1 D$ access
    input  logic [2:0]  cpu_size,           // 1, 2, or 4 bytes
    input  logic [24:0] cpu_addr,
    input  logic [31:0] cpu_wdata,
    output logic        cpu_ready,
    output logic [31:0] cpu_rdata,
    output logic        wr_posted_busy,

    // 32-Byte Burst Fill Stream directly to Gekko L1 I$ & L1 D$ (4 x 64-bit beats)
    output logic        ic_burst_valid,
    output logic [1:0]  ic_burst_idx,
    output logic [63:0] ic_burst_data64,

    // CPU 32-Byte Data Cache-Line Invalidation (dcbi / dcbf)
    input  logic        cpu_inval_en,
    input  logic [24:0] cpu_inval_addr,

    // Flipper MI 8-Byte DMA Write Snoop Invalidation (32-entry full-tag FIFO + overflow guard)
    input  logic        snoop_inval_en,
    input  logic [24:0] snoop_inval_addr,

    // Host DI ISO DMA Range Cache Invalidation (exact per-line range inval for L1D$/L1I$ + L2$)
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
        L2_RD_W1,
        L2_RD_W2,
        L2_RD_CHK,
        L2_BURST_B1,
        L2_BURST_B2,
        L2_BURST_B3,
        L2_BURST_DONE,
        L2_MI_WAIT
    } l2_st_t;

    l2_st_t      st;
    logic [24:0] req_addr_r;
    logic [2:0]  req_size_r;
    logic        req_we_r;
    logic        req_spans_r;
    logic        req_fill_r;
    logic        req_snoop_hit_r;
    logic [3:0]  fill_v_mask;
    logic [31:0] burst_ret_word;

    // 16-Entry Posted Write FIFO (accepts two full 32B dirty evictions back-to-back!)
    logic [24:0] pw_addr  [0:15];
    (* ram_style = "distributed" *) logic [31:0] pw_wdata [0:15];
    (* ram_style = "distributed" *) logic [2:0]  pw_size  [0:15];
    logic [3:0]  pw_wptr, pw_rptr;
    logic [4:0]  pw_cnt;
    logic [15:0] pw_cam_v;
    logic        pw_mi_active;
    logic        pw_cam_hit_line;
    always_comb begin
        pw_cam_hit_line = pw_mi_active && (mi_addr[24:5] == cpu_addr[24:5]);
        for (int pk = 0; pk < 16; pk = pk + 1) begin
            if (pw_cam_v[pk] && (pw_addr[pk][24:5] == cpu_addr[24:5]))
                pw_cam_hit_line = 1'b1;
        end
    end

    wire         pw_empty       = (pw_cnt == 5'd0);
    wire         pw_full        = (pw_cnt == 5'd16);
    wire         pw_fifo_drained   = pw_empty && !pw_mi_active;
    wire         pw_bvalid_drained = pw_empty && !pw_mi_active && !mi_wr_outstanding;

    // 32-Entry CPU 32-Byte Invalidation FIFO (B10-M1: RAM32M16 + CAM-gated pop -> zero stalls/overflows under fast dcbi!)
    (* ram_style = "distributed" *) logic [19:0] inv32_fifo [0:31]; // PA[24:5]
    initial begin
        for (int ii = 0; ii < 32; ii = ii + 1) inv32_fifo[ii] = 20'd0;
    end
    logic [4:0]  inv32_wptr, inv32_rptr;
    logic [5:0]  inv32_cnt;
    logic        inv32_ovf_sweep;
    wire         inv32_empty = (inv32_cnt == 6'd0);
    wire         inv32_full  = (inv32_cnt == 6'd32);
    wire [19:0]  inv32_head  = inv32_fifo[inv32_rptr];
    logic        pw_cam_hit_inv32;
    always_comb begin
        pw_cam_hit_inv32 = pw_mi_active && (mi_addr[24:5] == inv32_head);
        for (int pk = 0; pk < 16; pk = pk + 1) begin
            if (pw_cam_v[pk] && (pw_addr[pk][24:5] == inv32_head))
                pw_cam_hit_inv32 = 1'b1;
        end
    end

    assign       wr_posted_busy = !pw_empty || pw_mi_active || mi_wr_outstanding || !inv32_empty || inv32_ovf_sweep;

    // 32-Entry Full-Tag Snoop FIFO (PA[24:3], 22 bits -> tag-checked L2 snoops + overflow guard!)
    (* ram_style = "distributed" *) logic [21:0] snoop_fifo [0:31];
    initial begin
        for (int ii = 0; ii < 32; ii = ii + 1) snoop_fifo[ii] = 22'd0;
    end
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

    // Pending Host DI DMA / Soft-Reset / Overflow L2 Tag Sweep
    logic        di_inv_pend;
    logic        di_inv_is_di;   // 1 = pulse di_inval_done on completion & emit per-line di_ic_inval_en
    logic        di_inv_all_r;   // 1 = full L2 reset/overflow sweep (8192 lines)
    logic [24:5] di_inv_pa;
    logic [19:0] di_inv_rem;
    // Queue slot so a Host DI range inval never aborts an active 8192-line full-L2 scrub!
    logic        di_req_q_v;
    logic [24:5] di_req_q_pa;
    logic [19:0] di_req_q_rem;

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
    wire snoop_hits_cpu = snoop_inval_en && (snoop_inval_addr[24:3] == cpu_addr[24:3]);

    // =========================================================================
    // 3. 256 KB 8-URAM288 L2 Data Array + 3-RAMB36E2 32B-Line Tag BRAM
    // =========================================================================
    logic        u_en;
    logic [8:0]  u_we;
    logic [14:0] u_idx;     // PA[17:3]
    logic [71:0] u_wdata;
    logic [71:0] b0_rdata, b1_rdata;
    logic        bank_d1, bank_d2;

    wire b0_en = u_en && !u_idx[14];
    wire b1_en = u_en &&  u_idx[14];
    logic b0_en_d1, b1_en_d1;
    always_ff @(posedge clk) begin
        b0_en_d1 <= b0_en;
        b1_en_d1 <= b1_en;
    end

    l2_uram_bank #(.DEPTH(16384)) u_bank0 (
        .clk(clk), .en(b0_en || b0_en_d1), .we(b0_en ? u_we : 9'd0), .addr(u_idx[13:0]), .wdata(u_wdata), .rdata(b0_rdata)
    );
    l2_uram_bank #(.DEPTH(16384)) u_bank1 (
        .clk(clk), .en(b1_en || b1_en_d1), .we(b1_en ? u_we : 9'd0), .addr(u_idx[13:0]), .wdata(u_wdata), .rdata(b1_rdata)
    );

    always_ff @(posedge clk) begin
        bank_d1 <= u_idx[14];
        bank_d2 <= bank_d1;
    end

    wire [71:0] u_rdata = bank_d2 ? b1_rdata : b0_rdata;

    // 4-BRAM L2 Tag Array + 4-Bit Generation Epoch + 1-Cycle Write-to-Read Bypass
    // l2_epoch is reset-free (power-on INIT=0; bumps 0->1..15 on each rst_n release so all
    // prior tags become invalid in 1 cycle; scrubs BRAM only on 15->1 wrap).
    logic [3:0]  l2_epoch = 4'd0;
    logic        rst_bump_pend;
    logic        l2_epoch_bump_ovf;
    always_ff @(posedge clk) begin
        if (rst_n && (rst_bump_pend || l2_epoch_bump_ovf)) begin
            if (l2_epoch == 4'd15) l2_epoch <= 4'd1;
            else                   l2_epoch <= l2_epoch + 4'd1;
        end
    end

    logic        l2_tag_we, l2_tag_re;
    logic [12:0] l2_tag_waddr, l2_tag_raddr;
    logic [14:0] l2_tag_wdata, l2_tag_rdata;
    logic        tag_byp_v;
    logic [14:0] tag_byp_data;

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

    wire [14:0] l2_tag_eff = tag_byp_v ? tag_byp_data : l2_tag_rdata;

    // =========================================================================
    // 4. Combinational Priority, Tag BRAM Control & 32B Burst Output
    // =========================================================================
    wire inv32_pending = !inv32_empty || inv32_ovf_sweep || cpu_inval_en;
    wire sweep_pending = di_inv_pend || di_req_q_v || snoop_ovf_sweep || di_inval_req;
    assign l2_epoch_bump_ovf = (st == L2_IDLE) && !rst_bump_pend && !snoop_chk_pend && !l2_upd_pend &&
                               !inv32_pending && !di_inv_pend && !di_inval_req && pw_bvalid_drained && snoop_ovf_sweep;
    wire idle_clear_for_cpu = (st == L2_IDLE) && !rst_bump_pend && !inv32_pending && !sweep_pending;

    // Pop 1 entry from inv32_fifo (B10-M1: CAM-gated on !pw_cam_hit(inv32_head) instead of global pw_bvalid_drained!)
    wire inv32_pop = (st == L2_IDLE) && !rst_bump_pend && !snoop_chk_pend && !l2_upd_pend && !pw_cam_hit_inv32 &&
                     !inv32_empty && !inv32_ovf_sweep;

    // Pop 1 entry from snoop_fifo (runs at 1 snoop/cycle with back-to-back tag bypass!)
    wire snoop_pop = (st == L2_IDLE) && !rst_bump_pend && !l2_upd_pend && !inv32_pending && !sweep_pending && !snoop_empty;
    wire snoop_push = snoop_inval_en && !snoop_full;

    // Fast Path: 1-cycle Posted Write + Pipelined Tag-Checked L2 Write-Update
    wire fp2_cached_st = idle_clear_for_cpu && snoop_empty && !snoop_chk_pend &&
                         cpu_req && !cpu_ready && !snoop_hits_cpu &&
                         cpu_we && cpu_cached && !spans_line && !pw_full;

    // Slow Path: L2 Read Probe (L1 I$ or L1 D$ 32B fill) or Uncached/Cross-Line op
    wire slow_read_cached = !cpu_we && cpu_cached && !spans_line;
    wire slow_cpu_go = idle_clear_for_cpu && snoop_empty && !snoop_chk_pend && !l2_upd_pend &&
                       (slow_read_cached ? !pw_cam_hit_line : pw_fifo_drained) && (!cpu_we || !mi_wr_outstanding) &&
                       cpu_req && !cpu_ready && !snoop_hits_cpu &&
                       !fp2_cached_st;

    wire slow_uncached_st = slow_cpu_go && cpu_we && (!cpu_cached || spans_line);
    wire slow_l2_probe    = slow_cpu_go && !cpu_we && cpu_cached && !spans_line;

    // Cancel condition for active L2_MI_WAIT burst fill
    wire mi_fill_cancel_now = (st == L2_MI_WAIT) && req_fill_r && (
                                  di_inval_req ||
                                  (snoop_inval_en && (snoop_inval_addr[24:5] == req_addr_r[24:5])) ||
                                  (cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5]))
                              );

    wire [24:0] nxt_req_pa = req_addr_r + 25'd8;

    // L2 Tag BRAM Read Port Control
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
                         (l2_tag_eff[14:11] == l2_epoch) &&
                         (l2_tag_eff[10:4]  == snoop_chk_pa[24:18]) &&
                         l2_tag_eff[snoop_chk_pa[4:3]];
    wire l2_upd_hit    = l2_upd_pend &&
                         (l2_tag_eff[14:11] == l2_epoch) &&
                         (l2_tag_eff[10:4]  == l2_upd_pa[24:18]) &&
                         l2_tag_eff[l2_upd_pa[4:3]] &&
                         !(snoop_inval_en && (snoop_inval_addr[24:3] == l2_upd_pa)) &&
                         !(cpu_inval_en   && (cpu_inval_addr[24:5]   == l2_upd_pa[24:5])) &&
                         !di_inval_req;

    always_comb begin
        l2_tag_we    = 1'b0;
        l2_tag_waddr = 13'd0;
        l2_tag_wdata = 15'd0;
        if (snoop_chk_hit) begin
            l2_tag_we    = 1'b1;
            l2_tag_waddr = snoop_chk_pa[17:5];
            l2_tag_wdata = {l2_epoch, l2_tag_eff[10:4], l2_tag_eff[3:0] & ~(4'd1 << snoop_chk_pa[4:3])};
        end else if (inv32_pop) begin
            l2_tag_we    = 1'b1;
            l2_tag_waddr = inv32_head[12:0]; // PA[17:5]
            l2_tag_wdata = 15'd0;
        end else if (st == L2_DI_INVAL) begin
            l2_tag_we    = 1'b1;
            l2_tag_waddr = di_inv_pa[17:5];
            l2_tag_wdata = 15'd0;
        end else if (slow_uncached_st) begin
            l2_tag_we    = 1'b1;
            l2_tag_waddr = cpu_addr[17:5];
            l2_tag_wdata = 15'd0;
        end else if (st == L2_MI_WAIT) begin
            if (mi_ready && req_we_r && req_spans_r) begin
                l2_tag_we    = 1'b1;
                l2_tag_waddr = nxt_req_pa[17:5];
                l2_tag_wdata = 15'd0;
            end else if (mi_fill_cancel_now) begin
                l2_tag_we    = 1'b1;
                l2_tag_waddr = req_addr_r[17:5];
                l2_tag_wdata = 15'd0;
            end else if (mi_burst_valid && req_fill_r) begin
                l2_tag_we    = 1'b1;
                l2_tag_waddr = req_addr_r[17:5];
                l2_tag_wdata = {l2_epoch, req_addr_r[24:18], fill_v_mask | (4'd1 << mi_burst_idx)};
            end
        end
    end

    // L2 -> L1 I$/D$ 4x64-bit Burst Stream (BOTH L2 hit and DDR4 ARLEN=3 miss!)
    // Registered at the L2 output boundary to cut the u_l2_cache -> u_gekko timing path!
    wire burst_snoop_coll_32b = req_snoop_hit_r || di_inval_req ||
                                (snoop_inval_en && (snoop_inval_addr[24:5] == req_addr_r[24:5])) ||
                                (cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5]));
    wire burst_l2_beat_ok = !burst_snoop_coll_32b &&
                            u_rdata[71] && (u_rdata[70:64] == req_addr_r[24:18]);

    logic        ic_burst_valid_nxt;
    logic [1:0]  ic_burst_idx_nxt;
    logic [63:0] ic_burst_data64_nxt;
    always_comb begin
        ic_burst_valid_nxt  = 1'b0;
        ic_burst_idx_nxt    = 2'd0;
        ic_burst_data64_nxt = 64'd0;
        if (st == L2_MI_WAIT && req_fill_r && mi_burst_valid && !mi_fill_cancel_now) begin
            ic_burst_valid_nxt  = 1'b1;
            ic_burst_idx_nxt    = mi_burst_idx;
            ic_burst_data64_nxt = mi_rdata64;
        end else if (burst_l2_beat_ok) begin
            case (st)
                L2_RD_CHK:   begin ic_burst_valid_nxt = 1'b1; ic_burst_idx_nxt = 2'd0; ic_burst_data64_nxt = u_rdata[63:0]; end
                L2_BURST_B1: begin ic_burst_valid_nxt = 1'b1; ic_burst_idx_nxt = 2'd1; ic_burst_data64_nxt = u_rdata[63:0]; end
                L2_BURST_B2: begin ic_burst_valid_nxt = 1'b1; ic_burst_idx_nxt = 2'd2; ic_burst_data64_nxt = u_rdata[63:0]; end
                L2_BURST_B3: begin ic_burst_valid_nxt = 1'b1; ic_burst_idx_nxt = 2'd3; ic_burst_data64_nxt = u_rdata[63:0]; end
                default: ;
            endcase
        end
    end

    // Reset-free LUTRAM writes for Posted Write FIFO, Snoop FIFO, and CPU Inval FIFO
    always_ff @(posedge clk) begin
        if (fp2_cached_st) begin
            pw_addr[pw_wptr]  <= cpu_addr;
            pw_wdata[pw_wptr] <= cpu_wdata;
            pw_size[pw_wptr]  <= cpu_size;
        end
        if (snoop_inval_en && !snoop_full) begin
            snoop_fifo[snoop_wptr] <= snoop_inval_addr[24:3];
        end
        if (cpu_inval_en && !inv32_full) begin
            inv32_fifo[inv32_wptr] <= cpu_inval_addr[24:5];
        end
        ic_burst_idx    <= ic_burst_idx_nxt;
        ic_burst_data64 <= ic_burst_data64_nxt;
    end

    // =========================================================================
    // 5. Main Sequential Control FSM
    // =========================================================================
    integer si;
    logic [71:0] st_pack_tmp;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st               <= L2_IDLE;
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
            req_snoop_hit_r  <= 1'b0;
            fill_v_mask      <= 4'd0;
            burst_ret_word   <= 32'd0;
            pw_wptr          <= 4'd0;
            pw_cam_v         <= 16'd0;
            pw_rptr          <= 4'd0;
            pw_cnt           <= 5'd0;
            pw_mi_active     <= 1'b0;
            ic_burst_valid   <= 1'b0;
            inv32_wptr       <= 5'd0;
            inv32_rptr       <= 5'd0;
            inv32_cnt        <= 6'd0;
            inv32_ovf_sweep  <= 1'b0;
            snoop_wptr       <= 5'd0;
            snoop_rptr       <= 5'd0;
            snoop_cnt        <= 6'd0;
            snoop_ovf_sweep  <= 1'b0;
            snoop_chk_pend   <= 1'b0;
            snoop_chk_pa     <= 22'd0;
            l2_upd_pend      <= 1'b0;
            l2_upd_pa        <= 22'd0;
            l2_upd_be        <= 8'd0;
            l2_upd_data      <= 64'd0;
            rst_bump_pend    <= 1'b1;
            di_inv_pend      <= 1'b0;
            di_inv_is_di     <= 1'b0;
            di_inv_all_r     <= 1'b0;
            di_inv_pa        <= 20'd0;
            di_inv_rem       <= 20'd0;
            di_req_q_v       <= 1'b0;
            di_req_q_pa      <= 20'd0;
            di_req_q_rem     <= 20'd0;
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
            ic_burst_valid   <= ic_burst_valid_nxt;

            if (rst_bump_pend) begin
                rst_bump_pend <= 1'b0;
                if (RST_SWEEP_L2 && (l2_epoch == 4'd15)) begin
                    // Epoch wrapped (15th soft reset) -> scrub BRAM tag array once
                    di_inv_pa    <= 20'd0;
                    di_inv_rem   <= 20'd8192;
                    di_inv_all_r <= 1'b1;
                    di_inv_is_di <= 1'b0;
                    di_inv_pend  <= 1'b1;
                end
            end

            // -----------------------------------------------------------------
            // Background 16-Entry Posted Write FIFO -> Pipelined HP0 MI Drain
            // -----------------------------------------------------------------
            if (pw_mi_active) begin
                if (mi_ready) begin
                    if (!pw_empty && (st != L2_RD_W1) && (st != L2_RD_CHK) && (st != L2_MI_WAIT)) begin
                        mi_req       <= 1'b1;
                        mi_we        <= 1'b1;
                        mi_burst     <= 1'b0;
                        mi_addr      <= pw_addr[pw_rptr];
                        mi_size      <= pw_size[pw_rptr];
                        mi_wdata     <= pw_wdata[pw_rptr];
                        pw_cam_v[pw_rptr] <= 1'b0;
                        pw_rptr      <= pw_rptr + 4'd1;
                        pw_pop        = 1'b1;
                        pw_mi_active <= 1'b1;
                    end else begin
                        mi_req       <= 1'b0;
                        pw_mi_active <= 1'b0;
                    end
                end
            end else if (!pw_empty && (st != L2_MI_WAIT) && (st != L2_RD_W1) && (st != L2_RD_CHK)) begin
                mi_req       <= 1'b1;
                mi_we        <= 1'b1;
                mi_burst     <= 1'b0;
                mi_addr      <= pw_addr[pw_rptr];
                mi_size      <= pw_size[pw_rptr];
                mi_wdata     <= pw_wdata[pw_rptr];
                pw_cam_v[pw_rptr] <= 1'b0;
                pw_rptr      <= pw_rptr + 4'd1;
                pw_pop        = 1'b1;
                pw_mi_active <= 1'b1;
            end

            // -----------------------------------------------------------------
            // Pipelined 1-Cycle L2 Cached-Store Write-Update Execution (Tag Hit Only!)
            // -----------------------------------------------------------------
            if (l2_upd_hit) begin
                u_en    <= 1'b1;
                u_we    <= {1'b0, l2_upd_be};
                u_idx   <= l2_upd_pa[17:3];
                u_wdata <= {8'd0, l2_upd_data};
            end

            // -----------------------------------------------------------------
            // DI Exact Per-Line Range Invalidation (never nukes unrelated WB L1D$ lines!)
            // -----------------------------------------------------------------
            if (di_inval_req) begin
                logic [24:0] di_lines_w;
                if (st == L2_MI_WAIT) req_fill_r <= 1'b0;
                if (st == L2_RD_W1 || st == L2_RD_W2 || st == L2_RD_CHK ||
                    st == L2_BURST_B1 || st == L2_BURST_B2 || st == L2_BURST_B3)
                    req_snoop_hit_r <= 1'b1;
                di_lines_w   = (di_inval_len + {20'd0, di_inval_addr[4:0]} + 25'd31) >> 5;
                if (di_inv_pend && di_inv_all_r) begin
                    // Never abort an active 8192-line full-L2 tag scrub: run DI range inval right after!
                    di_req_q_v   <= 1'b1;
                    di_req_q_pa  <= di_inval_addr[24:5];
                    di_req_q_rem <= (di_lines_w == 25'd0) ? 20'd1 : di_lines_w[19:0];
                end else begin
                    di_inv_pa    <= di_inval_addr[24:5];
                    di_inv_rem   <= (di_lines_w == 25'd0) ? 20'd1 : di_lines_w[19:0];
                    di_inv_all_r <= 1'b0;
                    di_inv_pend  <= 1'b1;
                    di_inv_is_di <= 1'b1;
                end
            end

            // -----------------------------------------------------------------
            // 32-Entry Full-Tag Snoop FIFO Push/Pop + Overflow Guard
            // -----------------------------------------------------------------
            if (snoop_inval_en) begin
                if (!snoop_full) begin
                    snoop_wptr <= snoop_wptr + 5'd1;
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
            // 32-Entry CPU 32B Invalidation FIFO Push/Pop + Overflow Guard
            // -----------------------------------------------------------------
            if (cpu_inval_en) begin
                if (!inv32_full) begin
                    inv32_wptr <= inv32_wptr + 5'd1;
                    inv32_push  = 1'b1;
                end else begin
                    inv32_ovf_sweep <= 1'b1;
                end
            end
            if (inv32_pop) begin
                inv32_rptr <= inv32_rptr + 5'd1;
            end
            case ({inv32_push, inv32_pop})
                2'b10: inv32_cnt <= inv32_cnt + 6'd1;
                2'b01: inv32_cnt <= inv32_cnt - 6'd1;
                default: ;
            endcase

            // -----------------------------------------------------------------
            // In-Flight Read / Fill Coherency Cancellation
            // -----------------------------------------------------------------
            if (snoop_inval_en) begin
                if (st == L2_MI_WAIT && (snoop_inval_addr[24:5] == req_addr_r[24:5]))
                    req_fill_r <= 1'b0;
                if ((st == L2_RD_W1 || st == L2_RD_W2 || st == L2_RD_CHK ||
                     st == L2_BURST_B1 || st == L2_BURST_B2 || st == L2_BURST_B3) &&
                    (snoop_inval_addr[24:5] == req_addr_r[24:5]))
                    req_snoop_hit_r <= 1'b1;
            end
            if (cpu_inval_en && (cpu_inval_addr[24:5] == req_addr_r[24:5])) begin
                if (st == L2_MI_WAIT) req_fill_r <= 1'b0;
                if (st == L2_RD_W1 || st == L2_RD_W2 || st == L2_RD_CHK ||
                    st == L2_BURST_B1 || st == L2_BURST_B2 || st == L2_BURST_B3)
                    req_snoop_hit_r <= 1'b1;
            end

            // -----------------------------------------------------------------
            // Main Cache FSM
            // -----------------------------------------------------------------
            case (st)
                L2_IDLE: begin
                    if (!snoop_chk_pend && !l2_upd_pend && !di_inv_pend && !di_inval_req && inv32_ovf_sweep && pw_bvalid_drained) begin
                        inv32_ovf_sweep <= 1'b0;
                        inv32_cnt       <= 6'd0;
                        inv32_rptr      <= inv32_wptr;
                        di_inv_pa       <= 20'd0;
                        di_inv_rem      <= 20'd8192;
                        di_inv_all_r    <= 1'b1;
                        di_inv_is_di    <= 1'b0;
                        di_inv_pend     <= 1'b1;
                        st              <= L2_DI_INVAL;
                    end else if (inv32_pop) begin
                        st <= L2_IDLE;
                    end else if (!snoop_chk_pend && !l2_upd_pend && !inv32_pending && !di_inval_req && pw_bvalid_drained && (di_inv_pend || di_req_q_v || snoop_ovf_sweep)) begin
                        if (!di_inv_pend && di_req_q_v) begin
                            di_req_q_v   <= 1'b0;
                            di_inv_pa    <= di_req_q_pa;
                            di_inv_rem   <= di_req_q_rem;
                            di_inv_all_r <= 1'b0;
                            di_inv_is_di <= 1'b1;
                            di_inv_pend  <= 1'b1;
                            st           <= L2_DI_INVAL;
                        end else if (!di_inv_pend && snoop_ovf_sweep) begin
                            snoop_ovf_sweep <= 1'b0;
                            snoop_cnt       <= 6'd0;
                            snoop_rptr      <= snoop_push ? (snoop_wptr + 5'd1) : snoop_wptr;
                            di_ic_inval_all <= 1'b1;
                            if (l2_epoch == 4'd15) begin
                                di_inv_pa    <= 20'd0;
                                di_inv_rem   <= 20'd8192;
                                di_inv_all_r <= 1'b1;
                                di_inv_is_di <= 1'b0;
                                di_inv_pend  <= 1'b1;
                                st           <= L2_DI_INVAL;
                            end else begin
                                st           <= L2_IDLE;
                            end
                        end else begin
                            st <= L2_DI_INVAL;
                        end
                    end else begin
                        if (snoop_pop) begin
                            snoop_chk_pend <= 1'b1;
                            snoop_chk_pa   <= snoop_fifo[snoop_rptr];
                        end

                        if (fp2_cached_st) begin
                            // FAST PATH: 1-cycle Posted Write + Pipelined Tag-Checked L2 Write-Update
                            st_pack_tmp   = pack_be_we(cpu_addr[2:0], cpu_size, cpu_wdata);
                            l2_upd_pend  <= 1'b1;
                            l2_upd_pa    <= cpu_addr[24:3];
                            l2_upd_be    <= st_pack_tmp[71:64];
                            l2_upd_data  <= st_pack_tmp[63:0];
                            pw_cam_v[pw_wptr] <= 1'b1;
                            pw_wptr      <= pw_wptr + 4'd1;
                            pw_push       = 1'b1;
                            cpu_ready    <= 1'b1;
                        end else if (slow_cpu_go) begin
                            req_addr_r      <= cpu_addr;
                            req_size_r      <= cpu_size;
                            req_we_r        <= cpu_we;
                            req_spans_r     <= spans_line;
                            req_snoop_hit_r <= 1'b0;
                            if (cpu_we || !cpu_cached || spans_line) begin
                                req_fill_r <= 1'b0;
                                mi_req     <= 1'b1;
                                mi_we      <= cpu_we;
                                mi_burst   <= 1'b0;
                                mi_size    <= cpu_size;
                                mi_addr    <= cpu_addr;
                                mi_wdata   <= cpu_wdata;
                                st         <= L2_MI_WAIT;
                            end else begin
                                // Cached L1 I$ or L1 D$ miss: probe 3-BRAM tag + stream all 4x64b from L2 URAM!
                                u_en  <= 1'b1;
                                u_we  <= 9'd0;
                                u_idx <= {cpu_addr[17:5], 2'd0};
                                st    <= L2_RD_W1;
                            end
                        end
                    end
                end

                L2_DI_INVAL: begin
                    if (snoop_inval_en && !di_inv_all_r && di_inv_is_di) begin
                        // Yield 1 cycle so dma_snoop_en owns CPU Port B exclusively (zero dropped L1 snoops)
                    end else begin
                        if (!di_inv_all_r && di_inv_is_di) begin
                            di_ic_inval_en   <= 1'b1;
                            di_ic_inval_addr <= di_inv_pa;
                        end
                        if (di_inv_rem <= 20'd1) begin
                            di_inval_done <= di_inv_is_di;
                            if (di_req_q_v) begin
                                di_req_q_v   <= 1'b0;
                                di_inv_pa    <= di_req_q_pa;
                                di_inv_rem   <= di_req_q_rem;
                                di_inv_all_r <= 1'b0;
                                di_inv_is_di <= 1'b1;
                                di_inv_pend  <= 1'b1;
                                st           <= L2_DI_INVAL;
                            end else begin
                                di_inv_pend  <= 1'b0;
                                di_inv_is_di <= 1'b0;
                                di_inv_all_r <= 1'b0;
                                st           <= L2_IDLE;
                            end
                        end else begin
                            di_inv_pa  <= di_inv_pa + 20'd1;
                            di_inv_rem <= di_inv_rem - 20'd1;
                        end
                    end
                end

                L2_RD_W1: begin
                    logic tag_hit_w1;
                    tag_hit_w1 = !burst_snoop_coll_32b &&
                                 (l2_tag_eff[14:11] == l2_epoch) &&
                                 (l2_tag_eff[10:4]  == req_addr_r[24:18]) &&
                                 (l2_tag_eff[3:0]   == 4'b1111);
                    if (!tag_hit_w1) begin
                        if (!pw_mi_active) begin
                            req_fill_r  <= 1'b1;
                        fill_v_mask <= 4'd0;
                        mi_req      <= 1'b1;
                        mi_we       <= 1'b0;
                        mi_burst    <= 1'b1; // 32-byte ARLEN=3 cache-line burst fill!
                        mi_size     <= req_size_r;
                            mi_addr     <= req_addr_r;
                            st          <= L2_MI_WAIT;
                        end
                    end else begin
                        u_en  <= 1'b1;
                        u_we  <= 9'd0;
                        u_idx <= {req_addr_r[17:5], 2'd1};
                        st    <= L2_RD_W2;
                    end
                end

                L2_RD_W2: begin
                    u_en  <= 1'b1;
                    u_we  <= 9'd0;
                    u_idx <= {req_addr_r[17:5], 2'd2};
                    st    <= L2_RD_CHK;
                end

                L2_RD_CHK: begin
                    if (burst_l2_beat_ok) begin
                        if (req_addr_r[4:3] == 2'd0)
                            burst_ret_word <= unpack_be(req_addr_r[2:0], req_size_r, u_rdata[63:0]);
                        u_en  <= 1'b1;
                        u_we  <= 9'd0;
                        u_idx <= {req_addr_r[17:5], 2'd3};
                        st    <= L2_BURST_B1;
                    end else if (!pw_mi_active) begin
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

                L2_BURST_B1: begin
                    if (burst_l2_beat_ok) begin
                        if (req_addr_r[4:3] == 2'd1)
                            burst_ret_word <= unpack_be(req_addr_r[2:0], req_size_r, u_rdata[63:0]);
                        st <= L2_BURST_B2;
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

                L2_BURST_B2: begin
                    if (burst_l2_beat_ok) begin
                        if (req_addr_r[4:3] == 2'd2)
                            burst_ret_word <= unpack_be(req_addr_r[2:0], req_size_r, u_rdata[63:0]);
                        st <= L2_BURST_B3;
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

                L2_BURST_B3: begin
                    if (burst_l2_beat_ok) begin
                        cpu_rdata <= (req_addr_r[4:3] == 2'd3)
                                     ? unpack_be(req_addr_r[2:0], req_size_r, u_rdata[63:0])
                                     : burst_ret_word;
                        st        <= L2_BURST_DONE;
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

                L2_BURST_DONE: begin
                    cpu_ready <= 1'b1;
                    st        <= L2_IDLE;
                end

                L2_MI_WAIT: begin
                    // Stream all 4 x 64-bit beats into L2 URAM + live to L1 I$/D$ via ic_burst_*
                    if (mi_burst_valid && req_fill_r && !mi_fill_cancel_now) begin
                        u_en        <= 1'b1;
                        u_we        <= 9'b1_1111_1111;
                        u_idx       <= {req_addr_r[17:5], mi_burst_idx};
                        u_wdata     <= {1'b1, req_addr_r[24:18], mi_rdata64};
                        fill_v_mask <= fill_v_mask | (4'd1 << mi_burst_idx);
                    end
                    if (mi_ready) begin
                        mi_req    <= 1'b0;
                        mi_burst  <= 1'b0;
                        cpu_rdata <= mi_rdata;
                        if (req_fill_r) begin
                            st        <= L2_BURST_DONE;
                        end else begin
                            cpu_ready <= 1'b1;
                            st        <= L2_IDLE;
                        end
                    end
                end

                default: st <= L2_IDLE;
            endcase

            case ({pw_push, pw_pop})
                2'b10:   pw_cnt <= pw_cnt + 5'd1;
                2'b01:   pw_cnt <= pw_cnt - 5'd1;
                default: ;
            endcase
        end
    end

endmodule
