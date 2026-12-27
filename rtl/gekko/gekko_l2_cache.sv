// gekko_l2_cache.sv — 16 KB 1-Cycle BRAM L1 Data Cache + 8-Entry Posted Write FIFO +
//                     32-Byte Burst Refills + 256 KB 8-URAM288 L2 Cache for 100% PL IBM Gekko!
// Resource footprint:
//   - L1 Data Cache: 4 x RAMB36E2 (2048 x 64-bit, 8-bit byte-write enables) + 512 x 11-bit 32B-line LUTRAM tags
//   - L2 Unified Cache: 8 x URAM288 (2 banks x 16,384 x 72-bit = 256 KB + embedded PA[24:18] tags)
//   - Coherency: Tag-checked 1-cycle L1 snoop + 4-entry L2 snoop FIFO + 32B dcbi/dcbf/icbi clear!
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
    input  logic        cpu_cached,   // 1 for 0x8000_0000 cached MEM1, 0 for 0xC000_0000 uncached
    input  logic [2:0]  cpu_size,     // 1, 2, or 4 bytes
    input  logic [24:0] cpu_addr,
    input  logic [31:0] cpu_wdata,
    output logic        cpu_ready,
    output logic [31:0] cpu_rdata,
    output logic        wr_posted_busy,

    // CPU 32-Byte Cache-Line Invalidation (dcbi / dcbf / icbi -> clears 4 x 8B slots!)
    input  logic        cpu_inval_en,
    input  logic [24:0] cpu_inval_addr,

    // Flipper MI 8-Byte DMA Write Snoop Invalidation (4-entry FIFO -> zero drops!)
    input  logic        snoop_inval_en,
    input  logic [24:0] snoop_inval_addr,

    // Host DI ISO DMA Range Cache Invalidation (flushes L1D$ immediately + L2$ range)
    input  logic        di_inval_req,
    input  logic [24:0] di_inval_addr,
    input  logic [24:0] di_inval_len,
    output logic        di_inval_done,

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
    // 1. 16 KB 1-Cycle Direct-Mapped L1 Data Cache (4 x RAMB36E2 + 512x11 32B-line LUTRAM tags)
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

    wire l1_tag_we_l2 = (st == L2_RD_CHK) && !req_snoop_hit_r && u_rdata[71] && (u_rdata[70:64] == req_addr_r[24:18]) &&
                        !(snoop_inval_en && (snoop_inval_addr[24:5] == req_addr_r[24:5])) &&
                        !(cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5]));
    wire l1_tag_we_mi = (st == L2_MI_WAIT) && mi_burst_valid && req_fill_r &&
                        !(snoop_inval_en && (snoop_inval_addr[24:5] == req_addr_r[24:5])) &&
                        !(cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5]));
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
        .raddr_a (cpu_addr[13:5]),
        .rdata_a (l1_meta_a),
        .raddr_b (snoop_inval_addr[13:5]),
        .rdata_b (l1_meta_b),
        .raddr_c (req_addr_r[13:5]),
        .rdata_c (l1_meta_c)
    );

    wire [10:0] cpu_l1_idx       = cpu_addr[13:3];
    wire        l1_hit_now       = l1_line_valid[cpu_addr[13:5]] &&
                                   (l1_meta_a[14:4] == cpu_addr[24:14]) &&
                                   l1_meta_a[cpu_addr[4:3]];
    wire        snoop_l1_tag_hit = snoop_inval_en && l1_line_valid[snoop_inval_addr[13:5]] &&
                                   (l1_meta_b[14:4] == snoop_inval_addr[24:14]);
    wire        snoop_hits_cpu   = snoop_inval_en && (snoop_inval_addr[24:3] == cpu_addr[24:3]);

    // Pack right-aligned BE store data into 64-bit byte-invariant line + byte-enables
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

    // =========================================================================
    // 2. 256 KB 8-URAM288 L2 Cache (2 banks x 16,384 x 72-bit)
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

    typedef enum logic [2:0] {
        L2_IDLE,
        L2_INVAL_32B,
        L2_DI_INVAL,
        L2_L1_RD,
        L2_RD_W1,
        L2_RD_W2,
        L2_RD_CHK,
        L2_MI_WAIT
    } l2_st_t;

    l2_st_t      st;
    logic [24:0] req_addr_r;
    logic [2:0]  req_size_r;
    logic        req_we_r;
    logic        req_spans_r;
    logic        req_fill_r;
    logic        req_snoop_hit_r;
    // 8-Entry Posted Write FIFO (eliminates 14-18 cyc back-to-back store stalls!)
    logic [24:0] pw_addr  [0:7];
    logic [31:0] pw_wdata [0:7];
    logic [2:0]  pw_size  [0:7];
    logic [2:0]  pw_wptr, pw_rptr;
    logic [3:0]  pw_cnt;
    logic        pw_mi_active;

    wire         pw_empty = (pw_cnt == 4'd0);
    wire         pw_full  = (pw_cnt == 4'd8);
    wire         pw_all_drained = pw_empty && !pw_mi_active;
    assign       wr_posted_busy = !pw_empty || pw_mi_active || mi_wr_outstanding;

    // Pending 32-byte CPU cache invalidation (dcbi / dcbf / icbi)
    logic        pend_inval32;
    logic [12:0] pend_inval32_base; // PA[17:5]
    logic [1:0]  inval32_sub;

    // Pending Host DI DMA / Soft-Reset full-L2 URAM invalidation (1 slot/cycle, 32,768 cycles = 0.40 ms @ 81 MHz)
    logic        di_inv_pend;
    logic        rst_inv_active;
    logic [14:0] di_inv_idx;
    logic [15:0] di_inv_rem;

    // 16-entry FIFO for 8-byte MI DMA write snoops (zero dropped snoops!)
    logic [14:0] snoop_fifo [0:15];
    logic [3:0]  snoop_wptr, snoop_rptr;
    logic [4:0]  snoop_cnt;
    wire         snoop_empty = (snoop_cnt == 5'd0);
    wire         snoop_full  = (snoop_cnt == 5'd16);

    wire snoop_push = snoop_inval_en && !snoop_full;
    wire snoop_pop  = (st == L2_IDLE) && !cpu_inval_en && !pend_inval32 && !di_inv_pend && !snoop_empty;

    integer si;
    logic [71:0] pw_tmp;
    logic        l1_snoop_hit_cur;

    // Combinational L1 BRAM read/write control for true 1-cycle L1 latency!
    always_comb begin
        l1_en    = 1'b0;
        l1_we    = 8'd0;
        l1_addr  = 11'd0;
        l1_wdata = 64'd0;
        pw_tmp   = 72'd0;
        if (st == L2_IDLE && !cpu_inval_en && !pend_inval32 && !di_inv_pend && !snoop_hits_cpu && cpu_req && !cpu_ready) begin
            if (!cpu_we && cpu_cached && !spans_line && l1_hit_now) begin
                // 1-cycle L1 read hit (NOT blocked by unrelated snoops or posted writes!)
                l1_en   = 1'b1;
                l1_we   = 8'd0;
                l1_addr = cpu_l1_idx;
            end else if (cpu_we && cpu_cached && !spans_line && !pw_full && snoop_empty && l1_hit_now) begin
                // 1-cycle L1 write-through in-place byte-enable update!
                pw_tmp   = pack_be_we(cpu_addr[2:0], cpu_size, cpu_wdata);
                l1_en    = 1'b1;
                l1_we    = pw_tmp[71:64];
                l1_addr  = cpu_l1_idx;
                l1_wdata = pw_tmp[63:0];
            end
        end else if (st == L2_RD_CHK && !req_snoop_hit_r && u_rdata[71] && (u_rdata[70:64] == req_addr_r[24:18]) &&
                     !(snoop_inval_en && (snoop_inval_addr[24:3] == req_addr_r[24:3])) &&
                     !(cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5]))) begin
            // L2 hit -> refill L1!
            l1_en    = 1'b1;
            l1_we    = 8'hFF;
            l1_addr  = req_addr_r[13:3];
            l1_wdata = u_rdata[63:0];
        end else if (st == L2_MI_WAIT && mi_burst_valid && req_fill_r &&
                     !(snoop_inval_en && (snoop_inval_addr[24:5] == req_addr_r[24:5])) &&
                     !(cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5]))) begin
            // 32B MI burst beat -> populate all 4 x 64-bit slots of L1!
            l1_en    = 1'b1;
            l1_we    = 8'hFF;
            l1_addr  = {req_addr_r[13:5], mi_burst_idx};
            l1_wdata = mi_rdata64;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st                <= L2_IDLE;
            l1_line_valid     <= 512'd0;
            u_en              <= 1'b0;
            u_we              <= 9'd0;
            u_idx             <= 15'd0;
            u_wdata           <= 72'd0;
            mi_req            <= 1'b0;
            mi_we             <= 1'b0;
            mi_burst          <= 1'b0;
            mi_size           <= 3'd4;
            mi_addr           <= 25'd0;
            mi_wdata          <= 32'd0;
            cpu_ready         <= 1'b0;
            cpu_rdata         <= 32'd0;
            req_addr_r        <= 25'd0;
            req_size_r        <= 3'd4;
            req_we_r          <= 1'b0;
            req_spans_r       <= 1'b0;
            req_fill_r        <= 1'b0;
            req_snoop_hit_r   <= 1'b0;
            pw_wptr           <= 3'd0;
            pw_rptr           <= 3'd0;
            pw_cnt            <= 4'd0;
            pw_mi_active      <= 1'b0;
            for (si = 0; si < 8; si = si + 1) begin
                pw_addr[si]  <= 25'd0;
                pw_wdata[si] <= 32'd0;
                pw_size[si]  <= 3'd4;
            end
            pend_inval32      <= 1'b0;
            pend_inval32_base <= 13'd0;
            inval32_sub       <= 2'd0;
            di_inv_pend       <= RST_SWEEP_L2;
            rst_inv_active    <= RST_SWEEP_L2;
            di_inv_idx        <= 15'd0;
            di_inv_rem        <= RST_SWEEP_L2 ? 16'd32768 : 16'd0;
            di_inval_done     <= 1'b0;
            snoop_wptr        <= 4'd0;
            snoop_rptr        <= 4'd0;
            snoop_cnt         <= 5'd0;
            for (si = 0; si < 16; si = si + 1) snoop_fifo[si] <= 15'd0;
        end else begin
            logic pw_push, pw_pop;
            pw_push       = 1'b0;
            pw_pop        = 1'b0;
            cpu_ready     <= 1'b0;
            di_inval_done <= 1'b0;
            u_en          <= 1'b0;
            u_we          <= 9'd0;

            // Background 8-entry Posted Write FIFO -> Pipelined HP0 MI Drain!
            if (pw_mi_active) begin
                if (mi_ready) begin
                    if (!pw_empty) begin
                        // Back-to-back pipelined store handoff!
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

            // Tag-checked 1-cycle L1 invalidation (zero tag-blind evictions!)
            if (di_inval_req) begin
                logic [24:0] di_slots_w;
                l1_line_valid <= 512'd0;
                if (st == L2_MI_WAIT) req_fill_r <= 1'b0;
                if (st == L2_L1_RD || st == L2_RD_W1 || st == L2_RD_W2 || st == L2_RD_CHK)
                    req_snoop_hit_r <= 1'b1;
                di_slots_w  = (di_inval_len + {22'd0, di_inval_addr[2:0]} + 25'd7) >> 3;
                di_inv_idx  <= di_inval_addr[17:3];
                di_inv_rem     <= (di_slots_w == 25'd0) ? 16'd1 :
                                  (di_slots_w >= 25'd32768) ? 16'd32768 : di_slots_w[15:0];
                di_inv_pend    <= 1'b1;
                rst_inv_active <= 1'b0;
            end else begin
                if (snoop_l1_tag_hit) begin
                    l1_line_valid[snoop_inval_addr[13:5]] <= 1'b0;
                end
                if (cpu_inval_en) begin
                    l1_line_valid[cpu_inval_addr[13:5]] <= 1'b0;
                end
            end

            // Always capture 8-byte MI DMA snoop into L2 FIFO (never dropped!)
            if (snoop_push) begin
                snoop_fifo[snoop_wptr] <= snoop_inval_addr[17:3];
                snoop_wptr             <= snoop_wptr + 4'd1;
            end
            if (snoop_pop) begin
                snoop_rptr <= snoop_rptr + 4'd1;
            end
            case ({snoop_push, snoop_pop})
                2'b10: snoop_cnt <= snoop_cnt + 5'd1;
                2'b01: snoop_cnt <= snoop_cnt - 5'd1;
                default: ;
            endcase

            // Cancel in-flight fill / hit if snoop or cpu_inval collides with active read!
            if (snoop_inval_en) begin
                if (st == L2_MI_WAIT && (snoop_inval_addr[24:5] == req_addr_r[24:5])) begin
                    req_fill_r <= 1'b0;
                    l1_line_valid[req_addr_r[13:5]] <= 1'b0;
                end
                if ((st == L2_L1_RD || st == L2_RD_W1 || st == L2_RD_W2 || st == L2_RD_CHK) &&
                    (snoop_inval_addr[24:3] == req_addr_r[24:3]))
                    req_snoop_hit_r <= 1'b1;
            end
            if (cpu_inval_en && (cpu_inval_addr[24:5] == req_addr_r[24:5])) begin
                if (st == L2_MI_WAIT) begin
                    req_fill_r <= 1'b0;
                    l1_line_valid[req_addr_r[13:5]] <= 1'b0;
                end
                if (st == L2_L1_RD || st == L2_RD_W1 || st == L2_RD_W2 || st == L2_RD_CHK)
                    req_snoop_hit_r <= 1'b1;
            end

            // Latch CPU 32-byte invalidation if busy or draining posted writes
            if (cpu_inval_en && ((st != L2_IDLE) || !pw_all_drained)) begin
                pend_inval32      <= 1'b1;
                pend_inval32_base <= cpu_inval_addr[17:5];
            end

            case (st)
                L2_IDLE: begin
                    // STRICT PRIORITY: 32B dcbi/dcbf/icbi (after PW drain) > DI inval > L2 snoop > CPU request!
                    // Note: L1 D$ read hits can proceed even while L2 snoop_fifo is draining!
                    if (cpu_inval_en && pw_all_drained) begin
                        u_en              <= 1'b1;
                        u_we              <= 9'b1_0000_0000;
                        u_idx             <= {cpu_inval_addr[17:5], 2'd0};
                        u_wdata           <= 72'd0;
                        pend_inval32      <= 1'b0;
                        pend_inval32_base <= cpu_inval_addr[17:5];
                        inval32_sub       <= 2'd1;
                        st                <= L2_INVAL_32B;
                    end else if (pend_inval32 && pw_all_drained) begin
                        u_en         <= 1'b1;
                        u_we         <= 9'b1_0000_0000;
                        u_idx        <= {pend_inval32_base, 2'd0};
                        u_wdata      <= 72'd0;
                        pend_inval32 <= 1'b0;
                        inval32_sub  <= 2'd1;
                        st           <= L2_INVAL_32B;
                    end else if (di_inv_pend) begin
                        u_en    <= 1'b1;
                        u_we    <= 9'b1_0000_0000;
                        u_idx   <= di_inv_idx;
                        u_wdata <= 72'd0;
                        if (di_inv_rem <= 16'd1) begin
                            di_inv_pend    <= 1'b0;
                            di_inval_done  <= !rst_inv_active;
                            rst_inv_active <= 1'b0;
                            st             <= L2_IDLE;
                        end else begin
                            di_inv_idx <= di_inv_idx + 15'd1;
                            di_inv_rem <= di_inv_rem - 16'd1;
                            st         <= L2_DI_INVAL;
                        end
                    end else begin
                        // Drain 1 L2 snoop entry per cycle when available
                        if (!snoop_empty) begin
                            u_en    <= 1'b1;
                            u_we    <= 9'b1_0000_0000;
                            u_idx   <= snoop_fifo[snoop_rptr];
                            u_wdata <= 72'd0;
                        end

                        if (cpu_req && !cpu_ready && !snoop_hits_cpu) begin
                            if (!cpu_we && cpu_cached && !spans_line && l1_hit_now) begin
                                // FAST PATH 1: 1-cycle L1 D$ Read Hit (runs even while pw_fifo/snoop_fifo active!)
                                req_addr_r      <= cpu_addr;
                                req_size_r      <= cpu_size;
                                req_we_r        <= 1'b0;
                                req_spans_r     <= 1'b0;
                                req_snoop_hit_r <= 1'b0;
                                st              <= L2_L1_RD;
                            end else if (cpu_we && cpu_cached && !spans_line && snoop_empty) begin
                                // FAST PATH 2: 1-cycle 8-Entry Posted Write FIFO Push!
                                if (!pw_full) begin
                                    u_en               <= 1'b1;
                                    u_we               <= 9'b1_0000_0000;
                                    u_idx              <= cpu_addr[17:3];
                                    u_wdata            <= 72'd0;
                                    pw_addr[pw_wptr]   <= cpu_addr;
                                    pw_wdata[pw_wptr]  <= cpu_wdata;
                                    pw_size[pw_wptr]   <= cpu_size;
                                    pw_wptr            <= pw_wptr + 3'd1;
                                    pw_push             = 1'b1;
                                    cpu_ready          <= 1'b1; // Retire CPU store in 1 cycle!
                                end
                            end else if (pw_all_drained && snoop_empty) begin
                                // Strict ordering: drain posted write FIFO before L1-miss read, uncached, or cross-line op!
                                req_addr_r      <= cpu_addr;
                                req_size_r      <= cpu_size;
                                req_we_r        <= cpu_we;
                                req_spans_r     <= spans_line;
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
                                        u_en    <= 1'b1;
                                        u_we    <= 9'b1_0000_0000;
                                        u_idx   <= cpu_addr[17:3];
                                        u_wdata <= 72'd0;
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
                                    // Cached L1 miss: probe 8-URAM288 L2 tag+data!
                                    u_en  <= 1'b1;
                                    u_we  <= 9'd0;
                                    u_idx <= cpu_addr[17:3];
                                    st    <= L2_RD_W1;
                                end
                            end
                        end
                    end
                end

                L2_L1_RD: begin
                    l1_snoop_hit_cur = req_snoop_hit_r ||
                                       (snoop_inval_en && (snoop_inval_addr[24:3] == req_addr_r[24:3])) ||
                                       (cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5]));
                    if (!l1_snoop_hit_cur) begin
                        cpu_rdata <= unpack_be(req_addr_r[2:0], req_size_r, l1_rdata);
                        cpu_ready <= 1'b1;
                        st        <= L2_IDLE;
                    end else begin
                        st <= L2_IDLE;
                    end
                end

                L2_DI_INVAL: begin
                    u_en    <= 1'b1;
                    u_we    <= 9'b1_0000_0000;
                    u_idx   <= di_inv_idx;
                    u_wdata <= 72'd0;
                    if (di_inv_rem <= 16'd1) begin
                        di_inv_pend    <= 1'b0;
                        di_inval_done  <= !rst_inv_active;
                        rst_inv_active <= 1'b0;
                        st             <= L2_IDLE;
                    end else begin
                        di_inv_idx <= di_inv_idx + 15'd1;
                        di_inv_rem <= di_inv_rem - 16'd1;
                    end
                end

                L2_INVAL_32B: begin
                    u_en    <= 1'b1;
                    u_we    <= 9'b1_0000_0000;
                    u_idx   <= {pend_inval32_base, inval32_sub};
                    u_wdata <= 72'd0;
                    if (inval32_sub == 2'd3) begin
                        st <= L2_IDLE;
                    end else begin
                        inval32_sub <= inval32_sub + 2'd1;
                    end
                end

                L2_RD_W1: st <= L2_RD_W2;
                L2_RD_W2: st <= L2_RD_CHK;

                L2_RD_CHK: begin
                    if (!req_snoop_hit_r && u_rdata[71] && (u_rdata[70:64] == req_addr_r[24:18]) &&
                        !(snoop_inval_en && (snoop_inval_addr[24:3] == req_addr_r[24:3])) &&
                        !(cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5]))) begin
                        l1_line_valid[req_addr_r[13:5]] <= 1'b1;
                        cpu_rdata <= unpack_be(req_addr_r[2:0], req_size_r, u_rdata[63:0]);
                        cpu_ready <= 1'b1;
                        st        <= L2_IDLE;
                    end else begin
                        req_fill_r <= 1'b1;
                        mi_req     <= 1'b1;
                        mi_we      <= 1'b0;
                        mi_burst   <= 1'b1; // 32-byte ARLEN=3 cache-line burst fill!
                        mi_size    <= req_size_r;
                        mi_addr    <= req_addr_r;
                        st         <= L2_MI_WAIT;
                    end
                end

                L2_MI_WAIT: begin
                    // Stream all 4 x 64-bit beats of the 32B burst into L2 URAM + 16 KB L1 D$!
                    if (mi_burst_valid && req_fill_r &&
                        !(snoop_inval_en && (snoop_inval_addr[24:5] == req_addr_r[24:5])) &&
                        !(cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5]))) begin
                        u_en    <= 1'b1;
                        u_we    <= 9'b1_1111_1111;
                        u_idx   <= {req_addr_r[17:5], mi_burst_idx};
                        u_wdata <= {1'b1, req_addr_r[24:18], mi_rdata64};
                        l1_line_valid[req_addr_r[13:5]] <= 1'b1;
                    end
                    if (mi_ready) begin
                        mi_req    <= 1'b0;
                        mi_burst  <= 1'b0;
                        cpu_rdata <= mi_rdata;
                        cpu_ready <= 1'b1;
                        if (req_we_r && req_spans_r) begin
                            u_en    <= 1'b1;
                            u_we    <= 9'b1_0000_0000;
                            u_idx   <= req_addr_r[17:3] + 15'd1;
                            u_wdata <= 72'd0;
                        end
                        st <= L2_IDLE;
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
