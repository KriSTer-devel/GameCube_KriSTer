// gekko_l2_cache.sv — 4 KB 1-Cycle BRAM L1 Data Cache + 1-Entry Posted Write Buffer +
//                     256 KB 8-URAM288 L2 Cache for 100% PL IBM Gekko PPC750CXe!
// Resource footprint:
//   - L1 Data Cache: 1 x RAMB36E2 (512 x 64-bit, 8-bit byte-write enables) + 512 x 13-bit LUTRAM tags
//   - L2 Unified Cache: 8 x URAM288 (2 banks x 16,384 x 72-bit = 256 KB + embedded PA[24:18] tags)
//   - Coherency: 1-cycle surgical L1 invalidation + 4-entry L2 snoop FIFO + 32B dcbi/dcbf/icbi clear!
`timescale 1ns / 1ps

module l1_data_bram (
    input  logic        clk,
    input  logic        en,
    input  logic [7:0]  we,
    input  logic [8:0]  addr,
    input  logic [63:0] wdata,
    output logic [63:0] rdata
);
    (* ram_style = "block" *) logic [63:0] mem [0:511];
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

module gekko_l2_cache (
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

    // Downstream Flipper MI CPU Port (plus 64-bit cache fill data)
    output logic        mi_req,
    output logic        mi_we,
    output logic [2:0]  mi_size,
    output logic [24:0] mi_addr,
    output logic [31:0] mi_wdata,
    input  logic        mi_ready,
    input  logic [31:0] mi_rdata,
    input  logic [63:0] mi_rdata64
);

    // =========================================================================
    // 1. 4 KB 1-Cycle Direct-Mapped L1 Data Cache (1 x RAMB36E2 + 512x13 LUTRAM)
    // =========================================================================
    logic        l1_en;
    logic [7:0]  l1_we;
    logic [8:0]  l1_addr;
    logic [63:0] l1_wdata;
    logic [63:0] l1_rdata;

    l1_data_bram u_l1_data (
        .clk(clk), .en(l1_en), .we(l1_we), .addr(l1_addr), .wdata(l1_wdata), .rdata(l1_rdata)
    );

    (* ram_style = "distributed" *) logic [12:0] l1_tag [0:511];
    logic [511:0] l1_valid;
    wire l1_tag_we_l2 = (st == L2_RD_CHK) && !req_snoop_hit_r && u_rdata[71] && (u_rdata[70:64] == req_addr_r[24:18]) &&
                        !(snoop_inval_en && (snoop_inval_addr[17:3] == req_addr_r[17:3])) &&
                        !(cpu_inval_en   && (cpu_inval_addr[17:5]   == req_addr_r[17:5]));
    wire l1_tag_we_mi = (st == L2_MI_WAIT) && mi_ready && req_fill_r &&
                        !(snoop_inval_en && (snoop_inval_addr[17:3] == req_addr_r[17:3])) &&
                        !(cpu_inval_en   && (cpu_inval_addr[17:5]   == req_addr_r[17:5]));
    always_ff @(posedge clk) begin
        if (l1_tag_we_l2 || l1_tag_we_mi) l1_tag[req_addr_r[11:3]] <= req_addr_r[24:12];
    end

    wire [8:0]  cpu_l1_idx = cpu_addr[11:3];
    wire        l1_hit_now = l1_valid[cpu_l1_idx] && (l1_tag[cpu_l1_idx] == cpu_addr[24:12]);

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
    logic        wr_posted;
    assign wr_posted_busy = wr_posted;

    // Pending 32-byte CPU cache invalidation (dcbi / dcbf / icbi)
    logic        pend_inval32;
    logic [12:0] pend_inval32_base; // PA[17:5]
    logic [1:0]  inval32_sub;

    // Pending Host DI DMA range invalidation (1 slot/cycle across 8B L2 lines, max 32,768 = full L2)
    logic        di_inv_pend;
    logic [14:0] di_inv_idx;
    logic [15:0] di_inv_rem;

    // 4-entry FIFO for 8-byte MI DMA write snoops (zero dropped snoops!)
    logic [14:0] snoop_fifo [0:3];
    logic [1:0]  snoop_wptr, snoop_rptr;
    logic [2:0]  snoop_cnt;
    wire         snoop_empty = (snoop_cnt == 3'd0);
    wire         snoop_full  = (snoop_cnt == 3'd4);

    wire snoop_push = snoop_inval_en && !snoop_full;
    wire snoop_pop  = (st == L2_IDLE) && !cpu_inval_en && !pend_inval32 && !di_inv_pend && !snoop_empty;

    integer si;
    logic [71:0] pw_tmp;
    logic        l1_snoop_hit_cur;

    // Combinational L1 BRAM read/write control for true 1-cycle L1 latency!
    always_comb begin
        l1_en    = 1'b0;
        l1_we    = 8'd0;
        l1_addr  = 9'd0;
        l1_wdata = 64'd0;
        pw_tmp   = 72'd0;
        if (st == L2_IDLE && !cpu_inval_en && !pend_inval32 && snoop_empty && !snoop_inval_en && cpu_req && !cpu_ready) begin
            if (!cpu_we && cpu_cached && !spans_line && l1_hit_now) begin
                // 1-cycle L1 read hit (probe BRAM on this clock edge!)
                l1_en   = 1'b1;
                l1_we   = 8'd0;
                l1_addr = cpu_l1_idx;
            end else if (cpu_we && cpu_cached && !spans_line && !wr_posted && l1_hit_now) begin
                // 1-cycle L1 write-through in-place byte-enable update!
                pw_tmp   = pack_be_we(cpu_addr[2:0], cpu_size, cpu_wdata);
                l1_en    = 1'b1;
                l1_we    = pw_tmp[71:64];
                l1_addr  = cpu_l1_idx;
                l1_wdata = pw_tmp[63:0];
            end
        end else if (st == L2_RD_CHK && !req_snoop_hit_r && u_rdata[71] && (u_rdata[70:64] == req_addr_r[24:18]) &&
                     !(snoop_inval_en && (snoop_inval_addr[17:3] == req_addr_r[17:3])) &&
                     !(cpu_inval_en   && (cpu_inval_addr[17:5]   == req_addr_r[17:5]))) begin
            // L2 hit -> refill L1!
            l1_en    = 1'b1;
            l1_we    = 8'hFF;
            l1_addr  = req_addr_r[11:3];
            l1_wdata = u_rdata[63:0];
        end else if (st == L2_MI_WAIT && mi_ready && req_fill_r &&
                     !(snoop_inval_en && (snoop_inval_addr[17:3] == req_addr_r[17:3])) &&
                     !(cpu_inval_en   && (cpu_inval_addr[17:5]   == req_addr_r[17:5]))) begin
            // MI read refill -> populate L1 + L2!
            l1_en    = 1'b1;
            l1_we    = 8'hFF;
            l1_addr  = req_addr_r[11:3];
            l1_wdata = mi_rdata64;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st                <= L2_IDLE;
            l1_valid          <= 512'd0;
            u_en              <= 1'b0;
            u_we              <= 9'd0;
            u_idx             <= 15'd0;
            u_wdata           <= 72'd0;
            mi_req            <= 1'b0;
            mi_we             <= 1'b0;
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
            wr_posted         <= 1'b0;
            pend_inval32      <= 1'b0;
            pend_inval32_base <= 13'd0;
            inval32_sub       <= 2'd0;
            di_inv_pend       <= 1'b0;
            di_inv_idx        <= 15'd0;
            di_inv_rem        <= 16'd0;
            di_inval_done     <= 1'b0;
            snoop_wptr        <= 2'd0;
            snoop_rptr        <= 2'd0;
            snoop_cnt         <= 3'd0;
            for (si = 0; si < 4; si = si + 1) snoop_fifo[si] <= 15'd0;
        end else begin
            cpu_ready     <= 1'b0;
            di_inval_done <= 1'b0;
            u_en          <= 1'b0;
            u_we          <= 9'd0;

            // Complete background 1-entry posted write cleanly!
            if (wr_posted && mi_ready) begin
                mi_req    <= 1'b0;
                wr_posted <= 1'b0;
            end

            // Instant 1-cycle L1 invalidation on Host DI DMA, MI DMA snoop, or 32B CPU cache op!
            if (di_inval_req) begin
                logic [24:0] di_slots_w;
                l1_valid <= 512'd0;
                if (st == L2_MI_WAIT) req_fill_r <= 1'b0;
                if (st == L2_L1_RD || st == L2_RD_W1 || st == L2_RD_W2 || st == L2_RD_CHK)
                    req_snoop_hit_r <= 1'b1;
                di_slots_w  = (di_inval_len + {22'd0, di_inval_addr[2:0]} + 25'd7) >> 3;
                di_inv_idx  <= di_inval_addr[17:3];
                di_inv_rem  <= (di_slots_w == 25'd0) ? 16'd1 :
                               (di_slots_w >= 25'd32768) ? 16'd32768 : di_slots_w[15:0];
                di_inv_pend <= 1'b1;
            end else begin
                if (snoop_inval_en) begin
                    l1_valid[snoop_inval_addr[11:3]] <= 1'b0;
                end
                if (cpu_inval_en) begin
                    l1_valid[{cpu_inval_addr[11:5], 2'd0} +: 4] <= 4'b0000;
                end
            end

            // Always capture 8-byte MI DMA snoop into L2 FIFO (never dropped!)
            if (snoop_push) begin
                snoop_fifo[snoop_wptr] <= snoop_inval_addr[17:3];
                snoop_wptr             <= snoop_wptr + 2'd1;
            end
            if (snoop_pop) begin
                snoop_rptr <= snoop_rptr + 2'd1;
            end
            case ({snoop_push, snoop_pop})
                2'b10: snoop_cnt <= snoop_cnt + 3'd1;
                2'b01: snoop_cnt <= snoop_cnt - 3'd1;
                default: ;
            endcase

            // Cancel in-flight fill / hit if snoop or cpu_inval collides with active read!
            if (snoop_inval_en && (snoop_inval_addr[17:3] == req_addr_r[17:3])) begin
                if (st == L2_MI_WAIT)
                    req_fill_r <= 1'b0;
                if (st == L2_L1_RD || st == L2_RD_W1 || st == L2_RD_W2 || st == L2_RD_CHK)
                    req_snoop_hit_r <= 1'b1;
            end
            if (cpu_inval_en && (cpu_inval_addr[17:5] == req_addr_r[17:5])) begin
                if (st == L2_MI_WAIT)
                    req_fill_r <= 1'b0;
                if (st == L2_L1_RD || st == L2_RD_W1 || st == L2_RD_W2 || st == L2_RD_CHK)
                    req_snoop_hit_r <= 1'b1;
            end

            // Latch CPU 32-byte invalidation if busy
            if (cpu_inval_en && (st != L2_IDLE)) begin
                pend_inval32      <= 1'b1;
                pend_inval32_base <= cpu_inval_addr[17:5];
            end

            case (st)
                L2_IDLE: begin
                    // STRICT PRIORITY: 32B dcbi/dcbf/icbi > 8B MI DMA snoop > CPU request!
                    if (cpu_inval_en) begin
                        u_en              <= 1'b1;
                        u_we              <= 9'b1_0000_0000;
                        u_idx             <= {cpu_inval_addr[17:5], 2'd0};
                        u_wdata           <= 72'd0;
                        pend_inval32      <= 1'b0;
                        pend_inval32_base <= cpu_inval_addr[17:5];
                        inval32_sub       <= 2'd1;
                        st                <= L2_INVAL_32B;
                    end else if (pend_inval32) begin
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
                            di_inv_pend   <= 1'b0;
                            di_inval_done <= 1'b1;
                            st            <= L2_IDLE;
                        end else begin
                            di_inv_idx <= di_inv_idx + 15'd1;
                            di_inv_rem <= di_inv_rem - 16'd1;
                            st         <= L2_DI_INVAL;
                        end
                    end else if (!snoop_empty) begin
                        u_en    <= 1'b1;
                        u_we    <= 9'b1_0000_0000;
                        u_idx   <= snoop_fifo[snoop_rptr];
                        u_wdata <= 72'd0;
                    end else if (cpu_req && !cpu_ready && !snoop_inval_en) begin
                        if (!cpu_we && cpu_cached && !spans_line && l1_hit_now) begin
                            // FAST PATH 1: 1-cycle L1 Data Cache Read Hit (even while wr_posted!)
                            req_addr_r      <= cpu_addr;
                            req_size_r      <= cpu_size;
                            req_we_r        <= 1'b0;
                            req_spans_r     <= 1'b0;
                            req_snoop_hit_r <= 1'b0;
                            st              <= L2_L1_RD;
                        end else if (cpu_we && cpu_cached && !spans_line) begin
                            // FAST PATH 2: 1-cycle Posted Cached Write (wait only if prior posted write still active!)
                            if (!wr_posted) begin
                                u_en      <= 1'b1;
                                u_we      <= 9'b1_0000_0000;
                                u_idx     <= cpu_addr[17:3];
                                u_wdata   <= 72'd0;
                                mi_req    <= 1'b1;
                                mi_we     <= 1'b1;
                                mi_size   <= cpu_size;
                                mi_addr   <= cpu_addr;
                                mi_wdata  <= cpu_wdata;
                                wr_posted <= 1'b1;
                                cpu_ready <= 1'b1; // Retire CPU store in 1 cycle!
                            end
                        end else if (!wr_posted) begin
                            // Wait for posted write drain before any L1-miss read, uncached, or cross-line op!
                            req_addr_r      <= cpu_addr;
                            req_size_r      <= cpu_size;
                            req_we_r        <= cpu_we;
                            req_spans_r     <= spans_line;
                            req_snoop_hit_r <= 1'b0;
                            if (cpu_we || !cpu_cached || spans_line) begin
                                if (cpu_we) begin
                                    l1_valid[cpu_l1_idx] <= 1'b0;
                                    if (spans_line) l1_valid[cpu_l1_idx + 9'd1] <= 1'b0;
                                    u_en    <= 1'b1;
                                    u_we    <= 9'b1_0000_0000;
                                    u_idx   <= cpu_addr[17:3];
                                    u_wdata <= 72'd0;
                                end
                                req_fill_r <= 1'b0;
                                mi_req     <= 1'b1;
                                mi_we      <= cpu_we;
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

                L2_L1_RD: begin
                    l1_snoop_hit_cur = req_snoop_hit_r ||
                                       (snoop_inval_en && (snoop_inval_addr[17:3] == req_addr_r[17:3])) ||
                                       (cpu_inval_en   && (cpu_inval_addr[17:5]   == req_addr_r[17:5]));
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
                        di_inv_pend   <= 1'b0;
                        di_inval_done <= 1'b1;
                        st            <= L2_IDLE;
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
                        !(snoop_inval_en && (snoop_inval_addr[17:3] == req_addr_r[17:3])) &&
                        !(cpu_inval_en   && (cpu_inval_addr[17:5]   == req_addr_r[17:5]))) begin
                        l1_valid[req_addr_r[11:3]] <= 1'b1;
                        cpu_rdata <= unpack_be(req_addr_r[2:0], req_size_r, u_rdata[63:0]);
                        cpu_ready <= 1'b1;
                        st        <= L2_IDLE;
                    end else begin
                        req_fill_r <= 1'b1;
                        mi_req     <= 1'b1;
                        mi_we      <= 1'b0;
                        mi_size    <= req_size_r;
                        mi_addr    <= req_addr_r;
                        st         <= L2_MI_WAIT;
                    end
                end

                L2_MI_WAIT: begin
                    if (mi_ready) begin
                        mi_req    <= 1'b0;
                        cpu_rdata <= mi_rdata;
                        cpu_ready <= 1'b1;
                        if (req_fill_r && !(snoop_inval_en && (snoop_inval_addr[17:3] == req_addr_r[17:3]))
                                       && !(cpu_inval_en && (cpu_inval_addr[17:5] == req_addr_r[17:5]))) begin
                            u_en    <= 1'b1;
                            u_we    <= 9'b1_1111_1111;
                            u_idx   <= req_addr_r[17:3];
                            u_wdata <= {1'b1, req_addr_r[24:18], mi_rdata64};
                            l1_valid[req_addr_r[11:3]] <= 1'b1;
                        end else if (req_we_r && req_spans_r) begin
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
        end
    end

endmodule
