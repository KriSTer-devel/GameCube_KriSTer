// flipper_gx_tex_l2.sv — 256 KB 2-Way Set-Associative GX Texture L2 Cache (8 x URAM288 + 1 x RAMB18E2)
// Instantiated STRICTLY when ENABLE_PL_GEKKO == 1'b0 (Hybrid PS-Gekko mode, reclaiming the 8 URAM288s
// freed by removing PL Gekko's CPU L2 cache; 56 EFB + 8 GX TEX-L2 = 64/64 KV260 URAM288s!).
// When ENABLE_PL_GEKKO == 1'b1, this module is not instantiated (0 LUTs / 0 URAMs / 0 latency).
//
// Architecture (162 MHz timing-clean):
//   - Data + Tag/Epoch storage: 8 x URAM288 (4 banks/way x 2 ways x 4,096 sets x 72 bits):
//       * 4 x 64-bit data beats = 256 bits (32-byte GC texture tile in native AXI beat layout)
//       * 4 x  8-bit upper parity bits = 32 bits/way holding {tag[7:0], epoch[23:0]}
//       * Matched-CE 2-stage URAM read (rd_stage0 -> OREG_A) -> 0 cascade, 162 MHz+ closure!
//   - Replacement metadata: 1 x RAMB18E2 (4,096 x 1-bit LRU, DO_REG=1 aligned to URAM OREG_A).
//   - Instant 1-cycle invalidate on bp_tex_inval (BP 0x66) via 24-bit generation epoch (1..16,777,215)
//     with automatic 4,096-cycle zero-scrub on reset and on 24-bit epoch wrap (zero aliasing!).
//   - 32-byte burst texture tile fetches (tex_dma_burst=1): 6-cycle hit latency (4x64b beats),
//     streaming miss forwarding + 1-cycle parallel 4-URAM fill.
//   - Single-word TLUT DMA reads (tex_dma_burst=0): clean pass-through with zero cache pollution.
`timescale 1ns / 1ps

// Single native 4,096 x 72-bit URAM288 block with matched-CE OREG_A absorption (cascade_height = 1)
module tex_l2_uram_bank (
    input  logic        clk,
    input  logic        en,
    input  logic        we,
    input  logic [11:0] addr,
    input  logic [71:0] wdata,
    output logic [71:0] rdata
);
    (* ram_style = "ultra", cascade_height = 1 *) logic [71:0] mem [0:4095];
    logic [71:0] rd_stage0;

    always_ff @(posedge clk) begin
        if (en) begin
            if (we) mem[addr] <= wdata;
            rd_stage0 <= mem[addr];
            rdata     <= rd_stage0;
        end
    end
endmodule

// 4,096 x 1-bit Synchronous LRU BRAM with DO_REG=1 (1 x RAMB18E2, aligned to URAM 2-cycle read)
module tex_l2_lru_bram (
    input  logic        clk,
    input  logic        we,
    input  logic [11:0] waddr,
    input  logic        wdata,
    input  logic        ren,
    input  logic [11:0] raddr,
    input  logic        oreg_ce,
    output logic        rdata
);
    (* ram_style = "block" *) logic mem [0:4095];
    logic rd_s0;

    initial begin
        for (int k = 0; k < 4096; k = k + 1) mem[k] = 1'b0;
    end

    always_ff @(posedge clk) begin
        if (we)      mem[waddr] <= wdata;
        if (ren)     rd_s0      <= mem[raddr];
        if (oreg_ce) rdata      <= rd_s0;
    end
endmodule

module flipper_gx_tex_l2 (
    input  logic        clk,
    input  logic        rst_n,

    // Instant 1-cycle texture cache invalidation pulse (BP 0x66, identical to flipper_gx_tex L1)
    input  logic        bp_tex_inval,

    // Upstream: flipper_gx_tex DMA read port (32B burst tiles + 32-bit TLUT pass-through)
    input  logic        tex_dma_req,
    input  logic        tex_dma_burst,
    input  logic [24:0] tex_dma_addr,
    output logic        tex_dma_ready,
    output logic [31:0] tex_dma_rdata,
    output logic [63:0] tex_dma_rdata64,
    output logic        tex_dma_burst_valid,
    output logic [1:0]  tex_dma_burst_idx,

    // Downstream: gx_rd arbiter -> flipper_mi Master 2 (HP2)
    output logic        mem_dma_req,
    output logic        mem_dma_burst,
    output logic [24:0] mem_dma_addr,
    input  logic        mem_dma_ready,
    input  logic [31:0] mem_dma_rdata,
    input  logic [63:0] mem_dma_rdata64,
    input  logic        mem_dma_burst_valid,
    input  logic [1:0]  mem_dma_burst_idx,

    // Debug counters (32-bit)
    output logic [31:0] dbg_tex_l2_hits,
    output logic [31:0] dbg_tex_l2_misses
);

    typedef enum logic [2:0] {
        ST_IDLE       = 3'd0,
        ST_LOOKUP_1   = 3'd1,
        ST_LOOKUP_CHK = 3'd2,
        ST_HIT_SEND   = 3'd3,
        ST_MISS_WAIT  = 3'd4,
        ST_TLUT_WAIT  = 3'd5,
        ST_SCRUB      = 3'd6
    } l2_st_t;

    l2_st_t      st;
    logic [24:0] req_addr_r;
    wire  [11:0] req_set = req_addr_r[16:5];
    wire  [7:0]  req_tag = req_addr_r[24:17];

    // 24-bit generation epoch (1..16,777,215; 0 = invalid).
    // Reset and 24-bit wrap trigger a clean 4,096-cycle zero-scrub of all 8 URAM288 banks.
    logic [23:0] cur_epoch;
    logic        scrub_pend;
    logic [11:0] scrub_addr;
    logic        fill_inval_r;

    logic        victim_way;
    logic [1:0]  hit_beat;
    logic [63:0] hit_buf1, hit_buf2, hit_buf3;
    logic [63:0] miss_buf0, miss_buf1, miss_buf2, miss_buf3;

    // -------------------------------------------------------------------------
    // 8 x URAM288 Banks (Way 0: b0..b3, Way 1: b0..b3) + 1 x RAMB18E2 LRU
    // -------------------------------------------------------------------------
    logic        u_en_w0, u_we_w0;
    logic        u_en_w1, u_we_w1;
    logic [11:0] u_addr;
    logic [71:0] u_wdata_b0, u_wdata_b1, u_wdata_b2, u_wdata_b3;
    logic [71:0] w0_b0_q, w0_b1_q, w0_b2_q, w0_b3_q;
    logic [71:0] w1_b0_q, w1_b1_q, w1_b2_q, w1_b3_q;

    tex_l2_uram_bank u_w0_b0 (.clk(clk), .en(u_en_w0), .we(u_we_w0), .addr(u_addr), .wdata(u_wdata_b0), .rdata(w0_b0_q));
    tex_l2_uram_bank u_w0_b1 (.clk(clk), .en(u_en_w0), .we(u_we_w0), .addr(u_addr), .wdata(u_wdata_b1), .rdata(w0_b1_q));
    tex_l2_uram_bank u_w0_b2 (.clk(clk), .en(u_en_w0), .we(u_we_w0), .addr(u_addr), .wdata(u_wdata_b2), .rdata(w0_b2_q));
    tex_l2_uram_bank u_w0_b3 (.clk(clk), .en(u_en_w0), .we(u_we_w0), .addr(u_addr), .wdata(u_wdata_b3), .rdata(w0_b3_q));

    tex_l2_uram_bank u_w1_b0 (.clk(clk), .en(u_en_w1), .we(u_we_w1), .addr(u_addr), .wdata(u_wdata_b0), .rdata(w1_b0_q));
    tex_l2_uram_bank u_w1_b1 (.clk(clk), .en(u_en_w1), .we(u_we_w1), .addr(u_addr), .wdata(u_wdata_b1), .rdata(w1_b1_q));
    tex_l2_uram_bank u_w1_b2 (.clk(clk), .en(u_en_w1), .we(u_we_w1), .addr(u_addr), .wdata(u_wdata_b2), .rdata(w1_b2_q));
    tex_l2_uram_bank u_w1_b3 (.clk(clk), .en(u_en_w1), .we(u_we_w1), .addr(u_addr), .wdata(u_wdata_b3), .rdata(w1_b3_q));

    logic        lru_we, lru_wdata, lru_ren, lru_oreg_ce, lru_rdata;
    logic [11:0] lru_waddr, lru_raddr;

    tex_l2_lru_bram u_lru (
        .clk     (clk),
        .we      (lru_we),
        .waddr   (lru_waddr),
        .wdata   (lru_wdata),
        .ren     (lru_ren),
        .raddr   (lru_raddr),
        .oreg_ce (lru_oreg_ce),
        .rdata   (lru_rdata)
    );

    // -------------------------------------------------------------------------
    // Tag & 24-bit Epoch Decode from Registered URAM OREG_A Outputs
    // -------------------------------------------------------------------------
    wire [7:0]  w0_tag   = w0_b0_q[71:64];
    wire [23:0] w0_epoch = {w0_b3_q[71:64], w0_b2_q[71:64], w0_b1_q[71:64]};
    wire [7:0]  w1_tag   = w1_b0_q[71:64];
    wire [23:0] w1_epoch = {w1_b3_q[71:64], w1_b2_q[71:64], w1_b1_q[71:64]};

    wire w0_valid = (w0_epoch == cur_epoch) && (cur_epoch != 24'd0);
    wire w1_valid = (w1_epoch == cur_epoch) && (cur_epoch != 24'd0);
    wire hit0     = w0_valid && (w0_tag == req_tag) && !fill_inval_r && !bp_tex_inval;
    wire hit1     = w1_valid && (w1_tag == req_tag) && !fill_inval_r && !bp_tex_inval;
    wire any_hit  = hit0 || hit1;

    wire start_burst_lookup = (st == ST_IDLE) && !scrub_pend &&
                              tex_dma_req && !tex_dma_ready && tex_dma_burst;
    wire miss_fill_wr_now   = (st == ST_MISS_WAIT) && mem_dma_ready && !fill_inval_r && !bp_tex_inval;

    wire [63:0] fill_b0 = (mem_dma_burst_valid && mem_dma_burst_idx == 2'd0) ? mem_dma_rdata64 : miss_buf0;
    wire [63:0] fill_b1 = (mem_dma_burst_valid && mem_dma_burst_idx == 2'd1) ? mem_dma_rdata64 : miss_buf1;
    wire [63:0] fill_b2 = (mem_dma_burst_valid && mem_dma_burst_idx == 2'd2) ? mem_dma_rdata64 : miss_buf2;
    wire [63:0] fill_b3 = (mem_dma_burst_valid && mem_dma_burst_idx == 2'd3) ? mem_dma_rdata64 : miss_buf3;

    // -------------------------------------------------------------------------
    // Combinational URAM288 & LRU BRAM Port Control
    // -------------------------------------------------------------------------
    always_comb begin
        u_en_w0    = 1'b0; u_we_w0 = 1'b0;
        u_en_w1    = 1'b0; u_we_w1 = 1'b0;
        u_addr     = req_set;
        u_wdata_b0 = {req_tag,          fill_b0};
        u_wdata_b1 = {cur_epoch[7:0],   fill_b1};
        u_wdata_b2 = {cur_epoch[15:8],  fill_b2};
        u_wdata_b3 = {cur_epoch[23:16], fill_b3};

        lru_we      = 1'b0;
        lru_waddr   = req_set;
        lru_wdata   = 1'b0;
        lru_ren     = 1'b0;
        lru_raddr   = tex_dma_addr[16:5];
        lru_oreg_ce = 1'b0;

        if (st == ST_SCRUB) begin
            u_en_w0    = 1'b1; u_we_w0 = 1'b1;
            u_en_w1    = 1'b1; u_we_w1 = 1'b1;
            u_addr     = scrub_addr;
            u_wdata_b0 = 72'd0;
            u_wdata_b1 = 72'd0;
            u_wdata_b2 = 72'd0;
            u_wdata_b3 = 72'd0;
            lru_we     = 1'b1;
            lru_waddr  = scrub_addr;
            lru_wdata  = 1'b0;
        end else if (start_burst_lookup) begin
            // Cycle 0: launch parallel URAM288 + LRU read for both ways
            u_en_w0   = 1'b1;
            u_en_w1   = 1'b1;
            u_addr    = tex_dma_addr[16:5];
            lru_ren   = 1'b1;
            lru_raddr = tex_dma_addr[16:5];
        end else if (st == ST_LOOKUP_1) begin
            // Cycle 1: advance URAM288 OREG_A & LRU DO_REG
            u_en_w0     = 1'b1;
            u_en_w1     = 1'b1;
            u_addr      = req_set;
            lru_oreg_ce = 1'b1;
        end else if (st == ST_LOOKUP_CHK) begin
            if (any_hit) begin
                lru_we    = 1'b1;
                lru_waddr = req_set;
                lru_wdata = hit0 ? 1'b1 : 1'b0;
            end
        end else if (miss_fill_wr_now) begin
            // Atomic 4-bank 256-bit tile + tag/epoch install into victim way
            u_addr    = req_set;
            u_en_w0   = !victim_way; u_we_w0 = !victim_way;
            u_en_w1   =  victim_way; u_we_w1 =  victim_way;
            lru_we    = 1'b1;
            lru_waddr = req_set;
            lru_wdata = ~victim_way;
        end
    end

    // Reset-free datapath buffers
    always_ff @(posedge clk) begin
        if (st == ST_LOOKUP_CHK && any_hit) begin
            hit_buf1 <= hit0 ? w0_b1_q[63:0] : w1_b1_q[63:0];
            hit_buf2 <= hit0 ? w0_b2_q[63:0] : w1_b2_q[63:0];
            hit_buf3 <= hit0 ? w0_b3_q[63:0] : w1_b3_q[63:0];
        end
        if (st == ST_MISS_WAIT && mem_dma_burst_valid) begin
            case (mem_dma_burst_idx)
                2'd0: miss_buf0 <= mem_dma_rdata64;
                2'd1: miss_buf1 <= mem_dma_rdata64;
                2'd2: miss_buf2 <= mem_dma_rdata64;
                2'd3: miss_buf3 <= mem_dma_rdata64;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Main L2 Control FSM
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st                  <= ST_SCRUB;
            req_addr_r          <= 25'd0;
            cur_epoch           <= 24'd1;
            scrub_pend          <= 1'b0;
            scrub_addr          <= 12'd0;
            fill_inval_r        <= 1'b0;
            victim_way          <= 1'b0;
            hit_beat            <= 2'd0;
            tex_dma_ready       <= 1'b0;
            tex_dma_rdata       <= 32'd0;
            tex_dma_rdata64     <= 64'd0;
            tex_dma_burst_valid <= 1'b0;
            tex_dma_burst_idx   <= 2'd0;
            mem_dma_req         <= 1'b0;
            mem_dma_burst       <= 1'b0;
            mem_dma_addr        <= 25'd0;
            dbg_tex_l2_hits     <= 32'd0;
            dbg_tex_l2_misses   <= 32'd0;
        end else begin
            // Default single-cycle pulses
            tex_dma_ready       <= 1'b0;
            tex_dma_burst_valid <= 1'b0;

            if (bp_tex_inval) begin
                if (cur_epoch == 24'hFF_FFFF) begin
                    cur_epoch  <= 24'd1;
                    scrub_pend <= 1'b1;
                end else begin
                    cur_epoch  <= cur_epoch + 24'd1;
                end
                if (st == ST_LOOKUP_1 || st == ST_LOOKUP_CHK || st == ST_MISS_WAIT)
                    fill_inval_r <= 1'b1;
            end

            case (st)
                ST_IDLE: begin
                    mem_dma_req   <= 1'b0;
                    mem_dma_burst <= 1'b0;
                    fill_inval_r  <= 1'b0;
                    if (scrub_pend) begin
                        scrub_pend <= 1'b0;
                        scrub_addr <= 12'd0;
                        st         <= ST_SCRUB;
                    end else if (tex_dma_req && !tex_dma_ready) begin
                        if (!tex_dma_burst) begin
                            // Single-word TLUT DMA read: clean pass-through!
                            req_addr_r    <= tex_dma_addr;
                            mem_dma_req   <= 1'b1;
                            mem_dma_burst <= 1'b0;
                            mem_dma_addr  <= tex_dma_addr;
                            st            <= ST_TLUT_WAIT;
                        end else begin
                            // 32-byte texture tile burst: start parallel URAM + LRU lookup
                            req_addr_r   <= {tex_dma_addr[24:5], 5'b00000};
                            fill_inval_r <= bp_tex_inval;
                            st           <= ST_LOOKUP_1;
                        end
                    end
                end

                ST_LOOKUP_1: begin
                    st <= ST_LOOKUP_CHK;
                end

                ST_LOOKUP_CHK: begin
                    if (any_hit) begin
                        // L2 HIT: emit Beat 0 immediately and stream Beats 1..3 from registered hit_buf!
                        dbg_tex_l2_hits     <= dbg_tex_l2_hits + 32'd1;
                        tex_dma_burst_valid <= 1'b1;
                        tex_dma_burst_idx   <= 2'd0;
                        tex_dma_rdata64     <= hit0 ? w0_b0_q[63:0] : w1_b0_q[63:0];
                        hit_beat            <= 2'd1;
                        st                  <= ST_HIT_SEND;
                    end else begin
                        // L2 MISS: select victim way and launch 32B ARLEN=3 burst to MEM1
                        dbg_tex_l2_misses <= dbg_tex_l2_misses + 32'd1;
                        if (!w0_valid)      victim_way <= 1'b0;
                        else if (!w1_valid) victim_way <= 1'b1;
                        else                victim_way <= lru_rdata;
                        fill_inval_r  <= 1'b0;
                        mem_dma_req   <= 1'b1;
                        mem_dma_burst <= 1'b1;
                        mem_dma_addr  <= req_addr_r;
                        st            <= ST_MISS_WAIT;
                    end
                end

                ST_HIT_SEND: begin
                    tex_dma_burst_valid <= 1'b1;
                    tex_dma_burst_idx   <= hit_beat;
                    case (hit_beat)
                        2'd1: begin
                            tex_dma_rdata64 <= hit_buf1;
                            hit_beat        <= 2'd2;
                        end
                        2'd2: begin
                            tex_dma_rdata64 <= hit_buf2;
                            hit_beat        <= 2'd3;
                        end
                        default: begin
                            tex_dma_rdata64 <= hit_buf3;
                            tex_dma_ready   <= 1'b1;
                            st              <= ST_IDLE;
                        end
                    endcase
                end

                ST_MISS_WAIT: begin
                    if (mem_dma_burst_valid) begin
                        tex_dma_burst_valid <= 1'b1;
                        tex_dma_burst_idx   <= mem_dma_burst_idx;
                        tex_dma_rdata64     <= mem_dma_rdata64;
                    end
                    if (mem_dma_ready) begin
                        mem_dma_req   <= 1'b0;
                        mem_dma_burst <= 1'b0;
                        tex_dma_ready <= 1'b1;
                        st            <= ST_IDLE;
                    end
                end

                ST_TLUT_WAIT: begin
                    if (mem_dma_ready) begin
                        mem_dma_req   <= 1'b0;
                        mem_dma_burst <= 1'b0;
                        tex_dma_ready <= 1'b1;
                        tex_dma_rdata <= mem_dma_rdata;
                        st            <= ST_IDLE;
                    end
                end

                ST_SCRUB: begin
                    if (scrub_addr == 12'hFFF) begin
                        st <= ST_IDLE;
                    end else begin
                        scrub_addr <= scrub_addr + 12'd1;
                    end
                end

                default: st <= ST_IDLE;
            endcase
        end
    end

endmodule
