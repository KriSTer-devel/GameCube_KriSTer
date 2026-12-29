// gekko_l2_cache.sv — Batch 11c: 4-Way 256 KB 8-URAM288 L2 Cache (XPM SDP + OREG_B=TRUE) +
//                     4-BRAM Tag Array + 1-BRAM18 Tree-PLRU + Write-Allocate on 32B L1 Eviction
//                     (WT-WA-WB) + Critical-Word-First (CWF) Hits + 32B AWLEN=3 WB Bursts!
`timescale 1ns / 1ps

// RAM-U2: Native 1W+1R Simple Dual-Port URAM288 Bank (2 x URAM288 per way, 4 ways = 8 URAM288 total!)
module l2_uram_sdp_bank #(
    parameter int DEPTH = 8192, // 2 x 4096 = 2 URAM288 blocks per way (64 KB/way)
    parameter int AW    = $clog2(DEPTH)
) (
    input  logic          clk,
    input  logic          we_en,
    input  logic [8:0]    we,
    input  logic [AW-1:0] waddr,
    input  logic [71:0]   wdata,
    input  logic          re,
    input  logic [AW-1:0] raddr,
    output logic [71:0]   rdata
);
`ifdef SYNTHESIS
    xpm_memory_sdpram #(
        .ADDR_WIDTH_A        (AW),
        .ADDR_WIDTH_B        (AW),
        .BYTE_WRITE_WIDTH_A  (8),
        .CASCADE_HEIGHT      (1),
        .CLOCKING_MODE       ("common_clock"),
        .ECC_MODE            ("no_ecc"),
        .MEMORY_PRIMITIVE    ("ultra"),
        .MEMORY_SIZE         (DEPTH * 72),
        .READ_DATA_WIDTH_B   (72),
        .READ_LATENCY_B      (2),
        .USE_MEM_INIT        (0),
        .WRITE_DATA_WIDTH_A  (72),
        .WRITE_MODE_B        ("read_first")
    ) u_xpm (
        .clka           (clk),
        .clkb           (clk),
        .ena            (we_en),
        .wea            (we),
        .addra          (waddr),
        .dina           (wdata),
        .enb            (re),
        .addrb          (raddr),
        .regceb         (re),
        .rstb           (1'b0),
        .doutb          (rdata),
        .sleep          (1'b0),
        .injectsbiterra (1'b0),
        .injectdbiterra (1'b0)
    );
`else
    (* ram_style = "ultra", cascade_height = 1 *) logic [71:0] mem [0:DEPTH-1];
    logic [71:0] rd_stage0;
    always_ff @(posedge clk) begin
        if (we_en) begin
            for (int b = 0; b < 9; b++) begin
                if (we[b]) mem[waddr][b*8 +: 8] <= wdata[b*8 +: 8];
            end
        end
        if (re) begin
            rd_stage0 <= mem[raddr];
            rdata     <= rd_stage0;
        end
    end
`endif
endmodule

// 1 x RAMB36E2 per way (2048 x 17b): {epoch[3:0], tag[8:0], valid[3:0]}
module l2_tag_way_bram (
    input  logic        clk,
    input  logic        we,
    input  logic [10:0] waddr,
    input  logic [16:0] wdata,
    input  logic        re,
    input  logic [10:0] raddr,
    output logic [16:0] rdata
);
    (* ram_style = "block" *) logic [16:0] mem [0:2047];
    integer ti;
    initial begin
        for (ti = 0; ti < 2048; ti = ti + 1) mem[ti] = 17'd0;
    end
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        if (re) rdata <= mem[raddr];
    end
endmodule

// 1 x RAMB18E2 Tree-PLRU (2048 x 3b): {b0, b1, b2}
module l2_plru_bram (
    input  logic        clk,
    input  logic        we,
    input  logic [10:0] waddr,
    input  logic [2:0]  wdata,
    input  logic        re,
    input  logic [10:0] raddr,
    output logic [2:0]  rdata
);
    (* ram_style = "block" *) logic [2:0] mem [0:2047];
    integer pi;
    initial begin
        for (pi = 0; pi < 2048; pi = pi + 1) mem[pi] = 3'd0;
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
    input  logic        cpu_cached,
    input  logic        cpu_is_inst = 1'b0,
    input  logic [2:0]  cpu_size,
    input  logic [24:0] cpu_addr,
    input  logic [31:0] cpu_wdata,
    output logic        cpu_ready,
    output logic [31:0] cpu_rdata,
    output logic        wr_posted_busy,

    // 32-Byte L1 D$ Write-Back Burst Stream (4 x 64-bit beats -> WT-WA-WB + HP0 AWLEN=3!)
    input  logic        wb_burst_valid  = 1'b0,
    input  logic        wb_burst_alloc  = 1'b0,
    input  logic        wb_burst_cancel = 1'b0,
    input  logic [1:0]  wb_burst_idx    = 2'd0,
    input  logic [24:5] wb_burst_pa     = 20'd0,
    input  logic [63:0] wb_burst_data64 = 64'd0,
    output logic        wb_burst_ready,

    // 32-Byte Burst Fill Stream directly to Gekko L1 I$ & L1 D$ (4 x 64-bit beats, CWF on L2 hit!)
    output logic        ic_burst_valid,
    output logic [1:0]  ic_burst_idx,
    output logic [63:0] ic_burst_data64,

    // CPU 32-Byte Data Cache-Line Invalidation (dcbi / dcbf)
    input  logic        cpu_inval_en,
    input  logic [24:0] cpu_inval_addr,

    // Flipper MI 8-Byte DMA Write Snoop Invalidation (32-entry full-tag FIFO + overflow guard)
    input  logic        snoop_inval_en,
    input  logic [24:0] snoop_inval_addr,

    // Host DI ISO DMA Range Cache Invalidation
    input  logic        di_inval_req,
    input  logic [24:0] di_inval_addr,
    input  logic [24:0] di_inval_len,
    output logic        di_inval_done,
    output logic        di_ic_inval_en,
    output logic [24:5] di_ic_inval_addr,
    output logic        di_ic_inval_all,

    // Downstream Flipper MI CPU Port (32B Burst Cache Fill + 32B AWLEN=3 WB Bursts + Pipelined Writes)
    output logic         mi_req,
    output logic         mi_we,
    output logic         mi_burst,
    output logic [2:0]   mi_size,
    output logic [24:0]  mi_addr,
    output logic [31:0]  mi_wdata,
    output logic [255:0] mi_wdata256,
    input  logic         mi_ready,
    input  logic [31:0]  mi_rdata,
    input  logic [63:0]  mi_rdata64,
    input  logic         mi_burst_valid,
    input  logic [1:0]   mi_burst_idx,
    input  logic         mi_wr_outstanding
);

    // =========================================================================
    // 1. FSM & Core State Declarations (0..9 preserved for w4_prof!)
    // =========================================================================
    typedef enum logic [3:0] {
        L2_IDLE         = 4'd0,
        L2_DI_INVAL     = 4'd1,
        L2_RD_W1        = 4'd2,
        L2_RD_W2        = 4'd3,
        L2_RD_CHK       = 4'd4,
        L2_BURST_B1     = 4'd5,
        L2_BURST_B2     = 4'd6,
        L2_BURST_B3     = 4'd7,
        L2_BURST_DONE   = 4'd8,
        L2_MI_WAIT      = 4'd9,
        L2_RD_MISS_WAIT = 4'd10,
        L2_WA_CHK       = 4'd11,
        L2_WA_B1        = 4'd12,
        L2_WA_B2        = 4'd13,
        L2_WA_B3        = 4'd14
    } l2_st_t;

    l2_st_t      st;
    logic [24:0] req_addr_r;
    logic [2:0]  req_size_r;
    logic        req_we_r;
    logic        req_spans_r;
    logic        req_fill_r;
    logic        req_snoop_hit_r;
    logic [1:0]  req_way_r;
    logic [1:0]  req_crit_r;
    logic [2:0]  req_plru_r;
    logic [3:0]  fill_v_mask;
    logic [31:0] burst_ret_word;

    // 4-Entry 32B Write-Back Burst Queue (drains as HP0 AWLEN=3 4x64b bursts!)
    logic [24:5]  wb32_pa   [0:3];
    logic [255:0] wb32_data [0:3];
    logic [3:0]   wb32_v;
    logic [1:0]   wb32_wptr, wb32_rptr;
    logic [2:0]   wb32_cnt;
    wire          wb32_empty = (wb32_cnt == 3'd0);

    // 4-beat 64-bit RX assembly buffer from gekko_cpu BO_WB
    logic         wb_rx_active;
    logic [24:5]  wb_rx_pa;
    logic [255:0] wb_rx_data;

    // Pending Write-Allocate install into 4-way L2 URAM
    logic         wb_alloc_pend;
    logic [24:5]  wb_alloc_pa;
    logic [255:0] wb_alloc_data;
    logic [1:0]   wa_way_r;

    // 16-Entry Posted Write FIFO (normal 1/2/4B cached stores)
    logic [24:0] pw_addr  [0:15];
    (* ram_style = "distributed" *) logic [31:0] pw_wdata [0:15];
    (* ram_style = "distributed" *) logic [2:0]  pw_size  [0:15];
    logic [3:0]  pw_wptr, pw_rptr;
    logic [4:0]  pw_cnt;
    logic [15:0] pw_cam_v;
    logic        pw_mi_active;
    logic        pw_mi_is_wb32;

    logic        wb32_cam_hit_cpu;
    logic        pw_cam_hit_line;
    always_comb begin
        wb32_cam_hit_cpu = (wb_rx_active  && (wb_rx_pa    == cpu_addr[24:5])) ||
                           (wb_alloc_pend && (wb_alloc_pa == cpu_addr[24:5])) ||
                           (wb_burst_valid && (wb_burst_pa == cpu_addr[24:5]));
        for (int wk = 0; wk < 4; wk = wk + 1) begin
            if (wb32_v[wk] && (wb32_pa[wk] == cpu_addr[24:5]))
                wb32_cam_hit_cpu = 1'b1;
        end
        pw_cam_hit_line = wb32_cam_hit_cpu || (pw_mi_active && (mi_addr[24:5] == cpu_addr[24:5]));
        for (int pk = 0; pk < 16; pk = pk + 1) begin
            if (pw_cam_v[pk] && (pw_addr[pk][24:5] == cpu_addr[24:5]))
                pw_cam_hit_line = 1'b1;
        end
    end

    wire pw_empty          = (pw_cnt == 5'd0);
    wire pw_full           = (pw_cnt == 5'd16);
    wire pw_fifo_drained   = pw_empty && wb32_empty && !wb_rx_active && !wb_burst_valid && !wb_alloc_pend && !pw_mi_active;
    wire pw_bvalid_drained = pw_fifo_drained && !mi_wr_outstanding;
    wire pw_all_drained    = pw_bvalid_drained; // preserved for tb_phase21_ww_boot debug print

    // 32-Entry CPU 32-Byte Invalidation FIFO
    (* ram_style = "distributed" *) logic [19:0] inv32_fifo [0:31];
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
        pw_cam_hit_inv32 = (pw_mi_active  && (mi_addr[24:5] == inv32_head)) ||
                           (wb_rx_active  && (wb_rx_pa      == inv32_head)) ||
                           (wb_alloc_pend && (wb_alloc_pa   == inv32_head)) ||
                           (wb_burst_valid && (wb_burst_pa  == inv32_head));
        for (int wk = 0; wk < 4; wk = wk + 1) begin
            if (wb32_v[wk] && (wb32_pa[wk] == inv32_head))
                pw_cam_hit_inv32 = 1'b1;
        end
        for (int pk = 0; pk < 16; pk = pk + 1) begin
            if (pw_cam_v[pk] && (pw_addr[pk][24:5] == inv32_head))
                pw_cam_hit_inv32 = 1'b1;
        end
    end

    assign wr_posted_busy = !pw_empty || !wb32_empty || wb_rx_active || wb_burst_valid || wb_alloc_pend ||
                            pw_mi_active || mi_wr_outstanding || !inv32_empty || inv32_chk_pend ||
                            l2_upd_pend || cpu_inval_en || inv32_ovf_sweep;

    // 32-Entry Full-Tag Snoop FIFO
    (* ram_style = "distributed" *) logic [21:0] snoop_fifo [0:31];
    initial begin
        for (int ii = 0; ii < 32; ii = ii + 1) snoop_fifo[ii] = 22'd0;
    end
    logic [4:0]  snoop_wptr, snoop_rptr;
    logic [5:0]  snoop_cnt;
    logic        snoop_ovf_sweep;
    wire         snoop_empty = (snoop_cnt == 6'd0);
    wire         snoop_full  = (snoop_cnt == 6'd32);

    // 1-Cycle Pipelined Tag-Checked Snoop, Inv32, and Cached-Store Update Stages
    logic        snoop_chk_pend;
    logic [24:3] snoop_chk_pa;

    logic        inv32_chk_pend;
    logic [24:5] inv32_chk_pa;

    logic        l2_upd_pend;
    logic [24:3] l2_upd_pa;
    logic [7:0]  l2_upd_be;
    logic [63:0] l2_upd_data;

    // Pending Host DI DMA / Soft-Reset / Overflow L2 Tag Sweep
    logic        di_inv_pend;
    logic        di_inv_is_di;
    logic        di_inv_all_r;
    logic [24:5] di_inv_pa;
    logic [19:0] di_inv_rem;
    logic        di_req_q_v;
    logic [24:5] di_req_q_pa;
    logic [19:0] di_req_q_rem;

    assign wb_burst_ready = (wb32_cnt < 3'd3) && !wb_rx_active && !wb_burst_valid && !wb_alloc_pend &&
                            !di_inv_pend && !di_inval_req && !snoop_ovf_sweep && !inv32_ovf_sweep;

    // =========================================================================
    // 2. Helper Functions (Big-Endian Pack/Unpack & Tree-PLRU)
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

    function automatic logic [1:0] plru_pick_victim(
        input logic [2:0] plru,
        input logic [3:0] valid_ways,
        input logic [3:0] tag_match_ways
    );
        // Critical 4-way invariant: if tag already exists in any way (partial valid), ALWAYS reuse it!
        if      (tag_match_ways[0]) plru_pick_victim = 2'd0;
        else if (tag_match_ways[1]) plru_pick_victim = 2'd1;
        else if (tag_match_ways[2]) plru_pick_victim = 2'd2;
        else if (tag_match_ways[3]) plru_pick_victim = 2'd3;
        else if (!valid_ways[0])    plru_pick_victim = 2'd0;
        else if (!valid_ways[1])    plru_pick_victim = 2'd1;
        else if (!valid_ways[2])    plru_pick_victim = 2'd2;
        else if (!valid_ways[3])    plru_pick_victim = 2'd3;
        else                        plru_pick_victim = plru[2] ? {1'b1, plru[0]} : {1'b0, plru[1]};
    endfunction

    function automatic logic [2:0] plru_next(
        input logic [2:0] plru,
        input logic [1:0] way
    );
        logic [2:0] n;
        n    = plru;
        n[2] = ~way[1];
        if (!way[1]) n[1] = ~way[0];
        else         n[0] = ~way[0];
        return n;
    endfunction

    wire spans_line     = ({1'b0, cpu_addr[2:0]} + {1'b0, cpu_size}) > 4'd8;
    wire snoop_hits_cpu = snoop_inval_en && (snoop_inval_addr[24:3] == cpu_addr[24:3]);

    // =========================================================================
    // 3. 4-Way 256 KB 8-URAM288 Data Array + 4-BRAM36 Tag Array + 1-BRAM18 PLRU
    // =========================================================================
    logic [3:0]  u_wa_en;
    logic [8:0]  u_wa_we;
    logic [12:0] u_wa_addr;   // {set[10:0], beat[1:0]}
    logic [71:0] u_wa_wdata;

    logic [3:0]  u_rb_en;
    logic [3:0]  u_rb_en_d1;
    logic [12:0] u_rb_addr;   // {set[10:0], beat[1:0]}
    logic [71:0] u_way_rdata [0:3];

    always_ff @(posedge clk) begin
        u_rb_en_d1 <= u_rb_en;
    end

    genvar gw;
    generate
        for (gw = 0; gw < 4; gw = gw + 1) begin : g_l2_way
            l2_uram_sdp_bank #(.DEPTH(8192), .AW(13)) u_way (
                .clk   (clk),
                .we_en (u_wa_en[gw]),
                .we    (u_wa_we),
                .waddr (u_wa_addr),
                .wdata (u_wa_wdata),
                .re    (u_rb_en[gw] || u_rb_en_d1[gw]),
                .raddr (u_rb_addr),
                .rdata (u_way_rdata[gw])
            );
        end
    endgenerate

    wire [71:0] u_rdata = u_way_rdata[req_way_r];

    // 4-Bit Generation Epoch (1-cycle zero-sweep reset & overflow invalidation)
    logic [3:0]  l2_epoch = 4'd0;
    logic        rst_bump_pend;
    logic        l2_epoch_bump_ovf;
    always_ff @(posedge clk) begin
        if (rst_n && (rst_bump_pend || l2_epoch_bump_ovf)) begin
            if (l2_epoch == 4'd15) l2_epoch <= 4'd1;
            else                   l2_epoch <= l2_epoch + 4'd1;
        end
    end

    // 4 x RAMB36E2 Tag Array + 1-Cycle Write-to-Read Bypass per Way
    logic [3:0]  l2_tag_we;
    logic        l2_tag_re;
    logic [10:0] l2_tag_waddr, l2_tag_raddr;
    logic [16:0] l2_tag_wdata [0:3];
    logic [16:0] l2_tag_rdata [0:3];
    logic [3:0]  tag_byp_v;
    logic [16:0] tag_byp_data [0:3];
    logic [16:0] l2_tag_eff   [0:3];

    generate
        for (gw = 0; gw < 4; gw = gw + 1) begin : g_l2_tag
            l2_tag_way_bram u_tag (
                .clk   (clk),
                .we    (l2_tag_we[gw]),
                .waddr (l2_tag_waddr),
                .wdata (l2_tag_wdata[gw]),
                .re    (l2_tag_re),
                .raddr (l2_tag_raddr),
                .rdata (l2_tag_rdata[gw])
            );
            always_ff @(posedge clk) begin
                if (l2_tag_re) begin
                    if (l2_tag_we[gw] && (l2_tag_waddr == l2_tag_raddr)) begin
                        tag_byp_v[gw]    <= 1'b1;
                        tag_byp_data[gw] <= l2_tag_wdata[gw];
                    end else begin
                        tag_byp_v[gw]    <= 1'b0;
                    end
                end
            end
            assign l2_tag_eff[gw] = tag_byp_v[gw] ? tag_byp_data[gw] : l2_tag_rdata[gw];
        end
    endgenerate

    // 1 x RAMB18E2 Tree-PLRU + 1-Cycle Write-to-Read Bypass
    logic        plru_we, plru_re;
    logic [10:0] plru_waddr, plru_raddr;
    logic [2:0]  plru_wdata, plru_rdata;
    logic        plru_byp_v;
    logic [2:0]  plru_byp_data;
    l2_plru_bram u_l2_plru (
        .clk   (clk),
        .we    (plru_we),
        .waddr (plru_waddr),
        .wdata (plru_wdata),
        .re    (plru_re),
        .raddr (plru_raddr),
        .rdata (plru_rdata)
    );
    always_ff @(posedge clk) begin
        if (plru_re) begin
            if (plru_we && (plru_waddr == plru_raddr)) begin
                plru_byp_v    <= 1'b1;
                plru_byp_data <= plru_wdata;
            end else begin
                plru_byp_v    <= 1'b0;
            end
        end
    end
    wire [2:0] plru_eff = plru_byp_v ? plru_byp_data : plru_rdata;

    // =========================================================================
    // 4. Combinational Priority, 4-Way Tag/PLRU Control & CWF Burst Output
    // =========================================================================
    wire inv32_pending = !inv32_empty || inv32_ovf_sweep || cpu_inval_en;
    wire sweep_pending = di_inv_pend || di_req_q_v || snoop_ovf_sweep || di_inval_req;
    wire idle_clear_for_cpu = (st == L2_IDLE) && !rst_bump_pend && !inv32_pending && !sweep_pending;

    wire inv32_pop = (st == L2_IDLE) && !rst_bump_pend && !snoop_chk_pend && !inv32_chk_pend &&
                     !l2_upd_pend && !pw_cam_hit_inv32 && !inv32_empty && !inv32_ovf_sweep;

    wire snoop_pop = (st == L2_IDLE) && !rst_bump_pend && !inv32_pop && !inv32_chk_pend &&
                     !l2_upd_pend && !snoop_ovf_sweep && !snoop_empty;
    wire snoop_push = snoop_inval_en && !snoop_full;

    // Cancel pending/active write-allocate ONLY on full-L2 overflow sweep or exact-line snoop/cpu_inval!
    // NEVER cancel on unrelated di_inval_req (would leave stale V1 in L2 if wb_alloc_pa is outside DI range!).
    wire wa_cancel_now = snoop_ovf_sweep || inv32_ovf_sweep ||
                         (snoop_chk_pend && (snoop_chk_pa[24:5] == wb_alloc_pa)) ||
                         (snoop_inval_en && (snoop_inval_addr[24:5] == wb_alloc_pa)) ||
                         (cpu_inval_en   && (cpu_inval_addr[24:5]   == wb_alloc_pa));

    wire wa_launch = (st == L2_IDLE) && !rst_bump_pend && !inv32_pop && !snoop_pop &&
                     !snoop_chk_pend && !inv32_chk_pend && !l2_upd_pend &&
                     !snoop_ovf_sweep && !inv32_ovf_sweep && snoop_empty && wb_alloc_pend &&
                     !wa_cancel_now;

    wire di_sweep_go = (st == L2_IDLE) && !rst_bump_pend && !snoop_chk_pend && !inv32_chk_pend &&
                       !l2_upd_pend && !inv32_pop && !snoop_pop && !wa_launch &&
                       (inv32_empty || inv32_ovf_sweep) && !cpu_inval_en && !di_inval_req &&
                       (snoop_empty || snoop_ovf_sweep) && pw_bvalid_drained && (di_inv_pend || di_req_q_v);

    wire inv32_ovf_go = (st == L2_IDLE) && !rst_bump_pend && !snoop_chk_pend && !inv32_chk_pend &&
                        !l2_upd_pend && !snoop_pop && !di_inv_pend && !di_req_q_v && !di_inval_req &&
                        pw_bvalid_drained && inv32_ovf_sweep;

    wire snoop_ovf_go = (st == L2_IDLE) && !rst_bump_pend && !snoop_chk_pend && !inv32_chk_pend &&
                        !l2_upd_pend && !inv32_pending && !di_inv_pend && !di_req_q_v && !di_inval_req &&
                        pw_bvalid_drained && snoop_ovf_sweep;

    assign l2_epoch_bump_ovf = snoop_ovf_go;

    // Fast Path: 1-cycle Posted Write + Pipelined 4-Way Tag-Checked L2 Write-Update
    wire is_cached_st  = cpu_we && cpu_cached && !spans_line;
    wire fp2_cached_st = idle_clear_for_cpu && snoop_empty && !snoop_chk_pend && !inv32_chk_pend &&
                         !l2_upd_pend && !wb_alloc_pend && !wb32_cam_hit_cpu &&
                         cpu_req && !cpu_ready && !snoop_hits_cpu &&
                         is_cached_st && !pw_full;

    // Slow Path: L2 Read Probe (L1 I$ or L1 D$ 32B fill) or Uncached/Cross-Line op
    wire slow_read_cached = !cpu_we && cpu_cached && !spans_line;
    wire slow_cpu_go = idle_clear_for_cpu && snoop_empty && !snoop_chk_pend && !inv32_chk_pend &&
                       !l2_upd_pend && !wb_alloc_pend &&
                       (slow_read_cached ? !pw_cam_hit_line : pw_fifo_drained) &&
                       (!cpu_we || !mi_wr_outstanding) &&
                       cpu_req && !cpu_ready && !snoop_hits_cpu &&
                       !is_cached_st;

    wire slow_uncached_st = slow_cpu_go && cpu_we && (!cpu_cached || spans_line);
    wire slow_l2_probe    = slow_cpu_go && !cpu_we && cpu_cached && !spans_line;

    // Hold background posted-write / wb32 drainer whenever main FSM owns or may launch MI!
    wire fsm_mi_hold = (st == L2_MI_WAIT) || (st == L2_RD_W1) || (st == L2_RD_MISS_WAIT) ||
                       (st == L2_RD_CHK) || (st == L2_BURST_B1) || (st == L2_BURST_B2) ||
                       (st == L2_BURST_B3) || slow_uncached_st;

    // Cancel conditions
    wire mi_fill_cancel_now = (st == L2_MI_WAIT) && req_fill_r && (
                                  di_inval_req ||
                                  (snoop_inval_en && (snoop_inval_addr[24:5] == req_addr_r[24:5])) ||
                                  (cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5]))
                              );

    wire [24:0] nxt_req_pa = req_addr_r + 25'd8;

    // 4-Way Tag + PLRU Read Port Control
    always_comb begin
        l2_tag_re    = 1'b0;
        l2_tag_raddr = 11'd0;
        plru_re      = 1'b0;
        plru_raddr   = 11'd0;
        if (inv32_pop) begin
            l2_tag_re    = 1'b1;
            l2_tag_raddr = inv32_head[10:0]; // PA[15:5]
        end else if (snoop_pop) begin
            l2_tag_re    = 1'b1;
            l2_tag_raddr = snoop_fifo[snoop_rptr][12:2]; // PA[15:5]
        end else if (wa_launch) begin
            l2_tag_re    = 1'b1;
            l2_tag_raddr = wb_alloc_pa[15:5];
            plru_re      = 1'b1;
            plru_raddr   = wb_alloc_pa[15:5];
        end else if (fp2_cached_st || slow_l2_probe) begin
            l2_tag_re    = 1'b1;
            l2_tag_raddr = cpu_addr[15:5];
            plru_re      = slow_l2_probe;
            plru_raddr   = cpu_addr[15:5];
        end
    end

    // 4-Way Hit Detection Wires
    logic [3:0] snoop_hit_w;
    logic [3:0] inv32_hit_w;
    logic [3:0] l2_upd_hit_w;
    logic [3:0] rd_way_hit_w;
    logic [3:0] rd_way_tag_w;
    logic [3:0] rd_way_val_w;
    logic [3:0] wa_way_tag_w;
    logic [3:0] wa_way_val_w;

    always_comb begin
        for (int w = 0; w < 4; w = w + 1) begin
            logic ep_ok;
            ep_ok = (l2_tag_eff[w][16:13] == l2_epoch);
            snoop_hit_w[w] = snoop_chk_pend && ep_ok &&
                             (l2_tag_eff[w][12:4] == snoop_chk_pa[24:16]) &&
                             l2_tag_eff[w][snoop_chk_pa[4:3]];
            inv32_hit_w[w] = inv32_chk_pend && ep_ok &&
                             (l2_tag_eff[w][12:4] == inv32_chk_pa[24:16]) &&
                             (|l2_tag_eff[w][3:0]);
            l2_upd_hit_w[w] = l2_upd_pend && ep_ok &&
                              (l2_tag_eff[w][12:4] == l2_upd_pa[24:16]) &&
                              l2_tag_eff[w][l2_upd_pa[4:3]] &&
                              !(snoop_inval_en && (snoop_inval_addr[24:3] == l2_upd_pa)) &&
                              !(cpu_inval_en   && (cpu_inval_addr[24:5]   == l2_upd_pa[24:5]));
            rd_way_val_w[w] = ep_ok && (|l2_tag_eff[w][3:0]);
            rd_way_tag_w[w] = ep_ok && (l2_tag_eff[w][12:4] == req_addr_r[24:16]) && (|l2_tag_eff[w][3:0]);
            rd_way_hit_w[w] = ep_ok && (l2_tag_eff[w][12:4] == req_addr_r[24:16]) && (l2_tag_eff[w][3:0] == 4'b1111);
            wa_way_val_w[w] = ep_ok && (|l2_tag_eff[w][3:0]);
            wa_way_tag_w[w] = ep_ok && (l2_tag_eff[w][12:4] == wb_alloc_pa[24:16]) && (|l2_tag_eff[w][3:0]);
        end
    end

    wire [1:0] rd_hit_way_enc = rd_way_hit_w[0] ? 2'd0 :
                                rd_way_hit_w[1] ? 2'd1 :
                                rd_way_hit_w[2] ? 2'd2 : 2'd3;
    wire [1:0] rd_vict_way    = plru_pick_victim(plru_eff, rd_way_val_w, rd_way_tag_w);
    wire [1:0] wa_target_way  = plru_pick_victim(plru_eff, wa_way_val_w, wa_way_tag_w);

    // 4-Way Tag BRAM Write Port Control (mutually exclusive writers)
    always_comb begin
        l2_tag_we    = 4'b0000;
        l2_tag_waddr = 11'd0;
        for (int w = 0; w < 4; w = w + 1) l2_tag_wdata[w] = 17'd0;

        if (|snoop_hit_w) begin
            l2_tag_we    = snoop_hit_w;
            l2_tag_waddr = snoop_chk_pa[15:5];
            for (int w = 0; w < 4; w = w + 1)
                l2_tag_wdata[w] = {l2_epoch, l2_tag_eff[w][12:4], l2_tag_eff[w][3:0] & ~(4'd1 << snoop_chk_pa[4:3])};
        end else if (|inv32_hit_w) begin
            l2_tag_we    = inv32_hit_w;
            l2_tag_waddr = inv32_chk_pa[15:5];
        end else if (st == L2_DI_INVAL) begin
            l2_tag_we    = 4'b1111;
            l2_tag_waddr = di_inv_pa[15:5];
        end else if (slow_uncached_st) begin
            l2_tag_we    = 4'b1111;
            l2_tag_waddr = cpu_addr[15:5];
        end else if (st == L2_WA_CHK) begin
            if (wa_cancel_now) begin
                l2_tag_we    = wa_way_tag_w;
                l2_tag_waddr = wb_alloc_pa[15:5];
            end else begin
                l2_tag_we[wa_target_way]    = 1'b1;
                l2_tag_waddr                = wb_alloc_pa[15:5];
                l2_tag_wdata[wa_target_way] = {l2_epoch, wb_alloc_pa[24:16], 4'b0001};
            end
        end else if (st == L2_WA_B1 || st == L2_WA_B2 || st == L2_WA_B3) begin
            l2_tag_we[wa_way_r] = 1'b1;
            l2_tag_waddr        = wb_alloc_pa[15:5];
            if (wa_cancel_now)
                l2_tag_wdata[wa_way_r] = 17'd0;
            else
                l2_tag_wdata[wa_way_r] = {l2_epoch, wb_alloc_pa[24:16],
                                          (st == L2_WA_B1) ? 4'b0011 :
                                          (st == L2_WA_B2) ? 4'b0111 : 4'b1111};
        end else if (st == L2_MI_WAIT) begin
            if (mi_ready && req_we_r && req_spans_r) begin
                l2_tag_we    = 4'b1111;
                l2_tag_waddr = nxt_req_pa[15:5];
            end else if (mi_fill_cancel_now) begin
                l2_tag_we[req_way_r]    = 1'b1;
                l2_tag_waddr            = req_addr_r[15:5];
                l2_tag_wdata[req_way_r] = 17'd0;
            end else if (mi_burst_valid && req_fill_r) begin
                l2_tag_we[req_way_r]    = 1'b1;
                l2_tag_waddr            = req_addr_r[15:5];
                l2_tag_wdata[req_way_r] = {l2_epoch, req_addr_r[24:16], fill_v_mask | (4'd1 << mi_burst_idx)};
            end
        end
    end

    // Tree-PLRU Write Control
    always_comb begin
        plru_we    = 1'b0;
        plru_waddr = 11'd0;
        plru_wdata = 3'd0;
        if (st == L2_RD_W1 && !burst_snoop_coll_32b && (|rd_way_hit_w)) begin
            plru_we    = 1'b1;
            plru_waddr = req_addr_r[15:5];
            plru_wdata = plru_next(plru_eff, rd_hit_way_enc);
        end else if (st == L2_WA_CHK && !wa_cancel_now) begin
            plru_we    = 1'b1;
            plru_waddr = wb_alloc_pa[15:5];
            plru_wdata = plru_next(plru_eff, wa_target_way);
        end else if (st == L2_MI_WAIT && req_fill_r && mi_ready && !mi_fill_cancel_now && !req_snoop_hit_r) begin
            plru_we    = 1'b1;
            plru_waddr = req_addr_r[15:5];
            plru_wdata = plru_next(req_plru_r, req_way_r);
        end
    end

    // L2 -> L1 I$/D$ 4x64-bit Burst Stream (CWF order on L2 hit, INCR order on DDR4 miss!)
    wire burst_snoop_coll_32b = req_snoop_hit_r || di_inval_req ||
                                (snoop_inval_en && (snoop_inval_addr[24:5] == req_addr_r[24:5])) ||
                                (cpu_inval_en   && (cpu_inval_addr[24:5]   == req_addr_r[24:5]));
    wire burst_l2_beat_ok = !burst_snoop_coll_32b;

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
                L2_RD_CHK:   begin ic_burst_valid_nxt = 1'b1; ic_burst_idx_nxt = req_crit_r;         ic_burst_data64_nxt = u_rdata[63:0]; end
                L2_BURST_B1: begin ic_burst_valid_nxt = 1'b1; ic_burst_idx_nxt = req_crit_r + 2'd1;  ic_burst_data64_nxt = u_rdata[63:0]; end
                L2_BURST_B2: begin ic_burst_valid_nxt = 1'b1; ic_burst_idx_nxt = req_crit_r + 2'd2;  ic_burst_data64_nxt = u_rdata[63:0]; end
                L2_BURST_B3: begin ic_burst_valid_nxt = 1'b1; ic_burst_idx_nxt = req_crit_r + 2'd3;  ic_burst_data64_nxt = u_rdata[63:0]; end
                default: ;
            endcase
        end
    end

    // Reset-free LUTRAM writes for FIFOs + registered burst output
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
    logic [71:0]  st_pack_tmp;
    logic [255:0] wb_rx_next;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st              <= L2_IDLE;
            cpu_ready       <= 1'b0;
            cpu_rdata       <= 32'd0;
            ic_burst_valid  <= 1'b0;
            mi_req          <= 1'b0;
            mi_we           <= 1'b0;
            mi_burst        <= 1'b0;
            mi_size         <= 3'd4;
            mi_addr         <= 25'd0;
            mi_wdata        <= 32'd0;
            mi_wdata256     <= 256'd0;
            u_wa_en         <= 4'b0000;
            u_wa_we         <= 9'd0;
            u_wa_addr       <= 13'd0;
            u_wa_wdata      <= 72'd0;
            u_rb_en         <= 4'b0000;
            u_rb_addr       <= 13'd0;
            req_addr_r      <= 25'd0;
            req_size_r      <= 3'd4;
            req_we_r        <= 1'b0;
            req_spans_r     <= 1'b0;
            req_fill_r      <= 1'b0;
            req_snoop_hit_r <= 1'b0;
            req_way_r       <= 2'd0;
            req_crit_r      <= 2'd0;
            req_plru_r      <= 3'd0;
            fill_v_mask     <= 4'd0;
            burst_ret_word  <= 32'd0;
            pw_wptr         <= 4'd0;
            pw_rptr         <= 4'd0;
            pw_cnt          <= 5'd0;
            pw_cam_v        <= 16'd0;
            pw_mi_active    <= 1'b0;
            pw_mi_is_wb32   <= 1'b0;
            wb32_wptr       <= 2'd0;
            wb32_rptr       <= 2'd0;
            wb32_cnt        <= 3'd0;
            wb32_v          <= 4'b0000;
            for (si = 0; si < 4; si = si + 1) begin
                wb32_pa[si]   <= 20'd0;
                wb32_data[si] <= 256'd0;
            end
            wb_rx_active    <= 1'b0;
            wb_rx_pa        <= 20'd0;
            wb_rx_data      <= 256'd0;
            wb_alloc_pend   <= 1'b0;
            wb_alloc_pa     <= 20'd0;
            wb_alloc_data   <= 256'd0;
            wa_way_r        <= 2'd0;
            inv32_wptr      <= 5'd0;
            inv32_rptr      <= 5'd0;
            inv32_cnt       <= 6'd0;
            inv32_ovf_sweep <= 1'b0;
            inv32_chk_pend  <= 1'b0;
            inv32_chk_pa    <= 20'd0;
            snoop_wptr      <= 5'd0;
            snoop_rptr      <= 5'd0;
            snoop_cnt       <= 6'd0;
            snoop_ovf_sweep <= 1'b0;
            snoop_chk_pend  <= 1'b0;
            snoop_chk_pa    <= 22'd0;
            l2_upd_pend     <= 1'b0;
            l2_upd_pa       <= 22'd0;
            l2_upd_be       <= 8'd0;
            l2_upd_data     <= 64'd0;
            rst_bump_pend   <= RST_SWEEP_L2;
            di_inv_pend     <= 1'b0;
            di_inv_is_di    <= 1'b0;
            di_inv_all_r    <= 1'b0;
            di_inv_pa       <= 20'd0;
            di_inv_rem      <= 20'd0;
            di_req_q_v      <= 1'b0;
            di_req_q_pa     <= 20'd0;
            di_req_q_rem    <= 20'd0;
            di_inval_done   <= 1'b0;
            di_ic_inval_en  <= 1'b0;
            di_ic_inval_addr <= 20'd0;
            di_ic_inval_all <= 1'b0;
        end else begin
            logic pw_push, pw_pop, wb32_push, wb32_pop, snoop_push_l, inv32_push;
            pw_push      = 1'b0;
            pw_pop       = 1'b0;
            wb32_push    = 1'b0;
            wb32_pop     = 1'b0;
            snoop_push_l = 1'b0;
            inv32_push   = 1'b0;

            cpu_ready       <= 1'b0;
            ic_burst_valid  <= ic_burst_valid_nxt;
            u_wa_en         <= 4'b0000;
            u_wa_we         <= 9'd0;
            u_rb_en         <= 4'b0000;
            di_inval_done   <= 1'b0;
            di_ic_inval_en  <= 1'b0;
            di_ic_inval_all <= 1'b0;
            snoop_chk_pend  <= 1'b0;
            inv32_chk_pend  <= 1'b0;
            l2_upd_pend     <= 1'b0;

            // Cancel pending write-allocate if snoop/inval hits its line while waiting in L2_IDLE
            if (wb_alloc_pend && (st == L2_IDLE) && wa_cancel_now)
                wb_alloc_pend <= 1'b0;

            // -----------------------------------------------------------------
            // A. 32B L1 D$ Write-Back Burst RX Assembly (4 x 64-bit beats)
            // -----------------------------------------------------------------
            if (wb_burst_valid) begin
                wb_rx_next = wb_rx_data;
                wb_rx_next[wb_burst_idx*64 +: 64] = wb_burst_data64;
                wb_rx_data <= wb_rx_next;
                wb_rx_pa   <= wb_burst_pa;
                if (wb_burst_idx == 2'd3) begin
                    wb_rx_active <= 1'b0;
                    if (!wb_burst_cancel) begin
                        wb32_pa[wb32_wptr]   <= wb_burst_pa;
                        wb32_data[wb32_wptr] <= wb_rx_next;
                        wb32_v[wb32_wptr]    <= 1'b1;
                        wb32_wptr            <= wb32_wptr + 2'd1;
                        wb32_push             = 1'b1;
                        if (wb_burst_alloc && !snoop_ovf_sweep && !inv32_ovf_sweep &&
                            !(snoop_inval_en && (snoop_inval_addr[24:5] == wb_burst_pa)) &&
                            !(cpu_inval_en   && (cpu_inval_addr[24:5]   == wb_burst_pa))) begin
                            wb_alloc_pend <= 1'b1;
                            wb_alloc_pa   <= wb_burst_pa;
                            wb_alloc_data <= wb_rx_next;
                        end
                    end
                end else begin
                    wb_rx_active <= 1'b1;
                end
            end

            // -----------------------------------------------------------------
            // B. Pipelined 4-Way Tag-Checked L2 Cached-Store Write-Update
            // -----------------------------------------------------------------
            if (|l2_upd_hit_w) begin
                u_wa_en    <= l2_upd_hit_w;
                u_wa_we    <= {1'b0, l2_upd_be};
                u_wa_addr  <= {l2_upd_pa[15:5], l2_upd_pa[4:3]};
                u_wa_wdata <= {8'h00, l2_upd_data};
            end

            // -----------------------------------------------------------------
            // C. Always-On Snoop, CPU Inval & Host DI Inval Capture
            // -----------------------------------------------------------------
            if (snoop_inval_en) begin
                if (!snoop_full) begin
                    snoop_wptr   <= snoop_wptr + 5'd1;
                    snoop_push_l  = 1'b1;
                end else begin
                    snoop_ovf_sweep <= 1'b1;
                end
                if ((st != L2_IDLE) && (st != L2_DI_INVAL) && (snoop_inval_addr[24:5] == req_addr_r[24:5]))
                    req_snoop_hit_r <= 1'b1;
            end

            if (cpu_inval_en) begin
                if (!inv32_full) begin
                    inv32_wptr <= inv32_wptr + 5'd1;
                    inv32_push  = 1'b1;
                end else begin
                    inv32_ovf_sweep <= 1'b1;
                end
                if ((st != L2_IDLE) && (st != L2_DI_INVAL) && (cpu_inval_addr[24:5] == req_addr_r[24:5]))
                    req_snoop_hit_r <= 1'b1;
            end

            if (di_inval_req) begin
                logic [24:0] di_end;
                logic [19:0] di_nlines;
                di_end    = di_inval_addr + di_inval_len - 25'd1;
                di_nlines = (di_inval_len == 25'd0) ? 20'd1 : (di_end[24:5] - di_inval_addr[24:5] + 20'd1);
                if (di_inv_pend) begin
                    di_req_q_v   <= 1'b1;
                    di_req_q_pa  <= di_inval_addr[24:5];
                    di_req_q_rem <= di_nlines;
                end else begin
                    di_inv_pend  <= 1'b1;
                    di_inv_is_di <= 1'b1;
                    di_inv_all_r <= 1'b0;
                    di_inv_pa    <= di_inval_addr[24:5];
                    di_inv_rem   <= di_nlines;
                end
                if ((st != L2_IDLE) && (st != L2_DI_INVAL))
                    req_snoop_hit_r <= 1'b1;
            end

            // -----------------------------------------------------------------
            // D. Asynchronous Posted-Write & 32B AWLEN=3 Burst Drainer
            // -----------------------------------------------------------------
            if (pw_mi_active) begin
                if (mi_ready) begin
                    mi_req       <= 1'b0;
                    pw_mi_active <= 1'b0;
                end
            end else if (!fsm_mi_hold) begin
                if (!pw_empty) begin
                    mi_req            <= 1'b1;
                    mi_we             <= 1'b1;
                    mi_burst          <= 1'b0;
                    mi_size           <= pw_size[pw_rptr];
                    mi_addr           <= pw_addr[pw_rptr];
                    mi_wdata          <= pw_wdata[pw_rptr];
                    pw_cam_v[pw_rptr] <= 1'b0;
                    pw_rptr           <= pw_rptr + 4'd1;
                    pw_mi_active      <= 1'b1;
                    pw_mi_is_wb32     <= 1'b0;
                    pw_pop             = 1'b1;
                end else if (!wb32_empty) begin
                    mi_req              <= 1'b1;
                    mi_we               <= 1'b1;
                    mi_burst            <= 1'b1;
                    mi_size             <= 3'd4;
                    mi_addr             <= {wb32_pa[wb32_rptr], 5'b00000};
                    mi_wdata            <= 32'd0;
                    mi_wdata256         <= wb32_data[wb32_rptr];
                    wb32_v[wb32_rptr]   <= 1'b0;
                    wb32_rptr           <= wb32_rptr + 2'd1;
                    pw_mi_active        <= 1'b1;
                    pw_mi_is_wb32       <= 1'b1;
                    wb32_pop             = 1'b1;
                end
            end

            // -----------------------------------------------------------------
            // E. Main Control FSM
            // -----------------------------------------------------------------
            case (st)
                L2_IDLE: begin
                    if (rst_bump_pend) begin
                        rst_bump_pend <= 1'b0;
                        if (l2_epoch == 4'd15) begin
                            di_inv_pa    <= 20'd0;
                            di_inv_rem   <= 20'd2048; // 2048 sets x 4 ways!
                            di_inv_all_r <= 1'b1;
                            di_inv_is_di <= 1'b0;
                            di_inv_pend  <= 1'b1;
                            st           <= L2_DI_INVAL;
                        end
                    end else if (inv32_pop) begin
                        inv32_chk_pend <= 1'b1;
                        inv32_chk_pa   <= inv32_head;
                        st             <= L2_IDLE;
                    end else if (snoop_pop) begin
                        snoop_chk_pend <= 1'b1;
                        snoop_chk_pa   <= snoop_fifo[snoop_rptr];
                        st             <= L2_IDLE;
                    end else if (wa_launch) begin
                        st <= L2_WA_CHK;
                    end else if (di_sweep_go) begin
                        if (!di_inv_pend && di_req_q_v) begin
                            di_req_q_v   <= 1'b0;
                            di_inv_pa    <= di_req_q_pa;
                            di_inv_rem   <= di_req_q_rem;
                            di_inv_all_r <= 1'b0;
                            di_inv_is_di <= 1'b1;
                            di_inv_pend  <= 1'b1;
                            st           <= L2_DI_INVAL;
                        end else begin
                            st <= L2_DI_INVAL;
                        end
                    end else if (inv32_ovf_go) begin
                        inv32_ovf_sweep <= 1'b0;
                        inv32_cnt       <= 6'd0;
                        inv32_rptr      <= inv32_push ? (inv32_wptr + 5'd1) : inv32_wptr;
                        di_inv_pa       <= 20'd0;
                        di_inv_rem      <= 20'd2048;
                        di_inv_all_r    <= 1'b1;
                        di_inv_is_di    <= 1'b0;
                        di_inv_pend     <= 1'b1;
                        st              <= L2_DI_INVAL;
                    end else if (snoop_ovf_go) begin
                        snoop_ovf_sweep <= 1'b0;
                        snoop_cnt       <= 6'd0;
                        snoop_rptr      <= snoop_push_l ? (snoop_wptr + 5'd1) : snoop_wptr;
                        di_ic_inval_all <= 1'b1;
                        if (l2_epoch == 4'd15) begin
                            di_inv_pa    <= 20'd0;
                            di_inv_rem   <= 20'd2048;
                            di_inv_all_r <= 1'b1;
                            di_inv_is_di <= 1'b0;
                            di_inv_pend  <= 1'b1;
                            st           <= L2_DI_INVAL;
                        end else begin
                            st           <= L2_IDLE;
                        end
                    end else if (fp2_cached_st) begin
                        st_pack_tmp       = pack_be_we(cpu_addr[2:0], cpu_size, cpu_wdata);
                        l2_upd_pend      <= 1'b1;
                        l2_upd_pa        <= cpu_addr[24:3];
                        l2_upd_be        <= st_pack_tmp[71:64];
                        l2_upd_data      <= st_pack_tmp[63:0];
                        pw_cam_v[pw_wptr] <= 1'b1;
                        pw_wptr          <= pw_wptr + 4'd1;
                        pw_push           = 1'b1;
                        cpu_ready        <= 1'b1;
                    end else if (slow_cpu_go) begin
                        req_addr_r      <= cpu_addr;
                        req_size_r      <= cpu_size;
                        req_we_r        <= cpu_we;
                        req_spans_r     <= spans_line;
                        req_snoop_hit_r <= 1'b0;
                        req_crit_r      <= cpu_addr[4:3];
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
                            // CWF speculative 4-way read at crit_beat = cpu_addr[4:3]!
                            u_rb_en   <= 4'b1111;
                            u_rb_addr <= {cpu_addr[15:5], cpu_addr[4:3]};
                            st        <= L2_RD_W1;
                        end
                    end
                end

                L2_WA_CHK: begin
                    if (wa_cancel_now) begin
                        wb_alloc_pend <= 1'b0;
                        st            <= L2_IDLE;
                    end else begin
                        wa_way_r   <= wa_target_way;
                        u_wa_en    <= (4'b0001 << wa_target_way);
                        u_wa_we    <= 9'h1FF;
                        u_wa_addr  <= {wb_alloc_pa[15:5], 2'd0};
                        u_wa_wdata <= {8'h00, wb_alloc_data[63:0]};
                        st         <= L2_WA_B1;
                    end
                end

                L2_WA_B1: begin
                    if (wa_cancel_now) begin
                        wb_alloc_pend <= 1'b0;
                        st            <= L2_IDLE;
                    end else begin
                        u_wa_en    <= (4'b0001 << wa_way_r);
                        u_wa_we    <= 9'h1FF;
                        u_wa_addr  <= {wb_alloc_pa[15:5], 2'd1};
                        u_wa_wdata <= {8'h00, wb_alloc_data[127:64]};
                        st         <= L2_WA_B2;
                    end
                end

                L2_WA_B2: begin
                    if (wa_cancel_now) begin
                        wb_alloc_pend <= 1'b0;
                        st            <= L2_IDLE;
                    end else begin
                        u_wa_en    <= (4'b0001 << wa_way_r);
                        u_wa_we    <= 9'h1FF;
                        u_wa_addr  <= {wb_alloc_pa[15:5], 2'd2};
                        u_wa_wdata <= {8'h00, wb_alloc_data[191:128]};
                        st         <= L2_WA_B3;
                    end
                end

                L2_WA_B3: begin
                    wb_alloc_pend <= 1'b0;
                    if (!wa_cancel_now) begin
                        u_wa_en    <= (4'b0001 << wa_way_r);
                        u_wa_we    <= 9'h1FF;
                        u_wa_addr  <= {wb_alloc_pa[15:5], 2'd3};
                        u_wa_wdata <= {8'h00, wb_alloc_data[255:192]};
                    end
                    st <= L2_IDLE;
                end

                L2_DI_INVAL: begin
                    if (snoop_inval_en && !di_inv_all_r && di_inv_is_di) begin
                        // Yield 1 cycle so dma_snoop_en owns CPU Port B exclusively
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
                    if (!burst_snoop_coll_32b && (|rd_way_hit_w)) begin
                        // 4-Way L2 HIT! Stream CWF beats (crit+1, crit+2, crit+3)
                        req_way_r <= rd_hit_way_enc;
                        u_rb_en   <= (4'b0001 << rd_hit_way_enc);
                        u_rb_addr <= {req_addr_r[15:5], req_crit_r + 2'd1};
                        st        <= L2_RD_W2;
                    end else begin
                        // 4-Way L2 MISS! Pick victim way and launch MI fill 2 cycles earlier!
                        req_way_r  <= rd_vict_way;
                        req_plru_r <= plru_eff;
                        if (!pw_mi_active) begin
                            req_fill_r  <= 1'b1;
                            fill_v_mask <= 4'd0;
                            mi_req      <= 1'b1;
                            mi_we       <= 1'b0;
                            mi_burst    <= 1'b1;
                            mi_size     <= req_size_r;
                            mi_addr     <= req_addr_r;
                            st          <= L2_MI_WAIT;
                        end else begin
                            st          <= L2_RD_MISS_WAIT;
                        end
                    end
                end

                L2_RD_MISS_WAIT: begin
                    if (!pw_mi_active) begin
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

                L2_RD_W2: begin
                    u_rb_en   <= (4'b0001 << req_way_r);
                    u_rb_addr <= {req_addr_r[15:5], req_crit_r + 2'd2};
                    st        <= L2_RD_CHK;
                end

                L2_RD_CHK: begin
                    if (burst_l2_beat_ok) begin
                        // Beat 0 = crit_beat arrives first!
                        burst_ret_word <= unpack_be(req_addr_r[2:0], req_size_r, u_rdata[63:0]);
                        u_rb_en        <= (4'b0001 << req_way_r);
                        u_rb_addr      <= {req_addr_r[15:5], req_crit_r + 2'd3};
                        st             <= L2_BURST_B1;
                    end else if (!pw_mi_active) begin
                        req_fill_r  <= 1'b1;
                        fill_v_mask <= 4'd0;
                        mi_req      <= 1'b1;
                        mi_we       <= 1'b0;
                        mi_burst    <= 1'b1;
                        mi_size     <= req_size_r;
                        mi_addr     <= req_addr_r;
                        st          <= L2_MI_WAIT;
                    end else begin
                        st <= L2_RD_MISS_WAIT;
                    end
                end

                L2_BURST_B1: begin
                    if (burst_l2_beat_ok) begin
                        st <= L2_BURST_B2;
                    end else if (!pw_mi_active) begin
                        req_fill_r  <= 1'b1;
                        fill_v_mask <= 4'd0;
                        mi_req      <= 1'b1;
                        mi_we       <= 1'b0;
                        mi_burst    <= 1'b1;
                        mi_size     <= req_size_r;
                        mi_addr     <= req_addr_r;
                        st          <= L2_MI_WAIT;
                    end else begin
                        st <= L2_RD_MISS_WAIT;
                    end
                end

                L2_BURST_B2: begin
                    if (burst_l2_beat_ok) begin
                        st <= L2_BURST_B3;
                    end else if (!pw_mi_active) begin
                        req_fill_r  <= 1'b1;
                        fill_v_mask <= 4'd0;
                        mi_req      <= 1'b1;
                        mi_we       <= 1'b0;
                        mi_burst    <= 1'b1;
                        mi_size     <= req_size_r;
                        mi_addr     <= req_addr_r;
                        st          <= L2_MI_WAIT;
                    end else begin
                        st <= L2_RD_MISS_WAIT;
                    end
                end

                L2_BURST_B3: begin
                    if (burst_l2_beat_ok) begin
                        cpu_rdata <= burst_ret_word;
                        st        <= L2_BURST_DONE;
                    end else if (!pw_mi_active) begin
                        req_fill_r  <= 1'b1;
                        fill_v_mask <= 4'd0;
                        mi_req      <= 1'b1;
                        mi_we       <= 1'b0;
                        mi_burst    <= 1'b1;
                        mi_size     <= req_size_r;
                        mi_addr     <= req_addr_r;
                        st          <= L2_MI_WAIT;
                    end else begin
                        st <= L2_RD_MISS_WAIT;
                    end
                end

                L2_BURST_DONE: begin
                    cpu_ready <= 1'b1;
                    st        <= L2_IDLE;
                end

                L2_MI_WAIT: begin
                    if (mi_fill_cancel_now) begin
                        req_fill_r  <= 1'b0;
                        fill_v_mask <= 4'd0;
                    end else if (mi_burst_valid && req_fill_r) begin
                        u_wa_en     <= (4'b0001 << req_way_r);
                        u_wa_we     <= 9'h1FF;
                        u_wa_addr   <= {req_addr_r[15:5], mi_burst_idx};
                        u_wa_wdata  <= {8'h00, mi_rdata64};
                        fill_v_mask <= fill_v_mask | (4'd1 << mi_burst_idx);
                    end

                    if (mi_ready) begin
                        mi_req    <= 1'b0;
                        mi_burst  <= 1'b0;
                        cpu_rdata <= mi_rdata;
                        if (req_fill_r) begin
                            st <= L2_BURST_DONE;
                        end else begin
                            cpu_ready <= 1'b1;
                            st        <= L2_IDLE;
                        end
                    end
                end

                default: st <= L2_IDLE;
            endcase

            // FIFO counters & read pointers
            if (pw_push && !pw_pop)      pw_cnt <= pw_cnt + 5'd1;
            else if (!pw_push && pw_pop) pw_cnt <= pw_cnt - 5'd1;

            if (wb32_push && !wb32_pop)      wb32_cnt <= wb32_cnt + 3'd1;
            else if (!wb32_push && wb32_pop) wb32_cnt <= wb32_cnt - 3'd1;

            if (snoop_pop) snoop_rptr <= snoop_rptr + 5'd1;
            if (!snoop_ovf_go) begin
                if (snoop_push_l && !snoop_pop)      snoop_cnt <= snoop_cnt + 6'd1;
                else if (!snoop_push_l && snoop_pop) snoop_cnt <= snoop_cnt - 6'd1;
            end

            if (inv32_pop) inv32_rptr <= inv32_rptr + 5'd1;
            if (!inv32_ovf_go) begin
                if (inv32_push && !inv32_pop)      inv32_cnt <= inv32_cnt + 6'd1;
                else if (!inv32_push && inv32_pop) inv32_cnt <= inv32_cnt - 6'd1;
            end
        end
    end

endmodule
