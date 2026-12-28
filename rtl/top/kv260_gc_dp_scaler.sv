// kv260_gc_dp_scaler.sv — 2-BRAM (4-Line) Direct-DDR4 XFB -> 1920x1080p60 DP Scaler
//
// Reclaims 110.5 RAMB36E2 vs the legacy 112.5-BRAM full-frame framebuffer (112.5 -> 2.0 RAMB36E2!):
//   - Single 4-line 1024 x 64-bit SDP BRAM line buffer (exact 2 x RAMB36E2, 0 URAM).
//   - Dedicated read-only 64-bit AXI4 master (m_axi_dp -> ZynqMP S_AXI_HP1_FPD) prefetches
//     640-pixel YUY2 lines (1280 bytes = 40 x 4-beat 32B bursts) directly from VI's XFB in
//     DDR4 MEM1 (strictly hardware-clamped inside 0x4000_0000..0x417F_FFFF subset of 0x4000_0000..0x43FF_FFFF).
//   - Latches VI XFB descriptor (TFBL/BFBL/stride/weave/dbl) on DP VSync -> zero mid-frame tearing.
//   - Converts YUY2 (Y0 Cb Y1 Cr) -> BT.601 studio-range RGB888 on the fly during 148.5 MHz 1080p60
//     4:3 pillarbox scanout (240px matte black L/R + 1440x1080 active = exact 9/4 x 9/4 scaling).
//   - Preserves clk_gc VI telemetry (frames/width/height/CRC) and 48/32 kHz IEC 60958 DP Live Audio.
`timescale 1ns / 1ps

module gc_dp_linebuf_bram (
    input  logic        clk,
    input  logic        wr_en,
    input  logic [9:0]  wr_addr,
    input  logic [63:0] wr_data,
    input  logic [9:0]  rd_addr,
    output logic [63:0] rd_data
);
    // 4 lines x 256 slots (160 used per 640px YUY2 line) x 64-bit = 1024 x 64b = exact 2 x RAMB36E2!
    // Ungated output pipeline register (rd_pipe -> rd_data) enables Vivado RAMB36E2 DOB_REG=1!
    (* ram_style = "block" *) logic [63:0] mem [0:1023];
    logic [63:0] rd_pipe;
    always_ff @(posedge clk) begin
        if (wr_en) mem[wr_addr] <= wr_data;
        rd_pipe <= mem[rd_addr];
        rd_data <= rd_pipe;
    end
endmodule

module kv260_gc_dp_scaler #(
    parameter logic [31:0] DDR_BASE_ADDR = 32'h4000_0000
) (
    // GameCube VI Input Domain (clk_gc = 81 MHz) — telemetry + XFB descriptor
    input  logic        clk_gc,
    input  logic        rst_gc_n,
    input  logic        vi_pix_ce,
    input  logic        vi_hsync,
    input  logic        vi_vsync,
    input  logic        vi_de,
    input  logic [9:0]  vi_x,
    input  logic [9:0]  vi_y,
    input  logic [7:0]  vi_r,
    input  logic [7:0]  vi_g,
    input  logic [7:0]  vi_b,

    // VI XFB Descriptor (clk_gc domain; sampled safely across VSync into clk_dp)
    input  logic        vi_xfb_en,
    input  logic [24:0] vi_xfb_tfbl,
    input  logic [24:0] vi_xfb_bfbl,
    input  logic [15:0] vi_xfb_stride,
    input  logic        vi_xfb_weave,
    input  logic        vi_xfb_dbl,

    // GameCube Audio Input (clk_gc domain, 48/32 kHz valid strobe)
    input  logic        aud_valid,
    input  logic signed [15:0] aud_l,
    input  logic signed [15:0] aud_r,

    // DisplayPort Live Video Output Domain (clk_dp = 148.5 MHz)
    input  logic        clk_dp,
    input  logic        rst_dp,
    output logic        dp_hsync,
    output logic        dp_vsync,
    output logic        dp_de,
    output logic [35:0] dp_pixel1, // ZynqMP DPSUB 36-bit RGB packing {R,4'b0,G,4'b0,B,4'b0}

    // Dedicated Read-Only 64-bit AXI4 Master (clk_dp domain -> ZynqMP S_AXI_HP1_FPD)
    // Strictly clamped inside DDR_BASE_ADDR + [0x0000_0000 .. 0x017F_FFF8] (24 MB MEM1)
    output logic [3:0]  m_axi_dp_arid,
    output logic [31:0] m_axi_dp_araddr,
    output logic [7:0]  m_axi_dp_arlen,
    output logic [2:0]  m_axi_dp_arsize,
    output logic [1:0]  m_axi_dp_arburst,
    output logic [3:0]  m_axi_dp_arcache,
    output logic [2:0]  m_axi_dp_arprot,
    output logic        m_axi_dp_arvalid,
    input  logic        m_axi_dp_arready,
    input  logic [3:0]  m_axi_dp_rid,
    input  logic [1:0]  m_axi_dp_rresp,
    input  logic [63:0] m_axi_dp_rdata,
    input  logic        m_axi_dp_rlast,
    input  logic        m_axi_dp_rvalid,
    output logic        m_axi_dp_rready,

    // DisplayPort Live Audio Output Domain (clk_aud = 24.545 MHz)
    input  logic        clk_aud,
    input  logic        rst_aud,
    output logic [31:0] dp_aud_tdata,
    output logic        dp_aud_tid,
    output logic        dp_aud_tvalid,
    input  logic        dp_aud_tready,

    // Live Telemetry (clk_gc domain)
    output logic [15:0] stat_vi_frames,
    output logic [15:0] stat_vi_w,
    output logic [15:0] stat_vi_h,
    output logic [31:0] stat_vi_crc,
    // Phase 17: AXI4 HP1 quiesce handshake for clean soft-reset without re-flash
    input  logic        dp_quiesce,
    output logic        dp_axi_idle
);
    wire _unused_hs    = vi_hsync;
    wire _unused_vx    = |vi_x;
    wire _unused_vy    = |vi_y;
    wire _unused_vrgb  = |{vi_r, vi_g, vi_b};
    wire _unused_rid   = |m_axi_dp_rid;
    wire _unused_rresp = |m_axi_dp_rresp;

    // =========================================================================
    // 1. VI Telemetry (clk_gc domain) + HP1 XFB CRC (hashed in clk_dp, CDC to clk_gc)
    // =========================================================================
    logic        prev_vs, prev_de;
    logic [9:0]  line_px_cnt;
    logic [9:0]  frame_line_cnt;

    // HP1 XFB pixel CRC computed in clk_dp domain, safely synchronized to clk_gc
    logic [31:0] dp_crc_acc;
    logic [31:0] dp_crc_frame;
    logic        dp_crc_tog;
    (* ASYNC_REG = "TRUE", SHREG_EXTRACT = "no" *) logic [2:0] gc_crc_tog_sync;

    always_ff @(posedge clk_gc or negedge rst_gc_n) begin
        if (!rst_gc_n) begin
            prev_vs         <= 1'b0;
            prev_de         <= 1'b0;
            line_px_cnt     <= 10'd0;
            frame_line_cnt  <= 10'd0;
            stat_vi_frames  <= 16'd0;
            stat_vi_w       <= 16'd0;
            stat_vi_h       <= 16'd0;
            stat_vi_crc     <= 32'd0;
            gc_crc_tog_sync <= 3'd0;
        end else begin
            gc_crc_tog_sync <= {gc_crc_tog_sync[1:0], dp_crc_tog};
            if (gc_crc_tog_sync[2] ^ gc_crc_tog_sync[1])
                stat_vi_crc <= dp_crc_frame;

            if (vi_pix_ce) begin
                prev_vs <= vi_vsync;
                prev_de <= vi_de;
                if (vi_vsync && !prev_vs) begin
                    stat_vi_frames <= stat_vi_frames + 16'd1;
                    stat_vi_h      <= {6'd0, frame_line_cnt};
                    frame_line_cnt <= 10'd0;
                    line_px_cnt    <= 10'd0;
                end else if (vi_de) begin
                    line_px_cnt <= line_px_cnt + 10'd1;
                end else if (prev_de && !vi_de) begin
                    stat_vi_w      <= {6'd0, line_px_cnt};
                    line_px_cnt    <= 10'd0;
                    frame_line_cnt <= frame_line_cnt + 10'd1;
                end
            end
        end
    end

    // =========================================================================
    // 2. CEA-861 1920x1080@60.00 Hz Timing Generator (clk_dp = 148.5 MHz)
    // =========================================================================
    localparam logic [11:0] H_ACT   = 12'd1920;
    localparam logic [11:0] H_FP    = 12'd88;
    localparam logic [11:0] H_SYNC  = 12'd44;
    localparam logic [11:0] H_TOT   = 12'd2200;

    localparam logic [11:0] V_ACT   = 12'd1080;
    localparam logic [11:0] V_FP    = 12'd4;
    localparam logic [11:0] V_SYNC  = 12'd5;
    localparam logic [11:0] V_TOT   = 12'd1125;

    logic [11:0] hcnt, vcnt;
    logic [9:0]  src_x, src_y;
    logic [3:0]  sx_acc, sy_acc;

    wire hs_raw = (hcnt >= (H_ACT + H_FP)) && (hcnt < (H_ACT + H_FP + H_SYNC));
    wire vs_raw = (vcnt >= (V_ACT + V_FP)) && (vcnt < (V_ACT + V_FP + V_SYNC));
    wire de_raw = (hcnt < H_ACT) && (vcnt < V_ACT);
    wire in_box = de_raw && (hcnt >= 12'd240) && (hcnt < 12'd1680);

    // Local replicated synchronous resets in clk_dp domain (breaks 5.45 ns rst_dp_reg routing path!)
    (* MAX_FANOUT = 64, KEEP = "TRUE" *) logic rst_dp_pf;
    (* MAX_FANOUT = 64, KEEP = "TRUE" *) logic rst_dp_pipe;
    always_ff @(posedge clk_dp) begin
        rst_dp_pf   <= rst_dp;
        rst_dp_pipe <= rst_dp;
    end

    always_ff @(posedge clk_dp) begin
        if (rst_dp_pf) begin
            hcnt   <= 12'd0;
            vcnt   <= 12'd0;
            src_x  <= 10'd0;
            src_y  <= 10'd0;
            sx_acc <= 4'd0;
            sy_acc <= 4'd0;
        end else begin
            if (hcnt == H_TOT - 12'd1) begin
                hcnt   <= 12'd0;
                src_x  <= 10'd0;
                sx_acc <= 4'd0;
                if (vcnt == V_TOT - 12'd1) begin
                    vcnt   <= 12'd0;
                    src_y  <= 10'd0;
                    sy_acc <= 4'd0;
                end else begin
                    vcnt <= vcnt + 12'd1;
                    if (vcnt < V_ACT - 12'd1) begin
                        // Exact 4/9 vertical step (480 / 1080 = 4/9)
                        if (sy_acc >= 4'd5) begin
                            sy_acc <= sy_acc - 4'd5;
                            if (src_y < 10'd479) src_y <= src_y + 10'd1;
                        end else begin
                            sy_acc <= sy_acc + 4'd4;
                        end
                    end
                end
            end else begin
                hcnt <= hcnt + 12'd1;
                if (in_box) begin
                    // Exact 4/9 horizontal step (640 / 1440 = 4/9)
                    if (sx_acc >= 4'd5) begin
                        sx_acc <= sx_acc - 4'd5;
                        if (src_x < 10'd639) src_x <= src_x + 10'd1;
                    end else begin
                        sx_acc <= sx_acc + 4'd4;
                    end
                end else if (hcnt < 12'd240) begin
                    src_x  <= 10'd0;
                    sx_acc <= 4'd0;
                end
            end
        end
    end

    // =========================================================================
    // 3. Zero-Tear XFB Descriptor Handshake CDC + 4-Line AXI4 DDR4 Prefetch Engine
    // =========================================================================
    // Closed-loop req/ack toggle handshake CDC (clk_gc -> clk_dp) for multi-bit XFB descriptor
    // Eliminates unsynchronized multi-bit sampling (C5) while preserving zero mid-frame tearing!
    (* ASYNC_REG = "TRUE", SHREG_EXTRACT = "no" *) logic [2:0] gc_xfb_ack_sync;
    logic        dp_xfb_ack_tog;
    logic        cdc_xfb_req_tog;
    logic        cdc_xfb_en;
    logic [24:0] cdc_xfb_tfbl;
    logic [24:0] cdc_xfb_bfbl;
    logic [15:0] cdc_xfb_stride;
    logic        cdc_xfb_weave;
    logic        cdc_xfb_dbl;

    wire cdc_xfb_changed = (vi_xfb_en     != cdc_xfb_en)     ||
                           (vi_xfb_tfbl   != cdc_xfb_tfbl)   ||
                           (vi_xfb_bfbl   != cdc_xfb_bfbl)   ||
                           (vi_xfb_stride != cdc_xfb_stride) ||
                           (vi_xfb_weave  != cdc_xfb_weave)  ||
                           (vi_xfb_dbl    != cdc_xfb_dbl);

    always_ff @(posedge clk_gc or negedge rst_gc_n) begin
        if (!rst_gc_n) begin
            gc_xfb_ack_sync <= 3'd0;
            cdc_xfb_req_tog <= 1'b0;
            cdc_xfb_en      <= 1'b0;
            cdc_xfb_tfbl    <= 25'd0;
            cdc_xfb_bfbl    <= 25'd0;
            cdc_xfb_stride  <= 16'd1280;
            cdc_xfb_weave   <= 1'b0;
            cdc_xfb_dbl     <= 1'b0;
        end else begin
            gc_xfb_ack_sync <= {gc_xfb_ack_sync[1:0], dp_xfb_ack_tog};
            if ((cdc_xfb_req_tog == gc_xfb_ack_sync[2]) && cdc_xfb_changed) begin
                cdc_xfb_en      <= vi_xfb_en;
                cdc_xfb_tfbl    <= vi_xfb_tfbl;
                cdc_xfb_bfbl    <= vi_xfb_bfbl;
                cdc_xfb_stride  <= vi_xfb_stride;
                cdc_xfb_weave   <= vi_xfb_weave;
                cdc_xfb_dbl     <= vi_xfb_dbl;
                cdc_xfb_req_tog <= ~cdc_xfb_req_tog;
            end
        end
    end

    (* ASYNC_REG = "TRUE", SHREG_EXTRACT = "no" *) logic [2:0] dp_xfb_req_sync;
    (* ASYNC_REG = "TRUE", SHREG_EXTRACT = "no" *) logic [2:0] dp_quiesce_sync;
    logic        dp_pend_en;
    logic [24:0] dp_pend_tfbl;
    logic [24:0] dp_pend_bfbl;
    logic [15:0] dp_pend_stride;
    logic        dp_pend_weave;
    logic        dp_pend_dbl;

    logic        frm_en;
    logic [24:0] frm_tfbl;
    logic [24:0] frm_bfbl;
    logic [15:0] frm_stride;
    logic        frm_weave;
    logic        frm_dbl;

    // Prefetch FSM: fetches 640px YUY2 line = 1280 bytes = 160 x 64-bit beats = 40 x 4-beat (32B) bursts
    // 32-byte aligned bursts NEVER cross an AXI 4 KB page boundary!
    typedef enum logic [1:0] {
        PF_IDLE = 2'd0,
        PF_ADDR = 2'd1,
        PF_AR   = 2'd2,
        PF_R    = 2'd3
    } pf_st_t;

    pf_st_t      pf_st;
    logic [9:0]  pf_line_y;      // Next source line 0..479 to fetch (480 = frame done)
    logic [7:0]  pf_beat;        // Beat index 0..159 within current line
    logic [24:0] pf_line_base;   // Byte offset in MEM1 for start of pf_line_y
    logic [24:0] pf_cur_off;     // Running byte offset in MEM1 for current burst

    // Start prefetching lines 0 and 1 during last 2 lines of VBlank (vcnt == 1123..1124),
    // then keep up to 2 lines ahead of src_y during active scanout (4-slot ring -> zero overwrite!).
    wire pf_frame_reset = (vcnt == V_ACT + V_FP) && (hcnt == 12'd0); // Start of VSync
    wire pf_in_prebuf   = (vcnt >= (V_TOT - 12'd2));                 // Lines 1123..1124 -> fetch src 0, 1
    wire pf_in_active   = (vcnt < V_ACT);
    wire [9:0] pf_ahead = pf_in_prebuf ? pf_line_y : (pf_line_y - src_y);
    wire pf_need_line   = !dp_quiesce_sync[2] && frm_en && (pf_line_y < 10'd480) &&
                          ((pf_in_prebuf && (pf_line_y < 10'd2)) ||
                           (pf_in_active && (pf_ahead < 10'd3)));

    // Compute source row index & base for 480p / 480i-weave / 240p-doubled
    // Reset-free DSP48E2 PREG register eliminates combinational DPOP-3 on pf_row_sum!
    wire [9:0]  pf_row_idx  = (frm_weave || frm_dbl) ? {1'b0, pf_line_y[9:1]} : pf_line_y;
    wire [24:0] pf_row_base = (frm_weave && pf_line_y[0] && (frm_bfbl != 25'd0)) ? frm_bfbl : frm_tfbl;
    (* use_dsp = "yes" *) logic [25:0] pf_row_sum_r;
    always_ff @(posedge clk_dp) begin
        pf_row_sum_r <= {1'b0, pf_row_base} + ({16'd0, pf_row_idx} * {10'd0, frm_stride});
    end

    // STRICT HARDWARE DDR4 APERTURE CLAMP: guaranteed within 0x4000_0000..0x417F_FFE0 (24 MB MEM1)!
    wire [24:0] pf_off_clamped = (pf_cur_off < 25'h017F_FFE0) ? pf_cur_off : 25'd0;
    wire [31:0] pf_axi_addr    = {DDR_BASE_ADDR[31:26], 1'b0, pf_off_clamped[24:5], 5'b00000};
    wire [24:0] pf_next_off    = pf_cur_off + 25'd32;

    // Registered dp_axi_idle avoids combinational glitches crossing clk_dp -> clk_gc CDC
    logic dp_axi_idle_r;
    assign dp_axi_idle      = dp_axi_idle_r;
    assign m_axi_dp_arid    = 4'd0;
    assign m_axi_dp_arlen   = 8'd3;    // 4 beats x 8 bytes = 32 bytes (never crosses 4 KB!)
    assign m_axi_dp_arsize  = 3'd3;    // 8 bytes/beat (64-bit)
    assign m_axi_dp_arburst = 2'b01;   // INCR
    assign m_axi_dp_arcache = 4'b0011; // Normal Non-cacheable Bufferable
    assign m_axi_dp_arprot  = 3'b000;

    wire lb_wr_en = (pf_st == PF_R) && m_axi_dp_rvalid && m_axi_dp_rready;
    wire [9:0] lb_wr_addr = {pf_line_y[1:0], pf_beat};
    wire [31:0] dp_crc_word = m_axi_dp_rdata[31:0] ^ m_axi_dp_rdata[63:32] ^ {22'd0, pf_line_y};
    wire [31:0] dp_crc_next = ({dp_crc_acc[30:0], 1'b0} ^ (dp_crc_acc[31] ? 32'h04C1_1DB7 : 32'd0)) ^ dp_crc_word;

    always_ff @(posedge clk_dp) begin
        if (rst_dp_pf) begin
            dp_crc_acc   <= 32'h811C_9DC5;
            dp_crc_frame <= 32'd0;
            dp_crc_tog   <= 1'b0;
        end else if (pf_frame_reset) begin
            dp_crc_frame <= dp_crc_acc;
            dp_crc_tog   <= ~dp_crc_tog;
            dp_crc_acc   <= 32'h811C_9DC5;
        end else if (lb_wr_en) begin
            dp_crc_acc   <= dp_crc_next;
        end
    end

    always_ff @(posedge clk_dp) begin
        if (rst_dp_pf) begin
            dp_xfb_req_sync  <= 3'd0;
            dp_xfb_ack_tog   <= 1'b0;
            dp_pend_en       <= 1'b0;
            dp_pend_tfbl     <= 25'd0;
            dp_pend_bfbl     <= 25'd0;
            dp_pend_stride   <= 16'd1280;
            dp_pend_weave    <= 1'b0;
            dp_pend_dbl      <= 1'b0;
            dp_quiesce_sync  <= 3'b111;
            frm_en           <= 1'b0;
            frm_tfbl         <= 25'd0;
            frm_bfbl         <= 25'd0;
            frm_stride       <= 16'd1280;
            frm_weave        <= 1'b0;
            frm_dbl          <= 1'b0;
            pf_st            <= PF_IDLE;
            pf_line_y        <= 10'd480;
            pf_beat          <= 8'd0;
            pf_line_base     <= 25'd0;
            pf_cur_off       <= 25'd0;
            m_axi_dp_araddr  <= DDR_BASE_ADDR;
            m_axi_dp_arvalid <= 1'b0;
            m_axi_dp_rready  <= 1'b0;
            dp_axi_idle_r    <= 1'b1;
        end else begin
            dp_xfb_req_sync <= {dp_xfb_req_sync[1:0], cdc_xfb_req_tog};
            dp_quiesce_sync <= {dp_quiesce_sync[1:0], dp_quiesce};
            dp_axi_idle_r   <= (pf_st == PF_IDLE) && !m_axi_dp_arvalid;

            // Capture coherent multi-bit XFB descriptor from clk_gc handshake
            if (dp_xfb_req_sync[2] != dp_xfb_ack_tog) begin
                dp_pend_en     <= cdc_xfb_en;
                dp_pend_tfbl   <= cdc_xfb_tfbl;
                dp_pend_bfbl   <= cdc_xfb_bfbl;
                dp_pend_stride <= cdc_xfb_stride;
                dp_pend_weave  <= cdc_xfb_weave;
                dp_pend_dbl    <= cdc_xfb_dbl;
                dp_xfb_ack_tog <= dp_xfb_req_sync[2];
            end

            // Latch frame XFB descriptor at VSync start (100% clk_dp synchronous, zero tearing!)
            if (pf_frame_reset) begin
                frm_en     <= dp_pend_en;
                frm_tfbl   <= dp_pend_tfbl;
                frm_bfbl   <= dp_pend_bfbl;
                frm_stride <= (dp_pend_stride == 16'd0) ? 16'd1280 : dp_pend_stride;
                frm_weave  <= dp_pend_weave;
                frm_dbl    <= dp_pend_dbl;
                if (pf_st == PF_IDLE) begin
                    pf_line_y <= 10'd0;
                    pf_beat   <= 8'd0;
                end
            end

            case (pf_st)
                PF_IDLE: begin
                    m_axi_dp_arvalid <= 1'b0;
                    m_axi_dp_rready  <= 1'b0;
                    if (pf_frame_reset) begin
                        pf_line_y <= 10'd0;
                        pf_beat   <= 8'd0;
                    end else if (pf_need_line) begin
                        pf_beat <= 8'd0;
                        pf_st   <= PF_ADDR;
                    end
                end

                PF_ADDR: begin
                    if (dp_quiesce_sync[2]) begin
                        pf_st <= PF_IDLE;
                    end else begin
                        pf_line_base     <= (pf_row_sum_r < 26'h0180_0000) ? pf_row_sum_r[24:0] : 25'd0;
                        pf_cur_off       <= (pf_row_sum_r < 26'h0180_0000) ? pf_row_sum_r[24:0] : 25'd0;
                        m_axi_dp_araddr  <= {DDR_BASE_ADDR[31:26], 1'b0,
                                             ((pf_row_sum_r < 26'h017F_FFE0) ? pf_row_sum_r[24:5] : 20'd0),
                                             5'b00000};
                        m_axi_dp_arvalid <= 1'b1;
                        pf_st            <= PF_AR;
                    end
                end

                PF_AR: begin
                    if (m_axi_dp_arready) begin
                        m_axi_dp_arvalid <= 1'b0;
                        m_axi_dp_rready  <= 1'b1;
                        pf_st            <= PF_R;
                    end
                end

                PF_R: begin
                    if (m_axi_dp_rvalid) begin
                        if (m_axi_dp_rlast) begin
                            m_axi_dp_rready <= 1'b0;
                            if (dp_quiesce_sync[2]) begin
                                pf_beat   <= 8'd0;
                                pf_line_y <= 10'd480;
                                pf_st     <= PF_IDLE;
                            end else if (pf_beat >= 8'd159) begin
                                pf_beat   <= 8'd0;
                                pf_line_y <= pf_line_y + 10'd1;
                                pf_st     <= PF_IDLE;
                            end else begin
                                pf_beat          <= pf_beat + 8'd1;
                                pf_cur_off       <= pf_cur_off + 25'd32;
                                m_axi_dp_araddr  <= {DDR_BASE_ADDR[31:26], 1'b0,
                                                     (((pf_cur_off + 25'd32) < 25'h017F_FFE0) ?
                                                      pf_next_off[24:5] : 20'd0),
                                                     5'b00000};
                                m_axi_dp_arvalid <= 1'b1;
                                pf_st            <= PF_AR;
                            end
                        end else begin
                            pf_beat <= pf_beat + 8'd1;
                        end
                    end
                end

                default: pf_st <= PF_IDLE;
            endcase
        end
    end

    // =========================================================================
    // 4. 4-Line 64-bit YUY2 BRAM (2 x RAMB36E2) + On-the-Fly YUV422 -> RGB888
    // =========================================================================
    logic [9:0]  r0_lb_addr;
    logic [1:0]  r0_subpx;
    logic        r0_hs, r0_vs, r0_de, r0_box, r0_en;

    always_ff @(posedge clk_dp) begin
        if (rst_dp_pipe) begin
            r0_lb_addr <= 10'd0;
            r0_subpx   <= 2'd0;
            r0_hs <= 1'b0; r0_vs <= 1'b0; r0_de <= 1'b0; r0_box <= 1'b0; r0_en <= 1'b0;
        end else begin
            r0_lb_addr <= {src_y[1:0], src_x[9:2]};
            r0_subpx   <= src_x[1:0];
            r0_hs      <= hs_raw;
            r0_vs      <= vs_raw;
            r0_de      <= de_raw;
            r0_box     <= in_box;
            r0_en      <= frm_en;
        end
    end

    logic [63:0] lb_rd_data;
    gc_dp_linebuf_bram u_linebuf (
        .clk     (clk_dp),
        .wr_en   (lb_wr_en),
        .wr_addr (lb_wr_addr),
        .wr_data (m_axi_dp_rdata),
        .rd_addr (r0_lb_addr),
        .rd_data (lb_rd_data)
    );

    // Stage R1 (BRAM array) -> Stage R1b (aligned with BRAM DOB_REG=1 output) -> Stage R2 (registered Y/Cb/Cr)
    logic [1:0]  r1_subpx,  r1b_subpx;
    logic        r1_hs, r1_vs, r1_de, r1_box, r1_en;
    logic        r1b_hs, r1b_vs, r1b_de, r1b_box, r1b_en;

    logic [7:0]  r2_y, r2_cb, r2_cr;
    logic        r2_hs, r2_vs, r2_de, r2_box;

    // Byte-invariant MEM1 YUY2 layout inside 64-bit AXI word:
    //   Pair 0 (subpx[1]==0): byte0=Y0 [7:0],  byte1=Cb [15:8],  byte2=Y1 [23:16], byte3=Cr [31:24]
    //   Pair 1 (subpx[1]==1): byte4=Y0 [39:32], byte5=Cb [47:40], byte6=Y1 [55:48], byte7=Cr [63:56]
    wire [31:0] yuy2_pair = r1b_subpx[1] ? lb_rd_data[63:32] : lb_rd_data[31:0];
    wire [7:0]  y_sel     = r1b_subpx[0] ? yuy2_pair[23:16]  : yuy2_pair[7:0];
    wire [7:0]  cb_sel    = yuy2_pair[15:8];
    wire [7:0]  cr_sel    = yuy2_pair[31:24];

    // Stage R2b -> R3: BT.601 Studio-Range YCbCr -> RGB888
    //   R2b registers all 5 constant-multiply DSP48E2 PREG outputs (eliminates 2-DSP y_term -> r3_*_sum cascade,
    //   recovering dp_mmcm 148.5 MHz WNS from +0.125 ns to > +2.5 ns); R3 performs pure 19-bit add/sub.
    wire signed [10:0] c_val  = $signed({3'b0, r2_y})  - 11'sd16;
    wire signed [10:0] d_val  = $signed({3'b0, r2_cb}) - 11'sd128;
    wire signed [10:0] e_val  = $signed({3'b0, r2_cr}) - 11'sd128;
    wire signed [18:0] c_s19  = {{8{c_val[10]}}, c_val};
    wire signed [18:0] d_s19  = {{8{d_val[10]}}, d_val};
    wire signed [18:0] e_s19  = {{8{e_val[10]}}, e_val};

    (* use_dsp = "yes" *) logic signed [18:0] r2b_y_term;
    (* use_dsp = "yes" *) logic signed [18:0] r2b_r_cr;
    (* use_dsp = "yes" *) logic signed [18:0] r2b_g_cb;
    (* use_dsp = "yes" *) logic signed [18:0] r2b_g_cr;
    (* use_dsp = "yes" *) logic signed [18:0] r2b_b_cb;

    logic signed [18:0] r3_r_sum, r3_g_sum, r3_b_sum;
    (* SHREG_EXTRACT = "no" *) logic r2b_hs, r2b_vs, r2b_de, r2b_box;
    (* SHREG_EXTRACT = "no" *) logic r3_hs,  r3_vs,  r3_de,  r3_box;
    logic [7:0] out_r, out_g, out_b;

    function automatic logic [7:0] clamp_rgb11(input logic signed [10:0] v);
        if (v[10])        return 8'd0;
        else if (|v[9:8]) return 8'd255;
        else              return v[7:0];
    endfunction

    // Reset-free datapath registers (Y/Cb/Cr, DSP48E2 PREG products, 19-bit sums, and clamped RGB outputs)
    always_ff @(posedge clk_dp) begin
        // R1b -> R2 (Y/Cb/Cr)
        r2_y       <= r1b_en ? y_sel  : 8'd16;
        r2_cb      <= r1b_en ? cb_sel : 8'd128;
        r2_cr      <= r1b_en ? cr_sel : 8'd128;

        // R2 -> R2b (5 independent constant multiplies into DSP48E2 PREG; zero DSP-to-DSP combinational chain)
        r2b_y_term <= (19'sd298 * c_s19) + 19'sd128;
        r2b_r_cr   <= 19'sd409 * e_s19;
        r2b_g_cb   <= 19'sd100 * d_s19;
        r2b_g_cr   <= 19'sd208 * e_s19;
        r2b_b_cb   <= 19'sd516 * d_s19;

        // R2b -> R3 (full 19-bit BT.601 sums before >>> 8 clamp)
        r3_r_sum   <= r2b_y_term + r2b_r_cr;
        r3_g_sum   <= r2b_y_term - r2b_g_cb - r2b_g_cr;
        r3_b_sum   <= r2b_y_term + r2b_b_cb;

        // R3 -> R4 (1-LUT clamp only, zero CARRY8s, zero rst_dp fanout onto out_r/g/b!)
        out_r      <= r3_box ? clamp_rgb11(r3_r_sum[18:8]) : 8'd0;
        out_g      <= r3_box ? clamp_rgb11(r3_g_sum[18:8]) : 8'd0;
        out_b      <= r3_box ? clamp_rgb11(r3_b_sum[18:8]) : 8'd0;
    end

    always_ff @(posedge clk_dp) begin
        if (rst_dp_pipe) begin
            r1_subpx  <= 2'd0;
            r1_hs <= 1'b0; r1_vs <= 1'b0; r1_de <= 1'b0; r1_box <= 1'b0; r1_en <= 1'b0;
            r1b_subpx <= 2'd0;
            r1b_hs <= 1'b0; r1b_vs <= 1'b0; r1b_de <= 1'b0; r1b_box <= 1'b0; r1b_en <= 1'b0;
            r2_hs  <= 1'b0; r2_vs  <= 1'b0; r2_de  <= 1'b0; r2_box  <= 1'b0;
            r2b_hs <= 1'b0; r2b_vs <= 1'b0; r2b_de <= 1'b0; r2b_box <= 1'b0;
            r3_hs  <= 1'b0; r3_vs  <= 1'b0; r3_de  <= 1'b0; r3_box  <= 1'b0;
            dp_hsync <= 1'b0; dp_vsync <= 1'b0; dp_de <= 1'b0;
        end else begin
            // R0 -> R1 (BRAM array stage)
            r1_subpx  <= r0_subpx;
            r1_hs     <= r0_hs;
            r1_vs     <= r0_vs;
            r1_de     <= r0_de;
            r1_box    <= r0_box;
            r1_en     <= r0_en;

            // R1 -> R1b (BRAM DOB_REG=1 stage)
            r1b_subpx <= r1_subpx;
            r1b_hs    <= r1_hs;
            r1b_vs    <= r1_vs;
            r1b_de    <= r1_de;
            r1b_box   <= r1_box;
            r1b_en    <= r1_en;

            // R1b -> R2
            r2_hs     <= r1b_hs;
            r2_vs     <= r1b_vs;
            r2_de     <= r1b_de;
            r2_box    <= r1b_box && r1b_en;

            // R2 -> R2b (aligned with DSP48E2 PREG products)
            r2b_hs    <= r2_hs;
            r2b_vs    <= r2_vs;
            r2b_de    <= r2_de;
            r2b_box   <= r2_box;

            // R2b -> R3 (aligned with 19-bit r3_*_sum)
            r3_hs     <= r2b_hs;
            r3_vs     <= r2b_vs;
            r3_de     <= r2b_de;
            r3_box    <= r2b_box;

            // R3 -> R4 (aligned with clamped out_r/g/b)
            dp_hsync  <= r3_hs;
            dp_vsync  <= r3_vs;
            dp_de     <= r3_de;
        end
    end

    assign dp_pixel1 = {out_r, 4'b0, out_g, 4'b0, out_b, 4'b0};

    // =========================================================================
    // 5. IEC 60958 / AES3 DisplayPort Live Audio Packetizer (TREADY-paced)
    // =========================================================================
    logic signed [15:0] hold_l, hold_r;
    logic               aud_tgl;
    always_ff @(posedge clk_gc or negedge rst_gc_n) begin
        if (!rst_gc_n) begin
            hold_l  <= 16'sd0;
            hold_r  <= 16'sd0;
            aud_tgl <= 1'b0;
        end else if (aud_valid) begin
            hold_l  <= aud_l;
            hold_r  <= aud_r;
            aud_tgl <= ~aud_tgl;
        end
    end

    (* ASYNC_REG = "TRUE", SHREG_EXTRACT = "no" *) logic [2:0] tgl_a;
    logic signed [15:0] a_l, a_r;
    logic               a_new;
    always_ff @(posedge clk_aud) begin
        if (rst_aud) begin
            tgl_a <= 3'd0;
            a_l   <= 16'sd0;
            a_r   <= 16'sd0;
            a_new <= 1'b0;
        end else begin
            tgl_a <= {tgl_a[1:0], aud_tgl};
            a_new <= (tgl_a[2] ^ tgl_a[1]);
            if (tgl_a[2] ^ tgl_a[1]) begin
                a_l <= hold_l;
                a_r <= hold_r;
            end
        end
    end

    localparam [3:0] PRE_B = 4'b0001, PRE_M = 4'b0010, PRE_W = 4'b0011;
    function automatic [31:0] iec_subframe(input [3:0] pre, input signed [15:0] s, input c);
        logic [31:0] w;
        w     = {1'b0, c, 1'b0, 1'b0, s, 8'd0, pre};
        w[31] = ^w[30:4];
        return w;
    endfunction

    logic [7:0] aud_frm;
    logic       aud_chan;
    logic       aud_started;
    wire [7:0]  next_frm = (aud_frm == 8'd191) ? 8'd0 : (aud_frm + 8'd1);

    always_ff @(posedge clk_aud) begin
        if (rst_aud) begin
            aud_frm       <= 8'd0;
            aud_chan      <= 1'b0;
            aud_started   <= 1'b0;
            dp_aud_tvalid <= 1'b0;
            dp_aud_tid    <= 1'b0;
            dp_aud_tdata  <= 32'd0;
        end else begin
            if (!aud_started) begin
                aud_started   <= 1'b1;
                dp_aud_tvalid <= 1'b1;
                dp_aud_tid    <= 1'b0;
                dp_aud_tdata  <= iec_subframe(PRE_B, a_l, 1'b0);
                aud_chan      <= 1'b0;
            end else if (dp_aud_tready) begin
                if (!aud_chan) begin
                    aud_chan     <= 1'b1;
                    dp_aud_tid   <= 1'b1;
                    dp_aud_tdata <= iec_subframe(PRE_W, a_r, (aud_frm == 8'd25));
                end else begin
                    aud_chan     <= 1'b0;
                    aud_frm      <= next_frm;
                    dp_aud_tid   <= 1'b0;
                    dp_aud_tdata <= iec_subframe((next_frm == 8'd0) ? PRE_B : PRE_M, a_l, (next_frm == 8'd25));
                end
            end
        end
    end
endmodule
