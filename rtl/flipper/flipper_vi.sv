// flipper_vi.sv — Flipper Video Interface (0xCC00_2000)
// Authentic DOL-001 VI registers (VTR, DCR, HTR0/1, VTO/VTE, TFBL/BFBL, VCT/HCT, DI0-3, HSW, CLK, SEL),
// Ping-Pong BRAM Linebuffer DMA fetcher reading YUY2 (Y0 Cb Y1 Cr) XFB directly from MEM1,
// DSP-friendly BT.601 Studio-Range YCbCr -> RGB888 converter, and 640x480p (800x525) video generator!
`timescale 1ns / 1ps

module flipper_vi #(
    parameter int PIX_CLK_DIV   = 4,    // 1 pixel clock every N system clocks (e.g. 108/4 = 27 MHz)
    parameter bit ENABLE_VI_DMA = 1'b1  // 1=active HP2 XFB linebuffer DMA (sim/PPM), 0=beam/IRQ/descriptor only (KV260 DP scaler uses HP1)
) (
    input  logic        clk,
    input  logic        rst_n,

    // 16-bit MMIO Bus (0xCC00_2000..0xCC00_207E)
    input  logic        mmio_req,
    input  logic        mmio_we,
    input  logic [11:0] mmio_off,
    input  logic [15:0] mmio_wdata,
    output logic [15:0] mmio_rdata,

    // MEM1 Read DMA Port (connected to flipper_mi Master 0)
    output logic        dma_req,
    output logic [24:0] dma_addr,
    input  logic        dma_ready,
    input  logic [31:0] dma_rdata,

    // Interrupt & VBlank Pulse
    output logic        vi_irq,
    output logic        vblank_pulse,

    // RGB888 + Sync Video Output (feeds KV260 DP Live Video / Sim Frame Grabber)
    output logic        vid_pix_ce,
    output logic [7:0]  vid_r,
    output logic [7:0]  vid_g,
    output logic [7:0]  vid_b,
    output logic        vid_hsync,
    output logic        vid_vsync,
    output logic        vid_de,
    output logic [9:0]  vid_x,
    output logic [9:0]  vid_y,
    output logic        vid_frame_done,

    // XFB Descriptor Export (feeds KV260 4-line DDR4 DP scaler directly, zero tearing)
    output logic        vi_xfb_en,
    output logic [24:0] vi_xfb_tfbl,
    output logic [24:0] vi_xfb_bfbl,
    output logic [15:0] vi_xfb_stride,
    output logic        vi_xfb_weave,
    output logic        vi_xfb_dbl
);

    // 64 x 16-bit VI Register File (0x00..0x7E)
    logic [15:0] reg_file [0:63];

    // Exact Real-Hardware NTSC/PAL 27 MHz Timing:
    //   NTSC: 858 x 525 x 3 = 1,351,350 cyc @ 81 MHz = 59.940060 Hz exact (60000/1001 Hz)
    //   PAL:  864 x 625 x 3 = 1,620,000 cyc @ 81 MHz = 50.000000 Hz exact
    localparam int H_ACTIVE     = 640;
    localparam int H_FP         = 16;
    localparam int H_SYNC       = 62;
    localparam int H_BP         = 140;
    localparam int H_TOTAL_NTSC = 858;
    localparam int H_TOTAL_PAL  = 864;

    localparam int V_ACTIVE = 480;
    localparam int V_FP     = 10;
    localparam int V_SYNC   = 2;
    localparam int V_BP     = 33;
    localparam int V_TOTAL  = 525;

    // Decode Key VI Registers
    wire        vi_enb    = reg_file[1][0] && !reg_file[1][1];       // VI_DCR (0x02): ENB & !RST
    wire        vi_nin    = reg_file[1][2];                          // VI_DCR[2]: Non-Interlaced / Progressive
    wire [1:0]  vi_fmt    = reg_file[1][9:8];                        // VI_DCR[9:8]: 0=NTSC, 1=PAL, 2=MPAL
    // Authentic GameCube VI half-line total: NTSC 525 (480i) / 526 (NIN=1 progressive/240p), PAL 625 / 626!
    wire [9:0]  v_total_vi = (vi_fmt == 2'd1) ? (vi_nin ? 10'd626 : 10'd625)
                                              : (vi_nin ? 10'd526 : 10'd525);
    wire [9:0]  h_total_vi = (vi_fmt == 2'd1) ? 10'(H_TOTAL_PAL) : 10'(H_TOTAL_NTSC);
    wire [9:0]  vi_acv    = reg_file[0][13:4];                       // 0x00 VI_VTR[13:4]: active lines/field
    wire [31:0] vi_tfbl   = {reg_file[14], reg_file[15]};            // 0x1C/0x1E Top Field Base Left
    wire        vi_poff   = vi_tfbl[28];
    wire [24:0] xfb_base  = vi_poff ? {vi_tfbl[19:0], 5'b00000} : {1'b0, vi_tfbl[23:0]};
    wire [31:0] vi_bfbl   = {reg_file[18], reg_file[19]};            // 0x24/0x26 Bottom Field Base Left
    wire        vi_bpoff  = vi_bfbl[28];
    wire [24:0] bfbl_base = vi_bpoff ? {vi_bfbl[19:0], 5'b00000} : {1'b0, vi_bfbl[23:0]};
    wire [7:0]  hsw_std   = reg_file[36][7:0];                       // 0x48 VI_HSW[7:0] stride in 32B units
    wire [15:0] xfb_stride = (hsw_std == 8'd0) ? 16'd1280 : ({8'd0, hsw_std} << 5);
    // 480i weave deinterlacer (even lines <- TFBL, odd lines <- BFBL) + 240p line-doubler
    wire        vi_clk54      = reg_file[54][0];                     // 0x6C VI_CLOCK: 1=54MHz (480p), 0=27MHz (480i/240p)
    wire        vi_480i_weave = !vi_nin && !vi_clk54 &&
                                ((vi_acv != 10'd0 && vi_acv <= 10'd264) ||
                                 (hsw_std >= 8'd70 && bfbl_base != 25'd0));
    wire        vi_240p_dbl   =  vi_nin && !vi_clk54 && (hsw_std != 8'd0) &&
                                 (vi_acv != 10'd0 && vi_acv <= 10'd264);

    assign vi_xfb_en     = vi_enb && (xfb_base != 25'd0);
    assign vi_xfb_tfbl   = xfb_base;
    assign vi_xfb_bfbl   = bfbl_base;
    assign vi_xfb_stride = xfb_stride;
    assign vi_xfb_weave  = vi_480i_weave;
    assign vi_xfb_dbl    = vi_240p_dbl;
    logic [9:0] h_cnt; // 0..799
    logic [9:0] v_cnt; // 0..524
    wire [9:0]  next_y        = v_cnt + 10'd1;
    wire [9:0]  next_row_idx  = (vi_480i_weave || vi_240p_dbl) ? {1'b0, next_y[9:1]} : next_y;
    wire [24:0] next_row_base = (vi_480i_weave && next_y[0] && (bfbl_base != 25'd0)) ? bfbl_base : xfb_base;

    // Display Interrupts DI0..DI3 (0x30..0x3E -> reg_file[24..31])
    logic [3:0] di_status;
    wire [3:0]  di_enb = {reg_file[30][12], reg_file[28][12], reg_file[26][12], reg_file[24][12]};
    assign vi_irq = |(di_status & di_enb);

    // Beam Counters
    logic [$clog2(PIX_CLK_DIV)-1:0] pix_div_cnt;
    wire        pix_ce = (pix_div_cnt == '0);

    // 1-based VCT & HCT exposed via MMIO 0x2C / 0x2E
    wire [10:0] vct_1based = {1'b0, v_cnt} + 11'd1;
    wire [9:0]  hct_1based = h_cnt + 10'd1;

    // Ping-Pong YUY2 Linebuffer: flat 1D 1024 x 32-bit SDP BRAM (1 x RAMB36E2, no reset!)
    (* ram_style = "block" *) logic [31:0] linebuf [0:1023];
    logic        dma_busy;
    logic        dma_bank;
    logic [8:0]  dma_pair_idx; // 0..319 (320 pairs = 640 pixels)
    logic [9:0]  dma_line_y;

    // Active linebuffer read (dedicated reset-free SDP BRAM inference)
    logic        de_d1, hs_d1, vs_d1;
    wire         disp_bank   = v_cnt[0];
    wire [8:0]   disp_pair   = h_cnt[9:1];
    wire         lb_wr_en    = ENABLE_VI_DMA && dma_busy && dma_req && dma_ready;
    wire [9:0]   lb_wr_addr  = {dma_bank, dma_pair_idx};
    wire [9:0]   lb_rd_addr  = {disp_bank, disp_pair};
    logic [31:0] lb_rdata;

    always_ff @(posedge clk) begin
        if (lb_wr_en)
            linebuf[lb_wr_addr] <= dma_rdata;
        if (pix_ce)
            lb_rdata <= linebuf[lb_rd_addr];
    end

    wire [31:0]  yuy2_word   = (ENABLE_VI_DMA && vi_enb && (xfb_base != 25'd0) && de_d1) ? lb_rdata : 32'h1080_1080;
    logic        pix_odd_d1;
    logic [9:0]  x_d1, y_d1;

    // BT.601 Studio-Range YCbCr -> RGB888 Converter (DSP-friendly integer math)
    function automatic logic [7:0] clamp8(input logic signed [18:0] v);
        if (v < 19'sd0)        clamp8 = 8'd0;
        else if (v > 19'sd255) clamp8 = 8'd255;
        else                   clamp8 = v[7:0];
    endfunction

    logic [7:0] cur_y, cur_cb, cur_cr;
    logic signed [10:0] c_val, d_val, e_val;
    (* use_dsp = "yes" *) logic signed [18:0] r_raw, g_raw, b_raw;

    always_comb begin
        cur_y  = pix_odd_d1 ? yuy2_word[15:8] : yuy2_word[31:24];
        cur_cb = yuy2_word[23:16];
        cur_cr = yuy2_word[7:0];

        c_val  = $signed({3'b0, cur_y})  - 11'sd16;
        d_val  = $signed({3'b0, cur_cb}) - 11'sd128;
        e_val  = $signed({3'b0, cur_cr}) - 11'sd128;

        r_raw  = (19'sd298 * c_val + 19'sd409 * e_val + 19'sd128) >>> 8;
        g_raw  = (19'sd298 * c_val - 19'sd100 * d_val - 19'sd208 * e_val + 19'sd128) >>> 8;
        b_raw  = (19'sd298 * c_val + 19'sd516 * d_val + 19'sd128) >>> 8;
    end

    integer i;
    wire [5:0] reg_idx = mmio_off[6:1];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 64; i = i + 1) reg_file[i] <= 16'd0;
            reg_file[55] <= 16'h0001; // 0x6E VI_SEL: Progressive / Component cable attached
            di_status    <= 4'd0;
            pix_div_cnt  <= '0;
            h_cnt        <= 10'd0;
            v_cnt        <= 10'd0;
            dma_req      <= 1'b0;
            dma_addr     <= 25'd0;
            dma_busy     <= 1'b0;
            dma_bank     <= 1'b0;
            dma_pair_idx <= 9'd0;
            dma_line_y   <= 10'd0;
            pix_odd_d1   <= 1'b0;
            de_d1        <= 1'b0;
            hs_d1        <= 1'b0;
            vs_d1        <= 1'b0;
            x_d1         <= 10'd0;
            y_d1         <= 10'd0;
            vid_pix_ce   <= 1'b0;
            vid_r        <= 8'd0;
            vid_g        <= 8'd0;
            vid_b        <= 8'd0;
            vid_hsync    <= 1'b0;
            vid_vsync    <= 1'b0;
            vid_de       <= 1'b0;
            vid_x        <= 10'd0;
            vid_y        <= 10'd0;
            vid_frame_done <= 1'b0;
            vblank_pulse <= 1'b0;
        end else begin
            vid_pix_ce     <= 1'b0;
            vid_frame_done <= 1'b0;
            vblank_pulse   <= 1'b0;

            // MMIO Register Writes
            if (mmio_req && mmio_we) begin
                reg_file[reg_idx] <= mmio_wdata;
                // VI_DCR[1] RST clears DI status
                if (reg_idx == 6'd1  &&  mmio_wdata[1])  di_status    <= 4'd0;
                // DI0..DI3 high-half writes: writing 0 to bit 15 clears DI status!
                if (reg_idx == 6'd24 && !mmio_wdata[15]) di_status[0] <= 1'b0;
                if (reg_idx == 6'd26 && !mmio_wdata[15]) di_status[1] <= 1'b0;
                if (reg_idx == 6'd28 && !mmio_wdata[15]) di_status[2] <= 1'b0;
                if (reg_idx == 6'd30 && !mmio_wdata[15]) di_status[3] <= 1'b0;
            end

            // Pixel Clock Divider
            if (pix_div_cnt == PIX_CLK_DIV - 1)
                pix_div_cnt <= '0;
            else
                pix_div_cnt <= pix_div_cnt + 1'b1;

            // XFB Linebuffer Prefetch DMA Engine
            if (dma_busy) begin
                if (dma_req && dma_ready) begin
                    if (dma_pair_idx == 9'd319) begin
                        dma_req  <= 1'b0;
                        dma_busy <= 1'b0;
                    end else begin
                        dma_pair_idx <= dma_pair_idx + 9'd1;
                        dma_addr     <= dma_addr + 25'd4;
                    end
                end
            end

            // Video Timing & Linebuffer Scanout on Pixel Clock Enable
            if (pix_ce) begin
                // Advance H/V beam counters
                if (h_cnt >= h_total_vi - 10'd1) begin
                    h_cnt <= 10'd0;
                    if (v_cnt >= v_total_vi - 10'd1) begin
                        v_cnt          <= 10'd0;
                        vid_frame_done <= 1'b1;
                    end else begin
                        v_cnt <= v_cnt + 10'd1;
                        if (v_cnt == V_ACTIVE - 1)
                            vblank_pulse <= 1'b1;
                    end
                end else begin
                    h_cnt <= h_cnt + 10'd1;
                end

                // Kick off DMA prefetch for NEXT active line at h_cnt == 0
                // Line 0 is prefetched on v_cnt == V_TOTAL - 1; line y+1 on v_cnt == y (0..478)
                if (ENABLE_VI_DMA && vi_enb && (xfb_base != 25'd0) && (h_cnt == 10'd0)) begin
                    if (v_cnt >= v_total_vi - 10'd1) begin
                        dma_busy     <= 1'b1;
                        dma_bank     <= 1'b0;
                        dma_pair_idx <= 9'd0;
                        dma_line_y   <= 10'd0;
                        dma_addr     <= xfb_base;
                        dma_req      <= 1'b1;
                    end else if (v_cnt < V_ACTIVE - 1) begin
                        dma_busy     <= 1'b1;
                        dma_bank     <= ~v_cnt[0];
                        dma_pair_idx <= 9'd0;
                        dma_line_y   <= next_y;
                        dma_addr     <= next_row_base + ({15'd0, next_row_idx} * {9'd0, xfb_stride});
                        dma_req      <= 1'b1;
                    end
                end

                // Check DI0..DI3 Beam Match
                if (vi_enb) begin
                    for (i = 0; i < 4; i = i + 1) begin
                        if (reg_file[24 + i*2][12] &&
                            (vct_1based[9:0] == reg_file[24 + i*2][9:0]) &&
                            (hct_1based      == reg_file[25 + i*2][9:0])) begin
                            di_status[i] <= 1'b1;
                        end
                    end
                end

                // Stage 1: Synchronous BRAM read happens in SDP block above alongside de_d1
                pix_odd_d1 <= h_cnt[0];
                de_d1      <= (h_cnt < H_ACTIVE) && (v_cnt < V_ACTIVE);
                hs_d1      <= (h_cnt >= (H_ACTIVE + H_FP)) && (h_cnt < (H_ACTIVE + H_FP + H_SYNC));
                vs_d1      <= (v_cnt >= (V_ACTIVE + V_FP)) && (v_cnt < (V_ACTIVE + V_FP + V_SYNC));
                x_d1       <= h_cnt;
                y_d1       <= v_cnt;

                // Stage 2: Output BT.601 RGB888 + Syncs
                vid_pix_ce <= 1'b1;
                vid_de     <= de_d1;
                vid_hsync  <= hs_d1;
                vid_vsync  <= vs_d1;
                vid_x      <= x_d1;
                vid_y      <= y_d1;
                if (de_d1 && vi_enb) begin
                    vid_r <= clamp8(r_raw);
                    vid_g <= clamp8(g_raw);
                    vid_b <= clamp8(b_raw);
                end else begin
                    vid_r <= 8'd0;
                    vid_g <= 8'd0;
                    vid_b <= 8'd0;
                end
            end
        end
    end

    always_comb begin
        case (reg_idx)
            6'd22: mmio_rdata = {5'd0, vct_1based}; // 0x2C VI_VCT
            6'd23: mmio_rdata = {6'd0, hct_1based}; // 0x2E VI_HCT
            6'd24: mmio_rdata = {di_status[0], reg_file[24][14:0]};
            6'd26: mmio_rdata = {di_status[1], reg_file[26][14:0]};
            6'd28: mmio_rdata = {di_status[2], reg_file[28][14:0]};
            6'd30: mmio_rdata = {di_status[3], reg_file[30][14:0]};
            default: mmio_rdata = reg_file[reg_idx];
        endcase
    end

endmodule
