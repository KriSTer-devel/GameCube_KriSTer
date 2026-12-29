// kv260_gamecube_bd_top.sv — Full AMD Kria KV260 Hardware Top-Level for GameCube_KriSTer (100% PL)
//
// Integrates:
//   - Dual UltraScale+ MMCME4_ADV clock generation:
//       * clk_gc  = 81.000 MHz exact (3 x 27.000 MHz Flipper VI + exact GC-DSP clock!)
//       * clk_aud = 24.545 MHz (48 kHz TREADY-paced DP Live Audio)
//       * clk_dp  = 148.500 MHz exact (CEA-861 1920x1080@60.00 Hz DisplayPort Live Video)
//   - 100% PL gamecube_top (IBM Gekko PPC750CXe + 8-URAM L2 + Flipper GX 56-URAM EFB +
//     Flipper Macronix GC-DSP + ARAM DMA + AI + VI + PI + MI + DI + SI + EXI)
//   - Zero-URAM kv260_gc_dp_scaler (640x480p -> 1440x1080p60 4:3 pillarbox + IEC 60958 DP Audio)
//   - AXI4-Lite Slave (0x8000_0000) for dumb .iso DI DMA, USB HID pad, BRAM preloader, & telemetry
//   - Strict hardware DDR4 aperture clamp inside 0x4000_0000..0x43FF_FFFF (64 MB reserved PL DDR4)
`timescale 1ns / 1ps

module kv260_gamecube_bd_top #(
    // Wave 2 S8: Parameterized synchronous clocking on u_mmcm_gc (VCO = 810.000 MHz = 100 / 5 * 40.500):
    //   GC_CLK_DIV = 10 ->  81.000 MHz (safe timing-proven default; VI=/3 exact, AI=1687.5/2531.25 exact, TB=/2=40.5 MHz exact)
    //   GC_CLK_DIV =  7 -> 108.000 MHz (810 / 7.5; VI=/4 exact 27 MHz, AI=2250/3375 exact, AI_FRAC_EN=0,
    //                                   TB_CLK_DIV=108 selects the 8/3 fractional pattern = exact 40.5 MHz, RTC=108000000)
    //   GC_CLK_DIV =  6 -> 135.000 MHz (Wave 3 full-chip target; VI=/5 exact 27 MHz, AI=2812.5 exact 48k / 4218+frac 32k,
    //                                   TB_CLK_DIV=3 selects 3,3,4 (10/3) pattern = exact 40.5 MHz in gekko_cpu, RTC=135000000)
    //   GC_CLK_DIV =  5 -> 162.000 MHz (full native Flipper target; VI=/6 exact, AI=3375 exact 48k / 5063 32k, TB=/4=40.5 MHz exact!)
    // Architectural note on CLKOUT2 CPU+GX vs 81 MHz I/O split:
    //   gamecube_top exposes a single clock input (clk) and all MMIO/IRQ/DMA/snoop signals cross synchronously.
    //   A true CLKOUT2 split requires a dual-clock gamecube_top plus 2:1 phase-enable bridges (162:81) or full async CDC
    //   (135:81 is 5:3 non-integer with 2.469 ns closest edge). Keeping one synchronous clk_gc on CLKOUT0 guarantees zero
    //   broken CDCs and preserves kv260_gamecube.xdc timing constraints.
    parameter int          GC_CLK_DIV         = 10,
    parameter int          GC_TB_DIV_OVERRIDE = 0,
    parameter bit          ENABLE_PL_GEKKO    = 1'b1,
    parameter logic [2:0]  AXI_PROT           = ENABLE_PL_GEKKO ? 3'b000 : 3'b010,
    parameter logic [3:0]  AXI_CACHE          = ENABLE_PL_GEKKO ? 4'b0011 : 4'b1111
) (
    input  wire        pl_clk0,     // 100 MHz PS clock
    input  wire        pl_clk1,     // 100 MHz PS clock
    input  wire        pl_resetn,   // Active-low PS reset

    output wire        clk_gc_out,
    output wire        rst_gc_n_out,
    output wire        clk_dp_out,
    output wire        clk_aud_out,

    // ZynqMP PS AXI4-Lite Slave (16 KB window @ 0x8000_0000, clocked by clk_gc_out)
    input  wire [13:0] s_axi_awaddr,
    input  wire        s_axi_awvalid,
    output reg         s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output reg         s_axi_wready,
    output wire [1:0]  s_axi_bresp,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,
    input  wire [13:0] s_axi_araddr,
    input  wire        s_axi_arvalid,
    output reg         s_axi_arready,
    output reg  [31:0] s_axi_rdata,
    output wire [1:0]  s_axi_rresp,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready,

    // ZynqMP HP0 64-bit AXI4 Master (24 MB MEM1 @ 0x4000_0000 + 16 MB ARAM @ 0x4200_0000)
    output wire [3:0]  m_axi_mem_awid,
    output wire [31:0] m_axi_mem_awaddr,
    output wire [7:0]  m_axi_mem_awlen,
    output wire [2:0]  m_axi_mem_awsize,
    output wire [1:0]  m_axi_mem_awburst,
    output wire [3:0]  m_axi_mem_awcache,
    output wire [2:0]  m_axi_mem_awprot,
    output wire        m_axi_mem_awvalid,
    input  wire        m_axi_mem_awready,
    output wire [63:0] m_axi_mem_wdata,
    output wire [7:0]  m_axi_mem_wstrb,
    output wire        m_axi_mem_wlast,
    output wire        m_axi_mem_wvalid,
    input  wire        m_axi_mem_wready,
    input  wire [3:0]  m_axi_mem_bid,
    input  wire [1:0]  m_axi_mem_bresp,
    input  wire        m_axi_mem_bvalid,
    output wire        m_axi_mem_bready,
    output wire [3:0]  m_axi_mem_arid,
    output wire [31:0] m_axi_mem_araddr,
    output wire [7:0]  m_axi_mem_arlen,
    output wire [2:0]  m_axi_mem_arsize,
    output wire [1:0]  m_axi_mem_arburst,
    output wire [3:0]  m_axi_mem_arcache,
    output wire [2:0]  m_axi_mem_arprot,
    output wire        m_axi_mem_arvalid,
    input  wire        m_axi_mem_arready,
    input  wire [3:0]  m_axi_mem_rid,
    input  wire [1:0]  m_axi_mem_rresp,
    input  wire [63:0] m_axi_mem_rdata,
    input  wire        m_axi_mem_rlast,
    input  wire        m_axi_mem_rvalid,
    output wire        m_axi_mem_rready,

    // ZynqMP HP1 Read-Only 64-bit AXI4 Master (DP 4-line XFB scanout, strictly 0x4000_0000..0x417F_FFFF)
    output wire [3:0]  m_axi_dp_awid,
    output wire [31:0] m_axi_dp_awaddr,
    output wire [7:0]  m_axi_dp_awlen,
    output wire [2:0]  m_axi_dp_awsize,
    output wire [1:0]  m_axi_dp_awburst,
    output wire [3:0]  m_axi_dp_awcache,
    output wire [2:0]  m_axi_dp_awprot,
    output wire        m_axi_dp_awvalid,
    input  wire        m_axi_dp_awready,
    output wire [63:0] m_axi_dp_wdata,
    output wire [7:0]  m_axi_dp_wstrb,
    output wire        m_axi_dp_wlast,
    output wire        m_axi_dp_wvalid,
    input  wire        m_axi_dp_wready,
    input  wire [3:0]  m_axi_dp_bid,
    input  wire [1:0]  m_axi_dp_bresp,
    input  wire        m_axi_dp_bvalid,
    output wire        m_axi_dp_bready,
    output wire [3:0]  m_axi_dp_arid,
    output wire [31:0] m_axi_dp_araddr,
    output wire [7:0]  m_axi_dp_arlen,
    output wire [2:0]  m_axi_dp_arsize,
    output wire [1:0]  m_axi_dp_arburst,
    output wire [3:0]  m_axi_dp_arcache,
    output wire [2:0]  m_axi_dp_arprot,
    output wire        m_axi_dp_arvalid,
    input  wire        m_axi_dp_arready,
    input  wire [3:0]  m_axi_dp_rid,
    input  wire [1:0]  m_axi_dp_rresp,
    input  wire [63:0] m_axi_dp_rdata,
    input  wire        m_axi_dp_rlast,
    input  wire        m_axi_dp_rvalid,
    output wire        m_axi_dp_rready,

    // ZynqMP HP2 64-bit AXI4 Master (Flipper GX + VI, hardware-clamped to 0x4000_0000..0x43FF_FFFF)
    output wire [3:0]  m_axi_gx_awid,
    output wire [31:0] m_axi_gx_awaddr,
    output wire [7:0]  m_axi_gx_awlen,
    output wire [2:0]  m_axi_gx_awsize,
    output wire [1:0]  m_axi_gx_awburst,
    output wire [3:0]  m_axi_gx_awcache,
    output wire [2:0]  m_axi_gx_awprot,
    output wire        m_axi_gx_awvalid,
    input  wire        m_axi_gx_awready,
    output wire [63:0] m_axi_gx_wdata,
    output wire [7:0]  m_axi_gx_wstrb,
    output wire        m_axi_gx_wlast,
    output wire        m_axi_gx_wvalid,
    input  wire        m_axi_gx_wready,
    input  wire [3:0]  m_axi_gx_bid,
    input  wire [1:0]  m_axi_gx_bresp,
    input  wire        m_axi_gx_bvalid,
    output wire        m_axi_gx_bready,
    output wire [3:0]  m_axi_gx_arid,
    output wire [31:0] m_axi_gx_araddr,
    output wire [7:0]  m_axi_gx_arlen,
    output wire [2:0]  m_axi_gx_arsize,
    output wire [1:0]  m_axi_gx_arburst,
    output wire [3:0]  m_axi_gx_arcache,
    output wire [2:0]  m_axi_gx_arprot,
    output wire        m_axi_gx_arvalid,
    input  wire        m_axi_gx_arready,
    input  wire [3:0]  m_axi_gx_rid,
    input  wire [1:0]  m_axi_gx_rresp,
    input  wire [63:0] m_axi_gx_rdata,
    input  wire        m_axi_gx_rlast,
    input  wire        m_axi_gx_rvalid,
    output wire        m_axi_gx_rready,

    // ZynqMP HP3 64-bit AXI4 Master (DSP/ARAM/AI/DI/MemCard, hardware-clamped to 0x4000_0000..0x43FF_FFFF)
    output wire [3:0]  m_axi_dma_awid,
    output wire [31:0] m_axi_dma_awaddr,
    output wire [7:0]  m_axi_dma_awlen,
    output wire [2:0]  m_axi_dma_awsize,
    output wire [1:0]  m_axi_dma_awburst,
    output wire [3:0]  m_axi_dma_awcache,
    output wire [2:0]  m_axi_dma_awprot,
    output wire        m_axi_dma_awvalid,
    input  wire        m_axi_dma_awready,
    output wire [63:0] m_axi_dma_wdata,
    output wire [7:0]  m_axi_dma_wstrb,
    output wire        m_axi_dma_wlast,
    output wire        m_axi_dma_wvalid,
    input  wire        m_axi_dma_wready,
    input  wire [3:0]  m_axi_dma_bid,
    input  wire [1:0]  m_axi_dma_bresp,
    input  wire        m_axi_dma_bvalid,
    output wire        m_axi_dma_bready,
    output wire [3:0]  m_axi_dma_arid,
    output wire [31:0] m_axi_dma_araddr,
    output wire [7:0]  m_axi_dma_arlen,
    output wire [2:0]  m_axi_dma_arsize,
    output wire [1:0]  m_axi_dma_arburst,
    output wire [3:0]  m_axi_dma_arcache,
    output wire [2:0]  m_axi_dma_arprot,
    output wire        m_axi_dma_arvalid,
    input  wire        m_axi_dma_arready,
    input  wire [3:0]  m_axi_dma_rid,
    input  wire [1:0]  m_axi_dma_rresp,
    input  wire [63:0] m_axi_dma_rdata,
    input  wire        m_axi_dma_rlast,
    input  wire        m_axi_dma_rvalid,
    output wire        m_axi_dma_rready,

    // ZynqMP DisplayPort Live Video (1920x1080@60, 36-bit RGB)
    output wire [35:0] dp_live_video_in_pixel1,
    output wire        dp_live_video_in_hsync,
    output wire        dp_live_video_in_vsync,
    output wire        dp_live_video_in_de,

    // ZynqMP DisplayPort Live Audio (48 kHz IEC 60958 AXI-Stream)
    output wire [31:0] dp_s_axis_audio_tdata,
    output wire        dp_s_axis_audio_tid,
    output wire        dp_s_axis_audio_tvalid,
    input  wire        dp_s_axis_audio_tready
);

    // =========================================================================
    // 1. Parameterized Synchronous Clocks & Reset Synchronizers (VCO = 810 MHz)
    // =========================================================================
    localparam real GC_CLKOUT0_DIV_F = (GC_CLK_DIV == 5) ? 5.000  :
                                       (GC_CLK_DIV == 6) ? 6.000  :
                                       (GC_CLK_DIV == 7) ? 7.500  : 10.000;
    localparam int  GC_CLK_MHZ       = (GC_CLK_DIV == 5) ? 162    :
                                       (GC_CLK_DIV == 6) ? 135    :
                                       (GC_CLK_DIV == 7) ? 108    : 81;
    localparam int  GC_VI_PIX_DIV    = (GC_CLK_DIV == 5) ? 6      :
                                       (GC_CLK_DIV == 6) ? 5      :
                                       (GC_CLK_DIV == 7) ? 4      : 3;
    localparam int  GC_AI_DIV_48KHZ     = (GC_CLK_DIV == 5) ? 3375   :
                                          (GC_CLK_DIV == 6) ? 2812   :
                                          (GC_CLK_DIV == 7) ? 2250   : 1687;
    localparam int  GC_AI_DIV_32KHZ     = (GC_CLK_DIV == 5) ? 5062   :
                                          (GC_CLK_DIV == 6) ? 4218   :
                                          (GC_CLK_DIV == 7) ? 3375   : 2531;
    localparam bit  GC_AI_FRAC_EN       = (GC_CLK_DIV == 7) ? 1'b0 : 1'b1;
    localparam int  GC_AI_FRAC_48K_NUM  = ((GC_CLK_DIV == 6) || (GC_CLK_DIV == 10)) ? 2 : 0;
    localparam int  GC_AI_FRAC_32K_NUM  = (GC_CLK_DIV == 5) ? 2 :
                                          (GC_CLK_DIV == 6) ? 3 :
                                          (GC_CLK_DIV == 7) ? 0 : 1;
    localparam int  GC_TB_CLK_DIV    = (GC_TB_DIV_OVERRIDE > 0) ? GC_TB_DIV_OVERRIDE :
                                       (GC_CLK_DIV == 5) ? 4      :
                                       (GC_CLK_DIV == 6) ? 3      :
                                       (GC_CLK_DIV == 7) ? 108    : 2;
    localparam int  GC_RTC_CLK_DIV   = (GC_CLK_DIV == 5) ? 162_000_000 :
                                       (GC_CLK_DIV == 6) ? 135_000_000 :
                                       (GC_CLK_DIV == 7) ? 108_000_000 : 81_000_000;

    wire clk_gc, clk_dp, clk_aud;
    wire locked_gc, locked_dp;

`ifdef VERILATOR
    assign clk_gc    = pl_clk0;
    assign clk_dp    = pl_clk1;
    assign clk_aud   = pl_clk0;
    assign locked_gc = pl_resetn;
    assign locked_dp = pl_resetn;
`else
    wire gc_fb, gc_fb_buf, gc_mmcm, aud_mmcm;
    wire dp_fb, dp_fb_buf, dp_mmcm;

    // MMCM 0: (100 MHz / 5) * 40.500 = 810.000 MHz VCO
    //   CLKOUT0 = 810 / GC_CLK_DIV = 81.000 MHz (/10 default), 135.000 MHz (/6), or 162.000 MHz (/5)
    //   CLKOUT1 = 810 / 33         = 24.545455 MHz (DP Live Audio, ~48 kHz x 512)
    MMCME4_ADV #(
        .BANDWIDTH            ("OPTIMIZED"),
        .CLKFBOUT_MULT_F      (40.500),           // (100 / 5) * 40.5 = 810.000 MHz VCO
        .CLKIN1_PERIOD        (10.000),
        .CLKOUT0_DIVIDE_F     (GC_CLKOUT0_DIV_F), // 10.0=81 MHz (default), 6.0=135 MHz, 5.0=162 MHz
        .CLKOUT1_DIVIDE       (33),               // 810 / 33 = 24.545 MHz (~48 kHz x 512)
        .COMPENSATION         ("AUTO"),
        .DIVCLK_DIVIDE        (5),
        .IS_RST_INVERTED      (1'b1)
    ) u_mmcm_gc (
        .CLKFBOUT  (gc_fb),
        .CLKOUT0   (gc_mmcm),
        .CLKOUT1   (aud_mmcm),
        .LOCKED    (locked_gc),
        .CLKFBIN   (gc_fb_buf),
        .CLKIN1    (pl_clk0),
        .CLKIN2    (1'b0),
        .CLKINSEL  (1'b1),
        .DADDR     (7'd0), .DCLK(1'b0), .DEN(1'b0), .DI(16'd0), .DWE(1'b0),
        .PSCLK     (1'b0), .PSEN(1'b0), .PSINCDEC(1'b0), .PWRDWN(1'b0),
        .CDDCREQ   (1'b0),
        .RST       (pl_resetn)
    );

    // MMCM 1: 100 MHz * 74.250 / 5 / 10.000 = 148.500000 MHz EXACT (CEA-861 1080p60)
    MMCME4_ADV #(
        .BANDWIDTH            ("OPTIMIZED"),
        .CLKFBOUT_MULT_F      (74.250),
        .CLKIN1_PERIOD        (10.000),
        .CLKOUT0_DIVIDE_F     (10.000),
        .COMPENSATION         ("AUTO"),
        .DIVCLK_DIVIDE        (5),
        .IS_RST_INVERTED      (1'b1)
    ) u_mmcm_dp (
        .CLKFBOUT  (dp_fb),
        .CLKOUT0   (dp_mmcm),
        .LOCKED    (locked_dp),
        .CLKFBIN   (dp_fb_buf),
        .CLKIN1    (pl_clk1),
        .CLKIN2    (1'b0),
        .CLKINSEL  (1'b1),
        .DADDR     (7'd0), .DCLK(1'b0), .DEN(1'b0), .DI(16'd0), .DWE(1'b0),
        .PSCLK     (1'b0), .PSEN(1'b0), .PSINCDEC(1'b0), .PWRDWN(1'b0),
        .CDDCREQ   (1'b0),
        .RST       (pl_resetn)
    );

    BUFG u_bufg_gc_fb (.I(gc_fb),   .O(gc_fb_buf));
    BUFG u_bufg_gc    (.I(gc_mmcm), .O(clk_gc));
    BUFG u_bufg_aud   (.I(aud_mmcm),.O(clk_aud));
    BUFG u_bufg_dp_fb (.I(dp_fb),   .O(dp_fb_buf));
    BUFG u_bufg_dp    (.I(dp_mmcm), .O(clk_dp));
`endif

    // Clean synchronous reset release per clock domain
    (* ASYNC_REG = "TRUE", SHREG_EXTRACT = "no" *) reg [2:0] gc_lock_s;
    (* ASYNC_REG = "TRUE", SHREG_EXTRACT = "no" *) reg [2:0] dp_lock_s;
    (* ASYNC_REG = "TRUE", SHREG_EXTRACT = "no" *) reg [2:0] aud_lock_s;
    reg [3:0] gc_rel, dp_rel, aud_rel;
    reg       rst_gc_n, rst_dp, rst_aud;

    always @(posedge clk_gc or negedge pl_resetn) begin
        if (!pl_resetn) begin gc_lock_s <= 3'd0; gc_rel <= 4'd0; rst_gc_n <= 1'b0; end
        else begin
            gc_lock_s <= {gc_lock_s[1:0], locked_gc};
            if (!gc_lock_s[2]) begin gc_rel <= 4'd0; rst_gc_n <= 1'b0; end
            else if (gc_rel != 4'd15) begin gc_rel <= gc_rel + 4'd1; rst_gc_n <= 1'b0; end
            else rst_gc_n <= 1'b1;
        end
    end

    always @(posedge clk_dp or negedge pl_resetn) begin
        if (!pl_resetn) begin dp_lock_s <= 3'd0; dp_rel <= 4'd0; rst_dp <= 1'b1; end
        else begin
            dp_lock_s <= {dp_lock_s[1:0], locked_dp};
            if (!dp_lock_s[2]) begin dp_rel <= 4'd0; rst_dp <= 1'b1; end
            else if (dp_rel != 4'd15) begin dp_rel <= dp_rel + 4'd1; rst_dp <= 1'b1; end
            else rst_dp <= 1'b0;
        end
    end

    always @(posedge clk_aud or negedge pl_resetn) begin
        if (!pl_resetn) begin aud_lock_s <= 3'd0; aud_rel <= 4'd0; rst_aud <= 1'b1; end
        else begin
            aud_lock_s <= {aud_lock_s[1:0], locked_gc};
            if (!aud_lock_s[2]) begin aud_rel <= 4'd0; rst_aud <= 1'b1; end
            else if (aud_rel != 4'd15) begin aud_rel <= aud_rel + 4'd1; rst_aud <= 1'b1; end
            else rst_aud <= 1'b0;
        end
    end

    assign clk_gc_out   = clk_gc;
    assign rst_gc_n_out = rst_gc_n;
    assign clk_dp_out   = clk_dp;
    assign clk_aud_out  = clk_aud;

    // =========================================================================
    // 2. AXI4-Lite Control/Storage/Pad/BRAM-Loader Registers (0x8000_0000)
    // =========================================================================
    localparam [31:0] GC_MAGIC = 32'h4743_3236; // "GC26"

    reg        gc_run_en;
    reg        di_host_read_done_r;
    reg [31:0] boot_pc_r;
    reg [31:0] pad0_lo_r;
    reg [31:0] pad0_hi_r;
    reg [15:0] rom_addr_r;
    reg        rom_load_we_r;
    reg        rom_load_is_drom_r;
    reg [11:0] rom_load_addr_r;
    reg [15:0] rom_load_data_r;
    reg        font_load_we_r;
    reg [11:0] font_load_addr_r;
    reg [31:0] font_load_data_r;
    reg        axi_err_sticky;
    reg [31:0] gc_insns_cnt;

    // Forward-declared signals read by AXI4-Lite status/FIFO blocks below
    wire        uart_valid;
    wire [7:0]  uart_char;
    logic       gc_core_rst_n;
    logic       gc_core_rst_d1_n;
    logic       gc_axi_idle;
    logic       dp_axi_idle;
    (* ASYNC_REG = "TRUE", SHREG_EXTRACT = "no" *) logic [2:0] dp_axi_idle_gc_sync;
    logic [31:0] dbg_gx_stat, dbg_cp_rptr, dbg_cp_wptr, dbg_pe_stat;
    logic [31:0] dbg_gx_tri_cnt, dbg_gx_bp_cnt, dbg_mi_stat;

    // 64-byte EXI UART Ring FIFO (reset-free Distributed LUTRAM -> reclaims 512 FFs!)
    (* ram_style = "distributed" *) reg [7:0] uart_fifo [0:63];
    reg [5:0]  uart_wr_ptr, uart_rd_ptr;
    wire       uart_has_data = (uart_wr_ptr != uart_rd_ptr);
    wire       uart_push     = uart_valid && ((uart_wr_ptr + 6'd1) != uart_rd_ptr);
    wire [7:0] uart_rd_byte  = uart_fifo[uart_rd_ptr];

    always @(posedge clk_gc) begin
        if (uart_push)
            uart_fifo[uart_wr_ptr] <= uart_char;
    end

    // GameCube Core Signals
    wire [31:0] gc_axi_awaddr, gc_axi_araddr;
    wire [31:0] gx_axi_awaddr, gx_axi_araddr;
    wire [31:0] dma_axi_awaddr, dma_axi_araddr;
    wire        vid_pix_ce, vid_hsync, vid_vsync, vid_de, vid_frame_done;
    wire        vi_xfb_en;
    wire [24:0] vi_xfb_tfbl;
    wire [24:0] vi_xfb_bfbl;
    wire [15:0] vi_xfb_stride;
    wire        vi_xfb_weave;
    wire        vi_xfb_dbl;
    wire [31:0] dp_axi_araddr;
    // Tie off unused write channels on read-only HP1 DP master + second hardware aperture clamp!
    assign m_axi_dp_awid    = 4'd0;
    assign m_axi_dp_awaddr  = 32'h4000_0000;
    assign m_axi_dp_awlen   = 8'd0;
    assign m_axi_dp_awsize  = 3'd3;
    assign m_axi_dp_awburst = 2'b01;
    assign m_axi_dp_awcache = 4'b0011;
    assign m_axi_dp_awprot  = 3'b000;
    assign m_axi_dp_awvalid = 1'b0;
    assign m_axi_dp_wdata   = 64'd0;
    assign m_axi_dp_wstrb   = 8'd0;
    assign m_axi_dp_wlast   = 1'b0;
    assign m_axi_dp_wvalid  = 1'b0;
    assign m_axi_dp_bready  = 1'b1;
    assign m_axi_dp_araddr  = {6'b0100_00, dp_axi_araddr[25:0]}; // Strictly 0x4000_0000..0x43FF_FFFF
    wire [7:0]  vid_r, vid_g, vid_b;
    wire [9:0]  vid_x, vid_y;
    wire        di_host_read_req;
    wire [31:0] di_host_disc_off_words, di_host_mem_addr, di_host_length;
    wire        audio_valid, audio_rate_32k;
    wire signed [15:0] audio_l, audio_r;
    wire [15:0] dbg_dsp_pc;
    wire [31:0] dbg_dsp_insns;
    wire [31:0] dbg_pc, dbg_insn, dbg_r3, dbg_r4, dbg_r5;
    wire        dbg_retired, dbg_halted;

    wire [15:0] stat_vi_frames, stat_vi_w, stat_vi_h;
    wire [31:0] stat_vi_crc;
    reg  [15:0] aud_sample_cnt;
    reg  [15:0] aud_peak_abs;
    wire [15:0] aud_abs_l = audio_l[15] ? (-audio_l) : audio_l;
    wire [15:0] aud_abs_r = audio_r[15] ? (-audio_r) : audio_r;
    wire [15:0] aud_abs_m = (aud_abs_l > aud_abs_r) ? aud_abs_l : aud_abs_r;

    // 2048-frame Stereo S16_LE PCM BRAM FIFO (2 RAMB36E2, reset-free block RAM with DOB_REG=1!) for ALSA DPDMA
    (* ram_style = "block" *) reg [31:0] aud_fifo_mem [0:2047];
    reg  [31:0] aud_fifo_bram_q0;
    reg  [31:0] aud_fifo_bram_q1;
    reg  [10:0] aud_fifo_wr_ptr;
    reg  [10:0] aud_fifo_rd_ptr;
    reg  [11:0] aud_fifo_cnt;
    reg  [7:0]  aud_fifo_ovf;
    reg         aud_fifo_byp1, aud_fifo_byp2;
    reg  [31:0] aud_fifo_byp1_d, aud_fifo_byp2_d;
    wire [31:0] aud_pcm_word = {audio_r, audio_l};
    wire        aud_fifo_pop = s_axi_arvalid && s_axi_arready && (s_axi_araddr[7:2] == 6'h17) && (aud_fifo_cnt != 12'd0);
    wire        aud_fifo_push = audio_valid && gc_run_en;
    wire        aud_fifo_can_push = (aud_fifo_cnt < 12'd2048) || aud_fifo_pop;
    wire [10:0] aud_rd_addr_next = aud_fifo_pop ? (aud_fifo_rd_ptr + 11'd1) : aud_fifo_rd_ptr;
    wire [31:0] aud_fifo_head = aud_fifo_byp1 ? aud_fifo_byp1_d :
                                aud_fifo_byp2 ? aud_fifo_byp2_d : aud_fifo_bram_q1;

    always @(posedge clk_gc) begin
        if (aud_fifo_push && aud_fifo_can_push)
            aud_fifo_mem[aud_fifo_wr_ptr] <= aud_pcm_word;
        aud_fifo_bram_q0 <= aud_fifo_mem[aud_rd_addr_next];
        aud_fifo_bram_q1 <= aud_fifo_bram_q0;
    end

    // Strict hardware DDR4 aperture clamp inside 0x4000_0000..0x43FF_FFFF (64 MB reserved PL DDR4!)
    assign m_axi_mem_awaddr = 32'h4000_0000 | (gc_axi_awaddr & 32'h03FF_FFFF);
    assign m_axi_mem_araddr = 32'h4000_0000 | (gc_axi_araddr & 32'h03FF_FFFF);
    assign m_axi_gx_awaddr  = 32'h4000_0000 | (gx_axi_awaddr  & 32'h03FF_FFFF);
    assign m_axi_gx_araddr  = 32'h4000_0000 | (gx_axi_araddr  & 32'h03FF_FFFF);
    assign m_axi_dma_awaddr = 32'h4000_0000 | (dma_axi_awaddr & 32'h03FF_FFFF);
    assign m_axi_dma_araddr = 32'h4000_0000 | (dma_axi_araddr & 32'h03FF_FFFF);

    assign s_axi_bresp = 2'b00;
    assign s_axi_rresp = 2'b00;

    // AXI4-Lite Write & Read FSM
    reg        aw_hold, w_hold;
    reg [13:0] aw_addr_lat;
    reg [31:0] w_data_lat;
    wire       axi_wr_fire = aw_hold && w_hold && !s_axi_bvalid;

    always @(posedge clk_gc or negedge rst_gc_n) begin
        if (!rst_gc_n) begin
            s_axi_awready      <= 1'b1;
            s_axi_wready       <= 1'b1;
            s_axi_bvalid       <= 1'b0;
            s_axi_arready      <= 1'b1;
            s_axi_rvalid       <= 1'b0;
            s_axi_rdata        <= 32'd0;
            aw_hold            <= 1'b0;
            w_hold             <= 1'b0;
            aw_addr_lat        <= 14'd0;
            w_data_lat         <= 32'd0;
            gc_run_en          <= 1'b0;
            di_host_read_done_r <= 1'b0;
            boot_pc_r          <= 32'h8000_3100;
            pad0_lo_r          <= 32'h0080_8080;
            pad0_hi_r          <= 32'h8080_0000;
            rom_addr_r         <= 16'd0;
            rom_load_we_r      <= 1'b0;
            rom_load_is_drom_r <= 1'b0;
            rom_load_addr_r    <= 12'd0;
            rom_load_data_r    <= 16'd0;
            font_load_we_r     <= 1'b0;
            font_load_addr_r   <= 12'd0;
            font_load_data_r   <= 32'd0;
            axi_err_sticky     <= 1'b0;
            gc_insns_cnt       <= 32'd0;
            aud_sample_cnt     <= 16'd0;
            aud_peak_abs       <= 16'd0;
            aud_fifo_wr_ptr    <= 11'd0;
            aud_fifo_rd_ptr    <= 11'd0;
            aud_fifo_cnt       <= 12'd0;
            aud_fifo_ovf       <= 8'd0;
            aud_fifo_byp1      <= 1'b0;
            aud_fifo_byp1_d    <= 32'd0;
            aud_fifo_byp2      <= 1'b0;
            aud_fifo_byp2_d    <= 32'd0;
            uart_wr_ptr        <= 6'd0;
            uart_rd_ptr        <= 6'd0;
        end else begin
            // Clear 1-cycle strobes
            di_host_read_done_r <= 1'b0;
            rom_load_we_r       <= 1'b0;
            font_load_we_r      <= 1'b0;

            if (dbg_retired) gc_insns_cnt <= gc_insns_cnt + 32'd1;
            if (audio_valid) begin
                aud_sample_cnt <= aud_sample_cnt + 16'd1;
                if (aud_abs_m > aud_peak_abs) aud_peak_abs <= aud_abs_m;
            end
            if (!gc_run_en) begin
                aud_fifo_wr_ptr <= 11'd0;
                aud_fifo_rd_ptr <= 11'd0;
                aud_fifo_cnt    <= 12'd0;
                aud_fifo_ovf    <= 8'd0;
                aud_fifo_byp1   <= 1'b0;
                aud_fifo_byp1_d <= 32'd0;
                aud_fifo_byp2   <= 1'b0;
                aud_fifo_byp2_d <= 32'd0;
            end else begin
                if (aud_fifo_push) begin
                    if (aud_fifo_can_push)
                        aud_fifo_wr_ptr <= aud_fifo_wr_ptr + 11'd1;
                    else
                        aud_fifo_ovf <= aud_fifo_ovf + 8'd1;
                end
                if (aud_fifo_pop)
                    aud_fifo_rd_ptr <= aud_fifo_rd_ptr + 11'd1;
                case ({aud_fifo_push && aud_fifo_can_push, aud_fifo_pop})
                    2'b10: aud_fifo_cnt <= aud_fifo_cnt + 12'd1;
                    2'b01: aud_fifo_cnt <= aud_fifo_cnt - 12'd1;
                    default: ;
                endcase
                if ((aud_fifo_cnt == 12'd0 && aud_fifo_push) ||
                    (aud_fifo_cnt == 12'd1 && aud_fifo_pop && aud_fifo_push)) begin
                    aud_fifo_byp1   <= 1'b1;
                    aud_fifo_byp1_d <= aud_pcm_word;
                    aud_fifo_byp2   <= 1'b0;
                end else begin
                    aud_fifo_byp1   <= 1'b0;
                    aud_fifo_byp2   <= aud_fifo_byp1 && !aud_fifo_pop;
                    aud_fifo_byp2_d <= aud_fifo_byp1_d;
                end
            end
            if ((m_axi_mem_bvalid && m_axi_mem_bresp != 2'b00) ||
                (m_axi_mem_rvalid && m_axi_mem_rresp != 2'b00) ||
                (m_axi_gx_bvalid  && m_axi_gx_bresp  != 2'b00) ||
                (m_axi_gx_rvalid  && m_axi_gx_rresp  != 2'b00) ||
                (m_axi_dma_bvalid && m_axi_dma_bresp != 2'b00) ||
                (m_axi_dma_rvalid && m_axi_dma_rresp != 2'b00))
                axi_err_sticky <= 1'b1;

            // Advance EXI UART ring buffer write pointer (storage written in reset-free DistRAM block above)
            if (uart_push)
                uart_wr_ptr <= uart_wr_ptr + 6'd1;

            // AXI4-Lite Write Capture
            if (s_axi_awvalid && s_axi_awready) begin
                aw_hold       <= 1'b1;
                aw_addr_lat   <= s_axi_awaddr;
                s_axi_awready <= 1'b0;
            end
            if (s_axi_wvalid && s_axi_wready) begin
                w_hold       <= 1'b1;
                w_data_lat   <= s_axi_wdata;
                s_axi_wready <= 1'b0;
            end
            if (s_axi_bvalid && s_axi_bready) begin
                s_axi_bvalid  <= 1'b0;
                s_axi_awready <= 1'b1;
                s_axi_wready  <= 1'b1;
            end

            if (axi_wr_fire) begin
                aw_hold      <= 1'b0;
                w_hold       <= 1'b0;
                s_axi_bvalid <= 1'b1;
                case (aw_addr_lat[7:2])
                    6'h01: begin // 0x04 REG_CTRL
                        gc_run_en <= w_data_lat[0];
                        if (!w_data_lat[0]) begin
                            gc_insns_cnt   <= 32'd0;
                            axi_err_sticky <= 1'b0;
                        end
                        if (w_data_lat[1]) di_host_read_done_r <= 1'b1;
                    end
                    6'h07: boot_pc_r <= w_data_lat;          // 0x1C REG_BOOT_PC
                    6'h0C: pad0_lo_r <= w_data_lat;          // 0x30 REG_PAD0_LO
                    6'h0D: pad0_hi_r <= w_data_lat;          // 0x34 REG_PAD0_HI
                    6'h10: rom_addr_r <= w_data_lat[15:0];   // 0x40 REG_ROM_LOAD_ADDR
                    6'h11: begin                             // 0x44 REG_ROM_LOAD_DATA (auto-inc!)
                        if (rom_addr_r[15:14] == 2'd2) begin
                            font_load_we_r   <= 1'b1;
                            font_load_addr_r <= rom_addr_r[11:0];
                            font_load_data_r <= w_data_lat;
                        end else begin
                            rom_load_we_r      <= 1'b1;
                            rom_load_is_drom_r <= rom_addr_r[14];
                            rom_load_addr_r    <= rom_addr_r[11:0];
                            rom_load_data_r    <= w_data_lat[15:0];
                        end
                        rom_addr_r[11:0] <= rom_addr_r[11:0] + 12'd1;
                    end
                    default: ;
                endcase
            end

            // AXI4-Lite Read Capture
            if (s_axi_arvalid && s_axi_arready) begin
                s_axi_arready <= 1'b0;
                s_axi_rvalid  <= 1'b1;
                case (s_axi_araddr[7:2])
                    6'h00: s_axi_rdata <= GC_MAGIC;
                    6'h01: s_axi_rdata <= {31'd0, gc_run_en};
                    6'h02: s_axi_rdata <= {stat_vi_frames, 10'd0, gc_core_rst_d1_n, (gc_axi_idle & dp_axi_idle_gc_sync[2]), gc_run_en, locked_dp, axi_err_sticky, di_host_read_req};
                    6'h03: s_axi_rdata <= dbg_pc;
                    6'h04: s_axi_rdata <= gc_insns_cnt;
                    6'h05: s_axi_rdata <= dbg_r3;
                    6'h06: s_axi_rdata <= {dbg_dsp_insns[15:0], dbg_dsp_pc};
                    6'h07: s_axi_rdata <= boot_pc_r;
                    6'h08: s_axi_rdata <= di_host_disc_off_words;
                    6'h09: s_axi_rdata <= di_host_mem_addr;
                    6'h0A: s_axi_rdata <= di_host_length;
                    6'h0C: s_axi_rdata <= pad0_lo_r;
                    6'h0D: s_axi_rdata <= pad0_hi_r;
                    6'h10: s_axi_rdata <= {16'd0, rom_addr_r};
                    6'h12: begin // 0x48 REG_UART_FIFO (pop on read!)
                        if (uart_has_data) begin
                            s_axi_rdata <= {23'd0, 1'b1, uart_rd_byte};
                            uart_rd_ptr <= uart_rd_ptr + 6'd1;
                        end else begin
                            s_axi_rdata <= 32'd0;
                        end
                    end
                    6'h13: s_axi_rdata <= {16'(GC_CLK_MHZ), 8'(GC_TB_CLK_DIV), 8'(GC_VI_PIX_DIV)}; // 0x4C REG_CLK_INFO
                    6'h14: s_axi_rdata <= {stat_vi_w, stat_vi_h};
                    6'h15: s_axi_rdata <= stat_vi_crc;
                    6'h16: begin // 0x58 REG_DBG_AUDIO (read clears peak!)
                        s_axi_rdata  <= {aud_peak_abs, aud_sample_cnt};
                        aud_peak_abs <= 16'd0;
                    end
                    6'h17: s_axi_rdata <= (aud_fifo_cnt != 12'd0) ? aud_fifo_head : 32'd0; // 0x5C REG_AUD_FIFO_DATA
                    6'h18: s_axi_rdata <= {7'd0, aud_fifo_ovf, audio_rate_32k, 4'd0, aud_fifo_cnt}; // 0x60 REG_AUD_FIFO_STAT
                    6'h19: s_axi_rdata <= dbg_gx_stat;    // 0x64 REG_DBG_GX_STAT
                    6'h1A: s_axi_rdata <= dbg_cp_rptr;    // 0x68 REG_DBG_CP_RPTR
                    6'h1B: s_axi_rdata <= dbg_cp_wptr;    // 0x6C REG_DBG_CP_WPTR
                    6'h1C: s_axi_rdata <= dbg_pe_stat;    // 0x70 REG_DBG_PE_STAT
                    6'h1D: s_axi_rdata <= dbg_gx_tri_cnt; // 0x74 REG_DBG_GX_TRI_CNT
                    6'h1E: s_axi_rdata <= dbg_gx_bp_cnt;  // 0x78 REG_DBG_GX_BP_CNT
                    6'h1F: s_axi_rdata <= dbg_mi_stat;    // 0x7C REG_DBG_MI_STAT
                    default: s_axi_rdata <= 32'd0;
                endcase
            end else if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid  <= 1'b0;
                s_axi_arready <= 1'b1;
            end
        end
    end

    // =========================================================================
    // 3. Phase 16 AXI4-Safe Soft-Reset Quiesce Sequencer + GameCube Console
    //    Never deassert u_gamecube.rst_n mid-AXI4-burst on HP0/HP2/HP3!
    // =========================================================================
    typedef enum logic [1:0] {
        GC_RST_HELD,
        GC_RUNNING,
        GC_QUIESCE
    } gc_rst_st_t;

    gc_rst_st_t  gc_rst_st;
    always_ff @(posedge clk_gc or negedge rst_gc_n) begin
        if (!rst_gc_n) dp_axi_idle_gc_sync <= 3'b111;
        else           dp_axi_idle_gc_sync <= {dp_axi_idle_gc_sync[1:0], dp_axi_idle};
    end
    logic        gc_axi_quiesce;

    // Dedicated registered reset outputs per top-level subsystem distributed from bd_top:
    //   - gc_core_rst_sync_n -> u_gamecube.rst_n (eliminates combinational LUT2 on rst_gc_n & gc_core_rst_n!)
    //   - dp_gc_rst_sync_n   -> u_dp_scaler.rst_gc_n (isolates clk_gc telemetry/CDC reset from AXI-Lite regs)
    //   - gc_core_rst_d1_n   -> bd_top status & quiesce guard (keeps gc_core_rst_sync_n free of non-reset loads)
    (* KEEP = "TRUE", SHREG_EXTRACT = "no" *) logic gc_core_rst_sync_n;
    (* KEEP = "TRUE", SHREG_EXTRACT = "no" *) logic dp_gc_rst_sync_n;

    always_ff @(posedge clk_gc or negedge rst_gc_n) begin
        if (!rst_gc_n) begin
            gc_core_rst_d1_n   <= 1'b0;
            gc_core_rst_sync_n <= 1'b0;
            dp_gc_rst_sync_n   <= 1'b0;
        end else begin
            gc_core_rst_d1_n   <= gc_core_rst_n;
            gc_core_rst_sync_n <= gc_core_rst_n;
            dp_gc_rst_sync_n   <= 1'b1;
        end
    end

    always_ff @(posedge clk_gc or negedge rst_gc_n) begin
        if (!rst_gc_n) begin
            gc_rst_st      <= GC_RST_HELD;
            gc_core_rst_n  <= 1'b0;
            gc_axi_quiesce <= 1'b0;
        end else begin
            case (gc_rst_st)
                GC_RST_HELD: begin
                    gc_core_rst_n  <= 1'b0;
                    gc_axi_quiesce <= 1'b0;
                    // Wait until registered reset pipeline has asserted low before allowing restart
                    if (gc_run_en && !gc_core_rst_d1_n) begin
                        gc_core_rst_n <= 1'b1;
                        gc_rst_st     <= GC_RUNNING;
                    end
                end
                GC_RUNNING: begin
                    gc_core_rst_n  <= 1'b1;
                    gc_axi_quiesce <= 1'b0;
                    if (!gc_run_en) begin
                        gc_axi_quiesce <= 1'b1;
                        gc_rst_st      <= GC_QUIESCE;
                    end
                end
                GC_QUIESCE: begin
                    gc_core_rst_n  <= 1'b1;
                    gc_axi_quiesce <= 1'b1;
                    if (gc_axi_idle) begin
                        gc_core_rst_n  <= 1'b0;
                        // Keep gc_axi_quiesce asserted for the 1-cycle reset pipeline drain
                        gc_axi_quiesce <= 1'b1;
                        gc_rst_st      <= GC_RST_HELD;
                    end
                end
                default: begin
                    gc_core_rst_n  <= 1'b0;
                    gc_axi_quiesce <= 1'b0;
                    gc_rst_st      <= GC_RST_HELD;
                end
            endcase
        end
    end

    gamecube_top #(
        .RESET_PC       (32'h8000_3100),
        .DDR_BASE_ADDR  (32'h4000_0000),
        .ARAM_BASE_ADDR (32'h4200_0000),
        .VI_PIX_DIV     (GC_VI_PIX_DIV),    // Exact 27.000 MHz 480p pixel clock (81/3, 108/4, 135/5, 162/6)
        .AI_DIV_48KHZ    (GC_AI_DIV_48KHZ),    // Exact 48,000.000 Hz audio tick across 81/108/135/162 MHz
        .AI_DIV_32KHZ    (GC_AI_DIV_32KHZ),    // Exact 32,000.000 Hz audio tick across 81/108/135/162 MHz
        .AI_FRAC_EN      (GC_AI_FRAC_EN),
        .AI_FRAC_48K_NUM (GC_AI_FRAC_48K_NUM),
        .AI_FRAC_32K_NUM (GC_AI_FRAC_32K_NUM),
        .TB_CLK_DIV     (GC_TB_CLK_DIV),    // Exact 40.5 MHz Timebase (81/2, 108:8/3, 135:10/3, 162/4)
        .RTC_CLK_DIV     (GC_RTC_CLK_DIV),   // Exact 1.000000 Hz RTC (28b rtc_div in flipper_exi_dma)
        .ENABLE_VI_DMA   (1'b0),             // HP1 DP scaler reads XFB directly; eliminates 91.4% HP2 lock!
        .ENABLE_PL_GEKKO (ENABLE_PL_GEKKO),
        .AXI_PROT        (AXI_PROT),
        .AXI_CACHE       (AXI_CACHE)
    ) u_gamecube (
        .clk                    (clk_gc),
        .rst_n                  (gc_core_rst_sync_n),
        .cpu_enable             (gc_run_en && !gc_axi_quiesce && gc_core_rst_d1_n),
        .boot_pc                (boot_pc_r),

        .m_axi_awid             (m_axi_mem_awid),
        .m_axi_awaddr           (gc_axi_awaddr),
        .m_axi_awlen            (m_axi_mem_awlen),
        .m_axi_awsize           (m_axi_mem_awsize),
        .m_axi_awburst          (m_axi_mem_awburst),
        .m_axi_awcache          (m_axi_mem_awcache),
        .m_axi_awprot           (m_axi_mem_awprot),
        .m_axi_awvalid          (m_axi_mem_awvalid),
        .m_axi_awready          (m_axi_mem_awready),
        .m_axi_wdata            (m_axi_mem_wdata),
        .m_axi_wstrb            (m_axi_mem_wstrb),
        .m_axi_wlast            (m_axi_mem_wlast),
        .m_axi_wvalid           (m_axi_mem_wvalid),
        .m_axi_wready           (m_axi_mem_wready),
        .m_axi_bid              (m_axi_mem_bid),
        .m_axi_bresp            (m_axi_mem_bresp),
        .m_axi_bvalid           (m_axi_mem_bvalid),
        .m_axi_bready           (m_axi_mem_bready),
        .m_axi_arid             (m_axi_mem_arid),
        .m_axi_araddr           (gc_axi_araddr),
        .m_axi_arlen            (m_axi_mem_arlen),
        .m_axi_arsize           (m_axi_mem_arsize),
        .m_axi_arburst          (m_axi_mem_arburst),
        .m_axi_arcache          (m_axi_mem_arcache),
        .m_axi_arprot           (m_axi_mem_arprot),
        .m_axi_arvalid          (m_axi_mem_arvalid),
        .m_axi_arready          (m_axi_mem_arready),
        .m_axi_rid              (m_axi_mem_rid),
        .m_axi_rresp            (m_axi_mem_rresp),
        .m_axi_rdata            (m_axi_mem_rdata),
        .m_axi_rlast            (m_axi_mem_rlast),
        .m_axi_rvalid           (m_axi_mem_rvalid),
        .m_axi_rready           (m_axi_mem_rready),
        .m_axi_gx_awid          (m_axi_gx_awid),
        .m_axi_gx_awaddr        (gx_axi_awaddr),
        .m_axi_gx_awlen         (m_axi_gx_awlen),
        .m_axi_gx_awsize        (m_axi_gx_awsize),
        .m_axi_gx_awburst       (m_axi_gx_awburst),
        .m_axi_gx_awcache       (m_axi_gx_awcache),
        .m_axi_gx_awprot        (m_axi_gx_awprot),
        .m_axi_gx_awvalid       (m_axi_gx_awvalid),
        .m_axi_gx_awready       (m_axi_gx_awready),
        .m_axi_gx_wdata         (m_axi_gx_wdata),
        .m_axi_gx_wstrb         (m_axi_gx_wstrb),
        .m_axi_gx_wlast         (m_axi_gx_wlast),
        .m_axi_gx_wvalid        (m_axi_gx_wvalid),
        .m_axi_gx_wready        (m_axi_gx_wready),
        .m_axi_gx_bid           (m_axi_gx_bid),
        .m_axi_gx_bresp         (m_axi_gx_bresp),
        .m_axi_gx_bvalid        (m_axi_gx_bvalid),
        .m_axi_gx_bready        (m_axi_gx_bready),
        .m_axi_gx_arid          (m_axi_gx_arid),
        .m_axi_gx_araddr        (gx_axi_araddr),
        .m_axi_gx_arlen         (m_axi_gx_arlen),
        .m_axi_gx_arsize        (m_axi_gx_arsize),
        .m_axi_gx_arburst       (m_axi_gx_arburst),
        .m_axi_gx_arcache       (m_axi_gx_arcache),
        .m_axi_gx_arprot        (m_axi_gx_arprot),
        .m_axi_gx_arvalid       (m_axi_gx_arvalid),
        .m_axi_gx_arready       (m_axi_gx_arready),
        .m_axi_gx_rid           (m_axi_gx_rid),
        .m_axi_gx_rresp         (m_axi_gx_rresp),
        .m_axi_gx_rdata         (m_axi_gx_rdata),
        .m_axi_gx_rlast         (m_axi_gx_rlast),
        .m_axi_gx_rvalid        (m_axi_gx_rvalid),
        .m_axi_gx_rready        (m_axi_gx_rready),
        .m_axi_dma_awid         (m_axi_dma_awid),
        .m_axi_dma_awaddr       (dma_axi_awaddr),
        .m_axi_dma_awlen        (m_axi_dma_awlen),
        .m_axi_dma_awsize       (m_axi_dma_awsize),
        .m_axi_dma_awburst      (m_axi_dma_awburst),
        .m_axi_dma_awcache      (m_axi_dma_awcache),
        .m_axi_dma_awprot       (m_axi_dma_awprot),
        .m_axi_dma_awvalid      (m_axi_dma_awvalid),
        .m_axi_dma_awready      (m_axi_dma_awready),
        .m_axi_dma_wdata        (m_axi_dma_wdata),
        .m_axi_dma_wstrb        (m_axi_dma_wstrb),
        .m_axi_dma_wlast        (m_axi_dma_wlast),
        .m_axi_dma_wvalid       (m_axi_dma_wvalid),
        .m_axi_dma_wready       (m_axi_dma_wready),
        .m_axi_dma_bid          (m_axi_dma_bid),
        .m_axi_dma_bresp        (m_axi_dma_bresp),
        .m_axi_dma_bvalid       (m_axi_dma_bvalid),
        .m_axi_dma_bready       (m_axi_dma_bready),
        .m_axi_dma_arid         (m_axi_dma_arid),
        .m_axi_dma_araddr       (dma_axi_araddr),
        .m_axi_dma_arlen        (m_axi_dma_arlen),
        .m_axi_dma_arsize       (m_axi_dma_arsize),
        .m_axi_dma_arburst      (m_axi_dma_arburst),
        .m_axi_dma_arcache      (m_axi_dma_arcache),
        .m_axi_dma_arprot       (m_axi_dma_arprot),
        .m_axi_dma_arvalid      (m_axi_dma_arvalid),
        .m_axi_dma_arready      (m_axi_dma_arready),
        .m_axi_dma_rid          (m_axi_dma_rid),
        .m_axi_dma_rresp        (m_axi_dma_rresp),
        .m_axi_dma_rdata        (m_axi_dma_rdata),
        .m_axi_dma_rlast        (m_axi_dma_rlast),
        .m_axi_dma_rvalid       (m_axi_dma_rvalid),
        .m_axi_dma_rready       (m_axi_dma_rready),

        .vid_pix_ce             (vid_pix_ce),
        .vid_r                  (vid_r),
        .vid_g                  (vid_g),
        .vid_b                  (vid_b),
        .vid_hsync              (vid_hsync),
        .vid_vsync              (vid_vsync),
        .vid_de                 (vid_de),
        .vid_x                  (vid_x),
        .vid_y                  (vid_y),
        .vid_frame_done         (vid_frame_done),
        .vi_xfb_en              (vi_xfb_en),
        .vi_xfb_tfbl            (vi_xfb_tfbl),
        .vi_xfb_bfbl            (vi_xfb_bfbl),
        .vi_xfb_stride          (vi_xfb_stride),
        .vi_xfb_weave           (vi_xfb_weave),
        .vi_xfb_dbl             (vi_xfb_dbl),

        .pad0_connected         (1'b1),
        .pad0_buttons           (pad0_lo_r[31:16]),
        .pad0_stick_x           (pad0_lo_r[15:8]),
        .pad0_stick_y           (pad0_lo_r[7:0]),
        .pad0_cstick_x          (pad0_hi_r[31:24]),
        .pad0_cstick_y          (pad0_hi_r[23:16]),
        .pad0_trig_l            (pad0_hi_r[15:8]),
        .pad0_trig_r            (pad0_hi_r[7:0]),

        .di_host_read_req       (di_host_read_req),
        .di_host_disc_off_words (di_host_disc_off_words),
        .di_host_mem_addr       (di_host_mem_addr),
        .di_host_length         (di_host_length),
        .di_host_read_done      (di_host_read_done_r),

        .uart_valid             (uart_valid),
        .uart_char              (uart_char),

        .audio_valid            (audio_valid),
        .audio_rate_32k         (audio_rate_32k),
        .audio_l                (audio_l),
        .audio_r                (audio_r),

        .rom_load_we            (rom_load_we_r),
        .rom_load_is_drom       (rom_load_is_drom_r),
        .rom_load_addr          (rom_load_addr_r),
        .rom_load_data          (rom_load_data_r),
        .font_load_we           (font_load_we_r),
        .font_load_addr         (font_load_addr_r),
        .font_load_data         (font_load_data_r),

        .dbg_dsp_pc             (dbg_dsp_pc),
        .dbg_dsp_insns          (dbg_dsp_insns),
        .dbg_pc                 (dbg_pc),
        .dbg_insn               (dbg_insn),
        .dbg_retired            (dbg_retired),
        .dbg_r3                 (dbg_r3),
        .dbg_r4                 (dbg_r4),
        .dbg_r5                 (dbg_r5),
        .dbg_halted             (dbg_halted),
        .axi_quiesce            (gc_axi_quiesce),
        .axi_idle               (gc_axi_idle),
        .dbg_gx_stat            (dbg_gx_stat),
        .dbg_cp_rptr            (dbg_cp_rptr),
        .dbg_cp_wptr            (dbg_cp_wptr),
        .dbg_pe_stat            (dbg_pe_stat),
        .dbg_gx_tri_cnt         (dbg_gx_tri_cnt),
        .dbg_gx_bp_cnt          (dbg_gx_bp_cnt),
        .dbg_mi_stat            (dbg_mi_stat),
        .dbg_tex_l2_hits        (),
        .dbg_tex_l2_misses      (),
        .ps_axi_awready         (),
        .ps_axi_wready          (),
        .ps_axi_bresp           (),
        .ps_axi_bvalid          (),
        .ps_axi_arready         (),
        .ps_axi_rdata           (),
        .ps_axi_rresp           (),
        .ps_axi_rvalid          (),
        .ps_irq_out             ()
    );

    // =========================================================================
    // 4. Zero-URAM 640x480p -> 1920x1080p60 DP Live Video + 48 kHz DP Live Audio
    // =========================================================================
    kv260_gc_dp_scaler u_dp_scaler (
        .clk_gc         (clk_gc),
        .rst_gc_n       (dp_gc_rst_sync_n),
        .vi_pix_ce      (vid_pix_ce),
        .vi_hsync       (vid_hsync),
        .vi_vsync       (vid_vsync),
        .vi_de          (vid_de),
        .vi_x           (vid_x),
        .vi_y           (vid_y),
        .vi_r           (vid_r),
        .vi_g           (vid_g),
        .vi_b           (vid_b),
        .vi_xfb_en      (vi_xfb_en),
        .vi_xfb_tfbl    (vi_xfb_tfbl),
        .vi_xfb_bfbl    (vi_xfb_bfbl),
        .vi_xfb_stride  (vi_xfb_stride),
        .vi_xfb_weave   (vi_xfb_weave),
        .vi_xfb_dbl     (vi_xfb_dbl),
        .aud_valid      (audio_valid),
        .aud_l          (audio_l),
        .aud_r          (audio_r),
        .clk_dp         (clk_dp),
        .rst_dp         (rst_dp),
        .dp_hsync       (dp_live_video_in_hsync),
        .dp_vsync       (dp_live_video_in_vsync),
        .dp_de          (dp_live_video_in_de),
        .dp_pixel1      (dp_live_video_in_pixel1),
        .m_axi_dp_arid    (m_axi_dp_arid),
        .m_axi_dp_araddr  (dp_axi_araddr),
        .m_axi_dp_arlen   (m_axi_dp_arlen),
        .m_axi_dp_arsize  (m_axi_dp_arsize),
        .m_axi_dp_arburst (m_axi_dp_arburst),
        .m_axi_dp_arcache (m_axi_dp_arcache),
        .m_axi_dp_arprot  (m_axi_dp_arprot),
        .m_axi_dp_arvalid (m_axi_dp_arvalid),
        .m_axi_dp_arready (m_axi_dp_arready),
        .m_axi_dp_rid     (m_axi_dp_rid),
        .m_axi_dp_rresp   (m_axi_dp_rresp),
        .m_axi_dp_rdata   (m_axi_dp_rdata),
        .m_axi_dp_rlast   (m_axi_dp_rlast),
        .m_axi_dp_rvalid  (m_axi_dp_rvalid),
        .m_axi_dp_rready  (m_axi_dp_rready),
        .clk_aud        (clk_aud),
        .rst_aud        (rst_aud),
        .dp_aud_tdata   (dp_s_axis_audio_tdata),
        .dp_aud_tid     (dp_s_axis_audio_tid),
        .dp_aud_tvalid  (dp_s_axis_audio_tvalid),
        .dp_aud_tready  (dp_s_axis_audio_tready),
        .stat_vi_frames (stat_vi_frames),
        .stat_vi_w      (stat_vi_w),
        .stat_vi_h      (stat_vi_h),
        .stat_vi_crc    (stat_vi_crc),
        .dp_quiesce     (~gc_run_en),
        .dp_axi_idle    (dp_axi_idle)
    );
endmodule
