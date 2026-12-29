// gamecube_top.sv — Top-Level 100% PL FPGA Nintendo GameCube (DOL-001) for AMD Kria KV260
// Integrates:
//   - IBM Gekko PPC750CXe CPU + IEEE-754 FPU/Paired-Singles + 16 KB Locked Cache + 128B WGP
//   - Flipper MMIO Crossbar: CP, PE, VI, PI, MI, DSP (stub), DI, SI, EXI, AI (stub)
//   - Flipper GX 56-URAM288 Native 640x528x48b On-Chip EFB + Z24 Rasterizer + YUY2 Copy Engine
//   - Flipper MI Multi-Master 64-bit AXI4 MEM1 Controller (ZynqMP HP0 compatible)
//   - Flipper VI Real YUY2 -> BT.601 RGB888 640x480p Video Output
`timescale 1ns / 1ps

module gamecube_top
    import gc_types_pkg::*;
#(
    parameter logic [31:0] RESET_PC      = 32'h8000_3100,
    parameter logic [31:0] DDR_BASE_ADDR  = 32'h4000_0000,
    parameter logic [31:0] ARAM_BASE_ADDR  = 32'h4200_0000,
    parameter logic [31:0] MCARD_BASE_ADDR = 32'h4300_0000,
    parameter int          VI_PIX_DIV      = 3,          // 81 MHz / 3 = 27.000 MHz (108 MHz / 4 = 27.000 MHz)
    parameter int          AI_DIV_48KHZ    = 1687,       // 81:1687.5, 108:2250, 135:2812.5, 162:3375 exact
    parameter int          AI_DIV_32KHZ    = 2531,       // 81:2531.25, 108:3375, 135:4218.75, 162:5062.5 exact
    parameter bit          AI_FRAC_EN      = 1'b1,       // 0 only for 108 MHz exact integer; 1 otherwise
    parameter int          AI_FRAC_48K_NUM = 2,          // +N/4 cycles for 48 kHz
    parameter int          AI_FRAC_32K_NUM = 1,          // +N/4 cycles for 32 kHz
    parameter int          TB_CLK_DIV      = 2,          // 81 MHz / 2 = 40.5 MHz (108 MHz / 3 = 36.0 MHz)
    parameter int          RTC_CLK_DIV     = 81_000_000, // 1.000000 Hz RTC tick divider
    parameter bit          ENABLE_VI_DMA   = 1'b1,       // 0 on KV260 (HP1 DP scaler reads XFB; eliminates 91.4% HP2 lock)
    parameter bit          ENABLE_PL_GEKKO = 1'b1,       // 1 = 100% PL Gekko+L2 (default); 0 = Hybrid PS Cortex-A53 bridge
    parameter logic [2:0]  AXI_PROT        = ENABLE_PL_GEKKO ? 3'b000 : 3'b010,
    parameter logic [3:0]  AXI_CACHE       = ENABLE_PL_GEKKO ? 4'b0011 : 4'b1111
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        cpu_enable,
    input  logic [31:0] boot_pc,

    // 64-bit AXI4 Master for 24 MB MEM1 (KV260 ZynqMP HP0)
    output logic [3:0]  m_axi_awid,
    output logic [31:0] m_axi_awaddr,
    output logic [7:0]  m_axi_awlen,
    output logic [2:0]  m_axi_awsize,
    output logic [1:0]  m_axi_awburst,
    output logic [3:0]  m_axi_awcache,
    output logic [2:0]  m_axi_awprot,
    output logic        m_axi_awvalid,
    input  logic        m_axi_awready,

    output logic [63:0] m_axi_wdata,
    output logic [7:0]  m_axi_wstrb,
    output logic        m_axi_wlast,
    output logic        m_axi_wvalid,
    input  logic        m_axi_wready,

    input  logic [3:0]  m_axi_bid,
    input  logic [1:0]  m_axi_bresp,
    input  logic        m_axi_bvalid,
    output logic        m_axi_bready,

    output logic [3:0]  m_axi_arid,
    output logic [31:0] m_axi_araddr,
    output logic [7:0]  m_axi_arlen,
    output logic [2:0]  m_axi_arsize,
    output logic [1:0]  m_axi_arburst,
    output logic [3:0]  m_axi_arcache,
    output logic [2:0]  m_axi_arprot,
    output logic        m_axi_arvalid,
    input  logic        m_axi_arready,

    input  logic [3:0]  m_axi_rid,
    input  logic [1:0]  m_axi_rresp,
    input  logic [63:0] m_axi_rdata,
    input  logic        m_axi_rlast,
    input  logic        m_axi_rvalid,
    output logic        m_axi_rready,

    // 64-bit AXI4 Master for Flipper GX + VI (KV260 ZynqMP HP2)
    output logic [3:0]  m_axi_gx_awid,
    output logic [31:0] m_axi_gx_awaddr,
    output logic [7:0]  m_axi_gx_awlen,
    output logic [2:0]  m_axi_gx_awsize,
    output logic [1:0]  m_axi_gx_awburst,
    output logic [3:0]  m_axi_gx_awcache,
    output logic [2:0]  m_axi_gx_awprot,
    output logic        m_axi_gx_awvalid,
    input  logic        m_axi_gx_awready,
    output logic [63:0] m_axi_gx_wdata,
    output logic [7:0]  m_axi_gx_wstrb,
    output logic        m_axi_gx_wlast,
    output logic        m_axi_gx_wvalid,
    input  logic        m_axi_gx_wready,
    input  logic [3:0]  m_axi_gx_bid,
    input  logic [1:0]  m_axi_gx_bresp,
    input  logic        m_axi_gx_bvalid,
    output logic        m_axi_gx_bready,
    output logic [3:0]  m_axi_gx_arid,
    output logic [31:0] m_axi_gx_araddr,
    output logic [7:0]  m_axi_gx_arlen,
    output logic [2:0]  m_axi_gx_arsize,
    output logic [1:0]  m_axi_gx_arburst,
    output logic [3:0]  m_axi_gx_arcache,
    output logic [2:0]  m_axi_gx_arprot,
    output logic        m_axi_gx_arvalid,
    input  logic        m_axi_gx_arready,
    input  logic [3:0]  m_axi_gx_rid,
    input  logic [1:0]  m_axi_gx_rresp,
    input  logic [63:0] m_axi_gx_rdata,
    input  logic        m_axi_gx_rlast,
    input  logic        m_axi_gx_rvalid,
    output logic        m_axi_gx_rready,

    // 64-bit AXI4 Master for DSP/ARAM/AI/DI/MemCard (KV260 ZynqMP HP3)
    output logic [3:0]  m_axi_dma_awid,
    output logic [31:0] m_axi_dma_awaddr,
    output logic [7:0]  m_axi_dma_awlen,
    output logic [2:0]  m_axi_dma_awsize,
    output logic [1:0]  m_axi_dma_awburst,
    output logic [3:0]  m_axi_dma_awcache,
    output logic [2:0]  m_axi_dma_awprot,
    output logic        m_axi_dma_awvalid,
    input  logic        m_axi_dma_awready,
    output logic [63:0] m_axi_dma_wdata,
    output logic [7:0]  m_axi_dma_wstrb,
    output logic        m_axi_dma_wlast,
    output logic        m_axi_dma_wvalid,
    input  logic        m_axi_dma_wready,
    input  logic [3:0]  m_axi_dma_bid,
    input  logic [1:0]  m_axi_dma_bresp,
    input  logic        m_axi_dma_bvalid,
    output logic        m_axi_dma_bready,
    output logic [3:0]  m_axi_dma_arid,
    output logic [31:0] m_axi_dma_araddr,
    output logic [7:0]  m_axi_dma_arlen,
    output logic [2:0]  m_axi_dma_arsize,
    output logic [1:0]  m_axi_dma_arburst,
    output logic [3:0]  m_axi_dma_arcache,
    output logic [2:0]  m_axi_dma_arprot,
    output logic        m_axi_dma_arvalid,
    input  logic        m_axi_dma_arready,
    input  logic [3:0]  m_axi_dma_rid,
    input  logic [1:0]  m_axi_dma_rresp,
    input  logic [63:0] m_axi_dma_rdata,
    input  logic        m_axi_dma_rlast,
    input  logic        m_axi_dma_rvalid,
    output logic        m_axi_dma_rready,

    // RGB888 + Sync Video Output (640x480p -> KV260 DP Live Video)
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
    output logic        vi_xfb_en,
    output logic [24:0] vi_xfb_tfbl,
    output logic [24:0] vi_xfb_bfbl,
    output logic [15:0] vi_xfb_stride,
    output logic        vi_xfb_weave,
    output logic        vi_xfb_dbl,

    // GameCube Controller Port 0 Input (from PS USB HID bridge)
    input  logic        pad0_connected,
    input  logic [15:0] pad0_buttons,
    input  logic [7:0]  pad0_stick_x,
    input  logic [7:0]  pad0_stick_y,
    input  logic [7:0]  pad0_cstick_x,
    input  logic [7:0]  pad0_cstick_y,
    input  logic [7:0]  pad0_trig_l,
    input  logic [7:0]  pad0_trig_r,

    // DVD Host Block-Storage Bridge (PS SD/ISO DMA)
    output logic        di_host_read_req,
    output logic [31:0] di_host_disc_off_words,
    output logic [31:0] di_host_mem_addr,
    output logic [31:0] di_host_length,
    input  logic        di_host_read_done,

    // EXI Ch0 Dev1 Debug UART Output
    output logic        uart_valid,
    output logic [7:0]  uart_char,

    // 48/32 kHz Stereo 16-bit Signed PCM Audio Output (from 100% PL Flipper DSP + AI)
    output logic        audio_valid,
    output logic        audio_rate_32k,
    output logic signed [15:0] audio_l,
    output logic signed [15:0] audio_r,

    // Runtime DSP IROM/DROM & EXI IPL Western Font Preloaders
    input  logic        rom_load_we,
    input  logic        rom_load_is_drom,
    input  logic [11:0] rom_load_addr,
    input  logic [15:0] rom_load_data,
    input  logic        font_load_we,
    input  logic [11:0] font_load_addr,
    input  logic [31:0] font_load_data,

    // DSP Debug Telemetry
    output logic [15:0] dbg_dsp_pc,
    output logic [31:0] dbg_dsp_insns,

    // CPU Telemetry / Shift-Left Verification
    output logic [31:0] dbg_pc,
    output logic [31:0] dbg_insn,
    output logic        dbg_retired,
    output logic [31:0] dbg_r3,
    output logic [31:0] dbg_r4,
    output logic [31:0] dbg_r5,
    output logic        dbg_halted,

    // Phase 16 AXI4 Soft-Reset Quiesce & Live GX/PE/CP/MI Debug Telemetry
    input  logic        axi_quiesce = 1'b0,
    output logic        axi_idle,
    output logic [31:0] dbg_gx_stat,
    output logic [31:0] dbg_cp_rptr,
    output logic [31:0] dbg_cp_wptr,
    output logic [31:0] dbg_pe_stat,
    output logic [31:0] dbg_gx_tri_cnt,
    output logic [31:0] dbg_gx_bp_cnt,
    output logic [31:0] dbg_mi_stat,
    output logic [31:0] dbg_tex_l2_hits,
    output logic [31:0] dbg_tex_l2_misses,

    // Hybrid PS-Gekko AXI4-Lite Bridge Slave (active only when ENABLE_PL_GEKKO == 1'b0)
    input  logic [19:0] ps_axi_awaddr  = 20'd0,
    input  logic        ps_axi_awvalid = 1'b0,
    output logic        ps_axi_awready,
    input  logic [31:0] ps_axi_wdata   = 32'd0,
    input  logic [3:0]  ps_axi_wstrb   = 4'd0,
    input  logic        ps_axi_wvalid  = 1'b0,
    output logic        ps_axi_wready,
    output logic [1:0]  ps_axi_bresp,
    output logic        ps_axi_bvalid,
    input  logic        ps_axi_bready  = 1'b0,
    input  logic [19:0] ps_axi_araddr  = 20'd0,
    input  logic        ps_axi_arvalid = 1'b0,
    output logic        ps_axi_arready,
    output logic [31:0] ps_axi_rdata,
    output logic [1:0]  ps_axi_rresp,
    output logic        ps_axi_rvalid,
    input  logic        ps_axi_rready  = 1'b0,
    output logic        ps_irq_out
);

    // -------------------------------------------------------------------------
    // Internal Interconnect Wires & Phase 16 Debug Telemetry Taps
    // -------------------------------------------------------------------------
    logic [4:0]  dbg_cp_pst, dbg_efb_st, dbg_tex_st;
    logic [7:0]  dbg_xf_st, dbg_cp_cr;
    logic [3:0]  dbg_tev_st, dbg_pe_icr, mi_dbg_cpu_b_cnt;
    logic [2:0]  dbg_pend_flags, mi_dbg_cpu_st, mi_dbg_gx_st;
    logic        dbg_dl_active, dbg_tri_vreg;
    logic [24:0] dbg_cp_rptr_w, dbg_cp_wptr_w;
    logic [15:0] dbg_pe_finish_cnt;
    logic        cpu_bus_req, cpu_bus_we, cpu_bus_cached, cpu_bus_is_inst, cpu_bus_ready;
    logic [2:0]  cpu_bus_size;
    logic [31:0] cpu_bus_addr, cpu_bus_wdata, cpu_bus_rdata;
    logic        cpu_inval_en;
    logic [24:0] cpu_inval_addr;
    logic        l2_ic_burst_valid;
    logic [1:0]  l2_ic_burst_idx;
    logic [63:0] l2_ic_burst_data64;
    logic        l2_di_ic_inval_en, l2_di_ic_inval_all;
    logic [24:5] l2_di_ic_inval_addr;

    logic        wgp_wr_en, wgp_wr_ready, wgp_flush, wgp_burst32;
    logic [2:0]  wgp_wr_size;
    logic [31:0] wgp_wr_data;
    logic [7:0]  wgp_level;
    logic        wgp_cp_valid, wgp_cp_ready;
    logic [7:0]  wgp_cp_byte;

    logic        cpu_ext_irq;
    logic        irq_di, irq_si, irq_exi, irq_ai, irq_dsp, irq_mi, irq_vi, irq_pe_token, irq_pe_finish, irq_cp;
    logic        pi_fifo_reset_pulse;
    logic [31:0] pi_fifo_base_out, pi_fifo_end_out, pi_fifo_wptr_out;

    // -------------------------------------------------------------------------
    // IBM Gekko PPC750CXe CPU
    // -------------------------------------------------------------------------
    logic        l2_snoop_inval;
    logic [24:0] l2_snoop_addr;
    logic        l2_wr_posted;
    logic        wgp_not_empty;
    logic        di_cache_inval_req, di_cache_inval_done;
    logic [24:0] di_cache_inval_addr, di_cache_inval_len;

    logic gx_idle_bridge;

    generate
        if (ENABLE_PL_GEKKO) begin : gen_pl_gekko
            gekko_cpu #(
                .RESET_PC   (RESET_PC),
                .TB_CLK_DIV (TB_CLK_DIV)
            ) u_gekko (
                .clk          (clk),
                .rst_n        (rst_n),
                .cpu_enable   (cpu_enable),
                .boot_pc      (boot_pc),
                .ext_irq      (cpu_ext_irq),
                .bus_req      (cpu_bus_req),
                .bus_we       (cpu_bus_we),
                .bus_size     (cpu_bus_size),
                .bus_addr         (cpu_bus_addr),
                .bus_cached       (cpu_bus_cached),
                .bus_is_inst      (cpu_bus_is_inst),
                .cache_inval_en   (cpu_inval_en),
                .cache_inval_addr (cpu_inval_addr),
                .dma_snoop_en     (l2_snoop_inval),
                .dma_snoop_addr   (l2_snoop_addr),
                .cache_inval_all  (l2_di_ic_inval_all),
                .di_ic_inval_en   (l2_di_ic_inval_en),
                .di_ic_inval_addr (l2_di_ic_inval_addr),
                .ic_burst_valid   (l2_ic_burst_valid),
                .ic_burst_idx     (l2_ic_burst_idx),
                .ic_burst_data64  (l2_ic_burst_data64),
                .l2_wr_posted     (l2_wr_posted),
                .bus_wdata        (cpu_bus_wdata),
                .bus_ready    (cpu_bus_ready),
                .bus_rdata    (cpu_bus_rdata),
                .wgp_wr_en    (wgp_wr_en),
                .wgp_wr_size  (wgp_wr_size),
                .wgp_wr_data  (wgp_wr_data),
                .wgp_wr_ready (wgp_wr_ready),
                .wgp_not_empty(wgp_not_empty),
                .wgp_flush    (wgp_flush),
                .dbg_pc       (dbg_pc),
                .dbg_insn     (dbg_insn),
                .dbg_retired  (dbg_retired),
                .dbg_r3       (dbg_r3),
                .dbg_r4       (dbg_r4),
                .dbg_r5       (dbg_r5),
                .dbg_halted   (dbg_halted)
            );
            assign ps_axi_awready = 1'b0;
            assign ps_axi_wready  = 1'b0;
            assign ps_axi_bresp   = 2'b00;
            assign ps_axi_bvalid  = 1'b0;
            assign ps_axi_arready = 1'b0;
            assign ps_axi_rdata   = 32'd0;
            assign ps_axi_rresp   = 2'b00;
            assign ps_axi_rvalid  = 1'b0;
            assign ps_irq_out     = 1'b0;
        end else begin : gen_ps_bridge
            ps_gekko_bridge #(
                .TB_CLK_DIV (TB_CLK_DIV)
            ) u_ps_bridge (
                .clk           (clk),
                .rst_n         (rst_n),
                .s_axi_awaddr  (ps_axi_awaddr),
                .s_axi_awvalid (ps_axi_awvalid),
                .s_axi_awready (ps_axi_awready),
                .s_axi_wdata   (ps_axi_wdata),
                .s_axi_wstrb   (ps_axi_wstrb),
                .s_axi_wvalid  (ps_axi_wvalid),
                .s_axi_wready  (ps_axi_wready),
                .s_axi_bresp   (ps_axi_bresp),
                .s_axi_bvalid  (ps_axi_bvalid),
                .s_axi_bready  (ps_axi_bready),
                .s_axi_araddr  (ps_axi_araddr),
                .s_axi_arvalid (ps_axi_arvalid),
                .s_axi_arready (ps_axi_arready),
                .s_axi_rdata   (ps_axi_rdata),
                .s_axi_rresp   (ps_axi_rresp),
                .s_axi_rvalid  (ps_axi_rvalid),
                .s_axi_rready  (ps_axi_rready),
                .cpu_bus_req   (cpu_bus_req),
                .cpu_bus_we    (cpu_bus_we),
                .cpu_bus_size  (cpu_bus_size),
                .cpu_bus_addr  (cpu_bus_addr),
                .cpu_bus_wdata (cpu_bus_wdata),
                .cpu_bus_ready (cpu_bus_ready),
                .cpu_bus_rdata (cpu_bus_rdata),
                .wgp_wr_en     (wgp_wr_en),
                .wgp_wr_size   (wgp_wr_size),
                .wgp_wr_data   (wgp_wr_data),
                .wgp_wr_ready  (wgp_wr_ready),
                .wgp_not_empty (wgp_not_empty),
                .wgp_level     (wgp_level),
                .wgp_flush     (wgp_flush),
                .cpu_ext_irq   (cpu_ext_irq),
                .gx_idle       (gx_idle_bridge),
                .ps_irq_out    (ps_irq_out)
            );
            assign cpu_bus_cached  = 1'b0;
            assign cpu_bus_is_inst = 1'b0;
            assign cpu_inval_en    = 1'b0;
            assign cpu_inval_addr  = 25'd0;
            assign dbg_pc          = 32'd0;
            assign dbg_insn        = 32'd0;
            assign dbg_retired     = 1'b0;
            assign dbg_r3          = 32'd0;
            assign dbg_r4          = 32'd0;
            assign dbg_r5          = 32'd0;
            assign dbg_halted      = 1'b0;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Gekko 128-Byte Write-Gather Pipe -> GX Command Processor
    // -------------------------------------------------------------------------
    logic         wgp_dma_req, wgp_dma_we, wgp_dma_burst, wgp_dma_ready;
    logic [24:0]  wgp_dma_addr;
    logic [31:0]  wgp_dma_wdata;
    logic [255:0] wgp_dma_wdata256;
    logic         cp_ring_full;

    gekko_wgp u_wgp (
        .clk           (clk),
        .rst_n         (rst_n),
        .cpu_wr_en     (wgp_wr_en),
        .cpu_wr_size   (wgp_wr_size),
        .cpu_wr_data   (wgp_wr_data),
        .cpu_wr_ready  (wgp_wr_ready),
        .wgp_flush     (wgp_flush | pi_fifo_reset_pulse),
        .pi_fifo_en    (pi_fifo_end_out != 32'd0),
        .pi_fifo_wptr  (pi_fifo_wptr_out[24:0]),
        .cp_ring_full  (cp_ring_full),
        .dma_req       (wgp_dma_req),
        .dma_we        (wgp_dma_we),
        .dma_burst     (wgp_dma_burst),
        .dma_addr      (wgp_dma_addr),
        .dma_wdata     (wgp_dma_wdata),
        .dma_wdata256  (wgp_dma_wdata256),
        .dma_ready     (wgp_dma_ready),
        .burst32_pulse (wgp_burst32),
        .wgp_level     (wgp_level),
        .wgp_not_empty (wgp_not_empty),
        .cp_valid      (wgp_cp_valid),
        .cp_byte       (wgp_cp_byte),
        .cp_ready      (wgp_cp_ready)
    );

    // -------------------------------------------------------------------------
    // CPU Address Decoder: MEM1 (0x00/0x80/0xC0) vs Flipper MMIO (0x0C/0xCC)
    // -------------------------------------------------------------------------
    wire is_mmio_space = (cpu_bus_addr[31:16] == 16'hCC00) || (cpu_bus_addr[31:16] == 16'h0C00);
    wire is_efb_space  = (cpu_bus_addr[31:24] == 8'hC8)    || (cpu_bus_addr[31:24] == 8'h08);
    wire is_err_space  = (cpu_bus_addr[31:28] == 4'hD);
    logic err_done_r;
    wire  pi_err_pulse = cpu_bus_req && is_err_space && !err_done_r;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) err_done_r <= 1'b0;
        else        err_done_r <= pi_err_pulse;
    end
    wire [15:0] mmio_addr16 = cpu_bus_addr[15:0];

    // 16-bit vs 32-bit MMIO Bridge FSM (cleanly splits 32-bit CPU accesses to 16-bit Flipper blocks)
    typedef enum logic [1:0] {
        MB_IDLE,
        MB_HI16,
        MB_LO16,
        MB_DONE
    } mmio_br_t;

    mmio_br_t    mb_st;
    logic        mmio_done_r;
    logic [31:0] mmio_rdata_r;
    logic [15:0] mmio_hi16_r;

    // Identify 16-bit MMIO targets: CP (0x0xxx), PE (0x1xxx), VI (0x2xxx), MI (0x4xxx), DSP (0x5xxx)
    wire mmio_is_16bit_blk = (mmio_addr16[15:12] == 4'h0) || (mmio_addr16[15:12] == 4'h1) ||
                             (mmio_addr16[15:12] == 4'h2) || (mmio_addr16[15:12] == 4'h4) ||
                             (mmio_addr16[15:12] == 4'h5);

    logic        sub_req;
    logic        sub_we;
    logic [11:0] sub_off;
    logic [15:0] sub_wdata16;
    logic [31:0] sub_wdata32;

    // Individual Block Select & Read Data
    wire sel_cp  = sub_req && (mmio_addr16[15:12] == 4'h0);
    wire sel_pe  = sub_req && (mmio_addr16[15:12] == 4'h1);
    wire sel_vi  = sub_req && (mmio_addr16[15:12] == 4'h2);
    wire sel_pi  = sub_req && (mmio_addr16[15:12] == 4'h3);
    wire sel_mi  = sub_req && (mmio_addr16[15:12] == 4'h4);
    wire sel_dsp = sub_req && (mmio_addr16[15:12] == 4'h5);       // 0x5000..0x5FFF (16-bit)
    wire sel_di  = sub_req && (mmio_addr16[15:10] == 6'b0110_00); // 0x6000..0x63FF (32-bit)
    wire sel_si  = sub_req && (mmio_addr16[15:10] == 6'b0110_01); // 0x6400..0x67FF (32-bit)
    wire sel_exi = sub_req && (mmio_addr16[15:10] == 6'b0110_10); // 0x6800..0x6BFF (32-bit)
    wire sel_ai  = sub_req && (mmio_addr16[15:10] == 6'b0110_11); // 0x6C00..0x6FFF (32-bit)

    logic [15:0] cp_rdata, pe_rdata, vi_rdata, mi_rdata, dsp_rdata;
    logic [31:0] pi_rdata, di_rdata, si_rdata, exi_rdata, ai_rdata;

    logic [15:0] mux_rdata16;
    logic [31:0] mux_rdata32;
    always_comb begin
        case (mmio_addr16[15:12])
            4'h0:    mux_rdata16 = cp_rdata;
            4'h1:    mux_rdata16 = pe_rdata;
            4'h2:    mux_rdata16 = vi_rdata;
            4'h4:    mux_rdata16 = mi_rdata;
            4'h5:    mux_rdata16 = dsp_rdata;
            default: mux_rdata16 = 16'd0;
        endcase

        if (mmio_addr16[15:12] == 4'h3)
            mux_rdata32 = pi_rdata;
        else if (mmio_addr16[15:10] == 6'b0110_00)
            mux_rdata32 = di_rdata;
        else if (mmio_addr16[15:10] == 6'b0110_01)
            mux_rdata32 = si_rdata;
        else if (mmio_addr16[15:10] == 6'b0110_10)
            mux_rdata32 = exi_rdata;
        else if (mmio_addr16[15:10] == 6'b0110_11)
            mux_rdata32 = ai_rdata;
        else
            mux_rdata32 = 32'd0;
    end

    // Only drain posted CPU MEM1 writes before DMA-kick MMIO writes (CP, DSP, DI, EXI);
    // all MMIO reads and non-DMA writes (PE, VI, PI, MI, SI, AI) proceed with zero stall!
    wire mmio_is_dma_kick = cpu_bus_we && (
        (mmio_addr16[15:12] == 4'h0) ||       // CP
        (mmio_addr16[15:12] == 4'h2) ||       // VI (TFBL/BFBL)
        (mmio_addr16[15:12] == 4'h3) ||       // PI (PI_CP_WPTR)
        (mmio_addr16[15:12] == 4'h5) ||       // DSP (AR_DMA / AI_DMA)
        (mmio_addr16[15:10] == 6'b0110_00) || // DI
        (mmio_addr16[15:10] == 6'b0110_10)    // EXI
    );
    wire mmio_posted_ok = !mmio_is_dma_kick || (!l2_wr_posted && !mi_gx_wr_outstanding);

    // Drive sub-block requests cleanly (1 cycle for 32-bit/16-bit native; 2 cycles for 32-bit on 16-bit block)
    always_comb begin
        sub_req     = 1'b0;
        sub_we      = cpu_bus_we;
        sub_off     = mmio_addr16[11:0];
        sub_wdata16 = cpu_bus_wdata[15:0];
        sub_wdata32 = cpu_bus_wdata;

        if (mb_st == MB_IDLE && cpu_bus_req && is_mmio_space && !mmio_done_r && mmio_posted_ok) begin
            sub_req = 1'b1;
            if (mmio_is_16bit_blk && cpu_bus_size == 3'd4) begin
                sub_off     = {mmio_addr16[11:2], 2'b00};
                sub_wdata16 = cpu_bus_wdata[31:16];
            end else begin
                sub_off     = mmio_addr16[11:0];
                sub_wdata16 = cpu_bus_wdata[15:0];
            end
        end else if (mb_st == MB_LO16) begin
            sub_req     = 1'b1;
            sub_off     = {mmio_addr16[11:2], 2'b10};
            sub_wdata16 = cpu_bus_wdata[15:0];
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mb_st        <= MB_IDLE;
            mmio_done_r  <= 1'b0;
            mmio_rdata_r <= 32'd0;
            mmio_hi16_r  <= 16'd0;
        end else begin
            mmio_done_r <= 1'b0;
            case (mb_st)
                MB_IDLE: begin
                    if (cpu_bus_req && is_mmio_space && !mmio_done_r && mmio_posted_ok) begin
                        if (mmio_is_16bit_blk && cpu_bus_size == 3'd4) begin
                            mmio_hi16_r <= mux_rdata16;
                            mb_st       <= MB_LO16;
                        end else begin
                            if (mmio_is_16bit_blk)
                                mmio_rdata_r <= (cpu_bus_size == 3'd1)
                                                ? {24'd0, mmio_addr16[0] ? mux_rdata16[7:0] : mux_rdata16[15:8]}
                                                : {16'd0, mux_rdata16};
                            else
                                mmio_rdata_r <= mux_rdata32;
                            mmio_done_r <= 1'b1;
                            mb_st       <= MB_IDLE;
                        end
                    end
                end

                MB_LO16: begin
                    mmio_rdata_r <= {mmio_hi16_r, mux_rdata16};
                    mmio_done_r  <= 1'b1;
                    mb_st        <= MB_IDLE;
                end

                default: mb_st <= MB_IDLE;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Flipper MI + 64-bit AXI4 MEM1 Controller
    // -------------------------------------------------------------------------
    wire        l2_cpu_req = cpu_bus_req && !is_mmio_space && !is_efb_space && !is_err_space;
    logic       cpu_efb_ready;
    logic [31:0] cpu_efb_rdata;
    logic       l2_cpu_ready;
    logic [31:0] l2_cpu_rdata;

    logic        mi_cpu_req, mi_cpu_we, mi_cpu_burst, mi_cpu_ready;
    logic [2:0]  mi_cpu_size;
    logic [24:0] mi_cpu_addr;
    logic [31:0] mi_cpu_wdata, mi_cpu_rdata;
    logic [63:0] mi_cpu_rdata64;
    logic        mi_cpu_burst_valid, mi_cpu_wr_outstanding;
    logic [1:0]  mi_cpu_burst_idx;

    logic        vi_dma_req, vi_dma_ready;
    logic [24:0] vi_dma_addr;
    logic [31:0] vi_dma_rdata;

    logic         gx_dma_req, gx_dma_we, gx_dma_burst, gx_dma_ready;
    logic [24:0]  gx_dma_addr;
    logic [31:0]  gx_dma_wdata, gx_dma_rdata;
    logic [255:0] gx_dma_wdata256;

    // 2-Way Zero-Bubble GX DMA Arbiter -> flipper_mi Master 1 (HP2, same port as CP Ring FIFO reads -> strict AXI4 ordering!)
    logic         mi_gx_req, mi_gx_we, mi_gx_burst, mi_gx_snoop_skip, mi_gx_ready, mi_gx_wr_outstanding;
    logic [24:0]  mi_gx_addr;
    logic [31:0]  mi_gx_wdata, mi_gx_rdata;
    logic [255:0] mi_gx_wdata256;
    logic [1:0]   gx_dma_owner; // 0=idle, 1=WGP, 2=EFB

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gx_dma_owner <= 2'd0;
        end else if (gx_dma_owner == 2'd0) begin
            if (wgp_dma_req)     gx_dma_owner <= 2'd1;
            else if (gx_dma_req) gx_dma_owner <= 2'd2;
        end else if (mi_gx_ready) begin
            gx_dma_owner <= 2'd0;
        end
    end

    wire [1:0] eff_gx_dma_owner = (gx_dma_owner != 2'd0) ? gx_dma_owner :
                                  wgp_dma_req            ? 2'd1 :
                                  gx_dma_req             ? 2'd2 : 2'd0;

    assign mi_gx_req        = (eff_gx_dma_owner == 2'd1) ? wgp_dma_req      :
                              (eff_gx_dma_owner == 2'd2) ? gx_dma_req       : 1'b0;
    assign mi_gx_we         = (eff_gx_dma_owner == 2'd1) ? wgp_dma_we       :
                              (eff_gx_dma_owner == 2'd2) ? gx_dma_we        : 1'b0;
    assign mi_gx_burst      = (eff_gx_dma_owner == 2'd1) ? wgp_dma_burst    :
                              (eff_gx_dma_owner == 2'd2) ? gx_dma_burst     : 1'b0;
    assign mi_gx_snoop_skip = (eff_gx_dma_owner == 2'd1); // WGP ring buffer is write-only by CPU (uncached WPAR)
    assign mi_gx_addr       = (eff_gx_dma_owner == 2'd1) ? wgp_dma_addr     :
                              (eff_gx_dma_owner == 2'd2) ? gx_dma_addr      : 25'd0;
    assign mi_gx_wdata      = (eff_gx_dma_owner == 2'd1) ? wgp_dma_wdata    :
                              (eff_gx_dma_owner == 2'd2) ? gx_dma_wdata     : 32'd0;
    assign mi_gx_wdata256   = (eff_gx_dma_owner == 2'd1) ? wgp_dma_wdata256 :
                              (eff_gx_dma_owner == 2'd2) ? gx_dma_wdata256  : 256'd0;
    assign wgp_dma_ready    = (gx_dma_owner == 2'd1) && mi_gx_ready;
    assign gx_dma_ready     = (gx_dma_owner == 2'd2) && mi_gx_ready;
    assign gx_dma_rdata     = mi_gx_rdata;

    logic        gx_rd_req, gx_rd_burst, gx_rd_ready;
    logic [2:0]  gx_rd_size;
    logic [24:0] gx_rd_addr;
    logic [31:0] gx_rd_rdata;
    logic [63:0] gx_rd_rdata64;
    logic        gx_rd_burst_valid;
    logic [1:0]  gx_rd_burst_idx;
    assign gx_rd_size = 3'd4;

    // 2-Way MEM1 Read Arbiter for GX (TEX priority > CP DisplayList/Index/Ring)
    logic        tex_dma_req, tex_dma_burst, tex_dma_ready, tex_dma_burst_valid;
    logic [24:0] tex_dma_addr;
    logic [31:0] tex_dma_rdata;
    logic        cp_rd_req, cp_rd_burst, cp_rd_ready, cp_rd_burst_valid;
    logic [24:0] cp_rd_addr;
    logic [31:0] cp_rd_rdata;
    logic [1:0]  gx_rd_owner; // 0=idle, 1=tex, 2=cp

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gx_rd_owner <= 2'd0;
        end else begin
            if (gx_rd_owner == 2'd0) begin
                if (tex_dma_req)     gx_rd_owner <= 2'd1;
                else if (cp_rd_req)  gx_rd_owner <= 2'd2;
            end else if (gx_rd_ready) begin
                gx_rd_owner <= 2'd0;
            end
        end
    end

    wire [1:0] eff_gx_rd_owner = (gx_rd_owner != 2'd0) ? gx_rd_owner :
                                 tex_dma_req           ? 2'd1 :
                                 cp_rd_req             ? 2'd2 : 2'd0;

    assign gx_rd_req           = (eff_gx_rd_owner == 2'd1) ? tex_dma_req   :
                                 (eff_gx_rd_owner == 2'd2) ? cp_rd_req     : 1'b0;
    assign gx_rd_burst         = (eff_gx_rd_owner == 2'd1) ? tex_dma_burst :
                                 (eff_gx_rd_owner == 2'd2) ? cp_rd_burst   : 1'b0;
    assign gx_rd_addr          = (eff_gx_rd_owner == 2'd1) ? tex_dma_addr  :
                                 (eff_gx_rd_owner == 2'd2) ? cp_rd_addr    : 25'd0;
    assign tex_dma_ready       = (gx_rd_owner == 2'd1) && gx_rd_ready;
    assign tex_dma_burst_valid = (gx_rd_owner == 2'd1) && gx_rd_burst_valid;
    assign cp_rd_ready         = (gx_rd_owner == 2'd2) && gx_rd_ready;
    assign cp_rd_burst_valid   = (gx_rd_owner == 2'd2) && gx_rd_burst_valid;
    assign tex_dma_rdata       = gx_rd_rdata;
    assign cp_rd_rdata         = gx_rd_rdata;

    // 3-Way System DMA Arbiter -> flipper_mi Master 3 (HP3: DSP/ARAM > EXI/MemCard > DI)
    logic        dsp_dma_req, dsp_dma_we, dsp_dma_ready;
    logic [25:0] dsp_dma_addr;
    logic [31:0] dsp_dma_wdata, dsp_dma_rdata;

    logic        exi_dma_req, exi_dma_we, exi_dma_ready;
    logic [25:0] exi_dma_addr;
    logic [31:0] exi_dma_wdata, exi_dma_rdata;

    logic        di_dma_req, di_dma_we, di_dma_ready;
    logic [24:0] di_dma_addr;
    logic [31:0] di_dma_wdata;

    logic        sys_dma_req, sys_dma_we, sys_dma_ready;
    logic [25:0] sys_dma_addr;
    logic [31:0] sys_dma_wdata, sys_dma_rdata;
    logic [2:0]  sys_dma_owner; // 0=idle, 1=DSP, 3=EXI, 4=DI

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sys_dma_owner <= 3'd0;
        end else if (sys_dma_owner == 3'd0) begin
            if (dsp_dma_req)      sys_dma_owner <= 3'd1;
            else if (exi_dma_req) sys_dma_owner <= 3'd3;
            else if (di_dma_req)  sys_dma_owner <= 3'd4;
        end else if (sys_dma_ready) begin
            sys_dma_owner <= 3'd0;
        end
    end

    assign sys_dma_req   = (sys_dma_owner == 3'd1) ? dsp_dma_req   :
                           (sys_dma_owner == 3'd3) ? exi_dma_req   :
                           (sys_dma_owner == 3'd4) ? di_dma_req    : 1'b0;
    assign sys_dma_we    = (sys_dma_owner == 3'd1) ? dsp_dma_we    :
                           (sys_dma_owner == 3'd3) ? exi_dma_we    :
                           (sys_dma_owner == 3'd4) ? di_dma_we     : 1'b0;
    assign sys_dma_addr  = (sys_dma_owner == 3'd1) ? dsp_dma_addr          :
                           (sys_dma_owner == 3'd3) ? exi_dma_addr          :
                           (sys_dma_owner == 3'd4) ? {1'b0, di_dma_addr}   : 26'd0;
    assign sys_dma_wdata = (sys_dma_owner == 3'd1) ? dsp_dma_wdata :
                           (sys_dma_owner == 3'd3) ? exi_dma_wdata :
                           (sys_dma_owner == 3'd4) ? di_dma_wdata  : 32'd0;

    assign dsp_dma_ready = (sys_dma_owner == 3'd1) && sys_dma_ready;
    assign exi_dma_ready = (sys_dma_owner == 3'd3) && sys_dma_ready;
    assign di_dma_ready  = (sys_dma_owner == 3'd4) && sys_dma_ready;
    assign dsp_dma_rdata = sys_dma_rdata;
    assign exi_dma_rdata = sys_dma_rdata;

    assign cpu_bus_ready = is_mmio_space ? mmio_done_r  :
                           is_efb_space  ? cpu_efb_ready :
                           is_err_space  ? err_done_r    : l2_cpu_ready;
    assign cpu_bus_rdata = is_mmio_space ? mmio_rdata_r :
                           is_efb_space  ? cpu_efb_rdata :
                           is_err_space  ? 32'd0         : l2_cpu_rdata;

    // 8-URAM288 (256 KB) Write-Through Gekko L2 Cache (56 EFB + 8 L2 = 64/64 KV260 URAM288!)
    generate
        if (ENABLE_PL_GEKKO) begin : gen_pl_l2
            gekko_l2_cache u_l2_cache (
                .clk        (clk),
                .rst_n      (rst_n),
                .cpu_req     (l2_cpu_req),
                .cpu_we      (cpu_bus_we),
                .cpu_cached  (cpu_bus_cached),
                .cpu_is_inst (cpu_bus_is_inst),
                .cpu_size    (cpu_bus_size),
                .cpu_addr    (cpu_bus_addr[24:0]),
                .cpu_wdata   (cpu_bus_wdata),
                .cpu_ready   (l2_cpu_ready),
                .cpu_rdata       (l2_cpu_rdata),
                .wr_posted_busy  (l2_wr_posted),
                .ic_burst_valid  (l2_ic_burst_valid),
                .ic_burst_idx    (l2_ic_burst_idx),
                .ic_burst_data64 (l2_ic_burst_data64),
                .cpu_inval_en     (cpu_inval_en),
                .cpu_inval_addr   (cpu_inval_addr),
                .snoop_inval_en   (l2_snoop_inval),
                .snoop_inval_addr (l2_snoop_addr),
                .di_inval_req     (di_cache_inval_req),
                .di_inval_addr    (di_cache_inval_addr),
                .di_inval_len     (di_cache_inval_len),
                .di_inval_done    (di_cache_inval_done),
                .di_ic_inval_en   (l2_di_ic_inval_en),
                .di_ic_inval_addr (l2_di_ic_inval_addr),
                .di_ic_inval_all  (l2_di_ic_inval_all),
                .mi_req            (mi_cpu_req),
                .mi_we             (mi_cpu_we),
                .mi_burst          (mi_cpu_burst),
                .mi_size           (mi_cpu_size),
                .mi_addr           (mi_cpu_addr),
                .mi_wdata          (mi_cpu_wdata),
                .mi_ready          (mi_cpu_ready),
                .mi_rdata          (mi_cpu_rdata),
                .mi_rdata64        (mi_cpu_rdata64),
                .mi_burst_valid    (mi_cpu_burst_valid),
                .mi_burst_idx      (mi_cpu_burst_idx),
                .mi_wr_outstanding (mi_cpu_wr_outstanding)
            );
        end else begin : gen_no_l2
            assign l2_cpu_ready        = 1'b1;
            assign l2_cpu_rdata        = 32'd0;
            assign l2_wr_posted        = 1'b0;
            assign l2_ic_burst_valid   = 1'b0;
            assign l2_ic_burst_idx     = 2'd0;
            assign l2_ic_burst_data64  = 64'd0;
            assign di_cache_inval_done = di_cache_inval_req;
            assign l2_di_ic_inval_en   = 1'b0;
            assign l2_di_ic_inval_addr = 20'd0;
            assign l2_di_ic_inval_all  = 1'b0;
            assign mi_cpu_req          = 1'b0;
            assign mi_cpu_we           = 1'b0;
            assign mi_cpu_burst        = 1'b0;
            assign mi_cpu_size         = 3'd4;
            assign mi_cpu_addr         = 25'd0;
            assign mi_cpu_wdata        = 32'd0;
        end
    endgenerate

    flipper_mi #(
        .DDR_BASE_ADDR   (DDR_BASE_ADDR),
        .ARAM_BASE_ADDR  (ARAM_BASE_ADDR),
        .MCARD_BASE_ADDR (MCARD_BASE_ADDR),
        .AXI_PROT        (AXI_PROT),
        .AXI_CACHE       (AXI_CACHE)
    ) u_mi (
        .clk            (clk),
        .rst_n          (rst_n),
        .mmio_req       (sel_mi),
        .mmio_we        (sub_we),
        .mmio_off       (sub_off),
        .mmio_wdata     (sub_wdata16),
        .mmio_rdata     (mi_rdata),
        .mi_irq         (irq_mi),
        .vi_req         (vi_dma_req),
        .vi_addr        (vi_dma_addr),
        .vi_ready       (vi_dma_ready),
        .vi_rdata       (vi_dma_rdata),
        .gx_req            (mi_gx_req),
        .gx_we             (mi_gx_we),
        .gx_burst          (mi_gx_burst),
        .gx_snoop_skip     (mi_gx_snoop_skip),
        .gx_addr           (mi_gx_addr),
        .gx_wdata          (mi_gx_wdata),
        .gx_wdata256       (mi_gx_wdata256),
        .gx_ready          (mi_gx_ready),
        .gx_rdata          (mi_gx_rdata),
        .gx_wr_outstanding (mi_gx_wr_outstanding),
        .gx_rd_req         (gx_rd_req),
        .gx_rd_burst       (gx_rd_burst),
        .gx_rd_size        (gx_rd_size),
        .gx_rd_addr        (gx_rd_addr),
        .gx_rd_ready       (gx_rd_ready),
        .gx_rd_rdata       (gx_rd_rdata),
        .gx_rd_rdata64     (gx_rd_rdata64),
        .gx_rd_burst_valid (gx_rd_burst_valid),
        .gx_rd_burst_idx   (gx_rd_burst_idx),
        .dma_req        (sys_dma_req),
        .dma_we         (sys_dma_we),
        .dma_addr       (sys_dma_addr),
        .dma_wdata      (sys_dma_wdata),
        .dma_ready      (sys_dma_ready),
        .dma_rdata      (sys_dma_rdata),
        .cpu_req            (mi_cpu_req),
        .cpu_we             (mi_cpu_we),
        .cpu_burst          (mi_cpu_burst),
        .cpu_size           (mi_cpu_size),
        .cpu_addr           (mi_cpu_addr),
        .cpu_wdata          (mi_cpu_wdata),
        .cpu_ready          (mi_cpu_ready),
        .cpu_rdata          (mi_cpu_rdata),
        .cpu_rdata64        (mi_cpu_rdata64),
        .cpu_burst_valid    (mi_cpu_burst_valid),
        .cpu_burst_idx      (mi_cpu_burst_idx),
        .cpu_wr_outstanding (mi_cpu_wr_outstanding),
        .l2_snoop_inval (l2_snoop_inval),
        .l2_snoop_addr  (l2_snoop_addr),
        .m_axi_awid    (m_axi_awid),
        .m_axi_awaddr  (m_axi_awaddr),
        .m_axi_awlen   (m_axi_awlen),
        .m_axi_awsize  (m_axi_awsize),
        .m_axi_awburst (m_axi_awburst),
        .m_axi_awcache (m_axi_awcache),
        .m_axi_awprot  (m_axi_awprot),
        .m_axi_awvalid (m_axi_awvalid),
        .m_axi_awready (m_axi_awready),
        .m_axi_wdata   (m_axi_wdata),
        .m_axi_wstrb   (m_axi_wstrb),
        .m_axi_wlast   (m_axi_wlast),
        .m_axi_wvalid  (m_axi_wvalid),
        .m_axi_wready  (m_axi_wready),
        .m_axi_bid     (m_axi_bid),
        .m_axi_bresp   (m_axi_bresp),
        .m_axi_bvalid  (m_axi_bvalid),
        .m_axi_bready  (m_axi_bready),
        .m_axi_arid    (m_axi_arid),
        .m_axi_araddr  (m_axi_araddr),
        .m_axi_arlen   (m_axi_arlen),
        .m_axi_arsize  (m_axi_arsize),
        .m_axi_arburst (m_axi_arburst),
        .m_axi_arcache (m_axi_arcache),
        .m_axi_arprot  (m_axi_arprot),
        .m_axi_arvalid (m_axi_arvalid),
        .m_axi_arready (m_axi_arready),
        .m_axi_rid     (m_axi_rid),
        .m_axi_rresp   (m_axi_rresp),
        .m_axi_rdata   (m_axi_rdata),
        .m_axi_rlast   (m_axi_rlast),
        .m_axi_rvalid  (m_axi_rvalid),
        .m_axi_rready  (m_axi_rready),
        .m_axi_gx_awid          (m_axi_gx_awid),
        .m_axi_gx_awaddr        (m_axi_gx_awaddr),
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
        .m_axi_gx_araddr        (m_axi_gx_araddr),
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
        .m_axi_dma_awaddr       (m_axi_dma_awaddr),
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
        .m_axi_dma_araddr       (m_axi_dma_araddr),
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
        .axi_quiesce            (axi_quiesce),
        .axi_idle               (axi_idle),
        .dbg_cpu_st             (mi_dbg_cpu_st),
        .dbg_gx_st              (mi_dbg_gx_st),
        .dbg_cpu_b_cnt          (mi_dbg_cpu_b_cnt)
    );

    // -------------------------------------------------------------------------
    // Flipper PI (Processor Interface)
    // -------------------------------------------------------------------------
    flipper_pi u_pi (
        .clk                 (clk),
        .rst_n               (rst_n),
        .mmio_req            (sel_pi),
        .mmio_we             (sub_we),
        .mmio_off            (sub_off),
        .mmio_wdata          (sub_wdata32),
        .mmio_rdata          (pi_rdata),
        .irq_di              (irq_di),
        .irq_si              (irq_si),
        .irq_exi             (irq_exi),
        .irq_ai              (irq_ai),
        .irq_dsp             (irq_dsp),
        .irq_mi              (irq_mi),
        .irq_vi              (irq_vi),
        .irq_pe_token        (irq_pe_token),
        .irq_pe_finish       (irq_pe_finish),
        .irq_cp              (irq_cp),
        .pi_err_pulse        (pi_err_pulse),
        .wgp_burst32         (wgp_burst32),
        .pi_fifo_reset_pulse (pi_fifo_reset_pulse),
        .cpu_ext_irq         (cpu_ext_irq),
        .pi_fifo_base_out    (pi_fifo_base_out),
        .pi_fifo_end_out     (pi_fifo_end_out),
        .pi_fifo_wptr_out    (pi_fifo_wptr_out)
    );

    // -------------------------------------------------------------------------
    // Flipper VI (Video Interface: YUY2 XFB DMA -> BT.601 RGB888)
    // -------------------------------------------------------------------------
    logic vblank_pulse;

    flipper_vi #(
        .PIX_CLK_DIV   (VI_PIX_DIV),
        .ENABLE_VI_DMA (ENABLE_VI_DMA)
    ) u_vi (
        .clk            (clk),
        .rst_n          (rst_n),
        .mmio_req       (sel_vi),
        .mmio_we        (sub_we),
        .mmio_off       (sub_off),
        .mmio_wdata     (sub_wdata16),
        .mmio_rdata     (vi_rdata),
        .dma_req        (vi_dma_req),
        .dma_addr       (vi_dma_addr),
        .dma_ready      (vi_dma_ready),
        .dma_rdata      (vi_dma_rdata),
        .vi_irq         (irq_vi),
        .vblank_pulse   (vblank_pulse),
        .vid_pix_ce     (vid_pix_ce),
        .vid_r          (vid_r),
        .vid_g          (vid_g),
        .vid_b          (vid_b),
        .vid_hsync      (vid_hsync),
        .vid_vsync      (vid_vsync),
        .vid_de         (vid_de),
        .vid_x          (vid_x),
        .vid_y          (vid_y),
        .vid_frame_done (vid_frame_done),
        .vi_xfb_en      (vi_xfb_en),
        .vi_xfb_tfbl    (vi_xfb_tfbl),
        .vi_xfb_bfbl    (vi_xfb_bfbl),
        .vi_xfb_stride  (vi_xfb_stride),
        .vi_xfb_weave   (vi_xfb_weave),
        .vi_xfb_dbl     (vi_xfb_dbl)
    );

    // -------------------------------------------------------------------------
    // Flipper EXI (External Interface: IPL/RTC/SRAM/UART)
    // -------------------------------------------------------------------------
    flipper_exi_dma #(
        .RTC_CLK_DIV (RTC_CLK_DIV)
    ) u_exi (
        .clk            (clk),
        .rst_n          (rst_n),
        .mmio_req       (sel_exi),
        .mmio_we        (sub_we),
        .mmio_off       (sub_off),
        .mmio_wdata     (sub_wdata32),
        .mmio_rdata     (exi_rdata),
        .exi_irq        (irq_exi),
        .dma_req        (exi_dma_req),
        .dma_we         (exi_dma_we),
        .dma_addr       (exi_dma_addr),
        .dma_wdata      (exi_dma_wdata),
        .dma_ready      (exi_dma_ready),
        .dma_rdata      (exi_dma_rdata),
        .font_load_we   (font_load_we),
        .font_load_addr (font_load_addr),
        .font_load_data (font_load_data),
        .uart_valid     (uart_valid),
        .uart_char      (uart_char)
    );

    // -------------------------------------------------------------------------
    // Flipper SI (Serial Interface: 4 GameCube Controller Ports)
    // -------------------------------------------------------------------------
    flipper_si u_si (
        .clk            (clk),
        .rst_n          (rst_n),
        .mmio_req       (sel_si),
        .mmio_we        (sub_we),
        .mmio_off       (sub_off),
        .mmio_wdata     (sub_wdata32),
        .mmio_rdata     (si_rdata),
        .pad0_connected (pad0_connected),
        .pad0_buttons   (pad0_buttons),
        .pad0_stick_x   (pad0_stick_x),
        .pad0_stick_y   (pad0_stick_y),
        .pad0_cstick_x  (pad0_cstick_x),
        .pad0_cstick_y  (pad0_cstick_y),
        .pad0_trig_l    (pad0_trig_l),
        .pad0_trig_r    (pad0_trig_r),
        .vblank_pulse   (vblank_pulse),
        .si_irq         (irq_si)
    );

    // -------------------------------------------------------------------------
    // Flipper DI (DVD Interface)
    // -------------------------------------------------------------------------
    flipper_di_dma u_di (
        .clk                 (clk),
        .rst_n               (rst_n),
        .mmio_req            (sel_di),
        .mmio_we             (sub_we),
        .mmio_off            (sub_off),
        .mmio_wdata          (sub_wdata32),
        .mmio_rdata          (di_rdata),
        .di_irq              (irq_di),
        .dma_req             (di_dma_req),
        .dma_we              (di_dma_we),
        .dma_addr            (di_dma_addr),
        .dma_wdata           (di_dma_wdata),
        .dma_ready           (di_dma_ready),
        .host_read_req       (di_host_read_req),
        .host_disc_off_words (di_host_disc_off_words),
        .host_mem_addr       (di_host_mem_addr),
        .host_length         (di_host_length),
        .host_read_done      (di_host_read_done),
        .cache_inval_req     (di_cache_inval_req),
        .cache_inval_addr    (di_cache_inval_addr),
        .cache_inval_len     (di_cache_inval_len),
        .cache_inval_done    (di_cache_inval_done)
    );

    // -------------------------------------------------------------------------
    // Flipper Audio Interface (AI 0xCC00_6C00) & 100% PL Macronix DSP (0xCC00_5000)
    // -------------------------------------------------------------------------
    logic       ai_sample_tick, ai_dsp_rate_32k;
    assign audio_rate_32k = ai_dsp_rate_32k;
    logic [7:0] ai_vol_l, ai_vol_r;

    flipper_ai #(
        .DIV_48KHZ    (AI_DIV_48KHZ),
        .DIV_32KHZ    (AI_DIV_32KHZ),
        .FRAC_EN      (AI_FRAC_EN),
        .FRAC_48K_NUM (AI_FRAC_48K_NUM),
        .FRAC_32K_NUM (AI_FRAC_32K_NUM)
    ) u_ai (
        .clk             (clk),
        .rst_n           (rst_n),
        .mmio_req        (sel_ai),
        .mmio_we         (sub_we),
        .mmio_off        (sub_off),
        .mmio_wdata      (sub_wdata32),
        .mmio_rdata      (ai_rdata),
        .ai_irq          (irq_ai),
        .ai_sample_tick  (ai_sample_tick),
        .ai_dsp_rate_32k (ai_dsp_rate_32k),
        .ai_vol_l        (ai_vol_l),
        .ai_vol_r        (ai_vol_r)
    );

    flipper_dsp u_dsp (
        .clk              (clk),
        .rst_n            (rst_n),
        .mmio_req         (sel_dsp),
        .mmio_we          (sub_we),
        .mmio_off         (sub_off),
        .mmio_wdata       (sub_wdata16),
        .mmio_rdata       (dsp_rdata),
        .dsp_irq          (irq_dsp),
        .ai_sample_tick   (ai_sample_tick),
        .ai_vol_l         (ai_vol_l),
        .ai_vol_r         (ai_vol_r),
        .audio_valid      (audio_valid),
        .audio_l          (audio_l),
        .audio_r          (audio_r),
        .rom_load_we      (rom_load_we),
        .rom_load_is_drom (rom_load_is_drom),
        .rom_load_addr    (rom_load_addr),
        .rom_load_data    (rom_load_data),
        .dma_req          (dsp_dma_req),
        .dma_we           (dsp_dma_we),
        .dma_addr         (dsp_dma_addr),
        .dma_wdata        (dsp_dma_wdata),
        .dma_ready        (dsp_dma_ready),
        .dma_rdata        (dsp_dma_rdata),
        .dbg_dsp_pc       (dbg_dsp_pc),
        .dbg_dsp_insns    (dbg_dsp_insns)
    );

    // -------------------------------------------------------------------------
    // Flipper GX 3D Pipeline: CP/VCD/DL -> XF (T&L) -> TEX + 16-Stage TEV -> PE/56-URAM EFB
    // -------------------------------------------------------------------------
    logic        xf_we;
    logic [15:0] xf_addr;
    logic [31:0] xf_wdata;
    logic        vtx_in_valid, vtx_in_ready;
    gx_vtx_in_t  vtx_in_pkt;
    logic        vtx_out_valid, vtx_out_ready;
    gx_vtx_out_t vtx_out_pkt;
    logic        xf_busy, xf_vp_loaded;

    logic        bp_we;
    logic [7:0]  bp_reg;
    logic [23:0] bp_val;

    logic        tri_valid, tri_ready;
    gx_tri_t     tri_pkt;
    logic        bp_z_enable, bp_z_update, bp_color_update;
    logic [2:0]  bp_z_func;
    logic [1:0]  bp_cull_mode;
    logic [9:0]  bp_scissor_x0, bp_scissor_y0, bp_scissor_x1, bp_scissor_y1;
    logic        copy_start, copy_to_xfb, copy_clear, efb_busy;
    logic [9:0]  copy_src_x, copy_src_y, copy_w, copy_h;
    logic [24:0] copy_dst_addr;
    logic [15:0] copy_stride;
    logic        clip_req_valid, clip_resp_valid;
    logic [2:0]  clip_plane;
    gx_vtx_out_t clip_v_in, clip_v_out, clip_v_res;

    logic [7:0]  clear_a, clear_r, clear_g, clear_b;
    logic [23:0] clear_z;

    logic        tev_pix_valid, tev_pix_ready, tev_out_valid, tev_out_alpha_pass;
    logic [7:0]  tev_ras_r,  tev_ras_g,  tev_ras_b,  tev_ras_a;
    logic [7:0]  tev_ras1_r, tev_ras1_g, tev_ras1_b, tev_ras1_a;
    logic [7:0][23:0] tev_u_texel, tev_v_texel;
    logic [7:0][3:0]  tev_pix_lod;
    logic [23:0] tev_pix_z;
    logic [7:0]  tev_out_r, tev_out_g, tev_out_b, tev_out_a;
    logic [23:0] tev_out_ztex;

    logic        tex_req_valid, tex_req_ready, tex_resp_valid, tex_busy;
    logic [2:0]  tex_req_map;
    logic signed [23:0] tex_req_u, tex_req_v;
    logic [3:0]  tex_req_lod;
    logic [7:0]  tex_resp_r, tex_resp_g, tex_resp_b, tex_resp_a;
    logic [7:0][10:0] map_width, map_height;

    flipper_gx_cp u_gx_cp (
        .clk             (clk),
        .rst_n           (rst_n),
        .cp_mmio_req     (sel_cp),
        .cp_mmio_we      (sub_we),
        .cp_mmio_off     (sub_off),
        .cp_mmio_wdata   (sub_wdata16),
        .cp_mmio_rdata   (cp_rdata),
        .pe_mmio_req     (sel_pe),
        .pe_mmio_we      (sub_we),
        .pe_mmio_off     (sub_off),
        .pe_mmio_wdata   (sub_wdata16),
        .pe_mmio_rdata   (pe_rdata),
        .fifo_valid      (wgp_cp_valid),
        .fifo_byte       (wgp_cp_byte),
        .fifo_ready      (wgp_cp_ready),
        .wgp_burst32     (wgp_burst32),
        .mem_rd_req         (cp_rd_req),
        .mem_rd_addr        (cp_rd_addr),
        .mem_rd_burst       (cp_rd_burst),
        .mem_rd_ready       (cp_rd_ready),
        .mem_rd_rdata       (cp_rd_rdata),
        .mem_rd_burst_cap   (1'b1),
        .mem_rd_rdata64     (gx_rd_rdata64),
        .mem_rd_burst_valid (cp_rd_burst_valid),
        .mem_rd_burst_idx   (gx_rd_burst_idx),
        .gx_wr_outstanding  (mi_gx_wr_outstanding),
        .xf_we           (xf_we),
        .xf_addr         (xf_addr),
        .xf_wdata        (xf_wdata),
        .vtx_in_valid    (vtx_in_valid),
        .vtx_in_ready    (vtx_in_ready),
        .vtx_in          (vtx_in_pkt),
        .vtx_out_valid   (vtx_out_valid),
        .vtx_out_ready   (vtx_out_ready),
        .vtx_out         (vtx_out_pkt),
        .xf_busy         (xf_busy),
        .xf_vp_loaded    (xf_vp_loaded),
        .clip_req_valid  (clip_req_valid),
        .clip_plane      (clip_plane),
        .clip_v_in       (clip_v_in),
        .clip_v_out      (clip_v_out),
        .clip_resp_valid (clip_resp_valid),
        .clip_v_res      (clip_v_res),
        .bp_we           (bp_we),
        .bp_reg          (bp_reg),
        .bp_val          (bp_val),
        .tri_valid       (tri_valid),
        .tri_ready       (tri_ready),
        .tri_out         (tri_pkt),
        .bp_z_enable     (bp_z_enable),
        .bp_z_func       (bp_z_func),
        .bp_z_update     (bp_z_update),
        .bp_color_update (bp_color_update),
        .bp_cull_mode    (bp_cull_mode),
        .bp_scissor_x0   (bp_scissor_x0),
        .bp_scissor_y0   (bp_scissor_y0),
        .bp_scissor_x1   (bp_scissor_x1),
        .bp_scissor_y1   (bp_scissor_y1),
        .copy_start      (copy_start),
        .copy_to_xfb     (copy_to_xfb),
        .copy_clear      (copy_clear),
        .copy_src_x      (copy_src_x),
        .copy_src_y      (copy_src_y),
        .copy_w          (copy_w),
        .copy_h          (copy_h),
        .copy_dst_addr   (copy_dst_addr),
        .copy_stride     (copy_stride),
        .clear_a         (clear_a),
        .clear_r         (clear_r),
        .clear_g         (clear_g),
        .clear_b         (clear_b),
        .clear_z         (clear_z),
        .efb_busy        (efb_busy),
        .tex_busy        (tex_busy),
        .cp_irq          (irq_cp),
        .pe_token_irq    (irq_pe_token),
        .pe_finish_irq     (irq_pe_finish),
        .cp_ring_full      (cp_ring_full),
        .dbg_cp_pst        (dbg_cp_pst),
        .dbg_dl_active     (dbg_dl_active),
        .dbg_tri_vreg      (dbg_tri_vreg),
        .dbg_cp_rptr       (dbg_cp_rptr_w),
        .dbg_cp_wptr       (dbg_cp_wptr_w),
        .dbg_pe_finish_cnt (dbg_pe_finish_cnt),
        .dbg_cp_cr         (dbg_cp_cr),
        .dbg_pe_icr        (dbg_pe_icr),
        .dbg_pend_flags    (dbg_pend_flags),
        .dbg_gx_tri_cnt    (dbg_gx_tri_cnt),
        .dbg_gx_bp_cnt     (dbg_gx_bp_cnt)
    );

    flipper_gx_xf u_gx_xf (
        .clk           (clk),
        .rst_n         (rst_n),
        .xf_we         (xf_we),
        .xf_addr       (xf_addr),
        .xf_wdata      (xf_wdata),
        .bp_we         (bp_we),
        .bp_reg        (bp_reg),
        .bp_val        (bp_val),
        .map_width     (map_width),
        .map_height    (map_height),
        .vtx_in_valid  (vtx_in_valid),
        .vtx_in_ready  (vtx_in_ready),
        .vtx_in        (vtx_in_pkt),
        .vtx_out_valid (vtx_out_valid),
        .vtx_out_ready (vtx_out_ready),
        .vtx_out       (vtx_out_pkt),
        .clip_req_valid  (clip_req_valid),
        .clip_plane      (clip_plane),
        .clip_v_in       (clip_v_in),
        .clip_v_out      (clip_v_out),
        .clip_resp_valid (clip_resp_valid),
        .clip_v_res      (clip_v_res),
        .xf_busy          (xf_busy),
        .xf_vp_loaded_out (xf_vp_loaded),
        .dbg_xf_st        (dbg_xf_st)
    );

    logic        tex_l1_dma_req, tex_l1_dma_burst, tex_l1_dma_ready, tex_l1_dma_burst_valid;
    logic [24:0] tex_l1_dma_addr;
    logic [31:0] tex_l1_dma_rdata;
    logic [63:0] tex_l1_dma_rdata64;
    logic [1:0]  tex_l1_dma_burst_idx;

    flipper_gx_tex u_gx_tex (
        .clk             (clk),
        .rst_n           (rst_n),
        .bp_we           (bp_we),
        .bp_reg          (bp_reg),
        .bp_val          (bp_val),
        .req_valid       (tex_req_valid),
        .req_map         (tex_req_map),
        .req_u           (tex_req_u),
        .req_v           (tex_req_v),
        .req_lod         (tex_req_lod),
        .resp_valid      (tex_resp_valid),
        .resp_r          (tex_resp_r),
        .resp_g          (tex_resp_g),
        .resp_b          (tex_resp_b),
        .resp_a          (tex_resp_a),
        .tex_busy        (tex_busy),
        .req_ready       (tex_req_ready),
        .map_width       (map_width),
        .map_height      (map_height),
        .dma_req         (tex_l1_dma_req),
        .dma_burst       (tex_l1_dma_burst),
        .dma_addr        (tex_l1_dma_addr),
        .dma_ready       (tex_l1_dma_ready),
        .dma_rdata       (tex_l1_dma_rdata),
        .dma_burst_cap   (1'b1),
        .dma_rdata64     (tex_l1_dma_rdata64),
        .dma_burst_valid (tex_l1_dma_burst_valid),
        .dma_burst_idx   (tex_l1_dma_burst_idx),
        .dbg_tex_st      (dbg_tex_st)
    );

    // 8-URAM288 (256 KB) 2-Way GX TEX-L2 Cache (STRICTLY ENABLE_PL_GEKKO == 0 ONLY!)
    // Reclaims the 8 URAM288s freed by stripping PL Gekko's CPU L2 (56 EFB + 8 TEX-L2 = 64/64 KV260 URAM288s).
    // When ENABLE_PL_GEKKO == 1, completely bypassed (0 extra LUTs / 0 URAMs / 0 latency).
    generate
        if (!ENABLE_PL_GEKKO) begin : gen_gx_tex_l2
            flipper_gx_tex_l2 u_gx_tex_l2 (
                .clk                 (clk),
                .rst_n               (rst_n),
                .bp_tex_inval        (bp_we && (bp_reg == 8'h66)),
                .tex_dma_req         (tex_l1_dma_req),
                .tex_dma_burst       (tex_l1_dma_burst),
                .tex_dma_addr        (tex_l1_dma_addr),
                .tex_dma_ready       (tex_l1_dma_ready),
                .tex_dma_rdata       (tex_l1_dma_rdata),
                .tex_dma_rdata64     (tex_l1_dma_rdata64),
                .tex_dma_burst_valid (tex_l1_dma_burst_valid),
                .tex_dma_burst_idx   (tex_l1_dma_burst_idx),
                .mem_dma_req         (tex_dma_req),
                .mem_dma_burst       (tex_dma_burst),
                .mem_dma_addr        (tex_dma_addr),
                .mem_dma_ready       (tex_dma_ready),
                .mem_dma_rdata       (tex_dma_rdata),
                .mem_dma_rdata64     (gx_rd_rdata64),
                .mem_dma_burst_valid (tex_dma_burst_valid),
                .mem_dma_burst_idx   (gx_rd_burst_idx),
                .dbg_tex_l2_hits     (dbg_tex_l2_hits),
                .dbg_tex_l2_misses   (dbg_tex_l2_misses)
            );
        end else begin : gen_no_gx_tex_l2
            assign tex_dma_req            = tex_l1_dma_req;
            assign tex_dma_burst          = tex_l1_dma_burst;
            assign tex_dma_addr           = tex_l1_dma_addr;
            assign tex_l1_dma_ready       = tex_dma_ready;
            assign tex_l1_dma_rdata       = tex_dma_rdata;
            assign tex_l1_dma_rdata64     = gx_rd_rdata64;
            assign tex_l1_dma_burst_valid = tex_dma_burst_valid;
            assign tex_l1_dma_burst_idx   = gx_rd_burst_idx;
            assign dbg_tex_l2_hits        = 32'd0;
            assign dbg_tex_l2_misses      = 32'd0;
        end
    endgenerate

    flipper_gx_tev u_gx_tev (
        .clk            (clk),
        .rst_n          (rst_n),
        .bp_we          (bp_we),
        .bp_reg         (bp_reg),
        .bp_val         (bp_val),
        .pix_valid      (tev_pix_valid),
        .pix_ready      (tev_pix_ready),
        .ras_r          (tev_ras_r),
        .ras_g          (tev_ras_g),
        .ras_b          (tev_ras_b),
        .ras_a          (tev_ras_a),
        .ras1_r         (tev_ras1_r),
        .ras1_g         (tev_ras1_g),
        .ras1_b         (tev_ras1_b),
        .ras1_a         (tev_ras1_a),
        .pix_u_texel    (tev_u_texel),
        .pix_v_texel    (tev_v_texel),
        .pix_lod        (tev_pix_lod),
        .pix_z          (tev_pix_z),
        .out_valid      (tev_out_valid),
        .out_alpha_pass (tev_out_alpha_pass),
        .out_r          (tev_out_r),
        .out_g          (tev_out_g),
        .out_b          (tev_out_b),
        .out_a          (tev_out_a),
        .out_ztex       (tev_out_ztex),
        .tex_req_valid  (tex_req_valid),
        .tex_req_ready  (tex_req_ready),
        .tex_req_map    (tex_req_map),
        .tex_req_u      (tex_req_u),
        .tex_req_v      (tex_req_v),
        .tex_req_lod    (tex_req_lod),
        .tex_resp_valid (tex_resp_valid),
        .tex_resp_r     (tex_resp_r),
        .tex_resp_g     (tex_resp_g),
        .tex_resp_b     (tex_resp_b),
        .tex_resp_a     (tex_resp_a),
        .dbg_tev_st     (dbg_tev_st)
    );

    flipper_gx_efb u_gx_efb (
        .clk                (clk),
        .rst_n              (rst_n),
        .bp_we              (bp_we),
        .bp_reg             (bp_reg),
        .bp_val             (bp_val),
        .tri_valid          (tri_valid),
        .tri_ready          (tri_ready),
        .tri_in             (tri_pkt),
        .tev_pix_valid      (tev_pix_valid),
        .tev_pix_ready      (tev_pix_ready),
        .tev_ras_r          (tev_ras_r),
        .tev_ras_g          (tev_ras_g),
        .tev_ras_b          (tev_ras_b),
        .tev_ras_a          (tev_ras_a),
        .tev_ras1_r         (tev_ras1_r),
        .tev_ras1_g         (tev_ras1_g),
        .tev_ras1_b         (tev_ras1_b),
        .tev_ras1_a         (tev_ras1_a),
        .tev_u_texel        (tev_u_texel),
        .tev_v_texel        (tev_v_texel),
        .tev_pix_lod        (tev_pix_lod),
        .tev_pix_z          (tev_pix_z),
        .tev_out_valid      (tev_out_valid),
        .tev_out_alpha_pass (tev_out_alpha_pass),
        .tev_out_r          (tev_out_r),
        .tev_out_g          (tev_out_g),
        .tev_out_b          (tev_out_b),
        .tev_out_a          (tev_out_a),
        .tev_out_ztex       (tev_out_ztex),
        .bp_z_enable        (bp_z_enable),
        .bp_z_func          (bp_z_func),
        .bp_z_update        (bp_z_update),
        .bp_color_update    (bp_color_update),
        .bp_cull_mode       (bp_cull_mode),
        .bp_scissor_x0      (bp_scissor_x0),
        .bp_scissor_y0      (bp_scissor_y0),
        .bp_scissor_x1      (bp_scissor_x1),
        .bp_scissor_y1      (bp_scissor_y1),
        .copy_start         (copy_start),
        .copy_to_xfb        (copy_to_xfb),
        .copy_clear         (copy_clear),
        .copy_src_x         (copy_src_x),
        .copy_src_y         (copy_src_y),
        .copy_w             (copy_w),
        .copy_h             (copy_h),
        .copy_dst_addr      (copy_dst_addr),
        .copy_stride        (copy_stride),
        .clear_a            (clear_a),
        .clear_r            (clear_r),
        .clear_g            (clear_g),
        .clear_b            (clear_b),
        .clear_z            (clear_z),
        .efb_busy           (efb_busy),
        .dbg_efb_st         (dbg_efb_st),
        .cpu_efb_req        (cpu_bus_req && is_efb_space),
        .cpu_efb_we         (cpu_bus_we),
        .cpu_efb_addr       (cpu_bus_addr[23:0]),
        .cpu_efb_wdata      (cpu_bus_wdata),
        .cpu_efb_ready      (cpu_efb_ready),
        .cpu_efb_rdata      (cpu_efb_rdata),
        .dma_req            (gx_dma_req),
        .dma_we             (gx_dma_we),
        .dma_burst          (gx_dma_burst),
        .dma_addr           (gx_dma_addr),
        .dma_wdata          (gx_dma_wdata),
        .dma_wdata256       (gx_dma_wdata256),
        .dma_ready          (gx_dma_ready)
    );

    assign gx_idle_bridge = (dbg_cp_pst == 5'd0) && !efb_busy && !xf_busy && !tex_busy &&
                            (dbg_tev_st == 4'd0) && !dbg_dl_active && !dbg_tri_vreg && !wgp_not_empty;
    assign dbg_gx_stat = {dbg_cp_pst, dbg_efb_st, dbg_xf_st, dbg_tex_st, dbg_tev_st,
                          dbg_dl_active, efb_busy, xf_busy, tex_busy, dbg_tri_vreg};
    assign dbg_cp_rptr = {7'd0, dbg_cp_rptr_w};
    assign dbg_cp_wptr = {7'd0, dbg_cp_wptr_w};
    assign dbg_pe_stat = {dbg_pe_finish_cnt, dbg_cp_cr, dbg_pe_icr, dbg_pend_flags, cp_ring_full};
    assign dbg_mi_stat = {wgp_level, 4'd0, mi_dbg_cpu_b_cnt, 5'd0, axi_idle,
                          gx_dma_owner, gx_rd_owner, mi_dbg_cpu_st, mi_dbg_gx_st};

endmodule
