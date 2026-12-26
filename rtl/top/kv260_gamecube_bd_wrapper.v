// Verilog-2001 wrapper for Vivado IP Integrator module reference around kv260_gamecube_bd_top.sv
module kv260_gamecube_bd_wrapper (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 pl_clk0 CLK" *)
    input  wire        pl_clk0,
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 pl_clk1 CLK" *)
    input  wire        pl_clk1,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 pl_resetn RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        pl_resetn,

    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk_gc_out CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF s_axi:m_axi_mem, ASSOCIATED_RESET rst_gc_n_out, FREQ_HZ 81000000" *)
    output wire        clk_gc_out,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_gc_n_out RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    output wire        rst_gc_n_out,
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk_dp_out CLK" *)
    (* X_INTERFACE_PARAMETER = "FREQ_HZ 148500000" *)
    output wire        clk_dp_out,
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk_aud_out CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF dp_audio, FREQ_HZ 24545455" *)
    output wire        clk_aud_out,

    // AXI4-Lite Slave (16 KB window @ 0x8000_0000)
    input  wire [13:0] s_axi_awaddr,
    input  wire        s_axi_awvalid,
    output wire        s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output wire        s_axi_wready,
    output wire [1:0]  s_axi_bresp,
    output wire        s_axi_bvalid,
    input  wire        s_axi_bready,
    input  wire [13:0] s_axi_araddr,
    input  wire        s_axi_arvalid,
    output wire        s_axi_arready,
    output wire [31:0] s_axi_rdata,
    output wire [1:0]  s_axi_rresp,
    output wire        s_axi_rvalid,
    input  wire        s_axi_rready,

    // HP0 64-bit AXI4 Master (MEM1 + ARAM)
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

    // DisplayPort Live Video
    output wire [35:0] dp_live_video_in_pixel1,
    output wire        dp_live_video_in_hsync,
    output wire        dp_live_video_in_vsync,
    output wire        dp_live_video_in_de,

    // DisplayPort Live Audio (AXI-Stream)
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 dp_audio TDATA" *)
    output wire [31:0] dp_s_axis_audio_tdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 dp_audio TID" *)
    output wire        dp_s_axis_audio_tid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 dp_audio TVALID" *)
    output wire        dp_s_axis_audio_tvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:axis:1.0 dp_audio TREADY" *)
    input  wire        dp_s_axis_audio_tready
);
    kv260_gamecube_bd_top u_top (
        .pl_clk0                (pl_clk0),
        .pl_clk1                (pl_clk1),
        .pl_resetn              (pl_resetn),
        .clk_gc_out             (clk_gc_out),
        .rst_gc_n_out           (rst_gc_n_out),
        .clk_dp_out             (clk_dp_out),
        .clk_aud_out            (clk_aud_out),
        .s_axi_awaddr           (s_axi_awaddr),
        .s_axi_awvalid          (s_axi_awvalid),
        .s_axi_awready          (s_axi_awready),
        .s_axi_wdata            (s_axi_wdata),
        .s_axi_wstrb            (s_axi_wstrb),
        .s_axi_wvalid           (s_axi_wvalid),
        .s_axi_wready           (s_axi_wready),
        .s_axi_bresp            (s_axi_bresp),
        .s_axi_bvalid           (s_axi_bvalid),
        .s_axi_bready           (s_axi_bready),
        .s_axi_araddr           (s_axi_araddr),
        .s_axi_arvalid          (s_axi_arvalid),
        .s_axi_arready          (s_axi_arready),
        .s_axi_rdata            (s_axi_rdata),
        .s_axi_rresp            (s_axi_rresp),
        .s_axi_rvalid           (s_axi_rvalid),
        .s_axi_rready           (s_axi_rready),
        .m_axi_mem_awid         (m_axi_mem_awid),
        .m_axi_mem_awaddr       (m_axi_mem_awaddr),
        .m_axi_mem_awlen        (m_axi_mem_awlen),
        .m_axi_mem_awsize       (m_axi_mem_awsize),
        .m_axi_mem_awburst      (m_axi_mem_awburst),
        .m_axi_mem_awcache      (m_axi_mem_awcache),
        .m_axi_mem_awprot       (m_axi_mem_awprot),
        .m_axi_mem_awvalid      (m_axi_mem_awvalid),
        .m_axi_mem_awready      (m_axi_mem_awready),
        .m_axi_mem_wdata        (m_axi_mem_wdata),
        .m_axi_mem_wstrb        (m_axi_mem_wstrb),
        .m_axi_mem_wlast        (m_axi_mem_wlast),
        .m_axi_mem_wvalid       (m_axi_mem_wvalid),
        .m_axi_mem_wready       (m_axi_mem_wready),
        .m_axi_mem_bid          (m_axi_mem_bid),
        .m_axi_mem_bresp        (m_axi_mem_bresp),
        .m_axi_mem_bvalid       (m_axi_mem_bvalid),
        .m_axi_mem_bready       (m_axi_mem_bready),
        .m_axi_mem_arid         (m_axi_mem_arid),
        .m_axi_mem_araddr       (m_axi_mem_araddr),
        .m_axi_mem_arlen        (m_axi_mem_arlen),
        .m_axi_mem_arsize       (m_axi_mem_arsize),
        .m_axi_mem_arburst      (m_axi_mem_arburst),
        .m_axi_mem_arcache      (m_axi_mem_arcache),
        .m_axi_mem_arprot       (m_axi_mem_arprot),
        .m_axi_mem_arvalid      (m_axi_mem_arvalid),
        .m_axi_mem_arready      (m_axi_mem_arready),
        .m_axi_mem_rid          (m_axi_mem_rid),
        .m_axi_mem_rresp        (m_axi_mem_rresp),
        .m_axi_mem_rdata        (m_axi_mem_rdata),
        .m_axi_mem_rlast        (m_axi_mem_rlast),
        .m_axi_mem_rvalid       (m_axi_mem_rvalid),
        .m_axi_mem_rready       (m_axi_mem_rready),
        .dp_live_video_in_pixel1(dp_live_video_in_pixel1),
        .dp_live_video_in_hsync (dp_live_video_in_hsync),
        .dp_live_video_in_vsync (dp_live_video_in_vsync),
        .dp_live_video_in_de    (dp_live_video_in_de),
        .dp_s_axis_audio_tdata  (dp_s_axis_audio_tdata),
        .dp_s_axis_audio_tid    (dp_s_axis_audio_tid),
        .dp_s_axis_audio_tvalid (dp_s_axis_audio_tvalid),
        .dp_s_axis_audio_tready (dp_s_axis_audio_tready)
    );
endmodule
