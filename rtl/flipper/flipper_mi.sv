// flipper_mi.sv — Flipper Memory Interface (0xCC00_4000) & 3-Port Parallel 64-bit AXI4 Controller
// Phase 5 KV260 Hardware Optimization:
//   - Port 0 (m_axi_*     -> ZynqMP S_AXI_HP0_FPD): Dedicated uncontended Gekko CPU / L2 Cache MEM1 port
//   - Port 1 (m_axi_gx_*  -> ZynqMP S_AXI_HP2_FPD): Dedicated Flipper GX (EFB->XFB Copy + CP/Vtx/Tex) + VI port
//   - Port 2 (m_axi_dma_* -> ZynqMP S_AXI_HP3_FPD): Dedicated DSP / AI / ARAM-DMA / DI / EXI-MemCard port
//   (Plus S_AXI_HP1_FPD is already dedicated to the 2-BRAM DP 1080p60 video scaler!)
// Maps 24 MB Big-Endian MEM1 (0x4000_0000), 16 MB ARAM (0x4200_0000), 2 MB MemCard (0x4300_0000)
// using byte-invariant addressing, with full unaligned cross-8B split and L2 snoop coherency.
`timescale 1ns / 1ps

module flipper_mi #(
    parameter logic [31:0] DDR_BASE_ADDR  = 32'h4000_0000,
    parameter logic [31:0] ARAM_BASE_ADDR  = 32'h4200_0000,
    parameter logic [31:0] MCARD_BASE_ADDR = 32'h4300_0000
) (
    input  logic        clk,
    input  logic        rst_n,

    // 16-bit MMIO Bus (0xCC00_4000..0xCC00_40FF)
    input  logic        mmio_req,
    input  logic        mmio_we,
    input  logic [11:0] mmio_off,
    input  logic [15:0] mmio_wdata,
    output logic [15:0] mmio_rdata,
    output logic        mi_irq,

    // Master 0: Flipper VI XFB Scanout (32-bit Big-Endian Reads -> HP2)
    input  logic        vi_req,
    input  logic [24:0] vi_addr,
    output logic        vi_ready,
    output logic [31:0] vi_rdata,

    // Master 1: GX EFB->XFB Copy DMA (32-bit Big-Endian R/W -> HP2)
    input  logic        gx_req,
    input  logic        gx_we,
    input  logic [24:0] gx_addr,
    input  logic [31:0] gx_wdata,
    output logic        gx_ready,
    output logic [31:0] gx_rdata,

    // Master 2: GX CP / Vertex Array / Display List / Texture Reader (8/16/32-bit Big-Endian Reads -> HP2)
    input  logic        gx_rd_req,
    input  logic [2:0]  gx_rd_size,
    input  logic [24:0] gx_rd_addr,
    output logic        gx_rd_ready,
    output logic [31:0] gx_rd_rdata,

    // Master 3: DSP / AI / ARAM-DMA / DI / EXI-MemCard Port (32-bit Big-Endian R/W -> HP3)
    input  logic        dma_req,
    input  logic        dma_we,
    input  logic [25:0] dma_addr,
    input  logic [31:0] dma_wdata,
    output logic        dma_ready,
    output logic [31:0] dma_rdata,

    // Master 4: Gekko CPU / L2 Cache MEM1 Port (8/16/32-bit BE + 32B Burst Cache Fill + Pipelined Writes -> HP0!)
    input  logic        cpu_req,
    input  logic        cpu_we,
    input  logic        cpu_burst,
    input  logic [2:0]  cpu_size,
    input  logic [24:0] cpu_addr,
    input  logic [31:0] cpu_wdata,
    output logic        cpu_ready,
    output logic [31:0] cpu_rdata,
    output logic [63:0] cpu_rdata64,
    output logic        cpu_burst_valid,
    output logic [1:0]  cpu_burst_idx,
    output logic        cpu_wr_outstanding,

    // Snoop pulse to Gekko L2 Cache whenever a non-CPU master writes MEM1
    output logic        l2_snoop_inval,
    output logic [24:0] l2_snoop_addr,

    // -------------------------------------------------------------------------
    // Port 0: 64-bit AXI4 Master -> KV260 ZynqMP S_AXI_HP0_FPD (Gekko CPU/L2)
    // -------------------------------------------------------------------------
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

    // -------------------------------------------------------------------------
    // Port 1: 64-bit AXI4 Master -> KV260 ZynqMP S_AXI_HP2_FPD (Flipper GX + VI)
    // -------------------------------------------------------------------------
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

    // -------------------------------------------------------------------------
    // Port 2: 64-bit AXI4 Master -> KV260 ZynqMP S_AXI_HP3_FPD (DSP/ARAM/AI/DI/MemCard)
    // -------------------------------------------------------------------------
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

    // Phase 16 AXI4 Soft-Reset Quiesce & Live Status
    input  logic        axi_quiesce = 1'b0,
    output logic        axi_idle,
    output logic [2:0]  dbg_cpu_st,
    output logic [2:0]  dbg_gx_st,
    output logic [3:0]  dbg_cpu_b_cnt
);

    // -------------------------------------------------------------------------
    // MI MMIO Registers (0xCC00_4000)
    // -------------------------------------------------------------------------
    logic [15:0] mi_prot [0:7];
    logic [15:0] mi_prot_type;
    logic [15:0] mi_irq_mask;
    logic [15:0] mi_irq_cause;
    logic [15:0] mi_mem_cfg; // 0x28: 2 = 24 MB MEM1

    assign mi_irq = |(mi_irq_mask[4:0] & mi_irq_cause[4:0]);

    integer idx;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (idx = 0; idx < 8; idx = idx + 1) mi_prot[idx] <= 16'd0;
            mi_prot_type <= 16'd0;
            mi_irq_mask  <= 16'd0;
            mi_irq_cause <= 16'd0;
            mi_mem_cfg   <= 16'h0002;
        end else if (mmio_req && mmio_we) begin
            case (mmio_off[7:1])
                7'h00: mi_prot[0]   <= mmio_wdata;
                7'h01: mi_prot[1]   <= mmio_wdata;
                7'h02: mi_prot[2]   <= mmio_wdata;
                7'h03: mi_prot[3]   <= mmio_wdata;
                7'h04: mi_prot[4]   <= mmio_wdata;
                7'h05: mi_prot[5]   <= mmio_wdata;
                7'h06: mi_prot[6]   <= mmio_wdata;
                7'h07: mi_prot[7]   <= mmio_wdata;
                7'h08: mi_prot_type <= mmio_wdata;
                7'h0E: mi_irq_mask  <= mmio_wdata;
                7'h0F: mi_irq_cause <= mi_irq_cause & ~mmio_wdata;
                7'h14: mi_mem_cfg   <= mmio_wdata;
                default: ;
            endcase
        end
    end

    always_comb begin
        case (mmio_off[7:1])
            7'h00: mmio_rdata = mi_prot[0];
            7'h01: mmio_rdata = mi_prot[1];
            7'h02: mmio_rdata = mi_prot[2];
            7'h03: mmio_rdata = mi_prot[3];
            7'h04: mmio_rdata = mi_prot[4];
            7'h05: mmio_rdata = mi_prot[5];
            7'h06: mmio_rdata = mi_prot[6];
            7'h07: mmio_rdata = mi_prot[7];
            7'h08: mmio_rdata = mi_prot_type;
            7'h0E: mmio_rdata = mi_irq_mask;
            7'h0F: mmio_rdata = mi_irq_cause;
            7'h14: mmio_rdata = mi_mem_cfg;
            default: mmio_rdata = 16'd0;
        endcase
    end

    // AXI4 Constant Signals across all 3 ports
    assign m_axi_awid        = 4'd0;  assign m_axi_awlen        = 8'd0;
    assign m_axi_awsize      = 3'b011; assign m_axi_awburst     = 2'b01;
    assign m_axi_awcache     = 4'b0011; assign m_axi_awprot     = 3'b000;
    assign m_axi_wlast       = 1'b1;
    assign m_axi_arid        = 4'd0;
    assign m_axi_arsize      = 3'b011; assign m_axi_arburst     = 2'b01;
    assign m_axi_arcache     = 4'b0011; assign m_axi_arprot     = 3'b000;

    assign m_axi_gx_awid     = 4'd0;  assign m_axi_gx_awlen     = 8'd0;
    assign m_axi_gx_awsize   = 3'b011; assign m_axi_gx_awburst  = 2'b01;
    assign m_axi_gx_awcache  = 4'b0011; assign m_axi_gx_awprot  = 3'b000;
    assign m_axi_gx_wlast    = 1'b1;
    assign m_axi_gx_arid     = 4'd0;  assign m_axi_gx_arlen     = 8'd0;
    assign m_axi_gx_arsize   = 3'b011; assign m_axi_gx_arburst  = 2'b01;
    assign m_axi_gx_arcache  = 4'b0011; assign m_axi_gx_arprot  = 3'b000;

    assign m_axi_dma_awid    = 4'd0;  assign m_axi_dma_awlen    = 8'd0;
    assign m_axi_dma_awsize  = 3'b011; assign m_axi_dma_awburst = 2'b01;
    assign m_axi_dma_awcache = 4'b0011; assign m_axi_dma_awprot = 3'b000;
    assign m_axi_dma_wlast   = 1'b1;
    assign m_axi_dma_arid    = 4'd0;  assign m_axi_dma_arlen    = 8'd0;
    assign m_axi_dma_arsize  = 3'b011; assign m_axi_dma_arburst = 2'b01;
    assign m_axi_dma_arcache = 4'b0011; assign m_axi_dma_arprot = 3'b000;

    // -------------------------------------------------------------------------
    // Shared Helpers: Address Mapping & Big-Endian 128-bit Byte-Lane Packing
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        A_IDLE,
        A_AR,
        A_R,
        A_AW_W,
        A_B
    } axi_st_t;

    function automatic logic [31:0] to_axi_addr(input logic [24:0] pa);
        logic [24:0] pa_safe;
        pa_safe     = (pa >= 25'h180_0000) ? (pa - 25'h180_0000) : pa;
        to_axi_addr = DDR_BASE_ADDR + {7'd0, pa_safe[24:3], 3'b000};
    endfunction

    function automatic logic [31:0] to_axi_addr26(input logic [25:0] pa);
        if (pa[25]) begin
            if (pa[24])
                to_axi_addr26 = MCARD_BASE_ADDR + {11'd0, pa[20:3], 3'b000}; // 2 MB MemCard @ 0x4300_0000
            else
                to_axi_addr26 = ARAM_BASE_ADDR  + {8'd0,  pa[23:3], 3'b000}; // 16 MB ARAM @ 0x4200_0000
        end else begin
            to_axi_addr26 = to_axi_addr(pa[24:0]);
        end
    endfunction

    function automatic logic [127:0] pack_be128(
        input logic [2:0]  off,
        input logic [2:0]  sz,
        input logic [31:0] val
    );
        logic [127:0] d;
        begin
            d = 128'd0;
            case (sz)
                3'd1: d[off*8 +: 8] = val[7:0];
                3'd2: begin
                    d[off*8 +: 8]                   = val[15:8];
                    d[({1'b0, off} + 4'd1)*8 +: 8]  = val[7:0];
                end
                default: begin
                    d[off*8 +: 8]                   = val[31:24];
                    d[({1'b0, off} + 4'd1)*8 +: 8]  = val[23:16];
                    d[({1'b0, off} + 4'd2)*8 +: 8]  = val[15:8];
                    d[({1'b0, off} + 4'd3)*8 +: 8]  = val[7:0];
                end
            endcase
            pack_be128 = d;
        end
    endfunction

    function automatic logic [15:0] pack_strb16(
        input logic [2:0] off,
        input logic [2:0] sz
    );
        case (sz)
            3'd1:    pack_strb16 = 16'h0001 << off;
            3'd2:    pack_strb16 = 16'h0003 << off;
            default: pack_strb16 = 16'h000F << off;
        endcase
    endfunction

    function automatic logic [31:0] unpack_be128(
        input logic [2:0]   off,
        input logic [2:0]   sz,
        input logic [127:0] d
    );
        case (sz)
            3'd1: unpack_be128 = {24'd0, d[{1'b0, off}*8 +: 8]};
            3'd2: unpack_be128 = {16'd0, d[{1'b0, off}*8 +: 8], d[({1'b0, off} + 4'd1)*8 +: 8]};
            default: unpack_be128 = {
                d[{1'b0, off}*8 +: 8],
                d[({1'b0, off} + 4'd1)*8 +: 8],
                d[({1'b0, off} + 4'd2)*8 +: 8],
                d[({1'b0, off} + 4'd3)*8 +: 8]
            };
        endcase
    endfunction

    // =========================================================================
    // PORT 0 (HP0): Dedicated Gekko CPU / L2 Cache AXI4 Engine
    //   - Pipelined AXI4 Writes (up to 8 outstanding BVALIDs -> 1 store / 2 cyc!)
    //   - 32-Byte ARLEN=3 Cache-Line Burst Reads (4 x 64-bit beats -> 5x faster refills!)
    // =========================================================================
    axi_st_t     cpu_st;
    logic [24:0] cpu_lat_addr;
    logic [2:0]  cpu_lat_size;
    logic [31:0] cpu_lat_wdata;
    logic        cpu_lat_split, cpu_beat2;
    logic        cpu_lat_burst;
    logic [1:0]  cpu_beat_cnt;
    logic [31:0] cpu_burst_rdata;
    logic [63:0] cpu_beat1_rdata;
    logic        cpu_aw_done, cpu_w_done;
    logic [3:0]  cpu_b_cnt; // Outstanding AXI4 writes awaiting BVALID (0..8)
    logic [127:0] cpu_w128;
    logic [15:0]  cpu_s16;

    assign m_axi_bready       = 1'b1; // Always ready to retire pipelined write responses
    assign cpu_wr_outstanding = (cpu_b_cnt != 4'd0) || (cpu_st == A_AW_W);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cpu_st          <= A_IDLE;
            cpu_lat_addr    <= 25'd0;
            cpu_lat_size    <= 3'd4;
            cpu_lat_wdata   <= 32'd0;
            cpu_lat_split   <= 1'b0;
            cpu_beat2       <= 1'b0;
            cpu_lat_burst   <= 1'b0;
            cpu_beat_cnt    <= 2'd0;
            cpu_burst_rdata <= 32'd0;
            cpu_beat1_rdata <= 64'd0;
            cpu_aw_done     <= 1'b0;
            cpu_w_done      <= 1'b0;
            cpu_b_cnt       <= 4'd0;
            m_axi_awaddr    <= 32'd0;
            m_axi_awvalid   <= 1'b0;
            m_axi_wdata     <= 64'd0;
            m_axi_wstrb     <= 8'd0;
            m_axi_wvalid    <= 1'b0;
            m_axi_araddr    <= 32'd0;
            m_axi_arlen     <= 8'd0;
            m_axi_arvalid   <= 1'b0;
            m_axi_rready    <= 1'b0;
            cpu_ready       <= 1'b0;
            cpu_rdata       <= 32'd0;
            cpu_rdata64     <= 64'd0;
            cpu_burst_valid <= 1'b0;
            cpu_burst_idx   <= 2'd0;
        end else begin
            logic aw_fin_now;
            logic b_fin_now;
            cpu_ready       <= 1'b0;
            cpu_burst_valid <= 1'b0;
            aw_fin_now       = 1'b0;
            b_fin_now        = m_axi_bvalid && m_axi_bready && (cpu_b_cnt != 4'd0);

            case (cpu_st)
                A_IDLE: begin
                    cpu_beat2 <= 1'b0;
                    if (!axi_quiesce && cpu_req && !cpu_ready) begin
                        logic is_split_w;
                        is_split_w = ({1'b0, cpu_addr[2:0]} + {1'b0, cpu_size}) > 4'd8;
                        if (cpu_we) begin
                            // Pipelined write accept: allow up to 8 outstanding BVALIDs (7 if split)
                            if (cpu_b_cnt < (is_split_w ? 4'd7 : 4'd8)) begin
                                cpu_lat_addr  <= cpu_addr;
                                cpu_lat_size  <= cpu_size;
                                cpu_lat_wdata <= cpu_wdata;
                                cpu_lat_split <= is_split_w;
                                cpu_w128       = pack_be128(cpu_addr[2:0], cpu_size, cpu_wdata);
                                cpu_s16        = pack_strb16(cpu_addr[2:0], cpu_size);
                                m_axi_awaddr  <= to_axi_addr(cpu_addr);
                                m_axi_awvalid <= 1'b1;
                                m_axi_wdata   <= cpu_w128[63:0];
                                m_axi_wstrb   <= cpu_s16[7:0];
                                m_axi_wvalid  <= 1'b1;
                                cpu_aw_done   <= 1'b0;
                                cpu_w_done    <= 1'b0;
                                cpu_st        <= A_AW_W;
                            end
                        end else begin
                            // Strict RAW barrier: wait until all pipelined HP0 writes have BVALID
                            if (cpu_b_cnt == 4'd0) begin
                                cpu_lat_addr  <= cpu_addr;
                                cpu_lat_size  <= cpu_size;
                                cpu_lat_split <= is_split_w;
                                cpu_lat_burst <= cpu_burst && !is_split_w;
                                cpu_beat_cnt  <= 2'd0;
                                if (cpu_burst && !is_split_w) begin
                                    m_axi_araddr <= to_axi_addr({cpu_addr[24:5], 5'b00000});
                                    m_axi_arlen  <= 8'd3; // 4-beat 32-byte cache-line burst!
                                end else begin
                                    m_axi_araddr <= to_axi_addr(cpu_addr);
                                    m_axi_arlen  <= 8'd0;
                                end
                                m_axi_arvalid <= 1'b1;
                                cpu_st        <= A_AR;
                            end
                        end
                    end
                end
                A_AR: begin
                    if (m_axi_arready) begin
                        m_axi_arvalid <= 1'b0;
                        m_axi_rready  <= 1'b1;
                        cpu_st        <= A_R;
                    end
                end
                A_R: begin
                    if (m_axi_rvalid) begin
                        if (cpu_lat_burst) begin
                            logic [31:0] beat_word_w;
                            beat_word_w     = unpack_be128(cpu_lat_addr[2:0], cpu_lat_size, {64'd0, m_axi_rdata});
                            cpu_burst_valid <= 1'b1;
                            cpu_burst_idx   <= cpu_beat_cnt;
                            cpu_rdata64     <= m_axi_rdata;
                            if (cpu_beat_cnt == cpu_lat_addr[4:3])
                                cpu_burst_rdata <= beat_word_w;
                            if (m_axi_rlast || (cpu_beat_cnt == 2'd3)) begin
                                m_axi_rready <= 1'b0;
                                cpu_ready    <= 1'b1;
                                cpu_rdata    <= (cpu_beat_cnt == cpu_lat_addr[4:3]) ? beat_word_w : cpu_burst_rdata;
                                cpu_st       <= A_IDLE;
                            end else begin
                                cpu_beat_cnt <= cpu_beat_cnt + 2'd1;
                            end
                        end else begin
                            m_axi_rready <= 1'b0;
                            if (cpu_lat_split && !cpu_beat2) begin
                                cpu_beat1_rdata <= m_axi_rdata;
                                cpu_beat2       <= 1'b1;
                                m_axi_araddr    <= to_axi_addr(cpu_lat_addr + 25'd8);
                                m_axi_arlen     <= 8'd0;
                                m_axi_arvalid   <= 1'b1;
                                cpu_st          <= A_AR;
                            end else begin
                                cpu_ready   <= 1'b1;
                                cpu_rdata   <= unpack_be128(
                                    cpu_lat_addr[2:0], cpu_lat_size,
                                    cpu_beat2 ? {m_axi_rdata, cpu_beat1_rdata} : {64'd0, m_axi_rdata}
                                );
                                cpu_rdata64 <= m_axi_rdata;
                                cpu_st      <= A_IDLE;
                            end
                        end
                    end
                end
                A_AW_W: begin
                    if (m_axi_awvalid && m_axi_awready) begin m_axi_awvalid <= 1'b0; cpu_aw_done <= 1'b1; end
                    if (m_axi_wvalid  && m_axi_wready)  begin m_axi_wvalid  <= 1'b0; cpu_w_done  <= 1'b1; end
                    if ((cpu_aw_done || (m_axi_awvalid && m_axi_awready)) &&
                        (cpu_w_done  || (m_axi_wvalid  && m_axi_wready))) begin
                        aw_fin_now = 1'b1;
                        if (cpu_lat_split && !cpu_beat2) begin
                            cpu_beat2      <= 1'b1;
                            cpu_w128        = pack_be128(cpu_lat_addr[2:0], cpu_lat_size, cpu_lat_wdata);
                            cpu_s16         = pack_strb16(cpu_lat_addr[2:0], cpu_lat_size);
                            m_axi_awaddr   <= to_axi_addr(cpu_lat_addr + 25'd8);
                            m_axi_awvalid  <= 1'b1;
                            m_axi_wdata    <= cpu_w128[127:64];
                            m_axi_wstrb    <= cpu_s16[15:8];
                            m_axi_wvalid   <= 1'b1;
                            cpu_aw_done    <= 1'b0;
                            cpu_w_done     <= 1'b0;
                            cpu_st         <= A_AW_W;
                        end else begin
                            // Retire write immediately! BVALID is tracked asynchronously via cpu_b_cnt!
                            cpu_ready <= 1'b1;
                            cpu_st    <= A_IDLE;
                        end
                    end
                end
                default: cpu_st <= A_IDLE;
            endcase

            case ({aw_fin_now, b_fin_now})
                2'b10:   cpu_b_cnt <= cpu_b_cnt + 4'd1;
                2'b01:   cpu_b_cnt <= cpu_b_cnt - 4'd1;
                default: ;
            endcase
        end
    end

    // =========================================================================
    // PORT 1 (HP2): Dedicated Flipper GX (EFB Copy + CP/Vtx/Tex) + VI Engine
    // =========================================================================
    axi_st_t     gx_st;
    logic [1:0]  gx_master; // 0=VI, 1=GX_COPY, 2=GX_RD
    logic [24:0] gx_lat_addr;
    logic [2:0]  gx_lat_size;
    logic [31:0] gx_lat_wdata;
    logic        gx_lat_split, gx_beat2;
    logic [63:0] gx_beat1_rdata;
    logic        gx_aw_done, gx_w_done;
    logic [127:0] gx_w128;
    logic [15:0]  gx_s16;
    logic [31:0]  gx_rd_final;
    logic         gx_snoop_pulse;
    logic [24:0]  gx_snoop_addr_r;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gx_st           <= A_IDLE;
            gx_master       <= 2'd0;
            gx_lat_addr     <= 25'd0;
            gx_lat_size     <= 3'd4;
            gx_lat_wdata    <= 32'd0;
            gx_lat_split    <= 1'b0;
            gx_beat2        <= 1'b0;
            gx_beat1_rdata  <= 64'd0;
            gx_aw_done      <= 1'b0;
            gx_w_done       <= 1'b0;
            m_axi_gx_awaddr <= 32'd0;
            m_axi_gx_awvalid<= 1'b0;
            m_axi_gx_wdata  <= 64'd0;
            m_axi_gx_wstrb  <= 8'd0;
            m_axi_gx_wvalid <= 1'b0;
            m_axi_gx_bready <= 1'b0;
            m_axi_gx_araddr <= 32'd0;
            m_axi_gx_arvalid<= 1'b0;
            m_axi_gx_rready <= 1'b0;
            vi_ready        <= 1'b0; vi_rdata    <= 32'd0;
            gx_ready        <= 1'b0; gx_rdata    <= 32'd0;
            gx_rd_ready     <= 1'b0; gx_rd_rdata <= 32'd0;
            gx_snoop_pulse  <= 1'b0; gx_snoop_addr_r <= 25'd0;
        end else begin
            vi_ready       <= 1'b0;
            gx_ready       <= 1'b0;
            gx_rd_ready    <= 1'b0;
            gx_snoop_pulse <= 1'b0;

            case (gx_st)
                A_IDLE: begin
                    gx_beat2 <= 1'b0;
                    if (!axi_quiesce && vi_req && !vi_ready) begin
                        gx_master       <= 2'd0;
                        gx_lat_addr     <= vi_addr;
                        gx_lat_size     <= 3'd4;
                        gx_lat_split    <= ({1'b0, vi_addr[2:0]} + 4'd4) > 4'd8;
                        m_axi_gx_araddr <= to_axi_addr(vi_addr);
                        m_axi_gx_arvalid<= 1'b1;
                        gx_st           <= A_AR;
                    end else if (!axi_quiesce && gx_req && !gx_ready) begin
                        gx_master       <= 2'd1;
                        gx_lat_addr     <= gx_addr;
                        gx_lat_size     <= 3'd4;
                        gx_lat_wdata    <= gx_wdata;
                        gx_lat_split    <= ({1'b0, gx_addr[2:0]} + 4'd4) > 4'd8;
                        if (gx_we) begin
                            gx_w128          = pack_be128(gx_addr[2:0], 3'd4, gx_wdata);
                            gx_s16           = pack_strb16(gx_addr[2:0], 3'd4);
                            m_axi_gx_awaddr <= to_axi_addr(gx_addr);
                            m_axi_gx_awvalid<= 1'b1;
                            m_axi_gx_wdata  <= gx_w128[63:0];
                            m_axi_gx_wstrb  <= gx_s16[7:0];
                            m_axi_gx_wvalid <= 1'b1;
                            gx_aw_done      <= 1'b0;
                            gx_w_done       <= 1'b0;
                            gx_snoop_pulse  <= 1'b1;
                            gx_snoop_addr_r <= gx_addr;
                            gx_st           <= A_AW_W;
                        end else begin
                            m_axi_gx_araddr <= to_axi_addr(gx_addr);
                            m_axi_gx_arvalid<= 1'b1;
                            gx_st           <= A_AR;
                        end
                    end else if (!axi_quiesce && gx_rd_req && !gx_rd_ready) begin
                        gx_master       <= 2'd2;
                        gx_lat_addr     <= gx_rd_addr;
                        gx_lat_size     <= gx_rd_size;
                        gx_lat_split    <= ({1'b0, gx_rd_addr[2:0]} + {1'b0, gx_rd_size}) > 4'd8;
                        m_axi_gx_araddr <= to_axi_addr(gx_rd_addr);
                        m_axi_gx_arvalid<= 1'b1;
                        gx_st           <= A_AR;
                    end
                end
                A_AR: begin
                    if (m_axi_gx_arready) begin
                        m_axi_gx_arvalid <= 1'b0;
                        m_axi_gx_rready  <= 1'b1;
                        gx_st            <= A_R;
                    end
                end
                A_R: begin
                    if (m_axi_gx_rvalid) begin
                        m_axi_gx_rready <= 1'b0;
                        if (gx_lat_split && !gx_beat2) begin
                            gx_beat1_rdata  <= m_axi_gx_rdata;
                            gx_beat2        <= 1'b1;
                            m_axi_gx_araddr <= to_axi_addr(gx_lat_addr + 25'd8);
                            m_axi_gx_arvalid<= 1'b1;
                            gx_st           <= A_AR;
                        end else begin
                            gx_rd_final = unpack_be128(
                                gx_lat_addr[2:0], gx_lat_size,
                                gx_beat2 ? {m_axi_gx_rdata, gx_beat1_rdata} : {64'd0, m_axi_gx_rdata}
                            );
                            case (gx_master)
                                2'd0: begin vi_ready    <= 1'b1; vi_rdata    <= gx_rd_final; end
                                2'd1: begin gx_ready    <= 1'b1; gx_rdata    <= gx_rd_final; end
                                2'd2: begin gx_rd_ready <= 1'b1; gx_rd_rdata <= gx_rd_final; end
                                default: ;
                            endcase
                            gx_st <= A_IDLE;
                        end
                    end
                end
                A_AW_W: begin
                    if (m_axi_gx_awvalid && m_axi_gx_awready) begin m_axi_gx_awvalid <= 1'b0; gx_aw_done <= 1'b1; end
                    if (m_axi_gx_wvalid  && m_axi_gx_wready)  begin m_axi_gx_wvalid  <= 1'b0; gx_w_done  <= 1'b1; end
                    if ((gx_aw_done || (m_axi_gx_awvalid && m_axi_gx_awready)) &&
                        (gx_w_done  || (m_axi_gx_wvalid  && m_axi_gx_wready))) begin
                        m_axi_gx_bready <= 1'b1;
                        gx_st           <= A_B;
                    end
                end
                A_B: begin
                    if (m_axi_gx_bvalid) begin
                        m_axi_gx_bready <= 1'b0;
                        if (gx_lat_split && !gx_beat2) begin
                            gx_beat2        <= 1'b1;
                            gx_w128          = pack_be128(gx_lat_addr[2:0], gx_lat_size, gx_lat_wdata);
                            gx_s16           = pack_strb16(gx_lat_addr[2:0], gx_lat_size);
                            m_axi_gx_awaddr <= to_axi_addr(gx_lat_addr + 25'd8);
                            m_axi_gx_awvalid<= 1'b1;
                            m_axi_gx_wdata  <= gx_w128[127:64];
                            m_axi_gx_wstrb  <= gx_s16[15:8];
                            m_axi_gx_wvalid <= 1'b1;
                            gx_aw_done      <= 1'b0;
                            gx_w_done       <= 1'b0;
                            gx_st           <= A_AW_W;
                        end else begin
                            gx_ready <= 1'b1;
                            gx_st    <= A_IDLE;
                        end
                    end
                end
                default: gx_st <= A_IDLE;
            endcase
        end
    end

    // =========================================================================
    // PORT 2 (HP3): Dedicated DSP / AI / ARAM-DMA / DI / EXI-MemCard Engine
    // =========================================================================
    axi_st_t     dma_st;
    logic [25:0] dma_lat_addr;
    logic [31:0] dma_lat_wdata;
    logic        dma_lat_split, dma_beat2;
    logic [63:0] dma_beat1_rdata;
    logic        dma_aw_done, dma_w_done;
    logic [127:0] dma_w128;
    logic [15:0]  dma_s16;
    logic         dma_snoop_pulse;
    logic [24:0]  dma_snoop_addr_r;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dma_st           <= A_IDLE;
            dma_lat_addr     <= 26'd0;
            dma_lat_wdata    <= 32'd0;
            dma_lat_split    <= 1'b0;
            dma_beat2        <= 1'b0;
            dma_beat1_rdata  <= 64'd0;
            dma_aw_done      <= 1'b0;
            dma_w_done       <= 1'b0;
            m_axi_dma_awaddr <= 32'd0;
            m_axi_dma_awvalid<= 1'b0;
            m_axi_dma_wdata  <= 64'd0;
            m_axi_dma_wstrb  <= 8'd0;
            m_axi_dma_wvalid <= 1'b0;
            m_axi_dma_bready <= 1'b0;
            m_axi_dma_araddr <= 32'd0;
            m_axi_dma_arvalid<= 1'b0;
            m_axi_dma_rready <= 1'b0;
            dma_ready        <= 1'b0;
            dma_rdata        <= 32'd0;
            dma_snoop_pulse  <= 1'b0;
            dma_snoop_addr_r <= 25'd0;
        end else begin
            dma_ready       <= 1'b0;
            dma_snoop_pulse <= 1'b0;

            case (dma_st)
                A_IDLE: begin
                    dma_beat2 <= 1'b0;
                    if (!axi_quiesce && dma_req && !dma_ready) begin
                        dma_lat_addr  <= dma_addr;
                        dma_lat_wdata <= dma_wdata;
                        dma_lat_split <= ({1'b0, dma_addr[2:0]} + 4'd4) > 4'd8;
                        if (dma_we) begin
                            dma_w128          = pack_be128(dma_addr[2:0], 3'd4, dma_wdata);
                            dma_s16           = pack_strb16(dma_addr[2:0], 3'd4);
                            m_axi_dma_awaddr <= to_axi_addr26(dma_addr);
                            m_axi_dma_awvalid<= 1'b1;
                            m_axi_dma_wdata  <= dma_w128[63:0];
                            m_axi_dma_wstrb  <= dma_s16[7:0];
                            m_axi_dma_wvalid <= 1'b1;
                            dma_aw_done      <= 1'b0;
                            dma_w_done       <= 1'b0;
                            dma_snoop_pulse  <= !dma_addr[25];
                            dma_snoop_addr_r <= dma_addr[24:0];
                            dma_st           <= A_AW_W;
                        end else begin
                            m_axi_dma_araddr <= to_axi_addr26(dma_addr);
                            m_axi_dma_arvalid<= 1'b1;
                            dma_st           <= A_AR;
                        end
                    end
                end
                A_AR: begin
                    if (m_axi_dma_arready) begin
                        m_axi_dma_arvalid <= 1'b0;
                        m_axi_dma_rready  <= 1'b1;
                        dma_st            <= A_R;
                    end
                end
                A_R: begin
                    if (m_axi_dma_rvalid) begin
                        m_axi_dma_rready <= 1'b0;
                        if (dma_lat_split && !dma_beat2) begin
                            dma_beat1_rdata  <= m_axi_dma_rdata;
                            dma_beat2        <= 1'b1;
                            m_axi_dma_araddr <= to_axi_addr26(dma_lat_addr + 26'd8);
                            m_axi_dma_arvalid<= 1'b1;
                            dma_st           <= A_AR;
                        end else begin
                            dma_ready <= 1'b1;
                            dma_rdata <= unpack_be128(
                                dma_lat_addr[2:0], 3'd4,
                                dma_beat2 ? {m_axi_dma_rdata, dma_beat1_rdata} : {64'd0, m_axi_dma_rdata}
                            );
                            dma_st <= A_IDLE;
                        end
                    end
                end
                A_AW_W: begin
                    if (m_axi_dma_awvalid && m_axi_dma_awready) begin m_axi_dma_awvalid <= 1'b0; dma_aw_done <= 1'b1; end
                    if (m_axi_dma_wvalid  && m_axi_dma_wready)  begin m_axi_dma_wvalid  <= 1'b0; dma_w_done  <= 1'b1; end
                    if ((dma_aw_done || (m_axi_dma_awvalid && m_axi_dma_awready)) &&
                        (dma_w_done  || (m_axi_dma_wvalid  && m_axi_dma_wready))) begin
                        m_axi_dma_bready <= 1'b1;
                        dma_st           <= A_B;
                    end
                end
                A_B: begin
                    if (m_axi_dma_bvalid) begin
                        m_axi_dma_bready <= 1'b0;
                        if (dma_lat_split && !dma_beat2) begin
                            dma_beat2        <= 1'b1;
                            dma_w128          = pack_be128(dma_lat_addr[2:0], 3'd4, dma_lat_wdata);
                            dma_s16           = pack_strb16(dma_lat_addr[2:0], 3'd4);
                            m_axi_dma_awaddr <= to_axi_addr26(dma_lat_addr + 26'd8);
                            m_axi_dma_awvalid<= 1'b1;
                            m_axi_dma_wdata  <= dma_w128[127:64];
                            m_axi_dma_wstrb  <= dma_s16[15:8];
                            m_axi_dma_wvalid <= 1'b1;
                            dma_aw_done      <= 1'b0;
                            dma_w_done       <= 1'b0;
                            dma_st           <= A_AW_W;
                        end else begin
                            dma_ready <= 1'b1;
                            dma_st    <= A_IDLE;
                        end
                    end
                end
                default: dma_st <= A_IDLE;
            endcase
        end
    end

    // =========================================================================
    // Combined L2 Cache Snoop Arbiter (1-entry buffer so simultaneous GX+DMA
    // MEM1 writes NEVER drop an L2 snoop invalidation)
    // =========================================================================
    logic        snoop_pend;
    logic [24:0] snoop_pend_addr;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            l2_snoop_inval  <= 1'b0;
            l2_snoop_addr   <= 25'd0;
            snoop_pend      <= 1'b0;
            snoop_pend_addr <= 25'd0;
        end else begin
            l2_snoop_inval <= 1'b0;
            if (gx_snoop_pulse && dma_snoop_pulse) begin
                l2_snoop_inval  <= 1'b1;
                l2_snoop_addr   <= gx_snoop_addr_r;
                snoop_pend      <= 1'b1;
                snoop_pend_addr <= dma_snoop_addr_r;
            end else if (gx_snoop_pulse) begin
                l2_snoop_inval <= 1'b1;
                l2_snoop_addr  <= gx_snoop_addr_r;
            end else if (dma_snoop_pulse) begin
                l2_snoop_inval <= 1'b1;
                l2_snoop_addr  <= dma_snoop_addr_r;
            end else if (snoop_pend) begin
                l2_snoop_inval <= 1'b1;
                l2_snoop_addr  <= snoop_pend_addr;
                snoop_pend     <= 1'b0;
            end
        end
    end

    assign axi_idle = (cpu_st == A_IDLE) && (cpu_b_cnt == 4'd0) &&
                      (gx_st  == A_IDLE) && (dma_st    == A_IDLE) &&
                      !m_axi_arvalid     && !m_axi_awvalid     && !m_axi_wvalid     &&
                      !m_axi_gx_arvalid  && !m_axi_gx_awvalid  && !m_axi_gx_wvalid  &&
                      !m_axi_dma_arvalid && !m_axi_dma_awvalid && !m_axi_dma_wvalid;
    assign dbg_cpu_st    = cpu_st;
    assign dbg_gx_st     = gx_st;
    assign dbg_cpu_b_cnt = cpu_b_cnt;

endmodule
