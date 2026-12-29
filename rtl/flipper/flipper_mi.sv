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

    // Master 1: GX WGP + EFB->XFB / EFB->TEX DMA (32-bit BE + 32B AWLEN=3 Bursts -> HP2)
    input  logic         gx_req,
    input  logic         gx_we,
    input  logic         gx_burst       = 1'b0,
    input  logic         gx_snoop_skip  = 1'b0,
    input  logic [24:0]  gx_addr,
    input  logic [31:0]  gx_wdata,
    input  logic [255:0] gx_wdata256    = 256'd0,
    output logic         gx_ready,
    output logic [31:0]  gx_rdata,
    output logic         gx_wr_outstanding,

    // Master 2: GX CP / Vertex Array / Display List / Texture Reader (8/16/32-bit BE + 32B ARLEN=3 Bursts -> HP2)
    input  logic         gx_rd_req,
    input  logic         gx_rd_burst    = 1'b0,
    input  logic [2:0]   gx_rd_size,
    input  logic [24:0]  gx_rd_addr,
    output logic         gx_rd_ready,
    output logic [31:0]  gx_rd_rdata,
    output logic [63:0]  gx_rd_rdata64,
    output logic         gx_rd_burst_valid,
    output logic [1:0]   gx_rd_burst_idx,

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
    input  logic [24:0]  cpu_addr,
    input  logic [31:0]  cpu_wdata,
    input  logic [255:0] cpu_wdata256 = 256'd0,
    output logic         cpu_ready,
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

    // Registered MI interrupt output (Wave 2 S8: breaks MI-side combinational irq -> u_pi -> u_gekko cone!)
    integer idx;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (idx = 0; idx < 8; idx = idx + 1) mi_prot[idx] <= 16'd0;
            mi_prot_type <= 16'd0;
            mi_irq_mask  <= 16'd0;
            mi_irq_cause <= 16'd0;
            mi_mem_cfg   <= 16'h0002;
            mi_irq       <= 1'b0;
        end else begin
            mi_irq <= |(mi_irq_mask[4:0] & mi_irq_cause[4:0]);
            if (mmio_req && mmio_we) begin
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

    // AXI4 Constant Signals across all 3 ports (HP0 AWLEN/WLAST registered for 32B AWLEN=3 WB bursts!)
    assign m_axi_awid        = 4'd0;
    assign m_axi_awsize      = 3'b011; assign m_axi_awburst     = 2'b01;
    assign m_axi_awcache     = 4'b0011; assign m_axi_awprot     = 3'b000;
    assign m_axi_arid        = 4'd0;
    assign m_axi_arsize      = 3'b011; assign m_axi_arburst     = 2'b01;
    assign m_axi_arcache     = 4'b0011; assign m_axi_arprot     = 3'b000;

    assign m_axi_gx_awid     = 4'd0;
    assign m_axi_gx_awsize   = 3'b011; assign m_axi_gx_awburst  = 2'b01;
    assign m_axi_gx_awcache  = 4'b0011; assign m_axi_gx_awprot  = 3'b000;
    assign m_axi_gx_arid     = 4'd0;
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
    // Cross-port AXI4 BVALID write-ordering signals (prevent cross-port RAW/WAW before BVALID!)
    axi_st_t     cpu_st, gx_rd_st, gx_wr_st, dma_st;
    logic [3:0]  gx_b_cnt;  // Up to 8 outstanding posted writes on HP2!
    logic [3:0]  gx_snoop_pend_cnt;
    logic        dma_snoop_pulse;
    logic [1:0]  dma_snoop_hold; // Delays MEM1 dma_ready 2 cyc so l2_snoop_inval enters L1/L2 before peripheral IRQ!
    wire         dma_wr_outstanding = (dma_st == A_AW_W) || (dma_st == A_B) ||
                                      dma_snoop_pulse || (dma_snoop_hold != 2'd0) || l2_snoop_inval;
    // MI-1: 32B-line CAM state for HP2 (GX) and HP3 (DMA) cross-port hazard checks
    logic [7:0]  gx_wr_cam_v;
    logic [21:0] gx_b_meta_addr  [0:7]; // PA[24:3] (8-byte slot base; [21:2] = PA[24:5])
    logic [24:0] gx_rd_lat_addr, gx_wr_lat_addr;
    logic        gx_rd_lat_split, gx_wr_lat_split;
    logic        dma_lat_split;
    logic [24:0] dma_snoop_addr_r;
    logic [24:0] cpu_lat_addr;
    logic [2:0]  cpu_lat_size;
    logic [31:0] cpu_lat_wdata;
    logic        cpu_lat_split, cpu_beat2;
    logic        cpu_lat_burst;
    logic [1:0]  cpu_beat_cnt;
    logic [1:0]  cpu_w_beat;
    logic [255:0] cpu_lat_w256;
    logic [31:0] cpu_burst_rdata;
    logic [63:0] cpu_beat1_rdata;
    logic        cpu_aw_done, cpu_w_done;
    logic [3:0]  cpu_b_cnt; // Outstanding AXI4 writes awaiting BVALID (0..8)
    logic [127:0] cpu_w128;
    logic [15:0]  cpu_s16;

    // 8-Entry Posted-Write Address CAM (S6-d: replaces global cpu_b_cnt==0 read barrier!)
    // Non-overlapping HP0 reads (especially I$ fills & unrelated loads!) launch immediately without BVALID stall!
    logic [7:0]  cpu_wr_cam_v;
    logic [19:0] cpu_wr_cam_line [0:7]; // PA[24:5] (32-byte cache-line granularity)
    logic [2:0]  cpu_wr_cam_wptr, cpu_wr_cam_rptr;

    wire         cpu_rd_is_split = ({1'b0, cpu_addr[2:0]} + {1'b0, cpu_size}) > 4'd8;
    wire [24:0]  cpu_rd_next8    = cpu_addr + 25'd8;
    logic        cpu_raw_hazard;
    always_comb begin
        cpu_raw_hazard = 1'b0;
        for (int ci = 0; ci < 8; ci = ci + 1) begin
            if (cpu_wr_cam_v[ci] &&
                ((cpu_wr_cam_line[ci] == cpu_addr[24:5]) ||
                 (cpu_rd_is_split && (cpu_wr_cam_line[ci] == cpu_rd_next8[24:5]))))
                cpu_raw_hazard = 1'b1;
        end
    end

    assign m_axi_bready       = 1'b1; // Always ready to retire pipelined write responses
    // MI-1: 32B-line Address-CAM cross-port hazard functions (exact RAW/WAW ordering without global stalls!)
    wire [24:0] cpu_lat_next8   = cpu_lat_addr   + 25'd8;
    wire [24:0] gx_wr_lat_next8 = gx_wr_lat_addr + 25'd8;
    wire [24:0] gx_rd_lat_next8 = gx_rd_lat_addr + 25'd8;
    wire [25:0] dma_lat_next8   = dma_lat_addr   + 26'd8;

    function automatic logic gx_wr_haz_line(input logic [19:0] p0, input logic is_sp, input logic [19:0] p1);
        logic h;
        h = 1'b0;
        for (int gi = 0; gi < 8; gi = gi + 1) begin
            if (gx_wr_cam_v[gi] && ((gx_b_meta_addr[gi][21:2] == p0) || (is_sp && (gx_b_meta_addr[gi][21:2] == p1))))
                h = 1'b1;
        end
        if (gx_wr_st == A_AW_W) begin
            if ((gx_wr_lat_addr[24:5] == p0) || (is_sp && (gx_wr_lat_addr[24:5] == p1))) h = 1'b1;
            if (gx_wr_lat_split && ((gx_wr_lat_next8[24:5] == p0) || (is_sp && (gx_wr_lat_next8[24:5] == p1)))) h = 1'b1;
        end
        if (l2_snoop_inval && ((l2_snoop_addr[24:5] == p0) || (is_sp && (l2_snoop_addr[24:5] == p1))))
            h = 1'b1;
        return h;
    endfunction

    // GX-M1: Reciprocal 1-line WAR check so HP2 writes never overtake an active HP2 read to the same 32B line
    function automatic logic gx_rd_haz_line(input logic [19:0] p0, input logic is_sp, input logic [19:0] p1);
        logic h;
        h = 1'b0;
        if (gx_rd_st != A_IDLE) begin
            if ((gx_rd_lat_addr[24:5] == p0) || (is_sp && (gx_rd_lat_addr[24:5] == p1))) h = 1'b1;
            if (gx_rd_lat_split && ((gx_rd_lat_next8[24:5] == p0) || (is_sp && (gx_rd_lat_next8[24:5] == p1)))) h = 1'b1;
        end
        return h;
    endfunction

    function automatic logic dma_wr_haz_line(input logic [19:0] p0, input logic is_sp, input logic [19:0] p1);
        logic h;
        h = 1'b0;
        if (((dma_st == A_AW_W) || (dma_st == A_B)) && !dma_lat_addr[25]) begin
            if ((dma_lat_addr[24:5] == p0) || (is_sp && (dma_lat_addr[24:5] == p1))) h = 1'b1;
            if (dma_lat_split && ((dma_lat_next8[24:5] == p0) || (is_sp && (dma_lat_next8[24:5] == p1)))) h = 1'b1;
        end
        if (dma_snoop_pulse || (dma_snoop_hold != 2'd0)) begin
            if ((dma_snoop_addr_r[24:5] == p0) || (is_sp && (dma_snoop_addr_r[24:5] == p1))) h = 1'b1;
        end
        if (l2_snoop_inval && ((l2_snoop_addr[24:5] == p0) || (is_sp && (l2_snoop_addr[24:5] == p1))))
            h = 1'b1;
        return h;
    endfunction

    wire [4:0] gx_meta_used    = {1'b0, gx_b_cnt} + {1'b0, gx_snoop_pend_cnt};
    wire       cpu_wr_is_split = ({1'b0, cpu_addr[2:0]} + {1'b0, cpu_size}) > 4'd8;
    wire       cpu_xport_haz   = gx_wr_haz_line(cpu_addr[24:5], cpu_rd_is_split, cpu_rd_next8[24:5]) ||
                                 dma_wr_haz_line(cpu_addr[24:5], cpu_rd_is_split, cpu_rd_next8[24:5]);
    wire       cpu_wr_launch   = (cpu_st == A_IDLE) && !axi_quiesce && cpu_req && !cpu_ready && cpu_we &&
                                 (cpu_b_cnt < (cpu_wr_is_split ? 4'd7 : 4'd8)) && !cpu_xport_haz;

    function automatic logic cpu_wr_haz_line(input logic [19:0] p0, input logic is_sp, input logic [19:0] p1);
        logic h;
        h = 1'b0;
        for (int ci = 0; ci < 8; ci = ci + 1) begin
            if (cpu_wr_cam_v[ci] && ((cpu_wr_cam_line[ci] == p0) || (is_sp && (cpu_wr_cam_line[ci] == p1))))
                h = 1'b1;
        end
        if (cpu_st == A_AW_W) begin
            if ((cpu_lat_addr[24:5] == p0) || (is_sp && (cpu_lat_addr[24:5] == p1))) h = 1'b1;
            if (cpu_lat_split && ((cpu_lat_next8[24:5] == p0) || (is_sp && (cpu_lat_next8[24:5] == p1)))) h = 1'b1;
        end
        if (cpu_wr_launch) begin
            if ((cpu_addr[24:5] == p0) || (is_sp && (cpu_addr[24:5] == p1))) h = 1'b1;
            if (cpu_wr_is_split && ((cpu_rd_next8[24:5] == p0) || (is_sp && (cpu_rd_next8[24:5] == p1)))) h = 1'b1;
        end
        return h;
    endfunction

    wire        vi_is_split     = ({1'b0, vi_addr[2:0]} + 4'd4) > 4'd8;
    wire [24:0] vi_next8        = vi_addr + 25'd8;
    wire        vi_xport_haz    = cpu_wr_haz_line(vi_addr[24:5], vi_is_split, vi_next8[24:5]) ||
                                  dma_wr_haz_line(vi_addr[24:5], vi_is_split, vi_next8[24:5]);

    wire        gx_wr_is_burst  = gx_we && gx_burst && (gx_addr[4:0] == 5'd0);
    wire        gx_wr_is_split  = !gx_wr_is_burst && (({1'b0, gx_addr[2:0]} + 4'd4) > 4'd8);
    wire [24:0] gx_next8        = gx_addr + 25'd8;
    wire        gx_xport_haz    = cpu_wr_haz_line(gx_addr[24:5], gx_wr_is_split, gx_next8[24:5]) ||
                                  dma_wr_haz_line(gx_addr[24:5], gx_wr_is_split, gx_next8[24:5]);

    wire        gx_rd_is_burst  = gx_rd_burst && (gx_rd_addr[4:0] == 5'd0);
    wire        gx_rd_is_split  = !gx_rd_is_burst && (({1'b0, gx_rd_addr[2:0]} + {1'b0, gx_rd_size}) > 4'd8);
    wire [24:0] gx_rd_next8     = gx_rd_addr + 25'd8;
    wire        gx_rd_xport_haz = cpu_wr_haz_line(gx_rd_addr[24:5], gx_rd_is_split, gx_rd_next8[24:5]) ||
                                  dma_wr_haz_line(gx_rd_addr[24:5], gx_rd_is_split, gx_rd_next8[24:5]);

    wire        vi_same_haz     = gx_wr_haz_line(vi_addr[24:5], vi_is_split, vi_next8[24:5]);
    wire        gx_same_haz     = gx_wr_haz_line(gx_addr[24:5], gx_wr_is_split, gx_next8[24:5]);
    wire        gx_rd_same_haz  = gx_wr_haz_line(gx_rd_addr[24:5], gx_rd_is_split, gx_rd_next8[24:5]);
    wire        gx_wr_war_haz   = gx_rd_haz_line(gx_addr[24:5], gx_wr_is_split, gx_next8[24:5]);

    wire        gx_wr_launch    = (gx_wr_st == A_IDLE) && !axi_quiesce &&
                                  gx_req && !gx_ready && gx_we &&
                                  (gx_meta_used < (gx_wr_is_split ? 5'd7 : 5'd8)) && !gx_xport_haz && !gx_wr_war_haz;
    wire        vi_launch_haz   = gx_wr_launch && ((gx_addr[24:5] == vi_addr[24:5]) || (vi_is_split && (gx_addr[24:5] == vi_next8[24:5])) ||
                                                   (gx_wr_is_split && ((gx_next8[24:5] == vi_addr[24:5]) || (vi_is_split && (gx_next8[24:5] == vi_next8[24:5])))));
    wire        gx_rd_launch_haz = gx_wr_launch && ((gx_addr[24:5] == gx_rd_addr[24:5]) || (gx_rd_is_split && (gx_addr[24:5] == gx_rd_next8[24:5])) ||
                                                    (gx_wr_is_split && ((gx_next8[24:5] == gx_rd_addr[24:5]) || (gx_rd_is_split && (gx_next8[24:5] == gx_rd_next8[24:5])))));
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
            cpu_w_beat      <= 2'd0;
            cpu_lat_w256    <= 256'd0;
            cpu_burst_rdata <= 32'd0;
            cpu_beat1_rdata <= 64'd0;
            cpu_aw_done     <= 1'b0;
            cpu_w_done      <= 1'b0;
            cpu_b_cnt       <= 4'd0;
            cpu_wr_cam_v    <= 8'd0;
            cpu_wr_cam_wptr <= 3'd0;
            cpu_wr_cam_rptr <= 3'd0;
            for (int ci = 0; ci < 8; ci = ci + 1) cpu_wr_cam_line[ci] <= 20'd0;
            m_axi_awaddr    <= 32'd0;
            m_axi_awlen     <= 8'd0;
            m_axi_awvalid   <= 1'b0;
            m_axi_wdata     <= 64'd0;
            m_axi_wstrb     <= 8'd0;
            m_axi_wlast     <= 1'b1;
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
                        logic is_burst_w, is_split_w;
                        is_burst_w = cpu_we && cpu_burst && (cpu_addr[4:0] == 5'd0);
                        is_split_w = !is_burst_w && (({1'b0, cpu_addr[2:0]} + {1'b0, cpu_size}) > 4'd8);
                        if (cpu_we) begin
                            // Pipelined write accept: 32B AWLEN=3 WB burst or 1/2/4B write (up to 8 outstanding BVALIDs)
                            if ((cpu_b_cnt < (is_split_w ? 4'd7 : 4'd8)) && !cpu_xport_haz) begin
                                cpu_lat_addr  <= cpu_addr;
                                cpu_lat_size  <= cpu_size;
                                cpu_lat_wdata <= cpu_wdata;
                                cpu_lat_w256  <= cpu_wdata256;
                                cpu_lat_burst <= is_burst_w;
                                cpu_lat_split <= is_split_w;
                                cpu_w_beat    <= 2'd0;
                                cpu_aw_done   <= 1'b0;
                                cpu_w_done    <= 1'b0;
                                if (is_burst_w) begin
                                    m_axi_awaddr  <= to_axi_addr(cpu_addr);
                                    m_axi_awlen   <= 8'd3;
                                    m_axi_awvalid <= 1'b1;
                                    m_axi_wdata   <= cpu_wdata256[63:0];
                                    m_axi_wstrb   <= 8'hFF;
                                    m_axi_wlast   <= 1'b0;
                                    m_axi_wvalid  <= 1'b1;
                                end else begin
                                    cpu_w128       = pack_be128(cpu_addr[2:0], cpu_size, cpu_wdata);
                                    cpu_s16        = pack_strb16(cpu_addr[2:0], cpu_size);
                                    m_axi_awaddr  <= to_axi_addr(cpu_addr);
                                    m_axi_awlen   <= 8'd0;
                                    m_axi_awvalid <= 1'b1;
                                    m_axi_wdata   <= cpu_w128[63:0];
                                    m_axi_wstrb   <= cpu_s16[7:0];
                                    m_axi_wlast   <= 1'b1;
                                    m_axi_wvalid  <= 1'b1;
                                end
                                cpu_st        <= A_AW_W;
                            end
                        end else begin
                            // Address-CAM RAW hazard check: only wait if read overlaps an outstanding HP0 write line!
                            if (!cpu_raw_hazard && !cpu_xport_haz) begin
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
                    if (cpu_lat_burst) begin
                        logic w_last_now;
                        w_last_now = m_axi_wvalid && m_axi_wready && (cpu_w_beat == 2'd3);
                        if (m_axi_wvalid && m_axi_wready) begin
                            if (cpu_w_beat != 2'd3) begin
                                logic [1:0] nxt_wb;
                                nxt_wb       = cpu_w_beat + 2'd1;
                                cpu_w_beat  <= nxt_wb;
                                m_axi_wdata <= cpu_lat_w256[nxt_wb*64 +: 64];
                                m_axi_wlast <= (nxt_wb == 2'd3);
                            end else begin
                                m_axi_wvalid <= 1'b0;
                                cpu_w_done   <= 1'b1;
                            end
                        end
                        if ((cpu_aw_done || (m_axi_awvalid && m_axi_awready)) &&
                            (cpu_w_done  || w_last_now)) begin
                            aw_fin_now = 1'b1;
                            cpu_ready <= 1'b1;
                            cpu_st    <= A_IDLE;
                        end
                    end else begin
                        if (m_axi_wvalid && m_axi_wready) begin m_axi_wvalid <= 1'b0; cpu_w_done <= 1'b1; end
                        if ((cpu_aw_done || (m_axi_awvalid && m_axi_awready)) &&
                            (cpu_w_done  || (m_axi_wvalid  && m_axi_wready))) begin
                            aw_fin_now = 1'b1;
                            if (cpu_lat_split && !cpu_beat2) begin
                                cpu_beat2      <= 1'b1;
                                cpu_w128        = pack_be128(cpu_lat_addr[2:0], cpu_lat_size, cpu_lat_wdata);
                                cpu_s16         = pack_strb16(cpu_lat_addr[2:0], cpu_lat_size);
                                m_axi_awaddr   <= to_axi_addr(cpu_lat_addr + 25'd8);
                                m_axi_awlen    <= 8'd0;
                                m_axi_awvalid  <= 1'b1;
                                m_axi_wdata    <= cpu_w128[127:64];
                                m_axi_wstrb    <= cpu_s16[15:8];
                                m_axi_wlast    <= 1'b1;
                                m_axi_wvalid   <= 1'b1;
                                cpu_aw_done    <= 1'b0;
                                cpu_w_done     <= 1'b0;
                                cpu_st         <= A_AW_W;
                            end else begin
                                cpu_ready <= 1'b1;
                                cpu_st    <= A_IDLE;
                            end
                        end
                    end
                end
                default: cpu_st <= A_IDLE;
            endcase

            if (aw_fin_now) begin
                logic [24:0] wr_pa_done;
                wr_pa_done = cpu_beat2 ? (cpu_lat_addr + 25'd8) : cpu_lat_addr;
                cpu_wr_cam_v[cpu_wr_cam_wptr]    <= 1'b1;
                cpu_wr_cam_line[cpu_wr_cam_wptr] <= wr_pa_done[24:5];
                cpu_wr_cam_wptr                  <= cpu_wr_cam_wptr + 3'd1;
            end
            if (b_fin_now) begin
                cpu_wr_cam_v[cpu_wr_cam_rptr] <= 1'b0;
                cpu_wr_cam_rptr               <= cpu_wr_cam_rptr + 3'd1;
            end

            case ({aw_fin_now, b_fin_now})
                2'b10:   cpu_b_cnt <= cpu_b_cnt + 4'd1;
                2'b01:   cpu_b_cnt <= cpu_b_cnt - 4'd1;
                default: ;
            endcase
        end
    end

    // =========================================================================
    // PORT 1 (HP2): Dedicated Flipper GX (WGP + EFB Copy + CP/Vtx/Tex) + VI Engine
    // Wave 1 (S2a + C1): 64-bit ARLEN/AWLEN=3 32B bursts, async BVALID (up to 8
    // outstanding posted writes, zero A_B stall), RAW barrier, and commit-time L2 snoops!
    // =========================================================================
    function automatic logic [63:0] pack_be64_beat(input logic [255:0] line256, input logic [1:0] beat);
        logic [31:0] w0, w1;
        begin
            case (beat)
                2'd0:    begin w0 = line256[255:224]; w1 = line256[223:192]; end
                2'd1:    begin w0 = line256[191:160]; w1 = line256[159:128]; end
                2'd2:    begin w0 = line256[127:96];  w1 = line256[95:64];   end
                default: begin w0 = line256[63:32];   w1 = line256[31:0];    end
            endcase
            pack_be64_beat = {w1[7:0], w1[15:8], w1[23:16], w1[31:24],
                              w0[7:0], w0[15:8], w0[23:16], w0[31:24]};
        end
    endfunction

    logic [1:0]   gx_rd_master; // 0=VI, 1=GX_COPY/WGP, 2=GX_RD
    logic [2:0]   gx_rd_lat_size, gx_wr_lat_size;
    logic [31:0]  gx_wr_lat_wdata;
    logic [255:0] gx_wr_lat_w256;
    logic         gx_rd_lat_burst, gx_wr_lat_burst;
    logic         gx_wr_lat_snoop;
    logic [1:0]   gx_w_beat, gx_r_beat;
    logic         gx_rd_beat2, gx_wr_beat2;
    logic [63:0]  gx_beat1_rdata;
    logic         gx_aw_done, gx_w_done;
    logic [127:0] gx_w128;
    logic [15:0]  gx_s16;
    logic [31:0]  gx_rd_final;

    // 8-entry commit-snoop metadata FIFO for C1 (fires L2 snoops ONLY after BVALID!)
    logic        gx_b_meta_snoop [0:7];
    logic        gx_b_meta_burst [0:7];
    logic [2:0]  gx_b_wptr, gx_b_sptr;
    logic [1:0]  gx_snoop_sub;          // 0..3 sub-slot index for 32B burst snoop

    assign m_axi_gx_bready   = 1'b1; // Always ready to retire posted HP2 BVALID asynchronously!
    assign gx_wr_outstanding = (gx_b_cnt != 4'd0) || (gx_snoop_pend_cnt != 4'd0) || (gx_wr_st == A_AW_W) || l2_snoop_inval;
    wire   gx_entry_done_w   = !dma_snoop_pulse && (gx_snoop_pend_cnt != 4'd0) && (!gx_b_meta_snoop[gx_b_sptr] || !gx_b_meta_burst[gx_b_sptr] || (gx_snoop_sub == 2'd3));



    // GX-M1: Independent HP2 Read (gx_rd_st) and Write (gx_wr_st) AXI4 Engines with Per-Line CAM!
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gx_rd_st          <= A_IDLE;
            gx_wr_st          <= A_IDLE;
            gx_rd_master      <= 2'd0;
            gx_rd_lat_addr    <= 25'd0;
            gx_wr_lat_addr    <= 25'd0;
            gx_rd_lat_size    <= 3'd4;
            gx_wr_lat_size    <= 3'd4;
            gx_wr_lat_wdata   <= 32'd0;
            gx_wr_lat_w256    <= 256'd0;
            gx_rd_lat_burst   <= 1'b0;
            gx_wr_lat_burst   <= 1'b0;
            gx_wr_lat_snoop   <= 1'b0;
            gx_w_beat         <= 2'd0;
            gx_r_beat         <= 2'd0;
            gx_rd_lat_split   <= 1'b0;
            gx_wr_lat_split   <= 1'b0;
            gx_rd_beat2       <= 1'b0;
            gx_wr_beat2       <= 1'b0;
            gx_beat1_rdata    <= 64'd0;
            gx_aw_done        <= 1'b0;
            gx_w_done         <= 1'b0;
            gx_b_cnt          <= 4'd0;
            gx_b_wptr         <= 3'd0;
            gx_wr_cam_v       <= 8'd0;
            for (int m = 0; m < 8; m = m + 1) begin
                gx_b_meta_snoop[m] <= 1'b0;
                gx_b_meta_burst[m] <= 1'b0;
                gx_b_meta_addr[m]  <= 22'd0;
            end
            m_axi_gx_awaddr   <= 32'd0;
            m_axi_gx_awlen    <= 8'd0;
            m_axi_gx_awvalid  <= 1'b0;
            m_axi_gx_wdata    <= 64'd0;
            m_axi_gx_wstrb    <= 8'd0;
            m_axi_gx_wlast    <= 1'b1;
            m_axi_gx_wvalid   <= 1'b0;
            m_axi_gx_araddr   <= 32'd0;
            m_axi_gx_arlen    <= 8'd0;
            m_axi_gx_arvalid  <= 1'b0;
            m_axi_gx_rready   <= 1'b0;
            vi_ready          <= 1'b0; vi_rdata    <= 32'd0;
            gx_ready          <= 1'b0; gx_rdata    <= 32'd0;
            gx_rd_ready       <= 1'b0; gx_rd_rdata <= 32'd0;
            gx_rd_rdata64     <= 64'd0;
            gx_rd_burst_valid <= 1'b0;
            gx_rd_burst_idx   <= 2'd0;
        end else begin
            logic gx_aw_fin_now;
            logic gx_b_fin_now;
            vi_ready          <= 1'b0;
            gx_ready          <= 1'b0;
            gx_rd_ready       <= 1'b0;
            gx_rd_burst_valid <= 1'b0;
            gx_aw_fin_now      = 1'b0;
            gx_b_fin_now       = m_axi_gx_bvalid && m_axi_gx_bready && (gx_b_cnt != 4'd0);

            // --- HP2 Read Engine (VI, GX read, TEX/CP read) ---
            case (gx_rd_st)
                A_IDLE: begin
                    gx_rd_beat2 <= 1'b0;
                    if (!axi_quiesce && vi_req && !vi_ready && !vi_same_haz && !vi_xport_haz && !vi_launch_haz) begin
                        gx_rd_master     <= 2'd0;
                        gx_rd_lat_addr   <= vi_addr;
                        gx_rd_lat_size   <= 3'd4;
                        gx_rd_lat_burst  <= 1'b0;
                        gx_rd_lat_split  <= vi_is_split;
                        m_axi_gx_araddr  <= to_axi_addr(vi_addr);
                        m_axi_gx_arlen   <= 8'd0;
                        m_axi_gx_arvalid <= 1'b1;
                        gx_rd_st         <= A_AR;
                    end else if (!axi_quiesce && gx_req && !gx_ready && !gx_we && !gx_same_haz && !gx_xport_haz) begin
                        gx_rd_master     <= 2'd1;
                        gx_rd_lat_addr   <= gx_addr;
                        gx_rd_lat_size   <= 3'd4;
                        gx_rd_lat_burst  <= 1'b0;
                        gx_rd_lat_split  <= gx_wr_is_split;
                        m_axi_gx_araddr  <= to_axi_addr(gx_addr);
                        m_axi_gx_arlen   <= 8'd0;
                        m_axi_gx_arvalid <= 1'b1;
                        gx_rd_st         <= A_AR;
                    end else if (!axi_quiesce && gx_rd_req && !gx_rd_ready && !gx_rd_same_haz && !gx_rd_xport_haz && !gx_rd_launch_haz) begin
                        gx_rd_master     <= 2'd2;
                        gx_rd_lat_addr   <= gx_rd_addr;
                        gx_rd_lat_size   <= gx_rd_size;
                        gx_rd_lat_burst  <= gx_rd_is_burst;
                        gx_rd_lat_split  <= gx_rd_is_split;
                        gx_r_beat        <= 2'd0;
                        m_axi_gx_araddr  <= gx_rd_is_burst ? to_axi_addr({gx_rd_addr[24:5], 5'b00000}) : to_axi_addr(gx_rd_addr);
                        m_axi_gx_arlen   <= gx_rd_is_burst ? 8'd3 : 8'd0;
                        m_axi_gx_arvalid <= 1'b1;
                        gx_rd_st         <= A_AR;
                    end
                end
                A_AR: begin
                    if (m_axi_gx_arready) begin
                        m_axi_gx_arvalid <= 1'b0;
                        m_axi_gx_rready  <= 1'b1;
                        gx_rd_st         <= A_R;
                    end
                end
                A_R: begin
                    if (m_axi_gx_rvalid) begin
                        if (gx_rd_lat_burst) begin
                            gx_rd_burst_valid <= 1'b1;
                            gx_rd_burst_idx   <= gx_r_beat;
                            gx_rd_rdata64     <= m_axi_gx_rdata;
                            if (m_axi_gx_rlast || (gx_r_beat == 2'd3)) begin
                                m_axi_gx_rready <= 1'b0;
                                gx_rd_ready     <= 1'b1;
                                gx_rd_st        <= A_IDLE;
                            end else begin
                                gx_r_beat <= gx_r_beat + 2'd1;
                            end
                        end else begin
                            m_axi_gx_rready <= 1'b0;
                            if (gx_rd_lat_split && !gx_rd_beat2) begin
                                gx_beat1_rdata   <= m_axi_gx_rdata;
                                gx_rd_beat2      <= 1'b1;
                                m_axi_gx_araddr  <= to_axi_addr(gx_rd_lat_addr + 25'd8);
                                m_axi_gx_arlen   <= 8'd0;
                                m_axi_gx_arvalid <= 1'b1;
                                gx_rd_st         <= A_AR;
                            end else begin
                                gx_rd_final = unpack_be128(
                                    gx_rd_lat_addr[2:0], gx_rd_lat_size,
                                    gx_rd_beat2 ? {m_axi_gx_rdata, gx_beat1_rdata} : {64'd0, m_axi_gx_rdata}
                                );
                                case (gx_rd_master)
                                    2'd0: begin vi_ready    <= 1'b1; vi_rdata    <= gx_rd_final; end
                                    2'd1: begin gx_ready    <= 1'b1; gx_rdata    <= gx_rd_final; end
                                    2'd2: begin gx_rd_ready <= 1'b1; gx_rd_rdata <= gx_rd_final; gx_rd_rdata64 <= m_axi_gx_rdata; end
                                    default: ;
                                endcase
                                gx_rd_st <= A_IDLE;
                            end
                        end
                    end
                end
                default: gx_rd_st <= A_IDLE;
            endcase

            // --- HP2 Write Engine (WGP / EFB copy bursts, runs concurrently with HP2 Read!) ---
            case (gx_wr_st)
                A_IDLE: begin
                    gx_wr_beat2 <= 1'b0;
                    if (gx_wr_launch) begin
                        gx_wr_lat_addr  <= gx_addr;
                        gx_wr_lat_size  <= 3'd4;
                        gx_wr_lat_wdata <= gx_wdata;
                        gx_wr_lat_w256  <= gx_wdata256;
                        gx_wr_lat_burst <= gx_wr_is_burst;
                        gx_wr_lat_snoop <= !gx_snoop_skip;
                        gx_wr_lat_split <= gx_wr_is_split;
                        gx_w_beat       <= 2'd0;
                        gx_aw_done      <= 1'b0;
                        gx_w_done       <= 1'b0;
                        if (gx_wr_is_burst) begin
                            m_axi_gx_awaddr  <= to_axi_addr(gx_addr);
                            m_axi_gx_awlen   <= 8'd3; // 4-beat 32-byte burst!
                            m_axi_gx_awvalid <= 1'b1;
                            m_axi_gx_wdata   <= pack_be64_beat(gx_wdata256, 2'd0);
                            m_axi_gx_wstrb   <= 8'hFF;
                            m_axi_gx_wlast   <= 1'b0;
                            m_axi_gx_wvalid  <= 1'b1;
                        end else begin
                            gx_w128           = pack_be128(gx_addr[2:0], 3'd4, gx_wdata);
                            gx_s16            = pack_strb16(gx_addr[2:0], 3'd4);
                            m_axi_gx_awaddr  <= to_axi_addr(gx_addr);
                            m_axi_gx_awlen   <= 8'd0;
                            m_axi_gx_awvalid <= 1'b1;
                            m_axi_gx_wdata   <= gx_w128[63:0];
                            m_axi_gx_wstrb   <= gx_s16[7:0];
                            m_axi_gx_wlast   <= 1'b1;
                            m_axi_gx_wvalid  <= 1'b1;
                        end
                        gx_wr_st <= A_AW_W;
                    end
                end
                A_AW_W: begin
                    logic aw_done_now, w_last_done_now;
                    if (m_axi_gx_awvalid && m_axi_gx_awready) begin
                        m_axi_gx_awvalid <= 1'b0;
                        gx_aw_done       <= 1'b1;
                    end
                    if (m_axi_gx_wvalid && m_axi_gx_wready) begin
                        if (gx_wr_lat_burst && (gx_w_beat != 2'd3)) begin
                            logic [1:0] nxt_b;
                            nxt_b = gx_w_beat + 2'd1;
                            gx_w_beat       <= nxt_b;
                            m_axi_gx_wdata  <= pack_be64_beat(gx_wr_lat_w256, nxt_b);
                            m_axi_gx_wstrb  <= 8'hFF;
                            m_axi_gx_wlast  <= (nxt_b == 2'd3);
                            m_axi_gx_wvalid <= 1'b1;
                        end else begin
                            m_axi_gx_wvalid <= 1'b0;
                            gx_w_done       <= 1'b1;
                        end
                    end
                    aw_done_now     = gx_aw_done || (m_axi_gx_awvalid && m_axi_gx_awready);
                    w_last_done_now = gx_w_done  || (m_axi_gx_wvalid  && m_axi_gx_wready && (!gx_wr_lat_burst || (gx_w_beat == 2'd3)));
                    if (aw_done_now && w_last_done_now) begin
                        logic [24:0] snoop_pa;
                        snoop_pa = gx_wr_beat2 ? (gx_wr_lat_addr + 25'd8) : gx_wr_lat_addr;
                        gx_aw_fin_now = 1'b1;
                        gx_b_meta_snoop[gx_b_wptr] <= gx_wr_lat_snoop;
                        gx_b_meta_burst[gx_b_wptr] <= gx_wr_lat_burst;
                        gx_b_meta_addr[gx_b_wptr]  <= snoop_pa[24:3];
                        gx_b_wptr                  <= gx_b_wptr + 3'd1;
                        if (!gx_wr_lat_burst && gx_wr_lat_split && !gx_wr_beat2) begin
                            gx_wr_beat2      <= 1'b1;
                            gx_w128           = pack_be128(gx_wr_lat_addr[2:0], gx_wr_lat_size, gx_wr_lat_wdata);
                            gx_s16            = pack_strb16(gx_wr_lat_addr[2:0], gx_wr_lat_size);
                            m_axi_gx_awaddr  <= to_axi_addr(gx_wr_lat_addr + 25'd8);
                            m_axi_gx_awlen   <= 8'd0;
                            m_axi_gx_awvalid <= 1'b1;
                            m_axi_gx_wdata   <= gx_w128[127:64];
                            m_axi_gx_wstrb   <= gx_s16[15:8];
                            m_axi_gx_wlast   <= 1'b1;
                            m_axi_gx_wvalid  <= 1'b1;
                            gx_aw_done       <= 1'b0;
                            gx_w_done        <= 1'b0;
                            gx_wr_st         <= A_AW_W;
                        end else begin
                            // Retire write immediately! BVALID + L2 snoop tracked asynchronously!
                            gx_ready <= 1'b1;
                            gx_wr_st <= A_IDLE;
                        end
                    end
                end
                default: gx_wr_st <= A_IDLE;
            endcase

            if (gx_aw_fin_now)   gx_wr_cam_v[gx_b_wptr] <= 1'b1;
            if (gx_entry_done_w) gx_wr_cam_v[gx_b_sptr] <= 1'b0;

            case ({gx_aw_fin_now, gx_b_fin_now})
                2'b10:   gx_b_cnt <= gx_b_cnt + 4'd1;
                2'b01:   gx_b_cnt <= gx_b_cnt - 4'd1;
                default: ;
            endcase
        end
    end

    // =========================================================================
    // PORT 2 (HP3): Dedicated DSP / AI / ARAM-DMA / DI / EXI-MemCard Engine
    // =========================================================================
    logic [25:0] dma_lat_addr;
    logic [31:0] dma_lat_wdata;
    logic        dma_beat2;
    logic [63:0] dma_beat1_rdata;
    logic        dma_aw_done, dma_w_done;
    logic [127:0] dma_w128;
    logic [15:0]  dma_s16;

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
            dma_snoop_hold   <= 2'd0;
            dma_snoop_addr_r <= 25'd0;
        end else begin
            dma_ready       <= 1'b0;
            dma_snoop_pulse <= 1'b0;

            if (dma_snoop_hold != 2'd0) begin
                dma_snoop_hold <= dma_snoop_hold - 2'd1;
                if (dma_snoop_hold == 2'd1) dma_ready <= 1'b1;
            end
            case (dma_st)
                A_IDLE: begin
                    dma_beat2 <= 1'b0;
                    if (!axi_quiesce && dma_req && !dma_ready && (dma_snoop_hold == 2'd0) &&
                        (dma_addr[25] || (!cpu_wr_outstanding && !cpu_wr_launch && !gx_wr_outstanding && !gx_wr_launch))) begin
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
                        // C1 fix: fire L2 snoop ONLY when DDR4 write commits (bvalid)!
                        if (!dma_lat_addr[25]) begin
                            dma_snoop_pulse  <= 1'b1;
                            dma_snoop_addr_r <= dma_beat2 ? (dma_lat_addr[24:0] + 25'd8) : dma_lat_addr[24:0];
                        end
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
                            if (!dma_lat_addr[25])
                                dma_snoop_hold <= 2'd2; // Emit l2_snoop_inval before dma_ready -> ARINT/EXI/DI IRQ!
                            else
                                dma_ready <= 1'b1;
                            dma_st <= A_IDLE;
                        end
                    end
                end
                default: dma_st <= A_IDLE;
            endcase
        end
    end

    // =========================================================================
    // Combined Commit-Ordered L2 Cache Snoop Arbiter (C1 fix: fires ONLY on BVALID!)
    // HP3 single-beat snoops take priority; HP2 committed writes (1x8B or 4x8B
    // for 32B bursts) drain cleanly from gx_b_meta without ever dropping a snoop!
    // =========================================================================
    wire gx_b_commit_now = m_axi_gx_bvalid && m_axi_gx_bready && (gx_b_cnt != 4'd0);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            l2_snoop_inval    <= 1'b0;
            l2_snoop_addr     <= 25'd0;
            gx_b_sptr         <= 3'd0;
            gx_snoop_pend_cnt <= 4'd0;
            gx_snoop_sub      <= 2'd0;
        end else begin
            logic gx_entry_done;
            l2_snoop_inval <= 1'b0;
            gx_entry_done   = 1'b0;

            if (dma_snoop_pulse) begin
                l2_snoop_inval <= 1'b1;
                l2_snoop_addr  <= dma_snoop_addr_r;
            end else if (gx_snoop_pend_cnt != 4'd0) begin
                if (!gx_b_meta_snoop[gx_b_sptr]) begin
                    gx_b_sptr     <= gx_b_sptr + 3'd1;
                    gx_snoop_sub  <= 2'd0;
                    gx_entry_done  = 1'b1;
                end else begin
                    l2_snoop_inval <= 1'b1;
                    l2_snoop_addr  <= {gx_b_meta_addr[gx_b_sptr] + {20'd0, gx_snoop_sub}, 3'b000};
                    if (!gx_b_meta_burst[gx_b_sptr] || (gx_snoop_sub == 2'd3)) begin
                        gx_b_sptr     <= gx_b_sptr + 3'd1;
                        gx_snoop_sub  <= 2'd0;
                        gx_entry_done  = 1'b1;
                    end else begin
                        gx_snoop_sub <= gx_snoop_sub + 2'd1;
                    end
                end
            end

            case ({gx_b_commit_now, gx_entry_done})
                2'b10:   gx_snoop_pend_cnt <= gx_snoop_pend_cnt + 4'd1;
                2'b01:   gx_snoop_pend_cnt <= gx_snoop_pend_cnt - 4'd1;
                default: ;
            endcase
        end
    end

    assign axi_idle = (cpu_st == A_IDLE) && (cpu_b_cnt == 4'd0) &&
                      (gx_rd_st == A_IDLE) && (gx_wr_st == A_IDLE) && (gx_b_cnt == 4'd0) && (gx_snoop_pend_cnt == 4'd0) &&
                      (dma_st == A_IDLE) && (dma_snoop_hold == 2'd0) && !dma_snoop_pulse && !l2_snoop_inval &&
                      !m_axi_arvalid     && !m_axi_awvalid     && !m_axi_wvalid     &&
                      !m_axi_gx_arvalid  && !m_axi_gx_awvalid  && !m_axi_gx_wvalid  &&
                      !m_axi_dma_arvalid && !m_axi_dma_awvalid && !m_axi_dma_wvalid;
    assign dbg_cpu_st    = cpu_st;
    assign dbg_gx_st     = (gx_rd_st != A_IDLE) ? gx_rd_st : gx_wr_st;
    assign dbg_cpu_b_cnt = cpu_b_cnt;

endmodule
