// flipper_mi.sv — Flipper Memory Interface (0xCC00_4000) & Multi-Master 64-bit AXI4 MEM1 Controller
// Maps 24 MB Big-Endian GameCube MEM1 (0x0000_0000..0x017F_FFFF) onto ZynqMP HP0 64-bit AXI4 DDR4
// using byte-invariant addressing (PA+k maps to AXI byte offset DDR_BASE+PA+k).
// Supports:
//   - Master 0 (Highest): VI XFB Scanout DMA (32-bit reads)
//   - Master 1: GX EFB->XFB Copy DMA (32-bit writes)
//   - Master 2: GX CP/DisplayList/Vertex/Texture DMA (32-bit/64-bit reads)
//   - Master 3: DSP/AI/DI DMA (32-bit reads/writes)
//   - Master 4: Gekko CPU / L2 Cache (8/16/32-bit big-endian, FULL aligned + unaligned cross-8B split + 64b cache fill!)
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

    // Master 0: Flipper VI XFB Scanout (32-bit Big-Endian Reads)
    input  logic        vi_req,
    input  logic [24:0] vi_addr,
    output logic        vi_ready,
    output logic [31:0] vi_rdata,

    // Master 1: GX EFB->XFB Copy DMA (32-bit Big-Endian Writes)
    input  logic        gx_req,
    input  logic        gx_we,
    input  logic [24:0] gx_addr,
    input  logic [31:0] gx_wdata,
    output logic        gx_ready,
    output logic [31:0] gx_rdata,

    // Master 2: GX CP / Vertex Array / Display List / Texture Reader (8/16/32-bit Big-Endian Reads)
    input  logic        gx_rd_req,
    input  logic [2:0]  gx_rd_size,
    input  logic [24:0] gx_rd_addr,
    output logic        gx_rd_ready,
    output logic [31:0] gx_rd_rdata,

    // Master 3: DSP / AI / ARAM-DMA / DI MEM1 Port (32-bit Big-Endian R/W)
    input  logic        dma_req,
    input  logic        dma_we,
    input  logic [25:0] dma_addr,
    input  logic [31:0] dma_wdata,
    output logic        dma_ready,
    output logic [31:0] dma_rdata,

    // Master 4: Gekko CPU / L2 Cache MEM1 Port (8/16/32-bit Big-Endian + 64-bit Cache Fill)
    input  logic        cpu_req,
    input  logic        cpu_we,
    input  logic [2:0]  cpu_size,
    input  logic [24:0] cpu_addr,
    input  logic [31:0] cpu_wdata,
    output logic        cpu_ready,
    output logic [31:0] cpu_rdata,
    output logic [63:0] cpu_rdata64,

    // Snoop pulse to Gekko L2 Cache whenever a non-CPU master writes MEM1
    output logic        l2_snoop_inval,
    output logic [24:0] l2_snoop_addr,

    // 64-bit AXI4 Master Interface (matches KV260 ZynqMP HP0)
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
    output logic        m_axi_rready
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

    // AXI4 Constant Signals
    assign m_axi_awid    = 4'd0;
    assign m_axi_awlen   = 8'd0;
    assign m_axi_awsize  = 3'b011;
    assign m_axi_awburst = 2'b01;
    assign m_axi_awcache = 4'b0011;
    assign m_axi_awprot  = 3'b000;
    assign m_axi_wlast   = 1'b1;
    assign m_axi_arid    = 4'd0;
    assign m_axi_arlen   = 8'd0;
    assign m_axi_arsize  = 3'b011;
    assign m_axi_arburst = 2'b01;
    assign m_axi_arcache = 4'b0011;
    assign m_axi_arprot  = 3'b000;

    // -------------------------------------------------------------------------
    // Arbiter & Full Aligned + Unaligned Big-Endian <-> 64-bit AXI4 Engine
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        A_IDLE,
        A_AR,
        A_R,
        A_AW_W,
        A_B
    } axi_st_t;

    axi_st_t     ast;
    logic [2:0]  cur_master; // 0=VI, 1=GX_COPY, 2=GX_RD, 3=DMA, 4=CPU
    logic [24:0] cur_addr;
    logic [2:0]  cur_size;
    logic [31:0] cur_wdata;
    logic        cur_we;
    logic        cur_split;  // Unaligned cross-8-byte-boundary transfer!
    logic        beat2;
    logic [63:0] beat1_rdata;
    logic        aw_done, w_done;

    function automatic logic [31:0] to_axi_addr(input logic [24:0] pa);
        logic [24:0] pa_safe;
        pa_safe     = (pa >= 25'h180_0000) ? (pa - 25'h180_0000) : pa;
        to_axi_addr = DDR_BASE_ADDR + {7'd0, pa_safe[24:3], 3'b000};
    endfunction

    function automatic logic [31:0] to_axi_addr26(input logic [25:0] pa);
        if (pa[25]) begin
            if (pa[24])
                to_axi_addr26 = MCARD_BASE_ADDR + {11'd0, pa[20:3], 3'b000}; // 2 MB EXI Slot A MemCard @ 0x4300_0000
            else
                to_axi_addr26 = ARAM_BASE_ADDR  + {8'd0,  pa[23:3], 3'b000}; // 16 MB ARAM @ 0x4200_0000
        end else begin
            to_axi_addr26 = to_axi_addr(pa[24:0]);
        end
    endfunction

    // Generalized 128-bit big-endian byte-lane packer (handles ANY offset 0..7 + size 1/2/4!)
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
                    d[{1'b0, off}*8 +: 8]            = val[15:8];
                    d[({1'b0, off} + 4'd1)*8 +: 8]   = val[7:0];
                end
                default: begin
                    d[{1'b0, off}*8 +: 8]            = val[31:24];
                    d[({1'b0, off} + 4'd1)*8 +: 8]   = val[23:16];
                    d[({1'b0, off} + 4'd2)*8 +: 8]   = val[15:8];
                    d[({1'b0, off} + 4'd3)*8 +: 8]   = val[7:0];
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

    logic [127:0] w128_tmp;
    logic [15:0]  s16_tmp;
    logic [31:0]  rd_final;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ast            <= A_IDLE;
            cur_master     <= 3'd0;
            cur_addr       <= 25'd0;
            cur_size       <= 3'd4;
            cur_wdata      <= 32'd0;
            cur_we         <= 1'b0;
            cur_split      <= 1'b0;
            beat2          <= 1'b0;
            beat1_rdata    <= 64'd0;
            aw_done        <= 1'b0;
            w_done         <= 1'b0;
            m_axi_awaddr   <= 32'd0;
            m_axi_awvalid  <= 1'b0;
            m_axi_wdata    <= 64'd0;
            m_axi_wstrb    <= 8'd0;
            m_axi_wvalid   <= 1'b0;
            m_axi_bready   <= 1'b0;
            m_axi_araddr   <= 32'd0;
            m_axi_arvalid  <= 1'b0;
            m_axi_rready   <= 1'b0;
            vi_ready       <= 1'b0; vi_rdata    <= 32'd0;
            gx_ready       <= 1'b0; gx_rdata    <= 32'd0;
            gx_rd_ready    <= 1'b0; gx_rd_rdata <= 32'd0;
            dma_ready      <= 1'b0; dma_rdata   <= 32'd0;
            cpu_ready      <= 1'b0; cpu_rdata   <= 32'd0; cpu_rdata64 <= 64'd0;
            l2_snoop_inval <= 1'b0; l2_snoop_addr <= 25'd0;
        end else begin
            vi_ready       <= 1'b0;
            gx_ready       <= 1'b0;
            gx_rd_ready    <= 1'b0;
            dma_ready      <= 1'b0;
            cpu_ready      <= 1'b0;
            l2_snoop_inval <= 1'b0;

            case (ast)
                A_IDLE: begin
                    beat2 <= 1'b0;
                    if (vi_req && !vi_ready) begin
                        cur_master    <= 3'd0;
                        cur_addr      <= vi_addr;
                        cur_size      <= 3'd4;
                        cur_we        <= 1'b0;
                        cur_split     <= ({1'b0, vi_addr[2:0]} + 4'd4) > 4'd8;
                        m_axi_araddr  <= to_axi_addr(vi_addr);
                        m_axi_arvalid <= 1'b1;
                        ast           <= A_AR;
                    end else if (gx_req && !gx_ready) begin
                        cur_master <= 3'd1;
                        cur_addr   <= gx_addr;
                        cur_size   <= 3'd4;
                        cur_wdata  <= gx_wdata;
                        cur_we     <= gx_we;
                        cur_split  <= ({1'b0, gx_addr[2:0]} + 4'd4) > 4'd8;
                        if (gx_we) begin
                            w128_tmp       = pack_be128(gx_addr[2:0], 3'd4, gx_wdata);
                            s16_tmp        = pack_strb16(gx_addr[2:0], 3'd4);
                            m_axi_awaddr  <= to_axi_addr(gx_addr);
                            m_axi_awvalid <= 1'b1;
                            m_axi_wdata   <= w128_tmp[63:0];
                            m_axi_wstrb   <= s16_tmp[7:0];
                            m_axi_wvalid  <= 1'b1;
                            aw_done       <= 1'b0;
                            w_done        <= 1'b0;
                            l2_snoop_inval<= 1'b1;
                            l2_snoop_addr <= gx_addr;
                            ast           <= A_AW_W;
                        end else begin
                            m_axi_araddr  <= to_axi_addr(gx_addr);
                            m_axi_arvalid <= 1'b1;
                            ast           <= A_AR;
                        end
                    end else if (gx_rd_req && !gx_rd_ready) begin
                        cur_master    <= 3'd2;
                        cur_addr      <= gx_rd_addr;
                        cur_size      <= gx_rd_size;
                        cur_we        <= 1'b0;
                        cur_split     <= ({1'b0, gx_rd_addr[2:0]} + {1'b0, gx_rd_size}) > 4'd8;
                        m_axi_araddr  <= to_axi_addr(gx_rd_addr);
                        m_axi_arvalid <= 1'b1;
                        ast           <= A_AR;
                    end else if (dma_req && !dma_ready) begin
                        cur_master <= 3'd3;
                        cur_addr   <= dma_addr[24:0];
                        cur_size   <= 3'd4;
                        cur_wdata  <= dma_wdata;
                        cur_we     <= dma_we;
                        cur_split  <= ({1'b0, dma_addr[2:0]} + 4'd4) > 4'd8;
                        if (dma_we) begin
                            w128_tmp       = pack_be128(dma_addr[2:0], 3'd4, dma_wdata);
                            s16_tmp        = pack_strb16(dma_addr[2:0], 3'd4);
                            m_axi_awaddr  <= to_axi_addr26(dma_addr);
                            m_axi_awvalid <= 1'b1;
                            m_axi_wdata   <= w128_tmp[63:0];
                            m_axi_wstrb   <= s16_tmp[7:0];
                            m_axi_wvalid  <= 1'b1;
                            aw_done       <= 1'b0;
                            w_done        <= 1'b0;
                            l2_snoop_inval<= !dma_addr[25];
                            l2_snoop_addr <= dma_addr[24:0];
                            ast           <= A_AW_W;
                        end else begin
                            m_axi_araddr  <= to_axi_addr26(dma_addr);
                            m_axi_arvalid <= 1'b1;
                            ast           <= A_AR;
                        end
                    end else if (cpu_req && !cpu_ready) begin
                        cur_master <= 3'd4;
                        cur_addr   <= cpu_addr;
                        cur_size   <= cpu_size;
                        cur_wdata  <= cpu_wdata;
                        cur_we     <= cpu_we;
                        cur_split  <= ({1'b0, cpu_addr[2:0]} + {1'b0, cpu_size}) > 4'd8;
                        if (cpu_we) begin
                            w128_tmp       = pack_be128(cpu_addr[2:0], cpu_size, cpu_wdata);
                            s16_tmp        = pack_strb16(cpu_addr[2:0], cpu_size);
                            m_axi_awaddr  <= to_axi_addr(cpu_addr);
                            m_axi_awvalid <= 1'b1;
                            m_axi_wdata   <= w128_tmp[63:0];
                            m_axi_wstrb   <= s16_tmp[7:0];
                            m_axi_wvalid  <= 1'b1;
                            aw_done       <= 1'b0;
                            w_done        <= 1'b0;
                            ast           <= A_AW_W;
                        end else begin
                            m_axi_araddr  <= to_axi_addr(cpu_addr);
                            m_axi_arvalid <= 1'b1;
                            ast           <= A_AR;
                        end
                    end
                end

                A_AR: begin
                    if (m_axi_arready) begin
                        m_axi_arvalid <= 1'b0;
                        m_axi_rready  <= 1'b1;
                        ast           <= A_R;
                    end
                end

                A_R: begin
                    if (m_axi_rvalid) begin
                        m_axi_rready <= 1'b0;
                        if (cur_split && !beat2) begin
                            beat1_rdata   <= m_axi_rdata;
                            beat2         <= 1'b1;
                            m_axi_araddr  <= to_axi_addr(cur_addr + 25'd8);
                            m_axi_arvalid <= 1'b1;
                            ast           <= A_AR;
                        end else begin
                            rd_final = unpack_be128(
                                cur_addr[2:0], cur_size,
                                beat2 ? {m_axi_rdata, beat1_rdata} : {64'd0, m_axi_rdata}
                            );
                            case (cur_master)
                                3'd0: begin vi_ready    <= 1'b1; vi_rdata    <= rd_final; end
                                3'd1: begin gx_ready    <= 1'b1; gx_rdata    <= rd_final; end
                                3'd2: begin gx_rd_ready <= 1'b1; gx_rd_rdata <= rd_final; end
                                3'd3: begin dma_ready   <= 1'b1; dma_rdata   <= rd_final; end
                                3'd4: begin cpu_ready   <= 1'b1; cpu_rdata   <= rd_final; cpu_rdata64 <= m_axi_rdata; end
                                default: ;
                            endcase
                            ast <= A_IDLE;
                        end
                    end
                end

                A_AW_W: begin
                    if (m_axi_awvalid && m_axi_awready) begin
                        m_axi_awvalid <= 1'b0;
                        aw_done       <= 1'b1;
                    end
                    if (m_axi_wvalid && m_axi_wready) begin
                        m_axi_wvalid <= 1'b0;
                        w_done       <= 1'b1;
                    end
                    if ((aw_done || (m_axi_awvalid && m_axi_awready)) &&
                        (w_done  || (m_axi_wvalid  && m_axi_wready))) begin
                        m_axi_bready <= 1'b1;
                        ast          <= A_B;
                    end
                end

                A_B: begin
                    if (m_axi_bvalid) begin
                        m_axi_bready <= 1'b0;
                        if (cur_split && !beat2) begin
                            beat2         <= 1'b1;
                            w128_tmp       = pack_be128(cur_addr[2:0], cur_size, cur_wdata);
                            s16_tmp        = pack_strb16(cur_addr[2:0], cur_size);
                            m_axi_awaddr  <= to_axi_addr(cur_addr + 25'd8);
                            m_axi_awvalid <= 1'b1;
                            m_axi_wdata   <= w128_tmp[127:64];
                            m_axi_wstrb   <= s16_tmp[15:8];
                            m_axi_wvalid  <= 1'b1;
                            aw_done       <= 1'b0;
                            w_done        <= 1'b0;
                            ast           <= A_AW_W;
                        end else begin
                            case (cur_master)
                                3'd1: gx_ready  <= 1'b1;
                                3'd3: dma_ready <= 1'b1;
                                3'd4: cpu_ready <= 1'b1;
                                default: ;
                            endcase
                            ast <= A_IDLE;
                        end
                    end
                end

                default: ast <= A_IDLE;
            endcase
        end
    end

endmodule
