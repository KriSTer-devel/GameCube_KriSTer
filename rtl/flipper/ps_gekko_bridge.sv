// ps_gekko_bridge.sv — PS Cortex-A53 <-> PL Flipper AXI4-Lite MMIO / WGP / EFB / IRQ / TB Bridge
// Used when gamecube_top is instantiated with ENABLE_PL_GEKKO = 1'b0 (Hybrid PS-Gekko + PL-Flipper mode).
// When ENABLE_PL_GEKKO = 1'b1 (default 100% PL build), this module is not instantiated.
//
// Address Map (20-bit byte offset within 1 MB PS bridge aperture, e.g., 0xA000_0000 on M_AXI_HPM0_FPD):
//   0x0_0000 .. 0x0_FFFF : Flipper MMIO 32-bit pass-through (maps to 0xCC00_0000..0xCC00_FFFF; write size from wstrb)
//   0x1_0000 .. 0x1_FFFF : Flipper MMIO 16-bit pass-through (maps to 0xCC00_0000..0xCC00_FFFF; size = 2 bytes)
//   0x2_0000 .. 0x2_0FFF : Gekko Write-Gather Pipe (WPAR 0xCC00_8000):
//                            +0x000          : 32-bit WGP push (big-endian word)
//                            +0x004          : 16-bit WGP push (low 16 bits)
//                            +0x008          :  8-bit WGP push (low  8 bits)
//                            +0x00C          : WGP flush pulse
//                            +0x010 .. +0xFF : 32-bit WGP burst alias (write-combining friendly)
//   0x3_0000 .. 0x3_00FF : Bridge Control / Status / Timebase / EFB Indirect Access CSRs:
//                            +0x00 : REG_BRIDGE_ID   (RO) = 32'h4859_4231 ("HYB1")
//                            +0x04 : REG_STATUS      (RO) = {15'd0, gx_idle, wgp_not_empty, cpu_ext_irq, 6'd0, wgp_level[7:0]}
//                            +0x08 : REG_TB_LO       (RO) = 40.5 MHz hardware Timebase[31:0] (latches TB_HI)
//                            +0x0C : REG_TB_HI       (RO) = latched Timebase[63:32]
//                            +0x10 : REG_IRQ_MASK    (RW) = [0]: enable ps_irq_out = cpu_ext_irq & mask[0]
//                            +0x14 : REG_EFB_ADDR    (RW) = [23:0]: EFB offset (0xC800_0000 + efb_addr)
//                            +0x18 : REG_EFB_DATA    (RW) = EFB peek (read) / poke (write)
//                            +0x1C : REG_EFB_CTRL    (RW) = [0]: auto-increment REG_EFB_ADDR by +4 on EFB_DATA access
//                            +0x20 : REG_WGP_WR_CNT  (RO) = total accepted WGP writes
`timescale 1ns / 1ps

module ps_gekko_bridge #(
    parameter int TB_CLK_DIV = 2  // 2 @ 81MHz, 3 (3,3,4 frac) @ 135MHz, 4 @ 162MHz -> 40.500 MHz exact
) (
    input  logic        clk,
    input  logic        rst_n,

    // 32-bit AXI4-Lite Slave (from ZynqMP M_AXI_HPM0_FPD / HPM0_LPD)
    input  logic [19:0] s_axi_awaddr,
    input  logic        s_axi_awvalid,
    output logic        s_axi_awready,

    input  logic [31:0] s_axi_wdata,
    input  logic [3:0]  s_axi_wstrb,
    input  logic        s_axi_wvalid,
    output logic        s_axi_wready,

    output logic [1:0]  s_axi_bresp,
    output logic        s_axi_bvalid,
    input  logic        s_axi_bready,

    input  logic [19:0] s_axi_araddr,
    input  logic        s_axi_arvalid,
    output logic        s_axi_arready,

    output logic [31:0] s_axi_rdata,
    output logic [1:0]  s_axi_rresp,
    output logic        s_axi_rvalid,
    input  logic        s_axi_rready,

    // Internal Flipper CPU Bus (MMIO 0xCC00_xxxx + EFB 0xC8xx_xxxx)
    output logic        cpu_bus_req,
    output logic        cpu_bus_we,
    output logic [2:0]  cpu_bus_size,
    output logic [31:0] cpu_bus_addr,
    output logic [31:0] cpu_bus_wdata,
    input  logic        cpu_bus_ready,
    input  logic [31:0] cpu_bus_rdata,

    // Internal Write-Gather Pipe (u_wgp -> u_gx_cp / MEM1 ring FIFO)
    output logic        wgp_wr_en,
    output logic [2:0]  wgp_wr_size,
    output logic [31:0] wgp_wr_data,
    input  logic        wgp_wr_ready,
    input  logic        wgp_not_empty,
    input  logic [7:0]  wgp_level,
    output logic        wgp_flush,

    // Flipper Status & Interrupt -> PS (pl_ps_irq0 -> Linux UIO)
    input  logic        cpu_ext_irq,
    input  logic        gx_idle,
    output logic        ps_irq_out
);

    localparam logic [31:0] BRIDGE_ID = 32'h4859_4231; // "HYB1"

    // -------------------------------------------------------------------------
    // Synchronous 40.500 MHz Hardware Timebase (locked to Flipper clk_gc)
    // -------------------------------------------------------------------------
    logic [63:0] tb_cnt;
    logic [31:0] tb_hi_latch;
    logic [3:0]  tb_div_cnt;
    logic [1:0]  tb_frac_phase; // for 135 MHz 3,3,4 pattern (10/3 = 40.500 MHz exact)

    wire [3:0] tb_period = (TB_CLK_DIV == 3) ? ((tb_frac_phase == 2'd2) ? 4'd4 : 4'd3)
                                             : ((TB_CLK_DIV < 2) ? 4'd1 : TB_CLK_DIV[3:0]);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tb_cnt        <= 64'd0;
            tb_div_cnt    <= 4'd0;
            tb_frac_phase <= 2'd0;
        end else begin
            if (tb_div_cnt + 4'd1 >= tb_period) begin
                tb_div_cnt <= 4'd0;
                tb_cnt     <= tb_cnt + 64'd1;
                if (TB_CLK_DIV == 3) begin
                    tb_frac_phase <= (tb_frac_phase == 2'd2) ? 2'd0 : (tb_frac_phase + 2'd1);
                end
            end else begin
                tb_div_cnt <= tb_div_cnt + 4'd1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Bridge CSRs
    // -------------------------------------------------------------------------
    logic        irq_mask_r;
    logic [23:0] efb_addr_r;
    logic        efb_ctrl_r; // [0]: auto-inc efb_addr_r by +4
    logic [31:0] wgp_wr_cnt_r;

    assign ps_irq_out = cpu_ext_irq & irq_mask_r;

    // -------------------------------------------------------------------------
    // AXI4-Lite AW/W/AR Input Capture Buffers
    // -------------------------------------------------------------------------
    logic        aw_pend, w_pend, ar_pend;
    logic [19:0] aw_addr_r, ar_addr_r;
    logic [31:0] w_data_r;
    logic [3:0]  w_strb_r;

    // -------------------------------------------------------------------------
    // Single-Issue Bridge Transaction FSM
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        ST_IDLE,
        ST_BUS_WR,
        ST_BUS_RD,
        ST_WGP_WR,
        ST_B_RESP,
        ST_R_RESP
    } br_st_t;

    br_st_t      st;
    logic        cpu_bus_req_r;
    assign cpu_bus_req = cpu_bus_req_r && !cpu_bus_ready;
    logic        cur_is_efb_r;
    logic [31:0] rdata_r;

    assign s_axi_awready = !aw_pend;
    assign s_axi_wready  = !w_pend;
    assign s_axi_arready = !ar_pend;
    assign s_axi_bresp   = 2'b00; // OKAY
    assign s_axi_bvalid  = (st == ST_B_RESP);
    assign s_axi_rresp   = 2'b00; // OKAY
    assign s_axi_rvalid  = (st == ST_R_RESP);
    assign s_axi_rdata   = rdata_r;

    // Helper: decode write byte size from AXI wstrb
    function automatic logic [2:0] strb_to_size(input logic [3:0] strb);
        if (strb == 4'b1111)                                  return 3'd4;
        else if (strb == 4'b0011 || strb == 4'b1100)          return 3'd2;
        else                                                  return 3'd1;
    endfunction

    wire wr_ready_to_go = aw_pend && w_pend;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_pend       <= 1'b0;
            w_pend        <= 1'b0;
            ar_pend       <= 1'b0;
            aw_addr_r     <= 20'd0;
            ar_addr_r     <= 20'd0;
            w_data_r      <= 32'd0;
            w_strb_r      <= 4'd0;
            st            <= ST_IDLE;
            cur_is_efb_r  <= 1'b0;
            rdata_r       <= 32'd0;
            tb_hi_latch   <= 32'd0;
            irq_mask_r    <= 1'b0;
            efb_addr_r    <= 24'd0;
            efb_ctrl_r    <= 1'b0;
            wgp_wr_cnt_r  <= 32'd0;
            cpu_bus_req_r <= 1'b0;
            cpu_bus_we    <= 1'b0;
            cpu_bus_size  <= 3'd4;
            cpu_bus_addr  <= 32'd0;
            cpu_bus_wdata <= 32'd0;
            wgp_wr_en     <= 1'b0;
            wgp_wr_size   <= 3'd4;
            wgp_wr_data   <= 32'd0;
            wgp_flush     <= 1'b0;
        end else begin
            // Default one-cycle pulses
            wgp_flush <= 1'b0;

            // Capture incoming AXI4-Lite channels
            if (s_axi_awvalid && s_axi_awready) begin
                aw_pend   <= 1'b1;
                aw_addr_r <= s_axi_awaddr;
            end
            if (s_axi_wvalid && s_axi_wready) begin
                w_pend   <= 1'b1;
                w_data_r <= s_axi_wdata;
                w_strb_r <= s_axi_wstrb;
            end
            if (s_axi_arvalid && s_axi_arready) begin
                ar_pend   <= 1'b1;
                ar_addr_r <= s_axi_araddr;
            end

            case (st)
                ST_IDLE: begin
                    cpu_bus_req_r <= 1'b0;
                    wgp_wr_en   <= 1'b0;

                    // Prioritize writes over reads (keeps WGP streaming low-latency)
                    if (wr_ready_to_go) begin
                        aw_pend <= 1'b0;
                        w_pend  <= 1'b0;

                        case (aw_addr_r[19:16])
                            4'h0: begin // 32-bit / wstrb Flipper MMIO write
                                cpu_bus_req_r <= 1'b1;
                                cpu_bus_we    <= 1'b1;
                                cpu_bus_size  <= strb_to_size(w_strb_r);
                                cpu_bus_addr  <= {16'hCC00, aw_addr_r[15:0]};
                                cpu_bus_wdata <= w_data_r;
                                cur_is_efb_r  <= 1'b0;
                                st            <= ST_BUS_WR;
                            end
                            4'h1: begin // Explicit 16-bit Flipper MMIO write
                                cpu_bus_req_r <= 1'b1;
                                cpu_bus_we    <= 1'b1;
                                cpu_bus_size  <= 3'd2;
                                cpu_bus_addr  <= {16'hCC00, aw_addr_r[15:0]};
                                cpu_bus_wdata <= {16'd0, w_data_r[15:0]};
                                cur_is_efb_r  <= 1'b0;
                                st            <= ST_BUS_WR;
                            end
                            4'h2: begin // WGP Write-Gather Pipe window
                                if (aw_addr_r[11:0] == 12'h00C) begin
                                    wgp_flush <= 1'b1;
                                    st        <= ST_B_RESP;
                                end else begin
                                    wgp_wr_en   <= 1'b1;
                                    if (aw_addr_r[11:0] == 12'h004) begin
                                        wgp_wr_size <= 3'd2;
                                        wgp_wr_data <= {16'd0, w_data_r[15:0]};
                                    end else if (aw_addr_r[11:0] == 12'h008) begin
                                        wgp_wr_size <= 3'd1;
                                        wgp_wr_data <= {24'd0, w_data_r[7:0]};
                                    end else begin
                                        wgp_wr_size <= 3'd4;
                                        wgp_wr_data <= w_data_r;
                                    end
                                    st <= ST_WGP_WR;
                                end
                            end
                            4'h3: begin // Bridge CSRs
                                case (aw_addr_r[7:0])
                                    8'h10: begin irq_mask_r <= w_data_r[0];    st <= ST_B_RESP; end
                                    8'h14: begin efb_addr_r <= w_data_r[23:0]; st <= ST_B_RESP; end
                                    8'h18: begin
                                        cpu_bus_req_r <= 1'b1;
                                        cpu_bus_we    <= 1'b1;
                                        cpu_bus_size  <= 3'd4;
                                        cpu_bus_addr  <= {8'hC8, efb_addr_r};
                                        cpu_bus_wdata <= w_data_r;
                                        cur_is_efb_r  <= 1'b1;
                                        st            <= ST_BUS_WR;
                                    end
                                    8'h1C: begin efb_ctrl_r <= w_data_r[0];    st <= ST_B_RESP; end
                                    default: st <= ST_B_RESP;
                                endcase
                            end
                            default: st <= ST_B_RESP;
                        endcase
                    end else if (ar_pend) begin
                        ar_pend <= 1'b0;

                        case (ar_addr_r[19:16])
                            4'h0: begin // 32-bit Flipper MMIO read
                                cpu_bus_req_r <= 1'b1;
                                cpu_bus_we   <= 1'b0;
                                cpu_bus_size <= 3'd4;
                                cpu_bus_addr <= {16'hCC00, ar_addr_r[15:0]};
                                cur_is_efb_r <= 1'b0;
                                st           <= ST_BUS_RD;
                            end
                            4'h1: begin // Explicit 16-bit Flipper MMIO read
                                cpu_bus_req_r <= 1'b1;
                                cpu_bus_we   <= 1'b0;
                                cpu_bus_size <= 3'd2;
                                cpu_bus_addr <= {16'hCC00, ar_addr_r[15:0]};
                                cur_is_efb_r <= 1'b0;
                                st           <= ST_BUS_RD;
                            end
                            4'h3: begin // Bridge CSRs
                                case (ar_addr_r[7:0])
                                    8'h00: begin rdata_r <= BRIDGE_ID; st <= ST_R_RESP; end
                                    8'h04: begin rdata_r <= {15'd0, gx_idle, wgp_not_empty, cpu_ext_irq, 6'd0, wgp_level}; st <= ST_R_RESP; end
                                    8'h08: begin rdata_r <= tb_cnt[31:0]; tb_hi_latch <= tb_cnt[63:32]; st <= ST_R_RESP; end
                                    8'h0C: begin rdata_r <= tb_hi_latch; st <= ST_R_RESP; end
                                    8'h10: begin rdata_r <= {31'd0, irq_mask_r}; st <= ST_R_RESP; end
                                    8'h14: begin rdata_r <= {8'd0, efb_addr_r}; st <= ST_R_RESP; end
                                    8'h18: begin
                                        cpu_bus_req_r <= 1'b1;
                                        cpu_bus_we   <= 1'b0;
                                        cpu_bus_size <= 3'd4;
                                        cpu_bus_addr <= {8'hC8, efb_addr_r};
                                        cur_is_efb_r <= 1'b1;
                                        st           <= ST_BUS_RD;
                                    end
                                    8'h1C: begin rdata_r <= {31'd0, efb_ctrl_r}; st <= ST_R_RESP; end
                                    8'h20: begin rdata_r <= wgp_wr_cnt_r; st <= ST_R_RESP; end
                                    default: begin rdata_r <= 32'd0; st <= ST_R_RESP; end
                                endcase
                            end
                            default: begin
                                rdata_r <= 32'd0;
                                st      <= ST_R_RESP;
                            end
                        endcase
                    end
                end

                ST_BUS_WR: begin
                    if (cpu_bus_ready) begin
                        cpu_bus_req_r <= 1'b0;
                        if (cur_is_efb_r && efb_ctrl_r)
                            efb_addr_r <= efb_addr_r + 24'd4;
                        st <= ST_B_RESP;
                    end
                end

                ST_BUS_RD: begin
                    if (cpu_bus_ready) begin
                        cpu_bus_req_r <= 1'b0;
                        rdata_r     <= cpu_bus_rdata;
                        if (cur_is_efb_r && efb_ctrl_r)
                            efb_addr_r <= efb_addr_r + 24'd4;
                        st <= ST_R_RESP;
                    end
                end

                ST_WGP_WR: begin
                    if (wgp_wr_ready) begin
                        wgp_wr_en    <= 1'b0;
                        wgp_wr_cnt_r <= wgp_wr_cnt_r + 32'd1;
                        st           <= ST_B_RESP;
                    end
                end

                ST_B_RESP: begin
                    if (s_axi_bready)
                        st <= ST_IDLE;
                end

                ST_R_RESP: begin
                    if (s_axi_rready)
                        st <= ST_IDLE;
                end

                default: st <= ST_IDLE;
            endcase
        end
    end

endmodule
