// flipper_pi.sv — Flipper Processor Interface (0xCC00_3000)
// 14-source Interrupt Controller (INTSR/INTMR), CPU Gather-Pipe FIFO pointers,
// System Reset control, and Retail Flipper Revision ID (0x2465_00B1).
`timescale 1ns / 1ps

module flipper_pi
    import gc_types_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,

    // 32-bit MMIO Bus (offset 0x000..0x0FF)
    input  logic        mmio_req,
    input  logic        mmio_we,
    input  logic [11:0] mmio_off,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata,

    // Level Interrupt Inputs from Flipper Subsystems
    input  logic        irq_di,
    input  logic        irq_si,
    input  logic        irq_exi,
    input  logic        irq_ai,
    input  logic        irq_dsp,
    input  logic        irq_mi,
    input  logic        irq_vi,
    input  logic        irq_pe_token,
    input  logic        irq_pe_finish,
    input  logic        irq_cp,
    input  logic        pi_err_pulse,

    // Write-Gather Pipe 32-Byte Burst Pulse
    input  logic        wgp_burst32,
    output logic        pi_fifo_reset_pulse,

    // Output External Interrupt to Gekko CPU
    output logic        cpu_ext_irq,
    output logic [31:0] pi_fifo_base_out,
    output logic [31:0] pi_fifo_end_out,
    output logic [31:0] pi_fifo_wptr_out
);

    // Latched W1C bits: ERR(0), RSW(1), DEBUG(12), HSP(13)
    logic        latched_err, latched_rsw, latched_debug, latched_hsp;
    logic [13:0] intmr;
    logic [31:0] fifo_base;
    logic [31:0] fifo_end;
    logic [31:0] fifo_wptr;
    logic [31:0] pi_reset;

    wire [13:0] intsr_low = {
        latched_hsp,
        latched_debug,
        irq_cp,
        irq_pe_finish,
        irq_pe_token,
        irq_vi,
        irq_mi,
        irq_dsp,
        irq_ai,
        irq_exi,
        irq_si,
        irq_di,
        latched_rsw,
        latched_err
    };

    // Bit 16 = RSWST (1 = reset switch not pressed)
    wire [31:0] intsr_full = {15'd0, 1'b1, 2'd0, intsr_low};

    // Registered IRQ output: cuts the combinational fan-in from the 14 Flipper
    // interrupt sources into Gekko. One extra cycle of IRQ latency is invisible
    // to GameCube software.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) cpu_ext_irq <= 1'b0;
        else        cpu_ext_irq <= |(intsr_low & intmr);
    end
    assign pi_fifo_base_out = fifo_base;
    assign pi_fifo_end_out  = fifo_end;
    assign pi_fifo_wptr_out = fifo_wptr;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            latched_err         <= 1'b0;
            latched_rsw         <= 1'b0;
            latched_debug       <= 1'b0;
            latched_hsp         <= 1'b0;
            intmr               <= 14'd0;
            fifo_base           <= 32'd0;
            fifo_end            <= 32'd0;
            fifo_wptr           <= 32'd0;
            pi_reset            <= 32'h0000_0007;
            pi_fifo_reset_pulse <= 1'b0;
        end else begin
            pi_fifo_reset_pulse <= 1'b0;
            if (pi_err_pulse) latched_err <= 1'b1;

            // Advance PI FIFO write pointer on 32-byte gather burst
            if (wgp_burst32) begin
                if ((fifo_wptr & 32'h03FF_FFE0) == (fifo_end & 32'h03FF_FFE0))
                    fifo_wptr <= (fifo_base & 32'h03FF_FFE0) | 32'h0400_0000; // Set WRAP bit 26
                else
                    fifo_wptr <= (fifo_wptr & 32'h0400_0000) | (((fifo_wptr & 32'h03FF_FFE0) + 32'd32) & 32'h03FF_FFE0);
            end

            if (mmio_req && mmio_we) begin
                case (mmio_off[7:2])
                    6'h00: begin // 0x00 PI_INTSR (W1C on latched sources)
                        if (mmio_wdata[0])  latched_err   <= 1'b0;
                        if (mmio_wdata[1])  latched_rsw   <= 1'b0;
                        if (mmio_wdata[12]) latched_debug <= 1'b0;
                        if (mmio_wdata[13]) latched_hsp   <= 1'b0;
                    end
                    6'h01: intmr     <= mmio_wdata[13:0];                       // 0x04 PI_INTMR
                    6'h03: fifo_base <= mmio_wdata & 32'h03FF_FFE0;             // 0x0C PI_FIFO_BASE
                    6'h04: fifo_end  <= mmio_wdata & 32'h03FF_FFE0;             // 0x10 PI_FIFO_END
                    6'h05: fifo_wptr <= mmio_wdata & 32'h07FF_FFE0;             // 0x14 PI_FIFO_WPTR
                    6'h06: pi_fifo_reset_pulse <= 1'b1;                         // 0x18 PI_FIFO_RESET
                    6'h09: pi_reset  <= mmio_wdata & 32'h0000_0007;             // 0x24 PI_RESET
                    default: ;
                endcase
            end
        end
    end

    always_comb begin
        case (mmio_off[7:2])
            6'h00: mmio_rdata = intsr_full;
            6'h01: mmio_rdata = {18'd0, intmr};
            6'h03: mmio_rdata = fifo_base;
            6'h04: mmio_rdata = fifo_end;
            6'h05: mmio_rdata = fifo_wptr;
            6'h09: mmio_rdata = pi_reset;
            6'h0B: mmio_rdata = FLIPPER_REVISION_ID; // 0x2C PI_REVISION
            default: mmio_rdata = 32'd0;
        endcase
    end

endmodule
