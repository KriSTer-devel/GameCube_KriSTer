// tb_phase13_audio.sv — Phase 13 Shift-Left Verilator Wrapper for flipper_ai + flipper_dsp
`timescale 1ns / 1ps

module tb_phase13_audio (
    input  logic        clk,
    input  logic        rst_n,

    // flipper_ai 32-bit MMIO
    input  logic        ai_mmio_req,
    input  logic        ai_mmio_we,
    input  logic [11:0] ai_mmio_off,
    input  logic [31:0] ai_mmio_wdata,
    output logic [31:0] ai_mmio_rdata,
    output logic        ai_irq,
    output logic        ai_sample_tick,

    // flipper_dsp 16-bit MMIO
    input  logic        dsp_mmio_req,
    input  logic        dsp_mmio_we,
    input  logic [11:0] dsp_mmio_off,
    input  logic [15:0] dsp_mmio_wdata,
    output logic [15:0] dsp_mmio_rdata,
    output logic        dsp_irq,

    // IROM/DROM preloader
    input  logic        rom_load_we,
    input  logic        rom_load_is_drom,
    input  logic [11:0] rom_load_addr,
    input  logic [15:0] rom_load_data,

    // 32-bit Big-Endian DMA Master (bit 25: 0=MEM1, 1=ARAM)
    output logic        dma_req,
    output logic        dma_we,
    output logic [25:0] dma_addr,
    output logic [31:0] dma_wdata,
    input  logic        dma_ready,
    input  logic [31:0] dma_rdata,

    // Real-time stereo PCM audio output
    output logic        audio_valid,
    output logic signed [15:0] audio_l,
    output logic signed [15:0] audio_r,

    // Debug telemetry
    output logic [15:0] dbg_dsp_pc,
    output logic [31:0] dbg_dsp_insns
);
    logic       ai_dsp_rate_32k;
    logic [7:0] ai_vol_l, ai_vol_r;

    // Fast sim divider: 32 cycles per 32 kHz sample tick so 64 subframes (5120 samples) run fast
    // while giving the DSP plenty of cycles per 80-sample subframe (80 * 128 = 10,240 cycles/subframe).
    flipper_ai #(
        .DIV_48KHZ (85),
        .DIV_32KHZ (128),
        .FRAC_EN   (1'b0)
    ) u_ai (
        .clk             (clk),
        .rst_n           (rst_n),
        .mmio_req        (ai_mmio_req),
        .mmio_we         (ai_mmio_we),
        .mmio_off        (ai_mmio_off),
        .mmio_wdata      (ai_mmio_wdata),
        .mmio_rdata      (ai_mmio_rdata),
        .ai_irq          (ai_irq),
        .ai_sample_tick  (ai_sample_tick),
        .ai_dsp_rate_32k (ai_dsp_rate_32k),
        .ai_vol_l        (ai_vol_l),
        .ai_vol_r        (ai_vol_r)
    );

    flipper_dsp u_dsp (
        .clk              (clk),
        .rst_n            (rst_n),
        .mmio_req         (dsp_mmio_req),
        .mmio_we          (dsp_mmio_we),
        .mmio_off         (dsp_mmio_off),
        .mmio_wdata       (dsp_mmio_wdata),
        .mmio_rdata       (dsp_mmio_rdata),
        .dsp_irq          (dsp_irq),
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
        .dma_req          (dma_req),
        .dma_we           (dma_we),
        .dma_addr         (dma_addr),
        .dma_wdata        (dma_wdata),
        .dma_ready        (dma_ready),
        .dma_rdata        (dma_rdata),
        .dbg_dsp_pc       (dbg_dsp_pc),
        .dbg_dsp_insns    (dbg_dsp_insns)
    );
endmodule
