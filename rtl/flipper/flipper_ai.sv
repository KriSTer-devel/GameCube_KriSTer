// flipper_ai.sv — 100% PL Flipper Audio Interface (0xCC00_6C00..0xCC00_6CFF)
// Implements authentic DOL-001 AICR (0x00), AIVR (0x04), AISCNT (0x08), AIIT (0x0C),
// exact fractional 48,000.000 Hz (1687.5 cyc @ 81 MHz) and 32,000.000 Hz (2531.25 cyc @ 81 MHz)
// sample clock ticks, and PI_INT_AI interrupt generation.
`timescale 1ns / 1ps

module flipper_ai #(
    // Base integer divider at 81.000 MHz:
    //   48 kHz = 81,000,000 / 48,000 = 1687.5  -> alternates 1687 / 1688 cycles (exact 48,000.000 Hz)
    //   32 kHz = 81,000,000 / 32,000 = 2531.25 -> 3x 2531 + 1x 2532 cycles     (exact 32,000.000 Hz)
    parameter int DIV_48KHZ    = 1687,
    parameter int DIV_32KHZ    = 2531,
    parameter bit FRAC_EN      = 1'b1,
    parameter int FRAC_48K_NUM = 2,    // +N/4 cycles (81/135 MHz: 2=+0.50; 108/162 MHz: 0)
    parameter int FRAC_32K_NUM = 1     // +N/4 cycles (81 MHz: 1=+0.25; 108 MHz: 0; 135 MHz: 3=+0.75; 162 MHz: 2=+0.50)
) (
    input  logic        clk,
    input  logic        rst_n,

    // 32-bit MMIO Bus (0xCC00_6C00..0xCC00_6C0F)
    input  logic        mmio_req,
    input  logic        mmio_we,
    input  logic [11:0] mmio_off,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata,

    // Interrupt to PI (PI_BIT_AI)
    output logic        ai_irq,

    // Sample clock pulses to flipper_dsp AI DMA engine
    output logic        ai_sample_tick,    // Exact 48 kHz or 32 kHz pulse per AICR.DSPSAMPLE_RATE (bit 6)
    output logic        ai_dsp_rate_32k,   // 1 = 32 kHz, 0 = 48 kHz
    output logic [7:0]  ai_vol_l,
    output logic [7:0]  ai_vol_r
);
    // AICR bits:
    //  [0] PSTAT          - Streaming play status (1 = playing -> AISCNT increments)
    //  [1] AFR            - Aux/Stream sample rate (0 = 32 kHz, 1 = 48 kHz)
    //  [2] AIINTMSK       - Stream sample counter interrupt mask
    //  [3] AIINT          - Stream sample counter interrupt status (W1C)
    //  [4] AIINTVLD       - 1 = AIINT controlled by AISCNT==AIIT
    //  [5] SCRESET        - Write 1 resets AISCNT to 0 (self-clearing)
    //  [6] DSPSAMPLE_RATE - 0 = 48 kHz, 1 = 32 kHz (used by AI DMA in flipper_dsp!)
    logic        pstat;
    logic        afr;
    logic        aiintmsk;
    logic        aiint;
    logic        aiintvld;
    logic        dsp_rate_32k;
    logic [15:0] aivr;     // [15:8]=R vol, [7:0]=L vol
    logic [31:0] aiscnt;
    logic [31:0] aiit;

    logic [15:0] dsp_div_cnt;
    logic [15:0] stream_div_cnt;
    logic [1:0]  dsp_frac_acc;
    logic [1:0]  stream_frac_acc;

    // Exact fractional +N/4 cycle cadence (N in 0..3) for 81/108/135/162 MHz:
    //   N=0: +0.00, N=1: +0.25 (acc==3), N=2: +0.50 (acc[0]), N=3: +0.75 (acc!=0)
    wire [1:0] dsp_frac_num    = dsp_rate_32k ? 2'(FRAC_32K_NUM) : 2'(FRAC_48K_NUM);
    wire [1:0] stream_frac_num = afr          ? 2'(FRAC_48K_NUM) : 2'(FRAC_32K_NUM);

    wire dsp_extra    = FRAC_EN && (
                            (dsp_frac_num == 2'd1) ? (dsp_frac_acc == 2'd3) :
                            (dsp_frac_num == 2'd2) ?  dsp_frac_acc[0]       :
                            (dsp_frac_num == 2'd3) ? (dsp_frac_acc != 2'd0) : 1'b0);
    wire stream_extra = FRAC_EN && (
                            (stream_frac_num == 2'd1) ? (stream_frac_acc == 2'd3) :
                            (stream_frac_num == 2'd2) ?  stream_frac_acc[0]       :
                            (stream_frac_num == 2'd3) ? (stream_frac_acc != 2'd0) : 1'b0);

    wire [15:0] dsp_base_m1    = (dsp_rate_32k ? 16'(DIV_32KHZ) : 16'(DIV_48KHZ)) - 16'd1;
    wire [15:0] stream_base_m1 = (afr          ? 16'(DIV_48KHZ) : 16'(DIV_32KHZ)) - 16'd1;

    wire [15:0] dsp_div_lim    = dsp_base_m1    + {15'd0, dsp_extra};
    wire [15:0] stream_div_lim = stream_base_m1 + {15'd0, stream_extra};

    assign ai_irq          = aiint & aiintmsk;
    assign ai_dsp_rate_32k = dsp_rate_32k;
    assign ai_vol_l        = aivr[7:0];
    assign ai_vol_r        = aivr[15:8];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pstat           <= 1'b0;
            afr             <= 1'b1; // Dolphin AudioInterfaceManager::Init(): AISFR=1 (48 kHz)
            aiintmsk        <= 1'b0;
            aiint           <= 1'b0;
            aiintvld        <= 1'b0;
            dsp_rate_32k    <= 1'b1; // Dolphin AudioInterfaceManager::Init(): AIDFR=1 (32 kHz)
            aivr            <= 16'hFFFF;
            aiscnt          <= 32'd0;
            aiit            <= 32'd0;
            dsp_div_cnt     <= 16'd0;
            stream_div_cnt  <= 16'd0;
            dsp_frac_acc    <= 2'd0;
            stream_frac_acc <= 2'd0;
            ai_sample_tick  <= 1'b0;
        end else begin
            ai_sample_tick <= 1'b0;

            // DSP AI DMA sample clock divider (exact 48,000.000 Hz or 32,000.000 Hz)
            if (dsp_div_cnt >= dsp_div_lim) begin
                dsp_div_cnt    <= 16'd0;
                dsp_frac_acc   <= dsp_frac_acc + 2'd1;
                ai_sample_tick <= 1'b1;
            end else begin
                dsp_div_cnt <= dsp_div_cnt + 16'd1;
            end

            // Disc streaming sample counter (AISCNT)
            if (pstat) begin
                if (stream_div_cnt >= stream_div_lim) begin
                    stream_div_cnt  <= 16'd0;
                    stream_frac_acc <= stream_frac_acc + 2'd1;
                    aiscnt          <= aiscnt + 32'd1;
                    if (aiintvld && ((aiscnt + 32'd1) == aiit))
                        aiint <= 1'b1;
                end else begin
                    stream_div_cnt <= stream_div_cnt + 16'd1;
                end
            end else begin
                stream_div_cnt  <= 16'd0;
                stream_frac_acc <= 2'd0;
            end

            // MMIO Writes
            if (mmio_req && mmio_we) begin
                case (mmio_off[5:2])
                    4'h0: begin // 0x00 AICR
                        pstat        <= mmio_wdata[0];
                        afr          <= mmio_wdata[1];
                        aiintmsk     <= mmio_wdata[2];
                        if (mmio_wdata[3]) aiint <= 1'b0; // W1C
                        aiintvld     <= mmio_wdata[4];
                        if (mmio_wdata[5]) aiscnt <= 32'd0; // SCRESET
                        if (mmio_wdata[6] != dsp_rate_32k) begin
                            dsp_div_cnt  <= 16'd0;
                            dsp_frac_acc <= 2'd0;
                        end
                        dsp_rate_32k <= mmio_wdata[6];
                    end
                    4'h1: aivr <= mmio_wdata[15:0]; // 0x04 AIVR
                    4'h3: aiit <= mmio_wdata;       // 0x0C AIIT
                    default: ;
                endcase
            end
        end
    end

    always_comb begin
        case (mmio_off[5:2])
            4'h0: mmio_rdata = {25'd0, dsp_rate_32k, 1'b0, aiintvld, aiint, aiintmsk, afr, pstat};
            4'h1: mmio_rdata = {16'd0, aivr};
            4'h2: mmio_rdata = aiscnt;
            4'h3: mmio_rdata = aiit;
            default: mmio_rdata = 32'd0;
        endcase
    end
endmodule
