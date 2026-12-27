// flipper_si.sv — Flipper Serial Interface (0xCC00_6400)
// 4 GameCube Controller Joybus Channels (OUTBUF/INBUFH/INBUFL), SI_POLL, SI_COMCSR,
// SI_SR, SI_EXILK, and 128-byte SI_IO RAM (0x80..0xFF).
// Phase 11: Verified against Dolphin SI.cpp / SI_Device.h / SI_DeviceGCController.cpp:
//   - Joybus 0x00/0xFF returns SI_GC_CONTROLLER (0x0900_0000), not SI_DANCEMAT (0x0900_0300)
//   - Reading either INBUFH or INBUFL clears channel RDST and updates RDSTINT
//   - Disconnected channels 1..3 set ERRSTAT|ERRLATCH and NOREP on VBlank/SI_SR.WR poll
//   - Hardware RDSTINT/TCINT set takes priority over same-cycle W1C clear
`timescale 1ns / 1ps

module flipper_si (
    input  logic        clk,
    input  logic        rst_n,

    // 32-bit MMIO Bus (offset 0x000..0x0FF)
    input  logic        mmio_req,
    input  logic        mmio_we,
    input  logic [11:0] mmio_off,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata,

    // Live Hardware Controller 0 Input (Port 1)
    input  logic        pad0_connected,
    input  logic [15:0] pad0_buttons, // GC standard button bitmask (Start/Y/X/B/A/L/R/Z/D-pad)
    input  logic [7:0]  pad0_stick_x,
    input  logic [7:0]  pad0_stick_y,
    input  logic [7:0]  pad0_cstick_x,
    input  logic [7:0]  pad0_cstick_y,
    input  logic [7:0]  pad0_trig_l,
    input  logic [7:0]  pad0_trig_r,

    // VBlank pulse from VI to trigger hardware polling
    input  logic        vblank_pulse,

    // Interrupt to PI (PI_INT_SI)
    output logic        si_irq
);

    logic [31:0] outbuf [0:3];
    logic [31:0] inbufh [0:3];
    logic [31:0] inbufl [0:3];
    logic [31:0] si_poll;
    logic [31:0] si_comcsr;
    logic [31:0] si_sr;
    logic [31:0] si_exilk;
    logic [31:0] si_io [0:31]; // 128 bytes = 32 words
    logic        pad0_origin_set; // Cleared on reset/0x00/0xFF; set on 0x41/0x42 (Dolphin SI_DeviceGCController.cpp)

    // Standard GameCube Controller State Packed into INBUFH/INBUFL (Analog Modes 0..4)
    // [31]=ERRSTAT(0), [30]=ERRLATCH(0), [29]=PAD_GET_ORIGIN(!origin_set), [28:16]=buttons|0x0080, [15:8]=SX, [7:0]=SY
    wire [15:0] pad0_btn_word = ((pad0_buttons & 16'h1F7F) | 16'h0080 | (pad0_origin_set ? 16'h0000 : 16'h2000));
    wire [31:0] pad0_word_h   = {pad0_btn_word, pad0_stick_x, pad0_stick_y};
    wire [2:0]  pad0_mode     = outbuf[0][10:8]; // Mode 0..4 from 0x00400M00
    logic [31:0] pad0_word_l;
    always_comb begin
        case (pad0_mode)
            3'd0:    pad0_word_l = {pad0_cstick_x, pad0_cstick_y, pad0_trig_l[7:4], pad0_trig_r[7:4], 8'h00};
            3'd1:    pad0_word_l = {pad0_cstick_x[7:4], pad0_cstick_y[7:4], pad0_trig_l, pad0_trig_r, 8'h00};
            3'd2:    pad0_word_l = {pad0_cstick_x[7:4], pad0_cstick_y[7:4], pad0_trig_l[7:4], pad0_trig_r[7:4], 16'h0000};
            3'd4:    pad0_word_l = {pad0_cstick_x, pad0_cstick_y, 16'h0000};
            default: pad0_word_l = {pad0_cstick_x, pad0_cstick_y, pad0_trig_l, pad0_trig_r}; // Mode 3 (default)
        endcase
    end

    // Interrupt if (TCINT & TCINTMSK) or (RDSTINT & RDSTINTMSK)
    assign si_irq = (si_comcsr[31] & si_comcsr[30]) | (si_comcsr[28] & si_comcsr[27]);

    integer i;
    wire [1:0] cmd_ch  = mmio_wdata[2:1];
    wire [7:0] joy_cmd = si_io[0][31:24];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 4; i = i + 1) begin
                outbuf[i] <= 32'd0;
                inbufh[i] <= 32'd0;
                inbufl[i] <= 32'd0;
            end
            for (i = 0; i < 32; i = i + 1) si_io[i] <= 32'd0;
            si_poll   <= 32'd0;
            si_comcsr <= 32'd0;
            si_sr           <= 32'd0;
            si_exilk        <= 32'd0;
            pad0_origin_set <= 1'b0;
        end else begin
            // 1. Reading INBUFH or INBUFL clears RDST for that channel and updates RDSTINT (Dolphin SI.cpp)
            if (mmio_req && !mmio_we) begin
                case (mmio_off[7:2])
                    6'h01, 6'h02: begin si_sr[29] <= 1'b0; if (!(si_sr[21]|si_sr[13]|si_sr[5])) si_comcsr[28] <= 1'b0; end
                    6'h04, 6'h05: begin si_sr[21] <= 1'b0; if (!(si_sr[29]|si_sr[13]|si_sr[5])) si_comcsr[28] <= 1'b0; end
                    6'h07, 6'h08: begin si_sr[13] <= 1'b0; if (!(si_sr[29]|si_sr[21]|si_sr[5])) si_comcsr[28] <= 1'b0; end
                    6'h0A, 6'h0B: begin si_sr[5]  <= 1'b0; if (!(si_sr[29]|si_sr[21]|si_sr[13])) si_comcsr[28] <= 1'b0; end
                    default: ;
                endcase
            end

            // 2. CPU MMIO Writes (processed before VBlank poll so hardware events are never lost)
            if (mmio_req && mmio_we) begin
                if (mmio_off[7]) begin
                    // 0x80..0xFF SI_IO buffer
                    si_io[mmio_off[6:2]] <= mmio_wdata;
                end else begin
                    case (mmio_off[7:2])
                        6'h00: begin outbuf[0] <= mmio_wdata; si_sr[28] <= 1'b1; end
                        6'h03: begin outbuf[1] <= mmio_wdata; si_sr[20] <= 1'b1; end
                        6'h06: begin outbuf[2] <= mmio_wdata; si_sr[12] <= 1'b1; end
                        6'h09: begin outbuf[3] <= mmio_wdata; si_sr[4]  <= 1'b1; end
                        6'h0C: si_poll <= mmio_wdata & 32'h03FF_FFFF; // 0x30 SI_POLL
                        6'h0D: begin // 0x34 SI_COMCSR
                            if (mmio_wdata[31]) si_comcsr[31] <= 1'b0; // W1C TCINT
                            if (mmio_wdata[28]) si_comcsr[28] <= 1'b0; // W1C RDSTINT
                            si_comcsr[30]   <= mmio_wdata[30];
                            si_comcsr[27]   <= mmio_wdata[27];
                            si_comcsr[22:1] <= mmio_wdata[22:1];
                            if (mmio_wdata[0]) begin
                                // Execute immediate Joybus transaction on channel mmio_wdata[2:1]
                                si_comcsr[31] <= 1'b1; // TCINT
                                if (cmd_ch == 2'd0 && pad0_connected) begin
                                    si_comcsr[29] <= 1'b0; // Clear COMERR
                                    case (joy_cmd)
                                        8'h00, 8'hFF: begin // ID / Reset -> SI_GC_CONTROLLER (0x09000000)
                                            si_io[0]        <= 32'h0900_0000;
                                            if (joy_cmd == 8'hFF) pad0_origin_set <= 1'b0;
                                        end
                                        8'h40: begin // Poll Pad State
                                            si_io[0] <= pad0_word_h;
                                            si_io[1] <= pad0_word_l;
                                        end
                                        8'h41, 8'h42: begin // Origins / Calibrate (10-byte SOrigin)
                                            pad0_origin_set <= 1'b1;
                                            si_io[0]        <= 32'h0080_8080;
                                            si_io[1]        <= 32'h8080_0000;
                                            si_io[2]        <= 32'h0000_0000;
                                        end
                                        default: si_io[0] <= 32'd0;
                                    endcase
                                end else begin
                                    // No device on channel -> NOREP error
                                    si_comcsr[29] <= 1'b1;
                                    si_sr[27 - 8*cmd_ch] <= 1'b1;
                                end
                            end
                        end
                        6'h0E: begin // 0x38 SI_SR
                            // W1C error bits [3:0] per channel first
                            si_sr[27:24] <= si_sr[27:24] & ~mmio_wdata[27:24];
                            si_sr[19:16] <= si_sr[19:16] & ~mmio_wdata[19:16];
                            si_sr[11:8]  <= si_sr[11:8]  & ~mmio_wdata[11:8];
                            si_sr[3:0]   <= si_sr[3:0]   & ~mmio_wdata[3:0];
                            if (mmio_wdata[31]) begin
                                // Copy all out buffers -> refresh enabled channels immediately
                                si_sr[28] <= 1'b0; si_sr[20] <= 1'b0; si_sr[12] <= 1'b0; si_sr[4] <= 1'b0;
                                if (si_poll[7]) begin
                                    if (pad0_connected) begin
                                        inbufh[0]     <= pad0_word_h;
                                        inbufl[0]     <= pad0_word_l;
                                        si_sr[29]     <= 1'b1;
                                        si_comcsr[28] <= 1'b1;
                                    end else begin
                                        inbufh[0][31:30] <= 2'b11;
                                        si_sr[27]        <= 1'b1;
                                    end
                                end
                                if (si_poll[6]) begin inbufh[1][31:30] <= 2'b11; si_sr[19] <= 1'b1; end
                                if (si_poll[5]) begin inbufh[2][31:30] <= 2'b11; si_sr[11] <= 1'b1; end
                                if (si_poll[4]) begin inbufh[3][31:30] <= 2'b11; si_sr[3]  <= 1'b1; end
                            end
                        end
                        6'h0F: si_exilk <= mmio_wdata;
                        default: ;
                    endcase
                end
            end

            // 3. Automatic VBlank Poll of Enabled Channels (highest priority so RDSTINT is never dropped)
            if (vblank_pulse) begin
                if (si_poll[7]) begin
                    if (pad0_connected) begin
                        inbufh[0]     <= pad0_word_h;
                        inbufl[0]     <= pad0_word_l;
                        si_sr[29]     <= 1'b1; // Ch0 RDST
                        si_comcsr[28] <= 1'b1; // RDSTINT
                    end else begin
                        inbufh[0][31:30] <= 2'b11;
                        si_sr[27]        <= 1'b1; // Ch0 NOREP
                    end
                end
                if (si_poll[6]) begin inbufh[1][31:30] <= 2'b11; si_sr[19] <= 1'b1; end
                if (si_poll[5]) begin inbufh[2][31:30] <= 2'b11; si_sr[11] <= 1'b1; end
                if (si_poll[4]) begin inbufh[3][31:30] <= 2'b11; si_sr[3]  <= 1'b1; end
            end
        end
    end

    always_comb begin
        if (mmio_off[7]) begin
            mmio_rdata = si_io[mmio_off[6:2]];
        end else begin
            case (mmio_off[7:2])
                6'h00: mmio_rdata = outbuf[0];
                6'h01: mmio_rdata = inbufh[0];
                6'h02: mmio_rdata = inbufl[0];
                6'h03: mmio_rdata = outbuf[1];
                6'h04: mmio_rdata = inbufh[1];
                6'h05: mmio_rdata = inbufl[1];
                6'h06: mmio_rdata = outbuf[2];
                6'h07: mmio_rdata = inbufh[2];
                6'h08: mmio_rdata = inbufl[2];
                6'h09: mmio_rdata = outbuf[3];
                6'h0A: mmio_rdata = inbufh[3];
                6'h0B: mmio_rdata = inbufl[3];
                6'h0C: mmio_rdata = si_poll;
                6'h0D: mmio_rdata = si_comcsr;
                6'h0E: mmio_rdata = si_sr;
                6'h0F: mmio_rdata = si_exilk;
                default: mmio_rdata = 32'd0;
            endcase
        end
    end

endmodule
