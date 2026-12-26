// flipper_exi.sv — Flipper External Interface (0xCC00_6800)
// 3 EXI Channels (CSR/MAR/LEN/CR/DATA) + Ch0 Dev1 Hardware IPL/RTC/64B-SRAM/UART.
// Allows real GameCube IPL & libogc/devkitPPC software to read RTC, SRAM, and print UART logs!
`timescale 1ns / 1ps

module flipper_exi (
    input  logic        clk,
    input  logic        rst_n,

    // 32-bit MMIO Bus (offset 0x000..0x3FF, channels mirrored every 0x40)
    input  logic        mmio_req,
    input  logic        mmio_we,
    input  logic [11:0] mmio_off,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata,

    // Interrupt to PI (PI_INT_EXI)
    output logic        exi_irq,

    // Debug Console Output (EXI Ch0 Dev1 UART 0x2001_0000)
    output logic        uart_valid,
    output logic [7:0]  uart_char
);

    // 3 Channels: 0..2
    logic [31:0] csr  [0:2];
    logic [31:0] mar  [0:2];
    logic [31:0] len  [0:2];
    logic [31:0] cr   [0:2];
    logic [31:0] data [0:2];

    // Ch0 Dev1 (IPL/RTC/SRAM/UART) state
    logic        ipl_cmd_active;
    logic [31:0] ipl_addr;
    logic        ipl_is_write;
    logic [31:0] rtc_counter;
    logic [23:0] rtc_div;
    logic [7:0]  sram [0:63];

    // Decode channel & register within 0x40 mirror
    wire [5:0] off_m = mmio_off[5:0];
    logic [1:0] ch_idx;
    logic [2:0] reg_idx;

    always_comb begin
        if (off_m < 6'h14) begin
            ch_idx  = 2'd0;
            reg_idx = off_m[4:2];
        end else if (off_m < 6'h28) begin
            ch_idx  = 2'd1;
            reg_idx = 3'((off_m - 6'h14) >> 2);
        end else if (off_m < 6'h3C) begin
            ch_idx  = 2'd2;
            reg_idx = 3'((off_m - 6'h28) >> 2);
        end else begin
            ch_idx  = 2'd3;
            reg_idx = 3'd0;
        end
    end

    // EXI Interrupt: any channel with enabled & set EXIINT(1), TCINT(3), EXTINT(11)
    wire ch0_irq = (csr[0][1] & csr[0][0]) | (csr[0][3] & csr[0][2]) | (csr[0][11] & csr[0][10]);
    wire ch1_irq = (csr[1][1] & csr[1][0]) | (csr[1][3] & csr[1][2]) | (csr[1][11] & csr[1][10]);
    wire ch2_irq = (csr[2][1] & csr[2][0]) | (csr[2][3] & csr[2][2]) | (csr[2][11] & csr[2][10]);
    assign exi_irq = ch0_irq | ch1_irq | ch2_irq;

    integer k;
    logic [1:0] tlen;
    logic [1:0] rw_mode;
    logic [31:0] rd_val;
    logic [5:0]  sram_off;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (k = 0; k < 3; k = k + 1) begin
                csr[k]  <= 32'd0;
                mar[k]  <= 32'd0;
                len[k]  <= 32'd0;
                cr[k]   <= 32'd0;
                data[k] <= 32'd0;
            end
            ipl_cmd_active <= 1'b0;
            ipl_addr       <= 32'd0;
            ipl_is_write   <= 1'b0;
            rtc_counter    <= 32'h30E0_0000; // ~2026 seconds since 2000-01-01
            rtc_div        <= 24'd0;
            uart_valid     <= 1'b0;
            uart_char      <= 8'd0;

            // Initialize 64-byte GameCube NTSC Progressive SRAM with valid checksums
            for (k = 0; k < 64; k = k + 1) sram[k] <= 8'h00;
            sram[0]  <= 8'h00; sram[1]  <= 8'h80; // Checksum 1
            sram[2]  <= 8'hFF; sram[3]  <= 8'h7F; // Checksum 2 (inv)
            sram[16] <= 8'h80;                    // Flags: Progressive=1, Stereo=1, NTSC
            sram[17] <= 8'h00;                    // Language: English
        end else begin
            uart_valid <= 1'b0;

            // Increment RTC roughly periodically
            rtc_div <= rtc_div + 24'd1;
            if (rtc_div == 24'hFF_FFFF)
                rtc_counter <= rtc_counter + 32'd1;

            if (mmio_req && mmio_we && ch_idx < 2'd3) begin
                case (reg_idx)
                    3'd0: begin // EXI_CSR
                        // W1C bits: 1 (EXIINT), 3 (TCINT), 11 (EXTINT)
                        if (mmio_wdata[1])  csr[ch_idx][1]  <= 1'b0;
                        if (mmio_wdata[3])  csr[ch_idx][3]  <= 1'b0;
                        if (mmio_wdata[11]) csr[ch_idx][11] <= 1'b0;
                        // RW bits: 0, 2, 6:4 (CLK), 9:7 (CS), 10
                        csr[ch_idx][0]    <= mmio_wdata[0];
                        csr[ch_idx][2]    <= mmio_wdata[2];
                        csr[ch_idx][6:4]  <= mmio_wdata[6:4];
                        csr[ch_idx][9:7]  <= mmio_wdata[9:7];
                        csr[ch_idx][10]   <= mmio_wdata[10];
                        // Ch0 ROMDIS (bit 13) sticks until reset
                        if (ch_idx == 2'd0 && mmio_wdata[13])
                            csr[0][13] <= 1'b1;
                        // Deselecting Ch0 Dev1 resets IPL command state
                        if (ch_idx == 2'd0 && mmio_wdata[9:7] != 3'b010)
                            ipl_cmd_active <= 1'b0;
                    end
                    3'd1: mar[ch_idx]  <= mmio_wdata & 32'h03FF_FFE0;
                    3'd2: len[ch_idx]  <= mmio_wdata & 32'h03FF_FFE0;
                    3'd3: begin // EXI_CR
                        cr[ch_idx] <= mmio_wdata & 32'h0000_003E; // TSTART clears immediately upon completion
                        if (mmio_wdata[0]) begin
                            // Execute Immediate Transfer
                            tlen    = mmio_wdata[5:4];
                            rw_mode = mmio_wdata[3:2];
                            csr[ch_idx][3] <= 1'b1; // Set TCINT

                            if (ch_idx == 2'd0 && csr[0][9:7] == 3'b010) begin
                                // Ch0 Dev1: IPL ROM / RTC / SRAM / UART
                                if (!ipl_cmd_active) begin
                                    ipl_cmd_active <= 1'b1;
                                    ipl_is_write   <= data[0][31];
                                    ipl_addr       <= {1'b0, data[0][30:0]};
                                end else if (rw_mode == 2'd1 || rw_mode == 2'd2) begin
                                    // Write data phase
                                    if (ipl_addr == 32'h2001_0000) begin
                                        // EXI UART character print (top byte of data[0])
                                        uart_valid <= 1'b1;
                                        uart_char  <= data[0][31:24];
                                    end else if (ipl_addr[31:16] == 16'h2000 && ipl_addr[15:8] == 8'h01) begin
                                        sram_off = ipl_addr[7:2];
                                        sram[sram_off] <= data[0][31:24];
                                        if (tlen >= 2'd1) sram[sram_off + 6'd1] <= data[0][23:16];
                                        if (tlen >= 2'd2) sram[sram_off + 6'd2] <= data[0][15:8];
                                        if (tlen == 2'd3) sram[sram_off + 6'd3] <= data[0][7:0];
                                        ipl_addr <= ipl_addr + ({28'd0, tlen} + 32'd1) * 32'd4;
                                    end else if (ipl_addr == 32'h2000_0000) begin
                                        rtc_counter <= data[0];
                                    end
                                end else if (rw_mode == 2'd0) begin
                                    // Read data phase
                                    if (ipl_addr == 32'h2000_0000) begin
                                        data[0] <= rtc_counter;
                                    end else if (ipl_addr[31:16] == 16'h2000 && ipl_addr[15:8] == 8'h01) begin
                                        sram_off = ipl_addr[7:2];
                                        rd_val = {sram[sram_off], sram[sram_off + 6'd1],
                                                  sram[sram_off + 6'd2], sram[sram_off + 6'd3]};
                                        data[0]  <= rd_val;
                                        ipl_addr <= ipl_addr + ({28'd0, tlen} + 32'd1) * 32'd4;
                                    end else begin
                                        data[0] <= 32'h0000_0000;
                                    end
                                end
                            end else if (rw_mode == 2'd0) begin
                                // Empty slot returns 0xFFFF_FFFF (no device)
                                data[ch_idx] <= 32'hFFFF_FFFF;
                            end
                        end
                    end
                    3'd4: data[ch_idx] <= mmio_wdata;
                    default: ;
                endcase
            end
        end
    end

    always_comb begin
        if (ch_idx < 2'd3) begin
            case (reg_idx)
                3'd0:    mmio_rdata = csr[ch_idx];
                3'd1:    mmio_rdata = mar[ch_idx];
                3'd2:    mmio_rdata = len[ch_idx];
                3'd3:    mmio_rdata = cr[ch_idx];
                3'd4:    mmio_rdata = data[ch_idx];
                default: mmio_rdata = 32'd0;
            endcase
        end else begin
            mmio_rdata = 32'd0;
        end
    end

endmodule
