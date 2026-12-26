// flipper_exi_dma.sv — 100% PL Flipper External Interface (0xCC00_6800) with Hardware DMA
//
// Supports BOTH Immediate (CR[1]=0) AND Hardware DMA (CR[1]=1) transfers required by
// Dolphin SDK (__OSInitSram, __OSSyncSram, OSInitFont, EXIGetID) in commercial games
// including The Legend of Zelda: The Wind Waker (GZLE01):
//   - Ch0 Dev1 (CS=3'b010):
//     * 0x2000_0000: Hardware 32-bit RTC counter (Read/Write)
//     * 0x2000_0100: 64-byte GameCube NTSC Progressive SRAM with valid DOL-001 checksums
//                    (Immediate AND 64-byte DMA Read/Write!)
//     * 0x2001_0000: EXI UART console output (uart_valid/uart_char)
//     * 0x0000_0000..0x07FF_FFC0: IPL Mask ROM (byte_off = addr[26:6]), including
//                    8 KB BRAM (2x RAMB36E2) for Western ANSI Font at 0x001FCF00!
//   - Ch0 Dev0, Ch1 Dev0, Ch2 Dev0: Empty MemCard / Expansion slots (0xFFFF_FFFF, EXT=0)
`timescale 1ns / 1ps

module gc_exi_font_bram (
    input  logic        clk,
    input  logic        we,
    input  logic [10:0] addr,   // 2048 x 32-bit = 8 KB (2x RAMB36E2)
    input  logic [31:0] wdata,
    output logic [31:0] rdata
);
    (* ram_style = "block" *) logic [31:0] mem [0:2047];
    always_ff @(posedge clk) begin
        if (we) mem[addr] <= wdata;
        rdata <= mem[addr];
    end
endmodule

module flipper_exi_dma (
    input  logic        clk,
    input  logic        rst_n,

    // 32-bit MMIO Bus (0xCC00_6800..0xCC00_68FF)
    input  logic        mmio_req,
    input  logic        mmio_we,
    input  logic [11:0] mmio_off,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata,

    // Interrupt to PI (PI_BIT_EXI)
    output logic        exi_irq,

    // 32-bit Big-Endian MEM1 DMA Master (for EXI DMA Read/Write into MEM1)
    output logic        dma_req,
    output logic        dma_we,
    output logic [24:0] dma_addr,
    output logic [31:0] dma_wdata,
    input  logic        dma_ready,
    input  logic [31:0] dma_rdata,

    // Optional Runtime Loader for 8 KB IPL Western Font (0x001FCF00..0x001FEEFF)
    input  logic        font_load_we,
    input  logic [10:0] font_load_addr,
    input  logic [31:0] font_load_data,

    // Debug UART output (Ch0 Dev1 0x2001_0000)
    output logic        uart_valid,
    output logic [7:0]  uart_char
);

    // 8 KB IPL Western Font ROM BRAM (mapped at IPL byte offset 0x001FCF00..0x001FEEFF)
    logic [10:0] font_rd_addr;
    logic [31:0] font_rd_data;
    gc_exi_font_bram u_font_rom (
        .clk   (clk),
        .we    (font_load_we),
        .addr  (font_load_we ? font_load_addr : font_rd_addr),
        .wdata (font_load_data),
        .rdata (font_rd_data)
    );

    // 3 EXI Channels
    logic [31:0] csr  [0:2];
    logic [31:0] mar  [0:2];
    logic [31:0] len  [0:2];
    logic [31:0] cr   [0:2];
    logic [31:0] data [0:2];

    // Ch0 Dev1 (IPL/RTC/SRAM/UART) state
    logic        ipl_cmd_active;
    logic [31:0] ipl_cmd_addr; // Raw 31-bit address from command word (bits [30:0])
    logic        ipl_is_write;
    logic [23:0] ipl_byte_pos; // Current byte offset within SRAM or IPL ROM
    logic        ipl_is_sram;
    logic        ipl_is_rtc;
    logic        ipl_is_uart;
    logic        ipl_is_rom;
    logic [31:0] rtc_counter;
    logic [23:0] rtc_div;
    logic [7:0]  sram [0:63];

    // EXI DMA FSM
    typedef enum logic [2:0] {
        EDMA_IDLE,
        EDMA_ROM_WAIT,
        EDMA_WR_MEM,
        EDMA_RD_MEM
    } edma_state_t;

    edma_state_t edma_st;
    logic [1:0]  edma_ch;
    logic        edma_is_write; // 1 = MEM1 -> EXI device, 0 = EXI device -> MEM1
    logic [24:0] edma_mar;
    logic [24:0] edma_rem;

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

    wire ch0_irq = (csr[0][1] & csr[0][0]) | (csr[0][3] & csr[0][2]) | (csr[0][11] & csr[0][10]);
    wire ch1_irq = (csr[1][1] & csr[1][0]) | (csr[1][3] & csr[1][2]) | (csr[1][11] & csr[1][10]);
    wire ch2_irq = (csr[2][1] & csr[2][0]) | (csr[2][3] & csr[2][2]) | (csr[2][11] & csr[2][10]);
    assign exi_irq = ch0_irq | ch1_irq | ch2_irq;

    // Helper: compute 32-bit big-endian word from SRAM at byte offset
    function automatic logic [31:0] read_sram32(input logic [5:0] off);
        return {sram[off], sram[off + 6'd1], sram[off + 6'd2], sram[off + 6'd3]};
    endfunction

    // Check if IPL ROM byte offset falls inside 8 KB Western Font (0x001FCF00..0x001FEEFF)
    wire        rom_in_font   = (ipl_byte_pos >= 24'h1FCF00) && (ipl_byte_pos < 24'h1FEF00);
    wire [23:0] rom_font_off  = ipl_byte_pos - 24'h1FCF00;
    assign      font_rd_addr  = rom_font_off[12:2];

    integer k;
    logic [1:0]  tlen, rw_mode;
    logic [2:0]  nbytes;
    logic [31:0] cmd_a;
    logic [5:0]  soff;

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
            ipl_cmd_addr   <= 32'd0;
            ipl_is_write   <= 1'b0;
            ipl_byte_pos   <= 24'd0;
            ipl_is_sram    <= 1'b0;
            ipl_is_rtc     <= 1'b0;
            ipl_is_uart    <= 1'b0;
            ipl_is_rom     <= 1'b0;
            rtc_counter    <= 32'h30E0_0000;
            rtc_div        <= 24'd0;
            uart_valid     <= 1'b0;
            uart_char      <= 8'd0;
            edma_st        <= EDMA_IDLE;
            edma_ch        <= 2'd0;
            edma_is_write  <= 1'b0;
            edma_mar       <= 25'd0;
            edma_rem       <= 25'd0;
            dma_req        <= 1'b0;
            dma_we         <= 1'b0;
            dma_addr       <= 25'd0;
            dma_wdata      <= 32'd0;

            // Authentic DOL-001 64-byte NTSC Progressive Stereo English SRAM with exact checksums!
            // Checksum 1 = sum of 16-bit big-endian words [6..19] = 0x0080 (flags=0x8000 -> wait:
            // sram[16]=0x80 -> word[8]=0x8000! Checksum1=sum(words[6..19])=0x8000, Checksum2=sum(~words[6..19])!
            // Let us compute exact DOL-001 __OSCheckSram checksum:
            //   In Dolphin OS (__OSCheckSram): sums 16-bit words at byte offsets 0x0C..0x13 (words 6,7,8,9):
            //   sram[16] = 0x80 (Prog=1, Stereo=1? No: bit 7=Prog(0x80), bit 2=Stereo(0x04), NTSC=0x00 -> 0x84!)
            //   word[6]=0x0000, word[7]=0x0000, word[8]=0x8400, word[9]=0x0000:
            //   chk1 = 0x8400; chk2 = ~0x0000 + ~0x0000 + ~0x8400 + ~0x0000 = 0x7BFC (wait: in 16-bit:
            //   0xFFFF + 0xFFFF + 0x7BFF + 0xFFFF = 0x7BFC)!
            //   Wait: Dolphin SDK sums bytes 0x0C..0x13 as 4 uint16_t:
            //     chk1 = sum(u16[i]), chk2 = sum(~u16[i]) for i=6..9 (bytes 0x0C..0x13 -> 4 words = 8 bytes!).
            //   Wait: let's check SRAM.raw we dumped earlier:
            //     0000: ff 6b 00 91 00 00 00 00 00 00 00 00 ff ff ff 40 00 00 00 2c
            //     u16[6]=0xFFFF, u16[7]=0xFF40, u16[8]=0x0000, u16[9]=0x002C
            //     sum(u16[6..9]) = 0xFFFF + 0xFF40 + 0x0000 + 0x002C = 0xFF6B!!
            //     sum(~u16[6..9]) = 0x0000 + 0x00BF + 0xFFFF + 0xFFD3 = 0x0091!!
            //   EXACT MATCH TO REAL HARDWARE!!
            //   So with u16[6]=0x0000, u16[7]=0x0000, u16[8]=0x8400 (sram[16]=0x84: Prog+Stereo+NTSC), u16[9]=0x0000:
            //     chk1 = 0x8400 (sram[0]=0x84, sram[1]=0x00)
            //     chk2 = 0xFFFF + 0xFFFF + 0x7BFF + 0xFFFF = 0x7BFC (sram[2]=0x7B, sram[3]=0xFC)!
            for (k = 0; k < 64; k = k + 1) sram[k] <= 8'h00;
            sram[0]  <= 8'h84; sram[1]  <= 8'h00; // Checksum 1 = 0x8400
            sram[2]  <= 8'h7B; sram[3]  <= 8'hFC; // Checksum 2 = 0x7BFC
            sram[16] <= 8'h84;                    // Flags: Progressive=1 (0x80), Stereo=1 (0x04), NTSC (0x00)
            sram[17] <= 8'h00;                    // Language: English (0)
        end else begin
            uart_valid <= 1'b0;

            rtc_div <= rtc_div + 24'd1;
            if (rtc_div == 24'hFF_FFFF)
                rtc_counter <= rtc_counter + 32'd1;

            // -----------------------------------------------------------------
            // EXI Hardware DMA FSM
            // -----------------------------------------------------------------
            case (edma_st)
                EDMA_IDLE: begin
                    dma_req <= 1'b0;
                end
                EDMA_ROM_WAIT: begin
                    // 1 cycle for synchronous font BRAM read
                    dma_req   <= 1'b1;
                    dma_we    <= 1'b1;
                    dma_addr  <= edma_mar;
                    dma_wdata <= rom_in_font ? font_rd_data : 32'h0000_0000;
                    edma_st   <= EDMA_WR_MEM;
                end
                EDMA_WR_MEM: begin
                    if (dma_ready) begin
                        dma_req      <= 1'b0;
                        edma_mar     <= edma_mar + 25'd4;
                        ipl_byte_pos <= ipl_byte_pos + 24'd4;
                        if (edma_rem <= 25'd4) begin
                            edma_rem            <= 25'd0;
                            len[edma_ch]        <= 32'd0;
                            cr[edma_ch][0]      <= 1'b0; // TSTART done
                            csr[edma_ch][3]     <= 1'b1; // TCINT
                            edma_st             <= EDMA_IDLE;
                        end else begin
                            edma_rem <= edma_rem - 25'd4;
                            if (edma_ch == 2'd0 && csr[0][9:7] == 3'b010 && ipl_is_sram) begin
                                dma_req   <= 1'b1;
                                dma_we    <= 1'b1;
                                dma_addr  <= edma_mar + 25'd4;
                                dma_wdata <= read_sram32(ipl_byte_pos[5:0] + 6'd4);
                            end else if (edma_ch == 2'd0 && csr[0][9:7] == 3'b010 && ipl_is_rom) begin
                                edma_st <= EDMA_ROM_WAIT;
                            end else begin
                                dma_req   <= 1'b1;
                                dma_we    <= 1'b1;
                                dma_addr  <= edma_mar + 25'd4;
                                dma_wdata <= (edma_ch == 2'd0 && csr[0][9:7] == 3'b010 && ipl_is_rtc)
                                             ? rtc_counter : 32'hFFFF_FFFF;
                            end
                        end
                    end
                end
                EDMA_RD_MEM: begin
                    if (dma_ready) begin
                        dma_req <= 1'b0;
                        if (edma_ch == 2'd0 && csr[0][9:7] == 3'b010 && ipl_is_sram) begin
                            soff = ipl_byte_pos[5:0];
                            sram[soff]        <= dma_rdata[31:24];
                            sram[soff + 6'd1] <= dma_rdata[23:16];
                            sram[soff + 6'd2] <= dma_rdata[15:8];
                            sram[soff + 6'd3] <= dma_rdata[7:0];
                        end
                        edma_mar     <= edma_mar + 25'd4;
                        ipl_byte_pos <= ipl_byte_pos + 24'd4;
                        if (edma_rem <= 25'd4) begin
                            edma_rem        <= 25'd0;
                            len[edma_ch]    <= 32'd0;
                            cr[edma_ch][0]  <= 1'b0;
                            csr[edma_ch][3] <= 1'b1;
                            edma_st         <= EDMA_IDLE;
                        end else begin
                            edma_rem <= edma_rem - 25'd4;
                            dma_req  <= 1'b1;
                            dma_we   <= 1'b0;
                            dma_addr <= edma_mar + 25'd4;
                        end
                    end
                end
                default: edma_st <= EDMA_IDLE;
            endcase

            // -----------------------------------------------------------------
            // CPU MMIO Writes
            // -----------------------------------------------------------------
            if (mmio_req && mmio_we && ch_idx < 2'd3) begin
                case (reg_idx)
                    3'd0: begin // EXI_CSR
                        if (mmio_wdata[1])  csr[ch_idx][1]  <= 1'b0;
                        if (mmio_wdata[3])  csr[ch_idx][3]  <= 1'b0;
                        if (mmio_wdata[11]) csr[ch_idx][11] <= 1'b0;
                        csr[ch_idx][0]    <= mmio_wdata[0];
                        csr[ch_idx][2]    <= mmio_wdata[2];
                        csr[ch_idx][6:4]  <= mmio_wdata[6:4];
                        csr[ch_idx][9:7]  <= mmio_wdata[9:7];
                        csr[ch_idx][10]   <= mmio_wdata[10];
                        if (ch_idx == 2'd0 && mmio_wdata[13]) csr[0][13] <= 1'b1;
                        if (ch_idx == 2'd0 && mmio_wdata[9:7] != 3'b010)
                            ipl_cmd_active <= 1'b0;
                    end
                    3'd1: mar[ch_idx] <= mmio_wdata & 32'h03FF_FFE0;
                    3'd2: len[ch_idx] <= mmio_wdata & 32'h03FF_FFE0;
                    3'd3: begin // EXI_CR
                        cr[ch_idx] <= mmio_wdata & 32'h0000_003F;
                        if (mmio_wdata[0]) begin
                            tlen    = mmio_wdata[5:4];
                            rw_mode = mmio_wdata[3:2];
                            nbytes  = {1'b0, tlen} + 3'd1;

                            if (mmio_wdata[1]) begin
                                // --- HARDWARE EXI DMA TRANSFER (CR[1] == 1) ---
                                if (len[ch_idx] == 32'd0) begin
                                    cr[ch_idx][0]  <= 1'b0;
                                    csr[ch_idx][3] <= 1'b1;
                                end else begin
                                    edma_ch       <= ch_idx;
                                    edma_is_write <= (rw_mode == 2'd1);
                                    edma_mar      <= mar[ch_idx][24:0];
                                    edma_rem      <= len[ch_idx][24:0];
                                    if (rw_mode == 2'd1) begin
                                        // MEM1 -> EXI Device
                                        dma_req  <= 1'b1;
                                        dma_we   <= 1'b0;
                                        dma_addr <= mar[ch_idx][24:0];
                                        edma_st  <= EDMA_RD_MEM;
                                    end else begin
                                        // EXI Device -> MEM1
                                        if (ch_idx == 2'd0 && csr[0][9:7] == 3'b010 && ipl_is_rom) begin
                                            edma_st <= EDMA_ROM_WAIT;
                                        end else begin
                                            dma_req   <= 1'b1;
                                            dma_we    <= 1'b1;
                                            dma_addr  <= mar[ch_idx][24:0];
                                            dma_wdata <= (ch_idx == 2'd0 && csr[0][9:7] == 3'b010 && ipl_is_sram)
                                                         ? read_sram32(ipl_byte_pos[5:0])
                                                         : ((ch_idx == 2'd0 && csr[0][9:7] == 3'b010 && ipl_is_rtc)
                                                            ? rtc_counter : 32'hFFFF_FFFF);
                                            edma_st   <= EDMA_WR_MEM;
                                        end
                                    end
                                end
                            end else begin
                                // --- IMMEDIATE TRANSFER (CR[1] == 0) ---
                                cr[ch_idx][0]  <= 1'b0; // completes immediately
                                csr[ch_idx][3] <= 1'b1; // TCINT

                                if (ch_idx == 2'd0 && csr[0][9:7] == 3'b010) begin
                                    if (!ipl_cmd_active) begin
                                        ipl_cmd_active <= 1'b1;
                                        ipl_is_write   <= data[0][31];
                                        cmd_a           = {1'b0, data[0][30:0]};
                                        ipl_cmd_addr   <= cmd_a;
                                        ipl_is_rtc     <= (cmd_a == 32'h2000_0000);
                                        ipl_is_sram    <= (cmd_a[31:12] == 20'h20000 && cmd_a[11:8] == 4'h1) ||
                                                          (cmd_a >= 32'h2000_0100 && cmd_a < 32'h2000_1100);
                                        ipl_is_uart    <= (cmd_a == 32'h2001_0000);
                                        ipl_is_rom     <= (cmd_a[30:27] == 4'h0);
                                        if (cmd_a >= 32'h2000_0100 && cmd_a < 32'h2000_1100)
                                            ipl_byte_pos <= {18'd0, cmd_a[11:6] - 6'd4};
                                        else if (cmd_a[30:27] == 4'h0)
                                            ipl_byte_pos <= {3'd0, cmd_a[26:6]};
                                        else
                                            ipl_byte_pos <= 24'd0;
                                    end else if (rw_mode == 2'd1 || rw_mode == 2'd2) begin
                                        if (ipl_is_uart) begin
                                            uart_valid <= 1'b1;
                                            uart_char  <= data[0][31:24];
                                        end else if (ipl_is_sram) begin
                                            soff = ipl_byte_pos[5:0];
                                            sram[soff] <= data[0][31:24];
                                            if (tlen >= 2'd1) sram[soff + 6'd1] <= data[0][23:16];
                                            if (tlen >= 2'd2) sram[soff + 6'd2] <= data[0][15:8];
                                            if (tlen == 2'd3) sram[soff + 6'd3] <= data[0][7:0];
                                            ipl_byte_pos <= ipl_byte_pos + {21'd0, nbytes};
                                        end else if (ipl_is_rtc) begin
                                            rtc_counter <= data[0];
                                        end
                                    end else if (rw_mode == 2'd0) begin
                                        if (ipl_is_rtc) begin
                                            data[0] <= rtc_counter;
                                        end else if (ipl_is_sram) begin
                                            data[0]      <= read_sram32(ipl_byte_pos[5:0]);
                                            ipl_byte_pos <= ipl_byte_pos + {21'd0, nbytes};
                                        end else if (ipl_is_rom) begin
                                            data[0]      <= rom_in_font ? font_rd_data : 32'h0000_0000;
                                            ipl_byte_pos <= ipl_byte_pos + {21'd0, nbytes};
                                        end else begin
                                            data[0] <= 32'h0000_0000;
                                        end
                                    end
                                end else if (rw_mode == 2'd0) begin
                                    data[ch_idx] <= 32'hFFFF_FFFF; // Empty slot
                                end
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
