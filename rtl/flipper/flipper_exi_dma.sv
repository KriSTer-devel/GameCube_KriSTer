// flipper_exi_dma.sv — 100% PL Flipper External Interface (0xCC00_6800) with Hardware DMA
//
// Supports BOTH Immediate (CR[1]=0) AND Hardware DMA (CR[1]=1) transfers required by
// Dolphin SDK (__OSInitSram, __OSSyncSram, OSInitFont, EXIGetID, CARDMount/Read/Write/Erase):
//   - Ch0 Dev0 (CS=3'b001): Official 251-Block (16 Mbit / 2 MB) GameCube Memory Card Slot A!
//     * ID = 0x0000_0010, EXT=1, backed by DDR4 slice 0x4300_0000..0x431F_FFFF (dma_addr[25:24]=2'b11)
//     * Commands: GET_ID (0x00), READ_STATUS (0x83), CLEAR_STATUS (0x89), ENABLE_INT (0x81),
//                 WAKE (0x85), SLEEP (0x87), BLOCK_READ (0x52), PAGE_PROGRAM (0xF2),
//                 SECTOR_ERASE (0xF1, 8 KB), CHIP_ERASE (0xF4)
//   - Ch0 Dev1 (CS=3'b010):
//     * 0x2000_0000: Hardware 32-bit 1 Hz RTC counter (exact 81,000,000 cycles/sec)
//     * 0x2000_0100: 64-byte GameCube NTSC Progressive SRAM with valid DOL-001 checksums
//     * 0x2001_0000: EXI UART console output (uart_valid/uart_char)
//     * 0x0000_0000..0x07FF_FFC0: IPL Mask ROM, full 16 KB BRAM (4x RAMB36E2) for
//       Western ANSI Font at 0x001FCF00..0x001FFFFF!
//   - Ch1 Dev0, Ch2 Dev0: Empty Slot B / Expansion (0xFFFF_FFFF, EXT=0)
`timescale 1ns / 1ps

module gc_exi_font_bram (
    input  logic        clk,
    input  logic        we,
    input  logic [11:0] addr,   // 4096 x 32-bit = 16 KB (4x RAMB36E2, covers full 0x1FCF00..0x1FFFFF)
    input  logic [31:0] wdata,
    output logic [31:0] rdata
);
    (* ram_style = "block" *) logic [31:0] mem [0:4095];
    always_ff @(posedge clk) begin
        if (we) mem[addr] <= wdata;
        rdata <= mem[addr];
    end
endmodule

module gc_exi_sram_bram (
    input  logic       clk,
    input  logic       we,
    input  logic [5:0] addr,    // 64 x 8-bit = 512 bits (1x RAMB18E2; replaces 512-FF array + wide muxes)
    input  logic [7:0] wdata,
    output logic [7:0] rdata
);
    (* ram_style = "distributed" *) logic [7:0] mem [0:63]; // RAM-R2: -0.5 BRAM36 (Col X1)

    // Authentic DOL-001 64-byte NTSC Progressive Stereo English SRAM with exact checksums
    initial begin
        for (int i = 0; i < 64; i = i + 1) mem[i] = 8'h00;
        mem[0]  = 8'h84; mem[1]  = 8'h00; // Checksum 1 = 0x8400
        mem[2]  = 8'h7B; mem[3]  = 8'hFC; // Checksum 2 = 0x7BFC
        mem[16] = 8'h84;                  // Flags: Progressive=1 (0x80), Stereo=1 (0x04), NTSC (0x00)
        mem[17] = 8'h00;                  // Language: English (0)
        mem[58] = 8'hFF;                  // sramEx.flashIDCheckSum[0] = ~sum(flashID[0][0..11]) = 0xFF
        mem[59] = 8'hFF;                  // sramEx.flashIDCheckSum[1] = ~sum(flashID[1][0..11]) = 0xFF
    end

    always_ff @(posedge clk) begin
        if (we) mem[addr] <= wdata;
        rdata <= mem[addr];
    end
endmodule

module flipper_exi_dma #(
    parameter int RTC_CLK_DIV = 81_000_000 // Exact 1.000000 Hz at 81.000 MHz
) (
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

    // 32-bit Big-Endian MEM1/MemCard DMA Master
    // dma_addr[25]=0 -> MEM1 (0x4000_0000), dma_addr[25:24]=2'b11 -> Slot A MemCard (0x4300_0000)
    output logic        dma_req,
    output logic        dma_we,
    output logic [25:0] dma_addr,
    output logic [31:0] dma_wdata,
    input  logic        dma_ready,
    input  logic [31:0] dma_rdata,

    // Runtime Loader for 16 KB IPL Western Font (0x001FCF00..0x001FFFFF)
    input  logic        font_load_we,
    input  logic [11:0] font_load_addr,
    input  logic [31:0] font_load_data,

    // Debug UART output (Ch0 Dev1 0x2001_0000)
    output logic        uart_valid,
    output logic [7:0]  uart_char
);

    // 16 KB IPL Western Font ROM BRAM (mapped at IPL byte offset 0x001FCF00..0x001FFFFF)
    logic [11:0] font_rd_addr;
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
    logic [31:0] ipl_cmd_addr;
    logic        ipl_is_write;
    logic [23:0] ipl_byte_pos;
    logic        ipl_is_sram;
    logic        ipl_is_rtc;
    logic        ipl_is_uart;
    logic        ipl_is_rom;
    logic [31:0] rtc_counter;
    logic [27:0] rtc_div;

    // EXI-1: 64-byte SRAM stored in 1x RAMB18E2 (byte-serial R/W + 64-cycle soft-reset re-init)
    logic        sram_init_busy;
    logic [5:0]  sram_init_idx;
    logic        sram_op_is_dma;
    logic [2:0]  sram_cnt;
    logic [2:0]  sram_nbytes;
    logic [31:0] sram_wr_buf;
    logic [23:0] sram_rd_buf;
    logic [7:0]  sram_rdata;

    // Ch0 Dev0 (Slot A 251-Block / 2 MB GameCube Memory Card) state
    localparam logic [31:0] MC_CARD_ID = 32'h0000_0010; // 16 Mbit = 2 MB (251 blocks)
    logic [7:0]  mc_cmd;
    logic [2:0]  mc_cmd_cnt;    // Bytes received for current command header (0..5)
    logic [7:0]  mc_ab [0:3];   // Command address bytes b1..b4
    logic [20:0] mc_addr;       // Current byte address inside 2 MB card (0x000000..0x1FFFFF)
    logic [7:0]  mc_status;     // Bit 0=Ready(1), Bit 6=Unlocked(1) -> 8'h41
    logic [2:0]  mc_dummy_rem;  // 4 latency bytes before BLOCK_READ data
    logic        mc_int_en;     // ENABLE_INT (0x81)
    logic        mc_exi_int_pend; // Deferred EXIINT asserted on CS deselect (Dolphin EXI_DeviceMemoryCard)
    logic        mc_addr_latched; // Prevent dummy-byte EXI_WRITE from re-latching mc_addr
    logic [19:0] mc_erase_rem;  // Remaining 32-bit words to erase (2048 for 8KB sector, 524288 for 2MB chip)
    logic [31:0] mc_buf_word;
    logic [2:0]  mc_imm_nbytes;

    // EXI Hardware DMA & MemCard FSM
    typedef enum logic [3:0] {
        EDMA_IDLE,
        EDMA_ROM_RD,       // 1-cycle wait for synchronous gc_exi_font_bram to latch new ipl_byte_pos
        EDMA_ROM_WAIT,
        EDMA_WR_MEM,
        EDMA_RD_MEM,
        EDMA_MC_RD_CARD,   // Read 32-bit word from DDR4 MemCard (0x4300_0000) -> mc_buf_word
        EDMA_MC_WR_MEM1,   // Write mc_buf_word -> MEM1[edma_mar]
        EDMA_MC_RD_MEM1,   // Read 32-bit word from MEM1[edma_mar] -> mc_buf_word
        EDMA_MC_WR_CARD,   // Write mc_buf_word -> DDR4 MemCard (0x4300_0000)
        EDMA_MC_ERASE,     // Write 0xFFFF_FFFF words to DDR4 MemCard (Sector/Chip Erase)
        EDMA_MC_IMM_RD,    // Immediate read 1 word from DDR4 MemCard -> data[0]
        EDMA_MC_IMM_WR,    // Immediate write data[0] -> DDR4 MemCard
        EDMA_SRAM_RD,      // Byte-serial 4-byte read from RAMB18E2 SRAM (Imm or DMA)
        EDMA_SRAM_WR       // Byte-serial 1..4-byte write to RAMB18E2 SRAM (Imm or DMA)
    } edma_state_t;

    edma_state_t edma_st;
    logic [1:0]  edma_ch;
    logic        edma_is_write;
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

    function automatic logic [7:0] sram_default_byte(input logic [5:0] idx);
        case (idx)
            6'd0:    return 8'h84; // Checksum 1 = 0x8400
            6'd1:    return 8'h00;
            6'd2:    return 8'h7B; // Checksum 2 = 0x7BFC
            6'd3:    return 8'hFC;
            6'd16:   return 8'h84; // Flags: Progressive=1 (0x80), Stereo=1 (0x04), NTSC (0x00)
            6'd58:   return 8'hFF; // sramEx.flashIDCheckSum[0]
            6'd59:   return 8'hFF; // sramEx.flashIDCheckSum[1]
            default: return 8'h00;
        endcase
    endfunction

    wire       sram_fsm_we     = (edma_st == EDMA_SRAM_WR) && !sram_init_busy;
    wire [5:0] sram_fsm_addr   = ipl_byte_pos[5:0] + {4'd0, sram_cnt[1:0]};
    wire [7:0] sram_fsm_wdata  = sram_wr_buf[31:24];
    wire       sram_port_we    = sram_init_busy ? 1'b1                             : sram_fsm_we;
    wire [5:0] sram_port_addr  = sram_init_busy ? sram_init_idx                    : sram_fsm_addr;
    wire [7:0] sram_port_wdata = sram_init_busy ? sram_default_byte(sram_init_idx) : sram_fsm_wdata;

    gc_exi_sram_bram u_sram (
        .clk   (clk),
        .we    (sram_port_we),
        .addr  (sram_port_addr),
        .wdata (sram_port_wdata),
        .rdata (sram_rdata)
    );

    // Full 16 KB Western ANSI Font window (0x001FCF00..0x001FFFFF)
    wire        rom_in_font   = (ipl_byte_pos >= 24'h1FCF00) && (ipl_byte_pos < 24'h200000);
    wire [23:0] rom_font_off  = ipl_byte_pos - 24'h1FCF00;
    assign      font_rd_addr  = rom_font_off[13:2];

    integer k;
    logic [1:0]  tlen, rw_mode;
    logic [2:0]  nbytes;
    logic [31:0] cmd_a;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (k = 0; k < 3; k = k + 1) begin
                csr[k]  <= 32'd0;
                mar[k]  <= 32'd0;
                len[k]  <= 32'd0;
                cr[k]   <= 32'd0;
                data[k] <= 32'd0;
            end
            csr[0][12]     <= 1'b1; // Slot A EXT = 1 (Memory Card inserted!)
            ipl_cmd_active <= 1'b0;
            ipl_cmd_addr   <= 32'd0;
            ipl_is_write   <= 1'b0;
            ipl_byte_pos   <= 24'd0;
            ipl_is_sram    <= 1'b0;
            ipl_is_rtc     <= 1'b0;
            ipl_is_uart    <= 1'b0;
            ipl_is_rom     <= 1'b0;
            rtc_counter    <= 32'h30E0_0000;
            rtc_div        <= 28'd0;
            uart_valid     <= 1'b0;
            uart_char      <= 8'd0;

            mc_cmd         <= 8'hFF;
            mc_cmd_cnt     <= 3'd0;
            for (k = 0; k < 4; k = k + 1) mc_ab[k] <= 8'd0;
            mc_addr        <= 21'd0;
            mc_status      <= 8'h41; // Ready (bit 0) + Unlocked (bit 6)
            mc_dummy_rem   <= 3'd0;
            mc_int_en       <= 1'b0;
            mc_exi_int_pend <= 1'b0;
            mc_addr_latched <= 1'b0;
            mc_erase_rem    <= 20'd0;
            mc_buf_word    <= 32'd0;
            mc_imm_nbytes  <= 3'd4;

            edma_st        <= EDMA_IDLE;
            edma_ch        <= 2'd0;
            edma_is_write  <= 1'b0;
            edma_mar       <= 25'd0;
            edma_rem       <= 25'd0;
            dma_req        <= 1'b0;
            dma_we         <= 1'b0;
            dma_addr       <= 26'd0;
            dma_wdata      <= 32'd0;

            // Re-initialize 64-byte DOL-001 NTSC Progressive SRAM in RAMB18E2 over 64 cycles on reset
            sram_init_busy <= 1'b1;
            sram_init_idx  <= 6'd0;
            sram_op_is_dma <= 1'b0;
            sram_cnt       <= 3'd0;
            sram_nbytes    <= 3'd4;
            sram_wr_buf    <= 32'd0;
            sram_rd_buf    <= 24'd0;
        end else begin
            uart_valid <= 1'b0;
            csr[0][12] <= 1'b1; // Slot A Memory Card always present (EXT=1)

            // Background 64-cycle SRAM default re-initialization after reset
            if (sram_init_busy) begin
                if (sram_init_idx == 6'd63)
                    sram_init_busy <= 1'b0;
                else
                    sram_init_idx <= sram_init_idx + 6'd1;
            end

            // Exact 1 Hz RTC divider (RTC_CLK_DIV = 81,000,000 at 81 MHz)
            if (rtc_div == 28'(RTC_CLK_DIV - 1)) begin
                rtc_div     <= 28'd0;
                rtc_counter <= rtc_counter + 32'd1;
            end else begin
                rtc_div     <= rtc_div + 28'd1;
            end

            // -----------------------------------------------------------------
            // EXI Hardware DMA & Slot A Memory Card FSM
            // -----------------------------------------------------------------
            case (edma_st)
                EDMA_IDLE: begin
                    dma_req <= 1'b0;
                end

                EDMA_ROM_RD: begin
                    // ipl_byte_pos is now stable; gc_exi_font_bram latches font_rd_data on this posedge
                    edma_st <= EDMA_ROM_WAIT;
                end

                EDMA_ROM_WAIT: begin
                    dma_req   <= 1'b1;
                    dma_we    <= 1'b1;
                    dma_addr  <= {1'b0, edma_mar};
                    dma_wdata <= rom_in_font ? font_rd_data : 32'h0000_0000;
                    edma_st   <= EDMA_WR_MEM;
                end

                EDMA_WR_MEM: begin
                    if (dma_ready) begin
                        dma_req      <= 1'b0;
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
                            if (edma_ch == 2'd0 && csr[0][9:7] == 3'b010 && ipl_is_sram) begin
                                sram_op_is_dma <= 1'b1;
                                sram_cnt       <= 3'd0;
                                edma_st        <= EDMA_SRAM_RD;
                            end else if (edma_ch == 2'd0 && csr[0][9:7] == 3'b010 && ipl_is_rom) begin
                                edma_st <= EDMA_ROM_RD;
                            end else begin
                                dma_req   <= 1'b1;
                                dma_we    <= 1'b1;
                                dma_addr  <= {1'b0, edma_mar + 25'd4};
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
                            sram_wr_buf    <= dma_rdata;
                            sram_nbytes    <= 3'd4;
                            sram_cnt       <= 3'd0;
                            sram_op_is_dma <= 1'b1;
                            edma_st        <= EDMA_SRAM_WR;
                        end else begin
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
                                dma_addr <= {1'b0, edma_mar + 25'd4};
                            end
                        end
                    end
                end

                // --- Slot A Memory Card DMA Read: DDR4[0x43000000+mc_addr] -> MEM1[edma_mar] ---
                EDMA_MC_RD_CARD: begin
                    if (dma_ready) begin
                        dma_req   <= 1'b1;
                        dma_we    <= 1'b1;
                        dma_addr  <= {1'b0, edma_mar};
                        dma_wdata <= dma_rdata;
                        edma_st   <= EDMA_MC_WR_MEM1;
                    end
                end

                EDMA_MC_WR_MEM1: begin
                    if (dma_ready) begin
                        dma_req  <= 1'b0;
                        edma_mar <= edma_mar + 25'd4;
                        mc_addr  <= mc_addr + 21'd4;
                        if (edma_rem <= 25'd4) begin
                            edma_rem     <= 25'd0;
                            len[0]       <= 32'd0;
                            cr[0][0]     <= 1'b0;
                            csr[0][3]    <= 1'b1; // TCINT
                            edma_st      <= EDMA_IDLE;
                        end else begin
                            edma_rem <= edma_rem - 25'd4;
                            dma_req  <= 1'b1;
                            dma_we   <= 1'b0;
                            dma_addr <= {2'b11, 3'd0, mc_addr + 21'd4};
                            edma_st  <= EDMA_MC_RD_CARD;
                        end
                    end
                end

                // --- Slot A Memory Card DMA Write (PAGE_PROGRAM): MEM1[edma_mar] -> DDR4[0x43000000+mc_addr] ---
                EDMA_MC_RD_MEM1: begin
                    if (dma_ready) begin
                        dma_req   <= 1'b1;
                        dma_we    <= 1'b1;
                        dma_addr  <= {2'b11, 3'd0, mc_addr};
                        dma_wdata <= dma_rdata;
                        edma_st   <= EDMA_MC_WR_CARD;
                    end
                end

                EDMA_MC_WR_CARD: begin
                    if (dma_ready) begin
                        dma_req  <= 1'b0;
                        edma_mar <= edma_mar + 25'd4;
                        mc_addr  <= mc_addr + 21'd4;
                        if (edma_rem <= 25'd4) begin
                            edma_rem  <= 25'd0;
                            len[0]    <= 32'd0;
                            cr[0][0]  <= 1'b0;
                            csr[0][3] <= 1'b1; // TCINT
                            if (mc_int_en) begin
                                if (csr[0][9:7] != 3'b001) csr[0][1] <= 1'b1;
                                else                       mc_exi_int_pend <= 1'b1;
                            end
                            edma_st   <= EDMA_IDLE;
                        end else begin
                            edma_rem <= edma_rem - 25'd4;
                            dma_req  <= 1'b1;
                            dma_we   <= 1'b0;
                            dma_addr <= {1'b0, edma_mar + 25'd4};
                            edma_st  <= EDMA_MC_RD_MEM1;
                        end
                    end
                end

                // --- Slot A Memory Card Sector Erase (8 KB) / Chip Erase (2 MB) ---
                EDMA_MC_ERASE: begin
                    if (dma_ready) begin
                        dma_req <= 1'b0;
                        mc_addr <= mc_addr + 21'd4;
                        if (mc_erase_rem <= 20'd1) begin
                            mc_erase_rem <= 20'd0;
                            cr[0][0]     <= 1'b0;
                            csr[0][3]    <= 1'b1; // TCINT
                            if (mc_int_en) begin
                                if (csr[0][9:7] != 3'b001) csr[0][1] <= 1'b1;
                                else                       mc_exi_int_pend <= 1'b1;
                            end
                            edma_st      <= EDMA_IDLE;
                        end else begin
                            mc_erase_rem <= mc_erase_rem - 20'd1;
                            dma_req      <= 1'b1;
                            dma_we       <= 1'b1;
                            dma_addr     <= {2'b11, 3'd0, mc_addr + 21'd4};
                            dma_wdata    <= 32'hFFFF_FFFF;
                        end
                    end
                end

                // --- Slot A Memory Card Immediate Read / Write ---
                EDMA_MC_IMM_RD: begin
                    if (dma_ready) begin
                        dma_req   <= 1'b0;
                        data[0]   <= dma_rdata;
                        mc_addr   <= mc_addr + {18'd0, mc_imm_nbytes};
                        cr[0][0]  <= 1'b0;
                        csr[0][3] <= 1'b1; // TCINT
                        edma_st   <= EDMA_IDLE;
                    end
                end

                EDMA_MC_IMM_WR: begin
                    if (dma_ready) begin
                        dma_req   <= 1'b0;
                        mc_addr   <= mc_addr + {18'd0, mc_imm_nbytes};
                        cr[0][0]  <= 1'b0;
                        csr[0][3] <= 1'b1; // TCINT
                        if (mc_int_en) begin
                            if (csr[0][9:7] != 3'b001) csr[0][1] <= 1'b1;
                            else                       mc_exi_int_pend <= 1'b1;
                        end
                        edma_st   <= EDMA_IDLE;
                    end
                end

                // --- Byte-Serial RAMB18E2 SRAM Read (Immediate or DMA) ---
                EDMA_SRAM_RD: begin
                    if (!sram_init_busy) begin
                        if (sram_cnt == 3'd4) begin
                            if (sram_op_is_dma) begin
                                dma_req   <= 1'b1;
                                dma_we    <= 1'b1;
                                dma_addr  <= {1'b0, edma_mar};
                                dma_wdata <= {sram_rd_buf, sram_rdata};
                                edma_st   <= EDMA_WR_MEM;
                            end else begin
                                data[0]      <= {sram_rd_buf, sram_rdata};
                                ipl_byte_pos <= ipl_byte_pos + {21'd0, sram_nbytes};
                                cr[0][0]     <= 1'b0;
                                csr[0][3]    <= 1'b1;
                                edma_st      <= EDMA_IDLE;
                            end
                        end else begin
                            if (sram_cnt != 3'd0)
                                sram_rd_buf <= {sram_rd_buf[15:0], sram_rdata};
                            sram_cnt <= sram_cnt + 3'd1;
                        end
                    end
                end

                // --- Byte-Serial RAMB18E2 SRAM Write (Immediate or DMA) ---
                EDMA_SRAM_WR: begin
                    if (!sram_init_busy) begin
                        if ((sram_cnt + 3'd1) >= sram_nbytes) begin
                            ipl_byte_pos <= ipl_byte_pos + {21'd0, sram_nbytes};
                            if (sram_op_is_dma) begin
                                edma_mar <= edma_mar + 25'd4;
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
                                    dma_addr <= {1'b0, edma_mar + 25'd4};
                                    edma_st  <= EDMA_RD_MEM;
                                end
                            end else begin
                                cr[0][0]  <= 1'b0;
                                csr[0][3] <= 1'b1;
                                edma_st   <= EDMA_IDLE;
                            end
                        end else begin
                            sram_cnt    <= sram_cnt + 3'd1;
                            sram_wr_buf <= {sram_wr_buf[23:0], 8'h00};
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
                        if (ch_idx == 2'd0 && mmio_wdata[9:7] != 3'b001) begin
                            mc_cmd          <= 8'hFF;
                            mc_cmd_cnt      <= 3'd0;
                            mc_dummy_rem    <= 3'd0;
                            mc_addr_latched <= 1'b0;
                            if (mc_exi_int_pend) begin
                                csr[0][1]       <= 1'b1; // Deferred EXIINT fires on CS deselect!
                                mc_exi_int_pend <= 1'b0;
                            end
                        end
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
                                end else if (ch_idx == 2'd0 && csr[0][9:7] == 3'b001) begin
                                    // Slot A Memory Card DMA Read (0x52) or Page Program (0xF2)
                                    edma_ch       <= 2'd0;
                                    edma_is_write <= (rw_mode == 2'd1);
                                    edma_mar      <= mar[0][24:0];
                                    edma_rem      <= len[0][24:0];
                                    if (rw_mode == 2'd1) begin
                                        // MEM1 -> MemCard
                                        dma_req  <= 1'b1;
                                        dma_we   <= 1'b0;
                                        dma_addr <= {1'b0, mar[0][24:0]};
                                        edma_st  <= EDMA_MC_RD_MEM1;
                                    end else begin
                                        // MemCard -> MEM1
                                        dma_req  <= 1'b1;
                                        dma_we   <= 1'b0;
                                        dma_addr <= {2'b11, 3'd0, mc_addr};
                                        edma_st  <= EDMA_MC_RD_CARD;
                                    end
                                end else begin
                                    edma_ch       <= ch_idx;
                                    edma_is_write <= (rw_mode == 2'd1);
                                    edma_mar      <= mar[ch_idx][24:0];
                                    edma_rem      <= len[ch_idx][24:0];
                                    if (rw_mode == 2'd1) begin
                                        dma_req  <= 1'b1;
                                        dma_we   <= 1'b0;
                                        dma_addr <= {1'b0, mar[ch_idx][24:0]};
                                        edma_st  <= EDMA_RD_MEM;
                                    end else begin
                                        if (ch_idx == 2'd0 && csr[0][9:7] == 3'b010 && ipl_is_rom) begin
                                            edma_st <= EDMA_ROM_RD;
                                        end else if (ch_idx == 2'd0 && csr[0][9:7] == 3'b010 && ipl_is_sram) begin
                                            sram_op_is_dma <= 1'b1;
                                            sram_cnt       <= 3'd0;
                                            edma_st        <= EDMA_SRAM_RD;
                                        end else begin
                                            dma_req   <= 1'b1;
                                            dma_we    <= 1'b1;
                                            dma_addr  <= {1'b0, mar[ch_idx][24:0]};
                                            dma_wdata <= (ch_idx == 2'd0 && csr[0][9:7] == 3'b010 && ipl_is_rtc)
                                                         ? rtc_counter : 32'hFFFF_FFFF;
                                            edma_st   <= EDMA_WR_MEM;
                                        end
                                    end
                                end
                            end else begin
                                // --- IMMEDIATE TRANSFER (CR[1] == 0) ---
                                if (ch_idx == 2'd0 && csr[0][9:7] == 3'b001) begin
                                    // === EXI SLOT A MEMORY CARD (Ch0 Dev0) ===
                                    if (rw_mode == 2'd1 || rw_mode == 2'd2) begin
                                        logic [7:0]  b_in [0:3];
                                        logic [7:0]  cmd_cur;
                                        logic [2:0]  cnt_cur;
                                        logic [7:0]  ab0, ab1, ab2, ab3;
                                        b_in[0] = data[0][31:24];
                                        b_in[1] = data[0][23:16];
                                        b_in[2] = data[0][15:8];
                                        b_in[3] = data[0][7:0];
                                        cmd_cur = mc_cmd;
                                        cnt_cur = mc_cmd_cnt;
                                        ab0     = mc_ab[0];
                                        ab1     = mc_ab[1];
                                        ab2     = mc_ab[2];
                                        ab3     = mc_ab[3];

                                        if (cnt_cur == 3'd5 && cmd_cur == 8'hF2) begin
                                            // Immediate payload write for PAGE_PROGRAM
                                            mc_imm_nbytes <= nbytes;
                                            dma_req       <= 1'b1;
                                            dma_we        <= 1'b1;
                                            dma_addr      <= {2'b11, 3'd0, mc_addr};
                                            dma_wdata     <= data[0];
                                            edma_st       <= EDMA_MC_IMM_WR;
                                        end else begin
                                            for (k = 0; k < 4; k = k + 1) begin
                                                if (k < int'(nbytes)) begin
                                                    if (cnt_cur == 3'd0) begin
                                                        cmd_cur = b_in[k];
                                                        cnt_cur = 3'd1;
                                                    end else if (cnt_cur == 3'd1) begin
                                                        ab0 = b_in[k]; cnt_cur = 3'd2;
                                                    end else if (cnt_cur == 3'd2) begin
                                                        ab1 = b_in[k]; cnt_cur = 3'd3;
                                                    end else if (cnt_cur == 3'd3) begin
                                                        ab2 = b_in[k]; cnt_cur = 3'd4;
                                                    end else if (cnt_cur == 3'd4) begin
                                                        ab3 = b_in[k]; cnt_cur = 3'd5;
                                                    end
                                                end
                                            end
                                            mc_cmd     <= cmd_cur;
                                            mc_cmd_cnt <= cnt_cur;
                                            mc_ab[0]   <= ab0;
                                            mc_ab[1]   <= ab1;
                                            mc_ab[2]   <= ab2;
                                            mc_ab[3]   <= ab3;

                                            if (cmd_cur == 8'h52 && cnt_cur == 3'd5) begin
                                                // BLOCK_READ: latch address ONCE (subsequent 4B dummy EXI_WRITE must not overwrite mc_addr)
                                                if (!mc_addr_latched) begin
                                                    mc_addr         <= {ab0[3:0], ab1, ab2[1:0], ab3[6:0]};
                                                    mc_dummy_rem    <= 3'd4;
                                                    mc_addr_latched <= 1'b1;
                                                end
                                                cr[0][0]     <= 1'b0;
                                                csr[0][3]    <= 1'b1;
                                            end else if (cmd_cur == 8'hF2 && cnt_cur == 3'd5) begin
                                                // PAGE_PROGRAM: address = {b1[3:0], b2[7:0], b3[1:0], b4[6:0]}
                                                if (!mc_addr_latched) begin
                                                    mc_addr         <= {ab0[3:0], ab1, ab2[1:0], ab3[6:0]};
                                                    mc_addr_latched <= 1'b1;
                                                end
                                                cr[0][0]  <= 1'b0;
                                                csr[0][3] <= 1'b1;
                                            end else if (cmd_cur == 8'hF1 && cnt_cur >= 3'd3) begin
                                                // SECTOR_ERASE (8 KB = 2048 words) at {b1[3:0], b2[7:4], 13'd0}
                                                mc_addr      <= {ab0[3:0], ab1[7:4], 13'd0};
                                                mc_erase_rem <= 20'd2048;
                                                dma_req      <= 1'b1;
                                                dma_we       <= 1'b1;
                                                dma_addr     <= {2'b11, 3'd0, ab0[3:0], ab1[7:4], 13'd0};
                                                dma_wdata    <= 32'hFFFF_FFFF;
                                                edma_st      <= EDMA_MC_ERASE;
                                            end else if (cmd_cur == 8'hF4) begin
                                                // CHIP_ERASE (2 MB = 524,288 words)
                                                mc_addr      <= 21'd0;
                                                mc_erase_rem <= 20'd524288;
                                                dma_req      <= 1'b1;
                                                dma_we       <= 1'b1;
                                                dma_addr     <= {2'b11, 24'd0};
                                                dma_wdata    <= 32'hFFFF_FFFF;
                                                edma_st      <= EDMA_MC_ERASE;
                                            end else begin
                                                if (cmd_cur == 8'h89)                   mc_status    <= 8'h41; // CLEAR_STATUS
                                                if (cmd_cur == 8'h85)                   mc_status[5] <= 1'b0;  // WAKE
                                                if (cmd_cur == 8'h87)                   mc_status[5] <= 1'b1;  // SLEEP
                                                if (cmd_cur == 8'h81 && cnt_cur >= 3'd2) mc_int_en   <= ab0[0]; // ENABLE_INT
                                                cr[0][0]  <= 1'b0;
                                                csr[0][3] <= 1'b1;
                                            end
                                        end
                                    end else if (rw_mode == 2'd0) begin
                                        // Memory Card Immediate Read
                                        if (mc_cmd == 8'h00) begin
                                            data[0]   <= MC_CARD_ID;
                                            cr[0][0]  <= 1'b0;
                                            csr[0][3] <= 1'b1;
                                        end else if (mc_cmd == 8'h83) begin
                                            data[0]   <= {mc_status, 24'h00_0000};
                                            cr[0][0]  <= 1'b0;
                                            csr[0][3] <= 1'b1;
                                        end else if (mc_cmd == 8'h52 && mc_dummy_rem != 3'd0) begin
                                            // Consume 4 latency dummy bytes before data
                                            data[0]      <= 32'd0;
                                            mc_dummy_rem <= (nbytes >= mc_dummy_rem) ? 3'd0 : (mc_dummy_rem - nbytes);
                                            cr[0][0]     <= 1'b0;
                                            csr[0][3]    <= 1'b1;
                                        end else if (mc_cmd == 8'h52) begin
                                            // Immediate read from DDR4 MemCard
                                            mc_imm_nbytes <= nbytes;
                                            dma_req       <= 1'b1;
                                            dma_we        <= 1'b0;
                                            dma_addr      <= {2'b11, 3'd0, mc_addr};
                                            edma_st       <= EDMA_MC_IMM_RD;
                                        end else begin
                                            data[0]   <= 32'hFFFF_FFFF;
                                            cr[0][0]  <= 1'b0;
                                            csr[0][3] <= 1'b1;
                                        end
                                    end
                                end else if (ch_idx == 2'd0 && csr[0][9:7] == 3'b010 && ipl_cmd_active && ipl_is_sram &&
                                             (rw_mode == 2'd1 || rw_mode == 2'd2)) begin
                                    // Byte-serial Immediate SRAM Write via RAMB18E2
                                    sram_wr_buf    <= data[0];
                                    sram_nbytes    <= nbytes;
                                    sram_cnt       <= 3'd0;
                                    sram_op_is_dma <= 1'b0;
                                    edma_st        <= EDMA_SRAM_WR;
                                end else if (ch_idx == 2'd0 && csr[0][9:7] == 3'b010 && ipl_cmd_active && ipl_is_sram &&
                                             (rw_mode == 2'd0)) begin
                                    // Byte-serial Immediate SRAM Read via RAMB18E2
                                    sram_nbytes    <= nbytes;
                                    sram_cnt       <= 3'd0;
                                    sram_op_is_dma <= 1'b0;
                                    edma_st        <= EDMA_SRAM_RD;
                                end else begin
                                    // Non-MemCard / Non-SRAM Immediate Transfer (completes in 1 cycle)
                                    cr[ch_idx][0]  <= 1'b0;
                                    csr[ch_idx][3] <= 1'b1;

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
                                            end else if (ipl_is_rtc) begin
                                                rtc_counter <= data[0];
                                            end
                                        end else if (rw_mode == 2'd0) begin
                                            if (ipl_is_rtc) begin
                                                data[0] <= rtc_counter;
                                            end else if (ipl_is_rom) begin
                                                data[0]      <= rom_in_font ? font_rd_data : 32'h0000_0000;
                                                ipl_byte_pos <= ipl_byte_pos + {21'd0, nbytes};
                                            end else begin
                                                data[0] <= 32'h0000_0000;
                                            end
                                        end
                                    end else if (rw_mode == 2'd0) begin
                                        data[ch_idx] <= 32'hFFFF_FFFF; // Empty Slot B / Expansion
                                    end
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
                3'd0:    mmio_rdata = (ch_idx == 2'd0) ? (csr[0] | 32'h0000_1000) : csr[ch_idx];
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
