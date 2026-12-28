// flipper_dsp.sv — 100% PL Flipper Audio DSP Interface (0xCC00_5000..0xCC00_50FF)
//
// Integrates:
//   1) Authentic 100% PL 16-bit Macronix/Nintendo GC-DSP core (flipper_dsp_core)
//   2) Bidirectional CPU<->DSP 32-bit Mailboxes (0x00..0x06) & DSP_CSR (0x0A)
//   3) Real Hardware 16 MB ARAM <-> 24 MB MEM1 DMA Engine (0x20..0x2E) -> ARINT
//   4) Real Hardware 48/32 kHz Stereo PCM AI Audio DMA Engine (0x30..0x3A) -> AIDINT
//   5) 3-client round-robin/priority DMA arbiter onto a single 32-bit big-endian
//      master port (dma_addr[25]=0 -> MEM1 0x4000_0000, dma_addr[25]=1 -> ARAM 0x4200_0000)
`timescale 1ns / 1ps

module flipper_dsp (
    input  logic        clk,
    input  logic        rst_n,

    // 16-bit MMIO Bus (0xCC00_5000..0xCC00_507F)
    input  logic        mmio_req,
    input  logic        mmio_we,
    input  logic [11:0] mmio_off,
    input  logic [15:0] mmio_wdata,
    output logic [15:0] mmio_rdata,

    // Interrupt to PI (PI_BIT_DSP) — OR of AIDINT, ARINT, DSPINT (each masked by *MSK)
    output logic        dsp_irq,

    // Sample clock from flipper_ai (48 kHz or 32 kHz)
    input  logic        ai_sample_tick,
    input  logic [7:0]  ai_vol_l,
    input  logic [7:0]  ai_vol_r,

    // Real-time 16-bit signed stereo PCM audio output (for KV260 audio DAC / sim WAV capture)
    output logic        audio_valid,
    output logic signed [15:0] audio_l,
    output logic signed [15:0] audio_r,

    // Optional runtime IROM/DROM preloader (open-source dsp_rom.bin / dsp_coef.bin)
    input  logic        rom_load_we,
    input  logic        rom_load_is_drom,
    input  logic [11:0] rom_load_addr,
    input  logic [15:0] rom_load_data,

    // 32-bit Big-Endian DMA Master to flipper_mi Master 3
    // dma_addr[25]=0 -> 24 MB MEM1 (0x0000000..0x17FFFFF)
    // dma_addr[25]=1 -> 16 MB ARAM (0x0000000..0x0FFFFFF)
    output logic        dma_req,
    output logic        dma_we,
    output logic [25:0] dma_addr,
    output logic [31:0] dma_wdata,
    input  logic        dma_ready,
    input  logic [31:0] dma_rdata,

    // Debug telemetry
    output logic [15:0] dbg_dsp_pc,
    output logic [31:0] dbg_dsp_insns
);

    // =========================================================================
    // 1. CPU <-> DSP Mailboxes & DSP_CSR (0x00..0x0A)
    // =========================================================================
    logic [31:0] cpu_mbox;       // 0x00/0x02 (bit 31 = valid flag for DSP)
    logic        cpu_mbox_valid;
    logic [31:0] dsp_mbox;       // 0x04/0x06 (bit 31 = valid flag for CPU)
    logic        dsp_mbox_valid;

    // CSR (0x0A) bits:
    //  [0]  RES       - DSP reset (1=reset)
    //  [1]  PIINT     - CPU->DSP interrupt request
    //  [2]  HALT      - DSP halt (1=halted)
    //  [3]  AIDINT    - AI DMA interrupt status (W1C)
    //  [4]  AIDINTMSK - AI DMA interrupt mask
    //  [5]  ARINT     - ARAM DMA interrupt status (W1C)
    //  [6]  ARINTMSK  - ARAM DMA interrupt mask
    //  [7]  DSPINT    - DSP interrupt status (W1C)
    //  [8]  DSPINTMSK - DSP interrupt mask
    //  [9]  DSPDMA    - DSP internal DMA busy (RO)
    //  [10] RESETV    - Boot vector (0=IROM 0x8000, 1=IRAM 0x0000) -> inverted vs INIT!
    //  [11] INIT      - DSP init status / boot IROM flag (Dolphin OS polls bit 11 clearing!)
    logic        csr_res;
    logic        csr_piint;
    logic        csr_halt;
    logic        csr_aidint, csr_aidintmsk;
    logic        csr_arint,  csr_arintmsk;
    logic        csr_dspint, csr_dspintmsk;
    logic        csr_resetv;
    logic        csr_init;
    logic [3:0]  csr_init_cnt;
    logic [2:0]  csr_res_cnt;

    // ARAM Config Registers (0x12, 0x16, 0x1A)
    logic [15:0] ar_size;    // Default 0x0063 (16 MB internal ARAM)
    logic [15:0] ar_mode;    // Bit 0 = 1 (ARAM ready!)
    logic [15:0] ar_refresh; // Default 0x009C

    // ARAM DMA Registers (0x20..0x2E)
    logic [31:0] ar_mmaddr;  // 0x20/0x22 MEM1 physical address (32B aligned)
    logic [31:0] ar_araddr;  // 0x24/0x26 ARAM address (32B aligned)
    logic [31:0] ar_cnt;     // 0x28/0x2A [31]=dir (0=MEM1->ARAM, 1=ARAM->MEM1), [24:0]=bytes

    // AI Audio DMA Registers (0x30..0x3A)
    logic [31:0] ai_dma_start;      // 0x30/0x32 MEM1 physical address (32B aligned)
    logic [15:0] ai_dma_ctrl;       // 0x36 [15]=enable, [14:0]=length in 32-byte blocks
    logic [14:0] ai_dma_blocks_rem; // 0x3A remaining 32-byte blocks

    // Core interface signals
    logic        core_dma_busy;
    logic        core_irq_pulse;
    logic        core_pi_int_ack;
    logic        core_cpu_mbox_rd_lo;
    logic [15:0] core_dsp_mbox_hi, core_dsp_mbox_lo;
    logic        core_dsp_mbox_wr_hi, core_dsp_mbox_wr_lo;
    logic        core_mem_req, core_mem_we;
    logic [25:0] core_mem_addr;
    logic [31:0] core_mem_wdata;
    logic        core_mem_ready;
    logic [31:0] core_mem_rdata;

    assign dsp_irq = (csr_aidint & csr_aidintmsk) |
                     (csr_arint  & csr_arintmsk)  |
                     (csr_dspint & csr_dspintmsk);

    // Instantiate 100% PL GC-DSP Core
    flipper_dsp_core u_dsp_core (
        .clk              (clk),
        .rst_n            (rst_n),
        .dsp_reset        (csr_res),
        .dsp_halt         (csr_halt),
        .dsp_boot_irom    (~csr_resetv), // ResetV=0 -> boot 0x8000 IROM; ResetV=1 -> 0x0000
        .dsp_pi_int       (csr_piint),
        .dsp_pi_int_ack   (core_pi_int_ack),
        .dsp_dma_busy     (core_dma_busy),
        .dsp_irq_pulse    (core_irq_pulse),
        .cpu_mbox_data    (cpu_mbox),
        .cpu_mbox_valid   (cpu_mbox_valid),
        .cpu_mbox_rd_lo   (core_cpu_mbox_rd_lo),
        .dsp_mbox_hi      (core_dsp_mbox_hi),
        .dsp_mbox_lo      (core_dsp_mbox_lo),
        .dsp_mbox_valid   (dsp_mbox_valid),
        .dsp_mbox_wr_hi   (core_dsp_mbox_wr_hi),
        .dsp_mbox_wr_lo   (core_dsp_mbox_wr_lo),
        .rom_load_we      (rom_load_we),
        .rom_load_is_drom (rom_load_is_drom),
        .rom_load_addr    (rom_load_addr),
        .rom_load_data    (rom_load_data),
        .mem_req          (core_mem_req),
        .mem_we           (core_mem_we),
        .mem_addr         (core_mem_addr),
        .mem_wdata        (core_mem_wdata),
        .mem_ready        (core_mem_ready),
        .mem_rdata        (core_mem_rdata),
        .dbg_pc           (dbg_dsp_pc),
        .dbg_insns        (dbg_dsp_insns)
    );

    // =========================================================================
    // 2. Hardware ARAM <-> MEM1 DMA Engine (0xCC00_5020..0xCC00_502E)
    // =========================================================================
    typedef enum logic [1:0] {
        AR_IDLE,
        AR_READ,
        AR_WRITE
    } ar_state_t;

    ar_state_t   ar_st;
    logic        ar_dir_to_mem; // 0=MEM1->ARAM, 1=ARAM->MEM1
    logic [24:0] ar_cur_mm;
    logic [25:0] ar_cur_ar;
    logic [24:0] ar_bytes_rem;
    logic [31:0] ar_buf_word;
    logic        ar_dma_req, ar_dma_we;
    logic [25:0] ar_dma_addr;
    logic [31:0] ar_dma_wdata;
    logic        ar_dma_ready;
    logic [31:0] ar_dma_rdata;
    logic        ar_done_pulse;

    // =========================================================================
    // 3. Hardware AI Stereo PCM Audio DMA Engine (0xCC00_5030..0xCC00_503A)
    // =========================================================================
    // Each 32-byte block = 8 stereo 16-bit samples (8 x 32-bit words).
    logic        aid_active;
    logic [24:0] aid_cur_addr;
    logic [2:0]  aid_word_in_blk; // 0..7 words inside current 32B block
    logic [7:0]  aid_pend_ticks;  // Saturating pending sample-tick queue (0..255 ticks, zero lost ticks!)
    logic        aid_dma_req;
    logic [25:0] aid_dma_addr;
    logic        aid_dma_ready;
    logic [31:0] aid_dma_rdata;
    logic        aid_done_pulse;

    // =========================================================================
    // 4. 3-Client Priority DMA Arbiter (AI Audio > ARAM DMA > DSP Core DMA)
    // =========================================================================
    typedef enum logic [1:0] {
        ARB_NONE,
        ARB_AI,
        ARB_AR,
        ARB_CORE
    } arb_owner_t;

    arb_owner_t arb_owner;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            arb_owner <= ARB_NONE;
            dma_req   <= 1'b0;
            dma_we    <= 1'b0;
            dma_addr  <= 26'd0;
            dma_wdata <= 32'd0;
        end else begin
            if (arb_owner != ARB_NONE) begin
                if (dma_ready) begin
                    dma_req   <= 1'b0;
                    arb_owner <= ARB_NONE;
                end
            end else begin
                if (aid_dma_req) begin
                    arb_owner <= ARB_AI;
                    dma_req   <= 1'b1;
                    dma_we    <= 1'b0;
                    dma_addr  <= aid_dma_addr;
                    dma_wdata <= 32'd0;
                end else if (ar_dma_req) begin
                    arb_owner <= ARB_AR;
                    dma_req   <= 1'b1;
                    dma_we    <= ar_dma_we;
                    dma_addr  <= ar_dma_addr;
                    dma_wdata <= ar_dma_wdata;
                end else if (core_mem_req) begin
                    arb_owner <= ARB_CORE;
                    dma_req   <= 1'b1;
                    dma_we    <= core_mem_we;
                    dma_addr  <= core_mem_addr;
                    dma_wdata <= core_mem_wdata;
                end
            end
        end
    end

    assign aid_dma_ready  = (arb_owner == ARB_AI)   && dma_ready;
    assign aid_dma_rdata  = dma_rdata;
    assign ar_dma_ready   = (arb_owner == ARB_AR)   && dma_ready;
    assign ar_dma_rdata   = dma_rdata;
    assign core_mem_ready = (arb_owner == ARB_CORE) && dma_ready;
    assign core_mem_rdata = dma_rdata;

    // =========================================================================
    // 5. Register File, ARAM DMA FSM, and AI Audio DMA FSM
    // =========================================================================
    logic ar_start_trigger;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cpu_mbox          <= 32'd0;
            cpu_mbox_valid    <= 1'b0;
            dsp_mbox          <= 32'd0;
            dsp_mbox_valid    <= 1'b0;
            csr_res           <= 1'b0;   // Self-clearing reset pulse; starts halted (csr_halt=1)
            csr_piint         <= 1'b0;
            csr_halt          <= 1'b1;
            csr_aidint        <= 1'b0;
            csr_aidintmsk     <= 1'b0;
            csr_arint         <= 1'b0;
            csr_arintmsk      <= 1'b0;
            csr_dspint        <= 1'b0;
            csr_dspintmsk     <= 1'b0;
            csr_resetv        <= 1'b0;
            csr_init          <= 1'b1;
            csr_init_cnt      <= 4'd8;
            csr_res_cnt       <= 3'd0;
            ar_size           <= 16'h0043; // Exact 16 MB internal ARAM (0 MB expansion)
            ar_mode           <= 16'h0001; // Ready
            ar_refresh        <= 16'h009C;
            ar_mmaddr         <= 32'd0;
            ar_araddr         <= 32'd0;
            ar_cnt            <= 32'd0;
            ai_dma_start      <= 32'd0;
            ai_dma_ctrl       <= 16'd0;
            ai_dma_blocks_rem <= 15'd0;
            ar_st             <= AR_IDLE;
            ar_dir_to_mem     <= 1'b0;
            ar_cur_mm         <= 25'd0;
            ar_cur_ar         <= 26'd0;
            ar_bytes_rem      <= 25'd0;
            ar_buf_word       <= 32'd0;
            ar_dma_req        <= 1'b0;
            ar_dma_we         <= 1'b0;
            ar_dma_addr       <= 26'd0;
            ar_dma_wdata      <= 32'd0;
            ar_done_pulse     <= 1'b0;
            ar_start_trigger  <= 1'b0;
            aid_active        <= 1'b0;
            aid_cur_addr      <= 25'd0;
            aid_word_in_blk   <= 3'd0;
            aid_pend_ticks    <= 8'd0;
            aid_dma_req       <= 1'b0;
            aid_dma_addr      <= 26'd0;
            aid_done_pulse    <= 1'b0;
            audio_valid       <= 1'b0;
            audio_l           <= 16'sd0;
            audio_r           <= 16'sd0;
        end else begin
            ar_done_pulse    <= 1'b0;
            ar_start_trigger <= 1'b0;
            aid_done_pulse   <= 1'b0;
            audio_valid      <= 1'b0;

            // Self-clear CSR_INIT bit 11 after brief init window (Dolphin OS polls bit 11 == 0!)
            if (csr_init && !csr_halt) begin
                if (csr_init_cnt == 4'd0) csr_init <= 1'b0;
                else csr_init_cnt <= csr_init_cnt - 4'd1;
            end

            // Self-clear CSR_RES bit 0 after 4-cycle hardware DSP reset pulse (Dolphin OS polls bit 0 == 0!)
            if (csr_res) begin
                if (csr_res_cnt == 3'd0) csr_res <= 1'b0;
                else csr_res_cnt <= csr_res_cnt - 3'd1;
            end

            // DSP Core events
            if (core_cpu_mbox_rd_lo) cpu_mbox_valid <= 1'b0;
            if (core_dsp_mbox_wr_hi) dsp_mbox[31:16] <= core_dsp_mbox_hi;
            if (core_dsp_mbox_wr_lo) begin
                dsp_mbox[15:0] <= core_dsp_mbox_lo;
                dsp_mbox_valid <= 1'b1;
            end
            if (core_irq_pulse) csr_dspint <= 1'b1;
            if (core_pi_int_ack) csr_piint <= 1'b0;

            // ARAM DMA FSM
            case (ar_st)
                AR_IDLE: begin
                    ar_dma_req <= 1'b0;
                    if (ar_start_trigger) begin
                        if (ar_cnt[24:0] == 25'd0) begin
                            csr_arint <= 1'b1;
                        end else begin
                            logic [25:0] ar_start_a;
                            ar_start_a    = ar_araddr[25:0] & 26'h3FF_FFE0;
                            ar_dir_to_mem <= ar_cnt[31];
                            ar_cur_mm     <= ar_mmaddr[24:0] & 25'h1FF_FFE0;
                            ar_cur_ar     <= ar_start_a;
                            ar_bytes_rem  <= ar_cnt[24:0]    & 25'h1FF_FFE0;
                            // Unpopulated ARAM >= 16MB (bit 25:24 != 0): reads return 0, writes are no-op (no 16MB wrap!)
                            if (ar_cnt[31] && (ar_start_a[25:24] != 2'b00)) begin
                                ar_buf_word  <= 32'd0;
                                ar_dma_req   <= 1'b1;
                                ar_dma_we    <= 1'b1;
                                ar_dma_wdata <= 32'd0;
                                ar_dma_addr  <= {1'b0, ar_mmaddr[24:0] & 25'h1FF_FFE0};
                                ar_st        <= AR_WRITE;
                            end else if (!ar_cnt[31] && (ar_start_a[25:24] != 2'b00)) begin
                                ar_bytes_rem  <= 25'd0;
                                ar_cnt[24:0]  <= 25'd0;
                                ar_dma_req    <= 1'b0;
                                ar_st         <= AR_IDLE;
                                csr_arint     <= 1'b1;
                                ar_done_pulse <= 1'b1;
                            end else begin
                                ar_st         <= AR_READ;
                                ar_dma_req    <= 1'b1;
                                ar_dma_we     <= 1'b0;
                                // Source address: dir=0 -> MEM1 (bit25=0), dir=1 -> ARAM (bit25=1)
                                ar_dma_addr   <= ar_cnt[31] ? {2'b10, ar_start_a[23:0]}
                                                            : {1'b0,  ar_mmaddr[24:0] & 25'h1FF_FFE0};
                            end
                        end
                    end
                end
                AR_READ: begin
                    if (ar_dma_ready) begin
                        ar_buf_word  <= ar_dma_rdata;
                        ar_dma_req   <= 1'b1;
                        ar_dma_we    <= 1'b1;
                        ar_dma_wdata <= ar_dma_rdata;
                        // Destination address: dir=0 -> ARAM (bit25=1), dir=1 -> MEM1 (bit25=0)
                        ar_dma_addr  <= ar_dir_to_mem ? {1'b0,  ar_cur_mm}
                                                      : {2'b10, ar_cur_ar[23:0]};
                        ar_st        <= AR_WRITE;
                    end
                end
                AR_WRITE: begin
                    if (ar_dma_ready) begin
                        logic [25:0] nxt_ar;
                        nxt_ar    = ar_cur_ar + 26'd4;
                        ar_cur_mm <= ar_cur_mm + 25'd4;
                        ar_cur_ar <= nxt_ar;
                        if (ar_bytes_rem <= 25'd4) begin
                            ar_bytes_rem <= 25'd0;
                            ar_cnt[24:0] <= 25'd0;
                            ar_dma_req   <= 1'b0;
                            ar_st        <= AR_IDLE;
                            csr_arint    <= 1'b1;
                            ar_done_pulse <= 1'b1;
                        end else if (ar_dir_to_mem && (nxt_ar[25:24] != 2'b00)) begin
                            ar_bytes_rem <= ar_bytes_rem - 25'd4;
                            ar_cnt[24:0] <= ar_bytes_rem - 25'd4;
                            ar_dma_req   <= 1'b1;
                            ar_dma_we    <= 1'b1;
                            ar_dma_wdata <= 32'd0;
                            ar_dma_addr  <= {1'b0, ar_cur_mm + 25'd4};
                            ar_st        <= AR_WRITE;
                        end else if (!ar_dir_to_mem && (nxt_ar[25:24] != 2'b00)) begin
                            ar_bytes_rem  <= 25'd0;
                            ar_cnt[24:0]  <= 25'd0;
                            ar_dma_req    <= 1'b0;
                            ar_st         <= AR_IDLE;
                            csr_arint     <= 1'b1;
                            ar_done_pulse <= 1'b1;
                        end else begin
                            ar_bytes_rem <= ar_bytes_rem - 25'd4;
                            ar_cnt[24:0] <= ar_bytes_rem - 25'd4;
                            ar_dma_req   <= 1'b1;
                            ar_dma_we    <= 1'b0;
                            ar_dma_addr  <= ar_dir_to_mem ? {2'b10, nxt_ar[23:0]}
                                                          : {1'b0,  ar_cur_mm + 25'd4};
                            ar_st        <= AR_READ;
                        end
                    end
                end
                default: ar_st <= AR_IDLE;
            endcase

            // AI Audio DMA FSM (streams 16-bit stereo samples at 48/32 kHz from MEM1)
            if (ai_dma_ctrl[15] && (ai_dma_ctrl[14:0] != 15'd0)) begin
                if (!aid_active) begin
                    aid_active        <= 1'b1;
                    aid_cur_addr      <= ai_dma_start[24:0] & 25'h1FF_FFE0;
                    ai_dma_blocks_rem <= ai_dma_ctrl[14:0];
                    aid_word_in_blk   <= 3'd0;
                    aid_pend_ticks    <= {7'd0, ai_sample_tick};
                    csr_aidint        <= 1'b1; // Dolphin DSP.cpp: latch & fire AIDINT immediately on 0->1 enable!
                end else begin
                    case ({ai_sample_tick, (aid_dma_req && aid_dma_ready)})
                        2'b10: if (aid_pend_ticks != 8'hFF) aid_pend_ticks <= aid_pend_ticks + 8'd1;
                        2'b01: if (aid_pend_ticks != 8'd0)  aid_pend_ticks <= aid_pend_ticks - 8'd1;
                        default: ;
                    endcase
                    if (!aid_dma_req && ((aid_pend_ticks != 8'd0) || ai_sample_tick)) begin
                        aid_dma_req  <= 1'b1;
                        aid_dma_addr <= {1'b0, aid_cur_addr};
                    end else if (aid_dma_req && aid_dma_ready) begin
                        aid_dma_req     <= 1'b0;
                        // GC AI DMA stores Big-Endian signed 16-bit stereo: [31:16]=L, [15:0]=R
                        audio_l         <= $signed(aid_dma_rdata[31:16]);
                        audio_r         <= $signed(aid_dma_rdata[15:0]);
                        audio_valid     <= 1'b1;
                        aid_cur_addr    <= aid_cur_addr + 25'd4;
                        if (aid_word_in_blk == 3'd7) begin
                            aid_word_in_blk <= 3'd0;
                            if (ai_dma_blocks_rem <= 15'd1) begin
                                // Completed buffer: fire AIDINT and reload next start/len automatically!
                                csr_aidint        <= 1'b1;
                                aid_done_pulse    <= 1'b1;
                                aid_cur_addr      <= ai_dma_start[24:0] & 25'h1FF_FFE0;
                                ai_dma_blocks_rem <= ai_dma_ctrl[14:0];
                            end else begin
                                ai_dma_blocks_rem <= ai_dma_blocks_rem - 15'd1;
                            end
                        end else begin
                            aid_word_in_blk <= aid_word_in_blk + 3'd1;
                        end
                    end
                end
            end else begin
                aid_active        <= 1'b0;
                aid_dma_req       <= 1'b0;
                aid_pend_ticks    <= 8'd0;
                ai_dma_blocks_rem <= 15'd0;
            end

            // CPU MMIO Reads (side effect: reading 0x06 DSP_MAILBOX_L clears dsp_mbox_valid!)
            if (mmio_req && !mmio_we && (mmio_off[6:1] == 6'h03) && !core_dsp_mbox_wr_lo) begin
                dsp_mbox_valid <= 1'b0;
            end

            // CPU MMIO Writes (16-bit register offsets 0x00..0x3A)
            if (mmio_req && mmio_we) begin
                case (mmio_off[6:1])
                    6'h00: cpu_mbox[31:16] <= mmio_wdata; // 0x00 CPU_MBOX_H
                    6'h01: begin                          // 0x02 CPU_MBOX_L -> sets valid!
                        cpu_mbox[15:0] <= mmio_wdata;
                        cpu_mbox_valid <= 1'b1;
                    end
                    6'h05: begin // 0x0A DSP_CSR
                        if (mmio_wdata[0]) begin
                            csr_res        <= 1'b1;
                            csr_res_cnt    <= 3'd4;
                            cpu_mbox_valid <= 1'b0;
                            dsp_mbox_valid <= 1'b0;
                            csr_piint      <= 1'b0;
                        end else begin
                            csr_res        <= 1'b0;
                        end
                        if (mmio_wdata[1]) csr_piint <= 1'b1; // Set by CPU, cleared by DSP ack or reset
                        csr_halt      <= mmio_wdata[2];
                        if (mmio_wdata[3] &&
                            !(!aid_active && ai_dma_ctrl[15] && (ai_dma_ctrl[14:0] != 15'd0)) &&
                            !(aid_active && aid_dma_req && aid_dma_ready && aid_word_in_blk == 3'd7 && ai_dma_blocks_rem <= 15'd1))
                            csr_aidint <= 1'b0; // W1C
                        csr_aidintmsk <= mmio_wdata[4];
                        if (mmio_wdata[5] && !(ar_st == AR_WRITE && ar_dma_ready && ar_bytes_rem <= 25'd4) && !(ar_st == AR_IDLE && ar_start_trigger && ar_cnt[24:0] == 25'd0)) csr_arint  <= 1'b0; // W1C
                        csr_arintmsk  <= mmio_wdata[6];
                        if (mmio_wdata[7] && !core_irq_pulse) csr_dspint <= 1'b0; // W1C
                        csr_dspintmsk <= mmio_wdata[8];
                        csr_resetv    <= mmio_wdata[10];
                        if (mmio_wdata[11]) begin
                            csr_init     <= 1'b1;
                            csr_init_cnt <= 4'd8;
                        end
                    end
                    6'h09: ar_size    <= mmio_wdata;       // 0x12 AR_SIZE
                    6'h0B: ar_mode    <= mmio_wdata | 16'h0001; // 0x16 AR_MODE (always ready)
                    6'h0D: ar_refresh <= mmio_wdata;       // 0x1A AR_REFRESH
                    6'h10: ar_mmaddr[31:16] <= mmio_wdata & 16'h03FF; // 0x20 AR_DMA_MMADDR_H
                    6'h11: ar_mmaddr[15:0]  <= mmio_wdata & 16'hFFE0; // 0x22 AR_DMA_MMADDR_L
                    6'h12: ar_araddr[31:16] <= mmio_wdata & 16'h03FF; // 0x24 AR_DMA_ARADDR_H (26-bit GC ARAM space!)
                    6'h13: ar_araddr[15:0]  <= mmio_wdata & 16'hFFE0; // 0x26 AR_DMA_ARADDR_L
                    6'h14: ar_cnt[31:16]    <= mmio_wdata;            // 0x28 AR_DMA_CNT_H
                    6'h15: begin                                      // 0x2A AR_DMA_CNT_L -> trigger!
                        ar_cnt[15:0]     <= mmio_wdata & 16'hFFE0;
                        ar_start_trigger <= 1'b1;
                    end
                    6'h18: ai_dma_start[31:16] <= mmio_wdata & 16'h03FF; // 0x30 AI_DMA_START_H
                    6'h19: ai_dma_start[15:0]  <= mmio_wdata & 16'hFFE0; // 0x32 AI_DMA_START_L
                    6'h1B: ai_dma_ctrl         <= mmio_wdata;            // 0x36 AI_DMA_CTRL
                    default: ;
                endcase
            end
        end
    end

    always_comb begin
        case (mmio_off[6:1])
            6'h00: mmio_rdata = {cpu_mbox_valid, cpu_mbox[30:16]};
            6'h01: mmio_rdata = cpu_mbox[15:0];
            6'h02: mmio_rdata = {dsp_mbox_valid, dsp_mbox[30:16]};
            6'h03: mmio_rdata = dsp_mbox[15:0];
            6'h05: mmio_rdata = {4'd0, csr_init, csr_resetv, (core_dma_busy || (ar_st != AR_IDLE)),
                                 csr_dspintmsk, csr_dspint, csr_arintmsk, csr_arint,
                                 csr_aidintmsk, csr_aidint, csr_halt, csr_piint, csr_res};
            6'h09: mmio_rdata = ar_size;
            6'h0B: mmio_rdata = ar_mode;
            6'h0D: mmio_rdata = ar_refresh;
            6'h10: mmio_rdata = ar_mmaddr[31:16];
            6'h11: mmio_rdata = ar_mmaddr[15:0];
            6'h12: mmio_rdata = ar_araddr[31:16];
            6'h13: mmio_rdata = ar_araddr[15:0];
            6'h14: mmio_rdata = ar_cnt[31:16];
            6'h15: mmio_rdata = ar_cnt[15:0];
            6'h18: mmio_rdata = ai_dma_start[31:16];
            6'h19: mmio_rdata = ai_dma_start[15:0];
            6'h1B: mmio_rdata = ai_dma_ctrl;
            6'h1D: mmio_rdata = {1'b0, ai_dma_blocks_rem}; // 0x3A AI_DMA_BYTES_LEFT (in 32B blocks)
            default: mmio_rdata = 16'd0;
        endcase
    end
endmodule
