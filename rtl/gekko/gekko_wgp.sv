// gekko_wgp.sv — Compact LUTRAM-Backed 256-Byte Gekko Write-Gather Pipe (WPAR @ 0xCC00_8000)
// Supports real DOL-001 hardware 32-byte burst DMA into MEM1 at PI_FIFO_WP (when PI_FIFO_END != 0)
// so both linked CPU+GP FIFOs and unlinked GXBeginDisplayList / multi-buffered FIFOs work identically
// to original GameCube hardware, with a legacy direct-CP fallback when PI_FIFO is unconfigured.
`timescale 1ns / 1ps

module gekko_wgp #(
    parameter int FIFO_DEPTH = 256
) (
    input  logic        clk,
    input  logic        rst_n,

    input  logic        cpu_wr_en,
    input  logic [2:0]  cpu_wr_size,   // 1, 2, or 4 bytes
    input  logic [31:0] cpu_wr_data,
    output logic        cpu_wr_ready,

    input  logic        wgp_flush,

    // PI FIFO configuration & MEM1 32-byte burst DMA master
    input  logic        pi_fifo_en,    // 1 when PI_FIFO_END != 0 (real hardware MEM1 FIFO mode)
    input  logic [24:0] pi_fifo_wptr,  // Current 32B-aligned PI_FIFO_WP physical address
    input  logic        cp_ring_full = 1'b0, // Linked-mode backpressure when CP_WP+32 == CP_RP
    output logic        dma_req,
    output logic        dma_we,
    output logic [24:0] dma_addr,
    output logic [31:0] dma_wdata,
    input  logic        dma_ready,

    output logic        burst32_pulse,
    output logic [7:0]  wgp_level,
    output logic        wgp_not_empty, // Real WPAR[0] BNE (Buffer Not Empty)

    // Legacy direct-to-CP byte stream (active only when pi_fifo_en == 0)
    output logic        cp_valid,
    output logic [7:0]  cp_byte,
    input  logic        cp_ready
);
    localparam int ADDR_W   = $clog2(FIFO_DEPTH);
    localparam int BANK_D   = FIFO_DEPTH / 4;
    localparam int BANK_AW  = ADDR_W - 2;

    // 4-bank byte-interleaved 256-byte LUTRAM (4 x 64 x 8-bit) -> 1-cycle 1/2/4-byte unaligned accept!
    (* ram_style = "distributed" *) logic [7:0] mem0 [0:BANK_D-1];
    (* ram_style = "distributed" *) logic [7:0] mem1 [0:BANK_D-1];
    (* ram_style = "distributed" *) logic [7:0] mem2 [0:BANK_D-1];
    (* ram_style = "distributed" *) logic [7:0] mem3 [0:BANK_D-1];

    logic [ADDR_W-1:0] wr_ptr, rd_ptr;
    logic [ADDR_W:0]   count;
    logic [4:0]        burst_byte_cnt;

    // 32-byte MEM1 Burst DMA FSM (8 x 32-bit big-endian words)
    typedef enum logic [1:0] {
        WDMA_IDLE,
        WDMA_PACK,
        WDMA_WAIT,
        WDMA_WAIT_WP
    } wdma_st_t;

    wdma_st_t    dma_st;
    logic [24:0] burst_base;
    logic [2:0]  burst_word;   // 0..7
    logic [1:0]  pack_byte;    // 0..3
    logic [31:0] word_buf;
    logic        flush_pend;

    assign cpu_wr_ready  = (count <= (FIFO_DEPTH - 8));
    assign wgp_level     = (count > 255) ? 8'hFF : count[7:0];
    assign wgp_not_empty = (count != 0) || (dma_st != WDMA_IDLE);

    wire [7:0] rd_byte = (rd_ptr[1:0] == 2'd0) ? mem0[rd_ptr[ADDR_W-1:2]] :
                         (rd_ptr[1:0] == 2'd1) ? mem1[rd_ptr[ADDR_W-1:2]] :
                         (rd_ptr[1:0] == 2'd2) ? mem2[rd_ptr[ADDR_W-1:2]] :
                                                 mem3[rd_ptr[ADDR_W-1:2]];

    assign cp_valid = !pi_fifo_en && (count != 0);
    assign cp_byte  = rd_byte;

    wire       do_push    = cpu_wr_en && cpu_wr_ready && !(wgp_flush && dma_st == WDMA_IDLE);
    wire [2:0] push_bytes = !do_push ? 3'd0 :
                            (cpu_wr_size == 3'd1) ? 3'd1 :
                            (cpu_wr_size == 3'd2) ? 3'd2 : 3'd4;
    wire do_pop_cp   = cp_valid && cp_ready;
    wire do_pop_dma  = (dma_st == WDMA_PACK) && (count != 0);
    wire do_pop      = do_pop_cp || do_pop_dma;

    // Map incoming big-endian 1/2/4-byte store into 4 byte lanes (b0..b3)
    logic [7:0] in_b [0:3];
    always_comb begin
        case (cpu_wr_size)
            3'd1: begin
                in_b[0] = cpu_wr_data[7:0];
                in_b[1] = 8'd0;
                in_b[2] = 8'd0;
                in_b[3] = 8'd0;
            end
            3'd2: begin
                in_b[0] = cpu_wr_data[15:8];
                in_b[1] = cpu_wr_data[7:0];
                in_b[2] = 8'd0;
                in_b[3] = 8'd0;
            end
            default: begin
                in_b[0] = cpu_wr_data[31:24];
                in_b[1] = cpu_wr_data[23:16];
                in_b[2] = cpu_wr_data[15:8];
                in_b[3] = cpu_wr_data[7:0];
            end
        endcase
    end

    // Per-bank write enable, row address, and data for 1-cycle unaligned 1/2/4B write
    wire [1:0] rel0 = 2'd0 - wr_ptr[1:0];
    wire [1:0] rel1 = 2'd1 - wr_ptr[1:0];
    wire [1:0] rel2 = 2'd2 - wr_ptr[1:0];
    wire [1:0] rel3 = 2'd3 - wr_ptr[1:0];

    wire [ADDR_W-1:0] addr0 = wr_ptr + {{(ADDR_W-2){1'b0}}, rel0};
    wire [ADDR_W-1:0] addr1 = wr_ptr + {{(ADDR_W-2){1'b0}}, rel1};
    wire [ADDR_W-1:0] addr2 = wr_ptr + {{(ADDR_W-2){1'b0}}, rel2};
    wire [ADDR_W-1:0] addr3 = wr_ptr + {{(ADDR_W-2){1'b0}}, rel3};

    wire we0 = do_push && ({1'b0, rel0} < push_bytes);
    wire we1 = do_push && ({1'b0, rel1} < push_bytes);
    wire we2 = do_push && ({1'b0, rel2} < push_bytes);
    wire we3 = do_push && ({1'b0, rel3} < push_bytes);

    // Dedicated reset-free 4-bank LUTRAM write (1-cycle 32-bit accept!)
    always_ff @(posedge clk) begin
        if (we0) mem0[addr0[ADDR_W-1:2]] <= in_b[rel0];
        if (we1) mem1[addr1[ADDR_W-1:2]] <= in_b[rel1];
        if (we2) mem2[addr2[ADDR_W-1:2]] <= in_b[rel2];
        if (we3) mem3[addr3[ADDR_W-1:2]] <= in_b[rel3];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr         <= '0;
            rd_ptr         <= '0;
            count          <= '0;
            burst_byte_cnt <= '0;
            burst32_pulse  <= 1'b0;
            dma_st         <= WDMA_IDLE;
            dma_req        <= 1'b0;
            dma_we         <= 1'b0;
            dma_addr       <= 25'd0;
            dma_wdata      <= 32'd0;
            burst_base     <= 25'd0;
            burst_word     <= 3'd0;
            pack_byte      <= 2'd0;
            word_buf       <= 32'd0;
            flush_pend     <= 1'b0;
        end else begin
            burst32_pulse <= 1'b0;

            if ((wgp_flush || flush_pend) && dma_st == WDMA_IDLE) begin
                wr_ptr         <= '0;
                rd_ptr         <= '0;
                count          <= '0;
                burst_byte_cnt <= '0;
                flush_pend     <= 1'b0;
            end else begin
                if (wgp_flush) begin
                    burst_byte_cnt <= '0;
                    flush_pend     <= 1'b1;
                end

                if (do_push) begin
                    logic [5:0] next_bbc;
                    wr_ptr <= wr_ptr + ADDR_W'(push_bytes);
                    if (!pi_fifo_en) begin
                        next_bbc = {1'b0, burst_byte_cnt} + {3'd0, push_bytes};
                        if (next_bbc >= 6'd32) begin
                            burst32_pulse  <= 1'b1;
                            burst_byte_cnt <= next_bbc[4:0];
                        end else begin
                            burst_byte_cnt <= next_bbc[4:0];
                        end
                    end
                end

                if (do_pop)
                    rd_ptr <= rd_ptr + ADDR_W'(1);

                count <= count + (ADDR_W+1)'(push_bytes) - (do_pop ? (ADDR_W+1)'(1) : '0);
            end

            // 32-Byte Burst DMA to MEM1 at PI_FIFO_WP
            case (dma_st)
                WDMA_IDLE: begin
                    dma_req <= 1'b0;
                    if (pi_fifo_en && !wgp_flush && !flush_pend && !cp_ring_full && (count >= (ADDR_W+1)'(32))) begin
                        burst_base <= {pi_fifo_wptr[24:5], 5'b00000};
                        burst_word <= 3'd0;
                        pack_byte  <= 2'd0;
                        word_buf   <= 32'd0;
                        dma_st     <= WDMA_PACK;
                    end
                end

                WDMA_PACK: begin
                    if (count != 0) begin
                        word_buf <= {word_buf[23:0], rd_byte};
                        if (pack_byte == 2'd3) begin
                            dma_req   <= 1'b1;
                            dma_we    <= 1'b1;
                            dma_addr  <= burst_base + {20'd0, burst_word, 2'b00};
                            dma_wdata <= {word_buf[23:0], rd_byte};
                            dma_st    <= WDMA_WAIT;
                        end else begin
                            pack_byte <= pack_byte + 2'd1;
                        end
                    end
                end

                WDMA_WAIT: begin
                    if (dma_ready) begin
                        dma_req <= 1'b0;
                        if (burst_word == 3'd7) begin
                            burst32_pulse <= 1'b1;
                            dma_st        <= WDMA_WAIT_WP;
                        end else begin
                            burst_word <= burst_word + 3'd1;
                            pack_byte  <= 2'd0;
                            dma_st     <= WDMA_PACK;
                        end
                    end
                end

                WDMA_WAIT_WP: begin
                    // 1-cycle settle so flipper_pi updates pi_fifo_wptr before next 32B burst
                    dma_st <= WDMA_IDLE;
                end

                default: dma_st <= WDMA_IDLE;
            endcase
        end
    end

endmodule
