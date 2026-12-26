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
    localparam int ADDR_W = $clog2(FIFO_DEPTH);

    // Reset-free 256 x 8-bit distributed LUTRAM (single write port, single read port)
    (* ram_style = "distributed" *) logic [7:0] mem [0:FIFO_DEPTH-1];

    logic [ADDR_W-1:0] wr_ptr, rd_ptr;
    logic [ADDR_W:0]   count;
    logic [4:0]        burst_byte_cnt;

    // 4-byte CPU write serializer (drains 1 byte/cycle into LUTRAM)
    logic [31:0] stg_shift;
    logic [2:0]  stg_rem;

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

    assign cpu_wr_ready  = (stg_rem == 3'd0) && (count <= (FIFO_DEPTH - 8));
    assign wgp_level     = (count > 255) ? 8'hFF : count[7:0];
    assign wgp_not_empty = (count != 0) || (stg_rem != 3'd0) || (dma_st != WDMA_IDLE);

    assign cp_valid = !pi_fifo_en && (count != 0);
    assign cp_byte  = mem[rd_ptr];

    wire do_push     = (stg_rem != 3'd0) && (count < FIFO_DEPTH);
    wire do_pop_cp   = cp_valid && cp_ready;
    wire do_pop_dma  = (dma_st == WDMA_PACK) && (count != 0);
    wire do_pop      = do_pop_cp || do_pop_dma;

    // Dedicated reset-free LUTRAM write
    always_ff @(posedge clk) begin
        if (do_push)
            mem[wr_ptr] <= stg_shift[31:24];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr         <= '0;
            rd_ptr         <= '0;
            count          <= '0;
            burst_byte_cnt <= '0;
            burst32_pulse  <= 1'b0;
            stg_shift      <= 32'd0;
            stg_rem        <= 3'd0;
            dma_st         <= WDMA_IDLE;
            dma_req        <= 1'b0;
            dma_we         <= 1'b0;
            dma_addr       <= 25'd0;
            dma_wdata      <= 32'd0;
            burst_base     <= 25'd0;
            burst_word     <= 3'd0;
            pack_byte      <= 2'd0;
            word_buf       <= 32'd0;
        end else begin
            burst32_pulse <= 1'b0;

            if (wgp_flush && dma_st == WDMA_IDLE) begin
                wr_ptr         <= '0;
                rd_ptr         <= '0;
                count          <= '0;
                burst_byte_cnt <= '0;
                stg_rem        <= 3'd0;
            end else begin
                if (wgp_flush)
                    burst_byte_cnt <= '0;

                // Accept new 1/2/4-byte CPU write into staging shift register
                if (cpu_wr_en && cpu_wr_ready) begin
                    case (cpu_wr_size)
                        3'd1: begin
                            stg_shift <= {cpu_wr_data[7:0], 24'd0};
                            stg_rem   <= 3'd1;
                        end
                        3'd2: begin
                            stg_shift <= {cpu_wr_data[15:0], 16'd0};
                            stg_rem   <= 3'd2;
                        end
                        default: begin
                            stg_shift <= cpu_wr_data;
                            stg_rem   <= 3'd4;
                        end
                    endcase
                end else if (do_push) begin
                    stg_shift <= {stg_shift[23:0], 8'd0};
                    stg_rem   <= stg_rem - 3'd1;
                end

                if (do_push) begin
                    wr_ptr <= wr_ptr + ADDR_W'(1);
                    if (!pi_fifo_en) begin
                        if (burst_byte_cnt == 5'd31) begin
                            burst32_pulse  <= 1'b1;
                            burst_byte_cnt <= 5'd0;
                        end else begin
                            burst_byte_cnt <= burst_byte_cnt + 5'd1;
                        end
                    end
                end

                if (do_pop)
                    rd_ptr <= rd_ptr + ADDR_W'(1);

                case ({do_push, do_pop})
                    2'b10: count <= count + (ADDR_W+1)'(1);
                    2'b01: count <= count - (ADDR_W+1)'(1);
                    default: ;
                endcase
            end

            // 32-Byte Burst DMA to MEM1 at PI_FIFO_WP
            case (dma_st)
                WDMA_IDLE: begin
                    dma_req <= 1'b0;
                    if (pi_fifo_en && !wgp_flush && (count >= (ADDR_W+1)'(32))) begin
                        burst_base <= {pi_fifo_wptr[24:5], 5'b00000};
                        burst_word <= 3'd0;
                        pack_byte  <= 2'd0;
                        word_buf   <= 32'd0;
                        dma_st     <= WDMA_PACK;
                    end
                end

                WDMA_PACK: begin
                    if (count != 0) begin
                        word_buf <= {word_buf[23:0], mem[rd_ptr]};
                        if (pack_byte == 2'd3) begin
                            dma_req   <= 1'b1;
                            dma_we    <= 1'b1;
                            dma_addr  <= burst_base + {20'd0, burst_word, 2'b00};
                            dma_wdata <= {word_buf[23:0], mem[rd_ptr]};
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
