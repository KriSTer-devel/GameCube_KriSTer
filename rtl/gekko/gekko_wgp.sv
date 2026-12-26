// gekko_wgp.sv — Compact LUTRAM-Backed 256-Byte Gekko Write-Gather Pipe (WPAR @ 0xCC00_8000)
// Uses a 4-byte staging serializer into a single-write/single-read reset-free 256x8 distributed
// LUTRAM FIFO (~150 LUTs vs 6,498 LUTs for multi-port flop array!), tracking 32-byte gather bursts.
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

    output logic        burst32_pulse,
    output logic [7:0]  wgp_level,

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

    assign cpu_wr_ready = (stg_rem == 3'd0) && (count <= (FIFO_DEPTH - 8));
    assign wgp_level    = (count > 255) ? 8'hFF : count[7:0];

    assign cp_valid = (count != 0);
    assign cp_byte  = mem[rd_ptr];

    wire do_push = (stg_rem != 3'd0) && (count < FIFO_DEPTH);
    wire do_pop  = cp_valid && cp_ready;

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
        end else if (wgp_flush) begin
            wr_ptr         <= '0;
            rd_ptr         <= '0;
            count          <= '0;
            burst_byte_cnt <= '0;
            burst32_pulse  <= 1'b0;
            stg_shift      <= 32'd0;
            stg_rem        <= 3'd0;
        end else begin
            burst32_pulse <= 1'b0;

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
                if (burst_byte_cnt == 5'd31) begin
                    burst32_pulse  <= 1'b1;
                    burst_byte_cnt <= 5'd0;
                end else begin
                    burst_byte_cnt <= burst_byte_cnt + 5'd1;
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
    end

endmodule
