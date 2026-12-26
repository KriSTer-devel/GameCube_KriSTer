// gekko_wgp.sv — Gekko 128-Byte Write-Gather Pipe (WPAR @ 0xCC00_8000)
// Coalesces big-endian 8/16/32-bit CPU writes into a clean byte stream into GX CP,
// while tracking 32-byte burst completions for PI_FIFO_WPTR / CP_FIFO_WPTR updates.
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

    logic [7:0]         mem [0:FIFO_DEPTH-1];
    logic [ADDR_W-1:0]  wr_ptr;
    logic [ADDR_W-1:0]  rd_ptr;
    logic [ADDR_W:0]    count;
    logic [4:0]         burst_byte_cnt;

    assign cpu_wr_ready = (count <= (FIFO_DEPTH - 8));
    assign wgp_level    = (count > 255) ? 8'hFF : count[7:0];

    assign cp_valid = (count != 0);
    assign cp_byte  = mem[rd_ptr];

    wire do_pop  = cp_valid && cp_ready;
    wire do_push = cpu_wr_en && cpu_wr_ready;

    logic [2:0] push_bytes;
    always_comb begin
        case (cpu_wr_size)
            3'd1:    push_bytes = 3'd1;
            3'd2:    push_bytes = 3'd2;
            3'd4:    push_bytes = 3'd4;
            default: push_bytes = 3'd4;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr         <= '0;
            rd_ptr         <= '0;
            count          <= '0;
            burst_byte_cnt <= '0;
            burst32_pulse  <= 1'b0;
        end else if (wgp_flush) begin
            wr_ptr         <= '0;
            rd_ptr         <= '0;
            count          <= '0;
            burst_byte_cnt <= '0;
            burst32_pulse  <= 1'b0;
        end else begin
            burst32_pulse <= 1'b0;

            if (do_push) begin
                case (push_bytes)
                    3'd1: begin
                        mem[wr_ptr] <= cpu_wr_data[7:0];
                    end
                    3'd2: begin
                        mem[wr_ptr]              <= cpu_wr_data[15:8];
                        mem[wr_ptr + ADDR_W'(1)] <= cpu_wr_data[7:0];
                    end
                    default: begin
                        mem[wr_ptr]              <= cpu_wr_data[31:24];
                        mem[wr_ptr + ADDR_W'(1)] <= cpu_wr_data[23:16];
                        mem[wr_ptr + ADDR_W'(2)] <= cpu_wr_data[15:8];
                        mem[wr_ptr + ADDR_W'(3)] <= cpu_wr_data[7:0];
                    end
                endcase
                wr_ptr <= wr_ptr + ADDR_W'(push_bytes);

                if ({1'b0, burst_byte_cnt} + {3'b0, push_bytes} >= 6'd32) begin
                    burst32_pulse  <= 1'b1;
                    burst_byte_cnt <= burst_byte_cnt + {2'b0, push_bytes};
                end else begin
                    burst_byte_cnt <= burst_byte_cnt + {2'b0, push_bytes};
                end
            end

            if (do_pop) begin
                rd_ptr <= rd_ptr + ADDR_W'(1);
            end

            case ({do_push, do_pop})
                2'b10: count <= count + (ADDR_W+1)'(push_bytes);
                2'b01: count <= count - (ADDR_W+1)'(1);
                2'b11: count <= count + (ADDR_W+1)'(push_bytes) - (ADDR_W+1)'(1);
                default: ;
            endcase
        end
    end

endmodule
