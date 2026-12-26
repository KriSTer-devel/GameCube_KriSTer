// gekko_l2_cache.sv — 256 KB Write-Through Gekko L2 Cache in 8 x URAM288!
// Uses the exact remaining 8 of KV260's 64 UltraRAM blocks (56 EFB + 8 L2 = 64/64 URAM288!):
//   2 banks x 16,384 words (4 URAM288 cascade per bank) x 72 bits = 256 KB data + embedded tags!
//   Word format [71:0]:
//     [63:0]  = 8-byte aligned MEM1 line data (little-endian AXI byte order)
//     [70:64] = 7-bit physical tag PA[24:18] (covers full 24 MB MEM1!)
//     [71]    = Valid bit (cleared in 1 cycle on write-through / dcbi / DMA snoop via BWE[8]!)
`timescale 1ns / 1ps

module l2_uram_bank #(
    parameter int DEPTH = 16384 // 4 x 4096 = 4 URAM288 blocks
) (
    input  logic        clk,
    input  logic        en,
    input  logic [8:0]  we,
    input  logic [13:0] addr,
    input  logic [71:0] wdata,
    output logic [71:0] rdata
);
    (* ram_style = "ultra" *) logic [71:0] mem [0:DEPTH-1];
    logic [71:0] mem_pipe;
    integer b;
    always_ff @(posedge clk) begin
        if (en) begin
            for (b = 0; b < 9; b = b + 1) begin
                if (we[b])
                    mem[addr][b*8 +: 8] <= wdata[b*8 +: 8];
            end
            mem_pipe <= mem[addr];
        end
        rdata <= mem_pipe;
    end
endmodule

module gekko_l2_cache (
    input  logic        clk,
    input  logic        rst_n,

    // CPU Side
    input  logic        cpu_req,
    input  logic        cpu_we,
    input  logic        cpu_cached,   // 1 for 0x8000_0000 cached MEM1, 0 for 0xC000_0000 uncached
    input  logic [2:0]  cpu_size,     // 1, 2, or 4 bytes
    input  logic [24:0] cpu_addr,
    input  logic [31:0] cpu_wdata,
    output logic        cpu_ready,
    output logic [31:0] cpu_rdata,

    // Cache Maintenance / DMA Snoop Invalidation (invalidates 8-byte line at snoop_addr)
    input  logic        inval_en,
    input  logic [24:0] inval_addr,

    // Downstream Flipper MI CPU Port (plus 64-bit cache fill data)
    output logic        mi_req,
    output logic        mi_we,
    output logic [2:0]  mi_size,
    output logic [24:0] mi_addr,
    output logic [31:0] mi_wdata,
    input  logic        mi_ready,
    input  logic [31:0] mi_rdata,
    input  logic [63:0] mi_rdata64
);

    // 2 interleaved banks x 16,384 x 72-bit = 32,768 lines (256 KB) = 8 URAM288!
    logic        u_en;
    logic [8:0]  u_we;
    logic [14:0] u_idx;     // PA[17:3]
    logic [71:0] u_wdata;
    logic [71:0] b0_rdata, b1_rdata;
    logic        bank_d1, bank_d2;

    wire b0_en = u_en && !u_idx[14];
    wire b1_en = u_en &&  u_idx[14];

    l2_uram_bank #(.DEPTH(16384)) u_bank0 (
        .clk(clk), .en(b0_en), .we(b0_en ? u_we : 9'd0), .addr(u_idx[13:0]), .wdata(u_wdata), .rdata(b0_rdata)
    );
    l2_uram_bank #(.DEPTH(16384)) u_bank1 (
        .clk(clk), .en(b1_en), .we(b1_en ? u_we : 9'd0), .addr(u_idx[13:0]), .wdata(u_wdata), .rdata(b1_rdata)
    );

    always_ff @(posedge clk) begin
        bank_d1 <= u_idx[14];
        bank_d2 <= bank_d1;
    end

    wire [71:0] u_rdata = bank_d2 ? b1_rdata : b0_rdata;

    // Big-endian unpack from 64-bit little-endian byte-invariant line
    function automatic logic [31:0] unpack_be(
        input logic [2:0]  off,
        input logic [2:0]  sz,
        input logic [63:0] d
    );
        case (sz)
            3'd1: unpack_be = {24'd0, d[off*8 +: 8]};
            3'd2: unpack_be = {16'd0, d[off*8 +: 8], d[(off+3'd1)*8 +: 8]};
            default: unpack_be = {
                d[off*8 +: 8],
                d[(off+3'd1)*8 +: 8],
                d[(off+3'd2)*8 +: 8],
                d[(off+3'd3)*8 +: 8]
            };
        endcase
    endfunction

    // Does access cross 8-byte boundary (unaligned spanning two lines)? If so, bypass cleanly to MI!
    wire spans_line = ({1'b0, cpu_addr[2:0]} + {1'b0, cpu_size}) > 4'd8;

    typedef enum logic [2:0] {
        L2_IDLE,
        L2_RD_W1,
        L2_RD_W2,
        L2_RD_CHK,
        L2_MI_WAIT
    } l2_st_t;

    l2_st_t      st;
    logic [24:0] req_addr_r;
    logic [2:0]  req_size_r;
    logic        req_we_r;
    logic        req_fill_r;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st         <= L2_IDLE;
            u_en       <= 1'b0;
            u_we       <= 9'd0;
            u_idx      <= 15'd0;
            u_wdata    <= 72'd0;
            mi_req     <= 1'b0;
            mi_we      <= 1'b0;
            mi_size    <= 3'd4;
            mi_addr    <= 25'd0;
            mi_wdata   <= 32'd0;
            cpu_ready  <= 1'b0;
            cpu_rdata  <= 32'd0;
            req_addr_r <= 25'd0;
            req_size_r <= 3'd4;
            req_we_r   <= 1'b0;
            req_fill_r <= 1'b0;
        end else begin
            cpu_ready <= 1'b0;
            u_en      <= 1'b0;
            u_we      <= 9'd0;

            // Snoop / dcbi invalidation takes priority when idle
            if (inval_en && st == L2_IDLE) begin
                u_en    <= 1'b1;
                u_we    <= 9'b1_0000_0000; // Clear byte 8 (valid+tag = 0)
                u_idx   <= inval_addr[17:3];
                u_wdata <= 72'd0;
            end

            case (st)
                L2_IDLE: begin
                    if (cpu_req && !cpu_ready) begin
                        req_addr_r <= cpu_addr;
                        req_size_r <= cpu_size;
                        req_we_r   <= cpu_we;
                        if (cpu_we || !cpu_cached || spans_line) begin
                            // Write-through or uncached/unaligned: send to MI and invalidate affected L2 line!
                            if (cpu_we) begin
                                u_en    <= 1'b1;
                                u_we    <= 9'b1_0000_0000;
                                u_idx   <= cpu_addr[17:3];
                                u_wdata <= 72'd0;
                            end
                            req_fill_r <= 1'b0;
                            mi_req     <= 1'b1;
                            mi_we      <= cpu_we;
                            mi_size    <= cpu_size;
                            mi_addr    <= cpu_addr;
                            mi_wdata   <= cpu_wdata;
                            st         <= L2_MI_WAIT;
                        end else begin
                            // Cached read: probe 8-URAM288 L2 tag+data
                            u_en  <= 1'b1;
                            u_we  <= 9'd0;
                            u_idx <= cpu_addr[17:3];
                            st    <= L2_RD_W1;
                        end
                    end
                end

                L2_RD_W1: begin
                    // Cycle T+1: URAM latches mem_pipe at end of cycle
                    st <= L2_RD_W2;
                end

                L2_RD_W2: begin
                    // Cycle T+2: URAM latches rdata <= mem_pipe at end of cycle
                    st <= L2_RD_CHK;
                end

                L2_RD_CHK: begin
                    // u_rdata is now valid!
                    if (u_rdata[71] && (u_rdata[70:64] == req_addr_r[24:18])) begin
                        // L2 HIT!
                        cpu_rdata <= unpack_be(req_addr_r[2:0], req_size_r, u_rdata[63:0]);
                        cpu_ready <= 1'b1;
                        st        <= L2_IDLE;
                    end else begin
                        // L2 MISS: fetch from MI and refill L2!
                        req_fill_r <= 1'b1;
                        mi_req     <= 1'b1;
                        mi_we      <= 1'b0;
                        mi_size    <= req_size_r;
                        mi_addr    <= req_addr_r;
                        st         <= L2_MI_WAIT;
                    end
                end

                L2_MI_WAIT: begin
                    if (mi_ready) begin
                        mi_req    <= 1'b0;
                        cpu_rdata <= mi_rdata;
                        cpu_ready <= 1'b1;
                        if (req_fill_r) begin
                            u_en    <= 1'b1;
                            u_we    <= 9'b1_1111_1111;
                            u_idx   <= req_addr_r[17:3];
                            u_wdata <= {1'b1, req_addr_r[24:18], mi_rdata64};
                        end else if (req_we_r && spans_line) begin
                            // Also invalidate second spanned 8-byte line on unaligned cross-line write
                            u_en    <= 1'b1;
                            u_we    <= 9'b1_0000_0000;
                            u_idx   <= req_addr_r[17:3] + 15'd1;
                            u_wdata <= 72'd0;
                        end
                        st <= L2_IDLE;
                    end
                end

                default: st <= L2_IDLE;
            endcase
        end
    end

endmodule
