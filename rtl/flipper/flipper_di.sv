// flipper_di.sv — Flipper DVD Interface (0xCC00_6000)
// Authentic DOL-001 DISR/DICVR/DICMDBUF0-2/DIMAR/DILENGTH/DICR/DIIMMBUF/DICFG
// Supports Inquiry (0x12), Seek (0xAB), Request Error (0xE0), Stop Motor (0xE3),
// and external DMA bridge handshake for PS/host SD/ISO block transfers (0xA8 Read).
`timescale 1ns / 1ps

module flipper_di (
    input  logic        clk,
    input  logic        rst_n,

    // 32-bit MMIO Bus (offset 0x000..0x03F)
    input  logic        mmio_req,
    input  logic        mmio_we,
    input  logic [11:0] mmio_off,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata,

    // Interrupt to PI (PI_INT_DI)
    output logic        di_irq,

    // Optional Host Block-Storage Bridge (for PS SD/ISO DMA reads)
    output logic        host_read_req,
    output logic [31:0] host_disc_off_words, // Disc byte offset >> 2
    output logic [31:0] host_mem_addr,       // Target MEM1 physical address
    output logic [31:0] host_length,
    input  logic        host_read_done
);

    logic [31:0] disr;
    logic [31:0] dicvr;
    logic [31:0] dicmdbuf [0:2];
    logic [31:0] dimar;
    logic [31:0] dilength;
    logic [31:0] dicr;
    logic [31:0] diimmbuf;
    logic [31:0] dicfg;
    logic [31:0] last_err;

    // DI IRQ = (BRKINT & BRKINTMSK) | (TCINT & TCINTMSK) | (DEINT & DEINTMSK) | (CVRINT & CVRINTMSK)
    assign di_irq = (disr[6] & disr[5]) | (disr[4] & disr[3]) | (disr[2] & disr[1]) | (dicvr[2] & dicvr[1]);

    assign host_disc_off_words = dicmdbuf[1];
    assign host_mem_addr       = dimar;
    assign host_length         = dilength;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            disr          <= 32'd0;
            dicvr         <= 32'd0; // Cover closed
            dicmdbuf[0]   <= 32'd0;
            dicmdbuf[1]   <= 32'd0;
            dicmdbuf[2]   <= 32'd0;
            dimar         <= 32'd0;
            dilength      <= 32'd0;
            dicr          <= 32'd0;
            diimmbuf      <= 32'd0;
            dicfg         <= 32'h0000_0001;
            last_err      <= 32'd0;
            host_read_req <= 1'b0;
        end else begin
            if (host_read_req && host_read_done) begin
                host_read_req <= 1'b0;
                dicr[0]       <= 1'b0; // TSTART done
                dilength      <= 32'd0;
                disr[4]       <= 1'b1; // TCINT
            end

            if (mmio_req && mmio_we) begin
                case (mmio_off[5:2])
                    4'h0: begin // 0x00 DISR
                        if (mmio_wdata[6]) disr[6] <= 1'b0; // W1C BRKINT
                        if (mmio_wdata[4]) disr[4] <= 1'b0; // W1C TCINT
                        if (mmio_wdata[2]) disr[2] <= 1'b0; // W1C DEINT
                        disr[5] <= mmio_wdata[5];
                        disr[3] <= mmio_wdata[3];
                        disr[1] <= mmio_wdata[1];
                        if (mmio_wdata[0]) begin // BRK
                            host_read_req <= 1'b0;
                            dicr[0]       <= 1'b0;
                            disr[6]       <= 1'b1;
                        end
                    end
                    4'h1: begin // 0x04 DICVR
                        if (mmio_wdata[2]) dicvr[2] <= 1'b0;
                        dicvr[1] <= mmio_wdata[1];
                    end
                    4'h2: dicmdbuf[0] <= mmio_wdata;
                    4'h3: dicmdbuf[1] <= mmio_wdata;
                    4'h4: dicmdbuf[2] <= mmio_wdata;
                    4'h5: dimar       <= mmio_wdata & 32'h03FF_FFE0;
                    4'h6: dilength    <= mmio_wdata & 32'h03FF_FFE0;
                    4'h7: begin // 0x1C DICR
                        dicr <= mmio_wdata & 32'h0000_0007;
                        if (mmio_wdata[0]) begin // TSTART
                            case (dicmdbuf[0][31:24])
                                8'h12: begin // Inquiry (returns DOL-001 drive rev 0x0002 / date 20010608)
                                    diimmbuf <= 32'h0002_0000;
                                    dicr[0]  <= 1'b0;
                                    dilength <= 32'd0;
                                    disr[4]  <= 1'b1; // TCINT
                                    last_err <= 32'd0;
                                end
                                8'hE0: begin // Request Error
                                    diimmbuf <= last_err;
                                    dicr[0]  <= 1'b0;
                                    disr[4]  <= 1'b1;
                                end
                                8'hAB, 8'hE3: begin // Seek / Stop Motor
                                    dicr[0]  <= 1'b0;
                                    disr[4]  <= 1'b1;
                                    last_err <= 32'd0;
                                end
                                8'hA8: begin // Read Disc DMA -> Signal host bridge
                                    host_read_req <= 1'b1;
                                    last_err      <= 32'd0;
                                end
                                default: begin
                                    last_err <= 32'h0005_2000; // Invalid command
                                    dicr[0]  <= 1'b0;
                                    disr[2]  <= 1'b1; // DEINT
                                end
                            endcase
                        end
                    end
                    4'h8: diimmbuf <= mmio_wdata;
                    4'h9: dicfg    <= mmio_wdata;
                    default: ;
                endcase
            end
        end
    end

    always_comb begin
        case (mmio_off[5:2])
            4'h0: mmio_rdata = disr;
            4'h1: mmio_rdata = dicvr;
            4'h2: mmio_rdata = dicmdbuf[0];
            4'h3: mmio_rdata = dicmdbuf[1];
            4'h4: mmio_rdata = dicmdbuf[2];
            4'h5: mmio_rdata = dimar;
            4'h6: mmio_rdata = dilength;
            4'h7: mmio_rdata = dicr;
            4'h8: mmio_rdata = diimmbuf;
            4'h9: mmio_rdata = dicfg;
            default: mmio_rdata = 32'd0;
        endcase
    end

endmodule
