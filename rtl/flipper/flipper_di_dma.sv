// flipper_di_dma.sv — 100% PL Flipper DVD Interface (0xCC00_6000)
//
// Commercial-grade DOL-001 DI controller supporting:
//   - 0x12 Inquiry: writes authentic 32-byte DVDDriveInfo struct directly to DIMAR in MEM1!
//   - 0xA8 Read Disc Data & 0xA8000040 Read Disk ID: signals host/sim block storage DMA bridge
//   - 0xAB Seek, 0xE0 Request Error, 0xE1 Audio Stream, 0xE2 Request Audio Status,
//     0xE3 Stop Motor, 0xE4 Audio Buffer Config -> clean TCINT completion!
`timescale 1ns / 1ps

module flipper_di_dma (
    input  logic        clk,
    input  logic        rst_n,

    // 32-bit MMIO Bus (0xCC00_6000..0xCC00_603F)
    input  logic        mmio_req,
    input  logic        mmio_we,
    input  logic [11:0] mmio_off,
    input  logic [31:0] mmio_wdata,
    output logic [31:0] mmio_rdata,

    // Interrupt to PI (PI_BIT_DI)
    output logic        di_irq,

    // 32-bit Big-Endian MEM1 DMA Master (used by 0x12 Inquiry DMA to DIMAR)
    output logic        dma_req,
    output logic        dma_we,
    output logic [24:0] dma_addr,
    output logic [31:0] dma_wdata,
    input  logic        dma_ready,

    // Host Block-Storage Bridge (dumb .iso sector copy on 0xA8 Read / Read Disk ID)
    output logic        host_read_req,
    output logic [31:0] host_disc_off_words, // Disc byte offset >> 2
    output logic [31:0] host_mem_addr,       // Target MEM1 physical address
    output logic [31:0] host_length,
    input  logic        host_read_done,

    // Cache Coherency Invalidation Handshake (L1I$, L1D$, L2$) on Host DI ISO DMA Completion
    output logic        cache_inval_req,
    output logic [24:0] cache_inval_addr,
    output logic [24:0] cache_inval_len,
    input  logic        cache_inval_done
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

    logic        inq_active;
    logic [2:0]  inq_word_idx; // 0..7 -> 32 bytes
    logic        is_read_id;
    logic        di_inval_wait;
    logic [31:0] di_inval_len_lat;

    assign di_irq = (disr[6] & disr[5]) | (disr[4] & disr[3]) | (disr[2] & disr[1]) | (dicvr[2] & dicvr[1]);

    assign host_disc_off_words = is_read_id ? 32'd0 : dicmdbuf[1];
    assign host_mem_addr       = dimar;
    assign host_length         = (dilength != 32'd0) ? dilength : (is_read_id ? 32'd32 : dicmdbuf[2]);

    // Authentic DOL-001 DVDDriveInfo (32 bytes = 8 big-endian 32-bit words):
    //   +0x00: rev_level=0x0002, dev_code=0x0002 -> 0x0002_0002
    //   +0x04: rel_date = 0x2001_0608 (June 8, 2001 retail DOL-001 drive)
    //   +0x08..+0x1F: pad = 0
    function automatic logic [31:0] inquiry_word(input logic [2:0] idx);
        case (idx)
            3'd0:    return 32'h0002_0002;
            3'd1:    return 32'h2001_0608;
            default: return 32'h0000_0000;
        endcase
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            disr          <= 32'd0;
            dicvr         <= 32'd0; // Cover closed (disc present)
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
            is_read_id    <= 1'b0;
            inq_active    <= 1'b0;
            inq_word_idx  <= 3'd0;
            dma_req          <= 1'b0;
            dma_we           <= 1'b0;
            dma_addr         <= 25'd0;
            dma_wdata        <= 32'd0;
            cache_inval_req  <= 1'b0;
            cache_inval_addr <= 25'd0;
            cache_inval_len  <= 25'd0;
            di_inval_wait    <= 1'b0;
            di_inval_len_lat <= 32'd0;
        end else begin
            cache_inval_req <= 1'b0;

            // Host ISO read DMA landed in DDR4 -> invalidate L1I$/L1D$/L2$ before asserting TCINT!
            if (host_read_req && host_read_done) begin
                host_read_req    <= 1'b0;
                is_read_id       <= 1'b0;
                cache_inval_req  <= 1'b1;
                cache_inval_addr <= dimar[24:0];
                cache_inval_len  <= host_length[24:0];
                di_inval_len_lat <= host_length;
                di_inval_wait    <= 1'b1;
            end else if (di_inval_wait && cache_inval_done) begin
                di_inval_wait <= 1'b0;
                dicr[0]       <= 1'b0;
                dimar         <= dimar + di_inval_len_lat;
                dilength      <= 32'd0;
                disr[4]       <= 1'b1; // TCINT
            end

            // Hardware Inquiry (0x12) 32-byte DMA into MEM1[DIMAR]
            if (inq_active) begin
                if (!dma_req) begin
                    dma_req   <= 1'b1;
                    dma_we    <= 1'b1;
                    dma_addr  <= dimar[24:0] + {20'd0, inq_word_idx, 2'b00};
                    dma_wdata <= inquiry_word(inq_word_idx);
                end else if (dma_ready) begin
                    dma_req <= 1'b0;
                    if (inq_word_idx == 3'd7) begin
                        inq_active <= 1'b0;
                        dicr[0]    <= 1'b0;
                        dilength   <= 32'd0;
                        dimar      <= dimar + 32'd32;
                        disr[4]    <= 1'b1; // TCINT
                    end else begin
                        inq_word_idx <= inq_word_idx + 3'd1;
                    end
                end
            end

            if (mmio_req && mmio_we) begin
                case (mmio_off[5:2])
                    4'h0: begin // 0x00 DISR
                        if (mmio_wdata[6]) disr[6] <= 1'b0;
                        if (mmio_wdata[4] && !(di_inval_wait && cache_inval_done) && !(inq_active && dma_req && dma_ready && inq_word_idx == 3'd7)) disr[4] <= 1'b0;
                        if (mmio_wdata[2]) disr[2] <= 1'b0;
                        disr[5] <= mmio_wdata[5];
                        disr[3] <= mmio_wdata[3];
                        disr[1] <= mmio_wdata[1];
                        if (mmio_wdata[0]) begin // BRK
                            host_read_req <= 1'b0;
                            di_inval_wait <= 1'b0;
                            inq_active    <= 1'b0;
                            dma_req       <= 1'b0;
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
                                8'h12: begin // Inquiry (DMA 32B DVDDriveInfo to DIMAR!)
                                    last_err <= 32'd0;
                                    diimmbuf <= 32'h0002_0002;
                                    if (mmio_wdata[1]) begin
                                        inq_active   <= 1'b1;
                                        inq_word_idx <= 3'd0;
                                    end else begin
                                        dicr[0]  <= 1'b0;
                                        dilength <= 32'd0;
                                        disr[4]  <= 1'b1;
                                    end
                                end
                                8'hA8: begin // Read Disc Data (0xA8000000) or Read Disk ID (0xA8000040)
                                    last_err <= 32'd0;
                                    if (dicmdbuf[0][7:0] != 8'h40 && dilength == 32'd0 && dicmdbuf[2] == 32'd0) begin
                                        dicr[0] <= 1'b0;
                                        disr[4] <= 1'b1; // 0-length read completes immediately
                                    end else begin
                                        is_read_id    <= (dicmdbuf[0][7:0] == 8'h40);
                                        host_read_req <= 1'b1;
                                    end
                                end
                                8'hE0: begin // Request Error
                                    diimmbuf <= last_err;
                                    dicr[0]  <= 1'b0;
                                    disr[4]  <= 1'b1;
                                end
                                8'hE2: begin // Request Audio Status
                                    diimmbuf <= 32'd0;
                                    dicr[0]  <= 1'b0;
                                    disr[4]  <= 1'b1;
                                    last_err <= 32'd0;
                                end
                                8'hAB, 8'hE1, 8'hE3, 8'hE4: begin // Seek, Audio Stream, Stop Motor, Audio Config
                                    dicr[0]  <= 1'b0;
                                    disr[4]  <= 1'b1;
                                    last_err <= 32'd0;
                                end
                                default: begin
                                    last_err <= 32'h0005_2000;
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
