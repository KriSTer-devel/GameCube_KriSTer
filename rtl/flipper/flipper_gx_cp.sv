// flipper_gx_cp.sv — 100% PL GameCube Flipper Command Processor (CP) + Pixel Engine (PE)
// Phase 20 / S5 Pipelined Geometry Front-End Upgrades:
//   - Fixed hold_state_cmd: decouples CP/XF from EFB/TEX; XF loads wait only on xf_busy,
//     BP writes flow through the State-Delta FIFO, primitives/CP loads never stall on EFB/TEX.
//   - 21-bit VCD bitmask priority encoder (ctz21): skips inactive attributes in 0 cycles (22->3 cyc)
//     and replaces 16-bit `prim_vidx % 3` divider with a 2-bit counter.
//   - 8 KB BRAM Indexed Vertex Attribute Cache (256 x 32B lines, 1024x64 = 2 RAMB36E2,
//     ARLEN=3 burst-filled, 1-cycle invalidation on GXC_INVAL_VTX / RPTR reset / frame boundary).
//   - CP<->XF 1-vertex overlap: fetches vertex N+1 while XF transforms vertex N.
//   - Depth-8 BRAM Triangle FIFO (64x268 = 4 RAMB36E2, 6 beats/tri) + 512-entry State-Delta Order
//     FIFO (512x33 = 1 RAMB18E2) between CP/XF and EFB/TEV/TEX, draining on PE_COPY / PE_FINISH /
//     PE_TOKEN / BP_TEX_INVAL / BP_LOADTLUT1 while preserving all Phase 18/19 ring/RPTR/J2D fixes!
`timescale 1ns / 1ps

// Dedicated reset-free 16-entry packed-vector Distributed LUTRAM for 5-plane S-H clipper
module gx_sh_poly_ram #(
    parameter int WIDTH = 665
) (
    input  logic             clk,
    input  logic             we,
    input  logic [3:0]       waddr,
    input  logic [WIDTH-1:0] wdata,
    input  logic [3:0]       raddr,
    output logic [WIDTH-1:0] rdata
);
    (* ram_style = "distributed" *) logic [WIDTH-1:0] mem [0:15];
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
    end
    assign rdata = mem[raddr];
endmodule

// Dedicated reset-free 256x24 Distributed LUTRAM for BP_MASK (0xFE) register shadow (reclaims 6,144 FFs!)
module gx_bp_shadow_ram (
    input  logic        clk,
    input  logic        we,
    input  logic [7:0]  waddr,
    input  logic [23:0] wdata,
    input  logic [7:0]  raddr,
    output logic [23:0] rdata
);
    (* ram_style = "distributed" *) logic [23:0] mem [0:255];
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
    end
    assign rdata = mem[raddr];
endmodule

// 8 KB Indexed Vertex Attribute Cache Data BRAM (1024 x 64-bit = 256 x 32B lines = 2 RAMB36E2)
module gx_vtx_cache_data_bram (
    input  logic        clk,
    input  logic        we,
    input  logic [9:0]  waddr,
    input  logic [63:0] wdata,
    input  logic [9:0]  raddr,
    output logic [63:0] rdata
);
    (* ram_style = "block" *) logic [63:0] mem [0:1023];
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule

// 4-Way x 64-Set x 14-bit Indexed Vertex Cache Tag Distributed RAM (~56 LUTs, 0 BRAM)
module gx_vtx_cache_tag4_ram (
    input  logic        clk,
    input  logic        we,
    input  logic [1:0]  wway,
    input  logic [5:0]  wset,
    input  logic [13:0] wdata,
    input  logic [5:0]  rset,
    output logic [13:0] rdata0,
    output logic [13:0] rdata1,
    output logic [13:0] rdata2,
    output logic [13:0] rdata3
);
    (* ram_style = "distributed" *) logic [13:0] tag0 [0:63];
    (* ram_style = "distributed" *) logic [13:0] tag1 [0:63];
    (* ram_style = "distributed" *) logic [13:0] tag2 [0:63];
    (* ram_style = "distributed" *) logic [13:0] tag3 [0:63];
    always_ff @(posedge clk) begin
        if (we) begin
            case (wway)
                2'd0: tag0[wset] <= wdata;
                2'd1: tag1[wset] <= wdata;
                2'd2: tag2[wset] <= wdata;
                2'd3: tag3[wset] <= wdata;
            endcase
        end
    end
    assign rdata0 = tag0[rset];
    assign rdata1 = tag1[rset];
    assign rdata2 = tag2[rset];
    assign rdata3 = tag3[rset];
endmodule

// Depth-8 BRAM Triangle FIFO (8 tris x 6 beats x 268 bits = 64 x 268 = 4 RAMB36E2)
module gx_tri_fifo_bram (
    input  logic         clk,
    input  logic         we,
    input  logic [5:0]   waddr,
    input  logic [267:0] wdata,
    input  logic [5:0]   raddr,
    output logic [267:0] rdata
);
    (* ram_style = "block" *) logic [267:0] mem [0:63];
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule

// 512-Entry State-Delta + Triangle Order Queue (512 x 33 bits = 1 RAMB18E2 = 0.5 RAMB36E2)
module gx_be_cmd_fifo_bram (
    input  logic        clk,
    input  logic        we,
    input  logic [8:0]  waddr,
    input  logic [32:0] wdata,
    input  logic [8:0]  raddr,
    output logic [32:0] rdata
);
    (* ram_style = "block" *) logic [32:0] mem [0:511];
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule

module flipper_gx_cp
    import gc_types_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,

    // CP MMIO (0xCC00_0000, 16-bit registers)
    input  logic        cp_mmio_req,
    input  logic        cp_mmio_we,
    input  logic [11:0] cp_mmio_off,
    input  logic [15:0] cp_mmio_wdata,
    output logic [15:0] cp_mmio_rdata,

    // PE MMIO (0xCC00_1000, 16-bit registers)
    input  logic        pe_mmio_req,
    input  logic        pe_mmio_we,
    input  logic [11:0] pe_mmio_off,
    input  logic [15:0] pe_mmio_wdata,
    output logic [15:0] pe_mmio_rdata,

    // Byte Stream Input from Gekko Write-Gather Pipe (0xCC00_8000)
    input  logic        fifo_valid,
    input  logic [7:0]  fifo_byte,
    output logic        fifo_ready,
    input  logic        wgp_burst32,

    // MEM1 Read Master (for Display Lists, Indexed Vertex Arrays, LOAD_INDX, Ring FIFO)
    output logic        mem_rd_req,
    output logic [24:0] mem_rd_addr,
    output logic        mem_rd_burst,       // 1 = 4-beat 64-bit (32B) ARLEN=3 burst
    input  logic        mem_rd_ready,
    input  logic [31:0] mem_rd_rdata,
    input  logic        mem_rd_burst_cap   = 1'b0,
    input  logic [63:0] mem_rd_rdata64     = 64'd0,
    input  logic        mem_rd_burst_valid = 1'b0,
    input  logic [1:0]  mem_rd_burst_idx   = 2'd0,
    input  logic        gx_wr_outstanding  = 1'b0,

    // XF Register / Matrix RAM Write Bus -> flipper_gx_xf
    output logic        xf_we,
    output logic [15:0] xf_addr,
    output logic [31:0] xf_wdata,

    // Vertex Stream CP -> XF and Transformed Vertex XF -> CP Primitive Assembler
    output logic        vtx_in_valid,
    input  logic        vtx_in_ready,
    output gx_vtx_in_t  vtx_in,
    input  logic        vtx_out_valid,
    output logic        vtx_out_ready,
    input  gx_vtx_out_t vtx_out,
    input  logic        xf_busy,
    input  logic        xf_vp_loaded,

    // 5-Plane Homogeneous Edge Clipping Port <-> flipper_gx_xf
    output logic        clip_req_valid,
    output logic [2:0]  clip_plane,
    output gx_vtx_out_t clip_v_in,
    output gx_vtx_out_t clip_v_out,
    input  logic        clip_resp_valid,
    input  gx_vtx_out_t clip_v_res,

    // BP Register Write Broadcast -> flipper_gx_xf, flipper_gx_tex, flipper_gx_tev, flipper_gx_efb
    output logic        bp_we,
    output logic [7:0]  bp_reg,
    output logic [23:0] bp_val,

    // Screen-Space Triangle Output -> flipper_gx_efb
    output logic        tri_valid,
    input  logic        tri_ready,
    output gx_tri_t     tri_out,

    // BP Rasterizer & EFB Copy Controls -> flipper_gx_efb
    output logic        bp_z_enable,
    output logic [2:0]  bp_z_func,
    output logic        bp_z_update,
    output logic        bp_color_update,
    output logic [1:0]  bp_cull_mode,
    output logic [9:0]  bp_scissor_x0,
    output logic [9:0]  bp_scissor_y0,
    output logic [9:0]  bp_scissor_x1,
    output logic [9:0]  bp_scissor_y1,

    output logic        copy_start,
    output logic        copy_to_xfb,
    output logic        copy_clear,
    output logic [9:0]  copy_src_x,
    output logic [9:0]  copy_src_y,
    output logic [9:0]  copy_w,
    output logic [9:0]  copy_h,
    output logic [24:0] copy_dst_addr,
    output logic [15:0] copy_stride,
    output logic [7:0]  clear_a,
    output logic [7:0]  clear_r,
    output logic [7:0]  clear_g,
    output logic [7:0]  clear_b,
    output logic [23:0] clear_z,
    input  logic        efb_busy,
    input  logic        tex_busy,

    // Interrupts & Linked-FIFO Backpressure -> Flipper PI / WGP
    output logic        cp_irq,
    output logic        pe_token_irq,
    output logic        pe_finish_irq,
    output logic        cp_ring_full,

    // Phase 16 Live Debug Telemetry
    output logic [4:0]  dbg_cp_pst,
    output logic        dbg_dl_active,
    output logic        dbg_tri_vreg,
    output logic [24:0] dbg_cp_rptr,
    output logic [24:0] dbg_cp_wptr,
    output logic [15:0] dbg_pe_finish_cnt,
    output logic [7:0]  dbg_cp_cr,
    output logic [3:0]  dbg_pe_icr,
    output logic [2:0]  dbg_pend_flags,
    output logic [31:0] dbg_gx_tri_cnt,
    output logic [31:0] dbg_gx_bp_cnt
);

    // -------------------------------------------------------------------------
    // CP & PE MMIO Registers
    // -------------------------------------------------------------------------
    logic [15:0] cp_cr;
    logic [15:0] cp_fifo_base_lo, cp_fifo_base_hi;
    logic [15:0] cp_fifo_end_lo,  cp_fifo_end_hi;
    logic [15:0] cp_fifo_hiwm_lo, cp_fifo_hiwm_hi;
    logic [15:0] cp_fifo_lowm_lo, cp_fifo_lowm_hi;
    logic [15:0] cp_fifo_dist_lo, cp_fifo_dist_hi;
    logic [15:0] cp_fifo_wptr_lo, cp_fifo_wptr_hi;
    logic [15:0] cp_fifo_rptr_lo, cp_fifo_rptr_hi;
    logic [15:0] cp_fifo_bp_lo,   cp_fifo_bp_hi;

    logic [15:0] pe_zconf, pe_aconf, pe_dalpha, pe_amode, pe_aconf2;
    logic [15:0] pe_icr;   // bit0=TOKEN_EN, bit1=FINISH_EN, bit2=TOKEN_ST, bit3=FINISH_ST
    logic [15:0] pe_token;

    assign pe_token_irq  = pe_icr[0] & pe_icr[2];
    assign pe_finish_irq = pe_icr[1] & pe_icr[3];
    assign cp_irq        = 1'b0;

    // -------------------------------------------------------------------------
    // Internal CP Register File (GXC_LOAD_CP = 0x08)
    // -------------------------------------------------------------------------
    logic [31:0] cp_matidx_a, cp_matidx_b;
    logic [31:0] vcd_lo, vcd_hi;
    logic [31:0] vat_a [0:7];
    logic [31:0] vat_b [0:7];
    logic [31:0] vat_c [0:7];
    logic [31:0] array_base   [0:15];
    logic [31:0] array_stride [0:15];
    logic        vcd_programmed;

    // -------------------------------------------------------------------------
    // Backend BP Control Registers (updated in strict FIFO order by be_st!)
    // -------------------------------------------------------------------------
    logic [23:0] r_genmode, r_scis_tl, r_scis_br, r_scis_off, r_zmode, r_blend;
    logic        r_scis_off_set;
    logic [23:0] r_copy_src, r_copy_size, r_copy_dst, r_copy_stride;
    logic [23:0] r_clear_ar, r_clear_gb, r_clear_z;

    // Frontend BP 0xFE (BPMEM_BP_MASK) shadow RAM (always up-to-date in frontend order!)
    logic [255:0] bp_shadow_valid;
    logic         fe_bp_shadow_we;
    logic [7:0]   fe_bp_shadow_waddr;
    logic [23:0]  fe_bp_shadow_wdata;
    logic [23:0]  bp_shadow_rdata;
    logic [23:0]  bp_mask;

    assign bp_z_enable     = r_zmode[0];
    assign bp_z_func       = r_zmode[3:1];
    assign bp_z_update     = r_zmode[4];
    assign bp_color_update = r_blend[3];
    assign bp_cull_mode    = r_genmode[15:14];

    // Registered scissor outputs (Phase 19 S4 critical path fix preserved!)
    wire               auto_scis_342 = !r_scis_off_set && ((r_scis_tl[22:12] >= 11'd342) || (r_scis_tl[10:0] >= 11'd342));
    wire signed [12:0] sc_off_x = auto_scis_342 ? 13'sd342 : {2'b00, r_scis_off[9:0],  1'b0};
    wire signed [12:0] sc_off_y = auto_scis_342 ? 13'sd342 : {2'b00, r_scis_off[19:10], 1'b0};
    wire signed [12:0] sc_x0_s  = {2'b00, r_scis_tl[22:12]} - sc_off_x;
    wire signed [12:0] sc_y0_s  = {2'b00, r_scis_tl[10:0]}  - sc_off_y;
    wire signed [12:0] sc_x1_s  = {2'b00, r_scis_br[22:12]} - sc_off_x;
    wire signed [12:0] sc_y1_s  = {2'b00, r_scis_br[10:0]}  - sc_off_y;
    wire [9:0] sc_x0_c = (sc_x0_s < 13'sd0) ? 10'd0 : (sc_x0_s > 13'sd639) ? 10'd639 : sc_x0_s[9:0];
    wire [9:0] sc_y0_c = (sc_y0_s < 13'sd0) ? 10'd0 : (sc_y0_s > 13'sd527) ? 10'd527 : sc_y0_s[9:0];
    wire [9:0] sc_x1_c = (sc_x1_s < 13'sd0) ? 10'd0 : (sc_x1_s > 13'sd639) ? 10'd639 : sc_x1_s[9:0];
    wire [9:0] sc_y1_c = (sc_y1_s < 13'sd0) ? 10'd0 : (sc_y1_s > 13'sd527) ? 10'd527 : sc_y1_s[9:0];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bp_scissor_x0 <= 10'd0;
            bp_scissor_y0 <= 10'd0;
            bp_scissor_x1 <= 10'd639;
            bp_scissor_y1 <= 10'd527;
        end else begin
            bp_scissor_x0 <= sc_x0_c;
            bp_scissor_y0 <= sc_y0_c;
            bp_scissor_x1 <= sc_x1_c;
            bp_scissor_y1 <= sc_y1_c;
        end
    end

    assign copy_src_x      = r_copy_src[9:0];
    assign copy_src_y      = r_copy_src[19:10];
    assign copy_w          = r_copy_size[9:0] + 10'd1;
    assign copy_h          = r_copy_size[19:10] + 10'd1;
    assign copy_dst_addr   = {r_copy_dst[19:0], 5'b00000};
    assign copy_stride     = {1'b0, r_copy_stride[9:0], 5'b00000};
    assign clear_a         = r_clear_ar[15:8];
    assign clear_r         = r_clear_ar[7:0];
    assign clear_g         = r_clear_gb[15:8];
    assign clear_b         = r_clear_gb[7:0];
    assign clear_z         = r_clear_z;

    // -------------------------------------------------------------------------
    // Helper Functions (Unsigned bit-scan & FP32/Color Unpacking — Vivado 2024.1 safe)
    // -------------------------------------------------------------------------
    function automatic logic [4:0] ctz21(input logic [20:0] m);
        logic [4:0] idx;
        integer b;
        begin
            idx = 5'd21;
            for (b = 20; b >= 0; b = b - 1)
                if (m[b]) idx = b[4:0];
            ctz21 = idx;
        end
    endfunction

    function automatic logic [31:0] fixed16_to_fp32(
        input logic [15:0] raw,
        input logic        is_signed,
        input logic [4:0]  shft
    );
        logic        neg;
        logic [15:0] mag;
        logic [3:0]  msb;
        logic signed [9:0] exp_s;
        logic [23:0] mant;
        integer b;
        begin
            neg = is_signed && raw[15];
            mag = neg ? (~raw + 16'd1) : raw;
            if (mag == 16'd0) begin
                fixed16_to_fp32 = 32'd0;
            end else begin
                msb = 4'd0;
                for (b = 0; b < 16; b = b + 1)
                    if (mag[b]) msb = b[3:0];
                exp_s = 10'sd127 + {6'd0, msb} - {5'd0, shft};
                mant  = ({8'd0, mag} << (5'd23 - {1'b0, msb}));
                if (exp_s <= 10'sd0)
                    fixed16_to_fp32 = {neg, 31'd0};
                else
                    fixed16_to_fp32 = {neg, exp_s[7:0], mant[22:0]};
            end
        end
    endfunction

    function automatic logic [31:0] decode_color_bytes(
        input logic [2:0]  cfmt,
        input logic [31:0] raw32
    );
        logic [15:0] h16;
        logic [23:0] c24;
        logic [7:0]  r, g, b, a;
        begin
            h16 = raw32[31:16];
            c24 = raw32[31:8];
            case (cfmt)
                3'd0: begin
                    r = {h16[15:11], h16[15:13]};
                    g = {h16[10:5],  h16[10:9]};
                    b = {h16[4:0],   h16[4:2]};
                    a = 8'hFF;
                end
                3'd1: begin r = raw32[31:24]; g = raw32[23:16]; b = raw32[15:8]; a = 8'hFF; end
                3'd2: begin r = raw32[31:24]; g = raw32[23:16]; b = raw32[15:8]; a = 8'hFF; end
                3'd3: begin
                    r = {h16[15:12], h16[15:12]};
                    g = {h16[11:8],  h16[11:8]};
                    b = {h16[7:4],   h16[7:4]};
                    a = {h16[3:0],   h16[3:0]};
                end
                3'd4: begin
                    r = {c24[23:18], c24[23:22]};
                    g = {c24[17:12], c24[17:16]};
                    b = {c24[11:6],  c24[11:10]};
                    a = {c24[5:0],   c24[5:4]};
                end
                default: begin r = raw32[31:24]; g = raw32[23:16]; b = raw32[15:8]; a = raw32[7:0]; end
            endcase
            decode_color_bytes = {r, g, b, a};
        end
    endfunction

    function automatic logic [3:0] comp_bytes(input logic [2:0] fmt);
        case (fmt)
            3'd0, 3'd1: comp_bytes = 4'd1;
            3'd2, 3'd3: comp_bytes = 4'd2;
            default:    comp_bytes = 4'd4;
        endcase
    endfunction

    function automatic logic [3:0] color_bytes(input logic [2:0] cfmt);
        case (cfmt)
            3'd0, 3'd3: color_bytes = 4'd2;
            3'd1, 3'd4: color_bytes = 4'd3;
            default:    color_bytes = 4'd4;
        endcase
    endfunction

    function automatic logic [4:0] dequant_shft(input logic byte_dequant, input logic [2:0] fmt, input logic [4:0] frac);
        dequant_shft = (byte_dequant || fmt[1]) ? frac : 5'd0;
    endfunction

    function automatic logic [31:0] unpack_comp(
        input logic [95:0] abuf,
        input logic [1:0]  cidx,
        input logic [2:0]  fmt,
        input logic [4:0]  shft
    );
        logic [7:0]  b8;
        logic [15:0] h16;
        logic [31:0] w32;
        begin
            case (fmt)
                3'd0: begin
                    b8 = (cidx == 2'd0) ? abuf[95:88] : (cidx == 2'd1) ? abuf[87:80] : abuf[79:72];
                    unpack_comp = fixed16_to_fp32({8'd0, b8}, 1'b0, shft);
                end
                3'd1: begin
                    b8 = (cidx == 2'd0) ? abuf[95:88] : (cidx == 2'd1) ? abuf[87:80] : abuf[79:72];
                    unpack_comp = fixed16_to_fp32({{8{b8[7]}}, b8}, 1'b1, shft);
                end
                3'd2: begin
                    h16 = (cidx == 2'd0) ? abuf[95:80] : (cidx == 2'd1) ? abuf[79:64] : abuf[63:48];
                    unpack_comp = fixed16_to_fp32(h16, 1'b0, shft);
                end
                3'd3: begin
                    h16 = (cidx == 2'd0) ? abuf[95:80] : (cidx == 2'd1) ? abuf[79:64] : abuf[63:48];
                    unpack_comp = fixed16_to_fp32(h16, 1'b1, shft);
                end
                default: begin
                    w32 = (cidx == 2'd0) ? abuf[95:64] : (cidx == 2'd1) ? abuf[63:32] : abuf[31:0];
                    unpack_comp = w32;
                end
            endcase
        end
    endfunction

    function automatic logic [535:0] pack_tri_vtx(input gx_vtx_out_t v);
        pack_tri_vtx = {v.x, v.y, v.z, v.inv_w,
                        v.r, v.g, v.b, v.a,
                        v.r1, v.g1, v.b1, v.a1,
                        v.u, v.v};
    endfunction

    // -------------------------------------------------------------------------
    // Unified Byte Stream Source (Display List DMA > CP Ring FIFO > Direct WGP FIFO)
    // -------------------------------------------------------------------------
    logic        dl_active;
    logic [24:0] dl_addr;
    logic [31:0] dl_rem;
    logic [7:0]  dl_buf [0:31];
    logic [4:0]  dl_rd_idx;
    logic [5:0]  dl_buf_cnt;

    wire [24:0] cp_rptr_full = {cp_fifo_rptr_hi[8:0], cp_fifo_rptr_lo};
    wire [24:0] cp_wptr_full = {cp_fifo_wptr_hi[8:0], cp_fifo_wptr_lo};
    wire [24:0] cp_base_full = {cp_fifo_base_hi[8:0], cp_fifo_base_lo};
    wire [24:0] cp_end_full  = {cp_fifo_end_hi[8:0],  cp_fifo_end_lo};
    wire        ring_has_data = cp_cr[0] && (cp_rptr_full != cp_wptr_full);
    wire        cp_rptr_wr    = cp_mmio_req && cp_mmio_we &&
                                (cp_mmio_off[7:0] == 8'h38 || cp_mmio_off[7:0] == 8'h3A);
    wire [24:0] cp_ring_size  = (cp_end_full >= cp_base_full) ? (cp_end_full - cp_base_full + 25'd32) : 25'd0;
    wire [24:0] cp_rw_dist    = (cp_wptr_full >= cp_rptr_full) ? (cp_wptr_full - cp_rptr_full)
                                                               : (cp_ring_size - (cp_rptr_full - cp_wptr_full));
    wire [24:0] cp_wptr_next  = (cp_wptr_full >= cp_end_full) ? cp_base_full : (cp_wptr_full + 25'd32);
    assign      cp_ring_full  = cp_cr[4] && cp_cr[0] && (cp_end_full != 25'd0) &&
                                (cp_wptr_next == {cp_rptr_full[24:5], 5'b00000});

    logic [7:0]  ring_buf [0:31];
    logic [4:0]  ring_rd_idx;
    logic [5:0]  ring_buf_cnt;
    logic        refill_is_burst;
    logic        ring_refill_abort;
    logic [15:0] pe_finish_cnt_r;
    logic [31:0] gx_tri_cnt_r, gx_bp_cnt_r;

    // -------------------------------------------------------------------------
    // Main Command Processor & Vertex Loader State Machine (36 states -> 6-bit encoding)
    logic [5:0] pst_r, pst_ret_r;
    localparam logic [5:0]
        S_OP              = 6'd0,
        S_CP_REG          = 6'd1,
        S_CP_VAL          = 6'd2,
        S_XF_HDR          = 6'd3,
        S_XF_DATA         = 6'd4,
        S_INDX_HDR        = 6'd5,
        S_INDX_RD         = 6'd6,
        S_DL_HDR          = 6'd7,
        S_BP_DATA         = 6'd8,
        S_BP_XF_SYNC      = 6'd9,
        S_WAIT_DRAIN      = 6'd10,
        S_PRIM_CNT        = 6'd11,
        S_LEG_VTX         = 6'd12,
        S_VTX_NEXT_ATTR   = 6'd13,
        S_VTX_READ_STREAM = 6'd14,
        S_VTX_VC_CHK      = 6'd15,
        S_VTX_VC_TAKE     = 6'd16,
        S_VTX_VC_FILL     = 6'd17,
        S_VTX_SEND_XF     = 6'd18,
        S_VTX_WAIT_XF     = 6'd19,
        S_TRI_PUSH        = 6'd20,
        S_CLIP_EVAL       = 6'd21,
        S_CLIP_INIT1      = 6'd22,
        S_CLIP_INIT2      = 6'd23,
        S_CLIP_LOAD_A     = 6'd24,
        S_CLIP_LOAD_B     = 6'd25,
        S_CLIP_EDGE       = 6'd26,
        S_CLIP_WAIT       = 6'd27,
        S_CLIP_EMIT_B     = 6'd28,
        S_CLIP_NEXT       = 6'd29,
        S_CLIP_FAN0       = 6'd30,
        S_CLIP_FAN1       = 6'd31,
        S_CLIP_FAN_EMIT   = 6'd32,
        S_TRI_EMIT        = 6'd33,
        S_DL_REFILL       = 6'd34,
        S_RING_REFILL     = 6'd35;

    // -------------------------------------------------------------------------
    // Depth-8 Triangle FIFO + 512-Entry State-Delta Order FIFO
    // -------------------------------------------------------------------------
    logic [9:0]  be_cmd_wr_ptr, be_cmd_rd_ptr;
    wire  [9:0]  be_cmd_cnt         = be_cmd_wr_ptr - be_cmd_rd_ptr;
    wire         be_cmd_empty       = (be_cmd_wr_ptr == be_cmd_rd_ptr);
    wire         be_cmd_almost_full = (be_cmd_cnt >= 10'd506);
    wire         be_cmd_full        = (be_cmd_cnt >= 10'd511);

    logic        be_cmd_we;
    logic [32:0] be_cmd_wdata;
    logic [8:0]  be_cmd_raddr;
    logic [32:0] be_cmd_rdata;

    gx_be_cmd_fifo_bram u_be_cmd_fifo (
        .clk   (clk),
        .we    (be_cmd_we),
        .waddr (be_cmd_wr_ptr[8:0]),
        .wdata (be_cmd_wdata),
        .raddr (be_cmd_raddr),
        .rdata (be_cmd_rdata)
    );

    logic [3:0]   tri_wr_ptr, tri_rd_ptr;
    wire  [3:0]   tri_fifo_cnt  = tri_wr_ptr - tri_rd_ptr;
    wire          tri_fifo_full = (tri_fifo_cnt == 4'd8);
    logic         tri_fifo_we;
    logic [5:0]   tri_fifo_waddr, tri_fifo_raddr;
    logic [267:0] tri_fifo_wdata, tri_fifo_rdata;

    gx_tri_fifo_bram u_tri_fifo (
        .clk   (clk),
        .we    (tri_fifo_we),
        .waddr (tri_fifo_waddr),
        .wdata (tri_fifo_wdata),
        .raddr (tri_fifo_raddr),
        .rdata (tri_fifo_rdata)
    );

    typedef enum logic [1:0] {
        BE_IDLE,
        BE_DEC,
        BE_TRI_RD
    } be_st_t;

    be_st_t        be_st;
    logic [2:0]    be_tri_beat;
    logic [1607:0] tri_reg_bits;
    logic          tri_vreg;

    wire           be_busy = be_cmd_we || !be_cmd_empty || (be_st != BE_IDLE) || tri_vreg;

    // Lookahead read addresses for Backend State-Delta + Triangle FIFOs
    wire           be_can_apply_bp = (be_st == BE_DEC) && !be_cmd_rdata[32] && !efb_busy && !tex_busy && !tri_vreg;
    wire  [9:0]    be_cmd_rd_next  = be_cmd_rd_ptr + 10'd1;
    always_comb begin
        if (be_can_apply_bp && (be_cmd_cnt > 10'd1))
            be_cmd_raddr = be_cmd_rd_next[8:0];
        else
            be_cmd_raddr = be_cmd_rd_ptr[8:0];

        if (be_st == BE_TRI_RD)
            tri_fifo_raddr = {tri_rd_ptr[2:0], be_tri_beat + 3'd1};
        else
            tri_fifo_raddr = {tri_rd_ptr[2:0], 3'd0};
    end

    // -------------------------------------------------------------------------
    // 8 KB 4-Way Set-Associative Indexed Vertex Attribute Cache (64 sets x 4 ways x 32B = 2 RAMB36E2)
    // Allows POS, NRM, CLR0, TEX0 at power-of-2 alignments to coexist with 0 conflict thrashing!
    // -------------------------------------------------------------------------
    logic [255:0] vc_valid;
    logic [1:0]   vc_rr [0:63];
    logic [24:0]  idx_fetch_addr;
    logic [5:0]   vc_fill_set;
    logic [1:0]   vc_fill_way;
    logic [13:0]  vc_fill_tag;
    logic [2:0]   vc_fill_wcnt;
    logic [31:0]  vc_fill_even_w;

    wire  [5:0]   vc_set_idx  = idx_fetch_addr[10:5];
    wire  [13:0]  vc_chk_tag  = idx_fetch_addr[24:11];
    wire  [1:0]   vc_word_off = idx_fetch_addr[4:3];
    logic [13:0]  vc_tag0, vc_tag1, vc_tag2, vc_tag3;
    logic [63:0]  vc_data_rdata;

    wire          vc_hit0     = vc_valid[{2'd0, vc_set_idx}] && (vc_tag0 == vc_chk_tag);
    wire          vc_hit1     = vc_valid[{2'd1, vc_set_idx}] && (vc_tag1 == vc_chk_tag);
    wire          vc_hit2     = vc_valid[{2'd2, vc_set_idx}] && (vc_tag2 == vc_chk_tag);
    wire          vc_hit3     = vc_valid[{2'd3, vc_set_idx}] && (vc_tag3 == vc_chk_tag);
    wire          vc_hit      = vc_hit0 || vc_hit1 || vc_hit2 || vc_hit3;
    wire  [1:0]   vc_hit_way  = vc_hit0 ? 2'd0 : vc_hit1 ? 2'd1 : vc_hit2 ? 2'd2 : 2'd3;
    wire  [1:0]   vc_vic_way  = !vc_valid[{2'd0, vc_set_idx}] ? 2'd0 :
                                !vc_valid[{2'd1, vc_set_idx}] ? 2'd1 :
                                !vc_valid[{2'd2, vc_set_idx}] ? 2'd2 :
                                !vc_valid[{2'd3, vc_set_idx}] ? 2'd3 : vc_rr[vc_set_idx];
    wire          vc_all_val  = vc_valid[{2'd0, vc_set_idx}] && vc_valid[{2'd1, vc_set_idx}] &&
                                vc_valid[{2'd2, vc_set_idx}] && vc_valid[{2'd3, vc_set_idx}];

    wire          vc_burst_we   = (pst_r == S_VTX_VC_FILL) && refill_is_burst && mem_rd_burst_valid;
    wire          vc_single_we  = (pst_r == S_VTX_VC_FILL) && !refill_is_burst && mem_rd_ready &&
                                  !(ring_refill_abort || cp_rptr_wr) && vc_fill_wcnt[0];
    wire          vc_data_we    = vc_burst_we || vc_single_we;
    wire  [9:0]   vc_data_waddr = vc_burst_we ? {vc_fill_way, vc_fill_set, mem_rd_burst_idx}
                                              : {vc_fill_way, vc_fill_set, vc_fill_wcnt[2:1]};
    wire  [9:0]   vc_data_raddr = {vc_hit_way, vc_set_idx, vc_word_off};
    wire  [63:0]  vc_burst_be64 = {mem_rd_rdata64[7:0],   mem_rd_rdata64[15:8],
                                   mem_rd_rdata64[23:16], mem_rd_rdata64[31:24],
                                   mem_rd_rdata64[39:32], mem_rd_rdata64[47:40],
                                   mem_rd_rdata64[55:48], mem_rd_rdata64[63:56]};
    wire  [63:0]  vc_data_wdata = vc_burst_we ? vc_burst_be64 : {vc_fill_even_w, mem_rd_rdata};

    wire          vc_tag_we     = (pst_r == S_VTX_VC_FILL) && mem_rd_ready && !(ring_refill_abort || cp_rptr_wr) &&
                                  (refill_is_burst || (vc_fill_wcnt == 3'd7));

    gx_vtx_cache_data_bram u_vcache_data (
        .clk   (clk),
        .we    (vc_data_we),
        .waddr (vc_data_waddr),
        .wdata (vc_data_wdata),
        .raddr (vc_data_raddr),
        .rdata (vc_data_rdata)
    );

    gx_vtx_cache_tag4_ram u_vcache_tag (
        .clk    (clk),
        .we     (vc_tag_we),
        .wway   (vc_fill_way),
        .wset   (vc_fill_set),
        .wdata  (vc_fill_tag),
        .rset   (vc_set_idx),
        .rdata0 (vc_tag0),
        .rdata1 (vc_tag1),
        .rdata2 (vc_tag2),
        .rdata3 (vc_tag3)
    );

    // -------------------------------------------------------------------------
    // Byte Stream Mux & Fixed hold_state_cmd (Decoupled CP/XF vs EFB/TEX!)
    // -------------------------------------------------------------------------
    logic        strm_valid;
    logic [7:0]  strm_byte;
    logic        strm_pop;
    logic        xf_inflight;

    always_comb begin
        if (dl_active) begin
            strm_valid = (dl_buf_cnt != 6'd0);
            strm_byte  = dl_buf[dl_rd_idx];
        end else if (ring_buf_cnt != 6'd0) begin
            strm_valid = cp_cr[0];
            strm_byte  = ring_buf[ring_rd_idx];
        end else if (ring_has_data) begin
            strm_valid = 1'b0;
            strm_byte  = 8'd0;
        end else begin
            strm_valid = fifo_valid;
            strm_byte  = fifo_byte;
        end
    end

    // S5 hold_state_cmd:
    //  - Primitives (strm_byte[7]), NOP, CALL_DL, INVAL_VTX, LOAD_CP NEVER stall on EFB/TEX!
    //  - LOAD_XF / LOAD_INDX stall ONLY on XF busy (never on EFB/TEX/TriFIFO)!
    //  - LOAD_BP stalls ONLY if State-Delta FIFO is almost full (barriers drain in S_WAIT_DRAIN)!
    wire is_xf_cmd = (strm_byte == GXC_LOAD_XF) ||
                     (strm_byte == GXC_LOAD_INDX_A) || (strm_byte == GXC_LOAD_INDX_B) ||
                     (strm_byte == GXC_LOAD_INDX_C) || (strm_byte == GXC_LOAD_INDX_D);
    wire hold_state_cmd = (pst_r == S_OP) && strm_valid &&
                          ((is_xf_cmd && (xf_busy || xf_inflight)) ||
                           ((strm_byte == GXC_LOAD_BP) && be_cmd_almost_full));

    wire parser_wants_byte =
        ((pst_r == S_OP) && !hold_state_cmd) || (pst_r == S_CP_REG) || (pst_r == S_CP_VAL) ||
        (pst_r == S_XF_HDR) || (pst_r == S_XF_DATA) || (pst_r == S_INDX_HDR) ||
        (pst_r == S_DL_HDR) || (pst_r == S_BP_DATA) || (pst_r == S_PRIM_CNT) ||
        (pst_r == S_LEG_VTX) || (pst_r == S_VTX_READ_STREAM);

    assign strm_pop   = parser_wants_byte && strm_valid;
    assign fifo_ready = strm_pop && !dl_active && (ring_buf_cnt == 6'd0) && !ring_has_data;

    // -------------------------------------------------------------------------
    // Parser, Vertex Loader, Priority Encoder, Clipper & Triangle Push Registers
    // -------------------------------------------------------------------------
    logic [7:0]  cur_cp_reg;
    logic [15:0] cur_xf_addr;
    logic [15:0] cur_xf_words;
    logic [1:0]  indx_arr_id;
    logic [24:0] indx_mem_addr;
    logic [4:0]  indx_words_rem;
    logic [31:0] accum32;
    logic [31:0] dl_addr_tmp;
    logic [3:0]  bcnt;

    // Pending drain / sideband actions
    logic        pend_copy, pend_copy_xfb, pend_copy_clr, copy_wait_busy;
    logic        pend_finish, pend_token, pend_token_int, pend_tex_wait;
    logic [15:0] pend_token_val;
    logic        pend_bp_imm;
    logic [7:0]  pend_bp_reg;
    logic [23:0] pend_bp_val;
    logic [15:0] pend_xf_addr;
    logic [31:0] pend_xf_wdata;

    // Primitive state
    logic [2:0]  prim_type;
    logic [2:0]  prim_vat;
    logic [15:0] prim_fetch_rem; // vertices remaining to send to XF
    logic [15:0] prim_vidx;      // received vertex index (0, 1, 2, ...)
    logic [1:0]  prim_tri_mod3;  // 0->1->2->0 counter replacing prim_vidx % 3
    logic [71:0] leg_vtx_buf;

    // Commercial VCD/VAT per-vertex attribute decoder with 21-bit priority encoder
    wire [20:0] vcd_active_mask = {
        (vcd_hi[15:14] != 2'd0),
        (vcd_hi[13:12] != 2'd0),
        (vcd_hi[11:10] != 2'd0),
        (vcd_hi[9:8]   != 2'd0),
        (vcd_hi[7:6]   != 2'd0),
        (vcd_hi[5:4]   != 2'd0),
        (vcd_hi[3:2]   != 2'd0),
        (vcd_hi[1:0]   != 2'd0),
        (vcd_lo[16:15] != 2'd0),
        (vcd_lo[14:13] != 2'd0),
        (vcd_lo[12:11] != 2'd0),
        (vcd_lo[10:9]  != 2'd0),
        vcd_lo[8], vcd_lo[7], vcd_lo[6], vcd_lo[5],
        vcd_lo[4], vcd_lo[3], vcd_lo[2], vcd_lo[1], vcd_lo[0]
    };

    logic [20:0] attr_rem_mask;
    wire  [4:0]  pe_attr_id = ctz21(attr_rem_mask);
    logic [4:0]  attr_id;       // 0..20
    logic [1:0]  attr_mode;     // 0=none, 1=direct, 2=idx8, 3=idx16
    logic [5:0]  attr_nbytes;
    logic [5:0]  attr_bcnt;
    logic [95:0] attr_buf;
    logic [5:0]  idx_bytes_rem;

    gx_vtx_in_t  cur_vin;

    // Primitive assembly vertex ring & clipper regs
    gx_vtx_out_t v_first, v_prev2, v_prev1;
    gx_vtx_out_t cl_a, cl_b, cl_c;
    gx_vtx_out_t q2_a, q2_b, q2_c;
    logic        q2_pend;
    logic [2:0]  tri_push_beat;
    logic        tri_push_from_fan;

    // Triangle push BRAM write mux (from cl_a, cl_b, cl_c -> 268-bit beat!)
    logic [535:0] tri_push_vtx_sel;
    always_comb begin
        case (tri_push_beat[2:1])
            2'd0:    tri_push_vtx_sel = pack_tri_vtx(cl_a);
            2'd1:    tri_push_vtx_sel = pack_tri_vtx(cl_b);
            default: tri_push_vtx_sel = pack_tri_vtx(cl_c);
        endcase
        tri_fifo_wdata = tri_push_beat[0] ? tri_push_vtx_sel[267:0] : tri_push_vtx_sel[535:268];
        tri_fifo_waddr = {tri_wr_ptr[2:0], tri_push_beat};
        tri_fifo_we    = (pst_r == S_TRI_PUSH) && !tri_fifo_full && !be_cmd_full && !cp_rptr_wr;
    end

    // Compact 5-Plane Sutherland-Hodgman Polygon Buffer (16x gx_vtx_out_t distributed RAM)
    localparam int SH_VTX_W = $bits(gx_vtx_out_t);
    logic        sh_bank;
    logic [3:0]  sh_in_cnt, sh_out_cnt, sh_idx;
    logic [2:0]  sh_plane;
    logic        sh_emit_b;

    function automatic logic [31:0] fp32_mul4_cp(input logic [31:0] a);
        if (a[30:23] == 8'd0)
            fp32_mul4_cp = 32'd0;
        else if (a[30:23] >= 8'd253)
            fp32_mul4_cp = {a[31], 8'hFE, 23'h7FFFFF};
        else
            fp32_mul4_cp = {a[31], a[30:23] + 8'd2, a[22:0]};
    endfunction

    function automatic logic vtx_in_plane(input gx_vtx_out_t v, input logic [2:0] plane);
        logic [31:0] w4;
        begin
            w4 = fp32_mul4_cp(v.cw);
            case (plane)
                3'd0: vtx_in_plane = v.clip_in;
                3'd1: vtx_in_plane = !v.cw[31] && (!v.cx[31] || (v.cx[30:0] <= w4[30:0]));
                3'd2: vtx_in_plane = !v.cw[31] && ( v.cx[31] || (v.cx[30:0] <= w4[30:0]));
                3'd3: vtx_in_plane = !v.cw[31] && (!v.cy[31] || (v.cy[30:0] <= w4[30:0]));
                3'd4: vtx_in_plane = !v.cw[31] && ( v.cy[31] || (v.cy[30:0] <= w4[30:0]));
                default: vtx_in_plane = v.clip_in;
            endcase
        end
    endfunction

    function automatic logic vtx_fast_in(input gx_vtx_out_t v);
        logic [31:0] w4;
        begin
            w4 = fp32_mul4_cp(v.cw);
            vtx_fast_in = v.clip_in && !v.cw[31] && (v.cx[30:0] <= w4[30:0]) && (v.cy[30:0] <= w4[30:0]);
        end
    endfunction

    wire [3:0]   sh_nxt_idx = (sh_idx + 4'd1 >= sh_in_cnt) ? 4'd0 : (sh_idx + 4'd1);
    wire         sh_in_a    = vtx_in_plane(cl_a, sh_plane);
    wire         sh_in_b    = vtx_in_plane(cl_b, sh_plane);
    logic        sh_we;
    logic [3:0]  sh_waddr, sh_raddr;
    gx_vtx_out_t sh_wdata, sh_rdata;

    always_comb begin
        sh_we    = 1'b0;
        sh_waddr = 4'd0;
        sh_wdata = cl_a;
        sh_raddr = 4'd0;
        case (pst_r)
            S_CLIP_EVAL:   begin sh_we = 1'b1; sh_waddr = 4'd0; sh_wdata = cl_a; end
            S_CLIP_INIT1:  begin sh_we = 1'b1; sh_waddr = 4'd1; sh_wdata = cl_b; end
            S_CLIP_INIT2:  begin sh_we = 1'b1; sh_waddr = 4'd2; sh_wdata = cl_c; end
            S_CLIP_LOAD_A: begin sh_raddr = {sh_bank, sh_idx[2:0]}; end
            S_CLIP_LOAD_B: begin sh_raddr = {sh_bank, sh_nxt_idx[2:0]}; end
            S_CLIP_EDGE: begin
                if (sh_in_a && sh_in_b && (sh_out_cnt < 4'd8)) begin
                    sh_we    = 1'b1;
                    sh_waddr = {~sh_bank, sh_out_cnt[2:0]};
                    sh_wdata = cl_b;
                end
            end
            S_CLIP_WAIT: begin
                if (clip_resp_valid && (sh_out_cnt < 4'd8)) begin
                    sh_we    = 1'b1;
                    sh_waddr = {~sh_bank, sh_out_cnt[2:0]};
                    sh_wdata = clip_v_res;
                end
            end
            S_CLIP_EMIT_B: begin
                if (sh_out_cnt < 4'd8) begin
                    sh_we    = 1'b1;
                    sh_waddr = {~sh_bank, sh_out_cnt[2:0]};
                    sh_wdata = cl_b;
                end
            end
            S_CLIP_FAN0:     begin sh_raddr = {sh_bank, 3'd0}; end
            S_CLIP_FAN1:     begin sh_raddr = {sh_bank, 3'd1}; end
            S_CLIP_FAN_EMIT: begin sh_raddr = {sh_bank, sh_idx[2:0]}; end
            default: ;
        endcase
    end

    logic [SH_VTX_W-1:0] sh_wdata_bits, sh_rdata_bits;
    assign sh_wdata_bits = sh_wdata;
    assign sh_rdata      = gx_vtx_out_t'(sh_rdata_bits);
    gx_sh_poly_ram #(.WIDTH(SH_VTX_W)) u_sh_poly (
        .clk(clk), .we(sh_we), .waddr(sh_waddr), .wdata(sh_wdata_bits),
        .raddr(sh_raddr), .rdata(sh_rdata_bits)
    );

    gx_bp_shadow_ram u_bp_shadow (
        .clk   (clk),
        .we    (fe_bp_shadow_we),
        .waddr (fe_bp_shadow_waddr),
        .wdata (fe_bp_shadow_wdata),
        .raddr (accum32[23:16]),
        .rdata (bp_shadow_rdata)
    );

    assign tri_valid         = tri_vreg;
    assign tri_out           = gx_tri_t'(tri_reg_bits);
    assign dbg_cp_pst        = pst_r[4:0];
    assign dbg_dl_active     = dl_active;
    assign dbg_tri_vreg      = tri_vreg || !be_cmd_empty;
    assign dbg_cp_rptr       = cp_rptr_full;
    assign dbg_cp_wptr       = cp_wptr_full;
    assign dbg_pe_finish_cnt = pe_finish_cnt_r;
    assign dbg_cp_cr         = cp_cr[7:0];
    assign dbg_pe_icr        = pe_icr[3:0];
    assign dbg_pend_flags    = {pend_finish, pend_copy, pend_token};
    assign dbg_gx_tri_cnt    = gx_tri_cnt_r;
    assign dbg_gx_bp_cnt     = gx_bp_cnt_r;

    // CP Status Register: idle only when frontend, XF, backend FIFO, EFB, TEX, and MI writes are all idle!
    wire cp_is_idle = (pst_r == S_OP) && !dl_active && !ring_has_data && (ring_buf_cnt == 6'd0) &&
                      !fifo_valid && !xf_busy && !xf_inflight && !efb_busy && !be_busy && !gx_wr_outstanding;
    wire [15:0] cp_sr = {11'd0, 1'b0, cp_is_idle, cp_is_idle, 1'b0, 1'b0};

    // CP/PE MMIO Reads
    always_comb begin
        cp_mmio_rdata = 16'd0;
        if (cp_mmio_req) begin
            case (cp_mmio_off[7:0])
                8'h00: cp_mmio_rdata = cp_sr;
                8'h02: cp_mmio_rdata = cp_cr;
                8'h20: cp_mmio_rdata = cp_fifo_base_lo;
                8'h22: cp_mmio_rdata = cp_fifo_base_hi;
                8'h24: cp_mmio_rdata = cp_fifo_end_lo;
                8'h26: cp_mmio_rdata = cp_fifo_end_hi;
                8'h28: cp_mmio_rdata = cp_fifo_hiwm_lo;
                8'h2A: cp_mmio_rdata = cp_fifo_hiwm_hi;
                8'h2C: cp_mmio_rdata = cp_fifo_lowm_lo;
                8'h2E: cp_mmio_rdata = cp_fifo_lowm_hi;
                8'h30: cp_mmio_rdata = cp_rw_dist[15:0];
                8'h32: cp_mmio_rdata = {7'd0, cp_rw_dist[24:16]};
                8'h34: cp_mmio_rdata = cp_fifo_wptr_lo;
                8'h36: cp_mmio_rdata = cp_fifo_wptr_hi;
                8'h38: cp_mmio_rdata = cp_fifo_rptr_lo;
                8'h3A: cp_mmio_rdata = cp_fifo_rptr_hi;
                8'h3C: cp_mmio_rdata = cp_fifo_bp_lo;
                8'h3E: cp_mmio_rdata = cp_fifo_bp_hi;
                default: cp_mmio_rdata = 16'd0;
            endcase
        end

        pe_mmio_rdata = 16'd0;
        if (pe_mmio_req) begin
            case (pe_mmio_off[7:0])
                8'h00: pe_mmio_rdata = pe_zconf;
                8'h02: pe_mmio_rdata = pe_aconf;
                8'h04: pe_mmio_rdata = pe_dalpha;
                8'h06: pe_mmio_rdata = pe_amode;
                8'h08: pe_mmio_rdata = pe_aconf2;
                8'h0A: pe_mmio_rdata = {14'd0, pe_icr[1:0]};
                8'h0E: pe_mmio_rdata = pe_token;
                default: pe_mmio_rdata = 16'd0;
            endcase
        end
    end

    // Attribute descriptor decode (uses pe_attr_id in S_VTX_NEXT_ATTR, attr_id in S_VTX_READ_STREAM!)
    wire [31:0] cur_va = vat_a[prim_vat];
    wire [31:0] cur_vb = vat_b[prim_vat];
    wire [31:0] cur_vc = vat_c[prim_vat];
    wire [4:0]  dec_attr_sel = (pst_r == S_VTX_NEXT_ATTR) ? pe_attr_id : attr_id;

    logic [1:0] next_amode;
    logic [5:0] next_abytes;
    logic [3:0] next_arr_idx;

    always_comb begin
        next_amode   = 2'd0;
        next_abytes  = 6'd0;
        next_arr_idx = 4'd0;
        case (dec_attr_sel)
            5'd0:  begin next_amode = {1'b0, vcd_lo[0]}; next_abytes = 6'd1; end
            5'd1:  begin next_amode = {1'b0, vcd_lo[1]}; next_abytes = 6'd1; end
            5'd2:  begin next_amode = {1'b0, vcd_lo[2]}; next_abytes = 6'd1; end
            5'd3:  begin next_amode = {1'b0, vcd_lo[3]}; next_abytes = 6'd1; end
            5'd4:  begin next_amode = {1'b0, vcd_lo[4]}; next_abytes = 6'd1; end
            5'd5:  begin next_amode = {1'b0, vcd_lo[5]}; next_abytes = 6'd1; end
            5'd6:  begin next_amode = {1'b0, vcd_lo[6]}; next_abytes = 6'd1; end
            5'd7:  begin next_amode = {1'b0, vcd_lo[7]}; next_abytes = 6'd1; end
            5'd8:  begin next_amode = {1'b0, vcd_lo[8]}; next_abytes = 6'd1; end
            5'd9:  begin
                next_amode   = vcd_lo[10:9];
                next_abytes  = (cur_va[0] ? 6'd3 : 6'd2) * {2'd0, comp_bytes(cur_va[3:1])};
                next_arr_idx = 4'd0;
            end
            5'd10: begin
                next_amode   = vcd_lo[12:11];
                next_abytes  = (cur_va[9] ? 6'd9 : 6'd3) * {2'd0, comp_bytes(cur_va[12:10])};
                next_arr_idx = 4'd1;
            end
            5'd11: begin
                next_amode   = vcd_lo[14:13];
                next_abytes  = {2'd0, color_bytes(cur_va[16:14])};
                next_arr_idx = 4'd2;
            end
            5'd12: begin
                next_amode   = vcd_lo[16:15];
                next_abytes  = {2'd0, color_bytes(cur_va[20:18])};
                next_arr_idx = 4'd3;
            end
            5'd13: begin
                next_amode   = vcd_hi[1:0];
                next_abytes  = (cur_va[21] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_va[24:22])};
                next_arr_idx = 4'd4;
            end
            5'd14: begin
                next_amode   = vcd_hi[3:2];
                next_abytes  = (cur_vb[0] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_vb[3:1])};
                next_arr_idx = 4'd5;
            end
            5'd15: begin
                next_amode   = vcd_hi[5:4];
                next_abytes  = (cur_vb[9] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_vb[12:10])};
                next_arr_idx = 4'd6;
            end
            5'd16: begin
                next_amode   = vcd_hi[7:6];
                next_abytes  = (cur_vb[18] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_vb[21:19])};
                next_arr_idx = 4'd7;
            end
            5'd17: begin
                next_amode   = vcd_hi[9:8];
                next_abytes  = (cur_vb[27] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_vb[30:28])};
                next_arr_idx = 4'd8;
            end
            5'd18: begin
                next_amode   = vcd_hi[11:10];
                next_abytes  = (cur_vc[5] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_vc[8:6])};
                next_arr_idx = 4'd9;
            end
            5'd19: begin
                next_amode   = vcd_hi[13:12];
                next_abytes  = (cur_vc[14] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_vc[17:15])};
                next_arr_idx = 4'd10;
            end
            5'd20: begin
                next_amode   = vcd_hi[15:14];
                next_abytes  = (cur_vc[23] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_vc[26:24])};
                next_arr_idx = 4'd11;
            end
            default: ;
        endcase
    end

    // Shared DSP48E2 for indexed array address calculation (idx * stride)
    logic [15:0] arr_mul_idx;
    logic [15:0] arr_mul_stride;
    (* use_dsp = "yes" *) wire [31:0] arr_mul_prod = 32'(arr_mul_idx) * 32'(arr_mul_stride);

    always_comb begin
        if (pst_r == S_INDX_HDR) begin
            arr_mul_idx    = accum32[23:8];
            arr_mul_stride = array_stride[{2'b11, indx_arr_id}][15:0];
        end else begin
            logic [95:0] raw_peek;
            raw_peek = (attr_bcnt < 6'd12) ? {attr_buf[87:0], strm_byte} : attr_buf;
            if (attr_id == 5'd10 && cur_va[9] && cur_va[31])
                arr_mul_idx = (attr_mode == 2'd2) ? {8'd0, raw_peek[23:16]} : raw_peek[47:32];
            else
                arr_mul_idx = (attr_mode == 2'd2) ? {8'd0, raw_peek[7:0]} : raw_peek[15:0];
            arr_mul_stride = array_stride[next_arr_idx][15:0];
        end
    end

    logic [31:0] dec_c0;
    logic [7:0]  bp_id_w;
    logic [23:0] bp_val_w;
    logic [4:0]  n_shft;
    logic [24:0] next_rptr;
    logic [95:0] abuf_aligned;
    logic [63:0] shifted64;
    integer k;

    // Reset-free 32-byte prefetch line storage for Display List & CP Ring FIFO
    always_ff @(posedge clk) begin
        if (pst_r == S_DL_REFILL) begin
            if (refill_is_burst && mem_rd_burst_valid) begin
                dl_buf[{mem_rd_burst_idx, 3'd0}] <= mem_rd_rdata64[7:0];
                dl_buf[{mem_rd_burst_idx, 3'd1}] <= mem_rd_rdata64[15:8];
                dl_buf[{mem_rd_burst_idx, 3'd2}] <= mem_rd_rdata64[23:16];
                dl_buf[{mem_rd_burst_idx, 3'd3}] <= mem_rd_rdata64[31:24];
                dl_buf[{mem_rd_burst_idx, 3'd4}] <= mem_rd_rdata64[39:32];
                dl_buf[{mem_rd_burst_idx, 3'd5}] <= mem_rd_rdata64[47:40];
                dl_buf[{mem_rd_burst_idx, 3'd6}] <= mem_rd_rdata64[55:48];
                dl_buf[{mem_rd_burst_idx, 3'd7}] <= mem_rd_rdata64[63:56];
            end else if (!refill_is_burst && mem_rd_ready) begin
                dl_buf[0] <= mem_rd_rdata[31:24];
                dl_buf[1] <= mem_rd_rdata[23:16];
                dl_buf[2] <= mem_rd_rdata[15:8];
                dl_buf[3] <= mem_rd_rdata[7:0];
            end
        end
        if (pst_r == S_RING_REFILL) begin
            if (refill_is_burst && mem_rd_burst_valid) begin
                ring_buf[{mem_rd_burst_idx, 3'd0}] <= mem_rd_rdata64[7:0];
                ring_buf[{mem_rd_burst_idx, 3'd1}] <= mem_rd_rdata64[15:8];
                ring_buf[{mem_rd_burst_idx, 3'd2}] <= mem_rd_rdata64[23:16];
                ring_buf[{mem_rd_burst_idx, 3'd3}] <= mem_rd_rdata64[31:24];
                ring_buf[{mem_rd_burst_idx, 3'd4}] <= mem_rd_rdata64[39:32];
                ring_buf[{mem_rd_burst_idx, 3'd5}] <= mem_rd_rdata64[47:40];
                ring_buf[{mem_rd_burst_idx, 3'd6}] <= mem_rd_rdata64[55:48];
                ring_buf[{mem_rd_burst_idx, 3'd7}] <= mem_rd_rdata64[63:56];
            end else if (!refill_is_burst && mem_rd_ready) begin
                ring_buf[0] <= mem_rd_rdata[31:24];
                ring_buf[1] <= mem_rd_rdata[23:16];
                ring_buf[2] <= mem_rd_rdata[15:8];
                ring_buf[3] <= mem_rd_rdata[7:0];
            end
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cp_cr           <= 16'h0011;
            cp_fifo_base_lo <= 16'd0; cp_fifo_base_hi <= 16'd0;
            cp_fifo_end_lo  <= 16'd0; cp_fifo_end_hi  <= 16'd0;
            cp_fifo_hiwm_lo <= 16'd0; cp_fifo_hiwm_hi <= 16'd0;
            cp_fifo_lowm_lo <= 16'd0; cp_fifo_lowm_hi <= 16'd0;
            cp_fifo_dist_lo <= 16'd0; cp_fifo_dist_hi <= 16'd0;
            cp_fifo_wptr_lo <= 16'd0; cp_fifo_wptr_hi <= 16'd0;
            cp_fifo_rptr_lo <= 16'd0; cp_fifo_rptr_hi <= 16'd0;
            cp_fifo_bp_lo   <= 16'd0; cp_fifo_bp_hi   <= 16'd0;

            pe_zconf <= 16'd0; pe_aconf <= 16'd0; pe_dalpha <= 16'd0;
            pe_amode <= 16'd0; pe_aconf2 <= 16'd0; pe_icr <= 16'd0; pe_token <= 16'd0;

            cp_matidx_a    <= 32'h3CF3_CF00;
            cp_matidx_b    <= 32'h00F3_CF3C;
            vcd_lo         <= 32'd0;
            vcd_hi         <= 32'd0;
            vcd_programmed <= 1'b0;
            for (k = 0; k < 8; k = k + 1) begin
                vat_a[k] <= 32'd0; vat_b[k] <= 32'd0; vat_c[k] <= 32'd0;
            end
            for (k = 0; k < 16; k = k + 1) begin
                array_base[k] <= 32'd0; array_stride[k] <= 32'd0;
            end

            r_genmode      <= 24'd0;
            r_scis_tl      <= 24'd0;
            r_scis_br      <= {2'd0, 10'd639, 2'd0, 10'd479};
            r_scis_off     <= 24'd0;
            r_scis_off_set <= 1'b0;
            r_zmode        <= 24'h00_0017;
            r_blend        <= 24'h00_0018;
            r_copy_src     <= 24'd0;
            r_copy_size    <= {4'd0, 10'd479, 10'd639};
            r_copy_dst     <= 24'd0;
            r_copy_stride  <= 24'd40;
            r_clear_ar     <= 24'h00_FF00;
            r_clear_gb     <= 24'h00_0000;
            r_clear_z      <= 24'hFF_FFFF;
            bp_shadow_valid <= 256'd0;
            fe_bp_shadow_we <= 1'b0; fe_bp_shadow_waddr <= 8'd0; fe_bp_shadow_wdata <= 24'd0;
            bp_mask         <= 24'hFF_FFFF;

            copy_start   <= 1'b0; copy_to_xfb <= 1'b0; copy_clear <= 1'b0;
            xf_we        <= 1'b0; xf_addr     <= 16'd0; xf_wdata  <= 32'd0;
            bp_we        <= 1'b0; bp_reg      <= 8'd0;  bp_val    <= 24'd0;
            vtx_in_valid <= 1'b0; vtx_in      <= '0;    vtx_out_ready <= 1'b0;
            clip_req_valid <= 1'b0; clip_plane <= 3'd0; clip_v_in <= '0; clip_v_out <= '0;
            mem_rd_req   <= 1'b0; mem_rd_addr <= 25'd0; mem_rd_burst <= 1'b0;

            dl_active    <= 1'b0; dl_addr <= 25'd0; dl_rem <= 32'd0; dl_rd_idx <= 5'd0; dl_buf_cnt <= 6'd0;
            ring_rd_idx  <= 5'd0; ring_buf_cnt <= 6'd0; refill_is_burst <= 1'b0; ring_refill_abort <= 1'b0;
            pe_finish_cnt_r <= 16'd0; gx_tri_cnt_r <= 32'd0; gx_bp_cnt_r <= 32'd0;

            pst_r <= S_OP; pst_ret_r <= S_OP;
            cur_cp_reg <= 8'd0; cur_xf_addr <= 16'd0; cur_xf_words <= 16'd0;
            indx_arr_id <= 2'd0; indx_mem_addr <= 25'd0; indx_words_rem <= 5'd0;
            accum32 <= 32'd0; dl_addr_tmp <= 32'd0; bcnt <= 4'd0;
            pend_copy <= 1'b0; pend_copy_xfb <= 1'b0; pend_copy_clr <= 1'b0; copy_wait_busy <= 1'b0;
            pend_finish <= 1'b0; pend_token <= 1'b0; pend_token_int <= 1'b0; pend_tex_wait <= 1'b0;
            pend_token_val <= 16'd0;
            pend_bp_imm <= 1'b0; pend_bp_reg <= 8'd0; pend_bp_val <= 24'd0;
            pend_xf_addr <= 16'd0; pend_xf_wdata <= 32'd0;

            prim_type <= 3'd0; prim_vat <= 3'd0; prim_fetch_rem <= 16'd0;
            prim_vidx <= 16'd0; prim_tri_mod3 <= 2'd0;
            leg_vtx_buf <= 72'd0;
            attr_rem_mask <= 21'd0; attr_id <= 5'd0; attr_mode <= 2'd0;
            attr_nbytes <= 6'd0; attr_bcnt <= 6'd0; attr_buf <= 96'd0;
            idx_fetch_addr <= 25'd0; idx_bytes_rem <= 6'd0;
            vc_valid <= 256'd0; vc_fill_set <= 6'd0; vc_fill_way <= 2'd0; vc_fill_tag <= 14'd0;
            vc_fill_wcnt <= 3'd0; vc_fill_even_w <= 32'd0;
            for (k = 0; k < 64; k = k + 1) vc_rr[k] <= 2'd0;
            cur_vin <= '0;
            xf_inflight <= 1'b0;
            v_first <= '0; v_prev2 <= '0; v_prev1 <= '0;
            cl_a <= '0; cl_b <= '0; cl_c <= '0;
            q2_a <= '0; q2_b <= '0; q2_c <= '0; q2_pend <= 1'b0;
            tri_push_beat <= 3'd0; tri_push_from_fan <= 1'b0;
            sh_bank <= 1'b0; sh_in_cnt <= 4'd0; sh_out_cnt <= 4'd0; sh_idx <= 4'd0;
            sh_plane <= 3'd0; sh_emit_b <= 1'b0;

            be_cmd_wr_ptr <= 10'd0; be_cmd_rd_ptr <= 10'd0;
            be_cmd_we     <= 1'b0;  be_cmd_wdata  <= 33'd0;
            tri_wr_ptr    <= 4'd0;  tri_rd_ptr    <= 4'd0;
            be_st         <= BE_IDLE;
            be_tri_beat   <= 3'd0;
            tri_reg_bits  <= 1608'd0;
            tri_vreg      <= 1'b0;
        end else begin
            copy_start      <= 1'b0;
            xf_we           <= 1'b0;
            bp_we           <= 1'b0;
            fe_bp_shadow_we <= 1'b0;
            be_cmd_we       <= 1'b0;
            if (be_cmd_we)
                be_cmd_wr_ptr <= be_cmd_wr_ptr + 10'd1;
            vtx_in_valid    <= 1'b0;
            vtx_out_ready   <= 1'b0;
            clip_req_valid  <= 1'b0;

            // Phase 19 orphan drain: drain any abandoned XF output ONLY when !xf_inflight
            // (e.g., after CP_FIFO_RPTR reset mid-primitive!) so xf_busy never deadlocks!
            if (!xf_inflight && vtx_out_valid && !vtx_out_ready)
                vtx_out_ready <= 1'b1;

            if (tri_vreg && tri_ready) begin
                tri_vreg     <= 1'b0;
                gx_tri_cnt_r <= gx_tri_cnt_r + 32'd1;
            end

            // =================================================================
            // Independent Backend Drain FSM (State-Delta + Depth-8 Tri FIFO -> EFB/TEV/TEX)
            // =================================================================
            case (be_st)
                BE_IDLE: begin
                    if (!be_cmd_empty)
                        be_st <= BE_DEC;
                end

                BE_DEC: begin
                    if (be_cmd_rdata[32]) begin
                        // Triangle marker: prefetch into tri_reg_bits as soon as !tri_vreg
                        // (even while EFB is still rasterizing the PREVIOUS triangle!)
                        if (!tri_vreg) begin
                            be_cmd_rd_ptr <= be_cmd_rd_ptr + 10'd1;
                            be_tri_beat   <= 3'd0;
                            be_st         <= BE_TRI_RD;
                        end
                    end else begin
                        // BP State-Delta: wait for prior triangle in EFB/TEX to complete,
                        // then burst all consecutive BP writes at 1 cycle/reg!
                        if (!efb_busy && !tex_busy && !tri_vreg) begin
                            logic [7:0]  b_reg;
                            logic [23:0] b_val;
                            b_reg = be_cmd_rdata[31:24];
                            b_val = be_cmd_rdata[23:0];
                            // Never re-pulse 0x59 on bp_we (XF already received 0x59 in frontend!)
                            if (b_reg != 8'h59) begin
                                bp_we  <= 1'b1;
                                bp_reg <= b_reg;
                                bp_val <= b_val;
                            end
                            case (b_reg)
                                BP_GENMODE:     r_genmode     <= b_val;
                                BP_SCISSOR_TL:  r_scis_tl     <= b_val;
                                BP_SCISSOR_BR:  r_scis_br     <= b_val;
                                8'h59:          begin r_scis_off <= b_val; r_scis_off_set <= 1'b1; end
                                BP_ZMODE:       r_zmode       <= b_val;
                                BP_BLEND:       r_blend       <= b_val;
                                BP_COPY_SRC:    r_copy_src    <= b_val;
                                BP_COPY_SIZE:   r_copy_size   <= b_val;
                                BP_COPY_DST:    r_copy_dst    <= b_val;
                                BP_COPY_STRIDE: r_copy_stride <= b_val;
                                BP_CLEAR_AR:    r_clear_ar    <= b_val;
                                BP_CLEAR_GB:    r_clear_gb    <= b_val;
                                BP_CLEAR_Z:     r_clear_z     <= b_val;
                                default: ;
                            endcase
                            be_cmd_rd_ptr <= be_cmd_rd_ptr + 10'd1;
                            if (be_cmd_cnt <= 10'd1)
                                be_st <= BE_IDLE;
                        end
                    end
                end

                BE_TRI_RD: begin
                    case (be_tri_beat)
                        3'd0: tri_reg_bits[1607:1340] <= tri_fifo_rdata;
                        3'd1: tri_reg_bits[1339:1072] <= tri_fifo_rdata;
                        3'd2: tri_reg_bits[1071:804]  <= tri_fifo_rdata;
                        3'd3: tri_reg_bits[803:536]   <= tri_fifo_rdata;
                        3'd4: tri_reg_bits[535:268]   <= tri_fifo_rdata;
                        default: tri_reg_bits[267:0]  <= tri_fifo_rdata;
                    endcase
                    if (be_tri_beat == 3'd5) begin
                        tri_vreg   <= 1'b1;
                        tri_rd_ptr <= tri_rd_ptr + 4'd1;
                        be_st      <= BE_IDLE;
                    end else begin
                        be_tri_beat <= be_tri_beat + 3'd1;
                    end
                end

                default: be_st <= BE_IDLE;
            endcase

            // Advance DL / Ring byte buffer whenever popped
            if (strm_pop) begin
                if (dl_active) begin
                    dl_rd_idx  <= dl_rd_idx + 5'd1;
                    dl_buf_cnt <= dl_buf_cnt - 6'd1;
                    if (dl_rem <= 32'd1) begin
                        dl_active  <= 1'b0;
                        dl_rem     <= 32'd0;
                        dl_buf_cnt <= 6'd0;
                    end else begin
                        dl_rem <= dl_rem - 32'd1;
                    end
                end else if (ring_buf_cnt != 6'd0) begin
                    ring_rd_idx  <= ring_rd_idx + 5'd1;
                    ring_buf_cnt <= ring_buf_cnt - 6'd1;
                end
            end

            // Linked Mode (CP_CR[4]=GP_LINK_EN): advance CP_FIFO_WP by 32B on each WGP MEM1 burst
            if (cp_cr[4] && wgp_burst32 && (cp_end_full != 25'd0)) begin
                if (cp_wptr_full >= cp_end_full) begin
                    cp_fifo_wptr_lo <= cp_fifo_base_lo;
                    cp_fifo_wptr_hi <= cp_fifo_base_hi;
                end else begin
                    logic [24:0] next_wptr;
                    next_wptr = cp_wptr_full + 25'd32;
                    cp_fifo_wptr_lo <= next_wptr[15:0];
                    cp_fifo_wptr_hi <= {7'd0, next_wptr[24:16]};
                end
            end

            // MMIO Writes (CP + PE)
            if (cp_mmio_req && cp_mmio_we) begin
                case (cp_mmio_off[7:0])
                    8'h02: cp_cr           <= cp_mmio_wdata;
                    8'h20: cp_fifo_base_lo <= cp_mmio_wdata & 16'hFFE0;
                    8'h22: cp_fifo_base_hi <= cp_mmio_wdata & 16'h01FF;
                    8'h24: cp_fifo_end_lo  <= cp_mmio_wdata & 16'hFFE0;
                    8'h26: cp_fifo_end_hi  <= cp_mmio_wdata & 16'h01FF;
                    8'h28: cp_fifo_hiwm_lo <= cp_mmio_wdata & 16'hFFE0;
                    8'h2A: cp_fifo_hiwm_hi <= cp_mmio_wdata & 16'h01FF;
                    8'h2C: cp_fifo_lowm_lo <= cp_mmio_wdata & 16'hFFE0;
                    8'h2E: cp_fifo_lowm_hi <= cp_mmio_wdata & 16'h01FF;
                    8'h30: cp_fifo_dist_lo <= cp_mmio_wdata & 16'hFFE0;
                    8'h32: cp_fifo_dist_hi <= cp_mmio_wdata & 16'h01FF;
                    8'h34: cp_fifo_wptr_lo <= cp_mmio_wdata & 16'hFFE0;
                    8'h36: cp_fifo_wptr_hi <= cp_mmio_wdata & 16'h01FF;
                    8'h38, 8'h3A: begin
                        if (cp_mmio_off[7:0] == 8'h38)
                            cp_fifo_rptr_lo <= cp_mmio_wdata & 16'hFFE0;
                        else
                            cp_fifo_rptr_hi <= cp_mmio_wdata & 16'h01FF;
                        // Phase 18/19: Explicit CP_FIFO_RPTR write resets frontend cleanly to S_OP
                        ring_buf_cnt   <= 6'd0;
                        ring_rd_idx    <= 5'd0;
                        dl_active      <= 1'b0;
                        dl_rem         <= 32'd0;
                        dl_buf_cnt     <= 6'd0;
                        dl_rd_idx      <= 5'd0;
                        q2_pend        <= 1'b0;
                        bcnt           <= 4'd0;
                        prim_fetch_rem <= 16'd0;
                        xf_inflight    <= 1'b0;
                        bp_mask        <= 24'hFF_FFFF;
                        vc_valid       <= 256'd0;
                        if (pst_r == S_RING_REFILL || pst_r == S_DL_REFILL ||
                            pst_r == S_INDX_RD     || pst_r == S_VTX_VC_FILL)
                            ring_refill_abort <= 1'b1;
                        else
                            pst_r <= S_OP;
                    end
                    8'h3C: cp_fifo_bp_lo   <= cp_mmio_wdata & 16'hFFE0;
                    8'h3E: cp_fifo_bp_hi   <= cp_mmio_wdata & 16'h01FF;
                    default: ;
                endcase
            end

            if (pe_mmio_req && pe_mmio_we) begin
                case (pe_mmio_off[7:0])
                    8'h00: pe_zconf  <= pe_mmio_wdata;
                    8'h02: pe_aconf  <= pe_mmio_wdata;
                    8'h04: pe_dalpha <= pe_mmio_wdata;
                    8'h06: pe_amode  <= pe_mmio_wdata;
                    8'h08: pe_aconf2 <= pe_mmio_wdata;
                    8'h0A: begin
                        pe_icr[0] <= pe_mmio_wdata[0];
                        pe_icr[1] <= pe_mmio_wdata[1];
                        if (pe_mmio_wdata[2]) pe_icr[2] <= 1'b0;
                        if (pe_mmio_wdata[3]) pe_icr[3] <= 1'b0;
                    end
                    default: ;
                endcase
            end

            // =================================================================
            // Frontend Parser, Vertex Loader, Cache & Primitive Assembly FSM
            // =================================================================
            if (cp_rptr_wr) begin
                // Let CP_FIFO_RPTR write take priority cleanly without starting a new refill
            end else if (parser_wants_byte && dl_active && (dl_buf_cnt == 6'd0) && (dl_rem != 32'd0)) begin
                logic use_dl_burst;
                use_dl_burst = mem_rd_burst_cap && (dl_addr[4:0] == 5'd0) && (dl_rem >= 32'd32);
                mem_rd_req      <= 1'b1;
                mem_rd_addr     <= dl_addr;
                mem_rd_burst    <= use_dl_burst;
                refill_is_burst <= use_dl_burst;
                pst_ret_r       <= pst_r;
                pst_r           <= S_DL_REFILL;
            end else if (parser_wants_byte && !dl_active && (ring_buf_cnt == 6'd0) && ring_has_data) begin
                logic use_ring_burst;
                use_ring_burst = mem_rd_burst_cap && (cp_rptr_full[4:0] == 5'd0) && (cp_rw_dist >= 25'd32);
                mem_rd_req      <= 1'b1;
                mem_rd_addr     <= cp_rptr_full;
                mem_rd_burst    <= use_ring_burst;
                refill_is_burst <= use_ring_burst;
                pst_ret_r       <= pst_r;
                pst_r           <= S_RING_REFILL;
            end else begin
                case (pst_r)
                    S_DL_REFILL: begin
                        if (mem_rd_ready) begin
                            mem_rd_req   <= 1'b0;
                            mem_rd_burst <= 1'b0;
                            if (ring_refill_abort || cp_rptr_wr) begin
                                ring_refill_abort <= 1'b0;
                                pst_r             <= S_OP;
                            end else begin
                                dl_rd_idx  <= 5'd0;
                                dl_buf_cnt <= refill_is_burst ? 6'd32 : 6'd4;
                                dl_addr    <= dl_addr + (refill_is_burst ? 25'd32 : 25'd4);
                                pst_r      <= pst_ret_r;
                            end
                        end
                    end

                    S_RING_REFILL: begin
                        if (mem_rd_ready) begin
                            mem_rd_req   <= 1'b0;
                            mem_rd_burst <= 1'b0;
                            if (ring_refill_abort || cp_rptr_wr) begin
                                ring_refill_abort <= 1'b0;
                                pst_r             <= S_OP;
                            end else begin
                                ring_rd_idx  <= 5'd0;
                                ring_buf_cnt <= refill_is_burst ? 6'd32 : 6'd4;
                                next_rptr    = cp_rptr_full + (refill_is_burst ? 25'd32 : 25'd4);
                                if (next_rptr >= (cp_end_full + 25'd32)) next_rptr = cp_base_full;
                                cp_fifo_rptr_lo <= next_rptr[15:0];
                                cp_fifo_rptr_hi <= {7'd0, next_rptr[24:16]};
                                pst_r           <= pst_ret_r;
                            end
                        end
                    end

                    S_OP: begin
                        if (strm_valid && !hold_state_cmd) begin
                            if (strm_byte == GXC_NOP) begin
                                pst_r <= S_OP;
                            end else if (strm_byte == GXC_INVAL_VTX) begin
                                vc_valid <= 256'd0;
                                pst_r    <= S_OP;
                            end else if (strm_byte == GXC_LOAD_CP) begin
                                pst_r <= S_CP_REG;
                            end else if (strm_byte == GXC_LOAD_XF) begin
                                bcnt <= 4'd0; accum32 <= 32'd0;
                                pst_r <= S_XF_HDR;
                            end else if (strm_byte == GXC_LOAD_INDX_A || strm_byte == GXC_LOAD_INDX_B ||
                                         strm_byte == GXC_LOAD_INDX_C || strm_byte == GXC_LOAD_INDX_D) begin
                                indx_arr_id <= strm_byte[4:3];
                                bcnt <= 4'd0; accum32 <= 32'd0;
                                pst_r <= S_INDX_HDR;
                            end else if (strm_byte == GXC_CALL_DL) begin
                                bcnt <= 4'd0; accum32 <= 32'd0;
                                pst_r <= S_DL_HDR;
                            end else if (strm_byte == GXC_LOAD_BP) begin
                                bcnt <= 4'd0; accum32 <= 32'd0;
                                pst_r <= S_BP_DATA;
                            end else if (strm_byte[7]) begin
                                prim_type <= strm_byte[5:3];
                                prim_vat  <= strm_byte[2:0];
                                bcnt      <= 4'd0;
                                accum32   <= 32'd0;
                                pst_r     <= S_PRIM_CNT;
                            end
                        end
                    end

                    // ---- LOAD_CP (0x08) ----
                    S_CP_REG: begin
                        if (strm_valid) begin
                            cur_cp_reg <= strm_byte;
                            bcnt       <= 4'd0;
                            accum32    <= 32'd0;
                            pst_r      <= S_CP_VAL;
                        end
                    end

                    S_CP_VAL: begin
                        if (strm_valid) begin
                            accum32 <= {accum32[23:0], strm_byte};
                            if (bcnt == 4'd3) begin
                                logic [31:0] v32;
                                v32 = {accum32[23:0], strm_byte};
                                if (cur_cp_reg == 8'h30)      cp_matidx_a <= v32;
                                else if (cur_cp_reg == 8'h40) cp_matidx_b <= v32;
                                else if (cur_cp_reg == 8'h50) begin vcd_lo <= v32; vcd_programmed <= 1'b1; end
                                else if (cur_cp_reg == 8'h60) begin vcd_hi <= v32; vcd_programmed <= 1'b1; end
                                else if (cur_cp_reg >= 8'h70 && cur_cp_reg <= 8'h77) begin vat_a[cur_cp_reg[2:0]] <= v32; vcd_programmed <= 1'b1; end
                                else if (cur_cp_reg >= 8'h80 && cur_cp_reg <= 8'h87) vat_b[cur_cp_reg[2:0]] <= v32;
                                else if (cur_cp_reg >= 8'h90 && cur_cp_reg <= 8'h97) vat_c[cur_cp_reg[2:0]] <= v32;
                                else if (cur_cp_reg >= 8'hA0 && cur_cp_reg <= 8'hAF) array_base[cur_cp_reg[3:0]]   <= v32;
                                else if (cur_cp_reg >= 8'hB0 && cur_cp_reg <= 8'hBF) array_stride[cur_cp_reg[3:0]] <= v32;
                                pst_r <= S_OP;
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    // ---- LOAD_XF (0x10) ----
                    S_XF_HDR: begin
                        if (strm_valid) begin
                            accum32 <= {accum32[23:0], strm_byte};
                            if (bcnt == 4'd3) begin
                                cur_xf_words <= {12'd0, accum32[11:8]} + 16'd1;
                                cur_xf_addr  <= {accum32[7:0], strm_byte};
                                bcnt         <= 4'd0;
                                accum32      <= 32'd0;
                                pst_r        <= S_XF_DATA;
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    S_XF_DATA: begin
                        if (strm_valid) begin
                            accum32 <= {accum32[23:0], strm_byte};
                            if (bcnt == 4'd3) begin
                                xf_we       <= 1'b1;
                                xf_addr     <= cur_xf_addr;
                                xf_wdata    <= {accum32[23:0], strm_byte};
                                if (cur_xf_addr == 16'h1018) cp_matidx_a <= {accum32[23:0], strm_byte};
                                if (cur_xf_addr == 16'h1019) cp_matidx_b <= {accum32[23:0], strm_byte};
                                cur_xf_addr <= cur_xf_addr + 16'd1;
                                bcnt        <= 4'd0;
                                if (cur_xf_words <= 16'd1)
                                    pst_r <= S_OP;
                                else
                                    cur_xf_words <= cur_xf_words - 16'd1;
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    // ---- LOAD_INDX_A..D (0x20..0x38) ----
                    S_INDX_HDR: begin
                        if (strm_valid) begin
                            accum32 <= {accum32[23:0], strm_byte};
                            if (bcnt == 4'd3) begin
                                logic [15:0] i_dst;
                                logic [24:0] i_addr;
                                i_dst  = {accum32[7:0], strm_byte};
                                i_addr = array_base[{2'b11, indx_arr_id}][24:0] + arr_mul_prod[24:0];
                                indx_words_rem <= {1'b0, i_dst[15:12]} + 5'd1;
                                cur_xf_addr    <= {4'd0, i_dst[11:0]};
                                indx_mem_addr  <= i_addr;
                                mem_rd_req     <= 1'b1;
                                mem_rd_burst   <= 1'b0;
                                mem_rd_addr    <= i_addr;
                                pst_r          <= S_INDX_RD;
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    S_INDX_RD: begin
                        if (mem_rd_ready) begin
                            if (ring_refill_abort || cp_rptr_wr) begin
                                mem_rd_req        <= 1'b0;
                                ring_refill_abort <= 1'b0;
                                pst_r             <= S_OP;
                            end else begin
                                xf_we       <= 1'b1;
                                xf_addr     <= cur_xf_addr;
                                xf_wdata    <= mem_rd_rdata;
                                cur_xf_addr <= cur_xf_addr + 16'd1;
                                if (indx_words_rem <= 5'd1) begin
                                    mem_rd_req <= 1'b0;
                                    pst_r      <= S_OP;
                                end else begin
                                    indx_words_rem <= indx_words_rem - 5'd1;
                                    indx_mem_addr  <= indx_mem_addr + 25'd4;
                                    mem_rd_addr    <= indx_mem_addr + 25'd4;
                                    mem_rd_req     <= 1'b1;
                                end
                            end
                        end
                    end

                    // ---- CALL_DL (0x40) ----
                    S_DL_HDR: begin
                        if (strm_valid) begin
                            accum32 <= {accum32[23:0], strm_byte};
                            if (bcnt == 4'd3) begin
                                dl_addr_tmp <= {accum32[23:0], strm_byte};
                                bcnt        <= 4'd4;
                                accum32     <= 32'd0;
                            end else if (bcnt == 4'd7) begin
                                logic [31:0] dl_sz;
                                dl_sz = {accum32[23:0], strm_byte};
                                if (!dl_active && dl_sz != 32'd0) begin
                                    dl_active  <= 1'b1;
                                    dl_addr    <= dl_addr_tmp[24:0];
                                    dl_rem     <= dl_sz;
                                    dl_rd_idx  <= 5'd0;
                                    dl_buf_cnt <= 6'd0;
                                end
                                pst_r <= S_OP;
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    // ---- LOAD_BP (0x61): Non-Blocking State-Delta Enqueue + Barrier Drain ----
                    S_BP_DATA: begin
                        if (strm_valid) begin
                            accum32 <= {accum32[23:0], strm_byte};
                            if (bcnt == 4'd3) begin
                                logic [23:0] bp_old_w;
                                logic [23:0] bp_merged_w;
                                bp_id_w  = accum32[23:16];
                                bp_val_w = {accum32[15:0], strm_byte};
                                if (bp_id_w == 8'hFE) begin
                                    bp_mask <= bp_val_w;
                                    pst_r   <= S_OP;
                                end else begin
                                    if (bp_shadow_valid[bp_id_w]) begin
                                        bp_old_w = bp_shadow_rdata;
                                    end else begin
                                        case (bp_id_w)
                                            BP_GENMODE:    bp_old_w = 24'd0;
                                            BP_SCISSOR_TL: bp_old_w = 24'd0;
                                            BP_SCISSOR_BR: bp_old_w = {2'd0, 10'd639, 2'd0, 10'd479};
                                            BP_ZMODE:      bp_old_w = 24'h00_0017;
                                            BP_BLEND:      bp_old_w = 24'h00_0018;
                                            8'h43:         bp_old_w = 24'h00_0040;
                                            8'hF3:         bp_old_w = 24'h3F_0000;
                                            8'hF6, 8'hF8, 8'hFA, 8'hFC: bp_old_w = 24'h00_0004;
                                            8'hF7, 8'hF9, 8'hFB, 8'hFD: bp_old_w = 24'h00_000E;
                                            default:       bp_old_w = 24'd0;
                                        endcase
                                    end
                                    bp_merged_w = (bp_mask == 24'hFF_FFFF) ? bp_val_w
                                                  : ((bp_old_w & ~bp_mask) | (bp_val_w & bp_mask));
                                    fe_bp_shadow_we    <= 1'b1;
                                    fe_bp_shadow_waddr <= bp_id_w;
                                    fe_bp_shadow_wdata <= bp_merged_w;
                                    bp_shadow_valid[bp_id_w] <= 1'b1;
                                    bp_mask            <= 24'hFF_FFFF;
                                    gx_bp_cnt_r        <= gx_bp_cnt_r + 32'd1;

                                    if (bp_id_w >= 8'h30 && bp_id_w <= 8'h3F) begin
                                        // XF-only SU_SSIZE/TSIZE -> sideband to XF without EFB drain!
                                        pend_xf_addr  <= {12'hFF3, bp_id_w[3:0]};
                                        pend_xf_wdata <= {8'd0, bp_merged_w};
                                        pst_r         <= S_BP_XF_SYNC;
                                    end else if (bp_id_w == 8'h59) begin
                                        // SCISSOR_OFFSET -> sideband to XF + state-delta FIFO for EFB!
                                        be_cmd_we     <= 1'b1;
                                        be_cmd_wdata  <= {1'b0, 8'h59, bp_merged_w};
                                        pend_xf_addr  <= 16'hFF59;
                                        pend_xf_wdata <= {8'd0, bp_merged_w};
                                        pst_r         <= S_BP_XF_SYNC;
                                    end else if ((bp_id_w >= 8'h88 && bp_id_w <= 8'h8B) ||
                                                 (bp_id_w >= 8'hA8 && bp_id_w <= 8'hAB)) begin
                                        // TX_SETIMAGE0 -> state-delta FIFO for TEX + dims mirror to XF!
                                        be_cmd_we     <= 1'b1;
                                        be_cmd_wdata  <= {1'b0, bp_id_w, bp_merged_w};
                                        pend_xf_addr  <= {13'h1FF0, bp_id_w[5], bp_id_w[1:0]};
                                        pend_xf_wdata <= {8'd0, bp_merged_w};
                                        pst_r         <= S_BP_XF_SYNC;
                                    end else if (bp_id_w == BP_DRAW_DONE) begin
                                        pend_finish <= 1'b1;
                                        vc_valid    <= 256'd0;
                                        pst_r       <= S_WAIT_DRAIN;
                                    end else if (bp_id_w == BP_TOKEN) begin
                                        pend_token     <= 1'b1;
                                        pend_token_int <= 1'b0;
                                        pend_token_val <= bp_merged_w[15:0];
                                        pst_r          <= S_WAIT_DRAIN;
                                    end else if (bp_id_w == BP_TOKEN_INT) begin
                                        pend_token     <= 1'b1;
                                        pend_token_int <= 1'b1;
                                        pend_token_val <= bp_merged_w[15:0];
                                        pst_r          <= S_WAIT_DRAIN;
                                    end else if (bp_id_w == BP_COPY) begin
                                        pend_bp_imm   <= 1'b1;
                                        pend_bp_reg   <= BP_COPY;
                                        pend_bp_val   <= bp_merged_w;
                                        pend_copy     <= 1'b1;
                                        pend_copy_xfb <= bp_merged_w[14];
                                        pend_copy_clr <= bp_merged_w[11];
                                        vc_valid      <= 256'd0;
                                        pst_r         <= S_WAIT_DRAIN;
                                    end else if (bp_id_w == 8'h65) begin
                                        // BP_LOADTLUT1: drain prior triangles before TMEM DMA!
                                        pend_bp_imm   <= 1'b1;
                                        pend_bp_reg   <= 8'h65;
                                        pend_bp_val   <= bp_merged_w;
                                        pend_tex_wait <= 1'b1;
                                        pst_r         <= S_WAIT_DRAIN;
                                    end else if (bp_id_w == 8'h66) begin
                                        // BP_TEX_INVAL: drain prior triangles before invalidating TEX cache!
                                        pend_bp_imm <= 1'b1;
                                        pend_bp_reg <= 8'h66;
                                        pend_bp_val <= bp_merged_w;
                                        pst_r       <= S_WAIT_DRAIN;
                                    end else begin
                                        // All other BP writes enqueue into State-Delta FIFO (0 stall!)
                                        be_cmd_we     <= 1'b1;
                                        be_cmd_wdata  <= {1'b0, bp_id_w, bp_merged_w};
                                        pst_r         <= S_OP;
                                    end
                                end
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    S_BP_XF_SYNC: begin
                        if (!xf_busy && !xf_inflight) begin
                            xf_we    <= 1'b1;
                            xf_addr  <= pend_xf_addr;
                            xf_wdata <= pend_xf_wdata;
                            pst_r    <= S_OP;
                        end
                    end

                    S_WAIT_DRAIN: begin
                        if (copy_wait_busy) begin
                            copy_wait_busy <= 1'b0;
                        end else if (!be_busy && !xf_busy && !xf_inflight && !efb_busy && !tex_busy && !gx_wr_outstanding) begin
                            if (pend_bp_imm) begin
                                bp_we       <= 1'b1;
                                bp_reg      <= pend_bp_reg;
                                bp_val      <= pend_bp_val;
                                pend_bp_imm <= 1'b0;
                                if (pend_tex_wait) begin
                                    pend_tex_wait  <= 1'b0;
                                    copy_wait_busy <= 1'b1;
                                end else if (!pend_copy) begin
                                    pst_r <= S_OP;
                                end
                            end else if (pend_copy) begin
                                copy_start     <= 1'b1;
                                copy_to_xfb    <= pend_copy_xfb;
                                copy_clear     <= pend_copy_clr;
                                pend_copy      <= 1'b0;
                                copy_wait_busy <= 1'b1;
                            end else begin
                                if (pend_finish) begin
                                    pe_icr[3]       <= 1'b1;
                                    pend_finish     <= 1'b0;
                                    pe_finish_cnt_r <= pe_finish_cnt_r + 16'd1;
                                end
                                if (pend_token) begin
                                    pe_token       <= pend_token_val;
                                    if (pend_token_int) pe_icr[2] <= 1'b1;
                                    pend_token     <= 1'b0;
                                    pend_token_int <= 1'b0;
                                end
                                pst_r <= S_OP;
                            end
                        end
                    end

                    // ---- Primitive Header (2B Vertex Count) ----
                    S_PRIM_CNT: begin
                        if (strm_valid) begin
                            accum32 <= {accum32[23:0], strm_byte};
                            if (bcnt == 4'd1) begin
                                prim_fetch_rem <= {accum32[7:0], strm_byte};
                                prim_vidx      <= 16'd0;
                                prim_tri_mod3  <= 2'd0;
                                xf_inflight    <= 1'b0;
                                bcnt           <= 4'd0;
                                if ({accum32[7:0], strm_byte} == 16'd0) begin
                                    pst_r <= S_OP;
                                end else if (!vcd_programmed) begin
                                    pst_r <= S_LEG_VTX;
                                end else begin
                                    cur_vin.pos_x         <= 32'd0;
                                    cur_vin.pos_y         <= 32'd0;
                                    cur_vin.pos_z         <= 32'd0;
                                    cur_vin.nrm_x         <= 32'd0;
                                    cur_vin.nrm_y         <= 32'd0;
                                    cur_vin.nrm_z         <= 32'h3F80_0000;
                                    cur_vin.tex_u         <= '0;
                                    cur_vin.tex_v         <= '0;
                                    cur_vin.r             <= 8'hFF;
                                    cur_vin.g             <= 8'hFF;
                                    cur_vin.b             <= 8'hFF;
                                    cur_vin.a             <= 8'hFF;
                                    cur_vin.r1            <= 8'hFF;
                                    cur_vin.g1            <= 8'hFF;
                                    cur_vin.b1            <= 8'hFF;
                                    cur_vin.a1            <= 8'hFF;
                                    cur_vin.pos_mtx       <= cp_matidx_a[5:0];
                                    cur_vin.tex_mtx[0]    <= cp_matidx_a[11:6];
                                    cur_vin.tex_mtx[1]    <= cp_matidx_a[17:12];
                                    cur_vin.tex_mtx[2]    <= cp_matidx_a[23:18];
                                    cur_vin.tex_mtx[3]    <= cp_matidx_a[29:24];
                                    cur_vin.tex_mtx[4]    <= cp_matidx_b[5:0];
                                    cur_vin.tex_mtx[5]    <= cp_matidx_b[11:6];
                                    cur_vin.tex_mtx[6]    <= cp_matidx_b[17:12];
                                    cur_vin.tex_mtx[7]    <= cp_matidx_b[23:18];
                                    cur_vin.is_raw_screen <= 1'b0;
                                    attr_rem_mask         <= vcd_active_mask;
                                    pst_r                 <= S_VTX_NEXT_ATTR;
                                end
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    // ---- Phase-1 Legacy 9-Byte Direct Screen Vertex ----
                    S_LEG_VTX: begin
                        if (strm_valid) begin
                            leg_vtx_buf <= {leg_vtx_buf[63:0], strm_byte};
                            if (bcnt == 4'd8) begin
                                logic [71:0] lv;
                                lv = {leg_vtx_buf[63:0], strm_byte};
                                cur_vin.pos_x         <= {{16{lv[71]}}, lv[71:56]};
                                cur_vin.pos_y         <= {{16{lv[55]}}, lv[55:40]};
                                cur_vin.pos_z         <= {8'd0, lv[39:24], 8'd0};
                                cur_vin.r             <= lv[23:16];
                                cur_vin.g             <= lv[15:8];
                                cur_vin.b             <= lv[7:0];
                                cur_vin.a             <= 8'hFF;
                                cur_vin.r1            <= 8'hFF;
                                cur_vin.g1            <= 8'hFF;
                                cur_vin.b1            <= 8'hFF;
                                cur_vin.a1            <= 8'hFF;
                                cur_vin.tex_u         <= '0;
                                cur_vin.tex_v         <= '0;
                                cur_vin.is_raw_screen <= 1'b1;
                                pst_r                 <= xf_inflight ? S_VTX_WAIT_XF : S_VTX_SEND_XF;
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    // ---- Priority-Encoded VCD/VAT Vertex Attribute Walker (0 cyc/inactive attr!) ----
                    S_VTX_NEXT_ATTR: begin
                        if (attr_rem_mask == 21'd0) begin
                            pst_r <= xf_inflight ? S_VTX_WAIT_XF : S_VTX_SEND_XF;
                        end else begin
                            attr_id       <= pe_attr_id;
                            attr_rem_mask <= attr_rem_mask & ~(21'd1 << pe_attr_id);
                            attr_mode     <= next_amode;
                            if (next_amode == 2'd1) begin
                                attr_nbytes <= next_abytes;
                            end else if (pe_attr_id == 5'd10 && cur_va[9] && cur_va[31]) begin
                                attr_nbytes <= (next_amode == 2'd2) ? 6'd3 : 6'd6;
                            end else begin
                                attr_nbytes <= (next_amode == 2'd2) ? 6'd1 : 6'd2;
                            end
                            attr_bcnt <= 6'd0;
                            attr_buf  <= 96'd0;
                            pst_r     <= S_VTX_READ_STREAM;
                        end
                    end

                    S_VTX_READ_STREAM: begin
                        if (strm_valid) begin
                            if (attr_bcnt < 6'd12)
                                attr_buf <= {attr_buf[87:0], strm_byte};
                            if (attr_bcnt + 6'd1 >= attr_nbytes) begin
                                logic [95:0] raw_in;
                                logic [5:0]  cap_bytes;
                                raw_in    = (attr_bcnt < 6'd12) ? {attr_buf[87:0], strm_byte} : attr_buf;
                                cap_bytes = (attr_nbytes > 6'd12) ? 6'd12 : attr_nbytes;
                                if (attr_mode == 2'd1) begin
                                    abuf_aligned = raw_in << ((6'd12 - cap_bytes) * 8);
                                    case (attr_id)
                                        5'd0: cur_vin.pos_mtx    <= abuf_aligned[93:88];
                                        5'd1: cur_vin.tex_mtx[0] <= abuf_aligned[93:88];
                                        5'd2: cur_vin.tex_mtx[1] <= abuf_aligned[93:88];
                                        5'd3: cur_vin.tex_mtx[2] <= abuf_aligned[93:88];
                                        5'd4: cur_vin.tex_mtx[3] <= abuf_aligned[93:88];
                                        5'd5: cur_vin.tex_mtx[4] <= abuf_aligned[93:88];
                                        5'd6: cur_vin.tex_mtx[5] <= abuf_aligned[93:88];
                                        5'd7: cur_vin.tex_mtx[6] <= abuf_aligned[93:88];
                                        5'd8: cur_vin.tex_mtx[7] <= abuf_aligned[93:88];
                                        5'd9: begin
                                            if (!xf_vp_loaded && cur_va[3:1] == 3'd3) begin
                                                cur_vin.pos_x         <= {{16{abuf_aligned[95]}}, abuf_aligned[95:80]};
                                                cur_vin.pos_y         <= {{16{abuf_aligned[79]}}, abuf_aligned[79:64]};
                                                cur_vin.pos_z         <= {8'd0, abuf_aligned[63:48], 8'd0};
                                                cur_vin.is_raw_screen <= 1'b1;
                                            end else begin
                                                cur_vin.pos_x <= unpack_comp(abuf_aligned, 2'd0, cur_va[3:1], dequant_shft(cur_va[30], cur_va[3:1], cur_va[8:4]));
                                                cur_vin.pos_y <= unpack_comp(abuf_aligned, 2'd1, cur_va[3:1], dequant_shft(cur_va[30], cur_va[3:1], cur_va[8:4]));
                                                cur_vin.pos_z <= cur_va[0] ? unpack_comp(abuf_aligned, 2'd2, cur_va[3:1], dequant_shft(cur_va[30], cur_va[3:1], cur_va[8:4])) : 32'd0;
                                            end
                                        end
                                        5'd10: begin
                                            n_shft = (cur_va[12:10] == 3'd1) ? 5'd6 : (cur_va[12:10] == 3'd3) ? 5'd14 : 5'd0;
                                            cur_vin.nrm_x <= unpack_comp(abuf_aligned, 2'd0, cur_va[12:10], n_shft);
                                            cur_vin.nrm_y <= unpack_comp(abuf_aligned, 2'd1, cur_va[12:10], n_shft);
                                            cur_vin.nrm_z <= unpack_comp(abuf_aligned, 2'd2, cur_va[12:10], n_shft);
                                        end
                                        5'd11: begin
                                            dec_c0 = decode_color_bytes(cur_va[16:14], abuf_aligned[95:64]);
                                            cur_vin.r <= dec_c0[31:24]; cur_vin.g <= dec_c0[23:16];
                                            cur_vin.b <= dec_c0[15:8];  cur_vin.a <= dec_c0[7:0];
                                        end
                                        5'd12: begin
                                            dec_c0 = decode_color_bytes(cur_va[20:18], abuf_aligned[95:64]);
                                            cur_vin.r1 <= dec_c0[31:24]; cur_vin.g1 <= dec_c0[23:16];
                                            cur_vin.b1 <= dec_c0[15:8];  cur_vin.a1 <= dec_c0[7:0];
                                        end
                                        5'd13: begin
                                            cur_vin.tex_u[0] <= unpack_comp(abuf_aligned, 2'd0, cur_va[24:22], dequant_shft(cur_va[30], cur_va[24:22], cur_va[29:25]));
                                            cur_vin.tex_v[0] <= cur_va[21] ? unpack_comp(abuf_aligned, 2'd1, cur_va[24:22], dequant_shft(cur_va[30], cur_va[24:22], cur_va[29:25])) : 32'd0;
                                        end
                                        5'd14: begin
                                            cur_vin.tex_u[1] <= unpack_comp(abuf_aligned, 2'd0, cur_vb[3:1], dequant_shft(cur_va[30], cur_vb[3:1], cur_vb[8:4]));
                                            cur_vin.tex_v[1] <= cur_vb[0] ? unpack_comp(abuf_aligned, 2'd1, cur_vb[3:1], dequant_shft(cur_va[30], cur_vb[3:1], cur_vb[8:4])) : 32'd0;
                                        end
                                        5'd15: begin
                                            cur_vin.tex_u[2] <= unpack_comp(abuf_aligned, 2'd0, cur_vb[12:10], dequant_shft(cur_va[30], cur_vb[12:10], cur_vb[17:13]));
                                            cur_vin.tex_v[2] <= cur_vb[9] ? unpack_comp(abuf_aligned, 2'd1, cur_vb[12:10], dequant_shft(cur_va[30], cur_vb[12:10], cur_vb[17:13])) : 32'd0;
                                        end
                                        5'd16: begin
                                            cur_vin.tex_u[3] <= unpack_comp(abuf_aligned, 2'd0, cur_vb[21:19], dequant_shft(cur_va[30], cur_vb[21:19], cur_vb[26:22]));
                                            cur_vin.tex_v[3] <= cur_vb[18] ? unpack_comp(abuf_aligned, 2'd1, cur_vb[21:19], dequant_shft(cur_va[30], cur_vb[21:19], cur_vb[26:22])) : 32'd0;
                                        end
                                        5'd17: begin
                                            cur_vin.tex_u[4] <= unpack_comp(abuf_aligned, 2'd0, cur_vb[30:28], dequant_shft(cur_va[30], cur_vb[30:28], cur_vc[4:0]));
                                            cur_vin.tex_v[4] <= cur_vb[27] ? unpack_comp(abuf_aligned, 2'd1, cur_vb[30:28], dequant_shft(cur_va[30], cur_vb[30:28], cur_vc[4:0])) : 32'd0;
                                        end
                                        5'd18: begin
                                            cur_vin.tex_u[5] <= unpack_comp(abuf_aligned, 2'd0, cur_vc[8:6], dequant_shft(cur_va[30], cur_vc[8:6], cur_vc[13:9]));
                                            cur_vin.tex_v[5] <= cur_vc[5] ? unpack_comp(abuf_aligned, 2'd1, cur_vc[8:6], dequant_shft(cur_va[30], cur_vc[8:6], cur_vc[13:9])) : 32'd0;
                                        end
                                        5'd19: begin
                                            cur_vin.tex_u[6] <= unpack_comp(abuf_aligned, 2'd0, cur_vc[17:15], dequant_shft(cur_va[30], cur_vc[17:15], cur_vc[22:18]));
                                            cur_vin.tex_v[6] <= cur_vc[14] ? unpack_comp(abuf_aligned, 2'd1, cur_vc[17:15], dequant_shft(cur_va[30], cur_vc[17:15], cur_vc[22:18])) : 32'd0;
                                        end
                                        5'd20: begin
                                            cur_vin.tex_u[7] <= unpack_comp(abuf_aligned, 2'd0, cur_vc[26:24], dequant_shft(cur_va[30], cur_vc[26:24], cur_vc[31:27]));
                                            cur_vin.tex_v[7] <= cur_vc[23] ? unpack_comp(abuf_aligned, 2'd1, cur_vc[26:24], dequant_shft(cur_va[30], cur_vc[26:24], cur_vc[31:27])) : 32'd0;
                                        end
                                        default: ;
                                    endcase
                                    if (attr_rem_mask == 21'd0)
                                        pst_r <= xf_inflight ? S_VTX_WAIT_XF : S_VTX_SEND_XF;
                                    else
                                        pst_r <= S_VTX_NEXT_ATTR;
                                end else begin
                                    // INDEX8 or INDEX16 -> lookup 8 KB BRAM Vertex Cache!
                                    if (attr_id >= 5'd9 && attr_id <= 5'd20) begin
                                        logic [24:0] a_byte_addr;
                                        logic [5:0]  fetch_nbytes;
                                        fetch_nbytes = (attr_id == 5'd10) ? (6'd3 * {2'd0, comp_bytes(cur_va[12:10])}) : next_abytes;
                                        a_byte_addr  = array_base[next_arr_idx][24:0] + arr_mul_prod[24:0];
                                        idx_fetch_addr <= a_byte_addr;
                                        idx_bytes_rem  <= fetch_nbytes;
                                        attr_nbytes    <= fetch_nbytes;
                                        attr_buf       <= 96'd0;
                                        pst_r          <= S_VTX_VC_CHK;
                                    end else begin
                                        if (attr_rem_mask == 21'd0)
                                            pst_r <= xf_inflight ? S_VTX_WAIT_XF : S_VTX_SEND_XF;
                                        else
                                            pst_r <= S_VTX_NEXT_ATTR;
                                    end
                                end
                            end else begin
                                attr_bcnt <= attr_bcnt + 6'd1;
                            end
                        end
                    end

                    // ---- 8 KB 4-Way BRAM Indexed Vertex Attribute Cache Lookup / Take / Burst Fill ----
                    S_VTX_VC_CHK: begin
                        if (vc_hit) begin
                            // BRAM synchronous read completes on this edge -> data ready in S_VTX_VC_TAKE!
                            pst_r <= S_VTX_VC_TAKE;
                        end else begin
                            vc_fill_set     <= vc_set_idx;
                            vc_fill_way     <= vc_vic_way;
                            vc_fill_tag     <= vc_chk_tag;
                            if (vc_all_val)
                                vc_rr[vc_set_idx] <= vc_rr[vc_set_idx] + 2'd1;
                            vc_fill_wcnt    <= 3'd0;
                            refill_is_burst <= mem_rd_burst_cap;
                            mem_rd_req      <= 1'b1;
                            mem_rd_burst    <= mem_rd_burst_cap;
                            mem_rd_addr     <= {idx_fetch_addr[24:5], 5'b00000};
                            pst_r           <= S_VTX_VC_FILL;
                        end
                    end

                    S_VTX_VC_FILL: begin
                        if (mem_rd_ready) begin
                            if (ring_refill_abort || cp_rptr_wr) begin
                                mem_rd_req        <= 1'b0;
                                mem_rd_burst      <= 1'b0;
                                ring_refill_abort <= 1'b0;
                                pst_r             <= S_OP;
                            end else if (refill_is_burst) begin
                                mem_rd_req                            <= 1'b0;
                                mem_rd_burst                          <= 1'b0;
                                vc_valid[{vc_fill_way, vc_fill_set}]  <= 1'b1;
                                pst_r                                 <= S_VTX_VC_CHK;
                            end else begin
                                // 32-bit fallback (8 words -> 4 x 64-bit BRAM writes)
                                if (!vc_fill_wcnt[0]) begin
                                    vc_fill_even_w <= mem_rd_rdata;
                                    vc_fill_wcnt   <= vc_fill_wcnt + 3'd1;
                                    mem_rd_addr    <= mem_rd_addr + 25'd4;
                                    mem_rd_req     <= 1'b1;
                                end else if (vc_fill_wcnt == 3'd7) begin
                                    mem_rd_req                           <= 1'b0;
                                    vc_valid[{vc_fill_way, vc_fill_set}] <= 1'b1;
                                    pst_r                                <= S_VTX_VC_CHK;
                                end else begin
                                    vc_fill_wcnt <= vc_fill_wcnt + 3'd1;
                                    mem_rd_addr  <= mem_rd_addr + 25'd4;
                                    mem_rd_req   <= 1'b1;
                                end
                            end
                        end
                    end

                    S_VTX_VC_TAKE: begin
                        logic [95:0] nb_buf;
                        logic [5:0]  rem_n;
                        logic [3:0]  avail_b, take_b;
                        nb_buf    = attr_buf;
                        rem_n     = idx_bytes_rem;
                        avail_b   = 4'd8 - {1'b0, idx_fetch_addr[2:0]};
                        take_b    = (rem_n < {2'd0, avail_b}) ? rem_n[3:0] : avail_b;
                        shifted64 = vc_data_rdata << ({idx_fetch_addr[2:0], 3'b000});
                        for (k = 0; k < 8; k = k + 1) begin
                            if (k < take_b) begin
                                nb_buf    = {nb_buf[87:0], shifted64[63:56]};
                                shifted64 = {shifted64[55:0], 8'd0};
                            end
                        end
                        attr_buf <= nb_buf;
                        if (rem_n <= {2'd0, take_b}) begin
                            abuf_aligned = nb_buf << ((6'd12 - attr_nbytes) * 8);
                            case (attr_id)
                                5'd9: begin
                                    cur_vin.pos_x <= unpack_comp(abuf_aligned, 2'd0, cur_va[3:1], dequant_shft(cur_va[30], cur_va[3:1], cur_va[8:4]));
                                    cur_vin.pos_y <= unpack_comp(abuf_aligned, 2'd1, cur_va[3:1], dequant_shft(cur_va[30], cur_va[3:1], cur_va[8:4]));
                                    cur_vin.pos_z <= cur_va[0] ? unpack_comp(abuf_aligned, 2'd2, cur_va[3:1], dequant_shft(cur_va[30], cur_va[3:1], cur_va[8:4])) : 32'd0;
                                end
                                5'd10: begin
                                    n_shft = (cur_va[12:10] == 3'd1) ? 5'd6 : (cur_va[12:10] == 3'd3) ? 5'd14 : 5'd0;
                                    cur_vin.nrm_x <= unpack_comp(abuf_aligned, 2'd0, cur_va[12:10], n_shft);
                                    cur_vin.nrm_y <= unpack_comp(abuf_aligned, 2'd1, cur_va[12:10], n_shft);
                                    cur_vin.nrm_z <= unpack_comp(abuf_aligned, 2'd2, cur_va[12:10], n_shft);
                                end
                                5'd11: begin
                                    dec_c0 = decode_color_bytes(cur_va[16:14], abuf_aligned[95:64]);
                                    cur_vin.r <= dec_c0[31:24]; cur_vin.g <= dec_c0[23:16];
                                    cur_vin.b <= dec_c0[15:8];  cur_vin.a <= dec_c0[7:0];
                                end
                                5'd12: begin
                                    dec_c0 = decode_color_bytes(cur_va[20:18], abuf_aligned[95:64]);
                                    cur_vin.r1 <= dec_c0[31:24]; cur_vin.g1 <= dec_c0[23:16];
                                    cur_vin.b1 <= dec_c0[15:8];  cur_vin.a1 <= dec_c0[7:0];
                                end
                                5'd13: begin
                                    cur_vin.tex_u[0] <= unpack_comp(abuf_aligned, 2'd0, cur_va[24:22], dequant_shft(cur_va[30], cur_va[24:22], cur_va[29:25]));
                                    cur_vin.tex_v[0] <= cur_va[21] ? unpack_comp(abuf_aligned, 2'd1, cur_va[24:22], dequant_shft(cur_va[30], cur_va[24:22], cur_va[29:25])) : 32'd0;
                                end
                                5'd14: begin
                                    cur_vin.tex_u[1] <= unpack_comp(abuf_aligned, 2'd0, cur_vb[3:1], dequant_shft(cur_va[30], cur_vb[3:1], cur_vb[8:4]));
                                    cur_vin.tex_v[1] <= cur_vb[0] ? unpack_comp(abuf_aligned, 2'd1, cur_vb[3:1], dequant_shft(cur_va[30], cur_vb[3:1], cur_vb[8:4])) : 32'd0;
                                end
                                5'd15: begin
                                    cur_vin.tex_u[2] <= unpack_comp(abuf_aligned, 2'd0, cur_vb[12:10], dequant_shft(cur_va[30], cur_vb[12:10], cur_vb[17:13]));
                                    cur_vin.tex_v[2] <= cur_vb[9] ? unpack_comp(abuf_aligned, 2'd1, cur_vb[12:10], dequant_shft(cur_va[30], cur_vb[12:10], cur_vb[17:13])) : 32'd0;
                                end
                                5'd16: begin
                                    cur_vin.tex_u[3] <= unpack_comp(abuf_aligned, 2'd0, cur_vb[21:19], dequant_shft(cur_va[30], cur_vb[21:19], cur_vb[26:22]));
                                    cur_vin.tex_v[3] <= cur_vb[18] ? unpack_comp(abuf_aligned, 2'd1, cur_vb[21:19], dequant_shft(cur_va[30], cur_vb[21:19], cur_vb[26:22])) : 32'd0;
                                end
                                5'd17: begin
                                    cur_vin.tex_u[4] <= unpack_comp(abuf_aligned, 2'd0, cur_vb[30:28], dequant_shft(cur_va[30], cur_vb[30:28], cur_vc[4:0]));
                                    cur_vin.tex_v[4] <= cur_vb[27] ? unpack_comp(abuf_aligned, 2'd1, cur_vb[30:28], dequant_shft(cur_va[30], cur_vb[30:28], cur_vc[4:0])) : 32'd0;
                                end
                                5'd18: begin
                                    cur_vin.tex_u[5] <= unpack_comp(abuf_aligned, 2'd0, cur_vc[8:6], dequant_shft(cur_va[30], cur_vc[8:6], cur_vc[13:9]));
                                    cur_vin.tex_v[5] <= cur_vc[5] ? unpack_comp(abuf_aligned, 2'd1, cur_vc[8:6], dequant_shft(cur_va[30], cur_vc[8:6], cur_vc[13:9])) : 32'd0;
                                end
                                5'd19: begin
                                    cur_vin.tex_u[6] <= unpack_comp(abuf_aligned, 2'd0, cur_vc[17:15], dequant_shft(cur_va[30], cur_vc[17:15], cur_vc[22:18]));
                                    cur_vin.tex_v[6] <= cur_vc[14] ? unpack_comp(abuf_aligned, 2'd1, cur_vc[17:15], dequant_shft(cur_va[30], cur_vc[17:15], cur_vc[22:18])) : 32'd0;
                                end
                                5'd20: begin
                                    cur_vin.tex_u[7] <= unpack_comp(abuf_aligned, 2'd0, cur_vc[26:24], dequant_shft(cur_va[30], cur_vc[26:24], cur_vc[31:27]));
                                    cur_vin.tex_v[7] <= cur_vc[23] ? unpack_comp(abuf_aligned, 2'd1, cur_vc[26:24], dequant_shft(cur_va[30], cur_vc[26:24], cur_vc[31:27])) : 32'd0;
                                end
                                default: ;
                            endcase
                            if (attr_rem_mask == 21'd0)
                                pst_r <= xf_inflight ? S_VTX_WAIT_XF : S_VTX_SEND_XF;
                            else
                                pst_r <= S_VTX_NEXT_ATTR;
                        end else begin
                            idx_bytes_rem  <= rem_n - {2'd0, take_b};
                            idx_fetch_addr <= idx_fetch_addr + {21'd0, take_b};
                            pst_r          <= S_VTX_VC_CHK;
                        end
                    end

                    // ---- Send Vertex to XF & Immediately Prefetch Vertex N+1! ----
                    S_VTX_SEND_XF: begin
                        if (xf_inflight) begin
                            pst_r <= S_VTX_WAIT_XF;
                        end else if (vtx_in_ready) begin
                            vtx_in         <= cur_vin;
                            vtx_in_valid   <= 1'b1;
                            xf_inflight    <= 1'b1;
                            prim_fetch_rem <= prim_fetch_rem - 16'd1;
                            if (prim_fetch_rem <= 16'd1) begin
                                pst_r <= S_VTX_WAIT_XF;
                            end else begin
                                bcnt <= 4'd0;
                                if (!vcd_programmed) begin
                                    pst_r <= S_LEG_VTX;
                                end else begin
                                    cur_vin.pos_x         <= 32'd0;
                                    cur_vin.pos_y         <= 32'd0;
                                    cur_vin.pos_z         <= 32'd0;
                                    cur_vin.nrm_x         <= 32'd0;
                                    cur_vin.nrm_y         <= 32'd0;
                                    cur_vin.nrm_z         <= 32'h3F80_0000;
                                    cur_vin.tex_u         <= '0;
                                    cur_vin.tex_v         <= '0;
                                    cur_vin.r             <= 8'hFF;
                                    cur_vin.g             <= 8'hFF;
                                    cur_vin.b             <= 8'hFF;
                                    cur_vin.a             <= 8'hFF;
                                    cur_vin.r1            <= 8'hFF;
                                    cur_vin.g1            <= 8'hFF;
                                    cur_vin.b1            <= 8'hFF;
                                    cur_vin.a1            <= 8'hFF;
                                    cur_vin.pos_mtx       <= cp_matidx_a[5:0];
                                    cur_vin.tex_mtx[0]    <= cp_matidx_a[11:6];
                                    cur_vin.tex_mtx[1]    <= cp_matidx_a[17:12];
                                    cur_vin.tex_mtx[2]    <= cp_matidx_a[23:18];
                                    cur_vin.tex_mtx[3]    <= cp_matidx_a[29:24];
                                    cur_vin.tex_mtx[4]    <= cp_matidx_b[5:0];
                                    cur_vin.tex_mtx[5]    <= cp_matidx_b[11:6];
                                    cur_vin.tex_mtx[6]    <= cp_matidx_b[17:12];
                                    cur_vin.tex_mtx[7]    <= cp_matidx_b[23:18];
                                    cur_vin.is_raw_screen <= 1'b0;
                                    attr_rem_mask         <= vcd_active_mask;
                                    pst_r                 <= S_VTX_NEXT_ATTR;
                                end
                            end
                        end
                    end

                    // ---- Receive Transformed Vertex, Assemble Primitives & Near-Plane Clip ----
                    S_VTX_WAIT_XF: begin
                        if (vtx_out_valid) begin
                            vtx_out_ready <= 1'b1;
                            xf_inflight   <= 1'b0;
                            prim_vidx     <= prim_vidx + 16'd1;
                            prim_tri_mod3 <= (prim_tri_mod3 == 2'd2) ? 2'd0 : (prim_tri_mod3 + 2'd1);
                            // Default next state when no triangle emitted: immediately launch prefetched cur_vin!
                            pst_r         <= (prim_fetch_rem != 16'd0) ? S_VTX_SEND_XF : S_OP;
                            case (prim_type)
                                GX_PRIM_TRIS: begin
                                    if (prim_tri_mod3 == 2'd0)      v_prev2 <= vtx_out;
                                    else if (prim_tri_mod3 == 2'd1) v_prev1 <= vtx_out;
                                    else if (vtx_fast_in(v_prev2) && vtx_fast_in(v_prev1) && vtx_fast_in(vtx_out)) begin
                                        cl_a <= v_prev2; cl_b <= v_prev1; cl_c <= vtx_out;
                                        tri_push_beat <= 3'd0; tri_push_from_fan <= 1'b0;
                                        pst_r <= S_TRI_PUSH;
                                    end else if (v_prev2.clip_in || v_prev1.clip_in || vtx_out.clip_in) begin
                                        cl_a <= v_prev2; cl_b <= v_prev1; cl_c <= vtx_out;
                                        pst_r <= S_CLIP_EVAL;
                                    end
                                end
                                GX_PRIM_TRISTRIP: begin
                                    if (prim_vidx == 16'd0)      v_prev2 <= vtx_out;
                                    else if (prim_vidx == 16'd1) v_prev1 <= vtx_out;
                                    else begin
                                        if (vtx_fast_in(v_prev2) && vtx_fast_in(v_prev1) && vtx_fast_in(vtx_out)) begin
                                            cl_a <= (prim_vidx[0] == 1'b0) ? v_prev2 : v_prev1;
                                            cl_b <= (prim_vidx[0] == 1'b0) ? v_prev1 : v_prev2;
                                            cl_c <= vtx_out;
                                            tri_push_beat <= 3'd0; tri_push_from_fan <= 1'b0;
                                            pst_r <= S_TRI_PUSH;
                                        end else if (v_prev2.clip_in || v_prev1.clip_in || vtx_out.clip_in) begin
                                            cl_a <= (prim_vidx[0] == 1'b0) ? v_prev2 : v_prev1;
                                            cl_b <= (prim_vidx[0] == 1'b0) ? v_prev1 : v_prev2;
                                            cl_c <= vtx_out;
                                            pst_r <= S_CLIP_EVAL;
                                        end
                                        v_prev2 <= v_prev1;
                                        v_prev1 <= vtx_out;
                                    end
                                end
                                GX_PRIM_TRIFAN: begin
                                    if (prim_vidx == 16'd0)      v_first <= vtx_out;
                                    else if (prim_vidx == 16'd1) v_prev1 <= vtx_out;
                                    else begin
                                        if (vtx_fast_in(v_first) && vtx_fast_in(v_prev1) && vtx_fast_in(vtx_out)) begin
                                            cl_a <= v_first; cl_b <= v_prev1; cl_c <= vtx_out;
                                            tri_push_beat <= 3'd0; tri_push_from_fan <= 1'b0;
                                            pst_r <= S_TRI_PUSH;
                                        end else if (v_first.clip_in || v_prev1.clip_in || vtx_out.clip_in) begin
                                            cl_a <= v_first; cl_b <= v_prev1; cl_c <= vtx_out;
                                            pst_r <= S_CLIP_EVAL;
                                        end
                                        v_prev1 <= vtx_out;
                                    end
                                end
                                GX_PRIM_QUADS, GX_PRIM_QUADS2: begin
                                    case (prim_vidx[1:0])
                                        2'd0: v_first <= vtx_out;
                                        2'd1: v_prev2 <= vtx_out;
                                        2'd2: v_prev1 <= vtx_out;
                                        2'd3: begin
                                            q2_a    <= v_first; q2_b <= v_prev1; q2_c <= vtx_out;
                                            q2_pend <= 1'b1;
                                            if (vtx_fast_in(v_first) && vtx_fast_in(v_prev2) && vtx_fast_in(v_prev1)) begin
                                                cl_a <= v_first; cl_b <= v_prev2; cl_c <= v_prev1;
                                                tri_push_beat <= 3'd0; tri_push_from_fan <= 1'b0;
                                                pst_r <= S_TRI_PUSH;
                                            end else if (v_first.clip_in || v_prev2.clip_in || v_prev1.clip_in) begin
                                                cl_a <= v_first; cl_b <= v_prev2; cl_c <= v_prev1;
                                                pst_r <= S_CLIP_EVAL;
                                            end else begin
                                                pst_r <= S_TRI_EMIT; // Tri 1 culled behind near plane, still process q2!
                                            end
                                        end
                                    endcase
                                end
                                default: ;
                            endcase
                        end
                    end

                    // ---- Push 6 x 268-bit Beats of (cl_a, cl_b, cl_c) into Depth-8 Tri FIFO ----
                    S_TRI_PUSH: begin
                        if (!tri_fifo_full && !be_cmd_full) begin
                            if (tri_push_beat == 3'd5) begin
                                tri_wr_ptr    <= tri_wr_ptr + 4'd1;
                                be_cmd_we     <= 1'b1;
                                be_cmd_wdata  <= {1'b1, 8'd0, 24'd0};
                                if (tri_push_from_fan) begin
                                    cl_b <= cl_c;
                                    if (sh_idx + 4'd1 >= sh_in_cnt)
                                        pst_r <= S_TRI_EMIT;
                                    else begin
                                        sh_idx <= sh_idx + 4'd1;
                                        pst_r  <= S_CLIP_FAN_EMIT;
                                    end
                                end else begin
                                    pst_r <= S_TRI_EMIT;
                                end
                            end else begin
                                tri_push_beat <= tri_push_beat + 3'd1;
                            end
                        end
                    end

                    // ---- 5-Plane Homogeneous Guard-Band Sutherland-Hodgman Clipper ----
                    S_CLIP_EVAL:  pst_r <= S_CLIP_INIT1;
                    S_CLIP_INIT1: pst_r <= S_CLIP_INIT2;
                    S_CLIP_INIT2: begin
                        sh_bank    <= 1'b0;
                        sh_in_cnt  <= 4'd3;
                        sh_out_cnt <= 4'd0;
                        sh_plane   <= 3'd0;
                        sh_idx     <= 4'd0;
                        pst_r      <= S_CLIP_LOAD_A;
                    end
                    S_CLIP_LOAD_A: begin
                        cl_a  <= sh_rdata;
                        pst_r <= S_CLIP_LOAD_B;
                    end
                    S_CLIP_LOAD_B: begin
                        cl_b  <= sh_rdata;
                        pst_r <= S_CLIP_EDGE;
                    end
                    S_CLIP_EDGE: begin
                        if (sh_in_a && sh_in_b) begin
                            if (sh_out_cnt < 4'd8) sh_out_cnt <= sh_out_cnt + 4'd1;
                            pst_r <= S_CLIP_NEXT;
                        end else if (sh_in_a && !sh_in_b) begin
                            if (!xf_busy) begin
                                clip_req_valid <= 1'b1;
                                clip_plane     <= sh_plane;
                                clip_v_in      <= cl_a;
                                clip_v_out     <= cl_b;
                                sh_emit_b      <= 1'b0;
                                pst_r          <= S_CLIP_WAIT;
                            end
                        end else if (!sh_in_a && sh_in_b) begin
                            if (!xf_busy) begin
                                clip_req_valid <= 1'b1;
                                clip_plane     <= sh_plane;
                                clip_v_in      <= cl_b;
                                clip_v_out     <= cl_a;
                                sh_emit_b      <= 1'b1;
                                pst_r          <= S_CLIP_WAIT;
                            end
                        end else begin
                            pst_r <= S_CLIP_NEXT;
                        end
                    end
                    S_CLIP_WAIT: begin
                        if (clip_resp_valid) begin
                            if (sh_out_cnt < 4'd8) sh_out_cnt <= sh_out_cnt + 4'd1;
                            pst_r <= sh_emit_b ? S_CLIP_EMIT_B : S_CLIP_NEXT;
                        end
                    end
                    S_CLIP_EMIT_B: begin
                        if (sh_out_cnt < 4'd8) sh_out_cnt <= sh_out_cnt + 4'd1;
                        pst_r <= S_CLIP_NEXT;
                    end
                    S_CLIP_NEXT: begin
                        if (sh_idx + 4'd1 < sh_in_cnt) begin
                            sh_idx <= sh_idx + 4'd1;
                            cl_a   <= cl_b;
                            pst_r  <= S_CLIP_LOAD_B;
                        end else if (sh_out_cnt < 4'd3) begin
                            pst_r <= S_TRI_EMIT;
                        end else if (sh_plane == 3'd4) begin
                            sh_bank   <= ~sh_bank;
                            sh_in_cnt <= sh_out_cnt;
                            sh_idx    <= 4'd2;
                            pst_r     <= S_CLIP_FAN0;
                        end else begin
                            sh_bank    <= ~sh_bank;
                            sh_in_cnt  <= sh_out_cnt;
                            sh_out_cnt <= 4'd0;
                            sh_idx     <= 4'd0;
                            sh_plane   <= sh_plane + 3'd1;
                            pst_r      <= S_CLIP_LOAD_A;
                        end
                    end
                    S_CLIP_FAN0: begin
                        cl_a  <= sh_rdata;
                        pst_r <= S_CLIP_FAN1;
                    end
                    S_CLIP_FAN1: begin
                        cl_b   <= sh_rdata;
                        sh_idx <= 4'd2;
                        pst_r  <= S_CLIP_FAN_EMIT;
                    end
                    S_CLIP_FAN_EMIT: begin
                        cl_c              <= sh_rdata;
                        tri_push_beat     <= 3'd0;
                        tri_push_from_fan <= 1'b1;
                        pst_r             <= S_TRI_PUSH;
                    end

                    S_TRI_EMIT: begin
                        if (q2_pend) begin
                            q2_pend <= 1'b0;
                            if (vtx_fast_in(q2_a) && vtx_fast_in(q2_b) && vtx_fast_in(q2_c)) begin
                                cl_a <= q2_a; cl_b <= q2_b; cl_c <= q2_c;
                                tri_push_beat <= 3'd0; tri_push_from_fan <= 1'b0;
                                pst_r <= S_TRI_PUSH;
                            end else if (q2_a.clip_in || q2_b.clip_in || q2_c.clip_in) begin
                                cl_a <= q2_a; cl_b <= q2_b; cl_c <= q2_c;
                                pst_r <= S_CLIP_EVAL;
                            end
                        end else if (prim_fetch_rem != 16'd0) begin
                            // Next vertex is ALREADY prefetched in cur_vin!
                            pst_r <= S_VTX_SEND_XF;
                        end else begin
                            pst_r <= S_OP;
                        end
                    end

                    default: pst_r <= S_OP;
                endcase
            end
        end
    end

endmodule
