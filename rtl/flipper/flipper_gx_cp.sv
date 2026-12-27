// flipper_gx_cp.sv — 100% PL GameCube Flipper Command Processor (CP) + Pixel Engine (PE)
// Supports:
//   - Full CP/PE MMIO registers (0xCC00_0000 & 0xCC00_1000), CP Ring FIFO pointers & status
//   - Full GX FIFO opcodes: NOP, LOAD_CP (0x08), LOAD_XF (0x10), LOAD_INDX_A..D (0x20..38),
//     CALL_DL (0x40 Display List DMA from MEM1), INVAL_VTX (0x48), LOAD_BP (0x61),
//     and Primitives (QUADS, QUADS2, TRIS, TRISTRIP, TRIFAN, LINES, LINESTRIP, POINTS)
//   - Full Commercial GameCube VCD_LO/HI + VAT_A/B/C[0..7] + ARRAY_BASE/STRIDE[0..15]
//     with DIRECT, INDEX8, INDEX16 attribute loading (U8/S8/U16/S16/F32 + fixed-point shifts)
//   - Backwards-compatible legacy 9-byte direct-screen mode when VCD has not been programmed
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
    // Internal BP Control Registers
    // -------------------------------------------------------------------------
    logic [23:0] r_genmode, r_scis_tl, r_scis_br, r_scis_off, r_zmode, r_blend;
    logic        r_scis_off_set;
    logic [23:0] r_copy_src, r_copy_size, r_copy_dst, r_copy_stride;
    logic [23:0] r_clear_ar, r_clear_gb, r_clear_z;
    // Authentic Flipper BP 0xFE (BPMEM_BP_MASK / GX_BP_REG_SSMASK) write-mask state
    // Stored in reset-free Distributed LUTRAM u_bp_shadow (reclaims 6,144 FFs)
    logic [255:0] bp_shadow_valid;
    logic [23:0]  bp_shadow_rdata;
    logic [23:0]  bp_mask;

    assign bp_z_enable     = r_zmode[0];
    assign bp_z_func       = r_zmode[3:1];
    assign bp_z_update     = r_zmode[4];
    assign bp_color_update = r_blend[3];
    assign bp_cull_mode    = r_genmode[15:14];
    // Authentic Flipper Scissor: 11-bit coordinates minus 2x BP_SCISSOR_OFFSET (0x59, typically 171*2 = 342).
    // If BP[59] has not been written yet but BP[20] uses Dolphin SDK's +342 coordinates, apply the default 342 offset.
    // Phase 19 / S4: Registered scissor outputs break Phase 18 #1 critical path (11.866 ns CP->EFB ST_TRI_SETUP!).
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
    // Helper Functions: Integer/Fixed -> IEEE-754 FP32 & Color Unpacking
    // -------------------------------------------------------------------------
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
        input logic [31:0] raw32 // bytes packed MSB-first: [31:24]=b0, [23:16]=b1, [15:8]=b2, [7:0]=b3
    );
        logic [15:0] h16;
        logic [23:0] c24;
        logic [7:0]  r, g, b, a;
        begin
            h16 = raw32[31:16];
            c24 = raw32[31:8];
            case (cfmt)
                3'd0: begin // RGB565 (2B)
                    r = {h16[15:11], h16[15:13]};
                    g = {h16[10:5],  h16[10:9]};
                    b = {h16[4:0],   h16[4:2]};
                    a = 8'hFF;
                end
                3'd1: begin // RGB8 (3B)
                    r = raw32[31:24]; g = raw32[23:16]; b = raw32[15:8]; a = 8'hFF;
                end
                3'd2: begin // RGBX8 (4B)
                    r = raw32[31:24]; g = raw32[23:16]; b = raw32[15:8]; a = 8'hFF;
                end
                3'd3: begin // RGBA4 (2B)
                    r = {h16[15:12], h16[15:12]};
                    g = {h16[11:8],  h16[11:8]};
                    b = {h16[7:4],   h16[7:4]};
                    a = {h16[3:0],   h16[3:0]};
                end
                3'd4: begin // RGBA6 (3B: 6666)
                    r = {c24[23:18], c24[23:22]};
                    g = {c24[17:12], c24[17:16]};
                    b = {c24[11:6],  c24[11:10]};
                    a = {c24[5:0],   c24[5:4]};
                end
                default: begin // 3'd5 RGBA8 (4B)
                    r = raw32[31:24]; g = raw32[23:16]; b = raw32[15:8]; a = raw32[7:0];
                end
            endcase
            decode_color_bytes = {r, g, b, a};
        end
    endfunction

    // Byte size of a component format (0=U8, 1=S8, 2=U16, 3=S16, 4=F32)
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

    // Authentic Flipper VAT_A[30] ByteDequant: only gates 8-bit formats (U8/S8); 16-bit (U16/S16) ALWAYS shifts!
    function automatic logic [4:0] dequant_shft(input logic byte_dequant, input logic [2:0] fmt, input logic [4:0] frac);
        dequant_shft = (byte_dequant || fmt[1]) ? frac : 5'd0;
    endfunction

    // -------------------------------------------------------------------------
    // Unified Byte Stream Source (Display List DMA > CP Ring FIFO > Direct WGP FIFO)
    // 32-byte indexed prefetch buffers for 4-beat 64-bit (ARLEN=3) MEM1 bursts!
    // -------------------------------------------------------------------------
    logic        dl_active;
    logic [24:0] dl_addr;
    logic [31:0] dl_rem;
    logic [7:0]  dl_buf [0:31];
    logic [4:0]  dl_rd_idx;
    logic [5:0]  dl_buf_cnt; // 0..32 valid bytes in dl_buf

    // Unlinked CP Ring FIFO DMA (active when GP_READ_EN=1, GP_LINK_EN=0, RPTR != WPTR)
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
    // Main Command Processor & Vertex Loader State Machine
    // -------------------------------------------------------------------------
    typedef enum logic [4:0] {
        P_OP,
        // LOAD_CP (1B reg + 4B val)
        P_CP_REG, P_CP_VAL,
        // LOAD_XF (2B len + 2B addr + (len+1)*4B)
        P_XF_HDR, P_XF_DATA,
        // LOAD_INDX_A..D (2B idx + 2B {len,addr} -> MEM1 DMA to XF)
        P_INDX_HDR, P_INDX_RD,
        // CALL_DL (4B addr + 4B size)
        P_DL_HDR,
        // LOAD_BP (4B: [31:24]=reg, [23:0]=val)
        P_BP_DATA,
        // Wait for XF + EFB drain before BP_COPY / BP_DRAW_DONE / BP_TOKEN
        P_WAIT_DRAIN,
        // Primitive Header (2B vertex count)
        P_PRIM_CNT,
        // Legacy 9-byte direct screen vertex
        P_LEG_VTX,
        // Commercial VCD/VAT Vertex Attribute Walker (attrs 0..20)
        P_VTX_NEXT_ATTR,
        P_VTX_READ_STREAM,  // Read direct bytes OR 1B/2B index from command stream
        P_VTX_IDX_FETCH,    // Read indexed attribute bytes from MEM1 array
        P_VTX_SEND_XF,      // Send decoded vertex to flipper_gx_xf
        P_VTX_WAIT_XF,      // Wait for transformed screen vertex from flipper_gx_xf
        P_CLIP_EVAL,        // 5-plane Sutherland-Hodgman clipper: write v0
        P_CLIP_INIT1,       // write v1
        P_CLIP_INIT2,       // write v2 & init plane loop
        P_CLIP_LOAD_A,      // read edge start vertex
        P_CLIP_LOAD_B,      // read edge end vertex
        P_CLIP_EDGE,        // test edge against sh_plane
        P_CLIP_WAIT,        // wait for XF edge intersection
        P_CLIP_EMIT_B,      // append inside B after OUT->IN intersection
        P_CLIP_NEXT,        // advance edge or plane
        P_CLIP_FAN0,        // read clipped poly[0]
        P_CLIP_FAN1,        // read clipped poly[1]
        P_CLIP_FAN_EMIT,    // fan clipped polygon into triangles
        P_TRI_EMIT,
        // Stream refill states (DL or Ring FIFO word fetch from MEM1)
        P_DL_REFILL,
        P_RING_REFILL
    } parse_st_t;

    parse_st_t pst, pst_ret;

    // Byte stream mux
    logic        strm_valid;
    logic [7:0]  strm_byte;
    logic        strm_pop;

    always_comb begin
        if (dl_active) begin
            strm_valid = (dl_buf_cnt != 6'd0);
            strm_byte  = dl_buf[dl_rd_idx];
        end else if (ring_buf_cnt != 6'd0) begin
            strm_valid = cp_cr[0];
            strm_byte  = ring_buf[ring_rd_idx];
        end else if (ring_has_data) begin
            strm_valid = 1'b0; // triggers P_RING_REFILL
            strm_byte  = 8'd0;
        end else begin
            strm_valid = fifo_valid;
            strm_byte  = fifo_byte;
        end
    end

    // Only accept WGP byte when not in DL/Ring mode and parser is actively consuming stream
    // Ensure state-changing commands (BP/XF/CP/INDX) never overtake an in-flight triangle in XF/EFB!
    // P11 fix: tex_busy is gated inside !strm_byte[7] so primitive opcodes never stall on texture fetches.
    logic        tri_vreg;
    wire hold_state_cmd = (pst == P_OP) && strm_valid &&
                          (strm_byte != GXC_NOP) && (strm_byte != GXC_CALL_DL) &&
                          !strm_byte[7] && (xf_busy || efb_busy || tri_vreg || tex_busy);

    wire parser_wants_byte =
        ((pst == P_OP) && !hold_state_cmd) || (pst == P_CP_REG) || (pst == P_CP_VAL) ||
        (pst == P_XF_HDR) || (pst == P_XF_DATA) || (pst == P_INDX_HDR) ||
        (pst == P_DL_HDR) || (pst == P_BP_DATA) || (pst == P_PRIM_CNT) ||
        (pst == P_LEG_VTX) || (pst == P_VTX_READ_STREAM);

    assign strm_pop   = parser_wants_byte && strm_valid;
    assign fifo_ready = strm_pop && !dl_active && (ring_buf_cnt == 6'd0) && !ring_has_data;

    // Parser working registers
    logic [7:0]  cur_cp_reg;
    logic [15:0] cur_xf_addr;
    logic [15:0] cur_xf_words;
    logic [1:0]  indx_arr_id; // 0..3 -> array 12..15
    logic [24:0] indx_mem_addr;
    logic [4:0]  indx_words_rem;
    logic [31:0] accum32;
    logic [31:0] dl_addr_tmp;
    logic [3:0]  bcnt;

    // Pending drain actions
    logic        pend_copy, pend_copy_xfb, pend_copy_clr, copy_wait_busy;
    logic        pend_finish, pend_token, pend_token_int;
    logic [15:0] pend_token_val;

    // Primitive state
    logic [2:0]  prim_type;
    logic [2:0]  prim_vat;
    logic [15:0] prim_rem;
    logic [15:0] prim_vidx;
    logic [71:0] leg_vtx_buf;

    // Commercial VCD/VAT per-vertex attribute decoder state
    logic [4:0]  attr_id;       // 0..20
    logic [1:0]  attr_mode;     // 0=none, 1=direct, 2=idx8, 3=idx16
    logic [5:0]  attr_nbytes;   // bytes to read from stream (direct/idx3) or MEM1 (indexed)
    logic [5:0]  attr_bcnt;
    logic [95:0] attr_buf;      // up to 12 bytes (3 x f32) MSB-first
    logic [15:0] attr_idx_val;
    logic [24:0] idx_fetch_addr;
    logic [5:0]  idx_bytes_rem;
    logic [5:0]  idx_bytes_got;
    logic [1:0]  idx_byte_off;

    gx_vtx_in_t  cur_vin;

    // Primitive assembly vertex ring (transformed screen vertices!)
    gx_vtx_out_t v_first, v_prev2, v_prev1;
    gx_tri_t     tri_reg;
    gx_vtx_out_t cl_a, cl_b, cl_c;
    gx_vtx_out_t q2_a, q2_b, q2_c;
    logic        q2_pend;

    // Compact 5-Plane Sutherland-Hodgman Polygon Buffer (16x gx_vtx_out_t distributed RAM, 2 banks x 8 verts)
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
                3'd0: vtx_in_plane = v.clip_in;                                                             // Near: cz + cw >= 0
                3'd1: vtx_in_plane = !v.cw[31] && (!v.cx[31] || (v.cx[30:0] <= w4[30:0]));                  // Left: cx >= -4*cw
                3'd2: vtx_in_plane = !v.cw[31] && ( v.cx[31] || (v.cx[30:0] <= w4[30:0]));                  // Right: cx <= +4*cw
                3'd3: vtx_in_plane = !v.cw[31] && (!v.cy[31] || (v.cy[30:0] <= w4[30:0]));                  // Bottom: cy >= -4*cw
                3'd4: vtx_in_plane = !v.cw[31] && ( v.cy[31] || (v.cy[30:0] <= w4[30:0]));                  // Top: cy <= +4*cw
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
        case (pst)
            P_CLIP_EVAL:   begin sh_we = 1'b1; sh_waddr = 4'd0; sh_wdata = cl_a; end
            P_CLIP_INIT1:  begin sh_we = 1'b1; sh_waddr = 4'd1; sh_wdata = cl_b; end
            P_CLIP_INIT2:  begin sh_we = 1'b1; sh_waddr = 4'd2; sh_wdata = cl_c; end
            P_CLIP_LOAD_A: begin sh_raddr = {sh_bank, sh_idx[2:0]}; end
            P_CLIP_LOAD_B: begin sh_raddr = {sh_bank, sh_nxt_idx[2:0]}; end
            P_CLIP_EDGE: begin
                if (sh_in_a && sh_in_b && (sh_out_cnt < 4'd8)) begin
                    sh_we    = 1'b1;
                    sh_waddr = {~sh_bank, sh_out_cnt[2:0]};
                    sh_wdata = cl_b;
                end
            end
            P_CLIP_WAIT: begin
                if (clip_resp_valid && (sh_out_cnt < 4'd8)) begin
                    sh_we    = 1'b1;
                    sh_waddr = {~sh_bank, sh_out_cnt[2:0]};
                    sh_wdata = clip_v_res;
                end
            end
            P_CLIP_EMIT_B: begin
                if (sh_out_cnt < 4'd8) begin
                    sh_we    = 1'b1;
                    sh_waddr = {~sh_bank, sh_out_cnt[2:0]};
                    sh_wdata = cl_b;
                end
            end
            P_CLIP_FAN0:     begin sh_raddr = {sh_bank, 3'd0}; end
            P_CLIP_FAN1:     begin sh_raddr = {sh_bank, 3'd1}; end
            P_CLIP_FAN_EMIT: begin sh_raddr = {sh_bank, sh_idx[2:0]}; end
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
        .we    (bp_we),
        .waddr (bp_reg),
        .wdata (bp_val),
        .raddr (accum32[23:16]),
        .rdata (bp_shadow_rdata)
    );

    assign tri_valid         = tri_vreg;
    assign tri_out           = tri_reg;
    assign dbg_cp_pst        = pst;
    assign dbg_dl_active     = dl_active;
    assign dbg_tri_vreg      = tri_vreg;
    assign dbg_cp_rptr       = cp_rptr_full;
    assign dbg_cp_wptr       = cp_wptr_full;
    assign dbg_pe_finish_cnt = pe_finish_cnt_r;
    assign dbg_cp_cr         = cp_cr[7:0];
    assign dbg_pe_icr        = pe_icr[3:0];
    assign dbg_pend_flags    = {pend_finish, pend_copy, pend_token};
    assign dbg_gx_tri_cnt    = gx_tri_cnt_r;
    assign dbg_gx_bp_cnt     = gx_bp_cnt_r;

    // CP Status Register: bit0=OVF, bit1=UDF, bit2=READ_IDLE, bit3=CMD_IDLE, bit4=BP_INT
    wire cp_is_idle = (pst == P_OP) && !dl_active && !ring_has_data && (ring_buf_cnt == 6'd0) && !fifo_valid && !xf_busy && !efb_busy && !tri_vreg && !gx_wr_outstanding;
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

    // Compute attribute mode & direct byte length for attr_id (0..20)
    wire [31:0] cur_va = vat_a[prim_vat];
    wire [31:0] cur_vb = vat_b[prim_vat];
    wire [31:0] cur_vc = vat_c[prim_vat];

    logic [1:0] next_amode;
    logic [5:0] next_abytes;
    logic [3:0] next_arr_idx;

    always_comb begin
        next_amode   = 2'd0;
        next_abytes  = 6'd0;
        next_arr_idx = 4'd0;
        case (attr_id)
            5'd0:  begin next_amode = {1'b0, vcd_lo[0]}; next_abytes = 6'd1; end // PNMTXIDX
            5'd1:  begin next_amode = {1'b0, vcd_lo[1]}; next_abytes = 6'd1; end // T0MIDX
            5'd2:  begin next_amode = {1'b0, vcd_lo[2]}; next_abytes = 6'd1; end // T1MIDX
            5'd3:  begin next_amode = {1'b0, vcd_lo[3]}; next_abytes = 6'd1; end // T2MIDX
            5'd4:  begin next_amode = {1'b0, vcd_lo[4]}; next_abytes = 6'd1; end // T3MIDX
            5'd5:  begin next_amode = {1'b0, vcd_lo[5]}; next_abytes = 6'd1; end // T4MIDX
            5'd6:  begin next_amode = {1'b0, vcd_lo[6]}; next_abytes = 6'd1; end // T5MIDX
            5'd7:  begin next_amode = {1'b0, vcd_lo[7]}; next_abytes = 6'd1; end // T6MIDX
            5'd8:  begin next_amode = {1'b0, vcd_lo[8]}; next_abytes = 6'd1; end // T7MIDX
            5'd9:  begin // POS (array 0)
                next_amode   = vcd_lo[10:9];
                next_abytes  = (cur_va[0] ? 6'd3 : 6'd2) * {2'd0, comp_bytes(cur_va[3:1])};
                next_arr_idx = 4'd0;
            end
            5'd10: begin // NRM (array 1)
                next_amode   = vcd_lo[12:11];
                // NRMCNT=0 -> 3 comps; NRMCNT=1 (NBT) -> 9 comps (up to 36B for F32)
                next_abytes  = (cur_va[9] ? 6'd9 : 6'd3) * {2'd0, comp_bytes(cur_va[12:10])};
                next_arr_idx = 4'd1;
            end
            5'd11: begin // CLR0 (array 2)
                next_amode   = vcd_lo[14:13];
                next_abytes  = {2'd0, color_bytes(cur_va[16:14])};
                next_arr_idx = 4'd2;
            end
            5'd12: begin // CLR1 (array 3)
                next_amode   = vcd_lo[16:15];
                next_abytes  = {2'd0, color_bytes(cur_va[20:18])};
                next_arr_idx = 4'd3;
            end
            5'd13: begin // TEX0 (array 4)
                next_amode   = vcd_hi[1:0];
                next_abytes  = (cur_va[21] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_va[24:22])};
                next_arr_idx = 4'd4;
            end
            5'd14: begin // TEX1 (array 5)
                next_amode   = vcd_hi[3:2];
                next_abytes  = (cur_vb[0] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_vb[3:1])};
                next_arr_idx = 4'd5;
            end
            5'd15: begin // TEX2 (array 6)
                next_amode   = vcd_hi[5:4];
                next_abytes  = (cur_vb[9] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_vb[12:10])};
                next_arr_idx = 4'd6;
            end
            5'd16: begin // TEX3 (array 7)
                next_amode   = vcd_hi[7:6];
                next_abytes  = (cur_vb[18] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_vb[21:19])};
                next_arr_idx = 4'd7;
            end
            5'd17: begin // TEX4 (array 8)
                next_amode   = vcd_hi[9:8];
                next_abytes  = (cur_vb[27] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_vb[30:28])};
                next_arr_idx = 4'd8;
            end
            5'd18: begin // TEX5 (array 9)
                next_amode   = vcd_hi[11:10];
                next_abytes  = (cur_vc[5] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_vc[8:6])};
                next_arr_idx = 4'd9;
            end
            5'd19: begin // TEX6 (array 10)
                next_amode   = vcd_hi[13:12];
                next_abytes  = (cur_vc[14] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_vc[17:15])};
                next_arr_idx = 4'd10;
            end
            5'd20: begin // TEX7 (array 11)
                next_amode   = vcd_hi[15:14];
                next_abytes  = (cur_vc[23] ? 6'd2 : 6'd1) * {2'd0, comp_bytes(cur_vc[26:24])};
                next_arr_idx = 4'd11;
            end
            default: ;
        endcase
    end

    // Helper: unpack collected `attr_buf` (left-aligned: first byte at [95:88]) into `cur_vin`
    logic [31:0] dec_c0;
    logic [7:0]  bp_id_w;
    logic [23:0] bp_val_w;
    logic [15:0] c0_16, c1_16, c2_16;
    logic [4:0]  n_shft;
    logic [24:0] next_rptr;
    logic [31:0] shifted_w;
    integer k;

    // Unpack attribute from MSB-aligned `abuf` (`attr_buf`)
    function automatic logic [31:0] unpack_comp(
        input logic [95:0] abuf,
        input logic [1:0]  cidx, // 0, 1, 2
        input logic [2:0]  fmt,
        input logic [4:0]  shft
    );
        logic [7:0]  b8;
        logic [15:0] h16;
        logic [31:0] w32;
        begin
            case (fmt)
                3'd0: begin // U8
                    b8 = (cidx == 2'd0) ? abuf[95:88] : (cidx == 2'd1) ? abuf[87:80] : abuf[79:72];
                    unpack_comp = fixed16_to_fp32({8'd0, b8}, 1'b0, shft);
                end
                3'd1: begin // S8
                    b8 = (cidx == 2'd0) ? abuf[95:88] : (cidx == 2'd1) ? abuf[87:80] : abuf[79:72];
                    unpack_comp = fixed16_to_fp32({{8{b8[7]}}, b8}, 1'b1, shft);
                end
                3'd2: begin // U16
                    h16 = (cidx == 2'd0) ? abuf[95:80] : (cidx == 2'd1) ? abuf[79:64] : abuf[63:48];
                    unpack_comp = fixed16_to_fp32(h16, 1'b0, shft);
                end
                3'd3: begin // S16
                    h16 = (cidx == 2'd0) ? abuf[95:80] : (cidx == 2'd1) ? abuf[79:64] : abuf[63:48];
                    unpack_comp = fixed16_to_fp32(h16, 1'b1, shft);
                end
                default: begin // F32
                    w32 = (cidx == 2'd0) ? abuf[95:64] : (cidx == 2'd1) ? abuf[63:32] : abuf[31:0];
                    unpack_comp = w32;
                end
            endcase
        end
    endfunction

    // Helper: pack a triangle from 3 screen vertices
    function automatic gx_tri_t make_tri(input gx_vtx_out_t a, input gx_vtx_out_t b, input gx_vtx_out_t c);
        gx_tri_t t;
        begin
            t.x0 = a.x; t.y0 = a.y; t.z0 = a.z; t.inv_w0 = a.inv_w;
            t.r0 = a.r; t.g0 = a.g; t.b0 = a.b; t.a0 = a.a;
            t.r0_1 = a.r1; t.g0_1 = a.g1; t.b0_1 = a.b1; t.a0_1 = a.a1;
            t.u0 = a.u; t.v0 = a.v;
            t.x1 = b.x; t.y1 = b.y; t.z1 = b.z; t.inv_w1 = b.inv_w;
            t.r1 = b.r; t.g1 = b.g; t.b1 = b.b; t.a1 = b.a;
            t.r1_1 = b.r1; t.g1_1 = b.g1; t.b1_1 = b.b1; t.a1_1 = b.a1;
            t.u1 = b.u; t.v1 = b.v;
            t.x2 = c.x; t.y2 = c.y; t.z2 = c.z; t.inv_w2 = c.inv_w;
            t.r2 = c.r; t.g2 = c.g; t.b2 = c.b; t.a2 = c.a;
            t.r2_1 = c.r1; t.g2_1 = c.g1; t.b2_1 = c.b1; t.a2_1 = c.a1;
            t.u2 = c.u; t.v2 = c.v;
            make_tri = t;
        end
    endfunction

    // Left-align `attr_buf` given total bytes shifted in (`nb`)
    logic [95:0] abuf_aligned;
    logic [3:0]  abuf_len;
    logic [7:0]  cur_byte;

    // Reset-free 32-byte prefetch line storage for Display List & CP Ring FIFO
    always_ff @(posedge clk) begin
        if (pst == P_DL_REFILL) begin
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
        if (pst == P_RING_REFILL) begin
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
            cp_cr           <= 16'h0011; // GP_LINK_EN=1, GP_READ_EN=1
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

            cp_matidx_a    <= 32'h3CF3_CF00; // pos=0, tex0..3=60 (GX_IDENTITY)
            cp_matidx_b    <= 32'h00F3_CF3C; // tex4..7=60 (GX_IDENTITY)
            vcd_lo         <= 32'd0;
            vcd_hi         <= 32'd0;
            vcd_programmed <= 1'b0;
            for (k = 0; k < 8; k = k + 1) begin
                vat_a[k] <= 32'd0; vat_b[k] <= 32'd0; vat_c[k] <= 32'd0;
            end
            for (k = 0; k < 16; k = k + 1) begin
                array_base[k] <= 32'd0; array_stride[k] <= 32'd0;
            end

            r_genmode     <= 24'd0;
            r_scis_tl     <= 24'd0;
            r_scis_br     <= {2'd0, 10'd639, 2'd0, 10'd479};
            r_scis_off    <= 24'd0;
            r_scis_off_set <= 1'b0;
            r_zmode       <= 24'h00_0017;
            r_blend       <= 24'h00_0018; // col_upd=1, alpha_upd=1 (matches flipper_gx_efb reset)
            r_copy_src    <= 24'd0;
            r_copy_size   <= {4'd0, 10'd479, 10'd639};
            r_copy_dst    <= 24'd0;
            r_copy_stride <= 24'd40;
            r_clear_ar      <= 24'h00_FF00;
            r_clear_gb      <= 24'h00_0000;
            r_clear_z       <= 24'hFF_FFFF;
            bp_shadow_valid <= 256'd0;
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

            pst <= P_OP; pst_ret <= P_OP;
            cur_cp_reg <= 8'd0; cur_xf_addr <= 16'd0; cur_xf_words <= 16'd0;
            indx_arr_id <= 2'd0; indx_mem_addr <= 25'd0; indx_words_rem <= 5'd0;
            accum32 <= 32'd0; dl_addr_tmp <= 32'd0; bcnt <= 4'd0;
            pend_copy <= 1'b0; pend_copy_xfb <= 1'b0; pend_copy_clr <= 1'b0; copy_wait_busy <= 1'b0;
            pend_finish <= 1'b0; pend_token <= 1'b0; pend_token_int <= 1'b0; pend_token_val <= 16'd0;

            prim_type <= 3'd0; prim_vat <= 3'd0; prim_rem <= 16'd0; prim_vidx <= 16'd0;
            leg_vtx_buf <= 72'd0;
            attr_id <= 5'd0; attr_mode <= 2'd0; attr_nbytes <= 6'd0; attr_bcnt <= 6'd0;
            attr_buf <= 96'd0; attr_idx_val <= 16'd0;
            idx_fetch_addr <= 25'd0; idx_bytes_rem <= 6'd0; idx_bytes_got <= 6'd0; idx_byte_off <= 2'd0;
            cur_vin <= '0;
            v_first <= '0; v_prev2 <= '0; v_prev1 <= '0;
            tri_reg <= '0; tri_vreg <= 1'b0;
            cl_a <= '0; cl_b <= '0; cl_c <= '0;
            q2_a <= '0; q2_b <= '0; q2_c <= '0; q2_pend <= 1'b0;
            sh_bank <= 1'b0; sh_in_cnt <= 4'd0; sh_out_cnt <= 4'd0; sh_idx <= 4'd0;
            sh_plane <= 3'd0; sh_emit_b <= 1'b0;
        end else begin
            copy_start    <= 1'b0;
            xf_we         <= 1'b0;
            bp_we         <= 1'b0;
            vtx_in_valid   <= 1'b0;
            vtx_out_ready  <= 1'b0;
            clip_req_valid <= 1'b0;

            // Drain any orphaned XF output vertex (e.g., after CP_FIFO_RPTR reset mid-primitive)
            // so vout_valid_reg=1 -> xf_busy=1 never deadlocks hold_state_cmd, P_WAIT_DRAIN, or P_VTX_SEND_XF!
            if ((pst != P_VTX_WAIT_XF) && vtx_out_valid && !vtx_out_ready)
                vtx_out_ready <= 1'b1;

            if (tri_vreg && tri_ready) begin
                tri_vreg     <= 1'b0;
                gx_tri_cnt_r <= gx_tri_cnt_r + 32'd1;
            end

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

            // MMIO Writes (CP + PE) — hardware 32-byte alignment (& 16'hFFE0) matches Flipper & flipper_pi.sv!
            if (cp_mmio_req && cp_mmio_we) begin
                case (cp_mmio_off[7:0])
                    8'h02: begin
                        // Pause/resume GP_READ_EN losslessly without discarding buffered ring_buf bytes
                        cp_cr <= cp_mmio_wdata;
                    end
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
                        // Explicit CP_FIFO_RPTR write resets parser cleanly to P_OP
                        ring_buf_cnt <= 6'd0;
                        ring_rd_idx  <= 5'd0;
                        dl_active    <= 1'b0;
                        dl_rem       <= 32'd0;
                        dl_buf_cnt   <= 6'd0;
                        dl_rd_idx    <= 5'd0;
                        q2_pend      <= 1'b0;
                        bcnt         <= 4'd0;
                        prim_rem     <= 16'd0;
                        bp_mask      <= 24'hFF_FFFF;
                        if (pst == P_RING_REFILL || pst == P_DL_REFILL ||
                            pst == P_INDX_RD     || pst == P_VTX_IDX_FETCH)
                            ring_refill_abort <= 1'b1;
                        else
                            pst <= P_OP;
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

            // Automatic Display List or Ring FIFO Refill interception when parser needs a byte
            if (cp_rptr_wr) begin
                // Let CP_FIFO_RPTR write take priority cleanly without starting a new refill
            end else if (parser_wants_byte && dl_active && (dl_buf_cnt == 6'd0) && (dl_rem != 32'd0)) begin
                logic use_dl_burst;
                use_dl_burst = mem_rd_burst_cap && (dl_addr[4:0] == 5'd0) && (dl_rem >= 32'd32);
                mem_rd_req      <= 1'b1;
                mem_rd_addr     <= dl_addr;
                mem_rd_burst    <= use_dl_burst;
                refill_is_burst <= use_dl_burst;
                pst_ret         <= pst;
                pst             <= P_DL_REFILL;
            end else if (parser_wants_byte && !dl_active && (ring_buf_cnt == 6'd0) && ring_has_data) begin
                logic use_ring_burst;
                use_ring_burst = mem_rd_burst_cap && (cp_rptr_full[4:0] == 5'd0) && (cp_rw_dist >= 25'd32);
                mem_rd_req      <= 1'b1;
                mem_rd_addr     <= cp_rptr_full;
                mem_rd_burst    <= use_ring_burst;
                refill_is_burst <= use_ring_burst;
                pst_ret         <= pst;
                pst             <= P_RING_REFILL;
            end else begin
                // Main Parser FSM
                case (pst)
                    P_DL_REFILL: begin
                        if (mem_rd_ready) begin
                            mem_rd_req   <= 1'b0;
                            mem_rd_burst <= 1'b0;
                            if (ring_refill_abort || cp_rptr_wr) begin
                                ring_refill_abort <= 1'b0;
                                pst               <= P_OP;
                            end else begin
                                dl_rd_idx  <= 5'd0;
                                dl_buf_cnt <= refill_is_burst ? 6'd32 : 6'd4;
                                dl_addr    <= dl_addr + (refill_is_burst ? 25'd32 : 25'd4);
                                pst        <= pst_ret;
                            end
                        end
                    end

                    P_RING_REFILL: begin
                        if (mem_rd_ready) begin
                            mem_rd_req   <= 1'b0;
                            mem_rd_burst <= 1'b0;
                            if (ring_refill_abort || cp_rptr_wr) begin
                                ring_refill_abort <= 1'b0;
                                pst               <= P_OP;
                            end else begin
                                ring_rd_idx  <= 5'd0;
                                ring_buf_cnt <= refill_is_burst ? 6'd32 : 6'd4;
                                next_rptr    = cp_rptr_full + (refill_is_burst ? 25'd32 : 25'd4);
                                if (next_rptr >= (cp_end_full + 25'd32)) next_rptr = cp_base_full;
                                cp_fifo_rptr_lo <= next_rptr[15:0];
                                cp_fifo_rptr_hi <= {7'd0, next_rptr[24:16]};
                                pst             <= pst_ret;
                            end
                        end
                    end

                    P_OP: begin
                        if (strm_valid && !hold_state_cmd) begin
                            if (strm_byte == GXC_NOP || strm_byte == GXC_INVAL_VTX) begin
                                pst <= P_OP;
                            end else if (strm_byte == GXC_LOAD_CP) begin
                                pst <= P_CP_REG;
                            end else if (strm_byte == GXC_LOAD_XF) begin
                                bcnt <= 4'd0; accum32 <= 32'd0;
                                pst  <= P_XF_HDR;
                            end else if (strm_byte == GXC_LOAD_INDX_A || strm_byte == GXC_LOAD_INDX_B ||
                                         strm_byte == GXC_LOAD_INDX_C || strm_byte == GXC_LOAD_INDX_D) begin
                                indx_arr_id <= strm_byte[4:3]; // 0x20->0(12), 0x28->1(13), 0x30->2(14), 0x38->3(15)
                                bcnt <= 4'd0; accum32 <= 32'd0;
                                pst  <= P_INDX_HDR;
                            end else if (strm_byte == GXC_CALL_DL) begin
                                bcnt <= 4'd0; accum32 <= 32'd0;
                                pst  <= P_DL_HDR;
                            end else if (strm_byte == GXC_LOAD_BP) begin
                                bcnt <= 4'd0; accum32 <= 32'd0;
                                pst  <= P_BP_DATA;
                            end else if (strm_byte[7]) begin
                                prim_type        <= strm_byte[5:3];
                                prim_vat         <= strm_byte[2:0];
                                bcnt             <= 4'd0;
                                accum32          <= 32'd0;
                                pst              <= P_PRIM_CNT;
                            end
                        end
                    end

                    // ---- LOAD_CP (0x08) ----
                    P_CP_REG: begin
                        if (strm_valid) begin
                            cur_cp_reg <= strm_byte;
                            bcnt       <= 4'd0;
                            accum32    <= 32'd0;
                            pst        <= P_CP_VAL;
                        end
                    end

                    P_CP_VAL: begin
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
                                pst <= P_OP;
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    // ---- LOAD_XF (0x10) ----
                    P_XF_HDR: begin
                        if (strm_valid) begin
                            accum32 <= {accum32[23:0], strm_byte};
                            if (bcnt == 4'd3) begin
                                cur_xf_words <= {12'd0, accum32[11:8]} + 16'd1; // 4-bit length - 1 (max 16 words)
                                cur_xf_addr  <= {accum32[7:0], strm_byte};
                                bcnt         <= 4'd0;
                                accum32      <= 32'd0;
                                pst          <= P_XF_DATA;
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    P_XF_DATA: begin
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
                                    pst <= P_OP;
                                else
                                    cur_xf_words <= cur_xf_words - 16'd1;
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    // ---- LOAD_INDX_A..D (0x20..0x38) ----
                    P_INDX_HDR: begin
                        if (strm_valid) begin
                            accum32 <= {accum32[23:0], strm_byte};
                            if (bcnt == 4'd3) begin
                                logic [15:0] i_idx;
                                logic [15:0] i_dst;
                                i_idx = accum32[23:8];
                                i_dst = {accum32[7:0], strm_byte};
                                indx_words_rem <= {1'b0, i_dst[15:12]} + 5'd1;
                                cur_xf_addr    <= {4'd0, i_dst[11:0]};
                                indx_mem_addr  <= array_base[{2'b11, indx_arr_id}][24:0] +
                                                  (25'(i_idx) * 25'(array_stride[{2'b11, indx_arr_id}][15:0]));
                                mem_rd_req     <= 1'b1;
                                mem_rd_burst   <= 1'b0;
                                mem_rd_addr    <= array_base[{2'b11, indx_arr_id}][24:0] +
                                                  (25'(i_idx) * 25'(array_stride[{2'b11, indx_arr_id}][15:0]));
                                pst            <= P_INDX_RD;
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    P_INDX_RD: begin
                        if (mem_rd_ready) begin
                            if (ring_refill_abort || cp_rptr_wr) begin
                                mem_rd_req        <= 1'b0;
                                ring_refill_abort <= 1'b0;
                                pst               <= P_OP;
                            end else begin
                            xf_we       <= 1'b1;
                            xf_addr     <= cur_xf_addr;
                            xf_wdata    <= mem_rd_rdata;
                            cur_xf_addr <= cur_xf_addr + 16'd1;
                            if (indx_words_rem <= 5'd1) begin
                                mem_rd_req <= 1'b0;
                                pst        <= P_OP;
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
                    P_DL_HDR: begin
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
                                pst <= P_OP;
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    // ---- LOAD_BP (0x61) ----
                    P_BP_DATA: begin
                        if (strm_valid) begin
                            accum32 <= {accum32[23:0], strm_byte};
                            if (bcnt == 4'd3) begin
                                logic [23:0] bp_old_w;
                                logic [23:0] bp_merged_w;
                                bp_id_w  = accum32[23:16];
                                bp_val_w = {accum32[15:0], strm_byte};
                                if (bp_id_w == 8'hFE) begin
                                    // BPMEM_BP_MASK: applies ONLY to the immediately following non-0xFE BP write
                                    bp_mask <= bp_val_w;
                                    pst     <= P_OP;
                                end else begin
                                    if (bp_shadow_valid[bp_id_w]) begin
                                        bp_old_w = bp_shadow_rdata;
                                    end else begin
                                        case (bp_id_w)
                                            BP_GENMODE:    bp_old_w = r_genmode;
                                            BP_SCISSOR_TL: bp_old_w = r_scis_tl;
                                            BP_SCISSOR_BR: bp_old_w = r_scis_br;
                                            BP_ZMODE:      bp_old_w = r_zmode;
                                            BP_BLEND:      bp_old_w = r_blend;
                                            8'h43:         bp_old_w = 24'h00_0040; // PE_CONTROL: zcomp_before_tex=1
                                            8'hF3:         bp_old_w = 24'h3F_0000; // TEV_ALPHAFUNC: ALWAYS
                                            8'hF6, 8'hF8, 8'hFA, 8'hFC: bp_old_w = 24'h00_0004;
                                            8'hF7, 8'hF9, 8'hFB, 8'hFD: bp_old_w = 24'h00_000E;
                                            default:       bp_old_w = 24'd0;
                                        endcase
                                    end
                                    bp_merged_w = (bp_mask == 24'hFF_FFFF) ? bp_val_w
                                                  : ((bp_old_w & ~bp_mask) | (bp_val_w & bp_mask));
                                    bp_shadow_valid[bp_id_w] <= 1'b1;
                                    bp_mask                  <= 24'hFF_FFFF;

                                    // Broadcast EVERY merged BP write to XF / TEX / TEV / EFB!
                                    bp_we       <= 1'b1;
                                    bp_reg      <= bp_id_w;
                                    bp_val      <= bp_merged_w;
                                    gx_bp_cnt_r <= gx_bp_cnt_r + 32'd1;

                                    case (bp_id_w)
                                        BP_GENMODE:     r_genmode     <= bp_merged_w;
                                        BP_SCISSOR_TL:  r_scis_tl     <= bp_merged_w;
                                        BP_SCISSOR_BR:  r_scis_br     <= bp_merged_w;
                                        8'h59:          begin r_scis_off <= bp_merged_w; r_scis_off_set <= 1'b1; end
                                        BP_ZMODE:       r_zmode       <= bp_merged_w;
                                        BP_BLEND:       r_blend       <= bp_merged_w;
                                        BP_COPY_SRC:    r_copy_src    <= bp_merged_w;
                                        BP_COPY_SIZE:   r_copy_size   <= bp_merged_w;
                                        BP_COPY_DST:    r_copy_dst    <= bp_merged_w;
                                        BP_COPY_STRIDE: r_copy_stride <= bp_merged_w;
                                        BP_CLEAR_AR:    r_clear_ar    <= bp_merged_w;
                                        BP_CLEAR_GB:    r_clear_gb    <= bp_merged_w;
                                        BP_CLEAR_Z:     r_clear_z     <= bp_merged_w;
                                        BP_DRAW_DONE: begin
                                            pend_finish <= 1'b1;
                                            pst         <= P_WAIT_DRAIN;
                                        end
                                        BP_TOKEN: begin
                                            pend_token     <= 1'b1;
                                            pend_token_int <= 1'b0;
                                            pend_token_val <= bp_merged_w[15:0];
                                            pst            <= P_WAIT_DRAIN;
                                        end
                                        BP_TOKEN_INT: begin
                                            pend_token     <= 1'b1;
                                            pend_token_int <= 1'b1;
                                            pend_token_val <= bp_merged_w[15:0];
                                            pst            <= P_WAIT_DRAIN;
                                        end
                                        BP_COPY: begin
                                            pend_copy     <= 1'b1;
                                            pend_copy_xfb <= bp_merged_w[14];
                                            pend_copy_clr <= bp_merged_w[11];
                                            pst           <= P_WAIT_DRAIN;
                                        end
                                        default: ;
                                    endcase
                                    if (bp_id_w != BP_DRAW_DONE && bp_id_w != BP_TOKEN &&
                                        bp_id_w != BP_TOKEN_INT && bp_id_w != BP_COPY)
                                        pst <= P_OP;
                                end
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    P_WAIT_DRAIN: begin
                        if (copy_wait_busy) begin
                            copy_wait_busy <= 1'b0;
                        end else if (!xf_busy && !efb_busy && !tri_vreg && !tex_busy && !gx_wr_outstanding) begin
                            if (pend_copy) begin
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
                                pst <= P_OP;
                            end
                        end
                    end

                    // ---- Primitive Header (2B Vertex Count) ----
                    P_PRIM_CNT: begin
                        if (strm_valid) begin
                            accum32 <= {accum32[23:0], strm_byte};
                            if (bcnt == 4'd1) begin
                                prim_rem  <= {accum32[7:0], strm_byte};
                                prim_vidx <= 16'd0;
                                bcnt      <= 4'd0;
                                if ({accum32[7:0], strm_byte} == 16'd0) begin
                                    pst <= P_OP;
                                end else if (!vcd_programmed) begin
                                    pst <= P_LEG_VTX;
                                end else begin
                                    // Initialize commercial vertex defaults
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
                                    attr_id               <= 5'd0;
                                    pst                   <= P_VTX_NEXT_ATTR;
                                end
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    // ---- Phase-1 Legacy 9-Byte Direct Screen Vertex ----
                    P_LEG_VTX: begin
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
                                pst                   <= P_VTX_SEND_XF;
                            end else begin
                                bcnt <= bcnt + 4'd1;
                            end
                        end
                    end

                    // ---- Commercial VCD/VAT Vertex Attribute Walker ----
                    P_VTX_NEXT_ATTR: begin
                        if (attr_id > 5'd20) begin
                            pst <= P_VTX_SEND_XF;
                        end else if (next_amode == 2'd0) begin
                            attr_id <= attr_id + 5'd1;
                        end else begin
                            attr_mode   <= next_amode;
                            if (next_amode == 2'd1) begin
                                attr_nbytes <= next_abytes;
                            end else if (attr_id == 5'd10 && cur_va[9] && cur_va[31]) begin
                                // NormalIndex3: 3 indices in stream (3B for INDEX8, 6B for INDEX16)
                                attr_nbytes <= (next_amode == 2'd2) ? 6'd3 : 6'd6;
                            end else begin
                                attr_nbytes <= (next_amode == 2'd2) ? 6'd1 : 6'd2;
                            end
                            attr_bcnt   <= 6'd0;
                            attr_buf    <= 96'd0;
                            pst         <= P_VTX_READ_STREAM;
                        end
                    end

                    P_VTX_READ_STREAM: begin
                        if (strm_valid) begin
                            // Capture first 12 bytes into attr_buf; drain remaining NBT B/T bytes cleanly
                            if (attr_bcnt < 6'd12)
                                attr_buf <= {attr_buf[87:0], strm_byte};
                            if (attr_bcnt + 6'd1 >= attr_nbytes) begin
                                logic [95:0] raw_in;
                                logic [5:0]  cap_bytes;
                                raw_in    = (attr_bcnt < 6'd12) ? {attr_buf[87:0], strm_byte} : attr_buf;
                                cap_bytes = (attr_nbytes > 6'd12) ? 6'd12 : attr_nbytes;
                                if (attr_mode == 2'd1) begin
                                    // Direct bytes ready -> left-align to bit 95!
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
                                        5'd9: begin // POS
                                            if (!xf_vp_loaded && cur_va[3:1] == 3'd3) begin
                                                // Screen-space direct bypass (when XF Viewport not loaded yet)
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
                                        5'd10: begin // NRM (S8 shft=6, S16 shft=14, F32 shft=0)
                                            n_shft = (cur_va[12:10] == 3'd1) ? 5'd6 : (cur_va[12:10] == 3'd3) ? 5'd14 : 5'd0;
                                            cur_vin.nrm_x <= unpack_comp(abuf_aligned, 2'd0, cur_va[12:10], n_shft);
                                            cur_vin.nrm_y <= unpack_comp(abuf_aligned, 2'd1, cur_va[12:10], n_shft);
                                            cur_vin.nrm_z <= unpack_comp(abuf_aligned, 2'd2, cur_va[12:10], n_shft);
                                        end
                                        5'd11: begin // CLR0
                                            dec_c0 = decode_color_bytes(cur_va[16:14], abuf_aligned[95:64]);
                                            cur_vin.r <= dec_c0[31:24]; cur_vin.g <= dec_c0[23:16];
                                            cur_vin.b <= dec_c0[15:8];  cur_vin.a <= dec_c0[7:0];
                                        end
                                        5'd12: begin // CLR1
                                            dec_c0 = decode_color_bytes(cur_va[20:18], abuf_aligned[95:64]);
                                            cur_vin.r1 <= dec_c0[31:24]; cur_vin.g1 <= dec_c0[23:16];
                                            cur_vin.b1 <= dec_c0[15:8];  cur_vin.a1 <= dec_c0[7:0];
                                        end
                                        5'd13: begin // TEX0
                                            cur_vin.tex_u[0] <= unpack_comp(abuf_aligned, 2'd0, cur_va[24:22], dequant_shft(cur_va[30], cur_va[24:22], cur_va[29:25]));
                                            cur_vin.tex_v[0] <= cur_va[21] ? unpack_comp(abuf_aligned, 2'd1, cur_va[24:22], dequant_shft(cur_va[30], cur_va[24:22], cur_va[29:25])) : 32'd0;
                                        end
                                        5'd14: begin // TEX1
                                            cur_vin.tex_u[1] <= unpack_comp(abuf_aligned, 2'd0, cur_vb[3:1], dequant_shft(cur_va[30], cur_vb[3:1], cur_vb[8:4]));
                                            cur_vin.tex_v[1] <= cur_vb[0] ? unpack_comp(abuf_aligned, 2'd1, cur_vb[3:1], dequant_shft(cur_va[30], cur_vb[3:1], cur_vb[8:4])) : 32'd0;
                                        end
                                        5'd15: begin // TEX2
                                            cur_vin.tex_u[2] <= unpack_comp(abuf_aligned, 2'd0, cur_vb[12:10], dequant_shft(cur_va[30], cur_vb[12:10], cur_vb[17:13]));
                                            cur_vin.tex_v[2] <= cur_vb[9] ? unpack_comp(abuf_aligned, 2'd1, cur_vb[12:10], dequant_shft(cur_va[30], cur_vb[12:10], cur_vb[17:13])) : 32'd0;
                                        end
                                        5'd16: begin // TEX3
                                            cur_vin.tex_u[3] <= unpack_comp(abuf_aligned, 2'd0, cur_vb[21:19], dequant_shft(cur_va[30], cur_vb[21:19], cur_vb[26:22]));
                                            cur_vin.tex_v[3] <= cur_vb[18] ? unpack_comp(abuf_aligned, 2'd1, cur_vb[21:19], dequant_shft(cur_va[30], cur_vb[21:19], cur_vb[26:22])) : 32'd0;
                                        end
                                        5'd17: begin // TEX4
                                            cur_vin.tex_u[4] <= unpack_comp(abuf_aligned, 2'd0, cur_vb[30:28], dequant_shft(cur_va[30], cur_vb[30:28], cur_vc[4:0]));
                                            cur_vin.tex_v[4] <= cur_vb[27] ? unpack_comp(abuf_aligned, 2'd1, cur_vb[30:28], dequant_shft(cur_va[30], cur_vb[30:28], cur_vc[4:0])) : 32'd0;
                                        end
                                        5'd18: begin // TEX5
                                            cur_vin.tex_u[5] <= unpack_comp(abuf_aligned, 2'd0, cur_vc[8:6], dequant_shft(cur_va[30], cur_vc[8:6], cur_vc[13:9]));
                                            cur_vin.tex_v[5] <= cur_vc[5] ? unpack_comp(abuf_aligned, 2'd1, cur_vc[8:6], dequant_shft(cur_va[30], cur_vc[8:6], cur_vc[13:9])) : 32'd0;
                                        end
                                        5'd19: begin // TEX6
                                            cur_vin.tex_u[6] <= unpack_comp(abuf_aligned, 2'd0, cur_vc[17:15], dequant_shft(cur_va[30], cur_vc[17:15], cur_vc[22:18]));
                                            cur_vin.tex_v[6] <= cur_vc[14] ? unpack_comp(abuf_aligned, 2'd1, cur_vc[17:15], dequant_shft(cur_va[30], cur_vc[17:15], cur_vc[22:18])) : 32'd0;
                                        end
                                        5'd20: begin // TEX7
                                            cur_vin.tex_u[7] <= unpack_comp(abuf_aligned, 2'd0, cur_vc[26:24], dequant_shft(cur_va[30], cur_vc[26:24], cur_vc[31:27]));
                                            cur_vin.tex_v[7] <= cur_vc[23] ? unpack_comp(abuf_aligned, 2'd1, cur_vc[26:24], dequant_shft(cur_va[30], cur_vc[26:24], cur_vc[31:27])) : 32'd0;
                                        end
                                        default: ;
                                    endcase
                                    attr_id <= attr_id + 5'd1;
                                    pst     <= P_VTX_NEXT_ATTR;
                                end else begin
                                    // INDEX8 or INDEX16 -> fetch from MEM1 array!
                                    if (attr_id >= 5'd9 && attr_id <= 5'd20) begin
                                        logic [15:0] v_idx;
                                        logic [24:0] a_byte_addr;
                                        logic [5:0]  fetch_nbytes;
                                        if (attr_id == 5'd10 && cur_va[9] && cur_va[31]) begin
                                            // NormalIndex3: extract 1st of the 3 indices (N)
                                            v_idx = (attr_mode == 2'd2) ? {8'd0, raw_in[23:16]} : raw_in[47:32];
                                        end else begin
                                            v_idx = (attr_mode == 2'd2) ? {8'd0, raw_in[7:0]} : raw_in[15:0];
                                        end
                                        // For NRM (including NBT), fetch only the 3 N components (<= 12B)
                                        fetch_nbytes = (attr_id == 5'd10) ? (6'd3 * {2'd0, comp_bytes(cur_va[12:10])}) : next_abytes;
                                        a_byte_addr  = array_base[next_arr_idx][24:0] +
                                                       (25'(v_idx) * 25'(array_stride[next_arr_idx][15:0]));
                                        idx_fetch_addr <= {a_byte_addr[24:2], 2'b00};
                                        idx_byte_off   <= a_byte_addr[1:0];
                                        idx_bytes_rem  <= fetch_nbytes;
                                        idx_bytes_got  <= 6'd0;
                                        attr_nbytes    <= fetch_nbytes;
                                        attr_buf       <= 96'd0;
                                        mem_rd_req     <= 1'b1;
                                        mem_rd_burst   <= 1'b0;
                                        mem_rd_addr    <= {a_byte_addr[24:2], 2'b00};
                                        pst            <= P_VTX_IDX_FETCH;
                                    end else begin
                                        attr_id <= attr_id + 5'd1;
                                        pst     <= P_VTX_NEXT_ATTR;
                                    end
                                end
                            end else begin
                                attr_bcnt <= attr_bcnt + 6'd1;
                            end
                        end
                    end

                    // Indexed Vertex Array Byte Fetcher (handles any alignment & 1..12B sizes!)
                    P_VTX_IDX_FETCH: begin
                        if (mem_rd_ready) begin
                            if (ring_refill_abort || cp_rptr_wr) begin
                                mem_rd_req        <= 1'b0;
                                ring_refill_abort <= 1'b0;
                                pst               <= P_OP;
                            end else begin
                            logic [95:0] nb_buf;
                            logic [5:0]  rem_n;
                            logic [2:0]  avail_b, take_b;
                            nb_buf  = attr_buf;
                            rem_n   = idx_bytes_rem;
                            avail_b = 3'd4 - {1'b0, idx_byte_off};
                            take_b  = (rem_n < {3'd0, avail_b}) ? rem_n[2:0] : avail_b;
                            // Shift selected bytes from big-endian word into attr_buf
                            shifted_w = mem_rd_rdata << (idx_byte_off * 8);
                            for (k = 0; k < 4; k = k + 1) begin
                                if (k < take_b) begin
                                    nb_buf = {nb_buf[87:0], shifted_w[31:24]};
                                    shifted_w = {shifted_w[23:0], 8'd0};
                                end
                            end
                            attr_buf <= nb_buf;
                            if (rem_n <= {3'd0, take_b}) begin
                                mem_rd_req <= 1'b0;
                                // Left-align & decode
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
                                attr_id <= attr_id + 5'd1;
                                pst     <= P_VTX_NEXT_ATTR;
                            end else begin
                                idx_bytes_rem  <= rem_n - {3'd0, take_b};
                                idx_byte_off   <= 2'd0;
                                idx_fetch_addr <= idx_fetch_addr + 25'd4;
                                mem_rd_addr    <= idx_fetch_addr + 25'd4;
                                mem_rd_req     <= 1'b1;
                            end
                            end
                        end
                    end

                    // ---- Send Vertex to XF ----
                    P_VTX_SEND_XF: begin
                        if (vtx_in_ready) begin
                            vtx_in       <= cur_vin;
                            vtx_in_valid <= 1'b1;
                            pst          <= P_VTX_WAIT_XF;
                        end
                    end

                    // ---- Receive Transformed Vertex, Assemble Primitives & Near-Plane Clip ----
                    P_VTX_WAIT_XF: begin
                        if (vtx_out_valid && !tri_vreg) begin
                            vtx_out_ready <= 1'b1;
                            pst           <= P_TRI_EMIT;
                            case (prim_type)
                                GX_PRIM_TRIS: begin
                                    if (prim_vidx % 3 == 0)      v_prev2 <= vtx_out;
                                    else if (prim_vidx % 3 == 1) v_prev1 <= vtx_out;
                                    else if (vtx_fast_in(v_prev2) && vtx_fast_in(v_prev1) && vtx_fast_in(vtx_out)) begin
                                        tri_reg  <= make_tri(v_prev2, v_prev1, vtx_out);
                                        tri_vreg <= 1'b1;
                                    end else if (v_prev2.clip_in || v_prev1.clip_in || vtx_out.clip_in) begin
                                        cl_a <= v_prev2; cl_b <= v_prev1; cl_c <= vtx_out;
                                        pst  <= P_CLIP_EVAL;
                                    end
                                end
                                GX_PRIM_TRISTRIP: begin
                                    if (prim_vidx == 16'd0)      v_prev2 <= vtx_out;
                                    else if (prim_vidx == 16'd1) v_prev1 <= vtx_out;
                                    else begin
                                        if (vtx_fast_in(v_prev2) && vtx_fast_in(v_prev1) && vtx_fast_in(vtx_out)) begin
                                            tri_reg  <= (prim_vidx[0] == 1'b0) ? make_tri(v_prev2, v_prev1, vtx_out)
                                                                               : make_tri(v_prev1, v_prev2, vtx_out);
                                            tri_vreg <= 1'b1;
                                        end else if (v_prev2.clip_in || v_prev1.clip_in || vtx_out.clip_in) begin
                                            cl_a <= (prim_vidx[0] == 1'b0) ? v_prev2 : v_prev1;
                                            cl_b <= (prim_vidx[0] == 1'b0) ? v_prev1 : v_prev2;
                                            cl_c <= vtx_out;
                                            pst  <= P_CLIP_EVAL;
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
                                            tri_reg  <= make_tri(v_first, v_prev1, vtx_out);
                                            tri_vreg <= 1'b1;
                                        end else if (v_first.clip_in || v_prev1.clip_in || vtx_out.clip_in) begin
                                            cl_a <= v_first; cl_b <= v_prev1; cl_c <= vtx_out;
                                            pst  <= P_CLIP_EVAL;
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
                                                tri_reg  <= make_tri(v_first, v_prev2, v_prev1);
                                                tri_vreg <= 1'b1;
                                            end else if (v_first.clip_in || v_prev2.clip_in || v_prev1.clip_in) begin
                                                cl_a <= v_first; cl_b <= v_prev2; cl_c <= v_prev1;
                                                pst  <= P_CLIP_EVAL;
                                            end
                                        end
                                    endcase
                                end
                                default: ; // LINES / POINTS consumed cleanly
                            endcase
                        end
                    end

                    // ---- 5-Plane Homogeneous Guard-Band Sutherland-Hodgman Clipper (Near + +-4w X/Y) ----
                    P_CLIP_EVAL:  pst <= P_CLIP_INIT1; // sh_poly[0] <= cl_a
                    P_CLIP_INIT1: pst <= P_CLIP_INIT2; // sh_poly[1] <= cl_b
                    P_CLIP_INIT2: begin                // sh_poly[2] <= cl_c
                        sh_bank    <= 1'b0;
                        sh_in_cnt  <= 4'd3;
                        sh_out_cnt <= 4'd0;
                        sh_plane   <= 3'd0;
                        sh_idx     <= 4'd0;
                        pst        <= P_CLIP_LOAD_A;
                    end
                    P_CLIP_LOAD_A: begin
                        cl_a <= sh_rdata;
                        pst  <= P_CLIP_LOAD_B;
                    end
                    P_CLIP_LOAD_B: begin
                        cl_b <= sh_rdata;
                        pst  <= P_CLIP_EDGE;
                    end
                    P_CLIP_EDGE: begin
                        if (sh_in_a && sh_in_b) begin
                            if (sh_out_cnt < 4'd8) sh_out_cnt <= sh_out_cnt + 4'd1;
                            pst <= P_CLIP_NEXT;
                        end else if (sh_in_a && !sh_in_b) begin
                            if (!xf_busy) begin
                                clip_req_valid <= 1'b1;
                                clip_plane     <= sh_plane;
                                clip_v_in      <= cl_a;
                                clip_v_out     <= cl_b;
                                sh_emit_b      <= 1'b0;
                                pst            <= P_CLIP_WAIT;
                            end
                        end else if (!sh_in_a && sh_in_b) begin
                            if (!xf_busy) begin
                                clip_req_valid <= 1'b1;
                                clip_plane     <= sh_plane;
                                clip_v_in      <= cl_b;
                                clip_v_out     <= cl_a;
                                sh_emit_b      <= 1'b1;
                                pst            <= P_CLIP_WAIT;
                            end
                        end else begin
                            pst <= P_CLIP_NEXT;
                        end
                    end
                    P_CLIP_WAIT: begin
                        if (clip_resp_valid) begin
                            if (sh_out_cnt < 4'd8) sh_out_cnt <= sh_out_cnt + 4'd1;
                            pst <= sh_emit_b ? P_CLIP_EMIT_B : P_CLIP_NEXT;
                        end
                    end
                    P_CLIP_EMIT_B: begin
                        if (sh_out_cnt < 4'd8) sh_out_cnt <= sh_out_cnt + 4'd1;
                        pst <= P_CLIP_NEXT;
                    end
                    P_CLIP_NEXT: begin
                        if (sh_idx + 4'd1 < sh_in_cnt) begin
                            sh_idx <= sh_idx + 4'd1;
                            cl_a   <= cl_b;
                            pst    <= P_CLIP_LOAD_B;
                        end else if (sh_out_cnt < 4'd3) begin
                            pst <= P_TRI_EMIT;
                        end else if (sh_plane == 3'd4) begin
                            sh_bank   <= ~sh_bank;
                            sh_in_cnt <= sh_out_cnt;
                            sh_idx    <= 4'd2;
                            pst       <= P_CLIP_FAN0;
                        end else begin
                            sh_bank    <= ~sh_bank;
                            sh_in_cnt  <= sh_out_cnt;
                            sh_out_cnt <= 4'd0;
                            sh_idx     <= 4'd0;
                            sh_plane   <= sh_plane + 3'd1;
                            pst        <= P_CLIP_LOAD_A;
                        end
                    end
                    P_CLIP_FAN0: begin
                        cl_a <= sh_rdata;
                        pst  <= P_CLIP_FAN1;
                    end
                    P_CLIP_FAN1: begin
                        cl_b   <= sh_rdata;
                        sh_idx <= 4'd2;
                        pst    <= P_CLIP_FAN_EMIT;
                    end
                    P_CLIP_FAN_EMIT: begin
                        if (!tri_vreg) begin
                            tri_reg  <= make_tri(cl_a, cl_b, sh_rdata);
                            tri_vreg <= 1'b1;
                            cl_b     <= sh_rdata;
                            if (sh_idx + 4'd1 >= sh_in_cnt)
                                pst <= P_TRI_EMIT;
                            else
                                sh_idx <= sh_idx + 4'd1;
                        end
                    end

                    P_TRI_EMIT: begin
                        if (!tri_vreg) begin
                            if (q2_pend) begin
                                q2_pend <= 1'b0;
                                if (vtx_fast_in(q2_a) && vtx_fast_in(q2_b) && vtx_fast_in(q2_c)) begin
                                    tri_reg  <= make_tri(q2_a, q2_b, q2_c);
                                    tri_vreg <= 1'b1;
                                end else if (q2_a.clip_in || q2_b.clip_in || q2_c.clip_in) begin
                                    cl_a <= q2_a; cl_b <= q2_b; cl_c <= q2_c;
                                    pst  <= P_CLIP_EVAL;
                                end
                            end else if (prim_rem <= 16'd1) begin
                                pst <= P_OP;
                            end else begin
                                prim_rem  <= prim_rem - 16'd1;
                                prim_vidx <= prim_vidx + 16'd1;
                                bcnt      <= 4'd0;
                                if (!vcd_programmed) begin
                                    pst <= P_LEG_VTX;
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
                                    attr_id               <= 5'd0;
                                    pst                   <= P_VTX_NEXT_ATTR;
                                end
                            end
                        end
                    end

                    default: pst <= P_OP;
                endcase
            end
        end
    end

endmodule
