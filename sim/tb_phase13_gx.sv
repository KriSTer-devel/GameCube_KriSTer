// tb_phase13_gx.sv — Full 5-Module Flipper GX Pipeline Testbench (Phase 13 Sky Dome & Great Sea Fixes)
`timescale 1ns / 1ps

module tb_phase13_gx
    import gc_types_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,

    // GX FIFO Byte Stream
    input  logic        fifo_valid,
    input  logic [7:0]  fifo_byte,
    output logic        fifo_ready,

    // Direct CPU EFB Peek/Poke Port
    input  logic        cpu_efb_req,
    input  logic        cpu_efb_we,
    input  logic [23:0] cpu_efb_addr,
    input  logic [31:0] cpu_efb_wdata,
    output logic        cpu_efb_ready,
    output logic [31:0] cpu_efb_rdata,

    // Behavioral MEM1 Write Port (for loading textures / TLUTs from C++)
    input  logic        mem_wr_en,
    input  logic [17:0] mem_wr_waddr, // 256K x 32-bit = 1 MB MEM1 window
    input  logic [31:0] mem_wr_wdata,

    // Status & Telemetry
    output logic        gx_idle,
    output logic [31:0] tex_dma_reads,
    output logic [24:0] tex_dma_last_addr,
    output logic [31:0] cp_mem_reads
);

    // Inter-module GX wires
    logic        cp_mem_req, cp_mem_ready;
    logic [24:0] cp_mem_addr;
    logic [31:0] cp_mem_rdata;

    logic        tex_dma_req, tex_dma_ready;
    logic [24:0] tex_dma_addr;
    logic [31:0] tex_dma_rdata;

    logic        efb_dma_req, efb_dma_we, efb_dma_burst, efb_dma_ready;
    logic [24:0] efb_dma_addr;
    logic [31:0] efb_dma_wdata;
    logic [255:0] efb_dma_wdata256;

    logic        xf_we;
    logic [15:0] xf_addr;
    logic [31:0] xf_wdata;

    logic        vtx_in_valid, vtx_in_ready;
    gx_vtx_in_t  vtx_in;
    logic        vtx_out_valid, vtx_out_ready;
    gx_vtx_out_t vtx_out;
    logic        xf_busy, xf_vp_loaded;

    logic        clip_req_valid, clip_resp_valid;
    logic [2:0]  clip_plane;
    gx_vtx_out_t clip_v_in, clip_v_out, clip_v_res;

    logic        bp_we;
    logic [7:0]  bp_reg;
    logic [23:0] bp_val;

    logic        tri_valid, tri_ready;
    gx_tri_t     tri_out;

    logic        bp_z_enable, bp_z_update, bp_color_update;
    logic [2:0]  bp_z_func;
    logic [1:0]  bp_cull_mode;
    logic [9:0]  bp_scissor_x0, bp_scissor_y0, bp_scissor_x1, bp_scissor_y1;

    logic        copy_start, copy_to_xfb, copy_clear;
    logic [9:0]  copy_src_x, copy_src_y, copy_w, copy_h;
    logic [24:0] copy_dst_addr;
    logic [15:0] copy_stride;
    logic [7:0]  clear_a, clear_r, clear_g, clear_b;
    logic [23:0] clear_z;
    logic        efb_busy, tex_busy;

    logic        tev_pix_valid, tev_pix_ready, tev_out_valid, tev_out_alpha_pass;
    logic [7:0]  tev_ras_r, tev_ras_g, tev_ras_b, tev_ras_a;
    logic [7:0]  tev_ras1_r, tev_ras1_g, tev_ras1_b, tev_ras1_a;
    logic [7:0][23:0] tev_u_texel, tev_v_texel;
    logic [7:0][3:0]  tev_pix_lod;
    logic [23:0] tev_pix_z;
    logic [7:0]  tev_out_r, tev_out_g, tev_out_b, tev_out_a;
    logic [23:0] tev_out_ztex;

    logic        tex_req_valid, tex_req_ready, tex_resp_valid;
    logic [2:0]  tex_req_map;
    logic signed [23:0] tex_req_u, tex_req_v;
    logic [3:0]  tex_req_lod;
    logic [7:0]  tex_resp_r, tex_resp_g, tex_resp_b, tex_resp_a;
    logic [7:0][10:0] map_width, map_height;

    logic [15:0] cp_sr_rdata;
    logic [15:0] pe_mmio_rdata_unused;
    logic        cp_irq_unused, pe_tok_unused, pe_fin_unused;

    // Behavioral 1 MB MEM1 (256K x 32-bit)
    logic [31:0] mem1 [0:262143];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cp_mem_ready      <= 1'b0;
            cp_mem_rdata      <= 32'd0;
            tex_dma_ready     <= 1'b0;
            tex_dma_rdata     <= 32'd0;
            efb_dma_ready     <= 1'b0;
            tex_dma_reads     <= 32'd0;
            tex_dma_last_addr <= 25'd0;
            cp_mem_reads      <= 32'd0;
        end else begin
            if (mem_wr_en)
                mem1[mem_wr_waddr] <= mem_wr_wdata;

            cp_mem_ready <= cp_mem_req && !cp_mem_ready;
            if (cp_mem_req && !cp_mem_ready) begin
                cp_mem_rdata <= mem1[cp_mem_addr[19:2]];
                cp_mem_reads <= cp_mem_reads + 32'd1;
            end

            tex_dma_ready <= tex_dma_req && !tex_dma_ready;
            if (tex_dma_req && !tex_dma_ready) begin
                tex_dma_rdata     <= mem1[tex_dma_addr[19:2]];
                tex_dma_reads     <= tex_dma_reads + 32'd1;
                tex_dma_last_addr <= tex_dma_addr;
            end

            efb_dma_ready <= efb_dma_req && !efb_dma_ready;
            if (efb_dma_req && !efb_dma_ready && efb_dma_we) begin
                if (efb_dma_burst) begin
                    mem1[{efb_dma_addr[19:5], 3'd0}] <= efb_dma_wdata256[255:224];
                    mem1[{efb_dma_addr[19:5], 3'd1}] <= efb_dma_wdata256[223:192];
                    mem1[{efb_dma_addr[19:5], 3'd2}] <= efb_dma_wdata256[191:160];
                    mem1[{efb_dma_addr[19:5], 3'd3}] <= efb_dma_wdata256[159:128];
                    mem1[{efb_dma_addr[19:5], 3'd4}] <= efb_dma_wdata256[127:96];
                    mem1[{efb_dma_addr[19:5], 3'd5}] <= efb_dma_wdata256[95:64];
                    mem1[{efb_dma_addr[19:5], 3'd6}] <= efb_dma_wdata256[63:32];
                    mem1[{efb_dma_addr[19:5], 3'd7}] <= efb_dma_wdata256[31:0];
                end else begin
                    mem1[efb_dma_addr[19:2]] <= efb_dma_wdata;
                end
            end
        end
    end

    flipper_gx_cp u_cp (
        .clk             (clk),
        .rst_n           (rst_n),
        .cp_mmio_req     (1'b1),
        .cp_mmio_we      (1'b0),
        .cp_mmio_off     (12'h000),
        .cp_mmio_wdata   (16'd0),
        .cp_mmio_rdata   (cp_sr_rdata),
        .pe_mmio_req     (1'b0),
        .pe_mmio_we      (1'b0),
        .pe_mmio_off     (12'd0),
        .pe_mmio_wdata   (16'd0),
        .pe_mmio_rdata   (pe_mmio_rdata_unused),
        .fifo_valid      (fifo_valid),
        .fifo_byte       (fifo_byte),
        .fifo_ready      (fifo_ready),
        .wgp_burst32     (1'b0),
        .mem_rd_req      (cp_mem_req),
        .mem_rd_addr     (cp_mem_addr),
        .mem_rd_burst    (),
        .mem_rd_ready    (cp_mem_ready),
        .mem_rd_rdata    (cp_mem_rdata),
        .xf_we           (xf_we),
        .xf_addr         (xf_addr),
        .xf_wdata        (xf_wdata),
        .vtx_in_valid    (vtx_in_valid),
        .vtx_in_ready    (vtx_in_ready),
        .vtx_in          (vtx_in),
        .vtx_out_valid   (vtx_out_valid),
        .vtx_out_ready   (vtx_out_ready),
        .vtx_out         (vtx_out),
        .xf_busy         (xf_busy),
        .xf_vp_loaded    (xf_vp_loaded),
        .clip_req_valid  (clip_req_valid),
        .clip_plane      (clip_plane),
        .clip_v_in       (clip_v_in),
        .clip_v_out      (clip_v_out),
        .clip_resp_valid (clip_resp_valid),
        .clip_v_res      (clip_v_res),
        .bp_we           (bp_we),
        .bp_reg          (bp_reg),
        .bp_val          (bp_val),
        .tri_valid       (tri_valid),
        .tri_ready       (tri_ready),
        .tri_out         (tri_out),
        .bp_z_enable     (bp_z_enable),
        .bp_z_func       (bp_z_func),
        .bp_z_update     (bp_z_update),
        .bp_color_update (bp_color_update),
        .bp_cull_mode    (bp_cull_mode),
        .bp_scissor_x0   (bp_scissor_x0),
        .bp_scissor_y0   (bp_scissor_y0),
        .bp_scissor_x1   (bp_scissor_x1),
        .bp_scissor_y1   (bp_scissor_y1),
        .copy_start      (copy_start),
        .copy_to_xfb     (copy_to_xfb),
        .copy_clear      (copy_clear),
        .copy_src_x      (copy_src_x),
        .copy_src_y      (copy_src_y),
        .copy_w          (copy_w),
        .copy_h          (copy_h),
        .copy_dst_addr   (copy_dst_addr),
        .copy_stride     (copy_stride),
        .clear_a         (clear_a),
        .clear_r         (clear_r),
        .clear_g         (clear_g),
        .clear_b         (clear_b),
        .clear_z         (clear_z),
        .efb_busy        (efb_busy),
        .tex_busy        (tex_busy),
        .cp_irq          (cp_irq_unused),
        .pe_token_irq    (pe_tok_unused),
        .pe_finish_irq     (pe_fin_unused),
        .cp_ring_full      (),
        .dbg_cp_pst        (),
        .dbg_dl_active     (),
        .dbg_tri_vreg      (),
        .dbg_cp_rptr       (),
        .dbg_cp_wptr       (),
        .dbg_pe_finish_cnt (),
        .dbg_cp_cr         (),
        .dbg_pe_icr        (),
        .dbg_pend_flags    (),
        .dbg_gx_tri_cnt    (),
        .dbg_gx_bp_cnt     ()
    );

    flipper_gx_xf u_xf (
        .clk              (clk),
        .rst_n            (rst_n),
        .xf_we            (xf_we),
        .xf_addr          (xf_addr),
        .xf_wdata         (xf_wdata),
        .bp_we            (bp_we),
        .bp_reg           (bp_reg),
        .bp_val           (bp_val),
        .map_width        (map_width),
        .map_height       (map_height),
        .vtx_in_valid     (vtx_in_valid),
        .vtx_in_ready     (vtx_in_ready),
        .vtx_in           (vtx_in),
        .vtx_out_valid    (vtx_out_valid),
        .vtx_out_ready    (vtx_out_ready),
        .vtx_out          (vtx_out),
        .clip_req_valid   (clip_req_valid),
        .clip_plane       (clip_plane),
        .clip_v_in        (clip_v_in),
        .clip_v_out       (clip_v_out),
        .clip_resp_valid  (clip_resp_valid),
        .clip_v_res       (clip_v_res),
        .xf_busy          (xf_busy),
        .xf_vp_loaded_out (xf_vp_loaded),
        .dbg_xf_st        ()
    );

    flipper_gx_tex u_tex (
        .clk        (clk),
        .rst_n      (rst_n),
        .bp_we      (bp_we),
        .bp_reg     (bp_reg),
        .bp_val     (bp_val),
        .req_valid  (tex_req_valid),
        .req_map    (tex_req_map),
        .req_u      (tex_req_u),
        .req_v      (tex_req_v),
        .req_lod    (tex_req_lod),
        .resp_valid (tex_resp_valid),
        .resp_r     (tex_resp_r),
        .resp_g     (tex_resp_g),
        .resp_b     (tex_resp_b),
        .resp_a     (tex_resp_a),
        .tex_busy   (tex_busy),
        .req_ready       (tex_req_ready),
        .map_width  (map_width),
        .map_height (map_height),
        .dma_req    (tex_dma_req),
        .dma_burst  (),
        .dma_addr   (tex_dma_addr),
        .dma_ready  (tex_dma_ready),
        .dma_rdata  (tex_dma_rdata),
        .dbg_tex_st ()
    );

    flipper_gx_tev u_tev (
        .clk            (clk),
        .rst_n          (rst_n),
        .bp_we          (bp_we),
        .bp_reg         (bp_reg),
        .bp_val         (bp_val),
        .pix_valid      (tev_pix_valid),
        .pix_ready      (tev_pix_ready),
        .ras_r          (tev_ras_r),
        .ras_g          (tev_ras_g),
        .ras_b          (tev_ras_b),
        .ras_a          (tev_ras_a),
        .ras1_r         (tev_ras1_r),
        .ras1_g         (tev_ras1_g),
        .ras1_b         (tev_ras1_b),
        .ras1_a         (tev_ras1_a),
        .pix_u_texel    (tev_u_texel),
        .pix_v_texel    (tev_v_texel),
        .pix_lod        (tev_pix_lod),
        .pix_z          (tev_pix_z),
        .out_valid      (tev_out_valid),
        .out_alpha_pass (tev_out_alpha_pass),
        .out_r          (tev_out_r),
        .out_g          (tev_out_g),
        .out_b          (tev_out_b),
        .out_a          (tev_out_a),
        .out_ztex       (tev_out_ztex),
        .tex_req_valid  (tex_req_valid),
        .tex_req_ready  (tex_req_ready),
        .tex_req_map    (tex_req_map),
        .tex_req_u      (tex_req_u),
        .tex_req_v      (tex_req_v),
        .tex_req_lod    (tex_req_lod),
        .tex_resp_valid (tex_resp_valid),
        .tex_resp_r     (tex_resp_r),
        .tex_resp_g     (tex_resp_g),
        .tex_resp_b     (tex_resp_b),
        .tex_resp_a     (tex_resp_a),
        .dbg_tev_st     ()
    );

    flipper_gx_efb u_efb (
        .clk                (clk),
        .rst_n              (rst_n),
        .bp_we              (bp_we),
        .bp_reg             (bp_reg),
        .bp_val             (bp_val),
        .tri_valid          (tri_valid),
        .tri_ready          (tri_ready),
        .tri_in             (tri_out),
        .tev_pix_valid      (tev_pix_valid),
        .tev_pix_ready      (tev_pix_ready),
        .tev_ras_r          (tev_ras_r),
        .tev_ras_g          (tev_ras_g),
        .tev_ras_b          (tev_ras_b),
        .tev_ras_a          (tev_ras_a),
        .tev_ras1_r         (tev_ras1_r),
        .tev_ras1_g         (tev_ras1_g),
        .tev_ras1_b         (tev_ras1_b),
        .tev_ras1_a         (tev_ras1_a),
        .tev_u_texel        (tev_u_texel),
        .tev_v_texel        (tev_v_texel),
        .tev_pix_lod        (tev_pix_lod),
        .tev_pix_z          (tev_pix_z),
        .tev_out_valid      (tev_out_valid),
        .tev_out_alpha_pass (tev_out_alpha_pass),
        .tev_out_r          (tev_out_r),
        .tev_out_g          (tev_out_g),
        .tev_out_b          (tev_out_b),
        .tev_out_a          (tev_out_a),
        .tev_out_ztex       (tev_out_ztex),
        .bp_z_enable        (bp_z_enable),
        .bp_z_func          (bp_z_func),
        .bp_z_update        (bp_z_update),
        .bp_color_update    (bp_color_update),
        .bp_cull_mode       (bp_cull_mode),
        .bp_scissor_x0      (bp_scissor_x0),
        .bp_scissor_y0      (bp_scissor_y0),
        .bp_scissor_x1      (bp_scissor_x1),
        .bp_scissor_y1      (bp_scissor_y1),
        .copy_start         (copy_start),
        .copy_to_xfb        (copy_to_xfb),
        .copy_clear         (copy_clear),
        .copy_src_x         (copy_src_x),
        .copy_src_y         (copy_src_y),
        .copy_w             (copy_w),
        .copy_h             (copy_h),
        .copy_dst_addr      (copy_dst_addr),
        .copy_stride        (copy_stride),
        .clear_a            (clear_a),
        .clear_r            (clear_r),
        .clear_g            (clear_g),
        .clear_b            (clear_b),
        .clear_z            (clear_z),
        .efb_busy           (efb_busy),
        .dbg_efb_st         (),
        .cpu_efb_req        (cpu_efb_req),
        .cpu_efb_we         (cpu_efb_we),
        .cpu_efb_addr       (cpu_efb_addr),
        .cpu_efb_wdata      (cpu_efb_wdata),
        .cpu_efb_ready      (cpu_efb_ready),
        .cpu_efb_rdata      (cpu_efb_rdata),
        .dma_req            (efb_dma_req),
        .dma_we             (efb_dma_we),
        .dma_burst          (efb_dma_burst),
        .dma_addr           (efb_dma_addr),
        .dma_wdata          (efb_dma_wdata),
        .dma_wdata256       (efb_dma_wdata256),
        .dma_ready          (efb_dma_ready)
    );

    assign gx_idle = cp_sr_rdata[2] && !xf_busy && !efb_busy && !tex_busy;

endmodule
