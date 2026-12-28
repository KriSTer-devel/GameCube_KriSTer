// tb_phase12_unit.sv — Phase 12 Comprehensive Dolphin-Verified Unit Tests
// Tests:
//   1. EFB: Large +-8192 sky-dome/ocean triangle (area2=144M > 2^27) -> smooth non-wrapped barycentric RGB & Z!
//   2. EFB: 2D Ortho alpha-blended overlay (SRCALPHA/INVSRCALPHA) over blue background -> exact blended purple!
//   3. XF:  X_CL_EMIT near-plane clipped vertex guard-band clamping (+-8192, not +-2047!)
//   4. SI:  PAD_GET_ORIGIN (bit 29) lifecycle (set pre-0x41, cleared post-0x41) + Analog Modes 0 & 3 + START/A poll!
//   5. FPU: Pipelined FS_CMP fcmpu (<, >, ==) returns exact CR flags!
`timescale 1ns / 1ps

module tb_phase12_unit
    import gc_types_pkg::*;
(
    input  logic clk,
    input  logic rst_n,
    output logic done,
    output logic [7:0] pass_cnt,
    output logic [7:0] fail_cnt
);
    // ---- DUT 1: flipper_gx_efb (with instant pass-through TEV) ----
    logic        efb_bp_we;
    logic [7:0]  efb_bp_reg;
    logic [23:0] efb_bp_val;
    logic        tri_v, tri_r, efb_busy;
    gx_tri_t     tri_in;
    logic        tev_pv;
    logic [7:0]  tev_rr, tev_rg, tev_rb, tev_ra;
    logic [7:0]  tev_r1r, tev_r1g, tev_r1b, tev_r1a;
    logic [7:0][23:0] tev_u, tev_v;
    logic [23:0] tev_pz;
    logic        cpu_req, cpu_we, cpu_rdy;
    logic [23:0] cpu_addr;
    logic [31:0] cpu_wdata, cpu_rdata;
    logic        dma_req, dma_we;
    logic [24:0] dma_addr;
    logic [31:0] dma_wdata;
    logic        bp_z_en;

    // 1-cycle pass-through TEV stub
    logic        tev_ov;
    logic [7:0]  tev_or, tev_og, tev_ob, tev_oa;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tev_ov <= 1'b0; tev_or <= 0; tev_og <= 0; tev_ob <= 0; tev_oa <= 8'hFF;
        end else begin
            tev_ov <= tev_pv;
            if (tev_pv) begin
                tev_or <= tev_rr; tev_og <= tev_rg; tev_ob <= tev_rb; tev_oa <= tev_ra;
            end
        end
    end

    flipper_gx_efb u_efb (
        .clk(clk), .rst_n(rst_n),
        .bp_we(efb_bp_we), .bp_reg(efb_bp_reg), .bp_val(efb_bp_val),
        .tri_valid(tri_v), .tri_ready(tri_r), .tri_in(tri_in),
        .tev_pix_valid(tev_pv),
        .tev_ras_r(tev_rr), .tev_ras_g(tev_rg), .tev_ras_b(tev_rb), .tev_ras_a(tev_ra),
        .tev_ras1_r(tev_r1r), .tev_ras1_g(tev_r1g), .tev_ras1_b(tev_r1b), .tev_ras1_a(tev_r1a),
        .tev_u_texel(tev_u), .tev_v_texel(tev_v), .tev_pix_lod(), .tev_pix_z(tev_pz),
        .tev_out_valid(tev_ov), .tev_out_alpha_pass(1'b1),
        .tev_out_r(tev_or), .tev_out_g(tev_og), .tev_out_b(tev_ob), .tev_out_a(tev_oa),
        .tev_out_ztex(24'd0),
        .bp_z_enable(bp_z_en), .bp_z_func(3'd7), .bp_z_update(1'b1),
        .bp_color_update(1'b1), .bp_cull_mode(2'd0),
        .bp_scissor_x0(10'd100), .bp_scissor_y0(10'd100),
        .bp_scissor_x1(10'd104), .bp_scissor_y1(10'd104),
        .copy_start(1'b0), .copy_to_xfb(1'b0), .copy_clear(1'b0),
        .copy_src_x(10'd0), .copy_src_y(10'd0), .copy_w(10'd640), .copy_h(10'd480),
        .copy_dst_addr(25'd0), .copy_stride(16'd1280),
        .clear_a(8'hFF), .clear_r(8'd0), .clear_g(8'd0), .clear_b(8'd0), .clear_z(24'hFF_FFFF),
        .efb_busy(efb_busy),
        .dbg_efb_st     (),
        .cpu_efb_req(cpu_req), .cpu_efb_we(cpu_we), .cpu_efb_addr(cpu_addr),
        .cpu_efb_wdata(cpu_wdata), .cpu_efb_ready(cpu_rdy), .cpu_efb_rdata(cpu_rdata),
        .dma_req(dma_req), .dma_we(dma_we), .dma_burst(), .dma_addr(dma_addr),
        .dma_wdata(dma_wdata), .dma_wdata256(), .dma_ready(1'b1)
    );

    // ---- DUT 2: flipper_gx_xf (X_CL_EMIT guard-band test) ----
    logic        xf_we, clip_req, clip_resp, xf_busy, xf_vp_ld;
    logic [15:0] xf_addr;
    logic [31:0] xf_wdata;
    gx_vtx_out_t clip_in, clip_out, clip_res;
    logic        xf_vout_v, xf_vin_r;
    gx_vtx_out_t xf_vout;
    logic [7:0][10:0] map_w, map_h;
    always_comb begin
        for (int i = 0; i < 8; i = i + 1) begin map_w[i] = 11'd64; map_h[i] = 11'd64; end
    end
    flipper_gx_xf u_xf (
        .clk(clk), .rst_n(rst_n),
        .xf_we(xf_we), .xf_addr(xf_addr), .xf_wdata(xf_wdata),
        .bp_we(1'b0), .bp_reg(8'd0), .bp_val(24'd0),
        .map_width(map_w), .map_height(map_h),
        .vtx_in_valid(1'b0), .vtx_in_ready(xf_vin_r), .vtx_in('0),
        .vtx_out_valid(xf_vout_v), .vtx_out_ready(1'b1), .vtx_out(xf_vout),
        .clip_req_valid(clip_req), .clip_plane(3'd0), .clip_v_in(clip_in), .clip_v_out(clip_out),
        .clip_resp_valid(clip_resp), .clip_v_res(clip_res),
        .xf_busy(xf_busy), .xf_vp_loaded_out(xf_vp_ld),
        .dbg_xf_st        ()
    );

    // ---- DUT 3: flipper_si ----
    logic        si_req, si_we, si_vbl, si_irq;
    logic [11:0] si_off;
    logic [31:0] si_wdata, si_rdata;
    logic [15:0] si_btns;
    flipper_si u_si (
        .clk(clk), .rst_n(rst_n),
        .mmio_req(si_req), .mmio_we(si_we), .mmio_off(si_off),
        .mmio_wdata(si_wdata), .mmio_rdata(si_rdata),
        .pad0_connected(1'b1), .pad0_buttons(si_btns),
        .pad0_stick_x(8'h80), .pad0_stick_y(8'h80),
        .pad0_cstick_x(8'h81), .pad0_cstick_y(8'h82),
        .pad0_trig_l(8'hA5), .pad0_trig_r(8'h5A),
        .vblank_pulse(si_vbl), .si_irq(si_irq)
    );

    // ---- DUT 4: gekko_fpu_ps ----
    logic        fpu_req, fpu_wr_en, fpu_resp_v, fpu_cr_we;
    logic [5:0]  fpu_opcd;
    logic [9:0]  fpu_xo;
    logic [4:0]  fpu_frd, fpu_fra, fpu_frb, fpu_wr_idx;
    logic [63:0] fpu_wr_data, fpu_rd_ps0;
    logic [31:0] fpu_rd_ps0_f32, fpu_rd_ps1_f32, fpu_fpscr;
    logic [2:0]  fpu_cr_field;
    logic [3:0]  fpu_cr_val;
    gekko_fpu_ps u_fpu (
        .clk(clk), .rst_n(rst_n),
        .req_valid(fpu_req), .req_opcd(fpu_opcd), .req_xo(fpu_xo),
        .req_frd(fpu_frd), .req_fra(fpu_fra), .req_frb(fpu_frb), .req_frc(5'd0),
        .req_fm(8'd0), .req_imm(4'd0), .req_rc(1'b0),
        .fpr_wr_en(fpu_wr_en), .fpr_wr_mode(2'd1), .fpr_wr_idx(fpu_wr_idx), .fpr_wr_data(fpu_wr_data),
        .fpr_rd_idx(5'd0), .fpr_rd_ps0(fpu_rd_ps0), .fpr_rd_ps0_f32(fpu_rd_ps0_f32), .fpr_rd_ps1_f32(fpu_rd_ps1_f32),
        .resp_valid(fpu_resp_v), .resp_cr_we(fpu_cr_we), .resp_cr_field(fpu_cr_field),
        .resp_cr_val(fpu_cr_val), .fpscr_out(fpu_fpscr),
        .fpu_can_accept_pipe(), .fpu_can_accept_nonpipe(),
        .fpu_can_accept_async(), .fpu_can_accept_fast_mv(),
        .fpu_pipe_busy(), .fpu_pending_mask(), .fpu_pipe_pending_mask(), .fpu_byp_pending_mask(),
        .fpr_ps0_exact_f32(), .fpu_cr_pending(), .fpu_fast_cmp_val(),
        .fpu_resp_ex_cr_done(), .fpu_wr_f32_exact()
    );

    logic [7:0] st;
    logic [31:0] tmp_r, tmp_z;
    logic [3:0]  cr_lt, cr_gt, cr_eq;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= 8'd0; done <= 1'b0; pass_cnt <= 8'd0; fail_cnt <= 8'd0;
            efb_bp_we <= 0; efb_bp_reg <= 0; efb_bp_val <= 0;
            tri_v <= 0; tri_in <= '0; bp_z_en <= 1'b1;
            cpu_req <= 0; cpu_we <= 0; cpu_addr <= 0; cpu_wdata <= 0;
            xf_we <= 0; xf_addr <= 0; xf_wdata <= 0;
            clip_req <= 0; clip_in <= '0; clip_out <= '0;
            si_req <= 0; si_we <= 0; si_off <= 0; si_wdata <= 0; si_vbl <= 0; si_btns <= 16'h0000;
            fpu_req <= 0; fpu_wr_en <= 0; fpu_opcd <= 0; fpu_xo <= 0;
            fpu_frd <= 0; fpu_fra <= 0; fpu_frb <= 0; fpu_wr_idx <= 0; fpu_wr_data <= 0;
            tmp_r <= 0; tmp_z <= 0; cr_lt <= 0; cr_gt <= 0; cr_eq <= 0;
        end else begin
            efb_bp_we <= 0; tri_v <= 0; cpu_req <= 0;
            xf_we <= 0; clip_req <= 0;
            si_req <= 0; si_we <= 0; si_vbl <= 0;
            fpu_req <= 0; fpu_wr_en <= 0;

            case (st)
                // ===== TEST 1: Large +-8192 Sky-Dome/Ocean Triangle in EFB =====
                // v0=(-6000,-4000) R=0,G=0,B=240 Z=0x200000
                // v1=(+6000,-4000) R=0,G=240,B=0 Z=0x200000
                // v2=(    0,+8000) R=240,G=0,B=0 Z=0xE00000
                // area2 = 12000*12000 = 144,000,000 (> 2^27, would wrap 24-bit e0_u24!)
                // At pixel (102, 102):
                //   u2 = (102 - (-4000)) / 12000 = 4102 / 12000 = 0.3418 -> R ~= 82, Z ~= 0x619999
                //   u0 ~= 0.3206 -> B ~= 77; u1 ~= 0.3376 -> G ~= 81
                8'd0: begin
                    efb_bp_we <= 1'b1; efb_bp_reg <= 8'h41; efb_bp_val <= 24'h00_0018; // blend_en=0, col+alp upd
                    st <= 8'd1;
                end
                8'd1: if (tri_r) begin
                    tri_v <= 1'b1;
                    tri_in <= '0;
                    tri_in.x0 <= -16'sd6000; tri_in.y0 <= -16'sd4000; tri_in.z0 <= 24'h20_0000;
                    tri_in.inv_w0 <= 32'h3F80_0000; tri_in.r0 <= 8'd0; tri_in.g0 <= 8'd0; tri_in.b0 <= 8'd240; tri_in.a0 <= 8'hFF;
                    tri_in.x1 <=  16'sd6000; tri_in.y1 <= -16'sd4000; tri_in.z1 <= 24'h20_0000;
                    tri_in.inv_w1 <= 32'h3F80_0000; tri_in.r1 <= 8'd0; tri_in.g1 <= 8'd240; tri_in.b1 <= 8'd0; tri_in.a1 <= 8'hFF;
                    tri_in.x2 <=  16'sd0;    tri_in.y2 <=  16'sd8000; tri_in.z2 <= 24'hE0_0000;
                    tri_in.inv_w2 <= 32'h3F80_0000; tri_in.r2 <= 8'd240; tri_in.g2 <= 8'd0; tri_in.b2 <= 8'd0; tri_in.a2 <= 8'hFF;
                    st <= 8'd2;
                end
                8'd2: st <= 8'd7;
                8'd7: if (!efb_busy && tri_r) st <= 8'd3;
                8'd3: begin
                    cpu_req <= 1'b1; cpu_we <= 1'b0; cpu_addr <= {2'b00, 10'd102, 10'd102, 2'b00};
                    st <= 8'd4;
                end
                8'd4: if (cpu_rdy) begin tmp_r <= cpu_rdata; st <= 8'd5; end
                8'd5: begin
                    cpu_req <= 1'b1; cpu_we <= 1'b0; cpu_addr <= {2'b01, 10'd102, 10'd102, 2'b00};
                    st <= 8'd6;
                end
                8'd6: if (cpu_rdy) begin
                    tmp_z <= cpu_rdata;
                    // Expected R~82, G~81, B~77, Z~0x619999 (all within generous +-6 tolerance, zero wrap!)
                    if ((tmp_r[23:16] >= 8'd76 && tmp_r[23:16] <= 8'd88) &&
                        (tmp_r[15:8]  >= 8'd75 && tmp_r[15:8]  <= 8'd87) &&
                        (tmp_r[7:0]   >= 8'd71 && tmp_r[7:0]   <= 8'd83) &&
                        (cpu_rdata[23:0] >= 24'h5D_0000 && cpu_rdata[23:0] <= 24'h66_0000)) begin
                        pass_cnt <= pass_cnt + 8'd1;
                        $display("PASS T1: EFB large +-8192 tri RGB=%06x Z=%06x (no 24-bit wrap!)", tmp_r[23:0], cpu_rdata[23:0]);
                    end else begin
                        fail_cnt <= fail_cnt + 8'd1;
                        $display("FAIL T1: EFB large tri RGB=%06x Z=%06x", tmp_r[23:0], cpu_rdata[23:0]);
                    end
                    st <= 8'd10;
                end

                // ===== TEST 2: 2D Ortho Alpha Blend (SRCALPHA=4, INVSRCALPHA=5) =====
                8'd10: begin
                    bp_z_en <= 1'b0;
                    efb_bp_we <= 1'b1; efb_bp_reg <= 8'h41; efb_bp_val <= 24'h00_0018; // opaque bg
                    st <= 8'd11;
                end
                8'd11: if (tri_r) begin
                    tri_v <= 1'b1; tri_in <= '0;
                    tri_in.x0 <= 16'sd90;  tri_in.y0 <= 16'sd90;  tri_in.inv_w0 <= 32'h3F80_0000; tri_in.b0 <= 8'hFF; tri_in.a0 <= 8'hFF;
                    tri_in.x1 <= 16'sd120; tri_in.y1 <= 16'sd90;  tri_in.inv_w1 <= 32'h3F80_0000; tri_in.b1 <= 8'hFF; tri_in.a1 <= 8'hFF;
                    tri_in.x2 <= 16'sd90;  tri_in.y2 <= 16'sd120; tri_in.inv_w2 <= 32'h3F80_0000; tri_in.b2 <= 8'hFF; tri_in.a2 <= 8'hFF;
                    st <= 8'd12;
                end
                8'd12: st <= 8'd17;
                8'd17: if (!efb_busy && tri_r) begin
                    // Enable blend: bit0=1, bit3=1(col), bit4=1(alp), src_f[10:8]=4(SRCALPHA), dst_f[7:5]=5(INVSRCALPHA) -> 0x04B9
                    efb_bp_we <= 1'b1; efb_bp_reg <= 8'h41; efb_bp_val <= 24'h00_04B9;
                    st <= 8'd13;
                end
                8'd13: if (tri_r) begin
                    tri_v <= 1'b1; tri_in <= '0;
                    tri_in.x0 <= 16'sd90;  tri_in.y0 <= 16'sd90;  tri_in.inv_w0 <= 32'h3F80_0000; tri_in.r0 <= 8'hFF; tri_in.a0 <= 8'h80;
                    tri_in.x1 <= 16'sd120; tri_in.y1 <= 16'sd90;  tri_in.inv_w1 <= 32'h3F80_0000; tri_in.r1 <= 8'hFF; tri_in.a1 <= 8'h80;
                    tri_in.x2 <= 16'sd90;  tri_in.y2 <= 16'sd120; tri_in.inv_w2 <= 32'h3F80_0000; tri_in.r2 <= 8'hFF; tri_in.a2 <= 8'h80;
                    st <= 8'd14;
                end
                8'd14: st <= 8'd18;
                8'd18: if (!efb_busy && tri_r) st <= 8'd15;
                8'd15: begin
                    cpu_req <= 1'b1; cpu_we <= 1'b0; cpu_addr <= {2'b00, 10'd101, 10'd101, 2'b00};
                    st <= 8'd16;
                end
                8'd16: if (cpu_rdy) begin
                    if ((cpu_rdata[23:16] >= 8'h7E && cpu_rdata[23:16] <= 8'h82) &&
                        (cpu_rdata[15:8]  == 8'h00) &&
                        (cpu_rdata[7:0]   >= 8'h7D && cpu_rdata[7:0]   <= 8'h81)) begin
                        pass_cnt <= pass_cnt + 8'd1;
                        $display("PASS T2: EFB 2D alpha blend RGB=%06x", cpu_rdata[23:0]);
                    end else begin
                        fail_cnt <= fail_cnt + 8'd1;
                        $display("FAIL T2: EFB 2D alpha blend RGB=%06x", cpu_rdata[23:0]);
                    end
                    st <= 8'd20;
                end

                // ===== TEST 3: XF X_CL_EMIT Guard-Band (+-8192 instead of +-2047) =====
                8'd20: begin xf_we<=1; xf_addr<=16'h101A; xf_wdata<=32'h43A0_0000; st<=8'd21; end // vp_wd = 320.0
                8'd21: begin xf_we<=1; xf_addr<=16'h101B; xf_wdata<=32'hC370_0000; st<=8'd22; end // vp_ht = -240.0
                8'd22: begin xf_we<=1; xf_addr<=16'h101C; xf_wdata<=32'h4B7F_FFFF; st<=8'd23; end // vp_zrange
                8'd23: begin xf_we<=1; xf_addr<=16'h101D; xf_wdata<=32'h4425_8000; st<=8'd24; end // vp_xorig = 662.0 (320+342)
                8'd24: begin xf_we<=1; xf_addr<=16'h101E; xf_wdata<=32'h4411_8000; st<=8'd25; end // vp_yorig = 582.0 (240+342)
                8'd25: begin xf_we<=1; xf_addr<=16'h101F; xf_wdata<=32'h4B7F_FFFF; st<=8'd26; end // vp_zfar
                8'd26: begin
                    // Edge from in=(cx=15, cy=0, cz=0, cw=1 -> d=1) to out=(cx=15, cy=0, cz=-2, cw=1 -> d=-1)
                    // t=0.5 -> clipped cx=15, cw=1 -> sx = 15*320 + 320 = 5120 (must NOT clamp to 2047!)
                    clip_req <= 1'b1;
                    clip_in <= '0;  clip_in.cx  <= 32'h4170_0000; clip_in.cz  <= 32'h0000_0000; clip_in.cw  <= 32'h3F80_0000;
                    clip_out <= '0; clip_out.cx <= 32'h4170_0000; clip_out.cz <= 32'hC000_0000; clip_out.cw <= 32'h3F80_0000;
                    st <= 8'd27;
                end
                8'd27: if (clip_resp) begin
                    if (clip_res.x >= 16'sd5050 && clip_res.x <= 16'sd5190) begin
                        pass_cnt <= pass_cnt + 8'd1;
                        $display("PASS T3: XF X_CL_EMIT guard-band clip_res.x=%0d (expected ~5120, not 2047!)", clip_res.x);
                    end else begin
                        fail_cnt <= fail_cnt + 8'd1;
                        $display("FAIL T3: XF X_CL_EMIT clip_res.x=%0d", clip_res.x);
                    end
                    st <= 8'd30;
                end

                // ===== TEST 4: SI PAD_GET_ORIGIN lifecycle + Modes 0 & 3 + START =====
                8'd30: begin si_req<=1; si_we<=1; si_off<=12'h030; si_wdata<=32'h00F7_0280; st<=8'd31; end // SI_POLL EN0=1
                8'd31: begin si_req<=1; si_we<=1; si_off<=12'h000; si_wdata<=32'h0040_0000; st<=8'd32; end // OUTBUF0 Mode 0
                8'd32: begin si_vbl<=1; si_btns<=16'h1000; st<=8'd33; end // VBlank poll pre-0x41 -> bit 29 MUST be 1!
                8'd33: begin si_req<=1; si_we<=0; si_off<=12'h004; st<=8'd34; end // Read INBUFH0
                8'd34: begin
                    tmp_r <= si_rdata; // Expect 0x3080_8080 (bit29=PAD_GET_ORIGIN | START=0x1000 | 0x0080)
                    si_req<=1; si_we<=0; si_off<=12'h008; // Read INBUFL0 (Mode 0: {0x81,0x82,0xA5,0x00} -> 0x8182A500!)
                    st <= 8'd35;
                end
                8'd35: begin
                    tmp_z <= si_rdata;
                    // Send 0x41 GetOrigin via SI_IO[0] + SI_COMCSR
                    si_req<=1; si_we<=1; si_off<=12'h080; si_wdata<=32'h4100_0000;
                    st <= 8'd36;
                end
                8'd36: begin si_req<=1; si_we<=1; si_off<=12'h034; si_wdata<=32'h0001_0A01; st<=8'd37; end // TSTART Ch0
                8'd37: begin si_req<=1; si_we<=1; si_off<=12'h000; si_wdata<=32'h0040_0300; st<=8'd38; end // OUTBUF0 Mode 3
                8'd38: begin si_vbl<=1; si_btns<=16'h1000; st<=8'd39; end // VBlank poll post-0x41 -> bit 29 MUST be 0!
                8'd39: begin si_req<=1; si_we<=0; si_off<=12'h004; st<=8'd40; end
                8'd40: begin
                    // Check pre-0x41 (0x30808080), Mode0 INBUFL (0x8182A500), post-0x41 INBUFH (0x10808080)
                    if (tmp_r == 32'h3080_8080 && tmp_z == 32'h8182_A500 && si_rdata == 32'h1080_8080) begin
                        pass_cnt <= pass_cnt + 8'd1;
                        $display("PASS T4: SI origin lifecycle + Mode0(%08x) + START(%08x)", tmp_z, si_rdata);
                    end else begin
                        fail_cnt <= fail_cnt + 8'd1;
                        $display("FAIL T4: SI pre=%08x mode0=%08x post=%08x", tmp_r, tmp_z, si_rdata);
                    end
                    st <= 8'd50;
                end

                // ===== TEST 5: FPU Pipelined FS_CMP (fcmpu <, >, ==) =====
                8'd50: begin fpu_wr_en<=1; fpu_wr_idx<=5'd1; fpu_wr_data<=64'h3FF0_0000_0000_0000; st<=8'd51; end // f1=1.0
                8'd51: begin fpu_wr_en<=1; fpu_wr_idx<=5'd2; fpu_wr_data<=64'h4000_0000_0000_0000; st<=8'd52; end // f2=2.0
                8'd52: begin fpu_req<=1; fpu_opcd<=6'd63; fpu_xo<=10'd0; fpu_frd<=5'd0; fpu_fra<=5'd1; fpu_frb<=5'd2; st<=8'd53; end // 1.0 < 2.0
                8'd53: if (fpu_resp_v) begin cr_lt <= fpu_cr_val; st <= 8'd54; end
                8'd54: begin fpu_req<=1; fpu_opcd<=6'd63; fpu_xo<=10'd0; fpu_frd<=5'd0; fpu_fra<=5'd2; fpu_frb<=5'd1; st<=8'd55; end // 2.0 > 1.0
                8'd55: if (fpu_resp_v) begin cr_gt <= fpu_cr_val; st <= 8'd56; end
                8'd56: begin fpu_req<=1; fpu_opcd<=6'd63; fpu_xo<=10'd0; fpu_frd<=5'd0; fpu_fra<=5'd2; fpu_frb<=5'd2; st<=8'd57; end // 2.0 == 2.0
                8'd57: if (fpu_resp_v) begin
                    cr_eq <= fpu_cr_val;
                    if (cr_lt == 4'b1000 && cr_gt == 4'b0100 && fpu_cr_val == 4'b0010) begin
                        pass_cnt <= pass_cnt + 8'd1;
                        $display("PASS T5: FPU FS_CMP fcmpu lt=%b gt=%b eq=%b", cr_lt, cr_gt, fpu_cr_val);
                    end else begin
                        fail_cnt <= fail_cnt + 8'd1;
                        $display("FAIL T5: FPU FS_CMP lt=%b gt=%b eq=%b", cr_lt, cr_gt, fpu_cr_val);
                    end
                    st <= 8'd60;
                end

                8'd60: begin done <= 1'b1; end
                default: st <= 8'd60;
            endcase
        end
    end
endmodule
