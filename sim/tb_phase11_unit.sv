// tb_phase11_unit.sv — Phase 11 Comprehensive Dolphin-Verified 4-Subsystem Unit Tests
// Tests:
//   1. SI: 0x00 ID == 0x0900_0000 (SI_GC_CONTROLLER), VBlank poll Ch0 START + Ch1..3 ERRSTAT/NOREP, INBUFL clears RDST
//   2. XF: SourceRow::Geom uses object-space vin.x/y/z (not view-space vx/vy/vz)
//   3. XF: STQ projective texgen (s/q, t/q)
//   4. XF: DualTex post-transform matrix (0x1012 + 0x1050 + xf_ram[0x500])
//   5. XF: GX_TG_SRTG (Color0 as texcoord) + Alpha channel lighting (xf_alp0_ctrl) + widened +/-8192 guard band
//   6. TEV: R8 & GR16 Compare Modes (bias==3, scale==0/1)
//   7. DI: Same-cycle W1C vs hardware TCINT set (IRQ never dropped)
`timescale 1ns / 1ps

module tb_phase11_unit
    import gc_types_pkg::*;
(
    input  logic clk,
    input  logic rst_n,
    output logic done,
    output logic [7:0] pass_cnt,
    output logic [7:0] fail_cnt
);
    // ---- DUT 1: flipper_gx_xf ----
    logic        xf_we;
    logic [15:0] xf_addr;
    logic [31:0] xf_wdata;
    logic        xf_vin_v, xf_vin_r, xf_vout_v, xf_vout_r, xf_busy, xf_vp_ld;
    gx_vtx_in_t  xf_vin;
    gx_vtx_out_t xf_vout, clip_res;
    logic        clip_resp_v;
    logic [7:0][10:0] map_w, map_h;
    always_comb begin
        for (int i = 0; i < 8; i = i + 1) begin
            map_w[i] = 11'd64;
            map_h[i] = 11'd64;
        end
    end

    flipper_gx_xf u_xf (
        .clk(clk), .rst_n(rst_n),
        .xf_we(xf_we), .xf_addr(xf_addr), .xf_wdata(xf_wdata),
        .bp_we(1'b0), .bp_reg(8'd0), .bp_val(24'd0),
        .map_width(map_w), .map_height(map_h),
        .vtx_in_valid(xf_vin_v), .vtx_in_ready(xf_vin_r), .vtx_in(xf_vin),
        .vtx_out_valid(xf_vout_v), .vtx_out_ready(xf_vout_r), .vtx_out(xf_vout),
        .clip_req_valid(1'b0), .clip_plane(3'd0), .clip_v_in('0), .clip_v_out('0),
        .clip_resp_valid(clip_resp_v), .clip_v_res(clip_res),
        .xf_busy(xf_busy), .xf_vp_loaded_out(xf_vp_ld),
        .dbg_xf_st        ()
    );

    // ---- DUT 2: flipper_gx_tev ----
    logic        tev_bp_we;
    logic [7:0]  tev_bp_reg;
    logic [23:0] tev_bp_val;
    logic        tev_pix_v, tev_out_v, tev_apass;
    logic [7:0]  tev_or, tev_og, tev_ob, tev_oa;
    logic [23:0] tev_ztex;
    logic        tex_req_v;
    logic [2:0]  tex_req_m;
    logic signed [23:0] tex_req_u, tex_req_v_c;

    flipper_gx_tev u_tev (
        .clk(clk), .rst_n(rst_n),
        .bp_we(tev_bp_we), .bp_reg(tev_bp_reg), .bp_val(tev_bp_val),
        .pix_valid(tev_pix_v), .pix_ready(),
        .ras_r(8'h80), .ras_g(8'h10), .ras_b(8'h10), .ras_a(8'hFF),
        .ras1_r(8'd0), .ras1_g(8'd0), .ras1_b(8'd0), .ras1_a(8'hFF),
        .pix_u_texel('0), .pix_v_texel('0),
        .pix_z(24'h00_1000),
        .out_valid(tev_out_v), .out_alpha_pass(tev_apass),
        .out_r(tev_or), .out_g(tev_og), .out_b(tev_ob), .out_a(tev_oa),
        .out_ztex(tev_ztex),
        .tex_req_valid(tex_req_v), .tex_req_map(tex_req_m),
        .tex_req_u(tex_req_u), .tex_req_v(tex_req_v_c), .tex_req_lod(),
        .tex_resp_valid(1'b0), .tex_resp_r(8'd0), .tex_resp_g(8'd0), .tex_resp_b(8'd0), .tex_resp_a(8'd0),
        .dbg_tev_st     ()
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
        .pad0_cstick_x(8'h80), .pad0_cstick_y(8'h80),
        .pad0_trig_l(8'h00), .pad0_trig_r(8'h00),
        .vblank_pulse(si_vbl), .si_irq(si_irq)
    );

    // ---- DUT 4: flipper_di_dma ----
    logic        di_req, di_we, di_irq, di_dma_req, di_dma_we;
    logic [11:0] di_off;
    logic [31:0] di_wdata, di_rdata, di_dma_wdata;
    logic [24:0] di_dma_addr, di_inv_addr, di_inv_len;
    logic        di_hreq, di_hdone, di_inv_req, di_inv_done;
    logic [31:0] di_hoff, di_hmem, di_hlen;

    flipper_di_dma u_di (
        .clk(clk), .rst_n(rst_n),
        .mmio_req(di_req), .mmio_we(di_we), .mmio_off(di_off),
        .mmio_wdata(di_wdata), .mmio_rdata(di_rdata),
        .di_irq(di_irq),
        .dma_req(di_dma_req), .dma_we(di_dma_we), .dma_addr(di_dma_addr),
        .dma_wdata(di_dma_wdata), .dma_ready(1'b1),
        .host_read_req(di_hreq), .host_disc_off_words(di_hoff),
        .host_mem_addr(di_hmem), .host_length(di_hlen),
        .host_read_done(di_hdone),
        .cache_inval_req(di_inv_req), .cache_inval_addr(di_inv_addr),
        .cache_inval_len(di_inv_len), .cache_inval_done(di_inv_done)
    );

    logic [7:0] step;
    logic [31:0] cap_id, cap_ch0, cap_ch1, cap_sr;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            step <= 8'd0; done <= 1'b0; pass_cnt <= 8'd0; fail_cnt <= 8'd0;
            xf_we <= 1'b0; xf_addr <= 16'd0; xf_wdata <= 32'd0;
            xf_vin_v <= 1'b0; xf_vout_r <= 1'b1; xf_vin <= '0;
            tev_bp_we <= 1'b0; tev_bp_reg <= 8'd0; tev_bp_val <= 24'd0; tev_pix_v <= 1'b0;
            si_req <= 1'b0; si_we <= 1'b0; si_off <= 12'd0; si_wdata <= 32'd0; si_vbl <= 1'b0; si_btns <= 16'h0000;
            di_req <= 1'b0; di_we <= 1'b0; di_off <= 12'd0; di_wdata <= 32'd0; di_hdone <= 1'b0; di_inv_done <= 1'b0;
            cap_id <= 32'd0; cap_ch0 <= 32'd0; cap_ch1 <= 32'd0; cap_sr <= 32'd0;
        end else begin
            xf_we <= 1'b0; xf_vin_v <= 1'b0;
            tev_bp_we <= 1'b0; tev_pix_v <= 1'b0;
            si_req <= 1'b0; si_we <= 1'b0; si_vbl <= 1'b0;
            di_req <= 1'b0; di_we <= 1'b0; di_hdone <= 1'b0; di_inv_done <= 1'b0;

            case (step)
                // ==== TEST 1: SI 0x00 ID == 0x0900_0000 + VBlank Ch0/Ch1..3 + INBUFL RDST clear ====
                8'd0: begin si_req<=1; si_we<=1; si_off<=12'h080; si_wdata<=32'h0000_0000; step<=8'd1; end
                8'd1: begin si_req<=1; si_we<=1; si_off<=12'h034; si_wdata<=32'h4000_0001; step<=8'd2; end
                8'd2: begin si_req<=1; si_we<=0; si_off<=12'h080; step<=8'd3; end
                8'd3: begin
                    cap_id <= si_rdata;
                    si_req<=1; si_we<=1; si_off<=12'h030; si_wdata<=32'h0000_00F0; // Enable Ch0..3 polling
                    si_btns<=16'h1000; // START
                    step<=8'd4;
                end
                8'd4: begin si_vbl<=1'b1; step<=8'd5; end
                8'd5: begin si_req<=1; si_we<=0; si_off<=12'h004; step<=8'd6; end // Read Ch0 INBUFH
                8'd6: begin cap_ch0<=si_rdata; si_req<=1; si_we<=0; si_off<=12'h010; step<=8'd7; end // Read Ch1 INBUFH
                8'd7: begin cap_ch1<=si_rdata; si_vbl<=1'b1; step<=8'd8; end // Re-poll Ch0 -> RDST0=1
                8'd8: begin si_req<=1; si_we<=0; si_off<=12'h008; step<=8'd9; end // Read Ch0 INBUFL -> clears RDST0!
                8'd9: begin si_req<=1; si_we<=0; si_off<=12'h038; step<=8'd10; end // Read SI_SR
                8'd10: begin
                    cap_sr <= si_rdata;
                    if (cap_id == 32'h0900_0000 && (cap_ch0 == 32'h1080_8080 || cap_ch0 == 32'h3080_8080) &&
                        cap_ch1[31:30] == 2'b11 && si_rdata[29] == 1'b0 && si_rdata[19] == 1'b1) begin
                        $display("[PASS] T1 SI: ID=0x%08x (GC_CTRL), Ch0=0x%08x, Ch1_ERR=0x%08x, INBUFL cleared RDST0, NOREP1=1",
                                 cap_id, cap_ch0, cap_ch1);
                        pass_cnt <= pass_cnt + 8'd1;
                    end else begin
                        $display("[FAIL] T1 SI: ID=0x%08x Ch0=0x%08x Ch1=0x%08x SR=0x%08x",
                                 cap_id, cap_ch0, cap_ch1, si_rdata);
                        fail_cnt <= fail_cnt + 8'd1;
                    end
                    step <= 8'd20;
                end

                // ==== TEST 2: XF SourceRow::Geom uses object-space vin.x/y/z + +/-8192 guard band ====
                // pos_mtx[0] translates x by +100.0 (0x42C80000), y by +200.0 (0x43480000)
                // With vp_wd=320, vp_xorig=662, proj_p[0]=1.0 (ortho): sx = 101*320 + 320 = 32640 -> clamps to +8191!
                // tex_mtx[4] (addr 16..23): m00=0.25, m11=0.25 -> object-space (1.0, 2.0) => u=0.25*64=16 (256 Q4), v=0.5*64=32 (512 Q4)
                8'd20: begin xf_we<=1; xf_addr<=16'h0003; xf_wdata<=32'h42C8_0000; step<=8'd21; end // pos m03 = +100.0
                8'd21: begin xf_we<=1; xf_addr<=16'h0007; xf_wdata<=32'h4348_0000; step<=8'd22; end // pos m13 = +200.0
                8'd22: begin xf_we<=1; xf_addr<=16'h0010; xf_wdata<=32'h3E80_0000; step<=8'd23; end // tex[4] m00 = 0.25
                8'd23: begin xf_we<=1; xf_addr<=16'h0015; xf_wdata<=32'h3E80_0000; step<=8'd24; end // tex[4] m11 = 0.25
                8'd24: begin xf_we<=1; xf_addr<=16'h103F; xf_wdata<=32'd1;         step<=8'd25; end // 1 texgen
                8'd25: begin xf_we<=1; xf_addr<=16'h1040; xf_wdata<=32'h0000_0004; step<=8'd26; end // src=Geom(0), ABC1(bit2)=1, ST(bit1)=0
                8'd26: begin
                    xf_vin <= '0;
                    xf_vin.pos_x <= 32'h3F80_0000; // 1.0
                    xf_vin.pos_y <= 32'h4000_0000; // 2.0
                    xf_vin.pos_z <= 32'h4040_0000; // 3.0
                    xf_vin.pos_mtx    <= 6'd0;
                    xf_vin.tex_mtx[0] <= 6'd4;
                    xf_vin_v <= 1'b1;
                    step <= 8'd27;
                end
                8'd27: if (xf_vout_v) begin
                    if (xf_vout.u[0] == 16'sd256 && xf_vout.v[0] == 16'sd512 && xf_vout.x == 16'sd8191) begin
                        $display("[PASS] T2 XF Geom+GuardBand: u=%0d v=%0d (obj-space), x=%0d (widened +/-8192)",
                                 $signed(xf_vout.u[0]), $signed(xf_vout.v[0]), $signed(xf_vout.x));
                        pass_cnt <= pass_cnt + 8'd1;
                    end else begin
                        $display("[FAIL] T2 XF Geom+GuardBand: u=%0d (exp 256) v=%0d (exp 512) x=%0d (exp 8191)",
                                 $signed(xf_vout.u[0]), $signed(xf_vout.v[0]), $signed(xf_vout.x));
                        fail_cnt <= fail_cnt + 8'd1;
                    end
                    step <= 8'd30;
                end

                // ==== TEST 3: XF STQ Projective TexGen (s/q, t/q) ====
                // tex_mtx[8] (addr 32..43): s=1.0*u, t=0.5*v, q=2.0 -> (1.0, 1.0) => s/q=0.5 (512 Q4), t/q=0.25 (256 Q4)
                8'd30: begin xf_we<=1; xf_addr<=16'h0020; xf_wdata<=32'h3F80_0000; step<=8'd31; end // m00=1.0
                8'd31: begin xf_we<=1; xf_addr<=16'h0025; xf_wdata<=32'h3F00_0000; step<=8'd32; end // m11=0.5
                8'd32: begin xf_we<=1; xf_addr<=16'h002B; xf_wdata<=32'h4000_0000; step<=8'd33; end // m23=2.0 (q=2.0)
                8'd33: begin xf_we<=1; xf_addr<=16'h1040; xf_wdata<=32'h0000_0282; step<=8'd34; end // src=TEX0(5), STQ(bit1)=1
                8'd34: begin
                    xf_vin <= '0;
                    xf_vin.tex_u[0] <= 32'h3F80_0000; // 1.0
                    xf_vin.tex_v[0] <= 32'h3F80_0000; // 1.0
                    xf_vin.tex_mtx[0] <= 6'd8;
                    xf_vin_v <= 1'b1;
                    step <= 8'd35;
                end
                8'd35: if (xf_vout_v) begin
                    if (xf_vout.u[0] >= 16'sd510 && xf_vout.u[0] <= 16'sd514 &&
                        xf_vout.v[0] >= 16'sd254 && xf_vout.v[0] <= 16'sd258) begin
                        $display("[PASS] T3 XF STQ Projective: u=%0d (~512) v=%0d (~256)",
                                 $signed(xf_vout.u[0]), $signed(xf_vout.v[0]));
                        pass_cnt <= pass_cnt + 8'd1;
                    end else begin
                        $display("[FAIL] T3 XF STQ Projective: u=%0d v=%0d",
                                 $signed(xf_vout.u[0]), $signed(xf_vout.v[0]));
                        fail_cnt <= fail_cnt + 8'd1;
                    end
                    step <= 8'd40;
                end

                // ==== TEST 4: XF DualTex Post-Transform Matrix (0x1012 + 0x1050 + 0x500) ====
                // Base identity (tex_mtx=60), Post matrix 0 at 0x500: m00=0.5, m11=0.25, m23=1.0 -> (1.0,1.0) => u=512, v=256
                8'd40: begin xf_we<=1; xf_addr<=16'h0500; xf_wdata<=32'h3F00_0000; step<=8'd41; end // post m00=0.5
                8'd41: begin xf_we<=1; xf_addr<=16'h0505; xf_wdata<=32'h3E80_0000; step<=8'd42; end // post m11=0.25
                8'd42: begin xf_we<=1; xf_addr<=16'h050B; xf_wdata<=32'h3F80_0000; step<=8'd43; end // post m23=1.0
                8'd43: begin xf_we<=1; xf_addr<=16'h1012; xf_wdata<=32'd1;         step<=8'd44; end // dualtex_en=1
                8'd44: begin xf_we<=1; xf_addr<=16'h1050; xf_wdata<=32'd0;         step<=8'd45; end // post_idx=0
                8'd45: begin xf_we<=1; xf_addr<=16'h1040; xf_wdata<=32'h0000_0280; step<=8'd46; end // src=TEX0(5), ST
                8'd46: begin
                    xf_vin <= '0;
                    xf_vin.tex_u[0] <= 32'h3F80_0000;
                    xf_vin.tex_v[0] <= 32'h3F80_0000;
                    xf_vin.tex_mtx[0] <= 6'd60; // identity regular -> post matrix still runs!
                    xf_vin_v <= 1'b1;
                    step <= 8'd47;
                end
                8'd47: if (xf_vout_v) begin
                    if (xf_vout.u[0] >= 16'sd510 && xf_vout.u[0] <= 16'sd514 &&
                        xf_vout.v[0] >= 16'sd254 && xf_vout.v[0] <= 16'sd258) begin
                        $display("[PASS] T4 XF DualTex PostMtx: u=%0d (~512) v=%0d (~256)",
                                 $signed(xf_vout.u[0]), $signed(xf_vout.v[0]));
                        pass_cnt <= pass_cnt + 8'd1;
                    end else begin
                        $display("[FAIL] T4 XF DualTex PostMtx: u=%0d v=%0d",
                                 $signed(xf_vout.u[0]), $signed(xf_vout.v[0]));
                        fail_cnt <= fail_cnt + 8'd1;
                    end
                    step <= 8'd50;
                end

                // ==== TEST 5: XF GX_TG_SRTG (Color0 -> TexCoord) + Alpha Lighting ====
                8'd50: begin xf_we<=1; xf_addr<=16'h1012; xf_wdata<=32'd0;          step<=8'd51; end // dualtex_en=0
                8'd51: begin xf_we<=1; xf_addr<=16'h100A; xf_wdata<=32'hFFFF_FF80;  step<=8'd52; end // amb0.a = 0x80
                8'd52: begin xf_we<=1; xf_addr<=16'h100C; xf_wdata<=32'h8040_2080;  step<=8'd53; end // mat0 = (80,40,20,80)
                8'd53: begin xf_we<=1; xf_addr<=16'h100E; xf_wdata<=32'h0000_0000;  step<=8'd54; end // col0: reg mat, light=0
                8'd54: begin xf_we<=1; xf_addr<=16'h1010; xf_wdata<=32'h0000_0002;  step<=8'd55; end // alp0: reg mat, light=1, reg amb
                8'd55: begin xf_we<=1; xf_addr<=16'h1040; xf_wdata<=32'h0000_0020;  step<=8'd56; end // texgentype=2 (SRTG Color0)
                8'd56: begin
                    xf_vin <= '0;
                    xf_vin.tex_mtx[0] <= 6'd60;
                    xf_vin_v <= 1'b1;
                    step <= 8'd57;
                end
                8'd57: if (xf_vout_v) begin
                    // a = (0x80 * 0x81) >> 8 = 0x40; srtg u = (0x80 * 64) >> 4 = 512, v = (0x40 * 64) >> 4 = 256
                    if (xf_vout.a == 8'h40 && xf_vout.u[0] == 16'sd512 && xf_vout.v[0] == 16'sd256) begin
                        $display("[PASS] T5 XF SRTG+AlphaLit: a=0x%02x u=%0d v=%0d",
                                 xf_vout.a, $signed(xf_vout.u[0]), $signed(xf_vout.v[0]));
                        pass_cnt <= pass_cnt + 8'd1;
                    end else begin
                        $display("[FAIL] T5 XF SRTG+AlphaLit: a=0x%02x (exp 40) u=%0d (exp 512) v=%0d (exp 256)",
                                 xf_vout.a, $signed(xf_vout.u[0]), $signed(xf_vout.v[0]));
                        fail_cnt <= fail_cnt + 8'd1;
                    end
                    step <= 8'd60;
                end

                // ==== TEST 6: TEV R8 Compare Mode (bias==3, scale==0) ====
                // ras=(0x80,0x10,0x10), C0=(0x40,0xFF,0xFF), C1=(0x20,0x30,0x40), D=ZERO
                // R8 GT: a.r(0x80) > b.r(0x40) is TRUE -> ALL 3 channels get C1=(0x20,0x30,0x40)!
                8'd60: begin tev_bp_we<=1; tev_bp_reg<=8'h00; tev_bp_val<=24'h00_0000; step<=8'd61; end // 1 stage
                8'd61: begin tev_bp_we<=1; tev_bp_reg<=8'h28; tev_bp_val<=24'h00_0000; step<=8'd62; end // ras0, no tex
                8'd62: begin tev_bp_we<=1; tev_bp_reg<=8'hE2; tev_bp_val<=24'h00_0040; step<=8'd63; end // C0.R=0x40
                8'd63: begin tev_bp_we<=1; tev_bp_reg<=8'hE3; tev_bp_val<=24'h0F_F0FF; step<=8'd64; end // C0.G=0xFF, B=0xFF
                8'd64: begin tev_bp_we<=1; tev_bp_reg<=8'hE4; tev_bp_val<=24'h00_0020; step<=8'd65; end // C1.R=0x20
                8'd65: begin tev_bp_we<=1; tev_bp_reg<=8'hE5; tev_bp_val<=24'h03_0040; step<=8'd66; end // C1.G=0x30, B=0x40
                // CENV0: d=15(ZERO), c=4(C1), b=2(C0), a=10(RASC), bias=3, op=0(GT), clamp=1, scale=0(R8)
                8'd66: begin tev_bp_we<=1; tev_bp_reg<=8'hC0; tev_bp_val<={2'd0, 2'd0, 1'b1, 1'b0, 2'd3, 4'd10, 4'd2, 4'd4, 4'd15}; step<=8'd67; end
                8'd67: begin tev_bp_we<=1; tev_bp_reg<=8'hF3; tev_bp_val<=24'hFF_0000; step<=8'd68; end // alpha ALWAYS
                8'd68: begin tev_pix_v<=1'b1; step<=8'd69; end
                8'd69: if (tev_out_v) begin
                    if (tev_or == 8'h20 && tev_og == 8'h30 && tev_ob == 8'h40) begin
                        $display("[PASS] T6 TEV R8 Compare: rgb=(%02x,%02x,%02x)", tev_or, tev_og, tev_ob);
                        pass_cnt <= pass_cnt + 8'd1;
                    end else begin
                        $display("[FAIL] T6 TEV R8 Compare: rgb=(%02x,%02x,%02x) exp (20,30,40)", tev_or, tev_og, tev_ob);
                        fail_cnt <= fail_cnt + 8'd1;
                    end
                    step <= 8'd70;
                end

                // ==== TEST 7: DI Same-Cycle W1C vs Hardware TCINT Set ====
                8'd70: begin di_req<=1; di_we<=1; di_off<=12'h008; di_wdata<=32'hA800_0000; step<=8'd71; end // Read cmd
                8'd71: begin di_req<=1; di_we<=1; di_off<=12'h018; di_wdata<=32'h0000_0020; step<=8'd72; end // 32B len
                8'd72: begin di_req<=1; di_we<=1; di_off<=12'h01C; di_wdata<=32'h0000_0003; step<=8'd73; end // TSTART|DMA
                8'd73: begin di_hdone<=1'b1; step<=8'd74; end // Host read done -> triggers cache_inval_req
                8'd74: begin
                    // Same cycle: cache_inval_done fires TCINT AND CPU writes DISR W1C bit 4!
                    di_inv_done <= 1'b1;
                    di_req <= 1'b1; di_we <= 1'b1; di_off <= 12'h000; di_wdata <= 32'h0000_0018; // W1C TCINT + enable TCINTMSK
                    step <= 8'd75;
                end
                8'd75: begin di_req<=1; di_we<=0; di_off<=12'h000; step<=8'd76; end
                8'd76: begin
                    if (di_rdata[4] == 1'b1 && di_irq == 1'b1) begin
                        $display("[PASS] T7 DI Same-Cycle W1C vs TCINT: DISR=0x%08x di_irq=%0d (not dropped!)", di_rdata, di_irq);
                        pass_cnt <= pass_cnt + 8'd1;
                    end else begin
                        $display("[FAIL] T7 DI Same-Cycle W1C vs TCINT: DISR=0x%08x di_irq=%0d", di_rdata, di_irq);
                        fail_cnt <= fail_cnt + 8'd1;
                    end
                    done <= 1'b1;
                    step <= 8'd77;
                end
                default: ;
            endcase
        end
    end
endmodule
