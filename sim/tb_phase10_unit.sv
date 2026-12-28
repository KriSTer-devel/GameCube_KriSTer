// tb_phase10_unit.sv — Phase 10 Direct Unit Tests for XF TexGen, TEV Fog Saturation, and SI Controller Polling
`timescale 1ns / 1ps

module tb_phase10_unit
    import gc_types_pkg::*;
(
    input  logic clk,
    input  logic rst_n,
    output logic done,
    output logic [7:0] pass_cnt,
    output logic [7:0] fail_cnt
);
    // 1. flipper_gx_xf DUT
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

    // 2. flipper_gx_tev DUT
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
        .ras_r(8'h10), .ras_g(8'h20), .ras_b(8'h40), .ras_a(8'hFF),
        .ras1_r(8'd0), .ras1_g(8'd0), .ras1_b(8'd0), .ras1_a(8'hFF),
        .pix_u_texel('0), .pix_v_texel('0),
        .pix_z(24'hFF_FF00),
        .out_valid(tev_out_v), .out_alpha_pass(tev_apass),
        .out_r(tev_or), .out_g(tev_og), .out_b(tev_ob), .out_a(tev_oa),
        .out_ztex(tev_ztex),
        .tex_req_valid(tex_req_v), .tex_req_map(tex_req_m),
        .tex_req_u(tex_req_u), .tex_req_v(tex_req_v_c), .tex_req_lod(),
        .tex_resp_valid(1'b0), .tex_resp_r(8'd0), .tex_resp_g(8'd0), .tex_resp_b(8'd0), .tex_resp_a(8'd0),
        .dbg_tev_st     ()
    );

    // 3. flipper_si DUT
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

    logic [7:0] step;
    logic [31:0] cap_id, cap_orig0, cap_start, cap_a;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            step <= 8'd0; done <= 1'b0; pass_cnt <= 8'd0; fail_cnt <= 8'd0;
            xf_we <= 1'b0; xf_addr <= 16'd0; xf_wdata <= 32'd0;
            xf_vin_v <= 1'b0; xf_vout_r <= 1'b1; xf_vin <= '0;
            tev_bp_we <= 1'b0; tev_bp_reg <= 8'd0; tev_bp_val <= 24'd0; tev_pix_v <= 1'b0;
            si_req <= 1'b0; si_we <= 1'b0; si_off <= 12'd0; si_wdata <= 32'd0;
            si_vbl <= 1'b0; si_btns <= 16'h0000;
            cap_id <= 32'd0; cap_orig0 <= 32'd0; cap_start <= 32'd0; cap_a <= 32'd0;
        end else begin
            xf_we <= 1'b0; xf_vin_v <= 1'b0;
            tev_bp_we <= 1'b0; tev_pix_v <= 1'b0;
            si_req <= 1'b0; si_we <= 1'b0; si_vbl <= 1'b0;

            case (step)
                // --- Test 1: XF Non-identity 2x4 AB11 TexGen with poisoned xf_ram[0]=5.0f ---
                8'd0:  begin xf_we<=1; xf_addr<=16'h0000; xf_wdata<=32'h40A0_0000; step<=8'd1; end // POS_MTX[0][0]=5.0f
                8'd1:  begin xf_we<=1; xf_addr<=16'h0078; xf_wdata<=32'h3F00_0000; step<=8'd2; end // m00=0.5
                8'd2:  begin xf_we<=1; xf_addr<=16'h0079; xf_wdata<=32'h3E80_0000; step<=8'd3; end // m01=0.25
                8'd3:  begin xf_we<=1; xf_addr<=16'h007A; xf_wdata<=32'h3E00_0000; step<=8'd4; end // m02=0.125
                8'd4:  begin xf_we<=1; xf_addr<=16'h007B; xf_wdata<=32'h3D80_0000; step<=8'd5; end // m03=0.0625
                8'd5:  begin xf_we<=1; xf_addr<=16'h007C; xf_wdata<=32'h3E00_0000; step<=8'd6; end // m10=0.125
                8'd6:  begin xf_we<=1; xf_addr<=16'h007D; xf_wdata<=32'h3F00_0000; step<=8'd7; end // m11=0.5
                8'd7:  begin xf_we<=1; xf_addr<=16'h007E; xf_wdata<=32'h3E80_0000; step<=8'd8; end // m12=0.25
                8'd8:  begin xf_we<=1; xf_addr<=16'h007F; xf_wdata<=32'h3D80_0000; step<=8'd9; end // m13=0.0625
                8'd9:  begin xf_we<=1; xf_addr<=16'h1040; xf_wdata<=32'h0000_0280; step<=8'd10; end // src=TEX0(5), form=AB11(0), proj=2x4(0)
                8'd10: begin
                    if (xf_vin_r) begin
                        xf_vin <= '0;
                        xf_vin.pos_mtx    <= 6'd0;
                        xf_vin.tex_mtx[0] <= 6'd30;
                        xf_vin.pos_x      <= 32'h3F80_0000; // 1.0
                        xf_vin.pos_y      <= 32'h3F80_0000; // 1.0
                        xf_vin.pos_z      <= 32'h4080_0000; // 4.0
                        xf_vin.tex_u[0]   <= 32'h3F00_0000; // s=0.5
                        xf_vin.tex_v[0]   <= 32'h3E80_0000; // t=0.25
                        xf_vin_v          <= 1'b1;
                        step              <= 8'd11;
                    end
                end
                8'd11: begin
                    // Expected AB11:
                    // u = (0.5*0.5 + 0.25*0.25 + 0.125*1.0 + 0.0625) * 64 = 0.5 * 64 = 32.0 -> Q12.4 = 512 (0x0200)
                    // v = (0.125*0.5 + 0.5*0.25 + 0.25*1.0 + 0.0625) * 64 = 0.5 * 64 = 32.0 -> Q12.4 = 512 (0x0200)
                    if (xf_vout_v) begin
                        if (xf_vout.u[0] == 16'sd512 && xf_vout.v[0] == 16'sd512) begin
                            $display("[PASS] T1: XF 2D AB11 non-identity 2x4 texgen u=%0d v=%0d (expected 512, 512)", xf_vout.u[0], xf_vout.v[0]);
                            pass_cnt <= pass_cnt + 8'd1;
                        end else begin
                            $display("[FAIL] T1: XF 2D AB11 texgen u=%0d v=%0d (expected 512, 512)", xf_vout.u[0], xf_vout.v[0]);
                            fail_cnt <= fail_cnt + 8'd1;
                        end
                        step <= 8'd12;
                    end
                end

                // --- Test 2: XF 3D ABC1 TexGen (inputform=bit2=1, projection=bit1=0, sourcerow=GEOM=0) ---
                8'd12: begin xf_we<=1; xf_addr<=16'h0000; xf_wdata<=32'h3F80_0000; step<=8'd13; end // POS_MTX[0][0]=1.0f
                8'd13: begin xf_we<=1; xf_addr<=16'h1040; xf_wdata<=32'h0000_0004; step<=8'd14; end // src=GEOM(0), form=ABC1(bit2=1), proj=2x4(bit1=0)
                8'd14: begin
                    if (xf_vin_r) begin
                        xf_vin <= '0;
                        xf_vin.pos_mtx    <= 6'd0;
                        xf_vin.tex_mtx[0] <= 6'd30;
                        xf_vin.pos_x      <= 32'h3F00_0000; // vx=0.5
                        xf_vin.pos_y      <= 32'h3E80_0000; // vy=0.25
                        xf_vin.pos_z      <= 32'h4080_0000; // vz=4.0 (must multiply m02=0.125 -> 0.5, m12=0.25 -> 1.0!)
                        xf_vin_v          <= 1'b1;
                        step              <= 8'd15;
                    end
                end
                8'd15: begin
                    // Expected ABC1 with vz=4.0:
                    // u = (0.5*0.5 + 0.25*0.25 + 0.125*4.0 + 0.0625) * 64 = 0.875 * 64 = 56.0 -> Q12.4 = 896
                    // v = (0.125*0.5 + 0.5*0.25 + 0.25*4.0 + 0.0625) * 64 = 1.25  * 64 = 80.0 -> Q12.4 = 1280
                    if (xf_vout_v) begin
                        if (xf_vout.u[0] == 16'sd896 && xf_vout.v[0] == 16'sd1280) begin
                            $display("[PASS] T2: XF 3D ABC1 (bit2) texgen u=%0d v=%0d (expected 896, 1280)", xf_vout.u[0], xf_vout.v[0]);
                            pass_cnt <= pass_cnt + 8'd1;
                        end else begin
                            $display("[FAIL] T2: XF 3D ABC1 texgen u=%0d v=%0d (expected 896, 1280)", xf_vout.u[0], xf_vout.v[0]);
                            fail_cnt <= fail_cnt + 8'd1;
                        end
                        step <= 8'd20;
                    end
                end

                // --- Test 3: TEV Perspective Fog Far-Z Quotient Saturation ---
                // Set BP_FOG_P0 (A=1.0: exp=127=0x7F, mant=0 -> 20'h3F800),
                // BP_FOG_P1 (B_mag=0x800000), BP_FOG_P2 (B_shift=1 -> z_shifted=0xFFFF00, denom=0x1000000-0xFFFF00=0x100!),
                // BP_FOG_P3 (fsel=2 GX_FOG_LIN, proj=0 persp, C=0), BP_FOG_COL=0x40A0FF (sky cyan!)
                8'd20: begin tev_bp_we<=1; tev_bp_reg<=8'hEE; tev_bp_val<=24'h03F800; step<=8'd21; end
                8'd21: begin tev_bp_we<=1; tev_bp_reg<=8'hEF; tev_bp_val<=24'h800000; step<=8'd22; end
                8'd22: begin tev_bp_we<=1; tev_bp_reg<=8'hF0; tev_bp_val<=24'h000001; step<=8'd23; end
                8'd23: begin tev_bp_we<=1; tev_bp_reg<=8'hF1; tev_bp_val<=24'h400000; step<=8'd24; end
                8'd24: begin tev_bp_we<=1; tev_bp_reg<=8'hF2; tev_bp_val<=24'h40A0FF; step<=8'd25; end
                8'd25: begin tev_pix_v<=1; step<=8'd26; end
                8'd26: begin
                    if (tev_out_v) begin
                        // With tiny denom=0x100, fog_factor must saturate to 255 -> output ~ fog color (0x40, 0xA0, 0xFF)
                        if (tev_or >= 8'h3E && tev_og >= 8'h9E && tev_ob >= 8'hFD) begin
                            $display("[PASS] T3: TEV far-Z fog saturated cleanly RGB=(%02x,%02x,%02x)", tev_or, tev_og, tev_ob);
                            pass_cnt <= pass_cnt + 8'd1;
                        end else begin
                            $display("[FAIL] T3: TEV far-Z fog wrapped/failed RGB=(%02x,%02x,%02x)", tev_or, tev_og, tev_ob);
                            fail_cnt <= fail_cnt + 8'd1;
                        end
                        step <= 8'd30;
                    end
                end

                // --- Test 4: SI Controller Joybus ID + Origins + VBlank Polling (START & A) ---
                8'd30: begin si_req<=1; si_we<=1; si_off<=12'h080; si_wdata<=32'h0000_0000; step<=8'd31; end // cmd=0x00 ID
                8'd31: begin si_req<=1; si_we<=1; si_off<=12'h034; si_wdata<=32'h4001_0301; step<=8'd32; end // TSTART ch0
                8'd32: begin si_req<=1; si_we<=0; si_off<=12'h080; step<=8'd33; end
                8'd33: begin
                    cap_id <= si_rdata;
                    si_req<=1; si_we<=1; si_off<=12'h080; si_wdata<=32'h4100_0000; // cmd=0x41 Origins
                    step<=8'd34;
                end
                8'd34: begin si_req<=1; si_we<=1; si_off<=12'h034; si_wdata<=32'h4001_0A01; step<=8'd35; end
                8'd35: begin si_req<=1; si_we<=0; si_off<=12'h080; step<=8'd36; end
                8'd36: begin
                    cap_orig0 <= si_rdata;
                    si_req<=1; si_we<=1; si_off<=12'h030; si_wdata<=32'h00F7_0180; // SI_POLL EN0=bit7
                    step<=8'd37;
                end
                8'd37: begin si_btns<=16'h1000; si_vbl<=1'b1; step<=8'd38; end // Press START + VBlank!
                8'd38: begin si_req<=1; si_we<=0; si_off<=12'h004; step<=8'd39; end // Read INBUFH[0]
                8'd39: begin
                    cap_start <= si_rdata;
                    si_btns<=16'h0100; si_vbl<=1'b1; // Press A + VBlank!
                    step<=8'd40;
                end
                8'd40: begin si_req<=1; si_we<=0; si_off<=12'h004; step<=8'd41; end
                8'd41: begin
                    cap_a <= si_rdata;
                    step <= 8'd42;
                end
                8'd42: begin
                    if (cap_id == 32'h0900_0000 && cap_orig0 == 32'h0080_8080 &&
                        cap_start == 32'h1080_8080 && cap_a == 32'h0180_8080) begin
                        $display("[PASS] T4: SI Pad ID=%08x ORIG=%08x START=%08x A=%08x", cap_id, cap_orig0, cap_start, cap_a);
                        pass_cnt <= pass_cnt + 8'd1;
                    end else begin
                        $display("[FAIL] T4: SI Pad ID=%08x ORIG=%08x START=%08x A=%08x", cap_id, cap_orig0, cap_start, cap_a);
                        fail_cnt <= fail_cnt + 8'd1;
                    end
                    done <= 1'b1;
                    step <= 8'd43;
                end
                default: ;
            endcase
        end
    end
endmodule
