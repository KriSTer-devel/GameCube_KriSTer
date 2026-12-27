// flipper_gx_efb.sv — 100% PL GameCube 2 MB EFB (56xURAM288 RGB+Z + 74xRAMB36E2 8-bit Alpha)
// Phase 3 upgrades:
//   - Perspective-correct 1/w interpolation (triangle-normalized Q1.15 q0..q2 + 256-entry reciprocal LUT
//     + DSP48E2 Newton-Raphson step) for COLOR0, COLOR1, and TEXCOORD0..7 (full Q12.4 sub-texel precision)
//   - Full 640x528x8-bit EFB Alpha channel (exact 74 RAMB36E2 = 64 + 10, 9 rows per 72-bit word)
//     wired to BP_BLEND[4] alpha_update, DSTALPHA/INVDSTALPHA blending, clear_a, and CPU EFB peek/poke
//   - Full PE_COPY_EXECUTE (BP 0x52) EFB->Texture copy formats:
//     GX_TF_I8, IA4, IA8, RGB565, RGB5A3, RGBA8, GX_CTF_A8/R8/G8/B8/RG8/GB8, and GX_TF_Z24X8
`timescale 1ns / 1ps

module efb_uram_bank #(
    parameter int DEPTH = 28672 // 7 x 4096 rows = 7 URAM288
) (
    input  logic        clk,
    input  logic        en,
    input  logic [8:0]  we,     // 9 byte-write enables for 72-bit word
    input  logic [14:0] addr,
    input  logic [71:0] wdata,
    output logic [71:0] rdata
);
    (* ram_style = "ultra" *) logic [71:0] mem [0:DEPTH-1];
    logic [71:0] rd_stage0;

    always_ff @(posedge clk) begin
        if (en) begin
            for (int b = 0; b < 9; b++) begin
                if (we[b]) mem[addr][b*8 +: 8] <= wdata[b*8 +: 8];
            end
            rd_stage0 <= mem[addr];
        end
        rdata <= rd_stage0;
    end
endmodule

module efb_alpha_bram #(
    parameter int DEPTH = 32768, // 32768x72b = 64 RAMB36E2, 5120x72b = 10 RAMB36E2 (total 74 RAMB36E2)
    parameter int AW    = 15
) (
    input  logic          clk,
    input  logic          en,
    input  logic [8:0]    we,
    input  logic [AW-1:0] addr,
    input  logic [71:0]   wdata,
    output logic [71:0]   rdata
);
    (* ram_style = "block" *) logic [71:0] mem [0:DEPTH-1];
    logic [71:0] rd_stage0;

    always_ff @(posedge clk) begin
        if (en) begin
            for (int b = 0; b < 9; b++) begin
                if (we[b]) mem[addr][b*8 +: 8] <= wdata[b*8 +: 8];
            end
            rd_stage0 <= mem[addr];
        end
        rdata <= rd_stage0;
    end
endmodule

module flipper_gx_efb
    import gc_types_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,

    // BP Register Write Snoop
    input  logic        bp_we,
    input  logic [7:0]  bp_reg,
    input  logic [23:0] bp_val,

    // Triangle Input from CP/XF
    input  logic        tri_valid,
    output logic        tri_ready,
    input  gx_tri_t     tri_in,

    // TEV Handshake (to flipper_gx_tev)
    output logic        tev_pix_valid,
    output logic [7:0]  tev_ras_r,  tev_ras_g,  tev_ras_b,  tev_ras_a,
    output logic [7:0]  tev_ras1_r, tev_ras1_g, tev_ras1_b, tev_ras1_a,
    output logic [7:0][23:0] tev_u_texel,
    output logic [7:0][23:0] tev_v_texel,
    output logic [23:0] tev_pix_z,
    input  logic        tev_out_valid,
    input  logic        tev_out_alpha_pass,
    input  logic [7:0]  tev_out_r, tev_out_g, tev_out_b, tev_out_a,
    input  logic [23:0] tev_out_ztex,

    // BP Rasterizer Config
    input  logic        bp_z_enable,
    input  logic [2:0]  bp_z_func,
    input  logic        bp_z_update,
    input  logic        bp_color_update,
    input  logic [1:0]  bp_cull_mode,
    input  logic [9:0]  bp_scissor_x0,
    input  logic [9:0]  bp_scissor_y0,
    input  logic [9:0]  bp_scissor_x1,
    input  logic [9:0]  bp_scissor_y1,

    // Copy / Clear Command from CP
    input  logic        copy_start,
    input  logic        copy_to_xfb,
    input  logic        copy_clear,
    input  logic [9:0]  copy_src_x,
    input  logic [9:0]  copy_src_y,
    input  logic [9:0]  copy_w,
    input  logic [9:0]  copy_h,
    input  logic [24:0] copy_dst_addr,
    input  logic [15:0] copy_stride,
    input  logic [7:0]  clear_a,
    input  logic [7:0]  clear_r,
    input  logic [7:0]  clear_g,
    input  logic [7:0]  clear_b,
    input  logic [23:0] clear_z,
    output logic        efb_busy,
    output logic [4:0]  dbg_efb_st,

    // Direct CPU EFB Peek/Poke Port (0xC800_0000..0xC87F_FFFF)
    input  logic        cpu_efb_req,
    input  logic        cpu_efb_we,
    input  logic [23:0] cpu_efb_addr,
    input  logic [31:0] cpu_efb_wdata,
    output logic        cpu_efb_ready,
    output logic [31:0] cpu_efb_rdata,

    // MEM1 DMA Write Port -> flipper_mi Master 1 (EFB -> XFB / TEX)
    output logic        dma_req,
    output logic        dma_we,
    output logic [24:0] dma_addr,
    output logic [31:0] dma_wdata,
    input  logic        dma_ready
);

    // -------------------------------------------------------------------------
    // BP_BLEND (0x41), BP_GENMODE (0x00), PE_CTRL (0x43), COPY (0x4E/0x52)
    // -------------------------------------------------------------------------
    logic [23:0] bp_blend_reg;
    logic [3:0]  bp_num_texgens;
    logic        bp_zcomp_before_tex; // BP 0x43[6]
    logic [2:0]  bp_pe_fmt;           // BP 0x43[2:0]: 3 = Z24 copy mode
    logic [1:0]  bp_ztex_op;          // BP 0xF5[3:2]
    logic [8:0]  bp_copy_yscale;      // BP 0x4E[8:0]
    logic [3:0]  bp_copy_fmt;         // BP 0x52 {bit3, bits[6:4]}
    logic        bp_copy_half;        // BP 0x52[9]
    logic        bp_copy_ys_en;       // BP 0x52[10]

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bp_blend_reg        <= 24'h00_0018; // color_upd=1, alpha_upd=1, blend_en=0
            bp_num_texgens      <= 4'd1;
            bp_zcomp_before_tex <= 1'b1;
            bp_pe_fmt           <= 3'd0;
            bp_ztex_op          <= 2'd0;
            bp_copy_yscale      <= 9'd256;
            bp_copy_fmt         <= 4'd6;
            bp_copy_half        <= 1'b0;
            bp_copy_ys_en       <= 1'b0;
        end else if (bp_we) begin
            if (bp_reg == BP_GENMODE) bp_num_texgens      <= bp_val[3:0];
            if (bp_reg == BP_BLEND)   bp_blend_reg        <= bp_val;
            if (bp_reg == 8'h43) begin
                bp_pe_fmt           <= bp_val[2:0];
                bp_zcomp_before_tex <= bp_val[6];
            end
            if (bp_reg == 8'h4E)      bp_copy_yscale      <= bp_val[8:0];
            if (bp_reg == 8'h52) begin
                bp_copy_fmt         <= {bp_val[3], bp_val[6:4]};
                bp_copy_half        <= bp_val[9];
                bp_copy_ys_en       <= bp_val[10];
            end
            if (bp_reg == 8'hF5)      bp_ztex_op          <= bp_val[3:2];
        end
    end
    wire       blend_en        = bp_blend_reg[0];
    wire       logic_en        = bp_blend_reg[1];
    wire       bp_alpha_update = bp_blend_reg[4];
    wire       blend_sub       = bp_blend_reg[11];
    wire [3:0] logic_op        = bp_blend_reg[15:12];
    wire [2:0] blend_dst_f     = bp_blend_reg[7:5];
    wire [2:0] blend_src_f     = bp_blend_reg[10:8];
    wire [3:0] active_tc_cnt   = (bp_num_texgens == 4'd0) ? 4'd1 : (bp_num_texgens > 4'd8 ? 4'd8 : bp_num_texgens);

    // -------------------------------------------------------------------------
    // 56 x URAM288 Native 640x528x48-bit (RGB888 + Z24) + 74 x RAMB36E2 8-bit Alpha
    // -------------------------------------------------------------------------
    logic        uram_en;
    logic        uram_wr_color;
    logic        uram_wr_z;
    logic        uram_wr_alpha;
    logic [9:0]  uram_x;
    logic [9:0]  uram_y;
    logic [23:0] uram_wcolor;
    logic [23:0] uram_wz;
    logic [7:0]  uram_walpha;

    wire [1:0]  bank_sel  = uram_x[1:0];
    wire [7:0]  x_group   = uram_x[9:2];
    logic [7:0] y_div3;
    logic [1:0] row_sub;
    always_comb begin
        y_div3  = 8'((18'(uram_y) * 18'd342) >> 10);
        row_sub = 2'(uram_y - (10'(y_div3) * 10'd3));
        if (uram_y >= (10'(y_div3) * 10'd3 + 10'd3)) begin
            y_div3  = y_div3 + 8'd1;
            row_sub = 2'(uram_y - (10'(y_div3) * 10'd3));
        end
    end
    wire [14:0] bank_addr = {y_div3, 7'd0} + {2'b00, y_div3, 5'd0} + {7'd0, x_group};

    // 9-row packed Alpha BRAM addressing (exact 37,760 x 72b = 64 + 10 = 74 RAMB36E2)
    logic [5:0]  y_div9;
    logic [3:0]  y_mod9;
    always_comb begin
        y_div9 = 6'((18'(uram_y) * 18'd114) >> 10);
        if (uram_y >= (10'(y_div9) * 10'd9 + 10'd9))
            y_div9 = y_div9 + 6'd1;
        y_mod9 = 4'(uram_y - (10'(y_div9) * 10'd9));
    end
    wire [15:0] alpha_addr   = ({1'b0, y_div9, 9'd0} + {3'd0, y_div9, 7'd0}) + {6'd0, uram_x}; // y_div9*640 + x
    wire        alpha_use_lo = alpha_addr[15]; // 0..32767 -> hi(64 BRAM), 32768..37759 -> lo(10 BRAM)
    wire [8:0]  alpha_we9    = uram_wr_alpha ? (9'd1 << y_mod9) : 9'd0;
    wire [71:0] alpha_wdata  = {9{uram_walpha}};
    logic [71:0] alpha_rd_hi, alpha_rd_lo;

    efb_alpha_bram #(.DEPTH(32768), .AW(15)) u_alpha_hi (
        .clk(clk), .en(uram_en && !alpha_use_lo), .we((uram_en && !alpha_use_lo) ? alpha_we9 : 9'd0),
        .addr(alpha_addr[14:0]), .wdata(alpha_wdata), .rdata(alpha_rd_hi)
    );
    efb_alpha_bram #(.DEPTH(5120), .AW(13)) u_alpha_lo (
        .clk(clk), .en(uram_en && alpha_use_lo), .we((uram_en && alpha_use_lo) ? alpha_we9 : 9'd0),
        .addr(alpha_addr[12:0]), .wdata(alpha_wdata), .rdata(alpha_rd_lo)
    );

    logic [8:0]  we_lo, we_hi;
    logic [71:0] wr_lo, wr_hi;
    always_comb begin
        we_lo = 9'd0; we_hi = 9'd0;
        wr_lo = 72'd0; wr_hi = 72'd0;
        case (row_sub)
            2'd0: begin
                wr_lo[23:0]  = uram_wcolor;
                wr_lo[47:24] = uram_wz;
                we_lo[2:0]   = {3{uram_wr_color}};
                we_lo[5:3]   = {3{uram_wr_z}};
            end
            2'd1: begin
                wr_lo[71:48] = uram_wcolor;
                wr_hi[23:0]  = uram_wz;
                we_lo[8:6]   = {3{uram_wr_color}};
                we_hi[2:0]   = {3{uram_wr_z}};
            end
            default: begin
                wr_hi[47:24] = uram_wcolor;
                wr_hi[71:48] = uram_wz;
                we_hi[5:3]   = {3{uram_wr_color}};
                we_hi[8:6]   = {3{uram_wr_z}};
            end
        endcase
    end

    logic [71:0] bank_rd_lo [0:3];
    logic [71:0] bank_rd_hi [0:3];
    genvar gi;
    generate
        for (gi = 0; gi < 4; gi = gi + 1) begin : gen_efb_bank
            wire b_en = uram_en && (bank_sel == gi[1:0]);
            efb_uram_bank #(.DEPTH(28672)) u_lo (
                .clk(clk), .en(b_en), .we(b_en ? we_lo : 9'd0),
                .addr(bank_addr), .wdata(wr_lo), .rdata(bank_rd_lo[gi])
            );
            efb_uram_bank #(.DEPTH(28672)) u_hi (
                .clk(clk), .en(b_en), .we(b_en ? we_hi : 9'd0),
                .addr(bank_addr), .wdata(wr_hi), .rdata(bank_rd_hi[gi])
            );
        end
    endgenerate

    logic [1:0] bank_d1, bank_d2, sub_d1, sub_d2;
    logic [3:0] ymod9_d1, ymod9_d2;
    logic       alo_d1, alo_d2;
    always_ff @(posedge clk) begin
        bank_d1  <= bank_sel;     bank_d2  <= bank_d1;
        sub_d1   <= row_sub;      sub_d2   <= sub_d1;
        ymod9_d1 <= y_mod9;       ymod9_d2 <= ymod9_d1;
        alo_d1   <= alpha_use_lo; alo_d2   <= alo_d1;
    end

    wire [143:0] rd_word144 = {bank_rd_hi[bank_d2], bank_rd_lo[bank_d2]};
    logic [47:0] rd_pix48;
    always_comb begin
        case (sub_d2)
            2'd0:    rd_pix48 = rd_word144[47:0];
            2'd1:    rd_pix48 = rd_word144[95:48];
            default: rd_pix48 = rd_word144[143:96];
        endcase
    end
    wire [23:0] rd_color24 = rd_pix48[23:0];
    wire [23:0] rd_z24     = rd_pix48[47:24];
    wire [71:0] rd_alpha72 = alo_d2 ? alpha_rd_lo : alpha_rd_hi;
    logic [7:0] rd_alpha8;
    always_comb begin
        case (ymod9_d2)
            4'd0: rd_alpha8 = rd_alpha72[7:0];
            4'd1: rd_alpha8 = rd_alpha72[15:8];
            4'd2: rd_alpha8 = rd_alpha72[23:16];
            4'd3: rd_alpha8 = rd_alpha72[31:24];
            4'd4: rd_alpha8 = rd_alpha72[39:32];
            4'd5: rd_alpha8 = rd_alpha72[47:40];
            4'd6: rd_alpha8 = rd_alpha72[55:48];
            4'd7: rd_alpha8 = rd_alpha72[63:56];
            default: rd_alpha8 = rd_alpha72[71:64];
        endcase
    end

    // -------------------------------------------------------------------------
    // Helpers: Reciprocal LUT (for 1/q perspective), BT.601, Z Compare, PE Blend
    // -------------------------------------------------------------------------
    function automatic logic [15:0] rcp_lut(input logic [7:0] idx);
        case (idx)
            8'd0: rcp_lut = 16'd32704; 8'd1: rcp_lut = 16'd32577; 8'd2: rcp_lut = 16'd32451; 8'd3: rcp_lut = 16'd32326;
            8'd4: rcp_lut = 16'd32202; 8'd5: rcp_lut = 16'd32079; 8'd6: rcp_lut = 16'd31957; 8'd7: rcp_lut = 16'd31835;
            8'd8: rcp_lut = 16'd31715; 8'd9: rcp_lut = 16'd31596; 8'd10: rcp_lut = 16'd31477; 8'd11: rcp_lut = 16'd31359;
            8'd12: rcp_lut = 16'd31242; 8'd13: rcp_lut = 16'd31127; 8'd14: rcp_lut = 16'd31011; 8'd15: rcp_lut = 16'd30897;
            8'd16: rcp_lut = 16'd30784; 8'd17: rcp_lut = 16'd30671; 8'd18: rcp_lut = 16'd30560; 8'd19: rcp_lut = 16'd30449;
            8'd20: rcp_lut = 16'd30339; 8'd21: rcp_lut = 16'd30229; 8'd22: rcp_lut = 16'd30121; 8'd23: rcp_lut = 16'd30013;
            8'd24: rcp_lut = 16'd29906; 8'd25: rcp_lut = 16'd29800; 8'd26: rcp_lut = 16'd29694; 8'd27: rcp_lut = 16'd29589;
            8'd28: rcp_lut = 16'd29485; 8'd29: rcp_lut = 16'd29382; 8'd30: rcp_lut = 16'd29280; 8'd31: rcp_lut = 16'd29178;
            8'd32: rcp_lut = 16'd29077; 8'd33: rcp_lut = 16'd28976; 8'd34: rcp_lut = 16'd28876; 8'd35: rcp_lut = 16'd28777;
            8'd36: rcp_lut = 16'd28679; 8'd37: rcp_lut = 16'd28581; 8'd38: rcp_lut = 16'd28484; 8'd39: rcp_lut = 16'd28388;
            8'd40: rcp_lut = 16'd28292; 8'd41: rcp_lut = 16'd28197; 8'd42: rcp_lut = 16'd28103; 8'd43: rcp_lut = 16'd28009;
            8'd44: rcp_lut = 16'd27916; 8'd45: rcp_lut = 16'd27823; 8'd46: rcp_lut = 16'd27731; 8'd47: rcp_lut = 16'd27640;
            8'd48: rcp_lut = 16'd27549; 8'd49: rcp_lut = 16'd27459; 8'd50: rcp_lut = 16'd27369; 8'd51: rcp_lut = 16'd27280;
            8'd52: rcp_lut = 16'd27192; 8'd53: rcp_lut = 16'd27104; 8'd54: rcp_lut = 16'd27016; 8'd55: rcp_lut = 16'd26930;
            8'd56: rcp_lut = 16'd26844; 8'd57: rcp_lut = 16'd26758; 8'd58: rcp_lut = 16'd26673; 8'd59: rcp_lut = 16'd26588;
            8'd60: rcp_lut = 16'd26504; 8'd61: rcp_lut = 16'd26421; 8'd62: rcp_lut = 16'd26338; 8'd63: rcp_lut = 16'd26255;
            8'd64: rcp_lut = 16'd26174; 8'd65: rcp_lut = 16'd26092; 8'd66: rcp_lut = 16'd26011; 8'd67: rcp_lut = 16'd25931;
            8'd68: rcp_lut = 16'd25851; 8'd69: rcp_lut = 16'd25771; 8'd70: rcp_lut = 16'd25693; 8'd71: rcp_lut = 16'd25614;
            8'd72: rcp_lut = 16'd25536; 8'd73: rcp_lut = 16'd25459; 8'd74: rcp_lut = 16'd25382; 8'd75: rcp_lut = 16'd25305;
            8'd76: rcp_lut = 16'd25229; 8'd77: rcp_lut = 16'd25153; 8'd78: rcp_lut = 16'd25078; 8'd79: rcp_lut = 16'd25003;
            8'd80: rcp_lut = 16'd24929; 8'd81: rcp_lut = 16'd24855; 8'd82: rcp_lut = 16'd24782; 8'd83: rcp_lut = 16'd24709;
            8'd84: rcp_lut = 16'd24636; 8'd85: rcp_lut = 16'd24564; 8'd86: rcp_lut = 16'd24492; 8'd87: rcp_lut = 16'd24421;
            8'd88: rcp_lut = 16'd24350; 8'd89: rcp_lut = 16'd24280; 8'd90: rcp_lut = 16'd24210; 8'd91: rcp_lut = 16'd24140;
            8'd92: rcp_lut = 16'd24071; 8'd93: rcp_lut = 16'd24002; 8'd94: rcp_lut = 16'd23933; 8'd95: rcp_lut = 16'd23865;
            8'd96: rcp_lut = 16'd23797; 8'd97: rcp_lut = 16'd23730; 8'd98: rcp_lut = 16'd23663; 8'd99: rcp_lut = 16'd23597;
            8'd100: rcp_lut = 16'd23530; 8'd101: rcp_lut = 16'd23465; 8'd102: rcp_lut = 16'd23399; 8'd103: rcp_lut = 16'd23334;
            8'd104: rcp_lut = 16'd23269; 8'd105: rcp_lut = 16'd23205; 8'd106: rcp_lut = 16'd23141; 8'd107: rcp_lut = 16'd23077;
            8'd108: rcp_lut = 16'd23014; 8'd109: rcp_lut = 16'd22951; 8'd110: rcp_lut = 16'd22888; 8'd111: rcp_lut = 16'd22826;
            8'd112: rcp_lut = 16'd22764; 8'd113: rcp_lut = 16'd22703; 8'd114: rcp_lut = 16'd22641; 8'd115: rcp_lut = 16'd22580;
            8'd116: rcp_lut = 16'd22520; 8'd117: rcp_lut = 16'd22459; 8'd118: rcp_lut = 16'd22399; 8'd119: rcp_lut = 16'd22340;
            8'd120: rcp_lut = 16'd22280; 8'd121: rcp_lut = 16'd22221; 8'd122: rcp_lut = 16'd22163; 8'd123: rcp_lut = 16'd22104;
            8'd124: rcp_lut = 16'd22046; 8'd125: rcp_lut = 16'd21988; 8'd126: rcp_lut = 16'd21931; 8'd127: rcp_lut = 16'd21874;
            8'd128: rcp_lut = 16'd21817; 8'd129: rcp_lut = 16'd21760; 8'd130: rcp_lut = 16'd21704; 8'd131: rcp_lut = 16'd21648;
            8'd132: rcp_lut = 16'd21592; 8'd133: rcp_lut = 16'd21537; 8'd134: rcp_lut = 16'd21482; 8'd135: rcp_lut = 16'd21427;
            8'd136: rcp_lut = 16'd21372; 8'd137: rcp_lut = 16'd21318; 8'd138: rcp_lut = 16'd21264; 8'd139: rcp_lut = 16'd21210;
            8'd140: rcp_lut = 16'd21157; 8'd141: rcp_lut = 16'd21103; 8'd142: rcp_lut = 16'd21050; 8'd143: rcp_lut = 16'd20998;
            8'd144: rcp_lut = 16'd20945; 8'd145: rcp_lut = 16'd20893; 8'd146: rcp_lut = 16'd20841; 8'd147: rcp_lut = 16'd20790;
            8'd148: rcp_lut = 16'd20738; 8'd149: rcp_lut = 16'd20687; 8'd150: rcp_lut = 16'd20636; 8'd151: rcp_lut = 16'd20586;
            8'd152: rcp_lut = 16'd20535; 8'd153: rcp_lut = 16'd20485; 8'd154: rcp_lut = 16'd20435; 8'd155: rcp_lut = 16'd20385;
            8'd156: rcp_lut = 16'd20336; 8'd157: rcp_lut = 16'd20287; 8'd158: rcp_lut = 16'd20238; 8'd159: rcp_lut = 16'd20189;
            8'd160: rcp_lut = 16'd20141; 8'd161: rcp_lut = 16'd20092; 8'd162: rcp_lut = 16'd20044; 8'd163: rcp_lut = 16'd19997;
            8'd164: rcp_lut = 16'd19949; 8'd165: rcp_lut = 16'd19902; 8'd166: rcp_lut = 16'd19855; 8'd167: rcp_lut = 16'd19808;
            8'd168: rcp_lut = 16'd19761; 8'd169: rcp_lut = 16'd19715; 8'd170: rcp_lut = 16'd19668; 8'd171: rcp_lut = 16'd19622;
            8'd172: rcp_lut = 16'd19577; 8'd173: rcp_lut = 16'd19531; 8'd174: rcp_lut = 16'd19486; 8'd175: rcp_lut = 16'd19441;
            8'd176: rcp_lut = 16'd19396; 8'd177: rcp_lut = 16'd19351; 8'd178: rcp_lut = 16'd19306; 8'd179: rcp_lut = 16'd19262;
            8'd180: rcp_lut = 16'd19218; 8'd181: rcp_lut = 16'd19174; 8'd182: rcp_lut = 16'd19130; 8'd183: rcp_lut = 16'd19087;
            8'd184: rcp_lut = 16'd19043; 8'd185: rcp_lut = 16'd19000; 8'd186: rcp_lut = 16'd18957; 8'd187: rcp_lut = 16'd18915;
            8'd188: rcp_lut = 16'd18872; 8'd189: rcp_lut = 16'd18830; 8'd190: rcp_lut = 16'd18787; 8'd191: rcp_lut = 16'd18745;
            8'd192: rcp_lut = 16'd18704; 8'd193: rcp_lut = 16'd18662; 8'd194: rcp_lut = 16'd18621; 8'd195: rcp_lut = 16'd18579;
            8'd196: rcp_lut = 16'd18538; 8'd197: rcp_lut = 16'd18497; 8'd198: rcp_lut = 16'd18457; 8'd199: rcp_lut = 16'd18416;
            8'd200: rcp_lut = 16'd18376; 8'd201: rcp_lut = 16'd18336; 8'd202: rcp_lut = 16'd18296; 8'd203: rcp_lut = 16'd18256;
            8'd204: rcp_lut = 16'd18216; 8'd205: rcp_lut = 16'd18177; 8'd206: rcp_lut = 16'd18138; 8'd207: rcp_lut = 16'd18098;
            8'd208: rcp_lut = 16'd18059; 8'd209: rcp_lut = 16'd18021; 8'd210: rcp_lut = 16'd17982; 8'd211: rcp_lut = 16'd17944;
            8'd212: rcp_lut = 16'd17905; 8'd213: rcp_lut = 16'd17867; 8'd214: rcp_lut = 16'd17829; 8'd215: rcp_lut = 16'd17791;
            8'd216: rcp_lut = 16'd17754; 8'd217: rcp_lut = 16'd17716; 8'd218: rcp_lut = 16'd17679; 8'd219: rcp_lut = 16'd17642;
            8'd220: rcp_lut = 16'd17605; 8'd221: rcp_lut = 16'd17568; 8'd222: rcp_lut = 16'd17531; 8'd223: rcp_lut = 16'd17494;
            8'd224: rcp_lut = 16'd17458; 8'd225: rcp_lut = 16'd17422; 8'd226: rcp_lut = 16'd17386; 8'd227: rcp_lut = 16'd17350;
            8'd228: rcp_lut = 16'd17314; 8'd229: rcp_lut = 16'd17278; 8'd230: rcp_lut = 16'd17243; 8'd231: rcp_lut = 16'd17207;
            8'd232: rcp_lut = 16'd17172; 8'd233: rcp_lut = 16'd17137; 8'd234: rcp_lut = 16'd17102; 8'd235: rcp_lut = 16'd17067;
            8'd236: rcp_lut = 16'd17033; 8'd237: rcp_lut = 16'd16998; 8'd238: rcp_lut = 16'd16964; 8'd239: rcp_lut = 16'd16930;
            8'd240: rcp_lut = 16'd16895; 8'd241: rcp_lut = 16'd16862; 8'd242: rcp_lut = 16'd16828; 8'd243: rcp_lut = 16'd16794;
            8'd244: rcp_lut = 16'd16760; 8'd245: rcp_lut = 16'd16727; 8'd246: rcp_lut = 16'd16694; 8'd247: rcp_lut = 16'd16661;
            8'd248: rcp_lut = 16'd16628; 8'd249: rcp_lut = 16'd16595; 8'd250: rcp_lut = 16'd16562; 8'd251: rcp_lut = 16'd16529;
            8'd252: rcp_lut = 16'd16497; 8'd253: rcp_lut = 16'd16464; 8'd254: rcp_lut = 16'd16432; 8'd255: rcp_lut = 16'd16400;
        endcase
    endfunction

    function automatic logic [3:0] clz16(input logic [15:0] v);
        if (v[15]) clz16 = 4'd0;
        else if (v[14]) clz16 = 4'd1;
        else if (v[13]) clz16 = 4'd2;
        else if (v[12]) clz16 = 4'd3;
        else if (v[11]) clz16 = 4'd4;
        else if (v[10]) clz16 = 4'd5;
        else if (v[9])  clz16 = 4'd6;
        else if (v[8])  clz16 = 4'd7;
        else if (v[7])  clz16 = 4'd8;
        else if (v[6])  clz16 = 4'd9;
        else if (v[5])  clz16 = 4'd10;
        else if (v[4])  clz16 = 4'd11;
        else if (v[3])  clz16 = 4'd12;
        else if (v[2])  clz16 = 4'd13;
        else if (v[1])  clz16 = 4'd14;
        else            clz16 = 4'd15;
    endfunction

    function automatic logic [7:0] clamp8_s(input logic signed [18:0] v);
        if (v < 19'sd0)        clamp8_s = 8'd0;
        else if (v > 19'sd255) clamp8_s = 8'd255;
        else                   clamp8_s = v[7:0];
    endfunction

    function automatic logic [23:0] rgb_to_ycbcr(input logic [23:0] rgb);
        logic signed [18:0] r, g, b, y, cb, cr;
        begin
            r  = $signed({11'd0, rgb[23:16]});
            g  = $signed({11'd0, rgb[15:8]});
            b  = $signed({11'd0, rgb[7:0]});
            y  = ((((r <<< 6) + (r <<< 1)) + ((g <<< 7) + g) + ((b <<< 4) + (b <<< 3) + b) + 19'sd128) >>> 8) + 19'sd16;
            cb = (((-((r <<< 5) + (r <<< 2) + (r <<< 1)) - ((g <<< 6) + (g <<< 3) + (g <<< 1)) + ((b <<< 7) - (b <<< 4))) + 19'sd128) >>> 8) + 19'sd128;
            cr = (((((r <<< 7) - (r <<< 4)) - ((g <<< 6) + (g <<< 4) + (g <<< 3) + (g <<< 2) + (g <<< 1)) - ((b <<< 4) + (b <<< 1))) + 19'sd128) >>> 8) + 19'sd128;
            rgb_to_ycbcr = {clamp8_s(y), clamp8_s(cb), clamp8_s(cr)};
        end
    endfunction

    function automatic logic z_compare(input logic [2:0] fn, input logic [23:0] z_new, input logic [23:0] z_old);
        case (fn)
            3'd0: z_compare = 1'b0;
            3'd1: z_compare = (z_new <  z_old);
            3'd2: z_compare = (z_new == z_old);
            3'd3: z_compare = (z_new <= z_old);
            3'd4: z_compare = (z_new >  z_old);
            3'd5: z_compare = (z_new != z_old);
            3'd6: z_compare = (z_new >= z_old);
            3'd7: z_compare = 1'b1;
        endcase
    endfunction

    function automatic logic [8:0] blend_factor_ch(
        input logic [2:0] f,
        input logic [7:0] other_c,
        input logic [7:0] src_a,
        input logic [7:0] dst_a
    );
        case (f)
            3'd0: blend_factor_ch = 9'd0;                                         // ZERO
            3'd1: blend_factor_ch = 9'd256;                                       // ONE
            3'd2: blend_factor_ch = {1'b0, other_c} + {8'd0, other_c[7]};         // SRCCLR/DSTCLR
            3'd3: blend_factor_ch = 9'd256 - ({1'b0, other_c} + {8'd0, other_c[7]});
            3'd4: blend_factor_ch = {1'b0, src_a} + {8'd0, src_a[7]};             // SRCALPHA
            3'd5: blend_factor_ch = 9'd256 - ({1'b0, src_a} + {8'd0, src_a[7]});  // INVSRCALPHA
            3'd6: blend_factor_ch = {1'b0, dst_a} + {8'd0, dst_a[7]};             // DSTALPHA (real 8-bit EFB alpha!)
            3'd7: blend_factor_ch = 9'd256 - ({1'b0, dst_a} + {8'd0, dst_a[7]});  // INVDSTALPHA
        endcase
    endfunction

    function automatic logic [7:0] logic_op8(input logic [7:0] sc, input logic [7:0] dc, input logic [3:0] op);
        case (op)
            4'h0: logic_op8 = 8'h00;          // CLEAR
            4'h1: logic_op8 = sc & dc;        // AND
            4'h2: logic_op8 = sc & ~dc;       // REVAND
            4'h3: logic_op8 = sc;             // COPY
            4'h4: logic_op8 = ~sc & dc;       // INVAND
            4'h5: logic_op8 = dc;             // NOOP
            4'h6: logic_op8 = sc ^ dc;        // XOR
            4'h7: logic_op8 = sc | dc;        // OR
            4'h8: logic_op8 = ~(sc | dc);     // NOR
            4'h9: logic_op8 = ~(sc ^ dc);     // EQUIV
            4'hA: logic_op8 = ~dc;            // INV
            4'hB: logic_op8 = sc | ~dc;       // REVOR
            4'hC: logic_op8 = ~sc;            // INVCOPY
            4'hD: logic_op8 = ~sc | dc;       // INVOR
            4'hE: logic_op8 = ~(sc & dc);     // NAND
            4'hF: logic_op8 = 8'hFF;          // SET
        endcase
    endfunction

    function automatic logic [7:0] blend_ch(
        input logic [7:0] sc,
        input logic [7:0] dc,
        input logic [7:0] sa,
        input logic [7:0] da,
        input logic       en,
        input logic       sub,
        input logic [2:0] sf,
        input logic [2:0] df
    );
        logic [8:0] sfac, dfac;
        logic signed [18:0] s_term, d_term, res;
        begin
            if (!en) begin
                blend_ch = sc;
            end else if (sub) begin
                res = $signed({11'd0, dc}) - $signed({11'd0, sc});
                blend_ch = clamp8_s(res);
            end else begin
                sfac   = blend_factor_ch(sf, dc, sa, da);
                dfac   = blend_factor_ch(df, sc, sa, da);
                s_term = $signed({2'b00, 17'(sc) * 17'(sfac)});
                d_term = $signed({2'b00, 17'(dc) * 17'(dfac)});
                res    = (s_term + d_term + 19'sd128) >>> 8;
                blend_ch = clamp8_s(res);
            end
        end
    endfunction

    function automatic logic [7:0] lerp8_u(input logic [7:0] a, input logic [7:0] b, input logic [7:0] f);
        logic [16:0] inv_f, prod;
        begin
            inv_f   = 17'd256 - {9'd0, f};
            prod    = ({9'd0, a} * inv_f) + ({9'd0, b} * {9'd0, f}) + 17'd128;
            lerp8_u = prod[15:8];
        end
    endfunction

    // -------------------------------------------------------------------------
    // Main EFB Rasterizer + Perspective 1/w + TEV + Blend + Copy + CPU Peek/Poke FSM
    // -------------------------------------------------------------------------
    typedef enum logic [5:0] {
        ST_IDLE,
        ST_TRI_SETUP,
        ST_TRI_DIV,
        ST_TRI_STEP,
        ST_TRI_INTERP,
        ST_TRI_PERSP0,
        ST_TRI_PERSP1,
        ST_TRI_ZREAD_W1,
        ST_TRI_TC_LOOP,
        ST_TRI_ZREAD_W2,
        ST_TRI_TEV_WAIT,
        ST_TRI_BLEND_WR,
        ST_COPY_RD0,
        ST_COPY_RD1,
        ST_COPY_W0,
        ST_COPY_CAP0,
        ST_COPY_CAP1,
        ST_COPY_BRD0,
        ST_COPY_BRD1,
        ST_COPY_BW0,
        ST_COPY_BCAP0,
        ST_COPY_BCAP1,
        ST_COPY_PACK_DMA,
        ST_COPY_DMA_WAIT,
        ST_TCOPY_RD,
        ST_TCOPY_W1,
        ST_TCOPY_W2,
        ST_TCOPY_CAP,
        ST_TCOPY_DMA,
        ST_CLEAR_ONLY,
        ST_CPU_RD_W1,
        ST_CPU_RD_W2,
        ST_CPU_RD_W3
    } efb_st_t;

    efb_st_t st;
    assign efb_busy   = (st != ST_IDLE);
    assign dbg_efb_st = st;
    assign tri_ready = (st == ST_IDLE) && !copy_start && !cpu_efb_req;

    // Triangle working registers
    logic signed [15:0] vx0, vy0, vx1, vy1, vx2, vy2;
    logic [23:0]        vz0, vz1, vz2;
    logic [31:0]        vinvw0, vinvw1, vinvw2;
    logic [15:0]        vq0, vq1, vq2; // Triangle-normalized Q1.15 1/w
    logic               tri_is_persp;
    logic [7:0]         vr0, vg0, vb0, va0, vr1, vg1, vb1, va1, vr2, vg2, vb2, va2;
    logic [7:0]         vr0_1, vg0_1, vb0_1, va0_1, vr1_1, vg1_1, vb1_1, va1_1, vr2_1, vg2_1, vb2_1, va2_1;
    logic [7:0][23:0]   vu0, vv0, vu1, vv1, vu2, vv2;

    logic signed [31:0] area2;
    logic [9:0]         min_x, max_x, min_y, max_y, px, py;
    logic signed [31:0] de0_dx, de0_dy, de1_dx, de1_dy, de2_dx, de2_dy;
    logic signed [31:0] e0_row, e1_row, e2_row, e0_cur, e1_cur, e2_cur;
    logic               e0_tl, e1_tl, e2_tl;

    // 32-cycle reciprocal divider for inv_area (with area_sh for large +-8192 triangles)
    logic [31:0]        div_num, div_den, div_rem, div_q, inv_area;
    logic [5:0]         div_cnt;
    logic [1:0]         area_sh_sel;

    // Barycentric & Perspective weights
    logic [16:0]        u0_q16, u1_q16, u2_q16;
    logic [16:0]        p0_q16, p1_q16, p2_q16;
    logic [15:0]        w0_q_r, w1_q_r, r0_r;
    logic [16:0]        qr_r;
    logic [3:0]         lz_r;
    logic [2:0]         tc_i;

    logic [7:0]         ras0_r_reg, ras0_g_reg, ras0_b_reg, ras0_a_reg;
    logic [7:0]         ras1_r_reg, ras1_g_reg, ras1_b_reg, ras1_a_reg;
    logic [7:0][23:0]   pix_u_q4, pix_v_q4;
    logic [23:0]        pix_z_new, pix_z_final;
    logic [23:0]        dst_rgb_lat, dst_z_lat;
    logic [7:0]         dst_a_lat;
    logic [2:0]         pix_rd_sr; // Tracks 3-cycle URAM+Alpha capture regardless of persp/TC cycles!
    logic [7:0]         tev_r_lat, tev_g_lat, tev_b_lat, tev_a_lat;

    // Copy / Clear working registers
    logic [9:0]  c_x0, c_y0, c_w, c_h, c_cx, c_cy;
    logic [24:0] c_row_addr, c_cur_addr;
    logic [15:0] c_stride;
    logic        c_clear;
    logic [7:0]  c_clr_a;
    logic [23:0] c_clr_rgb, c_clr_z;
    logic [23:0] yuv0, yuv1, byuv0, byuv1;
    logic [7:0]  prev_cb, prev_cr, prev_bcb, prev_bcr;
    logic [31:0] yuyv_top_lat;
    logic [17:0] c_yacc, c_yacc_max;
    logic [8:0]  c_ys_step;
    logic [3:0]  c_tex_fmt;
    logic        c_tex_half, c_tex_z, c_rgba8_gb;
    logic [9:0]  c_out_w, c_out_h, c_tx, c_ty;
    logic [2:0]  c_sx;
    logic [1:0]  c_sy, c_pack_cnt;
    logic [31:0] c_pack_w;
    logic        cpu_is_z_lat;

    // Combinational temporaries
    logic signed [31:0] a2_tmp;
    logic signed [15:0] bx0, by0, bx1, by1;
    logic [31:0]        abs_area;
    logic signed [31:0] e0_t, e1_t, e2_t;
    logic               inside_tri, z_pass, early_z_en, late_z_pass;
    logic [23:0]        late_z_val;
    logic [23:0]        e0_u24, e1_u24;
    logic [55:0]        u0_mul, u1_mul;
    logic [16:0]        u0_tmp, u1_tmp;
    logic [24:0]        rc0, rc1, rc2, gc0, gc1, gc2, bc0, bc1, bc2, ac0, ac1, ac2;
    logic [24:0]        r1c0, r1c1, r1c2, g1c0, g1c1, g1c2, b1c0, b1c1, b1c2, a1c0, a1c1, a1c2;
    logic [40:0]        zc0, zc1, zc2;
    logic [7:0]         max_e, sh0, sh1, sh2;
    logic [15:0]        q0_t, q1_t, q2_t;
    (* use_dsp = "yes" *) logic [32:0] w0_m, w1_m, w2_m;
    logic [15:0]        w0_t, w1_t, w2_t, q_pix_t, q_norm_t, r0_t;
    (* use_dsp = "yes" *) logic [31:0] qr_m, r1_m, p0_m, p1_m;
    logic [15:0]        r1_t;
    logic [31:0]        p0_sh, p1_sh;
    logic [16:0]        p0_t, p1_t;
    logic [23:0]        c_pix0, c_pix1;
    logic [9:0]         cb3_t, cr3_t;
    logic [31:0]        yuyv_cur;
    logic [9:0]         sx_efb, sy_efb;
    logic [7:0]         tc_pr, tc_pg, tc_pb, tc_pa, tc_py, tc_b8;
    logic [23:0]        tc_ycc;
    logic [15:0]        tc_h16;
    logic [31:0]        next_pack;
    logic               tc_8bpp, tc_wfull;
    logic [2:0]         tw_m1;
    logic [9:0]         tw_v;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st            <= ST_IDLE;
            uram_en       <= 1'b0; uram_wr_color <= 1'b0; uram_wr_z <= 1'b0; uram_wr_alpha <= 1'b0;
            uram_x        <= 10'd0; uram_y <= 10'd0;
            uram_wcolor   <= 24'd0; uram_wz <= 24'd0; uram_walpha <= 8'hFF;
            tev_pix_valid <= 1'b0;
            tev_ras_r     <= 8'd0; tev_ras_g  <= 8'd0; tev_ras_b  <= 8'd0; tev_ras_a  <= 8'hFF;
            tev_ras1_r    <= 8'd0; tev_ras1_g <= 8'd0; tev_ras1_b <= 8'd0; tev_ras1_a <= 8'hFF;
            tev_u_texel   <= '0;   tev_v_texel <= '0;
            tev_pix_z     <= 24'd0;
            dma_req       <= 1'b0; dma_we <= 1'b0; dma_addr <= 25'd0; dma_wdata <= 32'd0;
            cpu_efb_ready <= 1'b0; cpu_efb_rdata <= 32'd0;
            vx0<=0; vy0<=0; vz0<=0; vx1<=0; vy1<=0; vz1<=0; vx2<=0; vy2<=0; vz2<=0;
            vinvw0<=32'h3F80_0000; vinvw1<=32'h3F80_0000; vinvw2<=32'h3F80_0000;
            vq0<=16'h8000; vq1<=16'h8000; vq2<=16'h8000; tri_is_persp<=1'b0;
            vr0<=0; vg0<=0; vb0<=0; va0<=8'hFF; vr1<=0; vg1<=0; vb1<=0; va1<=8'hFF; vr2<=0; vg2<=0; vb2<=0; va2<=8'hFF;
            vr0_1<=0; vg0_1<=0; vb0_1<=0; va0_1<=8'hFF; vr1_1<=0; vg1_1<=0; vb1_1<=0; va1_1<=8'hFF; vr2_1<=0; vg2_1<=0; vb2_1<=0; va2_1<=8'hFF;
            vu0<='0; vv0<='0; vu1<='0; vv1<='0; vu2<='0; vv2<='0;
            area2<=0; min_x<=0; max_x<=0; min_y<=0; max_y<=0; px<=0; py<=0;
            de0_dx<=0; de0_dy<=0; de1_dx<=0; de1_dy<=0; de2_dx<=0; de2_dy<=0;
            e0_row<=0; e1_row<=0; e2_row<=0; e0_cur<=0; e1_cur<=0; e2_cur<=0;
            e0_tl<=1'b1; e1_tl<=1'b1; e2_tl<=1'b1;
            div_num<=0; div_den<=1; div_rem<=0; div_q<=0; inv_area<=0; div_cnt<=0; area_sh_sel<=2'd0;
            u0_q16<=0; u1_q16<=0; u2_q16<=0; p0_q16<=0; p1_q16<=0; p2_q16<=0;
            w0_q_r<=0; w1_q_r<=0; r0_r<=0; qr_r<=0; lz_r<=0; tc_i<=0;
            ras0_r_reg<=0; ras0_g_reg<=0; ras0_b_reg<=0; ras0_a_reg<=8'hFF;
            ras1_r_reg<=0; ras1_g_reg<=0; ras1_b_reg<=0; ras1_a_reg<=8'hFF;
            pix_z_new<=0; pix_z_final<=0;
            dst_rgb_lat<=0; dst_z_lat<=24'hFF_FFFF; dst_a_lat<=8'hFF; pix_rd_sr<=3'd0;
            tev_r_lat<=0; tev_g_lat<=0; tev_b_lat<=0; tev_a_lat<=8'hFF;
            c_x0<=0; c_y0<=0; c_w<=640; c_h<=480; c_cx<=0; c_cy<=0;
            c_row_addr<=0; c_cur_addr<=0; c_stride<=1280; c_clear<=0;
            c_clr_a<=8'hFF; c_clr_rgb<=0; c_clr_z<=24'hFF_FFFF;
            yuv0<=0; yuv1<=0; byuv0<=0; byuv1<=0;
            prev_cb<=8'd128; prev_cr<=8'd128; prev_bcb<=8'd128; prev_bcr<=8'd128;
            yuyv_top_lat<=32'd0; c_yacc<=18'd0; c_yacc_max<=18'd0; c_ys_step<=9'd256;
            c_tex_fmt<=4'd6; c_tex_half<=1'b0; c_tex_z<=1'b0; c_rgba8_gb<=1'b0;
            c_out_w<=10'd640; c_out_h<=10'd480; c_tx<=10'd0; c_ty<=10'd0;
            c_sx<=3'd0; c_sy<=2'd0; c_pack_cnt<=2'd0; c_pack_w<=32'd0;
            cpu_is_z_lat <= 1'b0;
        end else begin
            uram_en       <= 1'b0;
            uram_wr_color <= 1'b0;
            uram_wr_z     <= 1'b0;
            uram_wr_alpha <= 1'b0;
            tev_pix_valid <= 1'b0;
            cpu_efb_ready <= 1'b0;

            // 3-cycle pipeline tracker for rasterizer URAM+Alpha reads
            pix_rd_sr <= {pix_rd_sr[1:0], 1'b0};
            if (pix_rd_sr[2]) begin
                dst_rgb_lat <= rd_color24;
                dst_z_lat   <= rd_z24;
                dst_a_lat   <= rd_alpha8;
            end

            case (st)
                ST_IDLE: begin
                    if (copy_start) begin
                        logic [9:0] eff_w, eff_h, raw_ow, raw_oh;
                        eff_w      = (copy_w == 10'd0 || copy_w > 10'd640) ? 10'd640 : copy_w;
                        eff_h      = (copy_h == 10'd0 || copy_h > 10'd528) ? 10'd480 : copy_h;
                        raw_ow     = bp_copy_half ? (eff_w >> 1) : eff_w;
                        raw_oh     = bp_copy_half ? (eff_h >> 1) : eff_h;
                        c_x0       <= copy_src_x;
                        c_y0       <= copy_src_y;
                        c_w        <= eff_w;
                        c_h        <= eff_h;
                        c_row_addr <= copy_dst_addr;
                        c_cur_addr <= copy_dst_addr;
                        c_stride   <= (copy_stride == 16'd0) ? 16'd1280 : copy_stride;
                        c_clear    <= copy_clear;
                        c_clr_a    <= clear_a;
                        c_clr_rgb  <= {clear_r, clear_g, clear_b};
                        c_clr_z    <= clear_z;
                        c_cx       <= 10'd0;
                        c_cy       <= 10'd0;
                        c_yacc     <= 18'd0;
                        c_ys_step  <= (bp_copy_ys_en && bp_copy_yscale != 9'd0) ? bp_copy_yscale : 9'd256;
                        c_yacc_max <= {eff_h - 10'd1, 8'hFF};
                        c_tex_fmt  <= bp_copy_fmt;
                        c_tex_half <= bp_copy_half;
                        c_tex_z    <= (bp_pe_fmt == 3'd3);
                        c_rgba8_gb <= 1'b0;
                        c_out_w    <= (raw_ow == 10'd0) ? 10'd1 : raw_ow;
                        c_out_h    <= (raw_oh == 10'd0) ? 10'd1 : raw_oh;
                        c_tx       <= 10'd0; c_ty <= 10'd0; c_sx <= 3'd0; c_sy <= 2'd0;
                        c_pack_cnt <= 2'd0;  c_pack_w <= 32'd0;
                        if (copy_to_xfb)                   st <= ST_COPY_RD0;
                        else if (copy_dst_addr != 25'd0)   st <= ST_TCOPY_RD;
                        else if (copy_clear)               st <= ST_CLEAR_ONLY;
                        else                               st <= ST_IDLE;
                    end else if (cpu_efb_req) begin
                        logic [9:0] cx_p, cy_p;
                        logic       is_z_p;
                        cx_p   = cpu_efb_addr[11:2];
                        cy_p   = cpu_efb_addr[21:12];
                        is_z_p = cpu_efb_addr[22];
                        cpu_is_z_lat <= is_z_p;
                        if (cx_p < 10'd640 && cy_p < 10'd528) begin
                            uram_en <= 1'b1;
                            uram_x  <= cx_p;
                            uram_y  <= cy_p;
                            if (cpu_efb_we) begin
                                uram_wr_color <= !is_z_p;
                                uram_wr_alpha <= !is_z_p;
                                uram_wr_z     <= is_z_p;
                                uram_wcolor   <= cpu_efb_wdata[23:0];
                                uram_walpha   <= cpu_efb_wdata[31:24];
                                uram_wz       <= cpu_efb_wdata[23:0];
                                cpu_efb_ready <= 1'b1;
                            end else begin
                                st <= ST_CPU_RD_W1;
                            end
                        end else begin
                            cpu_efb_rdata <= 32'd0;
                            cpu_efb_ready <= 1'b1;
                        end
                    end else if (tri_valid) begin
                        vx0 <= tri_in.x0; vy0 <= tri_in.y0; vz0 <= tri_in.z0; vinvw0 <= tri_in.inv_w0;
                        vr0 <= tri_in.r0; vg0 <= tri_in.g0; vb0 <= tri_in.b0; va0 <= tri_in.a0;
                        vr0_1 <= tri_in.r0_1; vg0_1 <= tri_in.g0_1; vb0_1 <= tri_in.b0_1; va0_1 <= tri_in.a0_1;
                        vu0 <= tri_in.u0; vv0 <= tri_in.v0;
                        vx1 <= tri_in.x1; vy1 <= tri_in.y1; vz1 <= tri_in.z1; vinvw1 <= tri_in.inv_w1;
                        vr1 <= tri_in.r1; vg1 <= tri_in.g1; vb1 <= tri_in.b1; va1 <= tri_in.a1;
                        vr1_1 <= tri_in.r1_1; vg1_1 <= tri_in.g1_1; vb1_1 <= tri_in.b1_1; va1_1 <= tri_in.a1_1;
                        vu1 <= tri_in.u1; vv1 <= tri_in.v1;
                        vx2 <= tri_in.x2; vy2 <= tri_in.y2; vz2 <= tri_in.z2; vinvw2 <= tri_in.inv_w2;
                        vr2 <= tri_in.r2; vg2 <= tri_in.g2; vb2 <= tri_in.b2; va2 <= tri_in.a2;
                        vr2_1 <= tri_in.r2_1; vg2_1 <= tri_in.g2_1; vb2_1 <= tri_in.b2_1; va2_1 <= tri_in.a2_1;
                        vu2 <= tri_in.u2; vv2 <= tri_in.v2;
                        st  <= ST_TRI_SETUP;
                    end
                end

                ST_CPU_RD_W1: st <= ST_CPU_RD_W2;
                ST_CPU_RD_W2: st <= ST_CPU_RD_W3;
                ST_CPU_RD_W3: begin
                    cpu_efb_rdata <= cpu_is_z_lat ? {8'h00, rd_z24} : {rd_alpha8, rd_color24};
                    cpu_efb_ready <= 1'b1;
                    st            <= ST_IDLE;
                end

                ST_TRI_SETUP: begin
                    begin
                        (* use_dsp = "yes" *) logic signed [31:0] a2_dsp;
                        logic signed [31:0] s_dx10, s_dy20, s_dy10, s_dx20;
                        s_dx10 = $signed({{16{vx1[15]}}, vx1}) - $signed({{16{vx0[15]}}, vx0});
                        s_dy20 = $signed({{16{vy2[15]}}, vy2}) - $signed({{16{vy0[15]}}, vy0});
                        s_dy10 = $signed({{16{vy1[15]}}, vy1}) - $signed({{16{vy0[15]}}, vy0});
                        s_dx20 = $signed({{16{vx2[15]}}, vx2}) - $signed({{16{vx0[15]}}, vx0});
                        a2_dsp = (s_dx10 * s_dy20) - (s_dy10 * s_dx20);
                        a2_tmp = a2_dsp;
                    end
                    area2 <= a2_tmp;
                    // Triangle-normalize FP32 inv_w0..2 -> Q1.15 q0..q2 ([1..65535], max >= 32768)
                    max_e = vinvw0[30:23];
                    if (vinvw1[30:23] > max_e) max_e = vinvw1[30:23];
                    if (vinvw2[30:23] > max_e) max_e = vinvw2[30:23];
                    sh0   = max_e - vinvw0[30:23];
                    sh1   = max_e - vinvw1[30:23];
                    sh2   = max_e - vinvw2[30:23];
                    q0_t  = (vinvw0[30:23] == 8'd0 || sh0 >= 8'd16) ? 16'd1 : ({1'b1, vinvw0[22:8]} >> sh0[3:0]);
                    q1_t  = (vinvw1[30:23] == 8'd0 || sh1 >= 8'd16) ? 16'd1 : ({1'b1, vinvw1[22:8]} >> sh1[3:0]);
                    q2_t  = (vinvw2[30:23] == 8'd0 || sh2 >= 8'd16) ? 16'd1 : ({1'b1, vinvw2[22:8]} >> sh2[3:0]);
                    if (q0_t == 16'd0) q0_t = 16'd1;
                    if (q1_t == 16'd0) q1_t = 16'd1;
                    if (q2_t == 16'd0) q2_t = 16'd1;
                    vq0 <= q0_t; vq1 <= q1_t; vq2 <= q2_t;
                    tri_is_persp <= (q0_t != q1_t) || (q0_t != q2_t);

                    // Authentic Flipper BP_GENMODE[15:14] hardware encoding (Dolphin SDK cm2hw[] = {0, 2, 1, 3}):
                    //   2'd0 = CULL_NONE
                    //   2'd1 = HW CULL_BACK  (GXSetCullMode(GX_CULL_BACK))  -> cull CCW back-facing  (a2_tmp < 0)
                    //   2'd2 = HW CULL_FRONT (GXSetCullMode(GX_CULL_FRONT)) -> cull CW  front-facing (a2_tmp > 0)
                    //   2'd3 = CULL_ALL
                    if (a2_tmp == 32'sd0 ||
                        (bp_cull_mode == 2'd3) ||
                        (bp_cull_mode == 2'd1 && a2_tmp < 32'sd0) ||
                        (bp_cull_mode == 2'd2 && a2_tmp > 32'sd0)) begin
                        st <= ST_IDLE;
                    end else begin
                        bx0 = vx0; if (vx1 < bx0) bx0 = vx1; if (vx2 < bx0) bx0 = vx2;
                        bx1 = vx0; if (vx1 > bx1) bx1 = vx1; if (vx2 > bx1) bx1 = vx2;
                        by0 = vy0; if (vy1 < by0) by0 = vy1; if (vy2 < by0) by0 = vy2;
                        by1 = vy0; if (vy1 > by1) by1 = vy1; if (vy2 > by1) by1 = vy2;

                        if (bx0 < $signed({6'd0, bp_scissor_x0})) bx0 = $signed({6'd0, bp_scissor_x0});
                        if (by0 < $signed({6'd0, bp_scissor_y0})) by0 = $signed({6'd0, bp_scissor_y0});
                        if (bx1 > $signed({6'd0, bp_scissor_x1})) bx1 = $signed({6'd0, bp_scissor_x1});
                        if (by1 > $signed({6'd0, bp_scissor_y1})) by1 = $signed({6'd0, bp_scissor_y1});
                        if (bx0 < 16'sd0) bx0 = 16'sd0;
                        if (by0 < 16'sd0) by0 = 16'sd0;
                        if (bx1 >= 16'sd640) bx1 = 16'sd639;
                        if (by1 >= 16'sd528) by1 = 16'sd527;

                        if (bx0 > bx1 || by0 > by1) begin
                            st <= ST_IDLE;
                        end else begin
                            min_x <= bx0[9:0]; max_x <= bx1[9:0];
                            min_y <= by0[9:0]; max_y <= by1[9:0];
                            px    <= bx0[9:0]; py    <= by0[9:0];

                            begin
                                (* use_dsp = "yes" *) logic signed [31:0] e0_raw, e1_raw, e2_raw;
                                logic signed [31:0] d21x, d21y, d02x, d02y, d10x, d10y;
                                logic signed [31:0] b1x, b1y, b2x, b2y, b0x, b0y;
                                d21x = $signed({{16{vx2[15]}}, vx2}) - $signed({{16{vx1[15]}}, vx1});
                                d21y = $signed({{16{vy2[15]}}, vy2}) - $signed({{16{vy1[15]}}, vy1});
                                d02x = $signed({{16{vx0[15]}}, vx0}) - $signed({{16{vx2[15]}}, vx2});
                                d02y = $signed({{16{vy0[15]}}, vy0}) - $signed({{16{vy2[15]}}, vy2});
                                d10x = $signed({{16{vx1[15]}}, vx1}) - $signed({{16{vx0[15]}}, vx0});
                                d10y = $signed({{16{vy1[15]}}, vy1}) - $signed({{16{vy0[15]}}, vy0});
                                b1x  = $signed({{16{bx0[15]}}, bx0}) - $signed({{16{vx1[15]}}, vx1});
                                b1y  = $signed({{16{by0[15]}}, by0}) - $signed({{16{vy1[15]}}, vy1});
                                b2x  = $signed({{16{bx0[15]}}, bx0}) - $signed({{16{vx2[15]}}, vx2});
                                b2y  = $signed({{16{by0[15]}}, by0}) - $signed({{16{vy2[15]}}, vy2});
                                b0x  = $signed({{16{bx0[15]}}, bx0}) - $signed({{16{vx0[15]}}, vx0});
                                b0y  = $signed({{16{by0[15]}}, by0}) - $signed({{16{vy0[15]}}, vy0});
                                e0_raw = (d21x * b1y) - (d21y * b1x);
                                e1_raw = (d02x * b2y) - (d02y * b2x);
                                e2_raw = (d10x * b0y) - (d10y * b0x);
                                if (a2_tmp > 32'sd0) begin
                                    de0_dx <= -d21y; de0_dy <= d21x;
                                    de1_dx <= -d02y; de1_dy <= d02x;
                                    de2_dx <= -d10y; de2_dy <= d10x;
                                    e0_t = e0_raw; e1_t = e1_raw; e2_t = e2_raw;
                                    abs_area = a2_tmp;
                                end else begin
                                    de0_dx <= d21y; de0_dy <= -d21x;
                                    de1_dx <= d02y; de1_dy <= -d02x;
                                    de2_dx <= d10y; de2_dy <= -d10x;
                                    e0_t = -e0_raw; e1_t = -e1_raw; e2_t = -e2_raw;
                                    abs_area = -a2_tmp;
                                end
                            end
                            e0_row <= e0_t; e1_row <= e1_t; e2_row <= e2_t;
                            e0_cur <= e0_t; e1_cur <= e1_t; e2_cur <= e2_t;

                            begin
                                logic [1:0]  asel;
                                logic [31:0] den_sh;
                                if      (abs_area[30:28] != 3'd0) begin asel = 2'd3; den_sh = {11'd0, abs_area[31:11]}; end
                                else if (abs_area[27:24] != 4'd0) begin asel = 2'd2; den_sh = {8'd0,  abs_area[31:8]};  end
                                else if (abs_area[23:20] != 4'd0) begin asel = 2'd1; den_sh = {4'd0,  abs_area[31:4]};  end
                                else                              begin asel = 2'd0; den_sh = abs_area;                 end
                                area_sh_sel <= asel;
                                div_den     <= (den_sh == 32'd0) ? 32'd1 : den_sh;
                            end
                            div_num <= 32'h8000_0000;
                            div_rem <= 32'd0;
                            div_q   <= 32'd0;
                            div_cnt <= 6'd32;
                            st      <= ST_TRI_DIV;
                        end
                    end
                end

                ST_TRI_DIV: begin
                    logic [32:0] rem_next;
                    rem_next = {div_rem, div_num[31]};
                    if (rem_next >= {1'b0, div_den}) begin
                        div_rem <= rem_next[31:0] - div_den;
                        div_q   <= {div_q[30:0], 1'b1};
                    end else begin
                        div_rem <= rem_next[31:0];
                        div_q   <= {div_q[30:0], 1'b0};
                    end
                    div_num <= {div_num[30:0], 1'b0};
                    if (div_cnt == 6'd1) begin
                        inv_area <= (rem_next >= {1'b0, div_den}) ? {div_q[30:0], 1'b1} : {div_q[30:0], 1'b0};
                        e0_tl    <= (!de0_dx[31] && (de0_dx != 32'd0)) || ((de0_dx == 32'd0) && !de0_dy[31] && (de0_dy != 32'd0));
                        e1_tl    <= (!de1_dx[31] && (de1_dx != 32'd0)) || ((de1_dx == 32'd0) && !de1_dy[31] && (de1_dy != 32'd0));
                        e2_tl    <= (!de2_dx[31] && (de2_dx != 32'd0)) || ((de2_dx == 32'd0) && !de2_dy[31] && (de2_dy != 32'd0));
                        st       <= ST_TRI_STEP;
                    end else begin
                        div_cnt <= div_cnt - 6'd1;
                    end
                end

                ST_TRI_STEP: begin
                    inside_tri = ((!e0_cur[31]) && (e0_tl || (e0_cur != 32'd0))) &&
                                 ((!e1_cur[31]) && (e1_tl || (e1_cur != 32'd0))) &&
                                 ((!e2_cur[31]) && (e2_tl || (e2_cur != 32'd0)));
                    if (inside_tri) begin
                        uram_en      <= 1'b1;
                        uram_x       <= px;
                        uram_y       <= py;
                        pix_rd_sr[0] <= 1'b1;
                        st           <= ST_TRI_INTERP;
                    end else begin
                        if (px >= max_x) begin
                            if (py >= max_y) st <= ST_IDLE;
                            else begin
                                py     <= py + 10'd1;
                                px     <= min_x;
                                e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy;
                                e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy;
                            end
                        end else begin
                            px     <= px + 10'd1;
                            e0_cur <= e0_cur + de0_dx; e1_cur <= e1_cur + de1_dx; e2_cur <= e2_cur + de2_dx;
                        end
                    end
                end

                // Cycle 1: Screen-space barycentric weights (u0, u1, u2)
                // Phase 12: 1-LUT4 4-way mux shift so +-8192 sky/ocean triangles never wrap 24 bits & stay fast!
                ST_TRI_INTERP: begin
                    case (area_sh_sel)
                        2'd3:    begin e0_u24 = {3'd0, e0_cur[31:11]}; e1_u24 = {3'd0, e1_cur[31:11]}; end
                        2'd2:    begin e0_u24 = e0_cur[31:8];          e1_u24 = e1_cur[31:8];          end
                        2'd1:    begin e0_u24 = e0_cur[27:4];          e1_u24 = e1_cur[27:4];          end
                        default: begin e0_u24 = e0_cur[23:0];          e1_u24 = e1_cur[23:0];          end
                    endcase
                    u0_mul = e0_u24 * inv_area;
                    u1_mul = e1_u24 * inv_area;
                    u0_tmp = (u0_mul[55:15] > 41'd65536) ? 17'd65536 : u0_mul[31:15];
                    u1_tmp = (u1_mul[55:15] > 41'd65536) ? 17'd65536 : u1_mul[31:15];
                    u0_q16 <= u0_tmp;
                    u1_q16 <= u1_tmp;
                    u2_q16 <= ((u0_tmp + u1_tmp) >= 17'd65536) ? 17'd0 : (17'd65536 - u0_tmp - u1_tmp);
                    if (tri_is_persp) begin
                        st <= ST_TRI_PERSP0;
                    end else begin
                        p0_q16 <= u0_tmp;
                        p1_q16 <= u1_tmp;
                        p2_q16 <= ((u0_tmp + u1_tmp) >= 17'd65536) ? 17'd0 : (17'd65536 - u0_tmp - u1_tmp);
                        st     <= ST_TRI_ZREAD_W1;
                    end
                end

                // Perspective-Correct 1/w Stage 0: q_pix = sum(u_i * q_i), LUT lookup r0, compute q_norm*r0
                ST_TRI_PERSP0: begin
                    w0_m     = u0_q16 * vq0;
                    w1_m     = u1_q16 * vq1;
                    w2_m     = u2_q16 * vq2;
                    w0_t     = w0_m[31:16];
                    w1_t     = w1_m[31:16];
                    w2_t     = w2_m[31:16];
                    q_pix_t  = (({1'b0, w0_t} + {1'b0, w1_t} + {1'b0, w2_t}) == 17'd0) ? 16'd1 :
                               (({1'b0, w0_t} + {1'b0, w1_t} + {1'b0, w2_t}) > 17'd65535) ? 16'd65535 :
                               16'(w0_t + w1_t + w2_t);
                    lz_r     <= clz16(q_pix_t);
                    q_norm_t  = q_pix_t << clz16(q_pix_t);
                    r0_t      = rcp_lut(q_norm_t[14:7]);
                    qr_m      = q_norm_t * r0_t;
                    w0_q_r   <= w0_t;
                    w1_q_r   <= w1_t;
                    r0_r     <= r0_t;
                    qr_r     <= qr_m[31:15];
                    st       <= ST_TRI_PERSP1;
                end

                // Perspective-Correct 1/w Stage 1: Newton-Raphson r1 = r0*(2 - q*r0), derive perspective weights p0..p2
                ST_TRI_PERSP1: begin
                    r1_m  = r0_r * (17'd65536 - qr_r);
                    r1_t  = r1_m[30:15];
                    p0_m  = w0_q_r * r1_t;
                    p1_m  = w1_q_r * r1_t;
                    p0_sh = (p0_m << lz_r) >> 14;
                    p1_sh = (p1_m << lz_r) >> 14;
                    p0_t  = (p0_sh > 32'd65536) ? 17'd65536 : p0_sh[16:0];
                    p1_t  = (p1_sh > 32'd65536) ? 17'd65536 : p1_sh[16:0];
                    p0_q16 <= p0_t;
                    p1_q16 <= p1_t;
                    p2_q16 <= ((p0_t + p1_t) >= 17'd65536) ? 17'd0 : (17'd65536 - p0_t - p1_t);
                    st     <= ST_TRI_ZREAD_W1;
                end

                // Interpolate Z (screen-linear) + COLOR0 & COLOR1 (perspective-correct) + TEXCOORD0 (Q12.4)
                ST_TRI_ZREAD_W1: begin
                    rc0  = p0_q16 * vr0;   rc1  = p1_q16 * vr1;   rc2  = p2_q16 * vr2;
                    gc0  = p0_q16 * vg0;   gc1  = p1_q16 * vg1;   gc2  = p2_q16 * vg2;
                    bc0  = p0_q16 * vb0;   bc1  = p1_q16 * vb1;   bc2  = p2_q16 * vb2;
                    ac0  = p0_q16 * va0;   ac1  = p1_q16 * va1;   ac2  = p2_q16 * va2;
                    r1c0 = p0_q16 * vr0_1; r1c1 = p1_q16 * vr1_1; r1c2 = p2_q16 * vr2_1;
                    g1c0 = p0_q16 * vg0_1; g1c1 = p1_q16 * vg1_1; g1c2 = p2_q16 * vg2_1;
                    b1c0 = p0_q16 * vb0_1; b1c1 = p1_q16 * vb1_1; b1c2 = p2_q16 * vb2_1;
                    a1c0 = p0_q16 * va0_1; a1c1 = p1_q16 * va1_1; a1c2 = p2_q16 * va2_1;
                    zc0  = u0_q16 * vz0;   zc1  = u1_q16 * vz1;   zc2  = u2_q16 * vz2;
                    ras0_r_reg <= 8'((rc0  + rc1  + rc2)  >> 16);
                    ras0_g_reg <= 8'((gc0  + gc1  + gc2)  >> 16);
                    ras0_b_reg <= 8'((bc0  + bc1  + bc2)  >> 16);
                    ras0_a_reg <= 8'((ac0  + ac1  + ac2)  >> 16);
                    ras1_r_reg <= 8'((r1c0 + r1c1 + r1c2) >> 16);
                    ras1_g_reg <= 8'((g1c0 + g1c1 + g1c2) >> 16);
                    ras1_b_reg <= 8'((b1c0 + b1c1 + b1c2) >> 16);
                    ras1_a_reg <= 8'((a1c0 + a1c1 + a1c2) >> 16);
                    pix_z_new  <= 24'((zc0 + zc1 + zc2) >> 16);

                    // Shared DSP48E2 Q20.4 texcoord 0 interpolation runs in sync-only always_ff below
                    if (active_tc_cnt > 4'd1) begin
                        tc_i <= 3'd1;
                        st   <= ST_TRI_TC_LOOP;
                    end else begin
                        st <= ST_TRI_ZREAD_W2;
                    end
                end

                // Interpolate remaining active texcoords (1..active_tc_cnt-1) with shared DSP48E2 (sync-only block below)
                ST_TRI_TC_LOOP: begin
                    if ({1'b0, tc_i} + 4'd1 >= active_tc_cnt)
                        st <= ST_TRI_ZREAD_W2;
                    else
                        tc_i <= tc_i + 3'd1;
                end

                // Early Z test (using captured or live rd_z24) & launch TEV!
                ST_TRI_ZREAD_W2: begin
                    logic [23:0] cur_z_old;
                    cur_z_old  = pix_rd_sr[2] ? rd_z24 : dst_z_lat;
                    early_z_en = bp_zcomp_before_tex && (bp_ztex_op == 2'd0);
                    z_pass     = !early_z_en || !bp_z_enable || z_compare(bp_z_func, pix_z_new, cur_z_old);
                    if (z_pass) begin
                        tev_pix_valid <= 1'b1;
                        tev_ras_r     <= ras0_r_reg; tev_ras_g  <= ras0_g_reg;
                        tev_ras_b     <= ras0_b_reg; tev_ras_a  <= ras0_a_reg;
                        tev_ras1_r    <= ras1_r_reg; tev_ras1_g <= ras1_g_reg;
                        tev_ras1_b    <= ras1_b_reg; tev_ras1_a <= ras1_a_reg;
                        tev_u_texel   <= pix_u_q4;
                        tev_v_texel   <= pix_v_q4;
                        tev_pix_z     <= pix_z_new;
                        st            <= ST_TRI_TEV_WAIT;
                    end else begin
                        if (px >= max_x) begin
                            if (py >= max_y) st <= ST_IDLE;
                            else begin
                                py     <= py + 10'd1;
                                px     <= min_x;
                                e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy;
                                e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy;
                                st     <= ST_TRI_STEP;
                            end
                        end else begin
                            px     <= px + 10'd1;
                            e0_cur <= e0_cur + de0_dx; e1_cur <= e1_cur + de1_dx; e2_cur <= e2_cur + de2_dx;
                            st     <= ST_TRI_STEP;
                        end
                    end
                end

                ST_TRI_TEV_WAIT: begin
                    if (tev_out_valid) begin
                        case (bp_ztex_op)
                            2'd1:   late_z_val = pix_z_new + tev_out_ztex;
                            2'd2:   late_z_val = tev_out_ztex;
                            default: late_z_val = pix_z_new;
                        endcase
                        early_z_en  = bp_zcomp_before_tex && (bp_ztex_op == 2'd0);
                        late_z_pass = early_z_en || !bp_z_enable || z_compare(bp_z_func, late_z_val, dst_z_lat);
                        if (tev_out_alpha_pass && late_z_pass) begin
                            tev_r_lat   <= tev_out_r;
                            tev_g_lat   <= tev_out_g;
                            tev_b_lat   <= tev_out_b;
                            tev_a_lat   <= tev_out_a;
                            pix_z_final <= late_z_val;
                            st          <= ST_TRI_BLEND_WR;
                        end else begin
                            if (px >= max_x) begin
                                if (py >= max_y) st <= ST_IDLE;
                                else begin
                                    py     <= py + 10'd1;
                                    px     <= min_x;
                                    e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy;
                                    e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy;
                                    st     <= ST_TRI_STEP;
                                end
                            end else begin
                                px     <= px + 10'd1;
                                e0_cur <= e0_cur + de0_dx; e1_cur <= e1_cur + de1_dx; e2_cur <= e2_cur + de2_dx;
                                st     <= ST_TRI_STEP;
                            end
                        end
                    end
                end

                ST_TRI_BLEND_WR: begin
                    uram_en       <= 1'b1;
                    uram_x        <= px;
                    uram_y        <= py;
                    uram_wr_color <= bp_color_update;
                    uram_wr_alpha <= bp_alpha_update;
                    uram_wr_z     <= bp_z_update && bp_z_enable;
                    uram_wcolor   <= (!blend_en && logic_en) ? {
                        logic_op8(tev_r_lat, dst_rgb_lat[23:16], logic_op),
                        logic_op8(tev_g_lat, dst_rgb_lat[15:8],  logic_op),
                        logic_op8(tev_b_lat, dst_rgb_lat[7:0],   logic_op)
                    } : {
                        blend_ch(tev_r_lat, dst_rgb_lat[23:16], tev_a_lat, dst_a_lat, blend_en, blend_sub, blend_src_f, blend_dst_f),
                        blend_ch(tev_g_lat, dst_rgb_lat[15:8],  tev_a_lat, dst_a_lat, blend_en, blend_sub, blend_src_f, blend_dst_f),
                        blend_ch(tev_b_lat, dst_rgb_lat[7:0],   tev_a_lat, dst_a_lat, blend_en, blend_sub, blend_src_f, blend_dst_f)
                    };
                    uram_walpha   <= tev_a_lat;
                    uram_wz       <= pix_z_final;

                    if (px >= max_x) begin
                        if (py >= max_y) st <= ST_IDLE;
                        else begin
                            py     <= py + 10'd1;
                            px     <= min_x;
                            e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy;
                            e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy;
                            st     <= ST_TRI_STEP;
                        end
                    end else begin
                        px     <= px + 10'd1;
                        e0_cur <= e0_cur + de0_dx; e1_cur <= e1_cur + de1_dx; e2_cur <= e2_cur + de2_dx;
                        st     <= ST_TRI_STEP;
                    end
                end

                // ---- EFB -> XFB YUY2 Copy Engine ----
                ST_COPY_RD0: begin
                    uram_en <= 1'b1; uram_x <= c_x0 + c_cx; uram_y <= c_y0 + c_yacc[17:8];
                    st <= ST_COPY_RD1;
                end
                ST_COPY_RD1: begin
                    uram_en <= 1'b1; uram_x <= c_x0 + c_cx + 10'd1; uram_y <= c_y0 + c_yacc[17:8];
                    st <= ST_COPY_W0;
                end
                ST_COPY_W0: st <= ST_COPY_CAP0;
                ST_COPY_CAP0: begin
                    c_pix0 = rd_color24;
                    yuv0  <= rgb_to_ycbcr(c_pix0);
                    if (c_clear && (c_ys_step == 9'd256)) begin
                        uram_en <= 1'b1; uram_x <= c_x0 + c_cx; uram_y <= c_y0 + c_yacc[17:8];
                        uram_wr_color <= bp_color_update; uram_wr_alpha <= bp_alpha_update; uram_wr_z <= bp_z_update;
                        uram_wcolor <= c_clr_rgb; uram_walpha <= c_clr_a; uram_wz <= c_clr_z;
                    end
                    st <= ST_COPY_CAP1;
                end
                ST_COPY_CAP1: begin
                    c_pix1 = rd_color24;
                    yuv1  <= rgb_to_ycbcr(c_pix1);
                    if (c_clear && (c_ys_step == 9'd256)) begin
                        uram_en <= 1'b1; uram_x <= c_x0 + c_cx + 10'd1; uram_y <= c_y0 + c_yacc[17:8];
                        uram_wr_color <= bp_color_update; uram_wr_alpha <= bp_alpha_update; uram_wr_z <= bp_z_update;
                        uram_wcolor <= c_clr_rgb; uram_walpha <= c_clr_a; uram_wz <= c_clr_z;
                    end
                    if (c_yacc[7:0] != 8'd0 && (c_yacc[17:8] + 10'd1 < c_h))
                        st <= ST_COPY_BRD0;
                    else
                        st <= ST_COPY_PACK_DMA;
                end
                ST_COPY_BRD0: begin
                    cb3_t = {2'd0, (c_cx == 10'd0) ? yuv0[15:8] : prev_cb} + {1'b0, yuv0[15:8], 1'b0} + {2'd0, yuv1[15:8]};
                    cr3_t = {2'd0, (c_cx == 10'd0) ? yuv0[7:0]  : prev_cr} + {1'b0, yuv0[7:0],  1'b0} + {2'd0, yuv1[7:0]};
                    yuyv_top_lat <= {yuv0[23:16], cb3_t[9:2], yuv1[23:16], cr3_t[9:2]};
                    prev_cb <= yuv1[15:8];
                    prev_cr <= yuv1[7:0];
                    uram_en <= 1'b1; uram_x <= c_x0 + c_cx; uram_y <= c_y0 + c_yacc[17:8] + 10'd1;
                    st <= ST_COPY_BRD1;
                end
                ST_COPY_BRD1: begin
                    uram_en <= 1'b1; uram_x <= c_x0 + c_cx + 10'd1; uram_y <= c_y0 + c_yacc[17:8] + 10'd1;
                    st <= ST_COPY_BW0;
                end
                ST_COPY_BW0: st <= ST_COPY_BCAP0;
                ST_COPY_BCAP0: begin byuv0 <= rgb_to_ycbcr(rd_color24); st <= ST_COPY_BCAP1; end
                ST_COPY_BCAP1: begin byuv1 <= rgb_to_ycbcr(rd_color24); st <= ST_COPY_PACK_DMA; end
                ST_COPY_PACK_DMA: begin
                    if (c_yacc[7:0] != 8'd0 && (c_yacc[17:8] + 10'd1 < c_h)) begin
                        cb3_t = {2'd0, (c_cx == 10'd0) ? byuv0[15:8] : prev_bcb} + {1'b0, byuv0[15:8], 1'b0} + {2'd0, byuv1[15:8]};
                        cr3_t = {2'd0, (c_cx == 10'd0) ? byuv0[7:0]  : prev_bcr} + {1'b0, byuv0[7:0],  1'b0} + {2'd0, byuv1[7:0]};
                        yuyv_cur = {byuv0[23:16], cb3_t[9:2], byuv1[23:16], cr3_t[9:2]};
                        prev_bcb <= byuv1[15:8];
                        prev_bcr <= byuv1[7:0];
                        dma_wdata <= {
                            lerp8_u(yuyv_top_lat[31:24], yuyv_cur[31:24], c_yacc[7:0]),
                            lerp8_u(yuyv_top_lat[23:16], yuyv_cur[23:16], c_yacc[7:0]),
                            lerp8_u(yuyv_top_lat[15:8],  yuyv_cur[15:8],  c_yacc[7:0]),
                            lerp8_u(yuyv_top_lat[7:0],   yuyv_cur[7:0],   c_yacc[7:0])
                        };
                    end else begin
                        cb3_t = {2'd0, (c_cx == 10'd0) ? yuv0[15:8] : prev_cb} + {1'b0, yuv0[15:8], 1'b0} + {2'd0, yuv1[15:8]};
                        cr3_t = {2'd0, (c_cx == 10'd0) ? yuv0[7:0]  : prev_cr} + {1'b0, yuv0[7:0],  1'b0} + {2'd0, yuv1[7:0]};
                        prev_cb   <= yuv1[15:8];
                        prev_cr   <= yuv1[7:0];
                        dma_wdata <= {yuv0[23:16], cb3_t[9:2], yuv1[23:16], cr3_t[9:2]};
                    end
                    dma_req   <= 1'b1;
                    dma_we    <= 1'b1;
                    dma_addr  <= c_cur_addr;
                    st        <= ST_COPY_DMA_WAIT;
                end
                ST_COPY_DMA_WAIT: begin
                    if (dma_ready) begin
                        dma_req <= 1'b0;
                        if ({1'b0, c_cx} + 11'd2 >= {1'b0, c_w}) begin
                            if ({1'b0, c_yacc} + {10'd0, c_ys_step} > {1'b0, c_yacc_max}) begin
                                if (c_clear && (c_ys_step != 9'd256)) begin
                                    c_cx <= 10'd0; c_cy <= 10'd0;
                                    st   <= ST_CLEAR_ONLY;
                                end else begin
                                    st <= ST_IDLE;
                                end
                            end else begin
                                c_yacc     <= c_yacc + {9'd0, c_ys_step};
                                c_cx       <= 10'd0;
                                c_row_addr <= c_row_addr + {9'd0, c_stride};
                                c_cur_addr <= c_row_addr + {9'd0, c_stride};
                                st         <= ST_COPY_RD0;
                            end
                        end else begin
                            c_cx       <= c_cx + 10'd2;
                            c_cur_addr <= c_cur_addr + 25'd4;
                            st         <= ST_COPY_RD0;
                        end
                    end
                end

                // ---- EFB -> Texture Copy Engine (ALL GX_TF_* & GX_CTF_* + Z24X8!) ----
                ST_TCOPY_RD: begin
                    sx_efb = c_x0 + (c_tex_half ? {c_tx[8:0] + {6'd0, c_sx}, 1'b0} : (c_tx + {7'd0, c_sx}));
                    sy_efb = c_y0 + (c_tex_half ? {c_ty[8:0] + {7'd0, c_sy}, 1'b0} : (c_ty + {8'd0, c_sy}));
                    uram_en <= 1'b1;
                    uram_x  <= (sx_efb >= 10'd640) ? 10'd639 : sx_efb;
                    uram_y  <= (sy_efb >= 10'd528) ? 10'd527 : sy_efb;
                    st      <= ST_TCOPY_W1;
                end
                ST_TCOPY_W1: st <= ST_TCOPY_W2;
                ST_TCOPY_W2: st <= ST_TCOPY_CAP;
                ST_TCOPY_CAP: begin
                    tc_pr   = rd_color24[23:16];
                    tc_pg   = rd_color24[15:8];
                    tc_pb   = rd_color24[7:0];
                    tc_pa   = rd_alpha8;
                    tc_ycc  = rgb_to_ycbcr(rd_color24);
                    tc_py   = c_tex_z ? rd_z24[23:16] : tc_ycc[23:16];
                    tc_8bpp = (c_tex_fmt == 4'h1) || (c_tex_fmt == 4'h2) ||
                              (c_tex_fmt == 4'h7) || (c_tex_fmt == 4'h8) ||
                              (c_tex_fmt == 4'h9) || (c_tex_fmt == 4'hA);
                    case (c_tex_fmt)
                        4'h1: tc_b8 = tc_py;                       // GX_TF_I8 / GX_TF_Z8
                        4'h2: tc_b8 = {tc_pa[7:4], tc_py[7:4]};    // GX_TF_IA4
                        4'h7: tc_b8 = tc_pa;                       // GX_CTF_A8
                        4'h8: tc_b8 = tc_pr;                       // GX_CTF_R8
                        4'h9: tc_b8 = tc_pg;                       // GX_CTF_G8
                        4'hA: tc_b8 = tc_pb;                       // GX_CTF_B8
                        default: tc_b8 = tc_py;
                    endcase
                    case (c_tex_fmt)
                        4'h3: tc_h16 = c_tex_z ? rd_z24[23:8] : {tc_pa, tc_py}; // GX_TF_IA8 / GX_TF_Z16
                        4'h4: tc_h16 = {tc_pr[7:3], tc_pg[7:2], tc_pb[7:3]};    // GX_TF_RGB565
                        4'h5: tc_h16 = (tc_pa >= 8'd224) ?                      // GX_TF_RGB5A3
                                       {1'b1, tc_pr[7:3], tc_pg[7:3], tc_pb[7:3]} :
                                       {1'b0, tc_pa[7:5], tc_pr[7:4], tc_pg[7:4], tc_pb[7:4]};
                        4'hB: tc_h16 = {tc_pr, tc_pg};                          // GX_CTF_RG8
                        4'hC: tc_h16 = {tc_pg, tc_pb};                          // GX_CTF_GB8
                        default: begin                                          // GX_TF_RGBA8 / GX_TF_Z24X8
                            if (c_tex_z)
                                tc_h16 = c_rgba8_gb ? {rd_z24[7:0], 8'h00} : {rd_z24[23:16], rd_z24[15:8]};
                            else
                                tc_h16 = c_rgba8_gb ? {tc_pg, tc_pb} : {tc_pa, tc_pr};
                        end
                    endcase
                    if (tc_8bpp) begin
                        next_pack = {c_pack_w[23:0], tc_b8};
                        tc_wfull  = (c_pack_cnt == 2'd3);
                    end else begin
                        next_pack = {c_pack_w[15:0], tc_h16};
                        tc_wfull  = c_pack_cnt[0];
                    end
                    c_pack_w <= next_pack;
                    if (tc_wfull) begin
                        c_pack_cnt <= 2'd0;
                        dma_req    <= 1'b1;
                        dma_we     <= 1'b1;
                        dma_addr   <= c_cur_addr;
                        dma_wdata  <= next_pack;
                        st         <= ST_TCOPY_DMA;
                    end else begin
                        c_pack_cnt <= c_pack_cnt + 2'd1;
                        c_sx       <= c_sx + 3'd1;
                        st         <= ST_TCOPY_RD;
                    end
                end
                ST_TCOPY_DMA: begin
                    if (dma_ready) begin
                        dma_req    <= 1'b0;
                        c_cur_addr <= c_cur_addr + 25'd4;
                        tc_8bpp = (c_tex_fmt == 4'h1) || (c_tex_fmt == 4'h2) ||
                                  (c_tex_fmt == 4'h7) || (c_tex_fmt == 4'h8) ||
                                  (c_tex_fmt == 4'h9) || (c_tex_fmt == 4'hA);
                        tw_m1 = tc_8bpp ? 3'd7 : 3'd3;
                        tw_v  = tc_8bpp ? 10'd8 : 10'd4;
                        if (c_sx >= tw_m1) begin
                            c_sx <= 3'd0;
                            if (c_sy == 2'd3) begin
                                c_sy <= 2'd0;
                                if ((c_tex_fmt == 4'h6) && !c_rgba8_gb) begin
                                    c_rgba8_gb <= 1'b1;
                                    st         <= ST_TCOPY_RD;
                                end else begin
                                    c_rgba8_gb <= 1'b0;
                                    if ({1'b0, c_tx} + {1'b0, tw_v} >= {1'b0, c_out_w}) begin
                                        if ({1'b0, c_ty} + 11'd4 >= {1'b0, c_out_h}) begin
                                            if (c_clear) begin
                                                c_cx <= 10'd0; c_cy <= 10'd0;
                                                st   <= ST_CLEAR_ONLY;
                                            end else begin
                                                st <= ST_IDLE;
                                            end
                                        end else begin
                                            c_tx       <= 10'd0;
                                            c_ty       <= c_ty + 10'd4;
                                            c_row_addr <= c_row_addr + {9'd0, c_stride};
                                            c_cur_addr <= c_row_addr + {9'd0, c_stride};
                                            st         <= ST_TCOPY_RD;
                                        end
                                    end else begin
                                        c_tx <= c_tx + tw_v;
                                        st   <= ST_TCOPY_RD;
                                    end
                                end
                            end else begin
                                c_sy <= c_sy + 2'd1;
                                st   <= ST_TCOPY_RD;
                            end
                        end else begin
                            c_sx <= c_sx + 3'd1;
                            st   <= ST_TCOPY_RD;
                        end
                    end
                end

                ST_CLEAR_ONLY: begin
                    uram_en       <= 1'b1;
                    uram_x        <= c_x0 + c_cx;
                    uram_y        <= c_y0 + c_cy;
                    uram_wr_color <= bp_color_update;
                    uram_wr_alpha <= bp_alpha_update;
                    uram_wr_z     <= bp_z_update;
                    uram_wcolor   <= c_clr_rgb;
                    uram_walpha   <= c_clr_a;
                    uram_wz       <= c_clr_z;
                    if ({1'b0, c_cx} + 11'd1 >= {1'b0, c_w}) begin
                        if ({1'b0, c_cy} + 11'd1 >= {1'b0, c_h}) st <= ST_IDLE;
                        else begin c_cy <= c_cy + 10'd1; c_cx <= 10'd0; end
                    end else begin
                        c_cx <= c_cx + 10'd1;
                    end
                end

                default: st <= ST_IDLE;
            endcase
        end
    end

    // Synchronous-only (no async negedge rst_n) Q20.4 texcoord DSP48E2 interpolator so PREGs absorb cleanly
    always_ff @(posedge clk) begin
        if (st == ST_TRI_ZREAD_W1 || st == ST_TRI_TC_LOOP) begin
            logic [2:0]         tc_sel;
            logic signed [17:0] p0_s18, p1_s18, p2_s18;
            (* use_dsp = "yes" *) logic signed [41:0] up0, up1, up2, vp0, vp1, vp2;
            logic signed [41:0] u_sum, v_sum;
            tc_sel = (st == ST_TRI_ZREAD_W1) ? 3'd0 : tc_i;
            p0_s18 = $signed({1'b0, p0_q16});
            p1_s18 = $signed({1'b0, p1_q16});
            p2_s18 = $signed({1'b0, p2_q16});
            up0    = p0_s18 * $signed(vu0[tc_sel]);
            up1    = p1_s18 * $signed(vu1[tc_sel]);
            up2    = p2_s18 * $signed(vu2[tc_sel]);
            vp0    = p0_s18 * $signed(vv0[tc_sel]);
            vp1    = p1_s18 * $signed(vv1[tc_sel]);
            vp2    = p2_s18 * $signed(vv2[tc_sel]);
            u_sum  = up0 + up1 + up2;
            v_sum  = vp0 + vp1 + vp2;
            pix_u_q4[tc_sel] <= u_sum[39:16];
            pix_v_q4[tc_sel] <= v_sum[39:16];
        end
    end

endmodule
