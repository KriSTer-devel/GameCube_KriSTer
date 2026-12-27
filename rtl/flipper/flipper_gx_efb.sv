// flipper_gx_efb.sv — 100% PL GameCube 2 MB EFB (56xURAM288 Native RGB8/RGBA6 + Z24, 0 Alpha BRAMs!)
// Wave 1 (S1a + S2b) upgrades:
//   - Authentic DOL-001 RGBA6_Z24 packing inside the existing 56 URAM288s (deletes 74-90 RAMB36E2 alpha BRAMs!):
//     * RGB8_Z24 (bp_pe_fmt != 3'd1): 24-bit RGB888 + Z24, destination alpha reads back as 8'hFF (real hardware!)
//     * RGBA6_Z24 (bp_pe_fmt == 3'd1): 24-bit {R6, G6, B6, A6} + Z24 with full independent color/alpha masks
//     * BP 0x42 (PE_CMODE1) constant destination alpha support
//   - Pipelined 4-beat 64-bit (32-byte AWLEN=3) bursting EFB->XFB (with READ-FIRST clear!) and EFB->TEX copies,
//     slashing 640x480 GXCopyDisp from ~4.92M cycles to <0.4M cycles!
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

    // Native URAM288 READ_FIRST behavior: rd_stage0 captures prior pixel on same cycle as clear write!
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
    output logic [7:0][3:0]  tev_pix_lod,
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

    // MEM1 DMA Write Port -> flipper_mi Master 1 (EFB -> XFB / TEX: 32B AWLEN=3 bursts + 32b fallback)
    output logic         dma_req,
    output logic         dma_we,
    output logic         dma_burst,     // 1 = 32-byte (4 x 64-bit) burst write from dma_wdata256
    output logic [24:0]  dma_addr,
    output logic [31:0]  dma_wdata,
    output logic [255:0] dma_wdata256,  // 8 x 32-bit big-endian words ([255:224]=word0 .. [31:0]=word7)
    input  logic         dma_ready
);

    // -------------------------------------------------------------------------
    // BP_BLEND (0x41), PE_CMODE1 (0x42), PE_CTRL (0x43), BP_GENMODE (0x00), COPY (0x4E/0x52)
    // -------------------------------------------------------------------------
    logic [23:0] bp_blend_reg;
    logic        bp_const_alpha_en;   // BP 0x42[8]
    logic [7:0]  bp_const_alpha;      // BP 0x42[7:0]
    logic [3:0]  bp_num_texgens;
    logic        bp_zcomp_before_tex; // BP 0x43[6]
    logic [2:0]  bp_pe_fmt;           // BP 0x43[2:0]: 0=RGB8_Z24, 1=RGBA6_Z24, 3=Z24 copy mode
    logic [1:0]  bp_ztex_op;          // BP 0xF5[3:2]
    logic [8:0]  bp_copy_yscale;      // BP 0x4E[8:0]
    logic [3:0]  bp_copy_fmt;         // BP 0x52 {bit3, bits[6:4]}
    logic        bp_copy_half;        // BP 0x52[9]
    logic        bp_copy_ys_en;       // BP 0x52[10]

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bp_blend_reg        <= 24'h00_0018; // color_upd=1, alpha_upd=1, blend_en=0
            bp_const_alpha_en   <= 1'b0;
            bp_const_alpha      <= 8'd0;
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
            if (bp_reg == 8'h42) begin
                bp_const_alpha    <= bp_val[7:0];
                bp_const_alpha_en <= bp_val[8];
            end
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
    wire       is_rgba6        = (bp_pe_fmt == 3'd1);
    wire       blend_en        = bp_blend_reg[0];
    wire       logic_en        = bp_blend_reg[1];
    wire       bp_alpha_update = bp_blend_reg[4];
    wire       blend_sub       = bp_blend_reg[11];
    wire [3:0] logic_op        = bp_blend_reg[15:12];
    wire [2:0] blend_dst_f     = bp_blend_reg[7:5];
    wire [2:0] blend_src_f     = bp_blend_reg[10:8];
    wire [3:0] active_tc_cnt   = (bp_num_texgens == 4'd0) ? 4'd1 : (bp_num_texgens > 4'd8 ? 4'd8 : bp_num_texgens);

    // -------------------------------------------------------------------------
    // 56 x URAM288 Native 640x528x48-bit (RGB888 / RGBA6666 + Z24, 0 Alpha BRAMs!)
    // -------------------------------------------------------------------------
    logic        uram_en;
    logic        uram_wr_color;
    logic        uram_wr_z;
    logic [9:0]  uram_x;
    logic [9:0]  uram_y;
    logic [23:0] uram_wcolor;
    logic [23:0] uram_wz;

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
    always_ff @(posedge clk) begin
        bank_d1  <= bank_sel;     bank_d2  <= bank_d1;
        sub_d1   <= row_sub;      sub_d2   <= sub_d1;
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

    // Authentic DOL-001 EFB unpack: RGBA6_Z24 expands 6b->8b; RGB8_Z24 returns 8'hFF alpha!
    wire [23:0] rd_rgb24 = is_rgba6 ? {
        rd_color24[23:18], rd_color24[23:22],
        rd_color24[17:12], rd_color24[17:16],
        rd_color24[11:6],  rd_color24[11:10]
    } : rd_color24;
    wire [7:0]  rd_alpha8 = is_rgba6 ? {rd_color24[5:0], rd_color24[5:4]} : 8'hFF;

    function automatic logic [23:0] pack_efb_col(
        input logic        rgba6,
        input logic [7:0]  r,
        input logic [7:0]  g,
        input logic [7:0]  b,
        input logic [7:0]  a,
        input logic [23:0] old_raw,
        input logic        col_upd,
        input logic        alp_upd
    );
        if (rgba6)
            pack_efb_col = {col_upd ? {r[7:2], g[7:2], b[7:2]} : old_raw[23:6],
                            alp_upd ? a[7:2]                   : old_raw[5:0]};
        else
            pack_efb_col = {r, g, b};
    endfunction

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

    function automatic logic [4:0] clz32(input logic [31:0] v);
        logic [4:0] c;
        logic       found;
        integer     b;
        begin
            c     = 5'd31;
            found = 1'b0;
            for (b = 31; b >= 0; b = b - 1) begin
                if (!found && v[b]) begin
                    c     = 5'(31 - b);
                    found = 1'b1;
                end
            end
            clz32 = c;
        end
    endfunction

    // 256-entry Piecewise-Linear Reciprocal LUT: {y0[15:0], dy[7:0]} for 65536 / (1 + x/256)
    function automatic logic [23:0] rcp256_lut(input logic [7:0] idx);
        case (idx)
            8'd  0: rcp256_lut = 24'hFFFFFE; 8'd  1: rcp256_lut = 24'hFF01FD; 8'd  2: rcp256_lut = 24'hFE04FB; 8'd  3: rcp256_lut = 24'hFD09F9;
            8'd  4: rcp256_lut = 24'hFC10F7; 8'd  5: rcp256_lut = 24'hFB19F6; 8'd  6: rcp256_lut = 24'hFA23F3; 8'd  7: rcp256_lut = 24'hF930F2;
            8'd  8: rcp256_lut = 24'hF83EF0; 8'd  9: rcp256_lut = 24'hF74EEE; 8'd 10: rcp256_lut = 24'hF660EC; 8'd 11: rcp256_lut = 24'hF574EA;
            8'd 12: rcp256_lut = 24'hF48AE9; 8'd 13: rcp256_lut = 24'hF3A1E7; 8'd 14: rcp256_lut = 24'hF2BAE5; 8'd 15: rcp256_lut = 24'hF1D5E4;
            8'd 16: rcp256_lut = 24'hF0F1E2; 8'd 17: rcp256_lut = 24'hF00FE0; 8'd 18: rcp256_lut = 24'hEF2FDF; 8'd 19: rcp256_lut = 24'hEE50DD;
            8'd 20: rcp256_lut = 24'hED73DB; 8'd 21: rcp256_lut = 24'hEC98DA; 8'd 22: rcp256_lut = 24'hEBBED9; 8'd 23: rcp256_lut = 24'hEAE5D6;
            8'd 24: rcp256_lut = 24'hEA0FD6; 8'd 25: rcp256_lut = 24'hE939D3; 8'd 26: rcp256_lut = 24'hE866D3; 8'd 27: rcp256_lut = 24'hE793D0;
            8'd 28: rcp256_lut = 24'hE6C3D0; 8'd 29: rcp256_lut = 24'hE5F3CD; 8'd 30: rcp256_lut = 24'hE526CD; 8'd 31: rcp256_lut = 24'hE459CB;
            8'd 32: rcp256_lut = 24'hE38EC9; 8'd 33: rcp256_lut = 24'hE2C5C9; 8'd 34: rcp256_lut = 24'hE1FCC6; 8'd 35: rcp256_lut = 24'hE136C6;
            8'd 36: rcp256_lut = 24'hE070C4; 8'd 37: rcp256_lut = 24'hDFACC3; 8'd 38: rcp256_lut = 24'hDEE9C1; 8'd 39: rcp256_lut = 24'hDE28C0;
            8'd 40: rcp256_lut = 24'hDD68BF; 8'd 41: rcp256_lut = 24'hDCA9BE; 8'd 42: rcp256_lut = 24'hDBEBBC; 8'd 43: rcp256_lut = 24'hDB2FBB;
            8'd 44: rcp256_lut = 24'hDA74BA; 8'd 45: rcp256_lut = 24'hD9BAB8; 8'd 46: rcp256_lut = 24'hD902B8; 8'd 47: rcp256_lut = 24'hD84AB6;
            8'd 48: rcp256_lut = 24'hD794B5; 8'd 49: rcp256_lut = 24'hD6DFB3; 8'd 50: rcp256_lut = 24'hD62CB3; 8'd 51: rcp256_lut = 24'hD579B2;
            8'd 52: rcp256_lut = 24'hD4C7B0; 8'd 53: rcp256_lut = 24'hD417AF; 8'd 54: rcp256_lut = 24'hD368AE; 8'd 55: rcp256_lut = 24'hD2BAAD;
            8'd 56: rcp256_lut = 24'hD20DAC; 8'd 57: rcp256_lut = 24'hD161AA; 8'd 58: rcp256_lut = 24'hD0B7AA; 8'd 59: rcp256_lut = 24'hD00DA9;
            8'd 60: rcp256_lut = 24'hCF64A7; 8'd 61: rcp256_lut = 24'hCEBDA6; 8'd 62: rcp256_lut = 24'hCE17A6; 8'd 63: rcp256_lut = 24'hCD71A4;
            8'd 64: rcp256_lut = 24'hCCCDA4; 8'd 65: rcp256_lut = 24'hCC29A2; 8'd 66: rcp256_lut = 24'hCB87A1; 8'd 67: rcp256_lut = 24'hCAE6A0;
            8'd 68: rcp256_lut = 24'hCA46A0; 8'd 69: rcp256_lut = 24'hC9A69E; 8'd 70: rcp256_lut = 24'hC9089E; 8'd 71: rcp256_lut = 24'hC86A9C;
            8'd 72: rcp256_lut = 24'hC7CE9B; 8'd 73: rcp256_lut = 24'hC7339B; 8'd 74: rcp256_lut = 24'hC6989A; 8'd 75: rcp256_lut = 24'hC5FE98;
            8'd 76: rcp256_lut = 24'hC56698; 8'd 77: rcp256_lut = 24'hC4CE97; 8'd 78: rcp256_lut = 24'hC43796; 8'd 79: rcp256_lut = 24'hC3A195;
            8'd 80: rcp256_lut = 24'hC30C94; 8'd 81: rcp256_lut = 24'hC27893; 8'd 82: rcp256_lut = 24'hC1E593; 8'd 83: rcp256_lut = 24'hC15291;
            8'd 84: rcp256_lut = 24'hC0C191; 8'd 85: rcp256_lut = 24'hC03090; 8'd 86: rcp256_lut = 24'hBFA08F; 8'd 87: rcp256_lut = 24'hBF118E;
            8'd 88: rcp256_lut = 24'hBE838D; 8'd 89: rcp256_lut = 24'hBDF68D; 8'd 90: rcp256_lut = 24'hBD698C; 8'd 91: rcp256_lut = 24'hBCDD8B;
            8'd 92: rcp256_lut = 24'hBC528A; 8'd 93: rcp256_lut = 24'hBBC889; 8'd 94: rcp256_lut = 24'hBB3F89; 8'd 95: rcp256_lut = 24'hBAB687;
            8'd 96: rcp256_lut = 24'hBA2F87; 8'd 97: rcp256_lut = 24'hB9A887; 8'd 98: rcp256_lut = 24'hB92185; 8'd 99: rcp256_lut = 24'hB89C85;
            8'd100: rcp256_lut = 24'hB81784; 8'd101: rcp256_lut = 24'hB79383; 8'd102: rcp256_lut = 24'hB71083; 8'd103: rcp256_lut = 24'hB68D82;
            8'd104: rcp256_lut = 24'hB60B81; 8'd105: rcp256_lut = 24'hB58A80; 8'd106: rcp256_lut = 24'hB50A80; 8'd107: rcp256_lut = 24'hB48A7F;
            8'd108: rcp256_lut = 24'hB40B7E; 8'd109: rcp256_lut = 24'hB38D7E; 8'd110: rcp256_lut = 24'hB30F7D; 8'd111: rcp256_lut = 24'hB2927C;
            8'd112: rcp256_lut = 24'hB2167B; 8'd113: rcp256_lut = 24'hB19B7B; 8'd114: rcp256_lut = 24'hB1207A; 8'd115: rcp256_lut = 24'hB0A67A;
            8'd116: rcp256_lut = 24'hB02C79; 8'd117: rcp256_lut = 24'hAFB378; 8'd118: rcp256_lut = 24'hAF3B78; 8'd119: rcp256_lut = 24'hAEC377;
            8'd120: rcp256_lut = 24'hAE4C76; 8'd121: rcp256_lut = 24'hADD676; 8'd122: rcp256_lut = 24'hAD6075; 8'd123: rcp256_lut = 24'hACEB74;
            8'd124: rcp256_lut = 24'hAC7774; 8'd125: rcp256_lut = 24'hAC0374; 8'd126: rcp256_lut = 24'hAB8F72; 8'd127: rcp256_lut = 24'hAB1D72;
            8'd128: rcp256_lut = 24'hAAAB72; 8'd129: rcp256_lut = 24'hAA3971; 8'd130: rcp256_lut = 24'hA9C870; 8'd131: rcp256_lut = 24'hA95870;
            8'd132: rcp256_lut = 24'hA8E86F; 8'd133: rcp256_lut = 24'hA8796E; 8'd134: rcp256_lut = 24'hA80B6F; 8'd135: rcp256_lut = 24'hA79C6D;
            8'd136: rcp256_lut = 24'hA72F6D; 8'd137: rcp256_lut = 24'hA6C26C; 8'd138: rcp256_lut = 24'hA6566C; 8'd139: rcp256_lut = 24'hA5EA6B;
            8'd140: rcp256_lut = 24'hA57F6B; 8'd141: rcp256_lut = 24'hA5146A; 8'd142: rcp256_lut = 24'hA4AA6A; 8'd143: rcp256_lut = 24'hA44069;
            8'd144: rcp256_lut = 24'hA3D769; 8'd145: rcp256_lut = 24'hA36E68; 8'd146: rcp256_lut = 24'hA30667; 8'd147: rcp256_lut = 24'hA29F67;
            8'd148: rcp256_lut = 24'hA23867; 8'd149: rcp256_lut = 24'hA1D166; 8'd150: rcp256_lut = 24'hA16B65; 8'd151: rcp256_lut = 24'hA10665;
            8'd152: rcp256_lut = 24'hA0A165; 8'd153: rcp256_lut = 24'hA03C64; 8'd154: rcp256_lut = 24'h9FD864; 8'd155: rcp256_lut = 24'h9F7463;
            8'd156: rcp256_lut = 24'h9F1162; 8'd157: rcp256_lut = 24'h9EAF62; 8'd158: rcp256_lut = 24'h9E4D62; 8'd159: rcp256_lut = 24'h9DEB61;
            8'd160: rcp256_lut = 24'h9D8A61; 8'd161: rcp256_lut = 24'h9D2960; 8'd162: rcp256_lut = 24'h9CC960; 8'd163: rcp256_lut = 24'h9C695F;
            8'd164: rcp256_lut = 24'h9C0A5F; 8'd165: rcp256_lut = 24'h9BAB5F; 8'd166: rcp256_lut = 24'h9B4C5E; 8'd167: rcp256_lut = 24'h9AEE5D;
            8'd168: rcp256_lut = 24'h9A915D; 8'd169: rcp256_lut = 24'h9A345D; 8'd170: rcp256_lut = 24'h99D75C; 8'd171: rcp256_lut = 24'h997B5C;
            8'd172: rcp256_lut = 24'h991F5B; 8'd173: rcp256_lut = 24'h98C45B; 8'd174: rcp256_lut = 24'h98695B; 8'd175: rcp256_lut = 24'h980E5A;
            8'd176: rcp256_lut = 24'h97B45A; 8'd177: rcp256_lut = 24'h975A59; 8'd178: rcp256_lut = 24'h970159; 8'd179: rcp256_lut = 24'h96A858;
            8'd180: rcp256_lut = 24'h965058; 8'd181: rcp256_lut = 24'h95F858; 8'd182: rcp256_lut = 24'h95A057; 8'd183: rcp256_lut = 24'h954957;
            8'd184: rcp256_lut = 24'h94F256; 8'd185: rcp256_lut = 24'h949C56; 8'd186: rcp256_lut = 24'h944656; 8'd187: rcp256_lut = 24'h93F055;
            8'd188: rcp256_lut = 24'h939B55; 8'd189: rcp256_lut = 24'h934655; 8'd190: rcp256_lut = 24'h92F154; 8'd191: rcp256_lut = 24'h929D54;
            8'd192: rcp256_lut = 24'h924953; 8'd193: rcp256_lut = 24'h91F653; 8'd194: rcp256_lut = 24'h91A353; 8'd195: rcp256_lut = 24'h915052;
            8'd196: rcp256_lut = 24'h90FE52; 8'd197: rcp256_lut = 24'h90AC52; 8'd198: rcp256_lut = 24'h905A51; 8'd199: rcp256_lut = 24'h900951;
            8'd200: rcp256_lut = 24'h8FB850; 8'd201: rcp256_lut = 24'h8F6851; 8'd202: rcp256_lut = 24'h8F174F; 8'd203: rcp256_lut = 24'h8EC850;
            8'd204: rcp256_lut = 24'h8E784F; 8'd205: rcp256_lut = 24'h8E294F; 8'd206: rcp256_lut = 24'h8DDA4E; 8'd207: rcp256_lut = 24'h8D8C4E;
            8'd208: rcp256_lut = 24'h8D3E4E; 8'd209: rcp256_lut = 24'h8CF04D; 8'd210: rcp256_lut = 24'h8CA34D; 8'd211: rcp256_lut = 24'h8C564D;
            8'd212: rcp256_lut = 24'h8C094D; 8'd213: rcp256_lut = 24'h8BBC4C; 8'd214: rcp256_lut = 24'h8B704C; 8'd215: rcp256_lut = 24'h8B244B;
            8'd216: rcp256_lut = 24'h8AD94B; 8'd217: rcp256_lut = 24'h8A8E4B; 8'd218: rcp256_lut = 24'h8A434B; 8'd219: rcp256_lut = 24'h89F84A;
            8'd220: rcp256_lut = 24'h89AE4A; 8'd221: rcp256_lut = 24'h896449; 8'd222: rcp256_lut = 24'h891B49; 8'd223: rcp256_lut = 24'h88D249;
            8'd224: rcp256_lut = 24'h888949; 8'd225: rcp256_lut = 24'h884048; 8'd226: rcp256_lut = 24'h87F849; 8'd227: rcp256_lut = 24'h87AF47;
            8'd228: rcp256_lut = 24'h876848; 8'd229: rcp256_lut = 24'h872047; 8'd230: rcp256_lut = 24'h86D947; 8'd231: rcp256_lut = 24'h869246;
            8'd232: rcp256_lut = 24'h864C47; 8'd233: rcp256_lut = 24'h860546; 8'd234: rcp256_lut = 24'h85BF46; 8'd235: rcp256_lut = 24'h857945;
            8'd236: rcp256_lut = 24'h853445; 8'd237: rcp256_lut = 24'h84EF45; 8'd238: rcp256_lut = 24'h84AA45; 8'd239: rcp256_lut = 24'h846544;
            8'd240: rcp256_lut = 24'h842144; 8'd241: rcp256_lut = 24'h83DD44; 8'd242: rcp256_lut = 24'h839943; 8'd243: rcp256_lut = 24'h835644;
            8'd244: rcp256_lut = 24'h831243; 8'd245: rcp256_lut = 24'h82CF42; 8'd246: rcp256_lut = 24'h828D43; 8'd247: rcp256_lut = 24'h824A42;
            8'd248: rcp256_lut = 24'h820842; 8'd249: rcp256_lut = 24'h81C641; 8'd250: rcp256_lut = 24'h818542; 8'd251: rcp256_lut = 24'h814341;
            8'd252: rcp256_lut = 24'h810241; 8'd253: rcp256_lut = 24'h80C140; 8'd254: rcp256_lut = 24'h808141; 8'd255: rcp256_lut = 24'h804040;
        endcase
    endfunction

    function automatic logic [23:0] clamp_z24(input logic signed [51:0] zf);
        if (zf[51])
            clamp_z24 = 24'd0;
        else if (zf[51:40] != 12'd0)
            clamp_z24 = 24'hFF_FFFF;
        else
            clamp_z24 = zf[39:16];
    endfunction

    function automatic logic [3:0] dmax_to_lod(input logic [23:0] d);
        if      (d < 24'd24)    dmax_to_lod = 4'd0;
        else if (d < 24'd48)    dmax_to_lod = 4'd1;
        else if (d < 24'd96)    dmax_to_lod = 4'd2;
        else if (d < 24'd192)   dmax_to_lod = 4'd3;
        else if (d < 24'd384)   dmax_to_lod = 4'd4;
        else if (d < 24'd768)   dmax_to_lod = 4'd5;
        else if (d < 24'd1536)  dmax_to_lod = 4'd6;
        else if (d < 24'd3072)  dmax_to_lod = 4'd7;
        else if (d < 24'd6144)  dmax_to_lod = 4'd8;
        else if (d < 24'd12288) dmax_to_lod = 4'd9;
        else                    dmax_to_lod = 4'd10;
    endfunction

    // -------------------------------------------------------------------------
    // Main EFB Rasterizer + Early-Z-First Streaming + Perspective 1/w + TEV + Blend + Copy FSM
    // -------------------------------------------------------------------------
    typedef enum logic [5:0] {
        ST_IDLE,
        ST_TRI_AREA,
        ST_TRI_SETUP,
        ST_TRI_SETUP2,
        ST_TRI_RCP1,
        ST_TRI_RCP2,
        ST_TRI_ZPLANE1,
        ST_TRI_ZPLANE2,
        ST_TRI_STEP,
        ST_TRI_INTERP,
        ST_TRI_PERSP0,
        ST_TRI_PERSP0B,
        ST_TRI_PERSP1,
        ST_TRI_PERSP2,
        ST_TRI_ZREAD_W1,
        ST_TRI_TC_LOOP,
        ST_TRI_ZREAD_W2,
        ST_TRI_TEV_WAIT,
        ST_TRI_BLEND_WR,
        ST_COPY_BURST,
        ST_COPY_BURST_WAIT,
        ST_COPY_FLUSH,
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
        ST_TCOPY_TILE,
        ST_TCOPY_DMA_WAIT,
        ST_TCOPY_SINGLE,
        ST_CLEAR_ONLY,
        ST_CLEAR_W1,
        ST_CLEAR_W2,
        ST_CLEAR_WR,
        ST_CPU_RD_W1,
        ST_CPU_RD_W2,
        ST_CPU_RD_W3
    } efb_st_t;

    efb_st_t st;
    assign efb_busy   = (st != ST_IDLE);
    assign dbg_efb_st = st[4:0];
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
    logic [9:0]         min_x, max_x, min_y, max_y, px, py, cur_px;
    logic signed [31:0] de0_dx, de0_dy, de1_dx, de1_dy, de2_dx, de2_dy;
    logic signed [31:0] e0_row, e1_row, e2_row, e0_cur, e1_cur, e2_cur;
    logic signed [31:0] cur_e0, cur_e1;
    logic               e0_tl, e1_tl, e2_tl;

    // 2-Stage Pipelined Triangle Setup + 3-Cycle LUT+NR Reciprocal + Incremental Early-Z Plane!
    logic signed [16:0] d21x_r, d21y_r, d02x_r, d02y_r, d10x_r, d10y_r;
    logic signed [16:0] b1x_r, b1y_r, b2x_r, b2y_r, b0x_r, b0y_r;
    logic               area_neg_r;
    logic [31:0]        abs_area_r, inv_area;
    logic [1:0]         area_sh_sel;
    logic [4:0]         rcp_lz;
    logic [19:0]        rcp_dn20;
    logic [15:0]        rcp_r0;
    logic [26:0]        rcp_two_m_p;
    logic [31:0]        rcp_r1;
    logic signed [24:0] dz02_r, dz12_r;
    logic signed [43:0] num_dx_r, num_dy_r;
    logic signed [39:0] u0_q24_r, u1_q24_r;
    logic signed [51:0] z_row, z_cur, dz_dx, dz_dy;

    // Reset-free pipelined DSP48E2 setup registers (kills Phase 18 #1 critical path of 11.866 ns!)
    (* use_dsp = "yes" *) logic signed [31:0] e0_m0_r, e0_m1_r, e1_m0_r, e1_m1_r, e2_m0_r, e2_m1_r;
    (* use_dsp = "yes" *) logic signed [43:0] zdx_m0_r, zdx_m1_r, zdy_m0_r, zdy_m1_r;

    // Streaming Early-Z-First 3-stage pipeline (1.0 cyc/px Early-Z rejection before PERSP/Color/TC!)
    logic [2:0]         ez_v;
    logic [9:0]         ez_x     [0:2];
    logic signed [31:0] ez_e0    [0:2];
    logic signed [31:0] ez_e1    [0:2];
    logic signed [31:0] ez_e2    [0:2];
    logic signed [51:0] ez_zfull [0:2];
    logic [23:0]        ez_z24   [0:2];
    logic               scan_row_end;
    logic               row_done_after_pix;
    logic               prev_pix_valid;
    logic [9:0]         prev_pix_x;
    logic [7:0][23:0]   prev_u_q4, prev_v_q4;
    logic [7:0][3:0]    tri_lod;

    wire early_z_active = bp_zcomp_before_tex && (bp_ztex_op == 2'd0) && bp_z_enable;

    always_ff @(posedge clk) begin
        if (st == ST_TRI_SETUP2) begin
            e0_m0_r  <= d21x_r * b1y_r;
            e0_m1_r  <= d21y_r * b1x_r;
            e1_m0_r  <= d02x_r * b2y_r;
            e1_m1_r  <= d02y_r * b2x_r;
            e2_m0_r  <= d10x_r * b0y_r;
            e2_m1_r  <= d10y_r * b0x_r;
            zdx_m0_r <= $signed(de0_dx[16:0]) * dz02_r;
            zdx_m1_r <= $signed(de1_dx[16:0]) * dz12_r;
            zdy_m0_r <= $signed(de0_dy[16:0]) * dz02_r;
            zdy_m1_r <= $signed(de1_dy[16:0]) * dz12_r;
        end
    end

    // Barycentric & Perspective weights
    logic [16:0]        u0_q16, u1_q16, u2_q16;
    logic [16:0]        p0_q16, p1_q16, p2_q16;
    logic [15:0]        w0_q_r, w1_q_r, r0_r;
    logic [16:0]        qr_r;
    logic [15:0]        q_norm_r;
    logic [3:0]         lz_r;
    logic [2:0]         tc_i;

    logic [7:0]         ras0_r_reg, ras0_g_reg, ras0_b_reg, ras0_a_reg;
    logic [7:0]         ras1_r_reg, ras1_g_reg, ras1_b_reg, ras1_a_reg;
    logic [7:0][23:0]   pix_u_q4, pix_v_q4;
    logic [23:0]        pix_z_new, pix_z_final;
    logic [23:0]        dst_rgb_lat, dst_raw_c24, dst_z_lat;
    logic [7:0]         dst_a_lat;
    logic [2:0]         pix_rd_sr; // Tracks 3-cycle URAM capture regardless of persp/TC cycles!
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
    logic [1:0]  c_pack_cnt;
    logic [31:0] c_pack_w;
    // 32B Burst Copy Pipeline State (shared between EFB->XFB and EFB->TEX!)
    logic [31:0] c_burst_words [0:7];
    logic [5:0]  b_iss;
    logic [3:0]  b_cap;
    logic [2:0]  b_rd_sr;
    logic [2:0]  t_word;
    logic        c_flush_to_clear;
    logic        cpu_is_z_lat;

    // Combinational temporaries
    logic signed [31:0] a2_tmp;
    logic signed [31:0] a2_r;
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
    logic [15:0]        r1_hold;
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
            uram_en       <= 1'b0; uram_wr_color <= 1'b0; uram_wr_z <= 1'b0;
            uram_x        <= 10'd0; uram_y <= 10'd0;
            uram_wcolor   <= 24'd0; uram_wz <= 24'd0;
            tev_pix_valid <= 1'b0;
            tev_ras_r     <= 8'd0; tev_ras_g  <= 8'd0; tev_ras_b  <= 8'd0; tev_ras_a  <= 8'hFF;
            tev_ras1_r    <= 8'd0; tev_ras1_g <= 8'd0; tev_ras1_b <= 8'd0; tev_ras1_a <= 8'hFF;
            tev_u_texel   <= '0;   tev_v_texel <= '0;   tev_pix_lod <= '0;
            tev_pix_z     <= 24'd0;
            dma_req       <= 1'b0; dma_we <= 1'b0; dma_burst <= 1'b0;
            dma_addr      <= 25'd0; dma_wdata <= 32'd0; dma_wdata256 <= 256'd0;
            cpu_efb_ready <= 1'b0; cpu_efb_rdata <= 32'd0;
            vx0<=0; vy0<=0; vz0<=0; vx1<=0; vy1<=0; vz1<=0; vx2<=0; vy2<=0; vz2<=0;
            vinvw0<=32'h3F80_0000; vinvw1<=32'h3F80_0000; vinvw2<=32'h3F80_0000;
            vq0<=16'h8000; vq1<=16'h8000; vq2<=16'h8000; tri_is_persp<=1'b0;
            vr0<=0; vg0<=0; vb0<=0; va0<=8'hFF; vr1<=0; vg1<=0; vb1<=0; va1<=8'hFF; vr2<=0; vg2<=0; vb2<=0; va2<=8'hFF;
            vr0_1<=0; vg0_1<=0; vb0_1<=0; va0_1<=8'hFF; vr1_1<=0; vg1_1<=0; vb1_1<=0; va1_1<=8'hFF; vr2_1<=0; vg2_1<=0; vb2_1<=0; va2_1<=8'hFF;
            vu0<='0; vv0<='0; vu1<='0; vv1<='0; vu2<='0; vv2<='0;
            area2<=0; min_x<=0; max_x<=0; min_y<=0; max_y<=0; px<=0; py<=0; cur_px<=0;
            de0_dx<=0; de0_dy<=0; de1_dx<=0; de1_dy<=0; de2_dx<=0; de2_dy<=0;
            e0_row<=0; e1_row<=0; e2_row<=0; e0_cur<=0; e1_cur<=0; e2_cur<=0;
            cur_e0<=0; cur_e1<=0;
            e0_tl<=1'b1; e1_tl<=1'b1; e2_tl<=1'b1;
            d21x_r<=0; d21y_r<=0; d02x_r<=0; d02y_r<=0; d10x_r<=0; d10y_r<=0;
            b1x_r<=0; b1y_r<=0; b2x_r<=0; b2y_r<=0; b0x_r<=0; b0y_r<=0;
            area_neg_r<=1'b0; abs_area_r<=32'd1; inv_area<=0; area_sh_sel<=2'd0;
            rcp_lz<=5'd0; rcp_dn20<=20'd0; rcp_r0<=16'd0; rcp_two_m_p<=27'd0; rcp_r1<=32'd0;
            dz02_r<=25'sd0; dz12_r<=25'sd0; num_dx_r<=44'sd0; num_dy_r<=44'sd0;
            u0_q24_r<=40'sd0; u1_q24_r<=40'sd0;
            z_row<=52'sd0; z_cur<=52'sd0; dz_dx<=52'sd0; dz_dy<=52'sd0;
            ez_v<=3'd0; scan_row_end<=1'b0; row_done_after_pix<=1'b0;
            for (int ez_i = 0; ez_i < 3; ez_i = ez_i + 1) begin
                ez_x[ez_i]<=10'd0; ez_e0[ez_i]<=32'sd0; ez_e1[ez_i]<=32'sd0; ez_e2[ez_i]<=32'sd0;
                ez_zfull[ez_i]<=52'sd0; ez_z24[ez_i]<=24'd0;
            end
            prev_pix_valid<=1'b0; prev_pix_x<=10'd0; prev_u_q4<='0; prev_v_q4<='0; tri_lod<='0;
            u0_q16<=0; u1_q16<=0; u2_q16<=0; p0_q16<=0; p1_q16<=0; p2_q16<=0;
            w0_q_r<=0; w1_q_r<=0; r0_r<=0; qr_r<=0; lz_r<=0; tc_i<=0;
            ras0_r_reg<=0; ras0_g_reg<=0; ras0_b_reg<=0; ras0_a_reg<=8'hFF;
            ras1_r_reg<=0; ras1_g_reg<=0; ras1_b_reg<=0; ras1_a_reg<=8'hFF;
            pix_z_new<=0; pix_z_final<=0;
            dst_rgb_lat<=0; dst_raw_c24<=0; dst_z_lat<=24'hFF_FFFF; dst_a_lat<=8'hFF; pix_rd_sr<=3'd0;
            tev_r_lat<=0; tev_g_lat<=0; tev_b_lat<=0; tev_a_lat<=8'hFF;
            c_x0<=0; c_y0<=0; c_w<=640; c_h<=480; c_cx<=0; c_cy<=0;
            c_row_addr<=0; c_cur_addr<=0; c_stride<=1280; c_clear<=0;
            c_clr_a<=8'hFF; c_clr_rgb<=0; c_clr_z<=24'hFF_FFFF;
            yuv0<=0; yuv1<=0; byuv0<=0; byuv1<=0;
            prev_cb<=8'd128; prev_cr<=8'd128; prev_bcb<=8'd128; prev_bcr<=8'd128;
            yuyv_top_lat<=32'd0; c_yacc<=18'd0; c_yacc_max<=18'd0; c_ys_step<=9'd256;
            c_tex_fmt<=4'd6; c_tex_half<=1'b0; c_tex_z<=1'b0; c_rgba8_gb<=1'b0;
            c_out_w<=10'd640; c_out_h<=10'd480; c_tx<=10'd0; c_ty<=10'd0;
            c_pack_cnt<=2'd0; c_pack_w<=32'd0;
            for (int bw = 0; bw < 8; bw = bw + 1) c_burst_words[bw] <= 32'd0;
            b_iss<=6'd0; b_cap<=4'd0; b_rd_sr<=3'd0; t_word<=3'd0; c_flush_to_clear<=1'b0;
            cpu_is_z_lat <= 1'b0;
        end else begin
            uram_en       <= 1'b0;
            uram_wr_color <= 1'b0;
            uram_wr_z     <= 1'b0;
            tev_pix_valid <= 1'b0;
            cpu_efb_ready <= 1'b0;

            // Retire completed pipelined DMA bursts asynchronously while next chunk reads URAM
            if (dma_req && dma_ready &&
                (st == ST_COPY_BURST || st == ST_COPY_FLUSH || st == ST_TCOPY_TILE || st == ST_COPY_RD0)) begin
                dma_req   <= 1'b0;
                dma_burst <= 1'b0;
            end

            // 3-cycle pipeline tracker for rasterizer URAM reads
            pix_rd_sr <= {pix_rd_sr[1:0], 1'b0};
            if (pix_rd_sr[2]) begin
                dst_rgb_lat <= rd_rgb24;
                dst_raw_c24 <= rd_color24;
                dst_z_lat   <= rd_z24;
                dst_a_lat   <= rd_alpha8;
            end

            case (st)
                ST_IDLE: begin
                    if (copy_start) begin
                        logic [9:0] eff_w, eff_h, raw_ow, raw_oh;
                        logic [8:0] ys_v;
                        logic       xfb_burst_ok;
                        eff_w      = (copy_w == 10'd0 || copy_w > 10'd640) ? 10'd640 : copy_w;
                        eff_h      = (copy_h == 10'd0 || copy_h > 10'd528) ? 10'd480 : copy_h;
                        raw_ow     = bp_copy_half ? (eff_w >> 1) : eff_w;
                        raw_oh     = bp_copy_half ? (eff_h >> 1) : eff_h;
                        ys_v       = (bp_copy_ys_en && bp_copy_yscale != 9'd0) ? bp_copy_yscale : 9'd256;
                        xfb_burst_ok = (ys_v == 9'd256) && (copy_dst_addr[4:0] == 5'd0) &&
                                       (eff_w >= 10'd16) &&
                                       !(copy_clear && is_rgba6 && (bp_color_update ^ bp_alpha_update));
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
                        c_ys_step  <= ys_v;
                        c_yacc_max <= {eff_h - 10'd1, 8'hFF};
                        c_tex_fmt  <= bp_copy_fmt;
                        c_tex_half <= bp_copy_half;
                        c_tex_z    <= (bp_pe_fmt == 3'd3);
                        c_rgba8_gb <= 1'b0;
                        c_out_w    <= (raw_ow == 10'd0) ? 10'd1 : raw_ow;
                        c_out_h    <= (raw_oh == 10'd0) ? 10'd1 : raw_oh;
                        c_tx       <= 10'd0; c_ty <= 10'd0;
                        c_pack_cnt <= 2'd0;  c_pack_w <= 32'd0;
                        b_iss      <= 6'd0;  b_cap <= 4'd0; b_rd_sr <= 3'd0; t_word <= 3'd0;
                        c_flush_to_clear <= 1'b0;
                        if (copy_to_xfb)                 st <= xfb_burst_ok ? ST_COPY_BURST : ST_COPY_RD0;
                        else if (copy_dst_addr != 25'd0) st <= ST_TCOPY_TILE;
                        else if (copy_clear)             st <= ST_CLEAR_ONLY;
                        else                             st <= ST_IDLE;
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
                                uram_wr_z     <= is_z_p;
                                uram_wcolor   <= is_rgba6 ?
                                    {cpu_efb_wdata[23:18], cpu_efb_wdata[15:10], cpu_efb_wdata[7:2], cpu_efb_wdata[31:26]} :
                                    cpu_efb_wdata[23:0];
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
                        st  <= ST_TRI_AREA;
                    end
                end

                ST_CPU_RD_W1: st <= ST_CPU_RD_W2;
                ST_CPU_RD_W2: st <= ST_CPU_RD_W3;
                ST_CPU_RD_W3: begin
                    cpu_efb_rdata <= cpu_is_z_lat ? {8'h00, rd_z24} : {rd_alpha8, rd_rgb24};
                    cpu_efb_ready <= 1'b1;
                    st            <= ST_IDLE;
                end

                // Stage 1 of Pipelined Triangle Setup: Area, Cull, Scissor BBox, Register Edge Vectors (kills #1 path!)
                // Stage 0 of Triangle Setup: signed area only (registered), so cull/bbox/state decode start from a2_r
                ST_TRI_AREA: begin
                    begin
                        (* use_dsp = "yes" *) logic signed [31:0] a2_dsp;
                        logic signed [31:0] s_dx10, s_dy20, s_dy10, s_dx20;
                        s_dx10 = $signed({{16{vx1[15]}}, vx1}) - $signed({{16{vx0[15]}}, vx0});
                        s_dy20 = $signed({{16{vy2[15]}}, vy2}) - $signed({{16{vy0[15]}}, vy0});
                        s_dy10 = $signed({{16{vy1[15]}}, vy1}) - $signed({{16{vy0[15]}}, vy0});
                        s_dx20 = $signed({{16{vx2[15]}}, vx2}) - $signed({{16{vx0[15]}}, vx0});
                        a2_dsp = (s_dx10 * s_dy20) - (s_dy10 * s_dx20);
                        a2_r   <= a2_dsp;
                    end
                    st <= ST_TRI_SETUP;
                end

                ST_TRI_SETUP: begin
                    a2_tmp = a2_r;
                    area2 <= a2_tmp;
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
                            logic signed [16:0] d21x, d21y, d02x, d02y, d10x, d10y;
                            logic signed [31:0] s_de0x, s_de0y, s_de1x, s_de1y, s_de2x, s_de2y;
                            min_x <= bx0[9:0]; max_x <= bx1[9:0];
                            min_y <= by0[9:0]; max_y <= by1[9:0];
                            px    <= bx0[9:0]; py    <= by0[9:0];

                            d21x = $signed({vx2[15], vx2}) - $signed({vx1[15], vx1});
                            d21y = $signed({vy2[15], vy2}) - $signed({vy1[15], vy1});
                            d02x = $signed({vx0[15], vx0}) - $signed({vx2[15], vx2});
                            d02y = $signed({vy0[15], vy0}) - $signed({vy2[15], vy2});
                            d10x = $signed({vx1[15], vx1}) - $signed({vx0[15], vx0});
                            d10y = $signed({vy1[15], vy1}) - $signed({vy0[15], vy0});
                            d21x_r <= d21x; d21y_r <= d21y;
                            d02x_r <= d02x; d02y_r <= d02y;
                            d10x_r <= d10x; d10y_r <= d10y;
                            b1x_r  <= $signed({bx0[15], bx0}) - $signed({vx1[15], vx1});
                            b1y_r  <= $signed({by0[15], by0}) - $signed({vy1[15], vy1});
                            b2x_r  <= $signed({bx0[15], bx0}) - $signed({vx2[15], vx2});
                            b2y_r  <= $signed({by0[15], by0}) - $signed({vy2[15], vy2});
                            b0x_r  <= $signed({bx0[15], bx0}) - $signed({vx0[15], vx0});
                            b0y_r  <= $signed({by0[15], by0}) - $signed({vy0[15], vy0});

                            if (a2_tmp > 32'sd0) begin
                                s_de0x = -$signed({{15{d21y[16]}}, d21y}); s_de0y = $signed({{15{d21x[16]}}, d21x});
                                s_de1x = -$signed({{15{d02y[16]}}, d02y}); s_de1y = $signed({{15{d02x[16]}}, d02x});
                                s_de2x = -$signed({{15{d10y[16]}}, d10y}); s_de2y = $signed({{15{d10x[16]}}, d10x});
                                area_neg_r <= 1'b0;
                                abs_area_r <= a2_tmp;
                            end else begin
                                s_de0x = $signed({{15{d21y[16]}}, d21y});  s_de0y = -$signed({{15{d21x[16]}}, d21x});
                                s_de1x = $signed({{15{d02y[16]}}, d02y});  s_de1y = -$signed({{15{d02x[16]}}, d02x});
                                s_de2x = $signed({{15{d10y[16]}}, d10y});  s_de2y = -$signed({{15{d10x[16]}}, d10x});
                                area_neg_r <= 1'b1;
                                abs_area_r <= -a2_tmp;
                            end
                            de0_dx <= s_de0x; de0_dy <= s_de0y;
                            de1_dx <= s_de1x; de1_dy <= s_de1y;
                            de2_dx <= s_de2x; de2_dy <= s_de2y;
                            e0_tl  <= (!s_de0x[31] && (s_de0x != 32'd0)) || ((s_de0x == 32'd0) && !s_de0y[31] && (s_de0y != 32'd0));
                            e1_tl  <= (!s_de1x[31] && (s_de1x != 32'd0)) || ((s_de1x == 32'd0) && !s_de1y[31] && (s_de1y != 32'd0));
                            e2_tl  <= (!s_de2x[31] && (s_de2x != 32'd0)) || ((s_de2x == 32'd0) && !s_de2y[31] && (s_de2y != 32'd0));
                            dz02_r <= $signed({1'b0, vz0}) - $signed({1'b0, vz2});
                            dz12_r <= $signed({1'b0, vz1}) - $signed({1'b0, vz2});
                            st     <= ST_TRI_SETUP2;
                        end
                    end
                end

                // Stage 2: DSP Edge Multiplies (sync block above) + CLZ32 + 256-entry Reciprocal LUT Seed!
                ST_TRI_SETUP2: begin
                    logic [4:0]  lz_t;
                    logic [31:0] dn_t;
                    logic [23:0] lut_t;
                    logic [15:0] dy_f_t;
                    if      (abs_area_r[30:28] != 3'd0) area_sh_sel <= 2'd3;
                    else if (abs_area_r[27:24] != 4'd0) area_sh_sel <= 2'd2;
                    else if (abs_area_r[23:20] != 4'd0) area_sh_sel <= 2'd1;
                    else                                area_sh_sel <= 2'd0;

                    lz_t     = clz32(abs_area_r);
                    dn_t     = abs_area_r << lz_t;
                    lut_t    = rcp256_lut(dn_t[30:23]);
                    dy_f_t   = {8'd0, lut_t[7:0]} * {8'd0, dn_t[22:15]};
                    rcp_lz   <= lz_t;
                    rcp_dn20 <= dn_t[31:12];
                    rcp_r0   <= lut_t[23:8] - {8'd0, dy_f_t[15:8]};
                    st       <= ST_TRI_RCP1;
                end

                // Stage 3: Combine Registered Edge & Z-Slope DSP Products + NR Step 1 (2 - d*r0)
                ST_TRI_RCP1: begin
                    logic [35:0] p_mul;
                    e0_t = area_neg_r ? (e0_m1_r - e0_m0_r) : (e0_m0_r - e0_m1_r);
                    e1_t = area_neg_r ? (e1_m1_r - e1_m0_r) : (e1_m0_r - e1_m1_r);
                    e2_t = area_neg_r ? (e2_m1_r - e2_m0_r) : (e2_m0_r - e2_m1_r);
                    e0_row <= e0_t; e1_row <= e1_t; e2_row <= e2_t;
                    e0_cur <= e0_t; e1_cur <= e1_t; e2_cur <= e2_t;
                    num_dx_r <= zdx_m0_r + zdx_m1_r;
                    num_dy_r <= zdy_m0_r + zdy_m1_r;

                    p_mul       = {16'd0, rcp_dn20} * {20'd0, rcp_r0};
                    rcp_two_m_p <= 27'd67108864 - {1'b0, p_mul[35:10]};
                    st          <= ST_TRI_RCP2;
                end

                // Stage 4: NR Step 2 -> Exact Q31 rcp_r1 & inv_area (replaces 32-cycle ST_TRI_DIV!)
                ST_TRI_RCP2: begin
                    logic [42:0] r1_mul;
                    logic [31:0] r1_q31;
                    logic [4:0]  shb_v, inv_rsh;
                    r1_mul = {27'd0, rcp_r0} * {16'd0, rcp_two_m_p};
                    r1_q31 = (abs_area_r <= 32'd1) ? 32'h8000_0000 : r1_mul[41:10];
                    case (area_sh_sel)
                        2'd3:    shb_v = 5'd11;
                        2'd2:    shb_v = 5'd8;
                        2'd1:    shb_v = 5'd4;
                        default: shb_v = 5'd0;
                    endcase
                    inv_rsh  = (5'd31 - rcp_lz > shb_v) ? (5'd31 - rcp_lz - shb_v) : 5'd0;
                    rcp_r1   <= r1_q31;
                    inv_area <= (abs_area_r <= 32'd1) ? 32'h8000_0000 : (r1_q31 >> inv_rsh);
                    st       <= ST_TRI_ZPLANE1;
                end

                // Stage 5: Compute Incremental Early-Z Gradients (dz_dx, dz_dy) & BBox-Origin Barycentrics
                ST_TRI_ZPLANE1: begin
                    logic signed [76:0] pdx, pdy;
                    logic signed [64:0] pu0, pu1;
                    logic [5:0] sh_dz, sh_u;
                    sh_dz    = 6'd46 - {1'b0, rcp_lz};
                    sh_u     = 6'd38 - {1'b0, rcp_lz};
                    pdx      = $signed({{33{num_dx_r[43]}}, num_dx_r}) * $signed({45'd0, rcp_r1});
                    pdy      = $signed({{33{num_dy_r[43]}}, num_dy_r}) * $signed({45'd0, rcp_r1});
                    pu0      = $signed({{33{e0_row[31]}}, e0_row})     * $signed({33'd0, rcp_r1});
                    pu1      = $signed({{33{e1_row[31]}}, e1_row})     * $signed({33'd0, rcp_r1});
                    dz_dx    <= 52'(pdx >>> sh_dz);
                    dz_dy    <= 52'(pdy >>> sh_dz);
                    u0_q24_r <= 40'(pu0 >>> sh_u);
                    u1_q24_r <= 40'(pu1 >>> sh_u);
                    st       <= ST_TRI_ZPLANE2;
                end

                // Stage 6: Compute Initial Incremental Z at (min_x, min_y) -> Launch Rasterizer!
                ST_TRI_ZPLANE2: begin
                    logic signed [64:0] pz0, pz1, pzs;
                    logic signed [51:0] z_init;
                    pz0    = $signed({{25{u0_q24_r[39]}}, u0_q24_r}) * $signed({{40{dz02_r[24]}}, dz02_r});
                    pz1    = $signed({{25{u1_q24_r[39]}}, u1_q24_r}) * $signed({{40{dz12_r[24]}}, dz12_r});
                    pzs    = (pz0 + pz1) >>> 8;
                    z_init = $signed({12'd0, vz2, 16'd0}) + pzs[51:0];
                    z_row  <= z_init;
                    z_cur  <= z_init;
                    ez_v   <= 3'd0;
                    scan_row_end       <= 1'b0;
                    row_done_after_pix <= 1'b0;
                    prev_pix_valid     <= 1'b0;
                    tri_lod            <= '0;
                    st <= ST_TRI_STEP;
                end

                // Early-Z-First Streaming Rasterizer Step:
                // When early_z_active==1, streams URAM Z reads at 1 px/cycle and rejects occluded pixels
                // BEFORE perspective divide, color interpolation, texcoord interpolation, or TEV!
                ST_TRI_STEP: begin
                    inside_tri = ((!e0_cur[31]) && (e0_tl || (e0_cur != 32'd0))) &&
                                 ((!e1_cur[31]) && (e1_tl || (e1_cur != 32'd0))) &&
                                 ((!e2_cur[31]) && (e2_tl || (e2_cur != 32'd0)));
                    if (early_z_active) begin
                        logic ez_pass_now;
                        ez_pass_now = ez_v[2] && z_compare(bp_z_func, ez_z24[2], rd_z24);
                        if (ez_pass_now) begin
                            // Pixel PASSED Early-Z! Latch captured URAM data & launch shading!
                            cur_px      <= ez_x[2];
                            cur_e0      <= ez_e0[2];
                            cur_e1      <= ez_e1[2];
                            pix_z_new   <= ez_z24[2];
                            dst_rgb_lat <= rd_rgb24;
                            dst_raw_c24 <= rd_color24;
                            dst_z_lat   <= rd_z24;
                            dst_a_lat   <= rd_alpha8;
                            if (ez_x[2] >= max_x) begin
                                row_done_after_pix <= 1'b1;
                            end else begin
                                row_done_after_pix <= 1'b0;
                                px     <= ez_x[2] + 10'd1;
                                e0_cur <= ez_e0[2] + de0_dx;
                                e1_cur <= ez_e1[2] + de1_dx;
                                e2_cur <= ez_e2[2] + de2_dx;
                                z_cur  <= ez_zfull[2] + dz_dx;
                            end
                            ez_v         <= 3'd0;
                            scan_row_end <= 1'b0;
                            st           <= ST_TRI_INTERP;
                        end else begin
                            // Shift Early-Z pipeline forward (any failed ez_v[2] is discarded in 1 cycle!)
                            ez_v[2:1]   <= ez_v[1:0];
                            ez_x[2]     <= ez_x[1];     ez_x[1]     <= ez_x[0];
                            ez_e0[2]    <= ez_e0[1];    ez_e0[1]    <= ez_e0[0];
                            ez_e1[2]    <= ez_e1[1];    ez_e1[1]    <= ez_e1[0];
                            ez_e2[2]    <= ez_e2[1];    ez_e2[1]    <= ez_e2[0];
                            ez_zfull[2] <= ez_zfull[1]; ez_zfull[1] <= ez_zfull[0];
                            ez_z24[2]   <= ez_z24[1];   ez_z24[1]   <= ez_z24[0];

                            if (!scan_row_end) begin
                                if (inside_tri) begin
                                    uram_en     <= 1'b1;
                                    uram_x      <= px;
                                    uram_y      <= py;
                                    ez_v[0]     <= 1'b1;
                                    ez_x[0]     <= px;
                                    ez_e0[0]    <= e0_cur;
                                    ez_e1[0]    <= e1_cur;
                                    ez_e2[0]    <= e2_cur;
                                    ez_zfull[0] <= z_cur;
                                    ez_z24[0]   <= clamp_z24(z_cur);
                                end else begin
                                    ez_v[0]     <= 1'b0;
                                end
                                if (px >= max_x) begin
                                    scan_row_end <= 1'b1;
                                end else begin
                                    px     <= px + 10'd1;
                                    e0_cur <= e0_cur + de0_dx;
                                    e1_cur <= e1_cur + de1_dx;
                                    e2_cur <= e2_cur + de2_dx;
                                    z_cur  <= z_cur  + dz_dx;
                                end
                            end else begin
                                ez_v[0] <= 1'b0;
                                if (ez_v[1:0] == 2'b00) begin
                                    scan_row_end <= 1'b0;
                                    if (py >= max_y) begin
                                        st <= ST_IDLE;
                                    end else begin
                                        py     <= py + 10'd1;
                                        px     <= min_x;
                                        e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy; z_row <= z_row + dz_dy;
                                        e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy; z_cur <= z_row + dz_dy;
                                        prev_pix_valid <= 1'b0;
                                    end
                                end
                            end
                        end
                    end else begin
                        // Non-Early-Z mode (z_enable=0, late-Z alpha-test, or Z-texture): exact legacy path!
                        if (inside_tri) begin
                            cur_px       <= px;
                            cur_e0       <= e0_cur;
                            cur_e1       <= e1_cur;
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
                                    e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy; z_row <= z_row + dz_dy;
                                    e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy; z_cur <= z_row + dz_dy;
                                    prev_pix_valid <= 1'b0;
                                end
                            end else begin
                                px     <= px + 10'd1;
                                e0_cur <= e0_cur + de0_dx; e1_cur <= e1_cur + de1_dx; e2_cur <= e2_cur + de2_dx; z_cur <= z_cur + dz_dx;
                            end
                        end
                    end
                end

                // Cycle 1: Screen-space barycentric weights (u0, u1, u2)
                ST_TRI_INTERP: begin
                    case (area_sh_sel)
                        2'd3:    begin e0_u24 = {3'd0, cur_e0[31:11]}; e1_u24 = {3'd0, cur_e1[31:11]}; end
                        2'd2:    begin e0_u24 = cur_e0[31:8];          e1_u24 = cur_e1[31:8];          end
                        2'd1:    begin e0_u24 = cur_e0[27:4];          e1_u24 = cur_e1[27:4];          end
                        default: begin e0_u24 = cur_e0[23:0];          e1_u24 = cur_e1[23:0];          end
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
                    q_norm_r <= q_norm_t;
                    st       <= ST_TRI_PERSP0B;
                end

                // Perspective-Correct 1/w Stage 0B: registered q_norm * r0 (breaks the 2-DSP + CLZ chain)
                ST_TRI_PERSP0B: begin
                    qr_m = q_norm_r * r0_r;
                    qr_r <= qr_m[31:15];
                    st   <= ST_TRI_PERSP1;
                end

                // Perspective-Correct 1/w Stage 1: Newton-Raphson r1 = r0*(2 - q*r0), derive perspective weights p0..p2
                ST_TRI_PERSP1: begin
                    r1_m  = r0_r * (17'd65536 - qr_r);
                    r1_hold <= r1_m[30:15];
                    st      <= ST_TRI_PERSP2;
                end

                ST_TRI_PERSP2: begin
                    p0_m  = w0_q_r * r1_hold;
                    p1_m  = w1_q_r * r1_hold;
                    p0_sh = (p0_m << lz_r) >> 14;
                    p1_sh = (p1_m << lz_r) >> 14;
                    p0_t  = (p0_sh > 32'd65536) ? 17'd65536 : p0_sh[16:0];
                    p1_t  = (p1_sh > 32'd65536) ? 17'd65536 : p1_sh[16:0];
                    p0_q16 <= p0_t;
                    p1_q16 <= p1_t;
                    p2_q16 <= ((p0_t + p1_t) >= 17'd65536) ? 17'd0 : (17'd65536 - p0_t - p1_t);
                    st     <= ST_TRI_ZREAD_W1;
                end

                // Interpolate COLOR0 & COLOR1 (perspective-correct) + Z (when !early_z_active) + TEXCOORD0 (Q20.4)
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
                    if (!early_z_active)
                        pix_z_new <= 24'((zc0 + zc1 + zc2) >> 16);

                    if (active_tc_cnt > 4'd1) begin
                        tc_i <= 3'd1;
                        st   <= ST_TRI_TC_LOOP;
                    end else begin
                        st <= ST_TRI_ZREAD_W2;
                    end
                end

                // Interpolate remaining active texcoords (1..active_tc_cnt-1) with shared DSP48E2
                ST_TRI_TC_LOOP: begin
                    if ({1'b0, tc_i} + 4'd1 >= active_tc_cnt)
                        st <= ST_TRI_ZREAD_W2;
                    else
                        tc_i <= tc_i + 3'd1;
                end

                // Launch TEV (Early-Z already passed when early_z_active==1!) + Compute screen-space dU/dV Mipmap LOD!
                ST_TRI_ZREAD_W2: begin
                    for (int lk = 0; lk < 8; lk = lk + 1) begin
                        if (prev_pix_valid && (cur_px == prev_pix_x + 10'd1)) begin
                            logic signed [23:0] du_s, dv_s;
                            logic [23:0] du_a, dv_a, dm;
                            logic [3:0]  lod_v;
                            du_s  = $signed(pix_u_q4[lk]) - $signed(prev_u_q4[lk]);
                            dv_s  = $signed(pix_v_q4[lk]) - $signed(prev_v_q4[lk]);
                            du_a  = du_s[23] ? (~du_s + 24'd1) : du_s;
                            dv_a  = dv_s[23] ? (~dv_s + 24'd1) : dv_s;
                            dm    = (du_a > dv_a) ? du_a : dv_a;
                            lod_v = dmax_to_lod(dm);
                            tri_lod[lk]     <= lod_v;
                            tev_pix_lod[lk] <= lod_v;
                        end else begin
                            tev_pix_lod[lk] <= tri_lod[lk];
                        end
                    end
                    prev_pix_valid <= 1'b1;
                    prev_pix_x     <= cur_px;
                    prev_u_q4      <= pix_u_q4;
                    prev_v_q4      <= pix_v_q4;

                    tev_pix_valid <= 1'b1;
                    tev_ras_r     <= ras0_r_reg; tev_ras_g  <= ras0_g_reg;
                    tev_ras_b     <= ras0_b_reg; tev_ras_a  <= ras0_a_reg;
                    tev_ras1_r    <= ras1_r_reg; tev_ras1_g <= ras1_g_reg;
                    tev_ras1_b    <= ras1_b_reg; tev_ras1_a <= ras1_a_reg;
                    tev_u_texel   <= pix_u_q4;
                    tev_v_texel   <= pix_v_q4;
                    tev_pix_z     <= pix_z_new;
                    st            <= ST_TRI_TEV_WAIT;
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
                            if (early_z_active) begin
                                if (row_done_after_pix) begin
                                    row_done_after_pix <= 1'b0;
                                    if (py >= max_y) st <= ST_IDLE;
                                    else begin
                                        py     <= py + 10'd1;
                                        px     <= min_x;
                                        e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy; z_row <= z_row + dz_dy;
                                        e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy; z_cur <= z_row + dz_dy;
                                        prev_pix_valid <= 1'b0;
                                        st     <= ST_TRI_STEP;
                                    end
                                end else begin
                                    st <= ST_TRI_STEP;
                                end
                            end else if (px >= max_x) begin
                                if (py >= max_y) st <= ST_IDLE;
                                else begin
                                    py     <= py + 10'd1;
                                    px     <= min_x;
                                    e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy; z_row <= z_row + dz_dy;
                                    e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy; z_cur <= z_row + dz_dy;
                                    prev_pix_valid <= 1'b0;
                                    st     <= ST_TRI_STEP;
                                end
                            end else begin
                                px     <= px + 10'd1;
                                e0_cur <= e0_cur + de0_dx; e1_cur <= e1_cur + de1_dx; e2_cur <= e2_cur + de2_dx; z_cur <= z_cur + dz_dx;
                                st     <= ST_TRI_STEP;
                            end
                        end
                    end
                end

                ST_TRI_BLEND_WR: begin
                    logic [7:0] bl_r, bl_g, bl_b, bl_a;
                    if (!blend_en && logic_en) begin
                        bl_r = logic_op8(tev_r_lat, dst_rgb_lat[23:16], logic_op);
                        bl_g = logic_op8(tev_g_lat, dst_rgb_lat[15:8],  logic_op);
                        bl_b = logic_op8(tev_b_lat, dst_rgb_lat[7:0],   logic_op);
                    end else begin
                        bl_r = blend_ch(tev_r_lat, dst_rgb_lat[23:16], tev_a_lat, dst_a_lat, blend_en, blend_sub, blend_src_f, blend_dst_f);
                        bl_g = blend_ch(tev_g_lat, dst_rgb_lat[15:8],  tev_a_lat, dst_a_lat, blend_en, blend_sub, blend_src_f, blend_dst_f);
                        bl_b = blend_ch(tev_b_lat, dst_rgb_lat[7:0],   tev_a_lat, dst_a_lat, blend_en, blend_sub, blend_src_f, blend_dst_f);
                    end
                    bl_a = bp_const_alpha_en ? bp_const_alpha : tev_a_lat;

                    uram_en       <= 1'b1;
                    uram_x        <= cur_px;
                    uram_y        <= py;
                    uram_wr_color <= is_rgba6 ? (bp_color_update || bp_alpha_update) : bp_color_update;
                    uram_wr_z     <= bp_z_update && bp_z_enable;
                    uram_wcolor   <= pack_efb_col(is_rgba6, bl_r, bl_g, bl_b, bl_a, dst_raw_c24, bp_color_update, bp_alpha_update);
                    uram_wz       <= pix_z_final;

                    if (early_z_active) begin
                        if (row_done_after_pix) begin
                            row_done_after_pix <= 1'b0;
                            if (py >= max_y) st <= ST_IDLE;
                            else begin
                                py     <= py + 10'd1;
                                px     <= min_x;
                                e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy; z_row <= z_row + dz_dy;
                                e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy; z_cur <= z_row + dz_dy;
                                prev_pix_valid <= 1'b0;
                                st     <= ST_TRI_STEP;
                            end
                        end else begin
                            st <= ST_TRI_STEP;
                        end
                    end else if (px >= max_x) begin
                        if (py >= max_y) st <= ST_IDLE;
                        else begin
                            py     <= py + 10'd1;
                            px     <= min_x;
                            e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy; z_row <= z_row + dz_dy;
                            e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy; z_cur <= z_row + dz_dy;
                            prev_pix_valid <= 1'b0;
                            st     <= ST_TRI_STEP;
                        end
                    end else begin
                        px     <= px + 10'd1;
                        e0_cur <= e0_cur + de0_dx; e1_cur <= e1_cur + de1_dx; e2_cur <= e2_cur + de2_dx; z_cur <= z_cur + dz_dx;
                        st     <= ST_TRI_STEP;
                    end
                end

                // ---- Fast Pipelined 32-Byte (4 x 64-bit AWLEN=3) Burst EFB -> XFB YUY2 Engine ----
                // Reads 16 pixels/chunk at 1 px/cycle (with simultaneous READ-FIRST clear!), packs 8 YUY2 words,
                // and overlaps 32B AXI burst emission with the next chunk's URAM reads (~365K cyc for 640x480!).
                ST_COPY_BURST: begin
                    b_rd_sr <= {b_rd_sr[1:0], (b_iss < 6'd16)};
                    if (b_iss < 6'd16) begin
                        uram_en <= 1'b1;
                        uram_x  <= c_x0 + c_cx + {4'd0, b_iss};
                        uram_y  <= c_y0 + c_yacc[17:8];
                        if (c_clear) begin
                            uram_wr_color <= is_rgba6 ? (bp_color_update || bp_alpha_update) : bp_color_update;
                            uram_wr_z     <= bp_z_update;
                            uram_wcolor   <= is_rgba6 ?
                                {c_clr_rgb[23:18], c_clr_rgb[15:10], c_clr_rgb[7:2], c_clr_a[7:2]} :
                                c_clr_rgb;
                            uram_wz       <= c_clr_z;
                        end
                        b_iss <= b_iss + 6'd1;
                    end

                    if (b_rd_sr[2]) begin
                        if (!b_cap[0]) begin
                            yuv0  <= rgb_to_ycbcr(rd_rgb24);
                            b_cap <= b_cap + 4'd1;
                        end else begin
                            logic [23:0] y1_c;
                            logic [31:0] yuyv_w;
                            y1_c  = rgb_to_ycbcr(rd_rgb24);
                            cb3_t = {2'd0, (c_cx == 10'd0 && b_cap == 4'd1) ? yuv0[15:8] : prev_cb} +
                                    {1'b0, yuv0[15:8], 1'b0} + {2'd0, y1_c[15:8]};
                            cr3_t = {2'd0, (c_cx == 10'd0 && b_cap == 4'd1) ? yuv0[7:0]  : prev_cr} +
                                    {1'b0, yuv0[7:0],  1'b0} + {2'd0, y1_c[7:0]};
                            yuyv_w = {yuv0[23:16], cb3_t[9:2], y1_c[23:16], cr3_t[9:2]};
                            prev_cb <= y1_c[15:8];
                            prev_cr <= y1_c[7:0];
                            c_burst_words[b_cap[3:1]] <= yuyv_w;

                            if (b_cap == 4'd15) begin
                                if (!dma_req || dma_ready) begin
                                    dma_req      <= 1'b1;
                                    dma_we       <= 1'b1;
                                    dma_burst    <= 1'b1;
                                    dma_addr     <= c_cur_addr;
                                    dma_wdata    <= c_burst_words[0];
                                    dma_wdata256 <= {
                                        c_burst_words[0], c_burst_words[1], c_burst_words[2], c_burst_words[3],
                                        c_burst_words[4], c_burst_words[5], c_burst_words[6], yuyv_w
                                    };
                                    b_iss   <= 6'd0;
                                    b_cap   <= 4'd0;
                                    b_rd_sr <= 3'd0;
                                    if ({1'b0, c_cx} + 11'd16 >= {1'b0, c_w}) begin
                                        if ({1'b0, c_yacc} + {10'd0, c_ys_step} > {1'b0, c_yacc_max}) begin
                                            c_flush_to_clear <= 1'b0;
                                            st               <= ST_COPY_FLUSH;
                                        end else begin
                                            logic [24:0] nxt_row;
                                            nxt_row     = c_row_addr + {9'd0, c_stride};
                                            c_yacc     <= c_yacc + {9'd0, c_ys_step};
                                            c_cx       <= 10'd0;
                                            c_row_addr <= nxt_row;
                                            c_cur_addr <= nxt_row;
                                            st         <= (nxt_row[4:0] == 5'd0 && c_w >= 10'd16) ? ST_COPY_BURST : ST_COPY_RD0;
                                        end
                                    end else begin
                                        logic [9:0]  nxt_cx;
                                        logic [24:0] nxt_addr;
                                        nxt_cx      = c_cx + 10'd16;
                                        nxt_addr    = c_cur_addr + 25'd32;
                                        c_cx       <= nxt_cx;
                                        c_cur_addr <= nxt_addr;
                                        st         <= (nxt_addr[4:0] == 5'd0 && ({1'b0, nxt_cx} + 11'd16 <= {1'b0, c_w}))
                                                      ? ST_COPY_BURST : ST_COPY_RD0;
                                    end
                                end else begin
                                    st <= ST_COPY_BURST_WAIT;
                                end
                            end else begin
                                b_cap <= b_cap + 4'd1;
                            end
                        end
                    end
                end

                ST_COPY_BURST_WAIT: begin
                    if (dma_ready) begin
                        dma_req      <= 1'b1;
                        dma_we       <= 1'b1;
                        dma_burst    <= 1'b1;
                        dma_addr     <= c_cur_addr;
                        dma_wdata    <= c_burst_words[0];
                        dma_wdata256 <= {
                            c_burst_words[0], c_burst_words[1], c_burst_words[2], c_burst_words[3],
                            c_burst_words[4], c_burst_words[5], c_burst_words[6], c_burst_words[7]
                        };
                        b_iss   <= 6'd0;
                        b_cap   <= 4'd0;
                        b_rd_sr <= 3'd0;
                        if ({1'b0, c_cx} + 11'd16 >= {1'b0, c_w}) begin
                            if ({1'b0, c_yacc} + {10'd0, c_ys_step} > {1'b0, c_yacc_max}) begin
                                c_flush_to_clear <= 1'b0;
                                st               <= ST_COPY_FLUSH;
                            end else begin
                                logic [24:0] nxt_row;
                                nxt_row     = c_row_addr + {9'd0, c_stride};
                                c_yacc     <= c_yacc + {9'd0, c_ys_step};
                                c_cx       <= 10'd0;
                                c_row_addr <= nxt_row;
                                c_cur_addr <= nxt_row;
                                st         <= (nxt_row[4:0] == 5'd0 && c_w >= 10'd16) ? ST_COPY_BURST : ST_COPY_RD0;
                            end
                        end else begin
                            logic [9:0]  nxt_cx;
                            logic [24:0] nxt_addr;
                            nxt_cx      = c_cx + 10'd16;
                            nxt_addr    = c_cur_addr + 25'd32;
                            c_cx       <= nxt_cx;
                            c_cur_addr <= nxt_addr;
                            st         <= (nxt_addr[4:0] == 5'd0 && ({1'b0, nxt_cx} + 11'd16 <= {1'b0, c_w}))
                                          ? ST_COPY_BURST : ST_COPY_RD0;
                        end
                    end
                end

                ST_COPY_FLUSH: begin
                    if (!dma_req || dma_ready) begin
                        dma_req   <= 1'b0;
                        dma_burst <= 1'b0;
                        if (c_flush_to_clear) begin
                            c_flush_to_clear <= 1'b0;
                            c_cx <= 10'd0; c_cy <= 10'd0;
                            st   <= ST_CLEAR_ONLY;
                        end else begin
                            st <= ST_IDLE;
                        end
                    end
                end

                // ---- Fallback Single-Word EFB -> XFB YUY2 Copy Engine (Y-scale / tail / partial RGBA6 clear) ----
                ST_COPY_RD0: begin
                    if (!dma_req) begin
                        uram_en <= 1'b1; uram_x <= c_x0 + c_cx; uram_y <= c_y0 + c_yacc[17:8];
                        st <= ST_COPY_RD1;
                    end
                end
                ST_COPY_RD1: begin
                    uram_en <= 1'b1; uram_x <= c_x0 + c_cx + 10'd1; uram_y <= c_y0 + c_yacc[17:8];
                    st <= ST_COPY_W0;
                end
                ST_COPY_W0: st <= ST_COPY_CAP0;
                ST_COPY_CAP0: begin
                    c_pix0 = rd_rgb24;
                    yuv0  <= rgb_to_ycbcr(c_pix0);
                    if (c_clear && (c_ys_step == 9'd256)) begin
                        uram_en       <= 1'b1; uram_x <= c_x0 + c_cx; uram_y <= c_y0 + c_yacc[17:8];
                        uram_wr_color <= is_rgba6 ? (bp_color_update || bp_alpha_update) : bp_color_update;
                        uram_wr_z     <= bp_z_update;
                        uram_wcolor   <= pack_efb_col(is_rgba6, c_clr_rgb[23:16], c_clr_rgb[15:8], c_clr_rgb[7:0], c_clr_a, rd_color24, bp_color_update, bp_alpha_update);
                        uram_wz       <= c_clr_z;
                    end
                    st <= ST_COPY_CAP1;
                end
                ST_COPY_CAP1: begin
                    c_pix1 = rd_rgb24;
                    yuv1  <= rgb_to_ycbcr(c_pix1);
                    if (c_clear && (c_ys_step == 9'd256)) begin
                        uram_en       <= 1'b1; uram_x <= c_x0 + c_cx + 10'd1; uram_y <= c_y0 + c_yacc[17:8];
                        uram_wr_color <= is_rgba6 ? (bp_color_update || bp_alpha_update) : bp_color_update;
                        uram_wr_z     <= bp_z_update;
                        uram_wcolor   <= pack_efb_col(is_rgba6, c_clr_rgb[23:16], c_clr_rgb[15:8], c_clr_rgb[7:0], c_clr_a, rd_color24, bp_color_update, bp_alpha_update);
                        uram_wz       <= c_clr_z;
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
                ST_COPY_BCAP0: begin byuv0 <= rgb_to_ycbcr(rd_rgb24); st <= ST_COPY_BCAP1; end
                ST_COPY_BCAP1: begin byuv1 <= rgb_to_ycbcr(rd_rgb24); st <= ST_COPY_PACK_DMA; end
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
                    dma_burst <= 1'b0;
                    dma_addr  <= c_cur_addr;
                    st        <= ST_COPY_DMA_WAIT;
                end
                ST_COPY_DMA_WAIT: begin
                    if (dma_ready) begin
                        dma_req   <= 1'b0;
                        dma_burst <= 1'b0;
                        if ({1'b0, c_cx} + 11'd2 >= {1'b0, c_w}) begin
                            if ({1'b0, c_yacc} + {10'd0, c_ys_step} > {1'b0, c_yacc_max}) begin
                                if (c_clear && (c_ys_step != 9'd256)) begin
                                    c_cx <= 10'd0; c_cy <= 10'd0;
                                    st   <= ST_CLEAR_ONLY;
                                end else begin
                                    st <= ST_IDLE;
                                end
                            end else begin
                                logic [24:0] nxt_row;
                                logic        nxt_burst;
                                nxt_row   = c_row_addr + {9'd0, c_stride};
                                nxt_burst = (c_ys_step == 9'd256) && (nxt_row[4:0] == 5'd0) &&
                                            (c_w >= 10'd16) &&
                                            !(c_clear && is_rgba6 && (bp_color_update ^ bp_alpha_update));
                                c_yacc     <= c_yacc + {9'd0, c_ys_step};
                                c_cx       <= 10'd0;
                                c_row_addr <= nxt_row;
                                c_cur_addr <= nxt_row;
                                b_iss      <= 6'd0; b_cap <= 4'd0; b_rd_sr <= 3'd0;
                                st         <= nxt_burst ? ST_COPY_BURST : ST_COPY_RD0;
                            end
                        end else begin
                            c_cx       <= c_cx + 10'd2;
                            c_cur_addr <= c_cur_addr + 25'd4;
                            st         <= ST_COPY_RD0;
                        end
                    end
                end

                // ---- Pipelined 32-Byte Burst EFB -> Texture Copy Engine (ALL GX_TF_* & GX_CTF_* + Z24X8!) ----
                ST_TCOPY_TILE: begin
                    logic [5:0] tile_pix;
                    logic [2:0] iss_sx;
                    logic [1:0] iss_sy;
                    tc_8bpp  = (c_tex_fmt == 4'h1) || (c_tex_fmt == 4'h2) ||
                               (c_tex_fmt == 4'h7) || (c_tex_fmt == 4'h8) ||
                               (c_tex_fmt == 4'h9) || (c_tex_fmt == 4'hA);
                    tile_pix = tc_8bpp ? 6'd32 : 6'd16;
                    b_rd_sr <= {b_rd_sr[1:0], (b_iss < tile_pix)};

                    if (b_iss < tile_pix) begin
                        iss_sx  = tc_8bpp ? b_iss[2:0] : {1'b0, b_iss[1:0]};
                        iss_sy  = tc_8bpp ? b_iss[4:3] : b_iss[3:2];
                        sx_efb  = c_x0 + (c_tex_half ? {c_tx[8:0] + {6'd0, iss_sx}, 1'b0} : (c_tx + {7'd0, iss_sx}));
                        sy_efb  = c_y0 + (c_tex_half ? {c_ty[8:0] + {7'd0, iss_sy}, 1'b0} : (c_ty + {8'd0, iss_sy}));
                        uram_en <= 1'b1;
                        uram_x  <= (sx_efb >= 10'd640) ? 10'd639 : sx_efb;
                        uram_y  <= (sy_efb >= 10'd528) ? 10'd527 : sy_efb;
                        b_iss   <= b_iss + 6'd1;
                    end

                    if (b_rd_sr[2]) begin
                        tc_pr  = rd_rgb24[23:16];
                        tc_pg  = rd_rgb24[15:8];
                        tc_pb  = rd_rgb24[7:0];
                        tc_pa  = rd_alpha8;
                        tc_ycc = rgb_to_ycbcr(rd_rgb24);
                        tc_py  = c_tex_z ? rd_z24[23:16] : tc_ycc[23:16];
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
                            c_pack_cnt            <= 2'd0;
                            c_burst_words[t_word] <= next_pack;
                            if (t_word == 3'd7) begin
                                tw_v = tc_8bpp ? 10'd8 : 10'd4;
                                if (c_cur_addr[4:0] != 5'd0) begin
                                    t_word <= 3'd0;
                                    st     <= ST_TCOPY_SINGLE;
                                end else if (!dma_req || dma_ready) begin
                                    dma_req      <= 1'b1;
                                    dma_we       <= 1'b1;
                                    dma_burst    <= 1'b1;
                                    dma_addr     <= c_cur_addr;
                                    dma_wdata    <= c_burst_words[0];
                                    dma_wdata256 <= {
                                        c_burst_words[0], c_burst_words[1], c_burst_words[2], c_burst_words[3],
                                        c_burst_words[4], c_burst_words[5], c_burst_words[6], next_pack
                                    };
                                    b_iss   <= 6'd0;
                                    b_rd_sr <= 3'd0;
                                    t_word  <= 3'd0;
                                    if ((c_tex_fmt == 4'h6) && !c_rgba8_gb) begin
                                        c_cur_addr <= c_cur_addr + 25'd32;
                                        c_rgba8_gb <= 1'b1;
                                    end else begin
                                        c_rgba8_gb <= 1'b0;
                                        if ({1'b0, c_tx} + {1'b0, tw_v} >= {1'b0, c_out_w}) begin
                                            if ({1'b0, c_ty} + 11'd4 >= {1'b0, c_out_h}) begin
                                                c_flush_to_clear <= c_clear;
                                                st               <= ST_COPY_FLUSH;
                                            end else begin
                                                c_tx       <= 10'd0;
                                                c_ty       <= c_ty + 10'd4;
                                                c_row_addr <= c_row_addr + {9'd0, c_stride};
                                                c_cur_addr <= c_row_addr + {9'd0, c_stride};
                                            end
                                        end else begin
                                            c_tx       <= c_tx + tw_v;
                                            c_cur_addr <= c_cur_addr + 25'd32;
                                        end
                                    end
                                end else begin
                                    st <= ST_TCOPY_DMA_WAIT;
                                end
                            end else begin
                                t_word <= t_word + 3'd1;
                            end
                        end else begin
                            c_pack_cnt <= c_pack_cnt + 2'd1;
                        end
                    end
                end

                ST_TCOPY_DMA_WAIT: begin
                    if (dma_ready) begin
                        tc_8bpp = (c_tex_fmt == 4'h1) || (c_tex_fmt == 4'h2) ||
                                  (c_tex_fmt == 4'h7) || (c_tex_fmt == 4'h8) ||
                                  (c_tex_fmt == 4'h9) || (c_tex_fmt == 4'hA);
                        tw_v    = tc_8bpp ? 10'd8 : 10'd4;
                        dma_req      <= 1'b1;
                        dma_we       <= 1'b1;
                        dma_burst    <= 1'b1;
                        dma_addr     <= c_cur_addr;
                        dma_wdata    <= c_burst_words[0];
                        dma_wdata256 <= {
                            c_burst_words[0], c_burst_words[1], c_burst_words[2], c_burst_words[3],
                            c_burst_words[4], c_burst_words[5], c_burst_words[6], c_burst_words[7]
                        };
                        b_iss   <= 6'd0;
                        b_rd_sr <= 3'd0;
                        t_word  <= 3'd0;
                        if ((c_tex_fmt == 4'h6) && !c_rgba8_gb) begin
                            c_cur_addr <= c_cur_addr + 25'd32;
                            c_rgba8_gb <= 1'b1;
                            st         <= ST_TCOPY_TILE;
                        end else begin
                            c_rgba8_gb <= 1'b0;
                            if ({1'b0, c_tx} + {1'b0, tw_v} >= {1'b0, c_out_w}) begin
                                if ({1'b0, c_ty} + 11'd4 >= {1'b0, c_out_h}) begin
                                    c_flush_to_clear <= c_clear;
                                    st               <= ST_COPY_FLUSH;
                                end else begin
                                    c_tx       <= 10'd0;
                                    c_ty       <= c_ty + 10'd4;
                                    c_row_addr <= c_row_addr + {9'd0, c_stride};
                                    c_cur_addr <= c_row_addr + {9'd0, c_stride};
                                    st         <= ST_TCOPY_TILE;
                                end
                            end else begin
                                c_tx       <= c_tx + tw_v;
                                c_cur_addr <= c_cur_addr + 25'd32;
                                st         <= ST_TCOPY_TILE;
                            end
                        end
                    end
                end

                // Rare fallback if EFB->TEX destination is not 32B-aligned
                ST_TCOPY_SINGLE: begin
                    if (!dma_req) begin
                        dma_req   <= 1'b1;
                        dma_we    <= 1'b1;
                        dma_burst <= 1'b0;
                        dma_addr  <= c_cur_addr;
                        dma_wdata <= c_burst_words[t_word];
                    end else if (dma_ready) begin
                        dma_req    <= 1'b0;
                        dma_burst  <= 1'b0;
                        c_cur_addr <= c_cur_addr + 25'd4;
                        if (t_word == 3'd7) begin
                            tc_8bpp = (c_tex_fmt == 4'h1) || (c_tex_fmt == 4'h2) ||
                                      (c_tex_fmt == 4'h7) || (c_tex_fmt == 4'h8) ||
                                      (c_tex_fmt == 4'h9) || (c_tex_fmt == 4'hA);
                            tw_v    = tc_8bpp ? 10'd8 : 10'd4;
                            b_iss   <= 6'd0; b_rd_sr <= 3'd0; t_word <= 3'd0;
                            if ((c_tex_fmt == 4'h6) && !c_rgba8_gb) begin
                                c_rgba8_gb <= 1'b1;
                                st         <= ST_TCOPY_TILE;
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
                                        st         <= ST_TCOPY_TILE;
                                    end
                                end else begin
                                    c_tx <= c_tx + tw_v;
                                    st   <= ST_TCOPY_TILE;
                                end
                            end
                        end else begin
                            t_word <= t_word + 3'd1;
                        end
                    end
                end

                ST_CLEAR_ONLY: begin
                    uram_en <= 1'b1;
                    uram_x  <= c_x0 + c_cx;
                    uram_y  <= c_y0 + c_cy;
                    if (is_rgba6 && (bp_color_update ^ bp_alpha_update)) begin
                        // Partial color-only or alpha-only clear in RGBA6_Z24: RMW via URAM read
                        st <= ST_CLEAR_W1;
                    end else begin
                        uram_wr_color <= is_rgba6 ? (bp_color_update || bp_alpha_update) : bp_color_update;
                        uram_wr_z     <= bp_z_update;
                        uram_wcolor   <= is_rgba6 ?
                            {c_clr_rgb[23:18], c_clr_rgb[15:10], c_clr_rgb[7:2], c_clr_a[7:2]} :
                            c_clr_rgb;
                        uram_wz       <= c_clr_z;
                        if ({1'b0, c_cx} + 11'd1 >= {1'b0, c_w}) begin
                            if ({1'b0, c_cy} + 11'd1 >= {1'b0, c_h}) st <= ST_IDLE;
                            else begin c_cy <= c_cy + 10'd1; c_cx <= 10'd0; end
                        end else begin
                            c_cx <= c_cx + 10'd1;
                        end
                    end
                end
                ST_CLEAR_W1: st <= ST_CLEAR_W2;
                ST_CLEAR_W2: st <= ST_CLEAR_WR;
                ST_CLEAR_WR: begin
                    uram_en       <= 1'b1;
                    uram_x        <= c_x0 + c_cx;
                    uram_y        <= c_y0 + c_cy;
                    uram_wr_color <= 1'b1;
                    uram_wr_z     <= bp_z_update;
                    uram_wcolor   <= pack_efb_col(1'b1, c_clr_rgb[23:16], c_clr_rgb[15:8], c_clr_rgb[7:0], c_clr_a, rd_color24, bp_color_update, bp_alpha_update);
                    uram_wz       <= c_clr_z;
                    if ({1'b0, c_cx} + 11'd1 >= {1'b0, c_w}) begin
                        if ({1'b0, c_cy} + 11'd1 >= {1'b0, c_h}) st <= ST_IDLE;
                        else begin c_cy <= c_cy + 10'd1; c_cx <= 10'd0; st <= ST_CLEAR_ONLY; end
                    end else begin
                        c_cx <= c_cx + 10'd1;
                        st   <= ST_CLEAR_ONLY;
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
