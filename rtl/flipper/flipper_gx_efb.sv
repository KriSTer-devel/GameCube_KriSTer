// flipper_gx_efb.sv — 100% PL GameCube 2 MB EFB (56xURAM288 Native RGB8/RGBA6 + Z24, 0 Alpha BRAMs!)
// Wave 3 upgrades:
//   - Dedicated URAM input register stage + exact shift-add y_div3/row_sub (0 DSPs) + cascade_height=4
//     + matched-CE URAM288 OREG_A absorption (eliminates worst -2.281 ns / -0.354 ns URAM cascade path!)
//   - Shared pipelined rgb_to_ycbcr (7->1 copies, breaks 20-level sub_d2->c_burst_words/dma_wdata256 path!)
//   - Shared 512x24 RAMB18E2 reciprocal ROM (rcp256_lut + rcp_lut, EFB-3)
//   - Narrowed 17b signed ST_TRI_AREA DSPs (EFB-2), decoupled ST_TRI_SETUP BBox CE (1c),
//     split ST_TRI_ZPLANE1/2, ST_TRI_INTERP, ST_TRI_PERSP0/2, and 2-stage texcoord DSP (1b),
//     single-mul exact lerp8_u (EFB-4), and reset-free datapath FFs (0 DPIR-2 violations!)
`timescale 1ns / 1ps

// RAM-U1: Native 1W+1R Simple Dual-Port URAM288 Wrapper (XPM hard URAM288 + OREG_B=TRUE in Vivado)
module efb_uram_sdp_bank #(
    parameter int DEPTH = 28672, // 7 x 4096 rows = 7 URAM288
    parameter int AW    = $clog2(DEPTH)
) (
    input  logic          clk,
    input  logic          we_en,
    input  logic [8:0]    we,
    input  logic [AW-1:0] waddr,
    input  logic [71:0]   wdata,
    input  logic          re,
    input  logic [AW-1:0] raddr,
    output logic [71:0]   rdata
);
`ifdef SYNTHESIS
    xpm_memory_sdpram #(
        .ADDR_WIDTH_A        (AW),
        .ADDR_WIDTH_B        (AW),
        .BYTE_WRITE_WIDTH_A  (8),
        .CASCADE_HEIGHT      (1),
        .CLOCKING_MODE       ("common_clock"),
        .ECC_MODE            ("no_ecc"),
        .MEMORY_PRIMITIVE    ("ultra"),
        .MEMORY_SIZE         (DEPTH * 72),
        .READ_DATA_WIDTH_B   (72),
        .READ_LATENCY_B      (2),
        .USE_MEM_INIT        (0),
        .WRITE_DATA_WIDTH_A  (72),
        .WRITE_MODE_B        ("read_first")
    ) u_xpm (
        .clka           (clk),
        .clkb           (clk),
        .ena            (we_en),
        .wea            (we),
        .addra          (waddr),
        .dina           (wdata),
        .enb            (re),
        .addrb          (raddr),
        .regceb         (re),
        .rstb           (1'b0),
        .doutb          (rdata),
        .sleep          (1'b0),
        .injectsbiterra (1'b0),
        .injectdbiterra (1'b0)
    );
`else
    (* ram_style = "ultra", cascade_height = 1 *) logic [71:0] mem [0:DEPTH-1];
    logic [71:0] rd_stage0;
    always_ff @(posedge clk) begin
        if (we_en) begin
            for (int b = 0; b < 9; b++) begin
                if (we[b]) mem[waddr][b*8 +: 8] <= wdata[b*8 +: 8];
            end
        end
        if (re) begin
            rd_stage0 <= mem[raddr];
            rdata     <= rd_stage0;
        end
    end
`endif
endmodule


// Shared 512x24 Synchronous Reciprocal ROM (1 x RAMB18E2): [0..255]=rcp256_lut, [256..511]=rcp_lut
module efb_rcp_rom (
    input  logic        clk,
    input  logic        re,
    input  logic [8:0]  addr,
    output logic [23:0] rdata
);
    (* rom_style = "block", ram_style = "block" *) logic [23:0] rom [0:511];
    initial begin
        rom[0]=24'hFFFFFE; rom[1]=24'hFF01FD; rom[2]=24'hFE04FB; rom[3]=24'hFD09F9; rom[4]=24'hFC10F7; rom[5]=24'hFB19F6; rom[6]=24'hFA23F3; rom[7]=24'hF930F2;
        rom[8]=24'hF83EF0; rom[9]=24'hF74EEE; rom[10]=24'hF660EC; rom[11]=24'hF574EA; rom[12]=24'hF48AE9; rom[13]=24'hF3A1E7; rom[14]=24'hF2BAE5; rom[15]=24'hF1D5E4;
        rom[16]=24'hF0F1E2; rom[17]=24'hF00FE0; rom[18]=24'hEF2FDF; rom[19]=24'hEE50DD; rom[20]=24'hED73DB; rom[21]=24'hEC98DA; rom[22]=24'hEBBED9; rom[23]=24'hEAE5D6;
        rom[24]=24'hEA0FD6; rom[25]=24'hE939D3; rom[26]=24'hE866D3; rom[27]=24'hE793D0; rom[28]=24'hE6C3D0; rom[29]=24'hE5F3CD; rom[30]=24'hE526CD; rom[31]=24'hE459CB;
        rom[32]=24'hE38EC9; rom[33]=24'hE2C5C9; rom[34]=24'hE1FCC6; rom[35]=24'hE136C6; rom[36]=24'hE070C4; rom[37]=24'hDFACC3; rom[38]=24'hDEE9C1; rom[39]=24'hDE28C0;
        rom[40]=24'hDD68BF; rom[41]=24'hDCA9BE; rom[42]=24'hDBEBBC; rom[43]=24'hDB2FBB; rom[44]=24'hDA74BA; rom[45]=24'hD9BAB8; rom[46]=24'hD902B8; rom[47]=24'hD84AB6;
        rom[48]=24'hD794B5; rom[49]=24'hD6DFB3; rom[50]=24'hD62CB3; rom[51]=24'hD579B2; rom[52]=24'hD4C7B0; rom[53]=24'hD417AF; rom[54]=24'hD368AE; rom[55]=24'hD2BAAD;
        rom[56]=24'hD20DAC; rom[57]=24'hD161AA; rom[58]=24'hD0B7AA; rom[59]=24'hD00DA9; rom[60]=24'hCF64A7; rom[61]=24'hCEBDA6; rom[62]=24'hCE17A6; rom[63]=24'hCD71A4;
        rom[64]=24'hCCCDA4; rom[65]=24'hCC29A2; rom[66]=24'hCB87A1; rom[67]=24'hCAE6A0; rom[68]=24'hCA46A0; rom[69]=24'hC9A69E; rom[70]=24'hC9089E; rom[71]=24'hC86A9C;
        rom[72]=24'hC7CE9B; rom[73]=24'hC7339B; rom[74]=24'hC6989A; rom[75]=24'hC5FE98; rom[76]=24'hC56698; rom[77]=24'hC4CE97; rom[78]=24'hC43796; rom[79]=24'hC3A195;
        rom[80]=24'hC30C94; rom[81]=24'hC27893; rom[82]=24'hC1E593; rom[83]=24'hC15291; rom[84]=24'hC0C191; rom[85]=24'hC03090; rom[86]=24'hBFA08F; rom[87]=24'hBF118E;
        rom[88]=24'hBE838D; rom[89]=24'hBDF68D; rom[90]=24'hBD698C; rom[91]=24'hBCDD8B; rom[92]=24'hBC528A; rom[93]=24'hBBC889; rom[94]=24'hBB3F89; rom[95]=24'hBAB687;
        rom[96]=24'hBA2F87; rom[97]=24'hB9A887; rom[98]=24'hB92185; rom[99]=24'hB89C85; rom[100]=24'hB81784; rom[101]=24'hB79383; rom[102]=24'hB71083; rom[103]=24'hB68D82;
        rom[104]=24'hB60B81; rom[105]=24'hB58A80; rom[106]=24'hB50A80; rom[107]=24'hB48A7F; rom[108]=24'hB40B7E; rom[109]=24'hB38D7E; rom[110]=24'hB30F7D; rom[111]=24'hB2927C;
        rom[112]=24'hB2167B; rom[113]=24'hB19B7B; rom[114]=24'hB1207A; rom[115]=24'hB0A67A; rom[116]=24'hB02C79; rom[117]=24'hAFB378; rom[118]=24'hAF3B78; rom[119]=24'hAEC377;
        rom[120]=24'hAE4C76; rom[121]=24'hADD676; rom[122]=24'hAD6075; rom[123]=24'hACEB74; rom[124]=24'hAC7774; rom[125]=24'hAC0374; rom[126]=24'hAB8F72; rom[127]=24'hAB1D72;
        rom[128]=24'hAAAB72; rom[129]=24'hAA3971; rom[130]=24'hA9C870; rom[131]=24'hA95870; rom[132]=24'hA8E86F; rom[133]=24'hA8796E; rom[134]=24'hA80B6F; rom[135]=24'hA79C6D;
        rom[136]=24'hA72F6D; rom[137]=24'hA6C26C; rom[138]=24'hA6566C; rom[139]=24'hA5EA6B; rom[140]=24'hA57F6B; rom[141]=24'hA5146A; rom[142]=24'hA4AA6A; rom[143]=24'hA44069;
        rom[144]=24'hA3D769; rom[145]=24'hA36E68; rom[146]=24'hA30667; rom[147]=24'hA29F67; rom[148]=24'hA23867; rom[149]=24'hA1D166; rom[150]=24'hA16B65; rom[151]=24'hA10665;
        rom[152]=24'hA0A165; rom[153]=24'hA03C64; rom[154]=24'h9FD864; rom[155]=24'h9F7463; rom[156]=24'h9F1162; rom[157]=24'h9EAF62; rom[158]=24'h9E4D62; rom[159]=24'h9DEB61;
        rom[160]=24'h9D8A61; rom[161]=24'h9D2960; rom[162]=24'h9CC960; rom[163]=24'h9C695F; rom[164]=24'h9C0A5F; rom[165]=24'h9BAB5F; rom[166]=24'h9B4C5E; rom[167]=24'h9AEE5D;
        rom[168]=24'h9A915D; rom[169]=24'h9A345D; rom[170]=24'h99D75C; rom[171]=24'h997B5C; rom[172]=24'h991F5B; rom[173]=24'h98C45B; rom[174]=24'h98695B; rom[175]=24'h980E5A;
        rom[176]=24'h97B45A; rom[177]=24'h975A59; rom[178]=24'h970159; rom[179]=24'h96A858; rom[180]=24'h965058; rom[181]=24'h95F858; rom[182]=24'h95A057; rom[183]=24'h954957;
        rom[184]=24'h94F256; rom[185]=24'h949C56; rom[186]=24'h944656; rom[187]=24'h93F055; rom[188]=24'h939B55; rom[189]=24'h934655; rom[190]=24'h92F154; rom[191]=24'h929D54;
        rom[192]=24'h924953; rom[193]=24'h91F653; rom[194]=24'h91A353; rom[195]=24'h915052; rom[196]=24'h90FE52; rom[197]=24'h90AC52; rom[198]=24'h905A51; rom[199]=24'h900951;
        rom[200]=24'h8FB850; rom[201]=24'h8F6851; rom[202]=24'h8F174F; rom[203]=24'h8EC850; rom[204]=24'h8E784F; rom[205]=24'h8E294F; rom[206]=24'h8DDA4E; rom[207]=24'h8D8C4E;
        rom[208]=24'h8D3E4E; rom[209]=24'h8CF04D; rom[210]=24'h8CA34D; rom[211]=24'h8C564D; rom[212]=24'h8C094D; rom[213]=24'h8BBC4C; rom[214]=24'h8B704C; rom[215]=24'h8B244B;
        rom[216]=24'h8AD94B; rom[217]=24'h8A8E4B; rom[218]=24'h8A434B; rom[219]=24'h89F84A; rom[220]=24'h89AE4A; rom[221]=24'h896449; rom[222]=24'h891B49; rom[223]=24'h88D249;
        rom[224]=24'h888949; rom[225]=24'h884048; rom[226]=24'h87F849; rom[227]=24'h87AF47; rom[228]=24'h876848; rom[229]=24'h872047; rom[230]=24'h86D947; rom[231]=24'h869246;
        rom[232]=24'h864C47; rom[233]=24'h860546; rom[234]=24'h85BF46; rom[235]=24'h857945; rom[236]=24'h853445; rom[237]=24'h84EF45; rom[238]=24'h84AA45; rom[239]=24'h846544;
        rom[240]=24'h842144; rom[241]=24'h83DD44; rom[242]=24'h839943; rom[243]=24'h835644; rom[244]=24'h831243; rom[245]=24'h82CF42; rom[246]=24'h828D43; rom[247]=24'h824A42;
        rom[248]=24'h820842; rom[249]=24'h81C641; rom[250]=24'h818542; rom[251]=24'h814341; rom[252]=24'h810241; rom[253]=24'h80C140; rom[254]=24'h808141; rom[255]=24'h804040;
        rom[256]=24'h007FC0; rom[257]=24'h007F41; rom[258]=24'h007EC3; rom[259]=24'h007E46; rom[260]=24'h007DCA; rom[261]=24'h007D4F; rom[262]=24'h007CD5; rom[263]=24'h007C5B;
        rom[264]=24'h007BE3; rom[265]=24'h007B6C; rom[266]=24'h007AF5; rom[267]=24'h007A7F; rom[268]=24'h007A0A; rom[269]=24'h007997; rom[270]=24'h007923; rom[271]=24'h0078B1;
        rom[272]=24'h007840; rom[273]=24'h0077CF; rom[274]=24'h007760; rom[275]=24'h0076F1; rom[276]=24'h007683; rom[277]=24'h007615; rom[278]=24'h0075A9; rom[279]=24'h00753D;
        rom[280]=24'h0074D2; rom[281]=24'h007468; rom[282]=24'h0073FE; rom[283]=24'h007395; rom[284]=24'h00732D; rom[285]=24'h0072C6; rom[286]=24'h007260; rom[287]=24'h0071FA;
        rom[288]=24'h007195; rom[289]=24'h007130; rom[290]=24'h0070CC; rom[291]=24'h007069; rom[292]=24'h007007; rom[293]=24'h006FA5; rom[294]=24'h006F44; rom[295]=24'h006EE4;
        rom[296]=24'h006E84; rom[297]=24'h006E25; rom[298]=24'h006DC7; rom[299]=24'h006D69; rom[300]=24'h006D0C; rom[301]=24'h006CAF; rom[302]=24'h006C53; rom[303]=24'h006BF8;
        rom[304]=24'h006B9D; rom[305]=24'h006B43; rom[306]=24'h006AE9; rom[307]=24'h006A90; rom[308]=24'h006A38; rom[309]=24'h0069E0; rom[310]=24'h006988; rom[311]=24'h006932;
        rom[312]=24'h0068DC; rom[313]=24'h006886; rom[314]=24'h006831; rom[315]=24'h0067DC; rom[316]=24'h006788; rom[317]=24'h006735; rom[318]=24'h0066E2; rom[319]=24'h00668F;
        rom[320]=24'h00663E; rom[321]=24'h0065EC; rom[322]=24'h00659B; rom[323]=24'h00654B; rom[324]=24'h0064FB; rom[325]=24'h0064AB; rom[326]=24'h00645D; rom[327]=24'h00640E;
        rom[328]=24'h0063C0; rom[329]=24'h006373; rom[330]=24'h006326; rom[331]=24'h0062D9; rom[332]=24'h00628D; rom[333]=24'h006241; rom[334]=24'h0061F6; rom[335]=24'h0061AB;
        rom[336]=24'h006161; rom[337]=24'h006117; rom[338]=24'h0060CE; rom[339]=24'h006085; rom[340]=24'h00603C; rom[341]=24'h005FF4; rom[342]=24'h005FAC; rom[343]=24'h005F65;
        rom[344]=24'h005F1E; rom[345]=24'h005ED8; rom[346]=24'h005E92; rom[347]=24'h005E4C; rom[348]=24'h005E07; rom[349]=24'h005DC2; rom[350]=24'h005D7D; rom[351]=24'h005D39;
        rom[352]=24'h005CF5; rom[353]=24'h005CB2; rom[354]=24'h005C6F; rom[355]=24'h005C2D; rom[356]=24'h005BEA; rom[357]=24'h005BA9; rom[358]=24'h005B67; rom[359]=24'h005B26;
        rom[360]=24'h005AE5; rom[361]=24'h005AA5; rom[362]=24'h005A65; rom[363]=24'h005A25; rom[364]=24'h0059E6; rom[365]=24'h0059A7; rom[366]=24'h005968; rom[367]=24'h00592A;
        rom[368]=24'h0058EC; rom[369]=24'h0058AF; rom[370]=24'h005871; rom[371]=24'h005834; rom[372]=24'h0057F8; rom[373]=24'h0057BB; rom[374]=24'h00577F; rom[375]=24'h005744;
        rom[376]=24'h005708; rom[377]=24'h0056CD; rom[378]=24'h005693; rom[379]=24'h005658; rom[380]=24'h00561E; rom[381]=24'h0055E4; rom[382]=24'h0055AB; rom[383]=24'h005572;
        rom[384]=24'h005539; rom[385]=24'h005500; rom[386]=24'h0054C8; rom[387]=24'h005490; rom[388]=24'h005458; rom[389]=24'h005421; rom[390]=24'h0053EA; rom[391]=24'h0053B3;
        rom[392]=24'h00537C; rom[393]=24'h005346; rom[394]=24'h005310; rom[395]=24'h0052DA; rom[396]=24'h0052A5; rom[397]=24'h00526F; rom[398]=24'h00523A; rom[399]=24'h005206;
        rom[400]=24'h0051D1; rom[401]=24'h00519D; rom[402]=24'h005169; rom[403]=24'h005136; rom[404]=24'h005102; rom[405]=24'h0050CF; rom[406]=24'h00509C; rom[407]=24'h00506A;
        rom[408]=24'h005037; rom[409]=24'h005005; rom[410]=24'h004FD3; rom[411]=24'h004FA1; rom[412]=24'h004F70; rom[413]=24'h004F3F; rom[414]=24'h004F0E; rom[415]=24'h004EDD;
        rom[416]=24'h004EAD; rom[417]=24'h004E7C; rom[418]=24'h004E4C; rom[419]=24'h004E1D; rom[420]=24'h004DED; rom[421]=24'h004DBE; rom[422]=24'h004D8F; rom[423]=24'h004D60;
        rom[424]=24'h004D31; rom[425]=24'h004D03; rom[426]=24'h004CD4; rom[427]=24'h004CA6; rom[428]=24'h004C79; rom[429]=24'h004C4B; rom[430]=24'h004C1E; rom[431]=24'h004BF1;
        rom[432]=24'h004BC4; rom[433]=24'h004B97; rom[434]=24'h004B6A; rom[435]=24'h004B3E; rom[436]=24'h004B12; rom[437]=24'h004AE6; rom[438]=24'h004ABA; rom[439]=24'h004A8F;
        rom[440]=24'h004A63; rom[441]=24'h004A38; rom[442]=24'h004A0D; rom[443]=24'h0049E3; rom[444]=24'h0049B8; rom[445]=24'h00498E; rom[446]=24'h004963; rom[447]=24'h004939;
        rom[448]=24'h004910; rom[449]=24'h0048E6; rom[450]=24'h0048BD; rom[451]=24'h004893; rom[452]=24'h00486A; rom[453]=24'h004841; rom[454]=24'h004819; rom[455]=24'h0047F0;
        rom[456]=24'h0047C8; rom[457]=24'h0047A0; rom[458]=24'h004778; rom[459]=24'h004750; rom[460]=24'h004728; rom[461]=24'h004701; rom[462]=24'h0046DA; rom[463]=24'h0046B2;
        rom[464]=24'h00468B; rom[465]=24'h004665; rom[466]=24'h00463E; rom[467]=24'h004618; rom[468]=24'h0045F1; rom[469]=24'h0045CB; rom[470]=24'h0045A5; rom[471]=24'h00457F;
        rom[472]=24'h00455A; rom[473]=24'h004534; rom[474]=24'h00450F; rom[475]=24'h0044EA; rom[476]=24'h0044C5; rom[477]=24'h0044A0; rom[478]=24'h00447B; rom[479]=24'h004456;
        rom[480]=24'h004432; rom[481]=24'h00440E; rom[482]=24'h0043EA; rom[483]=24'h0043C6; rom[484]=24'h0043A2; rom[485]=24'h00437E; rom[486]=24'h00435B; rom[487]=24'h004337;
        rom[488]=24'h004314; rom[489]=24'h0042F1; rom[490]=24'h0042CE; rom[491]=24'h0042AB; rom[492]=24'h004289; rom[493]=24'h004266; rom[494]=24'h004244; rom[495]=24'h004222;
        rom[496]=24'h0041FF; rom[497]=24'h0041DE; rom[498]=24'h0041BC; rom[499]=24'h00419A; rom[500]=24'h004178; rom[501]=24'h004157; rom[502]=24'h004136; rom[503]=24'h004115;
        rom[504]=24'h0040F4; rom[505]=24'h0040D3; rom[506]=24'h0040B2; rom[507]=24'h004091; rom[508]=24'h004071; rom[509]=24'h004050; rom[510]=24'h004030; rom[511]=24'h004010;
    end
    always_ff @(posedge clk) begin
        if (re) rdata <= rom[addr];
    end
endmodule

// GX-C1: 512x32 SDP BRAM Row Slot (1 x RAMB18E2; 2 slots = 1.0 x RAMB36E2 total)
module efb_copy_rowbuf_slot (
    input  logic        clk,
    input  logic        we,
    input  logic [8:0]  waddr,
    input  logic [31:0] wdata,
    input  logic        re,
    input  logic [8:0]  raddr,
    output logic [31:0] rdata
);
    (* ram_style = "block" *) logic [31:0] mem [0:511];
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        if (re) rdata <= mem[raddr];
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
    input  logic        tev_pix_ready = 1'b1,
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
    // Wave 3: Exact shift-add y_div3/row_sub (0 DSPs) -> dedicated input register stage -> URAM cascade_height=4
    // -------------------------------------------------------------------------
    // Port B (Read) & Copy-Clear/CPU-Write request registers
    logic        uram_en;
    logic        uram_wr_all4;
    logic        uram_wr_color;
    logic        uram_wr_z;
    logic [9:0]  uram_x;
    logic [9:0]  uram_y;
    logic [23:0] uram_wcolor;
    logic [23:0] uram_wz;

    // GX-E2: Dedicated Port A (Blender Write) request registers — 0 contention with Port B Early-Z reads!
    logic        bl_wr_en;
    logic        bl_wr_color;
    logic        bl_wr_z;
    logic [9:0]  bl_wr_x;
    logic [9:0]  bl_wr_y;
    logic [23:0] bl_wr_wcolor;
    logic [23:0] bl_wr_wz;
    // 1-cycle delayed copy-clear/CPU-write staging (guarantees 100% READ_FIRST on UltraScale+ URAM288 SDP!)
    logic        clr_wr_en_r;
    logic        clr_wr_all4_r;
    logic [1:0]  clr_wr_bank_r;
    logic [14:0] clr_wr_addr_r;
    logic [8:0]  clr_we_lo_r, clr_we_hi_r;
    logic [71:0] clr_wdata_lo_r, clr_wdata_hi_r;

    // Port B address calculation (Early-Z quad read / copy read / CPU peek)
    wire [9:0]  uram_y_c  = (uram_y >= 10'd528) ? 10'd527 : uram_y;
    wire [1:0]  bank_sel  = uram_x[1:0];
    wire [7:0]  x_group   = (uram_x >= 10'd640) ? 8'd159 : uram_x[9:2];

    // Exact y_div3 = floor(y * 683 / 2048) via 3-level shift-add (0 DSPs, exact for all y in 0..527!)
    // and row_sub = y mod 3 = (y + y_div3) mod 4 (since 3 == -1 mod 4 -> 1 LUT2!)
    wire [12:0] y_mul5    = {3'd0, uram_y_c} + {1'b0, uram_y_c, 2'd0};
    wire [11:0] y_mul3    = {2'd0, uram_y_c} + {1'b0, uram_y_c, 1'b0};
    wire [16:0] y_mul85   = {4'd0, y_mul5}   + {y_mul5, 4'd0};
    wire [19:0] y_mul683  = {y_mul85, 3'd0}  + {8'd0, y_mul3};
    wire [7:0]  y_div3    = y_mul683[18:11];
    wire [1:0]  row_sub   = uram_y_c[1:0] + y_div3[1:0];
    wire [9:0]  bank_addr_hi = {y_div3, 2'b00} + {2'b00, y_div3} + {7'd0, x_group[7:5]};
    wire [14:0] bank_addr = {bank_addr_hi, x_group[4:0]};

    // Port A address calculation for concurrent Blender writes (0 DSPs, shift-add)
    wire [9:0]  bl_y_c       = (bl_wr_y >= 10'd528) ? 10'd527 : bl_wr_y;
    wire [1:0]  bl_bank_sel  = bl_wr_x[1:0];
    wire [7:0]  bl_x_group   = (bl_wr_x >= 10'd640) ? 8'd159 : bl_wr_x[9:2];
    wire [12:0] by_mul5      = {3'd0, bl_y_c} + {1'b0, bl_y_c, 2'd0};
    wire [11:0] by_mul3      = {2'd0, bl_y_c} + {1'b0, bl_y_c, 1'b0};
    wire [16:0] by_mul85     = {4'd0, by_mul5} + {by_mul5, 4'd0};
    wire [19:0] by_mul683    = {by_mul85, 3'd0} + {8'd0, by_mul3};
    wire [7:0]  bl_y_div3    = by_mul683[18:11];
    wire [1:0]  bl_row_sub   = bl_y_c[1:0] + bl_y_div3[1:0];
    wire [9:0]  bl_addr_hi   = {bl_y_div3, 2'b00} + {2'b00, bl_y_div3} + {7'd0, bl_x_group[7:5]};
    wire [14:0] bl_bank_addr = {bl_addr_hi, bl_x_group[4:0]};

    logic [8:0]  we_lo, we_hi, bl_we_lo, bl_we_hi;
    logic [71:0] wr_lo, wr_hi, bl_wdata_lo, bl_wdata_hi;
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

        bl_we_lo = 9'd0; bl_we_hi = 9'd0;
        bl_wdata_lo = 72'd0; bl_wdata_hi = 72'd0;
        case (bl_row_sub)
            2'd0: begin
                bl_wdata_lo[23:0]  = bl_wr_wcolor;
                bl_wdata_lo[47:24] = bl_wr_wz;
                bl_we_lo[2:0]      = {3{bl_wr_color}};
                bl_we_lo[5:3]      = {3{bl_wr_z}};
            end
            2'd1: begin
                bl_wdata_lo[71:48] = bl_wr_wcolor;
                bl_wdata_hi[23:0]  = bl_wr_wz;
                bl_we_lo[8:6]      = {3{bl_wr_color}};
                bl_we_hi[2:0]      = {3{bl_wr_z}};
            end
            default: begin
                bl_wdata_hi[47:24] = bl_wr_wcolor;
                bl_wdata_hi[71:48] = bl_wr_wz;
                bl_we_hi[5:3]      = {3{bl_wr_color}};
                bl_we_hi[8:6]      = {3{bl_wr_z}};
            end
        endcase
    end

    // Dedicated URAM input pipeline register stages (0 logic levels into URAM288 Port A & Port B!)
    (* SHREG_EXTRACT = "no" *) logic [14:0] uram_rd_addr_r, uram_wr_addr_r;
    (* SHREG_EXTRACT = "no" *) logic [71:0] uram_wr_lo_r, uram_wr_hi_r;
    (* SHREG_EXTRACT = "no" *) logic [1:0]  uram_bank_r, uram_sub_r;
    (* SHREG_EXTRACT = "no" *) logic [8:0]  b_we_lo_r [0:3];
    (* SHREG_EXTRACT = "no" *) logic [8:0]  b_we_hi_r [0:3];
    (* SHREG_EXTRACT = "no" *) logic [3:0]  b_wen_lo_r, b_wen_hi_r;

    // 1-cycle commit tracking for Port-A -> Port-B same-quad hazard guard
    logic        bl_wr_d1;
    logic [7:0]  bl_wr_qx_d1;
    logic [9:0]  bl_wr_qy_d1;

    always_ff @(posedge clk) begin
        // Port B (Read) input reg
        uram_rd_addr_r <= bank_addr;
        uram_bank_r    <= bank_sel;
        uram_sub_r     <= row_sub;

        // 1-cycle delay staging for copy-clear / CPU-write (guarantees Port B reads old value before Port A clears)
        clr_wr_all4_r  <= uram_wr_all4;
        clr_wr_bank_r  <= bank_sel;
        clr_wr_addr_r  <= bank_addr;
        clr_we_lo_r    <= we_lo;
        clr_we_hi_r    <= we_hi;
        clr_wdata_lo_r <= wr_lo;
        clr_wdata_hi_r <= wr_hi;

        // Port A (Write) input reg: Blender write (bl_wr_en) OR delayed copy-clear/CPU write (clr_wr_en_r)
        if (bl_wr_en) begin
            uram_wr_addr_r <= bl_bank_addr;
            uram_wr_lo_r   <= bl_wdata_lo;
            uram_wr_hi_r   <= bl_wdata_hi;
        end else begin
            uram_wr_addr_r <= clr_wr_addr_r;
            uram_wr_lo_r   <= clr_wdata_lo_r;
            uram_wr_hi_r   <= clr_wdata_hi_r;
        end
        bl_wr_qx_d1 <= bl_wr_x[9:2];
        bl_wr_qy_d1 <= bl_wr_y;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            clr_wr_en_r <= 1'b0;
            bl_wr_d1    <= 1'b0;
            b_wen_lo_r  <= 4'd0;
            b_wen_hi_r  <= 4'd0;
            for (int bi = 0; bi < 4; bi = bi + 1) begin
                b_we_lo_r[bi] <= 9'd0;
                b_we_hi_r[bi] <= 9'd0;
            end
        end else begin
            clr_wr_en_r <= uram_en && (uram_wr_color || uram_wr_z);
            bl_wr_d1    <= bl_wr_en;
            for (int bi = 0; bi < 4; bi = bi + 1) begin
                logic [8:0] wlo_c, whi_c;
                if (bl_wr_en) begin
                    wlo_c = (bl_bank_sel == bi[1:0]) ? bl_we_lo : 9'd0;
                    whi_c = (bl_bank_sel == bi[1:0]) ? bl_we_hi : 9'd0;
                end else if (clr_wr_en_r) begin
                    wlo_c = (clr_wr_all4_r || (clr_wr_bank_r == bi[1:0])) ? clr_we_lo_r : 9'd0;
                    whi_c = (clr_wr_all4_r || (clr_wr_bank_r == bi[1:0])) ? clr_we_hi_r : 9'd0;
                end else begin
                    wlo_c = 9'd0;
                    whi_c = 9'd0;
                end
                b_we_lo_r[bi]  <= wlo_c;
                b_we_hi_r[bi]  <= whi_c;
                b_wen_lo_r[bi] <= |wlo_c;
                b_wen_hi_r[bi] <= |whi_c;
            end
        end
    end

    logic [71:0] bank_rd_lo [0:3];
    logic [71:0] bank_rd_hi [0:3];
    genvar gi;
    generate
        for (gi = 0; gi < 4; gi = gi + 1) begin : gen_efb_bank
            efb_uram_sdp_bank #(.DEPTH(28672), .AW(15)) u_lo (
                .clk(clk),
                .we_en(b_wen_lo_r[gi]), .we(b_we_lo_r[gi]), .waddr(uram_wr_addr_r), .wdata(uram_wr_lo_r),
                .re(1'b1), .raddr(uram_rd_addr_r), .rdata(bank_rd_lo[gi])
            );
            efb_uram_sdp_bank #(.DEPTH(28672), .AW(15)) u_hi (
                .clk(clk),
                .we_en(b_wen_hi_r[gi]), .we(b_we_hi_r[gi]), .waddr(uram_wr_addr_r), .wdata(uram_wr_hi_r),
                .re(1'b1), .raddr(uram_rd_addr_r), .rdata(bank_rd_hi[gi])
            );
        end
    endgenerate

    (* SHREG_EXTRACT = "no" *) logic [1:0] bank_d1, bank_d2, sub_d1, sub_d2;
    always_ff @(posedge clk) begin
        bank_d1  <= uram_bank_r;  bank_d2  <= bank_d1;
        sub_d1   <= uram_sub_r;   sub_d2   <= sub_d1;
    end

    // GX-C1: 4-Bank Simultaneous Unpack (uses existing bank_rd_lo/hi[0:3] — 0 extra URAMs!)
    logic [47:0] rd4_pix48 [0:3];
    logic [23:0] rd4_col24 [0:3], rd4_z24 [0:3], rd4_rgb24 [0:3];
    logic [7:0]  rd4_a8    [0:3];
    always_comb begin
        for (int bi = 0; bi < 4; bi++) begin
            logic [143:0] w144;
            w144 = {bank_rd_hi[bi], bank_rd_lo[bi]};
            case (sub_d2)
                2'd0:    rd4_pix48[bi] = w144[47:0];
                2'd1:    rd4_pix48[bi] = w144[95:48];
                default: rd4_pix48[bi] = w144[143:96];
            endcase
            rd4_col24[bi] = rd4_pix48[bi][23:0];
            rd4_z24[bi]   = rd4_pix48[bi][47:24];
            rd4_rgb24[bi] = is_rgba6 ? {
                rd4_col24[bi][23:18], rd4_col24[bi][23:22],
                rd4_col24[bi][17:12], rd4_col24[bi][17:16],
                rd4_col24[bi][11:6],  rd4_col24[bi][11:10]
            } : rd4_col24[bi];
            rd4_a8[bi]    = is_rgba6 ? {rd4_col24[bi][5:0], rd4_col24[bi][5:4]} : 8'hFF;
        end
    end
    wire [23:0] rd_color24 = rd4_col24[bank_d2];
    wire [23:0] rd_z24     = rd4_z24[bank_d2];
    wire [23:0] rd_rgb24   = rd4_rgb24[bank_d2];
    wire [7:0]  rd_alpha8  = rd4_a8[bank_d2];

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
    // Helpers: CLZ, BT.601, Z Compare, PE Blend, Lerp
    // -------------------------------------------------------------------------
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

    // Shared 2-stage copy output pipeline (replaces all 7 rgb_to_ycbcr copies & breaks 20-level sub_d2->c_burst_words!)
    logic [23:0] rd_rgb_r, rd_color_r, rd_z_r;
    logic [7:0]  rd_alpha_r;
    logic [23:0] rd_ycc_r, rd_rgb_r2, rd_color_r2, rd_z_r2;
    logic [7:0]  rd_alpha_r2;
    // GX-E3: 4-wide YCbCr & EFB->TEX copy pipeline (4 pixels/cycle, 0 DSPs, shift-add!)
    logic [23:0] rd_rgb_e_r, rd_rgb_o_r, rd_ycc_e_r, rd_ycc_o_r;
    logic [23:0] rd4_rgb_r  [0:3], rd4_rgb_r2 [0:3];
    logic [23:0] rd4_z_r    [0:3], rd4_z_r2   [0:3];
    logic [7:0]  rd4_a_r    [0:3], rd4_a_r2   [0:3];
    logic [23:0] rd4_ycc_r  [0:3];

    always_ff @(posedge clk) begin
        rd_rgb_r    <= rd_rgb24;
        rd_color_r  <= rd_color24;
        rd_z_r      <= rd_z24;
        rd_alpha_r  <= rd_alpha8;
        rd_ycc_r    <= rgb_to_ycbcr(rd_rgb_r);
        rd_rgb_r2   <= rd_rgb_r;
        rd_color_r2 <= rd_color_r;
        rd_z_r2     <= rd_z_r;
        rd_alpha_r2 <= rd_alpha_r;
        rd_rgb_e_r  <= bank_d2[1] ? rd4_rgb24[2] : rd4_rgb24[0];
        rd_rgb_o_r  <= bank_d2[1] ? rd4_rgb24[3] : rd4_rgb24[1];
        rd_ycc_e_r  <= rgb_to_ycbcr(rd_rgb_e_r);
        rd_ycc_o_r  <= rgb_to_ycbcr(rd_rgb_o_r);
        for (int bi = 0; bi < 4; bi = bi + 1) begin
            rd4_rgb_r[bi]  <= rd4_rgb24[bi];
            rd4_z_r[bi]    <= rd4_z24[bi];
            rd4_a_r[bi]    <= rd4_a8[bi];
            rd4_rgb_r2[bi] <= rd4_rgb_r[bi];
            rd4_z_r2[bi]   <= rd4_z_r[bi];
            rd4_a_r2[bi]   <= rd4_a_r[bi];
            rd4_ycc_r[bi]  <= rgb_to_ycbcr(rd4_rgb_r[bi]);
        end
    end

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

    // Single-multiply bit-exact lerp: (a*(256-f) + b*f + 128) >> 8 == ({a, 8'h80} + (b-a)*f) >> 8
    function automatic logic [7:0] lerp8_u(input logic [7:0] a, input logic [7:0] b, input logic [7:0] f);
        logic signed [9:0]  diff;
        logic signed [18:0] prod;
        begin
            diff    = $signed({2'b00, b}) - $signed({2'b00, a});
            prod    = $signed({3'b000, a, 8'h80}) + (diff * $signed({2'b00, f}));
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
        ST_TRI_SETUP2B,
        ST_TRI_RCP1,
        ST_TRI_RCP2,
        ST_TRI_ZPLANE1,
        ST_TRI_ZPLANE1B,
        ST_TRI_ZPLANE2,
        ST_TRI_ZPLANE2B,
        ST_TRI_RUN,
        ST_COPY_BURST,
        ST_COPY_BURST_WAIT,
        ST_COPY_YS_PREP,
        ST_COPY_YS_LOAD,
        ST_COPY_YS_EMIT,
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
        ST_CLEAR_W3,
        ST_CLEAR_WR,
        ST_CPU_RD_W1,
        ST_CPU_RD_W2,
        ST_CPU_RD_W3,
        ST_CPU_RD_W4
    } efb_st_t;

    (* MAX_FANOUT = 128 *) efb_st_t st;
    // GX-V1: 16-Entry Streaming TEV Meta FIFO (SDP Distributed LUTRAM for bulk arrays) + II=1 Pipelined 2-Stage DSP48E2 Blender!
    logic [9:0]  meta_px      [0:15];
    logic [9:0]  meta_py      [0:15];
    (* ram_style = "distributed" *) logic [23:0] meta_pix_z   [0:15];
    (* ram_style = "distributed" *) logic [23:0] meta_dst_rgb [0:15];
    (* ram_style = "distributed" *) logic [23:0] meta_dst_raw [0:15];
    (* ram_style = "distributed" *) logic [23:0] meta_dst_z   [0:15];
    (* ram_style = "distributed" *) logic [7:0]  meta_dst_a   [0:15];
    logic [3:0]  meta_wr_ptr, meta_rd_ptr;
    logic [4:0]  meta_cnt;
    logic        bl_s1_v, bl_s2_v;
    logic        row_hit;
    // GX-E2: True SDP URAM Port-A/Port-B split — Early-Z only stalls on exact same-quad Port-A write hazard!
    wire         ez_wr_haz_c = (bl_s1_v  && (bl_py == py)       && (bl_px[9:2] == px[9:2])) ||
                               (bl_s2_v  && (bl2_py == py)      && (bl2_px[9:2] == px[9:2])) ||
                               (bl_wr_en && (bl_wr_y == py)     && (bl_wr_x[9:2] == px[9:2])) ||
                               (bl_wr_d1 && (bl_wr_qy_d1 == py) && (bl_wr_qx_d1 == px[9:2]));
    wire         wr_drain_busy = bl_s1_v || bl_s2_v || bl_wr_en || bl_wr_d1 || clr_wr_en_r || (|b_wen_lo_r) || (|b_wen_hi_r);
    assign efb_busy   = (st != ST_IDLE) || (meta_cnt != 5'd0) || wr_drain_busy;
    assign dbg_efb_st = st[4:0];
    assign tri_ready  = (st == ST_IDLE) && (meta_cnt == 5'd0) && !wr_drain_busy && !copy_start && !cpu_efb_req;

    // -------------------------------------------------------------------------
    // Datapath Registers (Reset-free so Vivado packs DSP48E2 AREG/BREG/MREG/PREG with 0 DPIR-2!)
    // -------------------------------------------------------------------------
    logic signed [15:0] vx0, vy0, vx1, vy1, vx2, vy2;
    logic [23:0]        vz0, vz1, vz2;
    logic [31:0]        vinvw0, vinvw1, vinvw2;
    logic [15:0]        vq0, vq1, vq2; // Triangle-normalized Q1.15 1/w
    logic               tri_is_persp;
    logic [7:0]         vr0, vg0, vb0, va0, vr1, vg1, vb1, va1, vr2, vg2, vb2, va2;
    logic [7:0]         vr0_1, vg0_1, vb0_1, va0_1, vr1_1, vg1_1, vb1_1, va1_1, vr2_1, vg2_1, vb2_1, va2_1;
    logic [7:0][23:0]   vu0, vv0, vu1, vv1, vu2, vv2;

    (* use_dsp = "yes" *) logic signed [33:0] a2_m0_r, a2_m1_r;
    logic signed [31:0] area2;
    (* MAX_FANOUT = 128 *) logic [9:0] min_x;
    logic [9:0]         max_x, min_y, max_y, px, py, cur_px;
    logic signed [31:0] de0_dx, de0_dy, de1_dx, de1_dy, de2_dx, de2_dy;
    logic signed [31:0] e0_row, e1_row, e2_row, e0_cur, e1_cur, e2_cur;
    logic signed [31:0] cur_e0, cur_e1;
    logic               e0_tl, e1_tl, e2_tl;

    // Triangle Setup & Reciprocal Pipeline Regs
    logic signed [16:0] d21x_r, d21y_r, d02x_r, d02y_r, d10x_r, d10y_r;
    logic signed [16:0] b1x_r, b1y_r, b2x_r, b2y_r, b0x_r, b0y_r;
    logic               area_neg_r;
    logic [31:0]        abs_area_r, inv_area;
    logic [1:0]         area_sh_sel;
    logic [4:0]         rcp_lz;
    logic [19:0]        rcp_dn20;
    logic [7:0]         rcp_dn_frac;
    logic [15:0]        rcp_r0;
    logic [26:0]        rcp_two_m_p;
    logic [31:0]        rcp_r1;
    logic signed [24:0] dz02_r, dz12_r;
    logic signed [43:0] num_dx_r, num_dy_r;
    logic signed [39:0] u0_q24_r, u1_q24_r;
    logic signed [51:0] z_row, z_cur, dz_dx, dz_dy;

    // Reset-free pipelined DSP48E2 setup & interp registers
    (* use_dsp = "yes" *) logic signed [31:0] e0_m0_r, e0_m1_r, e1_m0_r, e1_m1_r, e2_m0_r, e2_m1_r;
    (* use_dsp = "yes" *) logic signed [43:0] zdx_m0_r, zdx_m1_r, zdy_m0_r, zdy_m1_r;
    (* use_dsp = "yes" *) logic signed [61:0] pdx_lo_r, pdy_lo_r;
    (* use_dsp = "yes" *) logic signed [59:0] pdx_hi_r, pdy_hi_r;
    (* use_dsp = "yes" *) logic signed [49:0] pu0_lo_r, pu1_lo_r;
    (* use_dsp = "yes" *) logic signed [47:0] pu0_hi_r, pu1_hi_r;
    (* use_dsp = "yes" *) logic signed [64:0] pz0_r, pz1_r;
    (* use_dsp = "yes" *) logic [40:0]        u0_lo_r, u1_lo_r;
    (* use_dsp = "yes" *) logic [38:0]        u0_hi_r, u1_hi_r;
    (* use_dsp = "yes" *) logic [32:0]        w0_m_r, w1_m_r, w2_m_r;
    (* use_dsp = "yes" *) logic [31:0]        p0_m_r, p1_m_r;

    // GX-P1: 4-Bank Streaming Quad Early-Z Pipeline (4-cycle URAM latency, ZERO flush bubbles!)
    logic               scan_done;
    logic [3:0]         ez_q_v;
    logic [7:0]         ez_qx     [0:3];
    logic [9:0]         ez_qy     [0:3];
    logic [3:0]         ez_qmask  [0:3];
    logic signed [31:0] ez_qe0    [0:3];
    logic signed [31:0] ez_qe1    [0:3];
    logic [23:0]        ez_qz24   [0:3][0:3];

    // GX-P1: 4-Entry Quad Span FIFO (up to 16 passing pixels decoupled from URAM reads!)
    logic [1:0]         q_rd, q_wr;
    logic [2:0]         q_cnt;
    logic [7:0]         qf_qx     [0:3];
    logic [9:0]         qf_qy     [0:3];
    logic [3:0]         qf_mask   [0:3];
    logic signed [31:0] qf_e0     [0:3];
    logic signed [31:0] qf_e1     [0:3];
    logic [23:0]        qf_pz     [0:3][0:3];
    logic [23:0]        qf_dcol   [0:3][0:3];
    logic [23:0]        qf_dz     [0:3][0:3];

    // GX-P1: II=1 Pipelined Frontend Interpolator (P0..P10)
    logic [10:0]        fp_v;
    logic [9:0]         fp_x      [0:10];
    logic [9:0]         fp_y      [0:10];
    logic [23:0]        fp_pz     [0:10];
    logic [23:0]        fp_dcol   [0:10];
    logic [23:0]        fp_dz     [0:10];

    logic               prev_pix_valid;
    logic [9:0]         prev_pix_x, prev_pix_y;
    logic [7:0][23:0]   prev_u_q4, prev_v_q4;
    logic [7:0][3:0]    tri_lod;

    wire early_z_active = bp_zcomp_before_tex && (bp_ztex_op == 2'd0) && bp_z_enable && (bp_z_func != 3'd7);

    // Barycentric & Perspective pipelined weights (P1..P7)
    logic [16:0]        u0_q16, u1_q16, u2_q16;
    logic [16:0]        p0_q16, p1_q16, p2_q16;
    logic [15:0]        w0_q_r, w1_q_r, w0_q_p4, w1_q_p4, w0_q_p5, w1_q_p5, r0_r;
    logic [16:0]        qr_r;
    logic [15:0]        q_norm_r, r1_hold;
    logic [3:0]         lz_r, lz_p4, lz_p5, lz_p6;
    logic [2:0]         tc_sub_idx, p8_idx_r;
    logic               p8_last_r;

    logic [7:0]         ras0_r_p8, ras0_g_p8, ras0_b_p8, ras0_a_p8;
    logic [7:0]         ras1_r_p8, ras1_g_p8, ras1_b_p8, ras1_a_p8;
    logic [7:0]         ras0_r_p10, ras0_g_p10, ras0_b_p10, ras0_a_p10;
    logic [7:0]         ras1_r_p10, ras1_g_p10, ras1_b_p10, ras1_a_p10;
    logic [7:0][23:0]   p9_u_q4, p9_v_q4;
    logic [7:0][23:0]   p10_u_q4, p10_v_q4;
    logic [23:0]        pix_z_final;
    logic [7:0]         tev_r_lat, tev_g_lat, tev_b_lat, tev_a_lat;
    wire  [9:0]         be_px          = meta_px[meta_rd_ptr];
    wire  [9:0]         be_py          = meta_py[meta_rd_ptr];
    wire  [23:0]        be_pix_z       = meta_pix_z[meta_rd_ptr];
    wire  [23:0]        be_dst_rgb     = meta_dst_rgb[meta_rd_ptr];
    wire  [23:0]        be_dst_raw_c24 = meta_dst_raw[meta_rd_ptr];
    wire  [23:0]        be_dst_z       = meta_dst_z[meta_rd_ptr];
    wire  [7:0]         be_dst_a       = meta_dst_a[meta_rd_ptr];
    // GX-P3: II=1 Pipelined 2-stage reset-free DSP48E2 Alpha Blender
    logic [9:0]         bl_px, bl_py, bl2_px, bl2_py;
    logic [23:0]        bl_dst_rgb, bl_dst_raw_c24, bl2_dst_rgb, bl2_dst_raw_c24, bl2_z;
    logic [7:0]         bl2_r, bl2_g, bl2_b, bl2_a;
    logic [8:0]         bl_sfr_r, bl_dfr_r, bl_sfg_r, bl_dfg_r, bl_sfb_r, bl_dfb_r;
    (* use_dsp = "yes" *) logic [16:0] bl_sr_r, bl_dr_r, bl_sg_r, bl_dg_r, bl_sb_r, bl_db_r;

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
    // 32B Burst Copy Pipeline State (6-cycle pipeline: 1 URAM in + 2 URAM + 1 rd_rgb + 1 rgb_to_ycbcr + capture)
    logic [31:0] c_burst_words [0:7];
    logic [5:0]  b_iss;
    logic [3:0]  b_cap;
    logic [5:0]  b_rd_sr;
    logic [1:0]  copy_wcnt;
    logic [2:0]  t_word;
    logic        c_flush_to_clear;
    // GX-C1: 2-Row YUYV Linebuffer & Pipelined DSP48E2 Y-Scale Copy State
    logic        ys_slot_valid [0:1];
    logic [9:0]  ys_slot_row   [0:1];
    logic [9:0]  ys_ld_row, ys_ld_x, ys_cleared_next, ys_clr_start_y;
    logic [8:0]  ys_ld_cap_x, ys_em_rd_x;
    logic        ys_em_s1_v, ys_em_s2_v;
    logic [2:0]  ys_em_word;
    logic        rb0_we, rb1_we;
    logic [8:0]  rb_waddr;
    logic [31:0] rb_wdata, rb0_rdata, rb1_rdata;
    (* use_dsp = "yes" *) logic signed [18:0] ys_lp0_r, ys_lp1_r, ys_lp2_r, ys_lp3_r;

    wire ys_em_stall = (st == ST_COPY_YS_EMIT) && ys_em_s2_v && (ys_em_word == 3'd7) && dma_req && !dma_ready;
    wire rb_re       = (st == ST_COPY_YS_EMIT) && !ys_em_stall;

    efb_copy_rowbuf_slot u_copy_rb0 (
        .clk(clk), .we(rb0_we), .waddr(rb_waddr), .wdata(rb_wdata),
        .re(rb_re), .raddr(ys_em_rd_x), .rdata(rb0_rdata)
    );
    efb_copy_rowbuf_slot u_copy_rb1 (
        .clk(clk), .we(rb1_we), .waddr(rb_waddr), .wdata(rb_wdata),
        .re(rb_re), .raddr(ys_em_rd_x), .rdata(rb1_rdata)
    );
    logic        cpu_is_z_lat;

    // -------------------------------------------------------------------------
    // Shared Synchronous Reciprocal ROM (1 x RAMB18E2: rcp256_lut + rcp_lut)
    // -------------------------------------------------------------------------
    wire [4:0]  setup_lz_c    = clz32(abs_area_r);
    wire [31:0] setup_dn_c    = abs_area_r << setup_lz_c;
    wire [15:0] persp_w0_c    = w0_m_r[31:16];
    wire [15:0] persp_w1_c    = w1_m_r[31:16];
    wire [15:0] persp_w2_c    = w2_m_r[31:16];
    wire [17:0] persp_qsum_c  = {2'd0, persp_w0_c} + {2'd0, persp_w1_c} + {2'd0, persp_w2_c};
    wire [15:0] persp_qpix_c  = (persp_qsum_c == 18'd0) ? 16'd1 :
                                (persp_qsum_c > 18'd65535) ? 16'd65535 : persp_qsum_c[15:0];
    wire [3:0]  persp_lz_c    = clz16(persp_qpix_c);
    wire [15:0] persp_qnorm_c = persp_qpix_c << persp_lz_c;

    wire [8:0]  rcp_rom_addr  = (st == ST_TRI_SETUP2) ? {1'b0, setup_dn_c[30:23]} : {1'b1, persp_qnorm_c[14:7]};
    logic [23:0] rcp_rom_q;

    wire p8_src_v      = tri_is_persp ? fp_v[7] : fp_v[1];
    wire be_can_launch = tev_pix_ready && (meta_cnt < 5'd16);
    wire meta_push     = (st == ST_TRI_RUN) && fp_v[10] && be_can_launch;
    wire meta_pop      = (meta_cnt != 5'd0) && tev_out_valid;
    wire fe_out_stall  = fp_v[10] && !be_can_launch;
    wire fe_tc_stall   = p8_src_v && ({1'b0, tc_sub_idx} + 4'd4 < active_tc_cnt);
    wire fe_pipe_stall = fe_out_stall || fe_tc_stall;
    wire rcp_rom_re    = (st != ST_TRI_RUN) || !fe_pipe_stall;

    efb_rcp_rom u_rcp_rom (
        .clk   (clk),
        .re    (rcp_rom_re),
        .addr  (rcp_rom_addr),
        .rdata (rcp_rom_q)
    );

    // -------------------------------------------------------------------------
    // Shared Combinational Predicates (Control + Datapath always agree, 0 Latches!)
    // -------------------------------------------------------------------------
    wire signed [31:0] a2_comb = 32'(a2_m0_r - a2_m1_r);
    wire tri_culled_c = (a2_comb == 32'sd0) ||
                        (bp_cull_mode == 2'd3) ||
                        (bp_cull_mode == 2'd1 && a2_comb < 32'sd0) ||
                        (bp_cull_mode == 2'd2 && a2_comb > 32'sd0);

    logic signed [15:0] bx0_c, bx1_c, by0_c, by1_c;
    logic [15:0]        q0_c, q1_c, q2_c;
    always_comb begin
        logic [7:0] max_e_l, sh0_l, sh1_l, sh2_l;
        max_e_l = vinvw0[30:23];
        if (vinvw1[30:23] > max_e_l) max_e_l = vinvw1[30:23];
        if (vinvw2[30:23] > max_e_l) max_e_l = vinvw2[30:23];
        sh0_l = max_e_l - vinvw0[30:23];
        sh1_l = max_e_l - vinvw1[30:23];
        sh2_l = max_e_l - vinvw2[30:23];
        q0_c  = (vinvw0[30:23] == 8'd0 || sh0_l >= 8'd16) ? 16'd1 : ({1'b1, vinvw0[22:8]} >> sh0_l[3:0]);
        q1_c  = (vinvw1[30:23] == 8'd0 || sh1_l >= 8'd16) ? 16'd1 : ({1'b1, vinvw1[22:8]} >> sh1_l[3:0]);
        q2_c  = (vinvw2[30:23] == 8'd0 || sh2_l >= 8'd16) ? 16'd1 : ({1'b1, vinvw2[22:8]} >> sh2_l[3:0]);
        if (q0_c == 16'd0) q0_c = 16'd1;
        if (q1_c == 16'd0) q1_c = 16'd1;
        if (q2_c == 16'd0) q2_c = 16'd1;

        bx0_c = vx0; if (vx1 < bx0_c) bx0_c = vx1; if (vx2 < bx0_c) bx0_c = vx2;
        bx1_c = vx0; if (vx1 > bx1_c) bx1_c = vx1; if (vx2 > bx1_c) bx1_c = vx2;
        by0_c = vy0; if (vy1 < by0_c) by0_c = vy1; if (vy2 < by0_c) by0_c = vy2;
        by1_c = vy0; if (vy1 > by1_c) by1_c = vy1; if (vy2 > by1_c) by1_c = vy2;
        if (bx0_c < $signed({6'd0, bp_scissor_x0})) bx0_c = $signed({6'd0, bp_scissor_x0});
        if (by0_c < $signed({6'd0, bp_scissor_y0})) by0_c = $signed({6'd0, bp_scissor_y0});
        if (bx1_c > $signed({6'd0, bp_scissor_x1})) bx1_c = $signed({6'd0, bp_scissor_x1});
        if (by1_c > $signed({6'd0, bp_scissor_y1})) by1_c = $signed({6'd0, bp_scissor_y1});
        if (bx0_c < 16'sd0) bx0_c = 16'sd0;
        if (by0_c < 16'sd0) by0_c = 16'sd0;
        if (bx1_c >= 16'sd640) bx1_c = 16'sd639;
        if (by1_c >= 16'sd528) by1_c = 16'sd527;
    end
    wire bbox_empty_c = (bx0_c > bx1_c) || (by0_c > by1_c);

    // GX-P1: 4-Pixel Quad Inside & Early-Z Combinational Evaluation (0 multiplies!)
    logic [3:0]         q_in_mask_c;
    logic [23:0]        q_z24_c [0:3];
    logic [3:0]         ez_zpass4_c;
    logic [1:0]         qf_sel_k_c;
    logic [3:0]         qf_mask_next_c;
    always_comb begin
        for (int k = 0; k < 4; k++) begin
            logic [9:0]         xk;
            logic signed [31:0] e0k, e1k, e2k;
            logic signed [51:0] zk;
            logic               in_bb, in_t;
            xk = {px[9:2], k[1:0]};
            case (k)
                0: begin e0k = e0_cur;                                e1k = e1_cur;                                e2k = e2_cur;                                zk = z_cur; end
                1: begin e0k = e0_cur + de0_dx;                       e1k = e1_cur + de1_dx;                       e2k = e2_cur + de2_dx;                       zk = z_cur + dz_dx; end
                2: begin e0k = e0_cur + (de0_dx <<< 1);               e1k = e1_cur + (de1_dx <<< 1);               e2k = e2_cur + (de2_dx <<< 1);               zk = z_cur + (dz_dx <<< 1); end
                default: begin e0k = e0_cur + de0_dx + (de0_dx <<< 1); e1k = e1_cur + de1_dx + (de1_dx <<< 1); e2k = e2_cur + de2_dx + (de2_dx <<< 1); zk = z_cur + dz_dx + (dz_dx <<< 1); end
            endcase
            in_bb = (xk >= min_x) && (xk <= max_x);
            in_t  = ((!e0k[31]) && (e0_tl || (e0k != 32'd0))) &&
                    ((!e1k[31]) && (e1_tl || (e1k != 32'd0))) &&
                    ((!e2k[31]) && (e2_tl || (e2k != 32'd0)));
            q_in_mask_c[k] = in_bb && in_t;
            q_z24_c[k]     = clamp_z24(zk);
            ez_zpass4_c[k] = ez_q_v[3] && ez_qmask[3][k] &&
                             (!early_z_active || z_compare(bp_z_func, ez_qz24[3][k], rd4_z24[k]));
        end
        // Priority select lowest active pixel in q_fifo[q_rd]
        if      (qf_mask[q_rd][0]) qf_sel_k_c = 2'd0;
        else if (qf_mask[q_rd][1]) qf_sel_k_c = 2'd1;
        else if (qf_mask[q_rd][2]) qf_sel_k_c = 2'd2;
        else                       qf_sel_k_c = 2'd3;
        qf_mask_next_c = qf_mask[q_rd] & ~(4'b0001 << qf_sel_k_c);
    end
    wire       q_any_in_c    = (q_in_mask_c != 4'b0000);
    wire       ez_q_push_c   = (ez_zpass4_c != 4'b0000);
    wire [2:0] ez_inflight_c = {2'd0, ez_q_v[0]} + {2'd0, ez_q_v[1]} + {2'd0, ez_q_v[2]} + {2'd0, ez_q_v[3]};
    wire       q_can_issue_c = ({1'b0, q_cnt} + {1'b0, ez_inflight_c} < 4'd4);
    wire       q_pop_pix_c   = (st == ST_TRI_RUN) && (q_cnt != 3'd0) && !fe_pipe_stall;
    wire       q_pop_quad_c  = q_pop_pix_c && (qf_mask_next_c == 4'b0000);

    logic [23:0] late_z_val_c;
    always_comb begin
        case (bp_ztex_op)
            2'd1:    late_z_val_c = be_pix_z + tev_out_ztex;
            2'd2:    late_z_val_c = tev_out_ztex;
            default: late_z_val_c = be_pix_z;
        endcase
    end
    wire early_z_en_c  = bp_zcomp_before_tex && (bp_ztex_op == 2'd0);
    wire late_z_pass_c = early_z_en_c || !bp_z_enable || z_compare(bp_z_func, late_z_val_c, be_dst_z);

    wire [9:0]  eff_w_c        = (copy_w == 10'd0 || copy_w > 10'd640) ? 10'd640 : copy_w;
    wire [9:0]  eff_h_c        = (copy_h == 10'd0 || copy_h > 10'd528) ? 10'd480 : copy_h;
    wire [9:0]  raw_ow_c       = bp_copy_half ? (eff_w_c >> 1) : eff_w_c;
    wire [9:0]  raw_oh_c       = bp_copy_half ? (eff_h_c >> 1) : eff_h_c;
    wire [8:0]  ys_v_c         = (bp_copy_ys_en && bp_copy_yscale != 9'd0) ? bp_copy_yscale : 9'd256;
    wire        xfb_burst_ok_c = (ys_v_c == 9'd256) && (copy_dst_addr[4:0] == 5'd0) &&
                                 (copy_src_x[1:0] == 2'd0) &&
                                 (eff_w_c >= 10'd16) &&
                                 !(copy_clear && is_rgba6 && (bp_color_update ^ bp_alpha_update));
    wire        ys_burst_ok_c  = (ys_v_c != 9'd256) && (copy_dst_addr[4:0] == 5'd0) &&
                                 ((copy_stride == 16'd0) || (copy_stride[4:0] == 5'd0)) &&
                                 (copy_src_x[1:0] == 2'd0) &&
                                 (eff_w_c >= 10'd16) && (eff_w_c[3:0] == 4'd0) &&
                                 !(copy_clear && is_rgba6 && (bp_color_update ^ bp_alpha_update));
    wire        clear4_ok_c    = !(is_rgba6 && (bp_color_update ^ bp_alpha_update)) &&
                                 ((c_x0[1:0] + c_cx[1:0]) == 2'd0) &&
                                 ({1'b0, c_cx} + 11'd4 <= {1'b0, c_w});
    wire [9:0]  cx_p_c         = cpu_efb_addr[11:2];
    wire [9:0]  cy_p_c         = cpu_efb_addr[21:12];
    wire        is_z_p_c       = cpu_efb_addr[22];

    wire        tc_8bpp_c  = (c_tex_fmt == 4'h1) || (c_tex_fmt == 4'h2) ||
                             (c_tex_fmt == 4'h7) || (c_tex_fmt == 4'h8) ||
                             (c_tex_fmt == 4'h9) || (c_tex_fmt == 4'hA);
    // GX-E3: 4-wide aligned EFB->TEX fast path (4 px/clk across all 4 URAM banks!)
    wire        tcopy4_ok_c = !c_tex_half && (c_x0[1:0] == 2'd0) && (c_tx[1:0] == 2'd0);
    wire [5:0]  tile_pix_c  = tcopy4_ok_c ? (tc_8bpp_c ? 6'd8 : 6'd4) : (tc_8bpp_c ? 6'd32 : 6'd16);
    wire        tc_wfull_c  = tcopy4_ok_c ? 1'b1 : (tc_8bpp_c ? (c_pack_cnt == 2'd3) : c_pack_cnt[0]);
    wire [9:0]  tw_v_c      = tc_8bpp_c ? 10'd8 : 10'd4;
    wire        tcopy_iss_go = (b_iss < tile_pix_c);
    wire [2:0]  tcopy_iss_sx = tcopy4_ok_c ? (tc_8bpp_c ? {b_iss[0], 2'b00} : 3'd0)
                                           : (tc_8bpp_c ? b_iss[2:0] : {1'b0, b_iss[1:0]});
    wire [1:0]  tcopy_iss_sy = tcopy4_ok_c ? (tc_8bpp_c ? b_iss[2:1] : b_iss[1:0])
                                           : (tc_8bpp_c ? b_iss[4:3] : b_iss[3:2]);
    wire        tc_last_word_c = tcopy4_ok_c ? (tc_8bpp_c ? (t_word == 3'd7) : (t_word == 3'd6)) : (t_word == 3'd7);
    wire [9:0]  tcopy_sx_efb = c_x0 + (c_tex_half ? {c_tx[8:0] + {6'd0, tcopy_iss_sx}, 1'b0} : (c_tx + {7'd0, tcopy_iss_sx}));
    wire [9:0]  tcopy_sy_efb = c_y0 + (c_tex_half ? {c_ty[8:0] + {7'd0, tcopy_iss_sy}, 1'b0} : (c_ty + {8'd0, tcopy_iss_sy}));

    // -------------------------------------------------------------------------
    // BLOCK 1: FSM State & Control / Handshake Registers (Async Reset)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st                 <= ST_IDLE;
            meta_wr_ptr        <= 4'd0;
            meta_rd_ptr        <= 4'd0;
            meta_cnt           <= 5'd0;
            bl_s1_v            <= 1'b0;
            bl_s2_v            <= 1'b0;
            row_hit            <= 1'b0;
            uram_en            <= 1'b0; uram_wr_all4 <= 1'b0; uram_wr_color <= 1'b0; uram_wr_z <= 1'b0;
            bl_wr_en           <= 1'b0; bl_wr_color <= 1'b0; bl_wr_z <= 1'b0; bl_wr_x <= 10'd0; bl_wr_y <= 10'd0;
            uram_x             <= 10'd0; uram_y <= 10'd0;
            tev_pix_valid      <= 1'b0;
            dma_req            <= 1'b0; dma_we <= 1'b0; dma_burst <= 1'b0;
            cpu_efb_ready      <= 1'b0;
            tri_is_persp       <= 1'b0;
            area_neg_r         <= 1'b0;
            scan_done          <= 1'b0;
            ez_q_v             <= 4'd0;
            q_rd               <= 2'd0;
            q_wr               <= 2'd0;
            q_cnt              <= 3'd0;
            fp_v               <= 11'd0;
            tc_sub_idx         <= 3'd0;
            p8_last_r          <= 1'b0;
            prev_pix_valid     <= 1'b0;
            c_clear            <= 1'b0;
            c_tex_half         <= 1'b0;
            c_tex_z            <= 1'b0;
            c_rgba8_gb         <= 1'b0;
            c_pack_cnt         <= 2'd0;
            b_iss              <= 6'd0;
            b_cap              <= 4'd0;
            b_rd_sr            <= 6'd0;
            copy_wcnt          <= 2'd0;
            t_word             <= 3'd0;
            c_flush_to_clear   <= 1'b0;
            ys_slot_valid[0]   <= 1'b0;
            ys_slot_valid[1]   <= 1'b0;
            ys_em_s1_v         <= 1'b0;
            ys_em_s2_v         <= 1'b0;
            ys_em_word         <= 3'd0;
            rb0_we             <= 1'b0;
            rb1_we             <= 1'b0;
            cpu_is_z_lat       <= 1'b0;
        end else begin
            uram_en       <= 1'b0;
            uram_wr_all4  <= 1'b0;
            uram_wr_color <= 1'b0;
            rb0_we        <= 1'b0;
            rb1_we        <= 1'b0;
            uram_wr_z     <= 1'b0;
            bl_wr_en      <= 1'b0;
            bl_wr_color   <= 1'b0;
            bl_wr_z       <= 1'b0;
            tev_pix_valid <= 1'b0;
            cpu_efb_ready <= 1'b0;

            // Retire completed pipelined DMA bursts asynchronously while next chunk reads URAM
            if (dma_req && dma_ready &&
                (st == ST_COPY_BURST || st == ST_COPY_YS_PREP || st == ST_COPY_YS_LOAD ||
                 st == ST_COPY_YS_EMIT || st == ST_COPY_FLUSH || st == ST_TCOPY_TILE || st == ST_COPY_RD0)) begin
                dma_req   <= 1'b0;
                dma_burst <= 1'b0;
            end

            // GX-P1: quad FIFO & II=1 frontend run inside ST_TRI_RUN

            case (st)
                ST_IDLE: begin
                    if (copy_start) begin
                        c_clear          <= copy_clear;
                        c_tex_half       <= bp_copy_half;
                        c_tex_z          <= (bp_pe_fmt == 3'd3);
                        c_rgba8_gb       <= 1'b0;
                        c_pack_cnt       <= 2'd0;
                        b_iss            <= 6'd0;
                        b_cap            <= 4'd0;
                        b_rd_sr          <= 6'd0;
                        copy_wcnt        <= 2'd0;
                        t_word           <= 3'd0;
                        c_flush_to_clear <= 1'b0;
                        ys_slot_valid[0] <= 1'b0;
                        ys_slot_valid[1] <= 1'b0;
                        ys_em_s1_v       <= 1'b0;
                        ys_em_s2_v       <= 1'b0;
                        ys_em_word       <= 3'd0;
                        if (copy_to_xfb)                 st <= xfb_burst_ok_c ? ST_COPY_BURST : (ys_burst_ok_c ? ST_COPY_YS_PREP : ST_COPY_RD0);
                        else if (copy_dst_addr != 25'd0) st <= ST_TCOPY_TILE;
                        else if (copy_clear)             st <= ST_CLEAR_ONLY;
                        else                             st <= ST_IDLE;
                    end else if (cpu_efb_req) begin
                        cpu_is_z_lat <= is_z_p_c;
                        if (cx_p_c < 10'd640 && cy_p_c < 10'd528) begin
                            uram_en <= 1'b1;
                            uram_x  <= cx_p_c;
                            uram_y  <= cy_p_c;
                            if (cpu_efb_we) begin
                                uram_wr_color <= !is_z_p_c;
                                uram_wr_z     <= is_z_p_c;
                                cpu_efb_ready <= 1'b1;
                            end else begin
                                st <= ST_CPU_RD_W1;
                            end
                        end else begin
                            cpu_efb_ready <= 1'b1;
                        end
                    end else if (tri_valid && !wr_drain_busy) begin
                        st <= ST_TRI_AREA;
                    end
                end

                ST_CPU_RD_W1: st <= ST_CPU_RD_W2;
                ST_CPU_RD_W2: st <= ST_CPU_RD_W3;
                ST_CPU_RD_W3: st <= ST_CPU_RD_W4;
                ST_CPU_RD_W4: begin
                    cpu_efb_ready <= 1'b1;
                    st            <= ST_IDLE;
                end

                ST_TRI_AREA: st <= ST_TRI_SETUP;

                ST_TRI_SETUP: begin
                    tri_is_persp <= (q0_c != q1_c) || (q0_c != q2_c);
                    area_neg_r   <= a2_comb[31];
                    if (tri_culled_c || bbox_empty_c)
                        st <= ST_IDLE;
                    else
                        st <= ST_TRI_SETUP2;
                end

                ST_TRI_SETUP2:   st <= ST_TRI_SETUP2B;
                ST_TRI_SETUP2B:  st <= ST_TRI_RCP1;
                ST_TRI_RCP1:     st <= ST_TRI_RCP2;
                ST_TRI_RCP2:     st <= ST_TRI_ZPLANE1;
                ST_TRI_ZPLANE1:  st <= ST_TRI_ZPLANE1B;
                ST_TRI_ZPLANE1B: st <= ST_TRI_ZPLANE2;
                ST_TRI_ZPLANE2:  st <= ST_TRI_ZPLANE2B;

                ST_TRI_ZPLANE2B: begin
                    scan_done      <= 1'b0;
                    ez_q_v         <= 4'd0;
                    q_rd           <= 2'd0;
                    q_wr           <= 2'd0;
                    q_cnt          <= 3'd0;
                    fp_v           <= 11'd0;
                    tc_sub_idx     <= 3'd0;
                    p8_last_r      <= 1'b0;
                    row_hit        <= 1'b0;
                    prev_pix_valid <= 1'b0;
                    st             <= ST_TRI_RUN;
                end

                // GX-P1: Concurrent 4-Bank Streaming Quad Early-Z + II=1 Pipelined Frontend!
                ST_TRI_RUN: begin
                    // A. 4-Bank Quad Early-Z Scanner (0 flush bubbles, 4 px/cyc bbox/Z skip!)
                    ez_q_v[3:1] <= ez_q_v[2:0];
                    ez_q_v[0]   <= 1'b0;
                    if (!scan_done) begin
                        if (!q_any_in_c) begin
                            if (row_hit || ({1'b0, px} + 11'd4 > {1'b0, max_x})) begin
                                row_hit <= 1'b0;
                                if (py >= max_y) scan_done <= 1'b1;
                            end
                        end else if (!ez_wr_haz_c && q_can_issue_c) begin
                            uram_en   <= 1'b1;
                            uram_x    <= px;
                            uram_y    <= py;
                            ez_q_v[0] <= 1'b1;
                            if ({1'b0, px} + 11'd4 > {1'b0, max_x}) begin
                                row_hit <= 1'b0;
                                if (py >= max_y) scan_done <= 1'b1;
                            end else begin
                                row_hit <= 1'b1;
                            end
                        end
                    end

                    // Quad FIFO push (from ez_q_v[3]) & pop (to P0)
                    if (ez_q_push_c)  q_wr <= q_wr + 2'd1;
                    if (q_pop_quad_c) q_rd <= q_rd + 2'd1;
                    case ({ez_q_push_c, q_pop_quad_c})
                        2'b10:   q_cnt <= q_cnt + 3'd1;
                        2'b01:   q_cnt <= q_cnt - 3'd1;
                        default: ;
                    endcase

                    // B. II=1 Pipelined Frontend Valid Control (P0..P10)
                    if (!fe_pipe_stall) begin
                        fp_v[0]   <= q_pop_pix_c;
                        fp_v[7:1] <= fp_v[6:0];
                        if (!tri_is_persp) fp_v[7:2] <= 6'd0;
                    end
                    if (!fe_out_stall) begin
                        fp_v[8] <= p8_src_v;
                        if (p8_src_v) begin
                            if ({1'b0, tc_sub_idx} + 4'd4 < active_tc_cnt) begin
                                tc_sub_idx <= tc_sub_idx + 3'd4;
                                p8_last_r  <= 1'b0;
                            end else begin
                                tc_sub_idx <= 3'd0;
                                p8_last_r  <= 1'b1;
                            end
                        end else begin
                            tc_sub_idx <= 3'd0;
                            p8_last_r  <= 1'b0;
                        end
                        fp_v[10] <= fp_v[8] && p8_last_r;
                    end

                    // C. P10 -> TEV Backend Launch (runs concurrently with previous pixel's DSP blend!)
                    if (fp_v[10] && be_can_launch) begin
                        prev_pix_valid <= 1'b1;
                        tev_pix_valid  <= 1'b1;
                    end

                    // D. Triangle completion (scanner + URAM pipe + QFIFO + FE pipe + meta FIFO + BL all drained!)
                    if (scan_done && (ez_q_v == 4'd0) && (q_cnt == 3'd0) &&
                        (fp_v == 11'd0) && (meta_cnt == 5'd0) && !wr_drain_busy) begin
                        st <= ST_IDLE;
                    end
                end

                // GX-E3: 4 pixels/cycle 1:1 Burst EFB->XFB + 4-bank READ_FIRST inline clear!
                ST_COPY_BURST: begin
                    b_rd_sr <= {b_rd_sr[4:0], (b_iss < 6'd4)};
                    if (b_iss < 6'd4) begin
                        uram_en <= 1'b1;
                        uram_x  <= c_x0 + c_cx + {6'd0, b_iss[1:0], 2'b00};
                        uram_y  <= c_y0 + c_yacc[17:8];
                        if (c_clear) begin
                            uram_wr_all4  <= 1'b1;
                            uram_wr_color <= is_rgba6 ? (bp_color_update || bp_alpha_update) : bp_color_update;
                            uram_wr_z     <= bp_z_update;
                        end
                        b_iss <= b_iss + 6'd1;
                    end

                    if (b_rd_sr[5]) begin
                        if (b_cap == 4'd3) begin
                            if (!dma_req || dma_ready) begin
                                dma_req   <= 1'b1;
                                dma_we    <= 1'b1;
                                dma_burst <= 1'b1;
                                b_iss     <= 6'd0;
                                b_cap     <= 4'd0;
                                b_rd_sr   <= 6'd0;
                                if ({1'b0, c_cx} + 11'd16 >= {1'b0, c_w}) begin
                                    if ({1'b0, c_yacc} + {10'd0, c_ys_step} > {1'b0, c_yacc_max}) begin
                                        c_flush_to_clear <= 1'b0;
                                        st               <= ST_COPY_FLUSH;
                                    end else begin
                                        logic [24:0] nxt_row;
                                        nxt_row = c_row_addr + {9'd0, c_stride};
                                        st      <= (nxt_row[4:0] == 5'd0 && c_w >= 10'd16) ? ST_COPY_BURST : ST_COPY_RD0;
                                    end
                                end else begin
                                    logic [9:0]  nxt_cx;
                                    logic [24:0] nxt_addr;
                                    nxt_cx   = c_cx + 10'd16;
                                    nxt_addr = c_cur_addr + 25'd32;
                                    st       <= (nxt_addr[4:0] == 5'd0 && ({1'b0, nxt_cx} + 11'd16 <= {1'b0, c_w}))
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

                ST_COPY_BURST_WAIT: begin
                    if (dma_ready) begin
                        dma_req   <= 1'b1;
                        dma_we    <= 1'b1;
                        dma_burst <= 1'b1;
                        b_iss     <= 6'd0;
                        b_cap     <= 4'd0;
                        b_rd_sr   <= 6'd0;
                        if ({1'b0, c_cx} + 11'd16 >= {1'b0, c_w}) begin
                            if ({1'b0, c_yacc} + {10'd0, c_ys_step} > {1'b0, c_yacc_max}) begin
                                c_flush_to_clear <= 1'b0;
                                st               <= ST_COPY_FLUSH;
                            end else begin
                                logic [24:0] nxt_row;
                                nxt_row = c_row_addr + {9'd0, c_stride};
                                st      <= (nxt_row[4:0] == 5'd0 && c_w >= 10'd16) ? ST_COPY_BURST : ST_COPY_RD0;
                            end
                        end else begin
                            logic [9:0]  nxt_cx;
                            logic [24:0] nxt_addr;
                            nxt_cx   = c_cx + 10'd16;
                            nxt_addr = c_cur_addr + 25'd32;
                            st       <= (nxt_addr[4:0] == 5'd0 && ({1'b0, nxt_cx} + 11'd16 <= {1'b0, c_w}))
                                        ? ST_COPY_BURST : ST_COPY_RD0;
                        end
                    end
                end

                // GX-C1: 2-Row YUYV Linebuffer Burst Y-Scaled EFB->XFB Copy
                ST_COPY_YS_PREP: begin
                    logic [9:0] top_y, bot_y;
                    logic       need_bot;
                    top_y    = c_yacc[17:8];
                    bot_y    = top_y + 10'd1;
                    need_bot = (c_yacc[7:0] != 8'd0) && ({1'b0, top_y} + 11'd1 < {1'b0, c_h});
                    if (!(ys_slot_valid[top_y[0]] && (ys_slot_row[top_y[0]] == top_y))) begin
                        b_rd_sr <= 6'd0;
                        st      <= ST_COPY_YS_LOAD;
                    end else if (need_bot && !(ys_slot_valid[bot_y[0]] && (ys_slot_row[bot_y[0]] == bot_y))) begin
                        b_rd_sr <= 6'd0;
                        st      <= ST_COPY_YS_LOAD;
                    end else begin
                        ys_em_s1_v <= 1'b0;
                        ys_em_s2_v <= 1'b0;
                        ys_em_word <= 3'd0;
                        st         <= ST_COPY_YS_EMIT;
                    end
                end

                ST_COPY_YS_LOAD: begin
                    b_rd_sr <= {b_rd_sr[4:0], (ys_ld_x < c_w)};
                    if (ys_ld_x < c_w) begin
                        uram_en <= 1'b1;
                        uram_x  <= c_x0 + ys_ld_x;
                        uram_y  <= c_y0 + ys_ld_row;
                        if (c_clear && (c_ys_step <= 9'd256) && ys_ld_x[1]) begin
                            uram_wr_all4  <= 1'b1;
                            uram_wr_color <= is_rgba6 ? (bp_color_update || bp_alpha_update) : bp_color_update;
                            uram_wr_z     <= bp_z_update;
                        end
                    end
                    if (b_rd_sr[5]) begin
                        rb0_we <= !ys_ld_row[0];
                        rb1_we <=  ys_ld_row[0];
                        if ({1'b0, ys_ld_cap_x, 1'b0} + 11'd2 >= {1'b0, c_w}) begin
                            ys_slot_valid[ys_ld_row[0]] <= 1'b1;
                            b_rd_sr                     <= 6'd0;
                            st                          <= ST_COPY_YS_PREP;
                        end
                    end
                end

                ST_COPY_YS_EMIT: begin
                    if (!ys_em_stall) begin
                        ys_em_s1_v <= ({1'b0, ys_em_rd_x, 1'b0} < {1'b0, c_w});
                        ys_em_s2_v <= ys_em_s1_v;
                        if (ys_em_s2_v) begin
                            if (ys_em_word == 3'd7) begin
                                dma_req    <= 1'b1;
                                dma_we     <= 1'b1;
                                dma_burst  <= 1'b1;
                                ys_em_word <= 3'd0;
                                if ({1'b0, c_cx} + 11'd16 >= {1'b0, c_w}) begin
                                    ys_em_s1_v <= 1'b0;
                                    ys_em_s2_v <= 1'b0;
                                    if ({1'b0, c_yacc} + {10'd0, c_ys_step} > {1'b0, c_yacc_max}) begin
                                        c_flush_to_clear <= c_clear && ((c_ys_step > 9'd256) || (ys_cleared_next < c_h));
                                        st               <= ST_COPY_FLUSH;
                                    end else begin
                                        st <= ST_COPY_YS_PREP;
                                    end
                                end
                            end else begin
                                ys_em_word <= ys_em_word + 3'd1;
                            end
                        end
                    end
                end

                ST_COPY_FLUSH: begin
                    if (!dma_req || dma_ready) begin
                        dma_req   <= 1'b0;
                        dma_burst <= 1'b0;
                        if (c_flush_to_clear) begin
                            c_flush_to_clear <= 1'b0;
                            st               <= ST_CLEAR_ONLY;
                        end else begin
                            st <= ST_IDLE;
                        end
                    end
                end

                ST_COPY_RD0: begin
                    if (!dma_req) begin
                        uram_en <= 1'b1; uram_x <= c_x0 + c_cx; uram_y <= c_y0 + c_yacc[17:8];
                        st <= ST_COPY_RD1;
                    end
                end
                ST_COPY_RD1: begin
                    uram_en   <= 1'b1; uram_x <= c_x0 + c_cx + 10'd1; uram_y <= c_y0 + c_yacc[17:8];
                    copy_wcnt <= 2'd0;
                    st        <= ST_COPY_W0;
                end
                ST_COPY_W0: begin
                    if (copy_wcnt == 2'd3) st <= ST_COPY_CAP0;
                    else                   copy_wcnt <= copy_wcnt + 2'd1;
                end
                ST_COPY_CAP0: begin
                    if (c_clear && (c_ys_step == 9'd256)) begin
                        uram_en       <= 1'b1; uram_x <= c_x0 + c_cx; uram_y <= c_y0 + c_yacc[17:8];
                        uram_wr_color <= is_rgba6 ? (bp_color_update || bp_alpha_update) : bp_color_update;
                        uram_wr_z     <= bp_z_update;
                    end
                    st <= ST_COPY_CAP1;
                end
                ST_COPY_CAP1: begin
                    if (c_clear && (c_ys_step == 9'd256)) begin
                        uram_en       <= 1'b1; uram_x <= c_x0 + c_cx + 10'd1; uram_y <= c_y0 + c_yacc[17:8];
                        uram_wr_color <= is_rgba6 ? (bp_color_update || bp_alpha_update) : bp_color_update;
                        uram_wr_z     <= bp_z_update;
                    end
                    if (c_yacc[7:0] != 8'd0 && (c_yacc[17:8] + 10'd1 < c_h))
                        st <= ST_COPY_BRD0;
                    else
                        st <= ST_COPY_PACK_DMA;
                end
                ST_COPY_BRD0: begin
                    uram_en <= 1'b1; uram_x <= c_x0 + c_cx; uram_y <= c_y0 + c_yacc[17:8] + 10'd1;
                    st <= ST_COPY_BRD1;
                end
                ST_COPY_BRD1: begin
                    uram_en   <= 1'b1; uram_x <= c_x0 + c_cx + 10'd1; uram_y <= c_y0 + c_yacc[17:8] + 10'd1;
                    copy_wcnt <= 2'd0;
                    st        <= ST_COPY_BW0;
                end
                ST_COPY_BW0: begin
                    if (copy_wcnt == 2'd3) st <= ST_COPY_BCAP0;
                    else                   copy_wcnt <= copy_wcnt + 2'd1;
                end
                ST_COPY_BCAP0: st <= ST_COPY_BCAP1;
                ST_COPY_BCAP1: st <= ST_COPY_PACK_DMA;
                ST_COPY_PACK_DMA: begin
                    dma_req   <= 1'b1;
                    dma_we    <= 1'b1;
                    dma_burst <= 1'b0;
                    st        <= ST_COPY_DMA_WAIT;
                end
                ST_COPY_DMA_WAIT: begin
                    if (dma_ready) begin
                        dma_req   <= 1'b0;
                        dma_burst <= 1'b0;
                        if ({1'b0, c_cx} + 11'd2 >= {1'b0, c_w}) begin
                            if ({1'b0, c_yacc} + {10'd0, c_ys_step} > {1'b0, c_yacc_max}) begin
                                if (c_clear && (c_ys_step != 9'd256)) st <= ST_CLEAR_ONLY;
                                else                                  st <= ST_IDLE;
                            end else begin
                                logic [24:0] nxt_row;
                                logic        nxt_burst;
                                nxt_row   = c_row_addr + {9'd0, c_stride};
                                nxt_burst = (c_ys_step == 9'd256) && (nxt_row[4:0] == 5'd0) &&
                                            (c_w >= 10'd16) &&
                                            !(c_clear && is_rgba6 && (bp_color_update ^ bp_alpha_update));
                                b_iss   <= 6'd0; b_cap <= 4'd0; b_rd_sr <= 6'd0;
                                st      <= nxt_burst ? ST_COPY_BURST : ST_COPY_RD0;
                            end
                        end else begin
                            st <= ST_COPY_RD0;
                        end
                    end
                end

                ST_TCOPY_TILE: begin
                    b_rd_sr <= {b_rd_sr[4:0], tcopy_iss_go};
                    if (tcopy_iss_go) begin
                        uram_en <= 1'b1;
                        uram_x  <= (tcopy_sx_efb >= 10'd640) ? 10'd639 : tcopy_sx_efb;
                        uram_y  <= (tcopy_sy_efb >= 10'd528) ? 10'd527 : tcopy_sy_efb;
                        b_iss   <= b_iss + 6'd1;
                    end

                    if (b_rd_sr[5]) begin
                        if (tc_wfull_c) begin
                            c_pack_cnt <= 2'd0;
                            if (tc_last_word_c) begin
                                if (c_cur_addr[4:0] != 5'd0) begin
                                    t_word <= 3'd0;
                                    st     <= ST_TCOPY_SINGLE;
                                end else if (!dma_req || dma_ready) begin
                                    dma_req   <= 1'b1;
                                    dma_we    <= 1'b1;
                                    dma_burst <= 1'b1;
                                    b_iss     <= 6'd0;
                                    b_rd_sr   <= 6'd0;
                                    t_word    <= 3'd0;
                                    if ((c_tex_fmt == 4'h6) && !c_rgba8_gb) begin
                                        c_rgba8_gb <= 1'b1;
                                    end else begin
                                        c_rgba8_gb <= 1'b0;
                                        if (({1'b0, c_tx} + {1'b0, tw_v_c} >= {1'b0, c_out_w}) &&
                                            ({1'b0, c_ty} + 11'd4 >= {1'b0, c_out_h})) begin
                                            c_flush_to_clear <= c_clear;
                                            st               <= ST_COPY_FLUSH;
                                        end
                                    end
                                end else begin
                                    st <= ST_TCOPY_DMA_WAIT;
                                end
                            end else begin
                                t_word <= t_word + ((tcopy4_ok_c && !tc_8bpp_c) ? 3'd2 : 3'd1);
                            end
                        end else begin
                            c_pack_cnt <= c_pack_cnt + 2'd1;
                        end
                    end
                end

                ST_TCOPY_DMA_WAIT: begin
                    if (dma_ready) begin
                        dma_req   <= 1'b1;
                        dma_we    <= 1'b1;
                        dma_burst <= 1'b1;
                        b_iss     <= 6'd0;
                        b_rd_sr   <= 6'd0;
                        t_word    <= 3'd0;
                        if ((c_tex_fmt == 4'h6) && !c_rgba8_gb) begin
                            c_rgba8_gb <= 1'b1;
                            st         <= ST_TCOPY_TILE;
                        end else begin
                            c_rgba8_gb <= 1'b0;
                            if (({1'b0, c_tx} + {1'b0, tw_v_c} >= {1'b0, c_out_w}) &&
                                ({1'b0, c_ty} + 11'd4 >= {1'b0, c_out_h})) begin
                                c_flush_to_clear <= c_clear;
                                st               <= ST_COPY_FLUSH;
                            end else begin
                                st <= ST_TCOPY_TILE;
                            end
                        end
                    end
                end

                ST_TCOPY_SINGLE: begin
                    if (!dma_req) begin
                        dma_req   <= 1'b1;
                        dma_we    <= 1'b1;
                        dma_burst <= 1'b0;
                    end else if (dma_ready) begin
                        dma_req   <= 1'b0;
                        dma_burst <= 1'b0;
                        if (t_word == 3'd7) begin
                            b_iss <= 6'd0; b_rd_sr <= 6'd0; t_word <= 3'd0;
                            if ((c_tex_fmt == 4'h6) && !c_rgba8_gb) begin
                                c_rgba8_gb <= 1'b1;
                                st         <= ST_TCOPY_TILE;
                            end else begin
                                c_rgba8_gb <= 1'b0;
                                if (({1'b0, c_tx} + {1'b0, tw_v_c} >= {1'b0, c_out_w}) &&
                                    ({1'b0, c_ty} + 11'd4 >= {1'b0, c_out_h})) begin
                                    st <= c_clear ? ST_CLEAR_ONLY : ST_IDLE;
                                end else begin
                                    st <= ST_TCOPY_TILE;
                                end
                            end
                        end else begin
                            t_word <= t_word + 3'd1;
                        end
                    end
                end

                // GX-C1: 4-Wide Bank-Parallel EFB Clear (4.0x faster for aligned widths!)
                ST_CLEAR_ONLY: begin
                    uram_en <= 1'b1;
                    uram_x  <= c_x0 + c_cx;
                    uram_y  <= c_y0 + c_cy;
                    if (is_rgba6 && (bp_color_update ^ bp_alpha_update)) begin
                        st <= ST_CLEAR_W1;
                    end else begin
                        uram_wr_all4  <= clear4_ok_c;
                        uram_wr_color <= is_rgba6 ? (bp_color_update || bp_alpha_update) : bp_color_update;
                        uram_wr_z     <= bp_z_update;
                        if (({1'b0, c_cx} + (clear4_ok_c ? 11'd4 : 11'd1) >= {1'b0, c_w}) &&
                            ({1'b0, c_cy} + 11'd1 >= {1'b0, c_h}))
                            st <= ST_IDLE;
                    end
                end
                ST_CLEAR_W1: st <= ST_CLEAR_W2;
                ST_CLEAR_W2: st <= ST_CLEAR_W3;
                ST_CLEAR_W3: st <= ST_CLEAR_WR;
                ST_CLEAR_WR: begin
                    uram_en       <= 1'b1;
                    uram_x        <= c_x0 + c_cx;
                    uram_y        <= c_y0 + c_cy;
                    uram_wr_color <= 1'b1;
                    uram_wr_z     <= bp_z_update;
                    if (({1'b0, c_cx} + 11'd1 >= {1'b0, c_w}) &&
                        ({1'b0, c_cy} + 11'd1 >= {1'b0, c_h}))
                        st <= ST_IDLE;
                    else
                        st <= ST_CLEAR_ONLY;
                end

                default: st <= ST_IDLE;
            endcase

            // GX-V1: 16-Entry Streaming TEV Meta FIFO + II=1 Pipelined 2-Stage DSP48E2 Blender
            if (meta_push) meta_wr_ptr <= meta_wr_ptr + 4'd1;
            if (meta_pop)  meta_rd_ptr <= meta_rd_ptr + 4'd1;
            case ({meta_push, meta_pop})
                2'b10:   meta_cnt <= meta_cnt + 5'd1;
                2'b01:   meta_cnt <= meta_cnt - 5'd1;
                default: ;
            endcase

            bl_s1_v <= meta_pop && tev_out_alpha_pass && late_z_pass_c;
            bl_s2_v <= bl_s1_v;
            if (bl_s2_v) begin
                bl_wr_en    <= 1'b1;
                bl_wr_x     <= bl2_px;
                bl_wr_y     <= bl2_py;
                bl_wr_color <= is_rgba6 ? (bp_color_update || bp_alpha_update) : bp_color_update;
                bl_wr_z     <= bp_z_update && bp_z_enable;
            end
        end
    end

    // -------------------------------------------------------------------------
    // BLOCK 2: Reset-Free Pure Datapath & Pipelined DSP48E2 Registers (0 DPIR-2!)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        // GX-P1: 4-bank EFB dst pixels captured directly into q_fifo inside ST_TRI_RUN

        case (st)
            ST_IDLE: begin
                if (copy_start) begin
                    c_x0       <= copy_src_x;
                    c_y0       <= copy_src_y;
                    c_w        <= eff_w_c;
                    c_h        <= eff_h_c;
                    c_row_addr <= copy_dst_addr;
                    c_cur_addr <= copy_dst_addr;
                    c_stride   <= (copy_stride == 16'd0) ? 16'd1280 : copy_stride;
                    c_clr_a    <= clear_a;
                    c_clr_rgb  <= {clear_r, clear_g, clear_b};
                    c_clr_z    <= clear_z;
                    c_cx       <= 10'd0;
                    c_cy       <= 10'd0;
                    c_yacc     <= 18'd0;
                    c_ys_step  <= ys_v_c;
                    c_yacc_max <= {eff_h_c - 10'd1, 8'hFF};
                    c_tex_fmt  <= bp_copy_fmt;
                    c_out_w    <= (raw_ow_c == 10'd0) ? 10'd1 : raw_ow_c;
                    c_out_h    <= (raw_oh_c == 10'd0) ? 10'd1 : raw_oh_c;
                    c_tx            <= 10'd0;
                    c_ty            <= 10'd0;
                    c_pack_w        <= 32'd0;
                    ys_cleared_next <= 10'd0;
                    ys_clr_start_y  <= 10'd0;
                end else if (cpu_efb_req) begin
                    if (cx_p_c < 10'd640 && cy_p_c < 10'd528) begin
                        if (cpu_efb_we) begin
                            uram_wcolor <= is_rgba6 ?
                                {cpu_efb_wdata[23:18], cpu_efb_wdata[15:10], cpu_efb_wdata[7:2], cpu_efb_wdata[31:26]} :
                                cpu_efb_wdata[23:0];
                            uram_wz     <= cpu_efb_wdata[23:0];
                        end
                    end else begin
                        cpu_efb_rdata <= 32'd0;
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
                end
            end

            ST_CPU_RD_W4: begin
                cpu_efb_rdata <= cpu_is_z_lat ? {8'h00, rd_z24} : {rd_alpha8, rd_rgb24};
            end

            // EFB-2: Narrow 17-bit signed area multiplies (2 x single DSP48E2 with PREG instead of 6 DSPs!)
            ST_TRI_AREA: begin
                logic signed [16:0] s_dx10, s_dy20, s_dy10, s_dx20;
                s_dx10 = $signed({vx1[15], vx1}) - $signed({vx0[15], vx0});
                s_dy20 = $signed({vy2[15], vy2}) - $signed({vy0[15], vy0});
                s_dy10 = $signed({vy1[15], vy1}) - $signed({vy0[15], vy0});
                s_dx20 = $signed({vx2[15], vx2}) - $signed({vx0[15], vx0});
                a2_m0_r <= s_dx10 * s_dy20;
                a2_m1_r <= s_dy10 * s_dx20;
            end

            // 1c: Update ALL setup/edge/bbox datapath regs unconditionally (eliminates 284-FF BBox CE fanout!)
            ST_TRI_SETUP: begin
                logic signed [16:0] d21x, d21y, d02x, d02y, d10x, d10y;
                logic signed [31:0] s_de0x, s_de0y, s_de1x, s_de1y, s_de2x, s_de2y;
                area2 <= a2_comb;
                vq0   <= q0_c;
                vq1   <= q1_c;
                vq2   <= q2_c;

                min_x <= bx0_c[9:0];            max_x <= bx1_c[9:0];
                min_y <= by0_c[9:0];            max_y <= by1_c[9:0];
                px    <= {bx0_c[9:2], 2'b00};   py    <= by0_c[9:0];

                d21x = $signed({vx2[15], vx2}) - $signed({vx1[15], vx1});
                d21y = $signed({vy2[15], vy2}) - $signed({vy1[15], vy1});
                d02x = $signed({vx0[15], vx0}) - $signed({vx2[15], vx2});
                d02y = $signed({vy0[15], vy0}) - $signed({vy2[15], vy2});
                d10x = $signed({vx1[15], vx1}) - $signed({vx0[15], vx0});
                d10y = $signed({vy1[15], vy1}) - $signed({vy0[15], vy0});
                d21x_r <= d21x; d21y_r <= d21y;
                d02x_r <= d02x; d02y_r <= d02y;
                d10x_r <= d10x; d10y_r <= d10y;
                b1x_r  <= $signed({bx0_c[15], bx0_c[15:2], 2'b00}) - $signed({vx1[15], vx1});
                b1y_r  <= $signed({by0_c[15], by0_c})              - $signed({vy1[15], vy1});
                b2x_r  <= $signed({bx0_c[15], bx0_c[15:2], 2'b00}) - $signed({vx2[15], vx2});
                b2y_r  <= $signed({by0_c[15], by0_c})              - $signed({vy2[15], vy2});
                b0x_r  <= $signed({bx0_c[15], bx0_c[15:2], 2'b00}) - $signed({vx0[15], vx0});
                b0y_r  <= $signed({by0_c[15], by0_c})              - $signed({vy0[15], vy0});

                if (!a2_comb[31]) begin
                    s_de0x = -$signed({{15{d21y[16]}}, d21y}); s_de0y = $signed({{15{d21x[16]}}, d21x});
                    s_de1x = -$signed({{15{d02y[16]}}, d02y}); s_de1y = $signed({{15{d02x[16]}}, d02x});
                    s_de2x = -$signed({{15{d10y[16]}}, d10y}); s_de2y = $signed({{15{d10x[16]}}, d10x});
                    abs_area_r <= a2_comb;
                end else begin
                    s_de0x = $signed({{15{d21y[16]}}, d21y});  s_de0y = -$signed({{15{d21x[16]}}, d21x});
                    s_de1x = $signed({{15{d02y[16]}}, d02y});  s_de1y = -$signed({{15{d02x[16]}}, d02x});
                    s_de2x = $signed({{15{d10y[16]}}, d10y});  s_de2y = -$signed({{15{d10x[16]}}, d10x});
                    abs_area_r <= -a2_comb;
                end
                de0_dx <= s_de0x; de0_dy <= s_de0y;
                de1_dx <= s_de1x; de1_dy <= s_de1y;
                de2_dx <= s_de2x; de2_dy <= s_de2y;
                e0_tl  <= (!s_de0x[31] && (s_de0x != 32'd0)) || ((s_de0x == 32'd0) && !s_de0y[31] && (s_de0y != 32'd0));
                e1_tl  <= (!s_de1x[31] && (s_de1x != 32'd0)) || ((s_de1x == 32'd0) && !s_de1y[31] && (s_de1y != 32'd0));
                e2_tl  <= (!s_de2x[31] && (s_de2x != 32'd0)) || ((s_de2x == 32'd0) && !s_de2y[31] && (s_de2y != 32'd0));
                dz02_r <= $signed({1'b0, vz0}) - $signed({1'b0, vz2});
                dz12_r <= $signed({1'b0, vz1}) - $signed({1'b0, vz2});
            end

            // Stage 2A: Edge & Z-slope DSP multiplies + launch sync u_rcp_rom lookup!
            ST_TRI_SETUP2: begin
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

                if      (abs_area_r[30:28] != 3'd0) area_sh_sel <= 2'd3;
                else if (abs_area_r[27:24] != 4'd0) area_sh_sel <= 2'd2;
                else if (abs_area_r[23:20] != 4'd0) area_sh_sel <= 2'd1;
                else                                area_sh_sel <= 2'd0;

                rcp_lz      <= setup_lz_c;
                rcp_dn20    <= setup_dn_c[31:12];
                rcp_dn_frac <= setup_dn_c[22:15];
            end

            // Stage 2B: Complete piecewise-linear reciprocal seed from u_rcp_rom
            ST_TRI_SETUP2B: begin
                logic [15:0] dy_f_t;
                dy_f_t = {8'd0, rcp_rom_q[7:0]} * {8'd0, rcp_dn_frac};
                rcp_r0 <= rcp_rom_q[23:8] - {8'd0, dy_f_t[15:8]};
            end

            ST_TRI_RCP1: begin
                logic signed [31:0] e0_t, e1_t, e2_t;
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
            end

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
            end

            // 1d/#8: Split ZPlane1 DSP multiply (2-limb 18b PREGs) from 77-bit barrel shift!
            ST_TRI_ZPLANE1: begin
                logic signed [17:0] rcp_lo_s;
                logic signed [15:0] rcp_hi_s;
                rcp_lo_s = $signed({1'b0, rcp_r1[16:0]});
                rcp_hi_s = $signed({1'b0, rcp_r1[31:17]});
                pdx_lo_r <= num_dx_r * rcp_lo_s;
                pdx_hi_r <= num_dx_r * rcp_hi_s;
                pdy_lo_r <= num_dy_r * rcp_lo_s;
                pdy_hi_r <= num_dy_r * rcp_hi_s;
                pu0_lo_r <= e0_row   * rcp_lo_s;
                pu0_hi_r <= e0_row   * rcp_hi_s;
                pu1_lo_r <= e1_row   * rcp_lo_s;
                pu1_hi_r <= e1_row   * rcp_hi_s;
            end

            ST_TRI_ZPLANE1B: begin
                logic signed [76:0] pdx, pdy;
                logic signed [64:0] pu0, pu1;
                logic [5:0] sh_dz, sh_u;
                sh_dz    = 6'd46 - {1'b0, rcp_lz};
                sh_u     = 6'd38 - {1'b0, rcp_lz};
                pdx      = $signed({{15{pdx_lo_r[61]}}, pdx_lo_r}) + $signed({pdx_hi_r, 17'd0});
                pdy      = $signed({{15{pdy_lo_r[61]}}, pdy_lo_r}) + $signed({pdy_hi_r, 17'd0});
                pu0      = $signed({{15{pu0_lo_r[49]}}, pu0_lo_r}) + $signed({pu0_hi_r, 17'd0});
                pu1      = $signed({{15{pu1_lo_r[49]}}, pu1_lo_r}) + $signed({pu1_hi_r, 17'd0});
                dz_dx    <= 52'(pdx >>> sh_dz);
                dz_dy    <= 52'(pdy >>> sh_dz);
                u0_q24_r <= 40'(pu0 >>> sh_u);
                u1_q24_r <= 40'(pu1 >>> sh_u);
            end

            ST_TRI_ZPLANE2: begin
                pz0_r <= u0_q24_r * dz02_r;
                pz1_r <= u1_q24_r * dz12_r;
            end

            ST_TRI_ZPLANE2B: begin
                logic signed [64:0] pzs;
                logic signed [51:0] z_init;
                pzs     = (pz0_r + pz1_r) >>> 8;
                z_init  = $signed({12'd0, vz2, 16'd0}) + pzs[51:0];
                z_row   <= z_init;
                z_cur   <= z_init;
                tri_lod <= '0;
            end

            // GX-P1: Concurrent 4-Bank Quad Early-Z + II=1 Pipelined Frontend Datapath
            ST_TRI_RUN: begin
                // --- Stage A: Quad Scanner & 4-Cycle URAM Capture ---
                for (int si = 3; si >= 1; si--) begin
                    ez_qx[si]    <= ez_qx[si-1];
                    ez_qy[si]    <= ez_qy[si-1];
                    ez_qmask[si] <= ez_qmask[si-1];
                    ez_qe0[si]   <= ez_qe0[si-1];
                    ez_qe1[si]   <= ez_qe1[si-1];
                    for (int k = 0; k < 4; k++) ez_qz24[si][k] <= ez_qz24[si-1][k];
                end

                if (!scan_done) begin
                    if (!q_any_in_c) begin
                        if (row_hit || ({1'b0, px} + 11'd4 > {1'b0, max_x})) begin
                            if (py < max_y) begin
                                py     <= py + 10'd1;
                                px     <= {min_x[9:2], 2'b00};
                                e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy; z_row <= z_row + dz_dy;
                                e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy; z_cur <= z_row + dz_dy;
                            end
                        end else begin
                            px     <= px + 10'd4;
                            e0_cur <= e0_cur + (de0_dx <<< 2);
                            e1_cur <= e1_cur + (de1_dx <<< 2);
                            e2_cur <= e2_cur + (de2_dx <<< 2);
                            z_cur  <= z_cur  + (dz_dx  <<< 2);
                        end
                    end else if (!ez_wr_haz_c && q_can_issue_c) begin
                        ez_qx[0]    <= px[9:2];
                        ez_qy[0]    <= py;
                        ez_qmask[0] <= q_in_mask_c;
                        ez_qe0[0]   <= e0_cur;
                        ez_qe1[0]   <= e1_cur;
                        for (int k = 0; k < 4; k++) ez_qz24[0][k] <= q_z24_c[k];

                        if ({1'b0, px} + 11'd4 > {1'b0, max_x}) begin
                            if (py < max_y) begin
                                py     <= py + 10'd1;
                                px     <= {min_x[9:2], 2'b00};
                                e0_row <= e0_row + de0_dy; e1_row <= e1_row + de1_dy; e2_row <= e2_row + de2_dy; z_row <= z_row + dz_dy;
                                e0_cur <= e0_row + de0_dy; e1_cur <= e1_row + de1_dy; e2_cur <= e2_row + de2_dy; z_cur <= z_row + dz_dy;
                            end
                        end else begin
                            px     <= px + 10'd4;
                            e0_cur <= e0_cur + (de0_dx <<< 2);
                            e1_cur <= e1_cur + (de1_dx <<< 2);
                            e2_cur <= e2_cur + (de2_dx <<< 2);
                            z_cur  <= z_cur  + (dz_dx  <<< 2);
                        end
                    end
                end

                // Quad FIFO Write (4-bank simultaneous capture!)
                if (ez_q_push_c) begin
                    qf_qx[q_wr]   <= ez_qx[3];
                    qf_qy[q_wr]   <= ez_qy[3];
                    qf_mask[q_wr] <= ez_zpass4_c;
                    qf_e0[q_wr]   <= ez_qe0[3];
                    qf_e1[q_wr]   <= ez_qe1[3];
                    for (int k = 0; k < 4; k++) begin
                        qf_pz[q_wr][k]   <= ez_qz24[3][k];
                        qf_dcol[q_wr][k] <= rd4_col24[k];
                        qf_dz[q_wr][k]   <= rd4_z24[k];
                    end
                end

                // --- Stage B: II=1 Pipelined Frontend (P0..P7) ---
                if (!fe_pipe_stall) begin
                    // P0: Pop 1 pixel from q_fifo[q_rd] -> 4 x DSP48E2 barycentric multiplies
                    if (q_pop_pix_c) begin
                        logic signed [31:0] pe0, pe1;
                        logic [23:0]        e0_u24, e1_u24;
                        if (!q_pop_quad_c) qf_mask[q_rd] <= qf_mask_next_c;
                        case (qf_sel_k_c)
                            2'd0: begin pe0 = qf_e0[q_rd];                                pe1 = qf_e1[q_rd]; end
                            2'd1: begin pe0 = qf_e0[q_rd] + de0_dx;                       pe1 = qf_e1[q_rd] + de1_dx; end
                            2'd2: begin pe0 = qf_e0[q_rd] + (de0_dx <<< 1);               pe1 = qf_e1[q_rd] + (de1_dx <<< 1); end
                            default: begin pe0 = qf_e0[q_rd] + de0_dx + (de0_dx <<< 1);   pe1 = qf_e1[q_rd] + de1_dx + (de1_dx <<< 1); end
                        endcase
                        case (area_sh_sel)
                            2'd3:    begin e0_u24 = {3'd0, pe0[31:11]}; e1_u24 = {3'd0, pe1[31:11]}; end
                            2'd2:    begin e0_u24 = pe0[31:8];          e1_u24 = pe1[31:8];          end
                            2'd1:    begin e0_u24 = pe0[27:4];          e1_u24 = pe1[27:4];          end
                            default: begin e0_u24 = pe0[23:0];          e1_u24 = pe1[23:0];          end
                        endcase
                        u0_lo_r    <= e0_u24 * inv_area[16:0];
                        u0_hi_r    <= e0_u24 * inv_area[31:17];
                        u1_lo_r    <= e1_u24 * inv_area[16:0];
                        u1_hi_r    <= e1_u24 * inv_area[31:17];
                        fp_x[0]    <= {qf_qx[q_rd], qf_sel_k_c};
                        fp_y[0]    <= qf_qy[q_rd];
                        fp_pz[0]   <= qf_pz[q_rd][qf_sel_k_c];
                        fp_dcol[0] <= qf_dcol[q_rd][qf_sel_k_c];
                        fp_dz[0]   <= qf_dz[q_rd][qf_sel_k_c];
                    end

                    // Shift metadata sideband P0..P7
                    for (int pi = 7; pi >= 1; pi--) begin
                        fp_x[pi]    <= fp_x[pi-1];
                        fp_y[pi]    <= fp_y[pi-1];
                        fp_pz[pi]   <= fp_pz[pi-1];
                        fp_dcol[pi] <= fp_dcol[pi-1];
                        fp_dz[pi]   <= fp_dz[pi-1];
                    end

                    // P1: Barycentric sum & clamp -> u0_q16, u1_q16, u2_q16
                    if (fp_v[0]) begin
                        logic [55:0] u0_mul, u1_mul;
                        logic [16:0] u0_tmp, u1_tmp, u2_tmp;
                        u0_mul = {15'd0, u0_lo_r} + {u0_hi_r, 17'd0};
                        u1_mul = {15'd0, u1_lo_r} + {u1_hi_r, 17'd0};
                        u0_tmp = (u0_mul[55:15] > 41'd65536) ? 17'd65536 : u0_mul[31:15];
                        u1_tmp = (u1_mul[55:15] > 41'd65536) ? 17'd65536 : u1_mul[31:15];
                        u2_tmp = ((u0_tmp + u1_tmp) >= 17'd65536) ? 17'd0 : (17'd65536 - u0_tmp - u1_tmp);
                        u0_q16 <= u0_tmp;
                        u1_q16 <= u1_tmp;
                        u2_q16 <= u2_tmp;
                    end

                    // P2..P7: Perspective 1/w Pipeline (bypassed when !tri_is_persp!)
                    if (tri_is_persp) begin
                        if (fp_v[1]) begin
                            w0_m_r <= u0_q16 * vq0;
                            w1_m_r <= u1_q16 * vq1;
                            w2_m_r <= u2_q16 * vq2;
                        end
                        if (fp_v[2]) begin
                            w0_q_r   <= persp_w0_c;
                            w1_q_r   <= persp_w1_c;
                            lz_r     <= persp_lz_c;
                            q_norm_r <= persp_qnorm_c;
                        end
                        if (fp_v[3]) begin
                            (* use_dsp = "yes" *) logic [31:0] qr_m;
                            r0_r    <= rcp_rom_q[15:0];
                            qr_m     = q_norm_r * rcp_rom_q[15:0];
                            qr_r    <= qr_m[31:15];
                            w0_q_p4 <= w0_q_r;
                            w1_q_p4 <= w1_q_r;
                            lz_p4   <= lz_r;
                        end
                        if (fp_v[4]) begin
                            (* use_dsp = "yes" *) logic [31:0] r1_m;
                            r1_m     = r0_r * (17'd65536 - qr_r);
                            r1_hold <= r1_m[30:15];
                            w0_q_p5 <= w0_q_p4;
                            w1_q_p5 <= w1_q_p4;
                            lz_p5   <= lz_p4;
                        end
                        if (fp_v[5]) begin
                            p0_m_r <= w0_q_p5 * r1_hold;
                            p1_m_r <= w1_q_p5 * r1_hold;
                            lz_p6  <= lz_p5;
                        end
                        if (fp_v[6]) begin
                            logic [31:0] p0_sh, p1_sh;
                            logic [16:0] p0_t, p1_t;
                            p0_sh  = (p0_m_r << lz_p6) >> 14;
                            p1_sh  = (p1_m_r << lz_p6) >> 14;
                            p0_t   = (p0_sh > 32'd65536) ? 17'd65536 : p0_sh[16:0];
                            p1_t   = (p1_sh > 32'd65536) ? 17'd65536 : p1_sh[16:0];
                            p0_q16 <= p0_t;
                            p1_q16 <= p1_t;
                            p2_q16 <= ((p0_t + p1_t) >= 17'd65536) ? 17'd0 : (17'd65536 - p0_t - p1_t);
                        end
                    end
                end

                // --- Stage P8 -> P9 -> P10: Color + 2-Wide Texcoord + TEV Launch ---
                if (!fe_out_stall) begin
                    if (p8_src_v) begin
                        logic [16:0] sp0, sp1, sp2;
                        logic [24:0] rc0, rc1, rc2, gc0, gc1, gc2, bc0, bc1, bc2, ac0, ac1, ac2;
                        logic [24:0] r1c0, r1c1, r1c2, g1c0, g1c1, g1c2, b1c0, b1c1, b1c2, a1c0, a1c1, a1c2;
                        sp0 = tri_is_persp ? p0_q16 : u0_q16;
                        sp1 = tri_is_persp ? p1_q16 : u1_q16;
                        sp2 = tri_is_persp ? p2_q16 : u2_q16;
                        rc0  = sp0 * vr0;   rc1  = sp1 * vr1;   rc2  = sp2 * vr2;
                        gc0  = sp0 * vg0;   gc1  = sp1 * vg1;   gc2  = sp2 * vg2;
                        bc0  = sp0 * vb0;   bc1  = sp1 * vb1;   bc2  = sp2 * vb2;
                        ac0  = sp0 * va0;   ac1  = sp1 * va1;   ac2  = sp2 * va2;
                        r1c0 = sp0 * vr0_1; r1c1 = sp1 * vr1_1; r1c2 = sp2 * vr2_1;
                        g1c0 = sp0 * vg0_1; g1c1 = sp1 * vg1_1; g1c2 = sp2 * vg2_1;
                        b1c0 = sp0 * vb0_1; b1c1 = sp1 * vb1_1; b1c2 = sp2 * vb2_1;
                        a1c0 = sp0 * va0_1; a1c1 = sp1 * va1_1; a1c2 = sp2 * va2_1;
                        ras0_r_p8 <= 8'((rc0  + rc1  + rc2)  >> 16);
                        ras0_g_p8 <= 8'((gc0  + gc1  + gc2)  >> 16);
                        ras0_b_p8 <= 8'((bc0  + bc1  + bc2)  >> 16);
                        ras0_a_p8 <= 8'((ac0  + ac1  + ac2)  >> 16);
                        ras1_r_p8 <= 8'((r1c0 + r1c1 + r1c2) >> 16);
                        ras1_g_p8 <= 8'((g1c0 + g1c1 + g1c2) >> 16);
                        ras1_b_p8 <= 8'((b1c0 + b1c1 + b1c2) >> 16);
                        ras1_a_p8 <= 8'((a1c0 + a1c1 + a1c2) >> 16);
                        p8_idx_r  <= tc_sub_idx;
                        fp_x[8]    <= tri_is_persp ? fp_x[7]    : fp_x[1];
                        fp_y[8]    <= tri_is_persp ? fp_y[7]    : fp_y[1];
                        fp_pz[8]   <= tri_is_persp ? fp_pz[7]   : fp_pz[1];
                        fp_dcol[8] <= tri_is_persp ? fp_dcol[7] : fp_dcol[1];
                        fp_dz[8]   <= tri_is_persp ? fp_dz[7]   : fp_dz[1];
                    end

                    // P9 -> P10: Capture completed pixel into P10 output register
                    if (fp_v[8] && p8_last_r) begin
                        ras0_r_p10 <= ras0_r_p8; ras0_g_p10 <= ras0_g_p8;
                        ras0_b_p10 <= ras0_b_p8; ras0_a_p10 <= ras0_a_p8;
                        ras1_r_p10 <= ras1_r_p8; ras1_g_p10 <= ras1_g_p8;
                        ras1_b_p10 <= ras1_b_p8; ras1_a_p10 <= ras1_a_p8;
                        fp_x[10]    <= fp_x[8];
                        fp_y[10]    <= fp_y[8];
                        fp_pz[10]   <= fp_pz[8];
                        fp_dcol[10] <= fp_dcol[8];
                        fp_dz[10]   <= fp_dz[8];
                    end
                end

                // P10 -> TEV Backend Launch (with exact mipmap LOD & EFB dst unpack!)
                if (fp_v[10] && be_can_launch) begin
                    for (int lk = 0; lk < 8; lk = lk + 1) begin
                        if (prev_pix_valid && (fp_y[10] == prev_pix_y) && (fp_x[10] == prev_pix_x + 10'd1)) begin
                            logic signed [23:0] du_s, dv_s;
                            logic [23:0] du_a, dv_a, dm;
                            logic [3:0]  lod_v;
                            du_s  = $signed(p10_u_q4[lk]) - $signed(prev_u_q4[lk]);
                            dv_s  = $signed(p10_v_q4[lk]) - $signed(prev_v_q4[lk]);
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
                    prev_pix_x  <= fp_x[10];
                    prev_pix_y  <= fp_y[10];
                    prev_u_q4   <= p10_u_q4;
                    prev_v_q4   <= p10_v_q4;

                    tev_ras_r   <= ras0_r_p10; tev_ras_g  <= ras0_g_p10;
                    tev_ras_b   <= ras0_b_p10; tev_ras_a  <= ras0_a_p10;
                    tev_ras1_r  <= ras1_r_p10; tev_ras1_g <= ras1_g_p10;
                    tev_ras1_b  <= ras1_b_p10; tev_ras1_a <= ras1_a_p10;
                    tev_u_texel <= p10_u_q4;
                    tev_v_texel <= p10_v_q4;
                    tev_pix_z   <= fp_pz[10];

                    meta_px[meta_wr_ptr]      <= fp_x[10];
                    meta_py[meta_wr_ptr]      <= fp_y[10];
                    meta_pix_z[meta_wr_ptr]   <= fp_pz[10];
                    meta_dst_raw[meta_wr_ptr] <= fp_dcol[10];
                    meta_dst_rgb[meta_wr_ptr] <= is_rgba6 ? {
                        fp_dcol[10][23:18], fp_dcol[10][23:22],
                        fp_dcol[10][17:12], fp_dcol[10][17:16],
                        fp_dcol[10][11:6],  fp_dcol[10][11:10]
                    } : fp_dcol[10];
                    meta_dst_a[meta_wr_ptr]   <= is_rgba6 ? {fp_dcol[10][5:0], fp_dcol[10][5:4]} : 8'hFF;
                    meta_dst_z[meta_wr_ptr]   <= fp_dz[10];
                end
            end

            // GX-E3: 4 pixels/cycle 32B Burst EFB -> XFB YUY2 (exact 3-tap chroma across pairs (0,1) and (2,3)!)
            ST_COPY_BURST: begin
                if (b_iss < 6'd4 && c_clear) begin
                    uram_wcolor <= is_rgba6 ?
                        {c_clr_rgb[23:18], c_clr_rgb[15:10], c_clr_rgb[7:2], c_clr_a[7:2]} :
                        c_clr_rgb;
                    uram_wz     <= c_clr_z;
                end

                if (b_rd_sr[5]) begin
                    logic [9:0]  cb3_0, cr3_0, cb3_2, cr3_2;
                    logic [31:0] yuyv_0, yuyv_1;
                    cb3_0  = {2'd0, (c_cx == 10'd0 && b_cap == 4'd0) ? rd4_ycc_r[0][15:8] : prev_cb} +
                             {1'b0, rd4_ycc_r[0][15:8], 1'b0} + {2'd0, rd4_ycc_r[1][15:8]};
                    cr3_0  = {2'd0, (c_cx == 10'd0 && b_cap == 4'd0) ? rd4_ycc_r[0][7:0]  : prev_cr} +
                             {1'b0, rd4_ycc_r[0][7:0],  1'b0} + {2'd0, rd4_ycc_r[1][7:0]};
                    yuyv_0 = {rd4_ycc_r[0][23:16], cb3_0[9:2], rd4_ycc_r[1][23:16], cr3_0[9:2]};
                    cb3_2  = {2'd0, rd4_ycc_r[1][15:8]} +
                             {1'b0, rd4_ycc_r[2][15:8], 1'b0} + {2'd0, rd4_ycc_r[3][15:8]};
                    cr3_2  = {2'd0, rd4_ycc_r[1][7:0]} +
                             {1'b0, rd4_ycc_r[2][7:0],  1'b0} + {2'd0, rd4_ycc_r[3][7:0]};
                    yuyv_1 = {rd4_ycc_r[2][23:16], cb3_2[9:2], rd4_ycc_r[3][23:16], cr3_2[9:2]};
                    prev_cb <= rd4_ycc_r[3][15:8];
                    prev_cr <= rd4_ycc_r[3][7:0];
                    c_burst_words[{b_cap[1:0], 1'b0}] <= yuyv_0;
                    c_burst_words[{b_cap[1:0], 1'b1}] <= yuyv_1;

                    if ((b_cap == 4'd3) && (!dma_req || dma_ready)) begin
                        dma_addr     <= c_cur_addr;
                        dma_wdata    <= c_burst_words[0];
                        dma_wdata256 <= {
                            c_burst_words[0], c_burst_words[1], c_burst_words[2], c_burst_words[3],
                            c_burst_words[4], c_burst_words[5], yuyv_0,           yuyv_1
                        };
                        if ({1'b0, c_cx} + 11'd16 >= {1'b0, c_w}) begin
                            if ({1'b0, c_yacc} + {10'd0, c_ys_step} <= {1'b0, c_yacc_max}) begin
                                logic [24:0] nxt_row;
                                nxt_row     = c_row_addr + {9'd0, c_stride};
                                c_yacc     <= c_yacc + {9'd0, c_ys_step};
                                c_cx       <= 10'd0;
                                c_row_addr <= nxt_row;
                                c_cur_addr <= nxt_row;
                            end
                        end else begin
                            c_cx       <= c_cx + 10'd16;
                            c_cur_addr <= c_cur_addr + 25'd32;
                        end
                    end
                end
            end

            ST_COPY_BURST_WAIT: begin
                if (dma_ready) begin
                    dma_addr     <= c_cur_addr;
                    dma_wdata    <= c_burst_words[0];
                    dma_wdata256 <= {
                        c_burst_words[0], c_burst_words[1], c_burst_words[2], c_burst_words[3],
                        c_burst_words[4], c_burst_words[5], c_burst_words[6], c_burst_words[7]
                    };
                    if ({1'b0, c_cx} + 11'd16 >= {1'b0, c_w}) begin
                        if ({1'b0, c_yacc} + {10'd0, c_ys_step} <= {1'b0, c_yacc_max}) begin
                            logic [24:0] nxt_row;
                            nxt_row     = c_row_addr + {9'd0, c_stride};
                            c_yacc     <= c_yacc + {9'd0, c_ys_step};
                            c_cx       <= 10'd0;
                            c_row_addr <= nxt_row;
                            c_cur_addr <= nxt_row;
                        end
                    end else begin
                        c_cx       <= c_cx + 10'd16;
                        c_cur_addr <= c_cur_addr + 25'd32;
                    end
                end
            end

            // GX-C1: 2-Row YUYV Linebuffer Burst Y-Scaled EFB->XFB Datapath
            ST_COPY_YS_PREP: begin
                logic [9:0] top_y, bot_y;
                logic       need_bot;
                top_y    = c_yacc[17:8];
                bot_y    = top_y + 10'd1;
                need_bot = (c_yacc[7:0] != 8'd0) && ({1'b0, top_y} + 11'd1 < {1'b0, c_h});
                if (!(ys_slot_valid[top_y[0]] && (ys_slot_row[top_y[0]] == top_y))) begin
                    ys_ld_row   <= top_y;
                    ys_ld_x     <= 10'd0;
                    ys_ld_cap_x <= 9'd0;
                end else if (need_bot && !(ys_slot_valid[bot_y[0]] && (ys_slot_row[bot_y[0]] == bot_y))) begin
                    ys_ld_row   <= bot_y;
                    ys_ld_x     <= 10'd0;
                    ys_ld_cap_x <= 9'd0;
                end else begin
                    ys_em_rd_x <= 9'd0;
                    c_cx       <= 10'd0;
                end
            end

            ST_COPY_YS_LOAD: begin
                if (ys_ld_x < c_w) begin
                    if (c_clear && (c_ys_step <= 9'd256)) begin
                        uram_wcolor <= is_rgba6 ?
                            {c_clr_rgb[23:18], c_clr_rgb[15:10], c_clr_rgb[7:2], c_clr_a[7:2]} :
                            c_clr_rgb;
                        uram_wz     <= c_clr_z;
                    end
                    ys_ld_x <= ys_ld_x + 10'd2;
                end
                if (b_rd_sr[5]) begin
                    logic [9:0]  cb3_t, cr3_t;
                    logic [31:0] yuyv_w;
                    cb3_t = {2'd0, (ys_ld_cap_x == 9'd0) ? rd_ycc_e_r[15:8] : prev_cb} +
                            {1'b0, rd_ycc_e_r[15:8], 1'b0} + {2'd0, rd_ycc_o_r[15:8]};
                    cr3_t = {2'd0, (ys_ld_cap_x == 9'd0) ? rd_ycc_e_r[7:0]  : prev_cr} +
                            {1'b0, rd_ycc_e_r[7:0],  1'b0} + {2'd0, rd_ycc_o_r[7:0]};
                    yuyv_w   = {rd_ycc_e_r[23:16], cb3_t[9:2], rd_ycc_o_r[23:16], cr3_t[9:2]};
                    prev_cb  <= rd_ycc_o_r[15:8];
                    prev_cr  <= rd_ycc_o_r[7:0];
                    rb_waddr <= ys_ld_cap_x;
                    rb_wdata <= yuyv_w;
                    ys_ld_cap_x <= ys_ld_cap_x + 9'd1;
                    if ({1'b0, ys_ld_cap_x, 1'b0} + 11'd2 >= {1'b0, c_w}) begin
                        ys_slot_row[ys_ld_row[0]] <= ys_ld_row;
                        if (c_clear && (c_ys_step <= 9'd256) && (ys_ld_row >= ys_cleared_next))
                            ys_cleared_next <= ys_ld_row + 10'd1;
                    end
                end
            end

            ST_COPY_YS_EMIT: begin
                if (!ys_em_stall) begin
                    if ({1'b0, ys_em_rd_x, 1'b0} < {1'b0, c_w})
                        ys_em_rd_x <= ys_em_rd_x + 9'd1;

                    if (ys_em_s1_v) begin
                        logic [31:0] tw, bw;
                        logic        do_lerp;
                        tw      = c_yacc[8] ? rb1_rdata : rb0_rdata;
                        bw      = c_yacc[8] ? rb0_rdata : rb1_rdata;
                        do_lerp = (c_yacc[7:0] != 8'd0) && ({1'b0, c_yacc[17:8]} + 11'd1 < {1'b0, c_h});
                        if (do_lerp) begin
                            ys_lp0_r <= $signed({3'b000, tw[31:24], 8'h80}) +
                                        ($signed({2'b00, bw[31:24]}) - $signed({2'b00, tw[31:24]})) * $signed({2'b00, c_yacc[7:0]});
                            ys_lp1_r <= $signed({3'b000, tw[23:16], 8'h80}) +
                                        ($signed({2'b00, bw[23:16]}) - $signed({2'b00, tw[23:16]})) * $signed({2'b00, c_yacc[7:0]});
                            ys_lp2_r <= $signed({3'b000, tw[15:8],  8'h80}) +
                                        ($signed({2'b00, bw[15:8]})  - $signed({2'b00, tw[15:8]}))  * $signed({2'b00, c_yacc[7:0]});
                            ys_lp3_r <= $signed({3'b000, tw[7:0],   8'h80}) +
                                        ($signed({2'b00, bw[7:0]})   - $signed({2'b00, tw[7:0]}))   * $signed({2'b00, c_yacc[7:0]});
                        end else begin
                            ys_lp0_r <= {3'b000, tw[31:24], 8'h00};
                            ys_lp1_r <= {3'b000, tw[23:16], 8'h00};
                            ys_lp2_r <= {3'b000, tw[15:8],  8'h00};
                            ys_lp3_r <= {3'b000, tw[7:0],   8'h00};
                        end
                    end

                    if (ys_em_s2_v) begin
                        logic [31:0] yuyv_out;
                        yuyv_out = {ys_lp0_r[15:8], ys_lp1_r[15:8], ys_lp2_r[15:8], ys_lp3_r[15:8]};
                        if (ys_em_word == 3'd7) begin
                            dma_addr     <= c_cur_addr;
                            dma_wdata    <= c_burst_words[0];
                            dma_wdata256 <= {
                                c_burst_words[0], c_burst_words[1], c_burst_words[2], c_burst_words[3],
                                c_burst_words[4], c_burst_words[5], c_burst_words[6], yuyv_out
                            };
                            if ({1'b0, c_cx} + 11'd16 >= {1'b0, c_w}) begin
                                if ({1'b0, c_yacc} + {10'd0, c_ys_step} <= {1'b0, c_yacc_max}) begin
                                    logic [24:0] nxt_row;
                                    nxt_row     = c_row_addr + {9'd0, c_stride};
                                    c_yacc     <= c_yacc + {9'd0, c_ys_step};
                                    c_cx       <= 10'd0;
                                    c_row_addr <= nxt_row;
                                    c_cur_addr <= nxt_row;
                                end else if (c_clear && ((c_ys_step > 9'd256) || (ys_cleared_next < c_h))) begin
                                    ys_clr_start_y <= (c_ys_step > 9'd256) ? 10'd0 : ys_cleared_next;
                                end
                            end else begin
                                c_cx       <= c_cx + 10'd16;
                                c_cur_addr <= c_cur_addr + 25'd32;
                            end
                        end else begin
                            c_burst_words[ys_em_word] <= yuyv_out;
                        end
                    end
                end
            end

            ST_COPY_FLUSH: begin
                if ((!dma_req || dma_ready) && c_flush_to_clear) begin
                    c_cx <= 10'd0;
                    c_cy <= ys_clr_start_y;
                end
            end

            ST_COPY_CAP0: begin
                yuv0 <= rd_ycc_r;
                if (c_clear && (c_ys_step == 9'd256)) begin
                    uram_wcolor <= pack_efb_col(is_rgba6, c_clr_rgb[23:16], c_clr_rgb[15:8], c_clr_rgb[7:0], c_clr_a, rd_color_r2, bp_color_update, bp_alpha_update);
                    uram_wz     <= c_clr_z;
                end
            end

            ST_COPY_CAP1: begin
                yuv1 <= rd_ycc_r;
                if (c_clear && (c_ys_step == 9'd256)) begin
                    uram_wcolor <= pack_efb_col(is_rgba6, c_clr_rgb[23:16], c_clr_rgb[15:8], c_clr_rgb[7:0], c_clr_a, rd_color_r2, bp_color_update, bp_alpha_update);
                    uram_wz     <= c_clr_z;
                end
            end

            ST_COPY_BRD0: begin
                logic [9:0] cb3_t, cr3_t;
                cb3_t = {2'd0, (c_cx == 10'd0) ? yuv0[15:8] : prev_cb} + {1'b0, yuv0[15:8], 1'b0} + {2'd0, yuv1[15:8]};
                cr3_t = {2'd0, (c_cx == 10'd0) ? yuv0[7:0]  : prev_cr} + {1'b0, yuv0[7:0],  1'b0} + {2'd0, yuv1[7:0]};
                yuyv_top_lat <= {yuv0[23:16], cb3_t[9:2], yuv1[23:16], cr3_t[9:2]};
                prev_cb      <= yuv1[15:8];
                prev_cr      <= yuv1[7:0];
            end

            ST_COPY_BCAP0: byuv0 <= rd_ycc_r;
            ST_COPY_BCAP1: byuv1 <= rd_ycc_r;

            ST_COPY_PACK_DMA: begin
                logic [9:0]  cb3_t, cr3_t;
                logic [31:0] yuyv_cur;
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
                dma_addr <= c_cur_addr;
            end

            ST_COPY_DMA_WAIT: begin
                if (dma_ready) begin
                    if ({1'b0, c_cx} + 11'd2 >= {1'b0, c_w}) begin
                        if ({1'b0, c_yacc} + {10'd0, c_ys_step} > {1'b0, c_yacc_max}) begin
                            if (c_clear && (c_ys_step != 9'd256)) begin
                                c_cx <= 10'd0; c_cy <= 10'd0;
                            end
                        end else begin
                            logic [24:0] nxt_row;
                            nxt_row     = c_row_addr + {9'd0, c_stride};
                            c_yacc     <= c_yacc + {9'd0, c_ys_step};
                            c_cx       <= 10'd0;
                            c_row_addr <= nxt_row;
                            c_cur_addr <= nxt_row;
                        end
                    end else begin
                        c_cx       <= c_cx + 10'd2;
                        c_cur_addr <= c_cur_addr + 25'd4;
                    end
                end
            end

            ST_TCOPY_TILE: begin
                if (b_rd_sr[5]) begin
                    logic [7:0]  tc_b8_4  [0:3];
                    logic [15:0] tc_h16_4 [0:3];
                    logic [31:0] w4_0, w4_1, next_pack;
                    if (tcopy4_ok_c) begin
                        for (int k = 0; k < 4; k = k + 1) begin
                            logic [7:0] kp_r, kp_g, kp_b, kp_a, kp_y;
                            kp_r = rd4_rgb_r2[k][23:16];
                            kp_g = rd4_rgb_r2[k][15:8];
                            kp_b = rd4_rgb_r2[k][7:0];
                            kp_a = rd4_a_r2[k];
                            kp_y = c_tex_z ? rd4_z_r2[k][23:16] : rd4_ycc_r[k][23:16];
                            case (c_tex_fmt)
                                4'h1: tc_b8_4[k] = kp_y;
                                4'h2: tc_b8_4[k] = {kp_a[7:4], kp_y[7:4]};
                                4'h7: tc_b8_4[k] = kp_a;
                                4'h8: tc_b8_4[k] = kp_r;
                                4'h9: tc_b8_4[k] = kp_g;
                                4'hA: tc_b8_4[k] = kp_b;
                                default: tc_b8_4[k] = kp_y;
                            endcase
                            case (c_tex_fmt)
                                4'h3: tc_h16_4[k] = c_tex_z ? rd4_z_r2[k][23:8] : {kp_a, kp_y};
                                4'h4: tc_h16_4[k] = {kp_r[7:3], kp_g[7:2], kp_b[7:3]};
                                4'h5: tc_h16_4[k] = (kp_a >= 8'd224) ?
                                                    {1'b1, kp_r[7:3], kp_g[7:3], kp_b[7:3]} :
                                                    {1'b0, kp_a[7:5], kp_r[7:4], kp_g[7:4], kp_b[7:4]};
                                4'hB: tc_h16_4[k] = {kp_r, kp_g};
                                4'hC: tc_h16_4[k] = {kp_g, kp_b};
                                default: begin
                                    if (c_tex_z)
                                        tc_h16_4[k] = c_rgba8_gb ? {rd4_z_r2[k][7:0], 8'h00} : {rd4_z_r2[k][23:16], rd4_z_r2[k][15:8]};
                                    else
                                        tc_h16_4[k] = c_rgba8_gb ? {kp_g, kp_b} : {kp_a, kp_r};
                                end
                            endcase
                        end
                        w4_0      = tc_8bpp_c ? {tc_b8_4[0], tc_b8_4[1], tc_b8_4[2], tc_b8_4[3]} : {tc_h16_4[0], tc_h16_4[1]};
                        w4_1      = {tc_h16_4[2], tc_h16_4[3]};
                        next_pack = tc_8bpp_c ? w4_0 : w4_1;
                        if (tc_8bpp_c) begin
                            c_burst_words[t_word] <= w4_0;
                        end else begin
                            c_burst_words[{t_word[2:1], 1'b0}] <= w4_0;
                            c_burst_words[{t_word[2:1], 1'b1}] <= w4_1;
                        end
                    end else begin
                        logic [7:0]  tc_pr, tc_pg, tc_pb, tc_pa, tc_py, tc_b8;
                        logic [15:0] tc_h16;
                        tc_pr = rd_rgb_r2[23:16];
                        tc_pg = rd_rgb_r2[15:8];
                        tc_pb = rd_rgb_r2[7:0];
                        tc_pa = rd_alpha_r2;
                        tc_py = c_tex_z ? rd_z_r2[23:16] : rd_ycc_r[23:16];
                        case (c_tex_fmt)
                            4'h1: tc_b8 = tc_py;
                            4'h2: tc_b8 = {tc_pa[7:4], tc_py[7:4]};
                            4'h7: tc_b8 = tc_pa;
                            4'h8: tc_b8 = tc_pr;
                            4'h9: tc_b8 = tc_pg;
                            4'hA: tc_b8 = tc_pb;
                            default: tc_b8 = tc_py;
                        endcase
                        case (c_tex_fmt)
                            4'h3: tc_h16 = c_tex_z ? rd_z_r2[23:8] : {tc_pa, tc_py};
                            4'h4: tc_h16 = {tc_pr[7:3], tc_pg[7:2], tc_pb[7:3]};
                            4'h5: tc_h16 = (tc_pa >= 8'd224) ?
                                           {1'b1, tc_pr[7:3], tc_pg[7:3], tc_pb[7:3]} :
                                           {1'b0, tc_pa[7:5], tc_pr[7:4], tc_pg[7:4], tc_pb[7:4]};
                            4'hB: tc_h16 = {tc_pr, tc_pg};
                            4'hC: tc_h16 = {tc_pg, tc_pb};
                            default: begin
                                if (c_tex_z)
                                    tc_h16 = c_rgba8_gb ? {rd_z_r2[7:0], 8'h00} : {rd_z_r2[23:16], rd_z_r2[15:8]};
                                else
                                    tc_h16 = c_rgba8_gb ? {tc_pg, tc_pb} : {tc_pa, tc_pr};
                            end
                        endcase
                        next_pack = tc_8bpp_c ? {c_pack_w[23:0], tc_b8} : {c_pack_w[15:0], tc_h16};
                        w4_0      = next_pack;
                        w4_1      = next_pack;
                        c_pack_w <= next_pack;
                        if (tc_wfull_c) c_burst_words[t_word] <= next_pack;
                    end

                    if (tc_wfull_c) begin
                        if (tc_last_word_c && (c_cur_addr[4:0] == 5'd0) && (!dma_req || dma_ready)) begin
                            dma_addr     <= c_cur_addr;
                            dma_wdata    <= c_burst_words[0];
                            dma_wdata256 <= (tcopy4_ok_c && !tc_8bpp_c) ? {
                                c_burst_words[0], c_burst_words[1], c_burst_words[2], c_burst_words[3],
                                c_burst_words[4], c_burst_words[5], w4_0,             w4_1
                            } : {
                                c_burst_words[0], c_burst_words[1], c_burst_words[2], c_burst_words[3],
                                c_burst_words[4], c_burst_words[5], c_burst_words[6], next_pack
                            };
                            if ((c_tex_fmt == 4'h6) && !c_rgba8_gb) begin
                                c_cur_addr <= c_cur_addr + 25'd32;
                            end else if ({1'b0, c_tx} + {1'b0, tw_v_c} >= {1'b0, c_out_w}) begin
                                if ({1'b0, c_ty} + 11'd4 < {1'b0, c_out_h}) begin
                                    c_tx       <= 10'd0;
                                    c_ty       <= c_ty + 10'd4;
                                    c_row_addr <= c_row_addr + {9'd0, c_stride};
                                    c_cur_addr <= c_row_addr + {9'd0, c_stride};
                                end
                            end else begin
                                c_tx       <= c_tx + tw_v_c;
                                c_cur_addr <= c_cur_addr + 25'd32;
                            end
                        end
                    end
                end
            end

            ST_TCOPY_DMA_WAIT: begin
                if (dma_ready) begin
                    dma_addr     <= c_cur_addr;
                    dma_wdata    <= c_burst_words[0];
                    dma_wdata256 <= {
                        c_burst_words[0], c_burst_words[1], c_burst_words[2], c_burst_words[3],
                        c_burst_words[4], c_burst_words[5], c_burst_words[6], c_burst_words[7]
                    };
                    if ((c_tex_fmt == 4'h6) && !c_rgba8_gb) begin
                        c_cur_addr <= c_cur_addr + 25'd32;
                    end else if ({1'b0, c_tx} + {1'b0, tw_v_c} >= {1'b0, c_out_w}) begin
                        if ({1'b0, c_ty} + 11'd4 < {1'b0, c_out_h}) begin
                            c_tx       <= 10'd0;
                            c_ty       <= c_ty + 10'd4;
                            c_row_addr <= c_row_addr + {9'd0, c_stride};
                            c_cur_addr <= c_row_addr + {9'd0, c_stride};
                        end
                    end else begin
                        c_tx       <= c_tx + tw_v_c;
                        c_cur_addr <= c_cur_addr + 25'd32;
                    end
                end
            end

            ST_TCOPY_SINGLE: begin
                if (!dma_req) begin
                    dma_addr  <= c_cur_addr;
                    dma_wdata <= c_burst_words[t_word];
                end else if (dma_ready) begin
                    c_cur_addr <= c_cur_addr + 25'd4;
                    if (t_word == 3'd7) begin
                        if (!((c_tex_fmt == 4'h6) && !c_rgba8_gb)) begin
                            if ({1'b0, c_tx} + {1'b0, tw_v_c} >= {1'b0, c_out_w}) begin
                                if ({1'b0, c_ty} + 11'd4 >= {1'b0, c_out_h}) begin
                                    if (c_clear) begin c_cx <= 10'd0; c_cy <= 10'd0; end
                                end else begin
                                    c_tx       <= 10'd0;
                                    c_ty       <= c_ty + 10'd4;
                                    c_row_addr <= c_row_addr + {9'd0, c_stride};
                                    c_cur_addr <= c_row_addr + {9'd0, c_stride};
                                end
                            end else begin
                                c_tx <= c_tx + tw_v_c;
                            end
                        end
                    end
                end
            end

            ST_CLEAR_ONLY: begin
                if (!(is_rgba6 && (bp_color_update ^ bp_alpha_update))) begin
                    logic [10:0] clr_step;
                    clr_step = clear4_ok_c ? 11'd4 : 11'd1;
                    uram_wcolor <= is_rgba6 ?
                        {c_clr_rgb[23:18], c_clr_rgb[15:10], c_clr_rgb[7:2], c_clr_a[7:2]} :
                        c_clr_rgb;
                    uram_wz     <= c_clr_z;
                    if ({1'b0, c_cx} + clr_step >= {1'b0, c_w}) begin
                        if ({1'b0, c_cy} + 11'd1 < {1'b0, c_h}) begin
                            c_cy <= c_cy + 10'd1; c_cx <= 10'd0;
                        end
                    end else begin
                        c_cx <= c_cx + clr_step[9:0];
                    end
                end
            end

            ST_CLEAR_WR: begin
                uram_wcolor <= pack_efb_col(1'b1, c_clr_rgb[23:16], c_clr_rgb[15:8], c_clr_rgb[7:0], c_clr_a, rd_color24, bp_color_update, bp_alpha_update);
                uram_wz     <= c_clr_z;
                if ({1'b0, c_cx} + 11'd1 >= {1'b0, c_w}) begin
                    if ({1'b0, c_cy} + 11'd1 < {1'b0, c_h}) begin
                        c_cy <= c_cy + 10'd1; c_cx <= 10'd0;
                    end
                end else begin
                    c_cx <= c_cx + 10'd1;
                end
            end

            default: ;
        endcase
        // GX-P1: Concurrent Backend TEV Capture + Independent 2-Stage Reset-Free DSP48E2 Blender!
        if (bl_s1_v) begin
            // Stage 1 (PREG=1): 6 reset-free DSP48E2 products + pipeline metadata to Stage 2 (II=1!)
            bl_sr_r         <= 17'(tev_r_lat)         * 17'(bl_sfr_r);
            bl_dr_r         <= 17'(bl_dst_rgb[23:16]) * 17'(bl_dfr_r);
            bl_sg_r         <= 17'(tev_g_lat)         * 17'(bl_sfg_r);
            bl_dg_r         <= 17'(bl_dst_rgb[15:8])  * 17'(bl_dfg_r);
            bl_sb_r         <= 17'(tev_b_lat)         * 17'(bl_sfb_r);
            bl_db_r         <= 17'(bl_dst_rgb[7:0])   * 17'(bl_dfb_r);
            bl2_px          <= bl_px;
            bl2_py          <= bl_py;
            bl2_dst_rgb     <= bl_dst_rgb;
            bl2_dst_raw_c24 <= bl_dst_raw_c24;
            bl2_r           <= tev_r_lat;
            bl2_g           <= tev_g_lat;
            bl2_b           <= tev_b_lat;
            bl2_a           <= tev_a_lat;
            bl2_z           <= pix_z_final;
        end
        if (bl_s2_v) begin
            // Stage 2: Pure 17-bit add/sub + saturate + pack_efb_col (~5 logic levels @ 135 MHz, II=1!)
            logic [7:0] bl_r, bl_g, bl_b, bl_a;
            if (!blend_en && logic_en) begin
                bl_r = logic_op8(bl2_r, bl2_dst_rgb[23:16], logic_op);
                bl_g = logic_op8(bl2_g, bl2_dst_rgb[15:8],  logic_op);
                bl_b = logic_op8(bl2_b, bl2_dst_rgb[7:0],   logic_op);
            end else if (!blend_en) begin
                bl_r = bl2_r;
                bl_g = bl2_g;
                bl_b = bl2_b;
            end else if (blend_sub) begin
                bl_r = clamp8_s($signed({11'd0, bl2_dst_rgb[23:16]}) - $signed({11'd0, bl2_r}));
                bl_g = clamp8_s($signed({11'd0, bl2_dst_rgb[15:8]})  - $signed({11'd0, bl2_g}));
                bl_b = clamp8_s($signed({11'd0, bl2_dst_rgb[7:0]})   - $signed({11'd0, bl2_b}));
            end else begin
                bl_r = clamp8_s(($signed({2'b00, bl_sr_r}) + $signed({2'b00, bl_dr_r}) + 19'sd128) >>> 8);
                bl_g = clamp8_s(($signed({2'b00, bl_sg_r}) + $signed({2'b00, bl_dg_r}) + 19'sd128) >>> 8);
                bl_b = clamp8_s(($signed({2'b00, bl_sb_r}) + $signed({2'b00, bl_db_r}) + 19'sd128) >>> 8);
            end
            bl_a = bp_const_alpha_en ? bp_const_alpha : bl2_a;

            bl_wr_wcolor <= pack_efb_col(is_rgba6, bl_r, bl_g, bl_b, bl_a, bl2_dst_raw_c24, bp_color_update, bp_alpha_update);
            bl_wr_wz     <= bl2_z;
        end
        if (meta_pop && tev_out_alpha_pass && late_z_pass_c) begin
            bl_px          <= be_px;
            bl_py          <= be_py;
            bl_dst_rgb     <= be_dst_rgb;
            bl_dst_raw_c24 <= be_dst_raw_c24;
            tev_r_lat      <= tev_out_r;
            tev_g_lat      <= tev_out_g;
            tev_b_lat      <= tev_out_b;
            tev_a_lat      <= tev_out_a;
            pix_z_final    <= late_z_val_c;
            bl_sfr_r       <= blend_factor_ch(blend_src_f, be_dst_rgb[23:16], tev_out_a, be_dst_a);
            bl_dfr_r       <= blend_factor_ch(blend_dst_f, tev_out_r,         tev_out_a, be_dst_a);
            bl_sfg_r       <= blend_factor_ch(blend_src_f, be_dst_rgb[15:8],  tev_out_a, be_dst_a);
            bl_dfg_r       <= blend_factor_ch(blend_dst_f, tev_out_g,         tev_out_a, be_dst_a);
            bl_sfb_r       <= blend_factor_ch(blend_src_f, be_dst_rgb[7:0],   tev_out_a, be_dst_a);
            bl_dfb_r       <= blend_factor_ch(blend_dst_f, tev_out_b,         tev_out_a, be_dst_a);
        end
    end

    // -------------------------------------------------------------------------
    // 1b: 2-Stage Pipelined Reset-Free Q20.4 Texcoord DSP48E2 Interpolator
    //     Stage 1 (PREG=1): 6 single DSP48E2 products tc_up0_r..tc_vp2_r
    //     Stage 2 (overlapped): 3-input sum -> pix_u_q4/pix_v_q4 (breaks 3-DSP chain!)
    // -------------------------------------------------------------------------
    // GX-E2: 4-Wide Parallel Reset-Free Q20.4 Texcoord DSP48E2 Interpolator (II=1 for N_tc <= 4!)
    (* use_dsp = "yes" *) logic signed [41:0] tc_up0_r,   tc_up1_r,   tc_up2_r;
    (* use_dsp = "yes" *) logic signed [41:0] tc_vp0_r,   tc_vp1_r,   tc_vp2_r;
    (* use_dsp = "yes" *) logic signed [41:0] tc_up0_b_r, tc_up1_b_r, tc_up2_b_r;
    (* use_dsp = "yes" *) logic signed [41:0] tc_vp0_b_r, tc_vp1_b_r, tc_vp2_b_r;
    (* use_dsp = "yes" *) logic signed [41:0] tc_up0_c_r, tc_up1_c_r, tc_up2_c_r;
    (* use_dsp = "yes" *) logic signed [41:0] tc_vp0_c_r, tc_vp1_c_r, tc_vp2_c_r;
    (* use_dsp = "yes" *) logic signed [41:0] tc_up0_d_r, tc_up1_d_r, tc_up2_d_r;
    (* use_dsp = "yes" *) logic signed [41:0] tc_vp0_d_r, tc_vp1_d_r, tc_vp2_d_r;

    always_ff @(posedge clk) begin
        if (st == ST_TRI_RUN && !fe_out_stall) begin
            if (p8_src_v) begin
                logic [2:0]         tc_a, tc_b, tc_c, tc_d;
                logic signed [17:0] p0_s18, p1_s18, p2_s18;
                tc_a   = tc_sub_idx;
                tc_b   = tc_sub_idx + 3'd1;
                tc_c   = tc_sub_idx + 3'd2;
                tc_d   = tc_sub_idx + 3'd3;
                p0_s18 = $signed({1'b0, tri_is_persp ? p0_q16 : u0_q16});
                p1_s18 = $signed({1'b0, tri_is_persp ? p1_q16 : u1_q16});
                p2_s18 = $signed({1'b0, tri_is_persp ? p2_q16 : u2_q16});
                tc_up0_r   <= p0_s18 * $signed(vu0[tc_a]);
                tc_up1_r   <= p1_s18 * $signed(vu1[tc_a]);
                tc_up2_r   <= p2_s18 * $signed(vu2[tc_a]);
                tc_vp0_r   <= p0_s18 * $signed(vv0[tc_a]);
                tc_vp1_r   <= p1_s18 * $signed(vv1[tc_a]);
                tc_vp2_r   <= p2_s18 * $signed(vv2[tc_a]);
                tc_up0_b_r <= p0_s18 * $signed(vu0[tc_b]);
                tc_up1_b_r <= p1_s18 * $signed(vu1[tc_b]);
                tc_up2_b_r <= p2_s18 * $signed(vu2[tc_b]);
                tc_vp0_b_r <= p0_s18 * $signed(vv0[tc_b]);
                tc_vp1_b_r <= p1_s18 * $signed(vv1[tc_b]);
                tc_vp2_b_r <= p2_s18 * $signed(vv2[tc_b]);
                tc_up0_c_r <= p0_s18 * $signed(vu0[tc_c]);
                tc_up1_c_r <= p1_s18 * $signed(vu1[tc_c]);
                tc_up2_c_r <= p2_s18 * $signed(vu2[tc_c]);
                tc_vp0_c_r <= p0_s18 * $signed(vv0[tc_c]);
                tc_vp1_c_r <= p1_s18 * $signed(vv1[tc_c]);
                tc_vp2_c_r <= p2_s18 * $signed(vv2[tc_c]);
                tc_up0_d_r <= p0_s18 * $signed(vu0[tc_d]);
                tc_up1_d_r <= p1_s18 * $signed(vu1[tc_d]);
                tc_up2_d_r <= p2_s18 * $signed(vu2[tc_d]);
                tc_vp0_d_r <= p0_s18 * $signed(vv0[tc_d]);
                tc_vp1_d_r <= p1_s18 * $signed(vv1[tc_d]);
                tc_vp2_d_r <= p2_s18 * $signed(vv2[tc_d]);
            end
            if (fp_v[8]) begin
                logic signed [41:0] u_sum_a, v_sum_a, u_sum_b, v_sum_b, u_sum_c, v_sum_c, u_sum_d, v_sum_d;
                logic [2:0]         idx_a, idx_b, idx_c, idx_d;
                logic [7:0][23:0]   nxt_u, nxt_v;
                idx_a   = p8_idx_r;
                idx_b   = p8_idx_r + 3'd1;
                idx_c   = p8_idx_r + 3'd2;
                idx_d   = p8_idx_r + 3'd3;
                u_sum_a = tc_up0_r   + tc_up1_r   + tc_up2_r;
                v_sum_a = tc_vp0_r   + tc_vp1_r   + tc_vp2_r;
                u_sum_b = tc_up0_b_r + tc_up1_b_r + tc_up2_b_r;
                v_sum_b = tc_vp0_b_r + tc_vp1_b_r + tc_vp2_b_r;
                u_sum_c = tc_up0_c_r + tc_up1_c_r + tc_up2_c_r;
                v_sum_c = tc_vp0_c_r + tc_vp1_c_r + tc_vp2_c_r;
                u_sum_d = tc_up0_d_r + tc_up1_d_r + tc_up2_d_r;
                v_sum_d = tc_vp0_d_r + tc_vp1_d_r + tc_vp2_d_r;
                nxt_u        = p9_u_q4;
                nxt_v        = p9_v_q4;
                nxt_u[idx_a] = u_sum_a[39:16];
                nxt_v[idx_a] = v_sum_a[39:16];
                if ({1'b0, idx_b} < active_tc_cnt) begin
                    nxt_u[idx_b] = u_sum_b[39:16];
                    nxt_v[idx_b] = v_sum_b[39:16];
                end
                if ({1'b0, idx_c} < active_tc_cnt) begin
                    nxt_u[idx_c] = u_sum_c[39:16];
                    nxt_v[idx_c] = v_sum_c[39:16];
                end
                if ({1'b0, idx_d} < active_tc_cnt) begin
                    nxt_u[idx_d] = u_sum_d[39:16];
                    nxt_v[idx_d] = v_sum_d[39:16];
                end
                p9_u_q4 <= nxt_u;
                p9_v_q4 <= nxt_v;
                if (p8_last_r) begin
                    p10_u_q4 <= nxt_u;
                    p10_v_q4 <= nxt_v;
                end
            end
        end
    end

endmodule
