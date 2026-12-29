// flipper_gx_tev.sv — 100% PL GameCube Flipper 16-Stage Programmable TEV Combiner + INDTEX + GX Fog + Alpha Test
// Implements authentic Flipper BP 0xC0..0xFF TEV color/alpha combiner stages:
//   out = clamp((d + (op ? -1 : +1) * (((256 - c)*a + c*b) >> 8) + bias) * scale)
// Batch 10a / GX-V1 upgrades:
//   - 16-Context Barrel-Threaded II=1 TEV Engine (ctx[0:15], 32-deep tex_id_fifo, SDP Distributed LUTRAM for bulk arrays)
//   - Full 16-Context Barrel-Threaded Pipelined INDTEX (per-context ind_s/t/u, ind_du_prev/dv_prev, ind_bump_a;
//       removed ind_mode_c gating on in_can_acc/pix_ready; 2-level 4x4 oldest-first ind_mul_pick -> 6x DSP48E2 @ II=1)
//   - #1 Chip Critical Path Fix: moved cmp_r8/gr16/bgr24/g8/b8/a into ALU1 (registered 4-bit compare results);
//       moved alpha_cmp (apass_c) and ztex calculation out of ALU2 into In-Order Retire reading registered ctx_out_rgba/ctx_tex.
//   - Fast in_fire bypass directly onto tex_req_valid when !tex_pick_v && tex_req_ready (trims idle-to-busy latency by 1 cyc).
`timescale 1ns / 1ps

// TEV-1a: 256x24 Synchronous Reciprocal ROM (1 x RAMB18E2)
module tev_rcp256_rom (
    input  logic        clk,
    input  logic        en,
    input  logic [7:0]  addr,
    output logic [23:0] rdata
);
    (* rom_style = "block", ram_style = "block" *) logic [23:0] rom [0:255];
    initial begin
        rom[  0]=24'hFFFFFE; rom[  1]=24'hFF01FD; rom[  2]=24'hFE04FB; rom[  3]=24'hFD09F9; rom[  4]=24'hFC10F7; rom[  5]=24'hFB19F6; rom[  6]=24'hFA23F3; rom[  7]=24'hF930F2;
        rom[  8]=24'hF83EF0; rom[  9]=24'hF74EEE; rom[ 10]=24'hF660EC; rom[ 11]=24'hF574EA; rom[ 12]=24'hF48AE9; rom[ 13]=24'hF3A1E7; rom[ 14]=24'hF2BAE5; rom[ 15]=24'hF1D5E4;
        rom[ 16]=24'hF0F1E2; rom[ 17]=24'hF00FE0; rom[ 18]=24'hEF2FDF; rom[ 19]=24'hEE50DD; rom[ 20]=24'hED73DB; rom[ 21]=24'hEC98DA; rom[ 22]=24'hEBBED9; rom[ 23]=24'hEAE5D6;
        rom[ 24]=24'hEA0FD6; rom[ 25]=24'hE939D3; rom[ 26]=24'hE866D3; rom[ 27]=24'hE793D0; rom[ 28]=24'hE6C3D0; rom[ 29]=24'hE5F3CD; rom[ 30]=24'hE526CD; rom[ 31]=24'hE459CB;
        rom[ 32]=24'hE38EC9; rom[ 33]=24'hE2C5C9; rom[ 34]=24'hE1FCC6; rom[ 35]=24'hE136C6; rom[ 36]=24'hE070C4; rom[ 37]=24'hDFACC3; rom[ 38]=24'hDEE9C1; rom[ 39]=24'hDE28C0;
        rom[ 40]=24'hDD68BF; rom[ 41]=24'hDCA9BE; rom[ 42]=24'hDBEBBC; rom[ 43]=24'hDB2FBB; rom[ 44]=24'hDA74BA; rom[ 45]=24'hD9BAB8; rom[ 46]=24'hD902B8; rom[ 47]=24'hD84AB6;
        rom[ 48]=24'hD794B5; rom[ 49]=24'hD6DFB3; rom[ 50]=24'hD62CB3; rom[ 51]=24'hD579B2; rom[ 52]=24'hD4C7B0; rom[ 53]=24'hD417AF; rom[ 54]=24'hD368AE; rom[ 55]=24'hD2BAAD;
        rom[ 56]=24'hD20DAC; rom[ 57]=24'hD161AA; rom[ 58]=24'hD0B7AA; rom[ 59]=24'hD00DA9; rom[ 60]=24'hCF64A7; rom[ 61]=24'hCEBDA6; rom[ 62]=24'hCE17A6; rom[ 63]=24'hCD71A4;
        rom[ 64]=24'hCCCDA4; rom[ 65]=24'hCC29A2; rom[ 66]=24'hCB87A1; rom[ 67]=24'hCAE6A0; rom[ 68]=24'hCA46A0; rom[ 69]=24'hC9A69E; rom[ 70]=24'hC9089E; rom[ 71]=24'hC86A9C;
        rom[ 72]=24'hC7CE9B; rom[ 73]=24'hC7339B; rom[ 74]=24'hC6989A; rom[ 75]=24'hC5FE98; rom[ 76]=24'hC56698; rom[ 77]=24'hC4CE97; rom[ 78]=24'hC43796; rom[ 79]=24'hC3A195;
        rom[ 80]=24'hC30C94; rom[ 81]=24'hC27893; rom[ 82]=24'hC1E593; rom[ 83]=24'hC15291; rom[ 84]=24'hC0C191; rom[ 85]=24'hC03090; rom[ 86]=24'hBFA08F; rom[ 87]=24'hBF118E;
        rom[ 88]=24'hBE838D; rom[ 89]=24'hBDF68D; rom[ 90]=24'hBD698C; rom[ 91]=24'hBCDD8B; rom[ 92]=24'hBC528A; rom[ 93]=24'hBBC889; rom[ 94]=24'hBB3F89; rom[ 95]=24'hBAB687;
        rom[ 96]=24'hBA2F87; rom[ 97]=24'hB9A887; rom[ 98]=24'hB92185; rom[ 99]=24'hB89C85; rom[100]=24'hB81784; rom[101]=24'hB79383; rom[102]=24'hB71083; rom[103]=24'hB68D82;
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
    end
    always_ff @(posedge clk) begin
        if (en) rdata <= rom[addr];
    end
endmodule

// TEV-1b: 2048x8 Synchronous GX Fog Curve ROM (1 x RAMB18E2, addr={fsel[2:0], ze[7:0]})
module tev_fog_curve_rom (
    input  logic        clk,
    input  logic        en,
    input  logic [10:0] addr,
    output logic [7:0]  rdata
);
    (* rom_style = "block", ram_style = "block" *) logic [7:0] rom [0:2047];
    integer i;
    initial begin
        for (i = 0; i < 2048; i = i + 1) rom[i] = 8'h00;
        for (i = 0; i < 256;  i = i + 1) rom[512 + i] = i[7:0];
        rom[1024]=8'h00; rom[1025]=8'h05; rom[1026]=8'h0B; rom[1027]=8'h10; rom[1028]=8'h15; rom[1029]=8'h1A; rom[1030]=8'h1F; rom[1031]=8'h24; rom[1032]=8'h29; rom[1033]=8'h2D; rom[1034]=8'h32; rom[1035]=8'h36; rom[1036]=8'h3A; rom[1037]=8'h3F; rom[1038]=8'h43; rom[1039]=8'h47;
        rom[1040]=8'h4B; rom[1041]=8'h4F; rom[1042]=8'h52; rom[1043]=8'h56; rom[1044]=8'h5A; rom[1045]=8'h5D; rom[1046]=8'h61; rom[1047]=8'h64; rom[1048]=8'h67; rom[1049]=8'h6B; rom[1050]=8'h6E; rom[1051]=8'h71; rom[1052]=8'h74; rom[1053]=8'h77; rom[1054]=8'h7A; rom[1055]=8'h7D;
        rom[1056]=8'h80; rom[1057]=8'h82; rom[1058]=8'h85; rom[1059]=8'h88; rom[1060]=8'h8A; rom[1061]=8'h8D; rom[1062]=8'h8F; rom[1063]=8'h92; rom[1064]=8'h94; rom[1065]=8'h96; rom[1066]=8'h99; rom[1067]=8'h9B; rom[1068]=8'h9D; rom[1069]=8'h9F; rom[1070]=8'hA1; rom[1071]=8'hA3;
        rom[1072]=8'hA5; rom[1073]=8'hA7; rom[1074]=8'hA9; rom[1075]=8'hAB; rom[1076]=8'hAD; rom[1077]=8'hAE; rom[1078]=8'hB0; rom[1079]=8'hB2; rom[1080]=8'hB3; rom[1081]=8'hB5; rom[1082]=8'hB7; rom[1083]=8'hB8; rom[1084]=8'hBA; rom[1085]=8'hBB; rom[1086]=8'hBD; rom[1087]=8'hBE;
        rom[1088]=8'hC0; rom[1089]=8'hC1; rom[1090]=8'hC2; rom[1091]=8'hC4; rom[1092]=8'hC5; rom[1093]=8'hC6; rom[1094]=8'hC7; rom[1095]=8'hC9; rom[1096]=8'hCA; rom[1097]=8'hCB; rom[1098]=8'hCC; rom[1099]=8'hCD; rom[1100]=8'hCE; rom[1101]=8'hCF; rom[1102]=8'hD0; rom[1103]=8'hD1;
        rom[1104]=8'hD2; rom[1105]=8'hD3; rom[1106]=8'hD4; rom[1107]=8'hD5; rom[1108]=8'hD6; rom[1109]=8'hD7; rom[1110]=8'hD8; rom[1111]=8'hD9; rom[1112]=8'hD9; rom[1113]=8'hDA; rom[1114]=8'hDB; rom[1115]=8'hDC; rom[1116]=8'hDD; rom[1117]=8'hDD; rom[1118]=8'hDE; rom[1119]=8'hDF;
        rom[1120]=8'hE0; rom[1121]=8'hE0; rom[1122]=8'hE1; rom[1123]=8'hE2; rom[1124]=8'hE2; rom[1125]=8'hE3; rom[1126]=8'hE3; rom[1127]=8'hE4; rom[1128]=8'hE5; rom[1129]=8'hE5; rom[1130]=8'hE6; rom[1131]=8'hE6; rom[1132]=8'hE7; rom[1133]=8'hE7; rom[1134]=8'hE8; rom[1135]=8'hE8;
        rom[1136]=8'hE9; rom[1137]=8'hE9; rom[1138]=8'hEA; rom[1139]=8'hEA; rom[1140]=8'hEB; rom[1141]=8'hEB; rom[1142]=8'hEC; rom[1143]=8'hEC; rom[1144]=8'hEC; rom[1145]=8'hED; rom[1146]=8'hED; rom[1147]=8'hEE; rom[1148]=8'hEE; rom[1149]=8'hEE; rom[1150]=8'hEF; rom[1151]=8'hEF;
        rom[1152]=8'hF0; rom[1153]=8'hF0; rom[1154]=8'hF0; rom[1155]=8'hF1; rom[1156]=8'hF1; rom[1157]=8'hF1; rom[1158]=8'hF1; rom[1159]=8'hF2; rom[1160]=8'hF2; rom[1161]=8'hF2; rom[1162]=8'hF3; rom[1163]=8'hF3; rom[1164]=8'hF3; rom[1165]=8'hF3; rom[1166]=8'hF4; rom[1167]=8'hF4;
        rom[1168]=8'hF4; rom[1169]=8'hF4; rom[1170]=8'hF5; rom[1171]=8'hF5; rom[1172]=8'hF5; rom[1173]=8'hF5; rom[1174]=8'hF6; rom[1175]=8'hF6; rom[1176]=8'hF6; rom[1177]=8'hF6; rom[1178]=8'hF6; rom[1179]=8'hF7; rom[1180]=8'hF7; rom[1181]=8'hF7; rom[1182]=8'hF7; rom[1183]=8'hF7;
        rom[1184]=8'hF8; rom[1185]=8'hF8; rom[1186]=8'hF8; rom[1187]=8'hF8; rom[1188]=8'hF8; rom[1189]=8'hF8; rom[1190]=8'hF8; rom[1191]=8'hF9; rom[1192]=8'hF9; rom[1193]=8'hF9; rom[1194]=8'hF9; rom[1195]=8'hF9; rom[1196]=8'hF9; rom[1197]=8'hF9; rom[1198]=8'hFA; rom[1199]=8'hFA;
        rom[1200]=8'hFA; rom[1201]=8'hFA; rom[1202]=8'hFA; rom[1203]=8'hFA; rom[1204]=8'hFA; rom[1205]=8'hFA; rom[1206]=8'hFB; rom[1207]=8'hFB; rom[1208]=8'hFB; rom[1209]=8'hFB; rom[1210]=8'hFB; rom[1211]=8'hFB; rom[1212]=8'hFB; rom[1213]=8'hFB; rom[1214]=8'hFB; rom[1215]=8'hFB;
        rom[1216]=8'hFC; rom[1217]=8'hFC; rom[1218]=8'hFC; rom[1219]=8'hFC; rom[1220]=8'hFC; rom[1221]=8'hFC; rom[1222]=8'hFC; rom[1223]=8'hFC; rom[1224]=8'hFC; rom[1225]=8'hFC; rom[1226]=8'hFC; rom[1227]=8'hFC; rom[1228]=8'hFC; rom[1229]=8'hFC; rom[1230]=8'hFD; rom[1231]=8'hFD;
        rom[1232]=8'hFD; rom[1233]=8'hFD; rom[1234]=8'hFD; rom[1235]=8'hFD; rom[1236]=8'hFD; rom[1237]=8'hFD; rom[1238]=8'hFD; rom[1239]=8'hFD; rom[1240]=8'hFD; rom[1241]=8'hFD; rom[1242]=8'hFD; rom[1243]=8'hFD; rom[1244]=8'hFD; rom[1245]=8'hFD; rom[1246]=8'hFD; rom[1247]=8'hFD;
        rom[1248]=8'hFE; rom[1249]=8'hFE; rom[1250]=8'hFE; rom[1251]=8'hFE; rom[1252]=8'hFE; rom[1253]=8'hFE; rom[1254]=8'hFE; rom[1255]=8'hFE; rom[1256]=8'hFE; rom[1257]=8'hFE; rom[1258]=8'hFE; rom[1259]=8'hFE; rom[1260]=8'hFE; rom[1261]=8'hFE; rom[1262]=8'hFE; rom[1263]=8'hFE;
        rom[1264]=8'hFE; rom[1265]=8'hFE; rom[1266]=8'hFE; rom[1267]=8'hFE; rom[1268]=8'hFE; rom[1269]=8'hFE; rom[1270]=8'hFE; rom[1271]=8'hFE; rom[1272]=8'hFE; rom[1273]=8'hFE; rom[1274]=8'hFE; rom[1275]=8'hFE; rom[1276]=8'hFE; rom[1277]=8'hFE; rom[1278]=8'hFE; rom[1279]=8'hFE;
        rom[1280]=8'h00; rom[1281]=8'h00; rom[1282]=8'h00; rom[1283]=8'h00; rom[1284]=8'h00; rom[1285]=8'h00; rom[1286]=8'h00; rom[1287]=8'h00; rom[1288]=8'h00; rom[1289]=8'h00; rom[1290]=8'h00; rom[1291]=8'h00; rom[1292]=8'h05; rom[1293]=8'h05; rom[1294]=8'h05; rom[1295]=8'h05;
        rom[1296]=8'h05; rom[1297]=8'h05; rom[1298]=8'h05; rom[1299]=8'h05; rom[1300]=8'h0B; rom[1301]=8'h0B; rom[1302]=8'h0B; rom[1303]=8'h0B; rom[1304]=8'h0B; rom[1305]=8'h0B; rom[1306]=8'h10; rom[1307]=8'h10; rom[1308]=8'h10; rom[1309]=8'h10; rom[1310]=8'h15; rom[1311]=8'h15;
        rom[1312]=8'h15; rom[1313]=8'h15; rom[1314]=8'h1A; rom[1315]=8'h1A; rom[1316]=8'h1A; rom[1317]=8'h1A; rom[1318]=8'h1F; rom[1319]=8'h1F; rom[1320]=8'h1F; rom[1321]=8'h24; rom[1322]=8'h24; rom[1323]=8'h24; rom[1324]=8'h29; rom[1325]=8'h29; rom[1326]=8'h29; rom[1327]=8'h2D;
        rom[1328]=8'h2D; rom[1329]=8'h2D; rom[1330]=8'h32; rom[1331]=8'h32; rom[1332]=8'h36; rom[1333]=8'h36; rom[1334]=8'h36; rom[1335]=8'h3A; rom[1336]=8'h3A; rom[1337]=8'h3F; rom[1338]=8'h3F; rom[1339]=8'h43; rom[1340]=8'h43; rom[1341]=8'h47; rom[1342]=8'h47; rom[1343]=8'h4B;
        rom[1344]=8'h4B; rom[1345]=8'h4F; rom[1346]=8'h4F; rom[1347]=8'h52; rom[1348]=8'h52; rom[1349]=8'h56; rom[1350]=8'h56; rom[1351]=8'h5A; rom[1352]=8'h5A; rom[1353]=8'h5D; rom[1354]=8'h5D; rom[1355]=8'h61; rom[1356]=8'h64; rom[1357]=8'h64; rom[1358]=8'h67; rom[1359]=8'h67;
        rom[1360]=8'h6B; rom[1361]=8'h6E; rom[1362]=8'h6E; rom[1363]=8'h71; rom[1364]=8'h74; rom[1365]=8'h74; rom[1366]=8'h77; rom[1367]=8'h7A; rom[1368]=8'h7A; rom[1369]=8'h7D; rom[1370]=8'h80; rom[1371]=8'h80; rom[1372]=8'h82; rom[1373]=8'h85; rom[1374]=8'h88; rom[1375]=8'h88;
        rom[1376]=8'h8A; rom[1377]=8'h8D; rom[1378]=8'h8F; rom[1379]=8'h8F; rom[1380]=8'h92; rom[1381]=8'h94; rom[1382]=8'h96; rom[1383]=8'h96; rom[1384]=8'h99; rom[1385]=8'h9B; rom[1386]=8'h9D; rom[1387]=8'h9F; rom[1388]=8'hA1; rom[1389]=8'hA1; rom[1390]=8'hA3; rom[1391]=8'hA5;
        rom[1392]=8'hA7; rom[1393]=8'hA9; rom[1394]=8'hAB; rom[1395]=8'hAD; rom[1396]=8'hAE; rom[1397]=8'hAE; rom[1398]=8'hB0; rom[1399]=8'hB2; rom[1400]=8'hB3; rom[1401]=8'hB5; rom[1402]=8'hB7; rom[1403]=8'hB8; rom[1404]=8'hBA; rom[1405]=8'hBB; rom[1406]=8'hBD; rom[1407]=8'hBE;
        rom[1408]=8'hC0; rom[1409]=8'hC1; rom[1410]=8'hC2; rom[1411]=8'hC4; rom[1412]=8'hC5; rom[1413]=8'hC6; rom[1414]=8'hC7; rom[1415]=8'hC9; rom[1416]=8'hCA; rom[1417]=8'hCB; rom[1418]=8'hCC; rom[1419]=8'hCD; rom[1420]=8'hCF; rom[1421]=8'hD0; rom[1422]=8'hD1; rom[1423]=8'hD2;
        rom[1424]=8'hD3; rom[1425]=8'hD4; rom[1426]=8'hD5; rom[1427]=8'hD6; rom[1428]=8'hD8; rom[1429]=8'hD9; rom[1430]=8'hD9; rom[1431]=8'hDA; rom[1432]=8'hDB; rom[1433]=8'hDC; rom[1434]=8'hDD; rom[1435]=8'hDE; rom[1436]=8'hDF; rom[1437]=8'hE0; rom[1438]=8'hE1; rom[1439]=8'hE2;
        rom[1440]=8'hE2; rom[1441]=8'hE3; rom[1442]=8'hE4; rom[1443]=8'hE5; rom[1444]=8'hE5; rom[1445]=8'hE6; rom[1446]=8'hE7; rom[1447]=8'hE7; rom[1448]=8'hE8; rom[1449]=8'hE9; rom[1450]=8'hE9; rom[1451]=8'hEA; rom[1452]=8'hEB; rom[1453]=8'hEB; rom[1454]=8'hEC; rom[1455]=8'hEC;
        rom[1456]=8'hED; rom[1457]=8'hED; rom[1458]=8'hEE; rom[1459]=8'hEE; rom[1460]=8'hEF; rom[1461]=8'hF0; rom[1462]=8'hF0; rom[1463]=8'hF1; rom[1464]=8'hF1; rom[1465]=8'hF1; rom[1466]=8'hF2; rom[1467]=8'hF2; rom[1468]=8'hF3; rom[1469]=8'hF3; rom[1470]=8'hF3; rom[1471]=8'hF4;
        rom[1472]=8'hF4; rom[1473]=8'hF5; rom[1474]=8'hF5; rom[1475]=8'hF5; rom[1476]=8'hF6; rom[1477]=8'hF6; rom[1478]=8'hF6; rom[1479]=8'hF7; rom[1480]=8'hF7; rom[1481]=8'hF7; rom[1482]=8'hF7; rom[1483]=8'hF8; rom[1484]=8'hF8; rom[1485]=8'hF8; rom[1486]=8'hF8; rom[1487]=8'hF9;
        rom[1488]=8'hF9; rom[1489]=8'hF9; rom[1490]=8'hF9; rom[1491]=8'hFA; rom[1492]=8'hFA; rom[1493]=8'hFA; rom[1494]=8'hFA; rom[1495]=8'hFA; rom[1496]=8'hFB; rom[1497]=8'hFB; rom[1498]=8'hFB; rom[1499]=8'hFB; rom[1500]=8'hFB; rom[1501]=8'hFB; rom[1502]=8'hFC; rom[1503]=8'hFC;
        rom[1504]=8'hFC; rom[1505]=8'hFC; rom[1506]=8'hFC; rom[1507]=8'hFC; rom[1508]=8'hFC; rom[1509]=8'hFC; rom[1510]=8'hFD; rom[1511]=8'hFD; rom[1512]=8'hFD; rom[1513]=8'hFD; rom[1514]=8'hFD; rom[1515]=8'hFD; rom[1516]=8'hFD; rom[1517]=8'hFD; rom[1518]=8'hFD; rom[1519]=8'hFD;
        rom[1520]=8'hFE; rom[1521]=8'hFE; rom[1522]=8'hFE; rom[1523]=8'hFE; rom[1524]=8'hFE; rom[1525]=8'hFE; rom[1526]=8'hFE; rom[1527]=8'hFE; rom[1528]=8'hFE; rom[1529]=8'hFE; rom[1530]=8'hFE; rom[1531]=8'hFE; rom[1532]=8'hFE; rom[1533]=8'hFE; rom[1534]=8'hFE; rom[1535]=8'hFE;
        rom[1536]=8'h01; rom[1537]=8'h01; rom[1538]=8'h01; rom[1539]=8'h01; rom[1540]=8'h01; rom[1541]=8'h01; rom[1542]=8'h01; rom[1543]=8'h01; rom[1544]=8'h01; rom[1545]=8'h01; rom[1546]=8'h01; rom[1547]=8'h01; rom[1548]=8'h01; rom[1549]=8'h01; rom[1550]=8'h01; rom[1551]=8'h01;
        rom[1552]=8'h01; rom[1553]=8'h01; rom[1554]=8'h01; rom[1555]=8'h01; rom[1556]=8'h01; rom[1557]=8'h01; rom[1558]=8'h01; rom[1559]=8'h01; rom[1560]=8'h01; rom[1561]=8'h01; rom[1562]=8'h01; rom[1563]=8'h01; rom[1564]=8'h01; rom[1565]=8'h01; rom[1566]=8'h01; rom[1567]=8'h01;
        rom[1568]=8'h01; rom[1569]=8'h02; rom[1570]=8'h02; rom[1571]=8'h02; rom[1572]=8'h02; rom[1573]=8'h02; rom[1574]=8'h02; rom[1575]=8'h02; rom[1576]=8'h02; rom[1577]=8'h02; rom[1578]=8'h02; rom[1579]=8'h02; rom[1580]=8'h02; rom[1581]=8'h02; rom[1582]=8'h02; rom[1583]=8'h02;
        rom[1584]=8'h02; rom[1585]=8'h02; rom[1586]=8'h02; rom[1587]=8'h03; rom[1588]=8'h03; rom[1589]=8'h03; rom[1590]=8'h03; rom[1591]=8'h03; rom[1592]=8'h03; rom[1593]=8'h03; rom[1594]=8'h03; rom[1595]=8'h03; rom[1596]=8'h03; rom[1597]=8'h03; rom[1598]=8'h03; rom[1599]=8'h03;
        rom[1600]=8'h03; rom[1601]=8'h04; rom[1602]=8'h04; rom[1603]=8'h04; rom[1604]=8'h04; rom[1605]=8'h04; rom[1606]=8'h04; rom[1607]=8'h04; rom[1608]=8'h04; rom[1609]=8'h04; rom[1610]=8'h04; rom[1611]=8'h05; rom[1612]=8'h05; rom[1613]=8'h05; rom[1614]=8'h05; rom[1615]=8'h05;
        rom[1616]=8'h05; rom[1617]=8'h05; rom[1618]=8'h05; rom[1619]=8'h06; rom[1620]=8'h06; rom[1621]=8'h06; rom[1622]=8'h06; rom[1623]=8'h06; rom[1624]=8'h06; rom[1625]=8'h06; rom[1626]=8'h07; rom[1627]=8'h07; rom[1628]=8'h07; rom[1629]=8'h07; rom[1630]=8'h07; rom[1631]=8'h07;
        rom[1632]=8'h07; rom[1633]=8'h08; rom[1634]=8'h08; rom[1635]=8'h08; rom[1636]=8'h08; rom[1637]=8'h08; rom[1638]=8'h09; rom[1639]=8'h09; rom[1640]=8'h09; rom[1641]=8'h09; rom[1642]=8'h09; rom[1643]=8'h0A; rom[1644]=8'h0A; rom[1645]=8'h0A; rom[1646]=8'h0A; rom[1647]=8'h0B;
        rom[1648]=8'h0B; rom[1649]=8'h0B; rom[1650]=8'h0B; rom[1651]=8'h0C; rom[1652]=8'h0C; rom[1653]=8'h0C; rom[1654]=8'h0C; rom[1655]=8'h0D; rom[1656]=8'h0D; rom[1657]=8'h0D; rom[1658]=8'h0E; rom[1659]=8'h0E; rom[1660]=8'h0E; rom[1661]=8'h0E; rom[1662]=8'h0F; rom[1663]=8'h0F;
        rom[1664]=8'h0F; rom[1665]=8'h10; rom[1666]=8'h10; rom[1667]=8'h11; rom[1668]=8'h11; rom[1669]=8'h11; rom[1670]=8'h12; rom[1671]=8'h12; rom[1672]=8'h13; rom[1673]=8'h13; rom[1674]=8'h13; rom[1675]=8'h14; rom[1676]=8'h14; rom[1677]=8'h15; rom[1678]=8'h15; rom[1679]=8'h16;
        rom[1680]=8'h16; rom[1681]=8'h17; rom[1682]=8'h17; rom[1683]=8'h18; rom[1684]=8'h18; rom[1685]=8'h19; rom[1686]=8'h19; rom[1687]=8'h1A; rom[1688]=8'h1A; rom[1689]=8'h1B; rom[1690]=8'h1C; rom[1691]=8'h1C; rom[1692]=8'h1D; rom[1693]=8'h1D; rom[1694]=8'h1E; rom[1695]=8'h1F;
        rom[1696]=8'h1F; rom[1697]=8'h20; rom[1698]=8'h21; rom[1699]=8'h22; rom[1700]=8'h22; rom[1701]=8'h23; rom[1702]=8'h24; rom[1703]=8'h25; rom[1704]=8'h26; rom[1705]=8'h26; rom[1706]=8'h27; rom[1707]=8'h28; rom[1708]=8'h29; rom[1709]=8'h2A; rom[1710]=8'h2B; rom[1711]=8'h2C;
        rom[1712]=8'h2D; rom[1713]=8'h2E; rom[1714]=8'h2F; rom[1715]=8'h30; rom[1716]=8'h31; rom[1717]=8'h32; rom[1718]=8'h33; rom[1719]=8'h34; rom[1720]=8'h35; rom[1721]=8'h36; rom[1722]=8'h38; rom[1723]=8'h39; rom[1724]=8'h3A; rom[1725]=8'h3B; rom[1726]=8'h3D; rom[1727]=8'h3E;
        rom[1728]=8'h3F; rom[1729]=8'h41; rom[1730]=8'h42; rom[1731]=8'h44; rom[1732]=8'h45; rom[1733]=8'h47; rom[1734]=8'h48; rom[1735]=8'h4A; rom[1736]=8'h4C; rom[1737]=8'h4D; rom[1738]=8'h4F; rom[1739]=8'h51; rom[1740]=8'h52; rom[1741]=8'h54; rom[1742]=8'h56; rom[1743]=8'h58;
        rom[1744]=8'h5A; rom[1745]=8'h5C; rom[1746]=8'h5E; rom[1747]=8'h60; rom[1748]=8'h62; rom[1749]=8'h64; rom[1750]=8'h66; rom[1751]=8'h69; rom[1752]=8'h6B; rom[1753]=8'h6D; rom[1754]=8'h70; rom[1755]=8'h72; rom[1756]=8'h75; rom[1757]=8'h77; rom[1758]=8'h7A; rom[1759]=8'h7D;
        rom[1760]=8'h7F; rom[1761]=8'h82; rom[1762]=8'h85; rom[1763]=8'h88; rom[1764]=8'h8B; rom[1765]=8'h8E; rom[1766]=8'h91; rom[1767]=8'h94; rom[1768]=8'h98; rom[1769]=8'h9B; rom[1770]=8'h9E; rom[1771]=8'hA2; rom[1772]=8'hA5; rom[1773]=8'hA9; rom[1774]=8'hAD; rom[1775]=8'hB0;
        rom[1776]=8'hB4; rom[1777]=8'hB8; rom[1778]=8'hBC; rom[1779]=8'hC0; rom[1780]=8'hC5; rom[1781]=8'hC9; rom[1782]=8'hCD; rom[1783]=8'hD2; rom[1784]=8'hD6; rom[1785]=8'hDB; rom[1786]=8'hE0; rom[1787]=8'hE5; rom[1788]=8'hEA; rom[1789]=8'hEF; rom[1790]=8'hF4; rom[1791]=8'hFA;
        rom[1792]=8'h01; rom[1793]=8'h01; rom[1794]=8'h01; rom[1795]=8'h01; rom[1796]=8'h01; rom[1797]=8'h01; rom[1798]=8'h01; rom[1799]=8'h01; rom[1800]=8'h01; rom[1801]=8'h01; rom[1802]=8'h01; rom[1803]=8'h01; rom[1804]=8'h01; rom[1805]=8'h01; rom[1806]=8'h01; rom[1807]=8'h01;
        rom[1808]=8'h01; rom[1809]=8'h02; rom[1810]=8'h02; rom[1811]=8'h02; rom[1812]=8'h02; rom[1813]=8'h02; rom[1814]=8'h02; rom[1815]=8'h02; rom[1816]=8'h02; rom[1817]=8'h02; rom[1818]=8'h02; rom[1819]=8'h03; rom[1820]=8'h03; rom[1821]=8'h03; rom[1822]=8'h03; rom[1823]=8'h03;
        rom[1824]=8'h03; rom[1825]=8'h03; rom[1826]=8'h03; rom[1827]=8'h04; rom[1828]=8'h04; rom[1829]=8'h04; rom[1830]=8'h04; rom[1831]=8'h04; rom[1832]=8'h04; rom[1833]=8'h05; rom[1834]=8'h05; rom[1835]=8'h05; rom[1836]=8'h05; rom[1837]=8'h05; rom[1838]=8'h06; rom[1839]=8'h06;
        rom[1840]=8'h06; rom[1841]=8'h06; rom[1842]=8'h07; rom[1843]=8'h07; rom[1844]=8'h07; rom[1845]=8'h07; rom[1846]=8'h08; rom[1847]=8'h08; rom[1848]=8'h08; rom[1849]=8'h08; rom[1850]=8'h09; rom[1851]=8'h09; rom[1852]=8'h09; rom[1853]=8'h0A; rom[1854]=8'h0A; rom[1855]=8'h0A;
        rom[1856]=8'h0B; rom[1857]=8'h0B; rom[1858]=8'h0C; rom[1859]=8'h0C; rom[1860]=8'h0C; rom[1861]=8'h0D; rom[1862]=8'h0D; rom[1863]=8'h0E; rom[1864]=8'h0E; rom[1865]=8'h0E; rom[1866]=8'h0F; rom[1867]=8'h0F; rom[1868]=8'h10; rom[1869]=8'h11; rom[1870]=8'h11; rom[1871]=8'h12;
        rom[1872]=8'h12; rom[1873]=8'h13; rom[1874]=8'h13; rom[1875]=8'h14; rom[1876]=8'h14; rom[1877]=8'h15; rom[1878]=8'h16; rom[1879]=8'h16; rom[1880]=8'h17; rom[1881]=8'h18; rom[1882]=8'h18; rom[1883]=8'h19; rom[1884]=8'h1A; rom[1885]=8'h1A; rom[1886]=8'h1B; rom[1887]=8'h1C;
        rom[1888]=8'h1D; rom[1889]=8'h1D; rom[1890]=8'h1E; rom[1891]=8'h1F; rom[1892]=8'h20; rom[1893]=8'h21; rom[1894]=8'h22; rom[1895]=8'h23; rom[1896]=8'h24; rom[1897]=8'h25; rom[1898]=8'h26; rom[1899]=8'h26; rom[1900]=8'h27; rom[1901]=8'h29; rom[1902]=8'h2A; rom[1903]=8'h2B;
        rom[1904]=8'h2C; rom[1905]=8'h2D; rom[1906]=8'h2E; rom[1907]=8'h2F; rom[1908]=8'h30; rom[1909]=8'h32; rom[1910]=8'h33; rom[1911]=8'h34; rom[1912]=8'h35; rom[1913]=8'h36; rom[1914]=8'h38; rom[1915]=8'h39; rom[1916]=8'h3A; rom[1917]=8'h3B; rom[1918]=8'h3D; rom[1919]=8'h3E;
        rom[1920]=8'h3F; rom[1921]=8'h41; rom[1922]=8'h42; rom[1923]=8'h44; rom[1924]=8'h45; rom[1925]=8'h47; rom[1926]=8'h48; rom[1927]=8'h4A; rom[1928]=8'h4C; rom[1929]=8'h4D; rom[1930]=8'h4F; rom[1931]=8'h51; rom[1932]=8'h51; rom[1933]=8'h52; rom[1934]=8'h54; rom[1935]=8'h56;
        rom[1936]=8'h58; rom[1937]=8'h5A; rom[1938]=8'h5C; rom[1939]=8'h5E; rom[1940]=8'h5E; rom[1941]=8'h60; rom[1942]=8'h62; rom[1943]=8'h64; rom[1944]=8'h66; rom[1945]=8'h69; rom[1946]=8'h69; rom[1947]=8'h6B; rom[1948]=8'h6D; rom[1949]=8'h70; rom[1950]=8'h70; rom[1951]=8'h72;
        rom[1952]=8'h75; rom[1953]=8'h77; rom[1954]=8'h77; rom[1955]=8'h7A; rom[1956]=8'h7D; rom[1957]=8'h7F; rom[1958]=8'h7F; rom[1959]=8'h82; rom[1960]=8'h85; rom[1961]=8'h85; rom[1962]=8'h88; rom[1963]=8'h8B; rom[1964]=8'h8B; rom[1965]=8'h8E; rom[1966]=8'h91; rom[1967]=8'h91;
        rom[1968]=8'h94; rom[1969]=8'h98; rom[1970]=8'h98; rom[1971]=8'h9B; rom[1972]=8'h9B; rom[1973]=8'h9E; rom[1974]=8'hA2; rom[1975]=8'hA2; rom[1976]=8'hA5; rom[1977]=8'hA5; rom[1978]=8'hA9; rom[1979]=8'hA9; rom[1980]=8'hAD; rom[1981]=8'hAD; rom[1982]=8'hB0; rom[1983]=8'hB0;
        rom[1984]=8'hB4; rom[1985]=8'hB4; rom[1986]=8'hB8; rom[1987]=8'hB8; rom[1988]=8'hBC; rom[1989]=8'hBC; rom[1990]=8'hC0; rom[1991]=8'hC0; rom[1992]=8'hC5; rom[1993]=8'hC5; rom[1994]=8'hC9; rom[1995]=8'hC9; rom[1996]=8'hC9; rom[1997]=8'hCD; rom[1998]=8'hCD; rom[1999]=8'hD2;
        rom[2000]=8'hD2; rom[2001]=8'hD2; rom[2002]=8'hD6; rom[2003]=8'hD6; rom[2004]=8'hD6; rom[2005]=8'hDB; rom[2006]=8'hDB; rom[2007]=8'hDB; rom[2008]=8'hE0; rom[2009]=8'hE0; rom[2010]=8'hE0; rom[2011]=8'hE5; rom[2012]=8'hE5; rom[2013]=8'hE5; rom[2014]=8'hE5; rom[2015]=8'hEA;
        rom[2016]=8'hEA; rom[2017]=8'hEA; rom[2018]=8'hEA; rom[2019]=8'hEF; rom[2020]=8'hEF; rom[2021]=8'hEF; rom[2022]=8'hEF; rom[2023]=8'hF4; rom[2024]=8'hF4; rom[2025]=8'hF4; rom[2026]=8'hF4; rom[2027]=8'hF4; rom[2028]=8'hF4; rom[2029]=8'hFA; rom[2030]=8'hFA; rom[2031]=8'hFA;
        rom[2032]=8'hFA; rom[2033]=8'hFA; rom[2034]=8'hFA; rom[2035]=8'hFA; rom[2036]=8'hFA; rom[2037]=8'hFF; rom[2038]=8'hFF; rom[2039]=8'hFF; rom[2040]=8'hFF; rom[2041]=8'hFF; rom[2042]=8'hFF; rom[2043]=8'hFF; rom[2044]=8'hFF; rom[2045]=8'hFF; rom[2046]=8'hFF; rom[2047]=8'hFF;
    end
    always_ff @(posedge clk) begin
        if (en) rdata <= rom[addr];
    end
endmodule

module flipper_gx_tev (
    input  logic        clk,
    input  logic        rst_n,

    // BP Register Write Bus (from flipper_gx_cp)
    input  logic        bp_we,
    input  logic [7:0]  bp_reg,
    input  logic [23:0] bp_val,

    // Pixel Evaluation Handshake (from flipper_gx_efb rasterizer)
    input  logic        pix_valid,
    output logic        pix_ready,
    input  logic [7:0]  ras_r,  ras_g,  ras_b,  ras_a,   // COLOR0A0 (RAS0)
    input  logic [7:0]  ras1_r, ras1_g, ras1_b, ras1_a,  // COLOR1A1 (RAS1)
    input  logic [7:0][23:0] pix_u_texel,                // Q20.4 texel U0..U7 (signed 24-bit)
    input  logic [7:0][23:0] pix_v_texel,                // Q20.4 texel V0..V7 (signed 24-bit)
    input  logic [7:0][3:0]  pix_lod = '0,               // Coarse mipmap LOD per texcoord [0..10]
    input  logic [23:0] pix_z,                           // 24-bit depth for GX Fog
    output logic        out_valid,
    output logic        out_alpha_pass,
    output logic [7:0]  out_r, out_g, out_b, out_a,
    output logic [23:0] out_ztex,

    // Per-stage Texture Fetch Interface (to flipper_gx_tex, Q20.4 sub-texel coords)
    output logic        tex_req_valid,
    input  logic        tex_req_ready = 1'b1,
    output logic [2:0]  tex_req_map,
    output logic signed [23:0] tex_req_u,
    output logic signed [23:0] tex_req_v,
    output logic [3:0]  tex_req_lod,
    input  logic        tex_resp_valid,
    input  logic [7:0]  tex_resp_r, tex_resp_g, tex_resp_b, tex_resp_a,
    output logic [3:0]  dbg_tev_st
);

    // -------------------------------------------------------------------------
    // TEV + INDTEX + GX Fog BP Register Storage
    // -------------------------------------------------------------------------
    logic [3:0]  num_stages_m1;           // BP_GENMODE[13:10] (0..15 -> 1..16 stages)
    logic [2:0]  num_ind_stages;          // BP_GENMODE[18:16] (0..4 indirect texture stages)
    logic [23:0] tev_color_env [0:15];    // BP 0xC0, 0xC2, ... 0xDE
    logic [23:0] tev_alpha_env [0:15];    // BP 0xC1, 0xC3, ... 0xDF
    logic [23:0] tev_order     [0:7];     // BP 0x28..0x2F (RAS1_TREF, 2 stages per reg)
    logic [23:0] tev_ksel      [0:7];     // BP 0xF6..0xFD (2 stages per reg + 4 swap tables)
    logic [23:0] bp_alpha_test;           // BP 0xF3
    logic [23:0] bp_ztex0;                // BP 0xF4: ZTex 24-bit bias
    logic [1:0]  bp_ztex_type;            // BP 0xF5[1:0]: 0=Z8, 1=Z16, 2=Z24

    // Indirect Texture (INDTEX) BP Registers
    logic signed [10:0] ind_ma [0:2], ind_mb [0:2];
    logic signed [10:0] ind_mc [0:2], ind_md [0:2];
    logic signed [10:0] ind_me [0:2], ind_mf [0:2];
    logic [5:0]         ind_scale [0:2];  // 6-bit scale biased by 17
    logic [23:0]        ind_cmd   [0:15]; // BP 0x10..0x1F
    logic [23:0]        ras1_ss0;         // BP 0x25
    logic [23:0]        ras1_ss1;         // BP 0x26
    logic [23:0]        ras1_iref;        // BP 0x27

    // GX Fog BP Registers (BP 0xEE..0xF2)
    logic [23:0] bp_fog_p0; // 0xEE: A (20-bit float: [19]=sign, [18:11]=exp, [10:0]=mant)
    logic [23:0] bp_fog_p1; // 0xEF: B_mag (24-bit)
    logic [23:0] bp_fog_p2; // 0xF0: B_shift ([4:0])
    logic [23:0] bp_fog_p3; // 0xF1: C (20-bit float), [20]=proj (0=persp,1=ortho), [23:21]=fsel
    logic [23:0] bp_fog_col;// 0xF2: {R[23:16], G[15:8], B[7:0]}
    logic signed [15:0] fog_c_q8; // TEV-4: Precomputed on BP 0xF1 write

    // Fog helper: convert 20-bit Flipper float {sign[19], exp[18:11], mant[10:0]} * 2^8 to signed Q8
    function automatic logic signed [15:0] fog_c_to_q8(input logic [19:0] f20);
        logic [11:0] m;
        logic signed [9:0] sh;
        logic [15:0] mag;
        begin
            if (f20[18:11] == 8'd0) begin
                fog_c_to_q8 = 16'sd0;
            end else begin
                m  = {1'b1, f20[10:0]};
                sh = $signed({2'b00, f20[18:11]}) - 10'sd130;
                if (sh >= 10'sd0)
                    mag = (sh > 10'sd4) ? 16'd32767 : ({4'd0, m} << sh[3:0]);
                else
                    mag = ((-sh) > 10'sd12) ? 16'd0 : ({4'd0, m} >> (-sh));
                fog_c_to_q8 = f20[19] ? -$signed(mag) : $signed(mag);
            end
        end
    endfunction

    // 4 TEV Color Registers (CPrev=0, C0=1, C1=2, C2=3) + 4 Konst Colors (K0..K3)
    logic signed [11:0] creg_init_r [0:3], creg_init_g [0:3], creg_init_b [0:3], creg_init_a [0:3];
    logic [7:0]         kreg_r      [0:3], kreg_g      [0:3], kreg_b      [0:3], kreg_a      [0:3];

    integer idx;
    wire [1:0] r_sel = bp_reg[2:1];
    wire       is_konst = bp_val[23];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            num_stages_m1  <= 4'd0;
            num_ind_stages <= 3'd0;
            for (idx = 0; idx < 16; idx = idx + 1) begin
                tev_color_env[idx] <= 24'h08FFFA;
                tev_alpha_env[idx] <= 24'h08FFD0;
                ind_cmd[idx]       <= 24'd0;
            end
            for (idx = 0; idx < 8; idx = idx + 1) begin
                tev_order[idx] <= 24'd0;
                tev_ksel[idx]  <= idx[0] ? 24'h00000E : 24'h000004;
            end
            for (idx = 0; idx < 3; idx = idx + 1) begin
                ind_ma[idx] <= 11'sd0; ind_mb[idx] <= 11'sd0;
                ind_mc[idx] <= 11'sd0; ind_md[idx] <= 11'sd0;
                ind_me[idx] <= 11'sd0; ind_mf[idx] <= 11'sd0;
                ind_scale[idx] <= 6'd17;
            end
            ras1_ss0      <= 24'd0;
            ras1_ss1      <= 24'd0;
            ras1_iref     <= 24'd0;
            bp_fog_p0     <= 24'd0;
            bp_fog_p1     <= 24'd0;
            bp_fog_p2     <= 24'd1;
            bp_fog_p3     <= 24'd0; // fsel=0 (GX_FOG_NONE)
            bp_fog_col    <= 24'd0;
            fog_c_q8      <= 16'sd0;
            bp_alpha_test <= 24'h3F0000;
            bp_ztex0      <= 24'd0;
            bp_ztex_type  <= 2'd0;
            for (idx = 0; idx < 4; idx = idx + 1) begin
                creg_init_r[idx] <= 12'sd0; creg_init_g[idx] <= 12'sd0;
                creg_init_b[idx] <= 12'sd0; creg_init_a[idx] <= 12'sd255;
                kreg_r[idx]      <= 8'd255; kreg_g[idx]      <= 8'd255;
                kreg_b[idx]      <= 8'd255; kreg_a[idx]      <= 8'd255;
            end
        end else if (bp_we) begin
            if (bp_reg == 8'h00) begin
                num_stages_m1  <= bp_val[13:10];
                num_ind_stages <= bp_val[18:16];
            end else if (bp_reg >= 8'h06 && bp_reg <= 8'h0E) begin
                // IND_MTX0..2 (3 regs each: A/B, C/D, E/F + 2b scale each)
                case (bp_reg)
                    8'h06: begin ind_ma[0] <= $signed(bp_val[10:0]); ind_mb[0] <= $signed(bp_val[21:11]); ind_scale[0][1:0] <= bp_val[23:22]; end
                    8'h07: begin ind_mc[0] <= $signed(bp_val[10:0]); ind_md[0] <= $signed(bp_val[21:11]); ind_scale[0][3:2] <= bp_val[23:22]; end
                    8'h08: begin ind_me[0] <= $signed(bp_val[10:0]); ind_mf[0] <= $signed(bp_val[21:11]); ind_scale[0][5:4] <= bp_val[23:22]; end
                    8'h09: begin ind_ma[1] <= $signed(bp_val[10:0]); ind_mb[1] <= $signed(bp_val[21:11]); ind_scale[1][1:0] <= bp_val[23:22]; end
                    8'h0A: begin ind_mc[1] <= $signed(bp_val[10:0]); ind_md[1] <= $signed(bp_val[21:11]); ind_scale[1][3:2] <= bp_val[23:22]; end
                    8'h0B: begin ind_me[1] <= $signed(bp_val[10:0]); ind_mf[1] <= $signed(bp_val[21:11]); ind_scale[1][5:4] <= bp_val[23:22]; end
                    8'h0C: begin ind_ma[2] <= $signed(bp_val[10:0]); ind_mb[2] <= $signed(bp_val[21:11]); ind_scale[2][1:0] <= bp_val[23:22]; end
                    8'h0D: begin ind_mc[2] <= $signed(bp_val[10:0]); ind_md[2] <= $signed(bp_val[21:11]); ind_scale[2][3:2] <= bp_val[23:22]; end
                    8'h0E: begin ind_me[2] <= $signed(bp_val[10:0]); ind_mf[2] <= $signed(bp_val[21:11]); ind_scale[2][5:4] <= bp_val[23:22]; end
                    default: ;
                endcase
            end else if (bp_reg >= 8'h10 && bp_reg <= 8'h1F) begin
                ind_cmd[bp_reg[3:0]] <= bp_val;
            end else if (bp_reg == 8'h25) begin
                ras1_ss0 <= bp_val;
            end else if (bp_reg == 8'h26) begin
                ras1_ss1 <= bp_val;
            end else if (bp_reg == 8'h27) begin
                ras1_iref <= bp_val;
            end else if (bp_reg >= 8'h28 && bp_reg <= 8'h2F) begin
                tev_order[bp_reg[2:0]] <= bp_val;
            end else if (bp_reg >= 8'hC0 && bp_reg <= 8'hDF) begin
                if (bp_reg[0] == 1'b0)
                    tev_color_env[bp_reg[4:1]] <= bp_val;
                else
                    tev_alpha_env[bp_reg[4:1]] <= bp_val;
            end else if (bp_reg >= 8'hE0 && bp_reg <= 8'hE7) begin
                if (bp_reg[0] == 1'b0) begin
                    if (is_konst) begin
                        kreg_r[r_sel] <= bp_val[7:0];
                        kreg_a[r_sel] <= bp_val[19:12];
                    end else begin
                        creg_init_r[r_sel] <= {bp_val[10], bp_val[10:0]};
                        creg_init_a[r_sel] <= {bp_val[22], bp_val[22:12]};
                    end
                end else begin
                    if (is_konst) begin
                        kreg_b[r_sel] <= bp_val[7:0];
                        kreg_g[r_sel] <= bp_val[19:12];
                    end else begin
                        creg_init_b[r_sel] <= {bp_val[10], bp_val[10:0]};
                        creg_init_g[r_sel] <= {bp_val[22], bp_val[22:12]};
                    end
                end
            end else if (bp_reg == 8'hEE) begin
                bp_fog_p0 <= bp_val;
            end else if (bp_reg == 8'hEF) begin
                bp_fog_p1 <= bp_val;
            end else if (bp_reg == 8'hF0) begin
                bp_fog_p2 <= bp_val;
            end else if (bp_reg == 8'hF1) begin
                bp_fog_p3 <= bp_val;
                fog_c_q8  <= fog_c_to_q8(bp_val[19:0]);
            end else if (bp_reg == 8'hF2) begin
                bp_fog_col <= bp_val;
            end else if (bp_reg == 8'hF3) begin
                bp_alpha_test <= bp_val;
            end else if (bp_reg == 8'hF4) begin
                bp_ztex0 <= bp_val;
            end else if (bp_reg == 8'hF5) begin
                bp_ztex_type <= bp_val[1:0];
            end else if (bp_reg >= 8'hF6 && bp_reg <= 8'hFD) begin
                tev_ksel[bp_reg[2:0] - 3'd6] <= bp_val;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Helper Functions
    // -------------------------------------------------------------------------
    function automatic logic [7:0] clamp8_s12(input logic signed [11:0] v);
        if (v < 12'sd0)        clamp8_s12 = 8'd0;
        else if (v > 12'sd255) clamp8_s12 = 8'd255;
        else                   clamp8_s12 = v[7:0];
    endfunction

    // TEV-2: Single-multiply bit-exact fog blend: c + ((fc - c) * f + 128) >> 8
    function automatic logic [7:0] fog_blend8(input logic [7:0] c, input logic [7:0] fc, input logic [7:0] f);
        logic signed [17:0] diff, prod, res;
        begin
            diff = $signed({10'd0, fc}) - $signed({10'd0, c});
            prod = diff * $signed({10'd0, f});
            res  = $signed({2'b00, c, 8'h80}) + prod;
            fog_blend8 = res[15:8];
        end
    endfunction

    // Stage 1 helper: pure DSP48E2 blend multiply-add (+128 folded into 8'h80, registered into PREG in ALU1!)
    function automatic logic signed [18:0] tev_blend_raw(
        input logic [7:0] a,
        input logic [7:0] b,
        input logic [7:0] c
    );
        logic [8:0]         c256;
        logic signed [9:0]  ba_diff;
        (* use_dsp = "yes" *) logic signed [18:0] blend_mul;
        begin
            c256          = {1'b0, c} + {8'd0, c[7]};
            ba_diff       = $signed({2'b00, b}) - $signed({2'b00, a});
            blend_mul     = $signed({1'b0, c256}) * ba_diff;
            tev_blend_raw = $signed({3'b000, a, 8'h80}) + blend_mul;
        end
    endfunction

    // Stage 2 helper: post-DSP add/sub, bias, scale, clamp
    function automatic logic signed [11:0] tev_stage_finish(
        input logic [7:0]         bterm,
        input logic signed [11:0] d,
        input logic               op_sub,
        input logic [1:0]         bias_m,
        input logic [1:0]         scale_m,
        input logic               do_clamp
    );
        logic signed [13:0] term, sum_v, scaled, bias_v;
        begin
            term = $signed({6'd0, bterm});
            case (bias_m)
                2'd1:    bias_v =  14'sd128;
                2'd2:    bias_v = -14'sd128;
                default: bias_v =  14'sd0;
            endcase
            sum_v = $signed({{2{d[11]}}, d}) + (op_sub ? -term : term) + bias_v;
            case (scale_m)
                2'd1:    scaled = sum_v <<< 1;
                2'd2:    scaled = sum_v <<< 2;
                2'd3:    scaled = sum_v >>> 1;
                default: scaled = sum_v;
            endcase
            if (do_clamp) begin
                if (scaled < 14'sd0)        tev_stage_finish = 12'sd0;
                else if (scaled > 14'sd255) tev_stage_finish = 12'sd255;
                else                        tev_stage_finish = scaled[11:0];
            end else begin
                if (scaled < -14'sd1024)    tev_stage_finish = -12'sd1024;
                else if (scaled > 14'sd1023) tev_stage_finish = 12'sd1023;
                else                        tev_stage_finish = scaled[11:0];
            end
        end
    endfunction

    function automatic logic alpha_cmp(input logic [2:0] fn, input logic [7:0] a, input logic [7:0] ref_v);
        case (fn)
            3'd0: alpha_cmp = 1'b0;
            3'd1: alpha_cmp = (a <  ref_v);
            3'd2: alpha_cmp = (a == ref_v);
            3'd3: alpha_cmp = (a <= ref_v);
            3'd4: alpha_cmp = (a >  ref_v);
            3'd5: alpha_cmp = (a != ref_v);
            3'd6: alpha_cmp = (a >= ref_v);
            3'd7: alpha_cmp = 1'b1;
        endcase
    endfunction

    // Batch 11a: Masked 2-Half Static Priority Tree over 16 Contexts (ZERO variable rotate/add -> ~3 LUT lvls!)
    // Returns {valid, cid[3:0]}
    function automatic logic [3:0] first_set16(input logic [15:0] r);
        logic [3:0] gv;
        logic [1:0] gs0, gs1, gs2, gs3, grp, lo;
        begin
            gv[0] = |r[3:0];
            gv[1] = |r[7:4];
            gv[2] = |r[11:8];
            gv[3] = |r[15:12];
            gs0   = r[0]  ? 2'd0 : r[1]  ? 2'd1 : r[2]  ? 2'd2 : 2'd3;
            gs1   = r[4]  ? 2'd0 : r[5]  ? 2'd1 : r[6]  ? 2'd2 : 2'd3;
            gs2   = r[8]  ? 2'd0 : r[9]  ? 2'd1 : r[10] ? 2'd2 : 2'd3;
            gs3   = r[12] ? 2'd0 : r[13] ? 2'd1 : r[14] ? 2'd2 : 2'd3;
            if (gv[0])      begin grp = 2'd0; lo = gs0; end
            else if (gv[1]) begin grp = 2'd1; lo = gs1; end
            else if (gv[2]) begin grp = 2'd2; lo = gs2; end
            else            begin grp = 2'd3; lo = gs3; end
            first_set16 = {grp, lo};
        end
    endfunction

    function automatic logic [4:0] pick_oldest16_fast(input logic [15:0] req, input logic [15:0] mask_hi);
        logic [15:0] r_hi;
        logic        any_hi, any_lo;
        logic [3:0]  id_hi, id_lo;
        begin
            r_hi   = req & mask_hi;
            any_hi = |r_hi;
            any_lo = |req;
            id_hi  = first_set16(r_hi);
            id_lo  = first_set16(req);
            pick_oldest16_fast = {any_lo, any_hi ? id_hi : id_lo};
        end
    endfunction

    // -------------------------------------------------------------------------
    // GX-V1: 16-Context Barrel-Threaded II=1 TEV + Full 16-Context Pipelined INDTEX
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        CS_FREE      = 4'd0,
        CS_NEED_IND  = 4'd1,
        CS_WAIT_IND  = 4'd2,
        CS_IND_MUL   = 4'd3,
        CS_IND_CALC  = 4'd4,
        CS_NEED_TEX  = 4'd5,
        CS_WAIT_TEX  = 4'd6,
        CS_READY_ALU = 4'd7,
        CS_IN_ALU    = 4'd8,
        CS_WAIT_FOG  = 4'd9,
        CS_DONE      = 4'd10
    } ctx_st_t;

    ctx_st_t     ctx_st          [0:15];
    logic [3:0]  ctx_stg         [0:15];
    logic        ctx_tex_valid   [0:15];
    logic [2:0]  ctx_tex_map     [0:15];
    logic [2:0]  ctx_tex_tc      [0:15];
    logic        ctx_tex_ind     [0:15];
    logic        ctx_fog_done    [0:15];
    logic [3:0]  ctx_c_wr        [0:15]; // Dirty bitmask per color reg [0..3] (enables 1W SDP LUTRAM!)
    logic [3:0]  ctx_a_wr        [0:15]; // Dirty bitmask per alpha reg [0..3]
    logic        ctx_ind_prev_v  [0:15]; // Valid bit for per-context ind_du_prev/dv_prev
    logic        ctx_ind_bump_v  [0:15]; // Valid bit for per-context ind_bump_a
    logic        ctx_use_ind_off [0:15]; // Set by IND2 -> consumed by next CS_NEED_TEX issue
    logic [3:0]  alloc_ptr, retire_ptr;

    // Batch 11a: Registered 16-bit arbiter state masks + thermometer retire_mask_hi (cuts 3-4 LUT lvls!)
    logic [15:0] ctx_need_tex_mask;
    logic [15:0] ctx_need_ind_mask;
    logic [15:0] ctx_ready_alu_mask;
    logic [15:0] ctx_ind_mul_mask;
    logic [15:0] retire_mask_hi;

    // GX-V2: Even (bank 0, cid[0]==0) / Odd (bank 1, cid[0]==1) 1R1W Distributed LUTRAMs for Dual-Issue TEV ALU!
    (* ram_style = "distributed" *) logic [31:0]        ctx_ras0_b      [0:1][0:7];
    (* ram_style = "distributed" *) logic [31:0]        ctx_ras1_b      [0:1][0:7];
    (* ram_style = "distributed" *) logic [31:0]        ctx_tex_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic [7:0][23:0]   ctx_u           [0:15];
    (* ram_style = "distributed" *) logic [7:0][23:0]   ctx_v           [0:15];
    (* ram_style = "distributed" *) logic [7:0][3:0]    ctx_lod         [0:15];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_cr0_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_cr1_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_cr2_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_cr3_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_cg0_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_cg1_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_cg2_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_cg3_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_cb0_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_cb1_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_cb2_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_cb3_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_ca0_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_ca1_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_ca2_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic signed [11:0] ctx_ca3_b       [0:1][0:7];
    (* ram_style = "distributed" *) logic [7:0]         ctx_fog_q8      [0:15];
    (* ram_style = "distributed" *) logic [31:0]        ctx_out_rgba_b  [0:1][0:7];

    // Per-context INDTEX state in SDP Distributed LUTRAM (zero cross-context sharing!)
    (* ram_style = "distributed" *) logic signed [8:0]  ctx_ind_s       [0:15];
    (* ram_style = "distributed" *) logic signed [8:0]  ctx_ind_t       [0:15];
    (* ram_style = "distributed" *) logic signed [8:0]  ctx_ind_u       [0:15];
    (* ram_style = "distributed" *) logic signed [23:0] ctx_ind_du_prev [0:15];
    (* ram_style = "distributed" *) logic signed [23:0] ctx_ind_dv_prev [0:15];
    (* ram_style = "distributed" *) logic [7:0]         ctx_ind_bump_a_b[0:1][0:7];

    // In-order TEX request ID FIFO (32-deep, tracks which context owns each in-flight TEX lookup)
    logic [3:0]  tex_id_fifo   [0:31];
    logic        tex_ind_fifo  [0:31];
    logic [4:0]  tex_wr_ptr, tex_rd_ptr;

    // Pipeline stage valid/ID registers for TP1 (TEX Issue), ALU0B/ALU1/ALU2 and IND1/IND2
    logic        tp1_v;
    (* EQUIVALENT_REGISTER_REMOVAL = "NO", MAX_FANOUT = 32 *) logic [3:0] tp1_id;
    (* EQUIVALENT_REGISTER_REMOVAL = "NO", MAX_FANOUT = 32 *) logic [3:0] tp1_id_u;
    (* EQUIVALENT_REGISTER_REMOVAL = "NO", MAX_FANOUT = 32 *) logic [3:0] tp1_id_v;
    logic        tp1_is_ind, tp1_use_off_r, tp1_ind_prev_v;
    logic [3:0]  tp1_stg;

    // GX-V2: 2-Lane Even (0) / Odd (1) Dual-Issue ALU Pipeline Control
    logic [1:0]  alu0b_v, alu1_v, alu2_v;
    logic [3:0]  alu0_pick_id_l [0:1];
    logic [1:0]  alu0_pick_v_l;
    logic [3:0]  alu2_id_l      [0:1];
    logic [3:0]  alu2_stg_l     [0:1];
    logic [1:0]  alu2_cdst_l    [0:1];
    logic [1:0]  alu2_adst_l    [0:1];
    logic [3:0]  a2_nxt_stg_l   [0:1];
    logic [1:0]  a2_nxt_tex_en_l, a2_nxt_ind_act_l, a2_nxt_need_tx_l;

    logic        ind1_v, ind2_v;
    logic [3:0]  ind1_id, ind2_id;
    logic signed [8:0] ind1_s, ind1_t, ind1_u;
    logic [3:0]  ind1_imid, ind2_imid;
    logic [1:0]  ind2_m;
    logic        ind1_addprev, ind2_addprev;

    wire ind_mode_c = (num_ind_stages != 3'd0);
    wire fog_en_c   = (bp_fog_p3[23:21] != 3'd0);

    // GX-V1: Full 16-context streaming even when ind_mode_c == 1 (removed ind_mode_c serialization!)
    wire   in_can_acc = (ctx_st[alloc_ptr] == CS_FREE);
    assign pix_ready  = (ctx_st[alloc_ptr] == CS_FREE) && (!pix_valid || (ctx_st[alloc_ptr + 4'd1] == CS_FREE));
    wire   in_fire    = pix_valid && in_can_acc;

    // -------------------------------------------------------------------------
    // Helper: Stage Texture / Indirect Decode for any stage s
    // -------------------------------------------------------------------------
    function automatic logic stg_is_tex_en(input logic [3:0] s, input logic [23:0] o);
        stg_is_tex_en = s[0] ? o[18] : o[6];
    endfunction
    function automatic logic [2:0] stg_get_map(input logic [3:0] s, input logic [23:0] o);
        stg_get_map = s[0] ? o[14:12] : o[2:0];
    endfunction
    function automatic logic [2:0] stg_get_tc(input logic [3:0] s, input logic [23:0] o);
        stg_get_tc = s[0] ? o[17:15] : o[5:3];
    endfunction
    function automatic logic [2:0] stg_get_ras(input logic [3:0] s, input logic [23:0] o);
        stg_get_ras = s[0] ? o[21:19] : o[9:7];
    endfunction

    // Stage 0 ingress classification
    wire        s0_tex_en  = stg_is_tex_en(4'd0, tev_order[0]);
    wire [2:0]  s0_map     = stg_get_map(4'd0, tev_order[0]);
    wire [2:0]  s0_tc      = stg_get_tc(4'd0, tev_order[0]);
    wire [23:0] s0_ind_cmd = ind_cmd[0];
    wire        s0_ind_act = ind_mode_c && ({1'b0, s0_ind_cmd[1:0]} < num_ind_stages) &&
                             (s0_ind_cmd[12:9] != 4'd0 || s0_ind_cmd[8:7] != 2'd0);

    // -------------------------------------------------------------------------
    // 4-Stage II=1 Pipelined Fog Engine (reuses existing 2x RAMB18E2 + 2x DSP48E2)
    // -------------------------------------------------------------------------
    function automatic logic [4:0] clz24(input logic [23:0] v);
        logic [4:0] c;
        logic       found;
        integer     b;
        begin
            c     = 5'd24;
            found = 1'b0;
            for (b = 23; b >= 0; b = b - 1) begin
                if (!found && v[b]) begin
                    c     = 5'(23 - b);
                    found = 1'b1;
                end
            end
            clz24 = c;
        end
    endfunction

    wire [23:0]        fog_z_shifted_c = pix_z >> bp_fog_p2[4:0];
    wire signed [25:0] fog_denom_s_c   = $signed({2'b00, bp_fog_p1}) - $signed({2'b00, fog_z_shifted_c});
    wire [4:0]         fog_lz_c        = clz24(fog_denom_s_c[23:0]);
    wire [23:0]        fog_d_norm_c    = fog_denom_s_c[23:0] << fog_lz_c;

    logic        f1_v, f2_v, f3_v, f4_v;
    logic [3:0]  f1_id, f2_id, f3_id, f4_id;
    logic        f1_ortho, f2_ortho, f3_ortho;
    logic [1:0]  f1_spec,  f2_spec,  f3_spec;
    logic [4:0]  f1_lz,    f2_lz,    f3_lz;
    logic [7:0]  f1_d_frac;
    logic [7:0]  f2_ze_ortho, f3_ze_ortho, f4_ze_r;
    logic [15:0] fog_rcp16_r;
    wire  [23:0] fog_lut_q;
    wire  [7:0]  fog_factor_q8;
    (* use_dsp = "yes" *) logic [35:0] fog_ortho_prod;
    (* use_dsp = "yes" *) logic [27:0] fog_persp_prod;

    tev_rcp256_rom u_tev_rcp256_rom (
        .clk   (clk),
        .en    (in_fire && fog_en_c),
        .addr  (fog_d_norm_c[22:15]),
        .rdata (fog_lut_q)
    );

    tev_fog_curve_rom u_tev_fog_curve_rom (
        .clk   (clk),
        .en    (f3_v),
        .addr  ({bp_fog_p3[23:21], f3_ze_c}),
        .rdata (fog_factor_q8)
    );

    // Combinational Fog C (Q8) and Stage 1 / Stage 3 Ze calculation
    logic signed [15:0] fog_c_q8_c;
    logic [7:0]         f1_ortho_ze_c, f3_ze_c;
    always_comb begin
        logic signed [9:0]  c_sh, f_sh;
        logic signed [15:0] az_q8, ze_s;
        c_sh = 10'sd0; f_sh = 10'sd0; az_q8 = 16'sd0; ze_s = 16'sd0;

        if (bp_fog_p3[18:11] == 8'd0) begin
            fog_c_q8_c = 16'sd0;
        end else begin
            c_sh = $signed({2'b00, bp_fog_p3[18:11]}) - 10'sd130;
            if (c_sh >= 10'sd0)
                fog_c_q8_c = (c_sh > 10'sd12) ? 16'sd32767 : $signed(16'({4'd0, 1'b1, bp_fog_p3[10:0]} << c_sh[3:0]));
            else
                fog_c_q8_c = ((-c_sh) > 10'sd15) ? 16'sd0 : $signed(16'({4'd0, 1'b1, bp_fog_p3[10:0]} >> (-c_sh)));
            if (bp_fog_p3[19]) fog_c_q8_c = -fog_c_q8_c;
        end

        // Ortho Ze (evaluated in f1)
        if (f1_spec == 2'd2) begin
            az_q8 = 16'sd0;
        end else begin
            f_sh = $signed({2'b00, bp_fog_p0[18:11]}) - 10'sd134;
            if (f_sh >= 10'sd0)
                az_q8 = (f_sh > 10'sd10) ? 16'sd32767 : $signed(16'(fog_ortho_prod[35:20] << f_sh[3:0]));
            else
                az_q8 = ((-f_sh) > 10'sd16) ? 16'sd0 : $signed(16'(fog_ortho_prod[35:20] >> (-f_sh)));
            if (bp_fog_p0[19]) az_q8 = -az_q8;
        end
        ze_s = az_q8 - fog_c_q8_c;
        f1_ortho_ze_c = (ze_s <= 16'sd0) ? 8'd0 : (ze_s >= 16'sd255) ? 8'd255 : ze_s[7:0];

        // Final Ze (evaluated in f3 -> feeds u_tev_fog_curve_rom synchronously!)
        if (f3_ortho) begin
            f3_ze_c = f3_ze_ortho;
        end else if (f3_spec == 2'd1) begin
            f3_ze_c = 8'd255;
        end else begin
            if (f3_spec == 2'd2) begin
                ze_s = -fog_c_q8_c;
            end else begin
                f_sh = $signed({2'b00, bp_fog_p0[18:11]}) + $signed({5'b00000, f3_lz}) - 10'sd145;
                if (f_sh >= 10'sd0) begin
                    if (f_sh > 10'sd15 || (({4'd0, fog_persp_prod} << f_sh[3:0]) >= 32'd32767))
                        az_q8 = 16'sd32767;
                    else
                        az_q8 = $signed(16'(fog_persp_prod << f_sh[3:0]));
                end else begin
                    if ((-f_sh) > 10'sd28)
                        az_q8 = 16'sd0;
                    else if ((fog_persp_prod >> (-f_sh)) >= 28'd32767)
                        az_q8 = 16'sd32767;
                    else
                        az_q8 = $signed(16'(fog_persp_prod >> (-f_sh)));
                end
                if (bp_fog_p0[19]) az_q8 = -az_q8;
                ze_s = az_q8 - fog_c_q8_c;
            end
            f3_ze_c = (ze_s <= 16'sd0) ? 8'd0 : (ze_s >= 16'sd255) ? 8'd255 : ze_s[7:0];
        end
    end

    // Reset-free DSP48E2 fog multiplier pipeline
    always_ff @(posedge clk) begin
        if (in_fire && fog_en_c) begin
            f1_id    <= alloc_ptr;
            f1_ortho <= bp_fog_p3[20];
            if (bp_fog_p3[20]) begin
                f1_spec        <= (bp_fog_p0[18:11] == 8'd0) ? 2'd2 : 2'd0;
                fog_ortho_prod <= {1'b1, bp_fog_p0[10:0]} * pix_z;
            end else begin
                if (fog_denom_s_c <= 26'sd0) begin
                    f1_spec <= 2'd1;
                end else if (bp_fog_p0[18:11] == 8'd0) begin
                    f1_spec <= 2'd2;
                end else begin
                    f1_spec    <= 2'd0;
                    f1_lz      <= fog_lz_c;
                    f1_d_frac  <= fog_d_norm_c[14:7];
                end
            end
        end
        if (f1_v) begin
            logic [15:0] dy_f;
            f2_id       <= f1_id;
            f2_ortho    <= f1_ortho;
            f2_spec     <= f1_spec;
            f2_lz       <= f1_lz;
            f2_ze_ortho <= f1_ortho_ze_c;
            dy_f         = {8'd0, fog_lut_q[7:0]} * {8'd0, f1_d_frac};
            fog_rcp16_r <= fog_lut_q[23:8] - {8'd0, dy_f[15:8]};
        end
        if (f2_v) begin
            f3_id       <= f2_id;
            f3_ortho    <= f2_ortho;
            f3_spec     <= f2_spec;
            f3_lz       <= f2_lz;
            f3_ze_ortho <= f2_ze_ortho;
            fog_persp_prod <= {1'b1, bp_fog_p0[10:0]} * fog_rcp16_r;
        end
        if (f3_v) begin
            f4_id   <= f3_id;
            f4_ze_r <= f3_ze_c;
        end
    end

    // -------------------------------------------------------------------------
    // Batch 11a: Fast Masked 2-Half Oldest-First Arbiters from Registered Masks
    // -------------------------------------------------------------------------
    wire [4:0]  tex_pick_res     = pick_oldest16_fast(ctx_need_tex_mask,  retire_mask_hi);
    wire        tex_pick_v       = tex_pick_res[4];
    wire [3:0]  tex_pick_id      = tex_pick_res[3:0];
    wire        tex_pick_is_ind  = ctx_need_ind_mask[tex_pick_id];

    // 2-stage TEX issue pipeline: TP0 (pick -> tp1_*) -> TP1 (ctx_u/v mux + ind add/shift -> tex_req_*)
    wire        tp1_can_accept   = !tp1_v || tex_req_ready;
    wire        tp0_fire         = tex_pick_v && tp1_can_accept;
    wire        tp1_fire         = tp1_v && tex_req_ready;

    // GX-V2: Even (Lane 0, mask 16'h5555) & Odd (Lane 1, mask 16'hAAAA) Dual-Issue ALU Arbiters
    wire [4:0]  alu0_pick_res_e  = pick_oldest16_fast(ctx_ready_alu_mask & 16'h5555, retire_mask_hi);
    wire [4:0]  alu0_pick_res_o  = pick_oldest16_fast(ctx_ready_alu_mask & 16'hAAAA, retire_mask_hi);
    assign alu0_pick_v_l[0]      = alu0_pick_res_e[4];
    assign alu0_pick_id_l[0]     = alu0_pick_res_e[3:0];
    assign alu0_pick_v_l[1]      = alu0_pick_res_o[4];
    assign alu0_pick_id_l[1]     = alu0_pick_res_o[3:0];

    wire [4:0]  ind_pick_res     = pick_oldest16_fast(ctx_ind_mul_mask,   retire_mask_hi);
    wire        ind_mul_pick_v   = ind_pick_res[4];
    wire [3:0]  ind_mul_pick_id  = ind_pick_res[3:0];

    function automatic logic [7:0] swap_ch(input logic [1:0] sel, input logic [7:0] r, g, b, a);
        case (sel)
            2'd0: swap_ch = r;
            2'd1: swap_ch = g;
            2'd2: swap_ch = b;
            2'd3: swap_ch = a;
        endcase
    endfunction

    function automatic logic signed [11:0] tev_cmp_clamp(input logic signed [11:0] d, input logic [7:0] c, input logic pass, input logic do_clamp);
        logic signed [13:0] sum_v;
        begin
            sum_v = $signed({{2{d[11]}}, d}) + (pass ? $signed({6'd0, c}) : 14'sd0);
            if (do_clamp) begin
                if (sum_v < 14'sd0)        tev_cmp_clamp = 12'sd0;
                else if (sum_v > 14'sd255) tev_cmp_clamp = 12'sd255;
                else                       tev_cmp_clamp = sum_v[11:0];
            end else begin
                if (sum_v < -14'sd1024)    tev_cmp_clamp = -12'sd1024;
                else if (sum_v > 14'sd1023) tev_cmp_clamp = 12'sd1023;
                else                        tev_cmp_clamp = sum_v[11:0];
            end
        end
    endfunction

    genvar L;
    generate
        for (L = 0; L < 2; L = L + 1) begin : gen_alu_lane
            (* EQUIVALENT_REGISTER_REMOVAL = "NO", MAX_FANOUT = 32 *) logic [3:0] alu0b_id;
            (* EQUIVALENT_REGISTER_REMOVAL = "NO", MAX_FANOUT = 32 *) logic [3:0] alu0b_id_c;
            logic [3:0]  alu0b_stg;
            logic [3:0]  alu0b_cwr, alu0b_awr;
            logic        alu0b_tex_v, alu0b_bump_v;
            logic [3:0]  alu1_id, alu2_id;
            logic [3:0]  alu1_stg, alu2_stg;

            wire [3:0]  a0_stg      = alu0b_stg;
            wire [23:0] cenv        = tev_color_env[a0_stg];
            wire [23:0] aenv        = tev_alpha_env[a0_stg];
            wire [23:0] ord         = tev_order[a0_stg[3:1]];
            wire [2:0]  stg_ras_ch  = stg_get_ras(a0_stg, ord);
            wire [23:0] kreg        = tev_ksel[a0_stg[3:1]];
            wire [4:0]  kc_sel      = a0_stg[0] ? kreg[18:14] : kreg[8:4];
            wire [4:0]  ka_sel      = a0_stg[0] ? kreg[23:19] : kreg[13:9];

            wire [31:0] a0_ras0     = ctx_ras0_b[L][alu0b_id[3:1]];
            wire [31:0] a0_ras1     = ctx_ras1_b[L][alu0b_id[3:1]];
            wire [31:0] a0_tex      = alu0b_tex_v  ? ctx_tex_b[L][alu0b_id[3:1]]        : 32'hFFFF_FFFF;
            wire [7:0]  a0_bump_a   = alu0b_bump_v ? ctx_ind_bump_a_b[L][alu0b_id[3:1]] : 8'd0;

            logic [7:0] cur_ras_r, cur_ras_g, cur_ras_b, cur_ras_a;
            always_comb begin
                case (stg_ras_ch)
                    3'd1:       begin cur_ras_r = a0_ras1[31:24]; cur_ras_g = a0_ras1[23:16]; cur_ras_b = a0_ras1[15:8]; cur_ras_a = a0_ras1[7:0]; end
                    3'd5, 3'd6: begin cur_ras_r = a0_bump_a;      cur_ras_g = a0_bump_a;      cur_ras_b = a0_bump_a;     cur_ras_a = a0_bump_a;    end
                    3'd7:       begin cur_ras_r = 8'd0;           cur_ras_g = 8'd0;           cur_ras_b = 8'd0;          cur_ras_a = 8'd0;         end
                    default:    begin cur_ras_r = a0_ras0[31:24]; cur_ras_g = a0_ras0[23:16]; cur_ras_b = a0_ras0[15:8]; cur_ras_a = a0_ras0[7:0]; end
                endcase
            end

            logic [7:0] konst_r, konst_g, konst_b, konst_a;
            always_comb begin
                case (kc_sel)
                    5'd0: begin konst_r=8'hFF; konst_g=8'hFF; konst_b=8'hFF; end
                    5'd1: begin konst_r=8'hDF; konst_g=8'hDF; konst_b=8'hDF; end
                    5'd2: begin konst_r=8'hBF; konst_g=8'hBF; konst_b=8'hBF; end
                    5'd3: begin konst_r=8'h9F; konst_g=8'h9F; konst_b=8'h9F; end
                    5'd4: begin konst_r=8'h80; konst_g=8'h80; konst_b=8'h80; end
                    5'd5: begin konst_r=8'h60; konst_g=8'h60; konst_b=8'h60; end
                    5'd6: begin konst_r=8'h40; konst_g=8'h40; konst_b=8'h40; end
                    5'd7: begin konst_r=8'h20; konst_g=8'h20; konst_b=8'h20; end
                    5'd12: begin konst_r=kreg_r[0]; konst_g=kreg_g[0]; konst_b=kreg_b[0]; end
                    5'd13: begin konst_r=kreg_r[1]; konst_g=kreg_g[1]; konst_b=kreg_b[1]; end
                    5'd14: begin konst_r=kreg_r[2]; konst_g=kreg_g[2]; konst_b=kreg_b[2]; end
                    5'd15: begin konst_r=kreg_r[3]; konst_g=kreg_g[3]; konst_b=kreg_b[3]; end
                    5'd16: begin konst_r=kreg_r[0]; konst_g=kreg_r[0]; konst_b=kreg_r[0]; end
                    5'd17: begin konst_r=kreg_r[1]; konst_g=kreg_r[1]; konst_b=kreg_r[1]; end
                    5'd18: begin konst_r=kreg_r[2]; konst_g=kreg_r[2]; konst_b=kreg_r[2]; end
                    5'd19: begin konst_r=kreg_r[3]; konst_g=kreg_r[3]; konst_b=kreg_r[3]; end
                    5'd20: begin konst_r=kreg_g[0]; konst_g=kreg_g[0]; konst_b=kreg_g[0]; end
                    5'd21: begin konst_r=kreg_g[1]; konst_g=kreg_g[1]; konst_b=kreg_g[1]; end
                    5'd22: begin konst_r=kreg_g[2]; konst_g=kreg_g[2]; konst_b=kreg_g[2]; end
                    5'd23: begin konst_r=kreg_g[3]; konst_g=kreg_g[3]; konst_b=kreg_g[3]; end
                    5'd24: begin konst_r=kreg_b[0]; konst_g=kreg_b[0]; konst_b=kreg_b[0]; end
                    5'd25: begin konst_r=kreg_b[1]; konst_g=kreg_b[1]; konst_b=kreg_b[1]; end
                    5'd26: begin konst_r=kreg_b[2]; konst_g=kreg_b[2]; konst_b=kreg_b[2]; end
                    5'd27: begin konst_r=kreg_b[3]; konst_g=kreg_b[3]; konst_b=kreg_b[3]; end
                    5'd28: begin konst_r=kreg_a[0]; konst_g=kreg_a[0]; konst_b=kreg_a[0]; end
                    5'd29: begin konst_r=kreg_a[1]; konst_g=kreg_a[1]; konst_b=kreg_a[1]; end
                    5'd30: begin konst_r=kreg_a[2]; konst_g=kreg_a[2]; konst_b=kreg_a[2]; end
                    5'd31: begin konst_r=kreg_a[3]; konst_g=kreg_a[3]; konst_b=kreg_a[3]; end
                    default: begin konst_r=8'hFF; konst_g=8'hFF; konst_b=8'hFF; end
                endcase
                case (ka_sel)
                    5'd0: konst_a=8'hFF; 5'd1: konst_a=8'hDF; 5'd2: konst_a=8'hBF; 5'd3: konst_a=8'h9F;
                    5'd4: konst_a=8'h80; 5'd5: konst_a=8'h60; 5'd6: konst_a=8'h40; 5'd7: konst_a=8'h20;
                    5'd16: konst_a=kreg_r[0]; 5'd17: konst_a=kreg_r[1]; 5'd18: konst_a=kreg_r[2]; 5'd19: konst_a=kreg_r[3];
                    5'd20: konst_a=kreg_g[0]; 5'd21: konst_a=kreg_g[1]; 5'd22: konst_a=kreg_g[2]; 5'd23: konst_a=kreg_g[3];
                    5'd24: konst_a=kreg_b[0]; 5'd25: konst_a=kreg_b[1]; 5'd26: konst_a=kreg_b[2]; 5'd27: konst_a=kreg_b[3];
                    5'd28: konst_a=kreg_a[0]; 5'd29: konst_a=kreg_a[1]; 5'd30: konst_a=kreg_a[2]; 5'd31: konst_a=kreg_a[3];
                    default: konst_a=8'hFF;
                endcase
            end

            wire [1:0]  rswap_id = aenv[1:0];
            wire [1:0]  tswap_id = aenv[3:2];
            wire [7:0]  sw_ras_r = swap_ch(tev_ksel[{rswap_id, 1'b0}][1:0], cur_ras_r, cur_ras_g, cur_ras_b, cur_ras_a);
            wire [7:0]  sw_ras_g = swap_ch(tev_ksel[{rswap_id, 1'b0}][3:2], cur_ras_r, cur_ras_g, cur_ras_b, cur_ras_a);
            wire [7:0]  sw_ras_b = swap_ch(tev_ksel[{rswap_id, 1'b1}][1:0], cur_ras_r, cur_ras_g, cur_ras_b, cur_ras_a);
            wire [7:0]  sw_ras_a = swap_ch(tev_ksel[{rswap_id, 1'b1}][3:2], cur_ras_r, cur_ras_g, cur_ras_b, cur_ras_a);
            wire [7:0]  sw_tex_r = swap_ch(tev_ksel[{tswap_id, 1'b0}][1:0], a0_tex[31:24], a0_tex[23:16], a0_tex[15:8], a0_tex[7:0]);
            wire [7:0]  sw_tex_g = swap_ch(tev_ksel[{tswap_id, 1'b0}][3:2], a0_tex[31:24], a0_tex[23:16], a0_tex[15:8], a0_tex[7:0]);
            wire [7:0]  sw_tex_b = swap_ch(tev_ksel[{tswap_id, 1'b1}][1:0], a0_tex[31:24], a0_tex[23:16], a0_tex[15:8], a0_tex[7:0]);
            wire [7:0]  sw_tex_a = swap_ch(tev_ksel[{tswap_id, 1'b1}][3:2], a0_tex[31:24], a0_tex[23:16], a0_tex[15:8], a0_tex[7:0]);

            wire signed [11:0] a0_cr0 = alu0b_cwr[0] ? ctx_cr0_b[L][alu0b_id_c[3:1]] : creg_init_r[0];
            wire signed [11:0] a0_cr1 = alu0b_cwr[1] ? ctx_cr1_b[L][alu0b_id_c[3:1]] : creg_init_r[1];
            wire signed [11:0] a0_cr2 = alu0b_cwr[2] ? ctx_cr2_b[L][alu0b_id_c[3:1]] : creg_init_r[2];
            wire signed [11:0] a0_cr3 = alu0b_cwr[3] ? ctx_cr3_b[L][alu0b_id_c[3:1]] : creg_init_r[3];
            wire signed [11:0] a0_cg0 = alu0b_cwr[0] ? ctx_cg0_b[L][alu0b_id_c[3:1]] : creg_init_g[0];
            wire signed [11:0] a0_cg1 = alu0b_cwr[1] ? ctx_cg1_b[L][alu0b_id_c[3:1]] : creg_init_g[1];
            wire signed [11:0] a0_cg2 = alu0b_cwr[2] ? ctx_cg2_b[L][alu0b_id_c[3:1]] : creg_init_g[2];
            wire signed [11:0] a0_cg3 = alu0b_cwr[3] ? ctx_cg3_b[L][alu0b_id_c[3:1]] : creg_init_g[3];
            wire signed [11:0] a0_cb0 = alu0b_cwr[0] ? ctx_cb0_b[L][alu0b_id_c[3:1]] : creg_init_b[0];
            wire signed [11:0] a0_cb1 = alu0b_cwr[1] ? ctx_cb1_b[L][alu0b_id_c[3:1]] : creg_init_b[1];
            wire signed [11:0] a0_cb2 = alu0b_cwr[2] ? ctx_cb2_b[L][alu0b_id_c[3:1]] : creg_init_b[2];
            wire signed [11:0] a0_cb3 = alu0b_cwr[3] ? ctx_cb3_b[L][alu0b_id_c[3:1]] : creg_init_b[3];
            wire signed [11:0] a0_ca0 = alu0b_awr[0] ? ctx_ca0_b[L][alu0b_id_c[3:1]] : creg_init_a[0];
            wire signed [11:0] a0_ca1 = alu0b_awr[1] ? ctx_ca1_b[L][alu0b_id_c[3:1]] : creg_init_a[1];
            wire signed [11:0] a0_ca2 = alu0b_awr[2] ? ctx_ca2_b[L][alu0b_id_c[3:1]] : creg_init_a[2];
            wire signed [11:0] a0_ca3 = alu0b_awr[3] ? ctx_ca3_b[L][alu0b_id_c[3:1]] : creg_init_a[3];

            wire [23:0] r0_u8 = {clamp8_s12(a0_cr0), clamp8_s12(a0_cg0), clamp8_s12(a0_cb0)};
            wire [23:0] r1_u8 = {clamp8_s12(a0_cr1), clamp8_s12(a0_cg1), clamp8_s12(a0_cb1)};
            wire [23:0] r2_u8 = {clamp8_s12(a0_cr2), clamp8_s12(a0_cg2), clamp8_s12(a0_cb2)};
            wire [23:0] r3_u8 = {clamp8_s12(a0_cr3), clamp8_s12(a0_cg3), clamp8_s12(a0_cb3)};
            wire [7:0]  a0_u8 = clamp8_s12(a0_ca0);
            wire [7:0]  a1_u8 = clamp8_s12(a0_ca1);
            wire [7:0]  a2_u8 = clamp8_s12(a0_ca2);
            wire [7:0]  a3_u8 = clamp8_s12(a0_ca3);

            function automatic logic [23:0] sel_col_l(input logic [3:0] s);
                case (s)
                    4'd0:  sel_col_l = r0_u8;
                    4'd1:  sel_col_l = {a0_u8, a0_u8, a0_u8};
                    4'd2:  sel_col_l = r1_u8;
                    4'd3:  sel_col_l = {a1_u8, a1_u8, a1_u8};
                    4'd4:  sel_col_l = r2_u8;
                    4'd5:  sel_col_l = {a2_u8, a2_u8, a2_u8};
                    4'd6:  sel_col_l = r3_u8;
                    4'd7:  sel_col_l = {a3_u8, a3_u8, a3_u8};
                    4'd8:  sel_col_l = {sw_tex_r, sw_tex_g, sw_tex_b};
                    4'd9:  sel_col_l = {sw_tex_a, sw_tex_a, sw_tex_a};
                    4'd10: sel_col_l = {sw_ras_r, sw_ras_g, sw_ras_b};
                    4'd11: sel_col_l = {sw_ras_a, sw_ras_a, sw_ras_a};
                    4'd12: sel_col_l = 24'hFFFFFF;
                    4'd13: sel_col_l = 24'h808080;
                    4'd14: sel_col_l = {konst_r, konst_g, konst_b};
                    default: sel_col_l = 24'h000000;
                endcase
            endfunction

            function automatic logic [7:0] sel_alp_l(input logic [2:0] s);
                case (s)
                    3'd0: sel_alp_l = a0_u8;
                    3'd1: sel_alp_l = a1_u8;
                    3'd2: sel_alp_l = a2_u8;
                    3'd3: sel_alp_l = a3_u8;
                    3'd4: sel_alp_l = sw_tex_a;
                    3'd5: sel_alp_l = sw_ras_a;
                    3'd6: sel_alp_l = konst_a;
                    default: sel_alp_l = 8'h00;
                endcase
            endfunction

            wire [23:0] ca_rgb = sel_col_l(cenv[15:12]);
            wire [23:0] cb_rgb = sel_col_l(cenv[11:8]);
            wire [23:0] cc_rgb = sel_col_l(cenv[7:4]);
            wire [23:0] cd_rgb = sel_col_l(cenv[3:0]);
            wire [7:0]  aa_v   = sel_alp_l(aenv[15:13]);
            wire [7:0]  ab_v   = sel_alp_l(aenv[12:10]);
            wire [7:0]  ac_v   = sel_alp_l(aenv[9:7]);
            wire [7:0]  ad_v   = sel_alp_l(aenv[6:4]);

            logic signed [11:0] cd_r, cd_g, cd_b, ad_s;
            always_comb begin
                case (cenv[3:0])
                    4'd0: begin cd_r = a0_cr0; cd_g = a0_cg0; cd_b = a0_cb0; end
                    4'd1: begin cd_r = a0_ca0; cd_g = a0_ca0; cd_b = a0_ca0; end
                    4'd2: begin cd_r = a0_cr1; cd_g = a0_cg1; cd_b = a0_cb1; end
                    4'd3: begin cd_r = a0_ca1; cd_g = a0_ca1; cd_b = a0_ca1; end
                    4'd4: begin cd_r = a0_cr2; cd_g = a0_cg2; cd_b = a0_cb2; end
                    4'd5: begin cd_r = a0_ca2; cd_g = a0_ca2; cd_b = a0_ca2; end
                    4'd6: begin cd_r = a0_cr3; cd_g = a0_cg3; cd_b = a0_cb3; end
                    4'd7: begin cd_r = a0_ca3; cd_g = a0_ca3; cd_b = a0_ca3; end
                    default: begin cd_r = {4'd0, cd_rgb[23:16]}; cd_g = {4'd0, cd_rgb[15:8]}; cd_b = {4'd0, cd_rgb[7:0]}; end
                endcase
                case (aenv[6:4])
                    3'd0: ad_s = a0_ca0;
                    3'd1: ad_s = a0_ca1;
                    3'd2: ad_s = a0_ca2;
                    3'd3: ad_s = a0_ca3;
                    default: ad_s = {4'd0, ad_v};
                endcase
            end

            wire stg_c_no_mul = (cenv[17:16] == 2'd3) ||
                                ((cenv[15:12] == 4'd15) && ((cenv[11:8] == 4'd15) || (cenv[7:4] == 4'd15)));
            wire stg_a_no_mul = (aenv[17:16] == 2'd3) ||
                                ((aenv[15:13] == 3'd7)  && ((aenv[12:10] == 3'd7) || (aenv[9:7] == 3'd7)));
            wire stg_skip_mul = stg_c_no_mul && stg_a_no_mul;

            logic [23:0]        ca_rgb_r1, cb_rgb_r1, cc_rgb_r1;
            logic signed [11:0] cd_r_r1, cd_g_r1, cd_b_r1, ad_s_r1;
            logic [7:0]         aa_r1, ab_r1, ac_r1;
            logic [23:0]        cenv_r1, aenv_r1;
            logic               bterm_zero_r1;

            logic [23:0]        cc_rgb_r2;
            logic signed [11:0] cd_r_r2, cd_g_r2, cd_b_r2, ad_s_r2;
            logic [7:0]         ac_r2;
            logic [23:0]        cenv_r2, aenv_r2;
            logic               bterm_zero_r2;
            logic               cmp_res_r_r2, cmp_res_g_r2, cmp_res_b_r2, cmp_a_res_r2;

            (* use_dsp = "yes" *) logic signed [18:0] bterm_r_raw, bterm_g_raw, bterm_b_raw, bterm_a_raw;

            wire cmp_r8_1    = cenv_r1[18] ? (ca_rgb_r1[23:16] == cb_rgb_r1[23:16]) : (ca_rgb_r1[23:16] > cb_rgb_r1[23:16]);
            wire cmp_gr16_1  = cenv_r1[18] ? ({ca_rgb_r1[15:8], ca_rgb_r1[23:16]} == {cb_rgb_r1[15:8], cb_rgb_r1[23:16]})
                                           : ({ca_rgb_r1[15:8], ca_rgb_r1[23:16]} >  {cb_rgb_r1[15:8], cb_rgb_r1[23:16]});
            wire cmp_bgr24_1 = cenv_r1[18] ? ({ca_rgb_r1[7:0], ca_rgb_r1[15:8], ca_rgb_r1[23:16]} == {cb_rgb_r1[7:0], cb_rgb_r1[15:8], cb_rgb_r1[23:16]})
                                           : ({ca_rgb_r1[7:0], ca_rgb_r1[15:8], ca_rgb_r1[23:16]} >  {cb_rgb_r1[7:0], cb_rgb_r1[15:8], cb_rgb_r1[23:16]});
            wire cmp_g8_1    = cenv_r1[18] ? (ca_rgb_r1[15:8] == cb_rgb_r1[15:8]) : (ca_rgb_r1[15:8] > cb_rgb_r1[15:8]);
            wire cmp_b8_1    = cenv_r1[18] ? (ca_rgb_r1[7:0]  == cb_rgb_r1[7:0])  : (ca_rgb_r1[7:0]  > cb_rgb_r1[7:0]);
            wire cmp_res_r_1 = (cenv_r1[21:20] == 2'd0) ? cmp_r8_1 : (cenv_r1[21:20] == 2'd1) ? cmp_gr16_1 : (cenv_r1[21:20] == 2'd2) ? cmp_bgr24_1 : cmp_r8_1;
            wire cmp_res_g_1 = (cenv_r1[21:20] == 2'd0) ? cmp_r8_1 : (cenv_r1[21:20] == 2'd1) ? cmp_gr16_1 : (cenv_r1[21:20] == 2'd2) ? cmp_bgr24_1 : cmp_g8_1;
            wire cmp_res_b_1 = (cenv_r1[21:20] == 2'd0) ? cmp_r8_1 : (cenv_r1[21:20] == 2'd1) ? cmp_gr16_1 : (cenv_r1[21:20] == 2'd2) ? cmp_bgr24_1 : cmp_b8_1;
            wire cmp_a_res_1 = (aenv_r1[21:20] == 2'd0) ? (aenv_r1[18] ? (ca_rgb_r1[23:16] == cb_rgb_r1[23:16]) : (ca_rgb_r1[23:16] > cb_rgb_r1[23:16])) :
                               (aenv_r1[21:20] == 2'd1) ? (aenv_r1[18] ? ({ca_rgb_r1[15:8], ca_rgb_r1[23:16]} == {cb_rgb_r1[15:8], cb_rgb_r1[23:16]})
                                                                      : ({ca_rgb_r1[15:8], ca_rgb_r1[23:16]} >  {cb_rgb_r1[15:8], cb_rgb_r1[23:16]})) :
                               (aenv_r1[21:20] == 2'd2) ? (aenv_r1[18] ? ({ca_rgb_r1[7:0], ca_rgb_r1[15:8], ca_rgb_r1[23:16]} == {cb_rgb_r1[7:0], cb_rgb_r1[15:8], cb_rgb_r1[23:16]})
                                                                      : ({ca_rgb_r1[7:0], ca_rgb_r1[15:8], ca_rgb_r1[23:16]} >  {cb_rgb_r1[7:0], cb_rgb_r1[15:8], cb_rgb_r1[23:16]})) :
                                                          (aenv_r1[18] ? (aa_r1 == ab_r1) : (aa_r1 > ab_r1));

            wire [7:0] bt_r = bterm_zero_r2 ? 8'd0 : bterm_r_raw[15:8];
            wire [7:0] bt_g = bterm_zero_r2 ? 8'd0 : bterm_g_raw[15:8];
            wire [7:0] bt_b = bterm_zero_r2 ? 8'd0 : bterm_b_raw[15:8];
            wire [7:0] bt_a = bterm_zero_r2 ? 8'd0 : bterm_a_raw[15:8];

            wire signed [11:0] next_r = (cenv_r2[17:16] == 2'd3) ? tev_cmp_clamp(cd_r_r2, cc_rgb_r2[23:16], cmp_res_r_r2, cenv_r2[19])
                                                                 : tev_stage_finish(bt_r, cd_r_r2, cenv_r2[18], cenv_r2[17:16], cenv_r2[21:20], cenv_r2[19]);
            wire signed [11:0] next_g = (cenv_r2[17:16] == 2'd3) ? tev_cmp_clamp(cd_g_r2, cc_rgb_r2[15:8],  cmp_res_g_r2, cenv_r2[19])
                                                                 : tev_stage_finish(bt_g, cd_g_r2, cenv_r2[18], cenv_r2[17:16], cenv_r2[21:20], cenv_r2[19]);
            wire signed [11:0] next_b = (cenv_r2[17:16] == 2'd3) ? tev_cmp_clamp(cd_b_r2, cc_rgb_r2[7:0],   cmp_res_b_r2, cenv_r2[19])
                                                                 : tev_stage_finish(bt_b, cd_b_r2, cenv_r2[18], cenv_r2[17:16], cenv_r2[21:20], cenv_r2[19]);
            wire signed [11:0] next_a = (aenv_r2[17:16] == 2'd3) ? tev_cmp_clamp(ad_s_r2, ac_r2,            cmp_a_res_r2, aenv_r2[19])
                                                                 : tev_stage_finish(bt_a, ad_s_r2, aenv_r2[18], aenv_r2[17:16], aenv_r2[21:20], aenv_r2[19]);

            wire signed [11:0] a2_prev_r = ctx_c_wr[alu2_id][0] ? ctx_cr0_b[L][alu2_id[3:1]] : creg_init_r[0];
            wire signed [11:0] a2_prev_g = ctx_c_wr[alu2_id][0] ? ctx_cg0_b[L][alu2_id[3:1]] : creg_init_g[0];
            wire signed [11:0] a2_prev_b = ctx_c_wr[alu2_id][0] ? ctx_cb0_b[L][alu2_id[3:1]] : creg_init_b[0];
            wire signed [11:0] a2_prev_a = ctx_a_wr[alu2_id][0] ? ctx_ca0_b[L][alu2_id[3:1]] : creg_init_a[0];

            wire [7:0]  a2_fin_r = clamp8_s12((cenv_r2[23:22] == 2'd0) ? next_r : a2_prev_r);
            wire [7:0]  a2_fin_g = clamp8_s12((cenv_r2[23:22] == 2'd0) ? next_g : a2_prev_g);
            wire [7:0]  a2_fin_b = clamp8_s12((cenv_r2[23:22] == 2'd0) ? next_b : a2_prev_b);
            wire [7:0]  a2_fin_a = clamp8_s12((aenv_r2[23:22] == 2'd0) ? next_a : a2_prev_a);

            wire [3:0]  a2_nxt_stg     = alu2_stg + 4'd1;
            wire [23:0] a2_nxt_ord     = tev_order[a2_nxt_stg[3:1]];
            wire        a2_nxt_tex_en  = stg_is_tex_en(a2_nxt_stg, a2_nxt_ord);
            wire [2:0]  a2_nxt_map     = stg_get_map(a2_nxt_stg, a2_nxt_ord);
            wire [2:0]  a2_nxt_tc      = stg_get_tc(a2_nxt_stg, a2_nxt_ord);
            wire [23:0] a2_nxt_icmd    = ind_cmd[a2_nxt_stg];
            wire        a2_nxt_ind_act = ind_mode_c && ({1'b0, a2_nxt_icmd[1:0]} < num_ind_stages) &&
                                         (a2_nxt_icmd[12:9] != 4'd0 || a2_nxt_icmd[8:7] != 2'd0);
            wire        a2_nxt_need_tx = a2_nxt_tex_en && (
                (ind_mode_c && a2_nxt_icmd[20]) ||
                !ctx_tex_valid[alu2_id] ||
                (ctx_tex_map[alu2_id] != a2_nxt_map) ||
                (ctx_tex_tc[alu2_id]  != a2_nxt_tc)  ||
                ctx_tex_ind[alu2_id]
            );

            assign alu2_id_l[L]        = alu2_id;
            assign alu2_stg_l[L]       = alu2_stg;
            assign alu2_cdst_l[L]      = cenv_r2[23:22];
            assign alu2_adst_l[L]      = aenv_r2[23:22];
            assign a2_nxt_stg_l[L]     = a2_nxt_stg;
            assign a2_nxt_tex_en_l[L]  = a2_nxt_tex_en;
            assign a2_nxt_ind_act_l[L] = a2_nxt_ind_act;
            assign a2_nxt_need_tx_l[L] = a2_nxt_need_tx;

            always_ff @(posedge clk) begin
                if (alu0_pick_v_l[L]) begin
                    alu0b_id     <= alu0_pick_id_l[L];
                    alu0b_id_c   <= alu0_pick_id_l[L];
                    alu0b_stg    <= ctx_stg[alu0_pick_id_l[L]];
                    alu0b_cwr    <= ctx_c_wr[alu0_pick_id_l[L]];
                    alu0b_awr    <= ctx_a_wr[alu0_pick_id_l[L]];
                    alu0b_tex_v  <= ctx_tex_valid[alu0_pick_id_l[L]];
                    alu0b_bump_v <= ctx_ind_bump_v[alu0_pick_id_l[L]];
                end
                if (alu0b_v[L]) begin
                    ca_rgb_r1     <= ca_rgb; cb_rgb_r1 <= cb_rgb; cc_rgb_r1 <= cc_rgb;
                    cd_r_r1       <= cd_r;   cd_g_r1   <= cd_g;   cd_b_r1   <= cd_b;
                    aa_r1         <= aa_v;   ab_r1     <= ab_v;   ac_r1     <= ac_v;
                    ad_s_r1       <= ad_s;
                    cenv_r1       <= cenv;   aenv_r1   <= aenv;
                    bterm_zero_r1 <= stg_skip_mul;
                    alu1_id       <= alu0b_id;
                    alu1_stg      <= alu0b_stg;
                end
                if (alu1_v[L]) begin
                    bterm_r_raw   <= tev_blend_raw(ca_rgb_r1[23:16], cb_rgb_r1[23:16], cc_rgb_r1[23:16]);
                    bterm_g_raw   <= tev_blend_raw(ca_rgb_r1[15:8],  cb_rgb_r1[15:8],  cc_rgb_r1[15:8]);
                    bterm_b_raw   <= tev_blend_raw(ca_rgb_r1[7:0],   cb_rgb_r1[7:0],   cc_rgb_r1[7:0]);
                    bterm_a_raw   <= tev_blend_raw(aa_r1, ab_r1, ac_r1);
                    cc_rgb_r2     <= cc_rgb_r1;
                    cd_r_r2       <= cd_r_r1;   cd_g_r2   <= cd_g_r1;   cd_b_r2   <= cd_b_r1;
                    ac_r2         <= ac_r1;
                    ad_s_r2       <= ad_s_r1;
                    cenv_r2       <= cenv_r1;   aenv_r2   <= aenv_r1;
                    bterm_zero_r2 <= bterm_zero_r1;
                    cmp_res_r_r2  <= cmp_res_r_1;
                    cmp_res_g_r2  <= cmp_res_g_1;
                    cmp_res_b_r2  <= cmp_res_b_1;
                    cmp_a_res_r2  <= cmp_a_res_1;
                    alu2_id       <= alu1_id;
                    alu2_stg      <= alu1_stg;
                end
                // Dedicated 1W SDP LUTRAM writeback for Bank L!
                if (alu2_v[L]) begin
                    case (cenv_r2[23:22])
                        2'd0: begin ctx_cr0_b[L][alu2_id[3:1]] <= next_r; ctx_cg0_b[L][alu2_id[3:1]] <= next_g; ctx_cb0_b[L][alu2_id[3:1]] <= next_b; end
                        2'd1: begin ctx_cr1_b[L][alu2_id[3:1]] <= next_r; ctx_cg1_b[L][alu2_id[3:1]] <= next_g; ctx_cb1_b[L][alu2_id[3:1]] <= next_b; end
                        2'd2: begin ctx_cr2_b[L][alu2_id[3:1]] <= next_r; ctx_cg2_b[L][alu2_id[3:1]] <= next_g; ctx_cb2_b[L][alu2_id[3:1]] <= next_b; end
                        2'd3: begin ctx_cr3_b[L][alu2_id[3:1]] <= next_r; ctx_cg3_b[L][alu2_id[3:1]] <= next_g; ctx_cb3_b[L][alu2_id[3:1]] <= next_b; end
                    endcase
                    case (aenv_r2[23:22])
                        2'd0: ctx_ca0_b[L][alu2_id[3:1]] <= next_a;
                        2'd1: ctx_ca1_b[L][alu2_id[3:1]] <= next_a;
                        2'd2: ctx_ca2_b[L][alu2_id[3:1]] <= next_a;
                        2'd3: ctx_ca3_b[L][alu2_id[3:1]] <= next_a;
                    endcase
                    if (alu2_stg == num_stages_m1) begin
                        ctx_out_rgba_b[L][alu2_id[3:1]] <= {a2_fin_r, a2_fin_g, a2_fin_b, a2_fin_a};
                    end
                end
            end
        end
    endgenerate

    // -------------------------------------------------------------------------
    // In-Order Retire: Alpha Test & ZTex (moved out of ALU2 -> #1 Critical Path Fixed!)
    // Bit-exact because GX Fog never alters alpha (out_a == ctx_out_rgba[retire_ptr][7:0]).
    // -------------------------------------------------------------------------
    wire [31:0] ret_rgba    = ctx_out_rgba_b[retire_ptr[0]][retire_ptr[3:1]];
    wire [31:0] ret_tex     = ctx_tex_valid[retire_ptr] ? ctx_tex_b[retire_ptr[0]][retire_ptr[3:1]] : 32'hFFFF_FFFF;
    wire [23:0] ret_ztex_c  = (bp_ztex_type == 2'd0) ? ({16'd0, ret_tex[7:0]} + bp_ztex0) :
                              (bp_ztex_type == 2'd1) ? ({8'd0,  ret_tex[7:0], ret_tex[31:24]} + bp_ztex0) :
                                                       ({ret_tex[7:0], ret_tex[31:24], ret_tex[23:16]} + bp_ztex0);
    wire        ret_ac0_c   = alpha_cmp(bp_alpha_test[18:16], ret_rgba[7:0], bp_alpha_test[7:0]);
    wire        ret_ac1_c   = alpha_cmp(bp_alpha_test[21:19], ret_rgba[7:0], bp_alpha_test[15:8]);
    wire        ret_apass_c = (bp_alpha_test[23:22] == 2'd0) ? (ret_ac0_c & ret_ac1_c) :
                              (bp_alpha_test[23:22] == 2'd1) ? (ret_ac0_c | ret_ac1_c) :
                              (bp_alpha_test[23:22] == 2'd2) ? (ret_ac0_c ^ ret_ac1_c) :
                                                               ~(ret_ac0_c ^ ret_ac1_c);

    // -------------------------------------------------------------------------
    // GX-V1: Full 16-Context Pipelined II=1 INDTEX 2x3 Matrix Engine (6x DSP48E2)
    //   IND0: ind_mul_pick arbiter + LUTRAM read -> ind1_* regs
    //   IND1: 6x reset-free DSP48E2 multiply -> ind_p_*_r / ind2_* regs
    //   IND2: Sum + scale shift + per-context addprev -> ctx_ind_du_prev/dv_prev -> CS_NEED_TEX
    // -------------------------------------------------------------------------
    wire [3:0]  ind_resp_rid  = tex_id_fifo[tex_rd_ptr];
    wire [23:0] ind_resp_icmd = ind_cmd[ctx_stg[ind_resp_rid]];
    wire [23:0] ind0_icmd     = ind_cmd[ctx_stg[ind_mul_pick_id]];
    wire [1:0]  ind1_m        = (ind1_imid[1:0] == 2'd0) ? 2'd0 : (ind1_imid[1:0] - 2'd1);

    (* use_dsp = "yes" *) logic signed [21:0] ind_p_sa_r, ind_p_tc_r, ind_p_ue_r;
    (* use_dsp = "yes" *) logic signed [21:0] ind_p_sb_r, ind_p_td_r, ind_p_uf_r;

    logic signed [23:0] ind_sum_s, ind_sum_t, ind_du_c, ind_dv_c;
    logic signed [23:0] ind2_prev_du, ind2_prev_dv, ind2_cur_du, ind2_cur_dv;
    logic signed [6:0]  ind_sexp;

    always_comb begin
        ind_sum_s = {{2{ind_p_sa_r[21]}}, ind_p_sa_r} + {{2{ind_p_tc_r[21]}}, ind_p_tc_r} + {{2{ind_p_ue_r[21]}}, ind_p_ue_r};
        ind_sum_t = {{2{ind_p_sb_r[21]}}, ind_p_sb_r} + {{2{ind_p_td_r[21]}}, ind_p_td_r} + {{2{ind_p_uf_r[21]}}, ind_p_uf_r};
        ind_sexp  = $signed({1'b0, ind_scale[ind2_m]}) - 7'sd17;
        if (ind2_imid[3:2] == 2'd0 && ind2_imid[1:0] != 2'd0) begin
            if (ind_sexp >= 7'sd0) begin
                ind_du_c = 24'((ind_sum_s >>> 6) <<< ((ind_sexp > 7'sd10) ? 7'sd10 : ind_sexp));
                ind_dv_c = 24'((ind_sum_t >>> 6) <<< ((ind_sexp > 7'sd10) ? 7'sd10 : ind_sexp));
            end else begin
                ind_du_c = 24'(ind_sum_s >>> (6 - ind_sexp));
                ind_dv_c = 24'(ind_sum_t >>> (6 - ind_sexp));
            end
        end else begin
            ind_du_c = 24'sd0;
            ind_dv_c = 24'sd0;
        end
        ind2_prev_du = ctx_ind_prev_v[ind2_id] ? ctx_ind_du_prev[ind2_id] : 24'sd0;
        ind2_prev_dv = ctx_ind_prev_v[ind2_id] ? ctx_ind_dv_prev[ind2_id] : 24'sd0;
        ind2_cur_du  = ind_du_c + (ind2_addprev ? ind2_prev_du : 24'sd0);
        ind2_cur_dv  = ind_dv_c + (ind2_addprev ? ind2_prev_dv : 24'sd0);
    end

    always_ff @(posedge clk) begin
        // Indirect texture return -> per-context LUTRAM (1 write port!)
        if (tex_resp_valid && tex_ind_fifo[tex_rd_ptr]) begin
            logic [7:0] r_s, r_t, r_u;
            case (ind_resp_icmd[3:2])
                2'd1:    begin r_s = {3'd0, tex_resp_a[4:0]}; r_t = {3'd0, tex_resp_b[4:0]}; r_u = {3'd0, tex_resp_g[4:0]}; end
                2'd2:    begin r_s = {4'd0, tex_resp_a[3:0]}; r_t = {4'd0, tex_resp_b[3:0]}; r_u = {4'd0, tex_resp_g[3:0]}; end
                2'd3:    begin r_s = {5'd0, tex_resp_a[2:0]}; r_t = {5'd0, tex_resp_b[2:0]}; r_u = {5'd0, tex_resp_g[2:0]}; end
                default: begin r_s = tex_resp_a;              r_t = tex_resp_b;              r_u = tex_resp_g;              end
            endcase
            ctx_ind_s[ind_resp_rid] <= ind_resp_icmd[4] ? ((ind_resp_icmd[3:2] == 2'd0) ? ($signed({1'b0, r_s}) - 9'sd128) : ($signed({1'b0, r_s}) + 9'sd1)) : $signed({1'b0, r_s});
            ctx_ind_t[ind_resp_rid] <= ind_resp_icmd[5] ? ((ind_resp_icmd[3:2] == 2'd0) ? ($signed({1'b0, r_t}) - 9'sd128) : ($signed({1'b0, r_t}) + 9'sd1)) : $signed({1'b0, r_t});
            ctx_ind_u[ind_resp_rid] <= ind_resp_icmd[6] ? ((ind_resp_icmd[3:2] == 2'd0) ? ($signed({1'b0, r_u}) - 9'sd128) : ($signed({1'b0, r_u}) + 9'sd1)) : $signed({1'b0, r_u});
            case (ind_resp_icmd[8:7])
                2'd1:    ctx_ind_bump_a_b[ind_resp_rid[0]][ind_resp_rid[3:1]] <= tex_resp_a;
                2'd2:    ctx_ind_bump_a_b[ind_resp_rid[0]][ind_resp_rid[3:1]] <= tex_resp_b;
                2'd3:    ctx_ind_bump_a_b[ind_resp_rid[0]][ind_resp_rid[3:1]] <= tex_resp_g;
                default: ctx_ind_bump_a_b[ind_resp_rid[0]][ind_resp_rid[3:1]] <= 8'd0;
            endcase
        end

        // IND0 -> IND1: register arbiter ID and LUTRAM outputs before 6x DSP48E2 multiply
        if (ind_mul_pick_v) begin
            ind1_id      <= ind_mul_pick_id;
            ind1_s       <= ctx_ind_s[ind_mul_pick_id];
            ind1_t       <= ctx_ind_t[ind_mul_pick_id];
            ind1_u       <= ctx_ind_u[ind_mul_pick_id];
            ind1_imid    <= ind0_icmd[12:9];
            ind1_addprev <= ind0_icmd[20];
        end

        // IND1 -> IND2: 6x Reset-Free DSP48E2 2x3 matrix multiply
        if (ind1_v) begin
            ind_p_sa_r   <= ind_ma[ind1_m] * ind1_s;
            ind_p_tc_r   <= ind_mc[ind1_m] * ind1_t;
            ind_p_ue_r   <= ind_me[ind1_m] * ind1_u;
            ind_p_sb_r   <= ind_mb[ind1_m] * ind1_s;
            ind_p_td_r   <= ind_md[ind1_m] * ind1_t;
            ind_p_uf_r   <= ind_mf[ind1_m] * ind1_u;
            ind2_id      <= ind1_id;
            ind2_imid    <= ind1_imid;
            ind2_m       <= ind1_m;
            ind2_addprev <= ind1_addprev;
        end

        // IND2 writeback -> per-context ind_du_prev/dv_prev LUTRAM (1 write port!)
        if (ind2_v) begin
            ctx_ind_du_prev[ind2_id] <= ind2_cur_du;
            ctx_ind_dv_prev[ind2_id] <= ind2_cur_dv;
        end
    end

    // -------------------------------------------------------------------------
    // Reset-Free Context Datapath & Output Registers
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        // 1. Pixel Ingress -> ctx[alloc_ptr] (1 write port per LUTRAM!)
        if (in_fire) begin
            ctx_ras0_b[alloc_ptr[0]][alloc_ptr[3:1]] <= {ras_r, ras_g, ras_b, ras_a};
            ctx_ras1_b[alloc_ptr[0]][alloc_ptr[3:1]] <= {ras1_r, ras1_g, ras1_b, ras1_a};
            ctx_u[alloc_ptr]    <= pix_u_texel;
            ctx_v[alloc_ptr]    <= pix_v_texel;
            ctx_lod[alloc_ptr]  <= pix_lod;
        end

        // 2. Fog Pipe Completion -> ctx_fog_q8[f4_id]
        if (f4_v) begin
            ctx_fog_q8[f4_id] <= fog_factor_q8;
        end

        // 3a. TP0 -> TP1: register picked TEX context & stage (breaks Path #2 fo=953!)
        if (tp0_fire) begin
            tp1_id         <= tex_pick_id;
            tp1_id_u       <= tex_pick_id;
            tp1_id_v       <= tex_pick_id;
            tp1_is_ind     <= tex_pick_is_ind;
            tp1_stg        <= ctx_stg[tex_pick_id];
            tp1_use_off_r  <= ctx_use_ind_off[tex_pick_id];
            tp1_ind_prev_v <= ctx_ind_prev_v[tex_pick_id];
        end

        // 3b. TP1 -> TEX Issue: fetch ctx_u/v + INDTEX offset/shift from pure FFs!
        if (tp1_fire) begin
            logic [23:0] po, picmd;
            logic [2:0]  pmap, ptc, iref_map, iref_tc;
            logic [3:0]  iref_ss, iref_ts;
            logic        use_off;
            po      = tev_order[tp1_stg[3:1]];
            pmap    = stg_get_map(tp1_stg, po);
            ptc     = stg_get_tc(tp1_stg, po);
            picmd   = ind_cmd[tp1_stg];
            use_off = tp1_use_off_r || (ind_mode_c && picmd[20] && tp1_ind_prev_v);
            if (tp1_is_ind) begin
                case (picmd[1:0])
                    2'd0: begin iref_map = ras1_iref[2:0];   iref_tc = ras1_iref[5:3];   iref_ss = ras1_ss0[3:0];   iref_ts = ras1_ss0[7:4];   end
                    2'd1: begin iref_map = ras1_iref[8:6];   iref_tc = ras1_iref[11:9];  iref_ss = ras1_ss0[11:8];  iref_ts = ras1_ss0[15:12]; end
                    2'd2: begin iref_map = ras1_iref[14:12]; iref_tc = ras1_iref[17:15]; iref_ss = ras1_ss1[3:0];   iref_ts = ras1_ss1[7:4];   end
                    2'd3: begin iref_map = ras1_iref[20:18]; iref_tc = ras1_iref[23:21]; iref_ss = ras1_ss1[11:8];  iref_ts = ras1_ss1[15:12]; end
                endcase
                tex_req_map <= iref_map;
                tex_req_u   <= $signed(ctx_u[tp1_id_u][iref_tc]) >>> iref_ss;
                tex_req_v   <= $signed(ctx_v[tp1_id_v][iref_tc]) >>> iref_ts;
                tex_req_lod <= 4'd0;
            end else if (use_off) begin
                tex_req_map <= pmap;
                tex_req_u   <= $signed(ctx_u[tp1_id_u][ptc]) + ctx_ind_du_prev[tp1_id_u];
                tex_req_v   <= $signed(ctx_v[tp1_id_v][ptc]) + ctx_ind_dv_prev[tp1_id_v];
                tex_req_lod <= ctx_lod[tp1_id][ptc];
            end else begin
                tex_req_map <= pmap;
                tex_req_u   <= $signed(ctx_u[tp1_id_u][ptc]);
                tex_req_v   <= $signed(ctx_v[tp1_id_v][ptc]);
                tex_req_lod <= ctx_lod[tp1_id][ptc];
            end
        end

        // 4. TEX Return -> ctx_tex (1 write port!)
        if (tex_resp_valid && !tex_ind_fifo[tex_rd_ptr]) begin
            ctx_tex_b[tex_id_fifo[tex_rd_ptr][0]][tex_id_fifo[tex_rd_ptr][3:1]] <= {tex_resp_r, tex_resp_g, tex_resp_b, tex_resp_a};
        end

        // 5. ALU2 Writeback now lives inside gen_alu_lane[0..1] (dedicated 1W SDP banks!)

        // 6. In-Order Retire Output Data (including ZTex moved out of ALU2!)
        if (ctx_st[retire_ptr] == CS_DONE) begin
            {out_r, out_g, out_b, out_a} <= ret_rgba;
            out_ztex <= ret_ztex_c;
        end else if (ctx_st[retire_ptr] == CS_WAIT_FOG && ctx_fog_done[retire_ptr]) begin
            out_r    <= fog_blend8(ret_rgba[31:24], bp_fog_col[23:16], ctx_fog_q8[retire_ptr]);
            out_g    <= fog_blend8(ret_rgba[23:16], bp_fog_col[15:8],  ctx_fog_q8[retire_ptr]);
            out_b    <= fog_blend8(ret_rgba[15:8],  bp_fog_col[7:0],   ctx_fog_q8[retire_ptr]);
            out_a    <= ret_rgba[7:0];
            out_ztex <= ret_ztex_c;
        end
    end

    // -------------------------------------------------------------------------
    // Main Control / Context State / Handshake Registers (Async Reset)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int c = 0; c < 16; c = c + 1) begin
                ctx_st[c]          <= CS_FREE;
                ctx_stg[c]         <= 4'd0;
                ctx_tex_valid[c]   <= 1'b0;
                ctx_tex_map[c]     <= 3'd0;
                ctx_tex_tc[c]      <= 3'd0;
                ctx_tex_ind[c]     <= 1'b0;
                ctx_fog_done[c]    <= 1'b0;
                ctx_c_wr[c]        <= 4'd0;
                ctx_a_wr[c]        <= 4'd0;
                ctx_ind_prev_v[c]  <= 1'b0;
                ctx_ind_bump_v[c]  <= 1'b0;
                ctx_use_ind_off[c] <= 1'b0;
            end
            alloc_ptr          <= 4'd0;
            retire_ptr         <= 4'd0;
            ctx_need_tex_mask  <= 16'd0;
            ctx_need_ind_mask  <= 16'd0;
            ctx_ready_alu_mask <= 16'd0;
            ctx_ind_mul_mask   <= 16'd0;
            retire_mask_hi     <= 16'hFFFF;
            tex_wr_ptr         <= 5'd0;
            tex_rd_ptr         <= 5'd0;
            for (int q = 0; q < 32; q = q + 1) begin
                tex_id_fifo[q]  <= 4'd0;
                tex_ind_fifo[q] <= 1'b0;
            end
            tp1_v          <= 1'b0;
            alu0b_v        <= 2'd0;
            alu1_v         <= 2'd0;
            alu2_v         <= 2'd0;
            ind1_v         <= 1'b0;
            ind2_v         <= 1'b0;
            f1_v <= 1'b0; f2_v <= 1'b0; f3_v <= 1'b0; f4_v <= 1'b0;
            tex_req_valid  <= 1'b0;
            out_valid      <= 1'b0;
            out_alpha_pass <= 1'b1;
        end else begin
            tex_req_valid <= 1'b0;
            out_valid     <= 1'b0;

            // Fog pipeline valid advance
            f1_v <= in_fire && fog_en_c;
            f2_v <= f1_v;
            f3_v <= f2_v;
            f4_v <= f3_v;
            if (f4_v) ctx_fog_done[f4_id] <= 1'b1;

            // ALU & INDTEX pipeline valid advance (ALU0A -> ALU0B -> ALU1 -> ALU2)
            alu0b_v <= alu0_pick_v_l;
            alu1_v  <= alu0b_v;
            alu2_v  <= alu1_v;
            ind1_v  <= ind_mul_pick_v;
            ind2_v  <= ind1_v;

            // 1. Pixel Ingress -> ctx[alloc_ptr]
            if (in_fire) begin
                ctx_stg[alloc_ptr]         <= 4'd0;
                ctx_tex_valid[alloc_ptr]   <= 1'b0;
                ctx_tex_ind[alloc_ptr]     <= 1'b0;
                ctx_fog_done[alloc_ptr]    <= !fog_en_c;
                ctx_c_wr[alloc_ptr]        <= 4'd0;
                ctx_a_wr[alloc_ptr]        <= 4'd0;
                ctx_ind_prev_v[alloc_ptr]  <= 1'b0;
                ctx_ind_bump_v[alloc_ptr]  <= 1'b0;
                ctx_use_ind_off[alloc_ptr] <= 1'b0;
                if (s0_tex_en) begin
                    ctx_st[alloc_ptr]            <= s0_ind_act ? CS_NEED_IND : CS_NEED_TEX;
                    ctx_need_tex_mask[alloc_ptr] <= 1'b1;
                    ctx_need_ind_mask[alloc_ptr] <= s0_ind_act;
                end else begin
                    ctx_st[alloc_ptr]             <= CS_READY_ALU;
                    ctx_ready_alu_mask[alloc_ptr] <= 1'b1;
                end
                alloc_ptr <= alloc_ptr + 4'd1;
            end

            // 2a. TP0 Pick from 16-Context Arbiter -> TP1 (breaks Path #1 & #2!)
            if (tp0_fire) begin
                tp1_v                          <= 1'b1;
                ctx_need_tex_mask[tex_pick_id] <= 1'b0;
                ctx_need_ind_mask[tex_pick_id] <= 1'b0;
                if (tex_pick_is_ind) begin
                    ctx_st[tex_pick_id] <= CS_WAIT_IND;
                end else begin
                    ctx_use_ind_off[tex_pick_id] <= 1'b0;
                    ctx_st[tex_pick_id]          <= CS_WAIT_TEX;
                end
            end else if (tp1_fire) begin
                tp1_v <= 1'b0;
            end

            // 2b. TP1 Issue onto tex_req_valid & ID FIFO
            if (tp1_fire) begin
                logic [23:0] po, picmd;
                po    = tev_order[tp1_stg[3:1]];
                picmd = ind_cmd[tp1_stg];
                tex_req_valid            <= 1'b1;
                tex_id_fifo[tex_wr_ptr]  <= tp1_id;
                tex_ind_fifo[tex_wr_ptr] <= tp1_is_ind;
                tex_wr_ptr               <= tex_wr_ptr + 5'd1;
                if (!tp1_is_ind) begin
                    ctx_tex_map[tp1_id] <= stg_get_map(tp1_stg, po);
                    ctx_tex_tc[tp1_id]  <= stg_get_tc(tp1_stg, po);
                    ctx_tex_ind[tp1_id] <= tp1_use_off_r || (ind_mode_c && picmd[20]);
                end
            end

            // 3. TEX Return
            if (tex_resp_valid) begin
                logic [3:0] rid;
                rid = tex_id_fifo[tex_rd_ptr];
                tex_rd_ptr <= tex_rd_ptr + 5'd1;
                if (tex_ind_fifo[tex_rd_ptr]) begin
                    ctx_ind_bump_v[rid]   <= 1'b1;
                    ctx_st[rid]           <= CS_IND_MUL;
                    ctx_ind_mul_mask[rid] <= 1'b1;
                end else begin
                    ctx_tex_valid[rid]      <= 1'b1;
                    ctx_st[rid]             <= CS_READY_ALU;
                    ctx_ready_alu_mask[rid] <= 1'b1;
                end
            end

            // 4. INDTEX Pipelined Issue (IND0) & Completion (IND2)
            if (ind_mul_pick_v) begin
                ctx_st[ind_mul_pick_id]           <= CS_IND_CALC;
                ctx_ind_mul_mask[ind_mul_pick_id] <= 1'b0;
            end
            if (ind2_v) begin
                ctx_ind_prev_v[ind2_id]    <= 1'b1;
                ctx_use_ind_off[ind2_id]   <= 1'b1;
                ctx_st[ind2_id]            <= CS_NEED_TEX;
                ctx_need_tex_mask[ind2_id] <= 1'b1;
                ctx_need_ind_mask[ind2_id] <= 1'b0;
            end

            // 5. GX-V2 Dual-Issue ALU0A Issue (Even Lane 0 & Odd Lane 1 — disjoint context IDs!)
            for (int ln = 0; ln < 2; ln = ln + 1) begin
                if (alu0_pick_v_l[ln]) begin
                    ctx_st[alu0_pick_id_l[ln]]             <= CS_IN_ALU;
                    ctx_ready_alu_mask[alu0_pick_id_l[ln]] <= 1'b0;
                end
            end

            // 6. GX-V2 Dual-Lane ALU2 Completion (Even & Odd lanes write disjoint context slots!)
            for (int ln = 0; ln < 2; ln = ln + 1) begin
                if (alu2_v[ln]) begin
                    logic [3:0] cid;
                    cid = alu2_id_l[ln];
                    ctx_c_wr[cid][alu2_cdst_l[ln]] <= 1'b1;
                    ctx_a_wr[cid][alu2_adst_l[ln]] <= 1'b1;
                    if (alu2_stg_l[ln] == num_stages_m1) begin
                        ctx_st[cid] <= fog_en_c ? CS_WAIT_FOG : CS_DONE;
                    end else begin
                        ctx_stg[cid] <= a2_nxt_stg_l[ln];
                        if (a2_nxt_tex_en_l[ln] && a2_nxt_ind_act_l[ln]) begin
                            ctx_st[cid]            <= CS_NEED_IND;
                            ctx_need_tex_mask[cid] <= 1'b1;
                            ctx_need_ind_mask[cid] <= 1'b1;
                        end else if (a2_nxt_need_tx_l[ln]) begin
                            ctx_st[cid]            <= CS_NEED_TEX;
                            ctx_need_tex_mask[cid] <= 1'b1;
                            ctx_need_ind_mask[cid] <= 1'b0;
                        end else begin
                            ctx_st[cid]             <= CS_READY_ALU;
                            ctx_ready_alu_mask[cid] <= 1'b1;
                        end
                    end
                end
            end

            // 7. In-Order Retire (evaluates Alpha Test from registered ctx_out_rgba[retire_ptr][7:0]!)
            if (ctx_st[retire_ptr] == CS_DONE ||
               (ctx_st[retire_ptr] == CS_WAIT_FOG && ctx_fog_done[retire_ptr])) begin
                out_valid          <= 1'b1;
                out_alpha_pass     <= ret_apass_c;
                ctx_st[retire_ptr] <= CS_FREE;
                retire_ptr         <= retire_ptr + 4'd1;
                retire_mask_hi     <= (retire_ptr == 4'd15) ? 16'hFFFF : {retire_mask_hi[14:0], 1'b0};
            end
        end
    end

    assign dbg_tev_st = ctx_st[retire_ptr];

endmodule
