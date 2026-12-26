// gc_types_pkg.sv — Shared architectural constants for GameCube_KriSTer (DOL-001, 100% PL)
`timescale 1ns / 1ps

package gc_types_pkg;

    // -------------------------------------------------------------------------
    // Flipper MMIO Block Base Addresses (Physical 0x0C00_xxxx / Virtual 0xCC00_xxxx)
    // -------------------------------------------------------------------------
    localparam logic [15:0] MMIO_BLK_CP  = 16'h0000; // 0xCC00_0000 Command Processor
    localparam logic [15:0] MMIO_BLK_PE  = 16'h1000; // 0xCC00_1000 Pixel Engine
    localparam logic [15:0] MMIO_BLK_VI  = 16'h2000; // 0xCC00_2000 Video Interface
    localparam logic [15:0] MMIO_BLK_PI  = 16'h3000; // 0xCC00_3000 Processor Interface
    localparam logic [15:0] MMIO_BLK_MI  = 16'h4000; // 0xCC00_4000 Memory Interface
    localparam logic [15:0] MMIO_BLK_DSP = 16'h5000; // 0xCC00_5000 Audio DSP / ARAM DMA
    localparam logic [15:0] MMIO_BLK_DI  = 16'h6000; // 0xCC00_6000 DVD Interface (0x6000..0x63FF)
    localparam logic [15:0] MMIO_BLK_SI  = 16'h6400; // 0xCC00_6400 Serial Interface (0x6400..0x67FF)
    localparam logic [15:0] MMIO_BLK_EXI = 16'h6800; // 0xCC00_6800 External Interface (0x6800..0x6BFF)
    localparam logic [15:0] MMIO_BLK_AI  = 16'h6C00; // 0xCC00_6C00 Audio Interface (0x6C00..0x6FFF)
    localparam logic [15:0] MMIO_BLK_WGP = 16'h8000; // 0xCC00_8000 Write-Gather Pipe

    // -------------------------------------------------------------------------
    // Flipper PI Interrupt Bit Indices (0xCC00_3000 INTSR / 0xCC00_3004 INTMR)
    // -------------------------------------------------------------------------
    localparam int PI_BIT_ERR       = 0;
    localparam int PI_BIT_RSW       = 1;
    localparam int PI_BIT_DI        = 2;
    localparam int PI_BIT_SI        = 3;
    localparam int PI_BIT_EXI       = 4;
    localparam int PI_BIT_AI        = 5;
    localparam int PI_BIT_DSP       = 6;
    localparam int PI_BIT_MI        = 7;
    localparam int PI_BIT_VI        = 8;
    localparam int PI_BIT_PE_TOKEN  = 9;
    localparam int PI_BIT_PE_FINISH = 10;
    localparam int PI_BIT_CP        = 11;
    localparam int PI_BIT_DEBUG     = 12;
    localparam int PI_BIT_HSP       = 13;

    // Retail Flipper Revision Register (PI 0x2C)
    localparam logic [31:0] FLIPPER_REVISION_ID = 32'h2465_00B1;

    // IBM Gekko PPC750CXe Processor Version Register (SPR 287)
    localparam logic [31:0] GEKKO_PVR_VALUE = 32'h0008_3214;

    // -------------------------------------------------------------------------
    // GX Command Processor Opcodes (FIFO Stream)
    // -------------------------------------------------------------------------
    localparam logic [7:0] GXC_NOP         = 8'h00;
    localparam logic [7:0] GXC_LOAD_CP     = 8'h08;
    localparam logic [7:0] GXC_LOAD_XF     = 8'h10;
    localparam logic [7:0] GXC_LOAD_INDX_A = 8'h20;
    localparam logic [7:0] GXC_LOAD_INDX_B = 8'h28;
    localparam logic [7:0] GXC_LOAD_INDX_C = 8'h30;
    localparam logic [7:0] GXC_LOAD_INDX_D = 8'h38;
    localparam logic [7:0] GXC_CALL_DL     = 8'h40;
    localparam logic [7:0] GXC_INVAL_VTX   = 8'h48;
    localparam logic [7:0] GXC_LOAD_BP     = 8'h61;

    // GX Primitive Types (op[5:3] when op[7] == 1)
    localparam logic [2:0] GX_PRIM_QUADS     = 3'd0;
    localparam logic [2:0] GX_PRIM_QUADS2    = 3'd1;
    localparam logic [2:0] GX_PRIM_TRIS      = 3'd2;
    localparam logic [2:0] GX_PRIM_TRISTRIP  = 3'd3;
    localparam logic [2:0] GX_PRIM_TRIFAN    = 3'd4;
    localparam logic [2:0] GX_PRIM_LINES     = 3'd5;
    localparam logic [2:0] GX_PRIM_LINESTRIP = 3'd6;
    localparam logic [2:0] GX_PRIM_POINTS    = 3'd7;

    // GX BP Register IDs
    localparam logic [7:0] BP_GENMODE      = 8'h00;
    localparam logic [7:0] BP_IND_MTX0_A   = 8'h06;
    localparam logic [7:0] BP_IND_CMD0     = 8'h10;
    localparam logic [7:0] BP_SCISSOR_TL   = 8'h20;
    localparam logic [7:0] BP_SCISSOR_BR   = 8'h21;
    localparam logic [7:0] BP_RAS1_SS0     = 8'h25;
    localparam logic [7:0] BP_RAS1_SS1     = 8'h26;
    localparam logic [7:0] BP_RAS1_IREF    = 8'h27;
    localparam logic [7:0] BP_SU_SSIZE0    = 8'h30;
    localparam logic [7:0] BP_SU_TSIZE0    = 8'h31;
    localparam logic [7:0] BP_ZMODE        = 8'h40;
    localparam logic [7:0] BP_BLEND        = 8'h41;
    localparam logic [7:0] BP_PE_CTRL      = 8'h43;
    localparam logic [7:0] BP_DRAW_DONE    = 8'h45;
    localparam logic [7:0] BP_TOKEN        = 8'h47;
    localparam logic [7:0] BP_TOKEN_INT    = 8'h48;
    localparam logic [7:0] BP_COPY_SRC     = 8'h49;
    localparam logic [7:0] BP_COPY_SIZE    = 8'h4A;
    localparam logic [7:0] BP_COPY_DST     = 8'h4B;
    localparam logic [7:0] BP_COPY_STRIDE  = 8'h4D;
    localparam logic [7:0] BP_COPY_YSCALE  = 8'h4E;
    localparam logic [7:0] BP_CLEAR_AR     = 8'h4F;
    localparam logic [7:0] BP_CLEAR_GB     = 8'h50;
    localparam logic [7:0] BP_CLEAR_Z      = 8'h51;
    localparam logic [7:0] BP_COPY         = 8'h52;
    localparam logic [7:0] BP_FOG_PARAM0   = 8'hEE;
    localparam logic [7:0] BP_FOG_PARAM1   = 8'hEF;
    localparam logic [7:0] BP_FOG_PARAM2   = 8'hF0;
    localparam logic [7:0] BP_FOG_PARAM3   = 8'hF1;
    localparam logic [7:0] BP_FOG_COLOR    = 8'hF2;
    localparam logic [7:0] BP_ALPHACOMPARE = 8'hF3;

    // EFB Native Dimensions (GameCube 2 MB 1T-SRAM = 640 x 528 x 48-bit + 8-bit Alpha)
    localparam int EFB_WIDTH  = 640;
    localparam int EFB_HEIGHT = 528;

    // Raw Vertex Packet (CP Vertex Loader -> XF Transform & Lighting)
    typedef struct packed {
        logic [31:0]      pos_x;     // IEEE-754 FP32 (or Q16.0 screen int in bypass mode)
        logic [31:0]      pos_y;
        logic [31:0]      pos_z;
        logic [31:0]      nrm_x;     // IEEE-754 FP32 normal
        logic [31:0]      nrm_y;
        logic [31:0]      nrm_z;
        logic [7:0][31:0] tex_u;     // IEEE-754 FP32 UV0..UV7
        logic [7:0][31:0] tex_v;
        logic [7:0]       r, g, b, a;      // Vertex Color 0 (CLR0)
        logic [7:0]       r1, g1, b1, a1;  // Vertex Color 1 (CLR1)
        logic [5:0]       pos_mtx;         // Position matrix index (0..63)
        logic [7:0][5:0]  tex_mtx;         // Tex0..Tex7 matrix indices (0..63)
        logic             is_raw_screen;   // 1 = Phase-1 legacy integer screen-space vertex
    } gx_vtx_in_t;

    // Transformed Vertex (XF -> CP Primitive Assembler & Near-Plane Clipper)
    typedef struct packed {
        logic signed [15:0]      x;       // Screen pixel X
        logic signed [15:0]      y;       // Screen pixel Y
        logic [23:0]             z;       // 24-bit depth [0 .. 0xFFFFFF]
        logic [31:0]             cx;      // Clip-space X (FP32)
        logic [31:0]             cy;      // Clip-space Y (FP32)
        logic [31:0]             cz;      // Clip-space Z (FP32)
        logic [31:0]             cw;      // Clip-space W (FP32)
        logic [31:0]             inv_w;   // Perspective 1/W (FP32; 1.0f for ortho/raw)
        logic                    clip_in; // 1 = inside near plane (cz + cw >= 0 && cw > eps)
        logic [7:0]              r, g, b, a;      // Lit COLOR0 (RAS0)
        logic [7:0]              r1, g1, b1, a1;  // Lit COLOR1 (RAS1)
        logic [7:0][15:0]        u;       // Q12.4 texel U0..U7 (signed 16-bit)
        logic [7:0][15:0]        v;       // Q12.4 texel V0..V7 (signed 16-bit)
    } gx_vtx_out_t;

    // Screen-Space Perspective-Correct Triangle Packet (CP/Clipper -> EFB Rasterizer)
    typedef struct packed {
        logic signed [15:0] x0, y0;
        logic [23:0]        z0;
        logic [31:0]        inv_w0;
        logic [7:0]         r0, g0, b0, a0;
        logic [7:0]         r0_1, g0_1, b0_1, a0_1;
        logic [7:0][15:0]   u0, v0;

        logic signed [15:0] x1, y1;
        logic [23:0]        z1;
        logic [31:0]        inv_w1;
        logic [7:0]         r1, g1, b1, a1;
        logic [7:0]         r1_1, g1_1, b1_1, a1_1;
        logic [7:0][15:0]   u1, v1;

        logic signed [15:0] x2, y2;
        logic [23:0]        z2;
        logic [31:0]        inv_w2;
        logic [7:0]         r2, g2, b2, a2;
        logic [7:0]         r2_1, g2_1, b2_1, a2_1;
        logic [7:0][15:0]   u2, v2;
    } gx_tri_t;

endpackage
