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
    localparam logic [7:0] BP_GENMODE     = 8'h00;
    localparam logic [7:0] BP_SCISSOR_TL  = 8'h20;
    localparam logic [7:0] BP_SCISSOR_BR  = 8'h21;
    localparam logic [7:0] BP_ZMODE       = 8'h40;
    localparam logic [7:0] BP_BLEND       = 8'h41;
    localparam logic [7:0] BP_PE_CTRL     = 8'h43;
    localparam logic [7:0] BP_DRAW_DONE   = 8'h45;
    localparam logic [7:0] BP_TOKEN       = 8'h47;
    localparam logic [7:0] BP_TOKEN_INT   = 8'h48;
    localparam logic [7:0] BP_COPY_SRC    = 8'h49;
    localparam logic [7:0] BP_COPY_SIZE   = 8'h4A;
    localparam logic [7:0] BP_COPY_DST    = 8'h4B;
    localparam logic [7:0] BP_COPY_STRIDE = 8'h4D;
    localparam logic [7:0] BP_COPY_YSCALE = 8'h4E;
    localparam logic [7:0] BP_CLEAR_AR    = 8'h4F;
    localparam logic [7:0] BP_CLEAR_GB    = 8'h50;
    localparam logic [7:0] BP_CLEAR_Z     = 8'h51;
    localparam logic [7:0] BP_COPY        = 8'h52;

    // EFB Native Dimensions (GameCube 2 MB 1T-SRAM = 640 x 528 x 48-bit)
    localparam int EFB_WIDTH  = 640;
    localparam int EFB_HEIGHT = 528;

    // Screen-Space Triangle Packet passed from GX CP/XF to GX EFB Rasterizer
    typedef struct packed {
        logic signed [15:0] x0, y0;
        logic [23:0]        z0;
        logic [7:0]         r0, g0, b0;
        logic signed [15:0] x1, y1;
        logic [23:0]        z1;
        logic [7:0]         r1, g1, b1;
        logic signed [15:0] x2, y2;
        logic [23:0]        z2;
        logic [7:0]         r2, g2, b2;
    } gx_tri_t;

endpackage
