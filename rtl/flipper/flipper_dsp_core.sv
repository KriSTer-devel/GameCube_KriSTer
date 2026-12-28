// flipper_dsp_core.sv — 100% PL Authentic Nintendo GameCube Macronix GC-DSP Core (v3 — Wave 3 135 MHz Closure)
// Full hardware implementation of the 16-bit GameCube DSP (zero ARM emulation):
//   - 8 KB IRAM (4K x 16) + 8 KB IROM (4K x 16, pre-initialized with builtin_irom fallback)
//     + 8 KB DRAM (4K x 16) + 4 KB DROM/COEF (2K x 16 @ DMEM 0x1000..0x17FF)
//     (7 RAMB36E2 total; 0 URAM; 1 reset-free pipelined DSP48E2 MAC shared across DSP + ADPCM!)
//   - 2-stage ST_DECODE -> ST_EXEC (+ ST_MUL_P -> ST_MUL_WB) execution pipeline for 135 MHz timing closure
//   - DSP-1: 4x 16x16 SDP LUTRAM stacks (~48 LUTRAMs, 0 FFs), restricted EXT WB, 1 shared WB mux
//   - DSP-2: 1 shared 40-bit bidirectional 3-stage barrel shifter
//   - DSP-3: 1 shared reset-free pipelined DSP48E2 MAC (AREG/BREG/CREG/MREG/PREG), 1 shared 40-bit ALU/round/SR
//   - DSP-4: 1 shared 17-bit circular AGU
//   - DSP-5: 1 shared 32-reg read port, 1 shared DMEM/MMIO write mux, builtin_irom folded into u_irom BRAM
//   - Complete GC-DSP ISA: ALL 118+ main opcodes & ALL 15+ parallel EXT ops (bit-exact vs Dolphin/v2)
`timescale 1ns / 1ps

module gc_dsp_bram_4kx16 (
    input  logic        clk,
    input  logic        we,
    input  logic [11:0] addr,
    input  logic [15:0] wdata,
    output logic [15:0] rdata
);
    (* ram_style = "block" *) logic [15:0] mem [0:4095];
    always_ff @(posedge clk) begin
        if (we) mem[addr] <= wdata;
        rdata <= mem[addr];
    end
endmodule

module gc_dsp_irom_4kx16 (
    input  logic        clk,
    input  logic        we,
    input  logic [11:0] addr,
    input  logic [15:0] wdata,
    output logic [15:0] rdata
);
    (* ram_style = "block" *) logic [15:0] mem [0:4095];
    initial begin
        for (int ii = 0; ii < 4096; ii = ii + 1) mem[ii] = 16'h0000;
        // Clean-Room Built-In IROM Fallback (0x8071FEED + 0x80F3 ucode loader)
        mem[12'h000] = 16'h0092; // LRI $cr, 0x00FF
        mem[12'h001] = 16'h00FF;
        mem[12'h002] = 16'h1205; // SBCLR #5 (mask ext IRQ)
        mem[12'h003] = 16'h8100; // CLR $ac0
        mem[12'h004] = 16'h16FC; // SI @0xFFFC, 0x8071
        mem[12'h005] = 16'h8071;
        mem[12'h006] = 16'h16FD; // SI @0xFFFD, 0xFEED
        mem[12'h007] = 16'hFEED;
        mem[12'h008] = 16'h02BF; // CALL 0x8078 (wait CPU mail)
        mem[12'h009] = 16'h8078;
        mem[12'h00A] = 16'h00DF; // LR $ac1.m, @0xFFFF
        mem[12'h00B] = 16'hFFFF;
        mem[12'h00C] = 16'h0380; // CMPI $ac1.m, 0xA001
        mem[12'h00D] = 16'hA001;
        mem[12'h00E] = 16'h0294; // JNZ 0x8018
        mem[12'h00F] = 16'h8018;
        mem[12'h010] = 16'h02BF; // CALL 0x8078
        mem[12'h011] = 16'h8078;
        mem[12'h012] = 16'h00C4; // LR $ix0, @0xFFFE
        mem[12'h013] = 16'hFFFE;
        mem[12'h014] = 16'h00C5; // LR $ix1, @0xFFFF
        mem[12'h015] = 16'hFFFF;
        mem[12'h016] = 16'h029F; // JMP 0x8008
        mem[12'h017] = 16'h8008;
        mem[12'h018] = 16'h0380; // CMPI $ac1.m, 0xC002
        mem[12'h019] = 16'hC002;
        mem[12'h01A] = 16'h0294; // JNZ 0x8022
        mem[12'h01B] = 16'h8022;
        mem[12'h01C] = 16'h02BF; // CALL 0x8078
        mem[12'h01D] = 16'h8078;
        mem[12'h01E] = 16'h00C6; // LR $ix2, @0xFFFF
        mem[12'h01F] = 16'hFFFF;
        mem[12'h020] = 16'h029F; // JMP 0x8008
        mem[12'h021] = 16'h8008;
        mem[12'h022] = 16'h0380; // CMPI $ac1.m, 0xA002
        mem[12'h023] = 16'hA002;
        mem[12'h024] = 16'h0294; // JNZ 0x802C
        mem[12'h025] = 16'h802C;
        mem[12'h026] = 16'h02BF; // CALL 0x8078
        mem[12'h027] = 16'h8078;
        mem[12'h028] = 16'h00C7; // LR $ix3, @0xFFFF
        mem[12'h029] = 16'hFFFF;
        mem[12'h02A] = 16'h029F; // JMP 0x8008
        mem[12'h02B] = 16'h8008;
        mem[12'h02C] = 16'h0380; // CMPI $ac1.m, 0xB002
        mem[12'h02D] = 16'hB002;
        mem[12'h02E] = 16'h0294; // JNZ 0x8036
        mem[12'h02F] = 16'h8036;
        mem[12'h030] = 16'h02BF; // CALL 0x8078
        mem[12'h031] = 16'h8078;
        mem[12'h032] = 16'h00D8; // LR $ax0.l, @0xFFFF
        mem[12'h033] = 16'hFFFF;
        mem[12'h034] = 16'h029F; // JMP 0x8008
        mem[12'h035] = 16'h8008;
        mem[12'h036] = 16'h0380; // CMPI $ac1.m, 0xD001
        mem[12'h037] = 16'hD001;
        mem[12'h038] = 16'h0294; // JNZ 0x8008
        mem[12'h039] = 16'h8008;
        mem[12'h03A] = 16'h02BF; // CALL 0x8078
        mem[12'h03B] = 16'h8078;
        mem[12'h03C] = 16'h00C0; // LR $ar0, @0xFFFF (entry PC)
        mem[12'h03D] = 16'hFFFF;
        mem[12'h03E] = 16'h16C9; // SI @0xFFC9, 0x0002 (MEM1->IRAM)
        mem[12'h03F] = 16'h0002;
        mem[12'h040] = 16'h00E4; // SR @0xFFCE, $ix0
        mem[12'h041] = 16'hFFCE;
        mem[12'h042] = 16'h00E5; // SR @0xFFCF, $ix1
        mem[12'h043] = 16'hFFCF;
        mem[12'h044] = 16'h00E6; // SR @0xFFCD, $ix2
        mem[12'h045] = 16'hFFCD;
        mem[12'h046] = 16'h00E7; // SR @0xFFCB, $ix3
        mem[12'h047] = 16'hFFCB;
        mem[12'h048] = 16'h26C9; // LRS $ac0.m, @0xFFC9
        mem[12'h049] = 16'h02A0; // ANDF $ac0.m, 0x0004 (LZ=1 when busy==0)
        mem[12'h04A] = 16'h0004;
        mem[12'h04B] = 16'h029C; // JLNZ 0x8048
        mem[12'h04C] = 16'h8048;
        mem[12'h04D] = 16'h170F; // JMPR $ar0
        // 0x8078: wait_cpu_mail (until CMBH[15] == 1)
        mem[12'h078] = 16'h26FE; // LRS $ac0.m, @0xFFFE
        mem[12'h079] = 16'h02A0; // ANDF $ac0.m, 0x8000 (LZ=1 when bit15==0)
        mem[12'h07A] = 16'h8000;
        mem[12'h07B] = 16'h029D; // JLZ 0x8078 (loop while bit15==0)
        mem[12'h07C] = 16'h8078;
        mem[12'h07D] = 16'h02DF; // RET
    end
    always_ff @(posedge clk) begin
        if (we) mem[addr] <= wdata;
        rdata <= mem[addr];
    end
endmodule

module gc_dsp_bram_2kx16 (
    input  logic        clk,
    input  logic        we,
    input  logic [10:0] addr,
    input  logic [15:0] wdata,
    output logic [15:0] rdata
);
    (* ram_style = "block" *) logic [15:0] mem [0:2047];
    always_ff @(posedge clk) begin
        if (we) mem[addr] <= wdata;
        rdata <= mem[addr];
    end
endmodule

module gc_dsp_stack_16x16 (
    input  logic        clk,
    input  logic        we,
    input  logic [3:0]  waddr,
    input  logic [15:0] wdata,
    input  logic [3:0]  raddr,
    output logic [15:0] rdata
);
    (* ram_style = "distributed" *) logic [15:0] mem [0:15];
    initial begin
        for (int ii = 0; ii < 16; ii = ii + 1) mem[ii] = 16'd0;
    end
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
    end
    assign rdata = mem[raddr];
endmodule

module flipper_dsp_core (
    input  logic        clk,
    input  logic        rst_n,

    // Control from flipper_dsp MMIO (0xCC00_500A DSP_CSR)
    input  logic        dsp_reset,        // Soft reset (CSR[0])
    input  logic        dsp_halt,         // Halt execution (CSR[2])
    input  logic        dsp_boot_irom,    // 1=boot 0x8000 (IROM), 0=boot 0x0000 (IRAM)
    input  logic        dsp_pi_int,       // External interrupt from CPU (CSR[1] PIINT)
    output logic        dsp_pi_int_ack,   // Clears CSR[1] PIINT when DSP takes vector 0x000E
    output logic        dsp_dma_busy,     // Reflected in CSR[9]
    output logic        dsp_irq_pulse,    // Pulses when DSP writes 1 to 0xFFFB (DIRQ)

    // CPU -> DSP Mailbox (written by Gekko at 0xCC00_5000/5002)
    input  logic [31:0] cpu_mbox_data,
    input  logic        cpu_mbox_valid,
    output logic        cpu_mbox_rd_lo,   // Clears cpu_mbox_valid when DSP reads 0xFFFF (CMBL)

    // DSP -> CPU Mailbox (read by Gekko at 0xCC00_5004/5006)
    output logic [15:0] dsp_mbox_hi,
    output logic [15:0] dsp_mbox_lo,
    input  logic        dsp_mbox_valid,
    output logic        dsp_mbox_wr_hi,
    output logic        dsp_mbox_wr_lo,

    // External Memory Bus (26-bit: [25]=0 -> 24 MB MEM1, [25]=1 -> 16 MB ARAM)
    output logic        mem_req,
    output logic        mem_we,
    output logic [25:0] mem_addr,
    output logic [31:0] mem_wdata,
    input  logic        mem_ready,
    input  logic [31:0] mem_rdata,

    // Runtime IROM / DROM Loader (loaded by host before booting)
    input  logic        rom_load_we,
    input  logic        rom_load_is_drom, // 0 = IROM (4K x 16), 1 = DROM/COEF (2K x 16)
    input  logic [11:0] rom_load_addr,
    input  logic [15:0] rom_load_data,

    // Debug
    output logic [15:0] dbg_pc,
    output logic [31:0] dbg_insns
);

    logic        dma_active;
    assign dsp_dma_busy = dma_active;

    // =========================================================================
    // 1. On-Chip BRAMs (7 RAMB36E2 total: IRAM 4K, IROM 4K, DRAM 4K, DROM 2K)
    // =========================================================================
    logic        iram_we, irom_we, dram_we, drom_we;
    logic [11:0] iram_addr, irom_addr, dram_addr;
    logic [10:0] drom_addr;
    logic [15:0] iram_wdata, irom_wdata, dram_wdata, drom_wdata;
    logic [15:0] iram_rdata, irom_rdata, dram_rdata, drom_rdata;

    gc_dsp_bram_4kx16 u_iram (.clk(clk), .we(iram_we), .addr(iram_addr), .wdata(iram_wdata), .rdata(iram_rdata));
    gc_dsp_irom_4kx16 u_irom (.clk(clk), .we(irom_we), .addr(irom_addr), .wdata(irom_wdata), .rdata(irom_rdata));
    gc_dsp_bram_4kx16 u_dram (.clk(clk), .we(dram_we), .addr(dram_addr), .wdata(dram_wdata), .rdata(dram_rdata));
    gc_dsp_bram_2kx16 u_drom (.clk(clk), .we(drom_we), .addr(drom_addr), .wdata(drom_wdata), .rdata(drom_rdata));

    // =========================================================================
    // 2. Architectural Register File & 4x 16x16 LUTRAM Stacks (DSP-1)
    // =========================================================================
    logic [15:0] pc;
    logic [15:0] ar [0:3];
    logic [15:0] ix [0:3];
    logic [15:0] wr [0:3];
    logic        st_we    [0:3];
    logic [3:0]  st_waddr [0:3];
    logic [15:0] st_wdata [0:3];
    logic [3:0]  st_raddr [0:3];
    logic [15:0] st_rdata [0:3];
    logic [3:0]  st_sp    [0:3];

    gc_dsp_stack_16x16 u_st0 (.clk(clk), .we(st_we[0]), .waddr(st_waddr[0]), .wdata(st_wdata[0]), .raddr(st_raddr[0]), .rdata(st_rdata[0]));
    gc_dsp_stack_16x16 u_st1 (.clk(clk), .we(st_we[1]), .waddr(st_waddr[1]), .wdata(st_wdata[1]), .raddr(st_raddr[1]), .rdata(st_rdata[1]));
    gc_dsp_stack_16x16 u_st2 (.clk(clk), .we(st_we[2]), .waddr(st_waddr[2]), .wdata(st_wdata[2]), .raddr(st_raddr[2]), .rdata(st_rdata[2]));
    gc_dsp_stack_16x16 u_st3 (.clk(clk), .we(st_we[3]), .waddr(st_waddr[3]), .wdata(st_wdata[3]), .raddr(st_raddr[3]), .rdata(st_rdata[3]));

    logic [15:0] cr;         // Reg 0x12: CR (config/page reg; bits 7:0 = LRS/SRS page)
    logic [15:0] sr;         // Reg 0x13: SR
    logic [15:0] prod_l, prod_m1, prod_h, prod_m2;
    logic [15:0] ax_l [0:1]; // Reg 0x18..0x19
    logic [15:0] ax_h [0:1]; // Reg 0x1A..0x1B
    logic [39:0] ac   [0:1]; // 40-bit accumulators ({ach[7:0], acm[15:0], acl[15:0]})

    // Exact Dolphin/Hardware SR Bit Indices
    localparam int SR_C     = 0;  // 0x0001 Carry
    localparam int SR_V     = 1;  // 0x0002 Overflow
    localparam int SR_Z     = 2;  // 0x0004 Arith Zero
    localparam int SR_N     = 3;  // 0x0008 Sign (Negative)
    localparam int SR_S32   = 4;  // 0x0010 Over S32
    localparam int SR_T2B   = 5;  // 0x0020 Top 2 bits equal
    localparam int SR_LZ    = 6;  // 0x0040 Logic Zero (ANDF/ANDCF)
    localparam int SR_VS    = 7;  // 0x0080 Overflow Sticky
    localparam int SR_INT   = 9;  // 0x0200 Interrupt Enable
    localparam int SR_EXT   = 11; // 0x0800 External Interrupt Enable (SBCLR/SBSET #5!)
    localparam int SR_MUL   = 13; // 0x2000 Mul Modify (0 = x2 [M2], 1 = x1 [M0])
    localparam int SR_S40   = 14; // 0x4000 40-bit mode (0 = 16b [SET16], 1 = 40b [SET40])
    localparam int SR_UMUL  = 15; // 0x8000 Unsigned MULX (0 = signed [CLR15], 1 = unsigned [SET15])

    // =========================================================================
    // 3. Internal DSP MMIO Registers (0xFFA0..0xFFFF)
    // =========================================================================
    logic [15:0]        acc_coef [0:15]; // 0xFFA0..0xFFAF
    logic [15:0]        reg_dscr;        // 0xFFC9
    logic [15:0]        reg_dsbl;        // 0xFFCB
    logic [15:0]        reg_dspa;        // 0xFFCD
    logic [15:0]        reg_dsmah;       // 0xFFCE
    logic [15:0]        reg_dsmal;       // 0xFFCF
    logic [15:0]        acc_fmt;         // 0xFFD1 ACFMT
    logic [15:0]        acc_unk;         // 0xFFD2 ACUNK (default 3)
    logic [31:0]        acc_start;       // 0xFFD4/0xFFD5 ACSAH/L
    logic [31:0]        acc_end;         // 0xFFD6/0xFFD7 ACEAH/L
    logic [31:0]        acc_curr;        // 0xFFD8/0xFFD9 ACCAH/L
    logic [15:0]        acc_pred;        // 0xFFDA PRED_SCALE
    logic signed [15:0] acc_yn1;         // 0xFFDB YN1
    logic signed [15:0] acc_yn2;         // 0xFFDC YN2
    logic signed [15:0] acc_gain;        // 0xFFDE GAIN
    logic [15:0]        acc_in;          // 0xFFDF ACIN
    logic [15:0]        reg_amdm;        // 0xFFEF AMDM
    logic               acc_reads_stopped;
    logic               exc_acc_ovf_pend; // Exception 5 (0x000A) pending
    logic               exc_raw_rd_pend;  // Exception 3 (0x0006) pending
    logic               exc_raw_wr_pend;  // Exception 4 (0x0008) pending

    // DMA Engine State
    logic        dma_dir_to_mem;
    logic        dma_is_iram;
    logic [15:0] dma_words_rem;
    logic [11:0] dma_dsp_ptr;
    logic [24:0] dma_mem_ptr;
    logic [2:0]  dma_phase;
    logic [15:0] dma_hi_word;

    // =========================================================================
    // 4. Small Pure-Bitwise Helper Functions
    // =========================================================================
    function automatic logic cond_true(input logic [3:0] cc, input logic [15:0] s);
        logic is_less, cond_b;
        is_less = s[SR_V] ^ s[SR_N];
        cond_b  = (!(s[SR_S32] || s[SR_T2B])) || s[SR_Z];
        case (cc)
            4'h0: return !is_less;
            4'h1: return is_less;
            4'h2: return !is_less && !s[SR_Z];
            4'h3: return is_less || s[SR_Z];
            4'h4: return !s[SR_Z];
            4'h5: return s[SR_Z];
            4'h6: return !s[SR_C];
            4'h7: return s[SR_C];
            4'h8: return !s[SR_S32];
            4'h9: return s[SR_S32];
            4'hA: return !cond_b;
            4'hB: return cond_b;
            4'hC: return !s[SR_LZ];
            4'hD: return s[SR_LZ];
            4'hE: return s[SR_V];
            4'hF: return 1'b1;
        endcase
    endfunction

    function automatic logic [15:0] update_sr40(input logic [15:0] old_sr, input logic [39:0] res, input logic c, input logic v);
        logic [15:0] ns;
        ns = old_sr & 16'hFFC0;
        if (c)                          ns[SR_C]   = 1'b1;
        if (v) begin                    ns[SR_V]   = 1'b1; ns[SR_VS] = 1'b1; end
        if (res == 40'd0)               ns[SR_Z]   = 1'b1;
        if (res[39])                    ns[SR_N]   = 1'b1;
        if (res[39:31] != {9{res[31]}}) ns[SR_S32] = 1'b1;
        if (res[31] == res[30])         ns[SR_T2B] = 1'b1;
        return ns;
    endfunction

    function automatic logic op_needs_imm16(input logic [15:0] op);
        if ((op & 16'hFFE0) == 16'h0060) return 1'b1; // BLOOP
        if ((op & 16'hFFE0) == 16'h0080) return 1'b1; // LRI
        if ((op & 16'hFFE0) == 16'h00C0) return 1'b1; // LR
        if ((op & 16'hFFE0) == 16'h00E0) return 1'b1; // SR
        if ((op & 16'hFEFF) == 16'h0200) return 1'b1; // ADDI
        if ((op & 16'hFEFF) == 16'h0220) return 1'b1; // XORI
        if ((op & 16'hFEFF) == 16'h0240) return 1'b1; // ANDI
        if ((op & 16'hFEFF) == 16'h0260) return 1'b1; // ORI
        if ((op & 16'hFEFF) == 16'h0280) return 1'b1; // CMPI
        if ((op & 16'hFEFF) == 16'h02A0) return 1'b1; // ANDF
        if ((op & 16'hFEFF) == 16'h02C0) return 1'b1; // ANDCF
        if ((op & 16'hFFF0) == 16'h0290) return 1'b1; // JMPcc
        if ((op & 16'hFFF0) == 16'h02B0) return 1'b1; // CALLcc
        if ((op & 16'hFF00) == 16'h1100) return 1'b1; // BLOOPI
        if ((op & 16'hFF00) == 16'h1600) return 1'b1; // SI
        return 1'b0;
    endfunction

    function automatic logic op_is_extendable(input logic [15:0] op);
        return (op[15:12] >= 4'h3);
    endfunction

    function automatic logic [7:0] get_ext_op(input logic [15:0] op);
        if (op[15:12] == 4'h3) return {1'b0, op[6:0]};
        else if (op[15:12] >= 4'h4) return op[7:0];
        else return 8'h00;
    endfunction

    // =========================================================================
    // 5. Execution FSM State & Pipeline Registers
    // =========================================================================
    typedef enum logic [4:0] {
        ST_FETCH_ADDR,
        ST_FETCH_BRAM,
        ST_FETCH_WAIT,
        ST_FETCH2_ADDR,
        ST_FETCH2_WAIT,
        ST_EXT_PRE,
        ST_EXT_R1_WAIT,
        ST_EXT_R2_WAIT,
        ST_EXT_LS_WR,
        ST_DECODE,
        ST_EXEC,
        ST_MUL_P,
        ST_MUL_WB,
        ST_MEM_WAIT,
        ST_MEM2_WAIT,
        ST_IMEM_WAIT,
        ST_IMEM2_WAIT,
        ST_ACC_WAIT,
        ST_ACC_CALC0,
        ST_ACC_CALC1,
        ST_ACC_CALC2,
        ST_ACC_CALC3,
        ST_ACC_CALC4,
        ST_ACC_WB,
        ST_ACC_PRED_WAIT,
        ST_ACC_WR_WAIT,
        ST_DMA_RUN
    } dsp_state_t;

    typedef enum logic [3:0] {
        ALU_NOP     = 4'd0,
        ALU_ADD     = 4'd1,
        ALU_ADD_NCV = 4'd2,
        ALU_SUB     = 4'd3,
        ALU_SUB_NCV = 4'd4,
        ALU_PASS_B  = 4'd5,
        ALU_ROUND   = 4'd6,
        ALU_SHIFT   = 4'd7,
        ALU_XOR16   = 4'd8,
        ALU_AND16   = 4'd9,
        ALU_OR16    = 4'd10,
        ALU_NOT16   = 4'd11,
        ALU_TST16   = 4'd12,
        ALU_ANDF    = 4'd13,
        ALU_ANDCF   = 4'd14
    } alu_op_t;

    typedef enum logic [1:0] {
        AGU_INC = 2'd0,
        AGU_DEC = 2'd1,
        AGU_ADD = 2'd2,
        AGU_SUB = 2'd3
    } agu_op_t;

    dsp_state_t  state;
    logic [15:0] op1, op2;
    logic [15:0] next_pc;
    logic        if_skip_next;
    logic        halted_internal;
    logic        skip_loop_zero;

    // Memory read context
    logic [15:0] mem_rd_addr;
    logic [4:0]  mem_rd_dst;
    logic        mem_rd_extend;
    logic        mem_rd_ext_slot;
    logic [15:0] ext_r2_addr;
    logic        ext_need_r2;
    logic        ext_ls_wr_pend;
    logic [15:0] ext_ls_wr_addr;
    logic [15:0] ext_ls_wr_val;
    logic        ext_ar3_agu_pend;
    logic        ext_ar3_agu_add;

    // DSP-1: Typed Parallel EXT Backlog (EXT only ever writes AR0..3, AX0..1, AC0..1!)
    logic        ext_ar0_en;
    logic [1:0]  ext_ar0_idx;
    logic [15:0] ext_ar0_val;
    logic        ext_ar3_en;
    logic [15:0] ext_ar3_val;
    logic        ext_d0_en;
    logic [2:0]  ext_d0_reg;  // 0..3: ax_l0/1, ax_h0/1; 4..5: ac0/1.l; 6..7: ac0/1.m
    logic [15:0] ext_d0_val;
    logic        ext_d0_ext;
    logic        ext_d1_en;
    logic [1:0]  ext_d1_reg;  // 0..3: ax_l0/1, ax_h0/1
    logic [15:0] ext_d1_val;

    // Accelerator context (control FFs reset; pure datapath FFs reset-free below)
    logic        acc_is_raw;
    logic        acc_return_to_ext;
    logic        acc_is_adpcm_r;
    logic [1:0]  acc_gshift_sel_r;
    logic        acc_wr_phase;

    // Reset-free datapath pipeline registers (ST_DECODE -> ST_EXEC & Accelerator)
    logic [39:0]        dec_alu_a_r, dec_alu_b_r;
    alu_op_t            dec_alu_op_r;
    logic               dec_alu_dst_r;
    logic               dec_alu_wr_ac_r;
    logic [5:0]         dec_sh_amt_r;
    logic               dec_sh_right_r;
    logic               dec_sh_arith_r;
    logic [15:0]        dec_v16_r;
    logic [15:0]        dec_ea_r;
    logic [15:0]        dec_agu_res_r;
    logic               dec_ar_we_r;
    logic [1:0]         dec_ar_dst_r;
    logic               dec_pop_reg_en_r;
    logic [1:0]         dec_pop_reg_idx_r;
    logic               dec_wb_en_r;
    logic [4:0]         dec_wb_reg_r;
    logic               dec_is_dmem_rd_r;
    logic               dec_is_imem_rd_r;
    logic [4:0]         dec_rd_dst_r;
    logic               dec_is_dmem_wr_r;
    logic               dec_is_halt_r;
    logic               dec_is_loop_r;
    logic               dec_loop_is_block_r;
    logic               dec_is_ifcc_r;
    logic               dec_is_jmp_r;
    logic               dec_is_call_r;
    logic               dec_is_ret_r;
    logic               dec_is_rti_r;
    logic               dec_cond_ok_r;
    logic               dec_sr_bit_we_r;
    logic [3:0]         dec_sr_bit_idx_r;
    logic               dec_sr_bit_val_r;
    logic               dec_is_clrp_r;
    logic               dec_is_mul_r;
    logic               dec_loop_repeat_r;
    logic               dec_loop_end_pop_r;
    logic [15:0]        dec_eff_next_pc_r;
    logic [3:0]         dec_sp0_eff_r;
    logic [15:0]        dec_st0_val_r;
    logic [15:0]        dec_st1_val_r;
    logic [15:0]        dec_st3_dec_r;

    // Reset-free Accelerator datapath registers (feed shared DSP48E2 MAC cleanly)
    logic [31:0]        acc_next_curr_lat;
    logic [3:0]         acc_step_lat;
    logic [15:0]        acc_val_lat;
    logic [15:0]        acc_raw_lat;
    logic signed [15:0] acc_c1_lat, acc_c2_lat;
    logic signed [17:0] acc_scale_lat;
    logic signed [35:0] acc_iir_r;

    logic [31:0] insn_cnt;
    assign dbg_pc    = pc;
    assign dbg_insns = insn_cnt;

    logic        core_run_c;
    assign core_run_c = rst_n && !dsp_reset && !dsp_halt && !halted_internal &&
                        !(dma_active && (state == ST_FETCH_ADDR || state == ST_DMA_RUN));

    // =========================================================================
    // 6. Shared Datapath Units (DSP-1..5)
    // =========================================================================

    // -------------------------------------------------------------------------
    // 6a. Single Shared 24-bit Product Reconstruction (replaces 16x get_prod)
    // -------------------------------------------------------------------------
    logic [39:0] prod_cur_c;
    always_comb begin
        logic [23:0] hi_sum;
        hi_sum     = {prod_h[7:0], 16'd0} + {8'd0, prod_m1} + {8'd0, prod_m2};
        prod_cur_c = {hi_sum, prod_l};
    end

    // -------------------------------------------------------------------------
    // 6b. Hardware Loop Check & Stack LUTRAM Read Addresses (ST_DECODE)
    // -------------------------------------------------------------------------
    logic        loop_match_c, loop_repeat_c, loop_end_pop_c;
    logic [15:0] eff_next_pc_c;
    logic [3:0]  sp0_eff_c;
    logic        is_ret_rti_c;

    assign is_ret_rti_c   = ((op1 & 16'hFFF0) == 16'h02D0) || ((op1 & 16'hFFF0) == 16'h02F0);
    assign loop_match_c   = (st_sp[2] != 4'd0) && (st_sp[3] != 4'd0) && ((next_pc - 16'd1) == st_rdata[2]);
    assign loop_repeat_c  = loop_match_c && (st_rdata[3] > 16'd1);
    assign loop_end_pop_c = loop_match_c && (st_rdata[3] <= 16'd1);
    assign sp0_eff_c      = loop_end_pop_c ? (st_sp[0] - 4'd1) : st_sp[0];
    assign eff_next_pc_c  = loop_repeat_c  ? st_rdata[0]       : next_pc;

    assign st_raddr[0] = (loop_end_pop_c && is_ret_rti_c) ? (st_sp[0] - 4'd2) : (st_sp[0] - 4'd1);
    assign st_raddr[1] = st_sp[1] - 4'd1;
    assign st_raddr[2] = st_sp[2] - 4'd1;
    assign st_raddr[3] = st_sp[3] - 4'd1;

    // -------------------------------------------------------------------------
    // 6c. DSP-5b: Single Shared 32-Register Read Port (replaces 17x reg_read)
    // -------------------------------------------------------------------------
    logic [4:0]  reg_rd_idx;
    logic [15:0] reg_rd_val;

    always_comb begin
        logic [7:0] ext_r;
        ext_r      = get_ext_op(op1);
        reg_rd_idx = op1[4:0];

        if (state == ST_EXT_PRE) begin
            if ((ext_r & 8'hF0) == 8'h10)      reg_rd_idx = 5'd28 + {3'd0, ext_r[1:0]};
            else if ((ext_r & 8'hE0) == 8'h20) reg_rd_idx = 5'd28 + {3'd0, ext_r[4:3]};
            else if ((ext_r & 8'hC0) == 8'h80) reg_rd_idx = 5'd30 + {4'd0, ext_r[0]};
        end else begin
            // ST_DECODE
            if ((op1 & 16'hFFE0) == 16'h0040 || (op1 & 16'hFFE0) == 16'h0060 ||
                (op1 & 16'hFFE0) == 16'h00E0 || (op1 & 16'hFE00) == 16'h1A00 ||
                (op1 & 16'hFC00) == 16'h1C00)
                reg_rd_idx = op1[4:0];
            else if ((op1 & 16'hFF00) == 16'h1700)
                reg_rd_idx = {2'b00, op1[7:5]};
            else if ((op1 & 16'hFC00) == 16'h2800)
                reg_rd_idx = {4'b1000, op1[8]};
            else if ((op1 & 16'hFC00) == 16'h2C00)
                reg_rd_idx = {3'b111, op1[9:8]};
            else if (op1[15:11] == 5'b01000 || op1[15:11] == 5'b01010 || op1[15:11] == 5'b01100)
                reg_rd_idx = {3'b110, op1[10:9]};
        end
    end

    // Shared SET40-saturated ac[0/1].m (shared by reg_rd_val and MULC*/MADDC/MSUBC -> off 32:1 mux critical path!)
    logic [15:0] acm0_sat_c, acm1_sat_c;
    always_comb begin
        if (sr[SR_S40] && (ac[0][39:31] != {9{ac[0][31]}}))
            acm0_sat_c = ac[0][39] ? 16'h8000 : 16'h7FFF;
        else
            acm0_sat_c = ac[0][31:16];

        if (sr[SR_S40] && (ac[1][39:31] != {9{ac[1][31]}}))
            acm1_sat_c = ac[1][39] ? 16'h8000 : 16'h7FFF;
        else
            acm1_sat_c = ac[1][31:16];
    end

    always_comb begin
        case (reg_rd_idx)
            5'd0, 5'd1, 5'd2, 5'd3:     reg_rd_val = ar[reg_rd_idx[1:0]];
            5'd4, 5'd5, 5'd6, 5'd7:     reg_rd_val = ix[reg_rd_idx[1:0]];
            5'd8, 5'd9, 5'd10, 5'd11:   reg_rd_val = wr[reg_rd_idx[1:0]];
            5'd12, 5'd13, 5'd14, 5'd15: reg_rd_val = (st_sp[reg_rd_idx[1:0]] != 4'd0) ? st_rdata[reg_rd_idx[1:0]] : 16'd0;
            5'd16: reg_rd_val = {{8{ac[0][39]}}, ac[0][39:32]};
            5'd17: reg_rd_val = {{8{ac[1][39]}}, ac[1][39:32]};
            5'd18: reg_rd_val = cr;
            5'd19: reg_rd_val = sr;
            5'd20: reg_rd_val = prod_l;
            5'd21: reg_rd_val = prod_m1;
            5'd22: reg_rd_val = {{8{prod_h[7]}}, prod_h[7:0]};
            5'd23: reg_rd_val = prod_m2;
            5'd24: reg_rd_val = ax_l[0];
            5'd25: reg_rd_val = ax_l[1];
            5'd26: reg_rd_val = ax_h[0];
            5'd27: reg_rd_val = ax_h[1];
            5'd28: reg_rd_val = ac[0][15:0];
            5'd29: reg_rd_val = ac[1][15:0];
            5'd30: reg_rd_val = acm0_sat_c;
            5'd31: reg_rd_val = acm1_sat_c;
        endcase
    end

    // -------------------------------------------------------------------------
    // 6d. DSP-4: Single Shared 17-bit Circular AGU (27x 32-bit -> 1x 17-bit)
    // -------------------------------------------------------------------------
    agu_op_t     agu_op;
    logic [1:0]  agu_ar_idx, agu_ix_idx;
    logic [15:0] agu_res;

    always_comb begin
        logic [7:0] ext_c;
        agu_op     = AGU_INC;
        agu_ar_idx = 2'd0;
        agu_ix_idx = 2'd0;
        ext_c      = get_ext_op(op1);

        if (state == ST_EXT_PRE) begin
            if ((ext_c & 8'hFC) == 8'h04) begin
                agu_op = AGU_DEC; agu_ar_idx = ext_c[1:0]; agu_ix_idx = ext_c[1:0];
            end else if ((ext_c & 8'hFC) == 8'h08) begin
                agu_op = AGU_INC; agu_ar_idx = ext_c[1:0]; agu_ix_idx = ext_c[1:0];
            end else if ((ext_c & 8'hFC) == 8'h0C) begin
                agu_op = AGU_ADD; agu_ar_idx = ext_c[1:0]; agu_ix_idx = ext_c[1:0];
            end else if ((ext_c & 8'hE0) == 8'h20) begin
                agu_op = ext_c[2] ? AGU_ADD : AGU_INC; agu_ar_idx = ext_c[1:0]; agu_ix_idx = ext_c[1:0];
            end else if ((ext_c & 8'hC0) == 8'h40) begin
                agu_op = ext_c[2] ? AGU_ADD : AGU_INC; agu_ar_idx = ext_c[1:0]; agu_ix_idx = ext_c[1:0];
            end else if ((ext_c & 8'hC0) == 8'h80) begin
                agu_op = ext_c[2] ? AGU_ADD : AGU_INC; agu_ar_idx = 2'd0; agu_ix_idx = 2'd0;
            end else if ((ext_c & 8'hC0) == 8'hC0) begin
                agu_op     = ext_c[2] ? AGU_ADD : AGU_INC;
                agu_ar_idx = (ext_c[1:0] == 2'b11) ? {1'b0, ext_c[5]} : ext_c[1:0];
                agu_ix_idx = agu_ar_idx;
            end
        end else if (state == ST_EXT_R1_WAIT) begin
            agu_op     = ext_ar3_agu_add ? AGU_ADD : AGU_INC;
            agu_ar_idx = 2'd3;
            agu_ix_idx = 2'd3;
        end else begin
            // ST_DECODE
            if ((op1 & 16'hFFFC) == 16'h0004) begin
                agu_op = AGU_DEC; agu_ar_idx = op1[1:0]; agu_ix_idx = op1[1:0];
            end else if ((op1 & 16'hFFFC) == 16'h0008) begin
                agu_op = AGU_INC; agu_ar_idx = op1[1:0]; agu_ix_idx = op1[1:0];
            end else if ((op1 & 16'hFFFC) == 16'h000C) begin
                agu_op = AGU_SUB; agu_ar_idx = op1[1:0]; agu_ix_idx = op1[1:0];
            end else if ((op1 & 16'hFFF0) == 16'h0010) begin
                agu_op = AGU_ADD; agu_ar_idx = op1[1:0]; agu_ix_idx = op1[3:2];
            end else if ((op1 & 16'hFEF0) == 16'h0210) begin
                agu_ar_idx = op1[1:0]; agu_ix_idx = op1[1:0];
                case (op1[3:2])
                    2'd1:    agu_op = AGU_DEC;
                    2'd2:    agu_op = AGU_INC;
                    default: agu_op = AGU_ADD;
                endcase
            end else if ((op1 & 16'hFE00) == 16'h1800 || (op1 & 16'hFE00) == 16'h1A00) begin
                agu_ar_idx = op1[6:5]; agu_ix_idx = op1[6:5];
                case (op1[8:7])
                    2'd1:    agu_op = AGU_DEC;
                    2'd2:    agu_op = AGU_INC;
                    default: agu_op = AGU_ADD;
                endcase
            end
        end
    end

    always_comb begin
        logic [16:0] a17, w17, ix17, mx17, wp1;
        logic [16:0] b17, nar, dar, nar_p, nar_m;
        logic        is_sub_op, do_sub_wrap, do_add_wrap, neg_branch;

        a17  = {1'b0, ar[agu_ar_idx]};
        w17  = {1'b0, wr[agu_ar_idx]};
        ix17 = {ix[agu_ix_idx][15], ix[agu_ix_idx]};
        mx17 = {wr[agu_ar_idx][15:1], 2'b10};
        wp1  = w17 + 17'd1;

        case (agu_op)
            AGU_INC: begin b17 = 17'd1; is_sub_op = 1'b0; end
            AGU_DEC: begin b17 = w17;   is_sub_op = 1'b0; end
            AGU_ADD: begin b17 = ix17;  is_sub_op = 1'b0; end
            AGU_SUB: begin b17 = ~ix17; is_sub_op = 1'b1; end
        endcase

        nar   = a17 + b17 + {16'd0, is_sub_op};
        nar_p = nar + wp1;
        nar_m = nar - wp1;

        dar         = 17'd0;
        neg_branch  = 1'b0;
        do_sub_wrap = 1'b0;
        do_add_wrap = 1'b0;

        case (agu_op)
            AGU_INC: do_sub_wrap = ((nar ^ a17) > mx17);
            AGU_DEC: do_sub_wrap = (((nar ^ a17) & mx17) > w17);
            AGU_ADD: begin
                dar = (nar ^ a17 ^ ix17) & mx17;
                if (!ix[agu_ix_idx][15]) do_sub_wrap = (dar > w17);
                else                     do_add_wrap = (((nar_p ^ nar) & dar) <= w17);
            end
            AGU_SUB: begin
                dar        = (nar ^ a17 ^ (~ix17)) & mx17;
                neg_branch = ix[agu_ix_idx][15] && (ix[agu_ix_idx][14:0] != 15'd0);
                if (neg_branch) do_sub_wrap = (dar > w17);
                else            do_add_wrap = (((nar_p ^ nar) & dar) <= w17);
            end
        endcase

        if (do_sub_wrap)      agu_res = nar_m[15:0];
        else if (do_add_wrap) agu_res = nar_p[15:0];
        else                  agu_res = nar[15:0];
    end

    // -------------------------------------------------------------------------
    // 6e. DSP-3 + Goal 1: Single Shared Reset-Free Pipelined DSP48E2 MAC
    //     Handles ALL 19 DSP multiply/MAC ops AND ALL ADPCM/GAIN multiplies!
    //     Zero async reset -> Vivado packs AREG/BREG/CREG/MREG/PREG (0 DPIR-2!)
    // -------------------------------------------------------------------------
    logic signed [18:0] mac_a_in;
    logic signed [17:0] mac_b_in;
    logic signed [39:0] mac_c_in;
    logic               mac_sub_in;

    // Decode DSP multiply operands in ST_DECODE
    logic [15:0] dec_mul_raw_a_c, dec_mul_raw_b_c;
    logic [1:0]  dec_mul_smode_c;
    logic        dec_mul_use_c_c, dec_mul_sub_c;

    always_comb begin
        logic        s_b, t_b;
        logic signed [16:0] sa17, sb17;
        logic signed [15:0] s_raw_acc;

        dec_mul_raw_a_c = ax_h[0];
        dec_mul_raw_b_c = ax_h[0];
        dec_mul_smode_c = 2'd0;
        dec_mul_use_c_c = 1'b0;
        dec_mul_sub_c   = 1'b0;
        s_b             = 1'b0;
        t_b             = 1'b0;

        if (op1[15:8] == 8'h83) begin
            // MULAXH
            dec_mul_raw_a_c = ax_h[0];
            dec_mul_raw_b_c = ax_h[0];
        end else if (op1[15:12] == 4'h9) begin
            // MUL / MULMVZ / MULAC / MULMV
            dec_mul_raw_a_c = ax_l[op1[11]];
            dec_mul_raw_b_c = ax_h[op1[11]];
        end else if (op1[15:13] == 3'b101) begin
            // MULX*
            s_b = op1[12]; t_b = op1[11];
            case ({s_b, t_b})
                2'b00: begin dec_mul_raw_a_c = ax_l[0]; dec_mul_raw_b_c = ax_l[1]; dec_mul_smode_c = 2'd1; end
                2'b01: begin dec_mul_raw_a_c = ax_l[0]; dec_mul_raw_b_c = ax_h[1]; dec_mul_smode_c = 2'd2; end
                2'b10: begin dec_mul_raw_a_c = ax_l[1]; dec_mul_raw_b_c = ax_h[0]; dec_mul_smode_c = 2'd2; end
                2'b11: begin dec_mul_raw_a_c = ax_h[0]; dec_mul_raw_b_c = ax_h[1]; dec_mul_smode_c = 2'd0; end
            endcase
        end else if (op1[15:13] == 3'b110) begin
            // MULC* (shared SET40-saturated ac[op1[12]].m directly -> bypasses 32:1 reg mux!)
            dec_mul_raw_a_c = op1[12] ? acm1_sat_c : acm0_sat_c;
            dec_mul_raw_b_c = ax_h[op1[11]];
        end else if (op1[15:12] == 4'hE) begin
            // MADDX / MSUBX / MADDC / MSUBC
            s_b             = op1[9];
            t_b             = op1[8];
            dec_mul_use_c_c = 1'b1;
            dec_mul_sub_c   = op1[10];
            if (!op1[11]) begin
                case ({s_b, t_b})
                    2'b00: begin dec_mul_raw_a_c = ax_l[0]; dec_mul_raw_b_c = ax_l[1]; dec_mul_smode_c = 2'd0; end
                    2'b01: begin dec_mul_raw_a_c = ax_l[0]; dec_mul_raw_b_c = ax_h[1]; dec_mul_smode_c = 2'd0; end
                    2'b10: begin dec_mul_raw_a_c = ax_l[1]; dec_mul_raw_b_c = ax_h[0]; dec_mul_smode_c = 2'd0; end
                    2'b11: begin dec_mul_raw_a_c = ax_h[0]; dec_mul_raw_b_c = ax_h[1]; dec_mul_smode_c = 2'd0; end
                endcase
            end else begin
                dec_mul_raw_a_c = s_b ? acm1_sat_c : acm0_sat_c;
                dec_mul_raw_b_c = ax_h[t_b];
            end
        end else if (op1[15:12] == 4'hF) begin
            // MADD (F2/F3) / MSUB (F6/F7)
            dec_mul_raw_a_c = ax_l[op1[8]];
            dec_mul_raw_b_c = ax_h[op1[8]];
            dec_mul_use_c_c = 1'b1;
            dec_mul_sub_c   = op1[10];
        end

        sa17 = ((dec_mul_smode_c != 2'd0) && sr[SR_UMUL]) ? {1'b0, dec_mul_raw_a_c} : {dec_mul_raw_a_c[15], dec_mul_raw_a_c};
        sb17 = ((dec_mul_smode_c == 2'd1) && sr[SR_UMUL]) ? {1'b0, dec_mul_raw_b_c} : {dec_mul_raw_b_c[15], dec_mul_raw_b_c};
        s_raw_acc = (acc_fmt[3:2] == 2'd1 || acc_fmt[3:2] == 2'd3) ? $signed(acc_in) : $signed(acc_raw_lat);

        // Mux MAC inputs across ST_DECODE and ST_ACC_CALC0..2
        mac_a_in   = (!sr[SR_MUL]) ? {sa17[16], sa17, 1'b0} : {{2{sa17[16]}}, sa17};
        mac_b_in   = {sb17[16], sb17};
        mac_c_in   = dec_mul_use_c_c ? $signed(prod_cur_c) : 40'sd0;
        mac_sub_in = dec_mul_sub_c;

        if (state == ST_ACC_CALC0) begin
            mac_sub_in = 1'b0;
            if (acc_is_adpcm_r) begin
                mac_a_in = {{3{acc_c1_lat[15]}}, acc_c1_lat};
                mac_b_in = {{2{acc_yn1[15]}}, acc_yn1};
                mac_c_in = 40'sd1024;
            end else begin
                mac_a_in = {{3{acc_gain[15]}}, acc_gain};
                mac_b_in = {{2{s_raw_acc[15]}}, s_raw_acc};
                mac_c_in = 40'sd0;
            end
        end else if (state == ST_ACC_CALC1) begin
            mac_a_in   = {{3{acc_c2_lat[15]}}, acc_c2_lat};
            mac_b_in   = {{2{acc_yn2[15]}}, acc_yn2};
            mac_c_in   = 40'sd0;
            mac_sub_in = 1'b0;
        end else if (state == ST_ACC_CALC2) begin
            mac_a_in   = {acc_scale_lat[17], acc_scale_lat};
            mac_b_in   = {{14{acc_raw_lat[3]}}, acc_raw_lat[3:0]};
            mac_c_in   = 40'sd0;
            mac_sub_in = 1'b0;
        end
    end

    logic mac_ce;
    assign mac_ce = !dsp_halt && !halted_internal;

    (* use_dsp = "yes" *) logic signed [18:0] mac_a_r;
    (* use_dsp = "yes" *) logic signed [17:0] mac_b_r;
    (* use_dsp = "yes" *) logic signed [39:0] mac_c_r, mac_c_d1_r;
    (* use_dsp = "yes" *) logic signed [36:0] mac_m_r;
    (* use_dsp = "yes" *) logic signed [39:0] mac_p_r;
    logic mac_sub_r, mac_sub_d1_r;

    always_ff @(posedge clk) begin
        if (mac_ce) begin
            mac_a_r      <= mac_a_in;
            mac_b_r      <= mac_b_in;
            mac_c_r      <= mac_c_in;
            mac_sub_r    <= mac_sub_in;

            mac_m_r      <= mac_a_r * mac_b_r;
            mac_c_d1_r   <= mac_c_r;
            mac_sub_d1_r <= mac_sub_r;

            if (mac_sub_d1_r)
                mac_p_r <= mac_c_d1_r - $signed({{3{mac_m_r[36]}}, mac_m_r});
            else
                mac_p_r <= mac_c_d1_r + $signed({{3{mac_m_r[36]}}, mac_m_r});
        end
    end

    // -------------------------------------------------------------------------
    // 6f. DSP-2: Single Shared 40-bit Bidirectional Barrel Shifter (ST_EXEC)
    //     Fed purely from registered ST_DECODE FFs (dec_alu_a_r, dec_sh_*_r)
    // -------------------------------------------------------------------------
    logic [39:0] bsh_res;
    always_comb begin
        logic [39:0] rev_in, stg0, stg1, stg2, stg3, rev_out;
        logic        fill_b;

        for (int i = 0; i < 40; i++) rev_in[i] = dec_alu_a_r[39 - i];
        stg0   = dec_sh_right_r ? dec_alu_a_r : rev_in;
        fill_b = (dec_sh_right_r && dec_sh_arith_r) ? dec_alu_a_r[39] : 1'b0;

        case (dec_sh_amt_r[1:0])
            2'd0: stg1 = stg0;
            2'd1: stg1 = {{1{fill_b}}, stg0[39:1]};
            2'd2: stg1 = {{2{fill_b}}, stg0[39:2]};
            2'd3: stg1 = {{3{fill_b}}, stg0[39:3]};
        endcase

        case (dec_sh_amt_r[3:2])
            2'd0: stg2 = stg1;
            2'd1: stg2 = {{4{fill_b}},  stg1[39:4]};
            2'd2: stg2 = {{8{fill_b}},  stg1[39:8]};
            2'd3: stg2 = {{12{fill_b}}, stg1[39:12]};
        endcase

        if (dec_sh_amt_r >= 6'd40) begin
            stg3 = {40{fill_b}};
        end else begin
            case (dec_sh_amt_r[5:4])
                2'd0:    stg3 = stg2;
                2'd1:    stg3 = {{16{fill_b}}, stg2[39:16]};
                2'd2:    stg3 = {{32{fill_b}}, stg2[39:32]};
                default: stg3 = {40{fill_b}};
            endcase
        end

        for (int i = 0; i < 40; i++) rev_out[i] = stg3[39 - i];
        bsh_res = dec_sh_right_r ? stg3 : rev_out;
    end

    // -------------------------------------------------------------------------
    // 6g. DSP-3: Single Shared 40-bit ALU + Round + 16-bit Logic + SR Unit
    //     Fed purely from registered ST_DECODE FFs (<= 9 logic levels!)
    // -------------------------------------------------------------------------
    logic [39:0] alu_res40_c;
    logic [15:0] alu_res16_c;
    logic [15:0] alu_sr_next_c;
    logic        alu_lz_andf_c, alu_lz_andcf_c;

    always_comb begin
        logic [39:0] add_b_eff, sum40;
        logic [40:0] add41;
        logic        is_sub_alu, is_round_alu, alu_c, alu_v, alu_set_cv;
        logic [15:0] l16;

        is_sub_alu   = (dec_alu_op_r == ALU_SUB) || (dec_alu_op_r == ALU_SUB_NCV);
        is_round_alu = (dec_alu_op_r == ALU_ROUND);

        if (is_round_alu)
            add_b_eff = dec_alu_a_r[16] ? 40'h00_0000_8000 : 40'h00_0000_7FFF;
        else if (is_sub_alu)
            add_b_eff = ~dec_alu_b_r;
        else
            add_b_eff = dec_alu_b_r;

        add41 = {1'b0, dec_alu_a_r} + {1'b0, add_b_eff} + {40'd0, is_sub_alu};
        sum40 = is_round_alu ? {add41[39:16], 16'd0} : add41[39:0];

        alu_set_cv = (dec_alu_op_r == ALU_ADD) || (dec_alu_op_r == ALU_SUB);
        alu_c      = alu_set_cv ? add41[40] : 1'b0;
        if (dec_alu_op_r == ALU_ADD)
            alu_v = (dec_alu_a_r[39] == dec_alu_b_r[39]) && (sum40[39] != dec_alu_a_r[39]);
        else if (dec_alu_op_r == ALU_SUB)
            alu_v = (dec_alu_a_r[39] != dec_alu_b_r[39]) && (sum40[39] != dec_alu_a_r[39]);
        else
            alu_v = 1'b0;

        case (dec_alu_op_r)
            ALU_XOR16: l16 = dec_alu_a_r[31:16] ^ dec_alu_b_r[31:16];
            ALU_AND16: l16 = dec_alu_a_r[31:16] & dec_alu_b_r[31:16];
            ALU_OR16:  l16 = dec_alu_a_r[31:16] | dec_alu_b_r[31:16];
            ALU_NOT16: l16 = ~dec_alu_a_r[31:16];
            default:   l16 = dec_alu_b_r[31:16]; // ALU_TST16
        endcase

        alu_res16_c = l16;
        case (dec_alu_op_r)
            ALU_ADD, ALU_ADD_NCV, ALU_SUB, ALU_SUB_NCV, ALU_ROUND: alu_res40_c = sum40;
            ALU_PASS_B:                                             alu_res40_c = dec_alu_b_r;
            ALU_SHIFT:                                              alu_res40_c = bsh_res;
            ALU_XOR16, ALU_AND16, ALU_OR16, ALU_NOT16, ALU_TST16:  alu_res40_c = {{8{l16[15]}}, l16, 16'd0};
            default:                                                alu_res40_c = 40'd0;
        endcase

        alu_sr_next_c  = update_sr40(sr, alu_res40_c, alu_c, alu_v);
        alu_lz_andf_c  = ((dec_alu_a_r[31:16] & dec_alu_b_r[31:16]) == 16'd0);
        alu_lz_andcf_c = ((dec_alu_a_r[31:16] & dec_alu_b_r[31:16]) == dec_alu_b_r[31:16]);
    end

    // -------------------------------------------------------------------------
    // 6h. Accelerator Raw-Sample Extract & ADPCM/PCM16/PCM8 Saturate
    // -------------------------------------------------------------------------
    logic [15:0]        acc_raw_samp_c;
    logic signed [15:0] acc_sat16_c;
    logic               acc_wb_need_pred_c;

    always_comb begin
        logic [7:0]         b_val;
        logic [3:0]         n_val;
        logic signed [35:0] sum36;
        logic signed [31:0] g32;

        b_val = 8'd0;
        n_val = 4'd0;
        case (acc_fmt[1:0])
            2'd0: begin
                case (acc_curr[2:1])
                    2'd0: b_val = mem_rdata[31:24];
                    2'd1: b_val = mem_rdata[23:16];
                    2'd2: b_val = mem_rdata[15:8];
                    2'd3: b_val = mem_rdata[7:0];
                endcase
                n_val          = acc_curr[0] ? b_val[3:0] : b_val[7:4];
                acc_raw_samp_c = {12'd0, n_val};
            end
            2'd1: begin
                case (acc_curr[1:0])
                    2'd0: b_val = mem_rdata[31:24];
                    2'd1: b_val = mem_rdata[23:16];
                    2'd2: b_val = mem_rdata[15:8];
                    2'd3: b_val = mem_rdata[7:0];
                endcase
                acc_raw_samp_c = {{8{b_val[7]}}, b_val};
            end
            default: begin
                acc_raw_samp_c = acc_curr[0] ? mem_rdata[15:0] : mem_rdata[31:16];
            end
        endcase

        // In ST_ACC_WB: mac_p_r holds scale*nibble (ADPCM) or gain*s_raw (GAIN), acc_iir_r holds 1024+c1*yn1+c2*yn2
        sum36 = $signed(mac_p_r[35:0]) + ($signed(acc_iir_r) >>> 11);
        case (acc_gshift_sel_r)
            2'd0:    g32 = $signed({{11{mac_p_r[31]}}, mac_p_r[31:11]});
            2'd2:    g32 = $signed({{16{mac_p_r[31]}}, mac_p_r[31:16]});
            default: g32 = $signed(mac_p_r[31:0]);
        endcase

        if (acc_is_adpcm_r) begin
            if (sum36 > 36'sd32767)       acc_sat16_c = 16'sd32767;
            else if (sum36 < -36'sd32768) acc_sat16_c = -16'sd32768;
            else                          acc_sat16_c = sum36[15:0];
        end else if (acc_fmt == 16'h000A) begin
            acc_sat16_c = $signed(acc_raw_lat);
        end else if (acc_fmt == 16'h0019) begin
            acc_sat16_c = $signed({acc_raw_lat[7:0], 8'd0});
        end else begin
            if (g32 > 32'sd32767)       acc_sat16_c = 16'sd32767;
            else if (g32 < -32'sd32768) acc_sat16_c = -16'sd32768;
            else                        acc_sat16_c = g32[15:0];
        end

        acc_wb_need_pred_c = acc_is_adpcm_r &&
                             !((acc_end[3:0] == 4'h0) && ((acc_curr + 32'd1) == acc_end)) &&
                             !((acc_end[3:0] == 4'h1) && ((acc_curr + 32'd1) == (acc_end - 32'd1))) &&
                             (((acc_curr + 32'd1) & 32'h0000_000F) == 32'd0);
    end

    // -------------------------------------------------------------------------
    // 6i. Fetch / IMEM Read Mux, HW MMIO Read Mux, BRAM Port Muxing
    // -------------------------------------------------------------------------
    logic [15:0] fetch_word;
    logic [15:0] fetch_pc_lat;
    always_comb begin
        fetch_word = fetch_pc_lat[15] ? irom_rdata : iram_rdata;
    end

    logic [15:0] dmem_mmio_rdata;
    always_comb begin
        if (mem_rd_addr >= 16'hFFA0 && mem_rd_addr <= 16'hFFAF) begin
            dmem_mmio_rdata = acc_coef[mem_rd_addr[3:0]];
        end else begin
            case (mem_rd_addr)
                16'hFFC9: dmem_mmio_rdata = {reg_dscr[15:3], dma_active, reg_dscr[1:0]};
                16'hFFCB: dmem_mmio_rdata = reg_dsbl;
                16'hFFCD: dmem_mmio_rdata = reg_dspa;
                16'hFFCE: dmem_mmio_rdata = reg_dsmah;
                16'hFFCF: dmem_mmio_rdata = reg_dsmal;
                16'hFFD1: dmem_mmio_rdata = acc_fmt;
                16'hFFD2: dmem_mmio_rdata = acc_unk;
                16'hFFD4: dmem_mmio_rdata = acc_start[31:16];
                16'hFFD5: dmem_mmio_rdata = acc_start[15:0];
                16'hFFD6: dmem_mmio_rdata = acc_end[31:16];
                16'hFFD7: dmem_mmio_rdata = acc_end[15:0];
                16'hFFD8: dmem_mmio_rdata = acc_curr[31:16];
                16'hFFD9: dmem_mmio_rdata = acc_curr[15:0];
                16'hFFDA: dmem_mmio_rdata = acc_pred;
                16'hFFDB: dmem_mmio_rdata = acc_yn1;
                16'hFFDC: dmem_mmio_rdata = acc_yn2;
                16'hFFDE: dmem_mmio_rdata = acc_gain;
                16'hFFDF: dmem_mmio_rdata = acc_in;
                16'hFFEF: dmem_mmio_rdata = reg_amdm;
                16'hFFFB: dmem_mmio_rdata = 16'd0;
                16'hFFFC: dmem_mmio_rdata = {dsp_mbox_valid, dsp_mbox_hi[14:0]};
                16'hFFFD: dmem_mmio_rdata = dsp_mbox_lo;
                16'hFFFE: dmem_mmio_rdata = {cpu_mbox_valid, cpu_mbox_data[30:16]};
                16'hFFFF: dmem_mmio_rdata = cpu_mbox_data[15:0];
                default:  dmem_mmio_rdata = 16'd0;
            endcase
        end
    end

    logic        core_iram_we, core_dram_we;
    logic [11:0] core_iram_addr, core_irom_addr, core_dram_addr;
    logic [10:0] core_drom_addr;
    logic [15:0] core_iram_wdata, core_dram_wdata;

    always_comb begin
        irom_we    = rom_load_we && !rom_load_is_drom;
        irom_addr  = irom_we ? rom_load_addr : core_irom_addr;
        irom_wdata = rom_load_data;

        drom_we    = rom_load_we && rom_load_is_drom;
        drom_addr  = drom_we ? rom_load_addr[10:0] : core_drom_addr;
        drom_wdata = rom_load_data;

        iram_we    = core_iram_we;
        iram_addr  = core_iram_addr;
        iram_wdata = core_iram_wdata;

        dram_we    = core_dram_we;
        dram_addr  = core_dram_addr;
        dram_wdata = core_dram_wdata;
    end

    // -------------------------------------------------------------------------
    // 6j. DSP-1 & DSP-5b: Single Shared General WB Bus, Shared DMEM Write Mux,
    //     and 4x 16x16 LUTRAM Stack Write Port Control
    // -------------------------------------------------------------------------
    logic        wb_en;
    logic [4:0]  wb_reg;
    logic [15:0] wb_val;
    logic        wb_cond_ext;

    always_comb begin
        logic [15:0] dm_v;
        wb_en       = 1'b0;
        wb_reg      = 5'd0;
        wb_val      = 16'd0;
        wb_cond_ext = 1'b0;
        dm_v        = (mem_rd_addr[15:12] == 4'h1) ? drom_rdata :
                      (mem_rd_addr[15:12] == 4'h0) ? dram_rdata : 16'd0;

        if (core_run_c) begin
            case (state)
                ST_EXEC: begin
                    if (!if_skip_next && dec_wb_en_r) begin
                        wb_en       = 1'b1;
                        wb_reg      = dec_wb_reg_r;
                        wb_val      = dec_v16_r;
                        wb_cond_ext = 1'b1;
                    end
                end
                ST_MEM_WAIT: begin
                    if (mem_rd_addr[15:12] == 4'hF &&
                        !(mem_rd_addr == 16'hFFDD && !acc_reads_stopped) &&
                        !(mem_rd_addr == 16'hFFD3)) begin
                        wb_en       = 1'b1;
                        wb_reg      = mem_rd_dst;
                        wb_val      = (mem_rd_addr == 16'hFFDD) ? 16'd0 : dmem_mmio_rdata;
                        wb_cond_ext = mem_rd_extend;
                    end
                end
                ST_MEM2_WAIT: begin
                    wb_en = 1'b1; wb_reg = mem_rd_dst; wb_val = dm_v; wb_cond_ext = mem_rd_extend;
                end
                ST_IMEM2_WAIT: begin
                    wb_en = 1'b1; wb_reg = mem_rd_dst; wb_val = fetch_word; wb_cond_ext = mem_rd_extend;
                end
                ST_ACC_WAIT: begin
                    if (mem_ready && acc_is_raw && !acc_return_to_ext) begin
                        wb_en = 1'b1; wb_reg = mem_rd_dst; wb_val = acc_raw_samp_c; wb_cond_ext = mem_rd_extend;
                    end
                end
                ST_ACC_WB: begin
                    if (!acc_wb_need_pred_c && !acc_return_to_ext) begin
                        wb_en = 1'b1; wb_reg = mem_rd_dst; wb_val = acc_sat16_c; wb_cond_ext = mem_rd_extend;
                    end
                end
                ST_ACC_PRED_WAIT: begin
                    if (mem_ready && !acc_return_to_ext) begin
                        wb_en = 1'b1; wb_reg = mem_rd_dst; wb_val = acc_val_lat; wb_cond_ext = mem_rd_extend;
                    end
                end
                default: ;
            endcase
        end
    end

    // DSP-5b: Single Shared DMEM / HW MMIO Write Mux (replaces all 7 do_dmem_write sites)
    logic        dmem_wr_en;
    logic [15:0] dmem_wr_addr;
    logic [15:0] dmem_wr_val;
    logic        dmem_wr_ret_ext;
    logic        dmem_wr_start_acc;

    always_comb begin
        logic [7:0] ext_w;
        dmem_wr_en      = 1'b0;
        dmem_wr_addr    = 16'd0;
        dmem_wr_val     = 16'd0;
        dmem_wr_ret_ext = 1'b0;
        ext_w           = get_ext_op(op1);

        if (core_run_c) begin
            if (state == ST_EXT_PRE && ((ext_w & 8'hE0) == 8'h20)) begin
                dmem_wr_en      = 1'b1;
                dmem_wr_addr    = ar[ext_w[1:0]];
                dmem_wr_val     = reg_rd_val;
                dmem_wr_ret_ext = 1'b1;
            end else if (state == ST_EXT_LS_WR) begin
                dmem_wr_en      = 1'b1;
                dmem_wr_addr    = ext_ls_wr_addr;
                dmem_wr_val     = ext_ls_wr_val;
                dmem_wr_ret_ext = 1'b1;
            end else if (state == ST_EXEC && !if_skip_next && dec_is_dmem_wr_r) begin
                dmem_wr_en      = 1'b1;
                dmem_wr_addr    = dec_ea_r;
                dmem_wr_val     = dec_v16_r;
                dmem_wr_ret_ext = 1'b0;
            end
        end
        dmem_wr_start_acc = dmem_wr_en && (dmem_wr_addr == 16'hFFD3) && acc_curr[31];
    end

    // Write port control for the 4x 16x16 LUTRAM stacks (fed purely from registered dec_* in ST_EXEC!)
    always_comb begin
        for (int k = 0; k < 4; k++) begin
            st_we[k]    = 1'b0;
            st_waddr[k] = 4'd0;
            st_wdata[k] = 16'd0;
        end

        if (core_run_c) begin
            if (state == ST_FETCH_ADDR) begin
                if (!if_skip_next && !skip_loop_zero &&
                    ((dsp_pi_int && sr[SR_EXT]) ||
                     (exc_acc_ovf_pend && sr[SR_INT]) ||
                     (exc_raw_wr_pend  && sr[SR_INT]) ||
                     (exc_raw_rd_pend  && sr[SR_INT]))) begin
                    st_we[0] = 1'b1; st_waddr[0] = st_sp[0]; st_wdata[0] = pc;
                    st_we[1] = 1'b1; st_waddr[1] = st_sp[1]; st_wdata[1] = sr;
                end
            end else if (state == ST_EXEC) begin
                if (dec_loop_repeat_r) begin
                    st_we[3] = 1'b1; st_waddr[3] = st_sp[3] - 4'd1; st_wdata[3] = dec_st3_dec_r;
                end
                if (!if_skip_next) begin
                    if (dec_is_loop_r && (dec_v16_r != 16'd0)) begin
                        st_we[0] = 1'b1; st_waddr[0] = dec_sp0_eff_r; st_wdata[0] = next_pc;
                        st_we[2] = 1'b1; st_waddr[2] = st_sp[2];      st_wdata[2] = dec_loop_is_block_r ? op2 : next_pc;
                        st_we[3] = 1'b1; st_waddr[3] = st_sp[3];      st_wdata[3] = dec_v16_r;
                    end else if (dec_is_call_r && dec_cond_ok_r) begin
                        st_we[0] = 1'b1; st_waddr[0] = dec_sp0_eff_r; st_wdata[0] = dec_eff_next_pc_r;
                    end
                end
            end

            if (wb_en && (wb_reg[4:2] == 3'b011)) begin
                st_we[wb_reg[1:0]]    = 1'b1;
                st_waddr[wb_reg[1:0]] = st_sp[wb_reg[1:0]];
                st_wdata[wb_reg[1:0]] = wb_val;
            end
        end
    end

    // Helper: initiate ARAM read for Accelerator (0xFFDD decoded or 0xFFD3 raw)
    task automatic start_acc_read(input logic raw_mode, input logic ret_ext);
        logic [24:0] byte_off;
        acc_is_raw        <= raw_mode;
        acc_return_to_ext <= ret_ext;
        case (acc_fmt[1:0])
            2'd0:    byte_off = {1'b0, acc_curr[24:1]};
            2'd1:    byte_off = acc_curr[24:0];
            2'd2:    byte_off = {acc_curr[23:0], 1'b0};
            default: byte_off = {acc_curr[23:0], 1'b0};
        endcase
        mem_req  <= 1'b1;
        mem_we   <= 1'b0;
        mem_addr <= {2'b10, byte_off[23:2], 2'b00}; // 16 MB ARAM word address (clamp bit 24 to 0)
    endtask

    // =========================================================================
    // 7. Reset-Free Datapath Pipeline Latching (ST_DECODE & Accelerator)
    //    No async reset -> lower control-set count & zero DPIR-2 violations
    // =========================================================================
    always_ff @(posedge clk) begin
        logic               d_idx, s_idx, t_idx;
        logic signed [15:0] sh16_d;
        logic [15:0]        neg16_d;
        logic [6:0]         ramt7_d;
        logic               use_sh16_d;
        logic [2:0]         ci_d;

        if (core_run_c) begin
            // Stage 1: Decode op1/op2 into registered ALU/Shifter/Control pipeline FFs
            if (state == ST_DECODE) begin
                dec_alu_op_r        <= ALU_NOP;
                dec_alu_a_r         <= 40'd0;
                dec_alu_b_r         <= 40'd0;
                dec_alu_dst_r       <= 1'b0;
                dec_alu_wr_ac_r     <= 1'b0;
                dec_sh_amt_r        <= 6'd0;
                dec_sh_right_r      <= 1'b0;
                dec_sh_arith_r      <= 1'b0;
                dec_v16_r           <= 16'd0;
                dec_ea_r            <= 16'd0;
                dec_agu_res_r       <= agu_res;
                dec_ar_we_r         <= 1'b0;
                dec_ar_dst_r        <= 2'd0;
                dec_pop_reg_en_r    <= 1'b0;
                dec_pop_reg_idx_r   <= 2'd0;
                dec_wb_en_r         <= 1'b0;
                dec_wb_reg_r        <= 5'd0;
                dec_is_dmem_rd_r    <= 1'b0;
                dec_is_imem_rd_r    <= 1'b0;
                dec_rd_dst_r        <= 5'd0;
                dec_is_dmem_wr_r    <= 1'b0;
                dec_is_halt_r       <= 1'b0;
                dec_is_loop_r       <= 1'b0;
                dec_loop_is_block_r <= 1'b0;
                dec_is_ifcc_r       <= 1'b0;
                dec_is_jmp_r        <= 1'b0;
                dec_is_call_r       <= 1'b0;
                dec_is_ret_r        <= 1'b0;
                dec_is_rti_r        <= 1'b0;
                dec_cond_ok_r       <= cond_true(op1[3:0], sr);
                dec_sr_bit_we_r     <= 1'b0;
                dec_sr_bit_idx_r    <= 4'd0;
                dec_sr_bit_val_r    <= 1'b0;
                dec_is_clrp_r       <= 1'b0;
                dec_is_mul_r        <= 1'b0;

                // Hardware loop-end & stack snapshots
                dec_loop_repeat_r   <= loop_repeat_c;
                dec_loop_end_pop_r  <= loop_end_pop_c;
                dec_eff_next_pc_r   <= eff_next_pc_c;
                dec_sp0_eff_r       <= sp0_eff_c;
                dec_st0_val_r       <= st_rdata[0];
                dec_st1_val_r       <= st_rdata[1];
                dec_st3_dec_r       <= st_rdata[3] - 16'd1;

                d_idx      = 1'b0;
                s_idx      = 1'b0;
                t_idx      = 1'b0;
                sh16_d     = 16'sd0;
                neg16_d    = 16'd0;
                ramt7_d    = 7'd0;
                use_sh16_d = 1'b0;

                if (!if_skip_next) begin
                    if ((op1 & 16'hFFFC) == 16'h0000) begin
                        // NOP
                    end else if ((op1 & 16'hFFFC) == 16'h0004 ||
                                 (op1 & 16'hFFFC) == 16'h0008 ||
                                 (op1 & 16'hFFFC) == 16'h000C ||
                                 (op1 & 16'hFFF0) == 16'h0010) begin
                        // DAR / IAR / SUBARN / ADDARN
                        dec_ar_we_r  <= 1'b1;
                        dec_ar_dst_r <= op1[1:0];
                    end else if (op1 == 16'h0021) begin
                        // HALT
                        dec_is_halt_r <= 1'b1;
                    end else if ((op1 & 16'hFFE0) == 16'h0040 || (op1 & 16'hFFE0) == 16'h0060) begin
                        // LOOP $R / BLOOP $R, addr16
                        dec_v16_r           <= reg_rd_val;
                        dec_pop_reg_en_r    <= (op1[4:2] == 3'b011);
                        dec_pop_reg_idx_r   <= op1[1:0];
                        dec_is_loop_r       <= 1'b1;
                        dec_loop_is_block_r <= op1[5];
                    end else if ((op1 & 16'hFFE0) == 16'h0080) begin
                        // LRI $D, #imm16
                        dec_wb_en_r  <= 1'b1;
                        dec_wb_reg_r <= op1[4:0];
                        dec_v16_r    <= op2;
                    end else if ((op1 & 16'hFFE0) == 16'h00C0) begin
                        // LR $D, @addr16
                        dec_is_dmem_rd_r <= 1'b1;
                        dec_ea_r         <= op2;
                        dec_rd_dst_r     <= op1[4:0];
                    end else if ((op1 & 16'hFFE0) == 16'h00E0) begin
                        // SR @addr16, $S
                        dec_is_dmem_wr_r  <= 1'b1;
                        dec_ea_r          <= op2;
                        dec_v16_r         <= reg_rd_val;
                        dec_pop_reg_en_r  <= (op1[4:2] == 3'b011);
                        dec_pop_reg_idx_r <= op1[1:0];
                    end else if ((op1 & 16'hFEFF) == 16'h0200) begin
                        // ADDI $acD.m, #imm16
                        dec_alu_op_r    <= ALU_ADD;
                        dec_alu_dst_r   <= op1[8];
                        dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r     <= ac[op1[8]];
                        dec_alu_b_r     <= {{8{op2[15]}}, op2, 16'd0};
                    end else if ((op1 & 16'hFEF0) == 16'h0210) begin
                        // ILRR / ILRRD / ILRRI / ILRRN
                        dec_is_imem_rd_r <= 1'b1;
                        dec_ea_r         <= ar[op1[1:0]];
                        dec_rd_dst_r     <= 5'd30 + {4'd0, op1[8]};
                        dec_ar_we_r      <= (op1[3:2] != 2'd0);
                        dec_ar_dst_r     <= op1[1:0];
                    end else if ((op1 & 16'hFEFF) == 16'h0220) begin
                        // XORI
                        dec_alu_op_r  <= ALU_XOR16;
                        dec_alu_dst_r <= op1[8];
                        dec_alu_a_r   <= ac[op1[8]];
                        dec_alu_b_r   <= {8'd0, op2, 16'd0};
                    end else if ((op1 & 16'hFEFF) == 16'h0240) begin
                        // ANDI
                        dec_alu_op_r  <= ALU_AND16;
                        dec_alu_dst_r <= op1[8];
                        dec_alu_a_r   <= ac[op1[8]];
                        dec_alu_b_r   <= {8'd0, op2, 16'd0};
                    end else if ((op1 & 16'hFEFF) == 16'h0260) begin
                        // ORI
                        dec_alu_op_r  <= ALU_OR16;
                        dec_alu_dst_r <= op1[8];
                        dec_alu_a_r   <= ac[op1[8]];
                        dec_alu_b_r   <= {8'd0, op2, 16'd0};
                    end else if ((op1 & 16'hFFF0) == 16'h0270) begin
                        // IFcc
                        dec_is_ifcc_r <= 1'b1;
                    end else if ((op1 & 16'hFEFF) == 16'h0280) begin
                        // CMPI
                        dec_alu_op_r    <= ALU_SUB;
                        dec_alu_wr_ac_r <= 1'b0;
                        dec_alu_a_r     <= ac[op1[8]];
                        dec_alu_b_r     <= {{8{op2[15]}}, op2, 16'd0};
                    end else if ((op1 & 16'hFFF0) == 16'h0290) begin
                        // JMPcc
                        dec_is_jmp_r <= 1'b1;
                        dec_ea_r     <= op2;
                    end else if ((op1 & 16'hFEFF) == 16'h02A0) begin
                        // ANDF
                        dec_alu_op_r <= ALU_ANDF;
                        dec_alu_a_r  <= ac[op1[8]];
                        dec_alu_b_r  <= {8'd0, op2, 16'd0};
                    end else if ((op1 & 16'hFFF0) == 16'h02B0) begin
                        // CALLcc
                        dec_is_call_r <= 1'b1;
                        dec_ea_r      <= op2;
                    end else if ((op1 & 16'hFEFF) == 16'h02C0) begin
                        // ANDCF
                        dec_alu_op_r <= ALU_ANDCF;
                        dec_alu_a_r  <= ac[op1[8]];
                        dec_alu_b_r  <= {8'd0, op2, 16'd0};
                    end else if (op1 == 16'h02CA || op1 == 16'h02CB) begin
                        // LSRN / ASRN
                        dec_alu_op_r    <= ALU_SHIFT;
                        dec_alu_dst_r   <= 1'b0;
                        dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r     <= ac[0];
                        dec_sh_arith_r  <= op1[0];
                        sh16_d          = $signed(ac[1][31:16]);
                        use_sh16_d      = 1'b1;
                    end else if ((op1 & 16'hFFF0) == 16'h02D0) begin
                        // RETcc
                        dec_is_ret_r <= 1'b1;
                    end else if ((op1 & 16'hFFF0) == 16'h02F0) begin
                        // RTIcc
                        dec_is_rti_r <= 1'b1;
                    end else if ((op1 & 16'hFE00) == 16'h0400) begin
                        // ADDIS
                        dec_alu_op_r    <= ALU_ADD;
                        dec_alu_dst_r   <= op1[8];
                        dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r     <= ac[op1[8]];
                        dec_alu_b_r     <= {{16{op1[7]}}, op1[7:0], 16'd0};
                    end else if ((op1 & 16'hFE00) == 16'h0600) begin
                        // CMPIS
                        dec_alu_op_r    <= ALU_SUB;
                        dec_alu_wr_ac_r <= 1'b0;
                        dec_alu_a_r     <= ac[op1[8]];
                        dec_alu_b_r     <= {{16{op1[7]}}, op1[7:0], 16'd0};
                    end else if ((op1 & 16'hF800) == 16'h0800) begin
                        // LRIS
                        dec_wb_en_r  <= 1'b1;
                        dec_wb_reg_r <= {2'b11, op1[10:8]};
                        dec_v16_r    <= {{8{op1[7]}}, op1[7:0]};
                    end else if ((op1 & 16'hFF00) == 16'h1000 || (op1 & 16'hFF00) == 16'h1100) begin
                        // LOOPI / BLOOPI
                        dec_v16_r           <= {8'd0, op1[7:0]};
                        dec_is_loop_r       <= 1'b1;
                        dec_loop_is_block_r <= op1[8];
                    end else if ((op1 & 16'hFF00) == 16'h1200 || (op1 & 16'hFF00) == 16'h1300) begin
                        // SBCLR / SBSET
                        dec_sr_bit_we_r  <= 1'b1;
                        dec_sr_bit_idx_r <= op1[2:0] + 4'd6;
                        dec_sr_bit_val_r <= op1[8];
                    end else if ((op1 & 16'hFE00) == 16'h1400) begin
                        // LSL / LSR / ASL / ASR
                        dec_alu_op_r    <= ALU_SHIFT;
                        dec_alu_dst_r   <= op1[8];
                        dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r     <= ac[op1[8]];
                        dec_sh_right_r  <= op1[6];
                        dec_sh_arith_r  <= op1[7] && op1[6];
                        if (!op1[6]) begin
                            dec_sh_amt_r <= (op1[5:0] >= 6'd40) ? 6'd40 : op1[5:0];
                        end else begin
                            ramt7_d = 7'd64 - {1'b0, op1[5:0]};
                            dec_sh_amt_r <= (ramt7_d >= 7'd40) ? 6'd40 : ramt7_d[5:0];
                        end
                    end else if ((op1 & 16'hFF00) == 16'h1600) begin
                        // SI @sext(imm8), #imm16
                        dec_is_dmem_wr_r <= 1'b1;
                        dec_ea_r         <= {{8{op1[7]}}, op1[7:0]};
                        dec_v16_r        <= op2;
                    end else if ((op1 & 16'hFF00) == 16'h1700) begin
                        // JMPRcc / CALLRcc
                        dec_is_jmp_r  <= !op1[4];
                        dec_is_call_r <= op1[4];
                        dec_ea_r      <= reg_rd_val;
                    end else if ((op1 & 16'hFE00) == 16'h1800) begin
                        // LRR / LRRD / LRRI / LRRN
                        dec_is_dmem_rd_r <= 1'b1;
                        dec_ea_r         <= ar[op1[6:5]];
                        dec_rd_dst_r     <= op1[4:0];
                        dec_ar_we_r      <= (op1[8:7] != 2'd0);
                        dec_ar_dst_r     <= op1[6:5];
                    end else if ((op1 & 16'hFE00) == 16'h1A00) begin
                        // SRR / SRRD / SRRI / SRRN
                        dec_is_dmem_wr_r  <= 1'b1;
                        dec_ea_r          <= ar[op1[6:5]];
                        dec_v16_r         <= reg_rd_val;
                        dec_pop_reg_en_r  <= (op1[4:2] == 3'b011);
                        dec_pop_reg_idx_r <= op1[1:0];
                        dec_ar_we_r       <= (op1[8:7] != 2'd0);
                        dec_ar_dst_r      <= op1[6:5];
                    end else if ((op1 & 16'hFC00) == 16'h1C00) begin
                        // MRR $D, $S
                        dec_wb_en_r       <= 1'b1;
                        dec_wb_reg_r      <= op1[9:5];
                        dec_v16_r         <= reg_rd_val;
                        dec_pop_reg_en_r  <= (op1[4:2] == 3'b011);
                        dec_pop_reg_idx_r <= op1[1:0];
                    end else if ((op1 & 16'hF800) == 16'h2000) begin
                        // LRS
                        dec_is_dmem_rd_r <= 1'b1;
                        dec_ea_r         <= {cr[7:0], op1[7:0]};
                        dec_rd_dst_r     <= {2'b11, op1[10:8]};
                    end else if ((op1 & 16'hFC00) == 16'h2800 || (op1 & 16'hFC00) == 16'h2C00) begin
                        // SRSH / SRS
                        dec_is_dmem_wr_r <= 1'b1;
                        dec_ea_r         <= {cr[7:0], op1[7:0]};
                        dec_v16_r        <= reg_rd_val;
                    end else if (op1[15:12] == 4'h3) begin
                        // 0x3xxx: Bitwise logic & register-count shifts
                        d_idx = op1[8];
                        s_idx = op1[9];
                        dec_alu_dst_r <= d_idx;
                        dec_alu_a_r   <= ac[d_idx];
                        if (!op1[7]) begin
                            case (op1[11:10])
                                2'd0: begin dec_alu_op_r <= ALU_XOR16; dec_alu_b_r <= {8'd0, ax_h[s_idx], 16'd0}; end
                                2'd1: begin dec_alu_op_r <= ALU_AND16; dec_alu_b_r <= {8'd0, ax_h[s_idx], 16'd0}; end
                                2'd2: begin dec_alu_op_r <= ALU_OR16;  dec_alu_b_r <= {8'd0, ax_h[s_idx], 16'd0}; end
                                2'd3: begin
                                    dec_alu_op_r <= op1[9] ? ALU_OR16 : ALU_AND16;
                                    dec_alu_b_r  <= ac[~d_idx];
                                end
                            endcase
                        end else begin
                            if (op1[11:9] == 3'b000) begin
                                dec_alu_op_r <= ALU_XOR16;
                                dec_alu_b_r  <= ac[~d_idx];
                            end else if (op1[11:9] == 3'b001) begin
                                dec_alu_op_r <= ALU_NOT16;
                            end else if (op1[11:10] == 2'd1 || op1[11:10] == 2'd2) begin
                                dec_alu_op_r    <= ALU_SHIFT;
                                dec_alu_wr_ac_r <= 1'b1;
                                dec_sh_arith_r  <= op1[11];
                                sh16_d          = $signed(ax_h[s_idx]);
                                use_sh16_d      = 1'b1;
                            end else if (op1[11:10] == 2'd3) begin
                                dec_alu_op_r    <= ALU_SHIFT;
                                dec_alu_wr_ac_r <= 1'b1;
                                dec_sh_arith_r  <= op1[9];
                                sh16_d          = $signed(ac[~d_idx][31:16]);
                                use_sh16_d      = 1'b1;
                            end
                        end
                    end else if (op1[15:11] == 5'b01000) begin
                        // ADDR
                        dec_alu_op_r <= ALU_ADD; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r  <= ac[op1[8]]; dec_alu_b_r <= {{8{reg_rd_val[15]}}, reg_rd_val, 16'd0};
                    end else if (op1[15:10] == 6'b010010) begin
                        // ADDAX
                        dec_alu_op_r <= ALU_ADD; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r  <= ac[op1[8]]; dec_alu_b_r <= {{8{ax_h[op1[9]][15]}}, ax_h[op1[9]], ax_l[op1[9]]};
                    end else if (op1[15:9] == 7'b0100110) begin
                        // ADD
                        dec_alu_op_r <= ALU_ADD; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r  <= ac[op1[8]]; dec_alu_b_r <= ac[~op1[8]];
                    end else if (op1[15:9] == 7'b0100111) begin
                        // ADDP
                        dec_alu_op_r <= ALU_ADD; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r  <= ac[op1[8]]; dec_alu_b_r <= prod_cur_c;
                    end else if (op1[15:11] == 5'b01010) begin
                        // SUBR
                        dec_alu_op_r <= ALU_SUB; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r  <= ac[op1[8]]; dec_alu_b_r <= {{8{reg_rd_val[15]}}, reg_rd_val, 16'd0};
                    end else if (op1[15:10] == 6'b010110) begin
                        // SUBAX
                        dec_alu_op_r <= ALU_SUB; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r  <= ac[op1[8]]; dec_alu_b_r <= {{8{ax_h[op1[9]][15]}}, ax_h[op1[9]], ax_l[op1[9]]};
                    end else if (op1[15:9] == 7'b0101110) begin
                        // SUB
                        dec_alu_op_r <= ALU_SUB; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r  <= ac[op1[8]]; dec_alu_b_r <= ac[~op1[8]];
                    end else if (op1[15:9] == 7'b0101111) begin
                        // SUBP
                        dec_alu_op_r <= ALU_SUB; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r  <= ac[op1[8]]; dec_alu_b_r <= prod_cur_c;
                    end else if (op1[15:11] == 5'b01100) begin
                        // MOVR
                        dec_alu_op_r <= ALU_PASS_B; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_b_r  <= {{8{reg_rd_val[15]}}, reg_rd_val, 16'd0};
                    end else if (op1[15:10] == 6'b011010) begin
                        // MOVAX
                        dec_alu_op_r <= ALU_PASS_B; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_b_r  <= {{8{ax_h[op1[9]][15]}}, ax_h[op1[9]], ax_l[op1[9]]};
                    end else if (op1[15:9] == 7'b0110110) begin
                        // MOV
                        dec_alu_op_r <= ALU_PASS_B; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_b_r  <= ac[~op1[8]];
                    end else if (op1[15:9] == 7'b0110111) begin
                        // MOVP
                        dec_alu_op_r <= ALU_PASS_B; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_b_r  <= prod_cur_c;
                    end else if (op1[15:10] == 6'b011100) begin
                        // ADDAXL
                        dec_alu_op_r <= ALU_ADD; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r  <= ac[op1[8]]; dec_alu_b_r <= {24'd0, ax_l[op1[9]]};
                    end else if (op1[15:9] == 7'b0111010) begin
                        // INCM
                        dec_alu_op_r <= ALU_ADD; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r  <= ac[op1[8]]; dec_alu_b_r <= 40'h00_0001_0000;
                    end else if (op1[15:9] == 7'b0111011) begin
                        // INC
                        dec_alu_op_r <= ALU_ADD; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r  <= ac[op1[8]]; dec_alu_b_r <= 40'd1;
                    end else if (op1[15:9] == 7'b0111100) begin
                        // DECM
                        dec_alu_op_r <= ALU_SUB; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r  <= ac[op1[8]]; dec_alu_b_r <= 40'h00_0001_0000;
                    end else if (op1[15:9] == 7'b0111101) begin
                        // DEC
                        dec_alu_op_r <= ALU_SUB; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r  <= ac[op1[8]]; dec_alu_b_r <= 40'd1;
                    end else if (op1[15:9] == 7'b0111110) begin
                        // NEG
                        dec_alu_op_r <= ALU_SUB; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r  <= 40'd0; dec_alu_b_r <= ac[op1[8]];
                    end else if (op1[15:9] == 7'b0111111) begin
                        // MOVNP
                        dec_alu_op_r <= ALU_SUB_NCV; dec_alu_dst_r <= op1[8]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r  <= 40'd0; dec_alu_b_r <= prod_cur_c;
                    end else if ((op1 & 16'hF700) == 16'h8000) begin
                        // NX
                    end else if ((op1 & 16'hF700) == 16'h8100) begin
                        // CLR
                        dec_alu_op_r <= ALU_PASS_B; dec_alu_dst_r <= op1[11]; dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_b_r  <= 40'd0;
                    end else if (op1[15:8] == 8'h82) begin
                        // CMP $ac0, $ac1
                        dec_alu_op_r <= ALU_SUB; dec_alu_wr_ac_r <= 1'b0;
                        dec_alu_a_r  <= ac[0]; dec_alu_b_r <= ac[1];
                    end else if (op1[15:8] == 8'h83) begin
                        // MULAXH
                        dec_is_mul_r <= 1'b1;
                    end else if (op1[15:8] == 8'h84) begin
                        // CLRP
                        dec_is_clrp_r <= 1'b1;
                    end else if (op1[15:8] == 8'h85) begin
                        // TSTPROD
                        dec_alu_op_r <= ALU_PASS_B; dec_alu_wr_ac_r <= 1'b0;
                        dec_alu_b_r  <= prod_cur_c;
                    end else if (op1[15:9] == 7'b1000011) begin
                        // TSTAXH
                        dec_alu_op_r <= ALU_TST16;
                        dec_alu_b_r  <= {8'd0, ax_h[op1[8]], 16'd0};
                    end else if (op1[15:8] >= 8'h8A && op1[15:8] <= 8'h8F) begin
                        // M2 (8A), M0 (8B), CLR15 (8C), SET15 (8D), SET16 (8E), SET40 (8F)
                        dec_sr_bit_we_r  <= 1'b1;
                        dec_sr_bit_val_r <= op1[8];
                        case (op1[10:9])
                            2'd1:    dec_sr_bit_idx_r <= 4'(SR_MUL);  // 8A/8B
                            2'd2:    dec_sr_bit_idx_r <= 4'(SR_UMUL); // 8C/8D
                            default: dec_sr_bit_idx_r <= 4'(SR_S40);  // 8E/8F
                        endcase
                    end else if ((op1 & 16'hF700) == 16'h9100) begin
                        // ASR16 (checked BEFORE 9xxx!)
                        dec_alu_op_r    <= ALU_SHIFT;
                        dec_alu_dst_r   <= op1[11];
                        dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r     <= ac[op1[11]];
                        dec_sh_amt_r    <= 6'd16;
                        dec_sh_right_r  <= 1'b1;
                        dec_sh_arith_r  <= 1'b1;
                    end else if ((op1 & 16'hF700) == 16'hB100) begin
                        // TST $acR (checked BEFORE A/Bxxx!)
                        dec_alu_op_r <= ALU_PASS_B; dec_alu_wr_ac_r <= 1'b0;
                        dec_alu_b_r  <= ac[op1[11]];
                    end else if ((op1 & 16'hE700) == 16'hC100) begin
                        // CMPAXH (checked BEFORE C/Dxxx!)
                        s_idx = op1[11]; t_idx = op1[12];
                        dec_alu_op_r <= ALU_SUB; dec_alu_wr_ac_r <= 1'b0;
                        dec_alu_a_r  <= ac[s_idx];
                        dec_alu_b_r  <= {{8{ax_h[t_idx][15]}}, ax_h[t_idx], 16'd0};
                    end else if ((op1 & 16'hF700) == 16'hA100) begin
                        // ABS $acD (checked BEFORE A/Bxxx!)
                        d_idx = op1[11];
                        dec_alu_dst_r   <= d_idx;
                        dec_alu_wr_ac_r <= 1'b1;
                        dec_alu_a_r     <= 40'd0;
                        dec_alu_b_r     <= ac[d_idx];
                        dec_alu_op_r    <= ac[d_idx][39] ? ALU_SUB_NCV : ALU_PASS_B;
                    end else if (op1[15:12] == 4'h9 || op1[15:13] == 3'b101 || op1[15:13] == 3'b110) begin
                        // 9xxx (MUL*), A/Bxxx (MULX*), C/Dxxx (MULC*)
                        d_idx = op1[8];
                        dec_is_mul_r  <= 1'b1;
                        dec_alu_dst_r <= d_idx;
                        case (op1[10:9])
                            2'd1: begin // *MVZ
                                dec_alu_op_r    <= ALU_ROUND;
                                dec_alu_wr_ac_r <= 1'b1;
                                dec_alu_a_r     <= prod_cur_c;
                            end
                            2'd2: begin // *AC
                                dec_alu_op_r    <= ALU_ADD_NCV;
                                dec_alu_wr_ac_r <= 1'b1;
                                dec_alu_a_r     <= ac[d_idx];
                                dec_alu_b_r     <= prod_cur_c;
                            end
                            2'd3: begin // *MV
                                dec_alu_op_r    <= ALU_PASS_B;
                                dec_alu_wr_ac_r <= 1'b1;
                                dec_alu_b_r     <= prod_cur_c;
                            end
                            default: ; // pure MUL / MULX / MULC
                        endcase
                    end else if (op1[15:12] == 4'hE) begin
                        // MADDX / MSUBX / MADDC / MSUBC
                        dec_is_mul_r <= 1'b1;
                    end else if (op1[15:12] == 4'hF) begin
                        // Fxxx: LSL16, MADD, LSR16, MSUB, ADDPAXZ, CLRL, MOVPZ
                        d_idx = op1[8];
                        dec_alu_dst_r <= d_idx;
                        case (op1[11:9])
                            3'd0, 3'd2: begin // LSL16 / LSR16
                                dec_alu_op_r    <= ALU_SHIFT;
                                dec_alu_wr_ac_r <= 1'b1;
                                dec_alu_a_r     <= ac[d_idx];
                                dec_sh_amt_r    <= 6'd16;
                                dec_sh_right_r  <= op1[10];
                                dec_sh_arith_r  <= 1'b0;
                            end
                            3'd1, 3'd3: begin // MADD / MSUB
                                dec_is_mul_r <= 1'b1;
                            end
                            3'd4, 3'd5: begin // ADDPAXZ
                                dec_alu_op_r    <= ALU_ADD;
                                dec_alu_wr_ac_r <= 1'b1;
                                dec_alu_a_r     <= {prod_cur_c[39:16], 16'd0};
                                dec_alu_b_r     <= {{8{ax_h[op1[9]][15]}}, ax_h[op1[9]], 16'd0};
                            end
                            3'd6: begin // CLRL
                                dec_alu_op_r    <= ALU_ROUND;
                                dec_alu_wr_ac_r <= 1'b1;
                                dec_alu_a_r     <= ac[d_idx];
                            end
                            3'd7: begin // MOVPZ
                                dec_alu_op_r    <= ALU_ROUND;
                                dec_alu_wr_ac_r <= 1'b1;
                                dec_alu_a_r     <= prod_cur_c;
                            end
                        endcase
                    end

                    // Unified signed-16-bit shift count decode (LSRN/ASRN/LSRNRX/ASRNRX/LSRNR/ASRNR)
                    if (use_sh16_d) begin
                        neg16_d = $unsigned(-sh16_d);
                        if (!sh16_d[15]) begin
                            dec_sh_right_r <= 1'b0;
                            dec_sh_amt_r   <= (sh16_d >= 16'sd40) ? 6'd40 : sh16_d[5:0];
                        end else begin
                            dec_sh_right_r <= 1'b1;
                            dec_sh_amt_r   <= (neg16_d >= 16'd40) ? 6'd40 : neg16_d[5:0];
                        end
                    end
                end
            end

            // Reset-free Accelerator datapath latching
            if (state == ST_ACC_WAIT && mem_ready && !acc_is_raw) begin
                ci_d           = acc_pred[6:4];
                acc_raw_lat   <= acc_raw_samp_c;
                acc_c1_lat    <= $signed(acc_coef[{ci_d, 1'b0}]);
                acc_c2_lat    <= $signed(acc_coef[{ci_d, 1'b1}]);
                acc_scale_lat <= 18'sd1 <<< acc_pred[3:0];
            end
            if (state == ST_ACC_CALC3) begin
                acc_iir_r <= $signed(mac_p_r[35:0]); // 1024 + c1 * yn1
            end
            if (state == ST_ACC_CALC4) begin
                acc_iir_r <= acc_iir_r + $signed(mac_p_r[35:0]); // 1024 + c1 * yn1 + c2 * yn2
            end
            if (state == ST_ACC_WB && acc_wb_need_pred_c) begin
                acc_val_lat       <= acc_sat16_c;
                acc_next_curr_lat <= acc_curr + 32'd3; // (acc_curr + 1) + 2
                acc_step_lat      <= 4'd4;
            end
            if (dmem_wr_start_acc) begin
                acc_val_lat <= dmem_wr_val;
            end
        end
    end

    // =========================================================================
    // 8. Main Synchronous Control & Architectural Register Engine
    // =========================================================================
    always_ff @(posedge clk or negedge rst_n) begin
        logic [15:0] ea, dmem_val;
        logic [7:0]  ext;
        logic [1:0]  ar_s;
        logic [31:0] ncurr;
        logic [7:0]  byte_val;

        if (!rst_n) begin
            state             <= ST_FETCH_ADDR;
            pc                <= 16'h8000;
            next_pc           <= 16'h8001;
            op1               <= 16'd0;
            op2               <= 16'd0;
            if_skip_next      <= 1'b0;
            skip_loop_zero    <= 1'b0;
            halted_internal   <= 1'b0;
            for (int i = 0; i < 4; i++) begin
                ar[i]    <= 16'd0;
                ix[i]    <= 16'd0;
                wr[i]    <= 16'hFFFF;
                st_sp[i] <= 4'd0;
            end
            ext_ar0_en        <= 1'b0;
            ext_ar0_idx       <= 2'd0;
            ext_ar0_val       <= 16'd0;
            ext_ar3_en        <= 1'b0;
            ext_ar3_val       <= 16'd0;
            ext_d0_en         <= 1'b0;
            ext_d0_reg        <= 3'd0;
            ext_d0_val        <= 16'd0;
            ext_d0_ext        <= 1'b0;
            ext_d1_en         <= 1'b0;
            ext_d1_reg        <= 2'd0;
            ext_d1_val        <= 16'd0;
            ext_ls_wr_pend    <= 1'b0;
            ext_ls_wr_addr    <= 16'd0;
            ext_ls_wr_val     <= 16'd0;
            ext_ar3_agu_pend  <= 1'b0;
            ext_ar3_agu_add   <= 1'b0;
            mem_rd_addr       <= 16'd0;
            mem_rd_dst        <= 5'd0;
            mem_rd_extend     <= 1'b0;
            mem_rd_ext_slot   <= 1'b0;
            ext_r2_addr       <= 16'd0;
            ext_need_r2       <= 1'b0;
            cr                <= 16'h00FF;
            sr                <= 16'h0000;
            prod_l            <= 16'd0; prod_m1 <= 16'd0; prod_h <= 16'd0; prod_m2 <= 16'd0;
            ax_l[0]           <= 16'd0; ax_l[1] <= 16'd0;
            ax_h[0]           <= 16'd0; ax_h[1] <= 16'd0;
            ac[0]             <= 40'd0; ac[1]   <= 40'd0;
            for (int i = 0; i < 16; i++) acc_coef[i] <= 16'd0;
            reg_dscr          <= 16'd0; reg_dsbl <= 16'd0; reg_dspa <= 16'd0;
            reg_dsmah         <= 16'd0; reg_dsmal <= 16'd0; reg_amdm <= 16'd0;
            acc_fmt           <= 16'd0; acc_unk <= 16'h0003;
            acc_start         <= 32'd0; acc_end <= 32'd0; acc_curr <= 32'd0;
            acc_pred          <= 16'd0; acc_yn1 <= 16'sd0; acc_yn2 <= 16'sd0;
            acc_gain          <= 16'sd0; acc_in <= 16'd0;
            acc_reads_stopped <= 1'b0;
            exc_acc_ovf_pend  <= 1'b0;
            exc_raw_rd_pend   <= 1'b0;
            exc_raw_wr_pend   <= 1'b0;
            acc_is_raw        <= 1'b0;
            acc_return_to_ext <= 1'b0;
            acc_is_adpcm_r    <= 1'b0;
            acc_gshift_sel_r  <= 2'd0;
            acc_wr_phase      <= 1'b0;
            dma_active        <= 1'b0;
            dma_dir_to_mem    <= 1'b0;
            dma_is_iram       <= 1'b0;
            dma_words_rem     <= 16'd0;
            dma_dsp_ptr       <= 12'd0;
            dma_mem_ptr       <= 25'd0;
            dma_phase         <= 3'd0;
            dma_hi_word       <= 16'd0;
            mem_req           <= 1'b0;
            mem_we            <= 1'b0;
            mem_addr          <= 26'd0;
            mem_wdata         <= 32'd0;
            core_iram_we      <= 1'b0;
            core_dram_we      <= 1'b0;
            core_iram_addr    <= 12'd0;
            core_irom_addr    <= 12'd0;
            core_dram_addr    <= 12'd0;
            core_drom_addr    <= 11'd0;
            core_iram_wdata   <= 16'd0;
            core_dram_wdata   <= 16'd0;
            fetch_pc_lat      <= 16'h8000;
            dsp_irq_pulse     <= 1'b0;
            dsp_pi_int_ack    <= 1'b0;
            cpu_mbox_rd_lo    <= 1'b0;
            dsp_mbox_wr_hi    <= 1'b0;
            dsp_mbox_wr_lo    <= 1'b0;
            dsp_mbox_hi       <= 16'd0;
            dsp_mbox_lo       <= 16'd0;
            insn_cnt          <= 32'd0;
        end else begin
            // Clear 1-cycle strobes
            core_iram_we   <= 1'b0;
            core_dram_we   <= 1'b0;
            dsp_irq_pulse  <= 1'b0;
            dsp_pi_int_ack <= 1'b0;
            cpu_mbox_rd_lo <= 1'b0;
            dsp_mbox_wr_hi <= 1'b0;
            dsp_mbox_wr_lo <= 1'b0;

            if (dsp_reset) begin
                state             <= ST_FETCH_ADDR;
                pc                <= dsp_boot_irom ? 16'h8000 : 16'h0000;
                next_pc           <= dsp_boot_irom ? 16'h8001 : 16'h0001;
                fetch_pc_lat      <= dsp_boot_irom ? 16'h8000 : 16'h0000;
                if_skip_next      <= 1'b0;
                skip_loop_zero    <= 1'b0;
                halted_internal   <= 1'b0;
                for (int i = 0; i < 4; i++) begin
                    ar[i] <= 16'd0; ix[i] <= 16'd0; wr[i] <= 16'hFFFF;
                    st_sp[i] <= 4'd0;
                end
                ext_ar0_en        <= 1'b0;
                ext_ar3_en        <= 1'b0;
                ext_d0_en         <= 1'b0;
                ext_d1_en         <= 1'b0;
                ext_ls_wr_pend    <= 1'b0;
                ext_ar3_agu_pend  <= 1'b0;
                cr                <= 16'h00FF;
                sr                <= 16'h0000;
                acc_reads_stopped <= 1'b0;
                exc_acc_ovf_pend  <= 1'b0;
                exc_raw_rd_pend   <= 1'b0;
                exc_raw_wr_pend   <= 1'b0;
                dma_active        <= 1'b0;
                dma_words_rem     <= 16'd0;
                mem_req           <= 1'b0;
                mem_we            <= 1'b0;
            end else
            // -----------------------------------------------------------------
            // Priority 1: Hardware DSP <-> MEM1 DMA Engine (0xFFC9..0xFFCF)
            // -----------------------------------------------------------------
            if (dma_active && (state == ST_FETCH_ADDR || state == ST_DMA_RUN)) begin
                state <= ST_DMA_RUN;
                if (dma_words_rem == 16'd0) begin
                    dma_active <= 1'b0;
                    mem_req    <= 1'b0;
                    state      <= ST_FETCH_ADDR;
                end else if (!dma_dir_to_mem) begin
                    case (dma_phase)
                        3'd0: begin
                            mem_req   <= 1'b1;
                            mem_we    <= 1'b0;
                            mem_addr  <= {1'b0, dma_mem_ptr[24:2], 2'b00};
                            dma_phase <= 3'd1;
                        end
                        3'd1: begin
                            if (mem_ready) begin
                                mem_req <= 1'b0;
                                if (dma_is_iram) begin
                                    core_iram_we    <= 1'b1;
                                    core_iram_addr  <= dma_dsp_ptr;
                                    core_iram_wdata <= mem_rdata[31:16];
                                end else begin
                                    core_dram_we    <= 1'b1;
                                    core_dram_addr  <= dma_dsp_ptr;
                                    core_dram_wdata <= mem_rdata[31:16];
                                end
                                dma_hi_word   <= mem_rdata[15:0];
                                dma_dsp_ptr   <= dma_dsp_ptr + 12'd1;
                                dma_words_rem <= dma_words_rem - 16'd1;
                                dma_phase     <= (dma_words_rem > 16'd1) ? 3'd2 : 3'd0;
                                dma_mem_ptr   <= dma_mem_ptr + 25'd4;
                            end
                        end
                        3'd2: begin
                            if (dma_is_iram) begin
                                core_iram_we    <= 1'b1;
                                core_iram_addr  <= dma_dsp_ptr;
                                core_iram_wdata <= dma_hi_word;
                            end else begin
                                core_dram_we    <= 1'b1;
                                core_dram_addr  <= dma_dsp_ptr;
                                core_dram_wdata <= dma_hi_word;
                            end
                            dma_dsp_ptr   <= dma_dsp_ptr + 12'd1;
                            dma_words_rem <= dma_words_rem - 16'd1;
                            dma_phase     <= 3'd0;
                        end
                        default: dma_phase <= 3'd0;
                    endcase
                end else begin
                    case (dma_phase)
                        3'd0: begin
                            core_iram_addr <= dma_dsp_ptr;
                            core_dram_addr <= dma_dsp_ptr;
                            dma_phase      <= 3'd1;
                        end
                        3'd1: begin
                            core_iram_addr <= dma_dsp_ptr + 12'd1;
                            core_dram_addr <= dma_dsp_ptr + 12'd1;
                            dma_phase      <= 3'd2;
                        end
                        3'd2: begin
                            dma_hi_word <= dma_is_iram ? iram_rdata : dram_rdata;
                            dma_phase   <= 3'd3;
                        end
                        3'd3: begin
                            mem_req   <= 1'b1;
                            mem_we    <= 1'b1;
                            mem_addr  <= {1'b0, dma_mem_ptr[24:2], 2'b00};
                            mem_wdata <= {dma_hi_word, (dma_is_iram ? iram_rdata : dram_rdata)};
                            dma_phase <= 3'd4;
                        end
                        3'd4: begin
                            if (mem_ready) begin
                                mem_req       <= 1'b0;
                                mem_we        <= 1'b0;
                                dma_dsp_ptr   <= dma_dsp_ptr + 12'd2;
                                dma_mem_ptr   <= dma_mem_ptr + 25'd4;
                                dma_words_rem <= (dma_words_rem >= 16'd2) ? (dma_words_rem - 16'd2) : 16'd0;
                                dma_phase     <= 3'd0;
                            end
                        end
                        default: dma_phase <= 3'd0;
                    endcase
                end
            end else if (!dsp_halt && !halted_internal) begin
                // -------------------------------------------------------------
                // Priority 2: Fetch -> Parallel EXT -> ST_DECODE -> ST_EXEC
                // -------------------------------------------------------------
                case (state)
                    ST_FETCH_ADDR: begin
                        if (!if_skip_next && !skip_loop_zero && dsp_pi_int && sr[SR_EXT]) begin
                            st_sp[0]       <= st_sp[0] + 4'd1;
                            st_sp[1]       <= st_sp[1] + 4'd1;
                            sr[SR_EXT]     <= 1'b0;
                            dsp_pi_int_ack <= 1'b1;
                            pc             <= 16'h000E;
                            core_iram_addr <= 12'h00E;
                            core_irom_addr <= 12'h00E;
                            fetch_pc_lat   <= 16'h000E;
                            state          <= ST_FETCH_BRAM;
                        end else if (!if_skip_next && !skip_loop_zero && exc_acc_ovf_pend && sr[SR_INT]) begin
                            exc_acc_ovf_pend <= 1'b0;
                            st_sp[0]       <= st_sp[0] + 4'd1;
                            st_sp[1]       <= st_sp[1] + 4'd1;
                            sr[SR_INT]     <= 1'b0;
                            pc             <= 16'h000A;
                            core_iram_addr <= 12'h00A;
                            core_irom_addr <= 12'h00A;
                            fetch_pc_lat   <= 16'h000A;
                            state          <= ST_FETCH_BRAM;
                        end else if (!if_skip_next && !skip_loop_zero && exc_raw_wr_pend && sr[SR_INT]) begin
                            exc_raw_wr_pend <= 1'b0;
                            st_sp[0]       <= st_sp[0] + 4'd1;
                            st_sp[1]       <= st_sp[1] + 4'd1;
                            sr[SR_INT]     <= 1'b0;
                            pc             <= 16'h0008;
                            core_iram_addr <= 12'h008;
                            core_irom_addr <= 12'h008;
                            fetch_pc_lat   <= 16'h0008;
                            state          <= ST_FETCH_BRAM;
                        end else if (!if_skip_next && !skip_loop_zero && exc_raw_rd_pend && sr[SR_INT]) begin
                            exc_raw_rd_pend <= 1'b0;
                            st_sp[0]       <= st_sp[0] + 4'd1;
                            st_sp[1]       <= st_sp[1] + 4'd1;
                            sr[SR_INT]     <= 1'b0;
                            pc             <= 16'h0006;
                            core_iram_addr <= 12'h006;
                            core_irom_addr <= 12'h006;
                            fetch_pc_lat   <= 16'h0006;
                            state          <= ST_FETCH_BRAM;
                        end else begin
                            core_iram_addr <= pc[11:0];
                            core_irom_addr <= pc[11:0];
                            fetch_pc_lat   <= pc;
                            state          <= ST_FETCH_BRAM;
                        end
                    end

                    ST_FETCH_BRAM: begin
                        state <= ST_FETCH_WAIT;
                    end

                    ST_FETCH_WAIT: begin
                        op1 <= fetch_word;
                        if (skip_loop_zero) begin
                            skip_loop_zero <= 1'b0;
                            pc             <= pc + (op_needs_imm16(fetch_word) ? 16'd2 : 16'd1);
                            state          <= ST_FETCH_ADDR;
                        end else if (op_needs_imm16(fetch_word)) begin
                            core_iram_addr <= pc[11:0] + 12'd1;
                            core_irom_addr <= pc[11:0] + 12'd1;
                            fetch_pc_lat   <= pc + 16'd1;
                            next_pc        <= pc + 16'd2;
                            state          <= ST_FETCH2_ADDR;
                        end else begin
                            next_pc <= pc + 16'd1;
                            if (!if_skip_next && op_is_extendable(fetch_word) && (get_ext_op(fetch_word) != 8'h00))
                                state <= ST_EXT_PRE;
                            else
                                state <= ST_DECODE;
                        end
                    end

                    ST_FETCH2_ADDR: begin
                        state <= ST_FETCH2_WAIT;
                    end

                    ST_FETCH2_WAIT: begin
                        op2   <= fetch_word;
                        state <= ST_DECODE;
                    end

                    // ---------------------------------------------------------
                    // Parallel EXT Op Pre-Stage
                    // ---------------------------------------------------------
                    ST_EXT_PRE: begin
                        ext = get_ext_op(op1);
                        ext_ar0_en       <= 1'b0;
                        ext_ar3_en       <= 1'b0;
                        ext_d0_en        <= 1'b0;
                        ext_d0_ext       <= 1'b0;
                        ext_d1_en        <= 1'b0;
                        ext_need_r2      <= 1'b0;
                        ext_ls_wr_pend   <= 1'b0;
                        ext_ar3_agu_pend <= 1'b0;

                        if ((ext & 8'hFC) == 8'h04 || (ext & 8'hFC) == 8'h08 || (ext & 8'hFC) == 8'h0C) begin
                            // DR / IR / NR $arR
                            ext_ar0_en  <= 1'b1; ext_ar0_idx <= ext[1:0]; ext_ar0_val <= agu_res;
                            state       <= ST_DECODE;
                        end else if ((ext & 8'hF0) == 8'h10) begin
                            // MV $axD.D, $acS.S
                            ext_d0_en  <= 1'b1; ext_d0_reg <= {1'b0, ext[3:2]};
                            ext_d0_val <= reg_rd_val;
                            state      <= ST_DECODE;
                        end else if ((ext & 8'hE0) == 8'h20) begin
                            // S / SN (DMEM write driven by shared dmem_wr mux)
                            ext_ar0_en <= 1'b1; ext_ar0_idx <= ext[1:0]; ext_ar0_val <= agu_res;
                            state      <= ST_DECODE;
                        end else if ((ext & 8'hC0) == 8'h40) begin
                            // L / LN
                            ar_s = ext[1:0];
                            ea   = ar[ar_s];
                            ext_d0_en       <= 1'b1; ext_d0_reg <= ext[5:3]; ext_d0_ext <= (ext[5:3] >= 3'd6);
                            ext_ar0_en      <= 1'b1; ext_ar0_idx <= ar_s; ext_ar0_val <= agu_res;
                            mem_rd_addr     <= ea;
                            mem_rd_ext_slot <= 1'b0;
                            core_dram_addr  <= ea[11:0];
                            core_drom_addr  <= ea[10:0];
                            state           <= ST_EXT_R1_WAIT;
                        end else if ((ext & 8'hC0) == 8'h80) begin
                            // LS* / SL*
                            ext_ls_wr_pend <= 1'b1;
                            ext_ls_wr_val  <= reg_rd_val;
                            if (!ext[1]) begin
                                ext_ls_wr_addr <= ar[3];
                                ea = ar[0];
                            end else begin
                                ext_ls_wr_addr <= ar[0];
                                ea = ar[3];
                            end
                            ext_d0_en        <= 1'b1; ext_d0_reg <= {1'b0, ext[5:4]};
                            ext_ar0_en       <= 1'b1; ext_ar0_idx <= 2'd0; ext_ar0_val <= agu_res;
                            ext_ar3_en       <= 1'b1;
                            ext_ar3_agu_pend <= 1'b1;
                            ext_ar3_agu_add  <= ext[3];
                            mem_rd_addr      <= ea;
                            mem_rd_ext_slot  <= 1'b0;
                            core_dram_addr   <= ea[11:0];
                            core_drom_addr   <= ea[10:0];
                            state            <= ST_EXT_R1_WAIT;
                        end else if ((ext & 8'hC0) == 8'hC0) begin
                            // LD* / LDAX*
                            if (ext[1:0] == 2'b11) begin
                                ar_s = {1'b0, ext[5]};
                                ext_d0_en <= 1'b1; ext_d0_reg <= {2'b01, ext[4]};
                                ext_d1_en <= 1'b1; ext_d1_reg <= {1'b0,  ext[4]};
                            end else begin
                                ar_s = ext[1:0];
                                ext_d0_en <= 1'b1; ext_d0_reg <= {1'b0, ext[5], 1'b0};
                                ext_d1_en <= 1'b1; ext_d1_reg <= {ext[4], 1'b1};
                            end
                            ext_ar0_en       <= 1'b1; ext_ar0_idx <= ar_s; ext_ar0_val <= agu_res;
                            ext_ar3_en       <= 1'b1;
                            ext_ar3_agu_pend <= 1'b1;
                            ext_ar3_agu_add  <= ext[3];
                            ea = ar[ar_s];
                            ext_r2_addr     <= (ea[15:10] == ar[3][15:10]) ? ea : ar[3];
                            ext_need_r2     <= 1'b1;
                            mem_rd_addr     <= ea;
                            mem_rd_ext_slot <= 1'b0;
                            core_dram_addr  <= ea[11:0];
                            core_drom_addr  <= ea[10:0];
                            state           <= ST_EXT_R1_WAIT;
                        end else begin
                            state <= ST_DECODE;
                        end
                    end

                    ST_EXT_R1_WAIT: begin
                        if (ext_ar3_agu_pend) begin
                            ext_ar3_agu_pend <= 1'b0;
                            ext_ar3_val      <= agu_res;
                        end
                        if (mem_rd_addr[15:12] == 4'hF) begin
                            if (mem_rd_addr == 16'hFFFF) cpu_mbox_rd_lo <= 1'b1;
                            if (mem_rd_addr == 16'hFFDD && !acc_reads_stopped) begin
                                start_acc_read(1'b0, 1'b1);
                                state <= ST_ACC_WAIT;
                            end else if (mem_rd_addr == 16'hFFD3) begin
                                start_acc_read(1'b1, 1'b1);
                                state <= ST_ACC_WAIT;
                            end else begin
                                if (!mem_rd_ext_slot) ext_d0_val <= dmem_mmio_rdata;
                                else                  ext_d1_val <= dmem_mmio_rdata;
                                if (!mem_rd_ext_slot && ext_need_r2) begin
                                    mem_rd_addr     <= ext_r2_addr;
                                    mem_rd_ext_slot <= 1'b1;
                                    core_dram_addr  <= ext_r2_addr[11:0];
                                    core_drom_addr  <= ext_r2_addr[10:0];
                                    state           <= ST_EXT_R1_WAIT;
                                end else begin
                                    state <= ext_ls_wr_pend ? ST_EXT_LS_WR : ST_DECODE;
                                end
                            end
                        end else begin
                            state <= ST_EXT_R2_WAIT;
                        end
                    end

                    ST_EXT_R2_WAIT: begin
                        dmem_val = (mem_rd_addr[15:12] == 4'h1) ? drom_rdata :
                                   (mem_rd_addr[15:12] == 4'h0) ? dram_rdata : 16'd0;
                        if (!mem_rd_ext_slot) ext_d0_val <= dmem_val;
                        else                  ext_d1_val <= dmem_val;
                        if (!mem_rd_ext_slot && ext_need_r2) begin
                            mem_rd_addr     <= ext_r2_addr;
                            mem_rd_ext_slot <= 1'b1;
                            core_dram_addr  <= ext_r2_addr[11:0];
                            core_drom_addr  <= ext_r2_addr[10:0];
                            state           <= ST_EXT_R1_WAIT;
                        end else begin
                            state <= ext_ls_wr_pend ? ST_EXT_LS_WR : ST_DECODE;
                        end
                    end

                    ST_EXT_LS_WR: begin
                        // DMEM write driven by shared dmem_wr mux (may override state -> ST_ACC_WR_WAIT)
                        ext_ls_wr_pend <= 1'b0;
                        state          <= ST_DECODE;
                    end

                    // ---------------------------------------------------------
                    // Stage 1: ST_DECODE (latches operands & MAC A/B/C in reset-free block)
                    // ---------------------------------------------------------
                    ST_DECODE: begin
                        state <= ST_EXEC;
                    end

                    // ---------------------------------------------------------
                    // Stage 2: ST_EXEC (Single Shared ALU / Shifter / SR / Ctrl / EXT Commit)
                    // ---------------------------------------------------------
                    ST_EXEC: begin
                        insn_cnt <= insn_cnt + 32'd1;

                        if (dec_loop_end_pop_r) begin
                            st_sp[0] <= dec_sp0_eff_r;
                            st_sp[2] <= st_sp[2] - 4'd1;
                            st_sp[3] <= st_sp[3] - 4'd1;
                        end

                        if (if_skip_next) begin
                            if_skip_next <= 1'b0;
                            pc           <= dec_eff_next_pc_r;
                            state        <= ST_FETCH_ADDR;
                        end else begin
                            pc    <= dec_eff_next_pc_r;
                            state <= ST_FETCH_ADDR;

                            // 1) Shared 40-bit ALU / Shifter / 16-bit Bitwise / SR Flag Update
                            case (dec_alu_op_r)
                                ALU_ADD, ALU_ADD_NCV, ALU_SUB, ALU_SUB_NCV,
                                ALU_PASS_B, ALU_ROUND, ALU_SHIFT: begin
                                    if (dec_alu_wr_ac_r)
                                        ac[dec_alu_dst_r] <= alu_res40_c;
                                    sr <= alu_sr_next_c;
                                end
                                ALU_XOR16, ALU_AND16, ALU_OR16, ALU_NOT16: begin
                                    ac[dec_alu_dst_r][31:16] <= alu_res16_c;
                                    sr                       <= alu_sr_next_c;
                                end
                                ALU_TST16: begin
                                    sr <= alu_sr_next_c;
                                end
                                ALU_ANDF: begin
                                    sr[SR_LZ] <= alu_lz_andf_c;
                                end
                                ALU_ANDCF: begin
                                    sr[SR_LZ] <= alu_lz_andcf_c;
                                end
                                default: ;
                            endcase

                            // 2) Single-bit SR writes (SBCLR/SBSET/M2/M0/CLR15/SET15/SET16/SET40)
                            if (dec_sr_bit_we_r)
                                sr[dec_sr_bit_idx_r] <= dec_sr_bit_val_r;

                            // 3) CLRP
                            if (dec_is_clrp_r) begin
                                prod_l <= 16'h0000; prod_m1 <= 16'hFFF0;
                                prod_h <= 16'h00FF; prod_m2 <= 16'h0010;
                            end

                            // 4) Circular AR update (DAR/IAR/SUBARN/ADDARN/ILRR*/LRR*/SRR*)
                            if (dec_ar_we_r)
                                ar[dec_ar_dst_r] <= dec_agu_res_r;

                            // 5) Pop stack if source reg was ST0..ST3 (LOOP/BLOOP/SR/SRR*/MRR)
                            if (dec_pop_reg_en_r && (st_sp[dec_pop_reg_idx_r] != 4'd0))
                                st_sp[dec_pop_reg_idx_r] <= st_sp[dec_pop_reg_idx_r] - 4'd1;

                            // 6) Control flow & memory reads
                            if (dec_is_halt_r) begin
                                halted_internal <= 1'b1;
                                pc              <= pc;
                            end else if (dec_is_loop_r) begin
                                if (dec_v16_r != 16'd0) begin
                                    st_sp[0] <= dec_sp0_eff_r + 4'd1;
                                    st_sp[2] <= st_sp[2] + 4'd1;
                                    st_sp[3] <= st_sp[3] + 4'd1;
                                end else begin
                                    if (dec_loop_is_block_r) pc <= op2;
                                    skip_loop_zero <= 1'b1;
                                end
                            end else if (dec_is_ifcc_r) begin
                                if (!dec_cond_ok_r) if_skip_next <= 1'b1;
                            end else if (dec_is_jmp_r) begin
                                if (dec_cond_ok_r) pc <= dec_ea_r;
                            end else if (dec_is_call_r) begin
                                if (dec_cond_ok_r) begin
                                    st_sp[0] <= dec_sp0_eff_r + 4'd1;
                                    pc       <= dec_ea_r;
                                end
                            end else if (dec_is_ret_r) begin
                                if (dec_cond_ok_r && (dec_sp0_eff_r != 4'd0)) begin
                                    pc       <= dec_st0_val_r;
                                    st_sp[0] <= dec_sp0_eff_r - 4'd1;
                                end
                            end else if (dec_is_rti_r) begin
                                if (dec_cond_ok_r) begin
                                    if (dec_sp0_eff_r != 4'd0) begin
                                        pc       <= dec_st0_val_r;
                                        st_sp[0] <= dec_sp0_eff_r - 4'd1;
                                    end
                                    if (st_sp[1] != 4'd0) begin
                                        sr       <= dec_st1_val_r & 16'hFEFF;
                                        st_sp[1] <= st_sp[1] - 4'd1;
                                    end
                                end
                            end else if (dec_is_dmem_rd_r) begin
                                mem_rd_addr    <= dec_ea_r;
                                mem_rd_dst     <= dec_rd_dst_r;
                                mem_rd_extend  <= 1'b1;
                                core_dram_addr <= dec_ea_r[11:0];
                                core_drom_addr <= dec_ea_r[10:0];
                                state          <= ST_MEM_WAIT;
                            end else if (dec_is_imem_rd_r) begin
                                mem_rd_dst     <= dec_rd_dst_r;
                                mem_rd_extend  <= 1'b1;
                                core_iram_addr <= dec_ea_r[11:0];
                                core_irom_addr <= dec_ea_r[11:0];
                                fetch_pc_lat   <= dec_ea_r;
                                state          <= ST_IMEM_WAIT;
                            end else if (dec_is_mul_r) begin
                                state <= ST_MUL_P;
                            end

                            // 7) Commit Parallel EXT Backlog (AFTER Main ALU so EXT L/LN overrides ac!)
                            if (ext_ar0_en) begin
                                ar[ext_ar0_idx] <= ext_ar0_val;
                                ext_ar0_en      <= 1'b0;
                            end
                            if (ext_ar3_en) begin
                                ar[3]      <= ext_ar3_val;
                                ext_ar3_en <= 1'b0;
                            end
                            if (ext_d0_en) begin
                                case (ext_d0_reg)
                                    3'd0: ax_l[0]     <= ext_d0_val;
                                    3'd1: ax_l[1]     <= ext_d0_val;
                                    3'd2: ax_h[0]     <= ext_d0_val;
                                    3'd3: ax_h[1]     <= ext_d0_val;
                                    3'd4: ac[0][15:0] <= ext_d0_val;
                                    3'd5: ac[1][15:0] <= ext_d0_val;
                                    3'd6: if (ext_d0_ext && sr[SR_S40]) ac[0] <= {{8{ext_d0_val[15]}}, ext_d0_val, 16'd0};
                                          else                          ac[0][31:16] <= ext_d0_val;
                                    3'd7: if (ext_d0_ext && sr[SR_S40]) ac[1] <= {{8{ext_d0_val[15]}}, ext_d0_val, 16'd0};
                                          else                          ac[1][31:16] <= ext_d0_val;
                                endcase
                                ext_d0_en <= 1'b0;
                            end
                            if (ext_d1_en) begin
                                case (ext_d1_reg)
                                    2'd0: ax_l[0] <= ext_d1_val;
                                    2'd1: ax_l[1] <= ext_d1_val;
                                    2'd2: ax_h[0] <= ext_d1_val;
                                    2'd3: ax_h[1] <= ext_d1_val;
                                endcase
                                ext_d1_en <= 1'b0;
                            end
                        end
                    end

                    // ---------------------------------------------------------
                    // Stage 3 & 4: Pipelined DSP48E2 MAC Post-Add & Prod WB
                    // ---------------------------------------------------------
                    ST_MUL_P: begin
                        state <= ST_MUL_WB;
                    end

                    ST_MUL_WB: begin
                        prod_l  <= mac_p_r[15:0];
                        prod_m1 <= mac_p_r[31:16];
                        prod_h  <= {8'd0, mac_p_r[39:32]};
                        prod_m2 <= 16'd0;
                        state   <= ST_FETCH_ADDR;
                    end

                    // ---------------------------------------------------------
                    // Standalone DMEM/DROM/MMIO & IMEM Read Completion
                    // ---------------------------------------------------------
                    ST_MEM_WAIT: begin
                        if (mem_rd_addr[15:12] == 4'hF) begin
                            if (mem_rd_addr == 16'hFFFF) cpu_mbox_rd_lo <= 1'b1;
                            if (mem_rd_addr == 16'hFFDD && !acc_reads_stopped) begin
                                start_acc_read(1'b0, 1'b0);
                                state <= ST_ACC_WAIT;
                            end else if (mem_rd_addr == 16'hFFD3) begin
                                start_acc_read(1'b1, 1'b0);
                                state <= ST_ACC_WAIT;
                            end else begin
                                state <= ST_FETCH_ADDR;
                            end
                        end else begin
                            state <= ST_MEM2_WAIT;
                        end
                    end

                    ST_MEM2_WAIT: begin
                        state <= ST_FETCH_ADDR;
                    end

                    ST_IMEM_WAIT: begin
                        state <= ST_IMEM2_WAIT;
                    end

                    ST_IMEM2_WAIT: begin
                        state <= ST_FETCH_ADDR;
                    end

                    // ---------------------------------------------------------
                    // Hardware ARAM / 4-bit GC-ADPCM Accelerator Read
                    // (Reuses the single shared pipelined DSP48E2 MAC!)
                    // ---------------------------------------------------------
                    ST_ACC_WAIT: begin
                        if (mem_ready) begin
                            mem_req <= 1'b0;
                            if (acc_is_raw) begin
                                ncurr = (acc_fmt[1:0] != 2'd3) ? (acc_curr + 32'd1)
                                                               : ((acc_curr & 32'hFFFF_FFFC) | ((acc_curr + 32'd1) & 32'd3));
                                if ((ncurr - 32'd1) == acc_end) begin
                                    ncurr           = acc_start;
                                    exc_raw_rd_pend <= 1'b1;
                                end
                                acc_curr <= ncurr & 32'hBFFF_FFFF;
                                if (acc_return_to_ext) begin
                                    if (!mem_rd_ext_slot) ext_d0_val <= acc_raw_samp_c;
                                    else                  ext_d1_val <= acc_raw_samp_c;
                                    if (!mem_rd_ext_slot && ext_need_r2) begin
                                        mem_rd_addr     <= ext_r2_addr;
                                        mem_rd_ext_slot <= 1'b1;
                                        core_dram_addr  <= ext_r2_addr[11:0];
                                        core_drom_addr  <= ext_r2_addr[10:0];
                                        state           <= ST_EXT_R1_WAIT;
                                    end else state <= ext_ls_wr_pend ? ST_EXT_LS_WR : ST_DECODE;
                                end else begin
                                    state <= ST_FETCH_ADDR;
                                end
                            end else begin
                                acc_is_adpcm_r   <= (acc_fmt[3:2] == 2'd0);
                                acc_gshift_sel_r <= acc_fmt[5:4];
                                // Fast path: PCM16 (0x000A) / PCM8 (0x0019) need zero multiplies!
                                if (acc_fmt[3:2] != 2'd0 && (acc_fmt == 16'h000A || acc_fmt == 16'h0019))
                                    state <= ST_ACC_WB;
                                else
                                    state <= ST_ACC_CALC0;
                            end
                        end
                    end

                    ST_ACC_CALC0: state <= ST_ACC_CALC1;
                    ST_ACC_CALC1: state <= ST_ACC_CALC2;
                    ST_ACC_CALC2: state <= acc_is_adpcm_r ? ST_ACC_CALC3 : ST_ACC_WB;
                    ST_ACC_CALC3: state <= ST_ACC_CALC4;
                    ST_ACC_CALC4: state <= ST_ACC_WB;

                    ST_ACC_WB: begin
                        acc_yn2 <= acc_yn1;
                        acc_yn1 <= acc_sat16_c;
                        if (acc_is_adpcm_r) begin
                            ncurr = acc_curr + 32'd1;
                            if ((acc_end[3:0] == 4'h0) && (ncurr == acc_end)) begin
                                acc_curr          <= (acc_start + 32'd1) & 32'hBFFF_FFFF;
                                acc_reads_stopped <= 1'b1;
                                exc_acc_ovf_pend  <= 1'b1;
                            end else if ((acc_end[3:0] == 4'h1) && (ncurr == (acc_end - 32'd1))) begin
                                acc_curr          <= acc_start & 32'hBFFF_FFFF;
                                acc_reads_stopped <= 1'b1;
                                exc_acc_ovf_pend  <= 1'b1;
                            end else if (ncurr[3:0] == 4'h0) begin
                                mem_req  <= 1'b1;
                                mem_we   <= 1'b0;
                                mem_addr <= {1'b1, 1'b0, ncurr[24:3], 2'b00};
                            end else begin
                                if (ncurr == (acc_end + 32'd1)) begin
                                    acc_curr          <= acc_start & 32'hBFFF_FFFF;
                                    acc_reads_stopped <= 1'b1;
                                    exc_acc_ovf_pend  <= 1'b1;
                                end else begin
                                    acc_curr <= ncurr & 32'hBFFF_FFFF;
                                end
                            end
                        end else begin
                            ncurr = (acc_fmt[3:2] == 2'd1) ? acc_curr : (acc_curr + 32'd1);
                            if (ncurr == (acc_end + 32'd1)) begin
                                acc_curr          <= acc_start & 32'hBFFF_FFFF;
                                acc_reads_stopped <= 1'b1;
                                exc_acc_ovf_pend  <= 1'b1;
                            end else begin
                                acc_curr <= ncurr & 32'hBFFF_FFFF;
                            end
                        end

                        if (acc_wb_need_pred_c) begin
                            state <= ST_ACC_PRED_WAIT;
                        end else if (acc_return_to_ext) begin
                            if (!mem_rd_ext_slot) ext_d0_val <= acc_sat16_c;
                            else                  ext_d1_val <= acc_sat16_c;
                            if (!mem_rd_ext_slot && ext_need_r2) begin
                                mem_rd_addr <= ext_r2_addr; mem_rd_ext_slot <= 1'b1;
                                core_dram_addr <= ext_r2_addr[11:0]; core_drom_addr <= ext_r2_addr[10:0];
                                state <= ST_EXT_R1_WAIT;
                            end else state <= ext_ls_wr_pend ? ST_EXT_LS_WR : ST_DECODE;
                        end else begin
                            state <= ST_FETCH_ADDR;
                        end
                    end

                    ST_ACC_PRED_WAIT: begin
                        if (mem_ready) begin
                            mem_req <= 1'b0;
                            case (acc_next_curr_lat[2:1] - 2'd1)
                                2'd0: byte_val = mem_rdata[31:24];
                                2'd1: byte_val = mem_rdata[23:16];
                                2'd2: byte_val = mem_rdata[15:8];
                                2'd3: byte_val = mem_rdata[7:0];
                            endcase
                            acc_pred <= {9'd0, byte_val[6:0]};
                            if (acc_next_curr_lat == (acc_end + {28'd0, acc_step_lat} - 32'd1)) begin
                                acc_curr          <= acc_start & 32'hBFFF_FFFF;
                                acc_reads_stopped <= 1'b1;
                                exc_acc_ovf_pend  <= 1'b1;
                            end else begin
                                acc_curr <= acc_next_curr_lat & 32'hBFFF_FFFF;
                            end
                            if (acc_return_to_ext) begin
                                if (!mem_rd_ext_slot) ext_d0_val <= acc_val_lat;
                                else                  ext_d1_val <= acc_val_lat;
                                if (!mem_rd_ext_slot && ext_need_r2) begin
                                    mem_rd_addr <= ext_r2_addr; mem_rd_ext_slot <= 1'b1;
                                    core_dram_addr <= ext_r2_addr[11:0]; core_drom_addr <= ext_r2_addr[10:0];
                                    state <= ST_EXT_R1_WAIT;
                                end else state <= ext_ls_wr_pend ? ST_EXT_LS_WR : ST_DECODE;
                            end else begin
                                state <= ST_FETCH_ADDR;
                            end
                        end
                    end

                    ST_ACC_WR_WAIT: begin
                        if (!acc_wr_phase) begin
                            if (mem_ready) begin
                                mem_req      <= 1'b1;
                                mem_we       <= 1'b1;
                                mem_addr     <= {1'b1, 1'b0, acc_curr[22:1], 2'b00};
                                mem_wdata    <= acc_curr[0] ? {mem_rdata[31:16], acc_val_lat}
                                                            : {acc_val_lat, mem_rdata[15:0]};
                                acc_wr_phase <= 1'b1;
                            end
                        end else begin
                            if (mem_ready) begin
                                mem_req      <= 1'b0;
                                mem_we       <= 1'b0;
                                acc_wr_phase <= 1'b0;
                                acc_curr     <= (acc_curr + 32'd1) & 32'hBFFF_FFFF;
                                if ((acc_curr & 32'h3FFF_FFFF) == acc_end)
                                    exc_raw_wr_pend <= 1'b1;
                                state <= acc_return_to_ext ? ST_DECODE : ST_FETCH_ADDR;
                            end
                        end
                    end

                    default: state <= ST_FETCH_ADDR;
                endcase

                // DSP-5b: Single Shared DMEM / HW MMIO Write Execution
                if (dmem_wr_en) begin
                    if (dmem_wr_addr[15:12] == 4'hF) begin
                        if (dmem_wr_addr >= 16'hFFA0 && dmem_wr_addr <= 16'hFFAF) begin
                            acc_coef[dmem_wr_addr[3:0]] <= dmem_wr_val;
                        end else begin
                            case (dmem_wr_addr)
                                16'hFFC9: reg_dscr  <= dmem_wr_val;
                                16'hFFCB: begin
                                    reg_dsbl       <= dmem_wr_val;
                                    dma_active     <= (dmem_wr_val != 16'd0);
                                    dma_dir_to_mem <= reg_dscr[0];
                                    dma_is_iram    <= reg_dscr[1];
                                    dma_words_rem  <= {1'b0, dmem_wr_val[15:1]};
                                    dma_dsp_ptr    <= reg_dspa[11:0];
                                    dma_mem_ptr    <= {reg_dsmah[8:0], reg_dsmal};
                                    dma_phase      <= 3'd0;
                                end
                                16'hFFCD: reg_dspa  <= dmem_wr_val;
                                16'hFFCE: reg_dsmah <= dmem_wr_val;
                                16'hFFCF: reg_dsmal <= dmem_wr_val;
                                16'hFFD1: acc_fmt   <= dmem_wr_val;
                                16'hFFD2: acc_unk   <= dmem_wr_val;
                                16'hFFD3: begin
                                    if (acc_curr[31]) begin
                                        mem_req           <= 1'b1;
                                        mem_we            <= 1'b0;
                                        mem_addr          <= {1'b1, 1'b0, acc_curr[22:1], 2'b00};
                                        acc_wr_phase      <= 1'b0;
                                        acc_return_to_ext <= dmem_wr_ret_ext;
                                        state             <= ST_ACC_WR_WAIT;
                                    end
                                end
                                16'hFFD4: acc_start[31:16] <= dmem_wr_val & 16'h3FFF;
                                16'hFFD5: acc_start[15:0]  <= dmem_wr_val;
                                16'hFFD6: acc_end[31:16]   <= dmem_wr_val & 16'h3FFF;
                                16'hFFD7: acc_end[15:0]    <= dmem_wr_val;
                                16'hFFD8: acc_curr[31:16]  <= dmem_wr_val & 16'hBFFF;
                                16'hFFD9: acc_curr[15:0]   <= dmem_wr_val;
                                16'hFFDA: acc_pred         <= dmem_wr_val & 16'h007F;
                                16'hFFDB: acc_yn1          <= $signed(dmem_wr_val);
                                16'hFFDC: begin
                                    acc_yn2           <= $signed(dmem_wr_val);
                                    acc_reads_stopped <= 1'b0;
                                end
                                16'hFFDE: acc_gain         <= $signed(dmem_wr_val);
                                16'hFFDF: acc_in           <= dmem_wr_val;
                                16'hFFEF: reg_amdm         <= dmem_wr_val;
                                16'hFFFB: if (dmem_wr_val[0]) dsp_irq_pulse <= 1'b1;
                                16'hFFFC: begin dsp_mbox_wr_hi <= 1'b1; dsp_mbox_hi <= dmem_wr_val; end
                                16'hFFFD: begin dsp_mbox_wr_lo <= 1'b1; dsp_mbox_lo <= dmem_wr_val; end
                                default: ;
                            endcase
                        end
                    end else if (dmem_wr_addr[15:12] == 4'h0) begin
                        core_dram_we    <= 1'b1;
                        core_dram_addr  <= dmem_wr_addr[11:0];
                        core_dram_wdata <= dmem_wr_val;
                    end
                end

                // DSP-1: Single Shared 32-Register Writeback Mux
                if (wb_en) begin
                    case (wb_reg)
                        5'd0, 5'd1, 5'd2, 5'd3:     ar[wb_reg[1:0]] <= wb_val;
                        5'd4, 5'd5, 5'd6, 5'd7:     ix[wb_reg[1:0]] <= wb_val;
                        5'd8, 5'd9, 5'd10, 5'd11:   wr[wb_reg[1:0]] <= wb_val;
                        5'd12, 5'd13, 5'd14, 5'd15: st_sp[wb_reg[1:0]] <= st_sp[wb_reg[1:0]] + 4'd1;
                        5'd16: ac[0][39:32] <= wb_val[7:0];
                        5'd17: ac[1][39:32] <= wb_val[7:0];
                        5'd18: cr           <= wb_val;
                        5'd19: sr           <= wb_val & 16'hFEFF;
                        5'd20: prod_l       <= wb_val;
                        5'd21: prod_m1      <= wb_val;
                        5'd22: prod_h       <= {8'd0, wb_val[7:0]};
                        5'd23: prod_m2      <= wb_val;
                        5'd24: ax_l[0]      <= wb_val;
                        5'd25: ax_l[1]      <= wb_val;
                        5'd26: ax_h[0]      <= wb_val;
                        5'd27: ax_h[1]      <= wb_val;
                        5'd28: ac[0][15:0]  <= wb_val;
                        5'd29: ac[1][15:0]  <= wb_val;
                        5'd30: if (wb_cond_ext && sr[SR_S40]) ac[0] <= {{8{wb_val[15]}}, wb_val, 16'd0};
                               else                           ac[0][31:16] <= wb_val;
                        5'd31: if (wb_cond_ext && sr[SR_S40]) ac[1] <= {{8{wb_val[15]}}, wb_val, 16'd0};
                               else                           ac[1][31:16] <= wb_val;
                    endcase
                end
            end
        end
    end

endmodule
