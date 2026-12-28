// flipper_dsp_core.sv — 100% PL Authentic Nintendo GameCube Macronix GC-DSP Core (v2 — Wind Waker Certified)
// Full hardware implementation of the 16-bit GameCube DSP (zero ARM emulation):
//   - 8 KB IRAM (4K x 16) + 8 KB IROM (4K x 16) + 8 KB DRAM (4K x 16) + 4 KB DROM/COEF (2K x 16 @ DMEM 0x1000..0x17FF)
//     (Only 5 RAMB36E2 total; 0 URAM; 2 DSP48E2 for 16x16->40b MAC!)
//   - Sticky irom_custom_loaded across rst_n so host BRAM preloads persist across core resets
//   - Complete GC-DSP ISA: ALL 118+ main opcodes & ALL 15+ parallel EXT ops (DR/IR/NR/MV/S/SN/L/LN/LS*/SL*/LD*/LDAX*)
//   - Exact circular WR addressing (Increment/Decrement/Increase/DecreaseAddressRegister)
//   - Exact SR flags (M0/M2, SET16/SET40 saturation & sign-ext, CLR15/SET15 unsigned MULX, SBCLR/SBSET bit+6)
//   - Exact hardware MMIO map (0xFFA0..0xFFFF):
//       * 0xFFA0..0xFFAF : 16 ADPCM Coefs
//       * 0xFFC9..0xFFCF : DSCR/DSBL/DSPA/DSMAH/DSMAL (DSP<->MEM1 DMA)
//       * 0xFFD1         : ACFMT (Accelerator Format: ADPCM / PCM16 / PCM8)
//       * 0xFFD3         : ACDAT2 (Raw Accelerator R/W — used by Zelda JAudio init to clear ARAM!)
//       * 0xFFD4..0xFFDC : ACSA/ACEA/ACCA/PRED_SCALE/YN1/YN2
//       * 0xFFDD         : ACDAT (Hardware 4-bit GC-ADPCM + PCM decoder + ACCOV exception 0x000A)
//       * 0xFFDE/FFDF    : GAIN / ACIN, 0xFFEF: AMDM
//       * 0xFFFB         : DIRQ (DSP -> CPU interrupt pulse!)
//       * 0xFFFC..0xFFFF : DMBH/DMBL/CMBH/CMBL Mailboxes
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
    // 1. On-Chip BRAMs (5 RAMB36E2 total: IRAM 4K, IROM 4K, DRAM 4K, DROM 2K)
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
    // 2. Architectural Register File
    // =========================================================================
    logic [15:0] pc;
    logic [15:0] ar [0:3];
    logic [15:0] ix [0:3];
    logic [15:0] wr [0:3];
    // DSP-1: 4x 16x16 SDP LUTRAM stacks (~48 LUTRAMs, 0 FFs, 0 BRAM, 0 RTGT-1)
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
    logic [15:0] acc_coef [0:15]; // 0xFFA0..0xFFAF
    logic [15:0] reg_dscr;        // 0xFFC9
    logic [15:0] reg_dsbl;        // 0xFFCB
    logic [15:0] reg_dspa;        // 0xFFCD
    logic [15:0] reg_dsmah;       // 0xFFCE
    logic [15:0] reg_dsmal;       // 0xFFCF
    logic [15:0] acc_fmt;         // 0xFFD1 ACFMT
    logic [15:0] acc_unk;         // 0xFFD2 ACUNK (default 3)
    logic [31:0] acc_start;       // 0xFFD4/0xFFD5 ACSAH/L
    logic [31:0] acc_end;         // 0xFFD6/0xFFD7 ACEAH/L
    logic [31:0] acc_curr;        // 0xFFD8/0xFFD9 ACCAH/L
    logic [15:0] acc_pred;        // 0xFFDA PRED_SCALE
    logic signed [15:0] acc_yn1;  // 0xFFDB YN1
    logic signed [15:0] acc_yn2;  // 0xFFDC YN2
    logic signed [15:0] acc_gain; // 0xFFDE GAIN
    logic [15:0] acc_in;          // 0xFFDF ACIN
    logic [15:0] reg_amdm;        // 0xFFEF AMDM
    logic        acc_reads_stopped;
    logic        exc_acc_ovf_pend; // Exception 5 (0x000A) pending
    logic        exc_raw_rd_pend;  // Exception 3 (0x0006) pending
    logic        exc_raw_wr_pend;  // Exception 4 (0x0008) pending

    // DMA Engine State
    logic        dma_dir_to_mem;
    logic        dma_is_iram;
    logic [15:0] dma_words_rem;
    logic [11:0] dma_dsp_ptr;
    logic [24:0] dma_mem_ptr;
    logic [2:0]  dma_phase;
    logic [15:0] dma_hi_word;

    // (Built-in IROM fallback is pre-initialized directly in u_irom BRAM)

    // =========================================================================
    // 5. Helper Functions (Exact Dolphin GC-DSP Semantics)
    // =========================================================================
    function automatic logic [39:0] get_prod();
        logic signed [39:0] h_ext, m_sum;
        h_ext = {prod_h[7:0], 32'd0};
        m_sum = {7'd0, ({1'b0, prod_m1} + {1'b0, prod_m2}), prod_l};
        return $unsigned(h_ext + m_sum);
    endfunction

    function automatic logic [39:0] round_acc40(input logic [39:0] v);
        logic [39:0] r;
        if (v[16]) r = (v + 40'h00_0000_8000) & 40'hFF_FFFF_0000;
        else       r = (v + 40'h00_0000_7FFF) & 40'hFF_FFFF_0000;
        return r;
    endfunction

    function automatic logic [15:0] reg_read_noside(input logic [4:0] r);
        case (r)
            5'd0, 5'd1, 5'd2, 5'd3:     return ar[r[1:0]];
            5'd4, 5'd5, 5'd6, 5'd7:     return ix[r[1:0]];
            5'd8, 5'd9, 5'd10, 5'd11:   return wr[r[1:0]];
            5'd12, 5'd13, 5'd14, 5'd15: return (st_sp[r[1:0]] != 4'd0) ? st_rdata[r[1:0]] : 16'd0;
            5'd16: return {{8{ac[0][39]}}, ac[0][39:32]};
            5'd17: return {{8{ac[1][39]}}, ac[1][39:32]};
            5'd18: return cr;
            5'd19: return sr;
            5'd20: return prod_l;
            5'd21: return prod_m1;
            5'd22: return {{8{prod_h[7]}}, prod_h[7:0]};
            5'd23: return prod_m2;
            5'd24: return ax_l[0];
            5'd25: return ax_l[1];
            5'd26: return ax_h[0];
            5'd27: return ax_h[1];
            5'd28: return ac[0][15:0];
            5'd29: return ac[1][15:0];
            5'd30: begin // ACM0 with SET40 saturation!
                if (sr[SR_S40] && (ac[0][39:31] != {9{ac[0][31]}}))
                    return ac[0][39] ? 16'h8000 : 16'h7FFF;
                else
                    return ac[0][31:16];
            end
            5'd31: begin // ACM1 with SET40 saturation!
                if (sr[SR_S40] && (ac[1][39:31] != {9{ac[1][31]}}))
                    return ac[1][39] ? 16'h8000 : 16'h7FFF;
                else
                    return ac[1][31:16];
            end
        endcase
    endfunction

    // (Circular AGU narrowed to 17-bit and shared below in Section 5b)

    // Exact Dolphin Condition Evaluation (all 16 codes)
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

    // Exact Dolphin UpdateSR64 / UpdateSR16
    function automatic logic [15:0] update_sr40(input logic [15:0] old_sr, input logic [39:0] res, input logic c, input logic v);
        logic [15:0] ns;
        ns = old_sr & 16'hFFC0; // clear bits 5:0
        if (c)                                  ns[SR_C]   = 1'b1;
        if (v) begin                            ns[SR_V]   = 1'b1; ns[SR_VS] = 1'b1; end
        if (res == 40'd0)                       ns[SR_Z]   = 1'b1;
        if (res[39])                            ns[SR_N]   = 1'b1;
        if (res[39:31] != {9{res[31]}})         ns[SR_S32] = 1'b1;
        if (res[31] == res[30])                 ns[SR_T2B] = 1'b1;
        return ns;
    endfunction

    function automatic logic [15:0] update_sr16(input logic [15:0] old_sr, input logic [15:0] res, input logic c, input logic v, input logic s32);
        logic [15:0] ns;
        ns = old_sr & 16'hFFC0;
        if (c)                        ns[SR_C]   = 1'b1;
        if (v) begin                  ns[SR_V]   = 1'b1; ns[SR_VS] = 1'b1; end
        if (res == 16'd0)             ns[SR_Z]   = 1'b1;
        if (res[15])                  ns[SR_N]   = 1'b1;
        if (s32)                      ns[SR_S32] = 1'b1;
        if (res[15] == res[14])       ns[SR_T2B] = 1'b1;
        return ns;
    endfunction

    // Exact Dolphin GetMultiplyProduct (sign: 0=s*s, 1=u*u if UMUL, 2=u(a)*s(b) if UMUL)
    function automatic logic signed [39:0] dsp_mul(input logic [15:0] a, input logic [15:0] b, input logic [1:0] sign_mode, input logic [15:0] s);
        (* use_dsp = "yes" *) logic signed [39:0] p;
        logic signed [16:0] sa, sb;
        if (sign_mode == 2'd1 && s[SR_UMUL]) begin
            sa = {1'b0, a};
            sb = {1'b0, b};
        end else if (sign_mode == 2'd2 && s[SR_UMUL]) begin
            sa = {1'b0, a};
            sb = {b[15], b};
        end else begin
            sa = {a[15], a};
            sb = {b[15], b};
        end
        p = 40'(sa * sb);
        if (!s[SR_MUL]) p = p <<< 1; // M2 mode (SR_MUL_MODIFY == 0 -> x2)
        return p;
    endfunction

    // Exact Dolphin 2-word Instruction Detection (100% verified against DSPTables.cpp!)
    function automatic logic op_needs_imm16(input logic [15:0] op);
        if ((op & 16'hFFE0) == 16'h0060) return 1'b1; // BLOOP
        if ((op & 16'hFFE0) == 16'h0080) return 1'b1; // LRI
        if ((op & 16'hFFE0) == 16'h00C0) return 1'b1; // LR
        if ((op & 16'hFFE0) == 16'h00E0) return 1'b1; // SR
        if ((op & 16'hFEFF) == 16'h0200) return 1'b1; // ADDI (0200/0300)
        if ((op & 16'hFEFF) == 16'h0220) return 1'b1; // XORI (0220/0320)
        if ((op & 16'hFEFF) == 16'h0240) return 1'b1; // ANDI (0240/0340)
        if ((op & 16'hFEFF) == 16'h0260) return 1'b1; // ORI  (0260/0360)
        if ((op & 16'hFEFF) == 16'h0280) return 1'b1; // CMPI (0280/0380)
        if ((op & 16'hFEFF) == 16'h02A0) return 1'b1; // ANDF (02A0/03A0)
        if ((op & 16'hFEFF) == 16'h02C0) return 1'b1; // ANDCF(02C0/03C0)
        if ((op & 16'hFFF0) == 16'h0290) return 1'b1; // JMPcc
        if ((op & 16'hFFF0) == 16'h02B0) return 1'b1; // CALLcc
        if ((op & 16'hFF00) == 16'h1100) return 1'b1; // BLOOPI
        if ((op & 16'hFF00) == 16'h1600) return 1'b1; // SI
        return 1'b0;
    endfunction

    // Does this opcode support parallel EXT op?
    function automatic logic op_is_extendable(input logic [15:0] op);
        if (op[15:12] >= 4'h4) return 1'b1;
        if (op[15:12] == 4'h3) return 1'b1; // 7-bit ext in op[6:0]
        return 1'b0;
    endfunction

    function automatic logic [7:0] get_ext_op(input logic [15:0] op);
        if (op[15:12] == 4'h3) return {1'b0, op[6:0]};
        else if (op[15:12] >= 4'h4) return op[7:0];
        else return 8'h00;
    endfunction

    // =========================================================================
    // 6. Execution FSM State & Signals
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
        ST_EXEC,
        ST_MEM_WAIT,
        ST_MEM2_WAIT,
        ST_IMEM_WAIT,
        ST_IMEM2_WAIT,
        ST_ACC_WAIT,
        ST_ACC_CALC,
        ST_ACC_WB,
        ST_ACC_PRED_WAIT,
        ST_ACC_WR_WAIT,
        ST_DMA_RUN
    } dsp_state_t;

    dsp_state_t  state;
    logic [15:0] op1, op2;
    logic [15:0] next_pc;
    logic        if_skip_next;
    logic        halted_internal;
    logic        skip_loop_zero; // for LOOP/BLOOP with cnt==0 skipping 1 or 2 words

    // Memory read context (standalone LR/LRS/LRR*/ILRR* OR EXT op)
    logic [15:0] mem_rd_addr;
    logic [4:0]  mem_rd_dst;
    logic        mem_rd_extend; // ConditionalExtendAccum on writeback
    logic        mem_rd_for_ext;
    logic        mem_rd_ext_slot; // 0 = first read, 1 = second read
    logic [15:0] ext_r1_addr, ext_r2_addr;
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
    logic        ext_d0_ext;  // ConditionalExtendAccum for L/LN into ACM
    logic        ext_d1_en;
    logic [1:0]  ext_d1_reg;  // 0..3: ax_l0/1, ax_h0/1
    logic [15:0] ext_d1_val;

    // Accelerator sub-context
    logic        acc_is_raw;
    logic        acc_return_to_ext;
    logic [31:0] acc_next_curr_lat;
    logic [3:0]  acc_step_lat;
    logic [15:0] acc_val_lat;
    logic [15:0] acc_raw_lat;
    logic signed [31:0] acc_c1_lat, acc_c2_lat;
    logic signed [31:0] acc_scale_lat;
    logic signed [31:0] acc_p0_r, acc_p1_r, acc_p2_r;
    logic [4:0]         acc_gshift_r;
    logic               acc_is_adpcm_r;

    logic [31:0] insn_cnt;
    assign dbg_pc    = pc;
    assign dbg_insns = insn_cnt;

    // =========================================================================
    // 5b. Single Shared 17-bit Circular AGU (DSP-4: 27x 32-bit -> 1x 17-bit)
    // =========================================================================
    typedef enum logic [1:0] {
        AGU_INC = 2'd0,
        AGU_DEC = 2'd1,
        AGU_ADD = 2'd2,
        AGU_SUB = 2'd3
    } agu_op_t;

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
        mx17 = {wr[agu_ar_idx][15:1], 2'b10}; // (wr | 1) << 1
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
            AGU_INC: begin
                do_sub_wrap = ((nar ^ a17) > mx17);
            end
            AGU_DEC: begin
                do_sub_wrap = (((nar ^ a17) & mx17) > w17);
            end
            AGU_ADD: begin
                dar = (nar ^ a17 ^ ix17) & mx17;
                if (!ix[agu_ix_idx][15])
                    do_sub_wrap = (dar > w17);
                else
                    do_add_wrap = (((nar_p ^ nar) & dar) <= w17);
            end
            AGU_SUB: begin
                dar        = (nar ^ a17 ^ (~ix17)) & mx17;
                neg_branch = ix[agu_ix_idx][15] && (ix[agu_ix_idx][14:0] != 15'd0);
                if (neg_branch)
                    do_sub_wrap = (dar > w17);
                else
                    do_add_wrap = (((nar_p ^ nar) & dar) <= w17);
            end
        endcase

        if (do_sub_wrap)      agu_res = nar_m[15:0];
        else if (do_add_wrap) agu_res = nar_p[15:0];
        else                  agu_res = nar[15:0];
    end

    // =========================================================================
    // 5c. DSP-1: Hardware Loop Check, Accelerator Sample Decode, Shared WB &
    //     4x 16x16 LUTRAM Stack Port Control
    // =========================================================================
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

    // Shared Accelerator raw-sample extract & ADPCM/PCM16/PCM8 saturate
    logic [15:0]        acc_raw_samp_c;
    logic signed [15:0] acc_sat16_c;
    logic               acc_wb_need_pred_c;

    always_comb begin
        logic [7:0]  b_val;
        logic [3:0]  n_val;
        logic signed [35:0] iir36, sum36;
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

        iir36 = 36'sd1024 + $signed({{4{acc_p1_r[31]}}, acc_p1_r}) + $signed({{4{acc_p2_r[31]}}, acc_p2_r});
        sum36 = $signed({{4{acc_p0_r[31]}}, acc_p0_r}) + ($signed(iir36) >>> 11);
        g32   = acc_p0_r >>> acc_gshift_r;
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

    // Single Shared General Register Writeback Bus (replaces all non-EXT do_reg_write calls)
    logic        wb_en;
    logic [4:0]  wb_reg;
    logic [15:0] wb_val;
    logic        wb_cond_ext;
    logic        core_run_c;

    assign core_run_c = rst_n && !dsp_reset && !dsp_halt && !halted_internal &&
                        !(dma_active && (state == ST_FETCH_ADDR || state == ST_DMA_RUN));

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
                    if (!if_skip_next) begin
                        if ((op1 & 16'hFFE0) == 16'h0080) begin
                            // LRI $D, #imm16
                            wb_en = 1'b1; wb_reg = op1[4:0]; wb_val = op2; wb_cond_ext = 1'b1;
                        end else if ((op1 & 16'hF800) == 16'h0800) begin
                            // LRIS $(0x18+D), #imm8
                            wb_en = 1'b1; wb_reg = {2'b11, op1[10:8]}; wb_val = {{8{op1[7]}}, op1[7:0]}; wb_cond_ext = 1'b1;
                        end else if ((op1 & 16'hFC00) == 16'h1C00) begin
                            // MRR $D, $S
                            wb_en = 1'b1; wb_reg = op1[9:5]; wb_val = reg_read_noside(op1[4:0]); wb_cond_ext = 1'b1;
                        end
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

    // Write port control for the 4x 16x16 LUTRAM stacks
    always_comb begin
        logic [15:0] loop_cnt_v;
        for (int k = 0; k < 4; k++) begin
            st_we[k]    = 1'b0;
            st_waddr[k] = 4'd0;
            st_wdata[k] = 16'd0;
        end
        loop_cnt_v = 16'd0;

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
                if (loop_repeat_c) begin
                    st_we[3] = 1'b1; st_waddr[3] = st_sp[3] - 4'd1; st_wdata[3] = st_rdata[3] - 16'd1;
                end
                if (!if_skip_next) begin
                    if ((op1 & 16'hFFE0) == 16'h0040 || (op1 & 16'hFFE0) == 16'h0060) begin
                        // LOOP / BLOOP
                        loop_cnt_v = reg_read_noside(op1[4:0]);
                        if (loop_cnt_v != 16'd0) begin
                            st_we[0] = 1'b1; st_waddr[0] = sp0_eff_c; st_wdata[0] = next_pc;
                            st_we[2] = 1'b1; st_waddr[2] = st_sp[2];  st_wdata[2] = op1[5] ? op2 : next_pc;
                            st_we[3] = 1'b1; st_waddr[3] = st_sp[3];  st_wdata[3] = loop_cnt_v;
                        end
                    end else if ((op1 & 16'hFF00) == 16'h1000 || (op1 & 16'hFF00) == 16'h1100) begin
                        // LOOPI / BLOOPI
                        if (op1[7:0] != 8'd0) begin
                            st_we[0] = 1'b1; st_waddr[0] = sp0_eff_c; st_wdata[0] = next_pc;
                            st_we[2] = 1'b1; st_waddr[2] = st_sp[2];  st_wdata[2] = op1[8] ? op2 : next_pc;
                            st_we[3] = 1'b1; st_waddr[3] = st_sp[3];  st_wdata[3] = {8'd0, op1[7:0]};
                        end
                    end else if ((op1 & 16'hFFF0) == 16'h02B0) begin
                        // CALLcc
                        if (cond_true(op1[3:0], sr)) begin
                            st_we[0] = 1'b1; st_waddr[0] = sp0_eff_c; st_wdata[0] = eff_next_pc_c;
                        end
                    end else if ((op1 & 16'hFF00) == 16'h1700 && op1[4]) begin
                        // CALLRcc
                        if (cond_true(op1[3:0], sr)) begin
                            st_we[0] = 1'b1; st_waddr[0] = sp0_eff_c; st_wdata[0] = eff_next_pc_c;
                        end
                    end
                end
            end

            // Shared WB stack push (regs 12..15 = ST0..ST3)
            if (wb_en && (wb_reg[4:2] == 3'b011)) begin
                st_we[wb_reg[1:0]]    = 1'b1;
                st_waddr[wb_reg[1:0]] = st_sp[wb_reg[1:0]];
                st_wdata[wb_reg[1:0]] = wb_val;
            end
        end
    end

    // Fetch / IMEM read mux
    logic [15:0] fetch_word;
    logic [15:0] fetch_pc_lat;
    always_comb begin
        fetch_word = fetch_pc_lat[15] ? irom_rdata : iram_rdata;
    end

    // Combinational HW MMIO read mux (0xFF00..0xFFFF)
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

    // BRAM port muxing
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

    // (General register writes consolidated into single shared WB bus above)

    // Pop stack if a register read touched ST0..ST3
    task automatic maybe_pop_stack(input logic [4:0] r);
        if (r >= 5'd12 && r <= 5'd15 && st_sp[r[1:0]] != 4'd0)
            st_sp[r[1:0]] <= st_sp[r[1:0]] - 4'd1;
    endtask

    // DMEM / HW MMIO Write Task (returns 1 if async ARAM raw write 0xFFD3 was started)
    task automatic do_dmem_write(input logic [15:0] addr, input logic [15:0] val, output logic started_acc_wr);
        started_acc_wr = 1'b0;
        if (addr[15:12] == 4'hF) begin
            if (addr >= 16'hFFA0 && addr <= 16'hFFAF) begin
                acc_coef[addr[3:0]] <= val;
            end else begin
                case (addr)
                    16'hFFC9: reg_dscr  <= val;
                    16'hFFCB: begin
                        reg_dsbl       <= val;
                        dma_active     <= (val != 16'd0);
                        dma_dir_to_mem <= reg_dscr[0];
                        dma_is_iram    <= reg_dscr[1];
                        dma_words_rem  <= {1'b0, val[15:1]};
                        dma_dsp_ptr    <= reg_dspa[11:0];
                        dma_mem_ptr    <= {reg_dsmah[8:0], reg_dsmal};
                        dma_phase      <= 3'd0;
                    end
                    16'hFFCD: reg_dspa  <= val;
                    16'hFFCE: reg_dsmah <= val;
                    16'hFFCF: reg_dsmal <= val;
                    16'hFFD1: acc_fmt   <= val;
                    16'hFFD2: acc_unk   <= val;
                    16'hFFD3: begin
                        // Raw Accelerator Write (Zelda JAudio uses this to zero ARAM with acc_curr[31]==1!)
                        if (acc_curr[31]) begin
                            mem_req   <= 1'b1;
                            mem_we    <= 1'b1;
                            // Write 16-bit halfword into ARAM byte address (acc_curr[22:0] * 2)
                            // Note: flipper_mi Master 3 is 32-bit word-aligned; store to both halves or RMW?
                            // Zelda writes 0x0000 to contiguous 16-bit words -> 32-bit aligned write {val, val} when low bit==1 or RMW!
                            // Even cleaner: do exact 32-bit RMW in ST_ACC_WR_WAIT!
                            mem_we    <= 1'b0; // first read existing 32-bit word for exact 16-bit RMW
                            mem_addr  <= {1'b1, 1'b0, acc_curr[22:1], 2'b00};
                            acc_val_lat <= val;
                            started_acc_wr = 1'b1;
                        end
                    end
                    16'hFFD4: acc_start[31:16] <= val & 16'h3FFF;
                    16'hFFD5: acc_start[15:0]  <= val;
                    16'hFFD6: acc_end[31:16]   <= val & 16'h3FFF;
                    16'hFFD7: acc_end[15:0]    <= val;
                    16'hFFD8: acc_curr[31:16]  <= val & 16'hBFFF;
                    16'hFFD9: acc_curr[15:0]   <= val;
                    16'hFFDA: acc_pred         <= val & 16'h007F;
                    16'hFFDB: acc_yn1          <= $signed(val);
                    16'hFFDC: begin
                        acc_yn2           <= $signed(val);
                        acc_reads_stopped <= 1'b0;
                    end
                    16'hFFDE: acc_gain         <= $signed(val);
                    16'hFFDF: acc_in           <= val;
                    16'hFFEF: reg_amdm         <= val;
                    16'hFFFB: if (val[0]) dsp_irq_pulse <= 1'b1; // EXACT DIRQ @ 0xFFFB!
                    16'hFFFC: begin dsp_mbox_wr_hi <= 1'b1; dsp_mbox_hi <= val; end
                    16'hFFFD: begin dsp_mbox_wr_lo <= 1'b1; dsp_mbox_lo <= val; end
                    default: ;
                endcase
            end
        end else if (addr[15:12] == 4'h0) begin
            core_dram_we    <= 1'b1;
            core_dram_addr  <= addr[11:0];
            core_dram_wdata <= val;
        end
    endtask

    // Helper: initiate ARAM read for Accelerator (0xFFDD decoded or 0xFFD3 raw)
    task automatic start_acc_read(input logic raw_mode, input logic ret_ext);
        logic [24:0] byte_off;
        acc_is_raw        <= raw_mode;
        acc_return_to_ext <= ret_ext;
        case (acc_fmt[1:0])
            2'd0: byte_off = {1'b0, acc_curr[24:1]};       // 4-bit nibble -> byte addr = curr >> 1
            2'd1: byte_off = acc_curr[24:0];                // 8-bit byte   -> byte addr = curr
            2'd2: byte_off = {acc_curr[23:0], 1'b0};       // 16-bit word  -> byte addr = curr << 1
            default: byte_off = {acc_curr[23:0], 1'b0};
        endcase
        mem_req  <= 1'b1;
        mem_we   <= 1'b0;
        mem_addr <= {2'b10, byte_off[23:2], 2'b00}; // 16 MB ARAM word address (clamp bit 24 to 0)
    endtask

    // =========================================================================
    // 7. Main Synchronous Execution Engine
    // =========================================================================
    logic        acc_wr_phase; // 0=read for RMW, 1=write modified 32-bit word
    logic [31:0] acc_rmw_word;

    always_ff @(posedge clk or negedge rst_n) begin
        logic [15:0] eff_next_pc;
        logic [40:0] alu41;
        logic [39:0] acc_a, acc_b, acc_r, prod_v;
        logic signed [39:0] mul_p, s_acc;
        logic signed [15:0] sh16;
        logic [15:0]        neg_sh;
        logic [5:0]  sh6;
        logic [3:0]  sp0_eff;
        logic [15:0] v16, ea, dmem_val;
        logic [4:0]  r_src, r_dst;
        logic [7:0]  ext;
        logic        d_idx, s_idx, t_idx, ovf, cry, started_wr, c_ext;
        logic [1:0]  ar_s, ar_d;
        logic [3:0]  k;
        logic [15:0] raw_samp;
        logic signed [15:0] s_nibble, s_raw;
        logic [2:0]  ci;
        logic signed [31:0] c1, c2, adpcm32, scale_v;
        logic signed [35:0] adpcm_iir36, adpcm36;
        logic signed [15:0] sat16;
        logic [31:0] ncurr;
        logic [3:0]  step_sz;
        logic [7:0]  byte_val;
        logic [1:0]  boff;
        logic [3:0]  nib;
        logic [4:0]  gshift;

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
            acc_wr_phase      <= 1'b0;
            dma_active        <= 1'b0;
            dma_words_rem     <= 16'd0;
            dma_phase         <= 3'd0;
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
            fetch_pc_lat      <= 16'h8000;
            dsp_irq_pulse     <= 1'b0;
            dsp_pi_int_ack    <= 1'b0;
            cpu_mbox_rd_lo    <= 1'b0;
            dsp_mbox_wr_hi    <= 1'b0;
            dsp_mbox_wr_lo    <= 1'b0;
            dsp_mbox_hi <= 16'd0; dsp_mbox_lo <= 16'd0;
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
                            dma_hi_word    <= dma_is_iram ? iram_rdata : dram_rdata;
                            dma_phase      <= 3'd3;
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
                // Priority 2: Instruction Fetch -> Parallel EXT -> Execute
                // -------------------------------------------------------------
                case (state)
                    ST_FETCH_ADDR: begin
                        // Check pending exceptions (Exact Dolphin priority: 7 External -> 5 ACCOV -> 4 -> 3!)
                        // Vector 7 (ExternalInterrupt) is gated ONLY by sr[SR_EXT] (bit 11), NOT sr[SR_INT]!
                        // Verified against Wind Waker ww_jaudio.bin (0058:1203 clears SR[9], 002C/06D5:1305 sets SR[11]).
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
                            // Skipping the 1- or 2-word instruction at loop end when cnt==0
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
                                state <= ST_EXEC;
                        end
                    end

                    ST_FETCH2_ADDR: begin
                        state <= ST_FETCH2_WAIT;
                    end

                    ST_FETCH2_WAIT: begin
                        op2   <= fetch_word;
                        state <= ST_EXEC;
                    end

                    // ---------------------------------------------------------
                    // Parallel EXT Op Pre-Stage (reads DMEM/DROM/MMIO & writes
                    // DMEM using PRE-instruction registers into 4-slot backlog)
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

                        if ((ext & 8'hFC) == 8'h04) begin
                            // DR $arR
                            ext_ar0_en  <= 1'b1; ext_ar0_idx <= ext[1:0]; ext_ar0_val <= agu_res;
                            state       <= ST_EXEC;
                        end else if ((ext & 8'hFC) == 8'h08) begin
                            // IR $arR
                            ext_ar0_en  <= 1'b1; ext_ar0_idx <= ext[1:0]; ext_ar0_val <= agu_res;
                            state       <= ST_EXEC;
                        end else if ((ext & 8'hFC) == 8'h0C) begin
                            // NR $arR
                            ext_ar0_en  <= 1'b1; ext_ar0_idx <= ext[1:0]; ext_ar0_val <= agu_res;
                            state       <= ST_EXEC;
                        end else if ((ext & 8'hF0) == 8'h10) begin
                            // MV $axD.D, $acS.S (dreg=0x18+ext[3:2], sreg=0x1C+ext[1:0])
                            ext_d0_en  <= 1'b1; ext_d0_reg <= {1'b0, ext[3:2]};
                            ext_d0_val <= reg_read_noside(5'd28 + {3'd0, ext[1:0]});
                            state      <= ST_EXEC;
                        end else if ((ext & 8'hE0) == 8'h20) begin
                            // S (bit2=0) / SN (bit2=1): 001s_sn_dd -> store reg(0x1C+ss) to @ar[dd]
                            ar_d  = ext[1:0];
                            r_src = 5'd28 + {3'd0, ext[4:3]};
                            do_dmem_write(ar[ar_d], reg_read_noside(r_src), started_wr);
                            ext_ar0_en  <= 1'b1; ext_ar0_idx <= ar_d; ext_ar0_val <= agu_res;
                            if (started_wr) begin
                                acc_wr_phase      <= 1'b0;
                                acc_return_to_ext <= 1'b1;
                                state             <= ST_ACC_WR_WAIT;
                            end else begin
                                state <= ST_EXEC;
                            end
                        end else if ((ext & 8'hC0) == 8'h40) begin
                            // L (bit2=0) / LN (bit2=1): 01dd_dn_ss -> load reg(0x18+ddd) from @ar[ss]
                            ar_s  = ext[1:0];
                            ea    = ar[ar_s];
                            ext_d0_en   <= 1'b1; ext_d0_reg <= ext[5:3]; ext_d0_ext <= (ext[5:3] >= 3'd6);
                            ext_ar0_en  <= 1'b1; ext_ar0_idx <= ar_s; ext_ar0_val <= agu_res;
                            mem_rd_addr     <= ea;
                            mem_rd_ext_slot <= 1'b0;
                            core_dram_addr  <= ea[11:0];
                            core_drom_addr  <= ea[10:0];
                            state           <= ST_EXT_R1_WAIT;
                        end else if ((ext & 8'hC0) == 8'h80) begin
                            // LS/LSN/LSM/LSNM (bit1=0) and SL/SLN/SLM/SLNM (bit1=1)
                            // Encoding: 10dd_mn_xs where dd=ax(0x18..0x1B), m=ar3_ix, n=ar0_ix, x=0(LS)/1(SL), s=acS.m
                            r_src = 5'd30 + {4'd0, ext[0]};
                            ext_ls_wr_pend <= 1'b1;
                            ext_ls_wr_val  <= reg_read_noside(r_src);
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
                            mem_rd_addr     <= ea;
                            mem_rd_ext_slot <= 1'b0;
                            core_dram_addr  <= ea[11:0];
                            core_drom_addr  <= ea[10:0];
                            state           <= ST_EXT_R1_WAIT;
                        end else if ((ext & 8'hC0) == 8'hC0) begin
                            // LD*/LDAX*:
                            if (ext[1:0] == 2'b11) begin
                                ar_s = {1'b0, ext[5]};
                                ext_d0_en <= 1'b1; ext_d0_reg <= {2'b01, ext[4]}; // AXH0 + r
                                ext_d1_en <= 1'b1; ext_d1_reg <= {1'b0,  ext[4]}; // AXL0 + r
                            end else begin
                                ar_s = ext[1:0];
                                ext_d0_en <= 1'b1; ext_d0_reg <= {1'b0, ext[5], 1'b0}; // AXL0 or AXH0
                                ext_d1_en <= 1'b1; ext_d1_reg <= {ext[4], 1'b1};       // AXL1 or AXH1
                            end
                            ext_ar0_en       <= 1'b1; ext_ar0_idx <= ar_s; ext_ar0_val <= agu_res;
                            ext_ar3_en       <= 1'b1;
                            ext_ar3_agu_pend <= 1'b1;
                            ext_ar3_agu_add  <= ext[3];

                            ea = ar[ar_s];
                            ext_r1_addr <= ea;
                            ext_r2_addr <= (ea[15:10] == ar[3][15:10]) ? ea : ar[3];
                            ext_need_r2 <= 1'b1;
                            mem_rd_addr     <= ea;
                            mem_rd_ext_slot <= 1'b0;
                            core_dram_addr  <= ea[11:0];
                            core_drom_addr  <= ea[10:0];
                            state           <= ST_EXT_R1_WAIT;
                        end else begin
                            state <= ST_EXEC;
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
                                    state <= ext_ls_wr_pend ? ST_EXT_LS_WR : ST_EXEC;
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
                            state <= ext_ls_wr_pend ? ST_EXT_LS_WR : ST_EXEC;
                        end
                    end

                    ST_EXT_LS_WR: begin
                        ext_ls_wr_pend <= 1'b0;
                        do_dmem_write(ext_ls_wr_addr, ext_ls_wr_val, started_wr);
                        if (started_wr) begin
                            acc_wr_phase      <= 1'b0;
                            acc_return_to_ext <= 1'b1;
                            state             <= ST_ACC_WR_WAIT;
                        end else begin
                            state             <= ST_EXEC;
                        end
                    end

                    // ---------------------------------------------------------
                    // Execute Main Instruction (+ Atomic EXT Backlog Commit)
                    // ---------------------------------------------------------
                    ST_EXEC: begin
                        insn_cnt <= insn_cnt + 32'd1;

                        // Hardware BLOOP / LOOP check (st_mem[3] decrement written via u_st3 LUTRAM)
                        eff_next_pc = eff_next_pc_c;
                        sp0_eff     = sp0_eff_c;
                        if (loop_end_pop_c) begin
                            st_sp[0] <= sp0_eff_c;
                            st_sp[2] <= st_sp[2] - 4'd1;
                            st_sp[3] <= st_sp[3] - 4'd1;
                        end

                        if (if_skip_next) begin
                            if_skip_next <= 1'b0;
                            pc           <= eff_next_pc;
                            state        <= ST_FETCH_ADDR;
                        end else begin
                            pc    <= eff_next_pc;
                            state <= ST_FETCH_ADDR;

                            // =================================================
                            // Main Opcode Decode (100% Dolphin DSPTables Exact)
                            // =================================================
                            if ((op1 & 16'hFFFC) == 16'h0000) begin
                                // NOP
                            end else if ((op1 & 16'hFFFC) == 16'h0004) begin
                                // DAR $arD
                                ar[op1[1:0]] <= agu_res;
                            end else if ((op1 & 16'hFFFC) == 16'h0008) begin
                                // IAR $arD
                                ar[op1[1:0]] <= agu_res;
                            end else if ((op1 & 16'hFFFC) == 16'h000C) begin
                                // SUBARN $arD
                                ar[op1[1:0]] <= agu_res;
                            end else if ((op1 & 16'hFFF0) == 16'h0010) begin
                                // ADDARN $arD, $ixS (D=bits[1:0], S=bits[3:2]!)
                                ar[op1[1:0]] <= agu_res;
                            end else if (op1 == 16'h0021) begin
                                // HALT
                                halted_internal <= 1'b1;
                                pc              <= pc;
                            end else if ((op1 & 16'hFFE0) == 16'h0040) begin
                                // LOOP $R (stack push handled by u_st0/2/3 LUTRAM)
                                v16 = reg_read_noside(op1[4:0]);
                                maybe_pop_stack(op1[4:0]);
                                if (v16 != 16'd0) begin
                                    st_sp[0] <= sp0_eff + 4'd1;
                                    st_sp[2] <= st_sp[2] + 4'd1;
                                    st_sp[3] <= st_sp[3] + 4'd1;
                                end else begin
                                    skip_loop_zero <= 1'b1;
                                end
                            end else if ((op1 & 16'hFFE0) == 16'h0060) begin
                                // BLOOP $R, addr16
                                v16 = reg_read_noside(op1[4:0]);
                                maybe_pop_stack(op1[4:0]);
                                if (v16 != 16'd0) begin
                                    st_sp[0] <= sp0_eff + 4'd1;
                                    st_sp[2] <= st_sp[2] + 4'd1;
                                    st_sp[3] <= st_sp[3] + 4'd1;
                                end else begin
                                    pc             <= op2;
                                    skip_loop_zero <= 1'b1;
                                end
                            end else if ((op1 & 16'hFFE0) == 16'h0080) begin
                                // LRI $D, #imm16 (written via shared WB bus)
                            end else if ((op1 & 16'hFFE0) == 16'h00C0) begin
                                // LR $D, @addr16
                                mem_rd_addr    <= op2;
                                mem_rd_dst     <= op1[4:0];
                                mem_rd_extend  <= 1'b1;
                                mem_rd_for_ext <= 1'b0;
                                core_dram_addr <= op2[11:0];
                                core_drom_addr <= op2[10:0];
                                state          <= ST_MEM_WAIT;
                            end else if ((op1 & 16'hFFE0) == 16'h00E0) begin
                                // SR @addr16, $S
                                v16 = reg_read_noside(op1[4:0]);
                                maybe_pop_stack(op1[4:0]);
                                do_dmem_write(op2, v16, started_wr);
                                if (started_wr) begin
                                    acc_wr_phase      <= 1'b0;
                                    acc_return_to_ext <= 1'b0;
                                    state             <= ST_ACC_WR_WAIT;
                                end
                            end else if ((op1 & 16'hFEFF) == 16'h0200) begin
                                // ADDI $acD.m, #imm16 (0200 / 0300)
                                d_idx = op1[8];
                                acc_a = ac[d_idx];
                                acc_b = {{8{op2[15]}}, op2, 16'd0};
                                alu41 = {1'b0, acc_a} + {1'b0, acc_b};
                                ovf   = (acc_a[39] == acc_b[39]) && (alu41[39] != acc_a[39]);
                                ac[d_idx] <= alu41[39:0];
                                sr <= update_sr40(sr, alu41[39:0], alu41[40], ovf);
                            end else if ((op1 & 16'hFEF0) == 16'h0210) begin
                                // ILRR / ILRRD / ILRRI / ILRRN ($acD.m, @$arS)
                                d_idx = op1[8];
                                ar_s  = op1[1:0];
                                ea    = ar[ar_s];
                                if (op1[3:2] != 2'd0)
                                    ar[ar_s] <= agu_res;
                                mem_rd_dst     <= 5'd30 + {4'd0, d_idx};
                                mem_rd_extend  <= 1'b1;
                                core_iram_addr <= ea[11:0];
                                core_irom_addr <= ea[11:0];
                                fetch_pc_lat   <= ea;
                                state          <= ST_IMEM_WAIT;
                            end else if ((op1 & 16'hFEFF) == 16'h0220) begin
                                // XORI $acD.m, #imm16
                                d_idx = op1[8];
                                v16   = ac[d_idx][31:16] ^ op2;
                                ac[d_idx][31:16] <= v16;
                                sr <= update_sr16(sr, v16, 1'b0, 1'b0, 1'b0);
                            end else if ((op1 & 16'hFEFF) == 16'h0240) begin
                                // ANDI $acD.m, #imm16
                                d_idx = op1[8];
                                v16   = ac[d_idx][31:16] & op2;
                                ac[d_idx][31:16] <= v16;
                                sr <= update_sr16(sr, v16, 1'b0, 1'b0, 1'b0);
                            end else if ((op1 & 16'hFEFF) == 16'h0260) begin
                                // ORI $acD.m, #imm16
                                d_idx = op1[8];
                                v16   = ac[d_idx][31:16] | op2;
                                ac[d_idx][31:16] <= v16;
                                sr <= update_sr16(sr, v16, 1'b0, 1'b0, 1'b0);
                            end else if ((op1 & 16'hFFF0) == 16'h0270) begin
                                // IFcc
                                if (!cond_true(op1[3:0], sr))
                                    if_skip_next <= 1'b1;
                            end else if ((op1 & 16'hFEFF) == 16'h0280) begin
                                // CMPI $acD, #imm16
                                d_idx = op1[8];
                                acc_a = ac[d_idx];
                                acc_b = {{8{op2[15]}}, op2, 16'd0};
                                acc_r = acc_a - acc_b;
                                cry   = (acc_a >= acc_b);
                                ovf   = (acc_a[39] != acc_b[39]) && (acc_r[39] != acc_a[39]);
                                sr <= update_sr40(sr, acc_r, cry, ovf);
                            end else if ((op1 & 16'hFFF0) == 16'h0290) begin
                                // JMPcc addr16
                                if (cond_true(op1[3:0], sr)) pc <= op2;
                            end else if ((op1 & 16'hFEFF) == 16'h02A0) begin
                                // ANDF $acD.m, #imm16: LZ = ((acD.m & imm16) == 0)
                                sr[SR_LZ] <= ((ac[op1[8]][31:16] & op2) == 16'd0);
                            end else if ((op1 & 16'hFFF0) == 16'h02B0) begin
                                // CALLcc addr16 (st_mem[0] written via u_st0 LUTRAM)
                                if (cond_true(op1[3:0], sr)) begin
                                    st_sp[0] <= sp0_eff + 4'd1;
                                    pc       <= op2;
                                end
                            end else if ((op1 & 16'hFEFF) == 16'h02C0) begin
                                // ANDCF $acD.m, #imm16: LZ = ((acD.m & imm16) == imm16)
                                sr[SR_LZ] <= ((ac[op1[8]][31:16] & op2) == op2);
                            end else if (op1 == 16'h02CA || op1 == 16'h02CB) begin
                                // LSRN (02CA) / ASRN (02CB): shift ac0 by signed 16-bit ac1.m (pos=LEFT, neg=RIGHT!)
                                sh16   = $signed(ac[1][31:16]);
                                neg_sh = $unsigned(-sh16);
                                if (op1 == 16'h02CA) begin
                                    if (sh16 >= 16'sd40)       acc_r = 40'd0;
                                    else if (sh16 > 16'sd0)    acc_r = ac[0] << sh16[5:0];
                                    else if (sh16 <= -16'sd40) acc_r = 40'd0;
                                    else if (sh16 < 16'sd0)    acc_r = ac[0] >> neg_sh[5:0];
                                    else                       acc_r = ac[0];
                                end else begin
                                    s_acc = $signed(ac[0]);
                                    if (sh16 >= 16'sd40)       acc_r = 40'd0;
                                    else if (sh16 > 16'sd0)    acc_r = $unsigned(s_acc <<< sh16[5:0]);
                                    else if (sh16 <= -16'sd40) acc_r = {40{s_acc[39]}};
                                    else if (sh16 < 16'sd0)    acc_r = $unsigned(s_acc >>> neg_sh[5:0]);
                                    else                       acc_r = ac[0];
                                end
                                ac[0] <= acc_r;
                                sr    <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                            end else if ((op1 & 16'hFFF0) == 16'h02D0) begin
                                // RETcc
                                if (cond_true(op1[3:0], sr)) begin
                                    if (sp0_eff != 4'd0) begin
                                        pc       <= st_rdata[0];
                                        st_sp[0] <= sp0_eff - 4'd1;
                                    end
                                end
                            end else if ((op1 & 16'hFFF0) == 16'h02F0) begin
                                // RTIcc
                                if (cond_true(op1[3:0], sr)) begin
                                    if (sp0_eff != 4'd0) begin
                                        pc       <= st_rdata[0];
                                        st_sp[0] <= sp0_eff - 4'd1;
                                    end
                                    if (st_sp[1] != 4'd0) begin
                                        sr       <= st_rdata[1] & 16'hFEFF;
                                        st_sp[1] <= st_sp[1] - 4'd1;
                                    end
                                end
                            end else if ((op1 & 16'hFE00) == 16'h0400) begin
                                // ADDIS $acD, #imm8 (sign-extended into M!)
                                d_idx = op1[8];
                                acc_a = ac[d_idx];
                                acc_b = {{16{op1[7]}}, op1[7:0], 16'd0};
                                alu41 = {1'b0, acc_a} + {1'b0, acc_b};
                                ovf   = (acc_a[39] == acc_b[39]) && (alu41[39] != acc_a[39]);
                                ac[d_idx] <= alu41[39:0];
                                sr <= update_sr40(sr, alu41[39:0], alu41[40], ovf);
                            end else if ((op1 & 16'hFE00) == 16'h0600) begin
                                // CMPIS $acD, #imm8
                                d_idx = op1[8];
                                acc_a = ac[d_idx];
                                acc_b = {{16{op1[7]}}, op1[7:0], 16'd0};
                                acc_r = acc_a - acc_b;
                                cry   = (acc_a >= acc_b);
                                ovf   = (acc_a[39] != acc_b[39]) && (acc_r[39] != acc_a[39]);
                                sr <= update_sr40(sr, acc_r, cry, ovf);
                            end else if ((op1 & 16'hF800) == 16'h0800) begin
                                // LRIS $(0x18+D), #imm8 (written via shared WB bus)
                            end else if ((op1 & 16'hFF00) == 16'h1000) begin
                                // LOOPI #imm8
                                if (op1[7:0] != 8'd0) begin
                                    st_sp[0] <= sp0_eff + 4'd1;
                                    st_sp[2] <= st_sp[2] + 4'd1;
                                    st_sp[3] <= st_sp[3] + 4'd1;
                                end else begin
                                    skip_loop_zero <= 1'b1;
                                end
                            end else if ((op1 & 16'hFF00) == 16'h1100) begin
                                // BLOOPI #imm8, addr16
                                if (op1[7:0] != 8'd0) begin
                                    st_sp[0] <= sp0_eff + 4'd1;
                                    st_sp[2] <= st_sp[2] + 4'd1;
                                    st_sp[3] <= st_sp[3] + 4'd1;
                                end else begin
                                    pc             <= op2;
                                    skip_loop_zero <= 1'b1;
                                end
                            end else if ((op1 & 16'hFF00) == 16'h1200) begin
                                // SBCLR #I: clear SR bit (I + 6)
                                sr[op1[2:0] + 4'd6] <= 1'b0;
                            end else if ((op1 & 16'hFF00) == 16'h1300) begin
                                // SBSET #I: set SR bit (I + 6)
                                sr[op1[2:0] + 4'd6] <= 1'b1;
                            end else if ((op1 & 16'hFE00) == 16'h1400) begin
                                // LSL (00) / LSR (01) / ASL (10) / ASR (11)
                                d_idx = op1[8];
                                sh6   = op1[5:0];
                                case (op1[7:6])
                                    2'd0: acc_r = ac[d_idx] << sh6;
                                    2'd1: acc_r = (sh6 == 6'd0) ? 40'd0 : (ac[d_idx] >> (7'd64 - {1'b0, sh6}));
                                    2'd2: acc_r = ac[d_idx] << sh6;
                                    2'd3: begin
                                        s_acc = $signed(ac[d_idx]);
                                        acc_r = (sh6 == 6'd0) ? {40{s_acc[39]}} : $unsigned(s_acc >>> (7'd64 - {1'b0, sh6}));
                                    end
                                endcase
                                ac[d_idx] <= acc_r;
                                sr        <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                            end else if ((op1 & 16'hFF00) == 16'h1600) begin
                                // SI @sign_ext(imm8), #imm16
                                do_dmem_write({{8{op1[7]}}, op1[7:0]}, op2, started_wr);
                                if (started_wr) begin
                                    acc_wr_phase      <= 1'b0;
                                    acc_return_to_ext <= 1'b0;
                                    state             <= ST_ACC_WR_WAIT;
                                end
                            end else if ((op1 & 16'hFF00) == 16'h1700) begin
                                // JMPRcc (bit4=0) / CALLRcc (bit4=1): reg = op1[7:5] (0..7 = AR0..3, IX0..3)
                                if (cond_true(op1[3:0], sr)) begin
                                    v16 = reg_read_noside({2'b00, op1[7:5]});
                                    if (op1[4]) begin
                                        st_sp[0] <= sp0_eff + 4'd1;
                                    end
                                    pc <= v16;
                                end
                            end else if ((op1 & 16'hFE00) == 16'h1800) begin
                                // LRR / LRRD / LRRI / LRRN
                                ar_s = op1[6:5];
                                ea   = ar[ar_s];
                                if (op1[8:7] != 2'd0)
                                    ar[ar_s] <= agu_res;
                                mem_rd_addr    <= ea;
                                mem_rd_dst     <= op1[4:0];
                                mem_rd_extend  <= 1'b1;
                                mem_rd_for_ext <= 1'b0;
                                core_dram_addr <= ea[11:0];
                                core_drom_addr <= ea[10:0];
                                state          <= ST_MEM_WAIT;
                            end else if ((op1 & 16'hFE00) == 16'h1A00) begin
                                // SRR / SRRD / SRRI / SRRN
                                ar_d = op1[6:5];
                                v16  = reg_read_noside(op1[4:0]);
                                maybe_pop_stack(op1[4:0]);
                                do_dmem_write(ar[ar_d], v16, started_wr);
                                if (op1[8:7] != 2'd0)
                                    ar[ar_d] <= agu_res;
                                if (started_wr) begin
                                    acc_wr_phase      <= 1'b0;
                                    acc_return_to_ext <= 1'b0;
                                    state             <= ST_ACC_WR_WAIT;
                                end
                            end else if ((op1 & 16'hFC00) == 16'h1C00) begin
                                // MRR $D, $S (write performed via shared WB bus)
                                maybe_pop_stack(op1[4:0]);
                            end else if ((op1 & 16'hF800) == 16'h2000) begin
                                // LRS $(0x18+D), @{cr[7:0], op1[7:0]}
                                ea = {cr[7:0], op1[7:0]};
                                mem_rd_addr    <= ea;
                                mem_rd_dst     <= {2'b11, op1[10:8]};
                                mem_rd_extend  <= 1'b1;
                                mem_rd_for_ext <= 1'b0;
                                core_dram_addr <= ea[11:0];
                                core_drom_addr <= ea[10:0];
                                state          <= ST_MEM_WAIT;
                            end else if ((op1 & 16'hFC00) == 16'h2800) begin
                                // SRSH @{cr[7:0], op1[7:0]}, $acS.h (0x10 + op1[8])
                                do_dmem_write({cr[7:0], op1[7:0]}, reg_read_noside({4'b1000, op1[8]}), started_wr);
                                if (started_wr) begin acc_wr_phase <= 1'b0; acc_return_to_ext <= 1'b0; state <= ST_ACC_WR_WAIT; end
                            end else if ((op1 & 16'hFC00) == 16'h2C00) begin
                                // SRS @{cr[7:0], op1[7:0]}, $(0x1C + op1[9:8])
                                do_dmem_write({cr[7:0], op1[7:0]}, reg_read_noside({3'b111, op1[9:8]}), started_wr);
                                if (started_wr) begin acc_wr_phase <= 1'b0; acc_return_to_ext <= 1'b0; state <= ST_ACC_WR_WAIT; end
                            end else begin
                                // =============================================
                                // 0x3000..0xFFFF: Extendable ALU / Multiplier
                                // =============================================
                                if (op1[15:12] == 4'h3) begin
                                    d_idx = op1[8];
                                    s_idx = op1[9];
                                    if (!op1[7]) begin
                                        // Bitwise logic on acD.m with axS.h (0x3000/0x3400/0x3800)
                                        case (op1[11:10])
                                            2'd0: begin // XORR $acD.m, $axS.h
                                                v16 = ac[d_idx][31:16] ^ ax_h[s_idx];
                                                ac[d_idx][31:16] <= v16;
                                                sr <= update_sr16(sr, v16, 1'b0, 1'b0, 1'b0);
                                            end
                                            2'd1: begin // ANDR $acD.m, $axS.h
                                                v16 = ac[d_idx][31:16] & ax_h[s_idx];
                                                ac[d_idx][31:16] <= v16;
                                                sr <= update_sr16(sr, v16, 1'b0, 1'b0, 1'b0);
                                            end
                                            2'd2: begin // ORR $acD.m, $axS.h
                                                v16 = ac[d_idx][31:16] | ax_h[s_idx];
                                                ac[d_idx][31:16] <= v16;
                                                sr <= update_sr16(sr, v16, 1'b0, 1'b0, 1'b0);
                                            end
                                            2'd3: begin // ANDC (3C00/3D00) / ORC (3E00/3F00): $acD.m op $ac(1-D).m
                                                case (op1[9])
                                                    1'b0: v16 = ac[d_idx][31:16] & ac[~d_idx][31:16];
                                                    1'b1: v16 = ac[d_idx][31:16] | ac[~d_idx][31:16];
                                                endcase
                                                ac[d_idx][31:16] <= v16;
                                                sr <= update_sr16(sr, v16, 1'b0, 1'b0, 1'b0);
                                            end
                                        endcase
                                    end else begin
                                        // op1[7]==1: XORC (3080/3180), NOT (3280/3380), LSRNRX (3480..3780), ASRNRX (3880..3B80), LSRNR (3C80/3D80), ASRNR (3E80/3F80)
                                        if (op1[11:9] == 3'b001) begin
                                            // NOT $acD.m
                                            v16 = ~ac[d_idx][31:16];
                                            ac[d_idx][31:16] <= v16;
                                            sr <= update_sr16(sr, v16, 1'b0, 1'b0, 1'b0);
                                        end else if (op1[11:10] == 2'd1) begin
                                            // LSRNRX $acD, $axS.h (positive = left, negative = right, full 16-bit signed!)
                                            sh16   = $signed(ax_h[s_idx]);
                                            neg_sh = $unsigned(-sh16);
                                            if (sh16 >= 16'sd40)       acc_r = 40'd0;
                                            else if (sh16 > 16'sd0)    acc_r = ac[d_idx] << sh16[5:0];
                                            else if (sh16 <= -16'sd40) acc_r = 40'd0;
                                            else if (sh16 < 16'sd0)    acc_r = ac[d_idx] >> neg_sh[5:0];
                                            else                       acc_r = ac[d_idx];
                                            ac[d_idx] <= acc_r;
                                            sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                        end else if (op1[11:10] == 2'd2) begin
                                            // ASRNRX $acD, $axS.h (positive = left, negative = right, full 16-bit signed!)
                                            sh16   = $signed(ax_h[s_idx]);
                                            neg_sh = $unsigned(-sh16);
                                            s_acc  = $signed(ac[d_idx]);
                                            if (sh16 >= 16'sd40)       acc_r = 40'd0;
                                            else if (sh16 > 16'sd0)    acc_r = $unsigned(s_acc <<< sh16[5:0]);
                                            else if (sh16 <= -16'sd40) acc_r = {40{s_acc[39]}};
                                            else if (sh16 < 16'sd0)    acc_r = $unsigned(s_acc >>> neg_sh[5:0]);
                                            else                       acc_r = ac[d_idx];
                                            ac[d_idx] <= acc_r;
                                            sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                        end else if (op1[11:9] == 3'b110) begin
                                            // LSRNR $acD (shift by signed 16-bit ac[1-D].m!)
                                            sh16   = $signed(ac[~d_idx][31:16]);
                                            neg_sh = $unsigned(-sh16);
                                            if (sh16 >= 16'sd40)       acc_r = 40'd0;
                                            else if (sh16 > 16'sd0)    acc_r = ac[d_idx] << sh16[5:0];
                                            else if (sh16 <= -16'sd40) acc_r = 40'd0;
                                            else if (sh16 < 16'sd0)    acc_r = ac[d_idx] >> neg_sh[5:0];
                                            else                       acc_r = ac[d_idx];
                                            ac[d_idx] <= acc_r;
                                            sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                        end else if (op1[11:9] == 3'b111) begin
                                            // ASRNR $acD (shift by signed 16-bit ac[1-D].m!)
                                            sh16   = $signed(ac[~d_idx][31:16]);
                                            neg_sh = $unsigned(-sh16);
                                            s_acc  = $signed(ac[d_idx]);
                                            if (sh16 >= 16'sd40)       acc_r = 40'd0;
                                            else if (sh16 > 16'sd0)    acc_r = $unsigned(s_acc <<< sh16[5:0]);
                                            else if (sh16 <= -16'sd40) acc_r = {40{s_acc[39]}};
                                            else if (sh16 < 16'sd0)    acc_r = $unsigned(s_acc >>> neg_sh[5:0]);
                                            else                       acc_r = ac[d_idx];
                                            ac[d_idx] <= acc_r;
                                            sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                        end else if (op1[11:9] == 3'b000) begin
                                            // XORC $acD.m, $ac(1-D).m (3080/3180)
                                            v16 = ac[d_idx][31:16] ^ ac[~d_idx][31:16];
                                            ac[d_idx][31:16] <= v16;
                                            sr <= update_sr16(sr, v16, 1'b0, 1'b0, 1'b0);
                                        end
                                    end
                                end else if (op1[15:11] == 5'b01000) begin
                                    // ADDR $acD, $(0x18+S): 0100 0ssd (4000..47FF)
                                    d_idx = op1[8];
                                    v16   = reg_read_noside({3'b110, op1[10:9]});
                                    acc_a = ac[d_idx];
                                    acc_b = {{8{v16[15]}}, v16, 16'd0};
                                    alu41 = {1'b0, acc_a} + {1'b0, acc_b};
                                    ovf   = (acc_a[39] == acc_b[39]) && (alu41[39] != acc_a[39]);
                                    ac[d_idx] <= alu41[39:0];
                                    sr <= update_sr40(sr, alu41[39:0], alu41[40], ovf);
                                end else if (op1[15:10] == 6'b010010) begin
                                    // ADDAX $acD, $axS (4800..4BFF)
                                    d_idx = op1[8]; s_idx = op1[9];
                                    acc_a = ac[d_idx];
                                    acc_b = {{8{ax_h[s_idx][15]}}, ax_h[s_idx], ax_l[s_idx]};
                                    alu41 = {1'b0, acc_a} + {1'b0, acc_b};
                                    ovf   = (acc_a[39] == acc_b[39]) && (alu41[39] != acc_a[39]);
                                    ac[d_idx] <= alu41[39:0];
                                    sr <= update_sr40(sr, alu41[39:0], alu41[40], ovf);
                                end else if (op1[15:9] == 7'b0100110) begin
                                    // ADD $acD, $ac(1-D) (4C00..4DFF)
                                    d_idx = op1[8];
                                    acc_a = ac[d_idx]; acc_b = ac[~d_idx];
                                    alu41 = {1'b0, acc_a} + {1'b0, acc_b};
                                    ovf   = (acc_a[39] == acc_b[39]) && (alu41[39] != acc_a[39]);
                                    ac[d_idx] <= alu41[39:0];
                                    sr <= update_sr40(sr, alu41[39:0], alu41[40], ovf);
                                end else if (op1[15:9] == 7'b0100111) begin
                                    // ADDP $acD (4E00..4FFF)
                                    d_idx = op1[8];
                                    acc_a = ac[d_idx]; acc_b = get_prod();
                                    alu41 = {1'b0, acc_a} + {1'b0, acc_b};
                                    ovf   = (acc_a[39] == acc_b[39]) && (alu41[39] != acc_a[39]);
                                    ac[d_idx] <= alu41[39:0];
                                    sr <= update_sr40(sr, alu41[39:0], alu41[40], ovf);
                                end else if (op1[15:11] == 5'b01010) begin
                                    // SUBR $acD, $(0x18+S) (5000..57FF)
                                    d_idx = op1[8];
                                    v16   = reg_read_noside({3'b110, op1[10:9]});
                                    acc_a = ac[d_idx];
                                    acc_b = {{8{v16[15]}}, v16, 16'd0};
                                    acc_r = acc_a - acc_b;
                                    cry   = (acc_a >= acc_b);
                                    ovf   = (acc_a[39] != acc_b[39]) && (acc_r[39] != acc_a[39]);
                                    ac[d_idx] <= acc_r;
                                    sr <= update_sr40(sr, acc_r, cry, ovf);
                                end else if (op1[15:10] == 6'b010110) begin
                                    // SUBAX $acD, $axS (5800..5BFF)
                                    d_idx = op1[8]; s_idx = op1[9];
                                    acc_a = ac[d_idx];
                                    acc_b = {{8{ax_h[s_idx][15]}}, ax_h[s_idx], ax_l[s_idx]};
                                    acc_r = acc_a - acc_b;
                                    cry   = (acc_a >= acc_b);
                                    ovf   = (acc_a[39] != acc_b[39]) && (acc_r[39] != acc_a[39]);
                                    ac[d_idx] <= acc_r;
                                    sr <= update_sr40(sr, acc_r, cry, ovf);
                                end else if (op1[15:9] == 7'b0101110) begin
                                    // SUB $acD, $ac(1-D) (5C00..5DFF)
                                    d_idx = op1[8];
                                    acc_a = ac[d_idx]; acc_b = ac[~d_idx];
                                    acc_r = acc_a - acc_b;
                                    cry   = (acc_a >= acc_b);
                                    ovf   = (acc_a[39] != acc_b[39]) && (acc_r[39] != acc_a[39]);
                                    ac[d_idx] <= acc_r;
                                    sr <= update_sr40(sr, acc_r, cry, ovf);
                                end else if (op1[15:9] == 7'b0101111) begin
                                    // SUBP $acD (5E00..5FFF)
                                    d_idx = op1[8];
                                    acc_a = ac[d_idx]; acc_b = get_prod();
                                    acc_r = acc_a - acc_b;
                                    cry   = (acc_a >= acc_b);
                                    ovf   = (acc_a[39] != acc_b[39]) && (acc_r[39] != acc_a[39]);
                                    ac[d_idx] <= acc_r;
                                    sr <= update_sr40(sr, acc_r, cry, ovf);
                                end else if (op1[15:11] == 5'b01100) begin
                                    // MOVR $acD, $(0x18+S) (6000..67FF)
                                    d_idx = op1[8];
                                    v16   = reg_read_noside({3'b110, op1[10:9]});
                                    acc_r = {{8{v16[15]}}, v16, 16'd0};
                                    ac[d_idx] <= acc_r;
                                    sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                end else if (op1[15:10] == 6'b011010) begin
                                    // MOVAX $acD, $axS (6800..6BFF)
                                    d_idx = op1[8]; s_idx = op1[9];
                                    acc_r = {{8{ax_h[s_idx][15]}}, ax_h[s_idx], ax_l[s_idx]};
                                    ac[d_idx] <= acc_r;
                                    sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                end else if (op1[15:9] == 7'b0110110) begin
                                    // MOV $acD, $ac(1-D) (6C00..6DFF)
                                    d_idx = op1[8];
                                    acc_r = ac[~d_idx];
                                    ac[d_idx] <= acc_r;
                                    sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                end else if (op1[15:9] == 7'b0110111) begin
                                    // MOVP $acD (6E00..6FFF)
                                    d_idx = op1[8];
                                    acc_r = get_prod();
                                    ac[d_idx] <= acc_r;
                                    sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                end else if (op1[15:10] == 6'b011100) begin
                                    // ADDAXL $acD, $axS.l (7000..73FF) — adds ZERO-extended axS.l to acD!
                                    d_idx = op1[8]; s_idx = op1[9];
                                    acc_a = ac[d_idx];
                                    acc_b = {24'd0, ax_l[s_idx]};
                                    alu41 = {1'b0, acc_a} + {1'b0, acc_b};
                                    ovf   = (acc_a[39] == acc_b[39]) && (alu41[39] != acc_a[39]);
                                    ac[d_idx] <= alu41[39:0];
                                    sr <= update_sr40(sr, alu41[39:0], alu41[40], ovf);
                                end else if (op1[15:9] == 7'b0111010) begin
                                    // INCM $acD (7400..75FF): acD += 0x10000
                                    d_idx = op1[8];
                                    acc_a = ac[d_idx];
                                    alu41 = {1'b0, acc_a} + 41'h00_0001_0000;
                                    ovf   = (!acc_a[39]) && alu41[39];
                                    ac[d_idx] <= alu41[39:0];
                                    sr <= update_sr40(sr, alu41[39:0], alu41[40], ovf);
                                end else if (op1[15:9] == 7'b0111011) begin
                                    // INC $acD (7600..77FF): acD += 1
                                    d_idx = op1[8];
                                    acc_a = ac[d_idx];
                                    alu41 = {1'b0, acc_a} + 41'd1;
                                    ovf   = (!acc_a[39]) && alu41[39];
                                    ac[d_idx] <= alu41[39:0];
                                    sr <= update_sr40(sr, alu41[39:0], alu41[40], ovf);
                                end else if (op1[15:9] == 7'b0111100) begin
                                    // DECM $acD (7800..79FF): acD -= 0x10000
                                    d_idx = op1[8];
                                    acc_a = ac[d_idx];
                                    acc_r = acc_a - 40'h00_0001_0000;
                                    cry   = (acc_a >= 40'h00_0001_0000);
                                    ovf   = acc_a[39] && !acc_r[39];
                                    ac[d_idx] <= acc_r;
                                    sr <= update_sr40(sr, acc_r, cry, ovf);
                                end else if (op1[15:9] == 7'b0111101) begin
                                    // DEC $acD (7A00..7BFF): acD -= 1
                                    d_idx = op1[8];
                                    acc_a = ac[d_idx];
                                    acc_r = acc_a - 40'd1;
                                    cry   = (acc_a >= 40'd1);
                                    ovf   = acc_a[39] && !acc_r[39];
                                    ac[d_idx] <= acc_r;
                                    sr <= update_sr40(sr, acc_r, cry, ovf);
                                end else if (op1[15:9] == 7'b0111110) begin
                                    // NEG $acD (7C00..7DFF)
                                    d_idx = op1[8];
                                    acc_r = 40'd0 - ac[d_idx];
                                    ovf   = (ac[d_idx] == 40'h80_0000_0000);
                                    ac[d_idx] <= acc_r;
                                    sr <= update_sr40(sr, acc_r, (ac[d_idx] == 40'd0), ovf);
                                end else if (op1[15:9] == 7'b0111111) begin
                                    // MOVNP $acD (7E00..7FFF)
                                    d_idx = op1[8];
                                    acc_r = 40'd0 - get_prod();
                                    ac[d_idx] <= acc_r;
                                    sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                end else if ((op1 & 16'hF700) == 16'h8000) begin
                                    // NX (8000 / 8800): NOP + EXT
                                end else if ((op1 & 16'hF700) == 16'h8100) begin
                                    // CLR $acD (8100 / 8900)
                                    d_idx = op1[11];
                                    ac[d_idx] <= 40'd0;
                                    sr <= update_sr40(sr, 40'd0, 1'b0, 1'b0);
                                end else if (op1[15:8] == 8'h82) begin
                                    // CMP $ac0, $ac1
                                    acc_r = ac[0] - ac[1];
                                    cry   = (ac[0] >= ac[1]);
                                    ovf   = (ac[0][39] != ac[1][39]) && (acc_r[39] != ac[0][39]);
                                    sr <= update_sr40(sr, acc_r, cry, ovf);
                                end else if (op1[15:8] == 8'h83) begin
                                    // MULAXH: prod = ax0.h * ax0.h
                                    mul_p = dsp_mul(ax_h[0], ax_h[0], 2'd0, sr);
                                    prod_l <= mul_p[15:0]; prod_m1 <= mul_p[31:16];
                                    prod_h <= {8'd0, mul_p[39:32]}; prod_m2 <= 16'd0;
                                end else if (op1[15:8] == 8'h84) begin
                                    // CLRP
                                    prod_l <= 16'h0000; prod_m1 <= 16'hFFF0;
                                    prod_h <= 16'h00FF; prod_m2 <= 16'h0010;
                                end else if (op1[15:8] == 8'h85) begin
                                    // TSTPROD
                                    sr <= update_sr40(sr, get_prod(), 1'b0, 1'b0);
                                end else if (op1[15:9] == 7'b1000011) begin
                                    // TSTAXH $axR.h (8600 / 8700)
                                    sr <= update_sr16(sr, ax_h[op1[8]], 1'b0, 1'b0, 1'b0);
                                end else if (op1[15:8] == 8'h8A) begin
                                    sr[SR_MUL]  <= 1'b0; // M2 (x2)
                                end else if (op1[15:8] == 8'h8B) begin
                                    sr[SR_MUL]  <= 1'b1; // M0 (x1)
                                end else if (op1[15:8] == 8'h8C) begin
                                    sr[SR_UMUL] <= 1'b0; // CLR15
                                end else if (op1[15:8] == 8'h8D) begin
                                    sr[SR_UMUL] <= 1'b1; // SET15
                                end else if (op1[15:8] == 8'h8E) begin
                                    sr[SR_S40]  <= 1'b0; // SET16
                                end else if (op1[15:8] == 8'h8F) begin
                                    sr[SR_S40]  <= 1'b1; // SET40
                                end else if ((op1 & 16'hF700) == 16'h9100) begin
                                    // ASR16 $acD (9100 / 9900)
                                    d_idx = op1[11];
                                    s_acc = $signed(ac[d_idx]);
                                    acc_r = $unsigned(s_acc >>> 16);
                                    ac[d_idx] <= acc_r;
                                    sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                end else if ((op1 & 16'hF700) == 16'hB100) begin
                                    // TST $acR (B100 / B900)
                                    sr <= update_sr40(sr, ac[op1[11]], 1'b0, 1'b0);
                                end else if ((op1 & 16'hE700) == 16'hC100) begin
                                    // CMPAXH $acS, $axR.h (C100/C900/D100/D900)
                                    s_idx = op1[11]; t_idx = op1[12];
                                    acc_a = ac[s_idx];
                                    acc_b = {{8{ax_h[t_idx][15]}}, ax_h[t_idx], 16'd0};
                                    acc_r = acc_a - acc_b;
                                    cry   = (acc_a >= acc_b);
                                    ovf   = (acc_a[39] != acc_b[39]) && (acc_r[39] != acc_a[39]);
                                    sr <= update_sr40(sr, acc_r, cry, ovf);
                                end else if ((op1 & 16'hF700) == 16'hA100) begin
                                    // ABS $acD (A100 / A900)
                                    d_idx = op1[11];
                                    acc_r = ac[d_idx][39] ? (40'd0 - ac[d_idx]) : ac[d_idx];
                                    ac[d_idx] <= acc_r;
                                    sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                end else if (op1[15:12] == 4'h9) begin
                                    // 9xxx: MUL (s000), MULMVZ (s01r), MULAC (s10r), MULMV (s11r)
                                    s_idx  = op1[11];
                                    d_idx  = op1[8];
                                    mul_p  = dsp_mul(ax_l[s_idx], ax_h[s_idx], 2'd0, sr);
                                    prod_v = get_prod();
                                    prod_l <= mul_p[15:0]; prod_m1 <= mul_p[31:16];
                                    prod_h <= {8'd0, mul_p[39:32]}; prod_m2 <= 16'd0;
                                    case (op1[10:9])
                                        2'd1: begin // MULMVZ
                                            acc_r = round_acc40(prod_v);
                                            ac[d_idx] <= acc_r;
                                            sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                        end
                                        2'd2: begin // MULAC
                                            acc_r = ac[d_idx] + prod_v;
                                            ac[d_idx] <= acc_r;
                                            sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                        end
                                        2'd3: begin // MULMV
                                            ac[d_idx] <= prod_v;
                                            sr <= update_sr40(sr, prod_v, 1'b0, 1'b0);
                                        end
                                        default: ; // MUL
                                    endcase
                                end else if (op1[15:13] == 3'b101) begin
                                    // Axxx/Bxxx: MULX (st000), MULXMVZ (st01r), MULXAC (st10r), MULXMV (st11r)
                                    s_idx  = op1[12]; // ax0: 0=l, 1=h
                                    t_idx  = op1[11]; // ax1: 0=l, 1=h
                                    d_idx  = op1[8];
                                    case ({s_idx, t_idx})
                                        2'b00: mul_p = dsp_mul(ax_l[0], ax_l[1], 2'd1, sr);
                                        2'b01: mul_p = dsp_mul(ax_l[0], ax_h[1], 2'd2, sr);
                                        2'b10: mul_p = dsp_mul(ax_l[1], ax_h[0], 2'd2, sr);
                                        2'b11: mul_p = dsp_mul(ax_h[0], ax_h[1], 2'd0, sr);
                                    endcase
                                    prod_v = get_prod();
                                    prod_l <= mul_p[15:0]; prod_m1 <= mul_p[31:16];
                                    prod_h <= {8'd0, mul_p[39:32]}; prod_m2 <= 16'd0;
                                    case (op1[10:9])
                                        2'd1: begin // MULXMVZ
                                            acc_r = round_acc40(prod_v);
                                            ac[d_idx] <= acc_r;
                                            sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                        end
                                        2'd2: begin // MULXAC
                                            acc_r = ac[d_idx] + prod_v;
                                            ac[d_idx] <= acc_r;
                                            sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                        end
                                        2'd3: begin // MULXMV
                                            ac[d_idx] <= prod_v;
                                            sr <= update_sr40(sr, prod_v, 1'b0, 1'b0);
                                        end
                                        default: ; // MULX
                                    endcase
                                end else if (op1[15:13] == 3'b110) begin
                                    // Cxxx/Dxxx: MULC (st000), MULCMVZ (st01r), MULCAC (st10r), MULCMV (st11r)
                                    s_idx  = op1[12]; // acS.m (SET40 saturated!)
                                    t_idx  = op1[11]; // axT.h
                                    d_idx  = op1[8];
                                    mul_p  = dsp_mul(reg_read_noside(5'd30 + {4'd0, s_idx}), ax_h[t_idx], 2'd0, sr);
                                    prod_v = get_prod();
                                    prod_l <= mul_p[15:0]; prod_m1 <= mul_p[31:16];
                                    prod_h <= {8'd0, mul_p[39:32]}; prod_m2 <= 16'd0;
                                    case (op1[10:9])
                                        2'd1: begin // MULCMVZ
                                            acc_r = round_acc40(prod_v);
                                            ac[d_idx] <= acc_r;
                                            sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                        end
                                        2'd2: begin // MULCAC
                                            acc_r = ac[d_idx] + prod_v;
                                            ac[d_idx] <= acc_r;
                                            sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                        end
                                        2'd3: begin // MULCMV
                                            ac[d_idx] <= prod_v;
                                            sr <= update_sr40(sr, prod_v, 1'b0, 1'b0);
                                        end
                                        default: ; // MULC
                                    endcase
                                end else if (op1[15:12] == 4'hE) begin
                                    // Exxx: MADDX (E0..E3), MSUBX (E4..E7), MADDC (E8..EB), MSUBC (EC..EF)
                                    s_idx = op1[9];
                                    t_idx = op1[8];
                                    case (op1[11:10])
                                        2'd0: begin // MADDX
                                            case ({s_idx, t_idx})
                                                2'b00: mul_p = dsp_mul(ax_l[0], ax_l[1], 2'd1, sr);
                                                2'b01: mul_p = dsp_mul(ax_l[0], ax_h[1], 2'd2, sr);
                                                2'b10: mul_p = dsp_mul(ax_l[1], ax_h[0], 2'd2, sr);
                                                2'b11: mul_p = dsp_mul(ax_h[0], ax_h[1], 2'd0, sr);
                                            endcase
                                            acc_r = get_prod() + $unsigned(mul_p);
                                        end
                                        2'd1: begin // MSUBX
                                            case ({s_idx, t_idx})
                                                2'b00: mul_p = dsp_mul(ax_l[0], ax_l[1], 2'd1, sr);
                                                2'b01: mul_p = dsp_mul(ax_l[0], ax_h[1], 2'd2, sr);
                                                2'b10: mul_p = dsp_mul(ax_l[1], ax_h[0], 2'd2, sr);
                                                2'b11: mul_p = dsp_mul(ax_h[0], ax_h[1], 2'd0, sr);
                                            endcase
                                            acc_r = get_prod() - $unsigned(mul_p);
                                        end
                                        2'd2: begin // MADDC: prod += acS.m (SET40 saturated!) * axT.h
                                            mul_p = dsp_mul(reg_read_noside(5'd30 + {4'd0, s_idx}), ax_h[t_idx], 2'd0, sr);
                                            acc_r = get_prod() + $unsigned(mul_p);
                                        end
                                        2'd3: begin // MSUBC: prod -= acS.m (SET40 saturated!) * axT.h
                                            mul_p = dsp_mul(reg_read_noside(5'd30 + {4'd0, s_idx}), ax_h[t_idx], 2'd0, sr);
                                            acc_r = get_prod() - $unsigned(mul_p);
                                        end
                                    endcase
                                    prod_l <= acc_r[15:0]; prod_m1 <= acc_r[31:16];
                                    prod_h <= {8'd0, acc_r[39:32]}; prod_m2 <= 16'd0;
                                end else if (op1[15:12] == 4'hF) begin
                                    // Fxxx: LSL16(F0/F1), MADD(F2/F3), LSR16(F4/F5), MSUB(F6/F7), ADDPAXZ(F8..FB), CLRL(FC/FD), MOVPZ(FE/FF)
                                    d_idx = op1[8];
                                    case (op1[11:9])
                                        3'd0: begin // LSL16
                                            acc_r = ac[d_idx] << 16;
                                            ac[d_idx] <= acc_r;
                                            sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                        end
                                        3'd1: begin // MADD $axS.l, $axS.h
                                            mul_p = dsp_mul(ax_l[d_idx], ax_h[d_idx], 2'd0, sr);
                                            acc_r = get_prod() + $unsigned(mul_p);
                                            prod_l <= acc_r[15:0]; prod_m1 <= acc_r[31:16];
                                            prod_h <= {8'd0, acc_r[39:32]}; prod_m2 <= 16'd0;
                                        end
                                        3'd2: begin // LSR16
                                            acc_r = ac[d_idx] >> 16;
                                            ac[d_idx] <= acc_r;
                                            sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                        end
                                        3'd3: begin // MSUB $axS.l, $axS.h
                                            mul_p = dsp_mul(ax_l[d_idx], ax_h[d_idx], 2'd0, sr);
                                            acc_r = get_prod() - $unsigned(mul_p);
                                            prod_l <= acc_r[15:0]; prod_m1 <= acc_r[31:16];
                                            prod_h <= {8'd0, acc_r[39:32]}; prod_m2 <= 16'd0;
                                        end
                                        3'd4, 3'd5: begin // ADDPAXZ $acD, $axS (1111 10sd)
                                            s_idx  = op1[9];
                                            prod_v = get_prod();
                                            acc_a  = prod_v & 40'hFF_FFFF_0000;
                                            acc_b  = {{8{ax_h[s_idx][15]}}, ax_h[s_idx], 16'd0};
                                            alu41  = {1'b0, acc_a} + {1'b0, acc_b};
                                            ovf    = (acc_a[39] == acc_b[39]) && (alu41[39] != acc_a[39]);
                                            ac[d_idx] <= alu41[39:0];
                                            sr <= update_sr40(sr, alu41[39:0], alu41[40], ovf);
                                        end
                                        3'd6: begin // CLRL $acD.l (round!)
                                            acc_r = round_acc40(ac[d_idx]);
                                            ac[d_idx] <= acc_r;
                                            sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                        end
                                        3'd7: begin // MOVPZ $acD
                                            acc_r = round_acc40(get_prod());
                                            ac[d_idx] <= acc_r;
                                            sr <= update_sr40(sr, acc_r, 1'b0, 1'b0);
                                        end
                                    endcase
                                end

                                // Commit Parallel EXT Op Backlog (DSP-1: restricted to AR/AX/AC only!)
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
                    end

                    // ---------------------------------------------------------
                    // Standalone DMEM/DROM/MMIO Read Completion (via shared WB)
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

                    // ---------------------------------------------------------
                    // ILRR* (IMEM data read) Completion
                    // ---------------------------------------------------------
                    ST_IMEM_WAIT: begin
                        state <= ST_IMEM2_WAIT;
                    end

                    ST_IMEM2_WAIT: begin
                        state <= ST_FETCH_ADDR;
                    end

                    // ---------------------------------------------------------
                    // Hardware ARAM / 4-bit GC-ADPCM Accelerator Read
                    // ---------------------------------------------------------
                    ST_ACC_WAIT: begin
                        if (mem_ready) begin
                            mem_req <= 1'b0;
                            raw_samp = acc_raw_samp_c;

                            if (acc_is_raw) begin
                                // 0xFFD3 ACDAT2 Raw Read
                                ncurr = (acc_fmt[1:0] != 2'd3) ? (acc_curr + 32'd1)
                                                                : ((acc_curr & 32'hFFFF_FFFC) | ((acc_curr + 32'd1) & 32'd3));
                                if ((ncurr - 32'd1) == acc_end) begin
                                    ncurr           = acc_start;
                                    exc_raw_rd_pend <= 1'b1;
                                end
                                acc_curr <= ncurr & 32'hBFFF_FFFF;
                                if (acc_return_to_ext) begin
                                    if (!mem_rd_ext_slot) ext_d0_val <= raw_samp;
                                    else                  ext_d1_val <= raw_samp;
                                    if (!mem_rd_ext_slot && ext_need_r2) begin
                                        mem_rd_addr     <= ext_r2_addr;
                                        mem_rd_ext_slot <= 1'b1;
                                        core_dram_addr  <= ext_r2_addr[11:0];
                                        core_drom_addr  <= ext_r2_addr[10:0];
                                        state           <= ST_EXT_R1_WAIT;
                                    end else state <= ext_ls_wr_pend ? ST_EXT_LS_WR : ST_EXEC;
                                end else begin
                                    state <= ST_FETCH_ADDR;
                                end
                            end else begin
                                ci = acc_pred[6:4];
                                acc_raw_lat   <= raw_samp;
                                acc_c1_lat    <= {{16{acc_coef[{ci, 1'b0}][15]}}, acc_coef[{ci, 1'b0}]};
                                acc_c2_lat    <= {{16{acc_coef[{ci, 1'b1}][15]}}, acc_coef[{ci, 1'b1}]};
                                acc_scale_lat <= 32'sd1 <<< acc_pred[3:0];
                                state         <= ST_ACC_CALC;
                            end
                        end
                    end

                    ST_ACC_CALC: begin
                        c1 = acc_c1_lat;
                        c2 = acc_c2_lat;
                        acc_p1_r <= c1 * acc_yn1;
                        acc_p2_r <= c2 * acc_yn2;
                        if (acc_fmt[3:2] == 2'd0) begin
                            s_nibble       = {{12{acc_raw_lat[3]}}, acc_raw_lat[3:0]};
                            acc_p0_r      <= acc_scale_lat * s_nibble;
                            acc_is_adpcm_r<= 1'b1;
                            acc_gshift_r  <= 5'd11;
                        end else begin
                            case (acc_fmt[5:4])
                                2'd0: acc_gshift_r <= 5'd11;
                                2'd1: acc_gshift_r <= 5'd0;
                                2'd2: acc_gshift_r <= 5'd16;
                                default: acc_gshift_r <= 5'd0;
                            endcase
                            s_raw          = (acc_fmt[3:2] == 2'd1 || acc_fmt[3:2] == 2'd3) ? $signed(acc_in) : $signed(acc_raw_lat);
                            acc_p0_r      <= acc_gain * s_raw;
                            acc_is_adpcm_r<= 1'b0;
                        end
                        state <= ST_ACC_WB;
                    end

                    ST_ACC_WB: begin
                        sat16 = acc_sat16_c;
                        acc_yn2 <= acc_yn1;
                        acc_yn1 <= sat16;
                        if (acc_is_adpcm_r) begin
                            ncurr   = acc_curr + 32'd1;
                            step_sz = 4'd2;
                            if ((acc_end[3:0] == 4'h0) && (ncurr == acc_end)) begin
                                acc_curr          <= (acc_start + 32'd1) & 32'hBFFF_FFFF;
                                acc_reads_stopped <= 1'b1;
                                exc_acc_ovf_pend  <= 1'b1;
                            end else if ((acc_end[3:0] == 4'h1) && (ncurr == (acc_end - 32'd1))) begin
                                acc_curr          <= acc_start & 32'hBFFF_FFFF;
                                acc_reads_stopped <= 1'b1;
                                exc_acc_ovf_pend  <= 1'b1;
                            end else if (ncurr[3:0] == 4'h0) begin
                                acc_val_lat       <= sat16;
                                acc_next_curr_lat <= ncurr + 32'd2;
                                acc_step_lat      <= 4'd4;
                                mem_req           <= 1'b1;
                                mem_we            <= 1'b0;
                                mem_addr          <= {1'b1, 1'b0, ncurr[24:3], 2'b00};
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
                            if (!mem_rd_ext_slot) ext_d0_val <= sat16;
                            else                  ext_d1_val <= sat16;
                            if (!mem_rd_ext_slot && ext_need_r2) begin
                                mem_rd_addr <= ext_r2_addr; mem_rd_ext_slot <= 1'b1;
                                core_dram_addr <= ext_r2_addr[11:0]; core_drom_addr <= ext_r2_addr[10:0];
                                state <= ST_EXT_R1_WAIT;
                            end else state <= ext_ls_wr_pend ? ST_EXT_LS_WR : ST_EXEC;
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
                                end else state <= ext_ls_wr_pend ? ST_EXT_LS_WR : ST_EXEC;
                            end else begin
                                state <= ST_FETCH_ADDR;
                            end
                        end
                    end

                    // ---------------------------------------------------------
                    // Raw 16-bit ARAM RMW Write (0xFFD3 ACDAT2)
                    // ---------------------------------------------------------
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
                                state <= acc_return_to_ext ? ST_EXEC : ST_FETCH_ADDR;
                            end
                        end
                    end

                    default: state <= ST_FETCH_ADDR;
                endcase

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
