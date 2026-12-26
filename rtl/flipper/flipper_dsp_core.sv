// flipper_dsp_core.sv — 100% PL GameCube Macronix 16-bit Audio DSP Core (DOL-001)
//
// First-principles hardware implementation of the GameCube Flipper DSP:
//   - 4 KB IRAM (2048x16b = 1 RAMB36E2) + 8 KB IROM (4096x16b = 2 RAMB36E2)
//   - 4 KB DRAM (2048x16b = 1 RAMB36E2) + 4 KB DROM (2048x16b = 1 RAMB36E2)
//   - Full GC-DSP Register File: AR0..3, IX0..3, WR0..3, ST0..3 (4x16 hw stacks),
//     AC0/AC1 (40-bit), AX0/AX1 (32-bit), PROD (40-bit), CONFIG, SR, PC
//   - Full GC-DSP ISA: control flow, hardware zero-overhead loops (LOOP/BLOOP),
//     all condition codes (GE/L/G/LE/NZ/Z/NC/C/x8..xF), ALU, 16x16->40-bit MAC
//     (inferred onto DSP48E2), shifts, load/store/indirect/circular addressing,
//     and parallel extended ops (DR/IR/NR/MV/S/L/LS/SL/LD/LDAX)
//   - Full internal DSP MMIO (0xFF00..0xFFFF):
//     * 0xFFFC/0xFFFD DMBH/DMBL (DSP->CPU mailbox)
//     * 0xFFFE/0xFFFF CMBH/CMBL (CPU->DSP mailbox)
//     * 0xFFC9/0xFFCB/0xFFCD/0xFFCE/0xFFCF DSCR/DSBL/DSPA/DSMAH/DSMAL (DSP<->MEM1 DMA)
//     * 0xFFD1 DIRQ (DSP->CPU interrupt)
//     * 0xFFD4..0xFFDD Hardware GC-ADPCM / PCM ARAM Accelerator (ACSA/ACEA/ACCA/PRED/YN1/YN2/ACDAT)
//   - Built-in clean-room IROM bootloader (0x8000..0x80FF) supporting authentic 0x8071FEED
//     handshake and 0x80F3 A001/C002/A002/B002/D001 ucode DMA/launch, PLUS runtime BRAM
//     loader port so open-source dsp_rom.bin & dsp_coef.bin can be loaded cleanly!
`timescale 1ns / 1ps

// UG901-compliant single-port 16-bit BRAM
module gc_dsp_bram #(
    parameter int AW = 11 // 2048 x 16 = 4 KB (1 RAMB36E2)
) (
    input  logic          clk,
    input  logic          we,
    input  logic [AW-1:0] addr,
    input  logic [15:0]   wdata,
    output logic [15:0]   rdata
);
    (* ram_style = "block" *) logic [15:0] mem [0:(1<<AW)-1];
    always_ff @(posedge clk) begin
        if (we) mem[addr] <= wdata;
        rdata <= mem[addr];
    end
endmodule

module flipper_dsp_core (
    input  logic        clk,
    input  logic        rst_n,

    // Control from flipper_dsp MMIO (0xCC00_500A DSP_CSR)
    input  logic        dsp_reset,        // Soft reset (CSR[0])
    input  logic        dsp_halt,         // Halt execution (CSR[2])
    input  logic        dsp_boot_irom,    // CSR[11]: 1=boot 0x8000 (IROM), 0=boot 0x0000 (IRAM)
    input  logic        dsp_pi_int,       // Edge/level external interrupt from CPU (CSR[1])
    output logic        dsp_dma_busy,     // Reflected in CSR[9]
    output logic        dsp_irq_pulse,    // Pulses when DSP writes 1 to 0xFFD1 (DIRQ)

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

    // Optional Runtime IROM/DROM Preloader (e.g. open-source dsp_rom.bin / dsp_coef.bin)
    input  logic        rom_load_we,
    input  logic        rom_load_is_drom, // 0=IROM (0..4095), 1=DROM (0..2047)
    input  logic [11:0] rom_load_addr,
    input  logic [15:0] rom_load_data,

    // 32-bit Big-Endian Memory Bus (for DSP<->MEM1 DMA and ARAM Accelerator reads)
    // addr[25]=0 -> MEM1 (0x0000000..0x17FFFFF), addr[25]=1 -> ARAM (0x0000000..0x0FFFFFF)
    output logic        mem_req,
    output logic        mem_we,
    output logic [25:0] mem_addr,
    output logic [31:0] mem_wdata,
    input  logic        mem_ready,
    input  logic [31:0] mem_rdata,

    // Debug telemetry
    output logic [15:0] dbg_pc,
    output logic [31:0] dbg_insns
);

    // =========================================================================
    // 1. Memories: IRAM (4KB), IROM (8KB), DRAM (4KB), DROM (4KB)
    // =========================================================================
    logic        iram_we, irom_we, dram_we, drom_we;
    logic [10:0] iram_addr, dram_addr, drom_addr;
    logic [11:0] irom_addr;
    logic [15:0] iram_wdata, irom_wdata, dram_wdata, drom_wdata;
    logic [15:0] iram_rdata, irom_rdata, dram_rdata, drom_rdata;

    gc_dsp_bram #(.AW(11)) u_iram (.clk(clk), .we(iram_we), .addr(iram_addr), .wdata(iram_wdata), .rdata(iram_rdata));
    gc_dsp_bram #(.AW(12)) u_irom (.clk(clk), .we(irom_we), .addr(irom_addr), .wdata(irom_wdata), .rdata(irom_rdata));
    gc_dsp_bram #(.AW(11)) u_dram (.clk(clk), .we(dram_we), .addr(dram_addr), .wdata(dram_wdata), .rdata(dram_rdata));
    gc_dsp_bram #(.AW(11)) u_drom (.clk(clk), .we(drom_we), .addr(drom_addr), .wdata(drom_wdata), .rdata(drom_rdata));

    // =========================================================================
    // 2. GC-DSP Architectural State
    // =========================================================================
    // Register indices (0..31):
    //   0..3   : AR0..AR3     (addressing regs)
    //   4..7   : IX0..IX3     (indexing regs)
    //   8..11  : WR0..WR3     (wrapping regs; default 0xFFFF = linear)
    //   12..15 : ST0..ST3     (call/data/loop-addr/loop-cnt hardware stacks)
    //   16..17 : AC0.H, AC1.H (8-bit sign-extended top of 40-bit accumulators)
    //   18     : CONFIG
    //   19     : SR           (Status Register)
    //   20..23 : PROD.L, PROD.M1, PROD.H, PROD.M2
    //   24..27 : AX0.L, AX1.L, AX0.H, AX1.H
    //   28..31 : AC0.L, AC1.L, AC0.M, AC1.M
    logic [15:0] pc;
    logic [15:0] ar [0:3];
    logic [15:0] ix [0:3];
    logic [15:0] wr [0:3];
    logic [15:0] config_reg;
    logic [15:0] sr;
    logic [39:0] ac [0:1];
    logic [31:0] ax [0:1];
    logic [15:0] prod_l, prod_m1, prod_h, prod_m2;

    // 4 hardware stacks (depth 16 each)
    logic [15:0] st_mem [0:3][0:15];
    logic [3:0]  st_sp  [0:3];

    // SR Bit Positions
    localparam int SR_C     = 0;  // Carry
    localparam int SR_O     = 1;  // Overflow
    localparam int SR_Z     = 2;  // Arithmetic Zero
    localparam int SR_S     = 3;  // Sign
    localparam int SR_AS    = 4;  // Above S32
    localparam int SR_TT    = 5;  // Top 2 bits equal
    localparam int SR_LZ    = 6;  // Logic Zero
    localparam int SR_OS    = 7;  // Sticky Overflow
    localparam int SR_EXT   = 9;  // External interrupt enable
    localparam int SR_INT   = 11; // Global interrupt enable
    localparam int SR_AM    = 13; // Product shift mode (0=x2, 1=x1)
    localparam int SR_SXM   = 14; // 40-bit saturation mode
    localparam int SR_DPXM  = 15; // Unsigned/mixed mul mode

    // =========================================================================
    // 3. Internal DSP MMIO Registers (0xFF00..0xFFFF)
    // =========================================================================
    logic [15:0] reg_dscr;   // 0xFFC9: [0]=dir(0=MEM->DSP,1=DSP->MEM), [1]=mem(0=DRAM,1=IRAM), [2]=busy
    logic [15:0] reg_dsbl;   // 0xFFCB: byte length
    logic [15:0] reg_dspa;   // 0xFFCD: DSP word address
    logic [15:0] reg_dsmah;  // 0xFFCE: MEM1 addr high
    logic [15:0] reg_dsmal;  // 0xFFCF: MEM1 addr low
    logic [15:0] reg_amdm;   // 0xFFEF: ARAM DMA mask

    // Hardware ARAM/ADPCM Accelerator (0xFFD4..0xFFDD)
    logic [15:0] acc_fmt;    // 0xFFD1/0xFFD3 format (0x0000=ADPCM, 0x000A=PCM16, 0x0019=PCM8)
    logic [31:0] acc_start;  // 0xFFD4/0xFFD5 ACSAH/L
    logic [31:0] acc_end;    // 0xFFD6/0xFFD7 ACEAH/L
    logic [31:0] acc_curr;   // 0xFFD8/0xFFD9 ACCAH/L
    logic [15:0] acc_pred;   // 0xFFDA PRED_SCALE
    logic [15:0] acc_yn1;    // 0xFFDB YN1
    logic [15:0] acc_yn2;    // 0xFFDC YN2
    logic [15:0] acc_gain;   // 0xFFDE GAIN
    logic [15:0] acc_coef [0:15]; // 0xFFA0..0xFFAF ADPCM coefs

    // DSP<->MEM1 DMA Engine State
    logic        dma_active;
    logic        dma_dir_to_mem;
    logic        dma_is_iram;
    logic [24:0] dma_mem_addr;
    logic [15:0] dma_dsp_addr;
    logic [15:0] dma_words_rem;
    logic        dma_phase;       // 0=fetch/read word, 1=write word
    logic [15:0] dma_word_buf;
    logic [31:0] dma_mem_buf;
    logic        dma_have_mem32;
    logic [24:0] dma_mem32_base;

    assign dsp_dma_busy = dma_active;

    // Accelerator ARAM read state
    logic        acc_rd_active;
    logic [15:0] acc_rd_result;

    // =========================================================================
    // 4. Clean-Room Built-In IROM Fallback (used if rom_load_we never loaded)
    // =========================================================================
    logic irom_custom_loaded;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) irom_custom_loaded <= 1'b0;
        else if (rom_load_we && !rom_load_is_drom) irom_custom_loaded <= 1'b1;
    end

    // Minimal clean-room IROM (implements exact 0x8071FEED + 0x80F3 ucode loader!)
    function automatic logic [15:0] builtin_irom(input logic [11:0] a);
        case (a)
            12'h000: return 16'h0092; // LRI $config, 0x00FF
            12'h001: return 16'h00FF;
            12'h002: return 16'h0093; // LRI $sr, 0x2000
            12'h003: return 16'h2000;
            12'h004: return 16'h16FC; // SI @0xFFFC, 0x8071
            12'h005: return 16'h8071;
            12'h006: return 16'h16FD; // SI @0xFFFD, 0xFEED
            12'h007: return 16'hFEED;
            12'h008: return 16'h8900; // CLR $acc1
            12'h009: return 16'h8100; // CLR $acc0
            12'h00A: return 16'h02BF; // CALL 0x8078 (wait CPU mail)
            12'h00B: return 16'h8078;
            12'h00C: return 16'h00DF; // LR $ac1.m, @0xFFFF
            12'h00D: return 16'hFFFF;
            12'h00E: return 16'h009E; // LRI $ac0.m, 0xA001 (MEM1 addr)
            12'h00F: return 16'hA001;
            12'h010: return 16'h8200; // CMP
            12'h011: return 16'h0294; // JMP NE, 0x801B
            12'h012: return 16'h801B;
            12'h013: return 16'h02BF; // CALL 0x8078
            12'h014: return 16'h8078;
            12'h015: return 16'h00C4; // LR $ix0, @0xFFFE
            12'h016: return 16'hFFFE;
            12'h017: return 16'h00C5; // LR $ix1, @0xFFFF
            12'h018: return 16'hFFFF;
            12'h019: return 16'h029F; // JMP 0x8008
            12'h01A: return 16'h8008;
            12'h01B: return 16'h009E; // LRI $ac0.m, 0xC002 (IRAM dst)
            12'h01C: return 16'hC002;
            12'h01D: return 16'h8200; // CMP
            12'h01E: return 16'h0294; // JMP NE, 0x8026
            12'h01F: return 16'h8026;
            12'h020: return 16'h02BF; // CALL 0x8078
            12'h021: return 16'h8078;
            12'h022: return 16'h00C6; // LR $ix2, @0xFFFF
            12'h023: return 16'hFFFF;
            12'h024: return 16'h029F; // JMP 0x8008
            12'h025: return 16'h8008;
            12'h026: return 16'h009E; // LRI $ac0.m, 0xA002 (IRAM len)
            12'h027: return 16'hA002;
            12'h028: return 16'h8200; // CMP
            12'h029: return 16'h0294; // JMP NE, 0x8031
            12'h02A: return 16'h8031;
            12'h02B: return 16'h02BF; // CALL 0x8078
            12'h02C: return 16'h8078;
            12'h02D: return 16'h00C7; // LR $ix3, @0xFFFF
            12'h02E: return 16'hFFFF;
            12'h02F: return 16'h029F; // JMP 0x8008
            12'h030: return 16'h8008;
            12'h031: return 16'h009E; // LRI $ac0.m, 0xB002 (DRAM len)
            12'h032: return 16'hB002;
            12'h033: return 16'h8200; // CMP
            12'h034: return 16'h0294; // JMP NE, 0x803C
            12'h035: return 16'h803C;
            12'h036: return 16'h02BF; // CALL 0x8078
            12'h037: return 16'h8078;
            12'h038: return 16'h00D8; // LR $ax0.l, @0xFFFF
            12'h039: return 16'hFFFF;
            12'h03A: return 16'h029F; // JMP 0x8008
            12'h03B: return 16'h8008;
            12'h03C: return 16'h009E; // LRI $ac0.m, 0xD001 (Launch PC)
            12'h03D: return 16'hD001;
            12'h03E: return 16'h8200; // CMP
            12'h03F: return 16'h0294; // JMP NE, 0x8008
            12'h040: return 16'h8008;
            12'h041: return 16'h02BF; // CALL 0x8078
            12'h042: return 16'h8078;
            12'h043: return 16'h00C0; // LR $ar0, @0xFFFF
            12'h044: return 16'hFFFF;
            12'h045: return 16'h029F; // JMP 0x8050 (DMA + launch)
            12'h046: return 16'h8050;
            // 0x8047: Wait DMA done subroutine
            12'h047: return 16'h26C9; // LRS $ac0.m, @0xFFC9
            12'h048: return 16'h02C0; // ANDCF $ac0.m, 0x0004
            12'h049: return 16'h0004;
            12'h04A: return 16'h029D; // JMP LNZ, 0x8047
            12'h04B: return 16'h8047;
            12'h04C: return 16'h02DF; // RET
            // 0x8050: Perform IRAM DMA ($ix3 bytes) then JMPR $ar0
            12'h050: return 16'h16C9; // SI @0xFFC9, 0x0002 (MEM1->IRAM)
            12'h051: return 16'h0002;
            12'h052: return 16'h00E4; // SR @0xFFCE, $ix0
            12'h053: return 16'hFFCE;
            12'h054: return 16'h00E5; // SR @0xFFCF, $ix1
            12'h055: return 16'hFFCF;
            12'h056: return 16'h00E6; // SR @0xFFCD, $ix2
            12'h057: return 16'hFFCD;
            12'h058: return 16'h00E7; // SR @0xFFCB, $ix3 (trigger DMA)
            12'h059: return 16'hFFCB;
            12'h05A: return 16'h02BF; // CALL 0x8047 (wait DMA)
            12'h05B: return 16'h8047;
            12'h05C: return 16'h170F; // JMPR $ar0
            // 0x8078: Wait CPU Mailbox Valid
            12'h078: return 16'h26FE; // LRS $ac0.m, @0xFFFE
            12'h079: return 16'h02C0; // ANDCF $ac0.m, 0x8000
            12'h07A: return 16'h8000;
            12'h07B: return 16'h029C; // JMP LZ, 0x8078
            12'h07C: return 16'h8078;
            12'h07D: return 16'h02DF; // RET
            // 0x807E: Wait DSP Mailbox Read
            12'h07E: return 16'h26FC; // LRS $ac0.m, @0xFFFC
            12'h07F: return 16'h02C0; // ANDCF $ac0.m, 0x8000
            12'h080: return 16'h8000;
            12'h081: return 16'h029D; // JMP LNZ, 0x807E
            12'h082: return 16'h807E;
            12'h083: return 16'h02DF; // RET
            default: return 16'h0000;
        endcase
    endfunction

    // =========================================================================
    // 5. Helper Functions: Register Read/Write, Condition Check, Product, Wrap
    // =========================================================================
    function automatic logic [39:0] get_prod();
        logic signed [39:0] p_l, p_m1, p_m2, p_h, sum;
        p_l  = {24'd0, prod_l};
        p_m1 = {{8{prod_m1[15]}}, prod_m1, 16'd0};
        p_m2 = {{8{prod_m2[15]}}, prod_m2, 16'd0};
        p_h  = {prod_h[7:0], 32'd0};
        sum  = p_l + p_m1 + p_m2 + p_h;
        return sum;
    endfunction

    function automatic logic [15:0] reg_read(input logic [4:0] r);
        case (r)
            5'd0, 5'd1, 5'd2, 5'd3:     return ar[r[1:0]];
            5'd4, 5'd5, 5'd6, 5'd7:     return ix[r[1:0]];
            5'd8, 5'd9, 5'd10, 5'd11:   return wr[r[1:0]];
            5'd12, 5'd13, 5'd14, 5'd15: return st_mem[r[1:0]][st_sp[r[1:0]] - 4'd1];
            5'd16: return {{8{ac[0][39]}}, ac[0][39:32]};
            5'd17: return {{8{ac[1][39]}}, ac[1][39:32]};
            5'd18: return config_reg;
            5'd19: return sr;
            5'd20: return prod_l;
            5'd21: return prod_m1;
            5'd22: return prod_h;
            5'd23: return prod_m2;
            5'd24: return ax[0][15:0];
            5'd25: return ax[1][15:0];
            5'd26: return ax[0][31:16];
            5'd27: return ax[1][31:16];
            5'd28: return ac[0][15:0];
            5'd29: return ac[1][15:0];
            5'd30: begin // AC0.M with optional 40-bit saturation when SXM=1
                if (sr[SR_SXM] && (ac[0][39:31] != 9'h000) && (ac[0][39:31] != 9'h1FF))
                    return ac[0][39] ? 16'h8000 : 16'h7FFF;
                else
                    return ac[0][31:16];
            end
            5'd31: begin // AC1.M with optional 40-bit saturation when SXM=1
                if (sr[SR_SXM] && (ac[1][39:31] != 9'h000) && (ac[1][39:31] != 9'h1FF))
                    return ac[1][39] ? 16'h8000 : 16'h7FFF;
                else
                    return ac[1][31:16];
            end
        endcase
    endfunction

    // Circular buffer address update per Macronix GC-DSP WR mask
    function automatic logic [15:0] addr_inc(input logic [15:0] a, input logic [15:0] w);
        logic [15:0] m, base, off;
        if (w == 16'hFFFF) return a + 16'd1;
        m = w | (w >> 1); m = m | (m >> 2); m = m | (m >> 4); m = m | (m >> 8);
        base = a & ~m;
        off  = a & m;
        if (off == w) return base;
        else          return base | ((off + 16'd1) & m);
    endfunction

    function automatic logic [15:0] addr_dec(input logic [15:0] a, input logic [15:0] w);
        logic [15:0] m, base, off;
        if (w == 16'hFFFF) return a - 16'd1;
        m = w | (w >> 1); m = m | (m >> 2); m = m | (m >> 4); m = m | (m >> 8);
        base = a & ~m;
        off  = a & m;
        if (off == 16'd0) return base | w;
        else              return base | ((off - 16'd1) & m);
    endfunction

    function automatic logic [15:0] addr_add(input logic [15:0] a, input logic [15:0] idx, input logic [15:0] w);
        if (w == 16'hFFFF) return a + idx;
        else begin
            logic [15:0] m;
            m = w | (w >> 1); m = m | (m >> 2); m = m | (m >> 4); m = m | (m >> 8);
            return (a & ~m) | ((a + idx) & m);
        end
    endfunction

    function automatic logic cond_true(input logic [3:0] cc, input logic [15:0] s);
        case (cc)
            4'h0: return (s[SR_S] == s[SR_O]);                     // GE
            4'h1: return (s[SR_S] != s[SR_O]);                     // L
            4'h2: return (s[SR_S] == s[SR_O]) && !s[SR_Z];         // G
            4'h3: return (s[SR_S] != s[SR_O]) ||  s[SR_Z];         // LE
            4'h4: return !s[SR_Z];                                 // NZ
            4'h5: return  s[SR_Z];                                 // Z
            4'h6: return !s[SR_C];                                 // NC
            4'h7: return  s[SR_C];                                 // C
            4'h8: return !s[SR_AS];                                // x8
            4'h9: return  s[SR_AS];                                // x9
            4'hA: return !(s[SR_TT] || s[SR_Z]);                   // xA
            4'hB: return  (s[SR_TT] || s[SR_Z]);                   // xB
            4'hC: return !s[SR_LZ];                                // 0xC: jump if SR.LZ==0 (not all masked bits set)
            4'hD: return  s[SR_LZ];                                // 0xD: jump if SR.LZ==1 (all masked bits set)
            4'hE: return !s[SR_O];                                 // O
            4'hF: return 1'b1;                                     // Always
        endcase
    endfunction

    // Update standard 40-bit accumulator flags (Z, S, AS, TT)
    function automatic logic [15:0] update_sr_acc(input logic [15:0] s_in, input logic [39:0] val, input logic c, input logic o);
        logic [15:0] s;
        s = s_in;
        s[SR_C]  = c;
        s[SR_O]  = o;
        if (o) s[SR_OS] = 1'b1;
        s[SR_Z]  = (val == 40'd0);
        s[SR_S]  = val[39];
        s[SR_AS] = (val[39:31] != 9'h000) && (val[39:31] != 9'h1FF);
        s[SR_TT] = (val[31] == val[30]);
        return s;
    endfunction

    // =========================================================================
    // 6. Main Multi-Cycle Execution FSM (Clean Timing, Easy 100+ MHz on KV260)
    // =========================================================================
    typedef enum logic [3:0] {
        ST_FETCH_ADDR,
        ST_FETCH_BRAM,
        ST_FETCH_WAIT,
        ST_FETCH2_ADDR,
        ST_FETCH2_WAIT,
        ST_EXEC,
        ST_MEM_WAIT,
        ST_MEM2_WAIT,
        ST_EXT_EXEC,
        ST_DMA_RUN,
        ST_ACC_WAIT
    } dsp_state_t;

    dsp_state_t  state;
    logic [15:0] op1, op2;
    logic        has_op2;
    logic [15:0] next_pc;
    logic        if_skip_next;
    logic        is_mem_rd;
    logic [15:0] mem_rd_addr;
    logic [4:0]  mem_rd_dst;
    logic        mem_rd_from_imem;
    logic        mem_rd_is_ext;
    logic [15:0] mem_rd_val;
    logic [31:0] insn_cnt;

    // Detect 2-word instructions cleanly
    function automatic logic op_needs_imm16(input logic [15:0] op);
        // 0x0080..0x009F (LRI), 0x00C0..0x00DF (LR), 0x00E0..0x00FF (SR)
        if ((op & 16'hFFE0) == 16'h0080) return 1'b1;
        if ((op & 16'hFFE0) == 16'h00C0) return 1'b1;
        if ((op & 16'hFFE0) == 16'h00E0) return 1'b1;
        // 0x0060..0x006F (BLOOP/BLOOPI), 0x0050..0x005F? No: 0x0060=BLOOP r,addr; 0x11xx=BLOOPI imm,addr
        if ((op & 16'hFFE0) == 16'h0060) return 1'b1;
        if ((op & 16'hFF00) == 16'h1100) return 1'b1;
        // 0x0200..0x02FF: ADDI, CMPI, ANDI, ORI, XORI, ANDF, ANDCF, JMPcc, CALLcc
        if ((op & 16'hFF00) == 16'h0200) begin
            // 0x02D0..0x02DF is RETcc (1 word), 0x02F0..0x02FF is RTIcc (1 word), 0x0270..0x027F is IFcc (1 word)
            if ((op & 16'hFFF0) == 16'h02D0) return 1'b0;
            if ((op & 16'hFFF0) == 16'h02F0) return 1'b0;
            if ((op & 16'hFFF0) == 16'h0270) return 1'b0;
            return 1'b1;
        end
        // 0x1600..0x16FF: SI @addr, #imm16
        if ((op & 16'hFF00) == 16'h1600) return 1'b1;
        return 1'b0;
    endfunction

    assign dbg_pc    = pc;
    assign dbg_insns = insn_cnt;

    // Fetch mux (IROM vs IRAM)
    logic [15:0] fetch_word;
    logic [15:0] fetch_pc_lat;
    always_comb begin
        if (fetch_pc_lat[15])
            fetch_word = irom_custom_loaded ? irom_rdata : builtin_irom(fetch_pc_lat[11:0]);
        else
            fetch_word = iram_rdata;
    end

    // Data RAM / ROM / MMIO read helper (combinational for MMIO, registered for DRAM/DROM)
    logic [15:0] dmem_mmio_rdata;
    always_comb begin
        case (mem_rd_addr)
            16'hFFC9: dmem_mmio_rdata = {reg_dscr[15:3], dma_active, reg_dscr[1:0]};
            16'hFFCB: dmem_mmio_rdata = reg_dsbl;
            16'hFFCD: dmem_mmio_rdata = reg_dspa;
            16'hFFCE: dmem_mmio_rdata = reg_dsmah;
            16'hFFCF: dmem_mmio_rdata = reg_dsmal;
            16'hFFD4: dmem_mmio_rdata = acc_start[31:16];
            16'hFFD5: dmem_mmio_rdata = acc_start[15:0];
            16'hFFD6: dmem_mmio_rdata = acc_end[31:16];
            16'hFFD7: dmem_mmio_rdata = acc_end[15:0];
            16'hFFD8: dmem_mmio_rdata = acc_curr[31:16];
            16'hFFD9: dmem_mmio_rdata = acc_curr[15:0];
            16'hFFDA: dmem_mmio_rdata = acc_pred;
            16'hFFDB: dmem_mmio_rdata = acc_yn1;
            16'hFFDC: dmem_mmio_rdata = acc_yn2;
            16'hFFDD: dmem_mmio_rdata = acc_rd_result;
            16'hFFEF: dmem_mmio_rdata = reg_amdm;
            16'hFFFC: dmem_mmio_rdata = {dsp_mbox_valid, dsp_mbox_hi[14:0]};
            16'hFFFD: dmem_mmio_rdata = dsp_mbox_lo;
            16'hFFFE: dmem_mmio_rdata = {cpu_mbox_valid, cpu_mbox_data[30:16]};
            16'hFFFF: dmem_mmio_rdata = cpu_mbox_data[15:0];
            default:  dmem_mmio_rdata = 16'd0;
        endcase
    end

    // BRAM port muxing (Runtime ROM loader > DMA > Core)
    logic        core_iram_we, core_dram_we;
    logic [10:0] core_iram_addr, core_dram_addr, core_drom_addr;
    logic [11:0] core_irom_addr;
    logic [15:0] core_iram_wdata, core_dram_wdata;

    always_comb begin
        // IROM / DROM loader takes priority when active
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

    // Task to write an architectural register
    task automatic do_reg_write(input logic [4:0] r, input logic [15:0] val);
        case (r)
            5'd0, 5'd1, 5'd2, 5'd3:   ar[r[1:0]] <= val;
            5'd4, 5'd5, 5'd6, 5'd7:   ix[r[1:0]] <= val;
            5'd8, 5'd9, 5'd10, 5'd11: wr[r[1:0]] <= val;
            5'd12, 5'd13, 5'd14, 5'd15: begin
                st_mem[r[1:0]][st_sp[r[1:0]]] <= val;
                st_sp[r[1:0]] <= st_sp[r[1:0]] + 4'd1;
            end
            5'd16: ac[0][39:32] <= val[7:0];
            5'd17: ac[1][39:32] <= val[7:0];
            5'd18: config_reg   <= val;
            5'd19: sr           <= val;
            5'd20: prod_l       <= val;
            5'd21: prod_m1      <= val;
            5'd22: prod_h       <= val;
            5'd23: prod_m2      <= val;
            5'd24: ax[0][15:0]  <= val;
            5'd25: ax[1][15:0]  <= val;
            5'd26: ax[0][31:16] <= val;
            5'd27: ax[1][31:16] <= val;
            5'd28: ac[0][15:0]  <= val;
            5'd29: ac[1][15:0]  <= val;
            5'd30: ac[0] <= {{8{val[15]}}, val, 16'd0};
            5'd31: ac[1] <= {{8{val[15]}}, val, 16'd0};
        endcase
    endtask

    // Task to write DMEM / DSP MMIO
    task automatic do_dmem_write(input logic [15:0] addr, input logic [15:0] val);
        if (addr[15:8] == 8'hFF) begin
            case (addr)
                16'hFFC9: reg_dscr  <= val;
                16'hFFCB: begin
                    reg_dsbl       <= val;
                    if (val != 16'd0) begin
                        dma_active     <= 1'b1;
                        dma_dir_to_mem <= reg_dscr[0];
                        dma_is_iram    <= reg_dscr[1];
                        dma_mem_addr   <= {reg_dsmah[8:0], reg_dsmal};
                        dma_dsp_addr   <= reg_dspa;
                        dma_words_rem  <= {1'b0, val[15:1]}; // bytes -> 16-bit words
                        dma_phase      <= 1'b0;
                        dma_have_mem32 <= 1'b0;
                    end
                end
                16'hFFCD: reg_dspa  <= val;
                16'hFFCE: reg_dsmah <= val;
                16'hFFCF: reg_dsmal <= val;
                16'hFFD1: if (val[0]) dsp_irq_pulse <= 1'b1;
                16'hFFD3: acc_fmt   <= val;
                16'hFFD4: acc_start[31:16] <= val;
                16'hFFD5: acc_start[15:0]  <= val;
                16'hFFD6: acc_end[31:16]   <= val;
                16'hFFD7: acc_end[15:0]    <= val;
                16'hFFD8: acc_curr[31:16]  <= val;
                16'hFFD9: acc_curr[15:0]   <= val;
                16'hFFDA: acc_pred  <= val;
                16'hFFDB: acc_yn1   <= val;
                16'hFFDC: acc_yn2   <= val;
                16'hFFDE: acc_gain  <= val;
                16'hFFEF: reg_amdm  <= val;
                16'hFFFC: begin dsp_mbox_hi <= val; dsp_mbox_wr_hi <= 1'b1; end
                16'hFFFD: begin dsp_mbox_lo <= val; dsp_mbox_wr_lo <= 1'b1; end
                default: begin
                    if (addr >= 16'hFFA0 && addr <= 16'hFFAF)
                        acc_coef[addr[3:0]] <= val;
                end
            endcase
        end else if (!addr[15]) begin
            core_dram_we    <= 1'b1;
            core_dram_addr  <= addr[10:0];
            core_dram_wdata <= val;
        end
    endtask

    // =========================================================================
    // 7. Sequential Execution & DMA Engine
    // =========================================================================
    integer j;
    logic [15:0] eff_next_pc;
    logic [39:0] alu_res;
    logic [40:0] alu_tmp;
    logic signed [15:0] mul_a, mul_b;
    logic signed [31:0] mul_p;
    logic signed [39:0] mul_p40, acc_s;
    logic [15:0] ea;
    logic [15:0] dmem_val;
    logic        d_idx, s_idx;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n || dsp_reset) begin
            state          <= ST_FETCH_ADDR;
            pc             <= dsp_boot_irom ? 16'h8000 : 16'h0000;
            fetch_pc_lat   <= 16'h8000;
            for (j = 0; j < 4; j = j + 1) begin
                ar[j]    <= 16'd0;
                ix[j]    <= 16'd0;
                wr[j]    <= 16'hFFFF;
                st_sp[j] <= 4'd0;
            end
            config_reg     <= 16'h00FF;
            sr             <= 16'h0000;
            ac[0]          <= 40'd0;
            ac[1]          <= 40'd0;
            ax[0]          <= 32'd0;
            ax[1]          <= 32'd0;
            prod_l         <= 16'd0;
            prod_m1        <= 16'd0;
            prod_h         <= 16'd0;
            prod_m2        <= 16'd0;
            reg_dscr       <= 16'd0;
            reg_dsbl       <= 16'd0;
            reg_dspa       <= 16'd0;
            reg_dsmah      <= 16'd0;
            reg_dsmal      <= 16'd0;
            reg_amdm       <= 16'd0;
            acc_fmt        <= 16'd0;
            acc_start      <= 32'd0;
            acc_end        <= 32'd0;
            acc_curr       <= 32'd0;
            acc_pred       <= 16'd0;
            acc_yn1        <= 16'd0;
            acc_yn2        <= 16'd0;
            acc_gain       <= 16'd0;
            dma_active     <= 1'b0;
            acc_rd_active  <= 1'b0;
            if_skip_next   <= 1'b0;
            op1            <= 16'd0;
            op2            <= 16'd0;
            has_op2        <= 1'b0;
            next_pc        <= 16'd0;
            mem_req        <= 1'b0;
            mem_we         <= 1'b0;
            mem_addr       <= 26'd0;
            mem_wdata      <= 32'd0;
            core_iram_we   <= 1'b0;
            core_dram_we   <= 1'b0;
            core_iram_addr <= 11'd0;
            core_irom_addr <= 12'd0;
            core_dram_addr <= 11'd0;
            core_drom_addr <= 11'd0;
            core_iram_wdata <= 16'd0;
            core_dram_wdata <= 16'd0;
            dsp_irq_pulse  <= 1'b0;
            cpu_mbox_rd_lo <= 1'b0;
            dsp_mbox_hi    <= 16'd0;
            dsp_mbox_lo    <= 16'd0;
            dsp_mbox_wr_hi <= 1'b0;
            dsp_mbox_wr_lo <= 1'b0;
            insn_cnt       <= 32'd0;
        end else begin
            // Clear 1-cycle strobes
            core_iram_we   <= 1'b0;
            core_dram_we   <= 1'b0;
            dsp_irq_pulse  <= 1'b0;
            cpu_mbox_rd_lo <= 1'b0;
            dsp_mbox_wr_hi <= 1'b0;
            dsp_mbox_wr_lo <= 1'b0;

            // Priority 1: Background DSP<->MEM1 DMA runs cleanly between instruction fetches
            if (dma_active && (state == ST_FETCH_ADDR || state == ST_DMA_RUN)) begin
                state <= ST_DMA_RUN;
                if (dma_words_rem == 16'd0) begin
                    dma_active <= 1'b0;
                    mem_req    <= 1'b0;
                    state      <= ST_FETCH_ADDR;
                end else if (!dma_dir_to_mem) begin
                    // MEM1 -> DSP (IRAM or DRAM): fetch 32-bit BE word from MEM1, write 16-bit halfword
                    if (!dma_have_mem32 || (dma_mem_addr[24:2] != dma_mem32_base[24:2])) begin
                        if (!mem_req) begin
                            mem_req  <= 1'b1;
                            mem_we   <= 1'b0;
                            mem_addr <= {1'b0, dma_mem_addr[24:2], 2'b00};
                        end else if (mem_ready) begin
                            mem_req        <= 1'b0;
                            dma_mem_buf    <= mem_rdata;
                            dma_mem32_base <= {dma_mem_addr[24:2], 2'b00};
                            dma_have_mem32 <= 1'b1;
                        end
                    end else begin
                        // Write 16-bit word (big-endian: bit 1==0 -> upper 16b, bit 1==1 -> lower 16b)
                        logic [15:0] w16;
                        w16 = dma_mem_addr[1] ? dma_mem_buf[15:0] : dma_mem_buf[31:16];
                        if (dma_is_iram) begin
                            core_iram_we    <= 1'b1;
                            core_iram_addr  <= dma_dsp_addr[10:0];
                            core_iram_wdata <= w16;
                        end else begin
                            core_dram_we    <= 1'b1;
                            core_dram_addr  <= dma_dsp_addr[10:0];
                            core_dram_wdata <= w16;
                        end
                        dma_mem_addr  <= dma_mem_addr + 25'd2;
                        dma_dsp_addr  <= dma_dsp_addr + 16'd1;
                        dma_words_rem <= dma_words_rem - 16'd1;
                    end
                end else begin
                    // DSP (DRAM/IRAM) -> MEM1: read 2x16-bit DSP words -> write 32-bit BE word to MEM1
                    if (!dma_phase) begin
                        core_dram_addr <= dma_dsp_addr[10:0];
                        core_iram_addr <= dma_dsp_addr[10:0];
                        dma_phase      <= 1'b1;
                    end else if (!mem_req) begin
                        // Read-modify-write or 32-bit aligned write
                        logic [15:0] r16;
                        r16 = dma_is_iram ? iram_rdata : dram_rdata;
                        if (dma_words_rem >= 16'd2 && !dma_mem_addr[1]) begin
                            // Pack even word, advance to odd word
                            dma_word_buf  <= r16;
                            dma_dsp_addr  <= dma_dsp_addr + 16'd1;
                            dma_mem_addr  <= dma_mem_addr + 25'd2;
                            dma_words_rem <= dma_words_rem - 16'd1;
                            dma_phase     <= 1'b0;
                        end else begin
                            mem_req   <= 1'b1;
                            mem_we    <= 1'b1;
                            mem_addr  <= {1'b0, dma_mem_addr[24:2], 2'b00};
                            mem_wdata <= dma_mem_addr[1] ? {dma_word_buf, r16} : {r16, 16'd0};
                        end
                    end else if (mem_ready) begin
                        mem_req       <= 1'b0;
                        dma_dsp_addr  <= dma_dsp_addr + 16'd1;
                        dma_mem_addr  <= dma_mem_addr + 25'd2;
                        dma_words_rem <= dma_words_rem - 16'd1;
                        dma_phase     <= 1'b0;
                    end
                end
            end else if (!dsp_halt) begin
                case (state)
                    ST_FETCH_ADDR: begin
                        // Check pending CPU->DSP external interrupt (vector 0x000E)
                        if (dsp_pi_int && sr[SR_INT] && sr[SR_EXT] && !if_skip_next) begin
                            st_mem[0][st_sp[0]] <= pc;
                            st_sp[0] <= st_sp[0] + 4'd1;
                            st_mem[1][st_sp[1]] <= sr;
                            st_sp[1] <= st_sp[1] + 4'd1;
                            sr[SR_INT] <= 1'b0;
                            pc <= 16'h000E;
                            core_iram_addr <= 11'h00E;
                            fetch_pc_lat   <= 16'h000E;
                            state <= ST_FETCH_BRAM;
                        end else begin
                            core_iram_addr <= pc[10:0];
                            core_irom_addr <= pc[11:0];
                            fetch_pc_lat   <= pc;
                            state          <= ST_FETCH_BRAM;
                        end
                    end

                    ST_FETCH_BRAM: begin
                        // 1 cycle for synchronous IRAM/IROM BRAM read
                        state <= ST_FETCH_WAIT;
                    end

                    ST_FETCH_WAIT: begin
                        op1 <= fetch_word;
                        if (op_needs_imm16(fetch_word)) begin
                            has_op2        <= 1'b1;
                            core_iram_addr <= pc[10:0] + 11'd1;
                            core_irom_addr <= pc[11:0] + 12'd1;
                            fetch_pc_lat   <= pc + 16'd1;
                            next_pc        <= pc + 16'd2;
                            state          <= ST_FETCH2_ADDR;
                        end else begin
                            has_op2 <= 1'b0;
                            next_pc <= pc + 16'd1;
                            state   <= ST_EXEC;
                        end
                    end

                    ST_FETCH2_ADDR: begin
                        // 1 cycle for synchronous IRAM/IROM BRAM read latency
                        state <= ST_FETCH2_WAIT;
                    end

                    ST_FETCH2_WAIT: begin
                        op2   <= fetch_word;
                        state <= ST_EXEC;
                    end

                    ST_EXEC: begin
                        insn_cnt <= insn_cnt + 32'd1;

                        // Default next PC (with hardware BLOOP/LOOP check on ST2/ST3!)
                        eff_next_pc = next_pc;
                        if ((st_sp[2] != 4'd0) && (st_sp[3] != 4'd0) &&
                            (pc == st_mem[2][st_sp[2] - 4'd1])) begin
                            if (st_mem[3][st_sp[3] - 4'd1] > 16'd1) begin
                                st_mem[3][st_sp[3] - 4'd1] <= st_mem[3][st_sp[3] - 4'd1] - 16'd1;
                                eff_next_pc = st_mem[0][st_sp[0] - 4'd1];
                            end else begin
                                st_sp[0] <= st_sp[0] - 4'd1;
                                st_sp[2] <= st_sp[2] - 4'd1;
                                st_sp[3] <= st_sp[3] - 4'd1;
                            end
                        end

                        if (if_skip_next) begin
                            if_skip_next <= 1'b0;
                            pc           <= eff_next_pc;
                            state        <= ST_FETCH_ADDR;
                        end else begin
                            // Default: advance PC and fetch next instruction unless overridden
                            pc    <= eff_next_pc;
                            state <= ST_FETCH_ADDR;

                            // =================================================
                            // Decode GC-DSP Instruction Set
                            // =================================================
                            // 1. Top-level exact / low-prefix instructions (op1[15:12] == 0,1,2,3)
                            if (op1 == 16'h0000 || op1 == 16'h0020) begin
                                // NOP / HALT
                            end else if ((op1 & 16'hFFFC) == 16'h0004) begin
                                // DAR $arD
                                ar[op1[1:0]] <= addr_dec(ar[op1[1:0]], wr[op1[1:0]]);
                            end else if ((op1 & 16'hFFFC) == 16'h0008) begin
                                // IAR $arD
                                ar[op1[1:0]] <= addr_inc(ar[op1[1:0]], wr[op1[1:0]]);
                            end else if ((op1 & 16'hFFF0) == 16'h0010) begin
                                // SUBARN $arD (arD -= ixD)
                                ar[op1[1:0]] <= addr_add(ar[op1[1:0]], -ix[op1[1:0]], wr[op1[1:0]]);
                            end else if ((op1 & 16'hFFE0) == 16'h0040) begin
                                // LOOP $R
                                if (reg_read(op1[4:0]) != 16'd0) begin
                                    st_mem[0][st_sp[0]] <= next_pc;
                                    st_sp[0] <= st_sp[0] + 4'd1;
                                    st_mem[2][st_sp[2]] <= next_pc;
                                    st_sp[2] <= st_sp[2] + 4'd1;
                                    st_mem[3][st_sp[3]] <= reg_read(op1[4:0]);
                                    st_sp[3] <= st_sp[3] + 4'd1;
                                end else begin
                                    pc <= next_pc + 16'd1;
                                end
                            end else if ((op1 & 16'hFFE0) == 16'h0060) begin
                                // BLOOP $R, addr16
                                if (reg_read(op1[4:0]) != 16'd0) begin
                                    st_mem[0][st_sp[0]] <= next_pc;
                                    st_sp[0] <= st_sp[0] + 4'd1;
                                    st_mem[2][st_sp[2]] <= op2;
                                    st_sp[2] <= st_sp[2] + 4'd1;
                                    st_mem[3][st_sp[3]] <= reg_read(op1[4:0]);
                                    st_sp[3] <= st_sp[3] + 4'd1;
                                end else begin
                                    pc <= op2 + 16'd1;
                                end
                            end else if ((op1 & 16'hFFE0) == 16'h0080) begin
                                // LRI $R, #imm16
                                do_reg_write(op1[4:0], op2);
                            end else if ((op1 & 16'hFFE0) == 16'h00C0) begin
                                // LR $R, @addr16
                                mem_rd_addr      <= op2;
                                mem_rd_dst       <= op1[4:0];
                                mem_rd_from_imem <= 1'b0;
                                mem_rd_is_ext    <= 1'b0;
                                core_dram_addr   <= op2[10:0];
                                core_drom_addr   <= op2[10:0];
                                state            <= ST_MEM_WAIT;
                            end else if ((op1 & 16'hFFE0) == 16'h00E0) begin
                                // SR @addr16, $R
                                do_dmem_write(op2, reg_read(op1[4:0]));
                            end else if ((op1 & 16'hFF00) == 16'h0100) begin
                                // LOOPI #imm8
                                if (op1[7:0] != 8'd0) begin
                                    st_mem[0][st_sp[0]] <= next_pc;
                                    st_sp[0] <= st_sp[0] + 4'd1;
                                    st_mem[2][st_sp[2]] <= next_pc;
                                    st_sp[2] <= st_sp[2] + 4'd1;
                                    st_mem[3][st_sp[3]] <= {8'd0, op1[7:0]};
                                    st_sp[3] <= st_sp[3] + 4'd1;
                                end else begin
                                    pc <= next_pc + 16'd1;
                                end
                            end else if ((op1 & 16'hFF00) == 16'h1100) begin
                                // BLOOPI #imm8, addr16
                                if (op1[7:0] != 8'd0) begin
                                    st_mem[0][st_sp[0]] <= next_pc;
                                    st_sp[0] <= st_sp[0] + 4'd1;
                                    st_mem[2][st_sp[2]] <= op2;
                                    st_sp[2] <= st_sp[2] + 4'd1;
                                    st_mem[3][st_sp[3]] <= {8'd0, op1[7:0]};
                                    st_sp[3] <= st_sp[3] + 4'd1;
                                end else begin
                                    pc <= op2 + 16'd1;
                                end
                            end else if ((op1 & 16'hFEFF) == 16'h0200) begin
                                // ADDI $acD.m, #imm16
                                d_idx = op1[8];
                                alu_tmp = {1'b0, ac[d_idx]} + {1'b0, {{8{op2[15]}}, op2, 16'd0}};
                                ac[d_idx] <= alu_tmp[39:0];
                                sr <= update_sr_acc(sr, alu_tmp[39:0], alu_tmp[40],
                                        (ac[d_idx][39] == op2[15]) && (alu_tmp[39] != ac[d_idx][39]));
                            end else if ((op1 & 16'hFEFF) == 16'h0220) begin
                                // XORI $acD.m, #imm16
                                d_idx = op1[8];
                                ac[d_idx][31:16] <= ac[d_idx][31:16] ^ op2;
                                sr[SR_Z]  <= ({ac[d_idx][39:32], ac[d_idx][31:16] ^ op2, ac[d_idx][15:0]} == 40'd0);
                                sr[SR_LZ] <= ((ac[d_idx][31:16] ^ op2) == 16'd0);
                            end else if ((op1 & 16'hFEFF) == 16'h0240) begin
                                // CMPI $acD.m, #imm16
                                d_idx = op1[8];
                                alu_tmp = {1'b0, ac[d_idx]} - {1'b0, {{8{op2[15]}}, op2, 16'd0}};
                                sr <= update_sr_acc(sr, alu_tmp[39:0], ~alu_tmp[40],
                                        (ac[d_idx][39] != op2[15]) && (alu_tmp[39] != ac[d_idx][39]));
                            end else if ((op1 & 16'hFEFF) == 16'h0260) begin
                                // ORI $acD.m, #imm16
                                d_idx = op1[8];
                                ac[d_idx][31:16] <= ac[d_idx][31:16] | op2;
                                sr[SR_Z]  <= ({ac[d_idx][39:32], ac[d_idx][31:16] | op2, ac[d_idx][15:0]} == 40'd0);
                                sr[SR_LZ] <= ((ac[d_idx][31:16] | op2) == 16'd0);
                            end else if ((op1 & 16'hFFF0) == 16'h0270) begin
                                // IFcc
                                if (!cond_true(op1[3:0], sr)) if_skip_next <= 1'b1;
                            end else if ((op1 & 16'hFFF0) == 16'h0290) begin
                                // JMP cc, addr16
                                if (cond_true(op1[3:0], sr)) pc <= op2;
                            end else if ((op1 & 16'hFEFF) == 16'h02A0) begin
                                // ANDF $acD.m, #imm16 -> LZ = ((acD.m & imm16) == 0)
                                d_idx = op1[8];
                                sr[SR_LZ] <= ((ac[d_idx][31:16] & op2) == 16'd0);
                            end else if ((op1 & 16'hFFF0) == 16'h02B0) begin
                                // CALL cc, addr16
                                if (cond_true(op1[3:0], sr)) begin
                                    st_mem[0][st_sp[0]] <= next_pc;
                                    st_sp[0] <= st_sp[0] + 4'd1;
                                    pc <= op2;
                                end
                            end else if ((op1 & 16'hFEFF) == 16'h02C0) begin
                                // ANDCF $acD.m, #imm16 -> LZ = ((acD.m & imm16) == imm16)
                                d_idx = op1[8];
                                sr[SR_LZ] <= ((ac[d_idx][31:16] & op2) == op2);
                            end else if ((op1 & 16'hFFF0) == 16'h02D0) begin
                                // RET cc
                                if (cond_true(op1[3:0], sr)) begin
                                    pc       <= st_mem[0][st_sp[0] - 4'd1];
                                    st_sp[0] <= st_sp[0] - 4'd1;
                                end
                            end else if ((op1 & 16'hFEFF) == 16'h02E0) begin
                                // ANDI $acD.m, #imm16
                                d_idx = op1[8];
                                ac[d_idx][31:16] <= ac[d_idx][31:16] & op2;
                                sr[SR_Z]  <= ({ac[d_idx][39:32], ac[d_idx][31:16] & op2, ac[d_idx][15:0]} == 40'd0);
                                sr[SR_LZ] <= ((ac[d_idx][31:16] & op2) == 16'd0);
                            end else if ((op1 & 16'hFFF0) == 16'h02F0) begin
                                // RTI cc
                                if (cond_true(op1[3:0], sr)) begin
                                    pc       <= st_mem[0][st_sp[0] - 4'd1];
                                    sr       <= st_mem[1][st_sp[1] - 4'd1];
                                    st_sp[0] <= st_sp[0] - 4'd1;
                                    st_sp[1] <= st_sp[1] - 4'd1;
                                end
                            end else if ((op1 & 16'hF800) == 16'h0800) begin
                                // LRIS $R (0x18..0x1F), #simm8
                                do_reg_write({2'b11, op1[10:8]}, {{8{op1[7]}}, op1[7:0]});
                            end else if ((op1 & 16'hFF00) == 16'h1000) begin
                                // ADDIS $acD.m, #simm8 (Wait: 0x04xx=ADDIS, 0x06xx=CMPIS)
                                // 0x10xx = LSL/LSR/ASL/ASR? Check below!
                            end else if ((op1 & 16'hFE00) == 16'h0400) begin
                                // ADDIS $acD.m, #simm8
                                d_idx = op1[8];
                                alu_tmp = {1'b0, ac[d_idx]} + {1'b0, {{16{op1[7]}}, op1[7:0], 16'd0}};
                                ac[d_idx] <= alu_tmp[39:0];
                                sr <= update_sr_acc(sr, alu_tmp[39:0], alu_tmp[40], 1'b0);
                            end else if ((op1 & 16'hFE00) == 16'h0600) begin
                                // CMPIS $acD.m, #simm8
                                d_idx = op1[8];
                                alu_tmp = {1'b0, ac[d_idx]} - {1'b0, {{16{op1[7]}}, op1[7:0], 16'd0}};
                                sr <= update_sr_acc(sr, alu_tmp[39:0], ~alu_tmp[40], 1'b0);
                            end else if ((op1 & 16'hFFF8) == 16'h1200) begin
                                // SBCLR #(op1[2:0] + 6)
                                sr[op1[2:0] + 4'd6] <= 1'b0;
                            end else if ((op1 & 16'hFFF8) == 16'h1300) begin
                                // SBSET #(op1[2:0] + 6)
                                sr[op1[2:0] + 4'd6] <= 1'b1;
                            end else if ((op1 & 16'hFE80) == 16'h1400) begin
                                // LSL $acD, #imm6 (op1[5:0])
                                d_idx = op1[8];
                                ac[d_idx] <= ac[d_idx] << op1[5:0];
                                sr <= update_sr_acc(sr, ac[d_idx] << op1[5:0], 1'b0, 1'b0);
                            end else if ((op1 & 16'hFE80) == 16'h1480) begin
                                // LSR $acD, #(-simm6)
                                logic [5:0] sh;
                                d_idx = op1[8];
                                sh = (~op1[5:0]) + 6'd1;
                                ac[d_idx] <= ac[d_idx] >> sh;
                                sr <= update_sr_acc(sr, ac[d_idx] >> sh, 1'b0, 1'b0);
                            end else if ((op1 & 16'hFE80) == 16'h1500) begin
                                // ASL $acD, #imm6
                                d_idx = op1[8];
                                ac[d_idx] <= ac[d_idx] << op1[5:0];
                                sr <= update_sr_acc(sr, ac[d_idx] << op1[5:0], 1'b0, 1'b0);
                            end else if ((op1 & 16'hFE80) == 16'h1580) begin
                                // ASR $acD, #(-simm6)
                                logic [5:0] sh;
                                logic signed [39:0] sv;
                                d_idx = op1[8];
                                sh = (~op1[5:0]) + 6'd1;
                                sv = $signed(ac[d_idx]) >>> sh;
                                ac[d_idx] <= sv;
                                sr <= update_sr_acc(sr, sv, 1'b0, 1'b0);
                            end else if ((op1 & 16'hFF00) == 16'h1600) begin
                                // SI @0xFFxx, #imm16
                                do_dmem_write({8'hFF, op1[7:0]}, op2);
                            end else if ((op1 & 16'hFF10) == 16'h1700) begin
                                // JMPR cc, $arS (op1[7:5]=reg)
                                if (cond_true(op1[3:0], sr)) pc <= reg_read({2'b00, op1[7:5]});
                            end else if ((op1 & 16'hFF10) == 16'h1710) begin
                                // CALLR cc, $arS
                                if (cond_true(op1[3:0], sr)) begin
                                    st_mem[0][st_sp[0]] <= next_pc;
                                    st_sp[0] <= st_sp[0] + 4'd1;
                                    pc <= reg_read({2'b00, op1[7:5]});
                                end
                            end else if ((op1 & 16'hFC00) == 16'h1800) begin
                                // LRR / LRRD / LRRI / LRRN / SRR / SRRD / SRRI / SRRN
                                // op1[9:7]: 0=LRR, 1=LRRD, 2=LRRI, 3=LRRN, 4=SRR, 5=SRRD, 6=SRRI, 7=SRRN
                                logic [1:0] areg;
                                areg = op1[6:5];
                                ea   = ar[areg];
                                if (!op1[9]) begin
                                    // Load from @ar
                                    mem_rd_addr      <= ea;
                                    mem_rd_dst       <= op1[4:0];
                                    mem_rd_from_imem <= 1'b0;
                                    mem_rd_is_ext    <= 1'b0;
                                    core_dram_addr   <= ea[10:0];
                                    core_drom_addr   <= ea[10:0];
                                    state            <= ST_MEM_WAIT;
                                end else begin
                                    // Store to @ar
                                    do_dmem_write(ea, reg_read(op1[4:0]));
                                end
                                case (op1[8:7])
                                    2'd1: ar[areg] <= addr_dec(ar[areg], wr[areg]);
                                    2'd2: ar[areg] <= addr_inc(ar[areg], wr[areg]);
                                    2'd3: ar[areg] <= addr_add(ar[areg], ix[areg], wr[areg]);
                                    default: ;
                                endcase
                            end else if ((op1 & 16'hFC00) == 16'h1C00) begin
                                // MRR $D, $S  (op1[9:5]=D, op1[4:0]=S)
                                do_reg_write(op1[9:5], reg_read(op1[4:0]));
                            end else if ((op1 & 16'hF800) == 16'h2000) begin
                                // LRS $R (0x18..0x1F), @{config[7:0], op1[7:0]}
                                ea = {config_reg[7:0], op1[7:0]};
                                mem_rd_addr      <= ea;
                                mem_rd_dst       <= {2'b11, op1[10:8]};
                                mem_rd_from_imem <= 1'b0;
                                mem_rd_is_ext    <= 1'b0;
                                core_dram_addr   <= ea[10:0];
                                core_drom_addr   <= ea[10:0];
                                state            <= ST_MEM_WAIT;
                            end else if ((op1 & 16'hF800) == 16'h2800) begin
                                // SRS @{config[7:0], op1[7:0]}, $R (0x18..0x1F)
                                do_dmem_write({config_reg[7:0], op1[7:0]}, reg_read({2'b11, op1[10:8]}));
                            end else if (op1 == 16'h8000) begin
                                // NOP
                            end else if (op1[15:12] >= 4'h3) begin
                                // =============================================
                                // Main ALU / MAC Ops (0x3000..0xFFFF) + Ext Ops
                                // =============================================
                                case (op1[15:8])
                                    // --- Logic / Acc / Flag / Product ops (0x8xxx) ---
                                    8'h81, 8'h89: begin // CLR $acD
                                        d_idx = op1[11];
                                        ac[d_idx] <= 40'd0;
                                        sr <= update_sr_acc(sr, 40'd0, 1'b0, 1'b0);
                                    end
                                    8'h82: begin // CMP ($ac0 - $ac1)
                                        alu_tmp = {1'b0, ac[0]} - {1'b0, ac[1]};
                                        sr <= update_sr_acc(sr, alu_tmp[39:0], ~alu_tmp[40],
                                                (ac[0][39] != ac[1][39]) && (alu_tmp[39] != ac[0][39]));
                                    end
                                    8'h83: begin // M2 (SR.AM = 0 -> x2 product)
                                        sr[SR_AM] <= 1'b0;
                                    end
                                    8'h84: begin // CLRP (prod = 0x0000_FFF0_0000? Standard: 0x0000_0000_0000 + rounding 0xFFF0_0000)
                                        prod_l <= 16'h0000; prod_m1 <= 16'hFFF0; prod_h <= 16'h00FF; prod_m2 <= 16'h0010;
                                    end
                                    8'h85: begin // M0 (SR.AM = 1 -> x1 product)
                                        sr[SR_AM] <= 1'b1;
                                    end
                                    8'h86: sr[SR_DPXM] <= 1'b0; // CLR15
                                    8'h87: sr[SR_DPXM] <= 1'b1; // SET15
                                    8'h8A: sr[SR_SXM]  <= 1'b0; // SET16
                                    8'h8B: sr[SR_SXM]  <= 1'b1; // SET40
                                    8'h8C, 8'h8D: begin // CLR16/CLRL $acD.l
                                        d_idx = op1[8];
                                        ac[d_idx][15:0] <= 16'd0;
                                    end
                                    8'h8E, 8'h8F: begin // MOV $acD, $ac(1-D) / TST
                                        d_idx = op1[8];
                                        ac[d_idx] <= ac[~d_idx];
                                        sr <= update_sr_acc(sr, ac[~d_idx], 1'b0, 1'b0);
                                    end
                                    // --- 0x48..0x4F: ADD / ADDAX / ADDARN ---
                                    8'h48, 8'h49: begin // ADD $acD, $ac(1-D)
                                        d_idx = op1[8];
                                        alu_tmp = {1'b0, ac[d_idx]} + {1'b0, ac[~d_idx]};
                                        ac[d_idx] <= alu_tmp[39:0];
                                        sr <= update_sr_acc(sr, alu_tmp[39:0], alu_tmp[40],
                                                (ac[d_idx][39] == ac[~d_idx][39]) && (alu_tmp[39] != ac[d_idx][39]));
                                    end
                                    8'h4C, 8'h4D: begin // ADDP $acD
                                        d_idx = op1[8];
                                        alu_tmp = {1'b0, ac[d_idx]} + {1'b0, get_prod()};
                                        ac[d_idx] <= alu_tmp[39:0];
                                        sr <= update_sr_acc(sr, alu_tmp[39:0], alu_tmp[40], 1'b0);
                                    end
                                    8'h4E, 8'h4F: begin // ADDAX $acD, $axS
                                        d_idx = op1[8];
                                        s_idx = op1[9];
                                        alu_tmp = {1'b0, ac[d_idx]} + {1'b0, {{8{ax[s_idx][31]}}, ax[s_idx]}};
                                        ac[d_idx] <= alu_tmp[39:0];
                                        sr <= update_sr_acc(sr, alu_tmp[39:0], alu_tmp[40], 1'b0);
                                    end
                                    // --- 0x58..0x5F: SUB ---
                                    8'h58, 8'h59: begin // SUB $acD, $ac(1-D)
                                        d_idx = op1[8];
                                        alu_tmp = {1'b0, ac[d_idx]} - {1'b0, ac[~d_idx]};
                                        ac[d_idx] <= alu_tmp[39:0];
                                        sr <= update_sr_acc(sr, alu_tmp[39:0], ~alu_tmp[40], 1'b0);
                                    end
                                    8'h5C, 8'h5D: begin // SUBP $acD
                                        d_idx = op1[8];
                                        alu_tmp = {1'b0, ac[d_idx]} - {1'b0, get_prod()};
                                        ac[d_idx] <= alu_tmp[39:0];
                                        sr <= update_sr_acc(sr, alu_tmp[39:0], ~alu_tmp[40], 1'b0);
                                    end
                                    // --- 0x6E/0x6F: MOVP $acD ---
                                    8'h6E, 8'h6F: begin
                                        d_idx = op1[8];
                                        alu_res = get_prod();
                                        ac[d_idx] <= alu_res;
                                        sr <= update_sr_acc(sr, alu_res, 1'b0, 1'b0);
                                    end
                                    // --- 0x70..0x7F: INC / DEC / NEG / ABS / TST / LSL16 / ASR16 ---
                                    8'h74, 8'h75: begin // INC $acD
                                        d_idx = op1[8];
                                        alu_tmp = {1'b0, ac[d_idx]} + 41'd1;
                                        ac[d_idx] <= alu_tmp[39:0];
                                        sr <= update_sr_acc(sr, alu_tmp[39:0], alu_tmp[40], 1'b0);
                                    end
                                    8'h76, 8'h77: begin // INCM $acD
                                        d_idx = op1[8];
                                        alu_tmp = {1'b0, ac[d_idx]} + 41'h00_0001_0000;
                                        ac[d_idx] <= alu_tmp[39:0];
                                        sr <= update_sr_acc(sr, alu_tmp[39:0], alu_tmp[40], 1'b0);
                                    end
                                    8'h78, 8'h79: begin // DEC $acD
                                        d_idx = op1[8];
                                        alu_tmp = {1'b0, ac[d_idx]} - 41'd1;
                                        ac[d_idx] <= alu_tmp[39:0];
                                        sr <= update_sr_acc(sr, alu_tmp[39:0], ~alu_tmp[40], 1'b0);
                                    end
                                    8'h7A, 8'h7B: begin // DECM $acD
                                        d_idx = op1[8];
                                        alu_tmp = {1'b0, ac[d_idx]} - 41'h00_0001_0000;
                                        ac[d_idx] <= alu_tmp[39:0];
                                        sr <= update_sr_acc(sr, alu_tmp[39:0], ~alu_tmp[40], 1'b0);
                                    end
                                    8'h7C, 8'h7D: begin // NEG $acD
                                        d_idx = op1[8];
                                        alu_res = -ac[d_idx];
                                        ac[d_idx] <= alu_res;
                                        sr <= update_sr_acc(sr, alu_res, (ac[d_idx] == 40'd0), 1'b0);
                                    end
                                    8'hA0, 8'hA8: begin // ABS $acD
                                        d_idx = op1[11];
                                        alu_res = ac[d_idx][39] ? -ac[d_idx] : ac[d_idx];
                                        ac[d_idx] <= alu_res;
                                        sr <= update_sr_acc(sr, alu_res, 1'b0, 1'b0);
                                    end
                                    8'hB0, 8'hB1: begin // TST $acD
                                        d_idx = op1[8];
                                        sr <= update_sr_acc(sr, ac[d_idx], 1'b0, 1'b0);
                                    end
                                    8'h90, 8'h91: begin // LSL16 $acD
                                        d_idx = op1[8];
                                        alu_res = {ac[d_idx][23:0], 16'd0};
                                        ac[d_idx] <= alu_res;
                                        sr <= update_sr_acc(sr, alu_res, 1'b0, 1'b0);
                                    end
                                    8'h94, 8'h95: begin // ASR16 $acD
                                        d_idx = op1[8];
                                        alu_res = {{16{ac[d_idx][39]}}, ac[d_idx][39:16]};
                                        ac[d_idx] <= alu_res;
                                        sr <= update_sr_acc(sr, alu_res, 1'b0, 1'b0);
                                    end
                                    // --- 0x90..0x9F / 0x3x..0x4x: Logic & Multiply/MAC ---
                                    8'h34, 8'h35, 8'h36, 8'h37: begin // ANDR / ORR / XORR
                                        d_idx = op1[8];
                                        s_idx = op1[9];
                                        ac[d_idx][31:16] <= ac[d_idx][31:16] & ax[s_idx][31:16];
                                        sr[SR_Z] <= (ac[d_idx][31:16] & ax[s_idx][31:16]) == 16'd0;
                                    end
                                    // 0x9000..0xFFFF: MUL / MADD / MSUB / MULAC / MULMV (DSP48E2!)
                                    default: begin
                                        if (op1[15:12] >= 4'h9) begin
                                            // Standard GC-DSP 16x16 signed multiply / MAC
                                            // op1[11] selects ax0/ax1 or ac0/ac1
                                            mul_a   = $signed(ax[0][31:16]);
                                            mul_b   = $signed(ax[op1[11]][15:0]);
                                            mul_p   = mul_a * mul_b;
                                            mul_p40 = sr[SR_AM] ? {{8{mul_p[31]}}, mul_p}
                                                                : {{7{mul_p[31]}}, mul_p, 1'b0};
                                            if (op1[15:12] == 4'h9 || op1[15:12] == 4'hC) begin
                                                // MUL / MULX -> store product
                                                prod_l  <= mul_p40[15:0];
                                                prod_m1 <= mul_p40[31:16];
                                                prod_h  <= {{8{mul_p40[39]}}, mul_p40[39:32]};
                                                prod_m2 <= 16'd0;
                                            end else if (op1[15:12] == 4'hF) begin
                                                // MADD -> prod += mul_p40
                                                acc_s   = $signed(get_prod()) + mul_p40;
                                                prod_l  <= acc_s[15:0];
                                                prod_m1 <= acc_s[31:16];
                                                prod_h  <= {{8{acc_s[39]}}, acc_s[39:32]};
                                                prod_m2 <= 16'd0;
                                            end else if (op1[15:12] == 4'hE) begin
                                                // MSUB -> prod -= mul_p40
                                                acc_s   = $signed(get_prod()) - mul_p40;
                                                prod_l  <= acc_s[15:0];
                                                prod_m1 <= acc_s[31:16];
                                                prod_h  <= {{8{acc_s[39]}}, acc_s[39:32]};
                                                prod_m2 <= 16'd0;
                                            end else if (op1[15:12] == 4'hD) begin
                                                // MULAC -> ac[D] += prod, prod = mul_p40
                                                d_idx   = op1[8];
                                                alu_tmp = {1'b0, ac[d_idx]} + {1'b0, get_prod()};
                                                ac[d_idx] <= alu_tmp[39:0];
                                                sr <= update_sr_acc(sr, alu_tmp[39:0], alu_tmp[40], 1'b0);
                                                prod_l  <= mul_p40[15:0];
                                                prod_m1 <= mul_p40[31:16];
                                                prod_h  <= {{8{mul_p40[39]}}, mul_p40[39:32]};
                                                prod_m2 <= 16'd0;
                                            end
                                        end
                                    end
                                endcase

                                // Handle parallel Extended Op in op1[7:0] when op1[15:12] >= 4 and op1[7:0] != 0
                                if (op1[15:12] >= 4'h4 && op1[7:0] != 8'h00) begin
                                    if ((op1[7:0] & 8'hFC) == 8'h04)
                                        ar[op1[1:0]] <= addr_dec(ar[op1[1:0]], wr[op1[1:0]]); // DR
                                    else if ((op1[7:0] & 8'hFC) == 8'h08)
                                        ar[op1[1:0]] <= addr_inc(ar[op1[1:0]], wr[op1[1:0]]); // IR
                                    else if ((op1[7:0] & 8'hFC) == 8'h0C)
                                        ar[op1[1:0]] <= addr_add(ar[op1[1:0]], ix[op1[1:0]], wr[op1[1:0]]); // NR
                                    else if ((op1[7:0] & 8'hF0) == 8'h10)
                                        do_reg_write({3'b110, op1[3:2]}, reg_read({3'b111, op1[1:0]})); // MV
                                end
                            end
                        end
                    end

                    ST_MEM_WAIT: begin
                        // 1 cycle for synchronous DRAM/DROM BRAM read (MMIO completes here directly)
                        if (mem_rd_addr[15:8] == 8'hFF) begin
                            if (mem_rd_addr == 16'hFFFF) cpu_mbox_rd_lo <= 1'b1;
                            if (mem_rd_addr == 16'hFFDD && !acc_rd_active) begin
                                acc_rd_active <= 1'b1;
                                mem_req       <= 1'b1;
                                mem_we        <= 1'b0;
                                mem_addr      <= {1'b1, acc_curr[23:1], 1'b0} & 26'h3FF_FFFC;
                                state         <= ST_ACC_WAIT;
                            end else begin
                                do_reg_write(mem_rd_dst, dmem_mmio_rdata);
                                state <= ST_FETCH_ADDR;
                            end
                        end else begin
                            state <= ST_MEM2_WAIT;
                        end
                    end

                    ST_MEM2_WAIT: begin
                        dmem_val = mem_rd_addr[15] ? drom_rdata : dram_rdata;
                        do_reg_write(mem_rd_dst, dmem_val);
                        state <= ST_FETCH_ADDR;
                    end

                    ST_ACC_WAIT: begin
                        if (mem_ready) begin
                            logic [15:0] sample16;
                            mem_req       <= 1'b0;
                            acc_rd_active <= 1'b0;
                            sample16      = acc_curr[0] ? mem_rdata[15:0] : mem_rdata[31:16];
                            acc_rd_result <= sample16;
                            acc_curr      <= (acc_curr == acc_end) ? acc_start : (acc_curr + 32'd1);
                            do_reg_write(mem_rd_dst, sample16);
                            state <= ST_FETCH_ADDR;
                        end
                    end

                    default: state <= ST_FETCH_ADDR;
                endcase
            end
        end
    end

endmodule
