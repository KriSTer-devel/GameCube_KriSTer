// gekko_cpu.sv — 100% PL IBM Gekko (PowerPC 750CXe) 32-bit RISC CPU Core
// Full Big-Endian PPC32 Integer ISA + Hardware Mul/Div + SPRs/BATs/Exceptions +
// 16 KB Locked Cache Scratchpad BRAM + IEEE-754 FPU/Paired-Singles + Write-Gather Pipe.
`timescale 1ns / 1ps

// Dedicated UG901-compliant 16 KB (4096 x 32-bit) Locked Cache BRAM (4 x RAMB36E2)
module gekko_lcache_bram (
    input  logic        clk,
    input  logic        en,
    input  logic [3:0]  we,
    input  logic [11:0] addr,
    input  logic [31:0] wdata,
    output logic [31:0] rdata
);
    (* ram_style = "block" *) logic [31:0] mem [0:4095];
    integer b;
    always_ff @(posedge clk) begin
        if (en) begin
            for (b = 0; b < 4; b = b + 1) begin
                if (we[b])
                    mem[addr][b*8 +: 8] <= wdata[b*8 +: 8];
            end
            rdata <= mem[addr];
        end
    end
endmodule

// Dedicated UG901-compliant 16 KB (2048 x 64-bit) L1 Instruction Cache BRAM (4 x RAMB36E2)
// Supports 64-bit (2 instructions/cycle) 32B burst fills + single 32-bit word fallback!
module gekko_l1_ic_bram (
    input  logic        clk,
    input  logic        en,
    input  logic [1:0]  we,
    input  logic [10:0] addr,
    input  logic [63:0] wdata,
    output logic [63:0] rdata
);
    (* ram_style = "block" *) logic [63:0] mem [0:2047];
    wire [7:0] be = {{4{we[1]}}, {4{we[0]}}};
    integer b;
    always_ff @(posedge clk) begin
        if (en) begin
            for (b = 0; b < 8; b = b + 1) begin
                if (be[b])
                    mem[addr][b*8 +: 8] <= wdata[b*8 +: 8];
            end
            rdata <= mem[addr];
        end
    end
endmodule

// Dedicated reset-free 512 x 19-bit Distributed LUTRAM for L1 I-Cache metadata ({tag[10:0], wmask[7:0]})
module gekko_ic_meta_ram (
    input  logic        clk,
    input  logic        we,
    input  logic [8:0]  waddr,
    input  logic [18:0] wdata,
    input  logic [8:0]  raddr_a,
    output logic [18:0] rdata_a,
    input  logic [8:0]  raddr_b,
    output logic [18:0] rdata_b,
    input  logic [8:0]  raddr_c,
    output logic [18:0] rdata_c
);
    (* ram_style = "distributed" *) logic [18:0] mem [0:511];
    always_ff @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
    end
    assign rdata_a = mem[raddr_a];
    assign rdata_b = mem[raddr_b];
    assign rdata_c = mem[raddr_c];
endmodule

module gekko_cpu
    import gc_types_pkg::*;
#(
    parameter logic [31:0] RESET_PC   = 32'h8000_3100,
    parameter int          TB_CLK_DIV = 2  // 81 MHz / 2 = 40.500 MHz exact GameCube Timebase (BusClk/4)
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        cpu_enable,
    input  logic [31:0] boot_pc,

    // External Interrupt from Flipper PI (MSR[EE] gated)
    input  logic        ext_irq,

    // Unified Big-Endian Memory / MMIO Bus Interface
    output logic        bus_req,
    output logic        bus_we,
    output logic [2:0]  bus_size,     // 1, 2, or 4 bytes
    output logic [31:0] bus_addr,     // Translated physical/MMIO address
    output logic        bus_cached,   // 1 = cached MEM1 (L2 eligible)
    output logic        bus_is_inst,  // 1 = L1 I$ fetch (bypasses L1 D$, triggers 32B I$ burst fill)
    output logic        cache_inval_en,
    output logic [24:0] cache_inval_addr,
    input  logic        dma_snoop_en,
    input  logic [24:0] dma_snoop_addr,
    input  logic        cache_inval_all,
    input  logic        di_ic_inval_en   = 1'b0,
    input  logic [24:5] di_ic_inval_addr = 20'd0,
    input  logic        ic_burst_valid   = 1'b0,
    input  logic [1:0]  ic_burst_idx     = 2'd0,
    input  logic [63:0] ic_burst_data64  = 64'd0,
    input  logic        l2_wr_posted     = 1'b0,
    output logic [31:0] bus_wdata,    // Right-aligned value (sz=1:[7:0], sz=2:[15:0], sz=4:[31:0])
    input  logic        bus_ready,
    input  logic [31:0] bus_rdata,

    // Write-Gather Pipe Direct Fast-Path (0xCC00_8000 / WPAR)
    output logic        wgp_wr_en,
    output logic [2:0]  wgp_wr_size,
    output logic [31:0] wgp_wr_data,
    input  logic        wgp_wr_ready,
    input  logic        wgp_not_empty,
    output logic        wgp_flush,

    // Debug / Verification Telemetry
    output logic [31:0] dbg_pc,
    output logic [31:0] dbg_insn,
    output logic        dbg_retired,
    output logic [31:0] dbg_r3,
    output logic [31:0] dbg_r4,
    output logic [31:0] dbg_r5,
    output logic        dbg_halted
);

    // -------------------------------------------------------------------------
    // Architectural Registers
    // -------------------------------------------------------------------------
    logic [31:0] gpr [0:31];
    logic [31:0] pc;
    logic        boot_pc_done;
    logic [31:0] cr;
    logic [31:0] xer;   // [31]=SO, [30]=OV, [29]=CA
    logic [31:0] lr;
    logic [31:0] ctr;
    logic [31:0] msr;
    logic [63:0] tb;
    logic [3:0]  tb_div_cnt;    // 64-bit Timebase (TBU/TBL)
    logic [31:0] dec;   // 32-bit Decrementer
    logic        dec_pending;
    logic [31:0] srr0, srr1, dar, dsisr;
    logic [31:0] sprg [0:3];
    logic [31:0] hid0, hid1, hid2, wpar, l2cr;
    logic [31:0] dma_u, dma_l;
    logic [31:0] sdr1, ear, iabr, dabr, ictc;
    logic [31:0] thrm1, thrm2, thrm3;
    logic [31:0] mmcr0, mmcr1, pmc1, pmc2, pmc3, pmc4, sia;

    // Hardware Locked-Cache <-> MEM1 32B Block DMA Engine (SPR 922/923)
    logic [31:0] lc_dma_mem_addr;
    logic [13:0] lc_dma_lc_off;
    logic [10:0] lc_dma_words_rem;
    logic [31:0] ibat_u [0:3], ibat_l [0:3];
    logic [31:0] dbat_u [0:3], dbat_l [0:3];
    logic [31:0] gqr [0:7];
    logic [31:0] sr  [0:15];
    logic        reserve_valid;
    logic [31:0] reserve_addr;

    // 16 KB Locked D-Cache Scratchpad (0xE000_0000..0xE000_3FFF -> 4 x RAMB36E2)
    logic        lc_en;
    logic [3:0]  lc_we;
    logic [11:0] lc_addr;
    logic [31:0] lc_wdata;
    logic [31:0] lc_rdata;

    gekko_lcache_bram u_lcache (
        .clk   (clk),
        .en    (lc_en),
        .we    (lc_we),
        .addr  (lc_addr),
        .wdata (lc_wdata),
        .rdata (lc_rdata)
    );

    assign dbg_pc = pc;
    assign dbg_r3 = gpr[3];
    assign dbg_r4 = gpr[4];
    assign dbg_r5 = gpr[5];

    // -------------------------------------------------------------------------
    // FPU / Paired-Singles Execution Unit
    // -------------------------------------------------------------------------
    logic        fpu_req_valid;
    logic [5:0]  fpu_req_opcd;
    logic [9:0]  fpu_req_xo;
    logic [4:0]  fpu_req_frd, fpu_req_fra, fpu_req_frb, fpu_req_frc;
    logic        fpu_req_rc;
    logic [7:0]  fpu_req_fm;
    logic [3:0]  fpu_req_imm;
    logic        fpr_wr_en;
    logic [1:0]  fpr_wr_mode;
    logic [4:0]  fpr_wr_idx;
    logic [63:0] fpr_wr_data;
    logic [4:0]  fpr_rd_idx;
    logic [63:0] fpr_rd_ps0;
    logic [31:0] fpr_rd_ps0_f32;
    logic [31:0] fpr_rd_ps1_f32;
    logic        fpu_resp_valid;
    logic        fpu_resp_cr_we;
    logic [2:0]  fpu_resp_cr_field;
    logic [3:0]  fpu_resp_cr_val;
    logic [31:0] fpscr_val;

    gekko_fpu_ps u_fpu_ps (
        .clk            (clk),
        .rst_n          (rst_n),
        .req_valid      (fpu_req_valid),
        .req_opcd       (fpu_req_opcd),
        .req_xo         (fpu_req_xo),
        .req_frd        (fpu_req_frd),
        .req_fra        (fpu_req_fra),
        .req_frb        (fpu_req_frb),
        .req_frc        (fpu_req_frc),
        .req_fm         (fpu_req_fm),
        .req_imm        (fpu_req_imm),
        .req_rc         (fpu_req_rc),
        .fpr_wr_en      (fpr_wr_en),
        .fpr_wr_mode    (fpr_wr_mode),
        .fpr_wr_idx     (fpr_wr_idx),
        .fpr_wr_data    (fpr_wr_data),
        .fpr_rd_idx     (fpr_rd_idx),
        .fpr_rd_ps0     (fpr_rd_ps0),
        .fpr_rd_ps0_f32 (fpr_rd_ps0_f32),
        .fpr_rd_ps1_f32 (fpr_rd_ps1_f32),
        .resp_valid     (fpu_resp_valid),
        .resp_cr_we     (fpu_resp_cr_we),
        .resp_cr_field  (fpu_resp_cr_field),
        .resp_cr_val    (fpu_resp_cr_val),
        .fpscr_out      (fpscr_val)
    );

    // -------------------------------------------------------------------------
    // Helper Functions (Rotate, Mask, CLZ, CR0, Byte Swap)
    // -------------------------------------------------------------------------
    function automatic logic [31:0] rotl32(input logic [31:0] v, input logic [4:0] sh);
        if (sh == 5'd0)
            rotl32 = v;
        else
            rotl32 = (v << sh) | (v >> (6'd32 - {1'b0, sh}));
    endfunction

    function automatic logic [31:0] ppc_mask(input logic [4:0] mb, input logic [4:0] me);
        integer p;
        logic [31:0] m;
        begin
            m = 32'd0;
            for (p = 0; p < 32; p = p + 1) begin
                if (mb <= me) begin
                    if (p >= mb && p <= me) m[31 - p] = 1'b1;
                end else begin
                    if (p >= mb || p <= me) m[31 - p] = 1'b1;
                end
            end
            ppc_mask = m;
        end
    endfunction

    function automatic logic [31:0] cntlzw32(input logic [31:0] v);
        integer i;
        logic [31:0] c;
        logic found;
        begin
            c = 32'd0;
            found = 1'b0;
            for (i = 31; i >= 0; i = i - 1) begin
                if (!found) begin
                    if (v[i]) found = 1'b1;
                    else      c = c + 32'd1;
                end
            end
            cntlzw32 = c;
        end
    endfunction

    function automatic logic [3:0] calc_cr0(input logic [31:0] val, input logic so);
        if (val == 32'd0)
            calc_cr0 = {3'b001, so};
        else if (val[31])
            calc_cr0 = {3'b100, so};
        else
            calc_cr0 = {3'b010, so};
    endfunction

    function automatic logic [31:0] bswap32(input logic [31:0] v);
        bswap32 = {v[7:0], v[15:8], v[23:16], v[31:24]};
    endfunction

    function automatic logic [15:0] bswap16(input logic [15:0] v);
        bswap16 = {v[7:0], v[15:8]};
    endfunction

    // GQR Dequantize raw 8/16/32-bit value -> IEEE-754 FP32 (supports F32/U8/U16/S8/S16 + 6-bit signed scale)
    function automatic logic [31:0] gqr_dequant(
        input logic [31:0] raw,
        input logic [2:0]  qtype,
        input logic [5:0]  qscale
    );
        logic signed [31:0] sval;
        logic [31:0]        mag;
        logic               neg;
        logic [4:0]         lz;
        logic               found;
        logic [31:0]        norm;
        logic signed [9:0]  exp_s;
        logic signed [6:0]  sc_s;
        integer             k;
        begin
            sc_s = $signed({qscale[5], qscale});
            if (qtype == 3'd0) begin
                gqr_dequant = raw;
            end else begin
                case (qtype)
                    3'd4:    sval = {24'd0, raw[7:0]};
                    3'd5:    sval = {16'd0, raw[15:0]};
                    3'd6:    sval = {{24{raw[7]}}, raw[7:0]};
                    3'd7:    sval = {{16{raw[15]}}, raw[15:0]};
                    default: sval = {16'd0, raw[15:0]};
                endcase
                if (sval == 32'sd0) begin
                    gqr_dequant = 32'd0;
                end else begin
                    neg = sval[31];
                    mag = neg ? (~sval + 32'd1) : sval;
                    lz = 5'd0; found = 1'b0;
                    for (k = 31; k >= 0; k = k - 1) begin
                        if (!found) begin
                            if (mag[k]) found = 1'b1;
                            else        lz = lz + 5'd1;
                        end
                    end
                    norm  = mag << lz;
                    exp_s = 10'sd158 - $signed({5'd0, lz}) - $signed({{3{sc_s[6]}}, sc_s});
                    if (exp_s <= 10'sd0)        gqr_dequant = {neg, 31'd0};
                    else if (exp_s >= 10'sd255) gqr_dequant = {neg, 8'hFF, 23'd0};
                    else                        gqr_dequant = {neg, exp_s[7:0], norm[30:8]};
                end
            end
        end
    endfunction

    // GQR Quantize IEEE-754 FP32 -> raw 8/16/32-bit value
    function automatic logic [31:0] gqr_quant(
        input logic [31:0] f,
        input logic [2:0]  qtype,
        input logic [5:0]  qscale
    );
        logic               s;
        logic signed [9:0]  exp_s;
        logic signed [6:0]  sc_s;
        logic [23:0]        m;
        logic signed [31:0] iv;
        int                 sh;
        begin
            sc_s = $signed({qscale[5], qscale});
            if (qtype == 3'd0) begin
                gqr_quant = f;
            end else if (f[30:23] == 8'd0) begin
                gqr_quant = 32'd0;
            end else begin
                s     = f[31];
                m     = {1'b1, f[22:0]};
                exp_s = $signed({2'd0, f[30:23]}) - 10'sd127 + $signed({{3{sc_s[6]}}, sc_s});
                if (exp_s < 10'sd0) begin
                    iv = 32'sd0;
                end else if (exp_s >= 10'sd30) begin
                    iv = s ? -32'sd32768 : 32'sd65535;
                end else begin
                    sh = int'(exp_s);
                    iv = (sh >= 23) ? $signed({8'd0, m} << (sh - 23))
                                    : $signed({8'd0, m} >> (23 - sh));
                    if (s) iv = -iv;
                end
                case (qtype)
                    3'd4: gqr_quant = (iv < 0) ? 32'd0 : (iv > 255) ? 32'd255 : {24'd0, iv[7:0]};
                    3'd5: gqr_quant = (iv < 0) ? 32'd0 : (iv > 65535) ? 32'd65535 : {16'd0, iv[15:0]};
                    3'd6: gqr_quant = (iv < -128) ? 32'h80 : (iv > 127) ? 32'h7F : {24'd0, iv[7:0]};
                    3'd7: gqr_quant = (iv < -32768) ? 32'h8000 : (iv > 32767) ? 32'h7FFF : {16'd0, iv[15:0]};
                    default: gqr_quant = f;
                endcase
            end
        end
    endfunction

    function automatic logic [2:0] gqr_elem_size(input logic [2:0] qtype);
        case (qtype)
            3'd4, 3'd6: gqr_elem_size = 3'd1;
            3'd5, 3'd7: gqr_elem_size = 3'd2;
            default:    gqr_elem_size = 3'd4;
        endcase
    endfunction

    // IBAT / DBAT Hardware Translation (returns {cached_bit, phys_addr[31:0]})
    function automatic logic [32:0] translate_ea(
        input logic [31:0] ea,
        input logic        is_inst,
        input logic        mmu_en,
        input logic [31:0] bu0, input logic [31:0] bl0,
        input logic [31:0] bu1, input logic [31:0] bl1,
        input logic [31:0] bu2, input logic [31:0] bl2,
        input logic [31:0] bu3, input logic [31:0] bl3
    );
        logic [14:0] mask0, mask1, mask2, mask3;
        begin
            // Cache both 0x8000_0000 virtual MEM1 and 0x0000_0000..0x01FF_FFFF real-mode MEM1 (keep 0x0C/0xC0/0xCC uncached!)
            translate_ea = {(ea[31:28] == 4'h8) || ((ea[31:28] == 4'h0) && (ea[27:25] == 3'd0)), ea};
            if (mmu_en) begin
                mask0 = ~{4'd0, bu0[12:2]};
                mask1 = ~{4'd0, bu1[12:2]};
                mask2 = ~{4'd0, bu2[12:2]};
                mask3 = ~{4'd0, bu3[12:2]};
                if ((bu0[1:0] != 2'b00) && ((ea[31:17] & mask0) == (bu0[31:17] & mask0)))
                    translate_ea = {~bl0[5], (bl0[31:17] & mask0) | (ea[31:17] & ~mask0), ea[16:0]};
                else if ((bu1[1:0] != 2'b00) && ((ea[31:17] & mask1) == (bu1[31:17] & mask1)))
                    translate_ea = {~bl1[5], (bl1[31:17] & mask1) | (ea[31:17] & ~mask1), ea[16:0]};
                else if ((bu2[1:0] != 2'b00) && ((ea[31:17] & mask2) == (bu2[31:17] & mask2)))
                    translate_ea = {~bl2[5], (bl2[31:17] & mask2) | (ea[31:17] & ~mask2), ea[16:0]};
                else if ((bu3[1:0] != 2'b00) && ((ea[31:17] & mask3) == (bu3[31:17] & mask3)))
                    translate_ea = {~bl3[5], (bl3[31:17] & mask3) | (ea[31:17] & ~mask3), ea[16:0]};
            end
        end
    endfunction

    // -------------------------------------------------------------------------
    // CPU FSM States
    // -------------------------------------------------------------------------
    typedef enum logic [4:0] {
        ST_FETCH_REQ,
        ST_IC_CHK,
        ST_FETCH_WAIT,
        ST_EXEC,
        ST_MEM_WAIT,
        ST_MEM_HI_WAIT,   // 2nd 32-bit word for lfd / stfd / psq
        ST_MULTI_LOOP,    // lmw / stmw / dcbz loop
        ST_DIV_EXEC,      // 32-cycle hardware divider
        ST_FPU_WAIT,      // Wait for FPU/PS completion
        ST_WGP_WAIT,      // Wait for WGP ready
        ST_LCACHE_RD,     // 1-cycle BRAM read for 16 KB Locked Cache
        ST_LCACHE_RD_HI,  // 2nd element read from Locked Cache (lfd / psq_l W=0)
        ST_LCACHE_WR_LO,  // 1st element write to Locked Cache (psq_st)
        ST_LCACHE_WR_HI,  // 2nd element write to Locked Cache (stfd / psq_st W=0)
        ST_LC_DMA_LOAD,   // Hardware DMA: MEM1 -> Locked Cache (32B blocks)
        ST_LC_DMA_ST_RD,  // Hardware DMA: Locked Cache -> MEM1 (BRAM read)
        ST_LC_DMA_ST_ISS, // Hardware DMA: Locked Cache -> MEM1 (issue write)
        ST_LC_DMA_ST_WR,  // Hardware DMA: Locked Cache -> MEM1 (wait bus_ready)
        ST_PSQ_ST_PREP,   // 1-cycle pipeline register between FPR read and GQR quantize
        ST_MUL_P1,        // Pipelined 33x33 DSP48E2 multiply stage 1
        ST_MUL_WAIT       // Pipelined 33x33 DSP48E2 multiply writeback (CR0/XER)
    } cpu_state_t;

    cpu_state_t  state;
    logic [31:0] insn;

    // Instruction Field Decode
    wire [5:0]  opcd  = insn[31:26];
    wire [4:0]  rD    = insn[25:21];
    wire [4:0]  rS    = insn[25:21];
    wire [4:0]  rA    = insn[20:16];
    wire [4:0]  rB    = insn[15:11];
    wire [4:0]  rC    = insn[10:6];
    wire [4:0]  sh_f  = insn[15:11];
    wire [4:0]  mb_f  = insn[10:6];
    wire [4:0]  me_f  = insn[5:1];
    wire        rc_f  = insn[0];
    wire        oe_f  = insn[10];
    wire [8:0]  xo9   = insn[9:1];
    wire [9:0]  xo10  = insn[10:1];
    wire [15:0] imm16 = insn[15:0];
    wire [31:0] simm  = {{16{insn[15]}}, insn[15:0]};
    wire [31:0] uimm  = {16'd0, insn[15:0]};
    wire [2:0]  crfD  = insn[25:23];
    wire [2:0]  crfS  = insn[20:18];
    wire [9:0]  spr_n = {insn[15:11], insn[20:16]};

    wire [31:0] val_ra0 = (rA == 5'd0) ? 32'd0 : gpr[rA];
    wire [31:0] val_ra  = gpr[rA];
    wire [31:0] val_rb  = gpr[rB];
    wire [31:0] val_rs  = gpr[rS];

    // Memory / Multi / Divider working registers
    logic [31:0] mem_ea;
    logic [2:0]  mem_sz;
    logic        mem_is_load;
    logic        mem_sign_ext;
    logic        mem_bswap;
    logic        mem_update;
    logic        mem_is_fp;
    logic        mem_is_fp64;
    logic        mem_is_psq;
    logic        mem_is_lwarx;
    logic [2:0]  mem_psq_type;
    logic [5:0]  mem_psq_scale;
    logic        multi_is_str;
    logic [6:0]  str_bytes_rem;
    logic [1:0]  str_byte_pos;
    logic [31:0] str_accum;
    logic [4:0]  mem_reg;
    logic [4:0]  mem_ra;
    logic [31:0] mem_wval;
    logic [31:0] mem_hi_word;
    logic [31:0] psq_st_f0, psq_st_f1, psq_st_paddr;
    logic        psq_st_cached;

    // Multi-word (lmw/stmw/dcbz) registers
    logic        multi_is_load;
    logic        multi_is_dcbz;
    logic [4:0]  multi_reg;
    logic [3:0]  multi_cnt;
    logic [31:0] multi_ea;
    logic        multi_wait;

    // Hardware Divider Registers
    logic        div_signed;
    logic        div_rc;
    logic        div_oe;
    logic        div_neg_q;
    logic        div_neg_a;
    logic [4:0]  div_rd;
    logic [5:0]  div_step;
    logic [31:0] div_dividend;
    logic [31:0] div_divisor;
    logic [31:0] div_rem;
    logic [31:0] div_quot;
    logic        div_zero;
    logic        div_ovf;

    // Interrupt detection (MSR[EE] = bit 15)
    wire irq_take_ext = msr[15] && ext_irq;
    wire irq_take_dec = msr[15] && dec_pending;

    // 16 KB 1-Cycle Direct-Mapped L1 Instruction Cache (4 x RAMB36E2 2048x64b + 512x19b LUTRAM + 512b line_valid)
    logic        ic_en;
    logic [1:0]  ic_we;
    logic [10:0] ic_addr;
    logic [63:0] ic_wdata64, ic_rdata64;
    logic        ic_rd_hi;
    logic [3:0]  ic_burst_seen;
    logic [511:0] ic_line_valid;
    logic        ic_meta_we;
    logic [8:0]  ic_meta_waddr, ic_raddr_a;
    logic [18:0] ic_meta_wdata, ic_meta_a, ic_meta_b, ic_meta_c;
    logic [31:0] ic_pa_r;
    logic        ic_cached_r;
    logic        ic_fill_cancel;
    logic        ic_pref_valid;
    logic [31:0] ic_pref_pa;

    assign bus_is_inst = (state == ST_FETCH_WAIT);

    // Unpack byte-invariant LE 64-bit burst beat -> two 32-bit Big-Endian PPC instructions
    wire [31:0] ic_burst_w0 = {ic_burst_data64[7:0],   ic_burst_data64[15:8],
                               ic_burst_data64[23:16], ic_burst_data64[31:24]};
    wire [31:0] ic_burst_w1 = {ic_burst_data64[39:32], ic_burst_data64[47:40],
                               ic_burst_data64[55:48], ic_burst_data64[63:56]};

    wire [31:0] ic_rdata = ic_rd_hi ? ic_rdata64[63:32] : ic_rdata64[31:0];

    wire [8:0]  ic_raddr_b = dma_snoop_en ? dma_snoop_addr[13:5] : bus_addr[13:5];

    gekko_ic_meta_ram u_ic_meta (
        .clk(clk), .we(ic_meta_we), .waddr(ic_meta_waddr), .wdata(ic_meta_wdata),
        .raddr_a(ic_raddr_a), .rdata_a(ic_meta_a),
        .raddr_b(ic_raddr_b), .rdata_b(ic_meta_b),
        .raddr_c(di_ic_inval_addr[13:5]), .rdata_c(ic_meta_c)
    );

    wire [10:0] ic_tag_a   = ic_meta_a[18:8];
    wire [7:0]  ic_wmask_a = ic_meta_a[7:0];
    wire        ic_lv_a    = ic_line_valid[ic_raddr_a];

    wire [10:0] ic_tag_b   = ic_meta_b[18:8];
    wire [7:0]  ic_wmask_b = ic_meta_b[7:0];
    wire        ic_lv_b    = ic_line_valid[ic_raddr_b];

    // Tag-checked DMA snoop, DI range inval & CPU store I$ coherency wires (zero tag-blind nukes!)
    wire        snoop_ic_tag_hit = dma_snoop_en && ic_lv_b && (ic_tag_b == dma_snoop_addr[24:14]);
    wire        store_ic_active  = bus_req && bus_we && is_mem1_pa(bus_addr);
    wire        store_ic_tag_hit = !dma_snoop_en && store_ic_active && ic_lv_b && (ic_tag_b == bus_addr[24:14]);
    wire        di_ic_tag_hit    = di_ic_inval_en && ic_line_valid[di_ic_inval_addr[13:5]] &&
                                   (ic_meta_c[18:8] == di_ic_inval_addr[24:14]);
    wire        ic_burst_wr_ok   = (state == ST_FETCH_WAIT) && ic_burst_valid &&
                                   bus_cached && is_mem1_pa(bus_addr) && !ic_fill_cancel &&
                                   !cache_inval_all &&
                                   !(dma_snoop_en   && (dma_snoop_addr[24:5] == bus_addr[24:5])) &&
                                   !(di_ic_inval_en && (di_ic_inval_addr     == bus_addr[24:5]));
    wire        ic_fill_ok       = (state == ST_FETCH_WAIT) && bus_ready &&
                                   bus_cached && is_mem1_pa(bus_addr) && !ic_fill_cancel &&
                                   !cache_inval_all && !snoop_ic_tag_hit && !store_ic_tag_hit &&
                                   !(dma_snoop_en   && (dma_snoop_addr[24:5] == bus_addr[24:5])) &&
                                   !(di_ic_inval_en && (di_ic_inval_addr     == bus_addr[24:5])) &&
                                   ((ic_burst_seen == 4'b1111) || (ic_burst_seen == 4'b0000));
    wire [7:0]  ic_fill_wmask    = (ic_burst_seen == 4'b1111) ? 8'hFF :
                                   (ic_lv_a && (ic_tag_a == bus_addr[24:14]))
                                   ? (ic_wmask_a | (8'd1 << bus_addr[4:2]))
                                   : (8'd1 << bus_addr[4:2]);
    wire [7:0]  snoop_clr_mask   = 8'b0000_0011 << {dma_snoop_addr[4:3], 1'b0};
    wire [7:0]  store_clr_mask   = 8'b0000_0001 << bus_addr[4:2];

    always_comb begin
        ic_meta_we    = 1'b0;
        ic_meta_waddr = 9'd0;
        ic_meta_wdata = 19'd0;
        if (!cache_inval_all) begin
            if (snoop_ic_tag_hit) begin
                ic_meta_we    = 1'b1;
                ic_meta_waddr = dma_snoop_addr[13:5];
                ic_meta_wdata = {ic_tag_b, ic_wmask_b & ~snoop_clr_mask};
            end else if (store_ic_tag_hit) begin
                ic_meta_we    = 1'b1;
                ic_meta_waddr = bus_addr[13:5];
                ic_meta_wdata = {ic_tag_b, ic_wmask_b & ~store_clr_mask};
            end else if (ic_fill_ok) begin
                ic_meta_we    = 1'b1;
                ic_meta_waddr = bus_addr[13:5];
                ic_meta_wdata = {bus_addr[24:14], ic_fill_wmask};
            end
        end
    end

    // Pipelined 33x33 Signed DSP48E2 Integer Multiplier (NO async reset -> clean DSP48E2 A/B/M/P packing!)
    wire        cpu_mul_unsigned = (opcd == 6'd31) && (xo9 == 9'd11); // mulhwu
    wire [31:0] cpu_mul_b_raw    = (opcd == 6'd7) ? simm : val_rb;
    wire signed [32:0] cpu_mul_a = cpu_mul_unsigned ? $signed({1'b0, val_ra})        : $signed({val_ra[31], val_ra});
    wire signed [32:0] cpu_mul_b = cpu_mul_unsigned ? $signed({1'b0, cpu_mul_b_raw}) : $signed({cpu_mul_b_raw[31], cpu_mul_b_raw});
    logic signed [32:0] mul_a_r, mul_b_r;
    (* use_dsp = "yes" *) logic signed [65:0] mul_prod_r;
    logic [4:0] mul_rd;
    logic       mul_hi, mul_rc, mul_oe;

    always_ff @(posedge clk) begin
        if (state == ST_EXEC) begin
            mul_a_r <= cpu_mul_a;
            mul_b_r <= cpu_mul_b;
        end
        mul_prod_r <= mul_a_r * mul_b_r;
    end

    gekko_l1_ic_bram u_ic_data (
        .clk(clk), .en(ic_en), .we(ic_we), .addr(ic_addr), .wdata(ic_wdata64), .rdata(ic_rdata64)
    );

    function automatic logic is_mem1_pa(input logic [31:0] a);
        is_mem1_pa = ((a[31:28] == 4'h0) || (a[31:28] == 4'h8)) && (a[27:25] == 3'd0);
    endfunction

    wire [32:0] fetch_tr_w  = translate_ea(pc, 1'b1, msr[5], ibat_u[0], ibat_l[0], ibat_u[1], ibat_l[1], ibat_u[2], ibat_l[2], ibat_u[3], ibat_l[3]);
    wire [11:0] fetch_ic_ix = fetch_tr_w[13:2];
    wire        fetch_ic_hit = !(dma_snoop_en   && (dma_snoop_addr[24:3] == fetch_tr_w[24:3])) &&
                               !(di_ic_inval_en && (di_ic_inval_addr     == fetch_tr_w[24:5])) &&
                               fetch_tr_w[32] && is_mem1_pa(fetch_tr_w[31:0]) &&
                               ic_lv_a && ic_wmask_a[fetch_tr_w[4:2]] && (ic_tag_a == fetch_tr_w[24:14]);

    wire [11:0] seq_ic_ix   = ic_pa_r[13:2] + 12'd1;
    wire [24:3] seq_pa_dw   = {ic_pa_r[24:14], seq_ic_ix[11:1]};
    wire        seq_ic_hit  = !(dma_snoop_en   && (dma_snoop_addr[24:3] == seq_pa_dw)) &&
                               !(di_ic_inval_en && (di_ic_inval_addr     == seq_pa_dw[24:5])) &&
                               !cache_inval_all && ic_cached_r && is_mem1_pa(ic_pa_r) && (ic_pa_r[13:2] != 12'hFFF) &&
                               !irq_take_ext && !irq_take_dec &&
                               ic_lv_a && ic_wmask_a[seq_ic_ix[2:0]] && (ic_tag_a == ic_pa_r[24:14]);

    // Next-next sequential prefetch check for sustained 1.0-CPI ST_EXEC -> ST_EXEC execution
    wire [11:0] pref_next_ix  = ic_pref_pa[13:2] + 12'd1;
    wire [24:3] pref_next_dw  = {ic_pref_pa[24:14], pref_next_ix[11:1]};
    wire        pref_next_hit = !(dma_snoop_en   && (dma_snoop_addr[24:3] == pref_next_dw)) &&
                                !(di_ic_inval_en && (di_ic_inval_addr     == pref_next_dw[24:5])) &&
                                !cache_inval_all && is_mem1_pa(ic_pref_pa) && (ic_pref_pa[13:2] != 12'hFFF) &&
                                !irq_take_ext && !irq_take_dec &&
                                ic_lv_a && ic_wmask_a[pref_next_ix[2:0]] && (ic_tag_a == ic_pref_pa[24:14]);
    wire        pref_usable   = ic_pref_valid && !cache_inval_all && !irq_take_ext && !irq_take_dec &&
                                !(dma_snoop_en   && (dma_snoop_addr[24:3] == ic_pref_pa[24:3])) &&
                                !(di_ic_inval_en && (di_ic_inval_addr     == ic_pref_pa[24:5]));

    // Combinational Branch Resolution & L1 I-Cache Target Prefetch (cuts branches from 3 -> 1..2 cyc!)
    wire        br_is_bc    = (opcd == 6'd16);
    wire        br_is_b     = (opcd == 6'd18);
    wire        br_is_bclr  = (opcd == 6'd19) && (xo10 == 10'd16);
    wire        br_is_bcctr = (opcd == 6'd19) && (xo10 == 10'd528);
    wire        br_is_op    = br_is_bc || br_is_b || br_is_bclr || br_is_bcctr;

    wire [31:0] br_next_ctr_c = rD[2] ? ctr : (ctr - 32'd1);
    wire        br_ctr_ok_c   = rD[2] || ((br_next_ctr_c != 32'd0) ^ rD[1]);
    wire        br_cr_ok_c    = rD[4] || (cr[31 - rA] == rD[3]);
    wire        br_taken_c    = br_is_b ? 1'b1 :
                                br_is_bcctr ? br_cr_ok_c :
                                (br_ctr_ok_c && br_cr_ok_c);
    wire [31:0] br_disp16_c   = {{16{insn[15]}}, insn[15:2], 2'b00};
    wire [31:0] br_disp26_c   = {{6{insn[25]}},  insn[25:2], 2'b00};
    wire [31:0] br_target_c   = br_is_b     ? (insn[1] ? br_disp26_c : (pc + br_disp26_c)) :
                                br_is_bc    ? (insn[1] ? br_disp16_c : (pc + br_disp16_c)) :
                                br_is_bclr  ? {lr[31:2], 2'b00} :
                                              {ctr[31:2], 2'b00};
    wire [31:0] br_next_pc_c  = br_taken_c ? br_target_c : (pc + 32'd4);
    wire [32:0] br_tr_w       = translate_ea(br_next_pc_c, 1'b1, msr[5],
                                             ibat_u[0], ibat_l[0], ibat_u[1], ibat_l[1],
                                             ibat_u[2], ibat_l[2], ibat_u[3], ibat_l[3]);
    wire [11:0] br_ic_ix      = br_tr_w[13:2];
    wire        br_ic_hit     = !(dma_snoop_en   && (dma_snoop_addr[24:3] == br_tr_w[24:3])) &&
                                !(di_ic_inval_en && (di_ic_inval_addr     == br_tr_w[24:5])) &&
                                !cache_inval_all && !irq_take_ext && !irq_take_dec &&
                                br_tr_w[32] && is_mem1_pa(br_tr_w[31:0]) &&
                                ic_lv_a && ic_wmask_a[br_tr_w[4:2]] && (ic_tag_a == br_tr_w[24:14]);

    // Exact-PA store-vs-I$ coherency guard for ST_MEM_WAIT store prefetch
    wire        st_hits_fetch_ic = is_mem1_pa(bus_addr) &&
                                   ((bus_addr[24:2] == fetch_tr_w[24:2]) || ((bus_addr[24:2] + 23'd1) == fetch_tr_w[24:2]));
    wire        ret_ic_ok        = !irq_take_ext && !irq_take_dec && !cache_inval_all && fetch_ic_hit;

    // Stall sync (op 31 xo 598) until posted CPU MEM1 writes have drained to DDR4!
    wire        sync_stall       = (opcd == 6'd31) && (xo10 == 10'd598) && l2_wr_posted;

    // Pure-register SPRs safe for 1-cycle retirement (XER/LR/CTR/SRR0/SRR1/SPRG0..3/GQR0..7)
    wire        is_fast_mtspr    = (spr_n == 10'd1)  || (spr_n == 10'd8)  || (spr_n == 10'd9) ||
                                   (spr_n == 10'd26) || (spr_n == 10'd27) ||
                                   (spr_n[9:2] == 8'd68) || (spr_n[9:3] == 7'd114);

    wire is_simple_alu_op =
        (opcd == 6'd8  || opcd == 6'd10 || opcd == 6'd11 ||
         opcd == 6'd12 || opcd == 6'd13 || opcd == 6'd14 || opcd == 6'd15 ||
         opcd == 6'd20 || opcd == 6'd21 || opcd == 6'd23 || opcd == 6'd24 ||
         opcd == 6'd25 || opcd == 6'd26 || opcd == 6'd27 || opcd == 6'd28 ||
         opcd == 6'd29) ||
        (opcd == 6'd19 && (
            xo10 == 10'd0   || xo10 == 10'd33  || xo10 == 10'd129 || xo10 == 10'd150 ||
            xo10 == 10'd193 || xo10 == 10'd225 || xo10 == 10'd257 || xo10 == 10'd289 ||
            xo10 == 10'd417 || xo10 == 10'd449)) ||
        (opcd == 6'd31 && (
            xo10 == 10'd0   || xo10 == 10'd32  || xo10 == 10'd19  || xo10 == 10'd24  ||
            xo10 == 10'd26  || xo10 == 10'd28  || xo10 == 10'd54  || xo10 == 10'd60  ||
            xo10 == 10'd83  || xo10 == 10'd124 || xo10 == 10'd144 || xo10 == 10'd246 ||
            xo10 == 10'd278 || xo10 == 10'd284 || xo10 == 10'd316 || xo10 == 10'd339 ||
            xo10 == 10'd371 || xo10 == 10'd412 || xo10 == 10'd444 ||
            (xo10 == 10'd467 && is_fast_mtspr) ||
            xo10 == 10'd476 || xo10 == 10'd512 || xo10 == 10'd536 ||
            (xo10 == 10'd598 && !l2_wr_posted) ||
            xo10 == 10'd792 || xo10 == 10'd824 || xo10 == 10'd854 ||
            xo10 == 10'd922 || xo10 == 10'd954 ||
            xo9  == 9'd8    || xo9  == 9'd10   || xo9  == 9'd40   ||
            xo9  == 9'd104  || xo9  == 9'd136  || xo9  == 9'd138  ||
            xo9  == 9'd200  || xo9  == 9'd202  || xo9  == 9'd232  || xo9  == 9'd234  ||
            xo9  == 9'd266));

    // Time-multiplexed single CPU read port into u_ic_meta (zero multi-port LUTRAM duplication!)
    always_comb begin
        if (state == ST_FETCH_WAIT) begin
            ic_raddr_a = bus_addr[13:5];
        end else if (state == ST_IC_CHK) begin
            ic_raddr_a = seq_ic_ix[11:3];
        end else if (state == ST_EXEC) begin
            if ((is_simple_alu_op || (br_is_op && !br_taken_c)) && pref_usable)
                ic_raddr_a = pref_next_ix[11:3];
            else if (is_simple_alu_op)
                ic_raddr_a = seq_ic_ix[11:3];
            else if (br_is_op)
                ic_raddr_a = br_tr_w[13:5];
            else
                ic_raddr_a = fetch_tr_w[13:5];
        end else begin
            ic_raddr_a = fetch_tr_w[13:5];
        end
    end

    // Floating-Point & Paired-Singles instruction decode for MSR[FP] (bit 13) -> 0x0800 FP Unavailable Exception
    wire is_fp_insn =
        (opcd == 6'd4 && xo10 != 10'd1014) || // ps_* / psq_lx / psq_stx / psq_lux / psq_stux (exclude dcbz_l)
        (opcd == 6'd31 && (
            xo10 == 10'd535 || xo10 == 10'd567 || xo10 == 10'd599 || xo10 == 10'd631 ||
            xo10 == 10'd663 || xo10 == 10'd695 || xo10 == 10'd727 || xo10 == 10'd759 ||
            xo10 == 10'd983)) ||              // lfsx/lfsux/lfdx/lfdux/stfsx/stfsux/stfdx/stfdux/stfiwx
        (opcd == 6'd48 || opcd == 6'd49 || opcd == 6'd50 || opcd == 6'd51 ||
         opcd == 6'd52 || opcd == 6'd53 || opcd == 6'd54 || opcd == 6'd55 ||
         opcd == 6'd56 || opcd == 6'd57 || opcd == 6'd59 || opcd == 6'd60 ||
         opcd == 6'd61 || opcd == 6'd63);

    logic ic_rd_hi_next;
    always_comb begin
        ic_en         = 1'b0;
        ic_we         = 2'b00;
        ic_addr       = 11'd0;
        ic_wdata64    = 64'd0;
        ic_rd_hi_next = 1'b0;
        if (ic_burst_wr_ok) begin
            // 32B burst beat: write 2 instructions (64 bits) directly into u_ic_data!
            ic_en      = 1'b1;
            ic_we      = 2'b11;
            ic_addr    = {bus_addr[13:5], ic_burst_idx};
            ic_wdata64 = {ic_burst_w1, ic_burst_w0};
        end else if (ic_fill_ok && (ic_burst_seen == 4'b0000)) begin
            // Single-word fallback (gated identically to u_ic_meta write -> fixes Silent Bug C2!)
            ic_en      = 1'b1;
            ic_we      = bus_addr[2] ? 2'b10 : 2'b01;
            ic_addr    = bus_addr[13:3];
            ic_wdata64 = {bus_rdata, bus_rdata};
        end else if (state == ST_FETCH_REQ && cpu_enable && boot_pc_done && !dbg_halted &&
                     !irq_take_ext && !irq_take_dec && !cache_inval_all && fetch_ic_hit) begin
            ic_en         = 1'b1;
            ic_we         = 2'b00;
            ic_addr       = fetch_ic_ix[11:1];
            ic_rd_hi_next = fetch_ic_ix[0];
        end else if (state == ST_IC_CHK && seq_ic_hit && !cache_inval_all &&
                     !(dma_snoop_en   && (dma_snoop_addr[24:3] == ic_pa_r[24:3])) &&
                     !(di_ic_inval_en && (di_ic_inval_addr     == ic_pa_r[24:5]))) begin
            ic_en         = 1'b1;
            ic_we         = 2'b00;
            ic_addr       = seq_ic_ix[11:1];
            ic_rd_hi_next = seq_ic_ix[0];
        end else if (state == ST_EXEC && !sync_stall) begin
            if ((is_simple_alu_op || (br_is_op && !br_taken_c)) && pref_usable) begin
                if (pref_next_hit) begin
                    ic_en         = 1'b1;
                    ic_we         = 2'b00;
                    ic_addr       = pref_next_ix[11:1];
                    ic_rd_hi_next = pref_next_ix[0];
                end
            end else if (is_simple_alu_op && seq_ic_hit) begin
                ic_en         = 1'b1;
                ic_we         = 2'b00;
                ic_addr       = seq_ic_ix[11:1];
                ic_rd_hi_next = seq_ic_ix[0];
            end else if (br_is_op && br_ic_hit) begin
                ic_en         = 1'b1;
                ic_we         = 2'b00;
                ic_addr       = br_ic_ix[11:1];
                ic_rd_hi_next = br_ic_ix[0];
            end
        end else if (state == ST_MEM_WAIT && bus_ready && !(mem_is_fp && mem_is_fp64) && ret_ic_ok &&
                     (mem_is_load || !st_hits_fetch_ic)) begin
            ic_en         = 1'b1;
            ic_we         = 2'b00;
            ic_addr       = fetch_ic_ix[11:1];
            ic_rd_hi_next = fetch_ic_ix[0];
        end else if (state == ST_MEM_HI_WAIT && bus_ready && ret_ic_ok &&
                     (mem_is_load || !st_hits_fetch_ic)) begin
            ic_en         = 1'b1;
            ic_we         = 2'b00;
            ic_addr       = fetch_ic_ix[11:1];
            ic_rd_hi_next = fetch_ic_ix[0];
        end else if (state == ST_FPU_WAIT && fpu_resp_valid && ret_ic_ok) begin
            ic_en         = 1'b1;
            ic_we         = 2'b00;
            ic_addr       = fetch_ic_ix[11:1];
            ic_rd_hi_next = fetch_ic_ix[0];
        end else if ((state == ST_LCACHE_RD && !(mem_is_fp && mem_is_fp64) && ret_ic_ok) ||
                     (state == ST_LCACHE_RD_HI && ret_ic_ok) ||
                     (state == ST_LCACHE_WR_LO && !mem_is_fp64 && ret_ic_ok) ||
                     (state == ST_LCACHE_WR_HI && ret_ic_ok)) begin
            ic_en         = 1'b1;
            ic_we         = 2'b00;
            ic_addr       = fetch_ic_ix[11:1];
            ic_rd_hi_next = fetch_ic_ix[0];
        end else if (state == ST_WGP_WAIT && wgp_wr_ready && !wgp_wr_en && !(mem_is_fp && mem_is_fp64) && ret_ic_ok) begin
            ic_en         = 1'b1;
            ic_we         = 2'b00;
            ic_addr       = fetch_ic_ix[11:1];
            ic_rd_hi_next = fetch_ic_ix[0];
        end else if (state == ST_MUL_WAIT && ret_ic_ok) begin
            ic_en         = 1'b1;
            ic_we         = 2'b00;
            ic_addr       = fetch_ic_ix[11:1];
            ic_rd_hi_next = fetch_ic_ix[0];
        end
    end

    // Single-Port Synchronous Locked Cache BRAM Control (integer, FP, PS, dcbz_l, multi)
    logic [31:0] lc_ea_x, lc_ea_d, lc_ea_psq, lc_ea_hi;
    logic [15:0] lc_hw_x;
    logic [7:0]  lc_str_b;
    always_comb begin
        lc_en     = 1'b0;
        lc_we     = 4'b0000;
        lc_addr   = 12'd0;
        lc_wdata  = 32'd0;
        lc_ea_x   = val_ra0 + val_rb;
        lc_ea_d   = val_ra0 + simm;
        lc_ea_psq = val_ra0 + {{20{insn[11]}}, insn[11:0]};
        lc_ea_hi  = mem_ea + {29'd0, mem_sz};
        lc_hw_x   = (xo10 == 10'd918) ? bswap16(val_rs[15:0]) : val_rs[15:0];
        case (str_byte_pos)
            2'd0: lc_str_b = gpr[multi_reg][31:24];
            2'd1: lc_str_b = gpr[multi_reg][23:16];
            2'd2: lc_str_b = gpr[multi_reg][15:8];
            2'd3: lc_str_b = gpr[multi_reg][7:0];
        endcase

        if (state == ST_EXEC) begin
            if (opcd == 6'd4) begin
                // Indexed Paired-Singles Loads: psq_lx / psq_lux
                if ((insn[6:1] == 6'd6 || insn[6:1] == 6'd38) && is_lcache_addr(lc_ea_x)) begin
                    lc_en   = 1'b1;
                    lc_addr = lc_ea_x[13:2];
                end
            end else if (opcd == 6'd31) begin
                case (xo10)
                    // Indexed Integer & FP Loads
                    10'd23, 10'd55, 10'd87, 10'd119, 10'd279, 10'd311, 10'd343, 10'd375, 10'd534, 10'd790,
                    10'd535, 10'd567, 10'd599, 10'd631: begin
                        if (is_lcache_addr(lc_ea_x)) begin
                            lc_en   = 1'b1;
                            lc_addr = lc_ea_x[13:2];
                        end
                    end
                    // Indexed Integer Stores
                    10'd151, 10'd183, 10'd215, 10'd247, 10'd407, 10'd439, 10'd662, 10'd918: begin
                        if (is_lcache_addr(lc_ea_x)) begin
                            lc_en   = 1'b1;
                            lc_addr = lc_ea_x[13:2];
                            if (xo10 == 10'd215 || xo10 == 10'd247) begin
                                lc_wdata = {4{val_rs[7:0]}};
                                case (lc_ea_x[1:0])
                                    2'd0: lc_we = 4'b1000;
                                    2'd1: lc_we = 4'b0100;
                                    2'd2: lc_we = 4'b0010;
                                    2'd3: lc_we = 4'b0001;
                                endcase
                            end else if (xo10 == 10'd407 || xo10 == 10'd439 || xo10 == 10'd918) begin
                                lc_wdata = {lc_hw_x, lc_hw_x};
                                lc_we    = lc_ea_x[1] ? 4'b0011 : 4'b1100;
                            end else begin
                                lc_wdata = (xo10 == 10'd662) ? bswap32(val_rs) : val_rs;
                                lc_we    = 4'b1111;
                            end
                        end
                    end
                    // Indexed FP Stores: stfsx/stfsux/stfdx/stfdux/stfiwx
                    10'd663, 10'd695, 10'd727, 10'd759, 10'd983: begin
                        if (msr[13] && is_lcache_addr(lc_ea_x)) begin
                            lc_en    = 1'b1;
                            lc_we    = 4'b1111;
                            lc_addr  = lc_ea_x[13:2];
                            lc_wdata = (xo10 == 10'd983) ? fpr_rd_ps0[31:0] :
                                       (xo10 == 10'd727 || xo10 == 10'd759) ? fpr_rd_ps0[63:32] : fpr_rd_ps0_f32;
                        end
                    end
                    default: ;
                endcase
            end else if (opcd == 6'd32 || opcd == 6'd33 || opcd == 6'd34 || opcd == 6'd35 ||
                         opcd == 6'd40 || opcd == 6'd41 || opcd == 6'd42 || opcd == 6'd43 ||
                         opcd == 6'd48 || opcd == 6'd49 || opcd == 6'd50 || opcd == 6'd51) begin
                // D-Form Integer & FP Loads
                if (is_lcache_addr(lc_ea_d)) begin
                    lc_en   = 1'b1;
                    lc_addr = lc_ea_d[13:2];
                end
            end else if (opcd == 6'd36 || opcd == 6'd37 || opcd == 6'd38 || opcd == 6'd39 ||
                         opcd == 6'd44 || opcd == 6'd45) begin
                // D-Form Integer Stores
                if (is_lcache_addr(lc_ea_d)) begin
                    lc_en   = 1'b1;
                    lc_addr = lc_ea_d[13:2];
                    if (opcd == 6'd38 || opcd == 6'd39) begin
                        lc_wdata = {4{val_rs[7:0]}};
                        case (lc_ea_d[1:0])
                            2'd0: lc_we = 4'b1000;
                            2'd1: lc_we = 4'b0100;
                            2'd2: lc_we = 4'b0010;
                            2'd3: lc_we = 4'b0001;
                        endcase
                    end else if (opcd == 6'd44 || opcd == 6'd45) begin
                        lc_wdata = {val_rs[15:0], val_rs[15:0]};
                        lc_we    = lc_ea_d[1] ? 4'b0011 : 4'b1100;
                    end else begin
                        lc_wdata = val_rs;
                        lc_we    = 4'b1111;
                    end
                end
            end else if (opcd == 6'd52 || opcd == 6'd53 || opcd == 6'd54 || opcd == 6'd55) begin
                // D-Form FP Stores: stfs/stfsu/stfd/stfdu
                if (msr[13] && is_lcache_addr(lc_ea_d)) begin
                    lc_en    = 1'b1;
                    lc_we    = 4'b1111;
                    lc_addr  = lc_ea_d[13:2];
                    lc_wdata = (opcd == 6'd54 || opcd == 6'd55) ? fpr_rd_ps0[63:32] : fpr_rd_ps0_f32;
                end
            end else if (opcd == 6'd56 || opcd == 6'd57) begin
                // D-Form Paired-Singles Loads: psq_l / psq_lu
                if (is_lcache_addr(lc_ea_psq)) begin
                    lc_en   = 1'b1;
                    lc_addr = lc_ea_psq[13:2];
                end
            end
        end else if (state == ST_LCACHE_RD && mem_is_fp && mem_is_fp64) begin
            // Prefetch 2nd element for lfd / psq_l (W=0)
            lc_en   = 1'b1;
            lc_addr = lc_ea_hi[13:2];
        end else if (state == ST_LCACHE_WR_LO) begin
            lc_en   = 1'b1;
            lc_addr = mem_ea[13:2];
            if (mem_sz == 3'd1) begin
                lc_wdata = {4{mem_wval[7:0]}};
                case (mem_ea[1:0])
                    2'd0: lc_we = 4'b1000;
                    2'd1: lc_we = 4'b0100;
                    2'd2: lc_we = 4'b0010;
                    2'd3: lc_we = 4'b0001;
                endcase
            end else if (mem_sz == 3'd2) begin
                lc_wdata = {mem_wval[15:0], mem_wval[15:0]};
                lc_we    = mem_ea[1] ? 4'b0011 : 4'b1100;
            end else begin
                lc_wdata = mem_wval;
                lc_we    = 4'b1111;
            end
        end else if (state == ST_LCACHE_WR_HI) begin
            lc_en   = 1'b1;
            lc_addr = lc_ea_hi[13:2];
            if (mem_sz == 3'd1) begin
                lc_wdata = {4{mem_hi_word[7:0]}};
                case (lc_ea_hi[1:0])
                    2'd0: lc_we = 4'b1000;
                    2'd1: lc_we = 4'b0100;
                    2'd2: lc_we = 4'b0010;
                    2'd3: lc_we = 4'b0001;
                endcase
            end else if (mem_sz == 3'd2) begin
                lc_wdata = {mem_hi_word[15:0], mem_hi_word[15:0]};
                lc_we    = lc_ea_hi[1] ? 4'b0011 : 4'b1100;
            end else begin
                lc_wdata = mem_hi_word;
                lc_we    = 4'b1111;
            end
        end else if (state == ST_MULTI_LOOP && is_lcache_addr(multi_ea)) begin
            if (!multi_is_load) begin
                lc_en   = 1'b1;
                lc_addr = multi_ea[13:2];
                if (multi_is_dcbz) begin
                    lc_we    = 4'b1111;
                    lc_wdata = 32'd0;
                end else if (multi_is_str) begin
                    lc_wdata = {4{lc_str_b}};
                    case (multi_ea[1:0])
                        2'd0: lc_we = 4'b1000;
                        2'd1: lc_we = 4'b0100;
                        2'd2: lc_we = 4'b0010;
                        2'd3: lc_we = 4'b0001;
                    endcase
                end else begin
                    lc_we    = 4'b1111;
                    lc_wdata = gpr[multi_reg];
                end
            end else if (!multi_wait) begin
                lc_en   = 1'b1;
                lc_addr = multi_ea[13:2];
            end
        end else if (state == ST_LC_DMA_LOAD && bus_ready) begin
            lc_en    = 1'b1;
            lc_we    = 4'b1111;
            lc_addr  = lc_dma_lc_off[13:2];
            lc_wdata = bus_rdata;
        end else if (state == ST_LC_DMA_ST_RD) begin
            lc_en    = 1'b1;
            lc_we    = 4'b0000;
            lc_addr  = lc_dma_lc_off[13:2];
        end
    end


    // Helper to check if EA hits 16 KB Locked Cache (0xE000_0000..0xE000_3FFF)
    function automatic logic is_lcache_addr(input logic [31:0] a);
        is_lcache_addr = (a[31:14] == 18'h38000);
    endfunction

    // Helper to check if BAT-translated physical address hits Write-Gather Pipe (WPAR[31:5] == PA[31:5])
    // Gated by HID2[30] (WPE). Also bridges bare-metal 0xCC00_8000 <-> 0x0C00_8000 before DBATs are active.
    function automatic logic is_wgp_addr(input logic [31:0] pa, input logic [31:0] wp, input logic wpe);
        is_wgp_addr = wpe && ((pa[31:5] == wp[31:5]) ||
                      ((pa[27:5] == 23'h600400) && (wp[27:5] == 23'h600400) &&
                       (pa[31:28] == 4'hC || pa[31:28] == 4'h0)));
    endfunction

    // -------------------------------------------------------------------------
    // Main Sequential Execution Engine
    // -------------------------------------------------------------------------
    integer i;
    logic [32:0] sum33;
    logic [31:0] alu_res;
    logic [63:0] mul_u64;
    logic signed [63:0] mul_s64;
    logic        ov_flag;
    logic        bo_ctr_ok, bo_cr_ok, take_br;
    logic [31:0] next_ctr;
    logic [31:0] br_target;
    logic [3:0]  cmp_bits;
    logic [31:0] ea_calc;
    logic [4:0]  sh_amt;
    logic [31:0] rot_val, mask_val;
    logic [31:0] spr_rval;
    logic [31:0] load_word;
    logic [31:0] load_val;
    logic [31:0] new_cr;
    logic [32:0] div_sub;
    logic [32:0] tr_res;
    logic [2:0]  q_type;
    logic [5:0]  q_scale;
    logic [2:0]  q_sz;
    logic [31:0] q_raw0, q_raw1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= ST_FETCH_REQ;
            pc          <= RESET_PC;
            boot_pc_done <= 1'b0;
            insn        <= 32'h6000_0000; // nop
            for (i = 0; i < 32; i = i + 1) gpr[i] <= 32'd0;
            cr          <= 32'd0;
            xer         <= 32'd0;
            lr          <= 32'd0;
            ctr         <= 32'd0;
            msr         <= 32'h0000_2030; // FP=1, IR=1, DR=1, EE=0
            tb          <= 64'd0;
            tb_div_cnt  <= 4'd0;
            dec         <= 32'h7FFF_FFFF;
            dec_pending <= 1'b0;
            srr0        <= 32'd0;
            srr1        <= 32'd0;
            dar         <= 32'd0;
            dsisr       <= 32'd0;
            for (i = 0; i < 4; i = i + 1) begin
                sprg[i]   <= 32'd0;
                ibat_u[i] <= 32'd0; ibat_l[i] <= 32'd0;
                dbat_u[i] <= 32'd0; dbat_l[i] <= 32'd0;
            end
            for (i = 0; i < 8; i = i + 1) gqr[i] <= 32'd0;
            for (i = 0; i < 16; i = i + 1) sr[i] <= 32'd0;
            reserve_valid    <= 1'b0;
            reserve_addr     <= 32'd0;
            bus_cached       <= 1'b1;
            cache_inval_en   <= 1'b0;
            cache_inval_addr <= 25'd0;
            ic_line_valid    <= 512'd0;
            ic_pa_r          <= 32'd0;
            ic_cached_r      <= 1'b0;
            ic_fill_cancel   <= 1'b0;
            ic_pref_valid    <= 1'b0;
            ic_pref_pa       <= 32'd0;
            ic_rd_hi         <= 1'b0;
            ic_burst_seen    <= 4'd0;
            mul_rd           <= 5'd0;
            mul_hi           <= 1'b0;
            mul_rc           <= 1'b0;
            mul_oe           <= 1'b0;
            fpu_req_fm       <= 8'd0;
            fpu_req_imm      <= 4'd0;
            fpr_wr_mode      <= 2'd0;
            mem_is_psq       <= 1'b0;
            mem_is_lwarx     <= 1'b0;
            mem_psq_type     <= 3'd0;
            mem_psq_scale    <= 6'd0;
            multi_is_str     <= 1'b0;
            str_bytes_rem    <= 6'd0;
            str_byte_pos     <= 2'd0;
            str_accum        <= 32'd0;
            hid0        <= 32'h0011_C464;
            dma_u       <= 32'd0; dma_l <= 32'd0;
            sdr1        <= 32'd0; ear   <= 32'd0; iabr <= 32'd0; dabr <= 32'd0; ictc <= 32'd0;
            thrm1       <= 32'd0; thrm2 <= 32'd0; thrm3 <= 32'd0;
            mmcr0       <= 32'd0; mmcr1 <= 32'd0;
            pmc1        <= 32'd0; pmc2  <= 32'd0; pmc3 <= 32'd0; pmc4 <= 32'd0; sia <= 32'd0;
            lc_dma_mem_addr  <= 32'd0;
            lc_dma_lc_off    <= 14'd0;
            lc_dma_words_rem <= 11'd0;
            hid1        <= 32'h8000_0000;
            hid2        <= 32'h6000_0000; // PSE=1, WPE=1
            wpar        <= 32'hCC00_8000;
            l2cr        <= 32'd0;

            bus_req     <= 1'b0;
            bus_we      <= 1'b0;
            bus_size    <= 3'd4;
            bus_addr    <= 32'd0;
            bus_wdata   <= 32'd0;

            wgp_wr_en   <= 1'b0;
            wgp_wr_size <= 3'd4;
            wgp_wr_data <= 32'd0;
            wgp_flush   <= 1'b0;

            fpu_req_valid <= 1'b0;
            fpu_req_opcd  <= 6'd0;
            fpu_req_xo    <= 10'd0;
            fpu_req_frd   <= 5'd0;
            fpu_req_fra   <= 5'd0;
            fpu_req_frb   <= 5'd0;
            fpu_req_frc   <= 5'd0;
            fpu_req_rc    <= 1'b0;
            fpr_wr_en     <= 1'b0;
            cache_inval_en<= 1'b0;
            fpr_wr_idx    <= 5'd0;
            fpr_wr_data   <= 64'd0;
            fpr_rd_idx    <= 5'd0;

            mem_ea        <= 32'd0;
            mem_sz        <= 3'd4;
            mem_is_load   <= 1'b0;
            mem_sign_ext  <= 1'b0;
            mem_bswap     <= 1'b0;
            mem_update    <= 1'b0;
            mem_is_fp     <= 1'b0;
            mem_is_fp64   <= 1'b0;
            mem_reg       <= 5'd0;
            mem_ra        <= 5'd0;
            mem_wval      <= 32'd0;
            mem_hi_word   <= 32'd0;
            psq_st_f0 <= 32'd0; psq_st_f1 <= 32'd0; psq_st_paddr <= 32'd0; psq_st_cached <= 1'b0;

            multi_is_load <= 1'b0;
            multi_is_dcbz <= 1'b0;
            multi_reg     <= 5'd0;
            multi_cnt     <= 4'd0;
            multi_ea      <= 32'd0;
            multi_wait    <= 1'b0;

            div_signed    <= 1'b0;
            div_rc        <= 1'b0;
            div_oe        <= 1'b0;
            div_neg_q     <= 1'b0;
            div_neg_a     <= 1'b0;
            div_rd        <= 5'd0;
            div_step      <= 6'd0;
            div_dividend  <= 32'd0;
            div_divisor   <= 32'd0;
            div_rem       <= 32'd0;
            div_quot      <= 32'd0;
            div_zero      <= 1'b0;
            div_ovf       <= 1'b0;

            dbg_insn    <= 32'd0;
            dbg_retired <= 1'b0;
            dbg_halted  <= 1'b0;
        end else begin
            // Clear 1-cycle pulses
            dbg_retired   <= 1'b0;
            wgp_wr_en     <= 1'b0;
            wgp_flush     <= 1'b0;
            fpu_req_valid <= 1'b0;
            fpr_wr_en     <= 1'b0;
            cache_inval_en<= 1'b0;

            // Track 64-bit I$ BRAM word-half selector on every read
            if (ic_en && (ic_we == 2'b00)) begin
                ic_rd_hi <= ic_rd_hi_next;
            end

            // Track 32B I$ burst fill beats & clear old line_valid before overwriting (prevents Silent Bug C2!)
            if (ic_burst_wr_ok) begin
                ic_burst_seen[ic_burst_idx]   <= 1'b1;
                ic_line_valid[bus_addr[13:5]] <= 1'b0;
            end

            // Tag-checked 1-cycle L1 I-Cache coherency (zero tag-blind evictions!)
            if (cache_inval_all) begin
                ic_line_valid  <= 512'd0;
                ic_fill_cancel <= 1'b1;
                ic_pref_valid  <= 1'b0;
            end else begin
                if (dma_snoop_en) begin
                    if (state == ST_FETCH_WAIT && (dma_snoop_addr[24:5] == bus_addr[24:5]))
                        ic_fill_cancel <= 1'b1;
                    // Simultaneous DMA snoop + CPU store: safely clear store's 32B line valid bit
                    if (store_ic_active)
                        ic_line_valid[bus_addr[13:5]] <= 1'b0;
                end
                if (di_ic_inval_en) begin
                    if (di_ic_tag_hit)
                        ic_line_valid[di_ic_inval_addr[13:5]] <= 1'b0;
                    if (state == ST_FETCH_WAIT && (di_ic_inval_addr == bus_addr[24:5]))
                        ic_fill_cancel <= 1'b1;
                    if (ic_pref_pa[24:5] == di_ic_inval_addr)
                        ic_pref_valid <= 1'b0;
                end
            end

            // Free-running Timebase & Decrementer @ exact 40.5 MHz (81 MHz / TB_CLK_DIV)
            if (cpu_enable) begin
                if (TB_CLK_DIV <= 1 || tb_div_cnt >= 4'(TB_CLK_DIV - 1)) begin
                    tb_div_cnt <= 4'd0;
                    tb <= tb + 64'd1;
                    if (dec == 32'd0) begin
                        dec <= 32'hFFFF_FFFF;
                        dec_pending <= 1'b1;
                    end else begin
                        dec <= dec - 32'd1;
                    end
                end else begin
                    tb_div_cnt <= tb_div_cnt + 4'd1;
                end
            end

            case (state)
                // -------------------------------------------------------------
                // FETCH
                // -------------------------------------------------------------
                ST_FETCH_REQ: begin
                    if (!boot_pc_done) begin
                        boot_pc_done <= 1'b1;
                        if (boot_pc != 32'd0) pc <= boot_pc;
                    end else if (cpu_enable && !dbg_halted) begin
                        if (irq_take_ext) begin
                            srr0 <= pc;
                            srr1 <= msr & 32'h0000_FF73;
                            msr  <= msr & 32'h0004_0040; // Real mode: clear EE/IR/DR/PR/FP/SE/BE/RI
                            pc   <= msr[6] ? 32'hFFF0_0500 : 32'h0000_0500;
                        end else if (irq_take_dec) begin
                            dec_pending <= 1'b0;
                            srr0 <= pc;
                            srr1 <= msr & 32'h0000_FF73;
                            msr  <= msr & 32'h0004_0040;
                            pc   <= msr[6] ? 32'hFFF0_0900 : 32'h0000_0900;
                        end else if (fetch_ic_hit) begin
                            ic_pa_r     <= fetch_tr_w[31:0];
                            ic_cached_r <= 1'b1;
                            state       <= ST_IC_CHK;
                        end else begin
                            ic_pa_r        <= fetch_tr_w[31:0];
                            ic_cached_r    <= fetch_tr_w[32];
                            ic_fill_cancel <= 1'b0;
                            ic_burst_seen  <= 4'd0;
                            bus_req        <= 1'b1;
                            bus_we         <= 1'b0;
                            bus_size       <= 3'd4;
                            bus_cached     <= fetch_tr_w[32];
                            bus_addr       <= fetch_tr_w[31:0];
                            state          <= ST_FETCH_WAIT;
                        end
                    end
                end

                ST_IC_CHK: begin
                    if (cache_inval_all ||
                        (dma_snoop_en   && (dma_snoop_addr[24:3] == ic_pa_r[24:3])) ||
                        (di_ic_inval_en && (di_ic_inval_addr     == ic_pa_r[24:5]))) begin
                        // Snoop/inval hit exact prefetched word -> re-fetch cleanly!
                        ic_pref_valid <= 1'b0;
                        state         <= ST_FETCH_REQ;
                    end else begin
                        insn       <= ic_rdata;
                        dbg_insn   <= ic_rdata;
                        fpr_rd_idx <= ic_rdata[25:21];
                        if (seq_ic_hit) begin
                            ic_pref_valid <= 1'b1;
                            ic_pref_pa    <= {ic_pa_r[31:14], seq_ic_ix, 2'b00};
                        end else begin
                            ic_pref_valid <= 1'b0;
                        end
                        state      <= ST_EXEC;
                    end
                end

                ST_FETCH_WAIT: begin
                    if (bus_ready) begin
                        bus_req  <= 1'b0;
                        insn     <= bus_rdata;
                        dbg_insn <= bus_rdata;
                        fpr_rd_idx <= bus_rdata[25:21]; // Pre-index FPR for stfs/stfd
                        if (ic_fill_ok) begin
                            ic_line_valid[bus_addr[13:5]] <= 1'b1;
                        end
                        state    <= ST_EXEC;
                    end
                end

                // -------------------------------------------------------------
                // EXECUTE
                // -------------------------------------------------------------
                ST_EXEC: begin
                    if (sync_stall) begin
                        // Wait for posted CPU MEM1 writes to drain to DDR4 before retiring sync!
                        ic_pref_valid <= 1'b0;
                        state         <= ST_EXEC;
                    end else begin
                    // Default: advance PC by 4; take 1.0-CPI prefetched ST_EXEC->ST_EXEC for pure ALU / not-taken branches,
                    // or 2-cycle direct ST_IC_CHK for taken branches & non-prefetched I$ hits!
                    pc            <= pc + 32'd4;
                    dbg_retired   <= 1'b1;
                    ic_pref_valid <= 1'b0;
                    if ((is_simple_alu_op || (br_is_op && !br_taken_c)) && pref_usable) begin
                        insn       <= ic_rdata;
                        dbg_insn   <= ic_rdata;
                        fpr_rd_idx <= ic_rdata[25:21];
                        ic_pa_r    <= ic_pref_pa;
                        if (pref_next_hit) begin
                            ic_pref_valid <= 1'b1;
                            ic_pref_pa    <= {ic_pref_pa[31:14], pref_next_ix, 2'b00};
                        end
                        state      <= ST_EXEC;
                    end else if (seq_ic_hit && is_simple_alu_op) begin
                        ic_pa_r     <= {ic_pa_r[31:14], seq_ic_ix, 2'b00};
                        ic_cached_r <= 1'b1;
                        state       <= ST_IC_CHK;
                    end else if (br_is_op && br_ic_hit) begin
                        ic_pa_r     <= br_tr_w[31:0];
                        ic_cached_r <= 1'b1;
                        state       <= ST_IC_CHK;
                    end else begin
                        state       <= ST_FETCH_REQ;
                    end

                    if (is_fp_insn && !msr[13]) begin
                        // Floating-Point Unavailable Exception (0x0800) — Dolphin OS lazy FPU context switching
                        srr0        <= pc;
                        srr1        <= msr & 32'h0000_FF73;
                        msr         <= msr & 32'h0004_0040;
                        pc          <= msr[6] ? 32'hFFF0_0800 : 32'h0000_0800;
                        dbg_retired <= 1'b0;
                        state       <= ST_FETCH_REQ;
                    end else case (opcd)
                        // -----------------------------------------------------
                        // op 3: twi (trap word immediate — used as sim halt if twi 31,0,0)
                        // -----------------------------------------------------
                        6'd3: begin
                            if (insn == 32'h0FE0_0000) begin
                                dbg_halted <= 1'b1;
                                pc         <= pc;
                            end
                        end

                        // -----------------------------------------------------
                        // op 4: Gekko Paired-Singles (ps_*)
                        // -----------------------------------------------------
                        6'd4: begin
                            if (xo10 == 10'd1014) begin // dcbz_l
                                ea_calc       = (val_ra0 + val_rb) & 32'hFFFF_FFE0;
                                multi_is_load <= 1'b0;
                                multi_is_dcbz <= 1'b1;
                                    multi_is_str  <= 1'b0;
                                multi_is_str  <= 1'b0;
                                multi_cnt     <= 4'd8;
                                multi_ea      <= ea_calc;
                                multi_wait    <= 1'b0;
                                dbg_retired   <= 1'b0;
                                state         <= ST_MULTI_LOOP;
                            end else if (insn[6:1] == 6'd6 || insn[6:1] == 6'd38) begin
                                q_type  = gqr[insn[9:7]][18:16];
                                q_scale = gqr[insn[9:7]][29:24];
                                q_sz    = gqr_elem_size(q_type);
                                ea_calc = val_ra0 + val_rb;
                                tr_res  = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                                mem_ea        <= ea_calc;
                                mem_is_load   <= 1'b1;
                                mem_is_fp     <= 1'b1;
                                mem_is_psq    <= 1'b1;
                                mem_is_lwarx  <= 1'b0;
                                mem_is_fp64   <= !insn[10];
                                mem_psq_type  <= q_type;
                                mem_psq_scale <= q_scale;
                                mem_reg       <= rD;
                                mem_ra        <= rA;
                                mem_update    <= (insn[6:1] == 6'd38);
                                mem_sz        <= q_sz;
                                dbg_retired   <= 1'b0;
                                if (is_lcache_addr(ea_calc)) begin
                                    state <= ST_LCACHE_RD;
                                end else begin
                                    bus_req    <= 1'b1;
                                    bus_we     <= 1'b0;
                                    bus_size   <= q_sz;
                                    bus_cached <= tr_res[32];
                                    bus_addr   <= tr_res[31:0];
                                    state      <= ST_MEM_WAIT;
                                end
                            end else if (insn[6:1] == 6'd7 || insn[6:1] == 6'd39) begin
                                q_type  = gqr[insn[9:7]][2:0];
                                q_scale = gqr[insn[9:7]][13:8];
                                q_sz    = gqr_elem_size(q_type);
                                ea_calc = val_ra0 + val_rb;
                                tr_res  = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                                mem_ea        <= ea_calc;
                                mem_is_load   <= 1'b0;
                                mem_is_fp     <= 1'b1;
                                mem_is_psq    <= 1'b1;
                                mem_is_lwarx  <= 1'b0;
                                mem_is_fp64   <= !insn[10];
                                mem_psq_type  <= q_type;
                                mem_psq_scale <= q_scale;
                                mem_reg       <= rS;
                                mem_ra        <= rA;
                                mem_update    <= (insn[6:1] == 6'd39);
                                mem_sz        <= q_sz;
                                psq_st_f0     <= fpr_rd_ps0_f32;
                                psq_st_f1     <= fpr_rd_ps1_f32;
                                psq_st_paddr  <= tr_res[31:0];
                                psq_st_cached <= tr_res[32];
                                dbg_retired   <= 1'b0;
                                state         <= ST_PSQ_ST_PREP;
                            end else begin
                                fpu_req_valid <= 1'b1;
                                fpu_req_opcd  <= 6'd4;
                                fpu_req_xo    <= xo10;
                                fpu_req_frd   <= rD;
                                fpu_req_fra   <= rA;
                                fpu_req_frb   <= rB;
                                fpu_req_frc   <= rC;
                                fpu_req_rc    <= rc_f;
                                dbg_retired   <= 1'b0;
                                state         <= ST_FPU_WAIT;
                            end
                        end

                        // -----------------------------------------------------
                        // op 7: mulli (pipelined 33x33 DSP48E2 -> ST_MUL_P1 -> ST_MUL_WAIT)
                        // -----------------------------------------------------
                        6'd7: begin
                            mul_rd      <= rD;
                            mul_hi      <= 1'b0;
                            mul_rc      <= 1'b0;
                            mul_oe      <= 1'b0;
                            dbg_retired <= 1'b0;
                            state       <= ST_MUL_P1;
                        end

                        // -----------------------------------------------------
                        // op 8: subfic (rD = simm - rA, CA = carry(~rA + simm + 1))
                        // -----------------------------------------------------
                        6'd8: begin
                            sum33   = {1'b0, ~val_ra} + {1'b0, simm} + 33'd1;
                            gpr[rD] <= sum33[31:0];
                            xer[29] <= sum33[32];
                        end

                        // -----------------------------------------------------
                        // op 10: cmpli
                        // -----------------------------------------------------
                        6'd10: begin
                            if (val_ra < uimm)      cmp_bits = {3'b100, xer[31]};
                            else if (val_ra > uimm) cmp_bits = {3'b010, xer[31]};
                            else                    cmp_bits = {3'b001, xer[31]};
                            cr[31 - 4*crfD -: 4] <= cmp_bits;
                        end

                        // -----------------------------------------------------
                        // op 11: cmpi
                        // -----------------------------------------------------
                        6'd11: begin
                            if ($signed(val_ra) < $signed(simm))      cmp_bits = {3'b100, xer[31]};
                            else if ($signed(val_ra) > $signed(simm)) cmp_bits = {3'b010, xer[31]};
                            else                                      cmp_bits = {3'b001, xer[31]};
                            cr[31 - 4*crfD -: 4] <= cmp_bits;
                        end

                        // -----------------------------------------------------
                        // op 12 / 13: addic / addic.
                        // -----------------------------------------------------
                        6'd12, 6'd13: begin
                            sum33   = {1'b0, val_ra} + {1'b0, simm};
                            gpr[rD] <= sum33[31:0];
                            xer[29] <= sum33[32];
                            if (opcd == 6'd13)
                                cr[31:28] <= calc_cr0(sum33[31:0], xer[31]);
                        end

                        // -----------------------------------------------------
                        // op 14: addi (li when rA==0)
                        // -----------------------------------------------------
                        6'd14: begin
                            gpr[rD] <= val_ra0 + simm;
                        end

                        // -----------------------------------------------------
                        // op 15: addis (lis when rA==0)
                        // -----------------------------------------------------
                        6'd15: begin
                            gpr[rD] <= val_ra0 + {imm16, 16'd0};
                        end

                        // -----------------------------------------------------
                        // op 16: bc / bca / bcl / bcla
                        // -----------------------------------------------------
                        6'd16: begin
                            next_ctr  = rD[2] ? ctr : (ctr - 32'd1);
                            if (!rD[2]) ctr <= next_ctr;
                            bo_ctr_ok = rD[2] || ((next_ctr != 32'd0) ^ rD[1]);
                            bo_cr_ok  = rD[4] || (cr[31 - rA] == rD[3]);
                            take_br   = bo_ctr_ok && bo_cr_ok;
                            if (insn[0]) lr <= pc + 32'd4;
                            br_target = {{16{insn[15]}}, insn[15:2], 2'b00};
                            if (take_br)
                                pc <= insn[1] ? br_target : (pc + br_target);
                        end

                        // -----------------------------------------------------
                        // op 17: sc (System Call -> vector 0x0C00)
                        // -----------------------------------------------------
                        6'd17: begin
                            srr0 <= pc + 32'd4;
                            srr1 <= msr & 32'h0000_FF73;
                            msr  <= msr & 32'h0004_0040;
                            pc   <= msr[6] ? 32'hFFF0_0C00 : 32'h0000_0C00;
                        end

                        // -----------------------------------------------------
                        // op 18: b / ba / bl / bla
                        // -----------------------------------------------------
                        6'd18: begin
                            if (insn[0]) lr <= pc + 32'd4;
                            br_target = {{6{insn[25]}}, insn[25:2], 2'b00};
                            pc <= insn[1] ? br_target : (pc + br_target);
                        end

                        // -----------------------------------------------------
                        // op 19: CR Logical, bclr, bcctr, rfi, isync
                        // -----------------------------------------------------
                        6'd19: begin
                            case (xo10)
                                10'd0: begin // mcrf
                                    cr[31 - 4*crfD -: 4] <= cr[31 - 4*crfS -: 4];
                                end
                                10'd16: begin // bclr / bclrl
                                    next_ctr  = rD[2] ? ctr : (ctr - 32'd1);
                                    if (!rD[2]) ctr <= next_ctr;
                                    bo_ctr_ok = rD[2] || ((next_ctr != 32'd0) ^ rD[1]);
                                    bo_cr_ok  = rD[4] || (cr[31 - rA] == rD[3]);
                                    if (insn[0]) lr <= pc + 32'd4;
                                    if (bo_ctr_ok && bo_cr_ok)
                                        pc <= {lr[31:2], 2'b00};
                                end
                                10'd33:  cr[31 - rD] <= ~(cr[31 - rA] | cr[31 - rB]);  // crnor
                                10'd50: begin // rfi
                                    msr <= (msr & ~32'h0000_FF73) | (srr1 & 32'h0000_FF73);
                                    pc  <= {srr0[31:2], 2'b00};
                                end
                                10'd129: cr[31 - rD] <= cr[31 - rA] & ~cr[31 - rB];    // crandc
                                10'd150: ;                                             // isync
                                10'd193: cr[31 - rD] <= cr[31 - rA] ^ cr[31 - rB];     // crxor
                                10'd225: cr[31 - rD] <= ~(cr[31 - rA] & cr[31 - rB]);  // crnand
                                10'd257: cr[31 - rD] <= cr[31 - rA] & cr[31 - rB];     // crand
                                10'd289: cr[31 - rD] <= ~(cr[31 - rA] ^ cr[31 - rB]);  // creqv
                                10'd417: cr[31 - rD] <= cr[31 - rA] | ~cr[31 - rB];    // crorc
                                10'd449: cr[31 - rD] <= cr[31 - rA] | cr[31 - rB];     // cror
                                10'd528: begin // bcctr / bcctrl
                                    bo_cr_ok = rD[4] || (cr[31 - rA] == rD[3]);
                                    if (insn[0]) lr <= pc + 32'd4;
                                    if (bo_cr_ok)
                                        pc <= {ctr[31:2], 2'b00};
                                end
                                default: ;
                            endcase
                        end

                        // -----------------------------------------------------
                        // op 20: rlwimi / rlwimi.
                        // -----------------------------------------------------
                        6'd20: begin
                            rot_val  = rotl32(val_rs, sh_f);
                            mask_val = ppc_mask(mb_f, me_f);
                            alu_res  = (rot_val & mask_val) | (val_ra & ~mask_val);
                            gpr[rA] <= alu_res;
                            if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                        end

                        // -----------------------------------------------------
                        // op 21: rlwinm / rlwinm.
                        // -----------------------------------------------------
                        6'd21: begin
                            rot_val  = rotl32(val_rs, sh_f);
                            mask_val = ppc_mask(mb_f, me_f);
                            alu_res  = rot_val & mask_val;
                            gpr[rA] <= alu_res;
                            if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                        end

                        // -----------------------------------------------------
                        // op 23: rlwnm / rlwnm.
                        // -----------------------------------------------------
                        6'd23: begin
                            rot_val  = rotl32(val_rs, val_rb[4:0]);
                            mask_val = ppc_mask(mb_f, me_f);
                            alu_res  = rot_val & mask_val;
                            gpr[rA] <= alu_res;
                            if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                        end

                        // -----------------------------------------------------
                        // op 24..29: Immediate Logic (ori, oris, xori, xoris, andi., andis.)
                        // -----------------------------------------------------
                        6'd24: gpr[rA] <= val_rs | uimm;
                        6'd25: gpr[rA] <= val_rs | {imm16, 16'd0};
                        6'd26: gpr[rA] <= val_rs ^ uimm;
                        6'd27: gpr[rA] <= val_rs ^ {imm16, 16'd0};
                        6'd28: begin
                            alu_res  = val_rs & uimm;
                            gpr[rA]  <= alu_res;
                            cr[31:28] <= calc_cr0(alu_res, xer[31]);
                        end
                        6'd29: begin
                            alu_res  = val_rs & {imm16, 16'd0};
                            gpr[rA]  <= alu_res;
                            cr[31:28] <= calc_cr0(alu_res, xer[31]);
                        end

                        // -----------------------------------------------------
                        // op 31: Extended ALU / Compare / SPR / Indexed Mem
                        // -----------------------------------------------------
                        6'd31: begin
                            case (xo10)
                                10'd0: begin // cmp
                                    if ($signed(val_ra) < $signed(val_rb))      cmp_bits = {3'b100, xer[31]};
                                    else if ($signed(val_ra) > $signed(val_rb)) cmp_bits = {3'b010, xer[31]};
                                    else                                        cmp_bits = {3'b001, xer[31]};
                                    cr[31 - 4*crfD -: 4] <= cmp_bits;
                                end
                                10'd32: begin // cmpl
                                    if (val_ra < val_rb)      cmp_bits = {3'b100, xer[31]};
                                    else if (val_ra > val_rb) cmp_bits = {3'b010, xer[31]};
                                    else                      cmp_bits = {3'b001, xer[31]};
                                    cr[31 - 4*crfD -: 4] <= cmp_bits;
                                end
                                10'd19: begin // mfcr
                                    gpr[rD] <= cr;
                                end
                                10'd83: begin // mfmsr
                                    gpr[rD] <= msr;
                                end
                                10'd144: begin // mtcrf
                                    new_cr = cr;
                                    for (i = 0; i < 8; i = i + 1) begin
                                        if (insn[19 - i])
                                            new_cr[31 - 4*i -: 4] = val_rs[31 - 4*i -: 4];
                                    end
                                    cr <= new_cr;
                                end
                                10'd146: begin // mtmsr
                                    msr <= val_rs;
                                end
                                10'd24: begin // slw
                                    alu_res = val_rb[5] ? 32'd0 : (val_rs << val_rb[4:0]);
                                    gpr[rA] <= alu_res;
                                    if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                                end
                                10'd26: begin // cntlzw
                                    alu_res = cntlzw32(val_rs);
                                    gpr[rA] <= alu_res;
                                    if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                                end
                                10'd28: begin // and
                                    alu_res = val_rs & val_rb;
                                    gpr[rA] <= alu_res;
                                    if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                                end
                                10'd60: begin // andc
                                    alu_res = val_rs & ~val_rb;
                                    gpr[rA] <= alu_res;
                                    if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                                end
                                10'd124: begin // nor
                                    alu_res = ~(val_rs | val_rb);
                                    gpr[rA] <= alu_res;
                                    if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                                end
                                10'd284: begin // eqv
                                    alu_res = ~(val_rs ^ val_rb);
                                    gpr[rA] <= alu_res;
                                    if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                                end
                                10'd316: begin // xor
                                    alu_res = val_rs ^ val_rb;
                                    gpr[rA] <= alu_res;
                                    if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                                end
                                10'd412: begin // orc
                                    alu_res = val_rs | ~val_rb;
                                    gpr[rA] <= alu_res;
                                    if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                                end
                                10'd444: begin // or
                                    alu_res = val_rs | val_rb;
                                    gpr[rA] <= alu_res;
                                    if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                                end
                                10'd476: begin // nand
                                    alu_res = ~(val_rs & val_rb);
                                    gpr[rA] <= alu_res;
                                    if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                                end
                                10'd512: begin // mcrxr
                                    cr[31 - 4*crfD -: 4] <= xer[31:28];
                                    xer[31:28]           <= 4'd0;
                                end
                                10'd536: begin // srw
                                    alu_res = val_rb[5] ? 32'd0 : (val_rs >> val_rb[4:0]);
                                    gpr[rA] <= alu_res;
                                    if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                                end
                                10'd792: begin // sraw
                                    if (val_rb[5]) begin
                                        alu_res = {32{val_rs[31]}};
                                        xer[29] <= val_rs[31];
                                    end else begin
                                        alu_res = $signed(val_rs) >>> val_rb[4:0];
                                        xer[29] <= val_rs[31] && ((val_rs & ((32'd1 << val_rb[4:0]) - 32'd1)) != 32'd0);
                                    end
                                    gpr[rA] <= alu_res;
                                    if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                                end
                                10'd824: begin // srawi
                                    alu_res = $signed(val_rs) >>> sh_f;
                                    xer[29] <= val_rs[31] && ((val_rs & ((32'd1 << sh_f) - 32'd1)) != 32'd0);
                                    gpr[rA] <= alu_res;
                                    if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                                end
                                10'd922: begin // extsh
                                    alu_res = {{16{val_rs[15]}}, val_rs[15:0]};
                                    gpr[rA] <= alu_res;
                                    if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                                end
                                10'd954: begin // extsb
                                    alu_res = {{24{val_rs[7]}}, val_rs[7:0]};
                                    gpr[rA] <= alu_res;
                                    if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                                end

                                // ---------------------------------------------
                                // SPR Read / Write & Timebase
                                // ---------------------------------------------
                                10'd339, 10'd371: begin // mfspr / mftb
                                    case (spr_n)
                                        10'd1:   spr_rval = xer;
                                        10'd8:   spr_rval = lr;
                                        10'd9:   spr_rval = ctr;
                                        10'd18:  spr_rval = dsisr;
                                        10'd19:  spr_rval = dar;
                                        10'd22:  spr_rval = dec;
                                        10'd26:  spr_rval = srr0;
                                        10'd27:  spr_rval = srr1;
                                        10'd268: spr_rval = tb[31:0];
                                        10'd269: spr_rval = tb[63:32];
                                        10'd272: spr_rval = sprg[0];
                                        10'd273: spr_rval = sprg[1];
                                        10'd274: spr_rval = sprg[2];
                                        10'd275: spr_rval = sprg[3];
                                        10'd287: spr_rval = GEKKO_PVR_VALUE;
                                        10'd528: spr_rval = ibat_u[0]; 10'd529: spr_rval = ibat_l[0];
                                        10'd530: spr_rval = ibat_u[1]; 10'd531: spr_rval = ibat_l[1];
                                        10'd532: spr_rval = ibat_u[2]; 10'd533: spr_rval = ibat_l[2];
                                        10'd534: spr_rval = ibat_u[3]; 10'd535: spr_rval = ibat_l[3];
                                        10'd536: spr_rval = dbat_u[0]; 10'd537: spr_rval = dbat_l[0];
                                        10'd538: spr_rval = dbat_u[1]; 10'd539: spr_rval = dbat_l[1];
                                        10'd540: spr_rval = dbat_u[2]; 10'd541: spr_rval = dbat_l[2];
                                        10'd542: spr_rval = dbat_u[3]; 10'd543: spr_rval = dbat_l[3];
                                        10'd912: spr_rval = gqr[0]; 10'd913: spr_rval = gqr[1];
                                        10'd914: spr_rval = gqr[2]; 10'd915: spr_rval = gqr[3];
                                        10'd916: spr_rval = gqr[4]; 10'd917: spr_rval = gqr[5];
                                        10'd918: spr_rval = gqr[6]; 10'd919: spr_rval = gqr[7];
                                        10'd25:  spr_rval = sdr1;
                                        10'd282: spr_rval = ear;
                                        10'd920: spr_rval = hid2;
                                        10'd921: spr_rval = {wpar[31:5], 4'd0, wgp_not_empty};
                                        10'd922: spr_rval = dma_u;
                                        10'd923: spr_rval = dma_l;
                                        10'd936, 10'd952: spr_rval = mmcr0;
                                        10'd937, 10'd953: spr_rval = pmc1;
                                        10'd938, 10'd954: spr_rval = pmc2;
                                        10'd939, 10'd955: spr_rval = sia;
                                        10'd940, 10'd956: spr_rval = mmcr1;
                                        10'd941, 10'd957: spr_rval = pmc3;
                                        10'd942, 10'd958: spr_rval = pmc4;
                                        10'd1008: spr_rval = hid0;
                                        10'd1009: spr_rval = hid1;
                                        10'd1010: spr_rval = iabr;
                                        10'd1013: spr_rval = dabr;
                                        10'd1017: spr_rval = l2cr;
                                        10'd1019: spr_rval = ictc;
                                        10'd1020: spr_rval = thrm1 | 32'h0000_0002;
                                        10'd1021: spr_rval = thrm2 | 32'h0000_0002;
                                        10'd1022: spr_rval = thrm3;
                                        default:  spr_rval = 32'd0;
                                    endcase
                                    gpr[rD] <= spr_rval;
                                end

                                10'd467: begin // mtspr
                                    case (spr_n)
                                        10'd1:   xer      <= val_rs;
                                        10'd8:   lr       <= val_rs;
                                        10'd9:   ctr      <= val_rs;
                                        10'd18:  dsisr    <= val_rs;
                                        10'd19:  dar      <= val_rs;
                                        10'd22:  begin dec <= val_rs; dec_pending <= 1'b0; end
                                        10'd26:  srr0     <= val_rs;
                                        10'd27:  srr1     <= val_rs;
                                        10'd272: sprg[0]  <= val_rs;
                                        10'd273: sprg[1]  <= val_rs;
                                        10'd274: sprg[2]  <= val_rs;
                                        10'd275: sprg[3]  <= val_rs;
                                        10'd284: tb[31:0] <= val_rs;
                                        10'd285: tb[63:32]<= val_rs;
                                        10'd528: begin ibat_u[0]<= val_rs; ic_line_valid <= 512'd0; end
                                        10'd529: begin ibat_l[0]<= val_rs; ic_line_valid <= 512'd0; end
                                        10'd530: begin ibat_u[1]<= val_rs; ic_line_valid <= 512'd0; end
                                        10'd531: begin ibat_l[1]<= val_rs; ic_line_valid <= 512'd0; end
                                        10'd532: begin ibat_u[2]<= val_rs; ic_line_valid <= 512'd0; end
                                        10'd533: begin ibat_l[2]<= val_rs; ic_line_valid <= 512'd0; end
                                        10'd534: begin ibat_u[3]<= val_rs; ic_line_valid <= 512'd0; end
                                        10'd535: begin ibat_l[3]<= val_rs; ic_line_valid <= 512'd0; end
                                        10'd536: dbat_u[0]<= val_rs; 10'd537: dbat_l[0]<= val_rs;
                                        10'd538: dbat_u[1]<= val_rs; 10'd539: dbat_l[1]<= val_rs;
                                        10'd540: dbat_u[2]<= val_rs; 10'd541: dbat_l[2]<= val_rs;
                                        10'd542: dbat_u[3]<= val_rs; 10'd543: dbat_l[3]<= val_rs;
                                        10'd912: gqr[0]   <= val_rs; 10'd913: gqr[1]   <= val_rs;
                                        10'd914: gqr[2]   <= val_rs; 10'd915: gqr[3]   <= val_rs;
                                        10'd916: gqr[4]   <= val_rs; 10'd917: gqr[5]   <= val_rs;
                                        10'd918: gqr[6]   <= val_rs; 10'd919: gqr[7]   <= val_rs;
                                        10'd25:  sdr1     <= val_rs;
                                        10'd282: ear      <= val_rs;
                                        10'd920: hid2     <= val_rs;
                                        10'd921: begin wpar <= val_rs & 32'hFFFF_FFE0; wgp_flush <= 1'b1; end
                                        10'd922: dma_u    <= val_rs;
                                        10'd923: begin
                                            dma_l <= val_rs & 32'hFFFF_FFFC;
                                            if (val_rs[1]) begin
                                                logic [6:0] nblk;
                                                nblk = {dma_u[4:0], val_rs[3:2]};
                                                lc_dma_mem_addr  <= {dma_u[31:5], 5'b00000};
                                                lc_dma_lc_off    <= {val_rs[13:5], 5'b00000};
                                                lc_dma_words_rem <= (nblk == 7'd0) ? 11'd1024 : {1'b0, nblk, 3'b000};
                                                dbg_retired      <= 1'b0;
                                                if (val_rs[4]) begin
                                                    // Load: MEM1 -> Locked Cache
                                                    bus_req    <= 1'b1;
                                                    bus_we     <= 1'b0;
                                                    bus_size   <= 3'd4;
                                                    bus_addr   <= {dma_u[31:5], 5'b00000};
                                                    bus_cached <= 1'b0;
                                                    state      <= ST_LC_DMA_LOAD;
                                                end else begin
                                                    // Store: Locked Cache -> MEM1
                                                    state      <= ST_LC_DMA_ST_RD;
                                                end
                                            end
                                        end
                                        10'd952: mmcr0    <= val_rs;
                                        10'd953: pmc1     <= val_rs;
                                        10'd954: pmc2     <= val_rs;
                                        10'd955: sia      <= val_rs;
                                        10'd956: mmcr1    <= val_rs;
                                        10'd957: pmc3     <= val_rs;
                                        10'd958: pmc4     <= val_rs;
                                        10'd1008: begin hid0 <= val_rs; if (val_rs[11]) ic_line_valid <= 512'd0; end
                                        10'd1010: iabr    <= val_rs;
                                        10'd1013: dabr    <= val_rs;
                                        10'd1017: l2cr    <= val_rs;
                                        10'd1019: ictc    <= val_rs;
                                        10'd1020: thrm1   <= val_rs;
                                        10'd1021: thrm2   <= val_rs;
                                        10'd1022: thrm3   <= val_rs;
                                        default: ;
                                    endcase
                                end

                                // ---------------------------------------------
                                // Segment Regs, TLB, Trap, Atomic lwarx/stwcx., Cache, String & Indexed FP
                                // ---------------------------------------------
                                10'd4, 10'd306, 10'd54, 10'd246, 10'd278, 10'd598, 10'd854: ;

                                10'd86, 10'd470, 10'd982: begin // dcbf (86) / dcbi (470) / icbi (982)
                                    ea_calc = val_ra0 + val_rb;
                                    tr_res  = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                                    if (xo10 == 10'd982) begin
                                        // icbi: invalidate 32B L1 I$ line ONLY (do NOT nuke L1 D$ / L2!)
                                        ic_line_valid[tr_res[13:5]] <= 1'b0;
                                    end else begin
                                        // dcbf / dcbi: invalidate 32B L1 D$ + L2 line ONLY (do NOT wipe L1 I$!)
                                        cache_inval_en   <= 1'b1;
                                        cache_inval_addr <= tr_res[24:0];
                                    end
                                end

                                10'd210: sr[insn[19:16]] <= val_rs;   // mtsr
                                10'd595: gpr[rD] <= sr[insn[19:16]];  // mfsr

                                10'd20: begin // lwarx
                                    ea_calc      = val_ra0 + val_rb;
                                    tr_res       = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                                    reserve_valid<= 1'b1;
                                    reserve_addr <= tr_res[31:0];
                                    mem_ea       <= ea_calc;
                                    mem_is_load  <= 1'b1;
                                    mem_is_fp    <= 1'b0;
                                    mem_is_fp64  <= 1'b0;
                                    mem_is_psq   <= 1'b0;
                                    mem_is_lwarx <= 1'b1;
                                    mem_reg      <= rD;
                                    mem_ra       <= rA;
                                    mem_update   <= 1'b0;
                                    mem_sign_ext <= 1'b0;
                                    mem_bswap    <= 1'b0;
                                    mem_sz       <= 3'd4;
                                    bus_req      <= 1'b1;
                                    bus_we       <= 1'b0;
                                    bus_size     <= 3'd4;
                                    bus_cached   <= tr_res[32];
                                    bus_addr     <= tr_res[31:0];
                                    dbg_retired  <= 1'b0;
                                    state        <= ST_MEM_WAIT;
                                end

                                10'd150: begin // stwcx.
                                    ea_calc = val_ra0 + val_rb;
                                    tr_res  = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                                    if (reserve_valid && (reserve_addr[31:2] == tr_res[31:2])) begin
                                        reserve_valid <= 1'b0;
                                        cr[31:28]     <= {3'b001, xer[31]};
                                        mem_ea        <= ea_calc;
                                        mem_is_load   <= 1'b0;
                                        mem_is_fp     <= 1'b0;
                                        mem_is_fp64   <= 1'b0;
                                        mem_is_psq    <= 1'b0;
                                        mem_update    <= 1'b0;
                                        mem_sz        <= 3'd4;
                                        bus_req       <= 1'b1;
                                        bus_we        <= 1'b1;
                                        bus_size      <= 3'd4;
                                        bus_cached    <= tr_res[32];
                                        bus_addr      <= tr_res[31:0];
                                        bus_wdata     <= val_rs;
                                        dbg_retired   <= 1'b0;
                                        state         <= ST_MEM_WAIT;
                                    end else begin
                                        reserve_valid <= 1'b0;
                                        cr[31:28]     <= {3'b000, xer[31]};
                                    end
                                end

                                10'd533, 10'd661: begin // lswx (533) / stswx (661): byte count = XER[6:0]
                                    if (xer[6:0] != 7'd0) begin
                                        ea_calc       = val_ra0 + val_rb;
                                        multi_is_load <= (xo10 == 10'd533);
                                        multi_is_dcbz <= 1'b0;
                                        multi_is_str  <= 1'b1;
                                        multi_reg     <= rD;
                                        multi_ea      <= ea_calc;
                                        str_bytes_rem <= xer[6:0];
                                        str_byte_pos  <= 2'd0;
                                        str_accum     <= 32'd0;
                                        multi_wait    <= 1'b0;
                                        dbg_retired   <= 1'b0;
                                        state         <= ST_MULTI_LOOP;
                                        if (xo10 == 10'd533) gpr[rD] <= 32'd0;
                                    end
                                end

                                10'd597, 10'd725: begin // lswi (597) / stswi (725)
                                    multi_is_load <= (xo10 == 10'd597);
                                    multi_is_dcbz <= 1'b0;
                                    multi_is_str  <= 1'b1;
                                    multi_reg     <= rD;
                                    multi_ea      <= val_ra0;
                                    str_bytes_rem <= (rB == 5'd0) ? 7'd32 : {2'd0, rB};
                                    str_byte_pos  <= 2'd0;
                                    str_accum     <= 32'd0;
                                    multi_wait    <= 1'b0;
                                    dbg_retired   <= 1'b0;
                                    state         <= ST_MULTI_LOOP;
                                end

                                // Indexed Floating-Point Loads: lfsx(535), lfsux(567), lfdx(599), lfdux(631)
                                10'd535, 10'd567, 10'd599, 10'd631: begin
                                    ea_calc     = val_ra0 + val_rb;
                                    tr_res      = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                                    mem_ea      <= ea_calc;
                                    mem_is_load <= 1'b1;
                                    mem_is_fp   <= 1'b1;
                                    mem_is_psq  <= 1'b0;
                                    mem_is_fp64 <= (xo10 == 10'd599 || xo10 == 10'd631);
                                    mem_reg     <= rD;
                                    mem_ra      <= rA;
                                    mem_update  <= (xo10 == 10'd567 || xo10 == 10'd631);
                                    mem_sz      <= 3'd4;
                                    dbg_retired <= 1'b0;
                                    if (is_lcache_addr(ea_calc)) begin
                                        state <= ST_LCACHE_RD;
                                    end else begin
                                        bus_req    <= 1'b1;
                                        bus_we     <= 1'b0;
                                        bus_size   <= 3'd4;
                                        bus_cached <= tr_res[32];
                                        bus_addr   <= tr_res[31:0];
                                        state      <= ST_MEM_WAIT;
                                    end
                                end

                                // Indexed Floating-Point Stores: stfsx(663), stfsux(695), stfdx(727), stfdux(759), stfiwx(983)
                                10'd663, 10'd695, 10'd727, 10'd759, 10'd983: begin
                                    ea_calc     = val_ra0 + val_rb;
                                    tr_res      = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                                    mem_ea      <= ea_calc;
                                    mem_is_load <= 1'b0;
                                    mem_is_fp   <= 1'b1;
                                    mem_is_psq  <= 1'b0;
                                    mem_is_fp64 <= (xo10 == 10'd727 || xo10 == 10'd759);
                                    mem_reg     <= rS;
                                    mem_ra      <= rA;
                                    mem_update  <= (xo10 == 10'd695 || xo10 == 10'd759);
                                    mem_sz      <= 3'd4;
                                    mem_wval    <= (xo10 == 10'd983) ? fpr_rd_ps0[31:0] :
                                                   (xo10 == 10'd727 || xo10 == 10'd759) ? fpr_rd_ps0[63:32] : fpr_rd_ps0_f32;
                                    mem_hi_word <= fpr_rd_ps0[31:0];
                                    if (is_lcache_addr(ea_calc)) begin
                                        if (xo10 == 10'd727 || xo10 == 10'd759) begin
                                            dbg_retired <= 1'b0;
                                            state       <= ST_LCACHE_WR_HI;
                                        end else begin
                                            if (xo10 == 10'd695) gpr[rA] <= ea_calc;
                                        end
                                    end else if (is_wgp_addr(tr_res[31:0], wpar, hid2[30])) begin
                                        dbg_retired <= 1'b0;
                                        state       <= ST_WGP_WAIT;
                                    end else begin
                                        dbg_retired <= 1'b0;
                                        bus_req     <= 1'b1;
                                        bus_we      <= 1'b1;
                                        bus_size    <= 3'd4;
                                        bus_cached  <= tr_res[32];
                                        bus_addr    <= tr_res[31:0];
                                        bus_wdata   <= (xo10 == 10'd983) ? fpr_rd_ps0[31:0] :
                                                       (xo10 == 10'd727 || xo10 == 10'd759) ? fpr_rd_ps0[63:32] : fpr_rd_ps0_f32;
                                        state       <= ST_MEM_WAIT;
                                    end
                                end

                                10'd1014: begin // dcbz (zero 32-byte aligned line)
                                    ea_calc       = (val_ra0 + val_rb) & 32'hFFFF_FFE0;
                                    multi_is_load <= 1'b0;
                                    multi_is_dcbz <= 1'b1;
                                    multi_is_str  <= 1'b0;
                                    multi_cnt     <= 4'd8; // 8 x 4B = 32 bytes
                                    multi_ea      <= ea_calc;
                                    multi_wait    <= 1'b0;
                                    dbg_retired   <= 1'b0;
                                    state         <= ST_MULTI_LOOP;
                                end

                                // ---------------------------------------------
                                // Indexed Loads & Stores (lwzx/lwzux/lbzx/lhzx/lhax/stwx/stbx/sthx/lwbrx/lhbrx/stwbrx/sthbrx)
                                // ---------------------------------------------
                                10'd23, 10'd55, 10'd87, 10'd119, 10'd279, 10'd311, 10'd343, 10'd375,
                                10'd534, 10'd790: begin
                                    ea_calc      = val_ra0 + val_rb;
                                    mem_ea       <= ea_calc;
                                    mem_is_load  <= 1'b1;
                                    mem_is_fp    <= 1'b0;
                                    mem_is_fp64  <= 1'b0;
                                    mem_reg      <= rD;
                                    mem_ra       <= rA;
                                    mem_update   <= (xo10 == 10'd55 || xo10 == 10'd119 || xo10 == 10'd311 || xo10 == 10'd375);
                                    mem_sign_ext <= (xo10 == 10'd343 || xo10 == 10'd375);
                                    mem_bswap    <= (xo10 == 10'd534 || xo10 == 10'd790);
                                    mem_sz       <= (xo10 == 10'd87  || xo10 == 10'd119) ? 3'd1 :
                                                    (xo10 == 10'd279 || xo10 == 10'd311 || xo10 == 10'd343 || xo10 == 10'd375 || xo10 == 10'd790) ? 3'd2 : 3'd4;
                                    dbg_retired  <= 1'b0;
                                    if (is_lcache_addr(ea_calc)) begin
                                        state        <= ST_LCACHE_RD;
                                    end else begin
                                        bus_req  <= 1'b1;
                                        bus_we   <= 1'b0;
                                        bus_size <= (xo10 == 10'd87  || xo10 == 10'd119) ? 3'd1 :
                                                    (xo10 == 10'd279 || xo10 == 10'd311 || xo10 == 10'd343 || xo10 == 10'd375 || xo10 == 10'd790) ? 3'd2 : 3'd4;
                                        tr_res     = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                                        bus_cached <= tr_res[32];
                                        bus_addr   <= tr_res[31:0];
                                        state      <= ST_MEM_WAIT;
                                    end
                                end

                                10'd151, 10'd183, 10'd215, 10'd247, 10'd407, 10'd439, 10'd662, 10'd918: begin
                                    ea_calc     = val_ra0 + val_rb;
                                    tr_res      = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                                    mem_ea      <= ea_calc;
                                    mem_is_load <= 1'b0;
                                    mem_is_fp   <= 1'b0;
                                    mem_is_fp64 <= 1'b0;
                                    mem_ra      <= rA;
                                    mem_update  <= (xo10 == 10'd183 || xo10 == 10'd247 || xo10 == 10'd439);
                                    mem_sz      <= (xo10 == 10'd215 || xo10 == 10'd247) ? 3'd1 :
                                                   (xo10 == 10'd407 || xo10 == 10'd439 || xo10 == 10'd918) ? 3'd2 : 3'd4;
                                    mem_wval    <= (xo10 == 10'd662) ? bswap32(val_rs) :
                                                   (xo10 == 10'd918) ? {16'd0, bswap16(val_rs[15:0])} : val_rs;
                                    dbg_retired <= 1'b0;
                                    if (is_wgp_addr(tr_res[31:0], wpar, hid2[30])) begin
                                        state <= ST_WGP_WAIT;
                                    end else if (is_lcache_addr(ea_calc)) begin
                                        // Synchronous write performed by u_lcache on this clock edge
                                        if (xo10 == 10'd183 || xo10 == 10'd247 || xo10 == 10'd439)
                                            gpr[rA] <= ea_calc;
                                        dbg_retired <= 1'b1;
                                        state       <= ST_FETCH_REQ;
                                    end else begin
                                        bus_req   <= 1'b1;
                                        bus_we    <= 1'b1;
                                        bus_size  <= (xo10 == 10'd215 || xo10 == 10'd247) ? 3'd1 :
                                                     (xo10 == 10'd407 || xo10 == 10'd439 || xo10 == 10'd918) ? 3'd2 : 3'd4;
                                        tr_res     = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                                        bus_cached <= tr_res[32];
                                        bus_addr   <= tr_res[31:0];
                                        bus_wdata  <= (xo10 == 10'd662) ? bswap32(val_rs) :
                                                     (xo10 == 10'd918) ? {16'd0, bswap16(val_rs[15:0])} : val_rs;
                                        state     <= ST_MEM_WAIT;
                                    end
                                end

                                // ---------------------------------------------
                                // XO-Form Arithmetic (9-bit XO in insn[9:1], OE=insn[10])
                                // ---------------------------------------------
                                default: begin
                                    case (xo9)
                                        9'd8: begin // subfc
                                            sum33   = {1'b0, ~val_ra} + {1'b0, val_rb} + 33'd1;
                                            ov_flag = ((~val_ra[31] == val_rb[31]) && (sum33[31] != val_rb[31]));
                                            gpr[rD] <= sum33[31:0];
                                            xer[29] <= sum33[32];
                                            if (oe_f) begin xer[30] <= ov_flag; if (ov_flag) xer[31] <= 1'b1; end
                                            if (rc_f) cr[31:28] <= calc_cr0(sum33[31:0], xer[31] | (oe_f & ov_flag));
                                        end
                                        9'd10: begin // addc
                                            sum33   = {1'b0, val_ra} + {1'b0, val_rb};
                                            ov_flag = ((val_ra[31] == val_rb[31]) && (sum33[31] != val_ra[31]));
                                            gpr[rD] <= sum33[31:0];
                                            xer[29] <= sum33[32];
                                            if (oe_f) begin xer[30] <= ov_flag; if (ov_flag) xer[31] <= 1'b1; end
                                            if (rc_f) cr[31:28] <= calc_cr0(sum33[31:0], xer[31] | (oe_f & ov_flag));
                                        end
                                        9'd11: begin // mulhwu (pipelined DSP48E2)
                                            mul_rd      <= rD;
                                            mul_hi      <= 1'b1;
                                            mul_rc      <= rc_f;
                                            mul_oe      <= 1'b0;
                                            dbg_retired <= 1'b0;
                                            state       <= ST_MUL_P1;
                                        end
                                        9'd40: begin // subf (rB - rA)
                                            sum33   = {1'b0, ~val_ra} + {1'b0, val_rb} + 33'd1;
                                            ov_flag = ((~val_ra[31] == val_rb[31]) && (sum33[31] != val_rb[31]));
                                            gpr[rD] <= sum33[31:0];
                                            if (oe_f) begin xer[30] <= ov_flag; if (ov_flag) xer[31] <= 1'b1; end
                                            if (rc_f) cr[31:28] <= calc_cr0(sum33[31:0], xer[31] | (oe_f & ov_flag));
                                        end
                                        9'd75: begin // mulhw (pipelined DSP48E2)
                                            mul_rd      <= rD;
                                            mul_hi      <= 1'b1;
                                            mul_rc      <= rc_f;
                                            mul_oe      <= 1'b0;
                                            dbg_retired <= 1'b0;
                                            state       <= ST_MUL_P1;
                                        end
                                        9'd104: begin // neg
                                            alu_res = (~val_ra) + 32'd1;
                                            ov_flag = (val_ra == 32'h8000_0000);
                                            gpr[rD] <= alu_res;
                                            if (oe_f) begin xer[30] <= ov_flag; if (ov_flag) xer[31] <= 1'b1; end
                                            if (rc_f) cr[31:28] <= calc_cr0(alu_res, xer[31] | (oe_f & ov_flag));
                                        end
                                        9'd136: begin // subfe
                                            sum33   = {1'b0, ~val_ra} + {1'b0, val_rb} + {32'd0, xer[29]};
                                            gpr[rD] <= sum33[31:0];
                                            xer[29] <= sum33[32];
                                            if (rc_f) cr[31:28] <= calc_cr0(sum33[31:0], xer[31]);
                                        end
                                        9'd138: begin // adde
                                            sum33   = {1'b0, val_ra} + {1'b0, val_rb} + {32'd0, xer[29]};
                                            gpr[rD] <= sum33[31:0];
                                            xer[29] <= sum33[32];
                                            if (rc_f) cr[31:28] <= calc_cr0(sum33[31:0], xer[31]);
                                        end
                                        9'd200: begin // subfze
                                            sum33   = {1'b0, ~val_ra} + {32'd0, xer[29]};
                                            gpr[rD] <= sum33[31:0];
                                            xer[29] <= sum33[32];
                                            if (rc_f) cr[31:28] <= calc_cr0(sum33[31:0], xer[31]);
                                        end
                                        9'd202: begin // addze
                                            sum33   = {1'b0, val_ra} + {32'd0, xer[29]};
                                            gpr[rD] <= sum33[31:0];
                                            xer[29] <= sum33[32];
                                            if (rc_f) cr[31:28] <= calc_cr0(sum33[31:0], xer[31]);
                                        end
                                        9'd232: begin // subfme
                                            sum33   = {1'b0, ~val_ra} + 33'h0_FFFF_FFFF + {32'd0, xer[29]};
                                            gpr[rD] <= sum33[31:0];
                                            xer[29] <= sum33[32];
                                            if (rc_f) cr[31:28] <= calc_cr0(sum33[31:0], xer[31]);
                                        end
                                        9'd234: begin // addme
                                            sum33   = {1'b0, val_ra} + 33'h0_FFFF_FFFF + {32'd0, xer[29]};
                                            gpr[rD] <= sum33[31:0];
                                            xer[29] <= sum33[32];
                                            if (rc_f) cr[31:28] <= calc_cr0(sum33[31:0], xer[31]);
                                        end
                                        9'd235: begin // mullw (pipelined DSP48E2)
                                            mul_rd      <= rD;
                                            mul_hi      <= 1'b0;
                                            mul_rc      <= rc_f;
                                            mul_oe      <= oe_f;
                                            dbg_retired <= 1'b0;
                                            state       <= ST_MUL_P1;
                                        end
                                        9'd266: begin // add
                                            sum33   = {1'b0, val_ra} + {1'b0, val_rb};
                                            ov_flag = ((val_ra[31] == val_rb[31]) && (sum33[31] != val_ra[31]));
                                            gpr[rD] <= sum33[31:0];
                                            if (oe_f) begin xer[30] <= ov_flag; if (ov_flag) xer[31] <= 1'b1; end
                                            if (rc_f) cr[31:28] <= calc_cr0(sum33[31:0], xer[31] | (oe_f & ov_flag));
                                        end
                                        9'd459, 9'd491: begin // divwu (459) / divw (491)
                                            div_signed <= (xo9 == 9'd491);
                                            div_rc     <= rc_f;
                                            div_oe     <= oe_f;
                                            div_rd     <= rD;
                                            div_step   <= 6'd32;
                                            div_rem    <= 32'd0;
                                            div_quot   <= 32'd0;
                                            div_zero   <= (val_rb == 32'd0);
                                            div_ovf    <= (xo9 == 9'd491) && (val_ra == 32'h8000_0000) && (val_rb == 32'hFFFF_FFFF);
                                            if (xo9 == 9'd491) begin
                                                div_neg_q    <= val_ra[31] ^ val_rb[31];
                                                div_neg_a    <= val_ra[31];
                                                div_dividend <= val_ra[31] ? (~val_ra + 32'd1) : val_ra;
                                                div_divisor  <= val_rb[31] ? (~val_rb + 32'd1) : val_rb;
                                            end else begin
                                                div_neg_q    <= 1'b0;
                                                div_neg_a    <= 1'b0;
                                                div_dividend <= val_ra;
                                                div_divisor  <= val_rb;
                                            end
                                            dbg_retired <= 1'b0;
                                            state       <= ST_DIV_EXEC;
                                        end
                                        default: ;
                                    endcase
                                end
                            endcase
                        end

                        // -----------------------------------------------------
                        // op 32..35, 40..43: D-Form Integer Loads (lwz/lwzu/lbz/lbzu/lhz/lhzu/lha/lhau)
                        // -----------------------------------------------------
                        6'd32, 6'd33, 6'd34, 6'd35, 6'd40, 6'd41, 6'd42, 6'd43: begin
                            ea_calc      = val_ra0 + simm;
                            mem_ea       <= ea_calc;
                            mem_is_load  <= 1'b1;
                            mem_is_fp    <= 1'b0;
                            mem_is_fp64  <= 1'b0;
                            mem_reg      <= rD;
                            mem_ra       <= rA;
                            mem_update   <= opcd[0]; // 33, 35, 41, 43
                            mem_sign_ext <= (opcd == 6'd42 || opcd == 6'd43);
                            mem_bswap    <= 1'b0;
                            mem_sz       <= (opcd == 6'd34 || opcd == 6'd35) ? 3'd1 :
                                            (opcd >= 6'd40)                  ? 3'd2 : 3'd4;
                            dbg_retired  <= 1'b0;
                            if (is_lcache_addr(ea_calc)) begin
                                state        <= ST_LCACHE_RD;
                            end else begin
                                bus_req  <= 1'b1;
                                bus_we   <= 1'b0;
                                bus_size <= (opcd == 6'd34 || opcd == 6'd35) ? 3'd1 :
                                            (opcd >= 6'd40)                  ? 3'd2 : 3'd4;
                                tr_res     = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                                bus_cached <= tr_res[32];
                                bus_addr   <= tr_res[31:0];
                                state      <= ST_MEM_WAIT;
                            end
                        end

                        // -----------------------------------------------------
                        // op 36..39, 44..45: D-Form Integer Stores (stw/stwu/stb/stbu/sth/sthu)
                        // -----------------------------------------------------
                        6'd36, 6'd37, 6'd38, 6'd39, 6'd44, 6'd45: begin
                            ea_calc     = val_ra0 + simm;
                            tr_res      = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                            mem_ea      <= ea_calc;
                            mem_is_load <= 1'b0;
                            mem_is_fp   <= 1'b0;
                            mem_is_fp64 <= 1'b0;
                            mem_ra      <= rA;
                            mem_update  <= opcd[0]; // 37, 39, 45
                            mem_sz      <= (opcd == 6'd38 || opcd == 6'd39) ? 3'd1 :
                                           (opcd == 6'd44 || opcd == 6'd45) ? 3'd2 : 3'd4;
                            mem_wval    <= val_rs;
                            dbg_retired <= 1'b0;
                            if (is_wgp_addr(tr_res[31:0], wpar, hid2[30])) begin
                                state <= ST_WGP_WAIT;
                            end else if (is_lcache_addr(ea_calc)) begin
                                // Synchronous write performed by u_lcache on this clock edge
                                if (opcd[0]) gpr[rA] <= ea_calc;
                                dbg_retired <= 1'b1;
                                state       <= ST_FETCH_REQ;
                            end else begin
                                bus_req   <= 1'b1;
                                bus_we    <= 1'b1;
                                bus_size  <= (opcd == 6'd38 || opcd == 6'd39) ? 3'd1 :
                                             (opcd == 6'd44 || opcd == 6'd45) ? 3'd2 : 3'd4;
                                tr_res     = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                                bus_cached <= tr_res[32];
                                bus_addr   <= tr_res[31:0];
                                bus_wdata  <= val_rs;
                                state     <= ST_MEM_WAIT;
                            end
                        end

                        // -----------------------------------------------------
                        // op 46 / 47: lmw / stmw
                        // -----------------------------------------------------
                        6'd46, 6'd47: begin
                            multi_is_load <= (opcd == 6'd46);
                            multi_is_dcbz <= 1'b0;
                            multi_is_str  <= 1'b0;
                            multi_reg     <= rD;
                            multi_ea      <= val_ra0 + simm;
                            multi_wait    <= 1'b0;
                            dbg_retired   <= 1'b0;
                            state         <= ST_MULTI_LOOP;
                        end

                        // -----------------------------------------------------
                        // op 48..55: Floating-Point Loads/Stores (lfs/lfsu/lfd/lfdu/stfs/stfsu/stfd/stfdu)
                        // -----------------------------------------------------
                        6'd48, 6'd49, 6'd50, 6'd51: begin
                            ea_calc     = val_ra0 + simm;
                            tr_res      = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                            mem_ea      <= ea_calc;
                            mem_is_load <= 1'b1;
                            mem_is_fp   <= 1'b1;
                            mem_is_psq  <= 1'b0;
                            mem_is_fp64 <= (opcd == 6'd50 || opcd == 6'd51);
                            mem_reg     <= rD;
                            mem_ra      <= rA;
                            mem_update  <= opcd[0];
                            mem_sz      <= 3'd4;
                            dbg_retired <= 1'b0;
                            if (is_lcache_addr(ea_calc)) begin
                                state <= ST_LCACHE_RD;
                            end else begin
                                bus_req    <= 1'b1;
                                bus_we     <= 1'b0;
                                bus_size   <= 3'd4;
                                bus_cached <= tr_res[32];
                                bus_addr   <= tr_res[31:0];
                                state      <= ST_MEM_WAIT;
                            end
                        end

                        6'd52, 6'd53, 6'd54, 6'd55: begin
                            ea_calc     = val_ra0 + simm;
                            tr_res      = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                            mem_ea      <= ea_calc;
                            mem_is_load <= 1'b0;
                            mem_is_fp   <= 1'b1;
                            mem_is_psq  <= 1'b0;
                            mem_is_fp64 <= (opcd == 6'd54 || opcd == 6'd55);
                            mem_reg     <= rS;
                            mem_ra      <= rA;
                            mem_update  <= opcd[0];
                            mem_sz      <= 3'd4;
                            mem_wval    <= (opcd == 6'd54 || opcd == 6'd55) ? fpr_rd_ps0[63:32] : fpr_rd_ps0_f32;
                            mem_hi_word <= fpr_rd_ps0[31:0];
                            if (is_lcache_addr(ea_calc)) begin
                                if (opcd == 6'd54 || opcd == 6'd55) begin
                                    dbg_retired <= 1'b0;
                                    state       <= ST_LCACHE_WR_HI;
                                end else begin
                                    if (opcd[0]) gpr[rA] <= ea_calc;
                                end
                            end else if (is_wgp_addr(tr_res[31:0], wpar, hid2[30])) begin
                                dbg_retired <= 1'b0;
                                state       <= ST_WGP_WAIT;
                            end else begin
                                dbg_retired <= 1'b0;
                                bus_req     <= 1'b1;
                                bus_we      <= 1'b1;
                                bus_size    <= 3'd4;
                                bus_cached  <= tr_res[32];
                                bus_addr    <= tr_res[31:0];
                                bus_wdata   <= (opcd == 6'd54 || opcd == 6'd55) ? fpr_rd_ps0[63:32] : fpr_rd_ps0_f32;
                                state       <= ST_MEM_WAIT;
                            end
                        end

                        // -----------------------------------------------------
                        // op 56 / 57: psq_l / psq_lu (full GQR0-7 F32/U8/U16/S8/S16 + scale!)
                        // -----------------------------------------------------
                        6'd56, 6'd57: begin
                            q_type  = gqr[insn[14:12]][18:16];
                            q_scale = gqr[insn[14:12]][29:24];
                            q_sz    = gqr_elem_size(q_type);
                            ea_calc = val_ra0 + {{20{insn[11]}}, insn[11:0]};
                            tr_res  = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                            mem_ea        <= ea_calc;
                            mem_is_load   <= 1'b1;
                            mem_is_fp     <= 1'b1;
                            mem_is_psq    <= 1'b1;
                            mem_is_fp64   <= !insn[15];
                            mem_psq_type  <= q_type;
                            mem_psq_scale <= q_scale;
                            mem_reg       <= rD;
                            mem_ra        <= rA;
                            mem_update    <= opcd[0];
                            mem_sz        <= q_sz;
                            dbg_retired   <= 1'b0;
                            if (is_lcache_addr(ea_calc)) begin
                                state <= ST_LCACHE_RD;
                            end else begin
                                bus_req    <= 1'b1;
                                bus_we     <= 1'b0;
                                bus_size   <= q_sz;
                                bus_cached <= tr_res[32];
                                bus_addr   <= tr_res[31:0];
                                state      <= ST_MEM_WAIT;
                            end
                        end

                        // -----------------------------------------------------
                        // op 60 / 61: psq_st / psq_stu (full GQR0-7 F32/U8/U16/S8/S16 + scale!)
                        // -----------------------------------------------------
                        6'd60, 6'd61: begin
                            q_type  = gqr[insn[14:12]][2:0];
                            q_scale = gqr[insn[14:12]][13:8];
                            q_sz    = gqr_elem_size(q_type);
                            ea_calc = val_ra0 + {{20{insn[11]}}, insn[11:0]};
                            tr_res  = translate_ea(ea_calc, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                            mem_ea        <= ea_calc;
                            mem_is_load   <= 1'b0;
                            mem_is_fp     <= 1'b1;
                            mem_is_psq    <= 1'b1;
                            mem_is_fp64   <= !insn[15];
                            mem_psq_type  <= q_type;
                            mem_psq_scale <= q_scale;
                            mem_reg       <= rS;
                            mem_ra        <= rA;
                            mem_update    <= opcd[0];
                            mem_sz        <= q_sz;
                            psq_st_f0     <= fpr_rd_ps0_f32;
                            psq_st_f1     <= fpr_rd_ps1_f32;
                            psq_st_paddr  <= tr_res[31:0];
                            psq_st_cached <= tr_res[32];
                            dbg_retired   <= 1'b0;
                            state         <= ST_PSQ_ST_PREP;
                        end

                        // -----------------------------------------------------
                        // op 59 / 63: IEEE-754 Single / Full Double FPU
                        // -----------------------------------------------------
                        6'd59, 6'd63: begin
                            fpu_req_valid <= 1'b1;
                            fpu_req_opcd  <= opcd;
                            fpu_req_xo    <= xo10;
                            fpu_req_frd   <= rD;
                            fpu_req_fra   <= rA;
                            fpu_req_frb   <= rB;
                            fpu_req_frc   <= rC;
                            fpu_req_fm    <= insn[24:17];
                            fpu_req_imm   <= insn[15:12];
                            fpu_req_rc    <= rc_f;
                            dbg_retired   <= 1'b0;
                            state         <= ST_FPU_WAIT;
                        end

                        default: ; // NOP / unimplemented hint
                    endcase
                    end // !sync_stall
                end

                // -------------------------------------------------------------
                // LOCKED CACHE 1-CYCLE READ COMPLETION
                // -------------------------------------------------------------
                ST_LCACHE_RD: begin
                    case (mem_sz)
                        3'd1: begin
                            case (mem_ea[1:0])
                                2'd0: load_val = {24'd0, lc_rdata[31:24]};
                                2'd1: load_val = {24'd0, lc_rdata[23:16]};
                                2'd2: load_val = {24'd0, lc_rdata[15:8]};
                                2'd3: load_val = {24'd0, lc_rdata[7:0]};
                            endcase
                        end
                        3'd2: begin
                            load_word = mem_ea[1] ? {16'd0, lc_rdata[15:0]} : {16'd0, lc_rdata[31:16]};
                            if (mem_bswap)
                                load_val = {16'd0, bswap16(load_word[15:0])};
                            else if (mem_sign_ext)
                                load_val = {{16{load_word[15]}}, load_word[15:0]};
                            else
                                load_val = load_word;
                        end
                        default: begin
                            load_val = mem_bswap ? bswap32(lc_rdata) : lc_rdata;
                        end
                    endcase
                    if (mem_is_fp) begin
                        if (mem_is_fp64) begin
                            mem_hi_word <= mem_is_psq ? gqr_dequant(load_val, mem_psq_type, mem_psq_scale) : load_val;
                            state       <= ST_LCACHE_RD_HI;
                        end else begin
                            fpr_wr_en   <= 1'b1;
                            fpr_wr_idx  <= mem_reg;
                            if (mem_is_psq) begin
                                fpr_wr_mode <= 2'd2;
                                fpr_wr_data <= {gqr_dequant(load_val, mem_psq_type, mem_psq_scale), 32'h3F80_0000};
                            end else begin
                                fpr_wr_mode <= 2'd0;
                                fpr_wr_data <= {32'd0, load_val};
                            end
                            if (mem_update) gpr[mem_ra] <= mem_ea;
                            dbg_retired <= 1'b1;
                            if (ret_ic_ok) begin
                                ic_pa_r     <= fetch_tr_w[31:0];
                                ic_cached_r <= 1'b1;
                                state       <= ST_IC_CHK;
                            end else begin
                                state       <= ST_FETCH_REQ;
                            end
                        end
                    end else begin
                        gpr[mem_reg] <= load_val;
                        if (mem_update) gpr[mem_ra] <= mem_ea;
                        dbg_retired <= 1'b1;
                        if (ret_ic_ok) begin
                                ic_pa_r     <= fetch_tr_w[31:0];
                                ic_cached_r <= 1'b1;
                                state       <= ST_IC_CHK;
                            end else begin
                                state       <= ST_FETCH_REQ;
                            end
                    end
                end

                ST_LCACHE_RD_HI: begin
                    case (mem_sz)
                        3'd1: begin
                            case (lc_ea_hi[1:0])
                                2'd0: load_val = {24'd0, lc_rdata[31:24]};
                                2'd1: load_val = {24'd0, lc_rdata[23:16]};
                                2'd2: load_val = {24'd0, lc_rdata[15:8]};
                                2'd3: load_val = {24'd0, lc_rdata[7:0]};
                            endcase
                        end
                        3'd2: begin
                            load_val = lc_ea_hi[1] ? {16'd0, lc_rdata[15:0]} : {16'd0, lc_rdata[31:16]};
                        end
                        default: load_val = lc_rdata;
                    endcase
                    fpr_wr_en  <= 1'b1;
                    fpr_wr_idx <= mem_reg;
                    if (mem_is_psq) begin
                        fpr_wr_mode <= 2'd2;
                        fpr_wr_data <= {mem_hi_word, gqr_dequant(load_val, mem_psq_type, mem_psq_scale)};
                    end else begin
                        fpr_wr_mode <= 2'd1;
                        fpr_wr_data <= {mem_hi_word, load_val};
                    end
                    if (mem_update) gpr[mem_ra] <= mem_ea;
                    dbg_retired <= 1'b1;
                    if (ret_ic_ok) begin
                                ic_pa_r     <= fetch_tr_w[31:0];
                                ic_cached_r <= 1'b1;
                                state       <= ST_IC_CHK;
                            end else begin
                                state       <= ST_FETCH_REQ;
                            end
                end

                ST_LCACHE_WR_LO: begin
                    if (mem_is_fp64) begin
                        state <= ST_LCACHE_WR_HI;
                    end else begin
                        if (mem_update) gpr[mem_ra] <= mem_ea;
                        dbg_retired <= 1'b1;
                        if (ret_ic_ok) begin
                                ic_pa_r     <= fetch_tr_w[31:0];
                                ic_cached_r <= 1'b1;
                                state       <= ST_IC_CHK;
                            end else begin
                                state       <= ST_FETCH_REQ;
                            end
                    end
                end

                ST_LCACHE_WR_HI: begin
                    if (mem_update) gpr[mem_ra] <= mem_ea;
                    dbg_retired <= 1'b1;
                    if (ret_ic_ok) begin
                                ic_pa_r     <= fetch_tr_w[31:0];
                                ic_cached_r <= 1'b1;
                                state       <= ST_IC_CHK;
                            end else begin
                                state       <= ST_FETCH_REQ;
                            end
                end

                // -------------------------------------------------------------
                // WRITE-GATHER PIPE WRITE HANDSHAKE
                // -------------------------------------------------------------
                ST_PSQ_ST_PREP: begin
                    q_raw0      = gqr_quant(psq_st_f0, mem_psq_type, mem_psq_scale);
                    q_raw1      = gqr_quant(psq_st_f1, mem_psq_type, mem_psq_scale);
                    mem_wval    <= q_raw0;
                    mem_hi_word <= q_raw1;
                    if (is_lcache_addr(mem_ea)) begin
                        state <= ST_LCACHE_WR_LO;
                    end else if (is_wgp_addr(psq_st_paddr, wpar, hid2[30])) begin
                        state <= ST_WGP_WAIT;
                    end else begin
                        bus_req    <= 1'b1;
                        bus_we     <= 1'b1;
                        bus_size   <= mem_sz;
                        bus_cached <= psq_st_cached;
                        bus_addr   <= psq_st_paddr;
                        bus_wdata  <= q_raw0;
                        state      <= ST_MEM_WAIT;
                    end
                end

                ST_WGP_WAIT: begin
                    if (wgp_wr_ready && !wgp_wr_en) begin
                        wgp_wr_en   <= 1'b1;
                        wgp_wr_size <= mem_sz;
                        wgp_wr_data <= mem_wval;
                        if (mem_is_fp && mem_is_fp64) begin
                            // Push 2nd 32-bit float to WGP on next cycle
                            mem_is_fp64 <= 1'b0;
                            mem_wval    <= mem_hi_word;
                        end else begin
                            if (mem_update) gpr[mem_ra] <= mem_ea;
                            dbg_retired <= 1'b1;
                            if (ret_ic_ok) begin
                                ic_pa_r     <= fetch_tr_w[31:0];
                                ic_cached_r <= 1'b1;
                                state       <= ST_IC_CHK;
                            end else begin
                                state       <= ST_FETCH_REQ;
                            end
                        end
                    end
                end

                // -------------------------------------------------------------
                // BUS MEMORY LOAD / STORE WAIT
                // -------------------------------------------------------------
                ST_MEM_WAIT: begin
                    if (bus_ready) begin
                        bus_req <= 1'b0;
                        if (mem_is_load) begin
                            if (mem_is_fp) begin
                                if (mem_is_fp64) begin
                                    mem_hi_word <= mem_is_psq ? gqr_dequant(bus_rdata, mem_psq_type, mem_psq_scale) : bus_rdata;
                                    tr_res      = translate_ea(mem_ea + {29'd0, mem_sz}, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                                    bus_req     <= 1'b1;
                                    bus_we      <= 1'b0;
                                    bus_size    <= mem_sz;
                                    bus_cached  <= tr_res[32];
                                    bus_addr    <= tr_res[31:0];
                                    state       <= ST_MEM_HI_WAIT;
                                end else begin
                                    fpr_wr_en   <= 1'b1;
                                    fpr_wr_idx  <= mem_reg;
                                    if (mem_is_psq) begin
                                        fpr_wr_mode <= 2'd2;
                                        fpr_wr_data <= {gqr_dequant(bus_rdata, mem_psq_type, mem_psq_scale), 32'h3F80_0000};
                                    end else begin
                                        fpr_wr_mode <= 2'd0;
                                        fpr_wr_data <= {32'd0, bus_rdata};
                                    end
                                    if (mem_update) gpr[mem_ra] <= mem_ea;
                                    dbg_retired <= 1'b1;
                                    if (ret_ic_ok) begin
                                        ic_pa_r     <= fetch_tr_w[31:0];
                                        ic_cached_r <= 1'b1;
                                        state       <= ST_IC_CHK;
                                    end else begin
                                        state       <= ST_FETCH_REQ;
                                    end
                                end
                            end else begin
                                case (mem_sz)
                                    3'd1: load_val = {24'd0, bus_rdata[7:0]};
                                    3'd2: begin
                                        if (mem_bswap)
                                            load_val = {16'd0, bswap16(bus_rdata[15:0])};
                                        else if (mem_sign_ext)
                                            load_val = {{16{bus_rdata[15]}}, bus_rdata[15:0]};
                                        else
                                            load_val = {16'd0, bus_rdata[15:0]};
                                    end
                                    default: load_val = mem_bswap ? bswap32(bus_rdata) : bus_rdata;
                                endcase
                                gpr[mem_reg] <= load_val;
                                if (mem_update) gpr[mem_ra] <= mem_ea;
                                dbg_retired <= 1'b1;
                                if (ret_ic_ok) begin
                                    ic_pa_r     <= fetch_tr_w[31:0];
                                    ic_cached_r <= 1'b1;
                                    state       <= ST_IC_CHK;
                                end else begin
                                    state       <= ST_FETCH_REQ;
                                end
                            end
                        end else begin
                            // Store complete
                            if (mem_is_fp && mem_is_fp64) begin
                                tr_res     = translate_ea(mem_ea + {29'd0, mem_sz}, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                                bus_req    <= 1'b1;
                                bus_we     <= 1'b1;
                                bus_size   <= mem_sz;
                                bus_cached <= tr_res[32];
                                bus_addr   <= tr_res[31:0];
                                bus_wdata  <= mem_hi_word;
                                state      <= ST_MEM_HI_WAIT;
                            end else begin
                                if (mem_update) gpr[mem_ra] <= mem_ea;
                                dbg_retired <= 1'b1;
                                if (ret_ic_ok && !st_hits_fetch_ic) begin
                                    ic_pa_r     <= fetch_tr_w[31:0];
                                    ic_cached_r <= 1'b1;
                                    state       <= ST_IC_CHK;
                                end else begin
                                    state       <= ST_FETCH_REQ;
                                end
                            end
                        end
                    end
                end

                ST_MEM_HI_WAIT: begin
                    if (bus_ready) begin
                        bus_req <= 1'b0;
                        if (mem_is_load) begin
                            fpr_wr_en   <= 1'b1;
                            fpr_wr_idx  <= mem_reg;
                            if (mem_is_psq) begin
                                fpr_wr_mode <= 2'd2;
                                fpr_wr_data <= {mem_hi_word, gqr_dequant(bus_rdata, mem_psq_type, mem_psq_scale)};
                            end else begin
                                fpr_wr_mode <= 2'd1;
                                fpr_wr_data <= {mem_hi_word, bus_rdata};
                            end
                        end
                        if (mem_update) gpr[mem_ra] <= mem_ea;
                        dbg_retired <= 1'b1;
                        if (ret_ic_ok && (mem_is_load || !st_hits_fetch_ic)) begin
                            ic_pa_r     <= fetch_tr_w[31:0];
                            ic_cached_r <= 1'b1;
                            state       <= ST_IC_CHK;
                        end else begin
                            state       <= ST_FETCH_REQ;
                        end
                    end
                end

                // -------------------------------------------------------------
                // MULTI-WORD LOOP (lmw / stmw / dcbz)
                // -------------------------------------------------------------
                ST_MULTI_LOOP: begin
                    if (is_lcache_addr(multi_ea)) begin
                        // Direct Locked Cache path for dcbz_l / dcbz / lmw / stmw / lsw* / stsw* (zero MEM1 pollution!)
                        if (multi_is_load && !multi_wait) begin
                            multi_wait <= 1'b1;
                        end else begin
                            logic [7:0] lc_mb;
                            case (multi_ea[1:0])
                                2'd0: lc_mb = lc_rdata[31:24];
                                2'd1: lc_mb = lc_rdata[23:16];
                                2'd2: lc_mb = lc_rdata[15:8];
                                2'd3: lc_mb = lc_rdata[7:0];
                            endcase
                            multi_wait <= 1'b0;
                            if (multi_is_dcbz) begin
                                if (multi_cnt == 4'd1) begin
                                    dbg_retired <= 1'b1;
                                    state       <= ST_FETCH_REQ;
                                end else begin
                                    multi_cnt <= multi_cnt - 4'd1;
                                    multi_ea  <= multi_ea + 32'd4;
                                end
                            end else if (multi_is_str) begin
                                if (multi_is_load) begin
                                    case (str_byte_pos)
                                        2'd0: begin str_accum <= {lc_mb, 24'd0}; if (str_bytes_rem == 7'd1) gpr[multi_reg] <= {lc_mb, 24'd0}; end
                                        2'd1: begin str_accum <= {str_accum[31:24], lc_mb, 16'd0}; if (str_bytes_rem == 7'd1) gpr[multi_reg] <= {str_accum[31:24], lc_mb, 16'd0}; end
                                        2'd2: begin str_accum <= {str_accum[31:16], lc_mb, 8'd0};  if (str_bytes_rem == 7'd1) gpr[multi_reg] <= {str_accum[31:16], lc_mb, 8'd0}; end
                                        2'd3: begin gpr[multi_reg] <= {str_accum[31:8], lc_mb}; end
                                    endcase
                                end
                                if (str_bytes_rem <= 7'd1) begin
                                    dbg_retired <= 1'b1;
                                    state       <= ST_FETCH_REQ;
                                end else begin
                                    str_bytes_rem <= str_bytes_rem - 7'd1;
                                    multi_ea      <= multi_ea + 32'd1;
                                    if (str_byte_pos == 2'd3) begin
                                        str_byte_pos <= 2'd0;
                                        multi_reg    <= multi_reg + 5'd1;
                                        str_accum    <= 32'd0;
                                    end else begin
                                        str_byte_pos <= str_byte_pos + 2'd1;
                                    end
                                end
                            end else begin
                                if (multi_is_load) gpr[multi_reg] <= lc_rdata;
                                if (multi_reg == 5'd31) begin
                                    dbg_retired <= 1'b1;
                                    state       <= ST_FETCH_REQ;
                                end else begin
                                    multi_reg <= multi_reg + 5'd1;
                                    multi_ea  <= multi_ea + 32'd4;
                                end
                            end
                        end
                    end else if (!multi_wait) begin
                        tr_res     = translate_ea(multi_ea, 1'b0, msr[4], dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1], dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
                        bus_req    <= 1'b1;
                        bus_we     <= !multi_is_load;
                        bus_size   <= multi_is_str ? 3'd1 : 3'd4;
                        bus_cached <= tr_res[32];
                        bus_addr   <= tr_res[31:0];
                        if (multi_is_dcbz) begin
                            bus_wdata <= 32'd0;
                        end else if (multi_is_str) begin
                            case (str_byte_pos)
                                2'd0: bus_wdata <= {24'd0, gpr[multi_reg][31:24]};
                                2'd1: bus_wdata <= {24'd0, gpr[multi_reg][23:16]};
                                2'd2: bus_wdata <= {24'd0, gpr[multi_reg][15:8]};
                                2'd3: bus_wdata <= {24'd0, gpr[multi_reg][7:0]};
                            endcase
                        end else begin
                            bus_wdata <= gpr[multi_reg];
                        end
                        multi_wait <= 1'b1;
                    end else if (bus_ready) begin
                        bus_req    <= 1'b0;
                        multi_wait <= 1'b0;
                        if (multi_is_dcbz) begin
                            if (multi_cnt == 4'd1) begin
                                dbg_retired <= 1'b1;
                                state       <= ST_FETCH_REQ;
                            end else begin
                                multi_cnt <= multi_cnt - 4'd1;
                                multi_ea  <= multi_ea + 32'd4;
                            end
                        end else if (multi_is_str) begin
                            if (multi_is_load) begin
                                case (str_byte_pos)
                                    2'd0: begin str_accum <= {bus_rdata[7:0], 24'd0}; if (str_bytes_rem == 7'd1) gpr[multi_reg] <= {bus_rdata[7:0], 24'd0}; end
                                    2'd1: begin str_accum <= {str_accum[31:24], bus_rdata[7:0], 16'd0}; if (str_bytes_rem == 7'd1) gpr[multi_reg] <= {str_accum[31:24], bus_rdata[7:0], 16'd0}; end
                                    2'd2: begin str_accum <= {str_accum[31:16], bus_rdata[7:0], 8'd0};  if (str_bytes_rem == 7'd1) gpr[multi_reg] <= {str_accum[31:16], bus_rdata[7:0], 8'd0}; end
                                    2'd3: begin gpr[multi_reg] <= {str_accum[31:8], bus_rdata[7:0]}; end
                                endcase
                            end
                            if (str_bytes_rem <= 7'd1) begin
                                dbg_retired <= 1'b1;
                                state       <= ST_FETCH_REQ;
                            end else begin
                                str_bytes_rem <= str_bytes_rem - 7'd1;
                                multi_ea      <= multi_ea + 32'd1;
                                if (str_byte_pos == 2'd3) begin
                                    str_byte_pos <= 2'd0;
                                    multi_reg    <= multi_reg + 5'd1;
                                    str_accum    <= 32'd0;
                                end else begin
                                    str_byte_pos <= str_byte_pos + 2'd1;
                                end
                            end
                        end else begin
                            if (multi_is_load) gpr[multi_reg] <= bus_rdata;
                            if (multi_reg == 5'd31) begin
                                dbg_retired <= 1'b1;
                                state       <= ST_FETCH_REQ;
                            end else begin
                                multi_reg <= multi_reg + 5'd1;
                                multi_ea  <= multi_ea + 32'd4;
                            end
                        end
                    end
                end

                // -------------------------------------------------------------
                // 32-CYCLE HARDWARE DIVIDER (divw / divwu)
                // -------------------------------------------------------------
                ST_DIV_EXEC: begin
                    if (div_zero || div_ovf) begin
                        // Authentic Gekko PPC750CXe: divw x/0 or INT_MIN/-1 yields sign-spread of rA
                        alu_res = (div_signed && div_neg_a) ? 32'hFFFF_FFFF : 32'd0;
                        gpr[div_rd] <= alu_res;
                        if (div_oe) begin xer[30] <= 1'b1; xer[31] <= 1'b1; end
                        if (div_rc) cr[31:28] <= calc_cr0(alu_res, xer[31] | div_oe);
                        dbg_retired <= 1'b1;
                        state       <= ST_FETCH_REQ;
                    end else if (div_step > 6'd0) begin
                        div_sub = {div_rem, div_dividend[31]} - {1'b0, div_divisor};
                        if (!div_sub[32]) begin
                            div_rem  <= div_sub[31:0];
                            div_quot <= {div_quot[30:0], 1'b1};
                        end else begin
                            div_rem  <= {div_rem[30:0], div_dividend[31]};
                            div_quot <= {div_quot[30:0], 1'b0};
                        end
                        div_dividend <= {div_dividend[30:0], 1'b0};
                        div_step     <= div_step - 6'd1;
                    end else begin
                        alu_res = (div_signed && div_neg_q) ? (~div_quot + 32'd1) : div_quot;
                        gpr[div_rd] <= alu_res;
                        if (div_oe) xer[30] <= 1'b0;
                        if (div_rc) cr[31:28] <= calc_cr0(alu_res, xer[31]);
                        dbg_retired <= 1'b1;
                        state       <= ST_FETCH_REQ;
                    end
                end

                // -------------------------------------------------------------
                // PIPELINED 33x33 DSP48E2 MULTIPLY WRITEBACK (Breaks +0.118ns critical path!)
                // -------------------------------------------------------------
                ST_MUL_P1: begin
                    state <= ST_MUL_WAIT;
                end

                ST_MUL_WAIT: begin
                    alu_res = mul_hi ? mul_prod_r[63:32] : mul_prod_r[31:0];
                    ov_flag = (mul_prod_r[63:32] != {32{mul_prod_r[31]}});
                    gpr[mul_rd] <= alu_res;
                    if (mul_oe) begin
                        xer[30] <= ov_flag;
                        if (ov_flag) xer[31] <= 1'b1;
                    end
                    if (mul_rc)
                        cr[31:28] <= calc_cr0(alu_res, xer[31] | (mul_oe & ov_flag));
                    dbg_retired <= 1'b1;
                    if (ret_ic_ok) begin
                        ic_pa_r     <= fetch_tr_w[31:0];
                        ic_cached_r <= 1'b1;
                        state       <= ST_IC_CHK;
                    end else begin
                        state       <= ST_FETCH_REQ;
                    end
                end

                // -------------------------------------------------------------
                // FPU / PAIRED-SINGLES COMPLETION WAIT
                // -------------------------------------------------------------
                ST_FPU_WAIT: begin
                    if (fpu_resp_valid) begin
                        if (fpu_resp_cr_we)
                            cr[31 - 4*fpu_resp_cr_field -: 4] <= fpu_resp_cr_val;
                        dbg_retired <= 1'b1;
                        if (ret_ic_ok) begin
                                ic_pa_r     <= fetch_tr_w[31:0];
                                ic_cached_r <= 1'b1;
                                state       <= ST_IC_CHK;
                            end else begin
                                state       <= ST_FETCH_REQ;
                            end
                    end
                end

                // -------------------------------------------------------------
                // HARDWARE LOCKED-CACHE <-> MEM1 32B-BLOCK DMA (SPR 922/923)
                // -------------------------------------------------------------
                ST_LC_DMA_LOAD: begin
                    if (bus_ready) begin
                        if (lc_dma_words_rem <= 11'd1) begin
                            bus_req     <= 1'b0;
                            dbg_retired <= 1'b1;
                            state       <= ST_FETCH_REQ;
                        end else begin
                            lc_dma_words_rem <= lc_dma_words_rem - 11'd1;
                            lc_dma_mem_addr  <= lc_dma_mem_addr + 32'd4;
                            lc_dma_lc_off    <= lc_dma_lc_off + 14'd4;
                            bus_req          <= 1'b1;
                            bus_we           <= 1'b0;
                            bus_size         <= 3'd4;
                            bus_addr         <= lc_dma_mem_addr + 32'd4;
                            bus_cached       <= 1'b0;
                        end
                    end
                end

                ST_LC_DMA_ST_RD: begin
                    // Cycle 0: lc_en=1 reads u_lcache BRAM -> lc_rdata valid on next edge
                    state <= ST_LC_DMA_ST_ISS;
                end

                ST_LC_DMA_ST_ISS: begin
                    // Cycle 1: latch lc_rdata into bus_wdata and issue MEM1 write
                    bus_req    <= 1'b1;
                    bus_we     <= 1'b1;
                    bus_size   <= 3'd4;
                    bus_addr   <= lc_dma_mem_addr;
                    bus_wdata  <= lc_rdata;
                    bus_cached <= 1'b0;
                    state      <= ST_LC_DMA_ST_WR;
                end

                ST_LC_DMA_ST_WR: begin
                    if (bus_ready) begin
                        bus_req          <= 1'b0;
                        cache_inval_en   <= 1'b1;
                        cache_inval_addr <= lc_dma_mem_addr[24:0];
                        if (lc_dma_words_rem <= 11'd1) begin
                            dbg_retired <= 1'b1;
                            state       <= ST_FETCH_REQ;
                        end else begin
                            lc_dma_words_rem <= lc_dma_words_rem - 11'd1;
                            lc_dma_mem_addr  <= lc_dma_mem_addr + 32'd4;
                            lc_dma_lc_off    <= lc_dma_lc_off + 14'd4;
                            state            <= ST_LC_DMA_ST_RD;
                        end
                    end
                end

                default: state <= ST_FETCH_REQ;
            endcase
        end
    end

endmodule
