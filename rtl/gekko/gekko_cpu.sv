// gekko_cpu.sv — 5-Stage In-Order Pipelined IBM Gekko (PPC750CXe) CPU Core (Wave 2 S7)
// Features:
//   - 5-stage pipeline: IF -> ID -> EX -> MEM -> WB with full EX/MEM/WB forwarding
//   - 64-entry zero-bubble LUTRAM BTB + 8-entry RAS (1.0-cycle predicted taken branches!)
//   - 32 KB 2-way L1 I$ (8 RAMB36E2 data + 2 RAMB18E2 TDP BRAM tags, zero LUTRAM tags!)
//   - 32 KB 2-way Write-Back Write-Allocate L1 D$ (8 RAMB36E2 SDP data + 2 RAMB18E2 TDP tags)
//   - 2-entry asynchronous Write-Back Eviction Buffer (zero store-hit HP0 stalls!)
//   - Dual-lane pipelined PS/FP32 FMA (1-cycle throughput) + iterative FP64 for op 63
//   - 2-stage pipelined 4x DSP48E2 integer multiplier (1-cycle throughput, 1-cycle mul-use)
//   - 16 KB Locked Cache Scratchpad + Hardware LC DMA + 128B WGP + full PPC750CXe ISA
//   - Shared IBAT (IF) + Shared DBAT (EX) + LUTRAM GPRs + Shared GQR quant/dequant (<24K LUTs!)
`timescale 1ns / 1ps

module gekko_cpu
    import gc_types_pkg::*;
#(
    parameter logic [31:0] RESET_PC        = 32'h8000_3100,
    parameter int          TB_CLK_DIV      = 2,
    parameter bit          ENABLE_WB_BURST = 1'b0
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
    output logic [2:0]  bus_size,
    output logic [31:0] bus_addr,
    output logic        bus_cached,
    output logic        bus_is_inst,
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
    output logic [31:0] bus_wdata,
    input  logic        bus_ready,
    input  logic [31:0] bus_rdata,
    // 32B L1 D$ Write-Back Burst Stream -> L2 (4 x 64-bit beats, WT-WA-WB + AWLEN=3)
    output logic        wb_burst_valid,
    output logic        wb_burst_alloc,
    output logic        wb_burst_cancel,
    output logic [1:0]  wb_burst_idx,
    output logic [24:5] wb_burst_pa,
    output logic [63:0] wb_burst_data64,
    input  logic        wb_burst_ready   = 1'b0,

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

    // =========================================================================
    // 1. Helper Functions (No wide signed combinational chains for Vivado 2024.1!)
    // =========================================================================
    function automatic logic is_mem1_pa(input logic [31:0] a);
        is_mem1_pa = ((a[31:28] == 4'h0) || (a[31:28] == 4'h8)) && (a[27:25] == 3'd0);
    endfunction

    function automatic logic is_lcache_addr(input logic [31:0] a);
        is_lcache_addr = (a[31:14] == 18'h38000);
    endfunction

    function automatic logic is_wgp_addr(input logic [31:0] pa, input logic [31:0] wp, input logic wpe);
        is_wgp_addr = wpe && ((pa[31:5] == wp[31:5]) ||
                      ((pa[27:5] == 23'h600400) && (wp[27:5] == 23'h600400) &&
                       (pa[31:28] == 4'hC || pa[31:28] == 4'h0)));
    endfunction

    function automatic logic [31:0] rotl32(input logic [31:0] v, input logic [4:0] sh);
        if (sh == 5'd0) rotl32 = v;
        else            rotl32 = (v << sh) | (v >> (6'd32 - {1'b0, sh}));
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

    // Flat 4-level binary-tree leading-zero counter (cuts EX ALU critical path!)
    function automatic logic [31:0] cntlzw32(input logic [31:0] v);
        logic [15:0] v16;
        logic [7:0]  v8;
        logic [3:0]  v4;
        logic [1:0]  v2;
        logic [4:0]  c;
        begin
            if (v == 32'd0) begin
                cntlzw32 = 32'd32;
            end else begin
                c[4] = ~(|v[31:16]);
                v16  = c[4] ? v[15:0]  : v[31:16];
                c[3] = ~(|v16[15:8]);
                v8   = c[3] ? v16[7:0] : v16[15:8];
                c[2] = ~(|v8[7:4]);
                v4   = c[2] ? v8[3:0]  : v8[7:4];
                c[1] = ~(|v4[3:2]);
                v2   = c[1] ? v4[1:0]  : v4[3:2];
                c[0] = ~v2[1];
                cntlzw32 = {27'd0, c};
            end
        end
    endfunction

    function automatic logic [3:0] calc_cr0(input logic [31:0] val, input logic so);
        if (val == 32'd0)  calc_cr0 = {3'b001, so};
        else if (val[31])  calc_cr0 = {3'b100, so};
        else               calc_cr0 = {3'b010, so};
    endfunction

    function automatic logic [31:0] bswap32(input logic [31:0] v);
        bswap32 = {v[7:0], v[15:8], v[23:16], v[31:24]};
    endfunction

    function automatic logic [15:0] bswap16(input logic [15:0] v);
        bswap16 = {v[7:0], v[15:8]};
    endfunction

    function automatic logic [2:0] gqr_elem_size(input logic [2:0] qtype);
        case (qtype)
            3'd4, 3'd6: gqr_elem_size = 3'd1;
            3'd5, 3'd7: gqr_elem_size = 3'd2;
            default:    gqr_elem_size = 3'd4;
        endcase
    endfunction

    // Big-Endian 64-bit byte-invariant unpack/pack (matches gekko_l2_cache & flipper_mi)
    function automatic logic [31:0] unpack_be64(
        input logic [2:0]  off,
        input logic [2:0]  sz,
        input logic [63:0] d
    );
        case (sz)
            3'd1: unpack_be64 = {24'd0, d[off*8 +: 8]};
            3'd2: unpack_be64 = {16'd0, d[off*8 +: 8], d[(off + 3'd1)*8 +: 8]};
            default: unpack_be64 = {
                d[off*8 +: 8],
                d[(off + 3'd1)*8 +: 8],
                d[(off + 3'd2)*8 +: 8],
                d[(off + 3'd3)*8 +: 8]
            };
        endcase
    endfunction

    function automatic logic [71:0] pack_be64(
        input logic [2:0]  off,
        input logic [2:0]  sz,
        input logic [31:0] wd
    );
        logic [7:0]  we_m;
        logic [63:0] d_m;
        begin
            we_m = 8'd0;
            d_m  = 64'd0;
            case (sz)
                3'd1: begin
                    we_m[off]       = 1'b1;
                    d_m[off*8 +: 8] = wd[7:0];
                end
                3'd2: begin
                    we_m[off]              = 1'b1;
                    we_m[off + 3'd1]       = 1'b1;
                    d_m[off*8 +: 8]        = wd[15:8];
                    d_m[(off+3'd1)*8 +: 8] = wd[7:0];
                end
                default: begin
                    we_m[off]              = 1'b1;
                    we_m[off + 3'd1]       = 1'b1;
                    we_m[off + 3'd2]       = 1'b1;
                    we_m[off + 3'd3]       = 1'b1;
                    d_m[off*8 +: 8]        = wd[31:24];
                    d_m[(off+3'd1)*8 +: 8] = wd[23:16];
                    d_m[(off+3'd2)*8 +: 8] = wd[15:8];
                    d_m[(off+3'd3)*8 +: 8] = wd[7:0];
                end
            endcase
            pack_be64 = {we_m, d_m};
        end
    endfunction

    // GK-3: GQR Dequantize raw 8/16-bit -> IEEE-754 FP32 (16-bit binary-tree CLZ -> half LUTs/depth!)
    function automatic logic [31:0] gqr_dequant(
        input logic [31:0] raw,
        input logic [2:0]  qtype,
        input logic [5:0]  qscale
    );
        logic [15:0] mag16, norm16;
        logic [7:0]  v8;
        logic [3:0]  v4;
        logic [1:0]  v2;
        logic        neg;
        logic [3:0]  lz16;
        logic [9:0]  exp_u;
        logic [9:0]  sc_ext;
        begin
            sc_ext = {{4{qscale[5]}}, qscale};
            if (qtype == 3'd0) begin
                gqr_dequant = raw;
            end else begin
                case (qtype)
                    3'd4: begin neg = 1'b0;    mag16 = {8'd0, raw[7:0]}; end
                    3'd5: begin neg = 1'b0;    mag16 = raw[15:0]; end
                    3'd6: begin neg = raw[7];  mag16 = raw[7]  ? {8'd0, (~raw[7:0])  + 8'd1} : {8'd0, raw[7:0]}; end
                    3'd7: begin neg = raw[15]; mag16 = raw[15] ? ((~raw[15:0]) + 16'd1)       : raw[15:0]; end
                    default: begin neg = 1'b0; mag16 = raw[15:0]; end
                endcase
                if (mag16 == 16'd0) begin
                    gqr_dequant = 32'd0;
                end else begin
                    lz16[3] = ~(|mag16[15:8]);
                    v8      = lz16[3] ? mag16[7:0] : mag16[15:8];
                    lz16[2] = ~(|v8[7:4]);
                    v4      = lz16[2] ? v8[3:0]    : v8[7:4];
                    lz16[1] = ~(|v4[3:2]);
                    v2      = lz16[1] ? v4[1:0]    : v4[3:2];
                    lz16[0] = ~v2[1];
                    norm16  = mag16 << lz16;
                    exp_u   = 10'd142 - {6'd0, lz16} - sc_ext;
                    if (exp_u[9] || exp_u == 10'd0)
                        gqr_dequant = {neg, 31'd0};
                    else if (exp_u >= 10'd255)
                        gqr_dequant = {neg, 8'hFF, 23'd0};
                    else
                        gqr_dequant = {neg, exp_u[7:0], norm16[14:0], 8'd0};
                end
            end
        end
    endfunction

    // GQR Quantize IEEE-754 FP32 -> raw 8/16/32-bit (unsigned shifts -> Vivado 2024.1 safe)
    function automatic logic [31:0] gqr_quant(
        input logic [31:0] f,
        input logic [2:0]  qtype,
        input logic [5:0]  qscale
    );
        logic        s;
        logic [9:0]  exp_u;
        logic [9:0]  sc_ext;
        logic [23:0] m;
        logic [31:0] umag;
        logic [4:0]  sh;
        begin
            sc_ext = {{4{qscale[5]}}, qscale};
            if (qtype == 3'd0) begin
                gqr_quant = f;
            end else if (f[30:23] == 8'd0) begin
                gqr_quant = 32'd0;
            end else begin
                s     = f[31];
                m     = {1'b1, f[22:0]};
                exp_u = {2'd0, f[30:23]} + sc_ext - 10'd127;
                if (exp_u[9]) begin
                    umag = 32'd0;
                end else if (exp_u >= 10'd30) begin
                    umag = 32'h0001_0000; // saturates all 8/16-bit formats
                end else begin
                    sh = exp_u[4:0];
                    if (sh >= 5'd23)
                        umag = {8'd0, m} << (sh - 5'd23);
                    else
                        umag = {8'd0, m} >> (5'd23 - sh);
                end
                case (qtype)
                    3'd4: gqr_quant = s ? 32'd0 : (umag > 32'd255   ? 32'd255   : {24'd0, umag[7:0]});
                    3'd5: gqr_quant = s ? 32'd0 : (umag > 32'd65535 ? 32'd65535 : {16'd0, umag[15:0]});
                    3'd6: begin
                        if (s) gqr_quant = (umag >= 32'd128)   ? 32'h0000_0080 : {24'd0, (~umag[7:0]) + 8'd1};
                        else   gqr_quant = (umag >  32'd127)   ? 32'h0000_007F : {24'd0, umag[7:0]};
                    end
                    3'd7: begin
                        if (s) gqr_quant = (umag >= 32'd32768) ? 32'h0000_8000 : {16'd0, (~umag[15:0]) + 16'd1};
                        else   gqr_quant = (umag >  32'd32767) ? 32'h0000_7FFF : {16'd0, umag[15:0]};
                    end
                    default: gqr_quant = f;
                endcase
            end
        end
    endfunction

    // Shared BAT Translation Function (instantiated ONLY TWICE: 1 IBAT in IF, 1 DBAT in EX!)
    function automatic logic [32:0] translate_ea(
        input logic [31:0] ea,
        input logic        mmu_en,
        input logic [31:0] bu0, input logic [31:0] bl0,
        input logic [31:0] bu1, input logic [31:0] bl1,
        input logic [31:0] bu2, input logic [31:0] bl2,
        input logic [31:0] bu3, input logic [31:0] bl3
    );
        logic [14:0] mask0, mask1, mask2, mask3;
        begin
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

    // =========================================================================
    // 2. Architectural State (LUTRAM GPRs + SPRs + BATs + Shadow Debug Regs)
    // =========================================================================
    (* ram_style = "distributed" *) logic [31:0] gpr [0:31];
    initial begin
        for (int gi = 0; gi < 32; gi = gi + 1) gpr[gi] = 32'd0;
    end
    logic        rst_clr_done;
    logic [4:0]  rst_clr_cnt;

    logic [31:0] r3_sh, r4_sh, r5_sh;
    assign dbg_r3 = r3_sh;
    assign dbg_r4 = r4_sh;
    assign dbg_r5 = r5_sh;

    logic [31:0] cr, xer, lr, ctr, msr;
    logic [63:0] tb;
    logic [3:0]  tb_div_cnt;
    logic [1:0]  tb_frac_ph;
    logic [31:0] dec;
    logic        dec_pending;
    logic [31:0] srr0, srr1, dar, dsisr;
    logic [31:0] sprg [0:3];
    logic [31:0] hid0, hid1, hid2, wpar, l2cr;
    logic [31:0] dma_u, dma_l;
    logic [31:0] sdr1, ear, iabr, dabr, ictc;
    logic [31:0] thrm1, thrm2, thrm3;
    logic [31:0] mmcr0, mmcr1, pmc1, pmc2, pmc3, pmc4, sia;
    logic [31:0] ibat_u [0:3], ibat_l [0:3];
    logic [31:0] dbat_u [0:3], dbat_l [0:3];
    logic [31:0] gqr [0:7];
    logic [31:0] sr  [0:15];
    logic        reserve_valid;
    logic [31:0] reserve_addr;

    // Interrupt detection (MSR[EE] = bit 15)
    // Register the external interrupt inside Gekko so the IRQ cone cannot reach
    // the instruction-fetch / pipeline control state in the same cycle.
    logic ext_irq_r;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) ext_irq_r <= 1'b0;
        else        ext_irq_r <= ext_irq;
    end
    wire irq_take_ext = msr[15] && ext_irq_r;
    wire irq_take_dec = msr[15] && dec_pending;
    wire irq_pending  = irq_take_ext || irq_take_dec;

    // =========================================================================
    // 3. Sub-Modules: Locked Cache, FPU/PS, 32KB 2-Way L1 I$, 32KB 2-Way L1 D$, BTB
    // =========================================================================
    // 16 KB Locked Cache Scratchpad (4 x RAMB36E2)
    logic        lc_en;
    logic [3:0]  lc_we;
    logic [11:0] lc_addr;
    logic [31:0] lc_wdata, lc_rdata;

    gekko_lcache_bram u_lcache (
        .clk(clk), .en(lc_en), .we(lc_we), .addr(lc_addr), .wdata(lc_wdata), .rdata(lc_rdata)
    );

    // Dual-Lane 4-Stage Pipelined PS/FP32 + Async 6-DSP FP64 FPU + 1-Cyc Fast Move/Compare (B10-F1/F2)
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
    logic [31:0] fpr_rd_ps0_f32, fpr_rd_ps1_f32;
    logic        fpu_resp_valid, fpu_resp_cr_we;
    logic [2:0]  fpu_resp_cr_field;
    logic [3:0]  fpu_resp_cr_val;
    logic [31:0] fpscr_val;
    logic        fpu_can_accept_pipe, fpu_can_accept_nonpipe, fpu_can_accept_async, fpu_can_accept_fast_mv;
    logic        fpu_pipe_busy, fpu_cr_pending, fpu_resp_ex_cr_done, fpu_wr_f32_exact;
    logic [3:0]  fpu_fast_cmp_val;
    logic [31:0] fpu_pending_mask, fpu_pipe_pending_mask, fpu_byp_pending_mask, fpu_ps0_exact_f32;

    gekko_fpu_ps u_fpu_ps (
        .clk                    (clk),
        .rst_n                  (rst_n),
        .req_valid              (fpu_req_valid),
        .req_opcd               (fpu_req_opcd),
        .req_xo                 (fpu_req_xo),
        .req_frd                (fpu_req_frd),
        .req_fra                (fpu_req_fra),
        .req_frb                (fpu_req_frb),
        .req_frc                (fpu_req_frc),
        .req_fm                 (fpu_req_fm),
        .req_imm                (fpu_req_imm),
        .req_rc                 (fpu_req_rc),
        .fpr_wr_en              (fpr_wr_en),
        .fpr_wr_mode            (fpr_wr_mode),
        .fpr_wr_idx             (fpr_wr_idx),
        .fpr_wr_data            (fpr_wr_data),
        .fpr_rd_idx             (fpr_rd_idx),
        .fpr_rd_ps0             (fpr_rd_ps0),
        .fpr_rd_ps0_f32         (fpr_rd_ps0_f32),
        .fpr_rd_ps1_f32         (fpr_rd_ps1_f32),
        .resp_valid             (fpu_resp_valid),
        .resp_cr_we             (fpu_resp_cr_we),
        .resp_cr_field          (fpu_resp_cr_field),
        .resp_cr_val            (fpu_resp_cr_val),
        .fpscr_out              (fpscr_val),
        .fpu_can_accept_pipe    (fpu_can_accept_pipe),
        .fpu_can_accept_nonpipe (fpu_can_accept_nonpipe),
        .fpu_can_accept_async   (fpu_can_accept_async),
        .fpu_can_accept_fast_mv (fpu_can_accept_fast_mv),
        .fpu_pipe_busy          (fpu_pipe_busy),
        .fpu_pending_mask       (fpu_pending_mask),
        .fpu_pipe_pending_mask  (fpu_pipe_pending_mask),
        .fpu_byp_pending_mask   (fpu_byp_pending_mask),
        .fpr_ps0_exact_f32      (fpu_ps0_exact_f32),
        .fpu_cr_pending         (fpu_cr_pending),
        .fpu_fast_cmp_val       (fpu_fast_cmp_val),
        .fpu_resp_ex_cr_done    (fpu_resp_ex_cr_done),
        .fpu_wr_f32_exact       (fpu_wr_f32_exact)
    );

    // -------------------------------------------------------------------------
    // 32 KB 2-Way L1 Instruction Cache (8 RAMB36E2 data + 2 RAMB18E2 TDP tags)
    // -------------------------------------------------------------------------
    logic        ic_d_we0, ic_d_we1;
    logic [7:0]  ic_d_be;
    logic [10:0] ic_d_waddr, ic_d_raddr;
    logic [63:0] ic_d_wdata, ic_d_rdata0, ic_d_rdata1;
    logic        ic_d_re;

    gekko_l1_data_sdp_bram u_ic_data_w0 (
        .clk(clk), .we_en(ic_d_we0), .we(ic_d_be), .waddr(ic_d_waddr), .wdata(ic_d_wdata),
        .re(ic_d_re), .raddr(ic_d_raddr), .rdata(ic_d_rdata0)
    );
    gekko_l1_data_sdp_bram u_ic_data_w1 (
        .clk(clk), .we_en(ic_d_we1), .we(ic_d_be), .waddr(ic_d_waddr), .wdata(ic_d_wdata),
        .re(ic_d_re), .raddr(ic_d_raddr), .rdata(ic_d_rdata1)
    );

    logic        ic_t_a_en, ic_t_a_we0, ic_t_a_we1;
    logic [8:0]  ic_t_a_addr;
    logic [17:0] ic_t_a_wdata, ic_t_a_rd0, ic_t_a_rd1;
    logic        snp_t_b_en;
    logic [8:0]  snp_t_b_addr;
    logic [17:0] ic_t_b_rd0, ic_t_b_rd1;

    gekko_l1_tag_tdp_bram u_ic_tag_w0 (
        .clk(clk), .a_en(ic_t_a_en), .a_we(ic_t_a_we0), .a_addr(ic_t_a_addr), .a_wdata(ic_t_a_wdata), .a_rdata(ic_t_a_rd0),
        .b_en(snp_t_b_en), .b_addr(snp_t_b_addr), .b_rdata(ic_t_b_rd0)
    );
    gekko_l1_tag_tdp_bram u_ic_tag_w1 (
        .clk(clk), .a_en(ic_t_a_en), .a_we(ic_t_a_we1), .a_addr(ic_t_a_addr), .a_wdata(ic_t_a_wdata), .a_rdata(ic_t_a_rd1),
        .b_en(snp_t_b_en), .b_addr(snp_t_b_addr), .b_rdata(ic_t_b_rd1)
    );

    // -------------------------------------------------------------------------
    // 32 KB 2-Way Write-Back Write-Allocate L1 Data Cache (8 RAMB36E2 + 2 RAMB18E2)
    // -------------------------------------------------------------------------
    logic        dc_d_we0, dc_d_we1;
    logic [7:0]  dc_d_be;
    logic [10:0] dc_d_waddr, dc_d_raddr;
    logic [63:0] dc_d_wdata, dc_d_rdata0, dc_d_rdata1;
    logic        dc_d_re;

    gekko_l1_data_sdp_bram u_dc_data_w0 (
        .clk(clk), .we_en(dc_d_we0), .we(dc_d_be), .waddr(dc_d_waddr), .wdata(dc_d_wdata),
        .re(dc_d_re), .raddr(dc_d_raddr), .rdata(dc_d_rdata0)
    );
    gekko_l1_data_sdp_bram u_dc_data_w1 (
        .clk(clk), .we_en(dc_d_we1), .we(dc_d_be), .waddr(dc_d_waddr), .wdata(dc_d_wdata),
        .re(dc_d_re), .raddr(dc_d_raddr), .rdata(dc_d_rdata1)
    );

    logic        dc_t_a_en, dc_t_a_we0, dc_t_a_we1;
    logic [8:0]  dc_t_a_addr;
    logic [17:0] dc_t_a_wdata, dc_t_a_rd0, dc_t_a_rd1;
    logic [17:0] dc_t_b_rd0, dc_t_b_rd1;

    gekko_l1_tag_tdp_bram u_dc_tag_w0 (
        .clk(clk), .a_en(dc_t_a_en), .a_we(dc_t_a_we0), .a_addr(dc_t_a_addr), .a_wdata(dc_t_a_wdata), .a_rdata(dc_t_a_rd0),
        .b_en(snp_t_b_en), .b_addr(snp_t_b_addr), .b_rdata(dc_t_b_rd0)
    );
    gekko_l1_tag_tdp_bram u_dc_tag_w1 (
        .clk(clk), .a_en(dc_t_a_en), .a_we(dc_t_a_we1), .a_addr(dc_t_a_addr), .a_wdata(dc_t_a_wdata), .a_rdata(dc_t_a_rd1),
        .b_en(snp_t_b_en), .b_addr(snp_t_b_addr), .b_rdata(dc_t_b_rd1)
    );

    // GK-2: L1 I$ and D$ valid epochs live inside the 512x18 Tag BRAMs ({epoch[6:0], tag[10:0]}).
    // Epoch 0 is permanently invalid; active epochs are 1..127 (O(1) clear-all via epoch bump,
    // 512-cycle scrub of that cache's Tag BRAMs only on 127->1 wrap).
    logic [6:0]  ic_epoch, dc_epoch;
    logic        meta_rst_seen;
    logic [8:0]  ic_scrub_cnt, dc_scrub_cnt;
    logic        ic_scrub_done, dc_scrub_done;
    logic        ic_clear_all, dc_clear_all;
    initial begin
        meta_rst_seen = 1'b0;
        ic_epoch      = 7'd1;
        dc_epoch      = 7'd1;
        ic_scrub_cnt  = 9'd0;
        dc_scrub_cnt  = 9'd0;
        ic_scrub_done = 1'b1;
        dc_scrub_done = 1'b1;
    end
    wire ic_wrap_req = ic_scrub_done && ic_clear_all && (ic_epoch == 7'd127);
    wire dc_wrap_req = dc_scrub_done && dc_clear_all && (dc_epoch == 7'd127);

    always_ff @(posedge clk) begin
        if (!rst_n) begin
            if (!meta_rst_seen) begin
                meta_rst_seen <= 1'b1;
                if (ic_epoch == 7'd127) begin
                    ic_epoch      <= 7'd1;
                    ic_scrub_done <= 1'b0;
                    ic_scrub_cnt  <= 9'd0;
                end else begin
                    ic_epoch <= ic_epoch + 7'd1;
                end
                if (dc_epoch == 7'd127) begin
                    dc_epoch      <= 7'd1;
                    dc_scrub_done <= 1'b0;
                    dc_scrub_cnt  <= 9'd0;
                end else begin
                    dc_epoch <= dc_epoch + 7'd1;
                end
            end
        end else begin
            meta_rst_seen <= 1'b0;
            if (!ic_scrub_done) begin
                ic_scrub_cnt <= ic_scrub_cnt + 9'd1;
                if (ic_scrub_cnt == 9'd511) ic_scrub_done <= 1'b1;
            end else if (ic_clear_all) begin
                if (ic_epoch == 7'd127) begin
                    ic_epoch      <= 7'd1;
                    ic_scrub_done <= 1'b0;
                    ic_scrub_cnt  <= 9'd0;
                end else begin
                    ic_epoch <= ic_epoch + 7'd1;
                end
            end
            if (!dc_scrub_done) begin
                dc_scrub_cnt <= dc_scrub_cnt + 9'd1;
                if (dc_scrub_cnt == 9'd511) dc_scrub_done <= 1'b1;
            end else if (dc_clear_all) begin
                if (dc_epoch == 7'd127) begin
                    dc_epoch      <= 7'd1;
                    dc_scrub_done <= 1'b0;
                    dc_scrub_cnt  <= 9'd0;
                end else begin
                    dc_epoch <= dc_epoch + 7'd1;
                end
            end
        end
    end

    // Clean 1R1W LUTRAM LRU arrays (512x1 each) with 1-entry registered write bypass
    (* ram_style = "distributed" *) logic ic_lru_mem [0:511];
    (* ram_style = "distributed" *) logic dc_lru_mem [0:511];
    initial begin
        for (int ii = 0; ii < 512; ii = ii + 1) begin
            ic_lru_mem[ii] = 1'b0;
            dc_lru_mem[ii] = 1'b0;
        end
    end
    logic       ic_lru_we, dc_lru_we;
    logic [8:0] ic_lru_waddr, dc_lru_waddr;
    logic       ic_lru_wdata, dc_lru_wdata;
    always_ff @(posedge clk) begin
        if (ic_lru_we) ic_lru_mem[ic_lru_waddr] <= ic_lru_wdata;
        if (dc_lru_we) dc_lru_mem[dc_lru_waddr] <= dc_lru_wdata;
    end

    // GK-1: 512 x 16-bit D$ Dirty+Epoch SDP BRAM (1 x RAMB18E2) + 1-cycle registered write stage
    // Byte 0 = Way 0 {epoch[6:0], dirty}, Byte 1 = Way 1 {epoch[6:0], dirty}.
    // Eliminates 1024 FFs, 6-iter md_* loops (~6.9K LUTs), and 512-bit priority encoder (~1.2K LUTs)!
    logic [1:0]  dc_dirty_wr_we;
    logic [8:0]  dc_dirty_wr_addr;
    logic [15:0] dc_dirty_wr_data;
    logic [63:0] dc_dirty_grp;      // 1 bit per 8-set group (skip clean groups during sync/HALT)

    wire         dc_dirty_we_en = !dc_scrub_done || (dc_dirty_wr_we != 2'b00);
    wire  [1:0]  dc_dirty_we    = !dc_scrub_done ? 2'b11 : dc_dirty_wr_we;
    wire  [8:0]  dc_dirty_waddr = !dc_scrub_done ? dc_scrub_cnt : dc_dirty_wr_addr;
    wire  [15:0] dc_dirty_wdata = !dc_scrub_done ? 16'd0 : dc_dirty_wr_data;

    logic        dc_dirty_re;
    logic [8:0]  dc_dirty_raddr;
    logic [15:0] dc_dirty_rdata;

    gekko_l1_dirty_sdp_bram u_dc_dirty (
        .clk   (clk),
        .we_en (dc_dirty_we_en),
        .we    (dc_dirty_we),
        .waddr (dc_dirty_waddr),
        .wdata (dc_dirty_wdata),
        .re    (dc_dirty_re),
        .raddr (dc_dirty_raddr),
        .rdata (dc_dirty_rdata)
    );

    // 1-entry per-byte write-to-read bypass for simultaneous Port A write / Port B read,
    // plus live override from registered dc_dirty_wr_* for back-to-back store->probe to same set.
    logic [8:0] dc_dirty_rd_addr_q;
    logic       dc_dirty_byp_v0, dc_dirty_byp_v1;
    logic [7:0] dc_dirty_byp_d0, dc_dirty_byp_d1;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dc_dirty_byp_v0 <= 1'b0;
            dc_dirty_byp_v1 <= 1'b0;
        end else if (dc_dirty_re) begin
            dc_dirty_byp_v0 <= dc_dirty_we_en && dc_dirty_we[0] && (dc_dirty_waddr == dc_dirty_raddr);
            dc_dirty_byp_v1 <= dc_dirty_we_en && dc_dirty_we[1] && (dc_dirty_waddr == dc_dirty_raddr);
        end else if (dc_dirty_we_en && (dc_dirty_waddr == dc_dirty_rd_addr_q)) begin
            if (dc_dirty_we[0]) dc_dirty_byp_v0 <= 1'b1;
            if (dc_dirty_we[1]) dc_dirty_byp_v1 <= 1'b1;
        end
    end
    always_ff @(posedge clk) begin
        if (dc_dirty_re) begin
            dc_dirty_rd_addr_q <= dc_dirty_raddr;
            dc_dirty_byp_d0    <= dc_dirty_wdata[7:0];
            dc_dirty_byp_d1    <= dc_dirty_wdata[15:8];
        end else if (dc_dirty_we_en && (dc_dirty_waddr == dc_dirty_rd_addr_q)) begin
            if (dc_dirty_we[0]) dc_dirty_byp_d0 <= dc_dirty_wdata[7:0];
            if (dc_dirty_we[1]) dc_dirty_byp_d1 <= dc_dirty_wdata[15:8];
        end
    end

    wire [7:0] dc_dirty_eff0 = (dc_dirty_wr_we[0] && (dc_dirty_wr_addr == dc_dirty_rd_addr_q)) ? dc_dirty_wr_data[7:0]  :
                               dc_dirty_byp_v0                                                 ? dc_dirty_byp_d0        :
                               dc_dirty_rdata[7:0];
    wire [7:0] dc_dirty_eff1 = (dc_dirty_wr_we[1] && (dc_dirty_wr_addr == dc_dirty_rd_addr_q)) ? dc_dirty_wr_data[15:8] :
                               dc_dirty_byp_v1                                                 ? dc_dirty_byp_d1        :
                               dc_dirty_rdata[15:8];
    wire       dc_d_dirty0   = dc_scrub_done && (dc_dirty_eff0 == {dc_epoch, 1'b1});
    wire       dc_d_dirty1   = dc_scrub_done && (dc_dirty_eff1 == {dc_epoch, 1'b1});

    // 1-Entry Store-to-Load Forwarding Bypass for SDP BRAM simultaneous Port A write / Port B read
    logic        st_fwd_v;
    logic [24:3] st_fwd_pa;
    logic [7:0]  st_fwd_be;
    logic [63:0] st_fwd_data;

    // -------------------------------------------------------------------------
    // 64-Entry Zero-Bubble BTB + 8-Entry RAS
    // -------------------------------------------------------------------------
    logic [31:0] pc_fetch;
    logic        btb_pred_taken, btb_pred_hit, btb_pred_way;
    logic        btb_ras_nonempty;
    logic [31:0] btb_ras_top_pc;
    logic [1:0]  btb_pred_cnt;
    logic [31:0] btb_pred_target;
    logic        btb_inval_all;
    logic        btb_upd_valid, btb_upd_is_br, btb_upd_is_call, btb_upd_is_ret, btb_upd_taken;
    logic [31:0] btb_upd_pc, btb_upd_target;
    logic        ex_pred_hit, ex_pred_way;
    logic [1:0]  ex_pred_cnt;

    gekko_btb_ras u_btb (
        .clk         (clk),
        .rst_n       (rst_n),
        .inval_all   (btb_inval_all),
        .lookup_pc   (pc_fetch),
        .pred_taken  (btb_pred_taken),
        .pred_target (btb_pred_target),
        .pred_hit    (btb_pred_hit),
        .pred_way    (btb_pred_way),
        .pred_cnt    (btb_pred_cnt),
        .ras_nonempty(btb_ras_nonempty),
        .ras_top_pc  (btb_ras_top_pc),
        .upd_valid   (btb_upd_valid),
        .upd_is_br   (btb_upd_is_br),
        .upd_is_call (btb_upd_is_call),
        .upd_is_ret  (btb_upd_is_ret),
        .upd_taken   (btb_upd_taken),
        .upd_old_hit (ex_pred_hit),
        .upd_old_way (ex_pred_way),
        .upd_old_cnt (ex_pred_cnt),
        .upd_pc      (btb_upd_pc),
        .upd_target  (btb_upd_target)
    );

    // =========================================================================
    // 4. Unified Coherency Snoop / DI / icbi Pipeline (Port B of I$ & D$ Tags)
    // =========================================================================
    // 4-entry snoop hold FIFO (prevents dma_snoop_en / icbi drops during 1/cyc di_ic_inval_en)
    logic [20:0] snp_hold_fifo [0:3]; // {ic_only, pa[24:5]}
    logic [1:0]  snp_hold_wptr, snp_hold_rptr;
    logic [2:0]  snp_hold_cnt;
    wire         snp_hold_v       = (snp_hold_cnt != 3'd0);
    wire         snp_hold_full    = (snp_hold_cnt == 3'd4);
    wire         snp_hold_ic_only = snp_hold_fifo[snp_hold_rptr][20];
    wire [24:5]  snp_hold_pa      = snp_hold_fifo[snp_hold_rptr][19:0];
    logic        snp_hold_entry_v [0:3];
    always_comb begin
        for (int shi = 0; shi < 4; shi = shi + 1) begin
            logic [1:0] rel_idx;
            rel_idx = 2'(shi) - snp_hold_rptr;
            snp_hold_entry_v[shi] = ({1'b0, rel_idx} < snp_hold_cnt);
        end
    end
    function automatic logic snp_hold_match_pa(input logic [19:0] pa20, input logic include_ic_only);
        snp_hold_match_pa = 1'b0;
        for (int shi = 0; shi < 4; shi = shi + 1) begin
            if (snp_hold_entry_v[shi] && (include_ic_only || !snp_hold_fifo[shi][20]) &&
                (snp_hold_fifo[shi][19:0] == pa20))
                snp_hold_match_pa = 1'b1;
        end
    endfunction
    function automatic logic dc_snoop_active_pa(input logic [19:0] pa20);
        dc_snoop_active_pa = (di_ic_inval_en && (di_ic_inval_addr == pa20)) ||
                             (dma_snoop_en   && (dma_snoop_addr[24:5] == pa20)) ||
                             (snp_issue_v    && !snp_issue_ic_only && (snp_issue_pa  == pa20)) ||
                             (snp_chk_v      && !snp_chk_ic_only   && (snp_chk_pa    == pa20)) ||
                             (snp_dc_inv_any && (snp_dc_inv_pa == pa20)) ||
                             snp_hold_match_pa(pa20, 1'b0);
    endfunction
    logic        icbi_req_v;
    logic [24:5] icbi_req_pa;

    logic        snp_chk_v, snp_chk_ic_only;
    logic [24:5] snp_chk_pa;

    // Registered Stage-2 snoop Tag-BRAM invalidation pulses (zero BRAM->stall timing path!)
    logic        snp_ic_inv_w0, snp_ic_inv_w1;
    logic [24:5] snp_ic_inv_pa;
    wire         snp_ic_inv_any = snp_ic_inv_w0 || snp_ic_inv_w1;

    logic        snp_dc_inv_w0, snp_dc_inv_w1;
    logic [24:5] snp_dc_inv_pa;
    wire         snp_dc_inv_any = snp_dc_inv_w0 || snp_dc_inv_w1;

    // Registered CPU-side single-line D$ Tag invalidation & I$ victim invalidation
    logic        mm_tag_inval_w0, mm_tag_inval_w1;
    logic [8:0]  mm_tag_inval_set;
    wire         mm_tag_inval_any = mm_tag_inval_w0 || mm_tag_inval_w1;
    logic        ic_victim_inval_pend;

    // Combinational selection of Port B lookup for this cycle
    logic        snp_issue_v, snp_issue_ic_only;
    logic [24:5] snp_issue_pa;
    always_comb begin
        snp_issue_v       = 1'b0;
        snp_issue_ic_only = 1'b0;
        snp_issue_pa      = 20'd0;
        if (di_ic_inval_en) begin
            snp_issue_v       = 1'b1;
            snp_issue_ic_only = 1'b0;
            snp_issue_pa      = di_ic_inval_addr;
        end else if (dma_snoop_en) begin
            snp_issue_v       = 1'b1;
            snp_issue_ic_only = 1'b0;
            snp_issue_pa      = dma_snoop_addr[24:5];
        end else if (snp_hold_v) begin
            snp_issue_v       = 1'b1;
            snp_issue_ic_only = snp_hold_ic_only;
            snp_issue_pa      = snp_hold_pa;
        end else if (icbi_req_v) begin
            snp_issue_v       = 1'b1;
            snp_issue_ic_only = 1'b1;
            snp_issue_pa      = icbi_req_pa;
        end
    end

    assign snp_t_b_en   = snp_issue_v;
    assign snp_t_b_addr = snp_issue_pa[13:5];

    // =========================================================================
    // 5. 2-Entry Write-Back Eviction Buffer & Unified Bus Arbiter
    // =========================================================================
    // GK-4b: 8 x 64-bit 1R1W SDP LUTRAM WB Eviction Buffer (replaces 768 FFs of wb_buf_data + mm_evict_buf!)
    logic        wb_buf_v        [0:1];
    logic [24:5] wb_buf_pa       [0:1];
    logic        wb_buf_inval_l2 [0:1];
    logic        wb_buf_is_flush [0:1];
    logic        wb_buf_cancel   [0:1];
    logic        mm_evict_cancel;
    (* ram_style = "distributed" *) logic [63:0] wb_buf_mem [0:7];
    initial begin
        for (int wi = 0; wi < 8; wi = wi + 1) wb_buf_mem[wi] = 64'd0;
    end
    logic        wb_buf_head, wb_buf_tail;
    logic [1:0]  wb_buf_cnt;
    logic [2:0]  wb_drain_widx;

    wire wb_buf_empty = (wb_buf_cnt == 2'd0);
    wire wb_buf_full  = (wb_buf_cnt == 2'd2);

    function automatic logic wb_cam_hit(
        input logic [19:0] pa20,
        input logic        v0, input logic [19:0] p0,
        input logic        v1, input logic [19:0] p1
    );
        wb_cam_hit = (v0 && (p0 == pa20)) || (v1 && (p1 == pa20));
    endfunction

    typedef enum logic [2:0] {
        BO_IDLE,
        BO_IC_MISS,
        BO_DC_MISS,
        BO_DC_UNC,
        BO_WB
    } bus_owner_t;

    bus_owner_t  bus_owner;
    logic        ic_fill_way, ic_fill_cancel;
    logic [31:0] ic_fill_pa;
    logic        ic_fill_cached;
    logic [3:0]  ic_fill_seen;

    logic        dc_fill_way, dc_fill_cancel;
    logic [31:0] dc_fill_pa;
    logic [3:0]  dc_fill_seen;

    assign bus_is_inst = (bus_owner == BO_IC_MISS);

    wire [2:0]  wb_nx_w  = wb_drain_widx - 3'd1;
    wire        use_wb_burst = ENABLE_WB_BURST && !wb_buf_is_flush[wb_buf_head];
    wire [1:0]  wb_rd_bt = use_wb_burst
                           ? ((bus_owner == BO_IDLE) ? 2'd0 : wb_drain_widx[1:0])
                           : ((bus_owner == BO_IDLE) ? 2'd3 : wb_nx_w[2:1]);
    wire [63:0] wb_rd_dw = wb_buf_mem[{wb_buf_head, wb_rd_bt}];

    // =========================================================================
    // 6. Pipeline Stage Declarations & Stall / Flush Controls
    // =========================================================================
    // Forward declarations for cross-stage wires (Batch 11a: localized per-stage mem_stall copies!)
    (* KEEP = "TRUE", MAX_FANOUT = 32 *) logic mem_stall;
    (* KEEP = "TRUE", MAX_FANOUT = 32 *) logic mem_stall_fe;
    (* KEEP = "TRUE", MAX_FANOUT = 32 *) logic mem_stall_ex;
    logic        ex_stall, ex_stall_nomem, id_stall;
    (* KEEP = "TRUE", MAX_FANOUT = 32 *) logic ex_flush_fe; // Branch mispredict / sc / rfi / FP trap / serial flush of IF & ID
    // Precomputed EX->MEM 1-cycle fast-hit / stall-eligibility flags (cuts 6+ LUT levels off u_dc_tag_w0 -> mem_stall!)
    logic        mem_fast_dc_ld_elig_q, mem_fast_dc_st_elig_q, mem_fast_wgp_32_elig_q;
    logic        mem_fast_dcbst_elig_q, mem_fast_dcbi_elig_q;
    logic        mem_idle_always_stall_q, mem_idle_stall_on_miss_q;
    logic [31:0] ex_redirect_pc;
    logic        irq_drain;        // Drain pipeline before taking Ext/DEC IRQ
    logic [31:0] arch_next_pc;

    // --- Stage 1: IF ---
    logic        if_v;             // BRAM read for if_pc is returning this cycle
    logic [31:0] if_pc, if_pa;
    logic        if_cached, if_pred_taken, if_pred_hit, if_pred_way;
    logic [1:0]  if_pred_cnt;
    logic [31:0] if_pred_target;

    logic        if_skid_v;        // 1-entry skid buffer when ID stalls
    logic [31:0] if_skid_pc, if_skid_insn, if_skid_pred_target;
    logic        if_skid_pred_taken, if_skid_pred_hit, if_skid_pred_way;
    logic [1:0]  if_skid_pred_cnt;

    logic        ic_miss_active;   // Waiting for L2/DDR4 I$ miss fill
    logic        ic_miss_req;      // Handshake to Bus Arbiter
    logic        ic_miss_way;      // Pre-selected victim way from IF tag lookup
    logic [31:0] ic_miss_pc, ic_miss_pa, ic_miss_pred_target;
    logic        ic_miss_cached, ic_miss_pred_taken, ic_miss_pred_hit, ic_miss_pred_way;
    logic [1:0]  ic_miss_pred_cnt;
    logic        ic_miss_flushed;  // Redirect occurred while I$ miss in flight -> discard on return

    // --- Stage 2: ID ---
    logic        id_v;
    logic [31:0] id_pc, id_insn, id_pred_target;
    logic        id_pred_taken, id_pred_hit, id_pred_way;
    logic [1:0]  id_pred_cnt;

    // --- Stage 3: EX ---
    typedef enum logic [3:0] {
        CLS_NOP,
        CLS_ALU,
        CLS_BR,
        CLS_MUL,
        CLS_DIV,
        CLS_LOAD,
        CLS_STORE,
        CLS_FPU_PIPE,
        CLS_FPU_FAST_MV,
        CLS_FPU_FAST_CMP,
        CLS_FPU_ASYNC,
        CLS_FPU_SLOW,
        CLS_CACHE,
        CLS_MULTI,
        CLS_SERIAL
    } insn_cls_t;

    logic        ex_v;
    logic [31:0] ex_pc, ex_insn, ex_pred_target;
    logic        ex_pred_taken;
    insn_cls_t   ex_cls;
    logic [4:0]  ex_ra, ex_rb, ex_rs, ex_dst;
    logic        ex_uses_ra, ex_ra_is_ra0, ex_uses_rb, ex_uses_rs;
    logic        ex_gpr_we, ex_upd_we;
    logic        ex_is_fp_insn, ex_is_fp_mem, ex_is_fp64, ex_is_psq;
    logic        ex_is_lwarx, ex_is_stwcx;
    logic        ex_sign_ext, ex_bswap;
    logic [2:0]  ex_mem_sz;
    logic        ex_writes_cr_late, ex_writes_xer_late;
    logic        ex_reads_cr, ex_reads_xer;
    logic [31:0] ex_ra_r, ex_rb_r, ex_rs_r;
    // Precomputed ID->EX forwarding select bits (removes 5-bit MEM comparators & class decode from EX critical path!)
    logic        ex_ra_is_zero;
    logic        ex_fwd_ra_alu, ex_fwd_ra_ea;
    logic        ex_fwd_rb_alu, ex_fwd_rb_ea;
    logic        ex_fwd_rs_alu, ex_fwd_rs_ea;

    // --- Stage 4: MEM ---
    typedef enum logic [4:0] {
        MM_IDLE,
        MM_EVICT_RD,
        MM_DC_FILL,
        MM_DC_COMMIT,
        MM_DC_REDO,
        MM_DC_SPLIT_HI,
        MM_BUS_WAIT,
        MM_BUS_HI,
        MM_WGP_WAIT,
        MM_PSQ_DEQ,
        MM_PSQ_QUANT,
        MM_LC_HI,
        MM_LC_WR_LO,
        MM_LC_WR_HI,
        MM_FLUSH_RD,
        MM_DCBZ_ZERO,
        MM_DIV,
        MM_FPU_WAIT,
        MM_MULTI,
        MM_MULTI_LC_RD,
        MM_MULTI_DC_CHK,
        MM_MULTI_BUS,
        MM_LC_DMA_FLUSH,
        MM_LC_DMA_LD,
        MM_LC_DMA_ST_RD,
        MM_LC_DMA_ST_WR,
        MM_SYNC_TAG,
        MM_SYNC_CHK,
        MM_SYNC_RD,
        MM_SYNC_WAIT,
        MM_UPD_WB,
        MM_SPAN_CHK
    } mem_fsm_t;

    mem_fsm_t    mm_st;
    logic        mem_v;
    logic [31:0] mem_pc, mem_insn;
    insn_cls_t   mem_cls;
    logic [4:0]  mem_dst, mem_ra;
    logic        mem_gpr_we, mem_upd_we;
    logic [31:0] mem_alu_res, mem_ea, mem_pa, mem_wval, mem_hi_word;
    logic        mem_cached, mem_is_lcache, mem_is_wgp, mem_is_mem1_cached;
    logic        mem_is_fp, mem_is_fp64, mem_is_psq, mem_is_lwarx;
    logic        mem_sign_ext, mem_bswap;
    logic [2:0]  mem_sz, mem_psq_type;
    logic [5:0]  mem_psq_scale;
    logic        mem_spans_dw;
    logic        mem_mul_hi, mem_mul_rc, mem_mul_oe;
    logic [2:0]  mem_cache_op; // 0=dcbst, 1=dcbf, 2=dcbi, 3=dcbz/dcbz_l, 4=icbi
    logic        mem_is_halt, mem_is_sync, mem_is_eieio;
    logic [31:0] mem_psq_f0, mem_psq_f1;

    // MEM working registers for slow paths (evict/fill/flush/dcbz/div/multi/lc-dma/sync)
    logic [2:0]  mm_beat;
    logic        mm_way;
    logic [24:5] mm_evict_pa;
    logic        mm_evict_inval_l2;
    logic [1:0]  mm_after_evict; // 0=DC_FILL, 1=DCBZ_ZERO, 2=MULTI_FILL
    logic        mm_dc_bus_req, mm_dc_bus_we, mm_dc_bus_burst, mm_dc_bus_cached;
    logic [2:0]  mm_dc_bus_size;
    logic [31:0] mm_dc_bus_addr, mm_dc_bus_wdata;
    logic        mm_redo_from_multi;
    logic        mm_split_hi;
    logic [31:0] mm_split_lo_val;

    // Multi-word (lmw/stmw/lsw*/stsw*/dcbz-lc/unc) working regs
    logic        multi_is_load, multi_is_dcbz, multi_is_str;
    logic [4:0]  multi_reg;
    logic [3:0]  multi_cnt;
    logic [31:0] multi_ea, multi_pa;
    logic        multi_cached;
    logic [6:0]  str_bytes_rem;
    logic [1:0]  str_byte_pos;
    logic [31:0] str_accum;

    // Divider working regs
    logic        div_signed, div_rc, div_oe, div_neg_q, div_neg_a, div_zero, div_ovf;
    logic [5:0]  div_step;
    logic [31:0] div_dividend, div_divisor, div_rem, div_quot;

    // LC DMA working regs
    logic [31:0] lc_dma_mem_addr;
    logic [13:0] lc_dma_lc_off;
    logic [10:0] lc_dma_words_rem;
    logic        lc_dma_is_load;

    // Sync/Halt dirty line scan regs
    logic [8:0]  sync_set;
    logic        sync_way;

    // 2-Stage Pipelined 4x DSP48E2 Integer Multiplier (reset-free MREG/PREG!)
    (* use_dsp = "yes" *) logic signed [35:0] mul_p_ll;
    (* use_dsp = "yes" *) logic signed [33:0] mul_p_lh;
    (* use_dsp = "yes" *) logic signed [33:0] mul_p_hl;
    (* use_dsp = "yes" *) logic signed [31:0] mul_p_hh;

    // --- Stage 5: WB ---
    logic        wb_v;
    logic [31:0] wb_pc, wb_insn;
    logic        wb_gpr_we;
    logic [4:0]  wb_gpr_dst;
    logic [31:0] wb_gpr_val;

    // =========================================================================
    // 7. IF Stage: Shared IBAT + 32KB 2-Way I$ Hit Detection + Skid Control
    // =========================================================================
    wire [32:0] if0_tr      = translate_ea(pc_fetch, msr[5],
                                           ibat_u[0], ibat_l[0], ibat_u[1], ibat_l[1],
                                           ibat_u[2], ibat_l[2], ibat_u[3], ibat_l[3]);
    wire [31:0] if0_pa      = if0_tr[31:0];
    wire        if0_cached  = if0_tr[32];

    wire        if_snp_coll = cache_inval_all ||
                              (di_ic_inval_en && (di_ic_inval_addr == if_pa[24:5])) ||
                              (dma_snoop_en   && (dma_snoop_addr[24:5] == if_pa[24:5])) ||
                              (snp_issue_v    && (snp_issue_pa  == if_pa[24:5])) ||
                              (snp_chk_v      && (snp_chk_pa    == if_pa[24:5])) ||
                              (snp_ic_inv_any && (snp_ic_inv_pa == if_pa[24:5])) ||
                              snp_hold_match_pa(if_pa[24:5], 1'b1);
    wire        if_ic_elig  = if_cached && is_mem1_pa(if_pa) && !if_snp_coll && ic_scrub_done;
    wire        ic_a_v0     = ic_scrub_done && (ic_t_a_rd0[17:11] == ic_epoch);
    wire        ic_a_v1     = ic_scrub_done && (ic_t_a_rd1[17:11] == ic_epoch);
    wire        if_hit_w0   = if_ic_elig && (ic_t_a_rd0 == {ic_epoch, if_pa[24:14]});
    wire        if_hit_w1   = if_ic_elig && (ic_t_a_rd1 == {ic_epoch, if_pa[24:14]});
    wire        if_ic_hit   = if_hit_w0 || if_hit_w1;
    wire [63:0] if_hit_dw64 = if_hit_w0 ? ic_d_rdata0 : ic_d_rdata1;
    wire [31:0] if_hit_insn = if_pa[2] ? if_hit_dw64[63:32] : if_hit_dw64[31:0];
    wire        ic_lru_val  = (ic_lru_we && (ic_lru_waddr == if_pa[13:5])) ? ic_lru_wdata : ic_lru_mem[if_pa[13:5]];

    wire        fe_blocked_nomem = id_stall || ex_stall_nomem;
    (* KEEP = "TRUE", MAX_FANOUT = 32 *) wire fe_blocked = fe_blocked_nomem || mem_stall_fe;
    // B9-3: ID-stage static branch redirect on BTB miss (1-cycle taken penalty vs 3-cycle EX flush)
    wire        id_br_uncond   = (id_insn[31:26] == 6'd18);
    wire        id_br_cond_bwd = (id_insn[31:26] == 6'd16) && id_insn[15]; // backward bc/bdnz (BD < 0)
    wire        id_br_blr      = (id_insn[31:26] == 6'd19) && (id_insn[10:1] == 10'd16) && id_insn[25] && id_insn[23] && btb_ras_nonempty;
    wire [31:0] id_br_li_sext  = {{6{id_insn[25]}}, id_insn[25:2], 2'b00};
    wire [31:0] id_br_bd_sext  = {{16{id_insn[15]}}, id_insn[15:2], 2'b00};
    wire [31:0] id_static_tgt  = id_br_uncond   ? (id_insn[1] ? id_br_li_sext : (id_pc + id_br_li_sext)) :
                                 id_br_cond_bwd ? (id_insn[1] ? id_br_bd_sext : (id_pc + id_br_bd_sext)) :
                                                  btb_ras_top_pc;
    wire        id_static_redir = id_v && !id_pred_taken && !ex_flush_fe && !fe_blocked &&
                                  !irq_drain && !irq_pending && if_can_run &&
                                  (id_br_uncond || id_br_cond_bwd || id_br_blr);
    wire        if_can_run  = rst_clr_done && ic_scrub_done && dc_scrub_done && !ic_wrap_req && !dc_wrap_req && cpu_enable && !dbg_halted && !irq_drain && !(mem_v && mem_is_halt);
    wire        if_feeding  = if_can_run && !ex_flush_fe && !fe_blocked && !ic_miss_active;
    wire        ic_tag_port_busy = snp_ic_inv_any || ic_victim_inval_pend;

    // I$ Data & Tag BRAM Port A control
    wire [31:0] ic_burst_w0 = {ic_burst_data64[7:0],   ic_burst_data64[15:8],
                               ic_burst_data64[23:16], ic_burst_data64[31:24]};
    wire [31:0] ic_burst_w1 = {ic_burst_data64[39:32], ic_burst_data64[47:40],
                               ic_burst_data64[55:48], ic_burst_data64[63:56]};
    wire        ic_burst_wr_now = (bus_owner == BO_IC_MISS) && ic_burst_valid &&
                                  ic_fill_cached && is_mem1_pa(ic_fill_pa) && !ic_fill_cancel &&
                                  !cache_inval_all && !ic_clear_all &&
                                  !(dma_snoop_en   && (dma_snoop_addr[24:5] == ic_fill_pa[24:5])) &&
                                  !(di_ic_inval_en && (di_ic_inval_addr     == ic_fill_pa[24:5]));
    wire        ic_fill_commit  = (bus_owner == BO_IC_MISS) && bus_ready &&
                                  ic_fill_cached && is_mem1_pa(ic_fill_pa) && !ic_fill_cancel &&
                                  ic_scrub_done && !snp_ic_inv_any && !ic_victim_inval_pend &&
                                  !cache_inval_all && !ic_clear_all && (ic_fill_seen == 4'b1111) &&
                                  !(snp_issue_v    && (snp_issue_pa  == ic_fill_pa[24:5])) &&
                                  !(snp_chk_v      && (snp_chk_pa    == ic_fill_pa[24:5])) &&
                                  !(dma_snoop_en   && (dma_snoop_addr[24:5] == ic_fill_pa[24:5])) &&
                                  !(di_ic_inval_en && (di_ic_inval_addr     == ic_fill_pa[24:5]));

    always_comb begin
        // Data BRAM Write Port (fill only)
        ic_d_we0   = ic_burst_wr_now && (ic_fill_way == 1'b0);
        ic_d_we1   = ic_burst_wr_now && (ic_fill_way == 1'b1);
        ic_d_be    = 8'hFF;
        ic_d_waddr = {ic_fill_pa[13:5], ic_burst_idx};
        ic_d_wdata = {ic_burst_w1, ic_burst_w0};

        // Batch 11a: Speculative I$ read — decoupled from fe_blocked, ex_haz_any, ex_flush_fe,
        // id_static_redir, and if_ic_hit! Captured if_v gates consumption; !if_can_run protects held if_v.
        ic_d_re    = if_can_run && !ic_miss_active && !ic_tag_port_busy;
        ic_d_raddr = if0_pa[13:3];

        // Tag BRAM Port A (priority: wrap scrub > snoop inval > victim inval > fill commit > IF0 speculative read)
        if (!ic_scrub_done) begin
            ic_t_a_en    = 1'b1;
            ic_t_a_we0   = 1'b1;
            ic_t_a_we1   = 1'b1;
            ic_t_a_addr  = ic_scrub_cnt;
            ic_t_a_wdata = 18'd0;
        end else if (snp_ic_inv_any) begin
            ic_t_a_en    = 1'b1;
            ic_t_a_we0   = snp_ic_inv_w0;
            ic_t_a_we1   = snp_ic_inv_w1;
            ic_t_a_addr  = snp_ic_inv_pa[13:5];
            ic_t_a_wdata = 18'd0;
        end else if (ic_victim_inval_pend) begin
            ic_t_a_en    = 1'b1;
            ic_t_a_we0   = (ic_fill_way == 1'b0);
            ic_t_a_we1   = (ic_fill_way == 1'b1);
            ic_t_a_addr  = ic_fill_pa[13:5];
            ic_t_a_wdata = 18'd0;
        end else if (ic_fill_commit) begin
            ic_t_a_en    = 1'b1;
            ic_t_a_we0   = (ic_fill_way == 1'b0);
            ic_t_a_we1   = (ic_fill_way == 1'b1);
            ic_t_a_addr  = ic_fill_pa[13:5];
            ic_t_a_wdata = {ic_epoch, ic_fill_pa[24:14]};
        end else begin
            ic_t_a_en    = ic_d_re;
            ic_t_a_we0   = 1'b0;
            ic_t_a_we1   = 1'b0;
            ic_t_a_addr  = if0_pa[13:5];
            ic_t_a_wdata = 18'd0;
        end
    end

    // =========================================================================
    // 8. ID Stage: Instruction Decoder + LUTRAM GPR Read + Hazard Detection
    // =========================================================================
    wire [5:0]  id_opcd = id_insn[31:26];
    wire [4:0]  id_rD   = id_insn[25:21];
    wire [4:0]  id_rS   = id_insn[25:21];
    wire [4:0]  id_rA   = id_insn[20:16];
    wire [4:0]  id_rB   = id_insn[15:11];
    wire [9:0]  id_xo10 = id_insn[10:1];
    wire [8:0]  id_xo9  = id_insn[9:1];
    wire [4:0]  id_xo5  = id_insn[5:1];
    wire        id_rc   = id_insn[0];
    wire        id_oe   = id_insn[10];
    wire [9:0]  id_spr  = {id_insn[15:11], id_insn[20:16]};

    // Exclude GQR0..7 (912..919) so psq_l/psq_st in ID never read stale gqr[] size before EX updates GQR!
    wire id_is_fast_mtspr = (id_spr == 10'd1)  || (id_spr == 10'd8)  || (id_spr == 10'd9)  ||
                            (id_spr == 10'd26) || (id_spr == 10'd27) ||
                            (id_spr[9:2] == 8'd68);

    // B10-F1/F2: Non-draining 1-cycle FP Move/Compare + 4-stage FMA + Async FP64 FSM classification
    wire id_is_ps_fast_cmp = (id_opcd == 6'd4) && (
        id_xo10 == 10'd0 || id_xo10 == 10'd32 || id_xo10 == 10'd64 || id_xo10 == 10'd96
    );
    wire id_is_ps_fast_mv = (id_opcd == 6'd4) && (
        id_xo10 == 10'd40  || id_xo10 == 10'd72  || id_xo10 == 10'd136 || id_xo10 == 10'd264 ||
        id_xo10 == 10'd528 || id_xo10 == 10'd560 || id_xo10 == 10'd592 || id_xo10 == 10'd624
    );
    wire id_is_ps_pipe  = (id_opcd == 6'd4) && (
        id_xo5 == 5'd10 || id_xo5 == 5'd11 || id_xo5 == 5'd12 || id_xo5 == 5'd13 ||
        id_xo5 == 5'd14 || id_xo5 == 5'd15 || id_xo5 == 5'd20 || id_xo5 == 5'd21 ||
        id_xo5 == 5'd23 || id_xo5 == 5'd25 || id_xo5 == 5'd28 || id_xo5 == 5'd29 ||
        id_xo5 == 5'd30 || id_xo5 == 5'd31
    );
    wire id_is_ps_async = (id_opcd == 6'd4) && !id_rc && (
        id_xo5 == 5'd18 || id_xo5 == 5'd24 || id_xo5 == 5'd26
    );
    wire id_is_f32_pipe = (id_opcd == 6'd59) && (
        id_xo5 == 5'd20 || id_xo5 == 5'd21 || id_xo5 == 5'd25 ||
        id_xo5 == 5'd28 || id_xo5 == 5'd29 || id_xo5 == 5'd30 || id_xo5 == 5'd31
    );
    wire id_is_f32_async = (id_opcd == 6'd59) && !id_rc && (
        id_xo5 == 5'd18 || id_xo5 == 5'd24
    );
    wire id_is_f64_fast_cmp = (id_opcd == 6'd63) && (id_xo10 == 10'd0 || id_xo10 == 10'd32);
    wire id_is_f64_fast_mv  = (id_opcd == 6'd63) && (
        id_xo10 == 10'd40 || id_xo10 == 10'd72 || id_xo10 == 10'd136 || id_xo10 == 10'd264
    );
    wire id_is_f64_async = (id_opcd == 6'd63) && !id_rc && (
        id_xo10 == 10'd12 || id_xo10 == 10'd14 || id_xo10 == 10'd15 ||
        id_xo5 == 5'd18 || id_xo5 == 5'd20 || id_xo5 == 5'd21 || id_xo5 == 5'd23 ||
        id_xo5 == 5'd25 || id_xo5 == 5'd26 || id_xo5 == 5'd28 || id_xo5 == 5'd29 ||
        id_xo5 == 5'd30 || id_xo5 == 5'd31
    );

    insn_cls_t  dec_cls;
    logic [4:0] dec_dst;
    logic       dec_uses_ra, dec_ra_is_ra0, dec_uses_rb, dec_uses_rs;
    logic       dec_gpr_we, dec_upd_we;
    logic       dec_is_fp_insn, dec_is_fp_mem, dec_is_fp64, dec_is_psq;
    logic       dec_is_lwarx, dec_is_stwcx;
    logic       dec_sign_ext, dec_bswap;
    logic [2:0] dec_mem_sz;
    logic       dec_writes_cr_late, dec_writes_xer_late;
    logic       dec_reads_cr, dec_reads_xer;

    always_comb begin
        dec_cls             = CLS_NOP;
        dec_dst             = id_rD;
        dec_uses_ra         = 1'b0;
        dec_ra_is_ra0       = 1'b0;
        dec_uses_rb         = 1'b0;
        dec_uses_rs         = 1'b0;
        dec_gpr_we          = 1'b0;
        dec_upd_we          = 1'b0;
        dec_is_fp_insn      = 1'b0;
        dec_is_fp_mem       = 1'b0;
        dec_is_fp64         = 1'b0;
        dec_is_psq          = 1'b0;
        dec_is_lwarx        = 1'b0;
        dec_is_stwcx        = 1'b0;
        dec_sign_ext        = 1'b0;
        dec_bswap           = 1'b0;
        dec_mem_sz          = 3'd4;
        dec_writes_cr_late  = 1'b0;
        dec_writes_xer_late = 1'b0;
        dec_reads_cr        = 1'b0;
        dec_reads_xer       = 1'b0;

        case (id_opcd)
            6'd3: begin // twi
                if (id_insn == 32'h0FE0_0000) dec_cls = CLS_SERIAL;
                else                          dec_cls = CLS_NOP;
            end

            6'd4: begin // Paired-Singles & dcbz_l
                if (id_xo10 == 10'd1014) begin
                    dec_cls       = CLS_CACHE;
                    dec_uses_ra   = (id_rA != 5'd0);
                    dec_ra_is_ra0 = 1'b1;
                    dec_uses_rb   = 1'b1;
                end else if (id_insn[6:1] == 6'd6 || id_insn[6:1] == 6'd38) begin // psq_lx / psq_lux
                    dec_cls        = CLS_LOAD;
                    dec_is_fp_insn = 1'b1;
                    dec_is_fp_mem  = 1'b1;
                    dec_is_psq     = 1'b1;
                    dec_is_fp64    = !id_insn[10];
                    dec_uses_ra    = (id_rA != 5'd0);
                    dec_ra_is_ra0  = 1'b1;
                    dec_uses_rb    = 1'b1;
                    dec_upd_we     = (id_insn[6:1] == 6'd38) && (id_rA != 5'd0);
                    dec_mem_sz     = gqr_elem_size(gqr[id_insn[9:7]][18:16]);
                end else if (id_insn[6:1] == 6'd7 || id_insn[6:1] == 6'd39) begin // psq_stx / psq_stux
                    dec_cls        = CLS_STORE;
                    dec_is_fp_insn = 1'b1;
                    dec_is_fp_mem  = 1'b1;
                    dec_is_psq     = 1'b1;
                    dec_is_fp64    = !id_insn[10];
                    dec_uses_ra    = (id_rA != 5'd0);
                    dec_ra_is_ra0  = 1'b1;
                    dec_uses_rb    = 1'b1;
                    dec_upd_we     = (id_insn[6:1] == 6'd39) && (id_rA != 5'd0);
                    dec_mem_sz     = gqr_elem_size(gqr[id_insn[9:7]][2:0]);
                end else if (id_is_ps_fast_cmp) begin
                    dec_cls            = CLS_FPU_FAST_CMP;
                    dec_is_fp_insn     = 1'b1;
                end else if (id_is_ps_fast_mv) begin
                    dec_cls            = CLS_FPU_FAST_MV;
                    dec_is_fp_insn     = 1'b1;
                end else if (id_is_ps_pipe) begin
                    dec_cls            = CLS_FPU_PIPE;
                    dec_is_fp_insn     = 1'b1;
                    dec_writes_cr_late = id_rc;
                end else if (id_is_ps_async) begin
                    dec_cls            = CLS_FPU_ASYNC;
                    dec_is_fp_insn     = 1'b1;
                end else begin
                    dec_cls            = CLS_FPU_SLOW;
                    dec_is_fp_insn     = 1'b1;
                    dec_writes_cr_late = id_rc;
                end
            end

            6'd7: begin // mulli
                dec_cls     = CLS_MUL;
                dec_uses_ra = 1'b1;
                dec_gpr_we  = 1'b1;
                dec_dst     = id_rD;
            end

            6'd8: begin // subfic
                dec_cls     = CLS_ALU;
                dec_uses_ra = 1'b1;
                dec_gpr_we  = 1'b1;
                dec_dst     = id_rD;
            end

            6'd10, 6'd11: begin // cmpli, cmpi
                dec_cls       = CLS_ALU;
                dec_uses_ra   = 1'b1;
                dec_reads_xer = 1'b1;
            end

            6'd12, 6'd13: begin // addic, addic.
                dec_cls       = CLS_ALU;
                dec_uses_ra   = 1'b1;
                dec_gpr_we    = 1'b1;
                dec_dst       = id_rD;
                dec_reads_xer = (id_opcd == 6'd13);
            end

            6'd14, 6'd15: begin // addi, addis
                dec_cls       = CLS_ALU;
                dec_uses_ra   = (id_rA != 5'd0);
                dec_ra_is_ra0 = 1'b1;
                dec_gpr_we    = 1'b1;
                dec_dst       = id_rD;
            end

            6'd16: begin // bc
                dec_cls      = CLS_BR;
                dec_reads_cr = !id_rD[4];
            end

            6'd17: begin // sc
                dec_cls = CLS_SERIAL;
            end

            6'd18: begin // b / bl
                dec_cls = CLS_BR;
            end

            6'd19: begin
                case (id_xo10)
                    10'd16, 10'd528: begin // bclr, bcctr
                        dec_cls      = CLS_BR;
                        dec_reads_cr = !id_rD[4];
                    end
                    10'd50, 10'd150: begin // rfi, isync
                        dec_cls = CLS_SERIAL;
                    end
                    10'd0, 10'd33, 10'd129, 10'd193, 10'd225, 10'd257, 10'd289, 10'd417, 10'd449: begin
                        dec_cls      = CLS_ALU;
                        dec_reads_cr = 1'b1;
                    end
                    default: dec_cls = CLS_NOP;
                endcase
            end

            6'd20: begin // rlwimi
                dec_cls       = CLS_ALU;
                dec_uses_rs   = 1'b1;
                dec_uses_ra   = 1'b1;
                dec_gpr_we    = 1'b1;
                dec_dst       = id_rA;
                dec_reads_xer = id_rc;
            end

            6'd21: begin // rlwinm
                dec_cls       = CLS_ALU;
                dec_uses_rs   = 1'b1;
                dec_gpr_we    = 1'b1;
                dec_dst       = id_rA;
                dec_reads_xer = id_rc;
            end

            6'd23: begin // rlwnm
                dec_cls       = CLS_ALU;
                dec_uses_rs   = 1'b1;
                dec_uses_rb   = 1'b1;
                dec_gpr_we    = 1'b1;
                dec_dst       = id_rA;
                dec_reads_xer = id_rc;
            end

            6'd24, 6'd25, 6'd26, 6'd27, 6'd28, 6'd29: begin // ori, oris, xori, xoris, andi., andis.
                dec_cls       = CLS_ALU;
                dec_uses_rs   = 1'b1;
                dec_gpr_we    = 1'b1;
                dec_dst       = id_rA;
                dec_reads_xer = (id_opcd == 6'd28 || id_opcd == 6'd29);
            end

            6'd31: begin
                case (id_xo10)
                    10'd0, 10'd32: begin // cmp, cmpl
                        dec_cls       = CLS_ALU;
                        dec_uses_ra   = 1'b1;
                        dec_uses_rb   = 1'b1;
                        dec_reads_xer = 1'b1;
                    end
                    10'd19: begin // mfcr
                        dec_cls      = CLS_ALU;
                        dec_gpr_we   = 1'b1;
                        dec_dst      = id_rD;
                        dec_reads_cr = 1'b1;
                    end
                    10'd83, 10'd595: begin // mfmsr, mfsr
                        dec_cls    = CLS_ALU;
                        dec_gpr_we = 1'b1;
                        dec_dst    = id_rD;
                    end
                    10'd144: begin // mtcrf
                        dec_cls      = CLS_ALU;
                        dec_uses_rs  = 1'b1;
                        dec_reads_cr = 1'b1;
                    end
                    10'd146: begin // mtmsr
                        dec_cls     = CLS_SERIAL;
                        dec_uses_rs = 1'b1;
                    end
                    10'd210: begin // mtsr
                        dec_cls     = CLS_ALU;
                        dec_uses_rs = 1'b1;
                    end
                    10'd26, 10'd824, 10'd922, 10'd954: begin // cntlzw, srawi, extsh, extsb
                        dec_cls       = CLS_ALU;
                        dec_uses_rs   = 1'b1;
                        dec_gpr_we    = 1'b1;
                        dec_dst       = id_rA;
                        dec_reads_xer = id_rc;
                    end
                    10'd24, 10'd28, 10'd60, 10'd124, 10'd284, 10'd316, 10'd412,
                    10'd444, 10'd476, 10'd536, 10'd792: begin // slw, and, andc, nor, eqv, xor, orc, or, nand, srw, sraw
                        dec_cls       = CLS_ALU;
                        dec_uses_rs   = 1'b1;
                        dec_uses_rb   = 1'b1;
                        dec_gpr_we    = 1'b1;
                        dec_dst       = id_rA;
                        dec_reads_xer = id_rc;
                    end
                    10'd512: begin // mcrxr
                        dec_cls       = CLS_ALU;
                        dec_reads_xer = 1'b1;
                    end
                    10'd339, 10'd371: begin // mfspr, mftb
                        dec_cls       = (id_spr == 10'd921) ? CLS_SERIAL : CLS_ALU; // WPAR reads live wgp_not_empty
                        dec_gpr_we    = 1'b1;
                        dec_dst       = id_rD;
                        dec_reads_xer = (id_spr == 10'd1);
                    end
                    10'd467: begin // mtspr
                        dec_cls     = id_is_fast_mtspr ? CLS_ALU : CLS_SERIAL;
                        dec_uses_rs = 1'b1;
                    end
                    10'd54, 10'd86, 10'd470, 10'd982, 10'd1014: begin // dcbst, dcbf, dcbi, icbi, dcbz
                        dec_cls       = CLS_CACHE;
                        dec_uses_ra   = (id_rA != 5'd0);
                        dec_ra_is_ra0 = 1'b1;
                        dec_uses_rb   = 1'b1;
                    end
                    10'd598, 10'd854: begin // sync, eieio
                        dec_cls = CLS_SERIAL;
                    end
                    10'd4, 10'd306, 10'd246, 10'd278: begin // tw, tlbie, dcbtst, dcbt
                        dec_cls = CLS_NOP;
                    end
                    10'd20: begin // lwarx
                        dec_cls       = CLS_LOAD;
                        dec_is_lwarx  = 1'b1;
                        dec_uses_ra   = (id_rA != 5'd0);
                        dec_ra_is_ra0 = 1'b1;
                        dec_uses_rb   = 1'b1;
                        dec_gpr_we    = 1'b1;
                        dec_dst       = id_rD;
                        dec_mem_sz    = 3'd4;
                    end
                    10'd150: begin // stwcx.
                        dec_cls       = CLS_STORE;
                        dec_is_stwcx  = 1'b1;
                        dec_uses_ra   = (id_rA != 5'd0);
                        dec_ra_is_ra0 = 1'b1;
                        dec_uses_rb   = 1'b1;
                        dec_uses_rs   = 1'b1;
                        dec_reads_xer = 1'b1;
                        dec_mem_sz    = 3'd4;
                    end
                    10'd533, 10'd661, 10'd597, 10'd725: begin // lswx, stswx, lswi, stswi
                        dec_cls       = CLS_MULTI;
                        dec_uses_ra   = (id_rA != 5'd0);
                        dec_ra_is_ra0 = 1'b1;
                        dec_uses_rb   = (id_xo10 == 10'd533 || id_xo10 == 10'd661);
                        dec_reads_xer = (id_xo10 == 10'd533 || id_xo10 == 10'd661);
                    end
                    10'd535, 10'd567, 10'd599, 10'd631: begin // lfsx, lfsux, lfdx, lfdux
                        dec_cls        = CLS_LOAD;
                        dec_is_fp_insn = 1'b1;
                        dec_is_fp_mem  = 1'b1;
                        dec_is_fp64    = (id_xo10 == 10'd599 || id_xo10 == 10'd631);
                        dec_uses_ra    = (id_rA != 5'd0);
                        dec_ra_is_ra0  = 1'b1;
                        dec_uses_rb    = 1'b1;
                        dec_upd_we     = (id_xo10 == 10'd567 || id_xo10 == 10'd631) && (id_rA != 5'd0);
                        dec_mem_sz     = 3'd4;
                    end
                    10'd663, 10'd695, 10'd727, 10'd759, 10'd983: begin // stfsx..stfiwx
                        dec_cls        = CLS_STORE;
                        dec_is_fp_insn = 1'b1;
                        dec_is_fp_mem  = 1'b1;
                        dec_is_fp64    = (id_xo10 == 10'd727 || id_xo10 == 10'd759);
                        dec_uses_ra    = (id_rA != 5'd0);
                        dec_ra_is_ra0  = 1'b1;
                        dec_uses_rb    = 1'b1;
                        dec_upd_we     = (id_xo10 == 10'd695 || id_xo10 == 10'd759) && (id_rA != 5'd0);
                        dec_mem_sz     = 3'd4;
                    end
                    10'd23, 10'd55, 10'd87, 10'd119, 10'd279, 10'd311, 10'd343, 10'd375,
                    10'd534, 10'd790: begin // Indexed int loads
                        dec_cls       = CLS_LOAD;
                        dec_uses_ra   = (id_rA != 5'd0);
                        dec_ra_is_ra0 = 1'b1;
                        dec_uses_rb   = 1'b1;
                        dec_gpr_we    = 1'b1;
                        dec_dst       = id_rD;
                        dec_upd_we    = (id_xo10 == 10'd55 || id_xo10 == 10'd119 ||
                                         id_xo10 == 10'd311 || id_xo10 == 10'd375) && (id_rA != 5'd0);
                        dec_sign_ext  = (id_xo10 == 10'd343 || id_xo10 == 10'd375);
                        dec_bswap     = (id_xo10 == 10'd534 || id_xo10 == 10'd790);
                        dec_mem_sz    = (id_xo10 == 10'd87  || id_xo10 == 10'd119) ? 3'd1 :
                                        (id_xo10 == 10'd279 || id_xo10 == 10'd311 ||
                                         id_xo10 == 10'd343 || id_xo10 == 10'd375 || id_xo10 == 10'd790) ? 3'd2 : 3'd4;
                    end
                    10'd151, 10'd183, 10'd215, 10'd247, 10'd407, 10'd439, 10'd662, 10'd918: begin // Indexed int stores
                        dec_cls       = CLS_STORE;
                        dec_uses_ra   = (id_rA != 5'd0);
                        dec_ra_is_ra0 = 1'b1;
                        dec_uses_rb   = 1'b1;
                        dec_uses_rs   = 1'b1;
                        dec_upd_we    = (id_xo10 == 10'd183 || id_xo10 == 10'd247 || id_xo10 == 10'd439) && (id_rA != 5'd0);
                        dec_bswap     = (id_xo10 == 10'd662 || id_xo10 == 10'd918);
                        dec_mem_sz    = (id_xo10 == 10'd215 || id_xo10 == 10'd247) ? 3'd1 :
                                        (id_xo10 == 10'd407 || id_xo10 == 10'd439 || id_xo10 == 10'd918) ? 3'd2 : 3'd4;
                    end
                    default: begin
                        case (id_xo9)
                            9'd11, 9'd75, 9'd235: begin // mulhwu, mulhw, mullw
                                dec_cls             = CLS_MUL;
                                dec_uses_ra         = 1'b1;
                                dec_uses_rb         = 1'b1;
                                dec_gpr_we          = 1'b1;
                                dec_dst             = id_rD;
                                dec_writes_cr_late  = id_rc;
                                dec_writes_xer_late = (id_xo9 == 9'd235) && id_oe;
                                dec_reads_xer       = id_rc;
                            end
                            9'd459, 9'd491: begin // divwu, divw
                                dec_cls             = CLS_DIV;
                                dec_uses_ra         = 1'b1;
                                dec_uses_rb         = 1'b1;
                                dec_gpr_we          = 1'b1;
                                dec_dst             = id_rD;
                                dec_writes_cr_late  = id_rc;
                                dec_writes_xer_late = id_oe;
                                dec_reads_xer       = id_rc;
                            end
                            9'd8, 9'd10, 9'd40, 9'd266: begin // subfc, addc, subf, add
                                dec_cls       = CLS_ALU;
                                dec_uses_ra   = 1'b1;
                                dec_uses_rb   = 1'b1;
                                dec_gpr_we    = 1'b1;
                                dec_dst       = id_rD;
                                dec_reads_xer = id_rc;
                            end
                            9'd136, 9'd138: begin // subfe, adde
                                dec_cls       = CLS_ALU;
                                dec_uses_ra   = 1'b1;
                                dec_uses_rb   = 1'b1;
                                dec_gpr_we    = 1'b1;
                                dec_dst       = id_rD;
                                dec_reads_xer = 1'b1;
                            end
                            9'd104: begin // neg
                                dec_cls       = CLS_ALU;
                                dec_uses_ra   = 1'b1;
                                dec_gpr_we    = 1'b1;
                                dec_dst       = id_rD;
                                dec_reads_xer = id_rc;
                            end
                            9'd200, 9'd202, 9'd232, 9'd234: begin // subfze, addze, subfme, addme
                                dec_cls       = CLS_ALU;
                                dec_uses_ra   = 1'b1;
                                dec_gpr_we    = 1'b1;
                                dec_dst       = id_rD;
                                dec_reads_xer = 1'b1;
                            end
                            default: dec_cls = CLS_NOP;
                        endcase
                    end
                endcase
            end

            6'd32, 6'd33, 6'd34, 6'd35, 6'd40, 6'd41, 6'd42, 6'd43: begin // D-Form int loads
                dec_cls       = CLS_LOAD;
                dec_uses_ra   = (id_rA != 5'd0);
                dec_ra_is_ra0 = 1'b1;
                dec_gpr_we    = 1'b1;
                dec_dst       = id_rD;
                dec_upd_we    = id_opcd[0] && (id_rA != 5'd0);
                dec_sign_ext  = (id_opcd == 6'd42 || id_opcd == 6'd43);
                dec_mem_sz    = (id_opcd == 6'd34 || id_opcd == 6'd35) ? 3'd1 :
                                (id_opcd >= 6'd40)                     ? 3'd2 : 3'd4;
            end

            6'd36, 6'd37, 6'd38, 6'd39, 6'd44, 6'd45: begin // D-Form int stores
                dec_cls       = CLS_STORE;
                dec_uses_ra   = (id_rA != 5'd0);
                dec_ra_is_ra0 = 1'b1;
                dec_uses_rs   = 1'b1;
                dec_upd_we    = id_opcd[0] && (id_rA != 5'd0);
                dec_mem_sz    = (id_opcd == 6'd38 || id_opcd == 6'd39) ? 3'd1 :
                                (id_opcd == 6'd44 || id_opcd == 6'd45) ? 3'd2 : 3'd4;
            end

            6'd46, 6'd47: begin // lmw, stmw
                dec_cls       = CLS_MULTI;
                dec_uses_ra   = (id_rA != 5'd0);
                dec_ra_is_ra0 = 1'b1;
            end

            6'd48, 6'd49, 6'd50, 6'd51: begin // lfs, lfsu, lfd, lfdu
                dec_cls        = CLS_LOAD;
                dec_is_fp_insn = 1'b1;
                dec_is_fp_mem  = 1'b1;
                dec_is_fp64    = (id_opcd == 6'd50 || id_opcd == 6'd51);
                dec_uses_ra    = (id_rA != 5'd0);
                dec_ra_is_ra0  = 1'b1;
                dec_upd_we     = id_opcd[0] && (id_rA != 5'd0);
                dec_mem_sz     = 3'd4;
            end

            6'd52, 6'd53, 6'd54, 6'd55: begin // stfs, stfsu, stfd, stfdu
                dec_cls        = CLS_STORE;
                dec_is_fp_insn = 1'b1;
                dec_is_fp_mem  = 1'b1;
                dec_is_fp64    = (id_opcd == 6'd54 || id_opcd == 6'd55);
                dec_uses_ra    = (id_rA != 5'd0);
                dec_ra_is_ra0  = 1'b1;
                dec_upd_we     = id_opcd[0] && (id_rA != 5'd0);
                dec_mem_sz     = 3'd4;
            end

            6'd56, 6'd57: begin // psq_l, psq_lu
                dec_cls        = CLS_LOAD;
                dec_is_fp_insn = 1'b1;
                dec_is_fp_mem  = 1'b1;
                dec_is_psq     = 1'b1;
                dec_is_fp64    = !id_insn[15];
                dec_uses_ra    = (id_rA != 5'd0);
                dec_ra_is_ra0  = 1'b1;
                dec_upd_we     = id_opcd[0] && (id_rA != 5'd0);
                dec_mem_sz     = gqr_elem_size(gqr[id_insn[14:12]][18:16]);
            end

            6'd60, 6'd61: begin // psq_st, psq_stu
                dec_cls        = CLS_STORE;
                dec_is_fp_insn = 1'b1;
                dec_is_fp_mem  = 1'b1;
                dec_is_psq     = 1'b1;
                dec_is_fp64    = !id_insn[15];
                dec_uses_ra    = (id_rA != 5'd0);
                dec_ra_is_ra0  = 1'b1;
                dec_upd_we     = id_opcd[0] && (id_rA != 5'd0);
                dec_mem_sz     = gqr_elem_size(gqr[id_insn[14:12]][2:0]);
            end

            6'd59: begin // FP32
                dec_cls            = id_is_f32_pipe  ? CLS_FPU_PIPE  :
                                     id_is_f32_async ? CLS_FPU_ASYNC : CLS_FPU_SLOW;
                dec_is_fp_insn     = 1'b1;
                dec_writes_cr_late = id_rc;
            end

            6'd63: begin // FP64 / Misc FPU
                if (id_is_f64_fast_cmp) begin
                    dec_cls            = CLS_FPU_FAST_CMP;
                    dec_is_fp_insn     = 1'b1;
                end else if (id_is_f64_fast_mv) begin
                    dec_cls            = CLS_FPU_FAST_MV;
                    dec_is_fp_insn     = 1'b1;
                end else if (id_is_f64_async) begin
                    dec_cls            = CLS_FPU_ASYNC;
                    dec_is_fp_insn     = 1'b1;
                end else begin
                    dec_cls            = CLS_FPU_SLOW;
                    dec_is_fp_insn     = 1'b1;
                    dec_writes_cr_late = id_rc || (id_xo10 == 10'd64);
                end
            end

            default: dec_cls = CLS_NOP;
        endcase
    end

    // LUTRAM GPR Reads + WB->ID Bypass
    wire [31:0] id_gpr_ra_raw = gpr[id_rA];
    wire [31:0] id_gpr_rb_raw = gpr[id_rB];
    wire [31:0] id_gpr_rs_raw = gpr[id_rS];

    wire [31:0] id_val_ra = (wb_gpr_we && (wb_gpr_dst == id_rA)) ? wb_gpr_val : id_gpr_ra_raw;
    wire [31:0] id_val_rb = (wb_gpr_we && (wb_gpr_dst == id_rB)) ? wb_gpr_val : id_gpr_rb_raw;
    wire [31:0] id_val_rs = (wb_gpr_we && (wb_gpr_dst == id_rS)) ? wb_gpr_val : id_gpr_rs_raw;

    // ID Hazard Detection:
    //   1) 1-cycle Load-Use / Mul-Use / Div-Use stall when EX produces a GPR late (at end of MEM!)
    //   2) Late CR / XER stall when EX or MEM has an in-flight mul./div./fpu updating CR/XER
    //   3) Multi-word (lmw/stmw/lsw*/stsw*) waits for EX & MEM to drain so GPRs are up to date
    wire ex_res_late_gpr = ex_v && ex_gpr_we &&
                           (ex_cls == CLS_LOAD || ex_cls == CLS_MUL || ex_cls == CLS_DIV);
    wire id_haz_late_gpr = ex_res_late_gpr && (
        (dec_uses_ra && (id_rA == ex_dst)) ||
        (dec_uses_rb && (id_rB == ex_dst)) ||
        (dec_uses_rs && (id_rS == ex_dst))
    );
    wire mem_writes_cr_late  = (mem_v && (
        (mem_cls == CLS_MUL && mem_mul_rc) || (mem_cls == CLS_DIV && div_rc) || (mem_cls == CLS_FPU_SLOW)
    )) || fpu_cr_pending || (fpu_resp_valid && fpu_resp_cr_we && !fpu_resp_ex_cr_done);
    wire mem_writes_xer_late = mem_v && (
        (mem_cls == CLS_MUL && mem_mul_oe) || (mem_cls == CLS_DIV && div_oe)
    );
    wire id_haz_cr_xer = (dec_reads_cr  && ((ex_v && ex_writes_cr_late)  || mem_writes_cr_late)) ||
                         (dec_reads_xer && ((ex_v && ex_writes_xer_late) || mem_writes_xer_late));
    wire id_haz_multi  = (dec_cls == CLS_MULTI || dec_cls == CLS_SERIAL) && (ex_v || mem_v || wb_v);
    wire id_haz_ex_ser = ex_v && (ex_cls == CLS_MULTI || ex_cls == CLS_SERIAL ||
                                  (ex_cls == CLS_CACHE && ex_insn[10:1] == 10'd982));

    // Batch 11a: Decouple id_stall from ex_flush_fe (ex_flush_fe already takes priority in IF & ID->EX!)
    assign id_stall = id_v && (id_haz_late_gpr || id_haz_cr_xer || id_haz_multi || id_haz_ex_ser);

    // =========================================================================
    // 9. EX Stage: Forwarding + Shared ALU + Shared Shifter + Branch + Shared DBAT
    // =========================================================================
    // Precomputed MEM->EX forwarding selects (latched in ID, gated by mem_v) + flat WB compare
    wire ex_fwd_ra_m1 = mem_v && ex_fwd_ra_alu;
    wire ex_fwd_ra_m2 = mem_v && ex_fwd_ra_ea;
    wire ex_fwd_rb_m1 = mem_v && ex_fwd_rb_alu;
    wire ex_fwd_rb_m2 = mem_v && ex_fwd_rb_ea;
    wire ex_fwd_rs_m1 = mem_v && ex_fwd_rs_alu;
    wire ex_fwd_rs_m2 = mem_v && ex_fwd_rs_ea;

    // WB -> EX forwarding & capture signals when EX is stalled
    wire wb_fwd_ra = wb_gpr_we && (wb_gpr_dst == ex_ra);
    wire wb_fwd_rb = wb_gpr_we && (wb_gpr_dst == ex_rb);
    wire wb_fwd_rs = wb_gpr_we && (wb_gpr_dst == ex_rs);

    // Flat Forwarding Muxes: Priority MEM(ALU) > MEM(EA) > WB > ID-latched
    wire [31:0] fwd_ra = ex_fwd_ra_m1 ? mem_alu_res :
                         ex_fwd_ra_m2 ? mem_ea      :
                         wb_fwd_ra    ? wb_gpr_val  : ex_ra_r;
    wire [31:0] fwd_rb = ex_fwd_rb_m1 ? mem_alu_res :
                         ex_fwd_rb_m2 ? mem_ea      :
                         wb_fwd_rb    ? wb_gpr_val  : ex_rb_r;
    wire [31:0] fwd_rs = ex_fwd_rs_m1 ? mem_alu_res :
                         ex_fwd_rs_m2 ? mem_ea      :
                         wb_fwd_rs    ? wb_gpr_val  : ex_rs_r;

    wire [31:0] ex_val_ra0 = ex_ra_is_zero ? 32'd0 : fwd_ra;
    wire [31:0] ex_val_ra  = fwd_ra;
    wire [31:0] ex_val_rb  = fwd_rb;
    wire [31:0] ex_val_rs  = fwd_rs;

    // EX instruction subfields
    wire [5:0]  ex_opcd  = ex_insn[31:26];
    wire [4:0]  ex_rD    = ex_insn[25:21];
    wire [4:0]  ex_rC    = ex_insn[10:6];
    wire [4:0]  ex_sh_f  = ex_insn[15:11];
    wire [4:0]  ex_mb_f  = ex_insn[10:6];
    wire [4:0]  ex_me_f  = ex_insn[5:1];
    wire        ex_rc_f  = ex_insn[0];
    wire        ex_oe_f  = ex_insn[10];
    wire [8:0]  ex_xo9   = ex_insn[9:1];
    wire [9:0]  ex_xo10  = ex_insn[10:1];
    wire [15:0] ex_imm16 = ex_insn[15:0];
    wire [31:0] ex_simm  = {{16{ex_insn[15]}}, ex_insn[15:0]};
    wire [31:0] ex_uimm  = {16'd0, ex_insn[15:0]};
    wire [2:0]  ex_crfD  = ex_insn[25:23];
    wire [2:0]  ex_crfS  = ex_insn[20:18];
    wire [9:0]  ex_spr_n = {ex_insn[15:11], ex_insn[20:16]};

    // FPR read index for FP stores
    assign fpr_rd_idx = ex_rs;

    // FP Trap check (MSR[13] == 0 on any FP instruction -> 0x0800!)
    wire ex_fp_trap = ex_v && ex_is_fp_insn && !msr[13];

    // EX Stall Conditions (B10-F1/F2: Direct EX FPU Launch, 1-Cyc Fast Move/Cmp, Async FP64, p4/load Bypasses!):
    //   1) 4-stage Pipelined FMA: direct p4->S0 & lfs/psq_l->S0 bypass; stalls only on p1..p3/async RAW, WAW, or lfd RAW
    //   2) 1-Cycle Fast FP Move/Sign/Merge: checks ONLY per-register RAW/WAW & write-port free (0 pipe drain!)
    //   3) 1-Cycle Fast FP Compare: checks ONLY per-register RAW with p4 & fpr_wr_en bypass (0 pipe drain!)
    //   4) Async Non-Blocking FP64 FSM: issues behind fpu_pending_mask[r_frd] (stalls only on RAW/WAW or fst!=IDLE)
    //   5) FP Store: direct p4->store & fpr_wr_en->store bypass!
    //   6) FP Load: WAW check against pending FPU dests
    //   7) Serializing/Blocking (FPSCR ops, rc=1 slow ops, FP traps, CLS_SERIAL): full drain
    wire [4:0] ex_xo5 = ex_insn[5:1];
    wire ex_ps_is_merge = (ex_opcd == 6'd4) && (
        ex_xo10 == 10'd528 || ex_xo10 == 10'd560 || ex_xo10 == 10'd592 || ex_xo10 == 10'd624
    );
    wire ex_fpu_pipe_uses_a = (ex_opcd == 6'd4 || ex_opcd == 6'd59);
    wire ex_fpu_pipe_uses_b = (ex_opcd == 6'd4 || ex_opcd == 6'd59) &&
                              !(ex_xo5 == 5'd12 || ex_xo5 == 5'd13 || ex_xo5 == 5'd25);
    wire ex_fpu_pipe_uses_c = (ex_opcd == 6'd4 || ex_opcd == 6'd59) &&
                              !(ex_xo5 == 5'd20 || ex_xo5 == 5'd21);
    wire mem_is_fp_load = mem_v && (mem_cls == CLS_LOAD) && mem_is_fp;

    // Op 59 (fadds/fsubs/fmuls/fmadds/etc.) routes to Async FP64 FSM (or blocking SLOW if rc=1)
    // whenever any active ps0 source FPR holds a non-FP32 double.
    // Batch 11a: fpu_ps0_exact_f32 is now a PURE 32b FF (with retiring p5 folded in!), cutting 8 LUT lvls off Path #4!
    wire fpr_wr_subnorm_f32 = fpr_wr_en && (fpr_wr_mode != 2'd1) && !fpu_wr_f32_exact;
    wire fpr_wr_is_lfd      = fpr_wr_en && (fpr_wr_mode == 2'd1);
    wire fpr_wr_exact_byp   = fpr_wr_en && (fpr_wr_mode != 2'd1);

    wire ex_f32_src_a_exact = fpu_ps0_exact_f32[ex_ra] || (fpr_wr_exact_byp && (fpr_wr_idx == ex_ra));
    wire ex_f32_src_b_exact = fpu_ps0_exact_f32[ex_rb] || (fpr_wr_exact_byp && (fpr_wr_idx == ex_rb));
    wire ex_f32_src_c_exact = fpu_ps0_exact_f32[ex_rC] || (fpr_wr_exact_byp && (fpr_wr_idx == ex_rC));
    wire ex_f32_needs_fp64  = (ex_cls == CLS_FPU_PIPE) && (ex_opcd == 6'd59) && (
        (ex_fpu_pipe_uses_a && !ex_f32_src_a_exact) ||
        (ex_fpu_pipe_uses_b && !ex_f32_src_b_exact) ||
        (ex_fpu_pipe_uses_c && !ex_f32_src_c_exact)
    );
    // Stall op59 for 1 cycle if lfd or exp0 lfs/psq_l targets an active source (commits exact_f32_r cleanly!)
    wire ex_op59_wr_haz = (ex_cls == CLS_FPU_PIPE) && (ex_opcd == 6'd59) && !ex_fp_trap &&
                          (fpr_wr_is_lfd || fpr_wr_subnorm_f32) && (
        (ex_fpu_pipe_uses_a && (fpr_wr_idx == ex_ra)) ||
        (ex_fpu_pipe_uses_b && (fpr_wr_idx == ex_rb)) ||
        (ex_fpu_pipe_uses_c && (fpr_wr_idx == ex_rC))
    );
    wire ex_is_fpu_pipe_eff  = (ex_cls == CLS_FPU_PIPE)  && !ex_f32_needs_fp64;
    wire ex_is_fpu_async_eff = (ex_cls == CLS_FPU_ASYNC) || (ex_f32_needs_fp64 && !ex_rc_f);
    wire ex_is_fpu_slow_eff  = (ex_cls == CLS_FPU_SLOW)  || (ex_f32_needs_fp64 &&  ex_rc_f);
    wire ex_is_fpu_fast_mv   = (ex_cls == CLS_FPU_FAST_MV);
    wire ex_is_fpu_fast_cmp  = (ex_cls == CLS_FPU_FAST_CMP);
    wire fpu_busy_eff        = fpu_pipe_busy;

    // Source operand masks for Async FP64 FSM ops (op=63/59/4)
    wire ex_fpu_async_is_unary_b = ((ex_opcd == 6'd63) && (ex_xo10 == 10'd12 || ex_xo10 == 10'd14 || ex_xo10 == 10'd15 || ex_xo5 == 5'd26)) ||
                                   ((ex_opcd == 6'd59) && (ex_xo5 == 5'd24)) ||
                                   ((ex_opcd == 6'd4)  && (ex_xo5 == 5'd24 || ex_xo5 == 5'd26));
    wire ex_fpu_async_uses_a = !ex_fpu_async_is_unary_b;
    wire ex_fpu_async_uses_b = ex_fpu_async_is_unary_b || (ex_xo5 != 5'd25);
    wire ex_fpu_async_uses_c = !ex_fpu_async_is_unary_b && (ex_xo5 != 5'd18) && (ex_xo5 != 5'd20) && (ex_xo5 != 5'd21);

    wire ex_fpu_pipe_haz = ex_is_fpu_pipe_eff && !ex_fp_trap && (
        !fpu_can_accept_pipe ||
        (ex_fpu_pipe_uses_a && (fpu_byp_pending_mask[ex_ra] || (mem_is_fp_load && mem_dst == ex_ra) || (fpr_wr_is_lfd && fpr_wr_idx == ex_ra))) ||
        (ex_fpu_pipe_uses_b && (fpu_byp_pending_mask[ex_rb] || (mem_is_fp_load && mem_dst == ex_rb) || (fpr_wr_is_lfd && fpr_wr_idx == ex_rb))) ||
        (ex_fpu_pipe_uses_c && (fpu_byp_pending_mask[ex_rC] || (mem_is_fp_load && mem_dst == ex_rC) || (fpr_wr_is_lfd && fpr_wr_idx == ex_rC))) ||
        fpu_byp_pending_mask[ex_rD] || (mem_is_fp_load && mem_dst == ex_rD) ||
        (ex_rc_f && fpu_busy_eff)
    );
    wire ex_fpu_fast_mv_haz = ex_is_fpu_fast_mv && !ex_fp_trap && (
        !fpu_can_accept_fast_mv ||
        (ex_ps_is_merge && (fpu_pending_mask[ex_ra] || (mem_is_fp_load && mem_dst == ex_ra))) ||
        fpu_pending_mask[ex_rb] || (mem_is_fp_load && mem_dst == ex_rb) ||
        fpu_pending_mask[ex_rD] || (mem_is_fp_load && mem_dst == ex_rD) ||
        (ex_rc_f && fpu_busy_eff)
    );
    wire ex_fpu_fast_cmp_haz = ex_is_fpu_fast_cmp && !ex_fp_trap && (
        fpu_byp_pending_mask[ex_ra] || (mem_is_fp_load && mem_dst == ex_ra) || (fpr_wr_subnorm_f32 && fpr_wr_idx == ex_ra) ||
        fpu_byp_pending_mask[ex_rb] || (mem_is_fp_load && mem_dst == ex_rb) || (fpr_wr_subnorm_f32 && fpr_wr_idx == ex_rb)
    );
    wire ex_fpu_async_haz = ex_is_fpu_async_eff && !ex_fp_trap && (
        !fpu_can_accept_async ||
        (ex_fpu_async_uses_a && (fpu_byp_pending_mask[ex_ra] || (mem_is_fp_load && mem_dst == ex_ra) || (fpr_wr_subnorm_f32 && fpr_wr_idx == ex_ra))) ||
        (ex_fpu_async_uses_b && (fpu_byp_pending_mask[ex_rb] || (mem_is_fp_load && mem_dst == ex_rb) || (fpr_wr_subnorm_f32 && fpr_wr_idx == ex_rb))) ||
        (ex_fpu_async_uses_c && (fpu_byp_pending_mask[ex_rC] || (mem_is_fp_load && mem_dst == ex_rC) || (fpr_wr_subnorm_f32 && fpr_wr_idx == ex_rC))) ||
        fpu_pipe_pending_mask[ex_rD] || (mem_is_fp_load && mem_dst == ex_rD)
    );
    wire ex_st_needs_f32 = (!ex_is_fp64 || ex_is_psq) && !(ex_opcd == 6'd31 && ex_xo10 == 10'd983);
    wire ex_fp_st_haz = (ex_cls == CLS_STORE) && ex_is_fp_mem && !ex_fp_trap && (
        fpu_byp_pending_mask[ex_rs] || (mem_is_fp_load && mem_dst == ex_rs) ||
        (fpr_wr_en && (fpr_wr_idx == ex_rs) && ((fpr_wr_is_lfd && ex_st_needs_f32) || fpr_wr_subnorm_f32))
    );
    wire ex_fp_ld_haz = (ex_cls == CLS_LOAD) && ex_is_fp_mem && !ex_fp_trap && (
        fpu_pipe_pending_mask[ex_rD] || (fpr_wr_en && fpr_wr_idx == ex_rD)
    );
    wire ex_fpu_drain_haz = (ex_fp_trap || ex_is_fpu_slow_eff || ex_cls == CLS_SERIAL) &&
                            (fpu_busy_eff || mem_v || fpr_wr_en);
    wire ex_stwcx_haz = ex_is_stwcx && mem_v;
    wire ex_dc_port_haz = (ex_cls == CLS_LOAD || ex_cls == CLS_STORE || ex_cls == CLS_CACHE) &&
                          (!dc_scrub_done || snp_dc_inv_any || mm_tag_inval_any);

    wire ex_haz_any = ex_fpu_pipe_haz || ex_op59_wr_haz || ex_fpu_fast_mv_haz || ex_fpu_fast_cmp_haz ||
                      ex_fpu_async_haz || ex_fp_st_haz || ex_fp_ld_haz ||
                      ex_fpu_drain_haz || ex_stwcx_haz || ex_dc_port_haz;
    assign ex_stall_nomem = ex_v && ex_haz_any;
    assign ex_stall       = ex_stall_nomem && !mem_stall_ex;

    wire ex_fire_nomem = ex_v && !ex_haz_any && !dbg_halted;
    (* KEEP = "TRUE", MAX_FANOUT = 32 *) wire ex_fire = ex_fire_nomem && !mem_stall_ex;

    // B10-F1: Direct combinational EX -> FPU launch (eliminates 1-cycle fpu_req_valid register latency!
    // Data & operand reads come purely from ex_insn FFs; only 1-bit req_valid checks !mem_stall_ex!)
    wire ex_fpu_req_nomem = ex_fire_nomem && !ex_fp_trap && (
        ex_is_fpu_pipe_eff || ex_is_fpu_fast_mv || ex_is_fpu_fast_cmp ||
        ex_is_fpu_async_eff || ex_is_fpu_slow_eff
    );
    assign fpu_req_valid = ex_fpu_req_nomem && !mem_stall_ex;
    assign fpu_req_opcd  = ex_opcd;
    assign fpu_req_xo    = ex_xo10;
    assign fpu_req_frd   = ex_rD;
    assign fpu_req_fra   = ex_ra;
    assign fpu_req_frb   = ex_rb;
    assign fpu_req_frc   = ex_rC;
    assign fpu_req_fm    = ex_insn[24:17];
    assign fpu_req_imm   = ex_insn[15:12];
    assign fpu_req_rc    = ex_rc_f;

    // -------------------------------------------------------------------------
    // Shared Effective Address & Single DBAT Translation (Saves ~4K LUTs!)
    // -------------------------------------------------------------------------
    logic [31:0] ex_ea_raw;
    always_comb begin
        if (ex_opcd == 6'd56 || ex_opcd == 6'd57 || ex_opcd == 6'd60 || ex_opcd == 6'd61)
            ex_ea_raw = ex_val_ra0 + {{20{ex_insn[11]}}, ex_insn[11:0]}; // psq_l/psq_st 12-bit disp
        else if (ex_opcd == 6'd31 || ex_opcd == 6'd4) begin
            if (ex_opcd == 6'd31 && (ex_xo10 == 10'd597 || ex_xo10 == 10'd725))
                ex_ea_raw = ex_val_ra0; // lswi / stswi
            else
                ex_ea_raw = ex_val_ra0 + ex_val_rb; // X-form indexed / cache ops
        end else
            ex_ea_raw = ex_val_ra0 + ex_simm; // D-form load/store/lmw/stmw
    end
    wire [31:0] ex_ea = ((ex_cls == CLS_CACHE) && (ex_xo10 == 10'd1014))
                        ? {ex_ea_raw[31:5], 5'b00000} : ex_ea_raw;

    wire [32:0] ex_tr = translate_ea(ex_ea, msr[4],
                                     dbat_u[0], dbat_l[0], dbat_u[1], dbat_l[1],
                                     dbat_u[2], dbat_l[2], dbat_u[3], dbat_l[3]);
    wire [31:0] ex_pa     = ex_tr[31:0];
    wire        ex_cached = ex_tr[32];

    wire ex_is_lcache      = is_lcache_addr(ex_ea);
    wire ex_is_wgp         = (ex_cls == CLS_STORE) && !ex_is_lcache && is_wgp_addr(ex_pa, wpar, hid2[30]);
    wire ex_is_mem1_cached = ex_cached && is_mem1_pa(ex_pa) && !ex_is_lcache && !ex_is_wgp;

    wire ex_stwcx_ok       = ex_is_stwcx && reserve_valid && (reserve_addr[31:2] == ex_pa[31:2]);

    // -------------------------------------------------------------------------
    // Shared EX Integer ALU + Rotator/Shifter + Compare + Branch Unit
    // -------------------------------------------------------------------------
    logic [31:0] ex_alu_res;
    logic [31:0] ex_new_cr, ex_new_xer;
    logic        ex_wr_cr, ex_wr_xer, ex_wr_lr, ex_wr_ctr;
    logic [31:0] ex_new_lr, ex_new_ctr;
    logic        ex_br_taken;
    logic [31:0] ex_br_target;
    logic        ex_br_is_call, ex_br_is_ret;

    // GK-4: Unified 1x Rotator + 1x Mask handles ALL rlwimi/rlwinm/rlwnm/slw/srw/sraw/srawi!
    // Collapses 5 separate 32-bit barrel shifters into 1 rotator + 1 mask generator (-600 LUTs, 0 CPI!)
    wire        ex_is_sl   = (ex_opcd == 6'd31) && (ex_xo10 == 10'd24);
    wire        ex_is_sr   = (ex_opcd == 6'd31) && (ex_xo10 == 10'd536 || ex_xo10 == 10'd792 || ex_xo10 == 10'd824);
    wire [4:0]  ex_sh5_raw = (ex_opcd == 6'd23 || (ex_opcd == 6'd31 && ex_xo10 != 10'd824)) ? ex_val_rb[4:0] : ex_sh_f;
    wire [4:0]  ex_rot_sh  = ex_is_sr ? (5'd0 - ex_sh5_raw) : ex_sh5_raw;
    wire [4:0]  ex_msk_mb  = ex_is_sl ? 5'd0                : (ex_is_sr ? ex_sh5_raw : ex_mb_f);
    wire [4:0]  ex_msk_me  = ex_is_sl ? (5'd31 - ex_sh5_raw): (ex_is_sr ? 5'd31      : ex_me_f);
    wire [31:0] ex_rot_val = rotl32(ex_val_rs, ex_rot_sh);
    wire [31:0] ex_msk_val = ppc_mask(ex_msk_mb, ex_msk_me);

    // Shared 1x 33-bit Adder
    logic [31:0] add_a, add_b;
    logic        add_cin;
    always_comb begin
        add_a   = ex_val_ra;
        add_b   = ex_val_rb;
        add_cin = 1'b0;
        case (ex_opcd)
            6'd8:         begin add_a = ~ex_val_ra; add_b = ex_simm; add_cin = 1'b1; end // subfic
            6'd12, 6'd13: begin add_a = ex_val_ra;  add_b = ex_simm; add_cin = 1'b0; end // addic
            6'd14:        begin add_a = ex_val_ra0; add_b = ex_simm; add_cin = 1'b0; end // addi
            6'd15:        begin add_a = ex_val_ra0; add_b = {ex_imm16, 16'd0}; add_cin = 1'b0; end // addis
            6'd31: begin
                case (ex_xo9)
                    9'd8, 9'd40: begin add_a = ~ex_val_ra; add_b = ex_val_rb;     add_cin = 1'b1;    end // subfc, subf
                    9'd10,9'd266:begin add_a = ex_val_ra;  add_b = ex_val_rb;     add_cin = 1'b0;    end // addc, add
                    9'd104:      begin add_a = ~ex_val_ra; add_b = 32'd0;         add_cin = 1'b1;    end // neg
                    9'd136:      begin add_a = ~ex_val_ra; add_b = ex_val_rb;     add_cin = xer[29]; end // subfe
                    9'd138:      begin add_a = ex_val_ra;  add_b = ex_val_rb;     add_cin = xer[29]; end // adde
                    9'd200:      begin add_a = ~ex_val_ra; add_b = 32'd0;         add_cin = xer[29]; end // subfze
                    9'd202:      begin add_a = ex_val_ra;  add_b = 32'd0;         add_cin = xer[29]; end // addze
                    9'd232:      begin add_a = ~ex_val_ra; add_b = 32'hFFFF_FFFF; add_cin = xer[29]; end // subfme
                    9'd234:      begin add_a = ex_val_ra;  add_b = 32'hFFFF_FFFF; add_cin = xer[29]; end // addme
                    default: ;
                endcase
            end
            default: ;
        endcase
    end
    wire [32:0] ex_sum33 = {1'b0, add_a} + {1'b0, add_b} + {32'd0, add_cin};
    wire        ex_add_ov = (add_a[31] == add_b[31]) && (ex_sum33[31] != add_a[31]);

    // Shared 1x SPR Read Mux
    logic [31:0] ex_spr_rval;
    always_comb begin
        case (ex_spr_n)
            10'd1:   ex_spr_rval = xer;
            10'd8:   ex_spr_rval = lr;
            10'd9:   ex_spr_rval = ctr;
            10'd18:  ex_spr_rval = dsisr;
            10'd19:  ex_spr_rval = dar;
            10'd22:  ex_spr_rval = dec;
            10'd25:  ex_spr_rval = sdr1;
            10'd26:  ex_spr_rval = srr0;
            10'd27:  ex_spr_rval = srr1;
            10'd268: ex_spr_rval = tb[31:0];
            10'd269: ex_spr_rval = tb[63:32];
            10'd272: ex_spr_rval = sprg[0];
            10'd273: ex_spr_rval = sprg[1];
            10'd274: ex_spr_rval = sprg[2];
            10'd275: ex_spr_rval = sprg[3];
            10'd282: ex_spr_rval = ear;
            10'd287: ex_spr_rval = GEKKO_PVR_VALUE;
            10'd528: ex_spr_rval = ibat_u[0]; 10'd529: ex_spr_rval = ibat_l[0];
            10'd530: ex_spr_rval = ibat_u[1]; 10'd531: ex_spr_rval = ibat_l[1];
            10'd532: ex_spr_rval = ibat_u[2]; 10'd533: ex_spr_rval = ibat_l[2];
            10'd534: ex_spr_rval = ibat_u[3]; 10'd535: ex_spr_rval = ibat_l[3];
            10'd536: ex_spr_rval = dbat_u[0]; 10'd537: ex_spr_rval = dbat_l[0];
            10'd538: ex_spr_rval = dbat_u[1]; 10'd539: ex_spr_rval = dbat_l[1];
            10'd540: ex_spr_rval = dbat_u[2]; 10'd541: ex_spr_rval = dbat_l[2];
            10'd542: ex_spr_rval = dbat_u[3]; 10'd543: ex_spr_rval = dbat_l[3];
            10'd912: ex_spr_rval = gqr[0];    10'd913: ex_spr_rval = gqr[1];
            10'd914: ex_spr_rval = gqr[2];    10'd915: ex_spr_rval = gqr[3];
            10'd916: ex_spr_rval = gqr[4];    10'd917: ex_spr_rval = gqr[5];
            10'd918: ex_spr_rval = gqr[6];    10'd919: ex_spr_rval = gqr[7];
            10'd920: ex_spr_rval = hid2;
            10'd921: ex_spr_rval = {wpar[31:5], 4'd0, wgp_not_empty};
            10'd922: ex_spr_rval = dma_u;
            10'd923: ex_spr_rval = dma_l;
            10'd936, 10'd952: ex_spr_rval = mmcr0;
            10'd937, 10'd953: ex_spr_rval = pmc1;
            10'd938, 10'd954: ex_spr_rval = pmc2;
            10'd939, 10'd955: ex_spr_rval = sia;
            10'd940, 10'd956: ex_spr_rval = mmcr1;
            10'd941, 10'd957: ex_spr_rval = pmc3;
            10'd942, 10'd958: ex_spr_rval = pmc4;
            10'd1008: ex_spr_rval = hid0;
            10'd1009: ex_spr_rval = hid1;
            10'd1010: ex_spr_rval = iabr;
            10'd1013: ex_spr_rval = dabr;
            10'd1017: ex_spr_rval = l2cr;
            10'd1019: ex_spr_rval = ictc;
            10'd1020: ex_spr_rval = thrm1 | 32'h0000_0002;
            10'd1021: ex_spr_rval = thrm2 | 32'h0000_0002;
            10'd1022: ex_spr_rval = thrm3;
            default:  ex_spr_rval = 32'd0;
        endcase
    end

    // Merge async FPU CR1 writeback (from rc=1 pipelined FMA) with cr so simultaneous EX CR writes never clobber CR1!
    wire fpu_async_cr_apply = fpu_resp_valid && fpu_resp_cr_we && !fpu_resp_ex_cr_done &&
                              (mm_st != MM_FPU_WAIT) && !(mm_st == MM_IDLE && mem_v && mem_cls == CLS_FPU_SLOW);
    logic [31:0] cr_eff;
    always_comb begin
        cr_eff = cr;
        if (fpu_async_cr_apply)
            cr_eff[31 - 4*fpu_resp_cr_field -: 4] = fpu_resp_cr_val;
    end

    // Shared 1x ALU / Branch combinational compute
    always_comb begin
        logic [3:0]  cmp_b;
        logic [31:0] nctr;
        logic        b_ctr_ok, b_cr_ok;
        logic [31:0] b_disp16, b_disp26;
        logic        neg_ov;
        logic [4:0]  sra_sh;
        logic [31:0] sra_mask;

        ex_alu_res    = 32'd0;
        ex_new_cr     = cr_eff;
        ex_new_xer    = xer;
        ex_wr_cr      = 1'b0;
        ex_wr_xer     = 1'b0;
        ex_wr_lr      = 1'b0;
        ex_wr_ctr     = 1'b0;
        ex_new_lr     = lr;
        ex_new_ctr    = ctr;
        ex_br_taken   = 1'b0;
        ex_br_target  = ex_pc + 32'd4;
        ex_br_is_call = 1'b0;
        ex_br_is_ret  = 1'b0;

        b_disp16 = {{16{ex_insn[15]}}, ex_insn[15:2], 2'b00};
        b_disp26 = {{6{ex_insn[25]}},  ex_insn[25:2], 2'b00};

        case (ex_opcd)
            6'd8: begin // subfic
                ex_alu_res     = ex_sum33[31:0];
                ex_new_xer[29] = ex_sum33[32];
                ex_wr_xer      = 1'b1;
            end
            6'd10: begin // cmpli
                if (ex_val_ra < ex_uimm)      cmp_b = {3'b100, xer[31]};
                else if (ex_val_ra > ex_uimm) cmp_b = {3'b010, xer[31]};
                else                          cmp_b = {3'b001, xer[31]};
                ex_new_cr[31 - 4*ex_crfD -: 4] = cmp_b;
                ex_wr_cr = 1'b1;
            end
            6'd11: begin // cmpi
                if ($signed(ex_val_ra) < $signed(ex_simm))      cmp_b = {3'b100, xer[31]};
                else if ($signed(ex_val_ra) > $signed(ex_simm)) cmp_b = {3'b010, xer[31]};
                else                                            cmp_b = {3'b001, xer[31]};
                ex_new_cr[31 - 4*ex_crfD -: 4] = cmp_b;
                ex_wr_cr = 1'b1;
            end
            6'd12, 6'd13: begin // addic / addic.
                ex_alu_res     = ex_sum33[31:0];
                ex_new_xer[29] = ex_sum33[32];
                ex_wr_xer      = 1'b1;
                if (ex_opcd == 6'd13) begin
                    ex_new_cr[31:28] = calc_cr0(ex_sum33[31:0], xer[31]);
                    ex_wr_cr         = 1'b1;
                end
            end
            6'd14, 6'd15: begin // addi / addis
                ex_alu_res = ex_sum33[31:0];
            end
            6'd16: begin // bc
                nctr     = ex_rD[2] ? ctr : (ctr - 32'd1);
                b_ctr_ok = ex_rD[2] || ((nctr != 32'd0) ^ ex_rD[1]);
                b_cr_ok  = ex_rD[4] || (cr[31 - ex_ra] == ex_rD[3]);
                ex_br_taken   = b_ctr_ok && b_cr_ok;
                ex_br_target  = ex_insn[1] ? b_disp16 : (ex_pc + b_disp16);
                ex_br_is_call = ex_insn[0];
                if (!ex_rD[2]) begin ex_wr_ctr = 1'b1; ex_new_ctr = nctr; end
                if (ex_insn[0]) begin ex_wr_lr = 1'b1; ex_new_lr = ex_pc + 32'd4; end
            end
            6'd18: begin // b / bl
                ex_br_taken   = 1'b1;
                ex_br_target  = ex_insn[1] ? b_disp26 : (ex_pc + b_disp26);
                ex_br_is_call = ex_insn[0];
                if (ex_insn[0]) begin ex_wr_lr = 1'b1; ex_new_lr = ex_pc + 32'd4; end
            end
            6'd19: begin
                case (ex_xo10)
                    10'd0: begin
                        ex_new_cr[31 - 4*ex_crfD -: 4] = cr[31 - 4*ex_crfS -: 4];
                        ex_wr_cr = 1'b1;
                    end
                    10'd16: begin // bclr / blr
                        nctr     = ex_rD[2] ? ctr : (ctr - 32'd1);
                        b_ctr_ok = ex_rD[2] || ((nctr != 32'd0) ^ ex_rD[1]);
                        b_cr_ok  = ex_rD[4] || (cr[31 - ex_ra] == ex_rD[3]);
                        ex_br_taken  = b_ctr_ok && b_cr_ok;
                        ex_br_target = {lr[31:2], 2'b00};
                        ex_br_is_ret = !ex_insn[0] && ex_rD[4] && ex_rD[2]; // plain blr
                        if (!ex_rD[2]) begin ex_wr_ctr = 1'b1; ex_new_ctr = nctr; end
                        if (ex_insn[0]) begin ex_wr_lr = 1'b1; ex_new_lr = ex_pc + 32'd4; end
                    end
                    10'd33:  begin ex_new_cr[31 - ex_rD] = ~(cr[31 - ex_ra] | cr[31 - ex_rb]); ex_wr_cr = 1'b1; end
                    10'd129: begin ex_new_cr[31 - ex_rD] =   cr[31 - ex_ra] & ~cr[31 - ex_rb]; ex_wr_cr = 1'b1; end
                    10'd193: begin ex_new_cr[31 - ex_rD] =   cr[31 - ex_ra] ^  cr[31 - ex_rb]; ex_wr_cr = 1'b1; end
                    10'd225: begin ex_new_cr[31 - ex_rD] = ~(cr[31 - ex_ra] &  cr[31 - ex_rb]); ex_wr_cr = 1'b1; end
                    10'd257: begin ex_new_cr[31 - ex_rD] =   cr[31 - ex_ra] &  cr[31 - ex_rb]; ex_wr_cr = 1'b1; end
                    10'd289: begin ex_new_cr[31 - ex_rD] = ~(cr[31 - ex_ra] ^  cr[31 - ex_rb]); ex_wr_cr = 1'b1; end
                    10'd417: begin ex_new_cr[31 - ex_rD] =   cr[31 - ex_ra] | ~cr[31 - ex_rb]; ex_wr_cr = 1'b1; end
                    10'd449: begin ex_new_cr[31 - ex_rD] =   cr[31 - ex_ra] |  cr[31 - ex_rb]; ex_wr_cr = 1'b1; end
                    10'd528: begin // bcctr
                        b_cr_ok      = ex_rD[4] || (cr[31 - ex_ra] == ex_rD[3]);
                        ex_br_taken  = b_cr_ok;
                        ex_br_target = {ctr[31:2], 2'b00};
                        ex_br_is_call = ex_insn[0];
                        if (ex_insn[0]) begin ex_wr_lr = 1'b1; ex_new_lr = ex_pc + 32'd4; end
                    end
                    default: ;
                endcase
            end
            6'd20: begin // rlwimi
                ex_alu_res = (ex_rot_val & ex_msk_val) | (ex_val_ra & ~ex_msk_val);
                if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
            end
            6'd21, 6'd23: begin // rlwinm, rlwnm
                ex_alu_res = ex_rot_val & ex_msk_val;
                if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
            end
            6'd24: ex_alu_res = ex_val_rs | ex_uimm;
            6'd25: ex_alu_res = ex_val_rs | {ex_imm16, 16'd0};
            6'd26: ex_alu_res = ex_val_rs ^ ex_uimm;
            6'd27: ex_alu_res = ex_val_rs ^ {ex_imm16, 16'd0};
            6'd28: begin
                ex_alu_res       = ex_val_rs & ex_uimm;
                ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]);
                ex_wr_cr         = 1'b1;
            end
            6'd29: begin
                ex_alu_res       = ex_val_rs & {ex_imm16, 16'd0};
                ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]);
                ex_wr_cr         = 1'b1;
            end
            6'd31: begin
                case (ex_xo10)
                    10'd0: begin // cmp
                        if ($signed(ex_val_ra) < $signed(ex_val_rb))      cmp_b = {3'b100, xer[31]};
                        else if ($signed(ex_val_ra) > $signed(ex_val_rb)) cmp_b = {3'b010, xer[31]};
                        else                                              cmp_b = {3'b001, xer[31]};
                        ex_new_cr[31 - 4*ex_crfD -: 4] = cmp_b;
                        ex_wr_cr = 1'b1;
                    end
                    10'd32: begin // cmpl
                        if (ex_val_ra < ex_val_rb)      cmp_b = {3'b100, xer[31]};
                        else if (ex_val_ra > ex_val_rb) cmp_b = {3'b010, xer[31]};
                        else                            cmp_b = {3'b001, xer[31]};
                        ex_new_cr[31 - 4*ex_crfD -: 4] = cmp_b;
                        ex_wr_cr = 1'b1;
                    end
                    10'd19:  ex_alu_res = cr;
                    10'd83:  ex_alu_res = msr;
                    10'd595: ex_alu_res = sr[ex_insn[19:16]];
                    10'd144: begin // mtcrf
                        for (int ci = 0; ci < 8; ci = ci + 1)
                            if (ex_insn[19 - ci]) ex_new_cr[31 - 4*ci -: 4] = ex_val_rs[31 - 4*ci -: 4];
                        ex_wr_cr = 1'b1;
                    end
                    10'd24: begin // slw (unified rotator + mask!)
                        ex_alu_res = ex_val_rb[5] ? 32'd0 : (ex_rot_val & ex_msk_val);
                        if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
                    end
                    10'd26: begin // cntlzw
                        ex_alu_res = cntlzw32(ex_val_rs);
                        if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
                    end
                    10'd28: begin // and
                        ex_alu_res = ex_val_rs & ex_val_rb;
                        if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
                    end
                    10'd60: begin // andc
                        ex_alu_res = ex_val_rs & ~ex_val_rb;
                        if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
                    end
                    10'd124: begin // nor
                        ex_alu_res = ~(ex_val_rs | ex_val_rb);
                        if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
                    end
                    10'd284: begin // eqv
                        ex_alu_res = ~(ex_val_rs ^ ex_val_rb);
                        if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
                    end
                    10'd316: begin // xor
                        ex_alu_res = ex_val_rs ^ ex_val_rb;
                        if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
                    end
                    10'd412: begin // orc
                        ex_alu_res = ex_val_rs | ~ex_val_rb;
                        if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
                    end
                    10'd444: begin // or
                        ex_alu_res = ex_val_rs | ex_val_rb;
                        if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
                    end
                    10'd476: begin // nand
                        ex_alu_res = ~(ex_val_rs & ex_val_rb);
                        if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
                    end
                    10'd512: begin // mcrxr
                        ex_new_cr[31 - 4*ex_crfD -: 4] = xer[31:28];
                        ex_new_xer[31:28]              = 4'd0;
                        ex_wr_cr  = 1'b1;
                        ex_wr_xer = 1'b1;
                    end
                    10'd536: begin // srw (unified rotator + mask!)
                        ex_alu_res = ex_val_rb[5] ? 32'd0 : (ex_rot_val & ex_msk_val);
                        if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
                    end
                    10'd792, 10'd824: begin // sraw / srawi (unified rotator + mask!)
                        if (ex_xo10 == 10'd792 && ex_val_rb[5]) begin
                            ex_alu_res     = {32{ex_val_rs[31]}};
                            ex_new_xer[29] = ex_val_rs[31];
                        end else begin
                            ex_alu_res     = (ex_rot_val & ex_msk_val) | ({32{ex_val_rs[31]}} & ~ex_msk_val);
                            ex_new_xer[29] = ex_val_rs[31] && ((ex_rot_val & ~ex_msk_val) != 32'd0);
                        end
                        ex_wr_xer = 1'b1;
                        if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
                    end
                    10'd922: begin // extsh
                        ex_alu_res = {{16{ex_val_rs[15]}}, ex_val_rs[15:0]};
                        if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
                    end
                    10'd954: begin // extsb
                        ex_alu_res = {{24{ex_val_rs[7]}}, ex_val_rs[7:0]};
                        if (ex_rc_f) begin ex_new_cr[31:28] = calc_cr0(ex_alu_res, xer[31]); ex_wr_cr = 1'b1; end
                    end
                    10'd339, 10'd371: begin // mfspr, mftb
                        ex_alu_res = ex_spr_rval;
                    end
                    10'd467: begin // fast mtspr XER/LR/CTR
                        if (ex_spr_n == 10'd1) begin ex_wr_xer = 1'b1; ex_new_xer = ex_val_rs; end
                        if (ex_spr_n == 10'd8) begin ex_wr_lr  = 1'b1; ex_new_lr  = ex_val_rs; end
                        if (ex_spr_n == 10'd9) begin ex_wr_ctr = 1'b1; ex_new_ctr = ex_val_rs; end
                    end
                    10'd150: begin // stwcx. CR0 update
                        ex_new_cr[31:28] = {2'b00, ex_stwcx_ok, xer[31]};
                        ex_wr_cr         = 1'b1;
                    end
                    default: begin
                        case (ex_xo9)
                            9'd8, 9'd10: begin // subfc, addc
                                ex_alu_res     = ex_sum33[31:0];
                                ex_new_xer[29] = ex_sum33[32];
                                ex_wr_xer      = 1'b1;
                                if (ex_oe_f) begin
                                    ex_new_xer[30] = ex_add_ov;
                                    if (ex_add_ov) ex_new_xer[31] = 1'b1;
                                end
                                if (ex_rc_f) begin
                                    ex_new_cr[31:28] = calc_cr0(ex_sum33[31:0], xer[31] | (ex_oe_f & ex_add_ov));
                                    ex_wr_cr = 1'b1;
                                end
                            end
                            9'd40, 9'd266: begin // subf, add
                                ex_alu_res = ex_sum33[31:0];
                                if (ex_oe_f) begin
                                    ex_new_xer[30] = ex_add_ov;
                                    if (ex_add_ov) ex_new_xer[31] = 1'b1;
                                    ex_wr_xer = 1'b1;
                                end
                                if (ex_rc_f) begin
                                    ex_new_cr[31:28] = calc_cr0(ex_sum33[31:0], xer[31] | (ex_oe_f & ex_add_ov));
                                    ex_wr_cr = 1'b1;
                                end
                            end
                            9'd104: begin // neg
                                ex_alu_res = ex_sum33[31:0];
                                neg_ov     = (ex_val_ra == 32'h8000_0000);
                                if (ex_oe_f) begin
                                    ex_new_xer[30] = neg_ov;
                                    if (neg_ov) ex_new_xer[31] = 1'b1;
                                    ex_wr_xer = 1'b1;
                                end
                                if (ex_rc_f) begin
                                    ex_new_cr[31:28] = calc_cr0(ex_sum33[31:0], xer[31] | (ex_oe_f & neg_ov));
                                    ex_wr_cr = 1'b1;
                                end
                            end
                            9'd136, 9'd138, 9'd200, 9'd202, 9'd232, 9'd234: begin // extended carry ops
                                ex_alu_res     = ex_sum33[31:0];
                                ex_new_xer[29] = ex_sum33[32];
                                ex_wr_xer      = 1'b1;
                                if (ex_rc_f) begin
                                    ex_new_cr[31:28] = calc_cr0(ex_sum33[31:0], xer[31]);
                                    ex_wr_cr = 1'b1;
                                end
                            end
                            default: ;
                        endcase
                    end
                endcase
            end
            default: ;
        endcase

        // B10-F1: 1-cycle non-draining FP Compare & rc=1 Fast Move CR updates directly in EX!
        if (ex_cls == CLS_FPU_FAST_CMP) begin
            ex_new_cr[31 - 4*ex_crfD -: 4] = fpu_fast_cmp_val;
            ex_wr_cr = 1'b1;
        end else if (ex_cls == CLS_FPU_FAST_MV && ex_rc_f) begin
            ex_new_cr[27:24] = fpscr_val[31:28];
            ex_wr_cr = 1'b1;
        end
    end

    // Branch Mispredict / Serial Redirect Detection in EX
    wire ex_br_mispred = (ex_cls == CLS_BR) && (
        (ex_br_taken != ex_pred_taken) ||
        (ex_br_taken && (ex_br_target != ex_pred_target))
    );
    wire ex_smc_mispred = (ex_cls != CLS_BR) && ex_pred_taken;
    wire ex_is_sc       = (ex_opcd == 6'd17);
    wire ex_is_rfi      = (ex_opcd == 6'd19) && (ex_xo10 == 10'd50);
    wire ex_is_isync    = (ex_opcd == 6'd19) && (ex_xo10 == 10'd150);
    wire ex_is_mtmsr    = (ex_opcd == 6'd31) && (ex_xo10 == 10'd146);
    wire ex_is_slow_mtspr = (ex_opcd == 6'd31) && (ex_xo10 == 10'd467) && (ex_cls == CLS_SERIAL);
    wire ex_is_icbi     = (ex_cls == CLS_CACHE) && (ex_xo10 == 10'd982);
    wire ex_is_halt_op  = (ex_opcd == 6'd3) && (ex_insn == 32'h0FE0_0000);
    wire ex_is_sync_op  = (ex_opcd == 6'd31) && (ex_xo10 == 10'd598);
    wire ex_is_eieio_op = (ex_opcd == 6'd31) && (ex_xo10 == 10'd854);

    wire ex_serial_redirect = ex_is_sc || ex_is_rfi || ex_is_isync || ex_is_mtmsr ||
                              ex_is_slow_mtspr || ex_is_icbi || ex_is_halt_op || ex_is_sync_op || ex_is_eieio_op;

    wire ex_flush_fe_nomem = ex_fire_nomem && (ex_fp_trap || ex_br_mispred || ex_smc_mispred || ex_serial_redirect);
    assign ex_flush_fe     = ex_flush_fe_nomem && !mem_stall_fe;

    always_comb begin
        if (ex_fp_trap)
            ex_redirect_pc = msr[6] ? 32'hFFF0_0800 : 32'h0000_0800;
        else if (ex_is_sc)
            ex_redirect_pc = msr[6] ? 32'hFFF0_0C00 : 32'h0000_0C00;
        else if (ex_is_rfi)
            ex_redirect_pc = {srr0[31:2], 2'b00};
        else if (ex_cls == CLS_BR)
            ex_redirect_pc = ex_br_taken ? ex_br_target : (ex_pc + 32'd4);
        else
            ex_redirect_pc = ex_pc + 32'd4;
    end

    // BTB/RAS training signals
    assign btb_inval_all   = cache_inval_all ||
                             (ex_fire && ex_is_slow_mtspr &&
                              ((ex_spr_n >= 10'd528 && ex_spr_n <= 10'd535) ||
                               (ex_spr_n == 10'd1008 && ex_val_rs[11])));
    assign ic_clear_all    = btb_inval_all;
    assign dc_clear_all    = 1'b0; // WB L1 D$ must NEVER flash-drop dirty lines on L2 snoop overflow (Port B snoops 1/cyc)
    assign btb_upd_valid   = ex_fire && !ex_fp_trap && ((ex_cls == CLS_BR) || ex_smc_mispred);
    assign btb_upd_is_br   = (ex_cls == CLS_BR);
    assign btb_upd_is_call = ex_br_is_call;
    assign btb_upd_is_ret  = ex_br_is_ret;
    assign btb_upd_taken   = ex_br_taken;
    assign btb_upd_pc      = ex_pc;
    assign btb_upd_target  = ex_br_target;

    // -------------------------------------------------------------------------
    // Pipelined 4x DSP48E2 Integer Multiply Stage 1 (EX -> MEM, Reset-Free!)
    // -------------------------------------------------------------------------
    wire        ex_mul_uns   = (ex_opcd == 6'd31) && (ex_xo9 == 9'd11); // mulhwu
    wire [31:0] ex_mul_b_raw = (ex_opcd == 6'd7) ? ex_simm : ex_val_rb;
    wire [32:0] ex_mul_a33   = ex_mul_uns ? {1'b0, ex_val_ra}    : {ex_val_ra[31], ex_val_ra};
    wire [32:0] ex_mul_b33   = ex_mul_uns ? {1'b0, ex_mul_b_raw} : {ex_mul_b_raw[31], ex_mul_b_raw};

    always_ff @(posedge clk) begin
        if (ex_fire) begin
            mul_p_ll <= $signed({1'b0, ex_mul_a33[16:0]}) * $signed({1'b0, ex_mul_b33[16:0]});
            mul_p_lh <= $signed({1'b0, ex_mul_a33[16:0]}) * $signed(ex_mul_b33[32:17]);
            mul_p_hl <= $signed(ex_mul_a33[32:17])        * $signed({1'b0, ex_mul_b33[16:0]});
            mul_p_hh <= $signed(ex_mul_a33[32:17])        * $signed(ex_mul_b33[32:17]);
        end
    end

    // Multiply Stage 2 Recombine (combinational in MEM!)
    wire signed [34:0] mul_mid35  = $signed({mul_p_lh[33], mul_p_lh}) + $signed({mul_p_hl[33], mul_p_hl});
    wire [65:0]        mul_prod66 = {mul_p_hh, mul_p_ll[33:0]} + {{14{mul_mid35[34]}}, mul_mid35, 17'd0};
    wire [31:0]        mul_res32  = mem_mul_hi ? mul_prod66[63:32] : mul_prod66[31:0];
    wire               mul_ov     = (mul_prod66[63:32] != {32{mul_prod66[31]}});

    // =========================================================================
    // 10. MEM Stage: 32KB 2-Way WB L1 D$ Hit/Miss, Store-Forwarding, BRAM Controls
    // =========================================================================
    wire        mem_snp_coll = dc_snoop_active_pa(mem_pa[24:5]);
    wire        mem_dc_elig  = mem_is_mem1_cached && !mem_snp_coll && dc_scrub_done;
    wire        dc_a_v0      = dc_scrub_done && (dc_t_a_rd0[17:11] == dc_epoch);
    wire        dc_a_v1      = dc_scrub_done && (dc_t_a_rd1[17:11] == dc_epoch);
    wire        dc_tag_eq0   = (dc_t_a_rd0 == {dc_epoch, mem_pa[24:14]});
    wire        dc_tag_eq1   = (dc_t_a_rd1 == {dc_epoch, mem_pa[24:14]});
    (* KEEP = "TRUE", MAX_FANOUT = 32 *) logic dc_way0_sel;
    assign      dc_way0_sel  = dc_tag_eq0;
    wire        mem_hit_w0   = mem_dc_elig && dc_tag_eq0;
    wire        mem_hit_w1   = mem_dc_elig && dc_tag_eq1;
    wire        mem_dc_hit   = mem_dc_elig && (dc_tag_eq0 || dc_tag_eq1);
    wire        mem_hit_way  = dc_tag_eq0 ? 1'b0 : 1'b1;

    wire [8:0]  dc_lru_raddr = (mm_st == MM_MULTI_DC_CHK) ? multi_pa[13:5] : mem_pa[13:5];
    wire        dc_lru_val   = (dc_lru_we && (dc_lru_waddr == dc_lru_raddr)) ? dc_lru_wdata : dc_lru_mem[dc_lru_raddr];

    // Batch 11a: Parallel per-way store-forwarding + unpack_be64 + format (cuts Paths #7/#9/#22/#23 from 12 -> 5 lvls!)
    logic [63:0] mem_dc_dw64_w0, mem_dc_dw64_w1;
    always_comb begin
        for (int bi = 0; bi < 8; bi = bi + 1) begin
            if (st_fwd_v && (st_fwd_pa == mem_pa[24:3]) && st_fwd_be[bi]) begin
                mem_dc_dw64_w0[bi*8 +: 8] = st_fwd_data[bi*8 +: 8];
                mem_dc_dw64_w1[bi*8 +: 8] = st_fwd_data[bi*8 +: 8];
            end else begin
                mem_dc_dw64_w0[bi*8 +: 8] = dc_d_rdata0[bi*8 +: 8];
                mem_dc_dw64_w1[bi*8 +: 8] = dc_d_rdata1[bi*8 +: 8];
            end
        end
    end
    wire [63:0] mem_dc_dw64 = dc_way0_sel ? mem_dc_dw64_w0 : mem_dc_dw64_w1;

    // Fast 1-cycle aligned 64-bit FP load/store detection (lfd, stfd, F32 psq_l/psq_st at 8B alignment!)
    // Must require mem_sz == 3'd4: quantized psq_st clears mem_psq_type<=0 in MM_PSQ_QUANT while mem_sz is 1 or 2!
    wire mem_fast_fp64_ld = mem_is_fp && mem_is_fp64 && (mem_sz == 3'd4) && (!mem_is_psq || mem_psq_type == 3'd0) &&
                            (mem_pa[2:0] == 3'd0) && mem_dc_hit && !mem_spans_dw;
    wire mem_fast_fp64_st = mem_is_fp && mem_is_fp64 && (mem_sz == 3'd4) && (!mem_is_psq || mem_psq_type == 3'd0) &&
                            (mem_pa[2:0] == 3'd0) && mem_dc_hit && !mem_spans_dw;

    // Fast 1-cycle load/store hit checks in MM_IDLE (precomputed in EX -> 1 LUT after mem_dc_hit!)
    wire mem_fast_dc_ld = (mm_st == MM_IDLE) && mem_v && mem_fast_dc_ld_elig_q && mem_dc_hit;
    wire mem_fast_lc_ld = (mm_st == MM_IDLE) && mem_v && (mem_cls == CLS_LOAD) && mem_is_lcache &&
                          !(mem_is_fp && mem_is_psq && mem_psq_type != 3'd0) &&
                          !(mem_is_fp && mem_is_fp64) && !(mem_gpr_we && mem_upd_we);

    wire mem_fast_dc_st = (mm_st == MM_IDLE) && mem_v && mem_fast_dc_st_elig_q && mem_dc_hit;
    wire mem_split_dc_st0 = (mm_st == MM_IDLE) && mem_v && (mem_cls == CLS_STORE) && mem_dc_hit &&
                            !mem_spans_dw && !(mem_is_fp && mem_is_psq && mem_psq_type != 3'd0) &&
                            (mem_is_fp && mem_is_fp64 && !mem_fast_fp64_st);
    wire mem_split_dc_st1 = (mm_st == MM_DC_SPLIT_HI) && mem_v && (mem_cls == CLS_STORE) && mem_dc_hit;
    wire mem_fast_lc_st = (mm_st == MM_IDLE) && mem_v && (mem_cls == CLS_STORE) && mem_is_lcache &&
                          !(mem_is_fp && mem_is_psq && mem_psq_type != 3'd0) &&
                          !(mem_is_fp && mem_is_fp64);

    // Uncached / spanning-DW tag-check hit against L1 D$ (preserves dirty bytes before bus access!)
    wire        unc_st_hit_w0  = is_mem1_pa(mem_pa) && dc_scrub_done && (dc_t_a_rd0 == {dc_epoch, mem_pa[24:14]});
    wire        unc_st_hit_w1  = is_mem1_pa(mem_pa) && dc_scrub_done && (dc_t_a_rd1 == {dc_epoch, mem_pa[24:14]});
    wire        unc_st_dirty0  = unc_st_hit_w0 && dc_d_dirty0;
    wire        unc_st_dirty1  = unc_st_hit_w1 && dc_d_dirty1;
    wire [19:0] mem_span_pa2   = mem_pa[24:5] + 20'd1;
    wire        mem_span_cross = is_mem1_pa(mem_pa) &&
                                 ((mem_pa[4:3] == 2'd3) || (mem_is_fp && mem_is_fp64 && (mem_pa[4:0] >= 5'd25)));
    wire        span2_hit_w0   = dc_scrub_done && (dc_t_a_rd0 == {dc_epoch, mem_span_pa2[19:9]});
    wire        span2_hit_w1   = dc_scrub_done && (dc_t_a_rd1 == {dc_epoch, mem_span_pa2[19:9]});
    wire        span2_dirty0   = span2_hit_w0 && dc_d_dirty0;
    wire        span2_dirty1   = span2_hit_w1 && dc_d_dirty1;

    // Cache op fast 1-cycle completion in MM_IDLE (B10-M1: icbi + zero-stall clean/miss dcbst & dcbi!)
    wire wb_inval_l2_busy    = !wb_buf_empty && wb_buf_inval_l2[wb_buf_head];
    wire mem_cache_hit_dirty = mem_dc_hit && (mem_hit_way ? dc_d_dirty1 : dc_d_dirty0);
    wire mem_fast_cache_noop = (mm_st == MM_IDLE) && mem_v && (mem_cls == CLS_CACHE) && (mem_cache_op == 3'd4);
    wire mem_dcbi_wb_block   = wb_inval_l2_busy || wb_cam_hit(mem_pa[24:5], wb_buf_v[0], wb_buf_pa[0], wb_buf_v[1], wb_buf_pa[1]);

    // Batch 11a: Pre-collapse all pure-FF stall qualifiers so mem_stall is 1 single LUT6 after dc_tag_eq0/1,
    // replicated into localized per-stage copies (mem_stall_fe / mem_stall_ex / mem_stall)!
    wire mem_stall_always_c  = (mm_st != MM_IDLE) || (mem_v && (
        mem_idle_always_stall_q ||
        (mem_fast_wgp_32_elig_q && !wgp_wr_ready) ||
        (mem_fast_dcbi_elig_q && mem_dcbi_wb_block)
    ));
    wire mem_stall_on_miss_c = (mm_st == MM_IDLE) && mem_v && mem_idle_stall_on_miss_q;
    wire mem_stall_on_hit_c  = (mm_st == MM_IDLE) && mem_v && (mem_fast_dcbst_elig_q || mem_fast_dcbi_elig_q);

    always_comb begin
        mem_stall    = mem_stall_always_c ||
                       (mem_stall_on_miss_c && !(mem_dc_elig && (dc_tag_eq0 || dc_tag_eq1))) ||
                       (mem_stall_on_hit_c  &&  (mem_dc_elig && (dc_tag_eq0 || dc_tag_eq1)));
        mem_stall_fe = mem_stall_always_c ||
                       (mem_stall_on_miss_c && !(mem_dc_elig && (dc_tag_eq0 || dc_tag_eq1))) ||
                       (mem_stall_on_hit_c  &&  (mem_dc_elig && (dc_tag_eq0 || dc_tag_eq1)));
        mem_stall_ex = mem_stall_always_c ||
                       (mem_stall_on_miss_c && !(mem_dc_elig && (dc_tag_eq0 || dc_tag_eq1))) ||
                       (mem_stall_on_hit_c  &&  (mem_dc_elig && (dc_tag_eq0 || dc_tag_eq1)));
    end

    // GK-3 & GK-4: Shared 1x gqr_dequant + 1x time-muxed gqr_quant (pure FF inputs -> 0 BRAM/hit ahead!)
    wire  [31:0] deq_in_raw  = mm_beat[0] ? mem_alu_res : mem_hi_word;
    wire  [31:0] deq_out_f32 = gqr_dequant(deq_in_raw, mem_psq_type, mem_psq_scale);
    wire  [31:0] qnt_in_f32  = mm_beat[0] ? mem_psq_f1  : mem_psq_f0;
    wire  [31:0] qnt_out     = gqr_quant(qnt_in_f32, mem_psq_type, mem_psq_scale);

    // Batch 11a: Format load result per-way in parallel with tag compare, then single late 2:1 way mux!
    function automatic logic [31:0] fmt_ld_word32(input logic [31:0] raw32, input logic [2:0] sz, input logic bsw, input logic sext);
        case (sz)
            3'd1: fmt_ld_word32 = {24'd0, raw32[7:0]};
            3'd2: begin
                if (bsw)       fmt_ld_word32 = {16'd0, bswap16(raw32[15:0])};
                else if (sext) fmt_ld_word32 = {{16{raw32[15]}}, raw32[15:0]};
                else           fmt_ld_word32 = {16'd0, raw32[15:0]};
            end
            default: fmt_ld_word32 = bsw ? bswap32(raw32) : raw32;
        endcase
    endfunction

    logic [31:0] mem_ld_raw32, mem_ld_fmt32, lc_hi_raw32;
    logic [31:0] lc_raw32_c, dc_raw32_w0_c, dc_raw32_w1_c;
    logic [31:0] lc_fmt32_c, dc_fmt32_w0_c, dc_fmt32_w1_c;
    always_comb begin
        logic [31:0] ea_hi;
        case (mem_sz)
            3'd1: begin
                case (mem_ea[1:0])
                    2'd0: lc_raw32_c = {24'd0, lc_rdata[31:24]};
                    2'd1: lc_raw32_c = {24'd0, lc_rdata[23:16]};
                    2'd2: lc_raw32_c = {24'd0, lc_rdata[15:8]};
                    2'd3: lc_raw32_c = {24'd0, lc_rdata[7:0]};
                endcase
            end
            3'd2:    lc_raw32_c = mem_ea[1] ? {16'd0, lc_rdata[15:0]} : {16'd0, lc_rdata[31:16]};
            default: lc_raw32_c = lc_rdata;
        endcase

        dc_raw32_w0_c = unpack_be64(mem_pa[2:0], mem_sz, mem_dc_dw64_w0);
        dc_raw32_w1_c = unpack_be64(mem_pa[2:0], mem_sz, mem_dc_dw64_w1);
        lc_fmt32_c    = fmt_ld_word32(lc_raw32_c,    mem_sz, mem_bswap, mem_sign_ext);
        dc_fmt32_w0_c = fmt_ld_word32(dc_raw32_w0_c, mem_sz, mem_bswap, mem_sign_ext);
        dc_fmt32_w1_c = fmt_ld_word32(dc_raw32_w1_c, mem_sz, mem_bswap, mem_sign_ext);

        mem_ld_raw32  = mem_is_lcache ? lc_raw32_c : (dc_way0_sel ? dc_raw32_w0_c : dc_raw32_w1_c);
        mem_ld_fmt32  = mem_is_lcache ? lc_fmt32_c : (dc_way0_sel ? dc_fmt32_w0_c : dc_fmt32_w1_c);

        ea_hi = mem_ea + {29'd0, mem_sz};
        case (mem_sz)
            3'd1: begin
                case (ea_hi[1:0])
                    2'd0: lc_hi_raw32 = {24'd0, lc_rdata[31:24]};
                    2'd1: lc_hi_raw32 = {24'd0, lc_rdata[23:16]};
                    2'd2: lc_hi_raw32 = {24'd0, lc_rdata[15:8]};
                    2'd3: lc_hi_raw32 = {24'd0, lc_rdata[7:0]};
                endcase
            end
            3'd2: lc_hi_raw32 = ea_hi[1] ? {16'd0, lc_rdata[15:0]} : {16'd0, lc_rdata[31:16]};
            default: lc_hi_raw32 = lc_rdata;
        endcase
    end

    // Pack store data for 1-cycle L1 D$ hit
    wire [71:0] st_pack_32 = pack_be64(mem_pa[2:0], mem_sz, mem_wval);
    wire [63:0] st_pack_64_d = {
        mem_hi_word[7:0], mem_hi_word[15:8], mem_hi_word[23:16], mem_hi_word[31:24],
        mem_wval[7:0],    mem_wval[15:8],    mem_wval[23:16],    mem_wval[31:24]
    };

    // L1 D$ burst write & commit conditions
    wire dc_burst_wr_now = (bus_owner == BO_DC_MISS) && ic_burst_valid && !dc_fill_cancel &&
                           !(dma_snoop_en   && (dma_snoop_addr[24:5] == dc_fill_pa[24:5])) &&
                           !(di_ic_inval_en && (di_ic_inval_addr     == dc_fill_pa[24:5]));
    wire dc_fill_ok      = !dc_fill_cancel && (dc_fill_seen == 4'b1111) &&
                           !dc_snoop_active_pa(dc_fill_pa[24:5]);
    wire dc_fill_commit  = (((bus_owner == BO_DC_MISS) && bus_ready) || (mm_st == MM_DC_COMMIT)) &&
                           dc_fill_ok && dc_scrub_done && !snp_dc_inv_any && !mm_tag_inval_any;

    // Multi-word D$ hit wires (used in MM_MULTI_DC_CHK)
    wire multi_snp_coll = dc_snoop_active_pa(multi_pa[24:5]);
    wire multi_hit_w0   = !multi_snp_coll && dc_scrub_done && (dc_t_a_rd0 == {dc_epoch, multi_pa[24:14]});
    wire multi_hit_w1   = !multi_snp_coll && dc_scrub_done && (dc_t_a_rd1 == {dc_epoch, multi_pa[24:14]});
    wire multi_dc_hit   = multi_hit_w0 || multi_hit_w1;
    wire multi_hit_way  = multi_hit_w0 ? 1'b0 : 1'b1;

    logic [63:0] multi_dc_dw64;
    always_comb begin
        logic [63:0] rdw;
        rdw = multi_hit_w0 ? dc_d_rdata0 : dc_d_rdata1;
        for (int bi = 0; bi < 8; bi = bi + 1) begin
            if (st_fwd_v && (st_fwd_pa == multi_pa[24:3]) && st_fwd_be[bi])
                multi_dc_dw64[bi*8 +: 8] = st_fwd_data[bi*8 +: 8];
            else
                multi_dc_dw64[bi*8 +: 8] = rdw[bi*8 +: 8];
        end
    end

    logic [7:0] multi_str_byte;
    always_comb begin
        case (str_byte_pos)
            2'd0: multi_str_byte = gpr[multi_reg][31:24];
            2'd1: multi_str_byte = gpr[multi_reg][23:16];
            2'd2: multi_str_byte = gpr[multi_reg][15:8];
            2'd3: multi_str_byte = gpr[multi_reg][7:0];
        endcase
    end
    wire [31:0] multi_st_word = multi_is_dcbz ? 32'd0 :
                                multi_is_str  ? {24'd0, multi_str_byte} : gpr[multi_reg];
    wire [2:0]  multi_st_sz   = multi_is_str  ? 3'd1 : 3'd4;
    wire [71:0] multi_st_pack = pack_be64(multi_pa[2:0], multi_st_sz, multi_st_word);

    // -------------------------------------------------------------------------
    // L1 D$ Data, Tag & Dirty BRAM Control Muxes
    // -------------------------------------------------------------------------
    // Batch 11a: Speculative L1 D$ probe directly from pure FFs (mm_st == MM_IDLE && ex_v && load/store/cache).
    // Completely decouples dc_t_a_en / dc_d_re / dc_dirty_re from mem_stall AND ex_haz_any (fixes Path #15!)
    wire ex_dc_probe_spec = (mm_st == MM_IDLE) && ex_v && (
        (ex_cls == CLS_LOAD) || (ex_cls == CLS_STORE) || (ex_cls == CLS_CACHE)
    );

    always_comb begin
        // --- D$ Data BRAM Write Port (Port A) ---
        dc_d_we0   = 1'b0;
        dc_d_we1   = 1'b0;
        dc_d_be    = 8'd0;
        dc_d_waddr = 11'd0;
        dc_d_wdata = 64'd0;

        if (dc_burst_wr_now) begin
            dc_d_we0   = (dc_fill_way == 1'b0);
            dc_d_we1   = (dc_fill_way == 1'b1);
            dc_d_be    = 8'hFF;
            dc_d_waddr = {dc_fill_pa[13:5], ic_burst_idx};
            dc_d_wdata = ic_burst_data64;
        end else if (mem_fast_dc_st || mem_split_dc_st0 || mem_split_dc_st1) begin
            dc_d_we0   = (mem_hit_way == 1'b0);
            dc_d_we1   = (mem_hit_way == 1'b1);
            dc_d_waddr = mem_pa[13:3];
            if (mem_fast_dc_st && mem_fast_fp64_st) begin
                dc_d_be    = 8'hFF;
                dc_d_wdata = st_pack_64_d;
            end else begin
                dc_d_be    = st_pack_32[71:64];
                dc_d_wdata = st_pack_32[63:0];
            end
        end else if (mm_st == MM_DCBZ_ZERO) begin
            dc_d_we0   = (mm_way == 1'b0);
            dc_d_we1   = (mm_way == 1'b1);
            dc_d_be    = 8'hFF;
            dc_d_waddr = {mem_pa[13:5], mm_beat[1:0]};
            dc_d_wdata = 64'd0;
        end else if (mm_st == MM_MULTI_DC_CHK && multi_dc_hit && !multi_is_load) begin
            dc_d_we0   = (multi_hit_way == 1'b0);
            dc_d_we1   = (multi_hit_way == 1'b1);
            dc_d_be    = multi_st_pack[71:64];
            dc_d_waddr = multi_pa[13:3];
            dc_d_wdata = multi_st_pack[63:0];
        end

        // --- D$ Data BRAM Read Port (Port B) ---
        dc_d_re    = 1'b0;
        dc_d_raddr = 11'd0;
        if ((mm_st == MM_EVICT_RD || mm_st == MM_FLUSH_RD) && !mm_beat[2]) begin
            dc_d_re    = 1'b1;
            dc_d_raddr = {mm_evict_pa[13:5], mm_beat[1:0]};
        end else if (mm_st == MM_SYNC_RD && !mm_beat[2]) begin
            dc_d_re    = 1'b1;
            dc_d_raddr = {sync_set, mm_beat[1:0]};
        end else if (mm_st == MM_DC_REDO) begin
            dc_d_re    = 1'b1;
            dc_d_raddr = mm_redo_from_multi ? multi_pa[13:3] : mem_pa[13:3];
        end else if (mm_st == MM_MULTI && !is_lcache_addr(multi_ea) && multi_cached && is_mem1_pa(multi_pa)) begin
            dc_d_re    = 1'b1;
            dc_d_raddr = multi_pa[13:3];
        end else if (ex_dc_probe_spec) begin
            dc_d_re    = 1'b1;
            dc_d_raddr = ex_ea_raw[13:3];
        end

        // --- D$ Tag BRAM Port A (priority: scrub > snoop inval > CPU inval > fill commit > dcbz > reads) ---
        dc_t_a_en    = 1'b0;
        dc_t_a_we0   = 1'b0;
        dc_t_a_we1   = 1'b0;
        dc_t_a_addr  = ex_ea_raw[13:5];
        dc_t_a_wdata = 18'd0;
        if (!dc_scrub_done) begin
            dc_t_a_en    = 1'b1;
            dc_t_a_we0   = 1'b1;
            dc_t_a_we1   = 1'b1;
            dc_t_a_addr  = dc_scrub_cnt;
            dc_t_a_wdata = 18'd0;
        end else if (snp_dc_inv_any) begin
            dc_t_a_en    = 1'b1;
            dc_t_a_we0   = snp_dc_inv_w0;
            dc_t_a_we1   = snp_dc_inv_w1;
            dc_t_a_addr  = snp_dc_inv_pa[13:5];
            dc_t_a_wdata = 18'd0;
        end else if (mm_tag_inval_any) begin
            dc_t_a_en    = 1'b1;
            dc_t_a_we0   = mm_tag_inval_w0;
            dc_t_a_we1   = mm_tag_inval_w1;
            dc_t_a_addr  = mm_tag_inval_set;
            dc_t_a_wdata = 18'd0;
        end else if (dc_fill_commit) begin
            dc_t_a_en    = 1'b1;
            dc_t_a_we0   = (dc_fill_way == 1'b0);
            dc_t_a_we1   = (dc_fill_way == 1'b1);
            dc_t_a_addr  = dc_fill_pa[13:5];
            dc_t_a_wdata = {dc_epoch, dc_fill_pa[24:14]};
        end else if (mm_st == MM_DCBZ_ZERO && mm_beat[1:0] == 2'd3) begin
            dc_t_a_en    = 1'b1;
            dc_t_a_we0   = (mm_way == 1'b0);
            dc_t_a_we1   = (mm_way == 1'b1);
            dc_t_a_addr  = mem_pa[13:5];
            dc_t_a_wdata = {dc_epoch, mem_pa[24:14]};
        end else if (mm_st == MM_SPAN_CHK && !mm_beat[0]) begin
            dc_t_a_en    = 1'b1;
            dc_t_a_addr  = mem_span_pa2[8:0];
        end else if (mm_st == MM_SYNC_TAG) begin
            dc_t_a_en    = 1'b1;
            dc_t_a_addr  = sync_set;
        end else if (mm_st == MM_DC_REDO) begin
            dc_t_a_en    = 1'b1;
            dc_t_a_addr  = mm_redo_from_multi ? multi_pa[13:5] : mem_pa[13:5];
        end else if (mm_st == MM_MULTI && !is_lcache_addr(multi_ea) && multi_cached && is_mem1_pa(multi_pa)) begin
            dc_t_a_en    = 1'b1;
            dc_t_a_addr  = multi_pa[13:5];
        end else if (ex_dc_probe_spec) begin
            dc_t_a_en    = 1'b1;
            dc_t_a_addr  = ex_ea_raw[13:5];
        end

        // --- D$ Dirty+Epoch SDP BRAM Port B (always reads in lockstep with Tag BRAM Port A reads) ---
        dc_dirty_re    = 1'b0;
        dc_dirty_raddr = ex_ea_raw[13:5];
        if (mm_st == MM_SPAN_CHK && !mm_beat[0]) begin
            dc_dirty_re    = 1'b1;
            dc_dirty_raddr = mem_span_pa2[8:0];
        end else if (mm_st == MM_SYNC_TAG) begin
            dc_dirty_re    = 1'b1;
            dc_dirty_raddr = sync_set;
        end else if (mm_st == MM_DC_REDO) begin
            dc_dirty_re    = 1'b1;
            dc_dirty_raddr = mm_redo_from_multi ? multi_pa[13:5] : mem_pa[13:5];
        end else if (mm_st == MM_MULTI && !is_lcache_addr(multi_ea) && multi_cached && is_mem1_pa(multi_pa)) begin
            dc_dirty_re    = 1'b1;
            dc_dirty_raddr = multi_pa[13:5];
        end else if (ex_dc_probe_spec) begin
            dc_dirty_re    = 1'b1;
            dc_dirty_raddr = ex_ea_raw[13:5];
        end
    end

    // GK-4b: Direct beat-by-beat write into 8x64 SDP LUTRAM wb_buf_mem (reset-free, 0 extra cycles!)
    wire       wb_evict_wr_en = (mm_st == MM_EVICT_RD || mm_st == MM_FLUSH_RD || mm_st == MM_SYNC_RD) && (mm_beat != 3'd0);
    wire       wb_evict_way   = (mm_st == MM_SYNC_RD) ? sync_way : mm_way;
    wire [1:0] wb_evict_bt    = mm_beat[1:0] - 2'd1;
    always_ff @(posedge clk) begin
        if (wb_evict_wr_en)
            wb_buf_mem[{wb_buf_tail, wb_evict_bt}] <= wb_evict_way ? dc_d_rdata1 : dc_d_rdata0;
    end

    // -------------------------------------------------------------------------
    // 16 KB Locked Cache BRAM Control Mux (EX -> MEM 1-cycle hit + Multi/LC-DMA!)
    // -------------------------------------------------------------------------
    always_comb begin
        logic [31:0] ea_hi;
        logic [15:0] hw_st;
        lc_en    = 1'b0;
        lc_we    = 4'b0000;
        lc_addr  = 12'd0;
        lc_wdata = 32'd0;
        ea_hi    = mem_ea + {29'd0, mem_sz};
        hw_st    = ex_bswap ? bswap16(ex_val_rs[15:0]) : ex_val_rs[15:0];

        if (mm_st == MM_LC_HI) begin
            // Already read on previous cycle; no-op unless storing 2nd word
        end else if (mm_st == MM_IDLE && mem_v && mem_is_lcache && (mem_cls == CLS_LOAD) && mem_is_fp && mem_is_fp64) begin
            // Prefetch 2nd word of lfd / psq_l(W=0) from Locked Cache
            lc_en   = 1'b1;
            lc_addr = ea_hi[13:2];
        end else if (mm_st == MM_LC_WR_LO) begin
            lc_en   = 1'b1;
            lc_addr = mem_ea[13:2];
            if (mem_sz == 3'd1) begin
                lc_wdata = {4{mem_wval[7:0]}};
                case (mem_ea[1:0])
                    2'd0: lc_we = 4'b1000; 2'd1: lc_we = 4'b0100;
                    2'd2: lc_we = 4'b0010; 2'd3: lc_we = 4'b0001;
                endcase
            end else if (mem_sz == 3'd2) begin
                lc_wdata = {mem_wval[15:0], mem_wval[15:0]};
                lc_we    = mem_ea[1] ? 4'b0011 : 4'b1100;
            end else begin
                lc_wdata = mem_wval;
                lc_we    = 4'b1111;
            end
        end else if (mm_st == MM_LC_WR_HI) begin
            lc_en   = 1'b1;
            lc_addr = ea_hi[13:2];
            if (mem_sz == 3'd1) begin
                lc_wdata = {4{mem_hi_word[7:0]}};
                case (ea_hi[1:0])
                    2'd0: lc_we = 4'b1000; 2'd1: lc_we = 4'b0100;
                    2'd2: lc_we = 4'b0010; 2'd3: lc_we = 4'b0001;
                endcase
            end else if (mem_sz == 3'd2) begin
                lc_wdata = {mem_hi_word[15:0], mem_hi_word[15:0]};
                lc_we    = ea_hi[1] ? 4'b0011 : 4'b1100;
            end else begin
                lc_wdata = mem_hi_word;
                lc_we    = 4'b1111;
            end
        end else if (mm_st == MM_MULTI && is_lcache_addr(multi_ea)) begin
            lc_en   = 1'b1;
            lc_addr = multi_ea[13:2];
            if (!multi_is_load) begin
                if (multi_is_dcbz) begin
                    lc_we    = 4'b1111;
                    lc_wdata = 32'd0;
                end else if (multi_is_str) begin
                    lc_wdata = {4{multi_str_byte}};
                    case (multi_ea[1:0])
                        2'd0: lc_we = 4'b1000; 2'd1: lc_we = 4'b0100;
                        2'd2: lc_we = 4'b0010; 2'd3: lc_we = 4'b0001;
                    endcase
                end else begin
                    lc_we    = 4'b1111;
                    lc_wdata = gpr[multi_reg];
                end
            end
        end else if (mm_st == MM_LC_DMA_LD && (bus_owner == BO_DC_UNC) && bus_ready) begin
            lc_en    = 1'b1;
            lc_we    = 4'b1111;
            lc_addr  = lc_dma_lc_off[13:2];
            lc_wdata = bus_rdata;
        end else if (mm_st == MM_LC_DMA_ST_RD) begin
            lc_en   = 1'b1;
            lc_addr = lc_dma_lc_off[13:2];
        end else if (ex_fire && !ex_fp_trap && ex_is_lcache) begin
            if (ex_cls == CLS_LOAD) begin
                lc_en   = 1'b1;
                lc_addr = ex_ea[13:2];
            end else if (ex_cls == CLS_STORE && !(ex_is_fp_mem && ex_is_psq)) begin
                lc_en   = 1'b1;
                lc_addr = ex_ea[13:2];
                if (ex_is_fp_mem) begin
                    lc_we    = 4'b1111;
                    lc_wdata = (ex_opcd == 6'd31 && ex_xo10 == 10'd983) ? fpr_rd_ps0[31:0] :
                               ex_is_fp64 ? fpr_rd_ps0[63:32] : fpr_rd_ps0_f32;
                end else if (ex_mem_sz == 3'd1) begin
                    lc_wdata = {4{ex_val_rs[7:0]}};
                    case (ex_ea[1:0])
                        2'd0: lc_we = 4'b1000; 2'd1: lc_we = 4'b0100;
                        2'd2: lc_we = 4'b0010; 2'd3: lc_we = 4'b0001;
                    endcase
                end else if (ex_mem_sz == 3'd2) begin
                    lc_wdata = {hw_st, hw_st};
                    lc_we    = ex_ea[1] ? 4'b0011 : 4'b1100;
                end else begin
                    lc_wdata = ex_bswap ? bswap32(ex_val_rs) : ex_val_rs;
                    lc_we    = 4'b1111;
                end
            end
        end
    end

    // =========================================================================
    // 11. Reset-Free LUTRAM GPR Write Port (WB Stage + 32-Cycle Reset Clear + Multi)
    // =========================================================================
    logic        gpr_we_all;
    logic [4:0]  gpr_widx_all;
    logic [31:0] gpr_wdata_all;

    logic        mm_multi_gpr_we;
    logic [4:0]  mm_multi_gpr_dst;
    logic [31:0] mm_multi_gpr_val;

    always_comb begin
        if (!rst_clr_done) begin
            gpr_we_all    = 1'b1;
            gpr_widx_all  = rst_clr_cnt;
            gpr_wdata_all = 32'd0;
        end else if (mm_multi_gpr_we) begin
            gpr_we_all    = 1'b1;
            gpr_widx_all  = mm_multi_gpr_dst;
            gpr_wdata_all = mm_multi_gpr_val;
        end else if (wb_gpr_we) begin
            gpr_we_all    = 1'b1;
            gpr_widx_all  = wb_gpr_dst;
            gpr_wdata_all = wb_gpr_val;
        end else begin
            gpr_we_all    = 1'b0;
            gpr_widx_all  = 5'd0;
            gpr_wdata_all = 32'd0;
        end
    end

    always_ff @(posedge clk) begin
        if (gpr_we_all) gpr[gpr_widx_all] <= gpr_wdata_all;
    end

    // =========================================================================
    // 12. Main Sequential Engine (IF / ID / EX / MEM / WB + WB Buffer + Bus Arbiter)
    // =========================================================================
    integer i;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_clr_done <= 1'b0;
            rst_clr_cnt  <= 5'd0;
            r3_sh <= 32'd0; r4_sh <= 32'd0; r5_sh <= 32'd0;

            pc_fetch     <= RESET_PC;
            arch_next_pc <= RESET_PC;
            cr           <= 32'd0;
            xer          <= 32'd0;
            lr           <= 32'd0;
            ctr          <= 32'd0;
            msr          <= 32'h0000_2030; // FP=1, IR=1, DR=1, EE=0
            tb           <= 64'd0;
            tb_div_cnt   <= 4'd0;
            tb_frac_ph   <= 2'd0;
            dec          <= 32'h7FFF_FFFF;
            dec_pending  <= 1'b0;
            srr0         <= 32'd0;
            srr1         <= 32'd0;
            dar          <= 32'd0;
            dsisr        <= 32'd0;
            for (i = 0; i < 4; i = i + 1) begin
                sprg[i]   <= 32'd0;
                ibat_u[i] <= 32'd0; ibat_l[i] <= 32'd0;
                dbat_u[i] <= 32'd0; dbat_l[i] <= 32'd0;
            end
            for (i = 0; i < 8; i = i + 1) gqr[i] <= 32'd0;
            for (i = 0; i < 16; i = i + 1) sr[i] <= 32'd0;
            hid0  <= 32'h0011_C464;
            hid1  <= 32'h8000_0000;
            hid2  <= 32'h6000_0000;
            wpar  <= 32'hCC00_8000;
            l2cr  <= 32'd0;
            dma_u <= 32'd0; dma_l <= 32'd0;
            sdr1  <= 32'd0; ear   <= 32'd0; iabr <= 32'd0; dabr <= 32'd0; ictc <= 32'd0;
            thrm1 <= 32'd0; thrm2 <= 32'd0; thrm3 <= 32'd0;
            mmcr0 <= 32'd0; mmcr1 <= 32'd0;
            pmc1  <= 32'd0; pmc2  <= 32'd0; pmc3 <= 32'd0; pmc4 <= 32'd0; sia <= 32'd0;
            reserve_valid <= 1'b0;
            reserve_addr  <= 32'd0;

            st_fwd_v    <= 1'b0;   st_fwd_pa <= 22'd0; st_fwd_be <= 8'd0; st_fwd_data <= 64'd0;

            snp_hold_wptr <= 2'd0; snp_hold_rptr <= 2'd0; snp_hold_cnt <= 3'd0;
            snp_hold_fifo[0] <= 21'd0; snp_hold_fifo[1] <= 21'd0; snp_hold_fifo[2] <= 21'd0; snp_hold_fifo[3] <= 21'd0;
            icbi_req_v <= 1'b0; icbi_req_pa <= 20'd0;
            snp_chk_v  <= 1'b0; snp_chk_ic_only <= 1'b0; snp_chk_pa <= 20'd0;
            snp_ic_inv_w0 <= 1'b0; snp_ic_inv_w1 <= 1'b0; snp_ic_inv_pa <= 20'd0;
            snp_dc_inv_w0 <= 1'b0; snp_dc_inv_w1 <= 1'b0; snp_dc_inv_pa <= 20'd0;
            mm_tag_inval_w0 <= 1'b0; mm_tag_inval_w1 <= 1'b0; mm_tag_inval_set <= 9'd0;
            ic_victim_inval_pend <= 1'b0;
            ic_lru_we <= 1'b0; ic_lru_waddr <= 9'd0; ic_lru_wdata <= 1'b0;
            dc_lru_we <= 1'b0; dc_lru_waddr <= 9'd0; dc_lru_wdata <= 1'b0;

            for (i = 0; i < 2; i = i + 1) begin
                wb_buf_v[i]        <= 1'b0;
                wb_buf_pa[i]       <= 20'd0;
                wb_buf_inval_l2[i] <= 1'b0;
                wb_buf_is_flush[i] <= 1'b0;
                wb_buf_cancel[i]   <= 1'b0;
            end
            mm_evict_cancel <= 1'b0;
            wb_buf_head   <= 1'b0;
            wb_buf_tail   <= 1'b0;
            wb_buf_cnt    <= 2'd0;
            wb_drain_widx <= 3'd0;

            bus_owner        <= BO_IDLE;
            bus_req          <= 1'b0;
            bus_we           <= 1'b0;
            bus_size         <= 3'd4;
            bus_addr         <= 32'd0;
            bus_cached       <= 1'b1;
            bus_wdata        <= 32'd0;
            wb_burst_valid   <= 1'b0;
            wb_burst_alloc   <= 1'b0;
            wb_burst_cancel  <= 1'b0;
            wb_burst_idx     <= 2'd0;
            wb_burst_pa      <= 20'd0;
            wb_burst_data64  <= 64'd0;
            cache_inval_en   <= 1'b0;
            cache_inval_addr <= 25'd0;
            ic_fill_way <= 1'b0; ic_fill_cancel <= 1'b0; ic_fill_pa <= 32'd0;
            ic_fill_cached <= 1'b0; ic_fill_seen <= 4'd0;
            dc_fill_way <= 1'b0; dc_fill_cancel <= 1'b0; dc_fill_pa <= 32'd0; dc_fill_seen <= 4'd0;

            wgp_wr_en   <= 1'b0; wgp_wr_size <= 3'd4; wgp_wr_data <= 32'd0; wgp_flush <= 1'b0;
            fpr_wr_en <= 1'b0; fpr_wr_mode <= 2'd0; fpr_wr_idx <= 5'd0; fpr_wr_data <= 64'd0;

            irq_drain <= 1'b0;
            if_v <= 1'b0; if_pc <= RESET_PC; if_pa <= 32'd0; if_cached <= 1'b0;
            if_pred_taken <= 1'b0; if_pred_hit <= 1'b0; if_pred_way <= 1'b0; if_pred_cnt <= 2'd0; if_pred_target <= RESET_PC;
            if_skid_v <= 1'b0; if_skid_pc <= RESET_PC; if_skid_insn <= 32'h6000_0000;
            if_skid_pred_taken <= 1'b0; if_skid_pred_hit <= 1'b0; id_pred_way <= 1'b0; if_skid_pred_way <= 1'b0; if_skid_pred_cnt <= 2'd0; if_skid_pred_target <= RESET_PC;
            ic_miss_active <= 1'b0; ic_miss_req <= 1'b0; ic_miss_way <= 1'b0; ic_miss_pc <= RESET_PC;
            ic_miss_pa <= 32'd0; ic_miss_cached <= 1'b0; ic_miss_pred_taken <= 1'b0; ic_miss_pred_hit <= 1'b0; ic_miss_pred_way <= 1'b0; ic_miss_pred_cnt <= 2'd0;
            ic_miss_pred_target <= RESET_PC; ic_miss_flushed <= 1'b0;

            id_v <= 1'b0; id_pc <= RESET_PC; id_insn <= 32'h6000_0000;
            id_pred_taken <= 1'b0; id_pred_hit <= 1'b0; id_pred_cnt <= 2'd0; id_pred_target <= RESET_PC;

            ex_v <= 1'b0; ex_pc <= RESET_PC; ex_insn <= 32'h6000_0000;
            ex_pred_taken <= 1'b0; ex_pred_hit <= 1'b0; ex_pred_way <= 1'b0; ex_pred_cnt <= 2'd0; ex_pred_target <= RESET_PC; ex_cls <= CLS_NOP;
            ex_ra <= 5'd0; ex_rb <= 5'd0; ex_rs <= 5'd0; ex_dst <= 5'd0;
            ex_uses_ra <= 1'b0; ex_ra_is_ra0 <= 1'b0; ex_uses_rb <= 1'b0; ex_uses_rs <= 1'b0;
            ex_gpr_we <= 1'b0; ex_upd_we <= 1'b0;
            ex_is_fp_insn <= 1'b0; ex_is_fp_mem <= 1'b0; ex_is_fp64 <= 1'b0; ex_is_psq <= 1'b0;
            ex_is_lwarx <= 1'b0; ex_is_stwcx <= 1'b0; ex_sign_ext <= 1'b0; ex_bswap <= 1'b0;
            ex_mem_sz <= 3'd4; ex_writes_cr_late <= 1'b0; ex_writes_xer_late <= 1'b0;
            ex_reads_cr <= 1'b0; ex_reads_xer <= 1'b0;
            ex_ra_r <= 32'd0; ex_rb_r <= 32'd0; ex_rs_r <= 32'd0;
            ex_ra_is_zero <= 1'b1;
            ex_fwd_ra_alu <= 1'b0; ex_fwd_ra_ea <= 1'b0;
            ex_fwd_rb_alu <= 1'b0; ex_fwd_rb_ea <= 1'b0;
            ex_fwd_rs_alu <= 1'b0; ex_fwd_rs_ea <= 1'b0;

            mm_st <= MM_IDLE;
            mem_v <= 1'b0; mem_pc <= RESET_PC; mem_insn <= 32'h6000_0000; mem_cls <= CLS_NOP;
            mem_dst <= 5'd0; mem_ra <= 5'd0; mem_gpr_we <= 1'b0; mem_upd_we <= 1'b0;
            mem_alu_res <= 32'd0; mem_ea <= 32'd0; mem_pa <= 32'd0;
            mem_wval <= 32'd0; mem_hi_word <= 32'd0;
            mem_cached <= 1'b0; mem_is_lcache <= 1'b0; mem_is_wgp <= 1'b0; mem_is_mem1_cached <= 1'b0;
            mem_is_fp <= 1'b0; mem_is_fp64 <= 1'b0; mem_is_psq <= 1'b0; mem_is_lwarx <= 1'b0;
            mem_sign_ext <= 1'b0; mem_bswap <= 1'b0; mem_sz <= 3'd4;
            mem_psq_type <= 3'd0; mem_psq_scale <= 6'd0; mem_spans_dw <= 1'b0;
            mem_fast_dc_ld_elig_q <= 1'b0; mem_fast_dc_st_elig_q <= 1'b0; mem_fast_wgp_32_elig_q <= 1'b0;
            mem_fast_dcbst_elig_q <= 1'b0; mem_fast_dcbi_elig_q <= 1'b0;
            mem_idle_always_stall_q <= 1'b0; mem_idle_stall_on_miss_q <= 1'b0;
            mem_mul_hi <= 1'b0; mem_mul_rc <= 1'b0; mem_mul_oe <= 1'b0;
            mem_cache_op <= 3'd0; mem_is_halt <= 1'b0; mem_is_sync <= 1'b0; mem_is_eieio <= 1'b0;
            mem_psq_f0 <= 32'd0; mem_psq_f1 <= 32'd0;

            mm_beat <= 3'd0; mm_way <= 1'b0; mm_evict_pa <= 20'd0; mm_evict_inval_l2 <= 1'b0;
            mm_after_evict <= 2'd0;
            mm_dc_bus_req <= 1'b0; mm_dc_bus_we <= 1'b0; mm_dc_bus_burst <= 1'b0;
            mm_dc_bus_cached <= 1'b0; mm_dc_bus_size <= 3'd4;
            mm_dc_bus_addr <= 32'd0; mm_dc_bus_wdata <= 32'd0;
            mm_redo_from_multi <= 1'b0; mm_split_hi <= 1'b0; mm_split_lo_val <= 32'd0;
            mm_multi_gpr_we <= 1'b0; mm_multi_gpr_dst <= 5'd0; mm_multi_gpr_val <= 32'd0;

            multi_is_load <= 1'b0; multi_is_dcbz <= 1'b0; multi_is_str <= 1'b0;
            multi_reg <= 5'd0; multi_cnt <= 4'd0; multi_ea <= 32'd0; multi_pa <= 32'd0;
            multi_cached <= 1'b0; str_bytes_rem <= 7'd0; str_byte_pos <= 2'd0; str_accum <= 32'd0;

            div_signed <= 1'b0; div_rc <= 1'b0; div_oe <= 1'b0;
            div_neg_q <= 1'b0; div_neg_a <= 1'b0; div_zero <= 1'b0; div_ovf <= 1'b0;
            div_step <= 6'd0; div_dividend <= 32'd0; div_divisor <= 32'd0;
            div_rem <= 32'd0; div_quot <= 32'd0;

            lc_dma_mem_addr <= 32'd0; lc_dma_lc_off <= 14'd0;
            lc_dma_words_rem <= 11'd0; lc_dma_is_load <= 1'b0;
            sync_set <= 9'd0; sync_way <= 1'b0;

            wb_v <= 1'b0; wb_pc <= RESET_PC; wb_insn <= 32'h6000_0000;
            wb_gpr_we <= 1'b0; wb_gpr_dst <= 5'd0; wb_gpr_val <= 32'd0;

            dbg_pc      <= RESET_PC;
            dbg_insn    <= 32'd0;
            dbg_retired <= 1'b0;
            dbg_halted  <= 1'b0;
            dc_dirty_wr_we   <= 2'b00;
            dc_dirty_wr_addr <= 9'd0;
            dc_dirty_wr_data <= 16'd0;
            dc_dirty_grp     <= 64'd0;
        end else begin
            // Default 1-cycle pulse clears
            dbg_retired     <= 1'b0;
            wgp_wr_en       <= 1'b0;
            wgp_flush       <= 1'b0;
            fpr_wr_en       <= 1'b0;
            cache_inval_en  <= 1'b0;
            wb_burst_valid  <= 1'b0;
            wb_burst_cancel <= 1'b0;
            // Hold icbi_req_v only if displaced by simultaneous di_ic_inval_en && dma_snoop_en (zero dropped icbi!)
            if (!(icbi_req_v && di_ic_inval_en && dma_snoop_en))
                icbi_req_v <= 1'b0;
            mm_multi_gpr_we <= 1'b0;
            ic_lru_we       <= 1'b0;
            dc_lru_we       <= 1'b0;
            dc_dirty_wr_we  <= 2'b00;
            snp_ic_inv_w0   <= 1'b0;
            snp_ic_inv_w1   <= 1'b0;
            snp_dc_inv_w0   <= 1'b0;
            snp_dc_inv_w1   <= 1'b0;
            if (ic_scrub_done && !snp_ic_inv_any && ic_victim_inval_pend)
                ic_victim_inval_pend <= 1'b0;
            if (dc_scrub_done && !snp_dc_inv_any && mm_tag_inval_any) begin
                mm_tag_inval_w0 <= 1'b0;
                mm_tag_inval_w1 <= 1'b0;
            end
            if (ic_clear_all)
                ic_victim_inval_pend <= 1'b0;
            if (!mem_stall) st_fwd_v <= 1'b0;

            // Track WB/Multi shadow debug GPRs (zero extra LUTRAM read ports!)
            if (gpr_we_all) begin
                if (gpr_widx_all == 5'd3) r3_sh <= gpr_wdata_all;
                if (gpr_widx_all == 5'd4) r4_sh <= gpr_wdata_all;
                if (gpr_widx_all == 5'd5) r5_sh <= gpr_wdata_all;
            end

            // -----------------------------------------------------------------
            // A. 32-Cycle Post-Reset LUTRAM GPR Clear + Boot PC Latch
            // -----------------------------------------------------------------
            if (!rst_clr_done) begin
                if (rst_clr_cnt == 5'd31) begin
                    rst_clr_done <= 1'b1;
                    if (boot_pc != 32'd0) begin
                        pc_fetch     <= boot_pc;
                        arch_next_pc <= boot_pc;
                        dbg_pc       <= boot_pc;
                    end
                end else begin
                    rst_clr_cnt <= rst_clr_cnt + 5'd1;
                end
            end

            // -----------------------------------------------------------------
            // B. Free-Running Timebase & Decrementer
            // -----------------------------------------------------------------
            if (cpu_enable) begin
                // TB_CLK_DIV==3 is the 135 MHz preset (integer /3 would be 45.0 MHz).
                // Fractional pattern 3,3,4 averages 10/3 clocks per tick = exact 40.5 MHz.
                // 81 MHz /2 and 162 MHz /4 stay exact integer dividers.
                // TB_CLK_DIV==108 is the 108 MHz preset: pattern 3,3,2 averages 8/3 clocks per tick = exact 40.5 MHz.
                if (TB_CLK_DIV == 108) begin
                    if ((tb_frac_ph == 2'd2 && tb_div_cnt >= 4'd1) ||
                        (tb_frac_ph != 2'd2 && tb_div_cnt >= 4'd2)) begin
                        tb_div_cnt <= 4'd0;
                        tb_frac_ph <= (tb_frac_ph == 2'd2) ? 2'd0 : (tb_frac_ph + 2'd1);
                        tb <= tb + 64'd1;
                        if (dec == 32'd0) begin
                            dec         <= 32'hFFFF_FFFF;
                            dec_pending <= 1'b1;
                        end else begin
                            dec <= dec - 32'd1;
                        end
                    end else begin
                        tb_div_cnt <= tb_div_cnt + 4'd1;
                    end
                end else if (TB_CLK_DIV == 3) begin
                    if ((tb_frac_ph == 2'd2 && tb_div_cnt >= 4'd3) ||
                        (tb_frac_ph != 2'd2 && tb_div_cnt >= 4'd2)) begin
                        tb_div_cnt <= 4'd0;
                        tb_frac_ph <= (tb_frac_ph == 2'd2) ? 2'd0 : (tb_frac_ph + 2'd1);
                        tb <= tb + 64'd1;
                        if (dec == 32'd0) begin
                            dec         <= 32'hFFFF_FFFF;
                            dec_pending <= 1'b1;
                        end else begin
                            dec <= dec - 32'd1;
                        end
                    end else begin
                        tb_div_cnt <= tb_div_cnt + 4'd1;
                    end
                end else if (TB_CLK_DIV <= 1 || tb_div_cnt >= 4'(TB_CLK_DIV - 1)) begin
                    tb_div_cnt <= 4'd0;
                    tb <= tb + 64'd1;
                    if (dec == 32'd0) begin
                        dec         <= 32'hFFFF_FFFF;
                        dec_pending <= 1'b1;
                    end else begin
                        dec <= dec - 32'd1;
                    end
                end else begin
                    tb_div_cnt <= tb_div_cnt + 4'd1;
                end
            end

            // -----------------------------------------------------------------
            // C. Coherency Snoop / DI Range Inval / icbi Tag-Check Pipeline
            // -----------------------------------------------------------------
            // 4-entry snoop hold FIFO (never drops dma_snoop_en or icbi on simultaneous Port B collision!)
            begin
                logic snp_push_dma, snp_push_icbi, snp_pop_now;
                snp_push_dma  = di_ic_inval_en && dma_snoop_en && !snp_hold_full;
                snp_push_icbi = icbi_req_v && (di_ic_inval_en || dma_snoop_en || snp_hold_v) && !snp_push_dma && !snp_hold_full;
                snp_pop_now   = !di_ic_inval_en && !dma_snoop_en && snp_hold_v;
                if (snp_push_dma) begin
                    snp_hold_fifo[snp_hold_wptr] <= {1'b0, dma_snoop_addr[24:5]};
                    snp_hold_wptr <= snp_hold_wptr + 2'd1;
                end else if (snp_push_icbi) begin
                    snp_hold_fifo[snp_hold_wptr] <= {1'b1, icbi_req_pa};
                    snp_hold_wptr <= snp_hold_wptr + 2'd1;
                end
                if (snp_pop_now) begin
                    snp_hold_rptr <= snp_hold_rptr + 2'd1;
                end
                case ({(snp_push_dma || snp_push_icbi), snp_pop_now})
                    2'b10:   snp_hold_cnt <= snp_hold_cnt + 3'd1;
                    2'b01:   snp_hold_cnt <= snp_hold_cnt - 3'd1;
                    default: ;
                endcase
            end

            snp_chk_v       <= snp_issue_v;
            snp_chk_ic_only <= snp_issue_ic_only;
            snp_chk_pa      <= snp_issue_pa;

            // cache_inval_all (l2_di_ic_inval_all) invalidates I$/BTB only; WB L1 D$ is snooped 1/cyc via Port B
            if (cache_inval_all) begin
                ic_victim_inval_pend <= 1'b0;
                ic_fill_cancel       <= 1'b1;
            end else begin
                if (snp_chk_v && !ic_clear_all && ic_scrub_done) begin
                    if (ic_t_b_rd0 == {ic_epoch, snp_chk_pa[24:14]}) snp_ic_inv_w0 <= 1'b1;
                    if (ic_t_b_rd1 == {ic_epoch, snp_chk_pa[24:14]}) snp_ic_inv_w1 <= 1'b1;
                    snp_ic_inv_pa <= snp_chk_pa;
                end
                if (bus_owner == BO_IC_MISS && (
                    (snp_issue_v    && (snp_issue_pa  == ic_fill_pa[24:5])) ||
                    (snp_chk_v      && (snp_chk_pa    == ic_fill_pa[24:5])) ||
                    (snp_ic_inv_any && (snp_ic_inv_pa == ic_fill_pa[24:5]))))
                    ic_fill_cancel <= 1'b1;
            end
            // Always process Port B D$ snoops and in-flight D$ fill cancellations (never masked by I$ inval_all!)
            if (snp_chk_v && !snp_chk_ic_only && dc_scrub_done) begin
                if (dc_t_b_rd0 == {dc_epoch, snp_chk_pa[24:14]}) snp_dc_inv_w0 <= 1'b1;
                if (dc_t_b_rd1 == {dc_epoch, snp_chk_pa[24:14]}) snp_dc_inv_w1 <= 1'b1;
                snp_dc_inv_pa <= snp_chk_pa;
                if (reserve_valid && (reserve_addr[24:5] == snp_chk_pa))
                    reserve_valid <= 1'b0;
            end
            if ((bus_owner == BO_DC_MISS || mm_st == MM_DC_COMMIT) && dc_snoop_active_pa(dc_fill_pa[24:5]))
                dc_fill_cancel <= 1'b1;
            // Cancel in-flight dirty victim eviction & queued WB buffer entries superseded by DMA/DI snoops!
            if ((mm_st == MM_EVICT_RD || mm_st == MM_FLUSH_RD || mm_st == MM_SYNC_RD) && dc_snoop_active_pa(mm_evict_pa))
                mm_evict_cancel <= 1'b1;
            for (i = 0; i < 2; i = i + 1) begin
                if (wb_buf_v[i] && dc_snoop_active_pa(wb_buf_pa[i]))
                    wb_buf_cancel[i] <= 1'b1;
            end

            // Track burst beats during active I$ / D$ fills (victim already invalidated at fill launch!)
            if (ic_burst_wr_now) begin
                ic_fill_seen[ic_burst_idx] <= 1'b1;
            end
            if (dc_burst_wr_now) begin
                dc_fill_seen[ic_burst_idx] <= 1'b1;
            end

            // -----------------------------------------------------------------
            // D. Bus Arbiter + 2-Entry Write-Back Eviction Buffer Drain
            // -----------------------------------------------------------------
            begin
                logic wb_push_now, wb_pop_now;
                logic wb_force_drain;
                wb_push_now = 1'b0;
                wb_pop_now  = 1'b0;

                wb_force_drain = wb_buf_full ||
                                 (mm_dc_bus_req && mm_dc_bus_we && !mm_dc_bus_cached) ||
                                 (mm_dc_bus_req && wb_cam_hit(mm_dc_bus_addr[24:5], wb_buf_v[0], wb_buf_pa[0], wb_buf_v[1], wb_buf_pa[1])) ||
                                 (mm_dc_bus_req && !mm_dc_bus_cached && wb_cam_hit(mm_dc_bus_addr[24:5] + 20'd1, wb_buf_v[0], wb_buf_pa[0], wb_buf_v[1], wb_buf_pa[1])) ||
                                 (ic_miss_req   && wb_cam_hit(ic_miss_pa[24:5],     wb_buf_v[0], wb_buf_pa[0], wb_buf_v[1], wb_buf_pa[1])) ||
                                 (mm_st == MM_SYNC_TAG || mm_st == MM_SYNC_CHK || mm_st == MM_SYNC_RD ||
                                  mm_st == MM_SYNC_WAIT || mm_st == MM_LC_DMA_FLUSH);

                case (bus_owner)
                    BO_IDLE: begin
                        if (!wb_buf_empty && (wb_buf_cancel[wb_buf_head] || dc_snoop_active_pa(wb_buf_pa[wb_buf_head]))) begin
                            // Drop superseded WB entry immediately without overwriting fresh DMA/DI data in DDR4!
                            wb_buf_v[wb_buf_head]      <= 1'b0;
                            wb_buf_cancel[wb_buf_head] <= 1'b0;
                            if (wb_buf_inval_l2[wb_buf_head]) begin
                                cache_inval_en   <= 1'b1;
                                cache_inval_addr <= {wb_buf_pa[wb_buf_head], 5'b00000};
                            end
                            wb_buf_head <= ~wb_buf_head;
                            wb_pop_now   = 1'b1;
                        end else if (wb_force_drain && !wb_buf_empty) begin
                            if (!use_wb_burst || wb_burst_ready) begin
                                bus_owner     <= BO_WB;
                                if (use_wb_burst) begin
                                    wb_drain_widx   <= 3'd1;
                                    wb_burst_valid  <= 1'b1;
                                    wb_burst_alloc  <= !wb_buf_inval_l2[wb_buf_head];
                                    wb_burst_cancel <= 1'b0;
                                    wb_burst_idx    <= 2'd0;
                                    wb_burst_pa     <= wb_buf_pa[wb_buf_head];
                                    wb_burst_data64 <= wb_rd_dw;
                                end else begin
                                    wb_drain_widx <= 3'd7;
                                    bus_req       <= 1'b1;
                                    bus_we        <= 1'b1;
                                    bus_size      <= 3'd4;
                                    bus_cached    <= 1'b1;
                                    bus_addr      <= {7'd0, wb_buf_pa[wb_buf_head], 3'd7, 2'b00};
                                    bus_wdata     <= {wb_rd_dw[39:32], wb_rd_dw[47:40], wb_rd_dw[55:48], wb_rd_dw[63:56]};
                                end
                            end
                        end else if (mm_dc_bus_req) begin
                            if (mm_dc_bus_burst) begin
                                bus_owner      <= BO_DC_MISS;
                                dc_fill_way    <= mm_way;
                                dc_fill_pa     <= {mm_dc_bus_addr[31:5], 5'b00000};
                                dc_fill_cancel <= 1'b0;
                                dc_fill_seen   <= 4'd0;
                            end else begin
                                bus_owner      <= BO_DC_UNC;
                            end
                            bus_req    <= 1'b1;
                            bus_we     <= mm_dc_bus_we;
                            bus_size   <= mm_dc_bus_burst ? 3'd4 : mm_dc_bus_size;
                            bus_cached <= mm_dc_bus_cached;
                            bus_addr   <= mm_dc_bus_burst ? {mm_dc_bus_addr[31:5], 5'b00000} : mm_dc_bus_addr;
                            bus_wdata  <= mm_dc_bus_wdata;
                        end else if (ic_miss_req && !ex_flush_fe && !id_static_redir && !irq_drain && !irq_pending) begin
                            bus_owner            <= BO_IC_MISS;
                            ic_fill_way          <= ic_miss_way;
                            ic_fill_pa           <= ic_miss_pa;
                            ic_fill_cached       <= ic_miss_cached;
                            ic_fill_cancel       <= 1'b0;
                            ic_fill_seen         <= 4'd0;
                            ic_victim_inval_pend <= ic_miss_cached && is_mem1_pa(ic_miss_pa);
                            bus_req              <= 1'b1;
                            bus_we               <= 1'b0;
                            bus_size             <= 3'd4;
                            bus_cached           <= ic_miss_cached;
                            bus_addr             <= ic_miss_pa;
                            ic_miss_req          <= 1'b0;
                        end else if (!wb_buf_empty && (!use_wb_burst || wb_burst_ready)) begin
                            bus_owner     <= BO_WB;
                            if (use_wb_burst) begin
                                wb_drain_widx   <= 3'd1;
                                wb_burst_valid  <= 1'b1;
                                wb_burst_alloc  <= !wb_buf_inval_l2[wb_buf_head];
                                wb_burst_cancel <= 1'b0;
                                wb_burst_idx    <= 2'd0;
                                wb_burst_pa     <= wb_buf_pa[wb_buf_head];
                                wb_burst_data64 <= wb_rd_dw;
                            end else begin
                                wb_drain_widx <= 3'd7;
                                bus_req       <= 1'b1;
                                bus_we        <= 1'b1;
                                bus_size      <= 3'd4;
                                bus_cached    <= 1'b1;
                                bus_addr      <= {7'd0, wb_buf_pa[wb_buf_head], 3'd7, 2'b00};
                                bus_wdata     <= {wb_rd_dw[39:32], wb_rd_dw[47:40], wb_rd_dw[55:48], wb_rd_dw[63:56]};
                            end
                        end
                    end

                    BO_WB: begin
                        if (use_wb_burst) begin
                            if (wb_buf_cancel[wb_buf_head] || dc_snoop_active_pa(wb_buf_pa[wb_buf_head])) begin
                                wb_burst_valid  <= 1'b1;
                                wb_burst_cancel <= 1'b1;
                                wb_burst_idx    <= 2'd3;
                                wb_burst_pa     <= wb_buf_pa[wb_buf_head];
                                bus_owner       <= BO_IDLE;
                                wb_buf_v[wb_buf_head]      <= 1'b0;
                                wb_buf_cancel[wb_buf_head] <= 1'b0;
                                if (wb_buf_inval_l2[wb_buf_head]) begin
                                    cache_inval_en   <= 1'b1;
                                    cache_inval_addr <= {wb_buf_pa[wb_buf_head], 5'b00000};
                                end
                                wb_buf_head <= ~wb_buf_head;
                                wb_pop_now   = 1'b1;
                            end else begin
                                wb_burst_valid  <= 1'b1;
                                wb_burst_alloc  <= !wb_buf_inval_l2[wb_buf_head];
                                wb_burst_cancel <= 1'b0;
                                wb_burst_idx    <= wb_drain_widx[1:0];
                                wb_burst_pa     <= wb_buf_pa[wb_buf_head];
                                wb_burst_data64 <= wb_rd_dw;
                                if (wb_drain_widx[1:0] == 2'd3) begin
                                    bus_owner <= BO_IDLE;
                                    wb_buf_v[wb_buf_head]      <= 1'b0;
                                    wb_buf_cancel[wb_buf_head] <= 1'b0;
                                    if (wb_buf_inval_l2[wb_buf_head]) begin
                                        cache_inval_en   <= 1'b1;
                                        cache_inval_addr <= {wb_buf_pa[wb_buf_head], 5'b00000};
                                    end
                                    wb_buf_head <= ~wb_buf_head;
                                    wb_pop_now   = 1'b1;
                                end else begin
                                    wb_drain_widx <= wb_drain_widx + 3'd1;
                                end
                            end
                        end else if (bus_ready) begin
                            if (wb_drain_widx == 3'd0 || wb_buf_cancel[wb_buf_head] || dc_snoop_active_pa(wb_buf_pa[wb_buf_head])) begin
                                bus_req   <= 1'b0;
                                bus_owner <= BO_IDLE;
                                wb_buf_v[wb_buf_head]      <= 1'b0;
                                wb_buf_cancel[wb_buf_head] <= 1'b0;
                                if (wb_buf_inval_l2[wb_buf_head]) begin
                                    cache_inval_en   <= 1'b1;
                                    cache_inval_addr <= {wb_buf_pa[wb_buf_head], 5'b00000};
                                end
                                wb_buf_head <= ~wb_buf_head;
                                wb_pop_now   = 1'b1;
                            end else begin
                                wb_drain_widx <= wb_nx_w;
                                bus_req       <= 1'b1;
                                bus_we        <= 1'b1;
                                bus_size      <= 3'd4;
                                bus_cached    <= 1'b1;
                                bus_addr      <= {7'd0, wb_buf_pa[wb_buf_head], wb_nx_w, 2'b00};
                                bus_wdata     <= wb_nx_w[0]
                                                 ? {wb_rd_dw[39:32], wb_rd_dw[47:40], wb_rd_dw[55:48], wb_rd_dw[63:56]}
                                                 : {wb_rd_dw[7:0],   wb_rd_dw[15:8],  wb_rd_dw[23:16], wb_rd_dw[31:24]};
                            end
                        end
                    end

                    BO_IC_MISS: begin
                        if (bus_ready) begin
                            bus_req   <= 1'b0;
                            bus_owner <= BO_IDLE;
                            if (ic_fill_commit) begin
                                ic_lru_we    <= 1'b1;
                                ic_lru_waddr <= ic_fill_pa[13:5];
                                ic_lru_wdata <= ~ic_fill_way;
                            end
                            ic_miss_active <= 1'b0;
                            if (!ic_miss_flushed && !ex_flush_fe && !id_static_redir && !irq_drain && !irq_pending) begin
                                logic ic_rdata_stale;
                                ic_rdata_stale = ic_fill_cancel || cache_inval_all || ic_clear_all ||
                                                 (ic_fill_cached && is_mem1_pa(ic_fill_pa) && (ic_fill_seen != 4'b1111)) ||
                                                 (snp_issue_v    && (snp_issue_pa  == ic_fill_pa[24:5])) ||
                                                 (snp_chk_v      && (snp_chk_pa    == ic_fill_pa[24:5])) ||
                                                 (snp_ic_inv_any && (snp_ic_inv_pa == ic_fill_pa[24:5])) ||
                                                 (dma_snoop_en   && (dma_snoop_addr[24:5] == ic_fill_pa[24:5])) ||
                                                 (di_ic_inval_en && (di_ic_inval_addr     == ic_fill_pa[24:5]));
                                if (ic_rdata_stale) begin
                                    // Snoop/DI/icbi invalidated in-flight I$ fill -> re-fetch fresh instruction!
                                    pc_fetch <= ic_miss_pc;
                                end else begin
                                    if (!fe_blocked) begin
                                        id_v           <= 1'b1;
                                        id_pc          <= ic_miss_pc;
                                        id_insn        <= bus_rdata;
                                        id_pred_taken  <= ic_miss_pred_taken;
                                        id_pred_hit    <= ic_miss_pred_hit;
                                        id_pred_way    <= ic_miss_pred_way;
                                        id_pred_cnt    <= ic_miss_pred_cnt;
                                        id_pred_target <= ic_miss_pred_target;
                                    end else begin
                                        if_skid_v      <= 1'b1;
                                    end
                                    pc_fetch <= ic_miss_pred_taken ? ic_miss_pred_target : (ic_miss_pc + 32'd4);
                                end
                            end
                            ic_miss_flushed <= 1'b0;
                        end
                    end

                    BO_DC_MISS: begin
                        if (bus_ready) begin
                            bus_req       <= 1'b0;
                            mm_dc_bus_req <= 1'b0;
                            bus_owner     <= BO_IDLE;
                            if (dc_fill_commit) begin
                                dc_dirty_wr_we   <= dc_fill_way ? 2'b10 : 2'b01;
                                dc_dirty_wr_addr <= dc_fill_pa[13:5];
                                dc_dirty_wr_data <= 16'd0;
                                dc_lru_we    <= 1'b1;
                                dc_lru_waddr <= dc_fill_pa[13:5];
                                dc_lru_wdata <= ~dc_fill_way;
                            end
                        end
                    end

                    BO_DC_UNC: begin
                        if (bus_ready) begin
                            bus_req       <= 1'b0;
                            mm_dc_bus_req <= 1'b0;
                            bus_owner     <= BO_IDLE;
                        end
                    end

                    default: bus_owner <= BO_IDLE;
                endcase

                // =============================================================
                // E. Stage 5: WB (Architectural Commit & dbg_retired!)
                // =============================================================
                if (wb_v) begin
                    dbg_retired <= 1'b1;
                    dbg_pc      <= wb_pc;
                    dbg_insn    <= wb_insn;
                end
                wb_v      <= 1'b0;
                wb_gpr_we <= 1'b0;

                // Apply FPU CR1 writeback from pipelined PS/FP32 FMA (if rc=1)
                if (fpu_async_cr_apply) begin
                    cr[31 - 4*fpu_resp_cr_field -: 4] <= fpu_resp_cr_val;
                end

                // =============================================================
                // F. Stage 4: MEM (1-Cycle Fast Path + Slow Micro-FSM)
                // =============================================================
                case (mm_st)
                    MM_IDLE: begin
                        if (mem_v) begin
                            case (mem_cls)
                                CLS_NOP, CLS_BR, CLS_FPU_PIPE, CLS_FPU_FAST_MV, CLS_FPU_FAST_CMP, CLS_FPU_ASYNC: begin
                                    wb_v    <= 1'b1;
                                    wb_pc   <= mem_pc;
                                    wb_insn <= mem_insn;
                                end

                                CLS_ALU: begin
                                    wb_v       <= 1'b1;
                                    wb_pc      <= mem_pc;
                                    wb_insn    <= mem_insn;
                                    wb_gpr_we  <= mem_gpr_we;
                                    wb_gpr_dst <= mem_dst;
                                    wb_gpr_val <= mem_alu_res;
                                end

                                CLS_MUL: begin
                                    wb_v       <= 1'b1;
                                    wb_pc      <= mem_pc;
                                    wb_insn    <= mem_insn;
                                    wb_gpr_we  <= 1'b1;
                                    wb_gpr_dst <= mem_dst;
                                    wb_gpr_val <= mul_res32;
                                    if (mem_mul_oe) begin
                                        xer[30] <= mul_ov;
                                        if (mul_ov) xer[31] <= 1'b1;
                                    end
                                    if (mem_mul_rc)
                                        cr[31:28] <= calc_cr0(mul_res32, xer[31] | (mem_mul_oe & mul_ov));
                                end

                                CLS_LOAD: begin
                                    if (mem_is_lwarx) begin
                                        reserve_valid <= 1'b1;
                                        reserve_addr  <= mem_pa;
                                    end
                                    if (mem_is_lcache) begin
                                        if (mem_is_fp && mem_is_fp64) begin
                                            mem_hi_word <= mem_ld_raw32;
                                            mm_st       <= MM_LC_HI;
                                        end else if (mem_is_fp && mem_is_psq && mem_psq_type != 3'd0) begin
                                            mem_alu_res <= mem_ld_raw32;
                                            mm_beat     <= 3'd1;
                                            mm_st       <= MM_PSQ_DEQ;
                                        end else if (mem_is_fp) begin
                                            fpr_wr_en   <= 1'b1;
                                            fpr_wr_idx  <= mem_dst;
                                            fpr_wr_mode <= mem_is_psq ? 2'd2 : 2'd0;
                                            fpr_wr_data <= mem_is_psq ? {mem_ld_raw32, 32'h3F80_0000} : {32'd0, mem_ld_raw32};
                                            wb_v        <= 1'b1;
                                            wb_pc       <= mem_pc;
                                            wb_insn     <= mem_insn;
                                            wb_gpr_we   <= mem_upd_we;
                                            wb_gpr_dst  <= mem_ra;
                                            wb_gpr_val  <= mem_ea;
                                        end else if (mem_upd_we) begin
                                            // Integer load-with-update: write rA in WB now, then rD in MM_UPD_WB
                                            wb_v       <= 1'b0;
                                            wb_gpr_we  <= 1'b1;
                                            wb_gpr_dst <= mem_ra;
                                            wb_gpr_val <= mem_ea;
                                            mem_alu_res<= mem_ld_fmt32;
                                            mm_st      <= MM_UPD_WB;
                                        end else begin
                                            wb_v       <= 1'b1;
                                            wb_pc      <= mem_pc;
                                            wb_insn    <= mem_insn;
                                            wb_gpr_we  <= 1'b1;
                                            wb_gpr_dst <= mem_dst;
                                            wb_gpr_val <= mem_ld_fmt32;
                                        end
                                    end else if (mem_is_mem1_cached && !mem_spans_dw && !(mem_is_fp && mem_is_fp64 && !mem_fast_fp64_ld)) begin
                                        if (mem_dc_hit) begin
                                            dc_lru_we    <= 1'b1;
                                            dc_lru_waddr <= mem_pa[13:5];
                                            dc_lru_wdata <= ~mem_hit_way;
                                            if (mem_fast_fp64_ld) begin
                                                logic [31:0] w0, w1;
                                                w0 = {mem_dc_dw64[7:0],   mem_dc_dw64[15:8],  mem_dc_dw64[23:16], mem_dc_dw64[31:24]};
                                                w1 = {mem_dc_dw64[39:32], mem_dc_dw64[47:40], mem_dc_dw64[55:48], mem_dc_dw64[63:56]};
                                                fpr_wr_en   <= 1'b1;
                                                fpr_wr_idx  <= mem_dst;
                                                fpr_wr_mode <= mem_is_psq ? 2'd2 : 2'd1;
                                                fpr_wr_data <= {w0, w1};
                                                wb_v        <= 1'b1;
                                                wb_pc       <= mem_pc;
                                                wb_insn     <= mem_insn;
                                                wb_gpr_we   <= mem_upd_we;
                                                wb_gpr_dst  <= mem_ra;
                                                wb_gpr_val  <= mem_ea;
                                            end else if (mem_is_fp && mem_is_psq && mem_psq_type != 3'd0) begin
                                                mem_alu_res <= mem_ld_raw32;
                                                mm_beat     <= 3'd1;
                                                mm_st       <= MM_PSQ_DEQ;
                                            end else if (mem_is_fp) begin
                                                fpr_wr_en   <= 1'b1;
                                                fpr_wr_idx  <= mem_dst;
                                                fpr_wr_mode <= mem_is_psq ? 2'd2 : 2'd0;
                                                fpr_wr_data <= mem_is_psq ? {mem_ld_raw32, 32'h3F80_0000} : {32'd0, mem_ld_raw32};
                                                wb_v        <= 1'b1;
                                                wb_pc       <= mem_pc;
                                                wb_insn     <= mem_insn;
                                                wb_gpr_we   <= mem_upd_we;
                                                wb_gpr_dst  <= mem_ra;
                                                wb_gpr_val  <= mem_ea;
                                            end else if (mem_upd_we) begin
                                                wb_v       <= 1'b0;
                                                wb_gpr_we  <= 1'b1;
                                                wb_gpr_dst <= mem_ra;
                                                wb_gpr_val <= mem_ea;
                                                mem_alu_res<= mem_ld_fmt32;
                                                mm_st      <= MM_UPD_WB;
                                            end else begin
                                                wb_v       <= 1'b1;
                                                wb_pc      <= mem_pc;
                                                wb_insn    <= mem_insn;
                                                wb_gpr_we  <= 1'b1;
                                                wb_gpr_dst <= mem_dst;
                                                wb_gpr_val <= mem_ld_fmt32;
                                            end
                                        end else begin
                                            // L1 D$ Miss -> choose victim way; evict if dirty, else fill!
                                            logic vway, vdirty;
                                            logic [10:0] vtag;
                                            vway   = !dc_a_v0 ? 1'b0 :
                                                     (!dc_a_v1 ? 1'b1 : dc_lru_val);
                                            vdirty = vway ? (dc_a_v1 && dc_d_dirty1)
                                                          : (dc_a_v0 && dc_d_dirty0);
                                            vtag   = vway ? dc_t_a_rd1[10:0] : dc_t_a_rd0[10:0];
                                            mm_way             <= vway;
                                            mm_redo_from_multi <= 1'b0;
                                            if (vdirty) begin
                                                mm_evict_pa       <= {vtag, mem_pa[13:5]};
                                                mm_evict_inval_l2 <= 1'b0;
                                                mm_after_evict    <= 2'd0;
                                                mm_beat           <= 3'd0;
                                                mm_st             <= MM_EVICT_RD;
                                            end else begin
                                                mm_tag_inval_w0  <= (vway == 1'b0);
                                                mm_tag_inval_w1  <= (vway == 1'b1);
                                                mm_tag_inval_set <= mem_pa[13:5];
                                                mm_dc_bus_req    <= 1'b1;
                                                mm_dc_bus_we     <= 1'b0;
                                                mm_dc_bus_burst  <= 1'b1;
                                                mm_dc_bus_cached <= 1'b1;
                                                mm_dc_bus_size   <= mem_sz;
                                                mm_dc_bus_addr   <= mem_pa;
                                                mm_st            <= MM_DC_FILL;
                                            end
                                        end
                                    end else begin
                                        // Uncached / MMIO / EFB / Split 64-bit / Spanning-DW Load
                                        if (mem_is_mem1_cached && mem_dc_hit && !mem_spans_dw) begin
                                            // Cached 2-element lfd / psq_l(W=0) that isn't 8B aligned or is quantized:
                                            // Element 0 already hit L1 D$ right here! Preserve original mem_ea for update!
                                            dc_lru_we    <= 1'b1;
                                            dc_lru_waddr <= mem_pa[13:5];
                                            dc_lru_wdata <= ~mem_hit_way;
                                            mem_hi_word          <= mem_ld_raw32;
                                            mem_pa               <= mem_pa + {29'd0, mem_sz};
                                            mm_split_hi          <= 1'b1;
                                            mm_redo_from_multi   <= 1'b0;
                                            mm_st                <= MM_DC_REDO;
                                        end else if (mem_is_mem1_cached && !mem_spans_dw && !mem_dc_hit) begin
                                            // Missed on element 0 of cached 2-element lfd / psq_l -> fill line!
                                            logic vway, vdirty;
                                            logic [10:0] vtag;
                                            vway   = !dc_a_v0 ? 1'b0 :
                                                     (!dc_a_v1 ? 1'b1 : dc_lru_val);
                                            vdirty = vway ? (dc_a_v1 && dc_d_dirty1)
                                                          : (dc_a_v0 && dc_d_dirty0);
                                            vtag   = vway ? dc_t_a_rd1[10:0] : dc_t_a_rd0[10:0];
                                            mm_way             <= vway;
                                            mm_redo_from_multi <= 1'b0;
                                            if (vdirty) begin
                                                mm_evict_pa       <= {vtag, mem_pa[13:5]};
                                                mm_evict_inval_l2 <= 1'b0;
                                                mm_after_evict    <= 2'd0;
                                                mm_beat           <= 3'd0;
                                                mm_st             <= MM_EVICT_RD;
                                            end else begin
                                                mm_tag_inval_w0  <= (vway == 1'b0);
                                                mm_tag_inval_w1  <= (vway == 1'b1);
                                                mm_tag_inval_set <= mem_pa[13:5];
                                                mm_dc_bus_req    <= 1'b1;
                                                mm_dc_bus_we     <= 1'b0;
                                                mm_dc_bus_burst  <= 1'b1;
                                                mm_dc_bus_cached <= 1'b1;
                                                mm_dc_bus_size   <= mem_sz;
                                                mm_dc_bus_addr   <= mem_pa;
                                                mm_st            <= MM_DC_FILL;
                                            end
                                        end else begin
                                            // True uncached / MMIO / EFB / spans_dw load: flush dirty WB L1 D$ line(s) first!
                                            if ((mem_is_mem1_cached && mem_spans_dw) && (unc_st_dirty0 || unc_st_dirty1)) begin
                                                mm_way            <= unc_st_dirty1;
                                                mm_evict_pa       <= mem_pa[24:5];
                                                mm_evict_inval_l2 <= 1'b0;
                                                mm_after_evict    <= 2'd3;
                                                mm_split_hi       <= 1'b0;
                                                mm_beat           <= 3'd0;
                                                mm_st             <= MM_EVICT_RD;
                                            end else if ((mem_is_mem1_cached && mem_spans_dw) && mem_span_cross) begin
                                                mm_split_hi <= 1'b1;
                                                mm_beat     <= 3'd0;
                                                mm_st       <= MM_SPAN_CHK;
                                            end else begin
                                                mm_dc_bus_req    <= 1'b1;
                                                mm_dc_bus_we     <= 1'b0;
                                                mm_dc_bus_burst  <= 1'b0;
                                                mm_dc_bus_cached <= 1'b0;
                                                mm_dc_bus_size   <= mem_sz;
                                                mm_dc_bus_addr   <= mem_pa;
                                                mm_st            <= MM_BUS_WAIT;
                                            end
                                        end
                                    end
                                end

                                CLS_STORE: begin
                                    if (mem_is_fp && mem_is_psq && mem_psq_type != 3'd0) begin
                                        // Quantize in dedicated stage using 1x shared gqr_quant
                                        mm_beat <= 3'd0;
                                        mm_st   <= MM_PSQ_QUANT;
                                    end else if (mem_is_wgp) begin
                                        if (mem_fast_wgp_32_elig_q && wgp_wr_ready) begin
                                            // B9-6: Zero-bubble 1-cycle 32-bit WGP store!
                                            wgp_wr_en   <= 1'b1;
                                            wgp_wr_size <= mem_sz;
                                            wgp_wr_data <= mem_wval;
                                            wb_v        <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                            wb_gpr_we   <= mem_upd_we; wb_gpr_dst <= mem_ra; wb_gpr_val <= mem_ea;
                                            mem_v       <= 1'b0;
                                        end else if (mem_is_fp && mem_is_fp64 && wgp_wr_ready) begin
                                            // B9-6: Issue word 0 immediately in MM_IDLE -> 2-cycle 64-bit WGP store!
                                            wgp_wr_en   <= 1'b1;
                                            wgp_wr_size <= mem_sz;
                                            wgp_wr_data <= mem_wval;
                                            mem_is_fp64 <= 1'b0;
                                            mem_wval    <= mem_hi_word;
                                            mm_st       <= MM_WGP_WAIT;
                                        end else begin
                                            mm_st <= MM_WGP_WAIT;
                                        end
                                    end else if (mem_is_lcache) begin
                                        if (mem_is_fp && mem_is_psq) begin
                                            mm_st <= MM_LC_WR_LO;
                                        end else if (mem_is_fp && mem_is_fp64) begin
                                            mm_st <= MM_LC_WR_HI;
                                        end else begin
                                            wb_v       <= 1'b1;
                                            wb_pc      <= mem_pc;
                                            wb_insn    <= mem_insn;
                                            wb_gpr_we  <= mem_upd_we;
                                            wb_gpr_dst <= mem_ra;
                                            wb_gpr_val <= mem_ea;
                                        end
                                    end else if (mem_is_mem1_cached && !mem_spans_dw && !(mem_is_fp && mem_is_fp64 && !mem_fast_fp64_st)) begin
                                        if (mem_dc_hit) begin
                                            // 1-CYCLE WRITE-BACK L1 D$ STORE HIT (Zero HP0 stall!)
                                            dc_dirty_wr_we           <= mem_hit_way ? 2'b10 : 2'b01;
                                            dc_dirty_wr_addr         <= mem_pa[13:5];
                                            dc_dirty_wr_data         <= {dc_epoch, 1'b1, dc_epoch, 1'b1};
                                            dc_dirty_grp[mem_pa[13:8]] <= 1'b1;
                                            dc_lru_we    <= 1'b1;
                                            dc_lru_waddr <= mem_pa[13:5];
                                            dc_lru_wdata <= ~mem_hit_way;
                                            st_fwd_v    <= 1'b1;
                                            st_fwd_pa   <= mem_pa[24:3];
                                            st_fwd_be   <= mem_fast_fp64_st ? 8'hFF       : st_pack_32[71:64];
                                            st_fwd_data <= mem_fast_fp64_st ? st_pack_64_d : st_pack_32[63:0];
                                            wb_v        <= 1'b1;
                                            wb_pc       <= mem_pc;
                                            wb_insn     <= mem_insn;
                                            wb_gpr_we   <= mem_upd_we;
                                            wb_gpr_dst  <= mem_ra;
                                            wb_gpr_val  <= mem_ea;
                                        end else begin
                                            // Write-Allocate Miss -> evict dirty victim to WB buffer, fill 32B line, then redo store!
                                            logic vway, vdirty;
                                            logic [10:0] vtag;
                                            vway   = !dc_a_v0 ? 1'b0 :
                                                     (!dc_a_v1 ? 1'b1 : dc_lru_val);
                                            vdirty = vway ? (dc_a_v1 && dc_d_dirty1)
                                                          : (dc_a_v0 && dc_d_dirty0);
                                            vtag   = vway ? dc_t_a_rd1[10:0] : dc_t_a_rd0[10:0];
                                            mm_way             <= vway;
                                            mm_redo_from_multi <= 1'b0;
                                            if (vdirty) begin
                                                mm_evict_pa       <= {vtag, mem_pa[13:5]};
                                                mm_evict_inval_l2 <= 1'b0;
                                                mm_after_evict    <= 2'd0;
                                                mm_beat           <= 3'd0;
                                                mm_st             <= MM_EVICT_RD;
                                            end else begin
                                                mm_tag_inval_w0  <= (vway == 1'b0);
                                                mm_tag_inval_w1  <= (vway == 1'b1);
                                                mm_tag_inval_set <= mem_pa[13:5];
                                                mm_dc_bus_req    <= 1'b1;
                                                mm_dc_bus_we     <= 1'b0;
                                                mm_dc_bus_burst  <= 1'b1;
                                                mm_dc_bus_cached <= 1'b1;
                                                mm_dc_bus_size   <= 3'd4;
                                                mm_dc_bus_addr   <= mem_pa;
                                                mm_st            <= MM_DC_FILL;
                                            end
                                        end
                                    end else if (mem_is_mem1_cached && !mem_spans_dw && mem_is_fp && mem_is_fp64) begin
                                        // Cached 2-element stfd / psq_st(W=0) split into element 0 + element 1 through L1 D$!
                                        if (mem_dc_hit) begin
                                            // Element 0 written into L1 D$ combinationally by mem_split_dc_st0 right now!
                                            dc_dirty_wr_we           <= mem_hit_way ? 2'b10 : 2'b01;
                                            dc_dirty_wr_addr         <= mem_pa[13:5];
                                            dc_dirty_wr_data         <= {dc_epoch, 1'b1, dc_epoch, 1'b1};
                                            dc_dirty_grp[mem_pa[13:8]] <= 1'b1;
                                            dc_lru_we    <= 1'b1;
                                            dc_lru_waddr <= mem_pa[13:5];
                                            dc_lru_wdata <= ~mem_hit_way;
                                            st_fwd_v    <= 1'b1;
                                            st_fwd_pa   <= mem_pa[24:3];
                                            st_fwd_be   <= st_pack_32[71:64];
                                            st_fwd_data <= st_pack_32[63:0];
                                            // Advance to element 1 (preserve original mem_ea for update!)
                                            mem_pa             <= mem_pa + {29'd0, mem_sz};
                                            mem_wval           <= mem_hi_word;
                                            mm_split_hi        <= 1'b1;
                                            mm_redo_from_multi <= 1'b0;
                                            mm_st              <= MM_DC_REDO;
                                        end else begin
                                            logic vway, vdirty;
                                            logic [10:0] vtag;
                                            vway   = !dc_a_v0 ? 1'b0 :
                                                     (!dc_a_v1 ? 1'b1 : dc_lru_val);
                                            vdirty = vway ? (dc_a_v1 && dc_d_dirty1)
                                                          : (dc_a_v0 && dc_d_dirty0);
                                            vtag   = vway ? dc_t_a_rd1[10:0] : dc_t_a_rd0[10:0];
                                            mm_way             <= vway;
                                            mm_redo_from_multi <= 1'b0;
                                            if (vdirty) begin
                                                mm_evict_pa       <= {vtag, mem_pa[13:5]};
                                                mm_evict_inval_l2 <= 1'b0;
                                                mm_after_evict    <= 2'd0;
                                                mm_beat           <= 3'd0;
                                                mm_st             <= MM_EVICT_RD;
                                            end else begin
                                                mm_tag_inval_w0  <= (vway == 1'b0);
                                                mm_tag_inval_w1  <= (vway == 1'b1);
                                                mm_tag_inval_set <= mem_pa[13:5];
                                                mm_dc_bus_req    <= 1'b1;
                                                mm_dc_bus_we     <= 1'b0;
                                                mm_dc_bus_burst  <= 1'b1;
                                                mm_dc_bus_cached <= 1'b1;
                                                mm_dc_bus_size   <= 3'd4;
                                                mm_dc_bus_addr   <= mem_pa;
                                                mm_st            <= MM_DC_FILL;
                                            end
                                        end
                                    end else begin
                                        // Uncached / MMIO / EFB / spans_dw store: NEVER discard dirty L1 D$ line without writeback!
                                        if (unc_st_dirty0 || unc_st_dirty1) begin
                                            mm_way            <= unc_st_dirty1;
                                            mm_evict_pa       <= mem_pa[24:5];
                                            mm_evict_inval_l2 <= 1'b0;
                                            mm_after_evict    <= 2'd3;
                                            mm_split_hi       <= 1'b0;
                                            mm_beat           <= 3'd0;
                                            mm_st             <= MM_EVICT_RD;
                                        end else begin
                                            if (unc_st_hit_w0 || unc_st_hit_w1) begin
                                                mm_tag_inval_w0  <= unc_st_hit_w0;
                                                mm_tag_inval_w1  <= unc_st_hit_w1;
                                                mm_tag_inval_set <= mem_pa[13:5];
                                            end
                                            if (is_mem1_pa(mem_pa) && (mem_spans_dw || (mem_is_fp && mem_is_fp64)) && mem_span_cross) begin
                                                mm_split_hi <= 1'b1;
                                                mm_beat     <= 3'd0;
                                                mm_st       <= MM_SPAN_CHK;
                                            end else begin
                                                mm_dc_bus_req    <= 1'b1;
                                                mm_dc_bus_we     <= 1'b1;
                                                mm_dc_bus_burst  <= 1'b0;
                                                mm_dc_bus_cached <= 1'b0;
                                                mm_dc_bus_size   <= mem_sz;
                                                mm_dc_bus_addr   <= mem_pa;
                                                mm_dc_bus_wdata  <= mem_wval;
                                                mm_st            <= MM_BUS_WAIT;
                                            end
                                        end
                                    end
                                end

                                CLS_CACHE: begin
                                    case (mem_cache_op)
                                        3'd0: begin // dcbst
                                            if (mem_is_mem1_cached && mem_cache_hit_dirty) begin
                                                mm_way            <= mem_hit_way;
                                                mm_evict_pa       <= mem_pa[24:5];
                                                mm_evict_inval_l2 <= 1'b0;
                                                mm_beat           <= 3'd0;
                                                mm_st             <= MM_FLUSH_RD;
                                            end else begin
                                                wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                                mem_v <= 1'b0;
                                            end
                                        end
                                        3'd1: begin // dcbf: write back dirty BEFORE invalidate!
                                            if (mem_is_mem1_cached && mem_cache_hit_dirty) begin
                                                mm_way            <= mem_hit_way;
                                                mm_evict_pa       <= mem_pa[24:5];
                                                mm_evict_inval_l2 <= 1'b1; // BO_WB pulses cache_inval_en after 8 words!
                                                mm_beat           <= 3'd0;
                                                mm_st             <= MM_FLUSH_RD;
                                            end else begin
                                                if (mem_is_mem1_cached && mem_dc_hit) begin
                                                    mm_tag_inval_w0  <= mem_hit_w0;
                                                    mm_tag_inval_w1  <= mem_hit_w1;
                                                    mm_tag_inval_set <= mem_pa[13:5];
                                                end
                                                if (wb_inval_l2_busy || wb_cam_hit(mem_pa[24:5], wb_buf_v[0], wb_buf_pa[0], wb_buf_v[1], wb_buf_pa[1])) begin
                                                    mm_st <= MM_SYNC_WAIT;
                                                end else begin
                                                    cache_inval_en   <= 1'b1;
                                                    cache_inval_addr <= mem_pa[24:0];
                                                    wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                                    mem_v <= 1'b0;
                                                end
                                            end
                                        end
                                        3'd2: begin // dcbi: invalidate WITHOUT writing back dirty data!
                                            if (mem_is_mem1_cached && mem_dc_hit) begin
                                                mm_tag_inval_w0  <= mem_hit_w0;
                                                mm_tag_inval_w1  <= mem_hit_w1;
                                                mm_tag_inval_set <= mem_pa[13:5];
                                            end
                                            if (wb_inval_l2_busy || wb_cam_hit(mem_pa[24:5], wb_buf_v[0], wb_buf_pa[0], wb_buf_v[1], wb_buf_pa[1])) begin
                                                mm_st <= MM_SYNC_WAIT;
                                            end else begin
                                                cache_inval_en   <= 1'b1;
                                                cache_inval_addr <= mem_pa[24:0];
                                                wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                                mem_v <= 1'b0;
                                            end
                                        end
                                        3'd3: begin // dcbz / dcbz_l
                                            if (mem_is_lcache) begin
                                                multi_is_load <= 1'b0;
                                                multi_is_dcbz <= 1'b1;
                                                multi_is_str  <= 1'b0;
                                                multi_cnt     <= 4'd8;
                                                multi_ea      <= mem_ea;
                                                multi_pa      <= mem_pa;
                                                multi_cached  <= 1'b0;
                                                mm_st         <= MM_MULTI;
                                            end else if (mem_is_mem1_cached) begin
                                                if (wb_cam_hit(mem_pa[24:5], wb_buf_v[0], wb_buf_pa[0], wb_buf_v[1], wb_buf_pa[1])) begin
                                                    // Wait for older dirty eviction of same line to drain before dcbz allocates zeros
                                                    mm_st <= MM_DC_REDO;
                                                end else
                                                // Allocate/overwrite 32B line with zeros directly in L1 D$ (dirty=1, 0 DDR4 AR!)
                                                if (mem_dc_hit) begin
                                                    mm_way  <= mem_hit_way;
                                                    mm_beat <= 3'd0;
                                                    mm_st   <= MM_DCBZ_ZERO;
                                                end else begin
                                                    logic vway, vdirty;
                                                    logic [10:0] vtag;
                                                    vway   = !dc_a_v0 ? 1'b0 :
                                                             (!dc_a_v1 ? 1'b1 : dc_lru_val);
                                                    vdirty = vway ? (dc_a_v1 && dc_d_dirty1)
                                                                  : (dc_a_v0 && dc_d_dirty0);
                                                    vtag   = vway ? dc_t_a_rd1[10:0] : dc_t_a_rd0[10:0];
                                                    mm_way <= vway;
                                                    if (vdirty) begin
                                                        mm_evict_pa       <= {vtag, mem_pa[13:5]};
                                                        mm_evict_inval_l2 <= 1'b0;
                                                        mm_after_evict    <= 2'd1; // -> MM_DCBZ_ZERO
                                                        mm_beat           <= 3'd0;
                                                        mm_st             <= MM_EVICT_RD;
                                                    end else begin
                                                        mm_beat <= 3'd0;
                                                        mm_st   <= MM_DCBZ_ZERO;
                                                    end
                                                end
                                            end else begin
                                                multi_is_load <= 1'b0;
                                                multi_is_dcbz <= 1'b1;
                                                multi_is_str  <= 1'b0;
                                                multi_cnt     <= 4'd8;
                                                multi_ea      <= mem_ea;
                                                multi_pa      <= mem_pa;
                                                multi_cached  <= 1'b0;
                                                mm_st         <= MM_MULTI;
                                            end
                                        end
                                        default: begin // icbi (3'd4)
                                            icbi_req_v  <= 1'b1;
                                            icbi_req_pa <= mem_pa[24:5];
                                            wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                        end
                                    endcase
                                end

                                CLS_DIV: begin
                                    mm_st <= MM_DIV;
                                end

                                CLS_FPU_SLOW: begin
                                    // Launched directly from EX on ex_fire; 1-cycle FPSCR ops complete immediately here!
                                    if (fpu_resp_valid) begin
                                        if (fpu_resp_cr_we)
                                            cr[31 - 4*fpu_resp_cr_field -: 4] <= fpu_resp_cr_val;
                                        wb_v    <= 1'b1;
                                        wb_pc   <= mem_pc;
                                        wb_insn <= mem_insn;
                                        mem_v   <= 1'b0;
                                    end else begin
                                        mm_st <= MM_FPU_WAIT;
                                    end
                                end

                                CLS_MULTI: begin
                                    if (multi_is_str && str_bytes_rem == 7'd0) begin
                                        wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                    end else begin
                                        mm_st <= MM_MULTI;
                                    end
                                end

                                CLS_SERIAL: begin
                                    // B10-M1: True PPC750CXe sync semantics — ONLY HALT sweeps dirty L1 D$ sets;
                                    // sync jumps straight to MM_SYNC_WAIT (draining wb_buf, BO_WB, and l2_wr_posted).
                                    if (mem_is_halt) begin
                                        if (dc_dirty_grp != 64'd0) begin
                                            sync_set <= 9'd0;
                                            mm_st    <= MM_SYNC_TAG;
                                        end else begin
                                            mm_st <= MM_SYNC_WAIT;
                                        end
                                    end else if (mem_is_sync || mem_is_eieio) begin
                                        mm_st <= MM_SYNC_WAIT;
                                    end else if (mem_insn[31:26] == 6'd31 && mem_insn[10:1] == 10'd467 &&
                                                 {mem_insn[15:11], mem_insn[20:16]} == 10'd923 && mem_wval[1]) begin
                                        // Hardware Locked-Cache DMA (SPR 923)
                                        logic [6:0] nblk;
                                        nblk             = {dma_u[4:0], mem_wval[3:2]};
                                        lc_dma_mem_addr  <= {dma_u[31:5], 5'b00000};
                                        lc_dma_lc_off    <= {mem_wval[13:5], 5'b00000};
                                        lc_dma_words_rem <= (nblk == 7'd0) ? 11'd1024 : {1'b0, nblk, 3'b000};
                                        lc_dma_is_load   <= mem_wval[4];
                                        mm_st            <= MM_LC_DMA_FLUSH;
                                    end else begin
                                        wb_v       <= 1'b1;
                                        wb_pc      <= mem_pc;
                                        wb_insn    <= mem_insn;
                                        wb_gpr_we  <= mem_gpr_we;
                                        wb_gpr_dst <= mem_dst;
                                        wb_gpr_val <= mem_alu_res;
                                    end
                                end

                                default: begin
                                    wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                end
                            endcase
                        end
                    end

                    // ---------------------------------------------------------
                    // Dirty Victim Eviction Read (5 cycles: beats 0..3 stream directly to wb_buf_mem!)
                    // ---------------------------------------------------------
                    MM_EVICT_RD: begin
                        if (mm_beat == 3'd0) begin
                            if (dc_snoop_active_pa(mm_evict_pa)) mm_evict_cancel <= 1'b1;
                            if (!wb_buf_full) mm_beat <= 3'd1;
                        end else if (mm_beat == 3'd4) begin
                            if (!mm_evict_cancel && !dc_snoop_active_pa(mm_evict_pa)) begin
                                wb_buf_v[wb_buf_tail]        <= 1'b1;
                                wb_buf_pa[wb_buf_tail]       <= mm_evict_pa;
                                wb_buf_inval_l2[wb_buf_tail] <= 1'b0;
                                wb_buf_is_flush[wb_buf_tail] <= 1'b0;
                                wb_buf_cancel[wb_buf_tail]   <= 1'b0;
                                wb_buf_tail <= ~wb_buf_tail;
                                wb_push_now  = 1'b1;
                            end
                            mm_evict_cancel <= 1'b0;
                            dc_dirty_wr_we   <= mm_way ? 2'b10 : 2'b01;
                            dc_dirty_wr_addr <= mm_evict_pa[13:5];
                            dc_dirty_wr_data <= 16'd0;
                            if (mm_after_evict == 2'd1) begin
                                mm_beat <= 3'd0;
                                mm_st   <= MM_DCBZ_ZERO;
                            end else if (mm_after_evict == 2'd3) begin
                                // Completed dirty flush for spans_dw / uncached-alias access
                                if (mem_cls == CLS_STORE) begin
                                    mm_tag_inval_w0  <= (mm_way == 1'b0);
                                    mm_tag_inval_w1  <= (mm_way == 1'b1);
                                    mm_tag_inval_set <= mm_evict_pa[13:5];
                                end
                                if (!mm_split_hi && mem_span_cross && (mem_spans_dw || (mem_is_fp && mem_is_fp64))) begin
                                    mm_split_hi <= 1'b1;
                                    mm_beat     <= 3'd0;
                                    mm_st       <= MM_SPAN_CHK;
                                end else begin
                                    mm_split_hi      <= 1'b0;
                                    mm_dc_bus_req    <= 1'b1;
                                    mm_dc_bus_we     <= (mem_cls == CLS_STORE);
                                    mm_dc_bus_burst  <= 1'b0;
                                    mm_dc_bus_cached <= 1'b0;
                                    mm_dc_bus_size   <= mem_sz;
                                    mm_dc_bus_addr   <= mem_pa;
                                    mm_dc_bus_wdata  <= mem_wval;
                                    mm_st            <= MM_BUS_WAIT;
                                end
                            end else begin
                                mm_tag_inval_w0  <= (mm_way == 1'b0);
                                mm_tag_inval_w1  <= (mm_way == 1'b1);
                                mm_tag_inval_set <= mm_evict_pa[13:5];
                                mm_dc_bus_req    <= 1'b1;
                                mm_dc_bus_we     <= 1'b0;
                                mm_dc_bus_burst  <= 1'b1;
                                mm_dc_bus_cached <= 1'b1;
                                mm_dc_bus_size   <= 3'd4;
                                mm_dc_bus_addr   <= mm_redo_from_multi ? multi_pa : mem_pa;
                                mm_st            <= MM_DC_FILL;
                            end
                        end else begin
                            mm_beat <= mm_beat + 3'd1;
                        end
                    end

                    // ---------------------------------------------------------
                    // dcbst / dcbf Dirty Line Push -> WB Eviction Buffer!
                    // ---------------------------------------------------------
                    MM_FLUSH_RD: begin
                        if (mm_beat == 3'd0) begin
                            if (dc_snoop_active_pa(mm_evict_pa)) mm_evict_cancel <= 1'b1;
                            if (!wb_buf_full) mm_beat <= 3'd1;
                        end else if (mm_beat == 3'd4) begin
                            if (!mm_evict_cancel && !dc_snoop_active_pa(mm_evict_pa)) begin
                                wb_buf_v[wb_buf_tail]        <= 1'b1;
                                wb_buf_pa[wb_buf_tail]       <= mm_evict_pa;
                                wb_buf_inval_l2[wb_buf_tail] <= mm_evict_inval_l2;
                                wb_buf_is_flush[wb_buf_tail] <= 1'b1;
                                wb_buf_cancel[wb_buf_tail]   <= 1'b0;
                                wb_buf_tail <= ~wb_buf_tail;
                                wb_push_now  = 1'b1;
                            end else if (mm_evict_inval_l2) begin
                                cache_inval_en   <= 1'b1;
                                cache_inval_addr <= {mm_evict_pa, 5'b00000};
                            end
                            mm_evict_cancel <= 1'b0;
                            dc_dirty_wr_we   <= mm_way ? 2'b10 : 2'b01;
                            dc_dirty_wr_addr <= mm_evict_pa[13:5];
                            dc_dirty_wr_data <= 16'd0;
                            if (mm_evict_inval_l2) begin
                                mm_tag_inval_w0  <= (mm_way == 1'b0);
                                mm_tag_inval_w1  <= (mm_way == 1'b1);
                                mm_tag_inval_set <= mm_evict_pa[13:5];
                            end
                            wb_v    <= 1'b1;
                            wb_pc   <= mem_pc;
                            wb_insn <= mem_insn;
                            mem_v   <= 1'b0;
                            mm_st   <= MM_IDLE;
                        end else begin
                            mm_beat <= mm_beat + 3'd1;
                        end
                    end

                    // ---------------------------------------------------------
                    // Wait for 32B L1 D$ Burst Fill -> 1-Cycle Re-Probe
                    // ---------------------------------------------------------
                    MM_DC_FILL: begin
                        if (bus_owner == BO_DC_MISS && bus_ready) begin
                            if (dc_fill_ok && (!dc_scrub_done || snp_dc_inv_any || mm_tag_inval_any))
                                mm_st <= MM_DC_COMMIT;
                            else
                                mm_st <= MM_DC_REDO;
                        end
                    end

                    MM_DC_COMMIT: begin
                        if (!dc_fill_ok) begin
                            mm_st <= MM_DC_REDO;
                        end else if (dc_scrub_done && !snp_dc_inv_any && !mm_tag_inval_any) begin
                            dc_dirty_wr_we   <= dc_fill_way ? 2'b10 : 2'b01;
                            dc_dirty_wr_addr <= dc_fill_pa[13:5];
                            dc_dirty_wr_data <= 16'd0;
                            dc_lru_we    <= 1'b1;
                            dc_lru_waddr <= dc_fill_pa[13:5];
                            dc_lru_wdata <= ~dc_fill_way;
                            mm_st        <= MM_DC_REDO;
                        end
                    end

                    MM_SPAN_CHK: begin
                        // Probe/flush/invalidate 2nd 32B line (mem_pa[24:5] + 1) for cross-line spans_dw / uncached ops
                        if (!mm_beat[0]) begin
                            if (dc_scrub_done && !snp_dc_inv_any && !mm_tag_inval_any)
                                mm_beat <= 3'd1;
                        end else if (span2_dirty0 || span2_dirty1) begin
                            mm_way            <= span2_dirty1;
                            mm_evict_pa       <= mem_span_pa2;
                            mm_evict_inval_l2 <= 1'b0;
                            mm_after_evict    <= 2'd3;
                            mm_split_hi       <= 1'b1;
                            mm_beat           <= 3'd0;
                            mm_st             <= MM_EVICT_RD;
                        end else begin
                            if (mem_cls == CLS_STORE && (span2_hit_w0 || span2_hit_w1)) begin
                                mm_tag_inval_w0  <= span2_hit_w0;
                                mm_tag_inval_w1  <= span2_hit_w1;
                                mm_tag_inval_set <= mem_span_pa2[8:0];
                            end
                            mm_split_hi      <= 1'b0;
                            mm_dc_bus_req    <= 1'b1;
                            mm_dc_bus_we     <= (mem_cls == CLS_STORE);
                            mm_dc_bus_burst  <= 1'b0;
                            mm_dc_bus_cached <= 1'b0;
                            mm_dc_bus_size   <= mem_sz;
                            mm_dc_bus_addr   <= mem_pa;
                            mm_dc_bus_wdata  <= mem_wval;
                            mm_st            <= MM_BUS_WAIT;
                        end
                    end

                    MM_DC_REDO: begin
                        // Tag & Data BRAM read issued combinationally on this cycle!
                        if (dc_scrub_done && !snp_dc_inv_any && !mm_tag_inval_any) begin
                            if (mm_redo_from_multi)
                                mm_st <= MM_MULTI_DC_CHK;
                            else if (mm_split_hi)
                                mm_st <= MM_DC_SPLIT_HI;
                            else
                                mm_st <= MM_IDLE;
                        end
                    end

                    // ---------------------------------------------------------
                    // Cached 2-Element FP/PSQ 2nd Half Completion (or Miss Fill!)
                    // ---------------------------------------------------------
                    MM_DC_SPLIT_HI: begin
                        if (mem_dc_hit) begin
                            dc_lru_we    <= 1'b1;
                            dc_lru_waddr <= mem_pa[13:5];
                            dc_lru_wdata <= ~mem_hit_way;
                            if (mem_cls == CLS_LOAD && mem_is_psq && mem_psq_type != 3'd0) begin
                                mem_alu_res <= mem_ld_raw32;
                                mm_beat     <= 3'd0;
                                mm_st       <= MM_PSQ_DEQ;
                            end else begin
                                if (mem_cls == CLS_LOAD) begin
                                    fpr_wr_en   <= 1'b1;
                                    fpr_wr_idx  <= mem_dst;
                                    fpr_wr_mode <= mem_is_psq ? 2'd2 : 2'd1;
                                    fpr_wr_data <= {mem_hi_word, mem_ld_raw32};
                                end else begin
                                    // Store element 1 written combinationally by mem_split_dc_st1 right now!
                                    dc_dirty_wr_we           <= mem_hit_way ? 2'b10 : 2'b01;
                                    dc_dirty_wr_addr         <= mem_pa[13:5];
                                    dc_dirty_wr_data         <= {dc_epoch, 1'b1, dc_epoch, 1'b1};
                                    dc_dirty_grp[mem_pa[13:8]] <= 1'b1;
                                    st_fwd_v    <= 1'b1;
                                    st_fwd_pa   <= mem_pa[24:3];
                                    st_fwd_be   <= st_pack_32[71:64];
                                    st_fwd_data <= st_pack_32[63:0];
                                end
                                mm_split_hi <= 1'b0;
                                wb_v        <= 1'b1;
                                wb_pc       <= mem_pc;
                                wb_insn     <= mem_insn;
                                wb_gpr_we   <= mem_upd_we;
                                wb_gpr_dst  <= mem_ra;
                                wb_gpr_val  <= mem_ea; // Exact original EA!
                                mem_v       <= 1'b0;
                                mm_st       <= MM_IDLE;
                            end
                        end else begin
                            // Element 1 crossed a 32B cache-line boundary and missed!
                            logic vway, vdirty;
                            logic [10:0] vtag;
                            vway   = !dc_a_v0 ? 1'b0 :
                                     (!dc_a_v1 ? 1'b1 : dc_lru_val);
                            vdirty = vway ? (dc_a_v1 && dc_d_dirty1)
                                          : (dc_a_v0 && dc_d_dirty0);
                            vtag   = vway ? dc_t_a_rd1[10:0] : dc_t_a_rd0[10:0];
                            mm_way             <= vway;
                            mm_redo_from_multi <= 1'b0;
                            if (vdirty) begin
                                mm_evict_pa       <= {vtag, mem_pa[13:5]};
                                mm_evict_inval_l2 <= 1'b0;
                                mm_after_evict    <= 2'd0;
                                mm_beat           <= 3'd0;
                                mm_st             <= MM_EVICT_RD;
                            end else begin
                                mm_tag_inval_w0  <= (vway == 1'b0);
                                mm_tag_inval_w1  <= (vway == 1'b1);
                                mm_tag_inval_set <= mem_pa[13:5];
                                mm_dc_bus_req    <= 1'b1;
                                mm_dc_bus_we     <= 1'b0;
                                mm_dc_bus_burst  <= 1'b1;
                                mm_dc_bus_cached <= 1'b1;
                                mm_dc_bus_size   <= 3'd4;
                                mm_dc_bus_addr   <= mem_pa;
                                mm_st            <= MM_DC_FILL;
                            end
                        end
                    end

                    // ---------------------------------------------------------
                    // dcbz: Write 4 x 64-bit Zeros directly into L1 D$ (dirty=1)
                    // ---------------------------------------------------------
                    MM_DCBZ_ZERO: begin
                        st_fwd_v <= 1'b0;
                        if (mm_beat[1:0] == 2'd3) begin
                            if (dc_scrub_done && !snp_dc_inv_any && !mm_tag_inval_any) begin
                                dc_dirty_wr_we           <= mm_way ? 2'b10 : 2'b01;
                                dc_dirty_wr_addr         <= mem_pa[13:5];
                                dc_dirty_wr_data         <= {dc_epoch, 1'b1, dc_epoch, 1'b1};
                                dc_dirty_grp[mem_pa[13:8]] <= 1'b1;
                                dc_lru_we    <= 1'b1;
                                dc_lru_waddr <= mem_pa[13:5];
                                dc_lru_wdata <= ~mm_way;
                                wb_v    <= 1'b1;
                                wb_pc   <= mem_pc;
                                wb_insn <= mem_insn;
                                mem_v   <= 1'b0;
                                mm_st   <= MM_IDLE;
                            end
                        end else begin
                            mm_beat <= mm_beat + 3'd1;
                        end
                    end

                    // ---------------------------------------------------------
                    // Uncached / MMIO / EFB / Spanning Bus Wait
                    // ---------------------------------------------------------
                    MM_BUS_WAIT: begin
                        if (bus_owner == BO_DC_UNC && bus_ready) begin
                            if (mem_cls == CLS_LOAD) begin
                                if (mem_is_fp) begin
                                    if (mem_is_fp64) begin
                                        mem_hi_word      <= bus_rdata;
                                        mm_dc_bus_req    <= 1'b1;
                                        mm_dc_bus_we     <= 1'b0;
                                        mm_dc_bus_burst  <= 1'b0;
                                        mm_dc_bus_cached <= 1'b0;
                                        mm_dc_bus_size   <= mem_sz;
                                        mm_dc_bus_addr   <= mem_pa + {29'd0, mem_sz};
                                        mm_st            <= MM_BUS_HI;
                                    end else if (mem_is_psq && mem_psq_type != 3'd0) begin
                                        mem_alu_res <= bus_rdata;
                                        mm_beat     <= 3'd1;
                                        mm_st       <= MM_PSQ_DEQ;
                                    end else begin
                                        fpr_wr_en   <= 1'b1;
                                        fpr_wr_idx  <= mem_dst;
                                        fpr_wr_mode <= mem_is_psq ? 2'd2 : 2'd0;
                                        fpr_wr_data <= mem_is_psq ? {bus_rdata, 32'h3F80_0000} : {32'd0, bus_rdata};
                                        wb_v        <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                        wb_gpr_we   <= mem_upd_we; wb_gpr_dst <= mem_ra; wb_gpr_val <= mem_ea;
                                        mem_v       <= 1'b0;
                                        mm_st       <= MM_IDLE;
                                    end
                                end else begin
                                    logic [31:0] lv;
                                    case (mem_sz)
                                        3'd1: lv = {24'd0, bus_rdata[7:0]};
                                        3'd2: lv = mem_bswap    ? {16'd0, bswap16(bus_rdata[15:0])} :
                                                   mem_sign_ext ? {{16{bus_rdata[15]}}, bus_rdata[15:0]} :
                                                                  {16'd0, bus_rdata[15:0]};
                                        default: lv = mem_bswap ? bswap32(bus_rdata) : bus_rdata;
                                    endcase
                                    if (mem_upd_we) begin
                                        wb_v        <= 1'b0;
                                        wb_gpr_we   <= 1'b1;
                                        wb_gpr_dst  <= mem_ra;
                                        wb_gpr_val  <= mem_ea;
                                        mem_alu_res <= lv;
                                        mm_st       <= MM_UPD_WB;
                                    end else begin
                                        wb_v       <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                        wb_gpr_we  <= 1'b1; wb_gpr_dst <= mem_dst; wb_gpr_val <= lv;
                                        mem_v      <= 1'b0;
                                        mm_st      <= MM_IDLE;
                                    end
                                end
                            end else begin
                                if (mem_is_fp && mem_is_fp64) begin
                                    mm_dc_bus_req    <= 1'b1;
                                    mm_dc_bus_we     <= 1'b1;
                                    mm_dc_bus_burst  <= 1'b0;
                                    mm_dc_bus_cached <= 1'b0;
                                    mm_dc_bus_size   <= mem_sz;
                                    mm_dc_bus_addr   <= mem_pa + {29'd0, mem_sz};
                                    mm_dc_bus_wdata  <= mem_hi_word;
                                    mm_st            <= MM_BUS_HI;
                                end else begin
                                    wb_v       <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                    wb_gpr_we  <= mem_upd_we; wb_gpr_dst <= mem_ra; wb_gpr_val <= mem_ea;
                                    mem_v      <= 1'b0;
                                    mm_st      <= MM_IDLE;
                                end
                            end
                        end
                    end

                    MM_BUS_HI: begin
                        if (bus_owner == BO_DC_UNC && bus_ready) begin
                            if (mem_cls == CLS_LOAD && mem_is_psq && mem_psq_type != 3'd0) begin
                                mem_alu_res <= bus_rdata;
                                mm_beat     <= 3'd0;
                                mm_st       <= MM_PSQ_DEQ;
                            end else begin
                                if (mem_cls == CLS_LOAD) begin
                                    fpr_wr_en   <= 1'b1;
                                    fpr_wr_idx  <= mem_dst;
                                    fpr_wr_mode <= mem_is_psq ? 2'd2 : 2'd1;
                                    fpr_wr_data <= {mem_hi_word, bus_rdata};
                                end
                                wb_v       <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                wb_gpr_we  <= mem_upd_we; wb_gpr_dst <= mem_ra; wb_gpr_val <= mem_ea;
                                mem_v      <= 1'b0;
                                mm_st      <= MM_IDLE;
                            end
                        end
                    end

                    // ---------------------------------------------------------
                    // GK-3: Quantized psq_l Dedicated Pipeline Stage (Pure FF -> gqr_dequant -> FPR!)
                    // ---------------------------------------------------------
                    MM_PSQ_DEQ: begin
                        if (!mm_beat[0]) begin
                            mem_hi_word <= deq_out_f32;
                            mm_beat     <= 3'd1;
                        end else begin
                            fpr_wr_en   <= 1'b1;
                            fpr_wr_idx  <= mem_dst;
                            fpr_wr_mode <= 2'd2;
                            fpr_wr_data <= mem_is_fp64 ? {mem_hi_word, deq_out_f32} : {deq_out_f32, 32'h3F80_0000};
                            mm_split_hi <= 1'b0;
                            wb_v        <= 1'b1;
                            wb_pc       <= mem_pc;
                            wb_insn     <= mem_insn;
                            wb_gpr_we   <= mem_upd_we;
                            wb_gpr_dst  <= mem_ra;
                            wb_gpr_val  <= mem_ea;
                            mem_v       <= 1'b0;
                            mm_st       <= MM_IDLE;
                        end
                    end

                    // ---------------------------------------------------------
                    // GK-4: Time-Muxed 1x gqr_quant Pipeline Stage -> Route to Target
                    // ---------------------------------------------------------
                    MM_PSQ_QUANT: begin
                        if (!mm_beat[0] && mem_is_fp64) begin
                            mem_wval <= qnt_out;
                            mm_beat  <= 3'd1;
                        end else begin
                            if (!mm_beat[0]) mem_wval    <= qnt_out;
                            else             mem_hi_word <= qnt_out;
                            mem_psq_type <= 3'd0; // Mark already quantized!
                            // Refresh EX->MEM precomputed fast-store / stall flags for MM_DC_REDO -> MM_IDLE!
                            begin : b_psq_quant_refresh
                                logic q_fp64_ok, q_fast_st;
                                q_fp64_ok = mem_is_fp64 && (mem_sz == 3'd4) && (mem_pa[2:0] == 3'd0) && !mem_spans_dw;
                                q_fast_st = mem_is_mem1_cached && !mem_spans_dw && !(mem_is_fp64 && !q_fp64_ok);
                                mem_fast_dc_st_elig_q    <= q_fast_st;
                                mem_idle_always_stall_q  <= !q_fast_st;
                                mem_idle_stall_on_miss_q <= q_fast_st;
                            end
                            if (mem_is_lcache)
                                mm_st <= MM_LC_WR_LO;
                            else if (mem_is_wgp)
                                mm_st <= MM_WGP_WAIT;
                            else if (mem_is_mem1_cached)
                                mm_st <= MM_DC_REDO;
                            else begin
                                mm_dc_bus_req    <= 1'b1;
                                mm_dc_bus_we     <= 1'b1;
                                mm_dc_bus_burst  <= 1'b0;
                                mm_dc_bus_cached <= 1'b0;
                                mm_dc_bus_size   <= mem_sz;
                                mm_dc_bus_addr   <= mem_pa;
                                mm_dc_bus_wdata  <= mm_beat[0] ? mem_wval : qnt_out;
                                mm_st            <= MM_BUS_WAIT;
                            end
                        end
                    end

                    // ---------------------------------------------------------
                    // Write-Gather Pipe Handshake (1 or 2 words)
                    // ---------------------------------------------------------
                    MM_WGP_WAIT: begin
                        if (wgp_wr_ready) begin
                            wgp_wr_en   <= 1'b1;
                            wgp_wr_size <= mem_sz;
                            wgp_wr_data <= mem_wval;
                            if (mem_is_fp && mem_is_fp64) begin
                                mem_is_fp64 <= 1'b0;
                                mem_wval    <= mem_hi_word;
                            end else begin
                                wb_v       <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                wb_gpr_we  <= mem_upd_we; wb_gpr_dst <= mem_ra; wb_gpr_val <= mem_ea;
                                mem_v      <= 1'b0;
                                mm_st      <= MM_IDLE;
                            end
                        end
                    end

                    // ---------------------------------------------------------
                    // Locked Cache 2nd Element Read/Write
                    // ---------------------------------------------------------
                    MM_LC_HI: begin
                        if (mem_is_psq && mem_psq_type != 3'd0) begin
                            mem_alu_res <= lc_hi_raw32;
                            mm_beat     <= 3'd0;
                            mm_st       <= MM_PSQ_DEQ;
                        end else begin
                            fpr_wr_en   <= 1'b1;
                            fpr_wr_idx  <= mem_dst;
                            fpr_wr_mode <= mem_is_psq ? 2'd2 : 2'd1;
                            fpr_wr_data <= {mem_hi_word, lc_rdata};
                            wb_v        <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                            wb_gpr_we   <= mem_upd_we; wb_gpr_dst <= mem_ra; wb_gpr_val <= mem_ea;
                            mem_v       <= 1'b0;
                            mm_st       <= MM_IDLE;
                        end
                    end

                    MM_LC_WR_LO: begin
                        if (mem_is_fp64) begin
                            mm_st <= MM_LC_WR_HI;
                        end else begin
                            wb_v       <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                            wb_gpr_we  <= mem_upd_we; wb_gpr_dst <= mem_ra; wb_gpr_val <= mem_ea;
                            mem_v      <= 1'b0;
                            mm_st      <= MM_IDLE;
                        end
                    end

                    MM_LC_WR_HI: begin
                        wb_v       <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                        wb_gpr_we  <= mem_upd_we; wb_gpr_dst <= mem_ra; wb_gpr_val <= mem_ea;
                        mem_v      <= 1'b0;
                        mm_st      <= MM_IDLE;
                    end

                    // ---------------------------------------------------------
                    // 2nd GPR Write for Integer Load-With-Update (lwzu/lbzu/etc.)
                    // ---------------------------------------------------------
                    MM_UPD_WB: begin
                        wb_v       <= 1'b1;
                        wb_pc      <= mem_pc;
                        wb_insn    <= mem_insn;
                        wb_gpr_we  <= 1'b1;
                        wb_gpr_dst <= mem_dst;
                        wb_gpr_val <= mem_alu_res;
                        mem_v      <= 1'b0;
                        mm_st      <= MM_IDLE;
                    end

                    // ---------------------------------------------------------
                    // 32-Cycle Restoring Integer Divider (divw / divwu)
                    // ---------------------------------------------------------
                    MM_DIV: begin
                        if (div_zero || div_ovf) begin
                            logic [31:0] qv;
                            qv         = (div_signed && div_neg_a) ? 32'hFFFF_FFFF : 32'd0;
                            wb_v       <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                            wb_gpr_we  <= 1'b1; wb_gpr_dst <= mem_dst; wb_gpr_val <= qv;
                            if (div_oe) begin xer[30] <= 1'b1; xer[31] <= 1'b1; end
                            if (div_rc) cr[31:28] <= calc_cr0(qv, xer[31] | div_oe);
                            mem_v      <= 1'b0;
                            mm_st      <= MM_IDLE;
                        end else if (div_step > 6'd0) begin
                            logic [32:0] dsub;
                            dsub = {div_rem, div_dividend[31]} - {1'b0, div_divisor};
                            if (!dsub[32]) begin
                                div_rem  <= dsub[31:0];
                                div_quot <= {div_quot[30:0], 1'b1};
                            end else begin
                                div_rem  <= {div_rem[30:0], div_dividend[31]};
                                div_quot <= {div_quot[30:0], 1'b0};
                            end
                            div_dividend <= {div_dividend[30:0], 1'b0};
                            div_step     <= div_step - 6'd1;
                        end else begin
                            logic [31:0] qv;
                            qv         = (div_signed && div_neg_q) ? (~div_quot + 32'd1) : div_quot;
                            wb_v       <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                            wb_gpr_we  <= 1'b1; wb_gpr_dst <= mem_dst; wb_gpr_val <= qv;
                            if (div_oe) xer[30] <= 1'b0;
                            if (div_rc) cr[31:28] <= calc_cr0(qv, xer[31]);
                            mem_v      <= 1'b0;
                            mm_st      <= MM_IDLE;
                        end
                    end

                    // ---------------------------------------------------------
                    // Non-Pipelined FPU Wait (op 63, div, fres, rsqrte, cmp, etc.)
                    // ---------------------------------------------------------
                    MM_FPU_WAIT: begin
                        if (fpu_resp_valid) begin
                            if (fpu_resp_cr_we)
                                cr[31 - 4*fpu_resp_cr_field -: 4] <= fpu_resp_cr_val;
                            wb_v    <= 1'b1;
                            wb_pc   <= mem_pc;
                            wb_insn <= mem_insn;
                            mem_v   <= 1'b0;
                            mm_st   <= MM_IDLE;
                        end
                    end

                    // ---------------------------------------------------------
                    // Multi-Word (lmw / stmw / lsw* / stsw* / dcbz-lc / dcbz-unc)
                    // Fully coherent with 32KB 2-way Write-Back L1 D$!
                    // ---------------------------------------------------------
                    MM_MULTI: begin
                        if (is_lcache_addr(multi_ea)) begin
                            if (multi_is_load) begin
                                mm_st <= MM_MULTI_LC_RD;
                            end else begin
                                // Write already fired combinationally into u_lcache on this edge
                                if (multi_is_dcbz) begin
                                    if (multi_cnt == 4'd1) begin
                                        wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                        mem_v <= 1'b0; mm_st <= MM_IDLE;
                                    end else begin
                                        multi_cnt <= multi_cnt - 4'd1;
                                        multi_ea  <= multi_ea + 32'd4;
                                    end
                                end else if (multi_is_str) begin
                                    if (str_bytes_rem <= 7'd1) begin
                                        wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                        mem_v <= 1'b0; mm_st <= MM_IDLE;
                                    end else begin
                                        str_bytes_rem <= str_bytes_rem - 7'd1;
                                        multi_ea      <= multi_ea + 32'd1;
                                        if (str_byte_pos == 2'd3) begin
                                            str_byte_pos <= 2'd0;
                                            multi_reg    <= multi_reg + 5'd1;
                                        end else begin
                                            str_byte_pos <= str_byte_pos + 2'd1;
                                        end
                                    end
                                end else begin
                                    if (multi_reg == 5'd31) begin
                                        wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                        mem_v <= 1'b0; mm_st <= MM_IDLE;
                                    end else begin
                                        multi_reg <= multi_reg + 5'd1;
                                        multi_ea  <= multi_ea + 32'd4;
                                    end
                                end
                            end
                        end else if (multi_cached && is_mem1_pa(multi_pa)) begin
                            // Tag+Data BRAM read issued combinationally on this cycle -> check next cycle!
                            if (dc_scrub_done && !snp_dc_inv_any && !mm_tag_inval_any)
                                mm_st <= MM_MULTI_DC_CHK;
                        end else begin
                            mm_dc_bus_req    <= 1'b1;
                            mm_dc_bus_we     <= !multi_is_load;
                            mm_dc_bus_burst  <= 1'b0;
                            mm_dc_bus_cached <= 1'b0;
                            mm_dc_bus_size   <= multi_st_sz;
                            mm_dc_bus_addr   <= multi_pa;
                            mm_dc_bus_wdata  <= multi_st_word;
                            mm_st            <= MM_MULTI_BUS;
                        end
                    end

                    MM_MULTI_LC_RD: begin
                        logic [7:0] mb;
                        case (multi_ea[1:0])
                            2'd0: mb = lc_rdata[31:24]; 2'd1: mb = lc_rdata[23:16];
                            2'd2: mb = lc_rdata[15:8];  2'd3: mb = lc_rdata[7:0];
                        endcase
                        if (multi_is_str) begin
                            case (str_byte_pos)
                                2'd0: begin str_accum <= {mb, 24'd0}; if (str_bytes_rem == 7'd1) begin mm_multi_gpr_we <= 1'b1; mm_multi_gpr_dst <= multi_reg; mm_multi_gpr_val <= {mb, 24'd0}; end end
                                2'd1: begin str_accum <= {str_accum[31:24], mb, 16'd0}; if (str_bytes_rem == 7'd1) begin mm_multi_gpr_we <= 1'b1; mm_multi_gpr_dst <= multi_reg; mm_multi_gpr_val <= {str_accum[31:24], mb, 16'd0}; end end
                                2'd2: begin str_accum <= {str_accum[31:16], mb, 8'd0};  if (str_bytes_rem == 7'd1) begin mm_multi_gpr_we <= 1'b1; mm_multi_gpr_dst <= multi_reg; mm_multi_gpr_val <= {str_accum[31:16], mb, 8'd0}; end end
                                2'd3: begin mm_multi_gpr_we <= 1'b1; mm_multi_gpr_dst <= multi_reg; mm_multi_gpr_val <= {str_accum[31:8], mb}; end
                            endcase
                            if (str_bytes_rem <= 7'd1) begin
                                wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                mem_v <= 1'b0; mm_st <= MM_IDLE;
                            end else begin
                                str_bytes_rem <= str_bytes_rem - 7'd1;
                                multi_ea      <= multi_ea + 32'd1;
                                if (str_byte_pos == 2'd3) begin
                                    str_byte_pos <= 2'd0; multi_reg <= multi_reg + 5'd1; str_accum <= 32'd0;
                                end else str_byte_pos <= str_byte_pos + 2'd1;
                                mm_st <= MM_MULTI;
                            end
                        end else begin
                            mm_multi_gpr_we  <= 1'b1;
                            mm_multi_gpr_dst <= multi_reg;
                            mm_multi_gpr_val <= lc_rdata;
                            if (multi_reg == 5'd31) begin
                                wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                mem_v <= 1'b0; mm_st <= MM_IDLE;
                            end else begin
                                multi_reg <= multi_reg + 5'd1;
                                multi_ea  <= multi_ea + 32'd4;
                                mm_st     <= MM_MULTI;
                            end
                        end
                    end

                    MM_MULTI_DC_CHK: begin
                        if (multi_dc_hit) begin
                            logic [31:0] mw;
                            dc_lru_we    <= 1'b1;
                            dc_lru_waddr <= multi_pa[13:5];
                            dc_lru_wdata <= ~multi_hit_way;
                            mw = unpack_be64(multi_pa[2:0], multi_st_sz, multi_dc_dw64);
                            if (!multi_is_load) begin
                                dc_dirty_wr_we             <= multi_hit_way ? 2'b10 : 2'b01;
                                dc_dirty_wr_addr           <= multi_pa[13:5];
                                dc_dirty_wr_data           <= {dc_epoch, 1'b1, dc_epoch, 1'b1};
                                dc_dirty_grp[multi_pa[13:8]] <= 1'b1;
                                st_fwd_v    <= 1'b1;
                                st_fwd_pa   <= multi_pa[24:3];
                                st_fwd_be   <= multi_st_pack[71:64];
                                st_fwd_data <= multi_st_pack[63:0];
                            end
                            if (multi_is_str) begin
                                if (multi_is_load) begin
                                    case (str_byte_pos)
                                        2'd0: begin str_accum <= {mw[7:0], 24'd0}; if (str_bytes_rem == 7'd1) begin mm_multi_gpr_we <= 1'b1; mm_multi_gpr_dst <= multi_reg; mm_multi_gpr_val <= {mw[7:0], 24'd0}; end end
                                        2'd1: begin str_accum <= {str_accum[31:24], mw[7:0], 16'd0}; if (str_bytes_rem == 7'd1) begin mm_multi_gpr_we <= 1'b1; mm_multi_gpr_dst <= multi_reg; mm_multi_gpr_val <= {str_accum[31:24], mw[7:0], 16'd0}; end end
                                        2'd2: begin str_accum <= {str_accum[31:16], mw[7:0], 8'd0};  if (str_bytes_rem == 7'd1) begin mm_multi_gpr_we <= 1'b1; mm_multi_gpr_dst <= multi_reg; mm_multi_gpr_val <= {str_accum[31:16], mw[7:0], 8'd0}; end end
                                        2'd3: begin mm_multi_gpr_we <= 1'b1; mm_multi_gpr_dst <= multi_reg; mm_multi_gpr_val <= {str_accum[31:8], mw[7:0]}; end
                                    endcase
                                end
                                if (str_bytes_rem <= 7'd1) begin
                                    wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                    mem_v <= 1'b0; mm_st <= MM_IDLE;
                                end else begin
                                    str_bytes_rem <= str_bytes_rem - 7'd1;
                                    multi_ea      <= multi_ea + 32'd1;
                                    multi_pa      <= multi_pa + 32'd1;
                                    if (str_byte_pos == 2'd3) begin
                                        str_byte_pos <= 2'd0; multi_reg <= multi_reg + 5'd1; str_accum <= 32'd0;
                                    end else str_byte_pos <= str_byte_pos + 2'd1;
                                    mm_st <= MM_MULTI;
                                end
                            end else begin
                                if (multi_is_load) begin
                                    mm_multi_gpr_we  <= 1'b1;
                                    mm_multi_gpr_dst <= multi_reg;
                                    mm_multi_gpr_val <= mw;
                                end
                                if (multi_reg == 5'd31) begin
                                    wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                    mem_v <= 1'b0; mm_st <= MM_IDLE;
                                end else begin
                                    multi_reg <= multi_reg + 5'd1;
                                    multi_ea  <= multi_ea + 32'd4;
                                    multi_pa  <= multi_pa + 32'd4;
                                    mm_st     <= MM_MULTI;
                                end
                            end
                        end else begin
                            // Miss inside lmw/stmw -> evict dirty victim if needed, fill 32B line, then redo!
                            logic vway, vdirty;
                            logic [10:0] vtag;
                            vway   = !dc_a_v0 ? 1'b0 :
                                     (!dc_a_v1 ? 1'b1 : dc_lru_val);
                            vdirty = vway ? (dc_a_v1 && dc_d_dirty1)
                                          : (dc_a_v0 && dc_d_dirty0);
                            vtag   = vway ? dc_t_a_rd1[10:0] : dc_t_a_rd0[10:0];
                            mm_way             <= vway;
                            mm_redo_from_multi <= 1'b1;
                            if (vdirty) begin
                                mm_evict_pa       <= {vtag, multi_pa[13:5]};
                                mm_evict_inval_l2 <= 1'b0;
                                mm_after_evict    <= 2'd2;
                                mm_beat           <= 3'd0;
                                mm_st             <= MM_EVICT_RD;
                            end else begin
                                mm_tag_inval_w0  <= (vway == 1'b0);
                                mm_tag_inval_w1  <= (vway == 1'b1);
                                mm_tag_inval_set <= multi_pa[13:5];
                                mm_dc_bus_req    <= 1'b1;
                                mm_dc_bus_we     <= 1'b0;
                                mm_dc_bus_burst  <= 1'b1;
                                mm_dc_bus_cached <= 1'b1;
                                mm_dc_bus_size   <= 3'd4;
                                mm_dc_bus_addr   <= multi_pa;
                                mm_st            <= MM_DC_FILL;
                            end
                        end
                    end

                    MM_MULTI_BUS: begin
                        if (bus_owner == BO_DC_UNC && bus_ready) begin
                            if (multi_is_dcbz) begin
                                if (multi_cnt == 4'd1) begin
                                    wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                    mem_v <= 1'b0; mm_st <= MM_IDLE;
                                end else begin
                                    multi_cnt <= multi_cnt - 4'd1;
                                    multi_ea  <= multi_ea + 32'd4;
                                    multi_pa  <= multi_pa + 32'd4;
                                    mm_st     <= MM_MULTI;
                                end
                            end else if (multi_is_str) begin
                                if (multi_is_load) begin
                                    case (str_byte_pos)
                                        2'd0: begin str_accum <= {bus_rdata[7:0], 24'd0}; if (str_bytes_rem == 7'd1) begin mm_multi_gpr_we <= 1'b1; mm_multi_gpr_dst <= multi_reg; mm_multi_gpr_val <= {bus_rdata[7:0], 24'd0}; end end
                                        2'd1: begin str_accum <= {str_accum[31:24], bus_rdata[7:0], 16'd0}; if (str_bytes_rem == 7'd1) begin mm_multi_gpr_we <= 1'b1; mm_multi_gpr_dst <= multi_reg; mm_multi_gpr_val <= {str_accum[31:24], bus_rdata[7:0], 16'd0}; end end
                                        2'd2: begin str_accum <= {str_accum[31:16], bus_rdata[7:0], 8'd0};  if (str_bytes_rem == 7'd1) begin mm_multi_gpr_we <= 1'b1; mm_multi_gpr_dst <= multi_reg; mm_multi_gpr_val <= {str_accum[31:16], bus_rdata[7:0], 8'd0}; end end
                                        2'd3: begin mm_multi_gpr_we <= 1'b1; mm_multi_gpr_dst <= multi_reg; mm_multi_gpr_val <= {str_accum[31:8], bus_rdata[7:0]}; end
                                    endcase
                                end
                                if (str_bytes_rem <= 7'd1) begin
                                    wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                    mem_v <= 1'b0; mm_st <= MM_IDLE;
                                end else begin
                                    str_bytes_rem <= str_bytes_rem - 7'd1;
                                    multi_ea      <= multi_ea + 32'd1;
                                    multi_pa      <= multi_pa + 32'd1;
                                    if (str_byte_pos == 2'd3) begin
                                        str_byte_pos <= 2'd0; multi_reg <= multi_reg + 5'd1; str_accum <= 32'd0;
                                    end else str_byte_pos <= str_byte_pos + 2'd1;
                                    mm_st <= MM_MULTI;
                                end
                            end else begin
                                if (multi_is_load) begin
                                    mm_multi_gpr_we  <= 1'b1;
                                    mm_multi_gpr_dst <= multi_reg;
                                    mm_multi_gpr_val <= bus_rdata;
                                end
                                if (multi_reg == 5'd31) begin
                                    wb_v <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                    mem_v <= 1'b0; mm_st <= MM_IDLE;
                                end else begin
                                    multi_reg <= multi_reg + 5'd1;
                                    multi_ea  <= multi_ea + 32'd4;
                                    multi_pa  <= multi_pa + 32'd4;
                                    mm_st     <= MM_MULTI;
                                end
                            end
                        end
                    end

                    // ---------------------------------------------------------
                    // Hardware Locked-Cache DMA (SPR 922/923)
                    // ---------------------------------------------------------
                    MM_LC_DMA_FLUSH: begin
                        if (wb_buf_empty && bus_owner == BO_IDLE && !l2_wr_posted) begin
                            if (lc_dma_is_load) begin
                                mm_dc_bus_req    <= 1'b1;
                                mm_dc_bus_we     <= 1'b0;
                                mm_dc_bus_burst  <= 1'b0;
                                mm_dc_bus_cached <= 1'b0;
                                mm_dc_bus_size   <= 3'd4;
                                mm_dc_bus_addr   <= lc_dma_mem_addr;
                                mm_st            <= MM_LC_DMA_LD;
                            end else begin
                                mm_st <= MM_LC_DMA_ST_RD;
                            end
                        end
                    end

                    MM_LC_DMA_LD: begin
                        if (bus_owner == BO_DC_UNC && bus_ready) begin
                            if (lc_dma_words_rem <= 11'd1) begin
                                wb_v  <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                mem_v <= 1'b0; mm_st <= MM_IDLE;
                            end else begin
                                lc_dma_words_rem <= lc_dma_words_rem - 11'd1;
                                lc_dma_mem_addr  <= lc_dma_mem_addr + 32'd4;
                                lc_dma_lc_off    <= lc_dma_lc_off + 14'd4;
                                mm_dc_bus_req    <= 1'b1;
                                mm_dc_bus_we     <= 1'b0;
                                mm_dc_bus_burst  <= 1'b0;
                                mm_dc_bus_cached <= 1'b0;
                                mm_dc_bus_size   <= 3'd4;
                                mm_dc_bus_addr   <= lc_dma_mem_addr + 32'd4;
                            end
                        end
                    end

                    MM_LC_DMA_ST_RD: begin
                        if (!mm_tag_inval_any) begin
                            mm_dc_bus_req    <= 1'b1;
                            mm_dc_bus_we     <= 1'b1;
                            mm_dc_bus_burst  <= 1'b0;
                            mm_dc_bus_cached <= 1'b0;
                            mm_dc_bus_size   <= 3'd4;
                            mm_dc_bus_addr   <= lc_dma_mem_addr;
                            mm_dc_bus_wdata  <= lc_rdata;
                            mm_st            <= MM_LC_DMA_ST_WR;
                        end
                    end

                    MM_LC_DMA_ST_WR: begin
                        if (bus_owner == BO_DC_UNC && bus_ready) begin
                            cache_inval_en   <= 1'b1;
                            cache_inval_addr <= lc_dma_mem_addr[24:0];
                            // Also invalidate matching L1 D$ set (both ways)
                            mm_tag_inval_w0  <= 1'b1;
                            mm_tag_inval_w1  <= 1'b1;
                            mm_tag_inval_set <= lc_dma_mem_addr[13:5];
                            if (lc_dma_words_rem <= 11'd1) begin
                                wb_v  <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                mem_v <= 1'b0; mm_st <= MM_IDLE;
                            end else begin
                                lc_dma_words_rem <= lc_dma_words_rem - 11'd1;
                                lc_dma_mem_addr  <= lc_dma_mem_addr + 32'd4;
                                lc_dma_lc_off    <= lc_dma_lc_off + 14'd4;
                                mm_st            <= MM_LC_DMA_ST_RD;
                            end
                        end
                    end

                    // ---------------------------------------------------------
                    // sync / HALT / dcbf-CAM Wait: Group-Skipping BRAM Scan for Dirty L1 D$ Lines
                    // ---------------------------------------------------------
                    MM_SYNC_TAG: begin
                        // Skip clean 8-set groups in 1 cycle; read Tag+Dirty BRAMs for dirty groups
                        if (sync_set[2:0] == 3'd0 && !dc_dirty_grp[sync_set[8:3]]) begin
                            if (sync_set[8:3] == 6'd63)
                                mm_st <= MM_SYNC_WAIT;
                            else
                                sync_set <= {sync_set[8:3] + 6'd1, 3'd0};
                        end else if (dc_scrub_done && !snp_dc_inv_any && !mm_tag_inval_any) begin
                            mm_st <= MM_SYNC_CHK;
                        end
                    end

                    MM_SYNC_CHK: begin
                        logic w0_d, w1_d;
                        w0_d = dc_a_v0 && dc_d_dirty0 && !dc_snoop_active_pa({dc_t_a_rd0[10:0], sync_set});
                        w1_d = dc_a_v1 && dc_d_dirty1 && !dc_snoop_active_pa({dc_t_a_rd1[10:0], sync_set});
                        if (w0_d) begin
                            sync_way    <= 1'b0;
                            mm_evict_pa <= {dc_t_a_rd0[10:0], sync_set};
                            mm_beat     <= 3'd0;
                            mm_st       <= MM_SYNC_RD;
                        end else if (w1_d) begin
                            sync_way    <= 1'b1;
                            mm_evict_pa <= {dc_t_a_rd1[10:0], sync_set};
                            mm_beat     <= 3'd0;
                            mm_st       <= MM_SYNC_RD;
                        end else begin
                            if (sync_set[2:0] == 3'd7)
                                dc_dirty_grp[sync_set[8:3]] <= 1'b0;
                            if (sync_set == 9'd511)
                                mm_st <= MM_SYNC_WAIT;
                            else begin
                                sync_set <= sync_set + 9'd1;
                                mm_st    <= MM_SYNC_TAG;
                            end
                        end
                    end

                    MM_SYNC_RD: begin
                        if (mm_beat == 3'd0) begin
                            if (dc_snoop_active_pa(mm_evict_pa)) mm_evict_cancel <= 1'b1;
                            if (!wb_buf_full) mm_beat <= 3'd1;
                        end else if (mm_beat == 3'd4) begin
                            if (!mm_evict_cancel && !dc_snoop_active_pa(mm_evict_pa)) begin
                                wb_buf_v[wb_buf_tail]        <= 1'b1;
                                wb_buf_pa[wb_buf_tail]       <= mm_evict_pa;
                                wb_buf_inval_l2[wb_buf_tail] <= 1'b0; // Keep valid & clean in L1 D$!
                                wb_buf_is_flush[wb_buf_tail] <= 1'b0;
                                wb_buf_cancel[wb_buf_tail]   <= 1'b0;
                                wb_buf_tail <= ~wb_buf_tail;
                                wb_push_now  = 1'b1;
                            end
                            mm_evict_cancel <= 1'b0;
                            dc_dirty_wr_we   <= sync_way ? 2'b10 : 2'b01;
                            dc_dirty_wr_addr <= sync_set;
                            dc_dirty_wr_data <= 16'd0;
                            if (sync_way == 1'b0) begin
                                mm_st <= MM_SYNC_TAG;
                            end else begin
                                if (sync_set[2:0] == 3'd7)
                                    dc_dirty_grp[sync_set[8:3]] <= 1'b0;
                                if (sync_set == 9'd511)
                                    mm_st <= MM_SYNC_WAIT;
                                else begin
                                    sync_set <= sync_set + 9'd1;
                                    mm_st    <= MM_SYNC_TAG;
                                end
                            end
                        end else begin
                            mm_beat <= mm_beat + 3'd1;
                        end
                    end

                    MM_SYNC_WAIT: begin
                        if (mem_cls == CLS_CACHE) begin
                            // dcbf / dcbi waiting for matching WB buffer entry (or L2 inval slot) to finish draining
                            if (!wb_inval_l2_busy && !wb_cam_hit(mem_pa[24:5], wb_buf_v[0], wb_buf_pa[0], wb_buf_v[1], wb_buf_pa[1]) && !mm_tag_inval_any) begin
                                cache_inval_en   <= 1'b1;
                                cache_inval_addr <= mem_pa[24:0];
                                wb_v  <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                                mem_v <= 1'b0; mm_st <= MM_IDLE;
                            end
                        end else if (wb_buf_empty && (bus_owner != BO_WB) && !l2_wr_posted) begin
                            if (mem_is_halt) dbg_halted <= 1'b1;
                            wb_v  <= 1'b1; wb_pc <= mem_pc; wb_insn <= mem_insn;
                            mem_v <= 1'b0; mm_st <= MM_IDLE;
                        end
                    end

                    default: begin mem_v <= 1'b0; mm_st <= MM_IDLE; end
                endcase

                // Update WB buffer occupancy counter
                case ({wb_push_now, wb_pop_now})
                    2'b10: wb_buf_cnt <= wb_buf_cnt + 2'd1;
                    2'b01: wb_buf_cnt <= wb_buf_cnt - 2'd1;
                    default: ;
                endcase
            end

            // =================================================================
            // G. Stage 3: EX -> MEM Pipeline Advance & Side-Effects
            // =================================================================
            if (!mem_stall_ex) begin
                if (ex_fire) begin
                    arch_next_pc <= ex_fp_trap ? (msr[6] ? 32'hFFF0_0800 : 32'h0000_0800) :
                                    ex_is_sc   ? (msr[6] ? 32'hFFF0_0C00 : 32'h0000_0C00) :
                                    ex_is_rfi  ? {srr0[31:2], 2'b00} :
                                    (ex_cls == CLS_BR) ? (ex_br_taken ? ex_br_target : (ex_pc + 32'd4)) :
                                    (ex_pc + 32'd4);

                    if (ex_fp_trap) begin
                        // Floating-Point Unavailable Exception (0x0800) — does NOT retire!
                        srr0  <= ex_pc;
                        srr1  <= msr & 32'h0000_FF73;
                        msr   <= msr & 32'h0000_1040;
                        mem_v <= 1'b0;
                    end else begin
                        // Architectural EX register updates (CR/XER/LR/CTR/SPR/MSR)
                        if (ex_wr_cr)  cr  <= ex_new_cr;
                        if (ex_wr_xer) xer <= ex_new_xer;
                        if (ex_wr_lr)  lr  <= ex_new_lr;
                        if (ex_wr_ctr) ctr <= ex_new_ctr;
                        if (ex_is_stwcx) reserve_valid <= 1'b0;

                        if (ex_is_sc) begin
                            srr0 <= ex_pc + 32'd4;
                            srr1 <= msr & 32'h0000_FF73;
                            msr  <= msr & 32'h0000_1040;
                        end else if (ex_is_rfi) begin
                            msr  <= (msr & ~32'h0000_FF73) | (srr1 & 32'h0000_FF73);
                        end else if (ex_is_mtmsr) begin
                            msr  <= ex_val_rs;
                        end else if (ex_opcd == 6'd31 && ex_xo10 == 10'd210) begin
                            sr[ex_insn[19:16]] <= ex_val_rs;
                        end else if (ex_opcd == 6'd31 && ex_xo10 == 10'd467) begin
                            case (ex_spr_n)
                                10'd18:  dsisr    <= ex_val_rs;
                                10'd19:  dar      <= ex_val_rs;
                                10'd22:  begin dec <= ex_val_rs; dec_pending <= 1'b0; end
                                10'd25:  sdr1     <= ex_val_rs;
                                10'd26:  srr0     <= ex_val_rs;
                                10'd27:  srr1     <= ex_val_rs;
                                10'd272: sprg[0]  <= ex_val_rs;
                                10'd273: sprg[1]  <= ex_val_rs;
                                10'd274: sprg[2]  <= ex_val_rs;
                                10'd275: sprg[3]  <= ex_val_rs;
                                10'd282: ear      <= ex_val_rs;
                                10'd284: tb[31:0] <= ex_val_rs;
                                10'd285: tb[63:32]<= ex_val_rs;
                                10'd528: ibat_u[0] <= ex_val_rs;
                                10'd529: ibat_l[0] <= ex_val_rs;
                                10'd530: ibat_u[1] <= ex_val_rs;
                                10'd531: ibat_l[1] <= ex_val_rs;
                                10'd532: ibat_u[2] <= ex_val_rs;
                                10'd533: ibat_l[2] <= ex_val_rs;
                                10'd534: ibat_u[3] <= ex_val_rs;
                                10'd535: ibat_l[3] <= ex_val_rs;
                                10'd536: dbat_u[0] <= ex_val_rs; 10'd537: dbat_l[0] <= ex_val_rs;
                                10'd538: dbat_u[1] <= ex_val_rs; 10'd539: dbat_l[1] <= ex_val_rs;
                                10'd540: dbat_u[2] <= ex_val_rs; 10'd541: dbat_l[2] <= ex_val_rs;
                                10'd542: dbat_u[3] <= ex_val_rs; 10'd543: dbat_l[3] <= ex_val_rs;
                                10'd912: gqr[0]    <= ex_val_rs; 10'd913: gqr[1]    <= ex_val_rs;
                                10'd914: gqr[2]    <= ex_val_rs; 10'd915: gqr[3]    <= ex_val_rs;
                                10'd916: gqr[4]    <= ex_val_rs; 10'd917: gqr[5]    <= ex_val_rs;
                                10'd918: gqr[6]    <= ex_val_rs; 10'd919: gqr[7]    <= ex_val_rs;
                                10'd920: hid2      <= ex_val_rs;
                                10'd921: begin wpar <= ex_val_rs & 32'hFFFF_FFE0; wgp_flush <= 1'b1; end
                                10'd922: dma_u     <= ex_val_rs;
                                10'd923: dma_l     <= ex_val_rs & 32'hFFFF_FFFC;
                                10'd952: mmcr0     <= ex_val_rs;
                                10'd953: pmc1      <= ex_val_rs;
                                10'd954: pmc2      <= ex_val_rs;
                                10'd955: sia       <= ex_val_rs;
                                10'd956: mmcr1     <= ex_val_rs;
                                10'd957: pmc3      <= ex_val_rs;
                                10'd958: pmc4      <= ex_val_rs;
                                10'd1008: hid0     <= ex_val_rs; // ICFI (bit 11) bumps ic_epoch via ic_clear_all!
                                10'd1010: iabr  <= ex_val_rs;
                                10'd1013: dabr  <= ex_val_rs;
                                10'd1017: l2cr  <= ex_val_rs;
                                10'd1019: ictc  <= ex_val_rs;
                                10'd1020: thrm1 <= ex_val_rs;
                                10'd1021: thrm2 <= ex_val_rs;
                                10'd1022: thrm3 <= ex_val_rs;
                                default: ;
                            endcase
                        end

                        // Populate EX -> MEM pipeline register
                        mem_v      <= 1'b1;
                        mem_pc     <= ex_pc;
                        mem_insn   <= ex_insn;
                        mem_cls    <= (ex_is_stwcx && !ex_stwcx_ok)    ? CLS_NOP       :
                                      (ex_f32_needs_fp64 &&  ex_rc_f)  ? CLS_FPU_SLOW  :
                                      (ex_f32_needs_fp64 && !ex_rc_f)  ? CLS_FPU_ASYNC : ex_cls;
                        mem_dst    <= ex_dst;
                        mem_ra     <= ex_ra;
                        mem_gpr_we <= ex_gpr_we;
                        mem_upd_we <= ex_upd_we;
                        mem_alu_res<= (ex_cls == CLS_STORE && ex_upd_we) ? ex_ea : ex_alu_res;
                        mem_ea     <= ex_ea;
                        mem_pa     <= ex_pa;
                        mem_cached <= ex_cached;
                        mem_is_lcache      <= ex_is_lcache;
                        mem_is_wgp         <= ex_is_wgp;
                        mem_is_mem1_cached <= ex_is_mem1_cached;
                        mem_is_fp          <= ex_is_fp_mem;
                        mem_is_fp64        <= ex_is_fp64;
                        mem_is_psq         <= ex_is_psq;
                        mem_is_lwarx       <= ex_is_lwarx;
                        mem_sign_ext       <= ex_sign_ext;
                        mem_bswap          <= ex_bswap;
                        mem_sz             <= ex_mem_sz;
                        // Also treat 2-element FP/PSQ accesses whose 2nd element spans 8B as mem_spans_dw (avoids mod-8 wrap in MM_DC_SPLIT_HI!)
                        mem_spans_dw       <= (({1'b0, ex_pa[2:0]} + {1'b0, ex_mem_sz}) > 4'd8) ||
                                              (ex_is_fp_mem && ex_is_fp64 &&
                                               (({1'b0, (ex_pa[2:0] + ex_mem_sz)} + {1'b0, ex_mem_sz}) > 4'd8));
                        mem_is_halt        <= ex_is_halt_op;
                        mem_is_sync        <= ex_is_sync_op;
                        mem_is_eieio       <= ex_is_eieio_op;

                        // Precompute 1-cycle fast D$ hit & MM_IDLE stall eligibility in EX (bit-exact with MEM stage!)
                        begin : b_ex_mem_stall_precomp
                            insn_cls_t  n_cls;
                            logic       n_spans_dw, n_psq_nz, n_fp64_ok;
                            logic       n_fast_dc_ld, n_fast_dc_st, n_fast_lc_ld, n_fast_lc_st, n_fast_wgp_32;
                            logic       n_fast_dcbst, n_fast_dcbi;
                            logic       n_cache_noop, n_serial_stall;
                            logic [2:0] n_gqi;
                            n_cls      = (ex_is_stwcx && !ex_stwcx_ok)   ? CLS_NOP       :
                                         (ex_f32_needs_fp64 &&  ex_rc_f) ? CLS_FPU_SLOW  :
                                         (ex_f32_needs_fp64 && !ex_rc_f) ? CLS_FPU_ASYNC : ex_cls;
                            n_spans_dw = (({1'b0, ex_pa[2:0]} + {1'b0, ex_mem_sz}) > 4'd8) ||
                                         (ex_is_fp_mem && ex_is_fp64 &&
                                          (({1'b0, (ex_pa[2:0] + ex_mem_sz)} + {1'b0, ex_mem_sz}) > 4'd8));
                            n_gqi      = (ex_opcd == 6'd4) ? ex_insn[9:7] : ex_insn[14:12];
                            n_psq_nz   = ex_is_fp_mem && ex_is_psq &&
                                         (((ex_cls == CLS_LOAD) ? gqr[n_gqi][18:16] : gqr[n_gqi][2:0]) != 3'd0);
                            n_fp64_ok  = ex_is_fp_mem && ex_is_fp64 && (ex_mem_sz == 3'd4) && !n_psq_nz &&
                                         (ex_pa[2:0] == 3'd0) && !n_spans_dw;
                            n_fast_dc_ld   = (n_cls == CLS_LOAD)  && ex_is_mem1_cached && !n_spans_dw && !n_psq_nz &&
                                             !(ex_is_fp_mem && ex_is_fp64 && !n_fp64_ok) && !(ex_gpr_we && ex_upd_we);
                            n_fast_dc_st   = (n_cls == CLS_STORE) && ex_is_mem1_cached && !n_spans_dw && !n_psq_nz &&
                                             !(ex_is_fp_mem && ex_is_fp64 && !n_fp64_ok);
                            n_fast_lc_ld   = (n_cls == CLS_LOAD)  && ex_is_lcache && !n_psq_nz &&
                                             !(ex_is_fp_mem && ex_is_fp64) && !(ex_gpr_we && ex_upd_we);
                            n_fast_lc_st   = (n_cls == CLS_STORE) && ex_is_lcache && !n_psq_nz &&
                                             !(ex_is_fp_mem && ex_is_fp64);
                            n_fast_wgp_32  = (n_cls == CLS_STORE) && ex_is_wgp && !n_psq_nz &&
                                             !(ex_is_fp_mem && ex_is_fp64);
                            n_fast_dcbst   = (n_cls == CLS_CACHE) && (ex_xo10 == 10'd54);
                            n_fast_dcbi    = (n_cls == CLS_CACHE) && (ex_xo10 == 10'd470);
                            n_cache_noop   = (n_cls == CLS_CACHE) && (ex_xo10 != 10'd54) && (ex_xo10 != 10'd86) &&
                                             (ex_xo10 != 10'd470) && (ex_xo10 != 10'd1014);
                            n_serial_stall = (n_cls == CLS_SERIAL) && (ex_is_sync_op || ex_is_eieio_op || ex_is_halt_op ||
                                             (ex_insn[31:26] == 6'd31 && ex_insn[10:1] == 10'd467 &&
                                              {ex_insn[15:11], ex_insn[20:16]} == 10'd923 && ex_val_rs[1]));
                            mem_fast_dc_ld_elig_q    <= n_fast_dc_ld;
                            mem_fast_dc_st_elig_q    <= n_fast_dc_st;
                            mem_fast_wgp_32_elig_q   <= n_fast_wgp_32;
                            mem_fast_dcbst_elig_q    <= n_fast_dcbst;
                            mem_fast_dcbi_elig_q     <= n_fast_dcbi;
                            mem_idle_always_stall_q  <= (n_cls == CLS_LOAD  && !n_fast_dc_ld && !n_fast_lc_ld) ||
                                                        (n_cls == CLS_STORE && !n_fast_dc_st && !n_fast_lc_st && !n_fast_wgp_32) ||
                                                        (n_cls == CLS_DIV) || (n_cls == CLS_FPU_SLOW) ||
                                                        (n_cls == CLS_CACHE && !n_cache_noop && !n_fast_dcbst && !n_fast_dcbi) ||
                                                        (n_cls == CLS_MULTI) || n_serial_stall;
                            mem_idle_stall_on_miss_q <= (n_fast_dc_ld && !n_fast_lc_ld) ||
                                                        (n_fast_dc_st && !n_fast_lc_st);
                        end

                        // Store data & PSQ GQR fields
                        if (ex_is_fp_mem && ex_is_psq) begin
                            logic [2:0] gqi;
                            gqi = (ex_opcd == 6'd4) ? ex_insn[9:7] : ex_insn[14:12];
                            if (ex_cls == CLS_LOAD) begin
                                mem_psq_type  <= gqr[gqi][18:16];
                                mem_psq_scale <= gqr[gqi][29:24];
                            end else begin
                                mem_psq_type  <= gqr[gqi][2:0];
                                mem_psq_scale <= gqr[gqi][13:8];
                                mem_psq_f0    <= fpr_rd_ps0_f32;
                                mem_psq_f1    <= fpr_rd_ps1_f32;
                                mem_wval      <= fpr_rd_ps0_f32;
                                mem_hi_word   <= fpr_rd_ps1_f32;
                            end
                        end else if (ex_is_fp_mem && ex_cls == CLS_STORE) begin
                            mem_wval    <= (ex_opcd == 6'd31 && ex_xo10 == 10'd983) ? fpr_rd_ps0[31:0] :
                                           ex_is_fp64 ? fpr_rd_ps0[63:32] : fpr_rd_ps0_f32;
                            mem_hi_word <= fpr_rd_ps0[31:0];
                        end else if (ex_cls == CLS_STORE) begin
                            mem_wval <= ex_bswap ? ((ex_mem_sz == 3'd2) ? {16'd0, bswap16(ex_val_rs[15:0])} : bswap32(ex_val_rs))
                                                 : ex_val_rs;
                        end else begin
                            mem_wval <= ex_val_rs; // Used by mtspr 923 LC DMA check
                        end

                        // Multiply metadata
                        mem_mul_hi <= (ex_opcd == 6'd31) && (ex_xo9 == 9'd11 || ex_xo9 == 9'd75);
                        mem_mul_rc <= (ex_opcd == 6'd31) && ex_rc_f;
                        mem_mul_oe <= (ex_opcd == 6'd31) && (ex_xo9 == 9'd235) && ex_oe_f;

                        // Cache op selector
                        if (ex_cls == CLS_CACHE) begin
                            case (ex_xo10)
                                10'd54:   mem_cache_op <= 3'd0; // dcbst
                                10'd86:   mem_cache_op <= 3'd1; // dcbf
                                10'd470:  mem_cache_op <= 3'd2; // dcbi
                                10'd1014: mem_cache_op <= 3'd3; // dcbz / dcbz_l
                                default:  mem_cache_op <= 3'd4; // icbi
                            endcase
                        end

                        // Divider init
                        if (ex_cls == CLS_DIV) begin
                            div_signed <= (ex_xo9 == 9'd491);
                            div_rc     <= ex_rc_f;
                            div_oe     <= ex_oe_f;
                            div_step   <= 6'd32;
                            div_rem    <= 32'd0;
                            div_quot   <= 32'd0;
                            div_zero   <= (ex_val_rb == 32'd0);
                            div_ovf    <= (ex_xo9 == 9'd491) && (ex_val_ra == 32'h8000_0000) && (ex_val_rb == 32'hFFFF_FFFF);
                            if (ex_xo9 == 9'd491) begin
                                div_neg_q    <= ex_val_ra[31] ^ ex_val_rb[31];
                                div_neg_a    <= ex_val_ra[31];
                                div_dividend <= ex_val_ra[31] ? (~ex_val_ra + 32'd1) : ex_val_ra;
                                div_divisor  <= ex_val_rb[31] ? (~ex_val_rb + 32'd1) : ex_val_rb;
                            end else begin
                                div_neg_q    <= 1'b0;
                                div_neg_a    <= 1'b0;
                                div_dividend <= ex_val_ra;
                                div_divisor  <= ex_val_rb;
                            end
                        end

                        // Multi-word init (lmw/stmw/lsw*/stsw*)
                        if (ex_cls == CLS_MULTI) begin
                            multi_is_dcbz <= 1'b0;
                            multi_reg     <= ex_rD;
                            multi_ea      <= ex_ea;
                            multi_pa      <= ex_pa;
                            multi_cached  <= ex_cached;
                            str_byte_pos  <= 2'd0;
                            str_accum     <= 32'd0;
                            if (ex_opcd == 6'd46 || ex_opcd == 6'd47) begin
                                multi_is_load <= (ex_opcd == 6'd46);
                                multi_is_str  <= 1'b0;
                                str_bytes_rem <= 7'd0;
                            end else begin
                                multi_is_load <= (ex_xo10 == 10'd533 || ex_xo10 == 10'd597);
                                multi_is_str  <= 1'b1;
                                str_bytes_rem <= (ex_xo10 == 10'd533 || ex_xo10 == 10'd661)
                                                 ? xer[6:0]
                                                 : ((ex_rb == 5'd0) ? 7'd32 : {2'd0, ex_rb});
                                if (ex_xo10 == 10'd533 && xer[6:0] != 7'd0) begin
                                    mm_multi_gpr_we  <= 1'b1;
                                    mm_multi_gpr_dst <= ex_rD;
                                    mm_multi_gpr_val <= 32'd0;
                                end
                            end
                        end
                    end
                end else begin
                    mem_v <= 1'b0;
                end
            end

            // =================================================================
            // H. Stage 2: ID -> EX Pipeline Advance (with WB Capture on Stall!)
            // =================================================================
            if (ex_flush_fe) begin
                ex_v <= 1'b0;
            end else if (!mem_stall_ex && !ex_stall) begin
                if (id_v && !id_stall) begin
                    ex_v               <= 1'b1;
                    ex_pc              <= id_pc;
                    ex_insn            <= id_insn;
                    ex_pred_taken      <= id_pred_taken || id_static_redir;
                    ex_pred_hit        <= id_pred_hit;
                    ex_pred_way        <= id_pred_way;
                    ex_pred_cnt        <= id_pred_cnt;
                    ex_pred_target     <= id_static_redir ? id_static_tgt : id_pred_target;
                    ex_cls             <= dec_cls;
                    ex_ra              <= id_rA;
                    ex_rb              <= id_rB;
                    ex_rs              <= id_rS;
                    ex_dst             <= dec_dst;
                    ex_uses_ra         <= dec_uses_ra;
                    ex_ra_is_ra0       <= dec_ra_is_ra0;
                    ex_uses_rb         <= dec_uses_rb;
                    ex_uses_rs         <= dec_uses_rs;
                    ex_gpr_we          <= dec_gpr_we;
                    ex_upd_we          <= dec_upd_we;
                    ex_is_fp_insn      <= dec_is_fp_insn;
                    ex_is_fp_mem       <= dec_is_fp_mem;
                    ex_is_fp64         <= dec_is_fp64;
                    ex_is_psq          <= dec_is_psq;
                    ex_is_lwarx        <= dec_is_lwarx;
                    ex_is_stwcx        <= dec_is_stwcx;
                    ex_sign_ext        <= dec_sign_ext;
                    ex_bswap           <= dec_bswap;
                    ex_mem_sz          <= dec_mem_sz;
                    ex_writes_cr_late  <= dec_writes_cr_late;
                    ex_writes_xer_late <= dec_writes_xer_late;
                    ex_reads_cr        <= dec_reads_cr;
                    ex_reads_xer       <= dec_reads_xer;
                    ex_ra_r            <= id_val_ra;
                    ex_rb_r            <= id_val_rb;
                    ex_rs_r            <= id_val_rs;
                    ex_ra_is_zero      <= (id_rA == 5'd0);
                    begin
                        logic nm_dst_ok, nm_upd_ok;
                        nm_dst_ok = ex_fire && !ex_fp_trap && ex_gpr_we &&
                                    (ex_cls == CLS_ALU || (ex_cls == CLS_STORE && ex_upd_we));
                        nm_upd_ok = ex_fire && !ex_fp_trap && ex_upd_we &&
                                    (ex_cls == CLS_LOAD || ex_cls == CLS_STORE);
                        ex_fwd_ra_alu <= nm_dst_ok && (ex_dst == id_rA);
                        ex_fwd_ra_ea  <= !(nm_dst_ok && (ex_dst == id_rA)) && nm_upd_ok && (ex_ra == id_rA);
                        ex_fwd_rb_alu <= nm_dst_ok && (ex_dst == id_rB);
                        ex_fwd_rb_ea  <= !(nm_dst_ok && (ex_dst == id_rB)) && nm_upd_ok && (ex_ra == id_rB);
                        ex_fwd_rs_alu <= nm_dst_ok && (ex_dst == id_rS);
                        ex_fwd_rs_ea  <= !(nm_dst_ok && (ex_dst == id_rS)) && nm_upd_ok && (ex_ra == id_rS);
                    end
                end else begin
                    ex_v <= 1'b0;
                end
            end else if (ex_v) begin
                // Capture WB->EX forwarded values while EX is stalled so they aren't lost when WB clears!
                if (wb_fwd_ra) ex_ra_r <= wb_gpr_val;
                if (wb_fwd_rb) ex_rb_r <= wb_gpr_val;
                if (wb_fwd_rs) ex_rs_r <= wb_gpr_val;
            end

            // Batch 11a: Decouple if_skid payload FFs from fe_blocked/mem_stall/ex_flush_fe (eliminates Path #3!)
            // Whenever !if_skid_v, payload is don't-care unless if_skid_v becomes 1 on this edge from BO_IC_MISS or IF1.
            if (!if_skid_v) begin
                if (bus_owner == BO_IC_MISS && bus_ready) begin
                    if_skid_pc          <= ic_miss_pc;
                    if_skid_insn        <= bus_rdata;
                    if_skid_pred_taken  <= ic_miss_pred_taken;
                    if_skid_pred_hit    <= ic_miss_pred_hit;
                    if_skid_pred_way    <= ic_miss_pred_way;
                    if_skid_pred_cnt    <= ic_miss_pred_cnt;
                    if_skid_pred_target <= ic_miss_pred_target;
                end else if (if_v) begin
                    if_skid_pc          <= if_pc;
                    if_skid_insn        <= if_hit_insn;
                    if_skid_pred_taken  <= if_pred_taken;
                    if_skid_pred_hit    <= if_pred_hit;
                    if_skid_pred_way    <= if_pred_way;
                    if_skid_pred_cnt    <= if_pred_cnt;
                    if_skid_pred_target <= if_pred_target;
                end
            end

            // =================================================================
            // I. Stage 1: IF -> ID + Precise External / DEC IRQ Handler
            // =================================================================
            if (ex_flush_fe) begin
                id_v      <= 1'b0;
                if_v      <= 1'b0;
                if_skid_v <= 1'b0;
                pc_fetch  <= ex_redirect_pc;
                if (ic_miss_active && !(bus_owner == BO_IC_MISS && bus_ready)) begin
                    if (ic_miss_req) begin
                        ic_miss_req     <= 1'b0;
                        ic_miss_active  <= 1'b0;
                        ic_miss_flushed <= 1'b0;
                    end else begin
                        ic_miss_flushed <= 1'b1;
                    end
                end
            end else if (id_static_redir) begin
                // B9-3: ID-stage static branch redirect (1-cycle taken penalty on BTB miss!)
                id_v      <= 1'b0;
                if_v      <= 1'b0;
                if_skid_v <= 1'b0;
                pc_fetch  <= id_static_tgt;
                if (ic_miss_active && !(bus_owner == BO_IC_MISS && bus_ready)) begin
                    if (ic_miss_req) begin
                        ic_miss_req     <= 1'b0;
                        ic_miss_active  <= 1'b0;
                        ic_miss_flushed <= 1'b0;
                    end else begin
                        ic_miss_flushed <= 1'b1;
                    end
                end
            end else if (irq_drain) begin
                // Drain in-flight instructions to exact architectural boundary, then vector to 0x0500/0x0900!
                if (!id_v && !ex_v && !mem_v && !wb_v && !fpu_busy_eff && (mm_st == MM_IDLE) && !ic_miss_active) begin
                    irq_drain <= 1'b0;
                    if (irq_take_ext) begin
                        srr0         <= arch_next_pc;
                        srr1         <= msr & 32'h0000_FF73;
                        msr          <= msr & 32'h0000_1040;
                        pc_fetch     <= msr[6] ? 32'hFFF0_0500 : 32'h0000_0500;
                        arch_next_pc <= msr[6] ? 32'hFFF0_0500 : 32'h0000_0500;
                    end else if (irq_take_dec) begin
                        dec_pending  <= 1'b0;
                        srr0         <= arch_next_pc;
                        srr1         <= msr & 32'h0000_FF73;
                        msr          <= msr & 32'h0000_1040;
                        pc_fetch     <= msr[6] ? 32'hFFF0_0900 : 32'h0000_0900;
                        arch_next_pc <= msr[6] ? 32'hFFF0_0900 : 32'h0000_0900;
                    end else begin
                        pc_fetch <= arch_next_pc;
                    end
                end else if (!fe_blocked) begin
                    id_v <= 1'b0;
                end
            end else if (rst_clr_done && cpu_enable && !dbg_halted && irq_pending) begin
                // Enter precise IRQ drain mode
                irq_drain <= 1'b1;
                if_v      <= 1'b0;
                if_skid_v <= 1'b0;
                if (ic_miss_active && !(bus_owner == BO_IC_MISS && bus_ready)) begin
                    if (ic_miss_req) begin
                        ic_miss_req     <= 1'b0;
                        ic_miss_active  <= 1'b0;
                        ic_miss_flushed <= 1'b0;
                    end else begin
                        ic_miss_flushed <= 1'b1;
                    end
                end
                if (!fe_blocked) id_v <= 1'b0;
            end else if (if_can_run && !ic_miss_active) begin
                if (if_skid_v) begin
                    if (!fe_blocked) begin
                        // Drain 1-entry skid buffer into ID AND concurrently prime IF0 BRAM read (0 extra bubble!)
                        id_v           <= 1'b1;
                        id_pc          <= if_skid_pc;
                        id_insn        <= if_skid_insn;
                        id_pred_taken  <= if_skid_pred_taken;
                        id_pred_hit    <= if_skid_pred_hit;
                        id_pred_way    <= if_skid_pred_way;
                        id_pred_cnt    <= if_skid_pred_cnt;
                        id_pred_target <= if_skid_pred_target;
                        if_skid_v      <= 1'b0;
                        if (!ic_tag_port_busy) begin
                            if_v           <= 1'b1;
                            if_pc          <= pc_fetch;
                            if_pa          <= if0_pa;
                            if_cached      <= if0_cached;
                            if_pred_taken  <= btb_pred_taken;
                            if_pred_hit    <= btb_pred_hit;
                            if_pred_way    <= btb_pred_way;
                            if_pred_cnt    <= btb_pred_cnt;
                            if_pred_target <= btb_pred_target;
                            pc_fetch       <= btb_pred_taken ? btb_pred_target : (pc_fetch + 32'd4);
                        end else begin
                            if_v           <= 1'b0;
                        end
                    end
                end else if (if_v) begin
                    if (if_ic_hit) begin
                        ic_lru_we    <= 1'b1;
                        ic_lru_waddr <= if_pa[13:5];
                        ic_lru_wdata <= if_hit_w0 ? 1'b1 : 1'b0;
                        if (!fe_blocked) begin
                            id_v           <= 1'b1;
                            id_pc          <= if_pc;
                            id_insn        <= if_hit_insn;
                            id_pred_taken  <= if_pred_taken;
                            id_pred_hit    <= if_pred_hit;
                            id_pred_way    <= if_pred_way;
                            id_pred_cnt    <= if_pred_cnt;
                            id_pred_target <= if_pred_target;
                            if (!ic_tag_port_busy) begin
                                // Pipeline next IF0 BRAM read (already issued on this cycle!)
                                if_v           <= 1'b1;
                                if_pc          <= pc_fetch;
                                if_pa          <= if0_pa;
                                if_cached      <= if0_cached;
                                if_pred_taken  <= btb_pred_taken;
                                if_pred_hit    <= btb_pred_hit;
                            if_pred_way    <= btb_pred_way;
                                if_pred_cnt    <= btb_pred_cnt;
                                if_pred_target <= btb_pred_target;
                                pc_fetch       <= btb_pred_taken ? btb_pred_target : (pc_fetch + 32'd4);
                            end else begin
                                if_v           <= 1'b0;
                            end
                        end else begin
                            // ID stalled -> mark skid buffer valid (payload loaded unconditionally above when !if_skid_v!)
                            if_skid_v <= 1'b1;
                            if_v      <= 1'b0;
                        end
                    end else begin
                        // L1 I$ Miss (or uncached / snoop collision) -> launch bus fetch!
                        if (!fe_blocked) id_v <= 1'b0;
                        if_v                <= 1'b0;
                        ic_miss_active      <= 1'b1;
                        ic_miss_req         <= 1'b1;
                        ic_miss_way         <= !ic_a_v0 ? 1'b0 : (!ic_a_v1 ? 1'b1 : ic_lru_val);
                        ic_miss_flushed     <= 1'b0;
                        ic_miss_pc          <= if_pc;
                        ic_miss_pa          <= if_pa;
                        ic_miss_cached      <= if_cached && is_mem1_pa(if_pa);
                        ic_miss_pred_taken  <= if_pred_taken;
                        ic_miss_pred_hit    <= if_pred_hit;
                        ic_miss_pred_way    <= if_pred_way;
                        ic_miss_pred_cnt    <= if_pred_cnt;
                        ic_miss_pred_target <= if_pred_target;
                    end
                end else begin
                    // Prime IF0 BRAM read
                    if (!fe_blocked) begin
                        id_v <= 1'b0;
                        if (!ic_tag_port_busy) begin
                            if_v           <= 1'b1;
                            if_pc          <= pc_fetch;
                            if_pa          <= if0_pa;
                            if_cached      <= if0_cached;
                            if_pred_taken  <= btb_pred_taken;
                            if_pred_hit    <= btb_pred_hit;
                            if_pred_way    <= btb_pred_way;
                            if_pred_cnt    <= btb_pred_cnt;
                            if_pred_target <= btb_pred_target;
                            pc_fetch       <= btb_pred_taken ? btb_pred_target : (pc_fetch + 32'd4);
                        end else begin
                            if_v           <= 1'b0;
                        end
                    end
                end
            end else if (!fe_blocked && ic_miss_active && !(bus_owner == BO_IC_MISS && bus_ready)) begin
                id_v <= 1'b0;
            end
        end
    end


endmodule
