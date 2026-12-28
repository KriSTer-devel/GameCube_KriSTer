// gekko_l1_brams.sv — UG901-Compliant BRAM Primitives for 32 KB 2-Way L1 I$,
//                     32 KB 2-Way Write-Back L1 D$, 16 KB Locked Cache, and 64-Entry BTB/RAS
`timescale 1ns / 1ps

// 16 KB (4096 x 32-bit) Locked Cache Scratchpad BRAM (4 x RAMB36E2)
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

// 16 KB (2048 x 64-bit) Simple Dual-Port Byte-Write Data BRAM (4 x RAMB36E2 per way)
// Two instances form one 32 KB 2-way cache (8 x RAMB36E2).
module gekko_l1_data_sdp_bram (
    input  logic        clk,
    input  logic        we_en,
    input  logic [7:0]  we,
    input  logic [10:0] waddr,
    input  logic [63:0] wdata,
    input  logic        re,
    input  logic [10:0] raddr,
    output logic [63:0] rdata
);
    (* ram_style = "block" *) logic [63:0] mem [0:2047];
    integer b;
    always_ff @(posedge clk) begin
        if (we_en) begin
            for (b = 0; b < 8; b = b + 1) begin
                if (we[b])
                    mem[waddr][b*8 +: 8] <= wdata[b*8 +: 8];
            end
        end
        if (re)
            rdata <= mem[raddr];
    end
endmodule

// 512 x 18-bit True Dual-Port Tag+Epoch BRAM (1 x RAMB18E2 per way; NO distributed LUTRAM!)
// Word format: {epoch[6:0], tag[10:0]} — epoch==0 is always invalid; active epochs are 1..127.
// Port A: CPU lookup / fill tag+epoch write / snoop & CPU invalidation / wrap scrub.
// Port B: Snoop / DI range invalidation / icbi tag+epoch check.
module gekko_l1_tag_tdp_bram (
    input  logic        clk,
    input  logic        a_en,
    input  logic        a_we,
    input  logic [8:0]  a_addr,
    input  logic [17:0] a_wdata,
    output logic [17:0] a_rdata,
    input  logic        b_en,
    input  logic [8:0]  b_addr,
    output logic [17:0] b_rdata
);
    (* ram_style = "block" *) logic [17:0] mem [0:511];
    integer ti;
    initial begin
        for (ti = 0; ti < 512; ti = ti + 1) mem[ti] = 18'd0;
    end
    always_ff @(posedge clk) begin
        if (a_en) begin
            if (a_we) mem[a_addr] <= a_wdata;
            a_rdata <= mem[a_addr];
        end
    end
    always_ff @(posedge clk) begin
        if (b_en) begin
            b_rdata <= mem[b_addr];
        end
    end
endmodule

// 512 x 16-bit Simple Dual-Port Byte-Write D$ Dirty+Epoch BRAM (1 x RAMB18E2)
// Byte 0 (bits 7:0):  Way 0 {epoch[6:0], dirty}
// Byte 1 (bits 15:8): Way 1 {epoch[6:0], dirty}
// Active dirty iff (byte[7:1] == dc_epoch) && byte[0].
// Independent byte write-enables allow updating Way 0 or Way 1 without RMW.
module gekko_l1_dirty_sdp_bram (
    input  logic        clk,
    input  logic        we_en,
    input  logic [1:0]  we,
    input  logic [8:0]  waddr,
    input  logic [15:0] wdata,
    input  logic        re,
    input  logic [8:0]  raddr,
    output logic [15:0] rdata
);
    (* ram_style = "block" *) logic [15:0] mem [0:511];
    integer di, b;
    initial begin
        for (di = 0; di < 512; di = di + 1) mem[di] = 16'd0;
    end
    always_ff @(posedge clk) begin
        if (we_en) begin
            for (b = 0; b < 2; b = b + 1) begin
                if (we[b])
                    mem[waddr][b*8 +: 8] <= wdata[b*8 +: 8];
            end
        end
        if (re)
            rdata <= mem[raddr];
    end
endmodule

// 64-Entry Zero-Bubble Branch Target Buffer + 8-Entry Return Address Stack (~70 LUTs)
// GK-6: 1R1W SDP LUTRAM (eliminates 3rd SPO read port up_old -> packs into RAM64M8, clears RTGT-1#1!).
// Combinational lookup in IF0 delivers 1.0-cycle taken branches (b, bl, bc, bdnz, blr)!
module gekko_btb_ras (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        inval_all,

    // IF0 combinational lookup
    input  logic [31:0] lookup_pc,
    output logic        pred_taken,
    output logic [31:0] pred_target,
    output logic        pred_hit,
    output logic [1:0]  pred_cnt,

    // EX branch resolution / training (carries IF0 pred_hit/pred_cnt to avoid 2nd LUTRAM read port!)
    input  logic        upd_valid,
    input  logic        upd_is_br,      // 1 = branch instruction, 0 = non-branch (clear stale SMC entry!)
    input  logic        upd_is_call,    // 1 = bl / bcl (push RAS)
    input  logic        upd_is_ret,     // 1 = blr (pop RAS)
    input  logic        upd_taken,
    input  logic        upd_old_hit,
    input  logic [1:0]  upd_old_cnt,
    input  logic [31:0] upd_pc,
    input  logic [31:0] upd_target
);
    // 64-entry 1R1W SDP LUTRAM: {tag[23:0], target[29:0], pred[1:0], is_ret} = 57 bits
    (* ram_style = "distributed" *) logic [56:0] btb_mem [0:63];
    logic [63:0] btb_valid;

    // 8-entry Return Address Stack
    logic [29:0] ras [0:7];
    logic [2:0]  ras_ptr;
    logic [3:0]  ras_cnt;

    wire [5:0]  lk_idx  = lookup_pc[7:2];
    wire [56:0] lk_ent  = btb_mem[lk_idx];
    wire [23:0] lk_tag  = lk_ent[56:33];
    wire [29:0] lk_tgt  = lk_ent[32:3];
    wire [1:0]  lk_pred = lk_ent[2:1];
    wire        lk_ret  = lk_ent[0];

    wire lk_hit = btb_valid[lk_idx] && (lk_tag == lookup_pc[31:8]);
    wire [2:0] ras_top_idx = ras_ptr - 3'd1;
    wire [29:0] ras_top    = ras[ras_top_idx];

    assign pred_hit    = lk_hit;
    assign pred_cnt    = lk_pred;
    assign pred_taken  = lk_hit && lk_pred[1];
    assign pred_target = (lk_ret && (ras_cnt != 4'd0)) ? {ras_top, 2'b00} : {lk_tgt, 2'b00};

    // Update counter using pipelined IF0 lookup hit/counter (zero extra LUTRAM read port!)
    wire [5:0]  up_idx   = upd_pc[7:2];
    wire        up_hit   = upd_old_hit && btb_valid[up_idx];
    wire [1:0]  up_cnt_o = upd_old_cnt;

    logic [1:0] up_cnt_n;
    always_comb begin
        if (up_hit) begin
            if (upd_taken)
                up_cnt_n = (up_cnt_o == 2'b11) ? 2'b11 : (up_cnt_o + 2'b01);
            else
                up_cnt_n = (up_cnt_o == 2'b00) ? 2'b00 : (up_cnt_o - 2'b01);
        end else begin
            // Newly allocated taken branch starts at weakly taken (2'b10) so loops predict immediately!
            up_cnt_n = upd_taken ? 2'b10 : 2'b01;
        end
    end

    wire btb_we = !inval_all && upd_valid && upd_is_br && (upd_taken || up_hit);

    always_ff @(posedge clk) begin
        if (btb_we) begin
            btb_mem[up_idx] <= {upd_pc[31:8], upd_target[31:2], up_cnt_n, upd_is_ret};
        end
    end

    integer ri;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            btb_valid <= 64'd0;
            ras_ptr   <= 3'd0;
            ras_cnt   <= 4'd0;
            for (ri = 0; ri < 8; ri = ri + 1) ras[ri] <= 30'd0;
        end else if (inval_all) begin
            btb_valid <= 64'd0;
            ras_ptr   <= 3'd0;
            ras_cnt   <= 4'd0;
        end else if (upd_valid) begin
            if (!upd_is_br) begin
                // Self-modifying code cleared a former branch -> clear stale BTB entry!
                if (up_hit) btb_valid[up_idx] <= 1'b0;
            end else begin
                if (upd_taken) btb_valid[up_idx] <= 1'b1;
                if (upd_is_call && upd_taken) begin
                    ras[ras_ptr] <= upd_pc[31:2] + 30'd1;
                    ras_ptr      <= ras_ptr + 3'd1;
                    if (ras_cnt < 4'd8) ras_cnt <= ras_cnt + 4'd1;
                end else if (upd_is_ret && upd_taken && (ras_cnt != 4'd0)) begin
                    ras_ptr <= ras_ptr - 3'd1;
                    ras_cnt <= ras_cnt - 4'd1;
                end
            end
        end
    end
endmodule
