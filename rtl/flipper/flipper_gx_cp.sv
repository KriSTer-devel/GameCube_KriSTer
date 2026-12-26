// flipper_gx_cp.sv — Flipper GX Command Processor (0xCC00_0000) & Pixel Engine (0xCC00_1000)
// Parses authentic Nintendo GameCube GX FIFO command streams from the Write-Gather Pipe:
//   0x00 NOP, 0x08 LOAD_CP (VCD/VAT), 0x10 LOAD_XF (Viewport/Matrix), 0x61 LOAD_BP (Clear/ZMode/
//   Scissor/Copy/DrawDone/Token), 0x80..0xBF DRAW (Quads/Tris/TriStrip/TriFan with S16/U16/F32
//   XYZ and RGB888/RGBA8888/RGB565 direct colors) -> dispatches directly to 56-URAM288 flipper_gx_efb!
`timescale 1ns / 1ps

module flipper_gx_cp
    import gc_types_pkg::*;
(
    input  logic        clk,
    input  logic        rst_n,

    // CP 16-bit MMIO Bus (0xCC00_0000..0xCC00_007E)
    input  logic        cp_mmio_req,
    input  logic        cp_mmio_we,
    input  logic [11:0] cp_mmio_off,
    input  logic [15:0] cp_mmio_wdata,
    output logic [15:0] cp_mmio_rdata,

    // PE 16-bit MMIO Bus (0xCC00_1000..0xCC00_101E)
    input  logic        pe_mmio_req,
    input  logic        pe_mmio_we,
    input  logic [11:0] pe_mmio_off,
    input  logic [15:0] pe_mmio_wdata,
    output logic [15:0] pe_mmio_rdata,

    // Byte Stream Input from gekko_wgp
    input  logic        fifo_valid,
    input  logic [7:0]  fifo_byte,
    output logic        fifo_ready,

    // Outputs to flipper_gx_efb
    output logic        tri_valid,
    input  logic        tri_ready,
    output gx_tri_t     tri_out,

    output logic        bp_z_enable,
    output logic [2:0]  bp_z_func,
    output logic        bp_z_update,
    output logic        bp_color_update,
    output logic [1:0]  bp_cull_mode,
    output logic [9:0]  bp_scissor_x0,
    output logic [9:0]  bp_scissor_y0,
    output logic [9:0]  bp_scissor_x1,
    output logic [9:0]  bp_scissor_y1,

    output logic        copy_start,
    output logic        copy_to_xfb,
    output logic        copy_clear,
    output logic [9:0]  copy_src_x,
    output logic [9:0]  copy_src_y,
    output logic [9:0]  copy_w,
    output logic [9:0]  copy_h,
    output logic [24:0] copy_dst_addr,
    output logic [15:0] copy_stride,
    output logic [7:0]  clear_r,
    output logic [7:0]  clear_g,
    output logic [7:0]  clear_b,
    output logic [23:0] clear_z,
    input  logic        efb_busy,

    // Interrupt Outputs to PI
    output logic        cp_irq,
    output logic        pe_token_irq,
    output logic        pe_finish_irq
);

    // -------------------------------------------------------------------------
    // CP & PE MMIO Registers
    // -------------------------------------------------------------------------
    logic [15:0] cp_cr;
    logic [15:0] cp_fifo_regs [0:15]; // 0x20..0x3E
    logic [15:0] pe_zconf, pe_aconf, pe_dalpha, pe_amode, pe_ablend;
    logic        pe_token_en, pe_finish_en;
    logic        pe_token_pending, pe_finish_pending;
    logic [15:0] pe_token_val;

    assign cp_irq        = 1'b0;
    assign pe_token_irq  = pe_token_pending  & pe_token_en;
    assign pe_finish_irq = pe_finish_pending & pe_finish_en;

    typedef enum logic [3:0] {
        P_OP,
        P_LOAD_CP_REG,
        P_LOAD_CP_VAL,
        P_LOAD_XF_HDR,
        P_LOAD_XF_DATA,
        P_LOAD_BP,
        P_DRAW_CNT,
        P_DRAW_VTX,
        P_EMIT_TRI,
        P_EMIT_QUAD2,
        P_WAIT_EFB_COPY,
        P_WAIT_EFB_DONE,
        P_WAIT_EFB_TOKEN
    } parse_st_t;

    parse_st_t pst;

    // CP Status (0x00): bit 2 = GP idle, bit 3 = GP cmd idle
    wire cp_is_idle = (pst == P_OP) && !fifo_valid && !efb_busy;
    wire [15:0] cp_status_val = {12'd0, cp_is_idle, cp_is_idle, 2'b00};

    // -------------------------------------------------------------------------
    // CP / XF / BP Internal Pipeline State
    // -------------------------------------------------------------------------
    logic [31:0] vcd_lo, vcd_hi;
    logic [31:0] vat_a [0:7];
    logic [31:0] xf_viewport [0:5]; // 0x101A..0x101F
    logic [9:0]  sc_raw_x0, sc_raw_y0, sc_raw_x1, sc_raw_y1;
    logic [9:0]  sc_ofs_x, sc_ofs_y;

    assign bp_scissor_x0 = (sc_raw_x0 >= sc_ofs_x) ? (sc_raw_x0 - sc_ofs_x) : 10'd0;
    assign bp_scissor_y0 = (sc_raw_y0 >= sc_ofs_y) ? (sc_raw_y0 - sc_ofs_y) : 10'd0;
    assign bp_scissor_x1 = (sc_raw_x1 >= sc_ofs_x) ? (sc_raw_x1 - sc_ofs_x) : 10'd639;
    assign bp_scissor_y1 = (sc_raw_y1 >= sc_ofs_y) ? (sc_raw_y1 - sc_ofs_y) : 10'd479;

    // -------------------------------------------------------------------------
    // Synthesizable IEEE-754 F32 -> Signed 16-bit Integer Helper (for F32 pos)
    // -------------------------------------------------------------------------
    function automatic logic signed [15:0] fp32_to_i16(input logic [31:0] f);
        logic        s;
        logic [7:0]  e;
        logic [23:0] m;
        logic [15:0] mag;
        int          sh;
        begin
            s = f[31]; e = f[30:23]; m = {1'b1, f[22:0]};
            if (e < 8'd127) begin
                mag = 16'd0;
            end else if (e >= 8'd142) begin
                mag = 16'h7FFF;
            end else begin
                sh  = int'(e) - 127;
                mag = 16'((m >> (23 - sh)));
            end
            fp32_to_i16 = s ? -$signed(mag) : $signed(mag);
        end
    endfunction

    // -------------------------------------------------------------------------
    // GX FIFO Command Parser State Machine
    // -------------------------------------------------------------------------
    // parse_st_t / pst declared above for zero forward-reference warnings

    // Working parser regs
    logic [7:0]  cur_op;
    logic [7:0]  cp_reg_addr;
    logic [31:0] shift_w;
    logic [2:0]  byte_cnt;
    logic [15:0] xf_words_rem;
    logic [15:0] xf_cur_addr;
    logic [23:0] pending_bp_val;
    logic [15:0] pending_token_val;

    // Draw & Primitive Assembly State
    logic [2:0]  draw_prim;
    logic [2:0]  draw_vat;
    logic [15:0] draw_vtx_rem;
    logic [15:0] draw_vtx_idx;
    logic [1:0]  tri_slot;
    logic [4:0]  vtx_bytes_total;
    logic [4:0]  vtx_byte_pos;
    logic [7:0]  vtx_buf [0:19]; // Up to 20 bytes per direct vertex (F32 XYZ + RGBA8888 = 16B)

    // 4-vertex ring for Quads / Tris / Strips / Fans
    logic signed [15:0] pv_x [0:3], pv_y [0:3];
    logic [23:0]        pv_z [0:3];
    logic [7:0]         pv_r [0:3], pv_g [0:3], pv_b [0:3];

    // Vertex format decode for current VAT
    wire [31:0] cur_vat_a  = vat_a[draw_vat];
    wire        pos_is_xyz = cur_vat_a[0];
    wire [2:0]  pos_fmt    = cur_vat_a[3:1];
    wire [1:0]  clr0_mode  = vcd_lo[14:13];
    wire [2:0]  clr0_fmt   = cur_vat_a[16:14];

    logic [4:0] pos_bytes, clr_bytes;
    always_comb begin
        case (pos_fmt)
            3'd0, 3'd1: pos_bytes = pos_is_xyz ? 5'd3 : 5'd2;
            3'd2, 3'd3: pos_bytes = pos_is_xyz ? 5'd6 : 5'd4;
            3'd4:       pos_bytes = pos_is_xyz ? 5'd12 : 5'd8;
            default:    pos_bytes = 5'd6;
        endcase
        if (clr0_mode == 2'd1) begin
            case (clr0_fmt)
                3'd0:       clr_bytes = 5'd2; // RGB565
                3'd1:       clr_bytes = 5'd3; // RGB888
                3'd2, 3'd5: clr_bytes = 5'd4; // RGB888X / RGBA8888
                default:    clr_bytes = 5'd4;
            endcase
        end else begin
            clr_bytes = 5'd0;
        end
    end

    // Ready to consume FIFO byte only in byte-reading states
    assign fifo_ready = (pst == P_OP) || (pst == P_LOAD_CP_REG) || (pst == P_LOAD_CP_VAL) ||
                        (pst == P_LOAD_XF_HDR) || (pst == P_LOAD_XF_DATA) || (pst == P_LOAD_BP) ||
                        (pst == P_DRAW_CNT) || (pst == P_DRAW_VTX);

    // Combinational vertex unpack from vtx_buf
    logic signed [15:0] dec_x, dec_y;
    logic [23:0]        dec_z;
    logic [7:0]         dec_r, dec_g, dec_b;
    logic [15:0]        c565;
    logic [31:0]        fx_w, fy_w, fz_w;
    logic signed [15:0] fz_i;

    always_comb begin
        // Default values
        dec_x = 16'sd0; dec_y = 16'sd0; dec_z = 24'h80_0000;
        dec_r = 8'hFF;  dec_g = 8'hFF;  dec_b = 8'hFF;

        if (pos_fmt == 3'd4) begin
            fx_w  = {vtx_buf[0], vtx_buf[1], vtx_buf[2], vtx_buf[3]};
            fy_w  = {vtx_buf[4], vtx_buf[5], vtx_buf[6], vtx_buf[7]};
            dec_x = fp32_to_i16(fx_w);
            dec_y = fp32_to_i16(fy_w);
            if (pos_is_xyz) begin
                fz_w  = {vtx_buf[8], vtx_buf[9], vtx_buf[10], vtx_buf[11]};
                fz_i  = fp32_to_i16(fz_w);
                dec_z = (fz_i < 16'sd0) ? 24'd0 : {fz_i[15:0], 8'h00};
            end
        end else begin
            // S16 / U16
            dec_x = $signed({vtx_buf[0], vtx_buf[1]});
            dec_y = $signed({vtx_buf[2], vtx_buf[3]});
            if (pos_is_xyz)
                dec_z = {vtx_buf[4], vtx_buf[5], 8'h00};
        end

        if (clr0_mode == 2'd1) begin
            case (clr0_fmt)
                3'd0: begin // RGB565
                    c565  = {vtx_buf[pos_bytes], vtx_buf[pos_bytes + 5'd1]};
                    dec_r = {c565[15:11], c565[15:13]};
                    dec_g = {c565[10:5],  c565[10:9]};
                    dec_b = {c565[4:0],   c565[4:2]};
                end
                default: begin // RGB888 / RGB888X / RGBA8888
                    dec_r = vtx_buf[pos_bytes];
                    dec_g = vtx_buf[pos_bytes + 5'd1];
                    dec_b = vtx_buf[pos_bytes + 5'd2];
                end
            endcase
        end
    end

    integer k;
    logic [31:0] full_w;
    logic [7:0]  bp_id;
    logic [23:0] bp_val;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pst <= P_OP;
            cp_cr <= 16'd0;
            for (k = 0; k < 16; k = k + 1) cp_fifo_regs[k] <= 16'd0;
            pe_zconf <= 16'd0; pe_aconf <= 16'd0; pe_dalpha <= 16'd0;
            pe_amode <= 16'd0; pe_ablend <= 16'd0;
            pe_token_en       <= 1'b0;
            pe_finish_en      <= 1'b0;
            pe_token_pending  <= 1'b0;
            pe_finish_pending <= 1'b0;
            pe_token_val      <= 16'd0;

            vcd_lo <= 32'h0000_2200; // Default: POS=Direct, CLR0=Direct
            vcd_hi <= 32'd0;
            for (k = 0; k < 8; k = k + 1) vat_a[k] <= 32'h0000_C007; // XYZ S16 + RGB888
            for (k = 0; k < 6; k = k + 1) xf_viewport[k] <= 32'd0;

            bp_z_enable     <= 1'b1;
            bp_z_func       <= 3'd3; // LEQUAL
            bp_z_update     <= 1'b1;
            bp_color_update <= 1'b1;
            bp_cull_mode    <= 2'd0; // NONE
            sc_raw_x0       <= 10'd0;   sc_raw_y0 <= 10'd0;
            sc_raw_x1       <= 10'd639; sc_raw_y1 <= 10'd479;
            sc_ofs_x        <= 10'd0;   sc_ofs_y  <= 10'd0;

            copy_start      <= 1'b0;
            copy_to_xfb     <= 1'b0;
            copy_clear      <= 1'b0;
            copy_src_x      <= 10'd0;
            copy_src_y      <= 10'd0;
            copy_w          <= 10'd640;
            copy_h          <= 10'd480;
            copy_dst_addr   <= 25'd0;
            copy_stride     <= 16'd1280;
            clear_r         <= 8'd0;
            clear_g         <= 8'd0;
            clear_b         <= 8'd0;
            clear_z         <= 24'hFF_FFFF;

            tri_valid       <= 1'b0;
            tri_out         <= '0;
            cur_op          <= 8'd0;
            cp_reg_addr     <= 8'd0;
            shift_w         <= 32'd0;
            byte_cnt        <= 3'd0;
            xf_words_rem    <= 16'd0;
            xf_cur_addr     <= 16'd0;
            pending_bp_val  <= 24'd0;
            pending_token_val <= 16'd0;
            draw_prim       <= 3'd0;
            draw_vat        <= 3'd0;
            draw_vtx_rem    <= 16'd0;
            draw_vtx_idx    <= 16'd0;
            tri_slot        <= 2'd0;
            vtx_bytes_total <= 5'd0;
            vtx_byte_pos    <= 5'd0;
            for (k = 0; k < 20; k = k + 1) vtx_buf[k] <= 8'd0;
            for (k = 0; k < 4; k = k + 1) begin
                pv_x[k] <= 0; pv_y[k] <= 0; pv_z[k] <= 0;
                pv_r[k] <= 0; pv_g[k] <= 0; pv_b[k] <= 0;
            end
        end else begin
            copy_start <= 1'b0;

            // CP MMIO Writes
            if (cp_mmio_req && cp_mmio_we) begin
                if (cp_mmio_off[6:1] == 6'h01)
                    cp_cr <= cp_mmio_wdata & 16'h003F;
                else if (cp_mmio_off[6:1] >= 6'h10 && cp_mmio_off[6:1] <= 6'h1F)
                    cp_fifo_regs[cp_mmio_off[4:1]] <= cp_mmio_wdata;
            end

            // PE MMIO Writes (authentic Wii/GC measured PE 0x0A behavior!)
            if (pe_mmio_req && pe_mmio_we) begin
                case (pe_mmio_off[4:1])
                    4'h0: pe_zconf  <= pe_mmio_wdata;
                    4'h1: pe_aconf  <= pe_mmio_wdata;
                    4'h2: pe_dalpha <= pe_mmio_wdata;
                    4'h3: pe_amode  <= pe_mmio_wdata;
                    4'h4: pe_ablend <= pe_mmio_wdata;
                    4'h5: begin // 0x0A PE_ISR: [0]=TOKEN_EN, [1]=FINISH_EN, [2]=TOKEN_ACK(W1C), [3]=FINISH_ACK(W1C)
                        pe_token_en  <= pe_mmio_wdata[0];
                        pe_finish_en <= pe_mmio_wdata[1];
                        if (pe_mmio_wdata[2]) pe_token_pending  <= 1'b0;
                        if (pe_mmio_wdata[3]) pe_finish_pending <= 1'b0;
                    end
                    default: ;
                endcase
            end

            // GX FIFO Command Parser FSM
            case (pst)
                P_OP: begin
                    if (fifo_valid) begin
                        cur_op <= fifo_byte;
                        if (fifo_byte == GXC_NOP || fifo_byte == GXC_INVAL_VTX) begin
                            pst <= P_OP;
                        end else if (fifo_byte == GXC_LOAD_CP) begin
                            pst <= P_LOAD_CP_REG;
                        end else if (fifo_byte == GXC_LOAD_XF) begin
                            byte_cnt <= 3'd0;
                            pst      <= P_LOAD_XF_HDR;
                        end else if (fifo_byte == GXC_LOAD_BP) begin
                            byte_cnt <= 3'd0;
                            pst      <= P_LOAD_BP;
                        end else if (fifo_byte[7] == 1'b1) begin
                            draw_prim <= fifo_byte[5:3];
                            draw_vat  <= fifo_byte[2:0];
                            byte_cnt  <= 3'd0;
                            pst       <= P_DRAW_CNT;
                        end
                    end
                end

                P_LOAD_CP_REG: begin
                    if (fifo_valid) begin
                        cp_reg_addr <= fifo_byte;
                        byte_cnt    <= 3'd0;
                        pst         <= P_LOAD_CP_VAL;
                    end
                end

                P_LOAD_CP_VAL: begin
                    if (fifo_valid) begin
                        full_w  = {shift_w[23:0], fifo_byte};
                        shift_w <= full_w;
                        if (byte_cnt == 3'd3) begin
                            if (cp_reg_addr == 8'h50)      vcd_lo <= full_w;
                            else if (cp_reg_addr == 8'h60) vcd_hi <= full_w;
                            else if (cp_reg_addr[7:3] == 5'b01110) // 0x70..0x77 VAT_A
                                vat_a[cp_reg_addr[2:0]] <= full_w;
                            pst <= P_OP;
                        end else begin
                            byte_cnt <= byte_cnt + 3'd1;
                        end
                    end
                end

                P_LOAD_XF_HDR: begin
                    if (fifo_valid) begin
                        full_w  = {shift_w[23:0], fifo_byte};
                        shift_w <= full_w;
                        if (byte_cnt == 3'd3) begin
                            xf_words_rem <= full_w[31:16] + 16'd1;
                            xf_cur_addr  <= full_w[15:0];
                            byte_cnt     <= 3'd0;
                            pst          <= P_LOAD_XF_DATA;
                        end else begin
                            byte_cnt <= byte_cnt + 3'd1;
                        end
                    end
                end

                P_LOAD_XF_DATA: begin
                    if (fifo_valid) begin
                        full_w  = {shift_w[23:0], fifo_byte};
                        shift_w <= full_w;
                        if (byte_cnt == 3'd3) begin
                            if (xf_cur_addr >= 16'h101A && xf_cur_addr <= 16'h101F)
                                xf_viewport[3'(xf_cur_addr - 16'h101A)] <= full_w;
                            xf_cur_addr <= xf_cur_addr + 16'd1;
                            byte_cnt    <= 3'd0;
                            if (xf_words_rem <= 16'd1)
                                pst <= P_OP;
                            else
                                xf_words_rem <= xf_words_rem - 16'd1;
                        end else begin
                            byte_cnt <= byte_cnt + 3'd1;
                        end
                    end
                end

                P_LOAD_BP: begin
                    if (fifo_valid) begin
                        full_w  = {shift_w[23:0], fifo_byte};
                        shift_w <= full_w;
                        if (byte_cnt == 3'd3) begin
                            bp_id  = full_w[31:24];
                            bp_val = full_w[23:0];
                            pst    <= P_OP;
                            case (bp_id)
                                BP_GENMODE:    bp_cull_mode    <= bp_val[15:14];
                                BP_SCISSOR_TL: begin sc_raw_y0 <= bp_val[9:0]; sc_raw_x0 <= bp_val[21:12]; end
                                BP_SCISSOR_BR: begin sc_raw_y1 <= bp_val[9:0]; sc_raw_x1 <= bp_val[21:12]; end
                                8'h59:         begin sc_ofs_x  <= {bp_val[8:0], 1'b0}; sc_ofs_y <= {bp_val[18:10], 1'b0}; end
                                BP_ZMODE:      begin bp_z_enable <= bp_val[0]; bp_z_func <= bp_val[3:1]; bp_z_update <= bp_val[4]; end
                                BP_BLEND:      bp_color_update <= bp_val[3];
                                BP_COPY_SRC:   begin copy_src_x <= bp_val[9:0]; copy_src_y <= bp_val[19:10]; end
                                BP_COPY_SIZE:  begin copy_w <= bp_val[9:0] + 10'd1; copy_h <= bp_val[19:10] + 10'd1; end
                                BP_COPY_DST:   copy_dst_addr <= {bp_val[19:0], 5'b00000};
                                BP_COPY_STRIDE: copy_stride  <= {bp_val[10:0], 5'b00000};
                                BP_CLEAR_AR:   clear_r       <= bp_val[7:0];
                                BP_CLEAR_GB:   begin clear_g <= bp_val[15:8]; clear_b <= bp_val[7:0]; end
                                BP_CLEAR_Z:    clear_z       <= bp_val[23:0];
                                BP_COPY: begin
                                    pending_bp_val <= bp_val;
                                    pst            <= P_WAIT_EFB_COPY;
                                end
                                BP_DRAW_DONE: begin
                                    pst <= P_WAIT_EFB_DONE;
                                end
                                BP_TOKEN: begin
                                    pe_token_val <= bp_val[15:0];
                                end
                                BP_TOKEN_INT: begin
                                    pending_token_val <= bp_val[15:0];
                                    pst               <= P_WAIT_EFB_TOKEN;
                                end
                                default: ;
                            endcase
                        end else begin
                            byte_cnt <= byte_cnt + 3'd1;
                        end
                    end
                end

                P_WAIT_EFB_COPY: begin
                    if (!efb_busy) begin
                        copy_start  <= 1'b1;
                        copy_to_xfb <= pending_bp_val[14];
                        copy_clear  <= pending_bp_val[11];
                        pst         <= P_OP;
                    end
                end

                P_WAIT_EFB_DONE: begin
                    if (!efb_busy && !copy_start && !tri_valid) begin
                        pe_finish_pending <= 1'b1;
                        pst               <= P_OP;
                    end
                end

                P_WAIT_EFB_TOKEN: begin
                    if (!efb_busy && !copy_start && !tri_valid) begin
                        pe_token_val     <= pending_token_val;
                        pe_token_pending <= 1'b1;
                        pst              <= P_OP;
                    end
                end

                // -------------------------------------------------------------
                // DRAW COMMANDS (0x80..0xBF)
                // -------------------------------------------------------------
                P_DRAW_CNT: begin
                    if (fifo_valid) begin
                        shift_w <= {shift_w[23:0], fifo_byte};
                        if (byte_cnt == 3'd1) begin
                            draw_vtx_rem    <= {shift_w[7:0], fifo_byte};
                            draw_vtx_idx    <= 16'd0;
                            tri_slot        <= 2'd0;
            tri_slot        <= 2'd0;
                            vtx_byte_pos    <= 5'd0;
                            vtx_bytes_total <= pos_bytes + clr_bytes;
                            if ({shift_w[7:0], fifo_byte} == 16'd0)
                                pst <= P_OP;
                            else
                                pst <= P_DRAW_VTX;
                        end else begin
                            byte_cnt <= byte_cnt + 3'd1;
                        end
                    end
                end

                P_DRAW_VTX: begin
                    if (fifo_valid) begin
                        vtx_buf[vtx_byte_pos] <= fifo_byte;
                        if (vtx_byte_pos + 5'd1 >= vtx_bytes_total) begin
                            // Vertex complete! Wait 1 cycle or unpack via next-cycle register:
                            // Actually vtx_buf[last] is written this cycle, so let's capture on state transition!
                            // Wait: to keep combinational unpack 100% glitch-free, let's capture in a dedicated unpack step!
                            vtx_byte_pos <= 5'd0;
                            pst          <= P_EMIT_TRI;
                        end else begin
                            vtx_byte_pos <= vtx_byte_pos + 5'd1;
                        end
                    end
                end

                P_EMIT_TRI: begin
                    // All bytes of current vertex are now settled in vtx_buf[0..total-1]!
                    if (!tri_valid) begin
                        // Push decoded vertex into primitive assembly slots
                        case (draw_prim)
                            GX_PRIM_TRIS: begin
                                pv_x[tri_slot] <= dec_x;
                                pv_y[tri_slot] <= dec_y;
                                pv_z[tri_slot] <= dec_z;
                                pv_r[tri_slot] <= dec_r;
                                pv_g[tri_slot] <= dec_g;
                                pv_b[tri_slot] <= dec_b;
                                if (tri_slot == 2'd2) begin
                                    tri_slot   <= 2'd0;
                                    tri_out.x0 <= pv_x[0]; tri_out.y0 <= pv_y[0]; tri_out.z0 <= pv_z[0];
                                    tri_out.r0 <= pv_r[0]; tri_out.g0 <= pv_g[0]; tri_out.b0 <= pv_b[0];
                                    tri_out.x1 <= pv_x[1]; tri_out.y1 <= pv_y[1]; tri_out.z1 <= pv_z[1];
                                    tri_out.r1 <= pv_r[1]; tri_out.g1 <= pv_g[1]; tri_out.b1 <= pv_b[1];
                                    tri_out.x2 <= dec_x;   tri_out.y2 <= dec_y;   tri_out.z2 <= dec_z;
                                    tri_out.r2 <= dec_r;   tri_out.g2 <= dec_g;   tri_out.b2 <= dec_b;
                                    tri_valid  <= 1'b1;
                                end else begin
                                    tri_slot     <= tri_slot + 2'd1;
                                    draw_vtx_idx <= draw_vtx_idx + 16'd1;
                                    draw_vtx_rem <= draw_vtx_rem - 16'd1;
                                    pst          <= (draw_vtx_rem <= 16'd1) ? P_OP : P_DRAW_VTX;
                                end
                            end

                            GX_PRIM_QUADS, GX_PRIM_QUADS2: begin
                                pv_x[draw_vtx_idx[1:0]] <= dec_x;
                                pv_y[draw_vtx_idx[1:0]] <= dec_y;
                                pv_z[draw_vtx_idx[1:0]] <= dec_z;
                                pv_r[draw_vtx_idx[1:0]] <= dec_r;
                                pv_g[draw_vtx_idx[1:0]] <= dec_g;
                                pv_b[draw_vtx_idx[1:0]] <= dec_b;
                                if (draw_vtx_idx[1:0] == 2'd3) begin
                                    // Emit Tri 1: (v0, v1, v2)
                                    tri_out.x0 <= pv_x[0]; tri_out.y0 <= pv_y[0]; tri_out.z0 <= pv_z[0];
                                    tri_out.r0 <= pv_r[0]; tri_out.g0 <= pv_g[0]; tri_out.b0 <= pv_b[0];
                                    tri_out.x1 <= pv_x[1]; tri_out.y1 <= pv_y[1]; tri_out.z1 <= pv_z[1];
                                    tri_out.r1 <= pv_r[1]; tri_out.g1 <= pv_g[1]; tri_out.b1 <= pv_b[1];
                                    tri_out.x2 <= pv_x[2]; tri_out.y2 <= pv_y[2]; tri_out.z2 <= pv_z[2];
                                    tri_out.r2 <= pv_r[2]; tri_out.g2 <= pv_g[2]; tri_out.b2 <= pv_b[2];
                                    tri_valid  <= 1'b1;
                                    pst        <= P_EMIT_QUAD2;
                                end else begin
                                    draw_vtx_idx <= draw_vtx_idx + 16'd1;
                                    draw_vtx_rem <= draw_vtx_rem - 16'd1;
                                    pst          <= (draw_vtx_rem <= 16'd1) ? P_OP : P_DRAW_VTX;
                                end
                            end

                            GX_PRIM_TRISTRIP: begin
                                if (draw_vtx_idx == 16'd0) begin
                                    pv_x[0] <= dec_x; pv_y[0] <= dec_y; pv_z[0] <= dec_z;
                                    pv_r[0] <= dec_r; pv_g[0] <= dec_g; pv_b[0] <= dec_b;
                                    draw_vtx_idx <= 16'd1;
                                    draw_vtx_rem <= draw_vtx_rem - 16'd1;
                                    pst          <= (draw_vtx_rem <= 16'd1) ? P_OP : P_DRAW_VTX;
                                end else if (draw_vtx_idx == 16'd1) begin
                                    pv_x[1] <= dec_x; pv_y[1] <= dec_y; pv_z[1] <= dec_z;
                                    pv_r[1] <= dec_r; pv_g[1] <= dec_g; pv_b[1] <= dec_b;
                                    draw_vtx_idx <= 16'd2;
                                    draw_vtx_rem <= draw_vtx_rem - 16'd1;
                                    pst          <= (draw_vtx_rem <= 16'd1) ? P_OP : P_DRAW_VTX;
                                end else begin
                                    tri_out.x0 <= pv_x[0]; tri_out.y0 <= pv_y[0]; tri_out.z0 <= pv_z[0];
                                    tri_out.r0 <= pv_r[0]; tri_out.g0 <= pv_g[0]; tri_out.b0 <= pv_b[0];
                                    tri_out.x1 <= pv_x[1]; tri_out.y1 <= pv_y[1]; tri_out.z1 <= pv_z[1];
                                    tri_out.r1 <= pv_r[1]; tri_out.g1 <= pv_g[1]; tri_out.b1 <= pv_b[1];
                                    tri_out.x2 <= dec_x;   tri_out.y2 <= dec_y;   tri_out.z2 <= dec_z;
                                    tri_out.r2 <= dec_r;   tri_out.g2 <= dec_g;   tri_out.b2 <= dec_b;
                                    tri_valid  <= 1'b1;
                                    pv_x[0] <= pv_x[1]; pv_y[0] <= pv_y[1]; pv_z[0] <= pv_z[1];
                                    pv_r[0] <= pv_r[1]; pv_g[0] <= pv_g[1]; pv_b[0] <= pv_b[1];
                                    pv_x[1] <= dec_x;   pv_y[1] <= dec_y;   pv_z[1] <= dec_z;
                                    pv_r[1] <= dec_r;   pv_g[1] <= dec_g;   pv_b[1] <= dec_b;
                                end
                            end

                            GX_PRIM_TRIFAN: begin
                                if (draw_vtx_idx == 16'd0) begin
                                    pv_x[0] <= dec_x; pv_y[0] <= dec_y; pv_z[0] <= dec_z;
                                    pv_r[0] <= dec_r; pv_g[0] <= dec_g; pv_b[0] <= dec_b;
                                    draw_vtx_idx <= 16'd1;
                                    draw_vtx_rem <= draw_vtx_rem - 16'd1;
                                    pst          <= (draw_vtx_rem <= 16'd1) ? P_OP : P_DRAW_VTX;
                                end else if (draw_vtx_idx == 16'd1) begin
                                    pv_x[1] <= dec_x; pv_y[1] <= dec_y; pv_z[1] <= dec_z;
                                    pv_r[1] <= dec_r; pv_g[1] <= dec_g; pv_b[1] <= dec_b;
                                    draw_vtx_idx <= 16'd2;
                                    draw_vtx_rem <= draw_vtx_rem - 16'd1;
                                    pst          <= (draw_vtx_rem <= 16'd1) ? P_OP : P_DRAW_VTX;
                                end else begin
                                    tri_out.x0 <= pv_x[0]; tri_out.y0 <= pv_y[0]; tri_out.z0 <= pv_z[0];
                                    tri_out.r0 <= pv_r[0]; tri_out.g0 <= pv_g[0]; tri_out.b0 <= pv_b[0];
                                    tri_out.x1 <= pv_x[1]; tri_out.y1 <= pv_y[1]; tri_out.z1 <= pv_z[1];
                                    tri_out.r1 <= pv_r[1]; tri_out.g1 <= pv_g[1]; tri_out.b1 <= pv_b[1];
                                    tri_out.x2 <= dec_x;   tri_out.y2 <= dec_y;   tri_out.z2 <= dec_z;
                                    tri_out.r2 <= dec_r;   tri_out.g2 <= dec_g;   tri_out.b2 <= dec_b;
                                    tri_valid  <= 1'b1;
                                    pv_x[1] <= dec_x; pv_y[1] <= dec_y; pv_z[1] <= dec_z;
                                    pv_r[1] <= dec_r; pv_g[1] <= dec_g; pv_b[1] <= dec_b;
                                end
                            end

                            default: begin
                                draw_vtx_idx <= draw_vtx_idx + 16'd1;
                                draw_vtx_rem <= draw_vtx_rem - 16'd1;
                                pst          <= (draw_vtx_rem <= 16'd1) ? P_OP : P_DRAW_VTX;
                            end
                        endcase
                    end else if (tri_ready) begin
                        tri_valid    <= 1'b0;
                        draw_vtx_idx <= draw_vtx_idx + 16'd1;
                        draw_vtx_rem <= draw_vtx_rem - 16'd1;
                        pst          <= (draw_vtx_rem <= 16'd1) ? P_OP : P_DRAW_VTX;
                    end
                end

                P_EMIT_QUAD2: begin
                    // Wait for Tri 1 acceptance, then emit Tri 2: (v0, v2, v3)
                    if (tri_valid && tri_ready) begin
                        tri_out.x0 <= pv_x[0]; tri_out.y0 <= pv_y[0]; tri_out.z0 <= pv_z[0];
                        tri_out.r0 <= pv_r[0]; tri_out.g0 <= pv_g[0]; tri_out.b0 <= pv_b[0];
                        tri_out.x1 <= pv_x[2]; tri_out.y1 <= pv_y[2]; tri_out.z1 <= pv_z[2];
                        tri_out.r1 <= pv_r[2]; tri_out.g1 <= pv_g[2]; tri_out.b1 <= pv_b[2];
                        tri_out.x2 <= pv_x[3]; tri_out.y2 <= pv_y[3]; tri_out.z2 <= pv_z[3];
                        tri_out.r2 <= pv_r[3]; tri_out.g2 <= pv_g[3]; tri_out.b2 <= pv_b[3];
                        tri_valid  <= 1'b1;
                        pst        <= P_EMIT_TRI;
                    end
                end

                default: pst <= P_OP;
            endcase
        end
    end

    // CP MMIO Read Mux
    always_comb begin
        case (cp_mmio_off[6:1])
            6'h00: cp_mmio_rdata = cp_status_val;
            6'h01: cp_mmio_rdata = cp_cr;
            default: begin
                if (cp_mmio_off[6:1] >= 6'h10 && cp_mmio_off[6:1] <= 6'h1F)
                    cp_mmio_rdata = cp_fifo_regs[cp_mmio_off[4:1]];
                else
                    cp_mmio_rdata = 16'd0;
            end
        endcase
    end

    // PE MMIO Read Mux (authentic: 0x0A returns only enables [1:0], status bits read 0!)
    always_comb begin
        case (pe_mmio_off[4:1])
            4'h0: pe_mmio_rdata = pe_zconf;
            4'h1: pe_mmio_rdata = pe_aconf;
            4'h2: pe_mmio_rdata = pe_dalpha;
            4'h3: pe_mmio_rdata = pe_amode;
            4'h4: pe_mmio_rdata = pe_ablend;
            4'h5: pe_mmio_rdata = {14'd0, pe_finish_en, pe_token_en};
            4'h7: pe_mmio_rdata = pe_token_val; // 0x0E PE_TOKEN
            default: pe_mmio_rdata = 16'd0;
        endcase
    end

endmodule
