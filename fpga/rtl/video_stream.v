// -----------------------------------------------------------------------------
// video_stream.v -- format-transparent FullBusDDR capture and line packetizer
//
// IT68051 supplies two 60-bit, two-pixel words per PCLK.  IDDR Q0/Q1 align
// both words at the same internal rising edge: word_r contains the earlier
// rising-edge Pixel0/1 and word_f the following falling-edge Pixel2/3.
// Within each word pixel A is earlier than pixel B.  pixel_fmt is detected
// automatically from IT68051 input state; IT68051 performs color conversion.
//
// AUTO_FORMAT mode transports each 30-bit channel slot in a 32-bit container.
// The default fixed-422 mode instead packs Cb/Y0/Cr/Y1 as 4x10 bits per pixel
// pair: no samples or low bits are discarded.  This reduces a 640-pixel line
// from 2560 B to 1600 B and is required because consecutive active lines can
// arrive faster than the FT601's theoretical 400 MB/s drain rate.
//   0: YUV42210 raw slots, 2560 B/line
//   1: RGB888 source mode, raw 10-bit slots, 2560 B/line
//   2: YUV444 source mode, raw 10-bit slots, 2560 B/line
//   3: RGB10 source mode, raw 10-bit slots, 2560 B/line
//   4: YUV44410 source mode, raw 10-bit slots, 2560 B/line
//   5: packed YUV42210, 1600 B/line (Linux emits UYVY8 or packed 10-bit)
//
// Packets have a 16-byte header with sync bytes C2 51 A5; STATUS is header-only.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module video_stream #(
    parameter CROP_W = 640,
    parameter PACK_422 = 0
) (
    input  wire         clk_vid,
    input  wire         rstn,
    input  wire [59:0]  word_r,
    input  wire [59:0]  word_f,
    input  wire         de_pre,  // one PCLK before IDDR-aligned pixel data
    input  wire         de_s,
    input  wire         hs_s,
    input  wire         vs_s,
    input  wire         stream_en,
    input  wire         crop_en,
    input  wire [2:0]   pixel_fmt,
    input  wire [11:0]  crop_x0,
    input  wire [11:0]  crop_y0,
    input  wire [11:0]  exp_de_w,
    input  wire [11:0]  exp_v_act,
    input  wire [15:0]  status_bits,
    output reg          hs_tick,
    output wire         htot_ok,
    output reg          stream_stable,
    output reg          dim_mismatch,
    output reg          wr_en,
    output reg  [127:0] wr_data,
    input  wire         wr_full,
    input  wire [10:0]  wr_free_words,
    input  wire         ddr_throttle
);

    localparam [2:0] FMT_UYVY8 = 3'd0;
    localparam [2:0] FMT_UYVY8_FULL = 3'd6;
    localparam [7:0] PAY128_RAW_M1 = PACK_422 ? 8'd99 : 8'd159;
    localparam [10:0] LINE_WORDS = PACK_422 ? 11'd101 : 11'd161;

    // ------------------------------------------------------------- syncs
    reg de_d1, pre_d1, vs_d1;
    wire de_rise = de_s & ~de_d1;
    wire pre_rise = de_pre & ~pre_d1;
    wire vs_rise = vs_s & ~vs_d1;
    always @(posedge clk_vid or negedge rstn) begin
        if (!rstn) begin
            de_d1 <= 1'b0;
            pre_d1 <= 1'b0;
            vs_d1 <= 1'b0;
        end else begin
            de_d1 <= de_s;
            pre_d1 <= de_pre;
            vs_d1 <= vs_s;
        end
    end

    // -------------------------------------------------- line/frame telemetry
    reg [31:0] frame_idx;
    reg [12:0] line_cnt, r_cnt, de_w, htot, de_w_q, de_w_prev, htot_q;
    reg [12:0] v_act_q;
    reg [1:0]  good_hist, vs_seen;
    reg        after_vs;
    reg [11:0] exp_de_w_q, exp_v_act_q;
    wire line_good = (de_w_q >= 13'd160) && (de_w_q <= 13'd2048)
                   && (de_w_q == de_w_prev)
                   && (de_w_q < htot_q)
                   && (htot_q >= 13'd170) && (htot_q <= 13'd4095);

    always @(posedge clk_vid or negedge rstn) begin
        if (!rstn) begin
            frame_idx <= 32'd0;
            line_cnt <= 13'd0;
            r_cnt <= 13'd0;
            de_w <= 13'd0;
            htot <= 13'd0;
            de_w_q <= 13'd0;
            de_w_prev <= 13'd0;
            htot_q <= 13'd0;
            v_act_q <= 13'd0;
            good_hist <= 2'd0;
            vs_seen <= 2'd0;
            after_vs <= 1'b1;
            hs_tick <= 1'b0;
            stream_stable <= 1'b0;
        end else begin
            hs_tick <= 1'b0;
            if (vs_rise) begin
                frame_idx <= frame_idx + 32'd1;
                line_cnt <= 13'd0;
                after_vs <= 1'b1;
                v_act_q <= line_cnt;
                if ((exp_de_w != exp_de_w_q) || (exp_v_act != exp_v_act_q))
                    vs_seen <= 2'd1;
                else if (vs_seen != 2'd2)
                    vs_seen <= vs_seen + 2'd1;
            end
            if (de_rise) begin
                hs_tick <= 1'b1;
                de_w_q <= de_w;
                de_w_prev <= de_w_q;
                if (!after_vs) begin
                    htot_q <= htot;
                    good_hist <= {line_good, good_hist[1]};
                    stream_stable <= (good_hist == 2'b11);
                end else begin
                    after_vs <= 1'b0;
                end
                line_cnt <= line_cnt + 13'd1;
                r_cnt <= 13'd1;  // the first four pixels are present now
                de_w <= 13'd1;
                htot <= 13'd1;
            end else begin
                r_cnt <= r_cnt + (de_s ? 13'd1 : 13'd0);
                de_w <= de_w + (de_s ? 13'd1 : 13'd0);
                if (htot != 13'h1FFF)
                    htot <= htot + 13'd1;
            end
        end
    end
    assign htot_ok = (de_w_q >= 13'd160) && (de_w_q <= 13'd2048)
                   && (de_w_q < htot_q) && (htot_q <= 13'd4095);

    // ------------------------------------------------ crop/format frame latch
    reg [11:0] y0_q, h_start_q, h_end_q;
    reg [2:0] fmt_q;
    reg en_q;
    reg crop_en_q;
    reg [11:0] full_de_w_q, v_lines_q, v_lines_m1_q;
    reg [9:0]  pay_m1_q;
    reg [10:0] line_words_q;
    wire [11:0] v_lines_next = crop_en ? 12'd640 : exp_v_act;
    always @(posedge clk_vid or negedge rstn) begin
        if (!rstn) begin
            y0_q <= 12'd400;
            h_start_q <= 12'd240;
            h_end_q <= 12'd400;
            fmt_q <= FMT_UYVY8;
            en_q <= 1'b0;
            exp_de_w_q <= 12'd0;
            exp_v_act_q <= 12'd0;
            crop_en_q <= 1'b1;
            full_de_w_q <= 12'd160;
            v_lines_q <= 12'd640;
            v_lines_m1_q <= 12'd639;
            pay_m1_q <= {2'd0, PAY128_RAW_M1};
            line_words_q <= LINE_WORDS;
        end else if (vs_rise) begin
            y0_q <= crop_y0;
            h_start_q <= crop_en ? {2'b00, crop_x0[11:2]} : 12'd0;
            h_end_q <= crop_en ? ({2'b00, crop_x0[11:2]} + 12'd160) : {exp_de_w[11:1], 1'b0};
            fmt_q <= pixel_fmt;
            en_q <= stream_en;
            exp_de_w_q <= exp_de_w;
            exp_v_act_q <= exp_v_act;
            crop_en_q <= crop_en;
            full_de_w_q <= {exp_de_w[11:1], 1'b0};
            v_lines_q <= v_lines_next;
            v_lines_m1_q <= v_lines_next - 12'd1;
            pay_m1_q <= crop_en ? {2'd0, PAY128_RAW_M1} : (exp_de_w[10:1] - 10'd1);
            line_words_q <= crop_en ? LINE_WORDS : ({1'b0, exp_de_w[10:1]} + 11'd1);
        end
    end

    wire [12:0] de_w_diff = (de_w_q >= {1'b0, exp_de_w_q})
                          ? (de_w_q - {1'b0, exp_de_w_q})
                          : ({1'b0, exp_de_w_q} - de_w_q);
    wire [12:0] v_act_diff = (v_act_q >= {1'b0, exp_v_act_q})
                           ? (v_act_q - {1'b0, exp_v_act_q})
                           : ({1'b0, exp_v_act_q} - v_act_q);
    wire exp_valid = (exp_de_w_q != 12'd0) && (exp_v_act_q != 12'd0);
    wire h_bad = (de_w_diff > 13'd2);
    wire v_bad = (vs_seen == 2'd2) && (v_act_diff > 13'd2);
    always @(posedge clk_vid or negedge rstn) begin
        if (!rstn) dim_mismatch <= 1'b0;
        else       dim_mismatch <= exp_valid && (h_bad || v_bad);
    end

    wire in_line = crop_en_q
                 ? ((line_cnt >= {1'b0, y0_q}) && (line_cnt < ({1'b0, y0_q} + 13'd640)))
                 : (line_cnt < {1'b0, v_lines_q});
    wire [11:0] line_idx = crop_en_q ? (line_cnt[11:0] - y0_q) : line_cnt[11:0];
    wire eolf = (line_idx == v_lines_m1_q);
    wire full_fits = exp_valid && (full_de_w_q >= 12'd40) && (full_de_w_q <= 12'd640)
                  && (de_w_q >= {1'b0, full_de_w_q});
    wire crop_fits = crop_en_q ? (de_w_q >= {1'b0, h_end_q}) : full_fits;

    reg        in_line_q, eolf_next_q, crop_fits_q, eolf_q;
    reg [11:0] line_idx_q;
    always @(posedge clk_vid or negedge rstn) begin
        if (!rstn) begin
            in_line_q   <= 1'b0;
            line_idx_q  <= 12'd0;
            eolf_next_q <= 1'b0;
            crop_fits_q <= 1'b0;
        end else begin
            in_line_q   <= in_line;
            line_idx_q  <= line_idx;
            eolf_next_q <= eolf;
            crop_fits_q <= crop_fits;
        end
    end

    // ------------------------------------------------------- crop word gate
    // Each aligned PCLK contains four consecutive pixels: rising Pixel0/1
    // followed by falling Pixel2/3.  At de_rise, r_cnt has not yet been loaded
    // with one, so explicitly use PCLK index zero for that first word.
    wire word_raw = de_s & en_q;
    wire [12:0] r_cnt_eff = de_rise ? 13'd0 : r_cnt;
    wire pair_v = word_raw && (r_cnt_eff >= {1'b0, h_start_q}) && (r_cnt_eff < {1'b0, h_end_q});

    // AUTO_FORMAT transparent transport: p[29:20], p[19:10], p[9:0] retain
    // their original IT68051 pin/channel meanings.
    //
    // FPGA_IMAGE_PROCESSING_INSERTION_POINT:
    // If FPGA-side CSC or scaling is ever required, insert it here before the
    // packing below.  It is disabled for low-latency transparent firmware.
    wire [63:0] f_pack = {2'b00, word_f[59:30], 2'b00, word_f[29:0]};
    wire [63:0] r_pack = {2'b00, word_r[59:30], 2'b00, word_r[29:0]};
    wire [127:0] raw_quad = {f_pack, r_pack};

    // Lossless fixed-422 packing, using the IT68051 YUV422 pin map (not the
    // RGB channel interpretation): A_R=Cb, A_G=Y0, B_R=Cr, B_G=Y1.
    // QE[9:0] and QE[39:30] are unused in this mode.
    // pair[9:0]=Cb, [19:10]=Y0, [29:20]=Y1, [39:30]=Cr.
    // Two PCLK pairs form 80 bits; the gearbox fills complete 128-bit FIFO
    // words.  160 PCLKs therefore produce exactly 100 payload words per line.
    wire [39:0] pair40_r = {word_r[59:50], word_r[49:40],
                            word_r[19:10], word_r[29:20]};
    wire [39:0] pair40_f = {word_f[59:50], word_f[49:40],
                            word_f[19:10], word_f[29:20]};
    wire [79:0] raw80 = {pair40_f, pair40_r};
    reg  [255:0] pack_acc;
    reg  [7:0]   pack_count;
    wire [255:0] pack_sum = pack_acc | ({176'd0, raw80} << pack_count);
    wire         pack_emit = (pack_count >= 8'd48); // count + 80 >= 128

    // 8-bit YUY2 2-PCLK packer for full-frame mode (zero extra latency):
    // Each PCLK carries 4 pixels (Y0,Cb0,Y1,Cr0 + Y2,Cb1,Y3,Cr1) = 64 bits.
    // Two PCLKs fill one 128-bit FIFO word (8 pixels = 16 bytes).
    wire [31:0] yuy2_r = {word_r[59:52], word_r[49:42], word_r[29:22], word_r[19:12]};
    wire [31:0] yuy2_f = {word_f[59:52], word_f[49:42], word_f[29:22], word_f[19:12]};
    wire [63:0] yuy2_64 = {yuy2_f, yuy2_r};
    reg  [63:0] uyvy_lo;
    reg         half_tog;

    // -------------------------------------------------------- packet writer
    reg in_packet, in_status, pad_packet;
    reg [9:0] pay_cnt;
    reg drop_latch;
    reg [15:0] drop_cnt;

    wire line_start = pre_rise & en_q & stream_en & in_line_q & !dim_mismatch;
    wire [10:0] reserve_words = line_words_q + 11'd4 + (eolf_next_q ? 11'd1 : 11'd0);
    wire fifo_room = (wr_free_words >= reserve_words) && !ddr_throttle;
    reg  fifo_room_q;
    always @(posedge clk_vid or negedge rstn) begin
        if (!rstn) fifo_room_q <= 1'b0;
        else       fifo_room_q <= fifo_room;
    end
    wire word_emit = crop_en_q ? (!PACK_422 || pack_emit) : half_tog;
    wire raw_last = pair_v && (pay_cnt == pay_m1_q) && word_emit;
    wire [2:0]  hdr_fmt  = crop_en_q ? fmt_q : FMT_UYVY8_FULL;
    wire [15:0] hdr_meta = crop_en_q ? 16'h0 : {2'b00, full_de_w_q, 2'b00};

    always @(posedge clk_vid or negedge rstn) begin
        if (!rstn) begin
            wr_en <= 1'b0;
            wr_data <= 128'h0;
            in_packet <= 1'b0;
            in_status <= 1'b0;
            pad_packet <= 1'b0;
            eolf_q <= 1'b0;
            pay_cnt <= 10'd0;
            drop_latch <= 1'b0;
            drop_cnt <= 16'd0;
            pack_acc <= 256'd0;
            pack_count <= 8'd0;
            uyvy_lo <= 64'd0;
            half_tog <= 1'b0;
        end else begin
            wr_en <= 1'b0;
            wr_data <= (!crop_en_q) ? {yuy2_64, uyvy_lo}
                     : (!PACK_422)  ? raw_quad
                     :                pack_sum[127:0];
            if (in_packet && pad_packet) begin
                wr_en <= 1'b1;
                wr_data <= 128'd0;
                if (pay_cnt == pay_m1_q) begin
                    in_packet <= 1'b0;
                    pad_packet <= 1'b0;
                    pay_cnt <= 10'd0;
                    pack_acc <= 256'd0;
                    pack_count <= 8'd0;
                    half_tog <= 1'b0;
                end else begin
                    pay_cnt <= pay_cnt + 10'd1;
                end
            end else if (in_packet && (!de_s || vs_rise || !en_q || !stream_en)) begin
                pad_packet <= 1'b1;
            end else if (!en_q || !stream_en) begin
                in_status <= 1'b0;
                drop_latch <= 1'b0;
                pack_acc <= 256'd0;
                pack_count <= 8'd0;
                half_tog <= 1'b0;
            end else if (line_start && crop_fits_q
                         && !in_packet && !in_status) begin
                if (fifo_room_q) begin
                    // de_pre is exactly one PCLK ahead of the first IDDR-aligned
                    // pixel quad.  Enter in_packet immediately: the next cycle
                    // must accept pixel data, not wait in a separate header state.
                    in_packet <= 1'b1;
                    pad_packet <= 1'b0;
                    eolf_q <= eolf_next_q;
                    pay_cnt <= 10'd0;
                    drop_latch <= 1'b0;
                    pack_acc <= 256'd0;
                    pack_count <= 8'd0;
                    half_tog <= 1'b0;
                    wr_en <= 1'b1;
                    wr_data <= {status_bits, drop_cnt,
                                24'hA551C2, 3'd0, hdr_fmt, drop_latch, eolf_next_q,
                                hdr_meta, 4'h0, line_idx_q, frame_idx};
                end else begin
                    drop_latch <= 1'b1;
                    drop_cnt <= drop_cnt + 16'd1;
                end
            end else if (in_packet && pair_v) begin
                if (!crop_en_q) begin
                    if (half_tog) begin
                        wr_en <= 1'b1;
                        half_tog <= 1'b0;
                    end else begin
                        uyvy_lo <= yuy2_64;
                        half_tog <= 1'b1;
                    end
                end else if (!PACK_422) begin
                    wr_en <= 1'b1;
                end else if (pack_emit) begin
                    wr_en <= 1'b1;
                    pack_acc <= pack_sum >> 128;
                    pack_count <= pack_count - 8'd48;
                end else begin
                    pack_acc <= pack_sum;
                    pack_count <= pack_count + 8'd80;
                end
                if (raw_last) begin
                    in_packet <= 1'b0;
                    pay_cnt <= 10'd0;
                    pack_acc <= 256'd0;
                    pack_count <= 8'd0;
                    half_tog <= 1'b0;
                    if (eolf_q) in_status <= 1'b1;
                end else if (word_emit) begin
                    pay_cnt <= pay_cnt + 10'd1;
                end
            end else if (in_status) begin
                wr_en <= 1'b1;
                wr_data <= {status_bits, drop_cnt,
                            24'hA551C2, 3'd1, hdr_fmt, 1'b0, 1'b1,
                            crop_en_q ? 16'h0 : {4'h0, v_lines_q}, 16'hFFFF, frame_idx};
                in_status <= 1'b0;
            end
        end
    end

    // hs_s and wr_full are intentionally retained as bring-up/status ports.
    // The source cannot be back-pressured; fifo_room reserves whole packets.
    wire unused_ok = &{1'b0, hs_s, wr_full, drop_cnt[0]};

endmodule
