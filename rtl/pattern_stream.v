// -----------------------------------------------------------------------------
// pattern_stream.v -- selftest fake source (bringup spec build B)
//
// Replaces video_stream's write port when SELFTEST_PATTERN=1.  Produces legal
// line packets -- 16B header + 1600B payload of an incrementing 32-bit
// counter (x4 lanes per 128-bit word, continuous across frames) + STATUS tail
// on the EOLF line -- paced at the 2K144 line period (4.69 us).  Only 640 of
// FRAME_LINES line-times carry data, matching the real crop's average
// bandwidth (~149 MB/s with ~344 MB/s line bursts).
//
// Runs on clk_usb (not clk_vid) so it exercises the full DDR path with no
// HDMI source and no RX_PCLK; in this build u_ddr_wr_fifo's write side moves
// to clk_usb as well.  Room/backpressure protocol mirrors video_stream: a
// whole packet is reserved upfront, otherwise the line is dropped and counted.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module pattern_stream #(
    parameter LINE_CYCLES  = 469,   // 2K144 line time (4.69 us) at 100 MHz
    parameter ACTIVE_LINES = 640,
    parameter FRAME_LINES  = 1480,  // 144 fps equivalent
    parameter LINE_WORDS   = 101    // 16B header + 100 payload words
) (
    input  wire         clk,
    input  wire         rstn,
    input  wire [10:0]  wr_free_words,
    input  wire         ddr_throttle,
    input  wire [15:0]  status_bits,
    output reg          wr_en,
    output reg [127:0]  wr_data
);
    localparam [8:0]  LT_MAX   = LINE_CYCLES[8:0] - 9'd1;
    localparam [10:0] ACT_M1   = ACTIVE_LINES[10:0] - 11'd1;
    localparam [10:0] FRM_M1   = FRAME_LINES[10:0] - 11'd1;
    localparam [6:0]  LW       = LINE_WORDS[6:0];
    localparam [10:0] RESERVE  = LINE_WORDS[10:0] + 11'd4;

    reg [8:0]  line_timer;
    reg [10:0] frame_line;
    reg [31:0] frame_idx;
    reg [31:0] pay_q;           // payload lane 0; lanes increment +1..+3
    reg [6:0]  emit_left;
    reg        will_status, status_pending;
    reg        drop_latch;
    reg [15:0] drop_cnt;

    wire        line_tick   = (line_timer == LT_MAX);
    wire        active_line = (frame_line <= ACT_M1);
    wire        eolf_line   = (frame_line == ACT_M1);
    wire        room        = (wr_free_words >= RESERVE) && !ddr_throttle;

    always @(posedge clk or negedge rstn) begin
        if (!rstn) begin
            line_timer <= 9'd0; frame_line <= 11'd0; frame_idx <= 32'd0;
            pay_q <= 32'd0; emit_left <= 7'd0;
            will_status <= 1'b0; status_pending <= 1'b0;
            wr_en <= 1'b0; wr_data <= 128'd0;
            drop_latch <= 1'b0; drop_cnt <= 16'd0;
        end else begin
            wr_en <= 1'b0;
            if (line_tick) begin
                line_timer <= 9'd0;
                if (frame_line == FRM_M1) begin
                    frame_line <= 11'd0;
                    frame_idx  <= frame_idx + 32'd1;
                end else begin
                    frame_line <= frame_line + 11'd1;
                end
                if (active_line && (emit_left == 7'd0) && !status_pending) begin
                    if (room) begin
                        emit_left   <= LW - 7'd1;   // header already counts as word 1
                        will_status <= eolf_line;
                        drop_latch  <= 1'b0;
                        wr_en       <= 1'b1;
                        wr_data     <= {status_bits, drop_cnt,
                                        24'hA551C2, 3'd0, 3'd5,
                                        drop_latch, eolf_line,
                                        16'h0, 6'h0, frame_line[9:0], frame_idx};
                    end else begin
                        drop_latch <= 1'b1;
                        drop_cnt   <= drop_cnt + 16'd1;
                    end
                end
            end else begin
                line_timer <= line_timer + 9'd1;
                if (emit_left != 7'd0) begin
                    wr_en     <= 1'b1;
                    wr_data   <= {pay_q + 32'd3, pay_q + 32'd2,
                                  pay_q + 32'd1, pay_q};
                    pay_q     <= pay_q + 32'd4;
                    emit_left <= emit_left - 7'd1;
                    if (emit_left == 7'd1)
                        status_pending <= will_status;
                end else if (status_pending) begin
                    wr_en   <= 1'b1;
                    wr_data <= {status_bits, drop_cnt,
                                24'hA551C2, 3'd1, 3'd5,
                                1'b0, 1'b1, 16'h0, 16'hFFFF, frame_idx};
                    status_pending <= 1'b0;
                end
            end
        end
    end

endmodule
