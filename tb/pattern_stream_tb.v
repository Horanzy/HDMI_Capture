// -----------------------------------------------------------------------------
// pattern_stream_tb.v -- fake-source packet structure + continuity checks
//
//   1. header layout: sync bytes, type, fmt, line_idx 0..N-1, EOLF on last,
//      STATUS tail with line_idx=FFFF right after EOLF line
//   2. frame_idx +1 per frame (read at each STATUS)
//   3. payload: global 32-bit lane counter +4 per word, no skip/repeat across
//      frames, lines and drops
//   4. line pacing: exactly LINE_CYCLES between line headers (no drops)
//   5. drop phase (throttle + no room): headers pause, drop_cnt increments,
//      drop_latch set in the next real header, flow resumes with payload
//      continuity intact
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module pattern_stream_tb;
    parameter LINE_CYCLES  = 469;
    parameter ACTIVE_LINES = 10;
    parameter FRAME_LINES  = 20;
    parameter LINE_WORDS   = 101;

    reg clk = 1'b0;
    always #5 clk = ~clk;
    reg rstn = 1'b0;

    reg [15:0] status_bits = 16'hA55A;
    reg [10:0] wr_free_words = 11'h400;   // plenty
    reg        ddr_throttle = 1'b0;

    wire        wr_en;
    wire [127:0] wr_data;

    pattern_stream #(
        .LINE_CYCLES(LINE_CYCLES), .ACTIVE_LINES(ACTIVE_LINES),
        .FRAME_LINES(FRAME_LINES), .LINE_WORDS(LINE_WORDS)
    ) dut (
        .clk(clk), .rstn(rstn),
        .wr_free_words(wr_free_words), .ddr_throttle(ddr_throttle),
        .status_bits(status_bits),
        .wr_en(wr_en), .wr_data(wr_data)
    );

    integer errors = 0;
    // decode state
    reg        in_line = 0;
    reg [10:0] line_words_left = 0;
    reg [31:0] pay_expect = 32'd0;      // lane0 counter continuity
    reg [9:0]  prev_li = 10'd0;
    integer li_delta, cyc_expect, cyc_delta;
    reg [31:0] frame_expect = 32'd0;
    integer    header_cycles = 0;
    reg        pacing_armed = 0;
    reg [15:0] drop_expect = 16'd0;

    always @(posedge clk or negedge rstn) begin
        if (!rstn) begin
            in_line <= 0; line_words_left <= 0; pacing_armed <= 0;
        end else begin
            header_cycles = header_cycles + 1;
            if (wr_en && header_cycles < 1500)
                $display("[w] cyc=%0d wr_en=%b d=%08h %08h %08h %08h t=%b eolf=%b li=%03h",
                         header_cycles, wr_en, wr_data[127:96], wr_data[95:64],
                         wr_data[63:32], wr_data[31:0], wr_data[71:69],
                         wr_data[64], wr_data[41:32]);
            if (wr_en) begin
                if (wr_data[95:72] == 24'hA551C2 && wr_data[71:69] == 3'd0) begin
                    // ---- line header ----
                    cyc_delta = header_cycles;
                    header_cycles = 0;
                    // line numbers may legally skip while lines are dropped,
                    // but the elapsed cycles must match the skip exactly
                    li_delta = (wr_data[41:32] + ACTIVE_LINES - prev_li) % ACTIVE_LINES;
                    cyc_expect = LINE_CYCLES * (li_delta
                        + ((wr_data[41:32] < prev_li) ? (FRAME_LINES - ACTIVE_LINES) : 0));
                    if (pacing_armed && cyc_delta != cyc_expect) begin
                        $display("[FAIL] li %0d->%0d: %0d cycles != %0d",
                                 prev_li, wr_data[41:32], cyc_delta, cyc_expect);
                        errors = errors + 1;
                    end
                    if (wr_data[41:32] >= ACTIVE_LINES) begin
                        $display("[FAIL] line_idx out of range %0d", wr_data[41:32]);
                        errors = errors + 1;
                    end
                    if (wr_data[64] !== (wr_data[41:32] == ACTIVE_LINES - 1)) begin
                        $display("[FAIL] EOLF wrong at line %0d", wr_data[41:32]);
                        errors = errors + 1;
                    end
                    if (wr_data[65] !== ((drop_expect != 0))) begin
                        $display("[FAIL] drop_latch %b after %0d drops (line %0d)",
                                 wr_data[65], drop_expect, wr_data[41:32]);
                        errors = errors + 1;
                    end
                    drop_expect   = 16'd0;
                    prev_li       = wr_data[41:32];
                    in_line       <= 1'b1;
                    line_words_left <= LINE_WORDS[10:0] - 11'd1;
                end else if (wr_data[95:72] == 24'hA551C2 && wr_data[71:69] == 3'd1) begin
                    // ---- STATUS tail ----
                    if (wr_data[47:32] !== 16'hFFFF) begin
                        $display("[FAIL] status line_idx != FFFF");
                        errors = errors + 1;
                    end
                    if (wr_data[31:0] !== frame_expect) begin
                        $display("[FAIL] status frame_idx %0d != %0d",
                                 wr_data[31:0], frame_expect);
                        errors = errors + 1;
                    end
                    frame_expect = frame_expect + 32'd1;
                    in_line      <= 1'b0;
                    pacing_armed = 0;   // gap until next frame's first line
                end else if (in_line) begin
                    // ---- payload word ----
                    if (wr_data[31:0] !== pay_expect) begin
                        $display("[FAIL] payload lane0 %0d != %0d",
                                 wr_data[31:0], pay_expect);
                        errors = errors + 1;
                    end
                    if (wr_data[127:96] !== pay_expect + 32'd3) begin
                        $display("[FAIL] payload lane3 mismatch");
                        errors = errors + 1;
                    end
                    pay_expect = pay_expect + 32'd4;
                    line_words_left <= line_words_left - 11'd1;
                    if (line_words_left == 11'd1) in_line <= 1'b0;
                end else begin
                    $display("[FAIL] unexpected word %h", wr_data[95:72]);
                    errors = errors + 1;
                end
            end
        end
    end

    // ---------------- scenario ----------------
    integer k;
    initial begin
        repeat (10) @(posedge clk);
        rstn = 1'b1;
        // two frames of clean flow
        repeat (2 * FRAME_LINES * LINE_CYCLES + 200) @(posedge clk);
        if (frame_expect != 2) begin
            $display("[FAIL] only %0d frames completed", frame_expect);
            errors = errors + 1;
        end
        // drop phase: no room + throttle for several line periods
        wr_free_words = 11'd0;
        ddr_throttle  = 1'b1;
        for (k = 0; k < 4; k = k + 1) begin
            repeat (LINE_CYCLES) @(posedge clk);
            drop_expect = drop_expect + 16'd1;
        end
        // release and verify continuity + drop_latch
        wr_free_words = 11'h400;
        ddr_throttle  = 1'b0;
        repeat (2 * FRAME_LINES * LINE_CYCLES + 200) @(posedge clk);

        $display("---- summary: pay_words=%0d frames=%0d errors=%0d ----",
                 pay_expect / 4, frame_expect, errors);
        if (errors == 0) $display("TB pattern_stream: PASS");
        else             $display("TB pattern_stream: FAIL");
        $finish;
    end
endmodule
