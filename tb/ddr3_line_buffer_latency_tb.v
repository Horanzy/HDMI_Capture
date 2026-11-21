// -----------------------------------------------------------------------------
// tb/ddr3_line_buffer_latency_tb.v -- ddr3_line_buffer under hostile DDR timing
//
// Coverage the existing TBs do not provide (tb/ddr3_line_buffer_tb.v uses
// 0-7 UI random delays on a 16-word ring; tb/..._throughput_tb.v uses a fixed
// 6-stage pipe with zero backpressure):
//   * per-command variable read latency 8..87 UI, in-order returns, so the
//     destination FIFO runs structurally dry for hundreds of cycles (the
//     regime the heartbeat arbiter mis-reads as "inter-line idle");
//   * periodic refresh blackouts: app_cmd_ready forced low for TRFC cycles
//     every REF_PERIOD (no new commands, outstanding returns continue);
//   * sustained write-burst preemption: the source FIFO is kept full, so
//     write commands grab roughly half the command slots indefinitely;
//   * long random consumer stalls (2-5 us) that back the ring up past
//     MAX_BACKLOG_WORDS and exercise backlog_throttle assert + release;
//   * deep ring wrap: 4096-word ring, 50000 words -> ~12 wraps.
//
// Self checks (the invariant set from the 16 B-discontinuity review):
//   1. output word sequence == input word sequence, strict +1 (loss/dup/reorder);
//   2. received count == sent count after full drain, ring occupancy back to 0;
//   3. a read return never lands with zero reserved destination slots
//      (the dst_wr_free_words > read_pending reservation, suspect-C proof),
//      checked at the exact cycle the DUT writes the destination FIFO;
//   4. the DUT's read_pending tracks the model's in-flight count exactly
//      (no double/lost returns);
//   5. occupancy never exceeds the ring size;
//   6. write command handshake (wr_data_en/end/mask) intact.
//
// Run:  iverilog -g2012 -o ddr_lat.vvp tb/ddr3_line_buffer_latency_tb.v \
//               rtl/ddr3_line_buffer.v rtl/async_fifo_dc.v
//       vvp ddr_lat.vvp
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module ddr3_line_buffer_latency_tb;

    localparam integer WORDS      = 50000;
    localparam integer AW         = 10;     // src/dst FIFOs: 1024 x 128 bit
    localparam integer RING_LOG2  = 12;     // 4096-word ring -> ~12 wraps
    localparam integer MAXRD      = 80;     // max read latency (UI cycles)
    localparam integer REF_PERIOD = 7800;   // ~tREFI: one steal per 78 us
    localparam integer TRFC       = 30;     // ~260 ns command blackout
    localparam integer QSLOTS     = 2048;   // read-return queue entries
                                            // (dut.read_pending is bounded by
                                            // 1024: free<=1024 gates issuing)

    reg clk_src = 0, clk_ui = 0, clk_usb = 0;
    always #3.367 clk_src = ~clk_src;       // 148.5 MHz video-like source
    always #5     clk_ui  = ~clk_ui;        // 100 MHz UI
    always #5.21  clk_usb = ~clk_usb;       // ~96 MHz, unrelated phase

    reg rst_n = 0;
    initial #100 rst_n = 1;

    // ---------------- FIFOs + DUT ----------------
    reg          src_wr_en = 0;
    reg [127:0]  src_wr_data = 0;
    wire         src_full;
    wire [AW:0]  src_free_w;
    wire         src_rd_en, src_rd_valid, src_rd_empty;
    wire [127:0] src_rd_data;

    wire         dst_wr_en;
    wire [127:0] dst_wr_data;
    wire [10:0]  dst_free;
    reg          dst_rd_en = 0;
    wire [127:0] dst_rd_data;
    wire         dst_rd_valid, dst_rd_empty;

    wire [2:0]   app_cmd;
    wire         app_cmd_en;
    wire [27:0]  app_addr;
    reg          app_cmd_ready = 0;
    wire [127:0] app_wr_data;
    wire         app_wr_data_en, app_wr_data_end;
    wire [15:0]  app_wr_data_mask;
    reg          app_wr_data_rdy = 0;
    reg [127:0]  app_rd_data = 0;
    reg          app_rd_data_valid = 0;
    wire         throttle;
    wire [24:0]  occupancy;

    async_fifo_dc #(.DW(128), .DEPTH_LOG2(AW)) u_src_fifo (
        .wr_clk(clk_src), .wr_rstn(rst_n),
        .wr_en(src_wr_en), .wr_data(src_wr_data),
        .wr_full(src_full), .wr_free_words(src_free_w),
        .rd_clk(clk_ui), .rd_rstn(rst_n),
        .rd_en(src_rd_en), .rd_data(src_rd_data),
        .rd_valid(src_rd_valid), .rd_empty(src_rd_empty)
    );

    ddr3_line_buffer #(
        .RING_WORDS_LOG2   (RING_LOG2),
        .READ_WATERMARK    (25'd64),
        .MAX_BACKLOG_WORDS (25'd256)
    ) dut (
        .clk_ui             (clk_ui),
        .rst_n              (rst_n),
        .init_calib_complete(rst_n),
        .src_rd_en          (src_rd_en),
        .src_rd_data        (src_rd_data),
        .src_rd_valid       (src_rd_valid),
        .src_rd_empty       (src_rd_empty),
        .dst_wr_en          (dst_wr_en),
        .dst_wr_data        (dst_wr_data),
        .dst_wr_free_words  (dst_free),
        .app_cmd            (app_cmd),
        .app_cmd_en         (app_cmd_en),
        .app_addr           (app_addr),
        .app_cmd_ready      (app_cmd_ready),
        .app_wr_data        (app_wr_data),
        .app_wr_data_en     (app_wr_data_en),
        .app_wr_data_end    (app_wr_data_end),
        .app_wr_data_mask   (app_wr_data_mask),
        .app_wr_data_rdy    (app_wr_data_rdy),
        .app_rd_data        (app_rd_data),
        .app_rd_data_valid  (app_rd_data_valid),
        .backlog_throttle   (throttle),
        .debug_occupancy    (occupancy)
    );

    async_fifo_dc #(.DW(128), .DEPTH_LOG2(AW)) u_dst_fifo (
        .wr_clk(clk_ui), .wr_rstn(rst_n),
        .wr_en(dst_wr_en), .wr_data(dst_wr_data),
        .wr_full(), .wr_free_words(dst_free),
        .rd_clk(clk_usb), .rd_rstn(rst_n),
        .rd_en(dst_rd_en), .rd_data(dst_rd_data),
        .rd_valid(dst_rd_valid), .rd_empty(dst_rd_empty)
    );

    function [127:0] pattern;
        input [31:0] n;
        begin
            pattern = {n, ~n, {n[30:0], n[31]}, n ^ 32'hA55AC251};
        end
    endfunction

    // ---------------- producer: permanent write-burst pressure ---------------
    integer sent = 0;
    reg [31:0] seq_p;
    integer seed1 = 32'hD3B00001;
    always @(negedge clk_src) begin
        src_wr_en <= 1'b0;
        if (rst_n && sent < WORDS && !src_full) begin
            seq_p       = sent;
            src_wr_en   <= 1'b1;
            src_wr_data <= pattern(seq_p);
            sent        <= sent + 1;
        end
    end

    // ---------------- consumer: random backpressure + long stalls ------------
    integer received      = 0;
    integer next_stall_at = 3000;
    integer stall_left    = 0;
    integer seed2 = 32'h5EED0002;
    always @(negedge clk_usb) begin
        dst_rd_en <= 1'b0;
        if (rst_n) begin
            if (received >= next_stall_at) begin
                stall_left    <= 2000 + (($random(seed2) & 32'h7FFFFFFF) % 3000);
                next_stall_at = next_stall_at + 3000;
            end
            if (stall_left != 0)
                stall_left <= stall_left - 1;
            else if (!dst_rd_empty && (($random(seed2) & 7) != 0))
                dst_rd_en <= 1'b1;
        end
    end

    // ---------------- checker ----------------
    reg [31:0] seqv;
    reg        verdict_done = 0;
    integer    wrap_cnt = 0;
    integer    write_cmds = 0, read_cmds = 0, refresh_events = 0;
    integer    max_occ = 0;
    reg        throttle_seen = 0;
    integer    drain_deadline = 0;

    always @(posedge clk_usb) begin
        if (rst_n && dst_rd_valid) begin
            seqv = received;
            if (dst_rd_data !== pattern(seqv)) begin
                $display("FAIL data idx=%0d got=%032h expected=%032h t=%0t",
                         received, dst_rd_data, pattern(seqv), $time);
                $fatal(1);
            end
            received <= received + 1;
        end
    end

    // ---------------- DDR model ----------------
    // accepted/consumed count every command and every return pulse the DUT
    // has consumed; accepted - consumed must equal dut.read_pending at every
    // cycle (checked with pre-edge values on both sides).
    reg [127:0] mem [0:(1<<RING_LOG2)-1];
    reg [27:0]  q_addr [0:QSLOTS-1];
    integer     q_lat  [0:QSLOTS-1];
    integer     q_head = 0, q_tail = 0, q_n = 0;   // accepted, unreleased
    integer     accepted = 0, consumed = 0;
    integer     ref_cnt = 0, ref_left = 0;
    reg         refreshing = 0;
    integer     i, k, idx;

    always @(posedge clk_ui) begin
        app_rd_data_valid <= 1'b0;

        if (!rst_n) begin
            q_head = 0; q_tail = 0; q_n = 0;
            accepted = 0; consumed = 0;
            refreshing = 1'b0; ref_cnt = 0; ref_left = 0;
        end else begin
            // ---- invariants (pre-edge values on both sides) ----
            if ((accepted - consumed) !== dut.read_pending) begin
                $display("FAIL pending mismatch model=%0d dut=%0d t=%0t",
                         accepted - consumed, dut.read_pending, $time);
                $fatal(1);
            end
            // The DUT consumes a release pulse on THIS edge and writes the
            // destination FIFO; dst_free here is the exact pre-write state.
            if (app_rd_data_valid) begin
                if (dst_free == 0) begin
                    $display("FAIL read return with zero reserved dst slots t=%0t", $time);
                    $fatal(1);
                end
                consumed = consumed + 1;
            end
            if (occupancy > (1 << RING_LOG2)) begin
                $display("FAIL ring overrun occupancy=%0d t=%0t", occupancy, $time);
                $fatal(1);
            end
            if (occupancy > max_occ) max_occ = occupancy;
            if (throttle) throttle_seen = 1;

            // ---- refresh scheduler: command blackout, returns continue ----
            if (refreshing) begin
                ref_left = ref_left - 1;
                if (ref_left <= 0) refreshing = 1'b0;
            end else begin
                ref_cnt = ref_cnt + 1;
                if (ref_cnt >= REF_PERIOD) begin
                    ref_cnt = 0;
                    refreshing = 1'b1;
                    ref_left = TRFC;
                    refresh_events = refresh_events + 1;
                end
            end
            app_cmd_ready   <= !refreshing && (($random(seed1) & 3) != 0);
            app_wr_data_rdy <= (($random(seed1) & 7) != 0);

            // ---- command acceptance ----
            if (app_cmd_en) begin
                if (app_cmd == 3'b000) begin
                    if (!app_wr_data_en || !app_wr_data_end
                        || app_wr_data_mask !== 16'h0000) begin
                        $display("FAIL write handshake t=%0t", $time);
                        $fatal(1);
                    end
                    mem[app_addr[RING_LOG2+2:3]] <= app_wr_data;
                    if (app_addr == 28'd0 && write_cmds > 100)
                        wrap_cnt = wrap_cnt + 1;
                    write_cmds = write_cmds + 1;
                end else if (app_cmd == 3'b001) begin
                    if (q_n >= QSLOTS) begin
                        $display("FAIL read model queue overflow t=%0t", $time);
                        $fatal(1);
                    end
                    q_addr[q_tail] <= app_addr;
                    q_lat[q_tail]  <= 8 + (($random(seed1) & 32'h7FFFFFFF) % MAXRD);
                    q_tail = (q_tail + 1) % QSLOTS;
                    q_n    = q_n + 1;
                    accepted = accepted + 1;
                    read_cmds = read_cmds + 1;
                end else begin
                    $display("FAIL unknown app_cmd=%b t=%0t", app_cmd, $time);
                    $fatal(1);
                end
            end

            // ---- in-order returns: all in flight count down in parallel ----
            for (k = 0; k < q_n; k = k + 1) begin
                idx = (q_head + k) % QSLOTS;
                if (q_lat[idx] > 0)
                    q_lat[idx] = q_lat[idx] - 1;
            end
            if (q_n > 0 && q_lat[q_head] <= 0) begin
                app_rd_data       <= mem[q_addr[q_head][RING_LOG2+2:3]];
                app_rd_data_valid <= 1'b1;
                q_head = (q_head + 1) % QSLOTS;
                q_n    = q_n - 1;
            end
        end
    end

    // ---------------- end of test: full drain + verdict ----------------
    always @(posedge clk_usb) begin
        if (rst_n && !verdict_done && received == WORDS) begin
            if (drain_deadline == 0)
                drain_deadline = $time + 2000000;   // 2 ms to drain everything
            if (occupancy == 0 && src_rd_empty && dst_rd_empty) begin
                verdict_done = 1;
                $display("---- sent=%0d received=%0d writes=%0d reads=%0d wraps=%0d refreshes=%0d max_occ=%0d throttle=%0d ----",
                         sent, received, write_cmds, read_cmds, wrap_cnt,
                         refresh_events, max_occ, throttle_seen);
                if (sent != WORDS) begin
                    $display("TB ddr3_line_buffer_latency_tb: FAIL (sent=%0d)", sent);
                    $finish;
                end
                if (wrap_cnt < 8) begin
                    $display("TB ddr3_line_buffer_latency_tb: FAIL (only %0d ring wraps exercised)", wrap_cnt);
                    $finish;
                end
                if (!throttle_seen) begin
                    $display("TB ddr3_line_buffer_latency_tb: FAIL (backlog throttle never exercised)");
                    $finish;
                end
                $display("TB ddr3_line_buffer_latency_tb: PASS (order+count exact across %0d words, %0d wraps, %0d refresh blackouts, latency 8-%0d UI)",
                         WORDS, wrap_cnt, refresh_events, 7 + MAXRD);
                $finish;
            end else if ($time > drain_deadline) begin
                verdict_done = 1;
                $display("TB ddr3_line_buffer_latency_tb: FAIL (ring did not drain: occ=%0d src_empty=%0d dst_empty=%0d received=%0d)",
                         occupancy, src_rd_empty, dst_rd_empty, received);
                $finish;
            end
        end
    end

    initial begin
        #400000000;   // 400 ms guard
        $display("TB ddr3_line_buffer_latency_tb: TIMEOUT sent=%0d received=%0d occ=%0d",
                 sent, received, occupancy);
        $finish;
    end

endmodule
