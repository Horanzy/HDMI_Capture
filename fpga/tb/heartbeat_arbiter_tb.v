// -----------------------------------------------------------------------------
// tb/heartbeat_arbiter_tb.v -- reproduce the mid-line heartbeat insertion
//
// Question under test (bench forensics 2026-11-20): the bringup_heartbeat
// read arbiter pops one 16 B heartbeat word whenever the video FIFO
// (u_ddr_rd_fifo) has been quiet for IDLE_CYCLES.  v29 raised IDLE_CYCLES
// 128 -> 5000 and the damage only dropped ~31%.  Hypothesis: at rate-matched
// streaming the video FIFO runs structurally DRY mid-line for gaps comparable
// to the inter-accepted-line spacing (backlog_throttle wait ~= 1616 B / USB
// drain rate ~= 50-60 us at the observed 28-33 MB/s), so ANY idle threshold
// in that class still inserts heartbeats INSIDE line payloads.  The dry
// window is not a DDR latency bubble: it is the throttle-enforced wait for
// the next accepted line plus the USB burst drain eating the FIFO residue.
//
// Setup per chain: REAL bringup_heartbeat + REAL async_fifo_dc as the video
// FIFO + a pop-every-cycle consumer (faster than ft601_master, so dry windows
// are purely supply-controlled).  The producer writes line packets split by a
// programmable mid-line dry window:
//     S2: header + 40 payloads | 60 us dry | 60 payloads
//     S4: header + 20 payloads | <chain bubble> | 80 payloads
// A heartbeat word observed while a line is incomplete (payload counter > 0)
// is a mid-line insertion (the field corruption mechanism).
//
// Chains (IDLE_CYCLES):
//   0: 5000  (v29)        -- expect insertions in S2 AND S4 (60 us windows)
//   1: 8191  (13-bit max) -- S2 clean; S4 (100 us) still inserts: no
//                            13-bit threshold is safe at 100 us
//   2: 25000 -- SILENTLY BROKEN by `localparam [12:0] IDLE =
//                            IDLE_CYCLES[12:0]` (bringup_heartbeat.v): the
//                            value truncates to 25000 mod 8192 = 8616, which
//                            is ABOVE the 13-bit idle_cnt saturation ceiling
//                            (13'h1FFF = 8191), so `idle_cnt >= IDLE` is
//                            never true and the arbiter emits NO heartbeat
//                            at all.  Raising the threshold without widening
//                            idle_cnt first truncates, then kills telemetry.
//
// Also checked: the arbiter never loses/duplicates video words (global
// payload sequence strict +1), heartbeats still flow in real inter-line idle
// (S5: 300 us), and heartbeat bookkeeping is exact.
//
// Run:  iverilog -g2012 -o hb_arb.vvp tb/heartbeat_arbiter_tb.v \
//               rtl/bringup_heartbeat.v rtl/async_fifo_dc.v
//       vvp hb_arb.vvp
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module heartbeat_arbiter_tb;

    localparam integer NCHAIN = 3;
    localparam integer HB_CYCLES = 2000;         // heartbeat queues every 20 us
    localparam integer LINE_PAYLOAD_WORDS = 100; // fmt 5 line: 100 payload words

    localparam integer BUB_S2 = 6000;            // 60 us dry window (both S2s)
    localparam integer BUB0   = 6000;            // chain0 S4 (v29 again)
    localparam integer BUB1   = 10000;           // chain1 S4: 100 us
    localparam integer BUB2   = 9200;            // chain2 S4: 92 us > 8616

    reg clk = 1'b0;
    always #5 clk = ~clk;                        // 100 MHz usb domain

    reg rstn = 1'b0;
    initial #80 rstn = 1'b1;

    // ---------------- per-chain wiring ----------------
    reg          v_wr_en    [0:NCHAIN-1];
    reg [127:0]  v_wr_data  [0:NCHAIN-1];
    wire         v_empty    [0:NCHAIN-1];
    wire [10:0]  v_free     [0:NCHAIN-1];
    wire         v_rd_valid [0:NCHAIN-1];
    wire [127:0] v_rd_data  [0:NCHAIN-1];
    wire         vid_rd_en  [0:NCHAIN-1];
    wire         ft_rd_en   [0:NCHAIN-1];
    wire         ft_rd_valid [0:NCHAIN-1];
    wire [127:0] ft_rd_data [0:NCHAIN-1];
    wire         ft_rd_empty [0:NCHAIN-1];

    // ---- chain 0: IDLE_CYCLES = 5000 (v29) ----
    async_fifo_dc #(.DW(128), .DEPTH_LOG2(10)) u_vfifo0 (
        .wr_clk(clk), .wr_rstn(rstn),
        .wr_en(v_wr_en[0]), .wr_data(v_wr_data[0]),
        .wr_full(), .wr_free_words(v_free[0]),
        .rd_clk(clk), .rd_rstn(rstn),
        .rd_en(vid_rd_en[0]), .rd_data(v_rd_data[0]),
        .rd_valid(v_rd_valid[0]), .rd_empty(v_empty[0])
    );
    assign ft_rd_en[0] = ~ft_rd_empty[0];   // pop-every-cycle consumer
    bringup_heartbeat #(.HB_CYCLES(HB_CYCLES), .IDLE_CYCLES(5000)) dut0 (
        .clk_usb(clk), .rstn(rstn),
        .status_bits(16'hA55A),
        .dbg_main_st(4'd4), .dbg_step(5'd17),
        .i2c_stuck(1'b0), .sysrstn_n(1'b1), .ft601_rstn_n(1'b1),
        .ddr_pll_lock_u(1'b1), .init_calib_u(1'b1),
        .hpd_assert(1'b0), .stream_en(1'b1),
        .stab_u(1'b1), .htot_ok_u(1'b1), .vid_int_event(1'b0),
        .cmd_last_w2(32'h11112222), .cmd_last_w3(32'h33334444),
        .cmd_pkt_cnt(16'd7), .cmd_magic_cnt(16'd9),
        .fsm_state(16'h0055),
        .vid_rd_en(vid_rd_en[0]), .vid_rd_valid(v_rd_valid[0]),
        .vid_rd_data(v_rd_data[0]), .vid_rd_empty(v_empty[0]),
        .ft_rd_en(ft_rd_en[0]), .ft_rd_valid(ft_rd_valid[0]),
        .ft_rd_data(ft_rd_data[0]), .ft_rd_empty(ft_rd_empty[0])
    );

    // ---- chain 1: IDLE_CYCLES = 8191 (largest value the 13-bit counter
    //      represents without truncation) ----
    async_fifo_dc #(.DW(128), .DEPTH_LOG2(10)) u_vfifo1 (
        .wr_clk(clk), .wr_rstn(rstn),
        .wr_en(v_wr_en[1]), .wr_data(v_wr_data[1]),
        .wr_full(), .wr_free_words(v_free[1]),
        .rd_clk(clk), .rd_rstn(rstn),
        .rd_en(vid_rd_en[1]), .rd_data(v_rd_data[1]),
        .rd_valid(v_rd_valid[1]), .rd_empty(v_empty[1])
    );
    assign ft_rd_en[1] = ~ft_rd_empty[1];
    bringup_heartbeat #(.HB_CYCLES(HB_CYCLES), .IDLE_CYCLES(8191)) dut1 (
        .clk_usb(clk), .rstn(rstn),
        .status_bits(16'hA55A),
        .dbg_main_st(4'd4), .dbg_step(5'd17),
        .i2c_stuck(1'b0), .sysrstn_n(1'b1), .ft601_rstn_n(1'b1),
        .ddr_pll_lock_u(1'b1), .init_calib_u(1'b1),
        .hpd_assert(1'b0), .stream_en(1'b1),
        .stab_u(1'b1), .htot_ok_u(1'b1), .vid_int_event(1'b0),
        .cmd_last_w2(32'h11112222), .cmd_last_w3(32'h33334444),
        .cmd_pkt_cnt(16'd7), .cmd_magic_cnt(16'd9),
        .fsm_state(16'h0055),
        .vid_rd_en(vid_rd_en[1]), .vid_rd_valid(v_rd_valid[1]),
        .vid_rd_data(v_rd_data[1]), .vid_rd_empty(v_empty[1]),
        .ft_rd_en(ft_rd_en[1]), .ft_rd_valid(ft_rd_valid[1]),
        .ft_rd_data(ft_rd_data[1]), .ft_rd_empty(ft_rd_empty[1])
    );

    // ---- chain 2: IDLE_CYCLES = 25000, silently truncated to 8616 by
    //      `localparam [12:0] IDLE = IDLE_CYCLES[12:0]` ----
    async_fifo_dc #(.DW(128), .DEPTH_LOG2(10)) u_vfifo2 (
        .wr_clk(clk), .wr_rstn(rstn),
        .wr_en(v_wr_en[2]), .wr_data(v_wr_data[2]),
        .wr_full(), .wr_free_words(v_free[2]),
        .rd_clk(clk), .rd_rstn(rstn),
        .rd_en(vid_rd_en[2]), .rd_data(v_rd_data[2]),
        .rd_valid(v_rd_valid[2]), .rd_empty(v_empty[2])
    );
    assign ft_rd_en[2] = ~ft_rd_empty[2];
    bringup_heartbeat #(.HB_CYCLES(HB_CYCLES), .IDLE_CYCLES(25000)) dut2 (
        .clk_usb(clk), .rstn(rstn),
        .status_bits(16'hA55A),
        .dbg_main_st(4'd4), .dbg_step(5'd17),
        .i2c_stuck(1'b0), .sysrstn_n(1'b1), .ft601_rstn_n(1'b1),
        .ddr_pll_lock_u(1'b1), .init_calib_u(1'b1),
        .hpd_assert(1'b0), .stream_en(1'b1),
        .stab_u(1'b1), .htot_ok_u(1'b1), .vid_int_event(1'b0),
        .cmd_last_w2(32'h11112222), .cmd_last_w3(32'h33334444),
        .cmd_pkt_cnt(16'd7), .cmd_magic_cnt(16'd9),
        .fsm_state(16'h0055),
        .vid_rd_en(vid_rd_en[2]), .vid_rd_valid(v_rd_valid[2]),
        .vid_rd_data(v_rd_data[2]), .vid_rd_empty(v_empty[2]),
        .ft_rd_en(ft_rd_en[2]), .ft_rd_valid(ft_rd_valid[2]),
        .ft_rd_data(ft_rd_data[2]), .ft_rd_empty(ft_rd_empty[2])
    );

    // ---------------- monitor: classify every emitted word ----------------
    integer remaining  [0:NCHAIN-1];   // payloads left in the current line
    integer expect_seq [0:NCHAIN-1];   // next payload marker
    integer midline_s2 [0:NCHAIN-1];   // heartbeats inserted in the S2 window
    integer midline_s4 [0:NCHAIN-1];   // heartbeats inserted in the S4 window
    integer midline_bad [0:NCHAIN-1];  // inserted in an untagged window
    integer between_hb [0:NCHAIN-1];   // heartbeats between lines (legal)
    integer seq_err    [0:NCHAIN-1];
    integer orphan_pay [0:NCHAIN-1];
    integer hb_total   [0:NCHAIN-1];
    integer line_total [0:NCHAIN-1];
    integer scen       [0:NCHAIN-1];   // 0 none, 1 S2 window, 2 S4 window, 3 legal idle
    integer c0;
    initial for (c0 = 0; c0 < NCHAIN; c0 = c0 + 1) begin
        remaining[c0]=0; expect_seq[c0]=0; midline_s2[c0]=0; midline_s4[c0]=0;
        midline_bad[c0]=0; between_hb[c0]=0; seq_err[c0]=0; orphan_pay[c0]=0;
        hb_total[c0]=0; line_total[c0]=0; scen[c0]=0;
    end

    reg  [127:0] w;
    reg  [31:0]  seqv_m;
    integer      ch;
    always @(posedge clk) begin
        if (rstn) begin
            for (ch = 0; ch < NCHAIN; ch = ch + 1) begin
                if (ft_rd_valid[ch]) begin
                    w = ft_rd_data[ch];
                    if (w[95:72] == 24'hA551C2 && w[71:69] == 3'd1) begin
                        // heartbeat STATUS word (type=1, header-only FFFF len)
                        hb_total[ch] = hb_total[ch] + 1;
                        if (remaining[ch] > 0) begin
                            if (scen[ch] == 1)      midline_s2[ch] = midline_s2[ch] + 1;
                            else if (scen[ch] == 2) midline_s4[ch] = midline_s4[ch] + 1;
                            else                    midline_bad[ch] = midline_bad[ch] + 1;
                        end else begin
                            between_hb[ch] = between_hb[ch] + 1;
                        end
                    end else if (w[95:72] == 24'hA551C2 && w[71:69] == 3'd0) begin
                        // video line header (type=0)
                        line_total[ch] = line_total[ch] + 1;
                        remaining[ch] = LINE_PAYLOAD_WORDS;
                    end else begin
                        // payload word: marker must equal the global sequence
                        if (remaining[ch] > 0) remaining[ch] = remaining[ch] - 1;
                        else orphan_pay[ch] = orphan_pay[ch] + 1;
                        seqv_m = expect_seq[ch];
                        if (w[31:0] !== seqv_m) begin
                            seq_err[ch] = seq_err[ch] + 1;
                            $display("[FAIL] t=%0t chain%0d payload seq %h != expect %h",
                                     $time, ch, w[31:0], seqv_m);
                        end
                        expect_seq[ch] = expect_seq[ch] + 1;
                    end
                end
            end
        end
    end

    // ---------------- producer ----------------
    integer gseq;                      // global payload marker of the active chain
    reg [31:0] seqv_d;

    function [127:0] payload_word;
        input [31:0] seq;
        begin
            // [95:72] and [71:69] stay 0 so no payload can mimic a header
            payload_word = {16'h8000, 48'h0, 32'h0FFF0FFF, seq};
        end
    endfunction

    function [127:0] line_header;
        input [9:0] li;
        begin
            // same layout as video_stream.v: type=0, fmt=5, EOLF=1
            line_header = {16'hA55A, 16'd0, 24'hA551C2, 3'd0, 3'd5,
                           1'b0, 1'b1, 16'h0, 6'h0, li, 32'hF0F00000};
        end
    endfunction

    task send_header;
        input integer ch;
        input [9:0]   li;
        begin
            @(negedge clk);
            v_wr_en[ch]   = 1'b1;
            v_wr_data[ch] = line_header(li);
            @(negedge clk);
            v_wr_en[ch]   = 1'b0;
        end
    endtask

    task send_payloads;
        input integer ch;
        input integer n;
        integer i;
        begin
            for (i = 0; i < n; i = i + 1) begin
                @(negedge clk);
                seqv_d = gseq;
                v_wr_en[ch]   = 1'b1;
                v_wr_data[ch] = payload_word(seqv_d);
                gseq = gseq + 1;
            end
            @(negedge clk);
            v_wr_en[ch]   = 1'b0;
        end
    endtask

    task wait_drain;
        input integer ch;
        integer guard;
        begin
            guard = 0;
            while (v_empty[ch] !== 1'b1 && guard < 100000) begin
                @(posedge clk);
                guard = guard + 1;
            end
            repeat (4) @(posedge clk);   // let the last arbiter pops complete
        end
    endtask

    task idle_clks;
        input integer n;
        begin
            repeat (n) @(posedge clk);
        end
    endtask

    // ---------------- scenario ----------------
    integer chain;
    integer bub;
    // lines: S1 100, S2 40+60, S3 100, S4 20+80, S5 100, S6 100 -> 600
    integer expect_payloads = 6 * LINE_PAYLOAD_WORDS;

    initial begin
        for (chain = 0; chain < NCHAIN; chain = chain + 1) begin
            repeat (30) @(posedge clk);          // post-reset settle
            gseq = 0;

            // S1: complete line, short gap (below any threshold: no hb)
            scen[chain] = 0;
            send_header(chain, 10'd0);
            send_payloads(chain, LINE_PAYLOAD_WORDS);
            wait_drain(chain);
            idle_clks(1000);

            // S2: mid-line dry window of 60 us
            scen[chain] = 1;
            send_header(chain, 10'd1);
            send_payloads(chain, 40);
            wait_drain(chain);
            idle_clks(BUB_S2);
            send_payloads(chain, 60);
            wait_drain(chain);
            idle_clks(300);

            // S3: complete line
            scen[chain] = 0;
            send_header(chain, 10'd2);
            send_payloads(chain, LINE_PAYLOAD_WORDS);
            wait_drain(chain);
            idle_clks(1000);

            // S4: mid-line dry window of the chain-specific length
            scen[chain] = 2;
            bub = (chain == 0) ? BUB0 : (chain == 1) ? BUB1 : BUB2;
            send_header(chain, 10'd3);
            send_payloads(chain, 20);
            wait_drain(chain);
            idle_clks(bub);
            send_payloads(chain, 80);
            wait_drain(chain);
            idle_clks(1000);

            // S5: complete line + long LEGAL inter-line idle (hb must flow)
            scen[chain] = 3;
            send_header(chain, 10'd4);
            send_payloads(chain, LINE_PAYLOAD_WORDS);
            wait_drain(chain);
            idle_clks(30000);

            // S6: final complete line
            send_header(chain, 10'd5);
            send_payloads(chain, LINE_PAYLOAD_WORDS);
            wait_drain(chain);
            scen[chain] = 0;
            idle_clks(500);
        end

        repeat (300) @(posedge clk);

        // ---------------- verdict ----------------
        $display("---- chain0 IDLE=5000  (v29)       : S2=%0d S4=%0d between=%0d bad=%0d lines=%0d seq_err=%0d ----",
                 midline_s2[0], midline_s4[0], between_hb[0], midline_bad[0],
                 line_total[0], seq_err[0]);
        $display("---- chain1 IDLE=8191  (13-bit max): S2=%0d S4=%0d between=%0d bad=%0d lines=%0d seq_err=%0d ----",
                 midline_s2[1], midline_s4[1], between_hb[1], midline_bad[1],
                 line_total[1], seq_err[1]);
        $display("---- chain2 IDLE=25000 (truncates to %0d > idle_cnt ceiling 8191): S2=%0d S4=%0d between=%0d bad=%0d hb_total=%0d lines=%0d seq_err=%0d ----",
                 25000 % 8192, midline_s2[2], midline_s4[2], between_hb[2],
                 midline_bad[2], hb_total[2], line_total[2], seq_err[2]);

        begin : verdict
            reg ok;
            ok = 1'b1;
            // chain0: v29 must insert mid-line in BOTH 60 us windows
            if (midline_s2[0] == 0 || midline_s4[0] == 0) begin
                $display("[EXPECT-FAIL] chain0: v29 (5000) did not insert mid-line at 60 us");
                ok = 1'b0;
            end
            // chain1: 60 us clean, 100 us still inserts
            if (midline_s2[1] != 0) begin
                $display("[EXPECT-FAIL] chain1: 8191 inserted in a 60 us window (unexpected)");
                ok = 1'b0;
            end
            if (midline_s4[1] == 0) begin
                $display("[EXPECT-FAIL] chain1: 8191 did not insert in the 100 us window");
                ok = 1'b0;
            end
            // chain2: IDLE_CYCLES=25000 silently kills all heartbeat output
            if (hb_total[2] != 0) begin
                $display("[EXPECT-FAIL] chain2: expected a completely dead arbiter (truncated IDLE 8616 > ceiling 8191), got %0d heartbeats",
                         hb_total[2]);
                ok = 1'b0;
            end
            for (chain = 0; chain < NCHAIN; chain = chain + 1) begin
                if (seq_err[chain] != 0 || orphan_pay[chain] != 0) begin
                    $display("[EXPECT-FAIL] chain%0d: video stream damaged seq_err=%0d orphan=%0d",
                             chain, seq_err[chain], orphan_pay[chain]);
                    ok = 1'b0;
                end
                if (line_total[chain] != 6 || expect_seq[chain] != expect_payloads) begin
                    $display("[EXPECT-FAIL] chain%0d: lines=%0d (want 6) payloads=%0d (want %0d)",
                             chain, line_total[chain], expect_seq[chain], expect_payloads);
                    ok = 1'b0;
                end
                if (chain != 2 && between_hb[chain] == 0) begin
                    $display("[EXPECT-FAIL] chain%0d: no heartbeat in the legal inter-line idle",
                             chain);
                    ok = 1'b0;
                end
                if (hb_total[chain] != midline_s2[chain] + midline_s4[chain]
                                   + midline_bad[chain] + between_hb[chain]) begin
                    $display("[EXPECT-FAIL] chain%0d: hb bookkeeping mismatch", chain);
                    ok = 1'b0;
                end
            end
            if (ok)
                $display("TB heartbeat_arbiter_tb: PASS (mid-line insertion reproduced at IDLE=5000; 8191 fails at 100 us; IDLE_CYCLES=25000 silently disables the heartbeat entirely -- no idle threshold fixes this, in-band boundary tracking is required)");
            else
                $display("TB heartbeat_arbiter_tb: FAIL");
        end
        $finish;
    end

    initial begin
        #40000000;   // 40 ms guard
        $display("TB heartbeat_arbiter_tb: TIMEOUT");
        $finish;
    end

endmodule
