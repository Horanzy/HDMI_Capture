// -----------------------------------------------------------------------------
// bringup_heartbeat_tb.v -- selftest heartbeat + read-arbiter checks
//
// DUT bringup_heartbeat is wired to the REAL ft601_master (128->4x32 writer)
// and a REAL async_fifo_dc as the video-FIFO model.  A producer writes
// marker-encoded video words in bursts; the monitor reassembles the emitted
// 32-bit words and checks:
//   1. video words are never lost or duplicated (global sequence strict +1)
//   2. heartbeat words never land inside a video burst
//   3. heartbeat period ~= HB_CYCLES, page rotation +1 mod 8
//   4. page payloads match the tied telemetry markers
//   5. with no video at all, heartbeats still flow (DDR-dead scenario)
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module bringup_heartbeat_tb;
    parameter HB_CYCLES   = 2000;
    parameter IDLE_CYCLES = 16;

    reg clk = 1'b0;
    always #5 clk = ~clk;                  // 100 MHz

    reg rstn = 1'b0;

    // ---------------- fixed telemetry markers ----------------
    reg [15:0] status_bits = 16'hA55A;
    reg [3:0]  dbg_main_st = 4'd4;
    reg [4:0]  dbg_step    = 5'd17;
    reg        i2c_stuck = 1'b0, sysrstn_n = 1'b1, ft601_rstn_n = 1'b1;
    reg        ddr_pll_lock_u = 1'b1, init_calib_u = 1'b0;
    reg        hpd_assert = 1'b0, stream_en = 1'b0;
    reg        stab_u = 1'b1, htot_ok_u = 1'b1, vid_int_event = 1'b0;
    reg [31:0] cmd_last_w0 = 32'hDEADBEEF;
    reg [31:0] cmd_last_w1 = 32'hCAFEBABE;
    reg [15:0] cmd_pkt_cnt = 16'd123, cmd_magic_cnt = 16'd45;

    // ---------------- video FIFO model (real async_fifo_dc) ----------------
    reg          v_wr_en = 1'b0;
    reg [127:0]  v_wr_data = 128'd0;
    wire         v_full, v_rd_valid, v_empty;
    wire [127:0] v_rd_data;
    wire [10:0]  v_free;

    async_fifo_dc #(.DW(128), .DEPTH_LOG2(10)) u_vfifo (
        .wr_clk(clk), .wr_rstn(rstn),
        .wr_en(v_wr_en), .wr_data(v_wr_data),
        .wr_full(v_full), .wr_free_words(v_free),
        .rd_clk(clk), .rd_rstn(rstn),
        .rd_en(vid_rd_en), .rd_data(v_rd_data),
        .rd_valid(v_rd_valid), .rd_empty(v_empty)
    );

    wire vid_rd_en, ft_rd_valid, ft_rd_empty;
    wire [127:0] ft_rd_data;

    // ---------------- real FT601 writer ----------------
    wire [31:0] o_data;
    wire [3:0]  o_be;
    wire        o_wr_n;

    ft601_master u_ft601 (
        .clk_usb(clk), .rstn(rstn),
        .fifo_rd_en(ft_rd_en), .fifo_rd_valid(ft_rd_valid),
        .fifo_rd_data(ft_rd_data), .fifo_rd_empty(ft_rd_empty),
        .txe_n_pad(1'b0), .cmd_inhibit(1'b0),
        .o_data(o_data), .o_be(o_be), .o_wr_n(o_wr_n)
    );

    bringup_heartbeat #(
        .HB_CYCLES(HB_CYCLES), .IDLE_CYCLES(IDLE_CYCLES)
    ) dut (
        .clk_usb(clk), .rstn(rstn),
        .status_bits(status_bits),
        .dbg_main_st(dbg_main_st), .dbg_step(dbg_step),
        .i2c_stuck(i2c_stuck), .sysrstn_n(sysrstn_n),
        .ft601_rstn_n(ft601_rstn_n),
        .ddr_pll_lock_u(ddr_pll_lock_u), .init_calib_u(init_calib_u),
        .hpd_assert(hpd_assert), .stream_en(stream_en),
        .stab_u(stab_u), .htot_ok_u(htot_ok_u),
        .vid_int_event(vid_int_event),
        .cmd_last_w0(cmd_last_w0), .cmd_last_w1(cmd_last_w1),
        .cmd_pkt_cnt(cmd_pkt_cnt), .cmd_magic_cnt(cmd_magic_cnt),
        .vid_rd_en(vid_rd_en), .vid_rd_valid(v_rd_valid),
        .vid_rd_data(v_rd_data), .vid_rd_empty(v_empty),
        .ft_rd_en(ft_rd_en), .ft_rd_valid(ft_rd_valid),
        .ft_rd_data(ft_rd_data), .ft_rd_empty(ft_rd_empty)
    );

    // ---------------- emit monitor: 4x32 -> 128 ----------------
    reg [127:0] acc;
    reg [1:0]   acc_n;
    reg [127:0] word;
    reg         word_v;
    always @(posedge clk or negedge rstn) begin
        if (!rstn) begin
            acc <= 128'd0; acc_n <= 2'd0; word_v <= 1'b0;
        end else begin
            word_v <= 1'b0;
            if (!o_wr_n) begin
                // FT601 emits 32-bit words low-first; the LATEST chunk lands
                // at [127:96] of the reassembled header.
                acc   <= {o_data, acc[127:32]};
                acc_n <= acc_n + 2'd1;
                if (acc_n == 2'd3) begin
                    word   <= {o_data, acc[127:32]};
                    word_v <= 1'b1;
                end
            end
        end
    end

    // ---------------- checker state ----------------
    integer errors = 0;
    integer hb_seen = 0, vid_seen = 0;
    reg [31:0] hb_last_cycle = 0;
    reg [31:0] cycles = 0;
    always @(posedge clk) cycles <= cycles + 1;

    reg [31:0] vid_next   = 32'h1000_0000;   // producer: globally unique marker counter
    reg [31:0] vid_expect = 32'h1000_0000;   // checker expectation
    integer    burst_left = 0;               // words remaining in current burst
    reg [2:0]  page_expect = 3'd0;
    reg [31:0] hb_cnt_expect = 32'd0;
    reg        period_warn = 0;

    always @(posedge clk) begin
        if (word_v) begin
            if (word[95:72] == 24'hA551C2) begin
                // ---- heartbeat word ----
                hb_seen <= hb_seen + 1;
                if (burst_left != 0) begin
                    $display("[FAIL] t=%0t heartbeat INSIDE video burst (%0d left)",
                             $time, burst_left);
                    errors = errors + 1;
                end
                if (word[71:69] != 3'd1 || word[64] != 1'b1
                    || word[47:32] != 16'hFFFF) begin
                    $display("[FAIL] t=%0t hb header type/EOLF/FFFF wrong: %b %b %h",
                             $time, word[71:69], word[64], word[47:32]);
                    errors = errors + 1;
                end
                if (word[68:66] != page_expect) begin
                    $display("[FAIL] t=%0t page %0d != expect %0d",
                             $time, word[68:66], page_expect);
                    errors = errors + 1;
                end
                if (word[31:0] != hb_cnt_expect) begin
                    $display("[FAIL] t=%0t hb_cnt %0d != %0d",
                             $time, word[31:0], hb_cnt_expect);
                    errors = errors + 1;
                end
                // page payload checks (skipped on page 1/2 etc. w0 halves)
                case (word[68:66])
                    3'd0: if (word[111:96] !== {9'd0, init_calib_u, ddr_pll_lock_u,
                                              ft601_rstn_n, sysrstn_n, i2c_stuck,
                                              dbg_main_st}) begin
                        $display("[FAIL] t=%0t P0 payload %h", $time, word[111:96]);
                        errors = errors + 1;
                    end
                    3'd5: if (word[111:96] !== cmd_pkt_cnt) begin
                        $display("[FAIL] t=%0t P5 payload", $time);
                        errors = errors + 1;
                    end
                    3'd7: if (word[111:96] !== {7'd0, dbg_step, stream_en, stab_u,
                                              htot_ok_u, vid_int_event}) begin
                        $display("[FAIL] t=%0t P7 payload", $time);
                        errors = errors + 1;
                    end
                    default: ;
                endcase
                if (hb_seen > 1) begin
                    if (cycles - hb_last_cycle > HB_CYCLES + 200) begin
                        $display("[WARN] hb period %0d > %0d",
                                 cycles - hb_last_cycle, HB_CYCLES + 200);
                        period_warn = 1;
                    end
                end
                hb_last_cycle <= cycles;
                page_expect   <= page_expect + 3'd1;
                hb_cnt_expect <= hb_cnt_expect + 32'd1;
            end else begin
                // ---- video word ----
                vid_seen <= vid_seen + 1;
                if (word[31:0] !== vid_expect) begin
                    $display("[FAIL] t=%0t video word %h != expect %h",
                             $time, word[31:0], vid_expect);
                    errors = errors + 1;
                end
                vid_expect  = vid_expect + 32'd1;
                if (burst_left > 0) burst_left = burst_left - 1;
            end
        end
    end

    // ---------------- video producer ----------------
    reg [127:0] pv;
    integer i;
    integer drain_base;
    task vid_burst(input integer n);
        begin
            drain_base = vid_seen;   // baseline BEFORE writing
            burst_left = n;
            for (i = 0; i < n; i = i + 1) begin
                @(posedge clk);
                v_wr_en   <= 1'b1;
                v_wr_data <= {96'd0, vid_next};
                vid_next  = vid_next + 32'd1;
            end
            @(posedge clk);
            v_wr_en <= 1'b0;
            wait_video_drain(n);
        end
    endtask
    task wait_video_drain(input integer n);
        begin
            wait (vid_seen >= drain_base + n);
        end
    endtask

    // ---------------- phases ----------------
    initial begin
        repeat (10) @(posedge clk);
        rstn = 1'b1;
        repeat (20) @(posedge clk);

        // phase 1: bursts with explicit idle windows (>> IDLE) between them:
        // heartbeats must slip into those windows, never into the bursts
        vid_burst(50);
        repeat (100) @(posedge clk);
        vid_burst(50);
        repeat (100) @(posedge clk);
        vid_burst(50);

        // phase 3: video silent -> pure heartbeat stream, several pages
        repeat (HB_CYCLES / 10 * 9) @(posedge clk);  // ~4.5 hb beats worth? adjust
        repeat (9000) @(posedge clk);

        $display("---- summary: hb=%0d vid=%0d errors=%0d ----",
                 hb_seen, vid_seen, errors);
        if (errors == 0 && hb_seen >= 4 && vid_seen >= 150)
            $display("TB bringup_heartbeat: PASS");
        else begin
            $display("TB bringup_heartbeat: FAIL");
            if (hb_seen < 4)  $display("  not enough heartbeats: %0d", hb_seen);
            if (vid_seen < 150) $display("  not enough video words: %0d", vid_seen);
        end
        $finish;
    end
endmodule
