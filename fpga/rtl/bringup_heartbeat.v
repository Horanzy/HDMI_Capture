// -----------------------------------------------------------------------------
// bringup_heartbeat.v -- selftest observability plane (clk_usb domain)
//
// Emits one 16-byte header-only STATUS packet every ~1 ms and injects it into
// the FT601 read stream BETWEEN video packets.  Packet field encoding (frozen
// header layout, see video_stream.v):
//   frame_idx      = heartbeat counter (+1 per packet)
//   fmt[68:66]     = rotating page id (0..7); STATUS has no payload, so the
//                    host's fmt-based length math ignores it
//   drop_cnt[15:0] = page payload (see table below)
//   reserved[63:48], sync bytes, type, status_bits all stay normal, so the
//   existing host parser (valid_status etc.) needs no protocol changes.
//
// Page table (drop_cnt field):
//   0: {pad[8:0], init_calib, pll_lock, ft601_rstn_n, sysrstn_n, i2c_stuck,
//       dbg_main_st[3:0]}
//   1: cmd_last_w2[15:0]   2: cmd_last_w2[31:16]
//   3: cmd_last_w3[15:0]   4: cmd_last_w3[31:16]
//   5: fsm_state (park forensics)   6: cmd_magic_cnt
//   7: {pad[6:0], dbg_step[4:0], stream_en, stab_u, htot_ok_u, vid_int_event}
//
// Injection policy (replaces the bringup spec's "bypass into u_ddr_rd_fifo
// write port"): that FIFO's write clock is ddr_ui_clk, which only runs after
// the PLL mDRP chain starts clkout2 -- exactly the failure the heartbeat must
// survive.  Instead a tiny usb-domain FIFO feeds a per-word read arbiter that
// only takes a heartbeat word after the video FIFO has been continuously
// empty for IDLE_CYCLES, so a heartbeat can never land inside a line packet
// (v29: true inter-line idle is vblank, >= 670 us; DDR read bubbles are
//  microseconds -- see IDLE_CYCLES note).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module bringup_heartbeat #(
    parameter HB_CYCLES   = 100_000, // 1 ms at 100 MHz
    parameter IDLE_CYCLES = 5000     // v29: video-fifo quiet time before
                                     // injection.  128 cycles (1.28 us) was
                                     // SHORTER than DDR3 read-latency
                                     // bubbles, so heartbeats landed INSIDE
                                     // line payloads (the horizontal-band
                                     // root cause, bench 2026-11-20: foreign
                                     // pair values == heartbeat header
                                     // fields, 16k-byte insertions == the
                                     // measured 2-byte phase slips).
                                     // 5000 cycles = 50 us: above any mid-
                                     // line bubble, below true inter-line
                                     // idle (vblank >= 670 us), telemetry
                                     // still flows every vblank + when idle.
) (
    input  wire         clk_usb,
    input  wire         rstn,

    // telemetry, all usb-domain or pre-synchronized upstream
    input  wire [15:0]  status_bits,
    input  wire [3:0]   dbg_main_st,
    input  wire [4:0]   dbg_step,
    input  wire         i2c_stuck,
    input  wire         sysrstn_n,
    input  wire         ft601_rstn_n,
    input  wire         ddr_pll_lock_u,
    input  wire         init_calib_u,
    input  wire         hpd_assert,
    input  wire         stream_en,
    input  wire         stab_u,
    input  wire         htot_ok_u,
    input  wire         vid_int_event,
    input  wire [31:0]  cmd_last_w2,
    input  wire [31:0]  cmd_last_w3,
    input  wire [15:0]  cmd_pkt_cnt,
    input  wire [15:0]  fsm_state,      // park forensics, takes over page 5
    input  wire [7:0]   dbg_robust_state,
    input  wire [15:0]  cmd_magic_cnt,

    // video FIFO read side (u_ddr_rd_fifo)
    output wire         vid_rd_en,
    input  wire         vid_rd_valid,
    input  wire [127:0] vid_rd_data,
    input  wire         vid_rd_empty,

    // FT601 read stream (u_ft601 side)
    input  wire         ft_rd_en,
    output wire         ft_rd_valid,
    output wire [127:0] ft_rd_data,
    output wire         ft_rd_empty
);

    localparam [12:0] IDLE = IDLE_CYCLES[12:0];
    localparam [16:0] HB_MAX = HB_CYCLES - 1;

    // ------------------------------------------------------ heartbeat packets
    reg  [16:0]  hb_div;
    wire         hb_tick = (hb_div == HB_MAX);
    reg  [31:0]  hb_cnt;
    reg  [2:0]   page;
    reg          hb_wr_en;
    reg [127:0]  hb_wr_data;
    wire         hb_fifo_full;

    wire [15:0] page_payload =
        (page == 3'd0) ? {dbg_robust_state[6:0], init_calib_u, ddr_pll_lock_u,
                          ft601_rstn_n, sysrstn_n, i2c_stuck, dbg_main_st} :
        (page == 3'd1) ? cmd_last_w2[15:0] :
        (page == 3'd2) ? cmd_last_w2[31:16] :
        (page == 3'd3) ? cmd_last_w3[15:0] :
        (page == 3'd4) ? cmd_last_w3[31:16] :
        (page == 3'd5) ? fsm_state :    // {crop_valid,detect_done,svc_poll,
                                        //  svc_from_online,det_changed,
                                        //  3'b0, stable_ms[7:0]}
        (page == 3'd6) ? cmd_magic_cnt :
                         {7'd0, dbg_step, stream_en, stab_u, htot_ok_u,
                          vid_int_event};

    wire [127:0] hb_header = {status_bits, page_payload, 24'hA551C2,
                              3'd1,              // type = STATUS
                              page,              // fmt slot carries page id
                              1'b0, 1'b1,        // OVERRUN=0, EOLF=1
                              16'd0, 16'hFFFF, hb_cnt};

    always @(posedge clk_usb or negedge rstn) begin
        if (!rstn) begin
            hb_div <= 17'd0; hb_cnt <= 32'd0; page <= 3'd0;
            hb_wr_en <= 1'b0; hb_wr_data <= 128'd0;
        end else begin
            hb_wr_en <= 1'b0;
            if (hb_tick) begin
                hb_div <= 17'd0;
                if (!hb_fifo_full) begin      // low priority: skip if backed up
                    hb_wr_en   <= 1'b1;
                    hb_wr_data <= hb_header;
                    hb_cnt     <= hb_cnt + 32'd1;
                    page       <= page + 3'd1;
                end
            end else begin
                hb_div <= hb_div + 17'd1;
            end
        end
    end

    // ------------------------------------------------------ heartbeat FIFO
    wire         hb_rd_en, hb_rd_valid, hb_rd_empty;
    wire [127:0] hb_rd_data;

    async_fifo_dc #(.DW(128), .DEPTH_LOG2(4)) u_hb_fifo (
        .wr_clk       (clk_usb),
        .wr_rstn      (rstn),
        .wr_en        (hb_wr_en),
        .wr_data      (hb_wr_data),
        .wr_full      (hb_fifo_full),
        .wr_free_words(),
        .rd_clk       (clk_usb),
        .rd_rstn      (rstn),
        .rd_en        (hb_rd_en),
        .rd_data      (hb_rd_data),
        .rd_valid     (hb_rd_valid),
        .rd_empty     (hb_rd_empty)
    );

    // ------------------------------------------------------ read arbiter
    // Pops come from exactly one source per ft_rd_en cycle; sel_q locks at the
    // pop and muxes valid/data one cycle later.  Heartbeat words are only
    // taken while the video FIFO has been quiet for IDLE cycles, so they never
    // split a line packet.
    reg  [12:0] idle_cnt;
    reg        sel_q;
    // v30: gate on !stream_en -- heartbeat telemetry is only needed while the
    // video stream is DOWN (park/re-init/debug); mid-stream it is redundant
    // (every line header already carries status_bits + drop_cnt) and its
    // insertion was the 16-byte banding root cause (bench forensics
    // 2026-11-20: heartbeat bytes decoded as "foreign pair values", k*16-byte
    // phase slips).  With this gate the two flows can no longer interleave.
    wire       take_hb = !hb_rd_empty && (idle_cnt >= IDLE) && !stream_en;

    assign vid_rd_en   = ft_rd_en & ~take_hb;
    assign hb_rd_en    = ft_rd_en &  take_hb;
    assign ft_rd_valid = sel_q ? hb_rd_valid : vid_rd_valid;
    assign ft_rd_data  = sel_q ? hb_rd_data : vid_rd_data;
    assign ft_rd_empty = take_hb ? hb_rd_empty : vid_rd_empty;

    always @(posedge clk_usb or negedge rstn) begin
        if (!rstn) begin
            idle_cnt <= 13'd0; sel_q <= 1'b0;
        end else begin
            // sel_q tracks take_hb every cycle: a pop at cycle N muxes its
            // valid/data with take_hb(N) at N+1, and ft_rd_valid uses each
            // FIFO's actual registered valid flag.
            sel_q <= take_hb;
            if ((ft_rd_en && !take_hb) || !vid_rd_empty)
                idle_cnt <= 13'd0;
            else if (idle_cnt != 13'h1FFF)
                idle_cnt <= idle_cnt + 13'd1;
        end
    end

    // hpd_assert is not packed into pages 1..7; keep it referenced so the
    // port stays in the header contract for host-side tooling.
    wire unused_ok = &{1'b0, hpd_assert, dbg_robust_state[7]};

endmodule
