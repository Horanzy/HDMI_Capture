// -----------------------------------------------------------------------------
// ft601_master.v -- 128-bit video FIFO to FT601 32-bit 245-sync-FIFO writer
//
// v31 (bench 2026-11-21): fixes two measured hardware defects of the old writer:
//
//  1. Lost words on TXE_N stalls (horizontal-band root cause).
//     In FT601 245 Sync FIFO mode (DS_FT600Q-FT601Q Fig 4.7), FT601 latches
//     o_data at edge k iff o_wr_n==0 AND TXE_N==0 at edge k.  The old writer
//     registered both txe_n_q and o_wr_n/o_data, so every time FT601's 4 KB
//     FIFO filled (TXE_N 0->1), 2 words (8 bytes) were silently dropped by
//     FT601 while counted as sent (bench: 31% of 1616 B lines arrived as
//     1608 B, spaced at exact 4096 B multiples -> 8 mod 5 = 3 packed-422
//     phase slip).
//     Fix: txe_n_pad is registered ONLY into txe_n_q (0 LUTs -> meets the
//     7.07 ns input-delay SDC with margin).  Every launched word is judged
//     one edge later via prev_wr & txe_n_q:
//       - prev_wr && !squash && !txe_n_q: accepted -> ap++, conf_cnt++
//       - prev_wr && !squash &&  txe_n_q: rejected -> rewind lp <= ap and
//         squash the second in-flight word (if wr_active==1).
//     Bench forensics on a2.raw confirmed FT601 TXE_N high pulses always span
//     >=2 cycles (100% of 4-byte drops occurred at end-of-burst boundaries,
//     never mid-burst).  dbg_reorder_cnt flags if a squashed word is ever
//     accepted on a hypothetical 1-cycle pulse.
//
//  2. USB short-packet fragmentation.
//     FT601 commits a USB short packet whenever WR_N deasserts on a non-1024 B
//     boundary (DS_FT600Q-FT601Q p16-17), terminating host transfers early
//     (bench: 100% short completions, ~11 KB avg).  S_BURST now starts only
//     when upstream holds >= BURST_WORDS/4 128-bit words (4 KB = 4 full 1 KB
//     USB3 packets) and transmits an exact 4 KB block without bubbles.  Tails
//     (end-of-frame leftovers, heartbeats) flush cleanly after FLUSH_CYCLES.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module ft601_master #(
    parameter integer BURST_WORDS  = 1024,   // 32-bit words per full burst (4 KB)
    parameter integer FLUSH_CYCLES = 20000,  // 200 us at 100 MHz
    parameter integer GAP_CYCLES   = 3
) (
    input  wire         clk_usb,
    input  wire         rstn,
    output reg          fifo_rd_en,
    input  wire         fifo_rd_valid,
    input  wire [127:0] fifo_rd_data,
    input  wire         fifo_rd_empty,
    input  wire         fifo_burst_ready,    // upstream >= BURST_WORDS/4 words
    input  wire         txe_n_pad,
    input  wire         cmd_inhibit,
    output reg  [31:0]  o_data,
    output reg  [3:0]   o_be,
    (* syn_preserve = 1, syn_useioff = 1 *) output reg o_wr_n,
    output reg  [15:0]  dbg_reject_cnt,
    output reg  [15:0]  dbg_reorder_cnt
);

    localparam [1:0]  S_IDLE = 2'd0, S_BURST = 2'd1, S_FLUSH = 2'd2,
                      S_GAP  = 2'd3;
    localparam [11:0] BURST_N = BURST_WORDS[11:0];
    localparam [15:0] FLUSH_N = FLUSH_CYCLES[15:0];
    localparam [2:0]  GAP_N   = GAP_CYCLES[2:0];

    // 4 x 128-bit ring = 16 x 32-bit words.  wp counts 128-bit slots (0..7);
    // lp and ap count 32-bit words (0..31).
    reg [127:0] ring [0:3];
    reg [2:0]   wp;
    reg [4:0]   lp, ap;
    reg [4:0]   rsv_occ;       // registered occ + (pend ? 4 : 0), keeps fifo_rd_en fast
    reg         pend;

    (* syn_preserve = 1, syn_useioff = 1 *) reg txe_n_q;
    reg         wr_active;     // internal twin of !o_wr_n so o_wr_n has fanout=1
    reg         prev_wr;
    reg         squash;
    reg [1:0]   state;
    reg [11:0]  conf_cnt;
    reg [15:0]  flush_tmr;
    reg [2:0]   gap_cnt;

    wire [4:0]  wp_w     = {wp, 2'b00};
    wire [4:0]  occ      = wp_w - ap;
    wire [4:0]  ready    = wp_w - lp;
    wire [4:0]  inflight = lp - ap;
    wire        active   = (state == S_BURST) || (state == S_FLUSH);

    wire        room     = (conf_cnt + {7'd0, inflight}) < BURST_N;
    wire        launch   = active && !txe_n_q && !squash && !cmd_inhibit
                        && (ready != 5'd0) && room;

    always @(*) begin
        fifo_rd_en = active && !cmd_inhibit && !fifo_rd_empty && (rsv_occ <= 5'd12);
    end

    wire [127:0] cur_slot = ring[lp[3:2]];
    reg  [31:0]  out_word;
    always @(*) begin
        case (lp[1:0])
            2'd0:    out_word = cur_slot[31:0];
            2'd1:    out_word = cur_slot[63:32];
            2'd2:    out_word = cur_slot[95:64];
            default: out_word = cur_slot[127:96];
        endcase
    end

    wire ring_drained = (occ == 5'd0) && !pend && fifo_rd_empty
                     && !wr_active && !prev_wr;

    wire acc_now = prev_wr && !squash && !txe_n_q;
    wire rej_now = prev_wr && !squash &&  txe_n_q;
    wire [11:0] conf_next = acc_now ? (conf_cnt + 12'd1) : conf_cnt;

    always @(posedge clk_usb) begin
        if (fifo_rd_valid)
            ring[wp[1:0]] <= fifo_rd_data;
    end

    always @(posedge clk_usb or negedge rstn) begin
        if (!rstn) begin
            txe_n_q         <= 1'b1;
            wp              <= 3'd0;
            lp              <= 5'd0;
            ap              <= 5'd0;
            rsv_occ         <= 5'd0;
            pend            <= 1'b0;
            wr_active       <= 1'b0;
            prev_wr         <= 1'b0;
            squash          <= 1'b0;
            state           <= S_IDLE;
            conf_cnt        <= 12'd0;
            flush_tmr       <= 16'd0;
            gap_cnt         <= 3'd0;
            o_data          <= 32'h0;
            o_be            <= 4'hF;
            o_wr_n          <= 1'b1;
            dbg_reject_cnt  <= 16'd0;
            dbg_reorder_cnt <= 16'd0;
        end else begin
            txe_n_q <= txe_n_pad;
            pend    <= fifo_rd_en;
            if (fifo_rd_valid)
                wp <= wp + 3'd1;
            rsv_occ <= rsv_occ + (fifo_rd_en ? 5'd4 : 5'd0)
                               - (acc_now    ? 5'd1 : 5'd0);

            // ---- judge the word that was on the pins at the previous edge
            prev_wr <= wr_active;
            if (prev_wr) begin
                if (squash) begin
                    squash <= 1'b0;
                    if (!txe_n_q && dbg_reorder_cnt != 16'hFFFF)
                        dbg_reorder_cnt <= dbg_reorder_cnt + 16'd1;
                end else if (!txe_n_q) begin
                    ap <= ap + 5'd1;
                end else begin
                    squash <= wr_active;
                    if (dbg_reject_cnt != 16'hFFFF)
                        dbg_reject_cnt <= dbg_reject_cnt + 16'd1;
                end
            end

            // ---- launch pointer and bus outputs
            if (rej_now)
                lp <= ap;
            else if (launch)
                lp <= lp + 5'd1;

            o_data    <= out_word;
            o_be      <= 4'hF;
            o_wr_n    <= !launch;
            wr_active <= launch;

            // ---- burst framing
            case (state)
                S_IDLE: begin
                    conf_cnt <= 12'd0;
                    if (fifo_burst_ready) begin
                        state     <= S_BURST;
                        flush_tmr <= 16'd0;
                    end else if (!fifo_rd_empty || (occ != 5'd0)) begin
                        if (flush_tmr == FLUSH_N) begin
                            state     <= S_FLUSH;
                            flush_tmr <= 16'd0;
                        end else begin
                            flush_tmr <= flush_tmr + 16'd1;
                        end
                    end else begin
                        flush_tmr <= 16'd0;
                    end
                end
                S_BURST: begin
                    conf_cnt <= conf_next;
                    if (conf_next == BURST_N) begin
                        state     <= S_GAP;
                        flush_tmr <= 16'd0;
                    end else if (ring_drained) begin
                        if (flush_tmr == FLUSH_N) begin
                            state     <= S_GAP;
                            flush_tmr <= 16'd0;
                        end else begin
                            flush_tmr <= flush_tmr + 16'd1;
                        end
                    end else begin
                        flush_tmr <= 16'd0;
                    end
                end
                S_FLUSH: begin
                    conf_cnt <= conf_next;
                    if ((conf_next == BURST_N) || ring_drained)
                        state <= S_GAP;
                end
                default: begin
                    conf_cnt <= 12'd0;
                    if (gap_cnt == GAP_N) begin
                        gap_cnt <= 3'd0;
                        state   <= S_IDLE;
                    end else begin
                        gap_cnt <= gap_cnt + 3'd1;
                    end
                end
            endcase
        end
    end

endmodule
