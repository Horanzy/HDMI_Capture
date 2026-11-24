// -----------------------------------------------------------------------------
// ft601_cmd_rx.v -- host->device in-band command receiver (FT601 OUT FIFO)
//
// Rationale (docs/README.md "control plane"):
//   The FT601 is a dumb FIFO; USB EP0 vendor requests terminate inside the
//   FT601 and cannot reach the FPGA.  Host->device control therefore uses the
//   FT601 OUT (USB OUT) FIFO: the host bulk-writes 16-byte command packets,
//   the FPGA reads them here.  Compile-time parameter EN_CMD_PATH=0 disables
//   the whole module (OE_N/RD_N then stay high forever, matching the frozen
//   "read direction unused" hardware note; crop stays at its defaults).
//
// Command packet (16 bytes, little-endian on the wire):
//   byte0..3  'B','F','C','P'   (0x42 0x46 0x43 0x50)
//   byte4     cmd   : 0x02=SOFT_RESET, 0x10=TX_TEST_ON, 0x11=TX_TEST_OFF,
//                     0x20=CROP_ON (640x640 fmt5), 0x21=CROP_OFF (full-frame 8-bit UYVY fmt6)
//   byte5     len   : 8
//   byte6..15 reserved (crop is automatic from measured IT68051 timing)
//
// v32: FT601 DS Fig 4.6 continuous 245-mode read + streaming BFCP matcher.
//   - Drops the broken 1-cycle RD_N pulse / fixed-4-word framing; keeps OE_N=0
//     then RD_N=0 held continuously while !rxf_n_q (up to 256 beats/burst).
//   - cmd_active lags cmd_inhibit by 1 full cycle (C_QUIESCE) so ft601_master
//     stops driving cleanly before DATA/BE tri-states on the following negedge.
//   - Streaming sliding-window matcher (prev_word == MAGIC && data_q[15:8] == 8)
//     decodes BFCP commands at any word alignment.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module ft601_cmd_rx #(
    parameter EN_CMD_PATH = 1
) (
    input  wire        clk_usb,
    input  wire        rstn,
    // FT601 pads
    input  wire        rxf_n_pad,          // low = OUT FIFO has data
    input  wire [31:0] data_in_pad,        // FT601-driven DATA (captured here)
    (* syn_preserve = 1, syn_useioff = 1 *) output reg oe_n, // posedge-launched, output IODELAY at top
    (* syn_preserve = 1, syn_useioff = 1 *) output reg rd_n, // posedge-launched, output IODELAY at top
    // decoded command
    output reg         cmd_soft_rst_req,
    output reg         cmd_tx_test_en,     // 0=normal stream, 1=400 MB/s FT601 TX counter
    output reg         cmd_crop_en,        // 1=640x640 crop (default), 0=full-frame 8-bit UYVY
    output wire        cmd_active,         // high while a read owns the bus
    output wire        cmd_inhibit,        // also blocks the last write before read entry
    // selftest observability: OUT-path evidence (usb domain).  Every drained
    // packet is counted; its first two words are latched regardless of magic
    // so the host can echo arbitrary patterns through the junk path.
    output reg  [31:0] dbg_last_w0,
    output reg  [31:0] dbg_last_w1,
    output reg  [31:0] dbg_last_w2,
    output reg  [31:0] dbg_last_w3,
    output reg  [15:0] dbg_pkt_cnt,
    output reg  [15:0] dbg_magic_cnt
);

    localparam [31:0] MAGIC = 32'h50434642;  // bytes 'B','F','C','P' on wire

    // ------------------------------------------------------- pad captures
    (* syn_preserve = 1, syn_useioff = 1 *) reg        rxf_n_q;
    (* syn_preserve = 1, syn_useioff = 1 *) reg [31:0] data_q;
    always @(posedge clk_usb or negedge rstn) begin
        if (!rstn) begin
            rxf_n_q <= 1'b1;
            data_q  <= 32'h0;
        end else begin
            rxf_n_q <= rxf_n_pad;
            data_q  <= data_in_pad;              // IOB capture
        end
    end

    // ------------------------------------------------------- read sequence
    localparam [2:0] C_IDLE     = 3'd0,
                     C_QUIESCE  = 3'd1,
                     C_BUS_REL  = 3'd2,
                     C_OE_WAIT  = 3'd3,
                     C_RD_RUN   = 3'd4,
                     C_RD_DRAIN = 3'd5,
                     C_RELEASE  = 3'd6;

    reg [2:0]  cst;
    reg [7:0]  beat_cnt;
    reg        oe_active;                    // internal shadow of !oe_n (keeps oe_n fanout=1)
    reg        rd_active;                    // internal shadow of !rd_n (keeps rd_n fanout=1)
    reg        rd_fired;                     // 1-cycle pipeline of rd_active
    reg [31:0] prev_word;

    reg oe_next_n, rd_next_n;
    always @(*) begin
        oe_next_n = 1'b1;
        rd_next_n = 1'b1;
        if (EN_CMD_PATH) begin
            case (cst)
                C_IDLE, C_QUIESCE, C_RD_DRAIN, C_RELEASE: begin
                    oe_next_n = 1'b1;
                    rd_next_n = 1'b1;
                end
                C_BUS_REL: begin
                    oe_next_n = rxf_n_q;
                    rd_next_n = 1'b1;
                end
                C_OE_WAIT: begin
                    oe_next_n = rxf_n_q;
                    rd_next_n = rxf_n_q;
                end
                C_RD_RUN: begin
                    if (rxf_n_q || (beat_cnt == 8'd255)) begin
                        oe_next_n = 1'b1;
                        rd_next_n = 1'b1;
                    end else begin
                        oe_next_n = !oe_active;
                        rd_next_n = !rd_active;
                    end
                end
                default: begin
                    oe_next_n = 1'b1;
                    rd_next_n = 1'b1;
                end
            endcase
        end
    end

    // Keep bus-direction control on the original state-only path.  cmd_active
    // holds off tri-stating for one full cycle (C_QUIESCE) after cmd_inhibit
    // stops ft601_master writes, protecting FT601 write hold before release.
    assign cmd_active  = (cst != C_IDLE) && (cst != C_QUIESCE) && EN_CMD_PATH;
    assign cmd_inhibit = ((cst != C_IDLE) || !rxf_n_q) & EN_CMD_PATH;

    always @(posedge clk_usb or negedge rstn) begin
        if (!rstn) begin
            cst <= C_IDLE;
            beat_cnt <= 8'd0;
            oe_n <= 1'b1; rd_n <= 1'b1;
            oe_active <= 1'b0; rd_active <= 1'b0; rd_fired <= 1'b0;
            prev_word <= 32'h0;
            cmd_soft_rst_req <= 1'b0;
            cmd_tx_test_en <= 1'b0;
            cmd_crop_en <= 1'b1;
            dbg_last_w0 <= 32'h0; dbg_last_w1 <= 32'h0;
            dbg_last_w2 <= 32'h0; dbg_last_w3 <= 32'h0;
            dbg_pkt_cnt <= 16'h0; dbg_magic_cnt <= 16'h0;
        end else begin
            cmd_soft_rst_req <= 1'b0;
            // Drive oe_n/rd_n unconditionally from combinational next-state so
            // Q has fanout=1 (no hold-feedback LUT) and can pack near the IOB.
            oe_n      <= oe_next_n;
            rd_n      <= rd_next_n;
            oe_active <= !oe_next_n;
            rd_active <= !rd_next_n;
            if (!EN_CMD_PATH) begin
                cst <= C_IDLE;
                rd_fired <= 1'b0;
            end else begin
                case (cst)
                    C_IDLE: begin
                        rd_fired <= 1'b0;
                        beat_cnt <= 8'd0;
                        if (!rxf_n_q)
                            cst <= C_QUIESCE;
                    end
                    C_QUIESCE: begin
                        cst <= rxf_n_q ? C_IDLE : C_BUS_REL;
                    end
                    C_BUS_REL: begin
                        // DATA/BE released on preceding negedge via cmd_active_n
                        if (rxf_n_q)
                            cst <= C_IDLE;
                        else
                            cst <= C_OE_WAIT;
                    end
                    C_OE_WAIT: begin
                        if (rxf_n_q) begin
                            cst <= C_RELEASE;
                        end else begin
                            beat_cnt <= 8'd0;
                            cst <= C_RD_RUN;
                        end
                    end
                    C_RD_RUN: begin
                        rd_fired <= rd_active;
                        if (rd_fired && !rxf_n_q) begin
                            dbg_pkt_cnt <= dbg_pkt_cnt + 16'd1;
                            dbg_last_w0 <= dbg_last_w1;
                            dbg_last_w1 <= dbg_last_w2;
                            dbg_last_w2 <= dbg_last_w3;
                            dbg_last_w3 <= data_q;
                            if (prev_word == MAGIC && data_q[15:8] == 8'd8) begin
                                dbg_magic_cnt <= dbg_magic_cnt + 16'd1;
                                if (data_q[7:0] == 8'h02) begin
                                    cmd_soft_rst_req <= 1'b1;
                                    cmd_tx_test_en   <= 1'b0;
                                end else if (data_q[7:0] == 8'h10) begin
                                    cmd_tx_test_en <= 1'b1;
                                end else if (data_q[7:0] == 8'h11) begin
                                    cmd_tx_test_en <= 1'b0;
                                end else if (data_q[7:0] == 8'h20) begin
                                    cmd_crop_en <= 1'b1;
                                end else if (data_q[7:0] == 8'h21) begin
                                    cmd_crop_en <= 1'b0;
                                end
                            end
                            prev_word <= data_q;
                        end
                        if (rxf_n_q || (beat_cnt == 8'd255)) begin
                            cst <= C_RD_DRAIN;
                        end else begin
                            beat_cnt <= beat_cnt + 8'd1;
                        end
                    end
                    C_RD_DRAIN: begin
                        rd_fired <= 1'b0;
                        if (rd_fired && !rxf_n_q) begin
                            dbg_pkt_cnt <= dbg_pkt_cnt + 16'd1;
                            dbg_last_w0 <= dbg_last_w1;
                            dbg_last_w1 <= dbg_last_w2;
                            dbg_last_w2 <= dbg_last_w3;
                            dbg_last_w3 <= data_q;
                            if (prev_word == MAGIC && data_q[15:8] == 8'd8) begin
                                dbg_magic_cnt <= dbg_magic_cnt + 16'd1;
                                if (data_q[7:0] == 8'h02) begin
                                    cmd_soft_rst_req <= 1'b1;
                                    cmd_tx_test_en   <= 1'b0;
                                end else if (data_q[7:0] == 8'h10) begin
                                    cmd_tx_test_en <= 1'b1;
                                end else if (data_q[7:0] == 8'h11) begin
                                    cmd_tx_test_en <= 1'b0;
                                end else if (data_q[7:0] == 8'h20) begin
                                    cmd_crop_en <= 1'b1;
                                end else if (data_q[7:0] == 8'h21) begin
                                    cmd_crop_en <= 1'b0;
                                end
                            end
                            prev_word <= data_q;
                        end
                        cst <= C_RELEASE;
                    end
                    C_RELEASE: begin
                        rd_fired <= 1'b0;
                        cst <= C_IDLE;
                    end
                    default: cst <= C_IDLE;
                endcase
            end
        end
    end

endmodule
