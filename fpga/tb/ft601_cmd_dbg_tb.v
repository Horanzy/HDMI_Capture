// -----------------------------------------------------------------------------
// ft601_cmd_dbg_tb.v -- selftest OUT-path echo registers
//
// Sends two VALID 16-byte packets (magic 'BFCP', len 8, cmd != 2 so the FSM
// takes the C_RELEASE path with no junk walk): the pattern rides in the free
// words 2/3 and must be captured into dbg_last_w2/w3; w0/w1 echo the fixed
// magic+len+cmd.  rxf_n is held low until the fourth word is latched
// (presented == base+4), then released; the packet boundary therefore stays
// clean and pkt_cnt/magic_cnt advance by exactly one per send.
// Word presentation mirrors the FSM sampling: data_in_pad is captured into
// data_q at the posedge ending C_WAIT (cst==7 with rd_n low).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module ft601_cmd_dbg_tb;
    reg clk = 1'b0;
    always #5 clk = ~clk;
    reg rstn = 1'b0;

    reg         rxf_n_pad = 1'b1;
    reg [31:0]  data_in_pad = 32'h0;
    wire        oe_n, rd_n;
    wire        cmd_soft_rst_req, cmd_active, cmd_inhibit;
    wire [31:0] dbg_last_w0, dbg_last_w1, dbg_last_w2, dbg_last_w3;
    wire [15:0] dbg_pkt_cnt, dbg_magic_cnt;

    ft601_cmd_rx #(.EN_CMD_PATH(1)) dut (
        .clk_usb(clk), .rstn(rstn),
        .rxf_n_pad(rxf_n_pad), .data_in_pad(data_in_pad),
        .oe_n(oe_n), .rd_n(rd_n),
        .cmd_soft_rst_req(cmd_soft_rst_req),
        .cmd_active(cmd_active), .cmd_inhibit(cmd_inhibit),
        .dbg_last_w0(dbg_last_w0), .dbg_last_w1(dbg_last_w1),
        .dbg_last_w2(dbg_last_w2), .dbg_last_w3(dbg_last_w3),
        .dbg_pkt_cnt(dbg_pkt_cnt), .dbg_magic_cnt(dbg_magic_cnt)
    );

    reg [31:0] words [0:7];
    integer    presented = 0;
    integer    errors = 0;
    reg        soft_rst_seen = 0;

    // advance the presented word at the sampling edge (end of C_WAIT)
    always @(posedge clk or negedge rstn) begin
        if (!rstn) presented <= 0;
        else if (rd_n == 1'b0 && dut.cst == 3'd7)
            presented <= presented + 1;
    end
    always @(*) data_in_pad = words[presented];

    always @(posedge clk) begin
        if (cmd_soft_rst_req) soft_rst_seen = 1;
    end

    task send_packet(input [31:0] w0v, input [31:0] w1v,
                     input [31:0] w2v, input [31:0] w3v);
        integer base;
        begin
            base = presented;
            words[base + 0] = w0v;
            words[base + 1] = w1v;
            words[base + 2] = w2v;
            words[base + 3] = w3v;
            @(posedge clk);
            rxf_n_pad <= 1'b0;                  // FT601 has a packet
            wait (presented == base + 4);       // all four words latched
            repeat (2) @(posedge clk);
            rxf_n_pad <= 1'b1;                  // release before C_IDLE
            wait (dut.cst == 3'd6);             // C_RELEASE
            @(posedge clk);
            wait (dut.cst == 3'd0);             // back to C_IDLE
            repeat (3) @(posedge clk);
        end
    endtask

    initial begin
        repeat (10) @(posedge clk);
        rstn = 1'b1;
        repeat (10) @(posedge clk);

        // packet 1: valid magic, len 8, cmd 2 -> SOFT_RESET decoded
        send_packet(32'h50434642, 32'h0000_0802,
                    32'h1111_2222, 32'h3333_4444);
        if (!soft_rst_seen) begin
            $display("[FAIL] SOFT_RESET not decoded");
            errors = errors + 1;
        end
        if (dbg_pkt_cnt !== 16'd1 || dbg_magic_cnt !== 16'd1) begin
            $display("[FAIL] counts after pkt1: pkt=%0d magic=%0d",
                     dbg_pkt_cnt, dbg_magic_cnt);
            errors = errors + 1;
        end
        if (dbg_last_w0 !== 32'h50434642 || dbg_last_w1 !== 32'h0000_0802
            || dbg_last_w2 !== 32'h1111_2222 || dbg_last_w3 !== 32'h3333_4444) begin
            $display("[FAIL] pkt1 echo w0=%h w1=%h w2=%h w3=%h",
                     dbg_last_w0, dbg_last_w1, dbg_last_w2, dbg_last_w3);
            errors = errors + 1;
        end

        // packet 2: valid magic, cmd 0x5A (ignored), pattern in free words
        send_packet(32'h50434642, 32'h0000_085A,
                    32'hA0A5_5AA5, 32'h0F0F_1234);
        if (dbg_pkt_cnt !== 16'd2 || dbg_magic_cnt !== 16'd2) begin
            $display("[FAIL] counts after pkt2: pkt=%0d magic=%0d",
                     dbg_pkt_cnt, dbg_magic_cnt);
            errors = errors + 1;
        end
        if (dbg_last_w2 !== 32'hA0A5_5AA5 || dbg_last_w3 !== 32'h0F0F_1234) begin
            $display("[FAIL] pkt2 echo w2=%h w3=%h", dbg_last_w2, dbg_last_w3);
            errors = errors + 1;
        end

        $display("---- summary: errors=%0d ----", errors);
        if (errors == 0) $display("TB ft601_cmd_dbg: PASS");
        else             $display("TB ft601_cmd_dbg: FAIL");
        $finish;
    end
endmodule
