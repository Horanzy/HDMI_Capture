// -----------------------------------------------------------------------------
// i2c_master_od_tb.v -- I2C waveform legality checks for the bit engine.
//
// Models the open-drain bus with pullups and monitors the two properties that
// broke the IT68051 EDID-SRAM slave:
//   1. DATA SETUP: when SCL rises, SDA must already be stable for at least
//      SETUP_CYCLES clocks (a last-cycle data change left only 1 clock).
//   2. NO SPURIOUS STOP: SDA may only rise while SCL is high if the STOP
//      command is in progress (otherwise the slave reads a STOP that kills
//      the START of the transaction).
// Also checks the byte sequence on the wire: 0x90, 0x0F, 0x00 with correct
// START/STOP framing.
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module i2c_master_od_tb;
    localparam CLK_DIV = 125;              // same as the design (1.25 us/quarter bit)
    localparam SETUP_CYCLES = 25;          // I2C fast mode tSU;DAT >= 250 ns = 25 clk @100 MHz

    reg clk = 1'b0;
    always #5 clk = ~clk;
    reg rstn = 1'b0;

    wire scl_drv_n, sda_drv_n;
    reg  [2:0] cmd;
    reg        cmd_wr;
    reg  [7:0] tx_byte;
    reg        ack_mst;
    wire       busy, done, ack_err, scl_stuck;
    wire [7:0] rx_byte;

    // open-drain bus with 10k pullups
    wire scl = scl_drv_n ? 1'b1 : 1'b0;
    wire sda = sda_drv_n ? 1'b1 : 1'b0;

    i2c_master_od #(.CLK_DIV(CLK_DIV)) dut (
        .clk(clk), .rstn(rstn),
        .scl_drv_n(scl_drv_n), .sda_drv_n(sda_drv_n),
        .scl_in(scl), .sda_in(sda),
        .cmd(cmd), .ack_mst(ack_mst), .tx_byte(tx_byte), .cmd_wr(cmd_wr),
        .busy(busy), .done(done), .rx_byte(rx_byte),
        .ack_err(ack_err), .scl_stuck(scl_stuck)
    );

    localparam CMD_START = 3'h1, CMD_TX = 3'h2, CMD_STOP = 3'h4;

    integer errors = 0;
    reg scl_q = 1'b1, sda_q = 1'b1;
    integer sda_stable = 0;                 // clocks since the last SDA change
    integer scl_high_cnt = 0;

    always @(posedge clk) begin
        sda_stable <= (sda != sda_q) ? 0 : sda_stable + 1;
        if (scl != scl_q) scl_high_cnt <= 0;
        else if (scl) scl_high_cnt <= scl_high_cnt + 1;

        // 1. data setup check on every SCL rise
        if (scl_q == 1'b0 && scl == 1'b1 && sda_stable < SETUP_CYCLES) begin
            $display("[FAIL] t=%0t SCL rise with SDA stable only %0d clocks",
                     $time, sda_stable);
            errors = errors + 1;
        end
        // 2. SDA rising while SCL high must be a STOP
        if (scl == 1'b1 && sda_q == 1'b0 && sda == 1'b1 && dut.st != 4'd9) begin
            $display("[FAIL] t=%0t SDA rose while SCL high outside STOP (st=%0d)",
                     $time, dut.st);
            errors = errors + 1;
        end
        scl_q <= scl;
        sda_q <= sda;
    end

    // byte decoder: sample SDA on SCL rising edges, 8 bits + ack
    integer bitcnt = 0;
    reg [7:0] sh = 8'h0;
    integer bytes_ok = 0;
    reg [7:0] expect_q[$];

    always @(posedge clk) begin
        if (scl_q == 1'b0 && scl == 1'b1 && dut.st != 4'd2 && dut.st != 4'd1) begin
            if (bitcnt < 8) begin
                sh = {sh[6:0], sda};
                bitcnt = bitcnt + 1;
            end else begin
                bitcnt = 0;
                if (expect_q.size() > 0) begin
                    if (sh !== expect_q[0]) begin
                        $display("[FAIL] t=%0t byte %02X != expected %02X",
                                 $time, sh, expect_q[0]);
                        errors = errors + 1;
                    end else begin
                        bytes_ok = bytes_ok + 1;
                    end
                    expect_q.pop_front();
                end
            end
        end
    end

    task send(input [2:0] c, input [7:0] d);
        begin
            @(posedge clk);
            while (busy) @(posedge clk);
            cmd <= c; tx_byte <= d; cmd_wr <= 1'b1;
            @(posedge clk);
            cmd_wr <= 1'b0;
            @(posedge clk);
            while (busy) @(posedge clk);
        end
    endtask

    initial begin
        cmd = 3'h0; cmd_wr = 1'b0; tx_byte = 8'h0; ack_mst = 1'b1;
        repeat (5) @(posedge clk);
        rstn = 1'b1;
        repeat (5) @(posedge clk);

        expect_q.push_back(8'h90);
        expect_q.push_back(8'h0F);
        expect_q.push_back(8'h00);
        send(CMD_START, 8'h00);
        send(CMD_TX, 8'h90);
        send(CMD_TX, 8'h0F);
        send(CMD_TX, 8'h00);
        send(CMD_STOP, 8'h00);
        repeat (20) @(posedge clk);

        if (expect_q.size() != 0) begin
            $display("[FAIL] %0d bytes never captured", expect_q.size());
            errors = errors + 1;
        end
        $display("---- summary: bytes_ok=%0d errors=%0d ----", bytes_ok, errors);
        if (errors == 0 && bytes_ok == 3) $display("TB i2c_master_od: PASS");
        else                              $display("TB i2c_master_od: FAIL");
        $finish;
    end
endmodule
