// -----------------------------------------------------------------------------
// init_ctrl.v -- IT68051 boot, init-table replay, EDID upload, stream
//                supervision, HPD (FT601 clock domain, 100 MHz)
//
// Sequence:
//   M_POR      : 20 ms fabric settle; FT601_RESET_N released (its POR is the
//                external 10k + 0.1uF RC, FPGA keeps it released)
//   M_RST_LO   : 68051_SYSRSTN low 10 ms (IT68051 hardware reset input)
//   M_RST_WAIT : SYSRSTN high, 100 ms boot delay
//   M_FETCH    : load next ROM op; OP_END -> EDID phase (EN_EDID) or M_TBLDONE
//   M_RUN      : execute op over i2c_master_od
//                WRITE  = bank switch + read-modify-write  (firmware hdmirxset)
//                WRITEF = bank switch + plain write        (firmware hdmirxwr)
//                DELAY ms, POLL (200 ms timeout then continue), END
//                Device address: write 0x90 / read 0x91 (7-bit 0x48;
//                PCADR pulled low on this board: R8(0R, pull-up to
//                OVDD33) is DNP / not populated, R6(10k) pulls PCADR
//                to GND -> address 0x90 per IT68051 datasheet Table 4-3)
//   EDID phase (after the init table, BEFORE video wait / HPD -- same order
//                as the EVB: iTE6805_Init_fsm() replays INIT_HDMI_TABLE at
//                iTE6805_DRV.c:2528 then calls iTE6805_EDID_Init() at :2562):
//     driven from edid_init script ROM (opwords 5=EDWR / 6=EDRD), mirroring
//     iTE6805_EDID.c: enable EDID RAM access (bank0 0x4B=0xA9), write the
//     254 payload bytes to EDID SRAM slave 0xA8 (checksum offsets 127/255
//     not written, HW takes them from regs 0xC9/0xCA), program 0xC9/0xC6/
//     0xC7/0xC8/0xCA for both banks, enable internal EDID (0xC5[0]=0) and
//     pulse 0xC5[4] with 1 ms per bank, then (EN_EDID_RB) read back at
//     0xA9 and compare.  HPD is only asserted later in M_WAIT->M_ONLINE,
//     so the EDID is always complete before the source sees HPD (the EVB
//     holds HPD low during the SRAM write, EDID.c:74-79).
//     EDRD read-back mismatch counts into ack_cnt (status [11:8]); an
//     address NACK on 0xA9 is not an error (readability not guaranteed by
//     EVB source) and jumps straight to the script END.
//   M_TBLDONE  : init_done (EDID included), 10 ms settle, then assert HPD
//   M_WAIT     : HPD stays asserted while the source reads EDID and starts
//                video; stream_en opens only after stable video
//   M_ONLINE   : HPD remains asserted.  Supervision: loss of stream_ok for
//                STREAM_LOST_MS, or host SOFT_RESET, releases HPD and replays
//                the full init + EDID (M_RST_LO).
//   M_LOST/M_ERR : cooldown, then full re-init.  HPD is asserted as soon as
//                the fresh EDID is complete, not gated on a video signal that
//                a normal HDMI source cannot produce before HPD.
//
// Fix vs v1: DELAY ops no longer issue a stray I2C START (which made the
// engine complete after ~10 us instead of the programmed ms -- the EDID
// 0xC5[4] shadow-reset pulse and the CAOF delays need real milliseconds).
//
// status_bits layout (word 3 of every packet, frozen):
//   [15:12] init_err_cnt   [11:8] i2c_ack_err_cnt (+ EDID read-back mismatches
//          seen during the EDID phase)
//   [7] stream_ok [6] htot_ok [5] vid_stable [4] init_done
//   [3] hpd_active [2] online [1] i2c_fail  [0] replay_active (table or EDID)
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module init_ctrl #(
    parameter AUTO_FORMAT       = 0,   // 0 = fixed YUV422; 1 = INT/AVI automatic format
    parameter STREAM_STABLE_MS = 100,
    parameter STREAM_LOST_MS   = 200,
    parameter POLL_TIMEOUT_MS  = 250,
    parameter EN_EDID          = 1,    // 0 = v1 behaviour (no EDID upload)
    parameter EN_EDID_RB       = 1,    // 0 = skip the EDID read-back words
    parameter SKIP_INIT_TABLE  = 0,    // 1 = go straight to the EDID phase (bring-up test)
    parameter TABLE_SETTLE_MS  = 0,    // wait this long after the register table
                                       // before the EDID phase (chip settling)
    parameter EDID_FIRST       = 0,    // 1 = EDID -> HPD -> table -> EDID again (workaround:
                                       //     the table breaks DDC serving on this part)
    parameter EDID_SCR_DEPTH   = 528,  // must match edid_init SCRIPT_DEPTH
    parameter OUT_DUAL_PIXEL   = 1,    // 1 = configure EvenOdd dual-pixel TTL output at
                                       //     video service, exactly like the EVB's
                                       //     iTE68051_Video_Output_Setting() dual branch
                                       //     (manual Chap7: HActive divides by 2 per link).
                                       //     0 = v18 single-pixel output path.
    parameter [16:0] TICK_MS_MAX   = 17'd99_999,    // 100 MHz default; 49_999 for 50 MHz
    parameter [20:0] ALIVE_TIMEOUT = 21'd1_199_999  // 12 ms at 100 MHz; 599_999 for 50 MHz
) (
    input  wire        clk_usb,
    input  wire        rstn,

    // i2c_master_od interface
    output reg  [2:0]  i2c_cmd,
    output reg         i2c_ack_mst,
    output reg  [7:0]  i2c_tx,
    output reg         i2c_wr,
    input  wire        i2c_busy,
    input  wire        i2c_done,
    input  wire [7:0]  i2c_rx,
    input  wire        i2c_ack_err,
    input  wire        i2c_stuck,

    // init table ROM
    output reg  [10:0] rom_raddr,
    input  wire [31:0] rom_rdata,

    // EDID phase script ROM + EDID byte ROM (edid_init)
    output reg  [10:0] scr_raddr,
    input  wire [31:0] scr_rdata,
    output wire [7:0]  edid_baddr,
    input  wire [7:0]  edid_bdata,

    // video telemetry (synchronized into this domain upstream)
    input  wire        vid_act_edge,
    input  wire        vid_htot_ok,
    input  wire        vid_stable,
    input  wire        vid_dim_mismatch,
    input  wire        vid_int_event,      // synchronized falling edge of IT68051 INT/SCDT

    // outputs
    output reg         sysrstn_n,
    output reg         hpd_assert,       // 1 = drive HPD pad LOW (source valid)
    output reg         ft601_rstn_n,
    output reg         stream_en,
    output reg  [2:0]  pixel_fmt,          // 0 raw422, 3 RGB10, 4 YUV44410; fixed top uses 5 packed422
    output reg  [11:0] crop_x0,            // measured-timing centre, updated at video service
    output reg  [11:0] crop_y0,
    output reg  [11:0] exp_de_w,           // expected HActive/4 sent to clk_vid
    output reg  [11:0] exp_v_act,          // expected VActive sent to clk_vid
    output wire        i2c_bus_rst,        // reset I2C master during M_RST_LO
    output reg  [15:0] status_bits,
    input  wire        cmd_soft_rst_req,
    output reg         cmd_soft_rst,
    // selftest observability: raw FSM position (usb domain, passive mirrors)
    output wire [3:0]  dbg_main_st,
    output wire [4:0]  dbg_step,
    // park forensics (heartbeat P5): why is the FSM in M_WAIT
    output wire [15:0] dbg_fsm_state,  // {crop_valid, detect_done, svc_poll,
                                       //  svc_from_online, det_changed,
                                       //  vid_dim_mismatch, p1_pwr5v, p1_clk_on,
                                       //  stable_ms[7:0]}
    output wire [7:0]  dbg_robust_state,
    // I2C failure forensics: which op/step NACKed, and the EDID phase index
    output wire [15:0] dbg_nack_info,   // {opcode[3:0], opaddr[11:0]} at last NACK
    output wire [15:0] dbg_cur_info,    // {opcode[3:0], opaddr[11:0]} now
    output wire [15:0] dbg_edid_state,  // {4'd0, edid_phase, scr_raddr[10:0]}
    output wire [4:0]  dbg_nack_step,   // M_RUN step at the last NACK
    output wire [15:0] dbg_reg16_17,    // {reg16h, reg17h} -> heartbeat P6
    output wire [10:0] dbg_reg18_e5     // {reg98h, reg7e5_q} -> heartbeat P4
);

    assign dbg_main_st = main_st;
    assign dbg_step    = step;
    assign i2c_bus_rst = (main_st == M_RST_LO);
    assign dbg_fsm_state = {det_crop_valid, detect_done, svc_poll,
                            svc_from_online, det_changed,
                            vid_dim_mismatch, p1_pwr5v, p1_clk_on, stable_ms};
    assign dbg_robust_state = {p1_pwr5v, p1_clk_on, soft_rst_tried,
                               vid_dim_mismatch, eq_gear};
    assign dbg_cur_info  = {opcode, opaddr};
    assign dbg_edid_state = {4'd0, edid_phase, scr_raddr};
    reg [15:0] dbg_nack_info_q;
    reg [4:0]  dbg_nack_step_q;
    assign dbg_nack_info = dbg_nack_info_q;
    assign dbg_nack_step = dbg_nack_step_q;
    assign dbg_reg16_17  = {reg16h, reg17h};
    assign dbg_reg18_e5  = {reg98h, reg7e5_q};

    localparam [7:0] DEV_W = 8'h90, DEV_R = 8'h91, REG_BANK = 8'h0F;
    localparam [7:0] DEV_EDID_W = 8'hA8, DEV_EDID_R = 8'hA9;  // EDID SRAM slave
    localparam [3:0] OP_WRITE = 4'h0, OP_WRITEF = 4'h1, OP_DELAY = 4'h2,
                     OP_POLL  = 4'h3, OP_END    = 4'h4,
                     OP_EDWR  = 4'h5, OP_EDRD   = 4'h6, OP_READ = 4'h7;
    localparam [7:0] STABLE_MS = STREAM_STABLE_MS[7:0];
    localparam [7:0] LOST_MS   = STREAM_LOST_MS[7:0];
    localparam [9:0] POLL_MS   = POLL_TIMEOUT_MS[9:0];
    localparam [10:0] SCR_END  = EDID_SCR_DEPTH - 1;   // script END word index

    // ------------------------------------------------------------ timers
    // 'tms' is owned exclusively by the main FSM block below (cleared at state
    // transitions, advanced once per millisecond there).  This tick generator
    // only counts tcnt and produces tick_ms -- driving tms from BOTH blocks is
    // a multi-driver net (Gowin EX1999/EX2000, real synthesis error).
    reg [16:0] tcnt;
    reg [9:0]  tms;
    wire       tick_ms = (tcnt == TICK_MS_MAX);
    always @(posedge clk_usb or negedge rstn) begin
        if (!rstn)        tcnt <= 17'd0;
        else if (tick_ms) tcnt <= 17'd0;
        else              tcnt <= tcnt + 17'd1;
    end

    // ---------------------------------------------- stream activity monitor
    reg [1:0]  act_d;
    wire       act_edge = act_d[1] ^ act_d[0];
    reg [20:0] alive_cnt;
    reg        alive;
    always @(posedge clk_usb or negedge rstn) begin
        if (!rstn) begin
            act_d <= 2'b00; alive_cnt <= 21'd0; alive <= 1'b0;
        end else begin
            act_d <= {act_d[0], vid_act_edge};
            if (act_edge) begin
                alive_cnt <= 21'd0; alive <= 1'b1;
            end else if (alive_cnt == ALIVE_TIMEOUT) begin
                // 12 ms timeout covers 24/25/30 Hz vblank with large margin
                alive_cnt <= 21'd0; alive <= 1'b0;
            end else alive_cnt <= alive_cnt + 21'd1;
        end
    end
    wire stream_ok = alive & vid_htot_ok & vid_stable;

    // -------------------------------------------------------- state encoding
    localparam [3:0]
        M_POR = 4'd0, M_RST_LO = 4'd1, M_RST_WAIT = 4'd2, M_FETCH = 4'd3,
        M_RUN = 4'd4, M_NEXT   = 4'd5, M_TBLDONE  = 4'd6, M_WAIT  = 4'd7,
        M_ONLINE = 4'd8, M_LOST = 4'd9, M_ERR = 4'd10, M_DECODE = 4'd11,
        M_SVC_START = 4'd12, M_EDID_HOLD = 4'd13, M_TBL_HOLD = 4'd14;

    // byte steps for WRITE/WRITEF/POLL ops
    localparam [4:0]
        T_START  = 5'd0,  T_AW     = 5'd1,  T_BREG  = 5'd2,  T_BVAL  = 5'd3,
        T_BSTOP  = 5'd4,  T_START2 = 5'd5,  T_AW2   = 5'd6,  T_RREG  = 5'd7,
        T_BRANCH = 5'd8,  T_START3 = 5'd9,  T_AR    = 5'd10, T_RX    = 5'd11,
        T_RSTOP  = 5'd12, T_START4 = 5'd13, T_AW3   = 5'd14, T_RREG2 = 5'd15,
        T_VAL    = 5'd16, T_VSTOP2 = 5'd17;

    reg [3:0]  main_st;
    reg [4:0]  step;
    reg [31:0] opword;
    reg [3:0]  opcode;
    reg [11:0] opaddr;
    reg [7:0]  opmask, opval;
    reg [7:0]  rd_val;
    reg [3:0]  ack_cnt, init_err_cnt;
    reg        i2c_fail, init_done;
    reg [7:0]  stable_ms, lost_ms;
    reg        soft_seen;
    reg        edid_phase;                  // executing edid_init script ROM
    reg [1:0]  edid_pass;                   // EDID_FIRST: 0=pre-table pass, 1=post-table pass
    reg        rb_jmp;                      // EDRD NACK -> jump to script END
    // Video service = the EVB STATEV_VidStable handler, triggered by the same
    // event (IT68051 INT/SCDT or the first stable stream).  Phases 0..7 read
    // AVI DB1..4, HActive and VActive.  Phases 8..19 configure the output
    // path exactly like iTE68051_Video_Output_Setting() + Set_TTL_Video_Path():
    // EvenOdd mode selection with the mandatory RegVidSRAMRst (0x64[1]) pulses,
    // downscale reset, dual-pixel mode (1C0[0]), RegLVLinkNum (1BD[5:4]),
    // full-bus DDR (1C1[1]) and RegEnDEOnly (1B0[0], dual=1 / single=0).
    // Phases 20..24 apply CSC/output format like iTE6805_Enable_Video_Output(),
    // 25/26 pulse RegVdoRst (0x22[0], 2 ms), 27 releases tri-state AFTER the
    // pixel mode is set (EVB: "tristate must put after setting single/dual
    // pixel mode, or can't judge it"), 28..30 clear INT; phase 30 completes.
    reg [6:0]  service_phase;
    reg        svc_wait;                     // holds millisecond gap (RegVdoRst / SAREQ)
    reg [9:0]  svc_wait_ms;
    reg [1:0]  poll_kind;                    // 0=none, 1=0x98[3], 2=0x17[6] HDMI2, 3=0x16[3] CLK
    wire       svc_poll = (poll_kind != 2'd0);
    reg [3:0]  eq_cooldown;
    reg [3:0]  eq_gear;
    reg        eq_was_hdmi2;
    reg [7:0]  eq_rs_b, eq_rs_g, eq_rs_r, eq_dfe;
    reg [7:0]  reg16h, reg17h, reg98h;
    reg [2:0]  reg7e5_q;
    reg [3:0]  no_h2_polls;
    reg [11:0] det_height;
    reg [12:0] wait_ms;
    reg        p1_pwr5v, p1_clk_on, p1_clk_valid;
    reg        soft_rst_tried, no_clk_rst_done;
    reg [2:0]  det_fmt;
    reg [7:0]  det_out;
    reg [1:0]  det_csc;
    reg [1:0]  det_input_fmt;
    reg [1:0]  det_colorimetry;
    reg [2:0]  det_ext_colorimetry;
    reg [1:0]  det_rgb_range;
    reg [7:0]  det_hlo, det_vlo;
    reg [14:0] det_width;
    (* syn_preserve = 1 *) reg [4:0] csc_index;
    (* syn_preserve = 1 *) reg [1:0] csc_sel;
    (* keep = 1 *) wire [7:0] csc_data;
    reg        det_crop_valid;
    reg        det_changed, svc_from_online, detect_done;

    csc_matrix_rom u_csc_rom (.matrix_sel(csc_sel), .byte_index(csc_index),
                              .byte_data(csc_data));

    function [2:0] fmt_from_input;
        input [1:0] c;
        begin
            if (!AUTO_FORMAT)
                fmt_from_input = 3'd0; // logical fixed-422; top maps this to packed fmt 5
            else begin
                case (c)
                    2'b00: fmt_from_input = 3'd3; // RGB10
                    2'b01: fmt_from_input = 3'd4; // YUV44410
                    default: fmt_from_input = 3'd0; // YUV422/YUV420 -> raw422 slots
                endcase
            end
        end
    endfunction
    function [7:0] out_from_input;
        input [1:0] c;
        begin
            if (!AUTO_FORMAT)
                out_from_input = 8'h05; // fixed 10-bit YUV422 for every input
            else begin
                case (c)
                    2'b00: out_from_input = 8'h01; // RGB, 10-bit
                    2'b01: out_from_input = 8'h09; // YUV444, 10-bit
                    default: out_from_input = 8'h05; // YUV422, 10-bit
                endcase
            end
        end
    endfunction

    wire [7:0] op_bank = opaddr[11:8];
    wire [7:0] op_reg  = opaddr[7:0];
    wire       plain_w = (opcode == OP_WRITEF) || (opmask == 8'hFF);
    wire [7:0] wr_val  = (service_phase == 7'd24) ? csc_data :
                         (service_phase == 7'd71) ? eq_rs_b  :
                         (service_phase == 7'd72) ? eq_rs_g  :
                         (service_phase == 7'd73) ? eq_rs_r  :
                         (service_phase == 7'd74) ? eq_dfe   :
                         (plain_w ? opval : ((rd_val & ~opmask) | opval));
    wire       poll_hit = ((rd_val & opmask) == opval);
    wire       edid_op  = (opcode == OP_EDWR) || (opcode == OP_EDRD);
    wire [31:0] opw     = edid_phase ? scr_rdata : rom_rdata;
    wire [14:0] meas_height = {1'b0, i2c_rx[5:0], det_vlo};
    // bank0 0x9D/0x9E always report the full-frame input HActive even when
    // OUT_DUAL_PIXEL=1 (EvenOdd dual-pixel output).  Compute crop_x0 directly in
    // full-frame pixel units so (crop_x0, crop_y0) = ((HActive-640)/2, (VActive-640)/2)
    // centers the 640x640 window for any resolution (1080p, 2K, 4K, etc.).
    wire [14:0] meas_width_eff = det_width;
    wire [14:0] crop_x_calc = (meas_width_eff - 15'd640) >> 1;
    wire [14:0] crop_y_calc = (meas_height - 15'd640) >> 1;

    // EDID byte ROM address = byte index carried in opaddr[7:0]
    assign edid_baddr = opaddr[7:0];

    // combinational I2C command for the current step
    reg       iss_wr;
    reg [2:0] iss_cmd;
    reg [7:0] iss_tx;
    always @(*) begin
        iss_wr  = 1'b0;
        iss_cmd = 3'h0;
        iss_tx  = 8'h0;
        // DELAY must not issue any bus traffic (its ms timer drives M_NEXT)
        if (main_st == M_RUN && opcode != OP_DELAY) begin
            case (step)
                T_START:  begin iss_cmd = 3'h1;                               iss_wr = 1'b1; end
                T_AW:     begin iss_cmd = 3'h2; iss_tx = edid_op ? DEV_EDID_W : DEV_W;    iss_wr = 1'b1; end
                T_BREG:   begin iss_cmd = 3'h2; iss_tx = edid_op ? opaddr[7:0] : REG_BANK; iss_wr = 1'b1; end
                T_BVAL:   begin iss_cmd = 3'h2; iss_tx = (opcode == OP_EDWR) ? edid_bdata : op_bank; iss_wr = 1'b1; end
                T_BSTOP:  begin iss_cmd = 3'h4;                               iss_wr = 1'b1; end
                T_START2: begin iss_cmd = 3'h1;                               iss_wr = 1'b1; end
                T_AW2:    begin iss_cmd = 3'h2; iss_tx = (opcode == OP_EDRD) ? DEV_EDID_R : DEV_W; iss_wr = 1'b1; end
                T_RREG:   begin iss_cmd = 3'h2; iss_tx = op_reg;              iss_wr = 1'b1; end
                T_BRANCH: begin iss_cmd = 3'h4;                               iss_wr = 1'b1; end
                T_START3: begin iss_cmd = 3'h1;                               iss_wr = 1'b1; end
                T_AR:     begin iss_cmd = 3'h2; iss_tx = DEV_R;               iss_wr = 1'b1; end
                T_RX:     begin iss_cmd = 3'h3;                               iss_wr = 1'b1; end
                T_RSTOP:  begin iss_cmd = 3'h4;                               iss_wr = 1'b1; end
                T_START4: begin iss_cmd = 3'h1;                               iss_wr = 1'b1; end
                T_AW3:    begin iss_cmd = 3'h2; iss_tx = DEV_W;               iss_wr = 1'b1; end
                T_RREG2:  begin iss_cmd = 3'h2; iss_tx = op_reg;              iss_wr = 1'b1; end
                T_VAL:    begin iss_cmd = 3'h2; iss_tx = wr_val;              iss_wr = 1'b1; end
                T_VSTOP2: begin iss_cmd = 3'h4;                               iss_wr = 1'b1; end
                default:  begin iss_wr = 1'b0; end
            endcase
        end
    end

    always @(posedge clk_usb or negedge rstn) begin
        if (!rstn) begin
            main_st <= M_POR; step <= T_START;
            opword <= 32'h0; opcode <= 4'h0; opaddr <= 12'h0;
            opmask <= 8'h0; opval <= 8'h0; rd_val <= 8'h0;
            ack_cnt <= 4'd0; init_err_cnt <= 4'd0; i2c_fail <= 1'b0;
            init_done <= 1'b0;
            stable_ms <= 8'd0; lost_ms <= 8'd0; soft_seen <= 1'b0;
            i2c_cmd <= 3'h0; i2c_ack_mst <= 1'b0; i2c_tx <= 8'h0; i2c_wr <= 1'b0;
            rom_raddr <= 11'd0;
            scr_raddr <= 11'd0; edid_phase <= 1'b0; rb_jmp <= 1'b0;
            sysrstn_n <= 1'b0; hpd_assert <= 1'b0; ft601_rstn_n <= 1'b0;
            stream_en <= 1'b0; status_bits <= 16'h0; cmd_soft_rst <= 1'b0;
            pixel_fmt <= 3'd0;
            crop_x0 <= 12'd960; crop_y0 <= 12'd400;
            exp_de_w <= 12'd0; exp_v_act <= 12'd0;
            service_phase <= 7'd0; svc_wait <= 1'b0; svc_wait_ms <= 10'd2;
            poll_kind <= 2'd0;
            eq_cooldown <= 4'd0; eq_gear <= 4'd0; eq_was_hdmi2 <= 1'b0;
            eq_rs_b <= 8'h9F; eq_rs_g <= 8'h9F; eq_rs_r <= 8'h9F; eq_dfe <= 8'h00;
            reg16h <= 8'h00; reg17h <= 8'h00; reg98h <= 8'h00; reg7e5_q <= 3'd0; no_h2_polls <= 4'd0;
            det_height <= 12'd0;
            wait_ms <= 13'd0;
            p1_pwr5v <= 1'b1; p1_clk_on <= 1'b1; p1_clk_valid <= 1'b0;
            soft_rst_tried <= 1'b0; no_clk_rst_done <= 1'b0;
            det_fmt <= 3'd0; det_out <= 8'h05; det_csc <= 2'd0;
            det_input_fmt <= 2'd0; det_colorimetry <= 2'd0;
            det_ext_colorimetry <= 3'd0; det_rgb_range <= 2'd0;
            det_hlo <= 8'd0; det_vlo <= 8'd0; det_width <= 15'd0;
            csc_index <= 5'd0; csc_sel <= 2'd2;
            det_crop_valid <= 1'b0;
            det_changed <= 1'b0; svc_from_online <= 1'b0; detect_done <= 1'b0;
            tms <= 10'd0;
            dbg_nack_info_q <= 16'd0; dbg_nack_step_q <= 5'd0;
        end else begin
            i2c_wr       <= 1'b0;
            cmd_soft_rst <= 1'b0;

            // issue command when the engine is idle (1-cycle turnaround).
            // During the RegVdoRst pulse gap the next op is already loaded but
            // must not go out on the bus until the millisecond wait expires.
            if (iss_wr && !i2c_busy && !i2c_wr && !svc_wait) begin
                i2c_cmd     <= iss_cmd;
                i2c_ack_mst <= 1'b0;
                i2c_tx      <= iss_tx;
                i2c_wr      <= 1'b1;
            end

            // advance the FSM millisecond timer (this block owns tms; state
            // code below may clear it in the same cycle -- last assignment
            // wins in this always block, so transition clears keep priority)
            if (tick_ms) begin
                tms <= tms + 10'd1;
                if (p1_pwr5v && (main_st == M_WAIT || (main_st == M_RUN && init_done))) begin
                    if (wait_ms != 13'h1FFF)
                        wait_ms <= wait_ms + 13'd1;
                end else begin
                    wait_ms <= 13'd0;
                end
            end

            case (main_st)
                M_POR: begin
                    sysrstn_n    <= 1'b0;
                    hpd_assert   <= 1'b0;
                    ft601_rstn_n <= 1'b1;
                    stream_en    <= 1'b0;
                    init_done    <= 1'b0;
                    wait_ms      <= 13'd0;
                    if (tms == 10'd20) begin tms <= 10'd0; main_st <= M_RST_LO; end
                end

                M_RST_LO: begin
                    sysrstn_n  <= 1'b0;
                    hpd_assert <= 1'b0;
                    stream_en  <= 1'b0;
                    init_done  <= 1'b0;
                    pixel_fmt <= 3'd7; // sentinel: force first 0x6B/0x6C configuration
                    exp_de_w  <= 12'd0;
                    exp_v_act <= 12'd0;
                    detect_done <= 1'b0;
                    det_crop_valid <= 1'b0;
                    service_phase <= 7'd0; svc_wait <= 1'b0; svc_wait_ms <= 10'd2;
                    poll_kind <= 2'd0;
                    eq_cooldown <= 4'd0; eq_gear <= 4'd0; eq_was_hdmi2 <= 1'b0;
                    eq_rs_b <= 8'h9F; eq_rs_g <= 8'h9F; eq_rs_r <= 8'h9F; eq_dfe <= 8'h00;
                    reg16h <= 8'h00; reg17h <= 8'h00; reg98h <= 8'h00; reg7e5_q <= 3'd0; no_h2_polls <= 4'd0;
                    det_height <= 12'd0;
                    wait_ms <= 13'd0;
                    soft_rst_tried <= 1'b0;
                    p1_pwr5v <= 1'b1; p1_clk_on <= 1'b1; p1_clk_valid <= 1'b0;
                    if (tms == 10'd10) begin tms <= 10'd0; main_st <= M_RST_WAIT; end
                end

                M_RST_WAIT: begin
                    sysrstn_n <= 1'b1;
                    if (tms == 10'd100) begin
                        tms        <= 10'd0;
                        rom_raddr  <= 11'd0;
                        scr_raddr  <= 11'd0;
                        // bring-up probe: skip the register table and run only
                        // the EDID script, to isolate table effects on DDC/EDID
                        edid_phase <= SKIP_INIT_TABLE | EDID_FIRST;
                        edid_pass  <= 2'd0;
                        rb_jmp     <= 1'b0;
                        ack_cnt    <= 4'd0;
                        i2c_fail   <= 1'b0;
                        main_st    <= M_FETCH;
                    end
                end

                // wait one cycle for the ROM registered read (raddr set in
                // M_NEXT / M_RST_WAIT), then latch the op
                M_FETCH: begin
                    main_st <= M_DECODE;
                end
                M_DECODE: begin
                    opword <= opw;
                    opcode <= opw[31:28];
                    opaddr <= opw[27:16];
                    opmask <= opw[15:8];
                    opval  <= opw[7:0];
                    tms    <= 10'd0;                // fresh timer per op
                    rd_val <= 8'h0;
                    if (opw[31:28] == OP_END) begin
                        if (edid_phase) begin
                            edid_phase <= 1'b0;     // EDID script finished
                            if (EDID_FIRST && (edid_pass == 2'd0)) begin
                                // source can now read the EDID while the chip is
                                // still in its power-on configuration (the only
                                // state in which DDC serving is proven to work)
                                edid_pass  <= 2'd1;
                                init_done  <= 1'b1;
                                hpd_assert <= 1'b1;
                                tms        <= 10'd0;
                                main_st    <= M_EDID_HOLD;
                            end else begin
                                main_st <= M_TBLDONE;
                            end
                        end else if (EDID_FIRST && (edid_pass == 2'd1)) begin
                            // register table done: re-apply the EDID registers so a
                            // later EDID re-read (cable replug) still works
                            edid_pass  <= 2'd2;
                            edid_phase <= 1'b1;
                            scr_raddr  <= 11'd0;
                            main_st    <= M_FETCH;
                        end else if (EN_EDID) begin
                            if (TABLE_SETTLE_MS != 0) begin
                                tms     <= 10'd0;
                                main_st <= M_TBL_HOLD;   // let the chip settle
                            end else begin
                                edid_phase <= 1'b1;     // switch to EDID script
                                scr_raddr  <= 11'd0;
                                main_st    <= M_FETCH;  // wait for script word 0
                            end
                        end else begin
                            main_st <= M_TBLDONE;   // v1: no EDID phase
                        end
                    end else begin
                        step    <= T_START;
                        main_st <= M_RUN;
                    end
                end

                M_RUN: begin
                    // Millisecond gap with no bus traffic (RegVdoRst 2ms / SAREQ 15ms / 450ms)
                    if (svc_wait && tms >= svc_wait_ms) begin
                        svc_wait <= 1'b0;
                    end
                    if (i2c_done) begin
                        // an address NACK on 0xA9 during EDRD is soft (EDID
                        // RAM readability is not guaranteed by EVB source)
                        if (i2c_ack_err &&
                            !((opcode == OP_EDRD) && (step == T_AW2))) begin
                            ack_cnt <= ack_cnt + 4'd1;
                            dbg_nack_info_q <= {opcode, opaddr};
                            dbg_nack_step_q <= step;
                        end
                        case (opcode)
                            OP_WRITE, OP_WRITEF: begin
                                case (step)
                                    T_RREG:   step <= plain_w ? T_VAL    : T_BRANCH;
                                    T_VAL:    step <= T_VSTOP2;
                                    T_VSTOP2: begin
                                        if (service_phase == 7'd0) begin
                                            main_st <= M_NEXT;
                                        end else begin
                                            case (service_phase)
                                                // -- output path, exactly the EVB
                                                //    iTE68051_Video_Output_Setting()
                                                //    + Set_TTL_Video_Path() order --
                                                7'd8: begin          // first service write done
                                                    pixel_fmt <= det_fmt;
                                                    stream_en <= 1'b0; // block packets while reconfiguring
                                                    service_phase <= 7'd9;
                                                    opcode <= OP_WRITE;          // 0x64[2]=0: Odd/Even
                                                    opaddr <= 12'h064;
                                                    opmask <= 8'h04; opval <= 8'h00;
                                                    step <= T_START;
                                                end
                                                7'd9: begin          // re-map SRAM reset hi (mandatory!)
                                                    service_phase <= 7'd10;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h064;
                                                    opmask <= 8'h02; opval <= 8'h02;
                                                    step <= T_START;
                                                end
                                                7'd10: begin         // pulse lo
                                                    service_phase <= 7'd11;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h064;
                                                    opmask <= 8'h02; opval <= 8'h00;
                                                    step <= T_START;
                                                end
                                                7'd11: begin         // bank5 0x20[6]: downscale reset
                                                    service_phase <= 7'd12;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h520;
                                                    opmask <= 8'h40; opval <= 8'h40;
                                                    step <= T_START;
                                                end
                                                7'd12: begin         // 1C0[2:1]=10: TTL clock on, LVDS out off
                                                    service_phase <= 7'd13;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h1C0;
                                                    opmask <= 8'h06; opval <= 8'h02;
                                                    step <= T_START;
                                                end
                                                7'd13: begin         // 1C0[0]: pixel mode
                                                    service_phase <= 7'd14;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h1C0;
                                                    opmask <= 8'h01;
                                                    opval <= OUT_DUAL_PIXEL ? 8'h01 : 8'h00;
                                                    step <= T_START;
                                                end
                                                7'd14: begin         // 1BD[5:4] RegLVLinkNum: 2 links / 1 link
                                                    service_phase <= 7'd15;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h1BD;
                                                    // bit0 = RegLVEnAutoRst, power-on 1: the chip then
                                                    // auto-resets the LVDSMAP block on video events and
                                                    // wipes the dual-pixel config we just wrote (bench
                                                    // proven 2026-11-20: config evaporated until bit0
                                                    // cleared, then held 15/15 polls).  We re-apply the
                                                    // whole chain on every vidstable event ourselves, so
                                                    // the auto path is only harmful here.
                                                    opmask <= 8'h31;
                                                    opval <= OUT_DUAL_PIXEL ? 8'h10 : 8'h00;
                                                    step <= T_START;
                                                end
                                                // NOTE: this opaddr MUST be 12'h1BD (bank1).
                                                // 12'h0BD is bank0 0xBD -- an entirely
                                                // different register; writing it left
                                                // RegLVLinkNum at power-on 0x05
                                                // (auto-reset on, 1 link), and the chip
                                                // then wrecked the dual-pixel config
                                                // from under us (bench 2026-11-20).
                                                7'd15: begin         // 1C1: full-bus DDR, separate syncs
                                                    service_phase <= 7'd16;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h1C1;
                                                    opmask <= 8'h26; opval <= 8'h02;
                                                    step <= T_START;
                                                end
                                                7'd16: begin         // final EvenOdd (EVB writes mode again)
                                                    service_phase <= 7'd17;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h064;
                                                    opmask <= 8'h04; opval <= 8'h00;
                                                    step <= T_START;
                                                end
                                                7'd17: begin         // second SRAM reset pulse hi
                                                    service_phase <= 7'd18;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h064;
                                                    opmask <= 8'h02; opval <= 8'h02;
                                                    step <= T_START;
                                                end
                                                7'd18: begin         // pulse lo
                                                    service_phase <= 7'd19;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h064;
                                                    opmask <= 8'h02; opval <= 8'h00;
                                                    step <= T_START;
                                                end
                                                7'd19: begin         // 1B0[0] RegEnDEOnly: 1=dual / 0=single
                                                    service_phase <= 7'd20;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h1B0;
                                                    opmask <= 8'h01;
                                                    opval <= OUT_DUAL_PIXEL ? 8'h01 : 8'h00;
                                                    step <= T_START;
                                                end
                                                // -- CSC / output format, EVB
                                                //    iTE6805_Enable_Video_Output() order --
                                                7'd20: begin         // 0x6E[7]=0: manual CSC enable
                                                    service_phase <= 7'd21;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h06E;
                                                    opmask <= 8'h80; opval <= 8'h00;
                                                    step <= T_START;
                                                end
                                                7'd21: begin         // 0x6B[3:0]: output format + legacy bits
                                                    service_phase <= 7'd22;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h06B;
                                                    opmask <= 8'h0F; opval <= det_out;
                                                    step <= T_START;
                                                end
                                                7'd22: begin         // bank1 0x86=0 (EVB writes it here)
                                                    service_phase <= 7'd23;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h186;
                                                    opmask <= 8'hFF; opval <= 8'h00;
                                                    step <= T_START;
                                                end
                                                7'd23: begin         // 0x6C written: CSC table or skip
                                                    if (det_csc == 2'd2) begin
                                                        service_phase <= 7'd24;
                                                        csc_index <= 5'd0;
                                                        opcode <= OP_WRITEF;     // first matrix byte
                                                        opaddr <= 12'h170;
                                                        opmask <= 8'hFF; opval <= 8'h00;
                                                        // wr_val returns csc_data live at T_VAL,
                                                        // which by then follows csc_index (the old
                                                        // code latched it one cycle early and
                                                        // duplicated byte 0 over 0x171)
                                                    end else begin
                                                        service_phase <= 7'd25;
                                                        opcode <= OP_WRITE;      // 0x22[0] pulse hi
                                                        opaddr <= 12'h022;
                                                        opmask <= 8'h01; opval <= 8'h01;
                                                    end
                                                    step <= T_START;
                                                end
                                                7'd24: begin         // CSC matrix byte done -> bank1 0x70..0x85
                                                    if (csc_index == 5'd21) begin
                                                        service_phase <= 7'd25;
                                                        opcode <= OP_WRITE;      // 0x22[0] pulse hi
                                                        opaddr <= 12'h022;
                                                        opmask <= 8'h01; opval <= 8'h01;
                                                    end else begin
                                                        csc_index <= csc_index + 5'd1;
                                                        opaddr <= opaddr + 12'd1;
                                                        opcode <= OP_WRITEF;
                                                        opmask <= 8'hFF; opval <= 8'h00;
                                                    end
                                                    step <= T_START;
                                                end
                                                7'd25: begin         // RegVdoRst hi written: hold 2 ms
                                                    svc_wait <= 1'b1;
                                                    svc_wait_ms <= 10'd2;
                                                    tms <= 10'd0;
                                                    service_phase <= 7'd26;
                                                    opcode <= OP_WRITE;              // pulse lo
                                                    opaddr <= 12'h022;
                                                    opmask <= 8'h01; opval <= 8'h00;
                                                    step <= T_START;
                                                end
                                                7'd26: begin         // pulse lo done
                                                    // v26: the 0x22 RegVdoRst pulse makes this chip tear
                                                    // down the output-enable bits (1C0[2:1], 6B[6],
                                                    // 6C[1:0]) -- bench-proven 2026-11-20: identical
                                                    // values written AFTER the pulse (CH341 inject)
                                                    // hold indefinitely.  Rewrite the whole output
                                                    // path after the pulse, EVB Set_LVDS_Video_Path
                                                    // order, then release tri-state last.
                                                    service_phase <= 7'd31;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h1C0;
                                                    opmask <= 8'hC7;   // IO mode bits7:6 included
                                                    opval <= OUT_DUAL_PIXEL ? 8'h43 : 8'h42;
                                                    step <= T_START;
                                                end
                                                7'd31: begin         // post-reset rewrite: 1C0 done
                                                    service_phase <= 7'd32;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h1BD;
                                                    opmask <= 8'h31;
                                                    opval <= OUT_DUAL_PIXEL ? 8'h10 : 8'h00;
                                                    step <= T_START;
                                                end
                                                7'd32: begin         // 6B force format
                                                    service_phase <= 7'd33;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h06B;
                                                    opmask <= 8'h4F;
                                                    opval <= 8'h45;   // YUV422 + force bit (v18-proven)
                                                    step <= T_START;
                                                end
                                                7'd33: begin         // 6C CSC select
                                                    service_phase <= 7'd34;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h06C;
                                                    opmask <= 8'h03;
                                                    opval <= 8'h02;
                                                    step <= T_START;
                                                end
                                                7'd34: begin         // bank5 0xD0 mapper engine (EVB) -> rewrite 0x64 Even-Odd
                                                    service_phase <= 7'd84;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h5D0;
                                                    opmask <= 8'hFF;
                                                    opval <= 8'hF3;
                                                    step <= T_START;
                                                end
                                                7'd84: begin         // post-0x22: 0x64[2]=0 Even-Odd mode
                                                    service_phase <= 7'd85;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h064;
                                                    opmask <= 8'h04;
                                                    opval <= 8'h00;
                                                    step <= T_START;
                                                end
                                                7'd85: begin         // post-0x22: 0x64[1]=1 RegVidSRAMRst hi
                                                    service_phase <= 7'd86;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h064;
                                                    opmask <= 8'h02;
                                                    opval <= 8'h02;
                                                    step <= T_START;
                                                end
                                                7'd86: begin         // post-0x22: 0x64[1]=0 RegVidSRAMRst lo
                                                    service_phase <= 7'd87;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h064;
                                                    opmask <= 8'h02;
                                                    opval <= 8'h00;
                                                    step <= T_START;
                                                end
                                                7'd87: begin         // post-0x22: 1C1 FullBusDDR
                                                    service_phase <= 7'd88;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h1C1;
                                                    opmask <= 8'h26;
                                                    opval <= 8'h02;
                                                    step <= T_START;
                                                end
                                                7'd88: begin         // post-0x22: 1B0[0] RegEnDEOnly
                                                    service_phase <= 7'd38;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h1B0;
                                                    opmask <= 8'h01;
                                                    opval <= OUT_DUAL_PIXEL ? 8'h01 : 8'h00;
                                                    step <= T_START;
                                                end
                                                7'd38: begin         // 1B0 done -> DCLK phase 1C4
                                                    service_phase <= 7'd36;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h1C4;
                                                    opmask <= 8'hFF;
                                                    opval <= 8'h40;   // v33: 1080p60 & 2K120 proven DCLK phase
                                                    step <= T_START;
                                                end
                                                7'd36: begin         // 1C4 done -> drive strength / slew 1C9
                                                    service_phase <= 7'd89;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h1C9;
                                                    opmask <= 8'hFF;
                                                    opval <= 8'h22;   // v32: 7.5 mA fast slew
                                                    step <= T_START;
                                                end
                                                7'd89: begin         // 1C9 done -> clear AVMute / VDGatting
                                                    service_phase <= 7'd37;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h04F;
                                                    opmask <= 8'hA0;
                                                    opval <= 8'h80;   // RegDisVAutoMute=1, RegVDGatting=0
                                                    step <= T_START;
                                                end
                                                7'd37: begin         // 0x4F done -> release tri-state LAST
                                                    service_phase <= 7'd35;
                                                    if (OUT_DUAL_PIXEL) begin
                                                        opcode <= OP_WRITE;          // dual 10-bit tri-state off
                                                        opaddr <= 12'h1C6;
                                                        opmask <= 8'hFF; opval <= 8'h00;
                                                    end else begin
                                                        opcode <= OP_WRITE;          // single 10-bit release
                                                        opaddr <= 12'h1C5;
                                                        opmask <= 8'hFF; opval <= 8'h38;
                                                    end
                                                    step <= T_START;
                                                end
                                                7'd35: begin         // tri-state released -> INT clears
                                                    service_phase <= 7'd27;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h010;
                                                    opmask <= 8'h02; opval <= 8'h02;
                                                    step <= T_START;
                                                end
                                                7'd27: begin         // INT clears, EVB Reset_Video_Logic
                                                    service_phase <= 7'd28;
                                                    opcode <= OP_WRITE;
                                                    opaddr <= 12'h012;
                                                    opmask <= 8'h80; opval <= 8'h80;
                                                    step <= T_START;
                                                end
                                                7'd28: begin
                                                    service_phase <= 7'd0;
                                                    exp_de_w <= det_width[13:2];
                                                    exp_v_act <= det_height;
                                                    detect_done <= 1'b1;
                                                    stable_ms <= 8'd0;
                                                    lost_ms <= 8'd0;
                                                    tms <= 10'd0;
                                                    if (svc_from_online && !det_changed && det_crop_valid) begin
                                                        stream_en <= 1'b1;
                                                        main_st <= M_ONLINE;
                                                    end else begin
                                                        main_st <= M_WAIT;
                                                    end
                                                end
                                                // ---- Autonomous HDMI 2.0 SAREQ + DFE (EVB iTE6805_Trigger_SAREQ) ----
                                                7'd40: begin service_phase <= 7'd41; opcode <= OP_WRITEF; opaddr <= 12'h721; opmask <= 8'hFF; opval <= 8'h03; step <= T_START; end
                                                7'd41: begin service_phase <= 7'd42; opcode <= OP_WRITEF; opaddr <= 12'h722; opmask <= 8'hFF; opval <= 8'h00; step <= T_START; end
                                                7'd42: begin service_phase <= 7'd43; opcode <= OP_WRITEF; opaddr <= 12'h00C; opmask <= 8'hFF; opval <= 8'hFF; step <= T_START; end
                                                7'd43: begin service_phase <= 7'd44; opcode <= OP_WRITEF; opaddr <= 12'h02B; opmask <= 8'hFF; opval <= 8'hB0; step <= T_START; end
                                                7'd44: begin
                                                    svc_wait <= 1'b1; svc_wait_ms <= 10'd15; tms <= 10'd0;
                                                    service_phase <= 7'd45; opcode <= OP_WRITEF; opaddr <= 12'h02B; opmask <= 8'hFF; opval <= 8'hA0; step <= T_START;
                                                end
                                                7'd45: begin service_phase <= 7'd46; opcode <= OP_WRITEF; opaddr <= 12'h43B; opmask <= 8'hFF; opval <= 8'h23; step <= T_START; end
                                                7'd46: begin service_phase <= 7'd47; opcode <= OP_WRITEF; opaddr <= 12'h726; opmask <= 8'hFF; opval <= 8'h00; step <= T_START; end
                                                7'd47: begin service_phase <= 7'd48; opcode <= OP_WRITEF; opaddr <= 12'h727; opmask <= 8'hFF; opval <= 8'h1F; step <= T_START; end
                                                7'd48: begin service_phase <= 7'd49; opcode <= OP_WRITEF; opaddr <= 12'h728; opmask <= 8'hFF; opval <= 8'h1F; step <= T_START; end
                                                7'd49: begin service_phase <= 7'd50; opcode <= OP_WRITEF; opaddr <= 12'h729; opmask <= 8'hFF; opval <= 8'h1F; step <= T_START; end
                                                7'd50: begin service_phase <= 7'd51; opcode <= OP_WRITE;  opaddr <= 12'h72C; opmask <= 8'hC0; opval <= 8'hC0; step <= T_START; end
                                                7'd51: begin service_phase <= 7'd52; opcode <= OP_WRITE;  opaddr <= 12'h72D; opmask <= 8'hF7; opval <= 8'h20; step <= T_START; end
                                                7'd52: begin service_phase <= 7'd53; opcode <= OP_WRITEF; opaddr <= 12'h730; opmask <= 8'hFF; opval <= 8'h8C; step <= T_START; end
                                                7'd53: begin service_phase <= 7'd54; opcode <= OP_WRITEF; opaddr <= 12'h731; opmask <= 8'hFF; opval <= 8'hB0; step <= T_START; end
                                                7'd54: begin service_phase <= 7'd55; opcode <= OP_WRITEF; opaddr <= 12'h732; opmask <= 8'hFF; opval <= 8'h43; step <= T_START; end
                                                7'd55: begin service_phase <= 7'd56; opcode <= OP_WRITEF; opaddr <= 12'h733; opmask <= 8'hFF; opval <= 8'h47; step <= T_START; end
                                                7'd56: begin service_phase <= 7'd57; opcode <= OP_WRITEF; opaddr <= 12'h734; opmask <= 8'hFF; opval <= 8'h4B; step <= T_START; end
                                                7'd57: begin service_phase <= 7'd58; opcode <= OP_WRITEF; opaddr <= 12'h735; opmask <= 8'hFF; opval <= 8'h53; step <= T_START; end
                                                7'd58: begin service_phase <= 7'd59; opcode <= OP_WRITE;  opaddr <= 12'h736; opmask <= 8'hC0; opval <= 8'h00; step <= T_START; end
                                                7'd59: begin service_phase <= 7'd60; opcode <= OP_WRITEF; opaddr <= 12'h737; opmask <= 8'hFF; opval <= 8'h0B; step <= T_START; end
                                                7'd60: begin service_phase <= 7'd61; opcode <= OP_WRITEF; opaddr <= 12'h738; opmask <= 8'hFF; opval <= 8'hF2; step <= T_START; end
                                                7'd61: begin service_phase <= 7'd62; opcode <= OP_WRITEF; opaddr <= 12'h739; opmask <= 8'hFF; opval <= 8'h0D; step <= T_START; end
                                                7'd62: begin service_phase <= 7'd63; opcode <= OP_WRITE;  opaddr <= 12'h74A; opmask <= 8'h80; opval <= 8'h00; step <= T_START; end
                                                7'd63: begin service_phase <= 7'd64; opcode <= OP_WRITE;  opaddr <= 12'h74B; opmask <= 8'h80; opval <= 8'h00; step <= T_START; end
                                                7'd64: begin service_phase <= 7'd65; opcode <= OP_WRITE;  opaddr <= 12'h754; opmask <= 8'h80; opval <= 8'h80; step <= T_START; end
                                                7'd65: begin service_phase <= 7'd66; opcode <= OP_WRITEF; opaddr <= 12'h755; opmask <= 8'hFF; opval <= 8'h40; step <= T_START; end
                                                7'd66: begin service_phase <= 7'd67; opcode <= OP_WRITE;  opaddr <= 12'h722; opmask <= 8'h04; opval <= 8'h04; step <= T_START; end
                                                7'd67: begin
                                                    svc_wait <= 1'b1; svc_wait_ms <= 10'd450; tms <= 10'd0;
                                                    service_phase <= 7'd75; opcode <= OP_WRITE; opaddr <= 12'h722; opmask <= 8'h04; opval <= 8'h00; step <= T_START;
                                                end
                                                7'd75: begin service_phase <= 7'd76; opcode <= OP_WRITEF; opaddr <= 12'h00C; opmask <= 8'hFF; opval <= 8'hFF; step <= T_START; end
                                                7'd76: begin service_phase <= 7'd68; opcode <= OP_READ;   opaddr <= 12'h7D5; opmask <= 8'h00; opval <= 8'h00; step <= T_START; end
                                                // ---- 9-gear cyclic HDMI 2.0 manual CTLE + DFE write sequence ----
                                                7'd70: begin service_phase <= 7'd71; opcode <= OP_WRITEF; opaddr <= 12'h727; opmask <= 8'hFF; opval <= 8'h00; step <= T_START; end
                                                7'd71: begin service_phase <= 7'd72; opcode <= OP_WRITEF; opaddr <= 12'h728; opmask <= 8'hFF; opval <= 8'h00; step <= T_START; end
                                                7'd72: begin service_phase <= 7'd73; opcode <= OP_WRITEF; opaddr <= 12'h729; opmask <= 8'hFF; opval <= 8'h00; step <= T_START; end
                                                7'd73: begin service_phase <= 7'd74; opcode <= OP_WRITEF; opaddr <= 12'h722; opmask <= 8'hFF; opval <= 8'h00; step <= T_START; end
                                                7'd74: begin
                                                    eq_was_hdmi2  <= 1'b1;
                                                    eq_cooldown   <= 4'd1;
                                                    if (eq_gear == 4'd15) begin
                                                        eq_gear <= 4'd0;
                                                        reg7e5_q <= (reg7e5_q == 3'd0) ? 3'd7 : 3'd0;
                                                        service_phase <= 7'd78;
                                                        opcode <= OP_WRITE;
                                                        opaddr <= 12'h7E5;
                                                        opmask <= 8'h1C;
                                                        opval  <= (reg7e5_q == 3'd0) ? 8'h1C : 8'h00;
                                                        step   <= T_START;
                                                    end else begin
                                                        eq_gear <= eq_gear + 4'd1;
                                                        service_phase <= 7'd0;
                                                        tms <= 10'd0;
                                                        main_st <= M_WAIT;
                                                    end
                                                end
                                                7'd78: begin
                                                    service_phase <= 7'd0;
                                                    tms           <= 10'd0;
                                                    main_st       <= M_WAIT;
                                                end
                                                // ---- HDMI 1.4 EQ restore when 0x17[6] drops or 5V unplugs ----
                                                7'd80: begin service_phase <= 7'd81; opcode <= OP_WRITEF; opaddr <= 12'h727; opmask <= 8'hFF; opval <= 8'h9F; step <= T_START; end
                                                7'd81: begin service_phase <= 7'd82; opcode <= OP_WRITEF; opaddr <= 12'h728; opmask <= 8'hFF; opval <= 8'h9F; step <= T_START; end
                                                7'd82: begin service_phase <= 7'd83; opcode <= OP_WRITEF; opaddr <= 12'h729; opmask <= 8'hFF; opval <= 8'h9F; step <= T_START; end
                                                7'd83: begin service_phase <= 7'd95; opcode <= OP_WRITE;  opaddr <= 12'h7E5; opmask <= 8'h1C; opval <= 8'h00; step <= T_START; end
                                                7'd95: begin service_phase <= 7'd96; opcode <= OP_WRITE;  opaddr <= 12'h02B; opmask <= 8'hFD; opval <= 8'hB0; step <= T_START; end
                                                7'd96: begin
                                                    svc_wait      <= 1'b1;
                                                    svc_wait_ms   <= 10'd2;
                                                    tms           <= 10'd0;
                                                    service_phase <= 7'd97;
                                                    opcode        <= OP_WRITE;
                                                    opaddr        <= 12'h02B;
                                                    opmask        <= 8'hFD;
                                                    opval         <= 8'hA0;
                                                    step          <= T_START;
                                                end
                                                7'd97: begin
                                                    service_phase <= 7'd0;
                                                    eq_was_hdmi2  <= 1'b0;
                                                    eq_cooldown   <= 4'd0;
                                                    eq_gear       <= 4'd0;
                                                    reg7e5_q      <= 3'd0;
                                                    no_h2_polls   <= 4'd0;
                                                    tms           <= 10'd0;
                                                    main_st       <= M_WAIT;
                                                end
                                                // ---- Level 1.5 HPD-preserving Port-1 soft reset ----
                                                7'd90: begin
                                                    svc_wait      <= 1'b1;
                                                    svc_wait_ms   <= 10'd2;
                                                    tms           <= 10'd0;
                                                    service_phase <= 7'd91;
                                                    opcode        <= OP_WRITE;
                                                    opaddr        <= 12'h02B;
                                                    opmask        <= 8'hFD;
                                                    opval         <= 8'hA0;
                                                    step          <= T_START;
                                                end
                                                7'd91: begin service_phase <= 7'd92; opcode <= OP_WRITEF; opaddr <= 12'h022; opmask <= 8'hFF; opval <= 8'h12; step <= T_START; end
                                                7'd92: begin
                                                    svc_wait      <= 1'b1;
                                                    svc_wait_ms   <= 10'd2;
                                                    tms           <= 10'd0;
                                                    service_phase <= 7'd93;
                                                    opcode        <= OP_WRITEF;
                                                    opaddr        <= 12'h022;
                                                    opmask        <= 8'hFF;
                                                    opval         <= 8'h10;
                                                    step          <= T_START;
                                                end
                                                7'd93: begin service_phase <= 7'd94;  opcode <= OP_WRITE;  opaddr <= 12'h7E5; opmask <= 8'h1C; opval <= 8'h00; step <= T_START; end
                                                7'd94: begin service_phase <= 7'd98;  opcode <= OP_WRITEF; opaddr <= 12'h722; opmask <= 8'hFF; opval <= 8'h00; step <= T_START; end
                                                7'd98: begin service_phase <= 7'd99;  opcode <= OP_WRITEF; opaddr <= 12'h727; opmask <= 8'hFF; opval <= 8'h9F; step <= T_START; end
                                                7'd99: begin service_phase <= 7'd100; opcode <= OP_WRITEF; opaddr <= 12'h728; opmask <= 8'hFF; opval <= 8'h9F; step <= T_START; end
                                                7'd100: begin service_phase <= 7'd101; opcode <= OP_WRITEF; opaddr <= 12'h729; opmask <= 8'hFF; opval <= 8'h9F; step <= T_START; end
                                                7'd101: begin service_phase <= 7'd102; opcode <= OP_WRITEF; opaddr <= 12'h00C; opmask <= 8'hFF; opval <= 8'hFF; step <= T_START; end
                                                7'd102: begin
                                                    service_phase  <= 7'd0;
                                                    eq_was_hdmi2   <= 1'b0;
                                                    eq_gear        <= 4'd0;
                                                    reg7e5_q       <= 3'd0;
                                                    no_h2_polls    <= 4'd0;
                                                    eq_cooldown    <= 4'd0;
                                                    detect_done    <= 1'b0;
                                                    det_crop_valid <= 1'b0;
                                                    tms            <= 10'd0;
                                                    main_st        <= M_WAIT;
                                                end
                                                7'd29, 7'd30: begin         // service complete (legacy aliases)
                                                    service_phase <= 7'd0;
                                                    exp_de_w <= det_width[13:2];
                                                    exp_v_act <= det_height;
                                                    detect_done <= 1'b1;
                                                    stable_ms <= 8'd0;
                                                    lost_ms <= 8'd0;
                                                    tms <= 10'd0;
                                                    if (svc_from_online && !det_changed && det_crop_valid) begin
                                                        stream_en <= 1'b1;
                                                        main_st <= M_ONLINE;
                                                    end else begin
                                                        main_st <= M_WAIT;
                                                    end
                                                end
                                                default: main_st <= M_NEXT;
                                            endcase
                                        end
                                    end
                                    T_RX:     begin rd_val <= i2c_rx; step <= T_RSTOP; end
                                    T_RSTOP:  step <= T_START4;
                                    default:  step <= step + 5'd1;
                                endcase
                            end
                            OP_EDWR: begin
                                // START, 0xA8, byte index, data, STOP
                                case (step)
                                    T_BVAL:   step <= T_BSTOP;
                                    T_BSTOP:  main_st <= M_NEXT;
                                    default:  step <= step + 5'd1;
                                endcase
                            end
                            OP_EDRD: begin
                                // set pointer: START, 0xA8, index, STOP
                                // read: START2, 0xA9, RX, STOP, compare
                                // NOTE: the walk SKIPS T_BVAL (T_BREG -> T_BSTOP
                                // directly).  T_BVAL would TX one extra byte to
                                // the EDID SRAM slave and (a) corrupt the
                                // just-written EDID RAM byte, (b) advance the
                                // slave's pointer so the 0xA9 read returns
                                // idx+1 -- every compare then mismatches,
                                // ack_cnt hits 8 and the FSM falls into M_ERR
                                // forever (HPD never asserts).
                                if (!EN_EDID_RB) begin
                                    main_st <= M_NEXT;   // compile-time off
                                end else begin
                                    case (step)
                                        T_BREG:  step <= T_BSTOP;  // no data byte
                                        T_BSTOP: step <= T_START2;
                                        T_AW2:   step <= T_RX;      // 0xA9 -> one data byte, no main-chip register phase
                                        T_RX:    begin rd_val <= i2c_rx; step <= T_RSTOP; end
                                        T_RSTOP: begin
                                            if (i2c_ack_err) begin
                                                rb_jmp  <= 1'b1;  // not readable
                                                main_st <= M_NEXT;
                                            end else begin
                                                if (rd_val != edid_bdata)
                                                    ack_cnt <= ack_cnt + 4'd1;
                                                main_st <= M_NEXT;
                                            end
                                        end
                                        default: step <= step + 5'd1;
                                    endcase
                                end
                            end
                            OP_READ: begin
                                // Banked AVI/timing reads used by video service.
                                case (step)
                                    T_RX: begin
                                        rd_val <= i2c_rx;
                                        case (service_phase)
                                            7'd0: begin // bank2 AVI DB1: Y1/Y0 color format
                                                det_input_fmt <= i2c_rx[6:5];
                                                det_fmt <= fmt_from_input(i2c_rx[6:5]);
                                                det_out <= out_from_input(i2c_rx[6:5]);
                                                // fixed mode always runs RGB->YUV CSC:
                                                // the contract is "PC RGB in, fixed
                                                // 422 out", and a single glitchy AVI
                                                // read here otherwise disables the CSC
                                                // for the whole boot (bench 2026-11-20:
                                                // 0x6C read back 0x00, grayscale+noise).
                                                det_csc <= (!AUTO_FORMAT) ? 2'd2 :
                                                           ((i2c_rx[6:5] == 2'b00) ? 2'd2 : 2'd0);
                                            end
                                            7'd1: det_colorimetry <= i2c_rx[7:6]; // AVI DB2
                                            7'd2: begin // AVI DB3: extended colorimetry + RGB range
                                                det_ext_colorimetry <= i2c_rx[6:4];
                                                det_rgb_range <= i2c_rx[3:2];
                                            end
                                            7'd3: begin // AVI DB4 VIC resolves RGB "depends on VIC"
                                                if (det_rgb_range == 2'd0)
                                                    det_rgb_range <= (i2c_rx[6:0] >= 7'd2) ? 2'd1 : 2'd2;
                                            end
                                            7'd4: det_hlo <= i2c_rx; // bank0 0x9D
                                            7'd5: begin // bank0 0x9E; YUV420 reports half width
                                                det_width <= {1'b0, i2c_rx[5:0], det_hlo} <<
                                                             ((AUTO_FORMAT != 0) && (det_input_fmt == 2'b11));
                                            end
                                            7'd6: det_vlo <= i2c_rx; // bank0 0xA4
                                            7'd7: begin // bank0 0xA5
                                                crop_x0 <= crop_x_calc[11:0];
                                                crop_y0 <= crop_y_calc[11:0];
                                                det_height <= meas_height[11:0];
                                                det_crop_valid <= (meas_width_eff >= 15'd640) &&
                                                    (meas_width_eff <= 15'd4096) &&
                                                    (meas_height >= 15'd640) &&
                                                    (meas_height <= 15'd2400);
                                                det_changed <= (det_fmt != pixel_fmt) ||
                                                    ({3'd0, crop_x0} != crop_x_calc) ||
                                                    ({3'd0, crop_y0} != crop_y_calc);
                                                csc_sel <= {(det_colorimetry == 2'b10),
                                                            (det_rgb_range == 2'd2)};
                                            end
                                            7'd68: eq_rs_b <= {1'b1, i2c_rx[6:0]}; // bank7 0xD5 TargetRS B
                                            7'd69: eq_rs_g <= {1'b1, i2c_rx[6:0]}; // bank7 0xD6 TargetRS G
                                            7'd70: eq_rs_r <= {1'b1, i2c_rx[6:0]}; // bank7 0xD7 TargetRS R
                                            default: ;
                                        endcase
                                        step <= T_RSTOP;
                                    end
                                    T_RSTOP: begin
                                        if (service_phase == 7'd68) begin
                                            service_phase <= 7'd69;
                                            opcode <= OP_READ; opaddr <= 12'h7D6;
                                            opmask <= 8'h00; opval <= 8'h00;
                                        end else if (service_phase == 7'd69) begin
                                            service_phase <= 7'd70;
                                            opcode <= OP_READ; opaddr <= 12'h7D7;
                                            opmask <= 8'h00; opval <= 8'h00;
                                        end else if (service_phase == 7'd70) begin
                                            service_phase <= 7'd71;
                                            opcode <= OP_WRITEF; opaddr <= 12'h727;
                                            opmask <= 8'hFF; opval <= 8'h00; // wr_val uses eq_rs_b
                                        end else if (service_phase < 7'd7) begin
                                            service_phase <= service_phase + 7'd1;
                                            opcode <= OP_READ;
                                            case (service_phase)
                                                7'd0: opaddr <= 12'h216; // AVI DB2
                                                7'd1: opaddr <= 12'h217; // AVI DB3
                                                7'd2: opaddr <= 12'h218; // AVI DB4 / VIC
                                                7'd3: opaddr <= 12'h09D; // HActive low
                                                7'd4: opaddr <= 12'h09E; // HActive high
                                                7'd5: opaddr <= 12'h0A4; // VActive low
                                                default: opaddr <= 12'h0A5; // VActive high
                                            endcase
                                            opmask <= 8'h00; opval <= 8'h00;
                                        end else begin
                                            // reads done: enter the EVB output-path chain,
                                            // phase 8 = bank0 0x64[2]=0 (Odd/Even mode)
                                            service_phase <= 7'd8;
                                            opcode <= OP_WRITE;
                                            opaddr <= 12'h064;
                                            opmask <= 8'h04; opval <= 8'h00;
                                        end
                                        step <= T_START;
                                    end
                                    default: step <= step + 5'd1;
                                endcase
                            end
                            OP_POLL: begin
                                case (step)
                                    T_RX:     begin rd_val <= i2c_rx; step <= T_RSTOP; end
                                    T_RSTOP:  begin
                                        if (poll_kind == 2'd1) begin
                                            reg98h <= rd_val;
                                            if (poll_hit) begin
                                                p1_pwr5v  <= 1'b1;
                                                p1_clk_on <= 1'b1;
                                                poll_kind <= 2'd0;
                                                ack_cnt   <= 4'd0;
                                                main_st   <= M_SVC_START;
                                            end else begin
                                                // 0x98[3] low: clear stale detect flags and inspect Port-1 status (0x16)
                                                detect_done    <= 1'b0;
                                                det_crop_valid <= 1'b0;
                                                poll_kind      <= 2'd3;
                                                opaddr         <= 12'h016;
                                                opmask         <= 8'hFF;
                                                opval          <= 8'h00;
                                                step           <= T_START;
                                            end
                                        end else if (poll_kind == 2'd3) begin
                                            reg16h       <= rd_val;
                                            p1_pwr5v     <= rd_val[0];
                                            p1_clk_on    <= rd_val[2];
                                            p1_clk_valid <= rd_val[3];
                                            if (!rd_val[0]) begin
                                                // Cable unplugged (5V off): reset recovery counters and restore HDMI 1.4 EQ if needed
                                                wait_ms         <= 13'd0;
                                                soft_rst_tried  <= 1'b0;
                                                no_clk_rst_done <= 1'b0;
                                                eq_gear         <= 4'd0;
                                                reg7e5_q        <= 3'd0;
                                                no_h2_polls     <= 4'd0;
                                                eq_cooldown     <= 4'd0;
                                                poll_kind       <= 2'd0;
                                                if (eq_was_hdmi2) begin
                                                    service_phase <= 7'd80;
                                                    opcode        <= OP_WRITEF;
                                                    opaddr        <= 12'h722;
                                                    opmask        <= 8'hFF;
                                                    opval         <= 8'h00;
                                                    step          <= T_START;
                                                end else begin
                                                    tms     <= 10'd0;
                                                    main_st <= M_WAIT;
                                                end
                                            end else begin
                                                if (rd_val[2])
                                                    no_clk_rst_done <= 1'b0;
                                                poll_kind <= 2'd2;
                                                opaddr    <= 12'h017;
                                                opmask    <= 8'h40;
                                                opval     <= 8'h40;
                                                step      <= T_START;
                                            end
                                        end else if (poll_kind == 2'd2) begin
                                            reg17h    <= rd_val;
                                            poll_kind <= 2'd0;
                                            if (poll_hit) begin
                                                no_h2_polls <= 4'd0;
                                                if (p1_clk_valid) begin
                                                    if (eq_cooldown == 4'd0) begin
                                                        if (eq_gear <= 4'd1) begin
                                                            eq_dfe        <= (eq_gear == 4'd0) ? 8'h40 : 8'h00;
                                                            service_phase <= 7'd40;
                                                            opcode        <= OP_WRITEF;
                                                            opaddr        <= 12'h720;
                                                            opmask        <= 8'hFF;
                                                            opval         <= 8'h1B;
                                                            step          <= T_START;
                                                        end else begin
                                                            case (eq_gear)
                                                                4'd2:  begin eq_dfe <= 8'h00; eq_rs_b <= 8'hFF; eq_rs_g <= 8'hFF; eq_rs_r <= 8'hFF; end
                                                                4'd3:  begin eq_dfe <= 8'h40; eq_rs_b <= 8'hFF; eq_rs_g <= 8'hFF; eq_rs_r <= 8'hFF; end
                                                                4'd4:  begin eq_dfe <= 8'h00; eq_rs_b <= 8'hFE; eq_rs_g <= 8'hFE; eq_rs_r <= 8'hFE; end
                                                                4'd5:  begin eq_dfe <= 8'h40; eq_rs_b <= 8'hFE; eq_rs_g <= 8'hFE; eq_rs_r <= 8'hFE; end
                                                                4'd6:  begin eq_dfe <= 8'h00; eq_rs_b <= 8'hBF; eq_rs_g <= 8'hBF; eq_rs_r <= 8'hBF; end
                                                                4'd7:  begin eq_dfe <= 8'h40; eq_rs_b <= 8'hBF; eq_rs_g <= 8'hBF; eq_rs_r <= 8'hBF; end
                                                                4'd8:  begin eq_dfe <= 8'h00; eq_rs_b <= 8'hBE; eq_rs_g <= 8'hBE; eq_rs_r <= 8'hBE; end
                                                                4'd9:  begin eq_dfe <= 8'h40; eq_rs_b <= 8'hBE; eq_rs_g <= 8'hBE; eq_rs_r <= 8'hBE; end
                                                                4'd10: begin eq_dfe <= 8'h00; eq_rs_b <= 8'h9F; eq_rs_g <= 8'h9F; eq_rs_r <= 8'h9F; end
                                                                4'd11: begin eq_dfe <= 8'h40; eq_rs_b <= 8'h9F; eq_rs_g <= 8'h9F; eq_rs_r <= 8'h9F; end
                                                                4'd12: begin eq_dfe <= 8'h40; eq_rs_b <= 8'h9E; eq_rs_g <= 8'h9E; eq_rs_r <= 8'h9E; end
                                                                4'd13: begin eq_dfe <= 8'h40; eq_rs_b <= 8'h8F; eq_rs_g <= 8'h8F; eq_rs_r <= 8'h8F; end
                                                                4'd14: begin eq_dfe <= 8'h40; eq_rs_b <= 8'h87; eq_rs_g <= 8'h87; eq_rs_r <= 8'h87; end
                                                                default: begin eq_dfe <= 8'h40; eq_rs_b <= 8'h83; eq_rs_g <= 8'h83; eq_rs_r <= 8'h83; end
                                                            endcase
                                                            service_phase <= 7'd70;
                                                            opcode        <= OP_WRITEF;
                                                            opaddr        <= 12'h43B;
                                                            opmask        <= 8'hFF;
                                                            opval         <= 8'h23;
                                                            step          <= T_START;
                                                        end
                                                    end else begin
                                                        eq_cooldown <= eq_cooldown - 4'd1;
                                                        tms         <= 10'd0;
                                                        main_st     <= M_WAIT;
                                                    end
                                                end else begin
                                                    tms     <= 10'd0;
                                                    main_st <= M_WAIT;
                                                end
                                            end else if (p1_pwr5v && !eq_was_hdmi2 && (reg7e5_q == 3'd0)) begin
                                                if (no_h2_polls >= 4'd4) begin
                                                    no_h2_polls   <= 4'd0;
                                                    reg7e5_q      <= 3'd7;
                                                    eq_gear       <= 4'd0;
                                                    eq_cooldown   <= 4'd0;
                                                    service_phase <= 7'd78;
                                                    opcode        <= OP_WRITE;
                                                    opaddr        <= 12'h7E5;
                                                    opmask        <= 8'h1C;
                                                    opval         <= 8'h1C;
                                                    step          <= T_START;
                                                end else begin
                                                    no_h2_polls <= no_h2_polls + 4'd1;
                                                    eq_cooldown <= 4'd0;
                                                    tms         <= 10'd0;
                                                    main_st     <= M_WAIT;
                                                end
                                            end else if (eq_was_hdmi2 && (reg7e5_q == 3'd0)) begin
                                                // HDMI 1.4 or unlocked after HDMI 2.0: restore 0x9F static EQ + clear SCDC + EQRst
                                                reg7e5_q      <= 3'd0;
                                                no_h2_polls   <= 4'd0;
                                                service_phase <= 7'd80;
                                                opcode        <= OP_WRITEF;
                                                opaddr        <= 12'h722;
                                                opmask        <= 8'hFF;
                                                opval         <= 8'h00;
                                                step          <= T_START;
                                            end else if (reg7e5_q != 3'd0) begin
                                                if (no_h2_polls >= 4'd4) begin
                                                    no_h2_polls   <= 4'd0;
                                                    reg7e5_q      <= 3'd0;
                                                    service_phase <= 7'd78;
                                                    opcode        <= OP_WRITE;
                                                    opaddr        <= 12'h7E5;
                                                    opmask        <= 8'h1C;
                                                    opval         <= 8'h00;
                                                    step          <= T_START;
                                                end else begin
                                                    no_h2_polls <= no_h2_polls + 4'd1;
                                                    tms         <= 10'd0;
                                                    main_st     <= M_WAIT;
                                                end
                                            end else begin
                                                eq_cooldown <= 4'd0;
                                                tms         <= 10'd0;
                                                main_st     <= M_WAIT;
                                            end
                                        end else if (poll_hit || tms >= POLL_MS)
                                            main_st <= M_NEXT;      // hit or timeout
                                        else
                                            step <= T_START2;       // read again
                                    end
                                    default:  step <= step + 5'd1;
                                endcase
                            end
                            default: main_st <= M_NEXT;             // (DELAY here too)
                        endcase
                    end
                    // DELAY op runs purely on the ms timer (no bus traffic:
                    // the issuer skips OP_DELAY, see the iss_* block)
                    if (opcode == OP_DELAY && !i2c_busy) begin
                        if ({6'd0, tms} >= opword[23:8]) begin
                            tms     <= 10'd0;
                            main_st <= M_NEXT;
                        end
                    end
                    // hard errors abort the replay into the error state
                    if (i2c_stuck || (ack_cnt == 4'd8)) begin
                        i2c_fail <= 1'b1;
                        init_err_cnt <= init_err_cnt + 4'd1;
                        tms      <= 10'd0;
                        main_st  <= M_ERR;
                    end
                end

                M_NEXT: begin
                    if (rb_jmp) begin
                        scr_raddr <= SCR_END;       // jump to script END word
                        rb_jmp    <= 1'b0;
                    end else if (edid_phase) begin
                        scr_raddr <= scr_raddr + 11'd1;
                    end else begin
                        rom_raddr <= rom_raddr + 11'd1;
                    end
                    main_st   <= M_FETCH;
                end

                M_TBL_HOLD: begin
                    if (tms >= TABLE_SETTLE_MS) begin
                        tms        <= 10'd0;
                        edid_phase <= 1'b1;
                        scr_raddr  <= 11'd0;
                        main_st    <= M_FETCH;
                    end
                end

                M_EDID_HOLD: begin
                    // EDID is written and HPD is asserted: give the source time
                    // to read EDID over DDC, then configure the video path.
                    hpd_assert <= 1'b1;
                    init_done  <= 1'b1;
                    if (tms >= 10'd200) begin
                        tms       <= 10'd0;
                        rom_raddr <= 11'd0;
                        main_st   <= M_FETCH;   // run the register table
                    end
                end

                M_TBLDONE: begin
                    init_done <= 1'b1;
                    if (tms >= 10'd10) begin
                        tms <= 10'd0; stable_ms <= 8'd0; lost_ms <= 8'd0;
                        hpd_assert <= 1'b1;       // EDID is ready: let the source start video
                        detect_done <= 1'b0;
                        p1_pwr5v <= 1'b1;
                        p1_clk_on <= 1'b1;
                        wait_ms <= 13'd0;
                        soft_rst_tried <= 1'b0;
                        main_st <= M_WAIT;
                    end
                end

                M_WAIT: begin
                    if (cmd_soft_rst_req) begin
                        no_clk_rst_done <= 1'b0;
                        wait_ms <= 13'd0;
                        tms <= 10'd0;
                        main_st <= M_RST_LO;
                    end else if (!svc_poll && p1_pwr5v && !p1_clk_on && !no_clk_rst_done && wait_ms >= 13'd6000) begin
                        // Level 2 escalation: full hardware SYSRSTN + init + EDID + clean HPD pulse (only when no TMDS clock)
                        no_clk_rst_done <= 1'b1;
                        wait_ms <= 13'd0;
                        tms <= 10'd0;
                        main_st <= M_RST_LO;
                    end else if (!svc_poll && p1_pwr5v && !soft_rst_tried && wait_ms >= 13'd7500) begin
                        // Level 1.5 escalation: HPD-preserving Port-1 soft reset
                        soft_rst_tried <= 1'b1;
                        wait_ms <= 13'd0;
                        service_phase <= 7'd90;
                        opcode <= OP_WRITE;
                        opaddr <= 12'h02B;
                        opmask <= 8'hFD;
                        opval <= 8'hBD;
                        step <= T_START;
                        main_st <= M_RUN;
                    end else if (!detect_done && !svc_poll && tms >= 10'd200) begin
                        // Chip-side pixel-stable poll.  M_WAIT triggers M_SVC_START
                        // exclusively via bank0 0x98[3] (PxVideoStable) so FPGA
                        // stream_ok never races I2C service/crop measurement.
                        poll_kind <= 2'd1;
                        tms <= 10'd0;
                        opcode <= OP_POLL;
                        opaddr <= 12'h098;
                        opmask <= 8'h08; opval <= 8'h08;
                        step <= T_START;
                        main_st <= M_RUN;
                    end else if (detect_done && (!det_crop_valid || vid_dim_mismatch)
                                 && !svc_poll && tms >= 10'd100) begin
                        // Re-run service when crop was invalid or live dimensions mismatch expected
                        poll_kind <= 2'd1;
                        tms <= 10'd0;
                        opcode <= OP_POLL;
                        opaddr <= 12'h098;
                        opmask <= 8'h08; opval <= 8'h08;
                        step <= T_START;
                        main_st <= M_RUN;
                    end else if (detect_done && !stream_ok
                                 && !svc_poll && tms >= 10'd400) begin
                        // Re-run service when chip output stopped / tore down
                        poll_kind <= 2'd1;
                        tms <= 10'd0;
                        opcode <= OP_POLL;
                        opaddr <= 12'h098;
                        opmask <= 8'h08; opval <= 8'h08;
                        step <= T_START;
                        main_st <= M_RUN;
                    end else if (stream_ok && det_crop_valid && !vid_dim_mismatch) begin
                        if (tick_ms) stable_ms <= stable_ms + 8'd1;
                        if (stable_ms >= STABLE_MS) begin
                            stable_ms       <= 8'd0;
                            stream_en       <= 1'b1;
                            lost_ms         <= 8'd0;
                            wait_ms         <= 13'd0;
                            soft_rst_tried  <= 1'b0;
                            no_clk_rst_done <= 1'b0;
                            main_st         <= M_ONLINE;
                        end
                    end else begin
                        stable_ms <= 8'd0;
                    end
                end

                M_ONLINE: begin
                    if (cmd_soft_rst_req) begin
                        no_clk_rst_done <= 1'b0;
                        wait_ms    <= 13'd0;
                        tms        <= 10'd0;
                        hpd_assert <= 1'b0;
                        stream_en  <= 1'b0;
                        main_st    <= M_RST_LO;
                    end else if (!stream_ok || vid_dim_mismatch) begin
                        stream_en <= 1'b0; // no transitional/garbage lines while loss is evaluated
                        if (tick_ms) lost_ms <= lost_ms + 8'd1;
                        if (lost_ms >= LOST_MS) begin
                            // Preserve HPD across transient signal/mode changes so
                            // Windows does not see a hot-unplug flash; return to M_WAIT
                            // to re-detect timing/EQ/service cleanly.
                            lost_ms        <= 8'd0;
                            stable_ms      <= 8'd0;
                            stream_en      <= 1'b0;
                            detect_done    <= 1'b0;
                            det_crop_valid <= 1'b0;
                            exp_de_w       <= 12'd0;
                            exp_v_act      <= 12'd0;
                            reg7e5_q       <= 3'd0;
                            no_h2_polls    <= 4'd0;
                            eq_cooldown    <= 4'd0;
                            wait_ms        <= 13'd0;
                            soft_rst_tried <= 1'b0;
                            p1_pwr5v       <= 1'b1;
                            p1_clk_on      <= 1'b1;
                            tms            <= 10'd0;
                            main_st        <= M_WAIT;
                        end
                    end else begin
                        lost_ms <= 8'd0;
                        stream_en <= 1'b1; // short telemetry glitches recover without re-init
                    end
                end

                M_SVC_START: begin
                    service_phase <= 7'd0;
                    exp_de_w      <= 12'd0;
                    exp_v_act     <= 12'd0;
                    svc_wait      <= 1'b1;
                    svc_wait_ms   <= 10'd20;
                    tms           <= 10'd0;
                    opcode <= OP_READ;
                    opaddr <= 12'h215; // bank2 AVI DB1[6:5]: actual input color format
                    opmask <= 8'h00;
                    opval <= 8'h00;
                    rd_val <= 8'h00;
                    step <= T_START;
                    main_st <= M_RUN;
                end

                M_LOST: begin
                    if (tms >= 10'd100) begin
                        tms <= 10'd0; main_st <= M_RST_LO;   // full re-init
                    end
                end

                M_ERR: begin
                    hpd_assert <= 1'b0;
                    stream_en  <= 1'b0;
                    if (tms >= 10'd200) begin
                        tms <= 10'd0; main_st <= M_RST_LO;   // retry after 200 ms
                    end
                end

                default: main_st <= M_POR;
            endcase

            if (cmd_soft_rst_req) begin
                cmd_soft_rst <= 1'b1;
                soft_seen    <= 1'b1;
            end

            status_bits <= {init_err_cnt, ack_cnt,
                            stream_ok, vid_htot_ok, vid_stable, init_done,
                            hpd_assert, (main_st == M_ONLINE), i2c_fail,
                            (main_st == M_RUN)};
        end
    end

endmodule
