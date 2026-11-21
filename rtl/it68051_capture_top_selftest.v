// -----------------------------------------------------------------------------
// it68051_capture_top_selftest.v -- bring-up selftest wrapper
//
// Identical ports to it68051_capture_top (constraints bind 1:1), with both
// selftest builds enabled (bringup_test_firmware_spec.md builds A + B):
// Current bring-up configuration (edit here to switch builds):
//   SELFTEST_HEARTBEAT = 1 : 1 ms status heartbeat over the FT601 IN stream
//                            (FSM state, control lines, FT601 OUT echo).
//   SELFTEST_PATTERN   = 0 : real video from IT68051 (fake source off).
//   EN_EDID            = 1 : run the EDID upload phase. The I2C master was
//                            fixed (data setup + no spurious STOP), which the
//                            EDID-SRAM slave requires; CH341 proved the
//                            sequence and the SRAM are sound.
// Release builds keep it68051_capture_top (defaults: pattern off, EDID on).
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
module it68051_capture_top_selftest #(
    parameter AUTO_FORMAT = 0,
    parameter EN_CMD_PATH = 1,
    parameter FIFO_LOG2   = 10,
    parameter FT601_OUT_DLY = 160
) (
    input  wire RX_PCLK,
    input  wire RX_VSYNC,
    input  wire RX_HSYNC,
    input  wire RX_DE,
    input  wire A_B2,  input wire A_B3,  input wire A_B4,  input wire A_B5,
    input  wire A_B6,  input wire A_B7,  input wire A_B8,  input wire A_B9,
    input  wire A_B10, input wire A_B11,
    input  wire A_G2,  input wire A_G3,  input wire A_G4,  input wire A_G5,
    input  wire A_G6,  input wire A_G7,  input wire A_G8,  input wire A_G9,
    input  wire A_G10, input wire A_G11,
    input  wire A_R2,  input wire A_R3,  input wire A_R4,  input wire A_R5,
    input  wire A_R6,  input wire A_R7,  input wire A_R8,  input wire A_R9,
    input  wire A_R10, input wire A_R11,
    input  wire B_B2,  input wire B_B3,  input wire B_B4,  input wire B_B5,
    input  wire B_B6,  input wire B_B7,  input wire B_B8,  input wire B_B9,
    input  wire B_B10, input wire B_B11,
    input  wire B_G2,  input wire B_G3,  input wire B_G4,  input wire B_G5,
    input  wire B_G6,  input wire B_G7,  input wire B_G8,  input wire B_G9,
    input  wire B_G10, input wire B_G11,
    input  wire B_R2,  input wire B_R3,  input wire B_R4,  input wire B_R5,
    input  wire B_R6,  input wire B_R7,  input wire B_R8,  input wire B_R9,
    input  wire B_R10, input wire B_R11,

    output wire it68051_hpd,
    input  wire it68051_int,
    inout  wire it68051_pcscl,
    inout  wire it68051_pcsda,
    output wire it68051_sysrstn,

    input  wire FT601_CLK,
    inout  wire FT601_DATA_0,  inout wire FT601_DATA_1,
    inout  wire FT601_DATA_2,  inout wire FT601_DATA_3,
    inout  wire FT601_DATA_4,  inout wire FT601_DATA_5,
    inout  wire FT601_DATA_6,  inout wire FT601_DATA_7,
    inout  wire FT601_DATA_8,  inout wire FT601_DATA_9,
    inout  wire FT601_DATA_10, inout wire FT601_DATA_11,
    inout  wire FT601_DATA_12, inout wire FT601_DATA_13,
    inout  wire FT601_DATA_14, inout wire FT601_DATA_15,
    inout  wire FT601_DATA_16, inout wire FT601_DATA_17,
    inout  wire FT601_DATA_18, inout wire FT601_DATA_19,
    inout  wire FT601_DATA_20, inout wire FT601_DATA_21,
    inout  wire FT601_DATA_22, inout wire FT601_DATA_23,
    inout  wire FT601_DATA_24, inout wire FT601_DATA_25,
    inout  wire FT601_DATA_26, inout wire FT601_DATA_27,
    inout  wire FT601_DATA_28, inout wire FT601_DATA_29,
    inout  wire FT601_DATA_30, inout wire FT601_DATA_31,
    inout  wire FT601_BE_0, inout wire FT601_BE_1,
    inout  wire FT601_BE_2, inout wire FT601_BE_3,
    input  wire FT601_TXE_N,
    output wire FT601_WR_N,
    input  wire FT601_RXF_N,
    output wire FT601_RD_N,
    output wire FT601_OE_N,
    input  wire FT601_SIWU_N,
    output wire FT601_RESET_N,
    input  wire FT601_WAKEUP_N,

    input  wire         DDR3_CLK_50M,
    output wire [13:0]  DDR3_A,
    output wire [2:0]   DDR3_BA,
    output wire         DDR3_CKE,
    output wire         DDR3_CS_N,
    output wire         DDR3_RAS_N,
    output wire         DDR3_CAS_N,
    output wire         DDR3_WE_N,
    output wire         DDR3_RESET_N,
    output wire         DDR3_ODT,
    output wire [1:0]   DDR3_DM,
    inout  wire [15:0]  DDR3_DQ,
    inout  wire [1:0]   DDR3_DQS_P,
    inout  wire [1:0]   DDR3_DQS_N,
    output wire         DDR3_CK_P,
    output wire         DDR3_CK_N
);

    it68051_capture_top #(
        .AUTO_FORMAT(AUTO_FORMAT),
        .EN_CMD_PATH(EN_CMD_PATH),
        .FIFO_LOG2(FIFO_LOG2),
        .FT601_OUT_DLY(FT601_OUT_DLY),
        .SELFTEST_HEARTBEAT(1),
        .SELFTEST_PATTERN(0),
        .EN_EDID(1),
        .SKIP_INIT_TABLE(0),
        .EDID_FIRST(0),      // normal order: table -> EDID -> HPD
        .TABLE_SETTLE_MS(100),  // let the chip settle after the table
        .I2C_BUS_FREE_CYCLES(2000) // 20 us bus-free after each STOP (CH341-like)
    ) u_core (
        .RX_PCLK(RX_PCLK), .RX_VSYNC(RX_VSYNC), .RX_HSYNC(RX_HSYNC),
        .RX_DE(RX_DE),
        .A_B2(A_B2), .A_B3(A_B3), .A_B4(A_B4), .A_B5(A_B5),
        .A_B6(A_B6), .A_B7(A_B7), .A_B8(A_B8), .A_B9(A_B9),
        .A_B10(A_B10), .A_B11(A_B11),
        .A_G2(A_G2), .A_G3(A_G3), .A_G4(A_G4), .A_G5(A_G5),
        .A_G6(A_G6), .A_G7(A_G7), .A_G8(A_G8), .A_G9(A_G9),
        .A_G10(A_G10), .A_G11(A_G11),
        .A_R2(A_R2), .A_R3(A_R3), .A_R4(A_R4), .A_R5(A_R5),
        .A_R6(A_R6), .A_R7(A_R7), .A_R8(A_R8), .A_R9(A_R9),
        .A_R10(A_R10), .A_R11(A_R11),
        .B_B2(B_B2), .B_B3(B_B3), .B_B4(B_B4), .B_B5(B_B5),
        .B_B6(B_B6), .B_B7(B_B7), .B_B8(B_B8), .B_B9(B_B9),
        .B_B10(B_B10), .B_B11(B_B11),
        .B_G2(B_G2), .B_G3(B_G3), .B_G4(B_G4), .B_G5(B_G5),
        .B_G6(B_G6), .B_G7(B_G7), .B_G8(B_G8), .B_G9(B_G9),
        .B_G10(B_G10), .B_G11(B_G11),
        .B_R2(B_R2), .B_R3(B_R3), .B_R4(B_R4), .B_R5(B_R5),
        .B_R6(B_R6), .B_R7(B_R7), .B_R8(B_R8), .B_R9(B_R9),
        .B_R10(B_R10), .B_R11(B_R11),
        .it68051_hpd(it68051_hpd), .it68051_int(it68051_int),
        .it68051_pcscl(it68051_pcscl), .it68051_pcsda(it68051_pcsda),
        .it68051_sysrstn(it68051_sysrstn),
        .FT601_CLK(FT601_CLK),
        .FT601_DATA_0(FT601_DATA_0), .FT601_DATA_1(FT601_DATA_1),
        .FT601_DATA_2(FT601_DATA_2), .FT601_DATA_3(FT601_DATA_3),
        .FT601_DATA_4(FT601_DATA_4), .FT601_DATA_5(FT601_DATA_5),
        .FT601_DATA_6(FT601_DATA_6), .FT601_DATA_7(FT601_DATA_7),
        .FT601_DATA_8(FT601_DATA_8), .FT601_DATA_9(FT601_DATA_9),
        .FT601_DATA_10(FT601_DATA_10), .FT601_DATA_11(FT601_DATA_11),
        .FT601_DATA_12(FT601_DATA_12), .FT601_DATA_13(FT601_DATA_13),
        .FT601_DATA_14(FT601_DATA_14), .FT601_DATA_15(FT601_DATA_15),
        .FT601_DATA_16(FT601_DATA_16), .FT601_DATA_17(FT601_DATA_17),
        .FT601_DATA_18(FT601_DATA_18), .FT601_DATA_19(FT601_DATA_19),
        .FT601_DATA_20(FT601_DATA_20), .FT601_DATA_21(FT601_DATA_21),
        .FT601_DATA_22(FT601_DATA_22), .FT601_DATA_23(FT601_DATA_23),
        .FT601_DATA_24(FT601_DATA_24), .FT601_DATA_25(FT601_DATA_25),
        .FT601_DATA_26(FT601_DATA_26), .FT601_DATA_27(FT601_DATA_27),
        .FT601_DATA_28(FT601_DATA_28), .FT601_DATA_29(FT601_DATA_29),
        .FT601_DATA_30(FT601_DATA_30), .FT601_DATA_31(FT601_DATA_31),
        .FT601_BE_0(FT601_BE_0), .FT601_BE_1(FT601_BE_1),
        .FT601_BE_2(FT601_BE_2), .FT601_BE_3(FT601_BE_3),
        .FT601_TXE_N(FT601_TXE_N), .FT601_WR_N(FT601_WR_N),
        .FT601_RXF_N(FT601_RXF_N), .FT601_RD_N(FT601_RD_N),
        .FT601_OE_N(FT601_OE_N), .FT601_SIWU_N(FT601_SIWU_N),
        .FT601_RESET_N(FT601_RESET_N), .FT601_WAKEUP_N(FT601_WAKEUP_N),
        .DDR3_CLK_50M(DDR3_CLK_50M),
        .DDR3_A(DDR3_A), .DDR3_BA(DDR3_BA), .DDR3_CKE(DDR3_CKE),
        .DDR3_CS_N(DDR3_CS_N), .DDR3_RAS_N(DDR3_RAS_N),
        .DDR3_CAS_N(DDR3_CAS_N), .DDR3_WE_N(DDR3_WE_N),
        .DDR3_RESET_N(DDR3_RESET_N), .DDR3_ODT(DDR3_ODT),
        .DDR3_DM(DDR3_DM), .DDR3_DQ(DDR3_DQ),
        .DDR3_DQS_P(DDR3_DQS_P), .DDR3_DQS_N(DDR3_DQS_N),
        .DDR3_CK_P(DDR3_CK_P), .DDR3_CK_N(DDR3_CK_N)
    );

endmodule
