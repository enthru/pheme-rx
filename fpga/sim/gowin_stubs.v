// Behavioural stand-ins for Gowin primitives (simulation only).
`timescale 1ps/1ps
module rPLL #(
    parameter FCLKIN = "27", parameter DEVICE = "", parameter IDIV_SEL = 0,
    parameter FBDIV_SEL = 0, parameter ODIV_SEL = 8, parameter DYN_IDIV_SEL = "false",
    parameter DYN_FBDIV_SEL = "false", parameter DYN_ODIV_SEL = "false", parameter DYN_SDIV_SEL = 2,
    parameter PSDA_SEL = "0000", parameter DUTYDA_SEL = "1000", parameter DYN_DA_EN = "false",
    parameter CLKFB_SEL = "internal", parameter CLKOUT_BYPASS = "false",
    parameter CLKOUTP_BYPASS = "false", parameter CLKOUTD_BYPASS = "false",
    parameter CLKOUTD_SRC = "CLKOUT", parameter CLKOUTD3_SRC = "CLKOUT"
) (
    input CLKIN, output reg CLKOUT = 0, output reg LOCK = 0, output CLKOUTP, output CLKOUTD,
    output CLKOUTD3, input RESET, input RESET_P, input CLKFB, input [5:0] FBDSEL,
    input [5:0] IDSEL, input [5:0] ODSEL, input [3:0] PSDA, input [3:0] DUTYDA, input [3:0] FDLY
);
    // 27 MHz * 12 / 5 = 64.8 MHz -> 15432.1 ps period
    always #7716 CLKOUT = ~CLKOUT;
    initial #200000 LOCK = 1;
endmodule

module ODDR (input CLK, input D0, input D1, input TX, output Q0, output Q1);
    assign Q0 = CLK ? D0 : D1;
    assign Q1 = 1'b0;
endmodule
