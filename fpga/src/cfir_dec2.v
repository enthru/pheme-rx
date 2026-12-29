// Panorama compensating FIR, decimating by 2: CIC /64<<ZOOM (960>>ZOOM kS/s) -> this
// -> 480>>ZOOM kS/s.
//   * flat to ~100 kHz at 240 kS/s (~200 kHz at 480) by undoing the CIC's sinc^5 droop (+3 dB at the edge);
//   * stop band from 140 kHz at 240 kS/s: what would alias into the outer part of the panorama
//     is removed before the decimation.
// The shape relative to the output rate is the same at every zoom (the CIC droop
// scales with R), so one fixed set of taps (cfir_coef.vh, from tools/gen_cfir.py)
// serves all of them. Taps Q1.17, DC gain 1. 63 multiply-accumulates per output for
// I and Q in parallel: 66 clocks of the 128 between two outputs at 480 kS/s.
module cfir_dec2 #(
    parameter NT = 63
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               in_valid,
    input  wire signed [23:0] in_i,
    input  wire signed [23:0] in_q,
    output reg                out_valid,
    output reg  signed [23:0] out_i,
    output reg  signed [23:0] out_q
);
    reg signed [17:0] rom [0:63];
    `include "cfir_coef.vh"

    reg [47:0] hist [0:63];
    reg [5:0]  wp = 0, base = 0, k = 0;
    integer z;
    initial for (z = 0; z < 64; z = z + 1) hist[z] = 0;
    reg        phase = 0, busy = 0;
    reg        rd_v = 0, mul_v = 0, last_rd = 0, last_mul = 0, last_acc = 0, first = 1;
    reg [47:0] xr;
    reg signed [17:0] hr;

    always @(posedge clk) begin
        rd_v    <= 1'b0;
        last_rd <= 1'b0;
        if (rst) begin
            busy  <= 1'b0;
            phase <= 1'b0;
        end else begin
            if (in_valid) begin
                hist[wp] <= {in_i, in_q};
                wp    <= wp + 1'b1;
                phase <= ~phase;
                if (phase && !busy) begin
                    base <= wp;
                    k    <= 0;
                    busy <= 1'b1;
                end
            end else if (busy) begin
                xr      <= hist[base - k];
                hr      <= rom[k];
                rd_v    <= 1'b1;
                last_rd <= (k == NT - 1);
                if (k == NT - 1) busy <= 1'b0;
                k <= k + 1'b1;
            end
        end
    end

    wire signed [23:0] x_i = xr[47:24], x_q = xr[23:0];
    reg  signed [41:0] p_i, p_q;
    always @(posedge clk) begin
        mul_v    <= rd_v;
        last_mul <= last_rd;
        p_i <= x_i * hr;
        p_q <= x_q * hr;
    end

    reg signed [47:0] acc_i = 0, acc_q = 0;
    always @(posedge clk) begin
        last_acc <= 1'b0;
        if (mul_v) begin
            acc_i    <= (first ? 48'sd0 : acc_i) + p_i;
            acc_q    <= (first ? 48'sd0 : acc_q) + p_q;
            first    <= last_mul;
            last_acc <= last_mul;
        end
    end

    function signed [23:0] sat24(input signed [47:0] v);
        begin
            if (v > 48'sd8388607)        sat24 = 24'sh7FFFFF;
            else if (v < -48'sd8388608)  sat24 = -24'sd8388608;
            else                         sat24 = v[23:0];
        end
    endfunction

    always @(posedge clk) begin
        out_valid <= last_acc & ~rst;
        if (last_acc) begin
            out_i <= sat24(acc_i >>> 17);
            out_q <= sat24(acc_q >>> 17);
        end
    end
endmodule
