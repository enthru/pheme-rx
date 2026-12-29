// Receive channel filter: 127-tap complex FIR at 48 kS/s.
//
//   y[n] = sum_k h[k] x[n-k]   (h complex, x complex)
//
// The ESP32 designs the taps for the mode and bandwidth (SSB: a low-pass shifted to
// the sideband, so the taps are complex) and writes them over SPI into the shadow
// bank; a commit swaps the banks between two samples, so the filter never runs with
// half a set. Taps are Q1.15 scaled by 2^shift (narrow filters have small taps; the
// shift keeps their precision): y = acc >>> (15 + shift), saturated to 24 bits.
//
// One multiply-accumulate per clock for each of the four real products: a sample
// takes ~135 clocks of the 1280 between two channel samples.
// Output: the input sample itself next to the filtered one, so the wide stream (for
// the blanker, FT8, recording) and the filtered stream (for the demodulator) stay
// sample aligned.
module ch_fir #(
    parameter NT = 127
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               in_valid,
    input  wire signed [23:0] in_i,
    input  wire signed [23:0] in_q,

    // taps: written to the inactive bank at coef_addr, {h_re[15:0], h_im[15:0]}
    input  wire               coef_we,
    input  wire [6:0]         coef_addr,
    input  wire [31:0]        coef_data,
    input  wire               commit,         // swap banks (taken between samples)
    input  wire [3:0]         commit_shift,

    output reg                out_valid,
    output reg  [95:0]        out_word        // {x_i, x_q, y_i, y_q}
);
    // ---------------- tap memory: 2 banks x 128 ----------------
    reg [31:0] coef [0:255];
    reg        bank = 1'b0;                   // active bank
    reg [3:0]  shift = 4'd0;
    always @(posedge clk)
        if (coef_we) coef[{~bank, coef_addr}] <= coef_data;

    // ---------------- sample history ----------------
    reg [47:0] hist [0:127];
    reg [6:0]  wp = 0;
    integer z;
    initial for (z = 0; z < 256; z = z + 1) begin
        coef[z] = 0;
        if (z < 128) hist[z] = 0;
    end

    // ---------------- MAC sequencer ----------------
    reg        busy = 0, pend_commit = 0;
    reg [3:0]  pend_shift = 0;
    reg [6:0]  k = 0, base = 0;
    reg signed [23:0] lat_i, lat_q;           // the input sample, passed through

    reg        rd_v = 0, mul_v = 0, last_rd = 0, last_mul = 0, last_acc = 0;
    reg [47:0] xr;
    reg [31:0] hr;

    always @(posedge clk) begin
        if (commit) begin pend_commit <= 1'b1; pend_shift <= commit_shift; end
        rd_v    <= 1'b0;
        last_rd <= 1'b0;
        if (rst) begin
            busy <= 1'b0;
        end else if (in_valid && !busy) begin
            hist[wp] <= {in_i, in_q};
            lat_i <= in_i;
            lat_q <= in_q;
            base  <= wp;
            wp    <= wp + 1'b1;
            k     <= 0;
            busy  <= 1'b1;
            if (pend_commit) begin         // between samples: safe to swap
                bank        <= ~bank;
                shift       <= pend_shift;
                pend_commit <= 1'b0;
            end
        end else if (busy) begin
            // synchronous reads: data one clock later
            xr      <= hist[base - k];
            hr      <= coef[{bank, k}];
            rd_v    <= 1'b1;
            last_rd <= (k == NT - 1);
            if (k == NT - 1) busy <= 1'b0;
            k <= k + 1'b1;
        end
    end

    // products (registered), then accumulate
    wire signed [23:0] x_i = xr[47:24], x_q = xr[23:0];
    wire signed [15:0] h_r = hr[31:16], h_i = hr[15:0];
    reg  signed [39:0] p_rr, p_ii, p_ri, p_ir;
    always @(posedge clk) begin
        mul_v    <= rd_v;
        last_mul <= last_rd;
        p_rr <= x_i * h_r;
        p_ii <= x_q * h_i;
        p_ri <= x_i * h_i;
        p_ir <= x_q * h_r;
    end

    reg signed [47:0] acc_i = 0, acc_q = 0;
    reg               first = 1'b1;
    always @(posedge clk) begin
        last_acc <= 1'b0;
        if (mul_v) begin
            acc_i    <= (first ? 48'sd0 : acc_i) + (p_rr - p_ii);
            acc_q    <= (first ? 48'sd0 : acc_q) + (p_ri + p_ir);
            first    <= last_mul;
            last_acc <= last_mul;
        end
    end

    // scale and saturate
    function [23:0] sat24(input signed [47:0] v);
        begin
            if (v > 48'sd8388607)        sat24 = 24'h7FFFFF;
            else if (v < -48'sd8388608)  sat24 = 24'h800000;
            else                         sat24 = v[23:0];
        end
    endfunction
    wire signed [47:0] sh_i = acc_i >>> (5'd15 + shift);
    wire signed [47:0] sh_q = acc_q >>> (5'd15 + shift);

    always @(posedge clk) begin
        out_valid <= last_acc & ~rst;
        if (last_acc) out_word <= {lat_i, lat_q, sat24(sh_i), sat24(sh_q)};
    end
endmodule
