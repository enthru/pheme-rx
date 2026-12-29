// WFM demodulator: the channel FIR's output at 240 kS/s -> mono audio (MPX low-passed
// to 15 kHz) at 48 kS/s, plus the carrier magnitude for the S-meter and squelch, and
// the RDS subcarrier mixed down from 57 kHz (complex, through the same low-pass).
//
//   phase = atan2(q, i)   CORDIC, vectoring mode, one iteration per clock, no multiplier
//   d     = phase - previous phase   (18 bit, wraps: 2^18 = 2 pi, so +-2^17 = +-pi;
//                                     75 kHz deviation = 0.625 pi)
//   audio = low-pass FIR (63 taps, wfm_coef.vh from tools/gen_wfm.py), every 5th sample
//
// A sample takes ~25 clocks (CORDIC, RDS mixer), every 5th one ~195 more (the FIR,
// three passes of 63 taps): below the 256 clocks between two samples. Two 18x18
// multipliers (RDS mixer, FIR).
// Output: audio = d * 2^6 low-passed (24-bit full scale = +-pi per sample), mag = the
// CORDIC magnitude / 2 (the CORDIC gain 1.6468 included), rds = d * exp(-j w57 n) * 2^6
// low-passed (same scale).
module fm_demod #(
    parameter NT = 63
) (
    input  wire               clk,
    input  wire               rst,
    input  wire               in_valid,
    input  wire signed [23:0] in_i,
    input  wire signed [23:0] in_q,
    output reg                out_valid,
    output reg  signed [23:0] out_audio,
    output reg  signed [23:0] out_mag,
    output reg  signed [23:0] out_rds_i,
    output reg  signed [23:0] out_rds_q
);
    localparam NIT = 16;

    // atan(2^-i) in units of 2 pi / 2^18
    function [17:0] atan_tab(input [4:0] i);
        case (i)
            5'd0:  atan_tab = 18'd32768;
            5'd1:  atan_tab = 18'd19344;
            5'd2:  atan_tab = 18'd10221;
            5'd3:  atan_tab = 18'd5188;
            5'd4:  atan_tab = 18'd2604;
            5'd5:  atan_tab = 18'd1303;
            5'd6:  atan_tab = 18'd652;
            5'd7:  atan_tab = 18'd326;
            5'd8:  atan_tab = 18'd163;
            5'd9:  atan_tab = 18'd81;
            5'd10: atan_tab = 18'd41;
            5'd11: atan_tab = 18'd20;
            5'd12: atan_tab = 18'd10;
            5'd13: atan_tab = 18'd5;
            5'd14: atan_tab = 18'd3;
            default: atan_tab = 18'd1;
        endcase
    endfunction

    // ---------------- CORDIC ----------------
    reg signed [25:0] cx = 0, cy = 0;
    reg        [17:0] cz = 0, zprev = 0;
    reg        [4:0]  it = 0;
    reg               crun = 0, cdone = 0;
    wire signed [25:0] xs = cx >>> it, ys = cy >>> it;
    always @(posedge clk) begin
        cdone <= 1'b0;
        if (rst) begin
            crun <= 1'b0;
        end else if (in_valid) begin
            // into the right half plane first: the iterations cover +-99 degrees
            if (in_i[23]) begin
                cx <= -{{2{in_i[23]}}, in_i};
                cy <= -{{2{in_q[23]}}, in_q};
                cz <= 18'h20000;              // pi
            end else begin
                cx <= {{2{in_i[23]}}, in_i};
                cy <= {{2{in_q[23]}}, in_q};
                cz <= 18'd0;
            end
            it   <= 0;
            crun <= 1'b1;
        end else if (crun) begin
            if (cy[25]) begin                 // below the axis: rotate up
                cx <= cx - ys;
                cy <= cy + xs;
                cz <= cz - atan_tab(it);
            end else begin
                cx <= cx + ys;
                cy <= cy - xs;
                cz <= cz + atan_tab(it);
            end
            it <= it + 1'b1;
            if (it == NIT - 1) begin
                crun  <= 1'b0;
                cdone <= 1'b1;
            end
        end
    end

    // ---------------- discriminator ----------------
    reg signed [17:0] d = 0;
    reg               d_valid = 0;
    reg signed [25:0] mag = 0;
    always @(posedge clk) begin
        d_valid <= cdone;
        if (cdone) begin
            d     <= cz - zprev;               // wraps around +-pi by itself
            zprev <= cz;
            mag   <= cx;
        end
    end

    // ---------------- RDS: the discriminator mixed down from 57 kHz ----------------
    // r = d * exp(-j 2 pi 57/240 n): 57 / 240 = 19 / 80, so an 80-entry cosine table,
    // stepping 19 entries per sample (sin = 60 entries on). One multiplier, I then Q;
    // the products keep the scale of d.
    reg signed [17:0] nco_tab [0:79];
    `include "rds_nco.vh"
    reg [6:0]  nidx = 0;
    wire [6:0] nidx_s = (nidx >= 7'd20) ? nidx - 7'd20 : nidx + 7'd60;
    reg signed [17:0] dl = 0, nc = 0, ns = 0;
    reg signed [35:0] mp;
    reg [1:0]  mst = 0;
    reg        w_valid = 0;                    // all three histories written

    // ---------------- low-pass FIR, decimating by 5: audio, RDS I, RDS Q ----------------
    reg signed [17:0] rom [0:63];
    `include "wfm_coef.vh"

    reg [17:0] hist [0:63], hri [0:63], hrq [0:63];
    reg [5:0]  wp = 0, base = 0, k = 0;
    reg [2:0]  ph = 0;
    reg [1:0]  pass = 0;
    reg        busy = 0;
    integer z;
    initial for (z = 0; z < 64; z = z + 1) begin hist[z] = 0; hri[z] = 0; hrq[z] = 0; end
    reg               rd_v = 0, mul_v = 0, last_rd = 0, last_mul = 0, last_acc = 0, first = 1;
    reg [1:0]         pass_rd = 0, pass_mul = 0, pass_acc = 0;
    reg signed [17:0] xr, hr;
    reg signed [25:0] mag_lat = 0;

    always @(posedge clk) begin
        w_valid <= 1'b0;
        if (rst) begin
            mst <= 0;
        end else if (d_valid) begin
            dl   <= d;
            nc   <= nco_tab[nidx];
            ns   <= nco_tab[nidx_s];
            nidx <= (nidx >= 7'd61) ? nidx - 7'd61 : nidx + 7'd19;
            mst  <= 2'd1;
        end else if (mst == 2'd1) begin
            mp  <= dl * nc;
            mst <= 2'd2;
        end else if (mst == 2'd2) begin
            hri[wp] <= mp[34:17];               // d cos
            mp  <= dl * ns;
            mst <= 2'd3;
        end else if (mst == 2'd3) begin
            hrq[wp] <= -mp[34:17];              // -d sin
            hist[wp] <= dl;
            w_valid <= 1'b1;
            mst <= 2'd0;
        end
    end

    always @(posedge clk) begin
        rd_v    <= 1'b0;
        last_rd <= 1'b0;
        if (rst) begin
            busy <= 1'b0;
            ph   <= 0;
        end else if (w_valid) begin
            wp <= wp + 1'b1;
            ph <= (ph == 3'd4) ? 3'd0 : ph + 1'b1;
            if (ph == 3'd4 && !busy) begin
                base    <= wp;
                k       <= 0;
                pass    <= 0;
                busy    <= 1'b1;
                mag_lat <= mag;
            end
        end else if (busy) begin
            xr      <= pass == 2'd0 ? hist[base - k] : pass == 2'd1 ? hri[base - k] : hrq[base - k];
            hr      <= rom[k];
            rd_v    <= 1'b1;
            pass_rd <= pass;
            last_rd <= (k == NT - 1);
            if (k == NT - 1) begin
                k <= 0;
                if (pass == 2'd2) busy <= 1'b0;
                else pass <= pass + 1'b1;
            end else begin
                k <= k + 1'b1;
            end
        end
    end

    reg signed [35:0] p;
    always @(posedge clk) begin
        mul_v    <= rd_v;
        last_mul <= last_rd;
        pass_mul <= pass_rd;
        p        <= xr * hr;
    end

    reg signed [41:0] acc = 0;
    always @(posedge clk) begin
        last_acc <= 1'b0;
        if (mul_v) begin
            acc      <= (first ? 42'sd0 : acc) + p;
            first    <= last_mul;
            last_acc <= last_mul;
            pass_acc <= pass_mul;
        end
    end

    function signed [23:0] sat24(input signed [41:0] v);
        begin
            if (v > 42'sd8388607)        sat24 = 24'sh7FFFFF;
            else if (v < -42'sd8388608)  sat24 = -24'sd8388608;
            else                         sat24 = v[23:0];
        end
    endfunction

    always @(posedge clk) begin
        out_valid <= last_acc && pass_acc == 2'd2 && !rst;
        if (last_acc)
            case (pass_acc)
                2'd0: begin
                    out_audio <= sat24(acc >>> 11);
                    out_mag   <= sat24({{16{mag_lat[25]}}, mag_lat} >>> 1);
                end
                2'd1: out_rds_i <= sat24(acc >>> 11);
                default: out_rds_q <= sat24(acc >>> 11);
            endcase
    end
endmodule
