// Wideband impulse noise blanker on the raw ADC stream (61.44 MS/s), ahead of both
// mixers: it cleans the receive channel and the panorama at once, and works where an
// impulse is still a few ADC samples long (after the CIC it is smeared over ~5
// channel samples).
//
//   detector: |x - dc| > thr * mean|x - dc|      (mean: ~17 us, frozen while blanking)
//   gate:     the output is delayed by D samples, so it closes ~5 samples (80 ns)
//             before the first sample over the threshold and stays closed for `hold`
//             samples after the last one; 8-sample linear ramps at both ends
//   abort:    a "pulse" longer than MAXLEN samples (33 us) is a signal change, not an
//             impulse: open the gate and ignore the detector for HOLDOFF samples while
//             the mean follows the new level
//
// The whole HF band arrives here, so the threshold is against the sum of all signals
// (crest factor of a noise-like sum ~4-5): thr 8 is about 6.4 sigma.
module nb_wide (
    input  wire               clk,
    input  wire               rst,
    input  wire signed [11:0] x,
    input  wire [4:0]         thr,        // 0 = off
    input  wire [7:0]         hold,
    output reg  signed [11:0] y,
    output reg  [23:0]        events = 0, // impulses (gate closings)
    output reg  [23:0]        blanked = 0 // samples with the gate not fully open
);
    localparam D = 16, MAXLEN = 2047, HOLDOFF = 8191;

    // ---------------- delay line ----------------
    reg signed [11:0] dl [0:D-1];
    integer i;
    always @(posedge clk) begin
        dl[0] <= x;
        for (i = 1; i < D; i = i + 1) dl[i] <= dl[i-1];
    end

    // ---------------- detector ----------------
    reg signed [27:0] dc_acc = 0;                 // DC, ~1 ms
    wire signed [11:0] dc = dc_acc[27:16];
    reg signed [12:0] xd = 0;
    reg [12:0] ax = 0;
    always @(posedge clk) begin
        if (rst) dc_acc <= 0;
        else     dc_acc <= dc_acc + $signed({{16{x[11]}}, x}) - (dc_acc >>> 16);
        xd <= x - dc;
        ax <= xd[12] ? -xd : xd;
    end

    reg [22:0] m_acc = 0;                         // mean |x - dc|, 10 fraction bits
    wire [16:0] mq = m_acc[22:6];                 // 4 fraction bits
    reg  [21:0] lim = 0;                          // changes slowly: registered
    always @(posedge clk) lim <= mq * thr;
    wire [16:0] ax16 = {ax, 4'd0};
    reg  [8:0]  cnt = 0;                          // gate closed while non-zero
    reg  [10:0] run = 0;
    reg  [12:0] holdoff = 0;
    reg  [3:0]  g = 4'd8;                         // gate gain 0..8
    wire over = (thr != 0) && (holdoff == 0) && ({5'd0, ax16} > lim);
    wire closed = (cnt != 0);

    always @(posedge clk) begin
        if (rst) begin
            cnt <= 0; run <= 0; holdoff <= HOLDOFF; g <= 4'd8; m_acc <= 0;   // learn the mean first
        end else begin
            if (!closed || holdoff != 0)
                m_acc <= m_acc + {10'd0, ax} - (m_acc >> 10);
            if (holdoff != 0) holdoff <= holdoff - 1'b1;

            if (closed && run == MAXLEN) begin    // not an impulse
                cnt     <= 0;
                run     <= 0;
                holdoff <= HOLDOFF;
            end else if (over) begin
                if (!closed) events <= events + 1'b1;
                cnt <= D + hold;
                run <= closed ? run + 1'b1 : 11'd0;
            end else if (closed) begin
                cnt <= cnt - 1'b1;
                run <= run + 1'b1;
            end

            if (closed) g <= (g != 0) ? g - 1'b1 : 4'd0;
            else        g <= (g != 8) ? g + 1'b1 : 4'd8;
            if (g != 8) blanked <= blanked + 1'b1;
        end
    end

    // ---------------- output: delayed sample times the gate ----------------
    wire signed [16:0] prod = dl[D-1] * $signed({1'b0, g});
    always @(posedge clk) y <= prod >>> 3;
endmodule
