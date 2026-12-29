// NCO + complex mixer: I + jQ = x * exp(-j*2*pi*f_nco*t), 18-bit, full scale 2^16.
//   f_nco = freq_word * fs / 2^32 (fs = ADC clock, 61.44 MHz)
// The decimators (CIC) are instantiated by the top level: one mixer feeds the
// panorama, another the receive channel.
module nco_mixer (
    input  wire               clk,
    input  wire               rst,
    input  wire signed [11:0] x,          // ADC sample, signed
    input  wire [31:0]        freq_word,
    input  wire               dither_en,
    input  wire [31:0]        lfsr_seed,
    output reg  signed [17:0] m_i,
    output reg  signed [17:0] m_q
);
    // ---------------- NCO ----------------
    reg [31:0] phase;
    reg [31:0] lfsr;
    reg [11:0] addr;
    always @(posedge clk) begin
        if (rst) begin
            phase <= 32'd0;
            lfsr  <= lfsr_seed;
        end else begin
            phase <= phase + freq_word;
            lfsr  <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
        end
        // phase dither spreads the phase truncation spurs into the noise floor
        addr <= (phase + (dither_en ? {12'd0, lfsr[19:0]} : 32'd0)) >> 20;
    end

    wire signed [15:0] lo_sin, lo_cos;
    sine_rom rom (
        .clk   (clk),
        .addr_a(addr),
        .addr_b(addr + 12'd1024),   // cos = sin(phase + 90 deg)
        .data_a(lo_sin),
        .data_b(lo_cos)
    );

    // match the ADC sample path to the 2-cycle NCO latency (addr reg + ROM reg)
    reg signed [11:0] x_d1, x_d2;
    always @(posedge clk) begin
        x_d1 <= x;
        x_d2 <= x_d1;
    end

    // ---------------- mixer ----------------
    reg signed [27:0] p_i, p_q;
    always @(posedge clk) begin
        p_i <= x_d2 * lo_cos;
        p_q <= x_d2 * lo_sin;
        // round, don't truncate: truncation is a -0.5 LSB bias, i.e. a DC
        // spike in the middle of the panorama (about -102 dBFS)
        m_i <=   (p_i + 28'sd512) >>> 10;
        m_q <= -((p_q + 28'sd512) >>> 10);
    end
endmodule
