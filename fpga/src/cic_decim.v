// N-stage CIC decimator, differential delay M = 1.
// Integrators run at the input rate, combs run once per R input samples (R2 while
// alt is high: a second, smaller rate; the gain changes with it).
// OW must be >= IW + N*ceil(log2(R)) bits (two's complement wraparound is fine).
module cic_decim #(
    parameter IW = 18,
    parameter OW = 59,
    parameter N  = 5,
    parameter R  = 270,
    parameter R2 = R
) (
    input  wire                 clk,
    input  wire                 rst,
    input  wire                 alt,
    input  wire signed [IW-1:0] din,
    output wire signed [OW-1:0] dout,
    output reg                  valid
);
    // decimation counter
    reg [$clog2(R)-1:0] cnt;
    reg                 strobe;
    wire [$clog2(R)-1:0] last = alt ? R2 - 1 : R - 1;
    always @(posedge clk) begin
        if (rst) begin
            cnt    <= 0;
            strobe <= 1'b0;
        end else begin
            strobe <= (cnt >= last);
            cnt    <= (cnt >= last) ? 0 : cnt + 1'b1;
        end
    end

    always @(posedge clk) valid <= strobe & ~rst;

    wire signed [OW-1:0] istage [0:N];
    wire signed [OW-1:0] cstage [0:N];
    assign istage[0] = {{(OW-IW){din[IW-1]}}, din};

    genvar g;
    generate
        for (g = 0; g < N; g = g + 1) begin : integ
            reg signed [OW-1:0] acc;
            always @(posedge clk)
                if (rst) acc <= 0;
                else     acc <= acc + istage[g];
            assign istage[g+1] = acc;
        end

        // comb section: sample the last integrator once per R clocks
        reg signed [OW-1:0] dec;
        always @(posedge clk)
            if (rst)         dec <= 0;
            else if (strobe) dec <= istage[N];
        assign cstage[0] = dec;

        for (g = 0; g < N; g = g + 1) begin : comb
            reg signed [OW-1:0] dly, y;
            always @(posedge clk)
                if (rst) begin
                    dly <= 0;
                    y   <= 0;
                end else if (strobe) begin
                    dly <= cstage[g];
                    y   <= cstage[g] - dly;
                end
            assign cstage[g+1] = y;
        end
    endgenerate

    assign dout = cstage[N];
endmodule
