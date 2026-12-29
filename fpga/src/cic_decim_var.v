// N=5 CIC decimator with R = 64 << rsel (64, 128, 256, 512, 1024), M = 1, for the
// panorama zoom (a decimate-by-2 compensating FIR follows). The output is scaled
// back to the same full scale for every R: gain R^5 = 2^(30 + 5*rsel), so the
// 24-bit output is a slice moving by 5 bits.
//   input full scale 2^16 (18-bit mixer output) -> output full scale 2^23
// After rsel changes the first few outputs are garbage (the combs hold samples
// of the old rate); the ESP32 drops them.
module cic_decim_var #(
    parameter IW = 18
) (
    input  wire                 clk,
    input  wire                 rst,
    input  wire [2:0]           rsel,
    input  wire signed [IW-1:0] din,
    output reg  signed [23:0]   dout,
    output reg                  valid
);
    localparam N  = 5;
    localparam OW = IW + 5 * 10;     // R up to 1024 = 2^10

    reg [9:0]  cnt;
    reg        strobe;
    wire [9:0]  rlast = (10'd64 << rsel) - 1'b1;
    always @(posedge clk) begin
        if (rst) begin
            cnt    <= 0;
            strobe <= 1'b0;
        end else begin
            strobe <= (cnt >= rlast);
            cnt    <= (cnt >= rlast) ? 10'd0 : cnt + 1'b1;
        end
    end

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

    // the combs update on the strobe; take the result one clock later
    reg strobe_d;
    wire signed [OW-1:0] c = cstage[N];
    always @(posedge clk) begin
        strobe_d <= strobe & ~rst;
        valid    <= strobe_d;
        if (strobe_d)
            case (rsel)
                3'd0: dout <= c[46:23];
                3'd1: dout <= c[51:28];
                3'd2: dout <= c[56:33];
                3'd3: dout <= c[61:38];
                default: dout <= c[66:43];
            endcase
    end
endmodule
