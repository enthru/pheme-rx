// 4096 x 16 full-wave sine ROM with two synchronous read ports (maps to BSRAM).
module sine_rom (
    input  wire               clk,
    input  wire [11:0]        addr_a,
    input  wire [11:0]        addr_b,
    output reg  signed [15:0] data_a,
    output reg  signed [15:0] data_b
);
    reg [15:0] mem [0:4095];
    initial begin
`include "sine_rom_init.vh"
    end

    always @(posedge clk) begin
        data_a <= mem[addr_a];
        data_b <= mem[addr_b];
    end
endmodule
