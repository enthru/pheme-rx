// Dual-clock FIFO with gray-coded pointers.
// Write side: posedge wclk.  Read side: NEGEDGE rclk (the SPI slave shifts data
// out on the falling edge of SCK). Read data is first-word-fall-through:
// rdata always shows the oldest word, ren pops it.
// Pointers are never reset: both start from 0 after configuration.
module async_fifo #(
    parameter W  = 48,
    parameter AW = 11
) (
    input  wire          wclk,
    input  wire          wen,
    input  wire [W-1:0]  wdata,
    output wire          wfull,
    output wire [AW:0]   wlevel,

    input  wire          rclk,
    input  wire          ren,
    output reg  [W-1:0]  rdata,
    output wire          rempty,
    output wire [AW:0]   rlevel
);
    function [AW:0] bin2gray(input [AW:0] b);
        bin2gray = b ^ (b >> 1);
    endfunction

    function [AW:0] gray2bin(input [AW:0] g);
        integer i;
        begin
            gray2bin[AW] = g[AW];
            for (i = AW - 1; i >= 0; i = i - 1)
                gray2bin[i] = gray2bin[i+1] ^ g[i];
        end
    endfunction

    reg [W-1:0] mem [0:(1<<AW)-1];

    // ---------------- write domain ----------------
    reg [AW:0] wbin  = 0, wgray = 0;
    reg [AW:0] rgray_w1 = 0, rgray_w2 = 0;
    reg [AW:0] rgray = 0;

    always @(posedge wclk) begin
        rgray_w1 <= rgray;
        rgray_w2 <= rgray_w1;
    end

    assign wlevel = wbin - gray2bin(rgray_w2);
    assign wfull  = wlevel[AW];

    always @(posedge wclk) begin
        if (wen && !wfull) begin
            mem[wbin[AW-1:0]] <= wdata;
            wbin  <= wbin + 1'b1;
            wgray <= bin2gray(wbin + 1'b1);
        end
    end

    // ---------------- read domain (falling edge) ----------------
    reg [AW:0] rbin = 0;
    reg [AW:0] wgray_r1 = 0, wgray_r2 = 0;

    always @(negedge rclk) begin
        wgray_r1 <= wgray;
        wgray_r2 <= wgray_r1;
    end

    assign rlevel = gray2bin(wgray_r2) - rbin;
    assign rempty = (rlevel == 0);

    wire [AW:0] rbin_next = rbin + {{AW{1'b0}}, (ren && !rempty)};

    always @(negedge rclk) begin
        rbin  <= rbin_next;
        rgray <= bin2gray(rbin_next);
        rdata <= mem[rbin_next[AW-1:0]];
    end
endmodule
