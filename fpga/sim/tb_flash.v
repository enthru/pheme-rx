// Testbench: the configuration flash bridge (register 0x7F).
//   - before it is switched on, link traffic never selects the flash
//   - switched on: a JEDEC ID read (0x9F) reaches the flash model and its answer
//     comes back on IO1; a command that is also a slave read (0x20 = sector erase)
//     does not make the slave drive the bus; ordinary register writes are ignored
//   - switched off: the status word reads again (version 8)
`timescale 1ps/1ps
module tb_flash;
    reg clk27 = 0;
    always #18518 clk27 = ~clk27;
    reg adc_clk = 0;
    always #8138 adc_clk = ~adc_clk;

    reg         sck = 0, cs_n = 1;
    reg  [3:0]  io_drv = 4'h0;
    reg         io_en  = 0;
    wire [3:0]  spi_io;
    wire        drdy;
    wire [4:0]  led_n;
    wire        f_clk, f_cs_n, f_mosi;
    reg         f_miso = 1'bz;

    assign spi_io = io_en ? io_drv : 4'bzzzz;
    pullup(spi_io[0]); pullup(spi_io[1]); pullup(spi_io[2]); pullup(spi_io[3]);

    sdr_top dut (
        .clk27(clk27), .clk_ext(adc_clk), .pa_en(), .adc_d(12'h800), .adc_otr(1'b0),
        .spi_sck(sck), .spi_cs_n(cs_n), .spi_io(spi_io), .drdy(drdy), .led_n(led_n),
        .flash_clk(f_clk), .flash_cs_n(f_cs_n), .flash_mosi(f_mosi), .flash_miso(f_miso)
    );

    // ---- flash model: 0x9F -> EF 40 17, shifts out on the falling edge ----
    integer fbits = 0, fsel = 0;
    reg [7:0]  fcmd = 0;
    reg [23:0] fout = 0;
    always @(negedge f_cs_n) begin fbits = 0; fsel = fsel + 1; end
    always @(posedge f_cs_n) f_miso = 1'bz;
    always @(posedge f_clk) if (!f_cs_n) begin
        if (fbits < 8) fcmd = {fcmd[6:0], f_mosi};
        fbits = fbits + 1;
        if (fbits == 8 && fcmd == 8'h9F) fout = 24'hEF4017;
    end
    always @(negedge f_clk) if (!f_cs_n && fbits >= 8) begin
        f_miso = (fcmd == 8'h9F) ? fout[23] : 1'b0;
        fout = {fout[22:0], 1'b0};
    end

    localparam HALF = 50000;
    task bit_out(input b);
        begin io_drv[0] = b; #HALF; sck = 1; #HALF; sck = 0; end
    endtask
    task write_reg(input [6:0] a, input [31:0] d);
        integer i;
        begin
            cs_n = 0; #HALF; io_en = 1;
            for (i = 7; i >= 0; i = i - 1) bit_out((8'h80 | a) >> i);
            for (i = 31; i >= 0; i = i - 1) bit_out(d[i]);
            io_en = 0; #HALF; cs_n = 1; #(10*HALF);
        end
    endtask
    // 1-bit command, then n bits read on IO1 (sampled on the rising edge, like the ESP32)
    reg [31:0] rx;
    reg        drove;
    task flash_cmd(input [7:0] c, input integer n);
        integer i;
        begin
            rx = 0; drove = 0;
            cs_n = 0; #HALF; io_en = 1; io_drv = 4'b0000;
            for (i = 7; i >= 0; i = i - 1) bit_out(c[i]);
            io_en = 0;
            for (i = 0; i < n; i = i + 1) begin
                #HALF; sck = 1; rx = {rx[30:0], spi_io[1]};
                if (spi_io[0] !== 1'b1 || spi_io[2] !== 1'b1 || spi_io[3] !== 1'b1) drove = 1;
                #HALF; sck = 0;
            end
            #HALF; cs_n = 1; #(10*HALF);
        end
    endtask
    reg [47:0] st;
    task read_status;
        integer k;
        begin
            cs_n = 0; #HALF; io_en = 1;
            for (k = 7; k >= 0; k = k - 1) bit_out(8'h10 >> k);
            io_en = 0;
            for (k = 0; k < 8; k = k + 1) begin #HALF; sck = 1; #HALF; sck = 0; end
            for (k = 0; k < 12; k = k + 1) begin #HALF; sck = 1; st = {st[43:0], spi_io}; #HALF; sck = 0; end
            #HALF; cs_n = 1; #(10*HALF);
        end
    endtask

    integer errors = 0;
    initial begin
        #1000000;
        read_status;
        if (st[47:40] !== 8'hA5 || st[39:32] !== 8'h08) begin $display("FAIL status before: %h", st); errors = errors + 1; end
        flash_cmd(8'h9F, 24);
        write_reg(7'h7F, 32'h12345678);              // wrong magic: stays off
        flash_cmd(8'h9F, 24);
        if (fsel != 0) begin $display("FAIL flash selected while off (%0d)", fsel); errors = errors + 1; end

        write_reg(7'h7F, 32'h464C5348);
        write_reg(7'h7F, 32'h464C5348);              // the flash sees 0xFF + data: harmless
        fsel = 0;
        flash_cmd(8'h9F, 24);
        if (fsel != 1 || rx[23:0] !== 24'hEF4017) begin $display("FAIL JEDEC ID %h (sel %0d)", rx[23:0], fsel); errors = errors + 1; end
        flash_cmd(8'h20, 32);                        // = slave panorama read
        if (drove) begin $display("FAIL slave drove the bus in bridge mode"); errors = errors + 1; end
        write_reg(7'h05, 32'h3);                     // ignored while bridged
        if (dut.zoom !== 3'd1) begin $display("FAIL register write while bridged"); errors = errors + 1; end

        write_reg(7'h7F, 32'h0);
        fsel = 0;
        read_status;
        if (st[47:40] !== 8'hA5 || st[39:32] !== 8'h08) begin $display("FAIL status after: %h", st); errors = errors + 1; end
        if (fsel != 0) begin $display("FAIL flash selected after switching off"); errors = errors + 1; end
        write_reg(7'h05, 32'h3);
        if (dut.zoom !== 3'd3) begin $display("FAIL register write after switching off"); errors = errors + 1; end

        if (errors == 0) $display("flash bridge: OK");
        else             $display("flash bridge: %0d errors", errors);
        $finish;
    end
endmodule
