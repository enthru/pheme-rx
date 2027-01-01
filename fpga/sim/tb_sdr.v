// Testbench: AD9226 model feeding a tone, ESP32-like quad-SPI master reading I/Q.
`timescale 1ps/1ps
module tb_sdr;
    real FS      = 61.44e6;
    real F_NCO   = 7.100e6;
    real F_TONE  = 7.112e6;       // expect +12 kHz in the baseband
    real AMP     = 1500.0;        // ADC codes

    reg clk27 = 0;
    always #18518 clk27 = ~clk27;
    reg adc_clk = 0;               // external 61.44 MHz oscillator
    always #8138 adc_clk = ~adc_clk;

    reg  [11:0] adc_d = 12'h800;
    reg         adc_otr = 0;
    reg         sck = 0, cs_n = 1;
    reg  [3:0]  io_drv = 4'h0;
    reg         io_en  = 0;
    wire [3:0]  spi_io;
    wire        drdy;
    wire [4:0]  led_n;

    assign spi_io = io_en ? io_drv : 4'bzzzz;
    pullup(spi_io[0]); pullup(spi_io[1]); pullup(spi_io[2]); pullup(spi_io[3]);

    sdr_top #(.LVL_BITS(14)) dut (
        .clk27(clk27), .clk_ext(adc_clk), .pa_en(), .adc_d(adc_d), .adc_otr(adc_otr),
        .spi_sck(sck), .spi_cs_n(cs_n), .spi_io(spi_io), .drdy(drdy), .led_n(led_n),
        .flash_clk(), .flash_cs_n(), .flash_mosi(), .flash_miso(1'b1)
    );

    // ---- AD9226 model: samples on rising adc_clk, outputs offset binary ~4 ns later ----
    // +imp=1: impulses (6 samples, near full scale, ringing sign) once per ms
    // +step=1: the tone jumps from AMP to 1500 codes after 1 ms (the blanker must not
    // keep blanking a signal that simply got stronger)
    // +fm_dev=D +fm_hz=F: the tone frequency modulated by a sine of F Hz, deviation D Hz
    integer n = 0, imp_en = 0, step_en = 0, fm_dev = 0, fm_hz = 1000;
    real v;
    always @(posedge adc_clk) begin
        v = 2048.0 + ((step_en && n > 61440) ? 1500.0 : AMP) * $sin(2.0 * 3.14159265358979 * F_TONE * n / FS
            + (1.0 * fm_dev / fm_hz) * $sin(2.0 * 3.14159265358979 * fm_hz * n / FS));
        if (imp_en && (n % 61440) >= 30000 && (n % 61440) < 30010)
            v = v + 1800.0;
        if (v < 0) v = 0;
        if (v > 4095) v = 4095;
        n = n + 1;
        adc_d <= #4000 $rtoi(v);
    end

    // ---- SPI master @ 10 MHz, mode 0 ----
    localparam HALF = 50000;
    task spi_bit_out(input b);
        begin
            io_drv[0] = b; #HALF; sck = 1; #HALF; sck = 0;
        end
    endtask

    task spi_cmd(input [7:0] c);
        integer i;
        begin
            io_en = 1;
            for (i = 7; i >= 0; i = i - 1) spi_bit_out(c[i]);
        end
    endtask

    task write_reg(input [6:0] a, input [31:0] d);
        integer i;
        begin
            cs_n = 0; #HALF;
            spi_cmd({1'b1, a});
            for (i = 31; i >= 0; i = i - 1) spi_bit_out(d[i]);
            io_en = 0; #HALF; cs_n = 1; #(4*HALF);
        end
    endtask

    reg [95:0] word;
    task read_words(input [7:0] c, input integer nwords, input integer fd);
        integer w, k, nn;
        begin
            nn = (c == 8'h21) ? 24 : 12;
            cs_n = 0; #HALF;
            spi_cmd(c);
            io_en = 0;
            for (k = 0; k < 8; k = k + 1) begin #HALF; sck = 1; #HALF; sck = 0; end
            for (w = 0; w < nwords; w = w + 1) begin
                for (k = 0; k < nn; k = k + 1) begin
                    #HALF; sck = 1; word = {word[91:0], spi_io}; #HALF; sck = 0;
                end
                if (fd != 0 && nn == 24)
                    $fdisplay(fd, "%0d %0d %0d %0d", $signed(word[95:72]), $signed(word[71:48]),
                              $signed(word[47:24]), $signed(word[23:0]));
                else if (fd != 0)
                    $fdisplay(fd, "%0d %0d", $signed(word[47:24]), $signed(word[23:0]));
            end
            #HALF; cs_n = 1; #(4*HALF);
        end
    endtask

    // channel FIR taps: 0x06 address 0, one burst of 127 words to 0x07, commit
    reg [31:0] taps [0:126];
    task load_taps(input [3:0] sh);
        integer i, k;
        begin
            write_reg(7'h06, 32'h0);
            cs_n = 0; #HALF;
            spi_cmd(8'h87);
            for (i = 0; i < 127; i = i + 1)
                for (k = 31; k >= 0; k = k - 1) spi_bit_out(taps[i][k]);
            io_en = 0; #HALF; cs_n = 1; #(4*HALF);
            write_reg(7'h06, {16'h0, 1'b1, 3'b0, sh, 8'h0});
        end
    endtask

    function [31:0] fword(input real f);
        fword = $rtoi(f / FS * 4294967296.0 + 0.5);
    endfunction

    // +ch_hz=F: read the receive channel (NCO at F, 48 kS/s) instead of the panorama
    // +wfm=1: channel in WFM mode (CH_MODE register)
    // +zoom=k: ZOOM register, panorama decimation 128 << k (default 1: 240 kS/s)
    integer fd, blk, tone_hz, test_hz, ch_hz, zoom, nblk, fir_sh, amp, nb_thr, nb_hold, wfm;
    initial begin
        if ($value$plusargs("tone_hz=%d", tone_hz)) F_TONE = tone_hz;
        if ($value$plusargs("amp=%d", amp)) AMP = amp;
        if (!$value$plusargs("imp=%d", imp_en)) imp_en = 0;
        if (!$value$plusargs("step=%d", step_en)) step_en = 0;
        if (!$value$plusargs("test_hz=%d", test_hz)) test_hz = 0;
        if (!$value$plusargs("ch_hz=%d", ch_hz)) ch_hz = 0;
        if (!$value$plusargs("zoom=%d", zoom)) zoom = -1;
        if (!$value$plusargs("wfm=%d", wfm)) wfm = 0;
        if (!$value$plusargs("fm_dev=%d", fm_dev)) fm_dev = 0;
        if (!$value$plusargs("fm_hz=%d", fm_hz)) fm_hz = 1000;
        fd = $fopen("iq_out.txt", "w");
        #1000000;
        write_reg(7'h01, fword(F_NCO));
        if (ch_hz != 0) write_reg(7'h04, fword(ch_hz));
        if (wfm != 0) write_reg(7'h0A, 32'h1);
        if (!$value$plusargs("hold=%d", nb_hold)) nb_hold = 48;
        if ($value$plusargs("nb=%d", nb_thr)) write_reg(7'h08, {16'h0, nb_hold[7:0], 3'b0, nb_thr[4:0]});
        if ($value$plusargs("fir_sh=%d", fir_sh)) begin
            $readmemh("taps.hex", taps);
            load_taps(fir_sh);
        end
        if (zoom >= 0) write_reg(7'h05, zoom);
        if (test_hz != 0) begin
            write_reg(7'h03, fword(test_hz));
            write_reg(7'h02, 32'h0000_008A);      // internal test tone + dither + clear flags
        end else
            write_reg(7'h02, 32'h0000_0088);      // dither on + clear flags
        read_words(8'h10, 1, 0);
        $display("status: %h", word);
        if (word[47:40] !== 8'hA5) begin $display("FAIL: bad magic"); $finish; end
        if (ch_hz != 0) begin
            // channel: DRDY at 64 words; drop the first blocks (CIC and FIR settling)
            for (blk = 0; blk < 7; blk = blk + 1) begin
                wait (drdy == 1);
                #(20*HALF);
                read_words(8'h21, 64, (blk > 2) ? fd : 0);
            end
        end else begin
            // panorama: poll the level in the status word
            for (blk = 0; blk < 3; blk = blk + 1) begin
                word = 0;
                while (word[27:16] < 256) begin
                    #(2000*HALF);
                    read_words(8'h10, 1, 0);
                end
                read_words(8'h20, 256, (blk > 0) ? fd : 0);   // drop first block (CIC settling)
            end
        end
        read_words(8'h31, 1, 0);
        $display("blanker: %0d impulses, %0d samples", word[47:24], word[23:0]);
        read_words(8'h10, 1, 0);
        $display("status after: %h  level=%0d flags=%b", word, word[27:16], word[15:8]);
        // ADC level: 2^14-sample windows here; two windows later, peak and clip count
        // (impulses come once per ms: look at windows until one holds an impulse)
        read_words(8'h32, 1, 0);
        #700000000;
        read_words(8'h32, 1, 0);
        for (blk = 0; blk < 8 && imp_en != 0 && word[31:20] < 1800; blk = blk + 1) begin
            #270000000;
            read_words(8'h32, 1, 0);
        end
        $display("level: magic %h seq %0d peak %0d clip %0d", word[47:40], word[39:32], word[31:20], word[19:0]);
        if (word[47:40] !== 8'h5A) $display("level: FAIL magic");
        else if (imp_en != 0 && (word[31:20] < 1815 || word[31:20] > 1825)) $display("level: FAIL impulse peak");   // AMP + 1800
        else if (imp_en == 0 && AMP > 2047 && (word[31:20] < 2047 || word[19:0] < 1000)) $display("level: FAIL clip");
        else if (imp_en == 0 && AMP <= 2047 && (word[31:20] < AMP - 3 || word[31:20] > AMP + 3 || word[19:0] != 0)) $display("level: FAIL peak");
        else $display("levels: OK");
        $fclose(fd);
        $finish;
    end

    initial begin
        #100000000000;
        $display("FAIL: timeout");
        $finish;
    end
endmodule
