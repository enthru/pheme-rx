// Pheme-RX: HF direct-sampling receiver front end for Tang Nano 20K + AD9226.
//
//   external 61.44 MHz oscillator -> AD9226 CLK and FPGA pin 56 (clk)
//   AD9226 (12 bit) -> wideband impulse blanker (nb_wide)
//                   -+-> NCO/mixer (span centre) -> CIC /64<<ZOOM -> compensating
//                    |   FIR /2 -> 480>>ZOOM kS/s -> 4096-word FIFO (panorama, SPI cmd 0x20)
//                    +-> NCO/mixer (tuned freq)  -> CIC /1280 -> 48 kS/s -> channel FIR
//                        (127 complex taps from the ESP32) -> 2048-word FIFO of
//                        {wide, filtered} pairs (receive channel, SPI cmd 0x21, DRDY)
//                        WFM: CIC /256 -> 240 kS/s -> channel FIR -> FM demodulator
//                        -> 48 kS/s audio into the same FIFO
//   complex, 24 bit (panorama full scale 2^23) -> quad SPI slave -> ESP32-S3
//
// Registers (written over SPI, 32 bit):
//   0x01 NCO_FREQ   panorama centre, f = word * 61.44 MHz / 2^32
//   0x02 CTRL       [0] reverse ADC bit order   [1] internal test tone
//                   [2] ADC data is two's complement (default: offset binary)
//                   [3] NCO phase dither        [4] use the ADC OTR input
//                   [5] capture ADC data on the falling clock edge
//                   [6] heartbeat LED off too (the other LEDs are always off)
//                   [7] clear sticky flags (self-clearing)
//   0x03 TEST_FREQ  test tone frequency word (same scale as NCO_FREQ)
//   0x04 CH_FREQ    receive channel NCO (same scale)
//   0x05 ZOOM       [2:0] panorama decimation 128 << n: 480, 240, 120, 60, 30 kS/s (n = 0..4)
//   0x06 FIR_CTRL   channel FIR: [6:0] tap write address (into the shadow bank),
//                   [11:8] shift, [15] commit: swap banks, take the shift
//   0x07 FIR_TAP    {h_re[15:0], h_im[15:0]} at the write address, address + 1;
//                   one SPI transaction may carry any number of taps
//   0x08 NB         wideband blanker: [4:0] threshold (x mean |x|, 0 = off),
//                   [15:8] hold (samples blanked after the last one over it)
//   0x09 RAW_CAP    any write: capture 4096 consecutive raw ADC codes (the pins as
//                   captured, before bit reversal / format conversion), read with
//                   SPI cmd 0x22 as 1024 words of 4 codes (debug)
//   0x0A CH_MODE    [0] WFM: channel CIC /256 -> 240 kS/s -> channel FIR (taps for
//                   +-100 kHz) -> FM demodulator -> 48 kS/s; the channel words carry
//                   {audio, magnitude, RDS I, RDS Q} instead of I/Q
//   0x0B I2C      command word for the I2C master (RF front-end board), see i2c_master.v;
//                 busy / NACK / overflow in the status word
//   0x7F FLASH      0x464C5348 ("FLSH"): connect the SPI link to the configuration
//                   flash (the ESP32 rewrites the bitstream); any other value: back to
//                   normal. While connected only this register is written, the slave
//                   never drives the bus, and the flash sees SCK, CS and IO0, its data
//                   output comes back on IO1 (plain 1-bit SPI, mode 0)
module sdr_top #(
    parameter LVL_BITS = 22         // ADC level window: 2^22 samples = 68 ms (shorter in simulation)
) (
    input  wire        clk27,       // onboard 27 MHz crystal: clock detector, measurement
    input  wire        clk_ext,     // 61.44 MHz from the external oscillator (pin 56)

    output wire        pa_en,       // onboard audio amp enable, kept low
    input  wire [11:0] adc_d,
    input  wire        adc_otr,

    input  wire        spi_sck,
    input  wire        spi_cs_n,
    inout  wire [3:0]  spi_io,
    output reg         drdy,

    // configuration flash (MSPI pins, user I/O after configuration: gowin_pack --mspi_as_gpio)
    output wire        flash_clk,
    output wire        flash_cs_n,
    output wire        flash_mosi,
    input  wire        flash_miso,

    // I2C to the RF front-end board (open drain, pull-ups on that board)
    output wire        i2c_scl,
    inout  wire        i2c_sda,

    output wire [4:0]  led_n        // LED0, LED2..LED5 (active low)
);
    localparam DRDY_LEVEL = 64;       // channel words; must match FPGA_CH_BLOCK on the ESP32

    // ---------------- clock ----------------
    wire clk = clk_ext;

    // Clock detector (27 MHz domain): clk_ok drops if clk_ext stops for ~10 us.
    reg [3:0] cdiv = 0;
    always @(posedge clk) cdiv <= cdiv + 1'b1;
    reg [2:0] cd_s = 0;
    reg [8:0] cd_timer = 0;
    reg       clk_ok = 0;
    always @(posedge clk27) begin
        cd_s <= {cd_s[1:0], cdiv[3]};
        if (cd_s[2] ^ cd_s[1]) begin cd_timer <= 0; clk_ok <= 1'b1; end
        else if (cd_timer != 9'h1FF) cd_timer <= cd_timer + 1'b1;
        else clk_ok <= 1'b0;
    end
    reg [1:0] ok_s = 0;
    always @(posedge clk) ok_s <= {ok_s[0], clk_ok};
    wire pll_lock = ok_s[1];          // reported as "clock OK" in the status flags

    // reset for the first 64 clocks, long enough to flush the sample pipeline
    reg [6:0] rst_cnt = 0;
    always @(posedge clk) if (!rst_cnt[6]) rst_cnt <= rst_cnt + 1'b1;
    wire rst = !rst_cnt[6];

    assign pa_en = 1'b0;

    // ---------------- registers from SPI ----------------
    wire [6:0]  wr_addr;
    wire [31:0] wr_data;
    wire        wr_toggle;

    reg  [2:0]  wr_sync  = 0;
    reg  [31:0] nco_freq = 32'd474937344;   // ~7.166 MHz until the ESP32 sets it
    reg  [31:0] test_freq = 32'd0;
    reg  [31:0] ch_freq  = 32'd474937344;
    reg  [2:0]  zoom     = 3'd1;
    reg  [7:0]  ctrl = 8'h08;
    reg         clear_flags = 1'b0;
    reg  [6:0]  tap_addr = 0;
    reg         tap_we = 1'b0, fir_commit = 1'b0;
    reg  [31:0] tap_data = 0;
    reg  [3:0]  fir_shift = 0;
    reg  [4:0]  nb_thr = 0;
    reg  [7:0]  nb_hold = 8'd48;
    reg         cap_arm = 1'b0;
    reg         wfm = 1'b0;
    reg         flash_br = 1'b0;          // SPI link connected to the flash
    reg         i2c_push = 1'b0;
    reg  [31:0] i2c_word = 0;

    always @(posedge clk) begin
        wr_sync     <= {wr_sync[1:0], wr_toggle};
        clear_flags <= 1'b0;
        fir_commit  <= 1'b0;
        cap_arm     <= 1'b0;
        i2c_push    <= 1'b0;
        if (tap_we) tap_addr <= tap_addr + 1'b1;
        tap_we      <= 1'b0;
        if ((wr_sync[2] ^ wr_sync[1]) && (!flash_br || wr_addr == 7'h7F)) begin
            case (wr_addr)
                7'h01: nco_freq  <= wr_data;
                7'h02: begin
                    ctrl        <= {1'b0, wr_data[6:0]};
                    clear_flags <= wr_data[7];
                end
                7'h03: test_freq <= wr_data;
                7'h04: ch_freq   <= wr_data;
                7'h05: zoom      <= (wr_data[2:0] > 3'd4) ? 3'd4 : wr_data[2:0];
                7'h06: begin
                    tap_addr   <= wr_data[6:0];
                    fir_shift  <= wr_data[11:8];
                    fir_commit <= wr_data[15];
                end
                7'h07: begin
                    tap_data <= wr_data;
                    tap_we   <= 1'b1;
                end
                7'h08: begin
                    nb_thr  <= wr_data[4:0];
                    nb_hold <= wr_data[15:8];
                end
                7'h09: cap_arm <= 1'b1;
                7'h0A: wfm     <= wr_data[0];
                7'h0B: begin
                    i2c_word <= wr_data;
                    i2c_push <= 1'b1;
                end
                7'h7F: flash_br <= (wr_data == 32'h464C5348);
                default: ;
            endcase
        end
    end

    // ---------------- ADC capture ----------------
    // The AD9226 updates its outputs a few ns after the rising clock edge. By
    // default they are captured on the next rising edge; CTRL[5] captures on the
    // falling edge instead (for long wires / clock skew).
    reg [11:0] adc_neg, adc_raw;
    reg        otr_neg, otr_r;
    always @(negedge clk) begin
        adc_neg <= adc_d;
        otr_neg <= adc_otr;
    end
    always @(posedge clk) begin
        adc_raw <= ctrl[5] ? adc_neg : adc_d;
        otr_r   <= (ctrl[5] ? otr_neg : adc_otr) & ctrl[4];
    end

    wire [11:0] adc_rev;
    genvar b;
    generate
        for (b = 0; b < 12; b = b + 1) begin : rev
            assign adc_rev[b] = adc_raw[11 - b];
        end
    endgenerate

    reg signed [11:0] adc_s;
    always @(posedge clk) begin : conv
        reg [11:0] v;
        v = ctrl[0] ? adc_rev : adc_raw;
        adc_s <= ctrl[2] ? v : {~v[11], v[10:0]};
    end

    // ---------------- ADC level (RF gain control on the ESP32) ----------------
    // Over windows of 2^LVL_BITS samples: the largest |code| (0..2048) and how many
    // samples came within 32 codes of full scale (clipping, also without the OTR pin);
    // seq counts the windows
    reg [LVL_BITS-1:0] lvl_n = 0;
    reg [11:0] lvl_pk = 0, lvl_pk_out = 0;
    reg [19:0] lvl_clip = 0, lvl_clip_out = 0;
    reg [7:0]  lvl_seq = 0;
    always @(posedge clk) begin : level
        reg [11:0] mag;
        mag = adc_s[11] ? (~adc_s + 1'b1) : adc_s;     // -2048 gives 2048 (unsigned)
        lvl_n <= lvl_n + 1'b1;
        if (&lvl_n) begin
            lvl_pk_out   <= (mag > lvl_pk) ? mag : lvl_pk;
            lvl_clip_out <= lvl_clip + (mag >= 12'd2016 && !(&lvl_clip));
            lvl_seq      <= lvl_seq + 1'b1;
            lvl_pk       <= 0;
            lvl_clip     <= 0;
        end else begin
            if (mag > lvl_pk) lvl_pk <= mag;
            if (mag >= 12'd2016 && !(&lvl_clip)) lvl_clip <= lvl_clip + 1'b1;
        end
    end
    // changes once per window: taken into the SPI domain when two samples agree
    wire [47:0] lvl_clk = {8'h5A, lvl_seq, lvl_pk_out, lvl_clip_out};
    reg  [47:0] lvl_s1 = 0, lvl_s2 = 0, lvl_s3 = 0;
    always @(negedge spi_sck) begin
        lvl_s1 <= lvl_clk;
        lvl_s2 <= lvl_s1;
        if (lvl_s2 == lvl_s1) lvl_s3 <= lvl_s2;
    end

    // ---------------- raw ADC capture (debug) ----------------
    // 4096 consecutive codes, 4 per FIFO word, oldest in the top bits
    reg        cap_on = 1'b0;
    reg [1:0]  cap_ph = 0;
    reg [9:0]  cap_n = 0;
    reg [35:0] cap_sh = 0;
    reg        raw_wen = 1'b0;
    reg [47:0] raw_wdata = 0;
    wire       raw_full;
    always @(posedge clk) begin
        raw_wen <= 1'b0;
        if (cap_arm) begin
            cap_on <= 1'b1;
            cap_ph <= 0;
            cap_n  <= 0;
        end else if (cap_on) begin
            cap_ph <= cap_ph + 1'b1;
            cap_sh <= {cap_sh[23:0], adc_raw};
            if (cap_ph == 2'd3) begin
                raw_wdata <= {cap_sh, adc_raw};
                raw_wen   <= !raw_full;
                cap_n     <= cap_n + 1'b1;
                if (cap_n == 10'd1023) cap_on <= 1'b0;
            end
        end
    end

    // ---------------- internal test tone (-6 dBFS + a little noise) ----------------
    reg  [31:0] tphase = 0;
    reg  [15:0] tnoise = 16'h1D2B;
    wire signed [15:0] tone;
    sine_rom test_rom (
        .clk(clk), .addr_a(tphase[31:20]), .addr_b(12'd0), .data_a(tone), .data_b()
    );
    always @(posedge clk) begin
        tphase <= tphase + test_freq;
        tnoise <= {tnoise[14:0], tnoise[15] ^ tnoise[13] ^ tnoise[12] ^ tnoise[10]};
    end
    wire signed [11:0] test_s = (tone >>> 5) + $signed({{8{tnoise[3]}}, tnoise[3:0]});

    reg signed [11:0] x_raw;
    always @(posedge clk) x_raw <= ctrl[1] ? test_s : adc_s;

    // ---------------- wideband impulse blanker ----------------
    wire signed [11:0] x_in;
    wire [23:0] nb_events, nb_blanked;
    nb_wide nb (
        .clk(clk), .rst(rst), .x(x_raw), .thr(nb_thr), .hold(nb_hold),
        .y(x_in), .events(nb_events), .blanked(nb_blanked)
    );

    // ---------------- panorama: NCO at the span centre, CIC /64<<ZOOM, FIR /2 ----------------
    wire signed [17:0] pm_i, pm_q;
    nco_mixer mix_pan (
        .clk(clk), .rst(rst), .x(x_in), .freq_word(nco_freq), .dither_en(ctrl[3]),
        .lfsr_seed(32'hACE1_2468), .m_i(pm_i), .m_q(pm_q)
    );
    wire signed [23:0] pc_i, pc_q, i_out, q_out;
    wire               pc_valid, pc_valid_q, iq_valid;
    cic_decim_var cic_pi (.clk(clk), .rst(rst), .rsel(zoom), .din(pm_i), .dout(pc_i), .valid(pc_valid));
    cic_decim_var cic_pq (.clk(clk), .rst(rst), .rsel(zoom), .din(pm_q), .dout(pc_q), .valid(pc_valid_q));
    cfir_dec2 cfir (
        .clk(clk), .rst(rst), .in_valid(pc_valid), .in_i(pc_i), .in_q(pc_q),
        .out_valid(iq_valid), .out_i(i_out), .out_q(q_out)
    );

    // ---------------- receive channel: NCO at the tuned frequency, CIC /1280 ----------------
    // gain 1280^5 = 2^51.58: input full scale 2^16 -> 2^67.58, bits [68:45] keep
    // it at 2^22.58 (the ESP32 scales by 2^29 / 1280^5).
    // WFM: CIC /256, gain 2^40: full scale 2^56, bits [57:34] -> 2^22
    wire signed [17:0] cm_i, cm_q;
    nco_mixer mix_ch (
        .clk(clk), .rst(rst), .x(x_in), .freq_word(ch_freq), .dither_en(ctrl[3]),
        .lfsr_seed(32'h5EED_1357), .m_i(cm_i), .m_q(cm_q)
    );
    wire signed [69:0] cc_i, cc_q;
    wire               ch_valid, ch_valid_q;
    cic_decim #(.IW(18), .OW(70), .N(5), .R(1280), .R2(256)) cic_ci (
        .clk(clk), .rst(rst), .alt(wfm), .din(cm_i), .dout(cc_i), .valid(ch_valid));
    cic_decim #(.IW(18), .OW(70), .N(5), .R(1280), .R2(256)) cic_cq (
        .clk(clk), .rst(rst), .alt(wfm), .din(cm_q), .dout(cc_q), .valid(ch_valid_q));
    wire signed [23:0] ch_in_i = wfm ? cc_i[57:34] : cc_i[68:45];
    wire signed [23:0] ch_in_q = wfm ? cc_q[57:34] : cc_q[68:45];

    // channel FIR: the wide sample and the filtered one leave together
    wire        chw_valid;
    wire [95:0] chw_word;
    ch_fir chfir (
        .clk(clk), .rst(rst), .in_valid(ch_valid), .in_i(ch_in_i), .in_q(ch_in_q),
        .coef_we(tap_we), .coef_addr(tap_addr), .coef_data(tap_data),
        .commit(fir_commit), .commit_shift(fir_shift),
        .out_valid(chw_valid), .out_word(chw_word)
    );

    // WFM: the filtered 240 kS/s stream -> FM demodulator -> 48 kS/s
    wire               fm_valid;
    wire signed [23:0] fm_audio, fm_mag, fm_rds_i, fm_rds_q;
    fm_demod fmd (
        .clk(clk), .rst(rst), .in_valid(chw_valid & wfm),
        .in_i(chw_word[47:24]), .in_q(chw_word[23:0]),
        .out_valid(fm_valid), .out_audio(fm_audio), .out_mag(fm_mag),
        .out_rds_i(fm_rds_i), .out_rds_q(fm_rds_q)
    );
    wire        chq_valid = wfm ? fm_valid : chw_valid;
    wire [95:0] chq_word  = wfm ? {fm_audio, fm_mag, fm_rds_i, fm_rds_q} : chw_word;

    // ---------------- FIFOs ----------------
    wire        fifo_full, fifo_empty, fifo_ren;
    wire [12:0] fifo_wlevel, fifo_rlevel;
    wire [47:0] fifo_rdata;

    // depths: 4096 panorama words = 17 ms at 240 kS/s, 2048 channel words = 43 ms at
    // 48 kS/s. The ESP32 can stop reading for up to ~30 ms (Wi-Fi switching on and off
    // stalls core 0); the FIFOs ride that out instead of overflowing.
    async_fifo #(.W(48), .AW(12)) fifo (
        .wclk(clk), .wen(iq_valid), .wdata({i_out, q_out}),
        .wfull(fifo_full), .wlevel(fifo_wlevel),
        .rclk(spi_sck), .ren(fifo_ren), .rdata(fifo_rdata),
        .rempty(fifo_empty), .rlevel(fifo_rlevel)
    );

    wire        chf_full, chf_empty, chf_ren;
    wire [11:0] chf_wlevel, chf_rlevel;
    wire [95:0] chf_rdata;

    async_fifo #(.W(96), .AW(11)) ch_fifo (
        .wclk(clk), .wen(chq_valid), .wdata(chq_word),
        .wfull(chf_full), .wlevel(chf_wlevel),
        .rclk(spi_sck), .ren(chf_ren), .rdata(chf_rdata),
        .rempty(chf_empty), .rlevel(chf_rlevel)
    );

    wire        raw_empty, raw_ren;
    wire [10:0] raw_wlevel, raw_rlevel;
    wire [47:0] raw_rdata;

    async_fifo #(.W(48), .AW(10)) raw_fifo (
        .wclk(clk), .wen(raw_wen), .wdata(raw_wdata),
        .wfull(raw_full), .wlevel(raw_wlevel),
        .rclk(spi_sck), .ren(raw_ren), .rdata(raw_rdata),
        .rempty(raw_empty), .rlevel(raw_rlevel)
    );

    always @(posedge clk) drdy <= (chf_wlevel >= DRDY_LEVEL);

    // ---------------- I2C master: RF front-end board ----------------
    wire i2c_busy, i2c_nack, i2c_ovf, scl_low, sda_low;
    i2c_master #(.CLK_HZ(61440000), .SCL_HZ(100000)) i2c (
        .clk(clk), .rst(rst), .push(i2c_push), .word(i2c_word),
        .busy(i2c_busy), .nack(i2c_nack), .overflow(i2c_ovf),
        .scl_low(scl_low), .sda_low(sda_low), .sda_in(i2c_sda)
    );
    assign i2c_scl = scl_low ? 1'b0 : 1'bz;
    assign i2c_sda = sda_low ? 1'b0 : 1'bz;
    reg [2:0] i2c_s1 = 0, i2c_s2 = 0;
    always @(negedge spi_sck) begin
        i2c_s1 <= {i2c_busy, i2c_nack, i2c_ovf};
        i2c_s2 <= i2c_s1;
    end

    // ---------------- sticky status flags ----------------
    reg ovf_sticky = 0, otr_sticky = 0, pan_ovf_sticky = 0;
    always @(posedge clk) begin
        if (clear_flags) begin
            ovf_sticky     <= 1'b0;
            otr_sticky     <= 1'b0;
            pan_ovf_sticky <= 1'b0;
        end else begin
            if (chq_valid && chf_full) ovf_sticky     <= 1'b1;
            if (iq_valid && fifo_full) pan_ovf_sticky <= 1'b1;
            if (otr_r)                 otr_sticky     <= 1'b1;
        end
    end

    // [0] clock ok [1] drdy [2] channel FIFO overflow [3] ADC OTR [4] channel FIFO empty
    // [5] test tone [6] panorama FIFO overflow
    wire [7:0] flags_clk = {1'b0, pan_ovf_sticky, ctrl[1], chf_empty, otr_sticky, ovf_sticky, drdy, pll_lock};
    reg  [7:0] flags_s1 = 0, flags_s2 = 0;
    always @(negedge spi_sck) begin
        flags_s1 <= flags_clk;
        flags_s2 <= flags_s1;
    end

    // ---------------- clock measurement ----------------
    // Free-running cycle counters of the 27 MHz input and of the ADC clock, gray
    // coded so the SPI (SCK) domain can sample them safely. The ESP32 compares
    // them against its own timer.
    reg [23:0] c27_bin = 0, c27_gray = 0, cpl_bin = 0, cpl_gray = 0;
    always @(posedge clk27) begin
        c27_bin  <= c27_bin + 1'b1;
        c27_gray <= c27_bin ^ (c27_bin >> 1);
    end
    always @(posedge clk) begin
        cpl_bin  <= cpl_bin + 1'b1;
        cpl_gray <= cpl_bin ^ (cpl_bin >> 1);
    end
    reg [23:0] c27_s1 = 0, c27_s2 = 0, cpl_s1 = 0, cpl_s2 = 0;
    always @(negedge spi_sck) begin
        c27_s1 <= c27_gray; c27_s2 <= c27_s1;
        cpl_s1 <= cpl_gray; cpl_s2 <= cpl_s1;
    end
    function [23:0] g2b(input [23:0] g);
        integer k;
        begin
            g2b[23] = g[23];
            for (k = 22; k >= 0; k = k - 1) g2b[k] = g2b[k+1] ^ g[k];
        end
    endfunction
    wire [47:0] clocks_word = {g2b(c27_s2), g2b(cpl_s2)};

    // blanker counters (change by at most 1 per clock: gray code crosses safely)
    reg [23:0] nbe_gray = 0, nbb_gray = 0, nbe_s1 = 0, nbe_s2 = 0, nbb_s1 = 0, nbb_s2 = 0;
    always @(posedge clk) begin
        nbe_gray <= nb_events  ^ (nb_events  >> 1);
        nbb_gray <= nb_blanked ^ (nb_blanked >> 1);
    end
    always @(negedge spi_sck) begin
        nbe_s1 <= nbe_gray; nbe_s2 <= nbe_s1;
        nbb_s1 <= nbb_gray; nbb_s2 <= nbb_s1;
    end
    wire [47:0] nb_word = {g2b(nbe_s2), g2b(nbb_s2)};

    // ---------------- SPI chip-select deglitch ----------------
    // cs_n is the asynchronous reset of the SPI slave, so a few-ns spike on the CS
    // wire (crosstalk from SCK/IO) used to end a stream read in the middle: the
    // slave let go of the bus (the ESP32 read all-ones) and stopped popping the
    // FIFO. Now the start of a transaction (CS falling) passes straight through,
    // but CS only counts as released after it has been high for 8 clocks (130 ns).
    // The ESP32 leaves microseconds between transactions.
    reg [2:0] cs_sync = 3'b111;
    reg [3:0] cs_hi_cnt = 0;
    reg       cs_hi_ok = 1'b1;
    always @(posedge clk) begin
        cs_sync <= {cs_sync[1:0], spi_cs_n};
        if (!cs_sync[2]) begin
            cs_hi_cnt <= 0;
            cs_hi_ok  <= 1'b0;
        end else if (cs_hi_cnt != 4'd8) begin
            cs_hi_cnt <= cs_hi_cnt + 1'b1;
        end else begin
            cs_hi_ok  <= 1'b1;
        end
    end
    wire spi_cs_eff = spi_cs_n & cs_hi_ok;

    // ---------------- SPI ----------------
    wire [3:0] io_out;
    wire       io_oe;
    spi_quad_slave spi (
        .sck(spi_sck), .cs_n(spi_cs_eff), .io_in(spi_io), .io_out(io_out), .io_oe(io_oe),
        .fifo_ren(fifo_ren), .fifo_data(fifo_rdata), .fifo_level(fifo_rlevel),
        .ch_ren(chf_ren), .ch_data(chf_rdata), .ch_level(chf_rlevel),
        .raw_ren(raw_ren), .raw_data(raw_rdata),
        .status_flags(flags_s2), .i2c_flags(i2c_s2), .clocks_word(clocks_word), .nb_word(nb_word), .level_word(lvl_s3),
        .wr_addr(wr_addr), .wr_data(wr_data), .wr_toggle(wr_toggle)
    );
    wire drive = io_oe && !flash_br;
    assign spi_io[0]   = drive ? io_out[0] : 1'bz;
    assign spi_io[1]   = flash_br ? (spi_cs_eff ? 1'bz : flash_miso) : drive ? io_out[1] : 1'bz;
    assign spi_io[3:2] = drive ? io_out[3:2] : 2'bzz;

    // ---------------- configuration flash ----------------
    assign flash_cs_n = flash_br ? spi_cs_eff : 1'b1;
    assign flash_clk  = flash_br & spi_sck;
    assign flash_mosi = flash_br ? spi_io[0] : 1'b1;

    // ---------------- LEDs ----------------
    // Only the slow heartbeat: the other LEDs switched with the data (DRDY at 750 Hz,
    // over-range, overflow) and their current steps sit right next to the ADC. Over-range
    // and FIFO overflow show on the display anyway (ADC OVL / OVF).
    reg [25:0] hb = 0;
    always @(posedge clk) hb <= hb + 1'b1;

    wire leds_on = ~ctrl[6];
    assign led_n[0] = ~(hb[25] & leds_on);           // LED0: heartbeat
    assign led_n[4:1] = 4'b1111;                     // LED2..LED5 off
endmodule
