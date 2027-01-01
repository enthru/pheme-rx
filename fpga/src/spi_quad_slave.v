// SPI slave, mode 0, clocked directly by SCK.
//
// Every transaction starts with an 8-bit command on IO0 (MOSI), MSB first.
//
//   write register:  cmd = 0x80 | addr, then 32 data bits on IO0 (MSB first);
//                    for addr 0x07 (channel FIR taps) any number of 32-bit words
//                    follow, each one a separate write
//   read status:     cmd = 0x10, 8 dummy clocks, then 48 bits in quad mode
//   read panorama:   cmd = 0x20, 8 dummy clocks, then N x 48 bits in quad mode
//   read channel:    cmd = 0x21, 8 dummy clocks, then N x 96 bits in quad mode:
//                    {wide I, wide Q, filtered I, filtered Q}, 24 bits each
//   read clocks:     cmd = 0x30, 8 dummy clocks, then 48 bits in quad mode:
//                    {27 MHz cycle counter[23:0], ADC clock cycle counter[23:0]}
//   read blanker:    cmd = 0x31, same: {impulses[23:0], blanked samples[23:0]}
//   read ADC level:  cmd = 0x32, same: {0x5A, window seq[7:0], peak |code|[11:0],
//                    samples near full scale[19:0]} of the last 68 ms window
//   read raw ADC:    cmd = 0x22, 8 dummy clocks, then N x 48 bits in quad mode:
//                    4 raw 12-bit ADC codes per word, oldest first (debug capture)
//
// Quad read data: IO3..IO0 carry one nibble per clock, MSB nibble first, which
// is how the ESP32 SPI master assembles bytes in SPI_TRANS_MODE_QIO.
// One panorama word = {I[23:0], Q[23:0]} = 6 bytes, big-endian; a channel word 12.
// Status word (version 8): A5 08 {i2c[2:0], 1'b0, panorama level[11:0]} flags {channel level, max 255}
// i2c: [2] busy [1] NACK [0] command FIFO overflow (I2C master of the RF front-end board)
//
// The slave drives IO[3:0] only from the middle of the dummy phase until CS
// rises, so there is no contention with the master's command phase.
module spi_quad_slave (
    input  wire        sck,
    input  wire        cs_n,
    input  wire [3:0]  io_in,
    output wire [3:0]  io_out,
    output wire        io_oe,

    // FIFO read port (falling edge of sck)
    output wire        fifo_ren,
    input  wire [47:0] fifo_data,
    input  wire [12:0] fifo_level,
    output wire        ch_ren,
    input  wire [95:0] ch_data,
    input  wire [11:0] ch_level,
    output wire        raw_ren,
    input  wire [47:0] raw_data,
    input  wire [7:0]  status_flags,
    input  wire [2:0]  i2c_flags,       // sck domain
    input  wire [47:0] clocks_word,     // sck domain
    input  wire [47:0] nb_word,         // sck domain
    input  wire [47:0] level_word,      // sck domain

    // register writes (sck domain; wr_toggle flips once per write)
    output reg  [6:0]  wr_addr   = 0,
    output reg  [31:0] wr_data   = 0,
    output reg         wr_toggle = 0
);
    localparam CMD_STATUS = 8'h10;
    localparam CMD_STREAM = 8'h20;
    localparam CMD_CHAN   = 8'h21;
    localparam CMD_RAW    = 8'h22;
    localparam CMD_CLOCKS = 8'h30;
    localparam CMD_NB     = 8'h31;
    localparam CMD_LEVEL  = 8'h32;
    localparam VERSION    = 8'h08;
    localparam ADDR_BURST = 7'h07;

    // ---------------- rising edge: receive ----------------
    reg [6:0]  bitcnt = 0;          // rising edges seen in this transaction (saturates)
    reg [31:0] sr     = 0;
    reg [7:0]  cmd    = 0;

    reg [4:0]  wbit   = 0;          // bit within the current 32-bit data word
    always @(posedge sck or posedge cs_n) begin
        if (cs_n) begin
            bitcnt <= 0;
            wbit   <= 0;
        end else begin
            if (bitcnt != 127) bitcnt <= bitcnt + 1'b1;
            if (bitcnt >= 8)   wbit   <= wbit + 1'b1;
        end
    end

    always @(posedge sck) begin
        sr <= {sr[30:0], io_in[0]};
        if (bitcnt == 7)
            cmd <= {sr[6:0], io_in[0]};
        if (cmd[7] && bitcnt >= 8 && wbit == 5'd31 && (bitcnt == 39 || cmd[6:0] == ADDR_BURST)) begin
            wr_addr   <= cmd[6:0];
            wr_data   <= {sr[30:0], io_in[0]};
            wr_toggle <= ~wr_toggle;
        end
    end

    // ---------------- falling edge: transmit ----------------
    wire is_stream = (cmd == CMD_STREAM);
    wire is_chan   = (cmd == CMD_CHAN);
    wire is_raw    = (cmd == CMD_RAW);
    wire is_read   = is_stream || is_chan || is_raw || (cmd == CMD_STATUS) || (cmd == CMD_CLOCKS) || (cmd == CMD_NB) || (cmd == CMD_LEVEL);

    reg        oe  = 0;
    reg [4:0]  nib = 0;
    reg [95:0] tx  = 0;

    // bitcnt == 16 at the falling edge right before the first data clock
    wire [4:0] nib_last = is_chan ? 5'd23 : 5'd11;
    wire load = (bitcnt == 16) || (bitcnt > 16 && nib == nib_last);

    always @(negedge sck or posedge cs_n) begin
        if (cs_n) begin
            oe  <= 1'b0;
            nib <= 5'd0;
        end else begin
            if (bitcnt == 12 && is_read) oe <= 1'b1;
            if (bitcnt == 16)            nib <= 5'd0;
            else if (bitcnt > 16)        nib <= (nib == nib_last) ? 5'd0 : nib + 1'b1;
        end
    end

    wire [7:0]  ch_lvl8 = (ch_level > 12'd255) ? 8'd255 : ch_level[7:0];
    wire [11:0] pan_lvl12 = fifo_level[12] ? 12'hFFF : fifo_level[11:0];   // a full 4096 reads as 4095
    wire [47:0] status_word = {8'hA5, VERSION, i2c_flags, 1'b0, pan_lvl12, status_flags, ch_lvl8};

    always @(negedge sck) begin
        if (load) tx <= is_chan ? ch_data : {is_stream ? fifo_data : is_raw ? raw_data : cmd == CMD_CLOCKS ? clocks_word : cmd == CMD_NB ? nb_word : cmd == CMD_LEVEL ? level_word : status_word, 48'h0};
        else      tx <= {tx[91:0], 4'h0};
    end

    // A word is only popped one falling edge after it was loaded, i.e. after the
    // master has clocked its first nibble. The master's trailing falling edge at
    // the end of a transaction loads (peeks) the next word without consuming it.
    assign fifo_ren = is_stream && !cs_n && (bitcnt > 16) && (nib == 5'd0);
    assign raw_ren  = is_raw    && !cs_n && (bitcnt > 16) && (nib == 5'd0);
    assign ch_ren   = is_chan   && !cs_n && (bitcnt > 16) && (nib == 5'd0);
    assign io_out   = tx[95:92];
    assign io_oe    = oe && is_read && !cs_n;
endmodule
