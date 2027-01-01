// I2C master (write only, 100 kHz) for the RF front-end board: two PCA9555 port
// expanders driving the relays and the attenuator.
//
// The ESP32 writes command words into a 32-word FIFO (SPI register 0x0B):
//   [31]    START before the first byte
//   [30]    STOP after the last byte
//   [25:24] number of bytes - 1 (1..3)
//   [23:16] first byte, [15:8] second, [7:0] third
// A transaction is any run of words from one with START to one with STOP; the first
// byte after START is the address byte. A NACK ends the transaction: STOP, and the
// rest of its words are skipped.
//
// busy: FIFO not empty or the bus active. nack: a byte was not acknowledged since the
// last write into an idle master (cleared when a new batch starts).
// No clock stretching (the PCA9555 does not stretch), no reads, no arbitration.
module i2c_master #(
    parameter CLK_HZ = 61440000,
    parameter SCL_HZ = 100000
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        push,
    input  wire [31:0] word,
    output wire        busy,
    output reg         nack = 1'b0,
    output reg         overflow = 1'b0,   // a push into the full FIFO (lost)
    output reg         scl_low = 1'b0,    // 1 = pull SCL low (open drain)
    output reg         sda_low = 1'b0,    // 1 = pull SDA low
    input  wire        sda_in
);
    localparam QDIV = CLK_HZ / (4 * SCL_HZ);   // quarter of an SCL period

    // ---------------- FIFO ----------------
    reg [31:0] mem [0:31];
    reg [4:0]  wp = 0, rp = 0;
    reg [5:0]  cnt = 0;
    wire       empty = (cnt == 0);
    reg        pop;

    // ---------------- bus engine ----------------
    localparam S_IDLE = 3'd0, S_START = 3'd1, S_BIT = 3'd2, S_STOP = 3'd3, S_LOAD = 3'd4;
    reg [2:0]  st = S_IDLE;
    reg [15:0] qcnt = 0;
    reg [1:0]  q = 0;             // quarter within the current bit
    wire       tick = (qcnt == QDIV - 1);
    reg [31:0] cur = 0;
    reg [1:0]  left = 0;          // bytes left in cur after the current one
    reg [7:0]  sh = 0;
    reg [3:0]  bitn = 0;          // 0..7 data, 8 = acknowledge
    reg        in_tr = 1'b0;      // inside a transaction (after START)
    reg        skip = 1'b0;       // NACK seen: drop words up to the next STOP

    assign busy = !empty || st != S_IDLE || in_tr;

    always @(posedge clk) begin
        pop <= 1'b0;
        if (rst) begin
            wp <= 0; rp <= 0; cnt <= 0;
            st <= S_IDLE; scl_low <= 1'b0; sda_low <= 1'b0;
            in_tr <= 1'b0; skip <= 1'b0; nack <= 1'b0; overflow <= 1'b0; qcnt <= 0;
        end else begin
            // FIFO write
            if (push) begin
                if (cnt == 32) overflow <= 1'b1;
                else begin
                    mem[wp] <= word;
                    wp <= wp + 1'b1;
                    if (!busy) begin nack <= 1'b0; overflow <= 1'b0; end   // a new batch
                end
            end
            cnt <= cnt + ((push && cnt != 32) ? 1 : 0) - (pop ? 1 : 0);

            qcnt <= tick ? 16'd0 : qcnt + 1'b1;

            case (st)
            S_IDLE: begin
                if (!empty && !pop) begin
                    cur <= mem[rp];
                    rp  <= rp + 1'b1;
                    pop <= 1'b1;
                    st  <= S_LOAD;
                end
            end
            S_LOAD: begin
                left <= cur[25:24];
                sh   <= cur[23:16];
                bitn <= 0;
                if (skip) begin
                    // dropping the rest of a NACKed transaction
                    if (cur[31]) begin skip <= 1'b0; st <= S_START; q <= 0; qcnt <= 0; end
                    else st <= S_IDLE;
                    if (!cur[31] && cur[30]) begin skip <= 1'b0; in_tr <= 1'b0; end
                end else if (cur[31]) begin
                    st <= S_START; q <= 0; qcnt <= 0;
                end else if (in_tr) begin
                    st <= S_BIT; q <= 0; qcnt <= 0;
                end else
                    st <= S_IDLE;           // bytes outside a transaction: ignored
            end
            S_START: if (tick) begin
                // SCL may be low here (repeated START): release SDA, then SCL, then SDA low, SCL low
                case (q)
                    2'd0: begin sda_low <= 1'b0; end
                    2'd1: begin scl_low <= 1'b0; end
                    2'd2: begin sda_low <= 1'b1; end
                    2'd3: begin scl_low <= 1'b1; in_tr <= 1'b1; st <= S_BIT; end
                endcase
                q <= q + 1'b1;
            end
            S_BIT: if (tick) begin
                case (q)
                    2'd0: sda_low <= (bitn == 8) ? 1'b0 : !sh[7];
                    2'd1: scl_low <= 1'b0;
                    2'd2: if (bitn == 8 && sda_in) nack <= 1'b1;
                    2'd3: begin
                        scl_low <= 1'b1;
                        if (bitn != 8) begin
                            bitn <= bitn + 1'b1;
                            sh   <= {sh[6:0], 1'b0};
                        end else if (sda_in) begin
                            // NACK: stop now, skip the rest of the transaction
                            st <= S_STOP;
                            skip <= !cur[30];
                        end else if (left != 0) begin
                            left <= left - 1'b1;
                            sh   <= (left == cur[25:24]) ? cur[15:8] : cur[7:0];
                            bitn <= 0;
                        end else if (cur[30])
                            st <= S_STOP;
                        else
                            st <= S_IDLE;   // next word continues the transaction
                    end
                endcase
                q <= q + 1'b1;
            end
            S_STOP: if (tick) begin
                case (q)
                    2'd0: sda_low <= 1'b1;
                    2'd1: scl_low <= 1'b0;
                    2'd2: begin sda_low <= 1'b0; in_tr <= 1'b0; end
                    2'd3: st <= S_IDLE;
                endcase
                q <= q + 1'b1;
            end
            default: st <= S_IDLE;
            endcase
        end
    end
endmodule
