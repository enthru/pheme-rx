// I2C master test: a bus monitor decodes START/STOP and bytes; a slave model
// acknowledges addresses 0x20/0x21 (write) and every data byte after them.
`timescale 1ns/1ps
module tb_i2c;
    reg clk = 0, rst = 1, push = 0;
    reg [31:0] word = 0;
    always #8.138 clk = ~clk;                 // 61.44 MHz
    wire busy, nack, ovf, scl_low, sda_low;
    wire scl = scl_low ? 1'b0 : 1'b1;
    reg  slave_ack = 0;
    wire sda = (sda_low || slave_ack) ? 1'b0 : 1'b1;
    i2c_master #(.CLK_HZ(61440000), .SCL_HZ(1000000)) dut (
        .clk(clk), .rst(rst), .push(push), .word(word), .busy(busy), .nack(nack), .overflow(ovf),
        .scl_low(scl_low), .sda_low(sda_low), .sda_in(sda));

    // ---- monitor + slave ----
    integer nb = 0, errors = 0, log_n = 0;
    reg [7:0] sr; reg [3:0] bn; reg addr_ok; reg first;
    reg [8*64-1:0] log [0:63];
    reg [8:0] seen [0:255];            // byte | (START marker << 8), 0x1FF = STOP
    integer ns = 0;
    reg mon_on = 0;
    always @(negedge sda) if (scl && mon_on) begin bn = 0; first = 1; addr_ok = 0; seen[ns] = 9'h100; ns = ns + 1; end
    always @(posedge sda) if (scl && mon_on) begin seen[ns] = 9'h1FF; ns = ns + 1; end
    // bits 0..7 sampled on SCL rising; after the 8th the slave ACKs from the next SCL
    // fall until the fall after the 9th clock
    always @(posedge scl) if (mon_on) begin
        if (bn < 8) begin
            sr = {sr[6:0], sda}; bn = bn + 1;
            if (bn == 8) begin
                seen[ns] = {1'b0, sr}; ns = ns + 1;
                if (first) addr_ok = (sr == 8'h40 || sr == 8'h42);
                first = 0;
            end
        end else if (bn == 8) bn = 9;
    end
    always @(negedge scl) if (mon_on) begin
        if (bn == 8) #20 slave_ack = addr_ok;
        else if (bn == 9) begin #20 slave_ack = 0; bn = 0; end
    end

    task send(input [31:0] w); begin
        @(posedge clk) begin word <= w; push <= 1; end
        @(posedge clk) push <= 0;
    end endtask
    task wait_idle; begin
        @(posedge clk); @(posedge clk); @(posedge clk);
        while (busy) @(posedge clk);
    end endtask
    task expect_seq(input integer n, input [9*20-1:0] exp); integer k; begin
        if (ns != n) begin $display("FAIL: %0d events, expected %0d", ns, n); errors = errors + 1; end
        for (k = 0; k < n && k < ns; k = k + 1)
            if (seen[k] !== exp[9*(n-1-k) +: 9]) begin
                $display("FAIL: event %0d = %h, expected %h", k, seen[k], exp[9*(n-1-k) +: 9]); errors = errors + 1;
            end
        ns = 0;
    end endtask

    initial begin
        bn = 0; first = 0; addr_ok = 0;
        repeat (10) @(posedge clk); rst = 0; mon_on = 1;
        // 0x20: config ports 0/1 as outputs, one transaction in two words
        send({1'b1, 1'b0, 4'd0, 2'd2, 8'h40, 8'h06, 8'h00});
        send({1'b0, 1'b1, 4'd0, 2'd0, 8'h55, 8'h00, 8'h00});
        // 0x21: four bytes then a second transaction of one word
        send({1'b1, 1'b0, 4'd0, 2'd1, 8'h42, 8'h02, 8'h00});
        send({1'b0, 1'b1, 4'd0, 2'd1, 8'hA5, 8'h3C, 8'h00});
        send({1'b1, 1'b1, 4'd0, 2'd2, 8'h40, 8'h02, 8'h81});
        wait_idle;
        if (nack) begin $display("FAIL: NACK on a present slave"); errors = errors + 1; end
        expect_seq(17, {9'h100, 9'h040, 9'h006, 9'h000, 9'h055, 9'h1FF,
                        9'h100, 9'h042, 9'h002, 9'h0A5, 9'h03C, 9'h1FF,
                        9'h100, 9'h040, 9'h002, 9'h081, 9'h1FF});
        // absent slave 0x22: NACK, rest of the transaction skipped, next one runs
        send({1'b1, 1'b0, 4'd0, 2'd2, 8'h44, 8'h02, 8'h11});
        send({1'b0, 1'b1, 4'd0, 2'd0, 8'h22, 8'h00, 8'h00});
        send({1'b1, 1'b1, 4'd0, 2'd1, 8'h42, 8'h07, 8'h00});
        wait_idle;
        if (!nack) begin $display("FAIL: no NACK from an absent slave"); errors = errors + 1; end
        expect_seq(7, {9'h100, 9'h044, 9'h1FF, 9'h100, 9'h042, 9'h007, 9'h1FF});
        // a new batch clears NACK
        send({1'b1, 1'b1, 4'd0, 2'd0, 8'h40, 8'h00, 8'h00});
        @(posedge clk); @(posedge clk);
        if (nack) begin $display("FAIL: NACK not cleared by a new batch"); errors = errors + 1; end
        wait_idle;
        expect_seq(3, {9'h100, 9'h040, 9'h1FF});
        if (errors == 0) $display("i2c: OK");
        $finish;
    end
endmodule
