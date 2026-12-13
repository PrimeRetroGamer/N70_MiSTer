// SPDX-License-Identifier: GPL-3.0-or-later
module n70_mpu_timer_tb;
    reg clk = 0, reset = 1, wr = 0;
    always #10 clk = ~clk;
    reg [3:0] addr;
    reg [31:0] data;
    wire [31:0] result;
    wire expired, wake;
    reg ack = 0;
    reg [2:0] levels = 0;
    integer cycles = 0, expiries = 0, last_expiry = 0, period = 0;
    always @(posedge clk) begin
        cycles <= cycles + 1;
        if (expired) begin
            expiries <= expiries + 1;
            period <= cycles - last_expiry;
            last_expiry <= cycles;
        end
    end
    n70_mpu_timer timer (
        .clk(clk), .reset(reset), .wr(wr), .offset(addr), .wstrb(4'hf),
        .wdata(data), .rdata(result), .expired(expired)
    );
    n70_peripheral_wake waker (
        .clk(clk), .reset(reset), .ack_wake(ack), .levels(levels), .wake(wake)
    );

    task put(input [3:0] offset, input [31:0] value);
        @(negedge clk);
        addr = offset;
        data = value;
        wr = 1;
        @(negedge clk) wr = 0;
    endtask
    task clear;
        @(negedge clk);
        ack = 1;
        @(negedge clk);
        ack = 0;
    endtask
    initial begin
        repeat (4) @(negedge clk);
        reset = 0;
        put(4, 2);
        put(0, 1);
        wait (expiries == 1);
        @(negedge clk);
        if (result != 0)
            $fatal(1, "one-shot expiry left the timer running");
        repeat (80) @(negedge clk);
        if (expiries != 1)
            $fatal(1, "one-shot repeated");
        put(4, 5);
        put(0, 7);
        wait (expiries == 3);
        @(negedge clk);
        if (period != 100)
            $fatal(1, "period with prescale and reload was %0d", period);
        put(0, 0);
        levels = 1;
        repeat (3) @(negedge clk);
        if (!wake)
            $fatal(1, "keypad wake missing");
        clear;
        repeat (4) @(negedge clk);
        if (wake)
            $fatal(1, "asserted keypad level retriggered");
        levels = 3;
        repeat (3) @(negedge clk);
        if (!wake)
            $fatal(1, "timer edge lost while keypad high");
        $display("PASS MPU timer one-shot, prescale, reload and level wakes");
        $finish;
    end
    initial begin
        repeat (10000) @(posedge clk);
        $fatal(1, "timer test timed out");
    end
endmodule
