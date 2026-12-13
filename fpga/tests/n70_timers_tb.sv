// SPDX-License-Identifier: GPL-3.0-or-later
`timescale 1ns/1ps
module n70_timers_tb;
reg clk=0, reset=1, wr=0, rd=0, ack=0;
always #10 clk = ~clk;
reg [11:0] addr;
reg [31:0] wdata;
reg [3:0] wstrb;
wire wake;
wire [1:0] levels;
wire [31:0] rdata;
n70_timers dut(clk,reset,wr,rd,addr,wstrb,wdata,levels,rdata);
n70_peripheral_wake waker(.clk(clk), .reset(reset), .ack_wake(ack), .levels({1'b0, levels}), .wake(wake));

task automatic bus_write(input [11:0] offset, input [31:0] data, input [3:0] mask=4'hf);
    @(negedge clk); addr=offset; wdata=data; wstrb=mask; wr=1;
    @(negedge clk); wr=0;
endtask
task automatic expect_read(input [11:0] offset, input [31:0] expected);
    @(negedge clk); addr=offset; rd=1;
    @(negedge clk); rd=0;
    if (rdata !== expected)
        $fatal(1,"register %h expected %h, got %h",offset,expected,rdata);
endtask
task automatic ticks(input integer count);
    repeat(count) begin
        @(posedge clk);
        while (!dut.tick) @(posedge clk);
    end
    @(negedge clk);
endtask
task automatic wake_ack;
    @(negedge clk); ack=1;
    @(negedge clk); ack=0;
    if (wake) $fatal(1,"wake latch did not release");
endtask

integer cycle, observed;
initial begin
    repeat(4) @(negedge clk);
    reset=0;
    observed=0;
    // An exact period of the divided clock must contain 256 ticks.
    for(cycle=0;cycle<390625;cycle=cycle+1) begin
        @(posedge clk); if (dut.tick) observed=observed+1;
    end
    if (observed!=256) $fatal(1,"clock divider produced %0d ticks",observed);

    expect_read(12'h080,0);
    bus_write(12'h080,32'hcafe1234);
    bus_write(12'h081,32'h0000ee00,4'b0010);
    expect_read(12'h080,32'hcafeee34);
    expect_read(12'hc14,1);
    expect_read(12'hc34,0);

    bus_write(12'hc28,0);
    bus_write(12'hc38,2);
    bus_write(12'hc1c,1);
    bus_write(12'hc24,32'h41);
    ticks(2);
    expect_read(12'hc28,2);
    expect_read(12'hc18,1);
    if (levels!==2'b10 || !wake) $fatal(1,"timer 2 match did not assert");
    wake_ack();

    bus_write(12'h428,32'hffffffff);
    bus_write(12'h41c,2);
    bus_write(12'h424,1);
    ticks(1);
    expect_read(12'h424,0);
    expect_read(12'h428,32'hffffffff);
    expect_read(12'h418,2);
    if (levels!==2'b11 || !wake) $fatal(1,"timer 1 overflow did not produce a second wake");
    wake_ack();
    bus_write(12'h418,2);
    bus_write(12'hc18,1);
    if (levels!==0 || wake) $fatal(1,"status clear did not release interrupt levels");
    bus_write(12'hc24,0);

    bus_write(12'h42c,32'hfffffff0);
    bus_write(12'h428,32'hffffffff);
    bus_write(12'h424,32'h23);        // enabled, autoreload, divide by two
    ticks(1);
    expect_read(12'h428,32'hffffffff);
    ticks(1);
    expect_read(12'h428,32'hfffffff0);
    expect_read(12'h418,2);
    bus_write(12'h424,0);
    bus_write(12'h42c,12345);
    bus_write(12'h430,1);
    expect_read(12'h428,12345);
    @(negedge clk); reset=1;
    repeat(2) @(negedge clk); reset=0;
    repeat(1025) @(negedge clk);
    expect_read(12'h080,0);
    expect_read(12'h418,0);
    if (levels!==0 || wake) $fatal(1,"reset left interrupt state behind");
    $display("PASS clock, mapped timer registers, match, overflow, reload, prescale and IRQ wake");
    $finish;
end
initial begin #9000000; $fatal(1,"timeout"); end
endmodule
