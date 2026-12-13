// SPDX-License-Identifier: GPL-3.0-or-later
module n70_input_tb;
    reg clk = 0, reset = 1;
    reg [31:0] joy = 0;
    reg [10:0] ps2_key = 0;
    wire [27:0] keys;

    always #10 clk = ~clk;
    n70_input dut (
        .clk(clk), .reset(reset), .joy(joy), .ps2_key(ps2_key),
        .keys(keys)
    );

    task check_keys(input [31:0] buttons, input [27:0] expected);
        joy = buttons;
        @(negedge clk);
        if (keys !== expected)
            $fatal(1, "joy %08x produced keys %07x", joy, keys);
    endtask

    initial begin
        repeat (3) @(negedge clk);
        reset = 0;
        check_keys(32'h00000008, 28'h0000040);     // Up
        check_keys(32'h00000002, 28'h0000004);     // Left
        check_keys(32'h00040000, 28'h0001000);     // 5 binding
        ps2_key = {1'b1, 1'b1, 9'h175};
        check_keys(0, 28'h0000040);                // keyboard Up
        ps2_key = {1'b0, 1'b0, 9'h175};
        check_keys(0, 0);
        $display("PASS pad directions, numeric binding and keyboard");
        $finish;
    end
endmodule
