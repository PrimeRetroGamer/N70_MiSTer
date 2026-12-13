// SPDX-License-Identifier: GPL-3.0-or-later
module n70_audio_restart_tb;
    reg clk = 0, reset, srst, en, busy, valid;
    reg [17:0] wr;
    reg [63:0] data;
    wire [17:0] rd;
    wire request;
    wire [28:0] addr;
    always #5 clk = !clk;

    n70_audio dut(.clk(clk), .reset(reset), .srst(srst), .en(en), .stereo(1'b0),
        .prime(16'd2), .step(32'h80000000), .wr(wr), .rd(rd), .DDRAM_BUSY(busy),
        .DDRAM_RD(request), .DDRAM_ADDR(addr), .DDRAM_DOUT_READY(valid), .DDRAM_DOUT(data));

    task cycle;
        @(negedge clk);
    endtask

    task restart(input soft_reset, input hold_request);
        reset = 1; srst = 0; en = 0; busy = 1; valid = 0; wr = 0; data = 0;
        cycle;
        reset = 0; en = 1;
        cycle;
        wr = 8;
        while (!request) cycle;
        busy = hold_request;
        cycle;
        srst = soft_reset; en = soft_reset;
        cycle;
        wr = 32; srst = 0; en = 1;
        cycle;
        wr = 48; busy = 0;
        repeat (4) cycle;
        if (request || rd !== 32) $fatal(1, "new read before old response");
        data = 64'hdeadbeef; valid = 1;
        cycle;
        valid = 0;
        if (rd !== 32 || dut.play.v0 !== 0) $fatal(1, "stale beat accepted");
        while (!request) cycle;
        if (addr !== (32'h38e00000 + 32) >> 3) $fatal(1, "wrong restart address");
        cycle;
        data = 64'h12345678; valid = 1;
        cycle;
        if (rd !== 40 || dut.play.v0 !== 1 || dut.play.w0 !== data)
            $fatal(1, "fresh beat missing");
    endtask

    initial begin
        restart(0, 0);
        restart(0, 1);
        restart(1, 0);
        restart(1, 1);
        $display("PASS audio restart with held and accepted reads");
        $finish;
    end
    initial #5000 $fatal(1, "timeout");
endmodule
