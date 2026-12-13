// SPDX-License-Identifier: GPL-3.0-or-later
module n70_video_tb;
    localparam [28:0] FIRST = 29'h7000000, SECOND = 29'h7080000;
    reg clk = 0, reset = 1;
    always #10 clk = ~clk;
    reg [31:0] fb_base = {FIRST, 3'b000};
    reg fb_ready = 0, boot_hold = 1;
    reg [2:0] backlight = 3;
    wire [23:0] rgb;
    integer lit_pixels = 0;
    always @(negedge clk) if (rgb != 24'd0) lit_pixels <= lit_pixels + 1;
    reg [63:0] dout = 0;
    reg ready = 0;
    wire [28:0] addr;
    wire [7:0] count;
    wire rd;
    wire [15:0] frames;
    integer left = 0, requests = 0;
    wire busy = left != 0;

    n70_video dut (
        .clk(clk), .reset(reset), .fb_base(fb_base), .fb_managed(1'b1),
        .boot_hold(boot_hold), .fb_ready(fb_ready), .frames(frames), .backlight(backlight),
        .DDRAM_BUSY(busy), .DDRAM_BURSTCNT(count), .DDRAM_ADDR(addr),
        .DDRAM_DOUT(dout), .DDRAM_DOUT_READY(ready), .DDRAM_RD(rd),
        .DDRAM_DIN(), .DDRAM_BE(), .DDRAM_WE(), .ce_pix(), .hs(), .vs(), .de(), .rgb(rgb)
    );

    always @(posedge clk) begin
        ready <= 0;
        if (left != 0) begin
            left <= left - 1;
            ready <= 1;
            dout <= frames == 0 ? 64'h00ffffff_000000ff : 64'h00020304_00123456;
        end else if (rd) begin
            if (addr !== (frames == 0 ? FIRST : SECOND) + requests * 64)
                $fatal(1, "frame %0d burst %0d used address %h", frames, requests, addr);
            left <= count;
            requests <= requests + 1;
        end
    end

    task check_pixels(input [23:0] first, second);
        wait (dut.hc == dut.IMG_X0 + 2 && dut.vc == dut.IMG_Y0);
        repeat (8) begin
            @(negedge clk);
            if (rgb !== first)
                $fatal(1, "backlight %0d changed the first pixel or its timing: %h", backlight, rgb);
        end
        @(negedge clk);
        if (rgb !== second)
            $fatal(1, "backlight %0d second pixel: %h", backlight, rgb);
    endtask

    task set_light(input [2:0] level);
        backlight = level;
        wait (dut.frame_start);
        @(posedge clk);
        @(negedge clk);
        if (dut.frame_backlight != level || rgb !== 0)
            $fatal(1, "backlight did not update at the frame boundary, or coloured the border");
    endtask

    initial begin
        repeat (8) @(negedge clk);
        reset = 0;
        wait (dut.start);
        @(negedge clk);
        if (!dut.show_boot || requests != 0 || lit_pixels)
            $fatal(1, "reset exposed DDR or drew before the first frame");
        wait (!dut.start);
        wait (dut.start);
        @(negedge clk);
        if (!dut.show_boot || requests != 0 || lit_pixels)
            $fatal(1, "the boot hold did not keep the screen black");
        boot_hold = 0;
        fb_ready = 1;
        @(negedge clk) fb_ready = 0;
        wait (requests == 2);
        // Publishing a new buffer must not change the remaining reads of the old one.
        @(negedge clk);
        fb_base = {SECOND, 3'b000};
        fb_ready = 1;
        @(negedge clk) fb_ready = 0;
        wait (frames == 1);
        repeat (3) @(negedge clk);
        if (requests != 286 || dut.bank0[0] !== 48'hffffff0000ff)
            $fatal(1, "first frame did not scan correctly");
        wait (!dut.show_boot);
        requests = 0;
        wait (frames == 2);
        repeat (3) @(negedge clk);
        if (requests != 286 || dut.bank0[0] !== 48'h020304123456)
            $fatal(1, "second frame did not scan correctly");
        repeat (2) begin
            wait (dut.start);
            @(negedge clk);
        end
        if (frames != 2 || requests != 286)
            $fatal(1, "idle scan-out made redundant DDR requests");
        check_pixels(24'h123456, 24'h020304);
        backlight = 0;
        wait (dut.hc == dut.IMG_X0 + 4);
        @(negedge clk);
        if (dut.frame_backlight !== 3'd3 || rgb !== 24'h123456)
            $fatal(1, "backlight changed midway through scan-out");
        set_light(0);
        check_pixels(24'h071522, 24'h010102);
        set_light(1);
        check_pixels(24'h0b1f34, 24'h010202);
        set_light(2);
        check_pixels(24'h0e2a45, 24'h020203);
        set_light(4);
        check_pixels(24'h14395f, 24'h020304);
        set_light(5);
        check_pixels(24'h163e67, 24'h020405);
        set_light(3);
        check_pixels(24'h123456, 24'h020304);
        for (integer i = 0; i < 256; i = i + 1) begin
            if (dut.backlight_channel[0].curve_rom[768 + i] !== i[7:0])
                $fatal(1, "neutral backlight changed channel value %0d", i);
        end
        $display("PASS startup, atomic frame handoff, idle scan-out and all backlight settings");
        $finish;
    end

    initial begin
        #300000000;
        $fatal(1, "video test timed out");
    end
endmodule
