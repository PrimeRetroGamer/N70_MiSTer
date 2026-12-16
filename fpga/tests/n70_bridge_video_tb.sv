// SPDX-License-Identifier: GPL-3.0-or-later
module n70_bridge_video_tb;
    reg clk = 0, reset = 1, core_reset = 0;
    always #10 clk = ~clk;
    reg [29:0] awaddr = 0;
    reg awvalid = 0, wvalid = 0;
    reg [31:0] wdata = 0;
    wire awready, wready, bvalid;
    reg bready = 1;
    reg [29:0] araddr = 0;
    reg arvalid = 0, rready = 1;
    wire arready, rvalid;
    wire [31:0] rdata;
    wire fb_managed, fb_ready, copy_start, boot_hold;
    wire [2:0] backlight;
    reg restart = 0, reinsert = 0;
    reg [3:0] battery_mode = 0;
    reg [7:0] opts = 0;
    reg battery_menu_open = 0;
    wire restart_req, reinsert_req;
    wire [31:0] fb_base;
    wire [28:0] copy_src, copy_dst;
    wire [15:0] copy_length;
    reg copy_busy = 0, finish_copy = 0;
    integer published = 0, page, delay;

    n70_bridge bridge (
        .clk(clk), .reset(reset), .core_reset(core_reset),
        .awaddr(awaddr), .awvalid(awvalid), .awready(awready),
        .wdata(wdata), .wstrb(4'hf), .wvalid(wvalid), .wready(wready),
        .bresp(), .bvalid(bvalid), .bready(bready),
        .araddr(araddr), .arsize(3'd2), .arvalid(arvalid), .arready(arready),
        .rdata(rdata), .rresp(), .rvalid(rvalid), .rready(rready),
        .keys_hps(28'd0), .opts(opts), .battery_mode(battery_mode), .cpu_speed(3'd0), .battery_menu_open(battery_menu_open),
        .restart(restart), .reinsert(reinsert),
        .dev_reset(), .irq(), .timer_wake(), .restart_req(restart_req), .reinsert_req(reinsert_req),
        .nd_busy(1'b0), .nd_burstcnt(), .nd_addr(), .nd_dout(64'd0),
        .nd_dout_ready(1'b0), .nd_rd(), .nd_din(), .nd_be(), .nd_we(),
        .aud_en(), .aud_stereo(), .aud_prime(), .aud_step(), .aud_wr(),
        .aud_rd(18'd0), .aud_under(32'd0),
        .midi_en(), .midi_prime(), .midi_wr(), .midi_rd(18'd0), .midi_under(32'd0),
        .copy_start(copy_start), .copy_src(copy_src), .copy_dst(copy_dst), .copy_length(copy_length), .copy_expand(),
        .copy_busy(copy_busy), .fb_reading_base(32'd0),
        .fb_frames(16'd0), .fb_base(fb_base),
        .fb_managed(fb_managed), .fb_ready(fb_ready),
        .boot_hold(boot_hold), .backlight(backlight)
    );

    always @(posedge clk) begin
        if (fb_ready) published <= published + 1;
        if (copy_start) begin
            if (copy_src != (32'h30e00000 >> 3) ||
                copy_dst != (32'h38880000 >> 3) || copy_length != 16'h4800)
                $fatal(1, "wrong LCD copy configuration");
            copy_busy <= 1;
        end
        if (finish_copy) copy_busy <= 0;
    end

    task start_write(input [29:0] address, input [31:0] value);
        @(negedge clk);
        awaddr = address;
        wdata = value;
        awvalid = 1;
        wvalid = 1;
        @(posedge clk);
        if (!awready || !wready)
            $fatal(1, "AXI did not accept the setup");
        @(negedge clk);
        awvalid = 0;
        wvalid = 0;
    endtask

    task put(input [7:0] address, input [31:0] value);
        start_write(30'h100000 + {22'd0, address}, value);
        wait (bvalid);
        @(negedge clk);
        @(negedge clk);
    endtask

    task start_read(input [29:0] address);
        @(negedge clk);
        araddr = address;
        arvalid = 1;
        @(posedge clk);
        if (!arready) $fatal(1, "AXI did not accept the read");
        @(negedge clk) arvalid = 0;
    endtask

    initial begin
        repeat (8) @(negedge clk);
        reset = 0;
        if (!boot_hold)
            $fatal(1, "the screen must stay black until the first frame");
        opts = 8'hA8; // JIT off, accelerated audio and fine Java clock
        start_read(30'h100040);
        wait (rvalid);
        if (rdata !== 32'h000000A8)
            $fatal(1, "fine Java clock was not visible in OPTS");
        @(negedge clk);
        opts = 8'h28;
        start_read(30'h100040);
        wait (rvalid);
        if (rdata !== 32'h00000028)
            $fatal(1, "original clock did not clear only its option bit");
        @(negedge clk);
        opts = 0;
        if (backlight !== 3'd3)
            $fatal(1, "reset did not select neutral backlight");
        put(8'h78, 0);
        start_read(30'h100078);
        wait (rvalid);
        if (backlight !== 3'd0 || rdata !== 0)
            $fatal(1, "backlight-off did not latch or read back");
        put(8'h78, 5);
        put(8'h78, 6);
        if (backlight !== 3'd5)
            $fatal(1, "invalid backlight setting was accepted");
        put(8'h24, 32'h38800020);
        if (boot_hold || fb_managed || published != 0 || fb_base != 32'h38800020)
            $fatal(1, "a plain framebuffer base did not select repeated scan-out");
        put(8'h70, 32'h38840020);
        if (!fb_managed || published != 1 || fb_base != 32'h38840020)
            $fatal(1, "CPU frame-ready write did not publish");
        put(8'h54, 32'h30e00000);
        put(8'h58, 32'h38880000);
        put(8'h5c, 32'h80004800);
        put(8'h58, 32'h38800000);
        if (!copy_busy || copy_dst != (32'h38880000 >> 3) ||
            fb_base != 32'h38840020 || published != 1)
            $fatal(1, "copy published early or its active destination changed");
        finish_copy = 1;
        @(negedge clk) finish_copy = 0;
        repeat (2) @(negedge clk);
        if (published != 1 || fb_base != 32'h38840020)
            $fatal(1, "copy completion published without a monitor write");
        put(8'h70, 32'h38880023);
        if (published != 2 || fb_base != 32'h38880023)
            $fatal(1, "monitor did not publish the completed RGB565 frame");
        put(8'h0c, 1);
        if (!boot_hold || fb_managed || backlight !== 3'd3)
            $fatal(1, "guest device reset left old video enabled");
        put(8'h5c, 32'h80004800);
        restart = 1;
        reinsert = 1;
        @(negedge clk) begin restart = 0; reinsert = 0; end
        if (!restart_req || !reinsert_req) $fatal(1, "OSD requests were not latched for the controller");
        battery_mode = 4'd7;
        @(negedge clk);
        battery_menu_open = 1;
        battery_mode = 4'd8;
        start_read(30'h100040);
        wait (rvalid);
        if (rdata !== 32'h00001f00)
            $fatal(1, "cycling past Simulate changed the battery while the OSD was open");
        @(negedge clk);
        battery_mode = 4'd9;
        start_read(30'h100040);
        wait (rvalid);
        if (rdata !== 32'h00001f00)
            $fatal(1, "Charging became active before the OSD closed");
        @(negedge clk);
        battery_menu_open = 0;
        start_read(30'h100040);
        wait (rvalid);
        if (rdata !== 32'h00002700)
            $fatal(1, "Battery selection changed restart or reinsert bits");
        put(8'h40, 32'h00000100);
        if (restart_req || !reinsert_req) $fatal(1, "clearing restart changed the reinsert latch");
        put(8'h40, 32'h00000200);
        if (reinsert_req) $fatal(1, "controller could not clear the reinsert request");
        put(8'h74, 0);
        finish_copy = 1;
        @(negedge clk) finish_copy = 0;
        repeat (2) @(negedge clk);
        if (!boot_hold || fb_managed || published != 2)
            $fatal(1, "a finished copy published a frame or ended the boot hold");
        put(8'h70, 32'h38840020);
        if (boot_hold || !fb_managed || published != 3)
            $fatal(1, "the first frame-ready write did not end the boot hold");
        // DDR may stop responding before Main replaces the FPGA bitstream.
        // Leave the transport live while resetting only the core and its devices.
        force bridge.n_ack = 0;
        rready = 0;
        start_read(30'h000BC000);
        repeat (3) @(negedge clk);
        if (!bridge.rpend || rvalid) $fatal(1, "fixture did not stall the NAND read");
        core_reset = 1;
        repeat (3) @(negedge clk);
        if (!rvalid || rdata !== 0 || !boot_hold)
            $fatal(1, "core reset did not complete the outstanding read");
        rready = 1;
        repeat (2) @(negedge clk);
        start_read(30'h00100000);
        if (!rvalid || rdata !== 0) $fatal(1, "probe found a live core during reset");
        repeat (2) @(negedge clk);

        core_reset = 0;
        bready = 0;
        start_write(30'h000BC000, 32'h12345678);
        repeat (3) @(negedge clk);
        if (!bridge.wpend || bvalid) $fatal(1, "fixture did not stall the NAND write");
        core_reset = 1;
        repeat (3) @(negedge clk);
        if (!bvalid) $fatal(1, "core reset did not complete the outstanding write");
        bready = 1;
        repeat (2) @(negedge clk);
        put(8'h70, 32'h38840020);
        if (!boot_hold || fb_managed) $fatal(1, "core reset accepted a display write");
        core_reset = 0;
        release bridge.n_ack;
        start_read(30'h00100000);
        if (!rvalid || rdata !== 32'h4E373043) $fatal(1, "bridge did not resume after reset");
        // a device page or timer answers some cycles after it took the read: a reset in any of them must not lose it
        repeat (4200) @(negedge clk);
        for (page = 0; page < 4; page = page + 1)
            for (delay = 0; delay < 6; delay = delay + 1) begin
                start_read(page == 0 ? 30'h000EC000 : page == 1 ? 30'h000E0000 :
                           page == 2 ? 30'h000E1000 : 30'h000B1000);
                repeat (delay) @(negedge clk);
                core_reset = 1;
                repeat (8) @(negedge clk);
                if (bridge.rpend) $fatal(1, "core reset %0d cycles into a read of page %0d lost it", delay, page);
                core_reset = 0;
                repeat (2) @(negedge clk);
            end
        $display("PASS frame-ready, phone restart, and stock reset during device reads and stalled NAND writes");
        $finish;
    end
    initial begin
        repeat (10000) @(posedge clk);
        $fatal(1, "bridge video test timed out");
    end
endmodule
