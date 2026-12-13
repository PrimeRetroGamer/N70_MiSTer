// SPDX-License-Identifier: GPL-3.0-or-later
module n70_ddr_copy_tb;
    reg clk = 0, reset = 1, start = 0;
    always #10 clk = ~clk;
    reg [28:0] source, destination;
    reg [15:0] length;
    wire busy, done;
    wire cp_busy, cp_rd, cp_we, cp_ready;
    wire [7:0] cp_count;
    wire [28:0] cp_addr;
    wire [63:0] cp_rdata, cp_wdata;
    wire rd, we, urgent_busy, urgent_valid;
    wire [7:0] count, mask;
    wire [28:0] addr;
    wire [63:0] wdata;
    reg urgent_rd = 0;

    reg [63:0] memory [0:1023];
    reg [63:0] rdata = 0;
    reg ready = 0;
    reg [15:0] cycle = 0;
    integer read_left = 0, read_at = 0, write_left = 0, write_at = 0;
    wire stalled = cycle[2:0] == 3 || cycle[2:0] == 4;
    integer urgent_returns = 0;

    n70_ddr_copy dma (
        .clk(clk), .reset(reset), .start(start), .source(source), .destination(destination),
        .length(length), .expand(1'b0), .busy(busy), .done(done), .ddr_busy(cp_busy), .burstcnt(cp_count),
        .address(cp_addr), .read_data(cp_rdata), .read_valid(cp_ready), .rd(cp_rd),
        .write_data(cp_wdata), .we(cp_we)
    );
    n70_ddr_arb arb (
        .clk(clk), .reset(reset),
        .a_busy(urgent_busy), .a_burstcnt(8'd1), .a_addr(29'd999),
        .a_dout(), .a_dout_ready(urgent_valid), .a_rd(urgent_rd),
        .a_din(64'd0), .a_be(8'd0), .a_we(1'b0),
        .b_busy(cp_busy), .b_burstcnt(cp_count), .b_addr(cp_addr),
        .b_dout(cp_rdata), .b_dout_ready(cp_ready), .b_rd(cp_rd),
        .b_din(cp_wdata), .b_be(8'hff), .b_we(cp_we),
        .DDRAM_BUSY(stalled), .DDRAM_BURSTCNT(count), .DDRAM_ADDR(addr),
        .DDRAM_DOUT(rdata), .DDRAM_DOUT_READY(ready), .DDRAM_RD(rd),
        .DDRAM_DIN(wdata), .DDRAM_BE(mask), .DDRAM_WE(we)
    );

    always @(posedge clk) begin
        cycle <= cycle + 1'd1;
        ready <= 0;
        if (urgent_rd && !urgent_busy)
            urgent_rd <= 0;
        if (urgent_valid)
            urgent_returns <= urgent_returns + 1;
        if (read_left && !stalled) begin
            rdata <= memory[read_at];
            ready <= 1;
            read_at <= read_at + 1;
            read_left <= read_left - 1;
        end
        if (!stalled && rd) begin
            if (read_left || write_left || addr[5:0] + count > 64)
                $fatal(1, "read overlaps a pending burst or crosses boundary");
            read_at <= addr;
            read_left <= count;
        end
        if (!stalled && we) begin
            if (read_left || mask != 8'hff)
                $fatal(1, "invalid write");
            if (write_left) begin
                memory[write_at] <= wdata;
                write_at <= write_at + 1;
                write_left <= write_left - 1;
            end else begin
                if (addr[5:0] + count > 64)
                    $fatal(1, "write crosses boundary");
                memory[addr] <= wdata;
                write_at <= addr + 1;
                write_left <= count - 1;
            end
        end
    end

    task transfer(input integer from, dest, words, input bit interrupt_write);
        integer i;
        begin
            @(negedge clk);
            source = from;
            destination = dest;
            length = words;
            start = 1;
            @(negedge clk) start = 0;
            if (interrupt_write) begin
                wait (write_left > 3);
                @(negedge clk) urgent_rd = 1;
            end
            wait (done);
            wait (!busy);
            @(negedge clk);
            for (i = 0; i < words; i = i + 1)
                if (memory[dest+i] !== memory[from+i])
                    $fatal(1, "copy mismatch at offset %0d", i);
            if (write_left || read_left)
                $fatal(1, "copy finished with outstanding DDR work");
        end
    endtask

    integer i;
    initial begin
        for (i = 0; i < 1024; i = i + 1)
            memory[i] = 64'hfeabbccddaee1279 ^ (i * 64'h32156548973139);
        repeat (8) @(negedge clk);
        reset = 0;
        transfer(4, 388, 128, 1);
        transfer(388, 784, 128, 0);
        transfer(4, 600, 4, 0);
        if (urgent_returns != 1)
            $fatal(1, "other DDR client lost its read");
        $display("PASS DDR copies across burst boundaries with stalls and another client");
        $finish;
    end
    initial begin
        repeat (10000) @(posedge clk);
        $fatal(1, "copy test timed out");
    end
endmodule
