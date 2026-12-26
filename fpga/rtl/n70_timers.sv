// SPDX-License-Identifier: GPL-3.0-or-later
// The page of the two OMAP dual-mode timers, 0xFFFB1000 (rtl/n70_dmt.sv).
module n70_timers (
	input             clk, reset, wr, rd,
	input      [11:0] addr,
	input      [3:0]  wstrb,
	input      [31:0] wdata,
	output     [1:0]  levels,
	output reg [31:0] rdata
);
// 50 MHz : 32768 Hz = 390625 : 256, shared between both timers.
reg [18:0] phase;
wire [19:0] next_phase = {1'b0, phase} + 20'd256;
wire tick = next_phase >= 20'd390625;
wire [19:0] wrapped_phase = next_phase - 20'd390625;
always @(posedge clk)
	if (reset) phase <= 0;
	else phase <= tick ? wrapped_phase[18:0] : next_phase[18:0];

// Keep the rest of the mapped page as ordinary read-back, as in io.c.
reg [31:0] mem_data, live_data;
reg read_live, initializing;
reg [9:0] init_word;
wire aligned = addr[1:0] == 0;
wire [1:0] slot = addr[11:10];
wire [9:0] offset = addr[9:0];
wire timer_slot = slot == 1 || slot == 3;
wire live_reg = (offset == 10'h014 || offset == 10'h018 || offset == 10'h01C ||
				 offset == 10'h024 || offset == 10'h028 || offset == 10'h02C ||
				 offset == 10'h034 || offset == 10'h038);
wire [31:0] first_data, second_data;
n70_dmt first(clk, reset, tick, wr && aligned && slot == 1, offset, wstrb, wdata, first_data, levels[0]);
n70_dmt second(clk, reset, tick, wr && aligned && slot == 3, offset, wstrb, wdata, second_data, levels[1]);

// A single write address per byte lane lets Quartus infer block RAM.
wire [9:0] write_word = initializing ? init_word : addr[11:2];
wire [31:0] write_data = initializing ? 32'd0 : wdata;
wire [3:0] write_mask = reset ? 4'd0 : initializing ? 4'hF : wr ? wstrb : 4'd0;
reg read_init;
genvar lane;
generate
	for (lane = 0; lane < 4; lane = lane + 1) begin : readback_lane
		(* ramstyle = "M10K,no_rw_check" *) reg [7:0] lane_mem [0:1023];
		always @(posedge clk) begin
			if (write_mask[lane])
				lane_mem[write_word] <= write_data[lane*8 +: 8];
			if (rd)
				mem_data[lane*8 +: 8] <= lane_mem[addr[11:2]];
		end
	end
endgenerate
always @(posedge clk) begin
	if (reset) begin
		init_word <= 0;
		initializing <= 1;
	end else if (initializing) begin
		init_word <= init_word + 10'd1;
		if (&init_word) initializing <= 0;
	end
	if (rd) begin
		read_init <= initializing;
		live_data <= slot == 1 ? first_data : second_data;
		read_live <= aligned && timer_slot && live_reg;
	end
end
always @* rdata = read_live ? live_data : read_init ? 32'd0 : mem_data;
endmodule
