// SPDX-License-Identifier: GPL-3.0-or-later
// One OMAP MPU timer (control, load and value words), counting at 12 MHz. Three of them sit on the IH1 page
// (rtl/n70_devpages.sv); expired pulses once per count through zero.
module n70_mpu_timer (
	input             clk, reset, wr,
	input      [3:0]  offset, wstrb,
	input      [31:0] wdata,
	output reg [31:0] rdata,
	output            expired
);
reg [4:0] phase;
reg [31:0] control, reload, value;
reg [7:0] prescale;
wire [5:0] next_phase = {1'b0, phase} + 6'd6;
wire count_clk = next_phase >= 6'd25;  // 12 MHz from 50 MHz
wire [5:0] wrapped_phase = next_phase - 6'd25;
wire [7:0] mask = 8'hFF >> (3'd7 - control[4:2]);
wire step = control[0] && count_clk && (prescale & mask) == mask;
wire [31:0] byte_mask = {{8{wstrb[3]}}, {8{wstrb[2]}}, {8{wstrb[1]}}, {8{wstrb[0]}}};
wire [31:0] next_control = (control & ~byte_mask) | (wdata & byte_mask);
wire [31:0] next_reload = (reload & ~byte_mask) | (wdata & byte_mask);
assign expired = step && value == 0;

always @* begin
	case (offset)
		4'h0: rdata = control;
		4'h4: rdata = reload;
		4'h8: rdata = value;
		default: rdata = 0;
	endcase
end

always @(posedge clk) begin
	if (reset) begin
		phase <= 0;
		control <= 0;
		reload <= 0;
		value <= 0;
		prescale <= 0;
	end else begin
		phase <= count_clk ? wrapped_phase[4:0] : next_phase[4:0];
		if (count_clk && control[0])
			prescale <= (prescale + 8'd1) & mask;
		if (step) begin
			if (value != 0)
				value <= value - 32'd1;
			else if (control[1] && reload != 0)
				value <= reload;
			else
				control[0] <= 0;
		end
		if (wr && offset == 4'h0) begin
			control <= next_control;
			if (next_control[0] && !control[0]) begin
				value <= reload;
				prescale <= 0;
			end
		end
		if (wr && offset == 4'h4) begin
			reload <= next_reload;
			value <= next_reload;
		end
	end
end
endmodule
