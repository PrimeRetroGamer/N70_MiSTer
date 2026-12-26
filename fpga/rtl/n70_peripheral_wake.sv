// SPDX-License-Identifier: GPL-3.0-or-later
// The monitor's wake (FPGA-to-HPS SPI 75): set by a rising DMT or keypad level, held until the monitor
// acknowledges it (bridge TIMER_ACK).
module n70_peripheral_wake (
	input            clk, reset, ack_wake,
	input      [2:0] levels,
	output reg       wake
);
reg [2:0] previous_levels;
always @(posedge clk) begin
	if (reset) begin
		previous_levels <= 0;
		wake <= 0;
	end else begin
		previous_levels <= levels;
		if (|(levels & ~previous_levels))
			wake <= 1;
		else if (ack_wake)
			wake <= 0;
	end
end
endmodule
