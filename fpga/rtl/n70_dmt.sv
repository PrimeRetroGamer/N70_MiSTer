// SPDX-License-Identifier: GPL-3.0-or-later
// One OMAP dual-mode timer, counting on tick (32768 Hz). Two of them sit on page 0xFFFB1000 (rtl/n70_timers.sv).
module n70_dmt (
	input             clk, reset, tick, write_reg,
	input      [9:0]  offset,
	input      [3:0]  strb,
	input      [31:0] data,
	output reg [31:0] rdata,
	output            irq
);
localparam [9:0] SYSSTATUS = 10'h014, TISR = 10'h018, TIER = 10'h01C, TCLR = 10'h024, TCRR = 10'h028,
	TLDR = 10'h02C, TTGR = 10'h030, TWPS = 10'h034, TMAR = 10'h038;
reg [31:0] control, enable_irq, reload, count, match_value;
reg [2:0] status;
reg [7:0] fraction;
wire [7:0] prescale_mask = 8'hFF >> (3'd7 - control[4:2]);
wire step = tick && control[0] && (!control[5] || (fraction & prescale_mask) == prescale_mask);
wire overflow = step && (&count);
// One match event when the count reaches TMAR (or TMAR is set to the count), as on the OMAP: not again
// while the count stays at or leaves the value.
wire match_equal = control[6] && count == match_value;
reg match_equal_q;
wire match_event = match_equal && !match_equal_q;
wire [2:0] clear_status = write_reg && offset == TISR && strb[0] ? data[2:0] : 3'b0;
// A sub-word write changes only the bytes it covers.
function [31:0] merge(input [31:0] old);
	merge = {strb[3] ? data[31:24] : old[31:24], strb[2] ? data[23:16] : old[23:16],
			 strb[1] ? data[15:8] : old[15:8], strb[0] ? data[7:0] : old[7:0]};
endfunction
assign irq = |(status & enable_irq[2:0]);

always @* begin
	case (offset)
		SYSSTATUS: rdata = 1;
		TISR: rdata = {29'd0, status};
		TIER: rdata = enable_irq;
		TCLR: rdata = control;
		TCRR: rdata = count;
		TLDR: rdata = reload;
		TWPS: rdata = 0;
		TMAR: rdata = match_value;
		default: rdata = 0;
	endcase
end

always @(posedge clk) begin
	if (reset) begin
		control <= 0;
		enable_irq <= 0;
		reload <= 0;
		count <= 0;
		match_value <= 0;
		fraction <= 0;
		status <= 0;
		match_equal_q <= 0;
	end else begin
		match_equal_q <= match_equal;
		status <= (status | {1'b0, overflow, match_event}) & ~clear_status;
		if (tick && control[0])
			fraction <= control[5] ? (fraction + 8'd1) & prescale_mask : 8'd0;
		if (step) begin
			if (!overflow)
				count <= count + 32'd1;
			else if (control[1])
				count <= reload;
			else
				control[0] <= 0;
		end
		if (write_reg) begin
			case (offset)
				TIER: enable_irq <= merge(enable_irq);
				TCLR: control <= merge(control);
				TCRR: count <= merge(count);
				TLDR: reload <= merge(reload);
				TTGR: count <= reload;
				TMAR: match_value <= merge(match_value);
				default: ;
			endcase
		end
	end
end
endmodule
