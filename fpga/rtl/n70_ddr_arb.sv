// SPDX-License-Identifier: GPL-3.0-or-later
// Two clients on MiSTer's DDRAM port. Each client sees an ordinary DDRAM port (it holds RD or WE until
// BUSY is low) and must have at most one transaction in flight: reads or writes of any burst length.
// A client owns the port until the last read beat returns or the last write beat is accepted; client A (the
// screen reader) wins ties.
module n70_ddr_arb
(
	input             clk,
	input             reset,

	output            a_busy,
	input       [7:0] a_burstcnt,
	input      [28:0] a_addr,
	output     [63:0] a_dout,
	output            a_dout_ready,
	input             a_rd,
	input      [63:0] a_din,
	input       [7:0] a_be,
	input             a_we,

	output            b_busy,
	input       [7:0] b_burstcnt,
	input      [28:0] b_addr,
	output     [63:0] b_dout,
	output            b_dout_ready,
	input             b_rd,
	input      [63:0] b_din,
	input       [7:0] b_be,
	input             b_we,

	input             DDRAM_BUSY,
	output      [7:0] DDRAM_BURSTCNT,
	output     [28:0] DDRAM_ADDR,
	input      [63:0] DDRAM_DOUT,
	input             DDRAM_DOUT_READY,
	output            DDRAM_RD,
	output     [63:0] DDRAM_DIN,
	output      [7:0] DDRAM_BE,
	output            DDRAM_WE
);

localparam NONE = 2'd0, A = 2'd1, B = 2'd2;
reg [1:0] own;
reg       rdwait, writing;
reg [7:0] left;

wire sa = own == A, sb = own == B;
assign DDRAM_BURSTCNT = sb ? b_burstcnt : a_burstcnt;
assign DDRAM_ADDR     = sb ? b_addr : a_addr;
assign DDRAM_DIN      = sb ? b_din : a_din;
assign DDRAM_BE       = sb ? b_be : a_be;
assign DDRAM_RD       = (sa & a_rd) | (sb & b_rd);
assign DDRAM_WE       = (sa & a_we) | (sb & b_we);

assign a_busy = ~sa | DDRAM_BUSY;
assign b_busy = ~sb | DDRAM_BUSY;
assign a_dout = DDRAM_DOUT;
assign b_dout = DDRAM_DOUT;
assign a_dout_ready = sa & DDRAM_DOUT_READY;
assign b_dout_ready = sb & DDRAM_DOUT_READY;

always @(posedge clk) begin
	if (reset) begin
		own    <= NONE;
		rdwait <= 1'b0;
		writing <= 1'b0;
	end else if (own == NONE) begin
		if (a_rd | a_we)
			own <= A;
		else if (b_rd | b_we)
			own <= B;
	end else if (!rdwait && !writing && !DDRAM_RD && !DDRAM_WE) begin
		// the owner withdrew its request before it was taken (n70_nand's dirty-map write, cut short by a device
		// reset): without this the port would wait for it forever
		own <= NONE;
	end else begin
		if (!rdwait && !DDRAM_BUSY) begin
			if (DDRAM_RD && !writing) begin
				rdwait <= 1'b1;
				left   <= DDRAM_BURSTCNT;
			end else if (DDRAM_WE) begin
				if (writing ? left == 1 : DDRAM_BURSTCNT == 1) begin
					writing <= 1'b0;
					own <= NONE;
				end else begin
					writing <= 1'b1;
					left <= (writing ? left : DDRAM_BURSTCNT) - 8'd1;
				end
			end
		end
		if (rdwait && DDRAM_DOUT_READY) begin
			left <= left - 1'd1;
			if (left == 8'd1) begin
				rdwait <= 1'b0;
				own    <= NONE;
			end
		end
	end
end

endmodule
