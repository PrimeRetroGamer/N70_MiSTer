// SPDX-License-Identifier: GPL-3.0-or-later
// OMAP MPUIO keypad (guest PA 0xFFFB5000), as ekeyp.dll and the kernel use it (hps/mon/dev.c):
//   +0x10 KBR_LATCH  row bits 0-6, 0 = a key in that row is down in a driven column (read only)
//   +0x14 KBC        column bits, 0 = column driven (ekeyp scans with 7E/7D/7B/77, idle 0)
//   +0x20 KBD_INT    bit 0: a key is down in a driven column (read only)
//   +0x28 KBD_MASKIT bit 0 masks the interrupt
// irq is the interrupt level (IH2 line 1): a key down in a driven column and not masked.
// The rest of the page is the MPUIO block (GPIO output +0x04, direction +0x08, edge and mask words the kernel
// sets at boot and updates read-modify-write): every other word keeps what was last written, as the monitor's
// io.c answered.
module n70_keypad
(
	input             clk,
	input             reset,

	input      [27:0] keys,         // bit row * 4 + col

	input       [7:0] addr,         // byte offset in the page
	input             wr,
	input       [3:0] wstrb,
	input      [31:0] wdata,
	output reg [31:0] rdata,

	output            irq
);

reg [6:0] kbc;
reg       mask;

reg [6:0] rows;
integer i;
always @(*) begin
	rows = 7'd0;
	for (i = 0; i < 28; i = i + 1)
		if (keys[i] && !kbc[i % 4])
			rows[i / 4] = 1'b1;
end

reg [31:0] mem [0:63];
integer j;
always @(posedge clk) begin
	if (reset) begin
		kbc  <= 7'h7F;
		mask <= 1'b1;
		for (j = 0; j < 64; j = j + 1)
			mem[j] <= 32'd0;
	end else if (wr) begin
		if (addr == 8'h14 && wstrb[0]) kbc  <= wdata[6:0];
		if (addr == 8'h28 && wstrb[0]) mask <= wdata[0];
		for (j = 0; j < 4; j = j + 1)
			if (wstrb[j]) mem[addr[7:2]][8*j +: 8] <= wdata[8*j +: 8];
	end
end

always @(*) begin
	case (addr)
		8'h10:   rdata = {24'd0, 1'b1, ~rows};
		8'h14:   rdata = {25'd0, kbc};
		8'h20:   rdata = {31'd0, |rows};
		8'h28:   rdata = {31'd0, mask};
		default: rdata = mem[addr[7:2]];
	endcase
end

assign irq = |rows & ~mask;

endmodule
