// SPDX-License-Identifier: GPL-3.0-or-later
// Audio out: a 256 KB ring of 16-bit PCM in DDR (BASE), written by the monitor (mon/audio.c), played at 48 kHz
// with linear interpolation (STEP = input rate * 2^32 / 48000), mono or stereo. The player is
// rtl/n70_audio_play.sv; this adds the held DDRAM request the arbiter (rtl/n70_ddr_arb.sv) expects.
//
// Registers (rtl/n70_bridge.sv): CTL bit 0 EN (rising: RD := WR), bit 1 stereo, bits 31-16 prime (64-bit words
// that must be queued before play starts or restarts after an underrun); STEP; WR (byte offset the monitor
// has written up to); RD (byte offset played up to, read only); UNDER (underruns, read only).
module n70_audio #(parameter integer CLK_HZ = 50000000, parameter [31:0] BASE = 32'h38E00000)
(
	input             clk,
	input             reset,
	input             srst,

	input             en,
	input             stereo,
	input      [15:0] prime,
	input      [31:0] step,
	input      [17:0] wr,
	output     [17:0] rd,
	output     [31:0] under,

	input             DDRAM_BUSY,
	output      [7:0] DDRAM_BURSTCNT,
	output     [28:0] DDRAM_ADDR,
	input      [63:0] DDRAM_DOUT,
	input             DDRAM_DOUT_READY,
	output            DDRAM_RD,
	output     [63:0] DDRAM_DIN,
	output      [7:0] DDRAM_BE,
	output            DDRAM_WE,

	output     [15:0] audio_l,
	output     [15:0] audio_r
);

// the player pulses ddr_rd once when ddr_busy is low and waits for ddr_valid; the arbiter wants RD held until
// BUSY is low (it keeps BUSY high until it grants the port), so hold the request here
wire        p_rd;
wire [28:0] p_word;
reg         req;
reg  [28:0] req_addr;

always @(posedge clk) begin
	if (reset)
		req <= 1'b0;
	else if (p_rd) begin
		req      <= 1'b1;
		req_addr <= p_word;
	end else if (req && !DDRAM_BUSY)
		req <= 1'b0;
end

assign DDRAM_RD       = req;
assign DDRAM_ADDR     = req_addr;
assign DDRAM_BURSTCNT = 8'd1;
assign DDRAM_DIN      = 64'd0;
assign DDRAM_BE       = 8'hFF;
assign DDRAM_WE       = 1'b0;

n70_audio_play #(.CLK_HZ(CLK_HZ), .BASE(BASE)) play
(
	.clk(clk),
	.rst(reset),
	.srst(srst),
	.en(en),
	.stereo(stereo),
	.prime(prime),
	.step(step),
	.wr(wr),
	.rd(rd),
	.under(under),
	.ddr_rd(p_rd),
	.ddr_word(p_word),
	.ddr_busy(req),
	.ddr_valid(DDRAM_DOUT_READY),
	.ddr_rdata(DDRAM_DOUT),
	.audio_l(audio_l),
	.audio_r(audio_r)
);

endmodule
