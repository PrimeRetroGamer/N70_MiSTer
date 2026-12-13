// SPDX-License-Identifier: GPL-3.0-or-later
// OMAP NAND controller page (guest 0xFFFBC000, controller at +0xC00) with the chip in DDR.
// Behaviour as hps/mon/ext.c:
//   +0x08 packed address: reads/programs row above bit 8, column bits 0-7; erase: first row byte in
//         bits 0-7, the others above bit 8
//   +0x20/+0x24 command: FF reset, 90 ID (EC 36), 00/01/50 read area 0/256/512, 80 program setup,
//         10 program (bits only clear), 60 + D0 erase a 32-page block, 70 status (C0 ok, C1 fail)
//   +0x04/+0x54 data port / FIFO: 1, 2 or 4 bytes per access, the cursor advances by the size
//   +0x18 FIFO status (4 reading, 8 program setup), +0x1C/+0x68 ready (1), +0x2C ECC (0x0FFF0FFF)
//   +0xF0 (not OMAP; the monitor's fast reads, hps/mon/guest.c nand_fast): reads {readable, 0, page in
//         bits 26-10, cursor in bits 9-0}, readable = a read command's page is loaded; a write moves the
//         cursor on by wdata[9:0] (up to 528), as that many data bytes read would
// Every other word of the page keeps what was last written (as the monitor's io.c answered).
//
// Chip: 131072 pages of 528 bytes at DDR 0x39000000. A read or program command loads the page into a
// buffer first; the bus request is held (no ack) until the work is done, so the guest just waits on the
// access. Programs and erases set the block's byte in the autosave map at DDR 0x385FE000.
module n70_nand
(
	input             clk,
	input             reset,

	input             req,          // held until ack
	input             we,
	input      [11:0] addr,         // byte offset in the page
	input       [2:0] size,         // reads: AXI size (0 byte, 1 half, 2 word)
	input       [3:0] wstrb,
	input      [31:0] wdata,
	output reg        ack,
	output reg [31:0] rdata,

	input             ddr_busy,
	output reg  [7:0] ddr_burstcnt,
	output reg [28:0] ddr_addr,
	input      [63:0] ddr_dout,
	input             ddr_dout_ready,
	output reg        ddr_rd,
	output reg [63:0] ddr_din,
	output reg  [7:0] ddr_be,
	output reg        ddr_we
);

localparam [28:0] CHIP  = 29'h07200000;    // 0x39000000 >> 3
localparam [28:0] DIRTY = 29'h070BFC00;    // 0x385FE000 >> 3
localparam        PBEATS = 66;              // 528 / 8

///////////////////////////// read-back words (block RAM, one cycle to read)

// One array per byte lane: Quartus 17 builds a single array with byte writes out of logic.
// The state machine never uses a word read in the cycle it is written.
wire [31:0] mem_q;
reg   [9:0] mem_a;
reg         mem_we;
reg  [31:0] mem_wd;
reg   [3:0] mem_be;
genvar k;
generate
	for (k = 0; k < 4; k = k + 1) begin : mem_lane
		(* ramstyle = "M10K, no_rw_check" *) reg [7:0] ram [0:1023];
		reg [7:0] q;
		always @(posedge clk) begin
			if (mem_we && mem_be[k]) ram[mem_a] <= mem_wd[8*k +: 8];
			q <= ram[mem_a];
		end
		assign mem_q[8*k +: 8] = q;
	end
endgenerate

///////////////////////////// page buffer: 66 x 64 bits, byte writes

reg   [6:0] pb_ra, pb_wa;
wire [63:0] pb_q;
reg  [63:0] pb_wd;
reg   [7:0] pb_be;
generate
	for (k = 0; k < 8; k = k + 1) begin : pb_lane
		(* ramstyle = "M10K, no_rw_check" *) reg [7:0] ram [0:PBEATS-1];
		reg [7:0] q;
		always @(posedge clk) begin
			if (pb_be[k]) ram[pb_wa] <= pb_wd[8*k +: 8];
			q <= ram[pb_ra];
		end
		assign pb_q[8*k +: 8] = q;
	end
endgenerate

///////////////////////////// controller state

reg [31:0] address;
reg  [7:0] command;
reg  [9:0] cursor;
reg [16:0] page;
reg  [9:0] area;
reg  [7:0] status;
reg  [9:0] npend;
reg        ovf;
reg        valid_page;              // row was in range at the last setup command
reg        loaded;                  // pbuf holds 'page'

wire [7:0] off = addr[7:0];
wire       in_ctl = addr[11:8] == 4'hC;
wire       is_data = in_ctl && (off == 8'h04 || off == 8'h54);
function read_area(input [7:0] c);
	read_area = c == 8'h00 || c == 8'h01 || c == 8'h50;
endfunction

wire [28:0] page_beat = CHIP + {page, 6'd0} + {page, 1'b0};   // page * 66

localparam S_IDLE = 4'd0, S_RMEM = 4'd1, S_RDATA = 4'd2, S_RBYTE = 4'd3, S_WDATA = 4'd4, S_WBYTE = 4'd5,
           S_FETCH = 4'd6, S_FWAIT = 4'd7, S_WB = 4'd8, S_WBQ = 4'd9, S_WBW = 4'd10, S_ERASE = 4'd11,
           S_DIRTY = 4'd12, S_DONE = 4'd13, S_WGAP = 4'd14, S_WREAD = 4'd15;
reg  [3:0] st;
reg  [1:0] nb, bi;                  // bytes in this access - 1, byte index
reg [31:0] acc;
reg  [3:0] wl;                      // write lanes left
reg [31:0] wv;
reg [11:0] cnt;
reg [11:0] block;

// the next data byte for reads (nand_byte in ext.c); pb_q holds the word for cursor once the read settles
wire [7:0] pb_byte = pb_q[8*cursor[2:0] +: 8];

task finish;
	begin
		ack <= 1'b1;
		st  <= S_IDLE;
	end
endtask

always @(posedge clk) begin
	mem_we <= 1'b0;
	pb_be  <= 8'd0;
	if (!ddr_busy) begin
		ddr_rd <= 1'b0;
		ddr_we <= 1'b0;
	end
	if (ack)
		ack <= 1'b0;

	if (reset) begin
		st      <= S_IDLE;
		ack     <= 1'b0;
		ddr_rd  <= 1'b0;
		ddr_we  <= 1'b0;
		address <= 32'd0;
		command <= 8'hFF;
		cursor  <= 10'd0;
		page    <= 17'd0;
		area    <= 10'd0;
		status  <= 8'hC0;
		npend   <= 10'd0;
		ovf     <= 1'b0;
		valid_page <= 1'b0;
		loaded  <= 1'b0;
	end else case (st)

	S_IDLE: if (req && !ack) begin
		mem_a <= addr[11:2];
		if (we) begin
			mem_we <= 1'b1;
			mem_wd <= wdata;
			mem_be <= wstrb;
			if (!in_ctl)
				finish();
			else if (is_data) begin
				if (command == 8'h80) begin
					wl <= wstrb;
					wv <= wdata;
					st <= S_WDATA;
				end else
					finish();
			end else if (off == 8'h08) begin
				address <= wdata & {{8{wstrb[3]}}, {8{wstrb[2]}}, {8{wstrb[1]}}, {8{wstrb[0]}}};
				finish();
			end else if (off == 8'hF0) begin
				cursor <= {1'b0, cursor} + wdata[9:0] > 11'd528 ? 10'd528 : cursor + wdata[9:0];
				finish();
			end else if (off == 8'h20 || off == 8'h24) begin
				command <= wdata[7:0];
				case (wdata[7:0])
				8'hFF: begin
					address <= 32'd0; cursor <= 10'd0; page <= 17'd0; area <= 10'd0;
					npend <= 10'd0; status <= 8'hC0; loaded <= 1'b0; valid_page <= 1'b0;
					finish();
				end
				8'h90: begin cursor <= 10'd0; finish(); end
				8'h00, 8'h01, 8'h50, 8'h80: begin
					if (wdata[7:0] != 8'h80)
						area <= wdata[7:0] == 8'h00 ? 10'd0 : wdata[7:0] == 8'h01 ? 10'd256 : 10'd512;
					valid_page <= ! (|address[31:26]);
					page   <= address[25:9];
					cursor <= (wdata[7:0] == 8'h80 ? area : wdata[7:0] == 8'h00 ? 10'd0 :
					           wdata[7:0] == 8'h01 ? 10'd256 : 10'd512) + address[7:0];
					npend  <= 10'd0;
					ovf    <= 1'b0;
					if (|address[31:26]) begin
						loaded <= 1'b0;
						finish();
					end else if (address[25:9] == page && loaded)
						finish();
					else begin
						loaded <= 1'b0;
						st <= S_FETCH;
					end
				end
				8'h10: begin
					if (command == 8'h80) begin
						npend <= 10'd0;
						if (!valid_page || npend == 10'd0 || ovf)
							begin status <= 8'hC1; loaded <= 1'b0; finish(); end
						else begin
							status <= 8'hC0;
							block  <= page[16:5];
							cnt    <= 12'd0;
										st     <= S_WB;
						end
					end else
						begin status <= 8'hC1; finish(); end     // as ext.c: not after 80
				end
				8'hD0: begin
					if (command == 8'h60) begin
						// erase: first row byte in bits 0-7, the others above bit 8
						if (|address[31:18])
							begin status <= 8'hC1; finish(); end
						else begin
							status <= 8'hC0;
							block  <= {address[17:9], address[7:5]};
							cnt    <= 12'd0;
							loaded <= 1'b0;
							st     <= S_ERASE;
						end
					end else
						begin status <= 8'hC1; finish(); end     // not after 60
				end
				8'h60, 8'h70: finish();
				default: begin status <= 8'hC1; finish(); end
				endcase
			end else
				finish();
		end else begin
			// reads
			if (in_ctl && (off == 8'h1C || off == 8'h68)) begin rdata <= 32'd1; finish(); end
			else if (in_ctl && off == 8'h2C) begin rdata <= 32'h0FFF0FFF; finish(); end
			else if (in_ctl && off == 8'hF0) begin
				rdata <= {valid_page && read_area(command) && loaded, 4'd0, page, cursor};
				finish();
			end
			else if (in_ctl && off == 8'h18) begin
				rdata <= read_area(command) ? 32'd4 : command == 8'h80 ? 32'd8 : 32'd0;
				finish();
			end else if (is_data) begin
				nb  <= size == 3'd0 ? 2'd0 : size == 3'd1 ? 2'd1 : 2'd3;
				bi  <= 2'd0;
				acc <= 32'd0;
				pb_ra <= cursor[9:3];
				st  <= S_RDATA;
			end else
				st <= S_RMEM;
		end
	end

	S_RMEM: st <= S_DONE;           // mem_q valid next cycle
	S_DONE: begin rdata <= mem_q; finish(); end

	// data reads: one byte per two cycles (buffer read latency)
	S_RDATA: st <= S_RBYTE;
	S_RBYTE: begin
		reg [7:0] b;
		if (command == 8'h70)
			b = status;
		else if (command == 8'h90 && address == 32'd0)
			b = cursor == 10'd0 ? 8'hEC : cursor == 10'd1 ? 8'h36 : 8'hFF;
		else if (valid_page && read_area(command) && cursor < 10'd528)
			b = pb_byte;
		else
			b = 8'hFF;
		acc[8*bi +: 8] <= b;
		if (command != 8'h70 && cursor < 10'd528)
			cursor <= cursor + 1'd1;
		if (bi == nb) begin
			rdata <= acc | ({24'd0, b} << (8*bi));
			finish();
		end else begin
			bi    <= bi + 1'd1;
			pb_ra <= 7'((command != 8'h70 ? cursor + 1'd1 : cursor) >> 3);
			st    <= S_RDATA;
		end
	end

	// program data: AND each byte into the buffer at cursor + npend
	S_WDATA: begin
		if (!wl)
			finish();
		else begin
			if (!wl[0]) begin
				wl <= wl >> 1;
				wv <= wv >> 8;
			end else if (npend == 10'd528 || ovf || !valid_page) begin
				// The software FIFO accepts at most one page.
				wl <= wl >> 1;
				wv <= wv >> 8;
			end else if ({1'b0, cursor} + npend >= 11'd528) begin
				ovf   <= 1'b1;
				wl    <= wl >> 1;
				wv    <= wv >> 8;
			end else begin
				pb_ra <= 7'((cursor + npend) >> 3);
				st    <= S_WREAD;
			end
		end
	end
	S_WREAD: st <= S_WBYTE;         // synchronous RAM samples the new address here
	S_WBYTE: begin                  // pb_q holds the word now
		reg [2:0] lane;
		lane = cursor[2:0] + npend[2:0];
		if (!ovf) begin
			pb_wa  <= pb_ra;
			pb_wd  <= {8{pb_q[8*lane +: 8] & wv[7:0]}};
			pb_be  <= 8'd1 << lane;
			loaded <= 1'b0;         // the buffer is ahead of the chip until the program command
		end
		npend <= npend + 1'd1;
		wl    <= wl >> 1;
		wv    <= wv >> 8;
		st    <= S_WGAP;
	end
	S_WGAP: st <= S_WDATA;          // the byte write lands before the next word read

	// load 'page' into the buffer
	S_FETCH: if (!ddr_rd && !ddr_we) begin
		ddr_rd       <= 1'b1;
		ddr_addr     <= page_beat;
		ddr_burstcnt <= 8'(PBEATS);
		cnt          <= 12'd0;
		st           <= S_FWAIT;
	end
	S_FWAIT: if (ddr_dout_ready) begin
		pb_wa <= cnt[6:0];
		pb_wd <= ddr_dout;
		pb_be <= 8'hFF;
		cnt   <= cnt + 1'd1;
		if (cnt == PBEATS - 1) begin
			loaded <= 1'b1;
			finish();
		end
	end

	// write the buffer back to the page, one beat at a time
	S_WB: begin pb_ra <= cnt[6:0]; st <= S_WBQ; end
	S_WBQ: st <= S_WBW;
	S_WBW: if (!ddr_we && !ddr_rd) begin
		ddr_we       <= 1'b1;
		ddr_addr     <= page_beat + cnt;
		ddr_burstcnt <= 8'd1;
		ddr_din      <= pb_q;
		ddr_be       <= 8'hFF;
		cnt          <= cnt + 1'd1;
		if (cnt == PBEATS - 1) begin
			loaded <= 1'b1;
			st     <= S_DIRTY;
		end else
			st <= S_WB;
	end

	// erase: 32 pages of FF
	S_ERASE: if (!ddr_we && !ddr_rd) begin
		ddr_we       <= 1'b1;
		ddr_addr     <= CHIP + {block, 5'd0, 6'd0} + {block, 5'd0, 1'b0} + cnt;   // block * 32 * 66 + cnt
		ddr_burstcnt <= 8'd1;
		ddr_din      <= {64{1'b1}};
		ddr_be       <= 8'hFF;
		cnt          <= cnt + 1'd1;
		if (cnt == 12'd2111)
			st <= S_DIRTY;
	end

	// autosave: this block's byte in the dirty map
	S_DIRTY: if (!ddr_we && !ddr_rd) begin
		ddr_we       <= 1'b1;
		ddr_addr     <= DIRTY + block[11:3];
		ddr_burstcnt <= 8'd1;
		ddr_din      <= {8{8'h01}};
		ddr_be       <= 8'd1 << block[2:0];
		finish();
	end

	default: st <= S_IDLE;
	endcase
end

endmodule
