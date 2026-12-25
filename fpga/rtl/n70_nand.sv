// SPDX-License-Identifier: GPL-3.0-or-later
// OMAP NAND controller page (guest 0xFFFBC000, controller at +0xC00) with the chip in DDR.
//   +0x08 packed address: reads/programs row above bit 8, column bits 0-7; erase: first row byte in
//         bits 0-7, the others above bit 8
//   +0x20/+0x24 command: FF reset, 90 ID (EC 36), 00/01/50 read area 0/256/512, 80 program setup,
//         10 program (bits only clear), 60 + D0 erase a 32-page block, 70 status (C0 ok, C1 fail)
//   +0x04/+0x54 data port / FIFO: 1, 2 or 4 bytes per access, the cursor advances by the size
//   +0x18 FIFO status (4 reading, 8 program setup), +0x1C/+0x68 ready (1), +0x2C ECC (0x0FFF0FFF)
//   +0xF0 (not OMAP; the monitor's fast reads, hps/mon/patch.c nand_fast): reads {readable, 0, page in
//         bits 26-10, cursor in bits 9-0}, readable = a read command's page is loaded; a write moves the
//         cursor on by wdata[9:0] (up to 528), as that many data bytes read would
// Every other word of the page keeps what was last written (as in hps/mon/io.c).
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
localparam [7:0] R_ACCESS = 8'h04, R_FIFO = 8'h54, R_ADDRESS = 8'h08, R_COMMAND = 8'h20, R_COMMAND2 = 8'h24,
	R_FAST = 8'hF0, R_READY = 8'h1C, R_READY2 = 8'h68, R_ECC = 8'h2C, R_FIFO_STATUS = 8'h18;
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
			if (mem_we && mem_be[k])
				ram[mem_a] <= mem_wd[8*k +: 8];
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
			if (pb_be[k])
				ram[pb_wa] <= pb_wd[8*k +: 8];
			q <= ram[pb_ra];
		end
		assign pb_q[8*k +: 8] = q;
	end
endgenerate

///////////////////////////// controller state

localparam [7:0] CMD_RESET = 8'hFF, CMD_ID = 8'h90, CMD_STATUS = 8'h70, CMD_READ0 = 8'h00, CMD_READ256 = 8'h01,
	CMD_READ512 = 8'h50, CMD_SETUP = 8'h80, CMD_PROGRAM = 8'h10, CMD_ERASE = 8'h60, CMD_ERASE2 = 8'hD0;
localparam [7:0] ST_OK = 8'hC0, ST_FAIL = 8'hC1;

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
wire       is_data = in_ctl && (off == R_ACCESS || off == R_FIFO);
function read_area(input [7:0] c);
	read_area = c == CMD_READ0 || c == CMD_READ256 || c == CMD_READ512;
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

// the next data byte for reads; pb_q holds the word for cursor once the read settles
wire [7:0] pb_byte = pb_q[8*cursor[2:0] +: 8];
wire [7:0] rd_byte = command == CMD_STATUS ? status :
	command == CMD_ID && address == 32'd0 ? (cursor == 10'd0 ? 8'hEC : cursor == 10'd1 ? 8'h36 : 8'hFF) :
	valid_page && read_area(command) && cursor < 10'd528 ? pb_byte : 8'hFF;
wire [2:0] wr_lane = cursor[2:0] + npend[2:0];      // where a programmed byte goes in its word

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
		command <= CMD_RESET;
		cursor  <= 10'd0;
		page    <= 17'd0;
		area    <= 10'd0;
		status  <= ST_OK;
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
				if (command == CMD_SETUP) begin
					wl <= wstrb;
					wv <= wdata;
					st <= S_WDATA;
				end else
					finish();
			end else if (off == R_ADDRESS) begin
				address <= wdata & {{8{wstrb[3]}}, {8{wstrb[2]}}, {8{wstrb[1]}}, {8{wstrb[0]}}};
				finish();
			end else if (off == R_FAST) begin
				cursor <= {1'b0, cursor} + wdata[9:0] > 11'd528 ? 10'd528 : cursor + wdata[9:0];
				finish();
			end else if (off == R_COMMAND || off == R_COMMAND2) begin
				command <= wdata[7:0];
				case (wdata[7:0])
				CMD_RESET: begin
					address    <= 32'd0;
					cursor     <= 10'd0;
					page       <= 17'd0;
					area       <= 10'd0;
					npend      <= 10'd0;
					status     <= ST_OK;
					loaded     <= 1'b0;
					valid_page <= 1'b0;
					finish();
				end
				CMD_ID: begin
					cursor <= 10'd0;
					finish();
				end
				CMD_READ0, CMD_READ256, CMD_READ512, CMD_SETUP: begin
					if (wdata[7:0] != CMD_SETUP)
						area <= wdata[7:0] == CMD_READ0 ? 10'd0 : wdata[7:0] == CMD_READ256 ? 10'd256 : 10'd512;
					valid_page <= !(|address[31:26]);
					page   <= address[25:9];
					cursor <= (wdata[7:0] == CMD_SETUP ? area : wdata[7:0] == CMD_READ0 ? 10'd0 :
						wdata[7:0] == CMD_READ256 ? 10'd256 : 10'd512) + address[7:0];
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
				CMD_PROGRAM: begin
					if (command == CMD_SETUP) begin
						npend <= 10'd0;
						if (!valid_page || npend == 10'd0 || ovf) begin
							status <= ST_FAIL;
							loaded <= 1'b0;
							finish();
						end else begin
							status <= ST_OK;
							block  <= page[16:5];
							cnt    <= 12'd0;
							st     <= S_WB;
						end
					end else begin                      // not after a setup
						status <= ST_FAIL;
						finish();
					end
				end
				CMD_ERASE2: begin
					if (command == CMD_ERASE) begin
						// erase: first row byte in bits 0-7, the others above bit 8
						if (|address[31:18]) begin
							status <= ST_FAIL;
							finish();
						end else begin
							status <= ST_OK;
							block  <= {address[17:9], address[7:5]};
							cnt    <= 12'd0;
							loaded <= 1'b0;
							st     <= S_ERASE;
						end
					end else begin                      // not after the first erase command
						status <= ST_FAIL;
						finish();
					end
				end
				CMD_ERASE, CMD_STATUS: finish();
				default: begin
					status <= ST_FAIL;
					finish();
				end
				endcase
			end else
				finish();
		end else begin
			// reads
			if (in_ctl && (off == R_READY || off == R_READY2)) begin
				rdata <= 32'd1;
				finish();
			end else if (in_ctl && off == R_ECC) begin
				rdata <= 32'h0FFF0FFF;
				finish();
			end else if (in_ctl && off == R_FAST) begin
				rdata <= {valid_page && read_area(command) && loaded, 4'd0, page, cursor};
				finish();
			end else if (in_ctl && off == R_FIFO_STATUS) begin
				rdata <= read_area(command) ? 32'd4 : command == CMD_SETUP ? 32'd8 : 32'd0;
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
	S_DONE: begin
		rdata <= mem_q;
		finish();
	end

	// data reads: one byte per two cycles (buffer read latency)
	S_RDATA: st <= S_RBYTE;
	S_RBYTE: begin
		acc[8*bi +: 8] <= rd_byte;
		if (command != CMD_STATUS && cursor < 10'd528)
			cursor <= cursor + 1'd1;
		if (bi == nb) begin
			rdata <= acc | ({24'd0, rd_byte} << (8*bi));
			finish();
		end else begin
			bi    <= bi + 1'd1;
			pb_ra <= 7'((command != CMD_STATUS ? cursor + 1'd1 : cursor) >> 3);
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
		if (!ovf) begin
			pb_wa  <= pb_ra;
			pb_wd  <= {8{pb_q[8*wr_lane +: 8] & wv[7:0]}};
			pb_be  <= 8'd1 << wr_lane;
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
	S_WB: begin
		pb_ra <= cnt[6:0];
		st    <= S_WBQ;
	end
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
