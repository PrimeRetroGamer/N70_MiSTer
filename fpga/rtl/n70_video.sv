// SPDX-License-Identifier: GPL-3.0-or-later
// The phone's LCD panel picture in DDR, scanned out.
//
// The monitor keeps the panel's frame memory (hps/mon/lcd.c) and publishes a copy of it in a present buffer
// each time the phone's LCD driver finishes a transfer: 176x208 pixels of 0x00RRGGBB from the published
// address. Once per frame, in vertical blanking, the reader latches the published address, then copies that
// frame into block RAM.
//
// Block RAM: two banks of 48-bit entries, two pixels each; pixel p is in bank p[1], entry p >> 2, half p[0].
// A 64-bit DDR beat is two pixels, one write.
//
// Raster 320x240 at 15.6 kHz / 59.6 Hz (so analog TVs sync), the screen drawn at
// full size in the middle.
module n70_video
(
	input             clk,              // 50 MHz
	input             reset,
	input      [31:0] fb_base,
    input             fb_managed, fb_ready, boot_hold,
    input       [2:0] backlight,

	output reg [15:0] frames,
	output     [31:0] reading_base,

	input             DDRAM_BUSY,
	output      [7:0] DDRAM_BURSTCNT,
	output reg [28:0] DDRAM_ADDR,
	input      [63:0] DDRAM_DOUT,
	input             DDRAM_DOUT_READY,
	output reg        DDRAM_RD,
	output     [63:0] DDRAM_DIN,
	output      [7:0] DDRAM_BE,
	output            DDRAM_WE,

	output            ce_pix,
	output reg        hs,
	output reg        vs,
	output reg        de,
	output     [23:0] rgb
);

localparam LCD_W = 176, LCD_H = 208;
localparam NPIX  = LCD_W * LCD_H;           // 36608
localparam BEATS   = NPIX / 2;             // 18304 beats of two pixels
localparam ENTRIES = NPIX / 4;             // per bank
localparam BURST = 64;

localparam H_ACTIVE = 320, H_FP = 16, H_SYNC = 32, H_BP = 32;
localparam V_ACTIVE = 240, V_FP = 4,  V_SYNC = 3,  V_BP = 15;
localparam H_TOTAL = H_ACTIVE + H_FP + H_SYNC + H_BP;
localparam V_TOTAL = V_ACTIVE + V_FP + V_SYNC + V_BP;
localparam IMG_X0 = (H_ACTIVE - LCD_W) / 2; // 72
localparam IMG_Y0 = 16;

assign DDRAM_BURSTCNT = 8'(BURST);
assign DDRAM_DIN = 64'd0;
assign DDRAM_BE  = 8'hFF;
assign DDRAM_WE  = 1'b0;

///////////////////////////// raster

reg [2:0] div;
assign ce_pix = div == 3'd0;
always @(posedge clk) div <= reset ? 3'd0 : div + 1'd1;

reg [9:0] hc, vc;
always @(posedge clk) begin
	if (reset) begin
		hc <= 10'd0;
		vc <= 10'd0;
	end else if (ce_pix) begin
		if (hc == H_TOTAL - 1) begin
			hc <= 10'd0;
			vc <= vc == V_TOTAL - 1 ? 10'd0 : vc + 1'd1;
		end else
			hc <= hc + 1'd1;
	end
end

wire       start = ce_pix && hc == 10'd0 && vc == V_ACTIVE;   // copy during vertical blanking

///////////////////////////// DDR -> block RAM

reg [28:0] read_base;
reg        busy;
reg        pending, frame_valid, discard_frame;
wire       scan_start = start && !boot_hold && !busy && (!frame_valid || !fb_managed || pending || fb_ready);
always @(posedge clk) begin
    if (reset || boot_hold) pending <= 0;
    else if (scan_start) pending <= 0;
    else if (fb_ready) pending <= 1;
end
assign reading_base = busy ? {read_base, 3'b000} : 32'd0;
reg [14:0] beat;                // beats received
reg [14:0] issued;              // beats requested

reg [13:0] waddr;
reg [47:0] wd;                 // the beat being written to the bank its parity picks
reg        we0, we1;

always @(posedge clk) begin
	we0 <= 1'b0;
	we1 <= 1'b0;
	if (!DDRAM_BUSY)
		DDRAM_RD <= 1'b0;
	if (reset) begin
		busy     <= 1'b0;
		DDRAM_RD <= 1'b0;
		frames   <= 16'd0;
	end else if (!busy) begin
		if (scan_start) begin
			busy   <= 1'b1;
			read_base <= fb_base[31:3];
			beat   <= 15'd0;
			issued <= 15'd0;
		end
	end else begin
		// one burst in flight at a time
		if (!DDRAM_RD && issued == beat && issued != BEATS[14:0]) begin
			DDRAM_RD   <= 1'b1;
			DDRAM_ADDR <= read_base + issued;
			issued     <= issued + BURST[14:0];
		end
		if (DDRAM_DOUT_READY) begin
			waddr <= beat[14:1];
			wd    <= {DDRAM_DOUT[55:32], DDRAM_DOUT[23:0]};
			we0   <= ~beat[0];
			we1   <= beat[0];
			beat <= beat + 1'd1;
			if (beat + 1'd1 == BEATS[14:0]) begin
				busy   <= 1'b0;
				frames <= frames + 1'd1;
			end
		end
	end
end

// Let old DDR reads drain across restart. Only a new, complete copy can
// replace the startup image, which is selected once at each frame boundary.
always @(posedge clk) begin
    if (reset || boot_hold) begin
        frame_valid <= 1'b0;
        discard_frame <= 1'b1;
    end else if (scan_start) begin
        discard_frame <= 1'b0;
    end else if (busy && DDRAM_DOUT_READY && beat + 1'd1 == BEATS[14:0] && !discard_frame) begin
        frame_valid <= 1'b1;
    end
end

reg [47:0] bank0 [0:ENTRIES-1];
reg [47:0] bank1 [0:ENTRIES-1];
always @(posedge clk) begin
	if (we0) bank0[waddr] <= wd;
	if (we1) bank1[waddr] <= wd;
end

///////////////////////////// scan-out

wire        in_img = hc >= IMG_X0 && hc < IMG_X0 + LCD_W && vc >= IMG_Y0 && vc < IMG_Y0 + LCD_H;
wire  [9:0] x = 10'(hc - IMG_X0);
wire  [9:0] y = 10'(vc - IMG_Y0);
wire [15:0] p = 16'({y, 7'd0} + {y, 5'd0} + {y, 4'd0} + x);    // y * 176 + x

reg  [13:0] raddr;
reg   [1:0] rsel;
reg  [47:0] q0, q1;
always @(posedge clk) begin
	q0 <= bank0[raddr];
	q1 <= bank1[raddr];
end

// pipeline: address at one ce_pix, block RAM data one clock later, the pixel registered at the next ce_pix.
// The output must only change at ce_pix: the analog DAC shows every 50 MHz clock (HDMI's scaler samples at
// ce_pix only).
wire       frame_start = ce_pix && hc == 0 && vc == 0;
// black until the guest's first frame is in: MiSTer_n70 shows startup progress and errors in the OSD
reg        show_boot;
reg  [2:0] frame_backlight;
always @(posedge clk) begin
    if (reset) begin
        show_boot <= 1'b1;
        frame_backlight <= 3'd3;
    end else if (frame_start) begin
        show_boot <= boot_hold || !frame_valid;
        frame_backlight <= backlight;
    end
end

reg        in_img_d, hs0, vs0, de0;
reg [23:0] rgb_r;
wire [47:0] q  = rsel[1] ? q1 : q0;
wire [23:0] px = rsel[0] ? q[47:24] : q[23:0];
wire [23:0] lit_px;

function automatic [7:0] backlight_curve(input integer level, input integer sample);
    integer edge_distance, value;
    begin
        edge_distance = sample < 128 ? sample : 255 - sample;
        case (level)
            0: value = (4 * sample + 5) / 10;
            1: value = (6 * sample + 5) / 10;
            2: value = (8 * sample + 5) / 10;
            // Lift the midtones, tapering to zero at black and white.
            4: value = sample + (edge_distance + 5) / 10;
            5: value = sample + (2 * edge_distance + 5) / 10;
            default: value = sample;
        endcase
        backlight_curve = 8'(value);
    end
endfunction

// The ROM read fits between pixel enables, so RGB and sync keep their existing phase.
genvar c;
generate
    for (c = 0; c < 3; c = c + 1) begin : backlight_channel
        reg [7:0] curve_rom [0:2047];
        reg [7:0] lit;
        integer i;
        initial begin
            for (i = 0; i < 2048; i = i + 1)
                curve_rom[i] = backlight_curve(i >> 8, i & 255);
        end
        always @(posedge clk) lit <= curve_rom[{frame_backlight, px[8*c +: 8]}];
        assign lit_px[8*c +: 8] = lit;
    end
endgenerate

always @(posedge clk) if (ce_pix) begin
	raddr    <= p[15:2];
	rsel     <= p[1:0];
	in_img_d <= in_img;
	hs0      <= hc >= H_ACTIVE + H_FP && hc < H_ACTIVE + H_FP + H_SYNC;
	vs0      <= vc >= V_ACTIVE + V_FP && vc < V_ACTIVE + V_FP + V_SYNC;
	de0      <= in_img;
	rgb_r    <= in_img_d && !show_boot ? lit_px : 24'd0;
	hs       <= hs0;
	vs       <= vs0;
	de       <= de0;
end

assign rgb = rgb_r;

endmodule
