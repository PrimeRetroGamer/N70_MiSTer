// SPDX-License-Identifier: GPL-3.0-or-later
// Nokia N70 on MiSTer: the FPGA side.
//
// The phone's firmware runs natively on the HPS's second A9 core under a bare-metal monitor (hps/mon).
// This core gives it what it needs from the FPGA:
//   - the screen: the guest's framebuffer in DDR scanned out to HDMI and analog (rtl/n70_video.sv)
//   - the keypad: OMAP keypad registers in RTL, driven by MiSTer's gamepads and keyboards through hps_io
//     (rtl/n70_input.sv, rtl/n70_keypad.sv)
//   - the NAND controller with the chip in DDR (rtl/n70_nand.sv), sharing DDR with the screen
//     (rtl/n70_ddr_arb.sv)
//   - an h2f AXI-Lite bridge for the monitor and n70ctl (rtl/n70_bridge.sv)
module emu
(
	`include "sys/emu_ports.vh"
);

assign ADC_BUS  = 'Z;
assign USER_OUT = '1;
assign {UART_RTS, UART_TXD, UART_DTR} = 0;
assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;
assign {SDRAM_DQ, SDRAM_A, SDRAM_BA, SDRAM_CLK, SDRAM_CKE, SDRAM_DQML, SDRAM_DQMH,
	SDRAM_nWE, SDRAM_nCAS, SDRAM_nRAS, SDRAM_nCS} = 'Z;

assign VGA_F1 = 0;
assign VGA_SCALER  = 0;
assign VGA_DISABLE = 0;
assign HDMI_FREEZE = 0;
assign HDMI_BLACKOUT = 0;
assign HDMI_BOB_DEINT = 0;

assign AUDIO_S   = 1;          // signed; AUDIO_L / AUDIO_R come from the audio player (AUDIO below)
assign AUDIO_MIX = 0;

assign LED_DISK  = 0;
assign LED_POWER = 0;
assign LED_USER  = 0;
assign BUTTONS   = 0;

`include "build_id.v"
localparam CONF_STR = {
	"N70;;",
	"-;",
	"O[2:1],Aspect ratio,Original,Full screen,[ARC1],[ARC2];",
	"O[12:11],Scale,Normal,V-Integer,Narrower HV-Integer,Wider HV-Integer;",
	"-;",
	"O[13],J2ME JIT,On,Off;",               // not bits 17-19 or 28-30: saved settings may hold other choices there
	"O[14],J2ME timing,Original,Fine;",
	"O[20],J2ME audio,Symbian,Accelerated;",
	"O[23],SIM card,Inserted,Removed;",
	"O[5:3],CPU speed,Limited,+50%,+100%,+200%,Unlimited;",
	"O[27:24],Battery,7 bars,6 bars,5 bars,4 bars,3 bars,2 bars,1 bar,0 bars,Simulate,Charging;",
	"O[6],Use keyboard as,Keyboard,Gamepad;",      // for Main (hps/main/support/n70)
	"-;",
	"R[22],Reinsert memory card;",
	"R[15],Restart phone;",
	"R[16],Shutdown and exit;",
	"-;",
	"J,OK,Left soft,Right soft,Clear,Call,End,Menu,Edit,*,#,1,2,3,4,5,6,7,8,9,0;",
	"jn,A,X,B,Y,L,Select,Start,R;",
	"jp,A,X,B,Y,L,Select,Start,R;",
	"V,v",`BUILD_DATE
};

wire [127:0] status;
wire [21:0] gamma_bus;
wire [31:0] joystick_0;
wire [10:0] ps2_key;

hps_io #(.CONF_STR(CONF_STR)) hps_io
(
	.clk_sys(clk_sys),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(),
	.gamma_bus(gamma_bus),
	.forced_scandoubler(),
	.buttons(),
	.status(status),
	.status_menumask(16'd0),
	.joystick_0(joystick_0),
	.ps2_key(ps2_key)
);

///////////////////////   CLOCKS   ///////////////////////////////

wire clk_sys;   // 50 MHz: everything
wire pll_locked;

pll pll
(
	.refclk(CLK_50M),
	.rst(0),
	.outclk_0(),
	.outclk_1(clk_sys),
	.locked(pll_locked),
	.reconfig_to_pll(64'd0),
	.reconfig_from_pll()
);

// pll_locked comes from the PLL, not from clk_sys: four flip-flops bring it into this domain. They are also the AXI
// reset (below), and handshakes are gated while it is low so no beat is taken in reset.
reg [3:0] lock_s = 4'b0000;
always @(posedge clk_sys) lock_s <= {lock_s[2:0], pll_locked};

// sys's RESET comes from Main (another clock): two flip-flops, so the blocks that read it combinationally (the
// bridge's handshakes) all see its release on the same clock
reg [1:0] reset_s = 2'b11;
always @(posedge clk_sys) reset_s <= {reset_s[0], RESET};
wire core_rst = reset_s[1];

// the guest runs on the HPS: the OSD's Reset does not reset this core's devices (the monitor does, at boot)
wire reset = core_rst | ~lock_s[3];

// the OSD state is set by the HPS side: two flip-flops before the bridge reads it
reg [1:0] osd_s = 2'b00;
always @(posedge clk_sys) osd_s <= {osd_s[0], OSD_STATUS};

///////////////////////   INPUT   ////////////////////////////////

wire [27:0] keys_hps;
n70_input input_map
(
	.clk(clk_sys),
	.reset(reset),
	.release_kb(osd_s[1]),      // while the OSD is open Main sends no key's release
	.joy(joystick_0),
	.ps2_key(ps2_key),
	.keys(keys_hps)
);

///////////////////////   BRIDGE   ///////////////////////////////

assign HYB_AXI_CLK  = clk_sys;
assign HYB_AXI_RSTN = lock_s[3];

wire awready, wready, arready;
assign HYB_AXI_AWREADY = awready & HYB_AXI_RSTN;
assign HYB_AXI_WREADY  = wready  & HYB_AXI_RSTN;
assign HYB_AXI_ARREADY = arready & HYB_AXI_RSTN;

wire [15:0] fb_frames;
wire [31:0] fb_base;
wire        dev_irq, timer_wake, restart_req, reinsert_req, shutdown_req;
wire        nd_busy, nd_dout_ready, nd_rd, nd_we;
wire  [7:0] nd_burstcnt, nd_be;
wire [28:0] nd_addr;
wire [63:0] nd_dout, nd_din;
wire        dev_rst, aud_en, aud_stereo;
wire [15:0] aud_prime;
wire [31:0] aud_step, aud_under;
wire [17:0] aud_wr, aud_rd;
wire        midi_en, midi_stereo;
wire [15:0] midi_prime;
wire [17:0] midi_wr, midi_rd;
wire [31:0] midi_under;
wire  [2:0] backlight;
wire        copy_start, copy_busy, copy_expand;
wire [28:0] copy_src, copy_dst;
wire [15:0] copy_length;
wire [31:0] fb_reading_base;
wire        fb_managed, fb_ready, boot_hold;

n70_bridge bridge
(
	.clk(clk_sys),
	.reset(~HYB_AXI_RSTN),
	.core_reset(core_rst),

	.awaddr(HYB_AXI_AWADDR),
	.awvalid(HYB_AXI_AWVALID & HYB_AXI_RSTN),
	.awready(awready),
	.wdata(HYB_AXI_WDATA),
	.wstrb(HYB_AXI_WSTRB),
	.wvalid(HYB_AXI_WVALID & HYB_AXI_RSTN),
	.wready(wready),
	.bresp(HYB_AXI_BRESP),
	.bvalid(HYB_AXI_BVALID),
	.bready(HYB_AXI_BREADY),
	.araddr(HYB_AXI_ARADDR),
	.arsize(HYB_AXI_ARSIZE),
	.arvalid(HYB_AXI_ARVALID & HYB_AXI_RSTN),
	.arready(arready),
	.rdata(HYB_AXI_RDATA),
	.rresp(HYB_AXI_RRESP),
	.rvalid(HYB_AXI_RVALID),
	.rready(HYB_AXI_RREADY),

	.keys_hps(keys_hps),
	// Bits 3, 5 and 7: JIT off, accelerated audio and fine clock.
	// Bit 6 removes the SIM at boot. See N70C_OPT_* in n70_platform.h.
	.opts({status[14], status[23], status[20], 1'b0, status[13], 3'b000}),
	.battery_mode(status[27:24]),
	.cpu_speed(status[5:3]),
	.battery_menu_open(osd_s[1]),
	.restart(status[15]),
	.reinsert(status[22]),
	.shutdown(status[16]),
	.dev_reset(dev_rst),
	.irq(dev_irq),
	.timer_wake(timer_wake),
	.restart_req(restart_req),
	.reinsert_req(reinsert_req),
	.shutdown_req(shutdown_req),

	.nd_busy(nd_busy),
	.nd_burstcnt(nd_burstcnt),
	.nd_addr(nd_addr),
	.nd_dout(nd_dout),
	.nd_dout_ready(nd_dout_ready),
	.nd_rd(nd_rd),
	.nd_din(nd_din),
	.nd_be(nd_be),
	.nd_we(nd_we),

	.aud_en(aud_en),
	.aud_stereo(aud_stereo),
	.aud_prime(aud_prime),
	.aud_step(aud_step),
	.aud_wr(aud_wr),
	.aud_rd(aud_rd),
	.aud_under(aud_under),

	.midi_en(midi_en),
	.midi_stereo(midi_stereo),
	.midi_prime(midi_prime),
	.midi_wr(midi_wr),
	.midi_rd(midi_rd),
	.midi_under(midi_under),

	.copy_start(copy_start),
	.copy_src(copy_src),
	.copy_dst(copy_dst),
	.copy_length(copy_length),
	.copy_expand(copy_expand),
	.copy_busy(copy_busy),
	.fb_reading_base(fb_reading_base),

	.fb_frames(fb_frames),
	.fb_base(fb_base),
	.fb_managed(fb_managed), .fb_ready(fb_ready),
	.boot_hold(boot_hold),
	.backlight(backlight)
);

// f2h_irq bits 2 and 3 (GIC SPI 74 and 75) carry the guest's IRQ (rtl/n70_ih.sv) and the timer wake
assign HYB_IRQ = dev_irq;
// Wake the monitor at Main's pre-reconfiguration reset, before AXI goes away.
assign HYB_FIQ = timer_wake | RESET;
// The menu request to serve first (PL_N70_GPI_MENU): 1 restart, 2 reinsert the card, 3 shut down and exit
wire [1:0] menu_req = shutdown_req ? 2'd3 : restart_req ? 2'd1 : reinsert_req ? 2'd2 : 2'd0;
assign HYB_STATUS = {menu_req[1], boot_hold, menu_req[0]};

///////////////////////   VIDEO   ////////////////////////////////

wire        ce_pix, hs, vs, de;
wire [23:0] rgb;

// DDR: the screen reader and the NAND chip share MiSTer's DDRAM port; the NAND chip and the audio player
// share the second client through another arbiter
wire        nb_busy, nb_dout_ready, nb_rd, nb_we;
wire  [7:0] nb_burstcnt, nb_be;
wire [28:0] nb_addr;
wire [63:0] nb_dout, nb_din;
wire        au_busy, au_dout_ready, au_rd, au_we;
wire  [7:0] au_burstcnt, au_be;
wire [28:0] au_addr;
wire [63:0] au_dout, au_din;

n70_ddr_arb ddr_arb_nb
(
	.clk(clk_sys),
	.reset(reset),

	.a_busy(nd_busy),
	.a_burstcnt(nd_burstcnt),
	.a_addr(nd_addr),
	.a_dout(nd_dout),
	.a_dout_ready(nd_dout_ready),
	.a_rd(nd_rd),
	.a_din(nd_din),
	.a_be(nd_be),
	.a_we(nd_we),

	.b_busy(au_busy),
	.b_burstcnt(au_burstcnt),
	.b_addr(au_addr),
	.b_dout(au_dout),
	.b_dout_ready(au_dout_ready),
	.b_rd(au_rd),
	.b_din(au_din),
	.b_be(au_be),
	.b_we(au_we),

	.DDRAM_BUSY(nb_busy),
	.DDRAM_BURSTCNT(nb_burstcnt),
	.DDRAM_ADDR(nb_addr),
	.DDRAM_DOUT(nb_dout),
	.DDRAM_DOUT_READY(nb_dout_ready),
	.DDRAM_RD(nb_rd),
	.DDRAM_DIN(nb_din),
	.DDRAM_BE(nb_be),
	.DDRAM_WE(nb_we)
);

///////////////////////   AUDIO   ////////////////////////////////

wire pa_busy, pa_dout_ready, pa_rd, pa_we;
wire [7:0] pa_burstcnt, pa_be;
wire [28:0] pa_addr;
wire [63:0] pa_dout, pa_din;
wire mi_busy, mi_dout_ready, mi_rd, mi_we;
wire [7:0] mi_burstcnt, mi_be;
wire [28:0] mi_addr;
wire [63:0] mi_dout, mi_din;
wire [15:0] dsp_l, dsp_r, midi_l, midi_r;

n70_ddr_arb ddr_arb_audio
(
	.clk(clk_sys),
	.reset(reset),

	.a_busy(pa_busy),
	.a_burstcnt(pa_burstcnt),
	.a_addr(pa_addr),
	.a_dout(pa_dout),
	.a_dout_ready(pa_dout_ready),
	.a_rd(pa_rd),
	.a_din(pa_din),
	.a_be(pa_be),
	.a_we(pa_we),

	.b_busy(mi_busy),
	.b_burstcnt(mi_burstcnt),
	.b_addr(mi_addr),
	.b_dout(mi_dout),
	.b_dout_ready(mi_dout_ready),
	.b_rd(mi_rd),
	.b_din(mi_din),
	.b_be(mi_be),
	.b_we(mi_we),

	.DDRAM_BUSY(au_busy),
	.DDRAM_BURSTCNT(au_burstcnt),
	.DDRAM_ADDR(au_addr),
	.DDRAM_DOUT(au_dout),
	.DDRAM_DOUT_READY(au_dout_ready),
	.DDRAM_RD(au_rd),
	.DDRAM_DIN(au_din),
	.DDRAM_BE(au_be),
	.DDRAM_WE(au_we)
);

n70_audio #(.CLK_HZ(50000000)) audio
(
	.clk(clk_sys),
	.reset(reset),
	.srst(dev_rst),
	.en(aud_en),
	.stereo(aud_stereo),
	.prime(aud_prime),
	.step(aud_step),
	.wr(aud_wr),
	.rd(aud_rd),
	.under(aud_under),

	.DDRAM_BUSY(pa_busy),
	.DDRAM_BURSTCNT(pa_burstcnt),
	.DDRAM_ADDR(pa_addr),
	.DDRAM_DOUT(pa_dout),
	.DDRAM_DOUT_READY(pa_dout_ready),
	.DDRAM_RD(pa_rd),
	.DDRAM_DIN(pa_din),
	.DDRAM_BE(pa_be),
	.DDRAM_WE(pa_we),

	.audio_l(dsp_l),
	.audio_r(dsp_r)
);

n70_audio #(.CLK_HZ(50000000), .BASE(32'h38E40000)) midi_audio
(
	.clk(clk_sys),
	.reset(reset),
	.srst(dev_rst),
	.en(midi_en),
	.stereo(midi_stereo),
	.prime(midi_prime),
	.step(32'h80000000),
	.wr(midi_wr),
	.rd(midi_rd),
	.under(midi_under),

	.DDRAM_BUSY(mi_busy),
	.DDRAM_BURSTCNT(mi_burstcnt),
	.DDRAM_ADDR(mi_addr),
	.DDRAM_DOUT(mi_dout),
	.DDRAM_DOUT_READY(mi_dout_ready),
	.DDRAM_RD(mi_rd),
	.DDRAM_DIN(mi_din),
	.DDRAM_BE(mi_be),
	.DDRAM_WE(mi_we),

	.audio_l(midi_l),
	.audio_r(midi_r)
);

function automatic [15:0] mix_audio(input [15:0] a, input [15:0] b);
	reg signed [16:0] sum;
	begin
		sum = {a[15], a} + {b[15], b};
		case (sum[16:15])
			2'b01: mix_audio = 16'h7FFF;
			2'b10: mix_audio = 16'h8000;
			default: mix_audio = sum[15:0];
		endcase
	end
endfunction

assign AUDIO_L = mix_audio(dsp_l, midi_l);
assign AUDIO_R = mix_audio(dsp_r, midi_r);

wire        vd_busy, vd_dout_ready, vd_rd, vd_we;
wire  [7:0] vd_burstcnt, vd_be;
wire [28:0] vd_addr;
wire [63:0] vd_dout, vd_din;

wire cp_busy, cp_valid, cp_rd, cp_we;
wire [7:0] cp_burst;
wire [28:0] cp_addr;
wire [63:0] cp_rdata, cp_wdata;
n70_ddr_copy peripheral_copy (
	.clk(clk_sys), .reset(reset), .start(copy_start),
	.source(copy_src), .destination(copy_dst), .length(copy_length), .expand(copy_expand),
	.busy(copy_busy),
	.ddr_busy(cp_busy), .burstcnt(cp_burst), .address(cp_addr),
	.read_data(cp_rdata), .read_valid(cp_valid), .rd(cp_rd),
	.write_data(cp_wdata), .we(cp_we)
);

wire low_busy, low_valid, low_rd, low_we;
wire [7:0] low_burst, low_be;
wire [28:0] low_addr;
wire [63:0] low_rdata, low_wdata;
n70_ddr_arb ddr_arb_peripheral (
	.clk(clk_sys), .reset(reset),
	.a_busy(nb_busy), .a_burstcnt(nb_burstcnt), .a_addr(nb_addr),
	.a_dout(nb_dout), .a_dout_ready(nb_dout_ready), .a_rd(nb_rd),
	.a_din(nb_din), .a_be(nb_be), .a_we(nb_we),
	.b_busy(cp_busy), .b_burstcnt(cp_burst), .b_addr(cp_addr),
	.b_dout(cp_rdata), .b_dout_ready(cp_valid), .b_rd(cp_rd),
	.b_din(cp_wdata), .b_be(8'hFF), .b_we(cp_we),
	.DDRAM_BUSY(low_busy), .DDRAM_BURSTCNT(low_burst), .DDRAM_ADDR(low_addr),
	.DDRAM_DOUT(low_rdata), .DDRAM_DOUT_READY(low_valid), .DDRAM_RD(low_rd),
	.DDRAM_DIN(low_wdata), .DDRAM_BE(low_be), .DDRAM_WE(low_we)
);

assign DDRAM_CLK = clk_sys;
n70_ddr_arb ddr_arb
(
	.clk(clk_sys),
	.reset(reset),

	.a_busy(vd_busy),
	.a_burstcnt(vd_burstcnt),
	.a_addr(vd_addr),
	.a_dout(vd_dout),
	.a_dout_ready(vd_dout_ready),
	.a_rd(vd_rd),
	.a_din(vd_din),
	.a_be(vd_be),
	.a_we(vd_we),

	.b_busy(low_busy),
	.b_burstcnt(low_burst),
	.b_addr(low_addr),
	.b_dout(low_rdata),
	.b_dout_ready(low_valid),
	.b_rd(low_rd),
	.b_din(low_wdata),
	.b_be(low_be),
	.b_we(low_we),

	.DDRAM_BUSY(DDRAM_BUSY),
	.DDRAM_BURSTCNT(DDRAM_BURSTCNT),
	.DDRAM_ADDR(DDRAM_ADDR),
	.DDRAM_DOUT(DDRAM_DOUT),
	.DDRAM_DOUT_READY(DDRAM_DOUT_READY),
	.DDRAM_RD(DDRAM_RD),
	.DDRAM_DIN(DDRAM_DIN),
	.DDRAM_BE(DDRAM_BE),
	.DDRAM_WE(DDRAM_WE)
);

n70_video video
(
	.clk(clk_sys),
	.reset(reset),
	.fb_base(fb_base),
	.fb_managed(fb_managed), .fb_ready(fb_ready),
	.boot_hold(boot_hold),
	.backlight(backlight),
	.frames(fb_frames),
	.reading_base(fb_reading_base),

	.DDRAM_BUSY(vd_busy),
	.DDRAM_BURSTCNT(vd_burstcnt),
	.DDRAM_ADDR(vd_addr),
	.DDRAM_DOUT(vd_dout),
	.DDRAM_DOUT_READY(vd_dout_ready),
	.DDRAM_RD(vd_rd),
	.DDRAM_DIN(vd_din),
	.DDRAM_BE(vd_be),
	.DDRAM_WE(vd_we),

	.ce_pix(ce_pix),
	.hs(hs),
	.vs(vs),
	.de(de),
	.de_full(HYB_VGA_DE_FULL),
	.rgb(rgb)
);

wire  [1:0] ar   = status[2:1];
wire [11:0] ar_x = !ar ? 12'd176 : {10'd0, ar - 1'd1};
wire [11:0] ar_y = !ar ? 12'd208 : 12'd0;

assign CLK_VIDEO = clk_sys;
assign CE_PIXEL  = ce_pix;
assign VGA_HS    = ~hs;
assign VGA_VS    = ~vs;
assign VGA_DE    = de;
assign VGA_SL    = 0;
assign VGA_R     = rgb[23:16];
assign VGA_G     = rgb[15:8];
assign VGA_B     = rgb[7:0];

video_freak video_freak
(
	.CLK_VIDEO(CLK_VIDEO),
	.CE_PIXEL(CE_PIXEL),
	.VGA_VS(VGA_VS),
	.HDMI_WIDTH(HDMI_WIDTH),
	.HDMI_HEIGHT(HDMI_HEIGHT),
	.VGA_DE(),
	.VIDEO_ARX(VIDEO_ARX),
	.VIDEO_ARY(VIDEO_ARY),
	.VGA_DE_IN(VGA_DE),
	.ARX(ar_x),
	.ARY(ar_y),
	.CROP_SIZE(12'd0),
	.CROP_OFF(5'd0),
	.SCALE({1'b0, status[12:11]})
);

endmodule
