// SPDX-License-Identifier: GPL-3.0-or-later
// HPS h2f AXI-Lite slave (HPS PA 0xC0000000 + offset, through sys/h2f_axi3_to_lite.v).
//
// Offsets 0x00000-0xFFFFF mirror the guest's OMAP peripherals at 0xFFF00000-0xFFFFFFFF, so the monitor can
// map a guest device page straight onto the FPGA (guest PA 0xFFFB5000 -> HPS PA 0xC00B5000). The pages served:
//   0xFFFB1000  the two dual-mode timers (rtl/n70_timers.sv)
//   0xFFFB5000  MPUIO and the keypad (rtl/n70_keypad.sv)
//   0xFFFBC000  the NAND controller (rtl/n70_nand.sv), which may hold an access while it moves a page to or from
//               DDR
//   0xFFFEC000, 0xFFFE0000, 0xFFFE1000  IH1 with the MPU timers, IH2 with ULPD, and the configuration module
//               (rtl/n70_devpages.sv)
// The rest reads 0.
//
// Offset 0x100000: core registers (the monitor maps this MB at VA 0xC0100000)
//   +0x00 MAGIC     "N70C"
//   +0x04 VERSION
//   +0x08 SCRATCH   read/write
//   +0x0C CTRL      write bit 0: reset the devices (the monitor does this at guest boot)
//   +0x10 KEYS_HPS  keys down from hps_io (pad and keyboard), bit row * 4 + col
//   +0x14 KEYS_SW   read/write, ORed in (n70ctl press / keys)
//   +0x18 KEYS      what the keypad sees
//   +0x1C IRQ       bit 0 keypad, bits 1-2 DMT1/DMT2, bit 3 the guest's ARM_RSTCT1 bit 2 (DSP released),
//                   bits 11-4 how many ARM_RSTCT1 writes held the DSP in reset (wraps)
//   +0x20 FB        bits 31-16: frames read
//   +0x24 FB_BASE   DDR address of the published frame's first pixel (0x00RRGGBB)
//   +0x28 TIMER_ACK write bit 0 to release the wake
//   +0x2C AUD_CTL   read/write: bit 0 enable, bit 1 stereo, bits 31-16 prime (rtl/n70_audio.sv)
//   +0x30 AUD_STEP  read/write: input rate * 2^32 / 48000
//   +0x34 AUD_WR    read/write: ring byte offset written up to
//   +0x38 AUD_RD    ring byte offset played up to
//   +0x3C AUD_UNDER underruns
//   +0x40 OPTS      OSD options for the monitor: bit 3 Java JIT off, bit 5 accelerated J2ME audio, bit 6 SIM
//                   removed, bit 7 fine Java clock, bit 8 restart requested, bit 9 reinsert requested.
//                   Bits 13:10 hold the Battery selection, applied after the menu closes.
//                   Requests stay set until n70ctl writes the corresponding bit.
//   +0x44 MIDI_CTL  bit 0 enable, bit 1 stereo, bits 31-16 prime at 24 kHz.
//   +0x48 MIDI_WR   byte offset produced by Linux
//   +0x4C MIDI_RD   byte offset fetched by the FPGA
//   +0x50 MIDI_UNDER underruns
//   +0x54 COPY_SOURCE and +0x58 COPY_DEST: monitor-owned DDR byte addresses
//   +0x5C COPY      write source beat count, bit 31 expand RGB565 to XRGB; read busy in bit 0
//   +0x60 FB_READING pixel address currently being read, or zero
//   +0x70 FB_READY  publish the address like FB_BASE and enable update-on-publish scan-out
//   +0x74 BOOT      write to keep the screen black until the guest publishes its first frame (n70ctl, at boot);
//                   read bit 0: still waiting for it
//   +0x78 BACKLIGHT read/write: 0 display dimmed, 1-5 brightness slider positions (3 unchanged); others ignored
//   +0x80..0x90 IH_LEVELS read/write: the levels of the interrupt sources the monitor models, IH1 then IH2 banks 0-3
//   +0x94 IH_STATE  bit 0 the guest's IRQ, bit 1 its FIQ, bit 31 the device pages still clearing after a reset
module n70_bridge
(
    input             clk,
    input             reset,          // AXI transport reset
    input             core_reset,     // stock Main resets DDR clients before switching cores

    input      [29:0] awaddr,
    input             awvalid,
    output            awready,
    input      [31:0] wdata,
    input       [3:0] wstrb,
    input             wvalid,
    output            wready,
    output      [1:0] bresp,
    output reg        bvalid,
    input             bready,
    input      [29:0] araddr,
    input       [2:0] arsize,
    input             arvalid,
    output            arready,
    output reg [31:0] rdata,
    output      [1:0] rresp,
    output reg        rvalid,
    input             rready,

    input      [27:0] keys_hps,
    input       [7:0] opts,
    input       [3:0] battery_mode,
    input       [2:0] cpu_speed,      // OSD 'CPU speed': 0 Original, 1-5 +25% to +200%, 6 unlimited
    input             battery_menu_open,
    input             restart,        // OSD 'Restart phone': a short pulse from hps_io
    input             reinsert,       // OSD 'Reinsert memory card'
    output            dev_reset,
    output            irq,            // the guest's IRQ (rtl/n70_ih.sv)
    output            timer_wake,
    output reg        restart_req,
    output reg        reinsert_req,

    // NAND chip in DDR (client of rtl/n70_ddr_arb.sv)
    input             nd_busy,
    output      [7:0] nd_burstcnt,
    output     [28:0] nd_addr,
    input      [63:0] nd_dout,
    input             nd_dout_ready,
    output            nd_rd,
    output     [63:0] nd_din,
    output      [7:0] nd_be,
    output            nd_we,

    // audio player (rtl/n70_audio.sv)
    output reg        aud_en,
    output reg        aud_stereo,
    output reg [15:0] aud_prime,
    output reg [31:0] aud_step,
    output reg [17:0] aud_wr,
    input      [17:0] aud_rd,
    input      [31:0] aud_under,

    output reg        midi_en, midi_stereo,
    output reg [15:0] midi_prime,
    output reg [17:0] midi_wr,
    input      [17:0] midi_rd,
    input      [31:0] midi_under,

    // monitor-submitted copies (MMC data and LCD snapshots)
    output            copy_start,
    output     [28:0] copy_src, copy_dst,
    output     [15:0] copy_length,
    output            copy_expand,
    input             copy_busy,
    input      [31:0] fb_reading_base,

    input      [15:0] fb_frames,
    output reg [31:0] fb_base,
    output reg        fb_managed, fb_ready,
    output reg        boot_hold,
    output reg  [2:0] backlight
);

localparam [31:0] MAGIC   = 32'h4E373043;   // "N70C"
localparam [31:0] VERSION = 32'd24;

assign bresp = 2'b00;
assign rresp = 2'b00;

reg [3:0] selected_battery = 0;
always @(posedge clk)
    if (!battery_menu_open)
        selected_battery <= battery_mode;

// ------------------------------------------------------------ address decode
localparam [2:0] T_NONE = 3'd0, T_REGS = 3'd1, T_KBD = 3'd2, T_TIMERS = 3'd3, T_NAND = 3'd4, T_PAGES = 3'd5;

function automatic [2:0] target(input [29:0] a);
    if (a[29:20] == 10'd1)
        target = T_REGS;
    else if (a[29:8] == 22'h000B50)
        target = T_KBD;
    else if (a[29:12] == 18'h000B1)
        target = T_TIMERS;
    else if (a[29:12] == 18'h000BC)
        target = T_NAND;
    else if (a[29:12] == 18'h000EC || a[29:12] == 18'h000E0 || a[29:12] == 18'h000E1)
        target = T_PAGES;
    else
        target = T_NONE;
endfunction

// rtl/n70_devpages.sv's page number: 0 IH1 (0xFFFEC000), 1 IH2 (0xFFFE0000), 2 configuration (0xFFFE1000)
function automatic [1:0] dev_page(input [29:0] a);
    dev_page = a[15:12] == 4'hC ? 2'd0 : a[15:12] == 4'h0 ? 2'd1 : 2'd2;
endfunction

// ------------------------------------------------------------ writes: address and data may come in either order
reg        aw_have, w_have, wpend;
reg [29:0] aw_a;
reg [31:0] w_d;
reg  [3:0] w_s;
reg        rpend;
assign awready = ~aw_have & ~bvalid & ~wpend;
assign wready  = ~w_have & ~bvalid & ~wpend;
wire       do_wr     = aw_have & w_have & ~bvalid & ~wpend & ~rpend;
wire [2:0] w_target  = target(aw_a);
wire       device_wr = do_wr && !core_reset;
wire       reg_write = device_wr && w_target == T_REGS && &w_s;
wire [5:0] w_reg     = aw_a[7:2];

// reads: one at a time, not while a write is about to use a device's address port or the NAND is busy
assign arready = ~rvalid & ~do_wr & ~rpend & ~wpend;
wire       ar_take  = arvalid && arready;
wire [2:0] r_target = target(araddr);
wire       dev_rd   = ar_take && !core_reset;

// ------------------------------------------------------------ devices
reg  [27:0] keys_sw;
wire [27:0] keys = keys_hps | keys_sw;
reg         dev_rst_p;
assign dev_reset = reset | core_reset | dev_rst_p;

wire [31:0] kbd_rdata;
wire        kbd_irq;
n70_keypad keypad
(
    .clk(clk),
    .reset(dev_reset),
    .keys(keys),
    .addr(do_wr ? {aw_a[7:2], 2'b00} : {araddr[7:2], 2'b00}),
    .wr(device_wr && w_target == T_KBD),
    .wstrb(w_s),
    .wdata(w_d),
    .rdata(kbd_rdata),
    .irq(kbd_irq)
);

wire [31:0] timer_rdata;
wire  [1:0] timer_levels;
n70_timers timers (
    .clk(clk), .reset(dev_reset),
    .wr(device_wr && w_target == T_TIMERS), .rd(dev_rd && r_target == T_TIMERS),
    .addr(do_wr ? aw_a[11:0] : araddr[11:0]),
    .wstrb(w_s), .wdata(w_d),
    .levels(timer_levels), .rdata(timer_rdata)
);
n70_peripheral_wake wake (
    .clk(clk), .reset(dev_reset),
    .ack_wake(device_wr && w_target == T_REGS && w_reg == 6'h0A && w_s[0] && w_d[0]),
    .levels({timer_levels, kbd_irq}),
    .wake(timer_wake)
);

reg  [159:0] ih_sw;
wire  [31:0] pages_rdata;
wire         pages_rvalid, pages_ready, ih_fiq, dsp_run;
wire   [7:0] dsp_resets;
n70_devpages pages (
    .clk(clk), .reset(dev_reset),
    .wr(device_wr && w_target == T_PAGES), .rd(dev_rd && r_target == T_PAGES),
    .page(do_wr ? dev_page(aw_a) : dev_page(araddr)),
    .addr(do_wr ? aw_a[11:0] : araddr[11:0]),
    .wstrb(w_s), .wdata(w_d),
    .rdata(pages_rdata), .rvalid(pages_rvalid), .ready(pages_ready),
    .sw_levels(ih_sw), .dmt_levels(timer_levels), .kbd_level(kbd_irq),
    .irq(irq), .fiq(ih_fiq), .dsp_run(dsp_run), .dsp_resets(dsp_resets)
);

// NAND requests: from a write or a read, held until the controller acks
reg         n_req, n_we;
reg  [11:0] n_addr;
reg   [2:0] n_size;
reg   [3:0] n_strb;
reg  [31:0] n_wdata;
wire        n_ack;
wire [31:0] n_rdata;
n70_nand nand_ctl
(
    .clk(clk),
    .reset(dev_reset),
    .req(n_req),
    .we(n_we),
    .addr(n_addr),
    .size(n_size),
    .wstrb(n_strb),
    .wdata(n_wdata),
    .ack(n_ack),
    .rdata(n_rdata),
    .ddr_busy(nd_busy),
    .ddr_burstcnt(nd_burstcnt),
    .ddr_addr(nd_addr),
    .ddr_dout(nd_dout),
    .ddr_dout_ready(nd_dout_ready),
    .ddr_rd(nd_rd),
    .ddr_din(nd_din),
    .ddr_be(nd_be),
    .ddr_we(nd_we)
);
always @(posedge clk) begin
    if (dev_reset) begin
        n_req <= 1'b0;
    end else if (n_ack) begin
        n_req <= 1'b0;
    end else if (device_wr && w_target == T_NAND) begin
        n_req   <= 1'b1;
        n_we    <= 1'b1;
        n_addr  <= aw_a[11:0];
        n_strb  <= w_s;
        n_wdata <= w_d;
    end else if (dev_rd && r_target == T_NAND) begin
        n_req  <= 1'b1;
        n_we   <= 1'b0;
        n_addr <= araddr[11:0];
        n_size <= arsize;
    end
end

// ------------------------------------------------------------ write channel
// Main can assert the core reset while a NAND transaction is waiting for DDR.
// Keep the AXI transport alive and finish that access even when DDR goes away.
always @(posedge clk) begin
    if (reset) begin
        aw_have <= 1'b0;
        w_have  <= 1'b0;
        bvalid  <= 1'b0;
        wpend   <= 1'b0;
    end else begin
        if (awvalid && awready) begin
            aw_have <= 1'b1;
            aw_a    <= awaddr;
        end
        if (wvalid && wready) begin
            w_have <= 1'b1;
            w_d    <= wdata;
            w_s    <= wstrb;
        end
        if (do_wr) begin
            aw_have <= 1'b0;
            w_have  <= 1'b0;
            if (device_wr && w_target == T_NAND)
                wpend <= 1'b1;
            else
                bvalid <= 1'b1;
        end
        if (wpend && (n_ack || core_reset)) begin
            wpend  <= 1'b0;
            bvalid <= 1'b1;
        end
        if (bvalid && bready)
            bvalid <= 1'b0;
    end
end

// ------------------------------------------------------------ core registers
reg [31:0] scratch;
reg [28:0] copy_src_q, copy_dst_q;
assign copy_start  = reg_write && w_reg == 6'h17 && !copy_busy;
assign copy_src    = copy_src_q;
assign copy_dst    = copy_dst_q;
assign copy_length = w_d[15:0];
assign copy_expand = w_d[31];

always @(posedge clk) begin
    if (dev_reset) begin
        midi_en     <= 1'b0;
        midi_stereo <= 1'b0;
        midi_prime  <= 16'd0;
        midi_wr     <= 18'd0;
    end else if (reg_write) begin
        case (w_reg)
            6'h11: begin midi_en <= w_d[0]; midi_stereo <= w_d[1]; midi_prime <= w_d[31:16]; end
            6'h12: midi_wr <= w_d[17:0];
            default: ;
        endcase
    end
end

always @(posedge clk) begin
    dev_rst_p <= 1'b0;
    fb_ready  <= 1'b0;
    if (reset || core_reset) begin
        scratch      <= 32'd0;
        keys_sw      <= 28'd0;
        fb_base      <= 32'h30E00020;
        fb_managed   <= 1'b0;
        boot_hold    <= 1'b1;
        backlight    <= 3'd3;
        copy_src_q   <= 29'd0;
        copy_dst_q   <= 29'd0;
        restart_req  <= 1'b0;
        reinsert_req <= 1'b0;
        aud_en       <= 1'b0;
        aud_stereo   <= 1'b0;
        aud_prime    <= 16'd0;
        aud_step     <= 32'd0;
        aud_wr       <= 18'd0;
        ih_sw        <= 160'd0;
    end else begin
        if (dev_rst_p)
            ih_sw <= 160'd0;        // the monitor raises its levels again after a device reset
        if (restart)
            restart_req <= 1'b1;
        if (reinsert)
            reinsert_req <= 1'b1;
        if (reg_write) begin
            case (w_reg)
                6'h02: scratch   <= w_d;
                6'h03: dev_rst_p <= w_d[0];
                6'h05: keys_sw   <= w_d[27:0];
                6'h09: begin
                    fb_base   <= w_d;
                    boot_hold <= 1'b0;
                end
                6'h0B: begin aud_en <= w_d[0]; aud_stereo <= w_d[1]; aud_prime <= w_d[31:16]; end
                6'h0C: aud_step <= w_d;
                6'h0D: aud_wr   <= w_d[17:0];
                6'h10: begin
                    if (w_d[8] && !restart)
                        restart_req <= 1'b0;
                    if (w_d[9] && !reinsert)
                        reinsert_req <= 1'b0;
                end
                6'h15: if (!copy_busy) copy_src_q <= w_d[31:3];
                6'h16: if (!copy_busy) copy_dst_q <= w_d[31:3];
                6'h1C: begin
                    fb_base    <= w_d;
                    fb_managed <= 1'b1;
                    fb_ready   <= 1'b1;
                    boot_hold  <= 1'b0;
                end
                6'h1E: if (w_d <= 32'd5) backlight <= w_d[2:0];
                6'h20: ih_sw[31:0]    <= w_d;
                6'h21: ih_sw[63:32]   <= w_d;
                6'h22: ih_sw[95:64]   <= w_d;
                6'h23: ih_sw[127:96]  <= w_d;
                6'h24: ih_sw[159:128] <= w_d;
                default: ;
            endcase
        end
        if ((reg_write && w_reg == 6'h1D) || restart || dev_rst_p) begin
            fb_managed <= 1'b0;
            fb_ready   <= 1'b0;
            boot_hold  <= 1'b1;
            backlight  <= 3'd3;
        end
    end
end

reg [31:0] reg_rdata;
always @* begin
    case (araddr[7:2])
        6'h00: reg_rdata = MAGIC;
        6'h01: reg_rdata = VERSION;
        6'h02: reg_rdata = scratch;
        6'h04: reg_rdata = {4'd0, keys_hps};
        6'h05: reg_rdata = {4'd0, keys_sw};
        6'h06: reg_rdata = {4'd0, keys};
        6'h07: reg_rdata = {20'd0, dsp_resets, dsp_run, timer_levels, kbd_irq};
        6'h08: reg_rdata = {fb_frames, 16'd0};
        6'h09: reg_rdata = fb_base;
        6'h0B: reg_rdata = {aud_prime, 14'd0, aud_stereo, aud_en};
        6'h0C: reg_rdata = aud_step;
        6'h0D: reg_rdata = {14'd0, aud_wr};
        6'h0E: reg_rdata = {14'd0, aud_rd};
        6'h0F: reg_rdata = aud_under;
        6'h10: reg_rdata = {15'd0, cpu_speed, selected_battery, reinsert_req, restart_req, opts};
        6'h11: reg_rdata = {midi_prime, 14'd0, midi_stereo, midi_en};
        6'h12: reg_rdata = {14'd0, midi_wr};
        6'h13: reg_rdata = {14'd0, midi_rd};
        6'h14: reg_rdata = midi_under;
        6'h17: reg_rdata = {31'd0, copy_busy};
        6'h18: reg_rdata = fb_reading_base;
        6'h1D: reg_rdata = {31'd0, boot_hold};
        6'h1E: reg_rdata = {29'd0, backlight};
        6'h20: reg_rdata = ih_sw[31:0];
        6'h21: reg_rdata = ih_sw[63:32];
        6'h22: reg_rdata = ih_sw[95:64];
        6'h23: reg_rdata = ih_sw[127:96];
        6'h24: reg_rdata = ih_sw[159:128];
        6'h25: reg_rdata = {~pages_ready, 29'd0, ih_fiq, irq};
        default: reg_rdata = 32'd0;
    endcase
end

// ------------------------------------------------------------ read channel
// Registers, the keypad and empty space answer at once; the timers one cycle later; the device pages and the
// NAND when they say so (rpend holds the channel meanwhile).
localparam [1:0] R_IDLE = 2'd0, R_TIMERS = 2'd1, R_PAGES = 2'd2, R_NAND = 2'd3;
reg [1:0] r_wait;
always @(posedge clk) begin
    if (reset) begin
        rvalid <= 1'b0;
        rpend  <= 1'b0;
        r_wait <= R_IDLE;
    end else if (rpend) begin
        // a core reset drops the access in the device: it ends here, or core 1 would wait for it forever
        if (core_reset || r_wait == R_TIMERS || (r_wait == R_PAGES && pages_rvalid) ||
            (r_wait == R_NAND && n_ack)) begin
            rpend  <= 1'b0;
            r_wait <= R_IDLE;
            rvalid <= 1'b1;
            rdata  <= core_reset ? 32'd0 : r_wait == R_TIMERS ? timer_rdata :
                      r_wait == R_PAGES ? pages_rdata : n_rdata;
        end
    end else if (dev_rd && r_target == T_TIMERS) begin
        rpend  <= 1'b1;
        r_wait <= R_TIMERS;
    end else if (dev_rd && r_target == T_PAGES) begin
        rpend  <= 1'b1;
        r_wait <= R_PAGES;
    end else if (dev_rd && r_target == T_NAND) begin
        rpend  <= 1'b1;
        r_wait <= R_NAND;
    end else if (ar_take) begin
        rvalid <= 1'b1;
        rdata  <= core_reset         ? 32'd0 :
                  r_target == T_KBD  ? kbd_rdata :
                  r_target == T_REGS ? reg_rdata : 32'd0;
    end else if (rvalid && rready) begin
        rvalid <= 1'b0;
    end
end

endmodule
