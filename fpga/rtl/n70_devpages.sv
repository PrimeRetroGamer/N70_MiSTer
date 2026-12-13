// SPDX-License-Identifier: GPL-3.0-or-later
// The OMAP device pages the core serves to the guest directly, so their accesses no longer trap:
//
//   page 0, guest 0xFFFEC000: MPU timers 1-3 (+0x500, +0x600, +0x700) and IH1 (+0xB00), around them the
//           watchdog, traffic controller, clock control (+0xE00) and DPLL1 (+0xF00)
//   page 1, guest 0xFFFE0000: IH2 banks 0-3 (+0x000-0x3FF) and ULPD (+0x800)
//   page 2, guest 0xFFFE1000: the configuration module (pin multiplexing, pull-ups, module configuration)
//
// Every word not decoded below keeps what was last written, as the monitor's register store did (hps/mon/io.c),
// including what the decoded registers do not answer themselves (IH CONTROL and ILRs). The words decoded here:
//   - the interrupt handlers' ITR, MIR, SIR_IRQ, SIR_FIQ (rtl/n70_ih.sv) and the MPU timers (rtl/n70_timers.sv)
//   - DPLL1_CTL (page 0 +0xF00) and ULPD APLL_CTRL (page 1 +0x84C) read as locked
//   - ARM_RSTCT1 (page 0 +0xE10) bit 2 releases the DSP: dsp_run follows it, and dsp_resets counts the writes
//     that hold the DSP in reset, so the monitor's fake DSP (hps/mon/dsp.c) sees a reset even when the guest
//     releases it again before the monitor looks. ARM_SYSST (+0xE18) reads with IDLE_DSP (bit 6) set.
//
// One access at a time: wr, or rd followed by rvalid three cycles later. Decoded registers act on 32-bit
// writes only; every write lands in the store. The store clears for 4096 cycles after reset (ready low).
module n70_devpages (
    input              clk, reset,
    input              wr, rd,
    input        [1:0] page,
    input       [11:0] addr,
    input        [3:0] wstrb,
    input       [31:0] wdata,
    output reg  [31:0] rdata,
    output reg         rvalid,
    output             ready,

    input      [159:0] sw_levels,     // the sources the monitor models, IH1 then IH2 banks 0-3
    input        [1:0] dmt_levels,    // IH1 lines 17 and 18
    input              kbd_level,     // IH2 line 1
    output             irq, fiq,
    output reg         dsp_run,
    output reg   [7:0] dsp_resets
);
    localparam [1:0] PAGE_IH1 = 2'd0, PAGE_IH2 = 2'd1;

    localparam [9:0] W_ARM_RSTCT1 = 10'h384, W_ARM_SYSST = 10'h386, W_DPLL1_CTL = 10'h3C0;   // page 0 words
    localparam [9:0] W_APLL_CTRL  = 10'h213;                                                 // page 1 word

    // the handler bank at an address: {hit, bank}, bank 0 IH1, 1-4 IH2 banks 0-3
    function automatic [3:0] bank_at(input [1:0] pg, input [11:0] a);
        if (pg == PAGE_IH1 && a[11:8] == 4'hB)
            bank_at = {1'b1, 3'd0};
        else if (pg == PAGE_IH2 && a[11:10] == 2'd0)
            bank_at = {1'b1, 3'd1 + {1'b0, a[9:8]}};
        else
            bank_at = 4'd0;
    endfunction

    // the MPU timer at an address (its control, load or value word): {hit, timer}
    function automatic [2:0] timer_at(input [1:0] pg, input [11:0] a);
        if (pg == PAGE_IH1 && a[11:8] >= 4'h5 && a[11:8] <= 4'h7 && a[7:4] == 4'd0 && a[3:2] != 2'd3)
            timer_at = {1'b1, a[9:8] - 2'd1};
        else
            timer_at = 3'd0;
    endfunction

    // ------------------------------------------------------------ read pipeline: rd -> s1 -> s2 -> rvalid
    reg        s1, s2;
    reg  [1:0] r_page;
    reg [11:0] r_addr;
    always @(posedge clk) begin
        s1 <= !reset && rd;
        s2 <= !reset && s1;
        rvalid <= !reset && s2;
        if (rd) begin
            r_page <= page;
            r_addr <= addr;
        end
    end

    // ------------------------------------------------------------ store
    reg [11:0] init_word;
    reg        initializing;
    assign ready = !initializing;
    always @(posedge clk)
        if (reset) begin
            init_word    <= 12'd0;
            initializing <= 1'b1;
        end else if (initializing) begin
            init_word <= init_word + 12'd1;
            if (&init_word)
                initializing <= 1'b0;
        end

    wire [11:0] store_word = initializing ? init_word : {page, addr[11:2]};
    wire  [3:0] store_mask = reset ? 4'd0 : initializing ? 4'hF : wr ? wstrb : 4'd0;
    wire [31:0] store_data = initializing ? 32'd0 : wdata;
    reg  [31:0] store_q, store_hold;
    genvar lane;
    generate
        for (lane = 0; lane < 4; lane = lane + 1) begin : store_lane
            (* ramstyle = "M10K, no_rw_check" *) reg [7:0] ram [0:4095];
            always @(posedge clk) begin
                if (store_mask[lane])
                    ram[store_word] <= store_data[8 * lane +: 8];
                if (rd)
                    store_q[8 * lane +: 8] <= ram[{page, addr[11:2]}];
            end
        end
    endgenerate
    always @(posedge clk)
        if (s1)
            store_hold <= initializing ? 32'd0 : store_q;

    // ------------------------------------------------------------ MPU timers
    // A timer sees the write's address, or the address of the read in flight.
    wire  [1:0] t_page = wr ? page : r_page;
    wire [11:0] t_addr = wr ? addr : r_addr;
    wire  [2:0] t_at   = timer_at(t_page, t_addr);
    wire  [2:0] mpu_expired;
    wire [31:0] mpu_rdata [0:2];
    genvar t;
    generate
        for (t = 0; t < 3; t = t + 1) begin : mpu
            n70_mpu_timer timer (
                .clk(clk), .reset(reset),
                .wr(wr && t_at[2] && t_at[1:0] == t), .offset(t_addr[3:0]),
                .wstrb(wstrb), .wdata(wdata), .rdata(mpu_rdata[t]), .expired(mpu_expired[t])
            );
        end
    endgenerate

    // ------------------------------------------------------------ interrupt handlers
    wire  [3:0] w_bank = bank_at(page, addr);
    wire  [3:0] r_bank = bank_at(r_page, r_addr);
    wire [31:0] ih_rvalue;
    n70_ih ih (
        .clk(clk), .reset(reset),
        .wr(wr && w_bank[3] && wstrb == 4'hF), .wbank(w_bank[2:0]), .wreg(addr[7:0]), .wdata(wdata),
        .rbank(r_bank[2:0]), .rreg(r_addr[7:0]), .rd_done(s2 && r_bank[3]), .rvalue(ih_rvalue),
        .levels({sw_levels[159:64],
                 sw_levels[63:32] | {30'd0, kbd_level, 1'b0},
                 sw_levels[31:0]  | {13'd0, dmt_levels, 17'd0}}),
        .latch({1'b0, mpu_expired[1], 3'd0, mpu_expired[0], 9'd0, mpu_expired[2], 16'd0}),   // lines 30, 26, 16
        .irq(irq), .fiq(fiq)
    );

    // ------------------------------------------------------------ the read's value
    wire [2:0] r_timer   = timer_at(r_page, r_addr);
    wire       r_ih_reg  = r_bank[3] && (r_addr[7:0] == 8'h00 || r_addr[7:0] == 8'h04 ||
                                         r_addr[7:0] == 8'h10 || r_addr[7:0] == 8'h14);
    wire       r_page0   = r_page == PAGE_IH1;
    always @(posedge clk)
        if (s2) begin
            if (r_ih_reg)
                rdata <= ih_rvalue;
            else if (r_timer[2])
                rdata <= mpu_rdata[r_timer[1:0]];
            else if (r_page0 && r_addr[11:2] == W_ARM_SYSST)
                rdata <= store_hold | 32'h40;
            else if (r_page0 && r_addr[11:2] == W_DPLL1_CTL)
                rdata <= store_hold | 32'h1;
            else if (r_page == PAGE_IH2 && r_addr[11:2] == W_APLL_CTRL)
                rdata <= store_hold | 32'h8000;
            else
                rdata <= store_hold;
        end

    // ------------------------------------------------------------ the fake DSP's reset line
    always @(posedge clk)
        if (reset) begin
            dsp_run    <= 1'b0;
            dsp_resets <= 8'd0;
        end else if (wr && page == PAGE_IH1 && addr[11:2] == W_ARM_RSTCT1 && wstrb[0]) begin
            dsp_run <= wdata[2];
            if (!wdata[2])
                dsp_resets <= dsp_resets + 8'd1;
        end
endmodule
