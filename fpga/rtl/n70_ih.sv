// SPDX-License-Identifier: GPL-3.0-or-later
// OMAP1710 interrupt handlers: IH1 and IH2's four banks, as the monitor's model had them (hps/mon/dev.c,
// struct ih). Bank 0 is IH1, banks 1-4 are IH2 banks 0-3. rtl/n70_devpages.sv decodes the guest's accesses.
//
// Registers of a bank, by offset:
//   0x00 ITR      read: latched lines | source levels; write: ANDs the latched lines
//   0x04 MIR      mask, 1 = masked (all masked after reset)
//   0x10 SIR_IRQ  read: the pending unmasked IRQ line with the lowest ILR priority (ties: the lowest line), or 0.
//                 The read clears that line's latch and gates the bank until a CONTROL write. IH2 bank 0's SIR
//                 answers for banks 1-4, as 32 * (bank - 1) + line.
//   0x14 SIR_FIQ  reads 0: guest FIQs are not delivered
//   0x18 CONTROL  write bit 0 or 1: ungate the bank (IH2 bank 0: banks 2-4 too)
//   0x1C-0x98     ILR of line n at 0x1C + 4n: bit 0 FIQ, bits 6-2 priority
//   0x9C ISR      write: sets latched lines
// rvalue covers ITR, MIR, SIR_IRQ and SIR_FIQ; CONTROL and the ILRs read back from the page store.
//
// IH1 line 0 is IH2's IRQ output: up while an ungated IH2 bank has a pending unmasked IRQ line. The guest's
// IRQ is up while IH1 is ungated and has one.
module n70_ih (
    input              clk, reset,

    input              wr,            // a 32-bit write of wdata to register wreg of bank wbank
    input        [2:0] wbank,
    input        [7:0] wreg,
    input       [31:0] wdata,

    input        [2:0] rbank,         // the register being read; rvalue is combinational
    input        [7:0] rreg,
    input              rd_done,       // that read completes now: SIR_IRQ's side effects
    output      [31:0] rvalue,

    input      [159:0] levels,        // source levels, bank k at bits 32k+31..32k
    input       [31:0] latch,         // IH1 lines to latch this cycle (the MPU timers' expiries)

    output reg         irq,
    output reg         fiq
);
    reg  [31:0] itr  [0:4];
    reg  [31:0] mir  [0:4];
    reg  [31:0] fiqm [0:4];
    reg [159:0] prio [0:4];           // 5 bits per line
    reg   [4:0] gate;

    // ------------------------------------------------------------ pending lines
    wire [31:0] lv   [0:4];
    wire [31:0] pend [0:4];
    wire  [3:0] ih2_up;
    genvar k;
    generate
        for (k = 1; k <= 4; k = k + 1) begin : ih2
            assign lv[k]         = levels[32 * k +: 32];
            assign pend[k]       = (itr[k] | lv[k]) & ~mir[k];
            assign ih2_up[k - 1] = !gate[k] && |(pend[k] & ~fiqm[k]);
        end
    endgenerate
    assign lv[0]   = levels[31:0] | {31'd0, |ih2_up};
    assign pend[0] = (itr[0] | lv[0]) & ~mir[0];

    always @(posedge clk) begin
        irq <= !reset && !gate[0] && |(pend[0] & ~fiqm[0]);
        fiq <= !reset && |(pend[0] & fiqm[0]);
    end

    // the pending IRQ line with the lowest priority value, per bank, one cycle late: {valid, line}
    function automatic [5:0] best_line(input [31:0] p, input [159:0] pr);
        reg       v  [0:31];
        reg [4:0] q  [0:31];
        reg [4:0] ix [0:31];
        integer s, i;
        for (i = 0; i < 32; i = i + 1) begin
            v[i]  = p[i];
            q[i]  = pr[5 * i +: 5];
            ix[i] = i[4:0];
        end
        for (s = 1; s < 32; s = s * 2)
            for (i = 0; i < 32; i = i + 2 * s)
                if (v[i + s] && (!v[i] || q[i + s] < q[i])) begin
                    v[i]  = 1'b1;
                    q[i]  = q[i + s];
                    ix[i] = ix[i + s];
                end
        best_line = {v[0], ix[0]};
    endfunction
    reg [5:0] best [0:4];
    integer b;
    always @(posedge clk)
        for (b = 0; b < 5; b = b + 1)
            best[b] <= best_line(pend[b] & ~fiqm[b], prio[b]);

    // ------------------------------------------------------------ reads
    // SIR_IRQ: the first bank of the read's range with a pending line (IH2 bank 0's range is banks 1-4)
    wire [2:0] sir_last = rbank == 3'd1 ? 3'd4 : rbank;
    reg  [2:0] sir_bank;
    reg        sir_hit;
    integer j;
    always @* begin
        sir_hit  = 1'b0;
        sir_bank = rbank;
        for (j = 4; j >= 0; j = j - 1)
            if (j >= rbank && j <= sir_last && best[j][5]) begin
                sir_hit  = 1'b1;
                sir_bank = j[2:0];
            end
    end
    wire [2:0]  sir_offset = sir_bank - rbank;
    wire [31:0] sir_value  = sir_hit ? {25'd0, sir_offset[1:0], best[sir_bank][4:0]} : 32'd0;
    wire        sir_ack    = rd_done && rreg == 8'h10 && sir_hit;

    assign rvalue = rreg == 8'h00 ? itr[rbank] | lv[rbank] :
                    rreg == 8'h04 ? mir[rbank] :
                    rreg == 8'h10 ? sir_value : 32'd0;

    // ------------------------------------------------------------ writes, SIR side effects, latches
    wire [7:0] ilr_offset = wreg - 8'h1C;
    wire [4:0] ilr_line   = ilr_offset[6:2];
    integer n;
    always @(posedge clk) begin
        if (reset) begin
            for (n = 0; n < 5; n = n + 1) begin
                itr[n]  <= 32'd0;
                mir[n]  <= 32'hFFFFFFFF;
                fiqm[n] <= 32'd0;
                prio[n] <= 160'd0;
            end
            gate <= 5'd0;
        end else begin
            for (n = 0; n < 5; n = n + 1)
                itr[n] <= (itr[n] & (wr && wbank == n && wreg == 8'h00 ? wdata : 32'hFFFFFFFF)
                                  & ~(sir_ack && sir_bank == n ? 32'd1 << best[n][4:0] : 32'd0))
                        | (wr && wbank == n && wreg == 8'h9C ? wdata : 32'd0)
                        | (n == 0 ? latch : 32'd0);
            if (wr) begin
                if (wreg == 8'h04)
                    mir[wbank] <= wdata;
                else if (wreg == 8'h18 && |wdata[1:0]) begin
                    gate[wbank] <= 1'b0;
                    if (wbank == 3'd1)
                        gate[4:2] <= 3'd0;
                end else if (wreg >= 8'h1C && wreg <= 8'h98 && wreg[1:0] == 2'd0) begin
                    prio[wbank][5 * ilr_line +: 5] <= wdata[6:2];
                    fiqm[wbank][ilr_line]          <= wdata[0];
                end
            end
            if (sir_ack) begin
                gate[sir_bank] <= 1'b1;
                gate[rbank]    <= 1'b1;
            end
        end
    end
endmodule
