// SPDX-License-Identifier: GPL-3.0-or-later
// Two OMAP dual-mode timers on page 0xFFFB1000; register behavior follows dev.c.
module n70_dmt (
    input             clk, reset, tick, write_reg,
    input      [9:0]  offset,
    input      [3:0]  strb,
    input      [31:0] data,
    output reg [31:0] rdata,
    output            irq
);
reg [31:0] control, enable_irq, reload, count, match_value;
reg [2:0] status;
reg [7:0] fraction;
wire [7:0] prescale_mask = 8'hFF >> (3'd7 - control[4:2]);
wire step = tick && control[0] && (!control[5] || (fraction & prescale_mask) == prescale_mask);
wire overflow = step && (&count);
// One match event when the count reaches TMAR (or TMAR is set to the count), as on the OMAP: not again
// while the count stays at or leaves the value.
wire match_equal = control[6] && count == match_value;
reg match_equal_q;
wire match_event = match_equal && !match_equal_q;
wire [2:0] clear_status = write_reg && offset == 10'h018 && strb[0] ? data[2:0] : 3'b0;
// A sub-word write changes only the bytes it covers.
function [31:0] merge(input [31:0] old);
    merge = {strb[3] ? data[31:24] : old[31:24], strb[2] ? data[23:16] : old[23:16],
             strb[1] ? data[15:8] : old[15:8], strb[0] ? data[7:0] : old[7:0]};
endfunction
assign irq = |(status & enable_irq[2:0]);

always @* begin
    case (offset)
        10'h014: rdata = 1;
        10'h018: rdata = {29'd0, status};
        10'h01c: rdata = enable_irq;
        10'h024: rdata = control;
        10'h028: rdata = count;
        10'h02c: rdata = reload;
        10'h034: rdata = 0;
        10'h038: rdata = match_value;
        default: rdata = 0;
    endcase
end

always @(posedge clk) begin
    if (reset) begin
        control <= 0;
        enable_irq <= 0;
        reload <= 0;
        count <= 0;
        match_value <= 0;
        fraction <= 0;
        status <= 0;
        match_equal_q <= 0;
    end else begin
        match_equal_q <= match_equal;
        status <= (status | {1'b0, overflow, match_event}) & ~clear_status;
        if (tick && control[0])
            fraction <= control[5] ? (fraction + 8'd1) & prescale_mask : 8'd0;
        if (step) begin
            if (!overflow)
                count <= count + 32'd1;
            else if (control[1])
                count <= reload;
            else
                control[0] <= 0;
        end
        if (write_reg) begin
            case (offset)
                10'h01c: enable_irq <= merge(enable_irq);
                10'h024: control <= merge(control);
                10'h028: count <= merge(count);
                10'h02c: reload <= merge(reload);
                10'h030: count <= reload;
                10'h038: match_value <= merge(match_value);
                default: ;
            endcase
        end
    end
end
endmodule

module n70_timers (
    input             clk, reset, wr, rd,
    input      [11:0] addr,
    input      [3:0]  wstrb,
    input      [31:0] wdata,
    output     [1:0]  levels,
    output reg [31:0] rdata
);
// 50 MHz : 32768 Hz = 390625 : 256, shared between both timers.
reg [18:0] phase;
wire [19:0] next_phase = {1'b0, phase} + 20'd256;
wire tick = next_phase >= 20'd390625;
wire [19:0] wrapped_phase = next_phase - 20'd390625;
always @(posedge clk)
    if (reset) phase <= 0;
    else phase <= tick ? wrapped_phase[18:0] : next_phase[18:0];

// Keep the rest of the mapped page as ordinary read-back, as in io.c.
reg [31:0] mem_data, live_data;
reg read_live, initializing;
reg [9:0] init_word;
wire aligned = addr[1:0] == 0;
wire [1:0] slot = addr[11:10];
wire [9:0] offset = addr[9:0];
wire timer_slot = slot == 1 || slot == 3;
wire live_reg = (offset == 10'h014 || offset == 10'h018 || offset == 10'h01c ||
                 offset == 10'h024 || offset == 10'h028 || offset == 10'h02c ||
                 offset == 10'h034 || offset == 10'h038);
wire [31:0] first_data, second_data;
n70_dmt first(clk, reset, tick, wr && aligned && slot == 1, offset, wstrb, wdata, first_data, levels[0]);
n70_dmt second(clk, reset, tick, wr && aligned && slot == 3, offset, wstrb, wdata, second_data, levels[1]);

// A single write address per byte lane lets Quartus infer block RAM.
wire [9:0] write_word = initializing ? init_word : addr[11:2];
wire [31:0] write_data = initializing ? 32'd0 : wdata;
wire [3:0] write_mask = reset ? 4'd0 : initializing ? 4'hf : wr ? wstrb : 4'd0;
reg read_init;
genvar lane;
generate
    for (lane = 0; lane < 4; lane = lane + 1) begin : readback_lane
        (* ramstyle = "M10K,no_rw_check" *) reg [7:0] lane_mem [0:1023];
        always @(posedge clk) begin
            if (write_mask[lane])
                lane_mem[write_word] <= write_data[lane*8 +: 8];
            if (rd)
                mem_data[lane*8 +: 8] <= lane_mem[addr[11:2]];
        end
    end
endgenerate
always @(posedge clk) begin
    if (reset) begin
        init_word <= 0;
        initializing <= 1;
    end else if (initializing) begin
        init_word <= init_word + 10'd1;
        if (&init_word) initializing <= 0;
    end
    if (rd) begin
        read_init <= initializing;
        live_data <= slot == 1 ? first_data : second_data;
        read_live <= aligned && timer_slot && live_reg;
    end
end
always @* rdata = read_live ? live_data : read_init ? 32'd0 : mem_data;
endmodule

// One OMAP MPU timer (control, load and value words), counting at 12 MHz. Three of them sit on the IH1 page
// (rtl/n70_devpages.sv); expired pulses once per count through zero.
module n70_mpu_timer (
    input             clk, reset, wr,
    input      [3:0]  offset, wstrb,
    input      [31:0] wdata,
    output reg [31:0] rdata,
    output            expired
);
    reg [4:0] phase;
    reg [31:0] control, reload, value;
    reg [7:0] prescale;
    wire [5:0] next_phase = {1'b0, phase} + 6'd6;
    wire count_clk = next_phase >= 6'd25;  // 12 MHz from 50 MHz
    wire [5:0] wrapped_phase = next_phase - 6'd25;
    wire [7:0] mask = 8'hff >> (3'd7 - control[4:2]);
    wire step = control[0] && count_clk && (prescale & mask) == mask;
    wire [31:0] byte_mask = {{8{wstrb[3]}}, {8{wstrb[2]}}, {8{wstrb[1]}}, {8{wstrb[0]}}};
    wire [31:0] next_control = (control & ~byte_mask) | (wdata & byte_mask);
    wire [31:0] next_reload = (reload & ~byte_mask) | (wdata & byte_mask);
    assign expired = step && value == 0;

    always @* begin
        case (offset)
            4'h0: rdata = control;
            4'h4: rdata = reload;
            4'h8: rdata = value;
            default: rdata = 0;
        endcase
    end

    always @(posedge clk) begin
        if (reset) begin
            phase <= 0;
            control <= 0;
            reload <= 0;
            value <= 0;
            prescale <= 0;
        end else begin
            phase <= count_clk ? wrapped_phase[4:0] : next_phase[4:0];
            if (count_clk && control[0])
                prescale <= (prescale + 8'd1) & mask;
            if (step) begin
                if (value != 0)
                    value <= value - 32'd1;
                else if (control[1] && reload != 0)
                    value <= reload;
                else
                    control[0] <= 0;
            end
            if (wr && offset == 4'h0) begin
                control <= next_control;
                if (next_control[0] && !control[0]) begin
                    value <= reload;
                    prescale <= 0;
                end
            end
            if (wr && offset == 4'h4) begin
                reload <= next_reload;
                value <= next_reload;
            end
        end
    end
endmodule

// The monitor's wake (FPGA-to-HPS SPI 75): set by a rising DMT or keypad level, held until the monitor
// acknowledges it (bridge TIMER_ACK).
module n70_peripheral_wake (
    input            clk, reset, ack_wake,
    input      [2:0] levels,
    output reg       wake
);
    reg [2:0] previous_levels;
    always @(posedge clk) begin
        if (reset) begin
            previous_levels <= 0;
            wake <= 0;
        end else begin
            previous_levels <= levels;
            if (|(levels & ~previous_levels))
                wake <= 1;
            else if (ack_wake)
                wake <= 0;
        end
    end
endmodule
