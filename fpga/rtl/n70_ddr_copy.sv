// SPDX-License-Identifier: GPL-3.0-or-later
// Copies complete 8-byte beats between DDR regions owned by the monitor.
// With expand set, the source is RGB565 pixels (low half of each 32-bit word first) and every pixel is
// written as a 32-bit XRGB word, the bits of each channel repeated into the low bits as the monitor does:
// length counts source beats, the destination gets twice as many and must be 16-byte aligned.
// The caller keeps the source and destination stable until busy falls.
module n70_ddr_copy (
    input             clk, reset, start,
    input      [28:0] source, destination,
    input      [15:0] length,
    input             expand,
    output            busy,
    output            done,

    input             ddr_busy,
    output      [7:0] burstcnt,
    output     [28:0] address,
    input      [63:0] read_data,
    input             read_valid,
    output            rd,
    output reg [63:0] write_data,
    output            we
);
    localparam IDLE = 4'd0, PLAN = 4'd1, READ_REQ = 4'd2, RECEIVE = 4'd3,
               WRITE_PREP = 4'd4, WRITE_DATA = 4'd5, FENCE_REQ = 4'd6,
               FENCE_WAIT = 4'd7, COMPLETE = 4'd8;
    reg [3:0] state;
    reg [28:0] src, dst;
    reg [15:0] remaining;
    reg [6:0] burst;            // source beats of this burst
    reg [5:0] index;
    reg ex;
    reg [63:0] buffer [0:63];

    // Keep each burst within a 512-byte boundary on both sides.
    wire [6:0] src_span = 7'd64 - {1'b0, src[5:0]};
    wire [6:0] dst_span = 7'd64 - {1'b0, dst[5:0]};
    wire [6:0] span = src_span < dst_span ? src_span : dst_span;
    wire [6:0] ex_span = src_span < {1'b0, dst_span[6:1]} ? src_span : {1'b0, dst_span[6:1]};
    wire [6:0] wburst = ex ? {burst[5:0], 1'b0} : burst;
    wire accept_write = state == WRITE_DATA && !ddr_busy;
    wire rlast = {1'b0, index} + 7'd1 == burst;
    wire wlast = {1'b0, index} + 7'd1 == wburst;

    function [31:0] xrgb(input [15:0] v);
        xrgb = {8'd0, v[15:11], v[15:13], v[10:5], v[10:9], v[4:0], v[4:2]};
    endfunction

    // the destination beat with index n
    wire [5:0] next = state == WRITE_PREP ? 6'd0 : index + 6'd1;
    wire [63:0] word = buffer[ex ? {1'b0, next[5:1]} : next];
    wire [31:0] half = next[0] ? word[63:32] : word[31:0];
    wire [63:0] out = ex ? {xrgb(half[31:16]), xrgb(half[15:0])} : word;

    assign busy = state != IDLE;
    assign done = state == COMPLETE;
    assign rd = state == READ_REQ || state == FENCE_REQ;
    assign we = state == WRITE_DATA;
    assign burstcnt = state == FENCE_REQ ? 8'd1 : we ? {1'b0, wburst} : {1'b0, burst};
    assign address = state == FENCE_REQ ? dst - 29'd1 : we ? dst : src;

    always @(posedge clk) begin
        if (state == RECEIVE && read_valid)
            buffer[index] <= read_data;
        if (state == WRITE_PREP || (accept_write && !wlast))
            write_data <= out;
    end

    always @(posedge clk) begin
        if (reset) begin
            state <= IDLE;
        end else case (state)
            IDLE: if (start && length != 0) begin
                src <= source;
                dst <= destination;
                remaining <= length;
                ex <= expand;
                state <= PLAN;
            end
            PLAN: begin
                if (ex)
                    burst <= remaining < {9'd0, ex_span} ? remaining[6:0] : ex_span;
                else
                    burst <= remaining < {9'd0, span} ? remaining[6:0] : span;
                index <= 0;
                state <= READ_REQ;
            end
            READ_REQ: if (!ddr_busy) state <= RECEIVE;
            RECEIVE: if (read_valid) begin
                if (rlast)
                    state <= WRITE_PREP;
                index <= index + 6'd1;
            end
            WRITE_PREP: begin
                index <= 0;
                state <= WRITE_DATA;
            end
            WRITE_DATA: if (accept_write) begin
                index <= index + 6'd1;
                if (wlast) begin
                    src <= src + {{22{1'b0}}, burst};
                    dst <= dst + {{22{1'b0}}, wburst};
                    remaining <= remaining - {9'd0, burst};
                    state <= remaining == {9'd0, burst} ? FENCE_REQ : PLAN;
                end
            end
            // Flush the port's ordered write queue before handing DDR to another master.
            FENCE_REQ: if (!ddr_busy) state <= FENCE_WAIT;
            FENCE_WAIT: if (read_valid) state <= COMPLETE;
            COMPLETE: state <= IDLE;
            default: state <= IDLE;
        endcase
    end
endmodule
