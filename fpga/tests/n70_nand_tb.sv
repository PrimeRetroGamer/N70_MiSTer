// SPDX-License-Identifier: GPL-3.0-or-later
// Exercise the controller with a small DDR model. Use Icarus with -g2012.
`timescale 1ns/1ps
module n70_nand_tb;
reg clk=0, reset=1, req=0, we=0;
always #5 clk=~clk;
reg [11:0] addr;
reg [2:0] size;
reg [3:0] strb;
reg [31:0] wd;
wire ack,rd,wr;
wire nand_busy,nand_rd,nand_wr,nand_ready;
wire [28:0] nand_addr;
wire [7:0] nand_count,nand_be;
wire [63:0] nand_write,nand_read;
reg [15:0] cycles=0;
reg video_req=0,video_pending=0;
wire video_busy,video_ready;
integer video_beats=0;
wire busy = cycles[2:0]==2 || cycles[3:0]==7;
always @(posedge clk) begin
 cycles<=cycles+1;
 if (!reset && !video_req && !video_pending && cycles[3:0]==0) video_req<=1;
 if (video_req && !video_busy) begin video_req<=0;video_pending<=1;end
 if (video_ready) begin video_beats<=video_beats+1;if(video_beats%4==3)video_pending<=0;end
end
wire [31:0] data;
wire [28:0] da;
wire [7:0] burst,be;
wire [63:0] di;
reg [63:0] dout;
reg valid=0;
n70_nand dut(clk,reset,req,we,addr,size,strb,wd,ack,data,nand_busy,nand_count,nand_addr,
             nand_read,nand_ready,nand_rd,nand_write,nand_be,nand_wr);
n70_ddr_arb arb(
 .clk(clk),.reset(reset),
 .a_busy(video_busy),.a_burstcnt(8'd4),.a_addr(29'd0),.a_dout(),.a_dout_ready(video_ready),
 .a_rd(video_req),.a_din(64'd0),.a_be(8'd0),.a_we(1'b0),
 .b_busy(nand_busy),.b_burstcnt(nand_count),.b_addr(nand_addr),.b_dout(nand_read),
 .b_dout_ready(nand_ready),.b_rd(nand_rd),.b_din(nand_write),.b_be(nand_be),.b_we(nand_wr),
 .DDRAM_BUSY(busy),.DDRAM_BURSTCNT(burst),.DDRAM_ADDR(da),.DDRAM_DOUT(dout),
 .DDRAM_DOUT_READY(valid),.DDRAM_RD(rd),.DDRAM_DIN(di),.DDRAM_BE(be),.DDRAM_WE(wr));
localparam CHIP='h7200000, DIRTY='h70bfc00;
reg [63:0] chip[0:2111];
integer pos,remaining=0,j,i,errors=0,dirty=0;
always @(posedge clk) begin
 valid<=0;
 if(rd && !busy) begin pos=da-CHIP; remaining=burst; end
 if(remaining && cycles[2:0]!=4) begin dout<=pos<0 ? 0 : chip[pos]; valid<=1; pos=pos+1; remaining=remaining-1; end
 if(wr && !busy && da==DIRTY) dirty<=dirty+1;
 else if(wr && !busy) for(j=0;j<8;j=j+1) if(be[j]) chip[da-CHIP][j*8+:8]<=di[j*8+:8];
end
task access(input bit write_op,input [11:0] a,input [31:0] v,input [2:0] s);
 begin @(negedge clk); addr=a; wd=v; size=s; strb=(1<<(1<<s))-1; we=write_op; req=1;
 do @(negedge clk); while (!ack);
 req=0; @(negedge clk); end
endtask
task cmd(input [7:0] c); access(1,'hc20,c,0); endtask
task address(input [31:0] a); access(1,'hc08,a,2); endtask
task checkread(input [2:0] s,input [31:0] want,input string label_);
 begin access(0,'hc54,0,s); if(data!==want) begin
 $display("FAIL %s expected %h got %h",label_,want,data); errors++; end end
endtask
initial begin
 for(i=0;i<2112;i++) chip[i]=~64'd0;
 chip[0]=64'h12345678abcdef13; chip[66]=64'h0000000000000011;
 chip[67]=64'h0000000000000088;
 repeat(3) @(negedge clk); reset=0;
 cmd('h10); cmd('h70); checkread(0,'hc1,"stray program");
 cmd('hff);cmd('hd0);cmd('h70);checkread(0,'hc1,"stray erase");
 address(0); cmd('h90);checkread(2,'hffff36ec,"ID");
 address(512);cmd(0);checkread(0,'h11,"page 1");
 cmd('hff);address(0);cmd(0);checkread(0,'h13,"reset cache tag");
 address(512+8);cmd('h80);access(1,'hc04,'h99,0);cmd('h10);cmd('h70);checkread(0,'hc0,"program status");
 address(512+8);cmd(0);checkread(0,'h88,"AND uses destination word");
 address('h4000000);cmd(0);checkread(0,'hff,"invalid row");
 address('h4000000);cmd('h80);access(1,'hc04,0,0);cmd('h10);cmd('h70);checkread(0,'hc1,"invalid program");
 address(0);cmd(0);checkread(0,'h13,"invalid write preserved page zero");
 address(0);cmd(0);for(i=0;i<256;i++) access(0,'hc54,0,2);checkread(0,'hff,"past end does not wrap");
 address(0);cmd('h60);cmd('hd0);cmd('h70);checkread(0,'hc0,"erase status");
 address(0);cmd(0);checkread(2,'hffffffff,"erase data");
 // Program a whole page through the word FIFO, then check every byte after evicting it.
 address(2<<9);cmd(0);cmd('h80);
 for(i=0;i<132;i++) access(1,'hc54,32'h31415926^(i*32'h01030711),2);
 access(1,'hc54,0,2); // the C FIFO discards bytes beyond one page
 cmd('h10);cmd('h70);checkread(0,'hc0,"full FIFO");
 address(0);cmd(0);address(2<<9);cmd(0);
 for(i=0;i<132;i++) checkread(2,32'h31415926^(i*32'h01030711),"evicted full page");
 // A program extending past the spare area fails atomically and never dirties a block.
 address((2<<9)+15);cmd('h50);cmd('h80);access(1,'hc54,0,1);
 cmd('h10);cmd('h70);checkread(0,'hc1,"past end program");
 cmd('h50);checkread(0,(32'h31415926^(131*32'h01030711))>>24,"failed program preserved spare");
 // Read the same page after abandoning a staged program, then check mixed-width reads.
 address(2<<9);cmd(0);cmd('h80);access(1,'hc54,0,0);cmd(0);
 checkread(0,'h26,"aborted program");checkread(1,'h4159,"halfword at odd cursor");
 checkread(2,'h425e3731,"word spans FIFO beats");
 if(dirty!=3) begin $display("FAIL dirty writes %d expected 3",dirty);errors++;end
 if(!video_beats) $fatal(1,"video client never received data");
 if(errors) $fatal(1,"%d failures",errors);
 $display("PASS NAND command, address, FIFO, program, erase and dirty tracking");$finish;
end
initial begin #3000000;$fatal(1,"timeout");end
endmodule
