`timescale 1ns/1ps
module tb_symbol_capture_faults;
reg clk=0;always #5 clk=~clk;
reg resetn=0,fs=0,pv=0,cs=0,ov=0;reg [2:0] count=0;
reg [8:0] x=0;reg [7:0] y=0;wire fresh;wire [1:0] id;
symbol_stream_qvga dut(.clk(clk),.resetn(resetn),.i_frame_start(fs),
.i_pixel_valid(pv),.i_x(x),.i_y(y),.i_gray(8'd150),
.i_candidates_strobe(cs),.i_candidates({102'd0,8'd150,8'd90,9'd190,9'd130}),
.i_count(count),.i_overflow(ov),.o_result_strobe(fresh),.o_identity(id),
.o_box(),.o_x(),.o_y());
integer i;
task start;
begin @(negedge clk);pv=0;fs=1;@(negedge clk);fs=0;repeat(3) @(negedge clk);end
endtask
task candidates(input [2:0] n,input overflow);
begin count=n;ov=overflow;cs=1;@(negedge clk);cs=0;end endtask
task pixels(input integer n);
begin for(i=0;i<n;i=i+1) begin pv=1;x=i%320;y=i/320;@(negedge clk);end pv=0;end endtask
initial begin repeat(4) @(negedge clk);resetn=1;
start;candidates(0,1);if(id!=3) $fatal(1,"capacity fault ignored");
pixels(100);start;candidates(1,0);if(id!=3) $fatal(1,"short capture classified");
pixels(76800);start;candidates(1,0);
repeat(200) @(negedge clk);start;
if(id!=3) $fatal(1,"buffer overrun ignored");
pixels(76800);start;candidates(1,0);repeat(76500) @(negedge clk);
if(id!=0) $fatal(1,"fault did not recover / blank became command");
$display("PASS autonomous frame capture: overflow, incomplete frame, replay overrun and recovery");$finish;end
initial begin #5000000;$fatal(1,"timeout");end
endmodule
