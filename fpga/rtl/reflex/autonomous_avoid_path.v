module autonomous_avoid_path(input wire clk,input wire [3:0] joint,pose,input wire [2:0] origin,destination,input wire [4:0] fraction,output wire signed [8:0] correction);
function [4:0] vertex;input [2:0] b;input [3:0] p;begin vertex=31;case({b,p})
7'd48:vertex=5'd0;
7'd32:vertex=5'd1;
7'd64:vertex=5'd2;
7'd49:vertex=5'd3;
7'd33:vertex=5'd4;
7'd65:vertex=5'd5;
7'd50:vertex=5'd6;
7'd34:vertex=5'd7;
7'd66:vertex=5'd8;
endcase end endfunction
wire [4:0] a=vertex(origin,pose),b=vertex(destination,pose);wire reverse=a>b;wire [4:0] low=reverse?b:a,high=reverse?a:b;reg [4:0] path_edge;reg valid;
always @* begin path_edge=0;valid=1;case({low,high})
10'd1:path_edge=5'd0;
10'd2:path_edge=5'd1;
10'd34:path_edge=5'd2;
10'd100:path_edge=5'd3;
10'd101:path_edge=5'd4;
10'd133:path_edge=5'd5;
default:valid=0;endcase end
wire [4:0] f=reverse?16-fraction:fraction;wire [11:0] address=path_edge*150+(f-1)*10+joint;reg signed [8:0] rom[0:4095];reg signed [8:0] value;reg useful;
initial $readmemh("fpga/sim/replay/avoid_path_corrections.mem",rom);
always @(posedge clk) begin value<=rom[address];useful<=valid && fraction>0 && fraction<16 && joint<10;end
assign correction=useful?value:9'sd0;endmodule
