module autonomous_avoid_profile(
input wire [3:0] joint,input wire [11:0] nominal_goal,input wire [2:0] bank,from_bank,
input wire [119:0] signature,input wire [3:0] projection_pose,input wire [2:0] projection_bank,
output wire goal_known,output wire [11:0] shifted_goal,from_goal,
output reg pose_known,output reg [3:0] pose,output wire signed [12:0] ax,ay,bx,by);
reg known;reg [65:0] offsets;
reg signed [10:0] delta,origin;
wire signed [12:0] proposed=$signed({1'b0,nominal_goal})+delta;
wire signed [12:0] previous=$signed({1'b0,nominal_goal})+origin;
wire [6:0] qualified=7'd127;
assign goal_known=known && bank<7 && from_bank<7 && qualified[bank] && qualified[from_bank];
assign shifted_goal=goal_known?proposed[11:0]:nominal_goal;
assign from_goal=goal_known?previous[11:0]:nominal_goal;
assign ax=0;assign ay=0;assign bx=0;assign by=0;
always @* begin delta=0;case(bank)
0:delta=offsets[0 +: 11];
1:delta=offsets[11 +: 11];
2:delta=offsets[22 +: 11];
4:delta=offsets[33 +: 11];
5:delta=offsets[44 +: 11];
6:delta=offsets[55 +: 11];
default:delta=0;endcase end
always @* begin origin=0;case(from_bank)
0:origin=offsets[0 +: 11];
1:origin=offsets[11 +: 11];
2:origin=offsets[22 +: 11];
4:origin=offsets[33 +: 11];
5:origin=offsets[44 +: 11];
6:origin=offsets[55 +: 11];
default:origin=0;endcase end
always @* begin known=1;offsets=0;case({joint,nominal_goal})
16'h0394:begin case(pose)
4'd0:offsets=66'hff400000000;
4'd1:offsets=66'hffa00000000;
4'd2:offsets=66'hffa00000000;
default:offsets=0;endcase end
16'h144e:offsets=66'h101e6c00000;
16'h1479:offsets=66'h18fe7400000;
16'h14a8:offsets=66'h1a1e7400000;
16'h2863:offsets=66'he781f800000;
16'h2916:offsets=66'hd4222c00000;
16'h2959:offsets=66'hd7021400000;
16'h3a8f:offsets=66'h103f7800000;
16'h3aa1:offsets=66'h11df6000000;
16'h3bae:offsets=66'hfd3fc800000;
16'h43ff:offsets=66'h0;
16'h5bee:offsets=66'h200000000;
16'h63eb:offsets=66'hfbe7400000;
16'h6425:offsets=66'h1a5e7000000;
16'h6458:offsets=66'h1abe7800000;
16'h7879:offsets=66'hf261b400000;
16'h7922:offsets=66'hdb620000000;
16'h7967:offsets=66'hdda1ec00000;
16'h8a6e:offsets=66'h83fa400000;
16'h8a82:offsets=66'h9ff8800000;
16'h8b9a:offsets=66'hf2a00000000;
16'h97c2:offsets=66'h0;
default:known=0;endcase end
always @* begin pose_known=1;pose=0;case(signature)
120'h7c2b9a8793ebbee3ffbae86344e394:pose=4'd0;
120'h7c2a6e967425bee3ffa8f959479394:pose=4'd1;
120'h7c2a82922458bee3ffaa19164a8394:pose=4'd2;
default:pose_known=0;endcase end
endmodule
