// FPGA-owned directional choice. Image coordinates are not a 3D calibration.
// AVOID removal needs three seconds of healthy candidate-free UNKNOWN before neutral return.
module autonomous_avoid_selector #(
    parameter integer TICK_CYCLES=2400000,
    parameter integer STALE_CYCLES=6000000,
    parameter integer RETURN_COOLDOWN_CYCLES=72000000
)(
    input wire clk,rst,enabled,critical,pause_active,calibration_valid,pose_known,
    input wire [3:0] pose,
    input wire [2:0] current_bank,
    input wire [6:0] qualified_banks,
    input wire fresh,
    input wire [1:0] identity,
    input wire [8:0] x0,x1,
    input wire [7:0] y0,y1,
    output reg [3:0] projection_pose,
    output reg [2:0] projection_bank,
    input wire signed [12:0] ax,ay,bx,by,
    output reg result_valid,
    output reg [2:0] target_bank,
    output reg [3:0] result_pose,
    output wire [1:0] return_seconds,output wire return_pending,
    output wire stale
);
    reg [31:0] age,tick,clear_age;
    reg [1:0] confirmations,last_identity;
    reg [8:0] lx0,lx1;
    reg [7:0] ly0,ly1;
    wire box_ok=x0<=x1 && x1<320 && y0<=y1 && y1<240;
    assign stale=age>=STALE_CYCLES;
    // QVGA rows0..239: Y midpoint decides the vertical escape, X ignored.
    wire [8:0] vertical_sum={1'b0,ly0}+{1'b0,ly1};
    wire [2:0] vertical_choice=vertical_sum<239?3'd2:vertical_sum>239?3'd4:
        (current_bank==3?3'd2:current_bank);
    wire [2:0] selected=qualified_banks[vertical_choice]?vertical_choice:current_bank;
    assign return_pending=enabled && !stale && last_identity==0 && {ly1,ly0,lx1,lx0}==0;
    assign return_seconds=clear_age>=RETURN_COOLDOWN_CYCLES?0:
      clear_age>=RETURN_COOLDOWN_CYCLES*2/3?1:clear_age>=RETURN_COOLDOWN_CYCLES/3?2:3;
    always @(posedge clk or posedge rst) begin
        if(rst) begin
            age<=STALE_CYCLES;tick<=0;clear_age<=RETURN_COOLDOWN_CYCLES;
            confirmations<=0;last_identity<=0;lx0<=0;lx1<=0;ly0<=0;ly1<=0;
            projection_pose<=0;projection_bank<=3;result_valid<=0;target_bank<=3;result_pose<=0;
        end else begin
            result_valid<=0;
            if(age<STALE_CYCLES) age<=age+1;
            if(fresh) begin
                age<=0;last_identity<=identity;
                lx0<=x0;lx1<=x1;ly0<=y0;ly1<=y1;
                if(identity!=2 || !box_ok) confirmations<=0;
                else if(stale || last_identity!=2) confirmations<=1;
                else if(confirmations<3) confirmations<=confirmations+1'b1;
            end
            // Loss, PAUSE and decode faults must never stand in for removal.
            // Time advances during jaw protection; choices wait until it ends.
            if(!enabled) clear_age<=RETURN_COOLDOWN_CYCLES;
            else if(stale || pause_active || last_identity!=0 ||
                    {ly1,ly0,lx1,lx0}!=0 ||
                    (fresh && (identity!=0 || {y1,y0,x1,x0}!=0))) clear_age<=0;
            else if(clear_age<RETURN_COOLDOWN_CYCLES) clear_age<=clear_age+1;
            if(!enabled || !calibration_valid || critical || pause_active ||
               last_identity==1 || last_identity==3 || stale || !pose_known ||
               (fresh && identity!=last_identity)) tick<=0;
            else if(tick>=TICK_CYCLES-1) begin
                tick<=0;projection_pose<=pose;result_pose<=pose;
                if(last_identity==2 && (confirmations>=2 ||
                   (current_bank!=3 && confirmations>=1))) begin
                    target_bank<=selected;projection_bank<=selected;result_valid<=1;
                end else if(last_identity==0 && clear_age>=RETURN_COOLDOWN_CYCLES && qualified_banks[3]) begin
                    target_bank<=3;projection_bank<=3;result_valid<=1;
                end
            end else tick<=tick+1;
        end
    end
endmodule
