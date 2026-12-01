// FPGA-owned goal staging and synchronized body motion. No host bank/phase.
// Each host body-goal ACK is a real servo ACK for holding its current goal.
// Once ten ordinary goals are received, FPGA applies their shifted equivalents
// with speeds/accelerations scaled to a common duration. Jaw traffic is intact.
module autonomous_avoid_engine #(
 parameter integer TICK_CYCLES=240000,STALE_CYCLES=6000000,
 parameter integer RETURN_COOLDOWN_CYCLES=72000000,
 parameter integer INTERPOLATION_INTERVAL_CYCLES=1500000,
 parameter integer GUARD_CYCLES=3600,RESPONSE_TIMEOUT_CYCLES=240000,
 parameter [6:0] QUALIFIED_BANKS=7'b0001000,
 parameter [6:0] PROFILE_GEOMETRY_MASK=7'b1111111,
 parameter integer BODY_MAX_CPS=1000,BODY_ACCEL=40,
 parameter integer BLEND_STEP=8,
 parameter integer TRACKING_TOL_COUNTS=25,PROGRESS_TIMEOUT_CYCLES=72000000,
 parameter integer NEAR_SETTLE_TOL_COUNTS=32,NEAR_SETTLE_STILL_COUNTS=3,
 parameter integer NEAR_SETTLE_MIN_CYCLES=4800000
)(
 input wire clk,rst,armed,calibration_valid,critical,pause_active,takeover,fresh,transfer_busy,
 output reg transfer_locked,pending_valid,output reg [2:0] pending_bank,
 input wire [1:0] identity,input wire [8:0] x0,x1,input wire [7:0] y0,y1,
 input wire host_valid,output wire host_ready,
 input wire [7:0] host_inst,host_id,host_expected,input wire [5:0] host_count,
 input wire [255:0] host_params,output wire cmd_valid,input wire cmd_ready,
 output reg [7:0] cmd_inst,cmd_id,cmd_expected,output reg [5:0] cmd_count,
 output reg [255:0] cmd_params,input wire resp_valid,resp_last,
 input wire [7:0] resp_error,output wire resp_ready,host_resp_valid,
 input wire [7:0] resp_param_count,input wire [255:0] resp_params,
 input wire host_resp_ready,output reg [2:0] bank,output reg fault,
 output wire [1:0] return_seconds,output wire return_pending,
 output wire stale,pose_known,output wire [3:0] pose,
 output reg [31:0] autonomous_writes,output wire [159:0] actual_goals,
 output wire [9:0] actual_seen,output wire updating,
 output reg [7:0] fault_reason,fault_id,fault_register,fault_response_error,fault_attempt,
 output reg [15:0] fault_tracking_error
);
 localparam IDLE=0,ISSUE=1,WAIT_REPLY=2,GUARD=3,BUILD=4,DIVIDE=5;
 reg [2:0] state,from_bank;
 reg [4:0] blend_fraction;reg path_wait;
 reg internal_owner,queued,armed_previous,plan_pending,measured_ready,coefficient_ready;
 reg advance_pending;
 reg advance_ready;reg [11:0] advance_margin[0:9];
 wire freeze_shift=critical || transfer_locked;
 wire escape_pose_safe=pose==0 || pose==1;
 reg settle_pending,target_reached;
 reg [11:0] max_tracking_error;
 reg [7:0] max_tracking_id,last_tracking_id;
 reg [11:0] last_tracking_error;
 reg read_retry;
 reg [31:0] progress_age;
 // A loaded servo may settle just outside the normal arrival band. Accept
 // only a final carry/clearance destination, after three complete clean
 // cohorts spanning >=200ms, with every joint within 3 counts of its anchor.
 // Progress timeout, intermediate waypoints and protected contact are intact.
 reg [11:0] near_anchor[0:9];
 reg [1:0] near_count;
 reg [31:0] near_age;
 reg near_all_still;
 task fail;
  input [7:0] reason,id,address,response_error;
  input [15:0] tracking_error;
  begin
   if(!fault) begin
    fault<=1;fault_reason<=reason;fault_id<=id;fault_register<=address;
    fault_response_error<=response_error;fault_tracking_error<=tracking_error;
    fault_attempt<={7'd0,read_retry}+1'b1;
   end
  end
 endtask
 reg [7:0] qi,qid,qe;reg [5:0] qc;reg [255:0] qp;
 reg [11:0] nominal[0:9],planned[0:9],distance_counts[0:9];
 reg [15:0] actual[0:9],actual_speed[0:9];reg [7:0] actual_accel[0:9];
 reg [11:0] measured[0:9];
 reg [21:0] div_numerator,div_quotient;
 reg [12:0] div_remainder;
 reg [4:0] div_count;
 reg div_acceleration;
 reg [15:0] calculated_speed;
 reg [7:0] calculated_accel;
 reg [9:0] seen,dirty,batch;
 reg [3:0] auto_joint,build_joint,issued_joint;
 reg [1:0] config_stage;
 task next_profile_joint;
  begin
   auto_joint<=auto_joint==9?0:auto_joint+1'b1;coefficient_ready<=0;
   if(auto_joint==9) config_stage<=config_stage==2?0:config_stage+1'b1;
  end
 endtask
 reg [31:0] guard,response_age;
 reg [31:0] blend_age;
 reg issued_goal,issued_passthrough;reg [11:0] issued_nominal,max_distance;
 // Neutral must preserve the proven host goal/speed/acceleration packets.
 // A return from a shifted bank remains owned until its final settle, when
 // from_bank becomes neutral too. UNKNOWN alone cannot bypass that return.
 wire neutral_passthrough=bank==3 && from_bank==3 && blend_fraction==16;
 wire blocked=pause_active || (armed && !critical && (identity==1 || identity==3)) || fault;
 assign actual_goals={actual[9],actual[8],actual[7],actual[6],actual[5],actual[4],actual[3],actual[2],actual[1],actual[0]};
 assign actual_seen=seen;
 assign updating=plan_pending || batch!=0 || dirty!=0 || state==BUILD ||
    (!freeze_shift && blend_fraction<16) || (internal_owner && state!=IDLE);
 // Normal packet replies retain ownership. Block new ordinary goal bursts
 // while a common body profile is being applied; local telemetry stays live.
 assign host_ready=!queued && !blocked && state!=BUILD && state!=DIVIDE;
 assign cmd_valid=state==ISSUE && !blocked && (!internal_owner || armed);
 assign resp_ready=internal_owner?1'b1:host_resp_ready;
 assign host_resp_valid=state==WAIT_REPLY && !internal_owner && resp_valid;
 wire [119:0] signature={nominal[9],nominal[8],nominal[7],nominal[6],nominal[5],nominal[4],nominal[3],nominal[2],nominal[1],nominal[0]};
 wire raw_pose_known;assign pose_known=raw_pose_known && (&seen);
 wire [3:0] qjoint=qid>=65 && qid<=69?qid-65:qid>=1 && qid<=5?qid+4:15;
 wire qgoal=qi==3 && qc==3 && qp[7:0]==42;
 wire [3:0] lookup_joint=state==BUILD?build_joint:(queued?qjoint:auto_joint);
 wire [11:0] lookup_nominal=state==BUILD?nominal[build_joint]:(queued?qp[19:8]:nominal[auto_joint]);
 wire goal_known;wire [11:0] shifted,from_goal;
 wire signed [12:0] goal_delta=$signed({1'b0,shifted})-$signed({1'b0,from_goal});
 wire signed [18:0] weighted_delta=goal_delta*$signed({1'b0,blend_fraction});
 wire signed [18:0] interpolated=$signed({1'b0,from_goal})+(weighted_delta >>> 4);
 wire signed [8:0] path_correction;
 autonomous_avoid_path path(.clk(clk),.joint(build_joint),.pose(pose),
  .origin(from_bank),.destination(bank),.fraction(blend_fraction),.correction(path_correction));
 wire signed [18:0] corrected=interpolated+path_correction;
 wire [11:0] applied_goal=corrected[11:0];
 wire [11:0] position_distance=applied_goal>=measured[build_joint]?applied_goal-measured[build_joint]:measured[build_joint]-applied_goal;
 wire [11:0] feedback_error=resp_params[11:0]>=actual[issued_joint][11:0]?
    resp_params[11:0]-actual[issued_joint][11:0]:actual[issued_joint][11:0]-resp_params[11:0];
 wire [11:0] cohort_error=feedback_error>max_tracking_error?feedback_error:max_tracking_error;
 wire [11:0] anchor_error=resp_params[11:0]>=near_anchor[issued_joint]?
    resp_params[11:0]-near_anchor[issued_joint]:near_anchor[issued_joint]-resp_params[11:0];
 wire near_settled=escape_pose_safe && blend_fraction==16 && !freeze_shift &&
    cohort_error<=NEAR_SETTLE_TOL_COUNTS && near_count>=2 &&
    near_age>=NEAR_SETTLE_MIN_CYCLES && near_all_still && anchor_error<=NEAR_SETTLE_STILL_COUNTS;
 wire final_arrived=cohort_error<=TRACKING_TOL_COUNTS || near_settled;
 wire [11:0] building_distance=applied_goal==actual[build_joint]?12'd0:position_distance==0?12'd1:position_distance;
 wire [15:0] motion_speed=calculated_speed<40?40:calculated_speed>BODY_MAX_CPS?BODY_MAX_CPS:calculated_speed;
 // Scale acceleration together with speed so short wrist travel does not
 // finish ahead of the elbows. Keep a braking floor on short-axis reversals;
 // the longest-moving joint retains BODY_ACCEL (40 for this image).
 wire [7:0] motion_accel=calculated_accel<8?8:calculated_accel;
 // One bounded 22-cycle divider replaces two large combinational dividers.
 wire [12:0] div_trial={div_remainder[11:0],div_numerator[21]};
 wire div_subtract=div_trial>={1'b0,max_distance};
 wire [21:0] div_result={div_quotient[20:0],div_subtract};
 wire [3:0] projection_pose,result_pose;wire [2:0] projection_bank,target_bank;
 wire signed [12:0] ax,ay,bx,by;wire result_valid;
 wire [6:0] effective_banks=QUALIFIED_BANKS & PROFILE_GEOMETRY_MASK;
 autonomous_avoid_profile profile(.from_bank(from_bank),.from_goal(from_goal),
  .joint(lookup_joint),.nominal_goal(lookup_nominal),.bank(bank),.signature(signature),
  .projection_pose(projection_pose),.projection_bank(projection_bank),.goal_known(goal_known),
  .shifted_goal(shifted),.pose_known(raw_pose_known),.pose(pose),.ax(ax),.ay(ay),.bx(bx),.by(by));
 autonomous_avoid_selector #(.TICK_CYCLES(TICK_CYCLES),.STALE_CYCLES(STALE_CYCLES),
  .RETURN_COOLDOWN_CYCLES(RETURN_COOLDOWN_CYCLES)) selector(
  .clk(clk),.rst(rst),.enabled(armed),.critical(critical),.pause_active(blocked),
  .calibration_valid(calibration_valid),.pose_known(pose_known),.pose(pose),.current_bank(bank),
  .qualified_banks(effective_banks),.fresh(fresh),.identity(identity),.x0(x0),.x1(x1),.y0(y0),.y1(y1),
  .projection_pose(projection_pose),.projection_bank(projection_bank),.ax(ax),.ay(ay),.bx(bx),.by(by),
  .return_seconds(return_seconds),.return_pending(return_pending),
  .result_valid(result_valid),.target_bank(target_bank),.result_pose(result_pose),.stale(stale));
 integer j;
 always @(posedge clk or posedge rst) begin
  if(rst) begin
   state<=IDLE;path_wait<=0;transfer_locked<=0;pending_valid<=0;pending_bank<=3;advance_ready<=0;internal_owner<=0;queued<=0;armed_previous<=0;plan_pending<=0;measured_ready<=0;coefficient_ready<=0;advance_pending<=0;settle_pending<=0;target_reached<=1;max_tracking_error<=0;
   div_numerator<=0;div_quotient<=0;div_remainder<=0;div_count<=0;div_acceleration<=0;calculated_speed<=1000;calculated_accel<=40;
   qi<=0;qid<=0;qe<=0;qc<=0;qp<=0;seen<=0;dirty<=0;batch<=0;
   auto_joint<=0;build_joint<=0;config_stage<=0;guard<=0;response_age<=0;blend_age<=0;
   bank<=3;from_bank<=3;blend_fraction<=16;fault<=0;max_distance<=0;
   cmd_inst<=0;cmd_id<=0;cmd_expected<=0;cmd_count<=0;cmd_params<=0;
   issued_joint<=0;issued_goal<=0;issued_passthrough<=0;issued_nominal<=0;autonomous_writes<=0;
   fault_reason<=0;fault_id<=0;fault_register<=0;fault_response_error<=0;fault_attempt<=0;fault_tracking_error<=0;
   read_retry<=0;progress_age<=0;max_tracking_id<=0;last_tracking_id<=0;last_tracking_error<=0;
   near_count<=0;near_age<=0;near_all_still<=1;
   for(j=0;j<10;j=j+1) begin nominal[j]<=0;actual[j]<=0;planned[j]<=0;measured[j]<=0;
    distance_counts[j]<=0;actual_speed[j]<=1000;actual_accel[j]<=40;near_anchor[j]<=0;end
  end else begin
   if(blend_age<INTERPOLATION_INTERVAL_CYCLES) blend_age<=blend_age+1'b1;
   armed_previous<=armed;
   if(near_count!=0 && near_age<NEAR_SETTLE_MIN_CYCLES) near_age<=near_age+1'b1;
   if(!armed || !transfer_busy) transfer_locked<=0;
   else if(!blocked && !stale && pose_known && target_reached && blend_fraction==16 &&
           state==IDLE && !queued && dirty==0 && batch==0 && !plan_pending)
       transfer_locked<=1;
   // Selector keeps observing during transfer. Latest request wins; no host bank.
   if(!armed) begin pending_valid<=0;pending_bank<=3;end
   else if(result_valid) begin pending_valid<=1;pending_bank<=target_bank;end
   if(!armed || blocked || freeze_shift || (blend_fraction==16 && target_reached)) progress_age<=0;
   else if(progress_age<PROGRESS_TIMEOUT_CYCLES) progress_age<=progress_age+1'b1;
   else fail(8'd6,last_tracking_id,8'd56,8'd0,{4'd0,last_tracking_error});
   if(host_valid && host_ready) begin queued<=1;qi<=host_inst;qid<=host_id;qe<=host_expected;qc<=host_count;qp<=host_params;end
   if(blocked) begin
    queued<=0;
    if(state==ISSUE || state==IDLE || state==BUILD || state==DIVIDE) state<=IDLE;
   end else case(state)
    IDLE: begin
     if(queued && (dirty==0 || !armed || !qgoal || qjoint==15)) begin
      if(armed && qgoal && qjoint!=15 && (!goal_known || qp[23:20]!=0 || !(&seen))) begin fail(8'd1,qid,qp[7:0],8'd0,16'd0);queued<=0;end
      else if(armed && qi==3 && (qid==254 || (qc>=3 && qp[7:0]<=42 && qp[7:0]+qc-2>=42 && !qgoal))) begin fail(8'd1,qid,qp[7:0],8'd0,16'd0);queued<=0;end
      else begin
       cmd_inst<=qi;cmd_id<=qid;cmd_expected<=qe;cmd_count<=qc;cmd_params<=qp;
       if(armed && !neutral_passthrough && qgoal && qjoint!=15) cmd_params[23:8]<=actual[qjoint];
       // Host's nominal speed ratios cannot describe shifted distances.
       // Keep the active FPGA profile until its next synchronized update.
       if(armed && !neutral_passthrough && qi==3 && qjoint!=15 && qp[7:0]==46 && qc==3) cmd_params[23:8]<=actual_speed[qjoint];
       if(armed && !neutral_passthrough && qi==3 && qjoint!=15 && qp[7:0]==41 && qc==2) cmd_params[15:8]<=actual_accel[qjoint];
       issued_goal<=qgoal && qjoint!=15;issued_joint<=qjoint;issued_nominal<=qp[19:8];
       issued_passthrough<=neutral_passthrough;
       internal_owner<=0;queued<=0;state<=ISSUE;
      end
     end else if(armed && calibration_valid && !stale && pose_known && batch==0) begin
      if(plan_pending) begin
       if(measured_ready) begin build_joint<=0;max_distance<=0;path_wait<=1;state<=BUILD;end
       else begin
        cmd_inst<=2;cmd_id<=auto_joint<5?65+auto_joint:auto_joint-4;
        cmd_expected<=1;cmd_count<=2;cmd_params<=0;cmd_params[7:0]<=56;cmd_params[15:8]<=2;
        issued_joint<=auto_joint;issued_goal<=0;internal_owner<=1;state<=ISSUE;
       end
      end
      else if(dirty!=0) begin
       if(dirty[auto_joint]) begin
        if(distance_counts[auto_joint]==0) begin dirty[auto_joint]<=0;next_profile_joint;end
        else if(!coefficient_ready) begin
         div_numerator<=BODY_MAX_CPS*distance_counts[auto_joint]+max_distance-1;
         div_quotient<=0;div_remainder<=0;div_count<=21;div_acceleration<=0;state<=DIVIDE;
        end else if(config_stage==0 && actual_accel[auto_joint]==motion_accel) next_profile_joint;
        else if(config_stage==1 && actual_speed[auto_joint]==motion_speed) next_profile_joint;
        else begin
         cmd_inst<=3;cmd_id<=auto_joint<5?65+auto_joint:auto_joint-4;cmd_expected<=1;cmd_params<=0;
         cmd_count<=config_stage==0?2:3;
         cmd_params[7:0]<=config_stage==0?41:config_stage==1?46:42;
         cmd_params[23:8]<=config_stage==0?{8'd0,motion_accel}:config_stage==1?motion_speed:{4'd0,planned[auto_joint]};
         issued_joint<=auto_joint;issued_goal<=0;internal_owner<=1;state<=ISSUE;
        end
       end else next_profile_joint;
      end else if(!freeze_shift && blend_fraction<16 && blend_age>=INTERPOLATION_INTERVAL_CYCLES) begin
       // Read the entire cohort before advancing the deviation. Nominal
       // passing goals remain live; there is no host avoidance checkpoint.
       advance_pending<=1;advance_ready<=1;max_tracking_error<=0;plan_pending<=1;auto_joint<=0;
      end else if(!freeze_shift && blend_fraction==16 && !target_reached && blend_age>=INTERPOLATION_INTERVAL_CYCLES) begin
       settle_pending<=1;max_tracking_error<=0;plan_pending<=1;auto_joint<=0;near_all_still<=1;
      end else if(!freeze_shift && !transfer_busy && escape_pose_safe && target_reached && pending_valid && pending_bank!=bank &&
                  effective_banks[pending_bank]) begin
       from_bank<=bank;blend_fraction<=BLEND_STEP;blend_age<=0;
       // Bank numbers are direction labels, not a physical path. A left/right
       // reversal must not detour through down, nominal and up. All ten joints
       // use the same sixteen fractions directly toward the selected profile.
       bank<=pending_bank;
       near_count<=0;near_age<=0;
       plan_pending<=1;
      end
     end
    end
    BUILD: begin
     near_count<=0;near_age<=0;
     if(path_wait) path_wait<=0;
     else if(!armed || stale || !pose_known || !calibration_valid) state<=IDLE;
     else if(!goal_known) begin fail(8'd1,build_joint<5?65+build_joint:build_joint-4,8'd42,8'd0,16'd0);state<=IDLE;end
     else begin
      planned[build_joint]<=applied_goal;distance_counts[build_joint]<=building_distance;
      advance_margin[build_joint]<=((building_distance*3)>>2)<64?64:((building_distance*3)>>2);
      if(building_distance>max_distance) max_distance<=building_distance;
      if(build_joint==9) begin plan_pending<=0;measured_ready<=0;dirty<=10'h3ff;auto_joint<=0;config_stage<=0;coefficient_ready<=0;state<=IDLE;progress_age<=0;end
      else begin build_joint<=build_joint+1'b1;path_wait<=1;end
     end
    end
    DIVIDE: begin
     div_numerator<={div_numerator[20:0],1'b0};div_quotient<=div_result;
     div_remainder<=div_subtract?div_trial-{1'b0,max_distance}:div_trial;
     if(div_count==0) begin
      if(!div_acceleration) begin
       calculated_speed<=div_result[15:0];div_acceleration<=1;
       div_numerator<=BODY_ACCEL*distance_counts[auto_joint]+max_distance-1;
       div_quotient<=0;div_remainder<=0;div_count<=21;
      end else begin calculated_accel<=div_result[7:0];coefficient_ready<=1;state<=IDLE;end
     end else div_count<=div_count-1'b1;
    end
    ISSUE: if(internal_owner && (!armed || stale || !calibration_valid)) state<=IDLE;
    else if(cmd_valid && cmd_ready) begin
     if(issued_goal) begin
      near_count<=0;near_age<=0;
      nominal[issued_joint]<=issued_nominal;seen[issued_joint]<=1;
      if(armed) begin
       if(!issued_passthrough) begin advance_pending<=0;settle_pending<=0;max_tracking_error<=0;target_reached<=0;end
       if((batch | (10'b1 << issued_joint))==10'h3ff) begin
        batch<=0;
        if(!issued_passthrough) begin plan_pending<=1;measured_ready<=0;auto_joint<=0;progress_age<=0;end
       end
       else batch[issued_joint]<=1;
      end
      if(!armed || issued_passthrough) actual[issued_joint]<=cmd_params[23:8];
     end
     if(internal_owner && cmd_params[7:0]==42) begin actual[issued_joint]<=cmd_params[23:8];autonomous_writes<=autonomous_writes+1'b1;target_reached<=0;near_count<=0;near_age<=0;end
     state<=WAIT_REPLY;response_age<=0;
    end
    WAIT_REPLY: if(resp_valid && resp_ready && resp_last) begin
     // Only an acknowledged write may suppress later configuration writes.
     if(resp_error==0 && issued_joint!=15 && cmd_inst==3) begin
      if(cmd_params[7:0]==46) actual_speed[issued_joint]<=cmd_params[23:8];
      if(cmd_params[7:0]==41) actual_accel[issued_joint]<=cmd_params[15:8];
     end
     if(internal_owner) begin
      if(resp_error==0) read_retry<=0;
      if(cmd_inst==2 && (resp_error!=0 || resp_param_count!=2 || resp_params[15:0]>4095)) begin
       near_count<=0;near_age<=0;
       // The master already makes three bounded attempts. Retry this read
       // once, only after an explicit completed reply; never invent a position.
       if(!read_retry) read_retry<=1;
       else fail(8'd3,cmd_id,cmd_params[7:0],resp_error,{4'd0,last_tracking_error});
      end else if(resp_error==8'hff && !read_retry) read_retry<=1;
      else if(resp_error!=0) fail(8'd2,cmd_id,cmd_params[7:0],resp_error,{4'd0,last_tracking_error});
      else if(cmd_inst==2) begin
       begin
        read_retry<=0;
        measured[issued_joint]<=resp_params[11:0];
        if(settle_pending) begin
         if(near_count==0) near_anchor[issued_joint]<=resp_params[11:0];
         else if(anchor_error>NEAR_SETTLE_STILL_COUNTS) near_all_still<=0;
        end
        if(feedback_error>max_tracking_error) begin max_tracking_error<=feedback_error;max_tracking_id<=cmd_id;end
        if(advance_pending && feedback_error>advance_margin[issued_joint]) advance_ready<=0;
        if(issued_joint==9) begin
         auto_joint<=0;
         // Reset no-progress age on actual measured convergence, not only
         // on reaching a waypoint. A genuinely stuck joint still faults.
         if((feedback_error>max_tracking_error?feedback_error:max_tracking_error)+4 < last_tracking_error)
          progress_age<=0;
         last_tracking_error<=feedback_error>max_tracking_error?feedback_error:max_tracking_error;
         last_tracking_id<=feedback_error>max_tracking_error?cmd_id:max_tracking_id;
         if(settle_pending) begin
          settle_pending<=0;plan_pending<=0;measured_ready<=0;blend_age<=0;
          target_reached<=final_arrived;
          if(bank==3 && final_arrived) from_bank<=3;
          if(final_arrived) begin progress_age<=0;near_count<=0;near_age<=0;end
          else if(escape_pose_safe && blend_fraction==16 && !freeze_shift &&
                  cohort_error<=NEAR_SETTLE_TOL_COUNTS &&
                  (near_count==0 || (near_all_still && anchor_error<=NEAR_SETTLE_STILL_COUNTS))) begin
           if(near_count<3) near_count<=near_count+1'b1;
          end else begin near_count<=0;near_age<=0;end
         end else if(advance_pending) begin
          advance_pending<=0;blend_age<=0;
          if(advance_ready && feedback_error<=advance_margin[issued_joint]) begin
           blend_fraction<=blend_fraction+BLEND_STEP>=16?16:blend_fraction+BLEND_STEP;measured_ready<=1;
           progress_age<=0;
          end else begin plan_pending<=0;measured_ready<=0;end
         end else measured_ready<=1;
        end
        else auto_joint<=issued_joint+1'b1;
       end
      end
      else begin
       if(config_stage==2) dirty[issued_joint]<=0;
       next_profile_joint;
      end
     end
     state<=GUARD;guard<=0;
    end
    // Replay the exact failed command. Returning through IDLE can skip a
    // configuration retry or attach its attempt counter to another joint.
    GUARD: if(guard>=GUARD_CYCLES-1) state<=internal_owner && read_retry?ISSUE:IDLE;else guard<=guard+1;
    default: begin fail(8'd5,cmd_id,cmd_params[7:0],8'd0,{4'd0,last_tracking_error});state<=IDLE;end
   endcase
   if(blocked && state==WAIT_REPLY && resp_valid && resp_ready && resp_last) begin state<=GUARD;guard<=0;end
   if(blocked && state==GUARD) begin if(guard>=GUARD_CYCLES-1) state<=IDLE;else guard<=guard+1;end
   if(state==WAIT_REPLY) begin if(response_age<RESPONSE_TIMEOUT_CYCLES) response_age<=response_age+1'b1;else if(armed || internal_owner) fail(8'd4,cmd_id,cmd_params[7:0],8'hff,{4'd0,last_tracking_error});end
   // A blocked/disarmed transaction must not replay after ownership changes.
   if(blocked || takeover || !armed) read_retry<=0;
   if(blocked || takeover || !armed || freeze_shift || stale) begin near_count<=0;near_age<=0;end
   if(takeover && (state==ISSUE || state==WAIT_REPLY)) begin state<=GUARD;guard<=0;response_age<=0;end
   // Explicit startup disable freezes hardware where it is. No automatic
   // neutral jump: operator hold/torque release can then use measured positions.
   if(armed_previous && !armed) begin
    read_retry<=0;progress_age<=0;
    batch<=0;dirty<=0;plan_pending<=0;measured_ready<=0;coefficient_ready<=0;advance_pending<=0;settle_pending<=0;target_reached<=1;max_tracking_error<=0;bank<=3;from_bank<=3;blend_fraction<=16;
    if(state==BUILD || state==DIVIDE || (state==ISSUE && internal_owner)) state<=IDLE;
   end
  end
 end
endmodule
