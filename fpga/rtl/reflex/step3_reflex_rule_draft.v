// STEP 3 LAPTOP-ONLY RTL -- Questa-simulated and Radiant-built, 2026-09-14.
//
// Integer transcription target for pipeline/reflex_perturbation.py.  This file
// is deliberately outside every working Radiant project.  Do not add it to a
// build until the pin plan and host-prototype constants have passed on the rig.
//
// Intended placement:
//   accepted master Goal_Position -> add offset_counts to wrist-flex ID 4
//   -> existing arm_fanout -> both buses
//
// D3's stop_active must also drive the existing reflex_ctrl hold.  The FPGA can
// hold immediately, but it does not own the host's trajectory phase.  A future
// status reply must therefore make the host freeze its phase while stop_active
// is asserted and restart it using phase_rate_q8.
module step3_reflex_rule_draft (
    input  wire               clk,
    input  wire               rst,
    input  wire               control_tick,
    input  wire               enable,
    input  wire [1:0]         mode,              // 0 track, 1 shift, 2 stop
    input  wire               critical,
    input  wire               critical_rearm,
    input  wire               fresh_pause,
    input  wire               pause_cancel,
    input  wire               pause_enter_critical,
    input  wire               detection_fresh,
    input  wire               detection_present,
    input  wire [7:0]         marker_y,
    output reg  signed [10:0] offset_counts,
    output reg  [8:0]         phase_rate_q8,     // 0..256
    output reg                stop_active,
    output reg                stop_pending,
    output reg                detection_stale
);
    localparam signed [10:0] MAX_OFFSET       = 11'sd96;
    localparam signed [10:0] SHIFT_OFFSET     = -11'sd72;
    localparam signed [10:0] OFFSET_STEP      = 11'sd2;
    localparam signed [10:0] IMAGE_CENTER_Y   = 11'sd120;
    localparam signed [10:0] TRACK_DEADBAND   = 11'sd4;
    localparam [3:0]         STALE_AFTER      = 4'd3;
    localparam [5:0]         CLEAR_CONFIRM    = 6'd45;
    localparam [8:0]         PHASE_FULL_Q8    = 9'd256;
    localparam [8:0]         RESTART_STEP_Q8  = 9'd32;
    localparam [4:0]         CRITICAL_LIMIT   = 5'd30;

    reg        present_latched;
    reg [7:0]  marker_y_latched;
    reg [3:0]  sample_age;
    reg [5:0]  clear_cycles;
    reg [4:0]  critical_age;
    reg        critical_limit_reached;

    wire       effective_present = detection_fresh ? detection_present
                                                     : present_latched;
    wire [7:0] effective_marker_y = detection_fresh ? marker_y
                                                     : marker_y_latched;
    // The fourth missed 15 Hz update is stale: strictly more than three cycles.
    // stale_for_tick uses the pre-increment age so the state transition and
    // offset decision happen on that fourth tick, matching the Python model.
    wire stale_for_tick = !detection_fresh && (sample_age >= STALE_AFTER);
    // The 30th control tick is already outside the exclusion. This makes a
    // pending/present/stale sample assert stop on that same tick.
    wire critical_effective = critical && !critical_limit_reached
                            && !(control_tick && critical_age == CRITICAL_LIMIT-1'b1);

    reg signed [10:0] desired_offset;
    reg signed [10:0] pixel_error;
    reg signed [10:0] track_magnitude;
    always @* begin
        desired_offset = 11'sd0;
        pixel_error = $signed({1'b0, effective_marker_y}) - IMAGE_CENTER_Y;
        track_magnitude = 11'sd0;
        if (pixel_error > TRACK_DEADBAND)
            track_magnitude = (pixel_error * 3 + 2) / 4;
        else if (pixel_error < -TRACK_DEADBAND)
            track_magnitude = -(((-pixel_error) * 3 + 2) / 4);

        if (enable && mode == 2'd0 && !stale_for_tick && effective_present) begin
            if (track_magnitude > MAX_OFFSET)
                desired_offset = MAX_OFFSET;
            else if (track_magnitude < -MAX_OFFSET)
                desired_offset = -MAX_OFFSET;
            else
                desired_offset = track_magnitude;
        end else if (enable && mode == 2'd1 &&
                     (stale_for_tick || effective_present)) begin
            desired_offset = SHIFT_OFFSET;
        end
    end

    always @(posedge clk) begin
        if (rst) begin
            present_latched <= 1'b0;
            marker_y_latched <= 8'd120;
            sample_age <= 4'd0;
            clear_cycles <= 6'd0;
            offset_counts <= 11'sd0;
            phase_rate_q8 <= PHASE_FULL_Q8;
            stop_active <= 1'b0;
            stop_pending <= 1'b0;
            detection_stale <= 1'b0;
            critical_age <= 5'd0;
            critical_limit_reached <= 1'b0;
        end else begin
            if (critical_rearm) begin
                // A real low F8 write rearms the hard limit. Repeated high writes
                // never reach this branch and cannot extend the exclusion.
                critical_age <= 5'd0;
                critical_limit_reached <= 1'b0;
            end else if (control_tick) begin
                detection_stale <= stale_for_tick;
                if (detection_fresh) begin
                    present_latched <= detection_present;
                    marker_y_latched <= marker_y;
                    sample_age <= 4'd0;
                end else if (sample_age != 4'hf) begin
                    sample_age <= sample_age + 1'b1;
                end

                if (!critical) begin
                    critical_age <= 5'd0;
                    critical_limit_reached <= 1'b0;
                end else if (!critical_limit_reached) begin
                    if (critical_age == CRITICAL_LIMIT-1'b1)
                        critical_limit_reached <= 1'b1;
                    else
                        critical_age <= critical_age + 1'b1;
                end

                // One bounded count-domain slew for D1 and D2.  D3 stays neutral.
                if (offset_counts < desired_offset)
                    offset_counts <= ((offset_counts + OFFSET_STEP) > desired_offset)
                                   ? desired_offset : offset_counts + OFFSET_STEP;
                else if (offset_counts > desired_offset)
                    offset_counts <= ((offset_counts - OFFSET_STEP) < desired_offset)
                                   ? desired_offset : offset_counts - OFFSET_STEP;
            end

            // A protected PAUSE stays pending. Release still uses the
            // original tick count, and the existing arbiter owns the bus.
            if (fresh_pause && enable && mode == 2'd2) begin
                if (!pause_cancel) begin
                    if (!stop_active && (critical_effective || pause_enter_critical))
                        stop_pending <= 1'b1;
                    else begin
                        stop_active <= 1'b1;
                        stop_pending <= 1'b0;
                        clear_cycles <= 6'd0;
                        phase_rate_q8 <= 9'd0;
                    end
                end
            end else if (control_tick && !critical_rearm) begin
                if (!enable || mode != 2'd2) begin
                    stop_active <= 1'b0;
                    stop_pending <= 1'b0;
                    clear_cycles <= 6'd0;
                    phase_rate_q8 <= PHASE_FULL_Q8;
                end else if (stop_active && (stale_for_tick || effective_present)) begin
                    // Critical never masks a hazard after the stop already owns
                    // the buses.
                    stop_active <= 1'b1;
                    clear_cycles <= 6'd0;
                    phase_rate_q8 <= 9'd0;
                end else if (critical_effective) begin
                    if (stale_for_tick || effective_present)
                        stop_pending <= 1'b1;
                    if (stop_active) begin
                        if (clear_cycles == CLEAR_CONFIRM - 1'b1) begin
                            stop_active <= 1'b0;
                            clear_cycles <= clear_cycles;
                            phase_rate_q8 <= RESTART_STEP_Q8;
                        end else begin
                            clear_cycles <= clear_cycles + 1'b1;
                            phase_rate_q8 <= 9'd0;
                        end
                    end else begin
                        phase_rate_q8 <= PHASE_FULL_Q8;
                    end
                end else if (stale_for_tick || effective_present || stop_pending) begin
                    // Same control tick as the newly consumed detection.
                    stop_active <= 1'b1;
                    stop_pending <= 1'b0;
                    clear_cycles <= 6'd0;
                    phase_rate_q8 <= 9'd0;
                end else if (stop_active) begin
                    if (clear_cycles == CLEAR_CONFIRM - 1'b1) begin
                        stop_active <= 1'b0;
                        clear_cycles <= clear_cycles;
                        phase_rate_q8 <= RESTART_STEP_Q8;
                    end else begin
                        clear_cycles <= clear_cycles + 1'b1;
                        phase_rate_q8 <= 9'd0;
                    end
                end else if (phase_rate_q8 < PHASE_FULL_Q8) begin
                    phase_rate_q8 <= ((phase_rate_q8 + RESTART_STEP_Q8) > PHASE_FULL_Q8)
                                   ? PHASE_FULL_Q8
                                   : phase_rate_q8 + RESTART_STEP_Q8;
                end
            end
        end
    end
endmodule

// Hold arbitration between the legacy binary-presence demo and the Step 3
// rule. When Step 3 is enabled, D1/D2 must leave host goal traffic flowing;
// only D3's stateful stop request may seize the buses. The watchdog remains
// unconditional. Disabling Step 3 restores the legacy detect-to-hold demo.
module step3_reflex_hold_gate (
    input  wire legacy_detect,
    input  wire watchdog_expired,
    input  wire step3_enable,
    input  wire step3_stop_active,
    output wire hold_request
);
    assign hold_request = watchdog_expired | step3_stop_active
                        | (legacy_detect & ~step3_enable);
endmodule

// Command-domain insertion immediately before arm_fanout.  Only the master
// wrist-flex Goal_Position write (ID 0x44, address 42) may be changed.  The
// master limit clamp happens here, so arm_fanout sees and maps the already-safe
// value.  All other IDs, instructions, addresses and payloads are bit-exact.
module step3_reflex_goal_patch_draft #(
    parameter integer MAX_PARAMS = 32,
    parameter [7:0] MASTER_WRIST_ID = 8'h44,
    parameter [7:0] ADDR_GOAL_POS = 8'd42,
    parameter [15:0] MASTER_WRIST_LO = 16'd900,
    parameter [15:0] MASTER_WRIST_HI = 16'd3200
) (
    input  wire                       enable,
    input  wire                       cmd_valid,
    input  wire [7:0]                 cmd_inst,
    input  wire [7:0]                 cmd_id,
    input  wire [5:0]                 cmd_param_count,
    input  wire [8*MAX_PARAMS-1:0]    cmd_params_flat,
    input  wire signed [10:0]         offset_counts,
    output wire [8*MAX_PARAMS-1:0]    patched_params_flat,
    output wire [15:0]                patched_goal,
    output wire                       patch_applied,
    output wire                       master_clamped
);
    localparam [7:0] SCS_INST_WRITE = 8'h03;
    wire [15:0] goal_in = {cmd_params_flat[23:16], cmd_params_flat[15:8]};
    wire qualifies = enable && cmd_valid && (cmd_inst == SCS_INST_WRITE)
                   && (cmd_id == MASTER_WRIST_ID)
                   && (cmd_param_count == 6'd3)
                   && (cmd_params_flat[7:0] == ADDR_GOAL_POS);
    wire signed [16:0] biased = $signed({1'b0, goal_in}) + offset_counts;
    wire signed [16:0] low = $signed({1'b0, MASTER_WRIST_LO});
    wire signed [16:0] high = $signed({1'b0, MASTER_WRIST_HI});
    wire signed [16:0] clamped = (biased < low) ? low
                               : ((biased > high) ? high : biased);

    assign patched_goal = qualifies ? clamped[15:0] : goal_in;
    assign patch_applied = qualifies;
    assign master_clamped = qualifies && (biased != clamped);
    assign patched_params_flat = qualifies
        ? {{(8*MAX_PARAMS-24){1'b0}}, patched_goal[15:8],
           patched_goal[7:0], ADDR_GOAL_POS}
        : cmd_params_flat;
endmodule
