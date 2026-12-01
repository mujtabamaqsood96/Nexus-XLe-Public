// st3215_reflex_top.v - Stage 2r: Stage 2 bridge with the Phase 3a reflex.
//
// This is st3215_top with ONE module inserted between host_iface and
// scs_master_top_split:
//
//   PC -> uart_rx -> host_iface -> [ reflex_ctrl ] -> scs_master_top_split -> servos
//                        ^                                    |
//                        +--------- responses, steered -------+
//
// st3215_top is deliberately left ALONE rather than being edited in place. It
// is the hardware-proven Stage 2 design, and keeping it buildable means any
// reflex problem can be bisected against a known-good top in one rebuild
// instead of by reverting edits.
//
// ENABLE_TAP is 0 here, unlike Stage 2. With the tap on, every servo-bus byte
// costs an 8-byte host frame at 115200 baud, which loads host_iface during
// exactly the window this build exists to measure. Bring-up is over; the tap
// has done its job.
//
// LEDs - ACTIVE-LOW on this board, proven. Signal LOW = LED ON.
//   led0  1 Hz heartbeat, fabric alive
//   led1  host byte received recently
//   led2  SERVO byte received recently - lights only if a servo actually
//         answered on the bus
//   led3  REFLEX STATE:
//           off        transparent, host owns the bus
//           solid on   reflex active, holding cleanly
//           4 Hz blink reflex active but a transaction FAILED - the hold may
//                      not have been written. Never read a blinking led3 as a
//                      successful stop.
//
// Note led3 no longer shows sticky timeouts as it did in st3215_top. Timeout,
// retry and checksum counters are all still readable over the host link with
//   python st3215_host.py --port COM9 stats
// which is a better place for a number than a one-bit indicator.

`timescale 1ns/1ps

module step3_bridge_top #(
    parameter ENABLE_COORDINATED_AVOID = 0,
    parameter AVOID_CALIBRATION_VALID = 0,
    parameter [6:0] AVOID_QUALIFIED_BANKS = 7'b0001000,
    parameter CLK_HZ    = 24_000_000,   // confirmed twice: Stage 0 and Stage 1b
    parameter integer AVOID_TICK_CYCLES = CLK_HZ/100,
    parameter integer AVOID_STALE_CYCLES = CLK_HZ/4,
    parameter HOST_BAUD = 115_200,
    parameter SCS_BAUD  = 1_000_000,
    // Servo reply timeout. Lowered 5000 -> 2000 on 2026-08-27, from MEASUREMENT
    // rather than from judgement - see MD/reply-latency-distribution.md.
    //
    // 8827 READ and 9338 WRITE reply/request pairs off the servo bus itself:
    // the worst reply observed across both was 42.6 us, p99 41.1 us, and all
    // three servos agreed to within 1.3 us at the maximum. 5000 us was 117x the
    // worst case.
    //
    // Why 2000 and not the 400-ish a 10x margin would allow. This constant is
    // shared by EVERY transaction the master issues, not just the reflex's, and
    // that includes the EEPROM writes st3215_host.py performs for
    // Min/Max_Position_Limit, Homing_Offset and Lock. A servo committing to
    // flash may acknowledge far more slowly than a RAM access, and that case was
    // deliberately NOT measured: Lock=1 on all three servos and the stored
    // limits are the clamp-verified ones in servo-limits.md, so timing it would
    // have meant unlock/write/re-lock on the values that guard a 122 degree
    // elbow swing. Bad trade for a number the reflex never depends on.
    //
    // 2000 us is therefore 47x the measured worst RAM reply, with enough head
    // room that an EEPROM acknowledgement very likely fits inside it. What it
    // buys, against the measured fault-injection result: one unreachable joint
    // costs 3 x 2000 = 6 ms instead of the 15.365 ms measured on 2026-08-27.
    //
    // Being too impatient is the dangerous direction: a timeout shorter than a
    // real reply makes the FSM declare a live servo dead and SKIP it, which is
    // a joint that does not get stopped.
    parameter SCS_TIMEOUT_US = 2_000,
    parameter ENABLE_TAP = 0,
    // Servo the reflex holds. 6 = gripper: least inertia of the three fitted,
    // and clamp-verified EEPROM limits.
    parameter [7:0] REFLEX_ID = 8'd6,
    // ---- Multi-joint passthrough (Phase 3c) ----------------------------
    // At NUM_JOINTS = 1 the reflex FSM takes exactly the path that produced the
    // published 0.333 us and 0.375 us figures, so those measurements stand.
    //
    // It is NOT the identical netlist, and the difference was measured rather
    // than assumed. Stage 2rm rebuilt three ways, Radiant 2025.2.1:
    //
    //   pre-multi-joint RTL (commit 58a499f) : 2872 registers, 4485 LUT4s
    //   this RTL, NUM_JOINTS = 1             : 2876 registers, 4516 LUT4s
    //   this RTL, NUM_JOINTS = 3 (stage 3c)  : 3003 registers, 4685 LUT4s
    //
    // So one joint costs +4 registers / +31 LUT4s over the old single-purpose
    // FSM, and the whole three-joint capability costs +131 / +200 on top of
    // that. All three close timing with 0 endpoints failing. Say "equivalent
    // by inspection", not "identical".
    //
    // Set NUM_JOINTS and REFLEX_IDS together; leaving REFLEX_IDS at its default
    // while raising NUM_JOINTS would address the same servo N times, which the
    // bus would survive but which measures nothing.
    parameter integer NUM_JOINTS = 1,
    parameter integer MAX_JOINTS = NUM_JOINTS,
    parameter [8*MAX_JOINTS-1:0] REFLEX_IDS = {MAX_JOINTS{REFLEX_ID}},
    // OFF for the first hardware run, so the FSM latches in HELD and cannot
    // lunge while the stop latency is being captured.
    parameter ENABLE_RESUME = 0,
    // 1 = a raw detection holds the arms whenever Step 3 is DISABLED (the
    // legacy detect-to-hold demo). 0 = vision can stop the arms ONLY while the
    // host has Step 3 enabled in stop mode. Default 1 keeps the simulated
    // benches unchanged. 2026-09-17: the legacy path energised both arms twice
    // because the operator walked up to them (to support them, or after a run
    // refused before enabling Step 3), so the vision build sets 0.
    parameter LEGACY_DETECT_HOLD = 1,
    // Host-heartbeat watchdog. OFF by default, so every existing build keeps
    // its exact behaviour and nothing new can fire in a bitstream nobody asked
    // for it in. See host_watchdog.v for the arming rule and the timeout.
    parameter ENABLE_HOST_WATCHDOG = 0,
    parameter integer HOST_WATCHDOG_MS = 500,
    // Second servo bus for step 1b. OFF by default, so every existing build is
    // unchanged and bus 1's pins are driven idle. See scs_dual_bus.v --- and
    // note reflex_ctrl still holds bus 0 ONLY, so an arm on bus 1 has no
    // backstop and must not be run powered through such a build.
    parameter ENABLE_BUS1 = 0,
    // Fan-out: turn ONE arm's Goal_Position writes into two arms'. OFF by
    // default and inert until a host enables it over INST 0xF6. See
    // arm_fanout.v -- it is the module the project's headline claim lives in.
    parameter ENABLE_FANOUT = 0,
    parameter STEP3_DEFAULT_ENABLE = 0,
    parameter [1:0] STEP3_DEFAULT_MODE = 2'd2,
    // Synthesized defaults below are unchanged. Integration simulation may
    // scale them through explicit top-level parameter overrides.
    parameter integer STEP3_CONTROL_HZ = 15,
    parameter integer REFLEX_RESUME_HOLD_MS = 500,
    parameter integer REFLEX_RAMP_STEPS = 16,
    parameter integer REFLEX_RAMP_STEP_MS = 20,
    parameter integer REFLEX_RD_TO_WR_GUARD_US = 150
) (
    input  wire clk,
    input  wire host_rx,
    output wire host_tx,
    input  wire scs_ttl_rx,     // bus 0, from Waveshare adapter TX
    output wire scs_ttl_tx,     // bus 0, to   Waveshare adapter RX
    input  wire scs2_ttl_rx,    // bus 1, from the SECOND adapter's TX
    output wire scs2_ttl_tx,    // bus 1, to   the SECOND adapter's RX
    input  wire sw2,            // manual trigger, ACTIVE-LOW
    // Phase 3b vision trigger, active-HIGH level. Promoted from an internal
    // 1'b0 tie to a real port so reflex_vision_top can drive it from
    // detect_hold. Standalone builds must tie it off explicitly - see the
    // constraint files, which pull an unused ball low rather than leaving an
    // input dangling for the tool to place wherever it likes.
    input  wire detect,
    // One-cycle result-update pulse and stable result sampled from the
    // 24 MHz vision post-processing domain. The bridge accumulates updates
    // between its 15 Hz control ticks, so a frozen vision pipeline goes stale.
    input  wire step3_detection_fresh,
    input  wire step3_detection_present,
    input wire [33:0] symbol_box,
    input wire [1:0] symbol_identity,
    input wire [8:0] symbol_x,
    input  wire [7:0] step3_marker_y,
    output wire led0,
    output wire led1,
    output wire led2,
    output wire led3,
    // Diagnostic mirror of the servo transmit line. The latency deliverable is
    // measured between this pin and probe_trigger.
    output wire probe_scs_tx,
    // Diagnostic mirror of the servo RECEIVE line - what the servos send back.
    //
    // Added 2026-08-27 for the reply-latency distribution, which needs the gap
    // from the end of a request to the start of its reply. probe_scs_tx shows
    // only what the FPGA transmits, so half the measurement was missing.
    //
    // It exists as a dedicated PIN rather than as an instruction to clip onto
    // scs_ttl_rx directly, because that is the servo bus itself: an analyser
    // lead placed there instead of - rather than alongside - the adapter wire
    // silently kills every servo reply, and the resulting all-timeouts capture
    // is indistinguishable from a dead bus. That happened on 2026-08-27 and
    // cost a diagnosis. A probe with nothing to unplug cannot repeat it.
    output wire probe_scs_rx,
    // The trigger as the FSM sees it. Lags the physical K2 edge by exactly two
    // clock cycles (83.3 ns at 24 MHz) - add that constant when reporting a
    // true pin-to-wire latency.
    output wire probe_trigger,
    // Diagnostic: high while the reflex waits for the master to go idle.
    // J4 pin 3 (E7). See the probe_seize comment in reflex_ctrl.v.
    output wire probe_seize,
    output wire step3_stop_active_o,
    output wire step3_detection_stale_o,
    output wire [7:0] avoid_overlay_status_o,
    output wire signed [10:0] step3_offset_counts_o
);

    // ---- Power-on reset -------------------------------------------------
    reg [7:0] por_cnt = 8'h00;
    always @(posedge clk) if (!por_cnt[7]) por_cnt <= por_cnt + 8'd1;
    wire rst = ~por_cnt[7];

    // ---- Host UART ------------------------------------------------------
    wire [7:0] host_rx_data;
    wire       host_rx_valid, host_rx_ferr, host_rx_busy;
    wire [7:0] host_tx_data;
    wire       host_tx_start, host_tx_busy;

    uart_rx_simple #(.CLK_HZ(CLK_HZ), .BAUD(HOST_BAUD), .VALID_STRETCH(1)) u_host_rx (
        .clk(clk), .rst(rst), .rx_line(host_rx),
        .rx_data(host_rx_data), .rx_valid(host_rx_valid),
        .rx_ferr(host_rx_ferr), .rx_busy(host_rx_busy)
    );

    uart_tx_simple #(.CLK_HZ(CLK_HZ), .BAUD(HOST_BAUD)) u_host_tx (
        .clk(clk), .rst(rst), .tx_start(host_tx_start), .tx_data(host_tx_data),
        .tx_line(host_tx), .tx_busy(host_tx_busy), .tx_done()
    );

    reg host_rx_valid_d;
    always @(posedge clk or posedge rst)
        if (rst) host_rx_valid_d <= 1'b0; else host_rx_valid_d <= host_rx_valid;
    wire host_rx_stb = host_rx_valid & ~host_rx_valid_d;

    // ---- host_iface <-> reflex_ctrl -------------------------------------
    wire        raw_cmd_valid, raw_cmd_ready;
    wire [7:0]  raw_cmd_inst, raw_cmd_id, raw_cmd_expected_replies;
    wire [5:0]  raw_cmd_param_count;
    wire [8*32-1:0] raw_cmd_params_flat;
    wire        h_cmd_valid, h_cmd_ready;
    wire [7:0]  h_cmd_inst, h_cmd_id, h_cmd_expected_replies;
    wire [5:0]  h_cmd_param_count;
    wire [8*32-1:0] h_cmd_params_flat;
    wire        h_resp_valid, h_resp_ready;

    // ---- reflex_ctrl <-> master -----------------------------------------
    wire        m_cmd_valid, m_cmd_ready;
    wire [7:0]  m_cmd_inst, m_cmd_id, m_cmd_expected_replies;
    wire [5:0]  m_cmd_param_count;
    wire [8*32-1:0] m_cmd_params_flat;
    wire        m_resp_valid, m_resp_ready, m_resp_last;
    wire [7:0]  m_resp_inst, m_resp_error, m_resp_id, m_resp_param_count;
    wire [8*32-1:0] m_resp_params_flat;

    wire        tap_valid;
    wire [7:0]  tap_byte;
    wire        scs_drive;
    wire        scs2_drive;
    wire [31:0] stat_cmds, stat_replies, stat_timeouts, stat_retries, stat_checksum_err;

    wire reflex_active, reflex_error;

    // ---- Host-heartbeat watchdog ----------------------------------------
    // The host stops talking -> hold every joint, through the SAME seize path
    // used by legacy detect and Step 3 D3. The watchdog is unconditional; the
    // hold gate below decides whether raw vision presence is legacy hold or
    // only an input to the enabled D1/D2/D3 rule.
    wire h_keepalive;
    wire h_disarm;
    wire wd_expired, wd_armed;

    generate
        if (ENABLE_HOST_WATCHDOG) begin : g_host_watchdog
            host_watchdog #(
                .CLK_HZ(CLK_HZ), .TIMEOUT_MS(HOST_WATCHDOG_MS)
            ) u_host_wd (
                .clk(clk), .rst(rst),
                .keepalive(h_keepalive), .disarm(h_disarm),
                .expired(wd_expired), .armed(wd_armed)
            );
        end else begin : g_no_host_watchdog
            assign wd_expired = 1'b0;
            assign wd_armed   = 1'b0;
        end
    endgenerate

    // ---- Step 3 configuration and 15 Hz rule ---------------------------
    // F8 has one byte: bit0 enable, bits2:1 mode (0 track, 1 shift, 2 stop),
    // bit3 critical grasp/release exclusion. Reserved bits must be zero.
    // It is consumed here, just as F6/F7 are consumed in host_iface, and does
    // not change the current 29-byte F0 stats response. Invalid payloads fail
    // disabled. F9 is the separately versioned readback for this state.
    reg step3_enable;
    reg [1:0] step3_mode;
    reg step3_critical;
    reg step3_critical_rearm;
    wire signed [10:0] step3_offset_counts;
    wire raw_is_step3_cfg = raw_cmd_valid && (raw_cmd_inst == 8'hF8);
    wire step3_cfg_accept = raw_is_step3_cfg && raw_cmd_ready;
    wire step3_cfg_valid = raw_cmd_param_count == 6'd1
                        && raw_cmd_params_flat[2:1] <= 2'd2
                        && raw_cmd_params_flat[7:4] == 4'd0;
    // A coincident configuration write that leaves D3 must take precedence
    // over a new PAUSE. Entering a critical phase protects that same clock.
    wire pause_cancel = step3_cfg_accept
                     && !(step3_cfg_valid && raw_cmd_params_flat[0]
                          && raw_cmd_params_flat[2:1] == 2'd2);
    wire pause_enter_critical = step3_cfg_accept && step3_cfg_valid
                            && raw_cmd_params_flat[3] && !step3_critical;
    wire fresh_pause = step3_detection_fresh && step3_detection_present
                    && symbol_identity == 2'd1;
    reg avoid_enable,avoid_config_fault,avoid_transfer_busy;
    wire avoid_transfer_locked,avoid_pending_valid;wire [2:0] avoid_pending_bank;
    wire step3_stop_active,step3_stop_pending,step3_detection_stale;
    wire avoid_fault,avoid_stale,avoid_pose_known,avoid_updating;
    wire [2:0] avoid_bank;
    wire [1:0] avoid_return_seconds;wire avoid_return_pending;
    assign avoid_overlay_status_o={avoid_fault,avoid_enable,avoid_return_pending,avoid_return_seconds,avoid_bank};
    wire [3:0] avoid_pose;
    wire [159:0] avoid_actual_goals;
    wire [7:0] avoid_fault_reason,avoid_fault_id,avoid_fault_register,avoid_fault_response_error,avoid_fault_attempt;
    wire [15:0] avoid_fault_tracking_error;
    wire [9:0] avoid_actual_seen;
    wire [31:0] avoid_writes;
    wire engine_ready,engine_host_response,engine_response_ready;
    wire reflex_response_valid,reflex_response_ready;
    wire raw_is_avoid_cfg=raw_cmd_valid && raw_cmd_inst==8'hFA;
    wire pause_armed=step3_enable && step3_mode==2;
    wire config_pause_ok=!ENABLE_COORDINATED_AVOID || pause_armed;
    assign raw_cmd_ready=(raw_is_step3_cfg || raw_is_avoid_cfg) ? 1'b1 : engine_ready;
    always @(posedge clk or posedge rst) begin
        if(rst) begin avoid_enable<=0;avoid_config_fault<=0;avoid_transfer_busy<=0;end
        else if(h_disarm) begin avoid_enable<=0;avoid_config_fault<=0;avoid_transfer_busy<=0;end
        else if(raw_is_avoid_cfg) begin
            // One startup configuration, not a phase/checkpoint message.
            if(raw_cmd_id!=0 || raw_cmd_expected_replies!=0 || raw_cmd_param_count!=2 ||
               raw_cmd_params_flat[7:0]!=4 || raw_cmd_params_flat[15:10]!=0)
                avoid_config_fault<=1;
            else if(raw_cmd_params_flat[8] && (!config_pause_ok || !AVOID_CALIBRATION_VALID))
                avoid_config_fault<=1;
            else begin avoid_enable<=raw_cmd_params_flat[8];avoid_transfer_busy<=raw_cmd_params_flat[8] && raw_cmd_params_flat[9];end
        end
        else if(avoid_enable && !config_pause_ok) avoid_config_fault<=1;
    end
    autonomous_avoid_engine #(
        .TICK_CYCLES(AVOID_TICK_CYCLES),.STALE_CYCLES(AVOID_STALE_CYCLES),
        .RETURN_COOLDOWN_CYCLES(CLK_HZ*3),.PROGRESS_TIMEOUT_CYCLES(CLK_HZ*3),
        .INTERPOLATION_INTERVAL_CYCLES(CLK_HZ/100),
        .GUARD_CYCLES((CLK_HZ/1000000)*REFLEX_RD_TO_WR_GUARD_US),
        .RESPONSE_TIMEOUT_CYCLES(CLK_HZ/20),.QUALIFIED_BANKS(AVOID_QUALIFIED_BANKS)
    ) u_avoid_engine(
        .clk(clk),.rst(rst | h_disarm),.armed(avoid_enable && ENABLE_COORDINATED_AVOID),
        .calibration_valid(AVOID_CALIBRATION_VALID!=0),.critical(step3_critical),
        .transfer_busy(avoid_transfer_busy),.transfer_locked(avoid_transfer_locked),.pending_valid(avoid_pending_valid),.pending_bank(avoid_pending_bank),
        .pause_active(reflex_active || step3_stop_active || avoid_config_fault),.takeover(reflex_active),
        .fresh(step3_detection_fresh),.identity(symbol_identity),
        .x0(symbol_box[8:0]),.x1(symbol_box[17:9]),.y0(symbol_box[25:18]),.y1(symbol_box[33:26]),
        .host_valid(raw_cmd_valid && !raw_is_step3_cfg && !raw_is_avoid_cfg),.host_ready(engine_ready),
        .host_inst(raw_cmd_inst),.host_id(raw_cmd_id),.host_expected(raw_cmd_expected_replies),
        .host_count(raw_cmd_param_count),.host_params(raw_cmd_params_flat),
        .cmd_valid(h_cmd_valid),.cmd_ready(h_cmd_ready),.cmd_inst(h_cmd_inst),.cmd_id(h_cmd_id),
        .cmd_expected(h_cmd_expected_replies),.cmd_count(h_cmd_param_count),.cmd_params(h_cmd_params_flat),
        .resp_valid(reflex_response_valid),.resp_last(m_resp_last),.resp_error(m_resp_error),
        .resp_param_count(m_resp_param_count),.resp_params(m_resp_params_flat),
        .resp_ready(engine_response_ready),.host_resp_valid(engine_host_response),.host_resp_ready(h_resp_ready),
        .return_seconds(avoid_return_seconds),.return_pending(avoid_return_pending),
        .bank(avoid_bank),.fault(avoid_fault),.stale(avoid_stale),.pose_known(avoid_pose_known),.pose(avoid_pose),
        .fault_reason(avoid_fault_reason),.fault_id(avoid_fault_id),.fault_register(avoid_fault_register),
        .fault_response_error(avoid_fault_response_error),.fault_attempt(avoid_fault_attempt),
        .fault_tracking_error(avoid_fault_tracking_error),
        .autonomous_writes(avoid_writes),.actual_goals(avoid_actual_goals),.actual_seen(avoid_actual_seen),.updating(avoid_updating));
    assign h_resp_valid=engine_host_response;
    assign reflex_response_ready=engine_response_ready;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            step3_enable <= STEP3_DEFAULT_ENABLE;
            step3_mode <= STEP3_DEFAULT_MODE;
            step3_critical <= 1'b0;
            step3_critical_rearm <= 1'b0;
        end else if (step3_cfg_accept) begin
            step3_critical_rearm <= 1'b0;
            if (step3_cfg_valid) begin
                step3_enable <= raw_cmd_params_flat[0];
                step3_mode <= raw_cmd_params_flat[2:1];
                step3_critical <= raw_cmd_params_flat[3];
                if (!raw_cmd_params_flat[3])
                    step3_critical_rearm <= 1'b1;
            end else begin
                step3_enable <= 1'b0;
                step3_mode <= 2'd2;
                step3_critical <= 1'b0;
                step3_critical_rearm <= 1'b1;
            end
        end else begin
            step3_critical_rearm <= 1'b0;
        end
    end

    localparam integer STEP3_DIV = CLK_HZ / STEP3_CONTROL_HZ;
    localparam integer STEP3_DIV_W = $clog2(STEP3_DIV);
    reg [STEP3_DIV_W-1:0] step3_div_count;
    wire step3_control_tick = (step3_div_count == STEP3_DIV - 1);
    always @(posedge clk or posedge rst)
        if (rst || step3_control_tick) step3_div_count <= 0;
        else step3_div_count <= step3_div_count + 1'b1;

    reg step3_update_seen;
    reg step3_present_latched;
    reg [7:0] step3_marker_y_latched;
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            step3_update_seen <= 1'b0;
            step3_present_latched <= 1'b0;
            step3_marker_y_latched <= 8'd120;
        end else begin
            if (step3_detection_fresh) begin
                step3_present_latched <= step3_detection_present;
                step3_marker_y_latched <= step3_marker_y;
            end
            if (step3_control_tick)
                step3_update_seen <= 1'b0;
            else if (step3_detection_fresh)
                step3_update_seen <= 1'b1;
        end
    end

    wire step3_fresh_for_tick = step3_update_seen | step3_detection_fresh;
    wire step3_present_for_tick = step3_detection_fresh
                                  ? step3_detection_present
                                  : step3_present_latched;
    wire [7:0] step3_y_for_tick = step3_detection_fresh
                                  ? step3_marker_y
                                  : step3_marker_y_latched;
    wire [8:0] step3_phase_rate_q8;

    step3_reflex_rule_draft u_step3_rule (
        .clk(clk), .rst(rst), .control_tick(step3_control_tick),
        .enable(step3_enable), .mode(step3_mode),
        .critical(step3_critical), .critical_rearm(step3_critical_rearm),
        .fresh_pause(fresh_pause), .pause_cancel(pause_cancel),
        .pause_enter_critical(pause_enter_critical),
        .detection_fresh(step3_fresh_for_tick),
        .detection_present(step3_present_for_tick),
        .marker_y(step3_y_for_tick), .offset_counts(step3_offset_counts),
        .phase_rate_q8(step3_phase_rate_q8),
        .stop_active(step3_stop_active),
        .stop_pending(step3_stop_pending),
        .detection_stale(step3_detection_stale)
    );
    assign step3_stop_active_o = step3_stop_active;
    assign step3_detection_stale_o = step3_detection_stale;
    assign step3_offset_counts_o = step3_offset_counts;

    wire reflex_detect;
    step3_reflex_hold_gate u_step3_hold_gate (
        .legacy_detect(detect & (LEGACY_DETECT_HOLD != 0)),
        .watchdog_expired(wd_expired | (ENABLE_COORDINATED_AVOID && (avoid_fault || avoid_config_fault || (avoid_enable && avoid_stale)))),
        .step3_enable(step3_enable),
        .step3_stop_active(step3_stop_active),
        .hold_request(reflex_detect)
    );

    // The capability bytes come from THIS build's own parameters, so what the
    // stats frame reports is what was actually synthesized -- not a constant a
    // host has to trust.
    wire h_fanout_enable, h_fanout_mirror;
    wire signed [15:0] h_pan_offset_copy, h_pan_offset_mirror;

    host_iface #(
        .MAX_PARAMS(32), .ENABLE_TAP(ENABLE_TAP),
        .CAP_NUM_JOINTS(NUM_JOINTS),
        .CAP_HOST_WATCHDOG(ENABLE_HOST_WATCHDOG),
        .CAP_WATCHDOG_MS(ENABLE_HOST_WATCHDOG ? HOST_WATCHDOG_MS : 0),
        // Only claimed where arm_fanout actually consumes the offsets.
        .CAP_FANOUT_PAN_OFFSETS(ENABLE_FANOUT)
    ) u_host_if (
        .clk(clk), .rst(rst),
        .rx_valid(host_rx_stb), .rx_data(host_rx_data),
        .tx_start(host_tx_start), .tx_data(host_tx_data), .tx_busy(host_tx_busy),
        .cmd_valid(raw_cmd_valid), .cmd_ready(raw_cmd_ready), .cmd_inst(raw_cmd_inst),
        .cmd_id(raw_cmd_id), .cmd_param_count(raw_cmd_param_count),
        .cmd_params_flat(raw_cmd_params_flat),
        .cmd_expected_replies(raw_cmd_expected_replies),
        .keepalive(h_keepalive), .disarm(h_disarm),
        .fanout_enable(h_fanout_enable), .fanout_mirror(h_fanout_mirror),
        .fanout_pan_copy(h_pan_offset_copy), .fanout_pan_mirror(h_pan_offset_mirror),
        .avoid_goals({avoid_actual_goals,8'd2}),
        .avoid_status({avoid_fault_attempt,avoid_fault_response_error,avoid_fault_tracking_error,
                       avoid_config_fault?8'hfa:avoid_fault_register,avoid_config_fault?8'd0:avoid_fault_id,
                       avoid_config_fault?8'd7:avoid_fault_reason,
                       3'd0,avoid_pending_valid,avoid_transfer_locked,avoid_transfer_busy,avoid_updating,step3_critical,7'd0,avoid_stale,6'd0,symbol_identity,
                       6'd0,avoid_actual_seen[9:8],avoid_actual_seen[7:0],1'd0,avoid_pending_bank,avoid_pose,5'd0,avoid_bank,
                       4'd0,AVOID_CALIBRATION_VALID!=0,avoid_pose_known,(avoid_fault | avoid_config_fault),avoid_enable,8'd4}),
        .step3_enable(step3_enable), .step3_mode(step3_mode),
        .step3_critical(step3_critical), .step3_stop_active(step3_stop_active),
        .step3_stop_pending(step3_stop_pending),
        .step3_detection_stale(step3_detection_stale),
        .step3_reflex_active(reflex_active),
        .step3_offset_counts(step3_offset_counts),
        .step3_phase_rate_q8(step3_phase_rate_q8),
        // Responses reach host_iface only while the host owns the bus; the
        // reflex consumes its own. The payload fields are wired straight
        // through from the master - only VALID is gated, so a response the host
        // is allowed to see arrives byte-identical to Stage 2.
        .resp_valid(h_resp_valid), .resp_ready(h_resp_ready),
        .resp_inst(m_resp_inst), .resp_error(m_resp_error), .resp_id(m_resp_id),
        .resp_param_count(m_resp_param_count), .resp_params_flat(m_resp_params_flat),
        .resp_last(m_resp_last),
        .tap_valid(tap_valid), .tap_byte(tap_byte),
        .stat_cmds(stat_cmds), .stat_replies(stat_replies), .stat_timeouts(stat_timeouts),
        .stat_retries(stat_retries), .stat_checksum_err(stat_checksum_err)
    );

    reflex_ctrl #(
        .CLK_HZ(CLK_HZ), .MAX_PARAMS(32),
        .REFLEX_ID(REFLEX_ID), .ENABLE_RESUME(ENABLE_RESUME),
        .NUM_JOINTS(NUM_JOINTS), .MAX_JOINTS(MAX_JOINTS), .REFLEX_IDS(REFLEX_IDS),
        .RESUME_HOLD_MS(REFLEX_RESUME_HOLD_MS),
        .RAMP_STEPS(REFLEX_RAMP_STEPS), .RAMP_STEP_MS(REFLEX_RAMP_STEP_MS),
        .RD_TO_WR_GUARD_US(REFLEX_RD_TO_WR_GUARD_US)
    ) u_reflex (
        .clk(clk), .rst(rst), .sw2_raw(sw2),
        .detect(reflex_detect),
        .h_cmd_valid(h_cmd_valid), .h_cmd_ready(h_cmd_ready),
        .h_cmd_inst(h_cmd_inst), .h_cmd_id(h_cmd_id),
        .h_cmd_param_count(h_cmd_param_count), .h_cmd_params_flat(h_cmd_params_flat),
        .h_cmd_expected_replies(h_cmd_expected_replies),
        .h_resp_valid(reflex_response_valid), .h_resp_ready(reflex_response_ready),
        .m_cmd_valid(m_cmd_valid), .m_cmd_ready(m_cmd_ready),
        .m_cmd_inst(m_cmd_inst), .m_cmd_id(m_cmd_id),
        .m_cmd_param_count(m_cmd_param_count), .m_cmd_params_flat(m_cmd_params_flat),
        .m_cmd_expected_replies(m_cmd_expected_replies),
        .m_resp_valid(m_resp_valid), .m_resp_ready(m_resp_ready),
        .m_resp_error(m_resp_error), .m_resp_param_count(m_resp_param_count),
        .m_resp_params_flat(m_resp_params_flat),
        .reflex_active(reflex_active), .reflex_error(reflex_error),
        .reflex_joint_err(),
        .probe_trigger(probe_trigger), .probe_seize(probe_seize)
    );

    // ---- Fan-out --------------------------------------------------------
    // Sits between reflex_ctrl and the buses. arm_fanout qualifies every tagged
    // arm-A Goal_Position write, regardless of source, so arm-A reflex holds
    // are also mapped to arm B before the direct bus-tagged arm-B holds arrive.
    wire        f_cmd_valid, f_cmd_ready;
    wire [7:0]  f_cmd_inst, f_cmd_id, f_cmd_expected_replies;
    wire [5:0]  f_cmd_param_count;
    wire [8*32-1:0] f_cmd_params_flat;
    wire        f_resp_valid, f_resp_ready;
    wire        fanout_active, fanout_wrote, fanout_stalled;

    generate
        if (ENABLE_FANOUT) begin : g_fanout
            arm_fanout #(.CLK_HZ(CLK_HZ), .MAX_PARAMS(32)) u_fanout (
                .clk(clk), .rst(rst),
                .fanout_enable(h_fanout_enable), .fanout_mirror(h_fanout_mirror),
                .pan_offset_copy(h_pan_offset_copy),
                .pan_offset_mirror(h_pan_offset_mirror),
                .u_cmd_valid(m_cmd_valid), .u_cmd_ready(m_cmd_ready),
                .u_cmd_inst(m_cmd_inst), .u_cmd_id(m_cmd_id),
                .u_cmd_param_count(m_cmd_param_count),
                .u_cmd_params_flat(m_cmd_params_flat),
                .u_cmd_expected_replies(m_cmd_expected_replies),
                .u_resp_valid(m_resp_valid), .u_resp_ready(m_resp_ready),
                .d_cmd_valid(f_cmd_valid), .d_cmd_ready(f_cmd_ready),
                .d_cmd_inst(f_cmd_inst), .d_cmd_id(f_cmd_id),
                .d_cmd_param_count(f_cmd_param_count),
                .d_cmd_params_flat(f_cmd_params_flat),
                .d_cmd_expected_replies(f_cmd_expected_replies),
                .d_resp_valid(f_resp_valid), .d_resp_ready(f_resp_ready),
                .d_resp_last(m_resp_last),
                .fanout_active(fanout_active), .fanout_wrote(fanout_wrote),
                .fanout_stalled(fanout_stalled)
            );
        end else begin : g_no_fanout
            assign f_cmd_valid = m_cmd_valid;
            assign m_cmd_ready = f_cmd_ready;
            assign f_cmd_inst  = m_cmd_inst;
            assign f_cmd_id    = m_cmd_id;
            assign f_cmd_param_count = m_cmd_param_count;
            assign f_cmd_params_flat = m_cmd_params_flat;
            assign f_cmd_expected_replies = m_cmd_expected_replies;
            assign m_resp_valid = f_resp_valid;
            assign f_resp_ready = m_resp_ready;
            assign fanout_active = 1'b0;
            assign fanout_wrote  = 1'b0;
            assign fanout_stalled = 1'b0;
        end
    endgenerate

    scs_dual_bus #(
        .CLK_HZ(CLK_HZ), .SCS_BAUD(SCS_BAUD), .TIMEOUT_US(SCS_TIMEOUT_US),
        .MAX_PARAMS(32), .ENABLE_BUS1(ENABLE_BUS1)
    ) u_master (
        .clk(clk), .rst(rst),
        .cmd_valid(f_cmd_valid), .cmd_ready(f_cmd_ready), .cmd_inst(f_cmd_inst),
        .cmd_id(f_cmd_id), .cmd_param_count(f_cmd_param_count),
        .cmd_params_flat(f_cmd_params_flat),
        .cmd_expected_replies(f_cmd_expected_replies),
        .resp_valid(f_resp_valid), .resp_ready(f_resp_ready), .resp_inst(m_resp_inst),
        .resp_error(m_resp_error), .resp_id(m_resp_id),
        .resp_param_count(m_resp_param_count),
        .resp_params_flat(m_resp_params_flat), .resp_last(m_resp_last),
        .scs_ttl_rx(scs_ttl_rx), .scs_ttl_tx(scs_ttl_tx), .scs_drive(scs_drive),
        .scs2_ttl_rx(scs2_ttl_rx), .scs2_ttl_tx(scs2_ttl_tx),
        .scs2_drive(scs2_drive),
        .tap_valid(tap_valid), .tap_byte(tap_byte),
        .stat_cmds(stat_cmds), .stat_replies(stat_replies), .stat_timeouts(stat_timeouts),
        .stat_retries(stat_retries), .stat_checksum_err(stat_checksum_err)
    );

    // ---- Status LEDs ----------------------------------------------------
    localparam integer HALF_SEC = CLK_HZ / 2;
    localparam integer SEC_W    = $clog2(HALF_SEC);
    localparam integer ACT_CYC  = CLK_HZ / 10;   // ~100 ms
    localparam integer ACT_W    = $clog2(ACT_CYC+1);
    localparam integer BLINK_CYC = CLK_HZ / 8;   // 4 Hz square wave
    localparam integer BLINK_W   = $clog2(BLINK_CYC);

    reg [SEC_W-1:0] sec_cnt;
    reg             hb;
    always @(posedge clk or posedge rst) begin
        if (rst)                        begin sec_cnt <= 0; hb <= 1'b0; end
        else if (sec_cnt == HALF_SEC-1) begin sec_cnt <= 0; hb <= ~hb;  end
        else                                  sec_cnt <= sec_cnt + 1'b1;
    end

    reg [BLINK_W-1:0] blink_cnt;
    reg               blink;
    always @(posedge clk or posedge rst) begin
        if (rst)                          begin blink_cnt <= 0; blink <= 1'b0; end
        else if (blink_cnt == BLINK_CYC-1) begin blink_cnt <= 0; blink <= ~blink; end
        else                                    blink_cnt <= blink_cnt + 1'b1;
    end

    reg [ACT_W-1:0] host_act, scs_act;
    always @(posedge clk or posedge rst) begin
        if (rst)                 host_act <= 0;
        else if (host_rx_stb)    host_act <= ACT_CYC;
        else if (host_act)       host_act <= host_act - 1'b1;
    end
    always @(posedge clk or posedge rst) begin
        if (rst)                 scs_act <= 0;
        else if (tap_valid)      scs_act <= ACT_CYC;
        else if (scs_act)        scs_act <= scs_act - 1'b1;
    end

    // POLARITY CHANGE vs st3215_top, deliberate. st3215_top drove led1/led2
    // straight from its activity counters, which - now that active-LOW is
    // established rather than "undocumented" as its comment said - means those
    // LEDs go DARK on activity and sit lit when idle. That is backwards. They
    // are inverted here so activity lights the LED.
    //
    // Expect Stage 2r to look different from Stage 2 on the board: led1/led2
    // now idle DARK and flicker ON with traffic, instead of the reverse.
    assign led0 = hb;                        // symmetric, polarity irrelevant
    assign led1 = ~(host_act != 0);
    assign led2 = ~(scs_act  != 0);

    // Active-LOW: drive 0 to light the LED.
    //   not active         -> 1     off
    //   active, no error   -> 0     solid on
    //   active, error      -> blink 4 Hz
    assign led3 = !reflex_active ? 1'b1 : (reflex_error ? blink : 1'b0);

    assign probe_scs_tx = scs_ttl_tx;
    // Straight from the input pad, deliberately NOT resynchronised: the
    // quantity being measured is the arrival time of the servo's start bit,
    // and a flop stage would add a clock of quantisation to exactly the number
    // in question.
    assign probe_scs_rx = scs_ttl_rx;

endmodule
