// reflex_ctrl.v - Phase 3a: runtime command-source multiplexer + hold generator.
//
// Sits between host_iface and scs_master_top_split. Normally TRANSPARENT: every
// command signal passes host -> master and every response passes master -> host,
// so a build in which the reflex never triggers behaves exactly like Stage 2.
//
// On trigger it seizes the bus, reads the target servo Present_Position, and
// writes that value straight back as Goal_Position. That is a real stop. Going
// silent is NOT a stop - the servo would keep driving toward whatever the last
// action chunk commanded.
//
// ---------------------------------------------------------------------------
// TRIGGER: FIRST EDGE, THEN LOCKOUT. NOT debounce-then-trigger.
// ---------------------------------------------------------------------------
// The deliverable of Phase 3a is the latency from the button edge to the servo
// packet on the wire. A conventional debounce waits DEBOUNCE_US of stability
// BEFORE acting, which would put that entire constant inside the measured
// number and dominate it - the reported latency would then mostly be a constant
// chosen in this file.
//
// Instead the FSM fires on the first falling edge and then ignores the pin for
// LOCKOUT_MS. Bounce cannot cause a false second trigger (the FSM has already
// latched) and cannot cause a missed trigger (the first edge is the real one).
//
// Measured 2026-08-26 (Stage 1b, 8 MS/s, 10 transitions): SW2 shows NO bounce
// resolvable at 125 ns - every press and release is a single clean edge, from
// the input buffer HYSTERESIS:ON plus the board's own pull network.
//
// That led to the lockout being described here as belt-and-braces rather than
// load-bearing. THAT WAS WRONG the moment the trigger stopped being SW2.
// Stage 2rj7 moves it to a J7 pin fired by touching a jumper to GND, because
// the vision design needs K2 for the FX3 reset - and a bare wire bounces
// heavily: 22 falling edges from 10 touches, up to five within 15 us.
//
// The FSM fired exactly once per touch and ignored the rest, so the lockout is
// what makes a wire trigger usable at all. Keep it, and do not assume a
// measurement of one trigger source characterises another.
//
// SW2 is ACTIVE-LOW - measured, not assumed. K2 rests HIGH even against the
// Radiant default PULLMODE:DOWN, so the board has an external pull-up.
//
// ---------------------------------------------------------------------------
// resp_ready STEERING - the trap reflex-plan.md warns about
// ---------------------------------------------------------------------------
// The LatticeAmazingHand bridge_top ties resp_ready high in its autonomous
// modes because its internal generators never read anything. Copying that here
// would break this design: hold-at-present MUST consume a READ response. So
// responses are STEERED, not tied off - while the reflex owns the bus the
// master resp_ready comes from this FSM and host_iface sees resp_valid = 0.
//
// ---------------------------------------------------------------------------
// ENCODING: this module moves BYTES and does not interpret them
// ---------------------------------------------------------------------------
// Present_Position (addr 56) and Goal_Position (addr 42) are both 15-bit
// sign-magnitude. The two bytes read are written back verbatim, so the hold is
// encoding-agnostic and exactly correct even for a negative position - there is
// no decode step to get wrong. Endianness stays a host-side concern, as ever.
//
// ---------------------------------------------------------------------------
// MULTI-JOINT (Phase 3c)
// ---------------------------------------------------------------------------
// NUM_JOINTS servos are held in one reflex event, serviced in the order given
// by REFLEX_IDS. The bus is serial and half-duplex, so this is a loop in time,
// not a broadcast: joint 0 is stopped first and joint N-1 last.
//
// WHAT THIS DOES AND DOES NOT CHANGE ABOUT THE REPORTED LATENCY. Joint 0 READ
// still leaves S_SEIZE by exactly the path Phase 3a and 3b measured, so
// trigger-to-first-packet is untouched by the joint count. What grows is
// trigger-to-LAST-joint-stopped. These are two different numbers and the first
// must never be quoted for the second - the honest headline for an N-joint arm
// is "first joint stopped in X, all joints stopped in Y".
//
// Every inter-joint seam carries a full turnaround guard (S_JT_GAP on the stop
// path, S_RAMP_JT_GAP on the resume path). That is the rule the two measured
// 5 ms defects established: a guard belongs wherever the FPGA begins
// transmitting after someone else was on the wire, and a servo that has just
// replied is someone else. The per-joint cost is therefore roughly
// packet + reply + GUARD, twice, which is what the bench measurement is for.
//
// SCS supports SYNC_WRITE, which would stop every joint in ONE packet and make
// the loop unnecessary. It is not used here because SYNC_WRITE takes no reply,
// and hold-at-present needs each joint's Present_Position READ first - so the
// reads are serial regardless. A SYNC_WRITE variant would only collapse the
// write half, and only after all the reads, so it cannot beat the first-joint
// figure. Worth measuring later; not worth assuming now.
//
// ---------------------------------------------------------------------------
// FAILURE POLICY
// ---------------------------------------------------------------------------
// If the READ times out the FSM does NOT write anything and does NOT disable
// torque. Writing a guessed goal, or dropping torque on a loaded arm, are both
// worse than the status quo in which the servo simply continues holding its
// last commanded position. The failure is latched and shown on led3 as a 4 Hz
// blink so it cannot be mistaken for a clean hold.
//
// MULTI-JOINT: a failed joint is SKIPPED, not fatal. The FSM records it in
// err_joint and moves to the next joint rather than jumping to S_HELD. The
// alternative - abandoning the remaining joints - is the worst outcome
// available, because a partial stop presents on the LEDs as a stop while the
// arm is still moving. One unreachable servo must not disarm the reflex for
// the reachable ones.

`timescale 1ns/1ps
`include "scs_defs.v"

module reflex_ctrl #(
    parameter CLK_HZ     = 24_000_000,
    parameter MAX_PARAMS = 32,
    // Servo the reflex holds. Default 6 (gripper): least inertia of the three
    // present, and its EEPROM limits are clamp-verified.
    parameter [7:0] REFLEX_ID = 8'd6,
    // ---- Multi-joint (Phase 3c) ----------------------------------------
    // A one-joint reflex stops the gripper. An arm needs every joint that can
    // still carry the motion stopped, or the "stop" is cosmetic: freezing the
    // gripper while the shoulder keeps swinging moves the hand just as far.
    //
    // MAX_JOINTS sizes the storage and is a synthesis-time cost. NUM_JOINTS is
    // how many are actually used and may be smaller - the default of 1 makes
    // this module behave EXACTLY as the hardware-measured Phase 3a/3b builds,
    // so the published 0.333 us / 0.375 us figures are not disturbed by a
    // parameter nobody set.
    //
    // ORDER IS PRIORITY. The servos are serviced in the order they appear in
    // REFLEX_IDS, and the bus is serial, so the FIRST id listed is stopped
    // first and the last waits for all the others. List the joint whose motion
    // is most dangerous first - normally the one with the most inertia and the
    // longest lever, i.e. the shoulder, NOT the gripper.
    // NUM_JOINTS is the number actually serviced. MAX_JOINTS only sizes the
    // storage and defaults to NUM_JOINTS, so nothing is built for joints that
    // do not exist - raise it by hand only if some wrapper needs slack.
    parameter integer NUM_JOINTS = 1,
    parameter integer MAX_JOINTS = NUM_JOINTS,
    // Packed little-end-first: REFLEX_IDS[7:0] is joint 0. Default replicates
    // REFLEX_ID so a NUM_JOINTS=1 build needs no new parameter at all.
    parameter [8*MAX_JOINTS-1:0] REFLEX_IDS = {MAX_JOINTS{REFLEX_ID}},
    parameter [7:0] ADDR_PRESENT_POS = 8'd56,
    parameter [7:0] ADDR_GOAL_POS    = 8'd42,
    parameter integer LOCKOUT_MS = 20,
    // Guard delay between the READ completing and the WRITE going out.
    //
    // MEASURED DEFECT, 2026-08-26. Without this the FSM issued the WRITE only
    // 114.5 us after the READ packet ended. The servo reply occupies most of
    // that window, so the FPGA began driving the half-duplex bus within roughly
    // 5-20 us of the servo releasing it. The adapter turnaround lost the
    // attempt, the master timed out after exactly 5000.625 us, and the retry
    // succeeded - visible on probe_scs_tx as the identical WRITE packet sent
    // twice, and corroborated by the bridge counters (1 retry, 0 timeouts).
    //
    // That single lost packet was the entire difference between a hold command
    // on the wire at 186 us and a hold command ACKNOWLEDGED at ~5.36 ms.
    //
    // 150 us is chosen to clear the reply plus turnaround with margin while
    // costing far less than the 5 ms it replaces. The bus-turnaround diagnosis
    // is a hypothesis; the test is simply whether the duplicate WRITE
    // disappears from the capture.
    parameter integer RD_TO_WR_GUARD_US = 150,
    // Resume is OFF for the first hardware run. With it off the FSM latches in
    // HELD and cannot lunge, which makes capturing the stop latency safe. The
    // ramp path below is then enabled in a second build, one parameter apart,
    // rather than debugging stop and resume in the same bring-up.
    parameter ENABLE_RESUME  = 0,
    // Release must be held continuously for this long before resuming. Phase 3b
    // raises this to 3000 ms and drives it from the detection-clear signal.
    parameter integer RESUME_HOLD_MS = 500,
    // Resume ramps to the host latest goal instead of jumping to it. STEPS is a
    // power of two so the interpolation increment is an arithmetic shift, not a
    // divider.
    parameter integer RAMP_STEPS   = 16,
    parameter integer RAMP_STEP_MS = 20
) (
    input  wire clk,
    input  wire rst,
    input  wire sw2_raw,                  // ASYNC, active-LOW, straight off K2
    // Phase 3b vision trigger. Active-HIGH level: high = something is detected
    // and the arm must stop. Tie to 1'b0 for a Phase 3a button-only build, and
    // the logic below reduces to exactly what was measured on 2026-08-26.
    //
    // ADDITIVE on purpose. The 3a trigger path is hardware-proven with a
    // published latency figure, so it is left alone rather than refactored into
    // a shared abstraction: the two sources are OR-ed, not replaced. Expect
    // detect_hold.v to drive this, which already applies the asymmetric
    // instant-stop / 3 s-continuous-clear rule.
    input  wire detect,

    // ---- host_iface side ------------------------------------------------
    input  wire        h_cmd_valid,
    output wire        h_cmd_ready,
    input  wire [7:0]  h_cmd_inst,
    input  wire [7:0]  h_cmd_id,
    input  wire [5:0]  h_cmd_param_count,
    input  wire [8*MAX_PARAMS-1:0] h_cmd_params_flat,
    input  wire [7:0]  h_cmd_expected_replies,
    output wire        h_resp_valid,
    input  wire        h_resp_ready,

    // ---- master side ----------------------------------------------------
    output wire        m_cmd_valid,
    input  wire        m_cmd_ready,
    output wire [7:0]  m_cmd_inst,
    output wire [7:0]  m_cmd_id,
    output wire [5:0]  m_cmd_param_count,
    output wire [8*MAX_PARAMS-1:0] m_cmd_params_flat,
    output wire [7:0]  m_cmd_expected_replies,
    input  wire        m_resp_valid,
    output wire        m_resp_ready,
    input  wire [7:0]  m_resp_error,
    input  wire [7:0]  m_resp_param_count,
    input  wire [8*MAX_PARAMS-1:0] m_resp_params_flat,

    // ---- status ---------------------------------------------------------
    output wire        reflex_active,     // reflex owns the bus
    output wire        reflex_error,      // sticky: a reflex transaction failed
    // Per-joint failure for the CURRENT reflex event, cleared on each trigger.
    // reflex_error stays sticky across events; this says WHICH joint just
    // failed, which is the thing you need on the bench when one servo is
    // unplugged. Safe to leave unconnected.
    output wire [MAX_JOINTS-1:0] reflex_joint_err,
    output wire        probe_trigger,     // to a spare pin, for the analyser
    // High for exactly as long as the FSM sits in S_SEIZE waiting for the
    // master core to finish whatever the host had in flight. Brought out
    // because capture B (2026-08-26) showed two presses of eight taking
    // 5.235 ms instead of 0.25 us, with NO packet transmitted during the gap -
    // so the master was neither retrying nor timing out in any way visible
    // from outside. Two hypotheses were tested against the bridge counters and
    // both were refuted. This pin decomposes the delay directly instead of
    // inferring it: if it is high for the whole 5.235 ms the wait is the
    // seize, and if it is not, the delay is somewhere else entirely.
    output wire        probe_seize
);

    // ---- Trigger: synchronise, edge-detect, lock out ---------------------
    // Two flops because sw2_raw is asynchronous to clk. Note this is a
    // synchroniser, NOT a filter - it resamples at 24 MHz and passes bounce
    // straight through. That is fine: the lockout below handles bounce.
    reg sw2_meta, sw2_sync, sw2_sync_d;
    always @(posedge clk) begin
        sw2_meta <= sw2_raw;
        sw2_sync <= sw2_meta;
    end
    always @(posedge clk or posedge rst)
        if (rst) sw2_sync_d <= 1'b1; else sw2_sync_d <= sw2_sync;

    localparam integer LOCKOUT_CYC = (CLK_HZ/1000) * LOCKOUT_MS;
    localparam integer LOCK_W      = $clog2(LOCKOUT_CYC+1);
    // Sized copy. Part-selecting an untyped integer localparam
    // (LOCKOUT_CYC[LOCK_W-1:0]) is accepted unevenly across synthesis tools;
    // a sized localparam is unambiguous and needs no truncation warning.
    localparam [LOCK_W-1:0] LOCKOUT_LOAD = LOCKOUT_CYC;
    reg [LOCK_W-1:0] lock_cnt;
    wire lock_busy = (lock_cnt != 0);

    // Active-LOW: pressed is a 1 -> 0 transition.
    wire sw2_fall = sw2_sync_d & ~sw2_sync;

    // Vision trigger. detect is already synchronised and filtered upstream by
    // detect_hold, so only an edge detector is needed here - deliberately no
    // extra filtering, because this edge IS the latency being measured.
    reg detect_d;
    always @(posedge clk or posedge rst)
        if (rst) detect_d <= 1'b0; else detect_d <= detect;
    wire detect_rise = detect & ~detect_d;

    // Either source fires the reflex. The lockout applies to both.
    wire trig_edge = sw2_fall | detect_rise;
    wire trigger   = trig_edge & ~lock_busy;

    // Active-HIGH "should still be stopped", from either source. Used by the
    // resume rule so the arm cannot restart while the button is held OR while
    // the vision still sees something.
    wire stop_asserted = ~sw2_sync | detect;

    always @(posedge clk or posedge rst) begin
        if (rst)            lock_cnt <= 0;
        else if (trig_edge) lock_cnt <= LOCKOUT_LOAD;
        else if (lock_busy) lock_cnt <= lock_cnt - 1'b1;
    end

    // probe_trigger is sw2_sync, i.e. the pin as the FSM sees it. It lags the
    // physical K2 edge by exactly TWO clock cycles = 83.3 ns at 24 MHz. That
    // constant is known and must be ADDED to any latency read off the analyser
    // to get a true pin-to-wire figure. It is ~0.008% of the expected ~1 ms,
    // but state it in the write-up rather than let a reviewer find it.
    assign probe_trigger = sw2_sync;

    // ---- Joint iteration -------------------------------------------------
    // +1 so the width is valid at MAX_JOINTS = 1 and can always hold NUM_JOINTS.
    localparam integer JW = $clog2(MAX_JOINTS+1);
    localparam [JW-1:0] LAST_JOINT = NUM_JOINTS - 1;

    reg [JW-1:0] joint_i;

    // Variable indexed part-select (Verilog-2001). joint_i never exceeds
    // NUM_JOINTS-1 <= MAX_JOINTS-1, so this cannot select out of range.
    wire [7:0] cur_id = REFLEX_IDS[8*joint_i +: 8];

    // ---- Snoop the host latest Goal_Position, for the resume ramp --------
    // While stopped the PC keeps streaming commands this module is discarding.
    // Resuming straight onto the newest one would lunge - the same class of
    // failure as the stale Goal_Position = 0 that would have swung the elbow
    // 122 degrees. So the newest goal is tracked here and ramped toward.
    // One latest-goal slot per joint, so the ramp can restore every joint to
    // what the host most recently wanted rather than to a single shared value.
    reg [15:0] host_goal [0:MAX_JOINTS-1];
    reg [MAX_JOINTS-1:0] host_goal_seen;

    // Which reflex joint, if any, this host command is addressing. A linear
    // search over a compile-time-constant list: NUM_JOINTS is single digits,
    // so this is a small mux, not a loop in time.
    integer hs;
    reg [JW-1:0] host_idx;
    reg          host_idx_hit;
    always @* begin
        host_idx     = {JW{1'b0}};
        host_idx_hit = 1'b0;
        for (hs = 0; hs < MAX_JOINTS; hs = hs + 1)
            if ((hs < NUM_JOINTS) && !host_idx_hit
                && (h_cmd_id == REFLEX_IDS[8*hs +: 8])) begin
                host_idx     = hs[JW-1:0];
                host_idx_hit = 1'b1;
            end
    end

    wire host_writes_goal = h_cmd_valid && (h_cmd_inst == `SCS_INST_WRITE)
                         && host_idx_hit
                         && (h_cmd_param_count >= 6'd3)
                         && (h_cmd_params_flat[7:0] == ADDR_GOAL_POS);

    integer hg;
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            for (hg = 0; hg < MAX_JOINTS; hg = hg + 1) host_goal[hg] <= 16'd0;
            host_goal_seen <= {MAX_JOINTS{1'b0}};
        end else if (host_writes_goal) begin
            host_goal[host_idx] <= {h_cmd_params_flat[23:16],
                                    h_cmd_params_flat[15:8]};
            host_goal_seen[host_idx] <= 1'b1;
        end
    end

    // ---- Reflex FSM ------------------------------------------------------
    localparam S_PASS      = 4'd0;   // transparent
    localparam S_SEIZE     = 4'd1;   // wait for the master to finish host work
    localparam S_RD_ISSUE  = 4'd2;
    localparam S_RD_WAIT   = 4'd3;
    localparam S_RD_GAP    = 4'd11;   // bus-turnaround guard, see RD_TO_WR_GUARD_US
    localparam S_WR_ISSUE  = 4'd4;
    localparam S_WR_WAIT   = 4'd5;
    localparam S_HELD      = 4'd6;
    localparam S_RESUME    = 4'd7;   // wait for a continuous clear release
    localparam S_RAMP_ISS  = 4'd8;
    localparam S_RAMP_WAIT = 4'd9;
    localparam S_RAMP_GAP  = 4'd10;
    // Inter-joint bus-turnaround guard on the STOP path, then the setup state
    // that issues the next joint READ. Separate from S_RD_GAP because the seam
    // is different: this one follows the previous joint WRITE reply.
    localparam S_JT_GAP    = 4'd12;
    localparam S_RD_SETUP  = 4'd13;
    // The same seam on the RESUME path, between one joint ramp write and the
    // next. Every place the FPGA starts transmitting after someone else held
    // the bus gets a guard - that is the rule the two 5 ms defects taught.
    localparam S_RAMP_JT_GAP = 4'd14;

    reg [3:0]  state;
    reg [15:0] held_pos [0:MAX_JOINTS-1];
    reg        err_sticky;
    reg [MAX_JOINTS-1:0] err_joint;
    reg        r_cmd_valid;
    reg [7:0]  r_cmd_inst;
    reg [5:0]  r_cmd_param_count;
    reg [8*MAX_PARAMS-1:0] r_cmd_params_flat;

    localparam integer RESUME_CYC = (CLK_HZ/1000) * RESUME_HOLD_MS;
    localparam integer RESUME_W   = $clog2(RESUME_CYC+1);
    localparam integer STEP_CYC   = (CLK_HZ/1000) * RAMP_STEP_MS;
    localparam integer STEP_W     = $clog2(STEP_CYC+1);
    localparam integer SHIFT      = $clog2(RAMP_STEPS);
    // Sized copies, for the same reason as LOCKOUT_LOAD above.
    localparam [RESUME_W-1:0] RESUME_TOP = RESUME_CYC;
    localparam [STEP_W-1:0]   STEP_TOP   = STEP_CYC;
    localparam [SHIFT:0]      RAMP_LAST  = RAMP_STEPS - 1;

    localparam integer GUARD_CYC = (CLK_HZ/1_000_000) * RD_TO_WR_GUARD_US;
    localparam integer GUARD_W   = $clog2(GUARD_CYC+1);
    localparam [GUARD_W-1:0] GUARD_TOP = GUARD_CYC;

    reg [RESUME_W-1:0] resume_cnt;
    reg [GUARD_W-1:0]  guard_cnt;
    // How long the master core has been idle, saturating at GUARD_TOP.
    //
    // MEASURED DEFECT #2, 2026-08-26. The RD_TO_WR guard below protects the gap
    // between the reflex READ and the reflex WRITE, but the IDENTICAL hazard
    // exists one seam earlier: between the HOST's last transaction and the
    // reflex's FIRST packet. Observed on press 5 of a 9-press capture - a host
    // READ ended at -29 us, the reflex transmitted its READ at +75 us, roughly
    // 25 us after the servo released the bus, and the packet was lost to the
    // adapter turnaround. Gap to the retransmission: 5000.6 us, the same
    // signature as the first defect.
    //
    // A blanket guard before every seize would fix it and cost 150 us on EVERY
    // press, wrecking the 0.25 us reaction that is the headline result. So the
    // wait is conditional: if the master has ALREADY been idle for longer than
    // the guard, the bus is long since quiet and the reflex goes immediately.
    // Only a press landing right after a host transaction pays anything.
    reg [GUARD_W-1:0]  idle_cnt;
    reg [STEP_W-1:0]   step_cnt;
    reg [SHIFT:0]      ramp_i;
    reg signed [16:0]  ramp_acc [0:MAX_JOINTS-1];
    reg signed [16:0]  ramp_inc [0:MAX_JOINTS-1];
    wire signed [16:0] ramp_next = ramp_acc[joint_i] + ramp_inc[joint_i];
    integer ji;

    wire reflex_owns = (state != S_PASS);
    assign reflex_active = reflex_owns;
    assign reflex_error  = err_sticky;
    assign reflex_joint_err = err_joint;
    assign probe_seize   = (state == S_SEIZE);

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state <= S_PASS; r_cmd_valid <= 1'b0; r_cmd_inst <= 8'd0;
            r_cmd_param_count <= 6'd0; r_cmd_params_flat <= 0;
            err_sticky <= 1'b0; err_joint <= {MAX_JOINTS{1'b0}};
            joint_i <= {JW{1'b0}};
            for (ji = 0; ji < MAX_JOINTS; ji = ji + 1) begin
                held_pos[ji] <= 16'd0;
                ramp_acc[ji] <= 17'sd0;
                ramp_inc[ji] <= 17'sd0;
            end
            resume_cnt <= 0; step_cnt <= 0; ramp_i <= 0;
            guard_cnt <= 0; idle_cnt <= 0;
        end else begin
            // Maintained every cycle, in every state. cmd_ready is high only
            // when the master core is in S_IDLE, which it reaches after a reply
            // is accepted or a timeout expires - so this counts time since the
            // servo bus last carried a transaction.
            if (!m_cmd_ready)              idle_cnt <= 0;
            else if (idle_cnt < GUARD_TOP) idle_cnt <= idle_cnt + 1'b1;

            case (state)
                S_PASS: begin
                    if (trigger) state <= S_SEIZE;
                end

                // A host transaction may be in flight. Wait for the master to
                // return to idle rather than aborting it - aborting mid-packet
                // would leave a partial frame on a half-duplex bus and desync
                // the servo. This wait is REAL LATENCY and belongs in the
                // budget: typically ~0 (the master is idle between streamed
                // commands) but up to one full timeout-plus-retries sequence,
                // ~15 ms, if a servo is not answering. Report both.
                //
                // It ALSO waits for idle_cnt to saturate, so the reflex never
                // transmits into the adapter turnaround left by the host's last
                // transaction. When the bus has been quiet - the overwhelming
                // common case at a 10 Hz control rate - idle_cnt is already
                // saturated and this costs nothing.
                //
                // Multi-joint note: the FIRST joint READ is issued from here,
                // exactly as in the single-joint build. Adding joints does NOT
                // move the first packet, so the measured trigger-to-wire figure
                // is unchanged by NUM_JOINTS. What grows is the time to the
                // LAST joint stopped. Report both numbers separately and never
                // let the first stand in for the second.
                S_SEIZE: begin
                    if (m_cmd_ready && idle_cnt >= GUARD_TOP) begin
                        joint_i           <= {JW{1'b0}};
                        err_joint         <= {MAX_JOINTS{1'b0}};
                        r_cmd_inst        <= `SCS_INST_READ;
                        r_cmd_param_count <= 6'd2;
                        r_cmd_params_flat <= 0;
                        r_cmd_params_flat[7:0]  <= ADDR_PRESENT_POS;
                        r_cmd_params_flat[15:8] <= 8'd2;
                        r_cmd_valid       <= 1'b1;
                        state             <= S_RD_ISSUE;
                    end
                end

                S_RD_ISSUE: begin
                    if (m_cmd_ready) begin      // accepted this cycle
                        r_cmd_valid <= 1'b0;
                        state       <= S_RD_WAIT;
                    end
                end

                S_RD_WAIT: begin
                    if (m_resp_valid) begin
                        if (m_resp_error == 8'hFF || m_resp_param_count < 8'd2) begin
                            // Timeout, or a short reply. Write nothing for THIS
                            // joint - see the failure policy note at the top.
                            //
                            // MULTI-JOINT CHANGE: go to the inter-joint gap, not
                            // to S_HELD. Jumping to S_HELD here would abandon
                            // every joint after the failed one, which is the
                            // worst available outcome: a partial stop looks like
                            // a stop on the LEDs while the arm is still moving.
                            // One unreachable servo must not silently disarm the
                            // reflex for the reachable ones.
                            err_sticky        <= 1'b1;
                            err_joint[joint_i] <= 1'b1;
                            guard_cnt         <= 0;
                            state             <= S_JT_GAP;
                        end else begin
                            held_pos[joint_i] <= {m_resp_params_flat[15:8],
                                                  m_resp_params_flat[7:0]};
                            r_cmd_inst        <= `SCS_INST_WRITE;
                            r_cmd_param_count <= 6'd3;
                            r_cmd_params_flat <= 0;
                            r_cmd_params_flat[7:0]   <= ADDR_GOAL_POS;
                            // Verbatim byte copy: identical 15-bit
                            // sign-magnitude encoding in both registers, so
                            // there is no conversion to get wrong.
                            r_cmd_params_flat[15:8]  <= m_resp_params_flat[7:0];
                            r_cmd_params_flat[23:16] <= m_resp_params_flat[15:8];
                            guard_cnt <= 0;
                            state <= S_RD_GAP;
                        end
                    end
                end

                // Let the servo finish replying and let the adapter turn the
                // half-duplex bus around before transmitting again. Skipping
                // this cost 5 ms to a lost packet and a retry - see the
                // RD_TO_WR_GUARD_US comment.
                S_RD_GAP: begin
                    if (guard_cnt >= GUARD_TOP) state <= S_WR_ISSUE;
                    else                        guard_cnt <= guard_cnt + 1'b1;
                end

                S_WR_ISSUE: begin
                    if (m_cmd_ready) begin
                        r_cmd_valid <= 1'b1;
                        state       <= S_WR_WAIT;
                    end
                end

                S_WR_WAIT: begin
                    if (r_cmd_valid && m_cmd_ready) r_cmd_valid <= 1'b0;
                    if (m_resp_valid) begin
                        if (m_resp_error == 8'hFF) begin
                            err_sticky         <= 1'b1;
                            err_joint[joint_i] <= 1'b1;
                        end
                        guard_cnt <= 0;
                        state     <= S_JT_GAP;
                    end
                end

                // Bus turnaround between this joint reply and the next joint
                // READ. Unconditional, unlike the pre-seize guard: the servo
                // has demonstrably just been transmitting, so there is nothing
                // to test - the bus IS hot. The conditional idle_cnt trick
                // exists only to protect the first packet, which is the one in
                // the reported latency; joints 2..N are already off that path.
                S_JT_GAP: begin
                    if (guard_cnt >= GUARD_TOP) begin
                        if (joint_i >= LAST_JOINT) begin
                            resume_cnt <= 0;
                            state      <= S_HELD;
                        end else begin
                            joint_i <= joint_i + 1'b1;
                            state   <= S_RD_SETUP;
                        end
                    end else begin
                        guard_cnt <= guard_cnt + 1'b1;
                    end
                end

                // Issue the READ for joints 2..N. Identical to the command
                // set-up inside S_SEIZE, minus the trigger and idle waits -
                // m_cmd_id follows joint_i combinationally through cur_id, so
                // only the instruction and parameters are staged here.
                S_RD_SETUP: begin
                    if (m_cmd_ready) begin
                        r_cmd_inst        <= `SCS_INST_READ;
                        r_cmd_param_count <= 6'd2;
                        r_cmd_params_flat <= 0;
                        r_cmd_params_flat[7:0]  <= ADDR_PRESENT_POS;
                        r_cmd_params_flat[15:8] <= 8'd2;
                        r_cmd_valid       <= 1'b1;
                        state             <= S_RD_ISSUE;
                    end
                end

                S_HELD: begin
                    // The arm is stopped. Host commands are discarded, not
                    // queued - h_cmd_ready is low, so host_iface simply drops
                    // each frame after checksumming it.
                    if (ENABLE_RESUME != 0) state <= S_RESUME;
                end

                // Release must be CONTINUOUS. "N ms after the trigger" would let
                // a flickering signal restart the arm into whatever caused it.
                S_RESUME: begin
                    if (stop_asserted) begin
                        resume_cnt <= 0;   // button held, or vision still sees it
                    end else if (resume_cnt >= RESUME_TOP) begin
                        if (host_goal_seen == {MAX_JOINTS{1'b0}}) begin
                            // Nothing to ramp toward on ANY joint: the PC never
                            // commanded these servos. Going transparent is safe.
                            state <= S_PASS;
                        end else begin
                            // Every joint gets its own interpolation. A joint
                            // the host never commanded keeps a zeroed slot and
                            // is skipped in S_RAMP_ISS rather than being driven
                            // to 0 - the stale-goal-of-0 failure that would
                            // swing the elbow 122 degrees.
                            for (ji = 0; ji < MAX_JOINTS; ji = ji + 1) begin
                                ramp_acc[ji] <= {1'b0, held_pos[ji]};
                                ramp_inc[ji] <= ($signed({1'b0, host_goal[ji]})
                                              -  $signed({1'b0, held_pos[ji]})) >>> SHIFT;
                            end
                            ramp_i   <= 0;
                            joint_i  <= {JW{1'b0}};
                            state    <= S_RAMP_ISS;
                        end
                    end else begin
                        resume_cnt <= resume_cnt + 1'b1;
                    end
                end

                S_RAMP_ISS: begin
                    if (!host_goal_seen[joint_i]) begin
                        // Never commanded by the host, so there is no goal to
                        // return it to. Leave it holding where the stop put it
                        // and move on WITHOUT emitting a packet.
                        guard_cnt <= 0;
                        state     <= S_RAMP_JT_GAP;
                    end else if (m_cmd_ready) begin
                        r_cmd_inst        <= `SCS_INST_WRITE;
                        r_cmd_param_count <= 6'd3;
                        r_cmd_params_flat <= 0;
                        r_cmd_params_flat[7:0] <= ADDR_GOAL_POS;
                        // The final step writes the host goal EXACTLY, so
                        // accumulated shift truncation cannot leave a residual
                        // offset the servo would then hold forever.
                        if (ramp_i == RAMP_LAST) begin
                            r_cmd_params_flat[15:8]  <= host_goal[joint_i][7:0];
                            r_cmd_params_flat[23:16] <= host_goal[joint_i][15:8];
                        end else begin
                            // Step 0 must move by one increment, not rewrite
                            // held_pos. Otherwise the final exact-goal write
                            // spans two increments and creates a resume jump.
                            r_cmd_params_flat[15:8]  <= ramp_next[7:0];
                            r_cmd_params_flat[23:16] <= ramp_next[15:8];
                        end
                        r_cmd_valid <= 1'b1;
                        state       <= S_RAMP_WAIT;
                    end
                end

                S_RAMP_WAIT: begin
                    if (r_cmd_valid && m_cmd_ready) r_cmd_valid <= 1'b0;
                    if (m_resp_valid) begin
                        if (m_resp_error == 8'hFF) begin
                            err_sticky         <= 1'b1;
                            err_joint[joint_i] <= 1'b1;
                        end
                        guard_cnt <= 0;
                        state     <= S_RAMP_JT_GAP;
                    end
                end

                // Turnaround guard between joints WITHIN one ramp step, and the
                // per-joint abort check. A new stop must never wait for the
                // remaining joints of a ramp step to finish.
                S_RAMP_JT_GAP: begin
                    if (stop_asserted) begin
                        state <= S_SEIZE;
                    end else if (guard_cnt >= GUARD_TOP) begin
                        if (joint_i >= LAST_JOINT) begin
                            step_cnt <= 0;
                            state    <= S_RAMP_GAP;
                        end else begin
                            joint_i <= joint_i + 1'b1;
                            state   <= S_RAMP_ISS;
                        end
                    end else begin
                        guard_cnt <= guard_cnt + 1'b1;
                    end
                end

                S_RAMP_GAP: begin
                    // Abort the ramp instantly if either source re-asserts. A
                    // new stop must never wait for a resume to finish.
                    if (stop_asserted) begin
                        state <= S_SEIZE;
                    end else if (step_cnt >= STEP_TOP) begin
                        if (ramp_i == RAMP_LAST) begin
                            state <= S_PASS;
                        end else begin
                            ramp_i <= ramp_i + 1'b1;
                            for (ji = 0; ji < MAX_JOINTS; ji = ji + 1)
                                ramp_acc[ji] <= ramp_acc[ji] + ramp_inc[ji];
                            joint_i <= {JW{1'b0}};
                            state   <= S_RAMP_ISS;
                        end
                    end else begin
                        step_cnt <= step_cnt + 1'b1;
                    end
                end

                default: state <= S_PASS;
            endcase
        end
    end

    // ---- Command multiplexer --------------------------------------------
    // This is the LatticeAmazingHand bridge_top seam, with the select made
    // RUNTIME (reflex_owns) instead of the compile-time AUTONOMOUS_MODE.
    assign m_cmd_valid            = reflex_owns ? r_cmd_valid       : h_cmd_valid;
    assign m_cmd_inst             = reflex_owns ? r_cmd_inst        : h_cmd_inst;
    // cur_id, not REFLEX_ID: the addressed servo now follows the joint index.
    assign m_cmd_id               = reflex_owns ? cur_id            : h_cmd_id;
    assign m_cmd_param_count      = reflex_owns ? r_cmd_param_count : h_cmd_param_count;
    assign m_cmd_params_flat      = reflex_owns ? r_cmd_params_flat : h_cmd_params_flat;
    assign m_cmd_expected_replies = reflex_owns ? 8'd0              : h_cmd_expected_replies;

    // The host is starved of cmd_ready while the reflex owns the bus, so
    // host_iface discards incoming frames instead of queueing them. Deliberate:
    // on resume the arm must follow the CURRENT command, never a backlog.
    assign h_cmd_ready = reflex_owns ? 1'b0 : m_cmd_ready;

    // Response steering - NOT a tie-off. See the header note.
    assign h_resp_valid = reflex_owns ? 1'b0 : m_resp_valid;
    assign m_resp_ready = reflex_owns ? 1'b1 : h_resp_ready;

endmodule
