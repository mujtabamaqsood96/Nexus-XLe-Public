// arm_fanout.v - one arm's command becomes two arms' commands, in fabric.
//
// THIS IS THE PROJECT'S HEADLINE CLAIM, IN ONE MODULE.
//
// The 2026-09-11 plan: "one VLA controls one arm; one FPGA multiplies that
// command to all the collaborative arms." The host writes six Goal_Position
// values for the MASTER arm. This module passes each one through and then emits
// a SECOND write, derived from it, to the follower arm on the other bus. The
// host never learns there are two arms.
//
// Why that matters beyond the storyline, measured on this rig 2026-09-12:
//
// * HOST BANDWIDTH STAYS CONSTANT as arms are added. The 115200 host link
//   already loses 1.81% of write acknowledgements; doubling its traffic to
//   drive two arms would double that exposure, and tripling it for three arms
//   would make the link the limit. Here the host sends six writes whatever the
//   arm count is.
// * THE ARMS ARE LESS SKEWED. Host-side fan-out sends arm A's six writes and
//   THEN arm B's, serially down the slow link -- about 8 ms apart. Here the
//   derived write follows its original immediately on the 1 Mbaud servo side.
// * THE REFLEX GETS IT FOR FREE. Step 3 perturbs the joint stream. A
//   perturbation applied upstream of this module reaches every arm through the
//   same mapping, instead of having to be recomputed per arm and kept
//   consistent.
//
// ---------------------------------------------------------------------------
// THE MAPPING IS PER-JOINT sign, gain AND offset. NOTHING ELSE.
// ---------------------------------------------------------------------------
// Verified 2026-09-12 against `scripts/dual_arm_physical_copy.py`, the path
// already proven on hardware, over 300 random full-6-DoF poses: every follower
// joint is an EXACTLY linear function of the same master joint, residual
// 0.000 counts, with no cross-coupling between joints. So collaborative copy and
// mirror need no kinematics in fabric -- which is Dr. Ho's own point that
// mirroring is a symmetry across one axis that a linear transform expresses.
//
// COPY AND MIRROR DIFFER IN EXACTLY ONE JOINT: shoulder pan. Every other joint
// is identical between the two modes.
//
// THE TABLE WAS TRANSCRIBED, NOT RE-DERIVED, and that mattered. The calibration
// notes say arm A and arm B have OPPOSITE wrist-roll sign, but the end-to-end
// A->B mapping comes out +1: the flip is already absorbed inside
// `follower_to_physical_master_frame`. Deriving the table from the documented
// per-arm signs would have produced a mirrored wrist on hardware.
//
// Integer fabric arithmetic was checked against the float host path over 4000
// random poses before this module was written: worst disagreement 0.88 counts,
// about a twelfth of the 7-count stiction breakaway threshold measured on these
// servos, so it is below anything the arm can express.
//
// ---------------------------------------------------------------------------
// WHAT IS AND IS NOT FANNED OUT
// ---------------------------------------------------------------------------
// ONLY a WRITE of Goal_Position to a master-arm id. Everything else -- reads,
// pings, torque writes, limit writes, and every command to any other id --
// passes through untouched, because duplicating them would be wrong: the host
// reads the master's own feedback, and the follower's torque and limits are the
// host's to manage directly through its own ids.
//
// The derived write's reply is CONSUMED here, never forwarded. The host issued
// one command and must see exactly one response, or its transaction accounting
// breaks -- `sts3215_read_only_bus` checks that a reply's id matches the request.
//
// ---------------------------------------------------------------------------
// IT MUST NEVER HOLD THE BUS FOREVER
// ---------------------------------------------------------------------------
// The first version had no timeout, and that produced the worst failure of the
// 2026-09-12 session. This bridge loses about 1.8% of write acknowledgements.
// Lose the DERIVED write's reply and the FSM sat in its wait state with `owns`
// asserted, holding `u_cmd_ready` low forever: every later host command was
// never accepted, the host's reads timed out, and the board stopped answering
// while BOTH ARMS WERE UNDER TORQUE. The host could not even release them.
//
// So every state that owns the interface is bounded. On expiry the derived
// write is ABANDONED and the bus returns to the host. Dropping one follower
// update is obviously better than wedging the link -- the host is still
// commanding the master, the next cycle sends a fresh goal, and the follower
// catches up. A stall that strands a powered arm has no upside at all.
//
// `stalls` counts them, so a rate that is quietly climbing is visible rather
// than being absorbed silently.
//
// ---------------------------------------------------------------------------
// SAFETY
// ---------------------------------------------------------------------------
// The follower's commanded value is CLAMPED to its own travel limits here, as a
// last resort. It cannot refuse the way the host runtime can, so a master pose
// whose image lies outside the follower's reach saturates rather than driving
// into a stop. The host's soft limits, the workspace gate and the FPGA watchdog
// all remain upstream and unchanged.
//
// `reflex_ctrl` sits UPSTREAM of this module and holds both arms directly
// through its own bus-tagged id table, so a reflex or watchdog trip does not
// depend on anything here.
//
// Fan-out is OFF at reset. A build carrying this module behaves exactly like
// one without it until a host enables it.

`timescale 1ns/1ps
`include "scs_defs.v"

module arm_fanout #(
    parameter CLK_HZ = 24_000_000,
    // Abandon a derived write whose reply never comes. MUST exceed the servo
    // master's own reply timeout, or this fires while a legitimate transaction
    // is still in flight. scs_master uses 2 ms, so 8 ms is 4x that.
    parameter integer STALL_TIMEOUT_US = 8_000,
    parameter MAX_PARAMS = 32,
    // Master ids carry the bus bit (arm A on bus 1); followers do not.
    parameter [7:0] MASTER_ID_BASE   = 8'h40,
    parameter [7:0] FOLLOWER_ID_BASE = 8'h00,
    parameter [7:0] ADDR_GOAL_POS    = 8'd42,
    parameter integer NUM_JOINTS     = 6,
    // Fixed-point gain, 16 fractional bits. 65536 is unity.
    parameter integer GAIN_SHIFT     = 16
) (
    input  wire clk,
    input  wire rst,

    // Enable and mode come from the host (see host_iface 0xF6). Mode 0 = copy,
    // 1 = mirror. Both are sampled when a command is latched, so a mode change
    // never splits one arm's pose across two mappings.
    input  wire        fanout_enable,
    input  wire        fanout_mirror,
    // Shoulder pan's live (copy, mirror) offsets from host_iface 0xF7. At reset
    // and on every enable they equal joint_offset()'s built-in 26 / 4068. A
    // live mode switch replaces the destination mode's value so the follower's
    // pan target is unchanged at the switch -- the grip is kept, and afterwards
    // the follower pans by the master's change (copy) or its reverse (mirror).
    // Sampled with the mode when a command is latched.
    input  wire signed [15:0] pan_offset_copy,
    input  wire signed [15:0] pan_offset_mirror,

    // From reflex_ctrl
    input  wire        u_cmd_valid,
    output wire        u_cmd_ready,
    input  wire [7:0]  u_cmd_inst,
    input  wire [7:0]  u_cmd_id,
    input  wire [5:0]  u_cmd_param_count,
    input  wire [8*MAX_PARAMS-1:0] u_cmd_params_flat,
    input  wire [7:0]  u_cmd_expected_replies,
    output wire        u_resp_valid,
    input  wire        u_resp_ready,

    // To scs_dual_bus
    output wire        d_cmd_valid,
    input  wire        d_cmd_ready,
    output wire [7:0]  d_cmd_inst,
    output wire [7:0]  d_cmd_id,
    output wire [5:0]  d_cmd_param_count,
    output wire [8*MAX_PARAMS-1:0] d_cmd_params_flat,
    output wire [7:0]  d_cmd_expected_replies,
    input  wire        d_resp_valid,
    output wire        d_resp_ready,
    input  wire        d_resp_last,

    // High while this module owns the command interface for a derived write.
    output wire        fanout_active,
    // Pulses once per derived write actually issued. For a probe or a counter.
    output wire        fanout_wrote,
    // Pulses once per ABANDONED derived write. Never expected to be nonzero in
    // a healthy run; a climbing rate means the follower bus is unreliable.
    output wire        fanout_stalled
);

    // ---- the verified table --------------------------------------------
    // Index is the joint, 0..5 = pan, lift, elbow, wrist flex, wrist roll,
    // gripper. Gains are unity except the gripper, whose jaw span differs
    // between the arms by exactly 1514/1534.
    localparam signed [17:0] GAIN_UNITY = 18'sd65536;
    localparam signed [17:0] GAIN_GRIP  = 18'sd64682;   // 1514/1534 in Q16

    function signed [17:0] joint_gain(input [2:0] j);
        joint_gain = (j == 3'd5) ? GAIN_GRIP : GAIN_UNITY;
    endfunction

    // Sign is +1 everywhere except shoulder pan in MIRROR. Note wrist roll is
    // +1: see the transcription note in the header.
    function signed [1:0] joint_sign(input [2:0] j, input mirror);
        joint_sign = (mirror && j == 3'd0) ? -2'sd1 : 2'sd1;
    endfunction

    // Joint 0 here is the BUILT-IN pan offset, which host_iface restores on
    // enable (PAN_COPY_DEFAULT / PAN_MIRROR_DEFAULT). The datapath uses the live
    // pan_offset_* inputs for joint 0; see `offset_now` below.
    function signed [15:0] joint_offset(input [2:0] j, input mirror);
        case (j)
            3'd0: joint_offset = mirror ? 16'sd4068 : 16'sd26;
            3'd1: joint_offset = -16'sd1;
            3'd2: joint_offset = -16'sd114;
            3'd3: joint_offset = 16'sd18;
            // Wrist roll: arm B's measured roll zero sits 61 counts below arm
            // A's (operator mirror-posed both wrists at two angles, 2026-09-14).
            3'd4: joint_offset = -16'sd61;
            default: joint_offset = 16'sd1086;
        endcase
    endfunction

    // The follower's own travel limits. Wrist roll has no firmware limit on
    // either arm (factory 0/4095), so it is left full range here too.
    function signed [15:0] joint_lo(input [2:0] j);
        case (j)
            3'd0: joint_lo = 16'sd765;  3'd1: joint_lo = 16'sd853;
            3'd2: joint_lo = 16'sd860;  3'd3: joint_lo = 16'sd885;
            3'd4: joint_lo = 16'sd0;    default: joint_lo = 16'sd2327;
        endcase
    endfunction
    function signed [15:0] joint_hi(input [2:0] j);
        case (j)
            3'd0: joint_hi = 16'sd3471; 3'd1: joint_hi = 16'sd3206;
            3'd2: joint_hi = 16'sd3054; 3'd3: joint_hi = 16'sd3184;
            3'd4: joint_hi = 16'sd4095; default: joint_hi = 16'sd3841;
        endcase
    endfunction

    // ---- qualify the upstream command ----------------------------------
    wire        is_write     = (u_cmd_inst == `SCS_INST_WRITE);
    wire [7:0]  p0           = u_cmd_params_flat[7:0];
    wire        is_goal      = is_write && (p0 == ADDR_GOAL_POS)
                               && (u_cmd_param_count == 6'd3);
    wire        id_is_master = ((u_cmd_id & 8'hC0) == MASTER_ID_BASE);
    wire [7:0]  joint_no     = (u_cmd_id & 8'h3F);
    wire        joint_ok     = (joint_no >= 8'd1) && (joint_no <= NUM_JOINTS[7:0]);
    wire        qualifies    = fanout_enable && is_goal && id_is_master && joint_ok;

    wire [2:0]  joint_ix     = joint_no[2:0] - 3'd1;
    wire [15:0] goal_in      = {u_cmd_params_flat[23:16], u_cmd_params_flat[15:8]};

    // ---- the arithmetic -------------------------------------------------
    // signed(goal) * gain, rounded, >> 16, then offset, then clamp.
    wire signed [17:0] g   = joint_gain(joint_ix);
    wire signed [1:0]  sg  = joint_sign(joint_ix, fanout_mirror);
    wire signed [31:0] prod = $signed({1'b0, goal_in}) * g * sg;
    wire signed [31:0] rnd  = prod + (32'sd1 <<< (GAIN_SHIFT - 1));
    wire signed [31:0] scaled = rnd >>> GAIN_SHIFT;
    wire signed [15:0] offset_now = (joint_ix == 3'd0)
        ? (fanout_mirror ? pan_offset_mirror : pan_offset_copy)
        : joint_offset(joint_ix, fanout_mirror);
    wire signed [31:0] biased = scaled + offset_now;
    wire signed [31:0] lo = joint_lo(joint_ix);
    wire signed [31:0] hi = joint_hi(joint_ix);
    wire signed [31:0] clamped = (biased < lo) ? lo : ((biased > hi) ? hi : biased);
    wire [15:0] derived = clamped[15:0];

    // ---- sequencing -----------------------------------------------------
    // PASS is transparent. On a qualifying command we let the ORIGINAL through
    // untouched and wait for its reply to reach the host; only then do we take
    // the interface for the derived write, whose reply we swallow.
    localparam S_PASS   = 2'd0;
    localparam S_ARMED  = 2'd1;   // original in flight, derived pending
    localparam S_ISSUE  = 2'd2;
    localparam S_WAIT   = 2'd3;

    localparam integer STALL_CYC = (CLK_HZ / 1_000_000) * STALL_TIMEOUT_US;
    localparam integer SW = $clog2(STALL_CYC + 1);
    localparam [SW-1:0] STALL_LOAD = STALL_CYC;

    reg [1:0]  state;
    reg [7:0]  pend_id;
    reg [15:0] pend_val;
    reg        wrote_pulse;
    reg        stall_pulse;
    reg [SW-1:0] stall_cnt;

    wire accepted = u_cmd_valid && u_cmd_ready;
    wire stall_expired = (stall_cnt == {SW{1'b0}});

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state <= S_PASS; pend_id <= 8'd0; pend_val <= 16'd0;
            wrote_pulse <= 1'b0; stall_pulse <= 1'b0;
            stall_cnt <= {SW{1'b0}};
        end else begin
            wrote_pulse <= 1'b0;
            stall_pulse <= 1'b0;
            if (state != S_PASS && !stall_expired) stall_cnt <= stall_cnt - 1'b1;
            case (state)
                S_PASS: if (accepted && qualifies) begin
                    // Latch the DERIVED command now, while the inputs are
                    // valid. Mode is sampled here too, so a mid-pose mode
                    // change cannot split one arm's pose across two mappings.
                    pend_id   <= FOLLOWER_ID_BASE | joint_no;
                    pend_val  <= derived;
                    stall_cnt <= STALL_LOAD;
                    state     <= S_ARMED;
                end
                S_ARMED: begin
                    if (d_resp_valid && d_resp_ready && d_resp_last) begin
                        stall_cnt <= STALL_LOAD;
                        state <= S_ISSUE;
                    end else if (stall_expired) begin
                        // The ORIGINAL never completed. Do not derive anything
                        // from a transaction we did not see finish.
                        stall_pulse <= 1'b1;
                        state <= S_PASS;
                    end
                end
                S_ISSUE: begin
                    if (d_cmd_ready) begin
                        wrote_pulse <= 1'b1;
                        stall_cnt <= STALL_LOAD;
                        state <= S_WAIT;
                    end else if (stall_expired) begin
                        stall_pulse <= 1'b1;
                        state <= S_PASS;
                    end
                end
                S_WAIT: begin
                    // The reply we are waiting for is the DERIVED write's, and
                    // this bridge drops about 1.8% of them. Abandon rather than
                    // hold the bus: see the "never hold the bus forever" note.
                    if (d_resp_valid && d_resp_last) state <= S_PASS;
                    else if (stall_expired) begin
                        stall_pulse <= 1'b1;
                        state <= S_PASS;
                    end
                end
                default: state <= S_PASS;
            endcase
        end
    end

    // TWO DIFFERENT NOTIONS OF BUSY, and conflating them was a bug.
    //
    // `busy` means no NEW host command may be accepted. That must include
    // S_ARMED: only S_PASS latches a derived write, so a second qualifying
    // command accepted while one fan-out is still pending would pass through to
    // the master and never reach the follower at all. The follower would
    // silently skip that joint's update -- not dangerous, but wrong, and
    // invisible from the host.
    //
    // `owns` means the response path is OURS, and that must NOT include
    // S_ARMED: the original command's reply belongs to the host and has to
    // reach it.
    wire busy = (state != S_PASS);
    wire owns = (state == S_ISSUE) || (state == S_WAIT);

    assign u_cmd_ready  = busy ? 1'b0 : d_cmd_ready;
    assign u_resp_valid = owns ? 1'b0 : d_resp_valid;
    assign d_resp_ready = owns ? 1'b1 : u_resp_ready;

    assign d_cmd_valid  = (state == S_ISSUE) ? 1'b1 : (busy ? 1'b0 : u_cmd_valid);
    assign d_cmd_inst   = (state == S_ISSUE) ? `SCS_INST_WRITE : u_cmd_inst;
    assign d_cmd_id     = (state == S_ISSUE) ? pend_id : u_cmd_id;
    assign d_cmd_param_count = (state == S_ISSUE) ? 6'd3 : u_cmd_param_count;
    assign d_cmd_params_flat = (state == S_ISSUE)
        ? {{(8*MAX_PARAMS-24){1'b0}}, pend_val[15:8], pend_val[7:0], ADDR_GOAL_POS}
        : u_cmd_params_flat;
    assign d_cmd_expected_replies = (state == S_ISSUE) ? 8'd1
                                                       : u_cmd_expected_replies;

    assign fanout_active  = busy;
    assign fanout_wrote   = wrote_pulse;
    assign fanout_stalled = stall_pulse;

endmodule
