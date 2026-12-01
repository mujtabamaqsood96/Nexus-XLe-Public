// host_watchdog.v - hold every joint if the HOST stops talking.
//
// WHY THIS EXISTS
//
// Routing the servo bus through the FPGA (2026-09-11 plan, step 1a) leaves the
// bus with exactly one master. `scripts/gate3_arm_watchdog.py` is a separate
// host process that seizes the bus directly on a heartbeat trip, and it can no
// longer reach the arm: it cannot share the FPGA's host UART with the control
// loop, which is the same two-masters collision one level up. Powered motion in
// this project is gated on a live watchdog, so without a replacement the whole
// step-1a path is read-only.
//
// This is the replacement, and it is STRICTLY BETTER than the host-side one it
// stands in for:
//
// * It cannot be starved by the thing it is watching. A host-side watchdog is a
//   process on the same machine, competing for the same scheduler and the same
//   USB stack as the control loop. This is fabric.
// * Its reaction is already measured, not estimated. It fires the same
//   `reflex_ctrl` seize-and-hold path as the vision reflex, which stopped three
//   joints in 1.681 ms (`MD/RESULTS-fpga-reflex-arc.md`). The host watchdog's
//   own contract was 250 ms, and it measured 281-328 ms before the read-timeout
//   floor was fixed.
// * It holds at each joint's PRESENT position, read microseconds earlier, so
//   the hold itself commands no motion. Going silent is not a stop: the servo
//   keeps driving to the last goal it was given.
//
// HOW IT ARMS, AND WHY IT IS INERT UNTIL IT DOES
//
// A naive "no host frames for N ms" timeout is unusable here, because long
// legitimate gaps are normal: the board sits idle between sessions, `safe_start`
// does a slow read sweep before it writes anything, and the operator can hold a
// run indefinitely. Any of those would trip it.
//
// So the host opts in. The watchdog is DISARMED at reset and arms on the first
// keepalive frame it sees. After that, every keepalive reloads the timer, and
// the timer expiring asserts `expired` permanently. Before the first keepalive
// it can never fire, so a build carrying this module behaves exactly like one
// without it until a host deliberately starts the heartbeat.
//
// ONCE EXPIRED IT STAYS EXPIRED, by design. `expired` is a LEVEL, wired into
// reflex_ctrl's `detect` input: the rising edge triggers the seize, and the
// level keeps `stop_asserted` high so the release path never runs. A watchdog
// that could rearm itself by the host coming back is not a backstop -- the host
// coming back is exactly the condition it cannot verify. Clearing it takes a
// reset, i.e. a deliberate re-flash or power cycle, with the operator present.
//
// DISARM EXISTS BECAUSE A CLEAN SHUTDOWN LOOKS EXACTLY LIKE A CRASH.
//
// Without it, this watchdog fires at the end of EVERY successful run: the
// control loop finishes, releases torque with the operator supporting the arm,
// exits -- and the keepalives stop, which is the one signal the watchdog has.
// It then re-energises every joint about half a second after the operator was
// told the arm was safe to let go. Observed on arm B, 2026-09-12: a completed
// copy run ended in a verified torque-off and the arm was live again before the
// operator had finished standing up. That is a worse hazard than the one this
// module removes, and it is not a tuning problem -- "the host stopped talking"
// genuinely cannot distinguish the two cases from the outside.
//
// So the host says which it is. `disarm` returns the module to its power-on
// state, where it can never fire, and an orderly shutdown asserts it AFTER the
// supported torque release. An unexpected loss of keepalives still trips,
// because a crashed host sends no disarm.
//
// Disarm cannot clear an ALREADY-EXPIRED hold. Once the arm is held, releasing
// it is an attended act -- reset the board, verify the bus, then release torque
// supported -- and a host that has just proved it can stop talking must not be
// able to undo that by talking again.
//
// TIMEOUT CHOICE
//
// Default 500 ms. The measured worst case it must not trip on is a six-joint
// read sweep through this bridge at 115200 baud: 19.2 ms median and 75 ms worst
// on arm B, 2026-09-12. A control loop sending one keepalive per cycle at 15 Hz
// has a 66 ms nominal period, so 500 ms is about 6.6x the worst observed cycle
// and 7.5x the nominal one. Do not shorten it without measuring the keepalive
// interval the actual control loop achieves under load -- a watchdog that trips
// on a slow cycle converts a working run into a latched hold.

`timescale 1ns/1ps

module host_watchdog #(
    parameter CLK_HZ = 24_000_000,
    // Milliseconds without a keepalive before the joints are held.
    parameter integer TIMEOUT_MS = 500
) (
    input  wire clk,
    input  wire rst,
    // One-cycle pulse, from host_iface, per valid keepalive frame received.
    input  wire keepalive,
    // One-cycle pulse: the host is shutting down deliberately. Returns this
    // module to its disarmed power-on state. Ignored once expired.
    input  wire disarm,
    // Active-HIGH level. Latches on expiry and clears only on reset.
    output wire expired,
    // High once the host has armed the watchdog. For an LED or a probe: it is
    // the difference between "backstop present" and "backstop not yet asked
    // for", which is otherwise invisible at the bench.
    output wire armed
);

    localparam integer TIMEOUT_CYC = (CLK_HZ / 1000) * TIMEOUT_MS;
    localparam integer CW = $clog2(TIMEOUT_CYC + 1);
    // Sized copy, so the load is unambiguous and needs no truncation warning.
    // Same reasoning as LOCKOUT_LOAD in reflex_ctrl.
    localparam [CW-1:0] TIMEOUT_LOAD = TIMEOUT_CYC;

    reg [CW-1:0] cnt;
    reg armed_r;
    reg expired_r;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            cnt       <= {CW{1'b0}};
            armed_r   <= 1'b0;
            expired_r <= 1'b0;
        end else if (disarm && !expired_r) begin
            // Deliberate shutdown. Back to the power-on state, where nothing
            // can fire. Refused once expired: see the disarm note above.
            armed_r <= 1'b0;
            cnt     <= {CW{1'b0}};
        end else if (keepalive) begin
            // A keepalive both arms the watchdog and reloads it. It does NOT
            // clear expired_r: see the "once expired it stays expired" note.
            armed_r <= 1'b1;
            cnt     <= TIMEOUT_LOAD;
        end else if (armed_r && !expired_r) begin
            if (cnt == {CW{1'b0}}) expired_r <= 1'b1;
            else                   cnt <= cnt - 1'b1;
        end
    end

    assign expired = expired_r;
    assign armed   = armed_r;

endmodule
