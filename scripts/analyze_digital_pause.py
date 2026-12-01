"""Verify the archived CrossLink-NX digital-frame PAUSE benchmark."""

import hashlib
import json
from pathlib import Path
from statistics import median

from _serial_trace import decode_stream, group
from analyze_pause_replay import GOALS, command, read_trace, rising

RATE = 8_000_000
FPGA_CLOCK_HZ = 24_000_000
FRAME_CYCLES = 218_112
CHANNELS = [0, 1, 2]
IDS = (3, 5, 4, 2, 1)
SLOT_SECONDS = 1.1
REPLAY_SECONDS = 3.3
MIN_OBSERVATION_SECONDS = 9.0
MIN_HELD_TAIL_SECONDS = 1.0
TOLERANCE = 2 / RATE
PHASES = ("early", "middle", "late")
EVIDENCE = Path(__file__).resolve().parents[1] / "evidence/crosslink_digital_pause"
GOALS_SHA = "7e41c3d58467e2ba53744dcc418325f791b13445f1d8ac0251f675a9dfa95814"


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def goal(servo, word):
    return servo, 3, bytes([42, word & 255, word >> 8])


def expected_goals():
    if sha(GOALS) != GOALS_SHA:
        raise ValueError("Saved-goal evidence hash changed")
    policy = json.loads(GOALS.read_text(encoding="utf-8"))
    planned = [goal(servo, word) for frame in policy["goal_counts_per_frame"]
               for servo, word in zip(policy["bridge_ids"][1], frame[1])] * 3
    positions = {servo: policy["simulated_present_counts"][1][servo - 1] for servo in IDS}
    return planned, positions


def analyse(path, condition):
    """Return measurements even when valid packets fail the experimental checks."""
    if condition not in ("clear", *PHASES):
        raise ValueError(f"Unknown condition {condition!r}")
    with Path(path).open(encoding="utf-8-sig") as file:
        header = [x.strip() for x in file.readline().split(",")]
    if header[:4] != ["Time [s]", "Channel 0", "Channel 1", "Channel 2"]:
        raise ValueError("Expected Logic 2 digital CSV with CH0, CH1 and CH2 in order")
    pause, bus, replay = read_trace(path, CHANNELS)
    starts, ends = rising(replay), replay.falling()
    initial_fall = None
    if len(starts) == 1 and len(ends) == 2 and ends[0] < starts[0]:
        # A capture that starts high may have a single falling edge as acquisition settles.
        # Only accept it near the recording start, followed by an independently visible idle prefix.
        if replay.v[0] == 1 and ends[0] - replay.t[0] <= .001 and starts[0] - ends[0] >= .2:
            initial_fall, ends = ends[0], ends[1:]
    if len(starts) != 1 or len(ends) != 1 or abs(ends[0] - starts[0] - REPLAY_SECONDS) > .001:
        raise ValueError("Expected one 3.3 s replay-active pulse. Check CH2 and one-shot launch.")
    start, end = starts[0], ends[0]
    planned, positions = expected_goals()
    packets = [command(p) for p in group(decode_stream(bus, 1_000_000))]
    replay_packets = [p for p in packets if start <= p[0] < end]
    tail = [p for p in packets if p[0] >= end]
    bus_edges = bus.edges()
    pre_pulses = [t for t in rising(pause) if t < start]
    all_pulses = [t for t in rising(pause) if t >= start]
    active_pulses = [t for t in all_pulses if t < end]
    post_pulses = [t for t in all_pulses if t >= end]
    problems = []
    idle_start = replay.t[0] if initial_fall is None else initial_fall
    if start - idle_start < .2 or pause.level(start) or pre_pulses:
        problems.append("No verified idle prefix with PAUSE covered")
    if any(t < start for t in bus_edges):
        problems.append("Unexpected bus activity before replay")
    if pause.t[-1] - start < MIN_OBSERVATION_SECONDS:
        problems.append(f"Capture ends before the {MIN_OBSERVATION_SECONDS:g} s observation window")
    split = next((i for i, p in enumerate(replay_packets) if p[2] == 2), len(replay_packets))
    prefix = replay_packets[:split]
    holds = replay_packets[split:]
    prefix_exact = [p[1:4] for p in prefix] == planned[:len(prefix)]
    if not prefix_exact:
        problems.append("Nominal bus B traffic differs from the saved replay prefix")
    result = {
        "condition": condition, "csv_sha256": sha(path),
        "replay_start_s": start, "replay_end_s": end,
        "replay_initial_fall_s": initial_fall, "replay_idle_prefix_s": start - idle_start,
        "seconds_after_replay": pause.t[-1] - end,
        "scheduled_goals": len(planned), "forwarded_goals": len(prefix) if prefix_exact else None,
        "suppressed_goals": None, "hold_writes": None, "resume_writes": 0 if not tail else None,
        "post_replay_packets": len(tail),
        "pause_detections_during_replay": len(active_pulses),
        "pause_detections_after_replay": len(post_pulses),
        "first_pause_s": all_pulses[0] if all_pulses else None,
        "first_hold_write_s": None, "decision_since_replay_ms": None, "decision_to_write_ms": None,
        "observed_phase": None, "held_tail_s": None, "last_pause_s": all_pulses[-1] if all_pulses else None,
        "first_resume_write_s": None, "last_pause_to_resume_ms": None,
    }
    if condition == "clear":
        if len(prefix) != len(planned) or holds or any(t >= end for t in bus_edges):
            problems.append("Clear control did not forward all 396 goals with zero hold or tail traffic")
        if all_pulses:
            problems.append("PAUSE detected in a clear control")
        result["suppressed_goals"] = 0 if prefix_exact and len(prefix) == len(planned) else None
    elif not active_pulses:
        problems.append("No PAUSE detection during replay")
    else:
        evaluate_hold(result, problems, condition, active_pulses[0], post_pulses, pause, bus_edges,
                      prefix, holds, tail, planned, positions)
    result["problems"] = problems
    result["status"] = "pass" if not problems else "review"
    return result


def evaluate_hold(result, problems, condition, detected, post_pulses, pause, bus_edges,
                  prefix, holds, tail, planned, positions):
    start, end = result["replay_start_s"], result["replay_end_s"]
    phase = PHASES[min(int((detected - start) / SLOT_SECONDS), len(PHASES) - 1)]
    result["observed_phase"] = phase
    result["decision_since_replay_ms"] = (detected - start) * 1000
    if phase != condition:
        problems.append(f"First detected cue fell in {phase}, scheduled {condition}")
    pulse_end = next((t for t in pause.falling() if t > detected), None)
    if pulse_end is None or abs(pulse_end - detected - 1e-6) > TOLERANCE:
        problems.append("PAUSE pulse width differs from the pinned image")
    expected = []
    for servo in IDS:
        expected.extend(((servo, 2, bytes([56, 2])), goal(servo, positions[servo])))
    if [p[1:4] for p in holds] != expected or not 0 < len(prefix) < len(planned):
        problems.append("Expected a saved-goal prefix then all five ordered read/hold pairs")
        return
    if prefix[-1][0] > detected + TOLERANCE or holds[0][0] < detected - TOLERANCE:
        problems.append("Goal or takeover timing is inconsistent with the PAUSE edge")
    last = {servo: int.from_bytes(data[1:], "little") for _, servo, _, data, _ in prefix}
    result["hold_writes"] = len(IDS)
    if result["forwarded_goals"] is not None:
        result["suppressed_goals"] = len(planned) - len(prefix)
    latency = (holds[1][0] - detected) * 1000
    result["first_hold_write_s"] = holds[1][0]
    result["decision_to_write_ms"] = latency
    if not 0 < latency < 1 or last.get(IDS[0]) in (None, positions[IDS[0]]):
        problems.append("First hold did not change the goal within the 1 ms bench gate")
    if not post_pulses:
        problems.append("No observed PAUSE after replay end")
        return
    result["held_tail_s"] = post_pulses[-1] - end
    if result["held_tail_s"] < MIN_HELD_TAIL_SECONDS or any(
        b - a > .25 for a, b in zip([end, *post_pulses], post_pulses)
    ):
        problems.append("PAUSE did not persist across a continuous one-second tail")
    if any(end <= t <= post_pulses[-1] for t in bus_edges):
        problems.append("Bus B transmitted while PAUSE detections continued after replay")
    if tail:
        result["first_resume_write_s"] = tail[0][0]
        result["last_pause_to_resume_ms"] = (tail[0][0] - post_pulses[-1]) * 1000
    if any(servo not in last for servo in IDS):
        problems.append("Missing last nominal target for a resumed servo")
        return
    expected_resume = [
        goal(servo, last[servo] if step == 16 else
             positions[servo] + step * ((last[servo] - positions[servo]) >> 4))
        for step in range(1, 17) for servo in IDS
    ]
    if [p[1:4] for p in tail] != expected_resume:
        problems.append("Did not observe the full 80-write guarded resume ramp")
    else:
        result["resume_writes"] = len(tail)
    if tail and result["last_pause_to_resume_ms"] < 3300:
        problems.append("Resume started sooner than the expected clear dwell and guard")


def frame_to_decision_ms(status, condition):
    if not status["started"] or status["replay_active"]:
        raise ValueError("FPGA status does not describe a completed replay")
    if condition == "clear":
        if status["frame_seen"] or status["decode_seen"] or status["pauses"]:
            raise ValueError("Unexpected PAUSE in the digital clear control")
        return None

    cycles = status["decode_cycles"] - status["frame_end_cycles"]
    if not status["frame_seen"] or not status["decode_seen"] or not 0 < cycles < FRAME_CYCLES:
        raise ValueError("Missing completed-frame and decision timestamps")
    return cycles * 1000 / FPGA_CLOCK_HZ


def main():
    summary = json.loads((EVIDENCE / "summary.json").read_text(encoding="utf-8"))
    trials = summary["attempts"]
    conditions = [trial["condition"] for trial in trials]
    if len(trials) != 12 or any(conditions.count(mode) != 3 for mode in ("clear", *PHASES)):
        raise ValueError("Expected three clear controls and three trials at each PAUSE phase")

    measured = []
    for index, expected in enumerate(trials, 1):
        condition = expected["condition"]
        directory = EVIDENCE / f"{index:02d}-{condition}"
        result = analyse(directory / "digital.csv", condition)
        status = json.loads((directory / "status_after.json").read_text(encoding="utf-8"))
        decode_time = frame_to_decision_ms(status, condition)
        write_time = result["decision_to_write_ms"]
        result["frame_boundary_to_pause_ms"] = decode_time
        result["frame_boundary_to_first_hold_write_ms"] = (
            decode_time + write_time if decode_time is not None and write_time is not None else None
        )
        if result != expected or result["status"] != "pass":
            raise ValueError(f"{directory.name} differs from the archived passing result")
        measured.append(result)

    for field, expected in summary["measurements"].items():
        values = [trial[field] for trial in measured if trial[field] is not None]
        if dict(n=len(values), min=min(values), median=median(values), max=max(values)) != expected:
            raise ValueError(f"Aggregate for {field} differs from the archived result")

    total = summary["measurements"]["frame_boundary_to_first_hold_write_ms"]
    print("Verified 12 trials: 3 clear and 9 PAUSE.")
    print(f"Frame completion to first changed hold write: {total['median']:.3f} ms median, "
          f"{total['max']:.3f} ms maximum.")


if __name__ == "__main__":
    main()
