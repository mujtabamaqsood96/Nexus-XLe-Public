"""Verify an isolated CrossLink PAUSE replay from its Logic 2 digital CSV."""

import argparse
import hashlib
import json
import math
from pathlib import Path

from _serial_trace import Trace, decode_stream, group, load

GOALS = Path(__file__).resolve().parents[1] / "evidence/crosslink_pause/replay_goals.json"


def read_trace(path, channels):
    _, times, cols = load(path)
    if len(times) < 2 or len(cols) != len(times) or not all(map(math.isfinite, times)):
        raise ValueError("Incomplete analyser trace")
    if any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError("Timestamps must increase")
    if any(len(row) <= max(channels) or any(row[c] not in (0, 1) for c in channels) for row in cols):
        raise ValueError("Trace is missing a selected binary channel")
    return [Trace(times, cols, col) for col in channels]


def rising(trace):
    return [t for t, a, b in zip(trace.t[1:], trace.v, trace.v[1:]) if a == 0 and b == 1]


def command(packet):
    data = bytes(b[1] for b in packet)
    if (not all(b[2] for b in packet) or len(data) < 6 or data[:2] != b"\xff\xff"
            or len(data) != data[3] + 4 or sum(data[2:]) % 256 != 255):
        raise ValueError(f"Invalid SCS packet {data.hex()}")
    return packet[0][0], data[2], data[4], data[5:-1], data.hex()


def analyse(path, channels=(0, 1, 2), rate=8_000_000):
    pause, bus, replay = read_trace(path, channels)
    starts, ends = rising(replay), replay.falling()
    if len(starts) != 1 or len(ends) != 1 or abs(ends[0] - starts[0] - 3.3) > .001:
        raise ValueError("Expected one complete 3.3-second replay marker")
    start, end = starts[0], ends[0]
    detected = [t for t in rising(pause) if start <= t < end]
    if not detected or pause.level(start) != 0:
        raise ValueError("PAUSE must first appear during the replay")
    first_pause = detected[0]
    tolerance = 2 / rate
    pulse_end = next((t for t in pause.falling() if t > first_pause), None)
    if pulse_end is None or abs(pulse_end - first_pause - 1e-6) > tolerance:
        raise ValueError("PAUSE probe pulse width differs from the built image")

    bytes_ = decode_stream(bus, 1_000_000)
    all_packets = [command(p) for p in group(bytes_) if p[0][0] >= start]
    packets = [p for p in all_packets if p[0] < end]
    split = next((i for i, p in enumerate(packets) if p[2] == 2), len(packets))
    before, after = packets[:split], packets[split:]
    policy = json.loads(GOALS.read_text(encoding="utf-8"))
    planned = [(servo, 3, bytes([42, word & 255, word >> 8]))
               for frame in policy["goal_counts_per_frame"]
               for servo, word in zip(policy["bridge_ids"][1], frame[1])] * 3
    if (not before or len(before) >= len(planned)
            or [p[1:4] for p in before] != planned[:len(before)]
            or before[-1][0] > first_pause + tolerance):
        raise ValueError("Pre-PAUSE traffic must be a proper prefix of the saved VLA replay")
    expected = []
    for servo in (3, 5, 4, 2, 1):
        count = policy["simulated_present_counts"][1][servo-1]
        expected += [(servo, 2, bytes([56, 2])),
                     (servo, 3, bytes([42, count & 255, count >> 8]))]
    if [p[1:4] for p in after] != expected:
        raise ValueError("Expected the five ordered position READ and hold WRITE pairs without later replay goals")
    if after[0][0] < first_pause - tolerance:
        raise ValueError("The takeover READ precedes the PAUSE pulse")
    first_write = after[1]
    previous_goals = [packet for packet in before if packet[1] == first_write[1]]
    if not previous_goals or previous_goals[-1][3] == first_write[3]:
        raise ValueError("The first hold write must change the previous goal")

    post_pause = [t for t in rising(pause) if t >= end]
    post_edges = [t for t in bus.edges() if t >= end]
    post_packets = [p for p in all_packets if p[0] >= end]
    observed = pause.t[-1] - start
    if (observed < 4.95 or len(post_pause) < 10 or post_pause[0] - end > .25
            or post_pause[-1] - start < 4.85 or post_edges or post_packets):
        raise ValueError("Capture does not show sustained PAUSE and a quiet post-replay bus")
    latency = first_write[0] - first_pause
    if not 0 < latency < .001:
        raise ValueError(f"Detection-to-WRITE latency outside the 1 ms bench gate: {latency}")
    return {
        "scope": "camera-backed PAUSE detection to command with saved VLA replay and internal simulated servos",
        "stop_probe_captured": False,
        "csv_sha256": hashlib.sha256(Path(path).read_bytes()).hexdigest(),
        "sample_rate_hz": rate,
        "channels_pause_bus_replay": list(channels),
        "replay_start_s": start, "replay_end_s": end,
        "prestop_bus_b_goals": len(before),
        "replay_pass_at_detection": int((first_pause - start) / 1.1) + 1,
        "observed_bus_b_holds": len(after) // 2,
        "pause_s": first_pause, "first_read_s": after[0][0],
        "first_changed_write_s": after[1][0],
        "first_changed_write_hex": after[1][4],
        "detection_to_first_write_ms": latency * 1000,
        "status": "pass",
        "capture_from_replay_start_s": observed,
        "post_replay_pause_edges": len(post_pause),
        "latest_pause_from_start_s": post_pause[-1] - start,
        "post_replay_bus_b_edges": len(post_edges),
        "post_replay_bus_b_packets": len(post_packets),
        "goals_suppressed": len(planned) - len(before),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--check", type=Path, help="verify the result against the archived audit")
    args = parser.parse_args()
    result = analyse(args.csv)
    if args.check and result != json.loads(args.check.read_text(encoding="utf-8")):
        parser.exit(1, "Result differs from the archived audit.\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
