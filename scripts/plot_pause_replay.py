"""Plot the verified isolated PAUSE capture for reports and presentations."""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from _serial_trace import decode_stream, group
from analyze_pause_replay import analyse, command, read_trace, rising


def waveform(ax, trace, start, end, origin, offset, color):
    edges = [t for t in trace.edges() if start < t < end]
    times = [start, *edges, end]
    ax.step([(t - origin) * 1000 for t in times],
            [offset + 0.42 * trace.level(t) for t in times], where="post", color=color, lw=1.4)


def plot(csv, output):
    verified = analyse(csv)
    pause, bus, replay = read_trace(csv, (0, 1, 2))
    start = verified["replay_start_s"]
    end = verified["replay_end_s"]
    detect = verified["pause_s"]
    read = verified["first_read_s"]
    write = verified["first_changed_write_s"]
    packets = [command(p) for p in group(decode_stream(bus, 1_000_000)) if p[0][0] >= start]
    packet_goals = [p[0] - start for p in packets if p[0] < read]
    packet_hold = [p[0] - start for p in packets if p[0] >= read]
    pause_events = [t - start for t in rising(pause) if t >= start]
    assert len(packet_goals) == verified["prestop_bus_b_goals"]
    assert len(packet_hold) == 2 * verified["observed_bus_b_holds"]

    goal_color, hold_color, pause_color = "#23619e", "#993d12", "#117568"
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "svg.hashsalt": "nexus-pause"})
    fig, (overview, zoom) = plt.subplots(2, figsize=(10.8, 6.6), layout="constrained")
    fig.suptitle("PAUSE interrupts the saved command replay", fontsize=18, fontweight="bold")

    duration = verified["capture_from_replay_start_s"]
    overview.axvspan(end - start, duration, color="#edf4f8", zorder=0)
    overview.hlines(3, 0, replay.falling()[0] - start, color="#364453", lw=4)
    overview.vlines(pause_events, 1.78, 2.22, color=pause_color, lw=0.6)
    overview.vlines(packet_goals, 0.78, 1.22, color=goal_color, lw=0.7)
    overview.vlines(packet_hold, -0.22, 0.22, color=hold_color, lw=1.1)
    overview.axvline(detect - start, color=pause_color, ls="--", lw=1)
    overview.text(1.2, 0.98, f"{len(packet_goals)} forwarded · {verified['goals_suppressed']} suppressed",
                  va="center", color=goal_color)
    overview.text((end - start + duration) / 2, 0.48,
                  f"No bus B edges for {duration - (end - start):.3f} s", ha="center", va="center")
    overview.set(yticks=[0, 1, 2, 3],
                 yticklabels=["Hold READ/WRITE", "Goal WRITE", "PAUSE decisions", "Replay active"],
                 xlim=(-0.03, duration + 0.03), ylim=(-0.55, 3.55), xlabel="Time since replay start (s)")
    overview.set_title("A  ·  Full capture   |   Bus B command starts", loc="left", fontweight="bold")

    waveform(zoom, pause, detect - 0.000015, detect + 0.00048, detect, 1, pause_color)
    waveform(zoom, bus, detect - 0.000015, detect + 0.00048, detect, 0, goal_color)
    latency_ms = verified["detection_to_first_write_ms"]
    zoom.axvline(0, color=pause_color, ls="--", lw=1)
    zoom.axvline((write - detect) * 1000, color=hold_color, ls="--", lw=1)
    zoom.annotate("", xy=(latency_ms, 1.78), xytext=(0, 1.78),
                  arrowprops={"arrowstyle": "<->", "color": "#252d36", "shrinkA": 0, "shrinkB": 0})
    zoom.text(latency_ms / 2, 1.92, f"{latency_ms:.3f} ms", ha="center", fontweight="bold")
    zoom.text(0.045, 0.62, "Position READ", color=goal_color, ha="center")
    zoom.text(0.392, 0.62, "Changed hold WRITE", color=hold_color, ha="center")
    zoom.set(yticks=[0.21, 1.21], yticklabels=["Bus B TX", "PAUSE probe"],
             xlim=(-0.015, 0.48), ylim=(-0.16, 2.16), xlabel="Time since first PAUSE decision (ms)")
    zoom.set_title("B  ·  Takeover detail   |   Raw digital levels", loc="left", fontweight="bold")

    for ax in (overview, zoom):
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.spines["bottom"].set_color("#8190a0")
        ax.tick_params(axis="y", length=0)
        ax.grid(axis="x", color="#dce4eb", linewidth=0.6)
        ax.set_axisbelow(True)
    output.parent.mkdir(parents=True, exist_ok=True)
    metadata = {"Title": "PAUSE interrupts the saved command replay"}
    if output.suffix.lower() == ".svg":
        metadata["Date"] = None
    fig.savefig(output, dpi=180, facecolor="white", metadata=metadata)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    plot(args.csv, args.output)
