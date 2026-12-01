# Reproduce the published results

Use the original trace files for exact command checks and the archived summaries for the camera and policy timing calculations. All commands run without motor or camera access. The [results page](results.md) describes the experimental conditions.

| Question | Start here | Expected result |
| --- | --- | --- |
| When did Bus B first get a changed hold target after a live camera detection? | [Live-camera replay](#live-camera-replay) | 0.345 ms |
| How long did the digital path take after the stored frame completed? | [Stored-frame replay](#stored-frame-replay) | 0.403 ms median and 0.485 ms maximum across nine PAUSE trials |
| How often did a new detector result arrive? | [Camera cadence](#camera-cadence) | 110.035 results/s |
| How long did the host need for a four-action chunk on a saved observation? | [Host timings](#host-timings) | 333.57 ms median policy processing across 30 warmed calls |

## Live-camera replay

```sh
python scripts/analyze_pause_replay.py evidence/crosslink_pause/digital.csv --check evidence/crosslink_pause/verified_result.json
```

The first PAUSE decision is at 1.09759575 s and the first changed hold write starts at 1.09794075 s on the same capture clock. Subtract these timestamps and multiply by 1,000 to get 0.345 ms. The verifier also checks that the scheduled command prefix is valid and that there are zero Bus B edges during the recorded 1.799754 s after replay. [Capture channels](../evidence/README.md#crosslink-nx-pause-capture) · [Timing figure](results.md#crosslink-nx-isolated-command-replay)

## Stored-frame replay

```sh
python scripts/analyze_digital_pause.py
```

The [12 trial folders](../evidence/crosslink_digital_pause/) pair the original analyser CSVs with FPGA status captured after replay. Trial [07-middle](../evidence/crosslink_digital_pause/07-middle/) is a worked example. In its status file, `decode_cycles - frame_end_cycles` is 1,397 FPGA cycles at 24 MHz, or 0.058208 ms. The analyser adds 0.345125 ms from decision to the first changed write, giving 0.403333 ms for that trial. The verifier repeats the calculation across the nine PAUSE trials and checks the three clear controls, the five read/write holds and the full 80-write resume ramp. [Per-trial measurements](../evidence/crosslink_digital_pause/summary.json)

The two replays use simulated servo replies. A stored-frame counter starts after the image is available, and the live-camera trace starts at the detector output. The tests leave optical onset and mechanical stopping time unmeasured.

## Camera cadence

The [camera rate audit](../evidence/crosslink_rate.json) records 218,112 FPGA clock cycles per frame at 24 MHz. Divide 24,000,000 by 218,112 to get 110.035 results per second, or 9.088 ms between results. The sensor and detector counters each advanced by 1,050 in the same window. The [held-sign results](results.md#crosslink-nx-live-camera) report recognition counts separately for each sign.

## Host timings

To recompute the two headline medians, open [vla_trials.csv](../evidence/vla_trials.csv) in a spreadsheet or run the following from a Python session started in the repository root.

```python
import csv
from statistics import median

with open("evidence/vla_trials.csv", newline="", encoding="utf-8") as source:
    trials = list(csv.DictReader(source))

processing = [float(row["vla_processing_ms"]) for row in trials]
plan_ready = [
    float(row["saved_input_to_plan_ready_ms"])
    for row in trials
    if row["status"] == "complete"
]
print(f"Policy processing ({len(processing)} calls): {median(processing):.2f} ms")
print(f"Saved input to plan ready ({len(plan_ready)} traces): {median(plan_ready):.2f} ms")
```

Expect 333.57 ms for policy processing and 351.03 ms for saved input to plan ready. Two virtual dispatches exited early after the deadline and are outside the complete-trace median. The [timing summary](../evidence/vla_profile.json) has the p95 and maximum. The results describe a saved input and a software command sink. [Host profile conditions](results.md#host-smolvla-profile)
