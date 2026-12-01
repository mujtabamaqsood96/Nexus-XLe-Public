# Evidence files

## CrossLink-NX PAUSE capture

[`digital.csv`](crosslink_pause/digital.csv) is the original 8 MS/s digital edge export from the isolated bench capture on 9 November 2026. The CSV lists signal levels at transition times in seconds. The replay marker rises at zero.

| CSV channel | Signal |
| --- | --- |
| Channel 0 | PAUSE decision pulse |
| Channel 1 | Simulated servo bus B transmit, 1 Mbaud UART |
| Channel 2 | Active replay marker |

[`replay_goals.json`](crosslink_pause/replay_goals.json) contains the retimed saved goals, bus IDs and simulated present positions used to verify packet payloads. [`verified_result.json`](crosslink_pause/verified_result.json) records the trace-only checks from the original capture audit. The verifier recomputes the trace SHA-256 and the command and timing fields. Run it using the [README commands](../README.md#verify-the-recorded-pause-replays).

### Regenerate the timing figure

The optional plot script uses Matplotlib. The included SVG was generated with Matplotlib 3.11.0. From the repository root, use a Python environment with Matplotlib installed and run the following.

```sh
python scripts/plot_pause_replay.py evidence/crosslink_pause/digital.csv build/pause-replay-timing.svg
```

## CrossLink-NX digital-frame PAUSE benchmark

The [digital-frame archive](crosslink_digital_pause/) contains twelve numbered trial folders from 19 November 2026 and an [aggregate summary](crosslink_digital_pause/summary.json). Each folder contains the original 8 MS/s CSV with the same channel assignments as the live-camera capture and the FPGA status sampled after the trial. That status includes the first completed-frame and decision cycle counters. The verifier recomputes UART checksums and command counts, tests for a quiet held interval and the guarded resume sequence, and checks the per-trial measurements and aggregate against the saved summary.

```sh
python scripts/analyze_digital_pause.py
```

## Camera rate and host timings

- [`crosslink_rate.json`](crosslink_rate.json) preserves the 7 November 2026 hardware audit of the correlated camera and detector counters. The raw device capture is outside this snapshot.
- [`vla_profile.json`](vla_profile.json) preserves the 10 November 2026 timing aggregates. The p95 uses nearest rank.
- [`vla_trials.csv`](vla_trials.csv) extracts timing and completion fields for all 30 attempts. Filter `status` to `complete` for the published saved-input-to-plan-ready median. All 30 attempts contribute to the warmed VLA processing median.

For experimental conditions and timing boundaries, see [results](../docs/results.md).
