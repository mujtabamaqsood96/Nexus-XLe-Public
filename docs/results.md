# Experiment results

## CrossLink-NX digital-frame PAUSE benchmark

On 19 November 2026 the FPGA replayed the same 3.3 s command sequence in 12 trials. Three clear controls forwarded all 396 scheduled bus B goals each. Nine PAUSE trials used the same stored grayscale image, with three trials at each of the early, middle and late replay phases. Each PAUSE trial produced five hold writes and 80 guarded resume writes. Bus B remained quiet for at least 1.701 s while PAUSE detections continued after replay.

The FPGA counted 1,397 cycles at 24 MHz from completion of the stored frame to the detector decision. An 8 MS/s logic analyser measured from the decision pulse to the first changed bus B hold write. The reported total adds these intervals for each trial.

| Interval | Trials | Median | Maximum |
| --- | ---: | ---: | ---: |
| Completed stored frame to PAUSE decision | 9 | 0.058 ms | 0.058 ms |
| PAUSE decision to first changed hold write | 9 | 0.345 ms | 0.427 ms |
| Completed stored frame to first changed hold write | 9 | **0.403 ms** | **0.485 ms** |

Servo replies were simulated inside the FPGA. Camera exposure, optical sign onset and physical stopping remain unmeasured. The [trial archive](../evidence/crosslink_digital_pause/) includes the captured traces, FPGA status and [summary](../evidence/crosslink_digital_pause/summary.json). Reproduce the result with the [digital-frame verifier](../scripts/analyze_digital_pause.py).

## CrossLink-NX live camera

The high-rate configuration used a 640 × 240 RAW8 sensor output and alternate columns for 320 × 240 grayscale detection. The 24 MHz timing counters measured 218,112 cycles per frame, equivalent to **9.088 ms** or **110.035 fresh results/s**. In the matched measurement window, the sensor, CSI frame start and end, valid raster and detector counters each advanced 1,050 times. See the [frame-rate audit](../evidence/crosslink_rate.json).

| Steady recognition trial | PAUSE | AVOID |
| --- | ---: | ---: |
| 58.74 frames/s | 176/176 (100%) | 166/176 (94.3%) |
| 110.035 frames/s | 329/330 (99.7%) | 257/330 (77.9%) |

At 110.035 frames/s each sign was held still for about three seconds. PAUSE passed the 90% target (297/330) and AVOID fell short. Uneven lighting across AVOID's four separate white patches is one possible explanation. The slower trial used a different alignment, so the effect of lighting was not isolated. Both markers passed in that slower trial.

The earlier Lattice-based Human Counting setup produced about 30 results/s. The later sign setup used a smaller sensor raster, shorter frame gaps and a rule-based decoder. The figures describe different tasks and camera configurations. A rate of 120 frames/s remained a design target. [Lattice reference design](https://www.latticesemi.com/Products/DesignSoftwareAndIP/IntellectualProperty/ReferenceDesigns/ReferenceDesign03/ObjectCounting)

## CrossLink-NX isolated command replay

The FPGA replayed a saved, screened VLA chunk three times at a 50 ms command cadence. The live FPGA camera supplied PAUSE. An 8 MS/s logic analyser captured the PAUSE pulse, simulated bus B traffic and the replay marker on a shared clock. The actuator interfaces were disconnected during capture.

![CrossLink logic-analyser trace with bus B goals ending at the PAUSE decision, a 0.345 ms zoom to the changed hold write, and 1.800 s of bus silence after replay](figures/pause-replay-timing.svg)

The top panel plots event timestamps. Each cluster of goal writes corresponds to one replay frame. The lower panel plots raw digital levels around the first PAUSE decision. [Source and regeneration command](../evidence/README.md#regenerate-the-timing-figure)

| Event or check | Result |
| --- | ---: |
| First PAUSE decision after replay start | 1.09759575 s |
| First changed hold write after replay start | 1.09794075 s |
| Decision to changed write | **0.345 ms** |
| Forwarded / suppressed bus B goals | 132 / 264 |
| PAUSE decisions after replay ended | 198 |
| Bus B edges after replay ended | 0 over 1.799754 s |

The start event is the detector decision. An optical appearance timestamp and a physical motor response were outside this measurement. The [raw trace](../evidence/crosslink_pause/digital.csv) and [verifier](../scripts/analyze_pause_replay.py) are included.

## CertusPro-NX saved frames

The board checked identities, metadata and exact cycle counts for three saved grayscale frames, repeated three times. The D64 pass pattern indicated all nine records matched. The times use the nominal 25 MHz replay clock and begin at frame completion. The USB UART was silent during the bench test. The fixture used saved images with no camera input.

| Frame | Cycles to result | Time at 25 MHz |
| --- | ---: | ---: |
| Clear | 14 | 0.56 µs |
| PAUSE | 1,396 | 55.84 µs |
| AVOID | 1,022 | 40.88 µs |

## Host SmolVLA profile

The profile used CUDA FP16 on an RTX 5060 Laptop GPU with eight Torch CPU threads. Each of 30 warmed calls used the same saved observation, state and prompt. Each call generated a 4 × 12 action array and passed screening. The plans had 22 frames at nominal 50 ms spacing and a scheduled horizon of 1.10 s.

| Interval | Samples | Median |
| --- | ---: | ---: |
| Observation packing through CPU-visible action array | 30 | 333.57 ms |
| Command preparation and screening | 30 | 16.03 ms |
| Saved input handoff to screened plan ready | 28 complete traces | 351.03 ms |

Two virtual dispatches ended early when a sleep call received a negative wait after the deadline elapsed. Their inference and planning results are included in the 30-call counts. The timing summary and per-attempt fields are available as [JSON](../evidence/vla_profile.json) and [CSV](../evidence/vla_trials.csv). Fresh camera acquisition and motor dispatch were outside this profile.
