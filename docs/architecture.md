# Architecture

The host generates commands at chunk boundaries. The FPGA evaluates incoming camera frames and can intervene while a chunk is already in progress.

```mermaid
flowchart LR
    A[Image, joint state and instruction] --> B[Host SmolVLA policy]
    B --> C[Screen and retime joint goals]
    C --> D[FPGA command arbiter]
    E[FPGA camera] --> F[Streaming dark-component tracker]
    F --> G[Completed-frame marker decoder]
    G --> D
    D --> H[Servo command buses]
```

The tracker summarizes compact dark regions as pixels arrive. The decoder samples each candidate's quiet zones, border and nine interior cells after frame completion. It checks exact patterns across rotations and prioritizes PAUSE when both commands are present. The frame store packs three six-bit grayscale samples per word. See the [tracker](../fpga/rtl/detector/marker_run_tracker_qvga.v), [decoder](../fpga/rtl/detector/symbol_stream_qvga.v) and [printed vocabulary](../pipeline/pause_avoid_codes.py).

When PAUSE qualifies, the arbiter takes bus ownership, reads current joint positions and writes hold goals. The replay fixture tests that scheduled goals stop reaching the simulated servos and that the hold persists after the replay marker falls. The RTL simulation also tests recovery after sustained clear and a guarded resume. See the [FPGA guide](../fpga/README.md).

## Marker vocabulary

![PAUSE and AVOID five-by-five marker patterns with black borders and white quiet zones](figures/pause-avoid-patterns.svg)

The command is encoded in the nine interior cells. On the printed signs, the word helps the operator identify the marker. The diagram shows the cell layout without a print scale. The Python evaluator can generate synthetic test images with word cutouts.

## Experiment paths

| Path | Input | Output and purpose |
| --- | --- | --- |
| Host policy profile | One fixed saved image, paired joint state and prompt | Four-action prediction, screened plan and virtual dispatch timing |
| CrossLink-NX high-rate trial | Live 640 × 240 RAW8 camera raster, sampled to 320 × 240 | Correlated fresh camera and detector counters |
| CrossLink-NX replay | Live FPGA-camera PAUSE and saved, retimed VLA goals | On-chip simulated servo traffic observed by the logic analyser |
| CrossLink-NX digital-frame benchmark | One stored PAUSE image injected at three replay phases, plus clear controls | FPGA frame-to-decision and analyser decision-to-write intervals with simulated servo replies |
| CertusPro-NX test | Three saved 320 × 240 frames | Detector identity, metadata and cycle-count checks, with D64 showing the aggregate result |
| RTL replay test | Synthetic detector decisions and frozen replay ROM | Clear control, PAUSE takeover, missed detections and guarded resume in simulation |

The broader project studied bimanual language-conditioned manipulation in MuJoCo and used attended scripted hardware trials to characterize arm motion. The included replay isolates the FPGA command path from robot mechanics. The [results](results.md) describe the measurement endpoints for each path.
