# Architecture

The host computer generates an action chunk, a short sequence of joint targets. A separate chip can change which command reaches the motors while the sequence is in progress. [Read the plain-language overview](project.md)

## How the two cameras and arms connect

```mermaid
flowchart LR
    A[Dock-camera image, joint state and instruction] --> B[Host SmolVLA policy]
    B --> C[Screen and retime joint goals]
    P[Programmed ball-pass sequence] --> C
    C --> D[FPGA command arbiter]
    E[FPGA camera] --> F[Streaming dark-component tracker]
    F --> G[Completed-frame marker decoder]
    G --> D
    D --> H[Servo bus for lead arm]
    D --> I[Servo bus for follower arm]
```

The prototype uses a Lattice CrossLink-NX LIFCL-40 FPGA. The computer sends task targets over UART, a serial link. The FPGA uses one SCS serial bus per arm. In the learned book trial, the FPGA also maps the lead arm's targets to the follower using copy or mirror rules. The live controller uses calibrated joint offsets. The Python mapping example uses the MuJoCo joint convention. [FPGA follower mapping](../fpga/rtl/reflex/arm_fanout.v) · [Python example](project.md#try-the-copy-and-mirror-mapping)

The tracker summarizes compact dark regions as pixels arrive. The decoder samples each candidate's quiet zones, border and nine interior cells after frame completion. It checks exact patterns across rotations and prioritizes PAUSE when both commands are present. The frame store packs three six-bit grayscale samples per word. See the [tracker](../fpga/rtl/detector/marker_run_tracker_qvga.v), [decoder](../fpga/rtl/detector/symbol_stream_qvga.v) and [printed vocabulary](../pipeline/pause_avoid_codes.py).

When PAUSE qualifies, the arbiter takes bus ownership, reads current joint positions and writes hold goals. The replay fixture tests that scheduled goals stop reaching the simulated servos and that the hold persists after the replay marker falls. The RTL simulation also tests recovery after sustained clear and a guarded resume. See the [FPGA guide](../fpga/README.md).

## Marker vocabulary

![PAUSE and AVOID five-by-five marker patterns with black borders and white quiet zones](figures/pause-avoid-patterns.svg)

The command is encoded in the nine interior cells. On the printed signs, the word helps the operator identify the marker. The diagram shows the cell layout without a print scale. The Python evaluator can generate synthetic test images with word cutouts.

## How the ball pass is protected

The receiving gripper closes before the passing gripper opens. During the protected approach, grip transfer and separation phases, the controller preserves the sequence so an early route change does not pull the grippers out of alignment. AVOID applies the selected preset once the arms have separated. PAUSE can wait for a grip exchange to finish before applying the hold.

| What the FPGA camera sees | What the programmed controller does |
| --- | --- |
| No sign | Follow the centre route. |
| AVOID card low in the camera image | Select the preset **40 mm above** the centre route. |
| AVOID card high in the camera image | Select the preset **20 mm below** the centre route. |
| PAUSE | Hold the body joints and preserve the gripper targets. Resume after about three seconds with no fresh PAUSE detection, subject to the controller’s recovery checks. |

The offsets are programmed height settings. The clip of the real rig demonstrates motion and recovery. [Simulated sign walkthrough](demos.md#pause-and-avoid-in-simulation) · [Physical PAUSE recovery](demos.md#fpga-pause-recovery-on-the-physical-rig) · [Command timing and recognition results](results.md)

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

## Project components and upstream foundations

The project assembled and calibrated the rig and built its MuJoCo bench around the upstream XLeRobot model. It added gripper steering, synchronized recording, policy fine-tuning and separate follower training using LeRobot and pretrained models. On the board, it reused Lattice’s camera path and implemented the printed-sign logic, the Verilog SCS position reads and writes, and the controller that selects the next command. [Upstream projects and research](resources.md) · [FPGA source and fixtures](../fpga/README.md)
