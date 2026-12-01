# Nexus-XLe

Nexus-XLe is a robotics research prototype for vision-language-action (VLA) control of two XLeRobot arms. It combines a learned primary-arm policy, copy and mirror coordination, and an FPGA that can intervene while the robot is executing a sequence of commands.

![Physical centre-route ball handover and the corresponding MuJoCo joint replay](docs/media/ball-handover.png)

*The physical arms pass a ball using programmed joint targets. The MuJoCo panels replay measured joint positions and show the ball moving with its logged holder.*

[Watch the handover, PAUSE recovery and MuJoCo bar lift](docs/demos.md)

## Start here

| What you want to do | Guide |
| --- | --- |
| Run a trace check or a Python example | [Quick start](docs/quick-start.md) |
| Learn how the arms, policy and FPGA work together | [Project overview](docs/project.md) · [FPGA architecture](docs/architecture.md) |
| Decode PAUSE and AVOID markers on saved images | [Marker tutorial](docs/marker-tutorial.md) · [Sample inputs](examples/markers/) |
| Recompute the reported timing and find individual trials | [Reproduction guide](docs/reproduce-results.md) |
| Run the Verilog and SystemVerilog testbenches | [FPGA simulation guide](fpga/README.md) |
| Find upstream projects and background reading | [Resources](docs/resources.md) |

## Results at a glance

| Experiment | Result |
| --- | --- |
| MuJoCo follower tracking | All 36 trajectory means below 5 cm, with an overall mean of 1.8 cm |
| CrossLink-NX digital PAUSE replay | 0.403 ms median and 0.485 ms maximum from completed stored frame to first changed hold write, across nine trials |
| CrossLink-NX live-camera PAUSE replay | 0.345 ms from detector decision to first changed hold write in the isolated replay |
| CrossLink-NX held-sign recognition at 110.035 results/s | PAUSE 329/330, AVOID 257/330 against a 297/330 threshold |
| Book localisation on reused real photos | 8.645 to 6.365 px median group-mean box-centre error after adding lighting and colour variation to synthetic training |

The two FPGA timing experiments used simulated servo replies. See the [measurement methods and results](docs/results.md) and the [physical and simulation trial details](docs/project.md#what-the-experiments-showed).

## Verify the recorded PAUSE replays

Run from the repository root with Python 3.10 or later. Both trace checks use the standard library.

```sh
python scripts/analyze_pause_replay.py evidence/crosslink_pause/digital.csv --check evidence/crosslink_pause/verified_result.json
python scripts/analyze_digital_pause.py
```

The live-camera trace yields 132 forwarded goals, 264 suppressed goals and a 0.345 ms decision-to-write interval. The digital-frame auditor verifies all 12 trials, including the three clear controls and the full guarded resume ramp in each of the nine PAUSE trials. See the [evidence guide](evidence/README.md).

## Repository guide

| Path | Contents |
| --- | --- |
| [`docs/`](docs/) | Setup, tutorials, results and resources |
| [`examples/`](examples/) | Copy and mirror mapping example and synthetic marker inputs |
| [`fpga/`](fpga/README.md) | Streaming marker detector, command arbiter and offline RTL fixtures |
| [`pipeline/`](pipeline/) | Joint mapping and printed-marker Python reference |
| [`scripts/`](scripts/) | Logic-analyser verification and synthetic marker evaluation |
| [`tests/`](tests/) | Python detector and evaluator regression tests |
| [`evidence/`](evidence/README.md) | Logic-analyser traces, replay goals, camera rate audit and VLA timing data |

The examples and trace checks run entirely offline. Recreating the full training or hardware setup requires the original datasets, checkpoints, board integration and calibration.

The [GitHub Actions workflow](.github/workflows/checks.yml) runs the Python tests, marker examples and trace verifiers on Windows and Linux. Questa simulation uses the [FPGA guide](fpga/README.md).

## Credits and reuse

Nexus-XLe builds on XLeRobot, MuJoCo and SmolVLA. [Upstream projects and references](docs/resources.md)

Use the [citation file](CITATION.cff) to reference this repository. For feedback and reuse inquiries, see [Contributing](CONTRIBUTING.md).
