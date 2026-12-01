# Nexus-XLe

Nexus-XLe is a Universiti Teknologi PETRONAS final-year project on vision-language-action (VLA) control for two XLeRobot arms. It combines a learned primary-arm policy, copy and mirror coordination, and an FPGA that can intervene while the robot is executing a sequence of commands.

![Physical centre-route ball handover and the corresponding MuJoCo joint replay](docs/media/ball-handover.png)

*The physical arms pass a ball using programmed joint targets. The MuJoCo panels replay measured joint positions and show the ball moving with its logged holder.*

The [project overview](docs/project.md) covers the learned follower, physical trials and book-localisation experiments. This snapshot provides a runnable copy and mirror example, the streaming PAUSE/AVOID detector, command arbitration RTL, an isolated replay fixture and recorded bench evidence. The [FPGA architecture](docs/architecture.md) explains how the modules work together.

## Results at a glance

| Experiment | Result |
| --- | --- |
| MuJoCo follower tracking | All 36 trajectory means below 5 cm, with an overall mean of 1.8 cm |
| CrossLink-NX digital PAUSE replay | 0.403 ms median and 0.485 ms maximum from completed stored frame to first changed hold write, across nine trials |
| CrossLink-NX live-camera PAUSE replay | 0.345 ms from detector decision to first changed hold write in the isolated replay |
| CrossLink-NX held-sign recognition at 110.035 results/s | PAUSE 329/330, AVOID 257/330 against a 297/330 threshold |
| Book localisation on reused real photos | 8.645 to 6.365 px median group-mean box-centre error after adding lighting and colour variation to synthetic training |

The two FPGA timing experiments used simulated servo replies. See the [measurement methods and results](docs/results.md) and the [physical and simulation trial details](docs/project.md#what-the-experiments-showed).

## Run the examples

### Verify the recorded PAUSE replays

Run from the repository root with Python 3.10 or later. Both trace checks use the standard library.

```sh
python scripts/analyze_pause_replay.py evidence/crosslink_pause/digital.csv --check evidence/crosslink_pause/verified_result.json
python scripts/analyze_digital_pause.py
```

The live-camera trace yields 132 forwarded goals, 264 suppressed goals and a 0.345 ms decision-to-write interval. The digital-frame auditor verifies all 12 trials, including the three clear controls and the full guarded resume ramp in each of the nine PAUSE trials. See the [evidence guide](evidence/README.md).

### Run the copy and mirror example and detector tests

Install the pinned development dependencies in a virtual environment. The following commands work in PowerShell, Bash and Zsh with Python 3.10 available as `python`.

```sh
python -m venv .venv
```

| Shell | Activate the environment |
| --- | --- |
| PowerShell | `./.venv/Scripts/Activate.ps1` |
| Bash or Zsh | `source .venv/bin/activate` |

```sh
python -m pip install -r requirements-dev.txt
python -m examples.follower_mapping
python -m pytest -q
python scripts/evaluate_pause_avoid_decoder.py --output build/python-symbol-eval
```

The [project overview](docs/project.md#try-the-copy-and-mirror-mapping) gives the expected mapping output. The detector suite reports 24 passing Python tests. The evaluator reports 63 passing synthetic cases. For the two RTL testbenches, see the [FPGA simulation commands](fpga/README.md).

## Repository guide

| Path | Contents |
| --- | --- |
| [`docs/`](docs/) | Project overview, FPGA architecture and experiment results |
| [`examples/`](examples/) | Copy and mirror mapping example |
| [`fpga/`](fpga/README.md) | Streaming marker detector, command arbiter and offline RTL fixtures |
| [`pipeline/`](pipeline/) | Joint mapping and printed-marker Python reference |
| [`scripts/`](scripts/) | Logic-analyser verification and synthetic marker evaluation |
| [`tests/`](tests/) | Python detector regression tests |
| [`evidence/`](evidence/README.md) | Logic-analyser traces, replay goals, camera rate audit and VLA timing data |

The examples and tests run on a computer with the robot disconnected. Reproducing the full training workflow or programming the FPGA board requires the original lab setup, model checkpoints, training data and camera receiver IP.

## Credits and reuse

Mujtaba Maqsood developed Nexus-XLe as a final-year project. It builds on the XLeRobot platform, uses MuJoCo for simulation and uses SmolVLA from LeRobot for the learned policy. [XLeRobot](https://github.com/Vector-Wangel/XLeRobot) · [MuJoCo](https://mujoco.org/) · [SmolVLA](https://arxiv.org/abs/2506.01844)

Use the [citation file](CITATION.cff) to reference this repository. Contact the author about reuse permissions.
