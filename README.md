# Nexus-XLe

When two robot arms pass a ball, one gripper must close before the other lets go. What happens if the robot needs to pause or change course after it has already been told to move?

Nexus-XLe reads printed signs to change what happens next. **PAUSE** tells the arms to hold their position. **AVOID** asks them to take a higher or lower path. In a separate experiment, the robot learned to move a book while the second arm mirrored or copied the first.

[Understand the project](docs/project.md) · [Watch the demos](docs/demos.md) · [Try it with Python](docs/quick-start.md) · [Download v0.1.0](https://github.com/mujtabamaqsood96/Nexus-XLe-Public/releases/tag/v0.1.0)

[![Play the physical centre-route ball handover and corresponding MuJoCo joint replay](docs/media/ball-handover.png)](docs/media/ball-handover.mp4?raw=true)

*The physical arms pass a ball using programmed joint targets. The MuJoCo panels replay the measured joint positions.* [Play the 10.5-second clip](docs/media/ball-handover.mp4?raw=true)

## Explore the project

| What you want to do | Guide |
| --- | --- |
| How did the arms learn to move and locate the book? | [Learning and vision experiments](docs/learning-and-vision.md) |
| How does the controller decide what to send to each motor? | [FPGA architecture](docs/architecture.md) · [FPGA simulations](fpga/README.md) |
| What was measured and how can I check it? | [FPGA results](docs/results.md) · [Reproduction guide](docs/reproduce-results.md) |
| Where are the topics from the viva? | [Viva topic guide](docs/viva-guide.md) · [Research background](docs/resources.md#research-behind-the-design) |

## Results at a glance

| Experiment | Result |
| --- | --- |
| Learning in MuJoCo | The lead arm reproduced eight taught movements. Flow matching passed 24 of 24 follower tests in the three-method comparison. |
| Moving a book on the real rig | One arm followed the learned targets. The other mirrored the approach and copied the carry. A separate policy trained only in simulation did not complete a physical transfer trial. |
| Interrupting the real ball pass | PAUSE held both arms, and AVOID selected a higher or lower preset route. In a separate bench test, the first hold command began a median of 0.403 ms after a stored image was ready. |
| Finding a book in real photos | Varying the lighting and colour of the simulated training images reduced median location error by 26% on the same set of 27 development photos. |

The bench result measures when the first hold command starts. The time for real motors to stop remains unmeasured. [Experimental scope and outcomes](docs/project.md#what-the-experiments-showed)

## Download the research snapshot

The tagged snapshot contains the code, demos and evidence used in the reproduction guide. Extract the [source ZIP](https://github.com/mujtabamaqsood96/Nexus-XLe-Public/archive/refs/tags/v0.1.0.zip), then follow the commands below or the [Python quick start](docs/quick-start.md). For research references, use the [citation metadata](CITATION.cff) for v0.1.0.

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
