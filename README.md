# Nexus-XLe

**Two robot arms that can pause or change course while passing an object.** A camera watches for printed signs, and an FPGA changes the next motor command without breaking the order of the grip exchange. This is a final-year engineering project, tested on real arms and in simulation.

Nexus-XLe reads printed signs to change what happens next. **PAUSE** tells the arms to hold their position. **AVOID** asks them to take a higher or lower path. In a separate experiment, the robot learned to move a book while the second arm mirrored or copied the first.

[Understand the project](docs/project.md) · [Watch the demos](docs/demos.md) · [Try it with Python](docs/quick-start.md) · [Download v0.1.0](https://github.com/mujtabamaqsood96/Nexus-XLe-Public/releases/tag/v0.1.0)

[![Play the physical centre-route ball handover and corresponding MuJoCo joint replay](docs/media/ball-handover.png)](docs/media/ball-handover.mp4?raw=true)

*The physical arms pass a ball using programmed joint targets. The MuJoCo panels replay the measured joint positions.* [Play the 10.5-second clip](docs/media/ball-handover.mp4?raw=true)

## Explore the project

| What you want to do | Guide |
| --- | --- |
| See how the arms learned to move and find the book | [Learning and vision experiments](docs/learning-and-vision.md) |
| See how the controller chooses each motor command | [FPGA architecture](docs/architecture.md) · [FPGA simulations](fpga/README.md) |
| Check the measurements yourself | [FPGA results](docs/results.md) · [Reproduction guide](docs/reproduce-results.md) |
| Read the research behind it | [Research background](docs/resources.md#research-behind-the-design) · [Guide to the final presentation](docs/viva-guide.md) |

## Results at a glance

| Experiment | Result |
| --- | --- |
| Passing a ball on the real arms | One supervised run completed 100 of 100 passes, and the operator saw no drop. In two later batches of 20, the ball dropped once. [Both results](docs/project.md#what-the-experiments-showed) |
| Learning in simulation (MuJoCo) | The lead arm reproduced eight taught movements. The best of three methods for the second arm passed 24 of 24 tests. |
| Moving a book on the real arms | One arm followed a learned motion and the other mirrored or copied it. One of five runs placed the book and finished normally, with wider movement limits. A model trained only in simulation did not work on the real arms. |
| Interrupting the real ball pass | PAUSE held both arms, and AVOID selected a higher or lower preset route. In a separate bench test, the first hold command began a median of 0.403 ms after a stored image was ready. |
| Finding a book in real photos | Varying the lighting and colour of the simulated training images reduced median location error by 26% on the same set of 27 development photos. |

The bench result measures when the first hold command starts. How long real motors take to stop was not measured. [What each test covered](docs/project.md#what-the-experiments-showed)

## Download the research snapshot

The tagged snapshot contains the code, demos and evidence used in the reproduction guide. Extract the [source ZIP](https://github.com/mujtabamaqsood96/Nexus-XLe-Public/archive/refs/tags/v0.1.0.zip), then follow the commands below or the [Python quick start](docs/quick-start.md). For research references, use the [citation metadata](CITATION.cff) for v0.1.0.

## Verify the recorded PAUSE replays

Run from the repository root with Python 3.10 or later. Both trace checks use the standard library.

```sh
python scripts/analyze_pause_replay.py evidence/crosslink_pause/digital.csv --check evidence/crosslink_pause/verified_result.json
python scripts/analyze_digital_pause.py
```

The first command checks a recording made with the live camera: 132 motor commands were sent, 264 were blocked after PAUSE, and the hold command followed the decision by 0.345 ms. The second checks all 12 saved-image trials, nine with a PAUSE sign and three without. [About the recordings](evidence/README.md)

## Repository guide

| Path | Contents |
| --- | --- |
| [`docs/`](docs/) | Setup, tutorials, results and resources |
| [`examples/`](examples/) | Copy and mirror mapping example and synthetic marker inputs |
| [`fpga/`](fpga/README.md) | Verilog for sign detection and motor commands, with testbenches |
| [`pipeline/`](pipeline/) | Python versions of the joint mapping and sign reader |
| [`scripts/`](scripts/) | Checks for the logic-analyser recordings and sign reader |
| [`tests/`](tests/) | Python tests |
| [`evidence/`](evidence/README.md) | Logic-analyser recordings and timing data |

The examples and checks run offline without a robot. Repeating the training or hardware tests needs the original data, trained models and calibrated arms, which are not in this repository.

The [GitHub Actions workflow](.github/workflows/checks.yml) runs the Python tests, marker examples and trace verifiers on Windows and Linux. Questa simulation uses the [FPGA guide](fpga/README.md).

## Credits and reuse

Nexus-XLe builds on XLeRobot, MuJoCo and SmolVLA. [Upstream projects and references](docs/resources.md)

Use the [citation file](CITATION.cff) to reference this repository. For feedback and reuse inquiries, see [Contributing](CONTRIBUTING.md).
