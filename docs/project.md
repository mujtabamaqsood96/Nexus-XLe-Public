# Project overview

Nexus-XLe explores how two robot arms can work together and respond when a move is already under way. The physical bench uses two XLeRobot arms. A virtual version in MuJoCo lets the same ideas be tried on a computer before working with the motors.

## Start with the ball pass

1. One arm brings the ball to the middle.
2. The receiving gripper closes before the passing gripper lets go.
3. The arms move apart and repeat in the other direction.

The controller preserves that grip order when the operator shows a printed sign. **PAUSE** asks the arms to hold position and keep their grip. **AVOID** selects a preset higher or lower path. The controller waits for the arms to separate before applying a new route. [Watch the ball pass and PAUSE recovery](demos.md) · [Cue behaviour and route settings](architecture.md#how-the-ball-pass-is-protected)

## System design

```mermaid
flowchart LR
    I[Instruction, camera image and joint state] --> P[SmolVLA policy]
    P --> J[Primary arm joint targets]
    S[Programmed two-arm handover] --> C[Command and coordination layer]
    J --> C
    C --> A[Primary arm]
    C --> B[Follower arm]
```

| Part of the system | What it does |
| --- | --- |
| Computer | For the book task, the SmolVLA model uses a camera view, an instruction and the arm’s joint positions to predict several moves at once. That sequence is an *action chunk*. For the ball pass, the computer sends a programmed sequence. |
| Controller between the computer and motors | A field-programmable gate array (FPGA) is a chip whose digital circuits can be configured. One circuit keeps reading the sign camera while another sends positioning commands to the motors. |
| Two arms | During the book task, the lead arm follows the learned targets and the second arm follows a rule. **Mirror** brings the grippers in from opposite sides. **Copy** lets the arms carry the book in the same direction. During the ball pass, each arm has its own targets and the passing and receiving roles swap. |

The project used separate cameras for the two jobs. A dock camera shows the work area to the learned model. A camera connected to the FPGA reads the printed signs. [Technical diagram and code entry points](architecture.md)

## What the experiments showed

| Experiment | Result | Scope |
| --- | --- | --- |
| Learned motion in MuJoCo | SmolVLA reproduced eight taught movement types. Flow matching gave the lowest mean follower error in the three-method comparison. | These are simulated movement and tracking checks. [Training and tracking results](learning-and-vision.md#learning-and-tracking-in-mujoco) |
| Physical book movement | The arms mirrored the approach and copied the carry. One of five runs returned normally with wider limits. Another finished after the book was repositioned. | The policy was trained on real demonstrations. A separate simulation-trained deployment attempt stopped at startup. [Physical book trial](learning-and-vision.md#physical-book-move) |
| Physical ball handover | The recorded centre-route sequence passed the ball between the two arms and back. | Programmed targets drove the physical arms. The MuJoCo view replayed measured joints and placed the ball according to the logged gripper assignment. |
| 100-pass run, 2 October | 100 of 100 passes finished and the operator saw no drop, at about 4.7 s per pass. An earlier attempt the same day dropped the ball. | One supervised run with programmed motion. The result rests on the operator watching, since the arms have no sensor for a held ball. |
| 40 passes, 25 November | On video, the receiving gripper still held the ball after 34 of 40 passes. The ball dropped on pass 15 of the first batch. The second batch held it after all 20. | Two supervised batches of 20 passes with programmed motion. |
| Powered PAUSE and AVOID | One PAUSE recording logged two holds and two releases across 12 programmed motion passes. Separate AVOID recordings showed the preset routes and a return to centre. | Bench timing was measured separately using simulated replies from the motors. [FPGA results](results.md) |
| Book detection and pickup | Detectors trained with varied simulated lighting found the book more accurately on the same real development photos. A separate simulation test completed four planned pickups and carries. | Picking up a book on the real arms using the detector was not tested. [Book detection and pickup](learning-and-vision.md#book-detection-and-pickup) |

## Open questions

- Can the FPGA recognise AVOID more reliably under different lighting? At the higher camera rate, AVOID fell short of the 90% target.
- Does image translation preserve the details that tell the detector where the book is? The tested CycleGAN outputs blurred or distorted those details.
- Can a simulation-trained pickup work on the real arms across new scenes, and can the same coordination approach support more followers? The project tested a two-arm rig.

[Watch the demos](demos.md) · [Run an offline check](quick-start.md) · [Find the topics from the viva](viva-guide.md)

## Try the copy and mirror mapping

The [mapping module](../pipeline/deterministic_follower_mapping.py) exposes the joint convention used by the project's MuJoCo models. With Python 3.10 or later and NumPy installed, run this example from the repository root. The six inputs are joint angles in radians, ordered as base rotation, shoulder pitch, elbow, wrist pitch, wrist roll and jaw.

```sh
python -m examples.follower_mapping
```

```text
copy   [ 0.3 -0.2  0.6  0.1 -0.4  0.2]
mirror [-0.3 -0.2  0.6  0.1 -0.4  0.2]
```

The simulated arms have opposite wrist-roll axes, so both modes reverse the numeric wrist-roll target. Mirror also reverses the base rotation. The example computes the target entirely in Python.
