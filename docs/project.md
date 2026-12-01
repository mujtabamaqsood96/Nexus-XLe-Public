# Project overview

Nexus-XLe is a two-arm robotics prototype developed for the Universiti Teknologi PETRONAS final-year project *Vision Language Action (VLA) for collaborative robot control*. It investigates how two low-cost arms can coordinate while a host produces actions in chunks.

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

The learned path uses an instruction, camera images and joint state to predict the primary arm’s next actions. On the physical prototype, an FPGA coordinates the follower in copy or mirror mode. Copy moves the arms together. Mirror lets the grippers approach an object from opposite sides. The programmed ball pass sends separate targets for each arm, with the roles alternating at each transfer.

The MuJoCo work used teleoperated demonstrations, a fine-tuned primary-arm policy and a separate learned follower. The physical book experiment used a policy trained on five demonstrations from the real rig. The dock camera provided observations for that policy. The book-localisation study trained separate detectors on synthetic imagery and measured them on real photos.

## What the experiments showed

| Experiment | Result | Scope |
| --- | --- | --- |
| Learned follower in MuJoCo | In the mount-corrected evaluation, all 36 trajectory means were below 5 cm. The mean across trajectories was 1.8 cm. | Error was the settled 3D distance from the follower gripper to the target defined by the primary gripper plus a prescribed offset. Train–test overlap was unresolved in the archived aggregate. |
| Physical book movement | One of five learned runs returned normally with wider limits. Another completed after operator repositioning. The remaining three timed out or stopped. | The physical policy was trained on real demonstrations. |
| Physical ball handover | The recorded centre-route sequence passed the ball between the two arms and back. | Programmed targets drove the physical arms. The MuJoCo view replayed measured joints and placed the ball according to the logged gripper assignment. |
| 25 November loaded centre passes | The ball was visible in the receiving gripper at 34 of 40 reviewed retreat checkpoints. A drop occurred on pass 15 of the first batch. The repeat had the ball at all 20 reviewed checkpoints. | Two attended batches of 20 programmed motion passes on the physical rig. |
| Powered PAUSE and AVOID | One PAUSE recording logged two holds and two releases across 12 programmed motion passes. A separate AVOID recording showed raised and lowered paths and a return to centre. | These demonstrations exercised cue handling during programmed motion. The timing experiments were run separately on the bench. |
| Book localisation on real photos | Lighting and colour variation in synthetic training reduced the median box-centre error from 8.645 to 6.365 pixels. | The same 27 development photos were grouped by nine placements from one capture session. |
| Book pickup in MuJoCo | Four detector-guided pickup, carry and hold cases passed across two starts and two detector variants. All six trials in a separate learned-carry pilot lost retention. | The four passing cases used a planner. Detector-guided pickup on the physical rig remains unverified. |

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
