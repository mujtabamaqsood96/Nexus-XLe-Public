# Learning to move and finding the book

[Project overview](project.md) · [Demonstrations](demos.md) · [Viva topic guide](viva-guide.md)

The project asked three different questions. Could the arms learn a taught move in simulation? Could a policy trained on real demonstrations move a book on the physical bench? Could a detector trained in simulation locate a book in real photos? Each question used its own evaluation.

## Learning and tracking in MuJoCo

To record a demonstration, an operator used a keyboard or Xbox controller to steer the gripper. The control code converted the desired gripper position into joint angles, a calculation called **inverse kinematics**. The recorder synchronized camera images, joint angles and actions and paired each recording with a text instruction. The simulation set contained **24 demonstrations**, three for each of eight movement types.

The lead arm used SmolVLA, a 450-million-parameter vision-language-action model. During fine-tuning, the pretrained vision and language weights stayed fixed while the action and joint-state components adapted to the demonstrations. On the eight taught movement types, **8 of 8** finished below the 0.15 rad joint-angle error threshold. A follow-up with blank camera inputs passed 7 of 8, so the taught-movement check gives limited evidence of visual dependence. [SmolVLA](https://arxiv.org/abs/2506.01844)

For the follower checks, the lead arm replayed recorded movements. The follower’s job was to keep its gripper the same distance and direction from the lead gripper. The error is how far the follower gripper was from that target in three dimensions after the sampled poses settled.

| Follower method | Passed | Mean tracking error |
| --- | ---: | ---: |
| PPO, learning from rewards | 16/24 | 4.9 cm |
| Diffusion, learning from demonstrations | 22/24 | 3.5 cm |
| Flow matching, learning from demonstrations | 24/24 | 1.1 cm |

Flow matching was selected on these results. It continued from the diffusion checkpoint, so the methods had unequal training histories. A later evaluation with a corrected arm mount used 12 commands and three trials per command. All 36 trajectory means were below 5 cm, with an overall mean of 1.8 cm. The overlap with training examples is unresolved in that archive. The bar-lift clip shows a separate grasp-and-lift run. [Watch the simulated bar lift](demos.md#learned-bar-lift-in-mujoco)

## Physical book move

![Dock-camera frame of both robotic grippers holding the book at the start of the copy carry](media/physical-book-carry.png)

The physical policy used **five demonstrations recorded on the real rig**, one for each wording of the same book-left task. The prompts were `move the book left`, `put the book on the left`, `shift the book left`, `carry the book to the left` and `place the book leftward`.

In the pictured run, the arms started in **mirror** mode to approach from opposite sides and grip the book. The model requested **copy** mode, the computer checked whether the switch could go ahead, and the FPGA applied the joint mapping. In copy mode the arms lifted and carried the book left, then lowered and released it.

One of the five evaluated runs placed the book and returned normally under wider controller limits. Another finished after the book was moved back to its taught position. The alternate prompt `could you move the book left` placed the book on the left, but the operator stopped that episode when the policy tried to move again. The remaining two runs also stopped or reached their time limit. The prompts tested wording changes for the same task. A fixed-input diagnostic showed weak sensitivity to wording.

A separate attempt to run a policy trained entirely in MuJoCo stopped during physical startup. A separate saved-input check found inaccurate joint predictions from a simulation-trained model on real observations. Lighting and scene differences were possible contributors. [Physical coordination and FPGA command path](architecture.md#how-the-two-cameras-and-arms-connect)

## Book detection and pickup

![Real dock-camera photo with a labelled white rectangle around the book and a blue rectangle from the detector](media/book-localisation-example.png)

The white rectangle is the human label. The blue rectangle is the detector prediction. The evaluation measured the distance between the two centres in image pixels.

1. **Train in MuJoCo.** Two YOLO11n detectors started from the same pretrained model and used the same 620 simulated scenes per model. The simulator supplied the training boxes. The standard detector saw the original renders. The other saw both originals and versions with varied lighting and colour.
2. **Check location on real photos.** Both detectors were scored on the same 27 labelled development photos, three per book placement across nine placements from one session. The median of the nine group-mean location errors dropped from **8.645 to 6.365 pixels**, about **26%** relative to the standard renders. The standard detector produced a box in 26 of 27 photos. The varied-lighting detector produced one in all 27.
3. **Test the pickup separately in MuJoCo.** The planner estimated the book’s position from the detector’s box and the simulated camera geometry. Inverse kinematics turned the planned gripper movements into joint targets. Both detectors passed at both simulated starting positions, giving **4 of 4** successful pickup, carry and hold cases. The test ended with the book held above the mat. Detector-guided pickup on the physical rig remains unverified.

A separate experiment used **CycleGAN** to make simulated images look more like camera images. Some translated frames blurred or distorted the book. On 20 matched development images, the same detector returned a book box for **20 original images** and **8 translated images**. The test did not isolate the cause of the distortion. In a separate learned-carry pilot, all six attempts lost grip on the book. [YOLO11](https://docs.ultralytics.com/models/yolo11/) · [CycleGAN](https://arxiv.org/abs/1703.10593)

The public repository includes offline examples and the archived FPGA traces. The full training datasets, learned checkpoints and lab calibration are part of the original research setup. [What you can reproduce here](reproduce-results.md)
