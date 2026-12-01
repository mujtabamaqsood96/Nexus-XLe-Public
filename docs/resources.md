# Resources

[Project overview](project.md) · [Viva topic guide](viva-guide.md)

## Research behind the design

| What the project borrowed as an idea | How Nexus-XLe used it | Reading |
| --- | --- | --- |
| Images and instructions can guide robot motion. | A compact vision-language-action model plans the lead arm’s moves in the learned demonstrations. | [RT-2](https://arxiv.org/abs/2307.15818) · [OpenVLA](https://arxiv.org/abs/2406.09246) |
| One model prediction can produce a short sequence of actions. | The host proposes moves in chunks. The FPGA can intervene before the next eligible motor command. | [Action Chunking with Transformers](https://arxiv.org/abs/2304.13705) · [SmolVLA](https://arxiv.org/abs/2506.01844) |
| One-arm skills can inform two-arm tasks, and slower planning can be paired with faster control. | A lead policy proposes moves and project-specific copy and mirror rules coordinate the second arm on the physical rig. | [AnyBimanual](https://arxiv.org/abs/2412.06779) · [Fast-in-Slow](https://arxiv.org/abs/2506.01953) |
| Varying or translating simulated images can change how well a model handles real imagery. | The project varied lighting and colour to train the book detector and tested CycleGAN translation separately. | [Domain randomisation](https://arxiv.org/abs/1703.06907) · [CycleGAN](https://arxiv.org/abs/1703.10593) |

## Robotics and learning

| Resource | Use it for |
| --- | --- |
| [XLeRobot](https://github.com/Vector-Wangel/XLeRobot) | The upstream robot platform, assembly documentation and simulator assets |
| [MuJoCo modelling guide](https://mujoco.readthedocs.io/en/stable/modeling.html) | Understanding the MJCF robot models, joints, actuators and contact settings used in simulation |
| [SmolVLA in LeRobot](https://huggingface.co/docs/lerobot/smolvla) · [SmolVLA paper](https://arxiv.org/abs/2506.01844) | How the upstream policy takes images, state and language and produces action chunks |
| [Ultralytics YOLO11](https://docs.ultralytics.com/models/yolo11/) | The object-detector family used in the separate book-localisation study |

## FPGA, vision and measurement

| Resource | Use it for |
| --- | --- |
| [Lattice CrossLink-NX](https://www.latticesemi.com/Products/FPGAandCPLD/CrossLink-NX) | The FPGA family used for the camera-backed and stored-frame command measurements |
| [Lattice Human Counting reference design](https://www.latticesemi.com/Products/DesignSoftwareAndIP/IntellectualProperty/ReferenceDesigns/ReferenceDesign03/ObjectCounting) | The source of the camera path adapted for the project’s rule-based detector |
| [Siemens Questa simulation](https://www.siemens.com/en-us/products/ic/questa-one/simulation/) | The simulator used by the [FPGA guide](../fpga/README.md) |
| [OpenCV shape and contour functions](https://docs.opencv.org/4.x/d3/dc0/group__imgproc__shape.html) | The contour and quadrilateral operations used in the [Python marker tutorial](marker-tutorial.md) |
| [Saleae Logic export guide](https://www.saleae.com/support/logic-software/saving-and-exporting-data/exporting-data) | Understanding the edge timestamps used by the [trace verifiers](reproduce-results.md) |

To cite Nexus-XLe, use [CITATION.cff](../CITATION.cff). The links above credit the upstream projects and describe their own tooling and release terms.
