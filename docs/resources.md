# Resources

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
| [Siemens Questa simulation](https://www.siemens.com/en-us/products/ic/questa-one/simulation/) | The simulator used by the [FPGA guide](../fpga/README.md) |
| [OpenCV shape and contour functions](https://docs.opencv.org/4.x/d3/dc0/group__imgproc__shape.html) | The contour and quadrilateral operations used in the [Python marker tutorial](marker-tutorial.md) |
| [Saleae Logic export guide](https://www.saleae.com/support/logic-software/saving-and-exporting-data/exporting-data) | Understanding the edge timestamps used by the [trace verifiers](reproduce-results.md) |

To cite Nexus-XLe, use [CITATION.cff](../CITATION.cff). The links above credit the upstream projects and describe their own tooling and release terms.
