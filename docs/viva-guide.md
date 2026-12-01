# Find the viva topics in this repository

If you’re coming to the project for the first time, start with the [project overview](project.md) and [video gallery](demos.md). This guide follows the technical sections of the 23-slide viva, including its Q&A material.

| Viva slides | Topic | Where to find it |
| --- | --- | --- |
| 3–4 | Why a two-arm task needs to change a move in progress and what the project tested | [Start with the ball pass](project.md#start-with-the-ball-pass) · [Four areas of results](../README.md#results-at-a-glance) |
| 5 | Research on vision-language-action, action chunks, coordination and the simulation-to-real gap | [Research behind the design](resources.md#research-behind-the-design) |
| 6–8 | The host proposes moves, the FPGA selects the outgoing command, and the arms have learned and programmed control paths | [System design](project.md#system-design) · [Signal and command paths](architecture.md#how-the-two-cameras-and-arms-connect) |
| 9–11 | Teaching the lead arm, reading signs, and comparing PPO, diffusion and flow matching for the follower | [Learning and tracking](learning-and-vision.md#learning-and-tracking-in-mujoco) · [Marker tutorial](marker-tutorial.md) |
| 12 | Moving the book on the real rig, copy and mirror modes, and the attempted deployment of a simulation-trained model | [Physical book move](learning-and-vision.md#physical-book-move) |
| 13 | YOLO training in simulation, location accuracy on real photos, four simulated pickups and the CycleGAN trial | [Book detection and pickup](learning-and-vision.md#book-detection-and-pickup) |
| 14–15 | Grip order in a normal handover, PAUSE hold and physical recovery | [Physical handover](demos.md#physical-ball-handover) · [PAUSE recovery](demos.md#fpga-pause-recovery-on-the-physical-rig) |
| 16 | Timing from the complete image to the first changed hold command | [Digital-frame benchmark](results.md#crosslink-nx-digital-frame-pause-benchmark) · [How to reproduce it](reproduce-results.md#stored-frame-replay) |
| 17–18 | AVOID route offsets, protected phases and how often each sign was recognised | [Route settings](architecture.md#how-the-ball-pass-is-protected) · [Live camera results](results.md#crosslink-nx-live-camera) |
| 19 | What worked and what remains to test | [What the experiments showed](project.md#what-the-experiments-showed) · [Open questions](project.md#open-questions) |
| 21–23 | Project contributions, what the FPGA does, and the simulated sign walkthrough | [Project components](architecture.md#project-components-and-upstream-foundations) · [System design](project.md#system-design) · [PAUSE and AVOID in simulation](demos.md#pause-and-avoid-in-simulation) |

## Go beyond the slides

- Run the copy and mirror example or the detector on four labelled marker images. [Python quick start](quick-start.md) · [Marker tutorial](marker-tutorial.md)
- Inspect the original logic-analyser data and verify which commands were sent. [Evidence files](../evidence/README.md) · [Reproduction guide](reproduce-results.md)
- Run the detector fault and command-arbitration simulations. [FPGA simulation guide](../fpga/README.md)
