# Demonstrations

Each clip is a silent MP4. Select a preview or its link to open the video.

## Physical ball handover

[![Two physical grippers pass a green ball alongside a MuJoCo replay](media/ball-handover.png)](media/ball-handover.mp4?raw=true)

The arms pass the ball one way and back along the programmed centre route. Watch the lower-left dock-camera view for the physical transfer. The two simulation panes replay measured joint positions and place the simulated ball with its logged holder.

[Open MP4 · 10.5 s](media/ball-handover.mp4?raw=true)

## FPGA PAUSE recovery on the physical rig

[![The physical arms are stationary and the dashboard highlights Hold](media/pause-resume.png)](media/pause-resume.mp4?raw=true)

The clip begins after the PAUSE card has left the camera view. The dashboard still shows **Hold**. Watch it return to **Normal** as the arms resume their programmed motion after the clear interval. This is a powered demonstration. The separate bench traces measure command timing. [Timing experiments](results.md)

[Open MP4 · 7.4 s](media/pause-resume.mp4?raw=true)

## Learned bar lift in MuJoCo

[![Simulated side and wrist-camera views of the yellow bar between the two grippers](media/mujoco-bar-lift.png)](media/mujoco-bar-lift.mp4?raw=true)

A learned run in MuJoCo shows a two-arm grasp and lift. The side view shows the overall motion. Near the end, the wrist views show the yellow bar rise and reveal the supports underneath. [Project overview](project.md)

[Open MP4 · 30.1 s](media/mujoco-bar-lift.mp4?raw=true)

## PAUSE and AVOID in simulation

[![MuJoCo arms use the high route while the simulated camera sees an AVOID card low in its view](media/mujoco-signs.png)](media/mujoco-signs.mp4?raw=true)

The simulated bench shows the normal pass, a low AVOID card selecting the higher preset, a high AVOID card selecting the lower preset, and both arms holding during PAUSE before resuming. Watch the simulated camera on the right and the highlighted state along the bottom. [How the controller protects the ball pass](architecture.md#how-the-ball-pass-is-protected)

[Open MP4 · 28.8 s](media/mujoco-signs.mp4?raw=true)

The [physical book experiment](learning-and-vision.md#physical-book-move) shows a separate example of learned motion and copy/mirror coordination on the real rig.
