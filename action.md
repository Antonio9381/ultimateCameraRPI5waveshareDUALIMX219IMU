# Action plan

**Status:** draft, waiting for Antonio's edits. Step 1 has not started.

## Steps

1. **Get both cameras into ROS 2.** Set up the Pi, publish the left and right images, calibrate the pair, and measure how closely in time the two cameras capture.
   - Done when: both images publish at a steady rate, a calibration is saved, and the time offset is recorded.
2. **Build the configurable core.** Add the config file, camera profiles, feature plugins and the single launch command.
   - Done when: changing only the config file changes which features start.
3. **Add the first features: depth map and object tracking.**
   - Done when: both run on the Pi from the config file, with speed and CPU use recorded.
4. **Add SLAM, gestures and face recognition, then prepare the public release.**
   - Done when: a new user can install and launch from the docs, and a table shows which features can run together.

## Open questions

1. What is already working (Pi setup, OS, a picture from both cameras)?
2. Is the output only for viewing and recording, or will the drone steer from it? If it steers, which flight controller?
3. Which feature matters most for the first version?
4. Can the Pi be reached over SSH from the Windows computer?

## Risks

- **Camera sync:** poor sync would hurt depth and SLAM while the drone moves. Step 1 measures it.
- **Pi 5 speed:** running every feature at once is not expected to be fast enough. This is an estimate until measured.
