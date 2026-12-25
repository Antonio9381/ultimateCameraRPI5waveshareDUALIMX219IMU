# Action plan

**First version:** depth map, then SLAM.
**Status:** the config file and launcher are written. Nothing has run on the Pi yet.

## Steps

1. **Get both cameras into ROS 2 on the Pi.** Set up ROS 2, publish the left and right images, calibrate the pair, and measure how closely in time the two cameras capture.
   - Done when: `run.py` publishes both images at a steady rate, the calibration is saved, and the time gap is recorded.
2. **Depth map.** Run it from the config file and tune it.
   - Done when: measured distances match a tape measure closely enough to use, with speed and CPU use recorded.
3. **SLAM.** Run RTAB-Map from the config file, then try it with depth on.
   - Done when: the tracked position follows a hand-carried test, with speed and CPU use recorded.
4. **Other features and the public release.** Image recognition, object tracking, gestures and face recognition, plus the install script and docs.
   - Done when: a new user can install and launch from the docs, and a table shows which features can run together.

**Later:** motion sensor node for better odometry, then the processing node that publishes steering commands for the flying repo.

## Decided

- The camera is the Waveshare IMX219-83.
- The Pi keeps Raspberry Pi OS and runs ROS 2 in Docker.
- This repo doesn't steer the drone yet.
- Each camera function is its own ROS 2 node.

## Not decided yet

- Keep every feature on `main` and let the config choose, instead of one branch per feature. Proposed.

## Risks

- **Camera sync:** poor sync would hurt depth and SLAM while the drone moves. Step 1 measures it.
- **Pi 5 speed:** not every feature will be fast enough together. This is an estimate until measured.
- **Licences:** YOLO is AGPL-3 and OpenVINS is GPL-3. Keep them optional if the repo should have a permissive licence.
