# Action plan

**First version:** depth map, then SLAM.
**Status:** depth, SLAM, obstacle detection, 3D mapping, racing gates, QR codes, gestures, object recognition and tracking, face recognition, calibration and the dashboard are built and tested without the real camera. None of it has been checked on the Pi yet. `todo.md` has the tasks for each step, and `docs/test-day.md` is the plan for the first day of testing.

## Steps

1. **Get both cameras into ROS 2 on the Pi.** Run ROS 2 in Docker, publish both images, calibrate the pair, and measure how closely in time the two cameras capture.
2. **Depth map.** Run it from the config file, tune it and check it against a tape measure.
3. **SLAM.** Track the drone's position, first alone, then with depth on.
4. **Obstacle detection and 3D mapping.** These build on depth and SLAM.
5. **Racing gates.** Find the pink gate and its distance quickly enough for fast flight.
6. **QR codes, image recognition, object tracking, gestures and faces.** These work on one camera.
7. **Processing node.** Take the drone's goal, read the features and publish a steering command for the flight repo.
8. **Public release.** Install script, docs, and a table of which features can run together.

The dashboard is built alongside these steps. It starts with images and depth, and gains a panel as each feature arrives.

## Decided

- The camera is the Waveshare IMX219-83.
- The Pi keeps Raspberry Pi OS and runs ROS 2 in Docker.
- Each camera function is its own ROS 2 node. Nodes we write are in C++.
- This repo doesn't steer the drone yet.

## Not decided yet

- Keep every feature on `main` and let the config choose, instead of one branch per feature. Proposed.
- Racing gates: spot the pink by colour in one camera, and work out distance from the gate's known size. Proposed. It needs the gate's width and height, and which parts are pink.
- What the steering command looks like. It depends on what the flight repo accepts.

## Risks

- **Camera sync:** poor sync would hurt depth and SLAM while the drone moves. Step 1 measures it.
- **Rolling shutter:** the camera captures each frame line by line, so fast motion skews the picture. This limits how fast the drone can fly on camera data. Step 5 measures it.
- **Pi 5 speed:** not every feature will be fast enough together. This is an estimate until measured.
- **Licences:** YOLO is AGPL-3 and OpenVINS is GPL-3. Keep them optional if the repo should have a permissive licence.
