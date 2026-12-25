# Drone camera library

A configurable ROS 2 camera library for drones. A user clones the repo, names their camera, picks the features they want, and launches them.

**Status:** planning. No code exists yet. Items marked *(proposed)* are not confirmed by Antonio.

## Target hardware

- Raspberry Pi 5, 8 GB
- Waveshare Binocular Camera Module, dual IMX219, 8 MP. Believed to be the IMX219-83 *(model to confirm)*
- IMX219-83 specs from [Waveshare](https://www.waveshare.com/product/imx219-83-stereo-camera.htm): 60 mm baseline, 83° diagonal field of view, ICM20948 motion sensor. The page doesn't mention hardware sync.

## Software

- ROS 2
- Ubuntu 24.04 with ROS 2 Jazzy *(proposed)*
- `camera_ros` as the camera driver *(proposed)*. On Ubuntu it needs Raspberry Pi's libcamera fork built or installed separately, because the ROS libcamera package may not fully support Pi camera modules ([source](https://index.ros.org/p/camera_ros/)).

## Features

SLAM, depth map, gesture recognition, face recognition, object tracking with a selectable target.

## Design rules *(proposed)*

- One config file names the camera and the enabled features. One command launches them.
- Each feature is a separate plugin that can be turned off. A disabled feature uses no CPU.
- Camera-specific settings live in a camera profile, never in feature code.
- Record measured speed and CPU use on the Pi for each feature. Label estimates as estimates.

## Working files

- `action.md`: the ordered plan and open questions
- `todo.md`: the task checklist. Tick a task only after checking it works, on the Pi where hardware is involved.
