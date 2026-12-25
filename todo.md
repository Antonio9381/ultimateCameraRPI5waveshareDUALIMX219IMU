# To do

## Done

- [x] Config file (`config.yaml`)
- [x] Launcher (`run.py`) with camera and feature files
- [x] Launcher tests, plus depth and SLAM started with made-up images on a PC (not the Pi)

## Step 1: both cameras in ROS 2

- [ ] Pull `main` on the Pi
- [ ] Set up ROS 2 Jazzy on the Pi in Docker
- [ ] Build `camera_ros` with Raspberry Pi's libcamera fork
- [ ] `python3 run.py --disable depth` shows both images
- [ ] Check that left and right are not swapped
- [ ] Calibrate and save `calibration/left.yaml` and `calibration/right.yaml`
- [ ] Measure the time gap between the two cameras

## Step 2: depth map

- [ ] `python3 run.py` publishes `/stereo/disparity` and `/stereo/points2`
- [ ] Compare depth with a tape measure
- [ ] Record speed and CPU use on the Pi

## Step 3: SLAM

- [ ] Set the camera's `mount` position in `config.yaml`
- [ ] `python3 run.py --enable slam --disable depth` tracks a hand-carried test
- [ ] Run depth and SLAM together, and record speed and CPU use

## Step 4: other features and release

- [ ] Image recognition
- [ ] Object tracking with a selectable target
- [ ] Gesture recognition
- [ ] Face recognition
- [ ] Table of features that can run together
- [ ] Install script that installs only what the config needs
- [ ] README and setup guide

## Later

- [ ] ROS 2 node for the ICM20948 motion sensor
- [ ] Processing node that takes the goal and publishes the steering command
