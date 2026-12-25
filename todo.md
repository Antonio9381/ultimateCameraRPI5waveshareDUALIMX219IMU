# To do

Work through the steps in order. Tick a task only after checking it works, on the Pi where hardware is involved.

## Done

- [x] Research the camera and tools (`research.md`)
- [x] Config file (`config.yaml`) with every planned feature listed
- [x] Launcher (`run.py`) with camera and feature files
- [x] Launcher tests, plus depth and SLAM started with made-up images on a PC (not the Pi)
- [x] Docker image with ROS 2 Jazzy and the camera driver, built and tested on GitHub (not the Pi)
- [x] Settings can be changed while everything runs, for the dashboard
- [x] Tests run automatically on GitHub
- [x] Calibrate command with a web page and a printable board, tested with drawn pictures (not the Pi)
- [x] Dashboard, tested with made-up pictures (not the Pi)
- [x] `obstacle_detection` C++ node, tested with made-up depth (not the Pi)
- [x] `mapping_3d` C++ node and SLAM memory limit, tested in a made-up room and corridor (not the Pi)

## Step 1: both cameras in ROS 2

- [ ] Pull `main` on the Pi and run `./docker.sh build`
- [ ] `./docker.sh run --disable depth` publishes both images
- [ ] Left and right are not swapped
- [ ] Turn on libcamera's software sync, if `camera_ros` allows it
- [ ] Print `docs/checkerboard_a4.pdf` at 100% and fix it to something flat
- [ ] `./docker.sh calibrate --square 25` saves both files (use the measured square size)
- [ ] Write down the time between the left and right picture that it reports

## Step 2: depth map

- [ ] `/stereo/disparity` and `/stereo/points2` are published on the Pi
- [ ] Compare depth with a tape measure at 1, 2, 3 and 5 m
- [ ] Tune the depth params in `config.yaml`
- [ ] Record speed and CPU use

## Step 3: SLAM

- [ ] Set the camera's `mount` position in `config.yaml`
- [ ] Position follows a hand-carried walk that returns to its start
- [ ] A saved map can be reused (`localization: true`)
- [ ] Record speed and CPU use, alone and with depth on
- [ ] C++ node for the ICM20948 motion sensor at about 200 Hz
- [ ] Feed the motion sensor into the position tracking and compare

## Step 4: obstacles and 3D mapping

- [ ] C++ workspace, with one package per node we write
- [ ] `/obstacles/scan` is published on the Pi. Record its speed and CPU use
- [ ] Test `obstacle_detection` by hand against walls, poles and thin branches
- [ ] `mapping_3d` maps a real room on the Pi. Compare the saved file with a tape measure
- [ ] Record the memory and CPU use of SLAM and `mapping_3d` on a long flight, and tune `max_places`

## Step 5: racing gates

- [ ] Get the gate's width and height, and which parts are pink
- [ ] Record test video of the gate in different light
- [ ] Choose a faster camera mode, and check how much of the view it loses
- [x] `gate_detection`: C++ node that finds the pink corners, tested with drawn gates (not the Pi)
- [x] Work out distance and angle to the gate from its known size, tested with drawn gates (not the Pi)
- [ ] Set the pink range with the real gate, and compare distances with a tape measure
- [ ] Measure the delay from capture to result on the Pi (the node prints it every 10 seconds)
- [ ] Measure how speed and vibration affect the result, and set a safe speed limit

## Step 6: features that use one camera

- [x] `qr_codes`: read the code and its position, tested with drawn codes (not the Pi)
- [ ] Print a code, compare `qr_codes` distances with a tape measure, and record its speed and CPU use on the Pi
- [x] `image_recognition`: small model with a suitable licence, tested with pictures of a person and a cat (not the Pi)
- [x] `object_tracking`: follow chosen objects, tested with pictures moved across the view (not the Pi)
- [ ] Try both with the real camera on the drone, and record their speed and CPU use on the Pi
- [x] `gesture_recognition`: name hand gestures, tested with photos (not the Pi)
- [ ] Try each gesture at 1, 2 and 3 m with the real camera, and record `gesture_recognition`'s speed and CPU use on the Pi
- [x] `face_recognition`: name enrolled people, tested with photos on a PC (not the Pi)
- [ ] Enrol two people on the Pi, and record how far away they are named, wrong names, speed and CPU use

## Step 7: processing node

- [ ] Agree the steering command with the flight repo
- [ ] C++ node that takes the drone's goal and reads the feature nodes
- [ ] Say "stop" when a feature it depends on goes quiet
- [ ] Test on recorded data, then in simulation, before any real flight

## Step 8: release

- [ ] Measured table of which features can run together on the Pi
- [ ] Install script that installs only what the config needs
- [ ] Follow `docs/guide.md` on the Pi from start to finish, and fix what is unclear
- [x] README
- [ ] Choose a licence
- [ ] How to add another camera

## Dashboard (alongside the steps)

Built. Tick these once they work on the Pi with the real camera.

- [ ] See both camera images live in a browser
- [ ] See depth, position and map
- [ ] Turn features on and off, and change their params
- [ ] Show each feature's speed, and the Pi's CPU and temperature
- [ ] Add a panel for each new feature as it is built
- [ ] Check how much CPU the dashboard itself uses
