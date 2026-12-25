# Drone camera library

A configurable ROS 2 camera library for drones. A user clones the repo, names their camera, picks the features they want, and launches them.

Items marked *(proposed)* are not decided yet.

## Commands

- `./docker.sh build`, then `./docker.sh run`: build and start on the Pi. Options after either word go to `run.py`.
- `./docker.sh calibrate --square 25`: make the calibration files on the Pi, using a web page on port 8090 and `docs/checkerboard_a4.pdf`. `calibrate.py` is Python because it is a setup tool, not a flight node.
- `./docker.sh enroll "<name>"`: photograph a person for `face_recognition`, while `run` is on in another terminal.
- `python3 run.py`: start what `config.yaml` turns on. `--dry-run` prints the commands, `--check` tests whether the machine is ready, `--list` shows features and params.
- `python3 -m unittest discover tests`: launcher tests. They need PyYAML and Linux, but not ROS 2 or a camera.
- `tests/check_pipeline.py`: runs real depth and SLAM on made-up pictures inside Docker. GitHub runs it on every push that changes code.

## How it fits together

- `config.yaml`: camera, camera params, mount position, and which features are on. Copy it to keep one file per drone.
- `cameras/<name>.yaml`: how to start one camera model. Every camera must publish `image_raw` and `camera_info` under `/stereo/left` and `/stereo/right`.
- `features/<name>.yaml`: one feature's packages, params with defaults, the features it needs, and its commands. Adding a feature means adding a file here. `run.py` shouldn't need to change.
- `run.py`: reads the config, starts the commands, and stops everything if one of them stops. A command that uses `{control}`, such as the dashboard, can change settings live. `LiveControl` in `run.py` describes the files it uses. In that mode, a crash stops only its own feature.
- `Dockerfile`: builds the camera driver, then installs only the packages the config needs. A package in this repo is built when an enabled feature lists its name under `packages`. Its dependencies come from its `package.xml`.
- `calibration/`: made on each drone and not in git, because every camera differs. It only fits the picture size it was made with, so calibrate again after changing `width`, `height` or `sensor_mode`.
- `dashboard/`: the C++ web dashboard. See `dashboard/README.md`.
- `obstacle_detection/`: the C++ obstacle node. In `/obstacles/scan`, `inf` means clear and `nan` means unknown. Whatever steers the drone must treat unknown as not safe.
- `qr_codes/`: the C++ QR code node. `src/reader.cpp` finds and measures the codes and has no ROS in it.
- `object_recognition/`: one C++ package with two nodes, because tracking follows what recognition finds. `image_recognition` finds and names objects (`src/detector.cpp`), and `object_tracking` numbers the chosen ones and picks a target (`src/tracker.cpp`). Neither of those two files has ROS in it. ONNX Runtime comes from the ROS package `onnxruntime_vendor`. Check any other version before using it, because some newer ones send usage data to Microsoft.
- `mapping_3d/`: the C++ map node. SLAM drops old places from memory (`max_places`), so this node fetches each place's points once, keeps them, and moves them when SLAM corrects a position.
- `gate_detection/` uses the left camera and the gate's known size, not the depth map, because it must be fast *(proposed)*. `src/detector.cpp` has no ROS in it. `gate_detection/test/test_gate_detection.py` runs the node on drawn gates.
- `gesture_recognition/`: the C++ gesture node. `src/recognizer.cpp` runs the models and has no ROS in it. The models in `models/` are Google's, under Apache 2.0 (see `NOTICE` there), and run in ONNX Runtime.
- `face_recognition/`: the C++ face recognition node, and `enroll`, which takes a person's photos with the camera. CMake downloads the two models while building.
- `faces/`: one folder of photos per enrolled person. Made on each drone. Never commit it, copy it into the Docker image, or add anyone's photos to the tests.
- `cameras/test_pattern.yaml`: made-up pictures, for working without a camera. `test_room.yaml` is a room the camera moves through, for SLAM and mapping.

## Design

- Each camera function is a ROS 2 node. Later, a processing node will take the drone's goal, read the feature nodes and publish a steering command.
- This repo doesn't steer the drone yet. A separate repo flies the drone and will receive that command.
- Everything stays on `main`, with one ROS 2 package per feature we write ourselves. Each drone installs and launches only what its config needs *(proposed, instead of a branch per feature)*.
- Nodes we write ourselves are ROS 2 C++ (`rclcpp`), written as components so they can share images in one process without copying. `run.py` stays Python because it only launches things.
- A feature that is off is never started.
- Label speed and CPU figures as measured on the Pi or estimated.

## Hardware

- Raspberry Pi 5, 8 GB, running Raspberry Pi OS. The camera works on it.
- [Waveshare IMX219-83 stereo camera](https://www.waveshare.com/product/imx219-83-stereo-camera.htm): two IMX219 sensors 60 mm apart, with an ICM20948 motion sensor.
- No hardware sync is documented between the two cameras.

## Software

- ROS 2 Jazzy in Docker on Raspberry Pi OS. The Dockerfile builds `camera_ros` with Raspberry Pi's libcamera fork.
- Alternative without Docker: the unofficial [rospian packages](https://github.com/rospian/rospian-repo) for Pi OS Trixie. They include `stereo_image_proc`, but not `camera_ros` or RTAB-Map, which would need building.
- Depth uses `stereo_image_proc`. SLAM uses RTAB-Map.
- ROS 2 programs on the same network see each other. Give each drone its own `ROS_DOMAIN_ID`, or their images will mix.

## Working files

- `README.md`: the front page, with what works and links. `docs/guide.md`: the setup guide for users. `docs/test-day.md`: the bench test plan. Change them in the same commit as any command, setting or default they describe.
- `action.md`: the ordered plan. `todo.md`: the checklist. `research.md`: camera and tool research.
- Tick a task only after checking it works, on the Pi where hardware is involved.
