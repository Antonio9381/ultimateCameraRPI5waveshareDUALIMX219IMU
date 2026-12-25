# Research: what the Waveshare dual IMX219 can do, and which tools to use

Researched 2026-12-25. Target: Raspberry Pi 5 8 GB, Raspberry Pi OS, ROS 2. First features: depth map, then SLAM.

Nothing here has been run on your Pi yet. Numbers are from the linked sources unless marked *calculated* or *judgment*.

## Short answer

| Rank | Tool | Gives you | Licence |
|---|---|---|---|
| 1 | [stereo_image_proc](https://github.com/ros-perception/image_pipeline) (part of image_pipeline) | Depth map and point cloud | BSD-3 |
| 2 | [RTAB-Map](https://github.com/introlab/rtabmap_ros) | Stereo SLAM: odometry, map, loop closure | BSD-3 |
| 3 | [OpenVINS](https://github.com/rpng/open_vins) | Light odometry from both cameras plus the IMU | GPL-3 |

- **Start with 1, then 2.** Both have ROS 2 Jazzy packages, so no code needs compiling.
- **Add 3 only if** RTAB-Map's own odometry is too slow or loses tracking in flight. RTAB-Map accepts odometry from another node, so it can be swapped in later.
- **Keep Raspberry Pi OS** and run ROS 2 Jazzy in Docker. You don't need to reinstall with Ubuntu.
- **Biggest risk:** the cameras have no documented hardware sync. Use software sync and measure it before trusting depth in flight.

"3 tools" was read as three overall, weighted toward depth and SLAM.

## The camera

The product name you gave matches Waveshare's **IMX219-83 Stereo Camera**: same dual 8 MP sensors, 83° view and motion sensor ([reseller listing](https://www.robotshop.com/products/waveshare-binocular-camera-module-dual-imx219-8-megapixels-stereo-vision-depth-vision), [Waveshare](https://www.waveshare.com/product/imx219-83-stereo-camera.htm)). The reseller page shows no model number, so check for "IMX219-83" on your board or order.

| Item | Value ([product page](https://www.waveshare.com/product/imx219-83-stereo-camera.htm), [wiki](https://www.waveshare.com/wiki/IMX219-83_Stereo_Camera)) |
|---|---|
| Sensors | 2 × Sony IMX219, 3280 × 2464 each |
| Distance between lenses | 60 mm |
| Field of view | 83° diagonal, 73° horizontal, 50° vertical |
| Lens | 2.6 mm, f/2.4, distortion under 1% |
| IMU | ICM20948: accelerometer, gyroscope, magnetometer |
| Pi 5 support | Listed on the product page. The wiki is older and says only Compute Modules work; your own test shows it works. |

### Sync

- Neither Waveshare page mentions hardware sync. Raspberry Pi documents wired sync only for its HQ and Global Shutter cameras, not the IMX219 ([docs](https://www.raspberrypi.com/documentation/computers/camera_software.html)). Treat hardware sync as unavailable.
- **Software sync is available.** One camera acts as server and the other adjusts its frame timing to match. Raspberry Pi says identical cameras on one Pi should match within "several tens of microseconds". It should work with any sensor whose driver controls frame duration correctly; the docs don't name the IMX219.
- Someone has measured a similar setup: [two IMX219s on a Pi 5](https://github.com/zmmmawzfl/pi5-stereo-perception-edge) had a median offset under 0.1 ms at 30 fps. That is one person's project, with separate cameras 80 mm apart.
- The IMX219 has a rolling shutter: rows are exposed one after another. Sync doesn't fix that. Fast turns and propeller vibration will still bend the image, so use short exposures and a damped mount.

### Use the right image mode

Ask for the **1640 × 1232** sensor mode and scale down to 640 × 480. The sensor's native 640 × 480 mode is heavily cropped, about a 2.5× zoom ([camera_ros](https://github.com/christianrauch/camera_ros)). In `camera_ros`, set `sensor_mode: "1640:1232"`, `width: 640`, `height: 480`.

### How far depth will work

*Calculated* for 640 × 480 with the full view, 60 mm between lenses, and a matching error of 0.25 to 0.5 pixel:

| Distance | Expected depth error |
|---|---|
| 1 m | 1 to 2 cm |
| 2 m | 4 to 8 cm |
| 3 m | 9 to 17 cm |
| 5 m | 24 to 48 cm |
| 10 m | 1 to 2 m |

The nearest measurable distance is about 0.4 m with a 64-pixel search range. Plan on useful obstacle depth to about 5 m. Calibration errors and blank walls make it worse.

## What the camera can do

| Function | Possible on a Pi 5? | Tool | Notes |
|---|---|---|---|
| Depth map, point cloud | Yes | stereo_image_proc | Good to about 5 m |
| Visual odometry | Yes | RTAB-Map `stereo_odometry` | Doesn't need the IMU |
| Odometry with the IMU | Likely, with setup work | OpenVINS | Needs careful camera and IMU calibration |
| SLAM | Yes, at a reduced rate | RTAB-Map | See the numbers below |
| Object detection and tracking | Yes, one camera is enough | [YOLO26n](https://docs.ultralytics.com/guides/raspberry-pi) | 65 ms per image on a Pi 5 (about 15 per second, before other work). AGPL-3 or paid licence. Built with [EfficientDet-Lite0](https://huggingface.co/litert-community/MediaPipe-ObjectDetector-EfficientDet-Lite0) instead, because its Apache 2.0 licence leaves your choice of licence open. |
| Gesture recognition | Yes | [MediaPipe](https://developers.google.com/edge/mediapipe/solutions/vision/gesture_recognizer) | People [run it on a Pi](https://randomnerdtutorials.com/install-mediapipe-raspberry-pi/). Speed not checked. |
| Face detection and recognition | Likely | [OpenCV Zoo](https://github.com/opencv/opencv_zoo) | Used by `face_recognition`: YuNet finds faces (MIT) and SFace compares them (Apache 2.0). On a Pi 4 they take 6 ms (160 × 120 picture) and 69 ms per face ([benchmark](https://github.com/opencv/opencv_zoo/blob/main/benchmark/README.md)). Speed on a Pi 5 not found. SFace learned from [public collections of web photos](https://arxiv.org/abs/2205.12010), so check that this suits you before selling a product with it. |

Running all of these at once is unlikely to fit on the Pi's four cores. Depth or SLAM plus one recognition feature is a sensible first target (*judgment*).

## Ranking

Scores are out of 5 and are *judgment* based on the evidence below. All four criteria count equally.

| | Performance | Size | Reliability | Ease of use | Total |
|---|---|---|---|---|---|
| 1. stereo_image_proc | 4 | 5 | 5 | 5 | **19** |
| 2. RTAB-Map | 3 | 3 | 4 | 5 | **15** |
| 3. OpenVINS | 5 | 4 | 3 | 2 | **14** |

RTAB-Map and OpenVINS are close. If CPU use matters most to you, OpenVINS moves up, but it gives position only, without a reusable map.

### 1. stereo_image_proc

- **Performance:** offers a fast matcher (block matching) and a smoother, slower one (SGBM). I found no trustworthy Pi 5 speed. In a quick test on a cloud server, block matching was about 2.3× faster, so start there.
- **Size:** 0.5 MB package ([arm64 build](https://conda.anaconda.org/robostack-jazzy/linux-aarch64/)), plus OpenCV and shared ROS packages.
- **Reliability:** the standard ROS stereo package, 983 stars, 124 contributors, still updated.
- **Ease of use:** `camera_ros` is made to work with it, and the same repo has the stereo calibration tool.

### 2. RTAB-Map

- **Performance:** a [Pi 5 benchmark](https://arxiv.org/pdf/2611.16472v1) measured 150 to 462 ms per frame for the full pipeline and 38 to 74 ms for odometry alone. It used 26 to 39% of the CPU. Those tests used a depth camera on a 16 GB Pi, in a deliberately heavy setup, so stereo results will differ.
- **Size:** about 14 MB for the core packages, without the viewers. Memory is the real cost: 147 MB to 2.3 GB in the benchmark, growing with the map. Set a memory limit.
- **Reliability:** 1.6k stars, actively maintained. It lost tracking in 6 of 18 benchmark runs, mostly at the lowest resolution or in scenes with little texture.
- **Ease of use:** `sudo apt install ros-jazzy-rtabmap-ros`, with stereo examples included.

### 3. OpenVINS

- **Performance:** the lightest in a [comparison on a laptop CPU](https://arxiv.org/pdf/2408.01716): 65% of one core, against 243% for VINS-Fusion and 401% for ORB-SLAM3. One [drone project](https://github.com/AnishShr/holybro_vio) targets stereo at 15 Hz on an Intel Atom board, which is an older low-power chip.
- **Size:** 0.29 GB of memory in that comparison. The source is about 2 MB without its test data.
- **Reliability:** 3.2k stars and widely used in research, but its last listed release was May 2023. The same drone project had to raise the IMU noise setting tenfold to stop its position sliding after landing.
- **Ease of use:** the hardest of the three. The official version doesn't build on Jazzy according to a user on [an open fix](https://github.com/rpng/open_vins/pull/556); that fix worked for them. It also needs the IMU driver described below.
- **Licence:** GPL-3. Keep it as an optional separate download if you want your repo under a permissive licence.

### Considered and not picked

- **[ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3):** faster than RTAB-Map on the Pi 5 (26 to 62 ms per frame). It was last released in 2021, has no official ROS 2 version, needs about 490 MB just to start, and is GPL-3.
- **[signalbotics/stereo-cam](https://github.com/signalbotics-admin/stereo-cam):** a ROS 2 package made for this exact camera. It has 3 stars, no IMU support and no published speeds, and is GPL-3. Useful to read, risky to depend on.
- **[pi5-stereo-perception-edge](https://github.com/zmmmawzfl/pi5-stereo-perception-edge):** the best reference for dual IMX219 capture on a Pi 5. It computes depth on another computer and shows no licence, so learn from it but don't copy its code.

## ROS 2 on Raspberry Pi OS

| Option | Verdict |
|---|---|
| **Raspberry Pi OS + Docker with ROS 2 Jazzy** | **Recommended.** Keeps your working camera setup. Two examples do this on a Pi 5: [se1exin](https://github.com/se1exin/camera_ros-in-docker-rpi5) and [nautilus-unipd](https://github.com/nautilus-unipd/raspberry-setup). |
| Ubuntu 24.04 + Jazzy | Best official ROS support, but you reinstall the Pi and must build Raspberry Pi's libcamera for full camera support. |
| ROS 2 directly on Raspberry Pi OS | Official support is build-from-source only ([REP 2000](https://reps.openrobotics.org/rep-2000/), for Bookworm). An [unofficial package source](https://github.com/rospian/rospian-repo) exists for the newer Trixie version. |

Inside Docker, `camera_ros` still needs Raspberry Pi's version of libcamera. The se1exin example builds it. Neither example lists the IMX219 as tested.

## The IMU needs its own node

The ICM20948 connects separately over I2C (SDA and SCL), not through the camera cables. The one ROS 2 driver I looked at, [icm20948-ros2](https://github.com/RealRobotics/icm20948-ros2), runs at 20 Hz and says to "expect nothing to work". OpenVINS setups use about 200 Hz, so plan to write a small IMU node. Depth and RTAB-Map can start without it.

## Suggested order

1. Get `camera_ros` publishing both cameras from Docker, in the 1640 × 1232 mode.
2. Turn on software sync and measure the time offset. Aim for under 1 ms (*judgment*).
3. Calibrate the pair with `camera_calibration`.
4. Run stereo_image_proc. Record its speed, CPU use and error at 1, 2, 3 and 5 m.
5. Run RTAB-Map with its own stereo odometry and a memory limit.
6. Write the IMU node. Try OpenVINS only if step 5 isn't good enough.

## Not confirmed

- Whether software sync works on this exact module, and whether `camera_ros` exposes it. `camera_ros` turns the camera's controls into settings, so it may, but its page doesn't mention sync.
- The real speed of any of the three tools on your Pi with this camera.
- The IMU's I2C address. `sudo i2cdetect -y 1` will show it; the driver above expects 0x68.
- Two sources couldn't be opened: a Raspberry Pi forum thread titled ["Unable to do stereo vision using imx219-83 Stereo Camera with Rpi5"](https://forums.raspberrypi.com/viewtopic.php?t=383923), which is worth reading yourself, and the ROS documentation site.
