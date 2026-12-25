# Drone camera library for Raspberry Pi 5

Turns a stereo camera on a drone into depth, position, maps and more, using ROS 2. You pick the features you want in one config file, and only those run.

- **Computer:** Raspberry Pi 5, 8 GB, with 64-bit Raspberry Pi OS. ROS 2 Jazzy runs in Docker.
- **Camera:** [Waveshare IMX219-83 stereo camera](https://www.waveshare.com/product/imx219-83-stereo-camera.htm)

**Status:** tested with made-up pictures on the Pi's processor type, not yet on a Pi with the real camera. This library reports what it sees. It doesn't steer the drone.

## Quick start

On the Pi, with [Docker installed and both cameras found](docs/guide.md#1-prepare-the-pi):

```bash
git clone https://github.com/Antonio9381/ultimateCameraRPI5waveshareDUALIMX219IMU.git
cd ultimateCameraRPI5waveshareDUALIMX219IMU
./docker.sh build --enable dashboard
./docker.sh run --disable depth --enable dashboard
```

Open `http://<pi-address>:8080` on a computer on the same network to see both cameras. Next, [calibrate](docs/guide.md#5-calibrate), which most of the features below need.

## Features

[Run each feature](docs/guide.md#run-each-feature) has the command for each of these.

| Feature | What it does |
|---|---|
| `depth` | Distance to everything in view |
| `slam` | Tracks the drone's position and builds a map |
| `obstacle_detection` | Distance to the nearest obstacle in each direction |
| `mapping_3d` | 3D map of the whole flight, saved to a file |
| `gate_detection` | Finds pink racing gates and their distance |
| `qr_codes` | Reads QR codes and measures where they are |
| `gesture_recognition` | Names hand gestures, such as a thumb up |
| `dashboard` | Web page to watch and control everything |

[Features](docs/guide.md#features) in the guide lists all of them, including the planned ones.

## Documentation

| Where | What |
|---|---|
| [docs/guide.md](docs/guide.md) | Setup, everyday use, every setting, problems and fixes |
| [dashboard/README.md](dashboard/README.md) | The web page |
| [todo.md](todo.md) | What is built and what still needs checking on the Pi |
| [research.md](research.md) | Why these tools and this camera setup |
| [CLAUDE.md](CLAUDE.md) | How the code fits together, for developers |

To add a feature, add a file to `features/`. To add a camera, add one to `cameras/`. The existing files show the format.
