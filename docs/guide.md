# Setup and configuration guide

This guide takes you from a bare Raspberry Pi 5 to a live depth map and SLAM (tracking the drone's position while building a map), then lists every setting you can change.

**What has been tested:** the software builds and passes its tests on GitHub's machines, which use the same processor type as the Pi, with made-up pictures. It hasn't been confirmed on a real Pi with the real camera. Numbers marked *calculated* come from the camera's specifications, not from a measurement.

**How to read the commands:** replace anything in `<angle brackets>`, brackets included. The table under the command lists what can go there. Run everything on the Pi, from the repo folder, unless a step says otherwise.

- **[Part 1: First-time setup](#part-1-first-time-setup)**, done once: [1. Prepare the Pi](#1-prepare-the-pi) · [2. Get the code](#2-get-the-code) · [3. Build](#3-build) · [4. Test the cameras](#4-test-the-cameras) · [5. Calibrate](#5-calibrate) · [6. Check depth](#6-check-depth) · [7. Try SLAM](#7-try-slam) · [8. Choose what starts](#8-choose-what-starts)
- **[Part 2: Each time you use it](#part-2-each-time-you-use-it)**: [Start](#start) · [Run each feature](#run-each-feature) · [What works before calibration](#what-works-before-calibration) · [Stop](#stop) · [When to repeat a setup step](#when-to-repeat-a-setup-step)
- **[Part 3: Configure](#part-3-configure)**: [Commands](#commands) · [config.yaml](#configyaml) · [Camera](#camera-settings) · [Mount](#mount-position) · [Features](#features) · [Depth](#depth-settings) · [SLAM](#slam-settings) · [Obstacle detection](#obstacle-detection-settings) · [Racing gates](#racing-gate-settings) · [3D mapping](#3d-mapping-settings) · [Dashboard](#dashboard-settings) · [QR codes](#qr-code-settings) · [Gestures](#gesture-settings) · [Objects](#object-recognition-and-tracking-settings) · [Face recognition](#face-recognition-settings)
- **More**: [Practise without a camera](#practise-without-a-camera) · [ROS 2 topics](#ros-2-topics) · [Problems and fixes](#problems-and-fixes)

---

# Part 1: First-time setup

Do these eight steps once for each drone. After that, go straight to [Part 2](#part-2-each-time-you-use-it).

You need:

- Raspberry Pi 5 with 64-bit Raspberry Pi OS and an internet connection
- Waveshare IMX219-83 stereo camera, with both cables connected to the Pi's two camera ports
- A printer, a ruler, and something flat and rigid such as glass or thick board
- A computer or phone on the same network, to open the web pages

## 1. Prepare the Pi

You can do all of this over SSH from your computer.

**Check that Pi OS is 64-bit.** This should print `aarch64`:

```bash
uname -m
```

**Check that the Pi sees both cameras.** The list should have two `imx219` entries, numbered 0 and 1:

```bash
rpicam-hello --list-cameras
```

If it shows fewer than two, open the Pi's boot settings with `sudo nano /boot/firmware/config.txt`. Change `camera_auto_detect=1` to `camera_auto_detect=0`, then add these lines at the end ([Waveshare's instructions](https://waveshare.com/wiki/Pi5-IMX219)):

```
dtoverlay=imx219,cam0
dtoverlay=imx219,cam1
```

Restart with `sudo reboot` and check again. If a camera is still missing, turn the Pi off and reseat its cable.

**Install Docker.** Docker runs ROS 2 in its own box, so Pi OS stays as it is:

```bash
curl -fsSL https://get.docker.com -o get-docker.sh
sudo sh get-docker.sh
sudo usermod -aG docker $USER
```

The last line lets you use Docker without `sudo`. Log out and back in for it to take effect, then check with `docker run --rm hello-world`.

## 2. Get the code

```bash
git clone https://github.com/Antonio9381/ultimateCameraRPI5waveshareDUALIMX219IMU.git
cd ultimateCameraRPI5waveshareDUALIMX219IMU
```

If you already have it, run `git pull` in that folder instead.

## 3. Build

This installs ROS 2, the camera driver and the features you name into one Docker image. Depth is always included, because `config.yaml` has it on. To get the main features in one go:

```bash
./docker.sh build --enable dashboard --enable slam --enable obstacle_detection --enable gate_detection --enable qr_codes --enable mapping_3d --enable gesture_recognition --enable object_tracking --enable face_recognition
```

With all of these, the image takes about 3.7 GB (*measured on GitHub's machines*). Building needs more free space than that.

The first build is slow because it compiles the camera driver. Later builds reuse most of it.

`--enable` here only *installs* a feature. What *starts* is decided by `config.yaml` and the options you give `run`. To keep the image smaller, leave out a feature you don't want.

**Each build replaces the last one**, so give the full list every time. The rest of this guide assumes you built the features you want to run. If one is missing, `run` stops with `is not installed`.

## 4. Test the cameras

Depth can't start until the cameras are calibrated, so start the cameras alone, with the web page:

```bash
./docker.sh run --disable depth --enable dashboard
```

Find the Pi's address by running `hostname -I` in a second terminal. Use the first address it prints, and open this on your computer:

```
http://<pi-address>:8080
```

Check three things:

1. **Both pictures arrive.** Under **Views**, choose **Left camera** in one view and **Right camera** in the other. The **Depth** view stays empty until you calibrate.
2. **The speed is right.** The status at the top should show about 15 pictures per second for each camera.
3. **Left is left.** Cover the lens on the drone's left side, as seen from behind the drone. The *left* picture should go dark.

If the right picture goes dark instead, swap the cameras in `config.yaml`:

```yaml
camera_params:
  left_camera: 1
  right_camera: 0
```

**The same check without the web page:** run `./docker.sh shell` in a second terminal, then:

```bash
ros2 topic hz /stereo/<side>/image_raw
```

| `<side>` | What it measures |
|---|---|
| `left` | Pictures per second from the left camera |
| `right` | Pictures per second from the right camera |

Press `Ctrl+C` in the first terminal when you are done. Calibration needs the cameras to be free. If you can't calibrate yet, see [What works before calibration](#what-works-before-calibration).

## 5. Calibrate

Depth works by comparing the two pictures. Calibration measures how each lens bends the picture and exactly how the two cameras sit relative to each other. Every camera is slightly different, so do this once for each one.

### Prepare the board

1. Print [checkerboard_a4.pdf](checkerboard_a4.pdf) on A4 at **100% scale**, not "fit to page".
2. Glue it to something flat and rigid. A bent board spoils the result.
3. Measure across several squares with a ruler and divide by the number of squares. It should be about 25 mm. Use your measured number, because an error here makes every distance wrong by the same percentage.

**No printer?** You can show the PDF on a tablet or a flat laptop screen instead. Turn the brightness up, avoid reflections, zoom until the whole board fills most of the screen, and don't zoom again. Measure the squares on the screen and use that number for `--square`. This hasn't been tried with this camera, so calibrate again with a printed board before you rely on the distances.

### Run it

```bash
./docker.sh calibrate --square <mm>
```

| `<mm>` | When |
|---|---|
| `25` | The squares measure exactly 25 mm |
| Your number, such as `24.6` | They measure anything else. Decimals are fine |

It prints a web address ending in `:8090`. Open it on your computer or phone. The page shows both cameras and tells you what to do.

1. Keep the camera still and move the **board**.
2. Hold the whole board in view of both cameras. Coloured lines appear on it when it is found.
3. Hold it still until the page says **Picture taken**, then move to a new place.
4. Follow the hints until every bar is full:

| Bar | What to do |
|---|---|
| Pictures | At least 20 pictures. More is better, up to 60 |
| Side to side | Move the board to the left and right edges |
| Up and down | Move it to the top and bottom |
| Near and far | Move it closer, then further away |
| Tilt | Turn one side towards the camera, then the top |

It calculates and saves by itself when all the bars are full. **Finish now** saves early, once you have 20 pictures. **Start again** throws the pictures away. Use bright, even light so the pictures aren't blurred.

### Check the result

| Result | Good | What it means if it isn't |
|---|---|---|
| Pictures line up to within | Under 0.5 pixels | 0.5 to 1.0 is saved but gives rougher depth. Above 1.0 isn't saved: check the board is flat and the light is good |
| Distance between the lenses | About 60 mm | More than 10% off isn't saved: check the `--square` number |
| Time between the left and right picture | As small as possible | A large gap hurts depth and SLAM while the drone moves. Write this number down |

The result goes into `calibration/left.yaml` and `calibration/right.yaml`, where `run` looks for it. If you calibrate again, the previous files are kept with `.bak` added. They belong to this one camera and aren't uploaded to GitHub.

**Calibrate again if** a lens is knocked or refocused, or if you change `width`, `height`, `sensor_mode`, or which camera is left and right.

### All calibration options

```bash
./docker.sh calibrate --square <mm> <option>
```

| `<option>` | What it does | Default |
|---|---|---|
| `--board <columns>x<rows>` | For a different checkerboard. Count the inner corners, where four squares meet, not the squares. The two numbers must differ | `8x6` |
| `--port <number>` | Use another port for the web page, if 8090 is taken | `8090` |
| `--config <file>` | Use another config file | `config.yaml` |
| `--output <folder>` | Save somewhere else, for a trial. `run` won't use those files | `calibration/` |

## 6. Check depth

Depth is already on in `config.yaml`. Start it with the web page:

```bash
./docker.sh run --enable dashboard
```

Open `http://<pi-address>:8080`, choose **Depth** under **Views**, and click any spot to read its distance. The **3D view** shows the same depth as points.

**Check it with a tape measure.** Point the camera at something with texture, such as a bookshelf, and compare:

| Real distance | Expected error (*calculated*) |
|---|---|
| 1 m | 1 to 2 cm |
| 2 m | 4 to 8 cm |
| 3 m | 9 to 17 cm |
| 5 m | 24 to 48 cm |

If every distance is wrong by the same percentage, the `--square` number was wrong. Blank walls give gaps, because there is nothing to match between the two pictures. To improve the picture, see [Depth settings](#depth-settings).

## 7. Try SLAM

First tell it where the camera sits on the drone, in [Mount position](#mount-position). Then:

```bash
./docker.sh run --enable slam --enable dashboard
```

Move the camera slowly around a textured, well-lit room and return to where you started. **Position and map** on the web page shows the path, which should end close to its start.

**Your map is saved** in `data/rtabmap.db` and the next run adds to it. To start a new map, stop everything and delete the file:

```bash
sudo rm data/rtabmap.db
```

To find your position in a finished map without changing it:

```bash
./docker.sh run --enable slam --set slam.localization=true
```

## 8. Choose what starts

So far you turned features on by hand with `--enable`. To have them start every time, open the config with `nano config.yaml` and set `enabled: true` for each one you want:

```yaml
features:
  depth:
    enabled: true
  slam:
    enabled: true
  dashboard:
    enabled: true
```

Change only the `enabled` lines and leave the `params` under them as they are. Check that nothing is missing:

```bash
./docker.sh run --check
```

It should end with `Ready to start.` Setup is finished.

---

# Part 2: Each time you use it

## Start

1. Turn on the Pi and connect to it from your computer. Use your own user name and the Pi's address:

   ```bash
   ssh <user>@<pi-address>
   ```

2. Go to the repo folder:

   ```bash
   cd ultimateCameraRPI5waveshareDUALIMX219IMU
   ```

3. Start everything that is on in `config.yaml`:

   ```bash
   ./docker.sh run
   ```

4. If the dashboard is on, open `http://<pi-address>:8080` on your computer.

Keep the terminal open while you use it. It doesn't start by itself when the Pi turns on.

**To change something for this run only,** add options. They don't edit `config.yaml`:

```bash
./docker.sh run <options>
```

| `<options>` | What it does |
|---|---|
| `--enable slam` | Also starts SLAM |
| `--disable depth` | Leaves depth off |
| `--set camera.fps=10` | Changes one setting |

[Launcher options](#launcher-options) has the full list.

## Run each feature

Run one of these at a time, then open `http://<pi-address>:8080`. `Ctrl+C` stops it. Gestures, objects, tracking, faces and the cameras on their own work straight away. The others need [calibration](#5-calibrate) first.

| Feature | Command | What you should see |
|---|---|---|
| Cameras only | `./docker.sh run --disable depth --enable dashboard` | **Views**: Left camera and Right camera |
| [Depth](#depth-settings) | `./docker.sh run --enable dashboard` | **Views**: Depth. Click a spot for its distance |
| [SLAM](#slam-settings) | `./docker.sh run --disable depth --enable slam --enable dashboard` | **Position and map**: the path grows as you move |
| [Obstacles](#obstacle-detection-settings) | `./docker.sh run --enable obstacle_detection --enable dashboard` | **3D view**: `/obstacles/points`. The distances are in `/obstacles/scan` |
| [3D mapping](#3d-mapping-settings) | `./docker.sh run --disable depth --enable mapping_3d --enable dashboard` | **3D view**: 3D map of the whole flight. The file is saved in `data/maps/` |
| [Racing gates](#racing-gate-settings) | `./docker.sh run --disable depth --enable gate_detection --enable dashboard` | **Views**: `/gate/image`. Set your gate's size first |
| [QR codes](#qr-code-settings) | `./docker.sh run --disable depth --enable qr_codes --enable dashboard` | **Views**: `/qr_codes/image`. Set your code's size first |
| [Gestures](#gesture-settings) | `./docker.sh run --disable depth --enable gesture_recognition --enable dashboard` | **Views**: `/gesture_recognition/image`. Hold a hand up to the left camera |
| [Object recognition](#object-recognition-and-tracking-settings) | `./docker.sh run --disable depth --enable image_recognition --enable dashboard` | **Views**: `/image_recognition/image`. Boxes with names |
| [Object tracking](#object-recognition-and-tracking-settings) | `./docker.sh run --disable depth --enable object_tracking --enable dashboard` | **Views**: `/object_tracking/image`. Follows people, with a thick orange box on the target |
| [Faces](#face-recognition-settings) | `./docker.sh run --disable depth --enable face_recognition --enable dashboard` | **Views**: `/face_recognition/image`. Everyone is `unknown` until you enrol them |

`--disable depth` saves work for the Pi when the feature doesn't use the depth map. To run several features together, put their `--enable` options in one command and leave out `--disable depth` if one of them needs depth. How many the Pi can run at once hasn't been measured.

## What works before calibration

Until `calibration/left.yaml` and `calibration/right.yaml` exist, a feature that needs them stops the launcher with `Calibration file is missing`. The [Features](#features) table shows which ones do. You can still:

1. **Check both cameras**, their speed, and left and right, as in [step 4](#4-test-the-cameras).
2. **Try the dashboard** with the live camera pictures.
3. **Try gestures, objects, tracking and faces** with the real camera, using the commands in [Run each feature](#run-each-feature). Tracking gives no distances yet.
4. **Try depth, obstacles, SLAM and 3D mapping on the Pi with made-up pictures.** This tests the software and shows how fast the Pi is. See [Practise without a camera](#practise-without-a-camera).
5. **Practise calibrating** with a made-up checkerboard, in the same section.

[Test day](test-day.md) puts these in order, with what to write down.

## Stop

1. Press `Ctrl+C` in the terminal where it is running, and wait for it to finish. This gives SLAM time to save its map.
2. Turn the Pi off with `sudo shutdown -h now` before you unplug it.

## When to repeat a setup step

| What happened | What to do |
|---|---|
| You changed a setting's value | Stop, then start again |
| You turned on a feature that wasn't in the last build | [Build](#3-build) again |
| You want the newest code | `git pull`, then [build](#3-build) again |
| A lens was knocked or refocused | [Calibrate](#5-calibrate) again |
| You changed `width`, `height`, `sensor_mode`, or which camera is left and right | [Calibrate](#5-calibrate) again |
| You moved the camera on the drone | Update the [mount position](#mount-position) |
| You are flying somewhere new | Start a new map, as in [step 7](#7-try-slam), or give it its own [`database_path`](#slam-settings) |

---

# Part 3: Configure

## Commands

```bash
./docker.sh <action> <options>
```

| `<action>` | What it does | Options it takes |
|---|---|---|
| `build` | Installs what the config needs | [Launcher options](#launcher-options) |
| `run` | Starts everything that is on | [Launcher options](#launcher-options) |
| `calibrate` | Makes the calibration files | [Calibration options](#all-calibration-options) |
| `enroll` | Photographs a person for [face recognition](#face-recognition-settings) | The person's name |
| `shell` | Opens a terminal with the `ros2` command | None |

If several drones share a network, give each one its own number so their pictures don't mix. Use the same number for `run` and `shell`:

```bash
ROS_DOMAIN_ID=<number> ./docker.sh run
```

| `<number>` | Meaning |
|---|---|
| `0` | The default |
| `1` to `101` | A separate group. Only programs with the same number see each other |

### Launcher options

```bash
./docker.sh run <options>
```

You can combine these. They last for one run and never edit `config.yaml`.

| `<options>` | What it does | Example |
|---|---|---|
| `--enable <feature>` | Turns a feature on | `--enable slam` |
| `--disable <feature>` | Turns a feature off | `--disable depth` |
| `--set <feature>.<setting>=<value>` | Changes a feature's setting | `--set depth.disparity_range=96` |
| `--set camera.<setting>=<value>` | Changes a camera setting | `--set camera.fps=10` |
| `--camera-only` | Turns every feature off | `--camera-only` |
| `--config <file>` | Uses another config file from the repo folder | `--config my_drone.yaml` |

To change several things, repeat the option: `--enable slam --enable dashboard`.

These print something and stop, without starting anything:

| Option | What it prints |
|---|---|
| `--list` | Every camera and feature, with their settings and defaults |
| `--check` | Whether everything is ready, or what is missing |
| `--dry-run` | The exact ROS 2 commands it would start. Useful for learning ROS 2 |
| `--packages` | The ROS 2 packages the config needs |

## config.yaml

This file decides what runs. Edit it with `nano config.yaml`, then start `run` again.

```yaml
camera: <camera>

camera_params:
  <setting>: <value>

mount: {x: 0.0, y: 0.0, z: 0.0, roll: 0.0, pitch: 0.0, yaw: 0.0}

features:
  <feature>:
    enabled: <true or false>
    params:
      <setting>: <value>
```

Anything you leave out uses its default. Indent with spaces, not tabs. A misspelled setting stops the launcher with a message that lists the correct names.

| `<camera>` | What it is |
|---|---|
| `waveshare_imx219_83` | The Waveshare IMX219-83 stereo camera |
| `test_pattern` | Made-up pictures, for [practising without a camera](#practise-without-a-camera) |

**One file per drone:** copy the file with `cp config.yaml my_drone.yaml` and add `--config my_drone.yaml` to `build`, `run` and `calibrate`. This also keeps your changes out of the way of `git pull`.

## Camera settings

These go under `camera_params`, or after `--set camera.` for one run.

| Setting | Default | What it does |
|---|---|---|
| `left_camera` | `0` | Number of the left camera, from `rpicam-hello --list-cameras` |
| `right_camera` | `1` | Number of the right camera. Swap the two if left and right are reversed |
| `width`, `height` | `640`, `480` | Picture size. Bigger shows more detail but makes everything slower. **Calibrate again after a change** |
| `fps` | `15` | Pictures per second. Higher follows fast movement better and uses more CPU |
| `sensor_mode` | `"1640:1232"` | Which part of the sensor is used. Keep the quotes. **Calibrate again after a change** |
| `format` | `BGR888` | How colours are stored. Leave it as it is |

**Good picture sizes** have the same shape as the sensor (4:3), so nothing is cropped:

| `width` × `height` | Use it for |
|---|---|
| `320` × `240` | Speed, when the Pi can't keep up. Depth is rougher |
| `640` × `480` | The starting point |
| `1280` × `960` | Detail. It has four times the pixels, so expect it to be much slower. Double `disparity_range` too |

**Sensor modes** (*speeds calculated from the [camera's Linux driver](https://github.com/raspberrypi/linux/blob/rpi-6.12.y/drivers/media/i2c/imx219.c)*):

| `sensor_mode` | View | Highest `fps`, about |
|---|---|---|
| `"1640:1232"` | Everything the lens sees. Recommended | 41 |
| `"3280:2464"` | Everything, at full detail. Only useful for very large pictures | 21 |
| `"1920:1080"` | Middle 59% of the width | 47 |
| `"640:480"` | Middle 39% of the width, like zooming in | Over 100 |

The camera can deliver these speeds, but depth and SLAM may not keep up with them on the Pi.

## Mount position

`mount` says where the camera sits, measured from the drone's centre. SLAM uses it to report the drone's position instead of the camera's. You don't need to calibrate again after changing it.

| Setting | Unit | Positive means |
|---|---|---|
| `x` | metres | Forward of the centre |
| `y` | metres | Left of the centre |
| `z` | metres | Above the centre |
| `roll` | radians | Tilted to the right |
| `pitch` | radians | Looking down |
| `yaw` | radians | Turned to the left |

Radians are degrees × 0.01745. A camera 10 cm forward, 2 cm below the centre and looking 20° down is:

```yaml
mount: {x: 0.10, y: 0.0, z: -0.02, roll: 0.0, pitch: 0.349, yaw: 0.0}
```

## Features

Use these names in `config.yaml`, `--enable`, `--disable` and `--set`.

| `<feature>` | What it does | Needs calibration | In `config.yaml` |
|---|---|---|---|
| `depth` | Distance to everything in view, as a picture and as 3D points | Yes | On |
| `slam` | Tracks the drone's position and builds a map | Yes | Off |
| `gate_detection` | Finds pink racing gates and their distance, fast | Yes | Off |
| `mapping_3d` | Builds a 3D map of the whole flight and saves it to a file. Starts `slam` itself | Yes | Off |
| `dashboard` | Web page to watch and control everything | No | Off |
| `obstacle_detection` | Distance to the nearest obstacle in each direction. Starts `depth` itself | Yes | Off |
| `qr_codes` | Reads QR codes and measures where they are | Yes | Off |
| `gesture_recognition` | Names hand gestures, such as a thumb up | No | Off |
| `image_recognition` | Names the objects in the picture and puts a box around each | No | Off |
| `object_tracking` | Follows the objects you choose. Starts `image_recognition` itself | No, but distances need it | Off |
| `face_recognition` | Names the people you have enrolled | No | Off |
| `rectify` | Straightens the pictures. Depth and SLAM start it themselves, so you don't need to | Yes | Not listed |

This library doesn't steer the drone.

## Depth settings

These go under `features: depth: params:`. For one run:

```bash
./docker.sh run --set depth.<setting>=<value>
```

| `<setting>` | Default | `<value>` | What it does |
|---|---|---|---|
| `stereo_algorithm` | `0` | `0` or `1` | `0` is faster. `1` is smoother and slower |
| `disparity_range` | `64` | Multiple of 16, from 32 | How close it can see. Higher sees closer but is slower |
| `correlation_window_size` | `15` | Odd number, 5 to 255 | Size of the patch it compares. Higher is smoother but loses small objects |
| `uniqueness_ratio` | `15.0` | 0 to 100 | How sure a match must be. Higher removes more wrong distances but leaves more gaps |
| `texture_threshold` | `10` | 0 to 10000 | How much texture a spot needs. Higher removes more noise on blank surfaces. Only used by algorithm `0` |
| `speckle_size` | `100` | 0 to 1000 | Removes isolated patches smaller than this many pixels. `0` keeps them all |

**Nearest distance it can measure** (*calculated*):

| `disparity_range` | At 640 × 480 | At 1280 × 960 |
|---|---|---|
| `32` | 0.85 m | 1.70 m |
| `64` | 0.42 m | 0.85 m |
| `96` | 0.28 m | 0.57 m |
| `128` | 0.21 m | 0.42 m |

**What to change when depth looks wrong**

| You see | Try |
|---|---|
| Close objects missing | `disparity_range` 96 or 128 |
| Speckles and flying dots | `uniqueness_ratio` 20 to 25, or `speckle_size` 200 |
| Too many gaps | `uniqueness_ratio` 5 to 10, or `stereo_algorithm` 1 |
| Thin objects disappear | `correlation_window_size` 9 or 11 |
| Too slow | `stereo_algorithm` 0, a lower `fps`, or a smaller picture |

Change one at a time. The easiest way is on the dashboard, where you see the effect straight away.

## SLAM settings

These go under `features: slam: params:`. For one run:

```bash
./docker.sh run --enable slam --set slam.<setting>=<value>
```

| `<setting>` | Default | `<value>` | What it does |
|---|---|---|---|
| `localization` | `false` | `true` or `false` | `false` builds or extends the map. `true` finds the position in a saved map without changing it |
| `database_path` | `~/.ros/rtabmap.db` | `~/.ros/<name>.db` | Which map file to use. Give each place its own name. The file appears in the repo's `data/` folder |
| `max_places` | `600` | Whole number, 0 or more | How many places SLAM keeps in memory. It adds up to one a second while moving. `0` means no limit |
| `max_sync_gap` | `0.02` | Seconds, above 0 | Longest time allowed between the left and right picture. Pairs further apart are skipped |

Keep `database_path` inside `~/.ros/`. Most other places inside Docker are deleted when it stops.

**About `max_places`:** without a limit, memory grows for as long as the drone explores, by 1 to 1.5 MB for each place (*measured on a PC with made-up pictures*). At 600 that is up to about 1 GB. Older places stay in the map file, and SLAM can load them again when the drone comes back. Meanwhile they disappear from SLAM's own map topics, such as `/rtabmap/map`, so use [3D mapping](#3d-mapping-settings) to see the whole flight.

If SLAM gets no pictures, compare `max_sync_gap` with the time that calibration reported. That report is in milliseconds: 0.02 seconds is 20 ms. Raising the setting lets SLAM run, but makes it less accurate while moving.

## Obstacle detection settings

It splits the camera's view into directions, like slices of a cake, and reports the nearest obstacle in each one. For one run:

```bash
./docker.sh run --enable obstacle_detection --set obstacle_detection.<setting>=<value>
```

| `<setting>` | Default | `<value>` | What it does |
|---|---|---|---|
| `max_range` | `5.0` | Metres, above `min_range` | Ignores anything further away. Depth is rough beyond 5 m |
| `min_range` | `0.2` | Metres, above 0 | Ignores anything closer, such as the drone's own parts |
| `sector_degrees` | `5.0` | 1 to 45 | Width of one direction. Smaller says more exactly where an obstacle is |
| `height_above` | `0.3` | Metres, 0 or more | How far above the drone's centre something still counts as in the way |
| `height_below` | `0.3` | Metres, 0 or more | The same, below the drone's centre. Too much, and the floor counts as an obstacle |
| `min_points` | `40` | Whole number, 1 or more | How many depth pixels must agree. Lower finds thinner things but gives more false alarms |

Set the [mount position](#mount-position) first. Distances are measured from the drone's centre, not from the camera or the propellers.

**Read the result** in a second terminal, after `./docker.sh shell`:

```bash
ros2 topic echo /obstacles/scan --once
```

`ranges` lists the directions from right to left. The first is at `angle_min`, and each next one is `angle_increment` further left, in radians. Straight ahead is 0.

| Value | Meaning |
|---|---|
| A number | Metres to the nearest obstacle |
| `.inf` | Clear up to `max_range` |
| `.nan` | **Unknown. Don't treat it as clear** |

**What it can't see**

- Blank walls, glass and dark places give no depth, so they show as unknown.
- The camera looks only forward. Nothing is reported behind, beside, above or below the drone.
- The left edge of the view, about 7° at the default settings (*calculated*), is always unknown, because the right camera can't see it. A higher `disparity_range` makes that strip wider.
- Things closer than the [nearest distance depth can measure](#depth-settings), 0.42 m by default, usually show as unknown.
- Heights are measured from the drone's own tilt. When it leans forward, the floor ahead can count as an obstacle.

## Racing gate settings

Finds a gate by its pink colour in the left picture, and works out the distance from the gate's real size. It works with a pink patch in each corner or with a whole pink frame. It has been tested with drawn gates only.

**1. Measure your gate** from outer pink edge to outer pink edge, and put the size in `config.yaml`. If the size is 10% wrong, every distance is 10% wrong.

```yaml
  gate_detection:
    enabled: true
    params:
      gate_width: 1.5
      gate_height: 1.5
```

**2. Start it:**

```bash
./docker.sh run --disable depth --enable gate_detection --enable dashboard --set camera.fps=<fps>
```

| `<fps>` | When |
|---|---|
| `15` | First tests by hand |
| `40` | Fast flight. At 10 m/s the drone moves 25 cm between pictures, instead of 67 cm at 15 |

**3. Set the colour.** On the web page, pick `/gate/image` under **Views**. Everything that counts as pink is bright green, and a found gate has a white outline and its distance. Change the settings below until only the gate is green.

**4. Check it with a tape measure** at a few distances.

These go under `features: gate_detection: params:`. For one run, use `--set gate_detection.<setting>=<value>`:

| `<setting>` | Default | `<value>` | What it does |
|---|---|---|---|
| `gate_width`, `gate_height` | `1.5`, `1.5` | Metres, 0.05 to 20 | The gate's size between the outer edges of the pink parts |
| `hue_min`, `hue_max` | `290`, `345` | 0 to 360 | The range of colours that count as pink, in degrees on a colour wheel. Purple is about 280, pink 330 and red 360. If `hue_min` is the larger one, the range passes through red |
| `saturation_min` | `80` | 0 to 255 | Raise it to ignore pale colours. Lower it if the gate looks washed out |
| `brightness_min` | `70` | 0 to 255 | Raise it to ignore dark colours. Lower it in poor light |
| `min_area` | `12` | Pixels, 1 to 10000 | Smaller pink spots are ignored. Raise it if specks are picked up. Lower it to see gates further away |

**Using the result in your flight program**

- `/gate/pose` is measured from the left camera: `x` is to the right, `y` is down and `z` is forward, in metres. Use its `frame_id` with ROS 2's `tf2` to turn it into the drone's own directions.
- Its time is when the picture was taken, so you can allow for how far the drone has moved since.
- `/gate/distance` is sent for every picture. If it stops completely, the camera or this feature has stopped.
- Results aren't smoothed. The flight program should ignore sudden jumps.
- Every 10 seconds the terminal shows the pictures per second, and the time from taking the picture to the result.

**What it can't do yet**

- All four corners must be in view. With a 1.5 m gate straight ahead, that ends about 1.4 m away (*calculated*), so the drone flies the last part without it.
- If two gates touch or overlap in the picture, their pink can run together. It then usually reports no gate, or is less exact.
- A gate that isn't square needs the drone to roll less than 45°. A square gate gives the right position at any roll, but not the right direction.
- Fast movement blurs and bends the picture. Start slowly, because the safe speed hasn't been measured.

## 3D mapping settings

It collects everything SLAM has seen into one 3D map, and saves it as a file you can open on your computer. For one run:

```bash
./docker.sh run --enable dashboard --enable mapping_3d --set mapping_3d.<setting>=<value>
```

| `<setting>` | Default | `<value>` | What it does |
|---|---|---|---|
| `voxel_size` | `0.05` | Metres, 0.05 or more | Distance between points. Higher makes a smaller, rougher map |
| `max_points` | `2000000` | Whole number, 1000 or more | Most points kept. When the map is full, it loses detail everywhere instead of growing or losing an area |
| `publish_every` | `2.0` | Seconds, 0.1 or more | Shortest time between updates of the live map |
| `save_every` | `60.0` | Seconds, 0 or more | How often the file is updated. It is also saved when you stop. `0` saves only when you ask |
| `save_folder` | `~/.ros/maps` | `~/.ros/<folder>` | Where the files go. `~/.ros` is the repo's `data/` folder |

**See it live:** on the dashboard, pick **3D map of the whole flight** in the 3D view.

**Open the file:** look in `data/maps/`. Each run gets its own file, named after the time of its first save, in UTC. If SLAM loses its position and starts an unconnected map, that map gets a file of its own. Copy one to your computer, and open it with [CloudCompare](https://www.cloudcompare.org/) or [MeshLab](https://www.meshlab.net/), which are free:

```bash
scp <user>@<pi-address>:ultimateCameraRPI5waveshareDUALIMX219IMU/data/maps/<file>.ply .
```

**Save right now**, in a second terminal after `./docker.sh shell`:

```bash
ros2 service call /mapping_3d/save std_srvs/srv/Trigger
```

**Memory:** the node used at most 350 MB with a full map of 2,000,000 points (*measured on a PC*).

**What to expect:** the map is only as good as the depth and position behind it. Points further than 5 m from the camera are left out. Things that move leave traces. The points are shades of grey, not colour.

## Dashboard settings

These go under `features: dashboard: params:`. For one run:

```bash
./docker.sh run --enable dashboard --set dashboard.<setting>=<value>
```

| `<setting>` | Default | `<value>` | What it does |
|---|---|---|---|
| `port` | `8080` | A free port, such as `8081` | The number at the end of the web address |
| `max_fps` | `10` | Whole number, 1 or more | Most pictures per second sent for each view. Lower it on slow Wi-Fi |
| `allow_control` | `true` | `true` or `false` | `false` makes the page view-only |

**There is no password.** Anyone on the same network can open the page, and can change settings unless `allow_control` is `false`.

Changes made on the page last until you stop `run`. **Keep these settings** shows them as text to paste into your config file. That text leaves out `mount`, so keep your own `mount` line. More in the [dashboard README](../dashboard/README.md).

## QR code settings

Reads every QR code in the left picture. It works out where each one is from the size it was printed at. It has been tested with drawn codes only.

**1. Measure your code** across its black area, without the white margin. All codes in view must be the same size. If the size is 10% wrong, every distance is 10% wrong. Keep a white margin at least four small squares wide around the code.

**2. Start it:**

```bash
./docker.sh run --disable depth --enable qr_codes --enable dashboard --set qr_codes.size=<metres>
```

**3. Check it.** On the web page, pick `/qr_codes/image` under **Views**. Each code has a green outline with its text and distance. Compare the distance with a tape measure.

These go under `features: qr_codes: params:`. For one run, use `--set qr_codes.<setting>=<value>`:

| `<setting>` | Default | `<value>` | What it does |
|---|---|---|---|
| `size` | `0.10` | Metres, above 0 | Width of the code's black area |
| `max_fps` | `10.0` | Above 0 | Most pictures read per second. Lower it to use less CPU |

**How far away it can read** (*from drawn pictures, for a 10 cm code turned slightly away*):

| Text in the code | At 640 × 480 | At 1280 × 960 |
|---|---|---|
| Short, about 12 letters | 1.0 m | 2.0 m |
| A web address, about 40 letters | 0.8 m | 1.6 m |

A code twice as wide can be read from twice as far. Short text helps too, because it needs fewer squares. Blur, poor light and steep angles shorten these distances.

**Using the result in your own program**

- `/qr_codes/detections` is a `vision_msgs/Detection3DArray`. For each code, `results[0].hypothesis.class_id` is the text and `results[0].pose.pose` is where it is.
- The position is the code's centre, measured from the left camera: `x` is to the right, `y` is down and `z` is forward, in metres.
- The direction the code faces is less exact than its position, most of all when it is small in the picture.
- An empty list means no code was seen. If messages stop completely, the camera or this feature has stopped.
- Anyone can print a QR code. Check the text before your program acts on it.

## Gesture settings

Finds hands in the left picture and names the gesture each one makes. It needs no calibration. It has been tested with photos of hands, not with the real camera.

**It only reports the gesture. It doesn't steer the drone.** Try gestures with the propellers off.

**1. Start it:**

```bash
./docker.sh run --disable depth --enable gesture_recognition --enable dashboard
```

**2. Check it.** On the web page, pick `/gesture_recognition/image` under **Views**. Hold a hand up to the left camera. It is drawn in green with the gesture's name.

| Name | Gesture | Works up to about |
|---|---|---|
| `thumb_up` | Fist with the thumb up | 1.5 m |
| `thumb_down` | Fist with the thumb down | 0.6 m |
| `open_palm` | Flat hand, fingers spread | 1.5 m |
| `closed_fist` | Fist | 1.5 m |
| `pointing_up` | Index finger up | 2 m |
| `victory` | Index and middle finger up in a V | 2 m |
| `i_love_you` | Thumb, index and little finger out | Not tested |
| `none` | No hand, or no gesture it knows | |

The distances are *calculated* from photos shrunk to the size a hand has at 640 × 480. Blur, gloves and poor light shorten them. A larger picture size helps little, because the picture is shrunk for the model anyway. A hand turned on its side can give `none`.

These go under `features: gesture_recognition: params:`. For one run, use `--set gesture_recognition.<setting>=<value>`:

| `<setting>` | Default | `<value>` | What it does |
|---|---|---|---|
| `max_hands` | `2` | Whole number, 1 to 10 | Most hands followed at once. `1` uses less CPU once a hand is found, but it can stay on the wrong hand |
| `max_fps` | `10.0` | Above 0 | Most pictures checked per second. Lower it to use less CPU |
| `hold_time` | `0.5` | Seconds, 0 to 60 | How long a gesture must last before it counts. Higher avoids accidents but reacts later |
| `min_confidence` | `0.5` | 0 to 1 | How sure it must be. Higher gives fewer wrong gestures but misses more |

**Using the result in your own program**

- `/gesture_recognition/gesture` is a `std_msgs/String` with one of the names above. It changes only after the new gesture has lasted for `hold_time`. The same goes for `none`, so a gesture is still reported for that long after the hand is gone.
- With several hands, it reports the largest one that makes a gesture. It doesn't know whose hand it is, so anyone in view can give a gesture.
- `/gesture_recognition/detections` is a `vision_msgs/Detection2DArray` with every hand, straight from each picture. `results[0].hypothesis` has the name and score, and `bbox` is in pixels.
- Both are sent for every picture checked, even without a hand. If they stop completely, the camera or this feature has stopped.

## Object recognition and tracking settings

`image_recognition` names what the left camera sees and draws a box around it. `object_tracking` follows the kinds of object you choose. It gives each one a number, and picks one as the **target**. They have been tested with pictures of a person and a cat, not with the real camera.

**1. Start it:**

```bash
./docker.sh run --enable object_tracking --enable dashboard --set object_tracking.objects=<objects>
```

**Before calibration,** add `--disable depth` to the `run` command. Tracking then works without distances.

| `<objects>` | What it follows |
|---|---|
| `person` | People. This is the default |
| `person,dog,car` | Several kinds, separated by commas |
| `"cell phone"` | A name with a space needs quotes here |
| `all` | Everything it can name |

**Names you can use:** person, bicycle, car, motorcycle, airplane, bus, train, truck, boat, traffic light, fire hydrant, stop sign, parking meter, bench, bird, cat, dog, horse, sheep, cow, elephant, bear, zebra, giraffe, backpack, umbrella, handbag, tie, suitcase, frisbee, skis, snowboard, sports ball, kite, baseball bat, baseball glove, skateboard, surfboard, tennis racket, bottle, wine glass, cup, fork, knife, spoon, bowl, banana, apple, sandwich, orange, broccoli, carrot, hot dog, pizza, donut, cake, chair, couch, potted plant, bed, dining table, toilet, tv, laptop, mouse, remote, keyboard, cell phone, microwave, oven, toaster, sink, refrigerator, book, clock, vase, scissors, teddy bear, hair drier, toothbrush.

**2. Check it.** On the web page, pick `/object_tracking/image` under **Views**. The target has a thick orange box and the others a thin green one. The distance shows only while `depth` is on, which needs calibration. Leaving depth off also uses less CPU.

These go under `features: image_recognition: params:`. For one run, use `--set image_recognition.<setting>=<value>`:

| `<setting>` | Default | `<value>` | What it does |
|---|---|---|---|
| `max_fps` | `10.0` | Above 0 | Most pictures looked at per second. Lower it to use less CPU. Tracking gets less reliable with fewer |
| `min_score` | `0.4` | Between 0 and 1 | How sure it must be. Raise it if it sees things that aren't there, lower it if it misses things |
| `threads` | `2` | 1 to 4 | Processor cores it may use. More is faster but leaves less for depth and SLAM |

These go under `features: object_tracking: params:`:

| `<setting>` | Default | `<value>` | What it does |
|---|---|---|---|
| `objects` | `person` | See the first table | What to follow |
| `lost_time` | `1.0` | Seconds, 0 or more | How long an object may be out of sight and keep its number |

**How the target is chosen:** it takes the object that looks biggest, and keeps it until it has been out of sight for longer than `lost_time`. Then it chooses again. It can't yet recognise one particular person.

**What to expect**

- An object must be large enough in the picture. In a test, a person seen from the waist up was found at 80 pixels tall but not at 60. At 640 × 480, a standing adult is 80 pixels tall at about 9 m (*calculated*).
- It sometimes gives a wrong name. In the same test it took an astronaut's helmet for a computer mouse.
- Two similar objects that cross can swap numbers. Fast turns of the drone can also make it lose one.
- People seen from high above are probably harder to recognise, because the model learned mostly from pictures taken at eye level.

**Using the result in your own program**

- `/image_recognition/detections`, `/object_tracking/tracks` and `/object_tracking/target` are all `vision_msgs/Detection2DArray`. For each object, `bbox` is its box in pixels and `results[0].hypothesis` has its name (`class_id`) and score.
- In the two tracking topics, `id` is the object's number and `results[0].pose.pose.position` is where it is, measured from the left camera: `x` is to the right, `y` is down and `z` is forward, in metres. All three are `nan` when the distance isn't known.
- `/object_tracking/target` holds one object, or none while the target is out of sight. Your program must then stop following, not repeat the last position.
- An empty list means nothing was seen. If messages stop completely, the camera or this feature has stopped.

## Face recognition settings

Names the people you have enrolled, and calls everyone else `unknown`. It uses the left camera and doesn't need calibration. It has been tested with photos on a PC only.

**1. Start it:**

```bash
./docker.sh run --disable depth --enable face_recognition --enable dashboard
```

**2. Enrol a person.** Ask them first. Leave `run` on, and use a second terminal:

```bash
./docker.sh enroll "<name>"
```

| `<name>` | Example |
|---|---|
| Any name of up to 60 letters, without `/`. Not `unknown` | `"Ana"`, `"Ana María"` |

The person stands within about 1 m of the camera, alone in the picture, and follows the instructions in the terminal. It takes five photos. Run it again with the same name to add more, for example with glasses.

You can also copy your own `.jpg` or `.png` photos into `faces/<name>/` on the Pi. Each must show one clear face. The terminal running `run` says which photos it can't use.

**3. Check it.** On the web page, pick `/face_recognition/image` under **Views**. Enrolled people have a green box with their name. Strangers have an orange one. The number is how alike the face is to the closest enrolled person, from 0 to 1.

**Remove a person** by deleting their folder. It takes effect within a few seconds, without a restart:

```bash
rm -r "faces/<name>"
```

These go under `features: face_recognition: params:`. For one run, use `--set face_recognition.<setting>=<value>`:

| `<setting>` | Default | `<value>` | What it does |
|---|---|---|---|
| `threshold` | `0.4` | Between 0 and 1 | How alike a face must be to get a name. Raise it if strangers get a name. Lower it a little if enrolled people stay `unknown` |
| `min_face` | `30` | Pixels, 14 or more | Narrowest face to recognise. Lower it to reach further, with more mistakes and more CPU use |
| `max_fps` | `5.0` | Above 0 | Most pictures checked per second. Lower it to use less CPU |

**How far away it works** (*calculated*, for a face 15 cm wide): about 2 m at 640 × 480 and 4 m at 1280 × 960. Blur, poor light and faces turned away shorten this.

**Where the photos are kept**

- Only in `faces/` on the Pi. Git ignores that folder and it isn't copied into the Docker image, so the photos don't reach GitHub.
- The names and the marked picture are sent on your network while this runs. Anyone on the same network can see them.
- In many places the law limits face recognition. Check the rules before you use it on people who haven't agreed.

**Using the result in your own program**

- `/face_recognition/detections` is a `vision_msgs/Detection2DArray`. For each face, `results[0].hypothesis.class_id` is the name or `unknown`, and `bbox` is where it is, in pixels.
- `id` stays the same while the camera follows one face.
- A new face is `unknown` until three looks agree, which takes under a second.
- **Don't use it as a lock.** A printed photo of a person can pass as them, and it can mistake one person for another. Never let a name alone start a flight or anything else that matters.

---

# Practise without a camera

You can try the commands on the Pi with made-up pictures. Make a practice config once:

```bash
cp config.yaml practice.yaml
sed -i 's/^camera: .*/camera: test_pattern/' practice.yaml
```

**Depth and the web page.** The made-up surface is 1.29 m away, so clicking the depth picture should read about that:

```bash
./docker.sh run --config practice.yaml --enable dashboard
```

**Obstacle detection.** Start it with the same made-up surface:

```bash
./docker.sh run --config practice.yaml --enable obstacle_detection --enable dashboard
```

In a second terminal, run `./docker.sh shell`, then `ros2 topic echo /obstacles/scan --once`. The directions ahead should read about 1.3 to 1.6 m, because a flat surface is further away towards its sides.

**Calibration.** Add `board: true` under `camera_params` in `practice.yaml` for a checkerboard that moves by itself, then run the command below. It saves away from your real calibration. Set `board` back to `false` afterwards.

```bash
./docker.sh calibrate --square 25 --config practice.yaml --output data/practice
```

`test_pattern` accepts only `width`, `height`, `fps` and `board`. Remove any other line from `camera_params` in the practice file.

**SLAM and 3D mapping.** `test_pattern` never moves, so use `test_room` instead: a camera that flies circles in a made-up room. It accepts only `width`, `height` and `fps`. Give it its own map file, so it doesn't mix with your real map:

```bash
sed 's/^camera: .*/camera: test_room/' config.yaml > practice_room.yaml
./docker.sh run --config practice_room.yaml --enable dashboard --enable mapping_3d --set slam.database_path=~/.ros/practice.db
```

**Racing gates and QR codes** have no practice camera. Their tests draw made-up gates and codes and check the results. After building those features, you can run the tests on the Pi:

```bash
docker run --rm -v "$PWD:/repo" drone_camera python3 <test>
```

| `<test>` | What it checks |
|---|---|
| `gate_detection/test/test_gate_detection.py` | Racing gates |
| `qr_codes/test/test_qr_codes.py` | QR codes |
| `obstacle_detection/test/test_obstacles.py` | Obstacle detection |
| `tests/check_pipeline.py` | Depth and SLAM |

Stop `run` first, so the two don't mix.

# ROS 2 topics

A topic is a named stream of data that any ROS 2 program can read. These are the ones to use from your own programs:

| Topic | What it carries | Comes from |
|---|---|---|
| `/stereo/left/image_raw`, `/stereo/right/image_raw` | Camera pictures | Camera |
| `/stereo/left/camera_info`, `/stereo/right/camera_info` | Calibration values | Camera |
| `/stereo/left/image_rect`, `/stereo/right/image_rect` | Straightened pictures | `rectify` |
| `/qr_codes/detections` | What each QR code says and where it is. Empty when none is seen | `qr_codes` |
| `/qr_codes/image` | The left picture with the codes outlined | `qr_codes` |
| `/image_recognition/detections` | Name, score and box of every object | `image_recognition` |
| `/image_recognition/image` | The left picture with the objects outlined | `image_recognition` |
| `/object_tracking/tracks` | The chosen objects in view, each with a number, and a position while depth is on | `object_tracking` |
| `/object_tracking/target` | The one object being followed. Empty while it is out of sight | `object_tracking` |
| `/object_tracking/image` | The left picture with the tracks. The target is orange | `object_tracking` |
| `/face_recognition/detections` | Who is seen, and where in the picture. Empty when no face is seen | `face_recognition` |
| `/face_recognition/image` | The left picture with the faces marked | `face_recognition` |
| `/stereo/disparity` | Depth map, as the shift between the two pictures | `depth` |
| `/stereo/points2` | Depth as 3D points | `depth` |
| `/rtabmap/odom` | Where the drone is | `slam` |
| `/obstacles/scan` | Distance to the nearest obstacle in each direction | `obstacle_detection` |
| `/obstacles/points` | The same obstacles as 3D points | `obstacle_detection` |
| `/gesture_recognition/gesture` | The gesture being held, or `none` | `gesture_recognition` |
| `/gesture_recognition/detections` | Each hand's gesture and place in the picture | `gesture_recognition` |
| `/gesture_recognition/image` | The left picture with the hands drawn on it | `gesture_recognition` |
| `/rtabmap/map` | The map from above | `slam` |
| `/gate/distance` | Metres to the nearest gate's centre. `nan` means no gate is seen | `gate_detection` |
| `/gate/pose` | Where that gate is and which way it faces. Sent only while one is seen | `gate_detection` |
| `/gate/image` | The left picture with the gate drawn on it | `gate_detection` |
| `/mapping_3d/cloud` | The whole flight as 3D points | `mapping_3d` |

To look at them while everything runs, use `./docker.sh shell` in a second terminal. The first `ros2` command after opening it can say that a topic isn't published yet. Wait a few seconds and run it again.

```bash
ros2 topic <command>
```

| `<command>` | What it shows |
|---|---|
| `list` | Every topic there is right now |
| `hz <topic>` | Messages per second |
| `echo <topic> --once` | One message. Best for small ones, such as `/rtabmap/odom` |
| `info <topic>` | The message type, and how many programs send and read it |

# Problems and fixes

| Problem | Fix |
|---|---|
| `permission denied` when using Docker | Log out and back in after the `usermod` command in step 1 |
| `./docker.sh: Permission denied` | Run `chmod +x docker.sh` |
| `Calibration file is missing` | Do [step 5](#5-calibrate), or add `--disable depth` to run the cameras alone |
| `ROS 2 package '...' is not installed` | [Build](#3-build) again, with every feature you use in the `--enable` list |
| `'...' is not built yet` | That feature is only planned. Set it to `enabled: false` |
| `Unknown param` or `must be int` | Check the spelling, and use the kind of value the default has. `fps` is a whole number, for example |
| Camera not found or busy | Stop any other program using it. `docker ps` lists copies still running, and `docker stop <id>` stops one |
| Left and right are swapped | Swap `left_camera` and `right_camera`, then calibrate again |
| Web page doesn't open | Check that `run` was started with the dashboard on, that both devices are on the same network, and that the address starts with `http://` |
| `Port 8090 can't be used` | Add `--port 8091` to `calibrate` |
| Board isn't found | Show the whole board to both cameras, avoid glare, and check that `--board` counts inner corners |
| `process has died` with `exit code -11` after you press `Ctrl+C` | Harmless. A ROS 2 part crashed while it was already closing |
| Everything stops when one part fails | That is normal without the dashboard. With it on, only the failed part stops, and the page shows why |

When asking for help, include the output of `./docker.sh run --check` and the last lines printed before the problem.
