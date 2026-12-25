# Test day

A day of testing on the Pi with the real camera, in order. **Bench tests only: no flying, and take the propellers off.**

You don't need a printed checkerboard. Parts 1 to 5 work without calibration. Part 6 is an optional try at calibrating from a screen, which unlocks the rest.

| Part | What | Needs calibration |
|---|---|---|
| [1](#1-set-up-and-build) | Set up and build | No |
| [2](#2-cameras-and-dashboard) | Cameras and dashboard | No |
| [3](#3-features-that-work-straight-away) | Gestures, faces, objects and tracking | No |
| [4](#4-several-features-together) | Several features together | No |
| [5](#5-depth-slam-and-mapping-with-made-up-pictures) | Depth, SLAM and mapping with made-up pictures | No |
| [6](#6-optional-calibrate-from-a-screen) | Calibrate from a screen (optional) | Makes it |
| [7](#7-with-calibration) | Depth, SLAM, obstacles, QR codes and gates | Yes |

If a step fails, note it, see [If a step fails](#if-a-step-fails), and go on. Parts 3, 4 and 5 don't depend on each other. Part 5 doesn't even need the camera.

**Have ready:** the Pi with its normal power supply and cooling, the camera, a computer on the same network, a tape measure, and a phone. For part 6, a tablet or a laptop you can hold up. For part 7, a gate and a QR code if you have them.

## How to record

Copy this table into a note and fill in one row for each run. Everything except the last two columns is at the top of the dashboard or in its **Features** list. Wait about a minute after starting, so the numbers settle, and keep the same views open each time, because showing pictures uses CPU too.

| Run | Left fps | Right fps | Left to right gap | CPU, whole Pi | CPU, this feature | Temperature | Memory | Works? | Notes |
|---|---|---|---|---|---|---|---|---|---|
| 2 Cameras | | | | | | | | | |
| 3a Gestures | | | | | | | | | |
| 3b Faces | | | | | | | | | |
| 3c Objects | | | | | | | | | |
| 3d Tracking | | | | | | | | | |
| 4a Gestures and faces | | | | | | | | | |
| 4b All three | | | | | | | | | |
| 5a Depth, made-up | | | | | | | | | |
| 5b Obstacles, made-up | | | | | | | | | |
| 5c SLAM and mapping, made-up | | | | | | | | | |
| 5d Everything, made-up | | | | | | | | | |

**To keep a run's messages,** add `2>&1 | tee data/logs/<name>.txt` to the end of any `run` command, for example `data/logs/3a.txt`.

**Watch the temperature.** The Pi slows itself down from 80 °C, which spoils the numbers. At 85 °C, stop and let it cool.

## 1. Set up and build

Start here first thing, because the first build is slow. How long it takes on a Pi hasn't been measured.

1. Check the Pi and both cameras. The first command should print `aarch64`, and the second should list two `imx219` cameras:

   ```bash
   uname -m
   rpicam-hello --list-cameras
   ```

   If not, or if Docker isn't installed yet, do [Prepare the Pi](guide.md#1-prepare-the-pi).

2. Check the free space. Under `Avail`, 15 GB or more should be safe (*an estimate*):

   ```bash
   df -h ~
   ```

3. Get the newest code. The first time:

   ```bash
   git clone https://github.com/Antonio9381/ultimateCameraRPI5waveshareDUALIMX219IMU.git
   cd ultimateCameraRPI5waveshareDUALIMX219IMU
   ```

   If you already have it, run `git pull` in that folder. If it complains about your own changes to `config.yaml`, keep a copy and try again:

   ```bash
   cp config.yaml my_config.yaml
   git checkout config.yaml
   git pull
   ```

4. Build everything. `time` shows how long it took:

   ```bash
   mkdir -p data/logs
   time ./docker.sh build --enable dashboard --enable slam --enable obstacle_detection --enable gate_detection --enable qr_codes --enable mapping_3d --enable gesture_recognition --enable object_tracking --enable face_recognition
   ```

   Keep the terminal open until it finishes. If it stops halfway, run it again: it continues from the last finished step.

5. Check the result. It should end with `Ready to start.`

   ```bash
   ./docker.sh run --disable depth --enable dashboard --check
   ```

**Write down:** the build time.

**While it builds,** measure your racing gate from outer pink edge to outer pink edge, both width and height, and take a photo that shows which parts are pink.

## 2. Cameras and dashboard

```bash
./docker.sh run --disable depth --enable dashboard 2>&1 | tee data/logs/2.txt
```

Find the Pi's address with `hostname -I` in a second terminal, and open `http://<pi-address>:8080` on your computer. Under **Views**, choose **Left camera** and **Right camera**.

- [ ] Both pictures move, are sharp and have normal colours
- [ ] Both cameras show about 15 fps
- [ ] Covering the lens on the drone's left side, seen from behind it, darkens the **Left camera** view. If not, [swap the cameras](guide.md#4-test-the-cameras)
- [ ] The page also works on your phone
- [ ] It still runs after 10 minutes, and the temperature has settled

**Write down:** the table row, and the **Left to right gap** with its worst value. Under 5 ms is good. More than that will hurt depth and SLAM while the drone moves.

Press `Ctrl+C` to stop. Do that after every run, because only one can use the cameras. A message with `exit code -11` while it closes is harmless.

## 3. Features that work straight away

For each one, start it, choose its picture under **Views**, do the checks, fill in the row, and stop it.

### 3a. Gestures

```bash
./docker.sh run --disable depth --enable gesture_recognition --enable dashboard 2>&1 | tee data/logs/3a.txt
```

View: `/gesture_recognition/image`

- [ ] At arm's length, about 0.5 m, these get the right name: `thumb_up`, `thumb_down`, `open_palm`, `closed_fist`, `pointing_up`, `victory`
- [ ] Try them again at 1, 2 and 3 m. Write down where each one stops working. The [expected distances](guide.md#gesture-settings) are 0.6 m for `thumb_down` and 1.5 to 2 m for the others
- [ ] With normal hand movement for a minute, note any wrong names

### 3b. Faces

```bash
./docker.sh run --disable depth --enable face_recognition --enable dashboard 2>&1 | tee data/logs/3b.txt
```

View: `/face_recognition/image`

- [ ] Before enrolling, your face has an orange box and is `unknown`
- [ ] In a second terminal, from the same folder, `./docker.sh enroll "<your name>"` takes five photos
- [ ] Your box turns green with your name
- [ ] If someone else is there and agrees to be filmed, they stay `unknown`
- [ ] Walk backwards. Write down the distance where your name disappears

### 3c. Objects

```bash
./docker.sh run --disable depth --enable image_recognition --enable dashboard 2>&1 | tee data/logs/3c.txt
```

View: `/image_recognition/image`

- [ ] Hold up or point at a bottle, a cup, a chair, a laptop and a phone. Note which are named correctly
- [ ] Note anything it names wrongly

### 3d. Tracking

```bash
./docker.sh run --disable depth --enable object_tracking --enable dashboard 2>&1 | tee data/logs/3d.txt
```

View: `/object_tracking/image`

- [ ] You get a thick orange box and a number
- [ ] Walking across the view keeps the same number
- [ ] Hiding for less than a second keeps the number. Hiding for longer may give a new one
- [ ] Walk away. Write down the distance where it loses you

It shows no distances yet, because those need calibration.

## 4. Several features together

This shows how much the Pi can do at once, which nobody has measured.

```bash
./docker.sh run --disable depth --enable gesture_recognition --enable face_recognition --enable dashboard 2>&1 | tee data/logs/4a.txt
```

```bash
./docker.sh run --disable depth --enable gesture_recognition --enable face_recognition --enable object_tracking --enable dashboard 2>&1 | tee data/logs/4b.txt
```

- [ ] Each picture still updates, and names still appear quickly
- [ ] The cameras stay near 15 fps
- [ ] Let 4b run for 10 minutes. Note the highest temperature

Afterwards, check whether the Pi had to slow down. Run this on the Pi, outside Docker. `0x0` means it never did since it was turned on:

```bash
vcgencmd get_throttled
```

If the Pi can't keep up, try 4b again with `--set camera.fps=10` and fill in another row.

## 5. Depth, SLAM and mapping with made-up pictures

These use drawn pictures instead of the camera, so they show whether the software works on the Pi and how fast it is. Drawing the pictures uses CPU too, listed as the camera in the **Features** list.

Make the two practice configs once:

```bash
sed 's/^camera: .*/camera: test_pattern/' config.yaml > practice.yaml
sed 's/^camera: .*/camera: test_room/' config.yaml > practice_room.yaml
```

If you added lines such as `left_camera` under `camera_params`, remove them from both files. They must have only `width`, `height` and `fps`.

**5a. Depth**

```bash
./docker.sh run --config practice.yaml --enable dashboard 2>&1 | tee data/logs/5a.txt
```

- [ ] Clicking the **Depth** view reads about 1.29 m

**5b. Obstacles**

```bash
./docker.sh run --config practice.yaml --enable obstacle_detection --enable dashboard 2>&1 | tee data/logs/5b.txt
```

In a second terminal, run `./docker.sh shell`, then the lines below. If the first one says the topic isn't published yet, wait a few seconds and run it again. `Ctrl+C` stops `hz`:

```bash
ros2 topic echo /obstacles/scan --once
ros2 topic hz /obstacles/scan
```

- [ ] The numbers under `ranges` are about 1.3 to 1.6. Some at the edge are `.nan`, which means unknown
- [ ] Write down the rate that `hz` shows

**5c. SLAM and 3D mapping**

```bash
./docker.sh run --config practice_room.yaml --enable dashboard --enable mapping_3d --set slam.database_path=~/.ros/practice.db 2>&1 | tee data/logs/5c.txt
```

- [ ] **Position and map** shows the camera flying circles
- [ ] In **3D view**, choose **3D map of the whole flight**. A room takes shape
- [ ] After you stop it, `ls data/maps` shows a `.ply` file

**5d. Everything at once**

```bash
./docker.sh run --config practice_room.yaml --enable dashboard --enable mapping_3d --enable obstacle_detection --enable object_tracking --enable gesture_recognition --enable face_recognition --set slam.database_path=~/.ros/practice_all.db 2>&1 | tee data/logs/5d.txt
```

- [ ] It keeps running for 5 minutes. Note any feature that stops, and whether the position still follows the circles

This is meant to be too much. It shows what gives way first.

## 6. Optional: calibrate from a screen

This hasn't been tried with this camera, so treat it as an experiment. If it takes more than an hour, stop and wait for a printed board.

1. Open [checkerboard_a4.pdf](checkerboard_a4.pdf) full screen on a tablet or a laptop. The whole board must be visible. Turn the brightness up, and keep lights and windows from reflecting in the screen.
2. Measure across several squares with a ruler and divide by the number of squares. Don't zoom after this.
3. Run it with your number, and open the web address it prints:

   ```bash
   ./docker.sh calibrate --square <mm> 2>&1 | tee data/logs/6.txt
   ```

4. Follow the page. [Calibrate](guide.md#5-calibrate) explains each bar.

- [ ] It says **Saved**, under 0.5 pixels, with about 60 mm between the lenses

**Write down:** all three results it prints. If the board is never found, the screen is probably reflecting or too dim.

Calibrate again with a printed board before you rely on any distance.

## 7. With calibration

Only if part 6 saved its files. Add a row to the table for each run.

| Run | Command | Check |
|---|---|---|
| 7a Depth | `./docker.sh run --enable dashboard` | Click the **Depth** view on something with texture at 1, 2 and 3 m. Write down the shown and the real distance |
| 7b SLAM | `./docker.sh run --disable depth --enable slam --enable dashboard` | Walk slowly around a room and back to the start. Write down how far apart the path's start and end are |
| 7c Obstacles | `./docker.sh run --enable obstacle_detection --enable dashboard` | Stand 1.5 m in front. Compare with `/obstacles/scan`, as in 5b |
| 7d QR codes | `./docker.sh run --disable depth --enable qr_codes --enable dashboard --set qr_codes.size=<metres>` | View `/qr_codes/image`. Measure the code's black area first. A code on a phone screen works for a try |
| 7e Gate | `./docker.sh run --disable depth --enable gate_detection --enable dashboard --set gate_detection.gate_width=<metres> --set gate_detection.gate_height=<metres>` | View `/gate/image`. Only the gate should be bright green. Compare the distance at 2, 4 and 6 m |
| 7f Tracking with distance | `./docker.sh run --enable object_tracking --enable dashboard` | View `/object_tracking/image`. The box now shows a distance |

Write `<metres>` with a decimal point, such as `1.0` or `0.05`.

If depth is off by the same percentage at every distance, the `--square` number was wrong. For anything else that looks wrong, see [Depth settings](guide.md#depth-settings) and [Racing gate settings](guide.md#racing-gate-settings).

## If a step fails

| What you see | Do this |
|---|---|
| The build stops with an error | Run it again once. If it stops at the same place, save the last 30 lines. Nothing else runs without the build |
| Only one camera, or none | Turn the Pi off, reseat the cables, and repeat step 1 of part 1. You can still do part 5 without a camera |
| A camera is busy | Run `docker ps`, then `docker stop <id>` for any copy still running |
| `Calibration file is missing` | The command needs `--disable depth`, or the feature is in part 7 |
| A feature shows as stopped on the dashboard | Read the reason beside it, save the log, and go on to the next feature |
| The web page doesn't open | Check the address and that both devices are on the same network. Try the Pi's own browser at `http://localhost:8080` |
| The Pi freezes or restarts | Note what was running. Check `vcgencmd get_throttled`: anything but `0x0` points to power or heat |

[Problems and fixes](guide.md#problems-and-fixes) has more.

## At the end of the day

Send back:

1. The filled-in table, the build time and your notes.
2. The gate's width and height, and the photo.
3. For anything that failed: the step, what you saw, and its file from `data/logs/`.

To copy the logs to your computer, run this there:

```bash
scp -r <user>@<pi-address>:ultimateCameraRPI5waveshareDUALIMX219IMU/data/logs .
```

The logs contain no pictures, but they do contain the names you enrolled. Your face photos stay in `faces/` on the Pi. To delete them, run `rm -r "faces/<your name>"`.
