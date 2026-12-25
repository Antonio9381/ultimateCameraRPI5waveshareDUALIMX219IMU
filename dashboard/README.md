# Dashboard

A web page, served by the Pi, for watching the camera system and changing its settings.

## Start it

In Docker on the Pi (build once, then run):

```
./docker.sh build --enable dashboard
./docker.sh run --enable dashboard
```

Then open `http://<the Pi's address>:8080` on a computer or phone on the same network. To have it on every time, set `enabled: true` under `dashboard` in `config.yaml`. Each build replaces the last one, so add `--enable` for the other features you use to the build.

**Anyone on the same network can open it and change settings.** There is no password. Set `allow_control: false` to make it view-only.

## What it shows

| Part | What it is |
|---|---|
| Status | Camera speeds, the time gap between left and right pictures, CPU, temperature, memory |
| Views | Any picture on the drone. Click the depth view to measure the distance at that spot |
| 3D view | Live depth as coloured 3D points, or the map SLAM has built. Drag to rotate, scroll to zoom |
| Position and map | SLAM's map from above, with the drone's path |
| Features | Turn features on and off, change their params, and see how much CPU each one uses |
| Live settings | Every param of every running ROS 2 node, changed without a restart |

Changes last until `run.py` stops. **Keep these settings** shows them as text to paste into the config file.

## Try it without a drone

```
ros2 run drone_camera_dashboard demo_node
ros2 run drone_camera_dashboard dashboard_node
```

`demo_node` publishes a made-up room on the real camera's topics. The feature list needs `run.py`, so it stays empty here.

## How it stays light

- Everything is one C++ node with no web framework. The page has no libraries and works without internet.
- A picture or 3D topic is only subscribed to while a browser is showing it.
- The browser asks for each picture after drawing the last one, so a slow link skips pictures instead of falling behind.
- 3D points are worked out from the depth map and thinned to 20,000, four times a second. Set `cloud_points` and `cloud_fps` on the node to change that.

## Code

- `src/dashboard_node.cpp`: web server and API. `views.cpp`: pictures. `clouds.cpp`: 3D points. `slam.cpp`: position and map. `node_params.cpp`: live settings. `system_stats.cpp`: CPU, memory and temperature.
- `web/`: the page, one JavaScript file per part.
- Feature switches go through `state.json` and `request.json`, described in `LiveControl` in `run.py`.
- Tests: build and source the package, then `python3 dashboard/test/test_dashboard.py`.
