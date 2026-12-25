#!/bin/bash
# Build and run the drone camera in Docker.
#
#   ./docker.sh build                 install what config.yaml turns on
#   ./docker.sh run                   start it (Ctrl+C stops it)
#   ./docker.sh calibrate --square 25 make the calibration files, using a printed checkerboard
#   ./docker.sh enroll "Ana"          photograph a person for face_recognition, while "run" is on
#   ./docker.sh shell                 open a terminal inside, for ros2 commands
#
# Anything after "build" or "run" is passed to run.py, for example:
#   ./docker.sh build --enable slam
#   ./docker.sh run --enable slam --disable depth
#
# Build again after turning on a feature that was off. Param changes don't need it.
# With several drones on one network, give each a number: ROS_DOMAIN_ID=5 ./docker.sh run
set -e
cd "$(dirname "$(readlink -f "$0")")"

IMAGE=drone_camera
command=${1:-help}
shift || true

start() {
  mkdir -p data
  terminal=(-i)
  if [ -t 0 ]; then terminal=(-it); fi
  # The camera driver needs the camera devices, which is why the container is privileged.
  # Maps and logs are kept in data/.
  docker run --rm --init "${terminal[@]}" --privileged --network host --ipc host \
    -v /dev:/dev -v /run/udev:/run/udev:ro -v "$PWD:/repo" -v "$PWD/data:/root/.ros" \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" "$IMAGE" "$@"
}

case "$command" in
  build) docker build --build-arg RUN_ARGS="$*" -t "$IMAGE" . ;;
  run) start python3 run.py "$@" ;;
  calibrate) start python3 calibrate.py "$@" ;;
  enroll) start ros2 run drone_camera_face_recognition enroll /repo/faces "$@" ;;
  shell) start bash ;;
  *) sed -n '2,/^set -e/{/^set -e/d;s/^# \{0,1\}//;p}' "$0" ;;
esac
