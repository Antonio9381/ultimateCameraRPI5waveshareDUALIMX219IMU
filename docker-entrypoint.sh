#!/bin/bash
set -e
source /opt/camera_ros/setup.bash
if [ -f /opt/own/local_setup.bash ]; then source /opt/own/local_setup.bash; fi
exec "$@"
