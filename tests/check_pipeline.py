"""Start depth and SLAM on the test pictures and check the results. Run inside Docker:
  ./docker.sh build --enable slam
  docker run --rm -v "$PWD:/repo" drone_camera python3 tests/check_pipeline.py
"""
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import rclpy
from fake_camera import DISTANCE
from nav_msgs.msg import Odometry
from stereo_msgs.msg import DisparityImage

ROOT = Path(__file__).resolve().parent.parent
TIMEOUT = 60


def main():
    with tempfile.NamedTemporaryFile("w", suffix=".yaml") as config:
        config.write("camera: test_pattern\nfeatures: {depth: {enabled: true}, slam: {enabled: true}}\n")
        config.flush()
        launcher = subprocess.Popen([sys.executable, ROOT / "run.py", "--config", config.name])
        try:
            latest = {}
            rclpy.init()
            node = rclpy.create_node("check_pipeline")
            node.create_subscription(DisparityImage, "/stereo/disparity",
                                     lambda msg: latest.update(depth=msg), 1)
            node.create_subscription(Odometry, "/rtabmap/odom",
                                     lambda msg: latest.update(position=msg), 1)
            deadline = time.monotonic() + TIMEOUT
            while len(latest) < 2 and time.monotonic() < deadline and launcher.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.5)
        finally:
            launcher.send_signal(signal.SIGINT)
            launcher.wait(timeout=40)

    missing = {"depth", "position"} - latest.keys()
    if missing:
        sys.exit(f"FAILED: no data for {', '.join(sorted(missing))}")
    message = latest["depth"]
    disparity = np.frombuffer(bytes(message.image.data), np.float32)
    distance = message.f * message.t / np.median(disparity[disparity > 0])
    print(f"Depth: {distance:.3f} m, expected {DISTANCE:.3f} m")
    if abs(distance - DISTANCE) > 0.02:
        sys.exit("FAILED: wrong distance")
    print("PASSED")


if __name__ == "__main__":
    main()
