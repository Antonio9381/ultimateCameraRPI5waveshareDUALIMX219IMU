"""Fly the made-up camera around the made-up room and check the 3D map. Run inside Docker:
  ./docker.sh build --enable mapping_3d
  docker run --rm -v "$PWD:/repo" drone_camera python3 tests/check_mapping.py
"""
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import rclpy
from fake_room import LAP, ROOM, START, WAIT
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

ROOT = Path(__file__).resolve().parent.parent
STARTUP = 60
CONFIG = """
camera: test_room
features:
  slam: {{params: {{max_places: 15, database_path: {0}/rtabmap.db}}}}
  mapping_3d: {{enabled: true, params: {{save_folder: {0}/maps}}}}
"""


def main():
    with tempfile.TemporaryDirectory() as folder:
        config = Path(folder, "config.yaml")
        config.write_text(CONFIG.format(folder))
        launcher = subprocess.Popen([sys.executable, ROOT / "run.py", "--config", config])
        try:
            clouds = []
            rclpy.init()
            node = rclpy.create_node("check_mapping")
            node.create_subscription(
                PointCloud2, "/mapping_3d/cloud", clouds.append,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            deadline = time.monotonic() + STARTUP
            while time.monotonic() < deadline and launcher.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.5)
                if len(clouds) == 1:
                    deadline = time.monotonic() + WAIT + LAP  # one full turn from the first points
                    clouds.append(None)
        finally:
            launcher.send_signal(signal.SIGINT)
            launcher.wait(timeout=40)
        files = list(Path(folder, "maps").glob("*.ply"))
        saved = files[0].read_bytes() if len(files) == 1 else b""

    if len(clouds) < 3:
        sys.exit("FAILED: no 3D map")
    points = point_cloud2.read_points_numpy(clouds[-1], ["x", "y", "z"]) + START
    distances = np.abs(points[:, None] - ROOM[None]).reshape(-1, 6)  # to each wall, floor, ceiling
    near = distances < 0.15
    correct = near.any(axis=1).mean()
    print(f"3D map: {len(points)} points, {correct:.0%} within 15 cm of a real surface")
    print(f"Median error: {np.median(distances.min(axis=1)) * 100:.0f} cm")
    if correct < 0.9:
        sys.exit("FAILED: too many points in the wrong place")
    walls = near[:, [0, 1, 3, 4]].sum(axis=0)
    if walls.min() < 2000:
        sys.exit(f"FAILED: a wall is missing. Points on each: {walls}")
    if not saved.startswith(b"ply\n"):
        sys.exit("FAILED: the map was not saved")
    print("PASSED")


if __name__ == "__main__":
    main()
