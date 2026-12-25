"""Run the whole calibrate command on a drawn, moving checkerboard. Run inside Docker:
  docker run --rm -v "$PWD:/repo" drone_camera python3 tests/check_calibration.py
"""
import json
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

import yaml
from fake_board import LENS_GAP

ROOT = Path(__file__).resolve().parent.parent
PORT = 8097


def get(path):
    with urllib.request.urlopen(f"http://localhost:{PORT}/{path}", timeout=5) as reply:
        return reply.read()


def main():
    with tempfile.TemporaryDirectory() as folder:
        config = Path(folder, "config.yaml")
        config.write_text("camera: test_pattern\ncamera_params: {board: true}\n")
        command = subprocess.Popen(
            [sys.executable, ROOT / "calibrate.py", "--square", "25", "--port", str(PORT),
             "--config", config, "--output", folder])
        try:
            deadline = time.monotonic() + 150
            page_seen = picture_seen = False
            while command.poll() is None and time.monotonic() < deadline:
                time.sleep(0.5)
                try:
                    page_seen |= b"Calibrate the camera" in get("")
                    state = json.loads(get("state"))
                    if state["views"]:
                        picture_seen |= get("picture.jpg").startswith(b"\xff\xd8")
                except OSError:
                    pass  # starting or stopping
        finally:
            if command.poll() is None:
                command.terminate()
        if command.wait(timeout=60) != 0:
            sys.exit("FAILED: calibrate.py didn't finish")
        if not (page_seen and picture_seen):
            sys.exit("FAILED: the web page didn't work")
        projection = yaml.safe_load(Path(folder, "right.yaml").read_text())["projection_matrix"]["data"]
        gap = -projection[3] / projection[0]
        if abs(gap - LENS_GAP) > 0.001:
            sys.exit(f"FAILED: lens gap {gap:.4f} m, expected {LENS_GAP} m")
        # The driver reads the files with this library, so it must accept them.
        for side in ("left", "right"):
            subprocess.run(["ros2", "run", "camera_calibration_parsers", "convert",
                            f"{folder}/{side}.yaml", f"{folder}/{side}.ini"], check=True)
            if not Path(folder, f"{side}.ini").stat().st_size:
                sys.exit("FAILED: ROS can't read the file")
    print("PASSED")


if __name__ == "__main__":
    main()
