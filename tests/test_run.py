"""Run with:  python3 -m unittest discover tests   (no ROS 2 or camera needed)"""
import contextlib
import io
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import run  # noqa: E402


def dry_run(*args, config=None):
    """Return (exit code, stdout, stderr) of a dry run."""
    out, err = io.StringIO(), io.StringIO()
    with tempfile.TemporaryDirectory() as folder:
        argv = ["--dry-run", *args]
        if config is not None:
            path = Path(folder, "drone.yaml")
            path.write_text(config, encoding="utf-8")
            argv += ["--config", str(path)]
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = run.main(argv)
    return code, out.getvalue(), err.getvalue()


CAMERA = "camera: waveshare_imx219_83\n"


class ConfigTests(unittest.TestCase):
    def test_shipped_config_starts_depth_only(self):
        code, out, _ = dry_run()
        self.assertEqual(code, 0)
        self.assertIn("Features: rectify, depth\n", out)
        self.assertNotIn("rtabmap", out)

    def test_camera_only(self):
        code, out, _ = dry_run(config=CAMERA)
        self.assertEqual(code, 0)
        self.assertIn("camera only", out)
        self.assertNotIn("image_proc", out)

    def test_depth_and_slam_share_one_rectify(self):
        _, out, _ = dry_run("--enable", "slam")
        self.assertIn("Features: rectify, depth, slam\n", out)
        self.assertEqual(out.count("# rectify_left"), 1)

    def test_params_reach_the_command(self):
        _, out, _ = dry_run(config=CAMERA + "camera_params: {fps: 20}\n"
                            "features: {depth: {enabled: true, params: {disparity_range: 96}}}\n")
        self.assertIn("disparity_range:=96", out)
        self.assertIn("[50000,50000]", out)

    def test_set_overrides_the_file(self):
        _, out, _ = dry_run("--set", "depth.disparity_range=128", "--set", "camera.width=800")
        self.assertIn("disparity_range:=128", out)
        self.assertIn("width:=800", out)

    def test_mistakes_are_reported(self):
        cases = {
            "camera: nope\n": "Unknown camera",
            CAMERA + "features: {dept: {enabled: true}}\n": "Unknown feature",
            CAMERA + "features: {depth: {params: {rang: 1}}}\n": "Unknown param",
            CAMERA + "features: {depth: {params: {disparity_range: big}}}\n": "must be int",
            CAMERA + "features: {depth: {disparity_range: 64}}\n": "Put feature settings under",
            CAMERA + "features: {depth: {enabled: maybe}}\n": "must be true or false",
            CAMERA + "features: {face_recognition: {enabled: true}}\n": "not built yet",
            CAMERA + "camera_params: {fps: 0}\n": "above 0",
            CAMERA + "featres: {}\n": "Unknown setting",
            "camera: [\n": "not valid YAML",
        }
        for config, message in cases.items():
            with self.subTest(message):
                code, _, err = dry_run(config=config)
                self.assertEqual(code, 2)
                self.assertIn(message, err)


class ProcessTests(unittest.TestCase):
    def setUp(self):
        for sig in (signal.SIGINT, signal.SIGTERM):
            self.addCleanup(signal.signal, sig, signal.getsignal(sig))

    def quiet_run(self, commands):
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            return run.run(commands)

    def assert_gone(self, marker):
        found = subprocess.run(["pgrep", "-f", marker], capture_output=True)
        self.assertNotEqual(found.returncode, 0, "a started process is still running")

    def test_one_crash_stops_the_rest(self):
        code = self.quiet_run({"stays": ["sleep", "7001"], "crashes": ["false"]})
        self.assertEqual(code, 1)
        self.assert_gone("sleep 7001")

    def test_ctrl_c_stops_children_too(self):
        def interrupt():
            time.sleep(1)
            os.kill(os.getpid(), signal.SIGINT)
        threading.Thread(target=interrupt).start()
        code = self.quiet_run({"parent": ["sh", "-c", "sleep 7002 & wait"]})
        self.assertEqual(code, 0)
        self.assert_gone("sleep 7002")


if __name__ == "__main__":
    unittest.main()
