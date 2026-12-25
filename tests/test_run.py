"""Run with:  python3 -m unittest discover tests   (no ROS 2 or camera needed)"""
import contextlib
import io
import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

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

    def test_mapping_starts_slam_with_its_memory_limit(self):
        _, out, _ = dry_run("--enable", "mapping_3d", "--set", "slam.max_places=50")
        self.assertIn("Features: rectify, depth, slam, mapping_3d\n", out)
        self.assertIn("'args:=--Rtabmap/MemoryThr 50'", out)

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
            CAMERA + "camera_params: {fps: 0}\n": "above 0",
            CAMERA + "featres: {}\n": "Unknown setting",
            "camera: [\n": "not valid YAML",
        }
        for config, message in cases.items():
            with self.subTest(message):
                code, _, err = dry_run(config=config)
                self.assertEqual(code, 2)
                self.assertIn(message, err)

    def test_a_planned_feature_is_refused(self):
        with self.assertRaisesRegex(run.ConfigError, "not built yet"):
            run.resolve_features(
                {"features": {"later": {"enabled": True}}}, {"later": {"planned": True}})


class ProcessTests(unittest.TestCase):
    def setUp(self):
        for sig in (signal.SIGINT, signal.SIGTERM):
            self.addCleanup(signal.signal, sig, signal.getsignal(sig))

    def quiet_run(self, commands):
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            return run.run({"commands": commands, "owners": dict.fromkeys(commands, "x")})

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


class LiveControlTests(unittest.TestCase):
    """Runs harmless sleep commands and changes them through the control folder."""

    CAMERAS = {"cam": {"params": {"fps": 15}, "commands": {"camera": "sleep 71{fps}"}}}
    FEATURES = {
        "base": {"commands": {"base": "sleep 7200"}},
        "depth": {"needs": ["base"], "params": {"size": 1}, "commands": {"depth": "sleep 73{size}"}},
        "crash": {"commands": {"crash": "false", "helper": "sleep 7400"}},
        "later": {"planned": True},
        "panel": {"commands": {"panel": "sh -c 'exec sleep 7500' {control}"}},
    }

    def setUp(self):
        for sig in (signal.SIGINT, signal.SIGTERM):
            self.addCleanup(signal.signal, sig, signal.getsignal(sig))
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        patcher = mock.patch.object(run, "find_problems", return_value=[])
        self.find_problems = patcher.start()
        self.addCleanup(patcher.stop)

    def state(self):
        return json.loads((self.folder / "state.json").read_text())

    def feature(self, name):
        return next(f for f in self.state()["features"] if f["name"] == name)

    def wait_for(self, check):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            try:
                if check():
                    return
            except (FileNotFoundError, KeyError):
                pass
            time.sleep(0.05)
        raise AssertionError(f"timed out, state: {self.state()}")

    def request(self, number, changes):
        temporary = self.folder / "request.tmp"
        temporary.write_text(json.dumps({"id": number, "set": changes}))
        temporary.replace(self.folder / "request.json")
        self.wait_for(lambda: (self.state()["last_request"] or {}).get("id") == number)
        return self.state()["last_request"]

    def with_live(self, enabled, steps):
        """Run with these features on while steps() runs in another thread."""
        config = {"camera": "cam", "camera_params": {},
                  "features": {name: {"enabled": True, "params": {}} for name in enabled}}
        plan = run.make_plan(config, self.CAMERAS, self.FEATURES, self.folder)
        live = run.LiveControl(self.folder, config, self.CAMERAS, self.FEATURES)
        failures = []

        def work():
            try:
                self.wait_for(self.state)
                steps()
            except BaseException as err:  # reported by the main thread below
                failures.append(err)
            finally:
                os.kill(os.getpid(), signal.SIGINT)
        thread = threading.Thread(target=work)
        thread.start()
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            code = run.run(plan, live)
        thread.join()
        if failures:
            raise failures[0]
        self.assertEqual(code, 0)

    def test_only_changed_commands_restart(self):
        def steps():
            before = self.state()["commands"]
            self.assertEqual(set(before), {"camera", "panel"})
            self.assertTrue(self.request("1", {"depth": {"enabled": True}})["ok"])
            self.assertTrue(self.feature("depth")["running"])
            self.assertEqual(self.feature("base")["needed_by"], ["depth"])
            self.assertFalse(self.feature("base")["enabled"])
            on = self.state()["commands"]
            self.assertTrue(self.request("2", {"depth": {"params": {"size": 2}}})["ok"])
            after = self.state()["commands"]
            self.assertNotEqual(on["depth"]["pid"], after["depth"]["pid"])
            for name in ("camera", "panel", "base"):
                self.assertEqual(on[name], after[name])
            self.assertTrue(self.request("3", {"depth": {"enabled": False}})["ok"])
            self.assertEqual(self.state()["commands"], before)
        self.with_live(["panel"], steps)

    def test_bad_requests_change_nothing(self):
        def steps():
            before = self.state()["commands"]
            for number, (changes, message) in enumerate([
                    ({"depth": {"enabled": True, "params": {"size": "big"}}}, "must be int"),
                    ({"camera": {"params": {"fps": 10}}, "nope": {"enabled": True}}, "Unknown feature"),
                    ({"later": {"enabled": True}}, "not built yet"),
                    ({"camera": {"enabled": False}}, "accepts only"),
                    ({"camera": {"params": {"fps": 0}}}, "above 0"),
                    ({}, "needs a 'set'")]):
                result = self.request(number, changes)
                self.assertFalse(result["ok"])
                self.assertIn(message, result["error"])
            self.find_problems.return_value = ["package missing"]
            self.assertIn("missing", self.request("x", {"depth": {"enabled": True}})["error"])
            self.assertEqual(self.state()["commands"], before)
            self.assertEqual(self.state()["camera"]["params"], {"fps": 15})
        self.with_live(["panel"], steps)

    def test_a_crash_stops_only_that_feature(self):
        def steps():
            self.wait_for(lambda: self.feature("crash")["error"])
            self.assertFalse(self.feature("crash")["running"])
            self.assertEqual(set(self.state()["commands"]), {"camera", "panel"})
            self.assertTrue(self.request("1", {"depth": {"enabled": True}})["ok"])
            self.assertIn("exit code 1", self.feature("crash")["error"])
        self.with_live(["panel", "crash"], steps)


if __name__ == "__main__":
    unittest.main()
