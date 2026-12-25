"""Runs the real dashboard against made-up camera data and checks its web API.

Build and source the package first, then:  python3 dashboard/test/test_dashboard.py
"""
import json
import os
import struct
import subprocess
import tempfile
import time
import unittest
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

PORT = 18080
PACKAGE = "drone_camera_dashboard"
# A domain of its own keeps the test away from other ROS programs on the network.
ENV = dict(os.environ, ROS_DOMAIN_ID="87", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
LAUNCHER_STATE = {
    "camera": {"name": "test_camera", "params": {"fps": 15}},
    "features": [
        {"name": "depth", "description": "Depth", "enabled": True, "running": True,
         "planned": False, "params": {"disparity_range": 64}, "needed_by": []}],
    "commands": {},
    "last_request": None,
}


def start(executable, *params):
    folder = subprocess.run(
        ["ros2", "pkg", "prefix", PACKAGE], capture_output=True, text=True, check=True, env=ENV)
    path = Path(folder.stdout.strip(), "lib", PACKAGE, executable)
    arguments = [part for param in params for part in ("-p", param)]
    return subprocess.Popen(
        [path, "--ros-args", *arguments], env=ENV, start_new_session=True)


def call(path, body=None, headers=None, port=PORT):
    """Return (status, headers, content), with JSON content already read."""
    data = None if body is None else json.dumps(body).encode()
    request = urllib.request.Request(
        f"http://127.0.0.1:{port}{path}", data=data,
        headers={"X-Drone-Dashboard": "1"} if headers is None else headers)
    try:
        reply = urllib.request.urlopen(request, timeout=10)
    except urllib.error.HTTPError as error:
        reply = error
    with reply:
        content = reply.read()
        if reply.headers.get("Content-Type") == "application/json":
            content = json.loads(content)
        return reply.status, reply.headers, content


def wait_until(check, seconds=15):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        try:
            result = check()
            if result:
                return result
        except OSError:
            pass
        time.sleep(0.2)
    raise AssertionError("Timed out waiting for the dashboard")


def frame(topic, **query):
    return call("/api/frame?" + urllib.parse.urlencode({"topic": topic, **query}))


class DashboardTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder = tempfile.TemporaryDirectory()
        cls.control = Path(cls.folder.name)
        cls.processes = []
        cls.processes.append(start("demo_node"))
        cls.processes.append(start("dashboard_node", f"port:={PORT}", f"control_dir:={cls.control}"))
        cls.processes.append(
            start("dashboard_node", f"port:={PORT + 1}", "allow_control:=false"))
        state = dict(LAUNCHER_STATE, commands={
            "depth": {"feature": "depth", "pid": cls.processes[0].pid}})
        (cls.control / "state.json").write_text(json.dumps(state))
        wait_until(lambda: call("/api/state")[2]["cameras"]["gap_ms"] is not None)
        wait_until(lambda: call("/api/state", port=PORT + 1))

    @classmethod
    def tearDownClass(cls):
        for process in cls.processes:
            process.terminate()
        codes = [process.wait(10) for process in cls.processes]
        cls.folder.cleanup()
        assert codes == [0] * len(codes), f"exit codes {codes}"

    def tearDown(self):
        (self.control / "request.json").unlink(missing_ok=True)

    def test_page_is_served(self):
        status, _, content = call("/")
        self.assertEqual(status, 200)
        self.assertIn(b"<title>Drone camera</title>", content)

    def test_state_measures_cameras_and_position(self):
        state = call("/api/state")[2]
        self.assertAlmostEqual(state["cameras"]["left"]["fps"], 15, delta=2)
        self.assertLess(state["cameras"]["gap_ms"], 1.0)
        self.assertTrue(state["slam"]["tracking"])
        self.assertIn("/stereo/disparity", [topic["name"] for topic in state["topics"]])

    def test_cpu_is_reported_per_command(self):
        wait_until(lambda: call("/api/state")[2]["launcher"]["commands"]["depth"].get("cpu", 0) > 0)

    def test_picture(self):
        status, headers, content = frame("/stereo/left/image_raw")
        self.assertEqual(status, 200)
        self.assertEqual(headers["X-Depth"], "0")
        self.assertTrue(content.startswith(b"\xff\xd8"))
        newer = frame("/stereo/left/image_raw", after=headers["X-Seq"])[1]
        self.assertGreater(int(newer["X-Seq"]), int(headers["X-Seq"]))

    def test_distance_matches_the_made_up_scene(self):
        # The demo's small orange box stands 0.9 m away, and the wall behind it 4.5 m.
        _, near, _ = frame("/stereo/disparity", px=0.82, py=0.60)
        self.assertAlmostEqual(float(near["X-Distance"]), 0.9, delta=0.02)
        _, wall, _ = frame("/stereo/disparity", px=0.97, py=0.95)
        self.assertAlmostEqual(float(wall["X-Distance"]), 4.5, delta=0.05)
        _, unknown, _ = frame("/stereo/disparity", px=0.02, py=0.5)
        self.assertIsNone(unknown["X-Distance"])

    def test_unused_topics_are_dropped(self):
        frame("/stereo/right/image_raw")

        def rate():
            topics = call("/api/state")[2]["topics"]
            return next(t["fps"] for t in topics if t["name"] == "/stereo/right/image_raw")
        self.assertIsNotNone(rate())
        wait_until(lambda: rate() is None)

    def test_unknown_topic_is_refused(self):
        self.assertEqual(frame("/not/there")[0], 404)
        self.assertEqual(frame("/rtabmap/odom")[0], 404)

    def test_map_and_path(self):
        headers = wait_until(lambda: (lambda r: r[1] if r[0] == 200 else None)(call("/api/map")))
        self.assertAlmostEqual(float(headers["X-Resolution"]), 0.05)
        path = call("/api/path")[2]
        self.assertGreater(len(path["points"]), 5)
        rest = call(f"/api/path?epoch={path['epoch']}&after={len(path['points'])}")[2]
        self.assertEqual(rest["first"], len(path["points"]))

    def cloud(self, topic):
        status, headers, content = call("/api/cloud?" + urllib.parse.urlencode({"topic": topic}))
        self.assertEqual(status, 200)
        scale = float(headers["X-Scale"])
        self.assertEqual(headers["X-On-Map"], "1")
        self.assertLessEqual(len(content), 20000 * 8)
        return [tuple(value * scale for value in point[:3])
                for point in struct.iter_unpack("<hhhH", content)]

    def test_live_depth_in_3d(self):
        points = self.cloud("/stereo/disparity")
        self.assertGreater(len(points), 10000)
        # Seen from the drone, the farthest thing is the wall 4.5 m ahead.
        slam = call("/api/state")[2]["slam"]
        farthest = max(((x - slam["x"]) ** 2 + (y - slam["y"]) ** 2) ** 0.5 for x, y, _ in points)
        self.assertTrue(4.4 < farthest < 6.5, farthest)

    def test_slam_map_in_3d(self):
        points = wait_until(lambda: self.cloud("/rtabmap/cloud_map"))
        self.assertAlmostEqual(min(z for _, _, z in points), 0.0, delta=0.01)
        self.assertEqual(call("/api/cloud?topic=/rtabmap/odom")[0], 404)

    def test_node_params_are_read_and_changed(self):
        def fps():
            params = call("/api/params?node=/demo")[2]
            return next(param["value"] for param in params if param["name"] == "fps")
        change = {"node": "/demo", "name": "fps", "value": 14}
        self.assertEqual(call("/api/params", change)[0], 200)
        self.assertEqual(fps(), 14)
        status, _, content = call("/api/params", dict(change, value="fast"))
        self.assertEqual(status, 409)
        self.assertIn("double", content["error"])
        self.assertEqual(call("/api/params?node=/missing")[0], 409)

    def test_feature_change_reaches_the_launcher(self):
        change = {"depth": {"enabled": False}}
        status, _, answer = call("/api/launcher", {"set": change})
        self.assertEqual(status, 200)
        request = json.loads((self.control / "request.json").read_text())
        self.assertEqual(request, {"id": answer["id"], "set": change})
        self.assertEqual(call("/api/launcher", {"set": change})[0], 409)  # one at a time

    def test_bad_requests_are_refused(self):
        for body in ({}, [], {"set": 1}):
            self.assertIn(call("/api/launcher", body)[0], (400, 409))
        self.assertFalse((self.control / "request.json").exists())

    def test_view_only(self):
        change = {"node": "/demo", "name": "fps", "value": 5}
        self.assertEqual(call("/api/params", change, port=PORT + 1)[0], 403)
        self.assertEqual(call("/api/launcher", {"set": {}}, port=PORT + 1)[0], 403)

    def test_other_websites_are_refused(self):
        self.assertEqual(call("/api/launcher", {"set": {}}, headers={})[0], 403)
        self.assertEqual(call("/api/state", headers={"Host": "example.com"})[0], 403)
        self.assertEqual(call("/api/state", headers={"Host": "raspberrypi.local:8080"})[0], 200)


if __name__ == "__main__":
    unittest.main()
