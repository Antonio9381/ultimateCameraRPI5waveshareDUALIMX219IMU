"""Runs the real mapping node against a scripted SLAM, and checks its map and files.

Build and source the package first, then:  python3 mapping_3d/test/test_mapping.py
"""
import os
import signal
import struct
import subprocess
import tempfile
import time
import unittest
import zlib
from pathlib import Path

# A domain of its own keeps the test away from other ROS programs on the network.
os.environ.update(ROS_DOMAIN_ID="88", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import Pose  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from rtabmap_msgs.msg import MapGraph, Node  # noqa: E402
from rtabmap_msgs.srv import GetMap, GetNodeData  # noqa: E402
from sensor_msgs.msg import PointCloud2  # noqa: E402
from sensor_msgs_py import point_cloud2  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
FLOAT_4 = 29  # OpenCV's number for four floats
ORANGE = 0xFF8000


def compress(points):
    """Pack points the way RTAB-Map stores them."""
    color = np.full(len(points), ORANGE, np.uint32).view(np.float32)
    rows = np.column_stack([np.asarray(points, np.float32), color])
    return zlib.compress(rows.tobytes()) + struct.pack("3i", 1, len(points), FLOAT_4)


def pose(x=0.0, y=0.0, yaw=0.0):
    result = Pose()
    result.position.x, result.position.y = float(x), float(y)
    result.orientation.z, result.orientation.w = np.sin(yaw / 2), np.cos(yaw / 2)
    return result


class FakeSlam:
    def __init__(self, places=None, saved_graph=None):
        self.node = rclpy.create_node("fake_slam", namespace="/rtabmap")
        self.places = places or {}            # id > (session, points)
        self.saved_graph = saved_graph or {}  # id > pose
        self.asked = set()
        self.graph = self.node.create_publisher(MapGraph, "mapGraph", LATCHED)
        self.node.create_service(GetMap, "rtabmap/get_map_data", self.get_map)
        self.node.create_service(GetNodeData, "rtabmap/get_node_data", self.get_places)

    @staticmethod
    def message(poses):
        graph = MapGraph(poses_id=list(poses), poses=list(poses.values()))
        graph.header.frame_id = "map"
        return graph

    def get_map(self, _, reply):
        reply.data.graph = self.message(self.saved_graph)
        reply.data.header.frame_id = "map"
        return reply

    def get_places(self, request, reply):
        self.asked.update(request.ids)
        for i in request.ids:
            if i in self.places:
                session, points = self.places[i]
                place = Node(id=i, map_id=session)
                place.data.grid_obstacles = compress(points)
                reply.data.append(place)
        return reply


class MappingTest(unittest.TestCase):
    def start(self, slam, **params):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name, "maps")
        params = {"save_folder": self.folder, "publish_every": 0.1, "save_every": 0.0, **params}
        prefix = subprocess.run(["ros2", "pkg", "prefix", "drone_camera_mapping"],
                                capture_output=True, text=True, check=True).stdout.strip()
        self.process = subprocess.Popen(
            [Path(prefix, "lib/drone_camera_mapping/mapping_node"), "--ros-args",
             *[part for name, value in params.items() for part in ("-p", f"{name}:={value}")]])
        self.addCleanup(self.stop)
        self.cloud = None
        self.replace_slam(slam)
        self.addCleanup(lambda: self.slam.node.destroy_node())
        self.watcher = rclpy.create_node("watcher")
        self.addCleanup(self.watcher.destroy_node)
        self.watcher.create_subscription(
            PointCloud2, "/mapping_3d/cloud", lambda m: setattr(self, "cloud", m), LATCHED)

    def replace_slam(self, slam):
        self.slam = slam

    def stop(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
        self.assertEqual(self.process.wait(10), 0)

    def spin(self, seconds=0.05):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.slam.node, timeout_sec=0.005)
            rclpy.spin_once(self.watcher, timeout_sec=0.005)

    def points(self):
        if self.cloud is None:
            return np.empty((0, 3))
        return point_cloud2.read_points_numpy(self.cloud, ["x", "y", "z"])

    def expect(self, *places, tolerance=0.05):
        """Wait until the map holds exactly one point near each of these places."""
        def matches():
            found = self.points()
            return len(found) == len(places) and all(
                np.abs(found - place).max(axis=1).min() <= tolerance for place in places)
        deadline = time.monotonic() + 10
        while not matches():
            self.assertLess(time.monotonic(), deadline, f"the map is {self.points().tolist()}")
            self.spin()

    def save(self):
        client = self.watcher.create_client(Trigger, "/mapping_3d/save")
        self.assertTrue(client.wait_for_service(5))
        future = client.call_async(Trigger.Request())
        while not future.done():
            self.spin()
        return future.result()

    def test_places_move_with_the_graph_even_after_slam_drops_them(self):
        # Each place sees one point, 1 m ahead of the drone.
        self.start(FakeSlam({i: (0, [[1, 0, 0]]) for i in range(1, 9)}))
        self.slam.graph.publish(self.slam.message({1: pose(0), 2: pose(2), 3: pose(4, yaw=np.pi / 2)}))
        self.expect((1, 0, 0), (3, 0, 0))
        self.assertNotIn(3, self.slam.asked)  # the newest place may still disappear
        self.slam.graph.publish(self.slam.message({2: pose(2), 3: pose(4, yaw=np.pi / 2), 4: pose(9)}))
        self.expect((1, 0, 0), (3, 0, 0), (4, 1, 0))
        # SLAM corrects 2 and 3 by 1 m to the left. Place 1 is gone from its memory.
        self.slam.graph.publish(
            self.slam.message({2: pose(2, 1), 3: pose(4, 1, np.pi / 2), 4: pose(9)}))
        self.expect((1, 1, 0), (3, 1, 0), (4, 2, 0))
        fields = point_cloud2.read_points(self.cloud, ["rgb"])["rgb"].view(np.uint32)
        color = int(fields[0])
        for shift in (0, 8, 16):
            self.assertAlmostEqual(color >> shift & 255, ORANGE >> shift & 255, delta=8)

    def test_saved_map_is_continued(self):
        self.start(FakeSlam({i: (0, [[1, 0, 0]]) for i in range(1, 30)},
                            {i: pose(i) for i in range(1, 26)}))
        self.expect(*[(i + 1, 0, 0) for i in range(1, 26)])

    def test_unconnected_maps_stay_apart_until_slam_joins_them(self):
        self.start(FakeSlam({1: (0, [[1, 0, 0]]), 2: (0, [[1, 0, 0]]),
                             3: (1, [[1, 0, 0]]), 4: (1, [[1, 0, 0]])}))
        self.slam.graph.publish(self.slam.message({1: pose(0), 2: pose(5), 9: pose(9)}))
        self.expect((1, 0, 0), (6, 0, 0))
        self.assertTrue(self.save().success)
        self.slam.graph.publish(self.slam.message({3: pose(0, 3), 4: pose(5, 3), 9: pose(9)}))
        self.expect((1, 3, 0), (6, 3, 0))
        self.assertTrue(self.save().success)
        self.assertEqual(len(list(self.folder.iterdir())), 2)
        # Place 2 shows that the first map is really 10 m further left. Place 1 follows it.
        self.slam.graph.publish(
            self.slam.message({2: pose(5, 10), 3: pose(0, 3), 4: pose(5, 3), 9: pose(9)}))
        self.expect((1, 10, 0), (6, 10, 0), (1, 3, 0), (6, 3, 0))

    def test_full_map_loses_detail_but_no_area(self):
        # A 40 m wall of points 5 cm apart, seen from 8 places. Four times more than fits.
        grid = [[0, y, z] for y in np.arange(0.025, 5, 0.05) for z in np.arange(0.025, 5, 0.05)]
        self.start(FakeSlam({i: (0, grid) for i in range(1, 9)}), max_points=20000)
        self.slam.graph.publish(
            self.slam.message({**{i: pose(0, 5 * (i - 1)) for i in range(1, 9)}, 99: pose(0)}))
        deadline = time.monotonic() + 15
        while not len(self.points()) or np.ptp(self.points()[:, 1]) < 39:
            self.assertLess(time.monotonic(), deadline)
            self.spin()
        points = self.points()
        self.assertLessEqual(len(points), 20000)
        self.assertGreater(len(points), 5000)
        # Every square metre of the wall is still there.
        self.assertEqual(len(np.unique(np.floor(points[:, 1:]), axis=0)), 40 * 5)

    def test_save_writes_a_ply_file(self):
        self.start(FakeSlam({1: (0, [[1, 2, 0.5]])}))
        self.assertFalse(self.save().success)
        self.slam.graph.publish(self.slam.message({1: pose(0), 9: pose(9)}))
        self.expect((1, 2, 0.5))
        reply = self.save()
        self.assertTrue(reply.success, reply.message)
        path, = self.folder.iterdir()
        self.assertIn(str(path), reply.message)
        header, body = path.read_bytes().split(b"end_header\n")
        self.assertIn(b"element vertex 1\n", header)
        x, y, z, r, _, b = struct.unpack("<3f3B", body)
        np.testing.assert_allclose([x, y, z], [1, 2, 0.5], atol=0.05)
        self.assertGreater(r, 240)
        self.assertLess(b, 8)

    def test_stopping_saves_the_map(self):
        self.start(FakeSlam({1: (0, [[1, 0, 0]])}), save_every=1000.0)
        self.slam.graph.publish(self.slam.message({1: pose(0), 9: pose(9)}))
        self.expect((1, 0, 0))
        self.stop()
        self.assertEqual([path.suffix for path in self.folder.iterdir()], [".ply"])

    def test_restarted_slam_starts_a_new_map(self):
        self.start(FakeSlam({1: (0, [[1, 0, 0]])}))
        self.slam.graph.publish(self.slam.message({1: pose(0), 9: pose(9)}))
        self.expect((1, 0, 0))
        self.slam.node.destroy_node()
        time.sleep(1.5)
        self.replace_slam(FakeSlam({1: (0, [[3, 0, 0]])}))
        self.slam.graph.publish(self.slam.message({1: pose(0), 9: pose(9)}))
        self.expect((3, 0, 0))


if __name__ == "__main__":
    rclpy.init()
    unittest.main()
