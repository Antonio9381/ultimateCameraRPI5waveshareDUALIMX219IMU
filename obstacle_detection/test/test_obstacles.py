"""Runs the real obstacle node on made-up depth maps and checks what it reports.

Build and source the package first, then:  python3 obstacle_detection/test/test_obstacles.py
The last test also needs the depth feature's packages. It is skipped without them.
"""
import math
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

# A domain of its own keeps the test away from other ROS programs on the network.
os.environ.update(ROS_DOMAIN_ID="88", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from sensor_msgs.msg import CameraInfo, LaserScan, PointCloud2  # noqa: E402
from sensor_msgs_py import point_cloud2  # noqa: E402
from stereo_msgs.msg import DisparityImage  # noqa: E402
from tf2_ros import StaticTransformBroadcaster  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
WIDTH, HEIGHT, FOCAL, BASELINE = 640, 480, 430.0, 0.06
FRAME = "camera_left_optical"
FAR = 30.0        # metres, for "nothing there"


def find_package(name):
    found = subprocess.run(["ros2", "pkg", "prefix", name], capture_output=True, text=True)
    return Path(found.stdout.strip()) if found.returncode == 0 else None


class Scene:
    """Draws depth maps of simple shapes. Positions are metres from the drone's centre."""

    def __init__(self, x=0.0, z=0.0, pitch=0.0, yaw=0.0):
        cp, sp, cy, sy = math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
        # For a turn left (yaw) and then a tilt down (pitch), as a quaternion.
        ch, sh, dh, eh = (f(a / 2) for a in (pitch, yaw) for f in (math.cos, math.sin))
        self.quaternion = (-sh * eh, sh * dh, ch * eh, ch * dh)
        turn = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ \
            np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        self.rotation = turn @ np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
        self.origin = np.array([x, 0.0, z])
        v, u = np.mgrid[0:HEIGHT, 0:WIDTH]
        rays = np.stack([(u - WIDTH / 2) / FOCAL, (v - HEIGHT / 2) / FOCAL, np.ones(u.shape)], -1)
        self.rays = rays @ self.rotation.T
        self.clear()

    def clear(self):
        self.depth = np.full((HEIGHT, WIDTH), FAR)

    def wall(self, axis, place, x=(-99, 99), y=(-99, 99), z=(-99, 99)):
        """A flat surface where the given axis (0 = x, 1 = y, 2 = z) equals place."""
        with np.errstate(divide="ignore", invalid="ignore"):
            depth = (place - self.origin[axis]) / self.rays[..., axis]
            points = self.origin + self.rays * depth[..., None]
        hit = (depth > 0) & (depth < self.depth)
        for index, (low, high) in enumerate((x, y, z)):
            if index != axis:
                hit &= (points[..., index] >= low) & (points[..., index] <= high)
        self.depth[hit] = depth[hit]

    def disparity(self):
        return (FOCAL * BASELINE / self.depth).astype(np.float32)


class NodeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        package = "drone_camera_obstacles"
        cls.program = find_package(package) / "lib" / package / "obstacle_node"
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def begin(self, scene, *params):
        """Start the obstacle node with the camera mounted as in the scene."""
        self.scene, self.scan, self.points = scene, None, None
        self.node = rclpy.create_node("test_obstacles")
        self.addCleanup(self.node.destroy_node)
        self.depth = self.node.create_publisher(DisparityImage, "/stereo/disparity", 1)
        self.info = self.node.create_publisher(CameraInfo, "/stereo/left/camera_info", 1)
        self.node.create_subscription(
            LaserScan, "/obstacles/scan", lambda msg: setattr(self, "scan", msg), 1)
        self.node.create_subscription(
            PointCloud2, "/obstacles/points", lambda msg: setattr(self, "points", msg), 1)
        # The same two steps as the camera files: where it is mounted, then the picture's axes.
        mount, optical = TransformStamped(), TransformStamped()
        mount.header.frame_id, mount.child_frame_id = "base_link", "camera_link"
        optical.header.frame_id, optical.child_frame_id = "camera_link", FRAME
        place = mount.transform.translation
        place.x, place.y, place.z = scene.origin
        for transform, values in ((mount, scene.quaternion), (optical, (-0.5, 0.5, -0.5, 0.5))):
            turn = transform.transform.rotation
            turn.x, turn.y, turn.z, turn.w = values
        self.broadcaster = StaticTransformBroadcaster(self.node)
        self.broadcaster.sendTransform([mount, optical])
        arguments = [part for param in params for part in ("-p", param)]
        process = subprocess.Popen([self.program, "--ros-args", *arguments])
        self.addCleanup(process.wait, 10)
        self.addCleanup(process.send_signal, signal.SIGINT)

    def look(self, disparity=None):
        """Send one depth map and return {direction in degrees: distance}. Left is positive."""
        disparity = self.scene.disparity() if disparity is None else disparity
        info = CameraInfo(height=HEIGHT, width=WIDTH)
        info.p = [FOCAL, 0.0, WIDTH / 2, 0.0, 0.0, FOCAL, HEIGHT / 2, 0.0, 0.0, 0.0, 1.0, 0.0]
        message = DisparityImage(f=FOCAL, t=BASELINE, min_disparity=0.0, max_disparity=64.0)
        message.header.frame_id = FRAME
        message.image.height, message.image.width = HEIGHT, WIDTH
        message.image.encoding, message.image.step = "32FC1", WIDTH * 4
        message.image.data = disparity.tobytes()
        self.scan = self.points = None
        deadline = time.monotonic() + 15
        while self.scan is None or self.points is None:
            self.assertLess(time.monotonic(), deadline, "no answer from the obstacle node")
            message.header.stamp = self.node.get_clock().now().to_msg()
            self.info.publish(info)
            self.depth.publish(message)
            rclpy.spin_once(self.node, timeout_sec=0.2)
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertEqual(self.scan.header.frame_id, "base_link")
        return {math.degrees(self.scan.angle_min + i * self.scan.angle_increment): distance
                for i, distance in enumerate(self.scan.ranges)}

    def nearest_to(self, ranges, degrees):
        return ranges[min(ranges, key=lambda angle: abs(angle - degrees))]

    def test_wall_clear_and_unknown(self):
        self.begin(Scene())
        self.scene.wall(0, 3.0)
        ranges = self.look()
        inner = {angle: r for angle, r in ranges.items() if abs(angle) < 35}
        self.assertEqual(len(inner), 14)
        for angle, distance in inner.items():
            expected = 3.0 / math.cos(math.radians(angle))
            self.assertAlmostEqual(distance, expected, delta=0.08 * expected, msg=f"{angle}")

        self.scene.clear()
        disparity = self.scene.disparity()
        disparity[:, :71] = -1.0  # real matching finds nothing at the left edge
        ranges = self.look(disparity)
        self.assertEqual(self.nearest_to(ranges, 0), math.inf)
        self.assertEqual(self.nearest_to(ranges, -32), math.inf)
        self.assertTrue(math.isnan(self.nearest_to(ranges, 33)))
        self.assertTrue(math.isnan(max(ranges.items())[1]))
        self.assertTrue(math.isnan(min(ranges.items())[1]), "only partly in view")

        ranges = self.look(np.full((HEIGHT, WIDTH), -1.0, np.float32))
        self.assertTrue(all(math.isnan(distance) for distance in ranges.values()))
        # A blank wall gives no matches. It must never look like open space.
        ranges = self.look(np.full((HEIGHT, WIDTH), np.nan, np.float32))
        self.assertTrue(all(math.isnan(distance) for distance in ranges.values()))
        # Matched, but beyond what the cameras can measure.
        ranges = self.look(np.zeros((HEIGHT, WIDTH), np.float32))
        self.assertEqual(self.nearest_to(ranges, 0), math.inf)

    def test_thin_pole_and_noise(self):
        self.begin(Scene())
        self.scene.wall(0, 2.0, y=(0.69, 0.71))  # 2 cm wide, 19 degrees to the left
        ranges = self.look()
        hits = {angle: r for angle, r in ranges.items() if r < 10}
        self.assertEqual(len(hits), 1)
        (angle, distance), = hits.items()
        self.assertAlmostEqual(angle, 17.5, delta=0.1)
        self.assertAlmostEqual(distance, math.hypot(2.0, 0.7), delta=0.05)
        (x, y, z), = point_cloud2.read_points_numpy(self.points, ("x", "y", "z"))
        self.assertAlmostEqual(float(x), 2.0, delta=0.05)
        self.assertAlmostEqual(float(y), 0.7, delta=0.05)

        self.scene.clear()
        disparity = self.scene.disparity()
        disparity[240:243, 320:330] = 40.0  # 30 stray pixels
        self.assertEqual(self.nearest_to(self.look(disparity), -1), math.inf)

    def test_only_the_flying_height_counts(self):
        # Looking 20 degrees down from 1 m above the floor, with a wall behind.
        self.begin(Scene(pitch=math.radians(20)))
        self.scene.wall(2, -1.0)
        self.assertEqual(self.nearest_to(self.look(), 0), math.inf)
        self.scene.wall(0, 2.5, z=(-1.0, 0.0))
        self.assertAlmostEqual(self.nearest_to(self.look(), 0), 2.5, delta=0.2)
        self.scene.clear()
        self.scene.wall(2, -0.2)  # nearly landed: the floor is in the way
        self.assertLess(self.nearest_to(self.look(), 0), 1.5)

    def test_distance_is_from_the_drones_centre(self):
        # On the right side, 20 cm forward and turned 90 degrees to the right.
        self.begin(Scene(x=0.2, yaw=math.radians(-90)), "max_range:=3.0")
        self.scene.wall(1, -1.5)
        ranges = self.look()
        self.assertAlmostEqual(self.nearest_to(ranges, -90), 1.5, delta=0.1)
        self.assertLess(max(ranges), -40)

    def test_bad_settings_stop_the_node(self):
        result = subprocess.run(
            [self.program, "--ros-args", "-p", "max_range:=0.1"], capture_output=True, timeout=20)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn(b"max_range must be above min_range", result.stderr)


@unittest.skipUnless(find_package("stereo_image_proc") and find_package("image_proc"),
                     "depth is not installed")
class PipelineTest(unittest.TestCase):
    def test_flat_surface_from_real_depth(self):
        """Made-up pictures, through the real launcher and depth node. The surface is 1.29 m away."""
        scans = []
        with tempfile.NamedTemporaryFile("w", suffix=".yaml") as config:
            config.write("camera: test_pattern\nfeatures: {obstacle_detection: {enabled: true}}\n")
            config.flush()
            launcher = subprocess.Popen([sys.executable, ROOT / "run.py", "--config", config.name])
            rclpy.init()
            try:
                node = rclpy.create_node("test_pipeline")
                node.create_subscription(LaserScan, "/obstacles/scan", scans.append, 1)
                deadline = time.monotonic() + 60
                while not scans and time.monotonic() < deadline and launcher.poll() is None:
                    rclpy.spin_once(node, timeout_sec=0.5)
            finally:
                launcher.send_signal(signal.SIGINT)
                launcher.wait(timeout=40)
                rclpy.shutdown()
        self.assertTrue(scans, "no scan arrived")
        scan = scans[0]
        checked = 0
        for i, distance in enumerate(scan.ranges):
            angle = scan.angle_min + i * scan.angle_increment
            if abs(math.degrees(angle)) < 25:
                expected = 1.29 / math.cos(angle)
                self.assertAlmostEqual(distance, expected, delta=0.08 * expected)
                checked += 1
        self.assertEqual(checked, 10)


if __name__ == "__main__":
    unittest.main()
