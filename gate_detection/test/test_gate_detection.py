"""Runs the real node on drawn gates and compares its answers with the true positions.

Build and source the package first, then:  python3 gate_detection/test/test_gate_detection.py
"""
import math
import os
import signal
import subprocess
import sys
import time
import unittest
from pathlib import Path

import numpy as np
import rclpy
from fake_gate import DISTORTION, HEIGHT, MATRIX, WIDTH, Scene, rotation
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT))
import run  # noqa: E402

# A domain of its own keeps the test away from other ROS programs on the network.
os.environ.update(ROS_DOMAIN_ID="88", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")


class GateDetectionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # The same command that the launcher uses.
        feature = run.load_yaml(ROOT / "features/gate_detection.yaml")
        command = run.build_commands(feature, feature["params"], "gate_detection")
        cls.process = subprocess.Popen(command["gate_detection"], start_new_session=True)
        rclpy.init()
        cls.node = rclpy.create_node("gate_test")
        cls.images = cls.node.create_publisher(Image, "/stereo/left/image_raw", 1)
        cls.infos = cls.node.create_publisher(CameraInfo, "/stereo/left/camera_info", 1)
        cls.poses, cls.distances, cls.drawings = [], [], []
        cls.node.create_subscription(PoseStamped, "/gate/pose", cls.poses.append, 5)
        cls.node.create_subscription(Float32, "/gate/distance", cls.distances.append, 5)
        cls.scene = Scene()
        deadline = time.monotonic() + 20
        while cls.images.get_subscription_count() == 0 or cls.infos.get_subscription_count() == 0 \
                or cls.node.count_publishers("/gate/distance") == 0:
            if time.monotonic() > deadline or cls.process.poll() is not None:
                cls.tearDownClass()
                raise AssertionError("The node did not start")
            time.sleep(0.1)
        time.sleep(0.5)
        cls.infos.publish(CameraInfo(
            width=WIDTH, height=HEIGHT, distortion_model="plumb_bob",
            d=DISTORTION.tolist(), k=MATRIX.ravel().tolist()))
        time.sleep(0.5)

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()
        if cls.process.poll() is None:
            os.killpg(cls.process.pid, signal.SIGINT)
        cls.process.wait(timeout=10)

    def look(self, picture, encoding="rgb8"):
        """Send one picture. Return its (distance, pose or None)."""
        self.poses.clear()
        self.distances.clear()
        message = Image(width=WIDTH, height=HEIGHT, encoding=encoding, step=WIDTH * 3)
        message.header.frame_id = "camera_left_optical"
        message.data = picture.tobytes()
        message.header.stamp = self.node.get_clock().now().to_msg()
        started = time.monotonic()
        self.images.publish(message)
        while not self.distances:
            self.assertLess(time.monotonic() - started, 5, "no answer")
            rclpy.spin_once(self.node, timeout_sec=0.5)
        distance = self.distances[0].data
        while not math.isnan(distance) and not self.poses:
            self.assertLess(time.monotonic() - started, 5, "no pose")
            rclpy.spin_once(self.node, timeout_sec=0.5)
        if self.poses:
            self.assertEqual(self.poses[0].header, message.header)
        return distance, self.poses[0].pose if self.poses else None

    def check(self, picture, position, tolerance=0.03, **options):
        distance, pose = self.look(picture, **options)
        truth = float(np.linalg.norm(position))
        self.assertAlmostEqual(distance / truth, 1, delta=tolerance)
        found = (pose.position.x, pose.position.y, pose.position.z)
        self.assertLess(np.linalg.norm(np.subtract(found, position)) / truth, tolerance)

    def test_position_for_every_kind_of_gate(self):
        for style in ("squares", "L", "round", "frame"):
            for position, turn in (((0.2, 0.1, 2.0), rotation(5)),
                                   ((-1.0, 0.4, 5.0), rotation(30, 10, 20)),
                                   ((2.0, -1.0, 9.0), rotation(-25, 0, -15))):
                with self.subTest(style=style, position=position):
                    picture = self.scene.draw([dict(position=position, turn=turn, style=style)])
                    self.check(picture, position)

    def test_steady_stream(self):
        # Long enough for the node to print its own speed report, which it does every 10 seconds.
        position = (0.5, 0.2, 5.0)
        picture = self.scene.draw([dict(position=position, turn=rotation(15))])
        deadline = time.monotonic() + 11
        while time.monotonic() < deadline:
            self.check(picture, position)
            time.sleep(0.02)

    def test_blur_poor_light_and_stray_pink(self):
        gate = dict(position=(0.5, 0.2, 5.0), turn=rotation(15))
        for options in (dict(blur=5), dict(brightness=0.45),
                        dict(spots=[(60, 60, 9), (560, 400, 5), (600, 90, 12)])):
            with self.subTest(**options):
                self.check(self.scene.draw([gate], **options), gate["position"], 0.05)

    def test_direction_of_the_gate(self):
        turn = rotation(35, 0, 10)
        _, pose = self.look(self.scene.draw([dict(position=(0, 0, 3.0), turn=turn)]))
        q = pose.orientation
        facing = (2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x),
                  1 - 2 * (q.x ** 2 + q.y ** 2))
        error = math.degrees(math.acos(min(1, float(np.dot(facing, turn[:, 2])))))
        self.assertLess(error, 4)

    def test_nearest_of_two_gates(self):
        far, near = (1.2, 0.0, 9.0), (-0.6, 0.1, 4.0)
        self.check(self.scene.draw([dict(position=far), dict(position=near)]), near)

    def test_no_gate(self):
        for name, picture in (
                ("empty", self.scene.draw([])),
                ("three spots", self.scene.draw([], spots=[(200, 200, 8), (400, 200, 8), (400, 380, 8)])),
                ("partly out of view", self.scene.draw([dict(position=(1.5, 0, 2.0))]))):
            with self.subTest(name):
                distance, pose = self.look(picture)
                self.assertTrue(math.isnan(distance))
                self.assertIsNone(pose)

    def test_bgr_pictures(self):
        position = (0.0, 0.0, 4.0)
        picture = self.scene.draw([dict(position=position)])[:, :, ::-1]
        self.check(picture, position, encoding="bgr8")

    def test_settings_change_while_running(self):
        position = (0.0, 0.0, 4.0)
        picture = self.scene.draw([dict(position=position, width=2.0, height=1.0)])
        self.set(gate_width=2.0, gate_height=1.0)
        self.check(picture, position)
        self.set(hue_min=80, hue_max=160)  # green
        self.assertTrue(math.isnan(self.look(picture)[0]))
        self.set(gate_width=1.5, gate_height=1.5, hue_min=290, hue_max=345)

    def set(self, **settings):
        client = self.node.create_client(SetParameters, "/gate_detection/set_parameters")
        self.assertTrue(client.wait_for_service(timeout_sec=10))
        parameters = []
        for name, value in settings.items():
            wrapped = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value) \
                if isinstance(value, float) \
                else ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=value)
            parameters.append(Parameter(name=name, value=wrapped))
        future = client.call_async(SetParameters.Request(parameters=parameters))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10)
        self.assertTrue(all(result.successful for result in future.result().results))

    def test_drawing(self):
        self.drawings.clear()
        subscription = self.node.create_subscription(
            Image, "/gate/image", self.drawings.append, 1)
        picture = self.scene.draw([dict(position=(0.3, 0.2, 4.0), turn=rotation(20))])
        deadline = time.monotonic() + 10
        while not self.drawings:
            self.assertLess(time.monotonic(), deadline, "no drawing")
            self.look(picture)
            rclpy.spin_once(self.node, timeout_sec=0.2)
        self.node.destroy_subscription(subscription)
        drawing = np.frombuffer(bytes(self.drawings[0].data), np.uint8).reshape(picture.shape)
        self.assertGreater(np.count_nonzero((drawing == (0, 255, 0)).all(-1)), 100)
        if folder := os.environ.get("SAVE_DRAWING"):
            import cv2
            cv2.imwrite(f"{folder}/gate.png", np.hstack([picture, drawing])[:, :, ::-1])


if __name__ == "__main__":
    unittest.main()
