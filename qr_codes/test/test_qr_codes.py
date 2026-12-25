"""Runs the real node on drawn pictures of QR codes and checks what it reads and where.

Build and source the package first, then:  python3 qr_codes/test/test_qr_codes.py
"""
import os
import signal
import subprocess
import sys
import time
import unittest
from pathlib import Path

# A domain of its own keeps the test away from other ROS programs on the network.
os.environ.update(ROS_DOMAIN_ID="88", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
import run  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from vision_msgs.msg import Detection3DArray  # noqa: E402

WIDTH, HEIGHT = 640, 480
K = np.array([[432.0, 0, 322], [0, 431, 238], [0, 0, 1]])
D = np.array([-0.05, 0.02, 0.0005, -0.0005, 0.0])
SIZE = 0.12  # metres. Not the default, so the test shows that the setting arrives.
# The code's own axes are x right, y up and z out of its face. This turns it to face the camera.
FACING = np.diag([1.0, -1.0, -1.0])


def draw(codes):
    """Draw (text, (x, y, z) turn in radians, position in metres) as the left camera sees them."""
    xs, ys = np.meshgrid((np.arange(WIDTH * 3) - 1) / 3, (np.arange(HEIGHT * 3) - 1) / 3)
    pixels = np.stack([xs.ravel(), ys.ravel()], 1).reshape(-1, 1, 2)
    rays = np.c_[cv2.undistortPoints(pixels, K, D)[:, 0], np.ones(pixels.shape[0])]
    picture = np.full(len(rays), 110, np.uint8)
    for text, turn, position in codes:
        modules = cv2.QRCodeEncoder_create().encode(text)
        rows, columns = np.nonzero(modules == 0)
        modules = modules[rows.min():rows.max() + 1, columns.min():columns.max() + 1]
        count = len(modules)
        modules = np.pad(modules, 4, constant_values=255)
        rotation = cv2.Rodrigues(np.array(turn, float))[0] @ FACING
        position = np.array(position, float)
        normal = rotation[:, 2]
        points = rays * ((normal @ position) / (rays @ normal))[:, None] - position
        across = np.floor(((points @ rotation[:, 0]) / SIZE + 0.5) * count).astype(int) + 4
        down = np.floor((0.5 - (points @ rotation[:, 1]) / SIZE) * count).astype(int) + 4
        paper = (across >= 0) & (across < count + 8) & (down >= 0) & (down < count + 8)
        picture[paper] = np.where(modules[down[paper], across[paper]] > 0, 225, 25)
    picture = cv2.resize(picture.reshape(HEIGHT * 3, -1), (WIDTH, HEIGHT),
                         interpolation=cv2.INTER_AREA)
    noise = np.random.default_rng(0).normal(0, 4, picture.shape)
    picture = np.clip(cv2.GaussianBlur(picture, (3, 3), 0) + noise, 0, 255).astype(np.uint8)
    return cv2.cvtColor(picture, cv2.COLOR_GRAY2BGR)


def to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class QrCodesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Start it with the command from the feature file, as run.py does.
        feature = run.load_yaml(ROOT / "features" / "qr_codes.yaml")
        params = run.merge_params(feature["params"], {"size": SIZE, "max_fps": 50}, "qr_codes")
        command = run.build_commands(feature, params, "qr_codes")["qr_codes"]
        cls.process = subprocess.Popen(command, start_new_session=True)
        rclpy.init()
        cls.node = rclpy.create_node("test_qr_codes")
        cls.image = cls.node.create_publisher(Image, "/stereo/left/image_raw", 1)
        cls.info = cls.node.create_publisher(CameraInfo, "/stereo/left/camera_info", 1)
        cls.results, cls.views = {}, {}
        cls.node.create_subscription(
            Detection3DArray, "/qr_codes/detections",
            lambda m: cls.results.update({m.header.stamp.sec: m}), 10)
        cls.node.create_subscription(
            Image, "/qr_codes/image", lambda m: cls.views.update({m.header.stamp.sec: m}), 1)
        cls.number = 0

    @classmethod
    def tearDownClass(cls):
        os.killpg(cls.process.pid, signal.SIGINT)
        cls.process.wait(timeout=10)
        cls.node.destroy_node()
        rclpy.shutdown()

    def show(self, picture, encoding="bgr8", k=K, info_width=WIDTH):
        """Send one picture and return the detections and the marked picture made from it."""
        type(self).number += 1
        number = self.number
        info = CameraInfo(width=info_width, height=HEIGHT, distortion_model="plumb_bob")
        info.k, info.d = k.ravel().tolist(), D.tolist()
        image = Image(width=WIDTH, height=HEIGHT, encoding=encoding, data=picture.tobytes())
        image.step = len(image.data) // HEIGHT
        image.header.frame_id = "camera_left_optical"
        image.header.stamp.sec = number
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline and self.process.poll() is None:
            # Sent again until answered, because the node may still be starting. The calibration
            # goes first and gets time to arrive, so the picture is judged by the right one.
            self.info.publish(info)
            self.spin(0.1)
            self.image.publish(image)
            self.spin(0.3)
            if number in self.results and number in self.views:
                return self.results[number], self.views[number]
        self.fail("The node did not answer")

    def spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def test_reads_and_locates(self):
        cases = [
            ("LANDING-PAD-1", (0, 0, 0), (0, 0, 0.6)),
            ("https://example.com/a?b=1", (0.5, 0, 0), (0.1, -0.05, 0.5)),
            ("On its side", (0, 0.4, 1.57), (-0.15, 0.1, 0.7)),
            ("Upside down", (0.2, -0.3, 3.0), (0.2, 0.1, 0.8)),
            ("Größe 42 ✓", (0, 0.3, -0.5), (0, 0, 0.4)),
        ]
        for text, turn, position in cases:
            with self.subTest(text):
                result, _ = self.show(draw([(text, turn, position)]))
                self.assertEqual(result.header.frame_id, "camera_left_optical")
                self.assertEqual(len(result.detections), 1)
                detection = result.detections[0]
                self.assertEqual(detection.results[0].hypothesis.class_id, text)
                self.assertAlmostEqual(detection.bbox.size.x, SIZE)
                pose = detection.results[0].pose.pose
                found = np.array([pose.position.x, pose.position.y, pose.position.z])
                error = np.linalg.norm(found - position)
                expected = cv2.Rodrigues(np.array(turn, float))[0] @ FACING
                angle = np.degrees(np.linalg.norm(
                    cv2.Rodrigues(to_matrix(pose.orientation).T @ expected)[0]))
                print(f"{text}: {error * 1000:.1f} mm and {angle:.1f} degrees off "
                      f"at {position[2]} m")
                self.assertLess(error, 0.02 * position[2])
                self.assertLess(angle, 10)

    def test_two_codes_and_other_encodings(self):
        picture = draw([("left", (0, 0, 0), (-0.15, 0, 0.6)), ("right", (0, 0, 0), (0.15, 0, 0.6))])
        for encoding, data in (("rgb8", picture[..., ::-1]), ("mono8", picture[..., 0])):
            with self.subTest(encoding):
                result, _ = self.show(data, encoding)
                self.assertEqual({d.results[0].hypothesis.class_id: d.bbox.center.position.x > 0
                                  for d in result.detections}, {"left": False, "right": True})

    def test_no_code_gives_an_empty_answer(self):
        noise = np.random.default_rng(0).integers(0, 255, (HEIGHT, WIDTH, 3), np.uint8)
        self.assertEqual(self.show(cv2.GaussianBlur(noise, (5, 5), 0))[0].detections, [])

    def test_without_calibration_the_text_is_only_drawn(self):
        plain = draw([("LANDING-PAD-1", (0, 0, 0), (0, 0, 0.6))])
        for name, settings in (("none", {"k": np.zeros((3, 3))}), ("size", {"info_width": 320})):
            with self.subTest(name):
                result, view = self.show(plain, **settings)
                self.assertEqual(result.detections, [])
                self.assertEqual((view.width, view.height), (WIDTH, HEIGHT))
                self.assertNotEqual(bytes(view.data), plain.tobytes())


if __name__ == "__main__":
    unittest.main()
