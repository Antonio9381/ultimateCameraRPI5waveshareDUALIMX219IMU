"""Runs the real node on real photos of hands and checks the gestures it names.

Build and source the package first, then:  python3 gesture_recognition/test/test_gestures.py
The photos are Google's own test photos for this model. They are downloaded, not kept in this repo.
"""
import hashlib
import os
import signal
import statistics
import subprocess
import sys
import time
import unittest
import urllib.request
from pathlib import Path

# A domain of its own keeps the test away from other ROS programs on the network.
os.environ.update(ROS_DOMAIN_ID="87", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
import run  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from vision_msgs.msg import Detection2DArray  # noqa: E402

WIDTH, HEIGHT = 640, 480
HOLD = 0.6  # seconds. Not the default, so the test shows that the setting arrives.
SITE = "https://storage.googleapis.com/"
PHOTOS = {  # gesture: (address, SHA-256)
    "closed_fist": ("mediapipe-assets/fist.jpg",
                    "43fa1cabf3f90d574accc9a56986e2ee48638ce59fc65af1846487f73bb2ef24"),
    "open_palm": ("mediapipe-assets/left_hands.jpg",
                  "240c082e80128ff1ca8a83ce645e2ba4d8bc30f0967b7991cf5fa375bab489e1"),
    "pointing_up": ("mediapipe-assets/pointing_up.jpg",
                    "ecf8ca2611d08fa25948a4fc10710af9120e88243a54da6356bacea17ff3e36e"),
    "thumb_down": ("mediapipe-tasks/gesture_recognizer/thumbs_down.jpg",
                   "080b589bf3b91ba10cc6c03645be3b5b491a8ca8c8f7d65b5f32c563ae266af9"),
    "thumb_up": ("mediapipe-assets/thumb_up.jpg",
                 "5d673c081ab13b8a1812269ff57047066f9c33c07db5f4178089e8cb3fdc0291"),
    "victory": ("mediapipe-assets/victory.jpg",
                "84cb8853e3df614e0cb5c93a25e3e2f38ea5e4f92fd428ee7d867ed3479d5764"),
    "cat": ("mediapipe-assets/cat.jpg",
            "2533197401eebe9410ea4d063f86c43fbd2666f3e8165a38aca155c0d09c21be"),
}
EMPTY = np.full((HEIGHT, WIDTH, 3), 120, np.uint8)


def download(name):
    address, digest = PHOTOS[name]
    for attempt in range(3):
        try:
            data = urllib.request.urlopen(SITE + address, timeout=30).read()
            break
        except OSError:
            if attempt == 2:
                raise
            time.sleep(2)
    if hashlib.sha256(data).hexdigest() != digest:
        raise RuntimeError(f"{address} is not the photo this test was written for")
    photo = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    return photo[:, :photo.shape[1] // 2] if name == "open_palm" else photo  # it shows two hands


def place(photo, height, left=None, top=None, picture=EMPTY):
    """Put a photo, scaled to a height, into a camera picture. It goes in the middle by default."""
    scale = height / photo.shape[0]
    photo = cv2.resize(photo, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    left = (WIDTH - photo.shape[1]) // 2 if left is None else left
    top = (HEIGHT - photo.shape[0]) // 2 if top is None else top
    picture = picture.copy()
    picture[top:top + photo.shape[0], left:left + photo.shape[1]] = photo
    return picture


def names(hands):
    return [hand.results[0].hypothesis.class_id for hand in hands.detections]


class GestureTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.photos = {name: download(name) for name in PHOTOS}
        # Start it with the command from the feature file, as run.py does.
        feature = run.load_yaml(ROOT / "features" / "gesture_recognition.yaml")
        params = run.merge_params(
            feature["params"], {"hold_time": HOLD, "max_fps": 100}, "gestures")
        command = run.build_commands(feature, params, "gestures")["gesture_recognition"]
        cls.process = subprocess.Popen(command, start_new_session=True)
        rclpy.init()
        cls.node = rclpy.create_node("test_gestures")
        cls.image = cls.node.create_publisher(Image, "/stereo/left/image_raw", 1)
        cls.hands, cls.gestures, cls.delays = {}, [], []
        cls.node.create_subscription(
            Detection2DArray, "/gesture_recognition/detections",
            lambda m: cls.hands.update({m.header.stamp.sec: m}), 10)
        cls.node.create_subscription(
            String, "/gesture_recognition/gesture", lambda m: cls.gestures.append(m.data), 10)
        cls.number = 0

    @classmethod
    def tearDownClass(cls):
        os.killpg(cls.process.pid, signal.SIGINT)
        cls.process.wait(timeout=10)
        cls.node.destroy_node()
        rclpy.shutdown()
        print(f"Middle time per picture, looking for two hands: "
              f"{statistics.median(cls.delays) * 1000:.0f} ms")

    def setUp(self):
        # Empty pictures make the node forget the hands and the gesture of the last test.
        self.show_for(EMPTY, HOLD + 0.2)

    def show(self, picture, encoding="bgr8"):
        """Send one picture and return the hands and the held gesture reported for it."""
        type(self).number += 1
        image = Image(width=WIDTH, height=HEIGHT, encoding=encoding, data=picture.tobytes())
        image.step = len(image.data) // HEIGHT
        image.header.frame_id = "camera_left_optical"
        image.header.stamp.sec = self.number
        self.gestures.clear()
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline and self.process.poll() is None:
            # Sent again if there is no answer, because the node may still be starting.
            sent = time.monotonic()
            self.image.publish(image)
            while time.monotonic() < sent + 2:
                rclpy.spin_once(self.node, timeout_sec=0.02)
                if self.number in self.hands and self.gestures:
                    self.delays.append(time.monotonic() - sent)
                    return self.hands[self.number], self.gestures[-1]
        self.fail("The node did not answer")

    def show_for(self, picture, seconds):
        self.show(picture)
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            answer = self.show(picture)
        return answer

    def find(self, picture, count=1, encoding="bgr8"):
        """Show a picture until the node has found `count` hands. It searches in 8 steps."""
        for _ in range(9 * count):
            hands, _ = self.show(picture, encoding)
            if len(hands.detections) == count:
                break
        return hands

    def test_names_each_gesture(self):
        for name in PHOTOS:
            if name == "cat":
                continue
            with self.subTest(name):
                self.show(EMPTY)
                hands = self.find(place(self.photos[name], 400))
                self.assertEqual(names(hands)[:1], [name])
                self.assertEqual(hands.header.frame_id, "camera_left_optical")
                print(f"{name}: {hands.detections[0].results[0].hypothesis.score:.2f}")

    def test_box_is_around_the_hand(self):
        hands = self.find(place(self.photos["victory"], 240, left=350, top=200))
        box = hands.detections[0].bbox
        self.assertTrue(350 < box.center.position.x < 577, box)
        self.assertTrue(200 < box.center.position.y < 440, box)
        self.assertTrue(120 < box.size_y < 240, box)

    def test_finds_small_hands(self):
        # The hand is about 40 pixels tall. That needs the search through parts of the picture.
        for left, top in ((40, 60), (290, 200), (540, 380)):
            with self.subTest(left=left, top=top):
                self.show(EMPTY)
                picture = place(self.photos["victory"], 56, left, top)
                self.assertEqual(names(self.find(picture)), ["victory"])

    def test_a_gesture_must_be_held(self):
        thumb, victory = (place(self.photos[name], 400) for name in ("thumb_up", "victory"))
        start = time.monotonic()
        self.assertEqual(names(self.find(thumb)), ["thumb_up"])
        held = self.gestures[-1]
        self.assertEqual(held, "none")
        while held == "none" and time.monotonic() < start + 5:
            held = self.show(thumb)[1]
        self.assertEqual(held, "thumb_up")
        self.assertGreaterEqual(time.monotonic() - start, HOLD)
        # One odd picture changes nothing, but a new gesture that lasts does.
        self.assertEqual(self.show(victory)[1], "thumb_up")
        self.assertEqual(self.show(thumb)[1], "thumb_up")
        self.assertEqual(self.show_for(victory, HOLD + 0.3)[1], "victory")
        self.assertEqual(self.show_for(EMPTY, HOLD + 0.3)[1], "none")

    def test_no_hand(self):
        for _ in range(9):
            hands, held = self.show(EMPTY)
            self.assertEqual((names(hands), held), ([], "none"))
        # A paw can pass for a hand, but not for a gesture.
        for _ in range(9):
            hands, held = self.show(place(self.photos["cat"], 400))
            self.assertLessEqual(set(names(hands)), {"none"})
            self.assertEqual(held, "none")

    def test_two_hands_and_other_encodings(self):
        picture = place(self.photos["victory"], 300, left=20)
        picture = place(self.photos["thumb_up"], 300, left=335, picture=picture)
        for encoding, data in (("bgr8", picture), ("rgb8", picture[..., ::-1])):
            with self.subTest(encoding):
                self.show(EMPTY)
                self.assertEqual(
                    sorted(names(self.find(data, 2, encoding))), ["thumb_up", "victory"])

    def test_marked_picture(self):
        picture = place(self.photos["victory"], 400)
        marked = []  # views that differ from the picture that was sent
        subscription = self.node.create_subscription(
            Image, "/gesture_recognition/image",
            lambda m: marked.append(m) if bytes(m.data) != picture.tobytes() else None, 1)
        self.show(picture)
        deadline = time.monotonic() + 10
        while not marked and time.monotonic() < deadline:
            self.find(picture)
        self.node.destroy_subscription(subscription)
        self.assertTrue(marked, "No marked picture arrived")
        self.assertEqual((marked[0].width, marked[0].height), (WIDTH, HEIGHT))


if __name__ == "__main__":
    unittest.main()
