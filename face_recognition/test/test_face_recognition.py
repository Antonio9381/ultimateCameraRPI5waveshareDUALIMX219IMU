"""Runs the real node and the enroll command on test photos and checks who they name.

Build and source the package first, then:  python3 face_recognition/test/test_face_recognition.py
It downloads four small photos that OpenCV uses for its own face tests. They aren't kept.
"""
import hashlib
import os
import shutil
import signal
import stat
import subprocess
import sys
import tempfile
import time
import unittest
import urllib.request
from pathlib import Path

# A domain of its own keeps the test away from other ROS programs on the network.
os.environ.update(ROS_DOMAIN_ID="89", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
import run  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from vision_msgs.msg import Detection2DArray  # noqa: E402

PHOTOS_URL = ("https://raw.githubusercontent.com/opencv/opencv_extra/"
              "ebb4b9942af3e7ba064cc0b357e40baf9cc9ec37/testdata/cv/dnn_face/recognition/")
# "ana" and "ana_again" are two photos of one person. The names here are made up.
PHOTOS = {
    "ana": ("Alvaro_Uribe_0028.jpg", "dd1d80e9aefed5d9fb3195cef6389bc5c98d184d54287422ff6b0ecaaf1d46d4"),
    "ana_again": ("Alvaro_Uribe_0029.jpg", "c3daddfecf4354b4296e181c85345d20573367df5d30467f4694a4590e3213b5"),
    "ben": ("Aaron_Tippin_0001.jpg", "900d78b642eb9f8dae684404b2fc9de2d10099b48bec1b04482b4f03b198e355"),
    "cleo": ("Jose_Luis_Rodriguez_Zapatero_0001.jpg", "0f79b1ef515551bb8864b36059257a60f076277d24931d9623966053dcb202da"),
}
WIDTH, HEIGHT = 640, 480
LEFT, RIGHT = (60, 120), (400, 200)


def download(url):
    for wait in (2, 5, 15, 30):  # the server is sometimes busy for a moment
        try:
            with urllib.request.urlopen(url, timeout=60) as answer:
                return answer.read()
        except OSError as error:
            print(f"{error}. Trying again in {wait} seconds", file=sys.stderr)
            time.sleep(wait)
    with urllib.request.urlopen(url, timeout=60) as answer:
        return answer.read()


def load_photos():
    photos = {}
    for name, (file, digest) in PHOTOS.items():
        data = download(PHOTOS_URL + file)
        if hashlib.sha256(data).hexdigest() != digest:
            raise RuntimeError(f"{file} is not the expected photo")
        photos[name] = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    return photos


def scene(*placed):
    """A camera picture with (photo, (x, y)) pasted on it, with some noise."""
    picture = np.full((HEIGHT, WIDTH, 3), 110, np.uint8)
    for photo, (x, y) in placed:
        picture[y:y + photo.shape[0], x:x + photo.shape[1]] = photo
    noise = np.random.default_rng(0).normal(0, 3, picture.shape)
    return np.clip(picture + noise, 0, 255).astype(np.uint8)


class FaceRecognitionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.photos = load_photos()
        rclpy.init()
        cls.node = rclpy.create_node("test_face_recognition")
        cls.image = cls.node.create_publisher(Image, "/stereo/left/image_raw", 1)
        cls.results, cls.views = [], []
        cls.node.create_subscription(
            Detection2DArray, "/face_recognition/detections", cls.results.append, 10)
        cls.node.create_subscription(Image, "/face_recognition/image", cls.views.append, 1)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def setUp(self):
        self.repo = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.repo)
        self.process = None
        self.addCleanup(self.stop)

    def stop(self):
        if self.process:
            os.killpg(self.process.pid, signal.SIGINT)
            self.process.wait(timeout=10)

    def add(self, name, *photos):
        folder = self.repo / "faces" / name
        folder.mkdir(parents=True, exist_ok=True)
        for photo in photos:
            cv2.imwrite(str(folder / f"{len(list(folder.iterdir()))}.png"), photo)

    def start(self, **params):
        """Start the node with the command from the feature file, as run.py does."""
        feature = run.load_yaml(ROOT / "features" / "face_recognition.yaml")
        params = run.merge_params(feature["params"], {"max_fps": 10, **params}, "face_recognition")
        command = run.build_commands(
            feature, {**params, "repo": self.repo}, "face_recognition")["face_recognition"]
        self.process = subprocess.Popen(command, start_new_session=True)
        # Wait for the last test's node to be gone and this one to be ready.
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            self.show(scene(), 0.2)
            if self.results and self.process.poll() is None:
                return
        self.fail("The node did not start")

    def show(self, picture, seconds, encoding="bgr8"):
        """Show a picture for a while and return every answer."""
        self.results.clear()
        self.views.clear()
        image = Image(width=WIDTH, height=HEIGHT, encoding=encoding, data=picture.tobytes())
        image.step = len(image.data) // HEIGHT
        image.header.frame_id = "camera_left_optical"
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.image.publish(image)
            pause = time.monotonic() + 0.05
            while time.monotonic() < pause:
                rclpy.spin_once(self.node, timeout_sec=0.01)
        return list(self.results)

    def names(self, result):
        """The names in one answer, from left to right."""
        faces = sorted(result.detections, key=lambda face: face.bbox.center.position.x)
        return [face.results[0].hypothesis.class_id for face in faces]

    def test_names_the_enrolled_person_and_not_the_stranger(self):
        self.add("Ana María", self.photos["ana"])
        self.add("Cleo", self.photos["cleo"])
        self.start()
        answers = self.show(scene((self.photos["ana_again"], LEFT), (self.photos["ben"], RIGHT)), 2)
        faces = [a for a in answers if a.detections]
        # The first look is never enough for a name.
        self.assertEqual(self.names(faces[0]), ["unknown", "unknown"])
        self.assertEqual(self.names(faces[-1]), ["Ana María", "unknown"])
        self.assertEqual(faces[-1].header.frame_id, "camera_left_optical")
        for face, (x, y) in zip(sorted(faces[-1].detections,
                                       key=lambda f: f.bbox.center.position.x), (LEFT, RIGHT)):
            print(self.names(faces[-1]), round(face.results[0].hypothesis.score, 2))
            self.assertAlmostEqual(face.bbox.center.position.x, x + 72, delta=12)
            self.assertAlmostEqual(face.bbox.center.position.y, y + 75, delta=15)
        self.assertEqual(len({f.id for a in faces for f in a.detections}), 2)
        self.assertEqual((self.views[-1].width, self.views[-1].height), (WIDTH, HEIGHT))

    def test_a_stranger_taking_a_place_loses_the_name(self):
        self.add("Ana", self.photos["ana"])
        self.start()
        self.assertEqual(self.names(self.show(scene((self.photos["ana"], LEFT)), 1.5)[-1]), ["Ana"])
        # At most a second later the face is looked at again.
        answers = self.show(scene((self.photos["ben"], LEFT)), 2)
        self.assertEqual(self.names(answers[-1]), ["unknown"])

    def test_people_can_be_added_and_removed_while_running(self):
        (self.repo / "faces" / "unknown").mkdir(parents=True)
        self.start()
        picture = scene((self.photos["ana_again"], LEFT))
        self.assertEqual(self.names(self.show(picture, 1)[-1]), ["unknown"])
        self.add("Ana", self.photos["ana"])
        self.assertEqual(self.names(self.show(picture, 3)[-1]), ["Ana"])
        shutil.rmtree(self.repo / "faces" / "Ana")
        self.assertEqual(self.names(self.show(picture, 3)[-1]), ["unknown"])

    def test_unusable_photos_are_ignored(self):
        self.add("Two", scene((self.photos["ana"], LEFT), (self.photos["ben"], RIGHT)))
        self.add("Empty", scene())
        self.add("Broken")
        (self.repo / "faces" / "Broken" / "photo.jpg").write_bytes(b"not a photo")
        self.add("Ben", self.photos["ben"], scene())
        self.start()
        answers = self.show(scene((self.photos["ana"], LEFT), (self.photos["ben"], RIGHT)), 2)
        self.assertEqual(self.names(answers[-1]), ["unknown", "Ben"])

    def test_no_face_and_other_encodings(self):
        self.add("Ana", self.photos["ana"])
        self.start()
        noise = np.random.default_rng(0).integers(0, 255, (HEIGHT, WIDTH, 3), np.uint8)
        self.assertEqual(self.show(cv2.GaussianBlur(noise, (5, 5), 0), 0.5)[-1].detections, [])
        picture = scene((self.photos["ana"], LEFT))[..., ::-1]
        self.assertEqual(self.names(self.show(picture, 1.5, "rgb8")[-1]), ["Ana"])

    def enroll(self, name, *placed):
        # The folder's own name shows that nothing depends on being in the real repo.
        process = subprocess.Popen(
            ["ros2", "run", "drone_camera_face_recognition", "enroll",
             str(self.repo / "faces"), name],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.addCleanup(process.stdout.close)
        self.addCleanup(process.kill)
        deadline = time.monotonic() + 30
        while process.poll() is None and time.monotonic() < deadline:
            self.show(scene(*placed), 0.3)
        return process.wait(timeout=5), process.stdout.read()

    def test_enroll_with_the_camera(self):
        code, text = self.enroll("Ana María", (self.photos["ana"], LEFT))
        self.assertEqual(code, 0, text)
        folder = self.repo / "faces" / "Ana María"
        photos = list(folder.iterdir())
        self.assertEqual(len(photos), 5)
        for path, mode in ((self.repo / "faces", 0o700), (folder, 0o700), (photos[0], 0o600)):
            self.assertEqual(stat.S_IMODE(path.stat().st_mode), mode)
        self.assertLess(cv2.imread(str(photos[0])).shape[1], 200)  # only the face is kept
        self.start()
        answers = self.show(scene((self.photos["ana_again"], RIGHT)), 1.5)
        self.assertEqual(self.names(answers[-1]), ["Ana María"])

    def test_enroll_refuses_bad_names(self):
        for name in ("../ana", "", ".ana", "unknown", "a\nb"):
            with self.subTest(name):
                self.assertEqual(self.enroll(name)[0], 2)
        self.assertEqual(list(self.repo.iterdir()), [])


if __name__ == "__main__":
    unittest.main()
