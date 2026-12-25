"""Runs the real recognition and tracking nodes on pictures of a person and a cat that move.

Build and source the package first, then:  python3 object_recognition/test/test_objects.py
"""
import math
import os
import signal
import subprocess
import sys
import time
import unittest
from pathlib import Path

# A domain of its own keeps the test away from other ROS programs on the network.
os.environ.update(ROS_DOMAIN_ID="87", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
import run  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from stereo_msgs.msg import DisparityImage  # noqa: E402
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose  # noqa: E402

WIDTH, HEIGHT = 640, 480
FOCAL, BASELINE = 430.0, 0.06
PICTURES = {name: cv2.imread(str(Path(__file__).parent / "pictures" / f"{name}.jpg"))
            for name in ("person", "cat")}


def draw(things):
    """Paste each (name, left, top, height) on a grey picture. Returns it as RGB."""
    picture = np.full((HEIGHT, WIDTH, 3), 120, np.uint8)
    for name, left, top, height in things:
        source = PICTURES[name]
        size = (round(source.shape[1] * height / source.shape[0]), height)
        small = cv2.resize(source, size, interpolation=cv2.INTER_AREA)
        x1, y1 = max(left, 0), max(top, 0)
        x2, y2 = min(left + size[0], WIDTH), min(top + height, HEIGHT)
        if x1 < x2 and y1 < y2:
            picture[y1:y2, x1:x2] = small[y1 - top:y2 - top, x1 - left:x2 - left]
    return picture[..., ::-1]


def start(feature, **params):
    """Start a node with the command from its feature file, as run.py does."""
    source = run.load_yaml(ROOT / "features" / f"{feature}.yaml")
    merged = run.merge_params(source["params"], params, feature)
    command = run.build_commands(source, merged, feature)[feature]
    return subprocess.Popen(command, start_new_session=True, stderr=subprocess.PIPE, text=True)


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
    process.communicate(timeout=10)


class NodeTest(unittest.TestCase):
    """Sends messages and waits for the answer that carries the same time."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_objects")
        cls.image = cls.node.create_publisher(Image, "/stereo/left/image_raw", 1)
        cls.info = cls.node.create_publisher(CameraInfo, "/stereo/left/camera_info", 1)
        cls.depth = cls.node.create_publisher(DisparityImage, "/stereo/disparity", 1)
        cls.found = cls.node.create_publisher(
            Detection2DArray, "/image_recognition/detections", 1) if cls.fake_recognition else None
        cls.answers, cls.processes = {}, []
        for topic, kind in (("/image_recognition/detections", Detection2DArray),
                            ("/image_recognition/image", Image),
                            ("/object_tracking/tracks", Detection2DArray),
                            ("/object_tracking/target", Detection2DArray),
                            ("/object_tracking/image", Image)):
            cls.node.create_subscription(kind, topic, lambda m, t=topic: cls.answers.update(
                {(t, m.header.stamp.sec, m.header.stamp.nanosec): m}), 10)
        cls.time = 1000.0

    @classmethod
    def tearDownClass(cls):
        for process in cls.processes:
            stop(process)
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def wait_for(self, *topics, stamp, seconds=5.0):
        deadline = time.monotonic() + seconds
        keys = [(topic, stamp.sec, stamp.nanosec) for topic in topics]
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if all(key in self.answers for key in keys):
                return [self.answers[key] for key in keys]
        return None

    def wait_for_subscribers(self, *publishers):
        deadline = time.monotonic() + 20
        while any(p.get_subscription_count() == 0 for p in publishers):
            self.assertLess(time.monotonic(), deadline, "The node did not start")
            self.spin(0.1)
        self.spin(0.5)

    def stamp(self, message, seconds):
        type(self).time += seconds
        message.header.frame_id = "camera_left_optical"
        message.header.stamp.sec = int(self.time)
        message.header.stamp.nanosec = int(self.time % 1 * 1e9)
        return message.header.stamp

    def send_picture(self, picture, seconds=0.1, encoding="rgb8"):
        message = Image(height=HEIGHT, width=WIDTH, encoding=encoding, step=WIDTH * 3)
        message.data = picture.tobytes()
        stamp = self.stamp(message, seconds)
        self.image.publish(message)
        return stamp


class RecognitionAndTracking(NodeTest):
    fake_recognition = False

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.processes += [start("image_recognition", max_fps=100.0),
                          start("object_tracking", objects="person, cat")]

    def check_box(self, detection, left, top, width, height):
        """The picture that was pasted must hold the box, and the box must fill most of it."""
        box = detection.bbox
        x1, y1 = box.center.position.x - box.size_x / 2, box.center.position.y - box.size_y / 2
        inside = (max(0, min(x1 + box.size_x, left + width) - max(x1, left))
                  * max(0, min(y1 + box.size_y, top + height) - max(y1, top)))
        self.assertGreater(inside, 0.85 * box.size_x * box.size_y)
        self.assertGreater(inside, 0.5 * width * height)

    def test_1_names_and_boxes(self):
        self.wait_for_subscribers(self.image)
        picture = draw([("person", 30, 60, 300), ("cat", 360, 150, 170)])
        for encoding, data in (("rgb8", picture), ("bgr8", picture[..., ::-1])):
            with self.subTest(encoding):
                stamp = self.send_picture(data, encoding=encoding)
                answer = self.wait_for("/image_recognition/detections",
                                       "/image_recognition/image", stamp=stamp)
                self.assertIsNotNone(answer, "No answer")
                # The best two. The model also takes the helmet for a computer mouse.
                found = {d.results[0].hypothesis.class_id: d for d in answer[0].detections[:2]}
                self.assertEqual(set(found), {"person", "cat"})
                self.check_box(found["person"], 30, 60, 300, 300)
                self.check_box(found["cat"], 360, 150, 256, 170)
                self.assertNotEqual(bytes(answer[1].data), picture[..., ::-1].tobytes())

    def test_2_nothing_there(self):
        noise = np.random.default_rng(0).integers(0, 255, (HEIGHT, WIDTH, 3), np.uint8)
        stamp = self.send_picture(cv2.GaussianBlur(noise, (5, 5), 0))
        answer = self.wait_for("/image_recognition/detections", stamp=stamp)
        self.assertIsNotNone(answer, "No answer")
        self.assertEqual(answer[0].detections, [])
        start_time = time.monotonic()
        for _ in range(20):
            stamp = self.send_picture(draw([("cat", 200, 100, 200)]))
            self.assertIsNotNone(self.wait_for("/image_recognition/detections", stamp=stamp))
        print(f"{(time.monotonic() - start_time) * 50:.0f} ms from picture to answer")

    def test_3_follows_moving_objects(self):
        ids, targets = {}, set()
        for step in range(25):
            things = [("person", 10 + 8 * step, 60, 300), ("cat", 370 - 6 * step, 300 - 6 * step, 150)]
            if step in (12, 13, 14, 15):
                things.pop(0)  # the person is hidden for a moment
            else:
                things.reverse()  # the person is in front
            stamp = self.send_picture(draw(things))
            answer = self.wait_for("/object_tracking/tracks", "/object_tracking/target", stamp=stamp)
            self.assertIsNotNone(answer, "No answer")
            names = [d.results[0].hypothesis.class_id for d in answer[0].detections]
            for detection in answer[0].detections:
                ids.setdefault(detection.results[0].hypothesis.class_id, set()).add(detection.id)
            if step in (13, 14, 15):
                self.assertNotIn("person", names)
                self.assertEqual(answer[1].detections, [])
            targets.update(d.id for d in answer[1].detections)
        print("numbers given:", ids, "target:", targets)
        self.assertEqual(len(ids["person"]), 1)
        self.assertEqual(targets, ids["person"])  # the biggest, and kept while hidden
        shown = self.wait_for("/object_tracking/image", stamp=stamp)
        self.assertIsNotNone(shown, "No marked picture")
        if os.environ.get("SAVE_PICTURE"):
            view = np.frombuffer(shown[0].data, np.uint8).reshape(HEIGHT, WIDTH, 3)
            cv2.imwrite(os.environ["SAVE_PICTURE"], view)


class Tracking(NodeTest):
    """Tracking alone, with made-up detections, so every case is exact."""
    fake_recognition = True

    def setUp(self):
        self.process = start("object_tracking", objects="person, dog", lost_time=0.5)
        self.processes.append(self.process)
        self.wait_for_subscribers(self.found, self.info, self.depth)
        self.addCleanup(lambda: (stop(self.process), self.spin(0.5)))

    def send(self, things, seconds=0.1, topics=("/object_tracking/tracks",
                                                "/object_tracking/target")):
        """Send boxes as (name, centre x, centre y, width, height) and return the answers."""
        message = Detection2DArray()
        stamp = self.stamp(message, seconds)
        for name, x, y, width, height in things:
            result = ObjectHypothesisWithPose()
            result.hypothesis.class_id, result.hypothesis.score = name, 0.8
            detection = Detection2D(header=message.header, results=[result])
            detection.bbox.center.position.x, detection.bbox.center.position.y = float(x), float(y)
            detection.bbox.size_x, detection.bbox.size_y = float(width), float(height)
            message.detections.append(detection)
        self.found.publish(message)
        answer = self.wait_for(*topics, stamp=stamp)
        self.assertIsNotNone(answer, "No answer")
        return [a.detections for a in answer]

    def test_people_passing_each_other(self):
        rng = np.random.default_rng(1)
        ids = {"right": set(), "left": set()}
        for step in range(40):
            boxes = [("person", 100 + 10 * step, 200, 60, 150), ("person", 500 - 10 * step, 260, 60, 150)]
            boxes = [(n, *(np.array(b) + rng.normal(0, 2, 4))) for n, *b in boxes]
            tracks, _ = self.send(boxes if step % 2 else boxes[::-1])
            for track in tracks:
                direction = "right" if abs(track.bbox.center.position.y - 200) < 30 else "left"
                ids[direction].add(track.id)
        self.assertEqual([len(ids["right"]), len(ids["left"])], [1, 1], ids)
        self.assertNotEqual(ids["right"], ids["left"])

    def test_numbers_and_target(self):
        near, far = ("person", 150, 240, 100, 250), ("dog", 450, 300, 60, 50)
        car = ("car", 300, 100, 200, 100)
        self.assertEqual(self.send([near])[0], [])  # one picture is not enough
        self.send([near, car])
        tracks, target = self.send([near, car])
        self.assertEqual([t.results[0].hypothesis.class_id for t in tracks], ["person"])
        first = tracks[0].id
        self.assertEqual([t.id for t in target], [first])

        # A bigger object doesn't take over, not even while the target is briefly hidden.
        big = ("dog", 450, 300, 300, 300)
        for _ in range(3):
            self.send([near, big])
        self.assertEqual([t.id for t in self.send([near, big])[1]], [first])
        for _ in range(4):
            self.assertEqual(self.send([big])[1], [])
        tracks, target = self.send([near, big])
        self.assertEqual([t.id for t in target], [first])

        # Once it has been gone for longer than lost_time, another one becomes the target.
        for _ in range(7):
            _, target = self.send([big])
        self.assertEqual([t.results[0].hypothesis.class_id for t in target], ["dog"])
        for _ in range(4):
            tracks, _ = self.send([near, big])
        self.assertNotIn(first, [t.id for t in tracks])
        self.assertEqual(len(tracks), 2)

        for _ in range(2):
            self.assertEqual(self.send([], 1.0), [[], []])

    def test_position_from_depth(self):
        box = ("person", 420, 200, 100, 200)
        for _ in range(3):
            tracks, _ = self.send([box])
        self.assertTrue(math.isnan(tracks[0].results[0].pose.pose.position.z))

        info = CameraInfo(height=HEIGHT, width=WIDTH, distortion_model="plumb_bob")
        info.d = [0.0] * 5
        info.k = [FOCAL, 0.0, 320.0, 0.0, FOCAL, 240.0, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [FOCAL, 0.0, 320.0, 0.0, 0.0, FOCAL, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.info.publish(info)
        disparity = np.full((HEIGHT, WIDTH), FOCAL * BASELINE / 4.0, np.float32)  # wall at 4 m
        disparity[110:290, 380:460] = FOCAL * BASELINE / 2.0                      # person at 2 m
        disparity[::3] = -1.0                                                     # no match
        depth = DisparityImage(f=FOCAL, t=BASELINE, min_disparity=0.0, max_disparity=63.0)
        depth.image = Image(height=HEIGHT, width=WIDTH, encoding="32FC1", step=WIDTH * 4,
                            data=disparity.tobytes())
        self.stamp(depth, 0.1)
        self.depth.publish(depth)
        self.spin(0.5)
        tracks, target = self.send([box], 0.02)
        for track in (tracks[0], target[0]):
            position = track.results[0].pose.pose.position
            self.assertAlmostEqual(position.z, 2.0, delta=0.02)
            self.assertAlmostEqual(position.x, 2.0 * 100 / FOCAL, delta=0.03)
            self.assertAlmostEqual(position.y, 2.0 * -40 / FOCAL, delta=0.03)
        # Old depth must not be used.
        tracks, _ = self.send([box], 0.4)
        self.assertTrue(math.isnan(tracks[0].results[0].pose.pose.position.z))


class WrongSettings(unittest.TestCase):
    def test_unknown_object_is_refused(self):
        for objects, reason in (("persn", "unknown name 'persn'"), ("person,,all", "'all'")):
            with self.subTest(objects):
                process = start("object_tracking", objects=objects)
                errors = process.communicate(timeout=20)[1]
                self.assertNotEqual(process.returncode, 0)
                self.assertIn(reason, errors)
                self.assertIn("person, bicycle, car", errors)


if __name__ == "__main__":
    unittest.main()
