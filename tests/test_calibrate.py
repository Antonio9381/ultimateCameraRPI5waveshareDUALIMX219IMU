"""Calibration tests with drawn pictures. They need OpenCV, but not ROS 2 or a camera."""
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    import numpy as np
    import calibrate
    from fake_board import BOARD, LENS_GAP, SQUARE, FakeStereo, poses
except ImportError as err:
    raise unittest.SkipTest(f"needs OpenCV: {err}")


class CalibrateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.camera = FakeStereo()
        cls.pairs = [cls.camera.draw(*pose) for pose in poses()]

    def session(self, folder, square=SQUARE):
        outputs = {side: Path(folder, f"{side}.yaml") for side in ("left", "right")}
        return calibrate.Session(BOARD, square, outputs, LENS_GAP)

    def feed(self, session, pairs):
        for left, right in pairs:
            for _ in range(calibrate.STILL_FRAMES + 1):
                session.add(left, right, 0.004)

    def test_recovers_the_cameras(self):
        with tempfile.TemporaryDirectory() as folder:
            session = self.session(folder)
            self.feed(session, self.pairs)
            self.assertTrue(session.ready(), session.state())
            self.assertTrue(session.finish(self.camera.size), session.state())
            print(session.state()["message"], file=sys.stderr)
            left, right = (yaml.safe_load(Path(folder, f"{side}.yaml").read_text())
                           for side in ("left", "right"))
        for side, data in (("left", left), ("right", right)):
            found = np.reshape(data["camera_matrix"]["data"], (3, 3))
            np.testing.assert_allclose(found[:2], self.camera.k[side][:2], atol=4)
        projection = right["projection_matrix"]["data"]
        self.assertAlmostEqual(-projection[3] / projection[0], LENS_GAP, delta=0.001)
        self.assertEqual(left["projection_matrix"]["data"][3], 0)
        self.assertEqual((left["image_width"], left["image_height"]), self.camera.size)

    def test_mistakes_are_not_saved(self):
        swapped = [(right, left) for left, right in self.pairs]
        for pairs, square, message in ((swapped, SQUARE, "swapped"),
                                       (self.pairs, SQUARE * 1.2, "--square")):
            with self.subTest(message), tempfile.TemporaryDirectory() as folder:
                session = self.session(folder, square)
                self.feed(session, pairs)
                with mock.patch("sys.stderr"):
                    self.assertFalse(session.finish(self.camera.size))
                self.assertIn(message, session.state()["problem"])
                self.assertEqual(session.state()["views"], 0)
                self.assertEqual(list(Path(folder).iterdir()), [])

    def test_takes_only_still_and_new_views(self):
        with tempfile.TemporaryDirectory() as folder:
            session = self.session(folder)
            for shift in range(8):  # moving all the time
                session.add(*self.camera.draw((0, 0, 0), (shift * 0.004, 0, 0.5)), 0)
            self.assertEqual(session.state()["views"], 0)
            for _ in range(10):     # still, but always the same view
                session.add(*self.pairs[13], 0)
            self.assertEqual(session.state()["views"], 1)
            self.assertFalse(session.ready())

    def test_upside_down_order_is_fixed(self):
        corners = np.float32([[0, 0], [10, 0], [0, 5], [10, 5]])
        np.testing.assert_array_equal(calibrate.match_order(corners, corners[::-1]), corners)


if __name__ == "__main__":
    unittest.main()
