"""Publish a made-up stereo pair: fake_camera.py WIDTH HEIGHT FPS BOARD

BOARD is false for a flat surface, or true for a checkerboard that moves every second.
"""
import itertools
import sys

import cv2
import numpy as np
import rclpy
from fake_board import FakeStereo, poses
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

FOCAL, BASELINE, SHIFT = 430.0, 0.06, 20  # pixels, metres, pixels
DISTANCE = FOCAL * BASELINE / SHIFT       # 1.29 m
GAP = Duration(nanoseconds=3_000_000)     # the real cameras don't capture at the same instant


class FakeCamera(Node):
    def __init__(self, width, height, fps, board, focal=FOCAL):
        super().__init__("fake_camera")
        noise = np.random.default_rng(0).integers(0, 255, (height, width + SHIFT), np.uint8)
        texture = cv2.normalize(cv2.GaussianBlur(noise, (5, 5), 0), None, 0, 255, cv2.NORM_MINMAX)
        self.sides = []
        for index, side in enumerate(("left", "right")):
            view = texture[:, index * SHIFT:index * SHIFT + width]
            image = Image(height=height, width=width, encoding="rgb8", step=width * 3)
            image.data = cv2.cvtColor(view, cv2.COLOR_GRAY2RGB).tobytes()
            info = CameraInfo(height=height, width=width, distortion_model="plumb_bob")
            cx, cy = width / 2, height / 2
            info.d = [0.0] * 5
            info.k = [focal, 0.0, cx, 0.0, focal, cy, 0.0, 0.0, 1.0]
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            info.p = [focal, 0.0, cx, -focal * BASELINE * index,
                      0.0, focal, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            image.header.frame_id = info.header.frame_id = f"camera_{side}_optical"
            self.sides.append((
                image, self.create_publisher(Image, f"/stereo/{side}/image_raw", 1),
                info, self.create_publisher(CameraInfo, f"/stereo/{side}/camera_info", 1)))
        self.create_timer(1 / fps, self.publish)
        if board:
            stereo = FakeStereo(width, height)
            views = [[cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB).tobytes() for gray in stereo.draw(*pose)]
                     for pose in poses()]
            self.views = itertools.cycle(views)
            self.create_timer(1.0, self.next_view)

    def next_view(self):
        for (image, *_), data in zip(self.sides, next(self.views)):
            image.data = data

    def publish(self):
        stamp = self.get_clock().now()
        for image, image_publisher, info, info_publisher in self.sides:
            image.header.stamp = info.header.stamp = stamp.to_msg()
            image_publisher.publish(image)
            info_publisher.publish(info)
            stamp += GAP


if __name__ == "__main__":
    rclpy.init()
    try:
        rclpy.spin(FakeCamera(int(sys.argv[1]), int(sys.argv[2]), float(sys.argv[3]),
                              sys.argv[4] == "true"))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
