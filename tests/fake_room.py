"""Publish made-up stereo pictures from a camera flying circles in a room: fake_room.py WIDTH HEIGHT FPS

The camera looks outwards and turns once every LAP seconds, so it sees every wall and comes back
to where it started. It holds still until something has been using the pictures for WAIT seconds, so
a map always starts from START.
"""
import math
import sys

import cv2
import numpy as np
import rclpy
from fake_camera import BASELINE, FOCAL, FakeCamera

ROOM = np.array([[-4.0, -3.0, 0.0], [4.0, 3.0, 2.6]], np.float32)  # two opposite corners, metres
HEIGHT, RADIUS, LAP = 1.2, 1.2, 40.0                               # metres, metres, seconds
START = (RADIUS, 0.0, HEIGHT)                                      # where the map's origin ends up
WAIT = 3.0                                                         # seconds
PIXELS_PER_METRE = 100


class FakeRoom(FakeCamera):
    def __init__(self, width, height, fps):
        rng = np.random.default_rng(1)
        size = int((ROOM[1] - ROOM[0]).max() * PIXELS_PER_METRE) + 8
        walls = []
        for _ in range(6):
            # Large and small blotches, so there is something to match from near and far.
            texture = sum(
                cv2.resize(rng.random((size // step, size // step), np.float32), (size, size),
                           interpolation=cv2.INTER_CUBIC) for step in (3, 8, 25))
            texture = cv2.normalize(texture, None, 0, 255, cv2.NORM_MINMAX, cv2.CV_8U)
            color = rng.integers(120, 255, 3) / 255
            walls.append((texture[..., None] * color).astype(np.uint8))
        self.walls = np.concatenate(walls)  # one below the other, so one lookup draws them all
        focal = FOCAL * width / 640
        u, v = np.meshgrid(np.arange(width, dtype=np.float32), np.arange(height, dtype=np.float32))
        # Directions in the drone's frame: x forward, y left, z up.
        self.rays = np.stack([np.ones_like(u), (width / 2 - u) / focal, (height / 2 - v) / focal])
        self.angle, self.turn = 0.0, 2 * math.pi / (LAP * fps)
        self.waiting = round(WAIT * fps)
        super().__init__(width, height, fps, False, focal)

    def draw(self, position):
        c, s = math.cos(self.angle), math.sin(self.angle)
        rays = np.stack([c * self.rays[0] - s * self.rays[1],
                         s * self.rays[0] + c * self.rays[1], self.rays[2]])
        with np.errstate(divide="ignore"):
            reach = np.stack([(ROOM[int(side)][axis] - position[axis]) / rays[axis]
                              for axis in range(3) for side in (0, 1)])
        reach[~(reach > 0)] = np.inf
        nearest = reach.argmin(0)
        distance = reach.min(0)
        x, y, z = (rays[axis] * distance + position[axis] - ROOM[0][axis] for axis in range(3))
        across = np.where(nearest < 2, y, x) * PIXELS_PER_METRE
        up = np.where(nearest < 4, z, y) * PIXELS_PER_METRE + nearest * self.walls.shape[1]
        return cv2.remap(self.walls, across.astype(np.float32), up.astype(np.float32),
                         cv2.INTER_LINEAR)

    def publish(self):
        c, s = math.cos(self.angle), math.sin(self.angle)
        left = np.array([RADIUS * c, RADIUS * s, HEIGHT])
        to_right = np.array([s, -c, 0.0]) * BASELINE
        for (image, *_), position in zip(self.sides, (left, left + to_right)):
            image.data = self.draw(position).tobytes()
        if self.waiting > 0:
            self.waiting -= self.sides[0][1].get_subscription_count() > 0
        else:
            self.angle += self.turn
        super().publish()


if __name__ == "__main__":
    rclpy.init()
    try:
        rclpy.spin(FakeRoom(int(sys.argv[1]), int(sys.argv[2]), float(sys.argv[3])))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
