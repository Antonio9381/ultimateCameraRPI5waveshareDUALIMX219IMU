"""Draw a checkerboard as two slightly imperfect cameras would see it."""
import cv2
import numpy as np

BOARD, SQUARE, LENS_GAP = (8, 6), 0.025, 0.06  # inner corners, metres, metres


class FakeStereo:
    def __init__(self, width=640, height=480):
        self.size = width, height
        scale = width / 640
        self.k = {"left": np.array([[432.0, 0, 322], [0, 431, 238], [0, 0, 1]]),
                  "right": np.array([[428.0, 0, 317], [0, 429, 243], [0, 0, 1]])}
        for k in self.k.values():
            k[:2] *= scale
        self.d = {"left": np.array([-0.05, 0.02, 0.0005, -0.0005]),
                  "right": np.array([-0.04, 0.015, -0.0005, 0.0005])}
        # The right camera is turned a little, as real ones are.
        self.rotation = cv2.Rodrigues(np.array([0.008, -0.012, 0.005]))[0]
        self.shift = self.rotation @ np.array([-LENS_GAP, 0.0005, 0.0003])
        # Two samples each way per pixel give smooth edges.
        xs, ys = np.meshgrid((np.arange(width * 2) - 0.5) / 2, (np.arange(height * 2) - 0.5) / 2)
        pixels = np.stack([xs.ravel(), ys.ravel()], 1).reshape(-1, 1, 2)
        self.rays = {side: np.c_[cv2.undistortPoints(pixels, self.k[side], self.d[side])[:, 0],
                                 np.ones(len(pixels))] for side in self.k}

    def draw(self, turn, position):
        """Return both pictures of the board, turned by (x, y, z) radians and centred at position."""
        board_rotation = cv2.Rodrigues(np.array(turn, float))[0]
        pictures = []
        for side in ("left", "right"):
            r, t = board_rotation, np.array(position, float)
            if side == "right":
                r, t = self.rotation @ r, self.rotation @ t + self.shift
            normal = r[:, 2]
            rays = self.rays[side]
            points = rays * ((normal @ t) / (rays @ normal))[:, None] - t
            cells = points @ r[:, :2] / SQUARE + (np.array(BOARD) + 1) / 2
            inside = np.all((cells >= 0) & (cells < np.array(BOARD) + 1), axis=1)
            paper = np.all((cells >= -0.8) & (cells < np.array(BOARD) + 1.8), axis=1)
            dark = inside & (np.floor(cells).astype(int).sum(1) % 2 == 0)
            image = np.where(dark, 25, np.where(paper, 225, 110)).astype(np.uint8)
            image = cv2.resize(image.reshape(self.size[1] * 2, -1), self.size,
                               interpolation=cv2.INTER_AREA)
            pictures.append(cv2.GaussianBlur(image, (3, 3), 0))
        return pictures


def poses():
    """Board positions that cover the picture, with different distances and tilts."""
    tilts = [(0, 0), (0.45, 0), (0, 0.45), (-0.45, 0.2), (0.2, -0.5)]
    result = []
    for z in (0.3, 0.5, 0.8):
        for row in (-1, 0, 1):
            for column in (-1, 0, 1):
                # Keep the whole board in view of both cameras.
                room_x, room_y = 0.68 * z - 0.17, 0.52 * z - 0.12
                a, b = tilts[len(result) % len(tilts)]
                result.append(((a, b, 0.03 * column),
                               (0.03 + column * max(room_x, 0), row * max(room_y, 0), z)))
    return result
