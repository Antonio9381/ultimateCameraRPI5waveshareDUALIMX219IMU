"""Draws racing gates as the camera would see them, with the true position known."""
import cv2
import numpy as np

WIDTH, HEIGHT = 640, 480
MATRIX = np.array([[430.0, 0, 322], [0, 430, 238], [0, 0, 1]])
DISTORTION = np.array([-0.28, 0.07, 0.0005, -0.0004, 0.0])  # a typical wide lens
PINK = (255, 40, 150)  # red, green, blue
SCALE = 3              # draw larger, then shrink, for smooth edges


def rotation(yaw=0.0, pitch=0.0, roll=0.0):
    """The gate's turn as seen by the camera, in degrees."""
    x, y, z = np.radians([pitch, yaw, roll])
    turn_x, turn_y, turn_z = (cv2.Rodrigues(np.array(v, float))[0]
                              for v in ((x, 0, 0), (0, y, 0), (0, 0, z)))
    return turn_z @ turn_y @ turn_x


def pink_shapes(width, height, style):
    """Outlines on the gate, in metres from its centre. Holes come from drawing 'open' ones."""
    x, y = width / 2, height / 2
    if style == "frame":
        inner = 0.12
        return [([(-x, -y), (x, -y), (x, y), (-x, y)], True),
                ([(-x + inner, -y + inner), (x - inner, -y + inner),
                  (x - inner, y - inner), (-x + inner, y - inner)], False)]
    size, shapes = min(width, height) / 6, []
    for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
        if style == "round":
            angles = np.linspace(0, 2 * np.pi, 40, endpoint=False)
            points = [(sx * (x - size / 2) + size / 2 * np.cos(a),
                       sy * (y - size / 2) + size / 2 * np.sin(a)) for a in angles]
        elif style == "L":
            points = [(0, 0), (2 * size, 0), (2 * size, size / 2), (size / 2, size / 2),
                      (size / 2, 2 * size), (0, 2 * size)]
            points = [(sx * (x - px), sy * (y - py)) for px, py in points]
        else:
            points = [(sx * px, sy * py) for px in (x, x - size) for py in (y, y - size)]
            points = [points[i] for i in (0, 1, 3, 2)]
        shapes.append((points, True))
    return shapes


class Scene:
    def __init__(self, seed=0, distortion=DISTORTION):
        self.random = np.random.default_rng(seed)
        self.distortion = distortion
        # For each pixel of the bent picture, where it lies in a straight one.
        rows, columns = np.mgrid[0:HEIGHT * SCALE, 0:WIDTH * SCALE].astype(np.float32)
        pixels = np.stack([(columns + 0.5) / SCALE - 0.5, (rows + 0.5) / SCALE - 0.5], -1)
        self.rays = cv2.undistortPoints(
            pixels.reshape(-1, 1, 2), MATRIX, distortion).reshape(*rows.shape, 2)
        ground = np.linspace(0, 1, HEIGHT * SCALE)[:, None, None]
        colours = np.where(ground < 0.5, (150, 175, 200), (95, 110, 70))
        self.background = np.broadcast_to(colours, (*rows.shape, 3)).astype(np.uint8)

    def draw(self, gates, blur=0, brightness=1.0, noise=4.0, spots=()):
        """gates: list of dicts with position, turn, width, height and style. Farthest first."""
        picture = self.background.copy()
        for gate in gates:
            self._draw_gate(picture, **gate)
        for x, y, radius in spots:
            cv2.circle(picture, (int(x * SCALE), int(y * SCALE)), int(radius * SCALE), PINK, -1)
        if blur:
            picture = cv2.blur(picture, (int(blur * SCALE), 1))
        picture = cv2.resize(picture, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
        grain = self.random.normal(0, noise, picture.shape)
        return np.clip(picture * brightness + grain, 0, 255).astype(np.uint8)

    def _draw_gate(self, picture, position, turn=None, width=1.5, height=1.5, style="squares"):
        turn = np.eye(3) if turn is None else turn
        # Follow every pixel's line of sight to the gate's plane, then test it in gate metres.
        normal = turn[:, 2]
        towards = self.rays[..., 0] * normal[0] + self.rays[..., 1] * normal[1] + normal[2]
        with np.errstate(divide="ignore", invalid="ignore"):
            depth = float(normal @ position) / towards
        seen = np.isfinite(depth) & (depth > 0)
        depth = np.where(seen, depth, 0)
        offset = [self.rays[..., 0] * depth - position[0], self.rays[..., 1] * depth - position[1],
                  depth - position[2]]
        across = sum(turn[i, 0] * offset[i] for i in range(3))
        down = sum(turn[i, 1] * offset[i] for i in range(3))
        pixels = 300  # per metre of the gate's own drawing
        centre = np.array([width, height]) * pixels / 2 + 5
        card = np.zeros((int(height * pixels) + 10, int(width * pixels) + 10), np.uint8)
        for points, solid in pink_shapes(width, height, style):
            cv2.fillPoly(card, [np.round((np.array(points) * pixels + centre) * 16).astype(int)],
                         255 if solid else 0, shift=4)
        on_gate = cv2.remap(card, np.where(seen, across * pixels + centre[0], -9).astype(np.float32),
                            np.where(seen, down * pixels + centre[1], -9).astype(np.float32),
                            cv2.INTER_NEAREST)
        picture[on_gate > 0] = PINK
