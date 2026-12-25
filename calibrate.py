#!/usr/bin/env python3
"""Calibrate the two cameras with a printed checkerboard, using a web page as the screen.

  ./docker.sh calibrate --square 25

--square is the measured side of one square in millimetres. The page shows both cameras, takes a
picture whenever the board is held still in a new place, and says where to move the board next.
The result is saved where run.py looks for it.
"""
import argparse
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent
MIN_VIEWS, MAX_VIEWS = 20, 60
STILL_FRAMES = 3        # detections in a row without movement
STILL_PIXELS = 1.0      # at 640 pixels wide
NEW_VIEW = 0.2          # how different a view must be from the ones already taken
# How much each measure must vary over all views, and what to tell the person if it hasn't.
GOALS = {
    "Side to side": (0.4, "Move the board to the left and right edges of the picture."),
    "Up and down": (0.4, "Move the board to the top and bottom of the picture."),
    "Near and far": (0.2, "Move the board closer, then further away."),
    "Tilt": (0.35, "Tilt the board: turn one side, then the top, towards the camera."),
}
GOOD_ERROR, WORST_ERROR = 0.5, 1.0  # pixels


class CalibrationError(Exception):
    pass


def find_board(gray, board):
    """Return the board's corners as an (n, 2) array, or None."""
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    found, corners = cv2.findChessboardCorners(gray, board, flags=flags)
    if not found:
        return None
    # Keep the search window smaller than a square, or it can lock on to the next corner.
    grid = corners.reshape(board[1], board[0], 2)
    gap = min(np.linalg.norm(np.diff(grid, axis=0), axis=2).min(),
              np.linalg.norm(np.diff(grid, axis=1), axis=2).min())
    window = int(np.clip(gap / 2 - 1, 2, 11))
    criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
    return cv2.cornerSubPix(gray, corners, (window, window), (-1, -1), criteria).reshape(-1, 2)


def match_order(left, right):
    """The board looks the same upside down, so make both cameras count from the same corner."""
    return right[::-1].copy() if np.dot(left[-1] - left[0], right[-1] - right[0]) < 0 else right


def describe_view(corners, board, size):
    """Board position, apparent size and tilt, each roughly 0 to 1."""
    grid = corners.reshape(board[1], board[0], 2)
    a, b, c, d = grid[0, 0], grid[0, -1], grid[-1, -1], grid[-1, 0]
    (p, q) = (c - a), (d - b)
    area = abs(p[0] * q[1] - p[1] * q[0]) / 2
    # Tilting makes opposite sides differ in length, or makes the corners less square.
    side = [np.linalg.norm(v) for v in (b - a, c - b, d - c, a - d)]
    uneven = max(abs(np.log(side[0] / side[2])), abs(np.log(side[1] / side[3])))
    u, v = a - b, c - b
    angle = np.arccos(np.clip(np.dot(u, v) / (np.linalg.norm(u) * np.linalg.norm(v)), -1, 1))
    squash = abs(np.log((side[0] + side[2]) / (side[1] + side[3])
                        * (board[1] - 1) / (board[0] - 1)))
    tilt = min(1.0, uneven + 2 * abs(np.pi / 2 - angle) + squash)
    x, y = corners.mean(axis=0) / size
    return np.array([x, y, np.sqrt(area / (size[0] * size[1])), tilt])


def solve(lefts, rights, board, square, size):
    """Work out both cameras. Returns the values for the two files, and how good they are."""
    points = np.zeros((board[0] * board[1], 3), np.float32)
    points[:, :2] = np.mgrid[:board[0], :board[1]].T.reshape(-1, 2) * square
    lefts, rights = ([np.float32(v).reshape(-1, 1, 2) for v in views] for views in (lefts, rights))

    def one_camera(views):
        # The third distortion value needs a wider lens to be measured well, so it stays 0.
        return cv2.calibrateCameraExtended([points] * len(views), views, size, None, None,
                                           flags=cv2.CALIB_FIX_K3)

    errors = np.maximum(one_camera(lefts)[7].ravel(), one_camera(rights)[7].ravel())
    keep = errors <= max(0.5, 3 * np.median(errors))  # drop blurred or misread views
    lefts = [v for v, ok in zip(lefts, keep) if ok]
    rights = [v for v, ok in zip(rights, keep) if ok]
    _, k1, d1, *_ = one_camera(lefts)
    _, k2, d2, *_ = one_camera(rights)
    _, k1, d1, k2, d2, rotation, shift, *_ = cv2.stereoCalibrate(
        [points] * len(lefts), lefts, rights, k1, d1, k2, d2, size,
        flags=cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_K3)
    r1, r2, p1, p2, *_ = cv2.stereoRectify(k1, d1, k2, d2, size, rotation, shift,
                                           flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
    # After straightening, a point must be on the same row in both pictures. Depth relies on it.
    rows = [np.concatenate([cv2.undistortPoints(v, k, d, R=r, P=p)[:, 0, 1] for v in views])
            for views, k, d, r, p in ((lefts, k1, d1, r1, p1), (rights, k2, d2, r2, p2))]
    return {
        "left": (k1, d1, r1, p1),
        "right": (k2, d2, r2, p2),
        "error": float(np.sqrt(np.mean((rows[0] - rows[1]) ** 2))),
        "lens_gap": float(np.linalg.norm(shift)),
        "swapped": bool(shift[0, 0] > 0),
        "views": len(lefts),
    }


def check_result(result, lens_gap):
    """Raise if the result must not be used. Return a warning, or None."""
    if result["swapped"]:
        raise CalibrationError("Left and right are swapped. Swap left_camera and right_camera "
                               "under camera_params in config.yaml, then calibrate again.")
    if result["error"] > WORST_ERROR:
        raise CalibrationError(f"The two pictures don't line up well enough ({result['error']:.2f} "
                               "pixels off). Check that the board is flat and sharp, then try again.")
    if lens_gap and abs(result["lens_gap"] / lens_gap - 1) > 0.1:
        raise CalibrationError(
            f"The lenses measured {result['lens_gap'] * 1000:.0f} mm apart, but this camera's are "
            f"{lens_gap * 1000:.0f} mm apart. Check the --square size, then calibrate again.")
    if result["error"] > GOOD_ERROR:
        return "Usable, but a flatter board or better light would give better depth."
    return None


def save(path, name, size, values):
    """Write a ROS camera file, keeping the previous one as .bak."""
    def matrix(array):
        rows, cols = array.shape
        return {"rows": rows, "cols": cols, "data": [float(v) for v in array.ravel()]}
    k, d, r, p = values
    data = {
        "image_width": size[0], "image_height": size[1], "camera_name": name,
        "camera_matrix": matrix(k), "distortion_model": "plumb_bob",
        "distortion_coefficients": matrix(d.reshape(1, -1)[:, :5]),
        "rectification_matrix": matrix(r), "projection_matrix": matrix(p),
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        path.replace(path.with_name(path.name + ".bak"))
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    # Docker runs as root. Give the files to whoever owns the repo.
    owner = ROOT.stat()
    for item in (path.parent, path):
        try:
            os.chown(item, owner.st_uid, owner.st_gid)
        except PermissionError:
            pass


class Session:
    """Collects views of the board and keeps what the web page shows."""

    def __init__(self, board, square, outputs, lens_gap):
        self.board, self.square = board, square
        self.outputs, self.lens_gap = outputs, lens_gap
        self.lock = threading.Lock()
        self.picture = None
        self.gaps = deque(maxlen=300)
        self.finish_requested = False
        self.done = False
        self.restart()

    def restart(self):
        with self.lock:
            self.lefts, self.rights, self.measures = [], [], []
            self.previous, self.still = None, 0
            self.finish_requested = False
            self.message, self.problem = "Waiting for pictures from both cameras.", None

    def progress(self):
        if not self.measures:
            return dict.fromkeys(GOALS, 0.0)
        spread = np.ptp(np.array(self.measures), axis=0)
        return {name: float(min(1.0, value / goal))
                for value, (name, (goal, _)) in zip(spread, GOALS.items())}

    def state(self):
        with self.lock:
            return {"views": len(self.measures), "needed": MIN_VIEWS, "progress": self.progress(),
                    "message": self.message, "problem": self.problem, "done": self.done,
                    "can_finish": len(self.measures) >= MIN_VIEWS and not self.done}

    def add(self, left, right, gap):
        """Look at one pair of grey pictures."""
        size = left.shape[1], left.shape[0]
        corners = [find_board(left, self.board), find_board(right, self.board)]
        pictures = []
        for gray, found in zip((left, right), corners):
            colour = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            if found is not None:
                cv2.drawChessboardCorners(colour, self.board, found.reshape(-1, 1, 2), True)
            pictures.append(colour)
        with self.lock:
            self.picture = cv2.imencode(".jpg", np.hstack(pictures))[1].tobytes()
            self.gaps.append(gap)
            if any(found is None for found in corners):
                self.previous, self.still = None, 0
                unseen = [side for side, c in zip(("left", "right"), corners) if c is None]
                self.message = ("Hold the whole board in view of both cameras. "
                                f"Not seen by: {' and '.join(unseen)}.")
                return
            corners[1] = match_order(*corners)
            both = np.concatenate(corners)
            limit = STILL_PIXELS * size[0] / 640
            moved = (np.inf if self.previous is None
                     else np.linalg.norm(both - self.previous, axis=1).max())
            self.previous = both
            self.still = self.still + 1 if moved < limit else 0
            measure = describe_view(corners[0], self.board, size)
            hints = [hint for (_, hint), value in zip(GOALS.values(), self.progress().values())
                     if value < 1]
            hint = hints[0] if hints else "Keep going with new positions and tilts."
            if any(np.abs(measure - old).sum() < NEW_VIEW for old in self.measures):
                self.message = f"Got this position. {hint}"
            elif self.still < STILL_FRAMES:
                self.message = "Hold the board still."
            else:
                self.measures.append(measure)
                self.lefts.append(corners[0])
                self.rights.append(corners[1])
                self.problem = None
                self.message = f"Picture taken. {hint}"

    def ready(self):
        with self.lock:
            count = len(self.measures)
            complete = count >= MIN_VIEWS and min(self.progress().values()) >= 1
            return complete or count >= MAX_VIEWS or (self.finish_requested and count >= MIN_VIEWS)

    def finish(self, size):
        """Calculate and save. Returns False if the person has to try again."""
        with self.lock:
            self.message = "Calculating. This can take a minute."
        try:
            result = solve(self.lefts, self.rights, self.board, self.square, size)
            warning = check_result(result, self.lens_gap)
        except (CalibrationError, cv2.error) as err:
            text = str(err) if isinstance(err, CalibrationError) else "The calculation failed. Try again."
            print(f"Not saved: {text}", file=sys.stderr, flush=True)
            self.restart()
            with self.lock:
                self.problem = text
            return False
        for side, path in self.outputs.items():
            save(path, side, size, result[side])
        lines = [f"Saved. The pictures line up to within {result['error']:.2f} pixels "
                 f"(under {GOOD_ERROR} is good).",
                 f"Distance between the lenses: {result['lens_gap'] * 1000:.1f} mm.",
                 f"Time between the left and right picture: {np.median(self.gaps) * 1000:.1f} ms."]
        if warning:
            lines.append(warning)
        with self.lock:
            self.message, self.done = " ".join(lines), True
        print("\n".join(lines + [f"  {path}" for path in self.outputs.values()]), flush=True)
        return True


PAGE = """<!DOCTYPE html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>Calibrate the camera</title>
<style>
  body { font: 18px/1.5 system-ui, sans-serif; max-width: 1280px; margin: 0 auto; padding: 16px;
         background: #14171a; color: #eceff1; }
  h1 { font-size: 22px; margin: 0 0 8px; }
  img { width: 100%; background: #000; display: block; }
  #message { font-size: 24px; margin: 12px 0; min-height: 72px; }
  #problem { color: #ffb4a8; }
  .sides, .goals { display: grid; grid-template-columns: 1fr 1fr; }
  .goals { grid-template-columns: repeat(auto-fit, minmax(220px, 1fr)); gap: 16px; margin: 16px 0; }
  progress { width: 100%; height: 14px; accent-color: #5bc27a; }
  button { font: inherit; padding: 8px 16px; margin-right: 8px; }
</style>
<h1>Calibrate the camera</h1>
<div class="sides"><span>Left camera</span><span>Right camera</span></div>
<img id="picture" alt="Both cameras">
<div id="message" role="status">Connecting.</div><div id="problem" role="alert"></div>
<div class="goals" id="goals"></div>
<button id="finish" disabled>Finish now</button><button id="restart">Start again</button>
<script>
const $ = id => document.getElementById(id);
let done = false;
const bars = {};
function bar(name, value) {
  if (!bars[name]) {
    const label = document.createElement("label"), meter = document.createElement("progress");
    const text = document.createElement("span");
    label.append(text, meter); $("goals").append(label);
    bars[name] = {text, meter};
  }
  bars[name].text.textContent = name; bars[name].meter.value = value;
}
async function update() {
  try {
    const s = await (await fetch("state")).json();
    done = s.done;
    $("message").textContent = s.message; $("problem").textContent = s.problem || "";
    bar("Pictures", Math.min(1, s.views / s.needed));
    bars["Pictures"].text.textContent = `Pictures: ${s.views} of at least ${s.needed}`;
    for (const [name, value] of Object.entries(s.progress)) bar(name, value);
    $("finish").disabled = !s.can_finish; $("restart").disabled = done;
  } catch { if (!done) $("message").textContent = "Lost contact with the drone. Is the command still running?"; }
  if (!done) setTimeout(update, 300);
}
function picture() {
  const next = new Image();
  next.onload = () => { $("picture").src = next.src; if (!done) setTimeout(picture, 100); };
  next.onerror = () => { if (!done) setTimeout(picture, 1000); };
  next.src = "picture.jpg?" + Date.now();
}
$("finish").onclick = () => fetch("finish", {method: "POST"});
$("restart").onclick = () => fetch("restart", {method: "POST"});
update(); picture();
</script></html>
"""


def make_server(session, port):
    class Handler(BaseHTTPRequestHandler):
        def reply(self, kind, body, status=200):
            self.send_response(status)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/":
                self.reply("text/html; charset=utf-8", PAGE.encode())
            elif path == "/state":
                self.reply("application/json", json.dumps(session.state()).encode())
            elif path == "/picture.jpg" and session.picture:
                self.reply("image/jpeg", session.picture)
            else:
                self.reply("text/plain", b"Not found", 404)

        def do_POST(self):
            if self.path == "/finish":
                session.finish_requested = True
            elif self.path == "/restart":
                session.restart()
            self.reply("text/plain", b"OK")

        def log_message(self, *_):
            pass

    return ThreadingHTTPServer(("", port), Handler)


def own_address():
    """This computer's address on the network. Connecting a UDP socket sends nothing."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        try:
            probe.connect(("192.0.2.1", 9))
            return probe.getsockname()[0]
        except OSError:
            return None


def collect(session, camera_process):
    """Feed the camera pictures to the session until the calibration is saved."""
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.time import Time
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node("calibrate")
    latest = {"left": deque(maxlen=5), "right": deque(maxlen=5)}
    for side, messages in latest.items():
        # rclpy can't take a built-in method directly, so wrap it.
        node.create_subscription(Image, f"/stereo/{side}/image_raw",
                                 lambda message, keep=messages: keep.append(message), 1)
    bridge = CvBridge()

    def seconds(message):
        return Time.from_msg(message.header.stamp).nanoseconds / 1e9

    used = None
    while camera_process.poll() is None:
        rclpy.spin_once(node, timeout_sec=0.1)
        if not (latest["left"] and latest["right"]):
            continue
        # The newest left picture may still be waiting for its partner, so match the closest pair.
        gap, left, right = min(((abs(seconds(a) - seconds(b)), a, b) for a in list(latest["left"])[-2:]
                                for b in latest["right"]), key=lambda pair: pair[0])
        if left.header.stamp == used:
            continue
        used = left.header.stamp
        session.add(bridge.imgmsg_to_cv2(left, "mono8"), bridge.imgmsg_to_cv2(right, "mono8"), gap)
        if session.ready() and session.finish((left.width, left.height)):
            time.sleep(2)  # let the page show the result
            return 0
    print("The camera stopped, so calibration can't go on.", file=sys.stderr)
    return 1


def parse_board(text):
    try:
        columns, rows = (int(part) for part in text.lower().split("x"))
    except ValueError:
        raise argparse.ArgumentTypeError("use COLUMNSxROWS, for example 8x6")
    if min(columns, rows) < 3 or columns == rows:
        raise argparse.ArgumentTypeError("needs at least 3 corners each way, and two different numbers")
    return columns, rows


def main():
    import run
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--square", type=float, required=True, metavar="MM",
                        help="measured side of one square, in millimetres")
    parser.add_argument("--board", type=parse_board, default="8x6", metavar="COLUMNSxROWS",
                        help="inner corners, where four squares meet (default: 8x6)")
    parser.add_argument("--port", type=int, default=8090, help="web page port (default: 8090)")
    parser.add_argument("--config", default=ROOT / "config.yaml", help="config file to use")
    parser.add_argument("--output", type=Path, help="save in this folder instead")
    args = parser.parse_args()
    if not 2 <= args.square <= 500:
        parser.error("--square is in millimetres, for example 25")

    try:
        name = run.load_yaml(args.config).get("camera")
        camera = run.load_folder("cameras").get(name)
    except run.ConfigError as err:
        sys.exit(f"Config error: {err}")
    if camera is None:
        sys.exit(f"Config error: unknown camera '{name}'")
    if args.output:
        outputs = {side: args.output / f"{side}.yaml" for side in ("left", "right")}
    elif camera.get("calibration"):
        outputs = {side: ROOT / path for side, path in camera["calibration"].items()}
    else:
        sys.exit(f"Camera '{name}' has no calibration files in cameras/{name}.yaml")

    session = Session(args.board, args.square / 1000, outputs, camera.get("lens_gap"))
    try:
        server = make_server(session, args.port)
    except OSError as err:
        sys.exit(f"Port {args.port} can't be used ({err.strerror}). Try another with --port.")
    threading.Thread(target=server.serve_forever, daemon=True).start()
    camera_process = subprocess.Popen(
        [sys.executable, ROOT / "run.py", "--camera-only", "--config", args.config],
        start_new_session=True)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
    print("\nOpen this page on any computer on the same network:")
    for host in filter(None, (own_address(), "localhost")):
        note = "  (on the Pi itself)" if host == "localhost" else ""
        print(f"  http://{host}:{args.port}{note}")
    print("Ctrl+C stops without saving.\n", flush=True)
    try:
        return collect(session, camera_process)
    except KeyboardInterrupt:
        return 1
    finally:
        camera_process.send_signal(signal.SIGINT)
        camera_process.wait()


if __name__ == "__main__":
    sys.exit(main())
