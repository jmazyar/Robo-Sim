"""Robo-Sim's helper for live cameras: this computer's cameras, and phone or
network cameras by their address.

    webcam.py list
        Says which cameras this computer has, then ends.
    webcam.py capture SOURCE WIDTH HEIGHT FPS
        Sends pictures of SOURCE, a camera's number or an address, cut and
        scaled to WIDTH x HEIGHT, at most FPS a second, until told to stop.

It talks to Robo-Sim on its output: a line of JSON with a "kind", and when
it has "len": N, exactly N bytes after it, here a JPEG picture. Problems go
to its error output, one per line. A line {"stop": true} on its input, or
the end of its input, stops it. It needs OpenCV: pip install opencv-python.
"""

import json
import os
import sys
import threading
import time
import urllib.parse
import urllib.request

# OpenCV's own warnings, such as for a camera number that is not there,
# would look like problems.
os.environ.setdefault("OPENCV_LOG_LEVEL", "OFF")

try:
    import cv2
    import numpy
except ImportError:
    print("Robo-Sim's Python needs OpenCV for this: install opencv-python.", file=sys.stderr)
    sys.exit(3)

# How many camera numbers are tried when listing.
MOST_CAMERAS = 6
# The fastest and the slowest pictures a second that are sent.
FASTEST = 15.0
SLOWEST = 1.0
# JPEG quality, out of 100.
QUALITY = 80

out = sys.stdout.buffer
stopped = threading.Event()


def send(head, data=b""):
    """Sends a head, and the bytes after it."""
    if data:
        head = dict(head, len=len(data))
    out.write(json.dumps(head).encode("utf-8") + b"\n")
    if data:
        out.write(data)
    out.flush()


def problem(text):
    print(text, file=sys.stderr, flush=True)


def listen():
    """Stops when Robo-Sim says so, or when it goes away."""
    for line in sys.stdin:
        try:
            if json.loads(line).get("stop"):
                break
        except (ValueError, AttributeError):
            continue
    stopped.set()


def open_camera(source):
    """A camera by its number, or by an address."""
    if source.isdigit():
        number = int(source)
        if sys.platform == "win32":
            # Much quicker to open than the default on Windows.
            return cv2.VideoCapture(number, cv2.CAP_DSHOW)
        return cv2.VideoCapture(number)
    return cv2.VideoCapture(source)


def list_cameras():
    found = []
    for number in range(MOST_CAMERAS):
        camera = open_camera(str(number))
        try:
            if camera.isOpened():
                ok, frame = camera.read()
                if ok and frame is not None:
                    height, width = frame.shape[:2]
                    found.append(
                        {
                            "index": number,
                            "name": f"Camera {number}",
                            "width": width,
                            "height": height,
                        }
                    )
        finally:
            camera.release()
    send({"kind": "cameras", "list": found})


def fit(frame, width, height):
    """Cuts the middle of the picture to the wanted shape, then scales it."""
    have_h, have_w = frame.shape[:2]
    if have_w * height > width * have_h:
        cut = max(1, have_h * width // height)
        left = (have_w - cut) // 2
        frame = frame[:, left:left + cut]
    else:
        cut = max(1, have_w * height // width)
        top = (have_h - cut) // 2
        frame = frame[top:top + cut, :]
    if frame.shape[1] != width or frame.shape[0] != height:
        frame = cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)
    return frame


def is_snapshot(source):
    """An address that gives one picture each time, such as IP Webcam's /shot.jpg."""
    path = source.lower().split("?")[0]
    return path.endswith((".jpg", ".jpeg", ".png"))


def snapshot(source):
    with urllib.request.urlopen(source, timeout=5) as answer:
        data = answer.read()
    return cv2.imdecode(numpy.frombuffer(data, dtype=numpy.uint8), cv2.IMREAD_COLOR)


def shown(source):
    """The address without a user name and password, to show."""
    if source.isdigit():
        return f"camera {source}"
    try:
        parts = urllib.parse.urlsplit(source)
    except ValueError:
        return "the camera"
    if parts.username is None and parts.password is None:
        return source
    host = parts.hostname or ""
    if parts.port:
        host = f"{host}:{parts.port}"
    return urllib.parse.urlunsplit(parts._replace(netloc=host))


def capture(source, width, height, fps):
    width, height = max(1, width), max(1, height)
    every = 1.0 / min(FASTEST, max(SLOWEST, fps))
    snapshots = not source.isdigit() and is_snapshot(source)
    camera = None
    if not snapshots:
        camera = open_camera(source)
        if not camera.isOpened():
            what = shown(source)
            problem(f"Could not open {what}. Is it there, and not used by another program?")
            sys.exit(1)
        if source.isdigit():
            camera.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            camera.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    send({"kind": "open", "source": source, "width": width, "height": height})
    last = 0.0
    failures = 0
    try:
        while not stopped.is_set():
            now = time.monotonic()
            if camera is not None and now - last < every:
                # Keeps the camera's newest picture without unpacking it.
                if not camera.grab():
                    time.sleep(0.01)
                continue
            wait = every - (now - last)
            if wait > 0:
                time.sleep(wait)
            last = time.monotonic()
            try:
                if camera is not None:
                    ok, frame = camera.retrieve()
                    if not ok:
                        ok, frame = camera.read()
                else:
                    frame = snapshot(source)
                    ok = frame is not None
            except Exception as e:  # noqa: BLE001 - a network camera can fail in many ways
                ok, frame = False, None
                problem(f"No picture from {shown(source)}: {e}")
            if not ok or frame is None:
                failures += 1
                if failures == 20:
                    problem(f"No pictures come from {shown(source)}.")
                time.sleep(0.1)
                continue
            failures = 0
            frame = fit(frame, width, height)
            ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, QUALITY])
            if ok:
                send({"kind": "frame", "width": width, "height": height}, jpeg.tobytes())
    except (BrokenPipeError, OSError):
        pass
    finally:
        if camera is not None:
            camera.release()


def main(args):
    if args[:1] == ["list"]:
        list_cameras()
        return 0
    if len(args) == 5 and args[0] == "capture":
        threading.Thread(target=listen, daemon=True).start()
        capture(args[1], int(args[2]), int(args[3]), float(args[4]))
        return 0
    problem("Use: webcam.py list, or webcam.py capture SOURCE WIDTH HEIGHT FPS")
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
