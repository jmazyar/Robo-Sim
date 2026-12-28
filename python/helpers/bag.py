"""Plays a ROS 2 recording, a bag, to Robo-Sim as if its robot were
connected now: its laser scans, odometry, tf, camera pictures and IMU, at
the speed they were recorded.

    python bag.py PATH [--from SECONDS] [--speed 1] [--loop]

PATH is the bag's folder, with metadata.yaml and .mcap or .db3 files, or
one such file. It needs the pure-Python package rosbags (pip install
rosbags), which reads both, without ROS.

On its output, each message is one line of JSON with a "kind", and with
"t", its time in seconds from the start of the recording:
    info      which topics it plays, in plain words
    scan      angle_min, angle_increment, range_min, range_max, ranges;
              null was not measured, -1 hit nothing
    odom      position, orientation (x, y, z, w), linear, angular, child
    tf        transforms: parent, child, translation, rotation
    imu       orientation, turn, accel
    image     topic, width, height, encoding, step, bigendian, and "len"
              bytes of pixels after the line
    compressed  topic, format, and "len" bytes of the picture
    progress  at, length, paused, speed
    ended     it came to the end, and waits
On its input, lines of JSON: {"pause": true}, {"speed": 2}, {"loop": true},
{"seek": 0}, {"stop": true}.
"""

import argparse
import json
import math
import sys
import threading
import time
import warnings
from pathlib import Path

warnings.filterwarnings("ignore")

SCAN = "sensor_msgs/msg/LaserScan"
ODOM = "nav_msgs/msg/Odometry"
TF = "tf2_msgs/msg/TFMessage"
IMAGE = "sensor_msgs/msg/Image"
COMPRESSED = "sensor_msgs/msg/CompressedImage"
IMU = "sensor_msgs/msg/Imu"
# Pictures of each camera per second, at most: more only fill the pipe.
PICTURES = 10.0
CAMERAS = 4
# Seconds between progress messages.
PROGRESS = 0.25

lock = threading.Lock()


class State:
    """What the app asked for. Written by the input's thread."""

    def __init__(self, speed, loop):
        self.paused = False
        self.speed = speed
        self.loop = loop
        self.seek = None
        self.stop = False
        self.changed = threading.Event()


def send(head, data=b""):
    if data:
        head["len"] = len(data)
    line = (json.dumps(head) + "\n").encode("utf-8")
    with lock:
        sys.stdout.buffer.write(line)
        if data:
            sys.stdout.buffer.write(data)
        sys.stdout.buffer.flush()


def fail(text):
    print(text, file=sys.stderr, flush=True)
    sys.exit(1)


def listen(state):
    for line in sys.stdin:
        try:
            order = json.loads(line)
        except ValueError:
            continue
        if not isinstance(order, dict):
            continue
        if order.get("stop"):
            break
        if "pause" in order:
            state.paused = bool(order["pause"])
        if "speed" in order:
            try:
                state.speed = min(max(float(order["speed"]), 0.1), 10.0)
            except (TypeError, ValueError):
                pass
        if "loop" in order:
            state.loop = bool(order["loop"])
        if "seek" in order:
            try:
                state.seek = max(float(order["seek"]), 0.0)
            except (TypeError, ValueError):
                pass
        state.changed.set()
    state.stop = True
    state.changed.set()


def open_bag(path):
    from rosbags.highlevel import AnyReader

    path = Path(path)
    if path.is_file() and (path.parent / "metadata.yaml").is_file():
        path = path.parent
    elif path.name == "metadata.yaml":
        path = path.parent
    try:
        from rosbags.typesys import Stores, get_typestore

        store = get_typestore(Stores.ROS2_HUMBLE)
        return AnyReader([path], default_typestore=store)
    except (ImportError, TypeError):
        return AnyReader([path])


def preferred(connections, kind, names):
    """The first topic of this kind, among `names` first."""
    found = [c for c in connections if c.msgtype == kind]
    for name in names:
        for c in found:
            if c.topic == name:
                return c
    return found[0] if found else None


def choose(reader):
    """The topics to play: a laser, odometry, tf, an IMU and cameras."""
    connections = list(reader.connections)
    chosen = {}
    scan = preferred(connections, SCAN, ["/scan", "scan"])
    odom = preferred(connections, ODOM, ["/odom", "odom", "/odometry/filtered"])
    imu = preferred(connections, IMU, ["/imu", "/imu/data", "imu"])
    for c, kind in ((scan, "scan"), (odom, "odom"), (imu, "imu")):
        if c is not None:
            chosen[c.topic] = kind
    for c in connections:
        if c.msgtype == TF and c.topic.rstrip("/").endswith(("tf", "tf_static")):
            chosen[c.topic] = "tf"
    cameras = 0
    for c in connections:
        if c.msgtype not in (IMAGE, COMPRESSED) or cameras >= CAMERAS:
            continue
        # Depth pictures compressed as PNG cannot be shown.
        if "compressedDepth" in c.topic:
            continue
        chosen[c.topic] = "image" if c.msgtype == IMAGE else "compressed"
        cameras += 1
    picked = [c for c in connections if c.topic in chosen]
    return picked, chosen


def number(v):
    v = float(v)
    if math.isnan(v):
        return None
    if math.isinf(v):
        return -1
    return round(v, 4)


def xyz(v):
    return [float(v.x), float(v.y), float(v.z)]


def xyzw(q):
    return [float(q.x), float(q.y), float(q.z), float(q.w)]


def as_bytes(data):
    if hasattr(data, "tobytes"):
        return data.tobytes()
    return bytes(data)


def head_of(kind, topic, msg, t):
    """The message to send, and its bytes, or None."""
    if kind == "scan":
        ranges = [number(r) for r in msg.ranges]
        return {
            "kind": "scan",
            "t": t,
            "angle_min": float(msg.angle_min),
            "angle_increment": float(msg.angle_increment),
            "time_increment": float(msg.time_increment),
            "scan_time": float(msg.scan_time),
            "range_min": float(msg.range_min),
            "range_max": float(msg.range_max),
            "ranges": ranges,
        }, b""
    if kind == "odom":
        return {
            "kind": "odom",
            "t": t,
            "position": xyz(msg.pose.pose.position),
            "orientation": xyzw(msg.pose.pose.orientation),
            "linear": xyz(msg.twist.twist.linear),
            "angular": xyz(msg.twist.twist.angular),
            "child": msg.child_frame_id,
        }, b""
    if kind == "imu":
        head = {
            "kind": "imu",
            "t": t,
            "turn": xyz(msg.angular_velocity),
            "accel": xyz(msg.linear_acceleration),
        }
        if msg.orientation_covariance[0] != -1:
            head["orientation"] = xyzw(msg.orientation)
        return head, b""
    if kind == "tf":
        transforms = [
            {
                "parent": tr.header.frame_id,
                "child": tr.child_frame_id,
                "translation": xyz(tr.transform.translation),
                "rotation": xyzw(tr.transform.rotation),
            }
            for tr in msg.transforms
        ]
        return {"kind": "tf", "t": t, "transforms": transforms}, b""
    if kind == "image":
        return {
            "kind": "image",
            "t": t,
            "topic": topic,
            "width": int(msg.width),
            "height": int(msg.height),
            "encoding": msg.encoding,
            "step": int(msg.step),
            "bigendian": bool(msg.is_bigendian),
        }, as_bytes(msg.data)
    if kind == "compressed":
        return {
            "kind": "compressed",
            "t": t,
            "topic": topic,
            "format": msg.format,
        }, as_bytes(msg.data)
    return None


class Player:
    def __init__(self, reader, state):
        self.reader = reader
        self.state = state
        self.connections, self.kinds = choose(reader)
        self.begin = reader.start_time
        self.length = max(reader.duration / 1e9, 0.0)
        # Times sent never go back, even when it plays again from the start.
        self.offset = 0.0
        self.last_t = -1.0
        self.at = 0.0
        self.told = 0.0
        self.shown = {}

    def describe(self):
        if not self.connections:
            fail("This recording has no laser scans, odometry, tf, IMU or camera pictures.")
        by_kind = {}
        for topic, kind in sorted(self.kinds.items()):
            by_kind.setdefault(kind, []).append(topic)
        names = {
            "scan": "laser",
            "odom": "odometry",
            "tf": "tf",
            "imu": "IMU",
            "image": "camera",
            "compressed": "camera",
        }
        parts = ["%s %s" % (names[k], ", ".join(v)) for k, v in by_kind.items()]
        missing = [n for k, n in (("scan", "a laser"), ("odom", "odometry")) if k not in by_kind]
        text = "Plays %.0f s: %s." % (self.length, "; ".join(parts))
        if missing and not ("odom" in missing and "tf" in by_kind):
            text += " It has no %s, so the map cannot be drawn." % " or ".join(missing)
        send({"kind": "info", "text": text})

    def progress(self, force=False):
        now = time.monotonic()
        if force or now - self.told >= PROGRESS:
            self.told = now
            send({
                "kind": "progress",
                "at": round(self.at, 2),
                "length": round(self.length, 2),
                "paused": self.state.paused,
                "speed": self.state.speed,
            })

    def statics(self):
        """tf_static, which is recorded once at the start, for every start."""
        static = [c for c in self.connections if c.topic.rstrip("/").endswith("tf_static")]
        if not static:
            return
        for c, stamp, raw in self.reader.messages(connections=static):
            msg = self.reader.deserialize(raw, c.msgtype)
            t = self.offset + (stamp - self.begin) / 1e9
            made = head_of("tf", c.topic, msg, max(t, self.last_t))
            if made:
                send(made[0])

    def wait_until(self, bt):
        """Waits until `bt`, the time in the recording, is due. False if it
        should not be sent: the app asked for something else meanwhile."""
        state = self.state
        while True:
            if state.stop or state.seek is not None:
                return False
            if state.paused:
                self.progress()
                state.changed.wait(PROGRESS)
                state.changed.clear()
                self.anchor = (time.monotonic(), self.at)
                continue
            if state.speed != self.speed:
                self.speed = state.speed
                self.anchor = (time.monotonic(), self.at)
            wall, at = self.anchor
            due = wall + (bt - at) / self.speed
            wait = due - time.monotonic()
            if wait < -0.5:
                # Behind, such as after a large picture: catch up.
                self.anchor = (time.monotonic(), bt)
                return True
            if wait <= 0:
                return True
            self.progress()
            state.changed.wait(min(wait, PROGRESS))
            state.changed.clear()

    def play_from(self, start):
        """Plays from `start` seconds to the end. False if it was stopped or
        sent elsewhere first."""
        if self.offset + start <= self.last_t:
            self.offset = self.last_t + 0.5 - start
        self.at = start
        self.speed = self.state.speed
        self.anchor = (time.monotonic(), start)
        self.shown = {}
        self.statics()
        playing = [c for c in self.connections if not c.topic.endswith("tf_static")]
        begin = self.begin + int(start * 1e9)
        for c, stamp, raw in self.reader.messages(connections=playing, start=begin):
            bt = (stamp - self.begin) / 1e9
            kind = self.kinds[c.topic]
            if kind in ("image", "compressed"):
                if bt - self.shown.get(c.topic, -1e9) < 1.0 / PICTURES:
                    continue
            if not self.wait_until(bt):
                return False
            self.at = bt
            if kind in ("image", "compressed"):
                self.shown[c.topic] = bt
            msg = self.reader.deserialize(raw, c.msgtype)
            t = self.offset + bt
            made = head_of(kind, c.topic, msg, t)
            if made:
                send(*made)
                self.last_t = max(self.last_t, t)
            self.progress()
        self.at = self.length
        return True

    def run(self, start):
        state = self.state
        while not state.stop:
            done = self.play_from(start)
            if state.stop:
                return
            if state.seek is not None:
                start, state.seek = state.seek, None
                continue
            if done and state.loop:
                start = 0.0
                continue
            self.progress(True)
            send({"kind": "ended"})
            # Waits to be told to play again, or to stop.
            while not state.stop and state.seek is None and not state.loop:
                state.changed.wait(1.0)
                state.changed.clear()
            start, state.seek = (state.seek or 0.0), None


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("path", help="the bag's folder, or a .mcap or .db3 file")
    parser.add_argument("--from", dest="start", type=float, default=0.0)
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--loop", action="store_true")
    args = parser.parse_args()
    try:
        import rosbags  # noqa: F401
    except ImportError:
        fail("rosbags is missing: install it with: pip install rosbags")
    if not Path(args.path).exists():
        fail("There is no recording at %s." % args.path)
    state = State(min(max(args.speed, 0.1), 10.0), args.loop)
    threading.Thread(target=listen, args=(state,), daemon=True).start()
    try:
        with open_bag(args.path) as reader:
            player = Player(reader, state)
            player.describe()
            player.run(max(args.start, 0.0))
    except Exception as e:
        if state.stop:
            return
        fail("The recording cannot be played: %s" % e)


if __name__ == "__main__":
    main()
