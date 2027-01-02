"""Run robots in Robo-Sim from Python, and the same script on the real robot.

    import robosim

    with robosim.Simulation("turtlebot3_burger", "warehouse") as sim:
        sim.robot.navigate_to(-6, -6)
        while sim.step() and not sim.robot.reached:
            print(sim.robot.position, min(sim.robot.lidar().ranges))

For the real robot, only the first line changes:

    with robosim.Connection("turtlebot3_burger", "tcp/192.168.1.20:7447") as sim:

The connection is the same as in the app, so it works with every robot that
the app can drive: ROS 2, Unitree, Universal Robots, PX4, and the rest.

`robot.see()` finds things in the camera's picture, and `robot.go_to(thing)`
goes there. `robosim.find(sim, "crate")` looks for a thing and goes to it.
`robot.say(text)` speaks, and `robot.listen()` hears what is said.
`robot.plot("speed", value)` draws a number in the app's Graphs window.
`robot.sit()` and `robot.stand()` let a walking robot sit down and stand up,
`robot.arm.pose("up")` moves an arm to a pose saved in its robot file,
`robot.approach("printer")` goes in front of a thing that the camera sees,
`robot.body_pose("wave")` turns the robot's 3D model to a saved body pose,
and `robot.photo("front")` saves a picture of a camera as a PNG file.

`robot.arm` moves an arm: an arm robot's, or the arm that a wheeled or
legged robot carries, such as a robot dog with an arm on its back. The robot
still drives with `robot.navigate_to` and `robot.drive`.

    sim.robot.arm.move_tool(0.6, 0.0, 0.4)
    sim.robot.arm.grip()

`robot.on(event, handler)` calls a function of yours when something
happens, checked after every step: "bumped", "obstacle", "reached",
"blocked", or "every" so many seconds.

    def back_off(robot):
        robot.drive(forward=-0.2)

    sim.robot.on("bumped", back_off)
    sim.robot.on("obstacle", lambda robot: robot.stop(), distance=0.4)
    sim.robot.on("every", lambda robot: robot.plot("x", robot.position[0]), seconds=1)
`robosim.main(task)` runs a program in a simulation, or with --real on the
real robot.

Needs only the standard library, and the Robo-Sim app or `robo-serve`.
Distances are in metres, angles in radians, times in seconds. x points
forward, y to the left, and z up.
"""

import argparse
import base64
import colorsys
import inspect
import io
import json
import math
import os
import queue
import random
import shutil
import socket
import struct
import subprocess
import sys
import threading
import zlib
from datetime import datetime
from pathlib import Path

__all__ = [
    "Simulation",
    "Connection",
    "Robot",
    "Arm",
    "Light",
    "Head",
    "SceneThing",
    "Scan",
    "Picture",
    "Heat",
    "Thing",
    "Sensor",
    "Names",
    "Colors",
    "Yolo",
    "HuggingFace",
    "main",
    "find",
    "RoboSimError",
]


class RoboSimError(Exception):
    """The simulator could not do what was asked."""


#: The requests that give a real robot something to do: move it, its arms,
#: its head or its tool, or switch its lights. The same as robo-serve's
#: `gives_work`, with `joints`, which a real robot refuses anyway.
_MOVING = frozenset(
    "go drive joints grip tool_on tool_off use_tool sit stand pose other_arm body light "
    "pan_tilt look_at".split()
)
_NOT_CONFIRMED = (
    "this real robot was found by looking on the local network, so it may not be the one "
    "you mean, and it does not move: give its address, or let it move with "
    "Connection(..., confirm=True), or --confirm on the command line"
)


class Scan:
    """One turn of the laser scanner."""

    def __init__(self, data):
        self.time = data["time"]
        #: Distances. inf: nothing in range. nan: the measurement got lost.
        self.ranges = [
            math.nan if r is None else math.inf if r < 0 else r for r in data["ranges"]
        ]
        #: The direction of every ray. 0 is straight ahead, positive is left.
        self.angles = [data["start"] + i * data["step"] for i in range(len(self.ranges))]

    def nearest(self, direction=0.0, width=2 * math.pi):
        """The shortest distance within `width` around `direction`."""
        hits = [
            r
            for a, r in zip(self.angles, self.ranges)
            if not math.isnan(r)
            and abs(math.remainder(a - direction, 2 * math.pi)) <= width / 2
        ]
        return min(hits, default=math.inf)


class Picture:
    """What the camera saw. Pixels count from the top left: u to the right,
    v down."""

    def __init__(self, data, pose, real):
        self.width = data["width"]
        self.height = data["height"]
        #: Red, green and blue of every pixel, row by row: 3 bytes each.
        self.rgb = base64.b64decode(data["rgb"])
        #: How far each pixel is ahead of the camera, in metres, row by row:
        #: 0 where nothing was measured. None without a depth camera, as from
        #: a colour camera such as a webcam (depth = false in the robot file).
        #: A fisheye camera measures how far each pixel is, not how far ahead.
        self.depth = None
        if data.get("depth"):
            raw = base64.b64decode(data["depth"])
            millimetres = struct.unpack(f"<{len(raw) // 2}H", raw)
            self.depth = [m / 1000.0 for m in millimetres]
        #: How wide the camera sees, in degrees, as the robot file says.
        self.fov = data["fov"]
        #: The camera's name, which tells several apart.
        self.name = data.get("name")
        #: Whether it comes from a real camera.
        self.real = real
        #: Whether it sees through a fisheye lens (fisheye = true in the robot
        #: file): equidistant, a pixel's distance from the middle grows as
        #: the angle from straight ahead.
        self.fisheye = bool(data.get("fisheye"))
        tilt, yaw = math.radians(data["tilt"]), math.radians(data.get("yaw", 0.0))
        self._mount = (tuple(data["position"]), tilt, yaw)
        # Where the robot thought it was when it looked.
        self._pose = pose
        half = math.radians(self.fov) / 2
        # Pixels per tangent of the angle, or for a fisheye per radian.
        self._focal = self.width / 2 / (half if self.fisheye else math.tan(half))
        self._named = [(t["name"], t["area"], t["pixels"]) for t in data["things"]]

    def pixel(self, u, v):
        """The red, green and blue of a pixel, each from 0 to 255."""
        i = 3 * (v * self.width + u)
        return tuple(self.rgb[i : i + 3])

    def distance(self, u, v):
        """How far a pixel is ahead of the camera, or None if not measured.
        For a fisheye camera: how far it is."""
        if self.depth is None:
            return None
        return self.depth[v * self.width + u] or None

    def direction(self, u):
        """The direction of a column of pixels from the robot's straight
        ahead, in radians: left is positive. A camera that looks back sees
        around pi."""
        left = self.width / 2 - u - 0.5
        if self.fisheye:
            return left / self._focal + self._mount[2]
        return math.atan2(left, self._focal) + self._mount[2]

    def place(self, u, v, distance=None):
        """Where the spot that a pixel shows is: x, y, z where the robot
        thinks it is, the same as for `navigate_to`. None if how far it is
        was not measured."""
        distance = distance or self.distance(u, v)
        if not distance:
            return None
        ahead, left, up = self._seen(u, v, distance)
        (cx, cy, cz), tilt, yaw = self._mount
        # In the camera's own direction, then turned the way it looks.
        out = ahead * math.cos(tilt) + up * math.sin(tilt)
        rise = cz - ahead * math.sin(tilt) + up * math.cos(tilt)
        ahead = cx + math.cos(yaw) * out - math.sin(yaw) * left
        side = cy + math.sin(yaw) * out + math.cos(yaw) * left
        (x, y, z), heading = self._pose
        c, s = math.cos(heading), math.sin(heading)
        return (x + c * ahead - s * side, y + s * ahead + c * side, z + rise)

    def _seen(self, u, v, distance):
        """Where the spot of a pixel that measured `distance` is from the
        camera: ahead, left and up, in metres, as its lens bends the light."""
        left = self.width / 2 - u - 0.5
        up = self.height / 2 - v - 0.5
        if not self.fisheye:
            return distance, left * distance / self._focal, up * distance / self._focal
        out = math.hypot(left, up)
        angle = out / self._focal
        k = math.sin(angle) / out if out > 0 else 0.0
        return distance * math.cos(angle), left * k * distance, up * k * distance

    def png(self):
        """The picture as a PNG file's bytes."""
        line = 3 * self.width
        rows = b"".join(
            b"\x00" + self.rgb[r * line : (r + 1) * line] for r in range(self.height)
        )

        def chunk(kind, data):
            crc = zlib.crc32(kind + data) & 0xFFFFFFFF
            return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", crc)

        header = struct.pack(">IIBBBBB", self.width, self.height, 8, 2, 0, 0, 0)
        return (
            b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", header)
            + chunk(b"IDAT", zlib.compress(rows))
            + chunk(b"IEND", b"")
        )

    def save(self, path):
        """Saves the picture as a PNG file."""
        Path(path).write_bytes(self.png())

    def to_numpy(self):
        """The picture as a NumPy array of height x width x 3 bytes, RGB, as
        most AI libraries take it. Needs NumPy."""
        import numpy

        return numpy.frombuffer(self.rgb, numpy.uint8).reshape(self.height, self.width, 3)


class Heat(Picture):
    """What the thermal camera felt. In a simulation, people are warm and
    everything else is as warm as the room; the picture is white where it is
    warm."""

    def __init__(self, data, pose, real):
        super().__init__(data, pose, real)
        #: How warm every pixel is, in °C, row by row. None for real thermal
        #: cameras, whose pictures do not say.
        self.celsius = data.get("celsius")

    def warmth(self, u, v):
        """How warm a pixel is, in °C, or None if that is not known."""
        if self.celsius is None:
            return None
        return self.celsius[v * self.width + u]

    def warmest(self):
        """The warmest pixel: u, v, and °C. None if that is not known."""
        if not self.celsius:
            return None
        i = max(range(len(self.celsius)), key=self.celsius.__getitem__)
        return i % self.width, i // self.width, self.celsius[i]


class Labels:
    """A camera's labelled picture, as segmentation cameras give it: which
    thing each pixel shows, by a number of its own. Only in a simulation.
    Pixels count from the top left: u to the right, v down."""

    def __init__(self, data):
        self.width = data["width"]
        self.height = data["height"]
        raw = base64.b64decode(data["ids"])
        #: The number of the thing that each pixel shows, row by row: 0 where
        #: it shows nothing. A thing keeps its number in every picture.
        self.ids = list(struct.unpack(f"<{len(raw) // 4}I", raw))
        things = data.get("things") or []
        #: The name of each number in the picture, such as "crate", or its
        #: kind and number, such as "box 27".
        self.names = {t["id"]: t["name"] for t in things}
        #: The kind of each number: "floor", "box", "cylinder", "person",
        #: "model", "robot", or a thing's kind, such as "door".
        self.kinds = {t["id"]: t["kind"] for t in things}
        #: How many pixels show each number.
        self.pixels = {t["id"]: t["pixels"] for t in things}
        #: The picture in colour, each kind in its own colour: red, green and
        #: blue of every pixel, row by row.
        self.rgb = base64.b64decode(data["rgb"])

    def id(self, u, v):
        """The number of the thing that a pixel shows: 0 for nothing."""
        return self.ids[v * self.width + u]

    def name(self, u, v):
        """The name of the thing that a pixel shows, or None."""
        return self.names.get(self.id(u, v))

    def kind(self, u, v):
        """The kind of the thing that a pixel shows, such as "box", or None."""
        return self.kinds.get(self.id(u, v))

    def mask(self, id):
        """Which pixels show the thing numbered `id`: True or False for each,
        row by row."""
        return [i == id for i in self.ids]

    def png(self):
        """The picture in colour as a PNG file's bytes."""
        return Picture.png(self)

    def save(self, path):
        """Saves the picture in colour as a PNG file."""
        Path(path).write_bytes(self.png())

    def to_numpy(self):
        """The numbers as a NumPy array of height x width. Needs NumPy."""
        import numpy

        return numpy.array(self.ids, numpy.uint32).reshape(self.height, self.width)


class Echo:
    """One thing that a radar sees."""

    def __init__(self, data):
        #: How far it is, in metres.
        self.range = data["range"]
        #: Which way it is, in degrees from where the radar looks: + to the
        #: left.
        self.bearing = data["bearing"]
        #: How fast it comes nearer, in m/s: below 0 while it goes away.
        self.closing = data["closing"]

    def __repr__(self):
        return f"Echo({self.range} m at {self.bearing}°, closing {self.closing} m/s)"


class Sensor:
    """One of the robot's sensors, as `robot.sensors` lists them."""

    def __init__(self, kind, name, connected):
        #: camera, thermal, lidar, lidar_3d or range.
        self.kind = kind
        #: Tells several of a kind apart, such as "front" and "rear".
        self.name = name
        #: Whether it sends anything. Those that are not connected do not.
        self.connected = connected

    def __repr__(self):
        return f"Sensor({self.kind!r}, {self.name!r}, connected={self.connected})"


class Thing:
    """Something that a detector recognized in a picture."""

    def __init__(self, name, box, score=1.0):
        self.name = name
        #: The pixels around it: left, top, right and bottom.
        self.box = tuple(int(round(v)) for v in box)
        #: How sure the detector is, from 0 to 1.
        self.score = score
        #: How far it is from the camera, in metres. None if not measured.
        self.distance = None
        #: Where it is, as for `navigate_to`: x, y, z. None if not measured.
        self.position = None
        #: Its direction from straight ahead, in radians: left is positive.
        self.direction = None

    def __repr__(self):
        where = self.position and tuple(round(v, 2) for v in self.position)
        return f"Thing({self.name!r}, score={self.score:.2f}, at={where})"

    def _locate(self, picture):
        w, h = picture.width, picture.height
        left, top, right, bottom = self.box
        left, right = max(0, min(left, w - 1)), max(1, min(right, w))
        top, bottom = max(0, min(top, h - 1)), max(1, min(bottom, h))
        u, v = (left + right) // 2, (top + bottom) // 2
        self.direction = picture.direction(u)
        # A colour camera, such as a webcam, measures no depth.
        self._measured = picture.depth is not None
        if picture.depth is None:
            return
        # The middle of the box, where the thing itself most likely is.
        du, dv = (right - left) // 4, (bottom - top) // 4
        near = sorted(
            d
            for row in range(top + dv, max(bottom - dv, top + dv + 1))
            for d in picture.depth[row * w + left + du : row * w + max(right - du, left + du + 1)]
            if d > 0
        )
        if near:
            self.distance = near[len(near) // 2]
            self.position = picture.place(u, v, self.distance)


def _with_name(name):
    """What a request needs to name a sensor: nothing for the first one."""
    return {} if name is None else {"name": name}


def _position_of(thing):
    """Where a thing that `see` found is: x, y, z. Raises RoboSimError if
    that was not measured."""
    if thing.position is None:
        raise RoboSimError(
            f"where the {thing.name} is was not measured: the camera needs depth, "
            "and a colour camera such as a webcam has none"
        )
    return thing.position


def _distance(reading):
    """A range sensor's distance: inf for nothing within reach, nan if not
    measured."""
    r = reading["range"]
    return math.nan if r is None else math.inf if r < 0 else r


def _things_in(picture, detector, name=None):
    """What `detector` recognizes in `picture`, located, the nearest first;
    only things whose name contains `name`, if given."""
    found = []
    for thing in detector(picture):
        if not isinstance(thing, Thing):
            thing = Thing(*thing)
        if name is None or str(name).lower() in thing.name.lower():
            thing._locate(picture)
            found.append(thing)
    found.sort(key=lambda t: (t.distance is None, t.distance or 0.0))
    return found


class Names:
    """Recognizes the scene's things by their names, in a simulation: what
    a trained detector does on the real robot. Things smaller than `smallest`
    pixels are not recognized, and each one is missed with the chance `miss`,
    as real detectors miss things."""

    def __init__(self, miss=0.0, smallest=30, seed=1):
        self.miss = miss
        self.smallest = smallest
        self._random = random.Random(seed)

    def __call__(self, picture):
        if picture.real:
            raise RoboSimError(
                "Names only recognizes things in a simulation. On a real robot, give "
                "see() a detector, such as robosim.Yolo() or robosim.Colors(...)."
            )
        found = []
        for name, area, pixels in picture._named:
            if pixels >= self.smallest and self._random.random() >= self.miss:
                found.append(Thing(name, area, min(1.0, 0.5 + pixels / 2000)))
        return found


class Colors:
    """Finds patches of a colour: works the same in a simulation and on the
    real robot.

        robosim.Colors({"red cube": (220, 60, 50), "crate": (194, 148, 92)})

    hue       how far a pixel's hue may be from the colour's: 0 to 0.5
    smallest  smaller patches, in pixels, are left out
    """

    def __init__(self, colors, hue=0.04, smallest=30):
        self.hue = hue
        self.smallest = smallest
        self._wanted = []
        for name, rgb in colors.items():
            h, s, v = colorsys.rgb_to_hsv(*(c / 255 for c in rgb))
            self._wanted.append((name, h, s))

    def __call__(self, picture):
        # Every pixel of small pictures, and fewer of large ones.
        step = max(1, picture.width // 320)
        w, h = picture.width // step, picture.height // step
        hsv = []
        for v in range(h):
            for u in range(w):
                r, g, b = picture.pixel(u * step, v * step)
                hsv.append(colorsys.rgb_to_hsv(r / 255, g / 255, b / 255))
        found = []
        for name, hue, saturation in self._wanted:
            near = bytearray(
                abs((ph - hue + 0.5) % 1.0 - 0.5) <= self.hue
                and ps >= saturation / 2
                and pv >= 0.15
                for ph, ps, pv in hsv
            )
            for count, (left, top, right, bottom) in _patches(near, w, h):
                if count * step * step >= self.smallest:
                    box = (left * step, top * step, right * step, bottom * step)
                    found.append(Thing(name, box, min(1.0, count / (w * h) * 50)))
        return found


def _patches(mask, w, h):
    """The patches of neighbouring pixels set in `mask`: how many pixels, and
    the box around them."""
    seen = bytearray(len(mask))
    for start in range(len(mask)):
        if not mask[start] or seen[start]:
            continue
        seen[start] = 1
        todo, count = [start], 0
        left, top, right, bottom = w, h, 0, 0
        while todo:
            i = todo.pop()
            u, v = i % w, i // w
            count += 1
            left, top = min(left, u), min(top, v)
            right, bottom = max(right, u + 1), max(bottom, v + 1)
            sides = ((i - 1, u > 0), (i + 1, u < w - 1), (i - w, v > 0), (i + w, v < h - 1))
            for j, inside in sides:
                if inside and mask[j] and not seen[j]:
                    seen[j] = 1
                    todo.append(j)
        yield count, (left, top, right, bottom)


class Yolo:
    """Recognizes everyday things, such as people, chairs and bottles, with
    YOLO by Ultralytics: `pip install ultralytics`. Made for real cameras.
    Simulated pictures show plain shapes, which it does not recognize.

    model     a YOLO model file, downloaded the first time, or one of your own
    smallest_score  less sure detections are left out
    """

    def __init__(self, model="yolo11n.pt", smallest_score=0.4):
        try:
            from ultralytics import YOLO
        except ImportError as e:
            raise RoboSimError("Yolo needs Ultralytics: pip install ultralytics") from e
        self._model = YOLO(model)
        self.smallest_score = smallest_score

    def __call__(self, picture):
        # It takes NumPy pictures as OpenCV stores them: blue first.
        result = self._model(picture.to_numpy()[:, :, ::-1], verbose=False)[0]
        boxes = result.boxes
        found = []
        for box, kind, score in zip(boxes.xyxy.tolist(), boxes.cls.tolist(), boxes.conf.tolist()):
            if score >= self.smallest_score:
                found.append(Thing(result.names[int(kind)], box, score))
        return found


class HuggingFace:
    """Recognizes things with a model from the Hugging Face Hub, downloaded
    the first time and then run on this computer, without the internet:
    `pip install transformers torch pillow`. Made for real cameras.

    model     the model's name on the Hub. Two kinds work:
              - ones that know a fixed list of things, such as
                "facebook/detr-resnet-50" (80 everyday things)
              - ones that find what you name in words, such as
                "google/owlv2-base-patch16-ensemble" or
                "IDEA-Research/grounding-dino-tiny": give `things`
    things    for the second kind: what to look for, such as
              ["red crate", "pallet", "person"]
    smallest_score  less sure detections are left out
    """

    def __init__(self, model="facebook/detr-resnet-50", things=None, smallest_score=0.3):
        try:
            from transformers import pipeline
        except ImportError as e:
            raise RoboSimError(
                "HuggingFace needs transformers: pip install transformers torch pillow"
            ) from e
        self._pipe = pipeline(model=model)
        self._named = self._pipe.task == "zero-shot-object-detection"
        if self._pipe.task not in ("object-detection", "zero-shot-object-detection"):
            task = self._pipe.task
            raise RoboSimError(f"{model} does not find things in pictures: it is for {task}")
        self.things = list(things or [])
        if self._named and not self.things:
            raise RoboSimError(f"{model} finds what you name: give things=[...], such as ['crate']")
        self.smallest_score = smallest_score

    def __call__(self, picture):
        try:
            from PIL import Image
        except ImportError as e:
            raise RoboSimError("HuggingFace needs Pillow: pip install pillow") from e
        image = Image.open(io.BytesIO(picture.png())).convert("RGB")
        if self._named:
            answers = self._pipe(image, candidate_labels=self.things)
        else:
            answers = self._pipe(image)
        found = []
        for answer in answers:
            if answer["score"] >= self.smallest_score:
                b = answer["box"]
                box = (b["xmin"], b["ymin"], b["xmax"], b["ymax"])
                found.append(Thing(answer["label"], box, answer["score"]))
        return found


class Robot:
    """The robot of a simulation or a connection. Commands take effect with
    the next step. Its arm, if it has one, is `robot.arm`."""

    def __init__(self, sim, name=None):
        self._sim = sim
        # Its name in the scene; None for sim.robot: the robot chosen in the
        # app when the program started, or the first one outside the app.
        self._name = name

    def _ask(self, what, **values):
        if self._name is not None:
            values["robot"] = self._name
        return self._sim._ask(what, **values)

    @property
    def _state(self):
        """What the last answer for this robot said: asked for again when
        time passed since, as when another robot stepped."""
        sim = self._sim
        state = sim._state if self._name is None else sim._states.get(self._name)
        if state is None or state["time"] < sim._now:
            self._ask("state")
            state = sim._state if self._name is None else sim._states[self._name]
        return state

    @property
    def name(self):
        return self._state["robot"]

    @property
    def position(self):
        """Where it really is: x, y, z. For a real robot, where it believes it
        is, or None before it has said so."""
        p = self._state["position"]
        return p and tuple(p)

    @property
    def heading(self):
        return self._state["heading"]

    @property
    def real(self):
        """Whether this is a real robot."""
        return self._state["real"]

    @property
    def estimate(self):
        """Where its own program thinks it is: ((x, y, z), heading), or None."""
        e = self._state["estimate"]
        return e and (tuple(e["position"]), e["heading"])

    @property
    def odometry(self):
        """What its wheels or feet measured: ((x, y, z), heading), or None."""
        o = self._state["odom"]
        return o and (tuple(o["position"]), o["heading"])

    @property
    def speed(self):
        """Forward, left, up, and turning."""
        o = self._state["odom"]
        return (*o["linear"], o["turn"]) if o else (0.0, 0.0, 0.0, 0.0)

    @property
    def joints(self):
        """The angle of every joint of an arm, by name: also of the arm that a
        robot carries."""
        return dict(self._state["joints"] or {})

    @property
    def tool(self):
        """Where an arm robot's tool is, from the arm's base. None for other
        robots, also for one that carries an arm: its tool is `arm.tool`."""
        if self._carries_arm:
            return None
        t = self._state["tool"]
        return t and tuple(t)

    @property
    def arm(self):
        """Its arm, an Arm: an arm robot's own, or the arm that a wheeled or
        legged robot carries, such as a Unitree Go2 with a D1 arm. None for a
        robot without one. Programs move both the same way:

            robot.arm.move_tool(0.6, 0.0, 0.4)
            robot.arm.grip()
        """
        state = self._state
        kind = state.get("arm")
        # From an older Robo-Sim, which tells arms only by their tool.
        if "arm" not in state and state.get("tool") is not None:
            kind = "fixed"
        return Arm(self) if kind in ("fixed", "carried") else None

    @property
    def arms(self):
        """Every arm of the robot, by its name, as a dict of Arm: the first
        one, `robot.arm`, by its `name` in the robot file or as "arm", then
        the others that a wheeled or legged robot carries, such as a left and
        a right arm:

            robot.arms["left"].move_joints({"joint_1": 0.5})
            robot.arms["left"].home()

        The others have the same methods as `robot.arm`. On a real robot
        connected through ROS 2 or Unitree's connection, each moves on its own
        topics under its name, such as left/joint_trajectory, as the first
        arm does: to its poses and home, and its tool on or off; MoveIt moves
        only the first. Empty for a robot without an arm."""
        first = self.arm
        if first is None:
            return {}
        names = list(self._state.get("arm_names") or ["arm"])
        arms = {names[0]: first}
        for name in names[1:]:
            arms[name] = Arm(self, name)
        return arms

    @property
    def _carries_arm(self):
        """Whether it is a wheeled or legged robot that carries an arm."""
        return self._state.get("arm") == "carried"

    @property
    def tool_name(self):
        """The name of the tool on an arm, also on one that the robot
        carries, such as "gripper" or "suction". None without an arm."""
        return self._state.get("tool_name")

    @property
    def tool_is_on(self):
        """Whether an arm's tool is on: a gripper closed, a suction cup
        sucking, a pen drawing."""
        return bool(self._state.get("tool_on"))

    @property
    def tools(self):
        """The names of the tools that an arm can use, for `use_tool`."""
        return list(self._state.get("tools") or [])

    @property
    def imu(self):
        """What its IMU measured: turn rates (rad/s) and accelerations (m/s²,
        with gravity), each x, y, z in its own frame. None without an IMU."""
        i = self._state.get("imu")
        return i and (tuple(i["turn"]), tuple(i["accel"]))

    @property
    def status(self):
        """idle, moving, reached, blocked, driving, locating, or no sensors."""
        return self._state["status"]

    @property
    def reason(self):
        """Why it is blocked, if that is known."""
        return self._state["reason"]

    @property
    def reached(self):
        return self.status == "reached"

    @property
    def touching(self):
        """Whether it touched something during the last step, as True or
        False. Called with the name of one of its touch sensors, whether that
        one touches something now, the floor too:

            if robot.touching("front_left_foot"):
                ...
        """
        return _Touching(self._state)

    # Lights, pan-tilt heads, positioning, compass and barometer.

    @property
    def _devices(self):
        return self._state.get("devices") or {}

    @property
    def lights(self):
        """Its lights and LEDs, by name, each a Light:

            robot.lights["front"].on()
            robot.lights["status"].colour(0, 255, 0)

        A real robot's light is switched only when its table in the robot
        file has command = true, and only while the app lets it drive."""
        return {name: Light(self, name) for name in self._devices.get("lights") or {}}

    @property
    def heads(self):
        """Its pan-tilt heads, by name, each a Head."""
        return {name: Head(self, name) for name in self._devices.get("heads") or {}}

    @property
    def head(self):
        """Its first pan-tilt head, a Head, or None without one:

            robot.head.pan_tilt(45, 10)
            robot.head.look_at(2.0, 1.0, 0.5)

        A real robot's head turns only when its table in the robot file has
        command = true, only while the app lets it drive, and only with
        pan_tilt; STOP stops it."""
        return next(iter(self.heads.values()), None)

    def gps(self):
        """Where its satellite positioning puts it: (latitude, longitude,
        height above the sea), in degrees and metres, with its noise. The
        scene's [geo] says where on the Earth it is. A real robot's comes on
        its gps topic. None without one, or before a fix."""
        g = self._devices.get("gps")
        return g and tuple(g)

    def compass(self):
        """Which way it faces, as its compass tells it: degrees from north,
        clockwise. A real robot's comes on its compass topic. None without
        one, or before it said."""
        return self._devices.get("compass")

    def barometer(self):
        """How high it is above the sea, as its barometer tells it, in
        metres. A real robot's comes from the air's pressure on its barometer
        topic. None without one, or before it said."""
        return self._devices.get("barometer")

    # Labelled pictures, only in a simulation; radar, gas and sound.

    def labels(self, name=None):
        """The labelled picture of the camera called `name`, or of the first
        one: a Labels, which tells which thing each pixel shows. The camera
        needs labels = true in the robot file. Also robot.camera().labels().
        Only in a simulation."""
        answer = self._ask("labels", **_with_name(name))
        return Labels(_value(answer, "labels"))

    def radar(self, name=None):
        """What the radar called `name`, or the first one, sees now: a list
        of Echo, the nearest first, each with its range, bearing and closing
        speed. A robot without a radar in its file gets one to try out.
        A real robot's comes from its radar's point cloud, as it said last:
        its closing speed is None, as a point cloud tells no speed."""
        answer = self._ask("radar", **_with_name(name))
        return [Echo(e) for e in _value(answer, "radar")["echoes"]]

    def gas(self, kind="co2"):
        """How much of the gas `kind` its gas sensor smells now, in mg/m3
        above what the air has anyway: the scene's [[gas]] sources spread it,
        and the wind carries it. A real robot's is the number that its gas
        sensor of that kind said last, as its robot file turns it; None
        before it said."""
        answer = self._ask("gas", kind=str(kind))
        return _value(answer, "gas")["value"]

    def hear(self):
        """What its microphone hears of the scene's [[sound]] sources now:
        (loudness in decibels, bearing of the loudest sound in degrees from
        its front with + to the left, and what that sound is). The bearing
        and the kind are None when nothing is louder than the room. A real
        robot's first microphone tells only its loudness, when it sends it
        as a number: the bearing and the kind are None, and so is the
        loudness before it said."""
        sound = _value(self._ask("sound"), "sound")
        return sound["loudness"], sound["bearing"], sound["kind"]

    # Wheel encoders, battery and event cameras.

    def encoders(self):
        """What its wheel encoders count now, as a dict: "ticks", the ticks
        of the left and the right wheels since the start, + as they roll
        ahead; "speed", how fast each side rolls in m/s; and
        "ticks_per_rev". The robot file needs [type.mobile.encoders]. A
        real robot's come from its wheels' joint states: "speed" is None
        when it does not send how fast they turn, and "ticks" before it
        said anything."""
        return _value(self._ask("encoders"), "encoders")

    def battery(self):
        """How its battery is now, as a dict: "percent" full, "volts",
        "watts" that it draws (below 0 while it charges), whether it is
        "charging", the "dock" that it charges on, and whether it is
        "empty": then the robot stops until it charges. The robot file
        needs [type.mobile.battery] (or drone, legged); the scene's [[dock]]
        charge it. A real robot tells the percent, and the volts and
        charging when its battery state has them; the rest is None."""
        return _value(self._ask("battery"), "battery")

    def events(self, name=None):
        """What the event camera called `name`, or the first one, saw change
        since it was last asked, as a dict: "count" of the pixels that got
        brighter or darker, "brighter" and "darker" each, "width" and
        "height" of its picture, "seconds" since it last looked, and
        "events", the first 1000 as [x, y, 1] for brighter or [x, y, -1]
        for darker, from the top left. Still things show nothing; edges
        that move do. A robot without an event camera in its file gets one
        to try out. A real robot's tells only its "count", as it said last."""
        return _value(self._ask("events", **_with_name(name)), "events")

    @property
    def sensors(self):
        """Its cameras, thermal cameras, 2D and 3D lidars and range sensors:
        a Sensor each, with its kind, its name, and whether it is connected.
        A robot may have several of a kind; their names tell them apart."""
        listed = self._state.get("sensors") or []
        return [Sensor(s["kind"], s["name"], s["connected"]) for s in listed]

    def _sensor(self, kind, name):
        """Raises RoboSimError unless it has a connected `kind` called `name`."""
        found = [s for s in self.sensors if s.kind == kind]
        if not any(s.name == name for s in found):
            names = ", ".join(s.name for s in found) or "none"
            raise RoboSimError(f"the robot has no {kind} called {name!r}; its {kind}s: {names}")
        if not any(s.name == name and s.connected for s in found):
            raise RoboSimError(f"the {kind} {name!r} is not connected")

    def lidar(self, name=None):
        """The latest scan of the laser scanner called `name`, or of the
        first one without a name. None without a scanner, or before its
        first scan."""
        if name is None:
            s = self._state["scan"]
        else:
            self._sensor("lidar", name)
            s = (self._state.get("scans") or {}).get(name)
        return Scan(s) if s else None

    @property
    def ranges(self):
        """What its range sensors measure, in the order of its file's ranges,
        in metres. inf: nothing within reach. nan: not measured."""
        return [_distance(r) for r in self._state.get("ranges", [])]

    def range(self, name=None):
        """What the range sensor called `name` measures, or the first one
        without a name, in metres. inf: nothing within reach. nan: not
        measured. None without range sensors."""
        readings = self._state.get("ranges") or []
        if name is not None:
            self._sensor("range", name)
            readings = [r for r in readings if r.get("name") == name]
        return _distance(readings[0]) if readings else None

    def camera(self, name=None):
        """What the camera called `name` sees now, or the first one without a
        name. A simulated robot without a camera in its file gets one at its
        front. A real robot's pictures come from the topic `camera` in
        [topics] of its file, and how far each pixel is from `depth`."""
        self._ask("look", **_with_name(name))
        pose = self.estimate or ((0.0, 0.0, 0.0), 0.0)
        picture = Picture(self._state["picture"], pose, self.real)
        # Its labelled picture, asked for when wanted: picture.labels().
        picture.labels = lambda: self.labels(name)
        return picture

    def thermal(self, name=None):
        """What the thermal camera called `name` feels now, or the first one
        without a name. A simulated robot without one in its file gets one in
        the place of its camera. A real robot's pictures come from the topic
        `thermal` in [topics] of its file."""
        self._ask("feel", **_with_name(name))
        pose = self.estimate or ((0.0, 0.0, 0.0), 0.0)
        return Heat(self._state["thermal"], pose, self.real)

    def see(self, detector=None, name=None, camera=None):
        """The things that the camera sees now, the nearest first.

        detector  what recognizes things in a Picture: robosim.Names(),
                  robosim.Colors(...), robosim.Yolo(), robosim.HuggingFace(),
                  robosim_ai.Finder(...),
                  or a function of your own that returns Things, or tuples of
                  a name, a box and a score. In a simulation, Names() is used
                  when none is given. A real robot needs one.
        name      only things whose name contains this
        camera    the name of the camera to look with; the first without one
        """
        detector = detector or self._sim._names
        if detector is None:
            raise RoboSimError("a real robot's camera needs a detector, such as robosim.Yolo()")
        return _things_in(self.camera(camera), detector, name)

    def find(self, name, detector=None):
        """Turns on the spot, a little at a time, until the camera sees a
        thing whose name contains `name`, such as "crate". Returns it, the
        nearest if there are several, or None after a full turn. It stays
        where it is: `go_to` the thing next. An arm only looks once. To also
        look from the scene's places and go to the thing, use
        robosim.find(sim, name).

        detector  as for `see`. In a simulation, things are recognized by
                  their names when none is given. A real robot needs one.
        """
        return _look_around(self._sim, detector, _without_article(name), self)

    @property
    def places(self):
        """The scene's places by name: x, y, z, and the way to face there in
        degrees, or None for any."""
        places = self._state.get("places") or []
        return {p["name"]: (*p["at"], p.get("heading")) for p in places}

    def go_to(self, thing, stop=0.8, above=0.1):
        """Goes to a place of the scene, by its name, or to a thing that `see`
        found, and stops `stop` metres before it, facing it. An arm moves its
        tool to `above` metres over a thing. A robot that carries an arm goes
        there itself: `arm.go_to` moves the arm's tool. Wait until
        `reached`."""
        if isinstance(thing, str):
            self._go_to_place(thing)
            return
        x, y, z = _position_of(thing)
        if self.tool is not None:
            self.move_tool(x, y, z + above)
            return
        (rx, ry, _), _ = self.estimate or ((0.0, 0.0, 0.0), 0.0)
        far = math.hypot(x - rx, y - ry)
        heading = math.atan2(y - ry, x - rx)
        if far > stop:
            rx, ry = x - (x - rx) / far * stop, y - (y - ry) / far * stop
        self.navigate_to(rx, ry, heading=heading)

    def _place(self, name):
        """A place of the scene by its name: x, y, z, and the heading there in
        degrees or None."""
        places = self.places
        # Words that were heard come with a full stop, and often with "the".
        key = _without_article(str(name).strip(" .!?,")).lower()
        place = next((p for n, p in places.items() if n.strip().lower() == key), None)
        if place is None:
            known = ", ".join(places) or "none"
            raise RoboSimError(f"the scene has no place '{name}'. Its places: {known}")
        return place

    def _go_to_place(self, name):
        x, y, z, heading = self._place(name)
        if self.tool is not None:
            self.move_tool(x, y, z)
        else:
            heading = None if heading is None else math.radians(heading)
            self.navigate_to(x, y, z, heading=heading)

    def navigate_to(self, x, y, z=0.0, heading=None):
        """Plans a way there and drives, walks or flies it.

        For drones, z is the flight height. 0 means the usual one.
        """
        self._ask("go", to=[x, y, z], heading=heading)

    def move_tool(self, x, y, z, down=True, straight=False):
        """Moves an arm's tool there, around obstacles. `down`: pointing down.
        `straight`: along a straight line, like MoveL in ABB's RAPID. The arm
        that a robot carries always moves along a straight line, while the
        robot stands still; x, y, z are then where the robot thinks things
        are, as for `navigate_to`."""
        straight = straight or self._carries_arm
        self._ask("go", to=[x, y, z], down=down, straight=straight)

    def grip(self, close=True):
        """Closes an arm's gripper, or opens it with close=False, also of an
        arm that the robot carries. It takes what is at the tool point. Wait
        until `reached`."""
        self._ask("grip", close=close)

    def use_tool(self, name):
        """Fits an arm with another of its tools, such as "suction", "magnet"
        or "pen": see `tools`. Wait until `reached`. In a simulation it
        changes at once. A real arm changes only if its robot file has
        changer = "manual": then this asks you to change the tool by hand, and
        to press Enter once it is on."""
        values = {"name": name}
        if self.real and self._state.get("changer") == "manual":
            input(f"Fit the {name} on the arm by hand, then press Enter: ")
            values["fitted"] = True
        self._ask("use_tool", **values)

    def tool_on(self):
        """Turns an arm's tool on: a gripper closes, a suction cup sucks, a
        magnet holds, a pen or welding torch draws, a screwdriver turns. A
        tool that takes things takes what is at the tool point. Wait until
        `reached`."""
        self._ask("tool_on")

    def tool_off(self):
        """Turns an arm's tool off: it lets go of what it holds."""
        self._ask("tool_off")

    def move_joints(self, positions, seconds=2.0):
        """Moves joints to these angles, by name, also of an arm that the robot
        carries. Does not avoid obstacles, so only in a simulation: real arms
        move with `move_tool`."""
        self._ask("joints", positions=dict(positions), seconds=seconds)

    def sit(self, wait=True):
        """A walking robot, such as a robot dog, sits down. Other robots do
        nothing. It sits once what it was told before is done, and steps until
        it sits, unless wait=False. To drive again, it stands up first."""
        self._ask("sit")
        if wait:
            self._finish("sitting down")

    def stand(self, wait=True):
        """A walking robot that sits stands up again. Steps until it stands,
        unless wait=False."""
        self._ask("stand")
        if wait:
            self._finish("standing up")

    def pose(self, name, wait=True):
        """Moves the arm, also the arm that the robot carries, to a pose by
        its name: "home", or one of the arm's poses in the robot file, such as

            [type.arm.poses]
            up = [0, -1.2, 1.0, 0, 1.0, 0]   # an angle for each joint

        The app's arm window saves the arm's pose of the moment with "Save
        this pose…". Steps until the arm is there, unless wait=False."""
        self._ask("pose", name=str(name))
        if wait:
            self._finish(f"the pose {name!r}")

    def approach(self, thing, distance=1.0, detector=None, wait=True):
        """Goes to `distance` metres in front of the thing called `thing`
        that the camera sees, such as "printer", and faces it: often right
        after `find` found it.

            if robot.find("printer"):
                robot.approach("printer", distance=2.0)

        `distance` is from 0.1 to 20 metres. Steps until it is there, unless
        wait=False. A real robot needs a detector, as for `see`: it then
        finds the thing first, and goes there."""
        thing = _without_article(str(thing))
        if self.real:
            if detector is None:
                raise RoboSimError(
                    "a real robot needs a detector to go to a thing, such as "
                    f'robot.approach("{thing}", detector=robosim.Yolo())'
                )
            found = self.find(thing, detector)
            if found is None:
                raise RoboSimError(f"found no '{thing}'")
            self.go_to(found, stop=distance)
        else:
            self._ask("approach", thing=thing, distance=float(distance))
        if wait:
            self._finish(f"going to the {thing}")

    def follow(self, thing="person", distance=1.5, seconds=None, detector=None, lost=5.0):
        """Keeps about `distance` metres behind the nearest `thing` that the
        camera sees, such as a walking person, and goes where it goes:

            robot.follow("person", seconds=60)

        It looks twice a second and goes to `distance` metres in front of
        the thing, facing it. It ends after `seconds`, at the time limit, or
        once it has not seen the thing for `lost` seconds; then it stops.
        Returns whether it still saw the thing at the end. The app's Stop
        ends it at any time.

        detector  as for `see`. In a simulation, things are recognized by
                  their names when none is given, such as the people of the
                  scene called "person". A real robot needs one, such as
                  robosim.Yolo()."""
        thing = _without_article(str(thing))
        if self.real and detector is None:
            raise RoboSimError(
                "a real robot needs a detector to follow a thing, such as "
                f'robot.follow("{thing}", detector=robosim.Yolo())'
            )
        sim = self._sim
        end = None if seconds is None else sim.time + seconds
        seen_at = sim.time
        while end is None or sim.time < end:
            found = self.see(detector, name=thing)
            if found:
                seen_at = sim.time
                x, y, _ = _position_of(found[0])
                (rx, ry, _), _ = self.estimate or ((0.0, 0.0, 0.0), 0.0)
                far = math.hypot(x - rx, y - ry)
                heading = math.atan2(y - ry, x - rx)
                if far > distance + 0.3:
                    gx = x - (x - rx) / far * distance
                    gy = y - (y - ry) / far * distance
                    self.navigate_to(gx, gy, heading=heading)
                elif far < distance - 0.3:
                    # Too close: it waits for the thing to go on.
                    self.stop()
            elif sim.time - seen_at > lost:
                self.stop()
                return False
            if not sim.step(0.5):
                break
        self.stop()
        return True

    def body_pose(self, name, wait=True):
        """The robot's 3D model takes a body pose by its name, such as
        "wave": its joints, such as a humanoid's arms and legs, turn to the
        angles saved for it. The app saves them, or the robot file has
        them:

            [type.legged.skin.poses.wave]
            right_shoulder = -1.5   # an angle in radians for each joint

        When the arm, its own or one it carries, has a pose of the same name,
        the arm goes to it too, as with `pose`: one name moves both. A name
        that only the arm has just moves the arm.

        The 3D model moves only in the simulation: a real robot's body joints
        are not moved, but its arm goes to its pose of that name, as with
        `pose`. Steps until it is done, unless wait=False."""
        self._ask("body", name=str(name))
        if wait:
            self._finish(f"the body pose {name!r}")

    def _finish(self, what, timeout=60.0):
        """Steps until the robot has done the steps that it was given, such
        as sitting down. Raises RoboSimError if one failed, or if they took
        longer than `timeout` seconds. Stops at the time limit too."""
        end = self._sim.time + timeout
        while self._state.get("steps", 0) > 0:
            if self._sim.time >= end:
                raise RoboSimError(f"{what} took longer than {timeout:g} seconds")
            if not self._sim.step(0.1):
                return
        failed = self._state.get("failed")
        if failed:
            raise RoboSimError(failed)

    def photo(self, *cameras):
        """Takes a picture with each of these cameras, by name, now, and
        saves each as a PNG file in the captures folder of Robo-Sim's data
        folder, such as "Photo 2026-12-28 14-05-09 - front.png" (the time on
        this computer). Without names: with every connected camera. Returns
        the paths of the files.

            paths = sim.robot.photo("front", "hand")
            paths = sim.robot.photo()

        A real robot's pictures are the newest that its cameras sent."""
        names = [str(c) for c in cameras]
        self._ask("photo", **({"cameras": names} if names else {}))
        state = self._state
        # Programs that the app starts run in its data folder.
        folder = Path(state.get("captures") or Path.cwd() / "captures")
        folder.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y-%m-%d %H-%M-%S")
        pose = self.estimate or ((0.0, 0.0, 0.0), 0.0)
        paths = []
        for data in state.get("photos") or []:
            picture = Picture(data, pose, self.real)
            path = _free_file(folder, f"Photo {stamp} - {_file_name(picture.name)}")
            picture.save(path)
            paths.append(str(path))
        return paths

    def drive(self, forward=0.0, left=0.0, up=0.0, turn=0.0):
        """Keeps this speed until another command. Does not avoid obstacles.
        An arm that the robot carries holds its pose meanwhile."""
        self._ask("drive", linear=[forward, left, up], turn=turn)

    def stop(self):
        self._ask("stop")

    def plot(self, name=None, value=None, **values):
        """Draws numbers over time in the app's Graphs window, under "From the
        program", while the program runs:

            robot.plot("speed", robot.speed[0])
            robot.plot(speed=robot.speed[0], nearest=robot.lidar().nearest())

        True and False count as 1 and 0. inf and nan are left out. Up to 12
        names, of up to 40 letters. Without the app's window, such as in
        robo-serve or on the real robot, nothing is drawn and the program goes
        on, so it runs the same everywhere."""
        if name is not None:
            if value is None:
                raise ValueError(f"plot needs a value for {name!r}")
            values[str(name)] = value
        if not values:
            raise ValueError('plot needs a name and a value, such as plot("speed", 0.5)')
        numbers = {}
        for key, v in values.items():
            try:
                number = float(v)
            except (TypeError, ValueError):
                raise ValueError(f"{key} must be a number, not {v!r}") from None
            if math.isfinite(number):
                numbers[str(key)] = number
        if not numbers:
            return
        self._ask("plot", values=numbers)

    def on(self, event, handler=None, *, distance=0.5, seconds=1.0):
        """Calls `handler(robot)` when `event` happens. Events are checked
        after every step, also in `run_until_done`:

            bumped    it touched something (only in a simulation)
            obstacle  the nearest thing that its laser or range sensors
                      measure comes closer than `distance` metres
            reached   it reached the goal of navigate_to, go_to or move_tool
            blocked   it cannot get to its goal
            every     every `seconds` seconds

        Each calls once when it starts to happen, and again only after it
        stopped, except "every". The handler may command the robot, and even
        step: no event is checked meanwhile. A handler without parameters is
        called without the robot. One handler per event: a new one replaces
        the old. Also works as a decorator:

            @sim.robot.on("bumped")
            def back_off(robot):
                robot.drive(forward=-0.2)
        """
        if event not in _EVENTS:
            raise ValueError(f"there is no event {event!r}, only " + ", ".join(_EVENTS))
        if handler is None:

            def register(handler):
                self.on(event, handler, distance=distance, seconds=seconds)
                return handler

            return register
        if not callable(handler):
            raise TypeError("the handler must be a function")
        if event == "every" and not seconds > 0:
            raise ValueError("seconds must be more than 0")
        if event == "obstacle" and not distance > 0:
            raise ValueError("distance must be more than 0")
        self._sim._events[(self._name, event)] = _Event(self, event, handler, distance, seconds)
        return handler

    def off(self, event=None):
        """Stops calling the handler of `event`, or of every event."""
        events = self._sim._events
        for key in list(events):
            if key[0] == self._name and event in (None, key[1]):
                del events[key]

    def _nearest(self):
        """The shortest distance that its laser or range sensors measure, or
        inf."""
        scan = self.lidar()
        near = [scan.nearest()] if scan else []
        near += [r for r in self.ranges if not math.isnan(r)]
        return min(near, default=math.inf)

    def say(self, text):
        """Says `text` out loud: with the robot's own speaker if it has one,
        or else with the computer's voice. If neither can speak, the text is
        printed instead, so a program goes on all the same."""
        text = str(text)
        answer = self._ask("say", text=text)
        if _value(answer, "spoken"):
            return
        try:
            import robosim_voice

            robosim_voice.speak(text)
        except Exception:
            print("Robot says: " + text, flush=True)

    def listen(self, seconds=5.0):
        """Listens for `seconds` and returns the words it heard, or "" if
        none: with the robot's own microphone if it has one, or else with the
        computer's. Needs robosim_voice.py beside this file, and
        `pip install sounddevice faster-whisper`."""
        answer = self._ask("hear", seconds=float(seconds))
        audio, rate = _value(answer, "audio"), _value(answer, "rate")
        try:
            import robosim_voice
        except ImportError:
            raise RoboSimError(
                "listening needs robosim_voice.py beside robosim.py, and "
                "pip install sounddevice faster-whisper"
            ) from None
        if not audio:
            return robosim_voice.listen(seconds=seconds)
        import tempfile
        import wave

        handle, path = tempfile.mkstemp(suffix=".wav")
        os.close(handle)
        try:
            with wave.open(path, "wb") as w:
                w.setnchannels(1)
                w.setsampwidth(2)
                w.setframerate(int(rate or 16000))
                w.writeframes(base64.b64decode(audio))
            return robosim_voice.listen(file=path)
        finally:
            os.remove(path)


_EVENTS = ("bumped", "obstacle", "reached", "blocked", "every")


class _Touching:
    """What `robot.touching` gives: True or False as before, and called with
    a touch sensor's name, whether that one touches something now."""

    def __init__(self, state):
        self._bumped = bool(state["touching"])
        self._touches = (state.get("devices") or {}).get("touches") or {}

    def __bool__(self):
        return self._bumped

    def __eq__(self, other):
        return self._bumped == other

    def __hash__(self):
        return hash(self._bumped)

    def __repr__(self):
        return repr(self._bumped)

    def __call__(self, name):
        if name not in self._touches:
            names = ", ".join(self._touches) or "none"
            raise RoboSimError(f"it has no touch sensor called {name!r}; it has {names}")
        return bool(self._touches[name])


class Light:
    """A light or LED of the robot, which `robot.lights["front"]` gives.
    A real robot's is switched, coloured and dimmed only with command = true
    in its table in the robot file; whether it is on is not known then."""

    def __init__(self, robot, name):
        self._robot = robot
        self.name = name

    def __repr__(self):
        return f"Light({self.name!r}, on={self.is_on})"

    @property
    def is_on(self):
        lights = self._robot._devices.get("lights") or {}
        return bool((lights.get(self.name) or {}).get("on"))

    def on(self):
        """Switches it on."""
        self._robot._ask("light", name=self.name, on=True)

    def off(self):
        """Switches it off."""
        self._robot._ask("light", name=self.name, on=False)

    def colour(self, r, g, b):
        """Gives it this colour: red, green and blue, each 0 to 255."""
        rgb = [max(0, min(255, int(v))) for v in (r, g, b)]
        self._robot._ask("light", name=self.name, colour=rgb)

    color = colour

    def brightness(self, share):
        """Dims it: `share` from 0 to 1 of its full brightness."""
        self._robot._ask("light", name=self.name, brightness=float(share))


class Head:
    """A pan-tilt head of the robot, which `robot.head` gives: it turns what
    sits on it, such as a camera. A real robot's turns only with command =
    true in its table in the robot file, once the robot may drive; look_at
    then aims it from where the robot thinks it is, if it sits on the body."""

    def __init__(self, robot, name):
        self._robot = robot
        self.name = name

    def __repr__(self):
        return f"Head({self.name!r}, pan={self.pan}, tilt={self.tilt})"

    def _now(self):
        heads = self._robot._devices.get("heads") or {}
        return heads.get(self.name) or {}

    @property
    def pan(self):
        """How far it is turned to the left now, in degrees."""
        return self._now().get("pan")

    @property
    def tilt(self):
        """How far it is turned down now, in degrees."""
        return self._now().get("tilt")

    def pan_tilt(self, pan, tilt):
        """Turns it `pan` degrees to the left (- to the right) and `tilt`
        degrees down (- up), as far as it goes, at its own speed."""
        self._robot._ask("pan_tilt", name=self.name, pan=float(pan), tilt=float(tilt))

    def look_at(self, x, y, z, camera=None):
        """Turns it to look at x, y, z in the world; with `camera`, the name
        of a camera on it, so that that camera looks there."""
        at = [float(x), float(y), float(z)]
        self._robot._ask("look_at", name=camera or self.name, at=at)


class Arm:
    """The arm of a robot, which `robot.arm` gives: an arm robot's own, or
    the arm that a wheeled or legged robot carries, such as a Unitree Go2 with
    a D1 arm, or a mobile manipulator. Commands take effect with the next
    step; wait until `reached`.

    Goals are x, y, z where the robot thinks things are, as for
    `navigate_to` and the `position` of a Thing that `see` found. The arm
    that a robot carries moves its tool along a straight line while the
    robot stands still, and holds its pose while the robot drives. A camera
    on the arm (`on` in the robot file) moves with it, so `see` finds where
    things are from wherever it looks.

        arm = sim.robot.arm
        crate = sim.robot.see(name="crate")[0]
        arm.go_to(crate)
        sim.run_until_done(20)
        arm.grip()
    """

    def __init__(self, robot, name=None):
        self._robot = robot
        # None for the first arm; the name of one of the others.
        self._name = name

    def __repr__(self):
        kind = "carried" if self.carried else "arm robot"
        name = "" if self._name is None else f"{self._name!r}, "
        return f"Arm({name}{kind}, tool={self.tool_name!r})"

    def _other(self, **values):
        """Asks something of one of the arms beside the first."""
        return self._robot._ask("other_arm", arm=self._name, **values)

    @property
    def _more(self):
        """What the last answer said of this arm, one of those beside the
        first."""
        return (self._robot._state.get("more_arms") or {}).get(self._name) or {}

    @property
    def name(self):
        """What it is called: the key of `robot.arms`."""
        if self._name is not None:
            return self._name
        names = self._robot._state.get("arm_names") or ["arm"]
        return names[0]

    @property
    def carried(self):
        """Whether a wheeled or legged robot carries it. False for an arm
        robot."""
        return self._name is not None or self._robot._carries_arm

    @property
    def tool(self):
        """Where its tool is: x, y, z. For an arm robot from the arm's base,
        and for an arm that a robot carries where the robot thinks that it
        is. None before the arm has said where its joints are, and for the
        arms beside the first on a real robot."""
        if self._name is not None:
            t = self._more.get("tool")
            return t and tuple(t)
        t = self._robot._state["tool"]
        return t and tuple(t)

    @property
    def joints(self):
        """The angle of every joint of the arm, by name."""
        joints = self._robot.joints
        if self._name is None:
            if not self._robot._state.get("more_arms"):
                return joints
            # The other arms' joints are called "<arm>/<joint>".
            return {n: q for n, q in joints.items() if "/" not in n}
        mine = self._name + "/"
        return {n[len(mine):]: q for n, q in joints.items() if n.startswith(mine)}

    @property
    def tool_name(self):
        """The name of the tool on the arm, such as "gripper" or "suction"."""
        if self._name is not None:
            return self._more.get("tool_name")
        return self._robot.tool_name

    @property
    def tool_is_on(self):
        """Whether its tool is on: a gripper closed, a suction cup sucking, a
        pen drawing."""
        if self._name is not None:
            return bool(self._more.get("tool_on"))
        return self._robot.tool_is_on

    @property
    def tools(self):
        """The names of the tools that it can use, for `use_tool`."""
        if self._name is not None:
            return list(self._more.get("tools") or [])
        return self._robot.tools

    @property
    def status(self):
        """The robot's: idle, moving, reached, blocked, and so on."""
        return self._robot.status

    @property
    def reached(self):
        return self._robot.reached

    def move_tool(self, x, y, z, down=True, straight=False):
        """Moves its tool there. `down`: pointing down. `straight`: along a
        straight line, like MoveL in ABB's RAPID. An arm robot moves around
        obstacles otherwise; the arm that a robot carries always moves along
        a straight line. The arms beside the first do so in a simulation; on
        a real robot they move with move_joints or pose."""
        if self._name is not None:
            to = [float(x), float(y), float(z)]
            self._other(to=to, down=bool(down))
            return
        self._robot.move_tool(x, y, z, down=down, straight=straight)

    def go_to(self, thing, above=0.1):
        """Moves its tool to `above` metres over a thing that `see` found, or
        to a place of the scene, by its name."""
        if isinstance(thing, str):
            x, y, z, _ = self._robot._place(thing)
            self.move_tool(x, y, z)
            return
        x, y, z = _position_of(thing)
        self.move_tool(x, y, z + above)

    def grip(self, close=True):
        """Closes its gripper, or opens it with close=False. It takes what is
        at the tool point."""
        if self._name is not None:
            self._other(tool_on=bool(close))
            return
        self._robot.grip(close)

    def use_tool(self, name):
        """Fits it with another of its tools, such as "suction" or "pen": see
        `tools`, and `Robot.use_tool`. On a real robot, as for the first arm:
        with changer = "manual" in the arm's table, this asks you to change
        the tool by hand, and to press Enter once it is on."""
        if self._name is not None:
            values = {"use_tool": str(name)}
            if self._robot.real and self._more.get("changer") == "manual":
                input(f"Fit the {name} on the arm {self._name!r} by hand, then press Enter: ")
                values["fitted"] = True
            self._other(**values)
            return
        self._robot.use_tool(name)

    def tool_on(self):
        """Turns its tool on: see `Robot.tool_on`."""
        if self._name is not None:
            self._other(tool_on=True)
            return
        self._robot.tool_on()

    def tool_off(self):
        """Turns its tool off: it lets go of what it holds."""
        if self._name is not None:
            self._other(tool_on=False)
            return
        self._robot.tool_off()

    def move_joints(self, positions, seconds=2.0):
        """Moves joints to these angles, by name, as `joints` names them.
        Does not avoid obstacles, so for the first arm only in a simulation:
        it moves with `move_tool`. On a real robot, an arm beside the first
        goes there joint by joint, around obstacles, as to a pose, once the
        robot may drive; its other joints stay where they are."""
        if self._name is not None:
            self._other(positions=dict(positions), seconds=seconds)
            return
        self._robot.move_joints(positions, seconds)

    def pose(self, name, wait=True):
        """Moves it to a pose by its name: "home", or one of its poses in the
        robot file, such as up = [0, -1.2, 1.0, 0, 1.0, 0] in [type.arm.poses].
        See `Robot.pose`. It keeps clear of the robot and of its other arms."""
        if self._name is None:
            self._robot.pose(name, wait)
            return
        self._other(pose=str(name))
        if wait:
            self._robot._finish(f"the pose {name!r} of the arm {self._name!r}")

    def home(self, wait=True):
        """Moves it back to the pose that it starts in, as `pose("home")`."""
        self.pose("home", wait)

    def stow(self, wait=True):
        """Folds it in, small, to drive with: as `pose("stow")`. Every arm
        has this pose: the robot file's "stow" in its poses, or else one
        worked out from its joints. With stow_to_drive = true in the arm's
        table, it folds by itself before the robot drives."""
        self.pose("stow", wait)

    def reach(self, x, y, z, down=True, wait=True, timeout=60.0):
        """Moves its tool to the point x, y, z, as `move_tool`. The arm that
        a robot carries reaches from where the robot stands; when the point
        is too far for that, the robot first drives up to it, to a spot from
        which the arm reaches it, and then reaches. Steps until the tool is
        there, unless wait=False. Returns whether it got there; raises
        RoboSimError when it cannot."""
        self.move_tool(x, y, z, down=down)
        if not wait:
            return None
        sim = self._robot._sim
        end = sim.time + timeout
        while sim.time < end:
            if not sim.step(0.1):
                return False
            if self.reached:
                return True
            if self.status == "blocked":
                raise RoboSimError(self._robot.reason or "the arm cannot reach there")
        return False

    def stop(self):
        """Stops the arm, and the robot with it."""
        self._robot.stop()

    def force(self):
        """What the force-torque sensor in its wrist measures: (fx, fy, fz,
        tx, ty, tz), the force in newtons and the torque in newton metres, in
        the tool's frame. Approximate: the weight of what it holds, and what
        the tool pushes against. None without one (force_torque = true in the
        arm's table). A real robot's first arm's comes as it said last, in
        its sensor's frame (see force_torque_real); None before it said."""
        f = self._robot._devices.get("force")
        return f and tuple(f)


class _Event:
    """A handler of `Robot.on`, and what it waits for."""

    def __init__(self, robot, kind, handler, distance, seconds):
        self.robot = robot
        self.kind = kind
        self.handler = handler
        self.distance = distance
        self.seconds = seconds
        self.with_robot = _takes_one(handler)
        # What already happens when it is given does not count.
        self.was = self._happens(robot)
        self.due = robot._sim.time + seconds

    def _happens(self, robot):
        state = robot._state
        if self.kind == "bumped":
            return bool(state.get("touching"))
        if self.kind == "obstacle":
            return robot._nearest() < self.distance
        if self.kind == "reached":
            return state.get("status") == "reached"
        if self.kind == "blocked":
            return state.get("status") == "blocked"
        return False

    def due_now(self, robot):
        """Whether to call the handler now."""
        if self.kind == "every":
            now = robot._sim.time
            if now < self.due - 1e-9:
                return False
            self.due += self.seconds
            if self.due <= now:
                # A long step: not once for every time missed.
                self.due = now + self.seconds
            return True
        happens = self._happens(robot)
        start = happens and not self.was
        self.was = happens
        return start

    def call(self, robot):
        if self.with_robot:
            self.handler(robot)
        else:
            self.handler()


def _takes_one(handler):
    """Whether `handler` can be called with one argument, the robot."""
    try:
        inspect.signature(handler).bind(None)
    except TypeError:
        return False
    except ValueError:
        return True  # no signature to see, as of some built-in functions
    return True


class SceneThing:
    """A door, drawer, valve, gauge, button, conveyor, lift, trigger zone or
    charging dock of the scene, which `sim.door("main")` and the like give. Only in a
    simulation: a real robot's surroundings are not switched from here.

        sim.door("main").open()
        sim.valve("v1").turn(math.pi / 2)
        print(sim.gauge("pressure").value())
        sim.lift("goods").go(3.0)
    """

    def __init__(self, program, kind, name):
        self._program = program
        self.kind = kind
        self.name = name

    def __repr__(self):
        return f"{self.kind}({self.name!r})"

    def _reading(self):
        things = (self._program._state.get("things") or {}).get(self.kind) or {}
        if self.name in things:
            return things[self.name]
        for name, reading in things.items():
            if name.lower() == self.name.lower():
                return reading
        names = ", ".join(things) or "none"
        raise RoboSimError(f"the scene has no {self.kind} called {self.name!r}; it has {names}")

    def _use(self, act, value=None):
        values = {"kind": self.kind, "name": self.name, "act": act}
        if value is not None:
            values["value"] = float(value)
        self._program._ask("thing", **values)

    def value(self):
        """A door's or valve's angle in radians, how far a drawer is out or
        how high a lift is in metres, a gauge's value, a conveyor's speed
        in m/s, how often a button was pressed, or the watts that a dock
        gives."""
        return float(self._reading()["value"])

    @property
    def is_on(self):
        """A door or drawer is open, a valve turned open, a button on, a
        conveyor running, a lift moving, a robot in a trigger zone, or a
        dock charging a robot."""
        return bool(self._reading()["on"])

    def angle(self):
        """A door's or a valve's angle, in radians."""
        return self.value()

    def height(self):
        """How high a lift is, in metres."""
        return self.value()

    def pressed(self):
        """Whether a button is on: pressed now, or switched on."""
        return self.is_on

    def presses(self):
        """How often a button was pressed."""
        return int(self.value())

    def open(self):
        """Opens a door, a drawer or a valve. A latched door opens too."""
        self._use("open")

    def close(self):
        """Closes a door, a drawer or a valve."""
        self._use("close")

    def turn(self, angle):
        """Turns a valve to this angle, in radians."""
        self._use("turn", angle)

    def set(self, value):
        """Shows this value on a gauge that no valve moves."""
        self._use("set", value)

    def press(self):
        """Presses a button, as a robot that pushes it does."""
        self._use("press")

    def speed(self, v=None):
        """A conveyor's speed in m/s; with `v`, sets it (0 stops it)."""
        if v is None:
            return self.value()
        self._use("speed", v)
        return float(v)

    def start(self):
        """Starts a conveyor."""
        self._use("start")

    def stop(self):
        """Stops a conveyor."""
        self._use("stop")

    def call(self):
        """Calls a lift on to its next stop, as its button does."""
        self._use("call")

    def go(self, height):
        """Sends a lift to this height, in metres."""
        self._use("go", height)


class _Program:
    """Talks to robo-serve or the app, which runs the robot."""

    def __init__(self, time_limit, data, program, answer_timeout):
        self.time_limit = time_limit
        self.answer_timeout = answer_timeout
        self.robot = Robot(self)
        # The other robots of the scene, and what the last answer for each
        # said, by name. The newest time that an answer told.
        self._crew = {}
        self._states = {}
        self._now = 0.0
        # The handlers of `robot.on`, by event, and whether one runs now.
        self._events = {}
        self._handling = False
        # What `see` recognizes things with, when not told.
        self._names = None
        self._process = None
        self._socket = None
        self._input = None
        # Who answers, for messages.
        self._other = "Robo-Sim"
        # The app's simulation ran before the program: its time counts from
        # the program's start.
        self._zero = 0.0
        # A real robot found by looking on the network, which may not move.
        self._unconfirmed = False
        app = os.environ.get("ROBO_SIM_APP")
        if app and program is None:
            # Started from the app: it runs the robot that it shows.
            host, _, port = app.rpartition(":")
            self._socket = socket.create_connection((host, int(port)))
            self._other = f"the Robo-Sim app at {app}"
            self._input = self._socket.makefile("w", encoding="utf-8")
            self._output = self._socket.makefile("r", encoding="utf-8")
            # The app answers only the program that it started, which shows
            # the secret that it was given first.
            token = os.environ.get("ROBO_SIM_TOKEN")
            if token:
                self._input.write(json.dumps({"token": token}) + "\n")
                self._input.flush()
        else:
            command = _command(program, data)
            flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
            serve = Path(command[0]).name.startswith("robo-serve")
            self._other = "robo-serve" if serve else "the Robo-Sim app"
            try:
                self._process = subprocess.Popen(
                    command,
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    text=True,
                    encoding="utf-8",
                    creationflags=flags,
                )
            except OSError as e:
                raise RoboSimError(f"{command[0]} could not be started: {e}") from e
            self._input = self._process.stdin
            self._output = self._process.stdout
        # Read on a thread of its own, so that waiting can end.
        self._lines = queue.Queue()
        self._reader = threading.Thread(
            target=_read_lines, args=(self._output, self._lines), daemon=True
        )
        self._reader.start()

    @property
    def time(self):
        return self._now - self._zero

    @property
    def robots(self):
        """Every robot of the scene by its name: "main", then those that the
        scene adds, or the real robots that the app has connected; a
        Connection's robot is only "main". `robot` is the one chosen in the
        app when the program started (outside the app, "main"). Each takes
        the same commands as `robot`, and runs on its own:

            helper = sim.robots["helper"]
            helper.navigate_to(2, 1)
            while sim.step() and not (sim.robot.reached and helper.reached):
                pass
        """
        names = self._state.get("robots") or ["main"]
        if len(names) == 1:
            return {names[0]: self.robot}
        # By name: `robot` is the one chosen in the app, which need not be
        # the first.
        robots = {}
        for name in names:
            if name not in self._crew:
                self._crew[name] = Robot(self, name)
            robots[name] = self._crew[name]
        return robots

    # The scene's doors, valves, buttons and the like: only in a simulation.

    def door(self, name):
        """A door of the scene: `.angle()`, `.is_on` (open), `.open()`, `.close()`."""
        return SceneThing(self, "door", name)

    def drawer(self, name):
        """A drawer of the scene: `.value()` (how far out), `.open()`, `.close()`."""
        return SceneThing(self, "drawer", name)

    def valve(self, name):
        """A valve of the scene: `.angle()`, `.open()`, `.close()`, `.turn(angle)`."""
        return SceneThing(self, "valve", name)

    def gauge(self, name):
        """A gauge of the scene: `.value()`, and `.set(value)` for one that no valve moves."""
        return SceneThing(self, "gauge", name)

    def button(self, name):
        """A button or switch of the scene: `.pressed()`, `.presses()`, `.press()`."""
        return SceneThing(self, "button", name)

    def conveyor(self, name):
        """A conveyor belt of the scene: `.speed()`, `.speed(v)`, `.start()`, `.stop()`."""
        return SceneThing(self, "conveyor", name)

    def lift(self, name):
        """A lift of the scene: `.height()`, `.go(height)`, `.call()`."""
        return SceneThing(self, "lift", name)

    def zone(self, name):
        """A trigger zone of the scene: `.is_on` while a robot is in it."""
        return SceneThing(self, "trigger", name)

    def dock(self, name):
        """A charging dock of the scene: `.is_on` while it charges a robot,
        `.value()` the watts that it gives."""
        return SceneThing(self, "dock", name)

    def step(self, seconds=0.05):
        """Lets this much time pass. Returns False once the time limit is over."""
        self._ask("step", seconds=seconds)
        self._handle_events()
        return self.time_limit is None or self.time < self.time_limit

    def _handle_events(self):
        """Calls the handlers of what happened. Not again while one runs, even
        when it steps."""
        if self._handling or not self._events:
            return
        self._handling = True
        try:
            for key, event in list(self._events.items()):
                # A handler before may have taken it away.
                if self._events.get(key) is event and event.due_now(event.robot):
                    event.call(event.robot)
        finally:
            self._handling = False

    def run_until_done(self, timeout=120.0):
        """Steps until the robot reached its goal. Returns whether it did. Stops
        at the time limit too."""
        end = self.time + timeout
        while self.time < end:
            in_time = self.step(0.1)
            if self.robot.reached:
                return True
            if not in_time:
                return False
        return False

    def export_run(self, name=None, folder=None, every=5):
        """Writes a recorded run as a dataset to learn from, as Navigate >
        Runs > Export as dataset does: the run called `name`, as the Runs tab
        shows it, or the newest without a name, into `folder`, or else the
        datasets folder of the data folder, with a picture and a scan every
        `every` frames. Waits until it is written, while the simulation goes
        on, and returns the dataset's folder. Only in the app."""
        values = {"name": name or "", "every": int(every)}
        if folder is not None:
            values["folder"] = os.path.abspath(os.fspath(folder))
        answer = self._ask("export_run", **values)
        return answer["state"]["dataset"]

    def close(self):
        if self._input is None:
            return
        stream, self._input = self._input, None
        try:
            stream.close()
        except OSError:
            # It has quit already, and what was left to send is lost.
            pass
        if self._process is not None:
            try:
                self._process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self._process.kill()
                self._process.wait()
            self._process = None
        if self._socket is not None:
            try:
                self._socket.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            self._socket.close()
            self._socket = None
        # The reader has seen the end by now.
        self._reader.join(timeout=1)
        self._output.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def __del__(self):
        if getattr(self, "_input", None) is not None:
            self.close()

    def _begin(self, what, **values):
        try:
            self._ask(what, **values)
        except BaseException:
            self.close()
            raise

    def _ask(self, what, **values):
        if self._input is None:
            raise RoboSimError("the connection is closed")
        if self._unconfirmed and what in _MOVING:
            raise RoboSimError(_NOT_CONFIRMED)
        try:
            self._input.write(json.dumps({"do": what, **values}) + "\n")
            self._input.flush()
        except OSError as e:
            raise RoboSimError(f"{self._other} has quit") from e
        wait = None
        if self.answer_timeout is not None:
            # A step on the real robot takes its time.
            wait = self.answer_timeout + float(values.get("seconds", 0))
        try:
            line = self._lines.get(timeout=wait)
        except queue.Empty:
            if self._process is not None:
                self._process.kill()
            self.close()
            raise RoboSimError(
                f"{self._other} did not answer within {wait:g} seconds, so it was ended"
            ) from None
        if not line:
            # Nothing more comes: later calls must not wait for an answer.
            self.close()
            raise RoboSimError(f"{self._other} has quit")
        try:
            answer = json.loads(line)
            if not answer["ok"]:
                raise RoboSimError(answer["error"])
            state = answer["state"]
        except (ValueError, KeyError, TypeError) as e:
            raise RoboSimError(
                f"{self._other} sent an answer that is not understood"
            ) from e
        # `start` and `connect` name a robot file; other requests may name
        # one of the scene's robots.
        starts = what in ("start", "connect")
        robot = None if starts else values.get("robot")
        if starts:
            self._states = {}
        if robot is None:
            self._state = state
        else:
            self._states[robot] = state
        self._now = state["time"]
        if what == "start" and self._socket is not None:
            self._zero = state["time"]
        return answer


class Simulation(_Program):
    """A robot in a scene.

    robot    a robot file, a name such as "amr", or a robot of the library such
             as "unitree_go2", which is then downloaded once
    scene    a scene file, a name such as "warehouse", or the text of one
    seed     the same seed gives exactly the same run
    faults   what the sensors do wrong, such as {"drift": 0.01, "delay": 0.1}.
             See the suites folder for all of them.
    time_limit  `step` returns False, and `run_until_done` stops, after this
             many seconds
    answer_timeout  if given, how many seconds to wait for each answer, on top
             of the time that a step takes. Without an answer, robo-serve is
             ended and RoboSimError raised. Without it, waits as long as it
             takes, as a long step may.
    data     the folder with robots/ and scenes/
    program  robo-serve or the Robo-Sim app. Found by itself if it is beside
             this file, in the current folder, or in PATH, or if the
             environment variable ROBO_SIM names it.
    """

    def __init__(
        self,
        robot="amr",
        scene="warehouse",
        *,
        seed=1,
        faults=None,
        time_limit=None,
        answer_timeout=None,
        data=None,
        program=None,
    ):
        self._start = {
            "robot": str(robot),
            "scene": str(scene),
            "seed": seed,
            "faults": dict(faults or {}),
        }
        super().__init__(time_limit, data, program, answer_timeout)
        self._names = Names(seed=seed)
        self._begin("start", **self._start)

    def set_faults(self, **faults):
        self._start["faults"] = faults
        self._ask("faults", faults=faults)

    def carry(self, far=2.0):
        """Picks the robot up and puts it down up to `far` metres away, turned,
        where there is room. Its odometry does not notice, so it is lost and
        has to find where it stands again."""
        self._ask("carry", far=far)

    def reset(self, seed=None):
        """Starts again from the beginning, with another seed if given."""
        if seed is not None:
            self._start["seed"] = seed
        self._ask("start", **self._start)


class Connection(_Program):
    """A real robot, with the same commands as in a simulation.

    robot      the robot file or name, as for Simulation. Its connection
               decides how to talk to the robot.
    address    where the robot is, as in the app: such as
               "tcp/192.168.1.20:7447" for ROS 2 and Unitree, or the address
               that the pendant of a Universal Robots arm shows. Empty: look
               on the local network.
    namespace  ROS 2 only: put before every topic, to tell robots apart
    speed      the part of the robot's speed limits to use, up to 1. Start low.
    scene      optional, as for Simulation: its places to go to, and its zones
               to keep out of, at their positions on the robot's map
    confirm    without an address: let the robot that was found move. It is
               the first one that answered, which need not be the one you
               mean, so without this it only senses, and what would move it
               raises RoboSimError.
    time_limit, answer_timeout, data, program  as for Simulation

    `step` waits until the time has really passed. The robot moves only when
    it is told to, and stops by itself when `step` or another command does not
    come for two seconds, such as when the script ends or fails. Positions
    count from where the robot was switched on, or from its own map. Keep the
    emergency stop at hand.
    """

    def __init__(
        self,
        robot,
        address="",
        *,
        namespace="",
        speed=0.2,
        scene="",
        time_limit=None,
        answer_timeout=None,
        data=None,
        program=None,
        confirm=False,
    ):
        super().__init__(time_limit, data, program, answer_timeout)
        self._begin(
            "connect",
            robot=str(robot),
            address=str(address),
            namespace=str(namespace),
            speed=speed,
            scene=str(scene),
        )
        if not str(address).strip():
            self._found(str(namespace).strip(), confirm)

    def _found(self, namespace, confirm):
        """Says which robot was found by looking on the local network, before
        it moves, and keeps it still without `confirm`. To standard error, as
        standard output may be another program's, such as a chat app's."""
        name = self._state.get("robot") or "a robot"
        where = f"namespace '{namespace}'" if namespace else "no namespace"
        print(
            f"Found {name} by looking on the local network, with {where}: the first "
            "robot that answered, at an address that is not known.",
            file=sys.stderr,
            flush=True,
        )
        self._unconfirmed = not confirm
        if self._unconfirmed:
            print(f"It does not move: {_NOT_CONFIRMED}.", file=sys.stderr, flush=True)

    @property
    def silence(self):
        """Seconds since the robot was last heard, or None if never."""
        return self._state["silence"]

    @property
    def problem(self):
        """What went wrong with the robot lately, such as a lost connection."""
        return self._state["error"]


def main(task, robot="amr", scene="warehouse", **options):
    """Runs `task(sim)` in a simulation, or on the real robot, as the command
    line says, and returns what it returns:

        python fetch.py                                in a simulation
        python fetch.py --robot arm6 --scene workcell  another robot and scene
        python fetch.py --real tcp/192.168.1.20:7447   on the real robot
        python fetch.py --real                         one on the local network

    Also --speed for the real robot (0.2 of its limits unless given), --seed,
    and --time-limit. `options` go to Simulation or Connection. A real robot
    found on the local network, without an address, moves only with
    --confirm, or `confirm=True` in `options`.
    """
    confirm = options.pop("confirm", False)
    parser = argparse.ArgumentParser(description=(task.__doc__ or "").strip() or None)
    parser.add_argument("--robot", default=robot, help="the robot file or name")
    parser.add_argument(
        "--scene", help="the scene; on a real robot only for its places and zones"
    )
    parser.add_argument(
        "--real", metavar="ADDRESS", nargs="?", const="", help="drive the real robot"
    )
    parser.add_argument("--speed", type=float, default=0.2, help="of the real robot's limits")
    parser.add_argument(
        "--confirm",
        action="store_true",
        help="with --real and no address: let the robot found on the network move",
    )
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--time-limit", type=float, help="in seconds")
    args = parser.parse_args()
    if args.real is None:
        scene = args.scene or scene
        sim = Simulation(
            args.robot, scene, seed=args.seed, time_limit=args.time_limit, **options
        )
    else:
        sim = Connection(
            args.robot,
            args.real,
            speed=args.speed,
            scene=args.scene or "",
            time_limit=args.time_limit,
            confirm=confirm or args.confirm,
            **options,
        )
    with sim:
        return task(sim)


def find(sim, name, detector=None, places=True):
    """Looks for a thing, such as "crate", goes to it, and stops in front of
    it. Returns the thing, or None if it was not found.

    The robot turns around and looks. If the thing is not in sight and
    `places` is True, it goes to the scene's places one by one, those whose
    name mentions the thing first, and looks around there. A camera that
    measures no depth, such as a webcam, finds the thing but cannot tell
    where it is: the robot then stays where it is.

    detector  as for `see`. In a simulation, things are recognized by their
              names when none is given. A real robot needs one.
    """
    robot = sim.robot
    name = _without_article(name)
    if detector is None and robot.real:
        print(
            f"To find a {name} on a real robot, the program needs a detector, such as "
            f'robosim.Colors({{"{name}": (194, 148, 92)}}), robosim.Yolo(), or '
            f'robosim_ai.Finder("{name}").',
            flush=True,
        )
        return None
    print(f"Looking around for {name}", flush=True)
    thing = _look_around(sim, detector, name)
    if thing is None and places and robot.tool is None:
        for place in _places_to_try(robot, name):
            print(f"Going to look from {place}", flush=True)
            robot.go_to(place)
            if not sim.run_until_done(90):
                print(f"Could not get there: {robot.reason or robot.status}", flush=True)
                continue
            thing = _look_around(sim, detector, name)
            if thing is not None:
                break
    if thing is None:
        print(f"No {name} found.", flush=True)
        return None
    if thing.distance is None:
        # A colour camera, such as a webcam, measures no depth.
        print(
            f"Found a {thing.name}, but the camera measures no depth, so where it is "
            "is not known.",
            flush=True,
        )
        return thing
    print(f"Found a {thing.name} {thing.distance:.1f} m away", flush=True)
    robot.go_to(thing)
    if not sim.run_until_done(60):
        print(f"Could not get to it: {robot.reason or robot.status}", flush=True)
        return None
    print(f"In front of the {thing.name}.", flush=True)
    return thing


def _look_around(sim, detector, name, robot=None):
    """Turns `robot`, or the first robot, once around, a little at a time,
    and returns the nearest thing in sight whose place is known, or None. An
    arm only looks once. A camera without depth finds things, but not where
    they are."""
    if robot is None:
        robot = sim.robot
    turns = 1 if robot.tool is not None else 8
    for turn in range(turns):
        seen = robot.see(detector, name=name)
        found = [t for t in seen if t.position]
        if found:
            return found[0]
        # A colour camera, such as a webcam, measures no depth: the thing is
        # found, though where it is is not known.
        if seen and not getattr(seen[0], "_measured", True):
            return seen[0]
        if turn == turns - 1:
            break
        robot.drive(turn=0.8)
        sim.step(1.0)
        robot.stop()
        if not sim.step(0.3):
            break
    return None


def _places_to_try(robot, name):
    """The scene's places: those whose name mentions the thing first, then
    the nearest."""
    (x, y, _), _ = robot.estimate or ((0.0, 0.0, 0.0), 0.0)
    word = name.lower().rstrip("s")

    def order(item):
        place, (px, py, _, _) = item
        return (word not in place.lower(), math.hypot(px - x, py - y))

    return [place for place, _ in sorted(robot.places.items(), key=order)]


def _without_article(name):
    name = str(name).strip(" .!?,")
    for article in ("the ", "a ", "an "):
        if name.lower().startswith(article):
            return name[len(article) :].strip()
    return name


def _value(answer, key):
    """A value of an answer: in its state, or beside it."""
    state = answer.get("state") or {}
    for where in (state.get("heard"), state, answer):
        if isinstance(where, dict) and key in where:
            return where[key]
    return None


def _file_name(name):
    """A camera's name as part of a file name, on every computer."""
    name = "".join("_" if c in '<>:"/\\|?*' or ord(c) < 32 else c for c in str(name or ""))
    return name.strip(" .") or "camera"


def _free_file(folder, stem):
    """`stem`.png in `folder`, or with (2), (3) and so on if that is taken."""
    path = folder / f"{stem}.png"
    n = 2
    while path.exists():
        path = folder / f"{stem} ({n}).png"
        n += 1
    return path


def _read_lines(stream, lines):
    """Hands on every line of `stream`, and an empty one at its end."""
    try:
        for line in stream:
            lines.put(line)
    except (OSError, ValueError):
        pass
    lines.put("")


def _app_in(folder):
    """The Robo-Sim app in a folder, by the names that its downloads have:
    robo-sim, robo-sim-windows-x64.exe, or Robo-Sim.app on macOS."""
    if sys.platform == "win32":
        names = ["robo-sim.exe"] + sorted(p.name for p in folder.glob("robo-sim-windows-*.exe"))
    else:
        names = ["robo-sim"]
    found = [folder / n for n in names if (folder / n).is_file()]
    if sys.platform == "darwin":
        found += sorted(folder.glob("*.app/Contents/MacOS/robo-sim"))
    return found[0] if found else None


def _program_path(program):
    """The path of `program`, as given: a file, an app bundle on macOS, or a
    name in PATH."""
    path = Path(program).expanduser()
    if path.suffix == ".app" and path.is_dir():
        path = path / "Contents" / "MacOS" / "robo-sim"
    if path.is_file():
        return path
    found = shutil.which(str(program))
    if found:
        return Path(found)
    raise RoboSimError(
        f"Robo-Sim was not found at {program}. Give the path of the Robo-Sim app or "
        "robo-serve, such as robo-sim-windows-x64.exe or Robo-Sim.app."
    )


def _command(program, data):
    here = Path(__file__).resolve().parent
    program = program or os.environ.get("ROBO_SIM")
    if program is None:
        exe = ".exe" if sys.platform == "win32" else ""
        folders = [here, here.parent, Path.cwd(), here.parent / "target/release"]
        serve = [f / ("robo-serve" + exe) for f in folders if (f / ("robo-serve" + exe)).is_file()]
        program = serve[0] if serve else shutil.which("robo-serve")
        if not program:
            apps = [_app_in(f) for f in folders]
            if sys.platform == "darwin":
                apps.append(_app_in(Path("/Applications")))
            program = next((a for a in apps if a), None) or shutil.which("robo-sim")
        if not program:
            raise RoboSimError(
                "Robo-Sim was not found. Put this file in the folder of the Robo-Sim app, "
                "pass the app's path as `program`, or set ROBO_SIM to it."
            )
    else:
        program = _program_path(program)
    program = Path(program)
    command = [str(program)]
    if not program.name.startswith("robo-serve"):
        # The app keeps its own folder beside it.
        command.append("--serve")
    elif data is None:
        near = [Path.cwd(), program.resolve().parent, here.parent]
        data = next((f for f in near if (f / "scenes").is_dir()), None)
    if data is not None:
        command += ["--data", str(data)]
    return command
