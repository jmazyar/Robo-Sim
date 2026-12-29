"""AI missions: tell the robot a task in plain words, and it plans the steps,
does them, takes the photos, and writes a report. Works in a simulation and
on the real robot, with an AI service or without one.

    python -m robosim_missions --mission "find and photograph the red crate"
    python -m robosim_missions --mission "go to the Charger" --scene warehouse
    python -m robosim_missions --mission "find the person" --provider gemini
    python -m robosim_missions --test "find and photograph the crate" --seeds 5
    python -m robosim_missions --skills

A mission is made of skills: find, approach, photograph, go_to, return_home
and report. An AI service turns the task into a plan of these skills. Without
one, the missions that it knows by heart work all the same:

    find and photograph THING      photograph THING      find THING
    go to PLACE                    return home (or: go back, come back)

Add "and come back" to a task to come back to where it started.

Every mission gets a folder, missions/<date>_<task>/, with its photos,
plan.json and report.md. What the robot recognizes on the way is kept in
memory.json, so the next mission looks there first (--no-memory: not).

From Python:

    import robosim, robosim_missions

    def task(sim):
        return robosim_missions.run(sim, "find and photograph the crate")["ok"]

    robosim.main(task)

The program prints a line for each thing that happens, such as
`@mission {"kind":"step","index":0,"state":"done","note":"..."}`, which the
app shows in its AI missions window. Other lines are messages for people.

On a real robot, keep the emergency stop at hand.
"""

import argparse
import colorsys
import datetime
import importlib.util
import json
import math
import os
import re
import sys
import tempfile
import time
import traceback
from pathlib import Path

import robosim
import robosim_ai

__all__ = [
    "SKILLS",
    "skills",
    "Mission",
    "Memory",
    "run",
    "plan",
    "builtin_plan",
    "check_plan",
    "photo_quality",
    "find",
    "approach",
    "photograph",
    "go_to",
    "return_home",
    "report",
    "run_tests",
]

#: Every event line starts with this.
PREFIX = "@mission "
# On a real robot without an AI service: the model from the Hugging Face Hub
# that finds what a mission names, if transformers is installed.
HF_FINDER = "google/owlv2-base-patch16-ensemble"

#: How good a photo must be, from 0 to 1, to count as good.
GOOD = 0.6

#: Sightings of the same thing nearer than this, in metres, are one thing.
SAME_PLACE = 0.5


# ---------------------------------------------------------------- events


def emit(kind, **values):
    """Prints one event line for the app: @mission and compact JSON."""
    print(event_line(kind, **values), flush=True)


def event_line(kind, **values):
    """The line of an event."""
    return PREFIX + json.dumps({"kind": kind, **_clean(values)}, separators=(",", ":"))


def quiet(kind, **values):
    """An emit that prints nothing, for missions inside other programs."""


def _clean(value):
    """Values that JSON can hold: no inf or nan, numbers rounded."""
    if isinstance(value, dict):
        return {str(k): _clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_clean(v) for v in value]
    if isinstance(value, float):
        return round(value, 3) if math.isfinite(value) else None
    return value


def _say(text):
    print(text, flush=True)


# ---------------------------------------------------------------- skills

#: The skills, by name: what each does, its arguments, and what the robot
#: needs for it.
SKILLS = {
    "find": {
        "text": "Look for a thing: first where it was seen before, then all around, "
        "then from the scene's places.",
        "args": {
            "thing": {"type": "text", "required": True, "text": "what to find, such as red crate"},
        },
        "needs": ["camera", "detector"],
    },
    "approach": {
        "text": "Go up to a thing that was found, and face it.",
        "args": {
            "thing": {"type": "text", "required": True, "text": "the thing"},
            "distance": {
                "type": "number", "required": False, "min": 0.3, "max": 5.0, "default": 1.2,
                "text": "how far from it to stop, in metres",
            },
        },
        "needs": ["camera", "detector", "reach"],
    },
    "photograph": {
        "text": "Take photos of a thing from a few sides, each checked: the thing in "
        "sight, big enough, in the middle, not too dark and not blurred.",
        "args": {
            "thing": {"type": "text", "required": True, "text": "the thing"},
            "count": {
                "type": "count", "required": False, "min": 1, "max": 8, "default": 3,
                "text": "how many photos, from as many sides",
            },
        },
        "needs": ["camera", "detector"],
    },
    "go_to": {
        "text": "Go to a place of the scene, by its name.",
        "args": {
            "place": {"type": "text", "required": True, "text": "the place's name"},
        },
        "needs": ["reach", "places"],
    },
    "return_home": {
        "text": "Go back to where the mission started.",
        "args": {},
        "needs": ["reach"],
    },
    "report": {
        "text": "Write a line in the mission's report.",
        "args": {
            "text": {"type": "text", "required": False, "text": "what to write"},
        },
        "needs": [],
    },
}

#: What each need means, for the message when the robot lacks it.
NEEDS = {
    "camera": "a camera",
    "detector": "something that recognizes things in pictures (on a real robot: an AI "
    "service that sees pictures, chosen with --provider, or Ultralytics' YOLO)",
    "reach": "a way to move",
    "moves": "wheels, legs or rotors",
    "flies": "to fly",
    "arm": "an arm",
    "places": "named places in the scene ([[place]] in the scene file)",
}

# Skills worth one more try when they fail.
_RETRY = ("approach", "go_to", "return_home")

#: Why a mission does not start on a real robot that only listens.
ONLY_LISTENS = ("the real robot only listens: choose Let it drive for it in the Real robot "
                "window first")


def may_drive(robot):
    """False when a real robot only listens, as the app says; True if it may
    drive, or if that is not said."""
    state = getattr(robot, "_state", None)
    return not isinstance(state, dict) or state.get("driving") is not False


def skills():
    """The skills, as --skills prints them."""
    return [{"name": name, **skill} for name, skill in SKILLS.items()]


class SkillFailed(Exception):
    """A skill could not do what it was asked."""


class _TimeUp(Exception):
    """The simulation's time limit is over."""


def find(sim, thing, mission=None):
    """Looks for a thing, such as "red crate": first where it was seen
    before, then all around, then from the scene's places. Returns the
    thing, with its position, or raises SkillFailed."""
    m = _mission(sim, mission)
    want = _phrase(thing)
    robot = sim.robot
    for entry in m.memory.recall(want)[:2]:
        m.say(f"Going to look where a {entry['name']} was seen before")
        if m.go_near((entry["x"], entry["y"], entry["z"]), 1.5):
            found = m.look_around(want, turns=4)
            if found:
                return m.found_it(want, found)
    m.say(f"Looking around for the {want}")
    found = m.look_around(want)
    if found:
        return m.found_it(want, found)
    if robot.tool is None:
        noun = _nouns(want)[-1] if _nouns(want) else want
        for place in robosim._places_to_try(robot, noun):
            m.say(f"Going to look from {place}")
            robot.go_to(place)
            if not m.wait(90):
                m.say(f"Could not get there: {robot.reason or robot.status}")
                continue
            found = m.look_around(want)
            if found:
                return m.found_it(want, found)
    raise SkillFailed(f"no {want} found")


def approach(sim, thing, distance=1.2, mission=None):
    """Goes up to a thing that was found, `distance` metres before it, and
    faces it. Finds it first if it was not found yet."""
    m = _mission(sim, mission)
    want = _phrase(thing)
    target = m.found.get(want) or find(sim, want, m)
    robot = sim.robot
    robot.go_to(target, stop=distance)
    if not m.wait(60):
        raise SkillFailed(f"could not get to the {want}: {robot.reason or robot.status}")
    # A fresh look, for where it is now.
    seen = m.look_around(want, turns=1)
    if seen:
        m.found_it(want, seen)
    return m.found[want]


def photograph(sim, thing, count=3, mission=None):
    """Takes `count` photos of a thing from as many sides, around it, and
    checks each. A bad photo is taken again after turning, coming closer or
    backing off. Returns the photos: dicts with path, score and problems."""
    m = _mission(sim, mission)
    want = _phrase(thing)
    count = max(1, min(int(count), 8))
    robot = sim.robot
    target = m.found.get(want) or find(sim, want, m)
    views = _views(robot, target.position, count) if robot.tool is None else [None]
    photos = []
    for n, view in enumerate(views):
        if view is not None and (n > 0 or abs(view[3]) > 0.05):
            x, y, heading, _ = view
            m.say(f"Going round to view {n + 1} of {len(views)}")
            robot.navigate_to(x, y, heading=heading)
            if not m.wait(60):
                m.say(f"Could not get to view {n + 1}: {robot.reason or robot.status}")
                continue
        photo = m.shoot(want, target)
        if photo:
            photos.append(photo)
    good = [p for p in photos if p["score"] >= GOOD]
    if not photos:
        raise SkillFailed(f"the {want} was not in any photo")
    m.say(f"{len(good)} of {len(photos)} photos of the {want} are good")
    return photos


def go_to(sim, place, mission=None):
    """Goes to a place of the scene, by its name."""
    m = _mission(sim, mission)
    robot = sim.robot
    try:
        robot.go_to(str(place))
    except robosim.RoboSimError as e:
        raise SkillFailed(str(e)) from None
    if not m.wait(120):
        raise SkillFailed(f"could not get to {place}: {robot.reason or robot.status}")


def return_home(sim, mission=None):
    """Goes back to where the mission started."""
    m = _mission(sim, mission)
    robot = sim.robot
    if m.home is None:
        raise SkillFailed("where it started is not known")
    if robot.tool is not None and m.home_tool is not None:
        robot.move_tool(*m.home_tool)
    else:
        (x, y, z), heading = m.home
        robot.navigate_to(x, y, heading=heading)
    if not m.wait(120):
        raise SkillFailed(f"could not get back: {robot.reason or robot.status}")


def report(sim, text=None, mission=None):
    """Writes a line in the mission's report."""
    m = _mission(sim, mission)
    text = str(text or "").strip() or m.summary()
    m.notes.append(text)
    m.say(text)
    return text


def _mission(sim, mission):
    return mission if mission is not None else Mission(sim, "", memory=False, emit=quiet)


def _views(robot, centre, count, far=1.5):
    """Where to take `count` photos of a thing at `centre` from: x, y,
    heading, and the angle from where the robot is now, spread around it,
    the nearest first."""
    (rx, ry, _), _ = robot.estimate or (robot.position or (0.0, 0.0, 0.0), 0.0)
    cx, cy = centre[0], centre[1]
    now = math.hypot(rx - cx, ry - cy)
    far = min(max(now, 1.0), 2.5) if now > 0.1 else far
    side = math.atan2(ry - cy, rx - cx)
    spread = min(2 * math.pi * (count - 1) / count, 1.2 * (count - 1))
    angles = [0.0] if count == 1 else [
        -spread / 2 + i * spread / (count - 1) for i in range(count)
    ]
    # The view from here first, then the others from near to far.
    angles.sort(key=abs)
    views = []
    for a in angles:
        x, y = cx + far * math.cos(side + a), cy + far * math.sin(side + a)
        views.append((x, y, math.atan2(cy - y, cx - x), a))
    return views


# ---------------------------------------------------------------- photos


def photo_quality(picture, box):
    """How good a photo of a thing in `box` is, from 0 to 1, and its
    problems: "not in the picture", "too small", "too close", "not centred",
    "cut off at the edge", "too dark", "too bright", "blurred"."""
    if box is None:
        return 0.0, ["not in the picture"]
    w, h = picture.width, picture.height
    left, top, right, bottom = box
    left, top = max(0, int(left)), max(0, int(top))
    right, bottom = min(w, int(right)), min(h, int(bottom))
    if right <= left or bottom <= top or w == 0 or h == 0:
        return 0.0, ["not in the picture"]
    score, problems = 1.0, []
    part = (right - left) * (bottom - top) / (w * h)
    if part < 0.01:
        score -= 0.5
        problems.append("too small")
    elif part < 0.03:
        score -= 0.25
        problems.append("too small")
    elif part > 0.7:
        score -= 0.3
        problems.append("too close")
    off = max(abs((left + right) / 2 / w - 0.5), abs((top + bottom) / 2 / h - 0.5))
    if off > 0.3:
        score -= 0.3
        problems.append("not centred")
    elif off > 0.18:
        score -= 0.1
        problems.append("not centred")
    if part <= 0.7 and (left <= 0 or top <= 0 or right >= w or bottom >= h):
        score -= 0.2
        problems.append("cut off at the edge")
    light = _lightness(picture)
    sharp = _sharpness(picture, (left, top, right, bottom))
    if light < 35:
        score -= 0.4
        problems.append("too dark")
    elif light > 235:
        score -= 0.4
        problems.append("too bright")
    if sharp is not None and sharp < 0.05:
        score -= 0.3
        problems.append("blurred")
    return round(max(0.0, score), 2), problems


def _lightness(picture):
    """How light a picture is on average, from 0 to 255."""
    w, h = picture.width, picture.height
    rgb = picture.rgb
    total = count = 0
    for v in range(0, h, max(1, h // 48)):
        for u in range(0, w, max(1, w // 64)):
            i = 3 * (v * w + u)
            total += (299 * rgb[i] + 587 * rgb[i + 1] + 114 * rgb[i + 2]) // 1000
            count += 1
    return total / count if count else 0.0


def _sharpness(picture, box):
    """How sharp the edges in a box are: the part of the steps between
    neighbouring pixels that are steep, from 0 to 1. None if it has too few
    edges to tell, as plain surfaces do."""
    w, h = picture.width, picture.height
    left, top, right, bottom = box
    # Its edges too, which tell sharpness best.
    left, top = max(0, left - 3), max(0, top - 3)
    right, bottom = min(w, right + 3), min(h, bottom + 3)
    rgb = picture.rgb
    soft = steep = 0
    for v in range(top, bottom, max(1, (bottom - top) // 60)):
        line = v * w
        before = None
        for u in range(left, right):
            i = 3 * (line + u)
            luma = (299 * rgb[i] + 587 * rgb[i + 1] + 114 * rgb[i + 2]) // 1000
            if before is not None:
                step = abs(luma - before)
                soft += step > 4
                steep += step > 24
            before = luma
    if soft < 20:
        return None
    return steep / soft


def _box_colour(picture, box):
    """The average colour of the middle of a box: red, green, blue, 0 to 255."""
    w, h = picture.width, picture.height
    left, top, right, bottom = box
    du, dv = (right - left) // 4, (bottom - top) // 4
    left, right = max(0, left + du), min(w, max(right - du, left + du + 1))
    top, bottom = max(0, top + dv), min(h, max(bottom - dv, top + dv + 1))
    rgb = picture.rgb
    sums, n = [0, 0, 0], 0
    step = max(1, (right - left) // 40)
    for v in range(top, bottom, max(1, (bottom - top) // 40)):
        for u in range(left, right, step):
            i = 3 * (v * w + u)
            sums[0] += rgb[i]
            sums[1] += rgb[i + 1]
            sums[2] += rgb[i + 2]
            n += 1
    return tuple(s / n for s in sums) if n else None


_COLOURS = {
    "red": [(0, 20), (330, 360)],
    "orange": [(10, 45)],
    "brown": [(5, 50)],
    "yellow": [(40, 70)],
    "green": [(65, 170)],
    "blue": [(165, 260)],
    "purple": [(255, 300)],
    "pink": [(290, 350)],
}
_PLAIN = ("black", "white", "grey", "gray")


def colour_names(rgb):
    """The names that fit a colour of 0 to 255 each, such as {"red"}."""
    r, g, b = (max(0.0, min(1.0, c / 255)) for c in rgb)
    hue, saturation, value = colorsys.rgb_to_hsv(r, g, b)
    names = set()
    if value < 0.2:
        names.add("black")
    if saturation < 0.2:
        if value > 0.75:
            names.add("white")
        if 0.15 < value <= 0.85:
            names |= {"grey", "gray"}
        return names
    if value < 0.2:
        return names
    degrees = hue * 360
    for name, spans in _COLOURS.items():
        if any(a <= degrees < b for a, b in spans):
            if name != "brown" or value < 0.85:
                names.add(name)
    return names


# ---------------------------------------------------------------- names


def _phrase(thing):
    """A thing's words, plain: "The Red Crate." becomes "red crate"."""
    return " ".join(robosim._without_article(str(thing)).lower().split())


def _single(word):
    if len(word) > 4 and word.endswith(("xes", "ches", "shes", "sses")):
        return word[:-2]
    if len(word) > 3 and word.endswith("s") and not word.endswith("ss"):
        return word[:-1]
    return word


def _colours_in(phrase):
    return [w for w in phrase.split() if w in _COLOURS or w in _PLAIN]


def _nouns(phrase):
    return [_single(w) for w in phrase.split() if w not in _COLOURS and w not in _PLAIN]


def name_matches(name, wanted):
    """Whether a detector's name, such as "crate", is the thing that is
    wanted, such as "red crates", leaving colours aside."""
    words = [_single(w) for w in str(name).lower().split()]
    nouns = _nouns(_phrase(wanted))
    if not words or not nouns:
        return False
    return all(w in nouns or w in _COLOURS or w in _PLAIN for w in words) or (
        " ".join(nouns) in " ".join(words)
    )


def colour_matches(rgb, wanted):
    """Whether a colour fits the colour words of what is wanted, if any."""
    colours = _colours_in(_phrase(wanted))
    if not colours or rgb is None:
        return True
    names = colour_names(rgb)
    return all(c in names for c in colours)


# ---------------------------------------------------------------- memory


def scene_key(scene, robot=None, real=False):
    """The name that memory.json keeps a scene's things under: the scene's
    name, such as "warehouse", or "real:<robot>" for a real robot."""
    if real:
        return "real:" + (Path(str(robot)).stem if robot else "robot")
    scene = str(scene or "")
    if not scene or "\n" in scene:
        return "custom"
    return Path(scene).stem if scene.endswith(".toml") else scene


class Memory:
    """What the robot recognized, and where, in memory.json: by scene, a
    list of things with name, x, y, z, time (the simulation's), seen (Unix
    seconds) and count. Sightings of the same name nearer than SAME_PLACE
    metres are one thing.

    path     the file
    key      the scene's name, from scene_key
    enabled  False: nothing is read or written
    say      where its messages go

    A file that cannot be read is kept as memory.json.bad, and a new one
    begun. A file that cannot be written is said once, and the mission goes
    on without it.
    """

    def __init__(self, path, key, enabled=True, say=_say):
        self.path = Path(path)
        self.key = key
        self.enabled = enabled
        self.say = say
        self.things = []
        self._dirty = False
        self._saved = 0.0
        self._broken = False
        if enabled:
            self.things = [
                t for t in self._read().get("scenes", {}).get(key, []) if _is_entry(t)
            ]

    def _read(self):
        fresh = {"version": 1, "scenes": {}}
        try:
            text = self.path.read_text(encoding="utf-8")
        except OSError:
            return fresh
        try:
            data = json.loads(text)
        except ValueError:
            data = None
        if isinstance(data, dict) and isinstance(data.get("scenes"), dict):
            return data
        self._set_aside()
        return fresh

    def _set_aside(self):
        """Keeps a file that cannot be read as memory.json.bad, so that it is
        not written over."""
        bad = self.path.with_name(self.path.name + ".bad")
        try:
            os.replace(self.path, bad)
        except OSError as e:
            self._broken = True
            self.say(f"{self.path.name} cannot be read, nor moved aside ({e}); "
                     "it is left as it is, and nothing is saved in it.")
            return
        self.say(f"{self.path.name} could not be read, so it is kept as {bad.name}, "
                 "and a new one is begun.")

    def recall(self, wanted):
        """What was seen of a thing, the most often seen first."""
        found = [
            t for t in self.things
            if name_matches(t["name"], wanted) and _colours_fit(t.get("colors"), wanted)
        ]
        return sorted(found, key=lambda t: (-t.get("count", 1), -t.get("seen", 0)))

    def note(self, name, position, time_now, colors=None):
        """Keeps a sighting. Returns the entry, and whether it is new or
        moved by more than a little."""
        x, y, z = (float(v) for v in position)
        best = None
        for t in self.things:
            if t["name"].lower() == str(name).lower():
                far = math.dist((t["x"], t["y"], t["z"]), (x, y, z))
                if far <= SAME_PLACE and (best is None or far < best[0]):
                    best = (far, t)
        if best is None:
            entry = {"name": str(name), "x": x, "y": y, "z": z, "count": 0}
            self.things.append(entry)
            moved = True
        else:
            entry = best[1]
            # Later sightings move it less, as noise evens out.
            share = 1.0 / min(entry.get("count", 1) + 1, 5)
            before = (entry["x"], entry["y"], entry["z"])
            for k, v in zip("xyz", (x, y, z)):
                entry[k] = entry[k] + (v - entry[k]) * share
            moved = math.dist(before, (entry["x"], entry["y"], entry["z"])) > 0.25
        for k in "xyz":
            entry[k] = round(entry[k], 3)
        entry["time"] = round(float(time_now), 2)
        entry["seen"] = round(time.time(), 1)
        entry["count"] = int(entry.get("count", 0)) + 1
        if colors:
            entry["colors"] = sorted(set(entry.get("colors", [])) | set(colors))
        self._dirty = True
        return entry, moved

    def save(self, force=False):
        """Writes the file, at most once a second unless forced: a whole new
        file that replaces the old, so that it is never half written."""
        if not self.enabled or not self._dirty or self._broken:
            return
        if not force and time.monotonic() - self._saved < 1.0:
            return
        data = self._read()
        if self._broken:
            return
        data["version"] = 1
        data.setdefault("scenes", {})[self.key] = self.things
        try:
            write_atomic(self.path, json.dumps(data, indent=1) + "\n")
        except OSError as e:
            # Said once; the mission goes on without it.
            self._broken = True
            self.say(f"Could not save {self.path.name} ({e}); going on without it.")
            return
        self._dirty = False
        self._saved = time.monotonic()


def _is_entry(t):
    return isinstance(t, dict) and isinstance(t.get("name"), str) and all(
        isinstance(t.get(k), (int, float)) for k in "xyz"
    )


def _colours_fit(colors, wanted):
    wanted_colours = _colours_in(_phrase(wanted))
    if not wanted_colours or not colors:
        return True
    return all(c in colors for c in wanted_colours)


def write_atomic(path, text):
    """Writes a file whole: into a new file beside it, which then takes its
    place."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    handle, temporary = tempfile.mkstemp(prefix=path.name + ".", dir=str(path.parent))
    try:
        with os.fdopen(handle, "w", encoding="utf-8") as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temporary, path)
    except BaseException:
        try:
            os.remove(temporary)
        except OSError:
            pass
        raise


# ---------------------------------------------------------------- plans

_HOME = re.compile(
    r"(?:^|\s*,\s*(?:and\s+then\s+|and\s+|then\s+)?|\s+(?:and\s+then|and|then)\s+)"
    r"(?:come\s+back|go\s+back|go\s+home|return|get\s+back|head\s+back)"
    r"(?:\s+(?:home|here|to\s+(?:the\s+)?start(?:ing\s+point)?|to\s+where\s+you\s+started))?$"
)
_PHOTO = r"(?:photograph|photo|snap|take\s+(?:a\s+|some\s+|(?P<n>\d+)\s+)?(?:photos?|pictures?|" \
    r"shots?)\s+of)"
_PATTERNS = [
    ("photo", re.compile(r"^(?:find|look\s+for|search\s+for|locate)\s+and\s+" + _PHOTO
                         + r"\s+(?P<thing>.+)$")),
    ("photo", re.compile(r"^(?:find|look\s+for|search\s+for|locate)\s+(?P<thing>.+?)\s+and\s+"
                         + _PHOTO + r"\s+(?:it|them)$")),
    ("photo", re.compile(r"^" + _PHOTO + r"\s+(?P<thing>.+)$")),
    ("go", re.compile(r"^(?:go|drive|walk|fly|move|head)\s+(?:back\s+|over\s+)?to\s+"
                     r"(?P<thing>.+)$")),
    ("find", re.compile(r"^(?:find|look\s+for|search\s+for|locate|where\s+is)\s+(?P<thing>.+)$")),
]


def builtin_plan(task, places=(), photos=3):
    """The plan for a mission that is known by heart, or None. `places` are
    the scene's place names: "go to X" goes to a place if X is one, or else
    finds the thing X and goes up to it."""
    text = " ".join(str(task).strip().strip(".!?").lower().split())
    home = False
    found = _HOME.search(text)
    if found:
        home = True
        text = text[: found.start()].strip(" ,")
    steps = []
    if text:
        kind = thing = None
        count = photos
        for k, pattern in _PATTERNS:
            match = pattern.match(text)
            if match:
                kind, thing = k, _phrase(match.group("thing"))
                if "n" in pattern.groupindex and match.group("n"):
                    count = max(1, min(int(match.group("n")), 8))
                break
        if not kind or not thing:
            return None
        if kind == "go":
            place = _known_place(thing, places)
            if place:
                steps.append(_step("go_to", place=place))
            else:
                kind = "find"
        if kind in ("find", "photo"):
            steps.append(_step("find", thing=thing))
            steps.append(_step("approach", thing=thing))
        if kind == "photo":
            steps.append(_step("photograph", thing=thing, count=count))
    if home:
        steps.append(_step("return_home"))
    if not steps:
        return None
    steps.append(_step("report"))
    return steps


def _known_place(name, places):
    key = robosim._without_article(str(name)).strip().lower()
    return next((p for p in places if p.strip().lower() == key), None)


def _step(skill, **args):
    return {"skill": skill, "args": args, "text": describe(skill, args)}


def describe(skill, args):
    """A step in a few words, such as "Find the red crate"."""
    thing = args.get("thing")
    if skill == "find":
        return f"Find the {thing}"
    if skill == "approach":
        return f"Go up to the {thing}"
    if skill == "photograph":
        n = int(args.get("count", 3))
        return f"Take {n} photo{'s' if n != 1 else ''} of the {thing}"
    if skill == "go_to":
        return f"Go to {args.get('place')}"
    if skill == "return_home":
        return "Come back to the start"
    if skill == "report":
        return "Write the report"
    return skill


def check_steps(steps, places=None):
    """The steps, checked: known skills, known arguments of the right kind,
    and known places. Returns the clean steps; ValueError says what is
    wrong."""
    if isinstance(steps, dict):
        steps = steps.get("steps")
    if not isinstance(steps, list) or not steps:
        raise ValueError("the plan has no steps")
    if len(steps) > 20:
        raise ValueError("the plan has more than 20 steps")
    clean = []
    for n, step in enumerate(steps, 1):
        if not isinstance(step, dict):
            raise ValueError(f"step {n} is not an object")
        skill = str(step.get("skill", "")).strip().lower().replace("-", "_").replace(" ", "_")
        if skill not in SKILLS:
            raise ValueError(
                f"step {n}: there is no skill {step.get('skill')!r}, only " + ", ".join(SKILLS)
            )
        args = step.get("args") or {}
        if not isinstance(args, dict):
            raise ValueError(f"step {n}: args must be an object")
        spec = SKILLS[skill]["args"]
        checked = {}
        for key, value in args.items():
            if key not in spec:
                raise ValueError(f"step {n}: {skill} has no argument {key!r}")
            checked[key] = _check_value(n, key, value, spec[key])
        for key, about in spec.items():
            if about["required"] and key not in checked:
                raise ValueError(f"step {n}: {skill} needs {key}")
        if skill == "go_to" and places is not None:
            place = _known_place(checked["place"], places)
            if place is None:
                known = ", ".join(places) or "none"
                raise ValueError(f"step {n}: there is no place {checked['place']!r}; "
                                 f"the places: {known}")
            checked["place"] = place
        if "thing" in checked:
            checked["thing"] = _phrase(checked["thing"])
        clean.append({"skill": skill, "args": checked, "text": describe(skill, checked)})
    return clean


def _check_value(n, key, value, about):
    kind = about["type"]
    if kind == "text":
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"step {n}: {key} must be words")
        return " ".join(value.split())[:120]
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"step {n}: {key} must be a number") from None
    if isinstance(value, bool) or not math.isfinite(number):
        raise ValueError(f"step {n}: {key} must be a number")
    if not about["min"] <= number <= about["max"]:
        raise ValueError(f"step {n}: {key} must be from {about['min']} to {about['max']}")
    if kind == "count":
        if number != int(number):
            raise ValueError(f"step {n}: {key} must be a whole number")
        return int(number)
    return number


def check_plan(steps, capabilities):
    """Why the robot cannot do a plan, or None if it can. `capabilities`:
    names such as camera, detector, reach, places, by whether it has them."""
    for step in steps:
        for need in SKILLS[step["skill"]]["needs"]:
            if not capabilities.get(need, False):
                return f"{step['text']} needs {NEEDS.get(need, need)}, which this robot lacks"
    return None


_PLANNER = """You plan missions for a robot, in the Robo-Sim simulator or on the real
robot. Turn the task into steps, using ONLY these skills and their arguments:
{skills}
Rules:
- Find a thing before you approach or photograph it.
- go_to takes only one of the places listed below. For things that are not
  places, use find and approach.
- Add return_home only if the task asks to come back.
- End with report.
Answer with one JSON object and nothing else:
  {{"steps": [{{"skill": "find", "args": {{"thing": "red crate"}}}}, ...]}}
If the task cannot be done with these skills, answer {{"steps": [], "why": "..."}}."""


def _planner_rules():
    lines = []
    for name, skill in SKILLS.items():
        args = ", ".join(
            f"{k} ({a['type']}{', optional' if not a['required'] else ''}: {a['text']})"
            for k, a in skill["args"].items()
        )
        lines.append(f"- {name}({args}): {skill['text']}")
    return _PLANNER.format(skills="\n".join(lines))


def ai_plan(task, ask, places=(), remembered=(), capabilities=None, photos=3):
    """A plan from an AI: `ask(system, prompt)` gives its answer as text. A
    plan that does not check out is asked for again once. Returns the
    steps, or raises ValueError."""
    system = _planner_rules()
    parts = [f"The task: {task}"]
    parts.append("The places: " + (", ".join(places) or "none"))
    if remembered:
        parts.append("Things seen before: " + ", ".join(sorted(set(remembered))))
    if capabilities:
        has = [k for k, v in capabilities.items() if v]
        parts.append("The robot has: " + ", ".join(has))
    parts.append(f"Unless the task says how many, take {photos} photos.")
    prompt = "\n".join(parts)
    problem = None
    for attempt in range(2):
        answer = ask(system, prompt if attempt == 0 else (
            f"{prompt}\n\nYour last plan was wrong: {problem}. Answer again."
        ))
        value = robosim_ai._first_json(answer)
        if value is None:
            problem = "it was not one JSON object"
            continue
        if isinstance(value, dict) and value.get("steps") == [] and value.get("why"):
            raise ValueError(f"the AI says it cannot be done: {value['why']}")
        try:
            steps = check_steps(value, places)
        except ValueError as e:
            problem = str(e)
            continue
        if steps[-1]["skill"] != "report":
            steps.append(_step("report"))
        return steps
    raise ValueError(f"the AI's plan did not check out: {problem}")


def plan(task, ask=None, places=(), remembered=(), capabilities=None, photos=3, say=_say):
    """The steps for a task, and who made them: "ai" or "built-in". Asks the
    AI if `ask` is given, and falls back to the missions known by heart.
    None for the steps if there is no plan."""
    if ask is not None:
        try:
            return ai_plan(task, ask, places, remembered, capabilities, photos), "ai"
        except Exception as e:  # noqa: BLE001 - any failure of the AI falls back
            say(f"The AI's plan did not work out ({robosim_ai._one_line(e)}); "
                "using a plan known by heart.")
    return builtin_plan(task, places, photos), "built-in"


# ---------------------------------------------------------------- the mission


def _robot_kind(robot_file):
    """mobile, drone, arm, legged or the like, from the robot file; None if
    it cannot be read."""
    text = robosim_ai._data_file("robots", str(robot_file)) if robot_file else None
    if not text:
        return None, None
    found = re.search(r"^\s*\[type\.(\w+)", text, re.MULTILINE)
    return (found.group(1) if found else None), text


class Mission:
    """One mission: plans a task, does it step by step, and writes its
    folder. Also what the skills share: the detector, the memory, the
    things found, where it started.

    sim        a robosim Simulation or Connection
    task       what to do, in plain words
    robot_file, scene  the robot's file or name, and the scene, as given to
               robosim.main: for what the robot can do, and the memory's key
    ask        a function(system, prompt) -> text that asks an AI, or None to
               use the missions known by heart only
    photos     how many photos to take unless the task says
    memory     False: do not read or write memory.json
    data       the folder for missions/ and memory.json: the current one
    detector   what recognizes things; in a simulation, robosim.Names
    make_detector  a function(names) -> detector, called with the things of
               the plan when there is no detector: for real robots
    emit, say  where the event lines and the messages go
    """

    def __init__(self, sim, task, *, robot_file=None, scene=None, ask=None, photos=3,
                 memory=True, data=None, detector=None, make_detector=None, emit=emit,
                 say=_say, by=None):
        self.sim = sim
        self.task = str(task).strip()
        self.robot_file = robot_file
        self.scene = scene
        self.ask = ask
        self.photos_wanted = photos
        self.data = Path(data or Path.cwd())
        self.detector = detector
        self.make_detector = make_detector
        self.emit = emit
        self.say = say
        robot = sim.robot
        self.real = bool(getattr(robot, "real", False))
        key = scene_key(scene, robot_file or getattr(robot, "name", None), self.real)
        self.memory = Memory(self.data / "memory.json", key, enabled=memory, say=say)
        self.found = {}
        self.evidence = {}
        self.photos = []
        self.notes = []
        self.seen = {}
        self.steps = []
        self.results = []
        self.by = by
        stamp = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        self.folder = self.data / "missions" / f"{stamp}_{slug(self.task)}"
        # Where it starts, in the coordinates of navigate_to.
        self.home = robot.estimate
        if self.home is None and robot.position is not None:
            self.home = (tuple(robot.position), robot.heading or 0.0)
        self.home_tool = robot.tool
        self._start = (time.monotonic(), sim.time)

    # -- what it can do

    def capabilities(self):
        """What the robot has, by name: camera, detector, reach, moves,
        flies, arm, places."""
        robot = self.sim.robot
        kind, text = _robot_kind(self.robot_file)
        arm = robot.tool is not None or kind == "arm"
        # None of its cameras may be connected.
        cameras = [s for s in getattr(robot, "sensors", []) if s.kind == "camera"]
        camera = not cameras or any(s.connected for s in cameras)
        if self.real and text is not None:
            named = re.search(r"^\s*camera\s*=", text, re.MULTILINE) is not None
            camera = camera and named
        return {
            "camera": camera,
            "detector": not self.real or self.detector is not None
            or self.make_detector is not None,
            "reach": True,
            "moves": not arm,
            "flies": kind == "drone",
            "arm": arm,
            "places": bool(robot.places),
        }

    # -- seeing

    def look(self, want=None):
        """Takes a picture, keeps what it shows in memory, and returns the
        picture and the things in it that are `want`, the nearest first."""
        detector = self.detector or getattr(self.sim, "_names", None)
        if detector is None:
            raise SkillFailed("this robot has nothing that recognizes things in pictures")
        picture = self.sim.robot.camera()
        things = robosim._things_in(picture, detector)
        matches = []
        for thing in things:
            colour = _box_colour(picture, thing.box)
            if thing.position is not None:
                self.remember(thing, colour)
            if want and name_matches(thing.name, want) and colour_matches(colour, want):
                thing.picture = picture
                matches.append(thing)
        return picture, matches

    def remember(self, thing, colour=None):
        colors = sorted(colour_names(colour)) if colour else None
        entry, changed = self.memory.note(thing.name, thing.position, self.sim.time, colors)
        key = id(entry)
        if changed or key not in self.seen:
            self.seen[key] = entry
            self.emit("seen", name=entry["name"], x=entry["x"], y=entry["y"], z=entry["z"],
                      time=entry["time"])
        self.memory.save()

    def look_around(self, want, turns=None):
        """Turns once around, a little at a time, looking. Returns the
        nearest such thing whose place is known, or None. An arm looks once."""
        robot = self.sim.robot
        turns = 1 if robot.tool is not None else (turns or 8)
        for turn in range(turns):
            _, found = self.look(want)
            found = [t for t in found if t.position]
            if found:
                return found[0]
            if turn == turns - 1:
                break
            robot.drive(turn=0.8)
            self.step(1.0)
            robot.stop()
            self.step(0.3)
        return None

    def found_it(self, want, thing):
        self.found[want] = thing
        picture = getattr(thing, "picture", None)
        if picture is not None:
            self.evidence[want] = {"box": list(thing.box), "truth": _truth(picture)}
        if thing.distance is not None:
            self.say(f"Found a {thing.name} {thing.distance:.1f} m away")
        return thing

    def go_near(self, position, far):
        """Goes to `far` metres before a position, facing it."""
        robot = self.sim.robot
        if robot.tool is not None:
            return False
        (rx, ry, _), _ = robot.estimate or ((0.0, 0.0, 0.0), 0.0)
        x, y = position[0], position[1]
        d = math.hypot(x - rx, y - ry)
        if d > far:
            rx, ry = x - (x - rx) / d * far, y - (y - ry) / d * far
        robot.navigate_to(rx, ry, heading=math.atan2(y - ry, x - rx))
        return self.wait(60)

    def shoot(self, want, target, tries=3):
        """Takes the best photo of a thing that it can from here, in up to
        `tries` pictures, moving a little between them. Saves it, and returns
        a dict with path, score, problems and box; None if never in sight."""
        robot = self.sim.robot
        best = None
        for _ in range(tries):
            picture, matches = self.look(want)
            if matches:
                centre = picture.width / 2
                thing = min(matches, key=lambda t: abs((t.box[0] + t.box[2]) / 2 - centre))
                score, problems = photo_quality(picture, thing.box)
                score = round(score * min(1.0, 0.5 + thing.score / 2), 2)
                if best is None or score > best[0]:
                    best = (score, problems, picture, thing)
                if score >= GOOD:
                    break
                self._better(thing, problems, picture)
            else:
                self._face(target.position)
        if best is None:
            self.say(f"The {want} is not in sight here")
            return None
        score, problems, picture, thing = best
        self.folder.mkdir(parents=True, exist_ok=True)
        n = len(self.photos) + 1
        file = self.folder / f"photo-{n}.png"
        picture.save(file)
        photo = {
            "path": self._relative(file),
            "file": file.name,
            "thing": want,
            "name": thing.name,
            "score": score,
            "problems": problems,
            "box": list(thing.box),
            "position": thing.position and [round(v, 2) for v in thing.position],
            "truth": _truth(picture),
        }
        self.photos.append(photo)
        self.emit("photo", path=photo["path"], thing=want, score=score)
        what = "good" if score >= GOOD else ", ".join(problems) or "not good"
        self.say(f"Photo {n} of the {want}: {score:.2f}, {what}")
        return photo

    def _better(self, thing, problems, picture):
        """Moves a little so that the next photo comes out better."""
        robot = self.sim.robot
        if robot.tool is not None:
            self.step(0.5)
            return
        if "not centred" in problems or "cut off at the edge" in problems:
            turn = picture.direction((thing.box[0] + thing.box[2]) // 2)
            self._turn(turn)
        if "too small" in problems and thing.position:
            far = max(0.8, (thing.distance or 2.0) * 0.6)
            self.go_near(thing.position, far)
        elif "too close" in problems or "cut off at the edge" in problems:
            robot.drive(forward=-0.2)
            self.step(2.0)
            robot.stop()
        # Blurred or badly lit: hold still a moment.
        self.step(0.5)

    def _face(self, position):
        robot = self.sim.robot
        if robot.tool is not None or position is None:
            return
        (rx, ry, _), heading = robot.estimate or ((0.0, 0.0, 0.0), 0.0)
        aim = math.atan2(position[1] - ry, position[0] - rx)
        self._turn(math.remainder(aim - heading, 2 * math.pi))

    def _turn(self, angle):
        if abs(angle) < 0.03:
            return
        robot = self.sim.robot
        robot.drive(turn=math.copysign(0.5, angle))
        self.step(min(abs(angle) / 0.5, 6.0))
        robot.stop()
        self.step(0.3)

    # -- time

    def step(self, seconds):
        if not self.sim.step(seconds):
            raise _TimeUp()

    def wait(self, timeout):
        """Steps until the robot reached its goal: True, or False if it is
        blocked for 3 s or the time is up."""
        robot = self.sim.robot
        end = self.sim.time + timeout
        blocked = 0.0
        while self.sim.time < end:
            self.step(0.1)
            if robot.reached:
                return True
            blocked = blocked + 0.1 if robot.status == "blocked" else 0.0
            if blocked >= 3.0:
                return False
        return False

    # -- running

    def run(self, folder=None):
        """Plans the task, checks that the robot can do it, does it, and
        writes the folder: missions/<date>_<task>/ in the data folder unless
        `folder` is given. Returns a dict: ok, summary, found (whether the
        things were found), photos, folder, steps."""
        robot = self.sim.robot
        if folder:
            self.folder = Path(folder)
        if self.real:
            self.say("A real robot: keep the emergency stop at hand.")
        capabilities = self.capabilities()
        remembered = [t["name"] for t in self.memory.things]
        places = sorted(robot.places)
        self.steps, by = plan(self.task, self.ask, places, remembered, capabilities,
                              self.photos_wanted, self.say)
        self.by = self.by or by
        if not self.steps:
            summary = ("I do not know how to do that. Try such as: find and photograph "
                       "the crate, go to PLACE, find the person, return home.")
            self.steps = []
            return self._finish(False, summary)
        self.emit("plan", task=self.task, steps=self.steps, by=self.by)
        self.say("The plan: " + "; ".join(s["text"] for s in self.steps))
        if self.real and not may_drive(robot):
            self.emit("refused", reason=ONLY_LISTENS)
            return self._finish(False, f"Not done: {ONLY_LISTENS}.")
        if self.real and self.detector is None and self.make_detector is not None:
            names = sorted({s["args"]["thing"] for s in self.steps if "thing" in s["args"]})
            if names:
                self.detector = self.make_detector(names)
                capabilities["detector"] = self.detector is not None
        why = check_plan(self.steps, capabilities)
        if why:
            self.emit("refused", reason=why)
            return self._finish(False, f"Not done: {why}.")
        failed = None
        try:
            for index, step in enumerate(self.steps):
                if failed is not None and step["skill"] not in ("return_home", "report"):
                    self._state(index, "skipped", "not done, as a step before failed")
                    continue
                note = self._do(index, step)
                if note is not None:
                    failed = failed or note
                    if note == "the connection is gone":
                        for later in range(index + 1, len(self.steps)):
                            self._state(later, "skipped", "the connection is gone")
                        break
        finally:
            # Whatever happened, the robot stops.
            try:
                robot.stop()
            except robosim.RoboSimError:
                pass
        if failed:
            return self._finish(False, f"Not done: {failed}.")
        return self._finish(True, self.summary())

    def _do(self, index, step):
        """Does a step, once more if it fails and that may help. None if it
        worked, or else what went wrong."""
        skill, args = step["skill"], step["args"]
        tries = 2 if skill in _RETRY else 1
        note = ""
        for attempt in range(tries):
            self._state(index, "running", step["text"] if attempt == 0 else "trying again")
            try:
                result = _SKILL_FUNCTIONS[skill](self.sim, mission=self, **args)
                self._state(index, "done", self._done_note(skill, args, result))
                return None
            except SkillFailed as e:
                note = str(e)
            except _TimeUp:
                note = "the time is up"
                break
            except robosim.RoboSimError as e:
                note = robosim_ai._one_line(e)
                if getattr(self.sim, "_input", True) is None or "has quit" in note:
                    self._state(index, "failed", note)
                    return "the connection is gone"
            if attempt + 1 < tries:
                self.say(f"{step['text']}: {note}. Trying again.")
        self._state(index, "failed", note)
        return note

    def _done_note(self, skill, args, result):
        if skill == "find" and result is not None and result.position:
            x, y, _ = result.position
            return f"found a {result.name} at x {x:.1f}, y {y:.1f}"
        if skill == "photograph":
            good = sum(p["score"] >= GOOD for p in result)
            return f"{len(result)} photos, {good} good"
        if skill == "report":
            return str(result)
        return "done"

    def _state(self, index, state, note=""):
        self.emit("step", index=index, state=state, note=note)
        while len(self.results) <= index:
            self.results.append({"state": "waiting", "note": ""})
        self.results[index] = {"state": state, "note": note}
        if state in ("done", "failed", "skipped"):
            self.say(f"Step {index + 1} {state}: {note}")

    def summary(self):
        """What the mission did, in a sentence or two."""
        parts = []
        for want, thing in self.found.items():
            where = ""
            if thing.position:
                where = f" at x {thing.position[0]:.1f}, y {thing.position[1]:.1f}"
            parts.append(f"Found the {want}{where}.")
        if self.photos:
            good = sum(p["score"] >= GOOD for p in self.photos)
            parts.append(f"Took {len(self.photos)} photos, {good} good.")
        for step, result in zip(self.steps, self.results):
            if result["state"] == "failed":
                parts.append(f"{step['text']}: {result['note']}.")
        return " ".join(parts) or "Done."

    def _finish(self, ok, summary):
        self.memory.save(force=True)
        wall = time.monotonic() - self._start[0]
        robot_time = self.sim.time - self._start[1]
        self.folder.mkdir(parents=True, exist_ok=True)
        record = {
            "task": self.task,
            "by": self.by,
            "robot": str(self.robot_file or self.sim.robot.name),
            "scene": scene_key(self.scene, None, False) if not self.real else None,
            "steps": self.steps,
            "results": self.results,
            "ok": ok,
            "summary": summary,
            "photos": [{k: v for k, v in p.items() if k != "truth"} for p in self.photos],
        }
        write_atomic(self.folder / "plan.json", json.dumps(_clean(record), indent=1) + "\n")
        text = self.report_text(ok, summary, robot_time, wall)
        write_atomic(self.folder / "report.md", text)
        self.emit("report", path=self._relative(self.folder / "report.md"))
        self.emit("done", ok=ok, summary=summary)
        self.say(summary)
        return {
            "ok": ok,
            "summary": summary,
            "found": bool(self.found),
            "photos": self.photos,
            "evidence": self.evidence,
            "folder": str(self.folder),
            "steps": self.steps,
            "results": self.results,
            "seconds": robot_time,
        }

    def report_text(self, ok, summary, robot_time, wall):
        """The report, in Markdown."""
        robot = self.sim.robot
        when = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
        lines = [f"# Mission: {self.task}", ""]
        lines.append(f"- **When:** {when}")
        lines.append(f"- **Robot:** {self.robot_file or robot.name}"
                     + (" (real)" if self.real else ""))
        if self.scene and not self.real:
            lines.append(f"- **Scene:** {scene_key(self.scene)}")
        made = {"ai": "an AI", "built-in": "a plan known by heart"}.get(self.by, "nobody")
        lines.append(f"- **Planned by:** {made}")
        lines.append(f"- **Result:** {'done' if ok else 'not done'}. {summary}")
        lines.append(f"- **Time taken:** {robot_time:.0f} s of robot time, "
                     f"{wall:.0f} s on the clock")
        lines += ["", "## The plan", ""]
        if not self.steps:
            lines.append("No plan.")
        for n, step in enumerate(self.steps):
            result = self.results[n] if n < len(self.results) else {"state": "not started"}
            note = result.get("note") or ""
            state = result["state"]
            lines.append(f"{n + 1}. {step['text']}: **{state}**" + (f", {note}" if note
                                                                      and note != step["text"]
                                                                      else ""))
        lines += ["", "## Photos", ""]
        if not self.photos:
            lines.append("None.")
        for p in self.photos:
            what = "good" if p["score"] >= GOOD else ", ".join(p["problems"]) or "not good"
            lines.append(f"![{p['thing']}]({p['file']})")
            lines.append("")
            lines.append(f"{p['file']}: a {p['name']}, quality {p['score']:.2f} ({what})")
            lines.append("")
        lines += ["## Where things were seen", ""]
        seen = list(self.seen.values())
        if seen:
            lines += ["| Thing | x | y | z | Times seen |", "| --- | --- | --- | --- | --- |"]
            for t in sorted(seen, key=lambda t: t["name"]):
                lines.append(f"| {t['name']} | {t['x']:.2f} | {t['y']:.2f} | {t['z']:.2f} "
                             f"| {t['count']} |")
        else:
            lines.append("Nothing was recognized.")
        if self.notes:
            lines += ["", "## Notes", ""] + [f"- {n}" for n in self.notes]
        return "\n".join(lines) + "\n"

    def _relative(self, file):
        try:
            return Path(file).resolve().relative_to(self.data.resolve()).as_posix()
        except ValueError:
            return Path(file).as_posix()


_SKILL_FUNCTIONS = {
    "find": find,
    "approach": approach,
    "photograph": photograph,
    "go_to": go_to,
    "return_home": return_home,
    "report": report,
}


def _truth(picture):
    """What the simulation says is in a picture: names, their boxes, and the
    names of the colours that the boxes show, such as ["brown", "orange"]."""
    truth = []
    for name, area, _ in getattr(picture, "_named", []):
        rgb = _box_colour(picture, [int(v) for v in area])
        colours = sorted(colour_names(rgb)) if rgb is not None else []
        truth.append([name, list(area), colours])
    return truth


def slug(text, most=40):
    """A short file name from a text: "find the Red crate!" -> find-the-red-crate."""
    words = re.sub(r"[^a-z0-9]+", "-", str(text).lower()).strip("-")
    return (words[:most].rstrip("-")) or "mission"


def asker(provider, model=None, base_url=None, effort="low"):
    """A function(system, prompt) that asks an AI service, for Mission."""
    robosim_ai._provider(provider)

    def ask(system, prompt):
        return robosim_ai._ask(system, prompt, provider, model, base_url, effort,
                               json_mode=True)

    return ask


def run(sim, task, *, provider=None, model=None, base_url=None, effort="low", **options):
    """Does a mission with a robot: plans it (with an AI if `provider` is
    given), does it, and writes its folder. Returns what Mission.run does.
    `options` go to Mission."""
    ask = asker(provider, model, base_url, effort) if provider else None
    if sim.robot.real and options.get("detector") is None:
        options.setdefault(
            "make_detector", lambda names: real_detector(names, provider, base_url)
        )
    return Mission(sim, task, ask=ask, **options).run()


def real_detector(names, provider=None, base_url=None):
    """What recognizes things on a real robot: an AI that sees pictures, as
    robosim_ai.Finder, if `provider` is given; or else a model from Hugging
    Face that finds what is named, if transformers is there; or else YOLO, if
    Ultralytics is there; or else None."""
    if provider:
        try:
            return robosim_ai.Finder(list(names), provider=provider, base_url=base_url)
        except ValueError:
            pass
    if names and importlib.util.find_spec("transformers") is not None:
        try:
            return robosim.HuggingFace(HF_FINDER, things=list(names))
        except Exception:  # noqa: BLE001 - not downloaded and offline, or no torch
            pass
    try:
        return robosim.Yolo()
    except Exception:  # noqa: BLE001 - no Ultralytics, or its model did not load
        return None


# ---------------------------------------------------------------- tests


def scene_things(text):
    """The named things in a scene file's text: (name, colour of 0 to 255
    or None). Reads only the lines it needs, so no TOML package is needed."""
    things, current = [], None
    for raw in str(text).splitlines():
        line = raw.split("#", 1)[0].strip()
        if line.startswith("["):
            if current and current.get("name"):
                things.append((current["name"], current.get("color")))
            # Places and zones have names too, but are no things.
            kind = line.strip("[] ")
            current = {} if line.startswith("[[") and kind not in ("place", "zone") else None
            continue
        if current is None or "=" not in line:
            continue
        key, value = (s.strip() for s in line.split("=", 1))
        if key == "name":
            found = re.match(r'"([^"]*)"|\'([^\']*)\'', value)
            if found:
                current["name"] = found.group(1) if found.group(1) is not None else found.group(2)
        elif key in ("color", "colour"):
            numbers = re.findall(r"[-+]?\d*\.?\d+", value)
            if len(numbers) >= 3:
                rgb = [float(v) for v in numbers[:3]]
                if max(rgb) <= 1.0:
                    rgb = [v * 255 for v in rgb]
                current["color"] = tuple(rgb)
    if current and current.get("name"):
        things.append((current["name"], current.get("color")))
    return things


def in_scene(thing, scene):
    """Whether a thing, such as "red crate", is in a scene, from its file:
    True, False, or None if the file cannot be read."""
    text = robosim_ai._data_file("scenes", str(scene)) if scene else None
    if text is None and scene and "\n" in str(scene):
        text = str(scene)
    if text is None:
        return None
    return any(
        name_matches(name, thing) and colour_matches(colour, thing)
        for name, colour in scene_things(text)
    )


def _first_thing(steps):
    """The first thing that a plan's steps name, or None."""
    return next((s["args"]["thing"] for s in steps or [] if "thing" in s["args"]), None)


def _overlap(a, b):
    """The part of the smaller of two boxes that they share."""
    left, top = max(a[0], b[0]), max(a[1], b[1])
    right, bottom = min(a[2], b[2]), min(a[3], b[3])
    if right <= left or bottom <= top:
        return 0.0
    small = min((a[2] - a[0]) * (a[3] - a[1]), (b[2] - b[0]) * (b[3] - b[1]))
    return (right - left) * (bottom - top) / small if small > 0 else 0.0


def _truly(box, truth, thing):
    """Whether a box shows the thing, by what the simulation says is where:
    the right name, and the right colour if the thing names one, so that a
    brown crate is not a "red crate"."""
    wanted = _colours_in(_phrase(thing))
    for entry in truth:
        name, area = entry[0], entry[1]
        if not name_matches(name, thing) or _overlap(box, area) < 0.5:
            continue
        # A truth without colours leaves them aside.
        colours = entry[2] if len(entry) > 2 else None
        if colours is not None and not all(c in colours for c in wanted):
            continue
        return True
    return False


def judge(thing, result, exists):
    """How a mission test went: found, wrong, not found, rightly not found;
    and a note."""
    shown = [(p["box"], p["truth"]) for p in result.get("photos", [])]
    if not shown and thing in result.get("evidence", {}):
        e = result["evidence"][thing]
        shown = [(e["box"], e["truth"])]
    if shown:
        right = exists is not False and any(_truly(b, t, thing) for b, t in shown)
        if right:
            return "found", f"{len(shown)} pictures, the {thing} in them"
        if exists is False:
            return "wrong", f"the scene has no {thing}, but it showed something"
        return "wrong", f"what it showed is not the {thing}"
    if exists is True:
        return "not found", f"the {thing} is in the scene"
    if exists is False:
        return "rightly not found", f"the scene has no {thing}"
    return "not found", "whether the scene has it could not be told"


def judge_places(result):
    """How a test of a mission with no thing to find went, such as "go to
    Charger": found if it got to every place of the plan, or else not
    found; and a note."""
    results = result.get("results", [])
    places, missed = [], []
    for index, step in enumerate(result.get("steps", [])):
        if step["skill"] == "go_to":
            where = str(step["args"].get("place"))
        elif step["skill"] == "return_home":
            where = "the start"
        else:
            continue
        places.append(where)
        done = index < len(results) and results[index]["state"] == "done"
        if not done:
            missed.append(where)
    if missed:
        return "not found", "it did not get to " + ", ".join(missed)
    if places:
        return "found", "it got to " + ", ".join(places)
    if result.get("ok"):
        return "found", "it did what the plan said"
    return "not found", result.get("summary") or "it did not do the plan"


def run_tests(task, seeds, robot="amr", scene="warehouse", *, provider=None, model=None,
              base_url=None, effort="low", photos=3, data=None, emit=emit, say=_say,
              simulation=None):
    """Runs a mission once for each seed, 1 to `seeds`, each in a fresh
    simulation, judges each run, and writes missions/tests/<date>_<task>.md.
    Returns the counts. `simulation(seed)` makes the simulation; for tests."""
    data = Path(data or Path.cwd())
    stamp = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    name = f"{stamp}_{slug(task)}"
    folder = data / "missions" / "tests" / name
    thing = _first_thing(builtin_plan(task)) or _phrase(task)
    exists = in_scene(thing, scene)
    if simulation is None:
        # Each run in a simulation of its own, not in the app's: robo-serve, or
        # the app's --serve when ROBO_SIM names the app, with this data folder.
        os.environ.pop("ROBO_SIM_APP", None)

        def simulation(seed):
            return robosim.Simulation(robot, scene, seed=seed, time_limit=600, data=data)

    ask = asker(provider, model, base_url, effort) if provider else None
    counts = {"found": 0, "wrong": 0, "not found": 0, "rightly not found": 0, "error": 0}
    rows = []
    # Whether a run was judged by a thing to find, or by the places it got to.
    by_things = by_places = False
    for seed in range(1, int(seeds) + 1):
        start = time.monotonic()
        say(f"Test {seed} of {seeds}: {task}")
        try:
            with simulation(seed) as sim:
                result = Mission(
                    sim, task, robot_file=robot, scene=scene, ask=ask, photos=photos,
                    memory=False, data=data, emit=quiet, say=say,
                ).run(folder / f"seed-{seed}")
            named = _first_thing(result["steps"])
            if result["steps"] and named is None:
                # Such as "go to Charger": judged by whether it got there.
                by_places = True
                outcome, note = judge_places(result)
            else:
                by_things = True
                # An AI's plan may name the thing otherwise.
                named = named or thing
                if named != thing:
                    thing, exists = named, in_scene(named, scene)
                outcome, note = judge(thing, result, exists)
        except Exception as e:  # noqa: BLE001 - a run that breaks is counted
            outcome, note = "error", robosim_ai._one_line(e)
        seconds = time.monotonic() - start
        counts[outcome] += 1
        rows.append((seed, outcome, seconds, note))
        emit("test", seed=seed, outcome=outcome, seconds=round(seconds, 1), note=note)
        say(f"Test {seed}: {outcome} ({note})")
    path = data / "missions" / "tests" / f"{name}.md"
    lines = [f"# Mission test: {task}", ""]
    lines.append(f"- **Robot:** {robot}")
    lines.append(f"- **Scene:** {scene_key(scene)}")
    if by_things or not by_places:
        told = {True: "yes", False: "no", None: "could not be told"}[exists]
        lines.append(f"- **Is the {thing} in the scene:** {told}")
    if by_places:
        lines.append("- **Plans without a thing to find:** found means it got to the places")
    lines.append(f"- **Runs:** {len(rows)}: " + ", ".join(
        f"{v} {k}" for k, v in counts.items() if v))
    lines += ["", "| Seed | Outcome | Seconds | Note |", "| --- | --- | --- | --- |"]
    for seed, outcome, seconds, note in rows:
        lines.append(f"| [{seed}]({name}/seed-{seed}/report.md) | {outcome} | "
                     f"{seconds:.0f} | {note} |")
    write_atomic(path, "\n".join(lines) + "\n")
    relative = path.relative_to(data).as_posix()
    emit("tested", runs=len(rows), found=counts["found"], wrong=counts["wrong"],
         not_found=counts["not found"], rightly_not_found=counts["rightly not found"],
         errors=counts["error"], path=relative)
    say(f"Wrote {relative}")
    return counts


# ---------------------------------------------------------------- the command


class _Events:
    """Prints event lines, and notes whether "done" was one."""

    def __init__(self):
        self.done = False

    def __call__(self, kind, **values):
        self.done = self.done or kind == "done"
        emit(kind, **values)


def _use_app_keys():
    """The keys saved in the app's AI settings, when this file is in the
    app's data folder, for services whose key is not in the environment.
    They are never printed."""
    here = Path(__file__).resolve().parent
    if here.name != "modules" or here.parent.name != "programs":
        return
    try:
        import robosim_mcp

        _, keys = robosim_mcp.ai_choice(here)
    except Exception:  # noqa: BLE001 - without them, the environment's keys count
        return
    for name, key in keys.items():
        if name and key and not os.environ.get(name):
            os.environ[name] = key


def _main(argv=None):
    parser = argparse.ArgumentParser(
        prog="python -m robosim_missions",
        description=(
            "Does a mission from a task in plain words: plans it, with an AI service "
            "or by heart, does it, and writes a report with photos."
        ),
        epilog='Known by heart: "find and photograph THING", "photograph THING", '
        '"find THING", "go to PLACE", "return home"; add "and come back" to come back.',
    )
    what = parser.add_mutually_exclusive_group(required=True)
    what.add_argument("--mission", metavar="TASK", help="do this mission")
    what.add_argument("--test", metavar="TASK",
                      help="test a mission: run it once for each seed, and judge each run")
    what.add_argument("--skills", action="store_true",
                      help="print the skills as JSON, on one line")
    parser.add_argument("--seeds", type=int, default=3, help="with --test: how many runs")
    parser.add_argument("--provider", choices=list(robosim_ai.PROVIDERS),
                        help="the AI service that plans; without it, plans known by heart")
    parser.add_argument("--model", help="the AI service's model")
    parser.add_argument("--base-url", help="another address for the service")
    parser.add_argument("--effort", default="low", help="how hard Claude thinks")
    parser.add_argument("--robot", default="amr", help="the robot file or name")
    parser.add_argument("--scene", default="warehouse", help="the scene")
    parser.add_argument("--seed", type=int, help="the simulation's seed")
    parser.add_argument("--real", metavar="ADDRESS", nargs="?", const=None, default=False,
                        help="drive the real robot")
    parser.add_argument("--speed", type=float, help="with --real: of its speed limits")
    parser.add_argument("--time-limit", type=float, help="in seconds")
    parser.add_argument("--photos", type=int, default=3,
                        help="how many photos unless the task says (1 to 8)")
    parser.add_argument("--no-memory", action="store_true",
                        help="do not use or change memory.json")
    args = parser.parse_args(argv)
    if args.skills:
        print(json.dumps(skills()))
        return
    args.photos = max(1, min(args.photos, 8))
    if args.provider:
        _use_app_keys()
    events = _Events()
    try:
        if args.test:
            run_tests(args.test, max(1, args.seeds), args.robot, args.scene,
                      provider=args.provider, model=args.model, base_url=args.base_url,
                      effort=args.effort, photos=args.photos, emit=events)
            return
        _mission_main(args, events)
    except Exception as e:  # noqa: BLE001 - the app must always hear that it ended
        if args.mission and not events.done:
            events("done", ok=False, summary=f"Stopped: {robosim_ai._one_line(e)}")
        expected = (OSError, RuntimeError, ValueError, robosim.RoboSimError)
        if not isinstance(e, expected):
            # Not a mistake that this file expects: the whole story, for a bug report.
            traceback.print_exc()
        sys.exit(f"robosim_missions: {robosim_ai._one_line(e)}")


def _mission_main(args, events):
    """Runs the mission as a robosim program, as robosim.main does for any:
    in the app's view when the app started it."""
    argv = [sys.argv[0], "--robot", args.robot, "--scene", args.scene]
    if args.real is not False:
        argv += ["--real", args.real or ""]
    if args.speed is not None:
        argv += ["--speed", str(args.speed)]
    if args.seed is not None:
        argv += ["--seed", str(args.seed)]
    if args.time_limit is not None:
        argv += ["--time-limit", str(args.time_limit)]
    sys.argv = argv

    def task(sim):
        """Does a mission."""
        print(f"Mission: {args.mission}", flush=True)
        result = run(
            sim,
            args.mission,
            provider=args.provider,
            model=args.model,
            base_url=args.base_url,
            effort=args.effort,
            robot_file=args.robot,
            scene=args.scene,
            photos=args.photos,
            memory=not args.no_memory,
            emit=events,
        )
        return result["ok"]

    ok = robosim.main(task, robot=args.robot, scene=args.scene)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    _main()
