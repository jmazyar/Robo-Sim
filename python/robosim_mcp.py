"""Lets AI chat apps see and drive the robot in Robo-Sim, over the Model
Context Protocol (MCP).

Cursor, VS Code, Windsurf and other chat apps that speak MCP start this file
and talk to it on its standard input and output. It passes what the chat asks
on to the running Robo-Sim app, which listens once "Let AI chats use
Robo-Sim" is on in its AI settings.

    python robosim_mcp.py                       serve a chat app
    python robosim_mcp.py --setup cursor        the settings for Cursor
    python robosim_mcp.py --setup vscode        ... for VS Code
    python robosim_mcp.py --setup windsurf      ... for Windsurf
    python robosim_mcp.py --setup generic       ... for other chat apps
    python robosim_mcp.py --check               try to reach the app
    python robosim_mcp.py --app 127.0.0.1:47447 another address of the app
    python robosim_mcp.py --setup cursor --json the settings only, on one line

Through the app, a chat drives the real robots connected there too, once
"Let chat apps drive the real robots" is on in its AI settings: only those let
drive, at their safe speed. Or the server connects to a real robot straight,
as `python program.py --real` does, at 0.2 of the robot's speed limits unless
--speed says otherwise:

    python robosim_mcp.py --real tcp/192.168.1.20:7447 --robot unitree_go2
    python robosim_mcp.py --setup vscode --real tcp/192.168.1.20:7447 --robot unitree_go2

A connected chat has full control: it drives the robot, and runs Python code
on this computer. On a real robot, it moves the real robot. Keep the
emergency stop at hand, and turn the switch off when done.

Needs only Python's standard library, and robosim.py beside this file.
"""

import argparse
import base64
import contextlib
import ctypes
import io
import json
import math
import os
import sys
import threading
import time
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import robosim  # noqa: E402

NAME = "robo-sim"
VERSION = "0.0.1"
#: Where the app listens when "Let AI chats use Robo-Sim" is on.
DEFAULT_APP = "127.0.0.1:47447"
#: The file in the app's data folder that holds the secret that the app asks
#: chat apps for first: written anew each time "Let AI chats use Robo-Sim" is
#: turned on, readable only by the user.
CHAT_TOKEN = "chat-token"
NO_TOKEN = (
    "the app's chat token was not found: start this file from the app's data "
    "folder (programs/modules), as the settings that the app copies do, or set "
    "ROBO_SIM_DATA to the app's data folder"
)

#: Protocol versions with per-request metadata, newest first.
MODERN_VERSIONS = ["2026-07-28"]
#: Protocol versions with the `initialize` handshake, newest first.
LEGACY_VERSIONS = ["2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05"]
_META = "io.modelcontextprotocol/"

HOW_TO_TURN_ON = "Start Robo-Sim and turn on AI settings → Let AI chats use Robo-Sim."

_MOST_DRIVE = 30.0
_MOST_PYTHON = 600.0
#: How long go_to and run_python wait unless told: less than the minute after
#: which many chat apps give up on a tool.
_WAIT = 40.0
#: Real seconds between two reports of progress.
_PROGRESS_EVERY = 1.0
_MOST_OUTPUT = 20000

INSTRUCTIONS = """This server controls the robot in the Robo-Sim app: a simulated robot, or a
real one that the app is connected to. Distances are in metres, angles in
radians unless a parameter says degrees, times in seconds. x points forward, y
to the left, z up; positions are on the scene's map. Start with robot_state.
Look before you drive: laser_scan, camera_picture, places. Prefer go_to, which
plans a way around obstacles, to drive, which does not avoid them. Arms use
move_tool, grip, use_tool and move_joints. When robot_state says real: true, every
command moves a real robot: go slowly and stop when unsure."""
INSTRUCTIONS = " ".join(INSTRUCTIONS.split())

#: The tools that move the robot or run code.
_MOVING = (
    "drive go_to stop move_tool grip use_tool move_joints say step graphs run_python "
    "run_mission"
).split()
_REAL_NOTE = "When robot_state says real: true, this moves the real robot."


class ToolError(Exception):
    """A tool could not do what was asked: told to the chat as isError."""


class _TimeUp(BaseException):
    """Ends code of run_python that ran too long."""


# ---------------------------------------------------------------------------
# The tools


def _schema(properties=None, required=()):
    schema = {"type": "object", "properties": properties or {}}
    if required:
        schema["required"] = list(required)
    if not properties:
        schema["additionalProperties"] = False
    return schema


def _number(description, **limits):
    return {"type": "number", "description": description, **limits}


_LOOKS = {"readOnlyHint": True, "destructiveHint": False, "openWorldHint": False}
_MOVES = {"readOnlyHint": False, "destructiveHint": False, "openWorldHint": True}
_ANY = {"readOnlyHint": False, "destructiveHint": True, "openWorldHint": True}

TOOLS = [
    {
        "name": "robot_state",
        "title": "Robot state",
        "description": (
            "What the robot is doing now: its name and kind (mobile robot or arm), whether "
            "it is real, its position (x, y, z in metres) and heading (radians and degrees), "
            "speed, status (idle, moving, reached, blocked, driving...), why it is blocked, "
            "whether it touches something, battery if known, an arm's tool position and "
            "joint angles, its sensors by kind and name, and the time. Call this first, and "
            "after every move."
        ),
        "inputSchema": _schema(),
        "annotations": _LOOKS,
    },
    {
        "name": "laser_scan",
        "title": "Laser scan",
        "description": (
            "How far the nearest obstacle is around the robot, from its laser scanner and "
            "range sensors: the nearest distance in each of 8 or 16 sectors, starting "
            "straight ahead and going counterclockwise (to the left). 'inf' means nothing "
            "within reach. Set raw to get every ray's range and angle as well."
        ),
        "inputSchema": _schema(
            {
                "sectors": {
                    "type": "integer",
                    "enum": [8, 16],
                    "default": 8,
                    "description": "how many sectors around the robot",
                },
                "raw": {
                    "type": "boolean",
                    "default": False,
                    "description": "also give every ray: angle in radians and range in m",
                },
                "lidar": {
                    "type": "string",
                    "description": "which laser scanner, by name, for a robot with several "
                    "(robot_state lists its sensors); the first without one",
                },
            }
        ),
        "annotations": _LOOKS,
    },
    {
        "name": "camera_picture",
        "title": "Camera picture",
        "description": (
            "Takes a picture with the robot's camera and returns it as a PNG image, with "
            "the things recognized in it as text: name, distance, direction (degrees, left "
            "is positive) and position on the map, nearest first. Use a thing's position "
            "with go_to to drive to it. Recognizing things works in a simulation; on a real "
            "robot only the picture comes back."
        ),
        "inputSchema": _schema(
            {
                "name": {
                    "type": "string",
                    "description": "only list things whose name contains this, such as crate",
                },
                "camera": {
                    "type": "string",
                    "description": "which camera, by name, for a robot with several "
                    "(robot_state lists its sensors); the first without one",
                },
            }
        ),
        "annotations": _LOOKS,
    },
    {
        "name": "places",
        "title": "Named places",
        "description": (
            "The scene's named places, such as 'Kitchen' or 'Dock', with their x, y, z in "
            "metres and the heading to face there in degrees. go_to takes these names."
        ),
        "inputSchema": _schema(),
        "annotations": _LOOKS,
    },
    {
        "name": "drive",
        "title": "Drive",
        "description": (
            "Drives the robot at a speed for some seconds, then stops it. Does NOT avoid "
            "obstacles: check laser_scan first, and prefer go_to for longer ways. forward "
            "and left are m/s (left moves sideways, for robots that can, such as legged "
            "robots), up is m/s for drones, turn is rad/s (positive turns left). seconds is "
            "at most 30. In a simulation, the simulated time passes; on a real robot it "
            "waits in real time. Returns where the robot ended up and whether it bumped "
            "into something. Not for arms."
        ),
        "inputSchema": _schema(
            {
                "forward": _number("m/s forward, negative backward", default=0),
                "left": _number("m/s sideways to the left, negative to the right", default=0),
                "turn": _number("rad/s, positive turns left", default=0),
                "up": _number("m/s up, for drones", default=0),
                "seconds": _number("how long, at most 30", default=1, minimum=0, maximum=30),
            }
        ),
        "annotations": _MOVES,
    },
    {
        "name": "go_to",
        "title": "Go to",
        "description": (
            "Goes to a named place (see places) or to x, y on the map, planning a way around "
            "obstacles, and waits until it is reached, blocked, or the timeout passes. "
            "Returns the result (reached, blocked or timeout), the reason, and where the "
            "robot is. heading_degrees is the way to face at the end. An arm moves its tool "
            "there instead. On timeout the robot is stopped. Many chat apps give up on a "
            "tool after about a minute, so keep timeout below that; if the robot is not "
            "there yet, call go_to again."
        ),
        "inputSchema": _schema(
            {
                "place": {"type": "string", "description": "a place name; or give x and y"},
                "x": _number("metres on the map"),
                "y": _number("metres on the map"),
                "z": _number("metres: a drone's flight height, or an arm's tool height"),
                "heading_degrees": _number("the way to face at the end; leave out for any"),
                "timeout": _number(
                    "seconds to wait, at most 600", default=_WAIT, minimum=0, maximum=600
                ),
            }
        ),
        "annotations": _MOVES,
    },
    {
        "name": "stop",
        "title": "Stop",
        "description": "Stops the robot at once: ends driving, going somewhere and arm moves.",
        "inputSchema": _schema(),
        "annotations": {"readOnlyHint": False, "destructiveHint": False, "idempotentHint": True},
    },
    {
        "name": "move_tool",
        "title": "Move an arm's tool",
        "description": (
            "Moves an arm's tool to x, y, z in metres from the arm's base, around obstacles, "
            "and waits until it is there or blocked. down: the tool points straight down. "
            "straight: along a straight line. Only for arms."
        ),
        "inputSchema": _schema(
            {
                "x": _number("metres from the arm's base, forward"),
                "y": _number("metres from the arm's base, to the left"),
                "z": _number("metres from the arm's base, up"),
                "down": {"type": "boolean", "default": True},
                "straight": {"type": "boolean", "default": False},
                "timeout": _number("seconds to wait, at most 120", default=30, maximum=120),
            },
            ["x", "y", "z"],
        ),
        "annotations": _MOVES,
    },
    {
        "name": "grip",
        "title": "Grip",
        "description": (
            "Closes an arm's gripper (close: true), which takes what is at the tool point, "
            "or opens it (close: false), and waits until done. Only for arms."
        ),
        "inputSchema": _schema({"close": {"type": "boolean", "default": True}}),
        "annotations": _MOVES,
    },
    {
        "name": "use_tool",
        "title": "Use tool",
        "description": (
            "Fits an arm with another of its tools, by name, such as suction, magnet or pen "
            "(robot_state lists them under tools), and waits until done. grip then turns it "
            "on (close: true) and off. Only for simulated arms."
        ),
        "inputSchema": _schema({"name": {"type": "string"}}, ["name"]),
        "annotations": _MOVES,
    },
    {
        "name": "move_joints",
        "title": "Move joints",
        "description": (
            "Moves an arm's joints to these angles in radians, by joint name (see "
            "robot_state for the names), over some seconds. Does not avoid obstacles, so "
            "only in a simulation: real arms move with move_tool."
        ),
        "inputSchema": _schema(
            {
                "positions": {
                    "type": "object",
                    "additionalProperties": {"type": "number"},
                    "description": 'joint name to radians, such as {"joint_1": 0.5}',
                },
                "seconds": _number("how long the move takes", default=2, minimum=0, maximum=60),
            },
            ["positions"],
        ),
        "annotations": _MOVES,
    },
    {
        "name": "say",
        "title": "Say",
        "description": (
            "Says a text out loud: with the robot's speaker if it has one, or else with the "
            "computer's voice."
        ),
        "inputSchema": _schema({"text": {"type": "string"}}, ["text"]),
        "annotations": _MOVES,
    },
    {
        "name": "step",
        "title": "Let time pass",
        "description": (
            "Lets time pass without new commands, so that the robot keeps doing what it "
            "was told: in a simulation the simulated time, on a real robot real time. At "
            "most 300 seconds."
        ),
        "inputSchema": _schema(
            {"seconds": _number("how long", default=1, minimum=0, maximum=300)}
        ),
        "annotations": _MOVES,
    },
    {
        "name": "reset",
        "title": "Reset the simulation",
        "description": (
            "Starts the simulation again from the beginning, optionally with another seed. "
            "Only in a simulation."
        ),
        "inputSchema": _schema({"seed": {"type": "integer"}}),
        "annotations": _ANY,
    },
    {
        "name": "graphs",
        "title": "Graphs",
        "description": (
            "Draws numbers in the app's Graphs window under 'From the program', and returns "
            "the latest value of everything plotted through this connection, also by "
            "run_python with robot.plot(...). Give values to plot, or none to only read."
        ),
        "inputSchema": _schema(
            {
                "values": {
                    "type": "object",
                    "additionalProperties": {"type": "number"},
                    "description": 'name to number, such as {"speed": 0.4}; up to 12 names',
                }
            }
        ),
        "annotations": _MOVES,
    },
    {
        "name": "run_python",
        "title": "Run Python",
        "description": (
            "FULL CONTROL: runs Python code on the user's computer, with `sim` (the "
            "robosim connection), `robot` (sim.robot) and `robosim` in scope, for up to "
            "`seconds` (default 40, at most 600; many chat apps give up on a tool after "
            "about a minute, so split long work into several calls). Returns what it "
            "printed, and the "
            "exception with its traceback if it failed. On a real robot, it drives the "
            "real robot. Variables stay for the next call. Time passes only in "
            "sim.step(seconds); loop with it, e.g. `robot.navigate_to(1, 2)` then "
            "`while robot.status not in ('reached', 'blocked'): sim.step(0.2)`. The API: "
            "robot.position, heading, status, reason, lidar().nearest(direction, width), "
            "see(), go_to(name or thing), navigate_to(x, y), drive(forward, left, up, "
            "turn), stop(), move_tool(x, y, z), grip(close), places, plot(name, value), "
            "say(text); robosim.find(sim, 'crate')."
        ),
        "inputSchema": _schema(
            {
                "code": {"type": "string", "description": "Python code"},
                "seconds": _number(
                    "time limit, at most 600", default=_WAIT, minimum=1, maximum=600
                ),
            },
            ["code"],
        ),
        "annotations": _ANY,
    },
    {
        "name": "run_mission",
        "title": "Run a mission",
        "description": (
            "Does a mission from a task in plain words with robosim_missions, such as "
            "'find and photograph the red crate', 'go to Charger and come back' or 'find "
            "the person': plans the steps, does them, takes checked photos, and writes a "
            "report with them in the data folder's missions/. Returns what happened and "
            "where the report is. Plans are made by heart, without an AI. A mission can "
            "take minutes: `seconds` (default 300, at most 600) ends it sooner."
        ),
        "inputSchema": _schema(
            {
                "task": {"type": "string", "description": "the mission, in plain words"},
                "seconds": _number(
                    "time limit, at most 600", default=300, minimum=1, maximum=600
                ),
            },
            ["task"],
        ),
        "annotations": _MOVES,
    },
    {
        "name": "write_program",
        "title": "Write a robot program",
        "description": (
            "Asks an AI model to write a complete Python robot program for a task in plain "
            "words, with robosim_ai.write_program, and returns its code WITHOUT running it. "
            "The user can save it and run it in the app, or you can run it with run_python. "
            "It uses the AI chosen in the app's AI settings, with its saved key, or the "
            "environment variables ROBO_SIM_AI_PROVIDER (a name in robosim_ai.PROVIDERS), "
            "ROBO_SIM_AI_MODEL and ROBO_SIM_AI_BASE_URL; Claude by default."
        ),
        "inputSchema": _schema(
            {
                "task": {"type": "string", "description": "what the robot should do"},
                "robot": {"type": "string", "description": "the robot; the app's by default"},
                "scene": {"type": "string", "description": "the scene", "default": "warehouse"},
            },
            ["task"],
        ),
        "annotations": {"readOnlyHint": True, "openWorldHint": True},
    },
]

_TOOL_NAMES = [t["name"] for t in TOOLS]
_SECTOR_NAMES = {
    8: ["front", "front-left", "left", "back-left", "back", "back-right", "right", "front-right"]
}


def _float(args, key, default=None, lo=None, hi=None):
    """A number argument, clamped to lo..hi."""
    value = args.get(key, default)
    if value is None:
        return None
    try:
        value = float(value)
    except (TypeError, ValueError):
        raise ToolError(f"{key} must be a number, not {value!r}") from None
    if not math.isfinite(value):
        raise ToolError(f"{key} must be a finite number")
    if lo is not None:
        value = max(lo, value)
    if hi is not None:
        value = min(hi, value)
    return value


def _round(value, digits=3):
    if isinstance(value, float):
        if math.isinf(value):
            return "inf"
        if math.isnan(value):
            return "nan"
        return round(value, digits)
    if isinstance(value, (list, tuple)):
        return [_round(v, digits) for v in value]
    if isinstance(value, dict):
        return {k: _round(v, digits) for k, v in value.items()}
    return value


def _text(value):
    """Text for the chat: JSON for data."""
    if isinstance(value, str):
        return value
    return json.dumps(_round(value), ensure_ascii=False)


#: What the app says of a real robot that it does not hear now.
_NOT_HEARD = "is not heard"


def _only_simulated(sim):
    """Refuses plainly, on the app's real robots, what only a simulation does,
    such as a reset, also from run_python."""

    def refusing(what):
        def refused(*_args, **_kwargs):
            raise robosim.RoboSimError(f"A real robot cannot be {what}: only a simulation.")

        return refused

    sim.reset = refusing("reset")
    sim.set_faults = refusing("given sensor faults")
    sim.carry = refusing("carried away")


def _is_lost(error):
    """Whether an error means that the connection to the app is gone."""
    if isinstance(error, (OSError, EOFError)):
        return True
    text = str(error)
    return isinstance(error, robosim.RoboSimError) and (
        "has quit" in text or "connection is closed" in text or "did not answer" in text
    )


class Server:
    """Answers MCP messages with the robot of the Robo-Sim app, or with a
    real robot.

    connect  makes the connection, a robosim.Simulation or something like it.
             Called on the first tool call and after the connection was lost.
    app      where the app listens, HOST:PORT
    real     the real robot's address, as for robosim.Connection ("" to look
             on the local network), to drive it straight instead of through
             the app; with `robot`, `scene`, `speed`, `program` and `confirm`
             as there
    """

    def __init__(
        self,
        connect=None,
        app=None,
        real=None,
        robot=None,
        scene="",
        speed=0.2,
        program=None,
        confirm=False,
    ):
        self.app = app or os.environ.get("ROBO_SIM_APP") or DEFAULT_APP
        self.real = real
        self.robot = robot
        self.scene = scene or ""
        self.speed = speed
        self.program = program
        self.confirm = confirm
        if real is not None and not robot:
            raise ValueError("a real robot needs --robot: its name or robot file")
        if connect is None:
            connect = self._connect_to_app if real is None else self._connect_to_robot
        self._connect_with = connect
        if real is None:
            self.target = f"Robo-Sim at {self.app}"
        else:
            self.target = f"the real robot {robot} at {real or 'the local network'}"
        self.sim = None
        self.legacy_version = None
        self.plotted = {}
        self.scope = {}
        #: Sends a message to the chat, such as progress: set by serve.
        self.notify = None
        self._progress_token = None
        self._progress_last = (0.0, -1.0)

    # -- The connection to the app

    def _connect_to_app(self):
        # With ROBO_SIM_APP, Simulation talks to the app's robot, whatever its
        # name; the app keeps the robot and scene that it shows. It shows the
        # app's chat token first, as ROBO_SIM_TOKEN: the app answers nothing
        # else. Read anew each time, as the app writes a new one.
        token = chat_token()
        if token is None:
            # `connection` says where it could not reach, and what to check.
            raise RuntimeError(NO_TOKEN)
        before = {k: os.environ.get(k) for k in ("ROBO_SIM_APP", "ROBO_SIM_TOKEN")}
        os.environ["ROBO_SIM_APP"] = self.app
        os.environ["ROBO_SIM_TOKEN"] = token
        try:
            sim = robosim.Simulation(answer_timeout=60)
        finally:
            for key, value in before.items():
                if value is None:
                    del os.environ[key]
                else:
                    os.environ[key] = value
        if sim.robot.real:
            _only_simulated(sim)
        return sim

    def _connect_to_robot(self):
        # Without ROBO_SIM_APP, robosim starts robo-serve or the app's
        # --serve, which talks to the robot, as `program.py --real` does.
        before = os.environ.pop("ROBO_SIM_APP", None)
        try:
            return robosim.Connection(
                self.robot,
                self.real,
                speed=self.speed,
                scene=self.scene,
                answer_timeout=60,
                program=self.program,
                confirm=self.confirm,
            )
        finally:
            if before is not None:
                os.environ["ROBO_SIM_APP"] = before

    def connection(self):
        """The connection to the app, made now if there is none."""
        sim = self.sim
        reader = getattr(sim, "_reader", None)
        if sim is not None and (
            getattr(sim, "_input", True) is None or (reader is not None and not reader.is_alive())
        ):
            log(f"The connection to {self.target} was lost: connecting again.")
            self.disconnect()
        if self.sim is None:
            try:
                self.sim = self._connect_with()
            except robosim.RoboSimError as e:
                # The app answered, but would not: such as real robots that
                # chats may not drive yet.
                if self.real is None and not _is_lost(e):
                    raise ToolError(f"{self.target} says: {e}") from None
                raise ToolError(f"Could not reach {self.target} ({e}). {self._how()}") from None
            except Exception as e:
                raise ToolError(f"Could not reach {self.target} ({e}). {self._how()}") from None
            self._record_plots(self.sim)
            log(f"Connected to {self.target}.")
        return self.sim

    def _how(self):
        """What to check when the app or the robot cannot be reached."""
        if self.real is None:
            return HOW_TO_TURN_ON
        return (
            "Check that the robot is on and can be reached from this computer, "
            "and that Robo-Sim is found: set ROBO_SIM to the app, or pass --program."
        )

    def disconnect(self):
        sim, self.sim = self.sim, None
        if sim is not None:
            with contextlib.suppress(Exception):
                sim.close()

    def _record_plots(self, sim):
        """Remembers what is plotted, also by run_python, for `graphs`."""
        robot = getattr(sim, "robot", None)
        plot = getattr(robot, "plot", None)
        if plot is None:
            return

        def recording(name=None, value=None, **values):
            plot(name, value, **values)
            if name is not None:
                values[str(name)] = value
            for key, v in values.items():
                with contextlib.suppress(TypeError, ValueError):
                    self.plotted[str(key)] = float(v)

        with contextlib.suppress(AttributeError):
            robot.plot = recording

    # -- MCP messages

    def handle_line(self, line):
        """Answers one line of JSON-RPC: the answer's line, or None."""
        line = line.strip()
        if not line:
            return None
        try:
            message = json.loads(line)
        except ValueError:
            return _dump(_error(None, -32700, "Parse error: not JSON"))
        answer = self.handle(message)
        return None if answer is None else _dump(answer)

    def handle(self, message):
        """Answers one JSON-RPC message: the answer, or None for notifications."""
        if not isinstance(message, dict) or message.get("jsonrpc") != "2.0":
            ident = message.get("id") if isinstance(message, dict) else None
            return _error(ident, -32600, "Invalid Request: expected one JSON-RPC 2.0 object")
        method = message.get("method")
        ident = message.get("id")
        if not isinstance(method, str):
            if "result" in message or "error" in message:
                return None  # an answer to a request of ours: we send none
            return _error(ident, -32600, "Invalid Request: no method")
        notification = "id" not in message
        params = message.get("params") or {}
        if not isinstance(params, dict):
            return None if notification else _error(ident, -32602, "params must be an object")
        if notification:
            # notifications/initialized, notifications/cancelled and others.
            return None
        meta = params.get("_meta") if isinstance(params.get("_meta"), dict) else {}
        version = meta.get(_META + "protocolVersion")
        modern = version is not None and method != "initialize"
        if modern and version not in MODERN_VERSIONS:
            return _error(
                ident,
                -32022,
                "Unsupported protocol version",
                {"supported": MODERN_VERSIONS + LEGACY_VERSIONS, "requested": version},
            )
        token = meta.get("progressToken")
        self._progress_token = token if isinstance(token, (str, int)) else None
        self._progress_last = (time.monotonic(), -1.0)
        try:
            result = self._answer(method, params, modern)
        except _MethodError as e:
            return _error(ident, e.code, str(e))
        except Exception as e:  # a mistake of ours: not a crash
            log(traceback.format_exc())
            return _error(ident, -32603, f"Internal error: {e}")
        finally:
            self._progress_token = None
        result.setdefault("resultType", "complete")
        if modern:
            result.setdefault("_meta", {})[_META + "serverInfo"] = _server_info()
        return {"jsonrpc": "2.0", "id": ident, "result": result}

    def _answer(self, method, params, modern):
        if method == "initialize":
            asked = params.get("protocolVersion")
            chosen = asked if asked in LEGACY_VERSIONS else LEGACY_VERSIONS[0]
            self.legacy_version = chosen
            return {
                "protocolVersion": chosen,
                "capabilities": {"tools": {"listChanged": False}},
                "serverInfo": _server_info(),
                "instructions": self.instructions(),
            }
        if method == "server/discover":
            return {
                "supportedVersions": MODERN_VERSIONS + LEGACY_VERSIONS,
                "capabilities": {"tools": {"listChanged": False}},
                "_meta": {_META + "serverInfo": _server_info()},
                "instructions": self.instructions(),
                "ttlMs": 3600000,
                "cacheScope": "public",
            }
        if method == "ping":
            return {}
        if method == "tools/list":
            result = {"tools": self.tools()}
            if modern:
                result.update(ttlMs=3600000, cacheScope="public")
            return result
        if method == "tools/call":
            name = params.get("name")
            arguments = params.get("arguments") or {}
            if not isinstance(arguments, dict):
                raise _MethodError(-32602, "arguments must be an object")
            return self.call_tool(name, arguments)
        raise _MethodError(-32601, f"Method not found: {method}")

    def progress(self, done, total):
        """Tells the chat how far a long tool got, about once a second, if
        its request asked for that with a progressToken."""
        if self._progress_token is None or self.notify is None:
            return
        when, last = self._progress_last
        now = time.monotonic()
        if now - when < _PROGRESS_EVERY or done <= last:
            return
        self._progress_last = (now, done)
        params = {
            "progressToken": self._progress_token,
            "progress": round(done, 2),
            "total": round(total, 2),
            "message": f"{done:.0f} of {total:.0f} seconds",
        }
        with contextlib.suppress(Exception):
            self.notify({"jsonrpc": "2.0", "method": "notifications/progress", "params": params})

    def instructions(self):
        if self.real is None:
            return INSTRUCTIONS
        return (
            f"This server is connected straight to a REAL robot, {self.robot}, at "
            f"{self.speed:g} of its speed limits: every command moves it for real, "
            "and positions count from where it was switched on or from its own map. "
            + INSTRUCTIONS
        )

    def tools(self):
        """The tools, whose descriptions say when they move a real robot."""
        tools = []
        for tool in TOOLS:
            tool = dict(tool)
            if tool["name"] in _MOVING:
                if self.real is None:
                    tool["description"] += " " + _REAL_NOTE
                else:
                    tool["description"] = (
                        f"REAL ROBOT: this moves the real robot {self.robot}. "
                        + tool["description"]
                    )
            tools.append(tool)
        return tools

    def call_tool(self, name, arguments):
        """A tool's result. Its failures are results with isError."""
        if name not in _TOOL_NAMES:
            return _failed(f"There is no tool {name!r}. The tools: {', '.join(_TOOL_NAMES)}.")
        try:
            content = getattr(self, "_tool_" + name)(arguments)
        except ToolError as e:
            return _failed(str(e))
        except Exception as e:
            if _is_lost(e):
                self.disconnect()
                return _failed(
                    f"The connection to {self.target} was lost ({e}). Call the tool again "
                    "to connect again."
                )
            if isinstance(e, robosim.RoboSimError) and _NOT_HEARD in str(e):
                return _failed(
                    f"{e}. The robot may have lost its connection: check it in the app, keep "
                    "the emergency stop at hand, and call the tool again once it is heard."
                )
            return _failed(f"{type(e).__name__}: {e}")
        failed = False
        if isinstance(content, tuple):
            content, failed = content
        if isinstance(content, (str, dict)):
            content = [{"type": "text", "text": _text(content)}]
        return {"content": content, "isError": failed}

    # -- Tools

    def _tool_robot_state(self, args):
        sim = self.connection()
        return self._state(sim)

    def _state(self, sim):
        robot = sim.robot
        raw = getattr(sim, "_state", None) or {}
        tool = robot.tool
        heading = robot.heading
        state = {
            "name": robot.name,
            "kind": raw.get("kind") or ("arm" if tool is not None else "mobile robot"),
            "real": robot.real,
            "status": robot.status,
            "reason": robot.reason,
            "position": robot.position,
            "heading": heading,
            "heading_degrees": None if heading is None else math.degrees(heading),
            "speed": dict(zip(("forward", "left", "up", "turn"), robot.speed)),
            "touching": robot.touching,
            "time": sim.time,
        }
        if "time" in raw:
            state["app_time"] = raw["time"]
        for key in ("battery", "gripper", "holding", "silence", "error"):
            if raw.get(key) is not None:
                state[key] = raw[key]
        if tool is not None:
            state["tool"] = tool
            state["joints"] = robot.joints
            for key in ("tool_name", "tool_on", "tools", "tool_note"):
                if raw.get(key) is not None:
                    state[key] = raw[key]
        # A robot may have several of a kind, such as two cameras.
        sensors = raw.get("sensors") or []
        if sensors:
            state["sensors"] = [
                f"{s['kind']} {s['name']}" + ("" if s["connected"] else " (not connected)")
                for s in sensors
            ]
        return state

    def _tool_laser_scan(self, args):
        sim = self.connection()
        count = 16 if int(_float(args, "sectors", 8)) == 16 else 8
        name = args.get("lidar")
        scan = sim.robot.lidar(name) if name else sim.robot.lidar()
        ranges = list(sim.robot.ranges)
        if scan is None and not ranges:
            raise ToolError("This robot has no laser scanner and no range sensors.")
        result = {}
        if scan is not None:
            width = 2 * math.pi / count
            names = _SECTOR_NAMES.get(count)
            sectors = []
            for i in range(count):
                direction = i * width
                degrees = (i * 360 / count + 180) % 360 - 180
                sector = {
                    "direction_degrees": degrees,
                    "nearest": scan.nearest(direction, width),
                }
                if names:
                    sector["side"] = names[i]
                sectors.append(sector)
            result["nearest_anywhere"] = scan.nearest()
            result["sectors"] = sectors
            if args.get("raw"):
                result["rays"] = [[a, r] for a, r in zip(scan.angles, scan.ranges)]
        if ranges:
            result["range_sensors"] = ranges
        return result

    def _tool_camera_picture(self, args):
        sim = self.connection()
        robot = sim.robot
        picture = robot.camera(args["camera"]) if args.get("camera") else robot.camera()
        found = []
        detector = getattr(sim, "_names", None)
        if detector is not None and not picture.real:
            found = robosim._things_in(picture, detector, args.get("name"))
        things = [
            {
                "name": t.name,
                "distance": t.distance,
                "direction_degrees": None if t.direction is None else math.degrees(t.direction),
                "position": t.position,
                "box": t.box,
            }
            for t in found
        ]
        if picture.real:
            seen = "A real camera's picture: nothing is recognized here; look at the image."
        elif not things:
            seen = "Nothing recognized in the picture."
        else:
            seen = f"Recognized {len(things)} thing(s), nearest first:\n" + _text(things)
        text = f"{picture.width}x{picture.height} picture, field of view {picture.fov}°. {seen}"
        image = base64.b64encode(picture.png()).decode("ascii")
        return [
            {"type": "image", "data": image, "mimeType": "image/png"},
            {"type": "text", "text": text},
        ]

    def _tool_places(self, args):
        sim = self.connection()
        places = sim.robot.places
        if not places:
            return "The scene has no named places. Use x and y with go_to."
        return {
            name: {"x": x, "y": y, "z": z, "heading_degrees": heading}
            for name, (x, y, z, heading) in places.items()
        }

    def _tool_drive(self, args):
        sim = self.connection()
        robot = sim.robot
        if robot.tool is not None:
            raise ToolError("Arms cannot drive: use move_tool, grip or move_joints.")
        forward = _float(args, "forward", 0.0)
        left = _float(args, "left", 0.0)
        turn = _float(args, "turn", 0.0)
        up = _float(args, "up", 0.0)
        asked = _float(args, "seconds", 1.0, lo=0.0)
        seconds = min(asked, _MOST_DRIVE)
        touched = False
        robot.drive(forward=forward, left=left, up=up, turn=turn)

        def bumped(_waited):
            nonlocal touched
            touched = touched or bool(robot.touching)

        try:
            self._pass_time(sim, seconds, until=bumped)
        finally:
            robot.stop()
        result = {
            "drove_seconds": seconds,
            "touched_something": touched,
            "now": self._state(sim),
        }
        if asked > seconds:
            result["note"] = f"seconds was {asked:g}: limited to {_MOST_DRIVE:g}"
        return result

    def _wait(self, sim, timeout):
        """Lets time pass until the robot reached its goal or is blocked:
        reached, blocked, stopped, or timeout."""
        robot = sim.robot

        def done(waited):
            status = robot.status
            if status in ("reached", "blocked"):
                return status
            if status == "idle" and waited >= 0.5:
                return "stopped"
            return None

        result, waited = self._pass_time(sim, timeout, until=done)
        return result or "timeout", waited

    def _pass_time(self, sim, seconds, chunk=0.25, until=None):
        """Steps `seconds` in short steps, as a real robot stops when it hears
        nothing for 2 s. `until(waited)` is asked after each step; what it
        returns, if anything, ends the wait. Returns that, and the time that
        passed. Tells the chat how far it got, if it asked to know."""
        waited = 0.0
        while waited < seconds - 1e-9:
            step = min(chunk, seconds - waited)
            sim.step(step)
            waited += step
            self.progress(waited, seconds)
            done = until(waited) if until else None
            if done:
                return done, waited
        return None, waited

    def _tool_go_to(self, args):
        sim = self.connection()
        robot = sim.robot
        timeout = _float(args, "timeout", _WAIT, lo=0.0, hi=600.0)
        place = args.get("place")
        if place:
            robot.go_to(str(place))
            goal = str(place)
        else:
            x, y = _float(args, "x"), _float(args, "y")
            if x is None or y is None:
                raise ToolError("Give a place name, or both x and y.")
            z = _float(args, "z")
            if robot.tool is not None:
                if z is None:
                    z = robot.tool[2]
                robot.move_tool(x, y, z)
            else:
                heading = _float(args, "heading_degrees")
                heading = None if heading is None else math.radians(heading)
                robot.navigate_to(x, y, z or 0.0, heading=heading)
            goal = [x, y] if z is None else [x, y, z]
        result, waited = self._wait(sim, timeout)
        if result == "timeout":
            robot.stop()
        return {
            "goal": goal,
            "result": result,
            "reason": robot.reason,
            "waited_seconds": waited,
            "now": self._state(sim),
        }

    def _tool_stop(self, args):
        sim = self.connection()
        sim.robot.stop()
        return {"stopped": True, "now": self._state(sim)}

    def _arm(self, sim):
        if sim.robot.tool is None:
            raise ToolError("This robot is not an arm: use drive or go_to.")
        return sim.robot

    def _tool_move_tool(self, args):
        sim = self.connection()
        robot = self._arm(sim)
        x, y, z = (_float(args, k) for k in ("x", "y", "z"))
        if None in (x, y, z):
            raise ToolError("move_tool needs x, y and z.")
        down = bool(args.get("down", True))
        robot.move_tool(x, y, z, down=down, straight=bool(args.get("straight", False)))
        result, waited = self._wait(sim, _float(args, "timeout", 30.0, lo=0.0, hi=120.0))
        if result == "timeout":
            robot.stop()
        return {"result": result, "reason": robot.reason, "now": self._state(sim)}

    def _tool_grip(self, args):
        sim = self.connection()
        robot = self._arm(sim)
        close = bool(args.get("close", True))
        robot.grip(close=close)
        result, _ = self._wait(sim, 10.0)
        return {"closed": close, "result": result, "now": self._state(sim)}

    def _tool_use_tool(self, args):
        sim = self.connection()
        robot = self._arm(sim)
        if robot.real:
            raise ToolError("A real arm's tool is changed by hand: use a program or the app.")
        name = str(args.get("name") or "")
        if name not in robot.tools:
            raise ToolError(f"This arm has no tool {name!r}, only {', '.join(robot.tools)}.")
        robot.use_tool(name)
        result, _ = self._wait(sim, 10.0)
        return {"tool": robot.tool_name, "result": result, "now": self._state(sim)}

    def _tool_move_joints(self, args):
        sim = self.connection()
        robot = self._arm(sim)
        if robot.real:
            raise ToolError("move_joints is only for a simulation: real arms move with move_tool.")
        positions = args.get("positions")
        if not isinstance(positions, dict) or not positions:
            raise ToolError('positions must name joints, such as {"joint_1": 0.5}.')
        positions = {str(k): _float(positions, k) for k in positions}
        seconds = _float(args, "seconds", 2.0, lo=0.0, hi=60.0)
        robot.move_joints(positions, seconds=seconds)
        sim.step(seconds + 0.1)
        return {"joints": robot.joints, "now": self._state(sim)}

    def _tool_say(self, args):
        sim = self.connection()
        text = str(args.get("text", "")).strip()
        if not text:
            raise ToolError("Give the text to say.")
        sim.robot.say(text)
        return f"Said: {text}"

    def _tool_step(self, args):
        sim = self.connection()
        seconds = _float(args, "seconds", 1.0, lo=0.0, hi=300.0)
        self._pass_time(sim, seconds, chunk=0.5)
        return {"waited_seconds": seconds, "now": self._state(sim)}

    def _tool_reset(self, args):
        sim = self.connection()
        if sim.robot.real:
            raise ToolError("A real robot cannot be reset: only a simulation.")
        if not hasattr(sim, "reset"):
            raise ToolError("This connection cannot reset the simulation.")
        seed = args.get("seed")
        sim.reset(None if seed is None else int(seed))
        return {"reset": True, "now": self._state(sim)}

    def _tool_graphs(self, args):
        sim = self.connection()
        values = args.get("values")
        if values:
            if not isinstance(values, dict):
                raise ToolError('values must be names and numbers, such as {"speed": 0.4}.')
            try:
                sim.robot.plot(**{str(k): v for k, v in values.items()})
            except ValueError as e:
                raise ToolError(str(e)) from None
        if not self.plotted:
            return "Nothing was plotted through this connection yet."
        return {"latest": self.plotted}

    def _tool_run_python(self, args):
        code = args.get("code")
        if not isinstance(code, str) or not code.strip():
            raise ToolError("Give the Python code to run.")
        seconds = _float(args, "seconds", _WAIT, lo=1.0, hi=_MOST_PYTHON)
        sim = self.connection()
        self.scope.update(sim=sim, robot=sim.robot, robosim=robosim, math=math)
        self.scope.setdefault("__name__", "__chat__")
        output, error, finished, stopped = _run_code(code, self.scope, seconds, self.progress)
        if stopped or not finished:
            # It may have been stopped inside a request, between sending it and
            # reading its answer, which would then answer the next request
            # instead: start the connection afresh.
            self.disconnect()
        elif error:
            with contextlib.suppress(Exception):
                if sim is self.sim:
                    sim.robot.stop()
        if len(output) > _MOST_OUTPUT:
            output = "...(the start was cut)...\n" + output[-_MOST_OUTPUT:]
        parts = []
        if output:
            parts.append("Printed:\n" + output.rstrip())
        if error:
            parts.append(error.rstrip())
        if not parts:
            parts.append("Done. It printed nothing.")
        text = "\n\n".join(parts)
        if error:
            return [{"type": "text", "text": text}], True
        return text

    def _tool_run_mission(self, args):
        task = str(args.get("task", "")).strip()
        if not task:
            raise ToolError("Give the mission, such as 'find and photograph the crate'.")
        seconds = _float(args, "seconds", 300.0, lo=1.0, hi=_MOST_PYTHON)
        try:
            import robosim_missions
        except ImportError as e:
            raise ToolError(f"robosim_missions.py is needed beside this file ({e}).") from None
        sim = self.connection()
        # The app's data folder, when this file is in it; or else the current one.
        data = HERE.parent.parent if HERE.parent.name == "programs" else Path.cwd()
        # The scene that this server was given, for the memory's key; or else
        # "custom", as the app does not say which scene it shows.
        scene = self.scene or None
        scope = {
            "sim": sim, "missions": robosim_missions, "task": task, "data": data, "scene": scene,
        }
        code = "result = missions.run(sim, task, data=data, scene=scene, emit=missions.quiet)"
        _, error, finished, stopped = _run_code(code, scope, seconds, self.progress)
        if stopped or not finished:
            self.disconnect()
        result = scope.get("result")
        if not result:
            text = (error or "The mission did not finish.").rstrip()
            return [{"type": "text", "text": text}], True
        return {
            "ok": result["ok"],
            "summary": result["summary"],
            "photos": [p["path"] for p in result["photos"]],
            "report": str(Path(result["folder"]) / "report.md"),
        }

    def _tool_write_program(self, args):
        task = str(args.get("task", "")).strip()
        if not task:
            raise ToolError("Give the task, such as 'find the crate and drive to it'.")
        robot = args.get("robot")
        if not robot:
            try:
                robot = self.connection().robot.name
            except ToolError:
                robot = "amr"
        options, keys = ai_choice()
        try:
            import robosim_ai
        except ImportError as e:
            raise ToolError(f"robosim_ai.py is needed beside this file ({e}).") from None
        # Keys saved in the app's AI settings, unless the environment has its own.
        added = [k for k in keys if not os.environ.get(k)]
        try:
            os.environ.update({k: keys[k] for k in added})
            with contextlib.redirect_stdout(sys.stderr):
                program = robosim_ai.write_program(
                    task, str(robot), str(args.get("scene") or "warehouse"), **options
                )
        finally:
            for k in added:
                os.environ.pop(k, None)
        return (
            f"The program, not run yet (written by {options['provider']}). Read it before it "
            f"drives a real robot.\n\n```python\n{program.rstrip()}\n```"
        )


def data_folder(here=HERE, environ=None):
    """The app's data folder: ROBO_SIM_DATA, or the folder that this file is
    in, when that is the app's (programs/modules). None if not known."""
    environ = os.environ if environ is None else environ
    if environ.get("ROBO_SIM_DATA"):
        return Path(environ["ROBO_SIM_DATA"])
    if here.name == "modules" and here.parent.name == "programs":
        return here.parent.parent
    return None


def chat_token(here=HERE, environ=None):
    """The secret that the app asks chat apps for, from the file that it
    writes in its data folder; None if it is not there."""
    data = data_folder(here, environ)
    if data is None:
        return None
    try:
        token = (data / CHAT_TOKEN).read_text(encoding="utf-8").strip()
    except OSError:
        return None
    return token or None


def ai_choice(here=HERE, environ=None):
    """The AI that write_program uses, as options of robosim_ai.write_program,
    and the keys saved in the app, by the names of their environment
    variables. The environment variables ROBO_SIM_AI_PROVIDER, _MODEL and
    _BASE_URL come first; then, when this file is in the app's data folder
    (programs/modules), the choice in the app's AI settings; then Claude."""
    environ = os.environ if environ is None else environ
    chosen, keys = {}, {}
    if here.name == "modules" and here.parent.name == "programs":
        data = here.parent.parent
        chosen = _read_toml(data / "settings.toml").get("ai")
        chosen = chosen if isinstance(chosen, dict) else {}
        keys = {
            k: v for k, v in _read_toml(data / "ai-keys.toml").items()
            if isinstance(v, str) and v
        }
    app_provider = str(chosen.get("provider") or "").strip() or "claude"
    provider = environ.get("ROBO_SIM_AI_PROVIDER") or app_provider
    options = {"provider": provider}
    if provider == app_provider:
        # The app's model and address belong to its own service only.
        if str(chosen.get("model") or "").strip():
            options["model"] = chosen["model"].strip()
        url = str(chosen.get("base_url") or "").strip()
        if url and provider in ("custom", "ollama", "lmstudio"):
            options["base_url"] = url
    for key, variable in (("model", "ROBO_SIM_AI_MODEL"), ("base_url", "ROBO_SIM_AI_BASE_URL")):
        if environ.get(variable):
            options[key] = environ[variable]
    return options, keys


def _read_toml(path):
    """The tables and text values of a small TOML file, such as the app's
    settings; {} if it is not there. Python before 3.11 has no tomllib."""
    try:
        text = path.read_text(encoding="utf-8")
    except OSError:
        return {}
    try:
        import tomllib

        return tomllib.loads(text)
    except ImportError:
        pass
    except ValueError:
        return {}
    values, table = {}, None
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("[") and line.endswith("]") and not line.startswith("[["):
            table = values.setdefault(line[1:-1].strip().strip('"'), {})
            continue
        key, sep, value = line.partition("=")
        key, value = key.strip().strip('"'), value.strip()
        if not sep or not key or key.startswith("#"):
            continue
        if value.startswith('"'):
            try:
                value, _ = json.JSONDecoder().raw_decode(value)
            except ValueError:
                continue
        elif value.startswith("'") and value.count("'") >= 2:
            value = value[1 : value.index("'", 1)]
        else:
            continue  # numbers, booleans and lists are not needed here
        (values if table is None else table)[key] = value
    return values


class _MethodError(Exception):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def _server_info():
    return {"name": NAME, "title": "Robo-Sim", "version": VERSION}


def _error(ident, code, message, data=None):
    error = {"code": code, "message": message}
    if data is not None:
        error["data"] = data
    return {"jsonrpc": "2.0", "id": ident, "error": error}


def _failed(text):
    return {"content": [{"type": "text", "text": text}], "isError": True}


def _dump(message):
    # One line: JSON escapes the newlines inside strings.
    return json.dumps(message, ensure_ascii=False, allow_nan=False, default=str)


def _run_code(code, scope, seconds, progress=None):
    """Runs code in a thread of its own, with what it prints caught. Returns
    what it printed, the error with its traceback or None, whether it ended,
    and whether it had to be stopped. `progress(done, total)` hears how many
    seconds passed."""
    output = io.StringIO()
    errors = []
    try:
        compiled = compile(code, "<chat>", "exec")
    except SyntaxError:
        return "", traceback.format_exc(limit=0), True, False

    def run():
        try:
            exec(compiled, scope)
        except _TimeUp:
            errors.append(f"Stopped: it ran longer than {seconds:g} seconds.")
        except BaseException as e:
            # Leave out this file's own frame.
            tb = e.__traceback__.tb_next if e.__traceback__ else None
            errors.append("".join(traceback.format_exception(type(e), e, tb)))

    thread = threading.Thread(target=run, name="run_python", daemon=True)
    stopped = False
    with contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
        start = time.monotonic()
        thread.start()
        while thread.is_alive():
            left = seconds - (time.monotonic() - start)
            if left <= 0:
                break
            thread.join(min(left, _PROGRESS_EVERY))
            if progress is not None and thread.is_alive():
                progress(min(time.monotonic() - start, seconds), seconds)
        if thread.is_alive():
            stopped = True
            ctypes.pythonapi.PyThreadState_SetAsyncExc(
                ctypes.c_ulong(thread.ident), ctypes.py_object(_TimeUp)
            )
            thread.join(5)
    finished = not thread.is_alive()
    if not finished:
        errors.append(f"It ran longer than {seconds:g} seconds and could not be stopped yet.")
    return output.getvalue(), "\n".join(errors) or None, finished, stopped


def log(text):
    print(f"robosim_mcp: {text}", file=sys.stderr, flush=True)


def serve(server, stdin=None, stdout=None):
    """Answers lines from stdin on stdout until stdin ends."""
    stdin = stdin or sys.stdin
    stdout = stdout or sys.stdout
    # Whatever else prints, such as robot.say without a voice, goes to stderr,
    # so that stdout carries only MCP messages.
    sys.stdout = sys.stderr
    lock = threading.Lock()

    def send(line):
        with lock:
            stdout.write(line + "\n")
            stdout.flush()

    server.notify = lambda message: send(_dump(message))
    log(f"Ready to talk to {server.target}.")
    try:
        for line in stdin:
            answer = server.handle_line(line)
            if answer is not None:
                send(answer)
    finally:
        server.disconnect()


# ---------------------------------------------------------------------------
# Setup


_PLACES = {
    "cursor": (
        "Cursor: put this in ~/.cursor/mcp.json for every project, or in .cursor/mcp.json\n"
        "in one project (Windows: %USERPROFILE%\\.cursor\\mcp.json). Or Settings → MCP →\n"
        "Add new MCP server. If the file has other servers, add only the robo-sim entry."
    ),
    "vscode": (
        "VS Code: put this in .vscode/mcp.json in your project, or run the command\n"
        "'MCP: Open User Configuration' for every project (the file is in your profile:\n"
        "Linux ~/.config/Code/User/mcp.json, macOS ~/Library/Application Support/Code/User/\n"
        "mcp.json, Windows %APPDATA%\\Code\\User\\mcp.json). Newer Copilot versions also\n"
        "read .mcp.json at the project's root or ~/.copilot/mcp-config.json, with\n"
        "\"mcpServers\" instead of \"servers\": use --setup generic for those."
    ),
    "windsurf": (
        "Windsurf: put this in ~/.codeium/windsurf/mcp_config.json (Windows:\n"
        "%USERPROFILE%\\.codeium\\windsurf\\mcp_config.json), or in Cascade → MCP\n"
        "servers → View raw config. Then refresh the MCP servers in Cascade."
    ),
    "generic": (
        "Other chat apps: most take this \"mcpServers\" form, such as Claude Desktop's\n"
        "claude_desktop_config.json, Claude Code's .mcp.json, or Copilot's .mcp.json.\n"
        "The server runs over stdio: the command and its arguments are all it needs."
    ),
}


def setup_config(app_name, arguments=()):
    """The JSON settings that start this server in a chat app, with these
    arguments for it."""
    entry = {"command": sys.executable, "args": [str(Path(__file__).resolve()), *arguments]}
    if app_name == "vscode":
        return {"servers": {NAME: {"type": "stdio", **entry}}}
    return {"mcpServers": {NAME: entry}}


def check(server):
    """Tries to reach the app. Returns an exit code."""
    try:
        sim = server.connection()
        state = server._state(sim)
    except ToolError as e:
        print(e)
        return 1
    except Exception as e:
        print(f"Robo-Sim answered with an error: {e}")
        return 1
    finally:
        server.disconnect()
    real = "a real robot" if state["real"] else "a simulation"
    print(f"Connected to {server.target}: {state['name']}, {real}, {state['status']}.")
    return 0


def _server_arguments(args):
    """The arguments of the command line that --setup passes on."""
    arguments = []
    if args.app:
        arguments += ["--app", args.app]
    if args.real is not None:
        arguments += ["--real", args.real] if args.real else ["--real"]
        arguments += ["--robot", args.robot]
        if args.scene:
            arguments += ["--scene", args.scene]
        if args.speed != 0.2:
            arguments += ["--speed", f"{args.speed:g}"]
        if args.program:
            arguments += ["--program", args.program]
        if args.confirm:
            arguments += ["--confirm"]
    return arguments


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="robosim_mcp.py",
        description="Lets AI chat apps see and drive the robot in Robo-Sim, over MCP.",
    )
    parser.add_argument(
        "--app", metavar="HOST:PORT", help=f"where the app listens (default {DEFAULT_APP})"
    )
    parser.add_argument(
        "--setup",
        choices=sorted(_PLACES),
        help="print the settings for this chat app, and where they go",
    )
    parser.add_argument(
        "--json", action="store_true", help="with --setup: only the JSON, on one line"
    )
    parser.add_argument("--check", action="store_true", help="try to reach the app or robot")
    parser.add_argument(
        "--real",
        metavar="ADDRESS",
        nargs="?",
        const="",
        help="drive this real robot straight, not through the app, such as "
        "tcp/192.168.1.20:7447; without an address, look on the local network",
    )
    parser.add_argument("--robot", help="with --real: the robot's name or robot file")
    parser.add_argument("--scene", default="", help="with --real: for its places and zones")
    parser.add_argument(
        "--speed", type=float, default=0.2, help="with --real: the part of its speed limits"
    )
    parser.add_argument("--program", help="with --real: robo-serve or the Robo-Sim app")
    parser.add_argument(
        "--confirm",
        action="store_true",
        help="with --real and no address: let the robot found on the network move",
    )
    args = parser.parse_args(argv)
    if args.real is not None and not args.robot:
        parser.error("--real needs --robot: the robot's name or robot file")
    if args.setup:
        config = setup_config(args.setup, _server_arguments(args))
        if args.json:
            print(json.dumps(config))
            return 0
        print(_PLACES[args.setup], file=sys.stderr)
        if args.real is None:
            print(f"Then: {HOW_TO_TURN_ON}\n", file=sys.stderr)
        else:
            print(
                "This drives the REAL robot: keep the emergency stop at hand.\n",
                file=sys.stderr,
            )
        sys.stderr.flush()
        print(json.dumps(config, indent=2))
        return 0
    server = Server(
        app=args.app,
        real=args.real,
        robot=args.robot,
        scene=args.scene,
        speed=args.speed,
        program=args.program,
        confirm=args.confirm,
    )
    if args.check:
        return check(server)
    serve(server)
    return 0


if __name__ == "__main__":
    sys.exit(main())
