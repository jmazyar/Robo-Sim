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

Needs only the standard library, and the Robo-Sim app or `robo-serve`.
Distances are in metres, angles in radians, times in seconds. x points
forward, y to the left, and z up.
"""

import json
import math
import os
import queue
import shutil
import subprocess
import sys
import threading
from pathlib import Path

__all__ = ["Simulation", "Connection", "Robot", "Scan", "RoboSimError"]


class RoboSimError(Exception):
    """The simulator could not do what was asked."""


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


class Robot:
    """The robot of a simulation or a connection. Commands take effect with
    the next step."""

    def __init__(self, sim):
        self._sim = sim

    @property
    def name(self):
        return self._sim._state["robot"]

    @property
    def position(self):
        """Where it really is: x, y, z. For a real robot, where it believes it
        is, or None before it has said so."""
        p = self._sim._state["position"]
        return p and tuple(p)

    @property
    def heading(self):
        return self._sim._state["heading"]

    @property
    def real(self):
        """Whether this is a real robot."""
        return self._sim._state["real"]

    @property
    def estimate(self):
        """Where its own program thinks it is: ((x, y, z), heading), or None."""
        e = self._sim._state["estimate"]
        return e and (tuple(e["position"]), e["heading"])

    @property
    def odometry(self):
        """What its wheels or feet measured: ((x, y, z), heading), or None."""
        o = self._sim._state["odom"]
        return o and (tuple(o["position"]), o["heading"])

    @property
    def speed(self):
        """Forward, left, up, and turning."""
        o = self._sim._state["odom"]
        return (*o["linear"], o["turn"]) if o else (0.0, 0.0, 0.0, 0.0)

    @property
    def joints(self):
        """The angle of every joint of an arm, by name."""
        return dict(self._sim._state["joints"] or {})

    @property
    def tool(self):
        """Where an arm's tool is, from the arm's base. None for other robots."""
        t = self._sim._state["tool"]
        return t and tuple(t)

    @property
    def imu(self):
        """What its IMU measured: turn rates (rad/s) and accelerations (m/s²,
        with gravity), each x, y, z in its own frame. None without an IMU."""
        i = self._sim._state.get("imu")
        return i and (tuple(i["turn"]), tuple(i["accel"]))

    @property
    def status(self):
        """idle, moving, reached, blocked, driving, locating, or no sensors."""
        return self._sim._state["status"]

    @property
    def reason(self):
        """Why it is blocked, if that is known."""
        return self._sim._state["reason"]

    @property
    def reached(self):
        return self.status == "reached"

    @property
    def touching(self):
        """Whether it touched something during the last step."""
        return self._sim._state["touching"]

    def lidar(self):
        """The latest laser scan, or None without a scanner."""
        s = self._sim._state["scan"]
        return Scan(s) if s else None

    def navigate_to(self, x, y, z=0.0, heading=None):
        """Plans a way there and drives, walks or flies it.

        For drones, z is the flight height. 0 means the usual one.
        """
        self._sim._ask("go", to=[x, y, z], heading=heading)

    def move_tool(self, x, y, z, down=True, straight=False):
        """Moves an arm's tool there, around obstacles. `down`: pointing down.
        `straight`: along a straight line, like MoveL in ABB's RAPID."""
        self._sim._ask("go", to=[x, y, z], down=down, straight=straight)

    def grip(self, close=True):
        """Closes an arm's gripper, or opens it with close=False. It takes what
        is at the tool point. Wait until `reached`."""
        self._sim._ask("grip", close=close)

    def move_joints(self, positions, seconds=2.0):
        """Moves joints to these angles, by name. Does not avoid obstacles, so
        only in a simulation: real arms move with `move_tool`."""
        self._sim._ask("joints", positions=dict(positions), seconds=seconds)

    def drive(self, forward=0.0, left=0.0, up=0.0, turn=0.0):
        """Keeps this speed until another command. Does not avoid obstacles."""
        self._sim._ask("drive", linear=[forward, left, up], turn=turn)

    def stop(self):
        self._sim._ask("stop")


class _Program:
    """Talks to robo-serve or the app, which runs the robot."""

    def __init__(self, time_limit, data, program, answer_timeout):
        self.time_limit = time_limit
        self.answer_timeout = answer_timeout
        self.robot = Robot(self)
        self._process = None
        command = _command(program, data)
        flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
        self._process = subprocess.Popen(
            command,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            creationflags=flags,
        )
        # Read on a thread of its own, so that waiting can end.
        self._lines = queue.Queue()
        self._reader = threading.Thread(
            target=_read_lines, args=(self._process.stdout, self._lines), daemon=True
        )
        self._reader.start()

    @property
    def time(self):
        return self._state["time"]

    def step(self, seconds=0.05):
        """Lets this much time pass. Returns False once the time limit is over."""
        self._ask("step", seconds=seconds)
        return self.time_limit is None or self.time < self.time_limit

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

    def close(self):
        if self._process is not None:
            self._process.stdin.close()
            try:
                self._process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self._process.kill()
                self._process.wait()
            # The reader has seen the end by now.
            self._reader.join(timeout=1)
            self._process.stdout.close()
            self._process = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def __del__(self):
        if getattr(self, "_process", None) is not None:
            self.close()

    def _begin(self, what, **values):
        try:
            self._ask(what, **values)
        except BaseException:
            self.close()
            raise

    def _ask(self, what, **values):
        if self._process is None:
            raise RoboSimError("the connection is closed")
        try:
            self._process.stdin.write(json.dumps({"do": what, **values}) + "\n")
            self._process.stdin.flush()
        except OSError as e:
            raise RoboSimError("robo-serve has quit") from e
        wait = None
        if self.answer_timeout is not None:
            # A step on the real robot takes its time.
            wait = self.answer_timeout + float(values.get("seconds", 0))
        try:
            line = self._lines.get(timeout=wait)
        except queue.Empty:
            self._process.kill()
            self.close()
            raise RoboSimError(
                f"robo-serve did not answer within {wait:g} seconds, so it was ended"
            ) from None
        if not line:
            raise RoboSimError("robo-serve has quit")
        answer = json.loads(line)
        if not answer["ok"]:
            raise RoboSimError(answer["error"])
        self._state = answer["state"]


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
        time_limit=None,
        answer_timeout=None,
        data=None,
        program=None,
    ):
        super().__init__(time_limit, data, program, answer_timeout)
        self._begin(
            "connect",
            robot=str(robot),
            address=str(address),
            namespace=str(namespace),
            speed=speed,
        )

    @property
    def silence(self):
        """Seconds since the robot was last heard, or None if never."""
        return self._state["silence"]

    @property
    def problem(self):
        """What went wrong with the robot lately, such as a lost connection."""
        return self._state["error"]


def _read_lines(stream, lines):
    """Hands on every line of `stream`, and an empty one at its end."""
    try:
        for line in stream:
            lines.put(line)
    except (OSError, ValueError):
        pass
    lines.put("")


def _command(program, data):
    here = Path(__file__).resolve().parent
    program = program or os.environ.get("ROBO_SIM")
    if program is None:
        exe = ".exe" if sys.platform == "win32" else ""
        folders = [here, here.parent, Path.cwd(), here.parent / "target/release"]
        for name in ("robo-serve", "robo-sim"):
            found = [f / (name + exe) for f in folders if (f / (name + exe)).is_file()]
            program = str(found[0]) if found else shutil.which(name)
            if program:
                break
        else:
            raise RoboSimError(
                "Robo-Sim was not found. Pass its path as `program`, or set ROBO_SIM."
            )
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
