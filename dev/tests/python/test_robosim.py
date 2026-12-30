"""Run by dev/tests/python/run.sh, in a container with nothing but Python."""

import base64
import contextlib
import json
import math
import os
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import types
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, "python")
sys.path.insert(0, "examples")
import robosim


@contextlib.contextmanager
def stand_in_app(state_at, refuse=lambda request: None):
    """A stand-in for the app, which answers with `state_at(time)`, or
    refuses a request with the reason `refuse` gives for it. Gives what was
    asked."""
    server = socket.create_server(("127.0.0.1", 0))
    asked = []

    def app():
        connection, _ = server.accept()
        with connection, connection.makefile("rw", encoding="utf-8") as stream:
            now = 0.0
            for line in stream:
                request = json.loads(line)
                asked.append(request)
                now += request.get("seconds", 0)
                why = refuse(request)
                if why is None:
                    answer = {"ok": True, "state": state_at(now)}
                else:
                    answer = {"ok": False, "error": why}
                stream.write(json.dumps(answer) + "\n")
                stream.flush()

    thread = threading.Thread(target=app, daemon=True)
    thread.start()
    os.environ["ROBO_SIM_APP"] = f"127.0.0.1:{server.getsockname()[1]}"
    try:
        yield asked
    finally:
        del os.environ["ROBO_SIM_APP"]
        thread.join(timeout=5)
        server.close()


class Test(unittest.TestCase):
    def test_navigates(self):
        with robosim.Simulation("amr", "warehouse") as sim:
            sim.robot.navigate_to(-6, -6, heading=1.5)
            self.assertTrue(sim.run_until_done(60))
            x, y, _ = sim.robot.position
            self.assertLess(math.hypot(x + 6, y + 6), 0.2)
            self.assertAlmostEqual(sim.robot.heading, 1.5, delta=0.1)
            self.assertEqual(len(sim.robot.lidar().ranges), 360)

    def test_the_time_limit_ends_waiting(self):
        with robosim.Simulation("amr", "warehouse", time_limit=0.5) as sim:
            sim.robot.navigate_to(-6, -6)
            self.assertFalse(sim.run_until_done(60))
            self.assertLess(sim.time, 1.0)

    def test_a_silent_program_is_given_up(self):
        with tempfile.TemporaryDirectory() as folder:
            silent = Path(folder) / "robo-serve"
            silent.write_text(
                "#!/usr/bin/env python3\nimport sys, time\nsys.stdin.readline()\ntime.sleep(60)\n"
            )
            silent.chmod(0o755)
            start = time.monotonic()
            with self.assertRaisesRegex(robosim.RoboSimError, "did not answer"):
                robosim.Simulation(program=str(silent), answer_timeout=0.5)
            self.assertLess(time.monotonic() - start, 10)

    def test_runs_in_the_app(self):
        # A stand-in for the app, whose simulation ran before the program.
        server = socket.create_server(("127.0.0.1", 0))
        port = server.getsockname()[1]
        asked = []

        def app():
            connection, _ = server.accept()
            with connection, connection.makefile("rw", encoding="utf-8") as stream:
                now = 100.0
                for line in stream:
                    request = json.loads(line)
                    asked.append(request["do"])
                    now += request.get("seconds", 0)
                    state = {"time": now, "status": "idle", "position": [0, 0, 0]}
                    stream.write(json.dumps({"ok": True, "state": state}) + "\n")
                    stream.flush()

        thread = threading.Thread(target=app, daemon=True)
        thread.start()
        os.environ["ROBO_SIM_APP"] = f"127.0.0.1:{port}"
        try:
            with robosim.Simulation("amr", "warehouse", time_limit=1) as sim:
                # Its time counts from the program's start.
                self.assertEqual(sim.time, 0)
                self.assertTrue(sim.step(0.5))
                self.assertFalse(sim.step(0.6))
        finally:
            del os.environ["ROBO_SIM_APP"]
        thread.join(timeout=5)
        server.close()
        self.assertEqual(asked, ["start", "step", "step"])

    def test_shows_the_apps_token_first(self):
        # The app answers only the program that shows the token it was given.
        server = socket.create_server(("127.0.0.1", 0))
        port = server.getsockname()[1]
        lines = []

        def app():
            connection, _ = server.accept()
            with connection, connection.makefile("rw", encoding="utf-8") as stream:
                for line in stream:
                    request = json.loads(line)
                    lines.append(request)
                    if "token" in request:
                        continue
                    state = {"time": 0.0, "status": "idle", "position": [0, 0, 0]}
                    stream.write(json.dumps({"ok": True, "state": state}) + "\n")
                    stream.flush()

        thread = threading.Thread(target=app, daemon=True)
        thread.start()
        env = {"ROBO_SIM_APP": f"127.0.0.1:{port}", "ROBO_SIM_TOKEN": "secret"}
        with mock.patch.dict(os.environ, env):
            with robosim.Simulation("amr", "warehouse") as sim:
                sim.step(0.1)
        thread.join(timeout=5)
        server.close()
        self.assertEqual(lines[0], {"token": "secret"})
        self.assertEqual([line.get("do") for line in lines[1:]], ["start", "step"])

    def test_plots_and_events(self):
        def state_at(now):
            # It touches something from 1 s to 2 s, comes closer than 0.4 m to
            # a wall at 2 s, and has reached its goal at 3 s.
            near = max(0.1, 2.0 - now)
            return {
                "time": now,
                "status": "reached" if now >= 3 else "moving",
                "touching": 1 <= now < 2,
                "scan": {"time": now, "ranges": [near], "start": 0.0, "step": 0.1},
                "ranges": [],
            }

        with stand_in_app(state_at) as asked:
            with robosim.Simulation() as sim:
                robot = sim.robot
                robot.plot("speed", 0.5)
                robot.plot(left=True, far=math.inf)
                with self.assertRaises(ValueError):
                    robot.plot("speed", "fast")
                happened = []

                def note(event):
                    happened.append((event, sim.time))

                robot.on("bumped", lambda r: note("bumped"))
                # A handler without parameters is called without the robot.
                robot.on("every", lambda: note("every"), seconds=1)
                robot.on("obstacle", lambda r: note("obstacle"), distance=0.4)

                @robot.on("reached")
                def reached(r):
                    self.assertIs(r, robot)
                    note("reached")
                    sim.step(0.5)  # no events meanwhile

                with self.assertRaisesRegex(ValueError, "bumped"):
                    robot.on("sneezed", print)
                for _ in range(8):
                    sim.step(0.5)
                robot.off("every")
                sim.step(1)
                robot.off()
                sim.step(1)
        self.assertEqual(
            happened,
            [
                ("bumped", 1.0),
                ("every", 1.0),
                ("every", 2.0),
                ("obstacle", 2.0),
                ("every", 3.0),
                ("reached", 3.0),
                ("every", 4.0),
            ],
        )
        plotted = [a["values"] for a in asked if a["do"] == "plot"]
        self.assertEqual(plotted, [{"speed": 0.5}, {"left": 1.0}])

    def test_plots_in_robo_serve(self):
        # Without the app's window, plotting is only checked.
        with robosim.Simulation("amr", "empty") as sim:
            sim.robot.plot("speed", 0.5)
            sim.robot.plot(nearest=sim.robot.lidar().nearest())
            with self.assertRaisesRegex(robosim.RoboSimError, "40"):
                sim.robot.plot("x" * 41, 1)
            self.assertTrue(sim.step())

    def test_same_seed_same_run(self):
        def drive(sim):
            sim.robot.drive(forward=0.5, turn=0.3)
            sim.step(5)
            return sim.robot.position, sim.robot.odometry, sim.robot.lidar().ranges[:50]

        faults = {"drift": 0.05, "laser_noise": 0.02}
        with robosim.Simulation("amr", "warehouse", seed=3, faults=faults) as sim:
            first = drive(sim)
            sim.reset()
            self.assertEqual(drive(sim), first)
            sim.reset(seed=4)
            self.assertNotEqual(drive(sim)[1], first[1])

    def test_arm(self):
        with robosim.Simulation("arm6", "workcell") as sim:
            sim.robot.move_tool(0.4, 0.2, 0.4)
            self.assertTrue(sim.run_until_done(20))
            for got, want in zip(sim.robot.tool, (0.4, 0.2, 0.4)):
                self.assertAlmostEqual(got, want, delta=0.005)
            sim.robot.move_tool(0.4, -0.1, 0.4, straight=True)
            self.assertTrue(sim.run_until_done(20))
            self.assertAlmostEqual(sim.robot.tool[1], -0.1, delta=0.005)
            sim.robot.move_joints({"joint_1": 1.0}, seconds=1)
            sim.step(1.5)
            self.assertAlmostEqual(sim.robot.joints["joint_1"], 1.0, delta=0.01)

    def test_changes_tools(self):
        def state_at(now):
            return {
                "time": now,
                "status": "reached",
                "real": False,
                "position": [0, 0, 0],
                "tool": [0.4, 0.0, 0.3],
                "tool_name": "pen",
                "tool_on": True,
                "tools": ["gripper", "pen"],
            }

        with stand_in_app(state_at) as asked:
            with robosim.Simulation("arm6", "workcell") as sim:
                robot = sim.robot
                robot.use_tool("pen")
                robot.tool_on()
                robot.tool_off()
                self.assertEqual(robot.tool_name, "pen")
                self.assertTrue(robot.tool_is_on)
                self.assertEqual(robot.tools, ["gripper", "pen"])
                # Still where the tool is.
                self.assertEqual(robot.tool, (0.4, 0.0, 0.3))
        dos = [request["do"] for request in asked]
        self.assertEqual(dos[1:], ["use_tool", "tool_on", "tool_off"])
        self.assertEqual(asked[1], {"do": "use_tool", "name": "pen"})

    def test_an_arm_draws_with_a_pen(self):
        with robosim.Simulation("arm6", "workcell") as sim:
            robot = sim.robot
            self.assertEqual(robot.tool_name, "gripper")
            self.assertIn("suction", robot.tools)
            robot.use_tool("pen")
            self.assertTrue(sim.run_until_done(10))
            self.assertEqual(robot.tool_name, "pen")
            self.assertFalse(robot.tool_is_on)
            robot.tool_on()
            self.assertTrue(sim.run_until_done(10))
            self.assertTrue(robot.tool_is_on)
            robot.tool_off()
            self.assertTrue(sim.run_until_done(10))
            self.assertFalse(robot.tool_is_on)
            with self.assertRaisesRegex(robosim.RoboSimError, "no tool 'laser'"):
                robot.use_tool("laser")

    def test_the_arm_that_a_robot_carries(self):
        def state_at(now):
            return {
                "time": now,
                "status": "reached",
                "real": False,
                "arm": "carried",
                "position": [1.0, 0.0, 0.0],
                "estimate": {"position": [1.0, 0.0, 0.0], "heading": 0.0},
                "tool": [1.5, 0.0, 0.4],
                "joints": {"joint_1": 0.0},
                "tool_name": "gripper",
                "tools": ["gripper"],
            }

        with stand_in_app(state_at) as asked:
            with robosim.Simulation("amr_arm", "empty") as sim:
                robot = sim.robot
                arm = robot.arm
                self.assertTrue(arm.carried)
                # The robot itself is no arm: it drives to things.
                self.assertIsNone(robot.tool)
                self.assertEqual(arm.tool, (1.5, 0.0, 0.4))
                self.assertEqual(arm.joints, {"joint_1": 0.0})
                self.assertEqual(arm.tool_name, "gripper")
                arm.move_tool(1.6, 0.1, 0.3)
                arm.grip()
                arm.move_joints({"joint_1": 0.5}, seconds=1)
                thing = robosim.Thing("crate", (0, 0, 1, 1))
                thing.position = (3.0, 0.0, 0.2)
                arm.go_to(thing)
                robot.go_to(thing, stop=1.0)
        go = {"do": "go", "to": [1.6, 0.1, 0.3], "down": True, "straight": True}
        self.assertEqual(asked[1], go)
        self.assertEqual(asked[2], {"do": "grip", "close": True})
        self.assertEqual(asked[3]["do"], "joints")
        self.assertAlmostEqual(asked[4]["to"][2], 0.3)
        self.assertTrue(asked[4]["straight"])
        # The robot goes there itself, and stops a metre before it.
        self.assertEqual(asked[5], {"do": "go", "to": [2.0, 0.0, 0.0], "heading": 0.0})

    def test_an_arm_robot_has_itself_as_its_arm(self):
        def state_at(now):
            state = {"time": now, "status": "idle", "position": [0, 0, 0]}
            return {**state, "arm": "fixed", "tool": [0.4, 0, 0.3]}

        with stand_in_app(state_at) as asked:
            with robosim.Simulation("arm6", "workcell") as sim:
                arm = sim.robot.arm
                self.assertFalse(arm.carried)
                self.assertEqual(arm.tool, sim.robot.tool)
                arm.move_tool(0.4, 0.1, 0.3)
        self.assertEqual(asked[1]["straight"], False)

    def test_a_robot_without_an_arm(self):
        with robosim.Simulation("amr", "empty") as sim:
            self.assertIsNone(sim.robot.arm)
            with self.assertRaisesRegex(robosim.RoboSimError, "no arm"):
                sim.robot.grip()

    def test_drives_and_moves_the_arm_it_carries(self):
        with robosim.Simulation("amr_arm", "empty") as sim:
            robot, arm = sim.robot, sim.robot.arm
            self.assertTrue(arm.carried)
            arm.move_joints({"joint_1": 0.3}, seconds=1)
            sim.step(1.5)
            self.assertAlmostEqual(arm.joints["joint_1"], 0.3, delta=0.01)
            robot.navigate_to(1.0, 0.0)
            self.assertTrue(sim.run_until_done(30))
            x, y, z = arm.tool
            arm.move_tool(x, y + 0.05, z - 0.05)
            self.assertTrue(sim.run_until_done(20))
            self.assertAlmostEqual(arm.tool[1], y + 0.05, delta=0.01)
            self.assertAlmostEqual(arm.tool[2], z - 0.05, delta=0.01)

    def test_drone(self):
        with robosim.Simulation("quadcopter", "empty") as sim:
            sim.robot.navigate_to(2, 1, 1.5)
            self.assertTrue(sim.run_until_done(30))
            self.assertAlmostEqual(sim.robot.position[2], 1.5, delta=0.1)

    def test_sees_and_goes_to_things(self):
        scene = (
            'name = "Crate"\nfloor = [12.0, 12.0]\n\n[[box]]\npos = [3.0, 0.5, 0.25]\n'
            'size = [0.5, 0.5, 0.5]\nmass = 8.0\ncolor = [0.76, 0.58, 0.36]\nname = "crate"\n'
        )
        with robosim.Simulation("amr", scene) as sim:
            picture = sim.robot.camera()
            self.assertEqual(len(picture.rgb), picture.width * picture.height * 3)
            self.assertTrue(picture.png().startswith(b"\x89PNG"))
            things = sim.robot.see()
            self.assertEqual([t.name for t in things], ["crate"])
            crate = things[0]
            x, y, _ = crate.position
            self.assertAlmostEqual(x, 2.75, delta=0.15)
            self.assertAlmostEqual(y, 0.5, delta=0.15)
            self.assertGreater(crate.direction, 0)
            self.assertEqual(sim.robot.see(name="person"), [])
            # The same crate, found by its colour.
            by_color = sim.robot.see(robosim.Colors({"crate": (194, 148, 92)}))
            self.assertEqual(len(by_color), 1)
            for a, b in zip(by_color[0].box, crate.box):
                self.assertLessEqual(abs(a - b), 3)
            # A detector of one's own.
            mine = sim.robot.see(lambda picture: [("spot", (70, 50, 90, 70), 0.5)])
            self.assertEqual((mine[0].name, mine[0].score), ("spot", 0.5))
            sim.robot.go_to(crate)
            self.assertTrue(sim.run_until_done(30))
            x, y, _ = sim.robot.position
            self.assertTrue(0.5 < math.hypot(2.75 - x, 0.5 - y) < 1.4, (x, y))

    def test_goes_to_places_by_name(self):
        scene = (
            'name = "Places"\nfloor = [12.0, 12.0]\n\n[[place]]\nname = "Dock"\n'
            "at = [2.0, 1.0, 0.0]\nheading = 90.0\n"
        )
        with robosim.Simulation("amr", scene) as sim:
            self.assertEqual(sim.robot.places, {"Dock": (2.0, 1.0, 0.0, 90.0)})
            sim.robot.go_to("dock")
            self.assertTrue(sim.run_until_done(30))
            x, y, _ = sim.robot.position
            self.assertLess(math.hypot(x - 2, y - 1), 0.2)
            self.assertAlmostEqual(sim.robot.heading, math.pi / 2, delta=0.1)
            with self.assertRaisesRegex(robosim.RoboSimError, "Dock"):
                sim.robot.go_to("Kitchen")

    def test_thermal_camera_and_range_sensors(self):
        with robosim.Simulation("amr", "empty") as sim:
            heat = sim.robot.thermal()
            self.assertEqual(len(heat.celsius), heat.width * heat.height)
            u, v, warmest = heat.warmest()
            self.assertAlmostEqual(warmest, 21.0, delta=0.5)
            self.assertEqual(heat.warmth(u, v), warmest)
            # Its file has no range sensors.
            self.assertEqual(sim.robot.ranges, [])

    def test_ai_helpers(self):
        import robosim_ai

        answer = "Here it is:\n```python\nprint(1)\n```\nDone."
        self.assertEqual(robosim_ai._code(answer), "print(1)\n")
        self.assertEqual(robosim_ai._resized(640, 480), (640, 480))
        width, height = robosim_ai._resized(8000, 6000)
        self.assertLessEqual(width, 2576)
        self.assertAlmostEqual(width / height, 4 / 3, delta=0.01)

    def test_ai_services(self):
        import robosim_ai

        fields = {
            "label", "base_url", "key_env", "model", "vision_model", "local", "keys_url", "note",
        }
        self.assertIn("claude", robosim_ai.PROVIDERS)
        self.assertEqual(robosim_ai.PROVIDERS["claude"]["model"], robosim_ai.MODEL)
        for name, entry in robosim_ai.PROVIDERS.items():
            self.assertEqual(set(entry), fields, name)
            self.assertTrue(entry["label"] and entry["note"], name)
            self.assertIsInstance(entry["local"], bool, name)
        # What the app reads, without keys or a signed-in profile.
        with tempfile.TemporaryDirectory() as folder:
            env = {k: v for k, v in os.environ.items() if not k.endswith(("_KEY", "_TOKEN"))}
            env.update(PYTHONPATH="python", ANTHROPIC_CONFIG_DIR=folder)
            env.pop("ANTHROPIC_FEDERATION_RULE_ID", None)
            command = [sys.executable, "-m", "robosim_ai", "--providers"]
            done = subprocess.run(command, env=env, capture_output=True, text=True, check=True)
            self.assertEqual(len(done.stdout.strip().splitlines()), 1)
            listed = {p["name"]: p for p in json.loads(done.stdout)}
            self.assertEqual(list(listed), list(robosim_ai.PROVIDERS))
            for entry in listed.values():
                self.assertEqual(set(entry), fields | {"name", "has_key"})
            self.assertFalse(listed["claude"]["has_key"])
            self.assertFalse(listed["deepseek"]["has_key"])
            self.assertTrue(listed["ollama"]["has_key"])
            # After `ant auth login`, Claude needs no key.
            (Path(folder) / "credentials").mkdir()
            (Path(folder) / "credentials" / "default.json").write_text("{}")
            env["DEEPSEEK_API_KEY"] = "test"
            done = subprocess.run(command, env=env, capture_output=True, text=True, check=True)
            listed = {p["name"]: p for p in json.loads(done.stdout)}
            self.assertTrue(listed["claude"]["has_key"])
            self.assertTrue(listed["deepseek"]["has_key"])

    def test_ai_needs_a_key(self):
        import robosim_ai

        saved = os.environ.pop("DEEPSEEK_API_KEY", None)
        try:
            with self.assertRaisesRegex(RuntimeError, "DEEPSEEK_API_KEY.*platform.deepseek"):
                robosim_ai._ask("rules", "hello", provider="deepseek")
            with self.assertRaisesRegex(ValueError, "base-url"):
                robosim_ai._ask("rules", "hello", provider="custom")
            with self.assertRaisesRegex(ValueError, "deepseek"):
                robosim_ai.write_program("drive", provider="nobody")
        finally:
            if saved is not None:
                os.environ["DEEPSEEK_API_KEY"] = saved

    def test_ai_asks_openai_like_services(self):
        import types

        import robosim_ai

        asked = []

        class BadRequest(Exception):
            status_code = 400

        class Completions:
            def create(self, **request):
                asked.append(request)
                if "response_format" in request and request["model"] == "no-json":
                    raise BadRequest("response_format is not supported")
                content = '{"things": [{"name": "crate", "box": [10, 20, 30, 40], "sure": 0.8}]}'
                message = types.SimpleNamespace(content=f"Sure: {content}")
                return types.SimpleNamespace(choices=[types.SimpleNamespace(message=message)])

        class OpenAI:
            def __init__(self, base_url, api_key):
                asked.append({"base_url": base_url, "api_key": api_key})
                self.chat = types.SimpleNamespace(completions=Completions())
                model = types.SimpleNamespace(id="loaded-model")
                self.models = types.SimpleNamespace(list=lambda: [model])

        fake = types.ModuleType("openai")
        fake.OpenAI = OpenAI
        saved = sys.modules.get("openai")
        sys.modules["openai"] = fake
        os.environ["GEMINI_API_KEY"] = "secret"
        try:
            robosim_ai._ask("rules", "hello", provider="gemini", json_mode=True)
            gemini = robosim_ai.PROVIDERS["gemini"]
            self.assertEqual(asked[0], {"base_url": gemini["base_url"], "api_key": "secret"})
            self.assertEqual(asked[1]["model"], gemini["model"])
            self.assertEqual(asked[1]["response_format"], {"type": "json_object"})
            self.assertEqual(asked[1]["messages"][0], {"role": "system", "content": "rules"})
            # Without JSON mode, it asks again plainly.
            asked.clear()
            robosim_ai._ask("rules", "hi", provider="ollama", model="no-json", json_mode=True)
            self.assertEqual(asked[0]["api_key"], "none")
            self.assertNotIn("response_format", asked[-1])
            # LM Studio answers with the model it has loaded.
            asked.clear()
            robosim_ai._ask(None, "hi", provider="lmstudio")
            self.assertEqual(asked[1]["model"], "loaded-model")
            self.assertEqual(asked[1]["messages"], [{"role": "user", "content": "hi"}])
            # The camera picture goes along as an image_url.
            picture = types.SimpleNamespace(width=64, height=48, png=lambda: b"\x89PNG")
            asked.clear()
            found = robosim_ai.Finder("crate", provider="gemini")(picture)
            self.assertEqual([(t.name, t.box, t.score) for t in found],
                             [("crate", (10.0, 20.0, 30.0, 40.0), 0.8)])
            parts = asked[1]["messages"][0]["content"]
            self.assertEqual(parts[1]["type"], "image_url")
            self.assertTrue(parts[1]["image_url"]["url"].startswith("data:image/png;base64,"))
            self.assertEqual(asked[1]["model"], gemini["vision_model"])
            with self.assertRaisesRegex(ValueError, "pictures"):
                robosim_ai.Finder("crate", provider="groq")
        finally:
            del os.environ["GEMINI_API_KEY"]
            if saved is None:
                del sys.modules["openai"]
            else:
                sys.modules["openai"] = saved

    def test_ai_analyzes_a_run(self):
        import robosim_ai

        with tempfile.TemporaryDirectory() as folder:
            rows = ["time,speed"] + [f"{i / 10},{i % 7}" for i in range(1000)]
            (Path(folder) / "run.csv").write_text("\n".join(rows) + "\n")
            (Path(folder) / "program.py").write_text("print('hello')\n")
            prompt = robosim_ai._analysis_prompt(folder, "Why so slow?")
            self.assertIn("1000 rows, 2 columns", prompt)
            self.assertIn("time: 0, 99.9, 49.95, 99.9", prompt)
            self.assertIn("speed: 0, 6, 2.99", prompt)
            self.assertIn("200 of the 1000 rows", prompt)
            self.assertIn("99.9,", prompt)  # the last row is kept
            self.assertLess(prompt.count("\n"), 260)
            self.assertIn("print('hello')", prompt)
            self.assertIn("Why so slow?", prompt)
            asked = []
            saved = robosim_ai._ask

            def ask(system, content, *rest, **options):
                asked.append((system, content, rest))
                return "## What the robot did\nIt drove."

            robosim_ai._ask = ask
            try:
                answer = robosim_ai.analyze_run(folder, provider="deepseek")
            finally:
                robosim_ai._ask = saved
            self.assertEqual(answer, "## What the robot did\nIt drove.\n")
            self.assertIn("oscillation", asked[0][0])
            self.assertIn("speed: 0, 6", asked[0][1])
            self.assertEqual(asked[0][2][0], "deepseek")
        with self.assertRaisesRegex(ValueError, "run.csv"):
            with tempfile.TemporaryDirectory() as empty:
                robosim_ai._analysis_prompt(empty)

    def test_ai_pilot(self):
        import robosim_ai

        class FakeRobot:
            name, position, heading, speed = "amr", (1.0, 2.0, 0.0), 0.5, (0, 0, 0, 0)
            status, reason, real, ranges, touching = "idle", None, False, [], False
            places = {"Kitchen": (3.0, 1.0, 0.0, None)}

            def __init__(self):
                self.done = []

            def lidar(self):
                n = 360
                data = {"time": 0, "ranges": [2.0] * n, "start": -math.pi, "step": 2 * math.pi / n}
                return robosim.Scan(data)

            def see(self):
                raise robosim.RoboSimError("no camera")

            def drive(self, forward=0.0, left=0.0, up=0.0, turn=0.0):
                self.done.append(("drive", forward, left, turn))

            def stop(self):
                self.done.append(("stop",))

            def go_to(self, place):
                self.done.append(("go_to", place))

            def navigate_to(self, x, y):
                self.done.append(("navigate_to", x, y))

            def say(self, text):
                self.done.append(("say", text))

        class FakeSim:
            time_limit = None

            def __init__(self):
                self.time, self.robot = 0.0, FakeRobot()

            def step(self, seconds=0.05):
                self.time += seconds
                return True

        answers = iter([
            "I think I should go.",
            '{"do": "drive", "forward": 9, "left": -9, "turn": 0.2, "seconds": 2, "why": "go"}',
            'Here: {"do": "go_to", "place": "Kitchen", "why": "the task"}',
            '{"do": "go_to", "x": "1", "y": 2}',
            '{"do": "fly"}',
            '{"do": "say", "text": "Hello"}',
            '{"do": "done", "why": "in the kitchen"}',
        ])
        prompts, said = [], []

        def ask(system, prompt):
            self.assertIn('"do": "drive"', system)
            prompts.append(prompt)
            return next(answers)

        sim = FakeSim()
        pilot = robosim_ai.Pilot(sim, "go to the kitchen", ask=ask, say=said.append)
        self.assertEqual((pilot.max_speed, pilot.max_turn), (1.2, 1.5))  # amr.toml
        self.assertTrue(pilot.run())
        self.assertEqual(
            sim.robot.done,
            [
                ("drive", 1.2, -1.2, 0.2),
                ("stop",),
                ("go_to", "Kitchen"),
                ("navigate_to", 1.0, 2.0),
                ("say", "Hello"),
                ("stop",),
            ],
        )
        self.assertIn("Kitchen", prompts[0])
        self.assertIn('"ahead": 2.0', prompts[0])
        self.assertIn("not understood", prompts[1])
        self.assertTrue(any("drive forward 1.20 m/s" in line for line in said))
        self.assertTrue(any(line.endswith("go to Kitchen: the task") for line in said))
        # Three bad answers in a row end it.
        sim = FakeSim()
        pilot = robosim_ai.Pilot(sim, "x", ask=lambda s, p: "no", say=said.append)
        self.assertFalse(pilot.run())
        self.assertAlmostEqual(sim.time, 2.0)
        # And so does the time.
        sim = FakeSim()
        stop = lambda s, p: '{"do": "stop"}'  # noqa: E731
        self.assertFalse(robosim_ai.pilot(sim, "x", seconds=5, ask=stop, say=said.append))
        self.assertAlmostEqual(sim.time, 5.0)
        # A real robot that only listens is not driven, and the AI is not asked.
        sim = FakeSim()
        sim.robot.real, sim.robot._state = True, {"driving": False}
        asked = []

        def ask_nothing(system, prompt):
            asked.append(prompt)
            return '{"do": "stop"}'

        self.assertFalse(robosim_ai.pilot(sim, "x", ask=ask_nothing, say=said.append))
        self.assertEqual((asked, sim.robot.done), ([], []))
        self.assertIn("only listens", said[-1])

    def test_ai_pull_progress(self):
        import robosim_ai

        lines = [b'{"status": "pulling manifest"}\n']
        for done in range(0, 1001, 5):
            event = {"status": "pulling a1", "digest": "sha256:a1", "total": 1000}
            lines.append((json.dumps({**event, "completed": done}) + "\n").encode())
        lines.append(b'{"status": "pulling b2", "digest": "sha256:b2", "total": 1000, '
                     b'"completed": 1000}\n')
        lines += [b"\n", b'{"status": "verifying sha256 digest"}\n', b'{"status": "success"}\n']
        said = []
        self.assertTrue(robosim_ai._pull_progress(lines, "qwen2.5-coder:7b", said.append))
        self.assertEqual(said[0], "Downloading qwen2.5-coder:7b: 0%")
        self.assertEqual(said[-1], "Done: qwen2.5-coder:7b")
        percents = [int(s.rsplit(" ", 1)[1][:-1]) for s in said[:-1]]
        self.assertEqual(percents[-1], 100)
        self.assertTrue(all(b - a >= 2 for a, b in zip(percents, percents[1:])))
        with self.assertRaisesRegex(RuntimeError, "file does not exist"):
            robosim_ai._pull_progress([b'{"error": "file does not exist"}'], "m", said.append)
        with self.assertRaisesRegex(RuntimeError, "stopped"):
            robosim_ai._pull_progress([b'{"status": "pulling"}'], "m", said.append)
        # Without Ollama, it says how to get it.
        closed = socket.create_server(("127.0.0.1", 0))
        port = closed.getsockname()[1]
        closed.close()
        with self.assertRaisesRegex(RuntimeError, "ollama.com"):
            robosim_ai.pull("m", f"http://127.0.0.1:{port}/v1")

    def test_finds_a_crate(self):
        with robosim.Simulation("amr", "warehouse") as sim:
            crate = robosim.find(sim, "the crate")
            self.assertIsNotNone(crate)
            self.assertEqual(crate.name, "crate")
            x, y, _ = sim.robot.position
            cx, cy, _ = crate.position
            self.assertLess(math.hypot(cx - x, cy - y), 1.5)
            # What is not there is not found, and that is no error.
            self.assertIsNone(robosim.find(sim, "unicorn", places=False))

    def test_robot_finds_and_stays(self):
        scene = (
            'name = "Crate behind"\nfloor = [12.0, 12.0]\n\n[[box]]\npos = [-3.0, 0.5, 0.25]\n'
            'size = [0.5, 0.5, 0.5]\nmass = 8.0\ncolor = [0.76, 0.58, 0.36]\nname = "crate"\n'
        )
        with robosim.Simulation("amr", scene) as sim:
            crate = sim.robot.find("a crate")
            self.assertIsNotNone(crate)
            self.assertEqual(crate.name, "crate")
            x, y, _ = sim.robot.position
            self.assertLess(math.hypot(x, y), 0.3)
            self.assertIsNone(sim.robot.find("unicorn"))

    def test_says_and_checks_the_voice(self):
        # Without a voice on this computer, the words are printed instead.
        with robosim.Simulation("amr", "empty") as sim:
            sim.robot.say("hello")
            self.assertTrue(sim.step())
        done = subprocess.run(
            [sys.executable, "python/robosim_voice.py", "check"],
            capture_output=True,
            text=True,
            check=True,
        )
        found = json.loads(done.stdout.strip().splitlines()[-1])
        self.assertEqual(set(found), {"listen", "speak", "speaker", "missing"})
        self.assertIsInstance(found["missing"], list)

    def test_reads_sound_files(self):
        import wave

        import robosim_voice

        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "sound.wav"
            with wave.open(str(path), "wb") as w:
                w.setnchannels(2)
                w.setsampwidth(2)
                w.setframerate(8000)
                w.writeframes(struct.pack("<6h", 0, 9, 16384, 9, -16384, 9))
            samples, rate = robosim_voice._read_wav(path)
        self.assertEqual((samples, rate), ([0.0, 0.5, -0.5], 8000))
        self.assertEqual(robosim_voice._resample(samples, 8000, 16000)[:3], [0.0, 0.25, 0.5])

    def test_errors_are_exceptions(self):
        with self.assertRaisesRegex(robosim.RoboSimError, "nobody"):
            robosim.Simulation("nobody")
        with robosim.Simulation("arm6", "empty") as sim:
            with self.assertRaisesRegex(robosim.RoboSimError, "cannot drive"):
                sim.robot.drive(1)
            # And it goes on after a mistake.
            self.assertTrue(sim.step())

    def test_example_wander(self):
        import wander

        with robosim.Simulation("amr", "warehouse", time_limit=60) as sim:
            x, y, _ = sim.robot.position
            self.assertTrue(wander.task(sim, seconds=15))
            # It drove somewhere, without bumping into anything.
            moved_x, moved_y, _ = sim.robot.position
            self.assertGreater(math.hypot(moved_x - x, moved_y - y), 1.0)

    def test_example_patrol(self):
        import patrol

        scene = (
            'name = "Two places"\nfloor = [12.0, 12.0]\n\n[[place]]\nname = "Door"\n'
            'at = [2.0, 0.0, 0.0]\n\n[[place]]\nname = "Window"\nat = [2.0, 2.0, 0.0]\n'
        )
        with robosim.Simulation("amr", scene, time_limit=60) as sim:
            self.assertTrue(patrol.task(sim, rounds=1))
            x, y, _ = sim.robot.position
            self.assertLess(math.hypot(x - 2, y - 2), 0.3)
        # Without places there is nothing to patrol.
        with robosim.Simulation("amr", "empty") as sim:
            self.assertFalse(patrol.task(sim))

    def test_example_follow(self):
        import follow

        with robosim.Simulation("amr", "office", time_limit=60) as sim:
            start_x = sim.robot.position[0]
            self.assertTrue(follow.task(sim, seconds=15))
            # Someone walks along the corridor ahead, and it went after them.
            self.assertGreater(sim.robot.position[0], start_x + 1.0)

    def test_example_map_room(self):
        import map_room

        with robosim.Simulation("amr", "home", time_limit=60) as sim:
            x, y, _ = sim.robot.position
            self.assertTrue(map_room.task(sim, seconds=15))
            back_x, back_y, _ = sim.robot.position
            self.assertLess(math.hypot(back_x - x, back_y - y), 0.3)

    def test_example_pick_place(self):
        import pick_place

        with robosim.Simulation("arm6", "workcell", time_limit=60) as sim:
            self.assertTrue(pick_place.task(sim))
            x, y, z = pick_place.PUT
            for got, want in zip(sim.robot.tool, (x, y, z + pick_place.LIFT)):
                self.assertAlmostEqual(got, want, delta=0.01)
        # Not an arm.
        with robosim.Simulation("amr", "empty") as sim:
            self.assertFalse(pick_place.task(sim))

    def test_example_voice_understands(self):
        # Only what it makes of the words: listening needs a microphone.
        import voice

        places = ["Kitchen", "Dining table"]
        self.assertEqual(voice.understand("Stop.", places), ("stop", None))
        self.assertEqual(voice.understand("", places), ("nothing", None))
        heard = voice.understand("Please go to the kitchen.", places)
        self.assertEqual(heard, ("place", "Kitchen"))
        heard = voice.understand("dining table", places)
        self.assertEqual(heard, ("place", "Dining table"))
        self.assertEqual(voice.understand("Find the plant!", places), ("find", "plant"))

    def test_real_robot(self):
        """robo-sim-node plays the real robot, behind a network connection."""
        node = Path("target/release/robo-sim-node")
        if not node.is_file():
            self.skipTest("robo-sim-node is not built")
        at = "tcp/127.0.0.1:7448"
        command = [str(node), "robots/amr.toml", "scenes/empty.toml", "--listen", at]
        robot = subprocess.Popen(command)
        try:
            with robosim.Connection("amr", at, speed=1.0) as real:
                self.assertTrue(real.robot.real)
                real.robot.navigate_to(1, 0)
                self.assertTrue(real.run_until_done(20))
                x, y, _ = real.robot.position
                self.assertLess(math.hypot(x - 1, y), 0.2)
                with self.assertRaisesRegex(robosim.RoboSimError, "real arm"):
                    real.robot.move_joints({"joint_1": 0})
        finally:
            robot.terminate()
            robot.wait()


    def test_mcp_server_for_chat_apps(self):
        import io

        import robosim_mcp

        class Robot:
            name, real, tool, touching, joints = "amr", False, None, False, {}
            position, heading, status, reason = (1.0, 2.0, 0.0), 0.5, "idle", None
            speed, ranges, places = (0.0, 0.0, 0.0, 0.0), [], {"Dock": (3, 4, 0, None)}
            asked = []

            def drive(self, **speed):
                self.asked.append(("drive", speed))

            def stop(self):
                self.asked.append(("stop",))

        class Sim:
            robot, time, stepped = Robot(), 0.0, 0.0

            def step(self, seconds=0.05):
                self.stepped += seconds
                return True

            def close(self):
                pass

        sim = Sim()
        server = robosim_mcp.Server(connect=lambda: sim)

        def ask(method, ident=1, **params):
            line = json.dumps({"jsonrpc": "2.0", "id": ident, "method": method, "params": params})
            return json.loads(server.handle_line(line))

        def call(name, **arguments):
            return ask("tools/call", name=name, arguments=arguments)["result"]

        answer = ask("initialize", protocolVersion="2025-06-18", capabilities={})
        self.assertEqual(answer["result"]["protocolVersion"], "2025-06-18")
        initialized = '{"jsonrpc": "2.0", "method": "notifications/initialized"}'
        self.assertIsNone(server.handle_line(initialized))
        self.assertEqual(ask("ping")["result"]["resultType"], "complete")
        self.assertEqual(ask("nothing/such")["error"]["code"], -32601)
        tools = ask("tools/list")["result"]["tools"]
        self.assertIn("run_python", [t["name"] for t in tools])
        for tool in tools:
            self.assertTrue(tool["name"] and tool["description"])
            self.assertEqual(tool["inputSchema"]["type"], "object")
        state = json.loads(call("robot_state")["content"][0]["text"])
        self.assertEqual((state["name"], state["position"]), ("amr", [1.0, 2.0, 0.0]))
        # Long drives are cut to 30 seconds, and end with a stop.
        result = call("drive", forward=0.3, seconds=100)
        self.assertFalse(result["isError"])
        self.assertAlmostEqual(sim.stepped, 30.0)
        self.assertEqual(Robot.asked[0], ("drive", {"forward": 0.3, "left": 0, "up": 0, "turn": 0}))
        self.assertEqual(Robot.asked[-1], ("stop",))
        result = call("run_python", code="print(robot.name, sim.time)")
        self.assertFalse(result["isError"])
        self.assertIn("amr 0.0", result["content"][0]["text"])
        result = call("run_python", code="print('before')\n1 / 0")
        self.assertTrue(result["isError"])
        self.assertIn("before", result["content"][0]["text"])
        self.assertIn("ZeroDivisionError", result["content"][0]["text"])
        self.assertTrue(call("fly_to_the_moon")["isError"])
        # Without the app, the chat is told how to turn it on.
        server = robosim_mcp.Server(app="127.0.0.1:1")
        self.assertIn("Let AI chats use Robo-Sim", call("robot_state")["content"][0]["text"])
        printed = io.StringIO()
        with contextlib.redirect_stdout(printed), contextlib.redirect_stderr(io.StringIO()):
            robosim_mcp.main(["--setup", "vscode"])
        config = json.loads(printed.getvalue())["servers"]["robo-sim"]
        self.assertEqual((config["type"], config["command"]), ("stdio", sys.executable))
        self.assertTrue(config["args"][0].endswith("robosim_mcp.py"))
        # A real robot, straight: its settings on one line, and tools that say so.
        printed = io.StringIO()
        with contextlib.redirect_stdout(printed):
            robosim_mcp.main(["--setup", "cursor", "--json", "--real", "tcp/10.0.0.2:7447",
                              "--robot", "unitree_go2"])
        self.assertEqual(len(printed.getvalue().splitlines()), 1)
        config = json.loads(printed.getvalue())["mcpServers"]["robo-sim"]
        self.assertEqual(config["args"][1:], ["--real", "tcp/10.0.0.2:7447", "--robot",
                                              "unitree_go2"])
        server = robosim_mcp.Server(connect=lambda: sim, real="", robot="unitree_go2")
        drive = next(t for t in server.tools() if t["name"] == "drive")
        self.assertIn("REAL ROBOT", drive["description"])

    def test_finds_the_app_by_its_download_names(self):
        saved = sys.platform
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            try:
                sys.platform = "win32"
                self.assertIsNone(robosim._app_in(folder))
                (folder / "robo-sim-windows-arm64.exe").write_text("")
                self.assertEqual(robosim._app_in(folder).name, "robo-sim-windows-arm64.exe")
                sys.platform = "darwin"
                inside = folder / "Robo-Sim.app" / "Contents" / "MacOS"
                inside.mkdir(parents=True)
                (inside / "robo-sim").write_text("")
                self.assertEqual(robosim._app_in(folder), inside / "robo-sim")
                sys.platform = "linux"
                self.assertIsNone(robosim._app_in(folder))
                (folder / "robo-sim").write_text("")
                self.assertEqual(robosim._app_in(folder), folder / "robo-sim")
            finally:
                sys.platform = saved
            # The app's bundle, given as it is, runs the program inside it.
            command = robosim._command(str(folder / "Robo-Sim.app"), None)
            self.assertEqual(command, [str(inside / "robo-sim"), "--serve"])
            # A path that is not there says so, with the path.
            missing = str(folder / "robo-sim.exe")
            with self.assertRaisesRegex(robosim.RoboSimError, "not found at .*robo-sim.exe"):
                robosim.Simulation(program=missing)

    def test_a_program_that_quit_says_so(self):
        with tempfile.TemporaryDirectory() as folder:
            for name, who in (("robo-serve", "robo-serve"), ("robo-sim", "Robo-Sim app")):
                quits = Path(folder) / name
                quits.write_text("#!/usr/bin/env python3\n")
                quits.chmod(0o755)
                # Not a BrokenPipeError from closing: what really happened.
                with self.assertRaisesRegex(robosim.RoboSimError, f"{who} has quit"):
                    robosim.Simulation(program=str(quits), answer_timeout=5)

    def test_things_in_a_picture(self):
        import types

        picture = types.SimpleNamespace(width=100, height=50, depth=None, direction=lambda u: u)

        def detector(_picture):
            return [("red crate", (10, 10, 20, 20), 0.9), robosim.Thing("person", (40, 0, 60, 50))]

        found = robosim._things_in(picture, detector)
        self.assertEqual([t.name for t in found], ["red crate", "person"])
        self.assertEqual(found[1].direction, 50)
        self.assertEqual([t.name for t in robosim._things_in(picture, detector, "CRATE")],
                         ["red crate"])

    def test_several_sensors_of_a_kind_by_name(self):
        rear = {"width": 2, "height": 1, "rgb": base64.b64encode(bytes(6)).decode(),
                "fov": 90.0, "position": [-0.3, 0.0, 0.3], "tilt": 0.0, "yaw": 180.0,
                "name": "rear", "things": []}
        scan = {"time": 0.0, "start": 0.0, "step": 0.1, "ranges": [2.0]}
        sensors = [("camera", "front", True), ("camera", "rear", True),
                   ("lidar", "front", True), ("lidar", "back", True),
                   ("lidar", "side", False), ("range", "left", True),
                   ("range", "right", True)]

        def state_at(now):
            return {
                "time": now, "status": "idle", "real": False, "estimate": None,
                "touching": False, "scan": scan,
                "scans": {"front": scan, "back": dict(scan, ranges=[1.0])},
                "ranges": [{"range": 0.5, "name": "left"}, {"range": -1, "name": "right"}],
                "sensors": [{"kind": k, "name": n, "connected": c} for k, n, c in sensors],
                "picture": rear,
                "thermal": dict(rear, name="front", celsius=None),
            }

        with stand_in_app(state_at) as asked:
            with robosim.Simulation() as sim:
                robot = sim.robot
                listed = [(s.kind, s.name, s.connected) for s in robot.sensors]
                self.assertEqual(listed, sensors)
                picture = robot.camera("rear")
                self.assertEqual(picture.name, "rear")
                # It looks back: what is ahead of it is behind the robot.
                x, _, _ = picture.place(0, 0, 2.0)
                self.assertLess(x, -2.0)
                self.assertGreater(abs(picture.direction(0)), 3.0)
                robot.camera()
                robot.see(camera="rear")
                robot.thermal("front")
                self.assertEqual(robot.lidar().ranges, [2.0])
                self.assertEqual(robot.lidar("back").ranges, [1.0])
                self.assertEqual((robot.range(), robot.range("right")), (0.5, math.inf))
                self.assertEqual(robot.ranges, [0.5, math.inf])
                with self.assertRaisesRegex(robosim.RoboSimError, "no lidar called 'top'"):
                    robot.lidar("top")
                with self.assertRaisesRegex(robosim.RoboSimError, "not connected"):
                    robot.lidar("side")
        named = [r for r in asked if r["do"] in ("look", "feel")]
        self.assertEqual(named, [{"do": "look", "name": "rear"}, {"do": "look"},
                                 {"do": "look", "name": "rear"},
                                 {"do": "feel", "name": "front"}])

    def test_sits_stands_and_moves_the_arm_to_poses(self):
        plan = {"until": 1.0, "failed": None}

        def state_at(now):
            return {
                "time": now, "status": "idle", "real": False, "arm": "carried",
                "position": [0, 0, 0], "tool": [0.4, 0.0, 0.3],
                "steps": 1 if now < plan["until"] else 0, "failed": plan["failed"],
            }

        with stand_in_app(state_at) as asked:
            with robosim.Simulation("amr_arm", "empty") as sim:
                robot = sim.robot
                # It steps until it sits.
                robot.sit()
                self.assertGreaterEqual(sim.time, 1.0)
                robot.stand(wait=False)
                robot.arm.pose("up")
                plan.update(until=10.0, failed="the arm could not get to the pose 'up'")
                with self.assertRaisesRegex(robosim.RoboSimError, "could not get to"):
                    robot.pose("up")
                plan.update(until=1e9, failed=None)
                # Waiting goes by the last answer: one step brings the new plan.
                sim.step(0.1)
                with self.assertRaisesRegex(robosim.RoboSimError, "took longer than 1 seconds"):
                    robot._finish("waiting", timeout=1)
        steps = [r for r in asked if r["do"] != "step"]
        self.assertEqual(steps[1:], [{"do": "sit"}, {"do": "stand"},
                                     {"do": "pose", "name": "up"},
                                     {"do": "pose", "name": "up"}])

    def test_a_real_robots_radar_gas_sound_and_wrist(self):
        # As the app answers for a real robot: what it said last, with what
        # it does not tell left None.
        def state_at(now):
            return {
                "time": now, "status": "idle", "real": True, "arm": "carried",
                "position": [0, 0, 0], "tool": [0.4, 0.0, 0.3],
                "devices": {"lights": {}, "heads": {}, "gps": None, "compass": None,
                            "barometer": None, "touches": {},
                            "force": [1.0, 0.0, -9.8, 0.0, 0.1, 0.0]},
                "radar": {"name": "front", "echoes": [
                    {"range": 2.5, "bearing": 10.0, "closing": None}]},
                "gas": {"kind": "co2", "value": None},
                "sound": {"loudness": 55.5, "bearing": None, "kind": None},
            }

        with stand_in_app(state_at) as asked:
            with robosim.Simulation("amr_arm", "empty") as sim:
                robot = sim.robot
                echo, = robot.radar("front")
                self.assertEqual((echo.range, echo.bearing, echo.closing), (2.5, 10.0, None))
                self.assertIsNone(robot.gas("co2"))
                self.assertEqual(robot.hear(), (55.5, None, None))
                self.assertEqual(robot.arm.force(), (1.0, 0.0, -9.8, 0.0, 0.1, 0.0))
        sensing = [r for r in asked if r["do"] in ("radar", "gas", "sound")]
        self.assertEqual(sensing, [{"do": "radar", "name": "front"},
                                   {"do": "gas", "kind": "co2"}, {"do": "sound"}])

    def test_sits_and_moves_the_arm_in_robo_serve(self):
        with robosim.Simulation("amr_arm", "empty") as sim:
            robot = sim.robot
            # A wheeled robot does not sit, and goes on at once.
            robot.sit()
            robot.stand()
            robot.arm.pose("home")
            with self.assertRaisesRegex(robosim.RoboSimError, "no pose 'wave'"):
                robot.arm.pose("wave")
        with robosim.Simulation("amr", "empty") as sim:
            with self.assertRaisesRegex(robosim.RoboSimError, "no arm"):
                sim.robot.pose("home")

    def test_takes_photos(self):
        def photo(name, width):
            rgb = base64.b64encode(bytes(range(3 * width * 2))).decode()
            return {"width": width, "height": 2, "rgb": rgb, "depth": None, "fov": 60.0,
                    "position": [0, 0, 0], "tilt": 0.0, "name": name, "things": []}

        with tempfile.TemporaryDirectory() as folder:
            captures = Path(folder) / "data" / "captures"

            def state_at(now):
                return {"time": now, "status": "idle", "real": False, "estimate": None,
                        "position": [0, 0, 0], "captures": str(captures),
                        "photos": [photo("front", 4), photo("rear/left", 3)]}

            with stand_in_app(state_at) as asked:
                with robosim.Simulation() as sim:
                    paths = sim.robot.photo()
                    again = sim.robot.photo("rear", "front")
            self.assertEqual(asked[1:], [{"do": "photo"},
                                         {"do": "photo", "cameras": ["rear", "front"]}])
            self.assertEqual(len(set(paths + again)), 4)
            for path in paths + again:
                path = Path(path)
                self.assertEqual(path.parent, captures)
                self.assertTrue(path.name.startswith("Photo "), path.name)
                data = path.read_bytes()
                self.assertEqual(data[:8], b"\x89PNG\r\n\x1a\n")
            # The camera's name, as a file's name can have it.
            self.assertTrue(paths[0].endswith(" - front.png"), paths[0])
            self.assertTrue(paths[1].endswith(" - rear_left.png"), paths[1])
            width, height = struct.unpack(">II", Path(paths[1]).read_bytes()[16:24])
            self.assertEqual((width, height), (3, 2))
            # A name that is taken gets a number.
            taken = robosim._free_file(captures, Path(paths[0]).stem)
            self.assertFalse(taken.exists(), taken)
            self.assertRegex(taken.name, r" \(\d+\)\.png$")

    def test_photos_without_a_data_folder_are_saved_here(self):
        rgb = base64.b64encode(bytes(6)).decode()
        shot = {"width": 1, "height": 2, "rgb": rgb, "fov": 60.0, "position": [0, 0, 0],
                "tilt": 0.0, "name": None, "things": []}

        def state_at(now):
            return {"time": now, "status": "idle", "real": False, "estimate": None,
                    "position": [0, 0, 0], "captures": None, "photos": [shot]}

        here = os.getcwd()
        with tempfile.TemporaryDirectory() as folder:
            os.chdir(folder)
            try:
                with stand_in_app(state_at):
                    with robosim.Simulation() as sim:
                        [path] = sim.robot.photo()
            finally:
                os.chdir(here)
            self.assertEqual(Path(path).parent, Path(folder).resolve() / "captures")
            self.assertTrue(path.endswith(" - camera.png"), path)

    def test_examples_wait_for_a_real_robots_position(self):
        import io
        import types

        import map_room
        import wander

        class Sim:
            time = 0.0

            def step(self, seconds=0.05):
                self.time += seconds
                return True

        scan = types.SimpleNamespace(nearest=lambda *_: 5.0)
        sim = Sim()
        sim.robot = types.SimpleNamespace(
            position=None, estimate=None, heading=None, touching=False, lidar=lambda: scan,
            drive=lambda **_: None, stop=lambda: None, say=print,
        )
        printed = io.StringIO()
        with contextlib.redirect_stdout(printed):
            self.assertFalse(map_room.task(sim, seconds=1))
            self.assertTrue(wander.task(sim, seconds=6))
        self.assertIn("No position from the robot yet", printed.getvalue())
        self.assertIn("No position yet", printed.getvalue())

    def test_ai_custom_service_keeps_other_keys(self):
        import types

        import robosim_ai

        keys = []

        class OpenAI:
            def __init__(self, base_url, api_key):
                keys.append(api_key)

        self.assertEqual(robosim_ai.PROVIDERS["custom"]["key_env"], "ROBO_SIM_AI_KEY")
        fake = types.ModuleType("openai")
        fake.OpenAI = OpenAI
        saved_module = sys.modules.get("openai")
        saved = {k: os.environ.pop(k, None) for k in ("OPENAI_API_KEY", "ROBO_SIM_AI_KEY")}
        sys.modules["openai"] = fake
        os.environ["OPENAI_API_KEY"] = "openai-secret"
        try:
            # An OpenAI key never goes to another company's server.
            robosim_ai._openai_client("custom", "https://elsewhere.example/v1")
            self.assertEqual(keys[-1], "none")
            os.environ["ROBO_SIM_AI_KEY"] = "mine"
            robosim_ai._openai_client("custom", "https://elsewhere.example/v1")
            self.assertEqual(keys[-1], "mine")
            # Only to OpenAI's own address, when it has no key of its own.
            del os.environ["ROBO_SIM_AI_KEY"]
            robosim_ai._openai_client("custom", "https://api.openai.com/v1")
            self.assertEqual(keys[-1], "openai-secret")
        finally:
            for name, value in saved.items():
                os.environ.pop(name, None)
                if value is not None:
                    os.environ[name] = value
            if saved_module is None:
                del sys.modules["openai"]
            else:
                sys.modules["openai"] = saved_module

    def test_ai_gives_other_services_a_summary_of_robosim(self):
        import robosim_ai

        prompts = []

        def ask(system, prompt, provider, *_):
            prompts.append((provider, system, prompt))
            return "```python\nprint(1)\n```"

        saved = robosim_ai._ask
        robosim_ai._ask = ask
        try:
            robosim_ai.write_program("drive", provider="claude")
            robosim_ai.write_program("drive", provider="ollama")
        finally:
            robosim_ai._ask = saved
        source = Path(robosim.__file__).read_text(encoding="utf-8")
        (_, claude_rules, claude), (_, rules, other) = prompts
        # Claude reads all of robosim.py, as before.
        self.assertIn(source, claude)
        self.assertIn("source follows", claude_rules)
        self.assertIn("API follows", rules)
        self.assertLess(len(other), len(claude) / 2)
        summary = robosim_ai._api_summary(source)
        compile(summary, "summary.py", "exec")
        self.assertIn(summary, other)
        for line in ("def navigate_to(self, x, y, z=0.0, heading=None):",
                     "def step(self, seconds=0.05):", "class Simulation(_Program):",
                     "def find(sim, name, detector=None, places=True):"):
            self.assertIn(line, summary)
        self.assertNotIn("def _read_lines", summary)
        self.assertNotIn("self._ask(", summary)

    def test_mcp_progress_and_stopping_slow_code(self):
        import io

        import robosim_mcp

        class Robot:
            name, real, tool, touching, joints = "amr", False, None, False, {}
            position, heading, status, reason = (0.0, 0.0, 0.0), 0.0, "moving", None
            speed, ranges, places = (0.0, 0.0, 0.0, 0.0), [], {}

            def navigate_to(self, x, y, z=0.0, heading=None):
                pass

            def stop(self):
                pass

        class Sim:
            robot, time, closed = Robot(), 0.0, False

            def step(self, seconds=0.05):
                self.time += seconds
                return True

            def close(self):
                self.closed = True

        sim = Sim()
        server = robosim_mcp.Server(connect=lambda: sim)
        sent = []
        server.notify = sent.append
        saved = robosim_mcp._PROGRESS_EVERY
        robosim_mcp._PROGRESS_EVERY = 0.0

        def call(name, meta=None, **arguments):
            params = {"name": name, "arguments": arguments}
            if meta is not None:
                params["_meta"] = meta
            message = {"jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": params}
            return server.handle(message)["result"]

        try:
            call("step", seconds=2)
            self.assertEqual(sent, [])
            call("step", {"progressToken": "p1"}, seconds=2)
            done = [m["params"]["progress"] for m in sent]
            self.assertEqual(done, [0.5, 1.0, 1.5, 2.0])
            self.assertEqual({m["method"] for m in sent}, {"notifications/progress"})
            self.assertEqual({m["params"]["progressToken"] for m in sent}, {"p1"})
            self.assertEqual(sent[-1]["params"]["total"], 2.0)
            # go_to waits less than a minute unless asked.
            sent.clear()
            result = json.loads(call("go_to", {"progressToken": 7}, x=1, y=2)["content"][0]["text"])
            self.assertEqual((result["result"], result["waited_seconds"]), ("timeout", 40.0))
            self.assertTrue(sent)
            # Slow code is stopped, and the connection begins afresh, as the
            # code may have been stopped between a request and its answer.
            sent.clear()
            result = call("run_python", {"progressToken": "p2"},
                          code="import time\nwhile True:\n    time.sleep(0.01)", seconds=1)
            self.assertTrue(result["isError"])
            self.assertIn("longer than 1 seconds", result["content"][0]["text"])
            self.assertTrue(sim.closed)
            self.assertIsNone(server.sim)
        finally:
            robosim_mcp._PROGRESS_EVERY = saved
        # serve: answers and progress go out on stdout, one line each.
        lines = [
            {"jsonrpc": "2.0", "id": 1, "method": "ping"},
            {"jsonrpc": "2.0", "id": 2, "method": "tools/call",
             "params": {"name": "step", "arguments": {"seconds": 1},
                        "_meta": {"progressToken": "s"}}},
        ]
        stdin = io.StringIO("".join(json.dumps(line) + "\n" for line in lines))
        stdout = io.StringIO()
        server = robosim_mcp.Server(connect=lambda: Sim())
        robosim_mcp._PROGRESS_EVERY = 0.0
        try:
            with contextlib.redirect_stdout(io.StringIO()), \
                    contextlib.redirect_stderr(io.StringIO()):
                robosim_mcp.serve(server, stdin, stdout)
        finally:
            robosim_mcp._PROGRESS_EVERY = saved
        out = [json.loads(line) for line in stdout.getvalue().splitlines()]
        self.assertEqual(out[0]["id"], 1)
        self.assertEqual(out[-1]["id"], 2)
        self.assertEqual(out[1]["method"], "notifications/progress")

    def test_mcp_uses_the_ai_chosen_in_the_app(self):
        import robosim_mcp

        with tempfile.TemporaryDirectory() as folder:
            modules = Path(folder) / "programs" / "modules"
            modules.mkdir(parents=True)
            settings = Path(folder) / "settings.toml"
            settings.write_text(
                'theme = "dark"\n\n[ai]\nprovider = "gemini"\nlabel = "Gemini (Google)"\n'
                'local = false\nmodel = "gemini-x"\nbase_url = "http://not-for-gemini"\n'
            )
            (Path(folder) / "ai-keys.toml").write_text('GEMINI_API_KEY = "k\\"1"\n')
            choice = robosim_mcp.ai_choice(modules, {})
            self.assertEqual(choice, ({"provider": "gemini", "model": "gemini-x"},
                                      {"GEMINI_API_KEY": 'k"1'}))
            # Without tomllib, as before Python 3.11.
            saved = sys.modules.get("tomllib")
            sys.modules["tomllib"] = None
            try:
                self.assertEqual(robosim_mcp.ai_choice(modules, {}), choice)
            finally:
                if saved is None:
                    del sys.modules["tomllib"]
                else:
                    sys.modules["tomllib"] = saved
            # The environment comes first, and the app's model is not for others.
            options, _ = robosim_mcp.ai_choice(modules, {"ROBO_SIM_AI_PROVIDER": "ollama"})
            self.assertEqual(options, {"provider": "ollama"})
            settings.write_text('[ai]\nprovider = "ollama"\nbase_url = "http://pc:11434/v1"\n')
            options, _ = robosim_mcp.ai_choice(modules, {"ROBO_SIM_AI_MODEL": "m"})
            self.assertEqual(options, {"provider": "ollama", "base_url": "http://pc:11434/v1",
                                       "model": "m"})
            # Elsewhere, such as the source's python folder: Claude.
            self.assertEqual(robosim_mcp.ai_choice(Path(folder), {}), ({"provider": "claude"}, {}))

        # The saved keys are there while the program is written, and only then.
        import robosim_ai

        seen = []
        saved_choice, saved_write = robosim_mcp.ai_choice, robosim_ai.write_program
        robosim_mcp.ai_choice = lambda: ({"provider": "gemini"}, {"ROBO_SIM_TEST_KEY": "k"})
        robosim_ai.write_program = lambda *a, **o: seen.append(
            (o, os.environ.get("ROBO_SIM_TEST_KEY"))) or "print(1)\n"
        try:
            server = robosim_mcp.Server(connect=lambda: None)
            result = server.call_tool("write_program", {"task": "drive", "robot": "amr"})
        finally:
            robosim_mcp.ai_choice, robosim_ai.write_program = saved_choice, saved_write
        self.assertFalse(result["isError"])
        self.assertEqual(seen, [({"provider": "gemini"}, "k")])
        self.assertNotIn("ROBO_SIM_TEST_KEY", os.environ)

    def test_example_fetch_on_its_own(self):
        env = dict(os.environ, PYTHONPATH="python")
        done = subprocess.run([sys.executable, "examples/fetch.py"], env=env,
                              capture_output=True, text=True, timeout=300)
        self.assertEqual(done.returncode, 0, done.stdout + done.stderr)
        self.assertIn("The crate is at", done.stdout)

    def test_export_run_gives_the_datasets_folder(self):
        def state_at(now):
            return {
                "time": now,
                "status": "idle",
                "touching": False,
                "scan": {"time": now, "ranges": [1.0], "start": 0.0, "step": 0.1},
                "ranges": [],
                "dataset": "/data/datasets/run-1",
            }

        with stand_in_app(state_at) as asked:
            with robosim.Simulation() as sim:
                self.assertEqual(sim.export_run(), "/data/datasets/run-1")
                folder = sim.export_run("Patrol", folder="out", every=2.7)
        self.assertEqual(folder, "/data/datasets/run-1")
        exports = [r for r in asked if r["do"] == "export_run"]
        self.assertEqual(exports, [
            {"do": "export_run", "name": "", "every": 5},
            {"do": "export_run", "name": "Patrol", "every": 2, "folder": os.path.abspath("out")},
        ])

    def test_export_run_says_why_it_cannot(self):
        def state_at(now):
            return {
                "time": now,
                "status": "idle",
                "touching": False,
                "scan": {"time": now, "ranges": [1.0], "start": 0.0, "step": 0.1},
                "ranges": [],
            }

        def refuse(request):
            if request["do"] == "export_run":
                return "There is no run called Patrol."
            return None

        with stand_in_app(state_at, refuse):
            with robosim.Simulation() as sim:
                with self.assertRaises(robosim.RoboSimError) as raised:
                    sim.export_run("Patrol")
                self.assertEqual(str(raised.exception), "There is no run called Patrol.")
                # The connection is still there after a refusal.
                self.assertEqual(sim.time, 0.0)


class PictureTest(unittest.TestCase):
    def test_a_colour_camera_measures_no_distance(self):
        data = {"width": 4, "height": 2, "rgb": base64.b64encode(bytes(24)).decode(),
                "depth": None, "fov": 60.0, "position": [0, 0, 0], "tilt": 0.0,
                "things": [{"name": "crate", "area": [0, 0, 2, 2], "pixels": 4}]}
        picture = robosim.Picture(data, ((0.0, 0.0, 0.0), 0.0), False)
        self.assertIsNone(picture.depth)
        self.assertIsNone(picture.distance(1, 1))
        self.assertIsNone(picture.place(1, 1))
        self.assertEqual(picture.pixel(1, 1), (0, 0, 0))

    def test_a_fisheye_pixel_is_placed_along_its_ray(self):
        depth = struct.pack("<9H", *[2000] * 9)
        data = {"width": 3, "height": 3, "rgb": base64.b64encode(bytes(27)).decode(),
                "depth": base64.b64encode(depth).decode(), "fov": 90.0, "fisheye": True,
                "position": [0.1, 0.0, 0.3], "tilt": 0.0, "things": []}
        picture = robosim.Picture(data, ((0.0, 0.0, 0.0), 0.0), False)
        self.assertTrue(picture.fisheye)
        # The middle pixel looks straight ahead.
        x, y, z = picture.place(1, 1)
        self.assertAlmostEqual(x, 2.1)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(z, 0.3)
        # Half the view, 45 degrees, is 1.5 pixels evenly: the pixel left of
        # the middle is 30 degrees off. Its 2 m are along its ray.
        x, y, z = picture.place(0, 1)
        self.assertAlmostEqual(math.hypot(x - 0.1, y), 2.0)
        self.assertAlmostEqual(math.atan2(y, x - 0.1), math.radians(30))
        self.assertAlmostEqual(picture.direction(0), math.radians(30))
        self.assertAlmostEqual(z, 0.3)
        # A camera without a fisheye lens measures how far ahead: 2 m.
        flat = robosim.Picture(dict(data, fisheye=False), ((0.0, 0.0, 0.0), 0.0), False)
        self.assertAlmostEqual(flat.place(0, 1)[0], 2.1)


class HuggingFaceTest(unittest.TestCase):
    """robosim.HuggingFace with stand-ins for transformers and Pillow, so that
    nothing is downloaded."""

    def picture(self):
        data = {"width": 4, "height": 2, "rgb": base64.b64encode(bytes(24)).decode(),
                "fov": 60.0, "position": [0, 0, 0], "tilt": 0.0, "things": []}
        return robosim.Picture(data, ((0.0, 0.0, 0.0), 0.0), False)

    def stand_ins(self, task, answers):
        asked = []

        class Pipe:
            def __init__(self):
                self.task = task

            def __call__(self, image, **options):
                asked.append((image, options))
                return answers

        transformers = types.ModuleType("transformers")
        transformers.pipeline = lambda model: Pipe()
        image = types.SimpleNamespace(convert=lambda mode: f"picture in {mode}")
        pil = types.ModuleType("PIL")
        pil.Image = types.SimpleNamespace(open=lambda stream: image)
        modules = {"transformers": transformers, "PIL": pil, "PIL.Image": pil.Image}
        return mock.patch.dict(sys.modules, modules), asked

    def test_a_fixed_list_model_gives_things(self):
        box = {"xmin": 1.0, "ymin": 0.0, "xmax": 3.2, "ymax": 2.0}
        answers = [{"label": "chair", "score": 0.9, "box": box},
                   {"label": "cup", "score": 0.1, "box": box}]
        modules, asked = self.stand_ins("object-detection", answers)
        with modules:
            found = robosim.HuggingFace()(self.picture())
        self.assertEqual([(t.name, t.box) for t in found], [("chair", (1, 0, 3, 2))])
        self.assertEqual(asked, [("picture in RGB", {})])

    def test_a_model_that_finds_what_is_named_gets_the_names(self):
        box = {"xmin": 0, "ymin": 0, "xmax": 2, "ymax": 2}
        answers = [{"label": "red crate", "score": 0.5, "box": box}]
        modules, asked = self.stand_ins("zero-shot-object-detection", answers)
        with modules:
            with self.assertRaises(robosim.RoboSimError):
                robosim.HuggingFace("google/owlv2-base-patch16-ensemble")
            finder = robosim.HuggingFace("owl", things=["red crate"])
            found = finder(self.picture())
        self.assertEqual([t.name for t in found], ["red crate"])
        self.assertEqual(asked[0][1], {"candidate_labels": ["red crate"]})

    def test_other_models_are_refused(self):
        modules, _ = self.stand_ins("text-generation", [])
        with modules, self.assertRaises(robosim.RoboSimError):
            robosim.HuggingFace("gpt2")

    def test_without_transformers_it_says_what_to_install(self):
        with mock.patch.dict(sys.modules, {"transformers": None}):
            with self.assertRaisesRegex(robosim.RoboSimError, "pip install transformers"):
                robosim.HuggingFace()


if __name__ == "__main__":
    unittest.main(verbosity=2)
