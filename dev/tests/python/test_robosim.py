"""Run by dev/tests/python/run.sh, in a container with nothing but Python."""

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
import unittest
from pathlib import Path

sys.path.insert(0, "python")
import robosim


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


if __name__ == "__main__":
    unittest.main(verbosity=2)
