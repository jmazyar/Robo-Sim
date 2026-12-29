"""Tests python/robosim_missions.py. Run by dev/tests/python/run.sh. Needs no
app, display, network or AI key: a stand-in for the app answers, with a
robot on a floor and one crate in front of it."""

import base64
import contextlib
import io
import json
import math
import os
import socket
import struct
import sys
import tempfile
import threading
import unittest
from pathlib import Path

sys.path.insert(0, "python")
import robosim
import robosim_missions as missions

BROWN = (194, 148, 92)


class World:
    """What the stand-in app simulates: a robot that gets where it is sent
    in one step, and a crate of 0.5 m at `crate`, which its camera sees."""

    def __init__(self, crate=(3.0, 0.0), colour=BROWN):
        self.crate, self.colour = crate, colour
        self.x = self.y = self.heading = self.turn = self.time = 0.0
        self.goal = None
        self.status = "idle"

    def answer(self, request):
        do = request["do"]
        if do == "go":
            self.goal = (request["to"][0], request["to"][1], request.get("heading"))
            self.status = "moving"
        elif do == "drive":
            self.turn, self.goal, self.status = request.get("turn", 0.0), None, "driving"
        elif do == "stop":
            self.turn, self.status = 0.0, "idle"
        elif do == "step":
            seconds = request["seconds"]
            self.time += seconds
            self.heading += self.turn * seconds
            if self.goal:
                self.x, self.y, heading = self.goal
                if heading is not None:
                    self.heading = heading
                self.goal, self.status = None, "reached"
        state = {
            "robot": "AMR", "real": False, "time": self.time, "status": self.status,
            "reason": None, "position": [self.x, self.y, 0.0], "heading": self.heading,
            "estimate": {"position": [self.x, self.y, 0.0], "heading": self.heading},
            "odom": None, "scan": None, "joints": {}, "tool": None, "imu": None,
            "ranges": [], "touching": False, "places": [],
        }
        if do == "look":
            state["picture"] = self.picture()
        return state

    def picture(self, w=160, h=120):
        focal = w / 2 / math.tan(math.radians(30))
        dx, dy = self.crate[0] - self.x, self.crate[1] - self.y
        far = math.hypot(dx, dy)
        bearing = math.remainder(math.atan2(dy, dx) - self.heading, 2 * math.pi)
        rgb = bytearray([120] * (w * h * 3))
        depth = [0] * (w * h)
        things = []
        if abs(bearing) < math.radians(40) and far > 0.3:
            cu = w / 2 - focal * math.tan(bearing)
            half = focal * 0.25 / far
            left, right = max(0, int(cu - half)), min(w, int(cu + half))
            top, bottom = max(0, int(h / 2 - half)), min(h, int(h / 2 + half))
            if right > left and bottom > top:
                for v in range(top, bottom):
                    for u in range(left, right):
                        i = v * w + u
                        rgb[3 * i : 3 * i + 3] = bytes(self.colour)
                        depth[i] = int(far * 1000)
                pixels = (right - left) * (bottom - top)
                things.append({"name": "crate", "area": [left, top, right, bottom],
                               "pixels": pixels})
        return {
            "width": w, "height": h, "rgb": base64.b64encode(bytes(rgb)).decode(),
            "depth": base64.b64encode(struct.pack(f"<{w * h}H", *depth)).decode(),
            "fov": 60.0, "position": [0.0, 0.0, 0.25], "tilt": 0.0, "things": things,
        }


@contextlib.contextmanager
def stand_in_app(**world):
    """A stand-in for the app, a fresh World for each connection."""
    server = socket.create_server(("127.0.0.1", 0))

    def serve(connection):
        here = World(**world)
        with connection, connection.makefile("rw", encoding="utf-8") as stream:
            for line in stream:
                state = here.answer(json.loads(line))
                stream.write(json.dumps({"ok": True, "state": state}) + "\n")
                stream.flush()

    def accept():
        while True:
            try:
                connection, _ = server.accept()
            except OSError:
                return
            threading.Thread(target=serve, args=(connection,), daemon=True).start()

    threading.Thread(target=accept, daemon=True).start()
    os.environ["ROBO_SIM_APP"] = f"127.0.0.1:{server.getsockname()[1]}"
    try:
        yield
    finally:
        os.environ.pop("ROBO_SIM_APP", None)
        server.close()


def picture(w=160, h=120, box=None, colour=(230, 200, 40), background=60, blur=0):
    """A made-up camera picture with a box of `colour`, its edges blurred
    over `blur` pixels."""
    rgb = bytearray()
    for v in range(h):
        for u in range(w):
            share = 0.0
            if box:
                left, top, right, bottom = box
                out = max(left - u, u - (right - 1), top - v, v - (bottom - 1), 0)
                share = 1.0 if out == 0 else max(0.0, 1.0 - out / blur) if blur else 0.0
            rgb += bytes(int(background + (c - background) * share) for c in colour)
    data = {"width": w, "height": h, "rgb": base64.b64encode(bytes(rgb)).decode(),
            "fov": 60.0, "position": [0, 0, 0], "tilt": 0.0, "things": []}
    return robosim.Picture(data, ((0.0, 0.0, 0.0), 0.0), False)


class Events:
    def __init__(self):
        self.all = []

    def __call__(self, kind, **values):
        # Each must make one line of JSON.
        line = missions.event_line(kind, **values)
        self.all.append(json.loads(line[len(missions.PREFIX):]))

    def of(self, kind):
        return [e for e in self.all if e["kind"] == kind]


def quiet(_text):
    pass


class Planning(unittest.TestCase):
    def skills_of(self, steps):
        return [s["skill"] for s in steps]

    def test_known_phrasings(self):
        steps = missions.builtin_plan("Find and photograph the red crate.")
        self.assertEqual(self.skills_of(steps), ["find", "approach", "photograph", "report"])
        self.assertEqual(steps[0]["args"], {"thing": "red crate"})
        self.assertEqual(steps[2]["args"]["count"], 3)
        steps = missions.builtin_plan("take 5 photos of the person and come back")
        self.assertEqual(self.skills_of(steps),
                         ["find", "approach", "photograph", "return_home", "report"])
        self.assertEqual(steps[2]["args"]["count"], 5)
        steps = missions.builtin_plan("go to the charger", places=["Charger"])
        self.assertEqual(steps[0], {"skill": "go_to", "args": {"place": "Charger"},
                                    "text": "Go to Charger"})
        self.assertEqual(self.skills_of(missions.builtin_plan("go to the crate")),
                         ["find", "approach", "report"])
        self.assertEqual(self.skills_of(missions.builtin_plan("Return home")),
                         ["return_home", "report"])
        self.assertEqual(self.skills_of(missions.builtin_plan("find the crate, then go back")),
                         ["find", "approach", "return_home", "report"])
        self.assertEqual(self.skills_of(missions.builtin_plan("photograph a person")),
                         ["find", "approach", "photograph", "report"])
        self.assertIsNone(missions.builtin_plan("dance a little"))

    def test_plans_are_checked(self):
        ok = missions.check_steps({"steps": [
            {"skill": "Go-To", "args": {"place": "charger"}},
            {"skill": "photograph", "args": {"thing": "The Crate", "count": 2}},
        ]}, places=["Charger"])
        self.assertEqual(ok[0]["args"], {"place": "Charger"})
        self.assertEqual(ok[1]["args"], {"thing": "crate", "count": 2})
        wrong = [
            [{"skill": "fly_to_moon", "args": {}}],
            [{"skill": "find", "args": {"thing": "crate", "colour": "red"}}],
            [{"skill": "find", "args": {}}],
            [{"skill": "photograph", "args": {"thing": "crate", "count": 99}}],
            [{"skill": "photograph", "args": {"thing": "crate", "count": 1.5}}],
            [{"skill": "go_to", "args": {"place": "Moon"}}],
            [],
        ]
        for steps in wrong:
            with self.assertRaises(ValueError, msg=steps):
                missions.check_steps(steps, places=["Charger"])

    def test_the_ai_is_asked_again_once_then_left(self):
        answers = iter([
            '{"steps": [{"skill": "teleport", "args": {}}]}',
            'Sure! {"steps": [{"skill": "find", "args": {"thing": "crate"}}]}',
        ])
        asked = []

        def ask(system, prompt):
            asked.append(prompt)
            return next(answers)

        steps = missions.ai_plan("find the crate", ask)
        self.assertEqual(self.skills_of(steps), ["find", "report"])
        self.assertIn("teleport", asked[1])
        steps, by = missions.plan("find the crate", lambda s, p: "no idea", say=quiet)
        self.assertEqual((self.skills_of(steps), by), (["find", "approach", "report"],
                                                        "built-in"))

    def test_skills_print_as_json(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            missions._main(["--skills"])
        names = [s["name"] for s in json.loads(out.getvalue())]
        self.assertEqual(names, list(missions.SKILLS))


class Refusing(unittest.TestCase):
    def test_what_the_robot_lacks_is_refused(self):
        steps = missions.builtin_plan("go to the charger", places=["Charger"])
        why = missions.check_plan(steps, {"reach": True, "places": False})
        self.assertIn("named places", why)
        self.assertIsNone(missions.check_plan(steps, {"reach": True, "places": True}))

    def test_a_real_robot_without_a_detector_refuses(self):
        class Robot:
            real, name, tool, places = True, "Rover", None, {}
            estimate, position, heading = ((0.0, 0.0, 0.0), 0.0), (0.0, 0.0, 0.0), 0.0

            def stop(self):
                pass

        class Sim:
            robot, time, _names = Robot(), 0.0, None

        events = Events()
        with tempfile.TemporaryDirectory() as data:
            result = missions.Mission(Sim(), "find and photograph the crate", data=data,
                                      emit=events, say=quiet).run()
            self.assertTrue((Path(result["folder"]) / "report.md").is_file())
        self.assertFalse(result["ok"])
        self.assertIn("recognizes things", events.of("refused")[0]["reason"])
        self.assertEqual(events.all[-1]["kind"], "done")
        self.assertEqual(events.of("step"), [])

    def test_a_real_robot_that_only_listens_refuses(self):
        class Robot:
            real, name, tool = True, "Rover", None
            places = {"Charger": (1.0, 0.0, 0.0, None)}
            estimate, position, heading = ((0.0, 0.0, 0.0), 0.0), (0.0, 0.0, 0.0), 0.0
            # As the app says of a real robot that only listens.
            _state = {"real": True, "driving": False}

            def __init__(self):
                self.done = []

            def stop(self):
                self.done.append("stop")

            def navigate_to(self, *args, **kwargs):
                self.done.append("go")

        class Sim:
            time, _names = 0.0, None

            def __init__(self):
                self.robot = Robot()

        events, sim = Events(), Sim()
        with tempfile.TemporaryDirectory() as data:
            result = missions.Mission(sim, "go to Charger", data=data, emit=events,
                                      say=quiet).run()
        self.assertFalse(result["ok"])
        self.assertIn("only listens", events.of("refused")[0]["reason"])
        self.assertEqual(events.of("step"), [])
        self.assertNotIn("go", sim.robot.done)
        self.assertTrue(missions.may_drive(type("Free", (), {"_state": {"driving": True}})()))
        self.assertTrue(missions.may_drive(object()))


class Memories(unittest.TestCase):
    def test_sightings_merge_and_write_whole(self):
        with tempfile.TemporaryDirectory() as data:
            file = Path(data) / "memory.json"
            file.write_text(json.dumps({"version": 1, "scenes": {"home": [
                {"name": "cup", "x": 1, "y": 1, "z": 0, "time": 1, "seen": 1, "count": 1}]}}))
            memory = missions.Memory(file, "warehouse")
            _, new = memory.note("crate", (3.0, 0.0, 0.25), 1.0)
            _, moved = memory.note("crate", (3.2, 0.1, 0.25), 2.0)
            memory.note("crate", (9.0, 0.0, 0.25), 3.0)
            memory.note("person", (3.0, 0.0, 0.9), 3.0)
            self.assertTrue(new)
            self.assertFalse(moved)
            crates = memory.recall("crates")
            self.assertEqual([c["count"] for c in crates], [2, 1])
            self.assertAlmostEqual(crates[0]["x"], 3.1, places=2)
            self.assertEqual(crates[0]["time"], 2.0)
            memory.save(force=True)
            saved = json.loads(file.read_text())
            self.assertEqual(len(saved["scenes"]["warehouse"]), 3)
            self.assertEqual(saved["scenes"]["home"][0]["name"], "cup")
            self.assertEqual(os.listdir(data), ["memory.json"])
            # A write that fails leaves the old file as it was, and no other.
            before = file.read_text()
            replace = os.replace

            def broken(*_):
                raise OSError("disk full")

            os.replace = broken
            try:
                with self.assertRaises(OSError):
                    missions.write_atomic(file, "half")
            finally:
                os.replace = replace
            self.assertEqual(file.read_text(), before)
            self.assertEqual(os.listdir(data), ["memory.json"])
            off = missions.Memory(file, "warehouse", enabled=False)
            self.assertEqual(off.things, [])

    def test_a_file_that_cannot_be_read_is_kept_aside(self):
        said = []
        with tempfile.TemporaryDirectory() as data:
            file = Path(data) / "memory.json"
            file.write_text("{not json")
            memory = missions.Memory(file, "warehouse", say=said.append)
            self.assertEqual(memory.things, [])
            bad = Path(data) / "memory.json.bad"
            self.assertEqual(bad.read_text(), "{not json")
            self.assertFalse(file.exists())
            self.assertEqual(len(said), 1)
            self.assertIn("memory.json.bad", said[0])
            memory.note("crate", (3.0, 0.0, 0.25), 1.0)
            memory.save(force=True)
            saved = json.loads(file.read_text())
            self.assertEqual(saved["scenes"]["warehouse"][0]["name"], "crate")
            self.assertEqual(bad.read_text(), "{not json")

    def test_a_file_that_cannot_be_written_is_said_once(self):
        said = []
        with tempfile.TemporaryDirectory() as data:
            # Its folder is a file, so it can be neither read nor written.
            (Path(data) / "folder").write_text("")
            memory = missions.Memory(Path(data) / "folder" / "memory.json", "warehouse",
                                     say=said.append)
            memory.note("crate", (3.0, 0.0, 0.25), 1.0)
            memory.save(force=True)
            memory.note("crate", (3.0, 0.0, 0.25), 2.0)
            memory.save(force=True)
        self.assertEqual(len(said), 1)
        self.assertIn("Could not save memory.json", said[0])

    def test_scene_keys(self):
        self.assertEqual(missions.scene_key("/data/scenes/warehouse.toml"), "warehouse")
        self.assertEqual(missions.scene_key("warehouse"), "warehouse")
        self.assertEqual(missions.scene_key("home", "robots/go2.toml", real=True), "real:go2")


class Photos(unittest.TestCase):
    def test_quality(self):
        good, problems = missions.photo_quality(picture(box=(50, 35, 110, 85)), (50, 35, 110, 85))
        self.assertGreaterEqual(good, missions.GOOD, problems)
        self.assertEqual(problems, [])
        small, problems = missions.photo_quality(picture(box=(77, 57, 83, 63)), (77, 57, 83, 63))
        self.assertLess(small, missions.GOOD)
        self.assertIn("too small", problems)
        side, problems = missions.photo_quality(picture(box=(0, 40, 40, 80)), (0, 40, 40, 80))
        self.assertIn("not centred", problems)
        self.assertIn("cut off at the edge", problems)
        dark = picture(box=(50, 35, 110, 85), colour=(30, 25, 20), background=10)
        _, problems = missions.photo_quality(dark, (50, 35, 110, 85))
        self.assertIn("too dark", problems)
        blurred = picture(box=(50, 35, 110, 85), blur=12)
        score, problems = missions.photo_quality(blurred, (50, 35, 110, 85))
        self.assertIn("blurred", problems)
        self.assertLess(score, good)
        self.assertEqual(missions.photo_quality(picture(), None), (0.0, ["not in the picture"]))

    def test_the_truth_keeps_colours(self):
        shot = picture(box=(50, 35, 110, 85), colour=BROWN)
        shot._named = [("crate", [50, 35, 110, 85], 3000)]
        truth = missions._truth(shot)
        self.assertEqual(truth[0][:2], ["crate", [50, 35, 110, 85]])
        self.assertIn("brown", truth[0][2])
        self.assertNotIn("red", truth[0][2])
        result = {"photos": [{"box": [52, 37, 108, 83], "truth": truth}]}
        self.assertEqual(missions.judge("crate", result, True)[0], "found")
        self.assertEqual(missions.judge("brown crate", result, True)[0], "found")
        # A photo of a brown crate is no photo of a red one.
        self.assertEqual(missions.judge("red crate", result, True)[0], "wrong")

    def test_colours(self):
        self.assertTrue(missions.colour_matches(BROWN, "brown crate"))
        self.assertFalse(missions.colour_matches(BROWN, "red crate"))
        self.assertTrue(missions.colour_matches((200, 30, 30), "red crate"))
        self.assertTrue(missions.name_matches("crate", "red crates"))
        self.assertFalse(missions.name_matches("shelf", "crate"))


class Lines(unittest.TestCase):
    def test_event_lines(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            missions.emit("step", index=0, state="done", note="ok")
            missions.emit("photo", path="missions/a/photo-1.png", thing="crate",
                          score=float("nan"))
        lines = out.getvalue().splitlines()
        self.assertEqual(lines[0], '@mission {"kind":"step","index":0,"state":"done","note":"ok"}')
        self.assertIsNone(json.loads(lines[1][len("@mission "):])["score"])


class Running(unittest.TestCase):
    def test_find_and_photograph(self):
        events = Events()
        with tempfile.TemporaryDirectory() as data, stand_in_app():
            with robosim.Simulation("amr", "warehouse") as sim:
                result = missions.run(sim, "find and photograph the crate", data=data,
                                      scene="/data/scenes/warehouse.toml", photos=2,
                                      emit=events, say=quiet)
            self.assertTrue(result["ok"], result["summary"])
            plan = events.of("plan")[0]
            self.assertEqual(plan["by"], "built-in")
            skills = [s["skill"] for s in plan["steps"]]
            self.assertEqual(skills, ["find", "approach", "photograph", "report"])
            for index in range(len(skills)):
                states = [e["state"] for e in events.of("step") if e["index"] == index]
                self.assertEqual(states, ["running", "done"])
            photos = events.of("photo")
            self.assertEqual(len(photos), 2)
            for photo in photos:
                self.assertTrue((Path(data) / photo["path"]).is_file())
                self.assertGreaterEqual(photo["score"], missions.GOOD)
            self.assertEqual(events.of("seen")[0]["name"], "crate")
            report = Path(data) / events.of("report")[0]["path"]
            self.assertIn("photo-1.png", report.read_text())
            self.assertEqual(json.loads((report.parent / "plan.json").read_text())["ok"], True)
            self.assertEqual(events.all[-1], {"kind": "done", "ok": True,
                                              "summary": result["summary"]})
            memory = json.loads((Path(data) / "memory.json").read_text())
            crate = memory["scenes"]["warehouse"][0]
            self.assertEqual(crate["name"], "crate")
            self.assertLess(math.hypot(crate["x"] - 3.0, crate["y"]), 0.5)
            # The next time, it looks where it saw one first.
            again = Events()
            with robosim.Simulation() as sim:
                missions.run(sim, "find the crate", data=data, scene="warehouse",
                             emit=again, say=quiet)
            self.assertEqual(again.all[-1]["ok"], True)

    def test_a_failed_step_skips_the_rest(self):
        events = Events()
        with tempfile.TemporaryDirectory() as data, stand_in_app():
            with robosim.Simulation() as sim:
                result = missions.run(sim, "find and photograph the red crate and come back",
                                      data=data, memory=False, emit=events, say=quiet)
            self.assertFalse(os.path.exists(Path(data) / "memory.json"))
        self.assertFalse(result["ok"])
        last = {e["index"]: e["state"] for e in events.of("step")}
        self.assertEqual(last, {0: "failed", 1: "skipped", 2: "skipped", 3: "done", 4: "done"})
        self.assertEqual(events.of("photo"), [])

    def test_mission_tests_judge_each_run(self):
        events = Events()
        with tempfile.TemporaryDirectory() as data, stand_in_app():
            scene = Path(data) / "crates.toml"
            scene.write_text('name = "Crates"\n[[box]]\nsize = [0.5, 0.5, 0.5]\n'
                             'color = [0.76, 0.58, 0.36]\nname = "crate"\n'
                             '[[place]]\nname = "Red crate corner"\n')
            counts = missions.run_tests("find and photograph the crate", 2, scene=str(scene),
                                        photos=1, data=data, emit=events, say=quiet,
                                        simulation=lambda seed: robosim.Simulation())
            self.assertEqual(counts["found"], 2)
            tested = events.of("tested")[0]
            self.assertEqual((tested["runs"], tested["found"], tested["errors"]), (2, 2, 0))
            self.assertTrue((Path(data) / tested["path"]).is_file())
            self.assertEqual([e["seed"] for e in events.of("test")], [1, 2])
            counts = missions.run_tests("find the red crate", 1, scene=str(scene), data=data,
                                        emit=events, say=quiet,
                                        simulation=lambda seed: robosim.Simulation())
            self.assertEqual(counts["rightly not found"], 1)

    def test_a_memory_that_cannot_be_saved_is_no_failure(self):
        events, said = Events(), []
        write = missions.write_atomic

        def broken(path, text):
            if Path(path).name == "memory.json":
                raise OSError("disk full")
            write(path, text)

        missions.write_atomic = broken
        try:
            with tempfile.TemporaryDirectory() as data, stand_in_app():
                with robosim.Simulation() as sim:
                    result = missions.run(sim, "find the crate", data=data, emit=events,
                                          say=said.append)
                folder = Path(result["folder"])
                self.assertTrue((folder / "report.md").is_file())
                self.assertTrue((folder / "plan.json").is_file())
        finally:
            missions.write_atomic = write
        self.assertTrue(result["ok"], result["summary"])
        self.assertEqual(sum("Could not save memory.json" in s for s in said), 1)
        self.assertEqual(events.all[-1]["kind"], "done")

    def test_an_unexpected_error_still_says_done(self):
        out, run, argv = io.StringIO(), missions.run, sys.argv

        def broken(*_, **__):
            raise KeyError("oops")

        missions.run = broken
        try:
            with stand_in_app(), contextlib.redirect_stdout(out), \
                    contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as stopped:
                    missions._main(["--mission", "find the crate", "--no-memory"])
        finally:
            missions.run, sys.argv = run, argv
        self.assertTrue(stopped.exception.code)
        last = out.getvalue().strip().splitlines()[-1]
        done = json.loads(last[len(missions.PREFIX):])
        self.assertEqual((done["kind"], done["ok"]), ("done", False))
        self.assertIn("oops", done["summary"])

    def test_places_are_judged_by_getting_there(self):
        steps = missions.builtin_plan("go to the charger and come back", places=["Charger"])
        done = {"state": "done", "note": ""}
        result = {"steps": steps, "results": [done, done, done], "ok": True}
        self.assertEqual(missions.judge_places(result)[0], "found")
        failed = {"state": "failed", "note": "blocked"}
        result = {"steps": steps, "results": [failed, done, done], "ok": False}
        outcome, note = missions.judge_places(result)
        self.assertEqual(outcome, "not found")
        self.assertIn("Charger", note)
        # Refused before it started: no results at all.
        self.assertEqual(missions.judge_places({"steps": steps, "results": []})[0],
                         "not found")

    def test_judging(self):
        truth = [["crate", [10, 10, 50, 50]]]
        photo = {"photos": [{"box": [12, 12, 48, 48], "truth": truth}]}
        self.assertEqual(missions.judge("crate", photo, True)[0], "found")
        self.assertEqual(missions.judge("person", photo, True)[0], "wrong")
        self.assertEqual(missions.judge("crate", {"photos": []}, True)[0], "not found")
        self.assertEqual(missions.judge("crate", {"photos": []}, False)[0],
                         "rightly not found")


if __name__ == "__main__":
    unittest.main(verbosity=2)
