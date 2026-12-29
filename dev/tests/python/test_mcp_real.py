"""Tests how robosim_mcp.py answers for the app's real robots, without the app.

    PYTHONPATH=python python3 dev/tests/python/test_mcp_real.py
"""

import json
import unittest

import robosim
import robosim_mcp


class Robot:
    name, real, tool, touching, joints = "amr", True, None, False, {}
    position, heading, status, reason = (0.0, 0.0, 0.0), 0.0, "idle", None
    speed = (0.0, 0.0, 0.0, 0.0)

    def drive(self, **_speed):
        raise robosim.RoboSimError(
            "'main' is not heard, so nothing but stop is sent to it until it is heard again"
        )

    def stop(self):
        pass


class Sim:
    robot, time = Robot(), 0.0

    def reset(self, seed=None):
        raise AssertionError("a real robot was reset")

    def close(self):
        pass


def call(server, name, **arguments):
    line = json.dumps(
        {"jsonrpc": "2.0", "id": 1, "method": "tools/call",
         "params": {"name": name, "arguments": arguments}}
    )
    result = json.loads(server.handle_line(line))["result"]
    return result["isError"], result["content"][0]["text"]


class RealRobotsInTheApp(unittest.TestCase):
    def test_what_only_a_simulation_does_is_refused(self):
        sim = Sim()
        robosim_mcp._only_simulated(sim)
        for refused in (sim.reset, sim.set_faults, sim.carry):
            with self.assertRaisesRegex(robosim.RoboSimError, "only a simulation"):
                refused()
        failed, text = call(robosim_mcp.Server(connect=lambda: sim), "reset")
        self.assertTrue(failed)
        self.assertIn("cannot be reset", text)

    def test_a_robot_that_is_not_heard_is_said_plainly(self):
        server = robosim_mcp.Server(connect=Sim)
        failed, text = call(server, "drive", forward=0.1, seconds=1)
        self.assertTrue(failed)
        self.assertIn("is not heard", text)
        self.assertIn("emergency stop", text)
        # Still connected: the app is there, the robot is not heard.
        self.assertIsNotNone(server.sim)

    def test_a_refusal_of_the_app_is_passed_on(self):
        def refused():
            raise robosim.RoboSimError(
                "Real robots are connected, and chat apps may not use them: turn on Let chat "
                "apps drive the real robots in the app's AI settings first."
            )

        failed, text = call(robosim_mcp.Server(connect=refused), "robot_state")
        self.assertTrue(failed)
        self.assertIn("Let chat apps drive the real robots", text)
        self.assertNotIn(robosim_mcp.HOW_TO_TURN_ON, text)


if __name__ == "__main__":
    unittest.main()
