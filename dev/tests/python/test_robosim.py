"""Run by dev/tests/python/run.sh, in a container with nothing but Python."""

import math
import sys
import unittest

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
            sim.robot.move_joints({"joint_1": 1.0}, seconds=1)
            sim.step(1.5)
            self.assertAlmostEqual(sim.robot.joints["joint_1"], 1.0, delta=0.01)

    def test_drone(self):
        with robosim.Simulation("quadcopter", "empty") as sim:
            sim.robot.navigate_to(2, 1, 1.5)
            self.assertTrue(sim.run_until_done(30))
            self.assertAlmostEqual(sim.robot.position[2], 1.5, delta=0.1)

    def test_errors_are_exceptions(self):
        with self.assertRaisesRegex(robosim.RoboSimError, "nobody"):
            robosim.Simulation("nobody")
        with robosim.Simulation("arm6", "empty") as sim:
            with self.assertRaisesRegex(robosim.RoboSimError, "cannot drive"):
                sim.robot.drive(1)
            # And it goes on after a mistake.
            self.assertTrue(sim.step())


if __name__ == "__main__":
    unittest.main(verbosity=2)
