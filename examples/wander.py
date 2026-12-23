"""A robot with a brain of its own: it drives, and turns away from obstacles.
The same program in a simulation and on the real robot.

    PYTHONPATH=python python3 examples/wander.py
    PYTHONPATH=python python3 examples/wander.py --real tcp/192.168.1.20:7447

It needs a laser scanner. It stops when it bumps into something.
"""

import robosim

#: How long it wanders, in seconds.
SECONDS = 60.0


def task(sim, seconds=SECONDS):
    """Drives, and turns away from obstacles with its laser."""
    robot = sim.robot
    turn = 1.0
    start = sim.time
    end = start + seconds
    while sim.time < end and sim.step(0.1):
        scan = robot.lidar()
        if scan is None:
            # A real robot's first scan takes a moment to come.
            if sim.time - start > 2.0:
                print("This robot has no laser scanner to see obstacles with.")
                robot.stop()
                return False
            continue
        if scan.nearest(0, 1.2) < 1.0:
            robot.drive(turn=turn)
        else:
            robot.drive(forward=0.6)
            turn = 1.0 if scan.nearest(0.8, 1.0) > scan.nearest(-0.8, 1.0) else -1.0
        if robot.touching:
            print("Ouch!")
            break
        if round(sim.time * 10) % 50 == 0:
            if robot.position is None:
                # A real robot says where it is with its odometry.
                print(f"{sim.time:5.1f} s  No position yet: check the robot's odometry topic")
            else:
                x, y, _ = robot.position
                print(f"{sim.time:5.1f} s  x {x:6.2f}  y {y:6.2f}")
    robot.stop()
    sim.step()
    return True


if __name__ == "__main__":
    raise SystemExit(0 if robosim.main(task) else 1)
