"""Drives around a room for a while, so that its laser draws the map, and
then goes back to where it started: the same program in a simulation and
on the real robot.

    PYTHONPATH=python python3 examples/map_room.py
    PYTHONPATH=python python3 examples/map_room.py --real tcp/192.168.1.20:7447

It drives straight ahead and turns away from walls, as wander.py does. Watch
the map grow in the app while it drives. It needs a laser scanner.
"""

import robosim

#: How long it drives around, in seconds.
SECONDS = 90.0
#: How fast it drives, in m/s.
SPEED = 0.5
#: How near a wall may come before it turns away, in metres.
NEAR = 0.8


def task(sim, seconds=SECONDS):
    """Drives around so that the map gets drawn, then goes back to the start."""
    robot = sim.robot
    sim.step(0.5)  # a real robot's first scan takes a moment to come
    if robot.lidar() is None:
        print("This robot has no laser scanner to draw the map with.")
        return False
    # Remember where it started, as its own program sees it. A real robot
    # says where it is a moment after it was connected.
    for _ in range(30):
        if robot.estimate or robot.position is not None:
            break
        sim.step(0.1)
    else:
        print("No position from the robot yet: check its odometry topic.")
        return False
    (x, y, _), heading = robot.estimate or (robot.position, robot.heading)
    print(f"Starting at x {x:.1f}, y {y:.1f}")
    turn = 1.0
    end = sim.time + seconds
    while sim.time < end and sim.step(0.1):
        scan = robot.lidar()
        if robot.touching:
            # Bumped into something: back off a little.
            robot.drive(forward=-0.2)
        elif scan.nearest(0, 1.2) < NEAR:
            # A wall ahead: turn away from it, on the spot.
            robot.drive(turn=turn)
        else:
            robot.drive(forward=SPEED)
            # Next time, turn to the side with more room.
            turn = 1.0 if scan.nearest(0.8, 1.0) > scan.nearest(-0.8, 1.0) else -1.0
    robot.stop()
    robot.say("I have looked around. Going back to the start.")
    robot.navigate_to(x, y, heading=heading)
    if not sim.run_until_done(120):
        print(f"Could not get back: {robot.reason or robot.status}")
        return False
    robot.say("I am back where I started.")
    return True


if __name__ == "__main__":
    raise SystemExit(0 if robosim.main(task, scene="home") else 1)
