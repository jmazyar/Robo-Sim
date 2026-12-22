"""Follows the nearest person and keeps a distance: the same program in a
simulation and on the real robot. It stops when it has lost them.

    PYTHONPATH=python python3 examples/follow.py
    PYTHONPATH=python python3 examples/follow.py --real tcp/192.168.1.20:7447

In the office, someone walks along the corridor in front of the robot.

In a simulation, the robot recognizes people by their names. On the real
robot it uses YOLO, which knows people: `pip install ultralytics`. How far
the person is comes from the depth camera; without one, the robot only
turns to face them.
"""

import robosim

#: How far to stay behind the person, in metres.
KEEP = 1.2
#: How fast it may drive, in m/s.
FASTEST = 0.8
#: After this many seconds without seeing anyone, it gives up.
LOST = 5.0
#: How long it follows at most, in seconds.
SECONDS = 120.0


def task(sim, seconds=SECONDS):
    """Follows the nearest person and stops when it has lost them."""
    robot = sim.robot
    detector = robosim.Yolo() if robot.real else None
    seen_at = sim.time  # when it last saw someone
    turn = 0.0  # which way they went, to look there
    followed = False
    end = sim.time + seconds
    while sim.time < end and sim.step(0.2):
        people = robot.see(detector, name="person")
        if not people:
            if sim.time - seen_at > LOST:
                break
            # Turn slowly the way they went, to find them again.
            robot.drive(turn=0.5 if turn >= 0 else -0.5)
            continue
        person = people[0]  # the nearest one
        if not followed:
            robot.say("I see you. I will follow you.")
            followed = True
        seen_at = sim.time
        # Turn towards them: the more to the side, the faster.
        turn = 1.5 * person.direction
        forward = 0.0
        if person.distance is not None:
            # Faster when further away, and back off when too near.
            forward = max(-0.3, min(FASTEST, 0.8 * (person.distance - KEEP)))
        # The laser, if it has one, keeps it from driving into something.
        scan = robot.lidar()
        if scan is not None and scan.nearest(0, 0.6) < 0.5:
            forward = min(forward, 0.0)
        robot.drive(forward=forward, turn=turn)
    robot.stop()
    sim.step()
    if not followed:
        robot.say("I do not see anyone to follow.")
    elif sim.time - seen_at > LOST:
        robot.say("I have lost you, so I stop here.")
    else:
        robot.say("That is enough following for now.")
    return followed


if __name__ == "__main__":
    raise SystemExit(0 if robosim.main(task, scene="office") else 1)
