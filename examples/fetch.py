"""Looks for a crate, goes to it, and stops in front of it: the same program
in a simulation and on the real robot.

    PYTHONPATH=python python3 examples/fetch.py
    PYTHONPATH=python python3 examples/fetch.py --real tcp/192.168.1.20:7447 --scene warehouse

robosim.find does the work: the robot looks around, and if no crate is in
sight, it goes to the scene's places and looks around there. On the real
robot, --scene gives it the places, at their positions on its map.

In a simulation, the robot recognizes the scene's things by their names. On
the real robot it finds the crate by its colour instead: set CRATE to your
crate's, or use robosim.Yolo() or robosim_ai.Finder("crate").
"""

import robosim

#: The crate's colour on the real robot: red, green and blue.
CRATE = (194, 148, 92)


def task(sim):
    """Finds a crate and stops in front of it."""
    detector = robosim.Colors({"crate": CRATE}) if sim.robot.real else None
    crate = robosim.find(sim, "crate", detector)
    if crate is None:
        return False
    x, y, _ = crate.position
    print(f"The crate is at x {x:.1f}, y {y:.1f}")
    sim.robot.say("I found the crate.")
    return True


if __name__ == "__main__":
    raise SystemExit(0 if robosim.main(task) else 1)
