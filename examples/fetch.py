"""Looks for a crate, goes to it, and stops in front of it: the same program
in a simulation and on the real robot.

    PYTHONPATH=python python3 examples/fetch.py
    PYTHONPATH=python python3 examples/fetch.py --real tcp/192.168.1.20:7447

In a simulation, the robot recognizes the scene's things by their names. On
the real robot it finds the crate by its colour instead: set CRATE to your
crate's, or use robosim.Yolo() or robosim_ai.Finder("crate").
"""

import robosim

#: The crate's colour on the real robot: red, green and blue.
CRATE = (194, 148, 92)
#: Where to look from when no crate is in sight, in the robot's map. These
#: suit the warehouse scene: change them for your own place.
LOOKOUTS = [(-2.0, -6.0), (6.0, -6.0)]


def look_around(sim, detector):
    """Turns once around, a little at a time, and returns the nearest crate
    in sight, or None."""
    for _ in range(8):
        found = [t for t in sim.robot.see(detector, name="crate") if t.position]
        if found:
            return found[0]
        sim.robot.drive(turn=0.8)
        sim.step(1.0)
        sim.robot.stop()
        sim.step(0.3)
    return None


def task(sim):
    """Finds a crate and stops in front of it."""
    detector = robosim.Colors({"crate": CRATE}) if sim.robot.real else None
    for place in [None, *LOOKOUTS]:
        if place:
            print(f"Going to look from {place}")
            sim.robot.navigate_to(*place)
            if not sim.run_until_done(90):
                print(f"Could not get there: {sim.robot.reason or sim.robot.status}")
                continue
        crate = look_around(sim, detector)
        if crate:
            x, y, _ = crate.position
            print(f"A crate {crate.distance:.1f} m away, at x {x:.1f}, y {y:.1f}")
            sim.robot.go_to(crate)
            if sim.run_until_done(60):
                print("In front of the crate.")
                return True
            print(f"Could not get to it: {sim.robot.reason or sim.robot.status}")
    print("No crate found.")
    return False


if __name__ == "__main__":
    raise SystemExit(0 if robosim.main(task) else 1)
