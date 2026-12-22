"""An arm picks up the red cube and puts it down in another spot on the
table: the same program in a simulation and on the real arm.

    PYTHONPATH=python python3 examples/pick_place.py
    PYTHONPATH=python python3 examples/pick_place.py --real 192.168.1.30

Positions count from the arm's base, in metres: x forward, y to the left, z
up. They fit the workcell scene. For a real arm, measure where your cube and
table are, set CUBE and PUT, and keep the emergency stop at hand.
"""

import robosim

#: Where the cube is: x, y, and the height of its middle.
CUBE = (0.55, 0.2, 0.13)
#: Where to put it down.
PUT = (0.42, -0.05, 0.135)
#: How high above the table it carries the cube.
LIFT = 0.17


def move(sim, x, y, z, straight=False):
    """Moves the tool there, pointing down, and waits until it is there.
    `straight`: along a straight line, as when it goes down to the cube."""
    sim.robot.move_tool(x, y, z, straight=straight)
    if wait(sim, 20):
        return True
    print(f"Could not get there: {sim.robot.reason or sim.robot.status}")
    if not straight:
        return False
    # Some lines bend the arm into itself on the way. A normal move takes
    # another way, which is fine over short distances like these.
    print("Trying a normal move instead")
    return move(sim, x, y, z)


def wait(sim, seconds):
    """Steps until the arm is there, or cannot get there. Returns whether it
    is there."""
    end = sim.time + seconds
    while sim.time < end and sim.step(0.1):
        if sim.robot.reached:
            return True
        if sim.robot.status == "blocked":
            return False
    return False


def grip(sim, close):
    """Closes the gripper, or opens it, and waits until it is done."""
    sim.robot.grip(close=close)
    return sim.run_until_done(5)


def task(sim):
    """Picks up the red cube and puts it down in another spot."""
    robot = sim.robot
    if robot.tool is None:
        print("This program is for an arm. Choose one, such as arm6.")
        return False
    cube_x, cube_y, cube_z = CUBE
    put_x, put_y, put_z = PUT
    print("Opening the gripper, and going over the cube")
    if not grip(sim, close=False) or not move(sim, cube_x, cube_y, cube_z + LIFT):
        return False
    print("Going down, and taking it")
    if not move(sim, cube_x, cube_y, cube_z, straight=True) or not grip(sim, close=True):
        return False
    print("Lifting it, and carrying it over")
    if not move(sim, cube_x, cube_y, cube_z + LIFT, straight=True):
        return False
    if not move(sim, put_x, put_y, put_z + LIFT):
        return False
    print("Putting it down")
    if not move(sim, put_x, put_y, put_z, straight=True) or not grip(sim, close=False):
        return False
    move(sim, put_x, put_y, put_z + LIFT, straight=True)
    robot.say("The cube is in its new spot.")
    return True


if __name__ == "__main__":
    raise SystemExit(0 if robosim.main(task, robot="arm6", scene="workcell") else 1)
