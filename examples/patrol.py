"""Goes to the scene's places one after the other, a few rounds, and says
where it is: the same program in a simulation and on the real robot.

    PYTHONPATH=python python3 examples/patrol.py
    PYTHONPATH=python python3 examples/patrol.py --real tcp/192.168.1.20:7447 --scene office

The places come from the scene, such as Reception or Kitchen in the office.
On the real robot, --scene gives it the places, at their positions on its
map. An arm goes to its places too: with its tool.
"""

import robosim

#: How many times it goes round all the places.
ROUNDS = 2


def task(sim, rounds=ROUNDS):
    """Visits the scene's places in turn, and says where it is."""
    robot = sim.robot
    places = list(robot.places)
    if not places:
        print("The scene has no places. On the real robot, name one with --scene.")
        return False
    for round_number in range(1, rounds + 1):
        print(f"Round {round_number} of {rounds}")
        for place in places:
            print(f"Going to {place}")
            robot.go_to(place)
            # Wait until it is there, for at most two minutes.
            if sim.run_until_done(120):
                robot.say(f"I am at {place}.")
            else:
                print(f"Could not get to {place}: {robot.reason or robot.status}")
    robot.say("The patrol is done.")
    return True


if __name__ == "__main__":
    raise SystemExit(0 if robosim.main(task, scene="office") else 1)
