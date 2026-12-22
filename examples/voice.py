"""Does what you tell it: say a place, such as "kitchen", and it goes there;
say a thing, such as "find the plant", and it looks for it. Say "stop" to
end. The same program in a simulation and on the real robot.

    PYTHONPATH=python python3 examples/voice.py
    PYTHONPATH=python python3 examples/voice.py --real tcp/192.168.1.20:7447 --scene home

Listening needs robosim_voice.py beside robosim.py, and
`pip install sounddevice faster-whisper`. The robot listens with its own
microphone if it has one, or else with the computer's.

On the real robot, --scene gives it the places, and finding things needs a
detector: see fetch.py.
"""

import robosim

#: Words that end the program.
STOP = ("stop", "quit", "goodbye", "bye")
#: Words before a place or a thing, which are left out.
OPENINGS = ("please", "go to", "drive to", "walk to", "go", "find", "look for", "fetch")


def understand(words, places):
    """What the heard words ask for: ("stop", None), ("place", its name),
    ("find", a thing), or ("nothing", None)."""
    text = words.lower().strip(" .!?,")
    if not text:
        return "nothing", None
    if text in STOP or text.split()[0] in STOP:
        return "stop", None
    # "Please go to the kitchen." becomes "kitchen".
    changed = True
    while changed:
        changed = False
        for opening in OPENINGS + ("the", "a", "an"):
            if text.startswith(opening + " "):
                text = text[len(opening) :].strip()
                changed = True
    for place in places:
        if place.lower() == text:
            return "place", place
    return "find", text


def task(sim):
    """Goes to the places, or finds the things, that it hears."""
    robot = sim.robot
    places = list(robot.places)
    robot.say("Tell me where to go, or what to find. Say stop to end.")
    if places:
        print("The places: " + ", ".join(places))
    while sim.step():
        print("Listening...")
        try:
            words = robot.listen(seconds=4)
        except robosim.RoboSimError as e:
            print(f"Cannot listen: {e}")
            return False
        what, name = understand(words, places)
        if what == "nothing":
            continue
        print(f"Heard: {words}")
        if what == "stop":
            robot.say("Goodbye.")
            return True
        if what == "place":
            robot.say(f"Going to {name}.")
            robot.go_to(name)
            if sim.run_until_done(120):
                robot.say(f"I am at {name}.")
            else:
                robot.say(f"I could not get to {name}.")
        else:
            robot.say(f"Looking for the {name}.")
            if robosim.find(sim, name) is not None:
                robot.say(f"Here is the {name}.")
            else:
                robot.say(f"I did not find a {name}.")
    return True


if __name__ == "__main__":
    raise SystemExit(0 if robosim.main(task, scene="home") else 1)
