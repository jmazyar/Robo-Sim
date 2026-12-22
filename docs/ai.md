# AI: robots that see, and tasks in plain language

A Python program can ask what the robot's camera sees, go to what it found, and be written for you from a task in plain language. The same program runs in the simulation and on the real robot: only the command that starts it changes.

```sh
python fetch.py                                # in the simulation
python fetch.py --real tcp/192.168.1.20:7447   # on the real robot
```

[examples/fetch.py](../examples/fetch.py) looks around for a crate, drives to it, and stops in front of it. In the app, **Find** in the panel does the same for any thing, and the robot can [listen and speak](#talking-to-the-robot). The [Python page](python.md) explains the rest of `robosim`.

In the app, **Program → Tell it what to do…** does all of this in one window: write the task, have the program written, read it, and run it with the robot in the view.

## Seeing things

```python
import robosim

def task(sim):
    """Goes to the nearest crate."""
    crates = sim.robot.see(name="crate")
    if crates:
        print(crates[0].name, crates[0].distance, crates[0].position)
        sim.robot.go_to(crates[0])
        sim.run_until_done(60)

if __name__ == "__main__":
    robosim.main(task)
```

`robot.see()` takes a picture, and a **detector** finds things in it. For each thing it gives:

| | |
| --- | --- |
| `name` | what it is, such as `crate` |
| `box` | the pixels around it: left, top, right, and bottom |
| `score` | how sure the detector is, from 0 to 1 |
| `distance` | how far it is from the camera, in metres, from the depth camera |
| `position` | where it is, x, y, z, in the same coordinates as `navigate_to` |
| `direction` | its direction from straight ahead, in radians: left is positive |

The nearest thing comes first. `see(name="crate")` keeps only things whose name contains "crate". Without a depth camera, `distance` and `position` are None, but `direction` is known, so the robot can still turn towards a thing.

`robot.go_to(thing)` plans a way to the thing and stops 0.8 m before it, facing it. An arm moves its tool to 10 cm above it instead. Wait until `robot.reached`, as for `navigate_to`.

`robot.camera()` gives the picture itself: its colours in `picture.rgb`, the distance of every pixel in `picture.depth`, `picture.save("seen.png")`, and `picture.to_numpy()` for AI libraries.

## Detectors

A detector gets a picture and returns what it recognized. Choose one for each place the program runs:

| Detector | In the simulation | On the real robot | Needs |
| --- | --- | --- | --- |
| `robosim.Names()` | Recognizes the scene's things by their names | — | nothing |
| `robosim.Colors({"crate": (194, 148, 92)})` | Finds patches of a colour | The same | nothing |
| `robosim.Yolo()` | — | Recognizes 80 kinds of everyday things, such as people, chairs, and bottles, or what your own model was trained on | `pip install ultralytics` |
| `robosim_ai.Finder(["red crate", "open door"])` | Finds what you describe in words | The same | `pip install anthropic`, and an Anthropic account |
| A function of your own | Anything | Anything | your choice |

In the simulation, `see()` uses `Names()` unless it is given another detector. A real robot always needs one:

```python
detector = robosim.Colors({"crate": CRATE}) if sim.robot.real else None
crates = sim.robot.see(detector, name="crate")
```

**Why names in the simulation?** Simulated pictures show plain coloured shapes, and a detector trained on photos, such as YOLO, does not recognize a "crate" in a brown box. So in the simulation, things are recognized by the names that the scene gives them, as a well-trained detector would recognize them on the real robot. `Names(miss=0.2, smallest=50)` makes it miss a fifth of them, and everything smaller than 50 pixels, as real detectors do. `Colors` and `Finder` work the same in both places.

**A detector of your own** is any function that takes a picture and returns a list of `robosim.Thing(name, box, score)`, or of tuples `(name, box, score)`:

```python
def red_things(picture):
    model_output = my_model(picture.to_numpy())
    return [(o.label, o.box, o.confidence) for o in model_output]

sim.robot.see(red_things)
```

**Finder** sends each picture to Claude and asks for the things that you describe. It understands descriptions such as "the crate nearest the door" and needs no training, but each picture takes a few seconds, and Claude's use is paid. `Finder(names, model=..., effort="low")` chooses Claude's model and how hard it looks.

## Finding things

In the app, type the name of a thing, such as `crate`, under **Find or say** in the panel, or pick one of the scene's things from the ▾ menu beside it, and choose **Find**. It sends the robot to look for it, and shows the program in the Program window. It runs this program, which you can write yourself too:

```python
import robosim

robosim.main(lambda sim: robosim.find(sim, "crate") is not None)
```

`robosim.find(sim, "crate")` does what a person would do:

1. The robot turns once around and looks.
2. If no crate is in sight, it goes to the scene's places one by one and looks around there. Places whose name mentions the thing, such as "Crates", come first, then the nearest.
3. When it sees one, it goes there and stops in front of it.

It says what it does as it goes: "Looking around for crate", "Going to look from Aisle 1", "Found a crate 2.1 m away", "In front of the crate." It returns the thing, or None if it found none. `find(sim, "crate", places=False)` only looks around where the robot stands.

In the simulation, things are recognized by their names. A real robot needs a detector, as for `see`:

```python
crate = robosim.find(sim, "crate", robosim.Colors({"crate": (194, 148, 92)}))
```

[examples/fetch.py](../examples/fetch.py) is the same in a program of its own.

## Talking to the robot

The robot can speak, and listen to what you say. Both work offline, on your own computer: nothing is sent to the internet.

**To listen**, the computer needs two Python packages:

```sh
pip install sounddevice faster-whisper
```

The first time it listens, it downloads a speech model of about 150 MB. After that, it needs no internet. On Linux, `sounddevice` also needs `sudo apt install libportaudio2`.

**To speak**, it uses the computer's own voices:

| Computer | Voice | Needs |
| --- | --- | --- |
| Windows | Windows voices | nothing |
| macOS | `say` | nothing |
| Linux | `spd-say` or `espeak-ng` | `sudo apt install espeak-ng` |

With `pip install pyttsx3`, that is used first on every computer.

**In the app**, **Program → Voice…** shows what works on this computer and what to install, and sets how long it listens, the speech model, and whether it answers out loud. **Speak** in the panel, under **Find or say**, listens for four seconds. Then:

| You say | The robot |
| --- | --- |
| "go to the kitchen" | goes to the scene's place of that name |
| "find the crate" | looks for a crate, as **Find** does |
| "stop" | stops |
| anything else | gets it as a task in **Tell it what to do…**, which writes a program for it |

**In a program**, `robot.say("I found the crate.")` speaks, and `robot.listen(seconds=5)` returns the words it heard:

```python
def task(sim):
    sim.robot.say("Where shall I go?")
    place = sim.robot.listen()
    sim.robot.go_to(place)
    sim.run_until_done(60)
```

If the computer cannot speak, `say` prints the words instead, so the program goes on.

**On a real robot**, `say` and `listen` use the robot's own speaker and microphone when it has them: through ROS 2 with `sound_play` and `audio_capture`. [The guide](guide.md#5-move-to-the-real-robot) shows how to set them up. A robot without them uses the computer's.

## Names in scenes

Any box or cylinder of a scene can have a name:

```toml
[[box]]
pos = [9.0, -2.0, 0.25]
size = [0.5, 0.5, 0.5]
mass = 8.0
name = "crate"
```

In the scene editor, **Name** in the item's window sets it. **Shelf**, **Table**, **Crate**, and **Person** come with their names. Things without a name are not recognized, as walls are not. The included scenes name their shelves, crates, person, table, and cubes.

## Tasks in plain language

`robosim_ai` asks a language model to write the program for a task:

```sh
pip install anthropic
ant auth login          # or set ANTHROPIC_API_KEY
python -m robosim_ai "find the crate and stop in front of it" -o fetch.py
python fetch.py
```

To fix a program that stopped with an error, give it the program and what Python printed:

```sh
python fetch.py 2> error.txt
python -m robosim_ai "find the crate" --fix fetch.py --error error.txt -o fetch.py
```

The model gets the task, the robot's file and the scene's file if it finds them, and all of `robosim`, so it uses only what exists. It writes a complete program with `robosim.main`, which takes `--real` like any other. Read the program before it drives a real robot.

| Option | |
| --- | --- |
| `--robot amr --scene warehouse` | what it runs on in the simulation, and tells the model about |
| `-o fetch.py` | the file to write; without it, the program is shown |
| `--run` | then run it in the simulation |
| `--fix fetch.py --error error.txt` | fix that program, with what Python printed when it stopped, instead of writing a new one |
| `--effort high` | how hard Claude thinks: `low`, `medium`, `high`, `xhigh`, or `max` |
| `--model` | another Claude model |
| `--provider openai --model NAME --base-url URL` | another service that speaks OpenAI's API, such as a model on your own computer in [Ollama](https://ollama.com) (`--base-url http://localhost:11434/v1`) or LM Studio: `pip install openai` |

From Python:

```python
import robosim_ai

program = robosim_ai.write_program("pick up the red cube", robot="arm6", scene="workcell")
```

## Moving to the real robot

- **The camera.** The robot file names its camera's topic, and the depth camera's, in `[topics]` as `camera` and `depth`. Without depth, `see()` gives directions but not positions. `see()` takes the depth picture only when it is as large as the colour picture, as aligned depth from RealSense and similar cameras is. See [Run on a real robot](real-robots.md).
- **Where the camera is.** `camera` in the robot file gives its position, tilt, and field of view, which `position` is worked out from. Measure them on the robot.
- **The detector.** Choose one that works there: `Colors`, `Yolo`, `Finder`, or your own.
- **Positions.** On the real robot, positions count from where the robot was switched on, or from its own map. Programs that use what they see, rather than fixed positions from the scene, carry over best.
- **Speed.** `--speed 0.2`, the default, uses a fifth of the robot's speed limits. Keep the emergency stop at hand.
