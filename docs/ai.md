# AI: robots that see, and tasks in plain language

A Python program can ask what the robot's camera sees, go to what it found, and be written for you from a task in plain language. The same program runs in the simulation and on the real robot: only the command that starts it changes.

```sh
python fetch.py                                # in the simulation
python fetch.py --real tcp/192.168.1.20:7447   # on the real robot
```

[examples/fetch.py](../examples/fetch.py) looks around for a crate, drives to it, and stops in front of it. The [Python page](python.md) explains the rest of `robosim`.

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

The model gets the task, the robot's file and the scene's file if it finds them, and all of `robosim`, so it uses only what exists. It writes a complete program with `robosim.main`, which takes `--real` like any other. Read the program before it drives a real robot.

| Option | |
| --- | --- |
| `--robot amr --scene warehouse` | what it runs on in the simulation, and tells the model about |
| `-o fetch.py` | the file to write; without it, the program is shown |
| `--run` | then run it in the simulation |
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
