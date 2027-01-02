# AI missions

A **mission** is a task in plain words, such as *find and photograph the red crate*. The robot plans the steps, does them one by one, takes photos and checks them, and writes a report. You do not write a program.

```sh
python -m robosim_missions --mission "find and photograph the red crate"
```

It works in the simulation and on the real robot, with an AI service or without one.

## In the app

Open **Program → AI missions…**, write the task, and choose **Start**. The window shows the plan, each step as it runs, the photos as they are taken, and the report at the end. **Pause** holds the robot and the simulation; **Stop** ends the mission at once and stops the robot.

The mission runs with the robot and scene shown in the view. **Remember what it sees** keeps what the robot recognizes for the next mission (see [Memory](#memory)).

**With real robots connected**, a mission drives the first of them, through the app, as a program in the Program window does. It starts only once you tick **Let the AI drive the real robot** in the window, which is off again each time real robots connect, and only if that robot may drive: choose **Let it drive** for it in the Real robot window. It keeps to the safe speed chosen there, and the first time it would move the robot, the app asks once more, in a small window, and waits for **Allow**. **STOP**, Space and **STOP ALL** end it at once, as does unticking the switch; a robot that is not heard for 2 seconds gets nothing but stop. **Pause** is not offered: a real robot cannot be held, so use **Stop**. To find or photograph things, it needs something that recognizes things in the robot's camera pictures, as [below](#on-a-real-robot); without it, such a mission is refused before the robot moves, and *go to Charger* or *go back home* still work. A mission is also refused at once, and says why, while the robot only listens. **Keep the emergency stop at hand.**

**Test it N times** tries the mission on its own, without the view, each time in a new simulation of the scene with things placed a little differently, and counts how often it found the right thing. Set how many times beside it. See [Testing a mission](#testing-a-mission).

**What it remembers here** lists what the robot saw in this scene during missions: each thing, where, how many times, and when. **Show on the map** draws them in the 3D view as yellow balls. **Forget** clears what it remembers in this scene, and keeps the other scenes'. The list shows the simulation's scenes only: what a mission on a real robot saw is kept apart, under the robot's name.

## Missions it knows by heart

Without an AI service, these work all the same:

| Say | It does |
| --- | --- |
| `find and photograph the red crate` | finds it, goes up to it, takes photos from a few sides |
| `take 5 photos of the person` | the same, with 5 photos |
| `find the crate` | finds it and goes up to it |
| `go to Charger` | goes to a place of the scene (`[[place]]` in the scene file) |
| `return home`, `go back` | goes back to where the mission started |

Add *and come back* to any of them, such as `go to Loading dock and come back`.

A colour in the task counts: *red crate* only matches a crate that looks red. Tests judge it the same way: a photo of a brown crate is wrong for *red crate*.

With an AI service, other tasks work too, such as *look for a person near the shelves, then come back*. The AI turns the task into steps made of the skills below, and nothing else. A plan that names an unknown skill or place is sent back once; if it is still wrong, the mission falls back to the missions known by heart. Choose the AI as for the [AI pilot](ai.md#ai-services): `--provider`, `--model` and `--base-url`.

## Skills

Every step of a plan is one skill:

| Skill | What it does | Needs |
| --- | --- | --- |
| `find` | looks for a thing: first where it was seen before, then all around, then from the scene's places | a camera, something that recognizes things |
| `approach` | goes up to the thing and faces it | the same, and a way to move |
| `photograph` | takes photos from a few sides around the thing, and checks each | a camera, something that recognizes things |
| `go_to` | goes to a place of the scene | a way to move, named places |
| `return_home` | goes back to the start | a way to move |
| `report` | writes a line in the report | nothing |

Before it starts, the mission checks that the robot has what each step needs. If not, it says why and does nothing. `python -m robosim_missions --skills` prints the skills.

Each photo is checked: the thing must be in it, big enough, near the middle, not cut off at the edge, not too dark or too bright, and not blurred. A bad photo is taken again after the robot turns, comes closer or backs off a little. Each photo gets a score from 0 to 1; 0.6 and up is good.

## Memory

What the robot recognizes on the way, it remembers in `memory.json`, for each scene: the name, where it was, when, and how many times it was seen. The next mission that looks for the same thing goes there first. Things seen again near the same spot count as one.

To start afresh in a scene, choose **Forget** in the AI missions window; **Show on the map** draws what is remembered in the view. `--no-memory` neither reads nor changes the file. A `memory.json` that cannot be read is kept as `memory.json.bad`, and a new one begun; if it cannot be saved, the mission says so and goes on.

## Where the files go

In the data folder (the app's *Robo-Sim Data*, or the folder you run it from):

```
missions/2026-12-23_14-05-09_find-and-photograph-the-red-crate/
    photo-1.png  photo-2.png  photo-3.png
    plan.json    the plan, and what came of each step
    report.md    what was asked, the plan, what happened, the photos,
                 where things were seen, and the time taken
memory.json
missions/tests/   mission tests, below
```

## Testing a mission

Does the mission work every time? Run it in a fresh simulation for several seeds, and let each run be judged:

```sh
python -m robosim_missions --test "find and photograph the crate" --seeds 10 --scene warehouse
```

The simulation knows what each pixel of the camera shows, so it can tell whether a photo really shows the thing. Each run is one of:

| | |
| --- | --- |
| found | it photographed the right thing |
| wrong | it photographed something else |
| not found | the thing is in the scene, but it missed it |
| rightly not found | the thing is not in the scene, and the mission said so |
| error | the run broke off |

A mission with nothing to find, such as *go to Charger*, is judged by whether it got there: found if it reached every place of its plan, not found if not.

The summary goes to `missions/tests/`, with a report for each run beside it. In the app, **Test it N times** does the same with the robot and scene in the view.

## From the command line

```sh
python -m robosim_missions --mission "go to Charger and come back" --robot amr --scene warehouse
python -m robosim_missions --mission "find the person" --provider gemini --photos 4
python -m robosim_missions --mission "find the crate" --real tcp/192.168.1.20:7447 --robot amr
```

`--robot`, `--scene`, `--seed`, `--real`, `--speed` and `--time-limit` work as for any [robosim program](python.md). `--photos` says how many photos to take unless the task says.

From Python:

```python
import robosim, robosim_missions

def task(sim):
    """Finds and photographs the crate."""
    return robosim_missions.run(sim, "find and photograph the crate")["ok"]

if __name__ == "__main__":
    robosim.main(task)
```

## On a real robot

A real robot needs something that recognizes things in its camera's pictures. It uses the first of these that is there:

1. With `--provider`, an AI service that sees pictures, as [Finder](ai.md#detectors) does.
2. A [model from Hugging Face](ai.md#models-from-hugging-face) that finds what the mission names, such as "red crate", if `pip install transformers torch pillow` was done. It is downloaded the first time, then works offline.
3. YOLO, if Ultralytics is installed. It knows 80 everyday things.

Without any of them, missions that look for things are refused, and `go to PLACE` still works.

Try the mission in the simulation first. On the real robot, start slowly with `--speed 0.2`, keep people away, and **keep the emergency stop at hand**.
