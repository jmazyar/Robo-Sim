# Test suites

One good run proves little: the next start, a person in another place, or a noisier sensor may be enough to make it fail. A test suite repeats a mission many times, each time a little different, and counts how often it works. The same suites can guard your own project: `robo-test` exits with 0 only if enough runs succeeded.

- [Running a suite](#running-a-suite)
- [Writing a suite](#writing-a-suite)
- [What changes in every run](#what-changes-in-every-run)
- [What counts as a success](#what-counts-as-a-success)
- [What must hold too](#what-must-hold-too)
- [Watching a run again](#watching-a-run-again)
- [Comparing methods](#comparing-methods)
- [The included suites](#the-included-suites)

## Running a suite

```sh
robo-test suites/bad-sensors.toml
```

```text
Warehouse with bad sensors: 50 runs
  Success rate      100.0 %, 90.0 % needed
  Time              52.5 s on average, 81.3 s at most
  Way               33.1 m on average
  Error at a goal   0.145 m at most
  PASSED
```

Several suites can be given at once, such as `suites/*.toml`. The runs share the computer's processor cores, and each one runs many times faster than real time.

| Option | What it does |
| --- | --- |
| `--runs 200` | Another number of runs than in the file |
| `--seed 7` | Start with run 7 instead of 1. With `--runs 1`, only that run. |
| `--json results.json` | Write every run's result to a file: whether it worked, why not, its time, its way, its collisions, and how far from each goal it stopped |

In the app, **Run on the real robot → Test it 20 times** makes a suite from your mission and runs it in the background.

## Writing a suite

A suite is a short text file. Paths are relative to it.

```toml
name = "Warehouse"
robot = "../robots/amr.toml"
scene = "../scenes/warehouse.toml"
runs = 50
goals = [[10.0, 6.0, 0.0], [-10.0, 2.0, 0.0]]   # x, y, z, one after the other

[vary]
start = 0.5       # metres
heading = 180.0   # degrees
boxes = 4
people = true

[faults]
laser_noise = 0.03
drift = 0.005

[pass]
max_time = 180.0
tolerance = 0.2
rate = 0.9
```

**Goals** are visited one after the other. For robots on wheels and legs, the height is ignored; drones fly at it. `{ at = [x, y, z], heading = 90.0 }` also says which way the robot is to face there, in degrees: 0 along x, 90 along y. For an arm, a goal is where its tool goes, from the arm's base. `{ line = [x, y, z] }` moves the tool along a straight line, and `"close"` and `"open"` work its gripper, or turn its tool on and off, also written `"on"` and `"off"`. `{ tool = "pen" }` fits another of its tools:

```toml
goals = [[0.5, 0.2, 0.3], { line = [0.5, 0.2, 0.12] }, "close", [0.5, -0.2, 0.3], "open"]
```

Three more goals work for every robot. `{ wait = 2.0 }` stands still for that many seconds, more than 0 and at most 600. `{ say = "hello" }` says the words; in a test suite they are only noted. `{ find = "crate" }` turns on the spot until the camera sees a thing whose name holds the word, as the scene's **Name** gives it, and not hidden behind something; after a full turn without it, the run fails with "found no 'crate'". A robot without a camera in its file looks with one at its front, as in the simulation. A walking robot sits down with `"sit"` and stands up with `"stand"`, and `{ pose = "up" }` moves the arm, also a carried one, to a pose of the robot file, or `"home"`. Arms do not turn, so they cannot find:

```toml
goals = [[2.0, 1.0, 0.0], { find = "crate" }, { say = "I see the crate" }, { wait = 2.0 }]
```

`{ approach = "crate", distance = 1.5 }` goes to 1.5 m in front of a thing with that name that the camera sees, facing it; without `distance`, 1 m:

```toml
goals = [{ find = "crate" }, { approach = "crate", distance = 1.5 }]
```

`{ body = "wave" }` lets the robot's 3D model take its body pose with that name, such as a humanoid waving:

```toml
goals = [[2.0, 1.0, 0.0], { body = "wave" }, { wait = 2.0 }]
```

## What changes in every run

Under `[vary]`. All are off unless given.

| Setting | What it does |
| --- | --- |
| `start` | Moves the start up to this far, in metres |
| `heading` | Turns the start up to this far, in degrees. 180 is any direction. |
| `boxes` | Puts this many boxes in the way, at random places. There is always a way around them, and none stands on the start or a goal. |
| `people` | People start somewhere else on their way |
| `shift` | Moves loose objects, those with a `mass`, by up to this far in metres, as a warehouse changes from day to day. Fixed things such as walls stay. |
| `carry` | Once in every run, early in the mission, picks the robot up and puts it down up to this far away, in metres, and turned. Its odometry doesn't notice: it has to find out where it is again. |

Under `[faults]`, the sensors, motors, and connection can be made as imperfect as on a real robot. [How the simulation works](simulation.md#making-it-as-imperfect-as-a-real-robot) lists every setting.

## What counts as a success

Under `[pass]`:

| Setting | Default | What it means |
| --- | --- | --- |
| `max_time` | 120 | Simulated seconds for the whole mission |
| `tolerance` | 0.3 | Metres between every goal and where the robot really stopped |
| `max_collisions` | 0 | How often it may touch something |
| `rate` | 1.0 | The share of runs that must succeed |

A run fails at the first of these that goes wrong, and its result says which: a goal not reached in time, and why if the brain knows (no way, no sensor data, too slow), a touch, or a stop too far from a goal.

An arm keeps what its gripper carries clear of obstacles too. Only what the thing was standing on may touch it.

## What must hold too

`[[expect]]` checks where things are, using the scene's [zones](guide.md#3-make-the-scene):

```toml
[[expect]]
thing = "crate"
ends_in = "Zone B"

[[expect]]
never_in = "Aisle"

[[expect]]
state = "door main open"

[[expect]]
state = "battery above 20"
```

`thing` is `"robot"` unless given, or the name of things in the scene, such as `"crate"`. Each entry has exactly one of these:

| Setting | What it means |
| --- | --- |
| `ends_in` | The thing is in this zone when the mission is over, after things have settled for a second. With several things of that name, one is enough. |
| `never_in` | The thing never enters this zone, checked all the time |
| `state` | How one of the scene's things, or the robot's battery, is when the mission is over: the kind, the name and how it is. Such as `"door main open"`, `"valve v1 at 90"` (degrees), `"lift goods at 1.2"` (metres), `"gauge p1 at 5"`, `"button call pressed"`, `"conveyor belt running"` or `"dock base charging"`; for the first robot's battery, `"battery above 20"` or `"battery below 50"` (percent), `"battery charging"` or `"battery empty"`. `thing` is not used. |

A run that breaks one fails with a reason such as "the crate did not end in Zone B" or "the robot went into Aisle".

## Several robots

`[[other]]` adds another robot to every run, with goals of its own, which it visits one after the other while the first robot visits its goals:

```toml
[[other]]
name = "helper"
goals = [[3.0, 3.0, 0.0], { wait = 2.0 }, [-2.0, 3.0, 0.0]]
```

`name` is that of one of the scene's robots, those added with **Robots → Add a robot here…**: it starts where the scene says, made from its robot file in the same folder as the suite's `robot`. A robot that the scene does not have needs `file`, relative to the suite file, and `start`, x and y in metres and the heading in degrees, such as `start = [0.0, 3.0, 90.0]`. Both also work for a robot of the scene, instead of what the scene says. The scene's robots that the suite does not name stay out of the runs. Up to 23 robots can be added, and each makes the runs slower.

The goals work as those of the first robot. `[vary]` changes only the first robot's start and the people's, but nothing is put on any robot's start or goals. A run succeeds when every robot reached all its goals in `max_time`, within `tolerance`, without touching anything, other robots included. Otherwise its result names the robot, such as "robot 'helper': goal 2 not reached in time: no way to the goal". An arm's goals count when its brain says it is there. The other robots plan around each other, as in the simulation.

## Watching a run again

Every run has a number, its seed, and the same seed gives exactly the same run. To watch run 7 in the app:

```sh
robo-sim --suite suites/bad-sensors.toml --seed 7
```

In the app's test window, **Watch** beside a failed run does the same.

## Comparing methods

A `[compare]` table repeats the suite's runs with other [methods of the brain](brain.md#choosing-how-the-robot-maps-finds-itself-and-plans), one list at a time, and prints how each did:

```toml
[compare]
planner = ["a-star", "theta-star", "rrt-star"]
driving = ["follow", "dwa"]
```

```text
  Compared, 3 runs each:
    planner = a-star           100.0 % succeeded,  21.4 s,  12.0 m, 0 bumps, lost 0 times
    ...
```

The other lists are `mapping`, `localization` and `arm_planner`. Each run with a choice has the same seed, and so the same start and obstacles, as the suite's own run with that number. "Lost" counts how often the robot's idea of where it is went more than half a metre wrong. The comparison is only for you to read: whether the suite passed is decided by the robot's own file, as before.

## The included suites

| Suite | What it tests |
| --- | --- |
| [warehouse.toml](../suites/warehouse.toml) | A robot on wheels crosses the warehouse twice, with other starts, boxes in the way, and people |
| [bad-sensors.toml](../suites/bad-sensors.toml) | The same with noisy, lossy, late, and drifting sensors |
| [find-itself.toml](../suites/find-itself.toml) | Loose things move, and the robot is picked up and put down elsewhere once in every run: it must notice and find where it is again |
| [drone.toml](../suites/drone.toml) | A drone flies through the warehouse past boxes and people |
| [arm.toml](../suites/arm.toml) | An arm reaches three places over a table, with late and lost messages |
| [compare-planners.toml](../suites/compare-planners.toml) | A short trip around a shelf with A*, then the same with Theta* and RRT* |

The files explain every setting they use.
