# Python

[robosim.py](../python/robosim.py) runs simulations from a Python program, and the same program on the real robot. It needs Python 3.8 or newer and no other packages. The simulation runs in the Robo-Sim app without a window, or in `robo-serve` from the robot tools.

```sh
pip install "git+https://github.com/jmazyar/Robo-Sim#subdirectory=python"
```

That is the newest, from the main branch. Use the same version as your app: for the app of release v1.2.3, install the module of that release:

```sh
pip install "git+https://github.com/jmazyar/Robo-Sim@v1.2.3#subdirectory=python"
```

Or copy `robosim.py` beside your program. It finds the app by itself in the folder of `robosim.py`, the folder above it, or the folder you run the program from: `robo-sim` on Linux, `robo-sim-windows-x64.exe` (or `-arm64.exe`) on Windows, `Robo-Sim.app` on macOS, also in Applications. It finds `robo-serve` from the robot tools the same way, and both in `PATH`. Anywhere else, tell it where the app is, either way:

- with `program=`, as below, or
- with the environment variable `ROBO_SIM`, such as `export ROBO_SIM=~/Apps/robo-sim` (on Windows, `set ROBO_SIM=C:\Apps\robo-sim-windows-x64.exe`).

```python
import robosim

app = "C:/Apps/robo-sim-windows-x64.exe"  # or "/Applications/Robo-Sim.app", or "~/Apps/robo-sim"
with robosim.Simulation("turtlebot3_burger", "warehouse", program=app) as sim:
    sim.robot.navigate_to(-6, -6)
    while sim.step() and not sim.robot.reached:
        print(sim.robot.position, sim.robot.lidar().nearest())
```

Robots of the library are downloaded when they are first used.

The app runs programs too, with the robot that it shows: open **Program → Program…**, open or write the program, and choose **Run**. Or choose **Record**, show the robot what to do, and **Make a program of it**: see [the guide](guide.md#4-give-it-a-mission). The program then drives that robot, whichever robot and scene it names, and its time counts from its start. The app keeps `robosim.py` in `Robo-Sim Data/programs/modules` for it.

## Robo-Sim's own Python

The app runs programs, the AI and listening with Python. If this computer has no Python, or you would rather not install packages into it, let Robo-Sim set up its own:

1. Open **Program → Python setup…** and choose **Set up Robo-Sim's Python**. It downloads [uv](https://github.com/astral-sh/uv), a small tool that installs Python, checks the download, and makes a Python 3.12 of Robo-Sim's own. The lines below the button show how it goes; the app keeps working meanwhile.
2. Tick the extras you need and choose **Install**:
   - **AI services:** `anthropic` and `openai`, for programs written by an AI, AI missions and Finder.
   - **YOLO:** `ultralytics`, for `robosim.Yolo`.
   - **Hugging Face models:** `transformers`, `torch` and `pillow`, for `robosim.HuggingFace`. These are large: over 1 GB.
   - **Voice:** `sounddevice` and `faster-whisper`, for listening.

   **Update** brings the installed extras up to date.
3. **Use** chooses which Python the app runs: Robo-Sim's own, or this computer's. Robo-Sim's own is used once it is set up, unless you choose otherwise. The chat-app settings that AI settings copies name the Python chosen here.

Everything lives in `Robo-Sim Data/python`: uv, the downloaded Python, its packages and uv's downloads. Nothing is installed anywhere else. **Remove** deletes that folder, and the app then uses this computer's Python again. You can also delete the folder yourself while the app is closed.

**Program → Terminal…** runs commands in the data folder with the chosen Python first on the `PATH`, and with Robo-Sim's modules, so `python -m robosim_ai --providers` works there. With Robo-Sim's own Python, `pip install …` runs as `uv pip install` into it, and the Terminal shows the command it ran. **Stop** ends a command, and the line below sends an answer, such as `y`, to a command that asks.

Some windows of the app also use Robo-Sim's Python, and install what they need into it when you ask: OpenCV for webcams, phones and videos, pyserial for a lidar in your hand, rosbags to replay a recording, and pypdfium2 to read a floor plan from a PDF.

## Examples to start from

In the app, **Start from an example…** in the Program window fills in one of these, ready to run and change. Each also runs on its own, beside `robosim.py`: `python patrol.py` in a simulation, or `python patrol.py --real ADDRESS` on the real robot.

| Example | What it does | For | Robot and scene on its own |
| --- | --- | --- | --- |
| [wander.py](../examples/wander.py) | Drives, and turns away from obstacles with its laser | wheeled or legged | amr, warehouse |
| [patrol.py](../examples/patrol.py) | Goes to the scene's places in turn, a few rounds, and says where it is | any robot | amr, office |
| [fetch.py](../examples/fetch.py) | Looks for a crate and stops in front of it | wheeled or legged | amr, warehouse |
| [follow.py](../examples/follow.py) | Follows the nearest person and keeps a distance | wheeled or legged | amr, office |
| [map_room.py](../examples/map_room.py) | Drives around so that the map gets drawn, then goes back to the start | wheeled or legged | amr, home |
| [voice.py](../examples/voice.py) | Goes to the place, or finds the thing, that it hears; "stop" ends it | any robot | amr, home |
| [pick_place.py](../examples/pick_place.py) | An arm picks up a cube and puts it down in another spot | arm | arm6, workcell |

## Two ways to control a robot

| Robo-Sim plans the way | Your program decides |
| --- | --- |
| `robot.navigate_to(x, y, z)` | `robot.drive(forward, left, up, turn)` |
| `robot.move_tool(x, y, z)` | `robot.move_joints({"joint_1": 0.5})` |

[examples/wander.py](../examples/wander.py) is a small robot brain of its own that uses only the laser scanner.

`robot.move_tool(x, y, z, straight=True)` moves the tool along a straight line, as MoveL does in ABB's RAPID. Without it the tool takes any free path, as MoveJ does.

An arm can carry one of several tools: a gripper, a suction cup, a magnet, a pen, a welding torch or a screwdriver. `robot.tools` lists the ones its robot file offers, `robot.tool_name` is the one fitted now, and `robot.use_tool("pen")` fits another. `robot.tool_on()` and `robot.tool_off()` turn it on and off: the gripper closes and opens, the suction cup and the magnet take and drop, the pen and the torch draw while they touch something. `robot.grip(True)` does the same as `tool_on()`. `robot.tool_is_on` says whether it is on.

### A robot that carries an arm

`robot.arm` is the robot's arm: an arm robot's own, or the arm that a wheeled or walking robot carries, such as a Go2 with a D1. It has the same methods either way: `move_tool`, `go_to(thing)`, `grip`, `use_tool`, `tool_on`, `tool_off` and `move_joints`, and `tool`, `joints` and `tools`. Its goals are where the robot thinks things are, as for `navigate_to`. A carried arm moves its tool along a straight line while the robot stands still, and holds still while the robot drives; `robot.navigate_to`, `drive` and `go_to` still move the robot. A camera on the arm moves with it, so `see` and `robot.arm.go_to(thing)` work from wherever it looks.

```python
robot.navigate_to("Shelf")
robot.arm.move_tool(1.2, 0.4, 0.6)
robot.arm.grip(True)
```

### Sit, stand, poses and photos

A walking robot sits down with `robot.sit()` and stands up again with `robot.stand()`; other robots do nothing. Driving, or any goal, stands it up first. `robot.arm.pose("up")`, or `robot.pose("up")`, moves the arm to a pose by its name: `"home"`, or one saved in the robot file under `poses` (see [Add a robot](add-a-robot.md#an-arm-on-a-robot)), such as with **Save this pose…** in the app's arm window. `robot.photo("front", "hand")` takes a picture with each of these cameras now and saves it as a PNG in the `captures` folder of `Robo-Sim Data`, named after the time and the camera; `robot.photo()` uses every camera. It returns the paths of the files. Each call steps until it is done, unless `wait=False`.

`robot.body_pose("wave")` turns the joints of the robot's 3D model, such as a humanoid's arms and legs, to a body pose saved by that name: in the app, or in the robot file under `skin.poses`, such as `[type.legged.skin.poses.wave]` with one angle in radians per joint. Only the picture of the robot moves, in the simulation. If the arm has a pose of the same name, the arm goes there too, and a name that only the arm has just moves the arm. On a real robot, Robo-Sim never moves the body's joints: it only says so, but the arm moves to its pose as with `robot.arm.pose(name)`.

```python
robot.navigate_to("Shelf")
robot.sit()
robot.arm.pose("up")
paths = robot.photo("hand")
robot.stand()
robot.body_pose("wave")
```

## Several robots

When the scene has several robots, `sim.robots` holds each by its name: `"main"` is `sim.robot`, then those that the scene adds. Each takes the same commands as `sim.robot` and goes on by itself while the others move:

```python
helper = sim.robots["helper"]
sim.robot.navigate_to(4, 0)
helper.navigate_to(0, 3)
while sim.step() and not (sim.robot.reached and helper.reached):
    pass
```

Each robot has its own sensors, events and arm. A program in another language adds `"robot": "helper"` to a request; without it, the request is for `sim.robot`: the robot chosen in the app when the program started, or the first one outside the app. A name that the scene does not have gets an answer such as `There is no robot called 'x' in this scene. Robots: main, helper.`

The same works with real robots. Run the program in the app's Program window while several real robots are connected, and `sim.robots` holds each by the name that the app shows, such as `"main"` and `"amr 2"`. A request goes only to a robot that is connected and heard, and makes it move only once it may drive, on its Drive page; `stop` stops that one, and when the program ends every robot stops. The first time the program would move each real robot, the app asks you in a small window, and the request waits for the answer: **Allow** lets it go on until the program ends, and **Don't allow** answers the request with an error. `sim.step(seconds)` waits until the time has really passed. `robot.camera()`, `robot.see()`, `robot.thermal()` and `robot.photo()` use the newest pictures that each robot's cameras sent, and `robot.listen()` hears through the robot's microphone, if its robot file names one. `carry`, `set_faults` and `move_joints` answer with an error that says why. `robot.radar()`, `robot.gas(kind)`, `robot.hear()` and `robot.arm.force()` give what the robot's own devices said last, or None before they said: a real radar's echoes have no closing speed, and a real microphone tells only its loudness, so `hear()` gives `(loudness, None, None)`. `robot.labels()` is only simulated. `robosim.Connection`, beside `robosim.py`, connects to one real robot, called `"main"`.

## Seeing, and one program for both places

```python
import robosim

def task(sim):
    """Goes to the nearest crate."""
    crates = sim.robot.see(name="crate")
    if crates:
        sim.robot.go_to(crates[0])
        sim.run_until_done(60)

if __name__ == "__main__":
    robosim.main(task)
```

`robot.see()` finds things in the camera's picture, with their distance and position, and `robot.go_to(thing)` goes there. `robot.camera()` gives the picture itself. `robosim.main(task)` runs `task` in a simulation, or on the real robot with `--real ADDRESS`, so one file serves both. `--robot`, `--scene`, `--speed`, `--seed`, and `--time-limit` change the rest, and `--confirm` lets a robot found without an address move. [AI](ai.md) explains detectors, names in scenes, and programs written from a task in plain language.

A robot can have [several sensors of one kind](add-a-robot.md#several-sensors-of-one-kind), such as a front and a rear camera. `robot.sensors` lists them all, each with its `kind` (`camera`, `thermal`, `lidar`, `lidar_3d`, or `range`), its `name`, and whether it is `connected`. Name one to use it: `robot.camera("rear")`, `robot.thermal("front")`, `robot.lidar("back")`, `robot.range("left")`, and `robot.see(camera="rear")`. Without a name, they use the first one of the kind, as on a robot with only one. A picture's `name` says which camera took it.

```python
left, right = sim.robot.encoders()["ticks"]
b = sim.robot.battery()   # percent, volts, watts, charging, dock, empty
ev = sim.robot.events()   # count, brighter, darker, seconds, events [[x, y, ±1], ...]
sim.dock("base").is_on
```

`robot.encoders()` counts ticks since the start, + as the wheels roll ahead, and gives each side's speed in m/s. In `robot.battery()`, `watts` is below 0 while it charges, and `empty` says the robot stopped until it charges on a dock. `robot.events()` tells which pixels of the event camera got brighter or darker since it was last asked, at most 1000 of them. A test suite can check `state = "battery above 20"`, `"battery charging"` or `"dock base charging"`.

`robot.go_to("Loading station")` goes to a place of the scene, by its name, and faces the way the place says. `robot.places` lists them: for each name, x, y, z, and the way to face in degrees, or None. [The guide](guide.md#3-make-the-scene) shows how to add places.

## Finding, speaking, and listening

`robosim.find(sim, "crate")` looks for a thing and goes to it: the robot turns around and looks, then looks from the scene's places, and stops in front of what it found. It returns the thing, or None. With a colour-only camera, it sees the thing but cannot tell how far it is, so the robot stays where it is. Give it a detector on a real robot, as for `see`: `robosim.find(sim, "crate", robosim.Colors({"crate": (194, 148, 92)}))`. `places=False` only looks where the robot stands. `robot.find("crate")` only turns on the spot until the camera sees one, and returns it without going there, or None after a full turn, as a **find** step does. [AI](ai.md#finding-things) says more.

`robot.approach("printer", distance=2.0)` then goes to 2 metres in front of the printer that the camera sees, and faces it, as an **approach** step does. Without `distance`, it stops 1 metre away. On a real robot, give it a detector: `robot.approach("printer", detector=robosim.Yolo())` finds the printer first, then goes there.

```python
if robot.find("printer"):
    robot.approach("printer", distance=2.0)
```

`robosim_missions.run(sim, "find and photograph the crate")` does a whole mission from plain words: it plans the steps, finds the thing, takes photos from a few sides, and writes a report. See [AI missions](missions.md).

`robot.say("Hello")` speaks: with the robot's own speaker if it has one, or else with the computer's voice. If neither can, it prints `Robot says: Hello`, and the program goes on.

`robot.listen(seconds=5)` listens and returns the words it heard, or `""`: with the robot's own microphone if it has one, or else with the computer's. It needs [robosim_voice.py](../python/robosim_voice.py) beside `robosim.py`, and `pip install sounddevice faster-whisper`. The first time, it downloads a speech model. Without the packages, it raises `RoboSimError`, which says what to install.

`robosim_voice` also works on its own, without a robot:

```python
import robosim_voice

print(robosim_voice.check())            # what works here, and what to install
robosim_voice.speak("Hello")
text = robosim_voice.listen(seconds=5)  # or listen(file="words.wav")
```

`listen(model="small", language="en")` chooses a larger speech model, which understands better and is slower, and the language: without it, it finds out by itself. From the command line:

```sh
python robosim_voice.py check
python robosim_voice.py listen --seconds 5
python robosim_voice.py say Hello there
```

`pip install "robosim[voice] @ git+https://github.com/jmazyar/Robo-Sim#subdirectory=python"` installs it with the packages for listening. [Talking to the robot](ai.md#talking-to-the-robot) says what each computer needs to speak.

## Graphs and events

`robot.plot("speed", value)` draws a number over time in the app's **Graphs** window, under **From the program**, beside what the app measures itself. `robot.plot(speed=a, nearest=b)` draws several at once. Up to 12 names; True and False count as 1 and 0, and `inf` and `nan` are left out. A new run of a program starts its graphs again, and **Save as CSV** saves them with the rest. Without the app's window, in `robo-serve` or on the real robot, nothing is drawn and the program goes on, so the same program runs everywhere.

`robot.on(event, handler)` calls a function of yours when something happens. Events are checked after every `sim.step()`, so also in `run_until_done()`:

| Event | When |
| --- | --- |
| `"bumped"` | it touched something (only in a simulation) |
| `"obstacle"` | the nearest thing that its laser or range sensors measure is closer than `distance=0.5` metres |
| `"reached"` | it reached the goal of `navigate_to`, `go_to` or `move_tool` |
| `"blocked"` | it cannot get to its goal |
| `"every"` | every `seconds=1` seconds |

```python
def show(robot):
    robot.plot(nearest=robot.lidar().nearest(), speed=robot.speed[0])

sim.robot.on("every", show, seconds=0.5)
sim.robot.on("reached", lambda robot: robot.say("There!"))

@sim.robot.on("bumped")
def sorry(robot):
    robot.say("Sorry!")

sim.robot.navigate_to(-6, -6)
sim.run_until_done(60)
```

The handler gets the robot, or nothing if it takes no parameters. An event calls it once when it starts to happen, and again only after it has stopped, except `"every"`. The handler may command the robot and even step: no event is checked while it runs. One handler per event: a new one replaces the old. `robot.off("bumped")` stops one, and `robot.off()` all of them.

## Time

Time passes only in `sim.step(seconds)`. So a program may think as long as it likes, and a run can be many times faster than real time. The same `seed` gives exactly the same run. `sim.reset(seed=2)` starts again.

`time_limit=60` ends a run after 60 simulated seconds: `step` then returns False, and `run_until_done` stops. `answer_timeout=10` gives up when the simulation, or the connection to the real robot, has not answered for 10 seconds on top of the time a step takes: robo-serve is then ended, and `RoboSimError` raised. Without it, the program waits as long as an answer takes.

## Faults

```python
robosim.Simulation("amr", faults={"drift": 0.01, "lost_messages": 0.1, "delay": 0.1})
```

Sensors, motors and the connection can go wrong, as on real robots. [suites/bad-sensors.toml](../suites/bad-sensors.toml) lists all of them. `robot.position` is where the robot really is, `robot.odometry` what it measured, and `robot.estimate` where its own program thinks it is.

`sim.carry(far=2)` picks the robot up and puts it down up to 2 m away, turned, where there is room. Its odometry does not notice, so it has to find where it stands again: `robot.status` is `locating` meanwhile. For a robot with an IMU in its file, `robot.imu` gives its turn rates and accelerations. `robot.ranges` gives what its range sensors measure, in metres, in the order of its file's `ranges`: `inf` where nothing is within reach. `robot.thermal()` gives what its thermal camera feels: `heat.celsius` has how warm every pixel is, and `heat.warmest()` the warmest pixel, such as a person. A real thermal camera's picture does not say how warm it is, so `celsius` is None there.

## On the real robot

Change one line, and the same program drives the real robot:

```python
with robosim.Connection("turtlebot3_burger", "tcp/192.168.1.20:7447", speed=0.3) as sim:
    sim.robot.navigate_to(1, 0)
    while sim.step() and not sim.robot.reached:
        print(sim.robot.position, sim.robot.lidar().nearest())
```

With `scene="warehouse"`, the program also knows that scene's places, for `go_to`, and its zones to keep out of, at their positions on the robot's map. `--scene` with `--real` does the same.

Without an address, `Connection` uses the first robot that answers on the local network and prints which one. It does not move unless you pass `confirm=True`, or `--confirm` with `--real`. With an address, it talks only to that robot.

It connects the way the app does, so it works with every robot that the app can drive: ROS 2 robots through the Zenoh bridge, Unitree, Universal Robots, PX4 drones, and robots with an adapter. The robot file says which. The address is the one that you enter in the app, and [Run on a real robot](real-robots.md) says what to start on the robot's side.

What is different from a simulation:

- `sim.step(seconds)` waits until the time has really passed.
- The robot moves only when your program tells it to, at `speed` times its speed limits. Start low.
- It stops by itself when no command and no `step` comes for two seconds, such as when the program ends, fails or hangs. So does a robot that a program in the app drives, and STOP in the app ends its `drive`. Keep the emergency stop at hand all the same.
- `robot.position` is where the robot believes it is, counted from where it was switched on, or on its own map. Nobody knows where it really is.
- Arms move with `move_tool`, which avoids obstacles, and not with `move_joints`. Faults cannot be added, and `reset` does not exist.
- A real arm changes tools only when its robot file says `changer = "manual"`. `robot.use_tool(name)` then asks you to fit the tool by hand and press Enter.
- `sim.silence` says how long the robot has not been heard, and `sim.problem` what went wrong, such as a lost connection.
