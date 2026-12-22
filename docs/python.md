# Python

[robosim.py](../python/robosim.py) runs simulations from a Python program, and the same program on the real robot. It needs Python 3.8 or newer and no other packages. The simulation runs in the Robo-Sim app without a window, or in `robo-serve` from the robot tools.

```sh
pip install "git+https://github.com/jmazyar/Robo-Sim#subdirectory=python"
```

Or copy `robosim.py` beside your program. Tell it where the app is, with `program=` or the environment variable `ROBO_SIM`, unless it is in the same folder or in `PATH`.

```python
import robosim

with robosim.Simulation("turtlebot3_burger", "warehouse", program="robo-sim.exe") as sim:
    sim.robot.navigate_to(-6, -6)
    while sim.step() and not sim.robot.reached:
        print(sim.robot.position, sim.robot.lidar().nearest())
```

Robots of the library are downloaded when they are first used.

The app runs programs too, with the robot that it shows: open **Program → Tell it what to do…**, open or write the program, and choose **Run**. Or choose **Record**, show the robot what to do, and **Make a program of it**: see [the guide](guide.md#4-give-it-a-mission). The program then drives that robot, whichever robot and scene it names, and its time counts from its start. The app keeps `robosim.py` in `Robo-Sim Data/programs/modules` for it.

## Two ways to control a robot

| Robo-Sim plans the way | Your program decides |
| --- | --- |
| `robot.navigate_to(x, y, z)` | `robot.drive(forward, left, up, turn)` |
| `robot.move_tool(x, y, z)` | `robot.move_joints({"joint_1": 0.5})` |

[examples/wander.py](../examples/wander.py) is a small robot brain of its own that uses only the laser scanner.

`robot.move_tool(x, y, z, straight=True)` moves the tool along a straight line, as MoveL does in ABB's RAPID. Without it the tool takes any free path, as MoveJ does.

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

`robot.see()` finds things in the camera's picture, with their distance and position, and `robot.go_to(thing)` goes there. `robot.camera()` gives the picture itself. `robosim.main(task)` runs `task` in a simulation, or on the real robot with `--real ADDRESS`, so one file serves both. `--robot`, `--scene`, `--speed`, `--seed`, and `--time-limit` change the rest. [AI](ai.md) explains detectors, names in scenes, and programs written from a task in plain language.

`robot.go_to("Loading station")` goes to a place of the scene, by its name, and faces the way the place says. `robot.places` lists them: for each name, x, y, z, and the way to face in degrees, or None. [The guide](guide.md#3-make-the-scene) shows how to add places.

## Finding, speaking, and listening

`robosim.find(sim, "crate")` looks for a thing and goes to it: the robot turns around and looks, then looks from the scene's places, and stops in front of what it found. It returns the thing, or None. Give it a detector on a real robot, as for `see`: `robosim.find(sim, "crate", robosim.Colors({"crate": (194, 148, 92)}))`. `places=False` only looks where the robot stands. [AI](ai.md#finding-things) says more.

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

It connects the way the app does, so it works with every robot that the app can drive: ROS 2 robots through the Zenoh bridge, Unitree, Universal Robots, PX4 drones, and robots with an adapter. The robot file says which. The address is the one that you enter in the app, and [Run on a real robot](real-robots.md) says what to start on the robot's side.

What is different from a simulation:

- `sim.step(seconds)` waits until the time has really passed.
- The robot moves only when your program tells it to, at `speed` times its speed limits. Start low.
- It stops by itself when no command and no `step` comes for two seconds, such as when the program ends or fails. Keep the emergency stop at hand all the same.
- `robot.position` is where the robot believes it is, counted from where it was switched on, or on its own map. Nobody knows where it really is.
- Arms move with `move_tool`, which avoids obstacles, and not with `move_joints`. Faults cannot be added, and `reset` does not exist.
- `sim.silence` says how long the robot has not been heard, and `sim.problem` what went wrong, such as a lost connection.
