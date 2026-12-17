# Python

[robosim.py](../python/robosim.py) runs simulations from a Python program. It needs Python 3.8 or newer and no other packages. The simulation runs in the Robo-Sim app without a window, or in `robo-serve` from the robot tools.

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

## Two ways to control a robot

| Robo-Sim plans the way | Your program decides |
| --- | --- |
| `robot.navigate_to(x, y, z)` | `robot.drive(forward, left, up, turn)` |
| `robot.move_tool(x, y, z)` | `robot.move_joints({"joint_1": 0.5})` |

[examples/wander.py](../examples/wander.py) is a small robot brain of its own that uses only the laser scanner.

## Time

Time passes only in `sim.step(seconds)`. So a program may think as long as it likes, and a run can be many times faster than real time. The same `seed` gives exactly the same run. `sim.reset(seed=2)` starts again.

## Sensor errors

```python
robosim.Simulation("amr", faults={"drift": 0.01, "lost_messages": 0.1, "delay": 0.1})
```

[suites/bad-sensors.toml](../suites/bad-sensors.toml) lists all of them. `robot.position` is where the robot really is, `robot.odometry` what it measured, and `robot.estimate` where its own program thinks it is.
