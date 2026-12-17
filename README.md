# <img src="assets/app_icon.png" alt="" width="36" height="36" align="absmiddle"> Robo-Sim

A light robot simulator for Windows, Linux, and macOS, made to take a mission from the simulation straight to the real robot. Try it on wheeled robots, robot dogs, humanoids, drones, robot arms, and small educational robots from many makers. When it works, the same control program drives the real one. It needs no installer: download it, open it, and click where the robot should go. It is written in [Rust](https://www.rust-lang.org/), with [Bevy](https://bevy.org/) for 3D and [Rapier](https://rapier.rs/) for physics.

[![Latest release](https://img.shields.io/github/v/release/jmazyar/Robo-Sim?label=latest%20release&logo=github&sort=semver)](https://github.com/jmazyar/Robo-Sim/releases/latest)
[![Downloads](https://img.shields.io/github/downloads/jmazyar/Robo-Sim/total?logo=github)](https://github.com/jmazyar/Robo-Sim/releases)
[![Built with Rust](https://img.shields.io/badge/built%20with-Rust-CE422B?logo=rust&logoColor=white)](https://www.rust-lang.org/)
[![Built with Bevy](https://img.shields.io/badge/built%20with-Bevy-232326?logo=bevy&logoColor=white)](https://bevy.org/)

<p align="center">
  <a href="#download"><img src="https://img.shields.io/badge/Download-Windows%20%C2%B7%20Linux%20%C2%B7%20macOS-2563EB?style=for-the-badge&logo=github&logoColor=white&labelColor=EE7F1F" alt="Download for Windows, Linux, and macOS" height="52"></a>
  <br>
  <sub>Simulate your robot, then run the same mission on the real one.</sub>
</p>

![A warehouse robot drives around shelves to its goal. Laser hits are red, the map it draws is purple, and its planned path is green](docs/screenshots/amr.png)

| Drone | Robot arm |
| --- | --- |
| ![A quadcopter flies between the shelves of the same warehouse](docs/screenshots/drone.png) | ![A six-axis arm moves its tool over a table, with its joint angles in the panel](docs/screenshots/arm.png) |

| Unitree Go2, from the library | ABB IRB 120, from the library |
| --- | --- |
| ![A Unitree Go2 walks through the warehouse](docs/screenshots/walking.png) | ![An ABB IRB 120 arm on an empty floor](docs/screenshots/market-arm.png) |

| The scene editor | Live graphs |
| --- | --- |
| ![The scene editor, with buttons to add walls, shelves, tables, crates, pillars, and people](docs/screenshots/editor.png) | ![Graphs of speed, turning, and the distance to the nearest obstacle](docs/screenshots/graphs.png) |

| From the simulation to the real robot | The robot library |
| --- | --- |
| ![A window with four steps: test the mission, connect, check what the robot sends, and let it drive](docs/screenshots/real.png) | ![The robot library, with a search box and a button for every robot](docs/screenshots/library.png) |

- **A library of robots** from Unitree, ABB, KUKA, Universal Robots, DJI, Franka, FANUC, Boston Dynamics, and others. Choose one, and the app downloads its 3D model and sets everything up.
- **Works with other simulators.** Import robots and scenes from Gazebo and MuJoCo files, and [export yours](docs/other-simulators.md) to Gazebo, MuJoCo, and everything that reads URDF.
- **Wheeled robots** with differential or omnidirectional drive. They map with a laser scanner, plan a path, and go around obstacles, moving ones included.
- **Quadcopters** with simulated rotors and a flight controller, using the same mapping and planning.
- **Walking robots**, steered like wheeled ones. Their own controller does the walking, as on the real machines.
- **Robot arms** that plan around obstacles and around themselves.
- **From the simulation to the real robot** in four steps in one window: test the mission, connect, check the sensors, and drive. You can [practise it](docs/guide.md#5-move-to-the-real-robot) with a virtual robot first.
- **One brain for both worlds.** The control program gets sensor messages and returns commands. It cannot tell a simulated robot from a real one.
- **With or without ROS.** Connects to ROS 2 robots through the standard Zenoh bridge, to PX4 drones by MAVLink, to Universal Robots arms directly, to a [Roomba or an Arduino](docs/real-robots.md#roomba-and-create-2) on a cable, and to anything else through a [small adapter program](examples/adapter.py) in any language.
- **A scene editor**, and scenes and robots in short text files, with STL, OBJ, and DAE models.
- **Finds out how reliable a robot is.** [Test suites](#test-suites) repeat a mission with different starts, obstacles, and people, and with sensors that drift, lag, or fail. Any run can be watched again.
- **[Python](docs/python.md)** for your own experiments and robot brains.
- **Runs without a window** too, many times faster than real time.

## Contents

- [Download](#download)
- [Using the app](#using-the-app)
- [Robots in the library](#robots-in-the-library)
- [Add a robot or a scene of your own](#add-a-robot-or-a-scene-of-your-own)
- [Run without a window](#run-without-a-window)
- [Test suites](#test-suites)
- [Limits](#limits)
- [Build from source](#build-from-source)

## Download

| Platform | App | Robot tools, without a window |
| --- | --- | --- |
| **Windows** | [x64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-sim-windows-x64.exe) · [ARM64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-sim-windows-arm64.exe) | |
| **Linux** | [x64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-sim-linux-x64.tar.gz) · [ARM64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-sim-linux-arm64.tar.gz) | [x64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-tools-linux-x64.tar.gz) · [ARM64 (Jetson, Raspberry Pi)](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-tools-linux-arm64.tar.gz) |
| **macOS** | [Apple Silicon and Intel](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-sim-macos-universal.zip) | |

Direct links always download the newest version. The app needs Windows 10 or macOS 11 at least. Checksums and older versions are on the [releases page](https://github.com/jmazyar/Robo-Sim/releases).

### Installation notes

Put the file in a folder you can write to, then open it. The files are unsigned:

- **Windows:** if SmartScreen warns, choose **More info**, then **Run anyway**.
- **macOS:** move the app out of Downloads first, then Control-click it and choose **Open** the first time.
- **Linux:** extract the archive and run `robo-sim`. A Vulkan graphics driver is needed.

## Using the app

The **[user guide](docs/guide.md)** goes from the first start to a real robot, step by step. In short:

- **Get robots** opens the library. **Get** downloads a robot and starts it. Each robot says how far it has been tested.
- To import a robot or a scene, drop its file on the window and say what it is. For a robot, then check the sizes and speeds in its `robot.toml`.
- Choose a robot and a scene. Click on the floor to send a wheeled robot or a drone there, and **Shift**-click to add more stops. For an arm, set the tool position and choose **Go**.
- **Edit scene** opens the scene editor. Drag things to move them, and change sizes and weights in its window.
- **Export** writes the robot and the scene for [another simulator](docs/other-simulators.md).
- **Graphs** shows speed, turning, and distances while the robot moves, and saves them as a CSV file.
- **Sensor errors** makes the simulated sensors worse, to see what the robot makes of it.
- **Run on the real robot** leads from the simulation to a robot on the network, or to a virtual one to practise. [Run on a real robot](docs/real-robots.md) has the details for each kind.
- **Check for updates**, on by default, asks GitHub for a newer release when the app starts. **Update** downloads the file for your computer, checks it against the release's SHA-256 checksums, replaces the app, and restarts. This uses the system `curl`. Development builds don't check.

| | |
| --- | --- |
| Right mouse button, middle button, wheel | Turn, move, and zoom the view |
| Arrow keys | Drive by hand |
| **Space** | Stop the robot |
| **P**, **.** | Pause, and go on by one step |
| **R** | Start again |
| **F** | Follow the robot with the camera |
| In the editor: **R**, **Ctrl+D**, **Delete**, **Ctrl+Z** | Turn, copy, remove, and undo |

The app keeps everything in **Robo-Sim Data** beside it: `robots/`, `scenes/`, and `settings.toml`. **Open folder** shows it.

## Robots in the library

| Kind | Robots |
| --- | --- |
| Arms | ABB IRB 120, IRB 1200, IRB 6700, GoFa; AgileX PiPER; FANUC CRX-5iA; Franka FR3; KUKA KR 10, KR 210, LBR iiwa 14; TheRobotStudio SO-101; UFACTORY Lite 6, xArm 7; Unitree Z1; Universal Robots UR5e, UR10e |
| Walking | ANYbotics ANYmal C; Booster T1; Boston Dynamics Spot; Unitree Go2, G1, H1 |
| Wheels | MiR100; TurtleBot3 Burger, Waffle Pi; TurtleBot 4 Lite |
| Cleaning and learning | iRobot Create 3; iRobot Roomba 500 to 800 and Create 2; your own two-wheel robot with an Arduino |
| Drones | Bitcraze Crazyflie 2; DJI Matrice 350 RTK, Mavic 3 Enterprise; Holybro X500 V2; Skydio X2 |

The names belong to their makers, who are not connected with this project. The models are public ones, and each robot's folder names its source and license. DJI publishes no models, so its drones have simplified shapes.

How far each kind of connection has been tested:

| Robot | Tested with |
| --- | --- |
| Universal Robots UR5e, UR10e | The maker's simulator, which runs the real controller software |
| PX4 drones | PX4's simulator, which runs the real flight software |
| Unitree Go2, G1, H1 | Unitree's own message definitions, without a robot or a simulator behind them |
| ROS 2 robots | Plain ROS 2 nodes. The ABB, KUKA, and other makers' drivers have not been tried. |
| Roomba, Arduino | A stand-in for the Roomba that follows iRobot's document, and the Arduino sketch running on a PC |
| DJI, Skydio | Simulation only: the makers offer no open connection |

Nothing has been tested on physical hardware yet. If you have one of these robots, a report is welcome.

[Add a robot to the library](docs/add-a-robot.md) explains how to contribute one.

## Add a robot or a scene of your own

Import a file or use the scene editor in the app. Or copy a file in `robots/` or `scenes/`, change it, and choose **Reload files**. The [included files](robots/) explain each value.

A 3D model of a building or machine becomes an obstacle in a scene:

```toml
[[mesh]]
file = "hall.stl"
scale = 0.001   # for models in millimetres
```

## Run without a window

```sh
robo-run robots/amr.toml scenes/warehouse.toml --goal 10,6
```

This runs one mission at full speed and exits with 0 only if the robot arrived without touching anything. `robo-run` and the other programs below are in the robot tools.

## Test suites

One good run proves little. A suite repeats a mission many times, each time a little different:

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

It exits with 0 only if enough runs succeeded, so it can guard your own project. `--json` writes all results to a file. Every run has a number, and the same number gives the same run. To watch one:

```sh
robo-sim --suite suites/bad-sensors.toml --seed 7
```

The [included suites](suites/) explain every setting.

## Limits

- The brain corrects the drift of wheels and feet with its laser scanner and the map it draws. It must start where you say it does, and it does not recognize a place after a long way around. In a large hall, a scanner that sees only a few metres is not enough. Drones must know their own position.
- Arms avoid the obstacles in the scene file. They have no camera, so they don't notice anything else.
- Robots without a laser scanner also know only the scene file.
- Walking is not simulated: the body moves as commanded, and the legs are only for show. Stairs and falls don't exist.
- Grippers don't move yet, there are no cameras, and there is only one robot at a time.
- Drones map one horizontal layer at their flight height.

## Build from source

Builds run in Docker, so nothing else needs to be installed. From the project folder:

```sh
docker compose run --rm check         # formatting, Clippy, Windows check, and tests
docker compose run --rm build         # optimized Linux programs in target/release/
docker compose run --rm windows       # optimized Windows programs
docker compose run --rm screenshots   # regenerate the images in docs/screenshots/
docker compose run --rm shell         # a shell with the Rust toolchain
tests/ros2/run.sh                     # these need a build first: plain ROS 2 robots,
tests/px4/run.sh                      # PX4's simulator,
tests/ur/run.sh                       # Universal Robots' simulator,
tests/unitree/run.sh                  # Unitree's messages,
tests/json/run.sh                     # the example adapter,
tests/serial/run.sh                   # the adapter for Roomba and Arduino,
tests/python/run.sh                   # Python,
tests/simulators/run.sh               # and exports in Gazebo and MuJoCo
```

Builds use at most 4 processor cores and 8 GB of memory, to leave room for other programs. To give them more: `CPUS=8 MEMORY=12g docker compose run --rm build`.

| Folder | Contents |
| --- | --- |
| [crates/robo-msgs](crates/robo-msgs/) | Messages in the ROS 2 format, and the robot file |
| [crates/robo-brain](crates/robo-brain/) | Mapping, planning, driving, and arm kinematics. Does not know the simulator. |
| [crates/robo-sim](crates/robo-sim/) | Physics, sensors, scenes, and test suites, without a window. Includes `robo-run` and `robo-test`. |
| [crates/robo-models](crates/robo-models/) | Import and export, the robot library, `robo-check`, and `robo-serve` for Python |
| [crates/robo-link](crates/robo-link/) | The connections to robots, `robo-brain-node`, and `robo-sim-node` |
| [crates/robo-app](crates/robo-app/) | The desktop app |
| [catalog](catalog/) | The robots of the library |
| [examples](examples/) | Adapters for robots without ROS, and an Arduino sketch |
| [suites](suites/) | Test suites |
| [python](python/) | The Python module |
| [docs](docs/) | [User guide](docs/guide.md), [other simulators](docs/other-simulators.md), [Python](docs/python.md), [adding robots](docs/add-a-robot.md), [design](docs/design.md), [real robots](docs/real-robots.md), and [releasing](docs/releases.md) |
