# Robo-Sim

A light robot simulator for Windows, Linux, and macOS. It simulates wheeled robots, robot dogs, humanoids, drones, and robot arms from many makers, and drives real ones with the same control program. It ships as a single file with no installer. It is written in [Rust](https://www.rust-lang.org/), with [Bevy](https://bevy.org/) for 3D and [Rapier](https://rapier.rs/) for physics.

**[Download the latest release](#download)**

![A warehouse robot drives around shelves to its goal. Laser hits are red, the map it draws is purple, and its planned path is green](docs/screenshots/amr.png)

| Drone | Robot arm |
| --- | --- |
| ![A quadcopter flies between the shelves of the same warehouse](docs/screenshots/drone.png) | ![A six-axis arm moves its tool over a table, with its joint angles in the panel](docs/screenshots/arm.png) |

| Unitree Go2, from the library | ABB IRB 120, from the library |
| --- | --- |
| ![A Unitree Go2 walks through the warehouse](docs/screenshots/walking.png) | ![An ABB IRB 120 arm on an empty floor](docs/screenshots/market-arm.png) |

![The robot library, with a search box and a button for every robot](docs/screenshots/library.png)

- **A library of robots** from Unitree, ABB, KUKA, Universal Robots, DJI, Franka, FANUC, Boston Dynamics, and others. Choose one, and the app downloads its 3D model and sets everything up.
- **Import your own** from a URDF, xacro, or MJCF file.
- **Wheeled robots** with differential or omnidirectional drive. They map with a laser scanner, plan a path, and go around obstacles, moving ones included.
- **Quadcopters** with simulated rotors and a flight controller, using the same mapping and planning.
- **Walking robots**, steered like wheeled ones. Their own controller does the walking, as on the real machines.
- **Robot arms** that plan around obstacles and around themselves.
- **One brain for both worlds.** The control program gets sensor messages and returns commands. It cannot tell a simulated robot from a real one.
- **With or without ROS.** Connects to ROS 2 robots through the standard Zenoh bridge, to PX4 drones by MAVLink, to Universal Robots arms directly, and to anything else through a [small adapter program](examples/adapter.py) in any language.
- **Your own robots and scenes** in short text files, with STL, OBJ, and DAE models.
- **Runs without a window** too, many times faster than real time, for automated tests.

## Download

[![Latest release](https://img.shields.io/github/v/release/jmazyar/Robo-Sim?label=latest%20release&logo=github&sort=semver)](https://github.com/jmazyar/Robo-Sim/releases/latest)
[![Downloads](https://img.shields.io/github/downloads/jmazyar/Robo-Sim/total?logo=github)](https://github.com/jmazyar/Robo-Sim/releases)
[![Made with Rust](https://img.shields.io/badge/made%20with-Rust-CE422B?logo=rust&logoColor=white)](https://www.rust-lang.org/)
[![Made with Bevy](https://img.shields.io/badge/made%20with-Bevy-232326?logo=bevy&logoColor=white)](https://bevy.org/)

Download the file for your computer from the [latest release](https://github.com/jmazyar/Robo-Sim/releases/latest):

| Platform | File |
| --- | --- |
| Windows 10 and 11 | [x64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-sim-windows-x64.exe) or [ARM64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-sim-windows-arm64.exe) |
| Linux | [x64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-sim-linux-x64.tar.gz) or [ARM64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-sim-linux-arm64.tar.gz) |
| macOS 11 and later | [Universal](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-sim-macos-universal.zip) |
| Robot tools for Linux, without a window | [x64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-tools-linux-x64.tar.gz) or [ARM64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-tools-linux-arm64.tar.gz) (Jetson, Raspberry Pi) |

Put the file in a folder you can write to, then open it. The files are unsigned:

- **Windows:** if SmartScreen warns, choose **More info**, then **Run anyway**.
- **macOS:** move the app out of Downloads first, then Control-click it and choose **Open** the first time.
- **Linux:** extract the archive and run `robo-sim`. A Vulkan graphics driver is needed.

## Using the app

- **Get or import robots** opens the library. **Get** downloads a robot and starts it. Each robot says how far it has been tested.
- To import a model, drop its file on the window and say what kind of robot it is. Then check the sizes and speeds in its `robot.toml`.
- Choose a robot and a scene. Click on the floor to send a wheeled robot or a drone there. For an arm, set the tool position and choose **Go**.
- Right mouse button turns the view, middle button moves it, and the wheel zooms.
- **STOP** or **Space** cancels the goal. **P** pauses the simulation.
- **Real robot** connects to a robot on the network. Read [Run on a real robot](docs/real-robots.md) first.
- **Check for updates**, on by default, asks GitHub for a newer release when the app starts. **Update** downloads the file for your computer, checks it against the release's SHA-256 checksums, replaces the app, and restarts. This uses the system `curl`. Development builds don't check.

The app keeps everything in **Robo-Sim Data** beside it: `robots/`, `scenes/`, and `settings.toml`. **Open folder** shows it.

## Robots in the library

| Kind | Robots |
| --- | --- |
| Arms | ABB IRB 120, IRB 1200, IRB 6700, GoFa; AgileX PiPER; FANUC CRX-5iA; Franka FR3; KUKA KR 10, KR 210, LBR iiwa 14; UFACTORY Lite 6, xArm 7; Unitree Z1; Universal Robots UR5e, UR10e |
| Walking | ANYbotics ANYmal C; Booster T1; Boston Dynamics Spot; Unitree Go2, G1, H1 |
| Wheels | MiR100; TurtleBot3 Burger, Waffle Pi |
| Drones | Bitcraze Crazyflie 2; DJI Matrice 350 RTK, Mavic 3 Enterprise; Holybro X500 V2; Skydio X2 |

The names belong to their makers, who are not connected with this project. The models are public ones, and each robot's folder names its source and license. DJI publishes no models, so its drones have simplified shapes.

How far each kind of connection has been tested:

| Robot | Tested with |
| --- | --- |
| Universal Robots UR5e, UR10e | The maker's simulator, which runs the real controller software |
| PX4 drones | PX4's simulator, which runs the real flight software |
| Unitree Go2, G1, H1 | Unitree's own message definitions, without a robot or a simulator behind them |
| ROS 2 robots | Plain ROS 2 nodes. The ABB, KUKA, and other makers' drivers have not been tried. |
| DJI, Skydio | Simulation only: the makers offer no open connection |

Nothing has been tested on physical hardware yet. If you have one of these robots, a report is welcome.

[Add a robot to the library](docs/add-a-robot.md) explains how to contribute one.

## Add a robot or a scene of your own

Import a model in the app, or copy a file in `robots/` or `scenes/`, change it, and choose **Reload files**. The [included files](robots/) explain each value.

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

This runs one mission at full speed and exits with 0 only if the robot arrived without touching anything.

## Limits

- The brain trusts the robot's own position (`odom`). Wheel odometry drifts, so for longer drives a real robot must supply a corrected position. The brain does not localize yet.
- Arms avoid the obstacles in the scene file. They have no camera, so they don't notice anything else.
- Robots without a laser scanner also know only the scene file.
- Walking is not simulated: the body moves as commanded, and the legs are only for show. Stairs and falls don't exist.
- Grippers don't move yet.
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
tests/json/run.sh                     # and the example adapter
```

| Folder | Contents |
| --- | --- |
| [crates/robo-msgs](crates/robo-msgs/) | Messages in the ROS 2 format, and the robot file |
| [crates/robo-brain](crates/robo-brain/) | Mapping, planning, driving, and arm kinematics. Does not know the simulator. |
| [crates/robo-sim](crates/robo-sim/) | Physics, sensors, and scenes, without a window. Includes `robo-run`. |
| [crates/robo-models](crates/robo-models/) | Model import, the robot library, and `robo-check` |
| [crates/robo-link](crates/robo-link/) | The connections to robots, `robo-brain-node`, and `robo-sim-node` |
| [crates/robo-app](crates/robo-app/) | The desktop app |
| [catalog](catalog/) | The robots of the library |
| [docs](docs/) | [Adding robots](docs/add-a-robot.md), [design](docs/design.md), [real robots](docs/real-robots.md), and [releasing](docs/releases.md) |
