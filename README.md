# Robo-Sim

A light robot simulator for Windows, Linux, and macOS. It simulates wheeled robots, drones, and robot arms, and drives real ones with the same control program. It ships as a single file with no installer. It is written in [Rust](https://www.rust-lang.org/), with [Bevy](https://bevy.org/) for 3D and [Rapier](https://rapier.rs/) for physics.

**[Download the latest release](#download)**

![A warehouse robot drives around shelves to its goal. Laser hits are red, the map it draws is purple, and its planned path is green](docs/screenshots/amr.png)

| Drone | Robot arm |
| --- | --- |
| ![A quadcopter flies between the shelves of the same warehouse](docs/screenshots/drone.png) | ![A six-axis arm moves its tool over a table, with its joint angles in the panel](docs/screenshots/arm.png) |

- **Wheeled robots** with differential or omnidirectional drive. They map with a laser scanner, plan a path, and go around obstacles, moving ones included.
- **Quadcopters** with simulated rotors and a flight controller, using the same mapping and planning.
- **Robot arms** from any URDF file, with inverse kinematics and smooth joint motions.
- **One brain for both worlds.** The control program gets sensor messages and returns commands. It cannot tell a simulated robot from a real one.
- **ROS 2 messages.** Robots that run ROS 2 connect through the standard Zenoh bridge, without ROS on your computer.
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

- Choose a robot and a scene. Click on the floor to send a wheeled robot or a drone there. For an arm, set the tool position and choose **Go**.
- Right mouse button turns the view, middle button moves it, and the wheel zooms.
- **STOP** or **Space** cancels the goal. **P** pauses the simulation.
- **Real robot** connects to a robot on the network. Read [Run on a real robot](docs/real-robots.md) first.
- **Check for updates**, on by default, asks GitHub for a newer release when the app starts. **Update** downloads the file for your computer, checks it against the release's SHA-256 checksums, replaces the app, and restarts. This uses the system `curl`. Development builds don't check.

The app keeps everything in **Robo-Sim Data** beside it: `robots/`, `scenes/`, and `settings.toml`. **Open folder** shows it.

## Add a robot or a scene

Copy a file in `robots/` or `scenes/`, change it, and choose **Reload files**. The [included files](robots/) explain each value. To use your own arm, point `urdf` at its URDF file:

```toml
name = "My arm"

[type.arm]
urdf = "my_arm/my_arm.urdf"
tool_link = "tool0"
home = [0.0, 0.5, 1.4, 0.0, 1.2, 0.0]   # radians
speed = 0.5                             # fraction of the URDF's speed limits
```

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
- Arms avoid the floor, but not other obstacles or themselves.
- Drones map one horizontal layer at their flight height.
- The control program has been tested against simulated robots and plain ROS 2 nodes, not yet on physical hardware.

## Build from source

Builds run in Docker, so nothing else needs to be installed. From the project folder:

```sh
docker compose run --rm check         # formatting, Clippy, Windows check, and tests
docker compose run --rm build         # optimized Linux programs in target/release/
docker compose run --rm windows       # optimized Windows programs
docker compose run --rm screenshots   # regenerate the images in docs/screenshots/
docker compose run --rm shell         # a shell with the Rust toolchain
tests/ros2/run.sh                     # drive plain ROS 2 robots; run build first
```

| Folder | Contents |
| --- | --- |
| [crates/robo-msgs](crates/robo-msgs/) | Messages in the ROS 2 format, and the robot file |
| [crates/robo-brain](crates/robo-brain/) | Mapping, planning, driving, and arm kinematics. Does not know the simulator. |
| [crates/robo-sim](crates/robo-sim/) | Physics, sensors, and scenes, without a window. Includes `robo-run`. |
| [crates/robo-link](crates/robo-link/) | The network connection, `robo-brain-node`, and `robo-sim-node` |
| [crates/robo-app](crates/robo-app/) | The desktop app |
| [docs](docs/) | [Design](docs/design.md), [real robots](docs/real-robots.md), and [releasing](docs/releases.md) |
