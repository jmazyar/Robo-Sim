# <img src="assets/app_icon.png" alt="" width="36" height="36" align="absmiddle"> Robo-Sim

A light robot simulator for Windows, Linux, and macOS, made to take a mission from the simulation straight to the real robot. Try it on wheeled robots, robot dogs, humanoids, drones, robot arms, and small educational robots from many makers. When it works, the same control program drives the real one. It needs no installer: download it, open it, and click where the robot should go. It is written in [Rust](https://www.rust-lang.org/), with [Bevy](https://bevy.org/) for 3D and [Rapier](https://rapier.rs/) for physics.

[![Latest release](https://img.shields.io/github/v/release/jmazyar/Robo-Sim?label=latest%20release&logo=github&sort=semver)](https://github.com/jmazyar/Robo-Sim/releases/latest)
[![Downloads](https://img.shields.io/github/downloads/jmazyar/Robo-Sim/total?logo=github)](https://github.com/jmazyar/Robo-Sim/releases)
[![Built with Rust](https://img.shields.io/badge/built%20with-Rust-CE422B?logo=rust&logoColor=white)](https://www.rust-lang.org/)
[![Built with Bevy](https://img.shields.io/badge/built%20with-Bevy-232326?logo=bevy&logoColor=white)](https://bevy.org/)
[![Built with egui](https://img.shields.io/badge/built%20with-egui-4B6EAF)](https://www.egui.rs/)
[![Built with Rapier](https://img.shields.io/badge/built%20with-Rapier-2F855A)](https://rapier.rs/)
[![Built with Zenoh](https://img.shields.io/badge/built%20with-Zenoh-0A5BAA)](https://zenoh.io/)
[![Programs in Python](https://img.shields.io/badge/programs%20in-Python%203.8%2B-3776AB?logo=python&logoColor=white)](docs/python.md)

<p align="center">
  <a href="#download"><img src="https://img.shields.io/badge/Download-Windows%20%C2%B7%20Linux%20%C2%B7%20macOS-2563EB?style=for-the-badge&logo=github&logoColor=white&labelColor=EE7F1F" alt="Download for Windows, Linux, and macOS" height="52"></a>
  <br>
  <sub>Simulate your robot, then run the same mission on the real one.</sub>
</p>

<p align="center">
  <a href="https://github.com/sponsors/jmazyar"><img alt="Sponsor" src="https://img.shields.io/badge/Sponsor-EA4AAA?style=for-the-badge&logo=githubsponsors&logoColor=white"></a>
  <a href="https://paypal.me/JMazyar"><img alt="Donate with PayPal" src="https://img.shields.io/badge/PayPal-003087?style=for-the-badge&logo=paypal&logoColor=white"></a>
</p>

<p align="center">
  <img src="docs/screenshots/amr.png" width="49%" alt="A warehouse robot drives around shelves to its goal. Laser hits are red, the map it draws is purple, and its planned path is green">
  <img src="docs/screenshots/arm.png" width="49%" alt="A six-axis arm moves its tool over a table, with its joint angles in the panel">
</p>

<details>
<summary>More screenshots</summary>

<p align="center">
  <img src="docs/screenshots/drone.png" width="49%" alt="A quadcopter flies between the shelves of the warehouse">
  <img src="docs/screenshots/walking.png" width="49%" alt="A Unitree Go2 from the library walks through the warehouse">
</p>
<p align="center">
  <img src="docs/screenshots/hospital.png" width="49%" alt="A robot drives down a hospital corridor, past people walking and rooms with beds">
  <img src="docs/screenshots/drone-course.png" width="49%" alt="A quadcopter flies through the gates of the drone course, past trees and a building">
</p>
<p align="center">
  <img src="docs/screenshots/humanoid.png" width="49%" alt="A Unitree G1 humanoid from the library walks through the warehouse">
  <img src="docs/screenshots/market-arm.png" width="49%" alt="An ABB IRB 120 arm from the library on an empty floor">
</p>
<p align="center">
  <img src="docs/screenshots/sensors.png" width="49%" alt="What the robot's camera sees, its depth picture, and the points of a 3D lidar">
  <img src="docs/screenshots/faults.png" width="49%" alt="The Faults window, with noisy sensors, sloppy motors, and a connection that breaks">
</p>
<p align="center">
  <img src="docs/screenshots/editor.png" width="49%" alt="The scene editor, with buttons to add walls, shelves, tables, crates, pillars, people, ramps, sills, and glass walls">
  <img src="docs/screenshots/graphs.png" width="49%" alt="Graphs of speed, turning, and the distance to the nearest obstacle">
</p>
<p align="center">
  <img src="docs/screenshots/real.png" width="49%" alt="A window with four steps: test the mission, connect, check what the robot sends, and let it drive">
  <img src="docs/screenshots/library.png" width="49%" alt="The robot library, with a search box and a button for every robot">
</p>
<p align="center">
  <img src="docs/screenshots/light.png" width="49%" alt="The light theme, with an omnidirectional robot in the warehouse">
  <img src="docs/screenshots/welcome.png" width="49%" alt="The tips for the first start">
</p>

</details>

- **A library of robots** from Unitree, ABB, KUKA, Universal Robots, DJI, Franka, FANUC, Boston Dynamics, and others. Choose one, and the app downloads its 3D model and sets everything up.
- **Works with other simulators.** A wizard imports robots and scenes from Gazebo, MuJoCo, and everything that writes URDF, and ROS maps. It can also read a robot from a real ROS 2 robot, from what it tells about itself. You can [export yours](docs/other-simulators.md) to Gazebo, MuJoCo, and everything that reads URDF.
- **Wheeled robots** with differential or omnidirectional drive. They map with a laser scanner, a 3D lidar or a depth camera, plan a path, and go around obstacles, moving ones included. Robots without a scanner find obstacles with their bumper.
- **Quadcopters** with simulated rotors and a flight controller, using the same mapping and planning.
- **Walking robots**, steered like wheeled ones. Their own controller does the walking, as on the real machines.
- **Several robots in one scene**, each with a brain of its own. They see each other with their sensors, plan around each other, and programs talk to each one by its name. Up to 24 robots fit in a scene, and several real robots connect at once too, up to 24, and a project remembers them all.
- **Routes** of spots, clicked on the map, with things to do at each: sit down or stand up, move the arm to a saved pose, grip, take photos, wait, say something, or find a thing.
- **Robot arms** that plan around obstacles and around themselves, and pick up and put down things with a gripper. Arms can ride on wheeled and walking robots, poses can be saved by name, and **💪 Reach** shows where the tool can reach.
- **From the simulation to the real robot** in four steps: test the mission, connect, check the sensors, and drive. Or just connect and watch what the robot senses: its position and speed, its laser, its joints, and its camera. You can [practise it](docs/guide.md#5-move-to-the-real-robot) with a virtual robot first.
- **Cameras, depth cameras, and 3D lidars** for every robot: in the simulation, and from a real robot's topics. Pictures, depth, and points in 3D, which are also drawn in the 3D view.
- **Works with ROS 2 tools.** Shows a robot's tf frames, Nav2's costmaps and planned path, and tells AMCL where the robot stands, as RViz does. You choose who drives, locates and maps: this app, or the robot's own Nav2, AMCL and SLAM, such as slam_toolbox, Cartographer or RTAB-Map. Arms can be moved by the robot's MoveIt.
- **One brain for both worlds.** The control program gets sensor messages and returns commands. It cannot tell a simulated robot from a real one.
- **With or without ROS.** Connects to ROS 2 robots through the standard Zenoh bridge, to PX4 drones by MAVLink, to Universal Robots arms directly, to a [Roomba or an Arduino](docs/real-robots.md#roomba-and-create-2) on a cable, and to anything else through a [small adapter program](examples/adapter.py) in any language.
- **Real places as scenes.** Let the real robot draw a map of the place, and practise in a scene made from it, or make a scene from a floor plan, as a picture or a PDF. Saved maps are in the format of ROS, and the robot finds where it stands on one by itself. A ROS robot's own map, such as from slam_toolbox, can be used live.
- **A scene editor**, and scenes and robots in short text files, with STL, OBJ, and DAE models.
- **Finds out how reliable a robot is.** [Test suites](#test-suites) repeat a mission with different starts, obstacles, and people, and with sensors that drift, lag, or fail, motors that slip, connections that drop, and robots carried away. Any run can be watched again.
- **Runs and a ghost.** Record a run, play it back on a timeline, and race a new try against its ghost. Try a real robot's run again in the simulation, ask **Why did it fail?**, and match the simulated robot's motors to the real one's.
- **[Python](docs/python.md)** for your own experiments and robot brains.
- **[AI](docs/ai.md):** programs that see things with the camera and go to them, programs written from a task in plain language, an AI that drives the robot live, and [missions](docs/missions.md) such as "find and photograph the red crate". They run the same in the simulation and on the real robot, where the AI drives only once you allow it.
- **Runs without a window** too, many times faster than real time.

## Contents

- [Download](#download)
- [Using the app](#using-the-app)
- [How it works](#how-it-works)
- [Robots in the library](#robots-in-the-library)
- [Add a robot or a scene of your own](#add-a-robot-or-a-scene-of-your-own)
- [Run without a window](#run-without-a-window)
- [Test suites](#test-suites)
- [Limits](#limits)

## Download

| Platform | App | Robot tools, without a window |
| --- | --- | --- |
| **Windows** | [x64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-sim-windows-x64.exe) · [ARM64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-sim-windows-arm64.exe) | |
| **Linux** | [x64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-sim-linux-x64.tar.gz) · [ARM64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-sim-linux-arm64.tar.gz) | [x64](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-tools-linux-x64.tar.gz) · [ARM64 (Jetson, Raspberry Pi)](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-tools-linux-arm64.tar.gz) |
| **macOS** | [Apple Silicon and Intel](https://github.com/jmazyar/Robo-Sim/releases/latest/download/robo-sim-macos-universal.zip) | |

Direct links always download the newest version. The app needs Windows 10 or macOS 11 at least. Checksums are on the [releases page](https://github.com/jmazyar/Robo-Sim/releases).

### Installation notes

Put the file in a folder you can write to, then open it. The files are unsigned:

- **Windows:** if SmartScreen warns, choose **More info**, then **Run anyway**.
- **macOS:** move the app out of Downloads first, then Control-click it and choose **Open** the first time.
- **Linux:** extract the archive and run `robo-sim`. A Vulkan graphics driver is needed.

## Using the app

The **[user guide](docs/guide.md)** goes from the first start to a real robot, step by step. In short:

- The menus hold everything; the panel on the left holds what you need while the robot runs; the line at the bottom shows where it is and how it is doing.
- **Robots → Get robots** opens the library. **Get** downloads a robot and starts it. Each robot says how far it has been tested.
- To import a robot, a scene, or a map, choose **File → Import…**, or drop its file on the window. For a robot, then check the sizes and speeds in its `robot.toml`.
- Choose a robot and a scene. Turn on **⌖ Click to send** in the toolbar, or press **G**, and click on the floor to send a wheeled robot or a drone there; **Shift**+click adds more stops. For an arm, set the tool position and choose **Go**.
- With several robots, **Robot:** at the top of the panel chooses the one that the panel, the Drive pad and the windows act on. **Robots → Add a robot here…** adds one.
- A plain click moves nothing unless **Click to send** or **📌 Mark spots** in the toolbar is on: a drag turns the view, **Shift**+drag moves it, and **Ctrl**+drag zooms. A robot with a laser scanner draws a map as it drives; the **Map** tab of the Navigation window saves it and makes a scene of it. Its **Route** tab sends the robot from spot to spot, marked with a click on the map, and has it sit, move its arm or take photos at each. **Scene → Scene editor…** opens the scene editor: drag things to move them, and change sizes and weights in its window.
- **File → Export** writes the robot and the scene for [another simulator](docs/other-simulators.md).
- **Navigate → Graphs…** shows speed, turning, and distances while the robot moves, and saves them as a CSV file. **Navigate → Runs and ghost…** records runs to play back and compare.
- **Robots → Faults** makes the simulated robot as imperfect as a real one: noisy sensors, sloppy motors, a slippery floor, a connection that breaks. See what the robot makes of it.
- **Run on the real robot** leads from the simulation to a robot on the network, or to a virtual one to practise. [Run on a real robot](docs/real-robots.md) has the details for each kind.
- **Check for updates** in **Help → About Robo-Sim**, on by default, asks GitHub for a newer release when the app starts. **Update** downloads the file for your computer, checks it against the release's SHA-256 checksums, replaces the app, and restarts. This uses the system `curl`. Development builds don't check.

| | |
| --- | --- |
| Right mouse button, middle button, wheel | Turn, move, and zoom the view |
| Arrow keys | Drive by hand |
| **Space** | Stop the robot |
| **P**, **.** | Pause, and go on by one step |
| **R** | Start again |
| **F** | Follow the robot with the camera |
| In the editor: **R**, **Ctrl+D**, **Delete**, **Ctrl+Z** | Turn, copy, remove, and undo |

**Help → Keyboard shortcuts** shows them all in the app.

The app keeps everything in **Robo-Sim Data** beside it: `robots/`, `scenes/`, `maps/`, and `settings.toml`. **File → Open data folder** shows it.

## How it works

Robo-Sim has three parts: the **simulation**, which stands in for the robot and its surroundings; the **brain**, which decides what the robot does; and the **connections**, which put a real robot where the simulation was. The brain gets sensor messages and returns commands, in the layouts of ROS 2. It cannot tell whether they come from the simulation or from a real robot, so a mission that works in the simulation runs unchanged on the real one.

```mermaid
flowchart LR
    sim["Simulation<br>physics, sensors, faults"]
    brain["Brain<br>map, place, path, driving"]
    real["Real robot<br>ROS 2, Unitree, PX4, UR,<br>Roomba, Arduino, your own"]
    sim -- "odometry, laser, joints, IMU" --> brain
    brain -- "velocities, trajectories" --> sim
    real -. "the same messages" .-> brain
    brain -. "the same commands" .-> real
```

### The simulation

[Rapier](https://rapier.rs/) simulates the physics at 240 steps per second: wheels that grip the floor, drones held up by four rotors, arms whose joints follow a trajectory, and boxes that can be pushed or picked up. Each kind of robot has a small controller that turns a command into motor forces, as the maker's controller does on the real robot. Sensors are made by casting rays into the scene: a laser scanner that turns as real ones do, cameras, depth cameras, thermal cameras, 3D lidars, infrared, ultrasonic and time-of-flight range sensors, a bumper, and an IMU. Time passes only in the simulation's own steps, so every run can be repeated exactly, and without a window it runs many times faster than real time.

To prepare a robot for reality, **Robots → Faults** adds what goes wrong there: noisy and lost sensor data, drifting wheels, motors that react late or not at all at low speeds, a slippery floor, and a connection that breaks. Scenes can have ramps and sills (robots with castors may still get stuck on steep ones), glass that lasers see through, and dark surfaces that send no light back. **Robots → Put it somewhere…** moves the robot where you drag it, and, with Shift, without its wheels noticing, to see whether it finds itself again.

**[More about the simulation](docs/simulation.md)**

### The brain

A robot with a laser scanner draws a map of 10 cm cells as it drives, and lays every new scan over it to correct the drift of its wheels or feet. A robot with an IMU takes its turns from the gyro. On a saved map, the robot finds where it stands by itself, and it notices when it was carried away. The way to a goal is planned with A* three times per second, keeping a larger distance from people, and a separate check on the latest scan brakes for anything that suddenly appears. Drones plan the same way at their flight height. Arms find joint angles for a tool position and plan a way there around obstacles and around themselves with RRT-Connect, or move along a straight line.

Many ROS robots have their own navigation already. The brain can leave driving to Nav2, localization to AMCL, mapping to slam_toolbox, Cartographer, or RTAB-Map, and arms to MoveIt, and only watch.

**[More about the brain](docs/brain.md)**

### Real robots

ROS 2 robots and Unitree's connect through Zenoh, PX4 drones by MAVLink, Universal Robots arms directly, a Roomba or an Arduino robot on a cable, and anything else through a small adapter program that speaks JSON. The app leads through four steps: test the mission in the simulation, connect, check what the robot sends, and let it drive. Until then it only listens, and it stops the robot if the window hangs. Up to 24 robots can be connected at once, each with a brain of its own, and **STOP ALL** stops them together. **Practise with a virtual robot** puts the simulation behind a real network connection, to try all of it without a robot.

**[Run on a real robot](docs/real-robots.md)**

### Testing

A test suite repeats a mission many times, each time a little different: another start, boxes in the way, people elsewhere, moved objects, worse sensors, or a robot carried away. It counts how often the mission works. Every run can be watched again.

**[Test suites](docs/test-suites.md)**

### AI

A Python program can ask what the camera sees and go there: `robot.see()` returns the things that a detector recognized, with their distance and position, and `robot.go_to(thing)` drives to them. In the simulation, things are recognized by the names that the scene gives them, because detectors trained on photos do not recognize plain shapes. On the real robot, a detector such as YOLO, a colour finder, or Claude, which finds what you describe in words, takes their place. `python -m robosim_ai "find the crate"` has a language model write the whole program. `robosim.main` runs the same file in the simulation, or with `--real` on the robot.

**[AI](docs/ai.md)**

### All documents

| Document | For |
| --- | --- |
| [User guide](docs/guide.md) | Everything in the app, from the first start to a real robot, step by step |
| [How the simulation works](docs/simulation.md) | Physics, robots, sensors, scenes, faults, and graphics |
| [How the brain works](docs/brain.md) | Mapping, finding its place, planning, driving, drones, and arms |
| [Run on a real robot](docs/real-robots.md) | Every kind of connection, topics, and the robot's own Nav2, AMCL, SLAM, and MoveIt |
| [Test suites](docs/test-suites.md) | Writing and running suites, and what each setting does |
| [Add a robot](docs/add-a-robot.md) | Robot files, sensors, and adding a robot to the library |
| [Other simulators](docs/other-simulators.md) | Import from and export to Gazebo, MuJoCo, and URDF |
| [Python](docs/python.md) | Controlling robots from Python, in the simulation and for real |
| [AI](docs/ai.md) | Seeing things with the camera, detectors, and programs from plain language |
| [AI missions](docs/missions.md) | Tasks in plain words, such as "find and photograph the red crate": a plan, photos, and a report |
| [Chat apps](docs/chat-apps.md) | Letting AI chats in Cursor, VS Code, Windsurf and others see and drive the robot |
| [Design](dev/design.md) | For developers: the code and the choices behind it |

## Robots in the library

| Kind | Robots |
| --- | --- |
| Arms | ABB IRB 52, IRB 120, IRB 1200, IRB 1600, IRB 2400, IRB 2600, IRB 4600, IRB 6640, IRB 6700, IRB 7600, GoFa 5 and 12; AgileX PiPER; FANUC CRX-5iA; Franka FR3; KUKA KR 10, KR 210, LBR iiwa 14; TheRobotStudio SO-101; UFACTORY Lite 6, xArm 7; Unitree Z1; Universal Robots UR5e, UR10e |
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

Import a file or use the scene editor in the app. Or copy a file in `robots/` or `scenes/`, change it, and choose **File → Reload files**. The [included files](robots/) explain each value.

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

It exits with 0 only if enough runs succeeded, so it can guard your own project. Every run has a number, and the same number gives the same run: `robo-sim --suite suites/bad-sensors.toml --seed 7` shows run 7 in the app. [Test suites](docs/test-suites.md) explains how to write one and every setting.

## Limits

- The brain corrects the drift of wheels and feet with its laser scanner and the map it draws. On a saved map it can find where it stands by itself, but in a room that looks the same from two places it says it cannot tell. It does not recognize a place after a long way around on a new map. In a large hall, a scanner that sees only a few metres is not enough. Drones must know their own position.
- Arms avoid the obstacles in the scene file. Their camera is only for watching, so they don't notice anything else.
- Robots without a laser scanner, 3D lidar or depth camera to map with know the scene file and where the other robots are, and with a bumper also what they bump into.
- Robots with two driven wheels and castors may get stuck where a steep ramp begins or at a high sill: their castors have no springs yet.
- Walking is not simulated: the body moves as commanded, and the legs are only for show. Stairs and falls don't exist.
- In the simulation, a closed gripper takes what is at its tool point, without the physics of fingers and friction. What it holds moves with the tool, and the arm keeps it clear of obstacles.
- Simulated cameras see plain colours, without textures or shadows, and only the shapes used for physics. The brain maps and avoids with a laser scanner, or with a 3D lidar or a depth camera in its place; camera pictures are for watching and for programs that see.
- Drones map one horizontal layer at their flight height.
