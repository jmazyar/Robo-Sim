# How the simulation works

The simulation stands in for the real robot and the place it works in. It takes the same commands as a real robot and sends the same sensor messages, so the [brain](brain.md) cannot tell the difference.

- [Time and physics](#time-and-physics)
- [The robots](#the-robots)
- [Sensors](#sensors)
- [The scene](#the-scene)
- [Making it as imperfect as a real robot](#making-it-as-imperfect-as-a-real-robot)
- [Drawing it](#drawing-it)

## Time and physics

The physics is [Rapier](https://rapier.rs/), at 240 steps per simulated second. Bodies have masses, wheels grip the floor, loose boxes can be pushed, and things fall.

Simulated time moves only when a step is taken. Nothing in the simulation looks at the computer's clock, so:

- the same robot, scene, and seed always give exactly the same run;
- without a window, a mission runs many times faster than real time;
- a slow computer makes the window slower, not the robot's driving worse.

While nothing moves, the app stops simulating, and draws about once a second. A robot that stands still and a scene without people cost almost nothing.

## The robots

Each kind of robot has its own small controller, which does what the maker's controller does on the real robot: it turns a command into motor forces.

| Kind | Command | What the simulation does with it |
| --- | --- | --- |
| On wheels, differential drive | Speed ahead and turn rate | Motors turn the left and right wheel. The body rides on them, and the wheels' grip on the floor decides how well that works. |
| On wheels, omnidirectional | Speed ahead, sideways, and turn rate | The body is pushed towards the commanded velocity, as fast as its acceleration allows. |
| Drones | Velocity and turn rate | Four rotors whose thrust lags behind, as real motors do. A flight controller tilts the drone to reach the velocity and holds its height. |
| Robot dogs and humanoids | Speed ahead, sideways, and turn rate | The body moves as commanded, with limited acceleration. The legs move in the right rhythm, but only for show: the makers' walking controllers are not public. |
| Arms | Joint trajectories | Every joint follows the trajectory with a motor, and the arm's links collide with what is around them. |

Without a new command for half a second, robots stop, and drones hover. That is what real robots do when the connection is lost.

A robot's 3D model is only for show. The physics uses simple shapes: a box on wheels, a body with four rotors, and the links of an arm.

### Several robots

A scene can hold up to 24 robots, each with a brain of its own, added with **Robots → Add a robot here…**. They share one physics world: they bump into each other, and see each other with their laser scanners, cameras and other sensors, as they see anything that moves. Twice a second, each brain is also told where the other robots really are, and plans its way around them with the room it gives people, more for a robot that moves fast. Robots on the ground keep clear of each other, and drones of other drones. An added arm robot knows what stands around its own base. An arm that a robot carries passes through nothing but its own robot. A robot cannot be put down where another one stands. Each robot more makes the simulation slower, but less than before: the robots' laser scanners are cast on several processor cores at once, and a robot that has had nothing to do for two seconds rests, scanning once a second, until it gets a goal, is driven or moves. Every robot's route runs at the same time, whichever robot the panel has chosen.

## Sensors

| Sensor | How often | How it is made |
| --- | --- | --- |
| Odometry: where the wheels or feet think the robot is | 60 per second | From the robot's true position, with the errors set under [faults](#making-it-as-imperfect-as-a-real-robot) |
| 2D laser scanner | 10 scans per second | Rays cast into the scene from the scanner's place on the robot |
| Joint angles of arms | 60 per second | From the joints |
| Bumper | 60 per second | Whether the robot touches something |
| IMU, for robots with `imu` in their file | 60 per second | Turn rates and accelerations, gravity included |
| Camera, depth camera, 3D lidar | While **Navigate → Sensors…** is open, or when a Python program looks | Rays cast into the scene |

**Laser scanners turn**, as real ones do: each ray is measured a little later than the one before, from where the robot is at that moment. A scan taken while the robot drives or turns is therefore slightly bent, and its message says when each ray was taken, as real drivers do. The brain uses that to straighten it. For a scanner that measures all rays at once, write `spinning = false` in the `lidar` of the robot's file.

**The IMU** measures how fast the robot turns and how it accelerates, in the robot's own axes. Its turn rate has noise, and an error that slowly wanders, as on real MEMS IMUs. How much is set in the robot's file; see [Add a robot](add-a-robot.md).

**Cameras** see the plain colours of the shapes used for physics, without textures or shadows. Depth cameras and 3D lidars measure distances the same way. The brain does not use them, but [Python programs](ai.md) do: the camera also tells which of the scene's named things each picture shows.

## The scene

A scene is a floor with boxes, cylinders, people, and 3D models of buildings or machines, in a short text file. The scene editor writes the same file.

A scene can also come from a map that a robot drew, or from a picture of a floor plan (**Scene → Make a scene from a floor plan…**): the plan's dark lines become boxes 1 m high, in cells of 10 cm, so its walls follow the plan to within about 10 cm.

- **Angles are in degrees**, everywhere in the file: the heading in `start = [x, y, heading]`, a box's turn `yaw` and tilt `pitch`, a 3D model's `yaw`, and a place's `heading`. A heading of 0 is along x, 90 along y. Test suites use degrees too. **File → Settings… → Units** only changes how the app shows angles.

- **Fixed or loose.** A box or cylinder with a `mass` is loose: the robot can push it, and an arm can pick it up. Without one it stays where it is, like a wall.
- **Metal.** A box or cylinder with `metal = true` is made of iron or steel, so an arm's magnet can pick it up. Other things it leaves alone.
- **People** walk between two places, back and forth. They stop when the robot is in their way, as people do. A person has legs, arms and a head, so a laser scanner at knee height sees two legs, as on a real robot, and a camera sees a person's shape. A walking person faces where they go and swings their arms and legs. In the file, a person is a cylinder with `person = true`: as tall as its `height`, with its `color` as the shirt's. In the editor, it is **Shape → A person**.
- **Ramps and sills.** A box with a **Tilt** (`pitch` in the file, in degrees) is a slope that robots drive up. **Ramp** and **Sill** in the scene editor add ready-made ones. Robots with two driven wheels and castors may still stall where a steep ramp begins or at a high sill, as their castors have no springs yet.
- **Glass and dark surfaces.** A box, cylinder, or 3D model can be made of glass: lasers and depth cameras see through it, though the robot still bumps into it. A dark surface, such as black plastic or polished metal, sends no laser light back, so the scanner sees nothing there. Choose the **Surface** in the editor's window, or write `surface = "glass"` or `surface = "dark"` in the file.
- **Names.** A box or cylinder can have a `name`, such as `crate` or `person`. A simulated camera recognizes it by that name, as a trained detector would on the real robot. See [AI](ai.md).
- **3D models** of halls, machines, and parts are STL, OBJ, or DAE files, such as from a CAD program. **Scene → Add a 3D model…** opens a wizard that finds the file, checks its size and units, and places it. Dropping the file on the window opens it too. Their shape is used as it is, so a model with many triangles makes the simulation slower. They keep the colours their file gives them: an OBJ file's colours from its `.mtl` file, which must lie next to it, and a DAE file's own colours, one for each part. Pictures on them, called textures, are not shown. STL files have no colours, so they are grey. In the scene file, `color = [1.0, 0.5, 0.0]` paints the whole model in one colour instead, and `y_up = true` stands up a model whose up is y.

## Making it as imperfect as a real robot

A robot that works in a perfect simulation may still fail on the real one. **Robots → Faults** adds what goes wrong in reality, in three groups. The same settings go under `[faults]` in a [test suite](test-suites.md), and in Python's `faults=`.

| Setting | In the window | What happens |
| --- | --- | --- |
| `laser_noise` | Sensors | Every laser distance is off by this much, in metres (standard deviation) |
| `lost_rays` | Sensors | This share of the laser's rays returns nothing |
| `lost_messages` | Sensors | This share of all sensor messages is lost |
| `delay` | Sensors | Seconds until a measurement arrives |
| `drift` | Sensors | How wrong the wheels or feet measure: 0.01 is typically 1 cm and 0.6 degrees off for every metre. Every robot gets its own, so some drift left and some right. |
| `command_delay` | Motors | Seconds until a command reaches the motors |
| `deadband` | Motors | The slowest speed the motors manage, in m/s, and rad/s for turning. Slower commands don't move the robot. |
| `slip` | Motors | The share of their grip that wheels lose on a smooth floor |
| `outage_every`, `outage_for` | Connection | The connection breaks every so many seconds, for so long. Nothing is measured and no command arrives meanwhile. |

How the robot's own motors answer, as measured on the real robot, goes in its robot file instead, under `[motors]`: see [Add a robot](add-a-robot.md). The faults above work on top of it.

Two more things happen only on purpose:

- **The robot is carried away.** Choose **Robots → Put it somewhere…**, click where it is to stand, drag the way it is to face, and hold **Shift** as you let go. Its wheels don't notice, so it is lost and has to find where it stands again, as when somebody carries a real robot away. In a test suite, `carry` puts it down up to 2 m away, turned, once in every run; from Python, `sim.carry()` does the same.
- **Things move between runs.** In a test suite, `shift` moves loose objects a little in every run, as a warehouse changes from day to day.

## Drawing it

The 3D view is drawn with [Bevy](https://bevy.org/). **Settings → Look → Graphics** has two settings:

- **Light**, the default: no shadows, no smoothed edges, and detailed 3D models simplified to a few thousand triangles. It runs well on any computer.
- **Full**: shadows, smoothed edges, and every triangle of the models.

Both show the same simulation; only the picture differs. The panels and menus are drawn with [egui](https://www.egui.rs/), in a light or a dark theme.

The ghost of a recorded run, from **Navigate → Runs and ghost…**, is a see-through copy of the robot's own shapes, made lighter as the other models are with **Light**. It is built once for each run, and as the run plays only the places of its shapes change, between the two nearest of the ten frames a second that the run kept. Runs are saved and read in the background, as JSON files in the `runs` folder of `Robo-Sim Data`.
