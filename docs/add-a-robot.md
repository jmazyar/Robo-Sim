# Add a robot to the library

A library robot is one text file in [catalog/](../catalog/). The 3D model stays in its own public repository, and the app downloads it from there.

The commands below need [Rust](https://rustup.rs). Without it, open a pull request with the file: its checks install and test the robot, as in step 4.

## 1. Find a model

You need a URDF, xacro, SDF, or MJCF file in a public GitHub repository, with a license that allows sharing. Good places to look:

- the maker's own ROS repositories
- [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
- [ROS-Industrial](https://github.com/ros-industrial)

Look at what is in it:

```sh
git clone https://github.com/maker/models ../models
cargo run -p robo-models --bin robo-check -- inspect ../models/my_arm/my_arm.urdf
```

This lists the mass, the size, every joint with its limits, and the links at the tips.

## 2. Write the file

Copy the file of a similar robot and change it. The name of the file becomes the robot's short name: lower case, with the maker first, such as `maker_model.toml`.

```toml
name = "Model"
maker = "Maker"
notes = "What a user must know before choosing it."
connection = "ros2"   # see real-robots.md

[source]
repository = "maker/models"
commit = "0123456789abcdef0123456789abcdef01234567"   # the full hash, not a branch
file = "my_arm/my_arm.urdf"
license = "BSD-3-Clause"
joint_speed = 2.0     # only if the model has no joint speeds

[type.arm]
urdf = "model.urdf"   # always this name
tool_link = "tool0"
home = [0.0, -1.57, 1.57, 0.0, 0.0, 0.0]
speed = 0.5
```

The tool's z axis must point out of the tool. If it does not, turn it with `tool_rotation`, and move it to the tip with `tool_offset`. A robot without a public model needs no `[source]`: it is drawn as a simple shape.

A gripper whose fingers are joints of the model gets its own part, with one position per finger joint:

```toml
[type.arm.gripper]
joints = ["finger_left_joint", "finger_right_joint"]
open = [0.05, 0.05]
closed = [0.0, 0.0]
reach = 0.03   # how close the tool point must be to a thing to take it, in metres
```

### Tools on the arm

An arm can offer several tools, each in a `[[type.arm.tool]]` table of its own. `use` takes a ready-made tool from [robots/tools](../robots/tools), and the other values change it:

```toml
[type.arm]
# ... joints, home and speed as above
start_tool = "suction"    # the tool fitted at the start
changer = "manual"        # a real arm may change tools, by hand

[[type.arm.tool]]
name = "suction"
use = "suction"           # gripper, suction, magnet, pen, torch or screwdriver, or a real
                          # gripper: robotiq_2f_85, robotiq_2f_140, onrobot_rg2, franka_hand
offset = [0.0, 0.0, 0.06] # from the flange to the tool point, in metres
mass = 0.4
payload = 2.0             # the most it lifts, in kg
output = { kind = "ur-digital", pin = 0 }
```

A tool without `use` names its `kind`. It may also have a `model` to draw, a `rotation`, a `reach` and, for a pen or a torch, the `width` of its line. A gripper has `joints`, `open` and `closed` like `[type.arm.gripper]`.

The first tool is always the one written the old way: "gripper" when the arm has a `[type.arm.gripper]` or a `tool_offset`, else "flange", no tool at all. Robot files without `[[type.arm.tool]]` work as before. Without `start_tool`, the arm starts with that first tool.

What each kind does in the simulation, when it is on:

| Kind | What it does |
| --- | --- |
| gripper | Closes its fingers and holds the thing between them. |
| suction | Holds the top of a loose box when it points down onto it, up to its `payload`. |
| magnet | Holds a loose box or cylinder with `metal = true` in the scene, up to its `payload`. |
| pen, torch | Draws a line where its tip touches something: blue for the pen, orange for the torch. |
| screwdriver | Says that it turns; it moves nothing. |

On a real robot, a tool is turned on and off through its `output`:

- `{ kind = "ur-digital", pin = 0 }` sets a digital output of a Universal Robots arm: of the tool flange (pins 0 and 1), or of the control box with `cabinet = true` (pins 0 to 7).
- `{ kind = "ros-gripper", action = "/gripper_controller/gripper_cmd" }` sends a control_msgs/GripperCommand goal, with the `open` and `closed` positions (0.0 and 0.8 unless given) and the `effort` (20 N).

A gripper with `joints` needs no output, as before. Robotiq grippers driven by their URCap are not supported yet. A real arm changes tools only with `changer = "manual"`: Robo-Sim then asks the person to fit the tool by hand. [robots/arm6.toml](../robots/arm6.toml) offers all six kinds.

A robot on wheels with a bumper gets `bumper = true` under `[type.mobile]`.

A robot with an IMU gets `imu = {}` under its `[type…]` table. The brain then takes the robot's turns from the gyro, and its way from the wheels, as robot_localization does. The simulated robot sends the readings on the `imu` topic (sensor_msgs/Imu), and the app reads them there from a real one. The IMU's axes must be the robot's: x ahead, y left, z up. The values of a common MEMS IMU are the default; set them from the data sheet if you know them:

```toml
imu = { noise = 0.002, drift = 0.0002, accel_noise = 0.02 }   # rad/s, rad/s per √s, m/s²
```

Cameras, 3D lidars, range sensors, and thermal cameras go under the robot's `[type…]` table too. They are for watching, in **Navigate → Sensors…**, and for programs in Python; the brain uses only a camera or a 3D lidar that serves as a scanner, and range sensors, below. A robot without them gets a camera at its front and a 3D lidar on top, to try out. **Robots → Choose sensors…** adds and removes them for you, with the usual ROS 2 topic of each, and writes the robot's file. With **Choose sensors** open, drag a sensor's round handle in the 3D view to move it on the robot.

```toml
camera = { position = [0.35, 0.0, 0.3], tilt = 10.0, fov = 70.0, size = [160, 120], range = 8.0 }
lidar_3d = { position = [0.0, 0.0, 0.4], channels = 16, rays = 720, spread = [15.0, 15.0], range = 20.0 }
```

Positions are in metres, x ahead, y left, and z up, as for the `lidar`. `tilt` is how far the camera looks down, `yaw` where it looks (0 ahead, 90 left, 180 back), and `fov` how wide it sees, all in degrees; `size` is in pixels. `spread` is how far the lowest and the highest laser line look down and up, and a 3D lidar's `noise` how far off its distances may be, 1.5 cm unless set. Like real ones, it measures nothing nearer than `min_range`, 30 cm unless set, and nothing from surfaces that its laser only grazes. `channels` times `rays` is how many points one turn gives: take it from the data sheet's points per second, divided by its turns per second. Everything but `position` may be left out. Arms can have a `camera` too, measured from their base.

A camera measures how far away everything is, as depth and stereo cameras do, unless its table says `depth = false`: then it is a plain colour camera, such as a USB webcam, a Logitech C920, or a Raspberry Pi Camera. It sends colour pictures only, with no depth view, no 3D points, and no measuring in the picture; programs get `picture.depth = None`, and a real robot does not listen to the depth topic for it. **Robots → Choose sensors…** adds one as **Camera (colour only)**. A robot with a depth or stereo camera and no laser scanner, such as one with a RealSense, ZED, or OAK-D camera, can use the camera's depth as its scanner: add `scan = true` to its `camera`. The camera's middle row then serves as a laser scan as wide as the camera sees, as `depthimage_to_laserscan` makes one in ROS, and the robot avoids obstacles and draws maps with it. On a real robot, the app makes the scans itself, of the pictures on the `depth` topic, until the robot sends scans of its own on `scan`, such as from `depthimage_to_laserscan`. The row it uses is the one that looks level, so a camera that looks down still sees walls, not the floor. A 3D lidar serves as the scanner too, for a robot without a laser scanner, as `pointcloud_to_laserscan` makes one in ROS: what it measures between 10 cm above the floor and 30 cm above the lidar, all around. The first connected 3D lidar does it by itself; `scan = true` in a `lidar_3d` picks that one, also over a camera's depth. It assumes the lidar sits level. On a real robot, the app makes the scans of its points until the robot sends scans of its own on `scan`. A scanner made of a camera or a 3D lidar is never written into the robot's file. Any `lidar` can also see less than all the way around: `fov = 270.0` for a scanner that sees 270 degrees, centred ahead. So can a `lidar_3d`: `fov = 70.4` for one that looks only forward, such as a Livox Avia, its rays spread over that width, centred ahead, and its scanner as wide; 360, all the way around, unless set. A camera with `fisheye = true` sees through a fisheye lens, up to 220 degrees wide.

Range sensors measure one distance each, to the nearest thing in a narrow cone, as `sensor_msgs/Range` tells it:

```toml
ranges = [
  { kind = "ultrasonic", position = [0.35, 0.0, 0.2] },
  { kind = "infrared", position = [0.3, 0.2, 0.2], yaw = 45.0 },
  { kind = "time_of_flight", position = [-0.35, 0.0, 0.2], yaw = 180.0 },
]
```

| `kind` | Like | Cone | Reach | Sees glass | Sees dark things |
| --- | --- | --- | --- | --- | --- |
| `infrared` | Sharp GP2Y0A21 | 5° | 0.1 to 0.8 m | no | no |
| `ultrasonic` | HC-SR04, sonar | 30° | 0.02 to 4 m | yes | yes |
| `time_of_flight` | VL53L1X | 27° | 0.04 to 4 m | no | no |

`yaw` is where it looks, in degrees: 0 ahead, 90 left. `fov`, `min_range`, and `range` change the cone and the reach from those of the usual sensor. A sensor that looks straight ahead ignores the floor, as real ones are mounted to; one with a `tilt` down sees it. Something closer than `min_range` reads as `min_range`, too close, not as nothing there. The brain slows down and stops for what range sensors measure, so a robot without a laser scanner still stops before it bumps into things. Such a robot also draws a map with them, though a coarse one: a sonar knows how far the nearest thing in its cone is, but not where in the cone it is.

A thermal camera, `thermal = { position = [0.35, 0.0, 0.3], fov = 56.0, size = [160, 120] }`, has the same settings as a camera. People are warm in it, and everything else is as warm as the room. Glass stops warmth, as for real thermal cameras, though light goes through it.

### An arm on a robot

A wheeled or walking robot can carry an arm, such as a Unitree Go2 with a D1 arm, or an AMR with a small UR or Piper arm. Add `[type.mobile.arm]` or `[type.legged.arm]`, with the same keys as an arm robot's `[type.arm]` (`urdf`, `tool_link`, `home`, `speed`, the gripper and the tools), and two more:

```toml
[type.legged.arm]
urdf = "d1.urdf"            # relative to the robot file
tool_link = "Link6"
home = [0, 0, 0, 0, 0, 0]
speed = 0.5
mount = [0.15, 0.0, 0.40]   # where the arm's base sits: x ahead, y left, z up from the floor, in metres
mount_yaw = 0.0             # degrees, + turns it left
```

The arm moves with the robot, and the robot stands still while the arm moves. **View → Arm reach** shows where its tool can reach from the `mount`, down to the floor beside the robot, and moves with the robot: a quick way to check that the mount puts the arm where it can work. Keep the robot heavy enough that it does not tip over with the arm stretched out; [robots/amr_arm.toml](../robots/amr_arm.toml) is an example. **Robots → Robot properties… → Add an arm…** writes the table for you from an arm robot in your library, pointing at that robot's own URDF, so keep both robots' folders where they are.

Poses with names, for routes and programs, go under `poses`, one angle for each joint, in radians. `home` is always there. **Save this pose…** in the app's arm window writes the joint angles of the moment here:

```toml
[type.legged.arm.poses]     # or [type.arm.poses] for an arm robot
up = [0, -1.2, 1.0, 0, 1.0, 0]
look_down = [0, -0.6, 1.4, 0, 1.2, 0]
```

Any sensor can sit on the arm: `on = "Link6"` names a link of the arm's URDF, and `on = "tool"` the tool point. Its `position`, `tilt` and `yaw` are then measured from that link, and it moves with the arm, such as an Orbbec Gemini on the wrist. In the tool's frame, z points out of the tool, so `tilt = -90` looks along it. This works on an arm robot too, for a camera in the hand. Cameras of a carried arm go in the robot's own list, `[[type.legged.camera]]` with `on`, not under the arm. A sensor on the arm cannot serve as the robot's laser scanner.

Importing a robot dog with an arm, or a mobile manipulator, as walking or wheeled finds the arm by itself, a chain of four or more turning joints that ends high up, and writes it to `arm.urdf` with the arm table; check its `mount`. Links named like cameras become cameras, with `on` when they are on the arm. `robo-check` checks the `on` links and the mount. Exports put the arm on the body: URDF and MuJoCo exactly, Isaac Sim moving it with joint trajectories, and Gazebo at its start pose without moving it.

### Several sensors of one kind

A robot can have several cameras, thermal cameras, laser scanners, 3D lidars, and range sensors. Instead of one table, write a list of tables, `[[...]]`, and give each one a `name` of letters, digits, and `_`, which tells them apart:

```toml
[[type.mobile.camera]]
name = "front"
position = [0.36, 0.0, 0.30]

[[type.mobile.camera]]
name = "rear"
position = [-0.36, 0.0, 0.30]
yaw = 180.0                  # it looks back

[[type.mobile.lidar]]
name = "front"
position = [0.30, 0.20, 0.20]
rays = 360
min_range = 0.15
range = 12.0

[[type.mobile.lidar]]
name = "back"
position = [-0.30, -0.20, 0.20]
rays = 360
min_range = 0.15
range = 12.0
topic = "scan_back"          # its driver's own topic
```

[robots/amr_two_cameras.toml](../robots/amr_two_cameras.toml) is a whole robot with them. A sensor alone of its kind needs no name: it is called after its kind, `camera`, `thermal`, `lidar`, or `lidar_3d`. Range sensors without one are `range1`, `range2`, and so on. A camera's `yaw` is where it looks, as for range sensors.

The first sensor of a kind is the robot's own: the brain maps, finds itself, and avoids obstacles with the first laser scanner, and programs get the first camera's picture unless they name another, as `robot.camera("rear")`.

`connected = false` in a sensor's table leaves it on the robot but makes it send nothing, as if it were unplugged: the next one of its kind then takes its place. With none of a kind connected, the robot is as without it.

On a real robot, the first sensor of a kind uses its topic from `[topics]`, such as `camera` or `scan`. Each other one uses the same topic in a namespace of its name, as ROS names the topics of a driver started in that namespace: with `camera = "camera/image_raw"`, the rear camera's is `rear/camera/image_raw`. A sensor whose driver uses another name gives it as `topic` in its table. Only the first camera's depth comes from `depth`. Range sensors keep their topics in `ranges` of `[topics]`, in their order.

GPS, compass, barometer, radars, gas sensors, microphones, lights and pan-tilt heads may say how the real robot sends their readings, or takes their commands, with a `real` table: the `topic`, the `message` type on it, and for plain numbers (std_msgs) a `scale` and `offset`. A number from the robot is multiplied by `scale`, then `offset` is added; a command is turned back the same way. Leave out what is as usual: without `real`, each uses its usual topic and message, as in [Run on a real robot](real-robots.md#sensors-extra-arms-lights-and-heads). **Robots → Mount…** sets it for you, under **On the real robot**.

```toml
[[type.mobile.gas_sensor]]
kind = "co2"
real = { topic = "air/co2", message = "std_msgs/Float32", scale = 1.8 }   # ppm to mg/m³

[[type.mobile.light]]
name = "front"
position = [0.3, 0.0, 0.2]
command = true
real = { topic = "front/percent", message = "std_msgs/Float64", scale = 0.01 }   # 0 to 100 %
```

### Wheel encoders, a battery and event cameras

```toml
[type.mobile.encoders]
ticks_per_rev = 1024     # ticks in one turn of a wheel
noise = 0.005            # as a share of each count
joints = ["left_wheel_joint", "right_wheel_joint"]   # the wheels' joints on the real robot

[type.mobile.battery]    # also [type.legged.battery] and [type.drone.battery]
capacity = 100.0         # Wh
idle = 10.0              # W while it stands, a drone's hovering included
per_speed = 40.0         # W more for each m/s
start = 100.0            # % at the start
volts = [21.0, 25.2]     # empty and full

[[type.mobile.event_camera]]
name = "events"
position = [0.3, 0.0, 0.3]
fov = 70.0
size = [346, 260]        # as a DAVIS346
threshold = 0.2          # the change in log brightness that counts
```

Wheel encoders are for wheeled and tracked robots, not boats. They count how far each wheel turned, slipping included. Their `noise` is one error in scale for each wheel, the same for the whole run, as a wheel a little bigger or smaller than it should be. An empty battery stops the robot until it has charged on a dock: a scene's `[[dock]]` with `name`, `at = [x, y]`, `yaw` (the way a robot on it faces the charger), `power` in W (150) and `size = [length, width]` (0.8 by 0.8). An event camera tells which pixels got brighter or darker since it last looked. Bigger sensors are simulated at about 346 by 260 pixels, in their proportions. Each also takes `real`, as below.

Take sizes, weights, and speeds from the maker's data sheet. If you had to estimate one, say so in `notes`.

`[motors]` says how the real robot's motors answer, so that the simulation answers the same. **Runs and ghost → Match the simulation to this robot** measures it from a run in which you drove the real robot by hand, and writes it here; you can also write it yourself:

```toml
[motors]
response_delay = 0.15  # seconds until the motors carry out a command
speed_up = 1.2         # how fast it speeds up, m/s per second
speed_scale = 1.05     # it goes 5 % farther than told
turn_scale = 0.95      # and turns 5 % less
```

`speed_up` works for every robot that drives, walks or flies. On two driven wheels each wheel speeds up so, so the robot also starts turning more slowly; other robots, omni-wheeled, walking or flying, speed up their body so (a drone up and down too) and turn as before. Slowing down and stopping are never held back.

Leave out what you don't know: without `[motors]` the simulated robot answers at once, speeds up as fast as usual for its kind (3 m/s per second on two driven wheels, as fast as its grip or rotors allow for the others), and goes and turns exactly as told. Robots → Faults work on top of it.

For walking robots, `max_sideways` in `[type.legged]` says how fast it can walk sideways when told to, in m/s: with the drive pad's side arrows, **Q** and **E**, or by a program. 0, the default, gives half its speed ahead. The brain itself walks it sideways on its way only with `plan_sideways = true`, as for Spot. Leave that out when the robot's usual mode walks best ahead and back and turns, as a Go2's sport mode does: the brain then turns it instead.

`keep_clear` in `[type.mobile]` or `[type.legged]`, next to `max_speed`, `max_accel` and `max_turn`, says how far the robot keeps from what the laser scanner on its body sees ahead and behind, in metres, such as `keep_clear = 0.35`. It slows down from twice that and goes no closer; backing away from it and turning still work. It counts for every speed, whoever asked for it: the drive pad, the keys, a program, the chat, and the way to a goal or along a route, so a goal closer to a wall than that stops short. It works the same in the simulation and on the real robot. 0, the default, turns it off, and without a laser scanner on the body it does nothing. **Keep clear** in **Robot properties** sets it too.

`sit_drop` in `[type.legged]` says how far a walking robot's body goes down when it sits, in metres, such as `sit_drop = 0.15`, in the simulation and on the real robot. An arm it carries is that much lower then, and the app aims it from there. Leave it out to use 40% of the robot's height. A robot that reports the height of its body, such as a Unitree Go2, is measured instead.

For walking robots, `[type.legged.gait]` lists the leg joints: `swing` moves the leg back and forth, `lift` bends it while it is in the air, and `phase` from 0 to 1 says when. If the robot seems to walk backwards, change the signs.

## 3. List the files it needs

```sh
cargo run -p robo-models --bin robo-check -- pin catalog/maker_model.toml ../models
```

This writes `files = [...]` into your file: the model, its meshes, and the license. Only these are downloaded.

## 4. Test it

```sh
cargo run --release -p robo-models --bin robo-check -- install --to .cache/robots maker_model
```

This does what the app does, and then lets the robot work in the simulator. Arms must reach poses around their home position to within 5 mm without touching anything. All others must get around a wall. A pull request runs the same test.

Then look at it in the app: copy `.cache/robots/maker_model` to `Robo-Sim Data/robots/`. Check that it stands on the floor, faces forward, and has all its parts.

## Support labels

`support` tells users how far they can trust a robot's connection. Be strict with it.

| Value | Meaning |
| --- | --- |
| `"simulated"` (default) | It works in this simulator. |
| `"protocol"` | The connection was tested with the maker's own simulator. Say how in the pull request. |
| `"hardware"` | Someone ran it on the real robot. Say who, when, and with which version. |

## A new kind of connection

If no connection fits, an [adapter program](../examples/adapter.py) is the quickest way. A connection that many people need can become part of the app: implement `RobotLink` from [robo-link](../crates/robo-link/src/lib.rs). It has two methods that matter, one for measurements and one for commands. It must make sure that the robot stops when commands stop.
