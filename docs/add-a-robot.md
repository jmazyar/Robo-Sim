# Add a robot to the library

A library robot is one text file in [catalog/](../catalog/). The 3D model stays in its own public repository, and the app downloads it from there.

## 1. Find a model

You need a URDF, xacro, SDF, or MJCF file in a public GitHub repository, with a license that allows sharing. Good places to look:

- the maker's own ROS repositories
- [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
- [ROS-Industrial](https://github.com/ros-industrial)

Look at what is in it:

```sh
git clone https://github.com/maker/models ../models
docker compose -f dev/compose.yaml run --rm -v "$PWD/../models:/models" shell \
  cargo run -p robo-models --bin robo-check -- inspect /models/my_arm/my_arm.urdf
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

A robot on wheels with a bumper gets `bumper = true` under `[type.mobile]`.

A robot with an IMU gets `imu = {}` under its `[type…]` table. The brain then takes the robot's turns from the gyro, and its way from the wheels, as robot_localization does. The simulated robot sends the readings on the `imu` topic (sensor_msgs/Imu), and the app reads them there from a real one. The IMU's axes must be the robot's: x ahead, y left, z up. The values of a common MEMS IMU are the default; set them from the data sheet if you know them:

```toml
imu = { noise = 0.002, drift = 0.0002, accel_noise = 0.02 }   # rad/s, rad/s per √s, m/s²
```

Cameras, 3D lidars, range sensors, and thermal cameras go under the robot's `[type…]` table too. They are for watching, in **Robot → Sensors…**, and for programs in Python; the brain uses only a camera that serves as a scanner, and range sensors, below. A robot without them gets a camera at its front and a 3D lidar on top, to try out. **Robot → Choose sensors…** adds and removes them for you, with the usual ROS 2 topic of each, and writes the robot's file.

```toml
camera = { position = [0.35, 0.0, 0.3], tilt = 10.0, fov = 70.0, size = [160, 120], range = 8.0 }
lidar_3d = { position = [0.0, 0.0, 0.4], channels = 16, rays = 720, spread = [15.0, 15.0], range = 20.0 }
```

Positions are in metres, x ahead, y left, and z up, as for the `lidar`. `tilt` is how far the camera looks down and `fov` how wide it sees, both in degrees; `size` is in pixels. `spread` is how far the lowest and the highest laser line look down and up, and a 3D lidar's `noise` how far off its distances may be, 1.5 cm unless set. Like real ones, it measures nothing nearer than `min_range`, 30 cm unless set, and nothing from surfaces that its laser only grazes. `channels` times `rays` is how many points one turn gives: take it from the data sheet's points per second, divided by its turns per second. Everything but `position` may be left out. Arms can have a `camera` too, measured from their base.

A robot with a depth or stereo camera and no laser scanner, such as one with a RealSense, ZED, or OAK-D camera, can use the camera's depth as its scanner: add `scan = true` to its `camera`. The camera's middle row then serves as a laser scan as wide as the camera sees, as `depthimage_to_laserscan` makes one in ROS, and the robot avoids obstacles and draws maps with it. On a real robot, the app makes the scans itself, of the pictures on the `depth` topic, until the robot sends scans of its own on `scan`, such as from `depthimage_to_laserscan`. The row it uses is the one that looks level, so a camera that looks down still sees walls, not the floor. Any `lidar` can also see less than all the way around: `fov = 270.0` for a scanner that sees 270 degrees, centred ahead.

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

`yaw` is where it looks, in degrees: 0 ahead, 90 left. `fov`, `min_range`, and `range` change the cone and the reach from those of the usual sensor. A sensor that looks straight ahead ignores the floor, as real ones are mounted to; one with a `tilt` down sees it. The brain slows down and stops for what range sensors measure, so a robot without a laser scanner still stops before it bumps into things. Such a robot also draws a map with them, though a coarse one: a sonar knows how far the nearest thing in its cone is, but not where in the cone it is.

A thermal camera, `thermal = { position = [0.35, 0.0, 0.3], fov = 56.0, size = [160, 120] }`, has the same settings as a camera. People are warm in it, and everything else is as warm as the room. Glass stops warmth, as for real thermal cameras, though light goes through it.

Take sizes, weights, and speeds from the maker's data sheet. If you had to estimate one, say so in `notes`.

For walking robots, `max_sideways` in `[type.legged]` says how fast it can walk sideways when told to, in m/s: with **Q** and **E**, or by a program. 0, the default, means not at all. The brain itself walks it sideways on its way only with `plan_sideways = true`, as for Spot. Leave that out when the robot's usual mode walks best ahead and back and turns, as a Go2's sport mode does: the brain then turns it instead.

For walking robots, `[type.legged.gait]` lists the leg joints: `swing` moves the leg back and forth, `lift` bends it while it is in the air, and `phase` from 0 to 1 says when. If the robot seems to walk backwards, change the signs.

## 3. List the files it needs

```sh
docker compose -f dev/compose.yaml run --rm -v "$PWD/../models:/models" shell \
  cargo run -p robo-models --bin robo-check -- pin catalog/maker_model.toml /models
```

This writes `files = [...]` into your file: the model, its meshes, and the license. Only these are downloaded.

## 4. Test it

```sh
docker compose -f dev/compose.yaml run --rm shell \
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
