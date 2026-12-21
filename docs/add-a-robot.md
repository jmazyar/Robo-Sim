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

Cameras and 3D lidars go under the robot's `[type…]` table too. They are for watching, in **Robot → Sensors…**; the brain does not use them. A robot without them gets a camera at its front and a 3D lidar on top, to try out.

```toml
camera = { position = [0.35, 0.0, 0.3], tilt = 10.0, fov = 70.0, size = [160, 120], range = 8.0 }
lidar_3d = { position = [0.0, 0.0, 0.4], channels = 16, rays = 720, spread = [15.0, 15.0], range = 20.0 }
```

Positions are in metres, x ahead, y left, and z up, as for the `lidar`. `tilt` is how far the camera looks down and `fov` how wide it sees, both in degrees; `size` is in pixels. `spread` is how far the lowest and the highest laser line look down and up. Everything but `position` may be left out. Arms can have a `camera` too, measured from their base.

Take sizes, weights, and speeds from the maker's data sheet. If you had to estimate one, say so in `notes`.

For walking robots, `max_sideways` in `[type.legged]` says how fast the brain may let it walk sideways, in m/s. Leave it at 0, the default, when the robot's usual mode walks only ahead and back and turns, as a Go2's sport mode does best: the brain then turns it instead. The robot's own controller may still step sideways when a program tells it to.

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
