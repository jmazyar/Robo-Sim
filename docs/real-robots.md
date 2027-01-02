# Run on a real robot

The [user guide](guide.md#5-move-to-the-real-robot) shows the way through the app, step by step. This page has the details for each kind of robot.

The brain can run in the app on your computer, or on the robot itself. Either way it reads the robot's sensors and sends it commands over the network.

## Connections

The robot file says how to connect. The library's robots have the right setting already.

| `connection` | For | Address in the app |
| --- | --- | --- |
| `"ros2"` (default) | Robots with ROS 2, or with a ROS 2 driver: ABB, KUKA, Franka, FANUC, UFACTORY, MiR, TurtleBot, Spot | `tcp/192.168.1.20:7447` |
| `"mavlink"` | Drones with PX4 | `udpin:0.0.0.0:14540` waits for the drone, `udpout:192.168.1.20:14540` calls it |
| `"ur"` | Universal Robots | `192.168.1.20` |
| `"unitree"`, `"unitree_g1"`, `"unitree_h1"` | Unitree Go2 and B2, G1, H1 | `tcp/192.168.1.20:7447` |
| `"json"` | Roomba, Arduino, and everything else, through a small program | `192.168.1.20:9000` |

A robot without a laser scanner avoids only what is in the scene. Measure the real place, make it in the scene editor, and tick **The real place looks like ...** in step 4. For arms, positions in the scene count from the scene's `start`, where the arm stands.

A robot counts its position from where it was switched on, not from a corner of your hall. With **The robot stands at the start of the scene**, the app takes the robot's position at that moment as the scene's start, and all goals are right from then on. Without it, goals count from the robot's own zero.

While it is connected, the app sends nothing before **Let it drive**. The connection runs separately from the window: if the window hangs for two seconds, the robot is stopped.

## Connecting

The **Connect** page of **Real robot → Connect to a real robot…** asks for:

- **Network adapter**: the connection of this computer that leads to the robot, such as Ethernet, Wi-Fi or USB, with its address. The app picks the one in the robot's network by itself; **Any** lets the computer choose. **Refresh** lists them again, after you plug in a cable. With ROS 2 and Unitree robots, the connection goes out through the chosen adapter, and so does MAVLink with **Call it**.
- **Robot's IP**: such as `192.168.1.20`. For ROS 2 and Unitree, leave it empty to search the local network. A drone with **Wait for it** needs none: it sends to this computer.
- **Port**: filled in with the usual one, 7447 for the Zenoh bridge, 14540 for PX4 and 9000 for JSON adapters. Universal Robots always use 30004 and 30002.
- **Recent**: the addresses this robot was connected to before.

**Advanced** shows the whole address that the fields make, as in the table above, and what connecting uses. Type a whole address there for what the fields cannot say, such as Zenoh's options after `#`. Settings saved by earlier versions still work.

**Check the connection** tests the way to the robot, step by step, without moving it, and says what to fix:

1. Does this computer have an address in the robot's network? If not, it shows how to give it one, with the command for your system.
2. Does the robot answer, and does something wait on its port? The app tries a connection to the port, so it needs no administrator rights. For a drone that sends, it listens for MAVLink for three seconds instead, and tells when another program, such as QGroundControl, already waits on the port.
3. Is it the right program? The Zenoh bridge must answer as Zenoh, and a Universal Robots controller's dashboard, on port 29999, says what it is.
4. If it connects but nothing arrives, the firewalls are next: the check says where to look.

Commands that show something, such as `ping`, have a **Run** button that runs them in **Program → Terminal…**. Commands that change the network need administrator rights: copy them into a terminal of your own.

**Find robots** knocks on the port of every address in the adapter's network, 32 at a time, and also asks Zenoh bridges to answer. **Use** fills in the one you choose. **Listen for drones** lists who sends MAVLink to the port. **Stop** ends both.

### A fixed address for this computer

Robots with their own network, such as Unitree's, which uses `192.168.123.x`, have no router that gives this computer an address over the cable. Give it a fixed one in the same network, with a last number that no robot uses, such as `192.168.123.99`, and the mask `255.255.255.0` (`/24`):

- **Windows**: Settings → Network & internet → Ethernet → IP assignment → Edit → Manual, or in a terminal run as administrator: `netsh interface ipv4 add address "Ethernet" 192.168.123.99 255.255.255.0`, with the adapter's name from `ipconfig`.
- **macOS**: System Settings → Network → the adapter → Details → TCP/IP → Configure IPv4: Manually, or `sudo ifconfig en0 alias 192.168.123.99 255.255.255.0` until the next restart.
- **Linux**: the network settings → the wired connection → IPv4 → Manual, or `sudo ip addr add 192.168.123.99/24 dev eth0` until the next restart, with the adapter's name from `ip -4 addr`.

On WSL, in a virtual machine or in Docker, this computer's network is a virtual one: searching does not reach the robot, and the adapter list shows the virtual adapter. Enter the robot's IP address, and set the fixed address on the computer itself.

## ROS 2 robots

| Robot | Sends | Receives |
| --- | --- | --- |
| Wheeled or walking | `odom` (nav_msgs/Odometry), `scan` (sensor_msgs/LaserScan) | `cmd_vel` (geometry_msgs/Twist or TwistStamped) |
| Drone | the same, with height and full orientation in `odom` | `cmd_vel`, in the drone's own frame |
| Arm | `joint_states` (sensor_msgs/JointState) | `joint_trajectory_controller/joint_trajectory` (trajectory_msgs/JointTrajectory) |

These are the usual ROS 2 topics. If your robot uses other names, the app finds them after connecting and offers to change the robot's file. Under **Topics** in the same step, you can also pick each one from the robot's topics of the right kind. You can also write them yourself:

```toml
[topics]
odom = "odometry/filtered"
cmd_vel = "diff_drive_controller/cmd_vel"
cmd_vel_stamped = true   # the default of ros2_control since ROS 2 Jazzy
imu = "imu/data"         # sensor_msgs/Imu, for robots with an imu in their file
```

The brain corrects small errors in `odom` with the laser scanner, as long as the robot drives on the ground. If the robot runs its own localization, such as AMCL from Nav2, the brain can use it instead:

```toml
[topics]
pose = "amcl_pose"   # geometry_msgs/PoseWithCovarianceStamped
map = "map"          # nav_msgs/OccupancyGrid, from slam_toolbox or Nav2's map_server
camera = "camera/image_raw/compressed"   # to watch in the app
depth = "camera/depth/image_rect_raw"      # also to watch
cloud = "lidar/points"                     # also to watch
thermal = "thermal/image_raw"              # a thermal camera, to watch
audio = "audio"                            # a microphone, from audio_capture
speech = "robotsound"                      # a speaker, for sound_play
ranges = ["sonar/front", "ir/left"]        # sensor_msgs/Range, one for each of the file's ranges
costmap = "global_costmap/costmap"         # Nav2's, to watch
local_costmap = "local_costmap/costmap"    # also Nav2's
plan = "plan"                              # the path that Nav2 plans
```

With `map` too, the brain plans on the robot's own map, and the app shows it, as it changes. Use `map` only together with `pose`: the robot's place on its map decides where the map lies in the scene. Maps that are sent only once, as map_server does, arrive too, from the Zenoh bridge's cache.

`camera`, `depth` and `cloud` are for watching, in **Navigate → Sensors…**, and `camera` and `depth` also for [Python programs that see](ai.md). `camera` is a sensor_msgs/Image (colour, grey, or depth), or CompressedImage as JPEG when the name ends in `compressed`. Compressed pictures need far less of the network. `depth` is a depth or stereo camera's sensor_msgs/Image in millimetres (16UC1) or metres (32FC1). `cloud` is a sensor_msgs/PointCloud2 from a 3D lidar or a depth camera. Its points are drawn where the robot's tf puts the sensor. Without tf, they are drawn from where the robot file puts its `lidar_3d`, or its `camera` when the points' frame has `camera` or `optical` in its name, and points in a frame whose name starts with `base` from the robot's centre.

`thermal` is a thermal camera's sensor_msgs/Image or CompressedImage, as its driver sends it. `ranges` lists a sensor_msgs/Range topic for each of the robot file's `ranges`, in the same order. The brain slows down and stops for what they measure, as it does for the laser scanner. On the **Check** page, under **Topics**, each range sensor gets its own choice. For a robot whose `camera` has `scan = true`, the app makes laser scans of the `depth` pictures itself, until scans arrive on `scan`.

`audio` is a microphone's audio_common_msgs/AudioData, as audio_capture sends it with `-p format:=wave` (16-bit samples). `speech` is the topic that sound_play listens on, `robotsound`. With them, **Speak** in the panel listens with the robot's microphone and answers with its speaker, and programs use them with `robot.listen()` and `robot.say()`: see [AI](ai.md#talking-to-the-robot).

### tf and Nav2

The app listens to `tf` and `tf_static`, which robot_state_publisher sends. **View → Frames (tf)** draws every frame of the robot as three short axes, x red, y green and z blue, and the last page of **Connect to a real robot…** lists them. The laser and 3D points are drawn where tf puts their sensors, and the Check page says when tf puts the laser scanner somewhere else than the robot file does.

With Nav2, the app also shows its costmaps and the path that it plans, under **View → Costmaps and plan**: purple where the robot would touch something, cyan where its middle must not go, and red to blue for less. The Check page offers these topics with **Use it**. **Tell it where it stands…**, in the panel, works like RViz's 2D Pose Estimate: click where the robot stands in the view, and drag the way it faces. The app then sends `initialpose`, and AMCL starts from there. It needs `pose`, such as `amcl_pose`.

### Who does what

Each job can be done by this app or by the robot's own software. Choose under **Who does what**, on the last page of **Connect to a real robot…**, or in the robot file:

```toml
[roles]
driving = "nav2"       # "app": this app plans and sends velocities (the default)
position = "robot"     # "app": odometry corrected with the laser; "tf": the robot's tf; "odometry": odometry alone
map = "robot"          # "app": this app draws it; "robot": the robot's own, on `map`
slam = "slam_toolbox"  # with map = "robot": "cartographer", "rtabmap", or "other" (the default)
motion = "moveit"      # arms: "app": this app plans and sends trajectories (the default)
```

- **Driving.** With `nav2`, goals, clicked or from a mission, go to Nav2's `navigate_to_pose` action. Nav2 plans and drives, and the app shows its state and plan. A mission goes on to its next stop when Nav2 reports the goal reached, and ends when Nav2 gives up. STOP, Space, and a lost window cancel Nav2's goal. Moving by hand still works, and the app sends no velocities otherwise. Goals are sent in the `map` frame when `pose` is used, else in `odom`. Another action name goes under `[topics]` as `navigate = "..."`. Only for wheeled and walking robots. Goals that others send on the ROS network, such as RViz's **2D Goal Pose** on `goal_pose`, are followed too, whoever drives: the app's brain drives to them, or Nav2 takes them itself. **Max. speed** reaches Nav2 too, as a share of its own limits on `speed_limit`, at least 1 %.

**Safe by default.** A robot given an address is talked to alone: the app does not look for others on the network, and it waits for a robot that is not up yet. Every speed the app sends to a moving robot, whoever asked for it (the pad, the keys, a program, the chat, a mission, or the app's own way to a goal or along a route), passes one last check right before it goes out, in this order. It keeps to the robot's limits, and a speed that is not a number is sent as a stop. If the robot keeps clear, with `keep_clear` in its robot file or **Keep clear** in **Robot properties**, such as 0.35 m, it slows down ahead of anything closer than twice that in front of the robot, and does not go forward within it; backing away and turning still work. The same counts behind the robot when its laser scanner also sees backwards. This needs a laser scanner on the robot's body. It counts for every speed, the way to a goal too, so a goal closer to a wall or a table than that stops short of it. It is off by default, and works the same in the simulation. Last, the robot speeds up gently: by at most 1 m/s each second going (less if the robot file's `max_accel` is lower) and 2 rad/s each second turning. Slowing down and stopping always go at once, and after half a second without a speed it starts again from standing still. The check can only make the robot slower, never faster. With `nav2`, Nav2 sends the speeds itself, so this check does not see them: Nav2 is told **Max. speed** instead, and Nav2's own settings, such as its velocity smoother and collision monitor, decide the rest. A Universal Robots arm finishes the move it was given if the app closes in the middle of it: keep its own emergency stop at hand.
- **Position.** `robot` uses `pose`, such as AMCL's, slam_toolbox's `pose` or RTAB-Map's `localization_pose`. `tf` reads where the robot's body is in the `map` frame of its tf, as RViz does: this works with AMCL and every SLAM package, Cartographer too, which has no such topic. `odometry` trusts `odom` alone, for robots whose odometry is good, or whose laser sees little.
- **Map.** `robot` uses the robot's own map, on `map`, and needs the robot's own position, `robot` or `tf`. A map saved in this app for the scene is the third choice, on the page: it is not kept in the robot file.
- **SLAM.** With the robot's own map, choose the package that draws it. The page then explains what it needs, and offers what it can be told:

  | `slam` | Save on the robot | Also |
  |---|---|---|
  | `slam_toolbox` | the map (`.pgm`, `.yaml`) and the pose graph, to go on mapping from later | pause or go on mapping |
  | `cartographer` | its state, as a `.pbstream` file | |
  | `rtabmap` | a backup of its database | pause, go on, only localize, map again |
  | `other` | the map, with Nav2's map_saver, which Nav2's `slam_launch.py` starts | |

  Files are saved in the folder where the SLAM was started on the robot, unless the name is a full path. The app uses each package's usual service names, such as `slam_toolbox/save_map`, `rtabmap/rtabmap/set_mode_localization` (as RTAB-Map's usual launch file starts it, with its map on `rtabmap/map`), `write_state`, and `map_saver/save_map`. When the services are elsewhere, put their place under `[topics]` as `slam_services = "..."`, such as `"robot1/slam_toolbox"`. **Save map** still saves the map on this computer too.
- **Motion**, for arms. With `moveit`, this app works out the joint values for each goal, as in the simulation, and MoveIt's `move_action` plans a way there around what MoveIt knows, and moves the arm. Straight moves use MoveIt's Pilz planner (`LIN`), which the robot's MoveIt configuration must load. The planning group is `manipulator` unless the robot file says otherwise, under `[type.arm]` as `moveit_group = "..."`, or the page does. When MoveIt gives up, the app shows why, for example a goal that MoveIt sees in collision. STOP cancels MoveIt's goal. The gripper is still told directly, as below. Another action name goes under `[topics]` as `move_group = "..."`. This works with the MoveIt of ROS 2 Humble, Jazzy and Kilted. Rolling's newer MoveIt messages differ.

Without `[roles]`, the robot's position and map are used when the topics `pose` and `map` are set, and this app drives.

Maps are saved in the format of ROS's map_server, a YAML file and a PGM image. Maps from slam_toolbox or `map_saver_cli` can be loaded too. On the robot: `robo-brain-node robot.toml --map map.yaml --find` starts from the map and finds where the robot stands. `--save-map map.yaml` saves what the robot draws.

Arms with a gripper send its commands as a JointTrajectory of the finger joints, to `gripper_controller/joint_trajectory`. Change it with `gripper = "..."` under `[topics]`. A tool with `output = { kind = "ros-gripper", action = "..." }` in the robot file gets a control_msgs/GripperCommand goal on that action instead. See [Tools on the arm](add-a-robot.md#tools-on-the-arm).

The robot's own controller keeps the fast loops: wheel speed, attitude, and joint position.

To connect:

1. On the robot, start the [Zenoh bridge](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds), with the robot's ROS distribution:

   ```sh
   docker run --rm --net host -e ROS_DISTRO=jazzy \
     eclipse/zenoh-bridge-ros2dds:latest -l tcp/0.0.0.0:7447
   ```

2. Then either use the app: choose **Real robot → Connect to a real robot…** or **Run on the real robot…**, and enter the robot's IP address, with the port 7447 (`tcp/<robot address>:7447` under **Advanced**).
3. Or run the brain on the robot, with the robot tools from the release page:

   ```sh
   ./robo-brain-node robots/amr.toml --connect tcp/127.0.0.1:7447 --speed 0.2
   ```

   Give it goals with `--goal x,y`, or publish them on `goal_pose`, for example from RViz.

A robot that is not in the library can make its own robot file: **Real robot → Read from a real robot…** listens for a few seconds to `robot_description`, which robot_state_publisher sends, and to the robot's topics. Its shape and joints become the new robot, and its topics are written into the file: the position, laser scanner, camera, and commands that it has. 3D files that stay on the robot are drawn as small boxes. Check the sizes and speeds in the new `robot.toml` afterwards.

Never connect two brains to one robot. None of these connections has a password, so keep them inside a trusted network.

ABB and KUKA arms go through their ROS 2 drivers, [abb_ros2](https://github.com/PickNikRobotics/abb_ros2) and [kuka_drivers](https://github.com/kroshu/kuka_drivers). Their controllers expect a new position every few milliseconds, which needs a real-time program next to the robot. The drivers are that program. Check that the driver's joint names match the model's.

## PX4 drones

The first goal starts the motors: the drone arms, takes off, climbs to its flight height, and only then flies to the goal. **STOP** makes it hover, and **Land** lands it where it is.

- The pilot always wins. When the remote control selects another mode, the app lets go and does not take over again until you reconnect.
- When the connection breaks, PX4 follows its own setting for lost offboard control, `COM_OBL_RC_ACT`. Set it before you fly.
- Positions count from where the drone was switched on, with x to the east and y to the north.
- Radios on a serial port need [mavlink-router](https://github.com/mavlink-router/mavlink-router) to turn them into UDP.
- ArduPilot is not supported yet.

## Universal Robots

Switch the robot on and release the brakes on the teach pendant, and select **Remote Control**. The app sends motions as small programs to port 30002 and reads the joint angles from port 30004. Protective and emergency stops show up in the app but must be released on the pendant.

If you mounted a gripper, set the distance from the flange to its tip in the robot file, for example `tool_offset = [0.0, 0.0, 0.12]`. The gripper itself is not part of the collision check, so leave room for it. **Close** and **Open** switch the tool's first digital output on and off, which is how most grippers on a UR are wired. Check this on the pendant first. A tool with an `output = { kind = "ur-digital", pin = 1 }` switches that output instead, or one of the control box with `cabinet = true`.

## Unitree

Start the same Zenoh bridge on a computer in the robot's network, which is `192.168.123.x`: by cable, that computer needs [a fixed address](#a-fixed-address-for-this-computer) such as `192.168.123.99`. The robot must stand, in its normal walking mode. Its 3D scanner must be turned into a flat `scan`, for example with [pointcloud_to_laserscan](https://github.com/ros-perception/pointcloud_to_laserscan). Only the EDU versions accept commands from programs.

A route's **Sit down** and **Stand up**, and `robot.sit()` and `robot.stand()`, use the sport API's Sit and RiseSit on the Go2 and B2. The Go2 and B2 say whether they sit, and the step ends as soon as the robot reports it. If it does not within 10 s, the route or program stops and says why. Until the robot has sent its state, the app waits 3 s and goes on. Other robots, the humanoids G1 and H1 too, do not offer these steps, and skip them in older routes, with a message. A route's **Take a pose** with a pose of the robot's 3D model is shown only in the simulation: Robo-Sim never moves a real robot's joints, and says so. While a robot sits, an arm it carries is lower too, and the app aims it from there. The Go2 and B2 report the height of their body, so the app measures how much lower it is than when the robot last stood. Robots that do not report it, and a robot that sat before the app connected, go down by `sit_drop` from the robot file (see [Add a robot](add-a-robot.md#2-write-the-file)), or else by 40% of the robot's height, as in the simulation, evenly over the 3 s that sitting down takes, and up again the same way. If an arm misses points in the world while its robot sits, measure how far the body goes down and set `sit_drop`.

## iRobot Create 3 and TurtleBot 4

Both use ROS 2, so the bridge above is all they need. The Create 3 limits itself to 0.3 m/s, and keeps its own cliff sensors and bumper on. The brain does not read the Create 3's bumper over ROS 2 yet; only the simulated one uses it.

## Roomba and Create 2

Roombas of the 500, 600, 700, and 800 series have a round 7-pin socket, under a cover on top. iRobot documents it for hobby use. With a USB cable made for it, connect the Roomba to a small computer on top, such as a Raspberry Pi. Copy `adapter.py` and `serial_robot.py` from [examples/](../examples/) to it, or download the robot tools there, which include them. Then run:

```sh
python3 serial_robot.py roomba /dev/ttyUSB0
```

In the app, get **Roomba 500 to 800, Create 2** from the library, and connect to `<address of the Raspberry Pi>:9000`.

- It stops by itself at stairs and when lifted. Connect again afterwards.
- It keeps its last speed if the cable comes off, so fasten the cable well.
- It has no laser scanner, so build the room in the scene editor first. When its bumper touches something that is not in the scene, the brain marks it, backs off, and plans around it.
- It measures its way with its wheels only, so it is some centimetres off after a few metres on carpet. Keep missions short.

Other household robots, such as newer Roombas, Roborock, and Ecovacs, have no open connection for driving commands. They can only be simulated.

## Your own robot with an Arduino

You need two motors with encoders, a motor driver, and [this sketch](../examples/arduino_robot/arduino_robot.ino). Set the pins, the wheel's diameter, and the encoder's ticks at its top, and load it onto the Arduino. Then run this on the computer that the Arduino is plugged into:

```sh
python3 serial_robot.py arduino /dev/ttyACM0 --track 0.15
```

`--track` is the distance between the wheels in metres. In the app, get **Two-wheel robot with an Arduino** from the library, and change the sizes in its file. The motors stop when no command came for half a second, even if the cable is pulled out.

A bumper is a switch from a free pin to GND that closes on contact. Set `BUMPER` to that pin in the sketch. Without one, remove `bumper = true` from the robot's file.

If you add a laser scanner, send its measurements from the adapter as `scan`, as [adapter.py](../examples/adapter.py) explains, and add a `lidar` to the robot's file.

## Any other robot

Write a small program that talks to your robot on one side and JSON on the other. [examples/adapter.py](../examples/adapter.py) is a complete example without any dependencies and explains every message. Your program must stop the robot when no command arrived for half a second.

## Map a room with a lidar in your hand

No robot is needed to map a room: carry a laser scanner through it. Plug an RPLIDAR, such as an A1, A2, A3, C1, S1 or S2, into the computer by USB, and choose **Navigate → Map with a lidar in your hand…**, or **Map with a lidar in your hand** on the Connect step of **Map a real place**, in the **Map** tab of the Navigation window. The window installs pyserial into [Robo-Sim's Python](python.md#robo-sims-own-python) when it is missing, and lists the serial ports. On Linux, your user may need to be in the `dialout` group; on Windows, install the CP210x driver of the lidar's USB adapter. Choose the port and the model, or **Find out by itself**, and **Start**.

The app opens the empty scene, and the map starts where the lidar is. Hold it still for a moment, then carry it level at waist height with your body behind it, walk and turn slowly, and come back to the start now and then so that the map closes. The window says when it lost track. **Save the map** keeps it, and **Make a practice scene from this map** opens it as a scene, **Mapped room**, to try a robot in.

## Replay a recording

**Navigate → Replay a recording…**, or **Replay a recording…** on the Connect page, plays a ROS 2 bag: a folder with `metadata.yaml` and `.mcap` or `.db3` files, as `ros2 bag record` makes. It needs no ROS, only the rosbags package, which the window installs into [Robo-Sim's Python](python.md#robo-sims-own-python). Choose the robot that was recorded first, since its file says where the laser sits. The recording then plays as if that robot were connected: the map, **Navigate → Sensors…**, the graphs and finding itself on a map all work, and nothing is sent anywhere. It plays the laser scan, odometry, or the position from tf when there is no odometry, the IMU, and up to four cameras. It can pause, play at 0.5× to 4×, start again and loop. 3D points are not played.

## Robots that carry an arm

A wheeled or walking robot with an arm, such as a Unitree Go2 with a D1 arm, or an AMR with a UR or Piper arm, uses one connection for both. With `connection = "ros2"`, the app sends speeds on `cmd_vel` and the arm's moves on `joint_trajectory`, the gripper's on `gripper` or through its GripperCommand action, and reads the arm's angles from `joint_states`. Start the arm's ROS 2 driver on the robot beside the base's. Of `joint_states`, the app keeps only the joints that the arm's URDF names, so a walking robot's leg joints are left out; if the arm's driver sends its own topic, choose it as `joint_states` on the Check page. With Unitree's connection, the robot walks through Unitree's API, and its arm's ROS 2 topics pass through the same Zenoh bridge. A UR arm on a mobile base is connected through ROS 2, with ur_robot_driver, for now.

On the Drive page, choose who drives, this app or Nav2, and who moves the arm, this app or MoveIt, and **Move the arm…** opens the arm window. The robot stands still while its arm moves. Without the app, `robo-brain-node robot.toml --goal 2,1 --reach 2.4,1,0.8 --once` drives there, then reaches the tool to that point.

## Sensors, extra arms, lights and heads

While a robot is connected, **Robots → Mount…** shows what the robot file says is mounted; disconnect to change it. A dot beside each thing is green while its topic arrives, with its rate, red when nothing came for 2 s, and grey when it is simulated only. Point at a dot for its topic. A robot with several laser scanners maps and avoids obstacles with all of them: the first on `scan`, the others on `<name>/scan`, or the `topic` in their table.

| What | Topic | Message |
|---|---|---|
| GPS | `[topics] gps` (default `gps/fix`) | sensor_msgs/NavSatFix |
| Compass | `[topics] compass` (default `imu/mag`) | sensor_msgs/MagneticField, or std_msgs/Float64 in degrees if the name ends in `heading` |
| Barometer | `[topics] barometer` (default `pressure`) | sensor_msgs/FluidPressure, the height from the standard atmosphere |
| Extra arm `left` | `left/joint_states`, `left/joint_trajectory`, `left/gripper` | as for the first arm |
| Light `front` | `front/on`, `front/colour`, `front/brightness` | std_msgs/Bool, std_msgs/ColorRGBA, std_msgs/Float32 from 0 to 1 |
| Head `head` | `head/joint_trajectory` (joints `head_pan` and `head_tilt`), `head/joint_states` | trajectory_msgs/JointTrajectory, sensor_msgs/JointState |

Lights and heads are switched or turned on the real robot only when their table says so:

```toml
[[type.legged.light]]
name = "front"
position = [0.3, 0.0, 0.1]
command = true

[[type.legged.pan_tilt]]
name = "head"
position = [0.2, 0.0, 0.15]
command = true
```

Without `command = true` they stay "Simulated only". A head's move is a real move: it waits for **Move**, and **STOP** stops it where it is. Extra arms follow the same rules as the first: **Move** to confirm, **Home** asks first, **STOP** wins and the speed limits apply. With `motion = "moveit"`, MoveIt moves only the first arm, and the app moves the others itself. An extra arm whose topics are not under its name gets them from a `topics` table under it, with `joint_states`, `joint_trajectory` or `gripper`. `robot.head.look_at(x, y, z)` aims a head that sits on the body from where the robot thinks it is, with the same permission as `pan_tilt`. Radars, gas sensors and microphones are read from the real robot as the table below says; labelled pictures and touch sensors are simulated only.

Each of these devices may take another topic or message with a `real` table in its own table, such as `real = { topic = "air/co2", message = "std_msgs/Int32", scale = 1.8 }`; **Robots → Mount…** sets it under **On the real robot**. Numbers (std_msgs) are multiplied by `scale`, then `offset` is added; commands are turned back the same way. What each can use, the usual first:

| Device | Usual topic | Messages |
|---|---|---|
| GPS | `[topics] gps` | sensor_msgs/NavSatFix |
| Compass | `[topics] compass` | sensor_msgs/MagneticField, std_msgs/Float64 (degrees from north, clockwise), sensor_msgs/Imu (its yaw) |
| Barometer | `[topics] barometer` | sensor_msgs/FluidPressure, std_msgs/Float64 or Float32 (height in metres) |
| Radar `front` | `front/points` | sensor_msgs/PointCloud2, in the radar's frame |
| Gas sensor for `co2` | `gas/co2` | std_msgs/Float32, Float64 or Int32, in mg/m³ |
| Microphone | `[topics] audio` for sound, `loudness` for a number (the second one's `loudness_2`) | audio_common_msgs/AudioData, std_msgs/Float32 or Float64 (loudness in dB) |
| Light `front` | `front/brightness` | std_msgs/Float32 or Float64 (0 to 1), Bool (on above 0), UInt8 (0 to 255: `scale = 0.0039216`) |
| Head `head` | `head/joint_trajectory` | trajectory_msgs/JointTrajectory, std_msgs/Float64MultiArray (pan and tilt in radians), sensor_msgs/JointState |
| Wrist force-torque sensor (`force_torque = true`) | `force_torque` for the first arm, `<arm name>/force_torque` for the others | geometry_msgs/WrenchStamped or Wrench (newtons and newton metres, in the sensor's frame) |
| Wheel encoders | `[topics] joint_states`, the joints named in `joints` | sensor_msgs/JointState: ticks are the position / 2π × `ticks_per_rev`, the speed the joint's velocity × the wheel's radius |
| Battery | `battery_state` | sensor_msgs/BatteryState, or std_msgs/Float32 or Float64 (percent; `scale = 100.0` for one that sends 0 to 1) |
| Event camera `events` | `events/count` | std_msgs/Int32, Float32 or Float64: how many events, counted by a small node from the driver's events |

A light's `on` and `colour`, and a head's `joint_states`, keep their usual topics. An arm's force-torque sensor takes its choice as `force_torque_real = { topic = "ft/wrench", message = "geometry_msgs/Wrench" }` in the arm's table.

Wheel encoders, batteries and event cameras are only read, never commanded; a program gets only an event camera's count. Programs read them the same way as in a simulation: `robot.radar()`, `robot.gas("co2")`, `robot.hear()` and `robot.arm.force()` give what the robot said last, or None before it said. A radar's point cloud tells no speed, so each echo's `closing` is None; a microphone tells only its loudness, as a number, so the bearing and the kind are None.

## Several robots at once

While one real robot is connected, **Connect another robot…**, in the panel's real-robot part and on the Connect page, leads through the same steps for one more, up to 8 in all. Choose its robot file on the first page, which may be another kind of robot than the first, then enter its address on the Connect page, or practise with a virtual robot. Robots that use ROS 2 need a namespace each, such as `robot1` and `robot2`, so that their topics are told apart. Each robot has its own Namespace field on its Connect page: the first one keeps the namespace of the settings, as with one robot, and each robot connected beside it starts empty.

Each robot gets a driver, a brain and a digital twin of its own, drawn where it says it is, with its name above it, such as `amr` or `amr 2`. With **The robot stands at the start of the scene** ticked, the second robot stands where the scene's first `[[robot]]` starts, and so on, or else a metre to the left of the one before it, facing the same way.

The **Robot:** list at the top of the panel chooses the robot that the panel, the Drive pad, goals, routes, the arm window, the Sensors window and **Save this pose** act on; a robot is chosen as soon as it is connected, and the Check and Drive pages are about the chosen one. Let each robot drive on its own Drive page, with its own speed limit. A robot that is not chosen goes on with what it was told, but nothing from the keyboard or the mouse moves it.

With several robots, the red button of the real-robot window is **STOP ALL**, which stops every robot, and so do Space and the panel's **STOP**, which then reads **STOP ALL** too. **Disconnect** ends every connection, and each robot stops. When nothing is heard from one robot for 2 seconds, the panel names it in red, such as "amr 2 lost its connection", and its steps end, while the others go on. Its own timeout must stop it, as for one robot.

A project remembers every real robot: the first one's address as before, and each other one's robot file, address, namespace and place. After opening it, the Connect page offers **Connect all**, which connects the first robot as **Connect** does, then each of the others, and says which ones were not connected, and why. Older projects open as before.

A Python program run in the Program window drives the real robots too, by their names, as in a simulation: `sim.robots["amr 2"]`, or `"robot": "amr 2"` in a request. A request goes only to a robot that is connected and heard, and moves it only once it may drive. `stop` stops that robot, and when the program ends, or is stopped, every robot stops. Pictures, thermal pictures, photos and `robot.listen()` come from each robot's own cameras and microphone. What only a simulation can do, such as `carry` or `set_faults`, is answered with an error that says so: see [Python](python.md#several-robots). The AI's own driving and [missions](missions.md#in-the-app) drive the first real robot the same way, once you tick **Let the AI drive the real robot** in their window: it is off again each time real robots connect. AI chat apps drive them too, once you turn on **Let chat apps drive the real robots**: see [chat apps](chat-apps.md#a-real-robot).

**The app asks first.** The first time a program, the AI, a mission, a chat app or a route would move a real robot, the command waits, and a small window asks: which robot, what wants to move it, what it is to do, such as *Go to x 1.0, y 2.0*, and the speed limit it keeps to. Nothing moves until you answer. **Allow** lets it move that robot until the robot disconnects or it stops: a program or mission that ends, a chat that connects again, or a route that ends asks again the next time. **Don't allow**, or **Esc**, keeps the robot still: a program or chat app gets an error that says so, and a route stops with a message. Driving by hand, with the drive pad, the keys or Click to send, and **Run the mission** on the Drive page are your own doing and are not asked about, and virtual robots and the simulation never ask.

## Before the first run

The software stop is not an emergency stop. Work with a hardware one within reach.

1. Measure the robot and put its real size, speed, and laser position in its robot file. The clearance to obstacles depends on them.
2. Test your mission, with **Test it 20 times** or a [test suite](../README.md#test-suites). With ROS 2, you can also [drive the robot in Gazebo](other-simulators.md#drive-a-robot-in-gazebo-with-robo-sim) through the same connection.
3. Check that the robot stops by itself when commands end: send a slow `cmd_vel` with the wheels off the ground, then kill the sender.
4. Start at 20 % speed or `--speed 0.2`, with the wheels off the ground or the propellers removed. Check with the buttons in step 4 that forward is forward and left is left.
5. Then run on the floor, and raise the speed in steps.

When sensor data stops for half a second, the brain commands a stop. When the brain stops, the robot's own timeout must do it. An arm finishes the motion it was sent, as ROS 2 controllers do.

A 2D laser sees one height only. Table tops, forks, and stairs are invisible to it.
