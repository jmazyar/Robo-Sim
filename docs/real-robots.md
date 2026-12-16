# Run on a real robot

The brain can run in the app on your computer, or on the robot itself. Either way it reads the robot's sensors and sends it commands over the network.

## What the robot must provide

| Robot | Sends | Receives |
| --- | --- | --- |
| Wheeled | `odom` (nav_msgs/Odometry), `scan` (sensor_msgs/LaserScan) | `cmd_vel` (geometry_msgs/Twist or TwistStamped) |
| Drone | the same, with height and full orientation in `odom` | `cmd_vel`, in the drone's own frame |
| Arm | `joint_states` (sensor_msgs/JointState) | `joint_trajectory_controller/joint_trajectory` (trajectory_msgs/JointTrajectory) |

These are the usual ROS 2 topics. If your robot uses other names, set them in its robot file:

```toml
[topics]
odom = "odometry/filtered"
cmd_vel = "diff_drive_controller/cmd_vel"
cmd_vel_stamped = true   # the default of ros2_control since ROS 2 Jazzy
```

The robot's own controller keeps the fast loops: wheel speed, attitude, and joint position. A PX4 drone needs a node on its side that turns `cmd_vel` into offboard setpoints.

## Connect a ROS 2 robot

1. On the robot, start the [Zenoh bridge](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds), with the robot's ROS distribution:

   ```sh
   docker run --rm --net host -e ROS_DISTRO=jazzy \
     eclipse/zenoh-bridge-ros2dds:latest -l tcp/0.0.0.0:7447
   ```

2. Then either use the app: enter `tcp/<robot address>:7447` under **Real robot**, choose a maximum speed, and connect.
3. Or run the brain on the robot, with the robot tools from the release page:

   ```sh
   ./robo-brain-node robots/amr.toml --connect tcp/127.0.0.1:7447 --speed 0.2
   ```

   Give it goals with `--goal x,y`, or publish them on `goal_pose`, for example from RViz.

Never connect two brains to one robot. The bridge port has no password, so keep it inside a trusted network.

## Connect a robot without ROS

Write a small Rust program with the `robo-link` crate: `ToBrain::send` takes the measurements and `ToBrain::command` returns the latest command. [robo-sim-node](../crates/robo-link/src/bin/robo-sim-node.rs) is a complete example. Your program must stop the motors when no command arrived for half a second.

## Before the first run

The software stop is not an emergency stop. Work with a hardware one within reach.

1. Measure the robot and put its real size, speed, and laser position in its robot file. The clearance to obstacles depends on them.
2. Run your mission in the simulator with that file.
3. Check that the robot stops by itself when commands end: send a slow `cmd_vel` with the wheels off the ground, then kill the sender.
4. Start at `--speed 0.2`, with the wheels off the ground or the propellers removed. Check that forward is forward and left is left.
5. Then run on the floor, and raise the speed in steps.

When sensor data stops for half a second, the brain commands a stop. When the brain stops, the robot's own timeout must do it. An arm finishes the motion it was sent, as ROS 2 controllers do.

A 2D laser sees one height only. Table tops, forks, and stairs are invisible to it.
