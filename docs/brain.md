# How the brain works

The brain is the control program that decides what the robot does. It gets sensor messages and returns commands, nothing else. It knows nothing about the simulation, so the same program drives the simulated robot and the real one. It runs in the app, in the tools without a window, or on the robot's own computer as `robo-brain-node`.

- [What goes in and out](#what-goes-in-and-out)
- [The map](#the-map)
- [Knowing where it is](#knowing-where-it-is)
- [Finding the way](#finding-the-way)
- [Driving](#driving)
- [Drones and walking robots](#drones-and-walking-robots)
- [Arms](#arms)
- [When the robot has its own software](#when-the-robot-has-its-own-software)

## What goes in and out

| In | Out |
| --- | --- |
| Odometry, laser scans, joint angles, the bumper, the IMU, and a place on a map if the robot knows it | Velocities for robots on wheels and legs and for drones, joint trajectories for arms, and open or close for grippers |

The messages have the layout of ROS 2's: `nav_msgs/Odometry`, `sensor_msgs/LaserScan`, `geometry_msgs/Twist`, and so on. The brain thinks 20 times per second. It has no clock of its own: it is told the time, and it never compares that with the time in a message. So the robot's computer and yours need no synchronized clocks.

If no odometry or laser scan has arrived for half a second, the brain stops the robot and says that the sensors are silent.

## The map

A robot with a laser scanner draws its own map while it drives: a grid of 10 cm cells, 80 m on each side, around where it started. A depth camera can serve as the scanner. A robot with only range sensors, such as sonars, draws a coarse map with them: everything in a sensor's cone is free up to what it measured, and that is drawn in the middle of the cone. It cannot find itself on such a map, so it trusts its odometry.

- Every laser ray makes the cells it passes more likely free, and the cell where it ends more likely occupied. The rays add up, so a cell that was seen free many times needs several hits before it counts as a wall, and a single wrong ray does little harm.
- Unknown cells count as free, so the robot drives into new places.
- Where something appears in a place that was free, such as a person, the robot keeps a larger distance for the next scans, because it may move again.
- When an obstacle goes away, the rays that now pass through clear it.

**Save map** writes the grid in the format of ROS's map_server: a PGM image and a YAML file. Maps from slam_toolbox, Nav2, or `map_saver_cli` can be loaded the same way.

## Knowing where it is

Wheels slip and feet slide, so odometry alone goes more and more wrong. The brain corrects it with every scan:

1. **Lay the scan over the map.** The laser points are matched to the walls already in the map, and the robot's place is moved until they fit best. How far odometry may be wrong grows with the way driven, so a long drive allows a larger correction. Where a scan says little, such as along a plain corridor, odometry decides. A wall's place is fixed after its first hits, so the map cannot drift along with the robot.
2. **Turns from the gyro.** A robot with an IMU in its file takes its turns from the gyro and its way from the wheels, as `robot_localization` does on ROS robots. Wheels that slip then no longer change where the robot thinks it faces. If the IMU goes silent, the wheels take over again.
3. **Finding itself on a saved map.** Started with a map and without a known place, the robot tries every free cell and 72 headings, keeps the 40 that fit the scan best, and lays each one exactly over the walls. It decides only if one place is clearly better than every other one. In a room that looks the same from two places, it says that it cannot tell, and asks to be turned a little or put at the start.
4. **Noticing that it is lost.** If most points of a scan fall where the map has long been free, for five scans in a row, the robot is not where it thinks: somebody carried it, or it slipped far. It stops, finds where it stands as in step 3, and goes on. Meanwhile it adds nothing to the map, so the map is not spoiled.

If the robot's own navigation says where it is, such as AMCL's `amcl_pose`, the brain uses that instead and does not correct it for two seconds after each message.

## Finding the way

The way is planned with A* on the map, three times per second, so new obstacles are taken into account at once.

- The robot's own size, plus 5 cm, is the least distance to walls. Paths prefer to stay another 30 cm away when there is room, and 1.2 m away from things that moved, such as people.
- The robot keeps its current path as long as it is at most 20 % longer than the best one. Otherwise it would change its mind again and again in front of an obstacle.
- If there is no way at all, it stops and says so.

## Driving

The robot follows the path by aiming at a point a little ahead on it, closer for small robots, because they also pass closer to corners. Robots with differential drive turn towards their path first; omnidirectional ones move sideways when that is shorter.

Separately from the map, the brain checks the latest laser scan before every command. It limits the speed so that the robot could stop before anything in its way, allowing 0.2 s for the scan, the network, and the motors. So it brakes for something that suddenly appears, even when the map is wrong.

In a place too tight to turn, it backs out first. A robot without a laser scanner knows only the obstacles in the scene file. With a bumper, it also marks whatever it bumps into, backs off for a second, and plans around it.

## Drones and walking robots

**Drones** use the same map and planning at their flight height, and climb or descend to the height of the goal. They map one layer: what lies above or below that height is not seen. They must know their own position, as real drones do with satellites or cameras, so the brain does not correct it with scans. A drone can fly sideways as fast as ahead, but on longer ways it turns to face where it flies, as its camera and obstacle sensors look ahead, and takes the goal's heading near the end.

**Walking robots** are steered as their makers' controllers walk them in their usual mode. Most, such as Unitree's Go2, walk ahead and back and turn, like robots with differential drive. Those with `plan_sideways = true` in their file, such as Spot, also step sideways, at most as fast as `max_sideways`, and face where they go until they are near the goal. Others step sideways only when told to, with the keys or by a program. Their own controller does the walking.

## Arms

An arm's goal is a position of its tool, from the arm's base, and possibly a direction for it to point.

- **Inverse kinematics** finds joint angles for the goal, from the robot's URDF description, within the joints' limits.
- **Motion planning** finds a way there with RRT-Connect: two random trees of joint positions grow from the start and from the goal until they meet. Every step is checked against the obstacles in the scene and against the arm's own links. The way is then shortened. The random numbers are the same every time, so the same goal always gives the same motion.
- **Straight lines**, like MoveL in ABB's RAPID, move the tool along a line in 1 cm steps, for welding, gluing, or going straight down into a box.
- **Speed.** Every motion starts and ends gently, and no joint moves faster than its limit in the robot's file.
- **Grippers** close and open on command. In the simulation, a closed gripper takes the loose thing at its tool point.

## When the robot has its own software

Many ROS robots already have their own navigation, localization, and mapping. The brain can leave each of these to them, and the [real robot](real-robots.md) page says how:

| Job | This app | The robot's own |
| --- | --- | --- |
| Driving to a goal | The brain plans and sends velocities | Nav2 gets the goal and drives |
| Knowing where it is | Scans laid over the map | AMCL or another localization, through its pose topic |
| Mapping | The brain's own map | slam_toolbox, Cartographer, or RTAB-Map, through their map topic |
| Moving an arm | The brain plans and sends trajectories | MoveIt gets the goal |

The app then only watches, shows what the robot's software does, and passes on the goals.
