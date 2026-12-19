# Design

```text
        robo-app (window)              robo-run, robo-test, robo-serve (no window)
               |                              |
               +--------- robo-sim -----------+      physics and sensors
               |                              |
 sensors ------+------> robo-brain -----------+----> commands
               |
           robo-link, with one adapter per kind of robot
               |
   ROS 2 and Unitree (Zenoh), PX4 (MAVLink), Universal Robots (RTDE and
   URScript), anything else (JSON over TCP)
```

## The boundary between brain and robot

Commands are what real robots accept: velocities for wheeled robots and drones, joint trajectories for arms. Motor currents, rotor thrust, and wheel speeds stay on the robot's side, because on real hardware the vendor's controller owns them and a network is too slow for them. The simulator includes its own versions of those controllers.

The simulator and the brain have no clock. The caller passes the time in, so a simulated mission is repeatable and can run faster than real time. The brain never compares its clock with message stamps, so robot and computer need no synchronized clocks.

## Driving a real robot

A real robot is driven from a thread of its own, not from the window's. Drawing can then be slow, or stop while the window is minimized, without a gap in the commands. The other way round, the thread stops the robot if the window has not asked for news for two seconds.

The thread only listens until the user lets the robot drive. "Practise with a virtual robot" starts the simulator as a separate robot behind a real network connection, so it uses the same code as a real one.

## Saving power

The window is drawn again only when something in it has changed: at full rate while a robot moves, and about once per second otherwise. Transforms and colours are only written when they differ, and there is one shadow map.

The app is one file because splitting it would not make it faster. Its size has no effect on the frame rate, and the 3D models are separate files already.

## Walking robots

The makers' controllers keep a robot dog or a humanoid on its feet and accept a velocity, so that is the boundary here too. The simulator moves the body with that velocity and limited acceleration. The leg motion is an animation with the right rhythm. Simulating the steps would need each maker's controller, which none of them publishes.

## Choices

Versions were checked in December 2026.

| Part | Choice | Why, and what was rejected |
| --- | --- | --- |
| Language | Rust | One program for desktops and ARM robot computers, with no garbage collector. |
| Physics | Rapier 0.36 | Pure Rust, so it builds for every target without extra libraries. It loads URDF itself and has reduced-coordinate joints for arms. **MuJoCo** has the better record for contact-rich work such as grasping, but adds a C library. It is the one to add if grasping becomes important. **Isaac Sim** and **Gazebo** are far heavier. |
| 3D | Bevy 0.20 | Vulkan, DirectX 12, and Metal from one code base. |
| Interface | egui | Draws inside Bevy's window: one event loop, MIT license. **Slint** 1.19 uses the same wgpu 30 as Bevy 0.20, so sharing a texture is possible, but it needs two event loops and matching wgpu versions at every upgrade, and its license is GPL, commercial, or royalty-free with conditions. |
| Network | Zenoh 1.10 | Works without a broker and has an official ROS 2 bridge. ROS 2 itself still uses DDS by default. |
| Messages | ROS 2 layouts in CDR | A custom format would need a translator on every robot. |
| Arm kinematics | Own code | The `k` crate was last released in 2024 and `openrr-planner` in 2023. |
| Arm motions | Own RRT-Connect, with parry3d for collisions | The same random numbers every time, so the same goal gives the same motion. |
| Model import | `urdf-rs`, `xacro`, `mjcf-rs`, `mesh-loader` | Everything becomes plain URDF with STL meshes, so the rest of the program knows one format. |
| Robot library | Files pinned to a commit, downloaded from the makers' or other public repositories | Packing the models into the app would make it hundreds of megabytes larger. A pinned list needs no GitHub account and no API, and always gives the same model. |

## Finding the way

Planning and mapping are plain A* on a 10 cm grid that the robot fills in as it drives. Unknown space counts as free, and the path is planned again three times per second. Where something appears in space that was free before, such as a person, the path keeps a larger distance. Below that, a separate check on the latest scan limits the speed, so the robot brakes even if the map is wrong.

Every scan is laid over the map to correct the robot's own measurement of its position. The points are matched to the walls in the map by least squares, with the measurement as a starting point that counts more where the scan says little, such as along a plain corridor. How far it may be wrong grows with the distance driven. The map cannot drift along: the position of a wall is fixed after its first hits.

A saved map is the grid as an image. To find where the robot stands on it, every free cell and 72 headings are scored against a distance field of the walls, the 40 best are laid over the walls exactly, and the best one counts only if every clearly different place misses at least twice as many laser points. A bumper marks the robot's front edge as a wall, backs off for a second, and plans again. A robot's own ROS map, such as from slam_toolbox, goes through the same conversion as a saved one, turned and moved so that the robot's reported place on it matches its place in the scene; a map that ROS sends only once comes from the Zenoh bridge's cache. A gripper in the simulation takes the nearest loose thing at its tool point and carries it along without physics, because fingers that hold by friction need far more exact models than the makers publish.

The planner stays on its current path unless another one is clearly shorter. Otherwise it can change its mind in front of an obstacle again and again.

## Test suites

The suites vary a mission and count successes. They found most of the mistakes in the driving so far, none of which showed in a single run: corners cut by small robots, a drone that slid in a direction nobody had checked, and a robot that took the edge of a wall for a person. So a change in the brain should be followed by all suites, with a new `--seed`.

## Exchange with other simulators

Every imported model first becomes the same simple form, and every export starts from it. Robots on wheels or legs move in Gazebo by a given velocity, as they do here, because a wheel's grip and a maker's walking controller can't be exported. The exported topics are the ones of a real ROS 2 robot, so the brain can drive it there.

## Next steps

1. Furniture heights in scenes made from a map. Single dots in the map, such as table legs, already become posts.
2. Grippers held by friction, and what they hold as part of the collision check.
3. Several robots at once.
4. ArduPilot, and the Create 3's bumper over ROS 2.
5. Ackermann steering, glTF models, and camera pictures with textures.
6. VDA 5050 for fleets of AGVs. Version 3.0 came out in 2026.
