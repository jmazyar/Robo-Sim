# Design

```text
        robo-app (window)              robo-run (no window)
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

Planning and mapping are plain A* on a 10 cm grid that the robot fills in as it drives. Unknown space counts as free, and the path is planned again three times per second. Where something appears in space that was free before, such as a person, the path keeps a larger distance. Below that, a separate check on the latest scan limits the speed, so the robot brakes even if the map is wrong.

## Next steps

1. Localization: correct the drift of wheel odometry by matching scans to the map. This comes first, because real wheeled robots need it.
2. Odometry errors, sensor delay, and wheel slip in the simulator, to test the above.
3. ArduPilot.
4. Grippers and tools as part of the collision check.
5. Ackermann steering, cameras, glTF models, and several robots at once.
6. VDA 5050 for fleets of AGVs. Version 3.0 came out in 2026.
