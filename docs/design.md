# Design

```text
        robo-app (window)              robo-run (no window)
               |                              |
               +--------- robo-sim -----------+      physics and sensors
               |                              |
 sensors ------+------> robo-brain -----------+----> commands
               |
           robo-link (Zenoh)
               |
   robo-sim-node, a driver, or a ROS 2 robot behind the Zenoh bridge
```

## The boundary between brain and robot

Commands are what real robots accept: velocities for wheeled robots and drones, joint trajectories for arms. Motor currents, rotor thrust, and wheel speeds stay on the robot's side, because on real hardware the vendor's controller owns them and a network is too slow for them. The simulator includes its own versions of those controllers.

The simulator and the brain have no clock. The caller passes the time in, so a simulated mission is repeatable and can run faster than real time. The brain never compares its clock with message stamps, so robot and computer need no synchronized clocks.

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
| Robot import | `rapier3d-urdf` | `bevy_urdf` still needs Bevy 0.16. |

Planning and mapping are plain A* on a 10 cm grid that the robot fills in as it drives. Unknown space counts as free, and the path is planned again twice per second. Below that, a separate check on the latest scan limits the speed, so the robot brakes even if the map is wrong.

## Next steps

1. Localization: correct the drift of wheel odometry by matching scans to the map. This comes first, because real wheeled robots need it.
2. Odometry errors, sensor delay, and wheel slip in the simulator, to test the above.
3. Collision-free arm motions (RRT-Connect) around scene objects.
4. A PX4 link over MAVLink, so a real flight controller can fly the simulated drone.
5. Ackermann steering, grippers, cameras, glTF models, and several robots at once.
6. VDA 5050 for fleets of AGVs. Version 3.0 came out in 2026.
