# Other simulators

Robo-Sim is for quick work: driving, flying, reaching, and the program that does it. For other questions, such as the contact forces of a grip or camera pictures, take your robot and scene to another simulator. You can also bring robots and scenes from there.

## Export

Choose a robot and a scene in the app, then **File → Export** and the format. The result is a folder in `exports/` with everything in it, and a `README.txt` that says how to open it.

| Format | Opens in | What moves |
| --- | --- | --- |
| Gazebo | Gazebo Harmonic and newer | Wheeled robots, walking robots, and drones follow `cmd_vel` and send `odom` and `scan`. Arms take a position for every joint. |
| MuJoCo | MuJoCo | Arms and legs hold joint positions, wheels take a speed, and rotors a thrust. |
| Isaac Sim | Isaac Sim 5.0 and newer | Wheeled, walking and flying robots follow `cmd_vel` and send `odom` and `scan`; arms follow `joint_trajectory`. Over ROS 2. |
| URDF | PyBullet, RViz, Webots, CoppeliaSim, Isaac Sim, and most others | The robot and the scene, without motors |

Or without the app:

```sh
robo-check export robots/amr.toml scenes/warehouse.toml --for gazebo --to amr-in-gazebo
```

Good to know:

- The scene's other robots, those added with **Robots → Add a robot here…**, come along, each at its start. Their names are made plain and kept apart, such as `helper` or `amr_2`. In Gazebo and Isaac Sim their topics and frames start with that name, such as `/helper/cmd_vel`; in MuJoCo their parts' names do, such as `helper/base_free`; as URDF each is a file of its own, such as `helper.urdf`. The folder's `README.txt` lists them. `robo-check export` finds their robot files in the `robots` folder beside the scene's folder.
- People and other moving objects stand still in the exported scene.
- In Gazebo and Isaac Sim, robots that aren't arms move as one solid body, as they do here. Wheels don't turn and legs don't step.
- In MuJoCo, walking robots stand on their own legs. They need a controller to walk, and humanoids fall over without one.
- MuJoCo fills the hollows of 3D models when it looks for contacts, so a hall that is one single model has no inside there. Halls made of boxes are fine.
- Colours are kept. Textures are not.

## Drive a robot in Gazebo with Robo-Sim

The exported robot has the same connections as a real ROS 2 robot, so Robo-Sim can control it like one. This tests your robot file and the whole ROS 2 connection before any hardware is there.

1. Start Gazebo in the exported folder: `gz sim -r world.sdf`
2. Start Gazebo's ROS 2 bridge. The command is in the folder's `README.txt`.
3. Start the [Zenoh bridge](real-robots.md#ros-2-robots), then connect in the app under **Real robot**.

## Drive a robot in Isaac Sim with Robo-Sim

Isaac Sim needs a computer with an NVIDIA RTX graphics card. The export folder has the robot (`robot.urdf`), the scene (`scene.usda`), and a script, `isaac_sim.py`, that loads both and connects the robot to ROS 2. `setup.json` tells the script where the robot starts, its topics and its speed limits.

1. Install Isaac Sim 5.0 or newer.
2. In the exported folder, run the script with Isaac Sim's own Python: `<Isaac Sim folder>/python.sh isaac_sim.py` on Linux, or `python.bat isaac_sim.py` on Windows. Add `--headless` to run it without a window.
3. Start the [Zenoh bridge](real-robots.md#ros-2-robots), then connect in the app under **Real robot**.

Wheeled, walking and flying robots follow `cmd_vel` and send `odom`, and `scan` if they have a laser scanner. Arms follow `joint_trajectory` and their gripper, and send `joint_states`. The folder's `README.txt` names the exact topics.

## Import

Choose **Robots → Get robots → Import a robot or a scene**, or drop the file on the window.

| | Formats |
| --- | --- |
| Robots | URDF, xacro, SDF (Gazebo), MJCF (MuJoCo) |
| Scenes | SDF worlds (Gazebo), MJCF (MuJoCo) |

Without the app:

```sh
robo-check import my_robot.sdf --as mobile --to robots
robo-check import-scene my_world.sdf --to scenes
```

Good to know:

- Boxes and cylinders stay what they are, and can be changed in the scene editor. All other shapes become 3D models.
- A loose object with a more complicated shape becomes a box, so that it can still be pushed. One with several parts stays fixed.
- Scenes don't contain robots. If the file has one, your robot starts in its place.
- Gazebo finds `model://` files in certain folders. Robo-Sim looks beside the file, in the folders in `GZ_SIM_RESOURCE_PATH`, and in Gazebo's own download folder. It does not download models. It tells you what is missing.
- Isaac Sim's USD files, Webots worlds, and CoppeliaSim scenes can't be read. Export the robot as URDF there.

## What has been tested

`dev/tests/simulators/run.sh` exports robots of every kind, loads them in the real MuJoCo, checks them with Gazebo's and ROS's own tools, checks the Isaac Sim files with USD's own library, and lets the brain drive a robot through the warehouse inside Gazebo. All robots of the library were also loaded and run in MuJoCo and checked with Gazebo's tool once. The Isaac Sim export has not been opened in Isaac Sim itself, because it needs an NVIDIA RTX card. Opening the URDF files in PyBullet, Webots, and CoppeliaSim has not been tried.
