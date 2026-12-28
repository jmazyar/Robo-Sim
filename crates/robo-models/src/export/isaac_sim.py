"""Run a Robo-Sim robot and scene in NVIDIA Isaac Sim, and drive it over ROS 2.

What it does
------------
Robo-Sim wrote this folder: robot.urdf (the robot), scene.usda (the world
around it), setup.json (where the robot starts, its topics and its speed
limits) and this script. The script:

1. starts Isaac Sim and opens scene.usda,
2. imports robot.urdf, puts it at its start pose with its joints at home,
   and does the same for the scene's other robots, if setup.json lists them
   under "others": each has a URDF file of its own, and its topics and
   frames start with its name, such as /helper/cmd_vel,
3. runs the simulation and speaks ROS 2, like a real robot does:
   - mobile, legged and drone robots follow cmd_vel and publish odom (and a
     laser scan if they have a lidar),
   - arms follow joint trajectories (arm and gripper), also an arm that a
     wheeled or legged robot carries,
   - every robot publishes joint_states.

How to run it
-------------
You need a computer with an NVIDIA RTX graphics card and Isaac Sim 5.0 or
newer. From this folder:

    <Isaac Sim folder>/python.sh isaac_sim.py            (Linux)
    <Isaac Sim folder>\\python.bat isaac_sim.py          (Windows)

Add --headless to run it without a window. Stop it with Ctrl+C.

ROS 2 comes from Isaac Sim's own ROS 2 bridge. If the script says it cannot
load ROS 2, it prints the few lines to type first (they point Isaac Sim at
the ROS 2 libraries it ships with, or at your own ROS 2 Jazzy or Humble).

How to connect Robo-Sim
-----------------------
Start the Zenoh bridge for ROS 2 (zenoh-bridge-ros2dds) on this computer,
then in Robo-Sim connect to it under Real robot, as you would for Gazebo or
a real robot. Robo-Sim then sees the topics this script prints at start-up.

Isaac Sim APIs used, and where they were checked
------------------------------------------------
Checked against the Isaac Sim docs (docs.isaacsim.omniverse.nvidia.com,
5.1.0 pages: URDF importer API, ROS 2 installation) and the source of the
isaac-sim/IsaacSim GitHub repo at tag v5.0.0 and on main:
- `from isaacsim import SimulationApp`, created before any other Isaac import
  (standalone_examples/api/isaacsim.ros2.bridge/subscriber.py).
- Enabling an extension with the extension manager's
  `set_extension_enabled_immediate` (standalone_examples .../urdf_import.py,
  main), then `simulation_app.update()`, then `import rclpy`: the ROS 2
  bridge `isaacsim.ros2.bridge` puts its own rclpy (built for Isaac's
  Python 3.11) on sys.path (isaacsim.ros2.bridge/python/impl/extension.py).
- ROS 2 env vars for the bundled libraries: ROS_DISTRO, RMW_IMPLEMENTATION=
  rmw_fastrtps_cpp, LD_LIBRARY_PATH (PATH on Windows) += exts/
  isaacsim.ros2.bridge/<distro>/lib (5.1.0 docs, "ROS 2 Installation").
- `isaacsim.core.api.World`: physics_dt, rendering_dt, stage_units_in_meters,
  step(render=...), reset(), current_time, is_playing(), is_stopped(); its
  physics context reuses a PhysicsScene already in the stage (v5.0.0 source).
- `isaacsim.core.utils.stage.open_stage`, `is_stage_loading`,
  `add_reference_to_stage` (v5.0.0 source).
- URDF import in 5.x: the `URDFCreateImportConfig` and `URDFParseAndImportFile`
  commands (urdf_path, import_config, dest_path, get_articulation_root), and
  ImportConfig fields merge_fixed_joints, fix_base, collision_from_visuals,
  make_default_prim, create_physics_scene, import_inertia_tensor,
  distance_scale, self_collision, default_drive_type,
  default_drive_strength, default_position_drive_damping; the enum
  `_urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION` (v5.0.0 source, 5.1 docs).
- URDF import in 6.x and newer (the commands are gone there):
  `isaacsim.asset.importer.urdf.URDFImporter(URDFImporterConfig(...))
  .import_urdf()`, which writes a USD file that is then referenced into the
  stage (main source).
- `isaacsim.core.prims.SingleArticulation`: dof_names, get/set_world_pose
  (quaternions w, x, y, z), set_linear_velocity, set_angular_velocity,
  get_linear_velocity, get_angular_velocity, set_joint_positions,
  get_joint_positions, get_joint_velocities, set_joints_default_state,
  disable_gravity, apply_action, get_articulation_controller().set_gains
  (v5.0.0 source). `isaacsim.core.utils.types.ArticulationAction`.
- `omni.physx.get_physx_scene_query_interface().raycast_closest(origin, dir,
  max_dist)`, returning a dict with "hit", "distance", "rigidBody"
  (isaacsim.core.utils collisions.py, v5.0.0). The "collision" key is read
  too when it is there, but was not seen in the docs.
Not confirmed: the 4.x `omni.isaac.*` fallbacks below are from memory, and
whether the core API in 6.x still runs unchanged (it moved to "deprecated").
"""

import argparse
import json
import math
import os
import re
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))

parser = argparse.ArgumentParser(description="Run a Robo-Sim export in Isaac Sim and drive it over ROS 2.")
parser.add_argument("--headless", action="store_true", help="run without a window")
args, _unknown = parser.parse_known_args()

# Isaac Sim must start before any other Isaac (omni, pxr, isaacsim.*) import.
try:
    from isaacsim import SimulationApp  # Isaac Sim 4.5 and newer
except ImportError:
    from omni.isaac.kit import SimulationApp  # Isaac Sim 4.0 to 4.2

simulation_app = SimulationApp({"headless": args.headless})

import numpy as np  # noqa: E402  (ships with Isaac Sim)
import omni.kit.app  # noqa: E402
import omni.kit.commands  # noqa: E402
import omni.physx  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Usd, UsdGeom, UsdPhysics  # noqa: E402

# Physics and control both run at this rate, one physics step per loop.
STEP = 1.0 / 60.0
# Stop the robot if no cmd_vel comes for this long, in seconds.
CMD_TIMEOUT = 0.5
ODOM_RATE = 30.0
JOINT_STATE_RATE = 50.0
# Position drive gains. Joints: N m/rad (or N/m if they slide).
JOINT_STIFFNESS = 1000.0
JOINT_DAMPING = 100.0
GRIPPER_STIFFNESS = 2000.0
GRIPPER_DAMPING = 200.0


# --- Small helpers ---------------------------------------------------------


def say(text):
    print(f"[Robo-Sim] {text}", flush=True)


def load_setup():
    with open(os.path.join(HERE, "setup.json"), encoding="utf-8") as f:
        return json.load(f)


def plain_name(name):
    """A name as Isaac Sim spells prims and joints: letters, digits and _."""
    out = re.sub(r"[^A-Za-z0-9_]", "_", name)
    if out and out[0].isdigit():
        out = "_" + out
    return out


def topic(name):
    return "/" + name.lstrip("/")


def clamp(value, limit):
    limit = abs(float(limit))
    return max(-limit, min(limit, float(value)))


def yaw_of(quat):
    """Heading of a (w, x, y, z) quaternion, in radians."""
    w, x, y, z = (float(v) for v in quat)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quat_of_yaw(yaw):
    """A level (w, x, y, z) quaternion that faces `yaw`."""
    return np.array([math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)])


def as_array(values):
    """Isaac may hand back numpy or torch arrays; make them numpy."""
    if hasattr(values, "cpu"):
        values = values.cpu().numpy()
    return np.asarray(values, dtype=float)


def enable_extension(*names):
    """Enable the first extension that exists. Returns its name or None."""
    manager = omni.kit.app.get_app().get_extension_manager()
    for name in names:
        try:
            manager.set_extension_enabled_immediate(name, True)
            if manager.is_extension_enabled(name):
                return name
        except Exception:
            pass
    return None


def extension_folder(name):
    manager = omni.kit.app.get_app().get_extension_manager()
    try:
        return manager.get_extension_path(manager.get_enabled_extension_id(name))
    except Exception:
        return None


# --- Isaac core API, 5.x names first, 4.x names as a fallback -------------

enable_extension("isaacsim.core.api", "omni.isaac.core")
try:
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation, SingleXFormPrim
    from isaacsim.core.utils.stage import add_reference_to_stage, is_stage_loading, open_stage
    from isaacsim.core.utils.types import ArticulationAction
except ImportError:
    from omni.isaac.core import World
    from omni.isaac.core.articulations import Articulation as SingleArticulation
    from omni.isaac.core.prims import XFormPrim as SingleXFormPrim
    from omni.isaac.core.utils.stage import add_reference_to_stage, is_stage_loading, open_stage
    from omni.isaac.core.utils.types import ArticulationAction


# --- ROS 2 -----------------------------------------------------------------


def ros_help(bridge):
    folder = extension_folder(bridge or "isaacsim.ros2.bridge") or "<Isaac Sim folder>/exts/isaacsim.ros2.bridge"
    win = folder.replace("/", "\\")
    return f"""
Could not load ROS 2 (rclpy) inside Isaac Sim.

Do one of these in the terminal, then run this script again from it.
Set them only once per terminal.

1. Use the ROS 2 libraries that come with Isaac Sim (no ROS 2 install needed).
   Linux (use humble instead of jazzy on Ubuntu 22.04):
       export ROS_DISTRO=jazzy
       export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
       export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:{folder}/jazzy/lib
   Windows (Command Prompt):
       set ROS_DISTRO=humble
       set RMW_IMPLEMENTATION=rmw_fastrtps_cpp
       set PATH=%PATH%;{win}\\humble\\lib

2. Or use your own ROS 2 Jazzy or Humble install:
       source /opt/ros/jazzy/setup.bash      (or humble)

The Isaac Sim docs explain both, under "ROS 2 Installation".
"""


def load_ros():
    """Enable Isaac Sim's ROS 2 bridge and import rclpy and its messages.

    Returns a dict of modules and classes, or exits with help if it cannot.
    """
    bridge = enable_extension("isaacsim.ros2.bridge", "omni.isaac.ros2_bridge")
    simulation_app.update()
    try:
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import JointState, LaserScan
    except ImportError as error:
        print(ros_help(bridge), flush=True)
        say(f"(The error was: {error})")
        simulation_app.close()
        sys.exit(1)
    ros = {
        "rclpy": rclpy,
        "Node": Node,
        "Twist": Twist,
        "TwistStamped": TwistStamped,
        "TransformStamped": TransformStamped,
        "Odometry": Odometry,
        "JointState": JointState,
        "LaserScan": LaserScan,
        "JointTrajectory": None,
        "TFMessage": None,
    }
    try:
        from trajectory_msgs.msg import JointTrajectory

        ros["JointTrajectory"] = JointTrajectory
    except ImportError:
        say("trajectory_msgs is missing from this ROS 2, so the arm cannot be moved.")
    try:
        from tf2_msgs.msg import TFMessage

        ros["TFMessage"] = TFMessage
    except ImportError:
        pass
    return ros


# --- Loading the scene and the robot --------------------------------------


def open_scene(path):
    say(f"Opening the scene {path}")
    if not open_stage(path):
        say("Isaac Sim could not open the scene.")
        simulation_app.close()
        sys.exit(1)
    while is_stage_loading():
        simulation_app.update()


def import_robot_5x(urdf, fixed_base):
    """Isaac Sim 4.x and 5.x: the URDF import commands add it to the stage."""
    try:
        from isaacsim.asset.importer.urdf import _urdf
    except ImportError:
        from omni.importer.urdf import _urdf
    status, config = omni.kit.commands.execute("URDFCreateImportConfig")
    config.merge_fixed_joints = False  # keep every link, such as the lidar's
    config.fix_base = bool(fixed_base)
    config.collision_from_visuals = False
    config.make_default_prim = False  # the scene's /World stays the default
    config.create_physics_scene = False  # scene.usda has one
    config.import_inertia_tensor = True
    config.self_collision = False
    config.distance_scale = 1.0
    try:
        config.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
    except AttributeError:
        config.default_drive_type = 1  # position
    config.default_drive_strength = JOINT_STIFFNESS
    config.default_position_drive_damping = JOINT_DAMPING
    status, path = omni.kit.commands.execute(
        "URDFParseAndImportFile",
        urdf_path=urdf,
        import_config=config,
        get_articulation_root=False,
    )
    if not status or not path:
        raise RuntimeError("the URDF importer did not return a robot")
    return str(path)


def import_robot_6x(urdf, fixed_base, importer, importer_config, prim):
    """Isaac Sim 6.x and newer: convert to a USD file, then reference it."""
    out = tempfile.mkdtemp(prefix="robo_sim_robot_")
    config = importer_config(
        urdf_path=urdf,
        usd_path=out,
        merge_fixed_joints=False,
        collision_from_visuals=False,
        allow_self_collision=False,
        fix_base=bool(fixed_base),
        joint_target_type="position",
        override_joint_stiffness=JOINT_STIFFNESS,
        override_joint_damping=JOINT_DAMPING,
    )
    usd = importer(config).import_urdf()
    path = "/World/" + plain_name(prim)
    add_reference_to_stage(usd_path=usd, prim_path=path)
    return path


def import_robot(urdf, fixed_base, prim="robot"):
    """Adds the robot of `urdf` to the stage. Returns its prim path. In 6.x
    and newer it goes at /World/<prim>; in 5.x the importer names it after
    the robot in the URDF, which differs for each robot of the scene."""
    say(f"Importing the robot {urdf}")
    enable_extension("isaacsim.asset.importer.urdf", "omni.importer.urdf")
    try:
        from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
    except ImportError:
        return import_robot_5x(urdf, fixed_base)
    return import_robot_6x(urdf, fixed_base, URDFImporter, URDFImporterConfig, prim)


def find_articulation_root(stage, robot_path):
    for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_path)):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            return str(prim.GetPath())
    return robot_path


def find_link(stage, robot_path, name):
    """The prim of link `name` in the robot, preferring rigid bodies."""
    wanted = {name, plain_name(name)}
    found = None
    for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_path)):
        if prim.GetName() in wanted:
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                return prim
            found = found or prim
    return found


def lidar_offset(stage, robot_path, setup):
    """Where the lidar sits in the robot's base frame, as (x, y, z).

    Read once from the stage before the simulation starts, while it stands
    still; later the base pose from physics is enough to place it.
    """
    lidar = setup["lidar"]
    base = find_link(stage, robot_path, setup.get("base_link") or "")
    link = find_link(stage, robot_path, lidar.get("link") or "")
    if base is not None and link is not None:
        now = Usd.TimeCode.Default()
        base_m = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(now)
        link_m = UsdGeom.Xformable(link).ComputeLocalToWorldTransform(now)
        offset = (link_m * base_m.GetInverse()).ExtractTranslation()
        return np.array([offset[0], offset[1], offset[2]])
    say("Could not find the lidar link; using the lidar position from setup.json.")
    return np.array(lidar.get("xyz") or [0.0, 0.0, 0.0], dtype=float)


# --- Joints ---------------------------------------------------------------


def joint_index(robot):
    """Look up a joint's index by its URDF name or by Isaac's spelling of it."""
    index = {}
    for i, name in enumerate(robot.dof_names):
        index[name] = i
        index.setdefault(plain_name(name), i)
    return index


def find_joint(index, name):
    if name in index:
        return index[name]
    return index.get(plain_name(name))


def home_positions(robot, index, setup):
    positions = as_array(robot.get_joint_positions()).copy()
    for name, value in (setup.get("home") or {}).items():
        i = find_joint(index, name)
        if i is None:
            say(f"Home position for unknown joint {name} skipped.")
        else:
            positions[i] = float(value)
    return positions


def set_gains(robot, index, setup):
    n = robot.num_dof
    kps = np.full(n, JOINT_STIFFNESS)
    kds = np.full(n, JOINT_DAMPING)
    for name in setup.get("gripper_joints") or []:
        i = find_joint(index, name)
        if i is not None:
            kps[i] = GRIPPER_STIFFNESS
            kds[i] = GRIPPER_DAMPING
    try:
        robot.get_articulation_controller().set_gains(kps=kps, kds=kds)
    except Exception as error:
        say(f"Kept the importer's joint gains ({error}).")


# --- Following joint trajectories -----------------------------------------


def start_trajectory(state, msg):
    """Start following a trajectory_msgs/JointTrajectory from now on."""
    if not msg.points:
        return
    indices = []
    for name in msg.joint_names:
        i = find_joint(state["index"], name)
        if i is None:
            say(f"Trajectory names unknown joint {name}; ignored.")
            return
        indices.append(i)
    # It starts where the joints are told to be now, at time 0.
    times = [0.0]
    points = [state["targets"][indices].copy()]
    for point in msg.points:
        if len(point.positions) != len(indices):
            say("Trajectory point without a position for every joint; ignored.")
            return
        t = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
        times.append(max(t, times[-1]))
        points.append(np.array(point.positions, dtype=float))
    # A newer trajectory takes over the joints it names.
    names = set(indices)
    state["trajectories"] = [tr for tr in state["trajectories"] if not names & set(tr["indices"])]
    state["trajectories"].append(
        {"indices": indices, "times": times, "points": points, "start": state["sim_time"]}
    )


def follow_trajectories(state):
    """Move every target along its trajectory, interpolating linearly."""
    still_running = []
    for tr in state["trajectories"]:
        t = state["sim_time"] - tr["start"]
        times, points = tr["times"], tr["points"]
        if t >= times[-1]:
            state["targets"][tr["indices"]] = points[-1]
            continue
        k = 1
        while times[k] < t:
            k += 1
        span = times[k] - times[k - 1]
        a = 1.0 if span <= 0.0 else (t - times[k - 1]) / span
        state["targets"][tr["indices"]] = points[k - 1] + a * (points[k] - points[k - 1])
        still_running.append(tr)
    state["trajectories"] = still_running


# --- Moving the base ------------------------------------------------------
#
# The robot moves as one body, as in Robo-Sim's Gazebo export: wheels and
# legs do not push it. Each physics step the script reads where physics put
# the base, levels it (roll and pitch 0; z back at its start height unless
# it flies), and then sets its linear and angular velocity in the world
# frame from the latest cmd_vel. Physics then moves it by that velocity
# during the step, so walls and other objects still stop it. This was chosen
# over a kinematic base or setting the pose from our own sums, which would
# let the robot pass through walls. Drones have gravity turned off.


def drive_base(robot, state, setup):
    cmd = state["cmd"]
    fresh = time.monotonic() - state["cmd_time"] <= CMD_TIMEOUT
    if not fresh:
        if state["moving"]:
            say("No cmd_vel for 0.5 s: stopping.")
            state["moving"] = False
        cmd = (0.0, 0.0, 0.0, 0.0)
    limits = setup.get("limits") or {}
    forward = clamp(cmd[0], limits.get("forward", 0.0))
    sideways = clamp(cmd[1], limits.get("sideways", 0.0))
    up = clamp(cmd[2], limits.get("up", 0.0)) if state["flies"] else 0.0
    turn = clamp(cmd[3], limits.get("turn", 0.0))

    position, orientation = robot.get_world_pose()
    position = as_array(position)
    yaw = yaw_of(as_array(orientation))
    z = position[2] if state["flies"] else state["start_z"]
    robot.set_world_pose(position=np.array([position[0], position[1], z]), orientation=quat_of_yaw(yaw))
    c, s = math.cos(yaw), math.sin(yaw)
    robot.set_linear_velocity(np.array([forward * c - sideways * s, forward * s + sideways * c, up]))
    robot.set_angular_velocity(np.array([0.0, 0.0, turn]))


# --- Lidar ----------------------------------------------------------------


def ray(query, origin, direction, max_dist, robot_path):
    """Distance to the first thing a ray hits that is not the robot, or None."""
    skip = robot_path.rstrip("/") + "/"
    travelled = 0.0
    start = origin
    for _ in range(8):
        hit = query.raycast_closest(tuple(start), tuple(direction), max_dist - travelled)
        if not hit or not hit.get("hit"):
            return None
        d = float(hit.get("distance", 0.0))
        paths = (str(hit.get("collision", "")), str(hit.get("rigidBody", "")))
        if not any(p == robot_path or p.startswith(skip) for p in paths):
            return travelled + d
        # It hit the robot itself: carry on just past that point.
        step = d + 1e-3
        travelled += step
        start = start + direction * step
        if travelled >= max_dist:
            return None
    return None


def make_scan(ros, node, robot, state, setup):
    lidar = setup["lidar"]
    samples = max(int(lidar.get("samples", 360)), 1)
    fov = float(lidar.get("fov", 2.0 * math.pi))
    range_min = float(lidar.get("range_min", 0.1))
    range_max = float(lidar.get("range_max", 10.0))
    full_circle = fov >= 2.0 * math.pi - 1e-3
    step = fov / samples if full_circle or samples == 1 else fov / (samples - 1)

    position, orientation = robot.get_world_pose()
    yaw = yaw_of(as_array(orientation))
    c, s = math.cos(yaw), math.sin(yaw)
    off = state["lidar_offset"]
    origin = as_array(position) + np.array([c * off[0] - s * off[1], s * off[0] + c * off[1], off[2]])

    query = omni.physx.get_physx_scene_query_interface()
    ranges = []
    for k in range(samples):
        a = yaw - fov / 2.0 + k * step
        d = ray(query, origin, np.array([math.cos(a), math.sin(a), 0.0]), range_max, state["robot_path"])
        if d is None:
            ranges.append(float("inf"))
        elif d < range_min:
            ranges.append(float("-inf"))
        else:
            ranges.append(d)

    msg = ros["LaserScan"]()
    msg.header.stamp = node.get_clock().now().to_msg()
    link = lidar.get("link") or setup.get("base_link") or "base_link"
    msg.header.frame_id = (setup.get("frame_prefix") or "") + link
    msg.angle_min = -fov / 2.0
    msg.angle_max = -fov / 2.0 + step * (samples - 1)
    msg.angle_increment = step
    msg.time_increment = 0.0
    msg.scan_time = 1.0 / float(lidar.get("rate", 10.0))
    msg.range_min = range_min
    msg.range_max = range_max
    msg.ranges = ranges
    return msg


# --- Messages out ---------------------------------------------------------


def make_joint_states(ros, node, robot):
    msg = ros["JointState"]()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.name = list(robot.dof_names)
    msg.position = [float(v) for v in as_array(robot.get_joint_positions())]
    msg.velocity = [float(v) for v in as_array(robot.get_joint_velocities())]
    return msg


def make_odometry(ros, node, robot, base_frame, odom_frame="odom"):
    """nav_msgs/Odometry: pose in the scene's frame, twist in the robot's."""
    position, orientation = robot.get_world_pose()
    position, orientation = as_array(position), as_array(orientation)
    linear = as_array(robot.get_linear_velocity())
    angular = as_array(robot.get_angular_velocity())
    yaw = yaw_of(orientation)
    c, s = math.cos(yaw), math.sin(yaw)

    stamp = node.get_clock().now().to_msg()
    odom = ros["Odometry"]()
    odom.header.stamp = stamp
    odom.header.frame_id = odom_frame
    odom.child_frame_id = base_frame
    p = odom.pose.pose
    p.position.x, p.position.y, p.position.z = (float(v) for v in position)
    p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z = (float(v) for v in orientation)
    t = odom.twist.twist
    t.linear.x = float(c * linear[0] + s * linear[1])
    t.linear.y = float(-s * linear[0] + c * linear[1])
    t.linear.z = float(linear[2])
    t.angular.z = float(angular[2])

    tf = None
    if ros["TFMessage"] is not None:
        link = ros["TransformStamped"]()
        link.header.stamp = stamp
        link.header.frame_id = odom_frame
        link.child_frame_id = base_frame
        link.transform.translation.x = p.position.x
        link.transform.translation.y = p.position.y
        link.transform.translation.z = p.position.z
        link.transform.rotation = p.orientation
        tf = ros["TFMessage"](transforms=[link])
    return odom, tf


# --- ROS 2 node -----------------------------------------------------------


def make_node(ros):
    """A plain rclpy node, for every robot's subscriptions and publishers."""
    rclpy = ros["rclpy"]
    rclpy.init()
    return ros["Node"]("robo_sim_isaac")


def add_topics(ros, node, setup, state):
    """This robot's subscriptions and publishers on `node`."""
    topics = setup.get("topics") or {}
    pubs = {"joint_states": node.create_publisher(ros["JointState"], topic(topics["joint_states"]), 10)}

    if state["drives"]:
        stamped = bool(topics.get("cmd_vel_stamped"))

        def on_cmd_vel(msg):
            twist = msg.twist if stamped else msg
            state["cmd"] = (twist.linear.x, twist.linear.y, twist.linear.z, twist.angular.z)
            state["cmd_time"] = time.monotonic()
            if not state["moving"]:
                say("cmd_vel received: moving.")
                state["moving"] = True

        kind = ros["TwistStamped"] if stamped else ros["Twist"]
        node.create_subscription(kind, topic(topics["cmd_vel"]), on_cmd_vel, 10)
        pubs["odom"] = node.create_publisher(ros["Odometry"], topic(topics["odom"]), 10)
        if ros["TFMessage"] is not None:
            pubs["tf"] = node.create_publisher(ros["TFMessage"], "/tf", 10)

    if setup.get("lidar"):
        pubs["scan"] = node.create_publisher(ros["LaserScan"], topic(topics["scan"]), 10)

    if has_arm(setup) and ros["JointTrajectory"] is not None:
        for name in ("joint_trajectory", "gripper"):
            if topics.get(name):
                node.create_subscription(
                    ros["JointTrajectory"], topic(topics[name]), lambda msg: start_trajectory(state, msg), 10
                )
    return pubs


def has_arm(setup):
    """Whether the robot is an arm, or carries one."""
    return setup.get("kind") == "arm" or bool(setup.get("arm_joints"))


def print_topics(setup, state):
    topics = setup.get("topics") or {}
    out = [topic(topics["joint_states"])]
    if state["drives"]:
        out += [topic(topics["odom"]), "/tf"]
    if setup.get("lidar"):
        out.append(topic(topics["scan"]))
    say(f"Ready: {setup.get('name') or 'the robot'} publishes on ROS 2: " + ", ".join(out))
    if state["drives"]:
        kind = "TwistStamped" if topics.get("cmd_vel_stamped") else "Twist"
        say(f"Waiting for cmd_vel ({kind}) on {topic(topics['cmd_vel'])}")
    if has_arm(setup):
        names = [topic(topics[n]) for n in ("joint_trajectory", "gripper") if topics.get(n)]
        say("Waiting for joint trajectories on " + ", ".join(names))


# --- Main -----------------------------------------------------------------


def after_reset(robot, state, setup):
    """Put the joints at home and forget old commands, after every reset."""
    home = state["home"]
    robot.set_joint_positions(home)
    state["targets"] = home.copy()
    state["trajectories"] = []
    state["cmd"] = (0.0, 0.0, 0.0, 0.0)
    state["cmd_time"] = -1e9
    robot.apply_action(ArticulationAction(joint_positions=state["targets"]))


def place_robot(world, stage, setup):
    """Import one robot of setup.json and put it at its start. Returns its
    articulation and its state, which `ready_robot` completes after the
    world's reset."""
    kind = setup.get("kind", "mobile")
    fixed_base = bool(setup.get("fixed_base", kind == "arm"))
    urdf = os.path.join(HERE, setup.get("robot", "robot.urdf"))
    prim = setup.get("prim") or "robot"
    robot_path = import_robot(urdf, fixed_base, prim)
    start = list(setup.get("start") or [0.0, 0.0, 0.0, 0.0]) + [0.0] * 4
    SingleXFormPrim(robot_path).set_world_pose(
        position=np.array(start[:3], dtype=float), orientation=quat_of_yaw(float(start[3]))
    )

    state = {
        "robot_path": robot_path,
        "drives": kind in ("mobile", "legged", "drone") and not fixed_base,
        "flies": kind == "drone",
        "start_z": float(start[2]),
        "cmd": (0.0, 0.0, 0.0, 0.0),
        "cmd_time": -1e9,
        "moving": False,
        "trajectories": [],
        "sim_time": 0.0,
    }
    if setup.get("lidar"):
        state["lidar_offset"] = lidar_offset(stage, robot_path, setup)

    robot = SingleArticulation(prim_path=find_articulation_root(stage, robot_path), name=plain_name(prim))
    world.scene.add(robot)
    return robot, state


def ready_robot(robot, state, setup):
    """Joints at home, gains and gravity, once the world was reset."""
    state["index"] = joint_index(robot)
    state["home"] = home_positions(robot, state["index"], setup)
    robot.set_joints_default_state(positions=state["home"])
    set_gains(robot, state["index"], setup)
    if state["flies"]:
        robot.disable_gravity()
    after_reset(robot, state, setup)


def publish(ros, node, unit, now):
    """Send what is due of one robot."""
    robot, state, setup, pubs, due = unit["robot"], unit["state"], unit["setup"], unit["pubs"], unit["due"]
    if now >= due["joint_states"]:
        pubs["joint_states"].publish(make_joint_states(ros, node, robot))
        due["joint_states"] = now + 1.0 / JOINT_STATE_RATE
    if "odom" in pubs and now >= due["odom"]:
        prefix = setup.get("frame_prefix") or ""
        base_frame = prefix + (setup.get("base_link") or "base_link")
        odom, tf = make_odometry(ros, node, robot, base_frame, prefix + "odom")
        pubs["odom"].publish(odom)
        if tf is not None and "tf" in pubs:
            pubs["tf"].publish(tf)
        due["odom"] = now + 1.0 / ODOM_RATE
    if "scan" in pubs and now >= due["scan"]:
        pubs["scan"].publish(make_scan(ros, node, robot, state, setup))
        lidar_rate = float((setup.get("lidar") or {}).get("rate", 10.0))
        due["scan"] = now + 1.0 / lidar_rate


def main():
    first = load_setup()
    # The scene's other robots, if it has any, come after the first one.
    setups = [first] + list(first.get("others") or [])
    ros = load_ros()

    open_scene(os.path.join(HERE, first.get("scene", "scene.usda")))
    world = World(stage_units_in_meters=1.0, physics_dt=STEP, rendering_dt=STEP)
    stage = omni.usd.get_context().get_stage()

    units = []
    for setup in setups:
        robot, state = place_robot(world, stage, setup)
        units.append({"setup": setup, "robot": robot, "state": state})
    world.reset()
    for unit in units:
        ready_robot(unit["robot"], unit["state"], unit["setup"])

    node = make_node(ros)
    for unit in units:
        unit["pubs"] = add_topics(ros, node, unit["setup"], unit["state"])
        unit["due"] = {"joint_states": 0.0, "odom": 0.0, "scan": 0.0}
        print_topics(unit["setup"], unit["state"])
    say("To drive it from Robo-Sim, run zenoh-bridge-ros2dds and connect under Real robot.")

    reset_needed = False
    clock = None  # (wall time, sim time) when the pacing started

    try:
        while simulation_app.is_running():
            playing = world.is_playing()
            if playing and not reset_needed:
                for unit in units:
                    robot, state = unit["robot"], unit["state"]
                    state["sim_time"] = world.current_time
                    if state["drives"]:
                        drive_base(robot, state, unit["setup"])
                    follow_trajectories(state)
                    robot.apply_action(ArticulationAction(joint_positions=state["targets"]))

            world.step(render=not args.headless)
            for _ in range(5 * len(units)):
                ros["rclpy"].spin_once(node, timeout_sec=0.0)

            if world.is_stopped():
                reset_needed = True
                clock = None
                continue
            if not world.is_playing():
                clock = None
                continue
            if reset_needed:
                # Play was pressed again after Stop in the window.
                world.reset()
                for unit in units:
                    after_reset(unit["robot"], unit["state"], unit["setup"])
                    if unit["state"]["flies"]:
                        unit["robot"].disable_gravity()
                reset_needed = False
                continue

            now = world.current_time
            for unit in units:
                publish(ros, node, unit, now)

            # Keep simulated time in step with the clock on the wall, so
            # speeds and the cmd_vel timeout mean the same as on a real robot.
            wall = time.monotonic()
            if clock is None:
                clock = (wall, now)
            ahead = (now - clock[1]) - (wall - clock[0])
            if ahead > 0.0:
                time.sleep(ahead)
            elif ahead < -0.25:
                clock = (wall, now)  # running slower than real time: carry on
    except KeyboardInterrupt:
        say("Stopping.")
    finally:
        try:
            node.destroy_node()
            ros["rclpy"].shutdown()
        except Exception:
            pass
        simulation_app.close()


if __name__ == "__main__":
    main()
