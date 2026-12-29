//! The simulated robots. Each one does what a real robot's own controller
//! does: it turns a `Command` into motor forces.

mod arm;
mod drone;
mod legged;
mod mobile;

pub(crate) use arm::{ArmSim, CARRIER, TOOL, groups_of};
pub use arm::{Stroke, ToolView};
pub(crate) use drone::DroneSim;
pub(crate) use legged::LeggedSim;
pub(crate) use mobile::MobileSim;

use anyhow::{Context, bail};
use rapier3d::prelude::*;
use robo_msgs::{Arm, Command, RangeSensor, Twist};

/// Marks the first robot's own colliders, which its laser scanner does not
/// see. The other robots' marks follow, `NEXT_ROBOT` apart: see `robot_mark`.
pub(crate) const ROBOT: u128 = 1;
/// How far apart the marks of the robots in a simulation are.
const NEXT_ROBOT: u128 = 16;
/// Marks what a gripper holds.
pub(crate) const HELD: u128 = 2;
/// Marks things made of metal, which a magnet takes.
pub(crate) const METAL: u128 = 3;
/// Marks the fences around the floor and the lid above it: they keep the
/// robot, and what it pushes, in the scene. No sensor sees them, and they
/// are not drawn.
pub(crate) const FENCE: u128 = 4;

/// The mark of the `i`th robot's colliders: `ROBOT` for the first.
pub(crate) fn robot_mark(i: usize) -> u128 {
    ROBOT + NEXT_ROBOT * i as u128
}

/// Whether `mark` is that of a robot's collider, of any robot.
pub(crate) fn is_robot(mark: u128) -> bool {
    mark % NEXT_ROBOT == ROBOT
}

/// Like real drivers, robots stop when no command came for this long.
const COMMAND_TIMEOUT: f64 = 0.5;

pub(crate) type Colors = Vec<(ColliderHandle, [f32; 3])>;

const BODY: [f32; 3] = [0.93, 0.55, 0.15];
const DARK: [f32; 3] = [0.12, 0.13, 0.15];
const LIGHT: [f32; 3] = [0.85, 0.87, 0.90];

pub(crate) enum Robot {
    Mobile(MobileSim),
    Drone(DroneSim),
    Arm(ArmSim),
    Legged(LeggedSim),
}

impl Robot {
    pub fn command(&mut self, cmd: &Command, now: f64) -> anyhow::Result<()> {
        // The arm's commands go to the arm, also to one that a robot carries.
        if !matches!(cmd, Command::Velocity(_))
            && let Some(arm) = self.arm_mut()
        {
            match cmd {
                Command::Trajectory(t) => arm.follow(t, now)?,
                Command::Gripper(close) => arm.grip(*close)?,
                Command::UseTool(name) => arm.use_tool(*name)?,
                _ => bail!("this robot does not understand that kind of command"),
            }
            return Ok(());
        }
        match (self, cmd) {
            (Robot::Mobile(r), Command::Velocity(t)) => r.cmd = (finite(t)?, now),
            (Robot::Legged(r), Command::Velocity(t)) => r.cmd = (finite(t)?, now),
            (Robot::Drone(r), Command::Velocity(t)) => r.cmd = Some((finite(t)?, now)),
            _ => bail!("this robot does not understand that kind of command"),
        }
        Ok(())
    }

    /// Applies the motors. Runs before every physics step. `speed_up` is
    /// how fast wheels speed up, in m/s per second: 0 for the usual.
    pub fn actuate(&mut self, world: &mut PhysicsWorld, now: f64, speed_up: f64) {
        match self {
            Robot::Mobile(r) => r.actuate(world, now, speed_up),
            Robot::Drone(r) => r.actuate(world, now),
            Robot::Arm(r) => r.actuate(world, now),
            Robot::Legged(r) => r.actuate(world, now),
        }
        if !matches!(self, Robot::Arm(_))
            && let Some(arm) = self.arm_mut()
        {
            arm.actuate(world, now);
        }
    }

    /// An arm robot's arm, or the arm that a robot carries.
    pub fn arm(&self) -> Option<&ArmSim> {
        match self {
            Robot::Arm(r) => Some(r),
            Robot::Mobile(r) => r.arm.as_ref(),
            Robot::Legged(r) => r.arm.as_ref(),
            Robot::Drone(_) => None,
        }
    }

    pub fn arm_mut(&mut self) -> Option<&mut ArmSim> {
        match self {
            Robot::Arm(r) => Some(r),
            Robot::Mobile(r) => r.arm.as_mut(),
            Robot::Legged(r) => r.arm.as_mut(),
            Robot::Drone(_) => None,
        }
    }

    /// Only the arm that a wheeled or walking robot carries.
    pub fn carried(&self) -> Option<&ArmSim> {
        match self {
            Robot::Arm(_) => None,
            _ => self.arm(),
        }
    }

    /// The body whose pose is the robot's pose, and its height above the point
    /// that the pose is reported for.
    pub fn base(&self) -> (RigidBodyHandle, f32) {
        match self {
            Robot::Mobile(r) => (r.body, r.height),
            Robot::Drone(r) => (r.body, 0.0),
            Robot::Arm(r) => (r.base, 0.0),
            Robot::Legged(r) => (r.body, r.height),
        }
    }

    /// Every body that moves along with the base, the arm that it carries
    /// included.
    pub fn bodies(&self, world: &PhysicsWorld) -> Vec<RigidBodyHandle> {
        let mut all = match self {
            Robot::Mobile(r) => {
                let wheels = r.wheels.iter().filter_map(|w| world.impulse_joints.get(*w));
                wheels.map(|j| j.body2()).chain([r.body]).collect()
            }
            Robot::Drone(r) => vec![r.body],
            Robot::Legged(r) => vec![r.body],
            // Arms are bolted down.
            Robot::Arm(_) => return Vec::new(),
        };
        all.extend(self.carried().into_iter().flat_map(ArmSim::bodies));
        all
    }

    pub fn ranges(&self) -> &[RangeSensor] {
        match self {
            Robot::Mobile(r) => &r.cfg.ranges,
            Robot::Drone(r) => &r.cfg.ranges,
            Robot::Legged(r) => &r.cfg.ranges,
            Robot::Arm(_) => &[],
        }
    }
}

/// The arm that a robot carries, if its file gives one, bolted to `body`,
/// whose centre is `height` above the floor below it.
fn carry(
    arm: Option<&Arm>,
    world: &mut PhysicsWorld,
    body: RigidBodyHandle,
    height: f32,
) -> anyhow::Result<Option<ArmSim>> {
    let Some(arm) = arm else {
        return Ok(None);
    };
    let [x, y, z] = arm.mount.map(|v| v as f32);
    let turn = Rotation::from_rotation_z(arm.mount_yaw.to_radians() as f32);
    let mount = Pose::from_parts(Vector::new(x, y, z - height), turn);
    let carried = ArmSim::carried(arm, world, body, mount);
    let carried = carried.context("in the arm that the robot carries")?;
    Ok(Some(carried))
}

fn finite(t: &Twist) -> anyhow::Result<Twist> {
    anyhow::ensure!(
        t.linear.iter().chain(&t.angular).all(|v| v.is_finite()),
        "the command contains invalid numbers"
    );
    Ok(*t)
}

/// Without fresh commands, robots on the ground stop.
fn fresh(cmd: &(Twist, f64), now: f64) -> Twist {
    if now - cmd.1 < COMMAND_TIMEOUT {
        cmd.0
    } else {
        Twist::default()
    }
}

/// Moves a body over the floor in any direction, as fast as its grip allows.
fn push(body: &mut RigidBody, vx: f32, vy: f32, turn: f32) {
    let mass = body.mass();
    let inertia = body.mass_properties().local_mprops.principal_inertia().z;
    let want = *body.rotation() * Vector::new(vx, vy, 0.0);
    let mut force = (want - body.linvel()) * 12.0;
    force.z = 0.0;
    let grip = force.clamp_length_max(4.0);
    let twist = ((turn - body.angvel().z) * 12.0).clamp(-8.0, 8.0);
    body.reset_forces(true);
    body.reset_torques(true);
    body.add_force(grip * mass, true);
    body.add_torque(Vector::Z * twist * inertia, true);
}
