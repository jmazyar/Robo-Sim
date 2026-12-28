//! The simulated robots. Each one does what a real robot's own controller
//! does: it turns a `Command` into motor forces.

mod arm;
mod drone;
mod legged;
mod mobile;

pub(crate) use arm::ArmSim;
pub use arm::{Stroke, ToolView};
pub(crate) use drone::DroneSim;
pub(crate) use legged::LeggedSim;
pub(crate) use mobile::MobileSim;

use anyhow::bail;
use rapier3d::prelude::*;
use robo_msgs::{Command, RangeSensor, Twist};

/// Marks the robot's own colliders, which its laser scanner does not see.
pub(crate) const ROBOT: u128 = 1;
/// Marks what a gripper holds.
pub(crate) const HELD: u128 = 2;
/// Marks things made of metal, which a magnet takes.
pub(crate) const METAL: u128 = 3;
/// Marks the fences around the floor and the lid above it: they keep the
/// robot, and what it pushes, in the scene. No sensor sees them, and they
/// are not drawn.
pub(crate) const FENCE: u128 = 4;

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
        match (self, cmd) {
            (Robot::Mobile(r), Command::Velocity(t)) => r.cmd = (finite(t)?, now),
            (Robot::Legged(r), Command::Velocity(t)) => r.cmd = (finite(t)?, now),
            (Robot::Drone(r), Command::Velocity(t)) => r.cmd = Some((finite(t)?, now)),
            (Robot::Arm(r), Command::Trajectory(t)) => r.follow(t, now)?,
            (Robot::Arm(r), Command::Gripper(close)) => r.grip(*close)?,
            (Robot::Arm(r), Command::UseTool(name)) => r.use_tool(*name)?,
            _ => bail!("this robot does not understand that kind of command"),
        }
        Ok(())
    }

    /// Applies the motors. Runs before every physics step.
    pub fn actuate(&mut self, world: &mut PhysicsWorld, now: f64) {
        match self {
            Robot::Mobile(r) => r.actuate(world, now),
            Robot::Drone(r) => r.actuate(world, now),
            Robot::Arm(r) => r.actuate(world, now),
            Robot::Legged(r) => r.actuate(world, now),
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

    /// Every body that moves along with the base.
    pub fn bodies(&self, world: &PhysicsWorld) -> Vec<RigidBodyHandle> {
        match self {
            Robot::Mobile(r) => {
                let wheels = r.wheels.iter().filter_map(|w| world.impulse_joints.get(*w));
                wheels.map(|j| j.body2()).chain([r.body]).collect()
            }
            Robot::Drone(r) => vec![r.body],
            Robot::Legged(r) => vec![r.body],
            // Arms are bolted down.
            Robot::Arm(_) => Vec::new(),
        }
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
