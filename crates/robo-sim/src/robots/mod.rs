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

use crate::STEPS_PER_SECOND;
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
/// Marks the uneven ground of a scene's `[terrain]`, which 2D laser scanners
/// do not take for a wall where it is gentle enough to drive on.
pub(crate) const GROUND: u128 = 5;

/// The mark of the `i`th robot's colliders: `ROBOT` for the first.
pub(crate) fn robot_mark(i: usize) -> u128 {
    ROBOT + NEXT_ROBOT * i as u128
}

/// Whether `mark` is that of a robot's collider, of any robot.
pub(crate) fn is_robot(mark: u128) -> bool {
    mark % NEXT_ROBOT == ROBOT
}

/// What a robot says to a command that it does not understand.
const UNKNOWN: &str = "this robot does not understand that kind of command";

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
        // The arm's commands go to the arm, also to one that a robot carries,
        // and a trajectory for another arm that it carries to that one.
        let k = self.arm_for(cmd);
        if !matches!(cmd, Command::Velocity(_))
            && let Some(arm) = self.arm_at_mut(k)
        {
            match cmd {
                Command::Trajectory(t) => arm.follow(t, now)?,
                Command::Gripper(close) => arm.grip(*close)?,
                Command::UseTool(name) => arm.use_tool(*name)?,
                _ => bail!(UNKNOWN),
            }
            return Ok(());
        }
        match (self, cmd) {
            (Robot::Mobile(r), Command::Velocity(t)) => r.cmd = (finite(t)?, now),
            (Robot::Legged(r), Command::Velocity(t)) => r.cmd = (finite(t)?, now),
            (Robot::Drone(r), Command::Velocity(t)) => r.cmd = Some((finite(t)?, now)),
            _ => bail!(UNKNOWN),
        }
        Ok(())
    }

    /// Whether the robot would take `cmd` now, with the same error as
    /// `command` if not, but without taking it: for commands that arrive
    /// later.
    pub fn check(&self, cmd: &Command) -> anyhow::Result<()> {
        if !matches!(cmd, Command::Velocity(_))
            && let Some(arm) = self.arm_at(self.arm_for(cmd))
        {
            return match cmd {
                Command::Trajectory(t) => arm.plan(t).map(drop),
                Command::Gripper(_) => arm.can_grip(),
                Command::UseTool(name) => arm.tool_index(*name).map(drop),
                _ => bail!(UNKNOWN),
            };
        }
        match (self, cmd) {
            (Robot::Mobile(_) | Robot::Legged(_) | Robot::Drone(_), Command::Velocity(t)) => {
                finite(t).map(drop)
            }
            _ => bail!(UNKNOWN),
        }
    }

    /// Forgets the command it was given and how fast it was told to go, as
    /// after it was picked up and put down: it sets off slowly again.
    pub fn halt(&mut self) {
        match self {
            Robot::Mobile(r) => r.halt(),
            Robot::Drone(r) => r.halt(),
            Robot::Legged(r) => r.halt(),
            // Its joints keep their aim.
            Robot::Arm(_) => {}
        }
    }

    /// Applies the motors. Runs before every physics step. `speed_up` is
    /// how fast a robot that drives, walks or flies speeds up, in m/s per
    /// second: 0 for the usual of its kind. Arms do not use it. `clear`:
    /// for a robot on the ground that keeps clear, the room ahead and behind
    /// and how far to keep clear, in metres: see `kept_clear`.
    pub fn actuate(
        &mut self,
        world: &mut PhysicsWorld,
        now: f64,
        speed_up: f64,
        clear: Option<([f64; 2], f64)>,
    ) {
        match self {
            Robot::Mobile(r) => r.actuate(world, now, speed_up, clear),
            Robot::Drone(r) => r.actuate(world, now, speed_up),
            Robot::Arm(r) => r.actuate(world, now),
            Robot::Legged(r) => r.actuate(world, now, speed_up, clear),
        }
        if !matches!(self, Robot::Arm(_))
            && let Some(arm) = self.arm_mut()
        {
            arm.actuate(world, now);
        }
        for arm in self.more_arms_mut() {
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

    /// The arms that a wheeled or walking robot carries beside its first.
    pub fn more_arms(&self) -> &[ArmSim] {
        match self {
            Robot::Mobile(r) => &r.more_arms,
            Robot::Legged(r) => &r.more_arms,
            Robot::Drone(_) | Robot::Arm(_) => &[],
        }
    }

    fn more_arms_mut(&mut self) -> &mut [ArmSim] {
        match self {
            Robot::Mobile(r) => &mut r.more_arms,
            Robot::Legged(r) => &mut r.more_arms,
            Robot::Drone(_) | Robot::Arm(_) => &mut [],
        }
    }

    /// Every arm of the robot: its first, then the others that it carries.
    pub fn arms(&self) -> impl Iterator<Item = &ArmSim> {
        self.arm().into_iter().chain(self.more_arms())
    }

    /// The `k`th of `arms`: 0 for the first.
    pub fn arm_at(&self, k: usize) -> Option<&ArmSim> {
        match k {
            0 => self.arm(),
            _ => self.more_arms().get(k - 1),
        }
    }

    pub fn arm_at_mut(&mut self, k: usize) -> Option<&mut ArmSim> {
        match k {
            0 => self.arm_mut(),
            _ => self.more_arms_mut().get_mut(k - 1),
        }
    }

    /// Which of `arms` a command is for: a trajectory whose joints are
    /// called "<arm name>/<joint>" is for that one of the other arms that
    /// the robot carries; everything else is for the first.
    fn arm_for(&self, cmd: &Command) -> usize {
        let Command::Trajectory(t) = cmd else {
            return 0;
        };
        let Some((arm, _)) = t.joint_names.first().and_then(|n| n.split_once('/')) else {
            return 0;
        };
        (self.more_arms().iter())
            .position(|a| a.name() == arm)
            .map_or(0, |k| k + 1)
    }

    /// Where the link called `name` of any of its arms is now, as
    /// `ArmSim::frame` finds it: "tool" or "Link6" on the first arm,
    /// "left/tool" or "left/Link6" on the one called "left".
    pub fn arm_frame(&self, world: &PhysicsWorld, name: &str) -> Option<Pose> {
        self.arms().find_map(|a| a.frame(world, name))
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
        all.extend(self.more_arms().iter().flat_map(ArmSim::bodies));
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

/// The arms that a robot carries beside its first, each bolted to `body` as
/// `carry` bolts the first, and called by its name.
fn carry_more(
    arms: &[Arm],
    world: &mut PhysicsWorld,
    body: RigidBodyHandle,
    height: f32,
) -> anyhow::Result<Vec<ArmSim>> {
    let mut out = Vec::with_capacity(arms.len());
    for arm in arms {
        let carried = carry(Some(arm), world, body, height);
        let carried = carried.with_context(|| format!("in the arm '{}'", arm.name))?;
        out.extend(carried.map(|a| a.call(&arm.name)));
    }
    Ok(out)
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

/// `twist` slowed down, as the robot's driver slows it, for the room ahead
/// and behind in `clear`, with how far to keep clear, in metres. As it is
/// without `clear`. Applied in every step, so that a robot that drives
/// towards a wall slows down as it comes nearer.
fn kept_clear(twist: Twist, clear: Option<([f64; 2], f64)>) -> Twist {
    match clear {
        Some((room, keep)) => robo_msgs::clear::slowed(twist, room, keep).0,
        None => twist,
    }
}

/// Brings `going`, the velocity that the robot is told to reach now, in m/s,
/// towards `want` and returns it. While it speeds up, it gets there no faster
/// than `speed_up`, in m/s per second; it slows down at once. Told to go
/// back, or sideways, it stops at once and speeds up from there, as the
/// wheels of a robot on two driven wheels do. With `speed_up` 0 it is `want`
/// at once, so the robot speeds up as fast as its kind always did.
fn ramp<const N: usize>(going: &mut [f32; N], want: [f32; N], speed_up: f64) -> [f32; N] {
    let along: f32 = want.iter().zip(going.iter()).map(|(a, b)| a * b).sum();
    if along <= 0.0 {
        *going = [0.0; N];
    }
    let gap: [f32; N] = std::array::from_fn(|i| want[i] - going[i]);
    let faster = length(&want) > length(going);
    let most = speed_up as f32 / STEPS_PER_SECOND as f32;
    if speed_up > 0.0 && faster && length(&gap) > most {
        let share = most / length(&gap);
        for (g, d) in going.iter_mut().zip(gap) {
            *g += d * share;
        }
    } else {
        *going = want;
    }
    *going
}

fn length(v: &[f32]) -> f32 {
    v.iter().map(|x| x * x).sum::<f32>().sqrt()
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

#[cfg(test)]
mod tests {
    use super::*;

    /// With `speed_up` 0 it is told exactly what it was told, as always.
    #[test]
    fn no_speed_up_changes_nothing() {
        let mut going = [0.0; 3];
        for want in [[0.5, -0.2, 0.1], [1e-7, 3.0, -2.0], [0.0; 3]] {
            let told = ramp(&mut going, want, 0.0);
            assert_eq!(told.map(f32::to_bits), want.map(f32::to_bits));
        }
    }

    /// It speeds up no faster than `speed_up`, and slows down at once. Told
    /// to go back, it stops at once and speeds up again from there.
    #[test]
    fn it_speeds_up_slowly_and_slows_down_at_once() {
        let step = 2.0 / STEPS_PER_SECOND as f32;
        let mut going = [0.0; 2];
        let told = ramp(&mut going, [0.3, 0.4], 2.0);
        assert!((length(&told) - step).abs() < 1e-6, "{told:?}");
        // In the direction it was told.
        assert!((told[0] * 0.4 - told[1] * 0.3).abs() < 1e-7, "{told:?}");
        for _ in 0..STEPS_PER_SECOND {
            ramp(&mut going, [0.3, 0.4], 2.0);
        }
        assert_eq!(going, [0.3, 0.4]);
        assert_eq!(ramp(&mut going, [0.1, 0.0], 2.0), [0.1, 0.0]);
        let told = ramp(&mut going, [-0.5, 0.0], 2.0);
        assert!((told[0] + step).abs() < 1e-6 && told[1] == 0.0, "{told:?}");
    }
}
