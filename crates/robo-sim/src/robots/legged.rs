//! Robot dogs and humanoids.

use super::{ArmSim, BODY, CARRIER, Colors, ROBOT, carry, fresh, push};
use crate::STEPS_PER_SECOND;
use rapier3d::prelude::*;
use robo_msgs::{Legged, Twist};

/// How much of its height a walking robot loses when it sits.
const SIT_DROP: f32 = 0.4;
/// How fast its body goes down and up again, in m/s.
const SIT_SPEED: f32 = 0.15;

/// A walking robot with its own balance controller, which takes velocity
/// commands. Only the motion of the body is simulated, not the steps.
pub(crate) struct LeggedSim {
    pub(super) cfg: Legged,
    pub(super) body: RigidBodyHandle,
    /// The body's own shape, which is lower while it sits.
    shape: ColliderHandle,
    pub(super) height: f32,
    /// Whether it is to sit, and how far its body has gone down for it, in
    /// metres.
    sit: bool,
    sunk: f32,
    pub(super) cmd: (Twist, f64),
    /// The arm that it carries, if any.
    pub(crate) arm: Option<ArmSim>,
}

impl LeggedSim {
    pub fn new(
        cfg: &Legged,
        world: &mut PhysicsWorld,
        start: [f32; 3],
        colors: &mut Colors,
    ) -> anyhow::Result<Self> {
        let [l, w, h] = cfg.size.map(|s| s as f32);
        let height = h / 2.0;
        let (body, shape) = world.insert(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(start[0], start[1], height))
                .rotation(Vector::Z * start[2])
                .enabled_rotations(false, false, true)
                .can_sleep(false),
            ColliderBuilder::cuboid(l / 2.0, w / 2.0, height)
                .mass(cfg.mass as f32)
                .friction(0.0)
                .friction_combine_rule(CoefficientCombineRule::Min)
                .user_data(ROBOT)
                .collision_groups(CARRIER),
        );
        colors.push((shape, BODY));
        Ok(Self {
            cfg: cfg.clone(),
            body,
            shape,
            height,
            sit: false,
            sunk: 0.0,
            cmd: (Twist::default(), f64::NEG_INFINITY),
            arm: carry(cfg.arm.as_ref(), world, body, height)?,
        })
    }

    /// Sits down if `sit`, else stands up, step by step.
    pub(crate) fn sit(&mut self, sit: bool) {
        self.sit = sit;
    }

    /// Whether it sits, or is sitting down.
    pub(crate) fn sits(&self) -> bool {
        self.sit
    }

    /// How far its body goes down for `sit`.
    fn low(&self) -> f32 {
        if self.sit {
            SIT_DROP * 2.0 * self.height
        } else {
            0.0
        }
    }

    /// How far its body has gone down to sit, in metres.
    pub(crate) fn sunk(&self) -> f32 {
        self.sunk
    }

    /// Its own shape, and how much of its full height that has now, from 0
    /// to 1: less while it sits.
    pub(crate) fn squash(&self) -> (ColliderHandle, f32) {
        (self.shape, 1.0 - self.sunk / (2.0 * self.height))
    }

    /// Whether it has sat down or stood up, as `sit` asked.
    pub(crate) fn settled(&self) -> bool {
        (self.sunk - self.low()).abs() < 1e-6
    }

    /// Its shape gets lower while it sits, so that the body sinks with
    /// everything on it, and higher again when it stands up.
    fn bend(&mut self, world: &mut PhysicsWorld) {
        let low = self.low();
        let step = SIT_SPEED / STEPS_PER_SECOND as f32;
        self.sunk = if low > self.sunk {
            (self.sunk + step).min(low)
        } else {
            (self.sunk - step).max(low)
        };
        let [l, w, _] = self.cfg.size.map(|s| s as f32);
        let half = self.height - self.sunk / 2.0;
        let shape = &mut world.colliders[self.shape];
        shape.set_shape(SharedShape::cuboid(l / 2.0, w / 2.0, half));
        shape.set_translation_wrt_parent(Vector::new(0.0, 0.0, self.sunk / 2.0));
        world.bodies[self.body].wake_up(true);
    }

    pub(super) fn actuate(&mut self, world: &mut PhysicsWorld, now: f64) {
        if !self.settled() {
            self.bend(world);
        }
        // It does not walk while it sits, or sits down, or gets up.
        let cmd = if self.sit || self.sunk > 0.0 {
            Twist::default()
        } else {
            fresh(&self.cmd, now)
        };
        let [vx, vy, _] = cmd.linear.map(|v| v as f32);
        push(&mut world.bodies[self.body], vx, vy, cmd.angular[2] as f32);
    }
}
