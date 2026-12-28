//! Robot dogs and humanoids.

use super::{ArmSim, BODY, CARRIER, Colors, ROBOT, carry, fresh, push};
use rapier3d::prelude::*;
use robo_msgs::{Legged, Twist};

/// A walking robot with its own balance controller, which takes velocity
/// commands. Only the motion of the body is simulated, not the steps.
pub(crate) struct LeggedSim {
    pub(super) cfg: Legged,
    pub(super) body: RigidBodyHandle,
    pub(super) height: f32,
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
            height,
            cmd: (Twist::default(), f64::NEG_INFINITY),
            arm: carry(cfg.arm.as_ref(), world, body, height)?,
        })
    }

    pub(super) fn actuate(&mut self, world: &mut PhysicsWorld, now: f64) {
        let cmd = fresh(&self.cmd, now);
        let [vx, vy, _] = cmd.linear.map(|v| v as f32);
        push(&mut world.bodies[self.body], vx, vy, cmd.angular[2] as f32);
    }
}
