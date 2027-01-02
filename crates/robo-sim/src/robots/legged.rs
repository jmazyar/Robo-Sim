//! Robot dogs and humanoids.

use super::{ArmSim, BODY, CARRIER, Colors, ROBOT, carry, carry_more, fresh, push, ramp};
use crate::STEPS_PER_SECOND;
use rapier3d::prelude::*;
use robo_msgs::{Legged, Twist};
use std::f32::consts::PI;

/// How fast its body goes down and up again, in m/s.
const SIT_SPEED: f32 = 0.15;
/// Closer than this, in metres, it has sat down or stood up.
const CLOSE: f32 = 1e-6;
/// How much of the way to the slope of the ground its body tilts in each
/// physics step, so that it tilts smoothly.
const TILT_SHARE: f32 = 0.1;
/// The steepest that its body tilts with the ground: tan 35°. Steeper is a
/// step or an edge under it, not a slope.
const MOST_SLOPE: f32 = 0.7;
/// How far below its body's bottom it feels for the ground, in metres.
const FEEL_DOWN: f32 = 1.0;
/// Ground this near below its body's bottom, in metres, holds it.
const ON_GROUND: f32 = 0.05;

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
    /// Whether its shape is turned half a turn, which leaves the box as it
    /// is: see `bend`.
    turned: bool,
    pub(super) cmd: (Twist, f64),
    /// How fast it is told to walk now, ahead and to the left, in m/s: see
    /// `ramp`.
    going: [f32; 2],
    /// The arm that it carries, if any.
    pub(crate) arm: Option<ArmSim>,
    /// The arms that it carries beside that one.
    pub(crate) more_arms: Vec<ArmSim>,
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
            turned: false,
            cmd: (Twist::default(), f64::NEG_INFINITY),
            going: [0.0; 2],
            arm: carry(cfg.arm.as_ref(), world, body, height)?,
            more_arms: carry_more(&cfg.more_arms, world, body, height)?,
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

    /// How far its body goes down for `sit`: its file's `sit_drop`, as for
    /// the real robot, or else a share of its height.
    fn low(&self) -> f32 {
        if self.sit {
            self.cfg.sitting_drop() as f32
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
        (self.sunk - self.low()).abs() < CLOSE
    }

    /// Its shape gets lower while it sits, so that the body sinks with
    /// everything on it, and higher again when it stands up.
    fn bend(&mut self, world: &mut PhysicsWorld) {
        let low = self.low();
        let step = SIT_SPEED / STEPS_PER_SECOND as f32;
        let next = if low > self.sunk {
            (self.sunk + step).min(low)
        } else {
            (self.sunk - step).max(low)
        };
        // Steps in f32 do not add up to `low` exactly, and stopping a little
        // short would leave it a little down for good.
        let there = (low - next).abs() < CLOSE;
        self.sunk = if there { low } else { next };
        let [l, w, _] = self.cfg.size.map(|s| s as f32);
        let half = self.height - self.sunk / 2.0;
        // The contacts keep their points on the shape while it only moves
        // up or down, also when its size changed: on the old bottom, which
        // holds the body above the floor while it sits down, and lets it
        // sink into the floor while it gets up. Half a turn, which leaves
        // the box as it is, moves those points away, so that they are found
        // anew on the new shape.
        self.turned = !self.turned;
        let turn = if self.turned { PI } else { 0.0 };
        let shape = &mut world.colliders[self.shape];
        shape.set_shape(SharedShape::cuboid(l / 2.0, w / 2.0, half));
        shape.set_translation_wrt_parent(Vector::new(0.0, 0.0, self.sunk / 2.0));
        shape.set_rotation_wrt_parent(Vector::Z * turn);
        world.bodies[self.body].wake_up(true);
    }

    /// `speed_up`: how fast its body speeds up, in m/s per second, or 0 for
    /// as fast as its grip allows, about 4 m/s per second. Its turning does
    /// not change.
    /// `clear`: see `Robot::actuate`.
    pub(super) fn actuate(
        &mut self,
        world: &mut PhysicsWorld,
        now: f64,
        speed_up: f64,
        clear: Option<([f64; 2], f64)>,
    ) {
        if !self.settled() {
            self.bend(world);
        }
        // It does not walk while it sits, or sits down, or gets up.
        let cmd = if self.sit || !self.settled() {
            Twist::default()
        } else {
            super::kept_clear(fresh(&self.cmd, now), clear)
        };
        let [vx, vy, _] = cmd.linear.map(|v| v as f32);
        let [vx, vy] = ramp(&mut self.going, [vx, vy], speed_up);
        push(&mut world.bodies[self.body], vx, vy, cmd.angular[2] as f32);
        self.follow_ground(world);
    }

    /// Its body tilts as the ground under it slopes, as legs hold a body on
    /// a ramp or a hill, and they hold it there rather than let it slide
    /// down. Its height above the ground is the physics': its body rests on
    /// the ground.
    fn follow_ground(&self, world: &mut PhysicsWorld) {
        let [l, w, _] = self.cfg.size.map(|s| s as f32);
        let low = self.height - self.sunk;
        let Some((up, on)) = ground_under(world, self.body, [l, w], low) else {
            return;
        };
        let gravity = world.gravity;
        let body = &mut world.bodies[self.body];
        let now = body.position().rotation;
        let ahead = now * Vector::X;
        let yaw = Rotation::from_rotation_z(ahead.y.atan2(ahead.x));
        let want = Rotation::from_rotation_arc(Vector::Z, up) * yaw;
        let next = now.slerp(want, TILT_SHARE).normalize();
        if now.angle_between(next) > 1e-5 {
            body.set_rotation(next, true);
        }
        if on {
            hold_on_slope(body, gravity, up);
        }
    }

    /// Forgets its command and how fast it was told to walk.
    pub(super) fn halt(&mut self) {
        self.cmd = (Twist::default(), f64::NEG_INFINITY);
        self.going = [0.0; 2];
    }
}

/// Which way is up from the ground under `body`, whose bottom is `low` below
/// its middle and which is `size` long and wide, and whether its bottom is on
/// that ground. It feels down from its middle at its front, back, left and
/// right, for fixed and moving ground, not for loose things or robots. None
/// when there is no ground under it.
pub(super) fn ground_under(
    world: &PhysicsWorld,
    body: RigidBodyHandle,
    [l, w]: [f32; 2],
    low: f32,
) -> Option<(Vector, bool)> {
    let at = world.bodies[body].position();
    let ahead = at.rotation * Vector::X;
    let ahead = Vector::new(ahead.x, ahead.y, 0.0).normalize_or_zero();
    let left = Vector::new(-ahead.y, ahead.x, 0.0);
    let middle = at.translation;
    let fixed = |b: RigidBodyHandle| world.bodies.get(b).is_none_or(|b| !b.is_dynamic());
    let ground = |_: ColliderHandle, c: &Collider| c.parent().is_none_or(fixed);
    let query = world.query_pipeline_with_filter(QueryFilter::new().predicate(&ground));
    // How high the ground is there, and how far below the bottom.
    let feel = |p: Vector| {
        let hit = query.cast_ray(&Ray::new(p, Vector::NEG_Z), low + FEEL_DOWN, true);
        hit.map(|(_, d)| (middle.z - d, d - low))
    };
    let half = [ahead * l / 2.0, left * w / 2.0];
    let felt = [
        feel(middle + half[0]),
        feel(middle - half[0]),
        feel(middle + half[1]),
        feel(middle - half[1]),
    ];
    if felt.iter().all(Option::is_none) {
        return None;
    }
    let on = felt.iter().flatten().any(|(_, gap)| *gap <= ON_GROUND);
    let slope = |a: Option<(f32, f32)>, b: Option<(f32, f32)>, length: f32| match (a, b) {
        (Some(a), Some(b)) if length > 0.0 => (a.0 - b.0) / length,
        _ => 0.0,
    };
    let along = slope(felt[0], felt[1], l);
    let across = slope(felt[2], felt[3], w);
    let steep = along.hypot(across);
    let less = if steep > MOST_SLOPE {
        MOST_SLOPE / steep
    } else {
        1.0
    };
    let up = Vector::Z - (ahead * along + left * across) * less;
    Some((up.normalize(), on))
}

/// Holds `body`, which stands on ground whose up is `up`, against sliding
/// down it, as legs or braked wheels do: against the part of its weight
/// along the ground.
pub(super) fn hold_on_slope(body: &mut RigidBody, gravity: Vector, up: Vector) {
    let along = gravity - up * gravity.dot(up);
    let mass = body.mass();
    body.add_force(-along * mass, true);
}

/// An omni robot's undercarriage, like legs, holds `body` where it stands on
/// a slope; see `ground_under` for `size` and `low`.
pub(super) fn hold_on_ground(
    world: &mut PhysicsWorld,
    body: RigidBodyHandle,
    size: [f32; 2],
    low: f32,
) {
    if let Some((up, true)) = ground_under(world, body, size, low) {
        let gravity = world.gravity;
        hold_on_slope(&mut world.bodies[body], gravity, up);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robo_msgs::{RobotConfig, RobotKind};

    /// It sits all the way down and stands all the way up again, to where it
    /// walks.
    #[test]
    fn sits_and_stands_all_the_way() {
        let text = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.31, 0.4]\nmass = 15.0\n\
                    max_speed = 1.0\nmax_accel = 1.0\nmax_turn = 1.5\n";
        let RobotKind::Legged(cfg) = RobotConfig::parse(text).unwrap().kind else {
            panic!("not a walking robot");
        };
        let mut world = PhysicsWorld::new();
        let mut colors = Vec::new();
        let dog = LeggedSim::new(&cfg, &mut world, [0.0; 3], &mut colors);
        let mut dog = dog.unwrap();
        for sit in [true, false] {
            dog.sit(sit);
            for _ in 0..2 * STEPS_PER_SECOND {
                dog.actuate(&mut world, 0.0, 0.0, None);
            }
            assert!(dog.settled());
            // Exactly there.
            assert_eq!(dog.sunk().to_bits(), dog.low().to_bits());
        }
        assert_eq!(dog.sunk().to_bits(), 0, "{}", dog.sunk());
    }
}
