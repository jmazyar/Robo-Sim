//! Robots on wheels.

use super::{ArmSim, BODY, CARRIER, Colors, DARK, LIGHT, ROBOT, carry, fresh, push, ramp};
use crate::STEPS_PER_SECOND;
use crate::scene::upright_cylinder;
use rapier3d::prelude::*;
use robo_msgs::{Drive, Mobile, Twist};

pub(crate) struct MobileSim {
    pub(crate) cfg: Mobile,
    pub(super) body: RigidBodyHandle,
    /// Of the body's centre above the floor.
    pub(super) height: f32,
    /// Left and right; none for omni robots.
    pub(super) wheels: Vec<ImpulseJointHandle>,
    pub(super) cmd: (Twist, f64),
    /// How fast the wheels are told to roll now, left and right, in m/s.
    rolls: [f32; 2],
    /// How fast an omni robot is told to go now, ahead and to the left, in
    /// m/s: see `ramp`.
    going: [f32; 2],
    /// The arm that it carries, if any.
    pub(crate) arm: Option<ArmSim>,
}

impl MobileSim {
    pub fn new(
        cfg: &Mobile,
        world: &mut PhysicsWorld,
        start: [f32; 3],
        colors: &mut Colors,
    ) -> anyhow::Result<Self> {
        let [l, w, h] = cfg.size.map(|s| s as f32);
        let r = cfg.wheel_radius as f32;
        let mass = cfg.mass as f32;
        let gap = 0.4 * r;
        let height = gap + h / 2.0;
        let turn = Rotation::from_rotation_z(start[2]);
        let at = Vector::new(start[0], start[1], height);
        let body = world.insert_body(
            RigidBodyBuilder::dynamic()
                .pose(Pose::from_parts(at, turn))
                .can_sleep(false),
        );
        let mut add = |world: &mut PhysicsWorld, body, c: ColliderBuilder, color| {
            let c = c.user_data(ROBOT).collision_groups(CARRIER);
            let handle = world
                .colliders
                .insert_with_parent(c, body, &mut world.bodies);
            colors.push((handle, color));
        };
        add(
            world,
            body,
            ColliderBuilder::cuboid(l / 2.0, w / 2.0, h / 2.0).mass(0.8 * mass),
            BODY,
        );
        // The laser scanners, which also show where the front is.
        for lidar in &cfg.lidars {
            let p = lidar.position.map(|v| v as f32);
            let scanner = ColliderBuilder::new(upright_cylinder(0.05, 0.06)).mass(0.0);
            add(
                world,
                body,
                scanner.translation(Vector::new(p[0], p[1], p[2] - height)),
                DARK,
            );
        }
        let nose = ColliderBuilder::cuboid(0.01, w * 0.35, h * 0.12).mass(0.0);
        add(
            world,
            body,
            nose.translation(Vector::new(l / 2.0, 0.0, 0.1 * h)),
            LIGHT,
        );

        let driven = cfg.drive == Drive::Differential;
        // Castors, or the whole undercarriage of an omni robot, whose traction
        // is modelled as a force on the body.
        let c = r * 0.5;
        let feet: &[[f32; 2]] = if driven {
            &[[0.42, 0.0], [-0.42, 0.0]]
        } else {
            &[[0.38, 0.4], [0.38, -0.4], [-0.38, 0.4], [-0.38, -0.4]]
        };
        for [fx, fy] in feet {
            let foot = ColliderBuilder::ball(c)
                .mass(0.02 * mass)
                .friction(0.0)
                .friction_combine_rule(CoefficientCombineRule::Min)
                .translation(Vector::new(fx * l, fy * w, c - height));
            add(world, body, foot, DARK);
        }

        let mut wheels = Vec::new();
        if driven {
            for side in [1.0, -1.0] {
                let mount = Vector::new(0.0, side * cfg.track as f32 / 2.0, r - height);
                let wheel = world.insert_body(
                    RigidBodyBuilder::dynamic()
                        .pose(Pose::from_parts(at + turn * mount, turn))
                        .can_sleep(false),
                );
                let tyre = ColliderBuilder::cylinder(0.01, r)
                    .mass(0.05 * mass)
                    .friction(1.0);
                add(world, wheel, tyre, DARK);
                let axle = RevoluteJointBuilder::new(Vector::Y)
                    .local_anchor1(mount)
                    .contacts_enabled(false)
                    .motor_model(MotorModel::ForceBased)
                    .motor_velocity(0.0, motor_gain(cfg))
                    .motor_max_force(mass * 2.0 * r);
                wheels.push(world.insert_impulse_joint(body, wheel, axle));
            }
        }
        Ok(Self {
            cfg: cfg.clone(),
            body,
            height,
            wheels,
            cmd: (Twist::default(), f64::NEG_INFINITY),
            rolls: [0.0; 2],
            going: [0.0; 2],
            arm: carry(cfg.arm.as_ref(), world, body, height)?,
        })
    }

    /// `speed_up`: how fast it speeds up, in m/s per second, or 0 for the
    /// usual. On two driven wheels, each wheel speeds up so, which also limits
    /// how fast it starts to turn; else as fast as its grip allows, about
    /// 4 m/s per second. An omni robot's body speeds up so, but its turning
    /// does not change.
    pub(super) fn actuate(&mut self, world: &mut PhysicsWorld, now: f64, speed_up: f64) {
        let cmd = fresh(&self.cmd, now);
        let [vx, vy, _] = cmd.linear.map(|v| v as f32);
        let turn = cmd.angular[2] as f32;
        if self.wheels.is_empty() {
            let [vx, vy] = ramp(&mut self.going, [vx, vy], speed_up);
            push(&mut world.bodies[self.body], vx, vy, turn);
        } else {
            let (r, half) = (self.cfg.wheel_radius as f32, self.cfg.track as f32 / 2.0);
            let gain = motor_gain(&self.cfg);
            // Like a motor driver, it speeds the wheels up gradually: told
            // to go fast at once, they would spin and lose their grip. They
            // slow down at once.
            let accel = match speed_up > 0.0 {
                true => speed_up as f32,
                false => WHEEL_ACCEL,
            };
            let most = accel / STEPS_PER_SECOND as f32;
            let sides = self.wheels.iter().zip([1.0, -1.0]);
            for ((wheel, side), roll) in sides.zip(&mut self.rolls) {
                let want = vx - side * turn * half;
                // Told to roll back with a speed-up of the robot file's, it
                // stops at once and speeds up again from there; else the
                // wheels turn back at once, as they always did.
                if speed_up > 0.0 && want * *roll < 0.0 {
                    *roll = 0.0;
                }
                let faster = want.abs() > roll.abs() && want * *roll >= 0.0;
                *roll = if faster {
                    *roll + (want - *roll).clamp(-most, most)
                } else {
                    want
                };
                if let Some(j) = world.impulse_joints.get_mut(*wheel, true) {
                    j.data.set_motor_velocity(JointAxis::AngX, *roll / r, gain);
                }
            }
        }
    }

    /// Forgets its command and how fast it was told to go.
    pub(super) fn halt(&mut self) {
        self.cmd = (Twist::default(), f64::NEG_INFINITY);
        self.rolls = [0.0; 2];
        self.going = [0.0; 2];
    }
}

/// Torque per rad/s of speed error that brings the whole robot up to speed with
/// a time constant of 10 ms, if the torque limit allows.
/// How fast the wheels may speed up, in m/s per second: below what their
/// grip allows.
const WHEEL_ACCEL: f32 = 3.0;

fn motor_gain(cfg: &Mobile) -> f32 {
    (cfg.mass / 2.0 * cfg.wheel_radius.powi(2) / 0.01) as f32
}
