//! Robots on wheels.

use super::{BODY, Colors, DARK, LIGHT, ROBOT, fresh, push};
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
    /// Front and back; none for omni robots.
    pub(super) castors: Vec<ImpulseJointHandle>,
    pub(super) cmd: (Twist, f64),
}

impl MobileSim {
    pub fn new(
        cfg: &Mobile,
        world: &mut PhysicsWorld,
        start: [f32; 3],
        colors: &mut Colors,
    ) -> Self {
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
            let c = c.user_data(ROBOT);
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
        // The laser scanner, which also shows where the front is.
        if let Some(lidar) = &cfg.lidar {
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
        let mut castors = Vec::new();
        for [fx, fy] in feet {
            let mount = Vector::new(fx * l, fy * w, c - height);
            let foot = ColliderBuilder::ball(c)
                .mass(0.02 * mass)
                .friction(0.0)
                .friction_combine_rule(CoefficientCombineRule::Min);
            if !driven {
                add(world, body, foot.translation(mount), DARK);
                continue;
            }
            // Castors on springs, as on real robots: rigid ones would hold the
            // wheels off the floor where a ramp begins, and the robot would stall.
            let castor = world.insert_body(
                RigidBodyBuilder::dynamic()
                    .pose(Pose::from_parts(at + turn * mount, turn))
                    .can_sleep(false),
            );
            add(world, castor, foot, DARK);
            let spring = PrismaticJointBuilder::new(Vector::Z)
                .local_anchor1(mount)
                .contacts_enabled(false)
                .limits([-0.04, 0.04])
                .motor_model(MotorModel::ForceBased)
                .motor_position(0.0, mass * 9.81 / 0.15, 7.0 * mass);
            castors.push(world.insert_impulse_joint(body, castor, spring));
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
        Self {
            cfg: cfg.clone(),
            body,
            height,
            wheels,
            castors,
            cmd: (Twist::default(), f64::NEG_INFINITY),
        }
    }

    pub(super) fn actuate(&mut self, world: &mut PhysicsWorld, now: f64) {
        let cmd = fresh(&self.cmd, now);
        let [vx, vy, _] = cmd.linear.map(|v| v as f32);
        let turn = cmd.angular[2] as f32;
        if self.wheels.is_empty() {
            push(&mut world.bodies[self.body], vx, vy, turn);
        } else {
            let (r, half) = (self.cfg.wheel_radius as f32, self.cfg.track as f32 / 2.0);
            let gain = motor_gain(&self.cfg);
            for (wheel, side) in self.wheels.iter().zip([1.0, -1.0]) {
                if let Some(j) = world.impulse_joints.get_mut(*wheel, true) {
                    j.data
                        .set_motor_velocity(JointAxis::AngX, (vx - side * turn * half) / r, gain);
                }
            }
        }
    }
}

/// Torque per rad/s of speed error that brings the whole robot up to speed with
/// a time constant of 10 ms, if the torque limit allows.
fn motor_gain(cfg: &Mobile) -> f32 {
    (cfg.mass / 2.0 * cfg.wheel_radius.powi(2) / 0.01) as f32
}
