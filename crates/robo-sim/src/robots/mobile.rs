//! Robots on wheels or tracks, cars, and boats.

use super::{
    ArmSim, BODY, CARRIER, Colors, DARK, LIGHT, ROBOT, carry, carry_more, fresh, push, ramp,
};
use crate::STEPS_PER_SECOND;
use crate::scene::{Water, upright_cylinder};
use rapier3d::prelude::*;
use robo_msgs::{Drive, Mobile, Twist};

pub(crate) struct MobileSim {
    pub(crate) cfg: Mobile,
    pub(super) body: RigidBodyHandle,
    /// Of the body's centre above the floor.
    pub(super) height: f32,
    /// Left and right; none for omni robots, cars and boats.
    pub(super) wheels: Vec<ImpulseJointHandle>,
    pub(super) cmd: (Twist, f64),
    /// How fast the wheels are told to roll now, left and right, in m/s.
    rolls: [f32; 2],
    /// How fast an omni robot is told to go now, ahead and to the left, in
    /// m/s: see `ramp`.
    going: [f32; 2],
    /// The arm that it carries, if any.
    pub(crate) arm: Option<ArmSim>,
    /// The arms that it carries beside that one.
    pub(crate) more_arms: Vec<ArmSim>,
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
        let boat = cfg.drive == Drive::Boat;
        let mut hull = ColliderBuilder::cuboid(l / 2.0, w / 2.0, h / 2.0);
        if boat {
            // A boat's hull slides over the floor below shallow water.
            hull = hull
                .mass(mass)
                .friction(0.0)
                .friction_combine_rule(CoefficientCombineRule::Min);
        } else {
            hull = hull.mass(0.8 * mass);
        }
        add(world, body, hull, BODY);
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

        // Two driven wheels, or tracks.
        let driven = matches!(cfg.drive, Drive::Differential | Drive::Tracks);
        let tracks = cfg.drive == Drive::Tracks;
        // Castors, or the whole undercarriage of an omni robot or a car,
        // whose traction is modelled as a force on the body. A boat has none.
        let c = r * 0.5;
        let feet: &[[f32; 2]] = if boat {
            &[]
        } else if driven {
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
        if boat {
            // Its two thrusters, at the back.
            for side in [1.0, -1.0] {
                let pod = ColliderBuilder::cuboid(0.06, 0.03, 0.03)
                    .mass(0.0)
                    .friction(0.0)
                    .friction_combine_rule(CoefficientCombineRule::Min);
                let spot = Vector::new(-l / 2.0, side * cfg.track as f32 / 2.0, -0.3 * h);
                add(world, body, pod.translation(spot), DARK);
            }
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
                // Tracks grip better than tyres.
                let tyre = ColliderBuilder::cylinder(0.01, r)
                    .mass(0.05 * mass)
                    .friction(if tracks { 1.5 } else { 1.0 });
                add(world, wheel, tyre, DARK);
                if tracks {
                    // What covers the track, along the side.
                    let y = side * (cfg.track as f32 / 2.0 + 0.03);
                    let cover = ColliderBuilder::cuboid(0.45 * l, 0.02, 0.9 * r).mass(0.0);
                    let cover = cover.translation(Vector::new(0.0, y, r - height));
                    add(world, body, cover, DARK);
                }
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
            more_arms: carry_more(&cfg.more_arms, world, body, height)?,
        })
    }

    /// `speed_up`: how fast it speeds up, in m/s per second, or 0 for the
    /// usual. On two driven wheels, each wheel speeds up so, which also limits
    /// how fast it starts to turn; else as fast as its grip allows, about
    /// 4 m/s per second. An omni robot's body speeds up so, but its turning
    /// does not change.
    /// `clear`: see `Robot::actuate`.
    pub(super) fn actuate(
        &mut self,
        world: &mut PhysicsWorld,
        now: f64,
        speed_up: f64,
        clear: Option<([f64; 2], f64)>,
    ) {
        let cmd = super::kept_clear(fresh(&self.cmd, now), clear);
        let [vx, vy, _] = cmd.linear.map(|v| v as f32);
        let turn = cmd.angular[2] as f32;
        match self.cfg.drive {
            Drive::Omni => {
                let [vx, vy] = ramp(&mut self.going, [vx, vy], speed_up);
                push(&mut world.bodies[self.body], vx, vy, turn);
                // It rolls on slopes; its undercarriage holds it there.
                let size = [self.cfg.size[0] as f32, self.cfg.size[1] as f32];
                super::legged::hold_on_ground(world, self.body, size, self.height);
            }
            Drive::Car => self.steer(world, vx, turn, speed_up),
            Drive::Boat => self.thrust(world, vx, turn, speed_up),
            Drive::Differential | Drive::Tracks => self.roll(world, vx, turn, speed_up),
        }
    }

    /// Two driven wheels, or tracks, which slip sideways when it turns: it
    /// turns `track_slip` less than its wheels would.
    fn roll(&mut self, world: &mut PhysicsWorld, vx: f32, turn: f32, speed_up: f64) {
        let (r, half) = (self.cfg.wheel_radius as f32, self.cfg.track as f32 / 2.0);
        let turn = match self.cfg.drive {
            Drive::Tracks => turn * (1.0 - self.cfg.track_slip as f32),
            _ => turn,
        };
        let gain = motor_gain(&self.cfg);
        // Like a motor driver, it speeds the wheels up gradually: told to go
        // fast at once, they would spin and lose their grip. They slow down
        // at once.
        let accel = match speed_up > 0.0 {
            true => speed_up as f32,
            false => WHEEL_ACCEL,
        };
        let most = accel / STEPS_PER_SECOND as f32;
        let sides = self.wheels.iter().zip([1.0, -1.0]);
        for ((wheel, side), roll) in sides.zip(&mut self.rolls) {
            let want = vx - side * turn * half;
            // Told to roll back with a speed-up of the robot file's, it stops
            // at once and speeds up again from there; else the wheels turn
            // back at once, as they always did.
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

    /// A car: its front wheels steer as far as they can towards the turn
    /// that it is told, and it turns only as fast as it rolls. It never turns
    /// on the spot.
    fn steer(&mut self, world: &mut PhysicsWorld, vx: f32, turn: f32, speed_up: f64) {
        let [v, _] = ramp(&mut self.going, [vx, 0.0], speed_up);
        let base = self.cfg.wheelbase() as f32;
        let most = (self.cfg.max_steer as f32).to_radians();
        let angle = if v.abs() > 1e-3 {
            (turn * base / v).atan()
        } else if turn.abs() > 1e-6 {
            most.copysign(turn)
        } else {
            0.0
        };
        let body = &mut world.bodies[self.body];
        let rolling = body.linvel().dot(*body.rotation() * Vector::X);
        let yaw = rolling * angle.clamp(-most, most).tan() / base;
        // Its tyres turn it exactly so, as fast as it rolls.
        let spin = body.angvel();
        body.set_angvel(Vector::new(spin.x, spin.y, yaw), true);
        push(body, v, 0.0, yaw);
    }

    /// A boat: two thrusters, left and right at the back, which push it ahead
    /// and turn it by pushing more on one side. Told nothing, they stop, and
    /// it drifts.
    fn thrust(&mut self, world: &mut PhysicsWorld, vx: f32, turn: f32, speed_up: f64) {
        let [v, _] = ramp(&mut self.going, [vx, 0.0], speed_up);
        let drag = self.drag();
        let half = self.cfg.track as f32 / 2.0;
        let back = -self.cfg.size[0] as f32 / 2.0;
        // Each thruster.
        let most = (self.cfg.mass * self.cfg.max_accel) as f32;
        let body = &mut world.bodies[self.body];
        body.reset_forces(true);
        body.reset_torques(true);
        if v.abs() < 1e-6 && turn.abs() < 1e-6 {
            return;
        }
        let mass = body.mass();
        let inertia = body.mass_properties().local_mprops.principal_inertia().z;
        let pose = *body.position();
        let ahead = *body.rotation() * Vector::X;
        let rolling = body.linvel().dot(ahead);
        // What the water holds against it, and more to reach the speed.
        let along = drag * v + 3.0 * mass * (v - rolling);
        let twist = inertia * (SPIN_DRAG * turn + 4.0 * (turn - body.angvel().z));
        for side in [1.0, -1.0] {
            // The right one, at -y, pushes more to turn left.
            let force = along / 2.0 - side * twist / (2.0 * half);
            let force = force.clamp(-most, most);
            let at = pose * Vector::new(back, side * half, 0.0);
            body.add_force_at_point(ahead * force, at, true);
        }
    }

    /// How hard the water holds a boat back, in N per m/s ahead: at its top
    /// speed, half of what speeds it up.
    fn drag(&self) -> f32 {
        (0.5 * self.cfg.mass * self.cfg.max_accel / self.cfg.max_speed) as f32
    }

    /// The water holds a boat up at its level and keeps it upright. It slows
    /// the boat, much more sideways than ahead, and carries it along with
    /// its current. The wind, `wind` along x and y in m/s, pushes what stands
    /// out of the water. Runs after `actuate`, in every step.
    pub(crate) fn float(&self, world: &mut PhysicsWorld, water: Water, wind: [f32; 2]) {
        let [l, w, h] = self.cfg.size.map(|s| s as f32);
        let drag = self.drag();
        let body = &mut world.bodies[self.body];
        let mass = body.mass();
        let inertia = body.mass_properties().local_mprops.principal_inertia();
        // A third of the hull is under water, unless the water is shallower.
        let draft = (0.35 * h).min(water.level);
        let afloat = water.level + h / 2.0 - draft;
        let v = body.linvel();
        let lift = mass * (9.81 + 40.0 * (afloat - body.translation().z) - 10.0 * v.z);
        let rot = *body.rotation();
        let spin = body.angvel();
        let tilt = (rot * Vector::Z).cross(Vector::Z);
        let lean = inertia.x.max(inertia.y);
        let upright = (tilt * 40.0 - Vector::new(spin.x, spin.y, 0.0) * 10.0) * lean;
        // The water moves with its current.
        let ahead = rot * Vector::X;
        let ahead = Vector::new(ahead.x, ahead.y, 0.0).normalize_or_zero();
        let flow = Vector::new(v.x - water.current[0], v.y - water.current[1], 0.0);
        let along = ahead * flow.dot(ahead);
        let held = -(along + (flow - along) * KEEL) * drag;
        let air = Vector::new(wind[0] - v.x, wind[1] - v.y, 0.0);
        let blown = air * air.length() * (AIR * l.max(w) * (h - draft));
        body.add_force(held + blown + Vector::Z * lift.max(0.0), true);
        let slowed = Vector::Z * (SPIN_DRAG * inertia.z * spin.z);
        body.add_torque(upright - slowed, true);
    }

    /// How fast its left and right wheels turn now, in rad/s, + as they
    /// roll ahead: its two driven wheels or tracks, which slip as they do,
    /// or else wheels `track` apart under its middle, as it moves.
    pub(crate) fn wheel_spins(&self, world: &PhysicsWorld) -> [f32; 2] {
        let body = &world.bodies[self.body];
        let axle = *body.rotation() * Vector::Y;
        let spin = |w: ImpulseJointHandle| {
            let joint = world.impulse_joints.get(w)?;
            let wheel = world.bodies.get(joint.body2())?;
            Some((wheel.angvel() - body.angvel()).dot(axle))
        };
        if let [left, right] = self.wheels[..]
            && let (Some(left), Some(right)) = (spin(left), spin(right))
        {
            return [left, right];
        }
        let r = self.cfg.wheel_radius as f32;
        let ahead = body.linvel().dot(*body.rotation() * Vector::X);
        let turn = body.angvel().dot(*body.rotation() * Vector::Z);
        let half = self.cfg.track as f32 / 2.0;
        [(ahead - turn * half) / r, (ahead + turn * half) / r]
    }

    /// Forgets its command and how fast it was told to go.
    pub(super) fn halt(&mut self) {
        self.cmd = (Twist::default(), f64::NEG_INFINITY);
        self.rolls = [0.0; 2];
        self.going = [0.0; 2];
    }
}

/// How much more the water holds a boat back sideways than ahead: its keel.
const KEEL: f32 = 8.0;
/// How the water slows a boat's turning: per second.
const SPIN_DRAG: f32 = 1.0;
/// Half the density of air, in kg/m³, times a drag coefficient of 1: the
/// wind's force per m² is this times the square of its speed.
const AIR: f32 = 0.6;

/// How fast the wheels may speed up, in m/s per second: below what their
/// grip allows.
const WHEEL_ACCEL: f32 = 3.0;

/// Torque per rad/s of speed error that brings the whole robot up to speed with
/// a time constant of 10 ms, if the torque limit allows.
fn motor_gain(cfg: &Mobile) -> f32 {
    (cfg.mass / 2.0 * cfg.wheel_radius.powi(2) / 0.01) as f32
}
