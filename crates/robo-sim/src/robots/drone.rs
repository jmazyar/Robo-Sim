//! Drones with four rotors.

use super::{BODY, COMMAND_TIMEOUT, Colors, DARK, LIGHT, ROBOT, ramp};
use crate::scene::upright_cylinder;
use rapier3d::prelude::*;
use robo_msgs::{Drone, Twist};
use std::f32::consts::FRAC_1_SQRT_2;

pub(crate) struct DroneSim {
    pub(super) cfg: Drone,
    pub(super) body: RigidBodyHandle,
    /// Thrust of each rotor, in newtons.
    thrust: [f32; 4],
    heading: f32,
    /// Motors stay off until the first command.
    pub(super) cmd: Option<(Twist, f64)>,
    /// The velocity that it is told to reach now, ahead, to the left and up,
    /// in m/s: see `ramp`.
    going: [f32; 3],
    /// The scene has wind: it leans against what pushes it aside.
    windy: bool,
    /// How much it leans against the wind, as an acceleration along x and y
    /// in m/s², learnt from how the wind pushed it.
    lean: Vector,
}

/// Rotor positions as fractions of the arm length, and their spin direction.
const ROTORS: [([f32; 2], f32); 4] = [
    ([FRAC_1_SQRT_2, FRAC_1_SQRT_2], 1.0),
    ([-FRAC_1_SQRT_2, FRAC_1_SQRT_2], -1.0),
    ([-FRAC_1_SQRT_2, -FRAC_1_SQRT_2], 1.0),
    ([FRAC_1_SQRT_2, -FRAC_1_SQRT_2], -1.0),
];
/// Yaw torque per newton of thrust, in metres.
const ROTOR_DRAG: f32 = 0.016;
const MAX_TILT: f32 = 0.45;
/// How fast it learns to lean against the wind: per second, for each m/s
/// that the wind pushes it aside.
const LEARN: f32 = 3.0;
/// Half the density of air, in kg/m³, times a drag coefficient of 1.
const AIR: f32 = 0.6;

impl DroneSim {
    pub fn new(
        cfg: &Drone,
        world: &mut PhysicsWorld,
        start: [f32; 3],
        colors: &mut Colors,
    ) -> Self {
        let (arm, r, mass) = (
            cfg.arm_length as f32,
            cfg.rotor_radius as f32,
            cfg.mass as f32,
        );
        let body = world.insert_body(
            RigidBodyBuilder::dynamic()
                .translation(Vector::new(start[0], start[1], 0.07))
                .rotation(Vector::Z * start[2])
                .linear_damping(0.1)
                .can_sleep(false),
        );
        let mut add = |c: ColliderBuilder, color| {
            let c = c.user_data(ROBOT);
            let handle = world
                .colliders
                .insert_with_parent(c, body, &mut world.bodies);
            colors.push((handle, color));
        };
        let s = arm * 0.35;
        add(
            ColliderBuilder::cuboid(s * 1.3, s, 0.035).mass(0.6 * mass),
            BODY,
        );
        add(
            ColliderBuilder::cuboid(0.01, s * 0.7, 0.015)
                .translation(Vector::new(s * 1.3, 0.0, 0.0))
                .mass(0.0),
            LIGHT,
        );
        for ([x, y], _) in ROTORS {
            let disc = ColliderBuilder::new(upright_cylinder(r, 0.015)).mass(0.1 * mass);
            add(disc.translation(Vector::new(x * arm, y * arm, 0.04)), DARK);
            let beam = ColliderBuilder::cuboid(arm / 2.0, 0.012, 0.01).mass(0.0);
            let angle = Vector::Z * y.atan2(x);
            add(
                beam.translation(Vector::new(x * arm / 2.0, y * arm / 2.0, 0.01))
                    .rotation(angle),
                LIGHT,
            );
        }
        Self {
            cfg: cfg.clone(),
            body,
            thrust: [0.0; 4],
            heading: start[2],
            cmd: None,
            going: [0.0; 3],
            windy: false,
            lean: Vector::ZERO,
        }
    }

    /// A flight controller: velocity -> tilt -> torque -> rotors.
    /// `speed_up`: how fast it speeds up, sideways and up or down together,
    /// in m/s per second, or 0 for as fast as its `max_accel` and its rotors
    /// allow. Its turning does not change.
    pub(super) fn actuate(&mut self, world: &mut PhysicsWorld, now: f64, speed_up: f64) {
        let dt = world.integration_parameters.dt;
        let body = &mut world.bodies[self.body];
        body.reset_forces(true);
        body.reset_torques(true);
        let Some((cmd, at)) = self.cmd else { return };
        // Without fresh commands it hovers, as real flight controllers do.
        let cmd = if now - at < COMMAND_TIMEOUT {
            cmd
        } else {
            Twist::default()
        };

        let rot = *body.rotation();
        let up = rot * Vector::Z;
        // Commands are in the frame of where it points now. The heading it
        // holds stays near that, so it does not wind up while the rotors,
        // busy keeping it level, turn it more slowly than it is told to.
        let ahead = rot * Vector::X;
        let pointing = ahead.y.atan2(ahead.x);
        let lag = self.heading + cmd.angular[2] as f32 * dt - pointing;
        self.heading = pointing + lag.sin().atan2(lag.cos()).clamp(-0.5, 0.5);
        let linear = ramp(&mut self.going, cmd.linear.map(|v| v as f32), speed_up);
        let want = Rotation::from_rotation_z(pointing) * Vector::from(linear);
        let error = want - body.linvel();
        let reach = 2.0 * self.cfg.max_accel as f32;
        let aside = Vector::new(error.x, error.y, 0.0);
        // Like real flight controllers, it learns what pushes it aside and
        // leans against that, but not while it speeds up or slows down.
        if self.windy && aside.length() < 0.5 {
            self.lean = (self.lean + aside * (LEARN * dt)).clamp_length_max(reach);
        }
        let side = (aside * 3.0 + self.lean).clamp_length_max(reach);
        let lift = 9.81 + (error.z * 5.0).clamp(-4.0, 5.0);
        let side = side.clamp_length_max(lift * MAX_TILT.tan());
        let pull = side + Vector::Z * lift;

        // The attitude that points the rotors along `pull`.
        let z = pull.normalize();
        let y = z
            .cross(Vector::new(self.heading.cos(), self.heading.sin(), 0.0))
            .normalize();
        let goal = Rotation::from_mat3(&rapier3d::glamx::Mat3::from_cols(y.cross(z), y, z));
        let mut turn = rot.inverse() * goal;
        if turn.w < 0.0 {
            turn = -turn;
        }
        let error = turn.to_scaled_axis();
        let spin = rot.inverse() * body.angvel();
        let inertia = body.mass_properties().local_mprops.principal_inertia();
        let mut torque = (error * 120.0 - spin * 18.0) * inertia;
        torque.z *= 0.3;

        let total = body.mass() * pull.dot(up);
        let lever = 4.0 * FRAC_1_SQRT_2 * self.cfg.arm_length as f32;
        let top = self.cfg.max_thrust as f32 / 4.0;
        // Staying level comes first, as in real flight controllers: turning
        // gets only the thrust that every rotor has left.
        let level = ROTORS.map(|([x, y], _)| {
            total / 4.0 + y.signum() * torque.x / lever - x.signum() * torque.y / lever
        });
        let room = level
            .iter()
            .map(|t| t.min(top - t).max(0.0))
            .fold(f32::INFINITY, f32::min);
        let yaw = (torque.z / (4.0 * ROTOR_DRAG)).clamp(-room, room);
        let follow = 1.0 - (-dt / self.cfg.motor_lag as f32).exp();
        let mut reaction = 0.0;
        let pose = *body.position();
        for ((thrust, base), ([x, y], spin)) in self.thrust.iter_mut().zip(level).zip(ROTORS) {
            let want = base + spin * yaw;
            *thrust += (want.clamp(0.0, top) - *thrust) * follow;
            reaction += spin * ROTOR_DRAG * *thrust;
            let arm = self.cfg.arm_length as f32;
            let at = pose * Vector::new(x * arm, y * arm, 0.0);
            body.add_force_at_point(up * *thrust, at, true);
        }
        body.add_torque(up * reaction, true);
    }

    /// Forgets its command and how fast it was told to fly. Motors that run
    /// keep running: it hovers.
    pub(super) fn halt(&mut self) {
        self.cmd = self.cmd.map(|_| (Twist::default(), f64::NEG_INFINITY));
        self.going = [0.0; 3];
        self.lean = Vector::ZERO;
    }

    /// The wind, `wind` along x and y in m/s, pushes it while it flies.
    /// Runs after `actuate`, in every step.
    pub(crate) fn blow(&mut self, world: &mut PhysicsWorld, wind: [f32; 2]) {
        self.windy = true;
        if self.cmd.is_none() {
            return;
        }
        let side = 2.0 * self.cfg.arm_length as f32;
        let body = &mut world.bodies[self.body];
        let v = body.linvel();
        let air = Vector::new(wind[0] - v.x, wind[1] - v.y, 0.0);
        // Seen from the side, a frame is about a fifth as tall as it is wide.
        body.add_force(air * air.length() * (AIR * 0.2 * side * side), true);
    }
}
