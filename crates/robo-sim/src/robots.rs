//! The simulated robots. Each one does what a real robot's own controller
//! does: it turns a `Command` into motor forces.

use crate::scene::upright_cylinder;
use anyhow::{Context, bail};
use rapier3d::prelude::*;
use rapier3d_urdf::{UrdfLoaderOptions, UrdfMultibodyOptions, UrdfRobot};
use robo_brain::kinematics::Chain;
use robo_msgs::{
    Arm, Command, Drive, Drone, Header, JointState, JointTrajectory, Legged, Lidar, Mobile, Twist,
};
use std::f32::consts::FRAC_1_SQRT_2;

/// Marks the robot's own colliders, which its laser scanner does not see.
pub(crate) const ROBOT: u128 = 1;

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

    pub fn lidar(&self) -> Option<&Lidar> {
        match self {
            Robot::Mobile(r) => r.cfg.lidar.as_ref(),
            Robot::Drone(r) => r.cfg.lidar.as_ref(),
            Robot::Legged(r) => r.cfg.lidar.as_ref(),
            Robot::Arm(_) => None,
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

// ---------------------------------------------------------------- wheels

pub(crate) struct MobileSim {
    cfg: Mobile,
    body: RigidBodyHandle,
    /// Of the body's centre above the floor.
    height: f32,
    /// Left and right; none for omni robots.
    wheels: Vec<ImpulseJointHandle>,
    cmd: (Twist, f64),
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
        Self {
            cfg: cfg.clone(),
            body,
            height,
            wheels,
            cmd: (Twist::default(), f64::NEG_INFINITY),
        }
    }

    fn actuate(&mut self, world: &mut PhysicsWorld, now: f64) {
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

// ---------------------------------------------------------------- legs

/// A walking robot with its own balance controller, which takes velocity
/// commands. Only the motion of the body is simulated, not the steps.
pub(crate) struct LeggedSim {
    cfg: Legged,
    body: RigidBodyHandle,
    height: f32,
    cmd: (Twist, f64),
}

impl LeggedSim {
    pub fn new(
        cfg: &Legged,
        world: &mut PhysicsWorld,
        start: [f32; 3],
        colors: &mut Colors,
    ) -> Self {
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
                .user_data(ROBOT),
        );
        colors.push((shape, BODY));
        Self {
            cfg: cfg.clone(),
            body,
            height,
            cmd: (Twist::default(), f64::NEG_INFINITY),
        }
    }

    fn actuate(&mut self, world: &mut PhysicsWorld, now: f64) {
        let cmd = fresh(&self.cmd, now);
        let [vx, vy, _] = cmd.linear.map(|v| v as f32);
        push(&mut world.bodies[self.body], vx, vy, cmd.angular[2] as f32);
    }
}

/// Torque per rad/s of speed error that brings the whole robot up to speed with
/// a time constant of 10 ms, if the torque limit allows.
fn motor_gain(cfg: &Mobile) -> f32 {
    (cfg.mass / 2.0 * cfg.wheel_radius.powi(2) / 0.01) as f32
}

// ---------------------------------------------------------------- drone

pub(crate) struct DroneSim {
    cfg: Drone,
    body: RigidBodyHandle,
    /// Thrust of each rotor, in newtons.
    thrust: [f32; 4],
    heading: f32,
    /// Motors stay off until the first command.
    cmd: Option<(Twist, f64)>,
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
        }
    }

    /// A flight controller: velocity -> tilt -> torque -> rotors.
    fn actuate(&mut self, world: &mut PhysicsWorld, now: f64) {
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
        self.heading += cmd.angular[2] as f32 * dt;
        let want =
            Rotation::from_rotation_z(self.heading) * Vector::from(cmd.linear.map(|v| v as f32));
        let error = want - body.linvel();
        let reach = 2.0 * self.cfg.max_accel as f32;
        let side = (Vector::new(error.x, error.y, 0.0) * 3.0).clamp_length_max(reach);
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
        let follow = 1.0 - (-dt / self.cfg.motor_lag as f32).exp();
        let mut reaction = 0.0;
        let pose = *body.position();
        for (thrust, ([x, y], spin)) in self.thrust.iter_mut().zip(ROTORS) {
            let want = total / 4.0 + y.signum() * torque.x / lever - x.signum() * torque.y / lever
                + spin * torque.z / (4.0 * ROTOR_DRAG);
            *thrust += (want.clamp(0.0, top) - *thrust) * follow;
            reaction += spin * ROTOR_DRAG * *thrust;
            let arm = self.cfg.arm_length as f32;
            let at = pose * Vector::new(x * arm, y * arm, 0.0);
            body.add_force_at_point(up * *thrust, at, true);
        }
        body.add_torque(up * reaction, true);
    }
}

// ---------------------------------------------------------------- arm

struct ArmJoint {
    name: String,
    handle: MultibodyJointHandle,
    axis: JointAxis,
    max_force: f32,
    target: f64,
}

/// Seconds from the start, and one position per joint.
type TimedJoints = (f64, Vec<f64>);

pub(crate) struct ArmSim {
    base: RigidBodyHandle,
    /// The body of every link, in the order of the URDF. Empty links have none.
    pub links: Vec<Option<RigidBodyHandle>>,
    joints: Vec<ArmJoint>,
    /// The running trajectory: when it started, where from, and its points with
    /// one position per joint of the arm.
    run: Option<(f64, Vec<TimedJoints>)>,
}

/// High, because real drives have integral action and do not sag under load.
const STIFFNESS: f32 = 60000.0;

impl ArmSim {
    pub fn new(cfg: &Arm, world: &mut PhysicsWorld, start: [f32; 3]) -> anyhow::Result<Self> {
        let chain = Chain::of(cfg)?;
        let options = UrdfLoaderOptions {
            make_roots_fixed: true,
            // Solid, and much faster than the full meshes.
            mesh_converter: Some(MeshConverter::ConvexHull),
            shift: Pose::from_parts(
                Vector::new(start[0], start[1], 0.0),
                Rotation::from_rotation_z(start[2]),
            ),
            collider_blueprint: ColliderBuilder::default().density(0.0).user_data(ROBOT),
            rigid_body_blueprint: RigidBodyBuilder::dynamic().can_sleep(false),
            ..Default::default()
        };
        let (robot, urdf) = UrdfRobot::from_file(&cfg.urdf, options, None)
            .with_context(|| format!("cannot load {}", cfg.urdf.display()))?;
        let sources: Vec<usize> = robot
            .joints
            .iter()
            .map(|j| j.source_urdf_joint_index())
            .collect();
        let numbers: Vec<usize> = (robot.links.iter()).map(|l| l.urdf_link_index).collect();
        let handles = robot.insert_using_multibody_joints(
            &mut world.bodies,
            &mut world.colliders,
            &mut world.multibody_joints,
            UrdfMultibodyOptions::DISABLE_SELF_CONTACTS,
        );
        let mut links = vec![None; urdf.links.len()];
        for (number, link) in numbers.iter().zip(&handles.links) {
            links[*number] = Some(link.body);
        }
        // Only the root is fixed to the floor.
        let base = (handles.links.iter())
            .map(|l| l.body)
            .find(|b| world.bodies[*b].is_fixed())
            .context("the URDF has no root link")?;

        let mut joints = Vec::new();
        for (source, joint) in sources.iter().zip(&handles.joints) {
            let j = &urdf.joints[*source];
            let axis = match j.joint_type {
                urdf_type::Revolute | urdf_type::Continuous => JointAxis::AngX,
                urdf_type::Prismatic => JointAxis::LinX,
                _ => continue,
            };
            let handle = joint.joint.context("the URDF's joints form a loop")?;
            let max_force = if j.limit.effort > 0.0 {
                j.limit.effort as f32
            } else {
                1e5
            };
            // Joints that do not move the tool, such as a gripper's, stay put.
            let target = match chain.limits.iter().position(|l| l.name == j.name) {
                Some(i) => cfg.home.get(i).copied().unwrap_or(0.0),
                None if j.joint_type == urdf_type::Continuous => 0.0,
                None => 0f64.max(j.limit.lower).min(j.limit.upper),
            };
            joints.push(ArmJoint {
                name: j.name.clone(),
                handle,
                axis,
                max_force,
                target,
            });
        }

        // Start in the home position instead of at all zeros.
        let mut arm = Self {
            base,
            links,
            joints,
            run: None,
        };
        arm.place(world);
        Ok(arm)
    }

    /// Puts every joint at its target at once.
    fn place(&mut self, world: &mut PhysicsWorld) {
        for j in &self.joints {
            if let Some((body, id)) = world.multibody_joints.get_mut(j.handle)
                && let Some(link) = body.link_mut(id)
            {
                let now = link.joint().coords()[j.axis as usize];
                link.joint.apply_displacement(&[j.target as f32 - now]);
            }
        }
        if let Some((body, _)) = self
            .joints
            .first()
            .and_then(|j| world.multibody_joints.get_mut(j.handle))
        {
            body.forward_kinematics(&world.bodies, true);
            body.update_rigid_bodies(&mut world.bodies, true);
        }
    }

    /// Shows the joint angles that a real arm measured.
    pub fn show(&mut self, world: &mut PhysicsWorld, measured: &JointState) {
        for j in &mut self.joints {
            if let Some(i) = measured.name.iter().position(|n| *n == j.name)
                && let Some(v) = measured.position.get(i).filter(|v| v.is_finite())
            {
                j.target = *v;
            }
        }
        self.place(world);
    }

    fn follow(&mut self, t: &JointTrajectory, now: f64) -> anyhow::Result<()> {
        let mut points = vec![(
            0.0,
            self.joints.iter().map(|j| j.target).collect::<Vec<_>>(),
        )];
        for name in &t.joint_names {
            anyhow::ensure!(
                self.joints.iter().any(|j| j.name == *name),
                "the arm has no joint '{name}'"
            );
        }
        for p in &t.points {
            anyhow::ensure!(
                p.positions.len() == t.joint_names.len()
                    && p.positions.iter().all(|v| v.is_finite()),
                "a trajectory point needs one valid position per joint"
            );
            let (last_time, last) = points.last().expect("starts with one point");
            let time = p.time_from_start.secs();
            anyhow::ensure!(time > *last_time, "trajectory times must increase");
            // Joints that are not mentioned stay where they are.
            let mut q = last.clone();
            for (j, v) in self.joints.iter().zip(&mut q) {
                if let Some(i) = t.joint_names.iter().position(|n| *n == j.name) {
                    *v = p.positions[i];
                }
            }
            points.push((time, q));
        }
        self.run = Some((now, points));
        Ok(())
    }

    fn actuate(&mut self, world: &mut PhysicsWorld, now: f64) {
        let mut speeds = vec![0.0; self.joints.len()];
        if let Some((start, points)) = &self.run {
            let t = now - start;
            if let Some(w) = points.windows(2).find(|w| t < w[1].0) {
                let span = w[1].0 - w[0].0;
                let f = ((t - w[0].0) / span).clamp(0.0, 1.0);
                for (i, j) in self.joints.iter_mut().enumerate() {
                    let (a, b) = (w[0].1[i], w[1].1[i]);
                    j.target = a + (b - a) * f;
                    speeds[i] = (b - a) / span;
                }
            } else {
                if let Some((_, q)) = points.last() {
                    self.joints
                        .iter_mut()
                        .zip(q)
                        .for_each(|(j, q)| j.target = *q);
                }
                self.run = None;
            }
        }
        for (j, speed) in self.joints.iter().zip(speeds) {
            if let Some((body, id)) = world.multibody_joints.get_mut(j.handle)
                && let Some(link) = body.link_mut(id)
            {
                let damping = 2.0 * STIFFNESS.sqrt();
                link.joint.data.set_motor(
                    j.axis,
                    j.target as f32,
                    speed as f32,
                    STIFFNESS,
                    damping,
                );
                link.joint.data.set_motor_max_force(j.axis, j.max_force);
            }
        }
    }

    pub fn state(&self, world: &PhysicsWorld, header: Header) -> JointState {
        let mut out = JointState {
            header,
            ..Default::default()
        };
        for j in &self.joints {
            let Some((body, id)) = world.multibody_joints.get(j.handle) else {
                continue;
            };
            let Some(link) = body.link(id) else { continue };
            out.name.push(j.name.clone());
            out.position
                .push(link.joint().coords()[j.axis as usize] as f64);
            out.velocity.push(body.joint_velocity(link)[0] as f64);
        }
        out
    }
}

use rapier3d_urdf::urdf_rs::JointType as urdf_type;
