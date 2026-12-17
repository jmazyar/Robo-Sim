//! Robot arms.

use super::ROBOT;
use anyhow::Context;
use rapier3d::prelude::*;
use rapier3d_urdf::urdf_rs::JointType;
use rapier3d_urdf::{UrdfLoaderOptions, UrdfMultibodyOptions, UrdfRobot};
use robo_brain::kinematics::Chain;
use robo_msgs::{Arm, Header, JointState, JointTrajectory};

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
    pub(super) base: RigidBodyHandle,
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
                JointType::Revolute | JointType::Continuous => JointAxis::AngX,
                JointType::Prismatic => JointAxis::LinX,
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
                None if j.joint_type == JointType::Continuous => 0.0,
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

    pub(super) fn follow(&mut self, t: &JointTrajectory, now: f64) -> anyhow::Result<()> {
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

    pub(super) fn actuate(&mut self, world: &mut PhysicsWorld, now: f64) {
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
