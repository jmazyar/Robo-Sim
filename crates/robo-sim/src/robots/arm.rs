//! Robot arms.

use super::{DARK, FENCE, HELD, LIGHT, METAL, ROBOT, is_robot};
use crate::{Visual, triangulate};
use anyhow::Context;
use nalgebra::Isometry3;
use rapier3d::prelude::*;
use rapier3d_urdf::urdf_rs::{self, JointType};
use rapier3d_urdf::{UrdfLoaderOptions, UrdfMultibodyOptions, UrdfRobot};
use robo_brain::kinematics::Chain;
use robo_msgs::{
    Arm, Header, JointState, JointTrajectory, JointTrajectoryPoint, Time, Tool, ToolKind, ToolName,
};
use std::f32::consts::FRAC_PI_2;

struct ArmJoint {
    name: String,
    handle: MultibodyJointHandle,
    axis: JointAxis,
    max_force: f32,
    target: f64,
    /// How fast it is to move now, in each physics step.
    speed: f64,
}

/// Seconds from the start, and one position per joint.
type TimedJoints = (f64, Vec<f64>);

pub(crate) struct ArmSim {
    /// The body of the URDF's root link.
    pub(super) base: RigidBodyHandle,
    /// The body of every link, in the order of the URDF. Empty links have none.
    pub links: Vec<Option<RigidBodyHandle>>,
    joints: Vec<ArmJoint>,
    /// The running trajectory: when it started, where from, and its points with
    /// one position per joint of the arm.
    run: Option<(f64, Vec<TimedJoints>)>,
    /// To find the tool point: the joints from the base to the tool, and where
    /// the chain starts on the base's body.
    chain: Chain,
    frame: Pose,
    /// The links that sensors can sit on: the name of each, its body, and
    /// where on the body it is.
    mounts: Vec<(String, RigidBodyHandle, Pose)>,
    hand: Hand,
    /// Empty for an arm robot's arm, or the first that a robot carries; for
    /// the others that it carries, their name: then their joints and links
    /// go by "<name>/<joint or link>".
    name: String,
    /// What sensors give as the link for its tool point: "tool", or
    /// "<name>/tool".
    tool_label: String,
    /// Its joint angles at start-up, from the base to the tool.
    home: Vec<f64>,
    /// The most that it lifts, in kg, whatever the tool takes: see
    /// `Arm::payload`.
    payload: Option<f64>,
}

/// The tool on the arm, and what it does.
struct Hand {
    tools: Vec<Tool>,
    fitted: usize,
    on: bool,
    /// On or off, when the next physics step comes.
    order: Option<bool>,
    /// Another tool, by its place in `tools`, at the next physics step.
    switch: Option<usize>,
    /// What it holds, where that is in the tool's frame, and how its
    /// colliders were marked before.
    held: Option<(RigidBodyHandle, Pose, u128)>,
    /// Where the line of a pen or torch ends now.
    last: Option<Vector>,
    drawn: Vec<Stroke>,
    /// Why it took nothing when it was last turned on.
    note: Option<String>,
    /// The colliders near the tool, found anew in each step that it draws.
    near: Vec<ColliderHandle>,
}

/// A piece of the line that a pen or a welding torch left on a surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stroke {
    pub from: [f32; 3],
    pub to: [f32; 3],
    /// In metres.
    pub width: f32,
    pub color: [f32; 3],
}

/// The tool on a simulated arm, to show it.
#[derive(Clone, Debug)]
pub struct ToolView {
    pub tool: Tool,
    pub on: bool,
    /// Where the tool link is, that the tool is fixed to: position, and
    /// rotation as x, y, z, w. z is up.
    pub link: ([f32; 3], [f32; 4]),
    /// Why it took nothing when it was last turned on, if it did not.
    pub note: Option<String>,
}

/// A suction cup must point at most about 30° away from straight down.
const DOWN: f32 = 0.86;
/// And the top of the box at most about 25° away from level.
const FLAT: f32 = 0.9;
/// A pen's line grows in steps of this, in metres.
const STROKE_STEP: f32 = 0.002;
/// More lines are not kept.
const MOST_STROKES: usize = 50_000;

/// High, because real drives have integral action and do not sag under load.
const STIFFNESS: f32 = 60000.0;

/// What sensors give as their link for the tool point.
pub(crate) const TOOL: &str = "tool";

/// The colliders of the robot that carries an arm. The arm does not touch
/// them: it sits on them.
pub(crate) const CARRIER: InteractionGroups =
    InteractionGroups::new(Group::GROUP_32, Group::ALL, InteractionTestMode::And);
/// The colliders of an arm that a robot carries.
const CARRIED: InteractionGroups = InteractionGroups::new(
    Group::ALL,
    Group::ALL.difference(Group::GROUP_32),
    InteractionTestMode::And,
);

/// The groups of a collider of the `i`th robot, which has `groups` as the
/// first robot's would: each robot is in a group of its own, so that the arm
/// that it carries sits on it, but still touches the other robots.
pub(crate) fn groups_of(groups: InteractionGroups, i: usize) -> InteractionGroups {
    let own = Group::from_bits_retain(Group::GROUP_32.bits() >> i);
    if groups == CARRIER {
        InteractionGroups::new(own, Group::ALL, InteractionTestMode::And)
    } else if groups == CARRIED {
        InteractionGroups::new(
            Group::ALL,
            Group::ALL.difference(own),
            InteractionTestMode::And,
        )
    } else {
        groups
    }
}

impl ArmSim {
    /// An arm robot, bolted to the floor at `start`: x, y and heading.
    pub fn new(cfg: &Arm, world: &mut PhysicsWorld, start: [f32; 3]) -> anyhow::Result<Self> {
        let shift = Pose::from_parts(
            Vector::new(start[0], start[1], 0.0),
            Rotation::from_rotation_z(start[2]),
        );
        Self::build(cfg, world, shift, true)
    }

    /// An arm that a robot carries: its base is bolted to `carrier` at
    /// `mount`, in the frame of that body, and moves with it.
    pub fn carried(
        cfg: &Arm,
        world: &mut PhysicsWorld,
        carrier: RigidBodyHandle,
        mount: Pose,
    ) -> anyhow::Result<Self> {
        let at = *world.bodies[carrier].position() * mount;
        let arm = Self::build(cfg, world, at, false)?;
        let bolt = FixedJointBuilder::new()
            .local_frame1(mount)
            .local_frame2(arm.frame)
            .contacts_enabled(false);
        world.insert_impulse_joint(carrier, arm.base, bolt);
        Ok(arm)
    }

    /// Builds the arm with the base of its chain at `shift`, its root fixed
    /// there if `fixed`.
    fn build(
        cfg: &Arm,
        world: &mut PhysicsWorld,
        shift: Pose,
        fixed: bool,
    ) -> anyhow::Result<Self> {
        let chain = Chain::of(cfg)?;
        let groups = if fixed {
            InteractionGroups::all()
        } else {
            CARRIED
        };
        let options = UrdfLoaderOptions {
            make_roots_fixed: fixed,
            // Solid, and much faster than the full meshes.
            mesh_converter: Some(MeshConverter::ConvexHull),
            shift,
            collider_blueprint: ColliderBuilder::default()
                .density(0.0)
                .user_data(ROBOT)
                .collision_groups(groups),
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
        // The root is the link that no joint moves.
        let moved: Vec<RigidBodyHandle> = handles.joints.iter().map(|j| j.link2).collect();
        let base = (handles.links.iter())
            .map(|l| l.body)
            .find(|b| !moved.contains(b))
            .context("the URDF has no root link")?;
        if !fixed {
            // The loader fixes a root that hangs from an empty link.
            world.bodies[base].set_body_type(RigidBodyType::Dynamic, true);
        }
        // Where the chain starts on the root's body.
        let frame = world.bodies[base].position().inverse() * shift;
        let mounts = frames(&urdf, &links);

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
                speed: 0.0,
            });
        }

        let tools = cfg.tools();
        for g in tools.iter().filter_map(|t| t.fingers.as_ref()) {
            for name in &g.joints {
                anyhow::ensure!(
                    joints.iter().any(|j| j.name == *name),
                    "the gripper's joint '{name}' is not a moving joint of the URDF"
                );
            }
        }
        // Grippers start open.
        for g in tools.iter().filter_map(|t| t.fingers.as_ref()) {
            for (name, v) in g.joints.iter().zip(&g.open) {
                if let Some(j) = joints.iter_mut().find(|j| j.name == *name) {
                    j.target = *v;
                }
            }
        }
        let fitted = cfg.start_index();

        // Start in the home position instead of at all zeros.
        let mut arm = Self {
            base,
            links,
            joints,
            run: None,
            chain,
            frame,
            mounts,
            hand: Hand {
                tools,
                fitted,
                on: false,
                order: None,
                switch: None,
                held: None,
                last: None,
                drawn: Vec::new(),
                note: None,
                near: Vec::new(),
            },
            name: String::new(),
            tool_label: TOOL.into(),
            home: cfg.home.clone(),
            payload: cfg.payload,
        };
        arm.place(world);
        Ok(arm)
    }

    /// One of the arms that a robot carries beside its first, called
    /// `name`: its joints and links go by "<name>/<joint or link>".
    pub(super) fn call(mut self, name: &str) -> Self {
        for (link, ..) in &mut self.mounts {
            *link = format!("{name}/{link}");
        }
        self.tool_label = format!("{name}/{TOOL}");
        self.name = name.to_owned();
        self
    }

    /// Its name: empty for the first arm, see `call`.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// What sensors give as the link for its tool point: "tool", or
    /// "<name>/tool" for one of the other arms that a robot carries.
    pub fn tool_label(&self) -> &str {
        &self.tool_label
    }

    /// A move of its joints from the base to the tool to `q`, in that order,
    /// which takes `seconds`, as a trajectory with their names, which say
    /// which arm it is for.
    pub fn trajectory_to(&self, q: &[f64], seconds: f64) -> anyhow::Result<JointTrajectory> {
        let limits = &self.chain.limits;
        anyhow::ensure!(
            q.len() == limits.len() && q.iter().all(|v| v.is_finite()),
            "the arm needs {} joint angles, one per joint",
            limits.len()
        );
        anyhow::ensure!(
            seconds.is_finite() && seconds > 0.0,
            "a move must take more than 0 seconds"
        );
        let joint_names = (limits.iter())
            .map(|l| match self.name.as_str() {
                "" => l.name.clone(),
                arm => format!("{arm}/{}", l.name),
            })
            .collect();
        Ok(JointTrajectory {
            joint_names,
            points: vec![JointTrajectoryPoint {
                positions: q.to_vec(),
                time_from_start: Time::from_secs(seconds),
                ..Default::default()
            }],
            ..Default::default()
        })
    }

    /// Its joint angles at start-up, from the base to the tool.
    pub fn home(&self) -> &[f64] {
        &self.home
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
        let arm = self.name.as_str();
        for j in &mut self.joints {
            let mine = |n: &String| joint_of(arm, n) == Some(j.name.as_str());
            if let Some(i) = measured.name.iter().position(mine)
                && let Some(v) = measured.position.get(i).filter(|v| v.is_finite())
            {
                j.target = *v;
            }
        }
        self.place(world);
    }

    pub(super) fn follow(&mut self, t: &JointTrajectory, now: f64) -> anyhow::Result<()> {
        self.run = Some((now, self.plan(t)?));
        Ok(())
    }

    /// The points that the joints go through for `t`, from where they aim
    /// now, or why it cannot be followed.
    pub(super) fn plan(&self, t: &JointTrajectory) -> anyhow::Result<Vec<TimedJoints>> {
        let mut points = vec![(
            0.0,
            self.joints.iter().map(|j| j.target).collect::<Vec<_>>(),
        )];
        let arm = self.name.as_str();
        for name in &t.joint_names {
            let own = joint_of(arm, name);
            anyhow::ensure!(
                self.joints.iter().any(|j| Some(j.name.as_str()) == own),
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
                let mine = |n: &String| joint_of(arm, n) == Some(j.name.as_str());
                if let Some(i) = t.joint_names.iter().position(mine) {
                    *v = p.positions[i];
                }
            }
            points.push((time, q));
        }
        Ok(points)
    }

    /// Turns the tool on if `on`, otherwise off: closes the gripper or opens
    /// it, and so on.
    pub(crate) fn grip(&mut self, on: bool) -> anyhow::Result<()> {
        self.can_grip()?;
        self.hand.order = Some(on);
        Ok(())
    }

    /// Whether the tool fitted now can be turned on and off.
    pub(super) fn can_grip(&self) -> anyhow::Result<()> {
        anyhow::ensure!(
            self.hand.tools[self.hand.fitted].kind != ToolKind::None,
            "this arm has no gripper in its robot file"
        );
        Ok(())
    }

    /// Fits another tool at the next physics step: at once, as no real arm
    /// can.
    pub(crate) fn use_tool(&mut self, name: ToolName) -> anyhow::Result<()> {
        self.hand.switch = Some(self.tool_index(name)?);
        Ok(())
    }

    /// Which of its tools is called `name`.
    pub(super) fn tool_index(&self, name: ToolName) -> anyhow::Result<usize> {
        let tools = &self.hand.tools;
        (tools.iter().position(|t| t.name == name.as_str()))
            .with_context(|| format!("this arm has no tool '{name}'"))
    }

    /// The tool fitted now, whether it is on, and where it is.
    pub fn view(&self, world: &PhysicsWorld) -> ToolView {
        let link = self.placed(world, self.chain.tool_link(&self.values(world)));
        ToolView {
            tool: self.hand.tools[self.hand.fitted].clone(),
            on: self.hand.on,
            link: (link.translation.to_array(), link.rotation.to_array()),
            note: self.hand.note.clone(),
        }
    }

    /// What pens and torches drew.
    pub fn drawn(&self) -> &[Stroke] {
        &self.hand.drawn
    }

    /// The shapes of the fitted tool, in the tool link's frame, if it has no
    /// model of its own. Finger joints are part of the arm's model already.
    pub fn tool_visuals(&self) -> Vec<Visual> {
        let tool = &self.hand.tools[self.hand.fitted];
        let length = tool.offset[2].max(0.01) as f32;
        // Cylinders along z: radius, sideways, from and to as parts of the
        // length, and whether it is the dark tip.
        let parts: &[(f32, f32, f32, f32, bool)] = match tool.kind {
            _ if tool.model.is_some() || tool.fingers.is_some() => &[],
            ToolKind::None => &[],
            ToolKind::Gripper => &[
                (0.03, 0.0, 0.0, 0.3, false),
                (0.006, 0.025, 0.3, 1.0, true),
                (0.006, -0.025, 0.3, 1.0, true),
            ],
            ToolKind::Suction => &[(0.008, 0.0, 0.0, 0.85, false), (0.02, 0.0, 0.85, 1.0, true)],
            ToolKind::Magnet => &[(0.035, 0.0, 0.0, 0.9, false), (0.035, 0.0, 0.9, 1.0, true)],
            ToolKind::Pen => &[(0.006, 0.0, 0.0, 0.9, false), (0.002, 0.0, 0.9, 1.0, true)],
            ToolKind::Torch => &[
                (0.015, 0.0, 0.0, 0.85, false),
                (0.006, 0.0, 0.85, 1.0, true),
            ],
            ToolKind::Screwdriver => &[(0.025, 0.0, 0.0, 0.7, false), (0.003, 0.0, 0.7, 1.0, true)],
        };
        parts
            .iter()
            .map(|&(radius, y, from, to, tip)| {
                let half = (to - from) * length / 2.0;
                let mut v = Visual {
                    vertices: Vec::new(),
                    triangles: Vec::new(),
                    color: if tip { DARK } else { LIGHT },
                };
                // Parry's cylinders stand along y.
                let at = Pose::from_parts(
                    Vector::new(0.0, y, from * length + half),
                    Rotation::from_rotation_x(FRAC_PI_2),
                );
                let shape = SharedShape::cylinder(half, radius);
                triangulate(&*shape, at, &mut v.vertices, &mut v.triangles);
                v
            })
            .collect()
    }

    /// Where the tool point is now.
    pub fn tool(&self, world: &PhysicsWorld) -> Pose {
        self.placed(world, self.chain.tool(&self.values(world)))
    }

    /// Where the link called `name` is now, or with "tool", the tool point.
    /// None for a link that is not there, or that nothing can sit on.
    pub fn frame(&self, world: &PhysicsWorld, name: &str) -> Option<Pose> {
        if name == self.tool_label {
            return Some(self.tool(world));
        }
        let (_, body, at) = self.mounts.iter().find(|(n, ..)| n == name)?;
        Some(*world.bodies[*body].position() * *at)
    }

    /// The names of the links that sensors can sit on.
    pub fn mounts(&self) -> impl Iterator<Item = &str> {
        self.mounts.iter().map(|(name, ..)| name.as_str())
    }

    /// Every body of the arm.
    pub fn bodies(&self) -> impl Iterator<Item = RigidBodyHandle> {
        self.links.iter().flatten().copied()
    }

    /// Stops every joint, after the arm was put somewhere else.
    pub fn still(&self, world: &mut PhysicsWorld) {
        let first = self.joints.first();
        if let Some((body, _)) = first.and_then(|j| world.multibody_joints.get_mut(j.handle)) {
            body.generalized_velocity_mut().fill(0.0);
        }
    }

    /// The values of the joints from the base to the tool, now.
    fn values(&self, world: &PhysicsWorld) -> Vec<f64> {
        (self.chain.limits.iter())
            .map(|l| {
                self.joints
                    .iter()
                    .find(|j| j.name == l.name)
                    .and_then(|j| {
                        let (body, id) = world.multibody_joints.get(j.handle)?;
                        Some(f64::from(body.link(id)?.joint().coords()[j.axis as usize]))
                    })
                    .unwrap_or(0.0)
            })
            .collect()
    }

    /// A pose from the base of the arm, in the world.
    fn placed(&self, world: &PhysicsWorld, t: Isometry3<f64>) -> Pose {
        let v = t.translation.vector.map(|v| v as f32);
        let r = t.rotation.coords.map(|v| v as f32);
        *world.bodies[self.base].position()
            * self.frame
            * Pose::from_parts(
                Vector::new(v.x, v.y, v.z),
                Rotation::from_xyzw(r.x, r.y, r.z, r.w).normalize(),
            )
    }

    /// Turns the tool on or off, changes it, and moves what it holds.
    fn use_hand(&mut self, world: &mut PhysicsWorld) {
        let h = &self.hand;
        let drawing = h.on && h.tools[h.fitted].kind.draws();
        // Finding the tool takes a while: only when there is something to do.
        if h.held.is_none() && h.order.is_none() && h.switch.is_none() && !drawing {
            return;
        }
        let tool = self.tool(world);
        if let Some((body, at, _)) = self.hand.held {
            world.bodies[body].set_next_kinematic_position(tool * at);
        }
        if let Some(i) = self.hand.switch.take() {
            self.let_go(world);
            self.set_fingers(false);
            (self.hand.fitted, self.hand.on, self.hand.last) = (i, false, None);
            self.chain.set_tool(&self.hand.tools[i]);
            self.set_fingers(false);
            return;
        }
        if drawing {
            self.draw(world, tool);
        }
        let Some(on) = self.hand.order.take() else {
            return;
        };
        self.set_fingers(on);
        (self.hand.on, self.hand.last, self.hand.note) = (on, None, None);
        // The simulation does not hold things by friction: that would need
        // fingers modelled much more exactly. It takes what the tool point is
        // in or near, as long as the tool is on.
        if !on {
            self.let_go(world);
        } else if self.hand.held.is_none() && self.hand.tools[self.hand.fitted].kind.takes() {
            self.take(world, tool);
        }
    }

    /// Moves the fingers of a gripper whose fingers are joints of the URDF.
    fn set_fingers(&mut self, closed: bool) {
        let Some(g) = &self.hand.tools[self.hand.fitted].fingers else {
            return;
        };
        let wanted = if closed { &g.closed } else { &g.open };
        for (name, v) in g.joints.iter().zip(wanted) {
            if let Some(j) = self.joints.iter_mut().find(|j| j.name == *name) {
                j.target = *v;
            }
        }
    }

    /// Takes the nearest loose thing that the tool can take, if any.
    fn take(&mut self, world: &mut PhysicsWorld, tool: Pose) {
        let cfg = &self.hand.tools[self.hand.fitted];
        let (kind, reach, payload) = (cfg.kind, cfg.reach as f32, cfg.payload);
        let name = cfg.name.clone();
        if kind == ToolKind::Suction && (tool.rotation * Vector::Z).z > -DOWN {
            self.hand.note = Some(format!("The {name} must point down onto a box."));
            return;
        }
        let tip = tool.translation;
        let mut close = Vec::new();
        reachable(world, tip, reach, &mut close);
        let near = (close.iter())
            .filter_map(|h| world.colliders.get(*h))
            .filter(|c| !is_robot(c.user_data))
            .filter(|c| kind != ToolKind::Magnet || c.user_data == METAL)
            .filter_map(|c| {
                let body = c.parent()?;
                let shape = c.shape();
                let gap = match kind {
                    ToolKind::Suction => above_top(c, &tool)?,
                    _ => shape.distance_to_point(c.position(), tip, true),
                };
                world.bodies[body].is_dynamic().then_some((body, gap))
            })
            .filter(|(_, d)| *d <= reach)
            .min_by(|a, b| a.1.total_cmp(&b.1));
        let Some((body, _)) = near else {
            return;
        };
        let mass = world.bodies[body].mass();
        if let Some(most) = payload
            && f64::from(mass) > most
        {
            let too = format!("That weighs {mass:.1} kg; the {name} takes up to {most} kg.");
            self.hand.note = Some(too);
            return;
        }
        // The arm itself may lift less than its tool takes.
        if let Some(most) = self.payload
            && f64::from(mass) > most
        {
            let too = format!("That weighs {mass:.1} kg; the arm lifts up to {most} kg.");
            self.hand.note = Some(too);
            return;
        }
        let b = &mut world.bodies[body];
        let at = tool.inverse() * *b.position();
        b.set_body_type(RigidBodyType::KinematicPositionBased, true);
        // The fingers only close to just around it, and with physics they
        // would push it and the arm about.
        let colliders = b.colliders().to_vec();
        let first = colliders.first();
        let mark = first.map_or(0, |c| world.colliders[*c].user_data);
        for c in colliders {
            world.colliders[c].user_data = HELD;
            world.colliders[c].set_sensor(true);
        }
        self.hand.held = Some((body, at, mark));
    }

    /// Lets go of what the tool holds, if anything.
    fn let_go(&mut self, world: &mut PhysicsWorld) {
        let Some((body, _, mark)) = self.hand.held.take() else {
            return;
        };
        let b = &mut world.bodies[body];
        b.set_body_type(RigidBodyType::Dynamic, true);
        b.set_linvel(Vector::ZERO, true);
        b.set_angvel(Vector::ZERO, true);
        for c in b.colliders().to_vec() {
            world.colliders[c].user_data = mark;
            world.colliders[c].set_sensor(false);
        }
    }

    /// Leaves a line where a pen or a torch touches a surface.
    fn draw(&mut self, world: &PhysicsWorld, tool: Pose) {
        let cfg = &self.hand.tools[self.hand.fitted];
        let (reach, tip) = (cfg.reach as f32, tool.translation);
        let mut near = std::mem::take(&mut self.hand.near);
        reachable(world, tip, reach, &mut near);
        let touched = (near.iter())
            .filter_map(|h| world.colliders.get(*h))
            .filter(|c| !is_robot(c.user_data))
            .filter(|c| ![HELD, FENCE].contains(&c.user_data))
            .map(|c| {
                let on = c.shape().project_point(c.position(), tip, false);
                (on.point, (on.point - tip).length())
            })
            .filter(|(_, d)| *d <= reach)
            .min_by(|a, b| a.1.total_cmp(&b.1));
        self.hand.near = near;
        let Some((at, _)) = touched else {
            self.hand.last = None;
            return;
        };
        let Some(from) = self.hand.last else {
            self.hand.last = Some(at);
            return;
        };
        if (at - from).length() < STROKE_STEP {
            return;
        }
        if self.hand.drawn.len() < MOST_STROKES {
            let color = match cfg.kind {
                ToolKind::Torch => [1.0, 0.5, 0.1],
                _ => [0.1, 0.2, 0.6],
            };
            self.hand.drawn.push(Stroke {
                from: from.to_array(),
                to: at.to_array(),
                width: cfg.width as f32,
                color,
            });
        }
        self.hand.last = Some(at);
    }

    pub(super) fn actuate(&mut self, world: &mut PhysicsWorld, now: f64) {
        self.use_hand(world);
        for j in &mut self.joints {
            j.speed = 0.0;
        }
        if let Some((start, points)) = &self.run {
            let t = now - start;
            if let Some(w) = points.windows(2).find(|w| t < w[1].0) {
                let span = w[1].0 - w[0].0;
                let f = ((t - w[0].0) / span).clamp(0.0, 1.0);
                for (i, j) in self.joints.iter_mut().enumerate() {
                    let (a, b) = (w[0].1[i], w[1].1[i]);
                    j.target = a + (b - a) * f;
                    j.speed = (b - a) / span;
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
        for j in &self.joints {
            if let Some((body, id)) = world.multibody_joints.get_mut(j.handle)
                && let Some(link) = body.link_mut(id)
            {
                let damping = 2.0 * STIFFNESS.sqrt();
                link.joint.data.set_motor(
                    j.axis,
                    j.target as f32,
                    j.speed as f32,
                    STIFFNESS,
                    damping,
                );
                link.joint.data.set_motor_max_force(j.axis, j.max_force);
            }
        }
    }

    pub fn state(&self, world: &PhysicsWorld, header: Header) -> JointState {
        let n = self.joints.len();
        let mut out = JointState {
            header,
            name: Vec::with_capacity(n),
            position: Vec::with_capacity(n),
            velocity: Vec::with_capacity(n),
            ..Default::default()
        };
        for j in &self.joints {
            let Some((body, id)) = world.multibody_joints.get(j.handle) else {
                continue;
            };
            let Some(link) = body.link(id) else { continue };
            out.name.push(match self.name.as_str() {
                "" => j.name.clone(),
                arm => format!("{arm}/{}", j.name),
            });
            out.position
                .push(link.joint().coords()[j.axis as usize] as f64);
            out.velocity.push(body.joint_velocity(link)[0] as f64);
        }
        out
    }
}

/// The name of a joint of the arm called `arm`, from its name `n` in a
/// message: the same for the first arm, whose `arm` is empty, and without
/// "<arm>/" in front for the others. None for a joint of another arm.
fn joint_of<'a>(arm: &str, n: &'a str) -> Option<&'a str> {
    match arm {
        "" => Some(n),
        _ => n.strip_prefix(arm)?.strip_prefix('/'),
    }
}

/// Each link of the URDF that sensors can sit on: its name, the body it is
/// part of, and where on that body it is. The loader leaves out links with
/// nothing of their own, such as a flange's frame: those are where their
/// fixed joints put them on the link they hang from.
fn frames(
    urdf: &urdf_rs::Robot,
    links: &[Option<RigidBodyHandle>],
) -> Vec<(String, RigidBodyHandle, Pose)> {
    let body = |name: &str| {
        let i = urdf.links.iter().position(|l| l.name == name)?;
        links.get(i).copied().flatten()
    };
    let mut out = Vec::new();
    for link in &urdf.links {
        let (mut name, mut at) = (link.name.as_str(), Pose::IDENTITY);
        for _ in 0..=urdf.joints.len() {
            if let Some(b) = body(name) {
                out.push((link.name.clone(), b, at));
                break;
            }
            let up = |j: &&urdf_rs::Joint| j.child.link == name;
            let Some(j) = urdf.joints.iter().find(up) else {
                break;
            };
            if j.joint_type != JointType::Fixed {
                break;
            }
            at = origin(&j.origin) * at;
            name = &j.parent.link;
        }
    }
    out
}

/// A URDF origin as a pose.
fn origin(o: &urdf_rs::Pose) -> Pose {
    let [roll, pitch, yaw] = o.rpy.0.map(|v| v as f32);
    let turn = Rotation::from_rotation_z(yaw)
        * Rotation::from_rotation_y(pitch)
        * Rotation::from_rotation_x(roll);
    Pose::from_parts(Vector::from(o.xyz.0.map(|v| v as f32)), turn)
}

/// Puts into `out` the colliders that may be within `reach` of `tip`: those
/// whose boxes in the broad phase come that near, in the order of the
/// collider set, so that ties between them go as over all colliders.
fn reachable(world: &PhysicsWorld, tip: Vector, reach: f32, out: &mut Vec<ColliderHandle>) {
    // A little more, so that rounding leaves nothing out.
    let around = Aabb::from_half_extents(tip, Vector::splat(reach + 0.01));
    let query = world.query_pipeline();
    out.clear();
    out.extend(query.intersect_aabb_conservative(around).map(|(h, _)| h));
    out.sort_unstable_by_key(|h| h.into_raw_parts().0);
}

/// How far the tool point is above the top of a box, if it is over that top
/// and the top is level enough.
fn above_top(c: &Collider, tool: &Pose) -> Option<f32> {
    let half = c.shape().as_cuboid()?.half_extents;
    let at = c.position().inverse() * tool.translation;
    let up = c.position().rotation.inverse() * Vector::Z;
    // The face that looks up most.
    let k = (0..3_usize).max_by(|&a, &b| up[a].abs().total_cmp(&up[b].abs()))?;
    let over = (0..3).filter(|&j| j != k).all(|j| at[j].abs() <= half[j]);
    let height = up[k].signum() * at[k] - half[k];
    let fits = up[k].abs() >= FLAT && over && height >= -0.005;
    fits.then_some(height.max(0.0))
}
