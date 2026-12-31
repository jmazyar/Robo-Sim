//! The 3D model of a robot. It is only for show: the physics has shapes of its
//! own.

use crate::{Visual, triangulate};
use anyhow::Context;
use nalgebra::{Matrix3, Matrix3xX, Vector3};
use rapier3d::prelude::*;
use robo_brain::kinematics::Skeleton;
use robo_msgs::{Gait, RobotConfig, RobotKind};
use std::collections::BTreeMap;
use std::f32::consts::FRAC_PI_2;
use std::path::Path;
use std::sync::{Mutex, PoisonError};
use urdf_rs::{Geometry, JointType};

struct Part {
    link: usize,
    /// Within the link.
    at: Pose,
    vertices: Vec<[f32; 3]>,
    triangles: Vec<[u32; 3]>,
    color: [f32; 3],
}

/// A leg of a model that walks: the link of its foot, and the joints that
/// move it, by their place in the skeleton.
struct Leg {
    foot: usize,
    joints: Vec<usize>,
    /// Every joint from the root down to the foot, the fixed ones included.
    chain: Vec<usize>,
}

/// The angles of the joints asked for, how far the body sank, and the
/// angles that the legs were bent to for them.
type Bent = (Vec<f64>, f64, Vec<f64>);

/// How long the joints take to go to a body pose far away, in seconds. To
/// one nearby they take less, down to a fifth of it.
const EASE: f32 = 0.8;

/// A moving joint of a robot's 3D model, where it is now.
#[derive(Clone, Debug, PartialEq)]
pub struct BodyJoint {
    pub name: String,
    /// Where the joint is, in the world, x/y/z in metres (z up).
    pub at: [f32; 3],
    /// The axis it turns about, in the world, unit length.
    pub axis: [f32; 3],
    /// Its angle now, in rad, and its limits from the model if it has them.
    pub angle: f64,
    pub limits: Option<[f64; 2]>,
    /// The name of the nearest moving joint above it in the model, past
    /// any fixed ones: None for a joint at the top.
    pub parent: Option<String>,
}

/// How a joint of the skeleton moves: its axis in its child link, and its
/// limits, if the model gives them.
#[derive(Clone, Copy)]
struct Hinge {
    axis: Vector3<f64>,
    limits: Option<[f64; 2]>,
}

/// How far around a point the top of a robot's body is looked for, in
/// metres.
const AROUND: f32 = 0.08;

/// How many times the legs are bent closer to where the feet should be.
const BEND_ROUNDS: usize = 12;
/// How far a joint is turned to see how the foot moves, in rad.
const NUDGE: f64 = 1e-4;
/// Keeps the bending calm where a leg is nearly straight.
const DAMPING: f64 = 1e-4;

pub(crate) struct Skin {
    skeleton: Skeleton,
    parts: Vec<Part>,
    origin: Vector,
    posture: BTreeMap<String, f64>,
    gait: Gait,
    top_speed: f32,
    /// How fast it walks, from 0 to 1, and where it is in the step cycle.
    effort: f32,
    phase: f64,
    last: Option<(Vector, Vector)>,
    /// The legs of a robot that walks, which bend while it sits.
    legs: Vec<Leg>,
    /// Whether a foot can be found along its leg alone, without placing
    /// every link: not where two joints have the same name or child link.
    quick: bool,
    /// The legs bent last: a robot that sits still needs them again and
    /// again.
    bent: Mutex<Option<Bent>>,
    /// How each joint moves, by its place in the skeleton: None for a fixed
    /// one.
    hinges: Vec<Option<Hinge>>,
    /// Body poses by their names: the angles of some joints, by name.
    poses: BTreeMap<String, BTreeMap<String, f64>>,
    /// The angles that the joints are held at instead of their rest, by
    /// name.
    held: BTreeMap<String, f64>,
    /// The angle of each joint as it is shown now, without the steps, by its
    /// place in the skeleton; where it began to move from; and where it goes.
    shown: Vec<f64>,
    from: Vec<f64>,
    goal: Vec<f64>,
    /// How far the joints are on their way to `goal`, from 0 to 1, and how
    /// much of the way they go in a second.
    way: f32,
    pace: f32,
    /// The names of the model's links, in the URDF's order: sensors and
    /// lights may sit on them.
    link_names: Vec<String>,
}

const LIGHT: [f32; 3] = [0.85, 0.87, 0.90];
const ORANGE: [f32; 3] = [0.93, 0.55, 0.15];

impl Skin {
    pub fn of(cfg: &RobotConfig) -> anyhow::Result<Option<Self>> {
        let (skin, gait, speed) = match &cfg.kind {
            RobotKind::Mobile(m) => (&m.skin, Gait::default(), m.max_speed),
            RobotKind::Drone(d) => (&d.skin, Gait::default(), d.max_speed),
            RobotKind::Legged(l) => (&l.skin, l.gait.clone(), l.max_speed),
            RobotKind::Arm(a) => return Self::load(&a.urdf).map(Some),
        };
        let Some(model) = &skin.model else {
            return Ok(None);
        };
        let mut out = Self {
            origin: Vector::from(skin.origin.map(|v| v as f32)),
            posture: skin.pose.clone(),
            poses: skin.poses.clone(),
            gait,
            top_speed: speed as f32,
            ..Self::load(model)?
        };
        if matches!(cfg.kind, RobotKind::Legged(_)) {
            out.legs = out.find_legs();
        }
        out.hold(None);
        out.shown.clone_from(&out.goal);
        out.from.clone_from(&out.goal);
        out.way = 1.0;
        Ok(Some(out))
    }

    /// The legs: the joints above each of the lowest links that have none
    /// below them, which are the feet.
    fn find_legs(&self) -> Vec<Leg> {
        let joints: Vec<(usize, usize, bool)> = self.skeleton.joints().collect();
        let rest = self.skeleton.poses(|name| self.rest(name));
        let leaves: Vec<usize> = (0..rest.len())
            .filter(|l| !joints.iter().any(|(parent, _, _)| parent == l))
            .collect();
        let z = |l: &usize| rest[*l].translation.vector.z;
        let low = leaves.iter().map(z).fold(f64::INFINITY, f64::min);
        let high = leaves.iter().map(z).fold(f64::NEG_INFINITY, f64::max);
        let mut legs = Vec::new();
        for &foot in &leaves {
            if z(&foot) > low + 0.25 * (high - low) {
                continue;
            }
            let (mut moving, mut chain, mut link) = (Vec::new(), Vec::new(), foot);
            while let Some(i) = joints.iter().position(|(_, child, _)| *child == link) {
                if joints[i].2 {
                    moving.push(i);
                }
                chain.push(i);
                link = joints[i].0;
            }
            chain.reverse();
            if !moving.is_empty() {
                legs.push(Leg {
                    foot,
                    joints: moving,
                    chain,
                });
            }
        }
        legs
    }

    /// The angle of a joint while the robot stands still.
    fn rest(&self, name: &str) -> f64 {
        self.posture.get(name).copied().unwrap_or(0.0)
    }

    /// The model of a URDF, such as an arm's, whose links are placed by
    /// `place`.
    pub fn load(urdf: &Path) -> anyhow::Result<Self> {
        let robot = urdf_rs::read_file(urdf)
            .with_context(|| format!("cannot read URDF file {}", urdf.display()))?;
        let folder = urdf.parent().unwrap_or(Path::new("."));
        Self::from_robot(&robot, folder)
    }

    /// The same, from the URDF's robot, whose mesh files are in `folder`.
    fn from_robot(robot: &urdf_rs::Robot, folder: &Path) -> anyhow::Result<Self> {
        let mut parts = Vec::new();
        for (link, l) in robot.links.iter().enumerate() {
            let plain = if link % 2 == 0 { LIGHT } else { ORANGE };
            let shown: Vec<_> = if l.visual.is_empty() {
                l.collision
                    .iter()
                    .map(|c| (&c.origin, &c.geometry, None))
                    .collect()
            } else {
                let paint = |v: &urdf_rs::Visual| {
                    let m = v.material.as_ref()?;
                    let named = robot.materials.iter().find(|n| n.name == m.name);
                    let c = m.color.as_ref().or_else(|| named?.color.as_ref())?;
                    let [r, g, b, _] = c.rgba.0;
                    Some([r, g, b].map(|v| v as f32))
                };
                l.visual
                    .iter()
                    .map(|v| (&v.origin, &v.geometry, paint(v)))
                    .collect()
            };
            for (origin, geometry, color) in shown {
                let [r, p, y] = origin.rpy.0.map(|v| v as f32);
                let turn = Rotation::from_rotation_z(y)
                    * Rotation::from_rotation_y(p)
                    * Rotation::from_rotation_x(r);
                let at = Pose::from_parts(Vector::from(origin.xyz.0.map(|v| v as f32)), turn);
                let (vertices, triangles) = mesh(geometry, folder)?;
                parts.push(Part {
                    link,
                    at,
                    vertices,
                    triangles,
                    color: color.unwrap_or(plain),
                });
            }
        }
        let skeleton = Skeleton::new(robot)?;
        let hinges = hinges(robot, &skeleton);
        let rest = vec![0.0; hinges.len()];
        Ok(Self {
            quick: !clashes(robot),
            skeleton,
            parts,
            origin: Vector::ZERO,
            posture: BTreeMap::new(),
            gait: Gait::default(),
            top_speed: 1.0,
            effort: 0.0,
            phase: 0.0,
            last: None,
            legs: Vec::new(),
            bent: Mutex::new(None),
            hinges,
            poses: BTreeMap::new(),
            held: BTreeMap::new(),
            shown: rest.clone(),
            from: rest.clone(),
            goal: rest,
            way: 1.0,
            pace: 1.0,
            link_names: robot.links.iter().map(|l| l.name.clone()).collect(),
        })
    }

    /// The body pose with this name, if the model has one.
    pub fn body_pose(&self, name: &str) -> Option<&BTreeMap<String, f64>> {
        self.poses.get(name)
    }

    /// Holds the joints at `angles`, by name, the others at rest; with none,
    /// all at rest. They go there in up to `EASE` seconds, as it animates.
    pub fn hold(&mut self, angles: Option<BTreeMap<String, f64>>) {
        self.held = angles.unwrap_or_default();
        let goal: Vec<f64> = (self.skeleton.names().zip(&self.hinges))
            .map(|(name, hinge)| {
                let angle = self.held.get(name).copied().filter(|a| a.is_finite());
                let angle = angle.unwrap_or_else(|| self.rest(name));
                match hinge.and_then(|h| h.limits) {
                    Some([low, high]) => angle.clamp(low, high),
                    None => angle,
                }
            })
            .collect();
        let far = (self.shown.iter().zip(&goal))
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        let far = far as f32;
        self.from.clone_from(&self.shown);
        self.goal = goal;
        self.way = if far > 0.0 { 0.0 } else { 1.0 };
        self.pace = 1.0 / (EASE * far.clamp(0.2, 1.0));
    }

    /// The angles held now, by name: empty when none are.
    pub fn held(&self) -> &BTreeMap<String, f64> {
        &self.held
    }

    /// Whether the joints are where they are held, or at rest.
    pub fn arrived(&self) -> bool {
        self.way >= 1.0
    }

    /// Moves the joints on their way to where they are held. Returns whether
    /// they moved.
    fn ease(&mut self, dt: f32) -> bool {
        if self.way >= 1.0 || dt <= 0.0 {
            return false;
        }
        self.way = (self.way + dt * self.pace).min(1.0);
        let t = f64::from(self.way);
        // Slow at the start and at the end.
        let share = t * t * (3.0 - 2.0 * t);
        let ways = self.from.iter().zip(&self.goal);
        for (now, (from, goal)) in self.shown.iter_mut().zip(ways) {
            *now = from + (goal - from) * share;
        }
        true
    }

    pub fn visuals(&self) -> impl Iterator<Item = Visual> + '_ {
        self.parts.iter().map(|p| Visual {
            vertices: p.vertices.clone(),
            triangles: p.triangles.clone(),
            color: p.color,
        })
    }

    /// The pose of every visual, when the links are at `links`.
    pub fn place(&self, links: &[Pose]) -> Vec<Pose> {
        self.parts.iter().map(|p| links[p.link] * p.at).collect()
    }

    /// The pose of every visual of a robot that walks, drives or flies.
    /// `height` is that of `body` above the floor when it stands, and `sunk`
    /// how much lower it is now, as when it sits: the legs bend for it.
    pub fn pose(&self, body: &Pose, height: f32, sunk: f32) -> Vec<Pose> {
        let angles = self.angles(sunk);
        self.place(&self.links(body, height, &angles))
    }

    /// The moving joints, where they are now, with the body as `pose` has
    /// it.
    pub fn joints(&self, body: &Pose, height: f32, sunk: f32) -> Vec<BodyJoint> {
        let angles = self.angles(sunk);
        let links = self.links(body, height, &angles);
        let names: Vec<&str> = self.skeleton.names().collect();
        let tree: Vec<(usize, usize, bool)> = self.skeleton.joints().collect();
        // The nearest moving joint above the link `link`. The joint that
        // places a link comes before those below it, so this ends.
        let above = |mut link: usize| -> Option<String> {
            loop {
                let j = tree.iter().position(|&(_, child, _)| child == link)?;
                if self.hinges[j].is_some() {
                    return Some(names[j].to_owned());
                }
                link = tree[j].0;
            }
        };
        let steps = names.iter().zip(&tree).zip(&self.hinges).zip(&angles);
        steps
            .filter_map(|(((name, &(parent, child, _)), hinge), &angle)| {
                let hinge = (*hinge)?;
                let link = links[child];
                let axis = hinge.axis.cast::<f32>();
                let axis = link.rotation * Vector::new(axis.x, axis.y, axis.z);
                Some(BodyJoint {
                    name: (*name).to_owned(),
                    at: link.translation.to_array(),
                    axis: axis.normalize_or_zero().to_array(),
                    angle,
                    limits: hinge.limits,
                    parent: above(parent),
                })
            })
            .collect()
    }

    /// The angle of every joint, by its place in the skeleton, as they are
    /// drawn: where they are shown, the steps, and the legs bent for `sunk`.
    fn angles(&self, sunk: f32) -> Vec<f64> {
        let angles: Vec<f64> = (self.skeleton.names().zip(&self.shown))
            .map(|(name, &shown)| {
                let Some(j) = self.gait.joints.iter().find(|j| j.name == name) else {
                    return shown;
                };
                let (sin, cos) = (std::f64::consts::TAU * (self.phase + j.phase)).sin_cos();
                // The leg is in the air while it moves forward.
                shown + f64::from(self.effort) * (j.swing * sin + j.lift * cos.max(0.0))
            })
            .collect();
        self.crouch(angles, f64::from(sunk))
    }

    /// How high above the floor the top of the robot's body is around `at`,
    /// x and y in metres from the robot's centre, as it stands: the highest
    /// point there of the model's root link and of the links fixed to it,
    /// not of its legs or wheels. None where none of them is.
    pub fn top_at(&self, at: [f32; 2]) -> Option<f32> {
        let links = self.links(&Pose::IDENTITY, 0.0, &self.angles(0.0));
        let children: Vec<usize> = self.skeleton.joints().map(|(_, c, _)| c).collect();
        let mut body: Vec<bool> = (0..links.len()).map(|k| !children.contains(&k)).collect();
        // A joint comes after the one that places its parent.
        for (parent, child, moves) in self.skeleton.joints() {
            if !moves && body[parent] {
                body[child] = true;
            }
        }
        let near = |p: Vector| (p.x - at[0]).abs() < AROUND && (p.y - at[1]).abs() < AROUND;
        let mut top: Option<f32> = None;
        let mut higher = |z: f32| top = Some(top.map_or(z, |t| t.max(z)));
        for part in self.parts.iter().filter(|p| body[p.link]) {
            let pose = links[part.link] * part.at;
            let place = |v: &[f32; 3]| pose * Vector::from(*v);
            let placed: Vec<Vector> = part.vertices.iter().map(place).collect();
            for p in placed.iter().filter(|p| near(**p)) {
                higher(p.z);
            }
            // A wide face has no corner near the middle of it.
            for t in &part.triangles {
                if let Some(z) = over(t.map(|i| placed[i as usize]), at) {
                    higher(z);
                }
            }
        }
        top
    }

    /// The names of the model's links, in the URDF's order.
    pub fn link_names(&self) -> impl Iterator<Item = &str> {
        self.link_names.iter().map(String::as_str)
    }

    /// Where the link called `name` is in the world now, as `pose` places
    /// it, if the model has one of that name.
    pub fn link(&self, body: &Pose, height: f32, sunk: f32, name: &str) -> Option<Pose> {
        let k = self.link_names.iter().position(|n| n == name)?;
        let angles = self.angles(sunk);
        let chain = self.skeleton.chain_to(k);
        let l = self.skeleton.pose_along(&chain, |i| angles[i]);
        let root = *body * Pose::from_translation(self.origin - Vector::Z * height);
        let t = l.translation.vector.cast::<f32>();
        let q = l.rotation.coords.cast::<f32>();
        let at = Vector::new(t.x, t.y, t.z);
        let turn = Rotation::from_xyzw(q.x, q.y, q.z, q.w);
        Some(root * Pose::from_parts(at, turn))
    }

    /// Where every link is in the world, with the joints at `angles`.
    fn links(&self, body: &Pose, height: f32, angles: &[f64]) -> Vec<Pose> {
        let root = *body * Pose::from_translation(self.origin - Vector::Z * height);
        let links = self.skeleton.poses_by(|i| angles[i]);
        links
            .iter()
            .map(|l| {
                let t = l.translation.vector.cast::<f32>();
                let q = l.rotation.coords.cast::<f32>();
                root * Pose::from_parts(
                    Vector::new(t.x, t.y, t.z),
                    Rotation::from_xyzw(q.x, q.y, q.z, q.w),
                )
            })
            .collect()
    }

    /// Bends the legs so that the feet stay where they were while the body
    /// is `sunk` metres lower, as when a walking robot sits down. The same
    /// angles and depth as last time give the same legs at once.
    fn crouch(&self, angles: Vec<f64>, sunk: f64) -> Vec<f64> {
        if sunk <= 0.0 || self.legs.is_empty() {
            return angles;
        }
        let mut bent = self.bent.lock().unwrap_or_else(PoisonError::into_inner);
        if let Some((asked, depth, out)) = bent.as_ref()
            && depth.to_bits() == sunk.to_bits()
            && same(asked, &angles)
        {
            return out.clone();
        }
        let out = self.bend(angles.clone(), sunk);
        *bent = Some((angles, sunk, out.clone()));
        out
    }

    /// Bends the legs as `crouch` does, every time.
    fn bend(&self, mut angles: Vec<f64>, sunk: f64) -> Vec<f64> {
        // Where the feet were, before any leg bends.
        let goals: Vec<Vector3<f64>> = (self.legs.iter())
            .map(|leg| self.foot(leg, &angles) + Vector3::z() * sunk)
            .collect();
        for (leg, &goal) in self.legs.iter().zip(&goals) {
            for _ in 0..BEND_ROUNDS {
                let now = self.foot(leg, &angles);
                let miss = goal - now;
                if miss.norm() < 1e-4 {
                    break;
                }
                // How the foot moves as each joint turns.
                let mut moves = Matrix3xX::<f64>::zeros(leg.joints.len());
                for (k, &j) in leg.joints.iter().enumerate() {
                    angles[j] += NUDGE;
                    moves.set_column(k, &((self.foot(leg, &angles) - now) / NUDGE));
                    angles[j] -= NUDGE;
                }
                // Damped least squares.
                let square = &moves * moves.transpose() + Matrix3::identity() * DAMPING;
                let Some(inverse) = square.try_inverse() else {
                    break;
                };
                let turn = moves.transpose() * (inverse * miss);
                for (k, &j) in leg.joints.iter().enumerate() {
                    angles[j] += turn[k];
                }
            }
        }
        angles
    }

    /// Where the foot of `leg` is, with the joints at `angles`: exactly where
    /// `Skeleton::poses_by` puts it, without placing the other links.
    fn foot(&self, leg: &Leg, angles: &[f64]) -> Vector3<f64> {
        if !self.quick {
            let links = self.skeleton.poses_by(|i| angles[i]);
            return links[leg.foot].translation.vector;
        }
        let at = self.skeleton.pose_along(&leg.chain, |i| angles[i]);
        at.translation.vector
    }

    /// Steps as fast as the body moves, and turns the joints on their way to
    /// where they are held. Returns whether the legs or the joints may have
    /// moved where they are seen.
    pub fn animate(&mut self, body: &Pose, dt: f32) -> bool {
        // Less effort than this moves the legs too little to be seen.
        const SEEN: f32 = 1e-3;
        let eased = self.ease(dt);
        if self.gait.period <= 0.0 || dt <= 0.0 {
            return eased;
        }
        let was = self.effort;
        // Sitting down or getting up takes no steps.
        let at = body.translation;
        let now = (Vector::new(at.x, at.y, 0.0), body.rotation * Vector::X);
        if let Some(last) = self.last.replace(now) {
            // Turning on the spot also takes steps.
            let moved = (now.0 - last.0).length() + 0.3 * (now.1 - last.1).length();
            let effort = (moved / dt / self.top_speed).min(1.0);
            // Even a slow walk lifts the feet visibly.
            let effort = if effort > 0.03 {
                0.35 + 0.65 * effort
            } else {
                0.0
            };
            self.effort += (effort - self.effort) * (1.0 - (-dt / 0.15).exp());
            self.phase = (self.phase + f64::from(dt) / self.gait.period).fract();
        }
        eased || was > SEEN || self.effort > SEEN
    }
}

/// How each joint of `skeleton`, made from `robot`, moves, by its place in
/// the skeleton: None for one that does not.
fn hinges(robot: &urdf_rs::Robot, skeleton: &Skeleton) -> Vec<Option<Hinge>> {
    let steps = skeleton.names().zip(skeleton.joints());
    steps
        .map(|(name, (_, child, moves))| {
            let child = &robot.links.get(child)?.name;
            let same = |j: &&urdf_rs::Joint| j.name == name && j.child.link == *child;
            let joint = robot.joints.iter().find(same)?;
            let axis = Vector3::from(joint.axis.xyz.0).try_normalize(1e-9)?;
            let limits = match joint.joint_type {
                JointType::Revolute | JointType::Prismatic => {
                    let (low, high) = (joint.limit.lower, joint.limit.upper);
                    (low < high).then_some([low, high])
                }
                _ => None,
            };
            moves.then_some(Hinge { axis, limits })
        })
        .collect()
}

/// Whether two joints of `robot` have the same name or the same child
/// link, as only the skeleton knows which one counts.
fn clashes(robot: &urdf_rs::Robot) -> bool {
    let joints = &robot.joints;
    let clash = |(k, j): (usize, &urdf_rs::Joint)| {
        let before = &joints[..k];
        before
            .iter()
            .any(|o| o.name == j.name || o.child.link == j.child.link)
    };
    joints.iter().enumerate().any(clash)
}

/// Whether `a` and `b` are the very same numbers.
fn same(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits())
}

type Mesh = (Vec<[f32; 3]>, Vec<[u32; 3]>);

fn mesh(geometry: &Geometry, folder: &Path) -> anyhow::Result<Mesh> {
    let upright = Pose::from_rotation(Rotation::from_rotation_x(FRAC_PI_2));
    let (mut vertices, mut triangles) = (Vec::new(), Vec::new());
    let (shape, at) = match geometry {
        Geometry::Box { size } => {
            let [x, y, z] = size.0.map(|v| v as f32 / 2.0);
            (SharedShape::cuboid(x, y, z), Pose::IDENTITY)
        }
        Geometry::Cylinder { radius, length } => (
            SharedShape::cylinder(*length as f32 / 2.0, *radius as f32),
            upright,
        ),
        Geometry::Capsule { radius, length } => (
            SharedShape::capsule_z(*length as f32 / 2.0, *radius as f32),
            Pose::IDENTITY,
        ),
        Geometry::Sphere { radius } => (SharedShape::ball(*radius as f32), Pose::IDENTITY),
        Geometry::Mesh { filename, scale } => {
            let file = folder.join(filename);
            let scene = mesh_loader::Loader::default()
                .load(&file)
                .with_context(|| format!("cannot read the mesh {}", file.display()))?;
            let s = scale.map_or([1.0; 3], |s| s.0.map(|v| v as f32));
            for m in &scene.meshes {
                let first = vertices.len() as u32;
                vertices.extend(
                    m.vertices
                        .iter()
                        .map(|v| [v[0] * s[0], v[1] * s[1], v[2] * s[2]]),
                );
                triangles.extend(m.faces.iter().map(|t| t.map(|i| i + first)));
            }
            return Ok((vertices, triangles));
        }
    };
    triangulate(&*shape, at, &mut vertices, &mut triangles);
    Ok((vertices, triangles))
}

/// How high the triangle `t` is straight above or below `at`, if it is.
fn over(t: [Vector; 3], at: [f32; 2]) -> Option<f32> {
    let [a, b, c] = t;
    let d = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y);
    if d.abs() < 1e-9 {
        return None;
    }
    let (x, y) = (at[0] - c.x, at[1] - c.y);
    let u = ((b.y - c.y) * x + (c.x - b.x) * y) / d;
    let v = ((c.y - a.y) * x + (a.x - c.x) * y) / d;
    let w = 1.0 - u - v;
    let inside = [u, v, w].iter().all(|k| *k >= -1e-5);
    inside.then_some(u * a.z + v * b.z + w * c.z)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two legs, each hung from the body by a fixed joint, with a hip and a
    /// knee.
    const LEGS: &str = "<robot name=\"legs\"><link name=\"body\"/>\
        <link name=\"hip_l\"/><link name=\"thigh_l\"/><link name=\"foot_l\"/>\
        <link name=\"hip_r\"/><link name=\"thigh_r\"/><link name=\"foot_r\"/>\
        <joint name=\"mount_l\" type=\"fixed\"><parent link=\"body\"/><child link=\"hip_l\"/>\
        <origin xyz=\"0.2 0.1 0\" rpy=\"0.1 0 0.2\"/></joint>\
        <joint name=\"mount_r\" type=\"fixed\"><parent link=\"body\"/><child link=\"hip_r\"/>\
        <origin xyz=\"0.2 -0.1 0\" rpy=\"-0.1 0 -0.2\"/></joint>\
        <joint name=\"hip_l\" type=\"revolute\"><parent link=\"hip_l\"/><child link=\"thigh_l\"/>\
        <origin xyz=\"0 0.05 -0.05\"/><axis xyz=\"0 1 0\"/>\
        <limit lower=\"-2\" upper=\"2\" effort=\"1\" velocity=\"1\"/></joint>\
        <joint name=\"hip_r\" type=\"revolute\"><parent link=\"hip_r\"/><child link=\"thigh_r\"/>\
        <origin xyz=\"0 -0.05 -0.05\"/><axis xyz=\"0 1 0\"/>\
        <limit lower=\"-2\" upper=\"2\" effort=\"1\" velocity=\"1\"/></joint>\
        <joint name=\"knee_l\" type=\"revolute\"><parent link=\"thigh_l\"/><child link=\"foot_l\"/>\
        <origin xyz=\"0 0 -0.2\"/><axis xyz=\"0 1 0\"/>\
        <limit lower=\"-2\" upper=\"2\" effort=\"1\" velocity=\"1\"/></joint>\
        <joint name=\"knee_r\" type=\"revolute\"><parent link=\"thigh_r\"/><child link=\"foot_r\"/>\
        <origin xyz=\"0 0 -0.2\"/><axis xyz=\"0 1 0\"/>\
        <limit lower=\"-2\" upper=\"2\" effort=\"1\" velocity=\"1\"/></joint></robot>";

    /// A body 0.1 m thick, a head fixed on its front that stands 0.1 m
    /// higher, and a leg that hangs from a hinge.
    const BODY: &str = "<robot name=\"body\"><link name=\"body\"><visual>\
        <geometry><box size=\"0.6 0.3 0.1\"/></geometry></visual></link>\
        <link name=\"head\"><visual><origin xyz=\"0 0 0.1\"/>\
        <geometry><box size=\"0.1 0.1 0.1\"/></geometry></visual></link>\
        <link name=\"leg\"><visual><origin xyz=\"0 0 -0.1\"/>\
        <geometry><box size=\"0.05 0.05 0.5\"/></geometry></visual></link>\
        <joint name=\"neck\" type=\"fixed\"><parent link=\"body\"/>\
        <child link=\"head\"/><origin xyz=\"0.25 0 0\"/></joint>\
        <joint name=\"hip\" type=\"revolute\"><parent link=\"body\"/>\
        <child link=\"leg\"/><origin xyz=\"0 0 0\"/><axis xyz=\"0 1 0\"/>\
        <limit lower=\"-2\" upper=\"2\" effort=\"1\" velocity=\"1\"/></joint></robot>";

    /// The top of the body is that of the model's body and what is fixed on
    /// it, not of a leg that moves, and it stands as high as the model's
    /// origin lifts it.
    #[test]
    fn the_top_of_the_body_is_found_where_it_is() {
        let robot = urdf_rs::read_from_string(BODY).unwrap();
        let mut skin = Skin::from_robot(&robot, Path::new(".")).unwrap();
        skin.origin = Vector::new(0.0, 0.0, 0.3);
        let near = |at: [f32; 2], top: f32| {
            let found = skin.top_at(at);
            assert!(found.is_some_and(|t| (t - top).abs() < 1e-4), "{found:?}");
        };
        // The leg's top, 0.15 m up, is not the body's.
        near([0.0, 0.0], 0.35);
        near([0.25, 0.0], 0.45);
        assert_eq!(skin.top_at([1.0, 0.0]), None);
    }

    /// A foot found along its leg alone is exactly where the whole skeleton
    /// puts it, and the legs bend the same with it, without it, and from
    /// what was kept of the last time.
    #[test]
    fn feet_and_bent_legs_are_the_same_the_quick_way() {
        let robot = urdf_rs::read_from_string(LEGS).unwrap();
        let mut skin = Skin::from_robot(&robot, Path::new(".")).unwrap();
        skin.legs = skin.find_legs();
        assert!(!skin.legs.is_empty());
        assert!(skin.quick);
        let count = skin.skeleton.names().count();
        let angles: Vec<f64> = (0..count).map(|k| 0.3 * k as f64 - 0.4).collect();
        let links = skin.skeleton.poses_by(|i| angles[i]);
        for leg in &skin.legs {
            assert_eq!(skin.foot(leg, &angles), links[leg.foot].translation.vector);
        }
        let bent = skin.bend(angles.clone(), 0.05);
        assert_ne!(bent, angles);
        assert_eq!(skin.crouch(angles.clone(), 0.05), bent);
        assert_eq!(skin.crouch(angles.clone(), 0.05), bent);
        assert_eq!(skin.crouch(angles.clone(), 0.0), angles);
        let slow = Skin {
            quick: false,
            ..skin
        };
        assert_eq!(slow.bend(angles.clone(), 0.05), bent);
    }
}
