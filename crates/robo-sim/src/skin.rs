//! The 3D model of a robot. It is only for show: the physics has shapes of its
//! own.

use crate::{Visual, triangulate};
use anyhow::Context;
use nalgebra::{Isometry3, Matrix3, Matrix3xX, Unit, UnitQuaternion, Vector3};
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

/// How a joint of the skeleton moves its child link: not at all, along its
/// axis, or around it.
#[derive(Clone, Copy)]
enum Motion {
    Fixed,
    Slides(Unit<Vector3<f64>>),
    Turns(Unit<Vector3<f64>>),
}

/// A joint of the skeleton: where it is on its parent link, and how it moves.
type Step = (Isometry3<f64>, Motion);

/// The angles of the joints asked for, how far the body sank, and the
/// angles that the legs were bent to for them.
type Bent = (Vec<f64>, f64, Vec<f64>);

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
    /// The skeleton's joints, in its order, to find a foot without placing
    /// every link. Empty where only the skeleton knows them.
    steps: Vec<Step>,
    /// The legs bent last: a robot that sits still needs them again and
    /// again.
    bent: Mutex<Option<Bent>>,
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
            gait,
            top_speed: speed as f32,
            ..Self::load(model)?
        };
        if matches!(cfg.kind, RobotKind::Legged(_)) {
            out.legs = out.find_legs();
        }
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
        Ok(Self {
            steps: steps(robot, &skeleton),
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
        })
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
        let root = *body * Pose::from_translation(self.origin - Vector::Z * height);
        let angles: Vec<f64> = (self.skeleton.names())
            .map(|name| {
                let rest = self.rest(name);
                let Some(j) = self.gait.joints.iter().find(|j| j.name == name) else {
                    return rest;
                };
                let (sin, cos) = (std::f64::consts::TAU * (self.phase + j.phase)).sin_cos();
                // The leg is in the air while it moves forward.
                rest + f64::from(self.effort) * (j.swing * sin + j.lift * cos.max(0.0))
            })
            .collect();
        let angles = self.crouch(angles, f64::from(sunk));
        let links = self.skeleton.poses_by(|i| angles[i]);
        let links: Vec<Pose> = links
            .iter()
            .map(|l| {
                let t = l.translation.vector.cast::<f32>();
                let q = l.rotation.coords.cast::<f32>();
                root * Pose::from_parts(
                    Vector::new(t.x, t.y, t.z),
                    Rotation::from_xyzw(q.x, q.y, q.z, q.w),
                )
            })
            .collect();
        self.place(&links)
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
        if self.steps.is_empty() {
            let links = self.skeleton.poses_by(|i| angles[i]);
            return links[leg.foot].translation.vector;
        }
        let mut at = Isometry3::<f64>::identity();
        // In the order and the way that `poses_by` multiplies them.
        for &i in &leg.chain {
            let (origin, motion) = self.steps[i];
            at = at * origin * moved(motion, angles[i]);
        }
        at.translation.vector
    }

    /// Steps as fast as the body moves.
    pub fn animate(&mut self, body: &Pose, dt: f32) {
        if self.gait.period <= 0.0 || dt <= 0.0 {
            return;
        }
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
    }
}

/// The joints of `skeleton`, in its order, made from `robot` as
/// `Skeleton::new` makes them. None when two joints have the same name or
/// the same child link, as only the skeleton knows which one counts.
fn steps(robot: &urdf_rs::Robot, skeleton: &Skeleton) -> Vec<Step> {
    let joints = &robot.joints;
    let clash = |(k, j): (usize, &urdf_rs::Joint)| {
        let before = &joints[..k];
        before
            .iter()
            .any(|o| o.name == j.name || o.child.link == j.child.link)
    };
    if joints.iter().enumerate().any(clash) {
        return Vec::new();
    }
    let mut out = Vec::new();
    for name in skeleton.names() {
        let Some(j) = joints.iter().find(|j| j.name == name) else {
            return Vec::new();
        };
        let [r, p, y] = j.origin.rpy.0;
        let origin = Isometry3::from_parts(
            Vector3::from(j.origin.xyz.0).into(),
            UnitQuaternion::from_euler_angles(r, p, y),
        );
        let axis = Unit::try_new(Vector3::from(j.axis.xyz.0), 1e-9);
        let motion = match (&j.joint_type, axis) {
            (JointType::Revolute | JointType::Continuous, Some(a)) => Motion::Turns(a),
            (JointType::Prismatic, Some(a)) => Motion::Slides(a),
            _ => Motion::Fixed,
        };
        out.push((origin, motion));
    }
    out
}

/// How a joint that moves as `motion` places its child link at `value`.
fn moved(motion: Motion, value: f64) -> Isometry3<f64> {
    match motion {
        Motion::Fixed => Isometry3::identity(),
        Motion::Slides(axis) => {
            let shift = axis.into_inner() * value;
            Isometry3::from_parts(shift.into(), Default::default())
        }
        Motion::Turns(axis) => {
            let turn = UnitQuaternion::from_axis_angle(&axis, value);
            Isometry3::from_parts(Default::default(), turn)
        }
    }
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

    /// A foot found along its leg alone is exactly where the whole skeleton
    /// puts it, and the legs bend the same with it, without it, and from
    /// what was kept of the last time.
    #[test]
    fn feet_and_bent_legs_are_the_same_the_quick_way() {
        let robot = urdf_rs::read_from_string(LEGS).unwrap();
        let mut skin = Skin::from_robot(&robot, Path::new(".")).unwrap();
        skin.legs = skin.find_legs();
        assert!(!skin.legs.is_empty());
        assert!(!skin.steps.is_empty());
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
            steps: Vec::new(),
            ..skin
        };
        assert_eq!(slow.bend(angles.clone(), 0.05), bent);
    }
}
