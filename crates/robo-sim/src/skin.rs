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
use urdf_rs::Geometry;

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
}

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
            let (mut moving, mut link) = (Vec::new(), foot);
            while let Some(i) = joints.iter().position(|(_, child, _)| *child == link) {
                if joints[i].2 {
                    moving.push(i);
                }
                link = joints[i].0;
            }
            if !moving.is_empty() {
                legs.push(Leg {
                    foot,
                    joints: moving,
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
        Ok(Self {
            skeleton: Skeleton::new(&robot)?,
            parts,
            origin: Vector::ZERO,
            posture: BTreeMap::new(),
            gait: Gait::default(),
            top_speed: 1.0,
            effort: 0.0,
            phase: 0.0,
            last: None,
            legs: Vec::new(),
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
    /// is `sunk` metres lower, as when a walking robot sits down.
    fn crouch(&self, mut angles: Vec<f64>, sunk: f64) -> Vec<f64> {
        if sunk <= 0.0 {
            return angles;
        }
        let start = self.skeleton.poses_by(|i| angles[i]);
        for leg in &self.legs {
            let foot = |a: &[f64]| self.skeleton.poses_by(|i| a[i])[leg.foot].translation;
            let goal = start[leg.foot].translation.vector + Vector3::z() * sunk;
            for _ in 0..BEND_ROUNDS {
                let now = foot(&angles).vector;
                let miss = goal - now;
                if miss.norm() < 1e-4 {
                    break;
                }
                // How the foot moves as each joint turns.
                let mut moves = Matrix3xX::<f64>::zeros(leg.joints.len());
                for (k, &j) in leg.joints.iter().enumerate() {
                    angles[j] += NUDGE;
                    moves.set_column(k, &((foot(&angles).vector - now) / NUDGE));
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
