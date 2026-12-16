//! The world around the robot (`scenes/*.toml`).

use crate::robots::Colors;
use anyhow::{Context, ensure};
use rapier3d::parry::shape::TypedShape;
use rapier3d::prelude::*;
use rapier3d_meshloader::load_from_path;
use robo_msgs::{Obstacle, ObstacleShape, RobotConfig, RobotKind};
use serde::Deserialize;
use std::path::{Path, PathBuf};

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scene {
    pub name: String,
    pub floor: [f32; 2],
    /// Where the robot starts: x, y and heading.
    #[serde(default)]
    pub start: [f32; 3],
    #[serde(default, rename = "box")]
    boxes: Vec<BoxItem>,
    #[serde(default, rename = "cylinder")]
    cylinders: Vec<CylinderItem>,
    #[serde(default, rename = "mesh")]
    meshes: Vec<MeshItem>,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct BoxItem {
    /// The centre.
    pos: [f32; 3],
    size: [f32; 3],
    #[serde(default)]
    yaw: f32,
    /// In kg. Without it the object cannot be moved.
    mass: Option<f32>,
    color: Option<[f32; 3]>,
    /// The object travels back and forth between `pos` and this x, y.
    walk_to: Option<[f32; 2]>,
    #[serde(default = "walking_speed")]
    speed: f32,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct CylinderItem {
    pos: [f32; 3],
    radius: f32,
    height: f32,
    mass: Option<f32>,
    color: Option<[f32; 3]>,
    walk_to: Option<[f32; 2]>,
    #[serde(default = "walking_speed")]
    speed: f32,
}

/// A 3D model of a building or machine: STL, OBJ or DAE, with z up.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct MeshItem {
    /// Relative to the scene file.
    file: PathBuf,
    #[serde(default)]
    pos: [f32; 3],
    #[serde(default)]
    yaw: f32,
    /// 0.001 for models in millimetres.
    #[serde(default = "one")]
    scale: f32,
    color: Option<[f32; 3]>,
}

impl MeshItem {
    fn load(&self) -> anyhow::Result<Vec<(Pose, SharedShape)>> {
        let name = self.file.display();
        let parts = load_from_path(
            &self.file,
            &MeshConverter::TriMesh,
            Vector::splat(self.scale),
        )
        .map_err(|e| anyhow::anyhow!("cannot load {name}: {e}"))?;
        parts
            .into_iter()
            .map(|p| p.map(|p| (p.pose, p.shape)))
            .collect::<Result<_, _>>()
            .map_err(|e| anyhow::anyhow!("in {name}: {e}"))
    }
}

fn walking_speed() -> f32 {
    1.0
}

fn one() -> f32 {
    1.0
}

const GREY: [f32; 3] = [0.62, 0.64, 0.68];

/// Something that walks back and forth. People stop instead of walking into a
/// robot, and so does this.
pub(crate) struct Walker {
    body: RigidBodyHandle,
    from: Vector,
    to: Vector,
    speed: f32,
    radius: f32,
    /// Distance walked so far.
    walked: f32,
}

impl Walker {
    /// `robot` is the robot's position and radius.
    pub fn step(&mut self, bodies: &mut RigidBodySet, dt: f32, robot: (Vector, f32)) {
        let way = self.to - self.from;
        let length = way.length();
        if length < 1e-3 {
            return;
        }
        let back = self.walked.rem_euclid(2.0 * length) > length;
        let forward = way / length * if back { -1.0 } else { 1.0 };
        let mut to_robot = robot.0 - bodies[self.body].translation();
        to_robot.z = 0.0;
        let close = to_robot.length() < self.radius + robot.1 + 0.4;
        if close && to_robot.dot(forward) > 0.0 {
            return;
        }
        self.walked += self.speed * dt;
        let s = self.walked.rem_euclid(2.0 * length);
        let s = if s > length { 2.0 * length - s } else { s };
        bodies[self.body].set_next_kinematic_translation(self.from + way * (s / length));
    }
}

impl Scene {
    pub fn load(path: impl AsRef<Path>) -> anyhow::Result<Self> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("cannot read scene file {}", path.display()))?;
        let mut scene =
            Self::parse(&text).with_context(|| format!("in scene file {}", path.display()))?;
        for m in &mut scene.meshes {
            m.file = path.parent().unwrap_or(Path::new(".")).join(&m.file);
        }
        Ok(scene)
    }

    pub fn parse(text: &str) -> anyhow::Result<Self> {
        Ok(toml::from_str(text)?)
    }

    /// What the robot's brain may know in advance. That leaves out walking
    /// people. Arms get positions relative to their base, and are not kept away
    /// from loose objects, which they may have to pick up.
    pub fn obstacles(&self, robot: &RobotConfig) -> anyhow::Result<Vec<Obstacle>> {
        let arm = matches!(robot.kind, RobotKind::Arm(_));
        let known = |mass: Option<f32>, walks: bool| !walks && !(arm && mass.is_some());
        let mut out = Vec::new();
        for b in &self.boxes {
            if known(b.mass, b.walk_to.is_some()) {
                out.push(Obstacle {
                    position: b.pos.map(f64::from),
                    yaw: b.yaw.into(),
                    shape: ObstacleShape::Box(b.size.map(f64::from)),
                });
            }
        }
        for c in &self.cylinders {
            if known(c.mass, c.walk_to.is_some()) {
                out.push(Obstacle {
                    position: c.pos.map(f64::from),
                    yaw: 0.0,
                    shape: ObstacleShape::Cylinder {
                        radius: c.radius.into(),
                        height: c.height.into(),
                    },
                });
            }
        }
        let [x, y, heading] = self.start;
        let base = if arm {
            Pose::from_parts(Vector::new(x, y, 0.0), Rotation::from_rotation_z(heading))
        } else {
            Pose::IDENTITY
        };
        for m in &self.meshes {
            let at = Pose::from_parts(m.pos.into(), Rotation::from_rotation_z(m.yaw));
            let turn = base.rotation.inverse() * at.rotation;
            let (mut vertices, mut triangles) = (Vec::new(), Vec::new());
            for part in m.load()? {
                let TypedShape::TriMesh(mesh) = part.1.as_typed_shape() else {
                    continue;
                };
                let first = vertices.len() as u32;
                vertices.extend(
                    mesh.vertices()
                        .iter()
                        .map(|v| (turn * (part.0 * *v)).to_array()),
                );
                triangles.extend(mesh.indices().iter().map(|t| t.map(|i| i + first)));
            }
            out.push(Obstacle {
                position: m.pos.map(f64::from),
                yaw: m.yaw.into(),
                shape: ObstacleShape::Mesh {
                    vertices,
                    triangles,
                },
            });
        }
        for o in &mut out {
            let p = base.inverse() * Vector::from(o.position.map(|v| v as f32));
            o.position = p.to_array().map(f64::from);
            o.yaw -= f64::from(if arm { heading } else { 0.0 });
        }
        Ok(out)
    }

    /// Returns the walkers, and the colour of every object.
    pub(crate) fn build(&self, world: &mut PhysicsWorld) -> anyhow::Result<(Vec<Walker>, Colors)> {
        let mut walkers = Vec::new();
        let mut colors = Vec::new();

        let [fx, fy] = self.floor;
        ensure!(fx > 0.0 && fy > 0.0, "floor must be larger than 0");
        let floor = ColliderBuilder::cuboid(fx / 2.0, fy / 2.0, 0.1)
            .translation(Vector::new(0.0, 0.0, -0.1))
            .friction(0.8);
        colors.push((
            world.insert(RigidBodyBuilder::fixed(), floor).1,
            [0.32, 0.34, 0.37],
        ));

        let boxes = self.boxes.iter().map(|b| {
            let s = b.size.map(|s| s / 2.0);
            (
                b.pos,
                b.yaw,
                SharedShape::cuboid(s[0], s[1], s[2]),
                b.mass,
                b.color,
                b.walk_to,
                b.speed,
            )
        });
        let cylinders = self.cylinders.iter().map(|c| {
            let shape = upright_cylinder(c.radius, c.height);
            (c.pos, 0.0, shape, c.mass, c.color, c.walk_to, c.speed)
        });
        for (pos, yaw, shape, mass, color, walk_to, speed) in boxes.chain(cylinders) {
            ensure!(mass.is_none_or(|m| m > 0.0), "mass must be greater than 0");
            let pos = Vector::from(pos);
            let radius = shape.compute_local_bounding_sphere().radius;
            let radius = radius.min(
                shape
                    .compute_local_aabb()
                    .half_extents()
                    .with_z(0.0)
                    .length(),
            );
            let body = match (walk_to, mass) {
                (Some(_), _) => RigidBodyBuilder::kinematic_position_based(),
                (None, Some(_)) => RigidBodyBuilder::dynamic(),
                (None, None) => RigidBodyBuilder::fixed(),
            };
            let (body, collider) = world.insert(
                body.translation(pos).rotation(Vector::Z * yaw),
                ColliderBuilder::new(shape)
                    .mass(mass.unwrap_or(1.0))
                    .friction(0.6),
            );
            colors.push((collider, color.unwrap_or(GREY)));
            if let Some([x, y]) = walk_to {
                walkers.push(Walker {
                    body,
                    from: pos,
                    to: Vector::new(x, y, pos.z),
                    speed,
                    radius,
                    walked: 0.0,
                });
            }
        }

        for m in &self.meshes {
            let body = world.insert_body(
                RigidBodyBuilder::fixed()
                    .translation(m.pos.into())
                    .rotation(Vector::Z * m.yaw),
            );
            for (pose, shape) in m.load()? {
                let c = ColliderBuilder::new(shape).position(pose).friction(0.6);
                let handle = world
                    .colliders
                    .insert_with_parent(c, body, &mut world.bodies);
                colors.push((handle, m.color.unwrap_or(GREY)));
            }
        }
        Ok((walkers, colors))
    }
}

/// Rapier's cylinders lie along y; in a z-up world they must be turned.
pub(crate) fn upright_cylinder(radius: f32, height: f32) -> SharedShape {
    let turn = Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2);
    SharedShape::compound(vec![(
        Pose::from_rotation(turn),
        SharedShape::cylinder(height / 2.0, radius),
    )])
}
