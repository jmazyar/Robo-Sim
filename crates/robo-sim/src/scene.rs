//! The world around the robot (`scenes/*.toml`).

use crate::robots::Colors;
use anyhow::{Context, ensure};
use rapier3d::prelude::*;
use rapier3d_meshloader::load_from_path;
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

fn walking_speed() -> f32 {
    1.0
}

fn one() -> f32 {
    1.0
}

const GREY: [f32; 3] = [0.62, 0.64, 0.68];

pub(crate) struct Walker {
    body: RigidBodyHandle,
    from: Vector,
    to: Vector,
    speed: f32,
}

impl Walker {
    pub fn step(&self, bodies: &mut RigidBodySet, t: f32) {
        let length = (self.to - self.from).length();
        if length < 1e-3 {
            return;
        }
        let s = (t * self.speed).rem_euclid(2.0 * length);
        let s = if s > length { 2.0 * length - s } else { s };
        bodies[self.body]
            .set_next_kinematic_translation(self.from + (self.to - self.from) * (s / length));
    }
}

impl Scene {
    pub fn load(path: impl AsRef<Path>) -> anyhow::Result<Self> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("cannot read scene file {}", path.display()))?;
        let mut scene: Self =
            toml::from_str(&text).with_context(|| format!("in scene file {}", path.display()))?;
        for m in &mut scene.meshes {
            m.file = path.parent().unwrap_or(Path::new(".")).join(&m.file);
        }
        Ok(scene)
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
                });
            }
        }

        for m in &self.meshes {
            let parts = load_from_path(&m.file, &MeshConverter::TriMesh, Vector::splat(m.scale))
                .map_err(|e| anyhow::anyhow!("cannot load {}: {e}", m.file.display()))?;
            let body = world.insert_body(
                RigidBodyBuilder::fixed()
                    .translation(m.pos.into())
                    .rotation(Vector::Z * m.yaw),
            );
            for part in parts {
                let part = part.map_err(|e| anyhow::anyhow!("in {}: {e}", m.file.display()))?;
                let c = ColliderBuilder::new(part.shape)
                    .position(part.pose)
                    .friction(0.6);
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
