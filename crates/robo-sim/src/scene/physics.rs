//! What a scene is in the physics: its objects as bodies and colliders, and
//! its 3D models.

use super::people::{Walker, person};
use super::{MeshItem, Scene, Surface};
use crate::robots::{Colors, FENCE, METAL};
use anyhow::ensure;
use rapier3d::parry::shape::TypedShape;
use rapier3d::prelude::*;
use rapier3d_meshloader::load_from_path;
use std::collections::{BTreeMap, HashMap};
use std::f32::consts::FRAC_PI_2;
use std::path::PathBuf;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::SystemTime;

/// The objects whose surface is not plain.
pub(crate) type Surfaces = HashMap<ColliderHandle, Surface>;
/// What the scene's objects are called, by their colliders.
pub(crate) type Names = HashMap<ColliderHandle, String>;
/// How warm the objects are that are warmer than the room, in °C.
pub(crate) type Warmth = HashMap<ColliderHandle, f32>;

/// One part of a 3D model: where it is, its shape, and its colour, if the
/// file gives one.
type ModelPart = (Pose, SharedShape, Option<[f32; 3]>);

/// A 3D model's file, scale, whether its up is y, and when the file changed.
type ModelKey = (PathBuf, u32, bool, SystemTime);

/// The 3D models read so far: a scene that is built again and again, as for
/// every run of a test suite, reads each file once.
static MODELS: Mutex<Models> = Mutex::new(BTreeMap::new());

type Models = BTreeMap<ModelKey, Arc<[ModelPart]>>;

fn lock() -> MutexGuard<'static, Models> {
    MODELS.lock().unwrap_or_else(PoisonError::into_inner)
}

impl MeshItem {
    /// Its parts, each with the colour its file gives it: an OBJ file's `Kd`
    /// from its .mtl file, or a DAE file's diffuse colour. Each file is read
    /// once, and again when it has changed.
    pub(super) fn load(&self) -> anyhow::Result<Vec<ModelPart>> {
        let file = std::fs::canonicalize(&self.file);
        let changed = std::fs::metadata(&self.file).and_then(|m| m.modified());
        let (Ok(file), Ok(changed)) = (file, changed) else {
            return self.read();
        };
        let key = (file, self.scale.to_bits(), self.y_up, changed);
        let known = lock().get(&key).cloned();
        if let Some(parts) = known {
            return Ok(parts.to_vec());
        }
        let parts: Arc<[ModelPart]> = self.read()?.into();
        let mut models = lock();
        // A file that changed is read again, and its old parts are let go.
        models.retain(|(file, .., at), _| *file != key.0 || *at == changed);
        models.insert(key, parts.clone());
        Ok(parts.to_vec())
    }

    /// Reads the file.
    fn read(&self) -> anyhow::Result<Vec<ModelPart>> {
        let name = self.file.display();
        let parts = load_from_path(
            &self.file,
            &MeshConverter::TriMesh,
            Vector::splat(self.scale),
        )
        .map_err(|e| anyhow::anyhow!("cannot load {name}: {e}"))?;
        // Turned so that its up is the scene's.
        let up = match self.y_up {
            true => Pose::from_parts(Vector::ZERO, Rotation::from_rotation_x(FRAC_PI_2)),
            false => Pose::IDENTITY,
        };
        let mut out = Vec::with_capacity(parts.len());
        for part in parts {
            let p = part.map_err(|e| anyhow::anyhow!("in {name}: {e}"))?;
            let color = p.material.color.diffuse.map(|c| [c[0], c[1], c[2]]);
            out.push((up * p.pose, p.shape, color));
        }
        Ok(out)
    }

    /// The lowest and the highest corner of a box around it, in metres, as
    /// it is before it is placed.
    pub fn bounds(&self) -> anyhow::Result<([f32; 3], [f32; 3])> {
        let mut low = Vector::splat(f32::INFINITY);
        let mut high = Vector::splat(f32::NEG_INFINITY);
        for (pose, shape, _) in self.load()? {
            let TypedShape::TriMesh(mesh) = shape.as_typed_shape() else {
                continue;
            };
            for v in mesh.vertices() {
                let p = pose * *v;
                low = low.min(p);
                high = high.max(p);
            }
        }
        ensure!(low.x <= high.x, "{} has no triangles", self.file.display());
        Ok((low.to_array(), high.to_array()))
    }
}

/// How well things grip the floor.
pub(crate) const FLOOR_GRIP: f32 = 0.8;

/// How high above the floor the fences go, and the lid is, in metres. A
/// drone flies no higher.
pub(crate) const CEILING: f32 = 30.0;
/// How thick the fences are, in metres, so that nothing fast goes through.
const FENCE_THICK: f32 = 1.0;

impl Scene {
    /// Returns the walkers, the colour of every object, the surfaces that are
    /// not plain, the names, and what is warm.
    pub(crate) fn build(
        &self,
        world: &mut PhysicsWorld,
    ) -> anyhow::Result<(Vec<Walker>, Colors, Surfaces, Names, Warmth)> {
        let mut warmth = Warmth::new();
        let mut walkers = Vec::new();
        let mut colors = Vec::new();
        let mut surfaces = Surfaces::new();
        let mut names = Names::new();

        // Scenes from the editor or an import were not read by `parse`.
        self.check()?;
        let [fx, fy] = self.floor;
        let floor = ColliderBuilder::cuboid(fx / 2.0, fy / 2.0, 0.1)
            .translation(Vector::new(0.0, 0.0, -0.1))
            .friction(FLOOR_GRIP);
        colors.push((
            world.insert(RigidBodyBuilder::fixed(), floor).1,
            [0.32, 0.34, 0.37],
        ));

        let boxes = self.boxes.iter().map(|b| {
            let s = b.size.map(|s| s / 2.0);
            (
                b.pos,
                (b.yaw.to_radians(), b.pitch.to_radians()),
                SharedShape::cuboid(s[0], s[1], s[2]),
                b.mass,
                (b.color, b.surface, b.name.clone(), b.metal),
                b.walk_to,
                (b.speed, b.walked),
            )
        });
        let cylinders = (self.cylinders.iter().filter(|c| !c.person)).map(|c| {
            let shape = upright_cylinder(c.radius, c.height);
            (
                c.pos,
                (0.0, 0.0),
                shape,
                c.mass,
                (c.color, c.surface, c.name.clone(), c.metal),
                c.walk_to,
                (c.speed, c.walked),
            )
        });
        for part in boxes.chain(cylinders) {
            let (pos, (yaw, pitch), shape, mass, look, walk_to, (speed, walked)) = part;
            let (color, surface, name, metal) = look;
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
            let turn = Rotation::from_rotation_z(yaw) * Rotation::from_rotation_y(pitch);
            let (body, collider) = world.insert(
                body.translation(pos).rotation(turn.to_scaled_axis()),
                ColliderBuilder::new(shape)
                    .mass(mass.unwrap_or(1.0))
                    .friction(0.6)
                    .user_data(if metal { METAL } else { 0 }),
            );
            colors.push((collider, color.unwrap_or(surface.color())));
            if surface != Surface::Plain {
                surfaces.insert(collider, surface);
            }
            if let Some(name) = name {
                names.insert(collider, name);
            }
            if let Some([x, y]) = walk_to {
                let walker = Walker {
                    body,
                    from: pos,
                    to: Vector::new(x, y, pos.z),
                    speed,
                    radius,
                    walked,
                    limbs: Vec::new(),
                    stride: 1.0,
                    yaw: 0.0,
                };
                world.bodies[body].set_translation(walker.at(), true);
                walkers.push(walker);
            }
        }

        for c in self.cylinders.iter().filter(|c| c.person) {
            let pos = Vector::from(c.pos);
            let body = match (c.walk_to, c.mass) {
                (Some(_), _) => RigidBodyBuilder::kinematic_position_based(),
                (None, Some(_)) => RigidBodyBuilder::dynamic(),
                (None, None) => RigidBodyBuilder::fixed(),
            };
            let body = world.insert_body(body.translation(pos));
            let parts = person(c.height, c.color.unwrap_or(c.surface.color()));
            let mass = c.mass.unwrap_or(1.0) / parts.len() as f32;
            let mut limbs = Vec::new();
            for piece in parts {
                let (color, limb) = (piece.color, piece.limb);
                let part = ColliderBuilder::new(piece.shape)
                    .position(limb.pose(0.0))
                    .mass(mass)
                    .friction(0.6);
                let collider = world
                    .colliders
                    .insert_with_parent(part, body, &mut world.bodies);
                colors.push((collider, color));
                // Skin is warmer than clothes.
                warmth.insert(collider, if piece.skin { 34.0 } else { 30.0 });
                if c.surface != Surface::Plain {
                    surfaces.insert(collider, c.surface);
                }
                if let Some(name) = &c.name {
                    names.insert(collider, name.clone());
                }
                if limb.swing != 0.0 {
                    limbs.push((collider, limb));
                }
            }
            if let Some([x, y]) = c.walk_to {
                let k = c.height / 1.8;
                let mut walker = Walker {
                    body,
                    from: pos,
                    to: Vector::new(x, y, pos.z),
                    speed: c.speed,
                    radius: 0.3 * k,
                    walked: c.walked,
                    limbs,
                    stride: 1.4 * k,
                    yaw: 0.0,
                };
                if let Some(way) = walker.forward() {
                    walker.yaw = way.y.atan2(way.x);
                }
                let at = Pose::from_parts(walker.at(), Rotation::from_rotation_z(walker.yaw));
                world.bodies[body].set_position(at, true);
                walkers.push(walker);
            }
        }

        for m in &self.meshes {
            let body = world.insert_body(
                RigidBodyBuilder::fixed()
                    .translation(m.pos.into())
                    .rotation(Vector::Z * m.yaw.to_radians()),
            );
            for (pose, shape, own) in m.load()? {
                let c = ColliderBuilder::new(shape).position(pose).friction(0.6);
                let handle = world
                    .colliders
                    .insert_with_parent(c, body, &mut world.bodies);
                // The scene's colour first, then the file's. Glass and dark
                // models keep the colour of their surface, so they look it.
                let own = own.filter(|_| m.surface == Surface::Plain);
                let color = m.color.or(own).unwrap_or(m.surface.color());
                colors.push((handle, color));
                if m.surface != Surface::Plain {
                    surfaces.insert(handle, m.surface);
                }
            }
        }
        // After the objects, so that each keeps its place among the colours.
        if let Some(ground) = self.terrain.as_ref().and_then(|t| t.build(world)) {
            colors.push(ground);
        }
        Ok((walkers, colors, surfaces, names, warmth))
    }
}

/// Puts the fences around a floor of `floor` metres, and the lid above it.
/// They have no colour, so they are not drawn. Last, after the robot, so that
/// everything else keeps its place in the physics, which then moves the same.
pub(crate) fn fence(world: &mut PhysicsWorld, floor: [f32; 2]) {
    for (at, half) in fences(floor) {
        let fence = ColliderBuilder::cuboid(half[0], half[1], half[2])
            .translation(Vector::from(at))
            .user_data(FENCE);
        world.insert_collider(fence, None);
    }
}

/// Where the four fences around a floor of `floor` metres are and how big
/// they are, and the lid above it: middles and half sizes.
fn fences(floor: [f32; 2]) -> [([f32; 3], [f32; 3]); 5] {
    let [hx, hy] = floor.map(|f| f / 2.0);
    let (t, up) = (FENCE_THICK / 2.0, CEILING / 2.0);
    // The fences at the ends of x reach over the corners.
    let (long, lid) = (hy + 2.0 * t, [hx + 2.0 * t, hy + 2.0 * t, t]);
    [
        ([hx + t, 0.0, up], [t, long, up]),
        ([-hx - t, 0.0, up], [t, long, up]),
        ([0.0, hy + t, up], [hx, t, up]),
        ([0.0, -hy - t, up], [hx, t, up]),
        ([0.0, 0.0, CEILING + t], lid),
    ]
}

/// Rapier's cylinders lie along y; in a z-up world they must be turned.
pub(crate) fn upright_cylinder(radius: f32, height: f32) -> SharedShape {
    let turn = Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2);
    SharedShape::compound(vec![(
        Pose::from_rotation(turn),
        SharedShape::cylinder(height / 2.0, radius),
    )])
}
