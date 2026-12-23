//! The world around the robot (`scenes/*.toml`).

use crate::Noise;
use crate::robots::Colors;
use crate::suite::Goal;
use anyhow::{Context, ensure};
use rapier3d::parry::shape::TypedShape;
use rapier3d::prelude::*;
use rapier3d_meshloader::load_from_path;
use robo_msgs::{Obstacle, ObstacleShape, RobotConfig, RobotKind};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::path::{Path, PathBuf};

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Scene {
    pub name: String,
    pub floor: [f32; 2],
    /// Where the robot starts: x, y and heading.
    #[serde(default)]
    pub start: [f32; 3],
    #[serde(default, rename = "box", skip_serializing_if = "Vec::is_empty")]
    pub boxes: Vec<BoxItem>,
    #[serde(default, rename = "cylinder", skip_serializing_if = "Vec::is_empty")]
    pub cylinders: Vec<CylinderItem>,
    #[serde(default, rename = "mesh", skip_serializing_if = "Vec::is_empty")]
    pub meshes: Vec<MeshItem>,
    /// Spots with a name, such as "Loading station", to send the robot to.
    #[serde(default, rename = "place", skip_serializing_if = "Vec::is_empty")]
    pub places: Vec<Place>,
    /// Areas with a name, such as "Zone B": for test suites to check, and for
    /// the robot to keep out of.
    #[serde(default, rename = "zone", skip_serializing_if = "Vec::is_empty")]
    pub zones: Vec<Zone>,
}

/// A spot with a name, to send the robot to.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Place {
    pub name: String,
    /// x and y, and for an arm's tool also the height.
    pub at: [f32; 3],
    /// The way to face there, in degrees: 0 along x, 90 along y. None for any.
    pub heading: Option<f32>,
}

/// An area on the floor with a name.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Zone {
    pub name: String,
    /// The centre: x and y.
    pub at: [f32; 2],
    /// The length along x, and the width along y.
    pub size: [f32; 2],
    /// The robot plans its way around it, as if something were there.
    #[serde(default, skip_serializing_if = "is_false")]
    pub keep_out: bool,
}

impl Place {
    /// Where to go: facing the heading there, if it has one.
    pub fn goal(&self) -> Goal {
        let at = self.at.map(f64::from);
        match self.heading {
            Some(heading) => Goal::Facing {
                at,
                heading: heading.into(),
            },
            None => Goal::At(at),
        }
    }
}

impl Zone {
    pub fn contains(&self, [x, y]: [f64; 2]) -> bool {
        let [cx, cy] = self.at.map(f64::from);
        let [l, w] = self.size.map(f64::from);
        (x - cx).abs() <= l / 2.0 && (y - cy).abs() <= w / 2.0
    }
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct BoxItem {
    /// The centre.
    pub pos: [f32; 3],
    pub size: [f32; 3],
    #[serde(default, skip_serializing_if = "is_zero")]
    pub yaw: f32,
    /// Tilts it about its width, in rad: a ramp, when it is flat.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub pitch: f32,
    #[serde(default, skip_serializing_if = "Surface::is_plain")]
    pub surface: Surface,
    /// In kg. Without it the object cannot be moved.
    pub mass: Option<f32>,
    pub color: Option<[f32; 3]>,
    /// What it is, such as "crate" or "person": what a simulated camera
    /// recognizes it as.
    pub name: Option<String>,
    /// The object travels back and forth between `pos` and this x, y.
    pub walk_to: Option<[f32; 2]>,
    #[serde(default = "walking_speed", skip_serializing_if = "is_walking_speed")]
    pub speed: f32,
    /// Where on its way it starts, in metres. The way back counts too.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub walked: f32,
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CylinderItem {
    pub pos: [f32; 3],
    pub radius: f32,
    pub height: f32,
    #[serde(default, skip_serializing_if = "Surface::is_plain")]
    pub surface: Surface,
    pub mass: Option<f32>,
    pub color: Option<[f32; 3]>,
    pub name: Option<String>,
    /// A person as tall as the cylinder, with legs, arms and a head, instead of
    /// the cylinder: for the view, the cameras and the laser scanners alike.
    /// `color` is the colour of the shirt. One that walks swings its arms and
    /// legs, and faces where it goes.
    #[serde(default, skip_serializing_if = "is_false")]
    pub person: bool,
    pub walk_to: Option<[f32; 2]>,
    #[serde(default = "walking_speed", skip_serializing_if = "is_walking_speed")]
    pub speed: f32,
    /// Where on its way it starts, in metres. The way back counts too.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub walked: f32,
}

/// A 3D model of a building, machine or object: STL, OBJ or DAE, with z up,
/// or with y up if it says so.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct MeshItem {
    /// Relative to the scene file.
    pub file: PathBuf,
    #[serde(default)]
    pub pos: [f32; 3],
    #[serde(default, skip_serializing_if = "is_zero")]
    pub yaw: f32,
    /// 0.001 for models in millimetres.
    #[serde(default = "one", skip_serializing_if = "is_one")]
    pub scale: f32,
    #[serde(default, skip_serializing_if = "Surface::is_plain")]
    pub surface: Surface,
    /// One colour for the whole model. Without it, each part has the colour
    /// its file gives it, as OBJ files with a .mtl file and DAE files do.
    pub color: Option<[f32; 3]>,
    /// Its up is y, as in many OBJ and DAE files, not z.
    #[serde(default, skip_serializing_if = "is_false")]
    pub y_up: bool,
}

/// How lasers and depth cameras see a surface.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Surface {
    /// As it is.
    #[default]
    Plain,
    /// They see through it, as through glass walls and doors.
    Glass,
    /// They get nothing back from it, as from black or shiny things.
    Dark,
}

impl Surface {
    pub const ALL: [Surface; 3] = [Surface::Plain, Surface::Glass, Surface::Dark];

    fn is_plain(&self) -> bool {
        *self == Surface::Plain
    }

    pub fn name(self) -> &'static str {
        match self {
            Surface::Plain => "Plain",
            Surface::Glass => "Glass",
            Surface::Dark => "Dark",
        }
    }

    /// Its colour, unless the scene gives one.
    fn color(self) -> [f32; 3] {
        match self {
            Surface::Plain => GREY,
            Surface::Glass => [0.72, 0.86, 0.95],
            Surface::Dark => [0.09, 0.09, 0.10],
        }
    }
}

/// The objects whose surface is not plain.
pub(crate) type Surfaces = HashMap<ColliderHandle, Surface>;
/// What the scene's objects are called, by their colliders.
pub(crate) type Names = HashMap<ColliderHandle, String>;
/// How warm the objects are that are warmer than the room, in °C.
pub(crate) type Warmth = HashMap<ColliderHandle, f32>;

/// One part of a 3D model: where it is, its shape, and its colour, if the
/// file gives one.
type ModelPart = (Pose, SharedShape, Option<[f32; 3]>);

impl MeshItem {
    /// Its parts, each with the colour its file gives it: an OBJ file's `Kd`
    /// from its .mtl file, or a DAE file's diffuse colour.
    fn load(&self) -> anyhow::Result<Vec<ModelPart>> {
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

fn walking_speed() -> f32 {
    1.0
}

fn one() -> f32 {
    1.0
}

// Keep saved files short.
fn is_zero(v: &f32) -> bool {
    *v == 0.0
}

fn is_false(v: &bool) -> bool {
    !*v
}

fn is_one(v: &f32) -> bool {
    *v == 1.0
}

fn is_walking_speed(v: &f32) -> bool {
    *v == walking_speed()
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
    /// A person's arms and legs, and the length of two of its steps. Other
    /// things have none, and do not turn.
    limbs: Vec<(ColliderHandle, Limb)>,
    stride: f32,
    /// The way a person faces, in rad.
    yaw: f32,
}

/// How fast a person turns around, in rad/s.
const TURN: f32 = 3.0;

impl Walker {
    /// `robot` is the robot's position and radius.
    pub fn step(&mut self, world: &mut PhysicsWorld, dt: f32, robot: (Vector, f32)) {
        let Some(forward) = self.forward() else {
            return;
        };
        let mut to_robot = robot.0 - world.bodies[self.body].translation();
        to_robot.z = 0.0;
        let close = to_robot.length() < self.radius + robot.1 + 0.4;
        if close && to_robot.dot(forward) > 0.0 {
            return;
        }
        self.walked += self.speed * dt;
        if self.limbs.is_empty() {
            let at = self.at();
            world.bodies[self.body].set_next_kinematic_translation(at);
            return;
        }
        // A person turns to where it walks, and swings its arms and legs.
        let facing = forward.y.atan2(forward.x);
        let turn = (facing - self.yaw + PI).rem_euclid(TAU) - PI;
        self.yaw += turn.clamp(-TURN * dt, TURN * dt);
        let at = Pose::from_parts(self.at(), Rotation::from_rotation_z(self.yaw));
        world.bodies[self.body].set_next_kinematic_position(at);
        let phase = (self.walked / self.stride * TAU).sin();
        for &(id, limb) in &self.limbs {
            let pose = limb.pose(phase);
            world.colliders[id].set_position_wrt_parent(pose);
        }
    }

    /// The way it walks now, or none when it has nowhere to go.
    fn forward(&self) -> Option<Vector> {
        let way = self.to - self.from;
        let length = way.length();
        if length < 1e-3 {
            return None;
        }
        let back = self.walked.rem_euclid(2.0 * length) > length;
        Some(way / length * if back { -1.0 } else { 1.0 })
    }

    fn at(&self) -> Vector {
        let way = self.to - self.from;
        let length = way.length();
        if length < 1e-3 {
            return self.from;
        }
        let s = self.walked.rem_euclid(2.0 * length);
        let s = if s > length { 2.0 * length - s } else { s };
        self.from + way * (s / length)
    }
}

/// A part of a person, which hangs from a point and swings as it walks.
#[derive(Clone, Copy)]
struct Limb {
    /// Where it hangs from, from the middle of the person, which faces x.
    pivot: Vector,
    /// Where its middle is from there, while it hangs straight.
    below: Vector,
    /// How far it swings forward, in rad, at the height of a step.
    swing: f32,
}

impl Limb {
    /// `phase` is from -1 to 1 along the step.
    fn pose(&self, phase: f32) -> Pose {
        let turn = Rotation::from_rotation_y(-self.swing * phase);
        Pose::from_parts(self.pivot, turn) * Pose::from_translation(self.below)
    }
}

/// A part of a person, and whether it is bare skin, which is warmer.
struct Piece {
    shape: SharedShape,
    color: [f32; 3],
    limb: Limb,
    skin: bool,
}

const SKINS: [[f32; 3]; 4] = [
    [0.95, 0.80, 0.69],
    [0.82, 0.62, 0.48],
    [0.62, 0.43, 0.30],
    [0.40, 0.27, 0.19],
];
const HAIR: [[f32; 3]; 4] = [
    [0.09, 0.07, 0.06],
    [0.33, 0.21, 0.12],
    [0.78, 0.63, 0.38],
    [0.62, 0.62, 0.62],
];
const TROUSERS: [[f32; 3]; 3] = [[0.18, 0.22, 0.32], [0.20, 0.20, 0.22], [0.42, 0.37, 0.29]];
const SHOES: [f32; 3] = [0.12, 0.11, 0.11];

/// The parts of a person `height` tall: shoes, legs, hips, body, arms, hands,
/// neck, head and hair. The sizes are an adult's, scaled. The colours of skin,
/// hair and trousers differ from person to person, by the shirt and height.
fn person(height: f32, shirt: [f32; 3]) -> Vec<Piece> {
    let k = height / 1.8;
    let pick = (shirt.iter().sum::<f32>() * 997.0 + height * 101.0) as usize;
    let skin = SKINS[pick % SKINS.len()];
    let hair = HAIR[pick / 4 % HAIR.len()];
    let trousers = TROUSERS[pick / 16 % TROUSERS.len()];
    // Heights are from the floor here, for an adult of 1.8 m.
    let at = |x: f32, y: f32, z: f32| Vector::new(x, y, z - 0.9) * k;
    let swings = |pivot: Vector, [x, z]: [f32; 2], swing: f32| Limb {
        pivot,
        below: Vector::new(x, 0.0, -z) * k,
        swing,
    };
    let still = |pivot| swings(pivot, [0.0; 2], 0.0);
    let piece = |shape: SharedShape, color: [f32; 3], limb: Limb| Piece {
        shape,
        color,
        limb,
        skin: false,
    };
    let bare = |shape: SharedShape, limb: Limb| Piece {
        skin: true,
        ..piece(shape, skin, limb)
    };
    let mut parts = Vec::new();
    for side in [1.0, -1.0] {
        // Legs, with their shoes.
        let hip = at(0.0, 0.1 * side, 0.92);
        let leg = 0.35 * side;
        let thigh = SharedShape::capsule_z(0.38 * k, 0.075 * k);
        parts.push(piece(thigh, trousers, swings(hip, [0.0, 0.45], leg)));
        let shoe = SharedShape::cuboid(0.13 * k, 0.05 * k, 0.04 * k);
        parts.push(piece(shoe, SHOES, swings(hip, [0.04, 0.88], leg)));
        // Arms swing against the legs: a sleeve, the forearm and the hand.
        let shoulder = at(0.0, 0.22 * side, 1.45);
        let arm = -0.3 * side;
        let sleeve = SharedShape::capsule_z(0.1 * k, 0.055 * k);
        parts.push(piece(sleeve, shirt, swings(shoulder, [0.0, 0.12], arm)));
        let forearm = SharedShape::capsule_z(0.15 * k, 0.042 * k);
        parts.push(bare(forearm, swings(shoulder, [0.02, 0.38], arm)));
        let hand = SharedShape::ball(0.05 * k);
        parts.push(bare(hand, swings(shoulder, [0.04, 0.6], arm)));
    }
    let hips = SharedShape::cuboid(0.1 * k, 0.17 * k, 0.07 * k);
    parts.push(piece(hips, trousers, still(at(0.0, 0.0, 0.97))));
    // Narrower at the waist than at the shoulders.
    let level = |z: f32, depth: f32, width: f32| {
        (0..8).map(move |i| {
            let (sin, cos) = (i as f32 * std::f32::consts::FRAC_PI_4).sin_cos();
            Vector::new(depth * cos, width * sin, z) * k
        })
    };
    let outline: Vec<Vector> = (level(-0.22, 0.1, 0.15).chain(level(0.08, 0.12, 0.18)))
        .chain(level(0.24, 0.1, 0.21))
        .chain(level(0.3, 0.06, 0.12))
        .collect();
    if let Some(body) = SharedShape::convex_hull(&outline) {
        parts.push(piece(body, shirt, still(at(0.0, 0.0, 1.24))));
    }
    let neck = SharedShape::capsule_z(0.03 * k, 0.05 * k);
    parts.push(bare(neck, still(at(0.0, 0.0, 1.57))));
    let head = SharedShape::ball(0.105 * k);
    parts.push(bare(head, still(at(0.01, 0.0, 1.69))));
    // Hair over the top and the back of the head.
    let top = SharedShape::ball(0.1 * k);
    parts.push(piece(top, hair, still(at(-0.03, 0.0, 1.72))));
    parts
}

/// How high the walls of a scene made from a map are, in metres.
const MAP_WALL: f32 = 1.0;

impl Scene {
    /// The walls of a map as a scene, to practise in a real place. The map's
    /// cells become boxes. A lone cell inside the walls becomes a thin post: it
    /// may be the leg of a table or a chair, which the robot must not hit, and a
    /// post too many is easily removed in the editor. Lone cells outside the
    /// walls are noise, or were seen through a door, and are left out.
    pub fn from_map(map: &robo_brain::GridMap, name: &str, start: [f32; 3]) -> Self {
        use std::collections::{BTreeMap, HashSet};
        let cell = robo_brain::CELL;
        let cells: HashSet<(i32, i32)> = map
            .occupied()
            .map(|[x, y]| ((x / cell).floor() as i32, (y / cell).floor() as i32))
            .collect();
        let lone = |&(x, y): &(i32, i32)| {
            !(-1..=1).any(|dx| {
                (-1..=1).any(|dy| (dx, dy) != (0, 0) && cells.contains(&(x + dx, y + dy)))
            })
        };
        // Runs of cells along each row, then runs of the same width on top of
        // each other become one box.
        let mut rows: BTreeMap<i32, Vec<i32>> = BTreeMap::new();
        for c in cells.iter().filter(|c| !lone(c)) {
            rows.entry(c.1).or_default().push(c.0);
        }
        // (first x, last x) -> (first y, last y)
        let mut open: BTreeMap<(i32, i32), (i32, i32)> = BTreeMap::new();
        let mut done = Vec::new();
        for (&y, xs) in &mut rows {
            xs.sort_unstable();
            let mut runs = Vec::new();
            for &x in xs.iter() {
                match runs.last_mut() {
                    Some((_, last)) if *last + 1 == x => *last = x,
                    _ => runs.push((x, x)),
                }
            }
            let (kept, ended): (Vec<_>, Vec<_>) = std::mem::take(&mut open)
                .into_iter()
                .partition(|(run, (_, top))| *top + 1 == y && runs.contains(run));
            done.extend(ended);
            open = kept.into_iter().collect();
            for run in runs {
                open.entry(run).and_modify(|r| r.1 = y).or_insert((y, y));
            }
        }
        done.extend(open);
        let mut boxes: Vec<BoxItem> = done
            .into_iter()
            .map(|((x0, x1), (y0, y1))| {
                let size = [(x1 - x0 + 1) as f32, (y1 - y0 + 1) as f32].map(|n| n * cell as f32);
                BoxItem {
                    pos: [
                        x0 as f32 * cell as f32 + size[0] / 2.0,
                        y0 as f32 * cell as f32 + size[1] / 2.0,
                        MAP_WALL / 2.0,
                    ],
                    size: [size[0], size[1], MAP_WALL],
                    yaw: 0.0,
                    pitch: 0.0,
                    surface: Surface::Plain,
                    mass: None,
                    color: None,
                    name: None,
                    walk_to: None,
                    speed: walking_speed(),
                    walked: 0.0,
                }
            })
            .collect();
        // Inside the walls: within the area that the boxes cover.
        let (low, high) = boxes
            .iter()
            .fold(([f32::MAX; 2], [f32::MIN; 2]), |(low, high), b| {
                (
                    [0, 1].map(|i| low[i].min(b.pos[i] - b.size[i] / 2.0)),
                    [0, 1].map(|i| high[i].max(b.pos[i] + b.size[i] / 2.0)),
                )
            });
        let inside = |p: [f32; 2]| (0..2).all(|i| (low[i]..=high[i]).contains(&p[i]));
        let mut posts: Vec<CylinderItem> = cells
            .iter()
            .filter(|c| lone(c))
            .map(|&(x, y)| [x, y].map(|n| (f64::from(n) + 0.5) as f32 * cell as f32))
            .filter(|&p| inside(p))
            .map(|[x, y]| CylinderItem {
                pos: [x, y, MAP_WALL / 2.0],
                radius: cell as f32 / 2.0,
                height: MAP_WALL,
                surface: Surface::Plain,
                mass: None,
                color: None,
                name: None,
                person: false,
                walk_to: None,
                speed: walking_speed(),
                walked: 0.0,
            })
            .collect();
        posts.sort_by(|a, b| {
            a.pos[1]
                .total_cmp(&b.pos[1])
                .then(a.pos[0].total_cmp(&b.pos[0]))
        });
        boxes.sort_by(|a, b| {
            a.pos[1]
                .total_cmp(&b.pos[1])
                .then(a.pos[0].total_cmp(&b.pos[0]))
        });
        // The floor is centred on 0, so it must reach the farthest wall.
        let far = |i: usize| {
            (boxes.iter())
                .map(|b| b.pos[i].abs() + b.size[i] / 2.0)
                .fold(start[i].abs(), f32::max)
        };
        let floor = [0, 1].map(|i| (2.0 * far(i) + 2.0).ceil());
        Self {
            name: name.to_owned(),
            floor,
            start,
            boxes,
            cylinders: posts,
            meshes: Vec::new(),
            places: Vec::new(),
            zones: Vec::new(),
        }
    }

    /// The zones to keep out of, as `Brain::set_keep_out` takes them.
    pub fn keep_out(&self) -> Vec<[f64; 4]> {
        let area = |z: &Zone| [z.at[0], z.at[1], z.size[0], z.size[1]].map(f64::from);
        let areas = self.zones.iter().filter(|z| z.keep_out);
        areas.map(area).collect()
    }

    pub fn zone(&self, name: &str) -> Option<&Zone> {
        let same = |z: &&Zone| z.name.eq_ignore_ascii_case(name.trim());
        self.zones.iter().find(same)
    }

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

    /// Writes a scene file that `load` can read.
    pub fn save(&self, path: &Path) -> anyhow::Result<()> {
        let mut scene = self.clone();
        let folder = path.parent().unwrap_or(Path::new("."));
        for m in &mut scene.meshes {
            m.file = match m.file.strip_prefix(folder) {
                Ok(inside) => inside.to_owned(),
                Err(_) => std::path::absolute(&m.file)?,
            };
        }
        std::fs::write(path, toml::to_string(&scene)?)
            .with_context(|| format!("cannot write {}", path.display()))
    }

    pub fn parse(text: &str) -> anyhow::Result<Self> {
        let scene: Self = toml::from_str(text)?;
        scene.check()?;
        Ok(scene)
    }

    /// Whether every size and number makes sense. Each message names the
    /// item, such as "box 12 ('crate')", the key and its value.
    pub fn check(&self) -> anyhow::Result<()> {
        let [fx, fy] = self.floor;
        ensure!(
            fx.is_finite() && fy.is_finite() && fx > 0.0 && fy > 0.0,
            "floor must be more than 0, not {}",
            list(&self.floor)
        );
        ensure!(
            self.start.iter().all(|v| v.is_finite()),
            "start is {}; it must not hold inf or nan",
            list(&self.start)
        );
        for (i, b) in self.boxes.iter().enumerate() {
            let what = item("box", i, b.name.as_deref());
            ensure!(
                b.size.iter().all(|&s| positive(s)),
                "{what}: size must be more than 0, not {}",
                list(&b.size)
            );
            numbers(&what, "pos", &b.pos)?;
            numbers(&what, "yaw", &[b.yaw])?;
            numbers(&what, "pitch", &[b.pitch])?;
            moves(&what, b.mass, b.walk_to, b.speed, b.walked)?;
        }
        for (i, c) in self.cylinders.iter().enumerate() {
            let what = item("cylinder", i, c.name.as_deref());
            ensure!(
                positive(c.radius),
                "{what}: radius must be more than 0, not {}",
                c.radius
            );
            ensure!(
                positive(c.height),
                "{what}: height must be more than 0, not {}",
                c.height
            );
            numbers(&what, "pos", &c.pos)?;
            moves(&what, c.mass, c.walk_to, c.speed, c.walked)?;
        }
        for (i, m) in self.meshes.iter().enumerate() {
            let what = format!("model {} ({})", i + 1, m.file.display());
            ensure!(
                positive(m.scale),
                "{what}: scale must be more than 0, not {}",
                m.scale
            );
            numbers(&what, "pos", &m.pos)?;
            numbers(&what, "yaw", &[m.yaw])?;
        }
        for p in &self.places {
            let what = format!("place '{}'", p.name);
            numbers(&what, "at", &p.at)?;
            numbers(&what, "heading", &[p.heading.unwrap_or_default()])?;
        }
        for z in &self.zones {
            let what = format!("zone '{}'", z.name);
            numbers(&what, "at", &z.at)?;
            ensure!(
                z.size.iter().all(|&s| positive(s)),
                "{what}: size must be more than 0, not {}",
                list(&z.size)
            );
        }
        Ok(())
    }

    /// What the robot's brain may know in advance. That leaves out walking
    /// people. Arms get positions relative to their base, and are not kept away
    /// from loose objects, which they may have to pick up.
    pub fn obstacles(&self, robot: &RobotConfig) -> anyhow::Result<Vec<Obstacle>> {
        let arm = matches!(robot.kind, RobotKind::Arm(_));
        // What an arm can pick up is loose; for other robots it is in the way.
        let loose = |mass: Option<f32>| arm && mass.is_some();
        let mut out = Vec::new();
        for b in &self.boxes {
            // Ramps are driven over.
            if b.walk_to.is_none() && b.pitch == 0.0 {
                out.push(Obstacle {
                    position: b.pos.map(f64::from),
                    yaw: b.yaw.into(),
                    shape: ObstacleShape::Box(b.size.map(f64::from)),
                    loose: loose(b.mass),
                });
            }
        }
        for c in &self.cylinders {
            if c.walk_to.is_none() {
                out.push(Obstacle {
                    position: c.pos.map(f64::from),
                    yaw: 0.0,
                    shape: ObstacleShape::Cylinder {
                        radius: c.radius.into(),
                        height: c.height.into(),
                    },
                    loose: loose(c.mass),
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
                loose: false,
            });
        }
        for o in &mut out {
            let p = base.inverse() * Vector::from(o.position.map(|v| v as f32));
            o.position = p.to_array().map(f64::from);
            o.yaw -= f64::from(if arm { heading } else { 0.0 });
        }
        Ok(out)
    }

    /// How far a point is from the nearest object, and from the way of every
    /// walking one. Leaves out 3D models.
    pub fn clearance(&self, p: [f32; 2]) -> f32 {
        let boxes = self.boxes.iter().map(|b| {
            let (sin, cos) = b.yaw.sin_cos();
            let ends = [Some([b.pos[0], b.pos[1]]), b.walk_to];
            let near = nearest(ends, p);
            let (x, y) = (p[0] - near[0], p[1] - near[1]);
            let (x, y) = (x * cos + y * sin, y * cos - x * sin);
            let dx = (x.abs() - b.size[0] / 2.0).max(0.0);
            dx.hypot((y.abs() - b.size[1] / 2.0).max(0.0))
        });
        let cylinders = self.cylinders.iter().map(|c| {
            let near = nearest([Some([c.pos[0], c.pos[1]]), c.walk_to], p);
            (p[0] - near[0]).hypot(p[1] - near[1]) - c.radius
        });
        boxes.chain(cylinders).fold(f32::INFINITY, f32::min)
    }

    /// A place between half and all of `far` metres from `from`, with room for
    /// something `size` metres around it, or `from` itself if there is none.
    pub(crate) fn nearby(
        &self,
        from: [f32; 2],
        size: f32,
        far: f32,
        free: impl Fn([f32; 2]) -> bool,
        random: &mut Noise,
    ) -> [f32; 2] {
        let half = self.floor.map(|f| f / 2.0 - size);
        for _ in 0..50 {
            let (sin, cos) = (std::f32::consts::TAU * random.uniform()).sin_cos();
            let length = far * (0.5 + 0.5 * random.uniform());
            let to = [from[0] + length * cos, from[1] + length * sin];
            let inside = to[0].abs() < half[0] && to[1].abs() < half[1];
            if inside && free(to) && self.clearance(to) > size + 0.05 {
                return to;
            }
        }
        from
    }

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
                (b.yaw, b.pitch),
                SharedShape::cuboid(s[0], s[1], s[2]),
                b.mass,
                (b.color, b.surface, b.name.clone()),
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
                (c.color, c.surface, c.name.clone()),
                c.walk_to,
                (c.speed, c.walked),
            )
        });
        for part in boxes.chain(cylinders) {
            let (pos, (yaw, pitch), shape, mass, look, walk_to, (speed, walked)) = part;
            let (color, surface, name) = look;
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
                    .friction(0.6),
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
                    .rotation(Vector::Z * m.yaw),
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
        Ok((walkers, colors, surfaces, names, warmth))
    }
}

/// Numbers as a scene file has them, such as [1, 0, 1].
fn list(v: &[f32]) -> String {
    let all: Vec<String> = v.iter().map(f32::to_string).collect();
    format!("[{}]", all.join(", "))
}

/// How a message names an item, counted from 1: "box 12 ('crate')".
fn item(kind: &str, i: usize, name: Option<&str>) -> String {
    match name {
        Some(name) => format!("{kind} {} ('{name}')", i + 1),
        None => format!("{kind} {}", i + 1),
    }
}

fn positive(v: f32) -> bool {
    v.is_finite() && v > 0.0
}

/// The values of `key` must be numbers: not inf or nan.
fn numbers(what: &str, key: &str, v: &[f32]) -> anyhow::Result<()> {
    let shown = match v {
        [one] => one.to_string(),
        _ => list(v),
    };
    ensure!(
        v.iter().all(|v| v.is_finite()),
        "{what}: {key} is {shown}; it must not hold inf or nan"
    );
    Ok(())
}

/// The mass of an object, and how it walks.
fn moves(
    what: &str,
    mass: Option<f32>,
    walk_to: Option<[f32; 2]>,
    speed: f32,
    walked: f32,
) -> anyhow::Result<()> {
    if let Some(m) = mass {
        ensure!(positive(m), "{what}: mass must be more than 0, not {m}");
    }
    if let Some(to) = walk_to {
        numbers(what, "walk_to", &to)?;
    }
    ensure!(
        speed.is_finite() && speed >= 0.0,
        "{what}: speed must be 0 or more, not {speed}"
    );
    numbers(what, "walked", &[walked])
}

/// The point closest to `p` on the line between two ends.
fn nearest(ends: [Option<[f32; 2]>; 2], p: [f32; 2]) -> [f32; 2] {
    let a = ends[0].unwrap_or_default();
    let b = ends[1].unwrap_or(a);
    let way = [b[0] - a[0], b[1] - a[1]];
    let length = way[0] * way[0] + way[1] * way[1];
    let s = if length > 0.0 {
        (((p[0] - a[0]) * way[0] + (p[1] - a[1]) * way[1]) / length).clamp(0.0, 1.0)
    } else {
        0.0
    };
    [a[0] + s * way[0], a[1] + s * way[1]]
}

/// Rapier's cylinders lie along y; in a z-up world they must be turned.
pub(crate) fn upright_cylinder(radius: f32, height: f32) -> SharedShape {
    let turn = Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2);
    SharedShape::compound(vec![(
        Pose::from_rotation(turn),
        SharedShape::cylinder(height / 2.0, radius),
    )])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn walls_of_a_map_become_few_boxes() {
        let mut map = robo_brain::GridMap::around([0.0, 0.0]);
        let mut wall = |p: [f64; 2]| map.add_ray(p, p, true);
        for i in -20..=20 {
            let v = f64::from(i) * 0.1 + 0.05;
            for p in [[v, -1.95], [v, 2.05], [-1.95, v], [2.05, v]] {
                wall(p);
            }
        }
        // Noise far away, and the leg of a table in the room.
        wall([6.05, 6.05]);
        wall([0.55, -0.45]);
        let scene = Scene::from_map(&map, "Room", [0.0, 0.0, 0.0]);
        assert_eq!(scene.boxes.len(), 4, "{:?}", scene.boxes);
        let [leg] = &scene.cylinders[..] else {
            panic!("{:?}", scene.cylinders)
        };
        assert!((leg.pos[0] - 0.55).abs() < 1e-3 && (leg.pos[1] + 0.45).abs() < 1e-3);
        // 2.1 m to the farthest wall, twice, and 2 m to spare.
        assert_eq!(scene.floor, [7.0, 7.0]);
        let area: f32 = scene.boxes.iter().map(|b| b.size[0] * b.size[1]).sum();
        assert!((area - 4.0 * 4.1 * 0.1).abs() < 0.1, "{area}");
        // It loads like any other scene.
        Scene::parse(&toml::to_string(&scene).unwrap()).unwrap();
    }

    #[test]
    fn a_wrong_size_names_the_item_and_its_value() {
        let text = "name = \"Test\"\nfloor = [10.0, 10.0]\n\
                    [[box]]\npos = [0.0, 0.0, 0.5]\nsize = [1.0, 1.0, 1.0]\n\
                    [[box]]\npos = [2.0, 0.0, 0.5]\nsize = [1.0, 0.0, 1.0]\nname = \"crate\"\n";
        let error = Scene::parse(text).unwrap_err().to_string();
        assert_eq!(
            error,
            "box 2 ('crate'): size must be more than 0, not [1, 0, 1]"
        );
        let walker = "name = \"Test\"\nfloor = [10.0, 10.0]\n\
                      [[cylinder]]\npos = [0.0, 0.0, 0.9]\nradius = 0.3\nheight = 1.8\n\
                      person = true\nwalk_to = [3.0, 0.0]\nspeed = -1.0\n";
        let error = Scene::parse(walker).unwrap_err().to_string();
        assert_eq!(error, "cylinder 1: speed must be 0 or more, not -1");
    }

    /// Writes the files into a folder of their own, and loads the first as
    /// a 3D model. Returns the colours of its parts.
    fn colors_of(test: &str, files: &[(&str, &str)]) -> Vec<Option<[f32; 3]>> {
        let dir = std::env::temp_dir().join(format!("robo-colors-{}-{test}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for (name, text) in files {
            std::fs::write(dir.join(name), text).unwrap();
        }
        let model = MeshItem {
            file: dir.join(files[0].0),
            pos: [0.0; 3],
            yaw: 0.0,
            scale: 1.0,
            surface: Surface::Plain,
            color: None,
            y_up: false,
        };
        let parts = model.load().unwrap();
        std::fs::remove_dir_all(&dir).ok();
        parts.into_iter().map(|p| p.2).collect()
    }

    fn has(colors: &[Option<[f32; 3]>], want: [f32; 3]) -> bool {
        let same = |c: [f32; 3]| (0..3).all(|i| (c[i] - want[i]).abs() < 1e-3);
        colors.iter().flatten().any(|&c| same(c))
    }

    const OBJ: &str = "mtllib parts.mtl
o red
usemtl red
v 0 0 0
v 1 0 0
v 0 1 0
f 1 2 3
o blue
usemtl blue
v 0 0 1
v 1 0 1
v 0 1 1
f 4 5 6
";

    const MTL: &str = "newmtl red
Kd 1.0 0.0 0.0
newmtl blue
Kd 0.0 0.0 1.0
";

    #[test]
    fn obj_models_keep_the_colours_of_their_mtl_file() {
        let colors = colors_of("obj", &[("parts.obj", OBJ), ("parts.mtl", MTL)]);
        assert!(has(&colors, [1.0, 0.0, 0.0]), "{colors:?}");
        assert!(has(&colors, [0.0, 0.0, 1.0]), "{colors:?}");
    }

    const DAE: &str = r##"<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>
    <created>2026-01-01T00:00:00</created>
    <modified>2026-01-01T00:00:00</modified>
    <unit name="meter" meter="1"/>
    <up_axis>Z_UP</up_axis>
  </asset>
  <library_effects>
    <effect id="green-fx">
      <profile_COMMON>
        <technique sid="common">
          <lambert>
            <diffuse><color sid="diffuse">0 1 0 1</color></diffuse>
          </lambert>
        </technique>
      </profile_COMMON>
    </effect>
  </library_effects>
  <library_materials>
    <material id="green" name="green">
      <instance_effect url="#green-fx"/>
    </material>
  </library_materials>
  <library_geometries>
    <geometry id="tri" name="tri">
      <mesh>
        <source id="tri-pos">
          <float_array id="tri-pos-array" count="9">0 0 0 1 0 0 0 1 0</float_array>
          <technique_common>
            <accessor source="#tri-pos-array" count="3" stride="3">
              <param name="X" type="float"/>
              <param name="Y" type="float"/>
              <param name="Z" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <vertices id="tri-vtx">
          <input semantic="POSITION" source="#tri-pos"/>
        </vertices>
        <triangles material="paint" count="1">
          <input semantic="VERTEX" source="#tri-vtx" offset="0"/>
          <p>0 1 2</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="scene" name="scene">
      <node id="part" name="part">
        <instance_geometry url="#tri">
          <bind_material>
            <technique_common>
              <instance_material symbol="paint" target="#green"/>
            </technique_common>
          </bind_material>
        </instance_geometry>
      </node>
    </visual_scene>
  </library_visual_scenes>
  <scene>
    <instance_visual_scene url="#scene"/>
  </scene>
</COLLADA>
"##;

    #[test]
    fn dae_models_keep_their_diffuse_colour() {
        let colors = colors_of("dae", &[("part.dae", DAE)]);
        assert_eq!(colors.len(), 1, "{colors:?}");
        assert!(has(&colors, [0.0, 1.0, 0.0]), "{colors:?}");
    }
}
