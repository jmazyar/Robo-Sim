//! Knows where an arm's links are, and whether they touch anything.

use crate::kinematics::{Chain, Skeleton};
use anyhow::Context;
use nalgebra::Isometry3;
use parry3d::math::{Pose, Rotation, Vector};
use parry3d::query;
use parry3d::shape::{Ball, SharedShape};
use robo_msgs::{Obstacle, ObstacleShape};
use std::path::Path;

/// Distance to keep from obstacles, in metres.
const MARGIN: f32 = 0.02;
/// Distance to keep from the plane the arm stands on.
const FLOOR_MARGIN: f32 = 0.01;
/// How near the tool point a loose thing must be for the gripper to take it.
const GRASP: f32 = 0.05;

struct Part {
    link: usize,
    at: Pose,
    shape: SharedShape,
    /// A sphere around the shape, in the link's frame.
    center: Vector,
    radius: f32,
}

struct Wall {
    at: Pose,
    shape: SharedShape,
    center: Vector,
    radius: f32,
    margin: f32,
}

/// What the gripper holds. It moves with the tool's link.
struct Held {
    /// Where it is in the link's frame.
    at: Pose,
    shape: SharedShape,
    center: Vector,
    radius: f32,
    /// The walls that it stood or leaned on when it was taken.
    supports: Vec<usize>,
}

pub struct ArmBody {
    skeleton: Skeleton,
    /// For each joint of the skeleton, its place among the chain's joints.
    slots: Vec<Option<usize>>,
    /// Of the links.
    names: Vec<String>,
    parts: Vec<Part>,
    /// Parts that could touch each other.
    pairs: Vec<(usize, usize)>,
    /// Parts so close to the floor in the home position that they belong there.
    mounted: Vec<bool>,
    /// Parts that can move at all.
    moving: Vec<bool>,
    walls: Vec<Wall>,
    /// Things that the gripper can take, which are not in the way.
    loose: Vec<Wall>,
    /// The link that the tool is on.
    tool_link: usize,
    held: Option<Held>,
    /// For each joint of the chain: how far it slides at most, in metres,
    /// or None if it turns.
    slides: Vec<Option<f64>>,
}

impl ArmBody {
    pub fn load(urdf: &Path, chain: &Chain, home: &[f64], tool_link: &str) -> anyhow::Result<Self> {
        let robot = urdf_rs::read_file(urdf)?;
        let skeleton = Skeleton::new(&robot)?;
        let folder = urdf.parent().unwrap_or(Path::new("."));

        let mut parts = Vec::new();
        for (link, l) in robot.links.iter().enumerate() {
            let collisions = l.collision.iter().map(|c| (&c.origin, &c.geometry));
            let visuals = l.visual.iter().map(|v| (&v.origin, &v.geometry));
            let shapes: Vec<_> = if l.collision.is_empty() {
                visuals.collect()
            } else {
                collisions.collect()
            };
            for (origin, geometry) in shapes {
                let [r, p, y] = origin.rpy.0;
                let at = Isometry3::from_parts(
                    nalgebra::Vector3::from(origin.xyz.0).into(),
                    nalgebra::UnitQuaternion::from_euler_angles(r, p, y),
                );
                let Some((shape, turn)) = shape(geometry, folder)? else {
                    continue;
                };
                let at = pose(&at) * turn;
                let sphere = shape.compute_local_bounding_sphere();
                parts.push(Part {
                    link,
                    at,
                    center: at * sphere.center,
                    radius: sphere.radius,
                    shape,
                });
            }
        }

        // Links joined by fixed joints act as one.
        let n = robot.links.len();
        let mut group: Vec<usize> = (0..n).collect();
        let mut next: Vec<(usize, usize)> = Vec::new();
        for (parent, child, moves) in skeleton.joints() {
            if moves {
                next.push((parent, child));
            } else {
                group[child] = group[parent];
            }
        }
        let neighbours = |a: usize, b: usize| {
            next.iter()
                .any(|&(p, c)| (group[p], group[c]) == (a, b) || (group[p], group[c]) == (b, a))
        };
        let moving = parts
            .iter()
            .map(|p| next.iter().any(|&(_, c)| group[c] == group[p.link]))
            .collect();

        let slots = (skeleton.names())
            .map(|name| chain.limits.iter().position(|l| l.name == name))
            .collect();
        let slides = (chain.moving().iter().zip(&chain.limits))
            .map(|(&(_, slides), l)| slides.then_some(l.min.abs().max(l.max.abs())))
            .collect();
        let mut body = Self {
            skeleton,
            slots,
            names: robot.links.iter().map(|l| l.name.clone()).collect(),
            mounted: vec![false; parts.len()],
            parts,
            pairs: Vec::new(),
            moving,
            walls: Vec::new(),
            loose: Vec::new(),
            tool_link: (robot.links.iter())
                .position(|l| l.name == tool_link)
                .unwrap_or_default(),
            held: None,
            slides,
        };
        // Neighbours overlap at their joint by design. Parts that touch in the
        // home position are modelled too thick to be judged.
        let at = body.place(&body.links(home));
        for a in 0..body.parts.len() {
            for b in a + 1..body.parts.len() {
                let (ga, gb) = (group[body.parts[a].link], group[body.parts[b].link]);
                if ga != gb && !neighbours(ga, gb) && !body.touch(&at, a, b) {
                    body.pairs.push((a, b));
                }
            }
        }
        body.set_obstacles(&[]);
        let floor = body.walls.last().expect("the floor was just added");
        body.mounted = (body.parts.iter().zip(&at))
            .map(|(p, at)| {
                query::distance(&(*at * p.at), &*p.shape, &floor.at, &*floor.shape)
                    .is_ok_and(|d| d.distance < floor.margin)
            })
            .collect();
        Ok(body)
    }

    pub fn set_obstacles(&mut self, obstacles: &[Obstacle]) {
        let (loose, fixed): (Vec<_>, Vec<_>) = obstacles.iter().partition(|o| o.loose);
        self.walls = fixed.into_iter().filter_map(obstacle).collect();
        self.loose = loose.into_iter().filter_map(obstacle).collect();
        self.held = None;
        // The plane that the arm stands on.
        let floor = Pose::from_translation(Vector::new(0.0, 0.0, -0.5));
        self.walls.push(wall(
            floor,
            SharedShape::cuboid(5.0, 5.0, 0.5),
            FLOOR_MARGIN,
        ));
    }

    /// Where every link is, for the joints of the arm's chain.
    fn links(&self, q: &[f64]) -> Vec<Pose> {
        let value = |i: usize| self.slots[i].map_or(0.0, |j| q[j]);
        self.skeleton.poses_by(value).iter().map(pose).collect()
    }

    /// Where every part is.
    fn place(&self, links: &[Pose]) -> Vec<Pose> {
        self.parts.iter().map(|p| links[p.link]).collect()
    }

    /// The gripper closed with the joints at `q` and the tool point at `tip`:
    /// the loose thing there, if any, moves with the arm from now on.
    pub fn hold(&mut self, q: &[f64], tip: [f64; 3]) {
        let tip = Pose::from_translation(Vector::from(tip.map(|v| v as f32)));
        let dot = Ball::new(0.001);
        let gap = |w: &Wall| {
            query::distance(&tip, &dot, &w.at, &*w.shape).map_or(f32::INFINITY, |d| d.distance)
        };
        let nearest = (self.loose.iter().enumerate())
            .map(|(i, w)| (i, gap(w)))
            .filter(|(_, gap)| *gap < GRASP)
            .min_by(|a, b| a.1.total_cmp(&b.1));
        let Some((i, _)) = nearest else {
            return;
        };
        let thing = self.loose.remove(i);
        let on = |w: &Wall| {
            query::distance(&thing.at, &*thing.shape, &w.at, &*w.shape)
                .is_ok_and(|d| d.distance < 0.005)
        };
        let supports = (self.walls.iter().enumerate())
            .filter(|(_, w)| on(w))
            .map(|(n, _)| n)
            .collect();
        let sphere = thing.shape.compute_local_bounding_sphere();
        self.held = Some(Held {
            at: self.links(q)[self.tool_link].inverse() * thing.at,
            center: sphere.center,
            radius: sphere.radius,
            shape: thing.shape,
            supports,
        });
    }

    /// The gripper opened with the joints at `q`: what it held is loose
    /// again, where it is now.
    pub fn release(&mut self, q: &[f64]) {
        if let Some(held) = self.held.take() {
            let at = self.links(q)[self.tool_link] * held.at;
            self.loose.push(wall(at, held.shape, MARGIN));
        }
    }

    fn touch(&self, at: &[Pose], a: usize, b: usize) -> bool {
        let (pa, pb) = (&self.parts[a], &self.parts[b]);
        let apart = (at[a] * pa.center - at[b] * pb.center).length();
        apart < pa.radius + pb.radius
            && query::intersection_test(&(at[a] * pa.at), &*pa.shape, &(at[b] * pb.at), &*pb.shape)
                .is_ok_and(|hit| hit.intersecting)
    }

    /// How far any point of the arm, or of what it holds, moves at most when
    /// a joint of the chain turns by one radian or slides by one metre, for
    /// each joint of the chain: the farthest that such a point can be from
    /// the joint, whatever the other joints do.
    pub fn levers(&self) -> Vec<f64> {
        let joints = self.skeleton.joints();
        let steps: Vec<_> = joints.zip(self.skeleton.offsets()).collect();
        let mut levers = vec![0.0; self.slides.len()];
        let parts = self.parts.iter().map(|p| (p.link, p.center, p.radius));
        let held = self.held.as_ref();
        let held = held.map(|h| (self.tool_link, h.at * h.center, h.radius));
        for (link, center, radius) in parts.chain(held) {
            // From the frame of `link` up to the base: how far the point can
            // be from the frame of each link on the way.
            let mut far = f64::from(center.length() + radius);
            let mut at = link;
            for _ in 0..steps.len() {
                let Some(s) = steps.iter().position(|((_, child, _), _)| *child == at) else {
                    break;
                };
                let ((parent, _, _), offset) = steps[s];
                let slot = self.slots[s];
                let slides = slot.and_then(|j| self.slides[j]);
                if let Some(j) = slot {
                    let lever = if slides.is_some() { 1.0 } else { far };
                    levers[j] = f64::max(levers[j], lever);
                }
                far += offset + slides.unwrap_or(0.0);
                at = parent;
            }
        }
        levers
    }

    /// What the arm would touch with its joints at `q`. `margin` is the part
    /// of the usual distance to keep, from 0 to 1.
    pub fn contact(&self, q: &[f64], margin: f32) -> Option<String> {
        self.contact_with(q, margin, true)
    }

    /// Whether the arm touches nothing with its joints at `q`, keeping the
    /// usual distance. The plane that it stands on counts only if `floor`.
    pub(crate) fn is_clear(&self, q: &[f64], floor: bool) -> bool {
        self.contact_with(q, 1.0, floor).is_none()
    }

    /// The same as `contact`, with the floor only if `floor`.
    fn contact_with(&self, q: &[f64], margin: f32, floor: bool) -> Option<String> {
        let links = self.links(q);
        let at = self.place(&links);
        let name = |part: usize| &self.names[self.parts[part].link];
        for (i, p) in self
            .parts
            .iter()
            .enumerate()
            .filter(|(i, _)| self.moving[*i])
        {
            for (n, w) in self.walls.iter().enumerate() {
                let is_floor = n + 1 == self.walls.len();
                if is_floor && (self.mounted[i] || !floor) {
                    continue;
                }
                let margin = w.margin * margin;
                let apart = (at[i] * p.center - w.center).length();
                if apart < p.radius + w.radius + margin
                    && query::distance(&(at[i] * p.at), &*p.shape, &w.at, &*w.shape)
                        .is_ok_and(|d| d.distance < margin)
                {
                    let what = if is_floor { "the floor" } else { "an obstacle" };
                    return Some(format!("{} and {what}", name(i)));
                }
            }
        }
        if let Some(held) = &self.held {
            // It may touch what it stood on, and come near things: it only
            // must not go into them.
            let at = links[self.tool_link] * held.at;
            for (n, w) in self.walls.iter().enumerate() {
                let is_floor = n + 1 == self.walls.len();
                if held.supports.contains(&n) || (is_floor && !floor) {
                    continue;
                }
                let apart = (at * held.center - w.center).length();
                if apart > held.radius + w.radius {
                    continue;
                }
                if query::intersection_test(&at, &*held.shape, &w.at, &*w.shape)
                    .is_ok_and(|hit| hit.intersecting)
                {
                    let what = if is_floor { "the floor" } else { "an obstacle" };
                    return Some(format!("what it holds and {what}"));
                }
            }
        }
        let (a, b) = *self.pairs.iter().find(|(a, b)| self.touch(&at, *a, *b))?;
        Some(format!("{} and {}", name(a), name(b)))
    }

    pub fn is_free(&self, q: &[f64]) -> bool {
        self.contact(q, 1.0).is_none()
    }
}

/// An obstacle as the arm keeps clear of it.
fn obstacle(o: &Obstacle) -> Option<Wall> {
    let p = o.position.map(|v| v as f32);
    let mut at = Pose::from_parts(p.into(), Rotation::from_rotation_z(o.yaw as f32));
    let shape = match &o.shape {
        ObstacleShape::Box(s) => {
            let [x, y, z] = s.map(|s| s as f32 / 2.0);
            SharedShape::cuboid(x, y, z)
        }
        ObstacleShape::Cylinder { radius, height } => {
            at *= upright();
            SharedShape::cylinder(*height as f32 / 2.0, *radius as f32)
        }
        ObstacleShape::Mesh {
            vertices,
            triangles,
        } => {
            at.rotation = Rotation::IDENTITY;
            let points = vertices.iter().map(|v| (*v).into()).collect();
            SharedShape::trimesh(points, triangles.clone()).ok()?
        }
    };
    Some(wall(at, shape, MARGIN))
}

fn wall(at: Pose, shape: SharedShape, margin: f32) -> Wall {
    let sphere = shape.compute_local_bounding_sphere();
    Wall {
        center: at * sphere.center,
        radius: sphere.radius,
        at,
        shape,
        margin,
    }
}

/// Cylinders lie along y in this library, and along z in URDF files.
fn upright() -> Pose {
    Pose::from_rotation(Rotation::from_rotation_x(std::f32::consts::FRAC_PI_2))
}

fn shape(g: &urdf_rs::Geometry, folder: &Path) -> anyhow::Result<Option<(SharedShape, Pose)>> {
    let f = |v: f64| v as f32;
    Ok(Some(match g {
        urdf_rs::Geometry::Box { size } => {
            let [x, y, z] = size.0.map(|s| s as f32 / 2.0);
            (SharedShape::cuboid(x, y, z), Pose::IDENTITY)
        }
        urdf_rs::Geometry::Cylinder { radius, length } => (
            SharedShape::cylinder(f(*length) / 2.0, f(*radius)),
            upright(),
        ),
        urdf_rs::Geometry::Capsule { radius, length } => (
            SharedShape::capsule_z(f(*length) / 2.0, f(*radius)),
            Pose::IDENTITY,
        ),
        urdf_rs::Geometry::Sphere { radius } => (SharedShape::ball(f(*radius)), Pose::IDENTITY),
        urdf_rs::Geometry::Mesh { filename, scale } => {
            let file = folder.join(filename);
            let scene = mesh_loader::Loader::default()
                .load(&file)
                .with_context(|| format!("cannot read the mesh {}", file.display()))?;
            let s = scale.map_or([1.0; 3], |s| s.0.map(|v| v as f32));
            let points: Vec<Vector> = scene
                .meshes
                .iter()
                .flat_map(|m| &m.vertices)
                .map(|v| Vector::new(v[0] * s[0], v[1] * s[1], v[2] * s[2]))
                .collect();
            match SharedShape::convex_hull(&points) {
                Some(hull) => (hull, Pose::IDENTITY),
                None => return Ok(None),
            }
        }
    }))
}

fn pose(p: &Isometry3<f64>) -> Pose {
    let t = p.translation.vector.cast::<f32>();
    let q = p.rotation.coords.cast::<f32>();
    Pose::from_parts(
        Vector::new(t.x, t.y, t.z),
        Rotation::from_xyzw(q.x, q.y, q.z, q.w),
    )
}
