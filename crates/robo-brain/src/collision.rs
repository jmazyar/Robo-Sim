//! Knows where an arm's links are, and whether they touch anything.

use crate::kinematics::{Chain, Skeleton};
use anyhow::Context;
use nalgebra::Isometry3;
use parry3d::math::{Pose, Rotation, Vector};
use parry3d::query;
use parry3d::shape::{Ball, SharedShape};
use robo_msgs::{Arm, Obstacle, ObstacleShape};
use std::cell::RefCell;
use std::path::Path;

/// Distance to keep from obstacles, in metres.
const MARGIN: f32 = 0.02;
/// Distance to keep from the plane the arm stands on.
const FLOOR_MARGIN: f32 = 0.01;
/// Distance that a gripper's fingers keep from obstacles: they work close to
/// things, such as the table under what they take.
const FINGER_MARGIN: f32 = 0.01;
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
    /// Its place among the loose obstacles of the scene, if the scene is
    /// still the one that it was taken from.
    id: Option<usize>,
}

/// A loose thing that the gripper put down away from where the scene has it.
struct Placed {
    /// Its place among the loose obstacles of the scene.
    id: usize,
    /// Where it stands, in the frame that the scene is in.
    at: Pose,
    shape: SharedShape,
}

/// The poses that every check works out, kept from check to check, so that
/// the planners, which check thousands of times, make no new lists.
#[derive(Default)]
struct Scratch {
    /// Of the links, as the skeleton gives them.
    frames: Vec<Isometry3<f64>>,
    /// The same, as parry wants them.
    links: Vec<Pose>,
}

thread_local! {
    static SCRATCH: RefCell<Scratch> = RefCell::default();
}

/// What the arm would touch, as `find` finds it first.
enum Hit {
    /// A part, and whether it touches the floor or an obstacle.
    Wall(usize, bool),
    /// What it holds, and whether that touches the floor or an obstacle.
    Held(bool),
    /// Two parts.
    Pair(usize, usize),
    /// A part and another arm of the robot.
    Other(usize),
}

/// Where the parts of one arm are, for another arm on the same robot to keep
/// clear of: see `ArmBody::outline`.
pub(crate) struct Outline(Vec<Wall>);

pub struct ArmBody {
    skeleton: Skeleton,
    /// For each joint of the skeleton, its place among the chain's joints.
    slots: Vec<Option<usize>>,
    /// For each joint of the skeleton that is not in the chain, where it
    /// stands: the gripper's fingers as wide as they open or close.
    rest: Vec<f64>,
    /// Of the links.
    names: Vec<String>,
    parts: Vec<Part>,
    /// Parts that could touch each other.
    pairs: Vec<(usize, usize)>,
    /// Parts so close to the floor in the home position that they belong there.
    mounted: Vec<bool>,
    /// Parts that can move at all.
    moving: Vec<bool>,
    /// Parts on a link that a joint outside the chain moves, such as a
    /// finger: they keep `FINGER_MARGIN` from obstacles.
    fingers: Vec<bool>,
    walls: Vec<Wall>,
    /// How many of the last walls count as what the arm stands on: the
    /// floor, and the body of the robot that carries it, if one does.
    ground: usize,
    /// The body of the robot that carries the arm, from the arm's base.
    own: Option<Obstacle>,
    /// Things that the gripper can take, which are not in the way, each
    /// with its place among the loose obstacles of the scene, if it has one.
    loose: Vec<(Option<usize>, Wall)>,
    /// Loose things that the gripper moved, and where they stand now.
    placed: Vec<Placed>,
    /// Where the arm's base is in the frame that the scene is in.
    frame: Pose,
    /// The link that the tool is on.
    tool_link: usize,
    held: Option<Held>,
    /// For each joint of the chain: how far it slides at most, in metres,
    /// or None if it turns.
    slides: Vec<Option<f64>>,
    /// The parts of the other arms of the robot that carries it, where they
    /// stood when it was last told, from its base.
    others: Vec<Wall>,
}

impl ArmBody {
    /// For `arm`, whose chain is `chain`. The gripper's fingers count where
    /// they stand widest, open or closed: they move between the two.
    pub fn of(arm: &Arm, chain: &Chain) -> anyhow::Result<Self> {
        let mut fingers = Vec::new();
        if let Some(g) = &arm.gripper {
            for (name, (&open, &closed)) in g.joints.iter().zip(g.open.iter().zip(&g.closed)) {
                let wide = if open.abs() >= closed.abs() {
                    open
                } else {
                    closed
                };
                fingers.push((name.clone(), wide));
            }
        }
        Self::load(&arm.urdf, chain, &arm.home, &arm.tool_link, &fingers)
    }

    /// `fixed`: where joints that are not in the chain stand, by name.
    /// Others stand at 0.
    pub fn load(
        urdf: &Path,
        chain: &Chain,
        home: &[f64],
        tool_link: &str,
        fixed: &[(String, f64)],
    ) -> anyhow::Result<Self> {
        anyhow::ensure!(
            home.len() == chain.limits.len(),
            "'home' has {} values, but the arm has {} joints",
            home.len(),
            chain.limits.len()
        );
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
        let rest = (skeleton.names())
            .map(|name| {
                let found = fixed.iter().find(|(n, _)| n == name);
                found.map_or(0.0, |(_, v)| *v)
            })
            .collect();
        let placed: Vec<usize> = (skeleton.joints().zip(skeleton.names()))
            .filter(|(_, name)| fixed.iter().any(|(n, _)| n == name))
            .map(|((_, child, _), _)| child)
            .collect();
        let fingers = parts.iter().map(|p| placed.contains(&p.link)).collect();
        let slides = (chain.moving().iter().zip(&chain.limits))
            .map(|(&(_, slides), l)| slides.then_some(l.min.abs().max(l.max.abs())))
            .collect();
        let mut body = Self {
            skeleton,
            slots,
            rest,
            names: robot.links.iter().map(|l| l.name.clone()).collect(),
            mounted: vec![false; parts.len()],
            parts,
            pairs: Vec::new(),
            moving,
            fingers,
            walls: Vec::new(),
            ground: 1,
            own: None,
            loose: Vec::new(),
            placed: Vec::new(),
            frame: Pose::IDENTITY,
            tool_link: (robot.links.iter())
                .position(|l| l.name == tool_link)
                .unwrap_or_default(),
            held: None,
            slides,
            others: Vec::new(),
        };
        // Neighbours overlap at their joint by design. Parts that touch in the
        // home position are modelled too thick to be judged.
        let links = body.links(home);
        for a in 0..body.parts.len() {
            for b in a + 1..body.parts.len() {
                let (ga, gb) = (group[body.parts[a].link], group[body.parts[b].link]);
                if ga != gb && !neighbours(ga, gb) && !body.touch(&links, a, b) {
                    body.pairs.push((a, b));
                }
            }
        }
        body.set_obstacles(&[]);
        let floor = body.walls.last().expect("the floor was just added");
        body.mounted = (body.parts.iter())
            .map(|p| {
                let at = links[p.link] * p.at;
                query::distance(&at, &*p.shape, &floor.at, &*floor.shape)
                    .is_ok_and(|d| d.distance < floor.margin)
            })
            .collect();
        Ok(body)
    }

    /// A new scene, from the arm's base. What the gripper holds, it keeps.
    pub fn set_obstacles(&mut self, obstacles: &[Obstacle]) {
        self.set_scene(obstacles, &Isometry3::identity(), true, None);
    }

    /// The scene, from the arm's base, which is at `frame` in the scene's
    /// frame. `new`: the scene is another one, rather than the same one seen
    /// from where the base stands now, so that what the gripper moved is
    /// where the scene has it. What the gripper holds, it keeps; with the
    /// joints at `q` it learns what that stands on now.
    pub fn set_scene(
        &mut self,
        obstacles: &[Obstacle],
        frame: &Isometry3<f64>,
        new: bool,
        q: Option<&[f64]>,
    ) {
        if new {
            self.placed.clear();
            if let Some(held) = &mut self.held {
                held.id = None;
            }
        }
        self.frame = pose(frame);
        let (loose, fixed): (Vec<_>, Vec<_>) = obstacles.iter().partition(|o| o.loose);
        self.walls = fixed.into_iter().filter_map(obstacle).collect();
        // The body of the robot that carries it, which it stands on as on
        // the floor: it may go below its base beside that body, as far down
        // as the floor.
        let own = self.own.as_ref().and_then(obstacle);
        self.ground = 1 + usize::from(own.is_some());
        self.walls.extend(own.map(|w| Wall {
            margin: FLOOR_MARGIN,
            ..w
        }));
        // The plane that the arm stands on: the floor of the scene, level,
        // as far below the base as the base is above it.
        let below = -self.frame.translation.z;
        let floor = Pose::from_translation(Vector::new(0.0, 0.0, below - 0.5));
        self.walls.push(wall(
            floor,
            SharedShape::cuboid(5.0, 5.0, 0.5),
            FLOOR_MARGIN,
        ));
        let held_id = self.held.as_ref().and_then(|h| h.id);
        let moved = |id: usize| held_id == Some(id) || self.placed.iter().any(|p| p.id == id);
        let mut things: Vec<_> = (loose.into_iter().enumerate())
            .filter(|(id, _)| !moved(*id))
            .filter_map(|(id, o)| Some((Some(id), obstacle(o)?)))
            .collect();
        let back = self.frame.inverse();
        things.extend((self.placed.iter()).map(|p| {
            let at = back * p.at;
            (Some(p.id), wall(at, p.shape.clone(), MARGIN))
        }));
        self.loose = things;
        let supports = match (&self.held, q) {
            (Some(held), Some(q)) => {
                let at = self.links(q)[self.tool_link] * held.at;
                self.supports(&at, &held.shape)
            }
            _ => Vec::new(),
        };
        if let Some(held) = &mut self.held {
            held.supports = supports;
        }
    }

    /// The arm is carried by a robot whose body is `body`, a box from the
    /// arm's base: the arm keeps clear of it, as of the floor, from the next
    /// scene on.
    pub fn carried_by(&mut self, body: Obstacle) {
        self.own = Some(body);
    }

    /// Where its parts are with the joints at `q`, in a frame in which its
    /// base is at `base`: for another arm on the same robot to keep clear of.
    pub(crate) fn outline(&self, q: &[f64], base: &Isometry3<f64>) -> Outline {
        let (base, links) = (pose(base), self.links(q));
        let walls = (self.parts.iter())
            .map(|p| wall(base * links[p.link] * p.at, p.shape.clone(), MARGIN))
            .collect();
        Outline(walls)
    }

    /// Keeps clear of the other arms of the robot that carries it, as their
    /// `outline`s from its base give them: of all of their parts but those
    /// that it is too close to already, with its joints at `q`.
    pub(crate) fn keep_clear_of(&mut self, others: Vec<Outline>, q: Option<&[f64]>) {
        let all = others.into_iter().flat_map(|o| o.0);
        self.others = match q {
            Some(q) => {
                let links = self.links(q);
                all.filter(|w| self.near(&links, w, 1.0).is_none())
                    .collect()
            }
            None => all.collect(),
        };
    }

    /// The first part that moves and comes nearer to `w` than it keeps
    /// from obstacles, with the links at `links`. `margin` is the part of
    /// that distance, from 0 to 1.
    fn near(&self, links: &[Pose], w: &Wall, margin: f32) -> Option<usize> {
        let mut parts = self.parts.iter().enumerate();
        let (i, _) = parts.find(|&(i, p)| {
            let keep = if self.fingers[i] {
                w.margin.min(FINGER_MARGIN)
            } else {
                w.margin
            };
            let keep = keep * margin;
            let at = links[p.link];
            let apart = (at * p.center - w.center).length();
            self.moving[i]
                && apart < p.radius + w.radius + keep
                && query::distance(&(at * p.at), &*p.shape, &w.at, &*w.shape)
                    .is_ok_and(|d| d.distance < keep)
        })?;
        Some(i)
    }

    /// The walls that a thing at `at` stands or leans on.
    fn supports(&self, at: &Pose, shape: &SharedShape) -> Vec<usize> {
        let on = |w: &Wall| {
            query::distance(at, &**shape, &w.at, &*w.shape).is_ok_and(|d| d.distance < 0.005)
        };
        (self.walls.iter().enumerate())
            .filter(|(_, w)| on(w))
            .map(|(n, _)| n)
            .collect()
    }

    /// Where joint `i` of the URDF stands with the joints of the arm's chain
    /// at `q`: one that `q` has no value for stands at 0, as in the
    /// simulation.
    fn joint(&self, q: &[f64], i: usize) -> f64 {
        match self.slots[i] {
            Some(j) => q.get(j).copied().unwrap_or(0.0),
            None => self.rest[i],
        }
    }

    /// Where every link is, for the joints of the arm's chain.
    fn links(&self, q: &[f64]) -> Vec<Pose> {
        let value = |i: usize| self.joint(q, i);
        self.skeleton.poses_by(value).iter().map(pose).collect()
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
            .map(|(i, (_, w))| (i, gap(w)))
            .filter(|(_, gap)| *gap < GRASP)
            .min_by(|a, b| a.1.total_cmp(&b.1));
        let Some((i, _)) = nearest else {
            return;
        };
        let (id, thing) = self.loose.remove(i);
        if let Some(id) = id {
            self.placed.retain(|p| p.id != id);
        }
        let supports = self.supports(&thing.at, &thing.shape);
        let sphere = thing.shape.compute_local_bounding_sphere();
        self.held = Some(Held {
            at: self.links(q)[self.tool_link].inverse() * thing.at,
            center: sphere.center,
            radius: sphere.radius,
            shape: thing.shape,
            supports,
            id,
        });
    }

    /// The gripper opened with the joints at `q`: what it held is loose
    /// again, where it is now.
    pub fn release(&mut self, q: &[f64]) {
        if let Some(held) = self.held.take() {
            let at = self.links(q)[self.tool_link] * held.at;
            if let Some(id) = held.id {
                self.placed.push(Placed {
                    id,
                    at: self.frame * at,
                    shape: held.shape.clone(),
                });
            }
            self.loose.push((held.id, wall(at, held.shape, MARGIN)));
        }
    }

    /// Whether parts `a` and `b` touch, with the links at `links`.
    fn touch(&self, links: &[Pose], a: usize, b: usize) -> bool {
        let (pa, pb) = (&self.parts[a], &self.parts[b]);
        let (at_a, at_b) = (links[pa.link], links[pb.link]);
        let apart = (at_a * pa.center - at_b * pb.center).length();
        apart < pa.radius + pb.radius
            && query::intersection_test(&(at_a * pa.at), &*pa.shape, &(at_b * pb.at), &*pb.shape)
                .is_ok_and(|hit| hit.intersecting)
    }

    /// How far any point of the arm, or of what it holds, moves at most when
    /// a joint of the chain turns by one radian or slides by one metre, for
    /// each joint of the chain: the farthest that such a point can be from
    /// the joint, whatever the other joints do.
    pub fn levers(&self) -> Vec<f64> {
        let joints = self.skeleton.joints();
        let steps: Vec<_> = joints.zip(self.skeleton.offsets()).collect();
        // Joints outside the chain that slide, such as the fingers, stand
        // that much farther out.
        let shifts: Vec<f64> = (self.skeleton.slides().zip(&self.rest))
            .map(|(slides, rest)| if slides { rest.abs() } else { 0.0 })
            .collect();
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
                let shift = if slot.is_none() { shifts[s] } else { 0.0 };
                far += offset + slides.unwrap_or(0.0) + shift;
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
        !self.hits(q, 1.0, floor)
    }

    /// The same as `contact`, with the floor only if `floor`.
    fn contact_with(&self, q: &[f64], margin: f32, floor: bool) -> Option<String> {
        let name = |part: usize| &self.names[self.parts[part].link];
        let ground = if self.own.is_some() {
            "the robot or the floor"
        } else {
            "the floor"
        };
        let what = |is_floor: bool| if is_floor { ground } else { "an obstacle" };
        Some(match self.find(q, margin, floor)? {
            Hit::Wall(i, is_floor) => format!("{} and {}", name(i), what(is_floor)),
            Hit::Held(is_floor) => format!("what it holds and {}", what(is_floor)),
            Hit::Pair(a, b) => format!("{} and {}", name(a), name(b)),
            Hit::Other(i) => format!("{} and another arm", name(i)),
        })
    }

    /// Whether `contact_with` would find something, without saying what.
    fn hits(&self, q: &[f64], margin: f32, floor: bool) -> bool {
        self.find(q, margin, floor).is_some()
    }

    /// What `contact_with` names: the first thing found that the arm touches.
    fn find(&self, q: &[f64], margin: f32, floor: bool) -> Option<Hit> {
        SCRATCH.with_borrow_mut(|scratch| {
            let value = |i: usize| self.joint(q, i);
            self.skeleton.poses_into(value, &mut scratch.frames);
            scratch.links.clear();
            scratch.links.extend(scratch.frames.iter().map(pose));
            self.find_at(&scratch.links, margin, floor)
        })
    }

    /// `find` with the links at `links`.
    fn find_at(&self, links: &[Pose], margin: f32, floor: bool) -> Option<Hit> {
        for (i, p) in self
            .parts
            .iter()
            .enumerate()
            .filter(|(i, _)| self.moving[*i])
        {
            let at = links[p.link];
            for (n, w) in self.walls.iter().enumerate() {
                let is_floor = n + self.ground >= self.walls.len();
                if is_floor && (self.mounted[i] || !floor) {
                    continue;
                }
                let keep = if self.fingers[i] {
                    w.margin.min(FINGER_MARGIN)
                } else {
                    w.margin
                };
                let margin = keep * margin;
                let apart = (at * p.center - w.center).length();
                if apart < p.radius + w.radius + margin
                    && query::distance(&(at * p.at), &*p.shape, &w.at, &*w.shape)
                        .is_ok_and(|d| d.distance < margin)
                {
                    return Some(Hit::Wall(i, is_floor));
                }
            }
        }
        for w in &self.others {
            if let Some(i) = self.near(links, w, margin) {
                return Some(Hit::Other(i));
            }
        }
        if let Some(held) = &self.held {
            // It may touch what it stood on, and come near things: it only
            // must not go into them.
            let at = links[self.tool_link] * held.at;
            for (n, w) in self.walls.iter().enumerate() {
                let is_floor = n + self.ground >= self.walls.len();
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
                    return Some(Hit::Held(is_floor));
                }
            }
        }
        let (a, b) = *self.pairs.iter().find(|(a, b)| self.touch(links, *a, *b))?;
        Some(Hit::Pair(a, b))
    }

    pub fn is_free(&self, q: &[f64]) -> bool {
        !self.hits(q, 1.0, true)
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

#[cfg(test)]
mod tests {
    use super::*;

    /// The repository's 6-axis arm, with its gripper.
    fn arm6() -> (Arm, Chain) {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let file = format!("{root}/robots/arm6.toml");
        let cfg = robo_msgs::RobotConfig::load(file).unwrap();
        let arm = cfg.arm().unwrap().clone();
        let chain = Chain::load(&arm.urdf, &arm.tool_link).unwrap();
        (arm, chain)
    }

    #[test]
    fn open_fingers_keep_clear_of_a_thin_wall_beside_them() {
        let (arm, chain) = arm6();
        // Straight up, the open left finger stands 5 cm beside the flange's
        // axis, along y, from 1.23 m to 1.275 m high. The wall is 5 mm from
        // it, nearer than the fingers keep.
        let wall = Obstacle {
            position: [0.0, 0.065, 1.25],
            yaw: 0.0,
            shape: ObstacleShape::Box([0.1, 0.01, 0.05]),
            loose: false,
        };
        let up = vec![0.0; chain.limits.len()];
        let mut body = ArmBody::of(&arm, &chain).unwrap();
        assert!(body.is_free(&up));
        body.set_obstacles(std::slice::from_ref(&wall));
        assert!(!body.is_free(&up));
        let contact = body.contact(&up, 1.0).unwrap();
        assert!(contact.contains("finger_left"), "{contact}");
        // With the fingers closed it would pass.
        let closed = ArmBody::load(&arm.urdf, &chain, &arm.home, &arm.tool_link, &[]);
        let mut closed = closed.unwrap();
        closed.set_obstacles(&[wall]);
        assert!(closed.is_free(&up));
    }

    /// An arm that a robot carries stands on that robot's body, not on a
    /// floor as wide as the room: beside the body it reaches below its base,
    /// down towards the floor, but not into the body.
    #[test]
    fn a_carried_arm_reaches_below_its_base_beside_its_robot() {
        let (arm, chain) = arm6();
        // Leaning far ahead, the forearm pointing down: the hand is below
        // the base, some 0.6 to 0.8 m ahead of it.
        let mut q = vec![0.0; chain.limits.len()];
        (q[1], q[2]) = (1.5, 1.0);
        let mut body = ArmBody::of(&arm, &chain).unwrap();
        // Standing on the floor, as an arm robot does, it cannot.
        let contact = body.contact(&q, 1.0).unwrap_or_default();
        assert!(contact.contains("the floor"), "{contact}");
        // 0.4 m up, on a robot whose body is behind the arm's base, it can.
        let up = Isometry3::translation(0.0, 0.0, 0.4);
        let robot = |x: f64| Obstacle {
            position: [x, 0.0, -0.2],
            yaw: 0.0,
            shape: ObstacleShape::Box([0.7, 0.31, 0.4]),
            loose: false,
        };
        body.carried_by(robot(-0.2));
        body.set_scene(&[], &up, true, None);
        assert!(body.is_free(&q), "{:?}", body.contact(&q, 1.0));
        // Under the hand, the robot's body is in the way.
        body.carried_by(robot(0.5));
        body.set_scene(&[], &up, true, None);
        let contact = body.contact(&q, 1.0).unwrap_or_default();
        assert!(contact.contains("the robot"), "{contact}");
    }

    #[test]
    fn what_it_holds_stays_held_when_the_base_moves() {
        let (arm, chain) = arm6();
        let q = vec![0.0; chain.limits.len()];
        let tip: [f64; 3] = chain.tool(&q).translation.vector.into();
        // A small box at the tool point, as the scene has it from where the
        // arm's base stands first.
        let scene = |base_x: f64| {
            [Obstacle {
                position: [tip[0] - base_x, tip[1], tip[2]],
                yaw: 0.0,
                shape: ObstacleShape::Box([0.03, 0.03, 0.03]),
                loose: true,
            }]
        };
        let near = |at: Vector, to: [f64; 3]| {
            let to = Vector::from(to.map(|v| v as f32));
            (at - to).length() < 1e-3
        };
        let mut body = ArmBody::of(&arm, &chain).unwrap();
        body.set_obstacles(&scene(0.0));
        body.hold(&q, tip);
        assert!(body.held.is_some() && body.loose.is_empty());
        // The base drove 0.5 m ahead; the scene has the box where it was.
        let moved = Isometry3::translation(0.5, 0.0, 0.0);
        body.set_scene(&scene(0.5), &moved, false, Some(&q[..]));
        assert!(body.held.is_some(), "it still holds the box");
        assert!(body.loose.is_empty(), "the box is not back where it was");
        // Put down, it is at the tool point, not where it was taken.
        body.release(&q);
        assert_eq!(body.loose.len(), 1);
        assert!(near(body.loose[0].1.center, tip));
        // And it stays there in the world as the base drives on.
        let further = Isometry3::translation(0.8, 0.0, 0.0);
        body.set_scene(&scene(0.8), &further, false, Some(&q[..]));
        assert_eq!(body.loose.len(), 1);
        let there = [tip[0] - 0.3, tip[1], tip[2]];
        assert!(near(body.loose[0].1.center, there));
        // A new scene says where things are again.
        body.set_scene(&scene(0.0), &Isometry3::identity(), true, Some(&q[..]));
        assert_eq!(body.loose.len(), 1);
        assert!(near(body.loose[0].1.center, tip));
    }

    #[test]
    fn hits_says_the_same_as_contact() {
        let (arm, chain) = arm6();
        let mut body = ArmBody::of(&arm, &chain).unwrap();
        body.set_obstacles(&[Obstacle {
            position: [0.4, 0.0, 0.3],
            yaw: 0.0,
            shape: ObstacleShape::Box([0.2, 0.2, 0.2]),
            loose: false,
        }]);
        let mut seed = 11u64;
        let mut random = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 33) as f64 / (1u64 << 31) as f64
        };
        let (mut hit, mut missed) = (0, 0);
        for _ in 0..300 {
            let q: Vec<f64> = (chain.limits.iter())
                .map(|l| l.min + (l.max - l.min) * random())
                .collect();
            for (margin, floor) in [(1.0, true), (0.3, true), (1.0, false)] {
                let found = body.contact_with(&q, margin, floor);
                assert_eq!(body.hits(&q, margin, floor), found.is_some(), "{found:?}");
                hit += usize::from(found.is_some());
                missed += usize::from(found.is_none());
            }
            assert_eq!(body.is_free(&q), body.contact(&q, 1.0).is_none());
        }
        assert!(hit > 0 && missed > 0, "{hit} {missed}");
    }
}
