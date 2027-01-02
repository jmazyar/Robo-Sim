//! What a camera and a 3D lidar on the robot measure, found by casting rays
//! into the world. Robots without them in their file get one each to try out.

use crate::live::fit;
use crate::{Noise, Simulation};
use rapier3d::prelude::*;
use robo_msgs::{Camera, Lidar3d};
use std::collections::HashMap;
use std::f32::consts::{PI, TAU};
use std::ops::Range;
use std::sync::OnceLock;

/// Where a camera sees nothing.
const SKY: [u8; 4] = [178, 200, 222, 255];
/// Light comes from above, a little from the front and the left.
const LIGHT: [f32; 3] = [0.3, 0.2, 0.93];

/// What a camera sees.
#[derive(Clone, Debug, Default)]
pub struct Look {
    pub width: usize,
    pub height: usize,
    /// Red, green, blue and opacity, row by row from the top left.
    pub rgba: Vec<u8>,
    /// How far ahead of the camera each pixel is, in metres, as depth cameras
    /// measure it. 0 where nothing was measured. Empty for a camera that only
    /// sees colours.
    pub depth: Vec<f32>,
    /// Every pixel that was measured, in the world. z is up. Empty for a
    /// camera that only sees colours.
    pub points: Vec<[f32; 3]>,
    /// The scene's named things in the picture, the largest first.
    pub things: Vec<Thing>,
}

/// Below this cosine between the laser and a surface, too little light comes
/// back: about 84° from straight on.
const GRAZING: f32 = 0.1;

/// A thing with a name that a camera sees: see `Simulation::seen_of`.
pub(crate) struct SeenThing {
    /// Its own name, such as "Crate 2".
    pub name: String,
    /// Its middle, in the world: x, y and z.
    pub at: [f64; 3],
    /// How far it reaches from its middle along the floor, at most, in
    /// metres.
    pub reach: f32,
}

/// What a thermal camera sees.
#[derive(Clone, Debug, Default)]
pub struct Heat {
    pub width: usize,
    pub height: usize,
    /// How warm each pixel is, in °C, row by row from the top left.
    pub celsius: Vec<f32>,
}

/// How warm the room and everything in it is, in °C.
pub const ROOM: f32 = 21.0;

/// Something with a name in the scene, as a camera sees it.
#[derive(Clone, Debug, PartialEq)]
pub struct Thing {
    pub name: String,
    /// The pixels around it: left, top, right and bottom. The last two are
    /// just outside.
    pub area: [usize; 4],
    /// How many pixels show it.
    pub pixels: usize,
}

impl Simulation {
    /// What `camera` sees now. The robot itself is not seen. A camera
    /// without depth measures no depth and no points.
    ///
    /// A camera with a live picture from outside, such as a webcam's, shows
    /// that instead, at its own size, with nothing of the scene named in it.
    /// A depth camera still measures depth in the simulation.
    pub fn look(&self, camera: &Camera) -> Look {
        self.look_of(0, camera)
    }

    /// What `camera` on the `i`th robot sees now, or its live picture.
    pub fn look_of(&self, i: usize, camera: &Camera) -> Look {
        let live = self
            .live
            .as_ref()
            .and_then(|l| l.picture_of(i, &camera.name));
        let Some(frame) = live else {
            return self.traced(i, camera);
        };
        let [width, height] = camera.size.map(|v| v.clamp(1, 1024));
        let rgba = fit(&frame, width, height);
        if !camera.depth {
            return Look {
                width,
                height,
                rgba,
                ..Default::default()
            };
        }
        Look {
            rgba,
            things: Vec::new(),
            ..self.traced(i, camera)
        }
    }

    /// Whether `camera` of the first robot shows a live picture from
    /// outside.
    pub fn is_live(&self, camera: &Camera) -> bool {
        self.is_live_of(0, camera)
    }

    /// The same, for a camera of the `i`th robot.
    pub fn is_live_of(&self, i: usize, camera: &Camera) -> bool {
        (self.live.as_ref()).is_some_and(|l| l.picture_of(i, &camera.name).is_some())
    }

    /// What `camera` on the `i`th robot sees of the simulated scene.
    fn traced(&self, i: usize, camera: &Camera) -> Look {
        let [width, height] = camera.size.map(|v| v.clamp(1, 1024));
        let (origin, rotation) = self.mount(i, camera.on.as_deref(), camera.position);
        let turn = aim(rotation, camera);
        let optics = Optics::of(camera, width, height);
        let light = Vector::from(LIGHT).normalize();
        // Darker at night: the scene's sun and lamps, and as `[randomize]`
        // light says.
        let dim = self.things.brightness() * self.light;
        let range = camera.range as f32;
        let measures = camera.depth;
        let rows = |rows: Range<usize>| {
            let stops = |h: ColliderHandle, c: &Collider| self.stops_light(i, h, c);
            let filter = QueryFilter::new().predicate(&stops);
            let query = self.world.query_pipeline_with_filter(filter);
            let (mut part, mut named) = (Look::default(), Seen::new());
            for v in rows {
                for u in 0..width {
                    // x ahead, y left, z up.
                    let Some(along) = optics.ray(u, v) else {
                        // Outside a fisheye's circle.
                        part.rgba.extend(DARK);
                        if measures {
                            part.depth.push(0.0);
                        }
                        continue;
                    };
                    let dir = turn * along;
                    let hit = query.cast_ray_and_get_normal(&Ray::new(origin, dir), range, true);
                    match hit {
                        Some((id, hit)) => {
                            let color = self.palette.get(id).unwrap_or([0.6; 3]);
                            let lit = (0.4 + 0.6 * hit.normal.dot(light).max(0.0)) * dim;
                            let distance = hit.time_of_impact;
                            part.rgba.extend(color.map(|c| (c * lit * 255.0) as u8));
                            part.rgba.push(255);
                            if self.named.get(id).is_some() {
                                add(&mut named, id, ([u, v], [u, v], 1));
                            }
                            if !measures {
                                continue;
                            }
                            if self.reflects(id) {
                                part.depth.push(optics.depth(along, distance));
                                part.points.push((origin + dir * distance).to_array());
                            } else {
                                part.depth.push(0.0);
                            }
                        }
                        None => {
                            part.rgba.extend(SKY);
                            if measures {
                                part.depth.push(0.0);
                            }
                        }
                    }
                }
            }
            (part, named)
        };
        let mut look = Look {
            width,
            height,
            ..Default::default()
        };
        let mut seen = Seen::new();
        for (part, named) in in_parallel(height, width, rows) {
            look.rgba.extend(part.rgba);
            look.depth.extend(part.depth);
            look.points.extend(part.points);
            for (id, area) in named {
                add(&mut seen, self.whole(id), area);
            }
        }
        look.things = (seen.into_iter())
            .map(|(id, (low, high, pixels))| Thing {
                name: self.names[&id].clone(),
                area: [low[0], low[1], high[0] + 1, high[1] + 1],
                pixels,
            })
            .collect();
        // The same order in every run: ties go by name.
        (look.things).sort_by(|a, b| {
            (b.pixels.cmp(&a.pixels))
                .then(a.area.cmp(&b.area))
                .then_with(|| a.name.cmp(&b.name))
        });
        look
    }

    /// The thing that `id` is part of, such as a person's leg: the first named
    /// part of its body, so that a person is seen once, whole.
    fn whole(&self, id: ColliderHandle) -> ColliderHandle {
        let Some(body) = self.world.colliders.get(id).and_then(Collider::parent) else {
            return id;
        };
        let parts = self.world.bodies[body].colliders();
        let named = parts.iter().find(|c| self.named.get(**c).is_some());
        named.copied().unwrap_or(id)
    }

    /// Whether `camera` sees a thing called `words`, such as "crate": the
    /// middle of one is in its view, and nothing hides it. Much cheaper than
    /// `look`: one ray for each thing of that name.
    /// A camera with a live picture sees nothing of the scene.
    pub fn sees(&self, camera: &Camera, words: &str) -> bool {
        self.sees_of(0, camera, words)
    }

    /// The same, for a camera on the `i`th robot. Other robots can hide it.
    pub fn sees_of(&self, i: usize, camera: &Camera, words: &str) -> bool {
        self.seen_of(i, camera, words).is_some()
    }

    /// Where the nearest thing called `words` is that a camera on the `i`th
    /// robot sees now, as `sees_of` sees it: the middle of it, x, y and z.
    pub fn seen_at_of(&self, i: usize, camera: &Camera, words: &str) -> Option<[f64; 3]> {
        self.seen_of(i, camera, words).map(|s| s.at)
    }

    /// The nearest thing called `words` that a camera on the `i`th robot
    /// sees now, as `sees_of` sees it.
    pub(crate) fn seen_of(&self, i: usize, camera: &Camera, words: &str) -> Option<SeenThing> {
        if self.is_live_of(i, camera) {
            return None;
        }
        let [width, height] = camera.size.map(|v| v.clamp(1, 1024));
        let (origin, rotation) = self.mount(i, camera.on.as_deref(), camera.position);
        let back = aim(rotation, camera).inverse();
        let optics = Optics::of(camera, width, height);
        let range = camera.range as f32;
        let stops = |h: ColliderHandle, c: &Collider| self.stops_light(i, h, c);
        let filter = QueryFilter::new().predicate(&stops);
        let query = self.world.query_pipeline_with_filter(filter);
        let wanted = |id: ColliderHandle| self.names.get(&id).is_some_and(|n| is_called(n, words));
        (self.names.iter())
            .filter(|(_, name)| is_called(name, words))
            .filter_map(|(id, name)| Some((name, self.world.colliders.get(*id)?)))
            .filter_map(|(name, c)| {
                let to = c.position().translation - origin;
                // x ahead, y left, z up.
                let seen = back * to;
                let far = to.length();
                if !optics.shows(seen) || far > range {
                    return None;
                }
                let ray = Ray::new(origin, to / far);
                let hit = query.cast_ray_and_get_normal(&ray, far, true);
                let shown = hit.is_some_and(|(id, _)| wanted(id));
                shown.then_some((far, name, c))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, name, c)| SeenThing {
                name: name.clone(),
                at: c.position().translation.to_array().map(f64::from),
                reach: c.compute_aabb().half_extents().with_z(0.0).length(),
            })
    }

    /// What `lidar` measures now: the points it hits, in the world. z is up.
    pub fn sweep(&self, lidar: &Lidar3d) -> Vec<[f32; 3]> {
        self.sweep_of(0, lidar)
    }

    /// The same, for a 3D lidar on the `i`th robot.
    pub fn sweep_of(&self, i: usize, lidar: &Lidar3d) -> Vec<[f32; 3]> {
        let (origin, rotation) = self.mount(i, lidar.on.as_deref(), lidar.position);
        let channels = lidar.channels.clamp(1, 128);
        let rays = lidar.rays.clamp(1, 4096);
        let [down, up] = lidar.spread.map(|d| d.to_radians() as f32);
        let range = lidar.range as f32;
        let spread = lidar.noise as f32;
        let nearest = lidar.min_range as f32;
        // All the way around, the last ray would meet the first, so the rays
        // part the circle evenly; narrower, they reach both edges, centred
        // straight ahead.
        let (start, step) = if lidar.fov >= 360.0 {
            (-PI, TAU / rays as f32)
        } else if rays > 1 {
            let width = (lidar.fov.max(1.0) as f32).to_radians();
            (-width / 2.0, width / (rays - 1) as f32)
        } else {
            (0.0, 0.0)
        };
        let some_channels = |channels_here: Range<usize>| {
            let stops = |h: ColliderHandle, c: &Collider| self.stops_light(i, h, c);
            let filter = QueryFilter::new().predicate(&stops);
            let query = self.world.query_pipeline_with_filter(filter);
            let mut out = Vec::new();
            for c in channels_here {
                let share = c as f32 / (channels - 1).max(1) as f32;
                let pitch = -down + share * (up + down);
                // Each line's own noise, new in every sweep.
                let mut noise = Noise::new(self.steps.wrapping_mul(131) + c as u64);
                for r in 0..rays {
                    let a = start + r as f32 * step;
                    let level = Vector::new(a.cos(), a.sin(), 0.0) * pitch.cos();
                    let dir = rotation * (level + Vector::new(0.0, 0.0, pitch.sin()));
                    let hit = query.cast_ray_and_get_normal(&Ray::new(origin, dir), range, true);
                    let Some((h, hit)) = hit else {
                        continue;
                    };
                    // Too near to measure, or too little light comes back:
                    // from dark things, and from surfaces the laser grazes.
                    let grazes = hit.normal.dot(dir).abs() < GRAZING;
                    if hit.time_of_impact < nearest || grazes || !self.reflects(h) {
                        continue;
                    }
                    let d = hit.time_of_impact + noise.gauss() * spread;
                    out.push((origin + dir * d).to_array());
                }
            }
            out
        };
        in_parallel(channels, rays, some_channels).concat()
    }

    /// What a thermal camera sees now. Glass stops warmth, as it does for
    /// real thermal cameras, though light goes through.
    pub fn feel(&self, camera: &Camera) -> Heat {
        self.feel_of(0, camera)
    }

    /// The same, for a thermal camera on the `i`th robot.
    pub fn feel_of(&self, i: usize, camera: &Camera) -> Heat {
        let [width, height] = camera.size.map(|v| v.clamp(1, 1024));
        let (origin, rotation) = self.mount(i, camera.on.as_deref(), camera.position);
        let turn = aim(rotation, camera);
        let optics = Optics::of(camera, width, height);
        let range = camera.range as f32;
        let own = self.bodies[i].mark;
        let rows = |rows: Range<usize>| {
            let stops = |_: ColliderHandle, c: &Collider| c.user_data != own;
            let filter = QueryFilter::new().predicate(&stops);
            let query = self.world.query_pipeline_with_filter(filter);
            let mut part = Vec::new();
            for v in rows {
                for u in 0..width {
                    // Outside a fisheye's circle, nothing is felt.
                    let Some(along) = optics.ray(u, v) else {
                        part.push(ROOM);
                        continue;
                    };
                    let dir = turn * along;
                    let hit = query.cast_ray(&Ray::new(origin, dir), range, true);
                    let warm = hit.and_then(|(id, _)| self.warmth.get(id));
                    part.push(warm.unwrap_or(ROOM));
                }
            }
            part
        };
        Heat {
            width,
            height,
            celsius: in_parallel(height, width, rows).concat(),
        }
    }

    /// Where something at `place` on the `i`th robot is in the world, and
    /// how it is turned: as the robot's body, or with `on`, as that link of
    /// one of the robot's arms, or its tool point with "tool", as the
    /// pan-tilt head of that name, turned as it is now, or as that link of
    /// the robot's 3D model. Then `place` is in that frame.
    pub(crate) fn mount(&self, i: usize, on: Option<&str>, place: [f64; 3]) -> (Vector, Rotation) {
        let p = place.map(|v| v as f32);
        let robot = &self.bodies[i].robot;
        let link = on.and_then(|name| self.frame_of(i, name));
        if let Some(link) = link {
            return (link * Vector::from(p), link.rotation);
        }
        let (body, height) = robot.base();
        let pose = *self.world.bodies[body].position();
        let at = pose * Vector::new(p[0], p[1], p[2] - height);
        (at, pose.rotation)
    }
}

impl Simulation {
    /// Where the thing called `name` that sensors may sit on is now, on the
    /// `i`th robot: a link of one of its arms, its tool point, a pan-tilt
    /// head, or a link of its 3D model, in that order.
    pub(crate) fn frame_of(&self, i: usize, name: &str) -> Option<Pose> {
        let robot = &self.bodies.get(i)?.robot;
        (robot.arm_frame(&self.world, name))
            .or_else(|| self.head_frame(i, name))
            .or_else(|| self.model_link(i, name))
    }
}

/// Where a fisheye camera sees nothing.
const DARK: [u8; 4] = [0, 0, 0, 255];

/// How a camera's lens bends the light to its pixels.
struct Optics {
    /// Equidistant, as most fisheye lenses: a pixel's distance from the
    /// middle grows as the angle from straight ahead. Else as usual lenses,
    /// with straight lines.
    fisheye: bool,
    /// Pixels from the middle per tangent of the angle, or for a fisheye,
    /// per radian.
    focal: f32,
    /// Half its field of view, in radians: a fisheye sees nothing past it.
    half: f32,
    half_w: f32,
    half_h: f32,
}

impl Optics {
    fn of(camera: &Camera, width: usize, height: usize) -> Self {
        let half = camera.fov.to_radians() as f32 / 2.0;
        let half_w = width as f32 / 2.0;
        let focal = if camera.fisheye {
            half_w / half
        } else {
            half_w / half.tan()
        };
        Self {
            fisheye: camera.fisheye,
            focal,
            half,
            half_w,
            half_h: height as f32 / 2.0,
        }
    }

    /// Which way the pixel `u`, `v` looks from the camera, x ahead, y left
    /// and z up, of unit length. None outside a fisheye's circle.
    fn ray(&self, u: usize, v: usize) -> Option<Vector> {
        let (left, up) = (self.half_w - u as f32 - 0.5, self.half_h - v as f32 - 0.5);
        if !self.fisheye {
            return Some(Vector::new(self.focal, left, up).normalize());
        }
        let out = left.hypot(up);
        let angle = out / self.focal;
        if angle > self.half {
            return None;
        }
        let (sin, cos) = angle.sin_cos();
        let k = if out > 0.0 { sin / out } else { 0.0 };
        Some(Vector::new(cos, left * k, up * k))
    }

    /// The depth of a pixel that looks `along` and sees something `distance`
    /// away: how far ahead of the camera it is, or for a fisheye, which sees
    /// to the side and behind, how far it is.
    fn depth(&self, along: Vector, distance: f32) -> f32 {
        if self.fisheye {
            distance
        } else {
            distance * along.x
        }
    }

    /// Whether the picture shows what is at `seen` from the camera, x ahead,
    /// y left and z up.
    fn shows(&self, seen: Vector) -> bool {
        if !self.fisheye {
            let (wide, high) = (self.half_w / self.focal, self.half_h / self.focal);
            return seen.x > 0.0 && seen.y.abs() <= wide * seen.x && seen.z.abs() <= high * seen.x;
        }
        let side = seen.y.hypot(seen.z);
        let angle = side.atan2(seen.x);
        let k = angle * self.focal / side.max(1e-9);
        let inside = (seen.y * k).abs() <= self.half_w && (seen.z * k).abs() <= self.half_h;
        angle <= self.half && inside
    }
}

/// Which way a camera on a robot turned by `rotation` looks: its yaw, then
/// its tilt down.
fn aim(rotation: Rotation, camera: &Camera) -> Rotation {
    let yaw = Rotation::from_rotation_z(camera.yaw.to_radians() as f32);
    rotation * yaw * Rotation::from_rotation_y(camera.tilt.to_radians() as f32)
}

/// Whether a thing called `name` is what `words` ask for: the same name, or
/// one that holds them, such as "Crate 2" for "crate". Neither case nor "a",
/// "an" or "the" before them matters.
fn is_called(name: &str, words: &str) -> bool {
    let words = words.trim();
    let bare = ["a ", "an ", "the "]
        .iter()
        .find_map(|a| {
            let head = words.get(..a.len())?;
            head.eq_ignore_ascii_case(a).then_some(&words[a.len()..])
        })
        .unwrap_or(words)
        .trim();
    let (name, bare) = (name.as_bytes(), bare.as_bytes());
    let same = |w: &[u8]| w.eq_ignore_ascii_case(bare);
    !bare.is_empty() && name.windows(bare.len()).any(same)
}

/// The named things in a picture: the lowest and the highest pixel of each,
/// and how many pixels show it.
type Seen = HashMap<ColliderHandle, ([usize; 2], [usize; 2], usize)>;

/// Counts `area`, pixels of the thing `id`, to what was seen of it.
fn add(seen: &mut Seen, id: ColliderHandle, area: ([usize; 2], [usize; 2], usize)) {
    let (low, high, count) = area;
    let (l, h, n) = seen.entry(id).or_insert((low, high, 0));
    *l = [l[0].min(low[0]), l[1].min(low[1])];
    *h = [h[0].max(high[0]), h[1].max(high[1])];
    *n += count;
}

/// Below this many rays, starting threads takes longer than casting them.
const FEW_RAYS: usize = 256;

/// Splits `0..count` into a few runs, one for each thread, and returns what
/// `work` makes of them, in order. `each`: how many rays `work` casts for
/// each of `count`. Few rays are all cast on this thread.
fn in_parallel<T: Send>(
    count: usize,
    each: usize,
    work: impl Fn(Range<usize>) -> T + Sync,
) -> Vec<T> {
    if count == 0 {
        return Vec::new();
    }
    if count.saturating_mul(each) < FEW_RAYS {
        return vec![work(0..count)];
    }
    let size = count.div_ceil(threads().min(4)).max(1);
    let work = &work;
    std::thread::scope(|s| {
        // The first run is this thread's own.
        let others: Vec<_> = (size..count)
            .step_by(size)
            .map(|start| s.spawn(move || work(start..(start + size).min(count))))
            .collect();
        let mut runs = vec![work(0..size.min(count))];
        runs.extend(others.into_iter().map(|run| run.join().unwrap()));
        runs
    })
}

/// How many threads the computer runs at once: asked only once, as asking
/// takes a while on some systems.
fn threads() -> usize {
    static THREADS: OnceLock<usize> = OnceLock::new();
    let count = || std::thread::available_parallelism().map_or(1, usize::from);
    *THREADS.get_or_init(count)
}

/// Calls `work` with the index of each of `slots`, and the slot to fill, on
/// a few threads when they cast `rays` rays in all, in the order of the
/// slots on each. What each slot gets does not depend on the threads. Few
/// rays are all cast on this thread.
pub(crate) fn each_in_parallel<T: Send>(
    slots: &mut [T],
    rays: usize,
    work: impl Fn(usize, &mut T) + Sync,
) {
    let many = threads().min(4).min(slots.len());
    if rays < FEW_RAYS || many < 2 {
        for (i, slot) in slots.iter_mut().enumerate() {
            work(i, slot);
        }
        return;
    }
    let size = slots.len().div_ceil(many);
    let work = &work;
    let run = move |first: usize, part: &mut [T]| {
        for (k, slot) in part.iter_mut().enumerate() {
            work(first + k, slot);
        }
    };
    std::thread::scope(|s| {
        let mut runs = slots.chunks_mut(size).enumerate();
        // The first run is this thread's own.
        let own = runs.next();
        for (k, slots) in runs {
            s.spawn(move || run(k * size, slots));
        }
        if let Some((_, slots)) = own {
            run(0, slots);
        }
    });
}

/// A camera's labelled picture, as segmentation cameras give it: which thing
/// each pixel shows. See `Simulation::labels_of`.
#[derive(Clone, Debug, Default)]
pub struct Labels {
    pub width: usize,
    pub height: usize,
    /// The number of the thing that each pixel shows, row by row from the
    /// top left: 0 where it shows nothing.
    pub ids: Vec<u32>,
    /// What the picture shows, by number, the lowest first.
    pub things: Vec<Label>,
}

/// One thing in a labelled picture.
#[derive(Clone, Debug, PartialEq)]
pub struct Label {
    /// Its number: the same in every picture of the same simulation. The
    /// robots have the lowest, from 1.
    pub id: u32,
    /// What kind of thing it is: "floor", "box", "cylinder", "person",
    /// "model", "robot", or the kind of one of the scene's things, such as
    /// "door".
    pub kind: &'static str,
    /// Its name in the scene, or else its kind and number, such as "box 27".
    pub name: String,
    /// How many pixels show it.
    pub pixels: usize,
}

/// The lowest number of the scene's things in labelled pictures: those
/// below it are the robots'.
const FIRST_THING: usize = crate::MOST_ROBOTS + 1;

impl Labels {
    /// The picture in colour: each kind of thing in its own colour, each
    /// thing of a kind a little lighter or darker, and black where it shows
    /// nothing. Red, green, blue and opacity, row by row.
    pub fn rgba(&self) -> Vec<u8> {
        let kinds: HashMap<u32, &str> = self.things.iter().map(|t| (t.id, t.kind)).collect();
        (self.ids.iter())
            .flat_map(|id| {
                let [r, g, b] = kinds
                    .get(id)
                    .map_or([0; 3], |kind| shade(kind_colour(kind), *id));
                [r, g, b, 255]
            })
            .collect()
    }
}

/// The colour of a kind of thing in labelled pictures: red, green and blue.
pub fn kind_colour(kind: &str) -> [u8; 3] {
    match kind {
        "floor" => [90, 90, 96],
        "box" => [230, 140, 40],
        "cylinder" => [220, 200, 50],
        "person" => [220, 40, 60],
        "model" => [70, 130, 200],
        "robot" => [40, 190, 90],
        "door" | "drawer" => [150, 90, 50],
        "valve" | "gauge" | "button" => [170, 80, 200],
        "conveyor" | "lift" | "stairs" | "ramp" => [100, 200, 210],
        _ => [200, 200, 200],
    }
}

/// `colour`, a little lighter or darker for the thing numbered `id`.
fn shade(colour: [u8; 3], id: u32) -> [u8; 3] {
    let k = 0.7 + 0.3 * f32::from((id.wrapping_mul(2_654_435_761) >> 24) as u8) / 255.0;
    colour.map(|c| (f32::from(c) * k) as u8)
}

/// What kind of object a collider's shape makes, for one that is neither a
/// robot, a person nor one of the scene's things.
fn shape_kind(c: Option<&Collider>) -> &'static str {
    use rapier3d::parry::shape::TypedShape;
    match c.map(|c| c.shape().as_typed_shape()) {
        Some(TypedShape::Cuboid(_)) => "box",
        // Upright cylinders are compounds of one turned cylinder.
        Some(TypedShape::Compound(_)) => "cylinder",
        Some(TypedShape::TriMesh(_)) => "model",
        _ => "thing",
    }
}

impl Simulation {
    /// The labelled picture of `camera` on the `i`th robot, as segmentation
    /// cameras give it: which thing each pixel shows, by a number of its own,
    /// with the kind and the name of each. The robot itself is not seen.
    /// Only of the simulated scene, also for a camera with a live picture.
    pub fn labels_of(&self, i: usize, camera: &Camera) -> Labels {
        let [width, height] = camera.size.map(|v| v.clamp(1, 1024));
        let (origin, rotation) = self.mount(i, camera.on.as_deref(), camera.position);
        let turn = aim(rotation, camera);
        let optics = Optics::of(camera, width, height);
        let range = camera.range as f32;
        let rows = |rows: Range<usize>| {
            let stops = |h: ColliderHandle, c: &Collider| self.stops_light(i, h, c);
            let filter = QueryFilter::new().predicate(&stops);
            let query = self.world.query_pipeline_with_filter(filter);
            let mut part = Vec::with_capacity(rows.len() * width);
            for v in rows {
                for u in 0..width {
                    let hit = optics.ray(u, v).and_then(|along| {
                        let ray = Ray::new(origin, turn * along);
                        query.cast_ray(&ray, range, true)
                    });
                    part.push(hit.map(|(h, _)| h));
                }
            }
            part
        };
        let hits = in_parallel(height, width, rows).concat();
        let things = self.thing_readings();
        let mut known: HashMap<ColliderHandle, u32> = HashMap::new();
        let mut found: std::collections::BTreeMap<u32, Label> = Default::default();
        let mut ids = Vec::with_capacity(hits.len());
        for hit in hits {
            let Some(h) = hit else {
                ids.push(0);
                continue;
            };
            let id = *known.entry(h).or_insert_with(|| {
                let label = self.label(h, &things);
                let id = label.id;
                found.entry(id).or_insert(label);
                id
            });
            if let Some(label) = found.get_mut(&id) {
                label.pixels += 1;
            }
            ids.push(id);
        }
        Labels {
            width,
            height,
            ids,
            things: found.into_values().collect(),
        }
    }

    /// The label of what the collider `h` is part of, whole: a robot, a
    /// person, one of the scene's things, or another object.
    fn label(&self, h: ColliderHandle, things: &[crate::scene::ThingReading]) -> Label {
        let collider = self.world.colliders.get(h);
        let robot = collider.and_then(|c| {
            let own = |b: &crate::Body| b.mark == c.user_data || b.parts.contains(&h);
            self.bodies.iter().position(own)
        });
        if let Some(k) = robot {
            return Label {
                id: k as u32 + 1,
                kind: "robot",
                name: format!("robot {}", k + 1),
                pixels: 0,
            };
        }
        // The first collider of its body stands for all of it, such as for
        // the parts of a person or of a 3D model.
        let body = collider.and_then(Collider::parent);
        let first = body.and_then(|b| self.world.bodies.get(b)?.colliders().first().copied());
        let at = (self.colors.iter()).position(|(c, _)| *c == first.unwrap_or(h));
        let id = at.map_or(u32::MAX, |k| (FIRST_THING + k) as u32);
        let name = self.names.get(&self.whole(h)).cloned();
        let thing = name
            .as_deref()
            .and_then(|n| things.iter().find(|t| t.name == n));
        let kind = if h == self.colors[0].0 {
            "floor"
        } else if self.warmth.get(h).is_some() {
            "person"
        } else if let Some(t) = thing {
            t.kind.name()
        } else {
            shape_kind(collider)
        };
        Label {
            id,
            kind,
            name: name.unwrap_or_else(|| format!("{kind} {id}")),
            pixels: 0,
        }
    }
}
