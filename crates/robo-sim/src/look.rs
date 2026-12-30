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
        let focal = width as f32 / 2.0 / (camera.fov.to_radians() as f32 / 2.0).tan();
        let (half_w, half_h) = (width as f32 / 2.0, height as f32 / 2.0);
        let light = Vector::from(LIGHT).normalize();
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
                    let (left, up) = (half_w - u as f32 - 0.5, half_h - v as f32 - 0.5);
                    let pixel = Vector::new(focal, left, up);
                    let along = pixel.normalize();
                    let dir = turn * along;
                    let hit = query.cast_ray_and_get_normal(&Ray::new(origin, dir), range, true);
                    match hit {
                        Some((id, hit)) => {
                            let color = self.palette.get(id).unwrap_or([0.6; 3]);
                            let lit = 0.4 + 0.6 * hit.normal.dot(light).max(0.0);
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
                                part.depth.push(distance * along.x);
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
        let [width, height] = camera.size.map(|v| v.clamp(1, 1024) as f32);
        let (origin, rotation) = self.mount(i, camera.on.as_deref(), camera.position);
        let back = aim(rotation, camera).inverse();
        let wide = (camera.fov.to_radians() as f32 / 2.0).tan();
        let high = wide * height / width;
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
                if seen.x <= 0.0
                    || seen.y.abs() > wide * seen.x
                    || seen.z.abs() > high * seen.x
                    || far > range
                {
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
                    let a = -PI + r as f32 * TAU / rays as f32;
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
        let focal = width as f32 / 2.0 / (camera.fov.to_radians() as f32 / 2.0).tan();
        let (half_w, half_h) = (width as f32 / 2.0, height as f32 / 2.0);
        let range = camera.range as f32;
        let own = self.bodies[i].mark;
        let rows = |rows: Range<usize>| {
            let stops = |_: ColliderHandle, c: &Collider| c.user_data != own;
            let filter = QueryFilter::new().predicate(&stops);
            let query = self.world.query_pipeline_with_filter(filter);
            let mut part = Vec::new();
            for v in rows {
                for u in 0..width {
                    let (left, up) = (half_w - u as f32 - 0.5, half_h - v as f32 - 0.5);
                    let dir = turn * Vector::new(focal, left, up).normalize();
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
    /// the robot's arm, or its tool point with "tool". Then `place` is in the
    /// link's frame.
    pub(crate) fn mount(&self, i: usize, on: Option<&str>, place: [f64; 3]) -> (Vector, Rotation) {
        let p = place.map(|v| v as f32);
        let robot = &self.bodies[i].robot;
        let link = on.and_then(|name| robot.arm()?.frame(&self.world, name));
        if let Some(link) = link {
            return (link * Vector::from(p), link.rotation);
        }
        let (body, height) = robot.base();
        let pose = *self.world.bodies[body].position();
        let at = pose * Vector::new(p[0], p[1], p[2] - height);
        (at, pose.rotation)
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
