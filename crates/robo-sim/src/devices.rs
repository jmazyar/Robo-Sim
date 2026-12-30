//! What a robot has besides its sensors and its motors: lights, pan-tilt
//! heads, satellite positioning, a compass, a barometer, touch sensors and a
//! wrist that measures force and torque. They are only simulated: nothing of
//! them is sent to a real robot.

use crate::robots::{FENCE, HELD};
use crate::{Noise, STEPS_PER_SECOND, Simulation};
use anyhow::Context;
use rapier3d::parry::shape::Ball;
use rapier3d::prelude::*;
use robo_msgs::{Barometer, Compass, Gps, LightKind, RobotConfig, Touch};

/// The Earth's mean radius, in metres.
const EARTH: f64 = 6_371_000.0;
/// How often the compass reads anew, in steps: 20 times a second.
const COMPASS_EVERY: u64 = STEPS_PER_SECOND as u64 / 20;

/// A light of a robot, as it is now.
#[derive(Clone, Debug, PartialEq)]
pub struct LightState {
    pub name: String,
    pub kind: LightKind,
    pub on: bool,
    /// Red, green and blue, 0 to 255.
    pub colour: [u8; 3],
    /// From 0 to 1: the share of its lumens that it gives.
    pub brightness: f64,
    /// How bright it is at full brightness, in lumens.
    pub lumens: f64,
    /// How wide a spot shines, in degrees.
    pub cone: f64,
    position: [f64; 3],
    yaw: f64,
    tilt: f64,
    mount: Option<String>,
}

/// A pan-tilt head, where it is turned now.
#[derive(Clone, Debug, PartialEq)]
pub struct HeadState {
    pub name: String,
    /// Where it is turned now, in degrees: + pans to the left, and tilts
    /// down.
    pub pan: f64,
    pub tilt: f64,
    /// Where it turns to: pan and tilt, in degrees.
    pub goal: [f64; 2],
    /// How far it pans and tilts, in degrees, as its robot file says.
    pub pan_range: [f64; 2],
    pub tilt_range: [f64; 2],
    /// Degrees a second.
    speed: f64,
    position: [f64; 3],
    mount: Option<String>,
}

/// A camera that sits on a head, which `look_at_of` can aim by turning it.
struct Aimer {
    name: String,
    head: String,
    position: [f64; 3],
    yaw: f64,
    tilt: f64,
}

/// What one robot has of them.
pub(crate) struct Devices {
    lights: Vec<LightState>,
    heads: Vec<HeadState>,
    aimers: Vec<Aimer>,
    gps: Option<Gps>,
    compass: Option<Compass>,
    barometer: Option<Barometer>,
    touches: Vec<Touch>,
    force_torque: bool,
    /// Goes up whenever a light changes.
    changes: u64,
}

impl Devices {
    pub fn new(cfg: &RobotConfig) -> Self {
        let lights = (cfg.lights().iter())
            .map(|l| LightState {
                name: l.called().to_owned(),
                kind: l.kind,
                on: l.on_at_start,
                colour: l.colour,
                brightness: 1.0,
                lumens: l.lumens,
                cone: l.cone,
                position: l.position,
                yaw: l.yaw,
                tilt: l.tilt,
                mount: l.on.clone(),
            })
            .collect();
        let heads: Vec<HeadState> = (cfg.pan_tilts().iter())
            .map(|h| {
                let rest = [within(0.0, h.pan), within(0.0, h.tilt)];
                HeadState {
                    name: h.name.clone(),
                    pan: rest[0],
                    tilt: rest[1],
                    goal: rest,
                    pan_range: h.pan,
                    tilt_range: h.tilt,
                    speed: h.speed,
                    position: h.position,
                    mount: h.on.clone(),
                }
            })
            .collect();
        let on_head = |on: &Option<String>| {
            let on = on.as_deref();
            heads.iter().find(|h| on == Some(h.name.as_str()))
        };
        let aimers = (cfg.cameras().iter().chain(cfg.thermals()))
            .filter_map(|c| {
                Some(Aimer {
                    name: c.name.clone(),
                    head: on_head(&c.on)?.name.clone(),
                    position: c.position,
                    yaw: c.yaw,
                    tilt: c.tilt,
                })
            })
            .collect();
        Self {
            lights,
            heads,
            aimers,
            gps: cfg.gps().cloned().filter(|g| g.connected),
            compass: cfg.compass().cloned().filter(|c| c.connected),
            barometer: cfg.barometer().cloned().filter(|b| b.connected),
            touches: cfg.all_touches(),
            force_torque: cfg.arm().is_some_and(|a| a.force_torque),
            changes: 0,
        }
    }

    /// Turns the heads on their way to their goals, for `dt` seconds.
    /// Returns whether one moved.
    pub fn turn(&mut self, dt: f32) -> bool {
        let mut moved = false;
        for h in &mut self.heads {
            let most = h.speed * f64::from(dt);
            let [pan, tilt] = h.goal;
            let next = [toward(h.pan, pan, most), toward(h.tilt, tilt, most)];
            if next != [h.pan, h.tilt] {
                [h.pan, h.tilt] = next;
                moved = true;
            }
        }
        moved
    }

    /// The names of the heads, which sensors and lights may sit on.
    pub fn head_names(&self) -> impl Iterator<Item = &str> {
        self.heads.iter().map(|h| h.name.as_str())
    }

    /// The names of the lights and touch sensors, with where each sits, for
    /// the simulation to check that it is there.
    pub fn mounts(&self) -> impl Iterator<Item = (&str, &str, &str)> {
        let lights = (self.lights.iter())
            .filter_map(|l| Some(("light", l.name.as_str(), l.mount.as_deref()?)));
        let heads = (self.heads.iter())
            .filter_map(|h| Some(("pan-tilt head", h.name.as_str(), h.mount.as_deref()?)));
        let touches = (self.touches.iter())
            .filter_map(|t| Some(("touch sensor", t.name.as_str(), t.on.as_deref()?)));
        lights.chain(heads).chain(touches)
    }

    /// The light called `name`.
    fn light_mut(&mut self, name: &str) -> anyhow::Result<&mut LightState> {
        let names: Vec<String> = self.lights.iter().map(|l| l.name.clone()).collect();
        let found = self.lights.iter_mut().find(|l| l.name == name);
        found.with_context(|| {
            if names.is_empty() {
                return "the robot has no lights".to_owned();
            }
            let all = names.join(", ");
            format!("the robot has no light called '{name}': it has {all}")
        })
    }

    /// The head called `name`, or the first with an empty name.
    fn head(&self, name: &str) -> anyhow::Result<&HeadState> {
        let found = match name.trim() {
            "" => self.heads.first(),
            name => self.heads.iter().find(|h| h.name == name),
        };
        found.with_context(|| {
            let names: Vec<&str> = self.head_names().collect();
            if names.is_empty() {
                return "the robot has no pan-tilt head".to_owned();
            }
            let all = names.join(", ");
            format!("the robot has no pan-tilt head called '{name}': it has {all}")
        })
    }
}

/// `value` kept within `range`, from its lowest to its highest.
fn within(value: f64, [low, high]: [f64; 2]) -> f64 {
    value.max(low).min(high)
}

/// `from` moved toward `to` by at most `most`.
fn toward(from: f64, to: f64, most: f64) -> f64 {
    from + (to - from).clamp(-most, most)
}

impl Simulation {
    /// The lights of the `i`th robot, as they are now, in its file's order.
    /// Empty without that robot.
    pub fn lights_of(&self, i: usize) -> &[LightState] {
        match self.bodies.get(i) {
            Some(b) => &b.devices.lights,
            None => &[],
        }
    }

    /// Goes up whenever a light of any robot is switched, coloured or
    /// dimmed: what draws them need do nothing while it stays the same.
    pub fn lights_changed(&self) -> u64 {
        self.bodies.iter().map(|b| b.devices.changes).sum()
    }

    /// Where the `k`th light of the `i`th robot is in the world now, and
    /// which way it shines: its position, and its rotation as x, y, z, w.
    /// It shines along the rotation's x.
    pub fn light_place_of(&self, i: usize, k: usize) -> Option<([f32; 3], [f32; 4])> {
        let l = self.bodies.get(i)?.devices.lights.get(k)?;
        let (at, turn) = self.mount(i, l.mount.as_deref(), l.position);
        let yaw = Rotation::from_rotation_z(l.yaw.to_radians() as f32);
        let turn = turn * yaw * Rotation::from_rotation_y(l.tilt.to_radians() as f32);
        Some((at.to_array(), turn.to_array()))
    }

    /// Switches the light called `name` of the `i`th robot on or off.
    pub fn switch_light_of(&mut self, i: usize, name: &str, on: bool) -> anyhow::Result<()> {
        let body = self.bodies.get_mut(i).context("no such robot")?;
        let devices = &mut body.devices;
        let light = devices.light_mut(name)?;
        if light.on != on {
            light.on = on;
            devices.changes += 1;
        }
        Ok(())
    }

    /// Gives the light called `name` of the `i`th robot another colour: red,
    /// green and blue, 0 to 255.
    pub fn colour_light_of(&mut self, i: usize, name: &str, colour: [u8; 3]) -> anyhow::Result<()> {
        let body = self.bodies.get_mut(i).context("no such robot")?;
        let devices = &mut body.devices;
        let light = devices.light_mut(name)?;
        if light.colour != colour {
            light.colour = colour;
            devices.changes += 1;
        }
        Ok(())
    }

    /// Dims the light called `name` of the `i`th robot: `brightness` from 0
    /// to 1 is the share of its lumens that it gives.
    pub fn dim_light_of(&mut self, i: usize, name: &str, brightness: f64) -> anyhow::Result<()> {
        anyhow::ensure!(
            (0.0..=1.0).contains(&brightness),
            "brightness must be from 0 to 1"
        );
        let body = self.bodies.get_mut(i).context("no such robot")?;
        let devices = &mut body.devices;
        let light = devices.light_mut(name)?;
        if light.brightness != brightness {
            light.brightness = brightness;
            devices.changes += 1;
        }
        Ok(())
    }

    /// The pan-tilt heads of the `i`th robot, as they are turned now.
    pub fn heads_of(&self, i: usize) -> &[HeadState] {
        match self.bodies.get(i) {
            Some(b) => &b.devices.heads,
            None => &[],
        }
    }

    /// Turns the head called `name` of the `i`th robot, or its first with
    /// "", to `pan` and `tilt` degrees, at its speed, as far as it goes.
    /// Returns where it turns to.
    pub fn aim_head_of(
        &mut self,
        i: usize,
        name: &str,
        pan: f64,
        tilt: f64,
    ) -> anyhow::Result<[f64; 2]> {
        anyhow::ensure!(
            pan.is_finite() && tilt.is_finite(),
            "pan and tilt must be plain numbers"
        );
        let body = self.bodies.get_mut(i).context("no such robot")?;
        let devices = &mut body.devices;
        let name = devices.head(name)?.name.clone();
        let head = (devices.heads.iter_mut())
            .find(|h| h.name == name)
            .context("no such head")?;
        head.goal = [within(pan, head.pan_range), within(tilt, head.tilt_range)];
        Ok(head.goal)
    }

    /// Turns a head of the `i`th robot so that it looks at `at`, x, y and z
    /// in the world. `name`: the head's, or that of a camera on a head,
    /// which then looks there; "" for the first head. Returns where the head
    /// turns to, in degrees, as far as it goes.
    pub fn look_at_of(&mut self, i: usize, name: &str, at: [f64; 3]) -> anyhow::Result<[f64; 2]> {
        let devices = &self.bodies.get(i).context("no such robot")?.devices;
        let aimer = devices.aimers.iter().find(|a| a.name == name);
        let head = devices.head(aimer.map_or(name, |a| a.head.as_str()))?;
        let (origin, base) = self.head_base(i, head);
        let target = Vector::from(at.map(|v| v as f32));
        // A camera looks from beside the head's middle: aimed from there, it
        // looks there once the head has turned.
        let [mut pan, mut tilt] = [head.pan, head.tilt];
        for _ in 0..3 {
            let from = match aimer {
                Some(a) => {
                    let turned = base * turn(pan, tilt);
                    origin + turned * Vector::from(a.position.map(|v| v as f32))
                }
                None => origin,
            };
            let to = base.inverse() * (target - from);
            let level = f64::from(to.x.hypot(to.y));
            pan = f64::from(to.y.atan2(to.x)).to_degrees();
            tilt = (-f64::from(to.z)).atan2(level).to_degrees();
            if let Some(a) = aimer {
                pan -= a.yaw;
                tilt -= a.tilt;
            }
        }
        let name = head.name.clone();
        self.aim_head_of(i, &name, pan, tilt)
    }

    /// Where the head sits, and how it is turned before it pans and tilts.
    fn head_base(&self, i: usize, head: &HeadState) -> (Vector, Rotation) {
        let heads = &self.bodies[i].devices.heads;
        // A head on a head would turn about itself without end.
        let on = (head.mount.as_deref()).filter(|m| !heads.iter().any(|h| h.name == *m));
        self.mount(i, on, head.position)
    }

    /// Where the head called `name` of the `i`th robot is in the world now,
    /// turned as it pans and tilts: what sits on it is placed in this frame.
    pub(crate) fn head_frame(&self, i: usize, name: &str) -> Option<Pose> {
        let heads = &self.bodies.get(i)?.devices.heads;
        let head = heads.iter().find(|h| h.name == name)?;
        let (at, base) = self.head_base(i, head);
        Some(Pose::from_parts(at, base * turn(head.pan, head.tilt)))
    }

    /// Where the link called `name` of the `i`th robot's 3D model is in the
    /// world now. None without a model, or without such a link.
    pub(crate) fn model_link(&self, i: usize, name: &str) -> Option<Pose> {
        let skin = self.body_skin(i)?;
        let (base, height) = self.bodies[i].robot.base();
        let body = self.world.bodies[base].position();
        skin.link(body, height, self.sunk_of(i), name)
    }

    /// The names of the links of the `i`th robot's 3D model, which sensors,
    /// lights and heads may sit on. Empty without a model, and for arms.
    pub fn model_links_of(&self, i: usize) -> Vec<&str> {
        let Some(skin) = self.body_skin(i) else {
            return Vec::new();
        };
        skin.link_names().collect()
    }

    /// Where the `i`th robot's satellite positioning puts it: latitude and
    /// longitude in degrees, and the height above the sea in metres, with
    /// its noise. It gives a new fix `rate` times a second. None without
    /// one, or while it is not connected. Indoors too it finds the sky.
    pub fn gps_of(&self, i: usize) -> Option<[f64; 3]> {
        let gps = self.bodies.get(i)?.devices.gps.as_ref()?;
        let (at, _) = self.mount(i, None, gps.position);
        let fix = (self.time() * gps.rate).floor() as u64;
        let mut noise = Noise::new(self.seed ^ ((i as u64) << 40) ^ fix.wrapping_mul(0x9E37));
        let mut off = || f64::from(noise.gauss()) * gps.noise;
        let [x, y, z] = at.to_array().map(f64::from);
        let north = self.geo.north.to_radians();
        let ahead = x * north.cos() + y * north.sin() + off();
        let east = x * north.sin() - y * north.cos() + off();
        let lat = self.geo.lat + (ahead / EARTH).to_degrees();
        let across = EARTH * self.geo.lat.to_radians().cos().max(1e-6);
        let lon = self.geo.lon + (east / across).to_degrees();
        Some([lat, lon, self.geo.height + z + 1.5 * off()])
    }

    /// Which way the `i`th robot faces, as its compass tells it: degrees
    /// from north, clockwise, 0 to 360, with its noise. North is along the
    /// scene's y unless its `[geo]` says otherwise. None without one.
    pub fn compass_of(&self, i: usize) -> Option<f64> {
        let compass = self.bodies.get(i)?.devices.compass.as_ref()?;
        let (_, turn) = self.mount(i, None, [0.0; 3]);
        let ahead = turn * Vector::X;
        let heading = f64::from(ahead.y.atan2(ahead.x)).to_degrees();
        let tick = self.steps / COMPASS_EVERY;
        let mut noise = Noise::new(self.seed ^ ((i as u64) << 40) ^ tick.wrapping_mul(0x51ED));
        let read = self.geo.north - heading + f64::from(noise.gauss()) * compass.noise;
        Some(read.rem_euclid(360.0))
    }

    /// How high the `i`th robot is above the sea, as its barometer tells it,
    /// in metres, with its noise. None without one.
    pub fn barometer_of(&self, i: usize) -> Option<f64> {
        let barometer = self.bodies.get(i)?.devices.barometer.as_ref()?;
        let (at, _) = self.mount(i, None, [0.0; 3]);
        let tick = self.steps / COMPASS_EVERY;
        let mut noise = Noise::new(self.seed ^ ((i as u64) << 40) ^ tick.wrapping_mul(0xBA20));
        let off = f64::from(noise.gauss()) * barometer.noise;
        Some(self.geo.height + f64::from(at.z) + off)
    }

    /// Whether each touch sensor of the `i`th robot touches something now,
    /// the floor included, by its name: something is within its `radius`.
    /// The robot itself does not count; what its gripper holds does.
    pub fn touches_of(&self, i: usize) -> Vec<(String, bool)> {
        let Some(body) = self.bodies.get(i) else {
            return Vec::new();
        };
        (body.devices.touches.iter())
            .map(|t| (t.name.clone(), self.touches_now(i, t)))
            .collect()
    }

    /// Whether the touch sensor called `name` of the `i`th robot touches
    /// something now. None without one of that name.
    pub fn touching_of(&self, i: usize, name: &str) -> Option<bool> {
        let touches = &self.bodies.get(i)?.devices.touches;
        let touch = touches.iter().find(|t| t.name == name)?;
        Some(self.touches_now(i, touch))
    }

    fn touches_now(&self, i: usize, touch: &Touch) -> bool {
        let own = self.bodies[i].mark;
        let (at, _) = self.mount(i, touch.on.as_deref(), touch.position);
        let counts = |_: ColliderHandle, c: &Collider| c.user_data != own && c.user_data != FENCE;
        let query = self
            .world
            .query_pipeline_with_filter(QueryFilter::new().predicate(&counts));
        let ball = Ball::new(touch.radius as f32);
        let mut near = query.intersect_shape(Pose::from_translation(at), &ball);
        near.next().is_some()
    }

    /// What the force-torque sensor in the wrist of the `i`th robot's arm
    /// measures now: the force that pulls on the tool, x, y and z in
    /// newtons, and its torque about the tool point, in newton metres, both
    /// in the tool's frame. None without one.
    ///
    /// It is approximate: the weight of what the gripper holds, and what the
    /// arm's links near the tool push against in the last step. Nothing is
    /// measured of the arm's own weight, nor of how it speeds up.
    pub fn force_torque_of(&self, i: usize) -> Option<[f64; 6]> {
        let body = self.bodies.get(i)?;
        if !body.devices.force_torque {
            return None;
        }
        let arm = body.robot.arm()?;
        let tool = arm.tool(&self.world);
        let g = Vector::new(0.0, 0.0, -9.81);
        let (mut force, mut torque) = (Vector::ZERO, Vector::ZERO);
        let colliders = &self.world.colliders;
        let held = |c: &ColliderHandle| colliders.get(*c).is_some_and(|c| c.user_data == HELD);
        // What it holds hangs from the tool.
        for (_, b) in self.world.bodies.iter() {
            let near = b.translation().distance(tool.translation) < 1.0;
            if near && b.colliders().iter().any(&held) {
                let weight = g * b.mass();
                force += weight;
                torque += (b.translation() - tool.translation).cross(weight);
            }
        }
        // What the links near the tool push against.
        let dt = self.world.integration_parameters.dt.max(1e-6);
        let own = body.mark;
        for link in arm.bodies() {
            let b = &self.world.bodies[link];
            if b.translation().distance(tool.translation) > 0.25 {
                continue;
            }
            for &c in b.colliders() {
                for p in self.world.contact_pairs_with(c) {
                    let first = p.collider1 == c;
                    let other = if first { p.collider2 } else { p.collider1 };
                    let mark = self.world.colliders.get(other).map(|o| o.user_data);
                    if !p.has_any_active_contact() || mark == Some(own) || mark == Some(HELD) {
                        continue;
                    }
                    // The pair's impulse pushes its second collider.
                    let push = p.total_impulse() / dt;
                    let on_link = if first { -push } else { push };
                    force += on_link;
                    torque += (b.translation() - tool.translation).cross(on_link);
                }
            }
        }
        let back = tool.rotation.inverse();
        let [fx, fy, fz] = (back * force).to_array().map(f64::from);
        let [tx, ty, tz] = (back * torque).to_array().map(f64::from);
        Some([fx, fy, fz, tx, ty, tz])
    }
}

/// How a head turns what sits on it: `pan` degrees to the left, then `tilt`
/// degrees down.
fn turn(pan: f64, tilt: f64) -> Rotation {
    let pan = Rotation::from_rotation_z(pan.to_radians() as f32);
    pan * Rotation::from_rotation_y(tilt.to_radians() as f32)
}

/// What a radar sees of one thing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Echo {
    /// How far it is, in metres.
    pub range: f64,
    /// Which way it is, in degrees from where the radar looks: + to the left.
    pub bearing: f64,
    /// How fast it comes nearer, in m/s: below 0 while it goes away.
    pub closing: f64,
}

/// What a microphone hears.
#[derive(Clone, Debug, PartialEq)]
pub struct Heard {
    /// How loud it is, in decibels: every sound and the quiet room together.
    pub loudness: f64,
    /// Which way the loudest sound is, in degrees from the robot's front: +
    /// to the left. None when nothing is louder than the room.
    pub bearing: Option<f64>,
    /// What the loudest sound is, such as "alarm".
    pub kind: Option<String>,
}

/// The most echoes that a radar gives: the nearest.
const MOST_ECHOES: usize = 16;
/// How far off a radar's distances are, in metres.
const RADAR_NOISE: f32 = 0.05;
/// A sound this near to what is in the way is not muffled by it, in metres.
const SOUND_CLEAR: f32 = 0.1;

/// Where a beam of a radar hit: the body, how far, its bearing in degrees,
/// and how fast it comes nearer.
type Hit = (Option<RigidBodyHandle>, f32, f32, f32);

impl Simulation {
    /// What `radar` on the `i`th robot sees now: what stands and moves
    /// around, the nearest first, each thing once. Beams side by side that
    /// hit the same thing are one echo. The floor is not seen; rain, fog and
    /// smoke do not hide anything, and glass is seen.
    pub fn radar_of(&self, i: usize, radar: &robo_msgs::Radar) -> Vec<Echo> {
        let Some(body) = self.bodies.get(i) else {
            return Vec::new();
        };
        let (origin, turn) = self.mount(i, radar.on.as_deref(), radar.position);
        let turn = turn * Rotation::from_rotation_z(radar.yaw.to_radians() as f32);
        let sees = |h: ColliderHandle, c: &Collider| self.solid_for(i, h, c);
        let query = self
            .world
            .query_pipeline_with_filter(QueryFilter::new().predicate(&sees));
        let (base, _) = body.robot.base();
        let moving = self.world.bodies[base].linvel();
        let fov = radar.fov.clamp(1.0, 360.0);
        let step = radar.resolution.clamp(0.1, fov);
        // All the way around, the last beam would be the first again.
        let beams = if fov >= 360.0 {
            (fov / step).round()
        } else {
            (fov / step).floor() + 1.0
        };
        let beams = beams as usize;
        let range = radar.range as f32;
        let hits: Vec<Option<Hit>> = (0..beams)
            .map(|k| {
                let bearing = (-fov / 2.0 + k as f64 * step) as f32;
                let a = bearing.to_radians();
                let dir = turn * Vector::new(a.cos(), a.sin(), 0.0);
                let (h, far) = query.cast_ray(&Ray::new(origin, dir), range, true)?;
                let hit = self.world.colliders.get(h).and_then(Collider::parent);
                let closing = (moving - self.moving_at(hit)).dot(dir);
                Some((hit, far, bearing, closing))
            })
            .collect();
        // Beams in a row on the same body: the body, the nearest, the sum of
        // the bearings, how many, and how fast the nearest comes nearer.
        let mut groups: Vec<(Option<RigidBodyHandle>, f32, f32, f32, f32)> = Vec::new();
        let mut after_hit = false;
        for hit in hits {
            let Some((b, far, bearing, closing)) = hit else {
                after_hit = false;
                continue;
            };
            match groups.last_mut() {
                Some(g) if after_hit && b.is_some() && g.0 == b => {
                    if far < g.1 {
                        (g.1, g.4) = (far, closing);
                    }
                    g.2 += bearing;
                    g.3 += 1.0;
                }
                _ => groups.push((b, far, bearing, 1.0, closing)),
            }
            after_hit = true;
        }
        let tick = self.steps / COMPASS_EVERY;
        let mut noise = Noise::new(self.seed ^ ((i as u64) << 40) ^ tick.wrapping_mul(0xEC0));
        let mut echoes: Vec<Echo> = (groups.into_iter())
            .map(|(_, far, bearings, count, closing)| Echo {
                range: f64::from((far + noise.gauss() * RADAR_NOISE).max(0.0)),
                bearing: f64::from(bearings / count),
                closing: f64::from(closing),
            })
            .collect();
        echoes.sort_by(|a, b| a.range.total_cmp(&b.range));
        echoes.truncate(MOST_ECHOES);
        echoes
    }

    /// Whether radars and sounds of the `i`th robot meet the collider `h`:
    /// not the robot itself, nor the floor or the fences around it.
    fn solid_for(&self, i: usize, h: ColliderHandle, c: &Collider) -> bool {
        h != self.colors[0].0 && c.user_data != self.bodies[i].mark && c.user_data != FENCE
    }

    /// How fast `body` moves now: x, y and z, in m/s. People and other
    /// things that walk move as they walk. Nothing: still.
    fn moving_at(&self, body: Option<RigidBodyHandle>) -> Vector {
        let Some(body) = body else {
            return Vector::ZERO;
        };
        if let Some(w) = self.walkers.iter().find(|w| w.body() == body) {
            return w.velocity();
        }
        (self.world.bodies.get(body)).map_or(Vector::ZERO, |b| b.linvel())
    }

    /// What `sensor` on the `i`th robot reads now: how much of its gas is in
    /// the air there, in mg/m³ above what the air has anyway, from the
    /// scene's `[[gas]]` sources, with its noise. None without that robot.
    pub fn gas_of(&self, i: usize, sensor: &robo_msgs::GasSensor) -> Option<f64> {
        if i >= self.bodies.len() {
            return None;
        }
        let (at, _) = self.mount(i, sensor.on.as_deref(), sensor.position);
        let tick = self.steps / COMPASS_EVERY;
        let mut noise = Noise::new(self.seed ^ ((i as u64) << 40) ^ tick.wrapping_mul(0x6A5));
        let off = f64::from(noise.gauss()) * sensor.noise;
        Some((f64::from(self.air.gas_at(&sensor.kind, at)) + off).max(0.0))
    }

    /// What `microphone` on the `i`th robot hears now from the scene's
    /// `[[sound]]` sources: how loud it is, and which way the loudest sound
    /// is. Sounds behind walls and other things are muffled. None without
    /// that robot.
    pub fn hear_of(&self, i: usize, microphone: &robo_msgs::Microphone) -> Option<Heard> {
        if i >= self.bodies.len() {
            return None;
        }
        let (at, turn) = self.mount(i, microphone.on.as_deref(), microphone.position);
        let blocks = |h: ColliderHandle, c: &Collider| self.solid_for(i, h, c);
        let query = self
            .world
            .query_pipeline_with_filter(QueryFilter::new().predicate(&blocks));
        let hidden = |to: Vector| {
            let way = to - at;
            let far = way.length() - SOUND_CLEAR;
            let ray = Ray::new(at, way.normalize());
            far > 0.0 && query.cast_ray(&ray, far, true).is_some()
        };
        let (loudness, loudest) = self.air.hear_at(at, hidden);
        let tick = self.steps / COMPASS_EVERY;
        let mut noise = Noise::new(self.seed ^ ((i as u64) << 40) ^ tick.wrapping_mul(0x50D));
        let off = f64::from(noise.gauss()) * microphone.noise;
        let bearing = loudest.map(|(from, _)| {
            let seen = turn.inverse() * (from - at);
            f64::from(seen.y.atan2(seen.x)).to_degrees()
        });
        Some(Heard {
            loudness: f64::from(loudness) + off,
            bearing,
            kind: loudest.map(|(_, kind)| kind.to_owned()),
        })
    }
}
