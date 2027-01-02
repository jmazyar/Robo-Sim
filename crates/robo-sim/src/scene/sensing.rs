//! What gas sensors smell and microphones hear in a scene, and how a scene
//! changes a little each time the simulation starts again, for programs that
//! learn to cope with a world that is never quite the same.

use super::people::Walker;
use super::{Scene, Surface};
use crate::Noise;
use anyhow::ensure;
use rapier3d::prelude::*;
use serde::{Deserialize, Serialize};
use std::f32::consts::{PI, TAU};
use std::sync::atomic::{AtomicU64, Ordering};

/// Where a gas comes out, `[[gas]]` in a scene file, such as CO2 from a leak.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct GasSource {
    /// Where it comes out: x, y and z, in metres.
    pub at: [f32; 3],
    /// How much comes out, in milligrams a second.
    #[serde(default = "one")]
    pub rate: f32,
    /// Which gas, as gas sensors name it, such as "co2" or "methane".
    #[serde(default = "co2")]
    pub kind: String,
}

/// What makes a sound, `[[sound]]` in a scene file, such as an alarm.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SoundSource {
    /// Where it is: x, y and z, in metres.
    pub at: [f32; 3],
    /// How loud it is 1 m away, in decibels: 60 for talking, 85 for an alarm.
    #[serde(default = "alarm")]
    pub loudness: f32,
    /// What it is, such as "alarm" or "voice".
    #[serde(default = "sound")]
    pub kind: String,
}

/// How the scene changes each time the simulation starts again,
/// `[randomize]` in a scene file: so that what a program learns in it works
/// in other places too.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields, default)]
pub struct Randomize {
    /// Boxes, cylinders and 3D models with a colour of their own get a
    /// somewhat other colour.
    #[serde(skip_serializing_if = "is_false")]
    pub colours: bool,
    /// How much brighter or darker everything may look, from 0 to 1: 0 not
    /// at all, 1 from black to twice as bright.
    #[serde(skip_serializing_if = "is_zero")]
    pub light: f32,
    /// How far loose boxes and cylinders may move from where the file puts
    /// them, in metres.
    #[serde(skip_serializing_if = "is_zero")]
    pub positions: f32,
    /// With a seed, every start changes the scene the same way. Without
    /// one, each start changes it otherwise.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub seed: Option<u64>,
}

fn one() -> f32 {
    1.0
}

fn co2() -> String {
    "co2".into()
}

fn alarm() -> f32 {
    85.0
}

fn sound() -> String {
    "sound".into()
}

fn is_false(v: &bool) -> bool {
    !*v
}

fn is_zero(v: &f32) -> bool {
    *v == 0.0
}

/// How fast gas spreads by itself, in m²/s: as the air in a room stirs.
const SPREAD: f32 = 0.05;
/// Nearer to a source than this, in metres, gas and sound are as here.
const NEAR: f32 = 0.1;
/// How loud a quiet room is, in decibels.
const QUIET: f32 = 30.0;
/// How much quieter a sound is behind a wall or another thing, in decibels.
const MUFFLED: f32 = 15.0;

/// The scene's gases and sounds, and its wind, as the simulation keeps them.
#[derive(Default)]
pub(crate) struct Air {
    gases: Vec<GasSource>,
    sounds: Vec<SoundSource>,
    /// How the wind blows on the whole, along x and y, in m/s: its gusts
    /// come and go too fast to change where the gas goes.
    wind: [f32; 2],
}

impl Air {
    pub(crate) fn of(scene: &Scene) -> Self {
        let wind = scene.wind.map_or([0.0; 2], |w| {
            let (sin, cos) = w.direction.to_radians().sin_cos();
            [w.speed * cos, w.speed * sin]
        });
        Self {
            gases: scene.gases.clone(),
            sounds: scene.sounds.clone(),
            wind,
        }
    }

    /// How much of the gas `kind` is at `at`, in mg/m³: the steady plume of
    /// each source of it, which the wind carries along, and which the floor
    /// sends back up.
    pub(crate) fn gas_at(&self, kind: &str, at: Vector) -> f32 {
        let wind = Vector::new(self.wind[0], self.wind[1], 0.0);
        let same = |g: &&GasSource| g.kind.trim().eq_ignore_ascii_case(kind.trim());
        (self.gases.iter().filter(same))
            .map(|g| {
                let from = Vector::from(g.at);
                let below = Vector::new(from.x, from.y, -from.z);
                plume(g.rate, at - from, wind) + plume(g.rate, at - below, wind)
            })
            .sum()
    }

    /// What a microphone at `at` hears: how loud it is there, in decibels,
    /// all sounds and the quiet room together, and where the loudest sound
    /// is, and what it is. `hidden`: whether something stands between the
    /// microphone and a point, which muffles a sound from there.
    pub(crate) fn hear_at(
        &self,
        at: Vector,
        hidden: impl Fn(Vector) -> bool,
    ) -> (f32, Option<(Vector, &str)>) {
        let mut power = 10f32.powf(QUIET / 10.0);
        let mut loudest: Option<(f32, Vector, &str)> = None;
        for s in &self.sounds {
            let from = Vector::from(s.at);
            let r = (from - at).length().max(NEAR);
            let muffled = if hidden(from) { MUFFLED } else { 0.0 };
            let level = s.loudness - 20.0 * r.log10() - muffled;
            power += 10f32.powf(level / 10.0);
            if loudest.is_none_or(|(l, ..)| level > l) {
                loudest = Some((level, from, s.kind.as_str()));
            }
        }
        let heard = loudest.filter(|(level, ..)| *level > QUIET);
        (10.0 * power.log10(), heard.map(|(_, at, kind)| (at, kind)))
    }
}

/// How much gas there is `d` away from a source of `rate` mg/s, in mg/m³,
/// once it has spread for long: the steady answer for a point that gives
/// off gas into air that moves with `wind`. Without wind it thins out as
/// 1 / distance all around; with it, it goes downwind in a plume.
fn plume(rate: f32, d: Vector, wind: Vector) -> f32 {
    let r = d.length().max(NEAR);
    let against = wind.length() * r - wind.dot(d);
    rate / (4.0 * PI * SPREAD * r) * (-against / (2.0 * SPREAD)).exp()
}

impl Walker {
    /// The body that walks.
    pub(crate) fn body(&self) -> RigidBodyHandle {
        self.body
    }

    /// How fast it walks now: x, y and z, in m/s.
    pub(crate) fn velocity(&self) -> Vector {
        self.forward().map_or(Vector::ZERO, |way| way * self.speed)
    }

    /// Puts it `walked` metres along its way, a person facing `yaw`, at
    /// once: as `step` would have, without its turning slowly.
    fn put_at(&mut self, world: &mut PhysicsWorld, walked: f32, yaw: f32) {
        self.walked = walked;
        let body = &mut world.bodies[self.body];
        // Other things that walk do not turn.
        let turn = match self.limbs.is_empty() {
            true => *body.rotation(),
            false => {
                self.yaw = yaw;
                Rotation::from_rotation_z(yaw)
            }
        };
        let pose = Pose::from_parts(self.at(), turn);
        body.set_position(pose, true);
        body.set_next_kinematic_position(pose);
        let phase = (walked / self.stride * TAU).sin();
        for &(id, limb) in &self.limbs {
            world.colliders[id].set_position_wrt_parent(limb.pose(phase));
        }
    }
}

impl crate::Simulation {
    /// Where the scene's gases come out, `[[gas]]`: to show them.
    pub fn gas_sources(&self) -> &[GasSource] {
        &self.air.gases
    }

    /// What makes the scene's sounds, `[[sound]]`, and where: to show them.
    pub fn sound_sources(&self) -> &[SoundSource] {
        &self.air.sounds
    }

    /// How far each of the scene's people, and other things that walk, has
    /// walked, and which way each faces, in rad: to put them there again
    /// with `put_walkers`, as a recorded run does.
    pub fn walked(&self) -> Vec<[f32; 2]> {
        self.walkers.iter().map(|w| [w.walked, w.yaw]).collect()
    }

    /// Puts the scene's people, and other things that walk, where `walked`
    /// had them, at once: to see a moment of a recorded run again. The
    /// world takes one short step without the robots' motors, so that
    /// cameras and scanners see them, and robots that `mirror_of` put
    /// somewhere, there. Do not mix with `step`.
    pub fn put_walkers(&mut self, walked: &[[f32; 2]]) {
        for (w, &[along, yaw]) in self.walkers.iter_mut().zip(walked) {
            w.put_at(&mut self.world, along, yaw);
        }
        self.world
            .bodies
            .propagate_modified_body_positions_to_colliders(&mut self.world.colliders);
        self.world.step();
        self.moves += 1;
    }

    /// Where each of the scene's things that move without walking is now,
    /// such as boxes that robots push, and doors: in the same order in every
    /// simulation of the same scene, to put them there again with
    /// `put_loose`, as a recorded run does. People and other things that
    /// walk are in `walked`.
    pub fn loose_poses(&self) -> Vec<([f32; 3], [f32; 4])> {
        let bodies = &self.world.bodies;
        let pose = |b: RigidBodyHandle| crate::pair(*bodies[b].position());
        self.loose_bodies().map(pose).collect()
    }

    /// Puts the scene's things that move without walking where `poses` has
    /// them, by their order in `loose_poses`, at once: those without a pose
    /// stay. To see a moment of a recorded run again: `put_walkers` then
    /// takes the short step that cameras and scanners need.
    pub fn put_loose(&mut self, poses: &[Option<([f32; 3], [f32; 4])>]) {
        if poses.iter().all(Option::is_none) {
            return;
        }
        let handles: Vec<RigidBodyHandle> = self.loose_bodies().collect();
        for (&b, pose) in handles.iter().zip(poses) {
            let Some((at, q)) = *pose else {
                continue;
            };
            if !at.iter().all(|v| v.is_finite()) {
                continue;
            }
            // A broken recording's turn, such as all zeros, turns nothing.
            let raw = Rotation::from_xyzw(q[0], q[1], q[2], q[3]);
            let turn = match raw.length_squared() > 0.5 {
                true => raw.normalize(),
                false => Rotation::IDENTITY,
            };
            let pose = Pose::from_parts(Vector::from(at), turn);
            let body = &mut self.world.bodies[b];
            body.set_position(pose, true);
            body.set_linvel(Vector::ZERO, true);
            body.set_angvel(Vector::ZERO, true);
            if body.is_kinematic() {
                body.set_next_kinematic_position(pose);
            }
        }
        self.world
            .bodies
            .propagate_modified_body_positions_to_colliders(&mut self.world.colliders);
        self.moves += 1;
    }

    /// The bodies of the scene's things that move without walking, each
    /// once, in the order of `moving_visuals`.
    fn loose_bodies(&self) -> impl Iterator<Item = RigidBodyHandle> + '_ {
        let colliders = &self.world.colliders;
        // Moved into the closures: the iterator outlives this call.
        let walks = move |b: &RigidBodyHandle| self.walkers.iter().any(|w| w.body == *b);
        // A body's shapes come one after another.
        let mut last = None;
        (self.moving.iter())
            .take_while(move |&&k| k < self.scenery)
            .filter_map(move |&k| colliders[self.colors[k].0].parent())
            .filter(move |b| last.replace(*b) != Some(*b))
            .filter(move |b| !walks(b))
    }
}

/// Whether a box or cylinder is loose: it has a mass, and does not walk.
fn loose(mass: Option<f32>, walks: Option<[f32; 2]>) -> bool {
    mass.is_some() && walks.is_none()
}

/// Counts the starts without a seed, so that two at the same moment differ.
static STARTS: AtomicU64 = AtomicU64::new(0);

/// A seed that differs in every start.
fn fresh_seed() -> u64 {
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH);
    let nanos = now.map_or(0, |d| d.as_nanos() as u64);
    nanos
        ^ STARTS
            .fetch_add(1, Ordering::Relaxed)
            .wrapping_mul(0x9E37_79B9_7F4A_7C15)
}

impl Scene {
    /// The scene as a new start of the simulation has it: changed as its
    /// `[randomize]` says, with the seed used. None without `[randomize]`:
    /// it stays as it is.
    pub(crate) fn varied(&self) -> Option<(Scene, u64)> {
        let r = self.randomize?;
        let seed = r.seed.unwrap_or_else(fresh_seed);
        Some((self.randomized(seed), seed))
    }

    /// How much brighter than usual cameras see the scene as its
    /// `[randomize]` light says, the same for the same `seed`: 1 as usual,
    /// 0 black, 2 twice as bright. 1 without `[randomize]`.
    pub fn brightness_for(&self, seed: u64) -> f32 {
        let Some(r) = self.randomize else {
            return 1.0;
        };
        let mut random = Noise::new(seed ^ 0x5EED_5CE7_E000_0002);
        let light = r.light.clamp(0.0, 1.0);
        (1.0 + light * (2.0 * random.uniform() - 1.0)).max(0.0)
    }

    /// The scene changed as its `[randomize]` says, the same way for the same
    /// `seed`: loose boxes and cylinders moved a little, and other colours.
    /// How bright it looks is `brightness_for`, which cameras apply to
    /// everything they see. Without `[randomize]`, the same scene.
    pub fn randomized(&self, seed: u64) -> Scene {
        let mut scene = self.clone();
        let Some(r) = self.randomize else {
            return scene;
        };
        let mut random = Noise::new(seed ^ 0x5EED_5CE7_E000_0001);
        let mut spread = |most: f32| most * (2.0 * random.uniform() - 1.0);
        let [hx, hy] = scene.floor.map(|f| f / 2.0);
        let positions = r.positions.max(0.0);
        if positions > 0.0 {
            let mut nudge = |pos: &mut [f32; 3]| {
                pos[0] = (pos[0] + spread(positions)).clamp(-hx, hx);
                pos[1] = (pos[1] + spread(positions)).clamp(-hy, hy);
            };
            for b in (scene.boxes.iter_mut()).filter(|b| loose(b.mass, b.walk_to)) {
                nudge(&mut b.pos);
            }
            for c in (scene.cylinders.iter_mut()).filter(|c| loose(c.mass, c.walk_to)) {
                nudge(&mut c.pos);
            }
        }
        // Glass and dark things keep the colour of their surface.
        let paints = |colour: Option<[f32; 3]>, surface: Surface| match surface {
            Surface::Plain => Some(colour.unwrap_or(surface.color())),
            _ => None,
        };
        let mut recolour = |colour: [f32; 3]| colour.map(|c| (c + spread(0.3)).clamp(0.05, 0.95));
        if r.colours {
            for b in &mut scene.boxes {
                b.color = paints(b.color, b.surface).map(&mut recolour).or(b.color);
            }
            for c in &mut scene.cylinders {
                c.color = paints(c.color, c.surface).map(&mut recolour).or(c.color);
            }
            // A 3D model without a colour of its own keeps those of its file.
            for m in &mut scene.meshes {
                let own = m.color.filter(|_| m.surface == Surface::Plain);
                m.color = own.map(&mut recolour).or(m.color);
            }
        }
        scene
    }

    /// Whether the gases, sounds and `[randomize]` make sense.
    pub(super) fn check_sensing(&self) -> anyhow::Result<()> {
        let kind_ok = |kind: &str| {
            let kind = kind.trim();
            !kind.is_empty() && kind.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
        };
        for (i, g) in self.gases.iter().enumerate() {
            let what = format!("gas {}", i + 1);
            super::numbers(&what, "at", &g.at)?;
            ensure!(
                g.rate.is_finite() && g.rate >= 0.0,
                "{what}: rate must be 0 or more, not {}",
                g.rate
            );
            ensure!(
                kind_ok(&g.kind),
                "{what}: kind must be a word such as co2, not '{}'",
                g.kind
            );
        }
        for (i, s) in self.sounds.iter().enumerate() {
            let what = format!("sound {}", i + 1);
            super::numbers(&what, "at", &s.at)?;
            ensure!(
                s.loudness.is_finite() && (0.0..=200.0).contains(&s.loudness),
                "{what}: loudness must be from 0 to 200 dB, not {}",
                s.loudness
            );
            ensure!(
                kind_ok(&s.kind),
                "{what}: kind must be a word such as alarm, not '{}'",
                s.kind
            );
        }
        if let Some(r) = &self.randomize {
            ensure!(
                (0.0..=1.0).contains(&r.light),
                "randomize: light must be from 0 to 1, not {}",
                r.light
            );
            ensure!(
                (0.0..=10.0).contains(&r.positions),
                "randomize: positions must be from 0 to 10 m, not {}",
                r.positions
            );
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use crate::{Scene, Simulation};
    use robo_msgs::RobotConfig;

    /// A box that can be pushed is put again where a run had it; fixed
    /// boxes and those that walk are not among them.
    #[test]
    fn things_that_can_be_pushed_are_put_back() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = "name = \"Yard\"\nfloor = [20.0, 20.0]\n\
                     [[box]]\npos = [-2.0, 3.0, 0.25]\nsize = [0.5, 0.5, 0.5]\n\
                     [[box]]\npos = [2.0, 3.0, 0.25]\nsize = [0.5, 0.5, 0.5]\nmass = 5.0\n\
                     [[box]]\npos = [0.0, -3.0, 0.25]\nsize = [0.5, 0.5, 0.5]\n\
                     walk_to = [2.0, -3.0]\n";
        let scene = Scene::parse(scene).unwrap();
        let mut sim = Simulation::new(&cfg, &scene).unwrap();
        let poses = sim.loose_poses();
        assert_eq!(poses.len(), 1, "only the box with a mass");
        let (at, _) = poses[0];
        assert!(
            (at[0] - 2.0).abs() < 0.01 && (at[1] - 3.0).abs() < 0.01,
            "{at:?}"
        );
        let turned = [0.0, 0.0, 0.5_f32.sin(), 0.5_f32.cos()];
        sim.put_loose(&[Some(([4.0, 5.0, 0.25], turned))]);
        let walked = sim.walked();
        sim.put_walkers(&walked);
        let (at, q) = sim.loose_poses()[0];
        assert!(
            (at[0] - 4.0).abs() < 0.02 && (at[1] - 5.0).abs() < 0.02,
            "{at:?}"
        );
        assert!((q[2] - turned[2]).abs() < 0.01, "{q:?}");
        // Nothing to put: it stays.
        sim.put_loose(&[None]);
        assert!((sim.loose_poses()[0].0[0] - 4.0).abs() < 0.02);
    }
}
