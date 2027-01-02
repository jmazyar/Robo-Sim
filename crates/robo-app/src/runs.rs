//! Runs: what the robot did, kept to look at again. A run is recorded ten
//! times a second, saved in the runs folder of the data folder, and played
//! back on a timeline. A ghost, a see-through copy of the robot, shows it in
//! the 3D view, also beside the live robot to compare two tries.
//!
//! A run keeps what the robot was told too: a run of a real robot can be
//! tried again in the simulation, beside its ghost. A run that went wrong
//! can be looked through for why, and a run in which it was driven at set
//! speeds, by hand or by a program, shows how the real robot answers, to
//! make the simulation answer the same.

mod calibrate;
mod dataset;
mod diagnose;
mod replay;
mod told;

pub(crate) use dataset::{Robots, export_saved};

use crate::files::{locked, write_atomic};
use crate::library::Graphics;
use crate::lighter::simplify;
use crate::navigation::Navigation;
use crate::panel::Files;
use crate::programs::{Chats, Programs};
use crate::session::Session;
use crate::theme::{orange, red};
use crate::view::{MOST_TRIANGLES, mesh, to_bevy};
use crate::{Options, Show};
use bevy::light::NotShadowCaster;
use bevy::prelude::*;
use bevy_egui::egui;
use calibrate::{Estimate, Match};
use diagnose::Reason;
use egui::{Color32, RichText, Stroke};
use robo_brain::State;
use robo_msgs::{Motors, Twist};
use robo_sim::scene::MAIN;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f32::consts::FRAC_PI_2;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Instant, SystemTime};
use told::{Listener, Seen, Senders, Sent, Told};

/// Seconds between two frames of a run.
const EVERY: f64 = 0.1;
/// Seconds that the robot rests before a run that started by itself ends.
const REST: f64 = 3.0;
/// How fast a run can play.
const SPEEDS: [f64; 4] = [0.5, 1.0, 2.0, 4.0];
/// Where the runs are kept, in the data folder.
const FOLDER: &str = "runs";
/// Letters that file names cannot have.
const NOT_IN_NAMES: &str = "\\/:*?\"<>|";

/// The ghost: pale and see-through.
const GHOST_PAINT: Color = Color::srgba(0.7, 0.85, 1.0, 0.3);
/// The ghost's path and its goal.
const PATH: Color = Color::srgba(0.7, 0.85, 1.0, 0.6);
/// The ghost of a shape of another robot is a box this wide, in metres.
const BOX: f32 = 0.08;

const RECORD: &str = "Keeps what the robot does from now on, ten times a second, to play it \
                      back and to compare other runs with it";
const IN_STEP_NOW: &str = "It keeps in step with the live robot: untick that first.";
const USED: &str = "The simulation uses these already.";
const EVERY_RUN: &str = "Starts recording by itself when the robot is sent somewhere or a \
                         program starts, and stops a few seconds after the robot rests. Also \
                         in File > Settings > Recording";
const OPEN: &str = "Show this run on the timeline";
const GHOST: &str = "A see-through copy of the robot as it was then, and the way it went, in \
                     the 3D view";
const IN_STEP: &str = "The ghost is as many seconds into its run as the live robot is into \
                       its own, to compare the two side by side";
const BOXES: &str = "This run was recorded with another robot shape: the ghost is drawn as \
                     boxes.";
const NOT_HERE: &str = "which is not in this scene: the ghost is drawn as boxes.";
const GO_TO: &str = "Go to this moment";
/// How a change of the goal starts in a run's events.
const GOAL: &str = "Goal: ";
/// How a failed step starts in a run's events.
const FAILED: &str = "Step failed: ";
/// How the reason starts, in a run's events, why the robot found no way.
const BLOCKED: &str = "Blocked: ";
const SILENT_NOW: &str = "Nothing heard from the robot.";
const HEARD_AGAIN: &str = "The robot is heard again.";
/// Seconds without a word from a real robot until it counts as silent.
const SILENT: f64 = 2.0;
const TRY: &str = "The simulated robot starts where the real one started, in the scene that \
                   is open, and is told the same as it was, at the same times. The real run \
                   is its ghost, to see where the two differ, and the try is saved as a new \
                   run. To try it in another scene, open that scene first.";
const WHY: &str = "Looks through the recording for what explains it, such as standing still, \
                   a lost connection or touching something. Click a time to go there.";
const MEASURE: &str = "From the moments that the robot was driven at set speeds: how long it \
                       took to answer, how quickly it sped up, and whether it went farther or \
                       turned more than it was told.";
const USE: &str = "Writes these numbers into the chosen robot's file, under [motors], and \
                   starts the simulation again, so that the simulated robot answers the same. \
                   Robots → Faults still work on top of them.";
const SIMULATED_RUN: &str = "This is a run of the simulation: a run of a real robot shows how \
                             that robot answers.";
const DRIVEN: &str = "Driving by hand and by a program both count: the drive pad, the arrow \
                      keys, a button, a Python program, the AI or a chat app. Goals and routes \
                      are not measured.";
const MATCHED: &str = "Saved in the robot's file. The simulation started again, and every \
                       robot that uses this file answers as measured now.";
const MATCHED_REAL: &str = "Saved in the robot's file. The real robot goes on as it is: the \
                            simulated robot answers as measured when you switch back to the \
                            simulation.";
const RESTARTED: &str = "Recording ended, as the run started again.";
/// A run reached the longest recording: see [`too_long`].
const TOO_LONG: &str = "Recording ended, as it reached the longest recording.";
const GONE: &str = "Recording ended, as the robot left the scene.";
const REPLAY: &str = "Plays the route's last run again: a see-through ghost of the robot shows \
                      it in the 3D view, and the marks on the timeline are the route's steps";

pub struct RunsPlugin;

impl Plugin for RunsPlugin {
    fn build(&self, app: &mut App) {
        // In step with the robot's own shapes. A try tells the robot what to
        // do before it is recorded.
        let systems = (replay::try_again, record, play, draw_ghost).chain();
        app.init_resource::<Runs>()
            .add_systems(Update, systems.after(crate::view::move_shapes));
    }
}

/// Where a shape is: its position, and its rotation as x, y, z and w. z is
/// up.
pub type ShapePose = ([f32; 3], [f32; 4]);

/// A shape's pose against the robot's first shape, kept small: the shape's
/// number, its position in steps of [`STEP`] metres, and its rotation in
/// steps of 1/32767.
pub type Part = (u16, [i16; 3], [i16; 4]);

/// Metres in a step of a part's position: parts up to 6.5 m from the
/// robot's first shape are kept small.
const STEP: f32 = 0.0002;
/// Every this many frames, a frame has all parts, so that a moment is found
/// without going far back.
const KEY: usize = 50;
/// A thing that can be pushed is kept again in a frame once it moved this
/// many metres since it was last kept,
const LOOSE_MOVED: f32 = 0.005;
/// or turned about half a degree: the cosine of half that turn.
const LOOSE_TURNED: f32 = 0.99999;

/// A recorded run.
#[derive(Serialize, Deserialize)]
pub struct Tape {
    /// The robot's name, and the scene's.
    pub robot: String,
    pub scene: String,
    /// Which robot of the scene it is of, by its name there: "main" is the
    /// first. Runs saved before scenes had several robots have none, and
    /// are of the first.
    #[serde(default)]
    pub which: String,
    /// When it was recorded, in local time.
    pub started: String,
    /// Seconds between two frames.
    pub every: f64,
    /// How many shapes the robot has: each frame has a pose for each.
    pub shapes: usize,
    /// Whether the robot is an arm: then `Frame::at` is its tool point.
    pub arm: bool,
    /// The names of the values, as in the Graphs window, and of the joints.
    pub names: Vec<String>,
    pub joints: Vec<String>,
    /// When the goal changed or a step failed, and what happened.
    pub events: Vec<(f64, String)>,
    pub frames: Vec<Frame>,
    /// It was recorded with a real robot.
    #[serde(default)]
    pub real: bool,
    /// Whether what the robot was told is kept, in `told`: runs recorded
    /// before it was have none.
    #[serde(default)]
    pub keeps_told: bool,
    /// What the robot was told, and when.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub told: Vec<(f64, Told)>,
    /// The name of the run of a real robot that this run tried again in the
    /// simulation, if it did.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub tried: String,
    /// It is the run of a route: its events mark the route's steps.
    #[serde(default, skip_serializing_if = "is_false")]
    pub route: bool,
    /// The scene's other robots, by their names there, as they were when
    /// the run started: each frame's `others` has where they were.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub others: Vec<String>,
}

/// The robot at one moment of a run.
#[derive(Clone, Default, Serialize, Deserialize)]
pub struct Frame {
    /// Seconds since the run started.
    pub t: f64,
    /// Where the robot is, or an arm's tool point: x, y and z.
    pub at: [f32; 3],
    /// The way the robot faces, in radians.
    pub heading: f32,
    /// Where each of the robot's shapes is. Runs recorded before `parts`
    /// was have it in every frame; newer ones only where a part is too far
    /// from the first shape to be kept small.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub poses: Vec<ShapePose>,
    /// Where the robot's first shape is, if it moved since the frame before
    /// or the frame is a key frame.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub base: Option<ShapePose>,
    /// The other shapes against the first: those that moved against it
    /// since the frame before, or all of them in a key frame.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub parts: Vec<Part>,
    /// It has the first shape and all parts.
    #[serde(default, skip_serializing_if = "is_false")]
    pub key: bool,
    pub joints: Vec<f32>,
    pub goal: Option<[f32; 3]>,
    /// One for each name; none where there was no value.
    pub values: Vec<Option<f32>>,
    /// How fast its wheels or feet said that it went: ahead and sideways in
    /// m/s, and turning in rad/s.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub moved: Option<[f32; 3]>,
    /// What its brain did.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub doing: Option<Doing>,
    /// It touched something: only the simulation knows.
    #[serde(default, skip_serializing_if = "is_false")]
    pub touching: bool,
    /// Nothing was heard from the real robot for a while.
    #[serde(default, skip_serializing_if = "is_false")]
    pub silent: bool,
    /// How far its own idea of where it stood was off, in metres: only the
    /// simulation knows.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub off: Option<f32>,
    /// How far each of the scene's people, and other things that walk, had
    /// walked, and which way each faced, to put them there again for a
    /// dataset: only the simulation knows.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub walked: Vec<[f32; 2]>,
    /// Where the robots of `Tape::others` were: x, y, z and heading. None
    /// once one of them left.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub others: Vec<[f32; 4]>,
    /// Where the scene's things that move without walking were, such as
    /// boxes that the robot pushed: each one's number, in the order of
    /// `Simulation::loose_poses`, and its pose. The first frame has all of
    /// them, the others only those that moved since they were last kept, to
    /// put them there again for a dataset. Only the simulation knows.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub loose: Vec<(u16, ShapePose)>,
}

fn is_false(value: &bool) -> bool {
    !*value
}

/// What the robot's brain did, as a run keeps it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Doing {
    Moving,
    Reached,
    /// It found no safe way to its goal.
    Blocked,
    /// It looked for where it stands on its map.
    Locating,
    /// It had no fresh sensor data.
    Blind,
}

impl Doing {
    fn of(state: State) -> Option<Self> {
        match state {
            State::Idle => None,
            State::Moving => Some(Doing::Moving),
            State::Reached => Some(Doing::Reached),
            State::Blocked => Some(Doing::Blocked),
            State::Locating => Some(Doing::Locating),
            State::NoSensors => Some(Doing::Blind),
        }
    }
}

impl Tape {
    /// A run without frames yet, which starts now.
    pub fn new(robot: &str, scene: &str, shapes: usize, arm: bool) -> Self {
        Self {
            robot: robot.to_owned(),
            scene: scene.to_owned(),
            which: MAIN.to_owned(),
            started: chrono::Local::now().format("%Y-%m-%d %H:%M").to_string(),
            every: EVERY,
            shapes,
            arm,
            names: Vec::new(),
            joints: Vec::new(),
            events: Vec::new(),
            frames: Vec::new(),
            real: false,
            keeps_told: false,
            told: Vec::new(),
            tried: String::new(),
            route: false,
            others: Vec::new(),
        }
    }

    /// The name in the scene of the robot that it is of.
    pub fn robot_name(&self) -> &str {
        match self.which.as_str() {
            "" => MAIN,
            name => name,
        }
    }

    /// Seconds from the first frame to the last.
    pub fn length(&self) -> f64 {
        self.frames.last().map_or(0.0, |f| f.t)
    }

    /// The frames on either side of `t`, and how far `t` is from the first
    /// to the second, from 0 to 1. Before the first frame it is the first,
    /// and after the last the last. None without frames.
    fn span(&self, t: f64) -> Option<(usize, usize, f32)> {
        let last = self.frames.len().checked_sub(1)?;
        let after = self.frames.partition_point(|f| f.t <= t);
        if after == 0 {
            return Some((0, 0, 0.0));
        }
        if after > last {
            return Some((last, last, 0.0));
        }
        let (a, b) = (&self.frames[after - 1], &self.frames[after]);
        let share = (t - a.t) / (b.t - a.t).max(1e-9);
        Some((after - 1, after, share.clamp(0.0, 1.0) as f32))
    }

    /// The frame nearest to `t`.
    pub fn nearest(&self, t: f64) -> Option<&Frame> {
        let (a, b, share) = self.span(t)?;
        let i = if share < 0.5 { a } else { b };
        self.frames.get(i)
    }

    /// Where the robot's shapes are at `t`, between two frames, into `out`,
    /// which is kept for the next time. False without frames.
    pub fn poses_at(&self, t: f64, out: &mut Vec<ShapePose>) -> bool {
        let Some((a, b, share)) = self.span(t) else {
            return false;
        };
        out.clear();
        self.shapes_into(a, out);
        if a == b || share <= 0.0 {
            return true;
        }
        // The second frame's after the first's, in the same list, so as not
        // to allocate every frame.
        let n = out.len();
        self.shapes_into(b, out);
        let both = n.min(out.len() - n);
        let (first, second) = out.split_at_mut(n);
        for (a, b) in first.iter_mut().zip(second.iter()) {
            *a = between(*a, *b, share);
        }
        out.truncate(both);
        true
    }

    /// Adds where the robot's shapes are in the `f`th frame to `out`: from
    /// the key frame before it on, part by part. Nothing when no frame says.
    fn shapes_into(&self, f: usize, out: &mut Vec<ShapePose>) {
        let frames = &self.frames[..=f];
        let Some(from) = frames.iter().rposition(|x| x.key || !x.poses.is_empty()) else {
            return;
        };
        if !frames[from].poses.is_empty() {
            // A frame after one with every pose is a key frame.
            out.extend_from_slice(&frames[from].poses);
            return;
        }
        let start = out.len();
        let still = ([0.0; 3], [0.0, 0.0, 0.0, 1.0]);
        out.resize(start + self.shapes, still);
        let mut base = None;
        for frame in &frames[from..] {
            base = frame.base.or(base);
            for &(k, p, q) in &frame.parts {
                if let Some(pose) = out.get_mut(start + usize::from(k)) {
                    *pose = unpack(p, q);
                }
            }
        }
        let Some(base) = base else {
            out.truncate(start);
            return;
        };
        for pose in &mut out[start..] {
            *pose = compose(base, *pose);
        }
    }
}

/// Keeps the poses of a run's frames small, as they are recorded: each part
/// against the robot's first shape, only when it moved, and all of them in
/// every [`KEY`]th frame.
#[derive(Default)]
struct Packer {
    /// The first shape and the parts in the frame before, if it was packed.
    base: Option<ShapePose>,
    parts: Vec<([i16; 3], [i16; 4])>,
    /// Frames since the last key frame.
    since_key: usize,
}

impl Packer {
    /// Moves `frame`'s poses into its `base` and `parts`. A frame whose
    /// parts are too far from its first shape keeps its poses.
    fn pack(&mut self, frame: &mut Frame) {
        let Some(&first) = frame.poses.first() else {
            return;
        };
        let packed: Option<Vec<_>> = (frame.poses[1..].iter())
            .map(|pose| pack(relative(first, *pose)))
            .collect();
        let Some(packed) = packed else {
            // The next frame that can be packed is a key frame.
            self.base = None;
            return;
        };
        let key = self.base.is_none() || self.since_key == 0 || self.parts.len() != packed.len();
        frame.key = key;
        frame.base = (key || self.base != Some(first)).then_some(first);
        frame.parts = (packed.iter().enumerate())
            .filter(|(k, part)| key || self.parts[*k] != **part)
            .map(|(k, (p, q))| ((k + 1) as u16, *p, *q))
            .collect();
        frame.poses = Vec::new();
        self.base = Some(first);
        self.parts = packed;
        self.since_key = (self.since_key + 1) % KEY;
    }
}

/// Keeps of `now`, where each of the scene's things that can be pushed is,
/// only those that moved since `kept` had them, and notes them in `kept`.
/// All of them when there is a different count of them than before.
fn keep_moved(kept: &mut Vec<ShapePose>, now: &mut Vec<(u16, ShapePose)>) {
    if kept.len() != now.len() {
        kept.clear();
    }
    now.retain(|&(k, pose)| match kept.get_mut(usize::from(k)) {
        Some(old) if !apart(*old, pose) => false,
        Some(old) => {
            *old = pose;
            true
        }
        None => {
            kept.push(pose);
            true
        }
    });
}

/// Whether `b` is noticeably elsewhere than `a`: see [`LOOSE_MOVED`].
fn apart(a: ShapePose, b: ShapePose) -> bool {
    let far = Vec3::from(a.0).distance(Vec3::from(b.0)) > LOOSE_MOVED;
    let same_turn = Quat::from_array(a.1).dot(Quat::from_array(b.1)).abs();
    far || same_turn < LOOSE_TURNED
}

/// `pose` against `base`.
fn relative(base: ShapePose, pose: ShapePose) -> ShapePose {
    let back = Quat::from_array(base.1).conjugate();
    let at = back * (Vec3::from(pose.0) - Vec3::from(base.0));
    (at.to_array(), (back * Quat::from_array(pose.1)).to_array())
}

/// `pose`, which is against `base`, in the world.
fn compose(base: ShapePose, pose: ShapePose) -> ShapePose {
    let turn = Quat::from_array(base.1);
    let at = Vec3::from(base.0) + turn * Vec3::from(pose.0);
    (at.to_array(), (turn * Quat::from_array(pose.1)).to_array())
}

/// A part's pose in steps, or None when it is too far to be kept so.
fn pack((p, q): ShapePose) -> Option<([i16; 3], [i16; 4])> {
    let most = f32::from(i16::MAX);
    let step = |v: f32| {
        let n = (v / STEP).round();
        (n.abs() <= most).then_some(n as i16)
    };
    let at = [step(p[0])?, step(p[1])?, step(p[2])?];
    Some((at, q.map(|v| (v.clamp(-1.0, 1.0) * most).round() as i16)))
}

/// A part's pose from its steps.
fn unpack(p: [i16; 3], q: [i16; 4]) -> ShapePose {
    let most = f32::from(i16::MAX);
    let turn = Vec4::from_array(q.map(|v| f32::from(v) / most));
    let turn = turn.try_normalize().unwrap_or(Vec4::W);
    (p.map(|v| f32::from(v) * STEP), turn.to_array())
}

/// Part of the way from pose `a` to pose `b`: `share` 0 is `a`, and 1 is
/// `b`. The rotation takes the shorter way, and stays a rotation.
fn between(a: ShapePose, b: ShapePose, share: f32) -> ShapePose {
    if share <= 0.0 {
        return a;
    }
    if share >= 1.0 {
        return b;
    }
    let (from, to) = (Vec3::from(a.0), Vec3::from(b.0));
    let (qa, mut qb) = (Vec4::from(a.1), Vec4::from(b.1));
    if qa.dot(qb) < 0.0 {
        qb = -qb;
    }
    let q = qa.lerp(qb, share);
    let length = q.length();
    let q = if length > 1e-6 { q / length } else { Vec4::W };
    (from.lerp(to, share).to_array(), q.to_array())
}

/// A run that is being recorded.
struct Recorder {
    /// The session that it is of.
    generation: u32,
    /// On the live clock: when it started, and its last frame.
    start: f64,
    last: Option<f64>,
    /// It started by itself, and ends when the robot rested a while: since
    /// when, on the live clock.
    auto: bool,
    rested: Option<f64>,
    /// The goal and the count of failed steps when last seen, to note when
    /// they change.
    goal: Option<[f32; 3]>,
    failures: u32,
    /// Why the robot found no way, when last noted, and whether it was
    /// silent.
    blocked: Option<String>,
    silent: bool,
    /// Finds out what the robot is told, and which goals a program, the AI
    /// or a chat app sent it.
    listener: Listener,
    senders: Senders,
    /// Until the first frame: goals sent before the run are kept only when
    /// the robot is busy with them.
    fresh: bool,
    /// The last goal that was sent so, while it is the goal: with the count
    /// of the robot's orders then, as it ends when somebody stops the robot
    /// or tells it something else.
    aim: Option<([f32; 3], u32)>,
    /// Keeps the frames' poses small.
    packer: Packer,
    /// Where the scene's things that move without walking were last kept.
    loose: Vec<ShapePose>,
    tape: Tape,
}

impl Recorder {
    fn new(generation: u32, start: f64, tape: Tape) -> Self {
        Self {
            generation,
            start,
            last: None,
            auto: false,
            rested: None,
            goal: None,
            failures: 0,
            blocked: None,
            silent: false,
            listener: Listener::default(),
            senders: Senders::default(),
            fresh: true,
            aim: None,
            packer: Packer::default(),
            loose: Vec::new(),
            tape,
        }
    }

    /// Why the run ends at `time` in session `generation`, if it does: the
    /// simulation started again, or the run is `longest` seconds long, as
    /// the settings ask. Choosing another robot does not end it: it keeps
    /// to its own robot.
    fn ends(&self, generation: u32, time: f64, longest: f64) -> Option<&'static str> {
        let back = self.last.is_some_and(|last| time < last - 1e-9);
        if generation != self.generation || back {
            Some(RESTARTED)
        } else if time - self.start >= longest - 1e-9 {
            Some(TOO_LONG)
        } else {
            None
        }
    }

    /// Whether a frame at `time` is kept: one every [`EVERY`] seconds.
    fn due(&self, time: f64) -> bool {
        let every = self.tape.every - 1e-6;
        self.last.is_none_or(|last| time - last >= every)
    }

    fn add(&mut self, time: f64, mut frame: Frame) {
        self.last = Some(time);
        self.packer.pack(&mut frame);
        keep_moved(&mut self.loose, &mut frame.loose);
        self.tape.frames.push(Frame {
            t: time - self.start,
            ..frame
        });
    }

    fn note(&mut self, time: f64, what: String) {
        self.tape.events.push((time - self.start, what));
    }

    /// Keeps what the robot was told at `time`, if anything: `told` as the
    /// session saw it, then a goal of those that a program or chat app
    /// says it `sent`, unless the session saw that one too. `busy` is
    /// whether the robot has something to do, and `orders` the count of
    /// its orders.
    fn hear(
        &mut self,
        time: f64,
        told: Option<Told>,
        sent: [Option<Sent>; 2],
        busy: bool,
        orders: u32,
    ) {
        let t = time - self.start;
        if let Some(told) = told {
            // Something else to do than the goal that was sent.
            self.aim = None;
            self.tape.told.push((t, told));
        }
        let first = std::mem::take(&mut self.fresh);
        let Some(told) = self.senders.hear(sent).filter(|_| busy || !first) else {
            return;
        };
        if let Told::Go(position, _) = &told {
            self.aim = Some((position.map(|v| v as f32), orders));
        }
        let twice = (self.tape.told.last())
            .is_some_and(|(when, last)| (t - when).abs() < 1e-9 && *last == told);
        if !twice {
            self.tape.told.push((t, told));
        }
    }

    /// The goal that a program or chat app sent, while it is the goal: when
    /// the robot's orders still count `orders`.
    fn aim(&self, orders: u32) -> Option<[f32; 3]> {
        let (at, then) = self.aim?;
        (then == orders).then_some(at)
    }

    /// How long the robot has rested, for a run that started by itself.
    /// None while the robot is busy.
    fn rest(&mut self, busy: bool, time: f64) -> Option<f64> {
        if busy || !self.auto {
            self.rested = None;
            return None;
        }
        let since = *self.rested.get_or_insert(time);
        Some(time - since)
    }
}

/// The run on the timeline.
struct Chosen {
    /// Counts up, so that the ghost knows when it is another run.
    id: u64,
    /// None until it is saved, or after its file was deleted.
    file: Option<PathBuf>,
    tape: Arc<Tape>,
}

/// The last run of a route, to replay in the Route tab even when the Runs
/// tab shows another run.
struct RouteRun {
    /// None until it is saved, or after its file was deleted.
    file: Option<PathBuf>,
    tape: Arc<Tape>,
}

/// What is kept of each robot, by its name: each one's runs are recorded
/// by themselves, several at the same time, whichever robot is chosen.
#[derive(Default)]
struct Robot {
    /// Its run that is being recorded.
    recorder: Option<Recorder>,
    /// When its live run started, on the live clock, and whether it had
    /// something to do.
    live_start: f64,
    busy: bool,
    /// Its route started: the run is recorded from the next frame on.
    route_start: bool,
    /// Its route's steps that began since the last frame, to mark then.
    route_steps: Vec<String>,
    /// Its route ended, for this reason: the run ends on the next frame.
    route_end: Option<String>,
    /// Its route's last run, to replay in the Route tab.
    route_run: Option<RouteRun>,
}

impl Robot {
    /// Whether the run being recorded is a route's.
    fn recording_route(&self) -> bool {
        self.recorder.as_ref().is_some_and(|r| r.tape.route)
    }

    /// Its route starts: its run is recorded by itself, also without
    /// "Record every run", from the next frame on.
    fn route_started(&mut self) {
        self.route_start = true;
        self.route_steps.clear();
        self.route_end = None;
    }

    /// Its route ended, for `why`: its recording ends on the next frame.
    fn route_ended(&mut self, why: &str) {
        if std::mem::take(&mut self.route_start) {
            // It ended before its recording started.
            self.route_steps.clear();
        }
        if self.recording_route() {
            self.route_end = Some(why.to_owned());
        }
    }

    /// A step of its route begins now: a mark on the run's timeline.
    fn route_step(&mut self, text: &str) {
        if self.route_start || self.recording_route() {
            self.route_steps.push(text.to_owned());
        }
    }

    /// Marks the route's steps that began since the last frame on its run,
    /// at `now` on the live clock.
    fn note_route_steps(&mut self, now: f64) {
        if self.route_steps.is_empty() {
            return;
        }
        let steps = std::mem::take(&mut self.route_steps);
        if let Some(recorder) = self.recorder.as_mut().filter(|r| r.tape.route) {
            for text in steps {
                recorder.note(now, text);
            }
        }
    }
}

/// What another thread did with a file.
enum Done {
    /// Saved, after the run ended for this reason.
    Saved(PathBuf, String),
    Opened(PathBuf, Arc<Tape>),
    Failed(String),
    /// A run was written as a dataset into this folder.
    Exported(PathBuf),
}

/// A saved run that is being renamed, with its new name, or deleted.
enum Edit {
    Rename(String),
    Delete,
}

/// What to do with a saved run, from its buttons.
enum Act {
    Open(PathBuf),
    Edit(PathBuf, Edit),
    Rename(PathBuf, String),
    Delete(PathBuf),
    Cancel,
}

/// The Runs tab of Navigation: recording, the saved runs, and the one on
/// the timeline.
#[derive(Resource)]
pub struct Runs {
    /// Each robot's recording and route's run, by the robot's name.
    robots: BTreeMap<String, Robot>,
    chosen: Option<Chosen>,
    count: u64,
    /// Where the timeline is, in seconds of the chosen run.
    time: f64,
    playing: bool,
    speed: f64,
    ghost: bool,
    in_step: bool,
    /// Record each run by itself, as the settings say.
    every_run: bool,
    /// "Record every run" was ticked in the Runs tab: the settings keep it.
    every_run_ticked: Option<bool>,
    /// The saved runs, the newest first, and whether the list is up to
    /// date.
    saved: Vec<PathBuf>,
    listed: bool,
    editing: Option<(PathBuf, Edit)>,
    /// What happened last, such as where a run was saved.
    message: String,
    /// Runs are saved and read on other threads, which say here when done.
    send: mpsc::Sender<Done>,
    done: Mutex<mpsc::Receiver<Done>>,
    /// The session seen last.
    seen: Option<u32>,
    /// A real robot has no simulated time: its clock starts here.
    opened: Instant,
    /// The run of a real robot that is being tried in the simulation.
    trying: Option<replay::Try>,
    /// What was found in a run, by its id: why it went wrong, and how the
    /// robot answers.
    why: Option<(u64, Vec<Reason>)>,
    matched: Option<(u64, Result<Match, &'static str>)>,
    /// The robot whose route's last run the Route tab replays, by its
    /// name.
    route_open: Option<String>,
    /// A dataset of a run has a picture at every so many frames.
    export_every: usize,
}

impl Default for Runs {
    fn default() -> Self {
        let (send, done) = mpsc::channel();
        Self {
            robots: BTreeMap::new(),
            chosen: None,
            count: 0,
            time: 0.0,
            playing: false,
            speed: 1.0,
            ghost: true,
            in_step: false,
            every_run: true,
            every_run_ticked: None,
            saved: Vec::new(),
            listed: false,
            editing: None,
            message: String::new(),
            send,
            done: Mutex::new(done),
            seen: None,
            opened: Instant::now(),
            trying: None,
            why: None,
            matched: None,
            route_open: None,
            export_every: dataset::USUAL_EVERY,
        }
    }
}

impl Runs {
    /// Whether a run of any robot is being recorded now.
    pub fn recording(&self) -> bool {
        self.robots.values().any(|robot| robot.recorder.is_some())
    }

    /// The live clock, in seconds: the simulated time, or for a real robot
    /// the time since the app started.
    fn clock(&self, session: &Session) -> f64 {
        if session.is_real() {
            self.opened.elapsed().as_secs_f64()
        } else {
            session.sim().time()
        }
    }

    /// Starts recording the session's chosen robot, at `now` on the live
    /// clock: the session may have another robot swapped in for a while.
    /// `drive` is how fast the robot is driven now, by hand or by a
    /// program, if it is.
    fn start(&mut self, session: &Session, now: f64, auto: bool, drive: Option<[f64; 4]>) {
        let recorder = new_recorder(session, now, auto, drive);
        let robot = self.robot_mut(name_of(session, session.chosen()));
        robot.recorder = Some(recorder);
        robot.live_start = now;
        self.message.clear();
    }

    /// The robot called `name`, kept from now on if it was not yet.
    fn robot_mut(&mut self, name: &str) -> &mut Robot {
        self.robots.entry(name.to_owned()).or_default()
    }

    /// Whether the robot called `name` is being recorded.
    fn records(&self, name: &str) -> bool {
        self.robots.get(name).is_some_and(|r| r.recorder.is_some())
    }

    /// Ends `robot`'s recording, if there is one, for the reason `why`. The
    /// run is chosen, to look at at once, and saved on another thread. A
    /// try of that robot ends with it, and the run that it tried stays on
    /// the timeline, to compare.
    fn stop(&mut self, robot: &mut Robot, data: &Path, why: &str) {
        let Some(recorder) = robot.recorder.take() else {
            return;
        };
        let which = recorder.tape.robot_name();
        let tried = self.trying.as_ref().is_some_and(|t| t.robot == which);
        if tried {
            self.trying = None;
        }
        if recorder.tape.frames.is_empty() {
            self.message = "Nothing was recorded.".into();
            return;
        }
        let tape = &recorder.tape;
        // Robots that stop together each get a file of their own.
        let mut name = tape.scene.clone();
        if which != MAIN {
            name = format!("{name} {which}");
        }
        if tape.route {
            name.push_str(" route");
        }
        let file = new_file(&data.join(FOLDER), &name);
        let tape = Arc::new(recorder.tape);
        if tape.route {
            let (file, tape) = (Some(file.clone()), tape.clone());
            robot.route_run = Some(RouteRun { file, tape });
        }
        if tried {
            self.in_step = false;
        } else {
            self.choose(Some(file.clone()), tape.clone());
        }
        self.message = format!("{why} Saving it…").trim_start().to_owned();
        let (send, why) = (self.send.clone(), why.to_owned());
        std::thread::spawn(move || {
            let done = match write_tape(&file, &tape) {
                Ok(()) => Done::Saved(file, why),
                Err(e) => Done::Failed(format!("The run could not be saved: {e:#}")),
            };
            let _ = send.send(done);
        });
    }

    /// Ends the recording of the robot called `name`, if there is one.
    fn stop_of(&mut self, name: &str, data: &Path, why: &str) {
        if let Some((name, mut robot)) = self.robots.remove_entry(name) {
            self.stop(&mut robot, data, why);
            self.robots.insert(name, robot);
        }
    }

    /// Ends the try, if there is one, for the reason `why`, and saves its
    /// run.
    fn end_try(&mut self, data: &Path, why: &str) {
        let Some(robot) = self.trying.as_ref().map(|t| t.robot.clone()) else {
            return;
        };
        if self.records(&robot) {
            self.stop_of(&robot, data, why);
        } else {
            self.trying = None;
            self.message = why.to_owned();
        }
    }

    /// Puts `tape` on the timeline, at its start.
    fn choose(&mut self, file: Option<PathBuf>, tape: Arc<Tape>) {
        self.count += 1;
        let id = self.count;
        self.chosen = Some(Chosen { id, file, tape });
        self.time = 0.0;
        self.playing = false;
    }

    /// Reads a saved run on another thread. It comes on the timeline once
    /// it is read.
    fn open(&mut self, file: PathBuf) {
        self.message = format!("Opening \"{}\"…", stem(&file));
        let send = self.send.clone();
        std::thread::spawn(move || {
            let done = match read_tape(&file) {
                Ok(tape) => Done::Opened(file, Arc::new(tape)),
                Err(e) => Done::Failed(format!("The run could not be opened: {e:#}")),
            };
            let _ = send.send(done);
        });
    }

    /// Gives a saved run another name.
    fn rename(&mut self, from: &Path, name: &str) {
        self.editing = None;
        let to = from.with_file_name(format!("{}.json", safe(name)));
        if to == from {
            return;
        }
        if taken(from, &to) {
            self.message = format!("There is a run named \"{}\" already.", stem(&to));
            return;
        }
        match std::fs::rename(from, &to) {
            Ok(()) => {
                self.listed = false;
                for own in self.robots.values_mut() {
                    if let Some(route) = &mut own.route_run
                        && route.file.as_deref() == Some(from)
                    {
                        route.file = Some(to.clone());
                    }
                }
                if let Some(chosen) = &mut self.chosen
                    && chosen.file.as_deref() == Some(from)
                {
                    chosen.file = Some(to);
                }
            }
            Err(e) => self.message = format!("The run could not be renamed: {e}"),
        }
    }

    /// Deletes a saved run's file. On the timeline, it stays until another
    /// run is chosen.
    fn delete(&mut self, file: &Path) {
        self.editing = None;
        match std::fs::remove_file(file) {
            Ok(()) => {
                self.listed = false;
                for own in self.robots.values_mut() {
                    if let Some(route) = &mut own.route_run
                        && route.file.as_deref() == Some(file)
                    {
                        route.file = None;
                    }
                }
                if let Some(chosen) = &mut self.chosen
                    && chosen.file.as_deref() == Some(file)
                {
                    chosen.file = None;
                }
            }
            Err(e) => self.message = format!("The run could not be deleted: {e}"),
        }
    }

    /// What another thread did since this was last asked, one at a time.
    fn next_done(&self) -> Option<Done> {
        locked(&self.done).try_recv().ok()
    }

    /// Takes in the runs that other threads saved or read.
    fn take_done(&mut self) {
        while let Some(done) = self.next_done() {
            match done {
                Done::Saved(file, why) => {
                    let saved = format!("{why} Saved as \"{}\".", stem(&file));
                    self.message = saved.trim_start().to_owned();
                    self.listed = false;
                }
                Done::Opened(file, tape) => {
                    self.message.clear();
                    self.choose(Some(file), tape);
                }
                Done::Failed(e) => self.message = e,
                Done::Exported(folder) => {
                    self.message = format!("Written as a dataset in {}.", folder.display());
                }
            }
        }
    }

    /// The route of the robot called `robot` starts: its run is recorded
    /// by itself, also without "Record every run", from the next frame on
    /// (the `record` system starts the recorder). Other robots' routes
    /// that run are recorded at the same time, each by itself.
    pub(crate) fn route_started(&mut self, robot: &str) {
        self.robot_mut(robot).route_started();
    }

    /// The route of the robot called `robot`, or of every robot with None,
    /// ended, for `why` (empty when it simply finished): its recording
    /// ends, is saved as other runs are, and is kept as that robot's
    /// route's last run, to replay in the Route tab.
    pub(crate) fn route_ended(&mut self, robot: Option<&str>, why: &str) {
        for (name, own) in &mut self.robots {
            if robot.is_none_or(|r| r == name.as_str()) {
                own.route_ended(why);
            }
        }
    }

    /// A step of the route of the robot called `robot` begins now, such as
    /// "Go to Kitchen": a mark on its run's timeline.
    pub(crate) fn route_step(&mut self, robot: &str, text: &str) {
        if let Some(own) = self.robots.get_mut(robot) {
            own.route_step(text);
        }
    }

    /// Whether the last run of the route of the robot called `robot` is
    /// there to replay.
    pub(crate) fn has_route_run(&self, robot: &str) -> bool {
        self.route_run(robot).is_some()
    }

    /// The last run of the route of the robot called `robot`.
    fn route_run(&self, robot: &str) -> Option<&RouteRun> {
        self.robots.get(robot)?.route_run.as_ref()
    }

    /// Whether `tape` is on the timeline.
    fn shows(&self, tape: &Arc<Tape>) -> bool {
        let Some(chosen) = &self.chosen else {
            return false;
        };
        Arc::ptr_eq(&chosen.tape, tape)
    }

    /// Puts the last run of the route of the robot called `robot` on the
    /// timeline, unless it is there, and shows its ghost.
    fn open_route_run(&mut self, robot: &str) {
        let Some(route) = self.route_run(robot) else {
            return;
        };
        let (file, tape) = (route.file.clone(), route.tape.clone());
        if !self.shows(&tape) {
            self.choose(file, tape);
        }
        self.route_open = Some(robot.to_owned());
        self.ghost = true;
        self.in_step = false;
    }
}

/// The name of the `i`th robot: "main" for the first.
fn name_of(session: &Session, i: usize) -> &str {
    session.names.get(i).map_or(MAIN, String::as_str)
}

/// Why a run ended when it reached the `longest` recording, in seconds,
/// that the settings ask for.
fn too_long(longest: f64) -> String {
    let minutes = (longest / 60.0).round();
    format!(
        "Recording ended after {minutes} minutes, the longest set in File > Settings > Recording."
    )
}

/// A new recording of the session's chosen robot, which starts at `now` on
/// the live clock.
fn new_recorder(session: &Session, now: f64, auto: bool, drive: Option<[f64; 4]>) -> Recorder {
    let i = session.chosen();
    let shapes = session.sim().robot_shapes_of(i).len();
    let (robot, scene) = (&session.cfg.name, &session.scene_name);
    let mut tape = Tape::new(robot, scene, shapes, session.is_arm());
    name_of(session, i).clone_into(&mut tape.which);
    tape.real = session.is_real();
    tape.keeps_told = true;
    let mut recorder = Recorder::new(session.generation, now, tape);
    recorder.auto = auto;
    recorder.failures = session.failures_of(i);
    // What it does already, such as the goal that started the run.
    let (listener, told) = Listener::new(&seen(session, drive));
    recorder.listener = listener;
    recorder.tape.told.extend(told.map(|told| (0.0, told)));
    recorder
}

/// What every robot's recording looks at in a frame.
struct Now<'a> {
    /// The live clock.
    time: f64,
    /// The data folder, where runs are saved.
    data: &'a Path,
    programs: &'a Programs,
    chats: &'a Chats,
    /// The robot that is chosen, by its number.
    chosen: usize,
    /// The longest recording, in seconds, as the settings ask.
    longest: f64,
}

/// Notes when each robot's live run starts, and records a frame of each
/// run being recorded every tenth of a second: every robot's, whichever is
/// chosen. Starts and ends runs that are recorded by themselves.
fn record(
    mut runs: ResMut<Runs>,
    mut session: ResMut<Session>,
    programs: Res<Programs>,
    chats: Res<Chats>,
    mut files: ResMut<Files>,
) {
    let runs = &mut *runs;
    // "Record every run", ticked in the Runs tab, is kept in the settings;
    // changed in the settings, the Runs tab shows it.
    if let Some(every) = runs.every_run_ticked.take() {
        let Files(library, settings) = &mut *files;
        settings.record_every_run = every;
        library.save_settings(settings);
    }
    runs.every_run = files.1.record_every_run;
    // Each robot is swapped in to be looked at, and back: nothing changes.
    let session = session.bypass_change_detection();
    let now = Now {
        time: runs.clock(session),
        data: files.0.folder(),
        programs: &programs,
        chats: &chats,
        chosen: session.chosen(),
        longest: f64::from(files.1.longest_recording.max(1)) * 60.0,
    };
    // Another session: started again, another robot or scene, or a real
    // robot.
    let again = runs.seen != Some(session.generation);
    runs.seen = Some(session.generation);
    // Out of the way while each is looked at, so that the rest of `runs`
    // can change too. Nothing is copied.
    let mut robots = std::mem::take(&mut runs.robots);
    // A robot new to the scene: kept from now on.
    let new = |robots: &BTreeMap<String, Robot>| {
        let known = |name: &&String| robots.contains_key(*name);
        session.names.iter().find(|name| !known(name)).cloned()
    };
    while let Some(name) = new(&robots) {
        robots.insert(name, Robot::default());
    }
    for (name, robot) in &mut robots {
        let Some(i) = session.index_of(name) else {
            // It left the scene: it is forgotten, once its run is saved.
            runs.stop(robot, now.data, GONE);
            continue;
        };
        if again {
            robot.live_start = now.time;
            robot.busy = false;
        }
        session.as_robot(i, |session| runs.record_robot(robot, session, &now));
    }
    robots.retain(|name, _| session.index_of(name).is_some());
    runs.robots = robots;
}

impl Runs {
    /// Records a frame of `robot`'s run, when one is due, and starts and
    /// ends its runs: `session` has the robot swapped in, as if chosen.
    fn record_robot(&mut self, robot: &mut Robot, session: &Session, now: &Now) {
        let (time, data) = (now.time, now.data);
        let i = session.chosen();
        let live = i == now.chosen;
        let drive = driven(session, now.programs, now.chats);
        let recorder = robot.recorder.as_ref();
        let ends = recorder.and_then(|r| r.ends(session.generation, time, now.longest));
        if let Some(why) = ends {
            let why = match why {
                TOO_LONG => too_long(now.longest),
                why => why.to_owned(),
            };
            self.stop(robot, data, &why);
        }
        // A route's run, by itself: it ends only when the route does, as
        // the robot rests at the route's stops.
        if std::mem::take(&mut robot.route_start) {
            self.stop(robot, data, "");
            let mut recorder = new_recorder(session, time, false, drive);
            recorder.tape.route = true;
            robot.recorder = Some(recorder);
            robot.live_start = time;
        }
        robot.note_route_steps(time);
        if let Some(why) = robot.route_end.take()
            && robot.recording_route()
        {
            self.stop(robot, data, &why);
        }
        // The simulation went back in time.
        if time < robot.live_start {
            robot.live_start = time;
        }
        let busy = busy(session, now.programs);
        if busy && !robot.busy && robot.recorder.is_none() {
            // The live run starts now.
            robot.live_start = time;
            if self.every_run {
                robot.recorder = Some(new_recorder(session, time, true, drive));
            }
        }
        robot.busy = busy;
        let rested = robot.recorder.as_mut().and_then(|r| r.rest(busy, time));
        if rested.is_some_and(|seconds| seconds >= REST) {
            self.stop(robot, data, "");
            return;
        }
        let Some(recorder) = &mut robot.recorder else {
            return;
        };
        // What it is told, in every frame, so as not to miss a short one. A
        // program, the AI or a chat app may send a real robot a goal that
        // the session does not see.
        let told = recorder.listener.hear(&seen(session, drive));
        let sent = [now.programs.goal_by_program(i), now.chats.goal(i)];
        recorder.hear(time, told, sent, busy, session.orders);
        if !recorder.due(time) {
            return;
        }
        let mut frame = frame_now(session, &mut recorder.tape, live);
        if frame.goal.is_none() {
            frame.goal = recorder.aim(session.orders);
            // A goal that a program sent is shown until the robot rests
            // there.
            let near = diagnose::NEAR[usize::from(recorder.tape.arm)];
            let off = |g: [f32; 3]| {
                let d = [0, 1, 2].map(|k| g[k] - frame.at[k]);
                d[0].hypot(d[1]).hypot(d[2])
            };
            if !busy && frame.goal.is_some_and(|g| off(g) <= near) {
                recorder.aim = None;
                frame.goal = None;
            }
        }
        if frame.goal != recorder.goal {
            recorder.goal = frame.goal;
            if let Some([x, y, z]) = frame.goal {
                recorder.note(time, format!("{GOAL}x {x:.2}, y {y:.2}, z {z:.2}"));
            }
        }
        let failures = session.failures_of(i);
        if failures != recorder.failures {
            recorder.failures = failures;
            let why = match session.failure_of(i) {
                "" => "it could not go on",
                why => why,
            };
            recorder.note(time, format!("{FAILED}{why}"));
        }
        // Why it found no way, when its brain says.
        let blocked = frame.doing == Some(Doing::Blocked);
        let reason = session.view.reason.as_deref().filter(|_| blocked);
        if reason != recorder.blocked.as_deref() {
            recorder.blocked = reason.map(str::to_owned);
            if let Some(why) = reason {
                recorder.note(time, format!("{BLOCKED}{why}"));
            }
        }
        if frame.silent != recorder.silent {
            recorder.silent = frame.silent;
            let what = match frame.silent {
                true => SILENT_NOW,
                false => HEARD_AGAIN,
            };
            recorder.note(time, what.to_owned());
        }
        recorder.add(time, frame);
    }
}

/// Whether the session's chosen robot has something to do: a goal, steps,
/// moving, or a program that drives it or sent it a goal.
fn busy(session: &Session, programs: &Programs) -> bool {
    let i = session.chosen();
    let program = programs.runs()
        && (programs.driven_by_program(i).is_some() || programs.goal_by_program(i).is_some());
    program
        || session.goal.is_some()
        || session.is_moving()
        || session.busy()
        || session.queued() > 0
}

/// What can be seen now of what the session's chosen robot is told, driven
/// at `drive`.
fn seen(session: &Session, drive: Option<[f64; 4]>) -> Seen<'_> {
    Seen {
        orders: session.orders,
        goal: session.goal,
        mission: &session.mission,
        drive,
    }
}

/// How fast the session's chosen robot is told to drive now, if it is: by
/// hand, or else by a program or a chat app. Ahead, sideways and up in m/s,
/// and turning in rad/s.
fn driven(session: &Session, programs: &Programs, chats: &Chats) -> Option<[f64; 4]> {
    let robot = session.chosen();
    let t = session
        .by_hand()
        .or_else(|| programs.driven_by_program(robot))
        .or_else(|| chats.driven(robot))?;
    Some(speeds_of(t))
}

/// How fast `t` drives: ahead, sideways and up in m/s, and turning in rad/s.
fn speeds_of(t: Twist) -> [f64; 4] {
    [t.linear[0], t.linear[1], t.linear[2], t.angular[2]]
}

/// The session's chosen robot now, as a frame of `tape`. The names of
/// values and joints that the run did not have yet are taken in. Only the
/// `live` robot, the one really chosen, has its graphs' values: the others'
/// joints and speeds are as their sensors measured them last.
fn frame_now(session: &Session, tape: &mut Tape, live: bool) -> Frame {
    let (sim, i) = (session.sim(), session.chosen());
    let history = &session.history;
    if tape.names.is_empty() {
        tape.names.clone_from(&history.names);
    }
    let measured = session.seen.joints.as_ref().filter(|_| !live);
    if tape.joints.is_empty() {
        tape.joints = match measured {
            Some(j) => j.name.clone(),
            None => session.joints.iter().map(|j| j.0.clone()).collect(),
        };
    }
    let joints = match measured {
        Some(j) => j.position.iter().map(|q| *q as f32).collect(),
        None => session.joints.iter().map(|(_, q)| *q as f32).collect(),
    };
    // Only while the graphs measure the same as at the start.
    let values = match history.last() {
        Some((_, values)) if live && history.names == tape.names => {
            let value = |v: &f64| v.is_finite().then_some(*v as f32);
            values.iter().map(value).collect()
        }
        _ => Vec::new(),
    };
    let pose = sim.pose_of(i);
    let tool = sim.tool_point_of(i).filter(|_| tape.arm);
    let real = session.is_real();
    let odom = match live {
        true => session.odom.as_ref(),
        false => session.seen.odom.as_ref(),
    };
    let moved = odom.map(|o| {
        let (v, w) = (o.twist.linear, o.twist.angular);
        [v[0] as f32, v[1] as f32, w[2] as f32]
    });
    let heard = session.real_robot().and_then(|r| r.silence);
    // The other robots, from the first frame on.
    if tape.frames.is_empty() {
        tape.others = (0..sim.robots())
            .filter(|&j| j != i)
            .map(|j| name_of(session, j).to_owned())
            .collect();
    }
    // Where its brain believes it is, against where it really is.
    let believed = session.pose().filter(|_| !real && !tape.arm);
    let off = believed.map(|b| {
        let (a, b) = (pose.position, b.position);
        (a[0] - b[0]).hypot(a[1] - b[1]) as f32
    });
    Frame {
        t: 0.0,
        at: tool.unwrap_or(pose.position).map(|v| v as f32),
        heading: pose.yaw() as f32,
        poses: sim.poses_of(i),
        // The packer keeps these, as the recorder adds the frame.
        base: None,
        parts: Vec::new(),
        key: false,
        joints,
        goal: session.goal.map(|g| g.position.map(|v| v as f32)),
        values,
        moved,
        doing: Doing::of(session.view.state),
        touching: !real && sim.robot_touches_obstacle_of(i),
        silent: heard.is_some_and(|s| s > SILENT),
        off,
        walked: if real { Vec::new() } else { sim.walked() },
        others: others_now(session, &tape.others),
        // All of them: the recorder keeps those that moved.
        loose: match real {
            true => Vec::new(),
            false => (sim.loose_poses().into_iter().enumerate())
                .map(|(k, pose)| (k as u16, pose))
                .collect(),
        },
    }
}

/// Where the robots called `names` are now: x, y, z and heading. None of
/// them once one of them left.
fn others_now(session: &Session, names: &[String]) -> Vec<[f32; 4]> {
    let sim = session.sim();
    let mut out = Vec::with_capacity(names.len());
    for name in names {
        let found = session.names.iter().position(|n| n == name);
        let Some(j) = found.filter(|&j| j < sim.robots()) else {
            return Vec::new();
        };
        let pose = sim.pose_of(j);
        let [x, y, z] = pose.position.map(|v| v as f32);
        out.push([x, y, z, pose.yaw() as f32]);
    }
    out
}

/// Moves the timeline on while it plays, or keeps it in step with the live
/// robot. Takes in the runs that other threads saved or read.
fn play(mut runs: ResMut<Runs>, session: Res<Session>, show: Res<Show>, time: Res<Time<Real>>) {
    let runs = &mut *runs;
    runs.take_done();
    if !show.navigation {
        // Listed again when the window opens.
        runs.listed = false;
    }
    let Some(chosen) = &runs.chosen else {
        return;
    };
    let length = chosen.tape.length();
    if runs.in_step {
        let start = runs.live_start(&session, &chosen.tape);
        let live = runs.clock(&session);
        runs.time = aligned(live, start, length);
        runs.playing = false;
    } else if runs.playing {
        let by = time.delta_secs_f64() * runs.speed;
        (runs.time, runs.playing) = forward(runs.time, by, length);
    }
}

impl Runs {
    /// When the live run started of the robot that the timeline keeps in
    /// step with `tape`: the one that tries a run, else the run's own robot
    /// when it is in the scene, else the chosen one.
    fn live_start(&self, session: &Session, tape: &Tape) -> f64 {
        let chosen = session.chosen();
        let name = match &self.trying {
            Some(t) => t.robot.as_str(),
            None => name_of(session, robot_of(tape, session).unwrap_or(chosen)),
        };
        self.robots.get(name).map_or(0.0, |r| r.live_start)
    }
}

/// The moment of a run that is as far into it as the live run, which
/// started at `start`, is at `live`.
fn aligned(live: f64, start: f64, length: f64) -> f64 {
    (live - start).clamp(0.0, length)
}

/// The timeline `by` seconds on from `time`, and whether it still plays: it
/// stops at the end, and exactly there.
fn forward(time: f64, by: f64, length: f64) -> (f64, bool) {
    let next = time + by;
    if next >= length - 1e-9 {
        (length, false)
    } else {
        (next.max(0.0), true)
    }
}

/// The ghost now.
#[derive(Default)]
struct Ghost {
    /// The run, the session and the graphics that its shapes are for.
    built: Option<(u64, u32, Graphics)>,
    /// Holds its shapes and its path, turned as robots are: z up.
    root: Option<Entity>,
    /// One for each shape of the robot, in the order of the run's poses.
    parts: Vec<Entity>,
    /// Where the shapes are now, kept so as not to allocate every frame.
    poses: Vec<ShapePose>,
}

/// The ghost of the chosen run, at the timeline's moment, with the way it
/// went and its goal then. Built again only for another run, session or
/// graphics; then only its shapes move.
#[allow(clippy::too_many_arguments)] // a system, which gets what it needs
fn draw_ghost(
    mut commands: Commands,
    session: Res<Session>,
    runs: Res<Runs>,
    (show, nav): (Res<Show>, Res<Navigation>),
    files: Res<Files>,
    mut ghost: Local<Ghost>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut drawings: ResMut<Assets<GizmoAsset>>,
    mut places: Query<&mut Transform>,
    mut gizmos: Gizmos,
) {
    let ghost = &mut *ghost;
    // Only while the Navigation window is open at its Runs tab, or at its
    // Route tab while that replays the route's run.
    let (on_runs, on_route) = nav.shows();
    let replays = on_route && runs.route_open.is_some();
    let open = show.navigation && (on_runs || replays);
    let shown = (runs.chosen.as_ref()).filter(|_| runs.ghost && open);
    let graphics = files.1.graphics;
    let wanted = shown.map(|c| (c.id, session.generation, graphics));
    if ghost.built != wanted {
        if let Some(root) = ghost.root.take() {
            commands.entity(root).despawn();
        }
        ghost.parts.clear();
        ghost.built = wanted;
        if let Some(chosen) = shown {
            let forms = ghost_meshes(&chosen.tape, &session, graphics, &mut meshes);
            let paint = materials.add(StandardMaterial {
                base_color: GHOST_PAINT,
                alpha_mode: AlphaMode::Blend,
                unlit: true,
                ..default()
            });
            let root = commands
                .spawn((Transform::from_rotation(to_bevy()), Visibility::default()))
                .id();
            chosen.tape.poses_at(runs.time, &mut ghost.poses);
            for (i, form) in forms.into_iter().enumerate() {
                let pose = ghost.poses.get(i).copied();
                let at = pose.map_or_else(Transform::default, place);
                let part = commands
                    .spawn((
                        Mesh3d(form),
                        MeshMaterial3d(paint.clone()),
                        at,
                        NotShadowCaster,
                    ))
                    .id();
                commands.entity(root).add_child(part);
                ghost.parts.push(part);
            }
            // The way it went, drawn once.
            let mut drawing = GizmoAsset::new();
            let way = chosen.tape.frames.iter().map(|f| Vec3::from(f.at));
            drawing.linestrip(way, PATH);
            let path = Gizmo {
                handle: drawings.add(drawing),
                ..default()
            };
            let path = commands.spawn(path).id();
            commands.entity(root).add_child(path);
            ghost.root = Some(root);
        }
    }
    let Some(chosen) = shown else {
        return;
    };
    let tape = &chosen.tape;
    if tape.poses_at(runs.time, &mut ghost.poses) {
        for (part, pose) in ghost.parts.iter().zip(&ghost.poses) {
            if let Ok(mut at) = places.get_mut(*part) {
                // A ghost that stands still costs nothing to draw again.
                at.set_if_neq(place(*pose));
            }
        }
    }
    if let Some(goal) = tape.nearest(runs.time).and_then(|f| f.goal) {
        let at = to_bevy() * Vec3::from(goal) + Vec3::Y * 0.03;
        if tape.arm {
            gizmos.sphere(at, 0.03, PATH);
        } else {
            let flat = Isometry3d::new(at, Quat::from_rotation_x(FRAC_PI_2));
            gizmos.circle(flat, 0.22, PATH);
        }
    }
}

/// The transform of a shape at `pose`.
fn place((p, q): ShapePose) -> Transform {
    Transform::from_translation(p.into()).with_rotation(Quat::from_array(q))
}

/// The number of the robot in this scene that the run is of, found by its
/// name. None when the scene has no robot of that name.
fn robot_of(tape: &Tape, session: &Session) -> Option<usize> {
    let name = tape.robot_name();
    let i = session.names.iter().position(|n| n == name)?;
    (i < session.sim().robots()).then_some(i)
}

/// The robot of this scene that the run is of, when it is the same robot
/// with the same shapes as then.
fn fits(tape: &Tape, session: &Session) -> Option<usize> {
    let i = robot_of(tape, session)?;
    let shapes = session.sim().robot_shapes_of(i).len();
    let same = tape.robot == session.cfg_of(i).name && tape.shapes == shapes;
    same.then_some(i)
}

/// The ghost's meshes: those of the robot's own shapes, or small boxes when
/// the run is of another robot.
fn ghost_meshes(
    tape: &Tape,
    session: &Session,
    graphics: Graphics,
    meshes: &mut Assets<Mesh>,
) -> Vec<Handle<Mesh>> {
    let Some(robot) = fits(tape, session) else {
        let cube = meshes.add(Cuboid::from_length(BOX));
        return vec![cube; tape.shapes];
    };
    // Only this robot's shapes, not the whole scene's.
    (session.sim().visuals_of(robot).into_iter())
        .map(|v| {
            let (vertices, triangles) = match graphics {
                Graphics::Light => simplify(v.vertices, v.triangles, MOST_TRIANGLES),
                Graphics::Full => (v.vertices, v.triangles),
            };
            meshes.add(mesh(vertices, triangles))
        })
        .collect()
}

/// What the Runs tab asks for, which changes the simulation.
enum Ask {
    Try,
    StopTry,
    /// Write these into the chosen robot's file, measured from the run.
    Match(Motors),
    /// Write the chosen run as a dataset.
    Export,
}

/// The Runs tab of the Navigation window.
pub fn page(
    ui: &mut egui::Ui,
    runs: &mut Runs,
    session: &mut Session,
    options: &Options,
    files: &Files,
    programs: &Programs,
    chats: &Chats,
) {
    let data = files.0.folder();
    let drive = driven(session, programs, chats);
    recording(ui, runs, session, data, drive);
    ui.separator();
    if !runs.listed {
        runs.listed = true;
        runs.saved = list(&data.join(FOLDER));
    }
    saved(ui, runs);
    ui.separator();
    match timeline(ui, runs, session) {
        Some(Ask::Try) => {
            if let Some(chosen) = &runs.chosen {
                let tape = chosen.tape.clone();
                let file = chosen.file.as_deref();
                let name = file.map_or_else(|| "the run".into(), stem);
                replay::begin(runs, session, tape, name);
            }
        }
        Some(Ask::StopTry) => {
            // The robot that tries it, chosen or not.
            let trying = runs.trying.as_ref();
            if let Some(i) = trying.and_then(|t| session.index_of(&t.robot)) {
                session.as_robot(i, Session::stop);
            }
            replay::finish(runs, data, "The try was stopped.");
        }
        Some(Ask::Match(motors)) => {
            // Into the file that the chosen robot is made from: every robot
            // made from it answers the same, as they are the same kind. A
            // real robot's is the file that it was connected with.
            let real = session.real_file_of(session.chosen());
            let file = match real {
                Some(file) => Ok(file.to_owned()),
                None => crate::crew::file_of(session, options),
            };
            match file.and_then(|file| calibrate::write(&file, &motors)) {
                // A real robot keeps going as it is. Back in the simulation,
                // which reads the robot files again, it applies.
                Ok(()) if session.is_real() => runs.message = MATCHED_REAL.into(),
                Ok(()) => {
                    crate::properties::restart_keeping_notice(session, options);
                    runs.message = MATCHED.into();
                }
                Err(e) => runs.message = format!("The robot's file was not changed: {e:#}"),
            }
        }
        Some(Ask::Export) => dataset::begin(runs, session, options, data),
        None => {}
    }
}

/// Each robot's recording with its Stop, Record for the chosen robot, and
/// what happened last. A recording keeps to its robot when another one is
/// chosen.
fn recording(
    ui: &mut egui::Ui,
    runs: &mut Runs,
    session: &Session,
    data: &Path,
    drive: Option<[f64; 4]>,
) {
    let several = session.names.len() > 1;
    let mut stop = None;
    for (name, robot) in &runs.robots {
        let Some(recorder) = &robot.recorder else {
            continue;
        };
        ui.horizontal(|ui| {
            let button = ui.button(RichText::new("⏹ Stop").color(orange()));
            let length = clock(recorder.tape.length());
            let text = match several {
                true => format!("Recording {name}: {length}"),
                false => format!("Recording: {length}"),
            };
            ui.label(text);
            if button.clicked() {
                stop = Some(name.clone());
            }
        });
    }
    if let Some(name) = stop {
        runs.stop_of(&name, data, "");
    }
    let chosen = name_of(session, session.chosen());
    if !runs.records(chosen) {
        let text = match several {
            true => format!("⏺ Record {chosen}"),
            false => "⏺ Record this run".to_owned(),
        };
        let record = ui.button(RichText::new(text).strong());
        if record.on_hover_text(RECORD).clicked() {
            let now = runs.clock(session);
            runs.start(session, now, false, drive);
        }
    }
    let every = ui.checkbox(&mut runs.every_run, "Record every run");
    if every.on_hover_text(EVERY_RUN).changed() {
        runs.every_run_ticked = Some(runs.every_run);
    }
    if !runs.message.is_empty() {
        ui.label(&runs.message);
    }
}

/// The saved runs, to open, rename or delete.
fn saved(ui: &mut egui::Ui, runs: &mut Runs) {
    if runs.saved.is_empty() {
        ui.weak("No saved runs yet.");
        return;
    }
    ui.label(RichText::new("Saved runs").strong());
    let chosen = runs.chosen.as_ref().and_then(|c| c.file.as_ref());
    let mut act = None;
    egui::ScrollArea::vertical()
        .id_salt("saved runs")
        .max_height(160.0)
        .show(ui, |ui| {
            for file in &runs.saved {
                let name = stem(file);
                let editing = runs.editing.as_mut().filter(|e| e.0 == *file);
                ui.horizontal(|ui| match editing {
                    Some((_, Edit::Rename(new))) => {
                        let field = ui.text_edit_singleline(new);
                        crate::text_menu::menu(&field, true);
                        let enter = ui.input(|i| i.key_pressed(egui::Key::Enter));
                        let ok = ui.small_button("OK").clicked();
                        if ok || (field.lost_focus() && enter) {
                            act = Some(Act::Rename(file.clone(), new.clone()));
                        }
                        if ui.small_button("Cancel").clicked() {
                            act = Some(Act::Cancel);
                        }
                    }
                    Some((_, Edit::Delete)) => {
                        ui.label(format!("Delete \"{name}\"?"));
                        if ui.small_button("Delete").clicked() {
                            act = Some(Act::Delete(file.clone()));
                        }
                        if ui.small_button("Keep it").clicked() {
                            act = Some(Act::Cancel);
                        }
                    }
                    None => {
                        let open = ui.selectable_label(chosen == Some(file), name.as_str());
                        if open.on_hover_text(OPEN).clicked() {
                            act = Some(Act::Open(file.clone()));
                        }
                        if ui.small_button("Rename").clicked() {
                            let edit = Edit::Rename(name.clone());
                            act = Some(Act::Edit(file.clone(), edit));
                        }
                        if ui.small_button("Delete").clicked() {
                            act = Some(Act::Edit(file.clone(), Edit::Delete));
                        }
                    }
                });
            }
        });
    match act {
        Some(Act::Open(file)) => runs.open(file),
        Some(Act::Edit(file, edit)) => runs.editing = Some((file, edit)),
        Some(Act::Rename(file, name)) => runs.rename(&file, &name),
        Some(Act::Delete(file)) => runs.delete(&file),
        Some(Act::Cancel) => runs.editing = None,
        None => {}
    }
}

/// The chosen run: Play, the timeline, the ghost, and the values at that
/// moment, and what can be done with it.
fn timeline(ui: &mut egui::Ui, runs: &mut Runs, session: &Session) -> Option<Ask> {
    let Some((id, tape)) = runs.chosen.as_ref().map(|c| (c.id, c.tape.clone())) else {
        ui.weak("Record a run, or choose a saved one, to play it here.");
        return None;
    };
    let length = tape.length();
    let title = format!("{} in {}", tape.robot, tape.scene);
    ui.label(RichText::new(title).strong());
    ui.weak(format!("{}, {} long", tape.started, clock(length)));
    ui.horizontal(|ui| {
        play_button(ui, runs, length);
        let start = egui::Button::new("⏮ From the start");
        let start = ui.add_enabled(!runs.in_step, start);
        if start.on_disabled_hover_text(IN_STEP_NOW).clicked() {
            runs.time = 0.0;
        }
        speeds(ui, runs);
    });
    strip(ui, runs, &tape, length);
    ui.label(format!("{} of {}", clock(runs.time), clock(length)));
    ui.horizontal(|ui| {
        let ghost = ui.checkbox(&mut runs.ghost, "Show as a ghost");
        ghost.on_hover_text(GHOST);
        let step = ui.checkbox(&mut runs.in_step, "Keep in step with the live robot");
        step.on_hover_text(IN_STEP);
    });
    if runs.ghost && fits(&tape, session).is_none() {
        if robot_of(&tape, session).is_some() {
            ui.colored_label(orange(), BOXES);
        } else {
            let name = tape.robot_name();
            let text = format!("This run is of the robot \"{name}\", {NOT_HERE}");
            ui.colored_label(orange(), text);
        }
    }
    if !tape.events.is_empty() {
        egui::CollapsingHeader::new("Goals, route steps and failed steps")
            .id_salt("run events")
            .show(ui, |ui| {
                for (t, what) in &tape.events {
                    let text = format!("{}  {what}", clock(*t));
                    let go = ui.small_button(text).on_hover_text(GO_TO);
                    if go.clicked() {
                        runs.time = *t;
                        runs.in_step = false;
                    }
                }
            });
    }
    if !tape.tried.is_empty() {
        ui.weak(format!("A try in the simulation of \"{}\".", tape.tried));
    }
    let tried = try_it(ui, runs, &tape, session);
    why(ui, runs, &tape, id);
    let matched = matching(ui, runs, &tape, id, session);
    let export = dataset::button(ui, runs).then_some(Ask::Export);
    if let Some(frame) = tape.nearest(runs.time) {
        egui::Grid::new("run values")
            .num_columns(2)
            .striped(true)
            .show(ui, |ui| values(ui, &tape, frame, session));
    }
    tried.or(matched).or(export)
}

/// Play, or Pause while it plays: not while the timeline keeps in step with
/// the live robot.
fn play_button(ui: &mut egui::Ui, runs: &mut Runs, length: f64) {
    let text = if runs.playing {
        "⏸ Pause"
    } else {
        "▶ Play"
    };
    let play = ui.add_enabled(!runs.in_step, egui::Button::new(text));
    let play = play.on_disabled_hover_text(IN_STEP_NOW);
    if play.clicked() {
        // At the end, it plays from the start again.
        if !runs.playing && runs.time >= length {
            runs.time = 0.0;
        }
        runs.playing = !runs.playing;
    }
}

/// How fast the run plays.
fn speeds(ui: &mut egui::Ui, runs: &mut Runs) {
    ui.label("Speed");
    for speed in SPEEDS {
        let on = (runs.speed - speed).abs() < 1e-6;
        let text = match speed < 1.0 {
            true => RichText::new("½×"),
            false => RichText::new(format!("{speed}×")),
        };
        if ui.selectable_label(on, text).clicked() {
            runs.speed = speed;
        }
    }
}

/// The replay of the route's last run, for the Route tab, compact: ▶/⏸, a
/// timeline slider with a tick at each step mark (hover shows its text), the
/// step at the slider's moment as text, speed, and "Close". While it is open
/// the ghost shows in the 3D view, as on the Runs tab. It is the run of the
/// route of the robot called `robot`, the chosen one.
pub(crate) fn route_replay(ui: &mut egui::Ui, runs: &mut Runs, robot: &str) {
    let Some(tape) = runs.route_run(robot).map(|r| r.tape.clone()) else {
        return;
    };
    // Another robot was chosen: its own route's run replays.
    if runs.route_open.as_deref().is_some_and(|open| open != robot) {
        runs.route_open = None;
        runs.playing = false;
    }
    if runs.route_open.is_none() {
        let button = ui.button("▶ Replay with ghost").on_hover_text(REPLAY);
        if button.clicked() {
            runs.open_route_run(robot);
        }
        return;
    }
    let mut close = false;
    ui.horizontal(|ui| {
        let title = format!("Last route run, {}", tape.started);
        ui.label(RichText::new(title).strong());
        close = ui.small_button("Close").clicked();
    });
    if close {
        runs.route_open = None;
        runs.playing = false;
        return;
    }
    if !runs.shows(&tape) {
        ui.weak("The Runs tab shows another run now.");
        if ui.button("Show the route's run again").clicked() {
            runs.open_route_run(robot);
        }
        return;
    }
    let length = tape.length();
    ui.horizontal(|ui| {
        play_button(ui, runs, length);
        speeds(ui, runs);
    });
    strip(ui, runs, &tape, length);
    ui.horizontal(|ui| {
        ui.weak(format!("{} of {}", clock(runs.time), clock(length)));
        if let Some(step) = step_at(&tape, runs.time) {
            ui.label(format!("Now: {step}"));
        }
    });
}

/// What the robot did at `t`: the last of the run's events then, but for
/// changes of its goal.
fn step_at(tape: &Tape, t: f64) -> Option<&str> {
    let then = tape.events.partition_point(|(when, _)| *when <= t + 1e-9);
    let mut events = tape.events[..then].iter().rev();
    let step = events.find(|(_, what)| !what.starts_with(GOAL));
    step.map(|(_, what)| what.as_str())
}

/// Tries a run of a real robot again in the simulation. Runs from before
/// runs kept what the robot was told say that they cannot be.
fn try_it(ui: &mut egui::Ui, runs: &Runs, tape: &Tape, session: &Session) -> Option<Ask> {
    if !tape.real && tape.keeps_told {
        return None;
    }
    let mut ask = None;
    egui::CollapsingHeader::new("Try it in the simulation")
        .id_salt("run try")
        .show(ui, |ui| {
            if tape.keeps_told {
                let heard = format!("What it was told: {}", tape.told.len());
                egui::CollapsingHeader::new(heard)
                    .id_salt("run told")
                    .show(ui, |ui| {
                        for (t, told) in &tape.told {
                            ui.label(format!("{}  {}", clock(*t), told.text()));
                        }
                    });
            }
            if let Some(trying) = &runs.trying {
                ui.label(format!("Trying \"{}\" now.", trying.name));
                let stop = ui.button(RichText::new("⏹ Stop the try").color(orange()));
                if stop.clicked() {
                    ask = Some(Ask::StopTry);
                }
                return;
            }
            if let Some(why) = replay::cannot(tape, session) {
                ui.colored_label(orange(), why);
                return;
            }
            ui.label(TRY);
            // The run's own robot tries it, chosen or not.
            let i = replay::robot_for(tape, session);
            let who = name_of(session, i);
            if session.names.len() > 1 {
                ui.label(format!("{who} tries it."));
            }
            let (kind, of) = (&session.cfg_of(i).name, &tape.robot);
            if kind != of {
                let text = format!("The run is of \"{of}\", and {who} is \"{kind}\".");
                ui.colored_label(orange(), text);
            }
            if runs.records(who) {
                ui.weak(format!("Stop the recording of {who} first."));
                return;
            }
            let button = ui.button(RichText::new("▶ Try it in the simulation").strong());
            if button.clicked() {
                ask = Some(Ask::Try);
            }
        });
    ask
}

/// Why the run went wrong, as far as its recording shows.
fn why(ui: &mut egui::Ui, runs: &mut Runs, tape: &Tape, id: u64) {
    let wrong = diagnose::went_wrong(tape);
    let title = match wrong {
        true => "Why did it fail?",
        false => "Look for trouble",
    };
    egui::CollapsingHeader::new(title)
        .id_salt("run why")
        .show(ui, |ui| {
            if !wrong {
                ui.weak("No step failed, and it ended at its goal.");
            }
            let look = ui.button("🔎 Look through the run");
            if look.on_hover_text(WHY).clicked() {
                let mut found = diagnose::reasons(tape);
                if !wrong {
                    found.retain(|r| !r.text.starts_with("Not sure"));
                }
                runs.why = Some((id, found));
            }
            let Some((_, found)) = runs.why.as_ref().filter(|(of, _)| *of == id) else {
                return;
            };
            if found.is_empty() {
                ui.weak("Nothing found.");
            }
            let mut go = None;
            for reason in found {
                ui.horizontal(|ui| {
                    if ui.link(clock(reason.t)).on_hover_text(GO_TO).clicked() {
                        go = Some(reason.t);
                    }
                    ui.add(egui::Label::new(&reason.text).wrap());
                });
            }
            if let Some(t) = go {
                runs.time = t;
                runs.in_step = false;
                runs.playing = false;
            }
        });
}

/// How the robot answered while it was driven at set speeds, by hand or by
/// a program, and those numbers for the simulation.
fn matching(
    ui: &mut egui::Ui,
    runs: &mut Runs,
    tape: &Tape,
    id: u64,
    session: &Session,
) -> Option<Ask> {
    if tape.arm {
        return None;
    }
    let mut ask = None;
    egui::CollapsingHeader::new("Match the simulation to this robot")
        .id_salt("run match")
        .show(ui, |ui| {
            ui.weak(DRIVEN);
            let measure = ui.button("📏 Measure how it answers");
            if measure.on_hover_text(MEASURE).clicked() {
                runs.matched = Some((id, calibrate::measure(tape)));
            }
            let Some((_, found)) = runs.matched.as_ref().filter(|(of, _)| *of == id) else {
                return;
            };
            let found = match found {
                Ok(found) => found,
                Err(why) => {
                    ui.colored_label(orange(), *why);
                    return;
                }
            };
            egui::Grid::new("run match")
                .num_columns(3)
                .striped(true)
                .show(ui, |ui| answers(ui, found));
            if !tape.real {
                ui.weak(SIMULATED_RUN);
            }
            let (now, robot) = (session.cfg.motors, &session.cfg.name);
            if *robot != tape.robot {
                let text = format!(
                    "This run is of \"{}\": the numbers go into the file of the chosen \
                     robot, \"{robot}\".",
                    tape.robot
                );
                ui.colored_label(orange(), text);
            }
            let new = found.apply(now);
            let button = egui::Button::new("Use these in the simulation");
            let used = ui.add_enabled(new != now, button).on_hover_text(USE);
            let used = used.on_disabled_hover_text(USED);
            if used.clicked() {
                ask = Some(Ask::Match(new));
            }
        });
    ask
}

/// The rows of what was measured: what, how much, and how sure.
fn answers(ui: &mut egui::Ui, found: &Match) {
    let sure = |e: &Estimate, close: f64| {
        let times = e.samples;
        format!("{}, {times} time(s)", e.sure(close))
    };
    if let Some(e) = &found.delay {
        let value = format!("{:.2} s", e.value);
        row3(ui, "Answers after", value, sure(e, 0.05));
    }
    match &found.speed_up {
        Some(e) => {
            let value = format!("{:.1} m/s²", e.value);
            row3(ui, "Speeds up at", value, sure(e, 0.25));
        }
        None if found.quick => {
            let text = "at once, as far as ten frames a second show".to_owned();
            row3(ui, "Speeds up", text, String::new());
        }
        None => {}
    }
    if let Some(e) = &found.ahead {
        let text = format!("{:.0} % of what it is told", 100.0 * e.value);
        row3(ui, "Goes", text, sure(e, 0.05));
    }
    if let Some(e) = &found.turn {
        let text = format!("{:.0} % of what it is told", 100.0 * e.value);
        row3(ui, "Turns", text, sure(e, 0.05));
    }
}

fn row3(ui: &mut egui::Ui, name: &str, value: String, sure: String) {
    ui.label(name);
    ui.label(value);
    ui.weak(sure);
    ui.end_row();
}

/// The timeline as a bar: a click or a drag goes to that moment. Marks show
/// where the goal changed, and in red where a step failed.
fn strip(ui: &mut egui::Ui, runs: &mut Runs, tape: &Tape, length: f64) {
    let size = egui::vec2(ui.available_width(), 22.0);
    let (area, response) = ui.allocate_exact_size(size, egui::Sense::click_and_drag());
    let rail = area.shrink2(egui::vec2(8.0, 0.0));
    if rail.width() < 1.0 {
        return;
    }
    let (left, right, mid) = (rail.left(), rail.right(), rail.center().y);
    let x_of = |t: f64| left + (t / length.max(1e-9)) as f32 * rail.width();
    let paint = ui.painter_at(area);
    let line = [egui::pos2(left, mid), egui::pos2(right, mid)];
    paint.line_segment(line, Stroke::new(3.0, Color32::from_gray(90)));
    let (top, bottom) = (area.top() + 3.0, area.bottom() - 3.0);
    for (t, what) in &tape.events {
        let color = if what.starts_with(FAILED) {
            red()
        } else {
            orange()
        };
        let x = x_of(*t);
        let mark = [egui::pos2(x, top), egui::pos2(x, bottom)];
        paint.line_segment(mark, Stroke::new(2.0, color));
    }
    let now = egui::pos2(x_of(runs.time), mid);
    paint.circle_filled(now, 6.0, ui.visuals().selection.bg_fill);
    if response.is_pointer_button_down_on()
        && let Some(at) = response.interact_pointer_pos()
    {
        let share = ((at.x - left) / rail.width()).clamp(0.0, 1.0);
        runs.time = f64::from(share) * length;
        runs.in_step = false;
    }
    let hover = response.hover_pos().map(|p| p.x);
    let close = |t: f64| hover.is_some_and(|x| (x_of(t) - x).abs() < 5.0);
    if let Some((t, what)) = tape.events.iter().find(|e| close(e.0)) {
        response.on_hover_text(format!("{}  {what}", clock(*t)));
    }
}

/// The values of `frame`, in a grid, named as in the Graphs window.
fn values(ui: &mut egui::Ui, tape: &Tape, frame: &Frame, session: &Session) {
    let angles = session.angles;
    let [x, y, z] = frame.at;
    if tape.arm {
        row(ui, "Tool at x, y, z m", format!("{x:.2}, {y:.2}, {z:.2}"));
    } else {
        row(ui, "Position x, y m", format!("{x:.2}, {y:.2}"));
        let heading = angles.show(f64::from(frame.heading).to_degrees());
        row(ui, "Heading", format!("{heading:.0}{}", angles.unit()));
    }
    if let Some([x, y, z]) = frame.goal {
        row(ui, "Goal x, y, z m", format!("{x:.2}, {y:.2}, {z:.2}"));
    }
    for (name, value) in tape.names.iter().zip(&frame.values) {
        let text = value.map_or_else(|| "none".to_owned(), |v| format!("{v:.2}"));
        row(ui, name, text);
    }
    // An arm's joints are among the values already.
    if tape.arm {
        return;
    }
    for (name, q) in tape.joints.iter().zip(&frame.joints) {
        let q = f64::from(*q);
        let text = if session.slides(name) {
            format!("{q:.3} m")
        } else {
            format!("{:.1}{}", angles.show(q.to_degrees()), angles.unit())
        };
        row(ui, name, text);
    }
}

fn row(ui: &mut egui::Ui, name: &str, value: String) {
    ui.label(name);
    ui.label(value);
    ui.end_row();
}

/// Minutes and seconds, as 1:05.
fn clock(seconds: f64) -> String {
    let all = seconds.max(0.0).round() as u64;
    format!("{}:{:02}", all / 60, all % 60)
}

/// `name` without the letters that file names cannot have.
fn safe(name: &str) -> String {
    let safe: String = name
        .chars()
        .map(|c| if NOT_IN_NAMES.contains(c) { '-' } else { c })
        .collect();
    match safe.trim() {
        "" => "run".to_owned(),
        name => name.to_owned(),
    }
}

/// Whether another run has the file `to` already. When only the letters'
/// case changes, Windows and macOS find the run's own file under the new
/// name: then only a file named exactly so is another run.
fn taken(from: &Path, to: &Path) -> bool {
    if !to.as_os_str().eq_ignore_ascii_case(from.as_os_str()) {
        return to.exists();
    }
    let (Some(folder), Some(name)) = (to.parent(), to.file_name()) else {
        return false;
    };
    let Ok(mut all) = std::fs::read_dir(folder) else {
        return false;
    };
    all.any(|e| e.is_ok_and(|e| e.file_name().as_os_str() == name))
}

/// A run's name: its file's, without ".json".
fn stem(file: &Path) -> String {
    let stem = file.file_stem().unwrap_or_default();
    stem.to_string_lossy().into_owned()
}

/// A new file in `folder` for a run in `scene`, named after the scene and
/// the time.
fn new_file(folder: &Path, scene: &str) -> PathBuf {
    let name = format!("{} {}", safe(scene), crate::sensors::stamp_now());
    let mut file = folder.join(format!("{name}.json"));
    let mut n = 2;
    while file.exists() {
        file = folder.join(format!("{name} {n}.json"));
        n += 1;
    }
    file
}

/// The runs saved in `folder`, the newest first.
fn list(folder: &Path) -> Vec<PathBuf> {
    let Ok(entries) = std::fs::read_dir(folder) else {
        return Vec::new();
    };
    let mut found: Vec<_> = entries
        .flatten()
        .map(|entry| entry.path())
        .filter(|file| file.extension().is_some_and(|e| e == "json"))
        .map(|file| (modified(&file), file))
        .collect();
    found.sort_by_key(|(when, _)| std::cmp::Reverse(*when));
    found.into_iter().map(|(_, file)| file).collect()
}

fn modified(file: &Path) -> Option<SystemTime> {
    std::fs::metadata(file).and_then(|m| m.modified()).ok()
}

/// Writes a run to `file`, whole or not at all.
fn write_tape(file: &Path, tape: &Tape) -> anyhow::Result<()> {
    if let Some(folder) = file.parent() {
        std::fs::create_dir_all(folder)?;
    }
    write_atomic(file, serde_json::to_vec(tape)?)?;
    Ok(())
}

fn read_tape(file: &Path) -> anyhow::Result<Tape> {
    let bytes = std::fs::read(file)?;
    Ok(serde_json::from_slice(&bytes)?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::{FRAC_1_SQRT_2, FRAC_PI_4};

    const STRAIGHT: [f32; 4] = [0.0, 0.0, 0.0, 1.0];
    /// A quarter turn to the left.
    const TURNED: [f32; 4] = [0.0, 0.0, FRAC_1_SQRT_2, FRAC_1_SQRT_2];

    fn frame(t: f64, x: f32, q: [f32; 4]) -> Frame {
        Frame {
            t,
            poses: vec![([x, 0.0, 0.0], q)],
            ..Frame::default()
        }
    }

    fn two_frames() -> Tape {
        let mut tape = Tape::new("AMR", "Empty", 1, false);
        tape.frames = vec![frame(0.0, 0.0, STRAIGHT), frame(1.0, 2.0, TURNED)];
        tape
    }

    #[test]
    fn between_frames_the_ghost_is_half_way() {
        let tape = two_frames();
        let mut poses = Vec::new();
        assert!(tape.poses_at(0.5, &mut poses));
        let (p, q) = poses[0];
        assert!((p[0] - 1.0).abs() < 1e-6, "{p:?}");
        let length = Vec4::from(q).length();
        assert!((length - 1.0).abs() < 1e-6, "{length}");
        // Half of the quarter turn.
        let turn = 2.0 * q[2].atan2(q[3]);
        assert!((turn - FRAC_PI_4).abs() < 1e-5, "{turn}");
    }

    #[test]
    fn poses_are_kept_small_and_come_back_the_same() {
        let mut tape = Tape::new("AMR", "Empty", 3, false);
        let mut packer = Packer::default();
        let mut wanted = Vec::new();
        for i in 0..120 {
            let base = (
                [i as f32 * 0.05, 1.0, 0.0],
                Quat::from_rotation_z(0.3).to_array(),
            );
            // The wheel turns for a while, then stops; the body never moves
            // against the base.
            let turn = Quat::from_rotation_y(i.min(60) as f32 * 0.1).to_array();
            let body = compose(base, ([0.3, 0.0, 0.2], STRAIGHT));
            let wheel = compose(base, ([0.1, 0.2, 0.05], turn));
            let mut frame = Frame {
                t: f64::from(i) * 0.1,
                poses: vec![base, body, wheel],
                ..Frame::default()
            };
            wanted.push(frame.poses.clone());
            packer.pack(&mut frame);
            assert!(frame.poses.is_empty());
            tape.frames.push(frame);
        }
        // Only the base moves once the wheel stops.
        let still = &tape.frames[70];
        assert!(!still.key && still.parts.is_empty() && still.base.is_some());
        assert_eq!(tape.frames[50].parts.len(), 2, "a key frame");
        let mut poses = Vec::new();
        for (frame, wanted) in tape.frames.iter().zip(&wanted) {
            assert!(tape.poses_at(frame.t, &mut poses));
            assert_eq!(poses.len(), 3);
            for ((p, q), (wp, wq)) in poses.iter().zip(wanted) {
                let off = Vec3::from(*p).distance(Vec3::from(*wp));
                let turn = Vec4::from(*q).dot(Vec4::from(*wq)).abs();
                assert!(off < 1e-3 && turn > 0.9999, "{off} {turn}");
            }
        }
    }

    #[test]
    fn before_the_first_frame_and_after_the_last() {
        let tape = two_frames();
        let mut poses = Vec::new();
        assert!(tape.poses_at(-1.0, &mut poses));
        assert_eq!(poses, [([0.0, 0.0, 0.0], STRAIGHT)]);
        assert!(tape.poses_at(5.0, &mut poses));
        assert_eq!(poses, [([2.0, 0.0, 0.0], TURNED)]);
        assert_eq!(tape.nearest(0.4).map(|f| f.t), Some(0.0));
        assert_eq!(tape.nearest(0.6).map(|f| f.t), Some(1.0));
        let empty = Tape::new("AMR", "Empty", 1, false);
        assert!(!empty.poses_at(0.0, &mut poses));
        assert!(empty.nearest(0.0).is_none());
    }

    #[test]
    fn a_run_keeps_one_frame_per_tenth_of_a_second() {
        let mut recorder = Recorder::new(1, 0.0, Tape::new("AMR", "Empty", 1, false));
        for step in 0..100 {
            // Several frames of the app see the same simulated time.
            for _ in 0..5 {
                let time = f64::from(step) * 0.02;
                if recorder.due(time) {
                    recorder.add(time, Frame::default());
                }
            }
        }
        assert_eq!(recorder.tape.frames.len(), 20);
        assert!((recorder.tape.length() - 1.9).abs() < 1e-9);
    }

    #[test]
    fn goals_that_programs_send_are_kept() {
        let mut recorder = Recorder::new(1, 10.0, Tape::new("AMR", "Empty", 1, true));
        let goal = |n: u32, x: f64| Some((n, [x, 0.0, 0.0], [0.0; 4]));
        let go = |x: f64| Told::Go([x, 0.0, 0.0], [0.0; 4]);
        // A goal sent before the run, while the robot rests, is old.
        recorder.hear(10.0, None, [goal(1, 9.0), None], false, 0);
        assert!(recorder.tape.told.is_empty());
        // Two goals of a program, each once.
        recorder.hear(11.0, None, [goal(2, 1.0), None], true, 0);
        recorder.hear(11.1, None, [goal(2, 1.0), None], true, 0);
        recorder.hear(12.0, None, [goal(3, 2.0), None], true, 0);
        recorder.hear(12.1, None, [goal(3, 2.0), None], true, 0);
        assert_eq!(recorder.tape.told, [(1.0, go(1.0)), (2.0, go(2.0))]);
        // It is the goal until somebody stops the robot.
        assert_eq!(recorder.aim(0), Some([2.0, 0.0, 0.0]));
        assert_eq!(recorder.aim(1), None);
        // The program started again, and counts from 1.
        recorder.hear(13.0, None, [None, None], true, 1);
        recorder.hear(14.0, None, [goal(1, 3.0), None], true, 1);
        assert_eq!(recorder.tape.told.len(), 3);
        assert_eq!(recorder.tape.told[2], (4.0, go(3.0)));
        // The same goal, seen by the session too, is kept once.
        recorder.hear(15.0, Some(go(4.0)), [goal(2, 4.0), None], true, 2);
        assert_eq!(recorder.tape.told.len(), 4);
        // Told something else: the goal sent is not the goal any more.
        recorder.hear(16.0, Some(Told::Stop), [goal(2, 4.0), None], true, 3);
        assert_eq!(recorder.aim(3), None);
    }

    #[test]
    fn a_goal_that_started_the_run_is_kept() {
        let mut recorder = Recorder::new(1, 10.0, Tape::new("AMR", "Empty", 1, true));
        let sent = [None, Some((4, [1.0, 2.0, 0.0], [0.0, 1.0, 0.0, 0.0]))];
        recorder.hear(10.0, None, sent, true, 0);
        let go = Told::Go([1.0, 2.0, 0.0], [0.0, 1.0, 0.0, 0.0]);
        assert_eq!(recorder.tape.told, [(0.0, go)]);
    }

    #[test]
    fn a_restart_ends_the_run() {
        let mut recorder = Recorder::new(3, 10.0, Tape::new("AMR", "Empty", 1, false));
        recorder.add(12.0, Frame::default());
        assert_eq!(recorder.tape.frames[0].t, 2.0);
        assert_eq!(recorder.ends(3, 12.5, 1800.0), None);
        assert_eq!(recorder.ends(4, 12.5, 1800.0), Some(RESTARTED));
        // The simulated time went back.
        assert_eq!(recorder.ends(3, 1.0, 1800.0), Some(RESTARTED));
    }

    #[test]
    fn runs_end_at_the_longest_recording() {
        let recorder = Recorder::new(1, 5.0, Tape::new("AMR", "Empty", 1, false));
        // Half an hour, as in a new app.
        assert_eq!(recorder.ends(1, 5.0 + 1799.0, 1800.0), None);
        assert_eq!(recorder.ends(1, 5.0 + 1800.0, 1800.0), Some(TOO_LONG));
        // Two minutes, as set in the settings.
        assert_eq!(recorder.ends(1, 5.0 + 119.0, 120.0), None);
        assert_eq!(recorder.ends(1, 5.0 + 120.0, 120.0), Some(TOO_LONG));
        assert_eq!(recorder.ends(2, 6.0, 120.0), Some(RESTARTED));
        assert!(too_long(120.0).starts_with("Recording ended after 2 minutes"));
    }

    #[test]
    fn the_longest_recording_stops_a_recording() {
        let mut runs = Runs::default();
        let mut robot = Robot {
            recorder: Some(Recorder::new(1, 0.0, Tape::new("AMR", "Empty", 1, false))),
            ..Robot::default()
        };
        let name = format!("robo-sim-longest-{}", std::process::id());
        let folder = std::env::temp_dir().join(name);
        let longest = 60.0;
        let mut time = 0.0;
        while let Some(recorder) = robot.recorder.as_mut() {
            if let Some(why) = recorder.ends(1, time, longest) {
                assert_eq!(why, TOO_LONG);
                runs.stop(&mut robot, &folder, &too_long(longest));
                break;
            }
            if recorder.due(time) {
                recorder.add(time, Frame::default());
            }
            time += 0.05;
        }
        assert!(robot.recorder.is_none(), "stopped");
        assert!((time - longest).abs() < 0.1, "{time}");
        assert!(runs.message.starts_with("Recording ended after 1 minutes"));
        // Saved on another thread, with the note.
        let wait = std::time::Duration::from_secs(10);
        let saved = locked(&runs.done).recv_timeout(wait);
        assert!(matches!(saved, Ok(Done::Saved(_, why)) if why == too_long(longest)));
        let _ = std::fs::remove_dir_all(&folder);
    }

    #[test]
    fn a_run_that_started_by_itself_ends_when_the_robot_rests() {
        let mut recorder = Recorder::new(1, 0.0, Tape::new("AMR", "Empty", 1, false));
        // Only for a run that started by itself.
        assert_eq!(recorder.rest(false, 1.0), None);
        recorder.auto = true;
        assert_eq!(recorder.rest(true, 1.0), None);
        assert_eq!(recorder.rest(false, 2.0), Some(0.0));
        assert_eq!(recorder.rest(false, 5.5), Some(3.5));
        assert_eq!(recorder.rest(true, 6.0), None);
    }

    #[test]
    fn only_things_that_moved_are_kept() {
        let mut kept = Vec::new();
        let still = ([1.0, 0.0, 0.25], STRAIGHT);
        let mut now = vec![(0, still), (1, still)];
        keep_moved(&mut kept, &mut now);
        assert_eq!(now.len(), 2, "all of them at first");
        let pushed = ([1.1, 0.0, 0.25], STRAIGHT);
        let jiggled = ([1.001, 0.0, 0.25], STRAIGHT);
        let mut now = vec![(0, jiggled), (1, pushed)];
        keep_moved(&mut kept, &mut now);
        assert_eq!(now, [(1, pushed)]);
        let mut now = vec![(0, still), (1, ([1.1, 0.0, 0.25], TURNED))];
        keep_moved(&mut kept, &mut now);
        assert_eq!(now.iter().map(|l| l.0).collect::<Vec<_>>(), [1]);
    }

    #[test]
    fn runs_survive_their_file() {
        let mut tape = Tape::new("AMR", "Empty", 1, false);
        tape.names = vec!["Speed m/s".into()];
        tape.events.push((0.5, format!("{FAILED}blocked")));
        tape.frames.push(Frame {
            t: 0.5,
            at: [1.0, 2.0, 0.0],
            heading: 0.5,
            poses: vec![([1.0, 2.0, 0.1], TURNED)],
            base: None,
            parts: Vec::new(),
            key: false,
            joints: vec![0.25],
            goal: Some([3.0, 4.0, 0.0]),
            values: vec![None],
            moved: Some([0.5, 0.0, 0.1]),
            doing: Some(Doing::Blocked),
            touching: true,
            silent: false,
            off: Some(0.2),
            walked: vec![[1.5, 0.25]],
            others: vec![[2.0, 1.0, 0.0, 0.5]],
            loose: vec![(2, ([0.5, 0.5, 0.25], TURNED))],
        });
        tape.real = true;
        tape.keeps_told = true;
        tape.told
            .push((0.25, Told::Drive(Some([0.5, 0.0, 0.0, 0.1]))));
        let name = format!("robo-runs-{}", std::process::id());
        let folder = std::env::temp_dir().join(name);
        let file = folder.join("Empty 2026-12-28 14-05-09.json");
        write_tape(&file, &tape).unwrap();
        let back = read_tape(&file).unwrap();
        assert_eq!((back.robot.as_str(), back.shapes), ("AMR", 1));
        assert_eq!(back.names, tape.names);
        assert_eq!(back.events, tape.events);
        let frame = &back.frames[0];
        assert_eq!(frame.poses, [([1.0, 2.0, 0.1], TURNED)]);
        assert_eq!(
            (frame.t, frame.heading, frame.goal),
            (0.5, 0.5, Some([3.0, 4.0, 0.0]))
        );
        assert!(frame.values[0].is_none());
        assert_eq!(
            (frame.moved, frame.doing),
            (Some([0.5, 0.0, 0.1]), Some(Doing::Blocked))
        );
        assert_eq!(
            (frame.touching, frame.silent, frame.off),
            (true, false, Some(0.2))
        );
        assert_eq!(frame.walked, [[1.5, 0.25]]);
        assert_eq!(frame.others, [[2.0, 1.0, 0.0, 0.5]]);
        assert_eq!(frame.loose, [(2, ([0.5, 0.5, 0.25], TURNED))]);
        assert!(back.real && back.keeps_told);
        assert_eq!(back.told, tape.told);
        assert_eq!(list(&folder), [file]);
        assert_eq!(stem(&list(&folder)[0]), "Empty 2026-12-28 14-05-09");
        std::fs::remove_dir_all(&folder).unwrap();
    }

    #[test]
    fn older_runs_are_of_the_first_robot() {
        let tape = Tape::new("AMR", "Empty", 1, false);
        let mut text = serde_json::to_value(tape).unwrap();
        for newer in ["which", "real", "keeps_told"] {
            text.as_object_mut().unwrap().remove(newer);
        }
        let old: Tape = serde_json::from_value(text).unwrap();
        assert_eq!((old.which.as_str(), old.robot_name()), ("", MAIN));
        // They kept nothing of what the robot was told: they cannot be tried.
        assert!(!old.keeps_told && old.told.is_empty() && !old.real);
        let mut tape = Tape::new("AMR", "Empty", 1, false);
        tape.which = "helper".into();
        assert_eq!(tape.robot_name(), "helper");
    }

    #[test]
    fn the_timeline_keeps_in_step_and_stops_at_the_end() {
        assert_eq!(aligned(12.5, 10.0, 60.0), 2.5);
        assert_eq!(aligned(5.0, 10.0, 60.0), 0.0);
        assert_eq!(aligned(100.0, 10.0, 60.0), 60.0);
        assert_eq!(forward(1.0, 0.5, 60.0), (1.5, true));
        // Rounding does not leave it a hair short of the end.
        let (mut time, mut playing) = (0.0, true);
        let mut steps = 0;
        while playing {
            (time, playing) = forward(time, 0.1, 1.0);
            steps += 1;
        }
        assert_eq!((time, steps), (1.0, 10));
    }

    fn route_recorder(start: f64) -> Recorder {
        let mut recorder = Recorder::new(1, start, Tape::new("AMR", "Empty", 1, false));
        recorder.tape.route = true;
        recorder
    }

    #[test]
    fn route_steps_are_marked_only_on_a_route_run() {
        let mut robot = Robot::default();
        // No route: nothing to mark.
        robot.route_step("Go to Kitchen");
        assert!(robot.route_steps.is_empty());
        // Another run that is recorded is not the route's.
        robot.recorder = Some(Recorder::new(1, 0.0, Tape::new("AMR", "Empty", 1, false)));
        robot.route_step("Go to Kitchen");
        assert!(robot.route_steps.is_empty());
        // A step right as the route starts is marked once it records.
        robot.route_started();
        robot.route_step("Go to Kitchen");
        robot.route_start = false;
        robot.recorder = Some(route_recorder(10.0));
        robot.note_route_steps(10.0);
        robot.route_step("Find the printer");
        robot.note_route_steps(12.5);
        let tape = &robot.recorder.as_ref().unwrap().tape;
        let marks = [(0.0, "Go to Kitchen"), (2.5, "Find the printer")];
        let marks = marks.map(|(t, what)| (t, what.to_owned()));
        assert_eq!(tape.events, marks);
        assert!(robot.route_steps.is_empty());
        // Its end is kept until the next frame ends the recording.
        robot.route_ended("");
        assert_eq!(robot.route_end.as_deref(), Some(""));
    }

    #[test]
    fn every_robot_records_its_own_route() {
        let mut runs = Runs::default();
        runs.route_started(MAIN);
        runs.route_started("helper");
        runs.route_step("helper", "Go to Kitchen");
        // One robot's route that ends leaves the other's alone.
        runs.route_ended(Some(MAIN), "");
        assert!(!runs.robots[MAIN].route_start);
        let helper = &runs.robots["helper"];
        assert!(helper.route_start);
        assert_eq!(helper.route_steps, ["Go to Kitchen"]);
        // A project that opens ends them all.
        runs.route_ended(None, "closed");
        assert!(!runs.robots["helper"].route_start);
    }

    #[test]
    fn a_route_run_is_kept_after_it_ended() {
        let name = format!("robo-route-runs-{}", std::process::id());
        let data = std::env::temp_dir().join(name);
        let mut runs = Runs::default();
        assert!(!runs.has_route_run(MAIN));
        let mut recorder = route_recorder(0.0);
        recorder.add(0.5, Frame::default());
        let mut robot = Robot {
            recorder: Some(recorder),
            ..Robot::default()
        };
        runs.stop(&mut robot, &data, "");
        runs.robots.insert(MAIN.to_owned(), robot);
        assert!(runs.has_route_run(MAIN));
        assert!(!runs.has_route_run("helper"));
        let route = runs.route_run(MAIN).unwrap();
        let file = route.file.clone().unwrap();
        assert!(stem(&file).starts_with("Empty route "), "{file:?}");
        // Another run on the timeline: the route's is still there to replay.
        let other = Arc::new(Tape::new("AMR", "Empty", 1, false));
        runs.choose(None, other);
        runs.open_route_run(MAIN);
        let route = runs.route_run(MAIN).unwrap().tape.clone();
        assert!(runs.shows(&route));
        assert!(runs.route_open.as_deref() == Some(MAIN) && runs.ghost);
        let saved = locked(&runs.done).recv().unwrap();
        assert!(matches!(saved, Done::Saved(..)));
        assert!(read_tape(&file).unwrap().route);
        std::fs::remove_dir_all(&data).unwrap();
    }

    #[test]
    fn the_step_now_is_the_last_one_begun() {
        let mut tape = Tape::new("AMR", "Empty", 1, false);
        tape.events = vec![
            (1.0, "Go to Kitchen".into()),
            (1.0, format!("{GOAL}x 1.00, y 2.00, z 0.00")),
            (4.0, "Find the printer".into()),
        ];
        assert_eq!(step_at(&tape, 0.5), None);
        assert_eq!(step_at(&tape, 1.0), Some("Go to Kitchen"));
        assert_eq!(step_at(&tape, 3.9), Some("Go to Kitchen"));
        assert_eq!(step_at(&tape, 9.0), Some("Find the printer"));
    }

    #[test]
    fn names_of_runs_are_safe_for_files() {
        assert_eq!(safe("Warehouse, seed 3"), "Warehouse, seed 3");
        assert_eq!(safe("a/b: c?"), "a-b- c-");
        assert_eq!(safe("  "), "run");
        assert_eq!(clock(65.2), "1:05");
    }
}
