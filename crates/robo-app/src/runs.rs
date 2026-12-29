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
mod diagnose;
mod replay;
mod told;

use crate::files::{locked, write_atomic};
use crate::library::Graphics;
use crate::lighter::simplify;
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
use std::f32::consts::FRAC_PI_2;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Instant, SystemTime};
use told::{Listener, Seen, Senders, Sent, Told};

/// Seconds between two frames of a run.
const EVERY: f64 = 0.1;
/// The longest run, in seconds: half an hour.
const LONGEST: f64 = 1800.0;
/// Seconds that the robot rests before a run that started by itself ends.
const REST: f64 = 3.0;
/// How fast a run can play.
const SPEEDS: [f64; 4] = [0.5, 1.0, 2.0, 5.0];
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
const EVERY_RUN: &str = "Starts recording by itself when the robot is sent somewhere or a \
                         program starts, and stops a few seconds after the robot rests";
const OPEN: &str = "Show this run on the timeline";
const GHOST: &str = "A see-through copy of the robot as it was then, and the way it went, in \
                     the 3D view";
const IN_STEP: &str = "The ghost is as many seconds into its run as the live robot is into \
                       its own, to compare the two side by side";
const BOXES: &str = "This run was recorded with another robot shape: the ghost is drawn as \
                     boxes.";
const NOT_HERE: &str = "which is not in this scene: the ghost is drawn as boxes.";
const GO_TO: &str = "Go to this moment";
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
                   Robot → Faults still work on top of them.";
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
const TOO_LONG: &str = "Recording ended, as runs are 30 minutes long at most.";
const OTHER_ROBOT: &str = "Recording ended, as another robot was chosen.";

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
    /// Where each of the robot's shapes is.
    pub poses: Vec<ShapePose>,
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
        let (a, b) = (&self.frames[a].poses, &self.frames[b].poses);
        out.extend(a.iter().zip(b).map(|(a, b)| between(*a, *b, share)));
        true
    }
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
    /// The session that it is of, and the robot, by its number.
    generation: u32,
    robot: usize,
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
    tape: Tape,
}

impl Recorder {
    fn new(generation: u32, start: f64, tape: Tape) -> Self {
        Self {
            generation,
            robot: 0,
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
            tape,
        }
    }

    /// Why the run ends at `time` in session `generation`, with robot
    /// `chosen`, if it does: the simulation started again, another robot
    /// was chosen, or the run is long enough.
    fn ends(&self, generation: u32, chosen: usize, time: f64) -> Option<&'static str> {
        let back = self.last.is_some_and(|last| time < last - 1e-9);
        if generation != self.generation || back {
            Some(RESTARTED)
        } else if chosen != self.robot {
            Some(OTHER_ROBOT)
        } else if time - self.start >= LONGEST - 1e-9 {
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

    fn add(&mut self, time: f64, frame: Frame) {
        self.last = Some(time);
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

/// What another thread did with a file.
enum Done {
    /// Saved, after the run ended for this reason.
    Saved(PathBuf, String),
    Opened(PathBuf, Arc<Tape>),
    Failed(String),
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

/// The Runs window: recording, the saved runs, and the one on the timeline.
#[derive(Resource)]
pub struct Runs {
    recorder: Option<Recorder>,
    chosen: Option<Chosen>,
    count: u64,
    /// Where the timeline is, in seconds of the chosen run.
    time: f64,
    playing: bool,
    speed: f64,
    ghost: bool,
    in_step: bool,
    /// Record each run by itself.
    every_run: bool,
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
    /// When the live run started, on the live clock.
    live_start: f64,
    /// The session seen last, and whether the robot had something to do.
    seen: Option<u32>,
    busy: bool,
    /// A real robot has no simulated time: its clock starts here.
    opened: Instant,
    /// The run of a real robot that is being tried in the simulation.
    trying: Option<replay::Try>,
    /// What was found in a run, by its id: why it went wrong, and how the
    /// robot answers.
    why: Option<(u64, Vec<Reason>)>,
    matched: Option<(u64, Result<Match, &'static str>)>,
}

impl Default for Runs {
    fn default() -> Self {
        let (send, done) = mpsc::channel();
        Self {
            recorder: None,
            chosen: None,
            count: 0,
            time: 0.0,
            playing: false,
            speed: 1.0,
            ghost: true,
            in_step: false,
            every_run: false,
            saved: Vec::new(),
            listed: false,
            editing: None,
            message: String::new(),
            send,
            done: Mutex::new(done),
            live_start: 0.0,
            seen: None,
            busy: false,
            opened: Instant::now(),
            trying: None,
            why: None,
            matched: None,
        }
    }
}

impl Runs {
    /// The live clock, in seconds: the simulated time, or for a real robot
    /// the time since the app started.
    fn clock(&self, session: &Session) -> f64 {
        if session.is_real() {
            self.opened.elapsed().as_secs_f64()
        } else {
            session.sim().time()
        }
    }

    /// Starts recording, at `now` on the live clock. `drive` is how fast the
    /// robot is driven now, by hand or by a program, if it is.
    fn start(&mut self, session: &Session, now: f64, auto: bool, drive: Option<[f64; 4]>) {
        let chosen = session.chosen();
        let shapes = session.sim().robot_shapes_of(chosen).len();
        let (robot, scene) = (&session.cfg.name, &session.scene_name);
        let mut tape = Tape::new(robot, scene, shapes, session.is_arm());
        if let Some(name) = session.names.get(chosen) {
            tape.which.clone_from(name);
        }
        tape.real = session.is_real();
        tape.keeps_told = true;
        let mut recorder = Recorder::new(session.generation, now, tape);
        recorder.robot = chosen;
        recorder.auto = auto;
        recorder.failures = session.failures;
        // What it does already, such as the goal that started the run.
        let (listener, told) = Listener::new(&seen(session, drive));
        recorder.listener = listener;
        recorder.tape.told.extend(told.map(|told| (0.0, told)));
        self.recorder = Some(recorder);
        self.live_start = now;
        self.message.clear();
    }

    /// Ends the recording, if there is one, for the reason `why`. The run
    /// is chosen, to look at at once, and saved on another thread. A try
    /// ends with it, and the run that it tried stays on the timeline, to
    /// compare.
    fn stop(&mut self, data: &Path, why: &str) {
        let tried = self.trying.take().is_some();
        let Some(recorder) = self.recorder.take() else {
            return;
        };
        if recorder.tape.frames.is_empty() {
            self.message = "Nothing was recorded.".into();
            return;
        }
        let file = new_file(&data.join(FOLDER), &recorder.tape.scene);
        let tape = Arc::new(recorder.tape);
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

    /// Ends the try, if there is one, for the reason `why`, and saves its
    /// run.
    fn end_try(&mut self, data: &Path, why: &str) {
        if self.recorder.is_some() {
            self.stop(data, why);
        } else if self.trying.take().is_some() {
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
            }
        }
    }
}

/// Notes when the live run starts, and records a frame of the run being
/// recorded every tenth of a second. Starts and ends runs that are recorded
/// by themselves.
fn record(
    mut runs: ResMut<Runs>,
    session: Res<Session>,
    programs: Res<Programs>,
    chats: Res<Chats>,
    files: Res<Files>,
) {
    let runs = &mut *runs;
    let data = files.0.folder();
    let session = &*session;
    let drive = driven(session, &programs, &chats);
    let now = runs.clock(session);
    // Another session: started again, another robot or scene, or a real
    // robot.
    if runs.seen != Some(session.generation) {
        runs.seen = Some(session.generation);
        runs.live_start = now;
        runs.busy = false;
    }
    let (generation, chosen) = (session.generation, session.chosen());
    let recorder = runs.recorder.as_ref();
    if let Some(why) = recorder.and_then(|r| r.ends(generation, chosen, now)) {
        runs.stop(data, why);
    }
    // The simulation went back in time.
    if now < runs.live_start {
        runs.live_start = now;
    }
    let busy = programs.runs()
        || session.goal.is_some()
        || session.is_moving()
        || session.busy()
        || session.queued() > 0;
    if busy && !runs.busy && runs.recorder.is_none() {
        // The live run starts now.
        runs.live_start = now;
        if runs.every_run {
            runs.start(session, now, true, drive);
        }
    }
    runs.busy = busy;
    let rested = runs.recorder.as_mut().and_then(|r| r.rest(busy, now));
    if rested.is_some_and(|seconds| seconds >= REST) {
        runs.stop(data, "");
        return;
    }
    let Some(recorder) = &mut runs.recorder else {
        return;
    };
    // What it is told, in every frame, so as not to miss a short one. A
    // program, the AI or a chat app may send a real robot a goal that the
    // session does not see.
    let told = recorder.listener.hear(&seen(session, drive));
    let robot = recorder.robot;
    let sent = [programs.goal_by_program(robot), chats.goal(robot)];
    recorder.hear(now, told, sent, busy, session.orders);
    if !recorder.due(now) {
        return;
    }
    let mut frame = frame_now(session, &mut recorder.tape);
    if frame.goal.is_none() {
        frame.goal = recorder.aim(session.orders);
        // A goal that a program sent is shown until the robot rests there.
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
            recorder.note(now, format!("Goal: x {x:.2}, y {y:.2}, z {z:.2}"));
        }
    }
    if session.failures != recorder.failures {
        recorder.failures = session.failures;
        let why = session.error.as_deref().unwrap_or("it could not go on");
        recorder.note(now, format!("{FAILED}{why}"));
    }
    // Why it found no way, when its brain says.
    let blocked = frame.doing == Some(Doing::Blocked);
    let reason = session.view.reason.as_deref().filter(|_| blocked);
    if reason != recorder.blocked.as_deref() {
        recorder.blocked = reason.map(str::to_owned);
        if let Some(why) = reason {
            recorder.note(now, format!("{BLOCKED}{why}"));
        }
    }
    if frame.silent != recorder.silent {
        recorder.silent = frame.silent;
        let what = match frame.silent {
            true => SILENT_NOW,
            false => HEARD_AGAIN,
        };
        recorder.note(now, what.to_owned());
    }
    recorder.add(now, frame);
}

/// What can be seen now of what the chosen robot is told, driven at
/// `drive`.
fn seen(session: &Session, drive: Option<[f64; 4]>) -> Seen<'_> {
    Seen {
        orders: session.orders,
        goal: session.goal,
        mission: &session.mission,
        drive,
    }
}

/// How fast the chosen robot is told to drive now, if it is: by hand, or
/// else by a program or a chat app. Ahead, sideways and up in m/s, and
/// turning in rad/s.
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

/// The robot now, as a frame of `tape`. The names of values and joints that
/// the run did not have yet are taken in.
fn frame_now(session: &Session, tape: &mut Tape) -> Frame {
    let (sim, chosen) = (session.sim(), session.chosen());
    let history = &session.history;
    if tape.names.is_empty() {
        tape.names.clone_from(&history.names);
    }
    if tape.joints.is_empty() {
        let names = session.joints.iter().map(|j| j.0.clone());
        tape.joints = names.collect();
    }
    // Only while the graphs measure the same as at the start.
    let values = match history.last() {
        Some((_, values)) if history.names == tape.names => {
            let value = |v: &f64| v.is_finite().then_some(*v as f32);
            values.iter().map(value).collect()
        }
        _ => Vec::new(),
    };
    let pose = sim.pose_of(chosen);
    let tool = sim.tool_point_of(chosen).filter(|_| tape.arm);
    let real = session.is_real();
    let moved = session.odom.as_ref().map(|o| {
        let (v, w) = (o.twist.linear, o.twist.angular);
        [v[0] as f32, v[1] as f32, w[2] as f32]
    });
    let heard = session.real_robot().and_then(|r| r.silence);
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
        poses: sim.poses_of(chosen),
        joints: session.joints.iter().map(|(_, q)| *q as f32).collect(),
        goal: session.goal.map(|g| g.position.map(|v| v as f32)),
        values,
        moved,
        doing: Doing::of(session.view.state),
        touching: !real && sim.robot_touches_obstacle_of(chosen),
        silent: heard.is_some_and(|s| s > SILENT),
        off,
    }
}

/// Moves the timeline on while it plays, or keeps it in step with the live
/// robot. Takes in the runs that other threads saved or read.
fn play(mut runs: ResMut<Runs>, session: Res<Session>, show: Res<Show>, time: Res<Time<Real>>) {
    let runs = &mut *runs;
    runs.take_done();
    if !show.runs {
        // Listed again when the window opens.
        runs.listed = false;
    }
    let Some(length) = runs.chosen.as_ref().map(|c| c.tape.length()) else {
        return;
    };
    if runs.in_step {
        let live = runs.clock(&session);
        runs.time = aligned(live, runs.live_start, length);
        runs.playing = false;
    } else if runs.playing {
        let by = time.delta_secs_f64() * runs.speed;
        (runs.time, runs.playing) = forward(runs.time, by, length);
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
    show: Res<Show>,
    files: Res<Files>,
    mut ghost: Local<Ghost>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut drawings: ResMut<Assets<GizmoAsset>>,
    mut places: Query<&mut Transform>,
    mut gizmos: Gizmos,
) {
    let ghost = &mut *ghost;
    let shown = (runs.chosen.as_ref()).filter(|_| runs.ghost && show.runs);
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
    let sim = session.sim();
    let range = sim.robot_shapes_of(robot);
    let all = sim.visuals();
    let visuals = all.into_iter().skip(range.start).take(range.len());
    visuals
        .map(|v| {
            let (vertices, triangles) = match graphics {
                Graphics::Light => simplify(v.vertices, v.triangles, MOST_TRIANGLES),
                Graphics::Full => (v.vertices, v.triangles),
            };
            meshes.add(mesh(vertices, triangles))
        })
        .collect()
}

/// What the Runs window asks for, which changes the simulation.
enum Ask {
    Try,
    StopTry,
    /// Write these into the chosen robot's file, measured from the run.
    Match(Motors),
}

/// The inside of the Runs window, which docks.
pub fn tab(
    InMut(ui): InMut<egui::Ui>,
    mut runs: ResMut<Runs>,
    mut session: ResMut<Session>,
    options: Res<Options>,
    files: Res<Files>,
    (programs, chats): (Res<Programs>, Res<Chats>),
) {
    let runs = &mut *runs;
    let data = files.0.folder();
    let drive = driven(&session, &programs, &chats);
    recording(ui, runs, &session, data, drive);
    ui.separator();
    if !runs.listed {
        runs.listed = true;
        runs.saved = list(&data.join(FOLDER));
    }
    saved(ui, runs);
    ui.separator();
    match timeline(ui, runs, &session) {
        Some(Ask::Try) => {
            if let Some(chosen) = &runs.chosen {
                let tape = chosen.tape.clone();
                let file = chosen.file.as_deref();
                let name = file.map_or_else(|| "the run".into(), stem);
                replay::begin(runs, &mut session, tape, name);
            }
        }
        Some(Ask::StopTry) => {
            session.stop();
            runs.end_try(data, "The try was stopped.");
        }
        Some(Ask::Match(motors)) => {
            // Into the file that the chosen robot is made from: every robot
            // made from it answers the same, as they are the same kind. A
            // real robot's is the file that it was connected with.
            let real = session.real_file_of(session.chosen());
            let file = match real {
                Some(file) => Ok(file.to_owned()),
                None => crate::crew::file_of(&session, &options),
            };
            match file.and_then(|file| calibrate::write(&file, &motors)) {
                // A real robot keeps going as it is. Back in the simulation,
                // which reads the robot files again, it applies.
                Ok(()) if session.is_real() => runs.message = MATCHED_REAL.into(),
                Ok(()) => {
                    crate::properties::restart_keeping_notice(&mut session, &options);
                    runs.message = MATCHED.into();
                }
                Err(e) => runs.message = format!("The robot's file was not changed: {e:#}"),
            }
        }
        None => {}
    }
}

/// Record and Stop, and what happened last.
fn recording(
    ui: &mut egui::Ui,
    runs: &mut Runs,
    session: &Session,
    data: &Path,
    drive: Option<[f64; 4]>,
) {
    let recorded = runs.recorder.as_ref().map(|r| r.tape.length());
    ui.horizontal(|ui| {
        if let Some(length) = recorded {
            let stop = ui.button(RichText::new("⏹ Stop").color(orange()));
            ui.label(format!("Recording: {}", clock(length)));
            if stop.clicked() {
                runs.stop(data, "");
            }
        } else {
            let record = ui.button(RichText::new("⏺ Record this run").strong());
            if record.on_hover_text(RECORD).clicked() {
                let now = runs.clock(session);
                runs.start(session, now, false, drive);
            }
        }
    });
    let every = ui.checkbox(&mut runs.every_run, "Record every run");
    every.on_hover_text(EVERY_RUN);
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
        let text = if runs.playing {
            "⏸ Pause"
        } else {
            "▶ Play"
        };
        let play = ui.add_enabled(!runs.in_step, egui::Button::new(text));
        if play.clicked() {
            // At the end, it plays from the start again.
            if !runs.playing && runs.time >= length {
                runs.time = 0.0;
            }
            runs.playing = !runs.playing;
        }
        let start = egui::Button::new("⏮ From the start");
        if ui.add_enabled(!runs.in_step, start).clicked() {
            runs.time = 0.0;
        }
        ui.label("Speed");
        for speed in SPEEDS {
            let on = (runs.speed - speed).abs() < 1e-6;
            let text = RichText::new(format!("{speed}×"));
            if ui.selectable_label(on, text).clicked() {
                runs.speed = speed;
            }
        }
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
        egui::CollapsingHeader::new("Goals and failed steps")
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
    if let Some(frame) = tape.nearest(runs.time) {
        egui::Grid::new("run values")
            .num_columns(2)
            .striped(true)
            .show(ui, |ui| values(ui, &tape, frame, session));
    }
    tried.or(matched)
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
            let now = &session.cfg.name;
            if *now != tape.robot {
                let text = format!(
                    "The run is of \"{}\", and the chosen robot is \"{now}\".",
                    tape.robot
                );
                ui.colored_label(orange(), text);
            }
            if runs.recorder.is_some() {
                ui.weak("Stop the recording first.");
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
        assert_eq!(recorder.ends(3, 0, 12.5), None);
        assert_eq!(recorder.ends(4, 0, 12.5), Some(RESTARTED));
        // The simulated time went back.
        assert_eq!(recorder.ends(3, 0, 1.0), Some(RESTARTED));
        // A recording keeps to the robot it started with.
        assert_eq!(recorder.ends(3, 1, 12.5), Some(OTHER_ROBOT));
    }

    #[test]
    fn runs_end_after_half_an_hour() {
        let recorder = Recorder::new(1, 5.0, Tape::new("AMR", "Empty", 1, false));
        assert_eq!(recorder.ends(1, 0, 5.0 + LONGEST - 1.0), None);
        assert_eq!(recorder.ends(1, 0, 5.0 + LONGEST), Some(TOO_LONG));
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
    fn runs_survive_their_file() {
        let mut tape = Tape::new("AMR", "Empty", 1, false);
        tape.names = vec!["Speed m/s".into()];
        tape.events.push((0.5, format!("{FAILED}blocked")));
        tape.frames.push(Frame {
            t: 0.5,
            at: [1.0, 2.0, 0.0],
            heading: 0.5,
            poses: vec![([1.0, 2.0, 0.1], TURNED)],
            joints: vec![0.25],
            goal: Some([3.0, 4.0, 0.0]),
            values: vec![None],
            moved: Some([0.5, 0.0, 0.1]),
            doing: Some(Doing::Blocked),
            touching: true,
            silent: false,
            off: Some(0.2),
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

    #[test]
    fn names_of_runs_are_safe_for_files() {
        assert_eq!(safe("Warehouse, seed 3"), "Warehouse, seed 3");
        assert_eq!(safe("a/b: c?"), "a-b- c-");
        assert_eq!(safe("  "), "run");
        assert_eq!(clock(65.2), "1:05");
    }
}
