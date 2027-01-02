//! Live measurements in the place of a simulated sensor's: this computer's
//! camera, a phone or network camera, or a ROS 2 topic. The simulated robot
//! still drives in the 3D scene; only what the sensor measures comes from
//! outside. Robots > Choose sensors offers it for each camera, laser scanner
//! and IMU of each robot, and the settings keep the choice, by robot and
//! sensor. One camera can feed several sensors: it is opened once, and each
//! of them gets the same pictures.

use crate::Options;
use crate::files::locked;
use crate::helper::{self, Helper};
use crate::panel::Files;
use crate::session::Session;
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use robo_link::{Address, Listened, Measured, Offer, Picture, SensorTopic};
use robo_msgs::{CompressedImage, Connection, RobotConfig, SensorKind};
use robo_sim::Live;
use robo_sim::live::{Feeds, Frame};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The package that the webcam helper needs.
const OPENCV: [&str; 1] = ["opencv-python"];
/// Pictures a second that a webcam or network camera sends, at most.
const RATE: &str = "15";
/// How often the workers look for something new.
const POLL: Duration = Duration::from_millis(20);
/// How often the sources are compared with the settings.
const CHECK: Duration = Duration::from_millis(300);
/// Nothing new for this long: the source is waiting.
const QUIET: Duration = Duration::from_secs(2);
/// How long topics are listened for, to list them.
const LISTEN: Duration = Duration::from_secs(3);

const ABOUT: &str = "Where its measurements come from. The robot still drives in the 3D \
                     scene; only what this sensor measures is real.";
const NEEDS_OPENCV: &str = "Robo-Sim's Python needs OpenCV for this.";
const ENTER_NEW: &str = "Enter a new one first.";
const NETWORK_HINT: &str = "The address of its MJPEG stream or snapshot picture. Phone apps \
                            show it: IP Webcam (Android): http://PHONE:8080/video, DroidCam: \
                            http://PHONE:4747/video.";
const TOPIC_HINT: &str = "Lists the topics sent through the Zenoh bridge for ROS 2: at the \
                          robot's address in Real robot > Run on the real robot when this robot \
                          speaks ROS 2, or else on this network.";
const CAMERA_DEPTH: &str = "Its depth stays simulated; the colours are real. The scene's named \
                            things are not found in a real picture.";
const CAMERA_FLAT: &str = "It measures no depth, as before. The scene's named things are not \
                           found in a real picture.";
const SCANNER_NOTE: &str = "The robot's brain maps and avoids obstacles with it too, so what it \
                            meets is the real room, not the scene. Without scans for a second, \
                            the simulated ones come back.";
const IMU_NOTE: &str = "Without readings for a second, the simulated ones come back.";
const NO_CAMERA: &str = "No camera was found. Is one plugged in, and not used by another program?";
const MADE_SCAN: &str = "This depth camera is also the robot's laser scanner, made of its middle \
                         row. A ROS 2 topic of laser scans, such as one that \
                         depthimage_to_laserscan sends, can take that scan's place.";

/// Where a sensor takes its measurements from.
#[derive(Clone, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(tag = "from", rename_all = "snake_case")]
pub enum Source {
    /// The simulation, as usual.
    #[default]
    Simulated,
    /// This computer's camera, by its number.
    Webcam { number: u32 },
    /// A phone or network camera, by the address of its pictures.
    Network { url: String },
    /// A ROS 2 topic.
    Topic { topic: String },
}

impl Source {
    /// What it is, in a few words, such as "webcam 0".
    pub fn short(&self) -> String {
        match self {
            Source::Simulated => "simulated".into(),
            Source::Webcam { number } => format!("webcam {number}"),
            Source::Network { url } => format!("network camera {}", shorter(url)),
            Source::Topic { topic } => format!("topic {topic}"),
        }
    }

    fn choice(&self) -> &'static str {
        match self {
            Source::Simulated => "Simulated",
            Source::Webcam { .. } => "This computer's camera",
            Source::Network { .. } => "A phone or network camera",
            Source::Topic { .. } => "A ROS 2 topic",
        }
    }
}

/// An address without its scheme, and not too long to show.
fn shorter(url: &str) -> String {
    let url = url.split_once("://").map_or(url, |(_, rest)| rest);
    match url.char_indices().nth(32) {
        Some((at, _)) => format!("{}…", &url[..at]),
        None => url.to_owned(),
    }
}

/// The kinds of sensors that can take measurements from outside.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Kind {
    Camera,
    Scanner,
    Imu,
}

impl Kind {
    fn word(self) -> &'static str {
        match self {
            Kind::Camera => "camera",
            Kind::Scanner => "lidar",
            Kind::Imu => "imu",
        }
    }

    fn topic(self) -> SensorTopic {
        match self {
            Kind::Camera => SensorTopic::Camera,
            Kind::Scanner => SensorTopic::Scanner,
            Kind::Imu => SensorTopic::Imu,
        }
    }

    /// Forgets what came for the sensor called `name` of the `robot`th
    /// robot.
    fn forget(self, feeds: &mut Feeds, robot: usize, name: &str) {
        match self {
            Kind::Camera => feeds.set_picture_of(robot, name, None),
            Kind::Scanner => feeds.set_scan_of(robot, name, None),
            Kind::Imu => feeds.set_imu_of(robot, None),
        }
    }
}

/// The settings' key of a sensor: its robot, kind and name.
pub fn key(robot: &str, kind: Kind, name: &str) -> String {
    format!("{robot}/{}/{name}", kind.word())
}

/// The settings' name of the `i`th robot of the scene `scene`, for `key`.
/// The first robot goes by its file `first`, as before there were several
/// robots. The others go by the scene and their name in it, which no other
/// robot has, even when robots share a file.
pub fn robot_key(first: &Path, scene: &Path, names: &[String], i: usize) -> String {
    if i == 0 {
        return crate::library::id(first);
    }
    let name = names.get(i).map_or("", |n| n.trim());
    format!("{}@{name}", crate::library::id(scene))
}

/// The start of the keys of the robot called `name` in the scene `scene`,
/// by its file name, such as "hall@amr 2/".
fn in_scene(scene: &str, name: &str) -> String {
    format!("{scene}@{}/", name.trim())
}

/// Keeps the sources of a scene's robots with them as the scene is saved:
/// `from` and `to` are the scene's file names before and after, `before`
/// and `after` the names of its robots, the first robot not among them.
/// Saved under another name, the robots take their sources along, and the
/// old file keeps its own; a scene that was there under that name loses
/// its. Saved under its own name, a robot taken out loses its sources, so
/// that one added later under its name starts without any. Returns whether
/// anything changed.
pub fn scene_saved(
    all: &mut BTreeMap<String, Source>,
    (from, to): (&str, &str),
    before: &[String],
    after: &[String],
) -> bool {
    let was = all.clone();
    let carried: Vec<(String, Source)> = (after.iter())
        .flat_map(|name| {
            let (old, new) = (in_scene(from, name), in_scene(to, name));
            let moved = move |(k, s): (&String, &Source)| {
                let sensor = k.strip_prefix(old.as_str())?;
                Some((format!("{new}{sensor}"), s.clone()))
            };
            was.iter().filter_map(moved)
        })
        .collect();
    let stays = |name: &&String| after.iter().any(|a| a.trim() == name.trim());
    let gone: Vec<String> = match from == to {
        true => (before.iter())
            .filter(|name| !stays(name))
            .map(|name| in_scene(from, name))
            .collect(),
        false => vec![format!("{to}@")],
    };
    all.retain(|key, _| !gone.iter().any(|g| key.starts_with(g.as_str())));
    all.extend(carried);
    *all != was
}

/// Forgets the sources of the robot called `name` in the scene `scene`, by
/// its file name: for a robot added under a name that one had before.
/// Returns whether it had any.
pub fn forget_robot(all: &mut BTreeMap<String, Source>, scene: &str, name: &str) -> bool {
    let start = in_scene(scene, name);
    let before = all.len();
    all.retain(|key, _| !key.starts_with(start.as_str()));
    all.len() != before
}

/// Moves the source of `robot`'s sensor of `kind` from its old name to its
/// new one. Returns whether it had one.
fn rename_sensor(
    all: &mut BTreeMap<String, Source>,
    robot: &str,
    kind: Kind,
    [old, new]: [&str; 2],
) -> bool {
    let Some(source) = all.remove(&key(robot, kind, old)) else {
        return false;
    };
    all.insert(key(robot, kind, new), source);
    true
}

/// A sensor whose measurements come from outside, as the settings say.
#[derive(Clone, Debug, PartialEq)]
struct Wanted {
    /// Its robot's number.
    robot: usize,
    kind: Kind,
    name: String,
    source: Source,
    /// A camera's picture size.
    size: [usize; 2],
}

/// One source, and the sensors that it feeds: a network camera chosen for
/// several sensors, of one robot or of several, is opened once, and each of
/// them gets the same pictures. A webcam, on a cable, and a topic feed one
/// sensor.
#[derive(Clone, Debug, PartialEq)]
struct Job {
    kind: Kind,
    source: Source,
    /// The picture size: the largest of the cameras'.
    size: [usize; 2],
    /// The sensors, by their robot's number and their name.
    sensors: Vec<(usize, String)>,
}

impl Job {
    /// Forgets what came for each of its sensors.
    fn forget(&self, feeds: &mut Feeds) {
        for (robot, name) in &self.sensors {
            self.kind.forget(feeds, *robot, name);
        }
    }

    fn feeds(&self, robot: usize, kind: Kind, name: &str) -> bool {
        let same = |(r, n): &(usize, String)| *r == robot && n == name;
        self.kind == kind && self.sensors.iter().any(same)
    }
}

/// The sources that `wanted` needs. A network camera, which only one
/// program can open, is opened once for all the sensors that want it. A
/// webcam is on the cable of one robot: it feeds the first sensor that wants
/// it, and the others keep their simulated one. A topic is listened to for
/// each sensor, at its own robot's address.
fn jobs(wanted: Vec<Wanted>) -> Vec<Job> {
    let mut jobs: Vec<Job> = Vec::new();
    for w in wanted {
        let same = match w.source {
            Source::Topic { .. } => None,
            _ => (jobs.iter_mut()).find(|j| j.kind == w.kind && j.source == w.source),
        };
        if same.is_some() && matches!(w.source, Source::Webcam { .. }) {
            continue;
        }
        match same {
            Some(job) => {
                job.size = [0, 1].map(|k| job.size[k].max(w.size[k]));
                job.sensors.push((w.robot, w.name));
            }
            None => jobs.push(Job {
                kind: w.kind,
                source: w.source,
                size: w.size,
                sensors: vec![(w.robot, w.name)],
            }),
        }
    }
    jobs
}

/// How a source does, as its worker tells.
#[derive(Clone, Debug, Default)]
struct Status {
    /// When the last measurement came.
    last: Option<Instant>,
    /// Measurements a second, lately.
    rate: f64,
    problem: Option<String>,
}

type Shared<T> = Arc<Mutex<T>>;

/// A source that runs, in a thread of its own.
struct Running {
    job: Job,
    stop: Arc<AtomicBool>,
    status: Shared<Status>,
}

/// What a worker needs.
struct Work {
    job: Job,
    stop: Arc<AtomicBool>,
    status: Shared<Status>,
    live: Live,
    data: PathBuf,
    address: Address,
    waker: Shared<Option<egui::Context>>,
}

/// Found topics, or why none were.
type Found = Shared<Option<Result<Vec<Offer>, String>>>;

/// The live sources, and what the Source choices need.
#[derive(Resource, Default)]
pub struct Sources {
    /// What the simulation uses in the place of its sensors' measurements.
    live: Live,
    running: Vec<Running>,
    checked: Option<Instant>,
    /// This computer's cameras, once listed: their numbers, and words.
    cameras: Option<Vec<(u32, String)>>,
    listing: Option<Helper>,
    list_problem: Option<String>,
    /// Topics found for a kind of sensor.
    topics: Option<(Kind, Found)>,
    /// Addresses and topics being typed, by the sensor's key.
    typing: HashMap<String, String>,
    /// Wakes the app when something new comes, so that it shows.
    waker: Shared<Option<egui::Context>>,
    /// The depth camera that is also the chosen robot's laser scanner, by
    /// its name, if one is.
    made_scan: Option<String>,
    /// The robots' names, the first one first, to say who shares a source.
    names: Vec<String>,
}

impl Drop for Sources {
    fn drop(&mut self) {
        for running in &self.running {
            running.stop.store(true, Ordering::Relaxed);
        }
    }
}

/// Starts and stops the live sources as the settings say, and lets the
/// simulation use what they measure.
pub fn update(
    mut session: ResMut<Session>,
    files: Res<Files>,
    options: Res<Options>,
    mut sources: ResMut<Sources>,
    mut contexts: EguiContexts,
) {
    let sources = &mut *sources;
    take_cameras(sources);
    let due = sources.checked.is_none_or(|at| at.elapsed() >= CHECK);
    if !due {
        return;
    }
    sources.checked = Some(Instant::now());
    sources.made_scan = made_scan(session.cfg_of(session.chosen()));
    if sources.names != session.names {
        sources.names.clone_from(&session.names);
    }
    let chosen = &files.1.live_sources;
    let idle = chosen.is_empty() && sources.running.is_empty();
    let wanted = match session.is_real() || idle {
        true => Vec::new(),
        false => {
            let robots = 0..session.names.len().max(1);
            let of = |i: usize| {
                let robot = robot_key(&options.robot, &options.scene, &session.names, i);
                wanted(session.cfg_of(i), i, &robot, chosen)
            };
            jobs(robots.flat_map(of).collect())
        }
    };
    let live = sources.live.clone();
    sources.running.retain(|running| {
        let keep = wanted.contains(&running.job);
        if !keep {
            running.stop.store(true, Ordering::Relaxed);
            live.edit(|feeds| running.job.forget(feeds));
        }
        keep
    });
    let new: Vec<Job> = (wanted.into_iter())
        .filter(|j| !sources.running.iter().any(|r| r.job == *j))
        .collect();
    let asleep = locked(&sources.waker).is_none();
    if !new.is_empty()
        && asleep
        && let Ok(ctx) = contexts.ctx_mut()
    {
        *locked(&sources.waker) = Some(ctx.clone());
    }
    for job in new {
        // A topic is listened to where its robot is.
        let i = job.sensors.first().map_or(0, |(i, _)| *i);
        let address = match job.source {
            Source::Topic { .. } => {
                let file = crate::crew::file_id_of(&session, &options, i);
                address(session.cfg_of(i), &file, &files)
            }
            _ => Address::default(),
        };
        let running = start(Work {
            job,
            stop: Arc::default(),
            status: Shared::default(),
            live: live.clone(),
            data: files.0.folder().to_owned(),
            address,
            waker: Arc::clone(&sources.waker),
        });
        sources.running.push(running);
    }
    if sources.running.is_empty() {
        return;
    }
    let attached = session.sim().live().is_some_and(|l| l.same(&live));
    if !attached && let Some((run, _)) = session.for_program() {
        run.sim.set_live(Some(live));
    }
}

/// The sensors of `cfg`, the `i`th robot's, whose measurements come from
/// outside. `robot`: the robot's settings name, see `robot_key`.
fn wanted(
    cfg: &RobotConfig,
    i: usize,
    robot: &str,
    chosen: &BTreeMap<String, Source>,
) -> Vec<Wanted> {
    let mut all = Vec::new();
    let mut add = |kind: Kind, name: &str, size: [usize; 2]| {
        if let Some(source) = chosen.get(&key(robot, kind, name))
            && *source != Source::Simulated
        {
            all.push(Wanted {
                robot: i,
                kind,
                name: name.to_owned(),
                source: source.clone(),
                size,
            });
        }
    };
    for camera in cfg.cameras().iter().filter(|c| c.connected) {
        add(Kind::Camera, &camera.name, camera.size);
    }
    for lidar in cfg.lidars().iter().filter(|l| l.connected) {
        add(Kind::Scanner, &lidar.name, [0, 0]);
    }
    if cfg.imu().is_some() {
        add(Kind::Imu, "imu", [0, 0]);
    }
    all
}

/// The depth camera that serves as the robot's laser scanner, when its file
/// has no scanner: the scanner that it makes has the camera's name.
fn made_scan(cfg: &RobotConfig) -> Option<String> {
    let made = |l: &&robo_msgs::Lidar| l.made_from == Some(SensorKind::Camera);
    cfg.lidars().iter().find(made).map(|l| l.name.clone())
}

/// Where ROS 2 topics are found: at the robot's address when it speaks
/// ROS 2 and one is saved, or else on this network.
fn address(cfg: &RobotConfig, robot: &str, files: &Files) -> Address {
    let saved = files.1.addresses.get(robot).map(|a| a.trim().to_owned());
    let ros = cfg.connection == Connection::Ros2;
    Address {
        connect: saved.filter(|a| ros && !a.is_empty()),
        listen: None,
        namespace: files.1.namespace.trim().to_owned(),
    }
}

/// Starts a worker for `work`.
fn start(work: Work) -> Running {
    let running = Running {
        job: work.job.clone(),
        stop: Arc::clone(&work.stop),
        status: Arc::clone(&work.status),
    };
    std::thread::spawn(move || {
        let result = match &work.job.source {
            Source::Simulated => Ok(()),
            Source::Webcam { number } => camera(&work, &number.to_string()),
            Source::Network { url } => camera(&work, url),
            Source::Topic { topic } => listen(&work, topic),
        };
        if let Err(e) = result {
            locked(&work.status).problem = Some(format!("{e:#}"));
        }
        put(&work, |feeds| work.job.forget(feeds));
    });
    running
}

/// Changes what the simulation uses, unless the worker was stopped:
/// after that, nothing it brings may stay.
fn put(work: &Work, change: impl FnOnce(&mut Feeds)) {
    work.live.edit(|feeds| {
        if !work.stop.load(Ordering::Relaxed) {
            change(feeds);
        }
    });
}

/// Counts what came, and wakes the app to show it.
fn arrived(work: &Work) {
    let mut status = locked(&work.status);
    let now = Instant::now();
    if let Some(last) = status.last {
        let gap = now.duration_since(last).as_secs_f64().max(1e-3);
        status.rate = 0.8 * status.rate + 0.2 / gap;
    }
    status.last = Some(now);
    status.problem = None;
    drop(status);
    if let Some(ctx) = locked(&work.waker).as_ref() {
        ctx.request_repaint();
    }
}

/// Shows the pictures of this computer's camera `source`, or of a network
/// camera at that address, through the webcam helper.
fn camera(work: &Work, source: &str) -> anyhow::Result<()> {
    let [width, height] = work.job.size.map(|v| v.clamp(1, 1024));
    let args = [
        "capture".to_owned(),
        source.to_owned(),
        width.to_string(),
        height.to_string(),
        RATE.to_owned(),
    ];
    let mut helper = Helper::start("webcam", &args, &work.data)?;
    while !work.stop.load(Ordering::Relaxed) {
        if let Some(jpeg) = newest_frame(helper.take()) {
            match frame_of(jpeg) {
                Ok(frame) => {
                    show(work, frame);
                    arrived(work);
                }
                Err(e) => locked(&work.status).problem = Some(format!("{e:#}")),
            }
        }
        if helper.ended() {
            let problem = helper.problem();
            let problem = problem.unwrap_or_else(|| "The camera stopped.".into());
            anyhow::bail!("{problem}");
        }
        if let Some(problem) = helper.problem() {
            locked(&work.status).problem = Some(problem);
        }
        std::thread::sleep(POLL);
    }
    helper.stop();
    Ok(())
}

/// Shows `frame` in each camera that the worker feeds, the same picture in
/// all of them.
fn show(work: &Work, frame: Frame) {
    let frame = Arc::new(frame);
    put(work, |feeds| {
        for (robot, name) in &work.job.sensors {
            feeds.set_picture_of(*robot, name, Some(Arc::clone(&frame)));
        }
    });
}

/// The bytes of the newest picture among `messages`: older ones are not
/// worth unpacking.
fn newest_frame(messages: Vec<helper::Message>) -> Option<Vec<u8>> {
    let mut frames = messages.into_iter().filter(|m| m.head["kind"] == "frame");
    frames.next_back().map(|m| m.data)
}

/// Unpacks a JPEG picture.
fn frame_of(jpeg: Vec<u8>) -> anyhow::Result<Frame> {
    let image = CompressedImage {
        format: "jpeg".into(),
        data: jpeg,
        ..Default::default()
    };
    Ok(frame(Picture::from_compressed(&image)?))
}

fn frame(picture: Picture) -> Frame {
    Frame {
        width: picture.width,
        height: picture.height,
        rgba: picture.rgba,
    }
}

/// Uses what comes on a ROS 2 topic.
fn listen(work: &Work, topic: &str) -> anyhow::Result<()> {
    let listened = Listened::open(&work.address, topic, work.job.kind.topic())?;
    let sensors = &work.job.sensors;
    while !work.stop.load(Ordering::Relaxed) {
        match listened.take() {
            Some(Measured::Picture(Ok(picture))) => {
                show(work, frame(picture));
                arrived(work);
            }
            Some(Measured::Picture(Err(e))) => {
                locked(&work.status).problem = Some(format!("{e:#}"));
            }
            Some(Measured::Scan(scan)) => {
                put(work, |feeds| {
                    for (robot, name) in sensors {
                        feeds.set_scan_of(*robot, name, Some(scan.clone()));
                    }
                });
                arrived(work);
            }
            Some(Measured::Imu(imu)) => {
                put(work, |feeds| {
                    for (robot, _) in sensors {
                        feeds.set_imu_of(*robot, Some((*imu).clone()));
                    }
                });
                arrived(work);
            }
            None => {}
        }
        std::thread::sleep(POLL);
    }
    Ok(())
}

/// Takes the list of this computer's cameras, once the helper sent it.
fn take_cameras(sources: &mut Sources) {
    let Some(helper) = &mut sources.listing else {
        return;
    };
    let messages = helper.take();
    let listed = messages.iter().find(|m| m.head["kind"] == "cameras");
    if let Some(listed) = listed {
        sources.cameras = Some(cameras_of(&listed.head));
        sources.listing = None;
    } else if helper.ended() {
        sources.list_problem = helper.problem();
        sources.listing = None;
    }
}

/// The cameras in the helper's list: their numbers, and words about them.
fn cameras_of(head: &Value) -> Vec<(u32, String)> {
    let list = head["list"].as_array().into_iter().flatten();
    let camera = |c: &Value| {
        let number = u32::try_from(c["index"].as_u64()?).ok()?;
        let [w, h] = ["width", "height"].map(|k| c[k].as_u64().unwrap_or(0));
        Some((number, format!("Camera {number}, {w} x {h}")))
    };
    list.filter_map(camera).collect()
}

// In Choose sensors --------------------------------------------------------------

/// What the Source choice of Choose sensors needs.
pub struct Choosing<'a> {
    pub sources: &'a mut Sources,
    pub files: &'a mut Files,
    /// The robot, as the settings know it: see `robot_key`.
    pub robot: String,
    /// The robot's file, by its name, whose saved address has its topics.
    pub file: String,
    /// The robot speaks ROS 2, so its topics are at its saved address.
    pub ros: bool,
    /// The number of the robot whose sensors are shown.
    pub chosen_robot: usize,
}

impl Choosing<'_> {
    fn chosen(&self, kind: Kind, name: &str) -> Source {
        let all = &self.files.1.live_sources;
        let chosen = all.get(&key(&self.robot, kind, name));
        chosen.cloned().unwrap_or_default()
    }

    /// Keeps `source` in the settings, which starts or stops it soon.
    fn choose(&mut self, kind: Kind, name: &str, source: Source) {
        let key = key(&self.robot, kind, name);
        let all = &mut self.files.1.live_sources;
        match source {
            Source::Simulated => all.remove(&key),
            source => all.insert(key, source),
        };
        self.files.0.save_settings(&self.files.1);
        self.sources.checked = None;
    }

    /// Carries the source of the sensor called `old` over to its new name,
    /// as it is renamed.
    pub fn renamed(&mut self, kind: Kind, old: &str, new: &str) {
        let all = &mut self.files.1.live_sources;
        let mut moved = rename_sensor(all, &self.robot, kind, [old, new]);
        // A depth camera's scan goes by the camera's name.
        if kind == Kind::Camera && self.sources.made_scan.as_deref() == Some(old) {
            moved |= rename_sensor(all, &self.robot, Kind::Scanner, [old, new]);
        }
        if moved {
            self.files.0.save_settings(&self.files.1);
            self.sources.checked = None;
        }
    }

    fn running(&self, kind: Kind, name: &str) -> Option<&Running> {
        let robot = self.chosen_robot;
        (self.sources.running.iter()).find(|r| r.job.feeds(robot, kind, name))
    }

    fn status(&self, kind: Kind, name: &str) -> Option<Status> {
        let running = self.running(kind, name)?;
        Some(locked(&running.status).clone())
    }

    /// The other sensors that the same source feeds, such as "'front' of
    /// amr 2", if any.
    fn shared(&self, kind: Kind, name: &str) -> Option<String> {
        let robot = self.chosen_robot;
        let sensors = &self.running(kind, name)?.job.sensors;
        let others: Vec<String> = (sensors.iter())
            .filter(|(r, n)| (*r, n.as_str()) != (robot, name))
            .map(|sensor| self.sensor_name(sensor))
            .collect();
        (!others.is_empty()).then(|| others.join(", "))
    }

    /// A sensor by its name, and its robot's if the scene has several, such
    /// as "'front' of amr 2".
    fn sensor_name(&self, (robot, name): &(usize, String)) -> String {
        match self.sources.names.get(*robot) {
            Some(owner) if self.sources.names.len() > 1 => format!("'{name}' of {owner}"),
            _ => format!("'{name}'"),
        }
    }

    /// Why a webcam chosen for this sensor feeds it not: another sensor has
    /// it, as a webcam is on the cable of one robot.
    fn taken(&self, kind: Kind, name: &str) -> Option<String> {
        let source = self.chosen(kind, name);
        if !matches!(source, Source::Webcam { .. }) || self.running(kind, name).is_some() {
            return None;
        }
        let same = |r: &&Running| r.job.kind == kind && r.job.source == source;
        let running = self.sources.running.iter().find(same)?;
        let owner = running.job.sensors.first()?;
        Some(format!(
            "{} is the live feed of {} already. A camera on a cable is on one robot: \
             choose another camera, or a phone or network camera, which several sensors \
             can share.",
            source.short(),
            self.sensor_name(owner)
        ))
    }
}

/// A badge beside the sensor's name while its measurements come from
/// outside, such as "Live: webcam 0".
pub fn badge(ui: &mut egui::Ui, choosing: &Choosing<'_>, kind: Kind, name: &str) {
    let source = choosing.chosen(kind, name);
    if source == Source::Simulated {
        return;
    }
    let status = choosing.status(kind, name).unwrap_or_default();
    let fresh = fresh(&status);
    let taken = choosing.taken(kind, name);
    let (colour, tip) = match status.problem {
        _ if fresh => (ui.visuals().selection.bg_fill, ABOUT.to_owned()),
        _ if taken.is_some() => (ui.visuals().warn_fg_color, taken.unwrap_or_default()),
        Some(problem) => (ui.visuals().error_fg_color, problem),
        None => (ui.visuals().warn_fg_color, waiting(kind).to_owned()),
    };
    let text = egui::RichText::new(format!("Live: {}", source.short())).color(colour);
    ui.label(text).on_hover_text(tip);
}

/// Whether something came lately.
fn fresh(status: &Status) -> bool {
    status.last.is_some_and(|at| at.elapsed() < QUIET)
}

fn waiting(kind: Kind) -> &'static str {
    match kind {
        Kind::Camera => "Waiting for pictures…",
        Kind::Scanner => "Waiting for scans…",
        Kind::Imu => "Waiting for readings…",
    }
}

/// Where the sensor's measurements come from, to choose, with what that
/// source needs. `depth`: a camera that measures depth. A depth camera that
/// is also the robot's laser scanner offers a source for its scan too.
pub fn choose(ui: &mut egui::Ui, choosing: &mut Choosing<'_>, kind: Kind, name: &str, depth: bool) {
    choose_one(ui, choosing, kind, name, depth);
    let scans = choosing.sources.made_scan.as_deref() == Some(name);
    if kind == Kind::Camera && depth && scans {
        ui.add_space(4.0);
        ui.label(egui::RichText::new("Its laser scan").strong());
        ui.weak(MADE_SCAN);
        choose_one(ui, choosing, Kind::Scanner, name, false);
    }
}

/// Where one kind of the sensor's measurements come from, to choose.
fn choose_one(ui: &mut egui::Ui, choosing: &mut Choosing<'_>, kind: Kind, name: &str, depth: bool) {
    let now = choosing.chosen(kind, name);
    let key = key(&choosing.robot, kind, name);
    let id = egui::Id::new(("live_pending", &key));
    let mut picked = None;
    ui.horizontal(|ui| {
        ui.label("Source").on_hover_text(ABOUT);
        let mut offered = vec![Source::Simulated];
        if kind == Kind::Camera {
            offered.push(Source::Webcam { number: 0 });
            offered.push(Source::Network { url: String::new() });
        }
        offered.push(Source::Topic {
            topic: String::new(),
        });
        let pending = ui.ctx().data(|d| d.get_temp::<Source>(id));
        let shown = pending.as_ref().unwrap_or(&now);
        egui::ComboBox::from_id_salt(("live_source", &key))
            .width(200.0)
            .selected_text(shown.choice())
            .show_ui(ui, |ui| {
                for source in offered {
                    let same = std::mem::discriminant(&source) == std::mem::discriminant(shown);
                    if ui.selectable_label(same, source.choice()).clicked() && !same {
                        picked = Some(source);
                    }
                }
            });
        badge(ui, choosing, kind, name);
    });
    match picked {
        // An address or topic is typed first, and used once it is given.
        Some(source @ (Source::Network { .. } | Source::Topic { .. })) => {
            choosing.choose(kind, name, Source::Simulated);
            choosing.sources.typing.remove(&key);
            choosing.sources.topics = None;
            ui.ctx().data_mut(|d| d.insert_temp(id, source));
        }
        Some(source) => {
            ui.ctx().data_mut(|d| d.remove::<Source>(id));
            choosing.choose(kind, name, source);
        }
        None => {}
    }
    // The choice made, until an address or topic is given for it.
    let pending = ui.ctx().data(|d| d.get_temp::<Source>(id));
    let shown = match (&now, pending) {
        (Source::Simulated, Some(pending)) => pending,
        _ => now.clone(),
    };
    let given = match &shown {
        Source::Simulated => return,
        Source::Webcam { number } => webcam(ui, choosing, (kind, name), *number),
        Source::Network { url } => network(ui, choosing, (kind, name), url),
        Source::Topic { topic } => topic_field(ui, choosing, (kind, name), topic),
    };
    if given {
        ui.ctx().data_mut(|d| d.remove::<Source>(id));
    }
    if let Some(taken) = choosing.taken(kind, name) {
        ui.colored_label(ui.visuals().warn_fg_color, taken);
    } else if now != Source::Simulated {
        status_line(ui, choosing, kind, name);
        if let Some(others) = choosing.shared(kind, name) {
            let text = format!(
                "The same {} also go to {others}: the camera is opened once.",
                what(kind)
            );
            ui.weak(text);
        }
    }
    let note = match kind {
        Kind::Camera if depth => CAMERA_DEPTH,
        Kind::Camera => CAMERA_FLAT,
        Kind::Scanner => SCANNER_NOTE,
        Kind::Imu => IMU_NOTE,
    };
    ui.weak(note);
}

/// How the source does: how much comes, or what went wrong.
fn status_line(ui: &mut egui::Ui, choosing: &Choosing<'_>, kind: Kind, name: &str) {
    let status = choosing.status(kind, name).unwrap_or_default();
    if fresh(&status) {
        let what = what(kind);
        ui.label(format!("Live: {:.0} {what} a second.", status.rate));
    } else if let Some(problem) = &status.problem {
        ui.colored_label(ui.visuals().error_fg_color, problem);
    } else {
        ui.weak(waiting(kind));
    }
}

/// What a kind of sensor measures, such as "pictures".
fn what(kind: Kind) -> &'static str {
    match kind {
        Kind::Camera => "pictures",
        Kind::Scanner => "scans",
        Kind::Imu => "readings",
    }
}

/// Whether the webcam helper can run: OpenCV is in Robo-Sim's Python. If
/// not, offers to install it.
fn has_opencv(ui: &mut egui::Ui, data: &Path) -> bool {
    if helper::busy() {
        ui.horizontal(|ui| {
            ui.spinner();
            ui.label(helper::installing().unwrap_or_default());
        });
        return false;
    }
    match helper::missing(&OPENCV, data) {
        None => {
            helper::checking(ui);
            return false;
        }
        Some(missing) if missing.is_empty() => return true,
        Some(_) => {}
    }
    ui.label(NEEDS_OPENCV);
    if helper::own_ready(data) {
        let button = ui.button("Install OpenCV");
        let tip = "Installs opencv-python, about 60 MB.";
        if button.on_hover_text(tip).clicked() {
            helper::install(&OPENCV, data);
        }
    } else {
        ui.weak(helper::SET_UP_FIRST);
    }
    if let Some(said) = helper::installing() {
        ui.weak(said);
    }
    false
}

/// Which of this computer's cameras. Returns whether one was chosen.
fn webcam(ui: &mut egui::Ui, choosing: &mut Choosing<'_>, sensor: (Kind, &str), now: u32) -> bool {
    let data = choosing.files.0.folder().to_owned();
    if !has_opencv(ui, &data) {
        return false;
    }
    let sources = &mut *choosing.sources;
    let mut picked = None;
    ui.horizontal(|ui| {
        ui.label("Camera");
        let listed = sources.cameras.clone().unwrap_or_default();
        let words = |n: u32| match listed.iter().find(|(m, _)| *m == n) {
            Some((_, words)) => words.clone(),
            None => format!("Camera {n}"),
        };
        egui::ComboBox::from_id_salt(("live_webcam", sensor.1))
            .width(180.0)
            .selected_text(words(now))
            .show_ui(ui, |ui| {
                let numbers: Vec<u32> = match listed.is_empty() {
                    true => (0..4).collect(),
                    false => listed.iter().map(|(n, _)| *n).collect(),
                };
                for n in numbers {
                    if ui.selectable_label(n == now, words(n)).clicked() {
                        picked = Some(n);
                    }
                }
            });
        if sources.listing.is_some() {
            ui.spinner();
        } else if ui
            .button("Look for cameras")
            .on_hover_text("Lists this computer's cameras. It takes a few seconds.")
            .clicked()
        {
            sources.list_problem = None;
            match Helper::start("webcam", &["list".to_owned()], &data) {
                Ok(helper) => sources.listing = Some(helper),
                Err(e) => sources.list_problem = Some(format!("{e:#}")),
            }
        }
    });
    if sources.cameras.as_ref().is_some_and(Vec::is_empty) {
        ui.weak(NO_CAMERA);
    }
    if let Some(problem) = &sources.list_problem {
        ui.colored_label(ui.visuals().error_fg_color, problem);
    }
    if let Some(number) = picked.filter(|n| *n != now) {
        choosing.choose(sensor.0, sensor.1, Source::Webcam { number });
    }
    true
}

/// The address of a phone or network camera. Returns whether it was given.
fn network(
    ui: &mut egui::Ui,
    choosing: &mut Choosing<'_>,
    sensor: (Kind, &str),
    now: &str,
) -> bool {
    let data = choosing.files.0.folder().to_owned();
    if !has_opencv(ui, &data) {
        return false;
    }
    let hint = "http://192.168.1.20:8080/video";
    let given = typed(ui, choosing, sensor, now, hint);
    ui.weak(NETWORK_HINT);
    let Some(url) = given else {
        return false;
    };
    choosing.choose(sensor.0, sensor.1, Source::Network { url });
    true
}

/// The ROS 2 topic, with the topics found to choose from. Returns whether
/// one was given.
fn topic_field(
    ui: &mut egui::Ui,
    choosing: &mut Choosing<'_>,
    sensor: (Kind, &str),
    now: &str,
) -> bool {
    let (kind, name) = sensor;
    let hint = match kind {
        Kind::Camera => "camera/image_raw",
        Kind::Scanner => "scan",
        Kind::Imu => "imu",
    };
    let mut given = typed(ui, choosing, sensor, now, hint);
    let address = Address {
        connect: (choosing.files.1.addresses.get(&choosing.file))
            .map(|a| a.trim().to_owned())
            .filter(|a| choosing.ros && !a.is_empty()),
        listen: None,
        namespace: choosing.files.1.namespace.trim().to_owned(),
    };
    let sources = &mut *choosing.sources;
    let found = match &sources.topics {
        Some((of, found)) if *of == kind => Some(locked(found).clone()),
        _ => None,
    };
    ui.horizontal(|ui| {
        if matches!(found, Some(None)) {
            ui.spinner();
            ui.label("Listening for topics…");
        } else if ui.button("Find topics").on_hover_text(TOPIC_HINT).clicked() {
            let out = Found::default();
            let write = Arc::clone(&out);
            std::thread::spawn(move || {
                let topics = robo_link::sensor_topics(&address, kind.topic(), LISTEN);
                *locked(&write) = Some(topics.map_err(|e| format!("{e:#}")));
            });
            sources.topics = Some((kind, out));
        }
    });
    match found.flatten() {
        Some(Ok(topics)) if topics.is_empty() => {
            ui.weak("No topic of this kind was found. Is the Zenoh bridge running?");
        }
        Some(Ok(topics)) => {
            for offer in topics {
                let text = format!("{}  ({})", offer.topic, offer.kind);
                if ui.selectable_label(offer.topic == now, text).clicked() {
                    given = Some(offer.topic);
                }
            }
        }
        Some(Err(problem)) => {
            ui.colored_label(ui.visuals().error_fg_color, problem);
        }
        None => {}
    }
    let Some(topic) = given else {
        return false;
    };
    choosing
        .sources
        .typing
        .remove(&key(&choosing.robot, kind, name));
    choosing.choose(kind, name, Source::Topic { topic });
    true
}

/// A field for an address or topic. Returns it once it is given: on Enter,
/// or with Use.
fn typed(
    ui: &mut egui::Ui,
    choosing: &mut Choosing<'_>,
    (kind, name): (Kind, &str),
    now: &str,
    hint: &str,
) -> Option<String> {
    let key = key(&choosing.robot, kind, name);
    let text = (choosing.sources.typing.entry(key)).or_insert_with(|| now.to_owned());
    let mut given = None;
    ui.horizontal(|ui| {
        let field = egui::TextEdit::singleline(text)
            .hint_text(hint)
            .desired_width(260.0);
        let field = ui.add(field);
        crate::text_menu::menu(&field, true);
        let entered = field.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
        let ready = !text.trim().is_empty() && text.trim() != now;
        let button = ui.add_enabled(ready, egui::Button::new("Use"));
        let used = button.on_disabled_hover_text(ENTER_NEW).clicked();
        if ready && (entered || used) {
            given = Some(text.trim().to_owned());
        }
    });
    given
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_settings_keep_the_sources() {
        let mut settings = crate::library::Settings::default();
        let sources = [
            Source::Webcam { number: 1 },
            Source::Network {
                url: "http://phone:8080/video".into(),
            },
            Source::Topic {
                topic: "scan".into(),
            },
        ];
        for (i, source) in sources.iter().enumerate() {
            let key = key("amr", Kind::Camera, &format!("s{i}"));
            settings.live_sources.insert(key, source.clone());
        }
        let text = toml::to_string(&settings).unwrap();
        let back: crate::library::Settings = toml::from_str(&text).unwrap();
        assert_eq!(back.live_sources, settings.live_sources);
        assert_eq!(back.live_sources["amr/camera/s0"], sources[0]);
        // Settings from before have none.
        let old: crate::library::Settings = toml::from_str("welcomed = true").unwrap();
        assert!(old.live_sources.is_empty());
    }

    #[test]
    fn only_sensors_with_a_source_of_their_own_are_wanted() -> anyhow::Result<()> {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let cfg = RobotConfig::load(format!("{root}/robots/amr.toml"))?;
        let camera = cfg.cameras().first().map(|c| c.name.clone());
        let lidar = cfg.lidars().first().map(|l| l.name.clone());
        let mut chosen = BTreeMap::new();
        if let Some(camera) = &camera {
            let source = Source::Webcam { number: 0 };
            chosen.insert(key("amr", Kind::Camera, camera), source);
        }
        if let Some(lidar) = &lidar {
            chosen.insert(key("amr", Kind::Scanner, lidar), Source::Simulated);
            let topic = Source::Topic {
                topic: "scan".into(),
            };
            chosen.insert(key("other", Kind::Scanner, lidar), topic);
        }
        let wanted = wanted(&cfg, 0, "amr", &chosen);
        let names: Vec<&str> = wanted.iter().map(|w| w.name.as_str()).collect();
        let expected: Vec<&str> = camera.iter().map(String::as_str).collect();
        assert_eq!(names, expected);
        if let Some(w) = wanted.first() {
            assert_eq!((w.kind, w.size), (Kind::Camera, cfg.cameras()[0].size));
        }
        Ok(())
    }

    #[test]
    fn a_depth_camera_that_scans_offers_its_scan() -> anyhow::Result<()> {
        let amr = include_str!("../../../robots/amr.toml");
        assert_eq!(made_scan(&RobotConfig::parse(amr)?), None);
        let text = RobotConfig::change(amr, "type.mobile", "lidar", "[]")?;
        let camera = "{ name = \"front\", position = [0.3, 0.0, 0.3], depth = true, scan = true }";
        let text = RobotConfig::change(&text, "type.mobile", "camera", camera)?;
        let cfg = RobotConfig::parse(&text)?;
        assert_eq!(made_scan(&cfg).as_deref(), Some("front"));
        // Its live scan is wanted by the camera's name, as the scanner has it.
        let topic = Source::Topic {
            topic: "scan".into(),
        };
        let chosen = BTreeMap::from([(key("amr", Kind::Scanner, "front"), topic)]);
        let wanted = wanted(&cfg, 0, "amr", &chosen);
        assert_eq!(wanted.len(), 1);
        let w = &wanted[0];
        assert_eq!((w.kind, w.name.as_str()), (Kind::Scanner, "front"));
        Ok(())
    }

    #[test]
    fn each_robot_has_sources_of_its_own() -> anyhow::Result<()> {
        let names = ["main", "amr 2", "amr 3"].map(String::from);
        let first = Path::new("/robots/amr.toml");
        let scene = Path::new("/scenes/hall.toml");
        let keys: Vec<String> = (0..3).map(|i| robot_key(first, scene, &names, i)).collect();
        // The first robot's settings are as before several robots.
        assert_eq!(keys, ["amr", "hall@amr 2", "hall@amr 3"]);
        // Two robots of the same file each have their own source.
        let cfg = RobotConfig::parse(include_str!("../../../robots/amr.toml"))?;
        let camera = cfg.cameras().first().map_or("camera", |c| c.name.as_str());
        let lidar = cfg.lidars()[0].name.clone();
        let topic = Source::Topic {
            topic: "robot3/scan".into(),
        };
        let chosen = BTreeMap::from([
            (key(&keys[1], Kind::Scanner, &lidar), Source::Simulated),
            (key(&keys[2], Kind::Scanner, &lidar), topic.clone()),
        ]);
        assert!(wanted(&cfg, 1, &keys[1], &chosen).is_empty());
        let third = wanted(&cfg, 2, &keys[2], &chosen);
        assert_eq!(third.len(), 1);
        assert_eq!((third[0].robot, &third[0].source), (2, &topic));
        // A webcam, on a cable, feeds the first robot that wants it; a
        // network camera is opened once, for both; topics are listened to
        // for each sensor.
        let webcam = |robot: usize, size: [usize; 2]| Wanted {
            robot,
            kind: Kind::Camera,
            name: camera.to_owned(),
            source: Source::Webcam { number: 0 },
            size,
        };
        let scan = |robot: usize| Wanted {
            robot,
            kind: Kind::Scanner,
            name: lidar.clone(),
            source: topic.clone(),
            size: [0, 0],
        };
        let phone = |robot: usize, size: [usize; 2]| Wanted {
            source: Source::Network {
                url: "http://phone:8080/video".into(),
            },
            ..webcam(robot, size)
        };
        let all = vec![
            webcam(0, [320, 240]),
            scan(1),
            webcam(2, [640, 200]),
            scan(2),
            phone(1, [320, 240]),
            phone(2, [640, 200]),
        ];
        let jobs = jobs(all);
        assert_eq!(jobs.len(), 4);
        let cable = &jobs[0];
        assert_eq!(cable.size, [320, 240]);
        assert!(cable.feeds(0, Kind::Camera, camera));
        assert!(!cable.feeds(2, Kind::Camera, camera));
        let shared = &jobs[3];
        assert_eq!(shared.size, [640, 240]);
        let fed: Vec<usize> = shared.sensors.iter().map(|(r, _)| *r).collect();
        assert_eq!(fed, [1, 2]);
        assert!(jobs[..3].iter().all(|j| j.sensors.len() == 1));
        Ok(())
    }

    #[test]
    fn robots_keep_their_sources_as_the_scene_is_saved() {
        let webcam = Source::Webcam { number: 0 };
        let topic = Source::Topic {
            topic: "scan".into(),
        };
        let phone = Source::Webcam { number: 1 };
        let start = BTreeMap::from([
            (key("amr", Kind::Camera, "front"), webcam.clone()),
            (key("hall@amr 2", Kind::Camera, "front"), webcam.clone()),
            (key("hall@amr 3", Kind::Scanner, "lidar"), topic.clone()),
            (key("yard@amr 2", Kind::Imu, "imu"), phone),
        ]);
        let names = |all: &[&str]| all.iter().map(|&n| n.to_owned()).collect::<Vec<_>>();
        let both = names(&["amr 2", "amr 3"]);
        // Saved as it was: nothing changes.
        let mut all = start.clone();
        assert!(!scene_saved(&mut all, ("hall", "hall"), &both, &both));
        assert_eq!(all, start);
        // Taking out the first of the others leaves the next its own, and
        // the first robot's.
        let one = names(&["amr 3"]);
        assert!(scene_saved(&mut all, ("hall", "hall"), &both, &one));
        let left: Vec<&str> = all.keys().map(String::as_str).collect();
        let expected = [
            "amr/camera/front",
            "hall@amr 3/lidar/lidar",
            "yard@amr 2/imu/imu",
        ];
        assert_eq!(left, expected);
        // Saved under another name, the robots take their sources along, the
        // old scene keeps its own, and the scene that was there loses its.
        let mut all = start.clone();
        assert!(scene_saved(&mut all, ("hall", "yard"), &both, &both));
        assert_eq!(all[&key("yard@amr 2", Kind::Camera, "front")], webcam);
        assert_eq!(all[&key("yard@amr 3", Kind::Scanner, "lidar")], topic);
        assert!(!all.contains_key(&key("yard@amr 2", Kind::Imu, "imu")));
        assert_eq!(all[&key("hall@amr 2", Kind::Camera, "front")], webcam);
        assert_eq!(all[&key("amr", Kind::Camera, "front")], webcam);
        // A robot added under a name that one had starts without sources.
        assert!(forget_robot(&mut all, "hall", "amr 2"));
        assert!(!all.contains_key(&key("hall@amr 2", Kind::Camera, "front")));
        assert!(!forget_robot(&mut all, "hall", "amr 2"));
        // A renamed sensor keeps its source.
        let mut all = start.clone();
        assert!(rename_sensor(
            &mut all,
            "amr",
            Kind::Camera,
            ["front", "rear"]
        ));
        assert_eq!(all[&key("amr", Kind::Camera, "rear")], webcam);
        assert!(!all.contains_key(&key("amr", Kind::Camera, "front")));
        assert!(!rename_sensor(
            &mut all,
            "amr",
            Kind::Scanner,
            ["front", "rear"]
        ));
    }

    #[test]
    fn the_newest_frame_is_kept() {
        let message = |kind: &str, data: &[u8]| helper::Message {
            head: serde_json::json!({ "kind": kind }),
            data: data.to_vec(),
        };
        let messages = vec![
            message("frame", b"old"),
            message("frame", b"new"),
            message("open", b""),
        ];
        assert_eq!(newest_frame(messages), Some(b"new".to_vec()));
        assert_eq!(newest_frame(Vec::new()), None);
    }

    #[test]
    fn reads_the_list_of_cameras() {
        let head = serde_json::json!({
            "kind": "cameras",
            "list": [{"index": 0, "width": 640, "height": 480}, {"name": "no number"}],
        });
        assert_eq!(cameras_of(&head), [(0, "Camera 0, 640 x 480".to_owned())]);
    }

    #[test]
    fn long_addresses_are_shortened() {
        assert_eq!(Source::Webcam { number: 2 }.short(), "webcam 2");
        let url = "http://192.168.100.200:8080/video/with/a/long/path";
        assert_eq!(shorter(url), "192.168.100.200:8080/video/with/…");
        assert_eq!(shorter("http://phone/video"), "phone/video");
    }
}
