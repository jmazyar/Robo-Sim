//! What the robot's sensors measure, in up to four views side by side: its
//! cameras, depth, thermal cameras, laser scanners from above, and 3D points
//! that the mouse turns. A simulated robot gets them from the simulation, also
//! when its file has no such sensors, and a real robot from its topics. Boxes
//! show what the robot's detection sees in a simulated camera's picture, and
//! each view saves what it shows, once or as a recording.

use crate::real::{PictureView, RealWindow};
use crate::session::{RealRobot, Session};
use crate::theme::orange;
use crate::{Options, Show};
use bevy::prelude::*;
use bevy_egui::egui;
use egui::{Color32, RichText};
use robo_link::{Cloud, Picture};
use robo_msgs::{
    LaserScan, Pose, RobotConfig, RobotKind, Sensor, SensorInfo, SensorKind, first_connected,
};
use serde::{Deserialize, Serialize};
use std::f32::consts::FRAC_PI_2;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, PoisonError, mpsc};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// How often a simulated sensor measures, and real points are placed.
const EVERY: Duration = Duration::from_millis(250);
/// More points than this are not drawn.
const MOST_DRAWN: usize = 20_000;
/// Why no more views can be added.
const FULL_VIEWS: &str = "As many views as fit are shown: close one first.";
/// Why a real robot's head does not move from here.
const HEAD_STILL: &str = "The app only watches this head. It moves when the robot file says \
                          command = true for it and Let it drive is chosen.";
/// Why nothing more installs.
const BUSY_INSTALLING: &str = "Wait: Python packages are being installed.";
/// The most views side by side.
const MOST_TILES: usize = 4;
/// A window that was not drawn for this long is closed or behind another,
/// so nothing is measured for it.
const UNSEEN: Duration = Duration::from_secs(1);
const SCAN_COLOUR: Color32 = Color32::from_rgb(255, 90, 60);
/// The box around what a running program or step looks for.
const SOUGHT: Color32 = Color32::from_rgb(255, 140, 0);
/// The nearest that a picture or points come.
const MOST_ZOOM: f32 = 20.0;
/// The least room for a view: with less, the window scrolls.
const LEAST_TILE: egui::Vec2 = egui::vec2(160.0, 180.0);
/// The room between views.
const GAP: f32 = 8.0;
/// Things that fewer pixels show are not recognized, as by robosim.Names(),
/// which programs use to see in a simulation.
const SMALLEST: usize = 30;
/// The folder in Robo-Sim's data folder where pictures and recordings go.
const CAPTURES: &str = "captures";
/// A recording keeps at most one frame in this time: 10 a second.
const RECORD_EVERY: Duration = Duration::from_millis(100);
/// A recording stops by itself after this many frames, five minutes at 10
/// a second,
const MOST_FRAMES: usize = 3000;
/// or after about this many bytes of pictures or points.
const MOST_BYTES: usize = 2_000_000_000;

/// What a view shows.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum View {
    #[default]
    Camera,
    Depth,
    Thermal,
    /// A laser scanner's scan, from above.
    Scan,
    /// 3D points, which the mouse turns.
    Cloud,
    /// Where satellite positioning, a compass and a barometer put it.
    Position,
    /// Which of its touch sensors touch something.
    Touch,
    /// A camera's labelled picture: each kind of thing in its own colour.
    Labels,
    /// What a radar sees, from above.
    Radar,
    /// What its gas sensors smell and its microphone hears.
    Air,
    /// Which pixels of an event camera got brighter or darker.
    Events,
    /// Its battery and its wheel encoders.
    Power,
}

impl View {
    const ALL: [View; 12] = [
        Self::Camera,
        Self::Depth,
        Self::Labels,
        Self::Events,
        Self::Thermal,
        Self::Scan,
        Self::Radar,
        Self::Cloud,
        Self::Position,
        Self::Touch,
        Self::Air,
        Self::Power,
    ];

    fn name(self) -> &'static str {
        match self {
            Self::Camera => "Camera",
            Self::Depth => "Depth",
            Self::Thermal => "Thermal",
            Self::Scan => "Laser scan",
            Self::Cloud => "3D points",
            Self::Position => "Position",
            Self::Touch => "Touch",
            Self::Labels => "Labels",
            Self::Radar => "Radar",
            Self::Air => "Gas, sound and force",
            Self::Events => "Events",
            Self::Power => "Battery and wheels",
        }
    }

    /// The kind of sensor that it shows. None for a readout of several.
    fn kind(self) -> Option<SensorKind> {
        match self {
            Self::Camera | Self::Depth | Self::Labels => Some(SensorKind::Camera),
            Self::Thermal => Some(SensorKind::Thermal),
            Self::Scan => Some(SensorKind::Lidar),
            Self::Cloud => Some(SensorKind::Lidar3d),
            Self::Position | Self::Touch | Self::Radar | Self::Air => None,
            Self::Events | Self::Power => None,
        }
    }

    /// Whether it shows numbers and words, not a picture or points.
    fn reads(self) -> bool {
        matches!(self, Self::Position | Self::Touch | Self::Air | Self::Power)
    }
}

/// One view of the Sensors window: what it shows, and of which sensor.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
struct Tile {
    view: View,
    /// The sensor's name in the robot's file. Empty: the first connected one
    /// of its kind, or the one that the simulation makes up without any.
    sensor: String,
}

impl Tile {
    fn label(&self) -> String {
        match self.sensor.as_str() {
            "" => self.view.name().to_owned(),
            name => format!("{}: {name}", self.view.name()),
        }
    }
}

/// A point to draw: x ahead, y left and z up from the robot, in metres, and
/// its colour.
type Dot = ([f32; 3], Color32);

/// How the 3D points are turned, in radians, how near they are, and how far
/// they are moved from the middle, as a share of the view's shorter side.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Orbit {
    yaw: f32,
    pitch: f32,
    zoom: f32,
    pan: egui::Vec2,
}

impl Orbit {
    /// Seen from behind the robot and a little above.
    const BEHIND: Self = Self {
        yaw: 0.0,
        pitch: 0.6,
        zoom: 1.0,
        pan: egui::Vec2::ZERO,
    };
    /// Seen from above, with ahead up.
    const ABOVE: Self = Self {
        yaw: 0.0,
        pitch: FRAC_PI_2,
        zoom: 1.0,
        pan: egui::Vec2::ZERO,
    };

    /// Nearer by `factor`, keeping still what is `from_middle` points away
    /// from the middle of a view whose shorter side is `side` points.
    fn zoom_at(&mut self, factor: f32, from_middle: egui::Vec2, side: f32) {
        let zoom = (self.zoom * factor).clamp(0.2, MOST_ZOOM);
        let f = zoom / self.zoom;
        self.pan = from_middle * (1.0 - f) / side.max(1.0) + self.pan * f;
        self.zoom = zoom;
    }
}

/// How near a picture is, and which part of it shows: its middle, from 0 to
/// 1 across and down. Zoom 1 shows all of it.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Lens {
    zoom: f32,
    middle: egui::Vec2,
}

impl Default for Lens {
    fn default() -> Self {
        Self {
            zoom: 1.0,
            middle: egui::vec2(0.5, 0.5),
        }
    }
}

impl Lens {
    /// The part of the picture that shows, from 0 to 1.
    fn uv(self) -> egui::Rect {
        let span = egui::Vec2::splat(1.0 / self.zoom);
        egui::Rect::from_center_size(self.middle.to_pos2(), span)
    }

    /// Nearer by `factor`, keeping still the spot `at` of the view, from 0
    /// to 1 across and down.
    fn zoom_at(&mut self, factor: f32, at: egui::Vec2) {
        let uv = self.uv();
        let spot = uv.min.to_vec2() + at * uv.size();
        self.zoom = (self.zoom * factor).clamp(1.0, MOST_ZOOM);
        let span = 1.0 / self.zoom;
        self.middle = spot + (egui::Vec2::splat(0.5) - at) * span;
        self.keep_inside();
    }

    /// Moved with the mouse by `by`, a share of the view's size.
    fn pan(&mut self, by: egui::Vec2) {
        self.middle -= by / self.zoom;
        self.keep_inside();
    }

    /// Only the picture shows, nothing beside it.
    fn keep_inside(&mut self) {
        let half = 0.5 / self.zoom;
        let low = egui::Vec2::splat(half);
        let high = egui::Vec2::splat(1.0 - half);
        self.middle = self.middle.max(low).min(high);
    }
}

impl Default for Orbit {
    fn default() -> Self {
        Self::BEHIND
    }
}

/// The simulated camera's picture with its colours and distances, which
/// simulation it was, and where the robot stood.
type Looked = (u32, Arc<Picture>, Pose);

/// What one view shows, and how.
#[derive(Default)]
struct Shown {
    /// What it shows, once measured.
    of: Option<Tile>,
    /// What a readout shows: what is measured, and its value.
    readout: Vec<(String, String)>,
    picture: Option<Arc<Picture>>,
    /// What it measured, in the world, for the 3D view. z is up.
    points: Arc<Vec<[f32; 3]>>,
    /// The points to draw, at most MOST_DRAWN, and how far the farthest is.
    dots: Arc<Vec<Dot>>,
    reach: f32,
    /// Why there is nothing to show.
    problem: Option<String>,
    texture: PictureView,
    /// The simulation when it was measured: while it stays the same, so
    /// does what is measured.
    moment: Option<Moment>,
    /// Points clicked in the picture, to measure between: where in the
    /// picture, from 0 to 1, and where in front of the camera, in metres.
    marks: Vec<([f32; 2], [f32; 3])>,
    /// The last click put a mark, which a double click takes back.
    marked: bool,
    /// How near the picture is, and which part of it shows.
    lens: Lens,
    /// How the points are turned, or the scan moved, and how near they are.
    orbit: Orbit,
    drawn: Option<Drawn>,
    /// What the robot's detection sees in the picture, as programs get it.
    things: Vec<Spotted>,
    /// The boxes around what it sees are not drawn.
    hide_things: bool,
    /// A picture being saved, and then where it went.
    saving: Option<Inbox<Result<PathBuf, String>>>,
    note: Option<Note>,
    recording: Option<Recording>,
    /// The last recording, once stopped.
    recorded: Option<Recorded>,
    /// The number of the robot whose sensor it shows: the chosen one, or
    /// while it records, the one that it records, also once another robot
    /// is chosen.
    robot: usize,
    /// What an Events view's camera saw last, to tell what changed since.
    events: robo_sim::EventMemory,
}

/// Something that the robot's detection sees in a picture, as `see` and
/// `find` get it in a simulation: its name, the pixels around it (left,
/// top, and just past its right and bottom), and how far it is, where the
/// camera measures that.
#[derive(Clone, Debug, PartialEq)]
struct Spotted {
    name: String,
    area: [usize; 4],
    metres: Option<f32>,
}

/// The things that programs recognize in a simulated picture, with how far
/// they are: those that at least SMALLEST pixels show.
fn spotted(things: &[robo_sim::Thing], metres: &[f32], width: usize) -> Vec<Spotted> {
    (things.iter())
        .filter(|t| t.pixels >= SMALLEST)
        .map(|t| Spotted {
            name: t.name.clone(),
            area: t.area,
            metres: distance(t.area, metres, width),
        })
        .collect()
}

/// How far the thing in `area` of a picture `width` pixels wide is, as a
/// program's Thing measures it: the middle one of the distances in the
/// middle of its box. None without distances.
fn distance(area: [usize; 4], metres: &[f32], width: usize) -> Option<f32> {
    let height = metres.len() / width.max(1);
    if width == 0 || height == 0 {
        return None;
    }
    let [left, top, right, bottom] = area;
    let (left, right) = (left.min(width - 1), right.clamp(1, width));
    let (top, bottom) = (top.min(height - 1), bottom.clamp(1, height));
    let du = right.saturating_sub(left) / 4;
    let dv = bottom.saturating_sub(top) / 4;
    let (first, last) = (left + du, right.saturating_sub(du).max(left + du + 1));
    let mut near: Vec<f32> = Vec::new();
    for v in top + dv..bottom.saturating_sub(dv).max(top + dv + 1) {
        let row = metres.get(v * width + first..v * width + last);
        near.extend(row.unwrap_or_default().iter().copied().filter(|d| *d > 0.0));
    }
    near.sort_by(f32::total_cmp);
    near.get(near.len() / 2).copied()
}

/// Points as drawn last, and for what: they are drawn again only when they,
/// the turn or the room for them change.
type Drawn = (Arc<Vec<Dot>>, Orbit, egui::Rect, egui::Shape);

/// What the Sensors window shows, and the points for the 3D view.
#[derive(Resource, Default)]
pub struct Seen {
    /// What each view shows, as chosen. Empty: one camera view.
    tiles: Vec<Tile>,
    shown: Vec<Shown>,
    /// The 3D view leaves the points out.
    pub hide_points: bool,
    /// What the first view with points measured, in the world. z is up.
    pub points: Arc<Vec<[f32; 3]>>,
    /// So that the depth display looks only once.
    camera: Option<Looked>,
    /// When it was last due to measure.
    made: Option<Instant>,
    /// When the window was drawn last.
    looked: Option<Instant>,
    /// When the points last changed.
    changed: Option<Instant>,
    /// The mouse was over the window when it was drawn last.
    mouse: bool,
    /// Robo-Sim's data folder, where pictures and recordings are saved.
    data: PathBuf,
    /// A real pan-tilt head's name, and the pan and tilt that it is to turn
    /// to, in degrees, while that waits for Move.
    head_goal: Option<(String, [f64; 2])>,
}

impl Seen {
    /// When the points last changed, while the window measures them. Out of
    /// sight it measures nothing, so its points would stay where the robot
    /// was: then there are none.
    pub fn changed(&self) -> Option<Instant> {
        let measures = self.looked.is_some_and(|at| at.elapsed() < UNSEEN);
        self.changed.filter(|_| measures)
    }

    /// The mouse is over the Sensors window, which may be docked in front of
    /// the 3D view: the view then leaves the mouse alone, so a click, a drag
    /// or the wheel there neither sends the robot nor moves the view.
    pub fn has_mouse(&self) -> bool {
        self.mouse
    }

    /// The simulated camera's newest picture, with where the robot stood, if
    /// the window measured one in this simulation.
    pub(crate) fn camera(&self, session: &Session) -> Option<(&Arc<Picture>, &Pose)> {
        let (generation, picture, pose) = self.camera.as_ref()?;
        (*generation == session.generation).then_some((picture, pose))
    }
}

/// The simulated world at one moment. Measuring it again gives the same as
/// long as this stays the same, such as while the robot rests.
#[derive(Clone, PartialEq)]
pub(crate) struct Moment {
    generation: u32,
    /// The robot whose sensors measure.
    robot: usize,
    time: f64,
    /// The simulation's count of what may have moved: the same, and nothing
    /// moved.
    moves: u64,
    /// How many live readings came, so that a live picture shows while the
    /// robot rests.
    live: u64,
}

impl Moment {
    /// Of the chosen robot.
    pub(crate) fn of(session: &Session) -> Self {
        Self::of_robot(session, session.chosen())
    }

    /// Of the `robot`th robot.
    fn of_robot(session: &Session, robot: usize) -> Self {
        let sim = session.sim();
        Self {
            generation: session.generation,
            robot,
            time: sim.time(),
            moves: sim.moves(),
            live: sim.live().map_or(0, robo_sim::Live::count),
        }
    }
}

/// Measures what the views show, while the window is open and in sight.
pub fn update(session: Res<Session>, show: Res<Show>, mut seen: ResMut<Seen>) {
    if !show.sensors {
        if seen.made.is_some() {
            closed(&mut seen);
        }
        return;
    }
    let seen = &mut *seen;
    // Behind another window, it measures nothing.
    if seen.looked.is_none_or(|at| at.elapsed() >= UNSEEN) {
        return;
    }
    if seen.tiles.is_empty() {
        seen.tiles.push(Tile::default());
    }
    seen.shown.resize_with(seen.tiles.len(), Shown::default);
    let due = seen.made.is_none_or(|at| at.elapsed() >= EVERY);
    let real = session.real_robot().is_some() && !session.is_practice();
    let (chosen, robots) = (session.chosen(), session.names.len());
    let (mut measured, mut camera) = (false, None);
    for (tile, shown) in seen.tiles.iter().zip(&mut seen.shown) {
        // A view shows the chosen robot's sensor, and one that records goes
        // on with its own robot when another one is chosen.
        let keeps = shown.recording.is_some() && shown.robot < robots;
        let robot = if keeps { shown.robot } else { chosen };
        let gone = shown.robot != robot;
        let other = gone || shown.of.as_ref() != Some(tile);
        if other {
            let why = if gone { ROBOT_GONE } else { CHANGED };
            start_over(shown, Some(tile.clone()), &seen.data, why);
            shown.robot = robot;
        }
        let practice = session.is_practice_of(robot);
        if let Some(real_one) = session.real_robot_of(robot).filter(|_| !practice) {
            // Pictures are only passed on; points are placed when due.
            from_robot(&session, robot, real_one, tile, shown, due || other);
            measured |= due || other;
        } else if due || other {
            let moment = Moment::of_robot(&session, robot);
            if other || shown.moment.as_ref() != Some(&moment) {
                let looked = simulate(&session, robot, tile, shown);
                if robot == chosen {
                    camera = looked.or(camera);
                }
                shown.moment = Some(moment);
                measured = true;
            }
        }
    }
    if measured && !real {
        borrow_things(&session, &seen.tiles, &mut seen.shown);
    }
    if due {
        seen.made = Some(Instant::now());
    }
    if measured {
        seen.changed = Some(Instant::now());
        seen.points = (seen.shown.iter())
            .find(|s| !s.points.is_empty())
            .map_or_else(Arc::default, |s| s.points.clone());
        let first_camera = |t: &Tile| t.view == View::Camera && first(&session.cfg, t);
        if camera.is_some() || real || !seen.tiles.iter().any(first_camera) {
            seen.camera = camera;
        }
    }
}

/// Forgets what the views showed, when the window closed: out of sight they
/// measure nothing. Recordings that go on stop, as Stop does, and what they
/// recorded stays, with a video being made, to show when it opens again.
fn closed(seen: &mut Seen) {
    for shown in &mut seen.shown {
        start_over(shown, None, &seen.data, CLOSED);
    }
    let tiles = std::mem::take(&mut seen.tiles);
    let shown = std::mem::take(&mut seen.shown);
    let data = std::mem::take(&mut seen.data);
    *seen = Seen {
        tiles,
        shown,
        hide_points: seen.hide_points,
        data,
        ..default()
    };
}

/// Starts what a view shows over, for `of`. A recording that goes on stops,
/// as Stop does, saying `why`; the last recording stays, with its video if
/// one is being made, so that how it ended shows.
fn start_over(shown: &mut Shown, of: Option<Tile>, data: &Path, why: &str) {
    if let Some(recording) = shown.recording.take() {
        stop_recording(recording, data, shown, Some(why.to_owned()));
    }
    *shown = Shown {
        of,
        recorded: shown.recorded.take(),
        ..default()
    };
}

/// Boxes for the thermal views. A thermal picture tells no names, and a
/// second look would cost as much as a camera's, so a thermal view shows
/// what a camera or depth view beside it found at the same moment, when that
/// camera sits where the thermal camera does and looks the same way.
fn borrow_things(session: &Session, tiles: &[Tile], shown: &mut [Shown]) {
    let size = |s: &Shown| s.picture.as_ref().map(|p| [p.width, p.height]);
    for (i, tile) in tiles.iter().enumerate() {
        let Some(to) = size(&shown[i]).filter(|_| tile.view == View::Thermal) else {
            continue;
        };
        // A view beside it at the same moment is of the same robot.
        let cfg = session.cfg_of(shown[i].robot);
        let Some(thermal) = seeing(cfg, tile) else {
            continue;
        };
        let beside = |j: usize| {
            let camera = matches!(tiles[j].view, View::Camera | View::Depth);
            let other = seeing(cfg, &tiles[j]);
            let same = other.is_some_and(|c| same_view(&c, &thermal));
            camera && same && shown[j].moment == shown[i].moment
        };
        let found = (0..tiles.len()).find(|j| beside(*j));
        let mut things = Vec::new();
        if let Some(j) = found
            && let Some(from) = size(&shown[j])
        {
            things = scaled(&shown[j].things, from, to);
        }
        shown[i].things = things;
    }
}

/// The camera that a camera, depth or thermal view is of: one in the
/// robot's file, or the one that the simulation makes up.
fn seeing(cfg: &RobotConfig, tile: &Tile) -> Option<robo_msgs::Camera> {
    let (all, kind) = match tile.view {
        View::Camera | View::Depth => (cfg.cameras(), "camera"),
        View::Thermal => (cfg.thermals(), "thermal camera"),
        View::Scan | View::Cloud | View::Radar | View::Labels => return None,
        View::Position | View::Touch | View::Air => return None,
        View::Events | View::Power => return None,
    };
    match pick(all, &tile.sensor, kind) {
        Ok(Some(camera)) => Some(camera.clone()),
        Ok(None) => Some(cfg.camera().0),
        Err(_) => None,
    }
}

/// Whether two cameras sit at the same place and look the same way, as
/// wide: then they see the same things, whatever their pixels.
fn same_view(a: &robo_msgs::Camera, b: &robo_msgs::Camera) -> bool {
    (a.position, a.tilt, a.yaw, a.fov) == (b.position, b.tilt, b.yaw, b.fov) && a.on == b.on
}

/// `things` found in a picture of `from` pixels across and down, in the
/// picture of `to` pixels of a camera that sees the same: as far from the
/// middle as their widths compare.
fn scaled(things: &[Spotted], from: [usize; 2], to: [usize; 2]) -> Vec<Spotted> {
    let k = to[0] as f32 / from[0].max(1) as f32;
    let at = |v: usize, axis: usize| {
        let moved = (v as f32 - from[axis] as f32 / 2.0) * k + to[axis] as f32 / 2.0;
        (moved.round().max(0.0) as usize).min(to[axis])
    };
    let mut out = Vec::new();
    for thing in things {
        let [left, top, right, bottom] = thing.area;
        let area = [at(left, 0), at(top, 1), at(right, 0), at(bottom, 1)];
        if area[0] < area[2] && area[1] < area[3] {
            out.push(Spotted {
                area,
                ..thing.clone()
            });
        }
    }
    out
}

/// Measures what `tile` shows in the simulation, of the `robot`th robot.
/// For the first camera's own picture, also gives it with its distances.
fn simulate(session: &Session, robot: usize, tile: &Tile, shown: &mut Shown) -> Option<Looked> {
    let cfg = session.cfg_of(robot);
    shown.problem = None;
    shown.picture = None;
    shown.points = Arc::default();
    shown.dots = Arc::default();
    shown.things = Vec::new();
    shown.readout = Vec::new();
    match tile.view {
        View::Camera | View::Depth => {
            let camera = match pick(cfg.cameras(), &tile.sensor, "camera") {
                Ok(Some(c)) => c.clone(),
                Ok(None) => cfg.camera().0,
                Err(problem) => return none(shown, problem),
            };
            if tile.view == View::Depth && !camera.depth {
                return none(shown, NO_DEPTH.to_owned());
            }
            let look = session.look_of(robot, &camera);
            shown.things = spotted(&look.things, &look.depth, look.width);
            // The simulated camera also knows how far each pixel is.
            let picture = Arc::new(Picture {
                width: look.width,
                height: look.height,
                rgba: look.rgba,
                metres: look.depth,
            });
            shown.points = Arc::new(look.points);
            if tile.view == View::Depth {
                let (w, h) = (picture.width, picture.height);
                shown.picture = Some(Arc::new(Picture::from_depth(w, h, &picture.metres)));
                return None;
            }
            shown.picture = Some(picture.clone());
            let pose = session.true_pose_of(robot);
            return first(cfg, tile).then_some((session.generation, picture, pose));
        }
        View::Thermal => {
            let thermal = match pick(cfg.thermals(), &tile.sensor, "thermal camera") {
                Ok(Some(c)) => c.clone(),
                // One in the place of its camera.
                Ok(None) => cfg.camera().0,
                Err(problem) => return none(shown, problem),
            };
            let heat = session.feel_of(robot, &thermal);
            shown.picture = Some(Arc::new(thermal_picture(&heat)));
        }
        View::Labels => {
            let camera = match pick(cfg.cameras(), &tile.sensor, "camera") {
                Ok(Some(c)) => c.clone(),
                Ok(None) => cfg.camera().0,
                Err(problem) => return none(shown, problem),
            };
            let labels = session.sim().labels_of(robot, &camera);
            shown.readout = legend(&labels);
            shown.picture = Some(Arc::new(Picture {
                width: labels.width,
                height: labels.height,
                rgba: labels.rgba(),
                metres: Vec::new(),
            }));
        }
        View::Radar => radar(session, robot, tile, shown),
        View::Events => {
            let Some(camera) = event_camera_for(cfg, tile) else {
                let problem = format!("It has no event camera called '{}'.", tile.sensor);
                return none(shown, problem);
            };
            let events = session.sim().events_of(robot, &camera, &mut shown.events);
            shown.readout = vec![
                ("Brighter".to_owned(), events.brighter.len().to_string()),
                ("Darker".to_owned(), events.darker.len().to_string()),
            ];
            shown.picture = Some(Arc::new(Picture {
                width: events.width,
                height: events.height,
                rgba: events.rgba(),
                metres: Vec::new(),
            }));
        }
        View::Power => {
            shown.readout = power(session.sim(), robot);
            if shown.readout.is_empty() {
                return none(shown, NO_POWER.to_owned());
            }
            if session.sim().battery_of(robot).is_some_and(|b| b.empty) {
                shown.problem = Some(robo_sim::BATTERY_EMPTY.to_owned());
            }
        }
        View::Air => {
            shown.readout = air(session.sim(), robot, cfg);
            if shown.readout.is_empty() {
                return none(shown, NO_AIR.to_owned());
            }
        }
        View::Scan => scan(session, robot, tile, shown),
        View::Cloud => {
            let lidar = match pick(cfg.lidars_3d(), &tile.sensor, "3D lidar") {
                Ok(Some(l)) => l.clone(),
                Ok(None) => match cfg.lidar_3d() {
                    Some((l, _)) => l,
                    None => return none(shown, NO_LIDAR.to_owned()),
                },
                Err(problem) => return none(shown, problem),
            };
            shown.points = Arc::new(session.sweep_of(robot, &lidar));
            dots_of(session, robot, shown);
        }
        View::Position => {
            shown.readout = position(session.sim(), robot);
            if shown.readout.is_empty() {
                return none(shown, NO_POSITION.to_owned());
            }
        }
        View::Touch => {
            let touches = session.sim().touches_of(robot);
            if touches.is_empty() {
                return none(shown, NO_TOUCH.to_owned());
            }
            let felt = |on: bool| if on { "touches" } else { "free" };
            shown.readout = (touches.into_iter())
                .map(|(name, on)| (name, felt(on).to_owned()))
                .collect();
        }
    }
    None
}

/// What the `i`th robot's satellite positioning, compass and barometer
/// tell now. Empty without any.
fn position(sim: &robo_sim::Simulation, i: usize) -> Vec<(String, String)> {
    let mut out = Vec::new();
    if let Some([lat, lon, height]) = sim.gps_of(i) {
        out.push(("Latitude".to_owned(), format!("{lat:.6}°")));
        out.push(("Longitude".to_owned(), format!("{lon:.6}°")));
        out.push(("Height above the sea".to_owned(), format!("{height:.1} m")));
    }
    if let Some(heading) = sim.compass_of(i) {
        out.push(("Compass".to_owned(), format!("{heading:.0}° from north")));
    }
    if let Some(height) = sim.barometer_of(i) {
        out.push((
            "Barometer".to_owned(),
            format!("{height:.1} m above the sea"),
        ));
    }
    out
}

/// What the `i`th robot's battery and wheel encoders tell now. Empty
/// without them.
fn power(sim: &robo_sim::Simulation, i: usize) -> Vec<(String, String)> {
    let mut out = Vec::new();
    if let Some(b) = sim.battery_of(i) {
        let full = format!("{:.0} %, {:.1} V", b.percent, b.volts);
        out.push(("Battery".to_owned(), full));
        let now = match &b.dock {
            Some(dock) if b.charging => format!("charges on {dock}, {:.0} W", -b.watts),
            _ => format!("draws {:.0} W", b.watts),
        };
        out.push(("Power".to_owned(), now));
    }
    if let Some(w) = sim.encoders_of(i) {
        out.extend(wheels(w.ticks, Some(w.speed)));
    }
    out
}

/// The lines for wheel encoders' ticks and speeds, left and right.
fn wheels(ticks: [i64; 2], speed: Option<[f64; 2]>) -> Vec<(String, String)> {
    let [left, right] = ticks;
    let counted = format!("{left} {right}");
    let mut out = vec![("Wheel ticks, left and right".to_owned(), counted)];
    if let Some([left, right]) = speed {
        let speeds = format!("{left:+.2} {right:+.2} m/s");
        out.push(("Wheel speed, left and right".to_owned(), speeds));
    }
    out
}

/// What a real robot's battery and wheel encoders said last. Empty before
/// they said something.
fn real_power(cfg: &RobotConfig, readings: &robo_link::Readings) -> Vec<(String, String)> {
    let mut out = Vec::new();
    if let Some(b) = &readings.battery {
        let volts = b.volts.map_or_else(String::new, |v| format!(", {v:.1} V"));
        let full = format!("{:.0} %{volts}", b.percent);
        out.push(("Battery".to_owned(), full));
        if let Some(charging) = b.charging {
            let yes = if charging { "yes" } else { "no" };
            out.push(("Charging".to_owned(), yes.to_owned()));
        }
    }
    if let (Some(e), Some(w)) = (cfg.encoders(), &readings.wheels) {
        let radius = match &cfg.kind {
            RobotKind::Mobile(m) => m.wheel_radius,
            _ => 0.0,
        };
        out.extend(wheels(w.ticks(e.ticks_per_rev), w.speed(radius)));
    }
    out
}

/// Why a real robot's Battery and wheels view shows nothing yet: the
/// topics that it waits on.
fn waiting_for_power(cfg: &RobotConfig) -> String {
    let topics: Vec<String> = ["battery", "encoders"]
        .into_iter()
        .map(|key| cfg.wire_topic(key, 0))
        .filter(|topic| !topic.is_empty())
        .collect();
    format!(
        "Waiting for '{}'. Mount > Edit > On the real robot chooses their topics.",
        topics.join("', '")
    )
}

/// What a real robot's event camera that `tile` is for counted last.
fn real_events(cfg: &RobotConfig, heard: &robo_link::Readings, tile: &Tile, shown: &mut Shown) {
    let all = cfg.event_cameras();
    let k = match tile.sensor.as_str() {
        "" => 0,
        name => {
            let at = all.iter().position(|c| c.called() == name);
            at.unwrap_or(all.len())
        }
    };
    let Some(camera) = all.get(k) else {
        let problem = format!("It has no event camera called '{}'.", tile.sensor);
        shown.problem = Some(problem);
        return;
    };
    match heard.events.get(k).copied().flatten() {
        Some(count) => shown.readout = vec![("Events".to_owned(), format!("{count:.0}"))],
        None => {
            let name = camera.called();
            shown.problem = Some(format!("Waiting for the event camera '{name}' to count."));
        }
    }
}

/// What a real robot's satellite positioning, compass and barometer said
/// last. Empty before any of them said something.
fn real_position(readings: &robo_link::Readings) -> Vec<(String, String)> {
    let mut out = Vec::new();
    if let Some([lat, lon, height]) = readings.gps {
        out.push(("Latitude".to_owned(), format!("{lat:.6}°")));
        out.push(("Longitude".to_owned(), format!("{lon:.6}°")));
        // A receiver may not know it.
        if height.is_finite() {
            out.push(("Height above the sea".to_owned(), format!("{height:.1} m")));
        }
    }
    if let Some(heading) = readings.heading {
        out.push(("Compass".to_owned(), format!("{heading:.0}° from north")));
    }
    if let Some(height) = readings.height {
        out.push((
            "Barometer".to_owned(),
            format!("{height:.1} m above the sea"),
        ));
    }
    out
}

/// Why a real robot's Position view shows nothing yet: the topics that it
/// waits on.
fn waiting_for_position(cfg: &RobotConfig) -> String {
    let t = &cfg.topics;
    let devices = [
        (cfg.gps().is_some(), &t.gps),
        (cfg.compass().is_some(), &t.compass),
        (cfg.barometer().is_some(), &t.barometer),
    ];
    let topics: Vec<&str> = (devices.iter())
        .filter(|(has, _)| *has)
        .map(|(_, topic)| topic.trim())
        .collect();
    format!(
        "Waiting for '{}'. Change the topics under [topics] in the robot's file: gps, compass \
         and barometer.",
        topics.join("', '")
    )
}

/// The views of each camera that gives labelled pictures, or of each
/// radar, by name: one without a name for a robot that has none, which the
/// simulation makes up. None for the other views.
fn own_tiles(cfg: &RobotConfig, view: View) -> Option<Vec<Tile>> {
    let names: Vec<String> = match view {
        View::Labels => (cfg.cameras().iter())
            .filter(|c| c.connected && c.labels)
            .map(|c| c.name.clone())
            .collect(),
        View::Radar => (cfg.radars().iter())
            .map(|r| r.called().to_owned())
            .collect(),
        View::Events => (cfg.event_cameras().iter())
            .map(|c| c.called().to_owned())
            .collect(),
        _ => return None,
    };
    let names = if names.is_empty() {
        vec![String::new()]
    } else {
        names
    };
    let tiles = names.into_iter().map(|sensor| Tile { view, sensor });
    Some(tiles.collect())
}

/// Whether a camera of the robot gives labelled pictures, or the simulation
/// makes one up, as for a robot without a camera.
fn gives_labels(cfg: &RobotConfig) -> bool {
    let cameras = cfg.cameras();
    cameras.is_empty() || cameras.iter().any(|c| c.connected && c.labels)
}

/// Whether the robot has gas sensors or a microphone.
fn has_air(cfg: &RobotConfig) -> bool {
    !cfg.gas_sensors().is_empty() || !cfg.microphones().is_empty()
}

/// Whether the robot has a battery or connected wheel encoders.
fn has_power(cfg: &RobotConfig) -> bool {
    cfg.battery().is_some() || cfg.encoders().is_some_and(|e| e.connected)
}

/// The event camera that `tile` is for: the robot's of its name, or its
/// first, or the one that the simulation makes up for a robot without one.
fn event_camera_for(cfg: &RobotConfig, tile: &Tile) -> Option<robo_msgs::EventCamera> {
    let all = cfg.event_cameras();
    if tile.sensor.is_empty() {
        let first = all.first().cloned();
        return Some(first.unwrap_or_else(robo_msgs::EventCamera::usual));
    }
    all.iter().find(|c| c.called() == tile.sensor).cloned()
}

/// Whether one of its arms has a force-torque sensor, which a real robot
/// sends readings of.
fn has_force(cfg: &RobotConfig) -> bool {
    cfg.all_arms().any(|a| a.force_torque)
}

/// The things that a labelled picture shows most, with their kinds and
/// numbers, for the words beside it.
fn legend(labels: &robo_sim::Labels) -> Vec<(String, String)> {
    let mut things: Vec<&robo_sim::Label> = labels.things.iter().collect();
    things.sort_by_key(|t| std::cmp::Reverse(t.pixels));
    (things.iter().take(MOST_LABELS))
        .map(|t| {
            let what = format!("{}: {}", t.kind, t.name);
            (what, format!("number {}", t.id))
        })
        .collect()
}

/// What the radar that `tile` is for sees: each echo as a dot from above,
/// red when it comes nearer and blue when it goes away, and the nearest in
/// words.
fn radar(session: &Session, robot: usize, tile: &Tile, shown: &mut Shown) {
    let Some(cfg) = radar_for(session.cfg_of(robot), tile) else {
        shown.problem = Some(format!("It has no radar called '{}'.", tile.sensor));
        return;
    };
    let echoes = session.sim().radar_of(robot, &cfg);
    let [x, y, z] = cfg.position.map(|v| v as f32);
    let dots = (echoes.iter())
        .map(|e| {
            let a = (cfg.yaw + e.bearing).to_radians() as f32;
            let r = e.range as f32;
            let colour = match e.closing {
                c if c > MOVING => COMING,
                c if c < -MOVING => GOING,
                _ => STANDING,
            };
            ([x + r * a.cos(), y + r * a.sin(), z], colour)
        })
        .collect();
    set_dots(shown, dots);
    shown.readout = (echoes.iter().take(MOST_LABELS))
        .map(|e| {
            let at = format!("{:.1} m, {}", e.range, side(e.bearing));
            (at, format!("{:+.1} m/s nearer", e.closing))
        })
        .collect();
}

/// The radar that `tile` is for: the robot's of its name, or its first, or
/// the one that the simulation makes up for a robot without one.
fn radar_for(cfg: &RobotConfig, tile: &Tile) -> Option<robo_msgs::Radar> {
    let all = cfg.radars();
    if tile.sensor.is_empty() {
        let first = all.first().cloned();
        return Some(first.unwrap_or_else(robo_msgs::Radar::usual));
    }
    all.iter().find(|r| r.called() == tile.sensor).cloned()
}

/// Which way something is, in words: `bearing` in degrees, + to the left.
fn side(bearing: f64) -> String {
    match bearing {
        b if b.abs() < 1.0 => "ahead".to_owned(),
        b if b > 0.0 => format!("{b:.0}° to the left"),
        b => format!("{:.0}° to the right", -b),
    }
}

/// What the `i`th robot's gas sensors and its microphone tell now. Empty
/// without any.
fn air(sim: &robo_sim::Simulation, i: usize, cfg: &RobotConfig) -> Vec<(String, String)> {
    let mut out = Vec::new();
    for g in cfg.gas_sensors() {
        if let Some(value) = sim.gas_of(i, g) {
            out.push((format!("Gas: {}", g.kind), format!("{value:.1} mg/m³")));
        }
    }
    let heard = cfg.microphones().first().and_then(|m| sim.hear_of(i, m));
    if let Some(heard) = heard {
        out.push(("Loudness".to_owned(), format!("{:.0} dB", heard.loudness)));
        let loudest = match (heard.kind, heard.bearing) {
            (Some(kind), Some(bearing)) => format!("{kind}, {}", side(bearing)),
            _ => "nothing louder than the room".to_owned(),
        };
        out.push(("Loudest sound".to_owned(), loudest));
    }
    out
}

/// What a real robot's gas sensors, microphones and arms' force-torque
/// sensors said last, for an Air view, or the points that one of its radars
/// sent last, for a Radar view.
fn real_devices(cfg: &RobotConfig, heard: &robo_link::Readings, tile: &Tile, shown: &mut Shown) {
    shown.problem = None;
    if tile.view != View::Radar {
        let mut out = Vec::new();
        for (g, value) in cfg.gas_sensors().iter().zip(&heard.gas) {
            if let Some(value) = value {
                out.push((format!("Gas: {}", g.kind), format!("{value:.1} mg/m³")));
            }
        }
        let microphones = cfg.microphones().len();
        for (k, loud) in heard.loudness.iter().take(microphones).enumerate() {
            let Some(loud) = loud else {
                continue;
            };
            let what = match k {
                0 => "Loudness".to_owned(),
                _ => format!("Loudness, microphone{}", k + 1),
            };
            out.push((what, format!("{loud:.0} dB")));
        }
        let any = !out.is_empty();
        // Each arm's force-torque sensor, by its place among all arms.
        for (k, a) in cfg.all_arms().enumerate() {
            if !a.force_torque {
                continue;
            }
            let arm = match a.name.trim() {
                "" => "arm",
                name => name,
            };
            let what = format!("Force and torque, {arm}");
            let value = match heard.force.get(k).copied().flatten() {
                Some([fx, fy, fz, tx, ty, tz]) => {
                    let force = (fx * fx + fy * fy + fz * fz).sqrt();
                    let torque = (tx * tx + ty * ty + tz * tz).sqrt();
                    format!("{force:.1} N, {torque:.2} N·m")
                }
                None => "nothing came yet".to_owned(),
            };
            out.push((what, value));
        }
        if !any && has_air(cfg) {
            shown.problem = Some(REAL_AIR_WAITS.to_owned());
        }
        shown.readout = out;
        return;
    }
    let all = cfg.radars();
    let k = match tile.sensor.as_str() {
        "" => 0,
        name => {
            let at = all.iter().position(|r| r.called() == name);
            at.unwrap_or(all.len())
        }
    };
    let Some(r) = all.get(k) else {
        shown.problem = Some(format!("It has no radar called '{}'.", tile.sensor));
        return;
    };
    let Some(points) = heard.radar.get(k) else {
        let name = r.called();
        shown.readout.clear();
        set_dots(shown, Vec::new());
        shown.problem = Some(format!("Waiting for points from the radar '{name}'."));
        return;
    };
    // In the radar's frame; drawn where it sits and the way it looks.
    let [x, y, z] = r.position.map(|v| v as f32);
    let (sin, cos) = (r.yaw.to_radians() as f32).sin_cos();
    let dots = (sample(points, MOST_DRAWN))
        .map(|&[px, py, pz]| {
            let at = [x + cos * px - sin * py, y + sin * px + cos * py, z + pz];
            (at, STANDING)
        })
        .collect();
    set_dots(shown, dots);
    let nearest = (points.iter())
        .map(|&[px, py, _]| px.hypot(py))
        .fold(f32::INFINITY, f32::min);
    let mut out = vec![("Points".to_owned(), points.len().to_string())];
    if nearest.is_finite() {
        out.push(("Nearest".to_owned(), format!("{nearest:.1} m")));
    }
    shown.readout = out;
}

/// Nothing to show, and why.
fn none<T>(shown: &mut Shown, problem: String) -> Option<T> {
    shown.problem = Some(problem);
    None
}

/// The sensor that a view is for: the one called `name`, or else the first
/// connected one. None: the robot's file has none of the kind. `kind`: what
/// one is called, to tell why there is none.
fn pick<'a, T: Sensor>(all: &'a [T], name: &str, kind: &str) -> Result<Option<&'a T>, String> {
    if name.is_empty() {
        return match first_connected(all) {
            None if !all.is_empty() => Err(format!("None of its {kind}s is connected.")),
            one => Ok(one),
        };
    }
    match all.iter().find(|s| s.name() == name) {
        Some(s) if s.connected() => Ok(Some(s)),
        Some(_) => Err(format!("The {kind} '{name}' is not connected.")),
        None => Err(format!("It has no {kind} called '{name}'.")),
    }
}

/// As `pick`, only the name.
fn named<'a, T: Sensor>(all: &'a [T], name: &str, kind: &str) -> Result<Option<&'a str>, String> {
    pick(all, name, kind).map(|s| s.map(Sensor::name))
}

/// The name of the sensor that `tile` is for, as `pick` finds it.
fn picked<'a>(cfg: &'a RobotConfig, tile: &Tile) -> Result<Option<&'a str>, String> {
    let name = &tile.sensor;
    match tile.view.kind() {
        Some(SensorKind::Camera) => named(cfg.cameras(), name, "camera"),
        Some(SensorKind::Thermal) => named(cfg.thermals(), name, "thermal camera"),
        Some(SensorKind::Lidar) => named(cfg.lidars(), name, "laser scanner"),
        Some(SensorKind::Lidar3d) => named(cfg.lidars_3d(), name, "3D lidar"),
        Some(SensorKind::Range) => named(cfg.ranges(), name, "range sensor"),
        None => Ok(None),
    }
}

/// Whether `tile` is for the first connected sensor of its kind: the one
/// that a robot with only one has.
fn first(cfg: &RobotConfig, tile: &Tile) -> bool {
    let name = match tile.view.kind() {
        Some(SensorKind::Camera) => first_connected(cfg.cameras()).map(Sensor::name),
        Some(SensorKind::Thermal) => first_connected(cfg.thermals()).map(Sensor::name),
        Some(SensorKind::Lidar) => first_connected(cfg.lidars()).map(Sensor::name),
        Some(SensorKind::Lidar3d) => first_connected(cfg.lidars_3d()).map(Sensor::name),
        Some(SensorKind::Range) => first_connected(cfg.ranges()).map(Sensor::name),
        None => None,
    };
    tile.sensor.is_empty() || name == Some(tile.sensor.as_str())
}

/// The newest scan of the laser scanner that `tile` is for, as the
/// `robot`th robot sees it.
fn scan(session: &Session, robot: usize, tile: &Tile, shown: &mut Shown) {
    let (cfg, seen) = (session.cfg_of(robot), session.seen_of(robot));
    let (at, scan) = match pick(cfg.lidars(), &tile.sensor, "laser scanner") {
        Ok(None) => ([0.0; 3], seen.scan.as_ref()),
        Ok(Some(l)) if first(cfg, tile) => (l.position, seen.scan.as_ref()),
        Ok(Some(l)) => (l.position, seen.scans.get(&l.name)),
        Err(problem) => {
            shown.problem = Some(problem);
            return;
        }
    };
    match scan {
        Some(scan) => set_dots(shown, scan_dots(scan, at)),
        None => shown.problem = Some("Waiting for its first scan.".to_owned()),
    }
}

/// The points that a scan hit, from the scanner at `at` on the robot.
fn scan_dots(scan: &LaserScan, at: [f64; 3]) -> Vec<Dot> {
    let [x, y, z] = at.map(|v| v as f32);
    (scan.hits())
        .map(|[ahead, left]| ([x + ahead as f32, y + left as f32, z], SCAN_COLOUR))
        .collect()
}

/// The points to draw of `shown`'s points in the world: as the `robot`th
/// robot sees them, coloured by height, at most MOST_DRAWN.
fn dots_of(session: &Session, robot: usize, shown: &mut Shown) {
    let Some((base, turn)) = robot_pose(session, robot) else {
        return;
    };
    let back = turn.inverse();
    let dots = (sample(shown.points.as_slice(), MOST_DRAWN))
        .map(|p| {
            let [r, g, b] = tint(p[2]).map(|c| (c * 255.0) as u8);
            let near = back * (Vec3::from(*p) - base);
            (near.to_array(), Color32::from_rgb(r, g, b))
        })
        .collect();
    set_dots(shown, dots);
}

/// Shows `dots`, with the farthest at the edge of the view.
fn set_dots(shown: &mut Shown, dots: Vec<Dot>) {
    shown.reach = (dots.iter())
        .map(|(p, _)| Vec3::from(*p).length())
        .fold(1.0, f32::max)
        .min(30.0);
    shown.dots = Arc::new(dots);
}

/// At most `most` of `all`, spread evenly.
fn sample<T>(all: &[T], most: usize) -> impl Iterator<Item = &T> {
    all.iter().step_by(all.len().div_ceil(most.max(1)).max(1))
}

/// Warmth in the colours of thermal cameras: black and purple are cold,
/// orange and white are warm.
fn thermal_picture(heat: &robo_sim::Heat) -> Picture {
    const COLD: f32 = 15.0;
    const HOT: f32 = 37.0;
    let stops = [
        [0.0, 0.0, 0.0],
        [0.35, 0.0, 0.55],
        [0.85, 0.15, 0.2],
        [1.0, 0.6, 0.0],
        [1.0, 1.0, 0.85],
    ];
    let colour = |celsius: f32| {
        let t = ((celsius - COLD) / (HOT - COLD)).clamp(0.0, 1.0) * 4.0;
        let i = (t as usize).min(3);
        let f = t - i as f32;
        let [a, b] = [stops[i], stops[i + 1]];
        let mix = |k: usize| ((a[k] + (b[k] - a[k]) * f) * 255.0) as u8;
        [mix(0), mix(1), mix(2), 255]
    };
    Picture {
        width: heat.width,
        height: heat.height,
        rgba: heat.celsius.iter().flat_map(|c| colour(*c)).collect(),
        metres: Vec::new(),
    }
}

/// What `tile` shows of the `i`th robot, a real one: its newest picture, or
/// its points, which are placed in the world only when `due`, because that
/// takes long.
fn from_robot(
    session: &Session,
    i: usize,
    robot: &RealRobot,
    tile: &Tile,
    shown: &mut Shown,
    due: bool,
) {
    let cfg = session.cfg_of(i);
    shown.problem = None;
    // Only the simulation tells what is in a picture.
    if !shown.things.is_empty() {
        shown.things = Vec::new();
    }
    if tile.view == View::Scan {
        if due {
            scan(session, i, tile, shown);
        }
        return;
    }
    if tile.view == View::Position {
        shown.readout = real_position(&robot.readings);
        if shown.readout.is_empty() {
            shown.problem = Some(waiting_for_position(cfg));
        }
        return;
    }
    if tile.view == View::Power {
        shown.readout = real_power(cfg, &robot.readings);
        if shown.readout.is_empty() {
            shown.problem = Some(waiting_for_power(cfg));
        }
        return;
    }
    if tile.view == View::Events {
        if due {
            shown.readout.clear();
            real_events(cfg, &robot.readings, tile, shown);
        }
        return;
    }
    // Its gas sensors, microphones and radars: worked out only when due.
    if matches!(tile.view, View::Radar | View::Air) {
        if due {
            real_devices(cfg, &robot.readings, tile, shown);
        }
        return;
    }
    if tile.view == View::Labels {
        shown.problem = Some(SIMULATED_VIEW.to_owned());
        return;
    }
    if tile.view.reads() {
        shown.problem = Some(REAL_READOUT.to_owned());
        return;
    }
    // The first of a kind comes as from a robot with only one.
    let own = match picked(cfg, tile) {
        Ok(name) => name.filter(|_| !first(cfg, tile)),
        Err(problem) => {
            shown.problem = Some(problem);
            return;
        }
    };
    let colour_only = first_connected(cfg.cameras()).is_some_and(|c| !c.depth);
    let topic = match (tile.view, own) {
        (View::Depth, Some(_)) => {
            shown.problem = Some("Only its first camera sends depth.".to_owned());
            return;
        }
        (View::Depth, None) if colour_only => {
            shown.problem = Some(NO_DEPTH.to_owned());
            return;
        }
        (view, Some(name)) => (view.kind()).map_or_else(String::new, |k| topic_of(cfg, k, name)),
        (View::Camera, None) => cfg.topics.camera.clone(),
        (View::Depth, None) => cfg.topics.depth.clone(),
        (View::Thermal, None) => cfg.topics.thermal.clone(),
        (View::Cloud | View::Scan, None) => cfg.topics.cloud.clone(),
        (View::Position | View::Touch, None) => String::new(),
        (View::Labels | View::Radar | View::Air, None) => String::new(),
        (View::Events | View::Power, None) => String::new(),
    };
    if topic.trim().is_empty() {
        shown.problem = Some(NO_TOPIC.to_owned());
        return;
    }
    if tile.view == View::Cloud {
        let cloud = match own {
            Some(name) => robot.clouds.get(name),
            None => robot.cloud.as_ref(),
        };
        match cloud {
            None => shown.problem = Some(format!("Waiting for points on '{topic}'.")),
            Some(Err(problem)) => shown.problem = Some(problem.clone()),
            Some(Ok(cloud)) if due => {
                shown.points = Arc::new(place_of(session, i, cloud));
                dots_of(session, i, shown);
            }
            Some(Ok(_)) => {}
        }
        return;
    }
    let arrived = match (tile.view, own) {
        (View::Depth, _) => robot.depth.as_ref(),
        (View::Thermal, None) => robot.thermal.as_ref(),
        (View::Thermal, Some(name)) => robot.thermals.get(name),
        (_, None) => robot.picture.as_ref(),
        (_, Some(name)) => robot.pictures.get(name),
    };
    shown.picture = None;
    match arrived {
        None => shown.problem = Some(format!("Waiting for pictures on '{topic}'.")),
        Some(Err(problem)) => shown.problem = Some(problem.clone()),
        Some(Ok(picture)) => shown.picture = Some(picture.clone()),
    }
}

/// The topic of the sensor of `kind` called `name`, on a real robot.
fn topic_of(cfg: &RobotConfig, kind: SensorKind, name: &str) -> String {
    (cfg.sensor_topics(kind).into_iter())
        .find(|(n, _)| n == name)
        .map_or_else(String::new, |(_, topic)| topic)
}

/// A real robot's points in the world. They are measured from the sensor,
/// which sits where the robot's tf says, or else where the robot file says.
pub(crate) fn place(session: &Session, cloud: &Cloud) -> Vec<[f32; 3]> {
    place_of(session, session.chosen(), cloud)
}

/// The same for the `i`th robot, chosen or not.
fn place_of(session: &Session, i: usize, cloud: &Cloud) -> Vec<[f32; 3]> {
    let Some(pose) = session.pose_of(i) else {
        return Vec::new();
    };
    let cfg = session.cfg_of(i);
    let robot = Quat::from_array(pose.orientation.map(|v| v as f32));
    let base = Vec3::from(pose.position.map(|v| v as f32));
    let at = |p: [f64; 3]| Vec3::from(p.map(|v| v as f32));
    let frame = cloud.frame.to_lowercase();
    let (mount, turn) = if let Some((spot, turn)) = session.frame_of(i, &cloud.frame) {
        // The robot's tf knows best.
        let [x, y, z, w] = turn.map(|v| v as f32);
        (at(spot), Quat::from_xyzw(x, y, z, w))
    } else if frame.starts_with("base") {
        (Vec3::ZERO, Quat::IDENTITY)
    } else if frame.contains("camera") || frame.contains("optical") {
        let (camera, _) = cfg.camera();
        let tilt = Quat::from_rotation_y(camera.tilt.to_radians() as f32);
        (at(camera.position), tilt)
    } else {
        let lidar = cfg.lidar_3d();
        let mount = lidar.map_or(Vec3::ZERO, |(l, _)| at(l.position));
        (mount, Quat::IDENTITY)
    };
    (cloud.points.iter())
        .map(|p| (base + robot * (mount + turn * Vec3::from(*p))).to_array())
        .collect()
}

/// Blue low down, through green, to red at 2 m and higher.
pub fn tint(height: f32) -> [f32; 3] {
    let h = (height / 2.0).clamp(0.0, 1.0);
    if h < 0.5 {
        [0.2, 0.4 + 1.2 * h, 1.0 - 1.6 * h]
    } else {
        [0.2 + 1.6 * (h - 0.5), 1.0 - 1.2 * (h - 0.5), 0.2]
    }
}

/// Opens the Sensors window when the steps to the real robot ask for it.
/// Before the windows are drawn, so the mouse is over the window only if it
/// is drawn again.
pub fn asked(mut show: ResMut<Show>, mut real: ResMut<RealWindow>, mut seen: ResMut<Seen>) {
    if seen.mouse {
        seen.mouse = false;
    }
    if std::mem::take(&mut real.show_sensors) {
        show.sensors = true;
    }
}

/// The inside of the Sensors window, which docks.
pub fn tab(
    InMut(ui): InMut<egui::Ui>,
    mut session: ResMut<Session>,
    options: Res<Options>,
    mut show: ResMut<Show>,
    mut seen: ResMut<Seen>,
    files: Res<crate::panel::Files>,
) {
    seen.looked = Some(Instant::now());
    if seen.data.as_os_str().is_empty() {
        seen.data = files.0.folder().to_path_buf();
    }
    let body = ui.clip_rect();
    let mouse = ui.ctx().pointer_latest_pos();
    seen.mouse = mouse.is_some_and(|at| body.contains(at));
    // Only a simulation of the robot's own file starts again with a sensor
    // ticked off.
    let can_tick = !session.is_real() && options.replay.is_none();
    if let Some(i) = robot_choice(ui, &session) {
        session.choose(i);
    }
    if let Some((name, pan, tilt)) = head_sliders(ui, &session, &mut seen.head_goal) {
        let chosen = session.chosen();
        if session.is_real() {
            session.turn_real_head(&name, pan, tilt);
        } else if let Some((run, _)) = session.for_program_of(chosen) {
            // Within its range, as the sliders are.
            let _ = run.sim.aim_head_of(chosen, &name, pan, tilt);
        }
    }
    match contents(ui, &session, &mut seen, can_tick) {
        Some(Asked::Move) => show.properties = true,
        Some(Asked::Connect(kind, name, on)) => connect(&mut session, &options, kind, &name, on),
        None => {}
    }
}

/// "Robot: main", a list to choose the robot whose sensors the views show,
/// while there are several. The robot picked instead, if one was.
fn robot_choice(ui: &mut egui::Ui, session: &Session) -> Option<usize> {
    let names = &session.names;
    let now = session.chosen();
    let shown = names.get(now).filter(|_| names.len() > 1)?;
    let mut pick = now;
    ui.horizontal(|ui| {
        ui.label("Robot:").on_hover_text(WHOSE);
        egui::ComboBox::from_id_salt("sensors of robot")
            .selected_text(shown.as_str())
            .show_ui(ui, |ui| {
                for (i, name) in names.iter().enumerate() {
                    ui.selectable_value(&mut pick, i, name.as_str());
                }
            });
    });
    (pick != now).then_some(pick)
}

/// What the window asks for, beyond what it shows.
enum Asked {
    /// Robot properties, to move the sensors.
    Move,
    /// A sensor ticked on or off.
    Connect(SensorKind, String, bool),
}

fn contents(
    ui: &mut egui::Ui,
    session: &Session,
    seen: &mut Seen,
    can_tick: bool,
) -> Option<Asked> {
    let real = session.real_robot().is_some() && !session.is_practice();
    let sensors = session.cfg.sensors();
    if seen.tiles.is_empty() {
        seen.tiles.push(Tile::default());
    }
    let choices = choices(&session.cfg, &sensors, real);
    // At the top, so that it is always in sight.
    let mut asked = None;
    ui.horizontal_wrapped(|ui| {
        let room = seen.tiles.len() < MOST_TILES;
        let add = ui.add_enabled(room, egui::Button::new("+ Add a view"));
        let add = add.on_disabled_hover_text(FULL_VIEWS);
        if add.on_hover_text(ADD).clicked() {
            let next = (choices.iter())
                .find(|c| !seen.tiles.contains(c))
                .cloned()
                .unwrap_or_default();
            seen.tiles.push(next);
        }
        if ui.button("Move it…").on_hover_text(MOVE).clicked() {
            asked = Some(Asked::Move);
        }
        let mut shown = !seen.hide_points;
        let count = seen.points.len();
        ui.checkbox(
            &mut shown,
            format!("Show the {count} points in the 3D view"),
        );
        seen.hide_points = !shown;
    });
    let asked = connected(ui, &sensors, can_tick).or(asked);
    seen.shown.resize_with(seen.tiles.len(), Shown::default);
    // The views share the room that is left, each as large as it can be.
    let count = seen.tiles.len();
    let room = ui.available_size();
    let (columns, rows) = grid(count, room);
    let least = LEAST_TILE * egui::vec2(columns as f32, rows as f32);
    let (area, _) = ui.allocate_exact_size(room.max(least), egui::Sense::hover());
    let gaps = egui::vec2(columns as f32 - 1.0, rows as f32 - 1.0) * GAP;
    let cell = (area.size() - gaps) / egui::vec2(columns as f32, rows as f32);
    let step = cell + egui::Vec2::splat(GAP);
    let mut gone = None;
    let around = Around {
        session,
        choices: &choices,
        real,
        data: &seen.data,
        looking: session.looking_for(),
    };
    let all = seen.tiles.iter_mut().zip(&mut seen.shown).enumerate();
    for (i, one) in all {
        let place = egui::vec2((i % columns) as f32, (i / columns) as f32);
        let rect = egui::Rect::from_min_size(area.min + place * step, cell);
        let builder = egui::UiBuilder::new()
            .id_salt(("sensor tile", i))
            .max_rect(rect)
            .layout(egui::Layout::top_down(egui::Align::Min));
        let mut inside = ui.new_child(builder);
        inside.shrink_clip_rect(rect);
        if view(&mut inside, &around, i, one, count > 1) {
            gone = Some(i);
        }
    }
    if let Some(i) = gone {
        seen.tiles.remove(i);
        seen.shown.remove(i);
    }
    asked
}

/// How many columns and rows `count` views take in `room`: side by side
/// when it is wide, one above the other when it is tall.
fn grid(count: usize, room: egui::Vec2) -> (usize, usize) {
    match count {
        0 | 1 => (1, 1),
        2 if room.x >= room.y => (2, 1),
        2 => (1, 2),
        n if room.x > 2.5 * room.y => (n, 1),
        n if room.y > 2.5 * room.x => (1, n),
        n => (2, n.div_ceil(2)),
    }
}

/// The robot's sensors, ticked if they are connected. In a simulation,
/// ticking one off starts it again without it.
fn connected(ui: &mut egui::Ui, sensors: &[SensorInfo], can_tick: bool) -> Option<Asked> {
    if sensors.is_empty() {
        return None;
    }
    let mut asked = None;
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("Connected:").strong());
        for s in sensors {
            let mut on = s.connected;
            let name = if s.name.starts_with(s.kind.key()) {
                s.name.clone()
            } else {
                format!("{} {}", s.kind.key(), s.name)
            };
            let tick = ui.add_enabled(can_tick, egui::Checkbox::new(&mut on, name));
            let tick = tick.on_hover_text(CONNECT).on_disabled_hover_text(FIXED);
            if tick.changed() {
                asked = Some(Asked::Connect(s.kind, s.name.clone(), on));
            }
        }
    });
    asked
}

/// What the views can show: each view of each connected sensor. A kind with
/// one sensor or none, which the simulation makes up, goes by the view's
/// name alone.
fn choices(cfg: &RobotConfig, sensors: &[SensorInfo], real: bool) -> Vec<Tile> {
    let arm = matches!(cfg.kind, RobotKind::Arm(_));
    let mut all = Vec::new();
    for view in View::ALL {
        let skip = match view {
            View::Scan => arm || (cfg.lidars().is_empty() && !real),
            View::Cloud => arm,
            // A real robot's comes on its topics.
            View::Position => !has_position(cfg),
            View::Touch => real || !has_touch(cfg),
            View::Labels => real || !gives_labels(cfg),
            // A real robot's radars and gas sensors send what they measure.
            View::Radar => arm || (real && cfg.radars().is_empty()),
            View::Air => !has_air(cfg) && !(real && has_force(cfg)),
            View::Events => arm || (real && cfg.event_cameras().is_empty()),
            View::Power => !has_power(cfg),
            _ => false,
        };
        if skip {
            continue;
        }
        if let Some(tiles) = own_tiles(cfg, view) {
            all.extend(tiles);
            continue;
        }
        if view.reads() {
            all.push(Tile {
                view,
                sensor: String::new(),
            });
            continue;
        }
        let mut names: Vec<&str> = (sensors.iter())
            .filter(|s| Some(s.kind) == view.kind() && s.connected)
            .map(|s| s.name.as_str())
            .collect();
        // Cameras that see only colours have no depth to show.
        let cameras = names.len();
        if view == View::Depth {
            names.retain(|name| measures_depth(cfg, name));
        }
        let some_colour_only = names.len() < cameras;
        if view == View::Depth {
            let first = first_connected(cfg.cameras());
            let none = some_colour_only && names.is_empty();
            if none || (real && first.is_some_and(|c| !c.depth)) {
                continue;
            }
        }
        if (names.len() < 2 && !some_colour_only) || (real && view == View::Depth) {
            all.push(Tile {
                view,
                sensor: String::new(),
            });
            continue;
        }
        for name in names {
            all.push(Tile {
                view,
                sensor: name.to_owned(),
            });
        }
    }
    all
}

/// Whether the robot has satellite positioning, a compass or a barometer.
fn has_position(cfg: &RobotConfig) -> bool {
    cfg.gps().is_some() || cfg.compass().is_some() || cfg.barometer().is_some()
}

/// Whether the robot has touch sensors: its own, or on its arm.
fn has_touch(cfg: &RobotConfig) -> bool {
    !cfg.touches().is_empty() || cfg.arm().is_some_and(|a| !a.touches.is_empty())
}

/// Whether the camera called `name` measures depth. One that the robot's
/// file does not have, which the simulation makes up, does.
fn measures_depth(cfg: &RobotConfig, name: &str) -> bool {
    let camera = cfg.cameras().iter().find(|c| c.name == name);
    camera.is_none_or(|c| c.depth)
}

/// How a camera sees: how wide, in degrees, and whether through a fisheye
/// lens (equidistant), whose pictures measure how far a pixel is, not how
/// far ahead.
#[derive(Clone, Copy)]
struct Sight {
    fov: f64,
    fisheye: bool,
}

/// How the camera called `name` sees, and whether it measures depth: the
/// first connected one, or the made-up one, without a name.
fn camera_lens(cfg: &RobotConfig, name: &str) -> (Sight, bool) {
    let sight = |c: &robo_msgs::Camera| Sight {
        fov: c.fov,
        fisheye: c.fisheye,
    };
    match pick(cfg.cameras(), name, "camera") {
        Ok(Some(camera)) => (sight(camera), camera.depth),
        _ => {
            let (camera, _) = cfg.camera();
            (sight(&camera), camera.depth)
        }
    }
}

/// What every view needs to know.
struct Around<'a> {
    session: &'a Session,
    /// What the views can show.
    choices: &'a [Tile],
    /// It is the real robot.
    real: bool,
    /// Robo-Sim's data folder, where captures go.
    data: &'a Path,
    /// What a running program or step looks for, if anything.
    looking: Option<&'a str>,
}

/// One view: what it shows, chosen above it, with buttons to save it, and ×
/// to take it away. Returns whether it is to go.
fn view(
    ui: &mut egui::Ui,
    around: &Around,
    i: usize,
    (tile, shown): (&mut Tile, &mut Shown),
    removable: bool,
) -> bool {
    let (session, real) = (around.session, around.real);
    let mut gone = false;
    ui.horizontal_wrapped(|ui| {
        let mut changed = false;
        egui::ComboBox::from_id_salt(("sensor view", i))
            .selected_text(tile.label())
            .show_ui(ui, |ui| {
                for choice in around.choices {
                    let pick = ui.selectable_value(tile, choice.clone(), choice.label());
                    changed |= pick.changed();
                }
            });
        // Its frames would be of something else.
        if changed && let Some(recording) = shown.recording.take() {
            stop_recording(recording, around.data, shown, Some(CHANGED.to_owned()));
        }
        let fit = match tile.view {
            View::Scan | View::Cloud | View::Radar => shown.orbit == Orbit::BEHIND,
            View::Camera | View::Depth | View::Thermal => shown.lens == Lens::default(),
            View::Labels | View::Events => shown.lens == Lens::default(),
            View::Position | View::Touch | View::Air | View::Power => true,
        };
        if !fit && ui.small_button("Fit").on_hover_text(FIT).clicked() {
            shown.orbit = Orbit::BEHIND;
            shown.lens = Lens::default();
        }
        let detects = !real && matches!(tile.view, View::Camera | View::Depth | View::Thermal);
        if detects {
            let mut on = !shown.hide_things;
            let tick = ui.checkbox(&mut on, "Show what it sees");
            let tip = match tile.view {
                View::Thermal => SEES_THERMAL,
                _ => SEES,
            };
            if tick.on_hover_text(tip).changed() {
                shown.hide_things = !on;
            }
        }
        if !tile.view.reads() {
            capture_buttons(ui, around.data, tile, shown);
        }
        if removable {
            let take = ui.small_button("×").on_hover_text("Take this view away");
            gone = take.clicked();
        }
    });
    if shown.recording.is_some() {
        let frame = Frame::of(tile.view, shown);
        keep_recording(ui, around.data, shown, frame);
    }
    capture_notes(ui, around.data, shown);
    // The robot that it records, which may no longer be the chosen one.
    let robot = match shown.robot < session.names.len() {
        true => shown.robot,
        false => session.chosen(),
    };
    let cfg = session.cfg_of(robot);
    if shown.recording.is_some()
        && robot != session.chosen()
        && let Some(name) = session.names.get(robot)
    {
        ui.weak(format!("It records {name}, which goes on until Stop."));
    }
    if let Some(about) = about(cfg, tile.view, real) {
        ui.weak(about);
    }
    if let Some(problem) = &shown.problem {
        ui.colored_label(orange(), problem);
    }
    match tile.view {
        View::Scan => cloud(ui, shown, false),
        View::Radar => {
            readout(ui, i, shown);
            cloud(ui, shown, false);
        }
        View::Labels => {
            readout(ui, i, shown);
            if let Some(picture) = shown.picture.clone() {
                let (sight, _) = camera_lens(cfg, &tile.sensor);
                show_picture(ui, shown, &picture, sight, None, None);
            }
        }
        View::Events => {
            readout(ui, i, shown);
            let camera = event_camera_for(cfg, tile);
            if let (Some(picture), Some(camera)) = (shown.picture.clone(), camera) {
                let sight = Sight {
                    fov: camera.fov,
                    fisheye: false,
                };
                show_picture(ui, shown, &picture, sight, None, None);
            }
        }
        View::Cloud => cloud(ui, shown, true),
        View::Position | View::Touch | View::Air | View::Power => readout(ui, i, shown),
        View::Camera | View::Depth | View::Thermal => {
            if let Some(picture) = shown.picture.clone() {
                let (sight, depth) = camera_lens(cfg, &tile.sensor);
                let colour_only = tile.view == View::Camera && !depth;
                let why = colour_only.then_some(COLOUR_ONLY);
                show_picture(ui, shown, &picture, sight, why, around.looking);
            }
        }
    }
    gone
}

const NO_CAMERA: &str =
    "The robot's file has no camera, so this is what one at its front would see.";
const NO_THERMAL: &str = "The robot's file has no thermal camera, so this is what one in the \
     place of its camera would feel: people are warm, the rest is as warm as the room.";
const DEPTH: &str = "Light is near, dark is far, black is nothing measured.";
const NO_DEPTH: &str = "This camera sees only colours, as a webcam does: it measures no depth. \
                        Its table in the robot's file says depth = false.";
const COLOUR_ONLY: &str = "This camera sees only colours, so it cannot measure how far things \
                           are. A depth camera can.";
const NO_LIDAR: &str = "Arms have no 3D lidar.";
const MADE_UP_LIDAR: &str =
    "The robot's file has no 3D lidar, so this is what one on top of it would measure.";
const SCAN: &str = "From above: up is ahead.";
const POSITION: &str = "Where satellite positioning puts the robot, which way its compass says it \
                        faces, and how high its barometer says it is, with their noise. The \
                        scene's [geo] says where on the Earth it is.";
const TOUCH: &str = "Which of the robot's touch sensors touch something now, the floor too.";
const NO_POSITION: &str = "The robot's file has no positioning, compass or barometer, or none is \
                           connected.";
const NO_TOUCH: &str = "The robot's file has no touch sensors.";
const LABELS: &str = "Each kind of thing in its own colour, as a labelled picture to learn from: \
    the floor grey, robots green, people red, boxes orange. Each thing has its own shade.";
const RADAR: &str = "From above: up is ahead. Red comes nearer, blue goes away; rain does not \
    blind it.";
const MADE_UP_RADAR: &str = "The robot's file has no radar, so this is what one on top of it, \
    looking ahead, would see. From above: red comes nearer, blue goes away.";
const AIR: &str = "What its gas sensors smell, in milligrams in each cubic metre of air, and how \
    loud it is around it.";
const NO_AIR: &str = "The robot's file has no gas sensors or microphone.";
const REAL_RADAR: &str = "From above: up is ahead. The points that the real radar sent last.";
const REAL_AIR_WAITS: &str = "Nothing came from the robot's gas sensors or microphones yet. \
                              Mount > Edit > On the real robot chooses their topics.";
const EVENTS: &str = "Grey where nothing changed, white where a pixel got brighter and black \
    where it got darker since the last look. Still things show nothing; edges that move do.";
const MADE_UP_EVENTS: &str = "The robot's file has no event camera, so this is what one at its \
    front would see: white got brighter, black got darker.";
const REAL_EVENTS: &str = "How many events the real event camera counted last.";
const POWER: &str = "How full its battery is and what it draws, and how far its wheels turned, \
    in ticks of their encoders. A charging dock in the scene charges a robot on it.";
const NO_POWER: &str = "The robot's file has no battery or wheel encoders.";
const SIMULATED_VIEW: &str = "Simulated only: Robo-Sim makes this up in the simulation, and does \
    not read it from a real robot.";
/// Things at most in a list beside a labelled picture or radar view.
const MOST_LABELS: usize = 8;
/// How fast something must come nearer or go away, in metres a second, to
/// show it as moving on the radar.
const MOVING: f64 = 0.2;
const COMING: Color32 = Color32::from_rgb(255, 70, 50);
const GOING: Color32 = Color32::from_rgb(70, 140, 255);
const STANDING: Color32 = Color32::from_rgb(200, 200, 200);
const REAL_READOUT: &str = "Simulated only: Robo-Sim does not read a real robot's touch sensors \
                            yet.";
const HEAD: &str = "Turns the robot's pan-tilt head, and what sits on it, such as a camera. \
                    Programs turn it with robot.head.pan_tilt() and robot.head.look_at().";
const SIMULATED_ONLY: &str = "Simulated only: the app turns a real robot's head only when its \
                              table in the robot file has command = true.";
const HEAD_WAITS: &str = "Not sent yet: press Move.";
const HEAD_MOVE: &str = "Turns the real head. Space stops it.";
const HEAD_LATER: &str = "It turns once the app drives the robot.";
const NO_TOPIC: &str = "No topic is chosen for it yet. Choose it in Real robot > Connect to a real \
                        robot…, on the Check page under Topics, or in the robot's file.";
const FIT: &str = "See all of it again, as large as the room allows.";
const SEES: &str = "Boxes around the things that the robot recognizes in this picture, with \
                    their names, and how far they are when the camera measures depth: what \
                    robot.see() and robot.find() get in a program in the simulation.";
const SEES_THERMAL: &str = "Boxes around the things that the robot recognizes, with their \
                            names: those that a Camera or Depth view beside this one finds, when \
                            its camera sits where this thermal camera does and looks the same \
                            way. A thermal picture alone tells no names.";
const CLOSED: &str = "The recording stopped when the Sensors window closed.";
const CHANGED: &str = "The recording stopped when its view changed to show something else.";
const ROBOT_GONE: &str = "The recording stopped: its robot is no longer there.";
const WHOSE: &str = "The robot whose sensors the views show: the same one that the panel and \
                     the drive pad act on. A view that records goes on with its own robot.";
const ADD: &str = "Another view beside these, of another sensor or the same one: four at most.";
const MOVE: &str = "Robot properties moves the sensors and writes their places into the \
                    robot's file. Robots > Choose sensors… adds and takes them away.";
const CONNECT: &str = "Untick a sensor to see the robot without it: the simulation starts \
                       again, and the sensor sends nothing. The robot's file stays as it is; \
                       to keep it so, write connected = false in the sensor's table.";
const FIXED: &str = "A real robot's sensors are as its file says: connected = false in a \
                     sensor's table leaves it out.";

/// What a view of a robot's sensor is, where that needs saying.
fn about(cfg: &RobotConfig, view: View, real: bool) -> Option<&'static str> {
    match view {
        View::Camera if !real && cfg.cameras().is_empty() => Some(NO_CAMERA),
        View::Thermal if !real && cfg.thermals().is_empty() => Some(NO_THERMAL),
        View::Cloud if !real && cfg.lidars_3d().is_empty() => Some(MADE_UP_LIDAR),
        View::Depth => Some(DEPTH),
        View::Scan => Some(SCAN),
        View::Position => Some(POSITION),
        View::Touch => Some(TOUCH),
        View::Labels => Some(LABELS),
        View::Radar if real => Some(REAL_RADAR),
        View::Radar if cfg.radars().is_empty() => Some(MADE_UP_RADAR),
        View::Radar => Some(RADAR),
        View::Air => Some(AIR),
        View::Events if real => Some(REAL_EVENTS),
        View::Events if cfg.event_cameras().is_empty() => Some(MADE_UP_EVENTS),
        View::Events => Some(EVENTS),
        View::Power => Some(POWER),
        View::Camera | View::Thermal | View::Cloud => None,
    }
}

/// What a Position or Touch view measured: each thing, and its value.
fn readout(ui: &mut egui::Ui, i: usize, shown: &Shown) {
    egui::Grid::new(("sensor readout", i))
        .num_columns(2)
        .striped(true)
        .show(ui, |ui| {
            for (what, value) in &shown.readout {
                ui.label(what.as_str());
                ui.label(RichText::new(value.as_str()).monospace());
                ui.end_row();
            }
        });
}

/// Sliders that turn the chosen robot's pan-tilt heads. In a simulation
/// the head turns at once. A real one turns only when its table in the
/// robot file has command = true, and as a real arm does, only after Move:
/// `held` keeps what waits for it. What they asked for, if anything: a
/// head's name, and its pan and tilt in degrees.
fn head_sliders(
    ui: &mut egui::Ui,
    session: &Session,
    held: &mut Option<(String, [f64; 2])>,
) -> Option<(String, f64, f64)> {
    let heads = session.sim().heads_of(session.chosen());
    let real = session.real_robot();
    let mut asked = None;
    let pan_tilts = session.cfg.pan_tilts();
    for head in heads {
        let commanded = pan_tilts.iter().any(|h| h.name == head.name && h.command);
        let moves = real.is_none() || (commanded && session.can_move());
        // A real head shows what waits for Move, or else where it is.
        let waiting = (held.as_ref())
            .filter(|(name, _)| *name == head.name)
            .map(|(_, at)| *at);
        let now = real.and_then(|r| r.readings.head(&head.name));
        let [mut pan, mut tilt] = waiting.or(now).unwrap_or(head.goal);
        let [left, right] = head.pan_range;
        let [up, down] = head.tilt_range;
        ui.horizontal_wrapped(|ui| {
            ui.label(format!("Head {}:", head.name)).on_hover_text(HEAD);
            let pans = egui::Slider::new(&mut pan, left..=right)
                .suffix("°")
                .text("pan");
            let tilts = egui::Slider::new(&mut tilt, up..=down)
                .suffix("°")
                .text("tilt");
            let pans = ui.add_enabled(moves, pans);
            let tilts = ui.add_enabled(moves, tilts);
            let panned = pans.on_disabled_hover_text(HEAD_STILL).changed();
            let tilted = tilts.on_disabled_hover_text(HEAD_STILL).changed();
            if panned || tilted {
                match real {
                    None => asked = Some((head.name.clone(), pan, tilt)),
                    Some(_) => *held = Some((head.name.clone(), [pan, tilt])),
                }
            }
            if real.is_some() && !commanded {
                ui.weak(SIMULATED_ONLY);
            } else if !moves {
                ui.weak(HEAD_LATER);
            }
        });
        if real.is_none() || waiting.is_none() {
            continue;
        }
        ui.horizontal(|ui| {
            ui.colored_label(orange(), HEAD_WAITS);
            let go = ui.add_enabled(moves, egui::Button::new(RichText::new("Move").strong()));
            let go = go.on_disabled_hover_text(HEAD_STILL);
            if go.on_hover_text(HEAD_MOVE).clicked() {
                asked = Some((head.name.clone(), pan, tilt));
                *held = None;
            }
            if ui.button("Cancel").clicked() {
                *held = None;
            }
        });
    }
    asked
}

/// Starts the simulation again with a sensor ticked on or off. The robot's
/// file stays as it is.
fn connect(session: &mut Session, options: &Options, kind: SensorKind, name: &str, on: bool) {
    let mut cfg = session.cfg.clone();
    if let Some(connected) = flag(&mut cfg.kind, kind, name) {
        *connected = on;
    }
    // The other robots go on as they run now.
    let again = || -> anyhow::Result<Session> {
        let scene = options.scene()?;
        session.again_with(&scene, &options.robots, cfg)
    };
    match again() {
        Ok(mut new) => {
            new.set_faults(options.faults);
            session.replace(new);
            let with = if on { "with" } else { "without" };
            let what = kind.key();
            session.notice = Some(format!(
                "The simulation started again {with} the {what} '{name}'."
            ));
        }
        Err(e) => session.error = Some(format!("{e:#}")),
    }
}

/// Whether the sensor of `kind` called `name` is connected, to change.
fn flag<'a>(robot: &'a mut RobotKind, kind: SensorKind, name: &str) -> Option<&'a mut bool> {
    macro_rules! find {
        ($all:expr) => {
            $all.iter_mut()
                .find(|s| s.name == name)
                .map(|s| &mut s.connected)
        };
    }
    let (cameras, thermals, lidars, lidars_3d, ranges) = match robot {
        RobotKind::Mobile(m) => (
            &mut m.cameras,
            &mut m.thermals,
            &mut m.lidars,
            &mut m.lidars_3d,
            &mut m.ranges,
        ),
        RobotKind::Drone(d) => (
            &mut d.cameras,
            &mut d.thermals,
            &mut d.lidars,
            &mut d.lidars_3d,
            &mut d.ranges,
        ),
        RobotKind::Legged(l) => (
            &mut l.cameras,
            &mut l.thermals,
            &mut l.lidars,
            &mut l.lidars_3d,
            &mut l.ranges,
        ),
        RobotKind::Arm(a) if kind == SensorKind::Camera => return find!(a.cameras),
        RobotKind::Arm(_) => return None,
    };
    match kind {
        SensorKind::Camera => find!(cameras),
        SensorKind::Thermal => find!(thermals),
        SensorKind::Lidar => find!(lidars),
        SensorKind::Lidar3d => find!(lidars_3d),
        SensorKind::Range => find!(ranges),
    }
}

const POINT_AT: &str =
    "Point at the picture to see how far that is. Click two points to measure between them.";
const AS_CLICKED: &str =
    "As measured when clicked. For a real camera, its fov in the robot's file must be right.";
const ZOOM: &str = "The wheel comes nearer, a drag moves, a double-click shows it all.";

/// The picture, as large as the room allows, and the distances in it, where
/// they are known: under the mouse, and between two clicked points. The
/// wheel or a pinch comes nearer, and a drag moves it. `why_not` tells why
/// nothing can be measured in it, where that needs saying. `looking`: what
/// a running program or step looks for.
fn show_picture(
    ui: &mut egui::Ui,
    shown: &mut Shown,
    picture: &Arc<Picture>,
    sight: Sight,
    why_not: Option<&str>,
    looking: Option<&str>,
) {
    let size = [picture.width, picture.height];
    let measured = picture.metres.len() == size[0] * size[1] && size[0] > 0;
    // The words at the bottom, and the picture in the room above them.
    ui.with_layout(egui::Layout::bottom_up(egui::Align::Min), |ui| {
        notes(ui, shown, size, measured);
        if let Some(why) = why_not.filter(|_| !measured) {
            ui.weak(why);
        }
        picture_in_room(ui, shown, picture, sight, measured, looking);
    });
}

/// What is written under a picture, from the bottom up.
fn notes(ui: &mut egui::Ui, shown: &mut Shown, [w, h]: [usize; 2], measured: bool) {
    if measured {
        match shown.marks[..] {
            [] => {
                ui.weak(POINT_AT);
            }
            [_] => {
                ui.weak("Click a second point.");
            }
            [(_, a), (_, b), ..] => {
                ui.weak(AS_CLICKED);
                let d = [0, 1, 2].map(|i| a[i] - b[i]);
                let between = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                ui.horizontal(|ui| {
                    let text = format!("{between:.2} m between the two points");
                    ui.label(RichText::new(text).strong());
                    if ui.small_button("Clear").clicked() {
                        shown.marks.clear();
                    }
                });
            }
        }
    }
    ui.weak(format!("{w} x {h} pixels. {ZOOM}"));
}

/// The picture itself, in all the room that is left, and the marks on it.
fn picture_in_room(
    ui: &mut egui::Ui,
    shown: &mut Shown,
    picture: &Arc<Picture>,
    sight: Sight,
    measured: bool,
    looking: Option<&str>,
) {
    let (w, h) = (picture.width, picture.height);
    let full = egui::vec2(w.max(1) as f32, h.max(1) as f32);
    let room = ui.available_size().max(egui::vec2(80.0, 60.0));
    let (space, _) = ui.allocate_exact_size(room, egui::Sense::hover());
    let scale = (room.x / full.x).min(room.y / full.y);
    let rect = egui::Rect::from_center_size(space.center(), full * scale);
    let id = ui.id().with("picture");
    let response = ui.interact(rect, id, egui::Sense::click_and_drag());
    let lens = &mut shown.lens;
    if let Some(pos) = response.hover_pos() {
        let factor = zoom_factor(ui);
        if factor != 1.0 {
            lens.zoom_at(factor, (pos - rect.min) / rect.size());
        }
    }
    if response.dragged() {
        lens.pan(response.drag_delta() / rect.size());
    }
    let uv = lens.uv();
    // Where the mouse is in the picture, from 0 to 1, and that point.
    let at = |pos: egui::Pos2| {
        let along = uv.min.to_vec2() + (pos - rect.min) / rect.size() * uv.size();
        let u = ((along.x * w as f32).max(0.0) as usize).min(w - 1);
        let v = ((along.y * h as f32).max(0.0) as usize).min(h - 1);
        let metres = picture.metres[v * w + u];
        let point = (metres > 0.0).then(|| place_pixel([u, v], [w, h], sight, metres));
        ([along.x, along.y], point)
    };
    if response.double_clicked() {
        // Its two clicks are not marks.
        if shown.marked {
            shown.marks.pop();
        }
        shown.marked = false;
        shown.lens = Lens::default();
    } else if measured
        && response.clicked()
        && let Some(pos) = response.interact_pointer_pos()
    {
        shown.marked = false;
        if let (spot, Some(point)) = at(pos) {
            if shown.marks.len() >= 2 {
                shown.marks.clear();
            }
            shown.marks.push((spot, point));
            shown.marked = true;
        }
        ui.ctx().request_repaint();
    }
    let uv = shown.lens.uv();
    let texture = shown.texture.show(ui.ctx(), "sensor", picture);
    egui::Image::new(texture).uv(uv).paint_at(ui, rect);
    let painter = ui.painter_at(rect);
    let place = |[x, y]: [f32; 2]| {
        let along = (egui::vec2(x, y) - uv.min.to_vec2()) / uv.size();
        rect.min + along * rect.size()
    };
    let mark = Color32::from_rgb(255, 210, 0);
    if let [(a, _), (b, _)] = shown.marks[..] {
        painter.line_segment([place(a), place(b)], egui::Stroke::new(2.0, mark));
    }
    for (spot, _) in &shown.marks {
        painter.circle_filled(place(*spot), 4.0, mark);
    }
    if !shown.hide_things {
        draw_things(&painter, &shown.things, [w, h], place, looking);
    }
    if measured
        && !response.dragged()
        && let Some(pos) = response.hover_pos()
    {
        // A fisheye measures how far a pixel is; other cameras how far
        // ahead.
        let text = match at(pos).1 {
            Some([x, y, z]) if sight.fisheye => format!("{:.2} m away", x.hypot(y).hypot(z)),
            Some([ahead, ..]) => format!("{ahead:.2} m away"),
            None => "Nothing measured here".to_owned(),
        };
        response.on_hover_text_at_pointer(text);
    }
}

/// Boxes around the things that the robot's detection sees, with their
/// names, and how far they are where that is measured. What a running
/// program or step looks for, `looking`, has a thicker orange box, on top.
/// `place`: where a spot of the picture, from 0 to 1 across and down, shows.
fn draw_things(
    painter: &egui::Painter,
    things: &[Spotted],
    [w, h]: [usize; 2],
    place: impl Fn([f32; 2]) -> egui::Pos2,
    looking: Option<&str>,
) {
    let (w, h) = (w.max(1) as f32, h.max(1) as f32);
    let words = looking.map(looked_for).filter(|w| !w.is_empty());
    let is_sought = |t: &Spotted| words.as_deref().is_some_and(|w| sought(&t.name, w));
    // What is looked for last, so that it is on top.
    for found in [false, true] {
        let (colour, width) = match found {
            true => (SOUGHT, 4.0),
            false => (Color32::from_rgb(80, 230, 120), 2.0),
        };
        for thing in things.iter().filter(|&t| is_sought(t) == found) {
            let [left, top, right, bottom] = thing.area.map(|v| v as f32);
            let min = place([left / w, top / h]);
            let max = place([right / w, bottom / h]);
            let rect = egui::Rect::from_min_max(min, max);
            draw_box(painter, thing, rect, egui::Stroke::new(width, colour));
        }
    }
}

/// One thing's box, in the colour of `stroke`, with its name and how far it
/// is above it.
fn draw_box(painter: &egui::Painter, thing: &Spotted, rect: egui::Rect, stroke: egui::Stroke) {
    painter.rect_stroke(rect, 0.0, stroke, egui::StrokeKind::Outside);
    let text = match thing.metres {
        Some(metres) => format!("{} {metres:.1} m", thing.name),
        None => thing.name.clone(),
    };
    let font = egui::FontId::proportional(12.0);
    let galley = painter.layout_no_wrap(text, font, Color32::BLACK);
    let size = galley.size() + egui::vec2(4.0, 0.0);
    // Above the box, or inside it at the top of the view.
    let above = rect.left_top() - egui::vec2(-2.0, size.y + 2.0);
    let at = if above.y < painter.clip_rect().top() {
        rect.left_top() + egui::vec2(2.0, 2.0)
    } else {
        above
    };
    painter.rect_filled(egui::Rect::from_min_size(at, size), 2.0, stroke.color);
    painter.galley(at + egui::vec2(2.0, 0.0), galley, Color32::BLACK);
}

/// What a program looks for, as it matches names: in small letters, without
/// "the", "a" or "an" before it, as robosim.py's find does.
fn looked_for(looking: &str) -> String {
    let trimmed = looking.trim_matches([' ', '.', '!', '?', ',']);
    let lower = trimmed.to_lowercase();
    let articles = ["the ", "a ", "an "];
    let bare = articles.into_iter().find_map(|a| lower.strip_prefix(a));
    bare.unwrap_or(&lower).trim().to_owned()
}

/// Whether the thing called `name` is what a program looks for, `words` as
/// `looked_for` gives them: its name has them in it, as see(name=...) and
/// find match it.
fn sought(name: &str, words: &str) -> bool {
    name.to_lowercase().contains(words)
}

/// How much nearer the wheel or a pinch brings what is under the mouse in
/// this frame. The window's scroll bars then leave the wheel alone.
fn zoom_factor(ui: &egui::Ui) -> f32 {
    let (rolled, pinch) = ui.input(|i| (wheel(i), i.zoom_delta()));
    ui.input_mut(|i| i.smooth_scroll_delta = egui::Vec2::ZERO);
    (rolled * 0.002).exp() * pinch
}

/// Where a pixel that measured `metres` is, in front of a camera that sees
/// as `sight` says: ahead, left and up, in metres. A usual camera measures
/// how far ahead a pixel is; a fisheye (equidistant, as the simulation's)
/// how far it is, and its pixel's distance from the middle grows as the
/// angle from straight ahead.
fn place_pixel([u, v]: [usize; 2], [w, h]: [usize; 2], sight: Sight, metres: f32) -> [f32; 3] {
    let half = sight.fov.to_radians() as f32 / 2.0;
    let left = w as f32 / 2.0 - u as f32 - 0.5;
    let up = h as f32 / 2.0 - v as f32 - 0.5;
    if sight.fisheye {
        let focal = w as f32 / 2.0 / half;
        let out = left.hypot(up);
        let (sin, cos) = (out / focal).sin_cos();
        let k = if out > 0.0 { sin / out } else { 0.0 };
        return [cos * metres, left * k * metres, up * k * metres];
    }
    let focal = w as f32 / 2.0 / half.tan();
    [metres, left / focal * metres, up / focal * metres]
}

const TURN: &str = "Drag to turn, Shift+drag or drag with the right button to move, use the \
                    wheel to come nearer, and double-click to see it from behind again. Blue is \
                    low, red is high.";

/// The points of `shown`, with the robot in the middle, in all the room that
/// is left: from above with ahead up, or, when `turnable`, turned by
/// dragging. The wheel comes nearer, and a drag moves them; with
/// `turnable`, a drag with Shift or the right button. They are drawn again
/// only when they, the turn or the room change.
fn cloud(ui: &mut egui::Ui, shown: &mut Shown, turnable: bool) {
    ui.with_layout(egui::Layout::bottom_up(egui::Align::Min), |ui| {
        let room = ui.available_size().max(egui::Vec2::splat(120.0));
        if turnable {
            ui.weak(TURN);
        } else {
            // The width of the view in metres, as near as it is.
            let side = room.x.min(room.y);
            let across = shown.reach * 2.0 / shown.orbit.zoom * room.x / side;
            ui.weak(format!(
                "Up is ahead. The view is {across:.1} m across. {ZOOM}"
            ));
        }
        let room = ui.available_size().max(egui::Vec2::splat(120.0));
        let (rect, response) = ui.allocate_exact_size(room, egui::Sense::click_and_drag());
        points_in(ui, shown, turnable, rect, &response);
    });
}

/// The points in `rect`, turned, moved and brought nearer with the mouse.
fn points_in(
    ui: &egui::Ui,
    shown: &mut Shown,
    turnable: bool,
    rect: egui::Rect,
    response: &egui::Response,
) {
    let side = rect.width().min(rect.height());
    let turn = &mut shown.orbit;
    if response.dragged() {
        let drag = response.drag_delta();
        let shift = ui.input(|i| i.modifiers.shift);
        let other = !response.dragged_by(egui::PointerButton::Primary);
        if !turnable || shift || other {
            turn.pan += drag / side.max(1.0);
        } else {
            turn.yaw -= drag.x * 0.01;
            turn.pitch = (turn.pitch + drag.y * 0.01).clamp(-FRAC_PI_2, FRAC_PI_2);
        }
    }
    if let Some(pos) = response.hover_pos() {
        let factor = zoom_factor(ui);
        if factor != 1.0 {
            turn.zoom_at(factor, pos - rect.center(), side);
        }
    }
    if response.double_clicked() {
        *turn = Orbit::BEHIND;
    }
    let orbit = if turnable {
        shown.orbit
    } else {
        Orbit {
            zoom: shown.orbit.zoom,
            pan: shown.orbit.pan,
            ..Orbit::ABOVE
        }
    };
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, egui::CornerRadius::same(4), Color32::from_gray(20));
    let same = |(dots, turn, room, _): &Drawn| {
        Arc::ptr_eq(dots, &shown.dots) && *turn == orbit && *room == rect
    };
    if !shown.drawn.as_ref().is_some_and(same) {
        let shape = mesh(&shown.dots, orbit, shown.reach, rect);
        shown.drawn = Some((shown.dots.clone(), orbit, rect, shape));
    }
    if let Some((.., shape)) = &shown.drawn {
        painter.add(shape.clone());
    }
    // The robot, and which way is ahead.
    let at = |p: [f32; 3]| {
        let [x, y] = project(p, orbit, shown.reach, rect.size());
        rect.min + egui::vec2(x, y)
    };
    let ahead = [at([0.0; 3]), at([0.5, 0.0, 0.0])];
    painter.line_segment(ahead, egui::Stroke::new(2.0, Color32::WHITE));
    painter.circle_filled(at([0.0; 3]), 4.0, Color32::WHITE);
}

/// The dots as one mesh, turned by `orbit`, in `rect`.
fn mesh(dots: &[Dot], orbit: Orbit, reach: f32, rect: egui::Rect) -> egui::Shape {
    let mut mesh = egui::Mesh::default();
    let size = egui::vec2(2.0, 2.0);
    for (p, colour) in dots {
        let [x, y] = project(*p, orbit, reach, rect.size());
        let at = rect.min + egui::vec2(x, y);
        if rect.contains(at) {
            mesh.add_colored_rect(egui::Rect::from_center_size(at, size), *colour);
        }
    }
    egui::Shape::mesh(mesh)
}

/// Where a point near the robot, x ahead, y left and z up in metres, shows
/// in a view of `size` points, from its top left corner. `reach` metres fit
/// from the middle to the nearer edge. It is seen from behind the robot,
/// turned by `orbit`: with no pitch level, with a quarter turn from above.
fn project([x, y, z]: [f32; 3], orbit: Orbit, reach: f32, size: egui::Vec2) -> [f32; 2] {
    let (sin, cos) = orbit.yaw.sin_cos();
    let ahead = x * cos + y * sin;
    let left = y * cos - x * sin;
    let (sin, cos) = orbit.pitch.sin_cos();
    let up = z * cos + ahead * sin;
    let side = size.x.min(size.y);
    let scale = side / 2.0 / reach * orbit.zoom;
    let middle = size / 2.0 + orbit.pan * side;
    [middle.x - left * scale, middle.y - up * scale]
}

/// How far the mouse wheel turned in this frame, in points: away from the
/// user is more.
fn wheel(input: &egui::InputState) -> f32 {
    // With Ctrl, egui gives it as a zoom already.
    if input.modifiers.ctrl || input.modifiers.command {
        return 0.0;
    }
    let points = |event: &egui::Event| match event {
        egui::Event::MouseWheel { unit, delta, .. } => Some(match unit {
            egui::MouseWheelUnit::Point => delta.y,
            egui::MouseWheelUnit::Line => delta.y * 40.0,
            egui::MouseWheelUnit::Page => delta.y * 400.0,
        }),
        _ => None,
    };
    input.events.iter().filter_map(points).sum()
}

/// Where the `i`th robot is and how it is turned, in the world.
fn robot_pose(session: &Session, i: usize) -> Option<(Vec3, Quat)> {
    let pose = if session.real_robot_of(i).is_some() && !session.is_practice_of(i) {
        session.pose_of(i)?
    } else {
        session.true_pose_of(i)
    };
    let turn = Quat::from_array(pose.orientation.map(|v| v as f32));
    Some((Vec3::from(pose.position.map(|v| v as f32)), turn))
}

const SAVE_PICTURE: &str = "Save this picture as a PNG file in the folder captures, in Robo-Sim's \
                            data folder. A depth picture is saved in colours: red is near, blue \
                            is far.";
const SAVE_SCAN: &str = "Save this scan as a CSV file in the folder captures, in Robo-Sim's data \
                         folder: each point that it hit, in metres ahead, left and up from the \
                         robot.";
const SAVE_POINTS: &str = "Save these points as a PLY file in the folder captures, in Robo-Sim's \
                           data folder, which 3D programs such as MeshLab or CloudCompare open. \
                           They are where they are in the world, in metres.";
const RECORD: &str = "Save each new picture of this view, up to 10 a second, in a new folder in \
                      captures, until Stop. Scans and points are saved as files of their own.";
const STOP_RECORDING: &str = "Stop recording. The files stay in their folder.";
const MAKE_VIDEO: &str = "Make one MP4 video of the recorded pictures, next to their folder.";
const NO_OPENCV: &str = "To make a video of them, Robo-Sim's Python needs OpenCV.";

/// What a view measured, to save: a picture, a scan or 3D points.
#[derive(Clone)]
enum Frame {
    /// With `true`, its distances are saved in colour.
    Picture(Arc<Picture>, bool),
    /// The points that a scan hit, ahead, left and up from the robot.
    Scan(Arc<Vec<Dot>>),
    /// Points in the world. z is up.
    Points(Arc<Vec<[f32; 3]>>),
}

impl Frame {
    /// What a view of `view` shows now, if anything.
    fn of(view: View, shown: &Shown) -> Option<Self> {
        let picture = |depth| shown.picture.clone().map(|p| Self::Picture(p, depth));
        match view {
            View::Camera | View::Thermal | View::Labels | View::Events => picture(false),
            View::Depth => picture(true),
            View::Scan | View::Radar if !shown.dots.is_empty() => {
                Some(Self::Scan(shown.dots.clone()))
            }
            View::Cloud if !shown.points.is_empty() => Some(Self::Points(shown.points.clone())),
            View::Scan | View::Cloud | View::Radar => None,
            View::Position | View::Touch | View::Air | View::Power => None,
        }
    }

    /// Whether it is the very same measurement as `other`.
    fn same(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Picture(a, _), Self::Picture(b, _)) => Arc::ptr_eq(a, b),
            (Self::Scan(a), Self::Scan(b)) => Arc::ptr_eq(a, b),
            (Self::Points(a), Self::Points(b)) => Arc::ptr_eq(a, b),
            _ => false,
        }
    }

    /// The ending of its file's name.
    fn ending(&self) -> &'static str {
        match self {
            Self::Picture(..) => "png",
            Self::Scan(_) => "csv",
            Self::Points(_) => "ply",
        }
    }

    /// About how many bytes it takes.
    fn bytes(&self) -> usize {
        match self {
            Self::Picture(picture, _) => picture.rgba.len(),
            Self::Scan(dots) => dots.len() * 24,
            Self::Points(points) => points.len() * 30,
        }
    }

    /// Writes it into `file`.
    fn save(&self, file: &Path) -> anyhow::Result<()> {
        match self {
            Self::Picture(picture, depth) => {
                let (w, h) = (picture.width, picture.height);
                let measured = *depth && picture.metres.len() == w * h;
                let coloured = measured.then(|| depth_colours(&picture.metres));
                let rgba = coloured.as_ref().unwrap_or(&picture.rgba);
                anyhow::ensure!(
                    w > 0 && rgba.len() == w * h * 4,
                    "the picture is incomplete"
                );
                let colours = image::ExtendedColorType::Rgba8;
                image::save_buffer(file, rgba, w as u32, h as u32, colours)?;
            }
            Self::Scan(dots) => {
                let mut text = String::from("ahead_m,left_m,up_m\n");
                for ([x, y, z], _) in dots.iter() {
                    text.push_str(&format!("{x:.3},{y:.3},{z:.3}\n"));
                }
                std::fs::write(file, text)?;
            }
            Self::Points(points) => {
                let count = points.len();
                let mut text = format!("ply\nformat ascii 1.0\nelement vertex {count}\n");
                text.push_str("property float x\nproperty float y\nproperty float z\n");
                text.push_str("end_header\n");
                for [x, y, z] in points.iter() {
                    text.push_str(&format!("{x:.3} {y:.3} {z:.3}\n"));
                }
                std::fs::write(file, text)?;
            }
        }
        Ok(())
    }
}

/// Distances in colour, for a saved depth picture: red is near, through
/// green, to blue far away, and black is nothing measured.
fn depth_colours(metres: &[f32]) -> Vec<u8> {
    let far = metres.iter().copied().fold(0.0, f32::max).max(0.01);
    let colour = |m: f32| {
        if m <= 0.0 {
            return [0, 0, 0, 255];
        }
        let near = 2.0 - 2.0 * (m / far).min(1.0);
        let [r, g, b] = tint(near).map(|c| (c * 255.0) as u8);
        [r, g, b, 255]
    };
    metres.iter().flat_map(|m| colour(*m)).collect()
}

/// What another thread sends. In a mutex, as the window's resource must be
/// Sync, which a receiver is not.
struct Inbox<T>(Mutex<mpsc::Receiver<T>>);

impl<T> Inbox<T> {
    fn new(receiver: mpsc::Receiver<T>) -> Self {
        Self(Mutex::new(receiver))
    }

    /// What came, if anything, without waiting.
    fn try_recv(&mut self) -> Result<T, mpsc::TryRecvError> {
        let receiver = self.0.get_mut().unwrap_or_else(PoisonError::into_inner);
        receiver.try_recv()
    }
}

/// What a view tells about the picture that it saved last.
enum Note {
    /// Saved in this file.
    Saved(PathBuf),
    /// It could not be saved, and why.
    Problem(String),
}

/// A recording going on: each new frame of a view, as numbered files in a
/// folder, written on another thread.
struct Recording {
    folder: PathBuf,
    frames: usize,
    bytes: usize,
    /// When a frame was sent to be written last, and which.
    last: Option<(Instant, Frame)>,
    to_writer: mpsc::Sender<(PathBuf, Frame)>,
    writer: JoinHandle<()>,
    /// What went wrong in writing, which stops it.
    problems: Inbox<String>,
    /// It is of pictures, which make a video.
    pictures: bool,
    started: Instant,
}

/// A recording that was stopped.
struct Recorded {
    folder: PathBuf,
    frames: usize,
    /// Writing the last frames, until it is done.
    writer: Option<JoinHandle<()>>,
    problems: Inbox<String>,
    /// Why it stopped by itself.
    why: Option<String>,
    video: Video,
    /// How many frames a second it kept, for its video.
    rate: f64,
}

/// Whether a video can be made of a recording, and how far that is.
enum Video {
    /// Only pictures make a video.
    No,
    /// Whether Robo-Sim's Python has OpenCV is being checked.
    Checking,
    /// Robo-Sim's Python lacks OpenCV.
    NoOpenCv,
    Can,
    /// The helper that makes it, and how many frames it has done.
    Making(Box<crate::helper::Helper>, u64),
    Made(PathBuf),
    Failed(String),
}

/// The time now, in local time, as a file's name can have it:
/// 2026-12-28 14-05-09.
pub(crate) fn stamp_now() -> String {
    stamp(chrono::Local::now().naive_local())
}

/// The time `at` as a file's name can have it: 2026-12-28 14-05-09.
fn stamp(at: chrono::NaiveDateTime) -> String {
    at.format("%Y-%m-%d %H-%M-%S").to_string()
}

/// A capture's name: what it shows and when, without the letters that
/// file names cannot have.
fn capture_name(label: &str, stamp: &str) -> String {
    let safe = |c: char| match c {
        '\\' | '/' | ':' | '*' | '?' | '"' | '<' | '>' | '|' => '-',
        c => c,
    };
    let clean: String = label.replace(": ", " - ").chars().map(safe).collect();
    format!("{} {stamp}", clean.trim())
}

/// The name of a recording's frame number `n`.
fn frame_name(n: usize, ending: &str) -> String {
    format!("frame_{n:05}.{ending}")
}

/// `name` with `ending` in `folder`, or with a number added if that is
/// taken already.
fn free(folder: &Path, name: &str, ending: &str) -> PathBuf {
    let with = |extra: String| folder.join(format!("{name}{extra}{ending}"));
    let mut path = with(String::new());
    let mut n = 2;
    while path.exists() {
        path = with(format!(" ({n})"));
        n += 1;
    }
    path
}

/// The buttons that save what a view shows: once, or as a recording.
fn capture_buttons(ui: &mut egui::Ui, data: &Path, tile: &Tile, shown: &mut Shown) {
    let tip = match tile.view {
        View::Scan | View::Radar => SAVE_SCAN,
        View::Cloud => SAVE_POINTS,
        View::Camera | View::Depth | View::Thermal | View::Labels => SAVE_PICTURE,
        View::Events => SAVE_PICTURE,
        View::Position | View::Touch | View::Air | View::Power => "A readout is not saved.",
    };
    let frame = Frame::of(tile.view, shown);
    let save = egui::Button::new("📷 Save").small();
    let save = ui.add_enabled(frame.is_some(), save).on_hover_text(tip);
    if save.on_disabled_hover_text("Nothing to save yet").clicked()
        && let Some(frame) = frame
    {
        save_once(data, tile, frame, shown);
    }
    match shown.recording.take() {
        Some(recording) => {
            let text = RichText::new("⏹ Stop").color(orange());
            let stop = egui::Button::new(text).small();
            if ui.add(stop).on_hover_text(STOP_RECORDING).clicked() {
                stop_recording(recording, data, shown, None);
            } else {
                shown.recording = Some(recording);
            }
        }
        None => {
            let record = ui.small_button("⏺ Record");
            if record.on_hover_text(RECORD).clicked() {
                shown.recording = Some(start_recording(data, tile));
                shown.recorded = None;
            }
        }
    }
}

/// Saves `frame` into captures, on another thread: it tells where it went
/// when done.
fn save_once(data: &Path, tile: &Tile, frame: Frame, shown: &mut Shown) {
    let folder = data.join(CAPTURES);
    let name = capture_name(&tile.label(), &stamp_now());
    let (send, receive) = mpsc::channel();
    std::thread::spawn(move || {
        let save = || -> anyhow::Result<PathBuf> {
            std::fs::create_dir_all(&folder)?;
            let file = free(&folder, &name, &format!(".{}", frame.ending()));
            frame.save(&file)?;
            Ok(file)
        };
        let _ = send.send(save().map_err(|e| format!("{e:#}")));
    });
    shown.saving = Some(Inbox::new(receive));
    shown.note = None;
}

/// Starts to record what `tile` shows, into a new folder in captures.
fn start_recording(data: &Path, tile: &Tile) -> Recording {
    let captures = data.join(CAPTURES);
    let name = capture_name(&tile.label(), &stamp_now());
    let folder = free(&captures, &name, "");
    let (to_writer, frames) = mpsc::channel::<(PathBuf, Frame)>();
    let (tell, problems) = mpsc::channel();
    let into = folder.clone();
    let writer = std::thread::spawn(move || {
        if let Err(e) = std::fs::create_dir_all(&into) {
            let _ = tell.send(format!("The folder cannot be made: {e}"));
            return;
        }
        for (file, frame) in frames {
            if let Err(e) = frame.save(&file) {
                let _ = tell.send(format!("{e:#}"));
                return;
            }
        }
    });
    let pictures = matches!(
        tile.view,
        View::Camera | View::Depth | View::Thermal | View::Labels | View::Events
    );
    Recording {
        folder,
        frames: 0,
        bytes: 0,
        last: None,
        to_writer,
        writer,
        problems: Inbox::new(problems),
        pictures,
        started: Instant::now(),
    }
}

/// Sends `frame` to be written, if it is new and its time has come. Stops
/// at the limits, or when writing went wrong.
fn keep_recording(ui: &egui::Ui, data: &Path, shown: &mut Shown, frame: Option<Frame>) {
    let Some(recording) = shown.recording.as_mut() else {
        return;
    };
    // Again soon, for the next frame, also while nothing else moves.
    ui.ctx().request_repaint_after(RECORD_EVERY);
    if let Ok(problem) = recording.problems.try_recv() {
        if let Some(recording) = shown.recording.take() {
            stop_recording(recording, data, shown, Some(problem));
        }
        return;
    }
    let Some(frame) = frame else {
        return;
    };
    let due = recording
        .last
        .as_ref()
        .is_none_or(|(at, last)| at.elapsed() >= RECORD_EVERY && !last.same(&frame));
    if !due {
        return;
    }
    recording.frames += 1;
    recording.bytes += frame.bytes();
    let name = frame_name(recording.frames, frame.ending());
    let file = recording.folder.join(name);
    let _ = recording.to_writer.send((file, frame.clone()));
    recording.last = Some((Instant::now(), frame));
    let full = recording.frames >= MOST_FRAMES || recording.bytes >= MOST_BYTES;
    if full && let Some(recording) = shown.recording.take() {
        let why = "It stopped by itself at the size limit.".to_owned();
        stop_recording(recording, data, shown, Some(why));
    }
}

/// Stops a recording: the writer finishes the frames it has, and a video
/// can be made of pictures. `why`: why it stopped by itself. `data`: where
/// Robo-Sim's Python is, to know whether it has OpenCV.
fn stop_recording(recording: Recording, data: &Path, shown: &mut Shown, why: Option<String>) {
    let Recording {
        folder,
        frames,
        to_writer,
        writer,
        problems,
        pictures,
        last,
        started,
        ..
    } = recording;
    drop(to_writer);
    let took = last.map_or(Duration::ZERO, |(at, _)| at.duration_since(started));
    let video = if !pictures || frames == 0 {
        Video::No
    } else {
        opencv(data).unwrap_or(Video::Checking)
    };
    shown.recorded = Some(Recorded {
        folder,
        frames,
        writer: Some(writer),
        problems,
        why,
        video,
        rate: frame_rate(frames, took),
    });
}

/// Whether a video can be made: Robo-Sim's Python has OpenCV, or lacks it.
/// None while that is being checked.
fn opencv(data: &Path) -> Option<Video> {
    let missing = crate::helper::missing(&["opencv-python"], data)?;
    let video = match missing.is_empty() {
        true => Video::Can,
        false => Video::NoOpenCv,
    };
    Some(video)
}

/// How many frames a second a recording kept, which took `took` from its
/// start to its last frame: 10 at most, fewer when the view measured less
/// often, so that its video runs as fast as what it saw.
fn frame_rate(frames: usize, took: Duration) -> f64 {
    let most = 1.0 / RECORD_EVERY.as_secs_f64();
    let secs = took.as_secs_f64();
    if frames < 2 || secs <= 0.0 {
        return most;
    }
    ((frames - 1) as f64 / secs).clamp(1.0, most)
}

/// What a view tells about what it saved: where a picture went, how far a
/// recording is, and its video.
fn capture_notes(ui: &mut egui::Ui, data: &Path, shown: &mut Shown) {
    if let Some(saving) = &mut shown.saving {
        match saving.try_recv() {
            Ok(done) => {
                shown.saving = None;
                shown.note = Some(match done {
                    Ok(file) => Note::Saved(file),
                    Err(problem) => Note::Problem(problem),
                });
            }
            Err(mpsc::TryRecvError::Empty) => {
                ui.ctx().request_repaint_after(RECORD_EVERY);
            }
            Err(mpsc::TryRecvError::Disconnected) => shown.saving = None,
        }
    }
    let mut open = None;
    match &shown.note {
        Some(Note::Saved(file)) => {
            ui.horizontal_wrapped(|ui| {
                let name = file.file_name().unwrap_or_default().to_string_lossy();
                let saved = ui.label(format!("Saved in captures as {name}"));
                saved.on_hover_text(file.display().to_string());
                if ui.small_button("Open folder").clicked() {
                    open = file.parent().map(Path::to_path_buf);
                }
            });
        }
        Some(Note::Problem(problem)) => {
            ui.colored_label(orange(), format!("Not saved: {problem}"));
        }
        None => {}
    }
    if let Some(recording) = &shown.recording {
        let text = format!("⏺ Recording: {} frames", recording.frames);
        ui.label(RichText::new(text).color(orange()));
    }
    if let Some(recorded) = shown.recorded.as_mut() {
        open = recorded_notes(ui, data, recorded).or(open);
    }
    if let Some(folder) = open
        && let Err(e) = crate::update::try_open(&folder)
    {
        let place = folder.display();
        let problem = format!("The folder cannot be opened ({e}). It is {place}");
        shown.note = Some(Note::Problem(problem));
    }
}

/// What a stopped recording tells, and its video. Returns a folder to open.
fn recorded_notes(ui: &mut egui::Ui, data: &Path, recorded: &mut Recorded) -> Option<PathBuf> {
    let mut open = None;
    let writing = recorded.writer.as_ref().is_some_and(|w| !w.is_finished());
    if writing {
        ui.ctx().request_repaint_after(RECORD_EVERY);
    } else if let Some(writer) = recorded.writer.take() {
        let _ = writer.join();
    }
    if let Ok(problem) = recorded.problems.try_recv() {
        recorded.why = Some(format!("Not all was saved: {problem}"));
    }
    if let Some(why) = &recorded.why {
        ui.colored_label(orange(), why);
    }
    ui.horizontal_wrapped(|ui| {
        let name = recorded.folder.file_name().unwrap_or_default();
        let name = name.to_string_lossy();
        let frames = recorded.frames;
        let text = if writing {
            format!("Saving {frames} frames in captures/{name}…")
        } else {
            format!("Recorded {frames} frames in captures/{name}")
        };
        let place = recorded.folder.display().to_string();
        ui.label(text).on_hover_text(place);
        if ui.small_button("Open folder").clicked() {
            open = Some(recorded.folder.clone());
        }
    });
    if writing {
        return open;
    }
    video_notes(ui, data, recorded).or(open)
}

/// Offers to make a video of the recorded pictures, and tells how that
/// goes. Returns a folder to open.
fn video_notes(ui: &mut egui::Ui, data: &Path, recorded: &mut Recorded) -> Option<PathBuf> {
    let mut open = None;
    let mut next = None;
    match &mut recorded.video {
        Video::No => {}
        Video::Can => {
            let make = ui.small_button("🎞 Make a video");
            if make.on_hover_text(MAKE_VIDEO).clicked() {
                next = Some(make_video(data, &recorded.folder, recorded.rate));
            }
        }
        Video::Checking => match opencv(data) {
            Some(video) => next = Some(video),
            None => crate::helper::checking(ui),
        },
        Video::NoOpenCv => {
            let busy = crate::helper::busy();
            // Once it is installed, the video can be made.
            let known = if busy { None } else { opencv(data) };
            match known {
                Some(Video::Can) => next = Some(Video::Can),
                Some(_) => {}
                None => ui.ctx().request_repaint_after(Duration::from_millis(300)),
            }
            ui.weak(NO_OPENCV);
            ui.horizontal_wrapped(|ui| {
                let button = egui::Button::new("Install OpenCV").small();
                let install = ui.add_enabled(!busy, button);
                let install = install.on_disabled_hover_text(BUSY_INSTALLING);
                if install.clicked() {
                    crate::helper::install(&["opencv-python"], data);
                }
                if let Some(line) = crate::helper::installing() {
                    ui.weak(line);
                }
            });
        }
        Video::Making(helper, done) => {
            ui.ctx().request_repaint_after(RECORD_EVERY);
            // Before its messages: all that it said is in them once it ended.
            // A line on its error output alone, such as a warning, is no end.
            let ended = helper.ended();
            for message in helper.take() {
                let head = &message.head;
                if head["kind"] == "done" {
                    let file = head["file"].as_str().unwrap_or_default();
                    next = Some(Video::Made(PathBuf::from(file)));
                } else if let Some(n) = head["done"].as_u64() {
                    *done = n;
                }
            }
            if next.is_none() && ended {
                let problem = helper.problem().unwrap_or_default();
                next = Some(Video::Failed(problem));
            }
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(format!(
                    "Making the video: {done} of {} frames",
                    recorded.frames
                ));
            });
        }
        Video::Made(file) => {
            ui.horizontal_wrapped(|ui| {
                let name = file.file_name().unwrap_or_default().to_string_lossy();
                ui.label(format!("The video is captures/{name}"));
                if ui.small_button("Open folder").clicked() {
                    open = file.parent().map(Path::to_path_buf);
                }
            });
        }
        Video::Failed(problem) => {
            ui.colored_label(orange(), format!("No video was made: {problem}"));
        }
    }
    if let Some(next) = next {
        recorded.video = next;
    }
    open
}

/// Starts the helper that makes an MP4 video of the pictures in `folder`,
/// `rate` a second.
fn make_video(data: &Path, folder: &Path, rate: f64) -> Video {
    let args = [folder.display().to_string(), format!("{rate:.2}")];
    match crate::helper::Helper::start("video", &args, data) {
        Ok(helper) => Video::Making(Box::new(helper), 0),
        Err(e) => Video::Failed(format!("{e:#}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_view_shows_the_first_camera_unless_told_otherwise() {
        let usual: Tile = serde_json::from_str("{}").unwrap();
        assert_eq!(usual, Tile::default());
        assert_eq!(usual.view, View::Camera);
        assert!(usual.sensor.is_empty());
        let text = r#"{ "view": "cloud", "sensor": "rear" }"#;
        let rear: Tile = serde_json::from_str(text).unwrap();
        assert_eq!(rear.view, View::Cloud);
        assert_eq!(rear.sensor, "rear");
        assert_eq!(rear.label(), "3D points: rear");
    }

    fn near([x, y]: [f32; 2], [u, v]: [f32; 2]) -> bool {
        (x - u).abs() < 1e-3 && (y - v).abs() < 1e-3
    }

    const SQUARE: egui::Vec2 = egui::vec2(200.0, 200.0);

    #[test]
    fn points_show_where_they_are() {
        // From above, 1 m ahead is half-way up from the middle when 2 m fit.
        let at = project([1.0, 0.0, 0.0], Orbit::ABOVE, 2.0, SQUARE);
        assert!(near(at, [100.0, 50.0]), "{at:?}");
        // Left is left, from behind too.
        let at = project([0.0, 1.0, 0.0], Orbit::BEHIND, 2.0, SQUARE);
        assert!(near(at, [50.0, 100.0]), "{at:?}");
        // Level from behind, up is up, and twice as near is twice as far out.
        let level = Orbit {
            pitch: 0.0,
            zoom: 2.0,
            ..Orbit::BEHIND
        };
        let at = project([5.0, 0.0, 1.0], level, 2.0, SQUARE);
        assert!(near(at, [100.0, 0.0]), "{at:?}");
        // Turned a quarter to the left, what is ahead is on the right.
        let turned = Orbit {
            yaw: FRAC_PI_2,
            ..Orbit::ABOVE
        };
        let at = project([1.0, 0.0, 0.0], turned, 2.0, SQUARE);
        assert!(near(at, [150.0, 100.0]), "{at:?}");
        // In a wide view, the shorter side fits and the robot stays in the middle.
        let wide = egui::vec2(400.0, 200.0);
        let at = project([1.0, 0.0, 0.0], Orbit::ABOVE, 2.0, wide);
        assert!(near(at, [200.0, 50.0]), "{at:?}");
    }

    #[test]
    fn the_wheel_comes_nearer_to_what_is_under_the_mouse() {
        let mut orbit = Orbit::ABOVE;
        let spot = [1.0, 0.0, 0.0];
        let before = project(spot, orbit, 2.0, SQUARE);
        let from_middle = egui::vec2(before[0], before[1]) - SQUARE / 2.0;
        orbit.zoom_at(3.0, from_middle, 200.0);
        let after = project(spot, orbit, 2.0, SQUARE);
        assert!(near(after, before), "{before:?} {after:?}");
        assert!((orbit.zoom - 3.0).abs() < 1e-5);
        // Not nearer than the nearest.
        orbit.zoom_at(1000.0, egui::Vec2::ZERO, 200.0);
        assert!((orbit.zoom - MOST_ZOOM).abs() < 1e-5);
    }

    #[test]
    fn a_picture_comes_nearer_and_moves_but_never_off_itself() {
        let mut lens = Lens::default();
        let all = egui::Rect::from_min_max(egui::Pos2::ZERO, egui::pos2(1.0, 1.0));
        assert_eq!(lens.uv(), all);
        // Twice as near at the top left corner: its top left quarter shows.
        lens.zoom_at(2.0, egui::vec2(0.0, 0.0));
        let uv = lens.uv();
        assert!(near(uv.min.into(), [0.0, 0.0]), "{uv:?}");
        assert!(near(uv.max.into(), [0.5, 0.5]), "{uv:?}");
        // Dragged to the left by half the view: a quarter further right.
        lens.pan(egui::vec2(-0.5, 0.0));
        let uv = lens.uv();
        assert!(near(uv.min.into(), [0.25, 0.0]), "{uv:?}");
        // Never past its edge.
        lens.pan(egui::vec2(-10.0, -10.0));
        let uv = lens.uv();
        assert!(near(uv.max.into(), [1.0, 1.0]), "{uv:?}");
        // Never farther than all of it.
        lens.zoom_at(0.01, egui::vec2(0.3, 0.3));
        assert_eq!(lens, Lens::default());
    }

    #[test]
    fn views_share_the_room() {
        let wide = egui::vec2(800.0, 400.0);
        let tall = egui::vec2(400.0, 800.0);
        assert_eq!(grid(1, wide), (1, 1));
        assert_eq!(grid(2, wide), (2, 1));
        assert_eq!(grid(2, tall), (1, 2));
        assert_eq!(grid(3, wide), (2, 2));
        assert_eq!(grid(4, egui::vec2(1200.0, 300.0)), (4, 1));
        assert_eq!(grid(4, egui::vec2(300.0, 1200.0)), (1, 4));
    }

    #[test]
    fn at_most_so_many_points_are_drawn() {
        let many = vec![0_u8; 50_001];
        assert_eq!(sample(many.as_slice(), MOST_DRAWN).count(), 16_667);
        assert_eq!(sample(&many[..100], MOST_DRAWN).count(), 100);
        assert_eq!(sample(&many[..0], MOST_DRAWN).count(), 0);
        assert_eq!(sample(many.as_slice(), 0).count(), 1);
    }

    #[test]
    fn a_colour_camera_has_no_depth_view() -> anyhow::Result<()> {
        let amr = include_str!("../../../robots/amr.toml");
        let depth_views = |cameras: &str, real: bool| -> anyhow::Result<Vec<Tile>> {
            let text = RobotConfig::change(amr, "type.mobile", "camera", cameras)?;
            let cfg = RobotConfig::parse(&text)?;
            let all = choices(&cfg, &cfg.sensors(), real);
            assert!(all.iter().any(|t| t.view == View::Camera));
            Ok(all.into_iter().filter(|t| t.view == View::Depth).collect())
        };
        let webcam = "{ position = [0.3, 0.0, 0.3], depth = false }";
        assert!(depth_views(webcam, false)?.is_empty());
        assert!(depth_views(webcam, true)?.is_empty());
        let both = "[{ name = \"webcam\", position = [0.3, 0.0, 0.3], depth = false }, \
                    { name = \"d435\", position = [0.3, 0.0, 0.4] }]";
        let d435 = Tile {
            view: View::Depth,
            sensor: "d435".into(),
        };
        assert_eq!(depth_views(both, false)?, [d435]);
        // A real robot's depth comes only from its first camera.
        assert!(depth_views(both, true)?.is_empty());
        let (sight, depth) = camera_lens(&RobotConfig::parse(amr)?, "");
        assert!(
            depth && sight.fov > 0.0,
            "the made-up camera measures depth"
        );
        Ok(())
    }

    #[test]
    fn event_cameras_and_batteries_have_views_of_their_own() -> anyhow::Result<()> {
        let amr = include_str!("../../../robots/amr.toml");
        let views = |cfg: &RobotConfig, real: bool, view: View| -> Vec<Tile> {
            let all = choices(cfg, &cfg.sensors(), real);
            all.into_iter().filter(|t| t.view == view).collect()
        };
        // Without them, the simulation makes an event camera up, but a real
        // robot shows none, and nothing tells of a battery.
        let plain = RobotConfig::parse(amr)?;
        assert_eq!(views(&plain, false, View::Events).len(), 1);
        assert!(views(&plain, true, View::Events).is_empty());
        assert!(views(&plain, false, View::Power).is_empty());
        let more = "\n[type.mobile.battery]\ncapacity = 50.0\n\
                    \n[[type.mobile.event_camera]]\nname = \"front\"\nposition = [0.3, 0.0, 0.4]\n\
                    \n[[type.mobile.event_camera]]\nname = \"rear\"\nposition = [-0.3, 0.0, 0.4]\n";
        let cfg = RobotConfig::parse(&format!("{amr}{more}"))?;
        let names: Vec<String> = (views(&cfg, true, View::Events).into_iter())
            .map(|t| t.sensor)
            .collect();
        assert_eq!(names, ["front", "rear"]);
        assert_eq!(views(&cfg, false, View::Power).len(), 1);
        let rear = Tile {
            view: View::Events,
            sensor: "rear".into(),
        };
        let found = event_camera_for(&cfg, &rear).map(|c| c.position);
        assert_eq!(found, Some([-0.3, 0.0, 0.4]));
        Ok(())
    }

    #[test]
    fn a_fisheye_pixel_is_placed_as_its_lens_bends() {
        let fisheye = Sight {
            fov: 180.0,
            fisheye: true,
        };
        // The middle looks straight ahead, and the edge of a 180° fisheye's
        // circle to the side.
        let [x, y, z] = place_pixel([50, 50], [100, 100], fisheye, 2.0);
        assert!((x - 2.0).abs() < 0.01 && y.abs() < 0.05 && z.abs() < 0.05);
        let [x, y, _] = place_pixel([0, 50], [100, 100], fisheye, 2.0);
        assert!(x.abs() < 0.1 && (y - 2.0).abs() < 0.01, "{x} {y}");
        // A usual camera measures how far ahead.
        let usual = Sight {
            fov: 90.0,
            fisheye: false,
        };
        let [x, y, _] = place_pixel([0, 50], [100, 100], usual, 2.0);
        assert!((x - 2.0).abs() < 1e-6 && (y - 1.98).abs() < 0.01, "{x} {y}");
    }

    #[test]
    fn boxes_show_what_programs_recognize_and_how_far() {
        // A 10 x 10 picture: a crate in the middle at 2 m, nearer at its
        // edges, and nothing measured elsewhere.
        let (w, h) = (10, 10);
        let mut metres = vec![0.0; w * h];
        for v in 2..8 {
            for u in 2..8 {
                let edge = u == 2 || v == 2;
                metres[v * w + u] = if edge { 1.0 } else { 2.0 };
            }
        }
        let thing = |name: &str, area, pixels| robo_sim::Thing {
            name: name.to_owned(),
            area,
            pixels,
        };
        let things = [
            thing("crate", [2, 2, 8, 8], 36),
            thing("cup", [0, 0, 2, 2], SMALLEST - 1),
        ];
        let seen = spotted(&things, &metres, w);
        // Too small to recognize, as robosim.Names() leaves it out.
        assert_eq!(seen.len(), 1);
        assert_eq!(seen[0].name, "crate");
        assert_eq!(seen[0].area, [2, 2, 8, 8]);
        // The middle of its box tells, not its edges.
        assert_eq!(seen[0].metres, Some(2.0));
        // A colour camera measures no distances.
        assert_eq!(spotted(&things, &[], w)[0].metres, None);
        // Nothing measured in the box.
        assert_eq!(distance([0, 0, 2, 2], &metres, w), None);
        // A box past the picture's edge stays inside it.
        assert_eq!(distance([5, 5, 50, 50], &metres, w), Some(2.0));
        assert_eq!(distance([0, 0, 1, 1], &[], 0), None);
        assert_eq!(h, metres.len() / w);
    }

    #[test]
    fn what_a_program_looks_for_stands_out() {
        let words = looked_for(" The Red Crate. ");
        assert_eq!(words, "red crate");
        assert!(sought("red crate 2", &words));
        assert!(sought("Big Red Crate", &words));
        assert!(!sought("crate", &words));
        assert_eq!(looked_for("a person"), "person");
        assert_eq!(looked_for("an apple"), "apple");
        // Only an article goes, not the start of a word.
        assert_eq!(looked_for("anchor"), "anchor");
    }

    #[test]
    fn a_thermal_view_borrows_a_cameras_boxes() {
        let crate_at = |area| Spotted {
            name: "crate".into(),
            area,
            metres: Some(2.0),
        };
        // From 640 x 480 to 160 x 120: a quarter of each side.
        let small = scaled(&[crate_at([320, 240, 400, 300])], [640, 480], [160, 120]);
        assert_eq!(small, [crate_at([80, 60, 100, 75])]);
        // Another shape: as far from the middle as the widths compare, and
        // cut at the picture's edge; one wholly outside it goes.
        let wide = [crate_at([0, 0, 10, 10]), crate_at([300, 230, 340, 250])];
        let short = scaled(&wide, [640, 480], [320, 100]);
        assert_eq!(short, [crate_at([150, 45, 170, 55])]);
        let amr = RobotConfig::parse(include_str!("../../../robots/amr.toml")).unwrap();
        let (camera, _) = amr.camera();
        assert!(same_view(&camera, &camera));
        let mut moved = camera.clone();
        moved.yaw += 90.0;
        assert!(!same_view(&camera, &moved));
        // A robot without a thermal camera feels in its camera's place.
        let thermal = Tile {
            view: View::Thermal,
            sensor: String::new(),
        };
        let seen = seeing(&amr, &thermal).map(|t| same_view(&t, &camera));
        assert_eq!(seen, Some(true));
        assert!(seeing(&amr, &Tile::default()).is_some());
    }

    #[test]
    fn captures_are_named_by_what_and_when() {
        let leap = chrono::NaiveDate::from_ymd_opt(2000, 2, 29).unwrap();
        let at = leap.and_hms_opt(23, 59, 9).unwrap();
        assert_eq!(stamp(at), "2000-02-29 23-59-09");
        assert_eq!(stamp_now().len(), "2000-02-29 23-59-09".len());
        let at = "2026-12-28 14-05-09";
        let name = capture_name("Camera", at);
        assert_eq!(name, "Camera 2026-12-28 14-05-09");
        let name = capture_name("Camera: front/left?", at);
        assert_eq!(name, "Camera - front-left- 2026-12-28 14-05-09");
        assert_eq!(frame_name(7, "png"), "frame_00007.png");
        // A name that is taken gets a number.
        let name = format!("robo-sim-captures-{}", std::process::id());
        let folder = std::env::temp_dir().join(name);
        let _ = std::fs::remove_dir_all(&folder);
        std::fs::create_dir_all(&folder).unwrap();
        let first = free(&folder, "Camera", ".png");
        assert_eq!(first, folder.join("Camera.png"));
        std::fs::write(&first, b"").unwrap();
        let second = free(&folder, "Camera", ".png");
        assert_eq!(second, folder.join("Camera (2).png"));
        let _ = std::fs::remove_dir_all(&folder);
    }

    #[test]
    fn a_video_runs_as_fast_as_its_view_measured() {
        // 4 a second, as a simulated camera measures.
        assert_eq!(frame_rate(9, Duration::from_secs(2)), 4.0);
        // Never more than recorded, nor less than one.
        assert_eq!(frame_rate(100, Duration::from_secs(1)), 10.0);
        assert_eq!(frame_rate(3, Duration::from_secs(60)), 1.0);
        assert_eq!(frame_rate(1, Duration::ZERO), 10.0);
    }

    #[test]
    fn a_saved_depth_picture_is_red_near_and_blue_far() {
        let rgba = depth_colours(&[0.0, 0.5, 4.0]);
        assert_eq!(rgba.len(), 12);
        assert_eq!(&rgba[..4], &[0, 0, 0, 255]);
        let (near, far) = (&rgba[4..8], &rgba[8..]);
        assert!(near[0] > near[2], "{near:?}");
        assert!(far[2] > far[0], "{far:?}");
    }
}
