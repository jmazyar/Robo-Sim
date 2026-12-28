//! What the robot's sensors measure, in up to four views side by side: its
//! cameras, depth, thermal cameras, laser scanners from above, and 3D points
//! that the mouse turns. A simulated robot gets them from the simulation, also
//! when its file has no such sensors, and a real robot from its topics.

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
use std::sync::Arc;
use std::time::{Duration, Instant};

/// How often a simulated sensor measures, and real points are placed.
const EVERY: Duration = Duration::from_millis(250);
/// More points than this are not drawn.
const MOST_DRAWN: usize = 20_000;
/// The most views side by side.
const MOST_TILES: usize = 4;
/// A window that was not drawn for this long is closed or behind another,
/// so nothing is measured for it.
const UNSEEN: Duration = Duration::from_secs(1);
const SCAN_COLOUR: Color32 = Color32::from_rgb(255, 90, 60);
/// The nearest that a picture or points come.
const MOST_ZOOM: f32 = 20.0;
/// The least room for a view: with less, the window scrolls.
const LEAST_TILE: egui::Vec2 = egui::vec2(160.0, 180.0);
/// The room between views.
const GAP: f32 = 8.0;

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
}

impl View {
    const ALL: [View; 5] = [
        Self::Camera,
        Self::Depth,
        Self::Thermal,
        Self::Scan,
        Self::Cloud,
    ];

    fn name(self) -> &'static str {
        match self {
            Self::Camera => "Camera",
            Self::Depth => "Depth",
            Self::Thermal => "Thermal",
            Self::Scan => "Laser scan",
            Self::Cloud => "3D points",
        }
    }

    /// The kind of sensor that it shows.
    fn kind(self) -> SensorKind {
        match self {
            Self::Camera | Self::Depth => SensorKind::Camera,
            Self::Thermal => SensorKind::Thermal,
            Self::Scan => SensorKind::Lidar,
            Self::Cloud => SensorKind::Lidar3d,
        }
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
}

impl Seen {
    /// When the points last changed.
    pub fn changed(&self) -> Option<Instant> {
        self.changed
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
    time: f64,
    robot: Pose,
    things: Vec<([f32; 3], [f32; 4])>,
}

impl Moment {
    pub(crate) fn of(session: &Session) -> Self {
        let sim = session.sim();
        Self {
            generation: session.generation,
            time: sim.time(),
            robot: sim.truth().pose,
            things: sim.poses(),
        }
    }
}

/// Measures what the views show, while the window is open and in sight.
pub fn update(session: Res<Session>, show: Res<Show>, mut seen: ResMut<Seen>) {
    if !show.sensors {
        if seen.made.is_some() {
            let tiles = std::mem::take(&mut seen.tiles);
            *seen = Seen {
                tiles,
                hide_points: seen.hide_points,
                ..default()
            };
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
    let real = session.real_robot().filter(|_| !session.is_practice());
    let (mut now, mut measured, mut camera) = (None, false, None);
    for (tile, shown) in seen.tiles.iter().zip(&mut seen.shown) {
        let other = shown.of.as_ref() != Some(tile);
        if other {
            *shown = Shown {
                of: Some(tile.clone()),
                ..default()
            };
        }
        if let Some(robot) = real {
            // Pictures are only passed on; points are placed when due.
            from_robot(&session, robot, tile, shown, due || other);
            measured |= due || other;
        } else if due || other {
            let moment: &Moment = now.get_or_insert_with(|| Moment::of(&session));
            if other || shown.moment.as_ref() != Some(moment) {
                camera = simulate(&session, tile, shown).or(camera);
                shown.moment = Some(moment.clone());
                measured = true;
            }
        }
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
        if camera.is_some() || real.is_some() || !seen.tiles.iter().any(first_camera) {
            seen.camera = camera;
        }
    }
}

/// Measures what `tile` shows in the simulation. For the first camera's own
/// picture, also gives it with its distances.
fn simulate(session: &Session, tile: &Tile, shown: &mut Shown) -> Option<Looked> {
    let (sim, cfg) = (session.sim(), &session.cfg);
    shown.problem = None;
    shown.picture = None;
    shown.points = Arc::default();
    shown.dots = Arc::default();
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
            let look = sim.look(&camera);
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
            let pose = sim.truth().pose;
            return first(cfg, tile).then_some((session.generation, picture, pose));
        }
        View::Thermal => {
            let thermal = match pick(cfg.thermals(), &tile.sensor, "thermal camera") {
                Ok(Some(c)) => c.clone(),
                // One in the place of its camera.
                Ok(None) => cfg.camera().0,
                Err(problem) => return none(shown, problem),
            };
            shown.picture = Some(Arc::new(thermal_picture(&sim.feel(&thermal))));
        }
        View::Scan => scan(session, tile, shown),
        View::Cloud => {
            let lidar = match pick(cfg.lidars_3d(), &tile.sensor, "3D lidar") {
                Ok(Some(l)) => l.clone(),
                Ok(None) => match cfg.lidar_3d() {
                    Some((l, _)) => l,
                    None => return none(shown, NO_LIDAR.to_owned()),
                },
                Err(problem) => return none(shown, problem),
            };
            shown.points = Arc::new(sim.sweep(&lidar));
            dots_of(session, shown);
        }
    }
    None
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
        SensorKind::Camera => named(cfg.cameras(), name, "camera"),
        SensorKind::Thermal => named(cfg.thermals(), name, "thermal camera"),
        SensorKind::Lidar => named(cfg.lidars(), name, "laser scanner"),
        SensorKind::Lidar3d => named(cfg.lidars_3d(), name, "3D lidar"),
        SensorKind::Range => named(cfg.ranges(), name, "range sensor"),
    }
}

/// Whether `tile` is for the first connected sensor of its kind: the one
/// that a robot with only one has.
fn first(cfg: &RobotConfig, tile: &Tile) -> bool {
    let name = match tile.view.kind() {
        SensorKind::Camera => first_connected(cfg.cameras()).map(Sensor::name),
        SensorKind::Thermal => first_connected(cfg.thermals()).map(Sensor::name),
        SensorKind::Lidar => first_connected(cfg.lidars()).map(Sensor::name),
        SensorKind::Lidar3d => first_connected(cfg.lidars_3d()).map(Sensor::name),
        SensorKind::Range => first_connected(cfg.ranges()).map(Sensor::name),
    };
    tile.sensor.is_empty() || name == Some(tile.sensor.as_str())
}

/// The newest scan of the laser scanner that `tile` is for, as the robot
/// sees it.
fn scan(session: &Session, tile: &Tile, shown: &mut Shown) {
    let cfg = &session.cfg;
    let (at, scan) = match pick(cfg.lidars(), &tile.sensor, "laser scanner") {
        Ok(None) => ([0.0; 3], session.seen.scan.as_ref()),
        Ok(Some(l)) if first(cfg, tile) => (l.position, session.seen.scan.as_ref()),
        Ok(Some(l)) => (l.position, session.seen.scans.get(&l.name)),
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

/// The points to draw of `shown`'s points in the world: as the robot sees
/// them, coloured by height, at most MOST_DRAWN.
fn dots_of(session: &Session, shown: &mut Shown) {
    let Some((base, turn)) = robot_pose(session) else {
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

/// What `tile` shows of the real robot: its newest picture, or its points,
/// which are placed in the world only when `due`, because that takes long.
fn from_robot(session: &Session, robot: &RealRobot, tile: &Tile, shown: &mut Shown, due: bool) {
    let cfg = &session.cfg;
    shown.problem = None;
    if tile.view == View::Scan {
        if due {
            scan(session, tile, shown);
        }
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
        (view, Some(name)) => topic_of(cfg, view.kind(), name),
        (View::Camera, None) => cfg.topics.camera.clone(),
        (View::Depth, None) => cfg.topics.depth.clone(),
        (View::Thermal, None) => cfg.topics.thermal.clone(),
        (View::Cloud | View::Scan, None) => cfg.topics.cloud.clone(),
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
                shown.points = Arc::new(place(session, cloud));
                dots_of(session, shown);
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
    let Some(pose) = session.pose() else {
        return Vec::new();
    };
    let robot = Quat::from_array(pose.orientation.map(|v| v as f32));
    let base = Vec3::from(pose.position.map(|v| v as f32));
    let at = |p: [f64; 3]| Vec3::from(p.map(|v| v as f32));
    let frame = cloud.frame.to_lowercase();
    let (mount, turn) = if let Some((spot, turn)) = session.frame(&cloud.frame) {
        // The robot's tf knows best.
        let [x, y, z, w] = turn.map(|v| v as f32);
        (at(spot), Quat::from_xyzw(x, y, z, w))
    } else if frame.starts_with("base") {
        (Vec3::ZERO, Quat::IDENTITY)
    } else if frame.contains("camera") || frame.contains("optical") {
        let (camera, _) = session.cfg.camera();
        let tilt = Quat::from_rotation_y(camera.tilt.to_radians() as f32);
        (at(camera.position), tilt)
    } else {
        let lidar = session.cfg.lidar_3d();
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
) {
    seen.looked = Some(Instant::now());
    let body = ui.clip_rect();
    let mouse = ui.ctx().pointer_latest_pos();
    seen.mouse = mouse.is_some_and(|at| body.contains(at));
    // Only a simulation of the robot's own file starts again with a sensor
    // ticked off.
    let can_tick = !session.is_real() && options.replay.is_none();
    match contents(ui, &session, &mut seen, can_tick) {
        Some(Asked::Move) => show.properties = true,
        Some(Asked::Connect(kind, name, on)) => connect(&mut session, &options, kind, &name, on),
        None => {}
    }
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
        if view(&mut inside, session, &choices, i, one, count > 1, real) {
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
            _ => false,
        };
        if skip {
            continue;
        }
        let mut names: Vec<&str> = (sensors.iter())
            .filter(|s| s.kind == view.kind() && s.connected)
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

/// Whether the camera called `name` measures depth. One that the robot's
/// file does not have, which the simulation makes up, does.
fn measures_depth(cfg: &RobotConfig, name: &str) -> bool {
    let camera = cfg.cameras().iter().find(|c| c.name == name);
    camera.is_none_or(|c| c.depth)
}

/// How wide the camera called `name` sees, in degrees, and whether it
/// measures depth: the first connected one, or the made-up one, without a
/// name.
fn camera_lens(cfg: &RobotConfig, name: &str) -> (f64, bool) {
    match pick(cfg.cameras(), name, "camera") {
        Ok(Some(camera)) => (camera.fov, camera.depth),
        _ => {
            let (camera, _) = cfg.camera();
            (camera.fov, camera.depth)
        }
    }
}

/// One view: what it shows, chosen above it, with × to take it away.
/// Returns whether it is to go.
fn view(
    ui: &mut egui::Ui,
    session: &Session,
    choices: &[Tile],
    i: usize,
    (tile, shown): (&mut Tile, &mut Shown),
    removable: bool,
    real: bool,
) -> bool {
    let mut gone = false;
    ui.horizontal(|ui| {
        egui::ComboBox::from_id_salt(("sensor view", i))
            .selected_text(tile.label())
            .show_ui(ui, |ui| {
                for choice in choices {
                    ui.selectable_value(tile, choice.clone(), choice.label());
                }
            });
        let fit = match tile.view {
            View::Scan | View::Cloud => shown.orbit == Orbit::BEHIND,
            View::Camera | View::Depth | View::Thermal => shown.lens == Lens::default(),
        };
        if !fit && ui.small_button("Fit").on_hover_text(FIT).clicked() {
            shown.orbit = Orbit::BEHIND;
            shown.lens = Lens::default();
        }
        if removable {
            let take = ui.small_button("×").on_hover_text("Take this view away");
            gone = take.clicked();
        }
    });
    if let Some(about) = about(&session.cfg, tile.view, real) {
        ui.weak(about);
    }
    if let Some(problem) = &shown.problem {
        ui.colored_label(orange(), problem);
    }
    match tile.view {
        View::Scan => cloud(ui, shown, false),
        View::Cloud => cloud(ui, shown, true),
        View::Camera | View::Depth | View::Thermal => {
            if let Some(picture) = shown.picture.clone() {
                let (fov, depth) = camera_lens(&session.cfg, &tile.sensor);
                let colour_only = tile.view == View::Camera && !depth;
                let why = colour_only.then_some(COLOUR_ONLY);
                show_picture(ui, shown, &picture, fov, why);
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
const NO_TOPIC: &str = "No topic is chosen for it yet. Choose it in Robot > Connect to a real \
                        robot…, on the Check page under Topics, or in the robot's file.";
const FIT: &str = "See all of it again, as large as the room allows.";
const ADD: &str = "Another view beside these, of another sensor or the same one: four at most.";
const MOVE: &str = "Robot properties moves the sensors and writes their places into the \
                    robot's file. Robot > Choose sensors… adds and takes them away.";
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
        View::Camera | View::Thermal | View::Cloud => None,
    }
}

/// Starts the simulation again with a sensor ticked on or off. The robot's
/// file stays as it is.
fn connect(session: &mut Session, options: &Options, kind: SensorKind, name: &str, on: bool) {
    let mut cfg = session.cfg.clone();
    if let Some(connected) = flag(&mut cfg.kind, kind, name) {
        *connected = on;
    }
    let started = (options.scene()).and_then(|scene| Session::simulate_as(cfg, &scene));
    match started {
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
/// nothing can be measured in it, where that needs saying.
fn show_picture(
    ui: &mut egui::Ui,
    shown: &mut Shown,
    picture: &Arc<Picture>,
    fov: f64,
    why_not: Option<&str>,
) {
    let size = [picture.width, picture.height];
    let measured = picture.metres.len() == size[0] * size[1] && size[0] > 0;
    // The words at the bottom, and the picture in the room above them.
    ui.with_layout(egui::Layout::bottom_up(egui::Align::Min), |ui| {
        notes(ui, shown, size, measured);
        if let Some(why) = why_not.filter(|_| !measured) {
            ui.weak(why);
        }
        picture_in_room(ui, shown, picture, fov, measured);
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
    fov: f64,
    measured: bool,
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
        let point = (metres > 0.0).then(|| place_pixel([u, v], [w, h], fov, metres));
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
    if measured
        && !response.dragged()
        && let Some(pos) = response.hover_pos()
    {
        let text = match at(pos).1 {
            Some([ahead, ..]) => format!("{ahead:.2} m away"),
            None => "Nothing measured here".to_owned(),
        };
        response.on_hover_text_at_pointer(text);
    }
}

/// How much nearer the wheel or a pinch brings what is under the mouse in
/// this frame. The window's scroll bars then leave the wheel alone.
fn zoom_factor(ui: &egui::Ui) -> f32 {
    let (rolled, pinch) = ui.input(|i| (wheel(i), i.zoom_delta()));
    ui.input_mut(|i| i.smooth_scroll_delta = egui::Vec2::ZERO);
    (rolled * 0.002).exp() * pinch
}

/// Where a pixel `metres` ahead is, in front of a camera that sees `fov`
/// degrees wide: ahead, left and up, in metres.
fn place_pixel([u, v]: [usize; 2], [w, h]: [usize; 2], fov: f64, metres: f32) -> [f32; 3] {
    let focal = w as f32 / 2.0 / (fov.to_radians() as f32 / 2.0).tan();
    let left = (w as f32 / 2.0 - u as f32 - 0.5) / focal;
    let up = (h as f32 / 2.0 - v as f32 - 0.5) / focal;
    [metres, left * metres, up * metres]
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

/// Where the robot is and how it is turned, in the world.
fn robot_pose(session: &Session) -> Option<(Vec3, Quat)> {
    let pose = if session.real_robot().is_some() && !session.is_practice() {
        session.pose()?
    } else {
        session.sim().truth().pose
    };
    let turn = Quat::from_array(pose.orientation.map(|v| v as f32));
    Some((Vec3::from(pose.position.map(|v| v as f32)), turn))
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
        let (fov, depth) = camera_lens(&RobotConfig::parse(amr)?, "");
        assert!(depth && fov > 0.0, "the made-up camera measures depth");
        Ok(())
    }
}
