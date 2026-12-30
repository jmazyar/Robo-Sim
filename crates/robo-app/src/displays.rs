//! What the 3D view shows, and how, as RViz's Displays panel lists it. Also
//! the measured points of the 3D lidar and of the depth camera, as point
//! clouds that stay for a while.

use crate::sensors::{Moment, Seen, place, tint};
use crate::session::Session;
use bevy::prelude::*;
use bevy_egui::egui;
use egui::RichText;
use robo_link::Picture;
use robo_msgs::{Camera, Pose, first_connected};
use std::collections::VecDeque;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// How often the clouds are measured.
const EVERY: Duration = Duration::from_millis(250);
/// More points than this in one cloud make the view slow, so only some are
/// drawn.
pub const MOST_POINTS: usize = 15_000;

/// How the points of a cloud are coloured.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Colour {
    /// Blue low down, through green, to red at 2 m and higher.
    Height,
    /// Blue near the sensor, red far from it.
    Distance,
    /// The colour that the camera saw there.
    Camera,
    /// All the same.
    One,
}

/// How a point cloud is shown.
pub struct Cloud {
    pub show: bool,
    pub colour: Colour,
    /// How large each point is drawn, in metres.
    pub size: f32,
    /// How long points stay, in seconds, as RViz's decay time. 0 keeps only
    /// the newest.
    pub decay: f32,
    /// Measured points, the newest last: when, and each point with its
    /// camera colour and its distance from the sensor.
    frames: VecDeque<(Instant, Vec<Point>)>,
    /// What the newest came from, so that a real robot's is taken once.
    source: Option<usize>,
    /// The simulation when the newest was measured: while it stays the same,
    /// measuring again gives the same.
    moment: Option<Moment>,
}

#[derive(Clone, Copy)]
pub struct Point {
    pub at: [f32; 3],
    rgb: [u8; 3],
    far: f32,
}

impl Cloud {
    fn new(colour: Colour) -> Self {
        Self {
            show: false,
            colour,
            size: 0.03,
            decay: 0.0,
            frames: VecDeque::new(),
            source: None,
            moment: None,
        }
    }

    fn add(&mut self, points: Vec<Point>) {
        self.frames.push_back((Instant::now(), points));
        self.forget();
    }

    /// Lets the points older than the decay time go, but always keeps the
    /// newest. Returns whether any went.
    fn forget(&mut self) -> bool {
        let (now, before) = (Instant::now(), self.frames.len());
        let keep = Duration::from_secs_f32(self.decay);
        while self.frames.len() > 1 && self.frames[0].0 + keep < now {
            self.frames.pop_front();
        }
        self.frames.len() != before
    }

    /// The points to draw, with their colours.
    pub fn points(&self, one: [f32; 3]) -> impl Iterator<Item = ([f32; 3], [f32; 3])> + '_ {
        let all = self.frames.iter().map(|f| f.1.len()).sum::<usize>();
        let every = all.div_ceil(MOST_POINTS).max(1);
        let colour = self.colour;
        (self.frames.iter().flat_map(|f| &f.1))
            .step_by(every)
            .map(move |p| (p.at, paint(p, colour, one)))
    }
}

fn paint(p: &Point, colour: Colour, one: [f32; 3]) -> [f32; 3] {
    match colour {
        Colour::Height => tint(p.at[2]),
        Colour::Distance => tint(p.far / 5.0),
        Colour::Camera => p.rgb.map(|c| f32::from(c) / 255.0),
        Colour::One => one,
    }
}

#[derive(Resource)]
pub struct Displays {
    /// From the 3D lidar.
    pub lidar: Cloud,
    /// From the depth or stereo camera.
    pub depth: Cloud,
    /// Grows with every change, so that the view draws the clouds again.
    pub version: u64,
    measured: Option<Instant>,
}

impl Default for Displays {
    fn default() -> Self {
        Self {
            lidar: Cloud::new(Colour::Height),
            depth: Cloud::new(Colour::Camera),
            version: 0,
            measured: None,
        }
    }
}

/// The colour of all points, for `Colour::One`.
pub const LIDAR_COLOUR: [f32; 3] = [1.0, 1.0, 1.0];
pub const DEPTH_COLOUR: [f32; 3] = [0.3, 0.9, 1.0];

/// Measures the clouds that are shown, a few times a second. A simulated
/// cloud is measured again only when something moved.
pub fn measure(session: Res<Session>, seen: Res<Seen>, mut displays: ResMut<Displays>) {
    let displays = &mut *displays;
    if !displays.lidar.show && !displays.depth.show {
        return;
    }
    if displays.measured.is_some_and(|at| at.elapsed() < EVERY) {
        return;
    }
    displays.measured = Some(Instant::now());
    let real = session.real_robot().filter(|_| !session.is_practice());
    let moment = real.is_none().then(|| Moment::of(&session));
    let mut changed = false;
    if displays.lidar.show {
        let points = match real {
            Some(robot) => match &robot.cloud {
                Some(Ok(cloud)) if displays.lidar.source != Some(id(cloud)) => {
                    displays.lidar.source = Some(id(cloud));
                    Some(measured(&session, place(&session, cloud)))
                }
                _ => None,
            },
            None if displays.lidar.moment == moment => None,
            None => session.cfg.lidar_3d().map(|(lidar, _)| {
                displays.lidar.moment = moment.clone();
                let points = session.sweep(&lidar);
                measured(&session, points)
            }),
        };
        if let Some(points) = points {
            displays.lidar.add(points);
            changed = true;
        } else {
            changed |= displays.lidar.forget();
        }
    }
    if displays.depth.show {
        let (camera, _) = session.cfg.camera();
        let link = camera.on.as_deref().and_then(|l| session.link_place(l));
        let points = match real {
            Some(robot) => match (&robot.depth, session.pose()) {
                (Some(Ok(depth)), Some(pose)) if displays.depth.source != Some(id(depth)) => {
                    displays.depth.source = Some(id(depth));
                    let colours = match &robot.picture {
                        Some(Ok(p)) if [p.width, p.height] == [depth.width, depth.height] => {
                            Some(p.rgba.as_slice())
                        }
                        _ => None,
                    };
                    Some(depth_cloud(depth, colours, &camera, &pose, link))
                }
                _ => None,
            },
            // A colour camera, such as a webcam, measures no depth.
            None if !camera.depth => None,
            // The sensors window looked already.
            None => match seen.camera(&session) {
                Some((picture, pose)) if displays.depth.source != Some(id(picture)) => {
                    displays.depth.source = Some(id(picture));
                    displays.depth.moment = None;
                    let colours = Some(picture.rgba.as_slice());
                    Some(depth_cloud(picture, colours, &camera, pose, link))
                }
                Some(_) => None,
                None if displays.depth.moment == moment => None,
                None => {
                    displays.depth.moment = moment.clone();
                    let look = session.look(&camera);
                    let picture = Picture {
                        width: look.width,
                        height: look.height,
                        rgba: Vec::new(),
                        metres: look.depth,
                    };
                    let pose = session.true_pose();
                    Some(depth_cloud(
                        &picture,
                        Some(&look.rgba),
                        &camera,
                        &pose,
                        link,
                    ))
                }
            },
        };
        if let Some(points) = points {
            displays.depth.add(points);
            changed = true;
        } else {
            changed |= displays.depth.forget();
        }
    }
    if changed {
        displays.version += 1;
    }
}

/// Which data this is, to tell new data from what was seen before.
fn id<T>(data: &Arc<T>) -> usize {
    Arc::as_ptr(data) as usize
}

/// Points in the world, with how far each is from the robot.
fn measured(session: &Session, points: Vec<[f32; 3]>) -> Vec<Point> {
    let from = (session.pose()).map_or([0.0; 3], |p| p.position.map(|v| v as f32));
    (points.into_iter())
        .map(|at| Point {
            at,
            rgb: [255; 3],
            far: Vec3::from(at).distance(Vec3::from(from)),
        })
        .collect()
}

/// The points that a depth picture shows, in the world: the camera sits
/// where the robot file puts it, on the robot at `pose`. Pixels are measured
/// along the camera's axis. Only some pixels of large pictures are used.
fn depth_cloud(
    depth: &Picture,
    colours: Option<&[u8]>,
    camera: &Camera,
    pose: &Pose,
    link: Option<([f32; 3], [f32; 4])>,
) -> Vec<Point> {
    let (w, h) = (depth.width, depth.height);
    if w == 0 || depth.metres.len() != w * h {
        return Vec::new();
    }
    let step = ((w * h) as f32 / MOST_POINTS as f32).sqrt().ceil().max(1.0) as usize;
    let focal = w as f32 / 2.0 / (camera.fov.to_radians() as f32 / 2.0).tan();
    let robot = Quat::from_array(pose.orientation.map(|v| v as f32));
    let robot = if robot.length_squared() > 0.5 {
        robot.normalize()
    } else {
        Quat::IDENTITY
    };
    // Its yaw, then its tilt down, as the simulation aims it.
    let yaw = Quat::from_rotation_z(camera.yaw.to_radians() as f32);
    let aim = yaw * Quat::from_rotation_y(camera.tilt.to_radians() as f32);
    let mount = Vec3::from(camera.position.map(|v| v as f32));
    // A camera on an arm's link moves with that link.
    let (turn, origin) = match link {
        Some((at, q)) => {
            let q = Quat::from_array(q).normalize();
            (q * aim, Vec3::from(at) + q * mount)
        }
        None => {
            let base = Vec3::from(pose.position.map(|v| v as f32));
            (robot * aim, base + robot * mount)
        }
    };
    let mut out = Vec::new();
    for v in (0..h).step_by(step) {
        for u in (0..w).step_by(step) {
            let i = v * w + u;
            let d = depth.metres[i];
            if !d.is_finite() || d <= 0.0 {
                continue;
            }
            // x ahead, y left, z up.
            let left = (w as f32 / 2.0 - u as f32 - 0.5) / focal;
            let up = (h as f32 / 2.0 - v as f32 - 0.5) / focal;
            let at = origin + turn * (Vec3::new(1.0, left, up) * d);
            let rgb = match colours {
                Some(c) if c.len() >= 4 * (i + 1) => [c[4 * i], c[4 * i + 1], c[4 * i + 2]],
                _ => [255; 3],
            };
            let far = at.distance(origin);
            out.push(Point {
                at: at.to_array(),
                rgb,
                far,
            });
        }
    }
    out
}

/// Where the clouds come from: the 3D lidar's, and the depth camera's.
fn sources(session: &Session) -> (String, String) {
    let topics = &session.cfg.topics;
    let first = first_connected(session.cfg.cameras());
    let colour_only = first.is_some_and(|c| !c.depth);
    if session.real_robot().is_some() && !session.is_practice() {
        let lidar = match topics.cloud.as_str() {
            "" => "Choose its topic on the Check page, under Topics: 3D points.".to_owned(),
            topic => format!("From '{topic}', sensor_msgs/PointCloud2."),
        };
        let depth = match topics.depth.as_str() {
            _ if colour_only => NO_DEPTH.to_owned(),
            "" => "Choose its topic on the Check page, under Topics: Depth camera.".to_owned(),
            topic => format!("From '{topic}', placed where the robot file puts its camera."),
        };
        return (lidar, depth);
    }
    let lidar = match session.cfg.lidar_3d() {
        Some((_, true)) => "From the robot's 3D lidar.",
        Some((_, false)) => "The robot's file has none, so these come from one on top of it.",
        None => "Arms have no 3D lidar.",
    };
    let depth = match colour_only {
        true => NO_DEPTH,
        false => "From the robot's camera, which also measures depth.",
    };
    (lidar.to_owned(), depth.to_owned())
}

/// Why there are no depth points, for a robot whose camera sees only colours.
const NO_DEPTH: &str = "The robot's camera sees only colours, as a webcam does: it measures no \
                        depth. Its file says depth = false.";

const ABOUT: &str = "What the 3D view shows, as RViz's Displays panel lists it.";
const LASER: &str = "What the laser scanner measures, as red marks\nsensor_msgs/LaserScan";
const MAP: &str = "The map that the robot makes or uses\nnav_msgs/OccupancyGrid";
const PATH: &str = "The way the robot plans to go, and where it is sent\nnav_msgs/Path";
const FRAMES: &str = "Arrows that show where each part of the robot is\ntf2_msgs/TFMessage";
const COSTMAPS: &str = "Areas a real robot's own planner avoids, and the way it plans\nNav2's";
const SIZE: &str = "How big each point is drawn";
const DECAY: &str = "How long measured points stay, as RViz's decay time: the view then \
                     fills up as the robot moves. 0 keeps only the newest.";

/// The inside of the Displays window, which docks.
pub fn tab(
    InMut(ui): InMut<egui::Ui>,
    session: Res<Session>,
    mut show: ResMut<crate::Show>,
    mut displays: ResMut<Displays>,
) {
    let mut changed = false;
    let (cloud_text, depth_text) = sources(&session);
    let show = &mut *show;
    ui.weak(ABOUT);
    ui.add_space(4.0);
    let toggles = [
        (&mut show.grid, "Floor grid", "Lines every metre"),
        (&mut show.laser, "Laser scan", LASER),
        (&mut show.map, "Map", MAP),
        (&mut show.path, "Path and goals", PATH),
        (&mut show.frames, "Frames (tf)", FRAMES),
        (&mut show.costmaps, "Costmaps and plan", COSTMAPS),
    ];
    for (on, name, kind) in toggles {
        ui.checkbox(on, name).on_hover_text(kind);
    }
    ui.separator();
    let lidar = &mut displays.lidar;
    changed |= cloud_settings(ui, lidar, "3D lidar points", "lidar", &cloud_text);
    let depth = &mut displays.depth;
    changed |= cloud_settings(ui, depth, "Depth camera points", "depth", &depth_text);
    if changed {
        displays.version += 1;
    }
}

/// A cloud's line in the window, and its settings. Returns whether they
/// changed.
fn cloud_settings(
    ui: &mut egui::Ui,
    cloud: &mut Cloud,
    name: &str,
    key: &str,
    source: &str,
) -> bool {
    let mut changed = false;
    let was = cloud.show;
    ui.checkbox(&mut cloud.show, RichText::new(name).strong());
    if was != cloud.show {
        cloud.frames.clear();
        cloud.source = None;
        cloud.moment = None;
        changed = true;
    }
    ui.indent(key, |ui| {
        ui.weak(source);
        if !cloud.show {
            return;
        }
        ui.horizontal(|ui| {
            ui.label("Colour by")
                .on_hover_text("What the colour of each point tells");
            let mut choices = vec![
                (Colour::Height, "height"),
                (Colour::Distance, "distance"),
                (Colour::One, "one colour"),
            ];
            if key == "depth" {
                choices.insert(0, (Colour::Camera, "camera"));
            }
            for (colour, text) in choices {
                changed |= ui
                    .selectable_value(&mut cloud.colour, colour, text)
                    .changed();
            }
        });
        let size = egui::Slider::new(&mut cloud.size, 0.005..=0.1).text("point size  m");
        changed |= ui.add(size).on_hover_text(SIZE).changed();
        let decay = egui::Slider::new(&mut cloud.decay, 0.0..=30.0).text("keep for  s");
        changed |= ui.add(decay).on_hover_text(DECAY).changed();
    });
    changed
}
