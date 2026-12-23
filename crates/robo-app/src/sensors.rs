//! The robot's camera, depth camera and 3D points. A simulated robot gets them
//! from the simulation, also when its file has no such sensors, and a real
//! robot from its topics.

use crate::Show;
use crate::panel::{MENU_HEIGHT, PANEL_WIDTH};
use crate::real::{PictureView, RealWindow};
use crate::session::{RealRobot, Session};
use crate::theme::orange;
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::{Color32, RichText};
use robo_link::{Cloud, Picture};
use robo_msgs::Pose;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// How often a simulated sensor measures, and real points are placed.
const EVERY: Duration = Duration::from_millis(250);
/// More points than this are not drawn.
const MOST_DRAWN: usize = 20_000;

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub enum Sensor {
    #[default]
    Camera,
    Depth,
    Points,
    Thermal,
}

/// What the sensors window shows, and the points for the 3D view.
#[derive(Resource, Default)]
pub struct Seen {
    sensor: Sensor,
    /// The 3D view leaves the points out.
    pub hide_points: bool,
    /// What was measured, in the world. z is up.
    pub points: Vec<[f32; 3]>,
    picture: Option<Arc<Picture>>,
    /// The simulated camera's picture with its colours and distances, and
    /// where the robot stood, so that the depth display looks only once.
    camera: Option<(u32, Arc<Picture>, Pose)>,
    /// Why there is nothing to show.
    problem: Option<String>,
    texture: PictureView,
    /// When it was last due to measure, and with which sensor.
    made: Option<(Instant, Sensor)>,
    /// When the points last changed.
    changed: Option<Instant>,
    /// The simulation when it was measured, and with which sensor: while it
    /// stays the same, so does what is measured.
    moment: Option<(Moment, Sensor)>,
    /// Points clicked in the picture, to measure between: where in the
    /// picture, from 0 to 1, and where in front of the camera, in metres.
    marks: Vec<([f32; 2], [f32; 3])>,
}

impl Seen {
    /// When the points were measured last.
    pub fn made(&self) -> Option<Instant> {
        self.changed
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

/// Measures, while the window is open.
pub fn update(session: Res<Session>, show: Res<Show>, mut seen: ResMut<Seen>) {
    if !show.sensors {
        if seen.made.is_some() {
            *seen = Seen {
                sensor: seen.sensor,
                hide_points: seen.hide_points,
                ..default()
            };
        }
        return;
    }
    let seen = &mut *seen;
    let due = match seen.made {
        Some((at, sensor)) => sensor != seen.sensor || at.elapsed() >= EVERY,
        None => true,
    };
    let real = session.real_robot().filter(|_| !session.is_practice());
    if let Some(robot) = real {
        seen.camera = None;
        seen.moment = None;
        from_robot(&session, robot, seen, due);
        if due {
            seen.changed = Some(Instant::now());
        }
    } else if due {
        // Measured again only when something moved, or another sensor is chosen.
        let moment = Some((Moment::of(&session), seen.sensor));
        if seen.moment != moment {
            simulate(&session, seen);
            seen.moment = moment;
            seen.changed = Some(Instant::now());
        }
    }
    if due {
        seen.made = Some((Instant::now(), seen.sensor));
    }
}

fn simulate(session: &Session, seen: &mut Seen) {
    let sim = session.sim();
    seen.problem = None;
    seen.camera = None;
    match seen.sensor {
        Sensor::Camera | Sensor::Depth => {
            let look = sim.look(&session.cfg.camera().0);
            // The simulated camera also knows how far each pixel is.
            let camera = Arc::new(Picture {
                width: look.width,
                height: look.height,
                rgba: look.rgba,
                metres: look.depth,
            });
            seen.picture = Some(match seen.sensor {
                Sensor::Depth => {
                    let (w, h) = (camera.width, camera.height);
                    Arc::new(Picture::from_depth(w, h, &camera.metres))
                }
                _ => camera.clone(),
            });
            seen.camera = Some((session.generation, camera, sim.truth().pose));
            seen.points = look.points;
        }
        Sensor::Points => {
            seen.picture = None;
            seen.points = match session.cfg.lidar_3d() {
                Some((lidar, _)) => sim.sweep(&lidar),
                None => Vec::new(),
            };
        }
        Sensor::Thermal => {
            let own = session.cfg.thermal().cloned();
            let heat = sim.feel(&own.unwrap_or_else(|| session.cfg.camera().0));
            seen.picture = Some(Arc::new(thermal_picture(&heat)));
            seen.points = Vec::new();
        }
    }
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

/// The real robot's newest picture and points. The points are placed in
/// the world only when `due`, because that takes long.
fn from_robot(session: &Session, robot: &RealRobot, seen: &mut Seen, due: bool) {
    let topics = &session.cfg.topics;
    if due {
        seen.points = match &robot.cloud {
            Some(Ok(cloud)) => place(session, cloud),
            _ => Vec::new(),
        };
    }
    seen.picture = None;
    seen.problem = None;
    let (topic, arrived) = match seen.sensor {
        Sensor::Camera => (&topics.camera, robot.picture.as_ref()),
        Sensor::Depth => (&topics.depth, robot.depth.as_ref()),
        Sensor::Thermal => (&topics.thermal, robot.thermal.as_ref()),
        Sensor::Points => {
            if !topics.cloud.is_empty() {
                seen.problem = match &robot.cloud {
                    None => Some(format!("Waiting for points on '{}'.", topics.cloud)),
                    Some(Err(problem)) => Some(problem.clone()),
                    Some(Ok(_)) => None,
                };
            }
            return;
        }
    };
    if topic.is_empty() {
        return;
    }
    match arrived {
        None => seen.problem = Some(format!("Waiting for pictures on '{topic}'.")),
        Some(Err(problem)) => seen.problem = Some(problem.clone()),
        Some(Ok(picture)) => seen.picture = Some(picture.clone()),
    }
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

pub fn window(
    mut contexts: EguiContexts,
    session: Res<Session>,
    mut show: ResMut<Show>,
    mut seen: ResMut<Seen>,
    mut real: ResMut<RealWindow>,
) -> Result {
    if std::mem::take(&mut real.show_sensors) {
        show.sensors = true;
    }
    if !show.sensors {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let mut open = true;
    egui::Window::new("Sensors")
        .open(&mut open)
        .default_pos([PANEL_WIDTH + 20.0, MENU_HEIGHT + 60.0])
        .default_width(480.0)
        .show(ctx, |ui| contents(ui, &session, &mut seen));
    show.sensors = open;
    Ok(())
}

fn contents(ui: &mut egui::Ui, session: &Session, seen: &mut Seen) {
    ui.horizontal(|ui| {
        ui.selectable_value(&mut seen.sensor, Sensor::Camera, "Camera")
            .on_hover_text("A picture of what its camera sees");
        ui.selectable_value(&mut seen.sensor, Sensor::Depth, "Depth")
            .on_hover_text("How far away everything is: light is near, dark is far");
        ui.selectable_value(&mut seen.sensor, Sensor::Points, "3D points")
            .on_hover_text("What a 3D lidar measures, seen from above");
        ui.selectable_value(&mut seen.sensor, Sensor::Thermal, "Thermal")
            .on_hover_text("How warm everything is: people are warm");
    });
    ui.separator();
    if session.real_robot().is_some() && !session.is_practice() {
        about_real(ui, session, seen.sensor);
    } else {
        about_simulated(ui, session, seen.sensor);
    }
    if let Some(problem) = &seen.problem {
        ui.colored_label(orange(), problem);
    }
    if seen.sensor == Sensor::Points {
        top_view(ui, session, &seen.points);
    } else if let Some(picture) = seen.picture.clone() {
        show_picture(ui, seen, &picture, session.cfg.camera().0.fov);
    }
    let mut shown = !seen.hide_points;
    let count = seen.points.len();
    ui.checkbox(
        &mut shown,
        format!("Show the {count} points in the 3D view"),
    );
    seen.hide_points = !shown;
}

const OWN_CAMERA: &str = "What the robot's camera sees.";
const OWN_THERMAL: &str = "What the robot's thermal camera feels: people are warm.";
const NO_THERMAL: &str = "The robot's file has no thermal camera, so this is what one in the \
     place of its camera would feel: people are warm, the rest is as warm as the room.";
const NO_CAMERA: &str =
    "The robot's file has no camera, so this is what one at its front would see.";
const DEPTH: &str =
    "How far away everything is, as depth cameras measure it: light is near, dark is far.";
const NO_LIDAR: &str =
    "Arms have no 3D lidar. With Camera or Depth chosen, the 3D view shows the camera's points.";
const OWN_LIDAR: &str = "What the robot's 3D lidar measures.";
const MADE_UP_LIDAR: &str =
    "The robot's file has no 3D lidar, so this is what one on top of it would measure.";
const COLOURS: &str = "Seen from above: blue is low, red is high.";
const PLACES: &str =
    "Positions are x ahead, y left and z up, in metres. Tilt and fov are in degrees.";
const EDIT: &str = "Robot > Choose sensors… writes the file for you, and Robot > Robot properties… moves a sensor. Or edit the file in any text editor, then load the robot again.";

/// What a simulated sensor is, and how to put it somewhere else.
fn about_simulated(ui: &mut egui::Ui, session: &Session, sensor: Sensor) {
    let (camera, own_camera) = session.cfg.camera();
    let lidar = session.cfg.lidar_3d();
    let text = match (sensor, &lidar) {
        (Sensor::Camera, _) if own_camera => OWN_CAMERA,
        (Sensor::Camera, _) => NO_CAMERA,
        (Sensor::Depth, _) => DEPTH,
        (Sensor::Points, None) => NO_LIDAR,
        (Sensor::Points, Some((_, true))) => OWN_LIDAR,
        (Sensor::Points, Some((_, false))) => MADE_UP_LIDAR,
        (Sensor::Thermal, _) if session.cfg.thermal().is_some() => OWN_THERMAL,
        (Sensor::Thermal, _) => NO_THERMAL,
    };
    ui.label(text);
    if sensor == Sensor::Depth {
        let range = camera.range;
        ui.label(format!("Black is nothing within {range:.0} m."));
    }
    if sensor == Sensor::Points && lidar.is_some() {
        ui.label(COLOURS);
    }
    egui::CollapsingHeader::new("Put it somewhere else").show(ui, |ui| {
        ui.label("In the robot's file, under its [type…] table:");
        let [x, y, z] = camera.position;
        let [w, h] = camera.size;
        let (tilt, fov, range) = (camera.tilt, camera.fov, camera.range);
        let mut example = format!(
            "camera = {{ position = [{x:.2}, {y:.2}, {z:.2}], tilt = {tilt:.1}, fov = {fov:.1}, size = [{w}, {h}], range = {range:.1} }}"
        );
        if let Some((lidar, _)) = &lidar {
            let [x, y, z] = lidar.position;
            let (channels, rays, range) = (lidar.channels, lidar.rays, lidar.range);
            let [down, up] = lidar.spread;
            example += &format!(
                "\nlidar_3d = {{ position = [{x:.2}, {y:.2}, {z:.2}], channels = {channels}, rays = {rays}, spread = [{down:.1}, {up:.1}], range = {range:.1} }}"
            );
        }
        ui.add(egui::TextEdit::multiline(&mut example.as_str()).code_editor());
        ui.weak(PLACES);
        ui.weak(EDIT);
    });
}

/// Where a real robot's sensor comes from, or how to choose it.
fn about_real(ui: &mut egui::Ui, session: &Session, sensor: Sensor) {
    let topics = &session.cfg.topics;
    let (topic, key, what) = match sensor {
        Sensor::Camera => (&topics.camera, "camera", "camera"),
        Sensor::Depth => (&topics.depth, "depth", "depth camera"),
        Sensor::Thermal => (&topics.thermal, "thermal", "thermal camera"),
        Sensor::Points => (&topics.cloud, "cloud", "3D points"),
    };
    let kind = match sensor {
        Sensor::Camera | Sensor::Thermal => "Image or CompressedImage",
        Sensor::Depth => "Image, such as 16UC1",
        Sensor::Points => "PointCloud2",
    };
    if topic.is_empty() {
        ui.label(RichText::new(format!("No {what} topic is chosen yet.")).strong());
        ui.label(format!(
            "Choose it in Robot > Connect to a real robot…, on the Check page under Topics. Or write {key} = \"/its/topic\" under [topics] in the robot's file. Its type is sensor_msgs/{kind}."
        ));
        return;
    }
    let text = match sensor {
        Sensor::Camera | Sensor::Thermal => format!("From '{topic}'."),
        Sensor::Depth => format!("From '{topic}'. Light is near, dark is far, black is unknown."),
        Sensor::Points => {
            format!("From '{topic}', seen from above: blue is low, red is high.")
        }
    };
    ui.label(text);
}

const POINT_AT: &str =
    "Point at the picture to see how far that is. Click two points to measure between them.";
const AS_CLICKED: &str =
    "As measured when clicked. For a real camera, its fov in the robot's file must be right.";

/// The picture, and the distances in it, where they are known: under the
/// mouse, and between two clicked points.
fn show_picture(ui: &mut egui::Ui, seen: &mut Seen, picture: &Arc<Picture>, fov: f64) {
    let (w, h) = (picture.width, picture.height);
    let measured = picture.metres.len() == w * h && w > 0;
    let texture = seen.texture.show(ui.ctx(), "sensor", picture);
    let width = ui.available_width().max(160.0);
    let tall = h as f32 / w.max(1) as f32;
    let size = egui::vec2(width, width * tall);
    let image = egui::Image::new(texture)
        .fit_to_exact_size(size)
        .sense(egui::Sense::click());
    let mut response = ui.add(image);
    let rect = response.rect;
    // Where the mouse is in the picture, from 0 to 1, and that point.
    let at = |pos: egui::Pos2| {
        let along = (pos - rect.min) / rect.size();
        let u = ((along.x * w as f32) as usize).min(w - 1);
        let v = ((along.y * h as f32) as usize).min(h - 1);
        let metres = picture.metres[v * w + u];
        let point = (metres > 0.0).then(|| place_pixel([u, v], [w, h], fov, metres));
        ([along.x, along.y], point)
    };
    if measured && let Some(pos) = response.hover_pos() {
        let (_, point) = at(pos);
        let text = match point {
            Some([ahead, ..]) => format!("{ahead:.2} m away"),
            None => "Nothing measured here".to_owned(),
        };
        response = response.on_hover_text_at_pointer(text);
        if response.clicked()
            && let (spot, Some(point)) = at(pos)
        {
            if seen.marks.len() >= 2 {
                seen.marks.clear();
            }
            seen.marks.push((spot, point));
        }
    }
    let painter = ui.painter_at(rect);
    let place = |[x, y]: [f32; 2]| rect.min + egui::vec2(x, y) * rect.size();
    let mark = Color32::from_rgb(255, 210, 0);
    if let [(a, _), (b, _)] = seen.marks[..] {
        painter.line_segment([place(a), place(b)], egui::Stroke::new(2.0, mark));
    }
    for (spot, _) in &seen.marks {
        painter.circle_filled(place(*spot), 4.0, mark);
    }
    ui.weak(format!("{w} x {h} pixels"));
    if !measured {
        return;
    }
    match seen.marks[..] {
        [] => {
            ui.weak(POINT_AT);
        }
        [_] => {
            ui.weak("Click a second point.");
        }
        [(_, a), (_, b), ..] => {
            let d = [0, 1, 2].map(|i| a[i] - b[i]);
            let between = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            ui.horizontal(|ui| {
                let text = format!("{between:.2} m between the two points");
                ui.label(RichText::new(text).strong());
                if ui.small_button("Clear").clicked() {
                    seen.marks.clear();
                }
            });
            ui.weak(AS_CLICKED);
        }
    }
}

/// Where a pixel `metres` ahead is, in front of a camera that sees `fov`
/// degrees wide: ahead, left and up, in metres.
fn place_pixel([u, v]: [usize; 2], [w, h]: [usize; 2], fov: f64, metres: f32) -> [f32; 3] {
    let focal = w as f32 / 2.0 / (fov.to_radians() as f32 / 2.0).tan();
    let left = (w as f32 / 2.0 - u as f32 - 0.5) / focal;
    let up = (h as f32 / 2.0 - v as f32 - 0.5) / focal;
    [metres, left * metres, up * metres]
}

/// The points seen from above, with the robot in the middle facing up.
fn top_view(ui: &mut egui::Ui, session: &Session, points: &[[f32; 3]]) {
    let Some(pose) = robot_pose(session) else {
        return;
    };
    let (base, turn) = pose;
    let back = turn.inverse();
    let near: Vec<Vec3> = (points.iter())
        .map(|p| back * (Vec3::from(*p) - base))
        .collect();
    let reach = (near.iter())
        .map(|p| p.x.hypot(p.y))
        .fold(1.0, f32::max)
        .min(30.0);
    let side = ui.available_width().min(420.0);
    let (rect, _) = ui.allocate_exact_size(egui::vec2(side, side), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, egui::CornerRadius::same(4), Color32::from_gray(20));
    let scale = side / 2.0 / reach;
    let centre = rect.center();
    let every = points.len().div_ceil(MOST_DRAWN).max(1);
    for (p, world) in near.iter().zip(points).step_by(every) {
        // Ahead is up on the screen, and left is left.
        let at = centre + egui::vec2(-p.y, -p.x) * scale;
        let [r, g, b] = tint(world[2]).map(|c| (c * 255.0) as u8);
        let dot = egui::Rect::from_center_size(at, egui::vec2(2.0, 2.0));
        painter.rect_filled(dot, 0.0, Color32::from_rgb(r, g, b));
    }
    painter.circle_filled(centre, 4.0, Color32::WHITE);
    ui.weak(format!("Up is ahead. The edge is {reach:.1} m away."));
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
