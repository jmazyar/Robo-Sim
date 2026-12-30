//! What each sensor covers, drawn in the 3D view, and handles to move the
//! sensors over the robot with the mouse while Choose sensors is open. A
//! sensor on a link of the robot's arm moves with that link, and its handle
//! moves it in the link's frame.

use crate::editor::Editor;
use crate::fit;
use crate::sensors::Seen;
use crate::session::Session;
use crate::view::{COMMAND, over_view, to_bevy};
use crate::{Options, Show};
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy_egui::{EguiContexts, egui, input::EguiWantsInput};
use robo_msgs::{Lidar, RobotConfig, RobotKind};

/// Where a sensor sits, in metres, which way it looks and how far down, in
/// degrees, as Choose sensors has it.
type Place = [f64; 5];

/// A sensor's handle: its kind's key in the robot's file, and its place
/// among them.
type Grip = (&'static str, usize);

/// How far the coverage is drawn at most, in metres, so that it does not
/// fill the whole scene.
const REACH: f32 = 3.0;

/// Points on a whole ring, and on the rim of a range sensor's cone.
const ROUND: usize = 32;
const RIM: usize = 16;

/// How near the mouse must be to a handle to take it, in pixels.
const GRAB: f32 = 14.0;

const SHIFT: [KeyCode; 2] = [KeyCode::ShiftLeft, KeyCode::ShiftRight];
const ALT: [KeyCode; 2] = [KeyCode::AltLeft, KeyCode::AltRight];

/// The colours of the kinds, as the sensors' names show too.
const DEPTH: [f32; 3] = [0.3, 0.85, 1.0];
const COLOUR: [f32; 3] = [0.5, 0.6, 1.0];
const THERMAL: [f32; 3] = [1.0, 0.55, 0.2];
const SCANNER: [f32; 3] = [1.0, 0.35, 0.35];
const LIDAR_3D: [f32; 3] = [0.85, 0.45, 1.0];
const RANGE: [f32; 3] = [1.0, 0.85, 0.25];

/// How far from its link a sensor on the arm may be moved, in metres.
const ON_LINK: f64 = 0.5;

/// What the mouse is told it can do with a handle.
const HINT: &str = "Drag to move it";
const SLIDE_KEYS: &str = "Shift: up or down. Esc: cancel.";
const TURN_KEYS: &str = "Shift: up or down. Alt or right button: turn. Esc: cancel.";

/// What the mouse does with the handles.
#[derive(Resource, Default)]
pub struct Mount {
    /// The handle under the mouse.
    hover: Option<Grip>,
    drag: Option<Drag>,
}

impl Mount {
    /// A handle is being dragged, so the view must not turn or zoom.
    pub fn busy(&self) -> bool {
        self.drag.is_some()
    }
}

/// A handle being dragged.
struct Drag {
    grip: Grip,
    /// Where the sensor sat before, and where it sits now.
    from: Place,
    place: Place,
    /// The robot it belongs to: when it starts again, the drag ends.
    generation: u32,
    /// The mouse's last place on the screen.
    last: Vec2,
    how: How,
    /// From where the mouse points on the sensor's level to the sensor.
    anchor: Option<Vec2>,
    /// Its height and the way it looks, before they are rounded.
    height: f64,
    yaw: f64,
    /// It looks one way, so it can be turned.
    looks: bool,
    room: Room,
    /// The link of the robot's arm that it sits on, if any: its place is in
    /// that link's frame.
    link: Option<String>,
}

/// What a drag does now.
#[derive(Clone, Copy, PartialEq, Eq)]
enum How {
    /// Over the robot, at the same height.
    Slide,
    /// Up or down, with Shift.
    Lift,
    /// Round, with Alt or the right button.
    Turn,
}

/// Where a sensor may sit on the robot: half its length and width, and the
/// lowest and highest, in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Room {
    half: [f64; 2],
    low: f64,
    high: f64,
}

fn room(session: &Session, link: Option<&str>) -> Room {
    if link.is_some() {
        return Room {
            half: [ON_LINK; 2],
            low: -ON_LINK,
            high: ON_LINK,
        };
    }
    match &session.cfg.kind {
        RobotKind::Mobile(m) => Room {
            half: [m.size[0] / 2.0, m.size[1] / 2.0],
            low: 0.0,
            high: m.size[2] + 1.0,
        },
        RobotKind::Legged(l) => Room {
            half: [l.size[0] / 2.0, l.size[1] / 2.0],
            low: 0.0,
            high: l.size[2] + 1.0,
        },
        RobotKind::Drone(d) => Room {
            half: [d.arm_length; 2],
            low: -0.5,
            high: 0.5,
        },
        RobotKind::Arm(_) => {
            let reach = session.arm.map_or(1.0, |a| a.reach);
            Room {
                half: [reach; 2],
                low: -0.5,
                high: 2.0 * reach,
            }
        }
    }
}

/// What a sensor covers.
#[derive(Clone, Copy)]
enum Cover {
    /// A camera: how wide it sees in degrees, its pixels, and how far.
    View {
        fov: f64,
        size: [usize; 2],
        far: f64,
    },
    /// A 2D laser scanner: how wide it looks, and how far.
    Scan { fov: f64, far: f64 },
    /// A 3D lidar: how far down and up it looks, how wide, and how far.
    Spread {
        spread: [f64; 2],
        fov: f64,
        far: f64,
    },
    /// A range sensor's narrow cone: how wide, and how far.
    Cone { fov: f64, far: f64 },
}

/// One sensor of the robot's file, as the 3D view shows it.
struct Mark<'a> {
    key: &'static str,
    i: usize,
    name: &'a str,
    at: Place,
    /// The link of the robot's arm that it sits on, if any.
    on: Option<&'a str>,
    connected: bool,
    cover: Cover,
    rgb: [f32; 3],
}

/// Calls `f` with each sensor of the robot's file that covers something.
fn each<'a>(cfg: &'a RobotConfig, mut f: impl FnMut(Mark<'a>)) {
    let cameras = [("camera", cfg.cameras()), ("thermal", cfg.thermals())];
    for (key, all) in cameras {
        for (i, c) in all.iter().enumerate() {
            let rgb = match key {
                "thermal" => THERMAL,
                _ if c.depth => DEPTH,
                _ => COLOUR,
            };
            let [x, y, z] = c.position;
            let cover = Cover::View {
                fov: c.fov,
                size: c.size,
                far: c.range,
            };
            f(Mark {
                key,
                i,
                name: &c.name,
                at: [x, y, z, c.yaw, c.tilt],
                on: c.on.as_deref(),
                connected: c.connected,
                cover,
                rgb,
            });
        }
    }
    let lidars = cfg.lidars();
    // One made of a camera or a 3D lidar shows as that sensor.
    if !lidars.iter().any(Lidar::is_made) {
        for (i, l) in lidars.iter().enumerate() {
            let [x, y, z] = l.position;
            f(Mark {
                key: "lidar",
                i,
                name: &l.name,
                at: [x, y, z, 0.0, 0.0],
                on: l.on.as_deref(),
                connected: l.connected,
                cover: Cover::Scan {
                    fov: l.fov,
                    far: l.range,
                },
                rgb: SCANNER,
            });
        }
    }
    for (i, l) in cfg.lidars_3d().iter().enumerate() {
        let [x, y, z] = l.position;
        f(Mark {
            key: "lidar_3d",
            i,
            name: &l.name,
            at: [x, y, z, 0.0, 0.0],
            on: l.on.as_deref(),
            connected: l.connected,
            cover: Cover::Spread {
                spread: l.spread,
                fov: l.fov,
                far: l.range,
            },
            rgb: LIDAR_3D,
        });
    }
    for (i, r) in cfg.ranges().iter().enumerate() {
        let [x, y, z] = r.position;
        let (fov, _, far) = r.reach();
        f(Mark {
            key: "ranges",
            i,
            name: &r.name,
            at: [x, y, z, r.yaw, r.tilt],
            on: r.on.as_deref(),
            connected: r.connected,
            cover: Cover::Cone { fov, far },
            rgb: RANGE,
        });
    }
}

/// Where the sensor of `grip` sits, whether it looks one way, and the link
/// of the robot's arm that it sits on, if any.
fn find(cfg: &RobotConfig, grip: Grip) -> Option<(Place, bool, Option<&str>)> {
    let mut found = None;
    each(cfg, |mark| {
        if (mark.key, mark.i) == grip {
            let looks = matches!(mark.cover, Cover::View { .. } | Cover::Cone { .. });
            found = Some((mark.at, looks, mark.on));
        }
    });
    found
}

/// The robot's place in the world, to put what is on it there.
#[derive(Clone, Copy)]
struct Frame {
    at: Vec3,
    turn: Quat,
}

impl Frame {
    /// Where the robot is drawn now.
    fn of(session: &Session) -> Self {
        let pose = session.true_pose();
        Self {
            at: Vec3::from(pose.position.map(|v| v as f32)),
            turn: Quat::from_array(pose.orientation.map(|v| v as f32)),
        }
    }

    /// Where a link of the robot's arm is drawn now. None without it.
    fn of_link(session: &Session, link: &str) -> Option<Self> {
        let (at, turn) = session.link_place(link)?;
        Some(Self {
            at: Vec3::from(at),
            turn: Quat::from_array(turn),
        })
    }

    /// Where a sensor is: on the robot, `body`, or on a link of its arm.
    /// None while that link is not known.
    fn on(session: &Session, body: Self, link: Option<&str>) -> Option<Self> {
        match link {
            None => Some(body),
            Some(link) => Self::of_link(session, link),
        }
    }

    /// From the robot's axes to Bevy's.
    fn world(&self, p: Vec3) -> Vec3 {
        to_bevy() * (self.at + self.turn * p)
    }

    /// A ray from `origin` along `way` in Bevy's axes, in the robot's.
    fn local(&self, origin: Vec3, way: Vec3) -> (Vec3, Vec3) {
        let (flat, undo) = (to_bevy().inverse(), self.turn.inverse());
        (undo * (flat * origin - self.at), undo * (flat * way))
    }
}

/// A turn that looks `yaw` degrees left of ahead and `tilt` degrees down.
fn aim(yaw: f32, tilt: f32) -> Quat {
    Quat::from_rotation_z(yaw.to_radians()) * Quat::from_rotation_y(tilt.to_radians())
}

/// The far corners of a camera's view `far` metres ahead along x: upper
/// left, upper right, lower right and lower left.
fn frustum(fov: f64, [w, h]: [usize; 2], far: f32) -> [Vec3; 4] {
    let half = (fov.clamp(1.0, 170.0) / 2.0).to_radians() as f32;
    let across = far * half.tan();
    let aspect = if w == 0 { 1.0 } else { h as f32 / w as f32 };
    let up = across * aspect;
    [
        Vec3::new(far, across, up),
        Vec3::new(far, -across, up),
        Vec3::new(far, -across, -up),
        Vec3::new(far, across, -up),
    ]
}

/// Points on an arc `fov` degrees wide around ahead, `radius` from the
/// middle and `up` above it. All the way round, it closes.
fn arc(fov: f64, radius: f32, up: f32) -> impl Iterator<Item = Vec3> {
    let fov = fov.clamp(1.0, 360.0) as f32;
    let steps = ((ROUND as f32 * fov / 360.0).ceil() as usize).max(2);
    (0..=steps).map(move |k| {
        let a = (fov * (k as f32 / steps as f32 - 0.5)).to_radians();
        Vec3::new(radius * a.cos(), radius * a.sin(), up)
    })
}

/// Points on the rim of a cone `fov` degrees wide and `far` long that looks
/// ahead along x.
fn rim(fov: f64, far: f32) -> impl Iterator<Item = Vec3> {
    let half = (fov.clamp(0.5, 170.0) / 2.0).to_radians() as f32;
    let (ahead, wide) = (far * half.cos(), far * half.sin());
    (0..=RIM).map(move |k| {
        let a = std::f32::consts::TAU * k as f32 / RIM as f32;
        Vec3::new(ahead, wide * a.cos(), wide * a.sin())
    })
}

/// Where a ray from `origin` along `way` meets the level `z` high, all in
/// the robot's axes.
fn on_level(origin: Vec3, way: Vec3, z: f32) -> Option<Vec2> {
    if way.z.abs() < 1e-4 {
        return None;
    }
    let t = (z - origin.z) / way.z;
    if t <= 0.0 {
        return None;
    }
    Some((origin + way * t).truncate())
}

/// To the nearest centimetre.
fn snap(v: f64) -> f64 {
    let r = (v * 100.0).round() / 100.0;
    // Not -0.00.
    if r == 0.0 { 0.0 } else { r }
}

/// `v` to the nearest centimetre, but no farther from 0 than `half`.
fn keep_within(v: f64, half: f64) -> f64 {
    let bound = (half.max(0.0) * 100.0).floor() / 100.0;
    snap(v).clamp(-bound, bound)
}

/// A way to look, to the nearest degree, from -180 to 180.
fn turned(yaw: f64) -> f64 {
    (yaw.round() + 180.0).rem_euclid(360.0) - 180.0
}

/// Whether anything of this module shows: coverage, and the handles while
/// Choose sensors is open. Only the Sensor coverage button shows the
/// coverage of every sensor, so that turning it off always hides it.
fn shown(show: &Show, session: &Session) -> (bool, bool) {
    let handles = show.fit && !session.is_real();
    (handles || show.coverage, handles)
}

/// Draws what each sensor covers while Sensor coverage is on, and while
/// Choose sensors is open the handles to move them, with the coverage of
/// the sensor being moved, under the mouse or open in its list.
/// The sensor under the mouse, and the one whose row in Choose sensors is
/// open or under the mouse, are drawn brighter.
pub fn draw(
    session: Res<Session>,
    show: Res<Show>,
    mount: Res<Mount>,
    kept: Res<fit::Kept>,
    mut gizmos: Gizmos,
) {
    let (on, handles) = shown(&show, &session);
    if !on {
        return;
    }
    let body = Frame::of(&session);
    let drag = mount.drag.as_ref();
    let lit = kept.lit().filter(|_| show.fit);
    each(&session.cfg, |mut mark| {
        let grip = (mark.key, mark.i);
        let dragged = drag.filter(|d| d.grip == grip);
        if let Some(d) = dragged {
            mark.at = d.place;
        }
        let Some(frame) = Frame::on(&session, body, mark.on) else {
            return;
        };
        let strong = dragged.is_some() || mount.hover == Some(grip) || lit == Some(grip);
        if show.coverage || strong {
            draw_cover(&mut gizmos, frame, &mark, strong);
        }
        if handles {
            let [x, y, z, ..] = mark.at.map(|v| v as f32);
            let size = if strong { 0.04 } else { 0.025 };
            let color = Color::srgb(1.0, 1.0, 1.0);
            gizmos.sphere(frame.world(Vec3::new(x, y, z)), size, color);
        }
    });
}

/// One sensor's coverage, as lines: brighter for the one under the mouse,
/// fainter for one that is not connected.
fn draw_cover(gizmos: &mut Gizmos, frame: Frame, mark: &Mark, strong: bool) {
    let [r, g, b] = mark.rgb;
    let alpha = match (strong, mark.connected) {
        (true, _) => 1.0,
        (false, true) => 0.55,
        (false, false) => 0.2,
    };
    let color = Color::srgba(r, g, b, alpha);
    let [x, y, z, yaw, tilt] = mark.at.map(|v| v as f32);
    let base = Vec3::new(x, y, z);
    let turn = aim(yaw, tilt);
    let put = |p: Vec3| frame.world(base + turn * p);
    let reach = |far: f64| (far as f32).clamp(0.05, REACH);
    let middle = put(Vec3::ZERO);
    match mark.cover {
        Cover::View { fov, size, far } => {
            let corners = frustum(fov, size, reach(far)).map(put);
            for corner in corners {
                gizmos.line(middle, corner, color);
            }
            let around = corners.into_iter().chain([corners[0]]);
            gizmos.linestrip(around, color);
        }
        Cover::Scan { fov, far } if fov >= 360.0 => {
            gizmos.linestrip(arc(fov, reach(far), 0.0).map(put), color);
        }
        Cover::Scan { fov, far } => {
            let fan = arc(fov, reach(far), 0.0).map(put);
            let fan = std::iter::once(middle).chain(fan).chain([middle]);
            gizmos.linestrip(fan, color);
        }
        Cover::Spread { spread, fov, far } => {
            let far = reach(far);
            // Half its width, for the edge on the left of one that looks
            // only forward.
            let half = (fov.clamp(1.0, 360.0) / 2.0).to_radians() as f32;
            for a in [spread[1], -spread[0]] {
                let a = (a as f32).to_radians();
                let (radius, up) = (far * a.cos(), far * a.sin());
                gizmos.linestrip(arc(fov, radius, up).map(put), color);
                for p in arc(fov, radius, up).step_by(ROUND / 8) {
                    gizmos.line(middle, put(p), color);
                }
                if fov < 360.0 {
                    let edge = Vec3::new(radius * half.cos(), radius * half.sin(), up);
                    gizmos.line(middle, put(edge), color);
                }
            }
        }
        Cover::Cone { fov, far } => {
            let far = reach(far);
            gizmos.linestrip(rim(fov, far).map(put), color);
            for p in rim(fov, far).step_by(RIM / 4) {
                gizmos.line(middle, put(p), color);
            }
        }
    }
}

/// The handle nearest to `cursor` on the screen, if one is near enough.
fn nearest(
    session: &Session,
    body: Frame,
    camera: &Camera,
    at: &GlobalTransform,
    cursor: Vec2,
) -> Option<Grip> {
    let mut best: Option<(f32, Grip)> = None;
    each(&session.cfg, |mark| {
        let Some(frame) = Frame::on(session, body, mark.on) else {
            return;
        };
        let [x, y, z, ..] = mark.at.map(|v| v as f32);
        let spot = frame.world(Vec3::new(x, y, z));
        let Ok(spot) = camera.world_to_viewport(at, spot) else {
            return;
        };
        let away = spot.distance(cursor);
        if away < GRAB && best.is_none_or(|(b, _)| away < b) {
            best = Some((away, (mark.key, mark.i)));
        }
    });
    best.map(|(_, grip)| grip)
}

/// While Choose sensors is open: a left drag on a sensor's handle moves it
/// over the robot, to the centimetre and within its body; with Shift up or
/// down; with Alt or the right button, a camera or range sensor turns. Let
/// go, it is written into the robot's file and the robot starts again. Esc
/// leaves it where it was. Runs before [`crate::view::move_camera`], which
/// leaves the mouse alone meanwhile.
#[allow(clippy::too_many_arguments)] // a system, which gets what it needs
pub fn drag(
    mut session: ResMut<Session>,
    options: Res<Options>,
    show: Res<Show>,
    editor: Res<Editor>,
    mut mount: ResMut<Mount>,
    camera: Single<(&Camera, &GlobalTransform), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
    buttons: Res<ButtonInput<MouseButton>>,
    keys: Res<ButtonInput<KeyCode>>,
    egui: Res<EguiWantsInput>,
    seen: Res<Seen>,
    mut kept: ResMut<fit::Kept>,
) {
    let on = shown(&show, &session).1 && !editor.open && !options.place_robot;
    if !on {
        if mount.hover.is_some() || mount.drag.is_some() {
            *mount = Mount::default();
        }
        return;
    }
    let (camera, at) = *camera;
    let body = Frame::of(&session);
    let cursor = window.cursor_position();
    if let Some(mut d) = mount.drag.take() {
        if keys.just_pressed(KeyCode::Escape) || d.generation != session.generation {
            return;
        }
        if !buttons.any_pressed([MouseButton::Left, MouseButton::Right]) {
            if d.place != d.from {
                let (key, i) = d.grip;
                fit::move_sensor(&mut session, &options, &mut kept, key, i, d.place);
            }
            return;
        }
        // One on a link of the arm moves in that link's frame.
        let frame = Frame::on(&session, body, d.link.as_deref());
        if let (Some(cursor), Some(frame)) = (cursor, frame) {
            let turning = keys.any_pressed(ALT) || buttons.pressed(MouseButton::Right);
            steer(&mut d, frame, (camera, at), cursor, turning, &keys);
        }
        mount.drag = Some(d);
        return;
    }
    let over = over_view(camera, &window, &egui) && !seen.has_mouse();
    let hover = match cursor {
        Some(c) if over => nearest(&session, body, camera, at, c),
        _ => None,
    };
    if mount.hover != hover {
        mount.hover = hover;
    }
    let (Some(grip), Some(cursor)) = (hover, cursor) else {
        return;
    };
    let right = buttons.just_pressed(MouseButton::Right);
    let left = buttons.just_pressed(MouseButton::Left) && !keys.any_pressed(COMMAND);
    if !(left || right) {
        return;
    }
    let Some((place, looks, link)) = find(&session.cfg, grip) else {
        return;
    };
    // Only one that looks one way turns: for others, the right button
    // turns the view as always.
    if right && !looks {
        return;
    }
    mount.drag = Some(Drag {
        grip,
        from: place,
        place,
        generation: session.generation,
        last: cursor,
        how: How::Slide,
        anchor: None,
        height: place[2],
        yaw: place[3],
        looks,
        room: room(&session, link),
        link: link.map(str::to_owned),
    });
}

/// Moves the dragged sensor as the mouse moved to `cursor`.
fn steer(
    d: &mut Drag,
    frame: Frame,
    (camera, at): (&Camera, &GlobalTransform),
    cursor: Vec2,
    turning: bool,
    keys: &ButtonInput<KeyCode>,
) {
    let how = match (d.looks && turning, keys.any_pressed(SHIFT)) {
        (true, _) => How::Turn,
        (false, true) => How::Lift,
        (false, false) => How::Slide,
    };
    if how != d.how {
        (d.how, d.anchor) = (how, None);
        (d.height, d.yaw) = (d.place[2], d.place[3]);
    }
    let moved = cursor - d.last;
    d.last = cursor;
    match how {
        How::Slide => {
            let Ok(ray) = camera.viewport_to_world(at, cursor) else {
                return;
            };
            let (origin, way) = frame.local(ray.origin, *ray.direction);
            let Some(hit) = on_level(origin, way, d.place[2] as f32) else {
                return;
            };
            let sensor = Vec2::new(d.place[0] as f32, d.place[1] as f32);
            let to = hit + *d.anchor.get_or_insert(sensor - hit);
            // A click without a move leaves it where it is.
            if moved != Vec2::ZERO {
                d.place[0] = keep_within(f64::from(to.x), d.room.half[0]);
                d.place[1] = keep_within(f64::from(to.y), d.room.half[1]);
            }
        }
        How::Lift => {
            let [x, y, z, ..] = d.place.map(|v| v as f32);
            let sensor = frame.world(Vec3::new(x, y, z));
            let away = at.translation().distance(sensor);
            // About as far as the mouse moved over the sensor.
            let lift = f64::from(moved.y * away) * 0.0014;
            d.height = (d.height - lift).clamp(d.room.low, d.room.high);
            d.place[2] = snap(d.height);
        }
        How::Turn => {
            d.yaw -= f64::from(moved.x) * 0.5;
            d.place[3] = turned(d.yaw);
        }
    }
}

/// The sensors' names beside them in the 3D view; for the one under the
/// mouse, what to do with it; and while one is dragged, where it is.
pub fn names(
    mut contexts: EguiContexts,
    session: Res<Session>,
    show: Res<Show>,
    mount: Res<Mount>,
    camera: Single<(&Camera, &GlobalTransform), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
) -> Result {
    let (on, handles) = shown(&show, &session);
    if !on {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let (camera, at) = *camera;
    // While another tab hides the view, it draws nothing.
    if !camera.is_active {
        return Ok(());
    }
    let Some(view) = camera.logical_viewport_rect() else {
        return Ok(());
    };
    // From the window's pixels to egui's points.
    let scale = window.scale_factor() / ctx.pixels_per_point();
    let painter = ctx.layer_painter(egui::LayerId::background());
    let body = Frame::of(&session);
    let drag = mount.drag.as_ref();
    // Where names are written already: sensors close together, such as a
    // camera under a 3D lidar, get their names one above the other.
    let mut taken: Vec<egui::Pos2> = Vec::new();
    each(&session.cfg, |mut mark| {
        let grip = (mark.key, mark.i);
        let dragged = drag.filter(|d| d.grip == grip);
        if let Some(d) = dragged {
            mark.at = d.place;
        }
        let Some(frame) = Frame::on(&session, body, mark.on) else {
            return;
        };
        let [x, y, z, ..] = mark.at.map(|v| v as f32);
        let spot = frame.world(Vec3::new(x, y, z)) + Vec3::Y * 0.06;
        let Ok(spot) = camera.world_to_viewport(at, spot) else {
            return;
        };
        if !view.contains(spot) {
            return;
        }
        let mut spot = egui::pos2(spot.x * scale, spot.y * scale);
        while taken.iter().any(|t| near(*t, spot)) {
            spot.y -= LINE;
        }
        taken.push(spot);
        let [r, g, b] = mark.rgb.map(|c| (c * 255.0) as u8);
        let color = egui::Color32::from_rgb(r, g, b);
        match dragged {
            Some(d) => label(&painter, spot, &where_text(mark.name, d), color),
            None if handles && mount.hover == Some(grip) => {
                let text = format!("{}\n{HINT}", mark.name);
                label(&painter, spot, &text, color);
            }
            None => label(&painter, spot, mark.name, color),
        }
    });
    Ok(())
}

/// Where a dragged sensor is, as the robot's file will have it, and what
/// else the mouse can do.
fn where_text(name: &str, d: &Drag) -> String {
    let [x, y, z, yaw, _] = d.place;
    let at = match &d.link {
        Some(link) => format!("x {x:.2}, y {y:.2}, z {z:.2} m from {link}"),
        None => format!("{x:.2} m ahead, {y:.2} m left, {z:.2} m up"),
    };
    if d.looks {
        format!("{name}\n{at}, turned {yaw:.0}°\n{TURN_KEYS}")
    } else {
        format!("{name}\n{at}\n{SLIDE_KEYS}")
    }
}

/// Text with a shadow, so that it reads on any background.
/// The height of a name, in points.
const LINE: f32 = 14.0;

/// Whether names written at `a` and `b` would cover each other.
fn near(a: egui::Pos2, b: egui::Pos2) -> bool {
    (a.y - b.y).abs() < LINE && (a.x - b.x).abs() < 80.0
}

fn label(painter: &egui::Painter, at: egui::Pos2, text: &str, color: egui::Color32) {
    let font = egui::FontId::proportional(12.0);
    let bottom = egui::Align2::CENTER_BOTTOM;
    let below = at + egui::vec2(1.0, 1.0);
    painter.text(below, bottom, text, font.clone(), egui::Color32::BLACK);
    painter.text(at, bottom, text, font, color);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Vec3, b: Vec3) -> bool {
        a.distance(b) < 1e-4
    }

    #[test]
    fn a_camera_sees_as_wide_as_its_fov_and_as_high_as_its_picture() {
        let square = frustum(90.0, [100, 100], 2.0);
        assert!(close(square[0], Vec3::new(2.0, 2.0, 2.0)));
        assert!(close(square[2], Vec3::new(2.0, -2.0, -2.0)));
        let wide = frustum(90.0, [160, 120], 2.0);
        assert!(close(wide[3], Vec3::new(2.0, 2.0, -1.5)));
    }

    #[test]
    fn cameras_turn_left_and_look_down() {
        assert!(close(aim(90.0, 0.0) * Vec3::X, Vec3::Y));
        assert!(close(aim(0.0, 90.0) * Vec3::X, -Vec3::Z));
        assert!(close(aim(180.0, 0.0) * Vec3::X, -Vec3::X));
    }

    #[test]
    fn a_whole_ring_closes_and_a_fan_spans_its_fov() {
        let ring: Vec<Vec3> = arc(360.0, 2.0, 0.5).collect();
        assert!(close(ring[0], *ring.last().expect("points")));
        let on_ring = |p: &Vec3| (p.truncate().length() - 2.0).abs() < 1e-4;
        assert!(ring.iter().all(on_ring));
        assert!(ring.iter().all(|p| p.z == 0.5));
        let fan: Vec<Vec3> = arc(90.0, 1.0, 0.0).collect();
        let half = std::f32::consts::FRAC_PI_4;
        assert!(close(fan[0], Vec3::new(half.cos(), -half.sin(), 0.0)));
        let last = *fan.last().expect("points");
        assert!(close(last, Vec3::new(half.cos(), half.sin(), 0.0)));
    }

    #[test]
    fn a_cones_rim_is_as_far_as_it_reaches() {
        assert!(rim(30.0, 2.0).all(|p| (p.length() - 2.0).abs() < 1e-4));
        assert!(rim(30.0, 2.0).all(|p| p.x > 1.9));
    }

    #[test]
    fn a_ray_meets_a_level_ahead_only() {
        let down = Vec3::new(1.0, 0.0, -1.0);
        let hit = on_level(Vec3::new(0.0, 0.0, 2.0), down, 0.0);
        assert_eq!(hit, Some(Vec2::new(2.0, 0.0)));
        assert_eq!(on_level(Vec3::Z, Vec3::X, 0.0), None);
        assert_eq!(on_level(Vec3::Z, Vec3::Z, 0.0), None);
    }

    #[test]
    fn the_mouse_points_at_the_robots_own_coordinates() {
        // At x = 1, looking along y.
        let frame = Frame {
            at: Vec3::X,
            turn: Quat::from_rotation_z(std::f32::consts::FRAC_PI_2),
        };
        // A sensor 0.5 m ahead of it, 0.3 m up, seen from straight above.
        let above = to_bevy() * Vec3::new(1.0, 0.5, 5.0);
        let (origin, way) = frame.local(above, to_bevy() * -Vec3::Z);
        let hit = on_level(origin, way, 0.3).expect("a hit");
        assert!(hit.distance(Vec2::new(0.5, 0.0)) < 1e-4);
        let sensor = frame.world(Vec3::new(0.5, 0.0, 0.3));
        assert!(close(sensor, to_bevy() * Vec3::new(1.0, 0.5, 0.3)));
    }

    #[test]
    fn places_snap_to_centimetres_on_the_body() {
        assert_eq!(snap(0.234), 0.23);
        assert_eq!(snap(-0.001), 0.0);
        assert_eq!(keep_within(0.7, 0.3), 0.3);
        assert_eq!(keep_within(-0.7, 0.255), -0.25);
        assert_eq!(keep_within(0.126, 0.3), 0.13);
    }

    #[test]
    fn ways_to_look_wrap_round() {
        assert_eq!(turned(190.0), -170.0);
        assert_eq!(turned(-181.0), 179.0);
        assert_eq!(turned(44.6), 45.0);
    }
}
