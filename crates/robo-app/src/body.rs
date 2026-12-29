//! Poses: the joints of a robot's 3D model, and of its arm, turned with
//! sliders, or the model's with the mouse on handles in the 3D view, and
//! saved with a name in the robot's file. A route's step can then take the
//! pose. A body pose moves only the model: the simulated body keeps its
//! shape. Poses are made on the simulated robot: a real robot is not moved
//! from here.

use crate::editor::Editor;
use crate::files::write_atomic;
use crate::panel::{MENU_HEIGHT, PANEL_WIDTH};
use crate::programs::{Chats, Programs};
use crate::route::Route;
use crate::sensors::Seen;
use crate::session::Session;
use crate::theme::orange;
use crate::view::{COMMAND, over_view, to_bevy};
use crate::{Options, Show};
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy_egui::{EguiContexts, egui, input::EguiWantsInput};
use egui::RichText;
use robo_brain::kinematics::Chain;
use robo_msgs::{Arm, RobotConfig, RobotKind, Skin, Words};
use robo_sim::BodyJoint;
use std::collections::BTreeMap;
use std::f32::consts::{PI, TAU};
use std::path::PathBuf;

/// The window's title, also for the menu to bring it to the front.
pub const TITLE: &str = "Poses";

/// What the menu entry does.
pub const MENU_TIP: &str = "Turn the robot's joints by hand, and save poses for a route";
const NO_JOINTS_HERE: &str = "This robot is drawn as a simple shape, without a 3D model or an \
                              arm, so it has no joints to turn.";

const ABOUT: &str = "Turn the joints with the sliders, or drag the dots on the robot in the 3D \
                     view. A body pose moves only the 3D model: the simulated body keeps its \
                     shape. Save a pose with a name, and a route's step can take it.";
const ARM_ABOUT: &str = "The arm moves when you let go of a slider.";
const REAL: &str = "Poses are made on the simulated robot. Make them in the simulation: a real \
                    robot is not moved from this window.";
const NO_JOINTS: &str = "Its 3D model has no joints that turn.";
const NO_POSES: &str = "No poses saved yet.";
const REST: &str = "Every joint back to where the model rests";
const HOME: &str = "Back to the pose the arm starts in";
const SHOW: &str = "Turn the model's joints to this pose";
const SHOW_ARM: &str = "Move the arm to this pose";
const SAVE: &str = "Keep the joint angles set now under a name, in the robot's file. A route's \
                    step can then take this pose.";
const SAME_AS_REST: &str = "Turn a joint first: this is the pose the model rests in";
const WAITS: &str = "It moves once the app drives the robot.";

/// What the mouse is told it can do with a handle.
const HINT: &str = "Drag to turn it";
const DRAG_KEYS: &str = "Esc: cancel";

/// How near the mouse must be to a handle to take it, in pixels.
const GRAB: f32 = 14.0;
/// Closer to the joint than this on the screen, in pixels, the way round it
/// is unclear: the joint does not turn.
const NEAR_CENTRE: f32 = 8.0;
/// Below this, the joint's axis lies across the view, and an up or down
/// drag turns it instead of a drag around it.
const SIDE_ON: f32 = 0.3;
/// How far a joint turns per point the mouse moves up or down, in radians.
const TURN_PER_POINT: f64 = 0.01;
/// The tallest a list of joints gets before it scrolls, in points.
const JOINTS_HEIGHT: f32 = 320.0;
/// How long the model takes to get to a pose, in seconds: while the
/// simulation is paused, the window moves it on for this long.
const EASE: f32 = 1.0;

/// The joints of the chosen robot's model and the pose being made, while
/// the window is open.
#[derive(Resource, Default)]
pub struct Posing {
    /// The joints, where the 3D view drew them last.
    joints: Vec<BodyJoint>,
    /// The robot, by its number, and the simulation that they are for.
    of: (usize, u32),
    /// The angles held now, by name, in radians: the others rest.
    angles: BTreeMap<String, f64>,
    /// The handle under the mouse, by its place in `joints`.
    hover: Option<usize>,
    drag: Option<Turn>,
    /// The window was open in the last frame, for a simulated robot.
    open: bool,
    /// How long the model still eases to its pose while the simulation is
    /// paused, in seconds.
    ease: f32,
}

/// A handle being dragged.
struct Turn {
    /// The joint, by its place in `joints`, and its name.
    k: usize,
    name: String,
    /// Its angle before, if it was held, for Esc.
    before: Option<f64>,
    angle: f64,
    limits: [f64; 2],
    /// The mouse's last place on the screen, and its way round the joint.
    last: Vec2,
    sweep: Option<f32>,
}

/// The 3D model, or the arm.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Part {
    Body,
    Arm,
}

/// What the window remembers while it is open.
#[derive(Default)]
pub struct Asked {
    /// The name of a pose to save, while it is typed.
    naming: Option<(Part, String)>,
    /// The pose to delete, while Delete waits for an answer.
    deleting: Option<(Part, String)>,
    /// The arm's kinematics, if they could be read, for the robot and the
    /// simulation, and the arm's model, that they are for.
    chain: Option<((usize, u32), PathBuf, Option<Chain>)>,
    /// The arm's joint angles while a slider is dragged.
    arm_angles: Option<Vec<f64>>,
}

/// What the window's buttons ask for.
enum Order {
    /// The model's angles changed: it takes them.
    Hold,
    /// The model's pose is saved, with these angles.
    Save(String, BTreeMap<String, f64>),
    Delete(Part, String),
    /// The arm moves to these joint angles.
    ArmTo(Vec<f64>),
    /// The arm's pose is saved, with these joint angles.
    ArmSave(String, Vec<f64>),
}

/// Why the menu entry cannot be chosen for this robot, if it cannot.
pub fn why_not(cfg: &RobotConfig) -> Option<&'static str> {
    let none = skin_of(cfg).is_none() && cfg.arm().is_none();
    none.then_some(NO_JOINTS_HERE)
}

/// The robot's 3D model, if it has one.
fn skin_of(cfg: &RobotConfig) -> Option<&Skin> {
    let skin = match &cfg.kind {
        RobotKind::Mobile(m) => &m.skin,
        RobotKind::Drone(d) => &d.skin,
        RobotKind::Legged(l) => &l.skin,
        RobotKind::Arm(_) => return None,
    };
    skin.model.is_some().then_some(skin)
}

/// The table of the robot file that the model is in.
fn skin_table(kind: &RobotKind) -> Option<&'static str> {
    match kind {
        RobotKind::Mobile(_) => Some("type.mobile.skin"),
        RobotKind::Drone(_) => Some("type.drone.skin"),
        RobotKind::Legged(_) => Some("type.legged.skin"),
        RobotKind::Arm(_) => None,
    }
}

/// A joint's angle at rest, in radians.
fn rest(skin: Option<&Skin>, joint: &str) -> f64 {
    let angle = skin.and_then(|s| s.pose.get(joint));
    angle.copied().unwrap_or(0.0)
}

/// A joint's limits, or all the way round without them.
fn limits_of(joint: &BodyJoint) -> [f64; 2] {
    let round = [-std::f64::consts::PI, std::f64::consts::PI];
    joint.limits.filter(|[lo, hi]| lo < hi).unwrap_or(round)
}

/// Makes the `i`th robot's model hold these angles, or rest with None. Only
/// in the simulation.
fn hold(session: &mut Session, i: usize, angles: Option<BTreeMap<String, f64>>) {
    if let Some((run, _)) = session.for_program_of(i) {
        run.sim.hold_body_of(i, angles);
    }
}

/// Holds the angles of `posing` on the `i`th robot, or lets it rest when
/// there are none.
fn hold_all(session: &mut Session, i: usize, posing: &mut Posing) {
    let held = (!posing.angles.is_empty()).then(|| posing.angles.clone());
    hold(session, i, held);
    posing.ease = EASE;
}

/// Lets the robot whose joints were turned rest again, and forgets them.
fn release(session: &mut Session, posing: &mut Posing) {
    let (i, generation) = posing.of;
    if !posing.angles.is_empty() && generation == session.generation && !session.is_real() {
        hold(session, i, None);
    }
    *posing = Posing::default();
}

/// The window: for the 3D model, a slider for each joint, Rest, the poses
/// saved and Save as…; the same for the arm, if the robot has one.
#[allow(clippy::too_many_arguments)] // a system, which gets what it needs
pub fn window(
    mut contexts: EguiContexts,
    mut session: ResMut<Session>,
    mut show: ResMut<Show>,
    options: Res<Options>,
    mut posing: ResMut<Posing>,
    mut asked: Local<Asked>,
    (mut programs, mut chats): (ResMut<Programs>, ResMut<Chats>),
    time: Res<Time<Real>>,
) -> Result {
    if !show.body {
        if posing.open {
            release(&mut session, &mut posing);
            *asked = Asked::default();
        }
        return Ok(());
    }
    let i = session.chosen();
    let of = (i, session.generation);
    let real = session.is_real();
    let posable = !real && why_not(&session.cfg).is_none();
    if posing.open != posable || (posable && posing.of != of) {
        sync(&mut session, &mut posing, posable, of);
    }
    // While the simulation is paused, the model still eases to its pose.
    if posing.ease > 0.0 {
        let dt = time.delta_secs();
        posing.ease -= dt;
        if posable
            && session.paused
            && let Some((run, _)) = session.for_program()
        {
            run.sim.animate(dt);
        }
    }
    match session.cfg.arm().filter(|_| posable) {
        Some(arm) => {
            let fresh = |(known, urdf, _): &((usize, u32), PathBuf, Option<Chain>)| {
                *known == of && *urdf == arm.urdf
            };
            if !asked.chain.as_ref().is_some_and(fresh) {
                let chain = Chain::of(arm).ok();
                asked.chain = Some((of, arm.urdf.clone(), chain));
                asked.arm_angles = None;
            }
        }
        None if asked.chain.is_some() => asked.chain = None,
        None => {}
    }
    let chain = asked.chain.take();
    let arm_chain = chain.as_ref().and_then(|(_, _, c)| c.as_ref());
    let moves = session.can_move();
    let ctx = contexts.ctx_mut()?;
    let mut open = true;
    let mut order = None;
    egui::Window::new(TITLE)
        .open(&mut open)
        .default_pos([PANEL_WIDTH + 80.0, MENU_HEIGHT + 80.0])
        .default_width(320.0)
        .show(ctx, |ui| {
            if real {
                ui.weak(REAL);
                return;
            }
            if let Some(why) = why_not(&session.cfg) {
                ui.weak(why);
                return;
            }
            ui.weak(ABOUT);
            let skin = skin_of(&session.cfg);
            let arm = session.cfg.arm();
            let both = skin.is_some() && arm.is_some();
            let posing = &mut *posing;
            if let Some(skin) = skin {
                if both {
                    ui.separator();
                    ui.heading("Body");
                }
                let angles = &mut posing.angles;
                order = body_part(ui, skin, &posing.joints, angles, &mut asked);
            }
            if let Some(arm) = arm {
                ui.separator();
                if both {
                    ui.heading("Arm");
                }
                match arm_chain {
                    Some(chain) => {
                        let now = arm_now(chain, &arm.home, &session.joints);
                        if let Some(o) = arm_part(ui, arm, chain, &now, moves, &mut asked) {
                            order = Some(o);
                        }
                    }
                    None => {
                        ui.weak("The arm's model could not be read.");
                    }
                }
            }
        });
    if !open {
        show.body = false;
    }
    match order {
        Some(Order::Hold) => hold_all(&mut session, i, &mut posing),
        Some(Order::Save(name, pose)) => {
            if save(&mut session, &options, &name, &pose) {
                // A program or chat app that runs now keeps a copy of its own.
                crate::programs::add_body_pose(&mut programs, &mut chats, i, &name, &pose);
            }
        }
        Some(Order::Delete(part, name)) => delete(&mut session, &options, part, &name),
        Some(Order::ArmTo(q)) => {
            if let Some(chain) = arm_chain.filter(|c| c.limits.len() == q.len()) {
                session.move_tool_to(crate::arm::pose(chain, &q));
            }
        }
        Some(Order::ArmSave(name, q)) => {
            if crate::arm::save_pose(&mut session, &options, &name, &q) {
                crate::programs::add_pose(&mut programs, &mut chats, i, &name, &q);
            }
        }
        None => {}
    }
    asked.chain = chain;
    Ok(())
}

/// Keeps what the window knows for the robot chosen now, in the simulation
/// running now: as it opens, when another robot is chosen, and after the
/// simulation starts again.
fn sync(session: &mut Session, posing: &mut Posing, posable: bool, of: (usize, u32)) {
    let i = of.0;
    if !posable {
        if posing.open {
            release(session, posing);
        }
        return;
    }
    if !posing.open {
        posing.open = true;
        posing.of = of;
        posing.joints = session.sim().body_joints_of(i);
        // A pose that a route's step holds shows on the sliders.
        posing.angles = session.sim().held_body_of(i);
        return;
    }
    if posing.of == of {
        return;
    }
    let (was, generation) = posing.of;
    let again = generation != session.generation;
    if was != i && !again && !posing.angles.is_empty() {
        // Another robot is chosen: the one before rests.
        hold(session, was, None);
    }
    posing.of = of;
    if was != i {
        posing.angles = session.sim().held_body_of(i);
    } else if again {
        // Started again, as after a save: it takes the pose again.
        hold_all(session, i, posing);
    }
    posing.joints = session.sim().body_joints_of(i);
    (posing.hover, posing.drag) = (None, None);
}

/// The 3D model's joints, Rest, its poses and Save as….
fn body_part(
    ui: &mut egui::Ui,
    skin: &Skin,
    joints: &[BodyJoint],
    angles: &mut BTreeMap<String, f64>,
    asked: &mut Asked,
) -> Option<Order> {
    let mut order = None;
    ui.label(RichText::new("Joints").strong());
    if joints.is_empty() {
        ui.weak(NO_JOINTS);
    }
    egui::ScrollArea::vertical()
        .id_salt("body joints")
        .max_height(JOINTS_HEIGHT)
        .show(ui, |ui| {
            // Joints of one side or limb under its name, such as left.
            let mut group = "";
            for joint in joints {
                let prefix = joint.name.split_once('_').map_or("", |(p, _)| p);
                if prefix != group {
                    group = prefix;
                    if !prefix.is_empty() {
                        ui.weak(prefix);
                    }
                }
                let [lo, hi] = limits_of(joint);
                let now = angles.get(&joint.name).copied();
                let now = now.unwrap_or_else(|| rest(Some(skin), &joint.name));
                let mut degrees = now.to_degrees();
                let slider = egui::Slider::new(&mut degrees, lo.to_degrees()..=hi.to_degrees())
                    .text(joint.name.as_str())
                    .suffix("°")
                    .max_decimals(1);
                if ui.add(slider).changed() {
                    angles.insert(joint.name.clone(), degrees.to_radians());
                    order = Some(Order::Hold);
                }
            }
        });
    let rest_button = ui.add_enabled(!angles.is_empty(), egui::Button::new("Rest"));
    if rest_button.on_hover_text(REST).clicked() {
        angles.clear();
        order = Some(Order::Hold);
    }
    ui.label(RichText::new("Saved poses").strong());
    if skin.poses.is_empty() {
        ui.weak(NO_POSES);
    }
    for (name, pose) in &skin.poses {
        let (shown, deleted) = saved(ui, Part::Body, name, SHOW, asked);
        if shown {
            angles.clone_from(pose);
            order = Some(Order::Hold);
        }
        if deleted {
            order = Some(Order::Delete(Part::Body, name.clone()));
        }
    }
    let check = |name: &str| -> Result<String, &'static str> {
        let key = pose_name(name, |k| has(skin.poses.keys(), k))?;
        let any = angles.iter().any(|(n, a)| turned(Some(skin), n, *a));
        if any { Ok(key) } else { Err(SAME_AS_REST) }
    };
    if let Some(key) = save_as(ui, Part::Body, asked, check) {
        order = Some(Order::Save(key, moved(Some(skin), angles)));
    }
    order
}

/// The arm's joints, as in Move the arm, Home, its poses and Save as….
fn arm_part(
    ui: &mut egui::Ui,
    arm: &Arm,
    chain: &Chain,
    now: &[f64],
    moves: bool,
    asked: &mut Asked,
) -> Option<Order> {
    let mut order = None;
    ui.label(RichText::new("Joints").strong());
    ui.weak(if moves { ARM_ABOUT } else { WAITS });
    let moving = chain.moving();
    for (k, limit) in chain.limits.iter().enumerate() {
        let slides = moving.get(k).is_some_and(|(_, s)| *s);
        let value = asked.arm_angles.as_ref().map_or(now[k], |q| q[k]);
        let (mut shown, suffix, range) = if slides {
            (value, " m", limit.min..=limit.max)
        } else {
            let range = limit.min.to_degrees()..=limit.max.to_degrees();
            (value.to_degrees(), "°", range)
        };
        let slider = egui::Slider::new(&mut shown, range)
            .text(limit.name.as_str())
            .suffix(suffix)
            .max_decimals(2);
        let response = ui.add(slider);
        if response.changed() {
            let q = asked.arm_angles.get_or_insert_with(|| now.to_vec());
            q[k] = if slides { shown } else { shown.to_radians() };
        }
        // The arm moves when the slider is let go.
        let done = response.drag_stopped() || (response.changed() && !response.dragged());
        if done && let Some(q) = asked.arm_angles.take() {
            order = Some(Order::ArmTo(q));
        }
    }
    let fits = arm.home.len() == chain.limits.len();
    let home = ui.add_enabled(fits, egui::Button::new("Home"));
    if home.on_hover_text(HOME).clicked() {
        asked.arm_angles = None;
        order = Some(Order::ArmTo(arm.home.clone()));
    }
    ui.label(RichText::new("Saved poses").strong());
    if arm.poses.is_empty() {
        ui.weak(NO_POSES);
    }
    for (name, q) in &arm.poses {
        let (shown, deleted) = saved(ui, Part::Arm, name, SHOW_ARM, asked);
        if shown {
            order = Some(Order::ArmTo(q.clone()));
        }
        if deleted {
            order = Some(Order::Delete(Part::Arm, name.clone()));
        }
    }
    let check = |name: &str| {
        let home = |k: &str| k.eq_ignore_ascii_case(robo_msgs::HOME_POSE);
        pose_name(name, |k| home(k) || has(arm.poses.keys(), k))
    };
    if let Some(key) = save_as(ui, Part::Arm, asked, check) {
        let q = asked.arm_angles.clone().unwrap_or_else(|| now.to_vec());
        order = Some(Order::ArmSave(key, q));
    }
    order
}

/// The arm's joint angles now, as the simulation measures them, else as it
/// starts.
fn arm_now(chain: &Chain, home: &[f64], joints: &[(String, f64)]) -> Vec<f64> {
    (chain.limits.iter().enumerate())
        .map(|(i, limit)| {
            let known = joints.iter().find(|(n, _)| *n == limit.name);
            known.map_or_else(|| home.get(i).copied().unwrap_or(0.0), |(_, q)| *q)
        })
        .collect()
}

/// One saved pose: its name, Show, and Delete, which asks first. Whether
/// Show was pressed, and Delete answered.
fn saved(
    ui: &mut egui::Ui,
    part: Part,
    name: &str,
    show_tip: &str,
    asked: &mut Asked,
) -> (bool, bool) {
    let (mut shown, mut deleted) = (false, false);
    ui.horizontal(|ui| {
        ui.label(name);
        shown = ui.button("Show").on_hover_text(show_tip).clicked();
        let asking = asked.deleting.as_ref();
        let asking = asking.is_some_and(|(p, n)| *p == part && n == name);
        if asking {
            ui.colored_label(orange(), "Delete it?");
            deleted = ui.button("Delete").clicked();
            if deleted || ui.button("Cancel").clicked() {
                asked.deleting = None;
            }
        } else if ui.button("Delete").clicked() {
            asked.deleting = Some((part, name.to_owned()));
        }
    });
    (shown, deleted)
}

/// Save as…, which asks for a name and gives it, as the robot file's key,
/// once Save is pressed. `check` says whether the name will do.
fn save_as(
    ui: &mut egui::Ui,
    part: Part,
    asked: &mut Asked,
    check: impl Fn(&str) -> Result<String, &'static str>,
) -> Option<String> {
    let naming = asked.naming.as_mut().filter(|(p, _)| *p == part);
    let Some((_, name)) = naming else {
        if ui.button("Save as…").on_hover_text(SAVE).clicked() {
            asked.naming = Some((part, String::new()));
        }
        return None;
    };
    let hint = match part {
        Part::Body => "wave",
        Part::Arm => "reach up",
    };
    let (mut key, mut done) = (None, false);
    ui.horizontal(|ui| {
        ui.label("Name:");
        let field = egui::TextEdit::singleline(name)
            .hint_text(hint)
            .char_limit(Words::MAX)
            .desired_width(110.0);
        let response = ui.add(field);
        crate::text_menu::menu(&response, true);
        let checked = check(name);
        let why = checked.as_ref().err().copied().unwrap_or_default();
        let save = ui.add_enabled(checked.is_ok(), egui::Button::new("Save"));
        if save.on_disabled_hover_text(why).clicked()
            && let Ok(checked) = checked
        {
            key = Some(checked);
            done = true;
        }
        done |= ui.button("Cancel").clicked();
    });
    if done {
        asked.naming = None;
    }
    key
}

/// Whether one of `keys` is `key`, big or small letters alike.
fn has<'a>(mut keys: impl Iterator<Item = &'a String>, key: &str) -> bool {
    keys.any(|k| k.eq_ignore_ascii_case(key))
}

/// A pose's name as the robot file's key: letters, digits and _, with spaces
/// as _, and not `taken`. Or why it cannot be one.
fn pose_name(name: &str, taken: impl Fn(&str) -> bool) -> Result<String, &'static str> {
    let key = name.trim().replace(' ', "_");
    let fits = |c: char| c.is_ascii_alphanumeric() || c == '_';
    if key.is_empty() {
        Err("Type a name first")
    } else if key.len() > Words::MAX || !key.chars().all(fits) {
        Err("Use only letters, digits, spaces and _")
    } else if taken(&key) {
        Err("A pose has this name already: choose another, or delete that one first")
    } else {
        Ok(key)
    }
}

/// Whether a joint at `angle` is turned away from rest, as the robot's file
/// would have it.
fn turned(skin: Option<&Skin>, joint: &str, angle: f64) -> bool {
    (round(angle) - round(rest(skin, joint))).abs() > 1e-9
}

/// The joints turned away from rest, with their angles rounded as the
/// robot's file has them.
fn moved(skin: Option<&Skin>, angles: &BTreeMap<String, f64>) -> BTreeMap<String, f64> {
    let away = |(name, angle): (&String, &f64)| {
        let angle = round(*angle);
        turned(skin, name, angle).then(|| (name.clone(), angle))
    };
    angles.iter().filter_map(away).collect()
}

/// An angle as the robot file has it: 4 decimals at most, and never -0.
fn round(v: f64) -> f64 {
    let v = (v * 1e4).round() / 1e4;
    if v == 0.0 { 0.0 } else { v }
}

/// A joint's name as a key of the robot file: in quotes unless it is plain.
fn file_key(name: &str) -> String {
    let plain = |c: char| c.is_ascii_alphanumeric() || c == '_' || c == '-';
    if !name.is_empty() && name.chars().all(plain) {
        name.to_owned()
    } else {
        format!("{name:?}")
    }
}

/// The text of a robot file with the body pose `name`, `[table.poses.name]`,
/// of the model in `table`.
fn with_pose(
    text: &str,
    table: &str,
    name: &str,
    pose: &BTreeMap<String, f64>,
) -> anyhow::Result<String> {
    let table = format!("{table}.poses.{name}");
    let mut text = text.to_owned();
    // Each goes in just below the table's name: backwards, they end up in
    // order.
    for (joint, angle) in pose.iter().rev() {
        let value = format!("{:?}", round(*angle));
        text = RobotConfig::change(&text, &table, &file_key(joint), &value)?;
    }
    Ok(text)
}

/// Writes the body pose into the robot's file and starts the simulation
/// again, so that a route's step can take it. Another robot whose file is
/// shared gets a copy of its own first. True if it was written.
fn save(
    session: &mut Session,
    options: &Options,
    name: &str,
    pose: &BTreeMap<String, f64>,
) -> bool {
    let Some(table) = skin_table(&session.cfg.kind) else {
        return false;
    };
    let edit = |text: &str| -> anyhow::Result<String> {
        let new = with_pose(text, table, name, pose)?;
        let cfg = RobotConfig::parse(&new)?;
        let saved = skin_of(&cfg).and_then(|s| s.poses.get(name));
        anyhow::ensure!(
            saved.is_some_and(|s| s.len() == pose.len()),
            "the pose did not read back from the robot's file"
        );
        Ok(new)
    };
    let done = format!("The body pose '{name}' is saved in the robot's file.");
    write(session, options, edit, done, "The body pose was not saved")
}

/// Takes the model's or the arm's pose out of the robot's file and starts
/// the simulation again.
fn delete(session: &mut Session, options: &Options, part: Part, name: &str) {
    let table = match part {
        Part::Body => skin_table(&session.cfg.kind),
        Part::Arm => crate::arm::arm_table(&session.cfg.kind),
    };
    let Some(table) = table else {
        return;
    };
    let edit = |text: &str| RobotConfig::remove(text, &format!("{table}.poses"), name);
    let done = format!("The pose '{name}' is deleted.");
    write(session, options, edit, done, "The pose was not deleted");
}

/// Changes the chosen robot's file with `edit`, checks that it still reads,
/// tells how it went, and if it was written, starts the simulation again.
/// That the robot got a file of its own stays told. True if it was written.
fn write(
    session: &mut Session,
    options: &Options,
    edit: impl FnOnce(&str) -> anyhow::Result<String>,
    done: String,
    failed: &str,
) -> bool {
    let earlier = session.notice.take();
    let written = change_file(session, options, edit);
    // `own_file` tells when the robot got a file of its own.
    let copied = session.notice.take();
    if let Err(e) = written {
        session.notice = copied.or(earlier);
        session.error = Some(format!("{failed}: {e:#}"));
        return false;
    }
    session.notice = Some(match copied {
        Some(copied) => format!("{copied} {done}"),
        None => done,
    });
    crate::properties::restart_keeping_notice(session, options);
    true
}

/// Changes the chosen robot's file with `edit`, if it still reads after.
fn change_file(
    session: &mut Session,
    options: &Options,
    edit: impl FnOnce(&str) -> anyhow::Result<String>,
) -> anyhow::Result<()> {
    let robot = crate::crew::own_file(session, options)?;
    let text = edit(&std::fs::read_to_string(&robot)?)?;
    RobotConfig::parse(&text)?;
    write_atomic(&robot, text)?;
    Ok(())
}

/// Whether the handles show and can be dragged.
fn handles(show: &Show, session: &Session, posing: &Posing) -> bool {
    let of = (session.chosen(), session.generation);
    show.body && posing.open && posing.of == of && !session.is_real()
}

/// While the window is open: a dot on each joint of the model, brighter with
/// a ring around its axis for the one under the mouse or dragged. Where the
/// joints are is taken here, after the robot moved, once a frame.
pub fn draw(
    session: Res<Session>,
    show: Res<Show>,
    mut posing: ResMut<Posing>,
    mut gizmos: Gizmos,
) {
    if !handles(&show, &session, &posing) {
        return;
    }
    posing.joints = session.sim().body_joints_of(session.chosen());
    let dragged = posing.drag.as_ref().map(|d| d.k);
    for (k, joint) in posing.joints.iter().enumerate() {
        let strong = posing.hover == Some(k) || dragged == Some(k);
        let spot = to_bevy() * Vec3::from(joint.at);
        if !strong {
            gizmos.sphere(spot, 0.02, Color::srgb(1.0, 1.0, 1.0));
            continue;
        }
        let color = Color::srgb(1.0, 0.75, 0.2);
        gizmos.sphere(spot, 0.035, color);
        let axis = (to_bevy() * Vec3::from(joint.axis)).normalize_or(Vec3::Z);
        let turn = Quat::from_rotation_arc(Vec3::Z, axis);
        gizmos.circle(Isometry3d::new(spot, turn), 0.08, color);
    }
}

/// The handle nearest to `cursor` on the screen, if one is near enough.
fn nearest(
    joints: &[BodyJoint],
    camera: &Camera,
    at: &GlobalTransform,
    cursor: Vec2,
) -> Option<usize> {
    let mut best: Option<(f32, usize)> = None;
    for (k, joint) in joints.iter().enumerate() {
        let spot = to_bevy() * Vec3::from(joint.at);
        let Ok(spot) = camera.world_to_viewport(at, spot) else {
            continue;
        };
        let away = spot.distance(cursor);
        if away < GRAB && best.is_none_or(|(b, _)| away < b) {
            best = Some((away, k));
        }
    }
    best.map(|(_, k)| k)
}

/// While the window is open: a left drag on a joint's handle turns that
/// joint, around it on the screen, or up and down when its axis lies across
/// the view, within its limits. The model takes it at once. Esc puts it
/// back. Runs before [`crate::view::click_goal`] and
/// [`crate::view::move_camera`]: the press on a handle is taken from them,
/// so that it neither sends the robot nor turns the view.
#[allow(clippy::too_many_arguments)] // a system, which gets what it needs
pub fn drag(
    mut session: ResMut<Session>,
    show: Res<Show>,
    (options, editor, route): (Res<Options>, Res<Editor>, Res<Route>),
    mut posing: ResMut<Posing>,
    camera: Single<(&Camera, &GlobalTransform), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
    (mut buttons, keys): (ResMut<ButtonInput<MouseButton>>, Res<ButtonInput<KeyCode>>),
    (egui, seen): (Res<EguiWantsInput>, Res<Seen>),
) {
    let busy = editor.open || options.place_robot || route.marking;
    if busy || !handles(&show, &session, &posing) {
        if posing.hover.is_some() || posing.drag.is_some() {
            (posing.hover, posing.drag) = (None, None);
        }
        return;
    }
    let (camera, at) = *camera;
    let cursor = window.cursor_position();
    let i = session.chosen();
    if let Some(mut turn) = posing.drag.take() {
        if keys.just_pressed(KeyCode::Escape) {
            match turn.before {
                Some(angle) => posing.angles.insert(turn.name, angle),
                None => posing.angles.remove(&turn.name),
            };
            hold_all(&mut session, i, &mut posing);
            return;
        }
        // Let go: the pose stays.
        if !buttons.pressed(MouseButton::Left) {
            return;
        }
        let joint = posing.joints.get(turn.k).filter(|j| j.name == turn.name);
        let (Some(joint), Some(cursor)) = (joint, cursor) else {
            posing.drag = Some(turn);
            return;
        };
        let was = turn.angle;
        steer(&mut turn, joint, (camera, at), cursor);
        if turn.angle != was {
            posing.angles.insert(turn.name.clone(), turn.angle);
            hold_all(&mut session, i, &mut posing);
        }
        posing.drag = Some(turn);
        return;
    }
    let over = over_view(camera, &window, &egui) && !seen.has_mouse();
    let hover = match cursor {
        Some(c) if over => nearest(&posing.joints, camera, at, c),
        _ => None,
    };
    if posing.hover != hover {
        posing.hover = hover;
    }
    let (Some(k), Some(cursor)) = (hover, cursor) else {
        return;
    };
    if !buttons.just_pressed(MouseButton::Left) || keys.any_pressed(COMMAND) {
        return;
    }
    // Neither a click on the floor nor a turn of the view.
    buttons.clear_just_pressed(MouseButton::Left);
    let joint = &posing.joints[k];
    let before = posing.angles.get(&joint.name).copied();
    let skin = skin_of(&session.cfg);
    let limits = limits_of(joint);
    let angle = before.unwrap_or_else(|| rest(skin, &joint.name));
    let sweep = sweep_of(joint, (camera, at), cursor);
    let turn = Turn {
        k,
        name: joint.name.clone(),
        before,
        angle: angle.clamp(limits[0], limits[1]),
        limits,
        last: cursor,
        sweep,
    };
    posing.drag = Some(turn);
}

/// The mouse's way round the joint on the screen, in radians, clockwise from
/// the right. None too close to it.
fn sweep_of(
    joint: &BodyJoint,
    (camera, at): (&Camera, &GlobalTransform),
    cursor: Vec2,
) -> Option<f32> {
    let centre = camera.world_to_viewport(at, to_bevy() * Vec3::from(joint.at));
    let away = cursor - centre.ok()?;
    (away.length() > NEAR_CENTRE).then(|| away.y.atan2(away.x))
}

/// Turns the dragged joint as the mouse moved to `cursor`: as far as the
/// mouse went round it, the way the joint turns as seen from the camera.
/// When its axis lies across the view, up turns it one way and down the
/// other.
fn steer(
    turn: &mut Turn,
    joint: &BodyJoint,
    (camera, at): (&Camera, &GlobalTransform),
    cursor: Vec2,
) {
    let axis = to_bevy() * Vec3::from(joint.axis);
    // Along the way the camera looks: the joint turns clockwise on the
    // screen as its angle grows.
    let facing = axis.dot(*at.forward());
    let sweep = sweep_of(joint, (camera, at), cursor);
    let step = if facing.abs() > SIDE_ON {
        match (sweep, turn.sweep) {
            (Some(now), Some(was)) => f64::from(wrap(now - was) * facing.signum()),
            _ => 0.0,
        }
    } else {
        -f64::from(cursor.y - turn.last.y) * TURN_PER_POINT
    };
    (turn.last, turn.sweep) = (cursor, sweep);
    let [lo, hi] = turn.limits;
    turn.angle = (turn.angle + step).clamp(lo, hi);
}

/// An angle between -π and π.
fn wrap(a: f32) -> f32 {
    (a + PI).rem_euclid(TAU) - PI
}

/// The name and angle of the joint under the mouse, or dragged, beside it
/// in the 3D view.
pub fn names(
    mut contexts: EguiContexts,
    session: Res<Session>,
    show: Res<Show>,
    posing: Res<Posing>,
    camera: Single<(&Camera, &GlobalTransform), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
) -> Result {
    if !handles(&show, &session, &posing) {
        return Ok(());
    }
    let dragged = posing.drag.as_ref().map(|d| d.k);
    let Some(joint) = dragged.or(posing.hover).and_then(|k| posing.joints.get(k)) else {
        return Ok(());
    };
    let (camera, at) = *camera;
    // While another tab hides the view, it draws nothing.
    if !camera.is_active {
        return Ok(());
    }
    let Some(view) = camera.logical_viewport_rect() else {
        return Ok(());
    };
    let spot = to_bevy() * Vec3::from(joint.at) + Vec3::Y * 0.06;
    let Ok(spot) = camera.world_to_viewport(at, spot) else {
        return Ok(());
    };
    if !view.contains(spot) {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    // From the window's pixels to egui's points.
    let scale = window.scale_factor() / ctx.pixels_per_point();
    let spot = egui::pos2(spot.x * scale, spot.y * scale);
    let skin = skin_of(&session.cfg);
    let angle = posing.angles.get(&joint.name).copied();
    let angle = angle.unwrap_or_else(|| rest(skin, &joint.name));
    let degrees = angle.to_degrees();
    let keys = if dragged.is_some() { DRAG_KEYS } else { HINT };
    let text = format!("{}  {degrees:.0}°\n{keys}", joint.name);
    let painter = ctx.layer_painter(egui::LayerId::background());
    let font = egui::FontId::proportional(12.0);
    let bottom = egui::Align2::CENTER_BOTTOM;
    let below = spot + egui::vec2(1.0, 1.0);
    painter.text(below, bottom, &text, font.clone(), egui::Color32::BLACK);
    let color = egui::Color32::from_rgb(255, 190, 50);
    painter.text(spot, bottom, text, font, color);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_body_pose_is_written_into_the_models_table() -> anyhow::Result<()> {
        let g1 = include_str!("../../../catalog/unitree_g1.toml");
        let cfg = RobotConfig::parse(g1)?;
        let table = skin_table(&cfg.kind).expect("a model");
        assert_eq!(table, "type.legged.skin");
        let skin = skin_of(&cfg);
        let mut angles = BTreeMap::new();
        angles.insert("left_elbow_joint".to_owned(), 1.28);
        angles.insert("right_shoulder_roll_joint".to_owned(), -1.234_567);
        angles.insert("left_knee_joint".to_owned(), 0.000_01);
        // Only the joints turned away from rest.
        let pose = moved(skin, &angles);
        assert_eq!(pose.len(), 1);
        assert_eq!(pose.get("right_shoulder_roll_joint"), Some(&-1.2346));
        let text = with_pose(g1, table, "wave", &pose)?;
        assert!(text.contains("[type.legged.skin.poses.wave]"));
        let cfg = RobotConfig::parse(&text)?;
        let saved = skin_of(&cfg).and_then(|s| s.poses.get("wave"));
        assert_eq!(saved, Some(&pose));
        let gone = RobotConfig::remove(&text, "type.legged.skin.poses", "wave")?;
        let cfg = RobotConfig::parse(&gone)?;
        assert!(skin_of(&cfg).is_some_and(|s| s.poses.is_empty()));
        Ok(())
    }

    #[test]
    fn pose_names_are_keys_that_are_not_taken() {
        let taken = ["Wave".to_owned()];
        let check = |name: &str| pose_name(name, |k| has(taken.iter(), k));
        assert_eq!(check(" wave hello "), Ok("wave_hello".to_owned()));
        assert!(check("").is_err() && check("up?").is_err());
        assert!(check("wave").is_err());
    }

    #[test]
    fn joint_names_are_quoted_when_they_need_it() {
        assert_eq!(file_key("left_knee"), "left_knee");
        assert_eq!(file_key("knee.left"), "\"knee.left\"");
    }

    #[test]
    fn angles_wrap_round() {
        assert!((wrap(3.5 * PI) + 0.5 * PI).abs() < 1e-5);
        assert!((wrap(-0.25) + 0.25).abs() < 1e-6);
    }
}
