//! Poses: the joints of a robot's 3D model, and of its arm, turned with
//! sliders or with the mouse on handles in the 3D view, and saved with a
//! name in the robot's file. A route's step can then take the
//! pose. A body pose moves only the model: the simulated body keeps its
//! shape. Poses are made on the simulated robot: a real robot is not moved
//! from here.
//!
//! With several robots, each keeps the pose being made on it: choosing
//! another robot neither loses it nor lets the one left rest.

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
const ARM_ABOUT: &str = "The arm moves when you let go of a slider or of a dot in the 3D view.";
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
const AT_REST: &str = "No joint is moved: they are at rest already.";
const HOME_UNFIT: &str = "The home pose in the robot's file needs an angle for each joint.";
const PAUSED: &str = "The simulation is paused: the model's joints turn, but the arm moves only \
                      once it runs again.";
const BOTH_ABOUT: &str = "One name for the model's pose and the arm's: a route's step that takes \
                          it moves both.";
const SHOW_BOTH: &str = "Turn the model's joints to this pose, and move the arm to its pose";
const SAVE_BOTH: &str = "Keep the model's joint angles and the arm's, as they are set now, under \
                         one name in the robot's file. A route's step can then take both.";
const DELETE_BOTH: &str = "Deletes the pose of this name for the body and for the arm";
const FOLD: &str = "Close every section and joint group";
const UNFOLD: &str = "Open every section and joint group";
/// For how many frames Fold all and Unfold all hold.
const FOLD_FRAMES: u8 = 30;
/// The group of joints whose names tell neither a side nor a limb.
const OTHER: &str = "Other";

/// What the mouse is told it can do with a handle.
const HINT: &str = "Drag to turn it";
const SLIDE_HINT: &str = "Drag to move it";
const DRAG_KEYS: &str = "Esc: cancel";
/// The same for a joint of the arm, which moves once the mouse lets go.
const ARM_DRAG_KEYS: &str = "Let go: the arm moves. Esc: cancel";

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
/// How far along its axis the way a sliding joint goes on the screen is
/// measured, in metres.
const SLIDE_PROBE: f32 = 0.1;
/// How far a sliding joint whose axis points at the camera goes per point
/// the mouse moves up or down, in metres.
const SLIDE_PER_POINT: f64 = 0.002;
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
    /// The handle under the mouse: of the model or of the arm, and its
    /// place in `joints` or in the arm's.
    hover: Option<(Part, usize)>,
    drag: Option<Turn>,
    /// The arm's joints, if the robot has an arm.
    arm: ArmDots,
    /// The window was open in the last frame, for a simulated robot.
    open: bool,
    /// How long the model still eases to its pose while the simulation is
    /// paused, in seconds.
    ease: f32,
    /// The chosen robot's name, and how many robots there are.
    who: String,
    crew: usize,
    /// The poses being made on the other robots, by their names: each keeps
    /// its own while another one is chosen.
    kept: BTreeMap<String, BTreeMap<String, f64>>,
    /// The model's joints as a tree, built when they change.
    tree: Tree,
}

/// The model's joints as a tree: under the joint above them, or else in
/// groups by their names, such as Left leg.
#[derive(Default)]
struct Tree {
    /// The names of the joints that it was built for, in their order.
    of: Vec<String>,
    top: Vec<Branch>,
}

impl Tree {
    /// Whether it was built for these joints.
    fn fits(&self, joints: &[BodyJoint]) -> bool {
        self.of.len() == joints.len() && self.of.iter().zip(joints).all(|(n, j)| *n == j.name)
    }

    fn of(joints: &[BodyJoint]) -> Self {
        let top = if joints.iter().any(|j| j.parent.is_some()) {
            by_parent(joints)
        } else {
            by_name(joints)
        };
        Tree {
            of: joints.iter().map(|j| j.name.clone()).collect(),
            top,
        }
    }
}

/// A joint, by its place in the list, with the joints below it; or a group
/// of joints, without one.
struct Branch {
    joint: Option<usize>,
    label: String,
    kids: Vec<Branch>,
}

impl Posing {
    /// The model's joints, or the arm's.
    fn joints_of(&self, part: Part) -> &[BodyJoint] {
        match part {
            Part::Body => &self.joints,
            Part::Arm => &self.arm.joints,
        }
    }

    /// The model's joints and the arm's, each with what it is of.
    fn parts(&self) -> [(Part, &[BodyJoint]); 2] {
        [
            (Part::Body, self.joints.as_slice()),
            (Part::Arm, self.arm.joints.as_slice()),
        ]
    }

    /// Whether a joint slides instead of turning: one of the arm's can.
    fn slides(&self, part: Part, k: usize) -> bool {
        part == Part::Arm && self.arm.axes.get(k).is_some_and(|a| a.1)
    }
}

/// The arm's joints for the handles in the 3D view, while the window is
/// open.
#[derive(Default)]
struct ArmDots {
    /// The arm's kinematics, if they could be read, for the robot and the
    /// simulation, and the arm's model, that they are for.
    chain: Option<((usize, u32), PathBuf, Option<Chain>)>,
    /// For each joint that moves, in the order of the chain's limits: which
    /// of its frames it is, whether it slides, and the way it turns or
    /// slides in that frame.
    axes: Vec<(usize, bool, Vec3)>,
    /// The joints that move, where the 3D view drew them last, with the
    /// angles they had then.
    joints: Vec<BodyJoint>,
    /// The same angles, in the order of the chain's limits.
    q: Vec<f64>,
    /// The simulation's count of moves that `joints` are for: while it stays
    /// the same, neither the arm nor the robot moved.
    moves: Option<u64>,
}

/// A handle being dragged.
struct Turn {
    /// The joint: of the model or of the arm, its place in `joints` or in
    /// the arm's, and its name.
    part: Part,
    k: usize,
    name: String,
    /// Whether it slides instead of turning: an arm's joint can.
    slides: bool,
    /// Its angle before, if it was held, for Esc. An arm's angle when the
    /// drag began.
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

/// Which poses: the model's, the arm's, or those of one name for both.
#[derive(Clone, Copy, PartialEq, Eq)]
enum List {
    Body,
    Arm,
    Both,
    /// One of the arms beside the first, by its number among the arms.
    Other(usize),
}

/// What the window remembers while it is open.
#[derive(Default)]
pub struct Asked {
    /// The name of a pose to save, while it is typed.
    naming: Option<(List, String)>,
    /// The pose to delete, while Delete waits for an answer.
    deleting: Option<(List, String)>,
    /// The arm's joint angles while a slider is dragged.
    arm_angles: Option<Vec<f64>>,
    /// Fold all or Unfold all, and for how many frames more.
    fold: Option<(bool, u8)>,
    /// The kinematics of the arms beside the first, if they could be read,
    /// with each arm's model, for the robot and the simulation `more_of`.
    more: Vec<(PathBuf, Option<Chain>)>,
    more_of: (usize, u32),
    /// Their joint angles while a slider is dragged, one entry per arm.
    more_angles: Vec<Option<Vec<f64>>>,
}

/// What the window's buttons ask for.
enum Order {
    /// The model's angles changed: it takes them.
    Hold,
    /// The model's pose is saved, with these angles.
    Save(String, BTreeMap<String, f64>),
    Delete(List, String),
    /// The arm moves to these joint angles, joint by joint.
    ArmTo(Vec<f64>),
    /// The arm moves to the pose that it starts in.
    ArmHome,
    /// The arm's pose is saved, with these joint angles.
    ArmSave(String, Vec<f64>),
    /// The model takes its angles, as `Hold`, and the arm moves to these.
    Both(Vec<f64>),
    /// One of the arms beside the first, by its number, moves to these
    /// joint angles, joint by joint.
    OtherTo(usize, Vec<f64>),
    /// It moves to the pose that it starts in.
    OtherHome(usize),
    /// Its pose is saved in its own table, with these joint angles.
    OtherSave(usize, String, Vec<f64>),
    /// One pose for both is saved: the model's angles and the arm's.
    BothSave(String, BTreeMap<String, f64>, Vec<f64>),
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

/// Lets every robot whose joints were turned rest again, and forgets them.
fn release(session: &mut Session, posing: &mut Posing) {
    if posing.of.1 == session.generation && !session.is_real() {
        let held = posing.open && !posing.angles.is_empty();
        let chosen = held.then_some(&posing.who);
        for name in chosen.into_iter().chain(posing.kept.keys()) {
            if let Some(j) = session.index_of(name) {
                hold(session, j, None);
            }
        }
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
        if posing.open || !posing.kept.is_empty() {
            release(&mut session, &mut posing);
            *asked = Asked::default();
        }
        return Ok(());
    }
    let i = session.chosen();
    let of = (i, session.generation);
    let real = session.is_real();
    let posable = !real && why_not(&session.cfg).is_none();
    let who = session.names.get(i).map_or("", String::as_str);
    let crew = session.names.len();
    if posing.open != posable || posing.of != of || posing.crew != crew || posing.who != who {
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
            if !posing.arm.chain.as_ref().is_some_and(fresh) {
                let chain = Chain::of(arm).ok();
                posing.arm = ArmDots {
                    axes: chain.as_ref().map(axes_of).unwrap_or_default(),
                    chain: Some((of, arm.urdf.clone(), chain)),
                    ..ArmDots::default()
                };
                asked.arm_angles = None;
            }
        }
        None if posing.arm.chain.is_some() => posing.arm = ArmDots::default(),
        None => {}
    }
    // The arms beside the first, read again for another robot or arm.
    let more = session.cfg.more_arms();
    let read = asked.more.iter().map(|(urdf, _)| urdf);
    if asked.more_of != of || !read.eq(more.iter().map(|a| &a.urdf)) {
        asked.more = (more.iter())
            .map(|a| (a.urdf.clone(), Chain::of(a).ok()))
            .collect();
        asked.more_of = of;
        asked.more_angles = vec![None; more.len()];
    }
    let more_chains = std::mem::take(&mut asked.more);
    let chain = posing.arm.chain.take();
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
            if session.paused && session.cfg.arm().is_some() {
                ui.colored_label(crate::theme::orange(), PAUSED);
            }
            let fold = folds(ui, &mut asked);
            let skin = skin_of(&session.cfg);
            let arm = session.cfg.arm();
            let posing = &mut *posing;
            if !posing.tree.fits(&posing.joints) {
                posing.tree = Tree::of(&posing.joints);
            }
            let now = arm.zip(arm_chain);
            let now = now.map(|(arm, chain)| arm_now(chain, &arm.home, &session.joints));
            // One pose for both: when the model has joints that turn and
            // the arm's model could be read.
            let moving = !posing.joints.is_empty() && now.is_some();
            let one = match (skin, arm) {
                (Some(skin), Some(arm)) if moving => Some((skin, arm)),
                _ => None,
            };
            let both = |name: &str| in_both(one, name);
            if let Some(skin) = skin {
                let part = section(ui, "Body", fold, |ui| {
                    body_part(ui, skin, &mut *posing, &mut asked, fold, both)
                });
                order = part.flatten();
            }
            if let Some(arm) = arm {
                let part = section(ui, "Arm", fold, |ui| match (arm_chain, &now) {
                    (Some(chain), Some(now)) => {
                        arm_part(ui, arm, chain, now, moves, &mut asked, both)
                    }
                    _ => {
                        ui.weak("The arm's model could not be read.");
                        None
                    }
                });
                if let Some(o) = part.flatten() {
                    order = Some(o);
                }
                // A move that the arm did not take says why.
                if let Some(why) = session.arm_refused() {
                    ui.colored_label(ui.visuals().error_fg_color, why);
                }
            }
            // One section for each of the other arms.
            for (j, arm) in session.cfg.more_arms().iter().enumerate() {
                let chain = more_chains.get(j).and_then(|(_, c)| c.as_ref());
                if j >= asked.more_angles.len() {
                    continue;
                }
                let title = format!("Arm {}", arm.name);
                let part = section(ui, &title, fold, |ui| match chain {
                    Some(chain) => {
                        let now = other_now(arm, chain, &session.joints);
                        other_arm_part(ui, j + 1, arm, chain, &now, moves, &mut asked)
                    }
                    None => {
                        ui.weak("The arm's model could not be read.");
                        None
                    }
                });
                if let Some(o) = part.flatten() {
                    order = Some(o);
                }
            }
            if let (Some((skin, arm)), Some(now)) = (one, &now) {
                let angles = &mut posing.angles;
                let part = section(ui, "Body and arm", fold, |ui| {
                    both_part(ui, skin, arm, now, angles, &mut asked)
                });
                if let Some(o) = part.flatten() {
                    order = Some(o);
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
                session.move_arm_to(&q, crate::arm::pose(chain, &q));
            }
        }
        Some(Order::ArmHome) => {
            let arm = session.cfg.arm();
            let home = arm.map(|a| a.home.clone()).unwrap_or_default();
            if let Some(chain) = arm_chain.filter(|c| c.limits.len() == home.len()) {
                session.arm_home(crate::arm::pose(chain, &home));
            }
        }
        Some(Order::ArmSave(name, q)) => {
            if crate::arm::save_pose(&mut session, &options, &name, &q) {
                crate::programs::add_pose(&mut programs, &mut chats, i, &name, &q);
            }
        }
        Some(Order::Both(q)) => {
            hold_all(&mut session, i, &mut posing);
            if let Some(chain) = arm_chain.filter(|c| c.limits.len() == q.len()) {
                session.move_arm_to(&q, crate::arm::pose(chain, &q));
            }
        }
        Some(Order::OtherTo(k, q)) => {
            let chain = more_chains.get(k - 1).and_then(|(_, c)| c.as_ref());
            if let Some(chain) = chain.filter(|c| c.limits.len() == q.len()) {
                session.move_arm_of(k, &q, crate::arm::pose(chain, &q));
            }
        }
        Some(Order::OtherHome(k)) => {
            let arm = session.cfg.more_arms().get(k - 1);
            let home = arm.map(|a| a.home.clone()).unwrap_or_default();
            let chain = more_chains.get(k - 1).and_then(|(_, c)| c.as_ref());
            if let Some(chain) = chain.filter(|c| c.limits.len() == home.len()) {
                session.arm_home_of(k, crate::arm::pose(chain, &home));
            }
        }
        Some(Order::OtherSave(k, name, q)) => {
            // Programs know it as "<arm>/<pose>".
            let arm = session.cfg.more_arms().get(k - 1);
            let named = arm.map(|a| format!("{}/{name}", a.name));
            if crate::arm::save_pose_of(&mut session, &options, k, &name, &q)
                && let Some(named) = named
            {
                crate::programs::add_pose(&mut programs, &mut chats, i, &named, &q);
            }
        }
        Some(Order::BothSave(name, pose, q)) => {
            let (arm, body) = save_both(&mut session, &options, &name, &pose, &q);
            if arm {
                crate::programs::add_pose(&mut programs, &mut chats, i, &name, &q);
            }
            if body {
                crate::programs::add_body_pose(&mut programs, &mut chats, i, &name, &pose);
            }
        }
        None => {}
    }
    posing.arm.chain = chain;
    asked.more = more_chains;
    Ok(())
}

/// For each of the chain's joints that move, in the order of its limits:
/// which of its frames it is, whether it slides, and the way it turns or
/// slides in that frame, found by moving it a little from 0.
fn axes_of(chain: &Chain) -> Vec<(usize, bool, Vec3)> {
    let zero = vec![0.0; chain.limits.len()];
    let still = chain.frames(&zero);
    let nudge = 0.1;
    (chain.moving().into_iter().enumerate())
        .map(|(k, (frame, slides))| {
            let mut q = zero.clone();
            q[k] = nudge;
            let moved = chain.frames(&q);
            let way = match (still.get(frame), moved.get(frame)) {
                (Some(from), Some(to)) => {
                    let d = from.inverse() * to;
                    let v = if slides {
                        d.translation.vector
                    } else {
                        d.rotation.scaled_axis()
                    };
                    Vec3::new(v.x as f32, v.y as f32, v.z as f32)
                }
                _ => Vec3::Z,
            };
            (frame, slides, way.normalize_or(Vec3::Z))
        })
        .collect()
}

/// Keeps what the window knows for the robot chosen now, in the simulation
/// running now: as it opens, when another robot is chosen, when one is added
/// or taken away, and after the simulation starts again. The robot left
/// keeps its pose, and the window keeps it for when it is chosen again.
fn sync(session: &mut Session, posing: &mut Posing, posable: bool, of: (usize, u32)) {
    let (i, generation) = of;
    if posing.open {
        let angles = std::mem::take(&mut posing.angles);
        let who = std::mem::take(&mut posing.who);
        if !angles.is_empty() {
            posing.kept.insert(who, angles);
        }
    }
    // A robot taken away takes its pose with it.
    let names = &session.names;
    posing.kept.retain(|name, _| names.contains(name));
    posing.crew = names.len();
    if posing.of.1 != generation && !posing.kept.is_empty() {
        // Started again, as after a save: each robot takes its pose again.
        for (name, angles) in &posing.kept {
            if let Some(j) = session.index_of(name) {
                hold(session, j, Some(angles.clone()));
            }
        }
        posing.ease = EASE;
    }
    posing.of = of;
    posing.who = session.names.get(i).cloned().unwrap_or_default();
    (posing.hover, posing.drag) = (None, None);
    posing.open = posable;
    if !posable {
        posing.joints.clear();
        return;
    }
    // Its own pose being made, else one that a route's step holds.
    let kept = posing.kept.remove(&posing.who);
    posing.angles = kept.unwrap_or_else(|| session.sim().held_body_of(i));
    posing.joints = session.sim().body_joints_of(i);
}

/// Fold all and Unfold all: whether every section and group is to close or
/// to open, in this frame, if one was pressed a moment ago. It holds for a
/// few frames: a group inside another shows once the one around it opened.
fn folds(ui: &mut egui::Ui, asked: &mut Asked) -> Option<bool> {
    ui.horizontal(|ui| {
        if ui.small_button("Fold all").on_hover_text(FOLD).clicked() {
            asked.fold = Some((false, FOLD_FRAMES));
        }
        if ui
            .small_button("Unfold all")
            .on_hover_text(UNFOLD)
            .clicked()
        {
            asked.fold = Some((true, FOLD_FRAMES));
        }
    });
    let (open, left) = asked.fold.as_mut()?;
    let open = *open;
    *left = left.saturating_sub(1);
    if *left == 0 {
        asked.fold = None;
    }
    Some(open)
}

/// A section that folds, called `title`, open at first: what `add` gives,
/// while it is open. Opens or closes as `fold` says, if it says.
fn section<R>(
    ui: &mut egui::Ui,
    title: &str,
    fold: Option<bool>,
    add: impl FnOnce(&mut egui::Ui) -> R,
) -> Option<R> {
    let header = egui::CollapsingHeader::new(RichText::new(title).strong())
        .id_salt(("poses section", title))
        .default_open(true)
        .open(fold);
    header.show(ui, add).body_returned
}

/// Whether the model and the arm both have a pose called `name`, when one
/// pose for both is offered: `one` has the model and the arm then.
fn in_both(one: Option<(&Skin, &Arm)>, name: &str) -> bool {
    let Some((skin, arm)) = one else {
        return false;
    };
    skin.poses.contains_key(name) && arm.poses.contains_key(name)
}

/// The 3D model's joints, Rest, its poses and Save as…. The poses that the
/// arm has too, by `both`, show in the section for both instead.
fn body_part(
    ui: &mut egui::Ui,
    skin: &Skin,
    posing: &mut Posing,
    asked: &mut Asked,
    fold: Option<bool>,
    both: impl Fn(&str) -> bool,
) -> Option<Order> {
    let mut order = None;
    ui.label(RichText::new("Joints").strong());
    if posing.joints.is_empty() {
        ui.weak(NO_JOINTS);
    }
    let (joints, tree, angles) = (&posing.joints, &posing.tree, &mut posing.angles);
    egui::ScrollArea::vertical()
        .id_salt("body joints")
        .max_height(JOINTS_HEIGHT)
        .show(ui, |ui| {
            for top in &tree.top {
                if branch(ui, top, joints, skin, angles, fold) {
                    order = Some(Order::Hold);
                }
            }
        });
    let rest_button = ui.add_enabled(!angles.is_empty(), egui::Button::new("Rest"));
    let rest_button = rest_button.on_disabled_hover_text(AT_REST);
    if rest_button.on_hover_text(REST).clicked() {
        angles.clear();
        order = Some(Order::Hold);
    }
    ui.label(RichText::new("Saved poses").strong());
    let mut listed = false;
    for (name, pose) in &skin.poses {
        if both(name.as_str()) {
            continue;
        }
        listed = true;
        let (shown, deleted) = saved(ui, List::Body, name, SHOW, asked);
        if shown {
            angles.clone_from(pose);
            order = Some(Order::Hold);
        }
        if deleted {
            order = Some(Order::Delete(List::Body, name.clone()));
        }
    }
    if !listed {
        ui.weak(NO_POSES);
    }
    let check = |name: &str| -> Result<String, &'static str> {
        let key = pose_name(name, |k| has(skin.poses.keys(), k))?;
        let any = angles.iter().any(|(n, a)| turned(Some(skin), n, *a));
        if any { Ok(key) } else { Err(SAME_AS_REST) }
    };
    if let Some(key) = save_as(ui, List::Body, asked, check) {
        order = Some(Order::Save(key, moved(Some(skin), angles)));
    }
    order
}

/// A joint's slider, under the joints above it, with the joints below it
/// under its own name, which folds; or a group of joints that folds. True
/// if a slider was moved.
fn branch(
    ui: &mut egui::Ui,
    at: &Branch,
    joints: &[BodyJoint],
    skin: &Skin,
    angles: &mut BTreeMap<String, f64>,
    fold: Option<bool>,
) -> bool {
    let joint = at.joint.and_then(|k| joints.get(k));
    if at.kids.is_empty() {
        return joint.is_some_and(|joint| slider(ui, skin, joint, angles));
    }
    let mut changed = false;
    let header = egui::CollapsingHeader::new(at.label.as_str())
        .id_salt(("pose joints", &at.label))
        .default_open(true)
        .open(fold);
    header.show(ui, |ui| {
        if let Some(joint) = joint {
            changed |= slider(ui, skin, joint, angles);
        }
        for kid in &at.kids {
            changed |= branch(ui, kid, joints, skin, angles, fold);
        }
    });
    changed
}

/// A joint's slider, in degrees. True if it was moved: the joint then holds
/// its new angle.
fn slider(
    ui: &mut egui::Ui,
    skin: &Skin,
    joint: &BodyJoint,
    angles: &mut BTreeMap<String, f64>,
) -> bool {
    let [lo, hi] = limits_of(joint);
    let now = angles.get(&joint.name).copied();
    let now = now.unwrap_or_else(|| rest(Some(skin), &joint.name));
    let mut degrees = now.to_degrees();
    let slider = egui::Slider::new(&mut degrees, lo.to_degrees()..=hi.to_degrees())
        .text(joint.name.as_str())
        .suffix("°")
        .max_decimals(1);
    let changed = ui.add(slider).changed();
    if changed {
        angles.insert(joint.name.clone(), degrees.to_radians());
    }
    changed
}

/// The joints under the joint above each, in the model's tree. One whose
/// joint above is not among them is at the top.
fn by_parent(joints: &[BodyJoint]) -> Vec<Branch> {
    let place: BTreeMap<&str, usize> = (joints.iter().enumerate())
        .map(|(k, j)| (j.name.as_str(), k))
        .collect();
    let mut kids: Vec<Vec<usize>> = vec![Vec::new(); joints.len()];
    let mut top = Vec::new();
    for (k, joint) in joints.iter().enumerate() {
        let above = joint.parent.as_deref().and_then(|p| place.get(p).copied());
        match above.filter(|&p| p != k) {
            Some(p) => kids[p].push(k),
            None => top.push(k),
        }
    }
    let mut seen = vec![false; joints.len()];
    let mut tree: Vec<Branch> = Vec::new();
    for k in top {
        tree.push(grow(k, joints, &kids, &mut seen));
    }
    // Joints above one another in a ring, which no model should have: at
    // the top, one by one.
    for (k, joint) in joints.iter().enumerate() {
        if !seen[k] {
            tree.push(leaf(k, joint));
        }
    }
    tree
}

/// The `k`th joint with the joints below it, and theirs.
fn grow(k: usize, joints: &[BodyJoint], kids: &[Vec<usize>], seen: &mut [bool]) -> Branch {
    seen[k] = true;
    let mut branch = leaf(k, &joints[k]);
    for &kid in &kids[k] {
        if !seen[kid] {
            branch.kids.push(grow(kid, joints, kids, seen));
        }
    }
    branch
}

/// The `k`th joint, alone.
fn leaf(k: usize, joint: &BodyJoint) -> Branch {
    Branch {
        joint: Some(k),
        label: joint.name.clone(),
        kids: Vec::new(),
    }
}

/// The joints in groups by what their names tell, such as Left leg, for a
/// model that does not tell which joint is above which. The others are in
/// Other; when no name tells anything, they are not grouped.
fn by_name(joints: &[BodyJoint]) -> Vec<Branch> {
    let mut groups: Vec<Branch> = Vec::new();
    let mut other = Vec::new();
    for (k, joint) in joints.iter().enumerate() {
        let Some(label) = group_of(&joint.name) else {
            other.push(leaf(k, joint));
            continue;
        };
        match groups.iter().position(|g| g.label == label) {
            Some(g) => groups[g].kids.push(leaf(k, joint)),
            None => groups.push(Branch {
                joint: None,
                label,
                kids: vec![leaf(k, joint)],
            }),
        }
    }
    if groups.is_empty() {
        return other;
    }
    if !other.is_empty() {
        groups.push(Branch {
            joint: None,
            label: OTHER.to_owned(),
            kids: other,
        });
    }
    groups
}

/// The group of a joint, by its name: its side, front or rear, and limb,
/// such as "Front left leg". None if the name tells neither.
fn group_of(name: &str) -> Option<String> {
    let lower = name.to_ascii_lowercase();
    let words = lower.split(|c: char| !c.is_ascii_alphanumeric());
    let (mut end, mut side, mut limb) = (None, None, None);
    for word in words.filter(|w| !w.is_empty()) {
        // Short marks such as FL, for front left, or l for left.
        let (e, s) = match word {
            "fl" | "lf" => (Some("front"), Some("left")),
            "fr" | "rf" => (Some("front"), Some("right")),
            "rl" | "hl" | "lh" | "bl" => (Some("rear"), Some("left")),
            "rr" | "hr" | "rh" | "br" => (Some("rear"), Some("right")),
            "l" => (None, Some("left")),
            "r" => (None, Some("right")),
            _ => (None, None),
        };
        end = end.or(e).or_else(|| end_of(word));
        side = side.or(s).or_else(|| side_of(word));
        limb = limb.or_else(|| limb_of(word));
    }
    let place = match (end, side) {
        (Some(e), Some(s)) => format!("{e} {s}"),
        (Some(one), None) | (None, Some(one)) => one.to_owned(),
        (None, None) => String::new(),
    };
    let label = match (place.is_empty(), limb) {
        (true, None) => return None,
        (true, Some(limb)) => limb.to_owned(),
        (false, None) => place,
        (false, Some(limb)) => format!("{place} {limb}"),
    };
    let mut letters = label.chars();
    let first = letters.next()?.to_ascii_uppercase();
    Some(first.to_string() + letters.as_str())
}

/// Front or rear, if a word of a joint's name tells it.
fn end_of(word: &str) -> Option<&'static str> {
    if word.starts_with("front") || word == "fore" {
        Some("front")
    } else if word.starts_with("rear") || word == "back" || word == "hind" {
        Some("rear")
    } else {
        None
    }
}

/// Left or right, if a word of a joint's name tells it.
fn side_of(word: &str) -> Option<&'static str> {
    if word.starts_with("left") {
        Some("left")
    } else if word.starts_with("right") {
        Some("right")
    } else {
        None
    }
}

/// The limb that a word of a joint's name is part of, if it tells one.
fn limb_of(word: &str) -> Option<&'static str> {
    const LIMBS: [(&str, &str); 5] = [
        ("head", "head neck"),
        ("arm", "arm shoulder elbow wrist hand finger"),
        ("leg", "leg hip knee ankle thigh calf shin foot toe"),
        ("waist", "waist torso trunk spine"),
        ("wheel", "wheel"),
    ];
    let names = |(_, parts): &&(&str, &str)| parts.split(' ').any(|p| word.contains(p));
    LIMBS.iter().find(names).map(|(limb, _)| *limb)
}

/// The arm's joints, as in Move the arm, Home, its poses and Save as…. The
/// poses that the model has too, by `both`, show in the section for both
/// instead.
fn arm_part(
    ui: &mut egui::Ui,
    arm: &Arm,
    chain: &Chain,
    now: &[f64],
    moves: bool,
    asked: &mut Asked,
    both: impl Fn(&str) -> bool,
) -> Option<Order> {
    let mut order = None;
    ui.label(RichText::new("Joints").strong());
    ui.weak(if moves { ARM_ABOUT } else { WAITS });
    if let Some(q) = joint_sliders(ui, chain, now, &mut asked.arm_angles) {
        order = Some(Order::ArmTo(q));
    }
    let fits = arm.home.len() == chain.limits.len();
    let home = ui.add_enabled(fits, egui::Button::new("Home"));
    let home = home.on_disabled_hover_text(HOME_UNFIT);
    if home.on_hover_text(HOME).clicked() {
        asked.arm_angles = None;
        order = Some(Order::ArmHome);
    }
    ui.label(RichText::new("Saved poses").strong());
    let mut listed = false;
    for (name, q) in &arm.poses {
        if both(name.as_str()) {
            continue;
        }
        listed = true;
        let (shown, deleted) = saved(ui, List::Arm, name, SHOW_ARM, asked);
        if shown {
            order = Some(Order::ArmTo(q.clone()));
        }
        if deleted {
            order = Some(Order::Delete(List::Arm, name.clone()));
        }
    }
    if !listed {
        ui.weak(NO_POSES);
    }
    let check = |name: &str| {
        let home = |k: &str| k.eq_ignore_ascii_case(robo_msgs::HOME_POSE);
        pose_name(name, |k| home(k) || has(arm.poses.keys(), k))
    };
    if let Some(key) = save_as(ui, List::Arm, asked, check) {
        let q = asked.arm_angles.clone().unwrap_or_else(|| now.to_vec());
        order = Some(Order::ArmSave(key, q));
    }
    order
}

/// A slider for each of an arm's joints, at `now`, or at `angles` while
/// they are being set: the angles to move to, once a slider is let go.
fn joint_sliders(
    ui: &mut egui::Ui,
    chain: &Chain,
    now: &[f64],
    angles: &mut Option<Vec<f64>>,
) -> Option<Vec<f64>> {
    let mut chosen = None;
    let moving = chain.moving();
    for (k, limit) in chain.limits.iter().enumerate() {
        let slides = moving.get(k).is_some_and(|(_, s)| *s);
        let value = angles.as_ref().map_or(now[k], |q| q[k]);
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
            let q = angles.get_or_insert_with(|| now.to_vec());
            q[k] = if slides { shown } else { shown.to_radians() };
        }
        // The arm moves when the slider is let go.
        let done = response.drag_stopped() || (response.changed() && !response.dragged());
        if done && let Some(q) = angles.take() {
            chosen = Some(q);
        }
    }
    chosen
}

/// One of the arms beside the first, number `which` among the robot's arms:
/// its joints, Home, and its saved poses to move to. Save as… keeps the
/// joint angles under a name, in the arm's own table of the robot file.
fn other_arm_part(
    ui: &mut egui::Ui,
    which: usize,
    arm: &Arm,
    chain: &Chain,
    now: &[f64],
    moves: bool,
    asked: &mut Asked,
) -> Option<Order> {
    let mut order = None;
    ui.weak(if moves { ARM_ABOUT } else { WAITS });
    let angles = asked.more_angles.get_mut(which - 1)?;
    if let Some(q) = joint_sliders(ui, chain, now, angles) {
        order = Some(Order::OtherTo(which, q));
    }
    let fits = arm.home.len() == chain.limits.len();
    let home = ui.add_enabled(fits, egui::Button::new("Home"));
    let home = home.on_disabled_hover_text(HOME_UNFIT);
    if home.on_hover_text(HOME).clicked() {
        *angles = None;
        order = Some(Order::OtherHome(which));
    }
    if !arm.poses.is_empty() {
        ui.label(RichText::new("Saved poses").strong());
    }
    for (name, q) in &arm.poses {
        let button = ui.button(name.as_str()).on_hover_text(SHOW_ARM);
        if button.clicked() {
            order = Some(Order::OtherTo(which, q.clone()));
        }
    }
    let check = |name: &str| {
        let home = |k: &str| k.eq_ignore_ascii_case(robo_msgs::HOME_POSE);
        pose_name(name, |k| home(k) || has(arm.poses.keys(), k))
    };
    if let Some(key) = save_as(ui, List::Other(which), asked, check) {
        let set = asked.more_angles.get(which - 1).cloned().flatten();
        let q = set.unwrap_or_else(|| now.to_vec());
        order = Some(Order::OtherSave(which, key, q));
    }
    order
}

/// The joint angles now of one of the arms beside the first, whose joints
/// the simulation measures as "<arm>/<joint>", else as it starts.
fn other_now(arm: &Arm, chain: &Chain, joints: &[(String, f64)]) -> Vec<f64> {
    (chain.limits.iter().enumerate())
        .map(|(k, limit)| {
            let name = format!("{}/{}", arm.name, limit.name);
            arm_angle(&name, k, &arm.home, joints)
        })
        .collect()
}

/// The poses of one name for the model and the arm: each shows once, Show
/// takes both, and Delete deletes both. Save body and arm as one pose…
/// saves the model's angles and the arm's under one name.
fn both_part(
    ui: &mut egui::Ui,
    skin: &Skin,
    arm: &Arm,
    now: &[f64],
    angles: &mut BTreeMap<String, f64>,
    asked: &mut Asked,
) -> Option<Order> {
    let mut order = None;
    ui.weak(BOTH_ABOUT);
    let mut listed = false;
    for (name, pose) in &skin.poses {
        let Some(q) = arm.poses.get(name) else {
            continue;
        };
        listed = true;
        let (shown, deleted) = saved(ui, List::Both, name, SHOW_BOTH, asked);
        if shown {
            angles.clone_from(pose);
            order = Some(Order::Both(q.clone()));
        }
        if deleted {
            order = Some(Order::Delete(List::Both, name.clone()));
        }
    }
    if !listed {
        ui.weak(NO_POSES);
    }
    let check = |name: &str| -> Result<String, &'static str> {
        let home = |k: &str| k.eq_ignore_ascii_case(robo_msgs::HOME_POSE);
        let taken = |k: &str| home(k) || has(skin.poses.keys(), k) || has(arm.poses.keys(), k);
        let key = pose_name(name, taken)?;
        let any = angles.iter().any(|(n, a)| turned(Some(skin), n, *a));
        if any { Ok(key) } else { Err(SAME_AS_REST) }
    };
    if let Some(key) = save_as(ui, List::Both, asked, check) {
        let q = asked.arm_angles.clone().unwrap_or_else(|| now.to_vec());
        order = Some(Order::BothSave(key, moved(Some(skin), angles), q));
    }
    order
}

/// The arm's joint angles now, as the simulation measures them, else as it
/// starts.
fn arm_now(chain: &Chain, home: &[f64], joints: &[(String, f64)]) -> Vec<f64> {
    (chain.limits.iter().enumerate())
        .map(|(k, limit)| arm_angle(&limit.name, k, home, joints))
        .collect()
}

/// The angle of the arm's `k`th joint, called `name`, as the simulation
/// measures it, else as it starts.
fn arm_angle(name: &str, k: usize, home: &[f64], joints: &[(String, f64)]) -> f64 {
    let known = joints.iter().find(|(n, _)| *n == name);
    known.map_or_else(|| home.get(k).copied().unwrap_or(0.0), |(_, q)| *q)
}

/// One saved pose: its name, Show, and Delete, which asks first. Whether
/// Show was pressed, and Delete answered. One for both is marked so, and
/// Delete deletes both.
fn saved(
    ui: &mut egui::Ui,
    list: List,
    name: &str,
    show_tip: &str,
    asked: &mut Asked,
) -> (bool, bool) {
    let (mut shown, mut deleted) = (false, false);
    ui.horizontal(|ui| {
        ui.label(name);
        if list == List::Both {
            ui.weak("(body and arm)");
        }
        shown = ui.button("Show").on_hover_text(show_tip).clicked();
        let asking = asked.deleting.as_ref();
        let asking = asking.is_some_and(|(l, n)| *l == list && n == name);
        let delete = |ui: &mut egui::Ui| {
            let button = ui.button("Delete");
            let button = if list == List::Both {
                button.on_hover_text(DELETE_BOTH)
            } else {
                button
            };
            button.clicked()
        };
        if asking {
            ui.colored_label(orange(), "Delete it?");
            deleted = delete(ui);
            if deleted || ui.button("Cancel").clicked() {
                asked.deleting = None;
            }
        } else if delete(ui) {
            asked.deleting = Some((list, name.to_owned()));
        }
    });
    (shown, deleted)
}

/// Save as…, which asks for a name and gives it, as the robot file's key,
/// once Save is pressed. `check` says whether the name will do.
fn save_as(
    ui: &mut egui::Ui,
    list: List,
    asked: &mut Asked,
    check: impl Fn(&str) -> Result<String, &'static str>,
) -> Option<String> {
    let naming = asked.naming.as_mut().filter(|(l, _)| *l == list);
    let Some((_, name)) = naming else {
        let (text, tip) = match list {
            List::Body | List::Arm | List::Other(_) => ("Save as…", SAVE),
            List::Both => ("Save body and arm as one pose…", SAVE_BOTH),
        };
        if ui.button(text).on_hover_text(tip).clicked() {
            asked.naming = Some((list, String::new()));
        }
        return None;
    };
    let hint = match list {
        List::Body | List::Both => "wave",
        List::Arm | List::Other(_) => "reach up",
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

/// Saves one pose for both, as `name`: the model's `pose` and the arm's
/// joint angles `q`. Whether the arm's was saved, and the model's.
fn save_both(
    session: &mut Session,
    options: &Options,
    name: &str,
    pose: &BTreeMap<String, f64>,
    q: &[f64],
) -> (bool, bool) {
    // That the robot gets a file of its own, if it does, stays told.
    let earlier = session.notice.take();
    if let Err(e) = crate::crew::own_file(session, options) {
        session.notice = earlier;
        session.error = Some(format!("The pose was not saved: {e:#}"));
        return (false, false);
    }
    let copied = session.notice.take();
    let arm = crate::arm::save_pose(session, options, name, q);
    let body = arm && save(session, options, name, pose);
    if body {
        let done = format!("The pose '{name}' is saved for the body and the arm.");
        session.notice = Some(match copied {
            Some(copied) => format!("{copied} {done}"),
            None => done,
        });
    } else if session.notice.is_none() {
        session.notice = copied;
    }
    (arm, body)
}

/// Takes the model's or the arm's pose out of the robot's file, or both of
/// one name, and starts the simulation again.
fn delete(session: &mut Session, options: &Options, list: List, name: &str) {
    let kind = &session.cfg.kind;
    let (body, arm) = (skin_table(kind), crate::arm::arm_table(kind));
    let tables = match list {
        List::Body => [body, None],
        List::Arm => [arm, None],
        List::Both if body.is_some() && arm.is_some() => [body, arm],
        List::Both | List::Other(_) => [None, None],
    };
    if tables[0].is_none() {
        return;
    }
    let edit = |text: &str| -> anyhow::Result<String> {
        let mut text = text.to_owned();
        for table in tables.into_iter().flatten() {
            text = RobotConfig::remove(&text, &format!("{table}.poses"), name)?;
        }
        Ok(text)
    };
    let done = match list {
        List::Both => format!("The pose '{name}' is deleted, for the body and the arm."),
        List::Body | List::Arm | List::Other(_) => format!("The pose '{name}' is deleted."),
    };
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

/// While the window is open: a dot on each joint of the model and of the
/// arm, brighter with a ring around its axis, or a line along it for a joint
/// that slides, for the one under the mouse or dragged. Where the joints are
/// is taken here, after the robot moved, once a frame; the arm's only when
/// it or the robot moved.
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
    place_arm(&session, &mut posing.arm);
    let hover = posing.hover;
    let dragged = posing.drag.as_ref().map(|d| (d.part, d.k));
    for (part, joints) in posing.parts() {
        for (k, joint) in joints.iter().enumerate() {
            let strong = hover == Some((part, k)) || dragged == Some((part, k));
            let spot = to_bevy() * Vec3::from(joint.at);
            if !strong {
                let color = match part {
                    Part::Body => Color::srgb(1.0, 1.0, 1.0),
                    Part::Arm => Color::srgb(0.6, 0.85, 1.0),
                };
                gizmos.sphere(spot, 0.02, color);
                continue;
            }
            let color = Color::srgb(1.0, 0.75, 0.2);
            gizmos.sphere(spot, 0.035, color);
            let axis = (to_bevy() * Vec3::from(joint.axis)).normalize_or(Vec3::Z);
            if posing.slides(part, k) {
                gizmos.line(spot - axis * 0.08, spot + axis * 0.08, color);
            } else {
                let turn = Quat::from_rotation_arc(Vec3::Z, axis);
                gizmos.circle(Isometry3d::new(spot, turn), 0.08, color);
            }
        }
    }
}

/// Finds where the arm's joints that move are in the world, as the
/// simulation has the arm now: only when the simulation moved since, the
/// arm or the robot that carries it.
fn place_arm(session: &Session, dots: &mut ArmDots) {
    let Some((_, _, Some(chain))) = &dots.chain else {
        return;
    };
    let Some(arm) = session.cfg.arm() else {
        return;
    };
    let moves = session.sim().moves();
    if dots.moves == Some(moves) || dots.axes.len() != chain.limits.len() {
        return;
    }
    dots.moves = Some(moves);
    if dots.joints.len() != chain.limits.len() {
        // Each under the one before it in the chain.
        let above = |k: usize| k.checked_sub(1).map(|j| chain.limits[j].name.clone());
        dots.joints = (chain.limits.iter().enumerate())
            .map(|(k, limit)| BodyJoint {
                name: limit.name.clone(),
                at: [0.0; 3],
                axis: [0.0, 0.0, 1.0],
                angle: 0.0,
                limits: Some([limit.min, limit.max]),
                parent: above(k),
            })
            .collect();
    }
    dots.q.clear();
    for (k, limit) in chain.limits.iter().enumerate() {
        dots.q
            .push(arm_angle(&limit.name, k, &arm.home, &session.joints));
    }
    let frames = chain.frames(&dots.q);
    let (base, turn) = arm_base(session, session.chosen());
    let all = dots.joints.iter_mut().zip(&dots.axes).zip(&dots.q);
    for ((joint, (frame, _, way)), angle) in all {
        let Some(f) = frames.get(*frame) else {
            continue;
        };
        let v = f.translation.vector;
        let r = f.rotation;
        let here = turn * Quat::from_xyzw(r.i as f32, r.j as f32, r.k as f32, r.w as f32);
        let spot = base + turn * Vec3::new(v.x as f32, v.y as f32, v.z as f32);
        joint.at = spot.to_array();
        joint.axis = (here * *way).normalize_or(Vec3::Z).to_array();
        joint.angle = *angle;
    }
}

/// Where the base of the `i`th robot's arm is in the world, z up, and how it
/// is turned: an arm robot's own base, or the mount of the arm that a robot
/// carries, as the simulation bolts it on.
fn arm_base(session: &Session, i: usize) -> (Vec3, Quat) {
    let pose = session.sim().pose_of(i);
    let [x, y, z, w] = pose.orientation.map(|v| v as f32);
    let turn = Quat::from_xyzw(x, y, z, w).normalize();
    let at = Vec3::from(pose.position.map(|v| v as f32));
    let Some(arm) = session.cfg.carried_arm() else {
        return (at, turn);
    };
    let mount = Vec3::from(arm.mount.map(|v| v as f32));
    let yaw = Quat::from_rotation_z(arm.mount_yaw.to_radians() as f32);
    (at + turn * mount, turn * yaw)
}

/// Moves the arm as its slider does: the dragged joint to its new angle, the
/// others where they are.
fn arm_to(session: &mut Session, dots: &ArmDots, turn: &Turn) {
    let Some((_, _, Some(chain))) = &dots.chain else {
        return;
    };
    if dots.q.len() != chain.limits.len() || turn.k >= dots.q.len() {
        return;
    }
    let mut q = dots.q.clone();
    q[turn.k] = turn.angle;
    session.move_arm_to(&q, crate::arm::pose(chain, &q));
}

/// The handle nearest to `cursor` on the screen, if one is near enough, of
/// the model or of the arm.
fn nearest(
    parts: [(Part, &[BodyJoint]); 2],
    camera: &Camera,
    at: &GlobalTransform,
    cursor: Vec2,
) -> Option<(Part, usize)> {
    let mut best: Option<(f32, Part, usize)> = None;
    for (part, joints) in parts {
        for (k, joint) in joints.iter().enumerate() {
            let spot = to_bevy() * Vec3::from(joint.at);
            let Ok(spot) = camera.world_to_viewport(at, spot) else {
                continue;
            };
            let away = spot.distance(cursor);
            if away < GRAB && best.is_none_or(|(b, ..)| away < b) {
                best = Some((away, part, k));
            }
        }
    }
    best.map(|(_, part, k)| (part, k))
}

/// While the window is open: a left drag on a joint's handle turns that
/// joint, around it on the screen, or up and down when its axis lies across
/// the view, within its limits; a sliding joint of the arm along its axis.
/// The model takes it at once, the arm when the mouse lets go. Esc puts it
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
            // The arm was not sent anywhere yet: it stays.
            if turn.part == Part::Body {
                match turn.before {
                    Some(angle) => posing.angles.insert(turn.name, angle),
                    None => posing.angles.remove(&turn.name),
                };
                hold_all(&mut session, i, &mut posing);
            }
            return;
        }
        // Let go: the pose stays, and the arm moves to it.
        if !buttons.pressed(MouseButton::Left) {
            if turn.part == Part::Arm && turn.before != Some(turn.angle) {
                arm_to(&mut session, &posing.arm, &turn);
            }
            return;
        }
        let joint = posing.joints_of(turn.part).get(turn.k);
        let joint = joint.filter(|j| j.name == turn.name);
        let (Some(joint), Some(cursor)) = (joint, cursor) else {
            posing.drag = Some(turn);
            return;
        };
        let was = turn.angle;
        steer(&mut turn, joint, (camera, at), cursor);
        if turn.angle != was && turn.part == Part::Body {
            posing.angles.insert(turn.name.clone(), turn.angle);
            hold_all(&mut session, i, &mut posing);
        }
        posing.drag = Some(turn);
        return;
    }
    let over = over_view(camera, &window, &egui) && !seen.has_mouse();
    let hover = match cursor {
        Some(c) if over => nearest(posing.parts(), camera, at, c),
        _ => None,
    };
    if posing.hover != hover {
        posing.hover = hover;
    }
    let (Some((part, k)), Some(cursor)) = (hover, cursor) else {
        return;
    };
    if !buttons.just_pressed(MouseButton::Left) || keys.any_pressed(COMMAND) {
        return;
    }
    // Neither a click on the floor nor a turn of the view.
    buttons.clear_just_pressed(MouseButton::Left);
    let joint = &posing.joints_of(part)[k];
    let (before, angle, limits) = match part {
        Part::Body => {
            let before = posing.angles.get(&joint.name).copied();
            let skin = skin_of(&session.cfg);
            let angle = before.unwrap_or_else(|| rest(skin, &joint.name));
            (before, angle, limits_of(joint))
        }
        Part::Arm => {
            let limits = joint.limits.unwrap_or([joint.angle; 2]);
            let angle = joint.angle.clamp(limits[0], limits[1]);
            (Some(angle), angle, limits)
        }
    };
    let sweep = sweep_of(joint, (camera, at), cursor);
    let turn = Turn {
        part,
        k,
        name: joint.name.clone(),
        slides: posing.slides(part, k),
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
/// other. A sliding joint goes as far along its axis as the mouse did.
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
    let step = if turn.slides {
        slide(joint, (camera, at), cursor - turn.last)
    } else if facing.abs() > SIDE_ON {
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

/// How far a sliding joint goes, in metres, as the mouse moved by `moved` on
/// the screen: as far along its axis as the mouse went, or up and down when
/// the axis points at the camera.
fn slide(joint: &BodyJoint, (camera, at): (&Camera, &GlobalTransform), moved: Vec2) -> f64 {
    let from = to_bevy() * Vec3::from(joint.at);
    let to = from + to_bevy() * Vec3::from(joint.axis) * SLIDE_PROBE;
    let start = camera.world_to_viewport(at, from);
    let end = camera.world_to_viewport(at, to);
    let (Ok(start), Ok(end)) = (start, end) else {
        return 0.0;
    };
    let along = end - start;
    if along.length() < NEAR_CENTRE {
        return -f64::from(moved.y) * SLIDE_PER_POINT;
    }
    f64::from(moved.dot(along) / along.length_squared() * SLIDE_PROBE)
}

/// An angle between -π and π.
fn wrap(a: f32) -> f32 {
    (a + PI).rem_euclid(TAU) - PI
}

/// The name and angle of the joint under the mouse, or dragged, beside it
/// in the 3D view: in metres for a joint that slides.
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
    let dragged = posing.drag.as_ref().map(|d| (d.part, d.k));
    let Some((part, k)) = dragged.or(posing.hover) else {
        return Ok(());
    };
    let Some(joint) = posing.joints_of(part).get(k) else {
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
    let angle = match part {
        Part::Body => {
            let skin = skin_of(&session.cfg);
            let angle = posing.angles.get(&joint.name).copied();
            angle.unwrap_or_else(|| rest(skin, &joint.name))
        }
        // The arm moves once the mouse lets go: till then, where it is
        // dragged to.
        Part::Arm => posing.drag.as_ref().map_or(joint.angle, |d| d.angle),
    };
    let slides = posing.slides(part, k);
    let value = if slides {
        format!("{angle:.3} m")
    } else {
        format!("{:.0}°", angle.to_degrees())
    };
    let keys = match (dragged, part) {
        (None, _) if slides => SLIDE_HINT,
        (None, _) => HINT,
        (Some(_), Part::Body) => DRAG_KEYS,
        (Some(_), Part::Arm) => ARM_DRAG_KEYS,
    };
    let text = format!("{}  {value}\n{keys}", joint.name);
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

    fn joint(name: &str, parent: Option<&str>) -> BodyJoint {
        BodyJoint {
            name: name.to_owned(),
            at: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            angle: 0.0,
            limits: None,
            parent: parent.map(str::to_owned),
        }
    }

    #[test]
    fn joints_are_grouped_by_their_names() {
        assert_eq!(group_of("left_knee_joint").as_deref(), Some("Left leg"));
        assert_eq!(
            group_of("FR_calf_joint").as_deref(),
            Some("Front right leg")
        );
        assert_eq!(group_of("head_yaw").as_deref(), Some("Head"));
        assert_eq!(group_of("joint_3"), None);
        let joints = [joint("joint_1", None), joint("l_elbow", None)];
        let tree = Tree::of(&joints);
        let labels: Vec<_> = tree.top.iter().map(|b| b.label.as_str()).collect();
        assert_eq!(labels, ["Left arm", OTHER]);
    }

    #[test]
    fn joints_are_under_the_joint_above_them() {
        let joints = [
            joint("hip", None),
            joint("knee", Some("hip")),
            joint("ankle", Some("knee")),
            joint("neck", Some("gone")),
        ];
        let tree = Tree::of(&joints);
        assert_eq!(tree.top.len(), 2);
        assert_eq!(tree.top[0].kids[0].kids[0].label, "ankle");
        assert_eq!(tree.top[1].joint, Some(3));
        assert!(tree.fits(&joints) && !tree.fits(&joints[..2]));
    }

    #[test]
    fn angles_wrap_round() {
        assert!((wrap(3.5 * PI) + 0.5 * PI).abs() < 1e-5);
        assert!((wrap(-0.25) + 0.25).abs() < 1e-6);
    }
}
