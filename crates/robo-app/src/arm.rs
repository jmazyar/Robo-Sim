//! A picture of the arm, from above and from the side. Drag the tool's tip to
//! where it should go, or a joint to turn it: the arm moves when the mouse is
//! let go, around obstacles. A real arm waits for Move, so that one click
//! never moves it. The same for an arm that a wheeled or legged robot
//! carries: the picture is then from the arm's base on the robot. A pose can
//! be saved with a name in the robot's file, for a route to go back to it.
//! A camera on the arm shows its picture there too: a click in it moves the
//! tool to what it shows.

mod camera;

use crate::files::write_atomic;
use crate::library::Angles;
use crate::panel::{Files, MENU_HEIGHT, PANEL_WIDTH};
use crate::programs::{Chats, Programs};
use crate::properties::{depth, split_note};
use crate::reach::{Picture, Reach};
use crate::session::{SIMULATED_ONLY, Session};
use crate::theme::orange;
use crate::{Options, Show};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::{Align2, Color32, FontId, Pos2, Rect, RichText, Sense, Shape, Stroke, Vec2};
use robo_brain::kinematics::Chain;
use robo_msgs::{Fitted, Pose, RobotConfig, RobotKind, Tool, ToolKind, ToolName, Words};
use robo_sim::suite::{Goal, Hand};
use std::path::PathBuf;

/// The size of each view, in points.
const VIEW: f32 = 230.0;
/// How far a joint turns, in radians, or slides, in metres, per point that
/// the mouse moves.
const TURN_PER_POINT: f64 = 0.01;
const SLIDE_PER_POINT: f64 = 0.002;

const ABOUT: &str = "Drag the tool's tip, the ring, to where it should go, or a joint, a \
                     dot, to turn it. The arm moves when you let go, around obstacles. Hold \
                     Shift as you let go the tip to add the move as the next step instead.";

/// For an arm that a wheeled or legged robot carries.
const CARRIED: &str = "From the arm's base on the robot: x ahead of it, y to its left. The robot \
                       stands still while the arm moves.";

/// For a real arm: nothing moves before Move is pressed.
const REAL_ABOUT: &str = "Drag the tool's tip, the ring, or a joint, a dot, or use the sliders: \
                          this sets where the arm is to go. The real arm moves only when you \
                          press Move.";
const WAITS: &str = "Not sent yet. Check the shadow arm, then press Move.";
const MOVE_HELP: &str = "At the Max. speed set on the Drive page of the real robot window. \
                         Space stops it.";
const ASK_HOME: &str = "Move the arm home? It moves at once.";
const CANNOT_MOVE: &str = "The app only watches the robot now, or the home pose does not fit the \
                           arm.";
const HOME_UNFIT: &str = "The home pose in the robot's file needs an angle for each joint.";
const STOW_UNFIT: &str = "The robot's file has no stow pose with an angle for each joint.";
const STOW: &str = "Folds the arm in, small, as to drive with: its pose \"stow\". A real arm \
                    waits for Move.";
const SAVE_POSE: &str = "Keep the joint angles set now under a name, in the robot's file. A \
                         route's stop can then move the arm to this pose.";
const WHICH_ARM: &str = "The robot has several arms: choose the one to move.";
/// For a real arm beside the first while MoveIt moves the robot's arm.
const MOVEIT_FIRST: &str = "MoveIt moves only the robot's first arm: the app moves this one \
                            itself, on its own topics.";
/// The orientation of a tool that points straight down: x, y, z and w.
const DOWN: [f64; 4] = [0.0, 1.0, 0.0, 0.0];

/// For a real arm that somebody changes the tool of.
const BY_HAND: &str = "The arm cannot change its tool itself: fit the tool by hand first, \
                       then choose it here.";

/// What the mouse holds.
#[derive(Clone, Copy, PartialEq)]
enum Grab {
    Tool,
    /// A joint, by its place in `Chain::limits`.
    Joint(usize),
}

/// What the arm is to do.
enum Order {
    /// The tool goes there, pointing down: now, or with `true` as the next
    /// step.
    Tool([f64; 3], bool),
    /// The joints go to these angles, joint by joint.
    Joints(Vec<f64>),
    /// The arm goes to the pose that it starts in.
    Home,
    /// Another tool is fitted.
    UseTool(ToolName),
    /// The tool is turned on, or off.
    Switch(bool),
    /// These joint angles are saved as a pose with this name.
    SavePose(String, Vec<f64>),
}

/// What the window remembers between frames.
#[derive(Default)]
pub struct ArmWindow {
    /// The arm's kinematics, and the name of the robot and the arm's model
    /// that they are for: a robot may get another arm.
    chain: Option<(String, PathBuf, Chain)>,
    /// The robot, by its number, the simulation, and the arm that the chain
    /// is for: two robots may share a name and an arm's model, but not their
    /// tools, and a robot's arms may share a model.
    of: (usize, u32, usize),
    /// Which of the robot's arms it shows: 0 for the first.
    which: usize,
    /// Joint angles that are being set, before the arm moves.
    angles: Option<Vec<f64>>,
    /// Where the tool's tip is being dragged to.
    target: Option<[f64; 3]>,
    grab: Option<Grab>,
    /// The way from the base, in radians, that the view from the side looks
    /// across.
    across: f64,
    /// The arm's tools, as its robot file lists them.
    tools: Vec<Tool>,
    /// The tool that `chain` reaches to, once it is known.
    chain_tool: Option<ToolName>,
    /// A real arm: what is set waits for Move, and Home asks first.
    hold: bool,
    /// What was set waits for Move, in `angles` or `target`.
    held: bool,
    /// Home was pressed, and waits for Move or Cancel.
    ask_home: bool,
    /// The name of a pose to save, while it is typed.
    naming: Option<String>,
    /// Where the tool can reach, under the view from above, while it is
    /// shown.
    reach: Option<Picture>,
    /// The joint values of the arm's pose "stow", found with `chain`.
    stow: Vec<f64>,
    /// The picture of a camera on the arm.
    camera: camera::ArmCamera,
}

/// What the row of the tool shows.
struct ToolRow<'a> {
    tools: &'a [Tool],
    /// The tool fitted now.
    current: Option<&'a Tool>,
    on: bool,
    /// Why it took nothing when it was last turned on.
    note: Option<String>,
    /// Whether another tool can be chosen.
    switches: bool,
    /// What to know about changing tools.
    advice: Option<&'static str>,
}

pub fn window(
    mut contexts: EguiContexts,
    mut session: ResMut<Session>,
    mut show: ResMut<Show>,
    mut options: ResMut<Options>,
    files: Res<Files>,
    mut state: Local<ArmWindow>,
    (mut programs, mut chats, mut reach): (ResMut<Programs>, ResMut<Chats>, ResMut<Reach>),
) -> Result {
    if !show.arm {
        return Ok(());
    }
    // An arm robot, or one of the arms that a wheeled or legged robot
    // carries: the first, or the one chosen.
    let count = 1 + session.cfg.more_arms().len();
    if state.which >= count {
        state.which = 0;
    }
    let which = state.which;
    let Some(arm) = session.cfg.all_arms().nth(which) else {
        return Ok(());
    };
    let carried = session.cfg.carried_arm().is_some();
    let same = |(known, urdf, _): &(String, PathBuf, Chain)| {
        *known == session.cfg.name && *urdf == arm.urdf
    };
    let of = (session.chosen(), session.generation, which);
    if state.of != of || !state.chain.as_ref().is_some_and(same) {
        state.of = of;
        let (name, urdf) = (session.cfg.name.clone(), arm.urdf.clone());
        state.chain = Chain::of(arm).ok().map(|chain| (name, urdf, chain));
        state.stow = match &state.chain {
            Some((.., chain)) => robo_brain::reach::stow(arm, chain),
            None => Vec::new(),
        };
        state.tools = arm.tools();
        state.chain_tool = None;
        state.angles = None;
        state.target = None;
        state.held = false;
        state.ask_home = false;
    }
    let home = arm.home.as_slice();
    let ctx = contexts.ctx_mut()?;
    state.reach = Picture::now(state.reach.take(), ctx, &reach, show.reach);
    let Some((name, urdf, mut chain)) = state.chain.take() else {
        return Ok(());
    };
    // Goals are for the tool point of the tool fitted now. The brain knows
    // the first arm's; the simulation the others'.
    let other = if which > 0 {
        session.arm_tool(which)
    } else {
        None
    };
    let fitted = match &other {
        Some(t) => {
            let name = ToolName::new(&t.tool.name).ok();
            name.map(|name| Fitted { name, on: t.on })
        }
        None if which > 0 => None,
        None => session.view.tool,
    };
    if let Some(f) = fitted
        && state.chain_tool != Some(f.name)
        && let Some(tool) = state.tools.iter().find(|t| t.name == f.name.as_str())
    {
        chain.set_tool(tool);
        state.chain_tool = Some(f.name);
    }
    let tools = std::mem::take(&mut state.tools);
    let current = match fitted {
        Some(f) => tools.iter().find(|t| t.name == f.name.as_str()),
        None => tools.get(arm.start_index()),
    };
    let real = session.is_real();
    state.hold = real;
    let (switches, advice) = match (real, arm.changer) {
        (false, _) => (true, None),
        (true, Some(_)) => (true, Some(BY_HAND)),
        (true, None) => (false, Some(robo_msgs::NO_CHANGER)),
    };
    let note = match other {
        _ if real => None,
        Some(t) => t.note,
        None => session.tool().and_then(|t| t.note),
    };
    let row = ToolRow {
        tools: &tools,
        current,
        on: fitted.is_some_and(|f| f.on),
        note,
        switches,
        advice,
    };
    // The joints of the arms beside the first go by "<arm>/<joint>".
    let prefix = match which {
        0 => String::new(),
        _ => format!("{}/", arm.name),
    };
    let now: Vec<f64> = (chain.limits.iter().enumerate())
        .map(|(i, limit)| {
            let mine = |n: &String| n.strip_prefix(prefix.as_str()) == Some(limit.name.as_str());
            let known = session.joints.iter().find(|(n, _)| mine(n));
            known.map_or_else(|| home.get(i).copied().unwrap_or(0.0), |(_, q)| *q)
        })
        .collect();
    state.camera.update(&session, &prefix, &pose(&chain, &now));
    let simulated_only = session.simulated_only(which);
    let moves = session.can_move() && !simulated_only;
    let moveit_first = which > 0 && real && session.cfg.motion() == robo_msgs::Motion::MoveIt;
    let unit = files.1.angles;
    let mut open = true;
    let mut order = None;
    egui::Window::new("Move the arm")
        .open(&mut open)
        .default_pos([PANEL_WIDTH + 60.0, MENU_HEIGHT + 60.0])
        .resizable(false)
        .show(ctx, |ui| {
            if count > 1 {
                choose_arm(ui, &session.arm_names(), &mut state.which);
            }
            if simulated_only {
                ui.colored_label(orange(), SIMULATED_ONLY);
            } else if moveit_first {
                ui.weak(MOVEIT_FIRST);
            }
            if carried {
                ui.weak(CARRIED);
            }
            order = state.ui(ui, &chain, &now, home, moves, unit);
            // A move that the arm did not take says why.
            if let Some(why) = session.arm_refused() {
                ui.colored_label(ui.visuals().error_fg_color, why);
            }
            if let Some(o) = tool_row(ui, &row, moves) {
                order = Some(o);
            }
            crate::reach::controls(ui, &mut show.reach, &mut reach);
        });
    show.arm = open;
    state.tools = tools;
    match order {
        // In the simulation, the tool of an arm beside the first goes along
        // a straight line, as the first one's does, now or as the next step;
        // else the arm goes there joint by joint.
        Some(Order::Tool(at, later)) if which > 0 => {
            let taken = if later {
                session.line_of_later(which, at)
            } else {
                session.move_tool_of(which, at)
            };
            if !taken {
                let goal = Pose {
                    position: at,
                    orientation: DOWN,
                };
                match chain.solve(&goal, &now, |_| true) {
                    Some(q) => session.move_arm_of(which, &q, pose(&chain, &q)),
                    None => session.notice = Some("The arm cannot reach this point.".into()),
                }
            }
        }
        Some(Order::Tool(at, later)) => {
            // The panel's tool goal is an arm robot's.
            if !carried {
                options.tool = at;
            }
            session.move_tool(at, later);
        }
        Some(Order::Joints(q)) => session.move_arm_of(which, &q, pose(&chain, &q)),
        Some(Order::Home) if home.len() == chain.limits.len() => {
            let tool = pose(&chain, home);
            session.arm_home_of(which, tool);
        }
        Some(Order::Home) => {}
        Some(Order::UseTool(tool)) if which > 0 => session.other_arm_use_tool(which, tool),
        Some(Order::UseTool(tool)) => session.then(Goal::Tool { tool }),
        Some(Order::Switch(on)) if which > 0 => session.other_arm_tool_on(which, on),
        Some(Order::Switch(on)) => {
            let hand = if on { Hand::Close } else { Hand::Open };
            session.then(Goal::Hand(hand));
        }
        Some(Order::SavePose(pose, q)) => {
            // A program or chat app that runs now keeps a copy of its own:
            // "left/up" for the pose "up" of the arm called "left".
            let named = match which {
                0 => pose.clone(),
                _ => format!("{}/{pose}", arm.name),
            };
            if save_pose_of(&mut session, &options, which, &pose, &q) {
                let robot = session.chosen();
                crate::programs::add_pose(&mut programs, &mut chats, robot, &named, &q);
            }
        }
        None => {}
    }
    state.chain = Some((name, urdf, chain));
    Ok(())
}

impl ArmWindow {
    fn ui(
        &mut self,
        ui: &mut egui::Ui,
        chain: &Chain,
        now: &[f64],
        home: &[f64],
        moves: bool,
        unit: Angles,
    ) -> Option<Order> {
        let mut order = None;
        if !self.hold && (self.held || self.ask_home) {
            // Back in the simulation, where the arm moves at once.
            self.forget();
            self.ask_home = false;
        }
        ui.weak(if self.hold { REAL_ABOUT } else { ABOUT });
        if !moves {
            ui.weak("It moves once the app drives the robot.");
        }
        let current = points(chain, now);
        // The view from the side looks across the arm, where the tool is.
        if self.grab != Some(Grab::Tool) {
            let tool = current[current.len() - 1];
            self.across = tool[1].atan2(tool[0]);
        }
        ui.horizontal(|ui| {
            for above in [true, false] {
                if let Some(o) = self.view(ui, chain, now, above) {
                    order = Some(o);
                }
            }
        });
        // A click in the camera's picture, as one in the views.
        if let Some((at, later)) = self.camera.ui(ui, self.hold) {
            self.angles = None;
            if self.hold {
                self.target = Some(at);
                self.held = true;
            } else {
                order = Some(Order::Tool(at, later));
            }
        }
        if let Some([x, y, z]) = self.target {
            ui.label(format!("To x {x:.2}  y {y:.2}  z {z:.2} m"));
        }
        if self.held
            && let Some(o) = self.waiting(ui, moves)
        {
            order = Some(o);
        }
        ui.separator();
        ui.label(RichText::new("Joints").strong());
        let moving = chain.moving();
        for (k, limit) in chain.limits.iter().enumerate() {
            let slides = moving.get(k).is_some_and(|(_, s)| *s);
            let value = self.angles.as_ref().map_or(now[k], |q| q[k]);
            // Joints that turn show in the chosen unit.
            let show = |q: f64| unit.show(q.to_degrees());
            let (mut shown, suffix) = if slides {
                (value, " m")
            } else {
                (show(value), unit.unit())
            };
            let range = if slides {
                limit.min..=limit.max
            } else {
                show(limit.min)..=show(limit.max)
            };
            let slider = egui::Slider::new(&mut shown, range)
                .text(limit.name.as_str())
                .suffix(suffix);
            let response = ui.add(slider);
            if response.changed() {
                self.target = None;
                let angles = self.angles.get_or_insert_with(|| now.to_vec());
                angles[k] = if slides {
                    shown
                } else {
                    unit.take(shown).to_radians()
                };
            }
            let done = response.drag_stopped() || (response.changed() && !response.dragged());
            if done && self.hold {
                self.held = self.angles.is_some();
            } else if done && let Some(q) = self.angles.take() {
                order = Some(Order::Joints(q));
            }
        }
        let fits = home.len() == chain.limits.len();
        if self.ask_home {
            ui.colored_label(orange(), ASK_HOME);
            ui.horizontal(|ui| {
                let go = ui.add_enabled(moves && fits, egui::Button::new("Move"));
                let go = go.on_disabled_hover_text(CANNOT_MOVE);
                if go.on_hover_text(MOVE_HELP).clicked() {
                    self.forget();
                    self.ask_home = false;
                    order = Some(Order::Home);
                }
                if ui.button("Cancel").clicked() {
                    self.ask_home = false;
                }
            });
        } else if ui
            .add_enabled(fits, egui::Button::new("Home"))
            .on_hover_text("Back to the pose the arm starts in")
            .on_disabled_hover_text(HOME_UNFIT)
            .clicked()
        {
            if self.hold {
                self.ask_home = true;
            } else {
                order = Some(Order::Home);
            }
        }
        let folds = self.stow.len() == chain.limits.len();
        if ui
            .add_enabled(folds, egui::Button::new("Stow"))
            .on_hover_text(STOW)
            .on_disabled_hover_text(STOW_UNFIT)
            .clicked()
        {
            // As a pose set by hand: a real arm waits for Move.
            self.target = None;
            if self.hold {
                self.angles = Some(self.stow.clone());
                self.held = true;
            } else {
                order = Some(Order::Joints(self.stow.clone()));
            }
        }
        if let Some(o) = self.save_pose(ui, now) {
            order = Some(o);
        }
        order
    }

    /// Save this pose…, which asks for a name: the joint angles set now,
    /// or where the arm is.
    fn save_pose(&mut self, ui: &mut egui::Ui, now: &[f64]) -> Option<Order> {
        let Some(name) = &mut self.naming else {
            let ask = ui.button("Save this pose…").on_hover_text(SAVE_POSE);
            if ask.clicked() {
                self.naming = Some(String::new());
            }
            return None;
        };
        let (mut order, mut done) = (None, false);
        ui.horizontal(|ui| {
            ui.label("Name:");
            let field = egui::TextEdit::singleline(name)
                .hint_text("up")
                .char_limit(Words::MAX)
                .desired_width(110.0);
            let response = ui.add(field);
            crate::text_menu::menu(&response, true);
            let key = pose_key(name);
            let why = key.as_ref().err().copied().unwrap_or_default();
            let save = ui.add_enabled(key.is_ok(), egui::Button::new("Save"));
            if save.on_disabled_hover_text(why).clicked()
                && let Ok(key) = key
            {
                let q = self.angles.clone().unwrap_or_else(|| now.to_vec());
                order = Some(Order::SavePose(key, q));
                done = true;
            }
            done |= ui.button("Cancel").clicked();
        });
        if done {
            self.naming = None;
        }
        order
    }

    /// What was set for a real arm, which waits for Move or Cancel.
    fn waiting(&mut self, ui: &mut egui::Ui, moves: bool) -> Option<Order> {
        let mut order = None;
        ui.colored_label(orange(), WAITS);
        ui.horizontal(|ui| {
            let text = RichText::new("Move").strong();
            let go = ui.add_enabled(moves, egui::Button::new(text));
            let go = go.on_hover_text(MOVE_HELP);
            let go = go.on_disabled_hover_text("It moves once the app drives the robot.");
            if go.clicked() {
                order = match (self.target.take(), self.angles.take()) {
                    (Some(at), _) => Some(Order::Tool(at, false)),
                    (None, Some(q)) => Some(Order::Joints(q)),
                    (None, None) => None,
                };
                self.held = false;
            }
            if ui.button("Cancel").clicked() {
                self.forget();
            }
        });
        order
    }

    /// Forgets what was set and not sent.
    fn forget(&mut self) {
        self.held = false;
        self.angles = None;
        self.target = None;
    }

    /// One view of the arm, which the mouse can drag in.
    fn view(
        &mut self,
        ui: &mut egui::Ui,
        chain: &Chain,
        now: &[f64],
        above: bool,
    ) -> Option<Order> {
        let (response, painter) = ui.allocate_painter(Vec2::splat(VIEW), Sense::click_and_drag());
        let reach = chain.reach().max(0.1);
        let view = View::new(response.rect, above, self.across, reach);
        let looks = ui.visuals();
        painter.rect_filled(response.rect, 4.0, looks.extreme_bg_color);
        if above && let Some(picture) = &self.reach {
            // The row of the largest y is at the top.
            let [x0, y0, x1, y1] = picture.area;
            let corners = [[x0, y1, 0.0], [x1, y0, 0.0]].map(|p| view.screen(p));
            let rect = Rect::from_two_pos(corners[0], corners[1]);
            let whole = Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0));
            painter.image(picture.id(), rect, whole, Color32::WHITE);
        }
        let weak = looks.weak_text_color();
        let base = view.screen([0.0; 3]);
        if above {
            painter.circle_stroke(base, reach as f32 * view.scale, Stroke::new(1.0, weak));
        } else {
            let rect = response.rect;
            let floor = [rect.left(), rect.right()].map(|x| Pos2::new(x, base.y));
            painter.line_segment(floor, Stroke::new(1.0, weak));
        }
        let title = if above { "From above" } else { "From the side" };
        let corner = response.rect.left_top() + Vec2::new(6.0, 4.0);
        let font = FontId::proportional(12.0);
        painter.text(corner, Align2::LEFT_TOP, title, font, weak);
        let joints = chain.moving();
        let moving: Vec<usize> = joints.iter().map(|(i, _)| *i).collect();
        let current = points(chain, now);
        draw(&painter, &view, &current, &moving, looks.text_color());
        let aimed = looks.selection.bg_fill;
        if let Some(q) = &self.angles {
            draw(&painter, &view, &points(chain, q), &moving, aimed);
        }
        if let Some(target) = self.target {
            let at = view.screen(target);
            let stroke = Stroke::new(2.0, aimed);
            painter.line_segment([at - Vec2::X * 8.0, at + Vec2::X * 8.0], stroke);
            painter.line_segment([at - Vec2::Y * 8.0, at + Vec2::Y * 8.0], stroke);
        }
        let tool = current[current.len() - 1];
        let pointer = response.interact_pointer_pos();
        if response.drag_started()
            && let Some(at) = pointer
        {
            let near = |p: [f64; 3]| view.screen(p).distance(at) < 12.0;
            // The nearest handle, so that one beside another is still found.
            let spots = handles(&view, &current, &moving);
            let gaps = spots.iter().map(|h| h.distance(at)).enumerate();
            let joint = gaps
                .filter(|(_, d)| *d < 12.0)
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|(k, _)| k);
            match joint {
                Some(k) if !near(tool) => {
                    self.grab = Some(Grab::Joint(k));
                    self.target = None;
                    // A real arm goes on from what was set and not sent.
                    let keep = self.hold && self.held && self.angles.is_some();
                    if !keep {
                        self.angles = Some(now.to_vec());
                    }
                }
                _ => {
                    self.grab = Some(Grab::Tool);
                    self.angles = None;
                    self.target = Some(view.aim(at, tool));
                }
            }
        }
        if response.dragged()
            && let Some(at) = pointer
        {
            match self.grab {
                Some(Grab::Tool) => {
                    let from = self.target.unwrap_or(tool);
                    self.target = Some(view.aim(at, from));
                }
                Some(Grab::Joint(k)) => {
                    let slides = joints.get(k).is_some_and(|(_, s)| *s);
                    let step = if slides {
                        SLIDE_PER_POINT
                    } else {
                        TURN_PER_POINT
                    };
                    let limit = &chain.limits[k];
                    let angles = self.angles.get_or_insert_with(|| now.to_vec());
                    let moved = angles[k] + f64::from(response.drag_delta().x) * step;
                    angles[k] = moved.clamp(limit.min, limit.max);
                }
                None => {}
            }
        }
        if response.drag_stopped() && self.hold {
            // A real arm waits for Move.
            self.grab = None;
            self.held = self.target.is_some() || self.angles.is_some();
            return None;
        }
        if response.drag_stopped() {
            // With Shift, it becomes the next step.
            let later = ui.input(|i| i.modifiers.shift);
            return match self.grab.take() {
                Some(Grab::Tool) => (self.target.take()).map(|at| Order::Tool(at, later)),
                Some(Grab::Joint(_)) => self.angles.take().map(Order::Joints),
                None => None,
            };
        }
        if response.clicked()
            && let Some(at) = pointer
        {
            if self.hold {
                self.angles = None;
                self.target = Some(view.aim(at, tool));
                self.held = true;
                return None;
            }
            let later = ui.input(|i| i.modifiers.shift);
            return Some(Order::Tool(view.aim(at, tool), later));
        }
        None
    }
}

/// The chooser of the arm to move, for a robot with several: `names` are
/// theirs, and `which` the one chosen.
fn choose_arm(ui: &mut egui::Ui, names: &[&str], which: &mut usize) {
    ui.horizontal(|ui| {
        ui.label("Arm:");
        let chosen = names.get(*which).copied().unwrap_or_default();
        egui::ComboBox::from_id_salt("which arm")
            .selected_text(chosen)
            .show_ui(ui, |ui| {
                for (k, name) in names.iter().enumerate() {
                    ui.selectable_value(which, k, *name);
                }
            })
            .response
            .on_hover_text(WHICH_ARM);
    });
}

/// The tool: which one is fitted, and a switch to turn it on and off.
fn tool_row(ui: &mut egui::Ui, row: &ToolRow, moves: bool) -> Option<Order> {
    let choices = row.tools.len() > 1;
    if !choices && row.current.is_none_or(|t| t.kind == ToolKind::None) {
        return None;
    }
    let mut order = None;
    ui.separator();
    ui.add_enabled_ui(moves, |ui| {
        ui.horizontal(|ui| {
            ui.label(RichText::new("Tool").strong());
            let name = row.current.map_or("", |t| t.name.as_str());
            if choices {
                let choose = ui.add_enabled_ui(row.switches, |ui| {
                    egui::ComboBox::from_id_salt("arm tool")
                        .selected_text(name)
                        .show_ui(ui, |ui| {
                            for t in row.tools {
                                let fitted = t.name == name;
                                let pick = ui.selectable_label(fitted, t.name.as_str());
                                if pick.clicked() && !fitted {
                                    order = ToolName::new(&t.name).ok().map(Order::UseTool);
                                }
                            }
                        });
                });
                if let Some(advice) = row.advice {
                    choose.response.on_disabled_hover_text(advice);
                }
            } else {
                ui.label(name);
            }
            let words = row.current.and_then(|t| switch_words(t.kind));
            if let Some((on, off)) = words {
                if ui.selectable_label(row.on, on).clicked() {
                    order = Some(Order::Switch(true));
                }
                if ui.selectable_label(!row.on, off).clicked() {
                    order = Some(Order::Switch(false));
                }
            }
        });
    });
    if let Some(note) = &row.note {
        ui.weak(note.as_str());
    }
    if choices && let Some(advice) = row.advice {
        ui.weak(advice);
    }
    order
}

/// What turning a tool on and off is called: on, then off.
fn switch_words(kind: ToolKind) -> Option<(&'static str, &'static str)> {
    Some(match kind {
        ToolKind::None => return None,
        ToolKind::Gripper => ("Close", "Open"),
        ToolKind::Suction => ("Suck", "Let go"),
        ToolKind::Magnet => ("Magnet on", "Magnet off"),
        ToolKind::Pen => ("Pen down", "Pen up"),
        ToolKind::Torch => ("Torch on", "Torch off"),
        ToolKind::Screwdriver => ("Spin", "Stop"),
    })
}

/// How one view puts the arm on the screen.
struct View {
    origin: Pos2,
    /// Points per metre.
    scale: f32,
    above: bool,
    across: f64,
}

impl View {
    fn new(rect: Rect, above: bool, across: f64, reach: f64) -> Self {
        let scale = rect.width() / (2.2 * reach as f32);
        // From the side, there is more room above the base than below it.
        let origin = if above {
            rect.center()
        } else {
            Pos2::new(rect.center().x, rect.top() + 0.65 * rect.height())
        };
        Self {
            origin,
            scale,
            above,
            across,
        }
    }

    /// Across and up in the view, in metres.
    fn flat(&self, [x, y, z]: [f64; 3]) -> [f64; 2] {
        if self.above {
            [x, y]
        } else {
            [x * self.across.cos() + y * self.across.sin(), z]
        }
    }

    fn screen(&self, p: [f64; 3]) -> Pos2 {
        let [a, b] = self.flat(p);
        self.origin + Vec2::new(a as f32, -(b as f32)) * self.scale
    }

    /// Where the tool is to go, for the mouse at `at`: what the view does not
    /// show stays as in `from`.
    fn aim(&self, at: Pos2, from: [f64; 3]) -> [f64; 3] {
        let moved = (at - self.origin) / self.scale;
        let (a, b) = (f64::from(moved.x), f64::from(-moved.y));
        if self.above {
            [a, b, from[2]]
        } else {
            [a * self.across.cos(), a * self.across.sin(), b.max(0.02)]
        }
    }
}

/// The base, each joint, and the tool's tip, at joint angles `q`.
fn points(chain: &Chain, q: &[f64]) -> Vec<[f64; 3]> {
    let frames = chain.frames(q);
    let joints = frames.iter().map(|f| {
        let v = f.translation.vector;
        [v[0], v[1], v[2]]
    });
    std::iter::once([0.0; 3]).chain(joints).collect()
}

/// The arm as lines from joint to joint, with a dot on each joint that moves,
/// and a ring around the tool's tip.
fn draw(
    painter: &egui::Painter,
    view: &View,
    points: &[[f64; 3]],
    moving: &[usize],
    colour: Color32,
) {
    let at: Vec<Pos2> = points.iter().map(|p| view.screen(*p)).collect();
    painter.add(Shape::line(at.clone(), Stroke::new(4.0, colour)));
    for spot in handles(view, points, moving) {
        painter.circle_filled(spot, 5.0, colour);
    }
    if let Some(tool) = at.last() {
        painter.circle_stroke(*tool, 7.0, Stroke::new(2.0, colour));
    }
}

/// Where the handle of each joint in `moving` is, on the screen: at the
/// joint, but the first one's halfway down to the base, where it is not on
/// top of the joints above it, as a base that turns has its joint at the
/// top of its column, beside the shoulder's.
fn handles(view: &View, points: &[[f64; 3]], moving: &[usize]) -> Vec<Pos2> {
    let base = view.screen(points[0]);
    let spot = |(n, i): (usize, &usize)| {
        let at = view.screen(points[i + 1]);
        match n {
            0 => base + (at - base) * 0.5,
            _ => at,
        }
    };
    moving.iter().enumerate().map(spot).collect()
}

/// A pose's name as the robot file's key: letters, digits, - and _, with
/// spaces as _. Or why it cannot be one.
fn pose_key(name: &str) -> Result<String, &'static str> {
    let key = name.trim().replace(' ', "_");
    let fits = |c: char| c.is_ascii_alphanumeric() || c == '_' || c == '-';
    if key.is_empty() {
        Err("Type a name first")
    } else if key == robo_msgs::HOME_POSE {
        Err("Home is the pose that the arm starts in: choose another name")
    } else if key.len() > Words::MAX || !key.chars().all(fits) {
        Err("Use only letters, digits, - and _")
    } else {
        Ok(key)
    }
}

/// The table of the robot file that the arm is in: an arm robot's, or the
/// arm that a wheeled or walking robot carries.
pub(crate) fn arm_table(kind: &RobotKind) -> Option<&'static str> {
    match kind {
        RobotKind::Arm(_) => Some("type.arm"),
        RobotKind::Mobile(m) if m.arm.is_some() => Some("type.mobile.arm"),
        RobotKind::Legged(l) if l.arm.is_some() => Some("type.legged.arm"),
        _ => None,
    }
}

/// The text of a robot file with the pose `name`, at joint angles `q`, in
/// the `poses` of the arm in `table`.
fn with_pose(text: &str, table: &str, name: &str, q: &[f64]) -> anyhow::Result<String> {
    let angles: Vec<String> = q.iter().map(|v| angle_text(*v)).collect();
    let value = format!("[{}]", angles.join(", "));
    RobotConfig::change(text, &format!("{table}.poses"), name, &value)
}

/// The text of a robot file with the pose `name`, at joint angles `q`, in
/// the `poses` of arm `j` of the `[[table.more_arms]]`, `table` being such
/// as "type.legged": in that arm's `[table.more_arms.poses]`, which is added
/// at the end of the arm's tables if it has none.
fn with_more_pose(
    text: &str,
    table: &str,
    j: usize,
    name: &str,
    q: &[f64],
) -> anyhow::Result<String> {
    let angles: Vec<String> = q.iter().map(|v| angle_text(*v)).collect();
    let line = format!("{name} = [{}]", angles.join(", "));
    let mut lines: Vec<String> = text.lines().map(str::to_owned).collect();
    let heads = heads_of(&lines);
    let own = format!("[[{table}.more_arms]]");
    let poses = format!("[{table}.more_arms.poses]");
    let sub = format!("[{table}.more_arms.");
    let subs = format!("[[{table}.more_arms.");
    let head = |i: usize| split_note(&lines[i]).0.trim().to_owned();
    let mut starts = heads.iter().copied().filter(|&h| head(h) == own);
    let Some(start) = starts.nth(j) else {
        anyhow::bail!("the robot file has no arm {} in more_arms", j + 1);
    };
    // The tables under the arm's own, which follow it.
    let later = heads.iter().copied().filter(|&h| h > start);
    let tables: Vec<usize> = later
        .take_while(|&h| head(h).starts_with(&sub) || head(h).starts_with(&subs))
        .collect();
    let end = heads.iter().find(|&&h| h > start && !tables.contains(&h));
    let end = end.copied().unwrap_or(lines.len());
    let first = tables.first().copied().unwrap_or(end);
    let inline = (start + 1..first).any(|i| sets(&lines[i], "poses"));
    anyhow::ensure!(
        !inline,
        "the arm's poses are on one line in the robot file: write them as a table, \
         [{table}.more_arms.poses], to save one here"
    );
    let listed = tables.iter().copied().find(|&h| head(h) == poses);
    match listed {
        Some(h) => {
            let stop = heads.iter().find(|&&k| k > h).copied();
            let stop = stop.unwrap_or(lines.len());
            // The pose, if it is there: up to where its brackets close.
            let (mut i, mut found) = (h + 1, None);
            while i < stop {
                let next = span_of(&lines, i);
                if found.is_none() && sets(&lines[i], name) {
                    found = Some(i..next);
                }
                i = next;
            }
            match found {
                Some(old) => {
                    lines[old.start] = line;
                    lines.drain(old.start + 1..old.end);
                }
                None => lines.insert(h + 1, line),
            }
        }
        None => {
            // After the arm's last line that is not empty.
            let mut at = end;
            while at > start + 1 && lines[at - 1].trim().is_empty() {
                at -= 1;
            }
            lines.insert(at, line);
            lines.insert(at, poses);
            lines.insert(at, String::new());
        }
    }
    let text = lines.join("\n") + "\n";
    RobotConfig::parse(&text)?;
    Ok(text)
}

/// Which of `lines` start a table: not those inside a value that spans
/// lines.
fn heads_of(lines: &[String]) -> Vec<usize> {
    let (mut out, mut open) = (Vec::new(), 0);
    for (i, line) in lines.iter().enumerate() {
        if open > 0 {
            open += depth(line);
        } else if split_note(line).0.trim().starts_with('[') {
            out.push(i);
        } else {
            open = depth(line);
        }
    }
    out
}

/// Where the value that starts on line `i` ends: after the line where its
/// brackets close.
fn span_of(lines: &[String], i: usize) -> usize {
    let mut open = depth(&lines[i]);
    let mut next = i + 1;
    while open > 0 && next < lines.len() {
        open += depth(&lines[next]);
        next += 1;
    }
    next
}

/// Whether a line of a robot file sets `key`.
fn sets(line: &str, key: &str) -> bool {
    let code = split_note(line).0;
    code.split_once('=').is_some_and(|(k, _)| k.trim() == key)
}

/// An angle as the robot file has it: 4 decimals at most, and never -0.
fn angle_text(v: f64) -> String {
    let v = (v * 1e4).round() / 1e4;
    let v = if v == 0.0 { 0.0 } else { v };
    format!("{v:?}")
}

/// Writes the pose into the robot's file, and gives it to the robot that
/// runs now, simulated or real: it knows the pose at once, with no new
/// start. True if it took the pose. Another robot whose file is shared gets
/// a copy of its own first.
pub(crate) fn save_pose(session: &mut Session, options: &Options, name: &str, q: &[f64]) -> bool {
    save_pose_of(session, options, 0, name, q)
}

/// The same for the robot's arm number `arm`: 0 for its first, or one of
/// its `more_arms`, whose own table in the file gets the pose.
pub(crate) fn save_pose_of(
    session: &mut Session,
    options: &Options,
    arm: usize,
    name: &str,
    q: &[f64],
) -> bool {
    let table = match arm {
        0 => arm_table(&session.cfg.kind),
        _ => crate::properties::carrier(&session.cfg),
    };
    let Some(table) = table else {
        return false;
    };
    let write = |session: &mut Session| -> anyhow::Result<()> {
        let robot = crate::crew::own_file(session, options)?;
        let text = std::fs::read_to_string(&robot)?;
        let new = match arm {
            0 => with_pose(&text, table, name, q)?,
            _ => with_more_pose(&text, table, arm - 1, name, q)?,
        };
        write_atomic(&robot, new)?;
        Ok(())
    };
    let earlier = session.notice.take();
    let written = write(session);
    // That the robot got a file of its own, if it did.
    let copied = session.notice.take();
    session.notice = copied.clone().or(earlier);
    if let Err(e) = written {
        session.error = Some(format!("The pose was not saved: {e:#}"));
        return false;
    }
    let saved = format!("The pose '{name}' is saved in the robot's file");
    if let Err(why) = session.add_pose_of(arm, name, q) {
        let later = "the robot can go to it once the simulation starts again";
        session.error = Some(format!("{saved}, but {later}: {why}"));
        return false;
    }
    let ready = format!("{saved}: the robot can go to it now.");
    session.notice = Some(match copied {
        Some(copied) => format!("{copied} {ready}"),
        None => ready,
    });
    true
}

/// Where the tool's tip is at joint angles `q`, and how it is turned.
pub(crate) fn pose(chain: &Chain, q: &[f64]) -> Pose {
    let tool = chain.tool(q);
    let at = tool.translation.vector;
    let turn = tool.rotation.coords;
    Pose {
        position: [at[0], at[1], at[2]],
        orientation: [turn[0], turn[1], turn[2], turn[3]],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cancel_forgets_what_waits_for_move() {
        let mut state = ArmWindow {
            held: true,
            angles: Some(vec![0.1, 0.2]),
            target: Some([0.3, 0.0, 0.2]),
            ..ArmWindow::default()
        };
        state.forget();
        assert!(!state.held && state.angles.is_none() && state.target.is_none());
    }

    #[test]
    fn a_pose_is_written_into_the_arms_table() -> anyhow::Result<()> {
        assert_eq!(pose_key(" look down "), Ok("look_down".to_owned()));
        assert!(pose_key("home").is_err() && pose_key("").is_err());
        assert!(pose_key("up?").is_err());
        assert_eq!(angle_text(-0.000_01), "0.0");
        assert_eq!(angle_text(1.234_567), "1.2346");
        let arm6 = include_str!("../../../robots/arm6.toml");
        let cfg = RobotConfig::parse(arm6)?;
        let table = arm_table(&cfg.kind).expect("an arm");
        assert_eq!(table, "type.arm");
        let home = cfg.arm().expect("an arm").home.clone();
        let mut up = home.clone();
        up[1] -= 0.5;
        let text = with_pose(arm6, table, "up", &up)?;
        let again = with_pose(&text, table, "down", &home)?;
        let cfg = RobotConfig::parse(&again)?;
        let arm = cfg.arm().expect("an arm");
        assert_eq!(arm.pose("down"), Some(home.as_slice()));
        let saved = arm.pose("up").expect("saved");
        assert!(saved.iter().zip(&up).all(|(a, b)| (a - b).abs() < 1e-3));
        // Saved again, a pose takes the place of the old one.
        let moved = with_pose(&again, table, "up", &home)?;
        let cfg = RobotConfig::parse(&moved)?;
        assert_eq!(cfg.arm().and_then(|a| a.pose("up")), Some(home.as_slice()));
        let amr = include_str!("../../../robots/amr.toml");
        assert_eq!(arm_table(&RobotConfig::parse(amr)?.kind), None);
        Ok(())
    }

    #[test]
    fn a_pose_is_written_into_another_arms_table() -> anyhow::Result<()> {
        let amr = include_str!("../../../robots/amr_arm.toml");
        let arm = |name: &str| {
            format!(
                "\n[[type.mobile.more_arms]]\nname = \"{name}\"\nurdf = \"arm6.urdf\"\n\
                 tool_link = \"tool0\"\nhome = [0, 0, 0, 0, 0, 0]\nspeed = 0.5\n"
            )
        };
        let text = format!("{amr}{}{}", arm("left"), arm("back"));
        let table = "type.mobile";
        let up = [0.0, -0.5, 1.0, 0.0, 1.0, 0.0];
        let down = [0.0, 0.5, 1.0, 0.0, 1.0, 0.0];
        // The second of the other arms first: into its own table.
        let text = with_more_pose(&text, table, 1, "up", &up)?;
        let text = with_more_pose(&text, table, 0, "up", &down)?;
        let text = with_more_pose(&text, table, 0, "down", &down)?;
        // Saved again, a pose takes the place of the old one.
        let text = with_more_pose(&text, table, 0, "up", &up)?;
        let cfg = RobotConfig::parse(&text)?;
        let (left, back) = (&cfg.more_arms()[0], &cfg.more_arms()[1]);
        assert_eq!(left.pose("up"), Some(up.as_slice()));
        assert_eq!(left.pose("down"), Some(down.as_slice()));
        assert_eq!(back.pose("up"), Some(up.as_slice()));
        assert_eq!(back.poses.len(), 1);
        // The first arm gets none of them.
        assert!(cfg.arm().expect("an arm").poses.is_empty());
        assert!(with_more_pose(&text, table, 2, "up", &up).is_err());
        Ok(())
    }
}
