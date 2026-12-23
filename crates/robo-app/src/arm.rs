//! A picture of the arm, from above and from the side. Drag the tool's tip to
//! where it should go, or a joint to turn it: the arm moves when the mouse is
//! let go, a real arm too, around obstacles.

use crate::library::Angles;
use crate::panel::{Files, MENU_HEIGHT, PANEL_WIDTH};
use crate::session::Session;
use crate::{Options, Show};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::{Align2, Color32, FontId, Pos2, Rect, RichText, Sense, Shape, Stroke, Vec2};
use robo_brain::kinematics::Chain;
use robo_msgs::{Pose, RobotKind};

/// The size of each view, in points.
const VIEW: f32 = 230.0;
/// How far a joint turns, in radians, or slides, in metres, per point that
/// the mouse moves.
const TURN_PER_POINT: f64 = 0.01;
const SLIDE_PER_POINT: f64 = 0.002;

const ABOUT: &str = "Drag the tool's tip, the ring, to where it should go, or a joint, a \
                     dot, to turn it. The arm moves when you let go, around obstacles.";

/// What the mouse holds.
#[derive(Clone, Copy, PartialEq)]
enum Grab {
    Tool,
    /// A joint, by its place in `Chain::limits`.
    Joint(usize),
}

/// What the arm is to do.
enum Order {
    /// The tool goes there, pointing down.
    Tool([f64; 3]),
    /// The tool goes where these joint angles put it.
    Pose(Pose),
}

/// What the window remembers between frames.
#[derive(Default)]
pub struct ArmWindow {
    /// The arm's kinematics, and the name of the robot that they are for.
    chain: Option<(String, Chain)>,
    /// Joint angles that are being set, before the arm moves.
    angles: Option<Vec<f64>>,
    /// Where the tool's tip is being dragged to.
    target: Option<[f64; 3]>,
    grab: Option<Grab>,
    /// The way from the base, in radians, that the view from the side looks
    /// across.
    across: f64,
}

pub fn window(
    mut contexts: EguiContexts,
    mut session: ResMut<Session>,
    mut show: ResMut<Show>,
    mut options: ResMut<Options>,
    files: Res<Files>,
    mut state: Local<ArmWindow>,
) -> Result {
    let RobotKind::Arm(arm) = &session.cfg.kind else {
        return Ok(());
    };
    if !show.arm {
        return Ok(());
    }
    let name = session.cfg.name.clone();
    if state.chain.as_ref().is_none_or(|(known, _)| *known != name) {
        state.chain = Chain::of(arm).ok().map(|chain| (name, chain));
        state.angles = None;
        state.target = None;
    }
    let home = arm.home.clone();
    let ctx = contexts.ctx_mut()?;
    let Some((name, chain)) = state.chain.take() else {
        return Ok(());
    };
    let now: Vec<f64> = (chain.limits.iter().enumerate())
        .map(|(i, limit)| {
            let known = session.joints.iter().find(|(n, _)| *n == limit.name);
            known.map_or_else(|| home.get(i).copied().unwrap_or(0.0), |(_, q)| *q)
        })
        .collect();
    let moves = session.can_move();
    let unit = files.1.angles;
    let mut open = true;
    let mut order = None;
    egui::Window::new("Move the arm")
        .open(&mut open)
        .default_pos([PANEL_WIDTH + 60.0, MENU_HEIGHT + 60.0])
        .resizable(false)
        .show(ctx, |ui| {
            order = state.ui(ui, &chain, &now, &home, moves, unit);
        });
    show.arm = open;
    match order {
        Some(Order::Tool(at)) => {
            options.tool = at;
            session.go(at);
        }
        Some(Order::Pose(pose)) => session.go_pose(pose),
        None => {}
    }
    state.chain = Some((name, chain));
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
        ui.weak(ABOUT);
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
        if let Some([x, y, z]) = self.target {
            ui.label(format!("To x {x:.2}  y {y:.2}  z {z:.2} m"));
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
                let angles = self.angles.get_or_insert_with(|| now.to_vec());
                angles[k] = if slides {
                    shown
                } else {
                    unit.take(shown).to_radians()
                };
            }
            let done = response.drag_stopped() || (response.changed() && !response.dragged());
            if done && let Some(q) = self.angles.take() {
                order = Some(Order::Pose(pose(chain, &q)));
            }
        }
        let fits = home.len() == chain.limits.len();
        if ui
            .add_enabled(fits, egui::Button::new("Home"))
            .on_hover_text("Back to the pose the arm starts in")
            .clicked()
        {
            order = Some(Order::Pose(pose(chain, home)));
        }
        order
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
            let joint = (moving.iter()).position(|i| near(current[i + 1]));
            match joint {
                Some(k) if !near(tool) => {
                    self.grab = Some(Grab::Joint(k));
                    self.angles = Some(now.to_vec());
                }
                _ => {
                    self.grab = Some(Grab::Tool);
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
        if response.drag_stopped() {
            return match self.grab.take() {
                Some(Grab::Tool) => self.target.take().map(Order::Tool),
                Some(Grab::Joint(_)) => (self.angles.take()).map(|q| Order::Pose(pose(chain, &q))),
                None => None,
            };
        }
        if response.clicked()
            && let Some(at) = pointer
        {
            return Some(Order::Tool(view.aim(at, tool)));
        }
        None
    }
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
    for i in moving {
        painter.circle_filled(at[i + 1], 5.0, colour);
    }
    if let Some(tool) = at.last() {
        painter.circle_stroke(*tool, 7.0, Stroke::new(2.0, colour));
    }
}

/// Where the tool's tip is at joint angles `q`, and how it is turned.
fn pose(chain: &Chain, q: &[f64]) -> Pose {
    let tool = chain.tool(q);
    let at = tool.translation.vector;
    let turn = tool.rotation.coords;
    Pose {
        position: [at[0], at[1], at[2]],
        orientation: [turn[0], turn[1], turn[2], turn[3]],
    }
}
