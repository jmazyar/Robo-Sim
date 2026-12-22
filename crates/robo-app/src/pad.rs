//! Arrows on the screen that drive the robot while they are held, as the
//! arrow keys do. They drive a real robot too, within its speed limits.

use crate::Show;
use crate::editor::Editor;
use crate::panel::STATUS_HEIGHT;
use crate::session::Session;
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::{Align2, Color32, Pos2, Sense, Shape, Stroke, Vec2};
use robo_msgs::{Drive, RobotKind, Twist};
use std::f32::consts::PI;

/// How fast a robot may go ahead, turn, go sideways, and climb, in m/s and
/// rad/s. Sideways and climbing are 0 for robots that cannot.
pub struct Limits {
    pub ahead: f64,
    pub turn: f64,
    pub aside: f64,
    pub climb: f64,
}

/// None for arms, which do not drive.
pub fn limits(kind: &RobotKind) -> Option<Limits> {
    let limits = match kind {
        RobotKind::Mobile(m) => {
            let omni = m.drive == Drive::Omni;
            Limits {
                ahead: m.max_speed,
                turn: m.max_turn,
                aside: if omni { m.max_speed } else { 0.0 },
                climb: 0.0,
            }
        }
        RobotKind::Legged(l) => Limits {
            ahead: l.max_speed,
            turn: l.max_turn,
            aside: l.max_sideways,
            climb: 0.0,
        },
        RobotKind::Drone(d) => Limits {
            ahead: d.max_speed,
            turn: 1.0,
            aside: d.max_speed,
            climb: d.max_climb,
        },
        RobotKind::Arm(_) => return None,
    };
    Some(limits)
}

const ABOUT: &str = "Hold an arrow to drive. The same keys: arrows or W A S D, Q and E \
                     sideways. Space stops.";
const NO_SIDEWAYS: &str = "This robot's file says that it does not walk sideways: its \
                           sideways speed is 0. Many legged robots can. Set Sideways speed in \
                           Robot properties, and the arrows for it appear here.";

/// What the pad remembers between frames.
pub struct Pad {
    /// The part of the speed limits to drive at.
    speed: f64,
    driving: bool,
}

impl Default for Pad {
    fn default() -> Self {
        Self {
            speed: 0.5,
            driving: false,
        }
    }
}

/// Which way the held arrows drive: ahead, left, turning left, and up, each
/// from -1 to 1.
#[derive(Default)]
struct Held {
    ahead: f64,
    left: f64,
    turn: f64,
    up: f64,
    stop: bool,
}

/// The shapes drawn on the buttons.
#[derive(Clone, Copy)]
enum Mark {
    Arrow(f32),
    Turn(bool),
    Stop,
    Text(&'static str),
}

pub fn pad(
    mut contexts: EguiContexts,
    mut session: ResMut<Session>,
    mut show: ResMut<Show>,
    editor: Res<Editor>,
    mut pad: Local<Pad>,
) -> Result {
    let limits = limits(&session.cfg.kind);
    let usable = show.pad && !editor.open && session.can_move();
    let (Some(limits), true) = (limits, usable) else {
        if pad.driving {
            session.manual(None);
            pad.driving = false;
        }
        return Ok(());
    };
    let ctx = contexts.ctx_mut()?;
    let mut held = Held::default();
    // A legged robot whose file has no sideways speed, maybe from before it
    // had one.
    let could_aside = matches!(session.cfg.kind, RobotKind::Legged(_)) && limits.aside <= 0.0;
    let mut properties = false;
    let corner = ctx.content_rect().right_bottom() - Vec2::new(12.0, STATUS_HEIGHT + 12.0);
    let mut open = true;
    egui::Window::new("Drive")
        .open(&mut open)
        .resizable(false)
        .pivot(Align2::RIGHT_BOTTOM)
        .default_pos(corner)
        .show(ctx, |ui| {
            held = buttons(ui, &limits);
            let speed = egui::Slider::new(&mut pad.speed, 0.1..=1.0).text("speed");
            ui.add(speed.show_value(false)).on_hover_text(ABOUT);
            if could_aside {
                let sideways = ui.small_button("Walk sideways…");
                properties = sideways.on_hover_text(NO_SIDEWAYS).clicked();
            }
        });
    if properties {
        show.properties = true;
    }
    show.pad = open;
    if held.stop {
        session.stop();
    }
    let moving = [held.ahead, held.left, held.turn, held.up];
    if moving.iter().any(|v| *v != 0.0) {
        let twist = Twist {
            linear: [
                pad.speed * limits.ahead * held.ahead,
                pad.speed * limits.aside * held.left,
                pad.speed * limits.climb * held.up,
            ],
            angular: [0.0, 0.0, pad.speed * limits.turn * held.turn],
        };
        session.manual(Some(twist));
        pad.driving = true;
    } else if pad.driving {
        session.manual(None);
        pad.driving = false;
    }
    Ok(())
}

/// The arrows, and which of them are held.
fn buttons(ui: &mut egui::Ui, limits: &Limits) -> Held {
    let mut held = Held::default();
    let aside = limits.aside > 0.0;
    egui::Grid::new("drive pad")
        .spacing([4.0, 4.0])
        .show(ui, |ui| {
            if button(ui, Mark::Turn(true), "Turn left") {
                held.turn = 1.0;
            }
            if button(ui, Mark::Arrow(0.0), "Ahead") {
                held.ahead = 1.0;
            }
            if button(ui, Mark::Turn(false), "Turn right") {
                held.turn = -1.0;
            }
            if limits.climb > 0.0 && button(ui, Mark::Text("Up"), "Climb") {
                held.up = 1.0;
            }
            ui.end_row();
            if !aside {
                ui.label("");
            } else if button(ui, Mark::Arrow(-PI / 2.0), "Sideways to the left") {
                held.left = 1.0;
            }
            if button(ui, Mark::Stop, "Stop") {
                held.stop = true;
            }
            if !aside {
                ui.label("");
            } else if button(ui, Mark::Arrow(PI / 2.0), "Sideways to the right") {
                held.left = -1.0;
            }
            if limits.climb > 0.0 && button(ui, Mark::Text("Down"), "Sink") {
                held.up = -1.0;
            }
            ui.end_row();
            ui.label("");
            if button(ui, Mark::Arrow(PI), "Back") {
                held.ahead = -1.0;
            }
            ui.end_row();
        });
    held
}

/// A button with `mark` on it. Returns whether it is held down.
fn button(ui: &mut egui::Ui, mark: Mark, hint: &str) -> bool {
    let (rect, response) = ui.allocate_exact_size(Vec2::splat(38.0), Sense::click_and_drag());
    let response = response.on_hover_text(hint);
    let down = response.is_pointer_button_down_on();
    let looks = ui.style().interact(&response);
    let fill = if down {
        ui.visuals().selection.bg_fill
    } else {
        looks.weak_bg_fill
    };
    let painter = ui.painter();
    painter.rect_filled(rect, looks.corner_radius, fill);
    let colour = looks.fg_stroke.color;
    let c = rect.center();
    match mark {
        Mark::Arrow(angle) => {
            let shape = Shape::convex_polygon(triangle(c, angle, 11.0), colour, Stroke::NONE);
            painter.add(shape);
        }
        Mark::Turn(left) => turn(painter, c, left, colour),
        Mark::Stop => {
            let square = egui::Rect::from_center_size(c, Vec2::splat(14.0));
            painter.rect_filled(square, 2.0, colour);
        }
        Mark::Text(text) => {
            let font = egui::FontId::proportional(13.0);
            painter.text(c, Align2::CENTER_CENTER, text, font, colour);
        }
    }
    down
}

/// A triangle around `c` that points up, turned clockwise by `angle`.
fn triangle(c: Pos2, angle: f32, size: f32) -> Vec<Pos2> {
    let corner = |a: f32| c + Vec2::angled(a + angle - PI / 2.0) * size;
    vec![corner(0.0), corner(2.0 * PI / 3.0), corner(4.0 * PI / 3.0)]
}

/// A bent arrow that turns left or right.
fn turn(painter: &egui::Painter, c: Pos2, left: bool, colour: Color32) {
    let side = if left { -1.0 } else { 1.0 };
    let radius = 10.0;
    let points: Vec<Pos2> = (0..=12)
        .map(|i| {
            let a = -PI / 2.0 + side * (0.2 + 1.2 * i as f32 / 12.0);
            c + Vec2::angled(a) * radius + Vec2::new(0.0, 3.0)
        })
        .collect();
    let end = points[points.len() - 1];
    painter.add(Shape::line(points, Stroke::new(2.5, colour)));
    // It ends going down.
    let head = triangle(end, PI, 5.0);
    painter.add(Shape::convex_polygon(head, colour, Stroke::NONE));
}
