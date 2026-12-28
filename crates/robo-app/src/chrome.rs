//! The window's own buttons and edges, in the menu bar instead of a title bar
//! of the system's. macOS keeps its own buttons, in the same row.

use crate::Show;
use bevy::ecs::system::NonSendMarker;
use bevy::math::CompassOctant;
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy::winit::WINIT_WINDOWS;
use bevy_egui::egui;
use egui::{Color32, CursorIcon, Pos2, Rect, Stroke, StrokeKind, vec2};

/// Whether the app draws the window's buttons. macOS draws its own.
pub const OWN_BUTTONS: bool = !cfg!(target_os = "macos");
/// Room at the left of the menu bar for the buttons of macOS.
pub const MAC_BUTTONS: f32 = 64.0;
/// How near the window's edge the pointer resizes it.
const EDGE: f32 = 5.0;
/// The line around the window while it is not maximized, so that it stands
/// out from what is behind it, as a system's frame would.
/// What the window should do, as asked in the menu bar.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Ask {
    Minimize,
    /// Maximize, or restore when it is maximized.
    Maximize,
    Move,
    Resize(CompassOctant),
}

#[derive(Clone, Copy)]
enum Glyph {
    Minimize,
    Maximize,
    Restore,
    Close,
}

/// The window's buttons at the right end of the menu bar. The empty part
/// before them moves the window, and a double click on it maximizes it.
/// Closing asks first if something is not saved, through `show.quit`, so this
/// returns false: nothing closes at once.
pub fn bar(ui: &mut egui::Ui, show: &mut Show) -> bool {
    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
        if OWN_BUTTONS {
            if button(ui, Glyph::Close, "Close") {
                show.quit = true;
            }
            let (glyph, tip) = if show.maximized {
                (Glyph::Restore, "Restore")
            } else {
                (Glyph::Maximize, "Maximize")
            };
            if button(ui, glyph, tip) {
                show.window = Some(Ask::Maximize);
            }
            if button(ui, Glyph::Minimize, "Minimize") {
                show.window = Some(Ask::Minimize);
            }
        }
        let rest = ui.available_rect_before_wrap();
        let sense = egui::Sense::click_and_drag();
        let empty = ui.interact(rest, ui.id().with("move window"), sense);
        if empty.double_clicked() {
            show.window = Some(Ask::Maximize);
        } else if empty.drag_started_by(egui::PointerButton::Primary) {
            show.window = Some(Ask::Move);
        }
    });
    false
}

/// One of the window's buttons. Returns whether it was clicked.
fn button(ui: &mut egui::Ui, glyph: Glyph, tip: &str) -> bool {
    let size = vec2(44.0, ui.available_height().max(22.0));
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
    let close = matches!(glyph, Glyph::Close);
    let hovered = response.hovered();
    if hovered {
        let fill = if close {
            Color32::from_rgb(196, 43, 28)
        } else {
            ui.visuals().widgets.hovered.weak_bg_fill
        };
        ui.painter()
            .rect_filled(rect, egui::CornerRadius::ZERO, fill);
    }
    let color = if close && hovered {
        Color32::WHITE
    } else {
        ui.visuals().text_color()
    };
    let stroke = Stroke::new(1.0, color);
    let painter = ui.painter();
    let c = rect.center();
    let square = |at: Pos2, half: f32| Rect::from_center_size(at, vec2(2.0, 2.0) * half);
    let sharp = egui::CornerRadius::ZERO;
    match glyph {
        Glyph::Minimize => {
            painter.line_segment([c + vec2(-5.0, 0.0), c + vec2(5.0, 0.0)], stroke);
        }
        Glyph::Maximize => {
            painter.rect_stroke(square(c, 5.0), sharp, stroke, StrokeKind::Inside);
        }
        Glyph::Restore => {
            let front = square(c + vec2(-1.5, 1.5), 4.0);
            painter.rect_stroke(front, sharp, stroke, StrokeKind::Inside);
            // The window behind it.
            let corner = c + vec2(5.5, -5.5);
            painter.line_segment([c + vec2(-2.0, -5.5), corner], stroke);
            painter.line_segment([corner, c + vec2(5.5, 2.0)], stroke);
        }
        Glyph::Close => {
            painter.line_segment([c + vec2(-5.0, -5.0), c + vec2(5.0, 5.0)], stroke);
            painter.line_segment([c + vec2(-5.0, 5.0), c + vec2(5.0, -5.0)], stroke);
        }
    }
    response.on_hover_text(tip).clicked()
}

/// The window's edges resize it, as a title bar of the system's would, and
/// a line like a dialog's border shows where they are.
pub fn edges(ctx: &egui::Context, show: &mut Show) {
    if !OWN_BUTTONS || show.maximized {
        return;
    }
    let rect = ctx.viewport_rect();
    let layer = egui::LayerId::new(egui::Order::Foreground, egui::Id::new("window border"));
    let line = ctx.global_style().visuals.window_stroke;
    ctx.layer_painter(layer)
        .rect_stroke(rect, egui::CornerRadius::ZERO, line, StrokeKind::Inside);
    let Some(at) = ctx.input(|i| i.pointer.hover_pos()) else {
        return;
    };
    let left = at.x < rect.min.x + EDGE;
    let right = at.x > rect.max.x - EDGE;
    let top = at.y < rect.min.y + EDGE;
    let bottom = at.y > rect.max.y - EDGE;
    let (side, cursor) = match (left, right, top, bottom) {
        (true, _, true, _) => (CompassOctant::NorthWest, CursorIcon::ResizeNorthWest),
        (_, true, true, _) => (CompassOctant::NorthEast, CursorIcon::ResizeNorthEast),
        (true, _, _, true) => (CompassOctant::SouthWest, CursorIcon::ResizeSouthWest),
        (_, true, _, true) => (CompassOctant::SouthEast, CursorIcon::ResizeSouthEast),
        (true, ..) => (CompassOctant::West, CursorIcon::ResizeWest),
        (_, true, ..) => (CompassOctant::East, CursorIcon::ResizeEast),
        (_, _, true, _) => (CompassOctant::North, CursorIcon::ResizeNorth),
        (.., true) => (CompassOctant::South, CursorIcon::ResizeSouth),
        _ => return,
    };
    ctx.set_cursor_icon(cursor);
    if ctx.input(|i| i.pointer.primary_pressed()) {
        show.window = Some(Ask::Resize(side));
    }
}

/// Does what the menu bar asked, and notes whether the window is maximized.
pub fn apply(
    mut windows: Query<(Entity, &mut Window), With<PrimaryWindow>>,
    mut show: ResMut<Show>,
    _main_thread: NonSendMarker,
) {
    let Ok((entity, mut window)) = windows.single_mut() else {
        return;
    };
    let maximized = WINIT_WINDOWS.with_borrow(|all| {
        let window = all.get_window(entity)?;
        Some(window.is_maximized())
    });
    if let Some(maximized) = maximized
        && maximized != show.maximized
    {
        show.maximized = maximized;
    }
    if show.window.is_none() {
        return;
    }
    match show.window.take() {
        Some(Ask::Minimize) => window.set_minimized(true),
        Some(Ask::Maximize) => window.set_maximized(!show.maximized),
        Some(Ask::Move) => window.start_drag_move(),
        Some(Ask::Resize(side)) => window.start_drag_resize(side),
        None => {}
    }
}
