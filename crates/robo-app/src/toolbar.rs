//! Buttons over the 3D view for what is otherwise done with keys or clicks
//! that are hard to find: stop, pause, one step, start again, the speed, the
//! view, sensor coverage, sending the robot and marking spots for its route.
//! Each tells its key when the pointer rests on it, and does what the key
//! does. Whether it is folded or hidden is kept for the next start.

use crate::editor::Editor;
use crate::panel::Files;
use crate::reach::Reach;
use crate::route::Route;
use crate::session::Session;
use crate::view::Orbit;
use crate::{Options, Picture, Show};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::{Color32, RichText};
use std::f32::consts::FRAC_PI_2;

/// The size of the pictures on the buttons.
const ICON: f32 = 15.0;

/// How much one click on a zoom button brings the view closer, or further.
const ZOOM_IN: f32 = 0.8;
const ZOOM_OUT: f32 = 1.25;

/// The speeds of the time, as in Simulation > Speed: the speed, its name in
/// the menu, and on the button.
const PACES: [(f64, &str, &str); 4] = [
    (0.5, "0.5x", "⏩ 0.5x"),
    (1.0, "1x", "⏩ 1x"),
    (2.0, "2x", "⏩ 2x"),
    (5.0, "5x", "⏩ 5x"),
];

const FOLD: &str = "Fold the toolbar away. STOP stays.";
const UNFOLD: &str = "Show the buttons: run, view and send the robot";
const STOP: &str = "Stops the robot at once: driving, the mission and the arm. Key: Space";
const PAUSE: &str = "Stop the time, to look closely. Key: P";
const CONTINUE: &str = "Let the time run again. Key: P";
const STEP: &str = "One small step of 0.05 seconds, while paused. Key: .";
const START_AGAIN: &str = "Back to the start: the robot where the scene puts it, and the map \
                           drawn so far is lost. It asks first. Keys: R, F5";
const SPEED: &str = "How fast the time runs";
const HOME: &str = "Show the whole scene, as at the start. Or double-click the view.";
const FOLLOW: &str = "The camera moves along with the robot. Key: F";
const ZOOM_IN_TIP: &str = "Closer. Or turn the mouse wheel.";
const ZOOM_OUT_TIP: &str = "Further away. Or turn the mouse wheel.";
const TOP: &str = "Look straight down from above. Drag the view to turn it again.";
const PLACE: &str = "Put the robot somewhere: click where it is to stand, and drag the way it \
                     is to face. Esc stops.";
const PAD: &str = "Arrows on the screen that drive it. Keys: arrows or W A S D, Q and E \
                   sideways.";
const ARM: &str = "Drag the arm's tip, or turn its joints, by hand";
const SEND: &str = "While on, a click on the floor sends the robot there, and in the \
                    simulation a drag from there sets the way it faces. Shift+click adds \
                    another stop. The right button still turns the view. Key: G, and Esc \
                    stops.";
const MARK: &str = "While on, a click on the floor adds a spot to the route, in the Route tab \
                    of the Navigation window. Drag from it to set the way the robot faces \
                    there. Esc stops.";
const COVERAGE: &str = "Show what each sensor covers: where its cameras look, how far its \
                        lasers reach. Also in View > Sensor coverage.";
const REACH: &str = "Shade where the arm's tool can reach: green pointing down, to pick from \
                     above, blue only at a slant. Set the height in Move the arm. Also in View \
                     > Arm reach.";

/// Why a button cannot be used now.
const NOT_REAL: &str = "Not for a real robot";
const NOT_EDITING: &str = "Close the scene editor first";
const NOT_PAUSED: &str = "Pause first";
const ONLY_WATCHES: &str = "It only watches the real robot, and does not drive it";
const ARM_STAYS: &str = "An arm stays where the scene puts it";
const ARM_ROUTE: &str = "An arm's route has no spots: its stops are where it stands";

/// What a button of the toolbar asks for.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Ask {
    Stop,
    Pause,
    Step,
    Restart,
    Pace(f64),
    Home,
    Follow,
    Zoom(f32),
    Top,
    Send,
    Mark,
    Place,
    Pad,
    Arm,
    Coverage,
    Reach,
}

/// What the buttons show now, and why some cannot be used.
struct Now {
    paused: bool,
    pace: f64,
    follow: bool,
    send: bool,
    /// A click on the floor adds a spot to the route.
    marking: bool,
    placing: bool,
    arm: bool,
    /// The drive pad, or the arm's window, is open.
    pad: bool,
    /// A wheeled or legged robot that carries an arm: whether the arm's
    /// window is open. None for other robots.
    carried: Option<bool>,
    coverage: bool,
    /// For a robot with an arm: whether its reach is shown, and the tip.
    reach: Option<bool>,
    reach_tip: &'static str,
    /// Why the time cannot be changed: a real robot, or the scene editor.
    time: Option<&'static str>,
    step: Option<&'static str>,
    /// Why the robot cannot be sent, or driven by hand.
    send_not: Option<&'static str>,
    place_not: Option<&'static str>,
    mark_not: Option<&'static str>,
}

impl Now {
    fn of(session: &Session, show: &Show, options: &Options, marking: bool, editing: bool) -> Self {
        let real = session.is_real().then_some(NOT_REAL);
        let editor = editing.then_some(NOT_EDITING);
        let time = real.or(editor);
        let arm = session.is_arm();
        let watching = (!session.can_move()).then_some(ONLY_WATCHES);
        Self {
            paused: session.paused,
            pace: session.pace,
            follow: show.follow,
            send: show.click_to_send,
            marking,
            placing: options.place_robot,
            arm,
            pad: if arm { show.arm } else { show.pad },
            carried: session.cfg.carried_arm().map(|_| show.arm),
            coverage: show.coverage,
            reach: session.has_arm().then_some(show.reach),
            reach_tip: REACH,
            time,
            step: time.or((!session.paused).then_some(NOT_PAUSED)),
            send_not: editor.or(watching),
            place_not: time.or(arm.then_some(ARM_STAYS)),
            mark_not: editor.or(arm.then_some(ARM_ROUTE)),
        }
    }
}

/// The toolbar, at the top of the 3D view in its middle, wherever the view
/// is docked. Hidden with the view, and from View > Toolbar. It folds away
/// to one button, with STOP beside it. Not in pictures for the README.
#[allow(clippy::too_many_arguments)]
pub fn toolbar(
    mut contexts: EguiContexts,
    mut session: ResMut<Session>,
    mut show: ResMut<Show>,
    mut options: ResMut<Options>,
    editor: Res<Editor>,
    mut orbit: Single<&mut Orbit, With<Camera3d>>,
    (mut files, picture, mut started): (ResMut<Files>, Option<Res<Picture>>, Local<bool>),
    mut route: ResMut<Route>,
    reach: Res<Reach>,
) -> Result {
    if picture.is_some() {
        return Ok(());
    }
    remember_hidden(&mut show, &mut files, &mut started);
    if !show.toolbar {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let Some(view) = crate::dock::view_rect(ctx) else {
        return Ok(());
    };
    let mut now = Now::of(&session, &show, &options, route.marking, editor.open);
    if show.reach && reach.working() {
        now.reach_tip = crate::reach::WORKING;
    }
    let mut folded = files.1.toolbar_folded;
    let mut asked = None;
    egui::Area::new("toolbar".into())
        .pivot(egui::Align2::CENTER_TOP)
        .fixed_pos(view.center_top() + egui::vec2(0.0, 8.0))
        .constrain_to(view)
        .show(ctx, |ui| {
            // Half see-through, so that it hides little of the scene.
            let fill = ui.visuals().window_fill().gamma_multiply(0.8);
            let frame = egui::Frame::popup(ui.style())
                .fill(fill)
                .inner_margin(egui::Margin::same(4));
            frame.show(ui, |ui| {
                ui.set_max_width((view.width() - 24.0).max(60.0));
                asked = buttons(ui, &now, &mut folded);
                if !folded {
                    crate::crew::chooser(ui, &mut session, "toolbar robot");
                }
            });
        });
    if folded != files.1.toolbar_folded {
        files.1.toolbar_folded = folded;
        files.0.save_settings(&files.1);
    }
    if let Some(ask) = asked {
        apply(
            ask,
            &mut session,
            &mut show,
            &mut options.reborrow(),
            &mut orbit,
            &mut route,
        );
        ctx.request_repaint();
    }
    Ok(())
}

/// Shows or hides the toolbar as it was last time, at the start, and then
/// keeps whether View > Toolbar shows it, when that changes.
fn remember_hidden(show: &mut Show, files: &mut Files, started: &mut bool) {
    if !*started {
        *started = true;
        show.toolbar = !files.1.toolbar_hidden;
    } else if show.toolbar == files.1.toolbar_hidden {
        files.1.toolbar_hidden = !show.toolbar;
        files.0.save_settings(&files.1);
    }
}

/// Does what a button asked for, as its key or menu entry does. The options
/// count as changed only when it writes them.
fn apply(
    ask: Ask,
    session: &mut Session,
    show: &mut Show,
    options: &mut Mut<'_, Options>,
    orbit: &mut Orbit,
    route: &mut Route,
) {
    match ask {
        Ask::Stop => session.stop(),
        Ask::Pause => session.paused = !session.paused,
        Ask::Step => session.step(),
        // It asks first, in `ask`, as R and F5 do.
        Ask::Restart => show.restart = true,
        Ask::Pace(pace) => session.pace = pace,
        Ask::Home => *orbit = crate::view::home(session),
        Ask::Follow => show.follow = !show.follow,
        Ask::Zoom(by) => orbit.distance = zoomed(orbit.distance, by),
        // As high as the mouse can turn it.
        Ask::Top => orbit.pitch = FRAC_PI_2 - 0.01,
        Ask::Send => {
            show.click_to_send = !show.click_to_send;
            route.marking &= !show.click_to_send;
        }
        // The Route tab shows the spots as they are added.
        Ask::Mark => {
            route.marking = !route.marking;
            if route.marking {
                show.click_to_send = false;
                options.place_robot = false;
                show.navigation = true;
            }
        }
        Ask::Place => {
            options.place_robot = !options.place_robot;
            route.marking &= !options.place_robot;
        }
        Ask::Pad => show.pad = !show.pad,
        Ask::Arm => show.arm = !show.arm,
        Ask::Coverage => show.coverage = !show.coverage,
        Ask::Reach => show.reach = !show.reach,
    }
}

/// The camera's distance after a zoom, within the wheel's limits.
fn zoomed(distance: f32, by: f32) -> f32 {
    (distance * by).clamp(0.15, 80.0)
}

/// The speed on the button.
fn pace_text(pace: f64) -> &'static str {
    let chosen = PACES.iter().find(|(p, _, _)| *p == pace);
    chosen.map_or("⏩", |(_, _, text)| *text)
}

/// A button with a picture.
fn icon(text: &str) -> egui::Button<'static> {
    egui::Button::new(RichText::new(text).size(ICON))
}

/// A button that stays down while `on`.
fn toggle(on: bool, text: &str) -> egui::Button<'static> {
    egui::Button::selectable(on, RichText::new(text).size(ICON))
}

/// Adds the button with its tip. While `why_not` says why it cannot be used,
/// it is greyed out and tells why. Returns whether it was clicked.
fn add(ui: &mut egui::Ui, button: egui::Button<'_>, tip: &str, why_not: Option<&str>) -> bool {
    let added = ui.add_enabled(why_not.is_none(), button);
    let added = added.on_hover_text(tip);
    match why_not {
        Some(why) => added.on_disabled_hover_text(why).clicked(),
        None => added.clicked(),
    }
}

/// The buttons, in groups: stop and the time, the view, and the robot.
/// Returns what was asked for.
fn buttons(ui: &mut egui::Ui, now: &Now, folded: &mut bool) -> Option<Ask> {
    let mut asked = None;
    ui.horizontal_wrapped(|ui| {
        let glyph = if *folded { "☰" } else { "«" };
        let tip = if *folded { UNFOLD } else { FOLD };
        if ui.add(icon(glyph)).on_hover_text(tip).clicked() {
            *folded = !*folded;
        }
        let text = RichText::new("⏹ STOP").strong().color(Color32::WHITE);
        let red = Color32::from_rgb(190, 40, 40);
        let stop = egui::Button::new(text).fill(red);
        if ui.add(stop).on_hover_text(STOP).clicked() {
            asked = Some(Ask::Stop);
        }
        if *folded {
            return;
        }
        ui.separator();
        let (glyph, tip) = if now.paused {
            ("▶", CONTINUE)
        } else {
            ("⏸", PAUSE)
        };
        if add(ui, icon(glyph), tip, now.time) {
            asked = Some(Ask::Pause);
        }
        if add(ui, icon("⏭"), STEP, now.step) {
            asked = Some(Ask::Step);
        }
        if add(ui, icon("⟲"), START_AGAIN, now.time) {
            asked = Some(Ask::Restart);
        }
        let speed = ui.add_enabled_ui(now.time.is_none(), |ui| {
            ui.menu_button(pace_text(now.pace), |ui| {
                for (pace, name, _) in PACES {
                    if ui.selectable_label(now.pace == pace, name).clicked() {
                        asked = Some(Ask::Pace(pace));
                        ui.close();
                    }
                }
            })
            .response
            .on_hover_text(SPEED)
        });
        let why = now.time.unwrap_or_default();
        // The menu's button is the one greyed out, so it tells why.
        speed.inner.on_disabled_hover_text(why);
        ui.separator();
        if add(ui, icon("🏠"), HOME, None) {
            asked = Some(Ask::Home);
        }
        if add(ui, toggle(now.follow, "🎯"), FOLLOW, None) {
            asked = Some(Ask::Follow);
        }
        if add(ui, icon("➕"), ZOOM_IN_TIP, None) {
            asked = Some(Ask::Zoom(ZOOM_IN));
        }
        if add(ui, icon("➖"), ZOOM_OUT_TIP, None) {
            asked = Some(Ask::Zoom(ZOOM_OUT));
        }
        if add(ui, icon("⬇"), TOP, None) {
            asked = Some(Ask::Top);
        }
        let coverage = toggle(now.coverage, "📡 Sensor coverage");
        if add(ui, coverage, COVERAGE, None) {
            asked = Some(Ask::Coverage);
        }
        if let Some(on) = now.reach
            && add(ui, toggle(on, "💪 Reach"), now.reach_tip, None)
        {
            asked = Some(Ask::Reach);
        }
        ui.separator();
        let send = toggle(now.send, "⌖ Click to send");
        let send = ui.add_enabled(now.send_not.is_none(), send);
        let send = send.on_hover_text(SEND);
        let why = now.send_not.unwrap_or_default();
        if send.on_disabled_hover_text(why).clicked() {
            asked = Some(Ask::Send);
        }
        if add(ui, toggle(now.marking, "📌 Mark spots"), MARK, now.mark_not) {
            asked = Some(Ask::Mark);
        }
        if add(ui, toggle(now.placing, "📍"), PLACE, now.place_not) {
            asked = Some(Ask::Place);
        }
        if now.arm {
            if add(ui, toggle(now.pad, "✋"), ARM, None) {
                asked = Some(Ask::Arm);
            }
        } else if add(ui, toggle(now.pad, "🕹"), PAD, now.send_not) {
            asked = Some(Ask::Pad);
        }
        // A robot that carries an arm has both.
        if let Some(open) = now.carried
            && add(ui, toggle(open, "✋"), ARM, None)
        {
            asked = Some(Ask::Arm);
        }
    });
    asked
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zooming_stays_within_the_wheels_limits() {
        assert!(zoomed(10.0, ZOOM_IN) < 10.0);
        assert!(zoomed(10.0, ZOOM_OUT) > 10.0);
        assert_eq!(zoomed(0.16, ZOOM_IN), 0.15);
        assert_eq!(zoomed(79.0, ZOOM_OUT), 80.0);
        // In and out again comes back to where it was.
        let back = zoomed(zoomed(10.0, ZOOM_IN), ZOOM_OUT);
        assert!((back - 10.0).abs() < 1e-4);
    }

    #[test]
    fn the_speed_button_shows_the_speed() {
        assert_eq!(pace_text(1.0), "⏩ 1x");
        assert_eq!(pace_text(5.0), "⏩ 5x");
        // A speed set elsewhere, such as by a program.
        assert_eq!(pace_text(3.0), "⏩");
        for (pace, name, text) in PACES {
            assert!(text.ends_with(name), "{pace}");
        }
    }
}
