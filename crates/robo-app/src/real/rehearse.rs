//! The first page on the way to driving: the mission, tested many times in
//! the simulation.

use super::{RUNS, RealWindow, check, step};
use crate::session::Session;
use crate::theme::orange;
use crate::{Options, restart};
use bevy::prelude::Mut;
use bevy_egui::egui;
use std::sync::atomic::Ordering;

/// Why a test that passed counts no more.
const CHANGED: &str = "The mission, the robot or the scene changed since the test passed: test \
                       it again.";

pub(super) fn rehearse(
    ui: &mut egui::Ui,
    this: &mut RealWindow,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
) {
    step(ui, 1, "Test the mission in the simulation", this.passed);
    if this.test_passed() && !this.passed && this.testing.is_none() {
        ui.colored_label(orange(), CHANGED);
    }
    let stops = session.mission.len();
    if stops == 0 {
        ui.label(if session.is_arm() {
            "Move the tool somewhere first, in the panel on the left."
        } else {
            "Turn on Click to send (G) and click on the floor. Shift+click adds more stops."
        });
    } else {
        let places = if stops == 1 { "stop" } else { "stops" };
        ui.label(format!(
            "The mission has {stops} {places}. The test repeats it with other starts and with sensors as bad as real ones."
        ));
    }
    if !session.is_arm() {
        ui.add_enabled_ui(this.testing.is_none(), |ui| {
            ui.checkbox(&mut this.shift, "Move loose things a little")
                .on_hover_text("Things with a mass, up to half a metre, in every run.");
            ui.checkbox(&mut this.carry, "Carry the robot elsewhere once")
                .on_hover_text(
                    "Up to 2 m away and turned, early in every run. Its odometry does not \
                     notice, so the robot is lost and has to find itself again.",
                );
        });
    }
    if let Some(testing) = &this.testing {
        let n = testing.finished.load(Ordering::Relaxed);
        let bar = egui::ProgressBar::new(n as f32 / RUNS as f32);
        ui.add(bar.text(format!("{n} of {RUNS}")));
    } else if !session.is_real() {
        ui.horizontal(|ui| {
            let ready = stops > 0 && options.edited.is_none();
            let button = egui::Button::new(format!("Test it {RUNS} times"));
            let hint = "Save the scene in the scene editor first, and give the robot a goal.";
            if ui
                .add_enabled(ready, button)
                .on_disabled_hover_text(hint)
                .clicked()
            {
                this.test(session, options);
            }
            if ui
                .add_enabled(stops > 0, egui::Button::new("Show it"))
                .on_disabled_hover_text("Give the robot a goal first.")
                .clicked()
            {
                options.replay = None;
                restart(session, options);
                session.run_mission();
            }
        });
    }
    let mut watch = None;
    match &this.tested {
        Some((suite, Ok(report))) => {
            let good = report.runs.iter().filter(|r| r.success).count();
            check(
                ui,
                Some(report.passed),
                format!("{good} of {} runs succeeded.", report.runs.len()),
            );
            if good > 0 {
                ui.weak(format!(
                    "{:.0} s on average. At most {:.0} cm beside a goal.",
                    report.average_time,
                    100.0 * report.largest_error
                ));
            }
            for run in report.runs.iter().filter(|r| !r.success).take(3) {
                ui.horizontal(|ui| {
                    if !session.is_real() && ui.small_button("Watch").clicked() {
                        watch = Some((suite.clone(), run.seed));
                    }
                    ui.label(run.problem.clone().unwrap_or_default());
                });
            }
        }
        Some((_, Err(e))) => check(ui, Some(false), format!("{e:#}")),
        None => {}
    }
    if watch.is_some() {
        options.replay = watch;
        restart(session, options);
    }
}
