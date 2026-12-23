//! Live graphs of what the robot does, and their export.

use crate::ai::Ai;
use crate::panel::{Files, PANEL_WIDTH};
use crate::session::Session;
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::{Color32, Pos2, RichText, Stroke};
use std::collections::VecDeque;
use std::fmt::Write;
use std::path::PathBuf;

/// Seconds between two values, and how long they are kept.
const EVERY: f64 = 0.1;
const KEEP: f64 = 600.0;
/// Seconds on the screen.
const SHOWN: f64 = 30.0;
const CSV: &str = "Save what was measured as a table, for a spreadsheet, in recordings in the \
                   data folder";
const ASK: &str = "The AI reads what was measured, the program and what it printed, and says \
                   what happened. You can ask it a question too.";
const PLOTTED: &str = "What the running program plots with robot.plot(name, value). A new \
                       program starts them again.";

const COLORS: [Color32; 8] = [
    Color32::from_rgb(120, 180, 255),
    Color32::from_rgb(255, 180, 90),
    Color32::from_rgb(120, 220, 140),
    Color32::from_rgb(255, 120, 110),
    Color32::from_rgb(200, 150, 255),
    Color32::from_rgb(240, 220, 110),
    Color32::from_rgb(110, 220, 220),
    Color32::from_rgb(240, 150, 200),
];

#[derive(Default)]
pub struct History {
    /// What is measured, with its unit.
    pub names: Vec<String>,
    /// Time and one value per name. NaN where there is none.
    samples: VecDeque<(f64, Vec<f64>)>,
}

impl History {
    /// Whether a sample at `time` would be kept: one is kept every [`EVERY`]
    /// seconds.
    pub fn due(&self, time: f64) -> bool {
        let last = self.samples.back().map(|(last, _)| *last);
        last.is_none_or(|last| time - last >= EVERY - 1e-6)
    }

    pub fn add(&mut self, time: f64, values: Vec<(String, f64)>) {
        if !self.due(time) {
            return;
        }
        let (names, values): (Vec<_>, Vec<_>) = values.into_iter().unzip();
        if names != self.names {
            self.samples.clear();
            self.names = names;
        }
        self.samples.push_back((time, values));
        self.forget_old(time);
    }

    /// Like [`History::add`], but a new name adds a curve and keeps the
    /// others, and values that come too soon after the last replace those.
    /// For what a program plots, a few values at a time.
    pub fn add_more(&mut self, time: f64, values: Vec<(String, f64)>) {
        if self.samples.back().is_some_and(|(last, _)| time < *last) {
            // The simulation started again.
            self.samples.clear();
        }
        let mut row = vec![f64::NAN; self.names.len()];
        for (name, value) in values {
            let known = self.names.iter().position(|n| *n == name);
            let i = match known {
                Some(i) => i,
                None => {
                    self.names.push(name);
                    row.push(f64::NAN);
                    for (_, old) in &mut self.samples {
                        old.push(f64::NAN);
                    }
                    self.names.len() - 1
                }
            };
            row[i] = value;
        }
        match self.samples.back_mut() {
            Some((last, old)) if time - *last < EVERY - 1e-6 => {
                for (old, new) in old.iter_mut().zip(row) {
                    if new.is_finite() {
                        *old = new;
                    }
                }
            }
            _ => self.samples.push_back((time, row)),
        }
        self.forget_old(time);
    }

    fn forget_old(&mut self, time: f64) {
        while self.samples.front().is_some_and(|(t, _)| time - t > KEEP) {
            self.samples.pop_front();
        }
    }
}

/// All values of some histories as one table, in the order of time, with a
/// column for each of their names.
pub(crate) fn csv(histories: &[&History]) -> String {
    let width: usize = histories.iter().map(|h| h.names.len()).sum();
    let mut out = String::from("\"time s\"");
    for name in histories.iter().flat_map(|h| &h.names) {
        let _ = write!(out, ",\"{}\"", name.replace('"', "\"\""));
    }
    out.push('\n');
    let mut rows = Vec::new();
    let mut before = 0;
    for history in histories {
        for (t, values) in &history.samples {
            let mut row = vec![f64::NAN; before];
            row.extend(values);
            row.resize(width, f64::NAN);
            rows.push((*t, row));
        }
        before += history.names.len();
    }
    rows.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (t, values) in rows {
        let _ = write!(out, "{t:.2}");
        for v in values {
            let _ = if v.is_finite() {
                write!(out, ",{v:.4}")
            } else {
                write!(out, ",")
            };
        }
        out.push('\n');
    }
    out
}

#[derive(Resource)]
pub struct Graphs {
    pub open: bool,
    message: String,
}

impl Graphs {
    pub fn new(open: bool) -> Self {
        Self {
            open,
            message: String::new(),
        }
    }
}

pub fn window(
    mut contexts: EguiContexts,
    mut graphs: ResMut<Graphs>,
    session: Res<Session>,
    files: Res<Files>,
    mut ai: ResMut<Ai>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let mut open = graphs.open;
    egui::Window::new("Graphs")
        .open(&mut open)
        .default_pos([PANEL_WIDTH + 20.0, 400.0])
        .default_size([420.0, 360.0])
        .show(ctx, |ui| {
            let history = &session.history;
            let program = &session.from_program;
            if history.samples.is_empty() && program.samples.is_empty() {
                ui.label("Nothing measured yet.");
                return;
            }
            ui.horizontal(|ui| {
                if ui.button("Save as CSV").on_hover_text(CSV).clicked() {
                    graphs.message = match save(&[history, program], &files) {
                        Ok(file) => format!("Saved {}", file.display()),
                        Err(e) => format!("{e:#}"),
                    };
                }
                let ask = ui.button("Ask the AI about this run…");
                if ask.on_hover_text(ASK).clicked() {
                    ai.ask_about_run();
                }
            });
            if !graphs.message.is_empty() {
                ui.label(&graphs.message);
            }
            egui::ScrollArea::vertical().show(ui, |ui| {
                if !history.samples.is_empty() {
                    if session.is_arm() {
                        plot(ui, history, &(0..history.names.len()).collect::<Vec<_>>());
                    } else {
                        for i in 0..history.names.len() {
                            plot(ui, history, &[i]);
                        }
                    }
                }
                if !program.samples.is_empty() {
                    ui.separator();
                    ui.label(RichText::new("From the program").strong())
                        .on_hover_text(PLOTTED);
                    for i in 0..program.names.len() {
                        plot(ui, program, &[i]);
                    }
                }
            });
        });
    graphs.open = open;
    Ok(())
}

fn save(histories: &[&History], files: &Files) -> anyhow::Result<PathBuf> {
    let folder = files.0.folder().join("recordings");
    std::fs::create_dir_all(&folder)?;
    let file = (1..)
        .map(|i| folder.join(format!("recording-{i}.csv")))
        .find(|f| !f.exists())
        .expect("numbers do not run out");
    std::fs::write(&file, csv(histories))?;
    Ok(file)
}

/// Draws some of the values over time, in one picture.
fn plot(ui: &mut egui::Ui, history: &History, which: &[usize]) {
    let end = history.samples.back().map_or(0.0, |s| s.0);
    let first = history.samples.partition_point(|(t, _)| *t < end - SHOWN);
    let shown = || history.samples.iter().skip(first);
    let (mut low, mut high) = (0.0f64, 0.0f64);
    for (_, values) in shown() {
        for v in which.iter().map(|i| values[*i]).filter(|v| v.is_finite()) {
            low = low.min(v);
            high = high.max(v);
        }
    }
    if high - low < 0.1 {
        high = low + 0.1;
    }
    ui.horizontal_wrapped(|ui| {
        for (n, i) in which.iter().enumerate() {
            let last = history.samples.back().map_or(f64::NAN, |s| s.1[*i]);
            let value = if last.is_finite() {
                format!("{}  {last:.2}", history.names[*i])
            } else {
                history.names[*i].clone()
            };
            ui.label(RichText::new(value).small().color(COLORS[n % COLORS.len()]));
        }
    });
    let tall = if which.len() > 1 { 220.0 } else { 70.0 };
    let size = egui::vec2(ui.available_width(), tall);
    let (area, _) = ui.allocate_exact_size(size, egui::Sense::hover());
    let paint = ui.painter_at(area);
    paint.rect_filled(area, 3.0, Color32::from_gray(18));
    let at = |t: f64, v: f64| {
        let x = 1.0 - (end - t) / SHOWN;
        let y = (v - low) / (high - low);
        Pos2::new(
            area.left() + x as f32 * area.width(),
            area.bottom() - 4.0 - y as f32 * (area.height() - 8.0),
        )
    };
    let zero = [at(end - SHOWN, 0.0), at(end, 0.0)];
    paint.line_segment(zero, Stroke::new(1.0, Color32::from_gray(60)));
    for (n, i) in which.iter().enumerate() {
        let stroke = Stroke::new(1.5, COLORS[n % COLORS.len()]);
        let mut line = Vec::new();
        for (t, values) in shown() {
            if values[*i].is_finite() {
                line.push(at(*t, values[*i]));
            } else {
                paint.line(std::mem::take(&mut line), stroke);
            }
        }
        paint.line(line, stroke);
    }
    for (v, align) in [
        (high, egui::Align2::LEFT_TOP),
        (low, egui::Align2::LEFT_BOTTOM),
    ] {
        let corner = align.pos_in_rect(&area.shrink(2.0));
        let font = egui::FontId::proportional(10.0);
        paint.text(corner, align, format!("{v:.1}"), font, Color32::GRAY);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_one_value_per_tenth_of_a_second() {
        let mut h = History::default();
        for i in 0..100 {
            h.add(i as f64 * 0.02, vec![("speed".into(), i as f64)]);
        }
        assert_eq!(h.samples.len(), 20);
        h.add(5.0, vec![("a, \"b\"".into(), f64::NAN), ("c".into(), 1.0)]);
        assert_eq!(
            csv(&[&h]),
            "\"time s\",\"a, \"\"b\"\"\",\"c\"\n5.00,,1.0000\n"
        );
    }

    #[test]
    fn a_program_adds_curves_and_keeps_the_others() {
        let mut p = History::default();
        p.add_more(1.0, vec![("speed".into(), 1.0)]);
        p.add_more(1.02, vec![("speed".into(), 2.0)]);
        p.add_more(1.5, vec![("left".into(), 3.0)]);
        assert_eq!(p.names, ["speed", "left"]);
        assert_eq!(p.samples.len(), 2);
        assert_eq!(p.samples[0].1[0], 2.0);
        assert!(p.samples[0].1[1].is_nan());
        let mut h = History::default();
        h.add(1.2, vec![("Speed m/s".into(), 0.5)]);
        assert_eq!(
            csv(&[&h, &p]),
            "\"time s\",\"Speed m/s\",\"speed\",\"left\"\n\
             1.00,,2.0000,\n\
             1.20,0.5000,,\n\
             1.50,,,3.0000\n"
        );
        // Started again.
        p.add_more(0.5, vec![("speed".into(), 4.0)]);
        assert_eq!(p.samples.len(), 1);
    }
}
