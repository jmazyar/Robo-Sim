//! The "Add a 3D model" wizard: choose the file, check its size and which
//! way is up, and place it in the scene.

use super::Editor;
use super::fields::number;
use super::models::{CAD, EXPORT, ON_ITS_SIDE, READ, UNITS, UNITS_HINT};
use super::models::{extension, guess_scale, import};
use crate::browse::{self, Browser};
use crate::panel::{Files, MENU_HEIGHT, PANEL_WIDTH};
use crate::session::Session;
use crate::theme::red;
use bevy::prelude::Vec2;
use bevy_egui::egui;
use egui::{Align2, FontId, Pos2, Rect, RichText, Sense, Stroke, StrokeKind};
use robo_msgs::RobotKind;
use robo_sim::Scene;
use robo_sim::scene::{MeshItem, Surface};
use std::path::{Path, PathBuf};

const PAGES: [&str; 3] = ["Choose the file", "Check it", "Place it"];

const CHOOSE: &str = "Choose the model's file: STL, OBJ or DAE";
const CHOOSE_FIRST: &str = "Choose a file first.";
const NOT_READ: &str = "The file could not be read: see above.";
const Z_UP: &str = "As in STL files and most CAD programs";
const Y_UP: &str = "As in many OBJ and DAE files, and some CAD programs, such as SolidWorks";
const UP: &str = "Which way is up in the file. If it lies on its side, choose the other.";
const DROP: &str = "You can also drop a file on the window, at any time.";
const PLACE: &str = "It stands on the floor, with its middle at this place. You can move and \
                     turn it afterwards in the scene editor.";

/// A box around a model, as its file has it: its lowest and highest corner.
type Bounds = ([f32; 3], [f32; 3]);

#[derive(Default)]
pub struct Wizard {
    /// The page shown, from 0.
    page: usize,
    /// Made when the wizard is first shown, with the data folder.
    browser: Option<Browser>,
    /// The file to add, once chosen.
    file: Option<PathBuf>,
    /// Its units, as metres per unit of its file.
    scale: f32,
    /// The units are still to be guessed from its size.
    guess: bool,
    y_up: bool,
    /// Why the file could not be read, with which way was up.
    failed: Option<(PathBuf, bool, String)>,
    /// It goes to `at`, not to the middle of the view.
    elsewhere: bool,
    at: [f32; 2],
    /// Why Finish did not add it.
    error: Option<String>,
}

impl Wizard {
    /// Takes this file to add, and goes on to check it.
    fn take_file(&mut self, file: PathBuf) {
        if self.file.as_ref() != Some(&file) {
            self.scale = 1.0;
            self.guess = true;
            self.y_up = false;
            self.failed = None;
            self.error = None;
            self.file = Some(file);
        }
        self.page = 1;
    }

    /// A file dropped on the window: it shows in the browser too.
    pub fn dropped(&mut self, file: PathBuf) {
        if let Some(browser) = &mut self.browser {
            browser.select(&file);
        }
        self.take_file(file);
    }
}

/// Closes the wizard, and remembers the folder it showed.
pub fn close(editor: &mut Editor) {
    let browser = editor.wizard.take().and_then(|w| w.browser);
    if let Some(browser) = browser {
        editor.last_folder = Some(browser.folder().to_owned());
    }
}

/// Draws the wizard while it is open. Finish adds the model to `scene`, at
/// `at` unless another place was given.
pub fn show(
    ctx: &egui::Context,
    editor: &mut Editor,
    scene: &mut Scene,
    files: &mut Files,
    session: &Session,
    at: Vec2,
) {
    let Some(mut w) = editor.wizard.take() else {
        return;
    };
    let data = files.0.folder().to_owned();
    if w.browser.is_none() {
        let last = editor.last_folder.clone();
        let from = browse::start(last.as_deref(), &files.1.recent_folders, &data);
        let kinds: Vec<&str> = READ.iter().chain(CAD.iter()).copied().collect();
        let mut browser = Browser::new(CHOOSE, &kinds, from, &data);
        if let Some(file) = &w.file {
            browser.select(file);
        }
        w.browser = Some(browser);
    }
    let found = (w.page > 0).then(|| read(editor, &mut w));
    let ready = matches!(found, Some(Ok(_)));
    let robot = robot_size(session);
    let real = session.is_real();
    let recent = files.1.recent_folders.clone();
    let (mut open, mut cancel, mut finish) = (true, false, false);
    egui::Window::new("Add a 3D model")
        .open(&mut open)
        .resizable(false)
        .default_pos([PANEL_WIDTH + 300.0, MENU_HEIGHT + 60.0])
        .default_width(460.0)
        .show(ctx, |ui| {
            ui.set_width(460.0);
            // The pages so far. A click goes back to one.
            ui.horizontal(|ui| {
                for (i, name) in PAGES.iter().enumerate() {
                    let text = format!("{} {name}", i + 1);
                    if ui.selectable_label(w.page == i, text).clicked() && i <= w.page {
                        w.page = i;
                    }
                }
            });
            ui.separator();
            match (w.page, &found) {
                (0, _) => choose(ui, &mut w, &recent),
                (_, Some(Err(why))) => {
                    name(ui, &w);
                    ui.colored_label(red(), why);
                }
                (1, Some(Ok(bounds))) => check(ui, &mut w, *bounds, robot),
                _ => place(ui, &mut w, at),
            }
            ui.separator();
            if let Some(error) = &w.error {
                ui.colored_label(red(), error);
            }
            ui.horizontal(|ui| {
                // No reason needed: the first page has none before it.
                let back = ui.add_enabled(w.page > 0, egui::Button::new("Back"));
                if back.clicked() {
                    w.page -= 1;
                }
                match w.page {
                    0 => {
                        let chosen = (w.browser.as_ref())
                            .and_then(Browser::selected)
                            .map(Path::to_owned);
                        let next = egui::Button::new("Next: Check it");
                        let next = ui.add_enabled(chosen.is_some(), next);
                        let next = next.on_disabled_hover_text(CHOOSE_FIRST);
                        if next.clicked()
                            && let Some(file) = chosen
                        {
                            w.take_file(file);
                        }
                    }
                    1 => {
                        let next = egui::Button::new("Next: Place it");
                        let next = ui.add_enabled(ready, next);
                        if next.on_disabled_hover_text(NOT_READ).clicked() {
                            if !w.elsewhere {
                                w.at = [at.x, at.y];
                            }
                            w.page = 2;
                        }
                    }
                    _ => {
                        let button = egui::Button::new("Finish");
                        let button = ui.add_enabled(ready && !real, button);
                        let button = button.on_hover_text("Adds the model to the scene");
                        let button = if real {
                            button.on_disabled_hover_text("Disconnect the real robot first.")
                        } else {
                            button
                        };
                        finish = button.clicked();
                    }
                }
                cancel = ui.button("Cancel").clicked();
            });
        });
    if finish && let Some(file) = w.file.clone() {
        let to = if w.elsewhere {
            Vec2::new(w.at[0], w.at[1])
        } else {
            at
        };
        let models = data.join("scenes").join("models");
        match import(editor, scene, &file, &models, to, w.scale, w.y_up) {
            Ok(done) => {
                editor.message = done;
                editor.show_new = true;
                if let Some(folder) = file.parent() {
                    browse::remember(&mut files.1.recent_folders, folder.to_owned());
                    files.0.save_settings(&files.1);
                }
                cancel = true;
            }
            Err(e) => w.error = Some(format!("The model was not added: {e:#}")),
        }
    }
    editor.wizard = Some(w);
    if cancel || !open {
        close(editor);
    }
}

/// The box around the chosen file's model, with its up as chosen, or why
/// it cannot be added. Loading takes a while, so it is kept.
fn read(editor: &mut Editor, w: &mut Wizard) -> Result<Bounds, String> {
    let Some(file) = w.file.clone() else {
        return Err("Choose a file first.".into());
    };
    let ext = extension(&file);
    if CAD.contains(&ext.as_str()) {
        let kind = ext.to_uppercase();
        let how = "Save the part as STL in its CAD program, and choose that file.";
        return Err(format!("{kind} files cannot be read. {how}"));
    }
    if !READ.contains(&ext.as_str()) {
        return Err("Only STL, OBJ and DAE files can be added.".into());
    }
    if let Some((f, up, why)) = &w.failed
        && *f == file
        && *up == w.y_up
    {
        return Err(why.clone());
    }
    let key = (file.clone(), w.y_up);
    let known = editor.sizes.get(&key).copied();
    let found = match known {
        Some(known) => known,
        None => {
            let plain = MeshItem {
                file: file.clone(),
                pos: [0.0; 3],
                yaw: 0.0,
                scale: 1.0,
                surface: Surface::Plain,
                color: None,
                y_up: w.y_up,
            };
            match plain.bounds() {
                Ok(found) => {
                    editor.sizes.insert(key, found);
                    found
                }
                Err(e) => {
                    let why = format!("This file has no shape that can be read: {e:#}");
                    w.failed = Some((file, w.y_up, why.clone()));
                    return Err(why);
                }
            }
        }
    };
    if w.guess {
        w.guess = false;
        let [x, y, z] = size(found, 1.0);
        w.scale = guess_scale(x.max(y).max(z));
    }
    Ok(found)
}

/// The length, width and height of a model's box, in metres.
fn size((low, high): Bounds, scale: f32) -> [f32; 3] {
    [0, 1, 2].map(|k| (high[k] - low[k]) * scale)
}

/// How large the robot is, for a picture: its length, width and height.
fn robot_size(session: &Session) -> Option<[f32; 3]> {
    let size = match &session.cfg.kind {
        RobotKind::Mobile(m) => m.size,
        RobotKind::Legged(l) => l.size,
        RobotKind::Drone(d) => {
            let across = 2.0 * d.radius();
            [across, across, 0.2]
        }
        RobotKind::Arm(_) => return None,
    };
    Some(size.map(|v| v as f32))
}

// --------------------------------------------------------- 1: choose the file

fn choose(ui: &mut egui::Ui, w: &mut Wizard, recent: &[PathBuf]) {
    let Some(browser) = &mut w.browser else {
        return;
    };
    let picked = browser.show(ui, recent);
    egui::CollapsingHeader::new("From a CAD program").show(ui, |ui| {
        ui.label("Save the part or assembly as STL, then choose that file:");
        for (program, how) in EXPORT {
            ui.label(format!("• {program}: {how}."));
        }
        ui.weak(UNITS_HINT);
    });
    ui.weak(DROP);
    if let Some(file) = picked {
        w.take_file(file);
    }
}

/// The chosen file's name.
fn name(ui: &mut egui::Ui, w: &Wizard) {
    let file = w.file.as_deref().unwrap_or(Path::new(""));
    let name = file.file_name().unwrap_or_default().to_string_lossy();
    ui.label(RichText::new(name).strong())
        .on_hover_text(file.display().to_string());
}

// ---------------------------------------------------------------- 2: check it

fn check(ui: &mut egui::Ui, w: &mut Wizard, bounds: Bounds, robot: Option<[f32; 3]>) {
    name(ui, w);
    let [x, y, z] = size(bounds, w.scale);
    let text = format!("Its size: {x:.2} × {y:.2} × {z:.2} m (length × width × height)");
    ui.label(text);
    ui.horizontal_wrapped(|ui| {
        ui.label("Units").on_hover_text(UNITS_HINT);
        for (scale, unit) in UNITS {
            ui.radio_value(&mut w.scale, scale, unit);
        }
    });
    ui.weak(UNITS_HINT);
    ui.horizontal_wrapped(|ui| {
        ui.label("Up").on_hover_text(UP);
        ui.radio_value(&mut w.y_up, false, "z is up")
            .on_hover_text(Z_UP);
        ui.radio_value(&mut w.y_up, true, "y is up")
            .on_hover_text(Y_UP);
    });
    ui.weak(ON_ITS_SIDE);
    ui.horizontal(|ui| {
        let robot_top = robot.map(|r| [r[0], r[1]]);
        let robot_side = robot.map(|r| [r[0], r[2]]);
        picture(ui, "From above", [x, y], robot_top, false);
        picture(ui, "From the side", [x, z], robot_side, true);
    });
    if robot.is_some() {
        ui.weak("The filled box is the robot, for size.");
    }
}

/// The model's box from one side, beside the robot's, at the same scale.
fn picture(ui: &mut egui::Ui, title: &str, model: [f32; 2], robot: Option<[f32; 2]>, floor: bool) {
    let (response, painter) = ui.allocate_painter(egui::vec2(220.0, 130.0), Sense::hover());
    let rect = response.rect;
    let looks = ui.visuals();
    let (weak, text, fill) = (
        looks.weak_text_color(),
        looks.text_color(),
        looks.selection.bg_fill,
    );
    painter.rect_filled(rect, 4.0, looks.extreme_bg_color);
    let corner = rect.left_top() + egui::vec2(6.0, 4.0);
    let font = FontId::proportional(12.0);
    painter.text(corner, Align2::LEFT_TOP, title, font, weak);
    let room = Rect::from_min_max(
        rect.left_top() + egui::vec2(12.0, 24.0),
        rect.right_bottom() - egui::vec2(12.0, 10.0),
    );
    let [robot_w, robot_h] = robot.unwrap_or([0.0, 0.0]);
    let gap = if robot.is_some() {
        0.2 * model[0].max(robot_w)
    } else {
        0.0
    };
    let wide = (model[0] + gap + robot_w).max(1e-6);
    let high = model[1].max(robot_h).max(1e-6);
    let s = (room.width() / wide).min(room.height() / high);
    let base = room.bottom();
    let left = room.center().x - wide * s / 2.0;
    if floor {
        let line = [rect.left(), rect.right()].map(|x| Pos2::new(x, base));
        painter.line_segment(line, Stroke::new(1.0, weak));
    }
    let shape = |from: f32, [w, h]: [f32; 2]| {
        let (w, h) = ((w * s).max(2.0), (h * s).max(2.0));
        Rect::from_min_max(Pos2::new(from, base - h), Pos2::new(from + w, base))
    };
    let stroke = Stroke::new(1.5, text);
    painter.rect_stroke(shape(left, model), 0.0, stroke, StrokeKind::Inside);
    if let Some(robot) = robot {
        let body = shape(left + (model[0] + gap) * s, robot);
        painter.rect_filled(body, 2.0, fill);
        let label = Pos2::new(body.center().x, body.top() - 2.0);
        let font = FontId::proportional(10.0);
        painter.text(label, Align2::CENTER_BOTTOM, "robot", font, weak);
    }
}

// ---------------------------------------------------------------- 3: place it

fn place(ui: &mut egui::Ui, w: &mut Wizard, at: Vec2) {
    name(ui, w);
    ui.label("Where should it stand?").on_hover_text(PLACE);
    let (x, y) = (at.x, at.y);
    let middle = format!("In the middle of the view: x {x:.1} m, y {y:.1} m");
    ui.radio_value(&mut w.elsewhere, false, middle);
    ui.horizontal(|ui| {
        ui.radio_value(&mut w.elsewhere, true, "At");
        let [x, y] = &mut w.at;
        ui.label("x");
        let x_changing = number(ui, x, -200.0..=200.0, " m");
        ui.label("y");
        let y_changing = number(ui, y, -200.0..=200.0, " m");
        if x_changing || y_changing {
            w.elsewhere = true;
        }
    });
    ui.weak(PLACE);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_body_is_measured_in_metres_with_its_units() {
        let bounds = ([-10.0, 0.0, 0.0], [10.0, 50.0, 5.0]);
        assert_eq!(size(bounds, 0.5), [10.0, 25.0, 2.5]);
        assert_eq!(size(bounds, 1.0), [20.0, 50.0, 5.0]);
    }
}
