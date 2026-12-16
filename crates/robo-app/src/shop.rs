//! The window with the robot library and the import of model files.

use crate::Options;
use crate::library::id;
use crate::panel::{Files, PANEL_WIDTH, use_robot};
use crate::session::Session;
use bevy::prelude::*;
use bevy::window::FileDragAndDrop;
use bevy_egui::{EguiContexts, egui};
use egui::{Color32, RichText};
use robo_models::Warnings;
use robo_models::library::{self, Entry, Kind};
use robo_msgs::{RobotKind, Support};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, TryRecvError, channel};
use std::sync::{Arc, Mutex};

type Finished = anyhow::Result<(PathBuf, Warnings)>;

struct Work {
    progress: Arc<Mutex<String>>,
    done: Mutex<Receiver<Finished>>,
}

#[derive(Resource)]
pub struct Shop {
    pub open: bool,
    catalog: Vec<Entry>,
    search: String,
    work: Option<Work>,
    /// The result of the last download or import.
    message: String,
    failed: bool,
    file: String,
    kind: Kind,
}

impl Shop {
    pub fn new(open: bool) -> anyhow::Result<Self> {
        let mut catalog = library::catalog()?;
        catalog.sort_by_key(|e| (e.robot.maker.to_lowercase(), e.robot.name.to_lowercase()));
        Ok(Self {
            open,
            catalog,
            search: String::new(),
            work: None,
            message: String::new(),
            failed: false,
            file: String::new(),
            kind: Kind::Arm,
        })
    }

    /// Runs something slow without stopping the simulation.
    fn start(&mut self, what: &str, job: impl FnOnce(&dyn Fn(&str)) -> Finished + Send + 'static) {
        let progress = Arc::new(Mutex::new(what.to_owned()));
        let (send, done) = channel();
        let write = progress.clone();
        std::thread::spawn(move || {
            let _ = send.send(job(&|text| {
                if let Ok(mut p) = write.lock() {
                    *p = text.to_owned();
                }
            }));
        });
        self.message.clear();
        self.work = Some(Work {
            progress,
            done: Mutex::new(done),
        });
    }
}

fn kind_of(kind: &RobotKind) -> &'static str {
    match kind {
        RobotKind::Arm(_) => "Arm",
        RobotKind::Legged(_) => "Walking",
        RobotKind::Mobile(_) => "Wheels",
        RobotKind::Drone(_) => "Drone",
    }
}

/// A model file that is dropped on the window can be imported.
pub fn drop_file(mut shop: ResMut<Shop>, mut dropped: MessageReader<FileDragAndDrop>) {
    for event in dropped.read() {
        if let FileDragAndDrop::DroppedFile { path_buf, .. } = event {
            shop.file = path_buf.display().to_string();
            shop.open = true;
        }
    }
}

pub fn window(
    mut contexts: EguiContexts,
    mut shop: ResMut<Shop>,
    mut files: ResMut<Files>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let finished = match &shop.work {
        Some(work) => match work.done.lock().map(|d| d.try_recv()) {
            Ok(Ok(result)) => Some(result),
            Ok(Err(TryRecvError::Empty)) => None,
            _ => Some(Err(anyhow::anyhow!("it stopped unexpectedly"))),
        },
        None => None,
    };
    if let Some(result) = finished {
        shop.work = None;
        shop.failed = result.is_err();
        match result {
            Ok((robot, warnings)) => {
                files.0.refresh();
                shop.message = warnings.join("\n");
                if !session.is_real() {
                    use_robot(robot, &mut session, &mut options, &files.0);
                    options.look = session.arm.is_none();
                }
            }
            Err(e) => shop.message = format!("{e:#}"),
        }
    }

    let mut open = shop.open;
    egui::Window::new("Robots")
        .open(&mut open)
        .default_pos([PANEL_WIDTH + 20.0, 20.0])
        .default_size([480.0, 560.0])
        .show(ctx, |ui| {
            if let Some(work) = &shop.work {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label(work.progress.lock().map_or(String::new(), |p| p.clone()));
                });
            } else if !shop.message.is_empty() {
                let color = if shop.failed {
                    Color32::from_rgb(255, 120, 110)
                } else {
                    Color32::from_rgb(255, 180, 90)
                };
                ui.colored_label(color, &shop.message);
            }
            import(ui, &mut shop, &files);
            ui.separator();
            ui.horizontal(|ui| {
                ui.label("Search");
                ui.add(
                    egui::TextEdit::singleline(&mut shop.search)
                        .hint_text("maker, name, arm, walking, wheels or drone")
                        .desired_width(f32::INFINITY),
                );
            });
            list(ui, &mut shop, &files, &mut session, &mut options);
        });
    shop.open = open;
    Ok(())
}

fn list(
    ui: &mut egui::Ui,
    shop: &mut Shop,
    files: &Files,
    session: &mut Session,
    options: &mut Options,
) {
    let robots = files.0.robots_folder();
    let words: Vec<String> = shop
        .search
        .split_whitespace()
        .map(str::to_lowercase)
        .collect();
    let (mut get, mut choose) = (None, None);
    egui::ScrollArea::vertical()
        .auto_shrink(false)
        .show(ui, |ui| {
            for entry in &shop.catalog {
                let r = &entry.robot;
                let text = format!("{} {} {}", r.maker, r.name, kind_of(&r.kind)).to_lowercase();
                if !words.iter().all(|w| text.contains(w.as_str())) {
                    continue;
                }
                ui.horizontal(|ui| {
                    ui.set_min_height(26.0);
                    let have = files.0.robots.iter().find(|f| id(f) == entry.id);
                    let free = shop.work.is_none() && !session.is_real();
                    let button = egui::Button::new(if have.is_some() { "Use" } else { "Get" })
                        .min_size(egui::vec2(52.0, 0.0));
                    if ui.add_enabled(free, button).clicked() {
                        match have {
                            Some(file) => choose = Some(file.clone()),
                            None => get = Some(entry.id),
                        }
                    }
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            ui.label(RichText::new(format!("{} {}", r.maker, r.name)).strong());
                            ui.weak(kind_of(&r.kind));
                        });
                        let (support, color) = match r.support {
                            Support::Simulated => ("Tested in simulation only", Color32::GRAY),
                            Support::Protocol => (
                                "Connection tested with the maker's simulator",
                                Color32::from_rgb(120, 180, 255),
                            ),
                            Support::Hardware => {
                                ("Tested on the real robot", Color32::from_rgb(120, 220, 140))
                            }
                        };
                        ui.label(RichText::new(support).small().color(color));
                        if !r.notes.is_empty() {
                            ui.add(egui::Label::new(RichText::new(&r.notes).small()).wrap());
                        }
                    });
                });
                ui.separator();
            }
        });
    if let Some(file) = choose {
        use_robot(file, session, options, &files.0);
        options.look = session.arm.is_none();
    }
    if let Some(id) = get {
        shop.start("Starting", move |progress| {
            let catalog = library::catalog()?;
            let entry = catalog.iter().find(|e| e.id == id);
            let entry = entry.ok_or_else(|| anyhow::anyhow!("it is not in the library"))?;
            library::install(entry, &robots, progress)
        });
    }
}

fn import(ui: &mut egui::Ui, shop: &mut Shop, files: &Files) {
    egui::CollapsingHeader::new("Import your own model")
        .default_open(!shop.file.is_empty())
        .show(ui, |ui| {
            ui.label("Drop a URDF, xacro or MJCF file on this window, or enter its path:");
            ui.add(egui::TextEdit::singleline(&mut shop.file).desired_width(f32::INFINITY));
            ui.horizontal(|ui| {
                ui.label("It is a");
                egui::ComboBox::from_id_salt("kind")
                    .selected_text(name(shop.kind))
                    .show_ui(ui, |ui| {
                        for k in [Kind::Arm, Kind::Legged, Kind::Mobile, Kind::Drone] {
                            ui.selectable_value(&mut shop.kind, k, name(k));
                        }
                    });
                let file = shop.file.trim().trim_matches('"').to_owned();
                let ready = !file.is_empty() && shop.work.is_none();
                if ui.add_enabled(ready, egui::Button::new("Import")).clicked() {
                    let (kind, robots) = (shop.kind, files.0.robots_folder());
                    shop.start("Importing", move |_| {
                        library::import(Path::new(&file), kind, &robots)
                    });
                }
            });
        });
}

fn name(kind: Kind) -> &'static str {
    match kind {
        Kind::Arm => "robot arm",
        Kind::Legged => "walking robot",
        Kind::Mobile => "robot on wheels",
        Kind::Drone => "drone",
    }
}
