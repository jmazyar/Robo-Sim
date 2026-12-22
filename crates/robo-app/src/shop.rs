//! The window with the robot library, and the exchange of files with other
//! simulators.

use crate::editor::{Editor, is_model};
use crate::importer::Importer;
use crate::library::id;
use crate::panel::{Files, MENU_HEIGHT, PANEL_WIDTH, blue, green, orange, red, use_robot};
use crate::session::Session;
use crate::{Options, restart, update};
use bevy::prelude::*;
use bevy::window::FileDragAndDrop;
use bevy_egui::{EguiContexts, egui};
use egui::{Color32, RichText};
use robo_link::Description;
use robo_models::Warnings;
use robo_models::export::{Format, export};
use robo_models::import::world;
use robo_models::library::{self, Entry, Kind};
use robo_msgs::{RobotConfig, RobotKind, Support};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, TryRecvError, channel};
use std::sync::{Arc, Mutex};

pub(crate) type Finished = anyhow::Result<(Made, Warnings)>;

pub(crate) enum Made {
    Robot(PathBuf),
    Scene(PathBuf),
    /// A folder for another simulator.
    Export(PathBuf),
    /// What a ROS 2 robot told about itself.
    Told(Box<Description>),
}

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
    pub(crate) message: String,
    pub(crate) failed: bool,
    pub(crate) file: String,
    /// None for a scene.
    kind: Option<Kind>,
    /// The robot or the scene that was made last.
    pub(crate) made: Option<PathBuf>,
    /// What a ROS 2 robot told about itself, for the import wizard.
    pub(crate) told: Option<Box<Description>>,
    /// The robots got from the library whose robot file is not the library's
    /// any more. None until it is looked at.
    changed: Option<Vec<&'static str>>,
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
            kind: Some(Kind::Arm),
            made: None,
            told: None,
            changed: None,
        })
    }

    pub fn busy(&self) -> bool {
        self.work.is_some()
    }

    /// What the work in the background does now, if there is any.
    pub(crate) fn progress(&self) -> Option<String> {
        let work = self.work.as_ref()?;
        work.progress.lock().ok().map(|p| p.clone())
    }

    /// Writes the robot and the scene into a new folder in `exports/`.
    pub fn export(&mut self, options: &Options, files: &Files, format: Format) {
        let robot = options.robot.clone();
        let name = format!(
            "{}_{}_{}",
            id(&robot),
            id(&options.scene),
            format.name().to_lowercase().replace(' ', "_")
        );
        let folder = files.0.folder().join("exports");
        let to = (1..)
            .map(|i| match i {
                1 => folder.join(&name),
                i => folder.join(format!("{name}_{i}")),
            })
            .find(|f| !f.exists())
            .expect("numbers do not run out");
        let scene = options.scene();
        self.open = true;
        self.start("Exporting", move |_| {
            let warnings = export(&RobotConfig::load(&robot)?, &scene?, format, &to)?;
            Ok((Made::Export(to), warnings))
        });
    }

    /// Runs something slow without stopping the simulation.
    pub(crate) fn start(
        &mut self,
        what: &str,
        job: impl FnOnce(&dyn Fn(&str)) -> Finished + Send + 'static,
    ) {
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

const UPDATE: &str = "The library knows more about this robot now, such as its speeds or its \
                      sensors, or its robot.toml was changed here. Update writes the library's \
                      robot.toml over it: changes made to it here are lost. Its 3D model stays.";

fn kind_of(kind: &RobotKind) -> &'static str {
    match kind {
        RobotKind::Arm(_) => "Arm",
        RobotKind::Legged(_) => "Walking",
        RobotKind::Mobile(_) => "Wheels",
        RobotKind::Drone(_) => "Drone",
    }
}

/// Whether a file is a ROS map: a .yaml file that names its picture.
pub(crate) fn is_map(path: &Path) -> bool {
    path.extension().is_some_and(|e| e == "yaml" || e == "yml")
        && std::fs::read_to_string(path).is_ok_and(|t| t.contains("image:"))
}

/// Makes a scene from a ROS map, and uses it.
pub(crate) fn import_map(
    path: &Path,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
) -> anyhow::Result<()> {
    let name = path.file_stem().unwrap_or_default().to_string_lossy();
    let name = format!("Map {name}");
    let map = robo_brain::GridMap::load(path)?;
    // ROS robots usually start a map where they stand.
    crate::panel::scene_from_map(&map, &name, [0.0; 3], session, options, files)
}

const MODEL_REAL: &str = "Disconnect the real robot first, to add a 3D model to the scene.";

/// A 3D model that is dropped on the window goes into the scene, in the scene
/// editor. A robot or scene file that is dropped can be imported. A map from ROS
/// (its .yaml file) becomes a scene. The import wizard takes any other file
/// while it is open.
pub fn drop_file(
    mut shop: ResMut<Shop>,
    mut dropped: MessageReader<FileDragAndDrop>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    mut files: ResMut<Files>,
    importer: Res<Importer>,
    mut editor: ResMut<Editor>,
) {
    for event in dropped.read() {
        if let FileDragAndDrop::DroppedFile { path_buf, .. } = event {
            // A 3D model goes into the scene, in the scene editor.
            if is_model(path_buf) {
                if !editor.open && !session.is_real() {
                    editor.add_model(&mut session, &mut options);
                }
                if editor.open {
                    editor.drop_model(path_buf.clone());
                } else if session.is_real() {
                    session.error = Some(MODEL_REAL.into());
                }
                continue;
            }
            if importer.open {
                shop.file = path_buf.display().to_string();
                continue;
            }
            if is_map(path_buf) {
                if let Err(e) = import_map(path_buf, &mut session, &mut options, &mut files) {
                    session.error = Some(format!("No scene was made: {e:#}"));
                }
                continue;
            }
            shop.file = path_buf.display().to_string();
            let world = path_buf.extension().is_some_and(|e| e == "world")
                || std::fs::read_to_string(path_buf).is_ok_and(|t| t.contains("<world"));
            if world {
                shop.kind = None;
            }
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
    mut importer: ResMut<Importer>,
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
        shop.changed = None;
        shop.failed = result.is_err();
        match result {
            Ok((made, warnings)) => {
                files.0.refresh();
                shop.message = warnings.join("\n");
                shop.made = match &made {
                    Made::Robot(file) | Made::Scene(file) => Some(file.clone()),
                    _ => None,
                };
                match made {
                    Made::Robot(robot) if !session.is_real() => {
                        use_robot(robot, &mut session, &mut options, &files.0);
                        options.look = session.arm.is_none();
                    }
                    Made::Scene(scene) if !session.is_real() && options.edited.is_none() => {
                        options.scene = scene;
                        options.replay = None;
                        restart(&mut session, &options);
                    }
                    Made::Export(folder) => {
                        let name = folder.file_name().unwrap_or_default().to_string_lossy();
                        let text = format!(
                            "Exported to exports/{name}. Its README.txt says how to open it."
                        );
                        shop.message = format!("{text}\n{}", shop.message).trim().to_owned();
                        update::open_page(&folder.to_string_lossy());
                    }
                    Made::Told(told) => shop.told = Some(told),
                    _ => {}
                }
            }
            Err(e) => shop.message = format!("{e:#}"),
        }
    }

    let mut open = shop.open;
    egui::Window::new("Robots")
        .open(&mut open)
        .default_pos([PANEL_WIDTH + 20.0, MENU_HEIGHT + 60.0])
        .default_size([480.0, 560.0])
        .show(ctx, |ui| {
            if let Some(work) = &shop.work {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label(work.progress.lock().map_or(String::new(), |p| p.clone()));
                });
            } else if !shop.message.is_empty() {
                let color = if shop.failed { red() } else { orange() };
                ui.colored_label(color, &shop.message);
            }
            import(ui, &mut shop, &files, &mut importer);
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
        .map(|w| {
            let w = w.to_lowercase();
            // "arms" finds the arms as well.
            let many = w.len() > 3 && w.ends_with('s');
            w[..w.len() - usize::from(many)].to_owned()
        })
        .collect();
    let installed = |name: &str| files.0.robots.iter().find(|f| id(f) == name).cloned();
    if shop.changed.is_none() {
        let changed = (shop.catalog.iter())
            .filter(|e| installed(e.id).is_some_and(|file| e.changed(&file)))
            .map(|e| e.id)
            .collect();
        shop.changed = Some(changed);
    }
    let (mut get, mut choose, mut update) = (None, None, None);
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
                    let changed = shop.changed.as_ref().is_some_and(|c| c.contains(&entry.id));
                    if let Some(file) = have.filter(|_| changed) {
                        let button = ui.add_enabled(free, egui::Button::new("Update"));
                        if button.on_hover_text(UPDATE).clicked() {
                            update = Some((entry.id, file.clone()));
                        }
                    }
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            ui.label(RichText::new(format!("{} {}", r.maker, r.name)).strong());
                            ui.weak(kind_of(&r.kind));
                        });
                        let (support, color) = match r.support {
                            Support::Simulated => ("Tested in simulation only", Color32::GRAY),
                            Support::Protocol => {
                                ("Connection tested with the maker's simulator", blue())
                            }
                            Support::Hardware => ("Tested on the real robot", green()),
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
    if let Some((id, file)) = update {
        let entry = shop.catalog.iter().find(|e| e.id == id);
        match entry.map(|e| e.update(&file)) {
            Some(Ok(())) => {
                shop.message = format!("{id} has the library's settings now.");
                shop.failed = false;
                if options.robot == file {
                    restart(session, options);
                }
            }
            Some(Err(e)) => {
                shop.message = format!("{e:#}");
                shop.failed = true;
            }
            None => {}
        }
        shop.changed = None;
    }
    if let Some(id) = get {
        shop.start("Starting", move |progress| {
            let catalog = library::catalog()?;
            let entry = catalog.iter().find(|e| e.id == id);
            let entry = entry.ok_or_else(|| anyhow::anyhow!("it is not in the library"))?;
            let (robot, warnings) = library::install(entry, &robots, progress)?;
            Ok((Made::Robot(robot), warnings))
        });
    }
}

fn import(ui: &mut egui::Ui, shop: &mut Shop, files: &Files, importer: &mut Importer) {
    egui::CollapsingHeader::new("Import a robot or a scene")
        .default_open(!shop.file.is_empty())
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.weak("New to this? The wizard helps:");
                if ui.button("Import step by step…").clicked() {
                    importer.open = true;
                }
            });
            ui.label("Drop a file on this window, or enter its path. Robots: URDF, xacro, SDF or MJCF. Scenes: Gazebo worlds (SDF) or MJCF.");
            ui.weak("A 3D model for the scene, such as a CAD part or a machine (STL, OBJ or DAE): use Scene > Add a 3D model…, or drop it on the window.");
            ui.add(egui::TextEdit::singleline(&mut shop.file).desired_width(f32::INFINITY));
            ui.horizontal(|ui| {
                ui.label("It is a");
                egui::ComboBox::from_id_salt("kind")
                    .selected_text(name(shop.kind))
                    .show_ui(ui, |ui| {
                        for k in [
                            Some(Kind::Arm),
                            Some(Kind::Legged),
                            Some(Kind::Mobile),
                            Some(Kind::Drone),
                            None,
                        ] {
                            ui.selectable_value(&mut shop.kind, k, name(k));
                        }
                    });
                let file = shop.file.trim().trim_matches('"').to_owned();
                let ready = !file.is_empty() && shop.work.is_none();
                if ui.add_enabled(ready, egui::Button::new("Import")).clicked() {
                    let (kind, folder) = (shop.kind, files.0.folder().to_owned());
                    shop.start("Importing", move |_| {
                        let file = Path::new(&file);
                        Ok(match kind {
                            Some(kind) => {
                                let (robot, w) = library::import(file, kind, &folder.join("robots"))?;
                                (Made::Robot(robot), w)
                            }
                            None => {
                                let (scene, w) = world::import(file, &folder.join("scenes"))?;
                                (Made::Scene(scene), w)
                            }
                        })
                    });
                }
            });
        });
}

fn name(kind: Option<Kind>) -> &'static str {
    match kind {
        Some(Kind::Arm) => "robot arm",
        Some(Kind::Legged) => "walking robot",
        Some(Kind::Mobile) => "robot on wheels",
        Some(Kind::Drone) => "drone",
        None => "scene",
    }
}
