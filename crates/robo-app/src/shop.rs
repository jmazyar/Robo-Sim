//! The window with the robot library, and the exchange of files with other
//! simulators.

use crate::browse::{self, Browser};
use crate::editor::{Editor, is_model};
use crate::importer::Importer;
use crate::library::id;
use crate::panel::{Files, use_robot};
use crate::programs::Programs;
use crate::session::Session;
use crate::text_menu;
use crate::theme::{blue, green, orange, red};
use crate::{Options, Show, restart, update};
use bevy::prelude::*;
use bevy::window::FileDragAndDrop;
use bevy_egui::egui;
use egui::{Color32, RichText};
use robo_link::Description;
use robo_models::Warnings;
use robo_models::export::{Format, export_with, scene_robots};
use robo_models::import::world;
use robo_models::library::{self, Entry, Kind};
use robo_msgs::{RobotConfig, RobotKind, Support};
use std::io::Read as _;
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
    /// The file browser beside the import field, while it shows.
    browser: Option<Browser>,
    /// The robot that Update asks about: its id, its robot file, and where
    /// a copy of that is kept.
    updating: Option<(&'static str, PathBuf, PathBuf)>,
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
            browser: None,
            updating: None,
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
        let robots = options.robots.clone();
        self.open = true;
        self.start("Exporting", move |_| {
            let scene = scene?;
            // With the scene's other robots.
            let others = scene_robots(&scene, &robots)?;
            let robot = RobotConfig::load(&robot)?;
            let warnings = export_with(&robot, &scene, &others, format, &to)?;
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
                      robot.toml over it, after keeping a copy of it. Its 3D model stays.";

fn kind_of(kind: &RobotKind) -> &'static str {
    match kind {
        RobotKind::Arm(_) => "Arm",
        // One that carries an arm.
        RobotKind::Legged(l) if l.arm.is_some() => "Walking, with an arm",
        RobotKind::Mobile(m) if m.arm.is_some() => "Wheels, with an arm",
        RobotKind::Legged(_) => "Walking",
        RobotKind::Mobile(_) => "Wheels",
        RobotKind::Drone(_) => "Drone",
    }
}

/// The files that can be imported as a robot or a scene.
const IMPORTS: [&str; 6] = ["urdf", "xacro", "sdf", "world", "xml", "mjcf"];

/// How much of a dropped file is read to tell what it is, in bytes.
const SNIFF: usize = 1024;

/// The start of a file, as text: at most `bytes` of it.
pub(crate) fn head(path: &Path, bytes: usize) -> String {
    let mut start = Vec::new();
    if let Ok(file) = std::fs::File::open(path) {
        let _ = file.take(bytes as u64).read_to_end(&mut start);
    }
    String::from_utf8_lossy(&start).into_owned()
}

/// The extension of a file, in lower case.
fn extension(path: &Path) -> String {
    let ext = path.extension().map(|e| e.to_string_lossy().to_lowercase());
    ext.unwrap_or_default()
}

/// Whether a file is a ROS map: a .yaml file that names its picture.
pub(crate) fn is_map(path: &Path) -> bool {
    matches!(extension(path).as_str(), "yaml" | "yml") && head(path, SNIFF).contains("image:")
}

/// What a dropped file is.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Dropped {
    Model,
    Program,
    Map,
    Robot,
    Scene,
    /// Nothing that the app can use.
    Other,
}

/// What a dropped file is, from its name and `head`, the start of it.
fn what_is(path: &Path, head: &str) -> Dropped {
    if is_model(path) {
        return Dropped::Model;
    }
    match extension(path).as_str() {
        "py" => Dropped::Program,
        "yaml" | "yml" if head.contains("image:") => Dropped::Map,
        "urdf" | "xacro" => Dropped::Robot,
        "world" => Dropped::Scene,
        "sdf" | "xml" | "mjcf" if head.contains("<world") => Dropped::Scene,
        "sdf" | "xml" | "mjcf" => Dropped::Robot,
        _ => Dropped::Other,
    }
}

const CAN_USE: &str = "Drop a robot (URDF, xacro, SDF or MJCF), a scene (a Gazebo world or \
                       MJCF), a 3D model (STL, OBJ or DAE), a ROS map (its .yaml file) or a \
                       Python program (.py).";

/// Why a dropped file cannot be used, and what can.
fn cannot_use(path: &Path) -> String {
    match extension(path).as_str() {
        "yaml" | "yml" => {
            format!("This .yaml file is not a ROS map: it names no picture. {CAN_USE}")
        }
        "" => format!("Robo-Sim cannot use this file. {CAN_USE}"),
        ext => format!("Robo-Sim cannot use .{ext} files. {CAN_USE}"),
    }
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
const NOT_FREE: &str = "Not while other work runs, or while a real robot is connected.";
const IMPORT_FIRST: &str = "Enter a file first, and wait until other work is done.";

/// A 3D model that is dropped on the window opens the wizard that adds it to
/// the scene, and a Python program opens in the Program window. A robot or
/// scene file that is dropped can be imported. A map from ROS (its .yaml
/// file) becomes a scene. The import wizard takes those files while it is
/// open. Other files get a message that says what can be dropped.
#[allow(clippy::too_many_arguments)] // one for each kind of file
pub fn drop_file(
    mut shop: ResMut<Shop>,
    mut dropped: MessageReader<FileDragAndDrop>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    mut files: ResMut<Files>,
    importer: Res<Importer>,
    mut editor: ResMut<Editor>,
    mut programs: ResMut<Programs>,
    mut show: ResMut<Show>,
) {
    for event in dropped.read() {
        let FileDragAndDrop::DroppedFile { path_buf, .. } = event else {
            continue;
        };
        let what = what_is(path_buf, &head(path_buf, SNIFF));
        match what {
            // A 3D model goes into the scene, through its wizard.
            Dropped::Model => {
                if !editor.open && !session.is_real() {
                    editor.add_model(&mut session, &options);
                }
                if editor.open {
                    editor.drop_model(path_buf.clone());
                } else if session.is_real() {
                    session.error = Some(MODEL_REAL.into());
                }
            }
            Dropped::Program => {
                programs.open_file(path_buf, files.0.folder());
                show.program = true;
            }
            Dropped::Other if importer.takes_picture(path_buf) => {
                shop.file = path_buf.display().to_string();
            }
            Dropped::Other => session.error = Some(cannot_use(path_buf)),
            _ if importer.open => shop.file = path_buf.display().to_string(),
            Dropped::Map => {
                if let Err(e) = import_map(path_buf, &mut session, &mut options, &mut files) {
                    session.error = Some(format!("No scene was made: {e:#}"));
                }
            }
            Dropped::Robot | Dropped::Scene => {
                shop.file = path_buf.display().to_string();
                take_kind(&mut shop, what);
                shop.open = true;
            }
        }
    }
}

/// Fits what the Import field takes the file as to what it is.
fn take_kind(shop: &mut Shop, what: Dropped) {
    match what {
        Dropped::Scene => shop.kind = None,
        Dropped::Robot if shop.kind.is_none() => shop.kind = Some(Kind::Arm),
        _ => {}
    }
}

/// Takes what the work in the background made. The window is [`tab`].
pub fn finish(
    mut shop: ResMut<Shop>,
    mut files: ResMut<Files>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
) -> Result {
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
    Ok(())
}

/// The inside of the Robots window, which docks.
pub fn tab(
    InMut(ui): InMut<egui::Ui>,
    mut shop: ResMut<Shop>,
    mut files: ResMut<Files>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    mut importer: ResMut<Importer>,
) {
    if let Some(work) = &shop.work {
        ui.horizontal(|ui| {
            ui.spinner();
            ui.label(work.progress.lock().map_or(String::new(), |p| p.clone()));
        });
    } else if !shop.message.is_empty() {
        let color = if shop.failed { red() } else { orange() };
        ui.colored_label(color, &shop.message);
    }
    import(ui, &mut shop, &mut files, &mut importer);
    ui.separator();
    ui.horizontal(|ui| {
        ui.label("Search");
        let field = egui::TextEdit::singleline(&mut shop.search)
            .hint_text("maker, name, arm, walking, wheels or drone")
            .desired_width(f32::INFINITY);
        text_menu::menu(&ui.add(field), true);
    });
    let options = &mut options.reborrow();
    list(ui, &mut shop, &files, &mut session, options);
}

/// The robots to get or use. The options count as changed only when one is
/// chosen.
fn list(
    ui: &mut egui::Ui,
    shop: &mut Shop,
    files: &Files,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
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
    let (mut sure, mut cancel) = (false, false);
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
                    let button = ui.add_enabled(free, button);
                    if button.on_disabled_hover_text(NOT_FREE).clicked() {
                        match have {
                            Some(file) => choose = Some(file.clone()),
                            None => get = Some(entry.id),
                        }
                    }
                    let changed = shop.changed.as_ref().is_some_and(|c| c.contains(&entry.id));
                    if let Some(file) = have.filter(|_| changed) {
                        let button = ui.add_enabled(free, egui::Button::new("Update"));
                        let button = button.on_disabled_hover_text(NOT_FREE);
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
                let asked = shop.updating.as_ref().filter(|u| u.0 == entry.id);
                if let Some((_, _, backup)) = asked {
                    let kept = shown(backup, files.0.folder());
                    let text = format!(
                        "Update writes the library's settings over this robot's file. Its file \
                         as it is now, with any changes made to it here, is kept as {kept}."
                    );
                    ui.colored_label(orange(), text);
                    ui.horizontal(|ui| {
                        let free = shop.work.is_none() && !session.is_real();
                        let button = ui.add_enabled(free, egui::Button::new("Update"));
                        sure = button.on_disabled_hover_text(NOT_FREE).clicked();
                        cancel = ui.button("Cancel").clicked();
                    });
                }
                ui.separator();
            }
        });
    if let Some(file) = choose {
        use_robot(file, session, options, &files.0);
        options.look = session.arm.is_none();
    }
    if let Some((id, file)) = update {
        let backup = backup_file(&file, &files.0.folder().join("Deleted"));
        shop.updating = Some((id, file, backup));
    }
    if cancel {
        shop.updating = None;
    }
    if sure && let Some((id, file, backup)) = shop.updating.take() {
        let entry = shop.catalog.iter().find(|e| e.id == id);
        match entry.map(|e| keep_and_update(e, &file, &backup)) {
            Some(Ok(())) => {
                let kept = shown(&backup, files.0.folder());
                let text = format!("{id} has the library's settings now.");
                shop.message = format!("{text} Its old file is kept as {kept}.");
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

/// Where a robot's file is kept before Update writes over it: beside it
/// for a robot with a folder of its own, otherwise in `deleted`, so that
/// the list of robots does not show it. A number keeps older copies.
fn backup_file(file: &Path, deleted: &Path) -> PathBuf {
    let (folder, stem) = match file.parent() {
        Some(folder) if file.ends_with("robot.toml") => (folder, "robot".to_owned()),
        _ => (deleted, id(file)),
    };
    (1..)
        .map(|i| match i {
            1 => folder.join(format!("{stem}-before-update.toml")),
            i => folder.join(format!("{stem}-before-update-{i}.toml")),
        })
        .find(|f| !f.exists())
        .expect("numbers do not run out")
}

/// Copies the robot's file to `backup`, then writes the library's over it.
fn keep_and_update(entry: &Entry, file: &Path, backup: &Path) -> anyhow::Result<()> {
    if let Some(folder) = backup.parent() {
        std::fs::create_dir_all(folder)?;
    }
    std::fs::copy(file, backup)?;
    entry.update(file)
}

/// A file's path from the Robo-Sim Data folder, or all of it outside that.
fn shown(file: &Path, data: &Path) -> String {
    file.strip_prefix(data)
        .unwrap_or(file)
        .display()
        .to_string()
}

const BROWSE: &str = "Find the file in the folders of this computer";

fn import(ui: &mut egui::Ui, shop: &mut Shop, files: &mut Files, importer: &mut Importer) {
    egui::CollapsingHeader::new("Import a robot or a scene")
        .default_open(!shop.file.is_empty())
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.weak("New to this? The wizard helps:");
                if ui.button("Import step by step…").clicked() {
                    importer.open = true;
                }
            });
            ui.label("Drop a file on this window, choose Browse…, or enter its path. Robots: URDF, xacro, SDF or MJCF. Scenes: Gazebo worlds (SDF) or MJCF.");
            ui.weak("A 3D model for the scene, such as a CAD part or a machine (STL, OBJ or DAE): use Scene > Add a 3D model…, or drop it on the window.");
            let mut browse = false;
            ui.horizontal(|ui| {
                let width = ui.available_width() - 70.0;
                let field = egui::TextEdit::singleline(&mut shop.file).desired_width(width);
                let field = ui.add(field);
                text_menu::menu(&field, true);
                browse = ui.button("Browse…").on_hover_text(BROWSE).clicked();
            });
            if browse {
                toggle_browser(shop, files);
            }
            choose_file(ui, shop, files);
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
                let button = ui.add_enabled(ready, egui::Button::new("Import"));
                if button.on_disabled_hover_text(IMPORT_FIRST).clicked() {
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

/// Shows the file browser beside the import field, or hides it.
fn toggle_browser(shop: &mut Shop, files: &Files) {
    if shop.browser.take().is_some() {
        return;
    }
    let typed = PathBuf::from(shop.file.trim().trim_matches('"'));
    let data = files.0.folder();
    let from = browse::start(typed.parent(), &files.1.recent_folders, data);
    let mut browser = Browser::new("Choose a robot or a scene", &IMPORTS, from, data);
    if typed.is_file() {
        browser.select(&typed);
    }
    shop.browser = Some(browser);
}

/// The file browser beside the import field: the file chosen goes into the
/// field.
fn choose_file(ui: &mut egui::Ui, shop: &mut Shop, files: &mut Files) {
    let Some(browser) = &mut shop.browser else {
        return;
    };
    let before = browser.selected().map(Path::to_owned);
    let picked = browser.show(ui, &files.1.recent_folders);
    let after = browser.selected().map(Path::to_owned);
    if after != before
        && let Some(file) = &after
    {
        shop.file = file.display().to_string();
        take_kind(shop, what_is(file, &head(file, SNIFF)));
    }
    if let Some(file) = picked {
        if let Some(folder) = file.parent() {
            browse::remember(&mut files.1.recent_folders, folder.to_owned());
            files.0.save_settings(&files.1);
        }
        shop.browser = None;
    }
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dropped_files_are_told_apart_by_name_and_start() {
        let what = |name: &str, head: &str| what_is(Path::new(name), head);
        assert_eq!(what("part.STL", ""), Dropped::Model);
        assert_eq!(what("go.py", ""), Dropped::Program);
        let map = "image: map.pgm\nresolution: 0.05";
        assert_eq!(what("map.yaml", map), Dropped::Map);
        assert_eq!(what("config.yaml", "speed: 2"), Dropped::Other);
        assert_eq!(what("arm.urdf", ""), Dropped::Robot);
        assert_eq!(what("cafe.world", ""), Dropped::Scene);
        let (world, model) = ("<sdf><world name='cafe'>", "<sdf><model name='bot'>");
        assert_eq!(what("cafe.sdf", world), Dropped::Scene);
        assert_eq!(what("model.sdf", model), Dropped::Robot);
        assert_eq!(what("photo.png", ""), Dropped::Other);
        assert_eq!(what("README", ""), Dropped::Other);
    }

    #[test]
    fn a_file_that_cannot_be_used_says_what_can() {
        let png = cannot_use(Path::new("photo.PNG"));
        assert!(png.starts_with("Robo-Sim cannot use .png files."));
        assert!(png.contains("a 3D model"));
        let yaml = cannot_use(Path::new("a.yaml"));
        assert!(yaml.starts_with("This .yaml file is not a ROS map"));
        let plain = cannot_use(Path::new("README"));
        assert!(plain.starts_with("Robo-Sim cannot use this file."));
    }

    #[test]
    fn a_copy_before_an_update_gets_a_free_name() {
        let dir = std::env::temp_dir().join(format!("robo-sim-backup-{}", std::process::id()));
        let (package, deleted) = (dir.join("robots/arm"), dir.join("Deleted"));
        std::fs::create_dir_all(&package).unwrap();
        let file = package.join("robot.toml");
        assert_eq!(
            backup_file(&file, &deleted),
            package.join("robot-before-update.toml")
        );
        std::fs::write(package.join("robot-before-update.toml"), "").unwrap();
        let second = backup_file(&file, &deleted);
        let alone = backup_file(&dir.join("robots/rover.toml"), &deleted);
        let _ = std::fs::remove_dir_all(&dir);
        assert_eq!(second, package.join("robot-before-update-2.toml"));
        assert_eq!(alone, deleted.join("rover-before-update.toml"));
    }

    #[test]
    fn only_the_start_of_a_file_is_read() {
        let file = std::env::temp_dir().join(format!("robo-sim-head-{}.txt", std::process::id()));
        std::fs::write(&file, "x".repeat(5000)).unwrap();
        let start = head(&file, SNIFF);
        let _ = std::fs::remove_file(&file);
        assert_eq!(start.len(), SNIFF);
        assert_eq!(head(Path::new("robo-sim-no-such-file"), SNIFF), "");
    }
}
