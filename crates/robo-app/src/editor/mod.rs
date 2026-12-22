//! Changes the scene with the mouse: add, move, turn, resize, and save.

mod changes;
mod fields;
mod models;

use crate::panel::{Files, MENU_HEIGHT, PANEL_WIDTH};
use crate::session::Session;
use crate::view::{self, Orbit};
use crate::{Options, restart};
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy_egui::{EguiContexts, egui, input::EguiWantsInput};
use changes::{Item, add, bounds, duplicate, pick, place, remove, rounded, turn};
pub(crate) use changes::{file_name, save};
use egui::RichText;
use fields::{fields, number};
pub(crate) use models::is_model;
use models::models;
use robo_sim::Scene;
use std::collections::HashMap;
use std::path::PathBuf;

#[derive(Clone, Copy)]
struct Drag {
    /// Height of the point that was grabbed.
    height: f32,
    /// From the mouse to the centre of the item.
    grab: Vec2,
    moved: bool,
}

#[derive(Resource)]
pub struct Editor {
    pub open: bool,
    selected: Option<Item>,
    /// Positions are rounded to this, in metres. 0 is off.
    snap: f32,
    drag: Option<Drag>,
    undo: Vec<Scene>,
    name: String,
    message: String,
    /// The scene that the 3D view shows.
    shown: Option<Scene>,
    /// The file of a 3D model to add, as typed, and one that was dropped on
    /// the window.
    model_file: String,
    dropped: Option<PathBuf>,
    /// Shows the 3D models next time, with the file field ready to type in.
    find_models: bool,
    /// The boxes around 3D models, by their file and whether y is up.
    sizes: HashMap<(PathBuf, bool), ([f32; 3], [f32; 3])>,
}

impl Default for Editor {
    fn default() -> Self {
        Self {
            open: false,
            selected: None,
            snap: 0.1,
            drag: None,
            undo: Vec::new(),
            name: String::new(),
            message: String::new(),
            shown: None,
            model_file: String::new(),
            dropped: None,
            find_models: false,
            sizes: HashMap::new(),
        }
    }
}

impl Editor {
    pub fn start(&mut self, session: &mut Session, options: &mut Options) {
        match options.scene() {
            Ok(scene) => {
                let id = crate::library::id(&options.scene);
                let built_in = id == "empty" || crate::panel::SAMPLES.contains(&id.as_str());
                self.name = if built_in {
                    format!("My {}", scene.name.to_lowercase())
                } else {
                    scene.name.clone()
                };
                self.open = true;
                self.selected = None;
                self.drag = None;
                self.message.clear();
                self.shown = Some(scene);
                session.paused = true;
            }
            Err(e) => session.error = Some(format!("{e:#}")),
        }
    }

    /// Opens the editor at its 3D models, to add one to the scene.
    pub fn add_model(&mut self, session: &mut Session, options: &mut Options) {
        if !self.open {
            self.start(session, options);
        }
        self.find_models = self.open;
    }

    /// Adds the 3D model in this file to the scene.
    pub fn drop_model(&mut self, file: PathBuf) {
        self.dropped = Some(file);
    }

    fn close(&mut self, session: &mut Session) {
        self.open = false;
        self.selected = None;
        self.drag = None;
        session.paused = false;
    }

    /// Shows the changes since the last call, and remembers how it was.
    fn apply(&mut self, scene: Scene, session: &mut Session, options: &mut Options) {
        if self.shown.as_ref() == Some(&scene) {
            return;
        }
        self.undo.extend(self.shown.replace(scene.clone()));
        if self.undo.len() > 100 {
            self.undo.remove(0);
        }
        self.show(scene, session, options);
    }

    fn show(&mut self, scene: Scene, session: &mut Session, options: &mut Options) {
        options.edited = Some(scene);
        options.replay = None;
        restart(session, options);
        session.paused = true;
    }

    fn undo(&mut self, session: &mut Session, options: &mut Options) {
        if let Some(before) = self.undo.pop() {
            self.shown = Some(before.clone());
            self.selected = None;
            self.show(before, session, options);
        }
    }
}

/// The ready-made things to add, three to a row.
const READY_MADE: [&str; 9] = [
    "Wall",
    "Shelf",
    "Table",
    "Crate",
    "Pillar",
    "Person",
    "Ramp",
    "Sill",
    "Glass wall",
];

/// What the marks on the floor are for.
const MARKS: &str = "Marks are not in the robot's way. A place has a name to send the robot \
                     to. A zone is for test suites to check, such as whether a box ends in it. \
                     The robot plans its way around a zone to keep out of.";

const SNAP: &str = "Things snap to this step as you drag them";
const FLOOR: &str = "The size of the floor: its length along x and its width along y";
const HOW_TO_START: &str = "How to start:\n\
                            1. Add walls and things with the buttons above.\n\
                            2. Add Places under Marks, to send the robot to.\n\
                            3. Give the scene a name below, and save it.";

/// Selects and drags things in the 3D view.
#[allow(clippy::too_many_arguments)]
pub fn mouse(
    mut editor: ResMut<Editor>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    camera: Single<(&Camera, &GlobalTransform), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
    buttons: Res<ButtonInput<MouseButton>>,
    egui: Res<EguiWantsInput>,
) {
    if !editor.open {
        return;
    }
    let Some(mut scene) = options.edited.clone().or_else(|| editor.shown.clone()) else {
        return;
    };
    let (camera, at) = *camera;
    let ray = (window.cursor_position()).and_then(|c| camera.viewport_to_world(at, c).ok());
    if let Some(ray) = ray {
        let back = view::to_bevy().inverse();
        let (from, dir) = (back * ray.origin, back * *ray.direction);
        let on_level = |z: f32| {
            let way = (z - from.z) / dir.z;
            (way > 0.0 && way.is_finite()).then(|| (from + way * dir).truncate())
        };
        if buttons.just_pressed(MouseButton::Left) && !egui.wants_any_pointer_input() {
            let hit = pick(&scene, from, dir);
            editor.selected = hit.map(|h| h.0);
            editor.drag = hit.and_then(|(item, way)| {
                let (pos, _, _) = bounds(&scene, item)?;
                let point = from + way * dir;
                Some(Drag {
                    height: point.z,
                    grab: Vec2::new(pos[0], pos[1]) - point.truncate(),
                    moved: false,
                })
            });
        }
        if let (Some(mut drag), Some(item)) = (editor.drag, editor.selected)
            && buttons.pressed(MouseButton::Left)
            && let Some(point) = on_level(drag.height)
            && let Some((pos, _, _)) = bounds(&scene, item)
        {
            let to = rounded(point + drag.grab, editor.snap);
            // A click alone does not move it onto the grid.
            let far = (point + drag.grab).distance(Vec2::new(pos[0], pos[1])) > 0.05;
            if drag.moved || far {
                drag.moved = true;
                place(&mut scene, item, to);
                options.edited = Some(scene.clone());
            }
            editor.drag = Some(drag);
        }
    }
    if editor.drag.is_some() && !buttons.pressed(MouseButton::Left) {
        editor.drag = None;
        editor.apply(scene, &mut session, &mut options);
    }
}

pub fn keys(
    mut editor: ResMut<Editor>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    keys: Res<ButtonInput<KeyCode>>,
    egui: Res<EguiWantsInput>,
) {
    if !editor.open || editor.drag.is_some() || egui.wants_any_keyboard_input() {
        return;
    }
    let control = keys.any_pressed([
        KeyCode::ControlLeft,
        KeyCode::ControlRight,
        KeyCode::SuperLeft,
        KeyCode::SuperRight,
    ]);
    if control && keys.just_pressed(KeyCode::KeyZ) {
        editor.undo(&mut session, &mut options);
        return;
    }
    let (Some(item), Some(mut scene)) = (editor.selected, editor.shown.clone()) else {
        return;
    };
    if keys.any_just_pressed([KeyCode::Delete, KeyCode::Backspace]) && item != Item::Start {
        remove(&mut scene, item);
        editor.selected = None;
    } else if control && keys.just_pressed(KeyCode::KeyD) {
        editor.selected = duplicate(&mut scene, item).or(Some(item));
    } else if !control && keys.just_pressed(KeyCode::KeyR) {
        turn(&mut scene, item, 15f32.to_radians());
    }
    editor.apply(scene, &mut session, &mut options);
}

/// Draws a frame around the selected item, and where people walk.
pub fn outline(editor: Res<Editor>, options: Res<Options>, mut gizmos: Gizmos) {
    let Some(scene) = options.edited.as_ref().or(editor.shown.as_ref()) else {
        return;
    };
    if !editor.open {
        return;
    }
    let root = view::to_bevy();
    let yellow = Color::srgb(1.0, 0.9, 0.2);
    if let Some((pos, size, yaw)) = editor.selected.and_then(|i| bounds(scene, i)) {
        gizmos.cube(
            Transform::from_translation(root * Vec3::from(pos))
                .with_rotation(root * Quat::from_rotation_z(yaw))
                .with_scale(Vec3::from(size) + Vec3::splat(0.02)),
            yellow,
        );
    }
    let boxes = scene.boxes.iter().map(|b| (b.pos, b.walk_to));
    let cylinders = scene.cylinders.iter().map(|c| (c.pos, c.walk_to));
    for (pos, to) in boxes.chain(cylinders) {
        if let Some([x, y]) = to {
            let a = root * Vec3::new(pos[0], pos[1], 0.03);
            gizmos.line(a, root * Vec3::new(x, y, 0.03), Color::srgb(1.0, 0.6, 0.3));
        }
    }
    view::draw_marks(&mut gizmos, &scene.places, &scene.zones);
    let [x, y, yaw] = scene.start;
    let from = root * Vec3::new(x, y, 0.05);
    let to = Vec3::new(x + yaw.cos(), y + yaw.sin(), 0.05);
    gizmos.arrow(from, root * to, Color::srgb(0.2, 0.95, 0.5));
}

pub fn window(
    mut contexts: EguiContexts,
    mut editor: ResMut<Editor>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    mut files: ResMut<Files>,
    orbit: Single<&Orbit>,
) -> Result {
    if !editor.open {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let Some(mut scene) = options.edited.clone().or_else(|| editor.shown.clone()) else {
        return Ok(());
    };
    let mut open = true;
    // While a value is dragged, only the frame follows. The rest comes at the end.
    let mut busy = editor.drag.is_some();
    let mut done = false;
    egui::Window::new("Scene editor")
        .open(&mut open)
        .resizable(false)
        .default_pos([PANEL_WIDTH + 20.0, MENU_HEIGHT + 60.0])
        .default_width(260.0)
        .show(ctx, |ui| {
            ui.label(RichText::new("Add").strong());
            let middle = view::to_bevy().inverse() * orbit.target;
            let at = rounded(middle.truncate(), editor.snap.max(0.1));
            egui::Grid::new("add").show(ui, |ui| {
                for (i, what) in READY_MADE.into_iter().enumerate() {
                    let button = egui::Button::new(what).min_size(egui::vec2(72.0, 0.0));
                    if ui.add(button).clicked() {
                        editor.selected = Some(add(&mut scene, what, at));
                    }
                    if i % 3 == 2 {
                        ui.end_row();
                    }
                }
            });
            ui.horizontal(|ui| {
                ui.label("Marks").on_hover_text(MARKS);
                for what in ["Place", "Zone", "Keep out"] {
                    if ui.button(what).clicked() {
                        editor.selected = Some(add(&mut scene, what, at));
                    }
                }
            });
            ui.horizontal(|ui| {
                ui.label("Grid").on_hover_text(SNAP);
                for (snap, name) in [
                    (0.0, "off"),
                    (0.1, "0.1 m"),
                    (0.25, "0.25 m"),
                    (0.5, "0.5 m"),
                ] {
                    ui.selectable_value(&mut editor.snap, snap, name);
                }
            });
            ui.separator();
            match editor.selected {
                Some(item) => {
                    let (changing, gone) = fields(ui, &mut scene, item);
                    busy |= changing;
                    if gone {
                        remove(&mut scene, item);
                        editor.selected = None;
                    }
                }
                None => {
                    ui.label("Click on something to change it, and drag it to move it.");
                    ui.weak("R turns, Ctrl+D copies, Delete removes, Ctrl+Z undoes.");
                    if scene.places.is_empty() {
                        ui.add_space(4.0);
                        ui.weak(HOW_TO_START);
                    }
                }
            }
            ui.separator();
            ui.horizontal(|ui| {
                ui.label("Floor").on_hover_text(FLOOR);
                let [length, width] = &mut scene.floor;
                ui.label("length");
                busy |= number(ui, length, 1.0..=200.0, " m");
                ui.label("width");
                busy |= number(ui, width, 1.0..=200.0, " m");
            });
            ui.separator();
            let models_folder = files.0.folder().join("scenes").join("models");
            busy |= models(ui, &mut scene, &mut editor, &models_folder, at);
            ui.separator();
            ui.horizontal(|ui| {
                ui.label("Name");
                ui.add(egui::TextEdit::singleline(&mut editor.name).desired_width(190.0));
            });
            ui.horizontal(|ui| {
                let id = file_name(&editor.name);
                let file = files.0.folder().join("scenes").join(format!("{id}.toml"));
                let text = if file.exists() { "Replace" } else { "Save" };
                if ui
                    .add_enabled(!id.is_empty() && !busy, egui::Button::new(text))
                    .clicked()
                {
                    scene.name = editor.name.trim().to_owned();
                    editor.message = match save(&scene, &file) {
                        Ok(()) => {
                            done = true;
                            options.scene = file;
                            files.0.refresh();
                            "Saved".into()
                        }
                        Err(e) => format!("{e:#}"),
                    };
                }
                let undo = egui::Button::new("Undo");
                if ui.add_enabled(!editor.undo.is_empty(), undo).clicked() {
                    editor.undo(&mut session, &mut options);
                    if let Some(shown) = &editor.shown {
                        scene = shown.clone();
                    }
                }
                let discard = egui::Button::new("Discard changes");
                if ui.add_enabled(options.edited.is_some(), discard).clicked() {
                    options.edited = None;
                    match options.scene() {
                        Ok(old) => {
                            scene = old;
                            editor.selected = None;
                            done = true;
                        }
                        Err(e) => editor.message = format!("{e:#}"),
                    }
                }
            });
            if !editor.message.is_empty() {
                ui.label(&editor.message);
            }
        });
    if busy {
        if editor.shown.as_ref() != Some(&scene) {
            options.edited = Some(scene);
        }
    } else {
        editor.apply(scene, &mut session, &mut options);
        if done {
            // It is what the file says now.
            options.edited = None;
        }
    }
    if !open {
        editor.close(&mut session);
    }
    Ok(())
}
