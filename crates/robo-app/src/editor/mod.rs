//! Changes the scene with the mouse: add, move, turn, resize, and save.

mod air;
mod changes;
mod fields;
mod models;
mod things;
mod wizard;

use crate::panel::{Files, MENU_HEIGHT, PANEL_WIDTH, SAMPLES, free_name};
use crate::session::Session;
use crate::text_menu;
use crate::theme::orange;
use crate::view::{self, Orbit};
use crate::{Options, restart};
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy_egui::{EguiContexts, egui, input::EguiWantsInput};
use changes::{Item, add, add_thing, bounds, duplicate, pick, place, remove, rounded, turn};
pub(crate) use changes::{file_name, save};
use egui::RichText;
use fields::{fields, number};
pub(crate) use models::is_model;
use models::models;
use robo_sim::Scene;
use robo_sim::scene::MOST_FLOOR;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use wizard::Wizard;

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
    /// The file of another scene that Save would write over, while it asks
    /// whether to.
    replace: Option<PathBuf>,
    /// The scene that the 3D view shows.
    shown: Option<Scene>,
    /// The scene that the window changes, kept between frames so that it is
    /// not copied in every frame. Taken from `edited`, or else `shown`, again
    /// when those change.
    work: Option<Scene>,
    /// The count of [`Options::set_edited`] that `work` was taken at.
    work_at: u64,
    /// A value was still changing in the last frame.
    busy: bool,
    /// The wizard that adds a 3D model, while it is open.
    wizard: Option<Wizard>,
    /// The folder that the wizard showed last, to start there again.
    last_folder: Option<PathBuf>,
    /// Opens the settings of the newest 3D model next time.
    show_new: bool,
    /// The boxes around 3D models, by their file and whether y is up.
    sizes: HashMap<(PathBuf, bool), ([f32; 3], [f32; 3])>,
    /// What the scenes folder has for the name, looked at once for each name.
    looked: Option<Looked>,
    /// The scene as it was opened or last saved.
    saved: Option<Scene>,
    /// Whether the scene differs from `saved`, found when it changes.
    changed: bool,
    /// Asked to close: it asks whether to save the changes first.
    closing: bool,
}

/// What to do with the changes when the editor closes.
#[derive(Clone, Copy, PartialEq)]
enum Answer {
    Save,
    Drop,
    Cancel,
}

/// What the scenes folder has for a scene's name: whether a scene of that
/// name is there, and for a sample scene a free name to save it under.
#[derive(Clone, Default)]
struct Looked {
    name: String,
    taken: bool,
    free: Option<(String, PathBuf)>,
}

/// Looks in the scenes folder for `name`.
fn look(name: &str, scenes: &Path, maps: &Path) -> Looked {
    let id = file_name(name);
    let taken = scenes.join(format!("{id}.toml")).exists();
    let free = (is_sample(&id) && !id.is_empty()).then(|| {
        let (free, _, file) = free_name(name.trim(), scenes, maps);
        (free, file)
    });
    Looked {
        name: name.to_owned(),
        taken,
        free,
    }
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
            replace: None,
            shown: None,
            work: None,
            work_at: 0,
            busy: false,
            wizard: None,
            last_folder: None,
            show_new: false,
            sizes: HashMap::new(),
            looked: None,
            saved: None,
            changed: false,
            closing: false,
        }
    }
}

impl Editor {
    pub fn start(&mut self, session: &mut Session, options: &Options) {
        match options.scene() {
            Ok(scene) => {
                let id = crate::library::id(&options.scene);
                self.name = if is_sample(&id) {
                    format!("My {}", scene.name.to_lowercase())
                } else {
                    scene.name.clone()
                };
                self.open = true;
                self.selected = None;
                self.drag = None;
                self.message.clear();
                self.replace = None;
                self.looked = None;
                self.undo.clear();
                self.saved = Some(scene.clone());
                self.changed = false;
                self.closing = false;
                self.shown = Some(scene);
                self.work = None;
                session.paused = true;
            }
            Err(e) => session.error = Some(format!("{e:#}")),
        }
    }

    /// Opens the editor and the wizard that adds a 3D model to the scene.
    pub fn add_model(&mut self, session: &mut Session, options: &Options) {
        if !self.open {
            self.start(session, options);
        }
        if self.open {
            self.open_wizard();
        }
    }

    /// Opens the wizard that adds a 3D model, unless it is open.
    fn open_wizard(&mut self) {
        self.wizard.get_or_insert_with(Wizard::default);
    }

    /// Opens the wizard at its check, with the 3D model in this file.
    pub fn drop_model(&mut self, file: PathBuf) {
        let wizard = self.wizard.get_or_insert_with(Wizard::default);
        wizard.dropped(file);
    }

    /// The scene that the editor shows, while it is open.
    pub fn scene<'a>(&'a self, options: &'a Options) -> Option<&'a Scene> {
        let scene = options.edited.as_ref().or(self.shown.as_ref());
        scene.filter(|_| self.open)
    }

    /// Whether the editor is open with changes that are not saved.
    pub fn unsaved(&self) -> bool {
        self.open && self.changed
    }

    /// Closes the editor. With changes that are not saved, its window asks
    /// first whether to save them.
    pub fn ask_to_close(&mut self) {
        if self.open {
            self.closing = true;
        }
    }

    /// Closes it. Without changes, the scene is shown from its file again.
    fn close(&mut self, session: &mut Session, options: &mut Options) {
        if !self.changed {
            options.set_edited(None);
        }
        self.open = false;
        self.closing = false;
        wizard::close(self);
        self.selected = None;
        self.drag = None;
        session.paused = false;
    }

    /// Shows the changes since the last call, and remembers how it was. The
    /// options count as changed only when there are changes.
    fn apply(&mut self, scene: &Scene, session: &mut Session, options: &mut Mut<'_, Options>) {
        if self.shown.as_ref() == Some(scene) {
            return;
        }
        self.undo.extend(self.shown.replace(scene.clone()));
        if self.undo.len() > 100 {
            self.undo.remove(0);
        }
        self.changed = self.shown != self.saved;
        self.show(scene.clone(), session, options);
    }

    fn show(&mut self, scene: Scene, session: &mut Session, options: &mut Options) {
        options.set_edited(Some(scene));
        options.replay = None;
        restart(session, options);
        session.paused = true;
    }

    /// The options count as changed only when there is something to undo.
    fn undo(&mut self, session: &mut Session, options: &mut Mut<'_, Options>) {
        if let Some(before) = self.undo.pop() {
            self.shown = Some(before.clone());
            self.changed = self.shown != self.saved;
            self.selected = None;
            self.show(before, session, options);
        }
    }
}

/// Whether a scene, by its file name, comes with the app. Those are kept as
/// they are.
fn is_sample(id: &str) -> bool {
    id == "empty" || SAMPLES.contains(&id)
}

const SAMPLE: &str = "Sample scenes are kept as they are, so save it under another name.";
const SAVE_WHY: &str = "Give the scene a name first. A sample scene is saved under another name.";
const NO_UNDO: &str = "Nothing to undo yet.";
const NO_CHANGES: &str = "The scene has no changes.";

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
    // Nothing changes unless the button goes down or a drag goes on.
    if !editor.open || (editor.drag.is_none() && !buttons.just_pressed(MouseButton::Left)) {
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
        if buttons.just_pressed(MouseButton::Left) && view::over_view(camera, &window, &egui) {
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
                options.set_edited(Some(scene.clone()));
            }
            editor.drag = Some(drag);
        }
    }
    if editor.drag.is_some() && !buttons.pressed(MouseButton::Left) {
        editor.drag = None;
        editor.apply(&scene, &mut session, &mut options.reborrow());
    }
}

/// The editor's keys, under how to start.
const EDITOR_KEYS: &str = concat!(
    "R turns, ",
    ctrl!("D"),
    " copies, Delete removes, ",
    ctrl!("Z"),
    " undoes."
);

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
        editor.undo(&mut session, &mut options.reborrow());
        return;
    }
    let Some(item) = editor.selected else {
        return;
    };
    // The scene is copied only for a key that changes it.
    let erase = [KeyCode::Delete, KeyCode::Backspace];
    let delete = keys.any_just_pressed(erase) && item != Item::Start;
    let copy = control && keys.just_pressed(KeyCode::KeyD);
    let turning = !control && keys.just_pressed(KeyCode::KeyR);
    if !(delete || copy || turning) {
        return;
    }
    let Some(mut scene) = editor.shown.clone() else {
        return;
    };
    if delete {
        remove(&mut scene, item);
        editor.selected = None;
    } else if copy {
        editor.selected = duplicate(&mut scene, item).or(Some(item));
    } else {
        turn(&mut scene, item, 15.0);
    }
    editor.apply(&scene, &mut session, &mut options.reborrow());
}

/// Draws a frame around the selected item, and where people walk.
/// The places and zones are in the view's kept marks.
pub fn outline(editor: Res<Editor>, options: Res<Options>, mut gizmos: Gizmos) {
    let Some(scene) = editor.scene(&options) else {
        return;
    };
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
    for g in &scene.gases {
        gizmos.sphere(root * Vec3::from(g.at), air::MARK, air::GAS);
    }
    for s in &scene.sounds {
        gizmos.sphere(root * Vec3::from(s.at), air::MARK, air::SOUND);
    }
    let others = scene.robots.iter().map(|r| r.start);
    for [x, y, heading] in others.chain([scene.start]) {
        let yaw = heading.to_radians();
        let from = root * Vec3::new(x, y, 0.05);
        let to = Vec3::new(x + yaw.cos(), y + yaw.sin(), 0.05);
        gizmos.arrow(from, root * to, START);
    }
}

/// The colour of the arrows where the robots start.
const START: Color = Color::srgb(0.2, 0.95, 0.5);

/// The names of the scene's other robots, beside where they start.
fn name_robots(ctx: &egui::Context, scene: &Scene, (camera, at): View<'_>, primary: &Window) {
    if scene.robots.is_empty() || !camera.is_active {
        return;
    }
    let Some(shown) = camera.logical_viewport_rect() else {
        return;
    };
    // From the window's pixels to egui's points.
    let scale = primary.scale_factor() / ctx.pixels_per_point();
    let painter = ctx.layer_painter(egui::LayerId::background());
    let font = egui::FontId::proportional(13.0);
    let bottom = egui::Align2::CENTER_BOTTOM;
    let green = egui::Color32::from_rgb(51, 242, 128);
    for robot in &scene.robots {
        let [x, y, _] = robot.start;
        let spot = view::to_bevy() * Vec3::new(x, y, 0.5);
        let Ok(spot) = camera.world_to_viewport(at, spot) else {
            continue;
        };
        if !shown.contains(spot) {
            continue;
        }
        let spot = egui::pos2(spot.x * scale, spot.y * scale);
        let below = spot + egui::vec2(1.0, 1.0);
        let name = robot.name.as_str();
        painter.text(below, bottom, name, font.clone(), egui::Color32::BLACK);
        painter.text(spot, bottom, name, font.clone(), green);
    }
}

/// The camera of the 3D view, and where it is.
type View<'a> = (&'a Camera, &'a GlobalTransform);

#[allow(clippy::too_many_arguments)]
pub fn window(
    mut contexts: EguiContexts,
    mut editor: ResMut<Editor>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    mut files: ResMut<Files>,
    orbit: Single<&Orbit>,
    camera: Single<(&Camera, &GlobalTransform), With<Camera3d>>,
    primary: Single<&Window, With<PrimaryWindow>>,
) -> Result {
    if !editor.open {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    // Copied only when it changed elsewhere, such as by the mouse in the view.
    let fresh = editor.work.is_none() || editor.work_at != options.edits;
    if fresh {
        editor.work = options.edited.clone().or_else(|| editor.shown.clone());
        editor.work_at = options.edits;
    }
    let Some(mut scene) = editor.work.take() else {
        return Ok(());
    };
    name_robots(ctx, &scene, *camera, &primary);
    let mut open = true;
    // While a value is dragged, only the frame follows. The rest comes at the end.
    let mut busy = editor.drag.is_some();
    let mut done = false;
    let mut answer = None;
    let middle = view::to_bevy().inverse() * orbit.target;
    let at = rounded(middle.truncate(), editor.snap.max(0.1));
    let angles = files.1.angles;
    egui::Window::new("Scene editor")
        .open(&mut open)
        .resizable(false)
        .default_pos([PANEL_WIDTH + 20.0, MENU_HEIGHT + 60.0])
        .default_width(260.0)
        .show(ctx, |ui| {
            if editor.closing {
                answer = ask(ui, &editor.name);
            }
            ui.label(RichText::new("Add").strong());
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
                ui.label("Air").on_hover_text(air::SOURCES);
                for what in ["Gas source", "Sound source"] {
                    if ui.button(what).clicked() {
                        editor.selected = Some(add(&mut scene, what, at));
                    }
                }
            });
            egui::CollapsingHeader::new("Doors, valves, lifts, docks and light").show(ui, |ui| {
                egui::Grid::new("things").show(ui, |ui| {
                    for (i, (what, kind)) in things::READY_MADE.into_iter().enumerate() {
                        let button = egui::Button::new(what).min_size(egui::vec2(72.0, 0.0));
                        if ui.add(button).on_hover_text(things::THINGS).clicked() {
                            editor.selected = Some(add_thing(&mut scene, kind, at));
                        }
                        if i % 3 == 2 {
                            ui.end_row();
                        }
                    }
                });
                ui.horizontal(|ui| {
                    busy |= things::sun(ui, &mut scene);
                });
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
                    let (changing, gone) = fields(ui, &mut scene, item, angles);
                    busy |= changing;
                    if gone {
                        remove(&mut scene, item);
                        editor.selected = None;
                    }
                }
                None => {
                    ui.label("Click on something to change it, and drag it to move it.");
                    ui.weak(EDITOR_KEYS);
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
                busy |= number(ui, length, 1.0..=MOST_FLOOR, " m");
                ui.label("width");
                busy |= number(ui, width, 1.0..=MOST_FLOOR, " m");
            });
            ui.horizontal(|ui| {
                busy |= fields::water(ui, &mut scene);
            });
            ui.horizontal(|ui| {
                busy |= fields::wind(ui, &mut scene, angles);
            });
            ui.horizontal_wrapped(|ui| {
                busy |= fields::terrain(ui, &mut scene, files.0.folder());
            });
            ui.horizontal_wrapped(|ui| {
                busy |= air::randomize(ui, &mut scene);
            });
            ui.separator();
            busy |= models(ui, &mut scene, &mut editor, angles);
            ui.separator();
            ui.horizontal(|ui| {
                ui.label("Name");
                let name = egui::TextEdit::singleline(&mut editor.name).desired_width(190.0);
                text_menu::menu(&ui.add(name), true);
            });
            let id = file_name(&editor.name);
            let scenes = files.0.folder().join("scenes");
            let file = scenes.join(format!("{id}.toml"));
            let sample = is_sample(&id);
            // The folder is looked at once for each name, not in every frame.
            if editor.looked.as_ref().is_none_or(|l| l.name != editor.name) {
                let looked = look(&editor.name, &scenes, &options.maps);
                editor.looked = Some(looked);
            }
            let Looked { taken, free, .. } = editor.looked.clone().unwrap_or_default();
            // Another scene of this name is there.
            let other = taken && file != options.scene;
            if editor.replace.as_ref().is_some_and(|f| *f != file) {
                editor.replace = None;
            }
            let mut save_to = None;
            ui.horizontal(|ui| {
                let text = if other { "Replace…" } else { "Save" };
                let can = !id.is_empty() && !busy && !sample;
                let button = ui.add_enabled(can, egui::Button::new(text));
                if button.on_disabled_hover_text(SAVE_WHY).clicked() {
                    if other {
                        editor.replace = Some(file.clone());
                    } else {
                        save_to = Some(file.clone());
                    }
                }
                let undo = egui::Button::new("Undo");
                let undo = ui.add_enabled(!editor.undo.is_empty(), undo);
                if undo.on_disabled_hover_text(NO_UNDO).clicked() {
                    editor.undo(&mut session, &mut options.reborrow());
                    if let Some(shown) = &editor.shown {
                        scene = shown.clone();
                    }
                }
                let discard = egui::Button::new("Discard changes");
                let discard = ui.add_enabled(options.edited.is_some(), discard);
                let discard = discard.on_disabled_hover_text(NO_CHANGES);
                if discard.on_hover_text("Undo brings them back").clicked() {
                    answer = Some(Answer::Drop);
                }
            });
            match answer {
                Some(Answer::Save) => {
                    if id.is_empty() {
                        editor.message = "Give the scene a name to save it.".into();
                        editor.closing = false;
                    } else if let Some((free, free_file)) = &free {
                        editor.name = free.clone();
                        save_to = Some(free_file.clone());
                    } else if other {
                        editor.replace = Some(file.clone());
                    } else {
                        save_to = Some(file.clone());
                    }
                }
                Some(Answer::Drop) => {
                    options.set_edited(None);
                    match options.scene() {
                        Ok(old) => {
                            scene = old;
                            editor.selected = None;
                            done = true;
                        }
                        Err(e) => editor.message = format!("{e:#}"),
                    }
                }
                Some(Answer::Cancel) => editor.closing = false,
                None => {}
            }
            if let Some((free, free_file)) = free {
                ui.colored_label(orange(), SAMPLE);
                let button = egui::Button::new(format!("Save as '{free}'"));
                // No reason needed: only while a value is dragged.
                if ui.add_enabled(!busy, button).clicked() {
                    editor.name = free;
                    save_to = Some(free_file);
                }
            }
            if editor.replace.is_some() {
                let name = editor.name.trim().to_owned();
                let text = format!("A scene called '{name}' is there already.");
                ui.colored_label(orange(), text);
                ui.horizontal(|ui| {
                    ui.label("Replace it?");
                    if ui.button("Yes").clicked() {
                        save_to = editor.replace.take();
                    }
                    if ui.button("No").clicked() {
                        editor.replace = None;
                        editor.closing = false;
                    }
                });
            }
            if let Some(file) = save_to {
                scene.name = editor.name.trim().to_owned();
                editor.message = match save(&scene, &file) {
                    Ok(()) => {
                        done = true;
                        let saved = editor.saved.as_ref();
                        keep_sources(&mut files, saved, &scene, [&options.scene, &file]);
                        options.scene = file;
                        files.0.refresh();
                        editor.looked = None;
                        "Saved".into()
                    }
                    Err(e) => {
                        editor.closing = false;
                        format!("{e:#}")
                    }
                };
            }
            if !editor.message.is_empty() {
                ui.label(&editor.message);
            }
        });
    // Its Finish adds the model to the scene.
    wizard::show(ctx, &mut editor, &mut scene, &mut files, &session, at);
    // Without a click, a key or a held button, nothing in the window changed
    // the scene, so it is not compared, unless a change has just ended.
    let look = fresh || done || busy != editor.busy || touched(ctx);
    editor.busy = busy;
    if busy {
        if look && editor.shown.as_ref() != Some(&scene) {
            options.set_edited(Some(scene.clone()));
        }
    } else if look {
        editor.apply(&scene, &mut session, &mut options.reborrow());
        if done {
            // It is what the file says now.
            options.set_edited(None);
            editor.saved = editor.shown.clone();
            editor.changed = false;
        }
    }
    // What the window changes from now on.
    editor.work = Some(scene);
    editor.work_at = options.edits;
    if !open {
        editor.ask_to_close();
    }
    if editor.closing && !busy && !editor.unsaved() {
        editor.close(&mut session, &mut options);
    }
    Ok(())
}

/// Keeps the live sources of the scene's other robots with them as the
/// scene `scene`, `saved` as it was opened or last saved, is saved from the
/// file `from` to `to`: under its own name, or another one.
fn keep_sources(files: &mut Files, saved: Option<&Scene>, scene: &Scene, [from, to]: [&Path; 2]) {
    let names = |s: &Scene| s.robots.iter().map(|r| r.name.clone()).collect::<Vec<_>>();
    let after = names(scene);
    let before = saved.map_or_else(|| after.clone(), names);
    let ids = (crate::library::id(from), crate::library::id(to));
    let all = &mut files.1.live_sources;
    if crate::sources::scene_saved(all, (&ids.0, &ids.1), &before, &after) {
        files.0.save_settings(&files.1);
    }
}

/// Whether egui got anything in this frame that a widget acts on: a click,
/// a key, typed text, or a button held down. Mouse moves alone change nothing.
fn touched(ctx: &egui::Context) -> bool {
    use egui::Event::{MouseMoved, PointerMoved};
    let acts = |e: &egui::Event| !matches!(e, PointerMoved(_) | MouseMoved(_));
    ctx.input(|i| i.pointer.any_down() || i.events.iter().any(acts))
}

/// Asks whether to save the changes before the editor closes.
fn ask(ui: &mut egui::Ui, name: &str) -> Option<Answer> {
    let name = match name.trim() {
        "" => "the scene".to_owned(),
        name => format!("'{name}'"),
    };
    ui.colored_label(orange(), format!("Save the changes to {name}?"));
    let mut answer = None;
    ui.horizontal(|ui| {
        for (text, what) in [
            ("Save", Answer::Save),
            ("Don't save", Answer::Drop),
            ("Cancel", Answer::Cancel),
        ] {
            if ui.button(text).clicked() {
                answer = Some(what);
            }
        }
    });
    ui.separator();
    answer
}
