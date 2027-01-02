//! One window for all of the app's settings. They are kept in settings.toml,
//! in the data folder. A tree on the left picks the section on the right.

use crate::Show;
use crate::ai::Ai;
use crate::editor::Editor;
use crate::files::locked;
use crate::library::{Angles, Graphics, Library, Settings, Theme, WhichPython, label};
use crate::panel::{Files, MENU_HEIGHT, PANEL_WIDTH};
use crate::programs::{Chats, Programs};
use crate::pyenv::PythonSetup;
use crate::real::RealWindow;
use crate::session::Session;
use crate::terminal::Terminal;
use crate::text_menu;
use crate::theme::set_theme;
use crate::update::{self, Updater};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::RichText;
use std::ffi::{OsStr, OsString};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::Mutex;

const ABOUT: &str = "Every change is saved at once, in settings.toml in the data folder.";
const THEME: &str = "The colours of the panels, menus and windows.";
const STYLE_HINT: &str = "Click a style to use it at once. Light styles suit bright rooms; High \
                          contrast is the easiest to read.";
const GRAPHICS: &str = "How much the 3D view draws. Light uses the least power and suits slow \
                        computers and laptops on battery.";
const TEXT_SIZE: &str = concat!(
    "The size of the text, buttons and panels. Bigger is easier to read on a large or far \
     screen. Keys: ",
    ctrl!("+, -, 0"),
    "."
);
const BATTERY: &str = "Draws fewer frames a second, for laptops on battery. The view still \
                       answers the mouse at once.";
const BACKGROUND: &str = "While another window is in front, the app draws at most five frames \
                          a second. The simulation keeps its pace.";
const CAMERA: &str = "How the 3D view answers the mouse: the right button turns, the middle \
                      button moves, the wheel zooms.";
const INVERT_DRAG: &str = "Dragging up tilts the camera down, and the other way round";
const INVERT_ZOOM: &str = "Turning the wheel away from you zooms out instead of in";
const SPEEDS: &str = "How fast the camera turns, moves and zooms: 100% is as in a new app.";
const EVERY_RUN: &str = "Starts recording by itself when the robot is sent somewhere or a \
                         program starts, and stops a few seconds after the robot rests. The \
                         runs are in Navigation > Runs.";
const LONGEST: &str = "A recording ends by itself after this many minutes, with a note in \
                       Navigation > Runs. Long recordings take more memory.";
const AUTOSAVE: &str = "Saves the program in the Program window every few minutes, into its \
                        file. A program without a file is kept in programs/autosave.py.";
const ANGLES: &str = "How the app shows angles, and how its fields take them. Files keep \
                      their own units, whichever is chosen here.";
const UPDATES: &str = "When the app starts, it asks GitHub whether there is a newer version. \
                       Nothing is installed without asking you.";
const DEVELOPMENT: &str = "This is a development build. It does not look for new versions.";
const FOLDER: &str = "Robots, scenes, maps, programs and these settings. To move everything to \
                      another computer, copy this folder with the app.";
const NAMESPACE: &str = "If the robot's topics begin with a name, such as /robot1/odom, enter \
                         robot1. Leave it empty otherwise.";
const ADDRESSES: &str = "The address used last for each robot. Change it on the Connect page \
                         of the real robot window.";
const FORGET: &str = "The address is no longer kept. The app then searches the local network, \
                      or asks for it again.";
const AI: &str = "Which AI writes programs, answers about runs and drives, and its key.";
const PYTHON: &str = "Which Python runs programs, the AI and listening: Robo-Sim's own, which \
                      it can set up in its data folder, or this computer's.";
const RECENT: &str = "The robots and scenes used last, which the welcome window offers.";
const RESET: &str = "Puts the chosen settings back as they were when the app was new. Your \
                     robots, scenes, maps, programs and recordings are never touched.";
const BEFORE_RESET: &str = "settings.toml.before-reset";
const FRESH: &str = "Moves everything in the data folder into a new backup folder beside it: \
                     robots, scenes, maps, runs, recordings, photos, programs, projects, the \
                     AI's memory, these settings and the window layout. Nothing is deleted. \
                     Robo-Sim then starts again as on its first day, with the sample robots \
                     and scenes.";
const KEEP_PYTHON: &str = "Robo-Sim's own Python and its packages stay in the data folder. \
                           Without the tick they move too, and Python setup downloads them \
                           again when they are needed.";
const SURE: &str = "Everything moves into this new folder. Robo-Sim then closes and starts \
                    again by itself.";
const STAYED: &str = "Some files could not be moved and are still in the data folder:";
const REAL_ROBOT: &str = "Disconnect from the real robot first.";
const PROGRAM_RUNS: &str = "Stop the program, and the chat app, first.";
const RECORDING: &str = "Stop the recording first, in Navigation > Runs, so that it is saved.";
const SCENE_UNSAVED: &str = "Save the scene being edited first, or undo its changes.";
const WORKING: &str = "Wait until the terminal, Python setup, the AI, the update or the real \
                       robot window has finished.";
const WELCOME: &str = "The window with the first steps. It shows at the next start, and closing \
                       it there turns this off again. Help > Welcome shows it at any time.";

/// The width of the tree of sections, on the left.
const TREE_WIDTH: f32 = 140.0;

/// The groups of the tree, with their sections.
const GROUPS: [(&str, &[Section]); 4] = [
    (
        "Appearance",
        &[Section::Look, Section::Camera, Section::Units],
    ),
    (
        "Programs",
        &[Section::Ai, Section::Python, Section::Recording],
    ),
    ("Robots", &[Section::RealRobots, Section::Start]),
    ("App", &[Section::Updates, Section::Folder, Section::Reset]),
];

/// One section of the settings window.
#[derive(Clone, Copy, PartialEq, Eq, Default)]
enum Section {
    #[default]
    Look,
    Camera,
    Units,
    Ai,
    Python,
    Recording,
    RealRobots,
    Start,
    Updates,
    Folder,
    Reset,
}

impl Section {
    fn name(self) -> &'static str {
        match self {
            Section::Look => "Look",
            Section::Camera => "Camera",
            Section::Units => "Units",
            Section::Ai => "AI",
            Section::Python => "Python",
            Section::Recording => "Recording",
            Section::RealRobots => "Real robots",
            Section::Start => "Start",
            Section::Updates => "Updates",
            Section::Folder => "Data folder",
            Section::Reset => "Reset",
        }
    }
}

/// The section the settings window shows, and what Reset puts back.
#[derive(Resource, Default)]
pub struct SettingsPage {
    section: Section,
    reset: Reset,
    fresh: Fresh,
    /// The size of the text, as last given to egui.
    scale: Option<f32>,
}

impl SettingsPage {
    /// After Start fresh: where everything went and what went wrong, as the
    /// app that started this one told on the command line.
    pub fn started_fresh(backup: Option<PathBuf>, error: Option<String>) -> Self {
        let mut page = Self::default();
        if backup.is_some() || error.is_some() {
            page.fresh.done = Some((backup, error));
        }
        page
    }
}

/// Start fresh: everything, and how far the asking got.
struct Fresh {
    /// Robo-Sim's own Python stays in the data folder.
    keep_python: bool,
    /// Where everything goes, once the first button was clicked.
    asking: Option<PathBuf>,
    /// What was typed to be sure.
    typed: String,
    /// After the app started again: where everything went, and what went
    /// wrong, until the note is closed.
    done: Option<(Option<PathBuf>, Option<String>)>,
}

impl Default for Fresh {
    fn default() -> Self {
        Self {
            keep_python: true,
            asking: None,
            typed: String::new(),
            done: None,
        }
    }
}

/// Start fresh, once asked for: where everything goes, and whether
/// Robo-Sim's own Python stays. Read by [`after_quit`], once the app closed.
static WANTED: Mutex<Option<(PathBuf, bool)>> = Mutex::new(None);

/// What Reset puts back, and whether it asks to be sure.
struct Reset {
    look: bool,
    lists: bool,
    real: bool,
    programs: bool,
    sources: bool,
    welcome: bool,
    recording: bool,
    asking: bool,
}

impl Default for Reset {
    fn default() -> Self {
        Self {
            look: true,
            lists: true,
            real: false,
            programs: false,
            sources: false,
            welcome: false,
            recording: false,
            asking: false,
        }
    }
}

/// Why the speeds cannot be made normal.
const NORMAL_ALREADY: &str = "The speeds are normal already.";
/// Why starting fresh waits.
const RESET_FIRST: &str = "Type RESET first. If a note above says what runs, that ends first.";

/// The text sizes to choose from.
const SIZES: [f32; 5] = [1.0, 1.25, 1.5, 1.75, 2.0];

/// The text size that Ctrl and +, - or 0 (Cmd on a Mac) asks for, if one of
/// them was pressed and it is another size than `now`.
fn keyed_scale(ctx: &egui::Context, now: f32) -> Option<f32> {
    let key = |k| ctx.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, k));
    let bigger = key(egui::Key::Plus) | key(egui::Key::Equals);
    let smaller = key(egui::Key::Minus);
    let usual = key(egui::Key::Num0);
    let other = |s: &f32| (s - now).abs() > 0.01;
    match (usual, bigger, smaller) {
        (true, _, _) => Some(SIZES[0]).filter(other),
        (_, true, _) => SIZES.into_iter().find(|s| *s > now && other(s)),
        (_, _, true) => SIZES.into_iter().rev().find(|s| *s < now && other(s)),
        _ => None,
    }
}

#[allow(clippy::too_many_arguments)] // A system takes what it uses.
pub fn window(
    mut contexts: EguiContexts,
    mut show: ResMut<Show>,
    mut files: ResMut<Files>,
    mut updater: ResMut<Updater>,
    mut real: ResMut<RealWindow>,
    mut page: ResMut<SettingsPage>,
    mut programs: ResMut<Programs>,
    mut exit: MessageWriter<AppExit>,
    session: Res<Session>,
    chats: Res<Chats>,
    editor: Res<Editor>,
    terminal: Res<Terminal>,
    setup: Res<PythonSetup>,
    writer: Res<Ai>,
    runs: Res<crate::runs::Runs>,
) -> Result {
    if let Some(done) = &page.fresh.done {
        let closed = note(contexts.ctx_mut()?, done);
        if closed {
            page.fresh.done = None;
        }
    }
    // Ctrl and +, - or 0, as in a browser, change the text size of the
    // settings, which is kept.
    if let Some(scale) = keyed_scale(contexts.ctx_mut()?, files.1.ui_scale) {
        files.1.ui_scale = scale;
        files.0.save_settings(&files.1);
    }
    // The size of the text: given at the start, and again when it changes.
    let scale = files.1.ui_scale.clamp(1.0, 2.0);
    if page.scale != Some(scale) {
        let ctx = contexts.ctx_mut()?;
        // Its own keys would change the size without the settings.
        ctx.options_mut(|o| o.zoom_with_keyboard = false);
        ctx.set_zoom_factor(scale);
        page.scale = Some(scale);
    }
    if !show.settings {
        return Ok(());
    }
    // What keeps Start fresh from moving the files now.
    // Not `python` and `ai`: those draw their sections.
    let working = terminal.busy() || setup.busy() || writer.busy();
    let working = working || updater.busy() || real.busy();
    let blocked = if session.is_real() {
        Some(REAL_ROBOT)
    } else if programs.busy() || chats.listens() {
        Some(PROGRAM_RUNS)
    } else if runs.recording() {
        Some(RECORDING)
    } else if editor.unsaved() {
        Some(SCENE_UNSAVED)
    } else if working {
        Some(WORKING)
    } else {
        None
    };
    let ctx = contexts.ctx_mut()?;
    // A section chosen in Find an action, such as "Look".
    let key = egui::Id::new(crate::palette::SECTION);
    if let Some(name) = ctx.data_mut(|d| d.remove_temp::<&'static str>(key)) {
        for (_, sections) in GROUPS {
            if let Some(&section) = sections.iter().find(|s| s.name() == name) {
                page.section = section;
            }
        }
    }
    let mut open = true;
    let mut changed = false;
    let mut welcome_now = false;
    let mut start_fresh = false;
    let Files(library, settings) = &mut *files;
    egui::Window::new("Settings")
        .open(&mut open)
        .default_pos([PANEL_WIDTH + 40.0, MENU_HEIGHT + 60.0])
        .default_size([560.0, 420.0])
        .min_size([360.0, 200.0])
        .show(ctx, |ui| {
            ui.weak(ABOUT);
            ui.separator();
            // Each side lays out top to bottom: a scroll area inside a row
            // would lay out its contents in a row too, one over the other.
            ui.horizontal_top(|ui| {
                ui.vertical(|ui| {
                    ui.set_width(TREE_WIDTH);
                    tree(ui, &mut page.section);
                });
                ui.separator();
                ui.vertical(|ui| {
                    let section = page.section;
                    egui::ScrollArea::vertical()
                        .id_salt("settings section")
                        .auto_shrink(false)
                        .show(ui, |ui| {
                            heading(ui, section.name());
                            changed = match section {
                                Section::Look => look(ui, settings),
                                Section::Camera => camera(ui, settings),
                                Section::Units => units(ui, settings),
                                Section::Ai => {
                                    ai(ui, settings, &mut show.ai);
                                    false
                                }
                                Section::Python => {
                                    python(ui, settings, &mut show.python);
                                    false
                                }
                                Section::Recording => recording(ui, settings),
                                Section::RealRobots => real_robots(ui, settings, &mut real),
                                Section::Start => start(ui, settings, &mut welcome_now),
                                Section::Updates => updates(ui, settings, &mut updater),
                                Section::Folder => {
                                    folder(ui, library);
                                    false
                                }
                                Section::Reset => {
                                    let changed = reset(ui, library, settings, &mut page.reset);
                                    start_fresh |= fresh(ui, library, &mut page.fresh, blocked);
                                    changed
                                }
                            };
                        });
                });
            });
        });
    if changed {
        files.0.save_settings(&files.1);
    }
    if welcome_now {
        show.welcome = true;
    }
    if start_fresh {
        // The program's changes are kept in a file, which moves with the rest.
        programs.keep_before_quit(files.0.folder());
        exit.write(AppExit::Success);
    }
    show.settings = open;
    Ok(())
}

/// The groups and their sections, on the left, one under the other. A click
/// picks the section. Names too long for the column end in "…".
fn tree(ui: &mut egui::Ui, chosen: &mut Section) {
    ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Truncate);
    egui::ScrollArea::vertical()
        .id_salt("settings tree")
        .auto_shrink(false)
        .show(ui, |ui| {
            for (group, sections) in GROUPS {
                egui::CollapsingHeader::new(group)
                    .default_open(true)
                    .show(ui, |ui| {
                        for &section in sections {
                            ui.selectable_value(chosen, section, section.name());
                        }
                    });
            }
        });
}

/// The colours of the panels and how much the 3D view draws.
fn look(ui: &mut egui::Ui, settings: &mut Settings) -> bool {
    let mut changed = false;
    let theme = settings.theme;
    ui.label("Style").on_hover_text(THEME);
    ui.weak(STYLE_HINT);
    egui::Grid::new("styles").show(ui, |ui| {
        for (i, this) in Theme::ALL.into_iter().enumerate() {
            if style_choice(ui, this, settings.theme == this) {
                settings.theme = this;
            }
            if i % 2 == 1 {
                ui.end_row();
            }
        }
    });
    if settings.theme != theme {
        set_theme(ui.ctx(), settings.theme);
        changed = true;
    }
    let graphics = settings.graphics;
    ui.label("Graphics").on_hover_text(GRAPHICS);
    let choices = [
        (Graphics::Light, "Light: least power, no shadows"),
        (Graphics::Full, "Full: shadows and smooth edges"),
    ];
    for (this, name) in choices {
        ui.radio_value(&mut settings.graphics, this, name)
            .on_hover_text(GRAPHICS);
    }
    changed |= settings.graphics != graphics;
    ui.label("Text size").on_hover_text(TEXT_SIZE);
    ui.horizontal_wrapped(|ui| {
        for scale in SIZES {
            let chosen = (settings.ui_scale - scale).abs() < 0.01;
            let text = format!("{:.0}%", scale * 100.0);
            let button = ui.add(egui::Button::selectable(chosen, text));
            if button.on_hover_text(TEXT_SIZE).clicked() && !chosen {
                settings.ui_scale = scale;
                changed = true;
            }
        }
    });
    let limit = settings.frame_limit;
    ui.label("Battery saver").on_hover_text(BATTERY);
    ui.horizontal_wrapped(|ui| {
        ui.label("Frames a second:");
        for (this, name) in [(0, "No limit"), (30, "30"), (15, "15")] {
            ui.radio_value(&mut settings.frame_limit, this, name)
                .on_hover_text(BATTERY);
        }
    });
    changed |= settings.frame_limit != limit;
    let text = "Draw slowly while another window is in front";
    let slow = ui.checkbox(&mut settings.slow_in_background, text);
    changed |= slow.on_hover_text(BACKGROUND).changed();
    changed
}

/// How the 3D camera answers the mouse: which way, and how fast.
fn camera(ui: &mut egui::Ui, settings: &mut Settings) -> bool {
    let mut changed = false;
    ui.weak(CAMERA);
    let text = "Invert up and down when turning";
    let up = ui.checkbox(&mut settings.invert_drag, text);
    changed |= up.on_hover_text(INVERT_DRAG).changed();
    let text = "Invert the mouse wheel";
    let wheel = ui.checkbox(&mut settings.invert_zoom, text);
    changed |= wheel.on_hover_text(INVERT_ZOOM).changed();
    ui.label("Speed").on_hover_text(SPEEDS);
    let speeds = [
        ("Turn", &mut settings.turn_speed),
        ("Move", &mut settings.move_speed),
        ("Zoom", &mut settings.zoom_speed),
    ];
    egui::Grid::new("camera speeds").show(ui, |ui| {
        for (name, speed) in speeds {
            ui.label(name);
            changed |= percent(ui, speed);
            ui.end_row();
        }
    });
    let normal = [
        settings.turn_speed,
        settings.move_speed,
        settings.zoom_speed,
    ] == [1.0; 3];
    let button = ui.add_enabled(!normal, egui::Button::new("Normal speeds"));
    let button = button.on_disabled_hover_text(NORMAL_ALREADY);
    if button.on_hover_text(SPEEDS).clicked() {
        settings.turn_speed = 1.0;
        settings.move_speed = 1.0;
        settings.zoom_speed = 1.0;
        changed = true;
    }
    changed
}

/// A speed as a percentage, from a quarter to three times as fast. True when
/// it is to be saved.
fn percent(ui: &mut egui::Ui, speed: &mut f32) -> bool {
    let mut shown = (*speed * 100.0).round();
    let slider = egui::Slider::new(&mut shown, 25.0..=300.0);
    let slider = ui.add(slider.step_by(5.0).suffix("%"));
    if slider.changed() {
        *speed = shown / 100.0;
    }
    to_save(&slider)
}

/// Whether a slider's or a field's value is to be saved: once a drag ends,
/// not in every frame of it.
fn to_save(field: &egui::Response) -> bool {
    field.drag_stopped() || (field.changed() && !field.dragged())
}

/// Recording runs, and saving programs by themselves.
fn recording(ui: &mut egui::Ui, settings: &mut Settings) -> bool {
    let mut changed = false;
    let text = "Record every run";
    let every = ui.checkbox(&mut settings.record_every_run, text);
    changed |= every.on_hover_text(EVERY_RUN).changed();
    ui.horizontal_wrapped(|ui| {
        ui.label("Longest recording").on_hover_text(LONGEST);
        let minutes = egui::DragValue::new(&mut settings.longest_recording);
        let minutes = ui.add(minutes.range(1..=120).suffix(" min"));
        changed |= to_save(&minutes.on_hover_text(LONGEST));
    });
    let autosave = settings.autosave_minutes;
    ui.label("Save programs by themselves")
        .on_hover_text(AUTOSAVE);
    ui.horizontal_wrapped(|ui| {
        let choices = [
            (0, "Never"),
            (1, "Every minute"),
            (2, "Every 2 minutes"),
            (5, "Every 5 minutes"),
            (10, "Every 10 minutes"),
        ];
        for (this, name) in choices {
            ui.radio_value(&mut settings.autosave_minutes, this, name)
                .on_hover_text(AUTOSAVE);
        }
    });
    changed |= settings.autosave_minutes != autosave;
    changed
}

/// A small square in the style's colours and its name. True when clicked.
fn style_choice(ui: &mut egui::Ui, theme: Theme, chosen: bool) -> bool {
    ui.horizontal(|ui| {
        let size = egui::vec2(16.0, 16.0);
        let (rect, square) = ui.allocate_exact_size(size, egui::Sense::click());
        let (panel, accent) = theme.swatch();
        let painter = ui.painter();
        painter.rect_filled(rect, 3.0, panel);
        let border = egui::Stroke::new(2.0, accent);
        painter.rect_stroke(rect, 3.0, border, egui::StrokeKind::Inside);
        let name = ui.add(egui::Button::selectable(chosen, theme.name()));
        let name = name.on_hover_text(theme.hint());
        square.on_hover_text(theme.hint()).clicked() || name.clicked()
    })
    .inner
}

/// The units of angles.
fn units(ui: &mut egui::Ui, settings: &mut Settings) -> bool {
    let angles = settings.angles;
    ui.horizontal_wrapped(|ui| {
        ui.label("Angles").on_hover_text(ANGLES);
        ui.radio_value(&mut settings.angles, Angles::Degrees, "Degrees");
        ui.radio_value(&mut settings.angles, Angles::Radians, "Radians");
    });
    settings.angles != angles
}

/// Whether the app looks for new versions, and a button to look now.
fn updates(ui: &mut egui::Ui, settings: &mut Settings, updater: &mut Updater) -> bool {
    let mut changed = false;
    if update::enabled() {
        ui.horizontal_wrapped(|ui| {
            let text = "Check for updates";
            let check = ui.checkbox(&mut settings.check_for_updates, text);
            changed |= check.on_hover_text(UPDATES).changed();
            if ui
                .add_enabled(!updater.busy(), egui::Button::new("Check now"))
                .on_disabled_hover_text("Busy with an update")
                .clicked()
            {
                updater.check(false);
            }
        });
        if !updater.status.is_empty() {
            ui.label(&updater.status);
        }
    } else {
        ui.weak(DEVELOPMENT);
    }
    changed
}

/// The chosen AI, and a button that opens the AI settings.
fn ai(ui: &mut egui::Ui, settings: &Settings, open: &mut bool) {
    ui.horizontal_wrapped(|ui| {
        ui.label(format!("Chosen: {}", settings.ai.label()));
        if ui.button("AI settings…").on_hover_text(AI).clicked() {
            *open = true;
            crate::dock::bring_to_front(ui.ctx(), "AI settings");
        }
    });
}

/// The chosen Python, and a button that opens the Python setup.
fn python(ui: &mut egui::Ui, settings: &Settings, open: &mut bool) {
    ui.horizontal_wrapped(|ui| {
        let chosen = match settings.python {
            WhichPython::Own => "Robo-Sim's own",
            WhichPython::Computer => "this computer's",
        };
        ui.label(format!("Chosen: {chosen}"));
        if ui.button("Python setup…").on_hover_text(PYTHON).clicked() {
            *open = true;
            crate::dock::bring_to_front(ui.ctx(), "Python setup");
        }
    });
}

/// Where everything is kept, and a button that opens it.
fn folder(ui: &mut egui::Ui, library: &Library) {
    let folder = library.folder().to_string_lossy().into_owned();
    ui.horizontal_wrapped(|ui| {
        ui.monospace(&folder).on_hover_text(FOLDER);
        if ui.button("Open").on_hover_text(FOLDER).clicked() {
            update::open_page(&folder);
        }
    });
}

/// The namespace of topics and the addresses kept for real robots.
fn real_robots(ui: &mut egui::Ui, settings: &mut Settings, real: &mut RealWindow) -> bool {
    let mut changed = false;
    ui.horizontal_wrapped(|ui| {
        ui.label("Namespace").on_hover_text(NAMESPACE);
        let field = egui::TextEdit::singleline(&mut settings.namespace);
        let field = field.hint_text("none");
        let field = ui.add_sized([200.0, 20.0], field);
        text_menu::menu(&field, true);
        changed |= field.changed();
    });
    ui.label("Addresses").on_hover_text(ADDRESSES);
    let mut forget = None;
    let kept: Vec<_> = (settings.addresses.iter())
        .filter(|(_, address)| !address.trim().is_empty())
        .collect();
    if kept.is_empty() {
        ui.weak("None yet. The address is kept when you connect to a robot.");
    }
    egui::Grid::new("addresses").show(ui, |ui| {
        for (robot, address) in kept {
            ui.label(robot.replace('_', " "));
            ui.monospace(address);
            if ui.small_button("Forget").on_hover_text(FORGET).clicked() {
                forget = Some(robot.clone());
            }
            ui.end_row();
        }
    });
    if let Some(robot) = forget {
        settings.addresses.remove(&robot);
        changed = true;
    }
    let open_real = ui.button("Real robot window…");
    if open_real.on_hover_text(ADDRESSES).clicked() {
        real.connect_to();
    }
    changed
}

/// The welcome window and the list of recent robots and scenes.
fn start(ui: &mut egui::Ui, settings: &mut Settings, welcome_now: &mut bool) -> bool {
    let mut changed = false;
    let mut welcome = !settings.welcomed;
    ui.horizontal_wrapped(|ui| {
        let at_start = "Show the welcome window at start";
        let check = ui.checkbox(&mut welcome, at_start);
        if check.on_hover_text(WELCOME).changed() {
            settings.welcomed = !welcome;
            changed = true;
        }
        *welcome_now = ui.button("Show it now").clicked();
    });
    let recent: Vec<String> = (settings.recent.iter())
        .map(|(robot, scene)| format!("{} in {}", label(robot), label(scene)))
        .collect();
    ui.label("Recent robots and scenes").on_hover_text(RECENT);
    if recent.is_empty() {
        ui.weak("None yet.");
    } else {
        ui.weak(recent.join(", "));
        if ui.button("Clear the list").on_hover_text(RECENT).clicked() {
            settings.recent.clear();
            changed = true;
        }
    }
    changed
}

/// Puts the chosen groups of settings back as they were when the app was
/// new, after asking to be sure. The settings as they were are kept beside
/// them first. Returns whether they changed.
fn reset(ui: &mut egui::Ui, library: &Library, settings: &mut Settings, what: &mut Reset) -> bool {
    ui.weak(RESET);
    let choices = [
        (
            &mut what.look,
            "Look and layout",
            "Style, text size, graphics, battery saver, camera, units, panels and windows",
        ),
        (
            &mut what.lists,
            "Recent lists",
            "The recent robots, scenes and folders, and the robot and scene to start with",
        ),
        (
            &mut what.real,
            "Real robots",
            "The namespace and the addresses kept for real robots",
        ),
        (
            &mut what.programs,
            "AI and Python",
            "Which AI and which Python are used. Keys are not deleted",
        ),
        (
            &mut what.sources,
            "Live sources",
            "The webcams and other sources that sensors take their measurements from",
        ),
        (
            &mut what.recording,
            "Recording and programs",
            "Record every run, the longest recording, and saving programs by themselves",
        ),
        (
            &mut what.welcome,
            "Welcome window",
            "Shows the first steps again at the next start",
        ),
    ];
    for (on, name, about) in choices {
        ui.checkbox(on, name).on_hover_text(about);
    }
    let any = what.look || what.lists || what.real || what.programs;
    let any = any || what.sources || what.recording || what.welcome;
    if !what.asking {
        let button = ui.add_enabled(any, egui::Button::new("Reset the chosen settings…"));
        if button
            .on_disabled_hover_text("Choose at least one")
            .clicked()
        {
            what.asking = true;
        }
        return false;
    }
    ui.colored_label(
        crate::theme::orange(),
        "This cannot be undone from the app. Reset?",
    );
    ui.weak(format!(
        "The settings as they are now are kept as {BEFORE_RESET}."
    ));
    let mut changed = false;
    ui.horizontal(|ui| {
        if ui.button("Yes, reset").clicked() {
            let folder = library.folder();
            let kept = std::fs::copy(folder.join("settings.toml"), folder.join(BEFORE_RESET));
            if let Err(e) = kept {
                warn!("The settings could not be kept before the reset: {e}");
            }
            put_back(ui.ctx(), settings, what);
            what.asking = false;
            changed = true;
        }
        if ui.button("Cancel").clicked() {
            what.asking = false;
        }
    });
    changed
}

/// Puts the chosen groups back as they are in a new app.
fn put_back(ctx: &egui::Context, settings: &mut Settings, what: &Reset) {
    let new = Settings::default();
    if what.look {
        settings.theme = new.theme;
        settings.graphics = new.graphics;
        settings.angles = new.angles;
        settings.panel_width = new.panel_width;
        settings.panel_hidden = new.panel_hidden;
        settings.toolbar_folded = new.toolbar_folded;
        settings.toolbar_hidden = new.toolbar_hidden;
        settings.ui_scale = new.ui_scale;
        settings.invert_drag = new.invert_drag;
        settings.invert_zoom = new.invert_zoom;
        settings.turn_speed = new.turn_speed;
        settings.move_speed = new.move_speed;
        settings.zoom_speed = new.zoom_speed;
        settings.frame_limit = new.frame_limit;
        settings.slow_in_background = new.slow_in_background;
        set_theme(ctx, settings.theme);
        crate::dock::reset_layout();
    }
    if what.lists {
        settings.recent = new.recent;
        settings.recent_folders = new.recent_folders;
        settings.last_robot = new.last_robot;
        settings.last_scene = new.last_scene;
    }
    if what.real {
        settings.namespace = new.namespace;
        settings.addresses = new.addresses;
        settings.recent_addresses = new.recent_addresses;
    }
    if what.programs {
        settings.ai = new.ai;
        settings.python = new.python;
    }
    if what.sources {
        settings.live_sources = new.live_sources;
    }
    if what.recording {
        settings.record_every_run = new.record_every_run;
        settings.longest_recording = new.longest_recording;
        settings.autosave_minutes = new.autosave_minutes;
    }
    if what.welcome {
        settings.welcomed = new.welcomed;
    }
}

/// Start fresh: everything. Asks to be sure, with where everything goes,
/// and then the app quits: [`after_quit`] moves the files and starts the app
/// again. True when the app is to quit now.
fn fresh(ui: &mut egui::Ui, library: &Library, what: &mut Fresh, blocked: Option<&str>) -> bool {
    ui.add_space(12.0);
    ui.separator();
    ui.label(RichText::new("Start fresh: everything").strong());
    ui.weak(FRESH);
    let keep = "Keep Robo-Sim's own Python (saves a big download)";
    let check = ui.checkbox(&mut what.keep_python, keep);
    check.on_hover_text(KEEP_PYTHON);
    if what.asking.is_none() {
        let button = ui.add_enabled(blocked.is_none(), egui::Button::new("Start fresh…"));
        let why = blocked.unwrap_or_default();
        if button.on_disabled_hover_text(why).clicked() {
            what.asking = Some(crate::library::backup_folder(library.folder()));
            what.typed.clear();
        }
        if let Some(why) = blocked {
            ui.weak(why);
        }
        return false;
    }
    ui.colored_label(crate::theme::orange(), SURE);
    if let Some(backup) = &what.asking {
        ui.monospace(backup.display().to_string());
    }
    ui.label("Type RESET to be sure.");
    let field = egui::TextEdit::singleline(&mut what.typed);
    let field = field.hint_text("RESET");
    let field = ui.add_sized([120.0, 20.0], field);
    text_menu::menu(&field, true);
    if let Some(why) = blocked {
        ui.weak(why);
    }
    let sure = what.typed.trim() == "RESET" && blocked.is_none();
    let mut go = false;
    ui.horizontal(|ui| {
        let button = egui::Button::new("Move everything and start again");
        let button = ui.add_enabled(sure, button);
        go = button.on_disabled_hover_text(RESET_FIRST).clicked();
        if ui.button("Cancel").clicked() {
            what.asking = None;
        }
    });
    if go && let Some(backup) = what.asking.take() {
        *locked(&WANTED) = Some((backup, what.keep_python));
        what.typed.clear();
        return true;
    }
    false
}

/// The note after Start fresh: where everything went, with a button that
/// opens it, and what went wrong. True once it was closed.
fn note(ctx: &egui::Context, (backup, error): &(Option<PathBuf>, Option<String>)) -> bool {
    let mut open = true;
    let mut closed = false;
    egui::Window::new("Started fresh")
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::RIGHT_BOTTOM, [-16.0, -16.0])
        .show(ctx, |ui| {
            ui.set_max_width(360.0);
            if let Some(backup) = backup {
                ui.label("Robo-Sim is as new. Everything you had is kept in:");
                let folder = backup.to_string_lossy();
                ui.monospace(&*folder);
                if ui.button("Open folder").clicked() {
                    update::open_page(&folder);
                }
            }
            if let Some(error) = error {
                ui.colored_label(crate::theme::orange(), error.as_str());
            }
            closed = ui.button("Close").clicked();
        });
    !open || closed
}

/// After the app closed: when Start fresh was asked for, moves everything in
/// the data `folder` into the backup, and starts the app again, which is
/// then as new.
pub fn after_quit(folder: &Path) {
    let Some((backup, keep_python)) = locked(&WANTED).take() else {
        return;
    };
    let own = crate::pyenv::env_dir(folder);
    let own = own.parent().and_then(Path::file_name);
    let keep: Vec<&OsStr> = own.filter(|_| keep_python).into_iter().collect();
    let (backup, error) = match crate::library::move_all(folder, &backup, &keep) {
        Ok((backup, stayed)) if stayed.is_empty() => (Some(backup), None),
        Ok((backup, stayed)) => {
            let error = format!("{STAYED} {}", stayed.join(", "));
            (Some(backup), Some(error))
        }
        Err(e) => (None, Some(format!("Nothing was moved: {e:#}"))),
    };
    if let Err(e) = start_again(folder, backup.as_deref(), error.as_deref()) {
        eprintln!("Start Robo-Sim again: it did not start by itself: {e}");
    }
}

/// Starts the app again on the data `folder`, telling it where everything
/// went and what went wrong. On macOS the app is a bundle, started by open.
fn start_again(folder: &Path, backup: Option<&Path>, error: Option<&str>) -> std::io::Result<()> {
    let mut args: Vec<OsString> = vec!["--data".into(), folder.into()];
    if let Some(backup) = backup {
        args.push("--fresh-from".into());
        args.push(backup.into());
    }
    if let Some(error) = error {
        args.push("--fresh-error".into());
        args.push(error.into());
    }
    let exe = std::env::current_exe()?;
    let bundle = exe
        .ancestors()
        .find(|p| p.extension().is_some_and(|e| e == "app"));
    let mut command = match bundle {
        Some(app) if cfg!(target_os = "macos") => {
            let mut open = Command::new("/usr/bin/open");
            open.arg("-n").arg(app).arg("--args");
            open
        }
        _ => Command::new(&exe),
    };
    command.args(&args).spawn().map(drop)
}

fn heading(ui: &mut egui::Ui, text: &str) {
    ui.add_space(6.0);
    ui.label(RichText::new(text).strong());
}
