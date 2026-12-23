//! The control panel on the left.

use crate::editor::Editor;
use crate::graphs::Graphs;
use crate::importer::Importer;
use crate::library::{Angles, Graphics, Library, Settings, Theme, id, label};
use crate::real::{Purpose, RealWindow};
use crate::session::Session;
use crate::shop::Shop;
use crate::theme::{blue, green, orange, red, rgb, set_theme, themed};
use crate::update::{self, Updater};
use crate::view::{ADD_STOP, AIM, SEND};
use crate::view::{Pace, Shapes};
use crate::voice::{self, Voice};
use crate::{Options, Show, restart};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::{Color32, RichText};
use robo_brain::{GridMap, State};
use robo_models::export::Format;
use robo_msgs::RobotKind;
use robo_sim::Scene;
use robo_sim::suite::{Goal, Hand};
use std::path::{Path, PathBuf};
use std::time::Duration;

pub const PANEL_WIDTH: f32 = 310.0;
/// Of the menu bar above everything, and the status bar below.
pub const MENU_HEIGHT: f32 = 30.0;
pub const STATUS_HEIGHT: f32 = 28.0;

/// The colours of the "built with" badges, as on the project page.
const RUST: Color32 = rgb(0xCE, 0x42, 0x2B);
const BEVY: Color32 = rgb(0x23, 0x23, 0x26);
const EGUI: Color32 = rgb(0x4B, 0x6E, 0xAF);
const RAPIER: Color32 = rgb(0x2F, 0x85, 0x5A);
const ZENOH: Color32 = rgb(0x0A, 0x5B, 0xAA);

/// The scenes that come with the app as examples, apart from the empty floor.
pub const SAMPLES: [&str; 7] = [
    "warehouse",
    "workcell",
    "office",
    "home",
    "hospital",
    "factory",
    "drone_course",
];

#[derive(Resource)]
pub struct Files(pub Library, pub Settings);

pub fn style(mut contexts: EguiContexts, files: Res<Files>) -> Result {
    let ctx = contexts.ctx_mut()?;
    set_theme(ctx, files.1.theme);
    ctx.global_style_mut(|s| {
        s.spacing.item_spacing = egui::vec2(8.0, 7.0);
        s.spacing.button_padding = egui::vec2(10.0, 5.0);
        s.spacing.slider_width = 150.0;
    });
    Ok(())
}

#[allow(clippy::too_many_arguments)] // one for each thing the panel changes
pub fn panel(
    mut contexts: EguiContexts,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    mut show: ResMut<Show>,
    mut files: ResMut<Files>,
    mut updater: ResMut<Updater>,
    mut shop: ResMut<Shop>,
    mut editor: ResMut<Editor>,
    mut graphs: ResMut<Graphs>,
    mut real: ResMut<RealWindow>,
    mut importer: ResMut<Importer>,
    mut voice: ResMut<Voice>,
    mut exit: MessageWriter<AppExit>,
    pace: Res<Pace>,
    shapes: Res<Shapes>,
) -> Result {
    // The graphs name their angles in the chosen unit.
    if session.angles != files.1.angles {
        session.angles = files.1.angles;
    }
    let ctx = contexts.ctx_mut()?;
    // Space stops the robot. It must not also press the button that has the
    // focus, which may be the one that starts it.
    let focused = ctx.memory(|m| m.focused());
    if focused.is_some_and(|id| egui::TextEdit::load_state(ctx, id).is_none()) {
        ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Space));
    }
    let mut root = egui::Ui::new(
        ctx.clone(),
        "window".into(),
        egui::UiBuilder::new()
            .layer_id(egui::LayerId::background())
            .max_rect(ctx.viewport_rect()),
    );
    let mut quit = false;
    egui::Panel::top("menu")
        .exact_size(MENU_HEIGHT)
        .show(&mut root, |ui| {
            egui::MenuBar::new().ui(ui, |ui| {
                let mut menus = Menus {
                    session: &mut session,
                    options: &mut options,
                    show: &mut show,
                    files: &mut files,
                    shop: &mut shop,
                    editor: &mut editor,
                    graphs: &mut graphs,
                    real: &mut real,
                    importer: &mut importer,
                    voice: &mut voice,
                };
                quit = menus.ui(ui);
                quit |= crate::chrome::bar(ui, &mut show);
            });
        });
    if quit {
        exit.write(AppExit::Success);
    }
    egui::Panel::bottom("status bar")
        .exact_size(STATUS_HEIGHT)
        .show(&mut root, |ui| status_bar(ui, &session, files.1.angles));
    edit_bar(ctx, &mut session, &mut options, &mut editor, &show);
    egui::Panel::left("panel")
        .exact_size(PANEL_WIDTH)
        .resizable(false)
        .show(&mut root, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.add_space(6.0);
                update_banner(ui, &mut updater, &files.0, &mut exit);
                ui.add_enabled_ui(!editor.open, |ui| {
                    where_it_runs(ui, &mut session, &options, &mut real);
                });
                ui.add_space(4.0);
                what(ui, &mut session, &mut options, &mut files);
                ui.separator();
                controls(ui, &mut session, &options, editor.open);
                if !editor.open {
                    goal(ui, &mut session, &mut options, files.1.angles);
                    if session.can_move() {
                        voice::panel_ui(ui, &mut voice, &session);
                    }
                }
                if !editor.open && !session.is_arm() && session.cfg.lidar().is_some() {
                    ui.separator();
                    let open = std::mem::take(&mut show.open_map).then_some(true);
                    egui::CollapsingHeader::new(RichText::new("Map").strong())
                        .open(open)
                        .show(ui, |ui| {
                            map_tools(ui, &mut session, &mut options, &mut files, &mut importer);
                        });
                }
                ui.separator();
                status(ui, &session, files.1.angles);
                ui.separator();
                ui.add_enabled_ui(!editor.open, |ui| {
                    real_robot(ui, &mut session, &mut options, &mut real);
                });
            });
        });
    if show.keys {
        let mut open = true;
        egui::Window::new("Keyboard shortcuts")
            .open(&mut open)
            .resizable(false)
            .default_pos([PANEL_WIDTH + 20.0, MENU_HEIGHT + 60.0])
            .show(ctx, shortcuts);
        show.keys = open;
    }
    // Where dialogs first open: in the middle of the view, beside the panel.
    let middle = ctx.content_rect().center() + egui::vec2(PANEL_WIDTH / 2.0, 0.0);
    if show.about {
        let mut open = true;
        egui::Window::new("About Robo-Sim")
            .open(&mut open)
            .resizable(false)
            .collapsible(false)
            .pivot(egui::Align2::CENTER_CENTER)
            .default_pos(middle)
            .show(ctx, |ui| {
                credits(ui);
                updates(ui, &mut updater, &mut files);
                performance(ui, &pace, &shapes, &session);
            });
        show.about = open;
    }
    if show.welcome {
        let mut open = true;
        let mut start = None;
        egui::Window::new("Welcome to Robo-Sim")
            .open(&mut open)
            .resizable(false)
            .collapsible(false)
            .pivot(egui::Align2::CENTER_CENTER)
            .default_pos(middle)
            .show(ctx, |ui| start = welcome(ui, &files.1.recent));
        let chosen = start.is_some();
        match start {
            Some(Start::Try(robot, scene)) => {
                let find =
                    |all: &[PathBuf], name: &str| all.iter().find(|f| id(f) == name).cloned();
                let found = (find(&files.0.robots, robot), find(&files.0.scenes, scene));
                match found {
                    (Some(r), Some(s)) => use_pair(r, s, &mut session, &mut options, &mut files),
                    _ => {
                        let text = format!("{robot} or {scene} is not in the data folder.");
                        session.error = Some(text);
                    }
                }
            }
            Some(Start::Recent(robot, scene)) => {
                use_pair(robot, scene, &mut session, &mut options, &mut files)
            }
            Some(Start::Edit) => editor.start(&mut session, &mut options),
            Some(Start::Program) => show.program = true,
            Some(Start::Real) => real.show(Purpose::Drive),
            Some(Start::Close) | None => {}
        }
        if !open || chosen {
            show.welcome = false;
            if !files.1.welcomed {
                files.1.welcomed = true;
                files.0.save_settings(&files.1);
            }
        }
    }
    crate::chrome::edges(ctx, &mut show);
    Ok(())
}

/// What the welcome window was asked for.
enum Start {
    /// A robot and a scene, by their names in the data folder.
    Try(&'static str, &'static str),
    Recent(PathBuf, PathBuf),
    Edit,
    Program,
    Real,
    Close,
}

/// The first steps, on the first start and from the Help menu.
fn welcome(ui: &mut egui::Ui, recent: &[(PathBuf, PathBuf)]) -> Option<Start> {
    ui.set_max_width(460.0);
    let mut start = None;
    ui.label(RichText::new("What would you like to do?").strong());
    ui.add_space(4.0);
    let tasks = [
        (
            "Drive a robot",
            "A wheeled robot in a warehouse. Hold the arrows of the Drive pad, or Ctrl+click \
             on the floor (Cmd+click on a Mac) to send it there.",
            Start::Try("amr", "warehouse"),
        ),
        (
            "Move a robot arm",
            "An arm at a table. Drag its joints or its tool in the arm's picture, or move a box \
             with its gripper.",
            Start::Try("arm6", "workcell"),
        ),
        (
            "Fly a drone",
            "A quadcopter on a course with gates. Click the Places on the left to fly it from \
             gate to gate.",
            Start::Try("quadcopter", "drone_course"),
        ),
        (
            "Build a place",
            "Walls, shelves, people, places to send the robot to, and zones to keep out of.",
            Start::Edit,
        ),
        (
            "Tell it what to do",
            "In words, in Python, or by recording what you show it. Programs run here and on \
             the real robot alike.",
            Start::Program,
        ),
        (
            "Use a real robot",
            "The same brain and programs drive it, slowly at first. Practise with a virtual \
             robot if you have none at hand.",
            Start::Real,
        ),
    ];
    for (head, text, task) in tasks {
        ui.horizontal_top(|ui| {
            let title = RichText::new(head).strong();
            let button = egui::Button::new(title).min_size(egui::vec2(150.0, 30.0));
            if ui.add(button).clicked() {
                start = Some(task);
            }
            ui.add(egui::Label::new(text).wrap());
        });
        ui.add_space(2.0);
    }
    let recent: Vec<_> = (recent.iter())
        .filter(|(r, s)| r.exists() && s.exists())
        .collect();
    if !recent.is_empty() {
        ui.add_space(6.0);
        ui.label(RichText::new("Recent").strong());
        ui.horizontal_wrapped(|ui| {
            for (robot, scene) in recent {
                let name = format!("{} in {}", label(robot), label(scene));
                if ui.button(name).clicked() {
                    start = Some(Start::Recent(robot.clone(), scene.clone()));
                }
            }
        });
    }
    ui.add_space(6.0);
    ui.weak(TIPS);
    ui.add_space(4.0);
    if ui.button("Close").clicked() {
        start = Some(Start::Close);
    }
    start
}

const TIPS: &str = "Drag to turn the view, with Shift to move it, and scroll to zoom. Help > \
                    User guide explains everything, and Help > Welcome shows this again.";

/// Simulates this robot in this scene, and remembers them as recent.
fn use_pair(
    robot: PathBuf,
    scene: PathBuf,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
) {
    if options.edited.is_some() {
        session.error = Some(EDITED.into());
        return;
    }
    options.robot = robot;
    options.scene = scene;
    options.replay = None;
    session.mission.clear();
    restart(session, options);
    if let Some(arm) = session.arm {
        options.tool = arm.tool;
    }
    remember(files, options);
}

const EDITED: &str = "The scene has changes. Save or discard them in the scene editor first.";

/// Keeps the robot and scene at the top of the recent ones.
fn remember(files: &mut Files, options: &Options) {
    let pair = (options.robot.clone(), options.scene.clone());
    let recent = &mut files.1.recent;
    recent.retain(|p| *p != pair);
    recent.insert(0, pair);
    recent.truncate(6);
    files.0.save_settings(&files.1);
}

/// One switch between the simulation and the real robot, and what runs where.
fn where_it_runs(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &Options,
    real: &mut RealWindow,
) {
    let here = !session.is_real();
    let half = egui::vec2((ui.available_width() - 8.0) / 2.0, 26.0);
    ui.horizontal(|ui| {
        let sim = ui.add(egui::Button::selectable(here, "Simulation").min_size(half));
        if sim.on_hover_text(SIMULATION).clicked() && !here {
            restart(session, options);
        }
        let robot = ui.add(egui::Button::selectable(!here, "Real robot").min_size(half));
        if robot.on_hover_text(REAL_ROBOT).clicked() && here {
            real.show(Purpose::Drive);
        }
    });
    ui.weak(match session.real_robot() {
        None => RUNS_HERE,
        Some(_) if session.is_practice() => RUNS_VIRTUAL,
        Some(_) => RUNS_REAL,
    });
}

const SIMULATION: &str = "Everything runs in this app. Choosing it disconnects a real robot.";
const REAL_ROBOT: &str = "Connects step by step, and tests the mission first.";
const RUNS_HERE: &str = "The robot, its sensors and its brain all run in this app.";
const RUNS_VIRTUAL: &str = "A virtual robot runs beside the app. The brain drives it over the \
                            network, as it would a real one.";
const RUNS_REAL: &str = "The brain runs in this app and drives the robot over the network. The \
                         view shows what the robot measures.";

/// Who made the app and with what, from Help > About Robo-Sim.
fn credits(ui: &mut egui::Ui) {
    ui.heading(version());
    ui.label("Simulate your robot, then run the same mission on the real one.");
    ui.add_space(8.0);
    ui.horizontal_wrapped(|ui| {
        badge(ui, "Rust", RUST, "https://www.rust-lang.org/");
        badge(ui, "Bevy", BEVY, "https://bevy.org/");
        badge(ui, "egui", EGUI, "https://www.egui.rs/");
        badge(ui, "Rapier", RAPIER, "https://rapier.rs/");
        badge(ui, "Zenoh", ZENOH, "https://zenoh.io/");
    });
    ui.add_space(8.0);
    ui.label("By Javad Mazyar");
    ui.hyperlink("https://github.com/jmazyar/Robo-Sim");
}

/// How much the app does now, to see what costs the most.
fn performance(ui: &mut egui::Ui, pace: &Pace, shapes: &Shapes, session: &Session) {
    let simulation = if session.is_real() {
        "Off: the real robot is shown"
    } else if session.paused {
        "Paused"
    } else if session.rests() {
        "Resting, as nothing moves"
    } else {
        "Running"
    };
    let triangles = match shapes.detailed {
        d if d > shapes.triangles => format!("{} (the models have {d})", shapes.triangles),
        _ => shapes.triangles.to_string(),
    };
    let shared = format!(
        "{} meshes and {} paints for {} shapes",
        shapes.meshes, shapes.paints, shapes.count
    );
    ui.add_space(8.0);
    egui::CollapsingHeader::new("Performance").show(ui, |ui| {
        egui::Grid::new("performance").show(ui, |ui| {
            let rows = [
                ("Frames drawn", format!("{} a second", pace.per_second)),
                ("Simulation", simulation.to_owned()),
                ("Triangles", triangles),
                ("Shared", shared),
            ];
            for (name, value) in rows {
                ui.label(name);
                ui.label(value);
                ui.end_row();
            }
        });
    });
}

/// A "built with" sign like the badges on the project page, which opens `url`.
fn badge(ui: &mut egui::Ui, name: &str, colour: Color32, url: &str) {
    let font = egui::FontId::proportional(12.0);
    let white = Color32::WHITE;
    let painter = ui.painter();
    let head = painter.layout_no_wrap("built with".into(), font.clone(), white);
    let tail = painter.layout_no_wrap(name.into(), font, white);
    let pad = egui::vec2(6.0, 3.0);
    let split = head.size().x + 2.0 * pad.x;
    let width = split + tail.size().x + 2.0 * pad.x;
    let size = egui::vec2(width, head.size().y + 2.0 * pad.y);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
    let painter = ui.painter();
    let round = egui::CornerRadius::same(3);
    painter.rect_filled(rect, round, Color32::from_gray(85));
    let right = rect.with_min_x(rect.min.x + split);
    painter.rect_filled(right, round, colour);
    // Square where the two halves meet.
    let seam = right.with_max_x(right.min.x + 3.0);
    painter.rect_filled(seam, egui::CornerRadius::ZERO, colour);
    painter.galley(rect.min + pad, head, white);
    painter.galley(right.min + pad, tail, white);
    if response
        .on_hover_cursor(egui::CursorIcon::PointingHand)
        .on_hover_text(url)
        .clicked()
    {
        update::open_page(url);
    }
}

/// Everything the menus change.
struct Menus<'a> {
    session: &'a mut Session,
    options: &'a mut Options,
    show: &'a mut Show,
    files: &'a mut Files,
    shop: &'a mut Shop,
    editor: &'a mut Editor,
    graphs: &'a mut Graphs,
    real: &'a mut RealWindow,
    importer: &'a mut Importer,
    voice: &'a mut Voice,
}

/// A menu entry with its key.
fn entry(ui: &mut egui::Ui, enabled: bool, text: &str, key: &str) -> bool {
    let button = egui::Button::new(text).shortcut_text(key);
    let clicked = ui.add_enabled(enabled, button).clicked();
    if clicked {
        ui.close();
    }
    clicked
}

/// A menu entry that says what it does when the pointer rests on it.
fn tip(ui: &mut egui::Ui, enabled: bool, text: &str, hover: &str) -> bool {
    let item = ui.add_enabled(enabled, egui::Button::new(text));
    let clicked = item.on_hover_text(hover).clicked();
    if clicked {
        ui.close();
    }
    clicked
}

const VOICE: &str = "Speak to the robot, and what to install for it";
const AI_SETTINGS: &str = "Which AI writes programs, answers about runs and drives: a service on \
                           the internet, or a model on this computer";
const GET_ROBOTS: &str = "Robots from many makers, ready to use";
const IMPORT: &str = "Step by step: a robot or scene file, a ROS map, or a robot on the network. \
                      A 3D model for the scene: Add a 3D model…";
const ADD_MODEL: &str = "Put a part or a machine into the scene: an STL, OBJ or DAE file, or a \
                         part from a CAD program saved as STL. You can also drop the file on \
                         the window.";
const EXPORTS: &str = "It goes into a new folder in exports, in the data folder, with a \
                       README.txt that says how to open it.";
const RELOAD: &str = "Read the data folder again, after you change files in it";
const DATA: &str = "Where your robots, scenes, maps, programs and exports are kept";
const WATCH: &str = "Only watch what a real robot senses. It does not drive.";
const DRIVE: &str = "Test the mission in the simulation, then let the real robot drive";
const READ: &str = "Make a robot file from what a ROS 2 robot tells about itself";
const PAD: &str = "Drive it by hand, with buttons or keys";
const ARM: &str = "Drag the arm's tip, or turn its joints, by hand";
const FAULTS_TIP: &str = "Make the simulated robot as imperfect as a real one";
const EDIT_SCENE: &str = "Add walls, things and places, and save the scene";
const MAPS: &str = "Drive around so the robot maps the place, then keep the map as a scene";
const PROGRAM: &str = "Give it a mission in plain words, or write or record a Python program";
const MAP_PLACE: &str = "Step by step: map a real place with the robot, and make a scene of it";
const SETTINGS: &str = "Theme, graphics, updates, data folder and robot addresses, in one place";
const RESET_LAYOUT: &str = "Programs, graphs and the terminal go below the 3D view again, and the \
                            other windows float";

/// What each export is for.
fn export_tip(format: Format) -> &'static str {
    match format {
        Format::Gazebo => "The robot and the scene as a world for the Gazebo simulator",
        Format::Mujoco => "The robot and the scene as a file for the MuJoCo simulator",
        Format::Isaac => "The robot and the scene for NVIDIA Isaac Sim, driven over ROS 2",
        Format::Urdf => "URDF files for PyBullet, RViz, Webots, Isaac Sim and others",
    }
}

impl Menus<'_> {
    /// The entry that opens the wizard that adds a 3D model to the scene.
    fn add_model(&mut self, ui: &mut egui::Ui) {
        let real = self.session.is_real();
        let item = ui.add_enabled(!real, egui::Button::new("Add a 3D model…"));
        let item = item
            .on_hover_text(ADD_MODEL)
            .on_disabled_hover_text("Disconnect the real robot first.");
        if item.clicked() {
            self.editor.add_model(self.session, self.options);
            ui.close();
        }
    }

    /// Each window that docks, to show or hide it, and the first layout.
    fn windows(&mut self, ui: &mut egui::Ui) {
        let real = self.session.is_real();
        let show = &mut *self.show;
        let windows = [
            (&mut show.program, "Program"),
            (&mut show.missions, "AI missions"),
            (&mut self.graphs.open, "Graphs"),
            (&mut show.terminal, "Terminal"),
            (&mut show.python, "Python setup"),
            (&mut self.shop.open, "Robots"),
            (&mut show.displays, "Displays"),
            (&mut show.sensors, "Sensors"),
            (&mut show.fit, "Choose sensors"),
            (&mut show.properties, "Robot properties"),
            (&mut self.voice.open, "Voice"),
        ];
        for (open, name) in windows {
            ui.checkbox(open, name);
        }
        ui.add_enabled_ui(!real, |ui| ui.checkbox(&mut show.faults, "Faults"));
        ui.separator();
        if tip(ui, true, "Reset layout", RESET_LAYOUT) {
            crate::dock::reset_layout();
        }
    }

    /// Returns whether to quit.
    fn ui(&mut self, ui: &mut egui::Ui) -> bool {
        let mut quit = false;
        let real = self.session.is_real();
        let editing = self.editor.open;
        if !crate::chrome::OWN_BUTTONS {
            ui.add_space(crate::chrome::MAC_BUTTONS);
        }
        if let Some(icon) = crate::icon::texture(ui.ctx()) {
            ui.add(egui::Image::from_texture((
                icon.id(),
                egui::vec2(18.0, 18.0),
            )));
        }
        ui.menu_button("File", |ui| {
            let free = !real && !editing;
            ui.add_enabled_ui(free, |ui| {
                ui.menu_button("Robot", |ui| {
                    let robots = self.files.0.robots.clone();
                    for file in robots {
                        if ui
                            .selectable_label(file == self.options.robot, label(&file))
                            .clicked()
                        {
                            use_robot(file, self.session, self.options, &self.files.0);
                            remember(self.files, self.options);
                            ui.close();
                        }
                    }
                });
                ui.add_enabled_ui(self.options.edited.is_none(), |ui| {
                    ui.menu_button("Scene", |ui| {
                        let scenes = self.files.0.scenes.clone();
                        for file in scenes {
                            if ui
                                .selectable_label(file == self.options.scene, label(&file))
                                .clicked()
                            {
                                let robot = self.options.robot.clone();
                                use_pair(robot, file, self.session, self.options, self.files);
                                ui.close();
                            }
                        }
                    });
                });
            });
            ui.separator();
            if tip(ui, true, "Get robots…", GET_ROBOTS) {
                self.shop.open = true;
            }
            if tip(ui, true, "Import…", IMPORT) {
                self.importer.open = true;
            }
            self.add_model(ui);
            ui.add_enabled_ui(!self.shop.busy(), |ui| {
                ui.menu_button("Export", |ui| {
                    for format in Format::ALL {
                        let hover = format!("{}. {EXPORTS}", export_tip(format));
                        if ui.button(format.name()).on_hover_text(hover).clicked() {
                            self.shop.export(self.options, self.files, format);
                            ui.close();
                        }
                    }
                });
            });
            ui.separator();
            if tip(ui, true, "Open data folder", DATA) {
                update::open_page(&self.files.0.folder().to_string_lossy());
            }
            if tip(ui, true, "Reload files", RELOAD) {
                self.files.0.refresh();
            }
            ui.separator();
            quit = entry(ui, true, "Quit", "");
        });
        ui.menu_button("Robot", |ui| {
            if tip(ui, !editing, "Connect to a real robot…", WATCH) {
                self.real.show(Purpose::Watch);
            }
            if tip(ui, !editing, "Run on the real robot…", DRIVE) {
                self.real.show(Purpose::Drive);
            }
            if tip(ui, !real, "Read from a real robot…", READ) {
                self.importer.read_robot();
            }
            if tip(ui, !editing, "Map a real place…", MAP_PLACE) {
                self.show.mapping = true;
            }
            if real && tip(ui, true, "Disconnect", "Back to the simulation") {
                restart(self.session, self.options);
            }
            ui.separator();
            if entry(ui, true, "Stop", "Space") {
                self.session.stop();
            }
            if tip(ui, !real, "Faults…", FAULTS_TIP) {
                self.show.faults = true;
            }
            let put = !real && !editing && !self.session.is_arm();
            let text = if self.options.place_robot {
                "Click where, drag the way it faces"
            } else {
                "Put it somewhere…"
            };
            let item = ui.add_enabled(put, egui::Button::new(text));
            if item.on_hover_text(PUT).clicked() {
                self.options.place_robot = !self.options.place_robot;
                ui.close();
            }
            let arm = self.session.is_arm();
            if tip(ui, !arm, "Drive pad", PAD) {
                self.show.pad = true;
            }
            if tip(ui, arm, "Move the arm…", ARM) {
                self.show.arm = true;
            }
            if tip(ui, true, "Sensors…", "See what its sensors sense now") {
                self.show.sensors = true;
            }
            if tip(ui, !real, "Choose sensors…", "Add or remove sensors") {
                self.show.fit = true;
            }
            let hover = "Size, speeds and where its sensors are, without editing its file";
            if tip(ui, !real, "Robot properties…", hover) {
                self.show.properties = true;
            }
            if tip(ui, true, "Graphs…", "Live graphs of what the robot does") {
                self.graphs.open = true;
            }
            ui.separator();
            if tip(ui, true, "Get robots…", GET_ROBOTS) {
                self.shop.open = true;
            }
        });
        ui.menu_button("Scene", |ui| {
            let sim = !real && !editing;
            if tip(ui, !real, "Edit scene", EDIT_SCENE) && !editing {
                self.editor.start(self.session, self.options);
            }
            self.add_model(ui);
            let maps = !self.session.is_arm() && self.session.cfg.lidar().is_some();
            if tip(ui, maps && !editing, "Map and make a scene from it", MAPS) {
                self.show.map = true;
                self.show.laser = true;
                self.show.open_map = true;
            }
            ui.separator();
            let paused = self.session.paused;
            if entry(ui, sim, if paused { "Continue" } else { "Pause" }, "P") {
                self.session.paused = !paused;
            }
            if entry(ui, sim && paused, "Step 0.05 s", ".") {
                self.session.step();
            }
            if entry(ui, sim, "Restart", "R") {
                restart(self.session, self.options);
            }
            ui.menu_button("Speed", |ui| {
                for pace in [0.5, 1.0, 2.0, 5.0] {
                    if ui
                        .selectable_label(self.session.pace == pace, format!("{pace}x"))
                        .clicked()
                    {
                        self.session.pace = pace;
                        ui.close();
                    }
                }
            });
        });
        ui.menu_button("Program", |ui| {
            if tip(ui, true, "Tell it what to do…", PROGRAM) {
                self.show.program = true;
            }
            if tip(ui, true, "Voice…", VOICE) {
                self.voice.open = true;
            }
            if tip(ui, true, "AI settings…", AI_SETTINGS) {
                self.show.ai = true;
            }
            let missions = "The robot plans a task in steps and does it, with photos and tests";
            if tip(ui, true, "AI missions…", missions) {
                self.show.missions = true;
            }
            ui.separator();
            let python = "Robo-Sim's own Python, its extras, or this computer's Python";
            if tip(ui, true, "Python setup…", python) {
                self.show.python = true;
            }
            let terminal = "Run commands, such as pip install, with the chosen Python";
            if tip(ui, true, "Terminal…", terminal) {
                self.show.terminal = true;
            }
        });
        ui.menu_button("View", |ui| {
            if entry(ui, true, "Displays…", "") {
                self.show.displays = true;
            }
            ui.checkbox(&mut self.show.laser, "Laser")
                .on_hover_text("What the laser scanner measures");
            ui.checkbox(&mut self.show.map, "Map")
                .on_hover_text("The map that the robot makes or uses");
            ui.checkbox(&mut self.show.path, "Path")
                .on_hover_text("The way the robot plans to go");
            ui.checkbox(&mut self.show.frames, "Frames (tf)")
                .on_hover_text("Arrows that show where each part of the robot is");
            ui.checkbox(&mut self.show.costmaps, "Costmaps and plan")
                .on_hover_text("Areas a real robot's own planner avoids, and the way it plans");
            ui.checkbox(&mut self.show.grid, "Floor grid")
                .on_hover_text("Lines every metre");
            ui.separator();
            ui.label("Graphics");
            let mut graphics = self.files.1.graphics;
            let choices = [
                (Graphics::Light, "Light: least power, no shadows"),
                (Graphics::Full, "Full: shadows and smooth edges"),
            ];
            for (this, name) in choices {
                ui.radio_value(&mut graphics, this, name);
            }
            if graphics != self.files.1.graphics {
                self.files.1.graphics = graphics;
                self.files.0.save_settings(&self.files.1);
            }
            ui.label("Panels");
            let mut theme = self.files.1.theme;
            ui.radio_value(&mut theme, Theme::Dark, "Dark");
            ui.radio_value(&mut theme, Theme::Light, "Light");
            if theme != self.files.1.theme {
                self.files.1.theme = theme;
                self.files.0.save_settings(&self.files.1);
                set_theme(ui.ctx(), theme);
            }
            ui.separator();
            if entry(ui, true, "Zoom to robot", "") {
                self.options.look = true;
            }
            let follow =
                egui::Button::selectable(self.show.follow, "Follow the robot").shortcut_text("F");
            if ui.add(follow).clicked() {
                self.show.follow = !self.show.follow;
                ui.close();
            }
            if entry(ui, true, "Graphs…", "") {
                self.graphs.open = true;
            }
            ui.menu_button("Windows", |ui| self.windows(ui));
            ui.separator();
            if tip(ui, true, "Settings…", SETTINGS) {
                self.show.settings = true;
            }
        });
        ui.menu_button("Help", |ui| {
            if entry(ui, true, "User guide", "") {
                update::open_page("https://github.com/jmazyar/Robo-Sim/blob/main/docs/guide.md");
            }
            if entry(ui, true, "Welcome", "") {
                self.show.welcome = true;
            }
            if entry(ui, true, "Keyboard shortcuts", "") {
                self.show.keys = true;
            }
            ui.separator();
            if entry(ui, true, "About Robo-Sim", "") {
                self.show.about = true;
            }
        });
        quit
    }
}

fn shortcuts(ui: &mut egui::Ui) {
    // A row without a key is a heading.
    let keys = [
        ("Space", "Stop the robot"),
        ("Arrow keys, W A S D", "Drive it by hand"),
        ("Q, E", "Step sideways, if it can"),
        (SEND, "Send it there"),
        (AIM, "Send it there, to face the way dragged"),
        (ADD_STOP, "Add another stop"),
        ("P", "Pause or continue"),
        (".", "One small step while paused"),
        ("R", "Restart"),
        ("F", "Follow the robot with the camera"),
        ("Right drag", "Turn the view"),
        ("Middle drag", "Move the view"),
        ("Wheel", "Zoom"),
        ("Left drag", "Turn the view"),
        ("Shift+left drag", "Move the view"),
        ("", "In the scene editor"),
        ("R", "Turn the chosen thing"),
        ("Ctrl+D", "Copy it"),
        ("Delete", "Remove it"),
        ("Ctrl+Z", "Undo"),
    ];
    egui::Grid::new("keys")
        .num_columns(2)
        .spacing([24.0, 6.0])
        .show(ui, |ui| {
            for (key, what) in keys {
                if key.is_empty() {
                    ui.label(RichText::new(what).strong());
                } else {
                    ui.label(RichText::new(key).monospace().strong());
                    ui.label(what);
                }
                ui.end_row();
            }
        });
}

/// One line at the bottom: where it runs, the time, and how the robot is.
/// The heading shows in the chosen unit.
fn status_bar(ui: &mut egui::Ui, session: &Session, angles: Angles) {
    ui.horizontal_centered(|ui| {
        let (state, color) = state_text(session);
        ui.label(RichText::new(state).strong().color(color));
        ui.separator();
        let place = match session.real_robot() {
            Some(_) if session.is_practice() => "Virtual robot".to_owned(),
            Some(r) => match r.silence {
                None => "Real robot, waiting for it".into(),
                Some(s) if s > 0.5 => format!("Real robot, nothing heard for {s:.0} s"),
                Some(_) => "Real robot".into(),
            },
            None if session.paused => {
                format!("Simulation, paused at {:.1} s", session.sim().time())
            }
            None => format!(
                "Simulation, {:.1} s at {}x",
                session.sim().time(),
                session.pace
            ),
        };
        ui.label(place);
        if let (Some(odom), Some(pose)) = (&session.odom, session.pose()) {
            let [x, y, z] = pose.position.map(|v| tidy(v, 2));
            let [vx, vy, vz] = odom.twist.linear;
            ui.separator();
            ui.label(RichText::new(format!("x {x:.2}  y {y:.2}  z {z:.2} m")).monospace())
                .on_hover_text("Where the robot is, as far as its brain knows");
            ui.separator();
            let heading = angles.text(pose.yaw().to_degrees());
            ui.label(RichText::new(heading).monospace())
                .on_hover_text("Heading");
            ui.separator();
            let speed = (vx * vx + vy * vy + vz * vz).sqrt();
            ui.label(RichText::new(format!("{speed:.2} m/s")).monospace());
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let name = format!("{} in {}", session.cfg.name, session.scene_name);
            ui.add(egui::Label::new(RichText::new(name).weak()).truncate());
        });
    });
}

fn what(ui: &mut egui::Ui, session: &mut Session, options: &mut Options, files: &mut Files) {
    let (mut robot, mut scene) = (None, None);
    let choose = |ui: &mut egui::Ui, all: &[PathBuf], chosen: &Path| {
        let mut new = None;
        egui::ComboBox::from_id_salt(all.first())
            .width(200.0)
            .selected_text(label(chosen))
            .show_ui(ui, |ui| {
                let sample = |f: &&PathBuf| SAMPLES.contains(&id(f).as_str());
                let (samples, own): (Vec<_>, Vec<_>) = all.iter().partition(sample);
                for (group, files) in [("", own), ("Samples", samples)] {
                    if files.is_empty() {
                        continue;
                    }
                    if !group.is_empty() {
                        ui.separator();
                        ui.weak(group);
                    }
                    for file in files {
                        if ui.selectable_label(file == chosen, label(file)).clicked() {
                            new = Some(file.clone());
                        }
                    }
                }
            });
        new
    };
    ui.add_enabled_ui(!session.is_real(), |ui| {
        egui::Grid::new("what").show(ui, |ui| {
            ui.label("Robot");
            robot = choose(ui, &files.0.robots, &options.robot);
            ui.end_row();
            let saved = options.edited.is_none();
            ui.add_enabled_ui(saved, |ui| ui.label("Scene"));
            let hint = "The scene has changes. Save or discard them in the scene editor.";
            ui.add_enabled_ui(saved, |ui| {
                scene = choose(ui, &files.0.scenes, &options.scene);
            })
            .response
            .on_disabled_hover_text(hint);
            ui.end_row();
        });
    });
    if let Some((suite, seed)) = &options.replay {
        ui.weak(format!("Run {seed} of '{}'", suite.name));
    }
    if let Some(robot) = robot {
        use_robot(robot, session, options, &files.0);
        remember(files, options);
    }
    if let Some(scene) = scene {
        let robot = options.robot.clone();
        use_pair(robot, scene, session, options, files);
    }
}

/// Simulates another robot, in a scene that suits it.
pub fn use_robot(robot: PathBuf, session: &mut Session, options: &mut Options, library: &Library) {
    let empty = Scene::load(library.folder().join("scenes/empty.toml"));
    let new = match empty.and_then(|scene| Session::simulate(&robot, &scene)) {
        Ok(new) => new,
        Err(e) => {
            session.error = Some(format!("{e:#}"));
            return;
        }
    };
    options.robot = robot;
    options.replay = None;
    session.mission.clear();
    let sample = |s: &str| SAMPLES.contains(&s);
    let scene = match (new.arm, id(&options.scene).as_str()) {
        // Large arms have no room between the tables.
        (Some(arm), s) if arm.reach > 1.7 && (s == "empty" || sample(s)) => Some("empty"),
        (Some(_), s) if s != "workcell" && sample(s) => Some("workcell"),
        (None, "workcell") => Some("empty"),
        _ => None,
    }
    .filter(|_| options.edited.is_none());
    let found = library
        .scenes
        .iter()
        .find(|s| scene.is_some_and(|name| id(s) == name));
    if let Some(scene) = found {
        options.scene = scene.clone();
    }
    if let Some(arm) = new.arm {
        options.tool = arm.tool;
    }
    restart(session, options);
}

fn controls(ui: &mut egui::Ui, session: &mut Session, options: &Options, editing: bool) {
    let stop = egui::Button::new(
        RichText::new("STOP")
            .strong()
            .size(18.0)
            .color(Color32::WHITE),
    )
    .fill(Color32::from_rgb(190, 40, 40))
    .min_size(egui::vec2(ui.available_width(), 38.0));
    if ui.add(stop).on_hover_text("Space").clicked() {
        session.stop();
    }
    if session.can_land() && ui.button("Land").clicked() {
        session.land();
    }
    if editing {
        ui.label("Close the scene editor to let the robot drive.");
    } else if !session.is_real() {
        ui.horizontal(|ui| {
            if ui
                .button(if session.paused { "Continue" } else { "Pause" })
                .clicked()
            {
                session.paused = !session.paused;
            }
            let step = egui::Button::new("Step");
            let hint = "0.05 seconds. Key: .";
            if ui
                .add_enabled(session.paused, step)
                .on_hover_text(hint)
                .clicked()
            {
                session.step();
            }
            if ui.button("Restart").on_hover_text("R").clicked() {
                restart(session, options);
            }
        });
        ui.horizontal(|ui| {
            ui.label("Speed");
            for pace in [0.5, 1.0, 2.0, 5.0] {
                ui.selectable_value(&mut session.pace, pace, format!("{pace}x"));
            }
        });
    }
    if let Some(error) = session.error.clone() {
        ui.colored_label(red(), error);
        if ui.small_button("Dismiss").clicked() {
            session.error = None;
        }
    }
    if let Some(notice) = session.notice.clone() {
        ui.colored_label(green(), notice);
        if ui.small_button("OK").clicked() {
            session.notice = None;
        }
    }
}

/// Headings show in the chosen unit.
fn goal(ui: &mut egui::Ui, session: &mut Session, options: &mut Options, angles: Angles) {
    if !session.can_move() {
        return;
    }
    if let Some(arm) = session.arm {
        ui.label(RichText::new("Move the tool to").strong());
        ui.weak(format!(
            "Or {SEND} in the view: the tool goes there at the height set here."
        ));
        let [x, y, z] = &mut options.tool;
        ui.add(egui::Slider::new(x, -arm.reach..=arm.reach).text("x  m"));
        ui.add(egui::Slider::new(y, -arm.reach..=arm.reach).text("y  m"));
        ui.add(egui::Slider::new(z, 0.02..=arm.reach).text("z  m"));
        ui.horizontal(|ui| {
            if ui.button("Go").clicked() {
                session.go(options.tool);
            }
            if ui
                .button("Then go")
                .on_hover_text("After what it does now, as the next step of the program")
                .clicked()
            {
                session.go_later(options.tool);
            }
            if ui
                .button("Then straight")
                .on_hover_text("The next step, with the tool along a straight line")
                .clicked()
            {
                let line = options.tool;
                session.then(Goal::Line { line });
            }
        });
        let gripper = matches!(&session.cfg.kind, RobotKind::Arm(a) if a.gripper.is_some());
        if gripper {
            ui.horizontal(|ui| {
                ui.label("Gripper");
                if ui.button("Close").clicked() {
                    session.then(Goal::Hand(Hand::Close));
                }
                if ui.button("Open").clicked() {
                    session.then(Goal::Hand(Hand::Open));
                }
            })
            .response
            .on_hover_text("It takes what is at the tool point. After what it does now.");
        }
        places(ui, session);
        program(ui, session, angles);
    } else {
        ui.label(format!("{SEND} on the floor to send the robot there."))
            .on_hover_text(FACING);
        ui.weak(BY_HAND);
        if matches!(session.cfg.kind, RobotKind::Drone(_)) {
            ui.add(egui::Slider::new(&mut options.height, 0.3..=5.0).text("height  m"))
                .on_hover_text("How high it flies for clicks on the floor");
        }
        places(ui, session);
        mission(ui, session, angles);
    }
}

/// The scene's places. A click sends the robot there; "then" after what it
/// does now.
fn places(ui: &mut egui::Ui, session: &mut Session) {
    if session.places.is_empty() {
        return;
    }
    ui.add_space(4.0);
    ui.label(RichText::new("Places").strong())
        .on_hover_text(PLACES);
    let mut chosen = None;
    ui.horizontal_wrapped(|ui| {
        for place in &session.places {
            let go = ui.button(place.name.as_str()).on_hover_text("Go there now");
            if go.clicked() {
                chosen = Some((place.goal(), false));
            }
            let then = ui.small_button("then").on_hover_text(LATER);
            if then.clicked() {
                chosen = Some((place.goal(), true));
            }
            ui.add_space(6.0);
        }
    });
    match chosen {
        Some((goal, true)) => session.then(goal),
        Some((goal, false)) => session.go_to(goal),
        None => {}
    }
}

const PLACES: &str = "Scene > Edit scene adds them, with Marks > Place. Programs go to them \
                      by name too.";
const LATER: &str = "Go there after what it does now";

const FACING: &str = "With Shift too, it adds a stop. Drag on instead of letting go, to choose the way it faces there.";
const PUT: &str = "Click where the robot is to stand, and drag the way it is to face. It knows where it was put. Hold Shift as you let go to keep that from it, as when somebody carries a real robot away: can it find itself?";
const BY_HAND: &str = "Or drive it with the arrow keys or W A S D, and Q and E to step \
     sideways if it can. A robot with a laser scanner draws a map as it goes: see Map below.";

/// How long the hint on sending the robot stays, after a plain click.
const HINT_TIME: Duration = Duration::from_secs(3);

/// The button for the scene editor, above the view, and a hint after a click
/// on the floor that sent nothing.
fn edit_bar(
    ctx: &egui::Context,
    session: &mut Session,
    options: &mut Options,
    editor: &mut Editor,
    show: &Show,
) {
    let hint = show.click_hint.filter(|at| at.elapsed() < HINT_TIME);
    // In the corner of the 3D view, wherever it is docked.
    let view = crate::dock::view_rect(ctx);
    let corner = view.map_or(egui::pos2(PANEL_WIDTH, MENU_HEIGHT), |view| view.min);
    egui::Area::new("modes".into())
        .fixed_pos(corner + egui::vec2(12.0, 10.0))
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
                egui::Frame::popup(ui.style()).show(ui, |ui| {
                    let button = egui::Button::selectable(editor.open, "Edit scene");
                    let response = ui
                        .add_enabled(!editor.open && !session.is_real(), button)
                        .on_hover_text("Add, move and change the things in the scene.");
                    let response = if editor.open {
                        response.on_disabled_hover_text("The scene editor is open.")
                    } else {
                        response.on_disabled_hover_text("Disconnect the real robot first.")
                    };
                    if response.clicked() {
                        editor.start(session, options);
                    }
                });
                if let Some(at) = hint {
                    egui::Frame::popup(ui.style()).show(ui, |ui| {
                        ui.label(format!(
                            "{SEND} on the floor sends the robot there. A drag turns the view."
                        ));
                    });
                    ctx.request_repaint_after(HINT_TIME.saturating_sub(at.elapsed()));
                }
            });
        });
}

/// Ends the name of a scene that is made from a map.
pub const FROM_MAP: &str = " from its map";

const LOAD_MAP: &str = "A map that a ROS robot drew, such as one from slam_toolbox: choose its \
                        .yaml file. It becomes a scene with walls where the map is occupied.";

/// Saves the map, and makes a scene of it.
fn map_tools(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
    importer: &mut Importer,
) {
    ui.label("Drive the robot around with Ctrl+clicks or the arrow keys. The map grows from what its laser scanner sees.");
    if let Some(real) = session.real_robot() {
        let topic = &session.cfg.topics.map;
        match real.robot_map {
            Some(true) => {
                ui.label(format!(
                    "This is the robot's own map, from '{topic}'. It changes when the robot's map does."
                ));
            }
            Some(false) => {
                let text = "The robot's map has arrived. It is shown once the robot says where it is on it.";
                ui.colored_label(orange(), text);
            }
            None if !topic.is_empty() => {
                ui.weak(format!("Waiting for the robot's own map, on '{topic}'."));
            }
            None => {}
        }
    }
    let file = options.map_file();
    ui.horizontal_wrapped(|ui| {
        let drawn = !session.view.map.is_empty();
        let hint = "In the format of ROS, so that the real robot can start from it and find where it stands";
        if ui
            .add_enabled(drawn, egui::Button::new("Save map"))
            .on_hover_text(hint)
            .clicked()
        {
            session.save_map(file.clone());
        }
        let hint = "A new scene with the walls of the saved map, to practise in the real place";
        let can = drawn || file.exists();
        if ui
            .add_enabled(can, egui::Button::new("Make a scene from it"))
            .on_hover_text(hint)
            .clicked()
        {
            make_scene(session, options, files);
        }
        if !session.is_real() && ui.button("Start again").on_hover_text("R").clicked() {
            restart(session, options);
        }
    });
    if file.exists() {
        ui.weak(format!("Saved map: {}", file.display()));
    }
    ui.horizontal_wrapped(|ui| {
        let load = ui.button("Load a ROS map…");
        if load.on_hover_text(LOAD_MAP).clicked() {
            importer.find_map();
        }
        ui.weak("or drop its .yaml file on the window.");
    });
}

/// Makes a scene from the map that the robot drew now, or else from the saved
/// one, and simulates it. Says why when it cannot, and returns whether it did.
pub fn make_scene(session: &mut Session, options: &mut Options, files: &mut Files) -> bool {
    let file = options.map_file();
    let drawn = !session.view.map.is_empty();
    // What the simulated robot drew now, and not an older file.
    let now = session.drawn_map().filter(|_| drawn);
    if now.is_some() {
        session.save_map(file.clone());
    }
    let result = (|| {
        let map = match now {
            Some(map) => map,
            None if file.exists() => GridMap::load(&file)?,
            None => anyhow::bail!("save the map first"),
        };
        let scene = options.scene()?;
        // "Office from its map 2" is made again as "Office from its map".
        let place = scene.name.split(FROM_MAP).next().unwrap_or_default();
        let name = format!("{place}{FROM_MAP}");
        scene_from_map(&map, &name, scene.start, session, options, files)
    })();
    match result {
        Ok(()) => true,
        Err(e) => {
            session.error = Some(format!("No scene was made: {e:#}"));
            false
        }
    }
}

/// Saves a scene with the walls of `map` in the library, with its own copy of
/// the map, and simulates it.
pub fn scene_from_map(
    map: &GridMap,
    name: &str,
    start: [f32; 3],
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
) -> anyhow::Result<()> {
    let scenes = files.0.folder().join("scenes");
    let (name, id, file) = free_name(name, &scenes, &options.maps);
    let scene = Scene::from_map(map, &name, start);
    anyhow::ensure!(!scene.boxes.is_empty(), "the map has no walls yet");
    crate::editor::save(&scene, &file)?;
    map.save(&options.maps.join(format!("{id}.yaml")))?;
    files.0.refresh();
    let walls = scene.boxes.len();
    if session.is_real() {
        session.notice = Some(format!(
            "The scene '{name}' was saved, with {walls} walls. Choose it after disconnecting."
        ));
        return Ok(());
    }
    options.scene = file;
    options.edited = None;
    options.replay = None;
    restart(session, options);
    session.notice = Some(format!(
        "This is the scene '{name}', made from the map, with {walls} walls."
    ));
    Ok(())
}

/// The name, file name and scene file for a new scene. A number is added to
/// the name when a scene or a map of that name is there already, so that
/// neither is written over.
pub(crate) fn free_name(base: &str, scenes: &Path, maps: &Path) -> (String, String, PathBuf) {
    let mut name = base.to_owned();
    let mut n = 1;
    loop {
        let id = crate::editor::file_name(&name);
        let file = scenes.join(format!("{id}.toml"));
        if !file.exists() && !maps.join(format!("{id}.yaml")).exists() {
            return (name, id, file);
        }
        n += 1;
        name = format!("{base} {n}");
    }
}

/// The steps it was told last, to do them again.
fn mission(ui: &mut egui::Ui, session: &mut Session, angles: Angles) {
    if session.mission.len() < 2 {
        return;
    }
    let arm = session.is_arm();
    let text: Vec<String> = (session.mission.iter())
        .map(|g| step_text(g, arm, angles))
        .collect();
    ui.horizontal_wrapped(|ui| {
        ui.label(format!("Mission: {} steps", text.len()))
            .on_hover_text(text.join(" → "));
        if ui.small_button("Run again").clicked() {
            session.run_mission();
        }
        if ui.small_button("Clear").clicked() {
            session.stop();
            session.mission.clear();
        }
    });
}

fn step_text(goal: &Goal, arm: bool, angles: Angles) -> String {
    match goal {
        Goal::At([x, y, z]) if arm => format!("Go to {x:.2} {y:.2} {z:.2}"),
        Goal::Line { line: [x, y, z] } => format!("Straight to {x:.2} {y:.2} {z:.2}"),
        Goal::At([x, y, _]) => format!("{x:.1} {y:.1}"),
        Goal::Facing {
            at: [x, y, _],
            heading,
        } => format!("{x:.1} {y:.1}, facing {}", angles.text(*heading)),
        Goal::Hand(Hand::Close) => "Close the gripper".into(),
        Goal::Hand(Hand::Open) => "Open the gripper".into(),
    }
}

/// An arm's steps, like the lines of a robot program. Each can be removed.
fn program(ui: &mut egui::Ui, session: &mut Session, angles: Angles) {
    if session.mission.is_empty() {
        return;
    }
    ui.add_space(4.0);
    ui.label(RichText::new("Program").strong());
    let mut remove = None;
    egui::Grid::new("program").show(ui, |ui| {
        for (i, goal) in session.mission.iter().enumerate() {
            ui.label(format!("{}", i + 1));
            ui.label(step_text(goal, true, angles));
            if ui
                .small_button("✖")
                .on_hover_text("Remove this step")
                .clicked()
            {
                remove = Some(i);
            }
            ui.end_row();
        }
    });
    if let Some(i) = remove {
        session.stop();
        session.mission.remove(i);
    }
    ui.horizontal(|ui| {
        if ui.button("Run it").clicked() {
            session.run_mission();
        }
        if ui.button("Clear").clicked() {
            session.stop();
            session.mission.clear();
        }
    });
}

fn state_text(session: &Session) -> (&'static str, Color32) {
    let blue = blue();
    match session.view.state {
        _ if !session.can_move() => ("Listening", blue),
        State::Idle => ("Ready", green()),
        State::Moving => ("Moving", blue),
        State::Reached => ("Goal reached", green()),
        State::Blocked => ("No way to the goal", orange()),
        State::NoSensors => ("No sensor data", orange()),
        State::Locating => ("Finding where it stands", blue),
    }
}

/// Joint angles show in the chosen unit, and joints that slide in metres.
fn status(ui: &mut egui::Ui, session: &Session, angles: Angles) {
    let (text, color) = state_text(session);
    ui.label(RichText::new(text).strong().size(17.0).color(color));
    if let Some(reason) = &session.view.reason {
        ui.colored_label(orange(), reason);
    } else if session.view.state == State::Blocked {
        ui.weak("Is the goal too close to something, or a gap too narrow for this robot?");
    }
    if let Some(status) = session.real_robot().and_then(|r| r.status.as_ref()) {
        ui.colored_label(orange(), status);
    }
    let tips = crate::why::tips(session);
    if !tips.is_empty() {
        ui.label(RichText::new("What to try").strong());
        for tip in tips {
            ui.label(format!("• {tip}"));
        }
    }
    if session.joints.is_empty() {
        return;
    }
    egui::Grid::new("joints")
        .num_columns(2)
        .spacing([24.0, 4.0])
        .show(ui, |ui| {
            for (name, angle) in session.joints.iter().take(8) {
                ui.label(name);
                // Joints that slide are in metres.
                let text = if session.slides(name) {
                    format!("{angle:7.3} m")
                } else {
                    let shown = angles.show(angle.to_degrees());
                    let decimals = angles.decimals() + 1;
                    format!("{shown:7.decimals$} {}", angles.name())
                };
                ui.label(RichText::new(text).monospace());
                ui.end_row();
            }
        });
}

/// Shows a share as percent.
fn percent(v: &mut f64, max: f64) -> egui::Slider<'_> {
    egui::Slider::from_get_set(0.0..=max, |new| {
        if let Some(new) = new {
            *v = new / 100.0;
        }
        *v * 100.0
    })
    .max_decimals(1)
}

/// The inside of the Faults window, which docks.
pub fn faults_tab(
    InMut(ui): InMut<egui::Ui>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
) {
    if session.is_real() {
        ui.label("Faults are for the simulated robot. Disconnect the real robot first.");
        return;
    }
    faults(ui, &mut session, &mut options);
}

/// Makes the simulated robot as imperfect as real ones, or worse: its sensors,
/// its motors, and the connection to it.
fn faults(ui: &mut egui::Ui, session: &mut Session, options: &mut Options) {
    {
        let before = options.faults;
        let f = &mut options.faults;
        ui.weak(FAULTS);
        ui.add_space(4.0);
        ui.strong("Sensors");
        ui.add(egui::Slider::new(&mut f.laser_noise, 0.0..=0.1).text("laser noise  m"))
            .on_hover_text(LASER_NOISE);
        ui.add(percent(&mut f.lost_rays, 50.0).text("lost rays  %"))
            .on_hover_text("Laser beams that come back with nothing");
        ui.add(percent(&mut f.lost_messages, 50.0).text("lost data  %"))
            .on_hover_text("Measurements that never arrive, from any sensor");
        ui.add(egui::Slider::new(&mut f.delay, 0.0..=0.4).text("delay  s"))
            .on_hover_text("How late each measurement arrives");
        ui.add(percent(&mut f.drift, 5.0).text("drift  %"))
            .on_hover_text("How wrong the wheels or feet measure the way");
        ui.add_space(6.0);
        ui.strong("Motors");
        ui.add(egui::Slider::new(&mut f.command_delay, 0.0..=0.5).text("command delay  s"))
            .on_hover_text("How late each command reaches the motors");
        ui.add(egui::Slider::new(&mut f.deadband, 0.0..=0.2).text("slowest speed"))
            .on_hover_text("Slower commands do not move the robot: m/s, and rad/s for turning");
        ui.add(percent(&mut f.slip, 90.0).text("slip  %"))
            .on_hover_text("How much grip the wheels lose on a smooth floor");
        ui.add_space(6.0);
        ui.strong("Connection");
        ui.add(egui::Slider::new(&mut f.outage_every, 0.0..=120.0).text("breaks every  s"))
            .on_hover_text("Nothing is measured and no command arrives while it is broken");
        ui.add(egui::Slider::new(&mut f.outage_for, 0.0..=10.0).text("for  s"))
            .on_hover_text("How long the connection stays broken each time");
        f.outage_for = f.outage_for.min(f.outage_every);
        if ui
            .button("None")
            .on_hover_text("A perfect robot again: no faults")
            .clicked()
        {
            *f = Default::default();
        }
        if *f != before {
            session.set_faults(*f);
        }
    }
}

const FAULTS: &str = "Make the simulation as imperfect as a real robot, to see whether the \
                      mission still works.";
const LASER_NOISE: &str = "How far off each laser distance may be. 0.02 is about 2 cm, like a \
                           cheap laser.";

fn real_robot(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &mut Options,
    real: &mut RealWindow,
) {
    let Some(about) = session.real_robot() else {
        let text = RichText::new("Run on the real robot").strong();
        let button = egui::Button::new(text).min_size(egui::vec2(ui.available_width(), 30.0));
        let hint = "Step by step, or with a virtual robot to practise";
        if ui.add(button).on_hover_text(hint).clicked() {
            real.show(Purpose::Drive);
        }
        return;
    };
    ui.label(
        RichText::new(if session.is_practice() {
            "Virtual robot"
        } else {
            "Real robot"
        })
        .strong(),
    );
    match about.silence {
        None => ui.label("Connected to the network. Waiting for the robot."),
        Some(s) if s > 0.5 => ui.colored_label(red(), format!("Nothing heard for {s:.0} s")),
        Some(_) if about.driving => ui.colored_label(green(), "Receiving data. It may move."),
        Some(_) => ui.colored_label(green(), "Receiving data. It gets no commands yet."),
    };
    // For a robot whose own navigation, such as AMCL, says where it is.
    if !session.cfg.topics.pose.is_empty() {
        let text = if options.place_robot {
            "Click where it stands, and drag the way it faces"
        } else {
            "Tell it where it stands…"
        };
        let hint = "Click where the robot really stands in the view, and drag the way it faces. Its own navigation then starts from there, as with RViz's 2D Pose Estimate.";
        let button = ui.selectable_label(options.place_robot, text);
        if button.on_hover_text(hint).clicked() {
            options.place_robot = !options.place_robot;
        }
    }
    let mut end = false;
    ui.horizontal(|ui| {
        if ui.button("Show the steps").clicked() {
            real.open = true;
        }
        end = ui.button("Disconnect").clicked();
    });
    if end {
        restart(session, options);
    }
}

fn update_banner(
    ui: &mut egui::Ui,
    updater: &mut Updater,
    library: &Library,
    exit: &mut MessageWriter<AppExit>,
) {
    if let Some(launch) = updater.poll() {
        match update::restart(launch) {
            Ok(()) => {
                exit.write(AppExit::Success);
            }
            Err(message) => updater.status = message,
        }
    }
    let Some(release) = updater.release.clone() else {
        return;
    };
    egui::Frame::group(ui.style())
        .fill(themed(rgb(30, 60, 90), rgb(214, 230, 245)))
        .show(ui, |ui| {
            ui.label(RichText::new(format!("Version {} is available", release.version)).strong());
            if updater.busy() {
                ui.label(&updater.status);
                ui.spinner();
            } else {
                ui.horizontal(|ui| {
                    if ui.button("Update").clicked() {
                        updater.install(library.update_dir());
                    }
                    if ui.button("What's new").clicked() {
                        update::open_page(&release.page);
                    }
                    if ui.button("Later").clicked() {
                        updater.release = None;
                    }
                });
            }
        });
}

/// Whether to look for new versions, in Help > About Robo-Sim.
fn updates(ui: &mut egui::Ui, updater: &mut Updater, files: &mut Files) {
    if update::enabled() {
        ui.add_space(8.0);
        if ui
            .checkbox(&mut files.1.check_for_updates, "Check for updates")
            .on_hover_text("Ask GitHub for a newer version each time the app starts")
            .changed()
        {
            files.0.save_settings(&files.1);
        }
        if ui
            .add_enabled(!updater.busy(), egui::Button::new("Check now"))
            .on_hover_text("Ask GitHub now whether a newer version is out")
            .clicked()
        {
            updater.check(false);
        }
        if !updater.status.is_empty() {
            ui.label(&updater.status);
        }
    }
}

/// The app's name and version, or that it is a development build.
fn version() -> String {
    if update::enabled() {
        format!("Robo-Sim {}", env!("CARGO_PKG_VERSION"))
    } else {
        "Robo-Sim, development build".into()
    }
}

/// Rounds to `places` decimals without ever showing "-0".
fn tidy(v: f64, places: i32) -> f64 {
    let scale = 10f64.powi(places);
    (v * scale).round() / scale + 0.0
}
