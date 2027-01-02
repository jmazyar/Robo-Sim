//! The control panel on the left.

use crate::editor::Editor;
use crate::graphs::Graphs;
use crate::importer::Importer;
use crate::library::{Angles, Library, Moved, Settings, Theme, id, label};
use crate::palette::{self, Action, Palette};
use crate::programs::Programs;
use crate::projects::Projects;
use crate::real::{Purpose, RealWindow};
use crate::route::Route;
use crate::session::Session;
use crate::shop::Shop;
use crate::theme::{blue, green, orange, red, rgb, set_theme, themed};
use crate::update::{self, Updater};
use crate::view::{Pace, Shapes, ZOOM_DRAG};
use crate::voice::{self, Voice};
use crate::{Options, Show, restart};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::{Color32, RichText};
use robo_brain::{GridMap, State};
use robo_msgs::RobotKind;
use robo_sim::Scene;
use robo_sim::suite::{Goal, Hand};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

/// The side panel's first width.
pub const PANEL_WIDTH: f32 = 310.0;
/// Of the side panel when it is hidden: a strip with the button that shows
/// it again.
const STRIP_WIDTH: f32 = 26.0;
/// Around the strip's button, so that the button keeps clear of the strip's
/// edge, which is dragged.
const STRIP_MARGIN: egui::Margin = egui::Margin::symmetric(2, 2);
/// How narrow and how wide the side panel can be dragged. Narrower folds it.
const PANEL_MIN: f32 = 240.0;
const PANEL_MAX: f32 = 640.0;
/// Of the buttons that fold the side panel and bring it back.
const FOLD_BUTTON: f32 = 20.0;
/// Where the side panel ends, for the windows right of it.
const PANEL_EDGE: &str = "side panel edge";
const HIDE_PANEL: &str = "Hide the side panel, for more room. Drag its edge to make it wider \
                          or narrower: past the narrowest, it folds away.";
const SHOW_PANEL: &str = "Show the side panel. Dragging this edge to the right shows it too.";

/// The button that folds the side panel away, or brings it back. It keeps
/// its size and place, so that the pointer on it moves nothing else.
fn fold_button(ui: &mut egui::Ui, glyph: &str, tip: &str) -> bool {
    let size = egui::vec2(FOLD_BUTTON, FOLD_BUTTON);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
    let look = ui.style().interact(&response);
    let (fill, radius, colour) = (look.weak_bg_fill, look.corner_radius, look.text_color());
    if response.hovered() || response.has_focus() {
        ui.painter().rect_filled(rect, radius, fill);
    }
    let font = egui::FontId::proportional(15.0);
    let middle = egui::Align2::CENTER_CENTER;
    let painter = ui.painter();
    painter.text(rect.center(), middle, glyph, font, colour);
    response.on_hover_text(tip).clicked()
}

/// Where the side panel ends on the left, in points.
pub fn panel_edge(ctx: &egui::Context) -> f32 {
    let edge = ctx.data(|d| d.get_temp::<f32>(egui::Id::new(PANEL_EDGE)));
    edge.unwrap_or(PANEL_WIDTH)
}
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
pub const SAMPLES: [&str; 10] = [
    "warehouse",
    "workcell",
    "office",
    "home",
    "hospital",
    "factory",
    "drone_course",
    "inspection",
    "harbour",
    "hills",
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
    options: ResMut<Options>,
    mut show: ResMut<Show>,
    mut files: ResMut<Files>,
    mut updater: ResMut<Updater>,
    mut shop: ResMut<Shop>,
    mut editor: ResMut<Editor>,
    mut graphs: ResMut<Graphs>,
    mut real: ResMut<RealWindow>,
    mut importer: ResMut<Importer>,
    mut voice: ResMut<Voice>,
    (mut exit, mut palette): (MessageWriter<AppExit>, ResMut<Palette>),
    (pace, shapes, route): (Res<Pace>, Res<Shapes>, ResMut<Route>),
    (projects, programs, mut messages): (Res<Projects>, Res<Programs>, Local<Messages>),
) -> Result {
    // The graphs name their angles in the chosen unit.
    if session.angles != files.1.angles {
        session.angles = files.1.angles;
    }
    // The options count as changed only in a frame that writes them: what
    // remembers the robot and the scene looks only then. A `&mut Options`
    // is taken from it only to write.
    let mut options = Mut::from(options);
    // The same for the route, which the Navigate menu marks spots for.
    let mut route = Mut::from(route);
    let messages = &mut *messages;
    messages.note(session.notice.as_deref());
    let unsaved = projects.unsaved(&programs, &editor, &route);
    let unsaved = unsaved.iter().any(|u| u.0);
    if projects.is_changed() || unsaved != messages.unsaved || messages.title.is_empty() {
        messages.title = project_title(projects.name().as_deref(), unsaved);
        messages.unsaved = unsaved;
    }
    let ctx = contexts.ctx_mut()?;
    close_menus_on_view(ctx);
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
                    route: &mut route,
                    find: false,
                };
                menus.ui(ui);
                // Find an action: Ctrl+K, or Help > Find an action….
                if palette.is_open()
                    && let Some(action) = palette::window(ui.ctx(), &mut palette, &menus)
                {
                    palette::run(action, &mut menus, ui.ctx());
                }
                if menus.find {
                    palette.open_now();
                }
                ui.separator();
                let title = RichText::new(messages.title.as_str()).weak();
                ui.label(title).on_hover_text(PROJECT);
                quit = crate::chrome::bar(ui, &mut show);
            });
        });
    // The app asks about work that is not saved before it quits.
    if quit {
        show.quit = true;
    }
    let mut undo = false;
    egui::Panel::bottom("status bar")
        .exact_size(STATUS_HEIGHT)
        .show(&mut root, |ui| status_bar(ui, &mut session, files.1.angles));
    click_hint(ctx, &show);
    if show.click_to_send {
        send_badge(ctx, &mut show, session.is_real());
    }
    let mut fold = false;
    // Dragging the panel's edge past its narrowest, to the window's left
    // edge, folds it into the strip, and dragging the strip's edge, or a
    // double click on either, brings it back as wide as it was.
    let mut expanded = !files.1.panel_hidden;
    let look = ctx.global_style();
    let strip_frame = egui::Frame::side_top_panel(&look);
    let strip = egui::Panel::left("folded panel")
        .exact_size(STRIP_WIDTH)
        .frame(strip_frame.inner_margin(STRIP_MARGIN))
        .resizable(true);
    let width = files.1.panel_width.clamp(PANEL_MIN, PANEL_MAX);
    let full = egui::Panel::left("panel")
        .default_size(width)
        .size_range(PANEL_MIN..=PANEL_MAX)
        .resizable(true);
    let shown = egui::Panel::show_switched(&mut root, &mut expanded, strip, full, |ui, open| {
        if !open {
            ui.vertical_centered(|ui| {
                ui.add_space(4.0);
                fold = fold_button(ui, "»", SHOW_PANEL);
            });
            return;
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Min), |ui| {
            fold = fold_button(ui, "«", HIDE_PANEL);
        });
        egui::ScrollArea::vertical().show(ui, |ui| {
            update_banner(ui, &mut updater, &files.0, &mut exit);
            crate::crew::chooser(ui, &mut session, "panel robot");
            ui.add_enabled_ui(!editor.open, |ui| {
                where_it_runs(ui, &mut session, &options, &mut real);
            })
            .response
            .on_disabled_hover_text(NOT_EDITING);
            ui.add_space(4.0);
            what(ui, &mut session, &mut options, &mut files, &mut show);
            ui.separator();
            let can_undo = messages.can_undo();
            let editing = editor.open;
            undo = controls(ui, &mut session, editing, can_undo);
            if !editor.open {
                tools(ui, &mut session, &mut options, &mut show);
                if session.can_move() {
                    voice::panel_ui(ui, &mut voice, &session);
                }
            }
            status(ui, &session);
            ui.separator();
            ui.add_enabled_ui(!editor.open, |ui| {
                real_robot(ui, &mut session, &mut options, &mut real);
            })
            .response
            .on_disabled_hover_text(NOT_EDITING);
        });
    });
    if expanded == files.1.panel_hidden {
        // Folded or brought back by its edge.
        files.1.panel_hidden = !expanded;
        files.0.save_settings(&files.1);
    }
    let now = shown.response.rect.width();
    let still = ctx.input(|i| !i.pointer.any_down());
    let resized = (now - files.1.panel_width).abs() > 1.0;
    if !fold && still && expanded && resized && (PANEL_MIN..=PANEL_MAX).contains(&now) {
        files.1.panel_width = now;
        files.0.save_settings(&files.1);
    }
    let edge = shown.response.rect.right();
    ctx.data_mut(|d| d.insert_temp(egui::Id::new(PANEL_EDGE), edge));
    // With the panel hidden, its messages show over the 3D view.
    if files.1.panel_hidden {
        undo |= toasts(ctx, &mut session, messages);
    }
    if fold {
        files.1.panel_hidden = !files.1.panel_hidden;
        files.0.save_settings(&files.1);
    }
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
    let middle = ctx.content_rect().center() + egui::vec2(edge / 2.0, 0.0);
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
    if show.scenes {
        let mut open = true;
        let mut asked = None;
        let edited = options.edited.is_some().then_some(SCENE_CHANGED);
        let real_now = session.is_real().then_some(NOT_REAL);
        let limits = SceneLimits {
            switch: real_now.or(editor.open.then_some(NOT_EDITING)).or(edited),
            change: real_now,
        };
        let can_undo = messages.can_undo();
        let state = &mut messages.scenes;
        egui::Window::new(SCENES_TITLE)
            .open(&mut open)
            .collapsible(false)
            .pivot(egui::Align2::CENTER_CENTER)
            .default_pos(middle)
            .default_width(420.0)
            .show(ctx, |ui| {
                let scenes = &files.0.scenes;
                let in_use = &options.scene;
                asked = scenes_window(ui, state, scenes, in_use, &limits, can_undo);
            });
        if !open {
            messages.scenes.renaming = None;
            messages.scenes.error = None;
        }
        show.scenes = open;
        match asked {
            Some(SceneAsk::Use(file)) => {
                let robot = options.robot.clone();
                if let Err(e) = use_pair(robot, file, &mut session, &mut options, &mut files) {
                    session.error = Some(format!("{e:#}"));
                }
            }
            Some(SceneAsk::Edit(file)) => {
                let robot = options.robot.clone();
                let switched = if file == options.scene {
                    Ok(())
                } else {
                    use_pair(robot, file, &mut session, &mut options, &mut files)
                };
                match switched {
                    Ok(()) => {
                        editor.start(&mut session, &options);
                        show.scenes = false;
                    }
                    Err(e) => session.error = Some(format!("{e:#}")),
                }
            }
            Some(SceneAsk::Rename(file, name)) => {
                rename(&file, &name, &mut session, &mut files, &mut messages.scenes);
            }
            Some(SceneAsk::Delete(scenes)) => {
                delete(&scenes, &mut session, &mut files, messages);
            }
            Some(SceneAsk::Undo) => undo = true,
            None => {}
        }
    }
    if undo {
        bring_back(&mut session, &mut files, messages);
    }
    if show.welcome {
        let mut open = true;
        let mut start = None;
        let there = messages.recent.there(&files.1.recent);
        egui::Window::new("Welcome to Robo-Sim")
            .open(&mut open)
            .resizable(false)
            .collapsible(false)
            .pivot(egui::Align2::CENTER_CENTER)
            .default_pos(middle)
            .show(ctx, |ui| start = welcome(ui, &files.1.recent, there));
        let chosen = start.is_some();
        match start {
            Some(Start::Try(robot, scene)) => {
                let find =
                    |all: &[PathBuf], name: &str| all.iter().find(|f| id(f) == name).cloned();
                let found = (find(&files.0.robots, robot), find(&files.0.scenes, scene));
                match found {
                    (Some(r), Some(s)) => {
                        if let Err(e) = use_pair(r, s, &mut session, &mut options, &mut files) {
                            session.error = Some(format!("{e:#}"));
                        }
                    }
                    _ => {
                        let text = format!("{robot} or {scene} is not in the data folder.");
                        session.error = Some(text);
                    }
                }
            }
            Some(Start::Recent(robot, scene)) => {
                if let Err(e) = use_pair(robot, scene, &mut session, &mut options, &mut files) {
                    session.error = Some(format!("{e:#}"));
                }
            }
            Some(Start::Edit) => editor.start(&mut session, &options),
            Some(Start::Program) => {
                show.program = true;
                crate::dock::bring_to_front(ctx, "Program");
            }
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
/// `there`: whether each recent pair still has both files.
fn welcome(ui: &mut egui::Ui, recent: &[(PathBuf, PathBuf)], there: &[bool]) -> Option<Start> {
    ui.set_max_width(460.0);
    let mut start = None;
    ui.label(RichText::new("What would you like to do?").strong());
    ui.add_space(4.0);
    let tasks = [
        (
            "Drive a robot",
            "A wheeled robot in a warehouse. Hold the arrows of the Drive pad, or turn on \
             Click to send in the toolbar and click on the floor to send it there.",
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
            "A quadcopter on a course with gates. Open Navigation, on the left, and make a \
             route through its places to fly it from gate to gate.",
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
    let pairs = recent.iter().zip(there);
    let recent: Vec<_> = pairs.filter(|p| *p.1).map(|p| p.0).collect();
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

const TIPS: &str = concat!(
    "Drag to turn the view, with Shift to move it, and scroll to zoom. ",
    ctrl!("K"),
    " finds any action by a word, such as map or pose. Help > User guide explains \
     everything, and Help > Welcome shows this again."
);

/// Simulates this robot in this scene, and remembers them as recent. When
/// the scene has changes, or the simulation does not start, it says why and
/// nothing changes.
pub(crate) fn use_pair(
    robot: PathBuf,
    scene: PathBuf,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
) -> anyhow::Result<()> {
    anyhow::ensure!(options.edited.is_none(), EDITED);
    let robot = std::mem::replace(&mut options.robot, robot);
    let scene = std::mem::replace(&mut options.scene, scene);
    let replay = options.replay.take();
    let new = match options.simulate() {
        Ok(new) => new,
        Err(e) => {
            (options.robot, options.scene, options.replay) = (robot, scene, replay);
            return Err(e);
        }
    };
    session.mission.clear();
    session.put_aside = None;
    session.replace(new);
    if let Some(arm) = session.arm {
        options.tool = arm.tool;
    }
    remember(files, options);
    Ok(())
}

const EDITED: &str = "The scene has changes. Save or discard them in the scene editor first.";

/// Keeps the robot and scene at the top of the recent ones.
pub(crate) fn remember(files: &mut Files, options: &Options) {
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
    ui.strong("Built with ❤ by Javad Mazyar");
    ui.horizontal(|ui| {
        let links = [
            ("Source code", "https://github.com/jmazyar/Robo-Sim"),
            ("Sponsor", "https://github.com/sponsors/jmazyar"),
            ("PayPal", "https://paypal.me/JMazyar"),
        ];
        for (name, url) in links {
            if ui.button(name).on_hover_text(url).clicked() {
                update::open_page(url);
            }
        }
    });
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

/// Everything the menus change, and the search for an action does. The
/// options and the route count as changed only when an entry writes them.
pub struct Menus<'a, 'w> {
    pub session: &'a mut Session,
    pub options: &'a mut Mut<'w, Options>,
    pub show: &'a mut Show,
    pub files: &'a mut Files,
    pub shop: &'a mut Shop,
    pub editor: &'a mut Editor,
    pub graphs: &'a mut Graphs,
    pub real: &'a mut RealWindow,
    pub importer: &'a mut Importer,
    pub voice: &'a mut Voice,
    pub route: &'a mut Mut<'w, Route>,
    /// Help > Find an action… was chosen.
    pub find: bool,
}

/// What a menu entry tells when the pointer rests on it, and while
/// `why_not` says why it cannot be chosen, why.
fn hint(response: egui::Response, why_not: Option<&str>, hover: &str) -> egui::Response {
    let response = if hover.is_empty() {
        response
    } else {
        response.on_hover_text(hover)
    };
    match why_not {
        Some(why) => response.on_disabled_hover_text(why),
        None => response,
    }
}

/// A menu entry with its key, and what it does when the pointer rests on
/// it. While `why_not` says why it cannot be chosen, it is greyed out, and
/// the pointer on it shows why.
fn item(ui: &mut egui::Ui, why_not: Option<&str>, text: &str, key: &str, hover: &str) -> bool {
    let button = egui::Button::new(text).shortcut_text(key);
    // No reason needed: hint() shows why_not.
    let item = ui.add_enabled(why_not.is_none(), button);
    let clicked = hint(item, why_not, hover).clicked();
    if clicked {
        ui.close();
    }
    clicked
}

/// A menu entry that is on or off, as a check box. The menu stays open.
fn check(ui: &mut egui::Ui, why_not: Option<&str>, mut on: bool, text: &str, hover: &str) -> bool {
    // No reason needed: hint() shows why_not.
    let boxed = ui.add_enabled(why_not.is_none(), egui::Checkbox::new(&mut on, text));
    hint(boxed, why_not, hover).clicked()
}

/// A menu entry marked while it is on, or while it is the one chosen of
/// its list, with its key.
fn choice(
    ui: &mut egui::Ui,
    why_not: Option<&str>,
    on: bool,
    text: &str,
    key: &str,
    hover: &str,
) -> bool {
    let button = egui::Button::selectable(on, text).shortcut_text(key);
    // No reason needed: hint() shows why_not.
    let item = ui.add_enabled(why_not.is_none(), button);
    let clicked = hint(item, why_not, hover).clicked();
    if clicked {
        ui.close();
    }
    clicked
}

/// The files of a menu, by their names, with the one in use marked.
/// Returns the place of the one chosen.
fn pick(ui: &mut egui::Ui, files: &[PathBuf], in_use: Option<&Path>) -> Option<usize> {
    let mut chosen = None;
    for (i, file) in files.iter().enumerate() {
        let on = in_use == Some(file.as_path());
        if ui.selectable_label(on, label(file)).clicked() {
            chosen = Some(i);
            ui.close();
        }
    }
    chosen
}

/// Brings the window of this title to the front, and its tab, when a menu
/// entry opens it: as it opens, and when it is open already behind others.
fn front(ui: &egui::Ui, title: &'static str) {
    crate::dock::bring_to_front(ui.ctx(), title);
}

/// Why menu entries cannot be chosen now, here and in the search.
pub const NOT_REAL: &str = "Disconnect the real robot first: Real robot > Disconnect";
pub const NOT_EDITING: &str = "Close the scene editor first";
pub const SCENE_CHANGED: &str = "Save or discard the scene's changes in the scene editor first";
pub const NOT_PAUSED: &str = "Pause first";
/// The open project in the menu bar.
const PROJECT: &str = "The project open now: File > Open project… and File > Save. A • means \
                       changes that are not saved yet, in the program or the scene.";
/// For a robot that carries an arm, in the panel.
const CARRIED_ARM: &str = "The arm on the robot: drag its tip or turn its joints, and use its \
                           tool. The robot stands still while the arm moves.";
const NAVIGATION: &str = "A route of spots and places to go to, and the map that it draws";
const MORE_LOOK: &str = "Graphics, and what each style suits, in Settings > Look";

impl Menus<'_, '_> {
    /// An entry of the actions' table, as the search shows it too: a check
    /// box for what is on or off, and greyed out with the reason while it
    /// cannot be used.
    fn act(&mut self, ui: &mut egui::Ui, action: Action) {
        let Some(&(_, path, hover)) = palette::entry(action) else {
            return;
        };
        let why_not = palette::why_not(action, self);
        let text = palette::text(action, path, self);
        let key = palette::key(action);
        let clicked = match palette::state(action, self) {
            Some(on) if palette::is_choice(action) || !key.is_empty() => {
                choice(ui, why_not, on, text, key, hover)
            }
            Some(on) => check(ui, why_not, on, text, hover),
            None => item(ui, why_not, text, key, hover),
        };
        if clicked {
            palette::run(action, self, ui.ctx());
        }
    }

    /// A submenu of the table's entries, such as File > Export, greyed out
    /// with the reason while they cannot be used.
    fn submenu(&mut self, ui: &mut egui::Ui, name: &str, of: fn(Action) -> bool) {
        let Some(&(first, ..)) = palette::ACTIONS.iter().find(|(a, ..)| of(*a)) else {
            return;
        };
        let why_not = palette::why_not(first, self);
        ui.add_enabled_ui(why_not.is_none(), |ui| {
            ui.menu_button(name, |ui| {
                for &(action, ..) in palette::ACTIONS {
                    if of(action) {
                        self.act(ui, action);
                    }
                }
            });
        })
        .response
        .on_disabled_hover_text(why_not.unwrap_or_default());
    }

    /// A submenu of the robots or the scenes of the data folder, with the
    /// one in use marked, greyed out with the reason while it cannot be
    /// used.
    fn files_menu(&mut self, ui: &mut egui::Ui, name: &str, action: fn(usize) -> Action) {
        let why_not = palette::why_not(action(0), self);
        let mut chosen = None;
        ui.add_enabled_ui(why_not.is_none(), |ui| {
            ui.menu_button(name, |ui| {
                let library = &self.files.0;
                let (files, in_use) = match action(0) {
                    Action::UseScene(_) => (&library.scenes, Some(self.options.scene.as_path())),
                    Action::UseRobot(_) => (&library.robots, Some(self.options.robot.as_path())),
                    _ => {
                        ui.weak(crate::crew::SLOWER);
                        (&library.robots, None)
                    }
                };
                chosen = pick(ui, files, in_use);
            })
            .response
            .on_hover_text(palette::hover(action(0)));
        })
        .response
        .on_disabled_hover_text(why_not.unwrap_or_default());
        if let Some(i) = chosen {
            palette::run(action(i), self, ui.ctx());
        }
    }

    /// Robots > Choose robot to act on, with two robots or more: the robot
    /// that the windows and the drive pad act on.
    fn act_on(&mut self, ui: &mut egui::Ui) {
        let names = &self.session.names;
        if names.len() < 2 {
            return;
        }
        let now = self.session.chosen();
        let mut chosen = None;
        ui.menu_button("Choose robot to act on", |ui| {
            for (i, name) in names.iter().enumerate() {
                if ui.selectable_label(i == now, name.as_str()).clicked() {
                    chosen = Some(i);
                    ui.close();
                }
            }
        })
        .response
        .on_hover_ui(|ui| {
            ui.label(palette::ACT_ON);
            ui.label(format!("Now: {}", names[now]));
        });
        if let Some(i) = chosen {
            palette::run(Action::ActOn(i), self, ui.ctx());
        }
    }

    /// Robots > Add a robot here: a robot of the data folder, to place with
    /// a click in the view. While it waits for the click, the entry stops it.
    fn add_robot(&mut self, ui: &mut egui::Ui) {
        if self.options.add_robot.is_some() {
            let text = "Click where the robot goes (Esc stops)";
            if item(ui, None, text, "", crate::crew::ADD_ROBOT) {
                self.options.add_robot = None;
            }
            return;
        }
        self.files_menu(ui, "Add a robot here", Action::AddRobot);
    }

    /// View > Style: the styles, to switch at once. Settings > Look has
    /// them too, with the graphics.
    fn style(&mut self, ui: &mut egui::Ui) {
        for theme in Theme::ALL {
            let on = self.files.1.theme == theme;
            let picked = ui
                .selectable_label(on, theme.name())
                .on_hover_text(theme.hint())
                .clicked();
            if picked {
                palette::run(Action::Style(theme), self, ui.ctx());
            }
        }
        ui.separator();
        if item(ui, None, "More in Settings…", "", MORE_LOOK) {
            palette::run(Action::Section("Look"), self, ui.ctx());
        }
    }

    /// Each window, to show or hide it, and the first layout. The open ones
    /// that dock come first, to bring to the front.
    fn windows(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        let open = crate::dock::open_windows(&ctx);
        if open.len() > 1 {
            ui.weak("Bring to the front");
            for title in open {
                if ui.button(title).clicked() {
                    crate::dock::bring_to_front(&ctx, title);
                    ui.close();
                }
            }
            ui.separator();
            ui.weak("Show or hide");
        }
        // A tree: a submenu for each group, which tells how many of its
        // windows are open.
        for group in palette::Win::GROUPS {
            let of = |a: Action| matches!(a, Action::Window(w) if w.group() == group);
            let ours = palette::ACTIONS.iter().filter(|(a, ..)| of(*a));
            let open = ours.filter(|(a, ..)| palette::state(*a, self) == Some(true));
            let name = match open.count() {
                0 => group.to_owned(),
                n => format!("{group}  ({n} open)"),
            };
            ui.menu_button(name, |ui| {
                for &(action, ..) in palette::ACTIONS {
                    if of(action) {
                        self.act(ui, action);
                    }
                }
            });
        }
        ui.separator();
        self.act(ui, Action::ResetLayout);
    }

    /// The menus of the menu bar. Each entry is one of the actions' table,
    /// which the search lists too.
    fn ui(&mut self, ui: &mut egui::Ui) {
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
            self.act(ui, Action::OpenProject);
            self.act(ui, Action::Save);
            self.act(ui, Action::SaveAs);
            ui.separator();
            self.act(ui, Action::Import);
            self.submenu(ui, "Export", |a| matches!(a, Action::Export(_)));
            ui.separator();
            self.act(ui, Action::DataFolder);
            self.act(ui, Action::Reload);
            ui.separator();
            self.act(ui, Action::Settings);
            ui.separator();
            self.act(ui, Action::Quit);
        });
        ui.menu_button("Robots", |ui| {
            self.act_on(ui);
            self.add_robot(ui);
            self.files_menu(ui, "Choose a robot", Action::UseRobot);
            self.act(ui, Action::GetRobots);
            ui.separator();
            self.act(ui, Action::Put);
            self.act(ui, Action::Pad);
            self.act(ui, Action::Arm);
            self.act(ui, Action::Poses);
            ui.separator();
            self.act(ui, Action::ChooseSensors);
            self.act(ui, Action::Mount);
            self.act(ui, Action::Properties);
            self.act(ui, Action::Faults);
        });
        ui.menu_button("Scene", |ui| {
            self.files_menu(ui, "Choose a scene", Action::UseScene);
            self.act(ui, Action::Scenes);
            ui.separator();
            self.act(ui, Action::SceneEditor);
            self.act(ui, Action::AddModel);
            ui.separator();
            self.act(ui, Action::FloorPlan);
        });
        ui.menu_button("Navigate", |ui| {
            self.act(ui, Action::Navigation);
            self.act(ui, Action::Mark);
            self.act(ui, Action::Send);
            ui.separator();
            self.act(ui, Action::MapScene);
            self.act(ui, Action::MapReal);
            self.act(ui, Action::ByHand);
            self.act(ui, Action::Replay);
            ui.separator();
            self.act(ui, Action::Runs);
            self.act(ui, Action::Graphs);
            self.act(ui, Action::Sensors);
        });
        ui.menu_button("Program", |ui| {
            self.act(ui, Action::Program);
            self.act(ui, Action::Missions);
            self.act(ui, Action::Voice);
            ui.separator();
            self.act(ui, Action::Terminal);
            self.act(ui, Action::Python);
            self.act(ui, Action::AiSettings);
        });
        ui.menu_button("Simulation", |ui| {
            self.act(ui, Action::Pause);
            self.act(ui, Action::Step);
            self.submenu(ui, "Speed", |a| matches!(a, Action::Speed(_)));
            self.act(ui, Action::StartAgain);
            ui.separator();
            self.act(ui, Action::Stop);
        });
        ui.menu_button("Real robot", |ui| {
            self.act(ui, Action::Connect);
            self.act(ui, Action::RunReal);
            self.act(ui, Action::ReadRobot);
            ui.separator();
            self.act(ui, Action::Disconnect);
        });
        ui.menu_button("View", |ui| {
            self.act(ui, Action::Displays);
            ui.separator();
            self.act(ui, Action::Laser);
            self.act(ui, Action::Map);
            self.act(ui, Action::Path);
            self.act(ui, Action::Frames);
            self.act(ui, Action::Costmaps);
            self.act(ui, Action::Grid);
            self.act(ui, Action::Coverage);
            self.act(ui, Action::Reach);
            ui.separator();
            self.act(ui, Action::ZoomToRobot);
            self.act(ui, Action::Follow);
            ui.separator();
            self.act(ui, Action::SidePanel);
            self.act(ui, Action::Toolbar);
            ui.separator();
            ui.menu_button("Style", |ui| self.style(ui));
            ui.menu_button("Windows", |ui| self.windows(ui));
            ui.separator();
            self.act(ui, Action::Settings);
        });
        ui.menu_button("Help", |ui| {
            self.act(ui, Action::Find);
            self.act(ui, Action::Guide);
            self.act(ui, Action::Welcome);
            self.act(ui, Action::Keys);
            ui.separator();
            self.act(ui, Action::About);
        });
    }
}

fn shortcuts(ui: &mut egui::Ui) {
    // A row without a key is a heading.
    let keys = [
        ("Space", "Stop the robot"),
        ("Esc", "End Click to send, Mark spots or a drag"),
        ("Arrow keys, W A S D", "Drive it by hand"),
        ("Q, E", "Step sideways, if it can"),
        ("G", "Click to send, on or off"),
        ("Click, with it on", "Send the robot there"),
        ("Drag, with it on", "Send it, facing the way dragged"),
        ("Shift+click, with it on", "Add another stop"),
        ("Shift, when putting it", "It is not told where it is"),
        ("P", "Pause or continue"),
        (".", "One small step while paused"),
        ("R, F5", "Start again"),
        ("F", "Follow the robot with the camera"),
        ("Right drag", "Turn the view"),
        ("Middle drag", "Move the view"),
        ("Wheel", "Zoom"),
        ("Left drag", "Turn the view"),
        ("Shift+left drag", "Move the view"),
        (ZOOM_DRAG, "Zoom"),
        ("Double-click", "Show the whole scene again"),
        (ctrl!("K"), "Find an action by a word"),
        (ctrl!("O"), "Open a project"),
        (ctrl!("S"), "Save the project"),
        (ctrl!(","), "Settings"),
        (ctrl!("+, -, 0"), "Bigger, smaller or usual text"),
        ("F1", "The user guide"),
        ("Enter, Esc", "Yes or no, when the app asks"),
        ("Right-click in a text box", "Cut, copy, paste and undo"),
        ("", "In the scene editor"),
        ("R", "Turn the chosen thing"),
        (ctrl!("D"), "Copy it"),
        ("Delete, Backspace", "Remove it"),
        (ctrl!("Z"), "Undo"),
        ("", "With Choose sensors open, on a handle"),
        ("Drag", "Move the sensor over the robot"),
        ("Shift+drag", "Move it up or down"),
        ("Alt+drag, right drag", "Turn a camera or range sensor"),
        ("Esc, while dragging", "Leave it where it was"),
        ("", "In Move the arm"),
        ("Shift+click or drag", "Add it as the next step"),
        ("", "In the Sensors window's pictures"),
        ("Drag", "Turn the 3D points"),
        ("Shift+drag, right drag", "Move them"),
        ("Wheel", "Zoom"),
        ("Double-click", "Show them as at first"),
        ("", "Elsewhere"),
        ("Right-click a spot", "Remove it, on the Route map"),
        ("Tab, Shift+Tab", "Indent, in the Program window"),
        ("Up, Down", "Commands typed before, in the Terminal"),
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
fn status_bar(ui: &mut egui::Ui, session: &mut Session, angles: Angles) {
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
        // In the simulation, a click on its time pauses it or lets it go on.
        let place = ui.add(egui::Label::new(place).sense(egui::Sense::click()));
        if session.real_robot().is_none() {
            let hint = match session.paused {
                true => "Click to let the time run again. Key: P",
                false => "Click to stop the time. Key: P",
            };
            if place.on_hover_text(hint).clicked() {
                session.paused = !session.paused;
            }
        }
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
        if let Some((percent, charging)) = battery(session) {
            ui.separator();
            let plug = if charging { ", charging" } else { "" };
            let text = RichText::new(format!("battery {percent:.0} %{plug}")).monospace();
            let text = match percent {
                p if p < 10.0 => text.color(red()),
                p if p < 25.0 => text.color(orange()),
                _ => text,
            };
            ui.label(text);
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let name = format!("{} in {}", session.cfg.name, session.scene_name);
            ui.add(egui::Label::new(RichText::new(name).weak()).truncate());
        });
    });
}

/// How full the chosen robot's battery is, in percent, and whether it
/// charges: from the simulation, or from what the real robot said last.
/// None without one.
fn battery(session: &Session) -> Option<(f64, bool)> {
    match session.real_robot() {
        Some(real) if !session.is_practice() => {
            let b = real.readings.battery.as_ref()?;
            Some((b.percent, b.charging.unwrap_or(false)))
        }
        _ => {
            let b = session.sim().battery_of(session.chosen())?;
            Some((b.percent, b.charging))
        }
    }
}

/// The title of the window that manages the scenes.
const SCENES_TITLE: &str = "Scenes";
pub const SCENES: &str = "Your scenes and the samples: use, rename, edit or delete them";
const SCENES_ABOUT: &str = "Click a scene to use it. Your own can be renamed, or ticked and \
                            deleted: they go to the Deleted folder in Robo-Sim Data.";
const SAMPLES_TIP: &str = "They come with the app and stay as they are. Edit one to save a copy \
                           of your own.";
const IN_USE: &str = "In use now, so it stays: the simulation runs in it. Choose another scene \
                      first.";
const RENAME: &str = "Give it a new name. Its file and its map are renamed too. A project saved \
                      with it looks for the old name.";
const EDIT_IT: &str = "Open it in the scene editor";
const NO_TICK: &str = "Tick scenes first";

/// What the scenes window keeps from frame to frame.
#[derive(Default)]
struct ScenesWindow {
    /// Only the scenes whose names have this in them show.
    filter: String,
    /// The scenes ticked to delete.
    ticked: Vec<PathBuf>,
    /// The scene being renamed, and its new name as typed so far.
    renaming: Option<(PathBuf, String)>,
    /// The name field wants the keyboard, as renaming starts.
    focus: bool,
    /// Why the last rename did not work.
    error: Option<String>,
}

/// What the scenes window was asked for.
enum SceneAsk {
    Use(PathBuf),
    Edit(PathBuf),
    Rename(PathBuf, String),
    Delete(Vec<PathBuf>),
    Undo,
}

/// Why scenes cannot be switched, or changed, now.
struct SceneLimits<'a> {
    switch: Option<&'a str>,
    change: Option<&'a str>,
}

/// The window that lists the scenes: a click uses one, and one's own can be
/// renamed, edited, or ticked and deleted. Returns what was asked.
fn scenes_window(
    ui: &mut egui::Ui,
    state: &mut ScenesWindow,
    scenes: &[PathBuf],
    in_use: &Path,
    limits: &SceneLimits,
    can_undo: bool,
) -> Option<SceneAsk> {
    let mut asked = None;
    state.ticked.retain(|f| scenes.contains(f) && f != in_use);
    ui.weak(SCENES_ABOUT);
    let search = egui::TextEdit::singleline(&mut state.filter);
    let search = search.hint_text("Search by name");
    let search = ui.add(search.desired_width(f32::INFINITY));
    crate::text_menu::menu(&search, true);
    let filter = state.filter.trim().to_lowercase();
    let found = |f: &&PathBuf| label(f).to_lowercase().contains(&filter);
    let shown = scenes.iter().filter(found);
    let (samples, own): (Vec<&PathBuf>, Vec<&PathBuf>) = shown.partition(|f| is_sample(f));
    egui::ScrollArea::vertical()
        .max_height(340.0)
        .auto_shrink([false, true])
        .show(ui, |ui| {
            let mut rows = |ui: &mut egui::Ui, files: &[&PathBuf]| {
                for file in files {
                    let used = file.as_path() == in_use;
                    if let Some(ask) = scene_row(ui, state, file, used, limits) {
                        asked = Some(ask);
                    }
                }
            };
            ui.strong("Your scenes");
            if own.is_empty() {
                ui.weak("None here. Scenes that you save, or make from maps, show here.");
            }
            rows(ui, &own);
            ui.add_space(4.0);
            ui.strong("Samples").on_hover_text(SAMPLES_TIP);
            rows(ui, &samples);
        });
    ui.separator();
    ui.horizontal_wrapped(|ui| {
        let free = limits.change.is_none();
        let why_not = limits.change.unwrap_or_default();
        let all = ui.add_enabled(free, egui::Button::new("Tick all"));
        if all.on_disabled_hover_text(why_not).clicked() {
            let all = own.iter().filter(|f| f.as_path() != in_use);
            state.ticked = all.map(|f| f.to_path_buf()).collect();
        }
        let none = ui.add_enabled(free, egui::Button::new("Tick none"));
        if none.on_disabled_hover_text(why_not).clicked() {
            state.ticked.clear();
        }
        let text = match state.ticked.len() {
            1 => "Delete 1 scene".to_owned(),
            n => format!("Delete {n} scenes"),
        };
        let why = limits.change.or(state.ticked.is_empty().then_some(NO_TICK));
        let reason = why.unwrap_or_default();
        let delete = ui.add_enabled(why.is_none(), egui::Button::new(text));
        if delete.on_disabled_hover_text(reason).clicked() {
            asked = Some(SceneAsk::Delete(std::mem::take(&mut state.ticked)));
        }
        if can_undo && ui.button("Undo").on_hover_text(UNDO).clicked() {
            asked = Some(SceneAsk::Undo);
        }
    });
    if let Some(error) = &state.error {
        ui.colored_label(red(), error);
    }
    asked
}

/// One scene in the scenes window: a box to tick it, its name to use it, and
/// buttons to rename and edit it. Being renamed, a field for its new name.
fn scene_row(
    ui: &mut egui::Ui,
    state: &mut ScenesWindow,
    file: &Path,
    used: bool,
    limits: &SceneLimits,
) -> Option<SceneAsk> {
    let mut asked = None;
    let own = !is_sample(file);
    let renaming = state.renaming.as_ref().is_some_and(|(f, _)| f == file);
    let switch = limits.switch.unwrap_or_default();
    // Why it cannot be deleted or renamed.
    let why = limits.change.or(used.then_some(IN_USE));
    let reason = why.unwrap_or_default();
    ui.horizontal(|ui| {
        if renaming {
            asked = rename_row(ui, state, file);
            return;
        }
        if own {
            let mut on = state.ticked.iter().any(|f| f == file);
            let tick = ui.add_enabled(why.is_none(), egui::Checkbox::without_text(&mut on));
            let tick = tick.on_hover_text("Tick it to delete it");
            if tick.on_disabled_hover_text(reason).changed() {
                state.ticked.retain(|f| f != file);
                if on {
                    state.ticked.push(file.to_owned());
                }
            }
        }
        let name = egui::Button::selectable(used, label(file));
        let name = ui.add_enabled(used || limits.switch.is_none(), name);
        let hover = if used { "In use" } else { "Use this scene" };
        let name = name.on_hover_text(hover);
        if name.on_disabled_hover_text(switch).clicked() && !used {
            asked = Some(SceneAsk::Use(file.to_owned()));
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let edit = ui.add_enabled(limits.switch.is_none(), egui::Button::new("Edit"));
            let edit = edit.on_hover_text(EDIT_IT);
            if edit.on_disabled_hover_text(switch).clicked() {
                asked = Some(SceneAsk::Edit(file.to_owned()));
            }
            if own {
                let rename = ui.add_enabled(why.is_none(), egui::Button::new("Rename"));
                let rename = rename.on_hover_text(RENAME);
                if rename.on_disabled_hover_text(reason).clicked() {
                    state.renaming = Some((file.to_owned(), label(file)));
                    state.focus = true;
                    state.error = None;
                }
            }
        });
    });
    asked
}

/// The field for a scene's new name. Enter or Rename asks to rename it, and
/// Esc or Cancel leaves it as it was.
fn rename_row(ui: &mut egui::Ui, state: &mut ScenesWindow, file: &Path) -> Option<SceneAsk> {
    let (_, name) = state.renaming.as_mut()?;
    let field = egui::TextEdit::singleline(name)
        .desired_width(200.0)
        .char_limit(60);
    let field = ui.add(field);
    crate::text_menu::menu(&field, true);
    if std::mem::take(&mut state.focus) {
        field.request_focus();
    }
    let pressed = |key| ui.input(|i| i.key_pressed(key));
    let done = field.lost_focus() && pressed(egui::Key::Enter);
    let escaped = field.lost_focus() && pressed(egui::Key::Escape);
    let rename = ui.button("Rename").clicked();
    if ui.button("Cancel").clicked() || escaped {
        state.renaming = None;
        state.error = None;
        return None;
    }
    let (_, name) = state.renaming.as_ref()?;
    (done || rename).then(|| SceneAsk::Rename(file.to_owned(), name.trim().to_owned()))
}

/// Whether a scene came with the app: the samples and the empty floor. They
/// are kept as they are.
fn is_sample(file: &Path) -> bool {
    let id = id(file);
    id == "empty" || SAMPLES.contains(&id.as_str())
}

/// The robot and the scene, to switch, and a button that opens the window
/// that manages the scenes.
fn what(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
    files: &mut Files,
    show: &mut Show,
) {
    let (mut robot, mut scene) = (None, None);
    // Room for the names on the left and the scenes button on the right.
    let width = (ui.available_width() - 100.0).clamp(110.0, 200.0);
    let choose = |ui: &mut egui::Ui, all: &[PathBuf], chosen: &Path| {
        let mut new = None;
        egui::ComboBox::from_id_salt(all.first())
            .width(width)
            .selected_text(label(chosen))
            .show_ui(ui, |ui| {
                let (samples, own): (Vec<_>, Vec<_>) = all.iter().partition(|f| is_sample(f));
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
            if ui.small_button("…").on_hover_text(SCENES).clicked() {
                show.scenes = true;
                crate::dock::bring_to_front(ui.ctx(), SCENES_TITLE);
            }
            ui.end_row();
        });
    })
    .response
    .on_disabled_hover_text(NOT_REAL);
    if let Some((suite, seed)) = &options.replay {
        ui.weak(format!("Run {seed} of '{}'", suite.name));
    }
    let seed = session.sim().randomize_seed();
    if let Some(seed) = seed.filter(|_| options.replay.is_none() && !session.is_real()) {
        seed_row(ui, session, options, seed);
    }
    if let Some(robot) = robot {
        use_robot(robot, session, options, &files.0);
        remember(files, options);
    }
    if let Some(scene) = scene {
        let robot = options.robot.clone();
        if let Err(e) = use_pair(robot, scene, session, options, files) {
            session.error = Some(format!("{e:#}"));
        }
    }
}

/// The seed that the scene's `[randomize]` changed it with at this start,
/// with buttons to copy it and to start this way again every time, or a new
/// way each time again.
fn seed_row(ui: &mut egui::Ui, session: &mut Session, options: &mut Mut<'_, Options>, seed: u64) {
    let chosen = options.fixed_seed.as_ref();
    let fixed = chosen.is_some_and(|(file, _)| *file == options.scene);
    let mut toggle = false;
    ui.horizontal_wrapped(|ui| {
        let text = RichText::new(format!("Seed {seed}")).monospace();
        ui.label(text).on_hover_text(SEED);
        if ui.small_button("Copy").on_hover_text(COPY_SEED).clicked() {
            ui.ctx().copy_text(seed.to_string());
        }
        let (button, tip) = match fixed {
            true => ("New seeds", NEW_SEEDS),
            false => ("Replay this seed", REPLAY_SEED),
        };
        toggle = ui.small_button(button).on_hover_text(tip).clicked();
    });
    if toggle {
        options.fixed_seed = match fixed {
            true => None,
            false => Some((options.scene.clone(), seed)),
        };
        restart(session, options);
    }
}

const SEED: &str = "The scene changes a little at every start, as its file says. The same \
                    seed changes it the same way.";
const COPY_SEED: &str = "Copy the seed";
const REPLAY_SEED: &str = "Start again now, changed the same way as this time, and keep it so \
                           at every start";
const NEW_SEEDS: &str = "Start again now with a new seed, and a new one at every start";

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

/// The button that stops the robot, and the panel's error and notice.
/// Returns whether Undo was clicked.
fn controls(ui: &mut egui::Ui, session: &mut Session, editing: bool, can_undo: bool) -> bool {
    // With several real robots, it stops them all, as Space does.
    let all = session.stops_all();
    let hint = match all {
        true => "Stops every connected robot. Space does the same.",
        false => "Space",
    };
    let stop = egui::Button::new(
        RichText::new(if all { "STOP ALL" } else { "STOP" })
            .strong()
            .size(18.0)
            .color(Color32::WHITE),
    )
    .fill(Color32::from_rgb(190, 40, 40))
    .min_size(egui::vec2(ui.available_width(), 38.0));
    if ui.add(stop).on_hover_text(hint).clicked() {
        session.stop_now();
    }
    if session.can_land() && ui.button("Land").clicked() {
        session.land();
    }
    // Pause, Step, Start again and the speed are over the 3D view.
    if editing {
        ui.label("Close the scene editor to let the robot drive.");
    }
    if let Some(error) = session.error.clone() {
        ui.colored_label(red(), error);
        if ui.small_button("Dismiss").clicked() {
            session.error = None;
        }
    }
    let mut undo = false;
    if let Some(notice) = session.notice.clone() {
        ui.colored_label(green(), notice);
        ui.horizontal(|ui| {
            if ui.small_button("OK").clicked() {
                session.notice = None;
            }
            undo = can_undo && ui.small_button("Undo").on_hover_text(UNDO).clicked();
        });
    }
    undo
}

/// The tools for this robot: a button for each window that fits it, lit
/// while it is open. A drone's height for clicks on the floor is here too.
fn tools(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
    show: &mut Show,
) {
    if let Some(arm) = session.arm {
        // Where clicks send the tool, and how high.
        tool_goal(ui, session, options, arm.reach);
    } else if matches!(session.cfg.kind, RobotKind::Drone(_)) {
        let before = options.height;
        let height = &mut options.bypass_change_detection().height;
        ui.add(egui::Slider::new(height, 0.3..=5.0).text("height  m"))
            .on_hover_text("How high it flies for clicks on the floor");
        if options.height != before {
            options.set_changed();
        }
    }
    ui.label(RichText::new("Tools for this robot").strong());
    ui.horizontal_wrapped(|ui| {
        for tool in Tool::ALL {
            if !tool.fits(session) {
                continue;
            }
            let why_not = tool.why_not(session);
            let open = tool.flag(show);
            let button = egui::Button::selectable(*open, tool.name());
            let clicked = ui
                .add_enabled(why_not.is_none(), button)
                .on_hover_text(tool.hint())
                .on_disabled_hover_text(why_not.unwrap_or_default())
                .clicked();
            if clicked {
                *open = !*open;
                if *open {
                    front(ui, tool.title());
                }
            }
        }
    });
    let what = match session.is_arm() {
        true => "moves the tool",
        false => "sends it",
    };
    ui.weak(format!("{CLICK_TO_SEND} {what} there. {MORE_KEYS}"));
}

/// An arm robot's tool goal: where Go sends the tool, and the height that
/// clicks on the floor send it to.
fn tool_goal(ui: &mut egui::Ui, session: &mut Session, options: &mut Mut<'_, Options>, reach: f64) {
    ui.label(RichText::new("Move the tool to").strong());
    // The sliders hold the goal in every frame: it counts as changed only
    // when they moved it.
    let before = options.tool;
    let [x, y, z] = &mut options.bypass_change_detection().tool;
    ui.add(egui::Slider::new(x, -reach..=reach).text("x  m"));
    ui.add(egui::Slider::new(y, -reach..=reach).text("y  m"));
    ui.add(egui::Slider::new(z, 0.02..=reach).text("z  m"));
    if options.tool != before {
        options.set_changed();
    }
    ui.horizontal(|ui| {
        if ui.button("Go").clicked() {
            session.go(options.tool);
        }
        let later = ui.button("Then go").on_hover_text(THEN_GO);
        if later.clicked() {
            session.go_later(options.tool);
        }
        let straight = ui.button("Then straight").on_hover_text(THEN_STRAIGHT);
        if straight.clicked() {
            let line = options.tool;
            session.then(Goal::Line { line, arm: None });
        }
    });
    let gripper = matches!(&session.cfg.kind, RobotKind::Arm(a) if a.has_tool());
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
    ui.add_space(4.0);
}

const THEN_GO: &str = "After what it does now, as the next step of the program";
const THEN_STRAIGHT: &str = "The next step, with the tool along a straight line";

/// A button of the side panel's tools, which shows or hides a window.
#[derive(Clone, Copy)]
enum Tool {
    Pad,
    Arm,
    Poses,
    Navigation,
    Program,
    Sensors,
    Mount,
}

impl Tool {
    const ALL: [Tool; 7] = [
        Tool::Pad,
        Tool::Arm,
        Tool::Poses,
        Tool::Navigation,
        Tool::Program,
        Tool::Sensors,
        Tool::Mount,
    ];

    fn name(self) -> &'static str {
        match self {
            Tool::Pad => "Drive pad",
            Tool::Arm => "Move the arm",
            Tool::Poses => "Poses",
            Tool::Navigation => "Navigation",
            Tool::Program => "Program",
            Tool::Sensors => "Sensors",
            Tool::Mount => "Mount",
        }
    }

    /// The title of its window.
    fn title(self) -> &'static str {
        match self {
            Tool::Poses => crate::body::TITLE,
            Tool::Mount => crate::rig::TITLE,
            _ => self.name(),
        }
    }

    fn hint(self) -> &'static str {
        match self {
            Tool::Pad => PAD,
            Tool::Arm => CARRIED_ARM,
            Tool::Poses => POSES,
            Tool::Navigation => NAVIGATION,
            Tool::Program => PROGRAM,
            Tool::Sensors => SENSORS,
            Tool::Mount => MOUNT,
        }
    }

    /// Whether the robot has what it is for: an arm drives with Move the
    /// arm, not the pad.
    fn fits(self, session: &Session) -> bool {
        match self {
            Tool::Pad => !session.is_arm(),
            Tool::Arm => session.has_arm(),
            Tool::Poses => crate::body::why_not(&session.cfg).is_none(),
            _ => true,
        }
    }

    /// Why it cannot be used now.
    fn why_not(self, session: &Session) -> Option<&'static str> {
        match self {
            Tool::Pad | Tool::Arm => (!session.can_move()).then_some(WATCHES),
            Tool::Mount => session.is_real().then_some(NOT_REAL),
            _ => None,
        }
    }

    /// What shows its window.
    fn flag(self, show: &mut Show) -> &mut bool {
        match self {
            Tool::Pad => &mut show.pad,
            Tool::Arm => &mut show.arm,
            Tool::Poses => &mut show.body,
            Tool::Navigation => &mut show.navigation,
            Tool::Program => &mut show.program,
            Tool::Sensors => &mut show.sensors,
            Tool::Mount => &mut show.rig,
        }
    }
}

const WATCHES: &str = "It only watches the real robot, and does not drive it";
const PAD: &str = "Arrows on the screen that drive it, and a game controller";
const POSES: &str = "Poses of its body and its arm, to show and to save";
const PROGRAM: &str = "A Python program that drives it, or one that the AI writes";
const SENSORS: &str = "What its cameras, scanners and other sensors measure now";
const MOUNT: &str = "Everything fitted to it, in one tree: add, move or remove sensors, arms \
                     and tools";

/// Where the other keys are, after how to send the robot.
const MORE_KEYS: &str = "The buttons over the 3D view pause, start again and move the view, and \
                         Help > Keyboard shortcuts lists all keys.";

/// How long the hint on sending the robot stays, after a plain click.
const HINT_TIME: Duration = Duration::from_secs(3);

const CLICK_HINT: &str = "To send the robot with a click, turn on ⌖ Click to send in the \
                          toolbar, or press G. A drag turns the view.";

/// How a click sends the robot, before what it does.
const CLICK_TO_SEND: &str = "With ⌖ Click to send on, in the toolbar or with G, a click on the \
                             floor";

/// After a click on the floor that sent nothing, a hint in the corner of the
/// 3D view on how to send the robot. It lets the mouse through.
fn click_hint(ctx: &egui::Context, show: &Show) {
    let Some(at) = show.click_hint.filter(|at| at.elapsed() < HINT_TIME) else {
        return;
    };
    // In the corner of the 3D view, wherever it is docked.
    let view = crate::dock::view_rect(ctx);
    let corner = view.map_or(egui::pos2(PANEL_WIDTH, MENU_HEIGHT), |view| view.min);
    egui::Area::new("click hint".into())
        .fixed_pos(corner + egui::vec2(12.0, 10.0))
        .interactable(false)
        .show(ctx, |ui| {
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                ui.label(CLICK_HINT);
            });
        });
    ctx.request_repaint_after(HINT_TIME.saturating_sub(at.elapsed()));
}

/// While Click to send is on: a badge in the corner of the 3D view, red for
/// a real robot, so that it is clear that a click on the floor moves it. A
/// click on the badge turns Click to send off.
fn send_badge(ctx: &egui::Context, show: &mut Show, real: bool) {
    let Some(view) = crate::dock::view_rect(ctx) else {
        return;
    };
    let (text, tip, fill) = match real {
        true => (SEND_REAL_BADGE, SEND_REAL_TIP, REAL_FILL),
        false => (SEND_BADGE, SEND_TIP, SEND_FILL),
    };
    let text = RichText::new(text).strong().color(Color32::WHITE);
    let badge = egui::Button::new(text).fill(fill);
    let mut off = false;
    egui::Area::new("send badge".into())
        .pivot(egui::Align2::LEFT_BOTTOM)
        .fixed_pos(view.left_bottom() + egui::vec2(12.0, -12.0))
        .show(ctx, |ui| {
            off = ui.add(badge).on_hover_text(tip).clicked();
        });
    if off {
        show.click_to_send = false;
    }
}

const SEND_BADGE: &str = "⌖ Click to send is on";
const SEND_REAL_BADGE: &str = "⌖ Click to send is on: the real robot moves";
const SEND_TIP: &str = "A click on the floor sends the robot, or an arm's tool, there. Esc or \
                        G turns it off, and so does a click here.";
const SEND_REAL_TIP: &str = "A click on the floor sends the real robot there, and it really \
                             moves. Esc or G turns it off, and so does a click here.";
/// The badge's colours: the STOP button's red for a real robot.
const SEND_FILL: Color32 = rgb(30, 95, 195);
const REAL_FILL: Color32 = rgb(190, 40, 40);

/// Closes an open menu, or any other popup, as soon as the 3D view is
/// pressed. egui closes them only on a click, a press and release that
/// hardly moves, but a press in the view mostly starts a drag that turns it.
/// While a popup is open, the view ignores the mouse, so the press neither
/// sends the robot nor turns the view.
fn close_menus_on_view(ctx: &egui::Context) {
    let pressed = ctx.input(|i| i.pointer.any_pressed());
    if !pressed || !egui::Popup::is_any_open(ctx) {
        return;
    }
    let at = ctx.input(|i| i.pointer.interact_pos());
    let view = crate::dock::view_rect(ctx);
    let in_view = at.zip(view).is_some_and(|(at, view)| view.contains(at));
    // Not on a window or a popup over the view.
    let layer = at.and_then(|at| ctx.layer_id_at(at));
    let bare = layer.is_none_or(|layer| layer.order == egui::Order::Background);
    if in_view && bare {
        egui::Popup::close_all(ctx);
    }
}

/// How long a notice shows over the 3D view, a notice with Undo, and how
/// long it takes to fade away.
const NOTICE_TIME: Duration = Duration::from_secs(5);
const UNDO_TIME: Duration = Duration::from_secs(10);
const FADE: Duration = Duration::from_secs(1);
/// How often the recent robots and scenes are looked for again.
const LOOK_AGAIN: Duration = Duration::from_secs(1);
const UNDO: &str = "Bring the deleted scenes back, with their maps";

/// What the panel keeps from frame to frame: when the notice came, what
/// Undo brings back, and the project's name in the menu bar.
#[derive(Default)]
pub struct Messages {
    /// The notice last seen, and since when it shows.
    notice: String,
    since: Option<Instant>,
    /// The notice that offers Undo, and the files that Undo moves back.
    undo: Option<(String, Moved)>,
    title: String,
    /// The title shows changes that are not saved.
    unsaved: bool,
    /// The scenes window's search, ticks and renaming.
    scenes: ScenesWindow,
    recent: Recent,
}

/// Which recent robots and scenes still have both files, for Welcome. They
/// are looked at once a second, not in every frame.
#[derive(Default)]
struct Recent {
    /// The recent pairs as they were looked at, when, and which are there.
    of: Vec<(PathBuf, PathBuf)>,
    looked: Option<Instant>,
    there: Vec<bool>,
}

impl Recent {
    /// Whether each pair of `recent` is there.
    fn there(&mut self, recent: &[(PathBuf, PathBuf)]) -> &[bool] {
        let lately = self.looked.is_some_and(|t| t.elapsed() < LOOK_AGAIN);
        if !lately || self.of != recent {
            self.looked = Some(Instant::now());
            self.of = recent.to_vec();
            let there = |(r, s): &(PathBuf, PathBuf)| r.exists() && s.exists();
            self.there = recent.iter().map(there).collect();
        }
        &self.there
    }
}

impl Messages {
    /// Notes when a new notice came, copying it only when it changed, and
    /// forgets Undo once its notice is gone.
    fn note(&mut self, notice: Option<&str>) {
        match notice {
            Some(notice) if self.notice != notice => {
                self.notice.clear();
                self.notice.push_str(notice);
                self.since = Some(Instant::now());
            }
            Some(_) => {}
            None => {
                self.notice.clear();
                self.since = None;
            }
        }
        if let Some((text, _)) = &self.undo
            && notice != Some(text.as_str())
        {
            self.undo = None;
        }
    }

    fn can_undo(&self) -> bool {
        self.undo.is_some()
    }

    /// How long the notice still shows over the 3D view.
    fn left(&self) -> Option<Duration> {
        let time = if self.undo.is_some() {
            UNDO_TIME
        } else {
            NOTICE_TIME
        };
        let since = self.since?;
        Some(time.saturating_sub(since.elapsed()))
    }
}

/// The side panel's error and notice, over the 3D view in its corner above
/// the status bar, while the panel is hidden. An error stays until it is
/// closed, and a notice fades away. Returns whether Undo was clicked.
fn toasts(ctx: &egui::Context, session: &mut Session, messages: &mut Messages) -> bool {
    if messages.left() == Some(Duration::ZERO) {
        session.notice = None;
        messages.note(None);
    }
    if session.error.is_none() && session.notice.is_none() {
        return false;
    }
    let left = messages.left();
    let corner = match crate::dock::view_rect(ctx) {
        Some(view) => view.right_bottom(),
        None => ctx.content_rect().right_bottom() - egui::vec2(0.0, STATUS_HEIGHT),
    };
    let fade = left.map_or(1.0, |left| left.div_duration_f32(FADE).min(1.0));
    let can_undo = messages.can_undo();
    let (mut close, mut ok, mut undo) = (false, false, false);
    egui::Area::new("messages".into())
        .order(egui::Order::Foreground)
        .pivot(egui::Align2::RIGHT_BOTTOM)
        .fixed_pos(corner - egui::vec2(12.0, 12.0))
        .show(ctx, |ui| {
            if let Some(error) = &session.error {
                close = toast(ui, error, red(), false).0;
            }
            if let Some(notice) = &session.notice {
                ui.set_opacity(fade);
                (ok, undo) = toast(ui, notice, green(), can_undo);
            }
        });
    if close {
        session.error = None;
    }
    if ok {
        session.notice = None;
    }
    match left {
        Some(left) if left < FADE => ctx.request_repaint(),
        Some(left) => ctx.request_repaint_after(left - FADE),
        None => {}
    }
    undo
}

/// One message over the 3D view, with Undo if `undo`, and × to close it.
/// Returns whether × and Undo were clicked.
fn toast(ui: &mut egui::Ui, text: &str, colour: Color32, undo: bool) -> (bool, bool) {
    let (mut close, mut back) = (false, false);
    egui::Frame::popup(ui.style()).show(ui, |ui| {
        ui.horizontal_top(|ui| {
            ui.scope(|ui| {
                ui.set_max_width(320.0);
                ui.add(egui::Label::new(RichText::new(text).color(colour)).wrap());
            });
            back = undo && ui.small_button("Undo").on_hover_text(UNDO).clicked();
            close = ui.small_button("×").on_hover_text("Close").clicked();
        });
    });
    (close, back)
}

/// Gives a scene a new name, and keeps the recent robots and scenes pointing
/// at it. Says in the scenes window why when it cannot.
fn rename(
    file: &Path,
    name: &str,
    session: &mut Session,
    files: &mut Files,
    state: &mut ScenesWindow,
) {
    match files.0.rename_scene(file, name) {
        Ok(new) => {
            for pair in &mut files.1.recent {
                if pair.1 == file {
                    pair.1 = new.clone();
                }
            }
            files.0.save_settings(&files.1);
            state.renaming = None;
            state.error = None;
            session.notice = Some(format!("The scene is now called '{name}'."));
        }
        Err(e) => state.error = Some(format!("It was not renamed: {e:#}")),
    }
}

/// Puts `scenes` away in the Deleted folder, with their maps, and offers to
/// bring them back.
fn delete(scenes: &[PathBuf], session: &mut Session, files: &mut Files, messages: &mut Messages) {
    let (mut moved, mut names) = (Vec::new(), Vec::new());
    for file in scenes {
        match files.0.put_away(file) {
            Ok(back) => {
                moved.extend(back);
                names.push(label(file));
                files.1.recent.retain(|(_, s)| s != file);
            }
            Err(e) => {
                let name = label(file);
                session.error = Some(format!("{name} was not deleted: {e:#}"));
            }
        }
    }
    files.0.save_settings(&files.1);
    let n = names.len();
    let notice = match names.as_slice() {
        [] => return,
        [name] => format!("'{name}' was deleted, into the Deleted folder."),
        _ => format!("{n} scenes were deleted, into the Deleted folder."),
    };
    session.notice = Some(notice.clone());
    messages.undo = Some((notice, moved));
}

/// Brings back the scenes that were deleted last, with their maps.
fn bring_back(session: &mut Session, files: &mut Files, messages: &mut Messages) {
    let Some((_, moved)) = messages.undo.take() else {
        return;
    };
    session.notice = None;
    match files.0.bring_back(&moved) {
        Ok(()) => session.notice = Some("Undone: the deleted scenes are back.".into()),
        Err(e) => session.error = Some(format!("Not everything came back: {e:#}")),
    }
}

/// The open project's name, for the menu bar, and a • while there are
/// changes that are not saved.
fn project_title(name: Option<&str>, unsaved: bool) -> String {
    let name = name.unwrap_or("No project");
    if unsaved {
        format!("{name} •")
    } else {
        name.to_owned()
    }
}

/// Ends the name of a scene that is made from a map.
pub const FROM_MAP: &str = " from its map";

/// Makes a scene from the map that the robot drew now, or else from the saved
/// one, and simulates it. Says why when it cannot, and returns whether it did.
pub fn make_scene(session: &mut Session, options: &mut Options, files: &mut Files) -> bool {
    let file = options.map_file_for(session);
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
    options.set_edited(None);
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

/// Why the robot waits or is stuck, and what to try, when there is
/// something to say: the status bar shows what it does.
fn status(ui: &mut egui::Ui, session: &Session) {
    let blocked = session.view.state == State::Blocked;
    let reason = session.view.reason.as_ref();
    let heard = session.real_robot().and_then(|r| r.status.as_ref());
    let tips = crate::why::tips(session);
    let sim = session.sim();
    let flat = !session.is_real() && sim.battery_of(session.chosen()).is_some_and(|b| b.empty);
    if reason.is_none() && !blocked && heard.is_none() && tips.is_empty() && !flat {
        return;
    }
    ui.separator();
    if flat {
        ui.colored_label(orange(), robo_sim::BATTERY_EMPTY);
    }
    if let Some(reason) = reason {
        ui.colored_label(orange(), reason);
    } else if blocked {
        ui.weak("Is the goal too close to something, or a gap too narrow for this robot?");
    }
    if let Some(status) = heard {
        ui.colored_label(orange(), status);
    }
    if !tips.is_empty() {
        ui.label(RichText::new("What to try").strong());
        for tip in tips.iter() {
            ui.label(format!("• {tip}"));
        }
    }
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
    faults(ui, &mut session, &mut options.reborrow());
}

/// Makes the simulated robot as imperfect as real ones, or worse: its sensors,
/// its motors, and the connection to it.
fn faults(ui: &mut egui::Ui, session: &mut Session, options: &mut Mut<'_, Options>) {
    {
        // The sliders hold the faults in every frame: they count as changed
        // only when they moved.
        let before = options.faults;
        let f = &mut options.bypass_change_detection().faults;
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
            options.set_changed();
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
    options: &mut Mut<'_, Options>,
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
    // Lost connections of several robots, and Connect another robot….
    crate::real::several(ui, session, real);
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
            .on_disabled_hover_text("Busy with an update")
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

#[cfg(test)]
mod tests {
    use super::*;

    /// The Rust files in `folder`, and in the folders in it.
    fn rust_files(folder: &Path) -> Vec<PathBuf> {
        let mut found = Vec::new();
        for entry in std::fs::read_dir(folder).into_iter().flatten().flatten() {
            let path = entry.path();
            if path.is_dir() {
                found.extend(rust_files(&path));
            } else if path.extension().is_some_and(|e| e == "rs") {
                found.push(path);
            }
        }
        found
    }

    /// Every button or field that can be greyed out says why when the
    /// pointer rests on it, new ones too: `on_disabled_hover_text` comes a
    /// few lines after it is added, unless a comment just before, starting
    /// with "No reason needed:", says why it needs none.
    #[test]
    fn every_greyed_out_button_says_why() {
        // Put together, so that this line is not found itself.
        const ADD: &str = concat!("add_", "enabled(");
        const NEAR: usize = 8;
        const WHY: [&str; 2] = ["on_disabled_hover_text", "on_disabled_hover_ui"];
        let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
        let files = rust_files(&src);
        assert!(files.len() > 50, "{}", src.display());
        let mut missing = Vec::new();
        for file in &files {
            let text = std::fs::read_to_string(file).unwrap_or_default();
            let lines: Vec<&str> = text.lines().collect();
            for (n, line) in lines.iter().enumerate() {
                if line.trim_start().starts_with("//") || !line.contains(ADD) {
                    continue;
                }
                let before = &lines[n.saturating_sub(1)..=n];
                if before.iter().any(|l| l.contains("// No reason needed:")) {
                    continue;
                }
                let after = &lines[n..lines.len().min(n + NEAR)];
                if !after.iter().any(|l| WHY.iter().any(|w| l.contains(w))) {
                    missing.push(format!("{}:{}", file.display(), n + 1));
                }
            }
        }
        assert!(
            missing.is_empty(),
            "greyed out without a reason: {missing:?}"
        );
    }

    #[test]
    fn the_title_shows_unsaved_changes() {
        assert_eq!(project_title(Some("tour"), false), "tour");
        assert_eq!(project_title(Some("tour"), true), "tour •");
        assert_eq!(project_title(None, false), "No project");
    }

    #[test]
    fn notices_fade_and_undo_ends_with_its_notice() {
        let mut messages = Messages::default();
        messages.note(Some("Saved."));
        let left = messages.left().unwrap();
        assert!(left <= NOTICE_TIME && left > NOTICE_TIME / 2);
        messages.note(Some("Saved."));
        assert!(
            messages.left().unwrap() <= left,
            "the same notice keeps its time"
        );
        let deleted = "'mine' was deleted, into the Deleted folder.";
        let moved = vec![(PathBuf::from("a.toml"), PathBuf::from("Deleted/a.toml"))];
        messages.undo = Some((deleted.to_owned(), moved));
        messages.note(Some(deleted));
        assert!(messages.can_undo());
        assert!(messages.left().unwrap() > NOTICE_TIME, "Undo stays longer");
        messages.note(Some("Saved."));
        assert!(!messages.can_undo(), "another notice ends Undo");
        messages.note(None);
        assert_eq!(messages.left(), None);
    }
}
