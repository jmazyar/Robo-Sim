//! The control panel on the left.

use crate::editor::Editor;
use crate::graphs::Graphs;
use crate::importer::Importer;
use crate::library::{Angles, Graphics, Library, Moved, Settings, Theme, id, label};
use crate::programs::Programs;
use crate::projects::{Ask, Projects};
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
const SIDE: &str = "The panel on the left. Hidden, a strip with » brings it back.";
const TOOLBAR: &str = "Buttons over the 3D view to stop, pause, move the view and send the robot";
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
    mut exit: MessageWriter<AppExit>,
    (pace, shapes): (Res<Pace>, Res<Shapes>),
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
    let messages = &mut *messages;
    messages.note(session.notice.as_deref());
    let unsaved = programs.unsaved() || editor.unsaved();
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
                };
                quit = menus.ui(ui);
                ui.separator();
                let title = RichText::new(messages.title.as_str()).weak();
                ui.label(title).on_hover_text(PROJECT);
                quit |= crate::chrome::bar(ui, &mut show);
            });
        });
    // The app asks about work that is not saved before it quits.
    if quit {
        show.quit = true;
    }
    let mut undo = false;
    egui::Panel::bottom("status bar")
        .exact_size(STATUS_HEIGHT)
        .show(&mut root, |ui| status_bar(ui, &session, files.1.angles));
    click_hint(ctx, &show);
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
            undo = controls(ui, &mut session, &mut show, editing, can_undo);
            if !editor.open {
                goal(ui, &mut session, &mut options, &mut show);
                if session.can_move() {
                    voice::panel_ui(ui, &mut voice, &session);
                }
            }
            ui.separator();
            status(ui, &session, files.1.angles);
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

/// Everything the menus change. The options count as changed only when an
/// entry writes them.
struct Menus<'a, 'w> {
    session: &'a mut Session,
    options: &'a mut Mut<'w, Options>,
    show: &'a mut Show,
    files: &'a mut Files,
    shop: &'a mut Shop,
    editor: &'a mut Editor,
    graphs: &'a mut Graphs,
    real: &'a mut RealWindow,
    importer: &'a mut Importer,
    voice: &'a mut Voice,
}

/// A menu entry with its key, and what it does when the pointer rests on
/// it. While `why_not` says why it cannot be chosen, it is greyed out, and
/// the pointer on it shows why.
fn item(ui: &mut egui::Ui, why_not: Option<&str>, text: &str, key: &str, hover: &str) -> bool {
    let button = egui::Button::new(text).shortcut_text(key);
    let mut item = ui.add_enabled(why_not.is_none(), button);
    if !hover.is_empty() {
        item = item.on_hover_text(hover);
    }
    if let Some(why) = why_not {
        item = item.on_disabled_hover_text(why);
    }
    let clicked = item.clicked();
    if clicked {
        ui.close();
    }
    clicked
}

/// Brings the window of this title to the front, and its tab, when a menu
/// entry opens it: as it opens, and when it is open already behind others.
fn front(ui: &egui::Ui, title: &'static str) {
    crate::dock::bring_to_front(ui.ctx(), title);
}

/// A menu entry with its key.
fn entry(ui: &mut egui::Ui, why_not: Option<&str>, text: &str, key: &str) -> bool {
    item(ui, why_not, text, key, "")
}

/// A menu entry that says what it does when the pointer rests on it.
fn tip(ui: &mut egui::Ui, why_not: Option<&str>, text: &str, hover: &str) -> bool {
    item(ui, why_not, text, "", hover)
}

/// Why menu entries cannot be chosen now.
const NOT_REAL: &str = "Disconnect the real robot first: Robot > Disconnect";
const NOT_EDITING: &str = "Close the scene editor first";
const SCENE_CHANGED: &str = "Save or discard the scene's changes in the scene editor first";
const NOT_PAUSED: &str = "Pause first";
const ARM_STAYS: &str = "An arm stays where the scene puts it";
const NO_LASER: &str = "It needs a laser scanner, a 3D lidar, or a depth camera used as a \
                        scanner to map. Add one in Robot > Choose sensors…";
const SHOP_BUSY: &str = "Wait until Get robots has finished";
/// The open project in the menu bar.
const PROJECT: &str = "The project open now: File > Open project… and Save project. A • means \
                       changes that are not saved yet, in the program or the scene.";
const CONTINUE: &str = "Let the time run again";
const PAUSE: &str = "Stop the time, to look closely";
const START_AGAIN: &str = "Back to the start: the robot where the scene puts it, and the time \
                           at 0";
const STOP: &str = "Stops the robot at once: driving, the mission and the arm";

const OPEN_PROJECT: &str = "Take up a project again: its robot, scene, program and task, and \
                            where its real robot is";
const SAVE_PROJECT: &str = "Keep the robot, the scene, the program and its task, and where the \
                            real robot is, in one .robosim file";
const SAVE_PROJECT_AS: &str = "Save the project in a new file";
const VOICE: &str = "Speak to the robot, and what to install for it";
const AI_SETTINGS: &str = "Which AI writes programs, answers about runs and drives: a service on \
                           the internet, or a model on this computer";
const GET_ROBOTS: &str = "Robots from many makers, ready to use";
const IMPORT: &str = "Step by step: a robot or scene file, a ROS map, or a robot on the network. \
                      A 3D model for the scene: Scene > Add a 3D model…";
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
const NO_ARM: &str = "For robot arms, and robots that carry one, which Robot properties… can \
                      add. Others have the Drive pad.";
/// For a robot that carries an arm, in the panel.
const CARRIED_ARM: &str = "The arm on the robot: drag its tip or turn its joints, and use its \
                           tool. The robot stands still while the arm moves.";
const FAULTS_TIP: &str = "Make the simulated robot as imperfect as a real one";
const EDIT_SCENE: &str = "Add walls, things and places, and save the scene";
const MAPS: &str = "Drive around so the robot maps the place, then keep the map as a scene";
const FLOOR_PLAN: &str = "A picture of a building's plan becomes a scene: dark lines become walls";
const PROGRAM: &str = "Tell it what to do: in plain words, or write or record a Python program";
const MAP_PLACE: &str = "Step by step: map a real place with the robot, and make a scene of it";
const BY_HAND: &str = "Map a room with a 2D lidar, such as an RPLIDAR, carried by hand and \
                       plugged into this computer: no robot needed";
const REPLAY: &str = "Play a ROS 2 recording of a robot, a bag, as if the robot were connected now";
const SETTINGS: &str = "Style, graphics, updates, data folder and robot addresses, in one place";
const RESET_LAYOUT: &str = "Programs, navigation, graphs and the terminal go below the 3D view \
                            again, and the other windows float";
const NAVIGATION: &str = "A route of spots and places to go to, and the map that it draws";

/// What each export is for.
fn export_tip(format: Format) -> &'static str {
    match format {
        Format::Gazebo => "The robot and the scene as a world for the Gazebo simulator",
        Format::Mujoco => "The robot and the scene as a file for the MuJoCo simulator",
        Format::Isaac => "The robot and the scene for NVIDIA Isaac Sim, driven over ROS 2",
        Format::Urdf => "URDF files for PyBullet, RViz, Webots, Isaac Sim and others",
    }
}

impl Menus<'_, '_> {
    /// The entry that opens the wizard that adds a 3D model to the scene.
    fn add_model(&mut self, ui: &mut egui::Ui) {
        let why_not = self.session.is_real().then_some(NOT_REAL);
        if tip(ui, why_not, "Add a 3D model…", ADD_MODEL) {
            self.editor.add_model(self.session, self.options);
            front(ui, "Add a 3D model");
        }
    }

    /// Scene > Add a robot here…: a robot of the data folder, to place with
    /// a click in the view. While it waits for the click, the entry stops it.
    fn add_robot(&mut self, ui: &mut egui::Ui) {
        if self.options.add_robot.is_some() {
            let text = "Click where the robot goes (Esc stops)";
            if tip(ui, None, text, crate::crew::ADD_ROBOT) {
                self.options.add_robot = None;
            }
            return;
        }
        let why_not = crate::crew::cannot_add(self.session, self.options, self.editor.open);
        let mut chosen = None;
        ui.add_enabled_ui(why_not.is_none(), |ui| {
            ui.menu_button("Add a robot here…", |ui| {
                ui.weak(crate::crew::SLOWER);
                for file in &self.files.0.robots {
                    if ui.button(label(file)).clicked() {
                        chosen = Some(file.clone());
                        ui.close();
                    }
                }
            })
            .response
            .on_hover_text(crate::crew::ADD_ROBOT);
        })
        .response
        .on_disabled_hover_text(why_not.unwrap_or_default());
        if chosen.is_some() {
            self.options.add_robot = chosen;
            // The next click is for the robot only.
            self.options.place_robot = false;
        }
    }

    /// Each window that docks, to show or hide it, and the first layout.
    /// The open ones come first, to bring to the front.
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
        let real = self.session.is_real();
        let show = &mut *self.show;
        // As the windows are titled.
        let windows = [
            (&mut show.program, "Program"),
            (&mut show.navigation, "Navigation"),
            (&mut show.missions, "AI missions"),
            (&mut self.graphs.open, "Graphs"),
            (&mut show.terminal, "Terminal"),
            (&mut show.python, "Python setup"),
            (&mut self.shop.open, "Get robots"),
            (&mut show.displays, "Displays"),
            (&mut show.sensors, "Sensors"),
            (&mut show.fit, "Choose sensors"),
            (&mut show.properties, "Robot properties"),
            (&mut self.voice.open, "Voice"),
        ];
        for (open, name) in windows {
            if ui.checkbox(open, name).changed() && *open {
                crate::dock::bring_to_front(&ctx, name);
            }
        }
        let faults = egui::Checkbox::new(&mut show.faults, "Faults");
        ui.add_enabled(!real, faults)
            .on_disabled_hover_text(NOT_REAL);
        ui.separator();
        if tip(ui, None, "Reset layout", RESET_LAYOUT) {
            crate::dock::reset_layout();
        }
    }

    /// Returns whether to quit.
    fn ui(&mut self, ui: &mut egui::Ui) -> bool {
        let mut quit = false;
        let real = self.session.is_real();
        let editing = self.editor.open;
        let not_real = real.then_some(NOT_REAL);
        let not_editing = editing.then_some(NOT_EDITING);
        // For what changes the robot, the scene, the project or the time.
        let free = not_real.or(not_editing);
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
            if item(ui, free, "Open project…", "Ctrl+O", OPEN_PROJECT) {
                self.show.project = Some(Ask::Open);
            }
            if item(ui, free, "Save project", "Ctrl+S", SAVE_PROJECT) {
                self.show.project = Some(Ask::Save);
            }
            if tip(ui, free, "Save project as…", SAVE_PROJECT_AS) {
                self.show.project = Some(Ask::SaveAs);
            }
            ui.separator();
            if tip(ui, None, "Import…", IMPORT) {
                self.importer.open = true;
                front(ui, "Import");
            }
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
            })
            .response
            .on_disabled_hover_text(SHOP_BUSY);
            ui.separator();
            if tip(ui, None, "Open data folder", DATA) {
                update::open_page(&self.files.0.folder().to_string_lossy());
            }
            if tip(ui, None, "Reload files", RELOAD) {
                self.files.0.refresh();
            }
            ui.separator();
            quit = entry(ui, None, "Quit", "");
        });
        ui.menu_button("Robot", |ui| {
            ui.add_enabled_ui(free.is_none(), |ui| {
                ui.menu_button("Choose a robot", |ui| {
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
            })
            .response
            .on_disabled_hover_text(free.unwrap_or_default());
            if tip(ui, None, "Get robots…", GET_ROBOTS) {
                self.shop.open = true;
                front(ui, "Get robots");
            }
            ui.separator();
            if tip(ui, not_editing, "Connect to a real robot…", WATCH) {
                self.real.show(Purpose::Watch);
                front(ui, "real robot");
            }
            if tip(ui, not_editing, "Run on the real robot…", DRIVE) {
                self.real.show(Purpose::Drive);
                front(ui, "real robot");
            }
            if tip(ui, not_real, "Read from a real robot…", READ) {
                self.importer.read_robot();
                front(ui, "Import");
            }
            if tip(ui, not_editing, "Map a real place…", MAP_PLACE) {
                // The Map tab of the Navigation window, at its steps.
                self.show.mapping = true;
                self.show.navigation = true;
                front(ui, "Navigation");
            }
            if tip(ui, not_editing, "Map with a lidar in your hand…", BY_HAND) {
                crate::feeds::open(ui.ctx(), crate::feeds::Which::Lidar);
            }
            if tip(ui, not_editing, "Replay a recording…", REPLAY) {
                crate::feeds::open(ui.ctx(), crate::feeds::Which::Replay);
            }
            if real && tip(ui, None, "Disconnect", "Back to the simulation") {
                restart(self.session, self.options);
            }
            ui.separator();
            let put = free.or(self.session.is_arm().then_some(ARM_STAYS));
            let text = if self.options.place_robot {
                "Click where, drag the way it faces"
            } else {
                "Put it somewhere…"
            };
            if tip(ui, put, text, PUT) {
                self.options.place_robot = !self.options.place_robot;
            }
            if tip(ui, None, "Navigation…", NAVIGATION) {
                self.show.navigation = true;
                front(ui, "Navigation");
            }
            if tip(ui, None, "Sensors…", "See what its sensors sense now") {
                self.show.sensors = true;
                front(ui, "Sensors");
            }
            if tip(ui, not_real, "Choose sensors…", "Add or remove sensors") {
                self.show.fit = true;
                // Its sensors' coverage shows; the toolbar button hides it.
                self.show.coverage = true;
                front(ui, "Choose sensors");
            }
            let hover = "Size, speeds and where its sensors are, without editing its file";
            if tip(ui, not_real, "Robot properties…", hover) {
                self.show.properties = true;
                front(ui, "Robot properties");
            }
            // Any robot with joints: of its 3D model, or of its arm.
            let why_not = crate::body::why_not(&self.session.cfg);
            if tip(ui, why_not, "Poses…", crate::body::MENU_TIP) {
                self.show.body = true;
                front(ui, crate::body::TITLE);
            }
            if tip(ui, not_real, "Faults…", FAULTS_TIP) {
                self.show.faults = true;
                front(ui, "Faults");
            }
            if tip(ui, None, "Graphs…", "Live graphs of what the robot does") {
                self.graphs.open = true;
                front(ui, "Graphs");
            }
            let hover = "Record what the robot does, play it back, and compare it with a ghost";
            if tip(ui, None, "Runs and ghost…", hover) {
                // The Runs tab of the Navigation window.
                self.show.runs = true;
                self.show.navigation = true;
                front(ui, "Navigation");
            }
        });
        ui.menu_button("Scene", |ui| {
            let changed = self.options.edited.is_some().then_some(SCENE_CHANGED);
            let choose = free.or(changed);
            ui.add_enabled_ui(choose.is_none(), |ui| {
                ui.menu_button("Choose a scene", |ui| {
                    let scenes = self.files.0.scenes.clone();
                    for file in scenes {
                        if ui
                            .selectable_label(file == self.options.scene, label(&file))
                            .clicked()
                        {
                            let robot = self.options.robot.clone();
                            let files = &mut *self.files;
                            let pair = use_pair(robot, file, self.session, self.options, files);
                            if let Err(e) = pair {
                                self.session.error = Some(format!("{e:#}"));
                            }
                            ui.close();
                        }
                    }
                });
            })
            .response
            .on_disabled_hover_text(choose.unwrap_or_default());
            if tip(ui, None, "Scenes…", SCENES) {
                self.show.scenes = true;
                front(ui, SCENES_TITLE);
            }
            ui.separator();
            let open = editing.then_some("The scene editor is open already");
            if tip(ui, not_real.or(open), "Scene editor…", EDIT_SCENE) {
                self.editor.start(self.session, self.options);
            }
            self.add_model(ui);
            self.add_robot(ui);
            let laser = self.session.cfg.lidar().is_some();
            let maps = match (self.session.is_arm(), laser) {
                (true, _) => Some("An arm does not drive around to map"),
                (false, false) => Some(NO_LASER),
                (false, true) => not_editing,
            };
            if tip(ui, maps, "Map and make a scene from it", MAPS) {
                self.show.map = true;
                self.show.laser = true;
                self.show.open_map = true;
                self.show.navigation = true;
                front(ui, "Navigation");
            }
            if tip(ui, not_real, "Make a scene from a floor plan…", FLOOR_PLAN) {
                self.importer.floor_plan();
            }
        });
        ui.menu_button("Run", |ui| {
            let paused = self.session.paused;
            let (text, hover) = if paused {
                ("Continue", CONTINUE)
            } else {
                ("Pause", PAUSE)
            };
            if item(ui, free, text, "P", hover) {
                self.session.paused = !paused;
            }
            let step = free.or((!paused).then_some(NOT_PAUSED));
            if entry(ui, step, "Step 0.05 s", ".") {
                self.session.step();
            }
            // It asks first, as the keys do.
            if item(ui, free, "Start again…", "R, F5", START_AGAIN) {
                self.show.restart = true;
            }
            ui.add_enabled_ui(free.is_none(), |ui| {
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
            })
            .response
            .on_disabled_hover_text(free.unwrap_or_default());
            ui.separator();
            if item(ui, None, "Stop the robot", "Space", STOP) {
                self.session.stop_now();
            }
        });
        ui.menu_button("Program", |ui| {
            if tip(ui, None, "Program…", PROGRAM) {
                self.show.program = true;
                front(ui, "Program");
            }
            if tip(ui, None, "Voice…", VOICE) {
                self.voice.open = true;
                front(ui, "Voice");
            }
            if tip(ui, None, "AI settings…", AI_SETTINGS) {
                self.show.ai = true;
                front(ui, "AI settings");
            }
            let missions = "The robot plans a task in steps and does it, with photos and tests";
            if tip(ui, None, "AI missions…", missions) {
                self.show.missions = true;
                front(ui, "AI missions");
            }
            ui.separator();
            let python = "Robo-Sim's own Python, its extras, or this computer's Python";
            if tip(ui, None, "Python setup…", python) {
                self.show.python = true;
                front(ui, "Python setup");
            }
            let terminal = "Run commands, such as pip install, with the chosen Python";
            if tip(ui, None, "Terminal…", terminal) {
                self.show.terminal = true;
                front(ui, "Terminal");
            }
        });
        ui.menu_button("View", |ui| {
            if entry(ui, None, "Displays…", "") {
                self.show.displays = true;
                front(ui, "Displays");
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
            let arm = self.session.is_arm();
            let pad = egui::Checkbox::new(&mut self.show.pad, "Drive pad");
            let pad = ui.add_enabled(!arm, pad).on_hover_text(PAD);
            pad.on_disabled_hover_text("For robots that drive. An arm has Move the arm.");
            // Also for an arm that a wheeled or legged robot carries.
            let has_arm = self.session.has_arm();
            let moves = egui::Checkbox::new(&mut self.show.arm, "Move the arm");
            let moves = ui.add_enabled(has_arm, moves).on_hover_text(ARM);
            moves.on_disabled_hover_text(NO_ARM);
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
            ui.label("Style");
            let mut theme = self.files.1.theme;
            for this in Theme::ALL {
                ui.radio_value(&mut theme, this, this.name());
            }
            if theme != self.files.1.theme {
                self.files.1.theme = theme;
                self.files.0.save_settings(&self.files.1);
                set_theme(ui.ctx(), theme);
            }
            ui.separator();
            if entry(ui, None, "Zoom to robot", "") {
                self.options.look = true;
            }
            let follow =
                egui::Button::selectable(self.show.follow, "Follow the robot").shortcut_text("F");
            if ui.add(follow).clicked() {
                self.show.follow = !self.show.follow;
                ui.close();
            }
            let mut side = !self.files.1.panel_hidden;
            let item = ui.checkbox(&mut side, "Side panel");
            if item.on_hover_text(SIDE).changed() {
                self.files.1.panel_hidden = !side;
                self.files.0.save_settings(&self.files.1);
            }
            ui.checkbox(&mut self.show.toolbar, "Toolbar")
                .on_hover_text(TOOLBAR);
            ui.checkbox(&mut self.show.coverage, "Sensor coverage")
                .on_hover_text("Shows what each sensor sees, around the robot in the 3D view.");
            let reach = egui::Checkbox::new(&mut self.show.reach, "Arm reach");
            let reach = ui.add_enabled(has_arm, reach);
            let reach = reach.on_hover_text(crate::reach::TIP);
            reach.on_disabled_hover_text(NO_ARM);
            ui.menu_button("Windows", |ui| self.windows(ui));
            ui.separator();
            if tip(ui, None, "Settings…", SETTINGS) {
                self.show.settings = true;
                front(ui, "Settings");
            }
        });
        ui.menu_button("Help", |ui| {
            if entry(ui, None, "User guide", "F1") {
                update::open_page("https://github.com/jmazyar/Robo-Sim/blob/main/docs/guide.md");
            }
            if entry(ui, None, "Welcome", "") {
                self.show.welcome = true;
                front(ui, "Welcome to Robo-Sim");
            }
            if entry(ui, None, "Keyboard shortcuts", "") {
                self.show.keys = true;
                front(ui, "Keyboard shortcuts");
            }
            ui.separator();
            if entry(ui, None, "About Robo-Sim", "") {
                self.show.about = true;
                front(ui, "About Robo-Sim");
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
        ("R, F5", "Start again"),
        ("F", "Follow the robot with the camera"),
        ("Right drag", "Turn the view"),
        ("Middle drag", "Move the view"),
        ("Wheel", "Zoom"),
        ("Left drag", "Turn the view"),
        ("Shift+left drag", "Move the view"),
        ("Double-click", "Show the whole scene again"),
        ("Ctrl+O", "Open a project"),
        ("Ctrl+S", "Save the project"),
        ("F1", "The user guide"),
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

/// The title of the window that manages the scenes.
const SCENES_TITLE: &str = "Scenes";
const SCENES: &str = "Your scenes and the samples: use, rename, edit or delete them";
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
        let all = ui.add_enabled(free, egui::Button::new("Tick all"));
        if all.clicked() {
            let all = own.iter().filter(|f| f.as_path() != in_use);
            state.ticked = all.map(|f| f.to_path_buf()).collect();
        }
        let none = ui.add_enabled(free, egui::Button::new("Tick none"));
        if none.clicked() {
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

/// The buttons that stop, pause and start the robot again, and the panel's
/// error and notice. Returns whether Undo was clicked.
fn controls(
    ui: &mut egui::Ui,
    session: &mut Session,
    show: &mut Show,
    editing: bool,
    can_undo: bool,
) -> bool {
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
                .on_disabled_hover_text(NOT_PAUSED)
                .clicked()
            {
                session.step();
            }
            let again = ui.button("Start again…").on_hover_text(START_AGAIN);
            if again.clicked() {
                show.restart = true;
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

/// Where to send the robot, and the keys and clicks that do.
fn goal(ui: &mut egui::Ui, session: &mut Session, options: &mut Mut<'_, Options>, show: &mut Show) {
    if !session.can_move() {
        return;
    }
    if let Some(arm) = session.arm {
        ui.label(RichText::new("Move the tool to").strong());
        // The sliders hold the goal in every frame: it counts as changed
        // only when they moved it.
        let before = options.tool;
        let [x, y, z] = &mut options.bypass_change_detection().tool;
        ui.add(egui::Slider::new(x, -arm.reach..=arm.reach).text("x  m"));
        ui.add(egui::Slider::new(y, -arm.reach..=arm.reach).text("y  m"));
        ui.add(egui::Slider::new(z, 0.02..=arm.reach).text("z  m"));
        if options.tool != before {
            options.set_changed();
        }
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
    } else if matches!(session.cfg.kind, RobotKind::Drone(_)) {
        let before = options.height;
        let height = &mut options.bypass_change_detection().height;
        ui.add(egui::Slider::new(height, 0.3..=5.0).text("height  m"))
            .on_hover_text("How high it flies for clicks on the floor");
        if options.height != before {
            options.set_changed();
        }
    } else if session.has_arm() {
        let text = if show.arm {
            "Hide the arm"
        } else {
            "Move the arm…"
        };
        if ui.button(text).on_hover_text(CARRIED_ARM).clicked() {
            show.arm = !show.arm;
        }
    }
    ui.add_space(4.0);
    let limits = crate::pad::limits(&session.cfg.kind);
    let sideways = limits.is_some_and(|l| l.aside > 0.0);
    let keys = sending_keys(session.is_arm(), sideways);
    egui::Grid::new("sending")
        .num_columns(2)
        .spacing([12.0, 3.0])
        .show(ui, |ui| {
            for (key, what) in keys {
                ui.label(RichText::new(key).monospace().strong());
                ui.label(what);
                ui.end_row();
            }
        });
    ui.weak(MORE_KEYS);
    let full = egui::vec2(ui.available_width(), 0.0);
    let button = egui::Button::new("Navigation…").min_size(full);
    if ui.add(button).on_hover_text(NAVIGATION).clicked() {
        show.navigation = true;
        front(ui, "Navigation");
    }
}

/// The keys and clicks that send and drive the robot, for the panel: what to
/// press, and what it does. The toolbar over the 3D view has buttons for the
/// rest, and Help > Keyboard shortcuts lists them all.
fn sending_keys(arm: bool, sideways: bool) -> Vec<(&'static str, &'static str)> {
    let mut keys = if arm {
        vec![
            (SEND, "Move the tool there, at the height above"),
            (ADD_STOP, "Add that as the next step"),
        ]
    } else {
        vec![
            (SEND, "Go there"),
            (ADD_STOP, "Add a stop"),
            (AIM, "Go there, facing the way dragged"),
            ("Arrows, W A S D", "Drive by hand"),
        ]
    };
    if sideways && !arm {
        keys.push(("Q, E", "Step sideways"));
    }
    keys.push(("Space", "Stop"));
    keys
}

const MORE_KEYS: &str = "The buttons over the 3D view pause, start again and move the view. \
                         Help > Keyboard shortcuts lists all keys.";

const PUT: &str = "Click where it is to stand, and drag the way it is to face. Hold Shift as \
                   you let go to keep that from it: can it find itself?";

/// How long the hint on sending the robot stays, after a plain click.
const HINT_TIME: Duration = Duration::from_secs(3);

const CLICK_HINT: &str = "on the floor sends the robot there. A drag turns the view.";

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
                ui.label(format!("{SEND} {CLICK_HINT}"));
            });
        });
    ctx.request_repaint_after(HINT_TIME.saturating_sub(at.elapsed()));
}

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
        for tip in tips.iter() {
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

    fn has(keys: &[(&str, &str)], key: &str) -> bool {
        keys.iter().any(|(k, _)| *k == key)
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

    #[test]
    fn the_panel_lists_the_real_keys() {
        let wheels = sending_keys(false, true);
        let keys = ["Arrows, W A S D", "Q, E", "Space"];
        for key in [SEND, ADD_STOP, AIM].into_iter().chain(keys) {
            assert!(has(&wheels, key), "{key} is missing");
        }
        // Pausing and starting again are buttons over the 3D view.
        for key in ["P", "R"] {
            assert!(!has(&wheels, key), "{key} is on the toolbar");
        }
        let straight = sending_keys(false, false);
        assert!(!has(&straight, "Q, E"), "it cannot step sideways");
        // An arm's tool goes where it is sent, and keys do not drive it.
        let arm = sending_keys(true, true);
        assert!(has(&arm, SEND) && has(&arm, ADD_STOP));
        for key in [AIM, "Arrows, W A S D", "Q, E"] {
            assert!(!has(&arm, key), "{key} is not for arms");
        }
    }
}
