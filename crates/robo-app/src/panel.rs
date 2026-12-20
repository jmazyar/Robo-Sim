//! The control panel on the left.

use crate::editor::Editor;
use crate::graphs::Graphs;
use crate::importer::Importer;
use crate::library::{Graphics, Library, Settings, Theme, id, label};
use crate::real::{Purpose, RealWindow};
use crate::session::Session;
use crate::shop::Shop;
use crate::update::{self, Updater};
use crate::view::{Pace, Shapes};
use crate::{Options, Show, ViewMode, restart};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::{Color32, RichText};
use robo_brain::{GridMap, State};
use robo_models::export::Format;
use robo_msgs::RobotKind;
use robo_sim::Scene;
use robo_sim::suite::{Goal, Hand};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};

pub const PANEL_WIDTH: f32 = 310.0;
/// Of the menu bar above everything, and the status bar below.
pub const MENU_HEIGHT: f32 = 30.0;
pub const STATUS_HEIGHT: f32 = 28.0;

/// The panel is drawn light instead of dark.
static LIGHT: AtomicBool = AtomicBool::new(false);

pub fn set_theme(ctx: &egui::Context, theme: Theme) {
    LIGHT.store(theme == Theme::Light, Ordering::Relaxed);
    ctx.set_theme(match theme {
        Theme::Dark => egui::Theme::Dark,
        Theme::Light => egui::Theme::Light,
    });
}

/// `dark` on the dark panel, and `light` on the light one, so that both can
/// be read.
pub fn themed(dark: Color32, light: Color32) -> Color32 {
    let light_panel = LIGHT.load(Ordering::Relaxed);
    if light_panel { light } else { dark }
}

const fn rgb(r: u8, g: u8, b: u8) -> Color32 {
    Color32::from_rgb(r, g, b)
}

pub fn green() -> Color32 {
    themed(rgb(120, 220, 140), rgb(25, 135, 60))
}

pub fn orange() -> Color32 {
    themed(rgb(255, 180, 90), rgb(190, 100, 0))
}

pub fn red() -> Color32 {
    themed(rgb(255, 120, 110), rgb(200, 40, 30))
}

pub fn blue() -> Color32 {
    themed(rgb(120, 180, 255), rgb(30, 100, 200))
}

/// The colours of the "built with" badges, as on the project page.
const RUST: Color32 = rgb(0xCE, 0x42, 0x2B);
const BEVY: Color32 = rgb(0x23, 0x23, 0x26);
const EGUI: Color32 = rgb(0x4B, 0x6E, 0xAF);
const RAPIER: Color32 = rgb(0x2F, 0x85, 0x5A);
const ZENOH: Color32 = rgb(0x0A, 0x5B, 0xAA);

/// The scenes that come with the app as examples, apart from the empty floor.
const SAMPLES: [&str; 2] = ["warehouse", "workcell"];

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
    mut mode: ResMut<ViewMode>,
    mut importer: ResMut<Importer>,
    mut exit: MessageWriter<AppExit>,
    pace: Res<Pace>,
    shapes: Res<Shapes>,
) -> Result {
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
                    updater: &mut updater,
                    shop: &mut shop,
                    editor: &mut editor,
                    graphs: &mut graphs,
                    real: &mut real,
                    mode: &mut mode,
                    importer: &mut importer,
                };
                quit = menus.ui(ui);
            });
        });
    if quit {
        exit.write(AppExit::Success);
    }
    egui::Panel::bottom("status bar")
        .exact_size(STATUS_HEIGHT)
        .show(&mut root, |ui| status_bar(ui, &session));
    mode_bar(
        ctx,
        &mut mode,
        &mut session,
        &mut options,
        &mut editor,
        &mut show,
    );
    egui::Panel::left("panel")
        .exact_size(PANEL_WIDTH)
        .resizable(false)
        .show(&mut root, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.add_space(6.0);
                update_banner(ui, &mut updater, &files.0, &mut exit);
                what(ui, &mut session, &mut options, &mut files);
                ui.separator();
                controls(ui, &mut session, &options, editor.open);
                if *mode == ViewMode::Map {
                    map_tools(ui, &mut session, &mut options, &mut files, &mut mode);
                } else if !editor.open {
                    goal(ui, &mut session, &mut options, *mode);
                }
                ui.separator();
                status(ui, &session);
                ui.separator();
                ui.add_enabled_ui(!editor.open, |ui| {
                    real_robot(ui, &mut session, &mut options, &mut real);
                });
            });
        });
    if show.faults && !session.is_real() {
        let mut open = true;
        egui::Window::new("Faults")
            .open(&mut open)
            .resizable(false)
            .default_pos([PANEL_WIDTH + 20.0, MENU_HEIGHT + 60.0])
            .show(ctx, |ui| faults(ui, &mut session, &mut options));
        show.faults = open;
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
    if show.about {
        let mut open = true;
        egui::Window::new("About Robo-Sim")
            .open(&mut open)
            .resizable(false)
            .collapsible(false)
            .anchor(egui::Align2::CENTER_CENTER, [PANEL_WIDTH / 2.0, 0.0])
            .show(ctx, |ui| {
                credits(ui);
                performance(ui, &pace, &shapes, &session);
            });
        show.about = open;
    }
    if show.welcome {
        let mut open = true;
        let mut start = false;
        egui::Window::new("Welcome to Robo-Sim")
            .open(&mut open)
            .resizable(false)
            .collapsible(false)
            .anchor(egui::Align2::CENTER_CENTER, [PANEL_WIDTH / 2.0, 0.0])
            .show(ctx, |ui| start = welcome(ui));
        if !open || start {
            show.welcome = false;
            if !files.1.welcomed {
                files.1.welcomed = true;
                files.0.save_settings(&files.1);
            }
        }
    }
    Ok(())
}

/// The first steps, on the first start and from the Help menu. True when closed.
fn welcome(ui: &mut egui::Ui) -> bool {
    ui.set_max_width(420.0);
    let tips = [
        (
            "Send the robot somewhere",
            "Click on the floor. Shift+click adds stops after it. Space stops the robot.",
        ),
        (
            "Look around",
            "Drag with the right mouse button to turn the view, with the middle one to move it, \
             and scroll to zoom. In Look mode, the left button does the same, with Shift to move.",
        ),
        (
            "Pick a robot and a place",
            "Use the pickers on the left. File > Get robots… has many robots from many makers. \
             It starts on an empty floor: Scene > Edit scene builds your own place, and the \
             warehouse and workcell scenes are samples to load.",
        ),
        (
            "Draw a map",
            "In Map mode, a robot with a laser scanner draws the place while it drives. \
             Scene > Map and make a scene from it turns the map into a scene.",
        ),
        (
            "Take it to the real robot",
            "Robot > Run on the real robot… tests the mission, connects, checks what the robot \
             sends, and then lets it drive, slowly at first.",
        ),
    ];
    for (head, text) in tips {
        ui.label(RichText::new(head).strong());
        ui.label(text);
        ui.add_space(6.0);
    }
    ui.weak("Help > User guide explains everything. Help > Welcome shows this again.");
    ui.add_space(4.0);
    ui.button("Start").clicked()
}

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
    updater: &'a mut Updater,
    shop: &'a mut Shop,
    editor: &'a mut Editor,
    graphs: &'a mut Graphs,
    real: &'a mut RealWindow,
    mode: &'a mut ViewMode,
    importer: &'a mut Importer,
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

impl Menus<'_> {
    /// Returns whether to quit.
    fn ui(&mut self, ui: &mut egui::Ui) -> bool {
        let mut quit = false;
        let real = self.session.is_real();
        let editing = self.editor.open;
        if let Some(icon) = crate::icon::texture(ui.ctx()) {
            ui.add(egui::Image::from_texture((icon.id(), egui::vec2(18.0, 18.0))));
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
                                self.options.scene = file;
                                self.options.replay = None;
                                self.session.mission.clear();
                                restart(self.session, self.options);
                                ui.close();
                            }
                        }
                    });
                });
            });
            ui.separator();
            if entry(ui, true, "Get robots…", "") {
                self.shop.open = true;
            }
            if entry(ui, true, "Import…", "") {
                self.importer.open = true;
            }
            ui.add_enabled_ui(!self.shop.busy(), |ui| {
                ui.menu_button("Export", |ui| {
                    for format in Format::ALL {
                        if ui.button(format.name()).clicked() {
                            self.shop.export(self.options, self.files, format);
                            ui.close();
                        }
                    }
                });
            });
            ui.separator();
            if entry(ui, true, "Open data folder", "") {
                update::open_page(&self.files.0.folder().to_string_lossy());
            }
            if entry(ui, true, "Reload files", "") {
                self.files.0.refresh();
            }
            ui.separator();
            quit = entry(ui, true, "Quit", "");
        });
        ui.menu_button("Robot", |ui| {
            if entry(ui, !editing, "Connect to a real robot…", "") {
                self.real.show(Purpose::Watch);
            }
            if entry(ui, !editing, "Run on the real robot…", "") {
                self.real.show(Purpose::Drive);
            }
            if entry(ui, !real, "Read from a real robot…", "") {
                self.importer.read_robot();
            }
            if real && entry(ui, true, "Disconnect", "") {
                restart(self.session, self.options);
            }
            ui.separator();
            if entry(ui, true, "Stop", "Space") {
                self.session.stop();
            }
            if entry(ui, !real, "Faults…", "") {
                self.show.faults = true;
            }
            let carry = !real && !editing && !self.session.is_arm();
            if entry(ui, carry, "Carry it elsewhere", "")
                && let Ok(scene) = self.options.scene()
            {
                self.session.carry_away(&scene);
            }
            if entry(ui, true, "Sensors…", "") {
                self.show.sensors = true;
            }
            if entry(ui, true, "Graphs…", "") {
                self.graphs.open = true;
            }
            ui.separator();
            if entry(ui, true, "Get robots…", "") {
                self.shop.open = true;
            }
        });
        ui.menu_button("Scene", |ui| {
            let sim = !real && !editing;
            if entry(ui, !real, "Edit scene", "") && !editing {
                *self.mode = ViewMode::Edit;
                self.editor.start(self.session, self.options);
            }
            let maps = !self.session.is_arm() && self.session.cfg.lidar().is_some();
            if entry(ui, maps && !editing, "Map and make a scene from it", "") {
                set_mode(ViewMode::Map, self.mode, self.show);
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
        ui.menu_button("View", |ui| {
            for (this, name) in [
                (ViewMode::Look, "Look"),
                (ViewMode::Drive, "Drive"),
                (ViewMode::Map, "Map"),
            ] {
                let allowed = !editing
                    && (this != ViewMode::Map
                        || (!self.session.is_arm() && self.session.cfg.lidar().is_some()));
                let chosen = *self.mode == this;
                if ui
                    .add_enabled(allowed, egui::Button::selectable(chosen, name))
                    .clicked()
                {
                    set_mode(this, self.mode, self.show);
                    ui.close();
                }
            }
            ui.separator();
            ui.checkbox(&mut self.show.laser, "Laser");
            ui.checkbox(&mut self.show.map, "Map");
            ui.checkbox(&mut self.show.path, "Path");
            ui.checkbox(&mut self.show.frames, "Frames (tf)");
            ui.checkbox(&mut self.show.costmaps, "Costmaps and plan");
            ui.checkbox(&mut self.show.grid, "Floor grid");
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
            about(ui, self.updater, self.files);
        });
        quit
    }
}

/// Switches what a click does, from the menu.
fn set_mode(this: ViewMode, mode: &mut ViewMode, show: &mut Show) {
    *mode = this;
    if this == ViewMode::Map {
        show.map = true;
        show.laser = true;
    }
}

fn shortcuts(ui: &mut egui::Ui) {
    // A row without a key is a heading.
    let keys = [
        ("Space", "Stop the robot"),
        ("Arrow keys", "Drive it by hand"),
        ("Click", "Send it there, in Drive and Map"),
        ("Shift+click", "Add another stop"),
        ("P", "Pause or continue"),
        (".", "One small step while paused"),
        ("R", "Restart"),
        ("F", "Follow the robot with the camera"),
        ("Right drag", "Turn the view"),
        ("Middle drag", "Move the view"),
        ("Wheel", "Zoom"),
        ("Left drag", "Turn the view, in Look. With Shift: move it"),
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
fn status_bar(ui: &mut egui::Ui, session: &Session) {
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
            ui.label(
                RichText::new(format!("{:.0}°", tidy(pose.yaw().to_degrees(), 0))).monospace(),
            )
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
    }
    if let Some(scene) = scene {
        options.scene = scene;
        options.replay = None;
        session.mission.clear();
        restart(session, options);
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
    let scene = match (new.arm, id(&options.scene).as_str()) {
        // Large arms have no room between the tables.
        (Some(arm), "warehouse" | "workcell" | "empty") if arm.reach > 1.7 => Some("empty"),
        (Some(_), "warehouse") => Some("workcell"),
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

fn goal(ui: &mut egui::Ui, session: &mut Session, options: &mut Options, mode: ViewMode) {
    if !session.can_move() {
        return;
    }
    if let Some(arm) = session.arm {
        ui.label(RichText::new("Move the tool to").strong());
        ui.weak("Or click in the view: the tool goes there at the height set here.");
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
        program(ui, session);
    } else if mode == ViewMode::Look {
        ui.label(
            "Clicks do not move the robot now. Choose Drive above the view to send it somewhere.",
        )
        .on_hover_text("The arrow keys still drive it by hand.");
        mission(ui, session);
    } else {
        ui.label("Click on the floor to send the robot there.")
            .on_hover_text("Shift+click adds another stop. The arrow keys drive it by hand.");
        if matches!(session.cfg.kind, RobotKind::Drone(_)) {
            ui.add(egui::Slider::new(&mut options.height, 0.3..=5.0).text("height  m"));
        }
        mission(ui, session);
    }
}

/// What a click in the 3D view does, above the view.
fn mode_bar(
    ctx: &egui::Context,
    mode: &mut ViewMode,
    session: &mut Session,
    options: &mut Options,
    editor: &mut Editor,
    show: &mut Show,
) {
    // The editor also opens and closes by itself.
    if editor.open {
        *mode = ViewMode::Edit;
    } else if *mode == ViewMode::Edit {
        *mode = ViewMode::Drive;
    }
    let maps = !session.is_arm() && session.cfg.lidar().is_some();
    let modes = [
        (
            ViewMode::Look,
            "Look",
            "Clicks do not move the robot. Drag with the left button to turn the view, with Shift to move it.",
            true,
        ),
        (
            ViewMode::Drive,
            "Drive",
            "Click on the floor to send the robot there. Shift+click adds a stop.",
            true,
        ),
        (
            ViewMode::Map,
            "Map",
            "Drive it around to draw a map of the place, save the map, and make a scene from it.",
            maps,
        ),
        (
            ViewMode::Edit,
            "Edit scene",
            "Add, move and change the things in the scene.",
            !session.is_real(),
        ),
    ];
    egui::Area::new("modes".into())
        .fixed_pos(egui::pos2(PANEL_WIDTH + 12.0, MENU_HEIGHT + 10.0))
        .show(ctx, |ui| {
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                ui.horizontal(|ui| {
                    for (this, name, hint, allowed) in modes {
                        let allowed = allowed && (!editor.open || this == ViewMode::Edit);
                        let button = egui::Button::selectable(*mode == this, name);
                        let response = ui.add_enabled(allowed, button).on_hover_text(hint);
                        let response = if editor.open && this != ViewMode::Edit {
                            response.on_disabled_hover_text("Close the scene editor first.")
                        } else if this == ViewMode::Map {
                            response.on_disabled_hover_text(
                                "Only robots with a laser scanner draw a map.",
                            )
                        } else {
                            response.on_disabled_hover_text("Disconnect the real robot first.")
                        };
                        if response.clicked() && *mode != this {
                            *mode = this;
                            match this {
                                ViewMode::Edit => editor.start(session, options),
                                ViewMode::Map => {
                                    show.map = true;
                                    show.laser = true;
                                }
                                ViewMode::Look | ViewMode::Drive => {}
                            }
                        }
                    }
                });
            });
        });
}

/// Ends the name of a scene that is made from a map.
const FROM_MAP: &str = " from its map";

/// Saves the map, and makes a scene of it.
fn map_tools(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
    mode: &mut ViewMode,
) {
    ui.label(RichText::new("Map").strong());
    ui.label("Drive the robot around with clicks or the arrow keys. The map grows from what its laser scanner sees.");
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
                Ok(()) => *mode = ViewMode::Drive,
                Err(e) => session.error = Some(format!("No scene was made: {e:#}")),
            }
        }
        if !session.is_real() && ui.button("Start again").on_hover_text("R").clicked() {
            restart(session, options);
        }
    });
    if file.exists() {
        ui.weak(format!("Saved map: {}", file.display()));
    }
    ui.weak("A map from ROS, such as one from slam_toolbox, can be dropped on the window as its .yaml file.");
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
fn free_name(base: &str, scenes: &Path, maps: &Path) -> (String, String, PathBuf) {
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
fn mission(ui: &mut egui::Ui, session: &mut Session) {
    if session.mission.len() < 2 {
        return;
    }
    let arm = session.is_arm();
    let text: Vec<String> = session.mission.iter().map(|g| step_text(g, arm)).collect();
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

fn step_text(goal: &Goal, arm: bool) -> String {
    match goal {
        Goal::At([x, y, z]) if arm => format!("Go to {x:.2} {y:.2} {z:.2}"),
        Goal::Line { line: [x, y, z] } => format!("Straight to {x:.2} {y:.2} {z:.2}"),
        Goal::At([x, y, _]) => format!("{x:.1} {y:.1}"),
        Goal::Hand(Hand::Close) => "Close the gripper".into(),
        Goal::Hand(Hand::Open) => "Open the gripper".into(),
    }
}

/// An arm's steps, like the lines of a robot program. Each can be removed.
fn program(ui: &mut egui::Ui, session: &mut Session) {
    if session.mission.is_empty() {
        return;
    }
    ui.add_space(4.0);
    ui.label(RichText::new("Program").strong());
    let mut remove = None;
    egui::Grid::new("program").show(ui, |ui| {
        for (i, goal) in session.mission.iter().enumerate() {
            ui.label(format!("{}", i + 1));
            ui.label(step_text(goal, true));
            if ui.small_button("✖").on_hover_text("Remove this step").clicked() {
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

fn status(ui: &mut egui::Ui, session: &Session) {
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
                ui.label(RichText::new(format!("{:7.1} deg", angle.to_degrees())).monospace());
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

/// Makes the simulated robot as imperfect as real ones, or worse: its sensors,
/// its motors, and the connection to it.
fn faults(ui: &mut egui::Ui, session: &mut Session, options: &mut Options) {
    {
        let before = options.faults;
        let f = &mut options.faults;
        ui.strong("Sensors");
        ui.add(egui::Slider::new(&mut f.laser_noise, 0.0..=0.1).text("laser noise  m"));
        ui.add(percent(&mut f.lost_rays, 50.0).text("lost rays  %"));
        ui.add(percent(&mut f.lost_messages, 50.0).text("lost data  %"));
        ui.add(egui::Slider::new(&mut f.delay, 0.0..=0.4).text("delay  s"));
        ui.add(percent(&mut f.drift, 5.0).text("drift  %"))
            .on_hover_text("How wrong the wheels or feet measure the way");
        ui.add_space(6.0);
        ui.strong("Motors");
        ui.add(egui::Slider::new(&mut f.command_delay, 0.0..=0.5).text("command delay  s"));
        ui.add(egui::Slider::new(&mut f.deadband, 0.0..=0.2).text("slowest speed"))
            .on_hover_text("Slower commands do not move the robot: m/s, and rad/s for turning");
        ui.add(percent(&mut f.slip, 90.0).text("slip  %"))
            .on_hover_text("How much grip the wheels lose on a smooth floor");
        ui.add_space(6.0);
        ui.strong("Connection");
        ui.add(egui::Slider::new(&mut f.outage_every, 0.0..=120.0).text("breaks every  s"))
            .on_hover_text("Nothing is measured and no command arrives while it is broken");
        ui.add(egui::Slider::new(&mut f.outage_for, 0.0..=10.0).text("for  s"));
        f.outage_for = f.outage_for.min(f.outage_every);
        if ui.button("None").clicked() {
            *f = Default::default();
        }
        if *f != before {
            session.set_faults(*f);
        }
    }
}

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

fn about(ui: &mut egui::Ui, updater: &mut Updater, files: &mut Files) {
    ui.label(version());
    if update::enabled() {
        if ui
            .checkbox(&mut files.1.check_for_updates, "Check for updates")
            .changed()
        {
            files.0.save_settings(&files.1);
        }
        if ui
            .add_enabled(!updater.busy(), egui::Button::new("Check now"))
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
