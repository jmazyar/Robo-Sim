//! One window for all of the app's settings. They are kept in settings.toml,
//! in the data folder. A tree on the left picks the section on the right.

use crate::Show;
use crate::library::{Angles, Graphics, Library, Settings, Theme, WhichPython, label};
use crate::panel::{Files, MENU_HEIGHT, PANEL_WIDTH};
use crate::real::RealWindow;
use crate::text_menu;
use crate::theme::set_theme;
use crate::update::{self, Updater};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::RichText;

const ABOUT: &str = "Every change is saved at once, in settings.toml in the data folder.";
const THEME: &str = "The colours of the panels, menus and windows.";
const GRAPHICS: &str = "How much the 3D view draws. Light uses the least power and suits slow \
                        computers and laptops on battery.";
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
const WELCOME: &str = "The window with the first steps. It shows at the next start, and closing \
                       it there turns this off again. Help > Welcome shows it at any time.";

/// The width of the tree of sections, on the left.
const TREE_WIDTH: f32 = 140.0;

/// The groups of the tree, with their sections.
const GROUPS: [(&str, &[Section]); 4] = [
    ("Appearance", &[Section::Look, Section::Units]),
    ("Programs", &[Section::Ai, Section::Python]),
    ("Robots", &[Section::RealRobots, Section::Start]),
    ("App", &[Section::Updates, Section::Folder]),
];

/// One section of the settings window.
#[derive(Clone, Copy, PartialEq, Eq, Default)]
enum Section {
    #[default]
    Look,
    Units,
    Ai,
    Python,
    RealRobots,
    Start,
    Updates,
    Folder,
}

impl Section {
    fn name(self) -> &'static str {
        match self {
            Section::Look => "Look",
            Section::Units => "Units",
            Section::Ai => "AI",
            Section::Python => "Python",
            Section::RealRobots => "Real robots",
            Section::Start => "Start",
            Section::Updates => "Updates",
            Section::Folder => "Data folder",
        }
    }
}

/// The section the settings window shows.
#[derive(Resource, Default)]
pub struct SettingsPage(Section);

pub fn window(
    mut contexts: EguiContexts,
    mut show: ResMut<Show>,
    mut files: ResMut<Files>,
    mut updater: ResMut<Updater>,
    mut real: ResMut<RealWindow>,
    mut page: ResMut<SettingsPage>,
) -> Result {
    if !show.settings {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let mut open = true;
    let mut changed = false;
    let mut welcome_now = false;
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
                    tree(ui, &mut page.0);
                });
                ui.separator();
                ui.vertical(|ui| {
                    let section = page.0;
                    egui::ScrollArea::vertical()
                        .id_salt("settings section")
                        .auto_shrink(false)
                        .show(ui, |ui| {
                            heading(ui, section.name());
                            changed = match section {
                                Section::Look => look(ui, settings),
                                Section::Units => units(ui, settings),
                                Section::Ai => {
                                    ai(ui, settings, &mut show.ai);
                                    false
                                }
                                Section::Python => {
                                    python(ui, settings, &mut show.python);
                                    false
                                }
                                Section::RealRobots => real_robots(ui, settings, &mut real),
                                Section::Start => start(ui, settings, &mut welcome_now),
                                Section::Updates => updates(ui, settings, &mut updater),
                                Section::Folder => {
                                    folder(ui, library);
                                    false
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
    ui.horizontal_wrapped(|ui| {
        ui.label("Panels").on_hover_text(THEME);
        ui.radio_value(&mut settings.theme, Theme::Dark, "Dark");
        ui.radio_value(&mut settings.theme, Theme::Light, "Light");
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
    changed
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

fn heading(ui: &mut egui::Ui, text: &str) {
    ui.add_space(6.0);
    ui.label(RichText::new(text).strong());
}
