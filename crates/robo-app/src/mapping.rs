//! A guide, step by step, to map a real place with a real robot, and to make
//! a scene of it to practise in. Each step leads to the app's own tools.

use crate::editor::Editor;
use crate::panel::{FROM_MAP, Files, MENU_HEIGHT, PANEL_WIDTH};
use crate::real::{Purpose, RealWindow, step};
use crate::session::Session;
use crate::theme::{green, orange};
use crate::{Options, Show};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::RichText;

const PAGES: [&str; 5] = ["Connect", "Drive", "Save", "Make a scene", "Use it"];

const CONNECT: &str = "Connect the app to the robot, in the real robot window. It only \
                       listens at first, so nothing moves yet.";
const CONNECT_WHY: &str = "The app draws the map from what the robot's laser scanner sees. No \
                           robot at hand? Choose Practise with a virtual robot there.";
const NO_LASER: &str = "This robot has nothing to map with: it needs a laser scanner, a 3D \
                        lidar, or a depth camera used as a scanner, in Robot > Choose sensors. A \
                        map from the robot's own SLAM still works: see the next step.";
const BY_HAND: &str = "No robot? Carry a 2D lidar, such as an RPLIDAR, through the place by \
                       hand, plugged into this computer by USB. The app draws the map from it.";
const NO_ARM: &str = "An arm cannot map a place. Choose a robot on wheels or legs first.";
const LET_IT_DRIVE: &str = "First let the robot move: on the Drive page of the real robot window, \
                            set a low Max. speed, tick that the area is clear, and press Let it \
                            drive. Until then the app only listens.";
const DRIVE: &str = "Then drive the robot slowly through every room and corridor. Hold the \
                     arrows of the Drive pad, or the arrow keys, or Ctrl+click on the floor \
                     (Cmd+click on a Mac) to send it there. Its own remote control works too. \
                     The red STOP button, or Space, stops it.";
const NOT_YET: &str = "Nothing moves yet: press Let it drive first.";
const PAD_LATER: &str = "After Let it drive, on the Drive page of the real robot window.";
const DRIVE_WHY: &str = "The map grows from what the laser sees. Slowly gives a sharp map. Come \
                         back to where you started now and then, so that the map closes up. \
                         Open the doors that it may go through.";
const OWN_MAP: &str = "If the robot makes its own map with SLAM, such as slam_toolbox, choose \
                       Use it beside its map on the Check page of the real robot window. The \
                       app then shows the robot's map instead of its own.";
const PAD: &str = "Arrows on the screen that drive the robot while you hold them";
const SHOW_MAP: &str = "Shows the map and the laser in the view, and opens the Navigation window \
                        at its map";
const DRAWING: &str = "The map is being drawn. It is purple in the view.";
const SAVE: &str = "When the map shows the whole place, save it.";
const SAVE_WHY: &str = "It is kept in the maps folder of the data folder, in the format of ROS. \
                        The real robot can later start from it and find where it stands.";
const SAVE_HINT: &str = "The same as Save map under Map in the Navigation window";
const NO_MAP_YET: &str = "There is no map yet. Drive the robot first.";
const ON_ROBOT: &str = "A robot with its own SLAM can also keep the map itself: Save on the \
                        robot, on the Drive page of the real robot window.";
const MAKE: &str = "Make a scene with every wall of the map.";
const MAKE_WHY: &str = "Then you can try missions in the real place, in the simulation, before \
                        the real robot does them. Small things, such as table legs, become thin \
                        posts. Remove what was only there by chance, such as a person, in the \
                        scene editor.";
const MAKE_HINT: &str = "The same as Make a practice scene from this map, under Map in the \
                         Navigation window";
const SAVE_FIRST: &str = "Drive the robot or save a map first.";
const WHILE_REAL: &str = "While the robot is connected, the scene is saved but not opened. \
                         Choose it after disconnecting.";
const PLACES: &str = "Add Places in the scene editor, with Marks > Place: the kitchen, the \
                      charger, a desk. Then the robot can be sent there by name, with a click \
                      or from a program.";
const EDIT_LATER: &str = "Disconnect the real robot first, or close the scene editor.";
const RUN: &str = "Test a mission here, then run it on the real robot. On its Drive page, \
                   choose the map saved for this scene as Map, so that the robot starts from \
                   it.";

/// What the guide remembers between frames.
#[derive(Default)]
pub struct Guide {
    /// The page that the window shows, from 0.
    page: usize,
    /// A scene was made from the map.
    made: bool,
}

#[allow(clippy::too_many_arguments)] // a system, which gets what it needs
pub fn window(
    mut contexts: EguiContexts,
    mut show: ResMut<Show>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    mut files: ResMut<Files>,
    mut real: ResMut<RealWindow>,
    mut editor: ResMut<Editor>,
    mut guide: Local<Guide>,
) -> Result {
    if !show.mapping {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let drawn = !session.view.map.is_empty();
    let saved = options.map_file().exists();
    let made = guide.made || session.scene_name.contains(FROM_MAP);
    let done = [
        session.is_real(),
        drawn || saved,
        saved,
        made,
        made && !session.places.is_empty(),
    ];
    let guide = &mut *guide;
    let mut open = true;
    egui::Window::new("Map a real place")
        .open(&mut open)
        .resizable(false)
        .default_pos([PANEL_WIDTH + 40.0, MENU_HEIGHT + 80.0])
        .default_width(430.0)
        .show(ctx, |ui| {
            ui.set_width(430.0);
            // Every step, with a tick when it is done. A click goes there.
            ui.horizontal_wrapped(|ui| {
                for (i, name) in PAGES.iter().enumerate() {
                    let mut text = RichText::new(format!("{} {name}", i + 1));
                    if done[i] {
                        text = RichText::new(format!("✔ {} {name}", i + 1)).color(green());
                    }
                    if ui.selectable_label(guide.page == i, text).clicked() {
                        guide.page = i;
                    }
                }
            });
            ui.separator();
            match guide.page {
                0 => connect(ui, &session, &mut real),
                1 => drive(ui, &session, &mut show, &mut real, drawn),
                2 => save(ui, &mut session, &options, drawn),
                3 => {
                    if make(ui, &mut session, &mut options, &mut files, made) {
                        guide.made = true;
                    }
                }
                _ => use_it(ui, &mut session, &mut options, &mut editor, &mut real),
            }
            ui.separator();
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(guide.page > 0, egui::Button::new("Back"))
                    .clicked()
                {
                    guide.page -= 1;
                }
                if let Some(next) = PAGES.get(guide.page + 1)
                    && ui.button(format!("Next: {next}")).clicked()
                {
                    guide.page += 1;
                }
            });
        });
    show.mapping = open;
    Ok(())
}

fn connect(ui: &mut egui::Ui, session: &Session, real: &mut RealWindow) {
    step(ui, 1, "Connect to the real robot", session.is_real());
    ui.label(CONNECT);
    ui.weak(CONNECT_WHY);
    if session.is_arm() {
        ui.colored_label(orange(), NO_ARM);
    } else if session.cfg.lidar().is_none() {
        ui.colored_label(orange(), NO_LASER);
    }
    if session.is_real() {
        let connected = if session.is_practice() {
            "Connected to a virtual robot."
        } else {
            "Connected."
        };
        ui.colored_label(green(), connected);
    } else if ui.button("Open the real robot window").clicked() {
        real.connect_to();
    }
    ui.add_space(4.0);
    ui.weak(BY_HAND);
    if ui.button("Map with a lidar in your hand…").clicked() {
        crate::feeds::open(ui.ctx(), crate::feeds::Which::Lidar);
    }
}

fn drive(
    ui: &mut egui::Ui,
    session: &Session,
    show: &mut Show,
    real: &mut RealWindow,
    drawn: bool,
) {
    step(ui, 2, "Drive it around slowly", drawn);
    ui.label(LET_IT_DRIVE);
    // The simulation always moves; a real robot once it may drive.
    let moves = session.can_move();
    if !moves {
        ui.colored_label(orange(), NOT_YET);
        if ui.button("Open the Drive page").clicked() {
            real.drive_page();
        }
    }
    ui.add_space(4.0);
    ui.label(DRIVE);
    ui.weak(DRIVE_WHY);
    ui.add_space(4.0);
    ui.weak(OWN_MAP);
    if session.real_robot().and_then(|r| r.robot_map) == Some(true) {
        ui.colored_label(green(), "The map is the robot's own, from its SLAM.");
    }
    ui.horizontal(|ui| {
        let pad = ui.add_enabled(moves, egui::Button::new("Drive pad"));
        let pad = pad.on_hover_text(PAD).on_disabled_hover_text(PAD_LATER);
        if pad.clicked() {
            show.pad = true;
            crate::dock::bring_to_front(ui.ctx(), "Drive pad");
        }
        if ui.button("Show the map").on_hover_text(SHOW_MAP).clicked() {
            show.map = true;
            show.laser = true;
            show.open_map = true;
            show.navigation = true;
            crate::dock::bring_to_front(ui.ctx(), "Navigation");
        }
    });
    if drawn {
        ui.colored_label(green(), DRAWING);
    } else {
        ui.weak("No map yet. It starts when the laser sees something.");
    }
}

fn save(ui: &mut egui::Ui, session: &mut Session, options: &Options, drawn: bool) {
    let file = options.map_file();
    step(ui, 3, "Save the map", file.exists());
    ui.label(SAVE);
    ui.weak(SAVE_WHY);
    let button = ui.add_enabled(drawn, egui::Button::new("Save map"));
    if button
        .on_hover_text(SAVE_HINT)
        .on_disabled_hover_text(NO_MAP_YET)
        .clicked()
    {
        session.save_map(file.clone());
    }
    if file.exists() {
        ui.colored_label(green(), format!("Saved as {}", file.display()));
    }
    ui.weak(ON_ROBOT);
}

/// Returns whether a scene was made.
fn make(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
    made: bool,
) -> bool {
    step(ui, 4, "Make a scene from the map", made);
    ui.label(MAKE);
    ui.weak(MAKE_WHY);
    let can = !session.view.map.is_empty() || options.map_file().exists();
    let button = ui.add_enabled(can, egui::Button::new("Make a scene from it"));
    let clicked = button
        .on_hover_text(MAKE_HINT)
        .on_disabled_hover_text(SAVE_FIRST)
        .clicked();
    if session.is_real() {
        ui.weak(WHILE_REAL);
    }
    clicked && crate::panel::make_scene(session, options, files)
}

fn use_it(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &mut Options,
    editor: &mut Editor,
    real: &mut RealWindow,
) {
    step(ui, 5, "Use it", !session.places.is_empty());
    ui.label(PLACES);
    let can_edit = !session.is_real() && !editor.open;
    let button = ui.add_enabled(can_edit, egui::Button::new("Scene editor"));
    if button.on_disabled_hover_text(EDIT_LATER).clicked() {
        editor.start(session, options);
    }
    if !session.places.is_empty() {
        let text = format!("This scene has {} places.", session.places.len());
        ui.colored_label(green(), text);
    }
    ui.add_space(4.0);
    ui.label(RUN);
    if ui.button("Run on the real robot…").clicked() {
        real.show(Purpose::Drive);
    }
}
