//! The steps to map a real place with a real robot, or with a lidar carried
//! by hand, and to make a scene of it to practise in. They show in the Map
//! tab of the Navigation window, as a numbered list, and each step leads to
//! the app's own tools.

use crate::editor::Editor;
use crate::panel::{FROM_MAP, Files};
use crate::real::{Purpose, RealWindow};
use crate::session::Session;
use crate::theme::{green, orange};
use crate::{Options, Show};
use bevy::prelude::Mut;
use bevy_egui::egui;
use egui::RichText;

/// The steps, in order.
const TITLES: [&str; 5] = [
    "Connect to the real robot",
    "Drive it around slowly",
    "Save the map",
    "Make a scene from the map",
    "Use it",
];

const ABOUT: &str = "From a robot in a real place to a scene to practise in, in five steps. A \
                     click on a step opens it; a tick shows that it is done.";
const CONNECT: &str = "Connect the app to the robot, in the real robot window. It only \
                       listens at first, so nothing moves yet.";
const CONNECT_WHY: &str = "The app draws the map from what the robot's laser scanner sees. No \
                           robot at hand? Choose Practise with a virtual robot there.";
const NO_LASER: &str = "This robot has nothing to map with: it needs a laser scanner, a 3D \
                        lidar, or a depth camera used as a scanner, in Robots > Choose sensors. A \
                        map from the robot's own SLAM still works: see the next step.";
const BY_HAND: &str = "No robot? Carry a 2D lidar, such as an RPLIDAR, through the place by \
                       hand, plugged into this computer by USB. The app draws the map from it.";
const LET_IT_DRIVE: &str = "First let the robot move: on the Drive page of the real robot window, \
                            set a low Max. speed, tick that the area is clear, and press Let it \
                            drive. Until then the app only listens.";
const DRIVE: &str = "Then drive the robot slowly through every room and corridor. Hold the \
                     arrows of the Drive pad, or the arrow keys, or turn on Click to send \
                     (G) and click on the floor to send it there. Its own remote control works \
                     too. The red STOP button, or Space, stops it.";
const NOT_YET: &str = "Nothing moves yet: press Let it drive first.";
const PAD_LATER: &str = "After Let it drive, on the Drive page of the real robot window.";
const DRIVE_WHY: &str = "The map grows from what the laser sees. Slowly gives a sharp map. Come \
                         back to where you started now and then, so that the map closes up. \
                         Open the doors that it may go through.";
const OWN_MAP: &str = "If the robot makes its own map with SLAM, such as slam_toolbox, choose \
                       Use it beside its map on the Check page of the real robot window. The \
                       app then shows the robot's map instead of its own.";
const PAD: &str = "Arrows on the screen that drive the robot while you hold them";
const IN_VIEW: &str = "Shows the map and the laser in the 3D view too";
const DRAWING: &str = "The map is being drawn: it is the picture above, and purple in the view.";
const SAVE: &str = "When the map shows the whole place, save it.";
const SAVE_WHY: &str = "It is kept in the maps folder of the data folder, in the format of ROS. \
                        The real robot can later start from it and find where it stands.";
const SAVE_HINT: &str = "The same as Save map above";
const NO_MAP_YET: &str = "There is no map yet. Drive the robot first.";
const ON_ROBOT: &str = "A robot with its own SLAM can also keep the map itself: Save on the \
                        robot, on the Drive page of the real robot window.";
const MAKE: &str = "Make a scene with every wall of the map.";
const MAKE_WHY: &str = "Then you can try missions in the real place, in the simulation, before \
                        the real robot does them. Small things, such as table legs, become thin \
                        posts. Remove what was only there by chance, such as a person, in the \
                        scene editor.";
const MAKE_HINT: &str = "The same as Make a practice scene from this map, above";
const SAVE_FIRST: &str = "Drive the robot or save a map first.";
const WHILE_REAL: &str = "While the robot is connected, the scene is saved but not opened. \
                         Choose it after disconnecting.";
const PLACES: &str = "Mark spots on the map in the Route tab, to send the robot from spot to \
                      spot. Or add named places in the scene editor, with Marks > Place: the \
                      kitchen, the charger, a desk. Then the robot can be sent there by name, \
                      with a click or from a program.";
const EDIT_LATER: &str = "Disconnect the real robot first, or close the scene editor.";
const RUN: &str = "Test a mission here, then run it on the real robot. On its Drive page, \
                   choose the map saved for this scene as Map, so that the robot starts from \
                   it.";

/// What the steps remember between frames: each robot's own, so that
/// mapping with one robot does not tick the steps of another.
#[derive(Default)]
pub struct Guide {
    /// The step that is open, from 0, if one is.
    open: Option<usize>,
    /// A scene was made from the map.
    made: bool,
    /// Open the first step that is not done yet, when they show next.
    jump: bool,
    /// The robot that `open` and `made` are of, by its name.
    robot: String,
    /// The same of each other robot, by its name, while it is not chosen.
    kept: Vec<(String, Option<usize>, bool)>,
}

impl Guide {
    /// Opens the first step that is not done yet, when the steps show next.
    pub fn jump(&mut self) {
        self.jump = true;
    }

    /// Puts what the steps remember of `robot`, the chosen one, in place,
    /// and keeps that of the one before.
    fn follow(&mut self, robot: &str) {
        if self.robot == robot {
            return;
        }
        let at = self.kept.iter().position(|(name, ..)| name == robot);
        let (open, made) = match at {
            Some(k) => {
                let (_, open, made) = self.kept.swap_remove(k);
                (open, made)
            }
            None => (None, false),
        };
        let was = std::mem::replace(&mut self.robot, robot.to_owned());
        let open = std::mem::replace(&mut self.open, open);
        let made = std::mem::replace(&mut self.made, made);
        if !was.is_empty() {
            self.kept.push((was, open, made));
        }
    }
}

/// What the steps reach: the app, and the windows that they open.
pub struct Reach<'a> {
    pub session: &'a mut Session,
    /// Taken as `&mut Options` only to write, so that the options count as
    /// changed only then.
    pub options: Mut<'a, Options>,
    pub files: &'a mut Files,
    pub show: &'a mut Show,
    pub real: &'a mut RealWindow,
    pub editor: &'a mut Editor,
}

/// The step to open: the first that is not done, or the last when all are.
fn first_to_do(done: &[bool]) -> usize {
    let last = done.len().saturating_sub(1);
    done.iter().position(|d| !d).unwrap_or(last)
}

/// The steps, as a numbered list: a click on one opens it, under its title.
/// `saved`: the chosen robot's map of this scene is saved.
pub fn steps(ui: &mut egui::Ui, guide: &mut Guide, reach: &mut Reach<'_>, saved: bool) {
    let session = &*reach.session;
    guide.follow(session.chosen_name());
    let drawn = !session.view.map.is_empty();
    let made = guide.made || session.scene_name.contains(FROM_MAP);
    let done = [
        session.is_real(),
        drawn || saved,
        saved,
        made,
        made && !session.places.is_empty(),
    ];
    if std::mem::take(&mut guide.jump) {
        guide.open = Some(first_to_do(&done));
    }
    ui.weak(ABOUT);
    for (i, title) in TITLES.iter().enumerate() {
        let open = guide.open == Some(i);
        let number = i + 1;
        let text = if done[i] {
            RichText::new(format!("✔ {number} {title}")).color(green())
        } else {
            RichText::new(format!("{number} {title}"))
        };
        if ui.selectable_label(open, text.strong()).clicked() {
            guide.open = if open { None } else { Some(i) };
        }
        if !open {
            continue;
        }
        ui.indent(title, |ui| {
            match i {
                0 => connect(ui, reach),
                1 => drive(ui, reach, drawn),
                2 => save(ui, reach, drawn, saved),
                3 => guide.made |= make(ui, reach, drawn || saved),
                _ => use_it(ui, reach),
            }
            if let Some(next) = TITLES.get(i + 1)
                && ui.button(format!("Next: {next}")).clicked()
            {
                guide.open = Some(i + 1);
            }
        });
        ui.add_space(4.0);
    }
}

fn connect(ui: &mut egui::Ui, reach: &mut Reach<'_>) {
    let session = &*reach.session;
    ui.label(CONNECT);
    ui.weak(CONNECT_WHY);
    // One on an arm moves with it, so it cannot map.
    let body = |l: &robo_msgs::Lidar| l.connected && l.on.is_none();
    if !session.cfg.lidars().iter().any(body) {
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
        reach.real.connect_to();
        crate::dock::bring_to_front(ui.ctx(), "real robot");
    }
    ui.add_space(4.0);
    ui.weak(BY_HAND);
    if ui.button("Map with a lidar in your hand…").clicked() {
        crate::feeds::open(ui.ctx(), crate::feeds::Which::Lidar);
    }
}

fn drive(ui: &mut egui::Ui, reach: &mut Reach<'_>, drawn: bool) {
    let session = &*reach.session;
    ui.label(LET_IT_DRIVE);
    // The simulation always moves; a real robot once it may drive.
    let moves = session.can_move();
    if !moves {
        ui.colored_label(orange(), NOT_YET);
        if ui.button("Open the Drive page").clicked() {
            reach.real.drive_page();
            crate::dock::bring_to_front(ui.ctx(), "real robot");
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
    let show = &mut *reach.show;
    ui.horizontal(|ui| {
        let pad = ui.add_enabled(moves, egui::Button::new("Drive pad"));
        let pad = pad.on_hover_text(PAD).on_disabled_hover_text(PAD_LATER);
        if pad.clicked() {
            show.pad = true;
            crate::dock::bring_to_front(ui.ctx(), "Drive pad");
        }
        let in_view = ui.button("Show the map in the view");
        if in_view.on_hover_text(IN_VIEW).clicked() {
            show.map = true;
            show.laser = true;
        }
    });
    if drawn {
        ui.colored_label(green(), DRAWING);
    } else {
        ui.weak("No map yet. It starts when the laser sees something.");
    }
}

fn save(ui: &mut egui::Ui, reach: &mut Reach<'_>, drawn: bool, saved: bool) {
    let file = reach.options.map_file_for(reach.session);
    ui.label(SAVE);
    ui.weak(SAVE_WHY);
    let button = ui.add_enabled(drawn, egui::Button::new("Save map"));
    if button
        .on_hover_text(SAVE_HINT)
        .on_disabled_hover_text(NO_MAP_YET)
        .clicked()
    {
        reach.session.save_map(file.clone());
    }
    if saved {
        ui.colored_label(green(), format!("Saved as {}", file.display()));
    }
    ui.weak(ON_ROBOT);
}

/// Returns whether a scene was made. `can`: there is a map, drawn or saved.
fn make(ui: &mut egui::Ui, reach: &mut Reach<'_>, can: bool) -> bool {
    ui.label(MAKE);
    ui.weak(MAKE_WHY);
    let button = ui.add_enabled(can, egui::Button::new("Make a scene from it"));
    let clicked = button
        .on_hover_text(MAKE_HINT)
        .on_disabled_hover_text(SAVE_FIRST)
        .clicked();
    if reach.session.is_real() {
        ui.weak(WHILE_REAL);
    }
    clicked && crate::panel::make_scene(reach.session, &mut reach.options, reach.files)
}

fn use_it(ui: &mut egui::Ui, reach: &mut Reach<'_>) {
    let session = &mut *reach.session;
    ui.label(PLACES);
    let can_edit = !session.is_real() && !reach.editor.open;
    let button = ui.add_enabled(can_edit, egui::Button::new("Scene editor"));
    if button.on_disabled_hover_text(EDIT_LATER).clicked() {
        reach.editor.start(session, &reach.options);
    }
    if !session.places.is_empty() {
        let text = format!("This scene has {} places.", session.places.len());
        ui.colored_label(green(), text);
    }
    ui.add_space(4.0);
    ui.label(RUN);
    if ui.button("Run on the real robot…").clicked() {
        reach.real.show(Purpose::Drive);
        crate::dock::bring_to_front(ui.ctx(), "real robot");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_first_step_not_done_opens() {
        assert_eq!(first_to_do(&[false; 5]), 0);
        assert_eq!(first_to_do(&[true, true, false, true, false]), 2);
        assert_eq!(first_to_do(&[true; 5]), 4, "the last, when all are done");
        assert_eq!(first_to_do(&[]), 0);
    }

    #[test]
    fn each_robot_keeps_its_own_steps() {
        let mut guide = Guide::default();
        guide.follow("main");
        guide.open = Some(2);
        guide.made = true;
        guide.follow("helper");
        assert_eq!((guide.open, guide.made), (None, false));
        guide.open = Some(1);
        guide.follow("main");
        assert_eq!((guide.open, guide.made), (Some(2), true));
        guide.follow("helper");
        assert_eq!((guide.open, guide.made), (Some(1), false));
    }
}
