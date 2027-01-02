//! The Drive page: who does what, the robot's SLAM, and the first short
//! moves by hand.

use super::connect::reconnect;
use super::{RealWindow, Try, check, step};
use crate::Options;
use crate::files::write_atomic;
use crate::session::Session;
use crate::text_menu;
use crate::theme::orange;
use bevy::prelude::{DetectChangesMut, Mut};
use bevy_egui::egui;
use egui::RichText;
use robo_brain::GridMap;
use robo_link::SlamOrder;
use robo_msgs::{
    Connection, Driving, Mapping, Motion, Position, RobotConfig, RobotKind, Slam, Twist,
};
use robo_sim::Scene;

pub(super) fn drive(
    ui: &mut egui::Ui,
    this: &mut RealWindow,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
    ready: bool,
    arm_window: &mut bool,
) {
    let driving = session.real_robot().is_some_and(|r| r.driving);
    step(ui, 4, "Let it drive, slowly at first", driving);
    if !session.is_real() {
        ui.weak("After the checks.");
        return;
    }
    let name = scene_name(options);
    // The boxes and the slider hold the options in every frame: they count
    // as changed only when one of them moved.
    let before = (
        options.real_scene,
        options.at_start,
        options.find,
        options.real_speed,
        options.real_ok,
    );
    let o = options.bypass_change_detection();
    ui.checkbox(
        &mut o.real_scene,
        format!("The real place looks like '{name}'"),
    )
    .on_hover_text("The robot then keeps clear of what is in this scene.");
    if !session.is_arm() {
        ui.checkbox(
            &mut o.at_start,
            "The robot stands at the start of the scene, and faces the same way",
        )
        .on_hover_text(
            "Goals then lead to the same places as in the simulation. Without this, positions count from the robot's own origin. Each robot connected beside the first stands a metre to the left of the one before, or where the scene's robot of its number starts.",
        );
    }
    // Looked at once a second, not in every frame.
    let has_map = !session.is_arm() && this.map.exists(session, options);
    if session.is_arm() {
        who_moves_the_arm(ui, this, session, options);
    } else {
        who_does_what(ui, this, session, options, &name, has_map);
        // The arm that the robot carries, after who drives it.
        if session.cfg.carried_arm().is_some() {
            who_moves_the_arm(ui, this, session, options);
        }
    }
    let o = options.bypass_change_detection();
    let use_map = has_map && o.use_map && session.cfg.mapping() == Mapping::App;
    let can_find = session.cfg.lidar().is_some() && session.cfg.position() == Position::App;
    if use_map && can_find {
        ui.checkbox(&mut o.find, "Let it find where it stands on the map")
            .on_hover_text("With its laser scanner, from what it sees. Then it does not need to stand at the start.");
    }
    if session.cfg.lidar().is_none() && !o.real_scene {
        ui.colored_label(
            orange(),
            "This robot has no laser scanner. It only avoids obstacles that are in the scene.",
        );
    }
    ui.horizontal(|ui| {
        let help = "Of the speeds in the robot file. Start low with a real robot.";
        ui.label("Max. speed").on_hover_text(help);
        let speed = &mut o.real_speed;
        let slider = ui.add(egui::Slider::new(speed, 5..=100).suffix(" %"));
        slider.on_hover_text(help);
    });
    ui.checkbox(
        &mut o.real_ok,
        "The area is clear and I can reach the emergency stop",
    );
    let after = (o.real_scene, o.at_start, o.find, o.real_speed, o.real_ok);
    if after != before {
        options.set_changed();
    }
    let button = if driving {
        "Start again with these settings"
    } else {
        "Let it drive"
    };
    if ui
        .add_enabled(options.real_ok && ready, egui::Button::new(button))
        .on_disabled_hover_text("First finish the checks above.")
        .clicked()
    {
        let scene = options.scene().map(|scene| {
            if options.real_scene {
                return scene;
            }
            // The same floor and start, without the things on it.
            Scene {
                boxes: Vec::new(),
                cylinders: Vec::new(),
                meshes: Vec::new(),
                ..scene
            }
        });
        let speed = f64::from(options.real_speed) / 100.0;
        let find = use_map && options.find && can_find;
        let map_file = this.map.file.clone();
        let result = scene.and_then(|s| {
            let map = use_map.then(|| GridMap::load(&map_file)).transpose()?;
            session.drive(&s, speed, options.at_start, map, find)
        });
        if let Err(e) = result {
            session.error = Some(format!("{e:#}"));
        }
        this.result = None;
    }
    if !driving {
        this.ask_run = false;
        return;
    }
    let tries = matches!(
        session.cfg.kind,
        RobotKind::Mobile(_) | RobotKind::Legged(_)
    );
    if tries {
        try_out(ui, this, session);
    }
    if session.cfg.carried_arm().is_some() {
        arm_controls(ui, arm_window);
    }
    run_mission(ui, this, session);
}

const ARM_CONTROLS: &str = "Opens the picture of the arm: drag its tool, or set its joints, \
                            then press Move. The robot stands still while its arm moves.";

/// A button for the picture of the arm that the robot carries, which moves
/// it, as for an arm robot.
fn arm_controls(ui: &mut egui::Ui, open: &mut bool) {
    ui.horizontal(|ui| {
        ui.label("Its arm:");
        let button = ui.toggle_value(open, "Move the arm…");
        button.on_hover_text(ARM_CONTROLS);
    });
}

const NO_STOPS: &str = "Give the robot a goal first.";
const TEST_FIRST: &str = "Test the mission first, on page 1, before connecting. It was not \
                          tested yet, the test failed, or the mission, the robot or the scene \
                          changed since.";
const WRONG_WAY: &str = "The last try by hand measured the wrong way. Fix that on the robot \
                         first.";
const RUN_ANYWAY: &str = "Runs it without a passed test, after asking.";

/// Runs the mission on the real robot: at once once its test passed, or
/// after asking.
fn run_mission(ui: &mut egui::Ui, this: &mut RealWindow, session: &mut Session) {
    let stops = session.mission.len();
    let passed = this.passed;
    let wrong = this.result.is_some_and(|(what, way)| wrong_way(what, way));
    let why = match (stops, wrong) {
        (0, _) => NO_STOPS,
        (_, true) => WRONG_WAY,
        _ => TEST_FIRST,
    };
    let safe = passed && !wrong;
    if safe {
        this.ask_run = false;
    }
    ui.horizontal(|ui| {
        let text = RichText::new("Run the mission").strong();
        let run = ui.add_enabled(stops > 0 && safe, egui::Button::new(text));
        if run.on_disabled_hover_text(why).clicked() {
            session.run_mission();
        }
        if stops > 0 && !safe && !this.ask_run {
            let anyway = ui.button("Run anyway…");
            if anyway.on_hover_text(RUN_ANYWAY).clicked() {
                this.ask_run = true;
            }
        }
        ui.label(if session.is_arm() {
            "or move the tool with the panel."
        } else if session.cfg.carried_arm().is_some() {
            "or use Click to send (G), or move the arm."
        } else {
            "or use Click to send (G)."
        });
    });
    if !this.ask_run || stops == 0 {
        return;
    }
    ui.colored_label(orange(), why);
    ui.label("Run it on the real robot anyway? It moves at once.");
    ui.horizontal(|ui| {
        if ui.button("Run").clicked() {
            this.ask_run = false;
            session.run_mission();
        }
        if ui.button("Cancel").clicked() {
            this.ask_run = false;
        }
    });
}

/// Which map the robot drives on.
#[derive(Clone, Copy, PartialEq)]
enum Map {
    Drawn,
    Saved,
    Robot,
}

const NAV2_NOTE: &str = "Goals go to Nav2, which plans and drives; the app shows its plan and costmaps. STOP cancels Nav2's goal.";
const NOT_ROS: &str = "Only for robots that are connected through ROS 2.";
const NO_POSE: &str = "First choose the robot's topic for 'pose' among the topics.";
const NO_MAP: &str = "First choose the robot's topic for 'map' among the topics.";
const MAP_NEEDS_POSE: &str = "Only together with the robot's own position.";
const DRIVING_HELP: &str = "Who plans the way to a goal and steers the robot there. Choose This \
                            app if unsure.";
const APP_DRIVES: &str = "This app plans the way and sends the speeds. Choose this if unsure.";
const NAV2_DRIVES: &str = "Nav2: the robot's own ROS navigation. It must run on the robot.";
const POSITION_HELP: &str = "How the robot knows where it is. Choose This app if unsure.";
const APP_POSITION: &str = "Odometry counts the wheel turns, and drifts over time. This app \
                            corrects it with what the laser scanner sees.";
const AMCL_POSITION: &str = "AMCL: the robot finds itself on a saved map, and sends where it is on \
                             a topic, such as amcl_pose.";
const TF_POSITION: &str = "Where the robot's tf puts it on the map. SLAM builds a map while \
                           finding itself on it, and AMCL finds itself on a saved map: both tell \
                           it in tf.";
const ODOMETRY_ONLY: &str = "Odometry counts the wheel turns, and drifts over time. Only for short \
                             trips, or robots that see little.";
const MAP_HELP: &str = "What the robot drives on, to find its way around things.";
const DRAWN_MAP: &str = "This app draws the map from the laser scanner while the robot drives.";
const SAVED_MAP: &str = "A map that this app drew and saved before.";
const SLAM_HELP: &str = "SLAM: drawing a map while finding itself on it. Here, a SLAM package on \
                         the robot does it, and sends its map.";
const MOTION_HELP: &str = "Who plans the arm's moves. Choose This app if unsure.";
const APP_MOVES: &str = "This app plans the moves around obstacles, and sends them to the arm. \
                         Choose this if unsure.";
const MOVEIT_ARM: &str = "MoveIt: the robot's own arm planner. It must run on the robot.";
const GROUP_HELP: &str = "The arm's joints as MoveIt names them together, from the robot's MoveIt \
                          setup.";
const GROUP_HINT: &str = "such as manipulator, from its MoveIt setup";
const NOT_SAVED: &str = "Draw one in the simulation, and save it.";

/// Who drives, finds where the robot is, and draws the map: this app, or the
/// robot's own software. Kept in the robot file, under `[roles]`.
fn who_does_what(
    ui: &mut egui::Ui,
    this: &mut RealWindow,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
    name: &str,
    has_map: bool,
) {
    let cfg = &session.cfg;
    let walks = matches!(cfg.kind, RobotKind::Mobile(_) | RobotKind::Legged(_));
    let map = match cfg.mapping() {
        Mapping::App if has_map && options.use_map => Map::Saved,
        Mapping::App => Map::Drawn,
        Mapping::Robot => Map::Robot,
    };
    let not_ros = (cfg.connection != Connection::Ros2).then_some(NOT_ROS);
    let saved = format!("The map saved for '{name}'");
    let no_pose = cfg.topics.pose.trim().is_empty().then_some(NO_POSE);
    let not_saved = (!has_map).then_some(NOT_SAVED);
    let robot_map = match (cfg.topics.map.trim(), cfg.position()) {
        ("", _) => Some(NO_MAP),
        (_, Position::Robot | Position::Tf) => None,
        _ => Some(MAP_NEEDS_POSE),
    };
    let mut change = Vec::new();
    ui.label(RichText::new("Who does what").strong());
    egui::Grid::new("roles").num_columns(2).show(ui, |ui| {
        if walks {
            ui.label("Driving").on_hover_text(DRIVING_HELP);
            let choices = [
                (Driving::App, "This app", None, APP_DRIVES),
                (Driving::Nav2, "Nav2 on the robot", not_ros, NAV2_DRIVES),
            ];
            if let Some(new) = choose(ui, "driving", cfg.driving(), &choices) {
                change.push(("driving", new.name()));
            }
            ui.end_row();
        }
        ui.label("Position").on_hover_text(POSITION_HELP);
        let choices = [
            (
                Position::App,
                "This app: odometry and laser (recommended)",
                None,
                APP_POSITION,
            ),
            (
                Position::Robot,
                "The robot's own, on a topic (AMCL)",
                no_pose,
                AMCL_POSITION,
            ),
            (
                Position::Tf,
                "The robot's tf (any SLAM, AMCL)",
                not_ros,
                TF_POSITION,
            ),
            (Position::Odometry, "Odometry alone", None, ODOMETRY_ONLY),
        ];
        if let Some(new) = choose(ui, "position", cfg.position(), &choices) {
            change.push(("position", new.name()));
        }
        ui.end_row();
        ui.label("Map").on_hover_text(MAP_HELP);
        let choices = [
            (Map::Drawn, "This app draws it", None, DRAWN_MAP),
            (Map::Saved, saved.as_str(), not_saved, SAVED_MAP),
            (Map::Robot, "The robot's own (SLAM)", robot_map, SLAM_HELP),
        ];
        if let Some(new) = choose(ui, "map", map, &choices) {
            options.use_map = new == Map::Saved;
            let to = match new {
                Map::Robot => Mapping::Robot,
                Map::Drawn | Map::Saved => Mapping::App,
            };
            if to != cfg.mapping() {
                change.push(("map", to.name()));
            }
        }
        ui.end_row();
        if map == Map::Robot {
            ui.label("SLAM").on_hover_text(SLAM_HELP);
            let choices = [
                (Slam::SlamToolbox, "slam_toolbox", None, ""),
                (Slam::Cartographer, "Cartographer", None, ""),
                (Slam::Rtabmap, "RTAB-Map", None, ""),
                (Slam::Other, "Another", None, ""),
            ];
            if let Some(new) = choose(ui, "slam", cfg.roles.slam, &choices) {
                change.push(("slam", new.name()));
            }
            ui.end_row();
        }
    });
    if cfg.driving() == Driving::Nav2 {
        ui.weak(NAV2_NOTE);
    }
    let slam = (map == Map::Robot).then_some(cfg.roles.slam);
    if !change.is_empty() {
        change_robot_file(session, options, "roles", &change);
    } else if let Some(slam) = slam {
        slam_tools(ui, this, session, slam);
    }
}

const TOOLBOX_NOTE: &str = "slam_toolbox sends its map on 'map', and where the robot is in tf, and on 'pose' from version 2.6.1 on. Saving writes the map, and the pose graph to go on mapping from later, on the robot.";
const CARTOGRAPHER_NOTE: &str = "Cartographer tells where the robot is only in tf: choose the robot's tf as Position. Its map comes from cartographer_occupancy_grid_node, on 'map'. Saving writes its state as a .pbstream file on the robot.";
const RTABMAP_NOTE: &str = "RTAB-Map sends where the robot is on 'localization_pose' and in tf, and its map on 'map', or 'rtabmap/map' with its usual launch file. It can switch between mapping and only localizing. Saving backs up its database.";
const OTHER_NOTE: &str = "Any SLAM that sends 'map', and where the robot is on a topic or in tf, works. Saving uses Nav2's map_saver, which Nav2's slam_launch.py starts.";
const SAVE_ON_ROBOT: &str = "In the folder where the SLAM was started on the robot, unless the name is a full path. The app can also save the map on this computer, with Save map.";

/// What the robot's SLAM can be told, and what it needs.
fn slam_tools(ui: &mut egui::Ui, this: &mut RealWindow, session: &mut Session, slam: Slam) {
    ui.weak(match slam {
        Slam::SlamToolbox => TOOLBOX_NOTE,
        Slam::Cartographer => CARTOGRAPHER_NOTE,
        Slam::Rtabmap => RTABMAP_NOTE,
        Slam::Other => OTHER_NOTE,
    });
    let mut order = None;
    ui.horizontal_wrapped(|ui| {
        // RTAB-Map keeps its database where it was set up to.
        let named = slam != Slam::Rtabmap;
        if named {
            let field = egui::TextEdit::singleline(&mut this.map_name);
            let field = ui.add(field.desired_width(120.0).hint_text("name"));
            text_menu::menu(&field, true);
        }
        let can = !named || !this.map_name.trim().is_empty();
        let save = ui.add_enabled(can, egui::Button::new("Save on the robot"));
        let save = save.on_disabled_hover_text("Give the map a name first.");
        if save.on_hover_text(SAVE_ON_ROBOT).clicked() {
            order = Some(SlamOrder::Save(this.map_name.trim().to_owned()));
        }
        let more = match slam {
            Slam::SlamToolbox => vec![("Pause or go on mapping", SlamOrder::Pause)],
            Slam::Rtabmap => vec![
                ("Pause", SlamOrder::Pause),
                ("Go on", SlamOrder::Resume),
                ("Only localize", SlamOrder::Localize),
                ("Map again", SlamOrder::Map),
            ],
            Slam::Cartographer | Slam::Other => Vec::new(),
        };
        for (text, what) in more {
            if ui.button(text).clicked() {
                order = Some(what);
            }
        }
    });
    if let Some(order) = order {
        session.slam(order);
    }
}

const MOVEIT_NOTE: &str = "The app works out the joint values of each goal. MoveIt plans a way there, around what it knows, and moves the arm. Straight moves need MoveIt's Pilz planner. STOP cancels MoveIt's goal.";

/// Who plans the arm's motion: this app, or MoveIt on the robot. Kept in the
/// robot file, under `[roles]`, and the group under the arm's table, such as
/// `[type.arm]`. Also for the arm that a wheeled or walking robot carries.
fn who_moves_the_arm(
    ui: &mut egui::Ui,
    this: &mut RealWindow,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
) {
    let Some(arm) = session.cfg.arm() else {
        return;
    };
    let table = arm_table(&session.cfg.kind);
    let now = session.cfg.motion();
    let ros = session.cfg.connection == Connection::Ros2;
    let not_ros = (!ros).then_some(NOT_ROS);
    let mut change = None;
    let title = match session.cfg.carried_arm() {
        Some(_) => "Who moves its arm",
        None => "Who does what",
    };
    ui.label(RichText::new(title).strong());
    egui::Grid::new("arm roles").num_columns(2).show(ui, |ui| {
        ui.label("Motion").on_hover_text(MOTION_HELP);
        let choices = [
            (Motion::App, "This app", None, APP_MOVES),
            (Motion::MoveIt, "MoveIt on the robot", not_ros, MOVEIT_ARM),
        ];
        if let Some(new) = choose(ui, "motion", now, &choices) {
            change = Some(("roles", "motion", new.name().to_owned()));
        }
        ui.end_row();
        if now == Motion::MoveIt {
            ui.label("Planning group").on_hover_text(GROUP_HELP);
            let group = this.group.get_or_insert_with(|| arm.moveit_group.clone());
            let field = egui::TextEdit::singleline(group).hint_text(GROUP_HINT);
            let field = ui.add(field);
            text_menu::menu(&field, true);
            if field.lost_focus() && group.trim() != arm.moveit_group {
                change = Some((table, "moveit_group", group.trim().to_owned()));
            }
            ui.end_row();
        }
    });
    if now == Motion::MoveIt {
        ui.weak(MOVEIT_NOTE);
    }
    if let Some((table, key, value)) = change {
        this.group = None;
        change_robot_file(session, options, table, &[(key, value.as_str())]);
    }
}

/// The table of the robot's arm in its robot file.
fn arm_table(kind: &RobotKind) -> &'static str {
    match kind {
        RobotKind::Mobile(_) => "type.mobile.arm",
        RobotKind::Legged(_) => "type.legged.arm",
        RobotKind::Arm(_) | RobotKind::Drone(_) => "type.arm",
    }
}

/// Writes `values` into `table` of the chosen robot's file, which may be
/// another robot's, and connects every robot again.
fn change_robot_file(
    session: &mut Session,
    options: &mut Options,
    table: &str,
    values: &[(&str, &str)],
) {
    let file = crate::crew::own_file(session, options);
    let changed = file.and_then(|file| {
        values.iter().try_for_each(|(key, value)| {
            let text = std::fs::read_to_string(&file)?;
            let text = RobotConfig::change(&text, table, key, &format!("{value:?}"))?;
            write_atomic(&file, text)?;
            anyhow::Ok(())
        })
    });
    match changed {
        Ok(()) => reconnect(session, options),
        Err(e) => session.error = Some(format!("{e:#}")),
    }
}

/// A choice: its value, its name, why it cannot be made yet, and what it
/// means, or nothing.
type Choice<'a, T> = (T, &'a str, Option<&'a str>, &'a str);

/// A list to choose from, with the reason why a choice cannot be made yet,
/// and what each means. Returns a new choice.
fn choose<T: Copy + PartialEq>(
    ui: &mut egui::Ui,
    id: &str,
    now: T,
    choices: &[Choice<'_, T>],
) -> Option<T> {
    let mut chosen = None;
    let text = choices.iter().find(|c| c.0 == now).map_or("", |c| c.1);
    egui::ComboBox::from_id_salt(id)
        .selected_text(text)
        .width(260.0)
        .show_ui(ui, |ui| {
            for &(value, name, missing, help) in choices {
                let pick = |ui: &mut egui::Ui| ui.selectable_label(value == now, name);
                let mut item = ui.add_enabled_ui(missing.is_none(), pick).inner;
                if !help.is_empty() {
                    item = item.on_hover_text(help);
                }
                let item = item.on_disabled_hover_text(missing.unwrap_or_default());
                if item.clicked() && value != now {
                    chosen = Some(value);
                }
            }
        });
    chosen
}

fn scene_name(options: &Options) -> String {
    match &options.edited {
        Some(scene) => scene.name.clone(),
        None => crate::library::label(&options.scene),
    }
}

/// Short, slow movements by hand, to see whether the directions are right.
fn try_out(ui: &mut egui::Ui, this: &mut RealWindow, session: &mut Session) {
    ui.label("Hold a button, and watch the robot:");
    let (speed, turn) = match &session.cfg.kind {
        RobotKind::Mobile(m) => (m.max_speed, m.max_turn),
        RobotKind::Legged(l) => (l.max_speed, l.max_turn),
        _ => return,
    };
    // Slow, but not so slow that the motors only hum.
    let (speed, turn) = (speed.min(0.15), turn.min(0.4));
    let mut held = None;
    ui.horizontal(|ui| {
        for (what, name) in [
            (Try::Forward, "Forward"),
            (Try::Back, "Back"),
            (Try::Left, "Turn left"),
            (Try::Right, "Turn right"),
        ] {
            let button = ui.add(egui::Button::new(name).sense(egui::Sense::click_and_drag()));
            if button.is_pointer_button_down_on() {
                held = Some(what);
            }
        }
    });
    let now = session.odom.as_ref().map(|o| {
        let [x, y, _] = o.pose.position;
        [x, y, o.pose.yaw()]
    });
    if let (Some(what), Some(now)) = (held, now) {
        let from = match this.tried {
            Some((tried, from)) if tried == what => from,
            _ => now,
        };
        this.tried = Some((what, from));
        this.result = Some((what, progress(what, from, now)));
        let mut twist = Twist::default();
        match what {
            Try::Forward => twist.linear[0] = speed,
            Try::Back => twist.linear[0] = -speed,
            Try::Left => twist.angular[2] = turn,
            Try::Right => twist.angular[2] = -turn,
        }
        session.manual(Some(twist));
    } else {
        this.tried = None;
    }
    let Some((what, way)) = this.result else {
        ui.weak("It must really do what the button says.");
        return;
    };
    let (name, opposite) = match what {
        Try::Forward => ("forward", "backward"),
        Try::Back => ("backward", "forward"),
        Try::Left => ("left", "right"),
        Try::Right => ("right", "left"),
    };
    let amount = match what {
        Try::Forward | Try::Back => format!("{:.0} cm", 100.0 * way.abs()),
        Try::Left | Try::Right => session.angles.text(way.abs().to_degrees()),
    };
    if way > enough(what) {
        check(ui, Some(true), format!("It measured {amount} {name}."));
    } else if wrong_way(what, way) {
        check(
            ui,
            Some(false),
            format!(
                "It measured {amount} {opposite}. Do not go on before this is fixed on the robot."
            ),
        );
    } else {
        check(ui, None, "It has not measured any movement yet.");
    }
}

/// How far a try must go to count: metres, or rad for turns.
fn enough(what: Try) -> f64 {
    match what {
        Try::Forward | Try::Back => 0.02,
        Try::Left | Try::Right => 0.03,
    }
}

/// Whether a try went clearly the other way than asked.
fn wrong_way(what: Try, way: f64) -> bool {
    way < -enough(what)
}

/// How far it moved in the direction that was asked for.
fn progress(what: Try, from: [f64; 3], now: [f64; 3]) -> f64 {
    use std::f64::consts::{PI, TAU};
    let ahead = (now[0] - from[0]) * from[2].cos() + (now[1] - from[1]) * from[2].sin();
    let turned = (now[2] - from[2] + PI).rem_euclid(TAU) - PI;
    match what {
        Try::Forward => ahead,
        Try::Back => -ahead,
        Try::Left => turned,
        Try::Right => -turned,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn progress_is_measured_in_the_direction_asked_for() {
        let from = [1.0, 1.0, std::f64::consts::FRAC_PI_2];
        assert!((progress(Try::Forward, from, [1.0, 1.5, from[2]]) - 0.5).abs() < 1e-9);
        assert!(progress(Try::Back, from, [1.0, 1.5, from[2]]) < 0.0);
        // Across the jump from 180 to -180 degrees.
        let turned = progress(Try::Left, [0.0, 0.0, 3.1], [0.0, 0.0, -3.1]);
        assert!(turned > 0.0 && turned < 0.1);
    }

    #[test]
    fn the_arm_has_its_own_table() {
        let text = include_str!("../../../../robots/amr.toml");
        let cfg = RobotConfig::parse(text).unwrap();
        assert_eq!(arm_table(&cfg.kind), "type.mobile.arm");
        let text = include_str!("../../../../robots/arm6.toml");
        let cfg = RobotConfig::parse(text).unwrap();
        assert_eq!(arm_table(&cfg.kind), "type.arm");
    }

    #[test]
    fn only_a_clear_move_the_other_way_is_wrong() {
        assert!(wrong_way(Try::Forward, -0.05));
        assert!(!wrong_way(Try::Forward, -0.01));
        assert!(!wrong_way(Try::Left, 0.5));
        assert!(wrong_way(Try::Right, -0.04));
    }
}
