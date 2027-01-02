//! Choosing the robot, what to start on it, and connecting to it.

use super::{ANOTHER, Another, RealWindow, step};
use crate::panel::Files;
use crate::session::{RealRobot, Session};
use crate::text_menu;
use crate::theme::orange;
use crate::{Options, restart};
use bevy::prelude::Mut;
use bevy_egui::egui;
use egui::RichText;
use robo_link::Address;
use robo_msgs::{Connection, RobotConfig};
use std::path::Path;

pub(super) fn choose_robot(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
    files: &Files,
) {
    step(ui, 1, "Choose the robot", session.is_real());
    let name = crate::library::label(&options.robot);
    if session.is_real() {
        ui.label(format!("Connected to it as {name}."));
        return;
    }
    let text = "Choose the kind of robot it is. That tells the app how to talk to it, and what it can sense.";
    ui.label(text);
    let mut chosen = None;
    egui::ComboBox::from_id_salt("robot to connect")
        .selected_text(name)
        .width(300.0)
        .show_ui(ui, |ui| {
            for file in &files.0.robots {
                let text = crate::library::label(file);
                if ui.selectable_label(*file == options.robot, text).clicked() {
                    chosen = Some(file.clone());
                }
            }
        });
    if let Some(file) = chosen {
        crate::panel::use_robot(file, session, options, &files.0);
        options.look = session.arm.is_none();
    }
    let more = "Not in the list? Robots > Get robots… has many more, and Real robot > Read from a real robot… makes one from what a ROS 2 robot tells about itself.";
    ui.weak(more);
}

/// The same for another robot, to connect beside those connected.
pub(super) fn choose_another(
    ui: &mut egui::Ui,
    this: &mut RealWindow,
    session: &mut Session,
    files: &Files,
) {
    let Some(another) = &mut this.another else {
        return;
    };
    let now = another.robot.as_ref().map(|(file, _)| file);
    step(ui, 1, "Choose the other robot", now.is_some());
    let text = "Which kind of robot is the next one? It may be another kind than the first.";
    ui.label(text);
    let name = match now {
        Some(file) => crate::library::label(file),
        None => "Choose…".to_owned(),
    };
    let mut chosen = None;
    egui::ComboBox::from_id_salt("another robot to connect")
        .selected_text(name)
        .width(300.0)
        .show_ui(ui, |ui| {
            for file in &files.0.robots {
                let text = crate::library::label(file);
                if ui.selectable_label(now == Some(file), text).clicked() {
                    chosen = Some(file.clone());
                }
            }
        });
    if let Some(file) = chosen {
        match RobotConfig::load(&file) {
            Ok(cfg) => another.robot = Some((file, cfg)),
            Err(e) => session.error = Some(format!("{e:#}")),
        }
    }
    if ui.button("Cancel").clicked() {
        this.another = None;
    }
}

/// Why nothing connects yet.
const ADDRESS_FIRST: &str = "Enter the robot's address first.";
/// The Zenoh bridge for ROS 2, to start on the robot.
const BRIDGE: &str = "docker run --rm --net host -e ROS_DISTRO=jazzy -e ROS_DOMAIN_ID=0 eclipse/zenoh-bridge-ros2dds:latest -l tcp/0.0.0.0:7447";

const ROS2_STEPS: &[&str] = &[
    "Put the robot and this computer in the same network. With the robot's address, ping must answer.",
    "On the robot, start its ROS 2 driver as usual. There, ros2 topic list shows its topics.",
    "On the robot, start the Zenoh bridge with this command. Change jazzy to the robot's ROS version, such as humble, and 0 to its ROS_DOMAIN_ID if it has another one.",
    "Enter the robot's address below, or leave it empty to search the local network. If its topics begin with a name, such as /robot1/odom, enter robot1 as the namespace.",
];

const UNITREE_STEPS: &[&str] = &[
    "Let the robot stand in its normal walking mode.",
    "Connect a computer to the robot's network, with the cable or by Wi-Fi. By cable, it needs a fixed address there, such as 192.168.123.99 with the mask 255.255.255.0: Check the connection, below, tells how.",
    "On that computer, start the Zenoh bridge with this command. Unitree's robots use ROS 2 Foxy or Humble messages, and ROS_DOMAIN_ID 0.",
    "Enter that computer's address below.",
];

const MAVLINK_STEPS: &[&str] = &[
    "Let PX4 send MAVLink to this computer, by the telemetry radio or the network.",
    "Choose Wait for it, and the port that it sends to, such as 14540. With Call it, the app sends to the drone's IP address and port first.",
    "Keep the remote control at hand: the pilot always wins.",
];

const UR_STEPS: &[&str] = &[
    "Switch the robot on and release the brakes.",
    "On the pendant, select Remote Control.",
    "Enter the address that the pendant shows under Settings > System > Network.",
];

const JSON_STEPS: &[&str] = &[
    "Start the adapter program for your robot. The guide links to an example, which shows the messages.",
    "Enter the IP address and port where it waits, such as 192.168.1.20 and 9000.",
];

/// What to do on the robot's side, step by step, and a command to copy.
fn instructions(connection: Connection) -> (&'static [&'static str], Option<&'static str>) {
    match connection {
        Connection::Ros2 => (ROS2_STEPS, Some(BRIDGE)),
        Connection::Unitree | Connection::UnitreeG1 | Connection::UnitreeH1 => {
            (UNITREE_STEPS, Some(BRIDGE))
        }
        Connection::Mavlink => (MAVLINK_STEPS, None),
        Connection::Ur => (UR_STEPS, None),
        Connection::Json => (JSON_STEPS, None),
    }
}

/// The steps on the robot's side, numbered, with the command to copy after
/// the step that mentions it.
pub(crate) fn prepare(ui: &mut egui::Ui, connection: Connection) {
    let (steps, command) = instructions(connection);
    for (i, text) in steps.iter().enumerate() {
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(format!("{}.", i + 1)).strong());
            ui.label(*text);
        });
        if let Some(command) = command
            && text.contains("this command")
        {
            ui.horizontal(|ui| {
                if ui.button("Copy").clicked() {
                    ui.ctx().copy_text(command.into());
                }
                let shown = RichText::new(command).small().monospace();
                ui.add(egui::Label::new(shown).truncate())
                    .on_hover_text(command);
            });
        }
    }
}

pub(crate) const ZENOH_HINTS: &[&str] = &[
    "Is the bridge running on the robot? It prints the addresses where it can be reached.",
    "Can this computer reach the robot? Ping it with its address. A firewall must let TCP port 7447 through.",
    "On WSL, in a virtual machine or in Docker, searching the local network does not work: enter the robot's address.",
    "The bridge must use the robot's ROS_DOMAIN_ID and ROS version.",
    "Topics that begin with a name, such as /robot1/odom, need robot1 as the namespace on the Connect page.",
];

const MAVLINK_HINTS: &[&str] = &[
    "Is the drone on, and does its radio or network reach this computer?",
    "PX4 sends to UDP port 14540 for programs and 14550 for ground stations. Wait on the one it sends to.",
    "Only one program can wait on a port: close QGroundControl, or let it forward MAVLink.",
];

const UR_HINTS: &[&str] = &[
    "Is Remote Control selected on the pendant?",
    "Can this computer reach the robot? Ping it with the address that the pendant shows.",
];

const JSON_HINTS: &[&str] = &[
    "Is the adapter program running, and does it print that it waits?",
    "Can this computer reach it? A firewall must let its port through.",
];

/// What to check when nothing arrives from the robot.
pub(super) fn troubleshoot(ui: &mut egui::Ui, connection: Connection, real: &RealRobot) {
    let hints = match connection {
        Connection::Mavlink => MAVLINK_HINTS,
        Connection::Ur => UR_HINTS,
        Connection::Json => JSON_HINTS,
        // ROS 2 and Unitree, through the Zenoh bridge.
        _ => ZENOH_HINTS,
    };
    egui::CollapsingHeader::new("Nothing arrives? Check these")
        .default_open(true)
        .show(ui, |ui| {
            if !real.offers.is_empty() {
                let text = "The robot was found, but nothing arrives on the topics in its file. Choose its own topics under Topics, above.";
                ui.colored_label(orange(), text);
            }
            for hint in hints {
                ui.label(format!("• {hint}"));
            }
        });
}

const REPLAY: &str = "Plays a ROS 2 recording of a robot, a bag, as if the robot were \
                      connected now. Nothing is sent to any robot.";

const NAMESPACE_HELP: &str = "Leave empty unless the robot's topics start with a name, like \
                              /robot1/odom: then robot1. Each robot connected beside the first \
                              has a namespace of its own.";

const CONNECT_ALL: &str = "Connects this robot, then the other robots that the project keeps, \
                           each with its own address, namespace and place.";

pub(super) fn connect(
    ui: &mut egui::Ui,
    this: &mut RealWindow,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
    files: &mut Files,
) {
    let adding = this.another.is_some();
    step(ui, 2, "Connect", session.is_real() && !adding);
    if session.is_real() && !adding {
        ui.horizontal(|ui| {
            ui.label(if session.is_practice() {
                "Connected to a virtual robot."
            } else {
                "Connected."
            });
            if ui.button("Disconnect").clicked() {
                restart(session, options);
            }
        });
        if session.names.len() < robo_sim::MOST_ROBOTS {
            let button = ui.button("Connect another robot…").on_hover_text(ANOTHER);
            if button.clicked() {
                this.connect_another();
            }
        }
        return;
    }
    // The robot to connect: the first one, or another one beside it.
    let (file, cfg) = match &this.another {
        Some(Another {
            robot: Some((file, cfg)),
            ..
        }) => (file.as_path(), cfg),
        Some(_) => {
            ui.weak("Choose the other robot first, on page 1.");
            return;
        }
        None => (options.robot.as_path(), &session.cfg),
    };
    let file = file.to_owned();
    let connection = cfg.connection;
    let note = arm_note(cfg);
    prepare(ui, connection);
    if let Some((text, works)) = note {
        if works {
            ui.weak(text);
        } else {
            ui.colored_label(orange(), text);
        }
    }
    let settings = &mut files.1;
    let robot = crate::library::id(&file);
    let recent = settings.recent_addresses.get(&robot);
    let recent = recent.map_or(&[][..], Vec::as_slice);
    let address = settings.addresses.entry(robot).or_default();
    let zenoh = !matches!(
        connection,
        Connection::Mavlink | Connection::Ur | Connection::Json
    );
    let net = &mut this.net;
    // The first robot's namespace is the setting's; another one has its own.
    let namespace = match &mut this.another {
        Some(another) => &mut another.namespace,
        None => &mut settings.namespace,
    };
    let mut changed = false;
    egui::Grid::new("real").show(ui, |ui| {
        changed |= net.rows(ui, connection, address, recent);
        if zenoh {
            ui.label("Namespace").on_hover_text(NAMESPACE_HELP);
            let field = egui::TextEdit::singleline(namespace).hint_text("none");
            let response = ui.add_sized([260.0, 20.0], field);
            text_menu::menu(&response, true);
            changed |= response.on_hover_text(NAMESPACE_HELP).lost_focus();
            ui.end_row();
        }
    });
    changed |= net.advanced(ui, connection, address);
    changed |= net.tools(ui, connection, address);
    let saved = address.trim().to_owned();
    let namespace = namespace.trim().to_owned();
    // Through the chosen network adapter.
    let address = net.to_use(connection, &saved);
    if changed {
        settings.addresses.retain(|_, a| !a.trim().is_empty());
        files.0.save_settings(&files.1);
    }
    ui.horizontal(|ui| {
        let simple = !address.is_empty() || zenoh;
        let one = ui
            .add_enabled(simple, egui::Button::new("Connect"))
            .on_disabled_hover_text("Enter the robot's address first.")
            .clicked();
        // An opened project's other robots too.
        let mut all = false;
        if !adding && !options.others.is_empty() {
            let text = format!("Connect all {}", options.others.len() + 1);
            let button = ui.add_enabled(simple, egui::Button::new(text));
            let button = button.on_disabled_hover_text(ADDRESS_FIRST);
            all = button.on_hover_text(CONNECT_ALL).clicked();
        }
        if one || all {
            let robot = crate::library::id(&file);
            files.1.remember_address(&robot, &saved);
            files.0.save_settings(&files.1);
            let address = Address {
                connect: (!address.is_empty()).then_some(address),
                listen: None,
                namespace,
            };
            if adding {
                connect_another(this, session, options, &file, Some(&address));
            } else {
                options.address = address;
                listen(session, options);
            }
            if all {
                connect_others(session, options);
            }
            this.result = None;
        }
        if ui
            .button("Practise with a virtual robot")
            .on_hover_text("Everything is the same, but the robot is simulated.")
            .clicked()
        {
            if adding {
                connect_another(this, session, options, &file, None);
                return;
            }
            let scene = options.scene();
            match scene.and_then(|s| Session::practise(&options.robot, &s)) {
                Ok(new) => {
                    take_over(session, new, options);
                    // The virtual robot lives in exactly this scene.
                    options.real_scene = true;
                }
                Err(e) => session.error = Some(format!("{e:#}")),
            }
            this.result = None;
        }
    });
    if !adding {
        let replay = ui.button("Replay a recording…").on_hover_text(REPLAY);
        if replay.clicked() {
            crate::feeds::open(ui.ctx(), crate::feeds::Which::Replay);
        }
    }
    ui.weak("The app only listens at first. Nothing moves yet.");
}

/// Connects another robot from `file`, beside those connected, at `address`
/// or, without one, a virtual one. It is chosen then, and the window goes on
/// to check it.
fn connect_another(
    this: &mut RealWindow,
    session: &mut Session,
    options: &Options,
    file: &Path,
    address: Option<&Address>,
) {
    let added = options
        .scene()
        .and_then(|s| session.connect_another(file, &s, address, options.at_start, None));
    match added {
        Ok(name) => {
            let text = format!(
                "'{name}' is connected, beside the others, and chosen. The Robot list chooses \
                 which one the panel and the drive pad act on."
            );
            session.notice = Some(text);
            this.another = None;
            this.page = 2;
        }
        Err(e) => session.error = Some(format!("The robot was not connected: {e:#}")),
    }
}

/// Connects the other robots that the opened project keeps, each with its
/// own address, namespace and place, beside the first one just connected.
/// Says which ones were not connected, and why. The first one is chosen
/// again.
fn connect_others(session: &mut Session, options: &Options) {
    if !session.is_real() {
        return;
    }
    let scene = match options.scene() {
        Ok(scene) => scene,
        Err(e) => {
            session.error = Some(format!("The other robots were not connected: {e:#}"));
            return;
        }
    };
    let mut failed = Vec::new();
    for other in &options.others {
        let typed = other.address.trim().to_owned();
        let address = Address {
            connect: (!typed.is_empty()).then_some(typed),
            listen: None,
            namespace: other.namespace.trim().to_owned(),
        };
        // A virtual one has no address.
        let address = (!other.practice).then_some(&address);
        let (at_start, spot) = (options.at_start, Some(other.start));
        let added = session.connect_another(&other.robot, &scene, address, at_start, spot);
        if let Err(e) = added {
            let name = crate::library::label(&other.robot);
            failed.push(format!("{name}: {e:#}."));
        }
    }
    session.choose(0);
    let all = options.others.len() + 1;
    if failed.is_empty() {
        session.notice = Some(format!(
            "All {all} robots are connected. The Robot list chooses which one the panel and \
             the drive pad act on."
        ));
    } else {
        session.error = Some(format!(
            "{} of the {all} robots were not connected. {}",
            failed.len(),
            failed.join(" ")
        ));
    }
}

const ARM_ON_ROS: &str = "Its arm: start the arm's ROS 2 driver on the robot too, such as its \
                          maker's package or ur_robot_driver. The app drives the robot and moves \
                          the arm on the same connection.";
const ARM_ON_UNITREE: &str = "Its arm: start the arm's ROS 2 driver on the robot's computer \
                              too. Its topics pass through the same Zenoh bridge, under the \
                              names in [topics] of the robot file.";
const ARM_ON_JSON: &str = "Its arm: the adapter program also takes the arm's moves and sends its \
                           joints, as for an arm robot.";

/// What to know about the arm that the robot carries, if it carries one, and
/// whether the connection can move it.
fn arm_note(cfg: &RobotConfig) -> Option<(&'static str, bool)> {
    cfg.carried_arm()?;
    if let Some(why) = robo_link::arm_needs_ros(cfg) {
        return Some((why, false));
    }
    Some(match cfg.connection {
        Connection::Json => (ARM_ON_JSON, true),
        Connection::Unitree | Connection::UnitreeG1 | Connection::UnitreeH1 => {
            (ARM_ON_UNITREE, true)
        }
        _ => (ARM_ON_ROS, true),
    })
}

/// Puts `new` in the place of the session, for the robot just connected.
pub(crate) fn take_over(session: &mut Session, new: Session, options: &mut Options) {
    options.replay = None;
    options.real_ok = false;
    session.replace(new);
}

pub(super) fn listen(session: &mut Session, options: &mut Options) {
    // Two connections at once would both wait on the same port.
    if session.is_real() {
        restart(session, options);
    }
    let new = options
        .scene()
        .and_then(|s| Session::listen(&options.robot, &s, &options.address, options.at_start));
    match new {
        Ok(new) => take_over(session, new, options),
        Err(e) => session.error = Some(format!("{e:#}")),
    }
}

/// Connects every real robot again, each as it was connected, such as after
/// a robot file changed: a virtual one as a virtual one, the others beside
/// the first one where they stood. The robot that was chosen is chosen again.
pub(super) fn reconnect(session: &mut Session, options: &mut Options) {
    let all = session.connections();
    let Some((first, others)) = all.split_first() else {
        listen(session, options);
        return;
    };
    let chosen = session.chosen();
    // Two connections at once would both wait on the same port.
    restart(session, options);
    let scene = match options.scene() {
        Ok(scene) => scene,
        Err(e) => {
            session.error = Some(format!("{e:#}"));
            return;
        }
    };
    let new = match first.practice {
        true => Session::practise(&first.file, &scene),
        false => Session::listen(&first.file, &scene, &first.address, options.at_start),
    };
    match new {
        Ok(new) => take_over(session, new, options),
        Err(e) => {
            session.error = Some(format!("{e:#}"));
            return;
        }
    }
    let mut again = 0;
    let mut failed = Vec::new();
    for (j, other) in others.iter().enumerate() {
        // A virtual one has no address.
        let address = (!other.practice).then_some(&other.address);
        let (at_start, spot) = (options.at_start, other.spot);
        match session.connect_another(&other.file, &scene, address, at_start, spot) {
            // Those after one that failed have lower numbers now.
            Ok(_) if j + 1 == chosen => again = session.chosen(),
            Ok(_) => {}
            Err(e) => {
                let name = crate::library::label(&other.file);
                failed.push(format!("{name}: {e:#}."));
            }
        }
    }
    session.choose(again);
    if !failed.is_empty() {
        session.error = Some(format!(
            "{} of the {} robots were not connected again. {}",
            failed.len(),
            all.len(),
            failed.join(" ")
        ));
    }
}
