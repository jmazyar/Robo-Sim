//! The Check page: whether the robot sends what the app needs, and its
//! topics to choose from.

use super::connect::{reconnect, troubleshoot};
use super::{check, step};
use crate::Options;
use crate::files::write_atomic;
use crate::panel::Files;
use crate::session::{RealRobot, Session};
use crate::theme::orange;
use bevy::prelude::Mut;
use bevy_egui::egui;
use egui::RichText;
use robo_link::{Offer, Traffic};
use robo_msgs::{Connection, RobotConfig, RobotKind, SensorKind, Topics, Wire, first_connected};
use std::borrow::Cow;
use std::path::Path;

/// Something that the robot must send.
struct Need {
    name: &'static str,
    rate: f64,
    /// The slowest rate that the brain can work with.
    enough: f64,
    key: &'static str,
    topic: String,
    kind: &'static str,
}

fn needs(cfg: &RobotConfig, rates: [f64; 4]) -> Vec<Need> {
    let t = &cfg.topics;
    let need = |i: usize, name, enough, key, topic: &String, kind| Need {
        name,
        rate: rates[i],
        enough,
        key,
        topic: topic.clone(),
        kind,
    };
    let joints = need(
        2,
        "Joint angles",
        4.0,
        "joint_states",
        &t.joint_states,
        "JointState",
    );
    if matches!(cfg.kind, RobotKind::Arm(_)) {
        return vec![joints];
    }
    let mut all = vec![need(0, "Position", 4.0, "odom", &t.odom, "Odometry")];
    // Those of the arm that it carries.
    if cfg.carried_arm().is_some() {
        all.push(Need {
            name: "Arm's joint angles",
            ..joints
        });
    }
    if cfg.lidar().is_some() {
        all.push(need(1, "Laser scanner", 3.0, "scan", &t.scan, "LaserScan"));
    }
    if cfg.imu().is_some() {
        all.push(need(3, "IMU", 10.0, "imu", &t.imu, "Imu"));
    }
    all
}

/// Whether everything that the brain needs arrives often enough.
pub(super) fn ready(session: &Session) -> bool {
    let Some(real) = session.real_robot() else {
        return false;
    };
    let needs = needs(&session.cfg, real.rates);
    real.silence.is_some_and(|s| s < 1.0) && needs.iter().all(|n| n.rate >= n.enough)
}

/// Looks at what the robot sends.
pub(super) fn inspect(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
    files: &mut Files,
) {
    // Borrowed, not copied: it holds every topic that the robot offers.
    let Some(real) = session.real_robot() else {
        step(ui, 3, "Check what the robot sends", false);
        ui.weak("After connecting.");
        return;
    };
    let needs = needs(&session.cfg, real.rates);
    let ready = ready(session);
    step(ui, 3, "Check what the robot sends", ready);
    let mut change = Vec::new();
    for n in &needs {
        if n.rate >= n.enough {
            check(
                ui,
                Some(true),
                format!("{}: {:.0} per second", n.name, n.rate),
            );
            continue;
        }
        if n.rate > 0.0 {
            let text = format!(
                "{}: only {:.1} per second. At least {:.0} are needed.",
                n.name, n.rate, n.enough
            );
            check(ui, Some(false), text);
            continue;
        }
        check(ui, None, format!("{}: waiting for '{}'", n.name, n.topic));
        for offer in real.offers.iter().filter(|o| !o.listens) {
            if offer.kind.ends_with(n.kind) && offer.topic != n.topic {
                ui.horizontal_wrapped(|ui| {
                    ui.label(format!("The robot has '{}' instead.", offer.topic));
                    if ui.small_button("Use it").clicked() {
                        change.push((n.key, format!("{:?}", offer.topic)));
                    }
                });
            }
        }
    }
    // Read and shown, but not needed to drive.
    for (key, name, topic) in extras(&session.cfg) {
        let heard = arriving(real, &topic);
        match (heard, heard.and_then(|t| t.age)) {
            (Some(t), Some(age)) if age < FRESH => {
                let text = format!("{name}: {:.1} per second", t.rate);
                check(ui, Some(true), text);
                continue;
            }
            (Some(_), Some(age)) => {
                let text = format!("{name}: nothing came on '{topic}' for {age:.0} s.");
                check(ui, Some(false), text);
                continue;
            }
            _ => check(ui, None, format!("{name}: waiting for '{topic}'")),
        }
        // Only the settings under [topics] can be chosen here.
        if let Some(key) = key {
            for offer in fitting_role(real, key) {
                if offer.topic != topic {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(format!("The robot has '{}' instead.", offer.topic));
                        if ui.small_button("Use it").clicked() {
                            change.push((key, format!("{:?}", offer.topic)));
                        }
                    });
                }
            }
        }
    }
    if let Some(topic) = own_position(&session.cfg, real) {
        ui.horizontal_wrapped(|ui| {
            ui.label(format!(
                "The robot knows where it is on its own map ('{topic}'). That is better than its odometry."
            ));
            if ui.small_button("Use it").clicked() {
                change.push(("pose", format!("{topic:?}")));
            }
        });
    }
    if let Some(topic) = own_map(&session.cfg, real) {
        ui.horizontal_wrapped(|ui| {
            ui.label(format!(
                "The robot has a map of its own ('{topic}'). With it, the app shows the robot's map and plans on it."
            ));
            if ui.small_button("Use it").clicked() {
                change.push(("map", format!("{topic:?}")));
            }
        });
    }
    if let Some((key, value, text)) = wrong_command(&session.cfg, real) {
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(orange(), text);
            if ui.small_button("Use it").clicked() {
                change.push((key, value));
            }
        });
    }
    for (key, what, topic) in new_sensors(&session.cfg, real) {
        ui.horizontal_wrapped(|ui| {
            ui.label(format!(
                "The robot has {what} ('{topic}'), which the app can show."
            ));
            if ui.small_button("Use it").clicked() {
                change.push((key, format!("{topic:?}")));
            }
        });
    }
    // Only ROS 2 robots say which topics they have.
    if !real.offers.is_empty() {
        change.extend(topics(ui, &session.cfg, real));
    }
    if let Some(n) = sees_itself(session) {
        check(
            ui,
            Some(false),
            format!(
                "The laser hits the robot itself at {n} points, so it would not move. Check the size and the scanner's position and min_range in the robot file."
            ),
        );
    }
    if let Some(text) = laser_moved(session) {
        ui.colored_label(orange(), text);
    }
    if let Some(status) = &real.status {
        ui.colored_label(orange(), status);
    }
    if ready {
        ui.weak(if session.is_arm() {
            "The arm on the screen must stand exactly like the real one."
        } else if session.cfg.carried_arm().is_some() {
            "The red laser points must match what is really around the robot, and the arm on the screen must stand exactly like the real one."
        } else {
            "The red laser points must match what is really around the robot: walls in front must be in front."
        });
    } else if real.silence.is_none() {
        troubleshoot(ui, session.cfg.connection, real);
    }
    if !change.is_empty() {
        // The chosen robot's own file, which may be another robot's.
        let file = crate::crew::own_file(session, options);
        let changed = file.and_then(|file| {
            for (key, value) in &change {
                change_topic(&file, key, value)?;
            }
            Ok(())
        });
        match changed {
            Ok(()) => {
                reconnect(session, options);
                files.0.refresh();
            }
            Err(e) => session.error = Some(format!("{e:#}")),
        }
    }
}

/// The settings under `[topics]` that the app uses with this robot.
fn roles(cfg: &RobotConfig) -> Vec<&'static str> {
    let mut all = match &cfg.kind {
        RobotKind::Arm(arm) if arm.gripper.is_some() => {
            vec!["joint_states", "joint_trajectory", "gripper"]
        }
        RobotKind::Arm(_) => vec!["joint_states", "joint_trajectory"],
        _ if cfg.lidar().is_some() => vec!["odom", "scan", "cmd_vel", "goal", "pose", "map"],
        _ => vec!["odom", "cmd_vel", "goal", "pose", "map"],
    };
    // The arm that it carries.
    if let Some(arm) = cfg.carried_arm() {
        all.extend(["joint_states", "joint_trajectory"]);
        if arm.gripper.is_some() {
            all.push("gripper");
        }
    }
    if cfg.imu().is_some() {
        all.push("imu");
    }
    all.extend(DEVICES.into_iter().filter(|key| has_device(cfg, key)));
    all.extend(["camera", "depth", "cloud", "thermal", "audio", "speech"]);
    let ranges = cfg.ranges().len().min(RANGE_KEYS.len());
    all.extend(&RANGE_KEYS[..ranges]);
    if !matches!(cfg.kind, RobotKind::Arm(_)) {
        all.extend(["costmap", "local_costmap", "plan"]);
    }
    all
}

/// The settings under `[topics]` for the robot's satellite positioning,
/// compass and barometer, which it has only when its file says so.
const DEVICES: [&str; 3] = ["gps", "compass", "barometer"];

/// Whether the robot file has the device, sending, that a setting is for.
fn has_device(cfg: &RobotConfig, key: &str) -> bool {
    match key {
        "gps" => cfg.gps().is_some_and(|g| g.connected),
        "compass" => cfg.compass().is_some_and(|c| c.connected),
        "barometer" => cfg.barometer().is_some_and(|b| b.connected),
        _ => false,
    }
}

/// Seconds after the last message, before a topic counts as quiet.
const FRESH: f64 = 2.0;

/// Something that the app reads from the robot, beside what it needs to
/// drive: the setting under `[topics]`, if there is one, its name, and its
/// topic.
type Extra<'a> = (Option<&'static str>, Cow<'a, str>, Cow<'a, str>);

/// What the app reads from the robot beside what it needs to drive: its
/// satellite positioning, compass and barometer, and the joint angles of its
/// other arms. Only over ROS 2 and Unitree's connection, which say how their
/// topics arrive.
fn extras(cfg: &RobotConfig) -> Vec<Extra<'_>> {
    let mut all = Vec::new();
    let topics = matches!(
        cfg.connection,
        Connection::Ros2 | Connection::Unitree | Connection::UnitreeG1 | Connection::UnitreeH1
    );
    if !topics {
        return all;
    }
    for key in DEVICES {
        if has_device(cfg, key) {
            // As Mount's "On the real robot" sets it, else as [topics] has it.
            let topic = Cow::Owned(cfg.wire_topic(key, 0));
            // Only a topic under [topics] can be chosen on this page.
            let chosen = |w: &Wire| !w.topic.trim().is_empty();
            let usual = !cfg.wire(key, 0).is_some_and(chosen);
            let setting = usual.then_some(key);
            all.push((setting, Cow::Borrowed(role(key).0), topic));
        }
    }
    for arm in cfg.more_arms() {
        let name = format!("Joint angles of '{}'", arm.called());
        let topic = Cow::Owned(arm.topic_of("joint_states"));
        all.push((None, Cow::Owned(name), topic));
    }
    all
}

/// How the topic arrives, if the app listens to it.
fn arriving<'a>(real: &'a RealRobot, topic: &str) -> Option<&'a Traffic> {
    let topic = topic.trim_matches('/');
    real.traffic.iter().find(|t| t.topic == topic)
}

/// Settings under `[topics]` that may be left empty.
const OPTIONAL: [&str; 11] = [
    "pose",
    "map",
    "camera",
    "depth",
    "cloud",
    "thermal",
    "audio",
    "speech",
    "costmap",
    "local_costmap",
    "plan",
];

/// The settings for the topics of the robot's range sensors, in their order
/// in the robot file. They are kept together, as `ranges = [...]`.
const RANGE_KEYS: [&str; 8] = [
    "range_0", "range_1", "range_2", "range_3", "range_4", "range_5", "range_6", "range_7",
];
const RANGE_NAMES: [&str; 8] = [
    "Range sensor 1",
    "Range sensor 2",
    "Range sensor 3",
    "Range sensor 4",
    "Range sensor 5",
    "Range sensor 6",
    "Range sensor 7",
    "Range sensor 8",
];

/// Which range sensor a setting such as "range_0" is for.
fn range_index(key: &str) -> Option<usize> {
    RANGE_KEYS.iter().position(|k| *k == key)
}

/// Nav2's usual names for its costmaps: the setting, what it is, and how
/// the topic ends.
const COSTMAPS: [(&str, &str, &str); 2] = [
    ("costmap", "a global costmap", "global_costmap/costmap"),
    ("local_costmap", "a local costmap", "local_costmap/costmap"),
];

/// For a setting under `[topics]`: its name in the list, the message types
/// that fit, and whether the robot sends it, rather than receives it.
fn role(key: &str) -> (&'static str, &'static [&'static str], bool) {
    match key {
        "joint_states" => ("Joint angles", &["/JointState"], true),
        "joint_trajectory" => ("Arm commands", &["/JointTrajectory"], false),
        "gripper" => ("Gripper commands", &["/JointTrajectory"], false),
        "odom" => ("Position", &["/Odometry"], true),
        "scan" => ("Laser scanner", &["/LaserScan"], true),
        "cmd_vel" => ("Commands", &["/Twist", "/TwistStamped"], false),
        "goal" => ("Goals, such as from RViz", &["/PoseStamped"], true),
        "pose" => ("Place on its map", &["/PoseWithCovarianceStamped"], true),
        "map" => ("Its own map", &["/OccupancyGrid"], true),
        "camera" => ("Camera", &["/Image", "/CompressedImage"], true),
        "depth" => ("Depth camera", &["/Image"], true),
        "cloud" => ("3D points", &["/PointCloud2"], true),
        "costmap" => ("Costmap", &["/OccupancyGrid"], true),
        "local_costmap" => ("Local costmap", &["/OccupancyGrid"], true),
        "plan" => ("Planned path", &["/Path"], true),
        "imu" => ("IMU", &["/Imu"], true),
        "thermal" => ("Thermal camera", &["/Image", "/CompressedImage"], true),
        "audio" => ("Microphone", &["/AudioData"], true),
        "speech" => ("Speaker", &["/SoundRequest"], false),
        "gps" => ("Satellite positioning (GPS)", &["/NavSatFix"], true),
        "compass" => ("Compass", &["/MagneticField", "/Float64"], true),
        "barometer" => ("Barometer", &["/FluidPressure"], true),
        _ => match range_index(key) {
            Some(i) => (RANGE_NAMES[i], &["/Range"], true),
            None => ("", &[], false),
        },
    }
}

/// What a setting under `[topics]` is for, in plain words.
fn explain(key: &str) -> &'static str {
    match key {
        "joint_states" => "Joint angles: where each joint of the arm is now.",
        "joint_trajectory" => "Arm commands: the moves this app sends to the arm.",
        "gripper" => "Gripper commands: this app opens and closes the gripper with these.",
        "odom" => "Position: where the robot thinks it is, from counting its wheel turns.",
        "scan" => "Laser scanner: the distances that the robot measures all around.",
        "cmd_vel" => "Commands: the speeds this app sends.",
        "goal" => "Goals: places that another program, such as RViz, asks the robot to go to.",
        "pose" => "Where the robot's own software, such as AMCL, finds it on its map. Optional.",
        "map" => "The robot's own map, such as from its SLAM. Optional.",
        "camera" => "A camera, to watch in the app. Optional.",
        "depth" => "A depth camera, which measures how far each pixel is. Optional.",
        "cloud" => "Points in 3D, from a 3D lidar or a depth camera. Optional.",
        "costmap" => "Nav2's map of where the robot must not go. Optional.",
        "local_costmap" => "The same, near the robot. Optional.",
        "plan" => "The path that the robot's own navigation plans. Optional.",
        "imu" => "IMU: how the robot turns and speeds up.",
        "thermal" => "A thermal camera, which sees warmth. Optional.",
        "audio" | "speech" => VOICE_HELP,
        "gps" => "Satellite positioning (GPS): where the robot is on the Earth. Outdoors only.",
        "compass" => "Compass: which way the robot faces, from its magnetometer or its heading.",
        "barometer" => "Barometer: how high the robot is, from the air's pressure.",
        _ => "A range sensor: one distance, to the nearest thing ahead of it. Optional.",
    }
}

const VOICE_HELP: &str = "The robot's microphone and speaker, for talking to it. Optional.";
/// What to run on the robot for its microphone and speaker: audio_common's
/// audio_capture, as 16-bit sound, and sound_play, which speaks with festival.
const VOICE_COMMANDS: [(&str, &str); 3] = [
    (
        "Install",
        "sudo apt install ros-$ROS_DISTRO-audio-common festival",
    ),
    (
        "Microphone, on 'audio'",
        "ros2 run audio_capture audio_capture_node --ros-args -p format:=wave \
         -p sample_rate:=16000 -p channels:=1",
    ),
    (
        "Speaker, on 'robotsound'",
        "ros2 run sound_play soundplay_node.py",
    ),
];

/// The commands that give the robot a microphone and a speaker, to copy.
fn voice(ui: &mut egui::Ui) {
    egui::CollapsingHeader::new("Microphone and speaker").show(ui, |ui| {
        ui.label(VOICE_HELP);
        ui.weak("Run these on the robot, then choose 'audio' and 'robotsound' above.");
        for (what, command) in VOICE_COMMANDS {
            ui.horizontal(|ui| {
                if ui.button("Copy").clicked() {
                    ui.ctx().copy_text(command.into());
                }
                ui.label(what);
                let shown = RichText::new(command).small().monospace();
                ui.add(egui::Label::new(shown).truncate())
                    .on_hover_text(command);
            });
        }
    });
}

/// The topic that a setting under `[topics]` names now.
pub(crate) fn topic_of<'a>(t: &'a Topics, key: &str) -> &'a str {
    match key {
        "odom" => &t.odom,
        "scan" => &t.scan,
        "joint_states" => &t.joint_states,
        "cmd_vel" => &t.cmd_vel,
        "joint_trajectory" => &t.joint_trajectory,
        "gripper" => &t.gripper,
        "goal" => &t.goal,
        "pose" => &t.pose,
        "map" => &t.map,
        "camera" => &t.camera,
        "depth" => &t.depth,
        "cloud" => &t.cloud,
        "costmap" => &t.costmap,
        "local_costmap" => &t.local_costmap,
        "plan" => &t.plan,
        "imu" => &t.imu,
        "thermal" => &t.thermal,
        "audio" => &t.audio,
        "speech" => &t.speech,
        "gps" => &t.gps,
        "compass" => &t.compass,
        "barometer" => &t.barometer,
        _ => match range_index(key) {
            Some(i) => t.ranges.get(i).map_or("", String::as_str),
            None => "",
        },
    }
}

/// The robot's topics of one of these types, each once.
fn fitting<'a>(real: &'a RealRobot, kinds: &[&str], sends: bool) -> Vec<&'a Offer> {
    let mut fit: Vec<&Offer> = (real.offers.iter())
        .filter(|o| o.listens != sends && kinds.iter().any(|k| o.kind.ends_with(k)))
        .collect();
    fit.dedup_by(|a, b| a.topic == b.topic);
    fit
}

/// The robot's topics that fit a setting under `[topics]`. A heading as a
/// plain number fits the compass only on a topic that ends in "heading", as
/// the app reads it.
fn fitting_role<'a>(real: &'a RealRobot, key: &str) -> Vec<&'a Offer> {
    let (_, kinds, sends) = role(key);
    let mut fit = fitting(real, kinds, sends);
    if key == "compass" {
        let heading = |o: &&Offer| !o.kind.ends_with("/Float64") || o.topic.ends_with("heading");
        fit.retain(heading);
    }
    fit
}

/// Every topic that the app uses, to choose from the robot's own. Returns
/// the settings to change.
fn topics(ui: &mut egui::Ui, cfg: &RobotConfig, real: &RealRobot) -> Vec<(&'static str, String)> {
    let mut change = Vec::new();
    egui::CollapsingHeader::new("Topics").show(ui, |ui| {
        egui::Grid::new("topics").num_columns(3).show(ui, |ui| {
            for key in roles(cfg) {
                let name = role(key).0;
                let optional = OPTIONAL.contains(&key) || range_index(key).is_some();
                let now = topic_of(&cfg.topics, key);
                let fit = fitting_role(real, key);
                ui.label(name).on_hover_text(explain(key));
                let shown = if now.is_empty() { "not used" } else { now };
                egui::ComboBox::from_id_salt(key)
                    .width(200.0)
                    .selected_text(shown)
                    .show_ui(ui, |ui| {
                        if optional && ui.selectable_label(now.is_empty(), "not used").clicked() {
                            change.push((key, "\"\"".to_owned()));
                        }
                        for o in &fit {
                            let chosen = o.topic == now;
                            let item = ui.selectable_label(chosen, &o.topic);
                            if item.on_hover_text(&o.kind).clicked() && !chosen {
                                change.push((key, format!("{:?}", o.topic)));
                                // Commands with or without a time stamp, as the robot takes them.
                                if key == "cmd_vel" {
                                    let stamped = o.kind.ends_with("/TwistStamped");
                                    change.push(("cmd_vel_stamped", stamped.to_string()));
                                }
                            }
                        }
                        if fit.is_empty() {
                            ui.weak("The robot has no topic of this kind.");
                        }
                    });
                if !now.is_empty() && !fit.iter().any(|o| o.topic == now) {
                    ui.colored_label(orange(), "not on the robot");
                }
                ui.end_row();
            }
        });
        others(ui, cfg, real);
        voice(ui);
    });
    change
}

const OTHERS: &str = "The topics above are for the first sensor of each kind. The others' \
                      come from their names, or a topic = \"…\" in their tables in the \
                      robot's file.";

/// The topics of the robot's other sensors of a kind, after the first.
fn others(ui: &mut egui::Ui, cfg: &RobotConfig, real: &RealRobot) {
    let mut all = Vec::new();
    for kind in SensorKind::ALL {
        if kind == SensorKind::Range {
            continue;
        }
        for (name, topic) in cfg.sensor_topics(kind).into_iter().skip(1) {
            all.push((kind.key(), name, topic));
        }
    }
    if all.is_empty() {
        return;
    }
    ui.add_space(4.0);
    ui.label(RichText::new("Other sensors").strong())
        .on_hover_text(OTHERS);
    for (kind, name, topic) in all {
        let heard = (real.offers.iter()).any(|o| o.topic.ends_with(&topic));
        ui.horizontal(|ui| {
            ui.label(format!("{kind} '{name}': {topic}"));
            if !heard {
                ui.colored_label(orange(), "not on the robot");
            }
        });
    }
}

/// Writes `value` for `key` under `[topics]` of the robot file `file`.
fn change_topic(file: &Path, key: &str, value: &str) -> anyhow::Result<()> {
    let text = std::fs::read_to_string(file)?;
    let text = match range_index(key) {
        // One topic in the list of all the range sensors' topics.
        Some(i) => {
            let mut ranges = RobotConfig::parse(&text)?.topics.ranges;
            ranges.resize(ranges.len().max(i + 1), String::new());
            ranges[i] = value.trim_matches('"').to_owned();
            Topics::change(&text, "ranges", &format!("{ranges:?}"))?
        }
        None => Topics::change(&text, key, value)?,
    };
    write_atomic(file, text)?;
    Ok(())
}

/// A topic where the robot's own navigation says where it is, such as AMCL's,
/// if the robot file does not use one yet.
fn own_position<'a>(cfg: &RobotConfig, real: &'a RealRobot) -> Option<&'a str> {
    if !cfg.topics.pose.is_empty() || matches!(cfg.kind, RobotKind::Arm(_)) {
        return None;
    }
    (real.offers.iter())
        .filter(|o| !o.listens && o.kind.ends_with("/PoseWithCovarianceStamped"))
        .map(|o| o.topic.as_str())
        .find(|t| !t.contains("initialpose"))
}

/// A topic with the robot's own map, such as from slam_toolbox or Nav2's
/// map_server, if the robot file does not use one yet. Only together with the
/// robot's place on that map: without it, the map cannot be lined up.
fn own_map<'a>(cfg: &RobotConfig, real: &'a RealRobot) -> Option<&'a str> {
    if !cfg.topics.map.is_empty() || cfg.topics.pose.is_empty() {
        return None;
    }
    let maps: Vec<&str> = (real.offers.iter())
        .filter(|o| !o.listens && o.kind.ends_with("/OccupancyGrid"))
        .map(|o| o.topic.as_str())
        // Nav2's costmaps are grids too, but of where not to drive.
        .filter(|t| !t.contains("costmap"))
        .collect();
    maps.iter()
        .find(|t| t.trim_matches('/') == "map")
        .or(maps.first())
        .copied()
}

/// A camera of the robot, if the robot file uses none yet. Compressed
/// pictures if it has them, because they need far less of the network.
fn own_camera<'a>(cfg: &RobotConfig, real: &'a RealRobot) -> Option<&'a str> {
    if !cfg.topics.camera.is_empty() {
        return None;
    }
    let small = fitting(real, &["/CompressedImage"], true);
    let raw = fitting(real, &["/Image"], true);
    // Depth pictures are less telling to look at.
    let picked = (small.iter())
        .filter(|o| o.topic.ends_with("/compressed"))
        .chain(raw.iter())
        .find(|o| !o.topic.contains("depth") && !o.topic.contains("thermal"))
        .copied();
    picked.map(|o| o.topic.as_str())
}

/// Cameras and 3D sensors of the robot that the robot file does not use yet:
/// the setting, what it is, and the topic.
fn new_sensors<'a>(
    cfg: &RobotConfig,
    real: &'a RealRobot,
) -> Vec<(&'static str, &'static str, &'a str)> {
    let mut out = Vec::new();
    if let Some(topic) = own_camera(cfg, real) {
        out.push(("camera", "a camera", topic));
    }
    let pictures = fitting(real, &["/Image"], true);
    // A colour camera first, such as a webcam, sends no depth.
    let colour_only = first_connected(cfg.cameras()).is_some_and(|c| !c.depth);
    if cfg.topics.depth.is_empty()
        && !colour_only
        && let Some(o) = pictures.into_iter().find(|o| o.topic.contains("depth"))
    {
        out.push(("depth", "a depth camera", o.topic.as_str()));
    }
    let thermal = fitting(real, &["/Image", "/CompressedImage"], true);
    let warm = |o: &&Offer| o.topic.contains("thermal");
    if cfg.topics.thermal.is_empty()
        && let Some(o) = thermal.into_iter().find(warm)
    {
        out.push(("thermal", "a thermal camera", o.topic.as_str()));
    }
    let clouds = fitting(real, &["/PointCloud2"], true);
    if cfg.topics.cloud.is_empty()
        && let Some(o) = clouds.into_iter().next()
    {
        out.push(("cloud", "3D points", o.topic.as_str()));
    }
    let grids = fitting(real, &["/OccupancyGrid"], true);
    for (key, what, end) in COSTMAPS {
        if topic_of(&cfg.topics, key).is_empty()
            && let Some(o) = grids.iter().copied().find(|o| o.topic.ends_with(end))
        {
            out.push((key, what, o.topic.as_str()));
        }
    }
    let paths = fitting(real, &["/Path"], true);
    let plan = |o: &&Offer| o.topic.trim_matches('/') == "plan";
    if cfg.topics.plan.is_empty()
        && let Some(o) = paths.into_iter().find(plan)
    {
        out.push(("plan", "a planned path", o.topic.as_str()));
    }
    out
}

/// Whether the robot's tf puts its laser scanner somewhere else than the
/// robot file does.
fn laser_moved(session: &Session) -> Option<String> {
    let lidar = session.cfg.lidar()?;
    let scan = session.scan.as_ref()?;
    let ([x, y, _], _) = session.frame(&scan.header.frame_id)?;
    let [fx, fy, _] = lidar.position;
    if (x - fx).hypot(y - fy) < 0.05 {
        return None;
    }
    Some(format!(
        "The robot's tf puts the laser scanner at x {x:.2} m, y {y:.2} m, but the robot file at x {fx:.2} m, y {fy:.2} m. Change the lidar's position in the robot file, so that the map lines up."
    ))
}

/// A setting under `[topics]` that should change: its key, its new value,
/// and why.
type Change = (&'static str, String, String);

/// Whether the robot listens for commands somewhere else, or in another form:
/// for driving, for its arm, or both, for a robot that carries an arm.
fn wrong_command(cfg: &RobotConfig, real: &RealRobot) -> Option<Change> {
    let t = &cfg.topics;
    let (speeds, moves) = (t.cmd_vel.as_str(), t.joint_trajectory.as_str());
    let drive: Wanted = ("cmd_vel", speeds, &["/Twist", "/TwistStamped"]);
    let arm: Wanted = ("joint_trajectory", moves, &["/JointTrajectory"]);
    let both = [drive, arm];
    let commands = match cfg.kind {
        RobotKind::Arm(_) => &both[1..],
        _ if cfg.carried_arm().is_some() => &both[..],
        _ => &both[..1],
    };
    (commands.iter()).find_map(|&command| wrong_topic(cfg, real, command))
}

/// The key of a command's topic, its topic now, and the kinds of message that
/// fit.
type Wanted<'a> = (&'static str, &'a str, &'static [&'static str]);

/// Whether the robot listens for one kind of command somewhere else, or in
/// another form.
fn wrong_topic(cfg: &RobotConfig, real: &RealRobot, command: Wanted<'_>) -> Option<Change> {
    let (key, topic, kinds) = command;
    let listening: Vec<_> = (real.offers.iter())
        .filter(|o| o.listens && kinds.iter().any(|k| o.kind.ends_with(k)))
        .collect();
    let here: Vec<_> = listening.iter().filter(|o| o.topic == *topic).collect();
    if here.is_empty() {
        let other = listening.first()?;
        let text = format!(
            "The robot takes commands on '{}', not on '{topic}'.",
            other.topic
        );
        return Some((key, format!("{:?}", other.topic), text));
    }
    if key != "cmd_vel" {
        return None;
    }
    let stamped = cfg.topics.cmd_vel_stamped;
    let fits = |o: &&&robo_link::Offer| o.kind.ends_with("/TwistStamped") == stamped;
    (!here.iter().any(fits)).then(|| {
        let text = if stamped {
            "The robot takes commands without a time stamp."
        } else {
            "The robot takes commands with a time stamp."
        };
        ("cmd_vel_stamped", (!stamped).to_string(), text.to_owned())
    })
}

/// How many laser points lie inside the robot's own outline.
fn sees_itself(session: &Session) -> Option<usize> {
    let half = match &session.cfg.kind {
        RobotKind::Mobile(m) => [m.size[0] / 2.0, m.size[1] / 2.0],
        RobotKind::Legged(l) => [l.size[0] / 2.0, l.size[1] / 2.0],
        _ => return None,
    };
    let at = session.cfg.lidar()?.position;
    let inside = (session.scan.as_ref()?.hits())
        .filter(|[x, y]| (x + at[0]).abs() < half[0] && (y + at[1]).abs() < half[1])
        .count();
    (inside > 0).then_some(inside)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_the_right_command_topic() {
        let text = include_str!("../../../../robots/amr.toml");
        let cfg = RobotConfig::parse(text).unwrap();
        let offer = |topic: &str, kind: &str| RealRobot {
            offers: vec![Offer {
                topic: topic.into(),
                kind: format!("geometry_msgs/msg/{kind}"),
                listens: true,
            }],
            ..Default::default()
        };
        assert!(wrong_command(&cfg, &offer("cmd_vel", "Twist")).is_none());
        let (key, value, _) = wrong_command(&cfg, &offer("cmd_vel", "TwistStamped")).unwrap();
        assert_eq!((key, value.as_str()), ("cmd_vel_stamped", "true"));
        let (key, value, _) = wrong_command(&cfg, &offer("base/cmd_vel", "Twist")).unwrap();
        assert_eq!((key, value.as_str()), ("cmd_vel", "\"base/cmd_vel\""));
        assert!(wrong_command(&cfg, &RealRobot::default()).is_none());
    }

    /// An arm with a gripper, for the AMR to carry.
    const CARRIED_ARM: &str = "\n[type.mobile.arm]\nurdf = \"arm6.urdf\"\n\
                               tool_link = \"tool0\"\nhome = [0.0, 0.5, 1.4, 0.0, 1.2, 0.0]\n\
                               speed = 0.5\nmount = [0.2, 0.0, 0.25]\n\
                               [type.mobile.arm.gripper]\njoints = [\"finger\"]\n\
                               open = [0.05]\nclosed = [0.0]\n";

    #[test]
    fn a_robot_that_carries_an_arm_needs_the_arms_topics_too() {
        let amr = include_str!("../../../../robots/amr.toml");
        let text = format!("{amr}{CARRIED_ARM}");
        let cfg = RobotConfig::parse(&text).unwrap();
        let all = needs(&cfg, [10.0; 4]);
        assert!(all.iter().any(|n| n.key == "odom"));
        assert!(all.iter().any(|n| n.key == "joint_states"));
        let keys = roles(&cfg);
        for key in ["cmd_vel", "joint_states", "joint_trajectory", "gripper"] {
            assert!(keys.contains(&key), "{key}");
        }
        // It takes velocities where its file says, and its arm's moves
        // elsewhere.
        let offer = |topic: &str, kind: &str| Offer {
            topic: topic.into(),
            kind: kind.into(),
            listens: true,
        };
        let real = RealRobot {
            offers: vec![
                offer("cmd_vel", "msg/Twist"),
                offer("arm/joint_trajectory", "msg/JointTrajectory"),
            ],
            ..Default::default()
        };
        let (key, value, _) = wrong_command(&cfg, &real).unwrap();
        assert_eq!(key, "joint_trajectory");
        assert_eq!(value, "\"arm/joint_trajectory\"");
    }

    #[test]
    fn offers_the_robots_own_map_and_not_its_costmaps() {
        let text = include_str!("../../../../robots/amr.toml");
        let mut cfg = RobotConfig::parse(text).unwrap();
        let real = RealRobot {
            offers: ["global_costmap/costmap", "map", "local_costmap/costmap"]
                .map(|topic| Offer {
                    topic: topic.into(),
                    kind: "nav_msgs/msg/OccupancyGrid".into(),
                    listens: false,
                })
                .into(),
            ..Default::default()
        };
        // Not before the robot says where it is on the map.
        assert_eq!(own_map(&cfg, &real), None);
        cfg.topics.pose = "amcl_pose".into();
        assert_eq!(own_map(&cfg, &real), Some("map"));
        cfg.topics.map = "map".into();
        assert_eq!(own_map(&cfg, &real), None);
    }

    #[test]
    fn lists_the_robots_topics_by_what_they_are_for() {
        let text = include_str!("../../../../robots/amr.toml");
        let cfg = RobotConfig::parse(text).unwrap();
        let offer = |topic: &str, kind: &str, listens| Offer {
            topic: topic.into(),
            kind: format!("geometry_msgs/msg/{kind}"),
            listens,
        };
        let real = RealRobot {
            offers: vec![
                offer("amcl_pose", "PoseWithCovarianceStamped", false),
                offer("base/cmd_vel", "TwistStamped", true),
                offer("cmd_vel", "Twist", true),
                offer("cmd_vel", "TwistStamped", true),
                offer("goal_pose", "PoseStamped", false),
            ],
            ..Default::default()
        };
        let fit = |key| {
            let (_, kinds, sends) = role(key);
            fitting(&real, kinds, sends)
                .into_iter()
                .map(|o| o.topic.as_str())
                .collect::<Vec<_>>()
        };
        // Each topic once, and only of the right kind and direction.
        assert_eq!(fit("cmd_vel"), ["base/cmd_vel", "cmd_vel"]);
        assert_eq!(fit("goal"), ["goal_pose"]);
        assert_eq!(fit("pose"), ["amcl_pose"]);
        assert!(fit("map").is_empty());
        for key in roles(&cfg) {
            assert!(!role(key).0.is_empty(), "{key}");
        }
        assert_eq!(topic_of(&cfg.topics, "cmd_vel"), "cmd_vel");
    }

    #[test]
    fn offers_cameras_and_3d_points() {
        let text = include_str!("../../../../robots/amr.toml");
        let cfg = RobotConfig::parse(text).unwrap();
        let offer = |topic: &str, kind: &str| Offer {
            topic: topic.into(),
            kind: format!("sensor_msgs/msg/{kind}"),
            listens: false,
        };
        let real = RealRobot {
            offers: vec![
                offer("camera/color/image_raw", "Image"),
                offer("camera/depth/image_rect_raw", "Image"),
                offer("lidar/points", "PointCloud2"),
            ],
            ..Default::default()
        };
        let found = new_sensors(&cfg, &real);
        let keys: Vec<&str> = found.iter().map(|f| f.0).collect();
        assert_eq!(keys, ["camera", "depth", "cloud"]);
        assert_eq!(found[0].2, "camera/color/image_raw");
        assert_eq!(found[1].2, "camera/depth/image_rect_raw");
    }

    /// Satellite positioning, a compass and a barometer, for the AMR.
    const DEVICES_TOML: &str = "\n[type.mobile.gps]\n[type.mobile.compass]\n\
                                [type.mobile.barometer]\n";

    #[test]
    fn lists_satellite_positioning_compass_and_barometer_when_the_robot_has_them() {
        let amr = include_str!("../../../../robots/amr.toml");
        let cfg = RobotConfig::parse(amr).unwrap();
        assert!(!roles(&cfg).contains(&"gps"));
        assert!(extras(&cfg).is_empty());
        let cfg = RobotConfig::parse(&format!("{amr}{DEVICES_TOML}")).unwrap();
        let keys = roles(&cfg);
        for key in DEVICES {
            assert!(keys.contains(&key), "{key}");
        }
        let found = extras(&cfg);
        let shown: Vec<_> = found.iter().map(|f| (f.0, &*f.2)).collect();
        assert_eq!(
            shown,
            [
                (Some("gps"), "gps/fix"),
                (Some("compass"), "imu/mag"),
                (Some("barometer"), "pressure"),
            ]
        );
        // Nothing has come yet; then the positions come 5 times a second.
        let mut real = RealRobot::default();
        assert!(arriving(&real, "gps/fix").is_none());
        real.traffic.push(Traffic {
            topic: "gps/fix".into(),
            rate: 5.0,
            age: Some(0.1),
        });
        assert!(arriving(&real, "/gps/fix").is_some());
    }

    #[test]
    fn a_heading_as_a_number_fits_the_compass_only_on_a_heading_topic() {
        let offer = |topic: &str, kind: &str| Offer {
            topic: topic.into(),
            kind: kind.into(),
            listens: false,
        };
        let real = RealRobot {
            offers: vec![
                offer("compass/heading", "std_msgs/msg/Float64"),
                offer("imu/mag", "sensor_msgs/msg/MagneticField"),
                offer("speed", "std_msgs/msg/Float64"),
                offer("gps/fix", "sensor_msgs/msg/NavSatFix"),
            ],
            ..Default::default()
        };
        let fit = |key| {
            fitting_role(&real, key)
                .into_iter()
                .map(|o| o.topic.as_str())
                .collect::<Vec<_>>()
        };
        assert_eq!(fit("compass"), ["compass/heading", "imu/mag"]);
        assert_eq!(fit("gps"), ["gps/fix"]);
        assert!(fit("barometer").is_empty());
    }
}
