//! The window that leads from the simulation to the real robot, step by step.

use crate::panel::{Files, GREEN, MENU_HEIGHT, ORANGE, PANEL_WIDTH, RED, STATUS_HEIGHT};
use crate::session::{RealRobot, Session};
use crate::{Options, restart};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::{Color32, RichText};
use robo_brain::GridMap;
use robo_link::{Address, Offer, Picture};
use robo_msgs::{Connection, RobotConfig, RobotKind, Topics, Twist};
use robo_sim::suite::{Pass, Report, Suite, Vary};
use robo_sim::{Faults, Scene};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, TryRecvError, channel};
use std::sync::{Arc, Mutex};

const RUNS: u64 = 20;

struct Testing {
    suite: Suite,
    finished: Arc<AtomicU64>,
    done: Mutex<Receiver<anyhow::Result<Report>>>,
}

/// A movement to try, and where the robot was before it.
#[derive(Clone, Copy, PartialEq)]
enum Try {
    Forward,
    Back,
    Left,
    Right,
}

#[derive(Resource)]
pub struct RealWindow {
    pub open: bool,
    testing: Option<Testing>,
    tested: Option<(Suite, anyhow::Result<Report>)>,
    /// The movement, and where it began: x, y and heading.
    tried: Option<(Try, [f64; 3])>,
    /// The last try and how far it went: metres or rad in the direction asked.
    result: Option<(Try, f64)>,
    /// The camera's picture as the window shows it.
    camera: Option<(egui::TextureHandle, Arc<Picture>)>,
}

impl RealWindow {
    pub fn new(open: bool) -> Self {
        Self {
            open,
            testing: None,
            tested: None,
            tried: None,
            result: None,
            camera: None,
        }
    }

    pub fn busy(&self) -> bool {
        self.testing.is_some()
    }

    /// Runs the mission many times in the background.
    fn test(&mut self, session: &Session, options: &Options) {
        let arm = session.is_arm();
        let suite = Suite {
            name: "Your mission".into(),
            robot: options.robot.clone(),
            scene: options.scene.clone(),
            runs: RUNS,
            goals: session.mission.clone(),
            vary: Vary {
                start: if arm { 0.0 } else { 0.2 },
                heading: if arm { 0.0 } else { 0.2 },
                boxes: 0,
                people: !arm,
            },
            // About what real sensors do.
            faults: if arm {
                Faults::default()
            } else {
                Faults {
                    laser_noise: 0.01,
                    lost_rays: 0.02,
                    lost_messages: 0.02,
                    delay: 0.05,
                    drift: 0.01,
                }
            },
            pass: Pass {
                max_time: 120.0 + 180.0 * session.mission.len() as f64,
                ..Pass::default()
            },
        };
        let finished = Arc::new(AtomicU64::new(0));
        let (send, done) = channel();
        let (job, count) = (suite.clone(), finished.clone());
        // The window needs some of the processor too.
        let workers = std::thread::available_parallelism().map_or(1, usize::from) / 2;
        std::thread::spawn(move || {
            let _ = send.send(job.run_all(1, workers, &count));
        });
        self.tested = None;
        self.testing = Some(Testing {
            suite,
            finished,
            done: Mutex::new(done),
        });
    }

    fn collect(&mut self) {
        let Some(testing) = &self.testing else {
            return;
        };
        let result = match testing.done.lock().map(|d| d.try_recv()) {
            Ok(Ok(result)) => result,
            Ok(Err(TryRecvError::Empty)) => return,
            _ => Err(anyhow::anyhow!("The test stopped unexpectedly.")),
        };
        self.tested = self.testing.take().map(|t| (t.suite, result));
    }
}

/// A heading with a mark that says whether the step is done.
fn step(ui: &mut egui::Ui, number: u32, title: &str, done: bool) {
    ui.add_space(4.0);
    ui.horizontal(|ui| {
        let (mark, color) = if done {
            ("✔".to_owned(), GREEN)
        } else {
            (number.to_string(), Color32::from_rgb(120, 180, 255))
        };
        ui.label(RichText::new(mark).strong().size(16.0).color(color));
        ui.label(RichText::new(title).strong().size(16.0));
    });
}

/// One thing to check, with its result.
fn check(ui: &mut egui::Ui, good: Option<bool>, text: impl Into<String>) {
    let (mark, color) = match good {
        Some(true) => ("✔", GREEN),
        Some(false) => ("✖", RED),
        None => ("…", ORANGE),
    };
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new(mark).color(color).strong());
        ui.label(text.into());
    });
}

pub fn window(
    mut contexts: EguiContexts,
    mut this: ResMut<RealWindow>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    mut files: ResMut<Files>,
) -> Result {
    this.collect();
    if !this.open {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let mut open = true;
    egui::Window::new("From the simulation to the real robot")
        .open(&mut open)
        .resizable(false)
        .default_pos([PANEL_WIDTH + 20.0, MENU_HEIGHT + 60.0])
        .default_width(430.0)
        .show(ctx, |ui| {
            ui.set_width(430.0);
            let room = ctx.viewport_rect().height() - 90.0 - MENU_HEIGHT - STATUS_HEIGHT;
            // Scroll only when the whole height is used.
            egui::ScrollArea::vertical()
                .max_height(room)
                .min_scrolled_height(room)
                .show(ui, |ui| {
                    rehearse(ui, &mut this, &mut session, &mut options);
                    ui.separator();
                    connect(ui, &mut this, &mut session, &mut options, &mut files);
                    ui.separator();
                    let ready = inspect(ui, &mut session, &mut options, &mut files);
                    ui.separator();
                    drive(ui, &mut this, &mut session, &mut options, ready);
                });
        });
    this.open = open;
    Ok(())
}

// ------------------------------------------------------------ 1: rehearse

fn rehearse(
    ui: &mut egui::Ui,
    this: &mut RealWindow,
    session: &mut Session,
    options: &mut Options,
) {
    let passed = matches!(&this.tested, Some((_, Ok(r))) if r.passed);
    step(ui, 1, "Test the mission in the simulation", passed);
    let stops = session.mission.len();
    if stops == 0 {
        ui.label(if session.is_arm() {
            "Move the tool somewhere first, in the panel on the left."
        } else {
            "Click on the floor to send the robot somewhere. Shift+click adds more stops."
        });
    } else {
        let places = if stops == 1 { "stop" } else { "stops" };
        ui.label(format!(
            "The mission has {stops} {places}. The test repeats it with other starts and with sensors as bad as real ones."
        ));
    }
    if let Some(testing) = &this.testing {
        let n = testing.finished.load(Ordering::Relaxed);
        let bar = egui::ProgressBar::new(n as f32 / RUNS as f32);
        ui.add(bar.text(format!("{n} of {RUNS}")));
    } else if !session.is_real() {
        ui.horizontal(|ui| {
            let ready = stops > 0 && options.edited.is_none();
            let button = egui::Button::new(format!("Test it {RUNS} times"));
            let hint = "Save the scene in the scene editor first, and give the robot a goal.";
            if ui
                .add_enabled(ready, button)
                .on_disabled_hover_text(hint)
                .clicked()
            {
                this.test(session, options);
            }
            if ui
                .add_enabled(stops > 0, egui::Button::new("Show it"))
                .clicked()
            {
                options.replay = None;
                restart(session, options);
                session.run_mission();
            }
        });
    }
    let mut watch = None;
    match &this.tested {
        Some((suite, Ok(report))) => {
            let good = report.runs.iter().filter(|r| r.success).count();
            check(
                ui,
                Some(report.passed),
                format!("{good} of {} runs succeeded.", report.runs.len()),
            );
            if good > 0 {
                ui.weak(format!(
                    "{:.0} s on average. At most {:.0} cm beside a goal.",
                    report.average_time,
                    100.0 * report.largest_error
                ));
            }
            for run in report.runs.iter().filter(|r| !r.success).take(3) {
                ui.horizontal(|ui| {
                    if !session.is_real() && ui.small_button("Watch").clicked() {
                        watch = Some((suite.clone(), run.seed));
                    }
                    ui.label(run.problem.clone().unwrap_or_default());
                });
            }
        }
        Some((_, Err(e))) => check(ui, Some(false), format!("{e:#}")),
        None => {}
    }
    if watch.is_some() {
        options.replay = watch;
        restart(session, options);
    }
}

// ------------------------------------------------------------- 2: connect

/// What to do on the robot's side, and a command to copy.
fn instructions(connection: Connection) -> (&'static str, Option<&'static str>) {
    const BRIDGE: &str = "docker run --rm --net host -e ROS_DISTRO=jazzy eclipse/zenoh-bridge-ros2dds:latest -l tcp/0.0.0.0:7447";
    match connection {
        Connection::Ros2 => (
            "On the robot, start its ROS 2 driver and this bridge, with the robot's ROS version. Enter the robot's address, or leave it empty to search the local network.",
            Some(BRIDGE),
        ),
        Connection::Unitree | Connection::UnitreeG1 | Connection::UnitreeH1 => (
            "Let the robot stand in its normal walking mode. Start this bridge on a computer in its network, and enter that computer's address.",
            Some(BRIDGE),
        ),
        Connection::Mavlink => (
            "Let PX4 send MAVLink to this computer, and wait for it with udpin. Keep the remote control at hand: the pilot always wins.",
            None,
        ),
        Connection::Ur => (
            "Switch the robot on, release the brakes, and select Remote Control on the pendant. Enter the address that the pendant shows.",
            None,
        ),
        Connection::Json => (
            "Start the adapter program for your robot, and enter its address. The guide links to an example.",
            None,
        ),
    }
}

fn connect(
    ui: &mut egui::Ui,
    this: &mut RealWindow,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
) {
    step(ui, 2, "Connect", session.is_real());
    if session.is_real() {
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
        return;
    }
    let connection = session.cfg.connection;
    let (text, command) = instructions(connection);
    ui.label(text);
    if let Some(command) = command {
        ui.horizontal(|ui| {
            if ui.button("Copy").clicked() {
                ui.ctx().copy_text(command.into());
            }
            ui.add(egui::Label::new(RichText::new(command).small().monospace()).truncate())
                .on_hover_text(command);
        });
    }
    let settings = &mut files.1;
    let robot = crate::library::id(&options.robot);
    let address = settings.addresses.entry(robot).or_default();
    let zenoh = !matches!(
        connection,
        Connection::Mavlink | Connection::Ur | Connection::Json
    );
    let mut changed = false;
    egui::Grid::new("real").show(ui, |ui| {
        ui.label("Address");
        let field = egui::TextEdit::singleline(address).hint_text(connection.example());
        changed |= ui.add_sized([300.0, 20.0], field).lost_focus();
        ui.end_row();
        if zenoh {
            ui.label("Namespace");
            let field = egui::TextEdit::singleline(&mut settings.namespace).hint_text("none");
            changed |= ui.add_sized([300.0, 20.0], field).lost_focus();
            ui.end_row();
        }
    });
    let address = address.trim().to_owned();
    if changed {
        settings.addresses.retain(|_, a| !a.trim().is_empty());
        files.0.save_settings(&files.1);
    }
    ui.horizontal(|ui| {
        let simple = !address.is_empty() || zenoh;
        if ui
            .add_enabled(simple, egui::Button::new("Connect"))
            .on_disabled_hover_text("Enter the robot's address first.")
            .clicked()
        {
            options.address = Address {
                connect: (!address.is_empty()).then_some(address),
                listen: None,
                namespace: files.1.namespace.clone(),
            };
            listen(session, options);
            this.result = None;
        }
        if ui
            .button("Practise with a virtual robot")
            .on_hover_text("Everything is the same, but the robot is simulated.")
            .clicked()
        {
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
    ui.weak("The app only listens at first. Nothing moves yet.");
}

fn take_over(session: &mut Session, new: Session, options: &mut Options) {
    options.replay = None;
    options.real_ok = false;
    session.replace(new);
}

fn listen(session: &mut Session, options: &mut Options) {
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

// ------------------------------------------------------------- 3: inspect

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

fn needs(cfg: &RobotConfig, rates: [f64; 3]) -> Vec<Need> {
    let t = &cfg.topics;
    let need = |i: usize, name, enough, key, topic: &String, kind| Need {
        name,
        rate: rates[i],
        enough,
        key,
        topic: topic.clone(),
        kind,
    };
    if matches!(cfg.kind, RobotKind::Arm(_)) {
        return vec![need(
            2,
            "Joint angles",
            4.0,
            "joint_states",
            &t.joint_states,
            "JointState",
        )];
    }
    let mut all = vec![need(0, "Position", 4.0, "odom", &t.odom, "Odometry")];
    if cfg.lidar().is_some() {
        all.push(need(1, "Laser scanner", 3.0, "scan", &t.scan, "LaserScan"));
    }
    all
}

/// Looks at what the robot sends. Returns whether it can be driven.
fn inspect(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
) -> bool {
    let real = session.real_robot().cloned();
    let Some(real) = real else {
        step(ui, 3, "Check what the robot sends", false);
        ui.weak("After connecting.");
        return false;
    };
    let needs = needs(&session.cfg, real.rates);
    let mut ready = real.silence.is_some_and(|s| s < 1.0);
    ready &= needs.iter().all(|n| n.rate >= n.enough);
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
    if let Some(topic) = own_position(&session.cfg, &real) {
        ui.horizontal_wrapped(|ui| {
            ui.label(format!(
                "The robot knows where it is on its own map ('{topic}'). That is better than its odometry."
            ));
            if ui.small_button("Use it").clicked() {
                change.push(("pose", format!("{topic:?}")));
            }
        });
    }
    if let Some(topic) = own_map(&session.cfg, &real) {
        ui.horizontal_wrapped(|ui| {
            ui.label(format!(
                "The robot has a map of its own ('{topic}'). With it, the app shows the robot's map and plans on it."
            ));
            if ui.small_button("Use it").clicked() {
                change.push(("map", format!("{topic:?}")));
            }
        });
    }
    if let Some((key, value, text)) = wrong_command(&session.cfg, &real) {
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(ORANGE, text);
            if ui.small_button("Use it").clicked() {
                change.push((key, value));
            }
        });
    }
    if let Some(topic) = own_camera(&session.cfg, &real) {
        ui.horizontal_wrapped(|ui| {
            ui.label(format!(
                "The robot has a camera ('{topic}'). Robot > Camera… then shows its pictures."
            ));
            if ui.small_button("Use it").clicked() {
                change.push(("camera", format!("{topic:?}")));
            }
        });
    }
    // Only ROS 2 robots say which topics they have.
    if !real.offers.is_empty() {
        change.extend(topics(ui, &session.cfg, &real));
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
    if let Some(status) = &real.status {
        ui.colored_label(ORANGE, status);
    }
    if ready {
        ui.weak(if session.is_arm() {
            "The arm on the screen must stand exactly like the real one."
        } else {
            "The red laser points must match what is really around the robot: walls in front must be in front."
        });
    } else if real.silence.is_none() && real.offers.is_empty() {
        ui.weak("Nothing heard yet. Check the address, and that the robot's side is running.");
    }
    if !change.is_empty() {
        let mut changed = Ok(());
        for (key, value) in &change {
            changed = changed.and_then(|()| change_topic(options, key, value));
        }
        match changed {
            Ok(()) => {
                listen(session, options);
                files.0.refresh();
            }
            Err(e) => session.error = Some(format!("{e:#}")),
        }
    }
    ready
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
    all.push("camera");
    all
}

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
        _ => ("", &[], false),
    }
}

/// The topic that a setting under `[topics]` names now.
fn topic_of<'a>(t: &'a Topics, key: &str) -> &'a str {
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
        _ => "",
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

/// Every topic that the app uses, to choose from the robot's own. Returns
/// the settings to change.
fn topics(ui: &mut egui::Ui, cfg: &RobotConfig, real: &RealRobot) -> Vec<(&'static str, String)> {
    let mut change = Vec::new();
    egui::CollapsingHeader::new("Topics").show(ui, |ui| {
        egui::Grid::new("topics").num_columns(3).show(ui, |ui| {
            for key in roles(cfg) {
                let (name, kinds, sends) = role(key);
                // The robot's own place, map and camera may be left out.
                let optional = matches!(key, "pose" | "map" | "camera");
                let now = topic_of(&cfg.topics, key);
                let fit = fitting(real, kinds, sends);
                ui.label(name);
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
                    ui.colored_label(ORANGE, "not on the robot");
                }
                ui.end_row();
            }
        });
    });
    change
}

fn change_topic(options: &Options, key: &str, value: &str) -> anyhow::Result<()> {
    let text = std::fs::read_to_string(&options.robot)?;
    std::fs::write(&options.robot, Topics::change(&text, key, value)?)?;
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
        .find(|o| !o.topic.contains("depth"))
        .copied();
    picked.map(|o| o.topic.as_str())
}

/// The real robot's camera, in a window of its own.
pub fn camera(ui: &mut egui::Ui, session: &Session, window: &mut RealWindow) {
    let topic = &session.cfg.topics.camera;
    let Some(robot) = session.real_robot() else {
        ui.label("Connect a real robot to see its camera.");
        return;
    };
    if topic.is_empty() {
        ui.label("Choose the robot's camera under Topics, in step 3 of Run on the real robot.");
        return;
    }
    let picture = match &robot.picture {
        None => {
            ui.weak(format!("Waiting for pictures on '{topic}'."));
            return;
        }
        Some(Err(problem)) => {
            ui.colored_label(ORANGE, problem);
            return;
        }
        Some(Ok(picture)) => picture,
    };
    let shown = window.camera.as_ref().map(|(_, shown)| shown);
    if shown.is_none_or(|shown| !Arc::ptr_eq(shown, picture)) {
        let size = [picture.width, picture.height];
        let image = egui::ColorImage::from_rgba_unmultiplied(size, &picture.rgba);
        let options = egui::TextureOptions::LINEAR;
        match &mut window.camera {
            Some((texture, shown)) => {
                texture.set(image, options);
                *shown = picture.clone();
            }
            None => {
                let texture = ui.ctx().load_texture("camera", image, options);
                window.camera = Some((texture, picture.clone()));
            }
        }
    }
    if let Some((texture, _)) = &window.camera {
        let width = ui.available_width().max(160.0);
        let tall = picture.height as f32 / picture.width as f32;
        let size = egui::vec2(width, width * tall);
        ui.add(egui::Image::new(texture).fit_to_exact_size(size));
    }
    let (w, h) = (picture.width, picture.height);
    ui.weak(format!("{w} x {h} pixels, from '{topic}'"));
}

/// Whether the robot listens for commands somewhere else, or in another form.
fn wrong_command(cfg: &RobotConfig, real: &RealRobot) -> Option<(&'static str, String, String)> {
    let (key, topic) = match cfg.kind {
        RobotKind::Arm(_) => ("joint_trajectory", &cfg.topics.joint_trajectory),
        _ => ("cmd_vel", &cfg.topics.cmd_vel),
    };
    let kinds: &[&str] = match cfg.kind {
        RobotKind::Arm(_) => &["/JointTrajectory"],
        _ => &["/Twist", "/TwistStamped"],
    };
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

// --------------------------------------------------------------- 4: drive

fn drive(
    ui: &mut egui::Ui,
    this: &mut RealWindow,
    session: &mut Session,
    options: &mut Options,
    ready: bool,
) {
    let driving = session.real_robot().is_some_and(|r| r.driving);
    step(ui, 4, "Let it drive, slowly at first", driving);
    if !session.is_real() {
        ui.weak("After the checks.");
        return;
    }
    let name = scene_name(options);
    ui.checkbox(
        &mut options.real_scene,
        format!("The real place looks like '{name}'"),
    )
    .on_hover_text("The robot then keeps clear of what is in this scene.");
    if !session.is_arm() {
        ui.checkbox(
            &mut options.at_start,
            "The robot stands at the start of the scene, and faces the same way",
        )
        .on_hover_text(
            "Goals then lead to the same places as in the simulation. Without this, positions count from the robot's own origin.",
        );
    }
    let map_file = options.map_file();
    let has_map = !session.is_arm() && map_file.exists();
    if has_map {
        ui.checkbox(
            &mut options.use_map,
            format!("Start from the map saved for '{name}'"),
        )
        .on_hover_text("Positions are then on that map, and the robot knows the walls at once.");
        if options.use_map && session.cfg.lidar().is_some() {
            ui.checkbox(&mut options.find, "Let it find where it stands on the map")
                .on_hover_text("With its laser scanner, from what it sees. Then it does not need to stand at the start.");
        }
    }
    if session.cfg.lidar().is_none() && !options.real_scene {
        ui.colored_label(
            ORANGE,
            "This robot has no laser scanner. It only avoids obstacles that are in the scene.",
        );
    }
    ui.horizontal(|ui| {
        ui.label("Max. speed");
        ui.add(egui::Slider::new(&mut options.real_speed, 5..=100).suffix(" %"));
    });
    ui.checkbox(
        &mut options.real_ok,
        "The area is clear and I can reach the emergency stop",
    );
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
        let use_map = has_map && options.use_map;
        let find = use_map && options.find && session.cfg.lidar().is_some();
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
        return;
    }
    let tries = matches!(
        session.cfg.kind,
        RobotKind::Mobile(_) | RobotKind::Legged(_)
    );
    if tries {
        try_out(ui, this, session);
    }
    ui.horizontal(|ui| {
        let stops = session.mission.len();
        if ui
            .add_enabled(
                stops > 0,
                egui::Button::new(RichText::new("Run the mission").strong()),
            )
            .clicked()
        {
            session.run_mission();
        }
        ui.label(if session.is_arm() {
            "or move the tool with the panel."
        } else {
            "or click on the floor."
        });
    });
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
    let (name, opposite, amount, enough) = match what {
        Try::Forward => (
            "forward",
            "backward",
            format!("{:.0} cm", 100.0 * way.abs()),
            0.02,
        ),
        Try::Back => (
            "backward",
            "forward",
            format!("{:.0} cm", 100.0 * way.abs()),
            0.02,
        ),
        Try::Left => (
            "left",
            "right",
            format!("{:.0}°", way.abs().to_degrees()),
            0.03,
        ),
        Try::Right => (
            "right",
            "left",
            format!("{:.0}°", way.abs().to_degrees()),
            0.03,
        ),
    };
    if way > enough {
        check(ui, Some(true), format!("It measured {amount} {name}."));
    } else if way < -enough {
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
    fn finds_the_right_command_topic() {
        let text = include_str!("../../../robots/amr.toml");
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

    #[test]
    fn offers_the_robots_own_map_and_not_its_costmaps() {
        let text = include_str!("../../../robots/amr.toml");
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
        let text = include_str!("../../../robots/amr.toml");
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
}
