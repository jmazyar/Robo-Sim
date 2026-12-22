//! The window that leads to the real robot, page by page: to see what it
//! senses, or to take a mission from the simulation to it.

use crate::panel::{Files, MENU_HEIGHT, PANEL_WIDTH, STATUS_HEIGHT, blue, green, orange, red};
use crate::session::{RealRobot, Session};
use crate::{Options, restart};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::{Color32, RichText};
use robo_brain::GridMap;
use robo_link::{Address, Offer, Picture, SlamOrder};
use robo_msgs::{
    Connection, Driving, LaserScan, Mapping, Motion, Position, RobotConfig, RobotKind, Slam,
    Topics, Twist,
};
use robo_sim::suite::{Expect, Pass, Report, Suite, Vary};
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

/// What the window leads to.
#[derive(Clone, Copy, PartialEq)]
pub enum Purpose {
    /// Connect, and see what the robot senses.
    Watch,
    /// Test the mission, connect, and let the robot do it.
    Drive,
}

#[derive(Resource)]
pub struct RealWindow {
    pub open: bool,
    purpose: Purpose,
    /// The page that the window shows, from 0.
    page: usize,
    testing: Option<Testing>,
    tested: Option<(Suite, anyhow::Result<Report>)>,
    /// The movement, and where it began: x, y and heading.
    tried: Option<(Try, [f64; 3])>,
    /// The last try and how far it went: metres or rad in the direction asked.
    result: Option<(Try, f64)>,
    /// The camera's picture as the window shows it.
    camera: Option<(egui::TextureHandle, Arc<Picture>)>,
    /// The sensors window is to be opened.
    pub show_sensors: bool,
    /// MoveIt's planning group, as it is being typed.
    group: Option<String>,
    /// The name to save the robot's map under, on the robot.
    map_name: String,
    /// Tests move the loose things in the scene.
    shift: bool,
    /// Tests pick the robot up once and put it down elsewhere.
    carry: bool,
}

impl RealWindow {
    pub fn new(open: bool) -> Self {
        Self {
            open,
            purpose: Purpose::Drive,
            page: 0,
            testing: None,
            tested: None,
            tried: None,
            result: None,
            camera: None,
            show_sensors: false,
            group: None,
            map_name: "map".into(),
            shift: false,
            carry: false,
        }
    }

    pub fn busy(&self) -> bool {
        self.testing.is_some()
    }

    /// Opens the window at its Connect page, to see what the robot senses.
    pub fn connect_to(&mut self) {
        self.show(Purpose::Watch);
        self.page = 1;
    }

    /// Opens the window, at the first page if it led somewhere else before.
    pub fn show(&mut self, purpose: Purpose) {
        if self.purpose != purpose {
            self.page = 0;
        }
        self.purpose = purpose;
        self.open = true;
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
                people: !arm,
                shift: if self.shift && !arm { 0.5 } else { 0.0 },
                carry: if self.carry && !arm { 2.0 } else { 0.0 },
                ..Vary::default()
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
                    ..Faults::default()
                }
            },
            pass: Pass {
                max_time: 120.0 + 180.0 * session.mission.len() as f64,
                ..Pass::default()
            },
            // It keeps out of where it must not go.
            expect: (session.zones.iter())
                .filter(|z| z.keep_out && !arm)
                .map(|z| Expect {
                    thing: "robot".into(),
                    ends_in: None,
                    never_in: Some(z.name.clone()),
                })
                .collect(),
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
            ("✔".to_owned(), green())
        } else {
            (number.to_string(), blue())
        };
        ui.label(RichText::new(mark).strong().size(16.0).color(color));
        ui.label(RichText::new(title).strong().size(16.0));
    });
}

/// One thing to check, with its result.
fn check(ui: &mut egui::Ui, good: Option<bool>, text: impl Into<String>) {
    let (mark, color) = match good {
        Some(true) => ("✔", green()),
        Some(false) => ("✖", red()),
        None => ("…", orange()),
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
    let real = session.real_robot();
    let live = real.is_some_and(|r| r.silence.is_some_and(|s| s < 1.0));
    let driving = real.is_some_and(|r| r.driving);
    let passed = matches!(&this.tested, Some((_, Ok(r))) if r.passed);
    let (title, pages) = match this.purpose {
        Purpose::Watch => (
            "Connect to a real robot",
            ["The robot", "Connect", "Check", "What it senses"],
        ),
        Purpose::Drive => (
            "From the simulation to the real robot",
            ["Test", "Connect", "Check", "Drive"],
        ),
    };
    let first = match this.purpose {
        Purpose::Watch => session.is_real(),
        Purpose::Drive => passed,
    };
    let last = match this.purpose {
        Purpose::Watch => live,
        Purpose::Drive => driving,
    };
    let done = [first, session.is_real(), ready(&session), last];
    let mut open = true;
    egui::Window::new(title)
        .id(egui::Id::new("real robot"))
        .open(&mut open)
        .resizable(false)
        .default_pos([PANEL_WIDTH + 20.0, MENU_HEIGHT + 60.0])
        .default_width(430.0)
        .show(ctx, |ui| {
            ui.set_width(430.0);
            // Every page, with a tick when it is done. A click goes there.
            ui.horizontal_wrapped(|ui| {
                for (i, name) in pages.iter().enumerate() {
                    let mut text = RichText::new(format!("{} {name}", i + 1));
                    if done[i] {
                        text = RichText::new(format!("✔ {} {name}", i + 1)).color(green());
                    }
                    if ui.selectable_label(this.page == i, text).clicked() {
                        this.page = i;
                    }
                }
            });
            ui.separator();
            let room = ctx.viewport_rect().height() - 160.0 - MENU_HEIGHT - STATUS_HEIGHT;
            egui::ScrollArea::vertical()
                .max_height(room)
                .show(ui, |ui| match (this.purpose, this.page) {
                    (Purpose::Watch, 0) => choose_robot(ui, &mut session, &mut options, &files),
                    (Purpose::Drive, 0) => rehearse(ui, &mut this, &mut session, &mut options),
                    (_, 1) => connect(ui, &mut this, &mut session, &mut options, &mut files),
                    (_, 2) => inspect(ui, &mut session, &mut options, &mut files),
                    (Purpose::Watch, _) => readings(ui, &session, &mut this),
                    (Purpose::Drive, _) => {
                        let ready = ready(&session);
                        drive(ui, &mut this, &mut session, &mut options, ready);
                    }
                });
            ui.separator();
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(this.page > 0, egui::Button::new("Back"))
                    .clicked()
                {
                    this.page -= 1;
                }
                if let Some(next) = pages.get(this.page + 1)
                    && ui.button(format!("Next: {next}")).clicked()
                {
                    this.page += 1;
                }
                if this.purpose == Purpose::Watch
                    && this.page + 1 == pages.len()
                    && ui.button("Give it a mission…").clicked()
                {
                    this.show(Purpose::Drive);
                }
            });
        });
    this.open = open;
    Ok(())
}

// ------------------------------------------------------- 1: choose the robot

fn choose_robot(ui: &mut egui::Ui, session: &mut Session, options: &mut Options, files: &Files) {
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
    let more = "Not in the list? File > Get robots… has many more, and Robot > Read from a real robot… makes one from what a ROS 2 robot tells about itself.";
    ui.weak(more);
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
            "Ctrl+click on the floor, Cmd+click on a Mac. With Shift too, it adds more stops."
        });
    } else {
        let places = if stops == 1 { "stop" } else { "stops" };
        ui.label(format!(
            "The mission has {stops} {places}. The test repeats it with other starts and with sensors as bad as real ones."
        ));
    }
    if !session.is_arm() {
        ui.add_enabled_ui(this.testing.is_none(), |ui| {
            ui.checkbox(&mut this.shift, "Move loose things a little")
                .on_hover_text("Things with a mass, up to half a metre, in every run.");
            ui.checkbox(&mut this.carry, "Carry the robot elsewhere once")
                .on_hover_text(
                    "Up to 2 m away and turned, early in every run. Its odometry does not \
                     notice, so the robot is lost and has to find itself again.",
                );
        });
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
    "Connect a computer to the robot's network, with the cable or by Wi-Fi.",
    "On that computer, start the Zenoh bridge with this command. Unitree's robots use ROS 2 Foxy or Humble messages, and ROS_DOMAIN_ID 0.",
    "Enter that computer's address below.",
];

const MAVLINK_STEPS: &[&str] = &[
    "Let PX4 send MAVLink to this computer, by the telemetry radio or the network.",
    "Enter where to wait for it, such as udpin:0.0.0.0:14540. With udpout:192.168.1.20:14540, the app calls the drone instead.",
    "Keep the remote control at hand: the pilot always wins.",
];

const UR_STEPS: &[&str] = &[
    "Switch the robot on and release the brakes.",
    "On the pendant, select Remote Control.",
    "Enter the address that the pendant shows under Settings > System > Network.",
];

const JSON_STEPS: &[&str] = &[
    "Start the adapter program for your robot. The guide links to an example, which shows the messages.",
    "Enter the address and port where it waits, such as 192.168.1.20:9000.",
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
fn troubleshoot(ui: &mut egui::Ui, connection: Connection, real: &RealRobot) {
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

const NAMESPACE_HELP: &str = "Leave empty unless the robot's topics start with a name, like \
                              /robot1/odom: then robot1.";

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
    prepare(ui, connection);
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
            ui.label("Namespace").on_hover_text(NAMESPACE_HELP);
            let field = egui::TextEdit::singleline(&mut settings.namespace).hint_text("none");
            let response = ui.add_sized([300.0, 20.0], field);
            changed |= response.on_hover_text(NAMESPACE_HELP).lost_focus();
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
    if cfg.imu().is_some() {
        all.push(need(3, "IMU", 10.0, "imu", &t.imu, "Imu"));
    }
    all
}

/// Whether everything that the brain needs arrives often enough.
fn ready(session: &Session) -> bool {
    let Some(real) = session.real_robot() else {
        return false;
    };
    let needs = needs(&session.cfg, real.rates);
    real.silence.is_some_and(|s| s < 1.0) && needs.iter().all(|n| n.rate >= n.enough)
}

/// Looks at what the robot sends.
fn inspect(ui: &mut egui::Ui, session: &mut Session, options: &mut Options, files: &mut Files) {
    let real = session.real_robot().cloned();
    let Some(real) = real else {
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
            ui.colored_label(orange(), text);
            if ui.small_button("Use it").clicked() {
                change.push((key, value));
            }
        });
    }
    for (key, what, topic) in new_sensors(&session.cfg, &real) {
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
    if let Some(text) = laser_moved(session) {
        ui.colored_label(orange(), text);
    }
    if let Some(status) = &real.status {
        ui.colored_label(orange(), status);
    }
    if ready {
        ui.weak(if session.is_arm() {
            "The arm on the screen must stand exactly like the real one."
        } else {
            "The red laser points must match what is really around the robot: walls in front must be in front."
        });
    } else if real.silence.is_none() {
        troubleshoot(ui, session.cfg.connection, &real);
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
    if cfg.imu().is_some() {
        all.push("imu");
    }
    all.extend(["camera", "depth", "cloud", "thermal", "audio", "speech"]);
    let ranges = cfg.ranges().len().min(RANGE_KEYS.len());
    all.extend(&RANGE_KEYS[..ranges]);
    if !matches!(cfg.kind, RobotKind::Arm(_)) {
        all.extend(["costmap", "local_costmap", "plan"]);
    }
    all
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

/// Every topic that the app uses, to choose from the robot's own. Returns
/// the settings to change.
fn topics(ui: &mut egui::Ui, cfg: &RobotConfig, real: &RealRobot) -> Vec<(&'static str, String)> {
    let mut change = Vec::new();
    egui::CollapsingHeader::new("Topics").show(ui, |ui| {
        egui::Grid::new("topics").num_columns(3).show(ui, |ui| {
            for key in roles(cfg) {
                let (name, kinds, sends) = role(key);
                let optional = OPTIONAL.contains(&key) || range_index(key).is_some();
                let now = topic_of(&cfg.topics, key);
                let fit = fitting(real, kinds, sends);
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
        voice(ui);
    });
    change
}

fn change_topic(options: &Options, key: &str, value: &str) -> anyhow::Result<()> {
    let text = std::fs::read_to_string(&options.robot)?;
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
    std::fs::write(&options.robot, text)?;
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
    if cfg.topics.depth.is_empty()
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

// -------------------------------------------------- 4: what the robot senses

/// What the robot senses now: numbers, the laser seen from above, and the camera.
const SENT_NOT_HEARD: &str = "The robot sends it, but nothing arrived. Is it another message type?";
const NOT_SENT: &str = "The robot does not send it, as far as its bridge tells.";

/// The topics that the app listens to: how often they arrive, how fresh the
/// last one is, and what is wrong when none came.
fn traffic(ui: &mut egui::Ui, real: &RealRobot) {
    egui::Grid::new("traffic").striped(true).show(ui, |ui| {
        for heading in ["Topic", "A second", "Last", ""] {
            ui.label(RichText::new(heading).strong());
        }
        ui.end_row();
        for t in &real.traffic {
            let sent = (real.offers.iter()).any(|o| o.topic == t.topic && !o.listens);
            ui.label(t.topic.as_str());
            ui.label(format!("{:.0}", t.rate));
            let (text, color) = match t.age {
                Some(age) if age < 2.0 => (format!("{age:.1} s ago"), green()),
                Some(age) => (format!("{age:.0} s ago"), orange()),
                None => ("never".to_owned(), orange()),
            };
            ui.colored_label(color, text);
            ui.weak(match (t.age, sent) {
                (Some(_), _) => "",
                (None, true) => SENT_NOT_HEARD,
                (None, false) => NOT_SENT,
            });
            ui.end_row();
        }
    });
}

fn readings(ui: &mut egui::Ui, session: &Session, this: &mut RealWindow) {
    let Some(real) = session.real_robot() else {
        step(ui, 4, "See what the robot senses", false);
        ui.weak("After connecting.");
        return;
    };
    let live = real.silence.is_some_and(|s| s < 1.0);
    step(ui, 4, "See what the robot senses", live);
    match real.silence {
        None => check(ui, None, "Nothing heard yet."),
        Some(s) if s < 1.0 => check(ui, Some(true), "Receiving data."),
        Some(s) => check(ui, Some(false), format!("Nothing heard for {s:.0} s.")),
    }
    egui::Grid::new("readings").show(ui, |ui| {
        if let Some(odom) = &session.odom {
            let [x, y, _] = odom.pose.position;
            let heading = odom.pose.yaw().to_degrees();
            ui.label("Position");
            ui.label(format!("x {x:.2} m, y {y:.2} m, facing {heading:.0}°"));
            ui.end_row();
            let [ahead, aside, _] = odom.twist.linear;
            let speed = ahead.hypot(aside);
            let turning = odom.twist.angular[2].to_degrees();
            ui.label("Speed");
            ui.label(format!("{speed:.2} m/s, turning {turning:.0}°/s"));
            ui.end_row();
        }
        if let Some(imu) = &session.imu {
            let turning = imu.angular_velocity[2].to_degrees();
            let [x, y, up] = imu.linear_acceleration;
            let level = x.hypot(y);
            ui.label("IMU");
            ui.label(format!(
                "turning {turning:.0}°/s, accelerating {level:.2} m/s², {up:.1} m/s² up"
            ));
            ui.end_row();
        }
        if let Some(scan) = &session.scan {
            let rays = scan.ranges.len();
            let nearest = (scan.ranges.iter())
                .filter(|r| r.is_finite())
                .fold(f32::INFINITY, |a, &r| a.min(r));
            let text = if nearest.is_finite() {
                format!("{rays} rays, the nearest hit {nearest:.2} m away")
            } else {
                format!("{rays} rays, nothing in range")
            };
            ui.label("Laser");
            ui.label(text);
            ui.end_row();
        }
        if let Some(used) = real.robot_map {
            ui.label("Its map");
            ui.label(if used {
                "In use"
            } else {
                "Arrived. Waiting to hear where the robot is on it."
            });
            ui.end_row();
        }
        let [position, laser, joints, imu] = real.rates;
        let imu = match session.cfg.imu() {
            Some(_) => format!(", {imu:.0} IMU readings"),
            None => String::new(),
        };
        let text = format!(
            "{position:.0} positions, {laser:.0} laser scans{imu} and {joints:.0} joint readings a second"
        );
        ui.label("Messages");
        ui.label(text);
        ui.end_row();
    });
    if !real.traffic.is_empty() {
        let title = format!("Topics ({})", real.traffic.len());
        egui::CollapsingHeader::new(title)
            .default_open(true)
            .show(ui, |ui| traffic(ui, real));
    }
    if let Some(scan) = &session.scan {
        laser_view(ui, scan);
    }
    if !session.joints.is_empty() {
        let title = format!("Joint angles ({})", session.joints.len());
        egui::CollapsingHeader::new(title).show(ui, |ui| {
            egui::Grid::new("joints").show(ui, |ui| {
                for (name, angle) in &session.joints {
                    ui.label(name.as_str());
                    ui.label(format!("{:.1}°", angle.to_degrees()));
                    ui.end_row();
                }
            });
        });
    }
    if !session.cfg.topics.camera.is_empty() {
        ui.label(RichText::new("Camera").strong());
        camera(ui, session, this);
    }
    if let Some(frames) = &real.frames {
        let odom = session.odom.as_ref();
        let base = frames.base(odom.map_or("", |o| o.child_frame_id.as_str()));
        let below = frames.below(base);
        let title = format!("Frames from tf ({})", below.len());
        egui::CollapsingHeader::new(title).show(ui, |ui| {
            ui.weak(format!(
                "From {base}, in metres. View > Frames (tf) shows them."
            ));
            egui::Grid::new("frames").show(ui, |ui| {
                for (name, parent, place) in &below {
                    let t = place.translation.vector;
                    ui.label(*name);
                    ui.label(format!("x {:.2}, y {:.2}, z {:.2}", t.x, t.y, t.z));
                    ui.weak(format!("in {parent}"));
                    ui.end_row();
                }
            });
        });
    }
    ui.horizontal_wrapped(|ui| {
        ui.label("The camera, the depth camera and 3D points have a window of their own.");
        if ui.button("Sensors…").clicked() {
            this.show_sensors = true;
        }
    });
}

/// The laser's hits seen from above, with the robot in the middle facing up.
fn laser_view(ui: &mut egui::Ui, scan: &LaserScan) {
    let side = ui.available_width().min(260.0);
    let (rect, _) = ui.allocate_exact_size(egui::vec2(side, side), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, egui::CornerRadius::same(4), Color32::from_gray(20));
    let hits: Vec<(f32, f32)> = (scan.ranges.iter().enumerate())
        .filter(|(_, r)| r.is_finite() && **r >= scan.range_min)
        .map(|(i, r)| (scan.angle_min + i as f32 * scan.angle_increment, *r))
        .collect();
    let reach = hits.iter().map(|h| h.1).fold(1.0, f32::max);
    let scale = side / 2.0 / reach;
    let centre = rect.center();
    for (angle, range) in hits {
        // Ahead is up on the screen, and left is left.
        let offset = egui::vec2(-angle.sin(), -angle.cos()) * range * scale;
        painter.circle_filled(centre + offset, 1.5, red());
    }
    painter.circle_filled(centre, 4.0, green());
    ui.weak(format!("Up is ahead. The edge is {reach:.1} m away."));
}

/// The real robot's camera, in a window of its own.
pub fn camera(ui: &mut egui::Ui, session: &Session, window: &mut RealWindow) {
    let topic = &session.cfg.topics.camera;
    let Some(robot) = session.real_robot() else {
        ui.label("Connect a real robot to see its camera.");
        return;
    };
    if topic.is_empty() {
        ui.label("Choose the robot's camera under Topics, on the Check page of Connect.");
        return;
    }
    let picture = match &robot.picture {
        None => {
            ui.weak(format!("Waiting for pictures on '{topic}'."));
            return;
        }
        Some(Err(problem)) => {
            ui.colored_label(orange(), problem);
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
    if session.is_arm() {
        who_moves_the_arm(ui, this, session, options);
    } else {
        who_does_what(ui, this, session, options, &name, has_map);
    }
    let use_map = has_map && options.use_map && session.cfg.mapping() == Mapping::App;
    let can_find = session.cfg.lidar().is_some() && session.cfg.position() == Position::App;
    if use_map && can_find {
        ui.checkbox(&mut options.find, "Let it find where it stands on the map")
            .on_hover_text("With its laser scanner, from what it sees. Then it does not need to stand at the start.");
    }
    if session.cfg.lidar().is_none() && !options.real_scene {
        ui.colored_label(
            orange(),
            "This robot has no laser scanner. It only avoids obstacles that are in the scene.",
        );
    }
    ui.horizontal(|ui| {
        let help = "Of the speeds in the robot file. Start low with a real robot.";
        ui.label("Max. speed").on_hover_text(help);
        let speed = &mut options.real_speed;
        let slider = ui.add(egui::Slider::new(speed, 5..=100).suffix(" %"));
        slider.on_hover_text(help);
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
        let find = use_map && options.find && can_find;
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
            "or Ctrl+click on the floor."
        });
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
    options: &mut Options,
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
            ui.add(field.desired_width(120.0).hint_text("name"));
        }
        let can = !named || !this.map_name.trim().is_empty();
        let save = ui.add_enabled(can, egui::Button::new("Save on the robot"));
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
/// robot file, under `[roles]`, and the group under `[type.arm]`.
fn who_moves_the_arm(
    ui: &mut egui::Ui,
    this: &mut RealWindow,
    session: &mut Session,
    options: &mut Options,
) {
    let RobotKind::Arm(arm) = &session.cfg.kind else {
        return;
    };
    let now = session.cfg.motion();
    let ros = session.cfg.connection == Connection::Ros2;
    let not_ros = (!ros).then_some(NOT_ROS);
    let mut change = None;
    ui.label(RichText::new("Who does what").strong());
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
            if field.lost_focus() && group.trim() != arm.moveit_group {
                change = Some(("type.arm", "moveit_group", group.trim().to_owned()));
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

/// Writes `values` into `table` of the robot file, which is then read again.
fn change_robot_file(
    session: &mut Session,
    options: &mut Options,
    table: &str,
    values: &[(&str, &str)],
) {
    let changed = values.iter().try_for_each(|(key, value)| {
        let text = std::fs::read_to_string(&options.robot)?;
        let text = RobotConfig::change(&text, table, key, &format!("{value:?}"))?;
        std::fs::write(&options.robot, text)?;
        anyhow::Ok(())
    });
    match changed {
        Ok(()) => listen(session, options),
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

    #[test]
    fn offers_cameras_and_3d_points() {
        let text = include_str!("../../../robots/amr.toml");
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
}
