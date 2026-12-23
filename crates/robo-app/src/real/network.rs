//! The network part of the Connect page: which of this computer's network
//! adapters leads to the robot, the robot's IP address and port, a check of
//! the way there, and a search for robots. The network is used only on a
//! thread of its own, and only when asked.

use super::check;
use crate::files::locked;
use crate::text_menu;
use crate::theme::orange;
use bevy_egui::egui;
use egui::RichText;
use robo_link::net::{self, Adapter, Knock, Parts};
use robo_msgs::Connection;
use std::io::ErrorKind;
use std::net::{Ipv4Addr, SocketAddr};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// How long the robot has to answer the check.
const WAIT: Duration = Duration::from_secs(2);
/// How long a search waits for each address.
const KNOCK: Duration = Duration::from_millis(400);
/// How long to listen for drones and for Zenoh's answers.
const LISTEN: Duration = Duration::from_secs(3);
/// An address outside every local network, to find this computer's usual
/// way out. Nothing is sent to it.
const OUTSIDE: Ipv4Addr = Ipv4Addr::new(192, 0, 2, 1);

const ADAPTER_HELP: &str = "Which of this computer's network connections leads to the robot: \
                            the cable, Wi-Fi or USB. Any lets the computer choose.";
const WINDOWS_ADAPTER: &str = "Windows chooses the adapter by the robot's address. The check \
                               below tells which one it uses.";
const IP_HELP: &str = "The robot's address in the network, such as 192.168.1.20. The robot's \
                       screen, app or router shows it.";
const SEARCH_HELP: &str = "The robot's address in the network, such as 192.168.1.20. Leave it \
                           empty to search the local network.";
const PORT_HELP: &str = "Where the robot's side waits. The usual one is filled in.";
const WAIT_HELP: &str = "The drone sends to this computer, which waits on the port.";
const CALL_HELP: &str = "This computer sends to the drone's address and port first.";
const RECENT_HELP: &str = "Addresses this robot was connected to before.";
const FULL_HELP: &str = "The whole address, as the robot file's settings keep it. Type one \
                         here for what the fields above cannot say.";
const BIND_HELP: &str = "The chosen adapter is added, so that the connection goes through it.";
const INEXACT: &str = "The address under Advanced says more than these fields, and is used as \
                       typed. Changing a field replaces it.";
const CHECK_HELP: &str = "Tests the way to the robot, step by step, and tells what to fix. \
                          Nothing moves.";
const FIND_HELP: &str = "Looks for robots in this adapter's network, and lists those that \
                         answer.";
const HEAR_HELP: &str = "Listens on the port for a few seconds, and lists the drones that send.";
const ADMIN: &str = "Needs administrator rights: paste it into a terminal of your own.";
const SEARCH_FAILS: &str = "Searching does not work on WSL, in virtual machines and in Docker, \
                            and on some Wi-Fi networks. Enter the robot's IP address instead, \
                            or use Find robots.";
const MAVLINK_BUSY: &str = "Only one program can wait on a port. Close QGroundControl and other \
                            ground stations, or let them forward MAVLink to another port.";

/// One thing the check found, and what to do about it.
struct Step {
    good: Option<bool>,
    text: String,
    /// What to do, in words. Empty when nothing is to be done.
    fix: String,
    commands: Vec<Line>,
}

/// A command to give for a fix.
struct Line {
    text: String,
    /// It needs administrator rights: it is only copied, never run.
    admin: bool,
}

impl Step {
    fn new(good: Option<bool>, text: impl Into<String>) -> Self {
        Self {
            good,
            text: text.into(),
            fix: String::new(),
            commands: Vec::new(),
        }
    }

    fn fix(mut self, words: impl Into<String>) -> Self {
        self.fix = words.into();
        self
    }

    /// A command that is safe to run from the app.
    fn run(mut self, text: String) -> Self {
        self.commands.push(Line { text, admin: false });
        self
    }

    fn admin(mut self, text: String) -> Self {
        self.commands.push(Line { text, admin: true });
        self
    }
}

/// A robot that answered a search.
struct Found {
    host: String,
    port: Option<u16>,
    how: String,
    /// It can fill in the fields.
    usable: bool,
}

#[derive(Default)]
struct Results {
    steps: Vec<Step>,
    found: Vec<Found>,
    /// A search ended: its list is shown, even when empty.
    searched: bool,
}

/// A check or a search, as it runs on its thread, and what it found.
#[derive(Default)]
struct Progress {
    results: Mutex<Results>,
    stop: AtomicBool,
    done: AtomicBool,
    tried: AtomicUsize,
    total: AtomicUsize,
}

impl Progress {
    fn push(&self, step: Step) {
        locked(&self.results).steps.push(step);
    }

    fn stopped(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }
}

/// What a check or a search needs to know, taken when it starts.
struct Plan {
    connection: Connection,
    parts: Parts,
    /// The address to connect with, with the adapter's.
    address: String,
    /// The chosen adapter. None: any.
    adapter: Option<Adapter>,
    adapters: Vec<Adapter>,
}

impl Plan {
    /// The TCP port to try.
    fn port(&self) -> u16 {
        match self.connection {
            Connection::Ur => net::UR_PORTS[0],
            other => self.parts.port.or(other.port()).unwrap_or_default(),
        }
    }

    fn robot(&self) -> Option<Ipv4Addr> {
        self.parts.host.trim().parse().ok()
    }
}

/// Connections through the Zenoh bridge.
fn zenoh(connection: Connection) -> bool {
    !matches!(
        connection,
        Connection::Mavlink | Connection::Ur | Connection::Json
    )
}

/// The Connect page's choices of network, and what its check found.
#[derive(Default)]
pub(super) struct Network {
    /// This computer's adapters, listed when the page opens, and on Refresh.
    adapters: Option<Vec<Adapter>>,
    /// The adapter to use, by its name. None: any.
    chosen: Option<String>,
    /// The adapter was chosen by hand: the robot's address no longer
    /// chooses it.
    picked: bool,
    parts: Parts,
    /// The fields say the whole address.
    exact: bool,
    /// The connection and address that the fields were read from.
    read_from: Option<(Connection, String)>,
    progress: Option<Arc<Progress>>,
    /// A command to run in the Terminal.
    pub(super) run: Option<String>,
}

impl Network {
    /// A check or search runs.
    pub(super) fn busy(&self) -> bool {
        (self.progress.as_ref()).is_some_and(|p| !p.done.load(Ordering::Relaxed))
    }

    /// Something is kept that `forget` forgets.
    pub(super) fn listed(&self) -> bool {
        self.adapters.is_some() || self.progress.is_some()
    }

    /// Stops what runs, and forgets the adapters and results, so that they
    /// are found again when the page opens again.
    pub(super) fn forget(&mut self) {
        if let Some(progress) = self.progress.take() {
            progress.stop.store(true, Ordering::Relaxed);
        }
        self.adapters = None;
        self.read_from = None;
        self.picked = false;
    }

    fn adapter(&self) -> Option<&Adapter> {
        let name = self.chosen.as_deref()?;
        self.adapters.as_deref()?.iter().find(|a| a.name == name)
    }

    fn robot(&self) -> Option<Ipv4Addr> {
        self.parts.host.trim().parse().ok()
    }

    /// The adapter in the robot's network, if one is.
    fn usual(&self) -> Option<String> {
        let robot = self.robot()?;
        let adapters = self.adapters.as_deref()?;
        let near = adapters.iter().find(|a| a.address_near(robot).is_some());
        near.map(|a| a.name.clone())
    }

    /// Lists the adapters when the page opens, and reads the fields when
    /// the address changed.
    fn update(&mut self, connection: Connection, address: &str) {
        let mut fresh = false;
        if self.adapters.is_none() {
            self.adapters = Some(net::adapters());
            fresh = true;
        }
        let same = (self.read_from.as_ref()).is_some_and(|(c, a)| *c == connection && a == address);
        if !same {
            (self.parts, self.exact) = Parts::read(connection, address);
            self.read_from = Some((connection, address.to_owned()));
            fresh = true;
        }
        let lost = self.chosen.is_some() && self.adapter().is_none();
        if fresh && (!self.picked || lost) {
            self.chosen = self.usual();
        }
    }

    /// The address to connect with: `address`, through the chosen adapter.
    /// Empty: what the fields say, such as MAVLink's usual port.
    pub(super) fn to_use(&self, connection: Connection, address: &str) -> String {
        let address = match address.trim() {
            "" => self.parts.address(connection),
            typed => typed.to_owned(),
        };
        let from = self.adapter().and_then(|a| a.address_for(self.robot()));
        match from {
            Some(from) => net::with_adapter(connection, &address, from),
            None => address,
        }
    }

    /// The rows for the adapter, the robot's IP address, its port and the
    /// recent addresses, in a grid of two columns. True when the address
    /// changed and is to be kept.
    pub(super) fn rows(
        &mut self,
        ui: &mut egui::Ui,
        connection: Connection,
        address: &mut String,
        recent: &[String],
    ) -> bool {
        self.update(connection, address);
        let mut keep = false;
        let mut changed = false;
        ui.label("Network adapter").on_hover_text(ADAPTER_HELP);
        ui.horizontal(|ui| {
            if !net::LISTS_ADAPTERS {
                ui.weak("Chosen by Windows").on_hover_text(WINDOWS_ADAPTER);
                return;
            }
            self.adapter_choice(ui);
            let refresh = ui.small_button("Refresh");
            if refresh.on_hover_text("Lists the adapters again.").clicked() {
                self.adapters = None;
                self.update(connection, address);
            }
        });
        ui.end_row();
        if connection == Connection::Mavlink {
            ui.label("Drone");
            ui.horizontal(|ui| {
                let wait = ui.radio_value(&mut self.parts.call, false, "Wait for it");
                changed |= wait.on_hover_text(WAIT_HELP).changed();
                let call = ui.radio_value(&mut self.parts.call, true, "Call it");
                changed |= call.on_hover_text(CALL_HELP).changed();
            });
            ui.end_row();
            keep |= changed;
        }
        if connection != Connection::Mavlink || self.parts.call {
            let (name, help) = match connection {
                Connection::Mavlink => ("Drone's IP", IP_HELP),
                Connection::Ur | Connection::Json => ("Robot's IP", IP_HELP),
                _ => ("Robot's IP", SEARCH_HELP),
            };
            let hint = match connection {
                Connection::Unitree | Connection::UnitreeG1 | Connection::UnitreeH1 => {
                    "192.168.123.x, or empty to search"
                }
                Connection::Ros2 => "192.168.1.20, or empty to search",
                _ => "192.168.1.20",
            };
            ui.label(name).on_hover_text(help);
            let field = egui::TextEdit::singleline(&mut self.parts.host).hint_text(hint);
            let response = ui.add_sized([260.0, 20.0], field).on_hover_text(help);
            text_menu::menu(&response, true);
            changed |= response.changed();
            keep |= response.lost_focus();
            ui.end_row();
        }
        ui.label("Port").on_hover_text(PORT_HELP);
        match self.parts.port.as_mut() {
            Some(port) if connection != Connection::Ur => {
                let field = egui::DragValue::new(port).range(1..=u16::MAX);
                let response = ui.add(field).on_hover_text(PORT_HELP);
                changed |= response.changed();
                keep |= response.lost_focus() || response.drag_stopped();
            }
            _ => {
                let [rtde, script] = net::UR_PORTS;
                let text = format!("{rtde} and {script}, always");
                let help = "Universal Robots' controllers use these ports.";
                ui.weak(text).on_hover_text(help);
            }
        }
        ui.end_row();
        if changed {
            *address = self.parts.address(connection);
            self.read_from = Some((connection, address.clone()));
            self.exact = true;
            if !self.picked {
                self.chosen = self.usual();
            }
        }
        if !recent.is_empty() {
            ui.label("Recent").on_hover_text(RECENT_HELP);
            let mut chosen = None;
            egui::ComboBox::from_id_salt("recent addresses")
                .selected_text("Choose…")
                .width(260.0)
                .show_ui(ui, |ui| {
                    for one in recent {
                        let on = one.as_str() == address.as_str();
                        if ui.selectable_label(on, one.as_str()).clicked() {
                            chosen = Some(one);
                        }
                    }
                });
            if let Some(one) = chosen {
                address.clone_from(one);
                keep = true;
            }
            ui.end_row();
        }
        keep
    }

    fn adapter_choice(&mut self, ui: &mut egui::Ui) {
        let shown = self.adapter().map_or("Any", |a| a.label.as_str());
        let mut chosen = None;
        egui::ComboBox::from_id_salt("network adapter")
            .selected_text(shown)
            .width(260.0)
            .show_ui(ui, |ui| {
                if ui.selectable_label(self.chosen.is_none(), "Any").clicked() {
                    chosen = Some(None);
                }
                for adapter in self.adapters.iter().flatten() {
                    let on = self.chosen.as_deref() == Some(adapter.name.as_str());
                    if ui.selectable_label(on, adapter.label.as_str()).clicked() {
                        chosen = Some(Some(adapter.name.clone()));
                    }
                }
            });
        if let Some(chosen) = chosen {
            self.chosen = chosen;
            self.picked = true;
        }
    }

    /// The whole address, to see or to type, and what connecting uses. True
    /// when it changed and is to be kept.
    pub(super) fn advanced(
        &mut self,
        ui: &mut egui::Ui,
        connection: Connection,
        address: &mut String,
    ) -> bool {
        if !self.exact {
            ui.colored_label(orange(), INEXACT);
        }
        let mut keep = false;
        egui::CollapsingHeader::new("Advanced")
            .id_salt("advanced address")
            .default_open(!self.exact)
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label("Full address").on_hover_text(FULL_HELP);
                    let field = egui::TextEdit::singleline(address).hint_text(connection.example());
                    let field = ui.add_sized([280.0, 20.0], field);
                    text_menu::menu(&field, true);
                    keep |= field.lost_focus();
                });
                let used = self.to_use(connection, address);
                if used != address.trim() {
                    let text = RichText::new(format!("Connects with {used}")).small();
                    ui.weak(text).on_hover_text(BIND_HELP);
                }
            });
        keep
    }

    /// The buttons that check the connection and find robots, and what they
    /// found. True when a robot found was chosen, which changes the address.
    pub(super) fn tools(
        &mut self,
        ui: &mut egui::Ui,
        connection: Connection,
        address: &mut String,
    ) -> bool {
        let mut start = None;
        ui.horizontal(|ui| match self.progress.as_ref() {
            Some(progress) if !progress.done.load(Ordering::Relaxed) => {
                ui.spinner();
                let tried = progress.tried.load(Ordering::Relaxed);
                let total = progress.total.load(Ordering::Relaxed);
                if total > 0 {
                    ui.label(format!("{tried} of {total} addresses"));
                } else {
                    ui.label("Checking…");
                }
                if ui.button("Stop").clicked() {
                    progress.stop.store(true, Ordering::Relaxed);
                }
            }
            _ => {
                let check = ui.button("Check the connection");
                if check.on_hover_text(CHECK_HELP).clicked() {
                    start = Some(false);
                }
                let (name, help) = if connection == Connection::Mavlink {
                    ("Listen for drones", HEAR_HELP)
                } else {
                    ("Find robots", FIND_HELP)
                };
                if ui.button(name).on_hover_text(help).clicked() {
                    start = Some(true);
                }
            }
        });
        if let Some(find) = start {
            self.start(connection, address, find);
        }
        let Some((host, port)) = self.results(ui) else {
            return false;
        };
        self.parts.host = host;
        self.parts.port = port.or(self.parts.port);
        *address = self.parts.address(connection);
        true
    }

    /// Starts a check, or a search when `find`.
    fn start(&mut self, connection: Connection, address: &str, find: bool) {
        let plan = Plan {
            connection,
            parts: self.parts.clone(),
            address: self.to_use(connection, address),
            adapter: self.adapter().cloned(),
            adapters: self.adapters.clone().unwrap_or_default(),
        };
        let progress = Arc::new(Progress::default());
        let shared = progress.clone();
        std::thread::spawn(move || {
            if find {
                search(&plan, &shared);
            } else {
                check_all(&plan, &shared);
            }
            shared.done.store(true, Ordering::Relaxed);
        });
        if let Some(old) = self.progress.replace(progress) {
            old.stop.store(true, Ordering::Relaxed);
        }
    }

    /// What the check or search found so far. Returns the address and port
    /// of a robot found, when it is chosen.
    fn results(&mut self, ui: &mut egui::Ui) -> Option<(String, Option<u16>)> {
        let progress = self.progress.as_ref()?;
        let results = locked(&progress.results);
        let mut chosen = None;
        for (i, step) in results.steps.iter().enumerate() {
            check(ui, step.good, step.text.as_str());
            if step.fix.is_empty() && step.commands.is_empty() {
                continue;
            }
            ui.indent(("fix", i), |ui| {
                if !step.fix.is_empty() {
                    ui.label(RichText::new(step.fix.as_str()).small());
                }
                for line in &step.commands {
                    ui.horizontal(|ui| {
                        if ui.small_button("Copy").clicked() {
                            ui.ctx().copy_text(line.text.clone());
                        }
                        if !line.admin && crate::terminal::run_button(ui, &line.text) {
                            self.run = Some(line.text.clone());
                        }
                        let shown = RichText::new(line.text.as_str()).small().monospace();
                        let label = ui.add(egui::Label::new(shown).truncate());
                        if line.admin {
                            label.on_hover_text(ADMIN);
                        }
                    });
                }
            });
        }
        if results.searched && !results.found.is_empty() {
            ui.label(RichText::new("Found").strong());
        }
        for found in &results.found {
            ui.horizontal(|ui| {
                if found.usable && ui.small_button("Use").clicked() {
                    chosen = Some((found.host.clone(), found.port));
                }
                ui.label(found.host.as_str());
                ui.weak(found.how.as_str());
            });
        }
        chosen
    }
}

/// The command that shows whether `robot` answers at all.
fn ping(robot: Ipv4Addr) -> String {
    if cfg!(windows) {
        format!("ping -n 3 {robot}")
    } else {
        format!("ping -c 3 {robot}")
    }
}

/// How to give this computer an address in the robot's network, through
/// `adapter` if it is known.
fn address_fix(step: Step, robot: Ipv4Addr, adapter: Option<&str>) -> Step {
    let own = net::suggest(robot);
    let words = format!(
        "Give this computer a fixed address in the robot's network, such as {own} with the \
         mask 255.255.255.0 (/24), in the network settings of the adapter that leads to the \
         robot. Or use the command below, in a terminal with administrator rights."
    );
    if cfg!(windows) {
        let name = adapter.unwrap_or("Ethernet");
        let words = format!("{words} Change {name} to the adapter's name, as ipconfig shows it.");
        let command = format!("netsh interface ipv4 add address \"{name}\" {own} 255.255.255.0");
        step.fix(words).admin(command).run("ipconfig".into())
    } else if cfg!(target_os = "macos") {
        let name = adapter.unwrap_or("en0");
        let words = format!("{words} It lasts until the computer restarts.");
        let command = format!("sudo ifconfig {name} alias {own} 255.255.255.0");
        step.fix(words).admin(command).run("ifconfig".into())
    } else {
        let name = adapter.unwrap_or("eth0");
        let words = format!("{words} It lasts until the computer restarts.");
        let command = format!("sudo ip addr add {own}/24 dev {name}");
        step.fix(words).admin(command).run("ip -4 addr".into())
    }
}

/// Whether this computer has an address in the robot's network.
fn adapter_step(plan: &Plan, robot: Ipv4Addr) -> Step {
    let name = (plan.adapter.as_ref()).or(plan.adapters.first());
    let name = name.map(|a| a.name.as_str());
    if let Some(adapter) = &plan.adapter {
        let label = adapter.label.as_str();
        return match adapter.address_near(robot) {
            Some(own) => {
                let text = format!("{label} has {own}, in the robot's network.");
                Step::new(Some(true), text)
            }
            None => {
                let text = format!("{label} has no address in the robot's network.");
                address_fix(Step::new(Some(false), text), robot, name)
            }
        };
    }
    let near = (plan.adapters.iter()).find_map(|a| Some((a, a.address_near(robot)?)));
    if let Some((adapter, own)) = near {
        let text = format!("{} has {own}, in the robot's network.", adapter.label);
        return Step::new(Some(true), text);
    }
    match net::route_from(robot) {
        Some(own) if net::same_subnet(own, robot, 24) => {
            Step::new(Some(true), format!("This computer reaches it from {own}."))
        }
        Some(own) => {
            let text = format!(
                "This computer has no address in the robot's network: it would go from {own}, \
                 through a router."
            );
            address_fix(Step::new(None, text), robot, name)
        }
        None => {
            let text = "This computer has no way to the robot's address.";
            address_fix(Step::new(Some(false), text), robot, name)
        }
    }
}

/// When the robot does not answer at all.
fn silent(robot: Ipv4Addr, text: String) -> Step {
    let fix = "Is the robot on, and in the same network as this computer: the same cable, \
               switch or Wi-Fi? Some robots answer only once they have started fully. Ping \
               shows whether it answers at all.";
    Step::new(Some(false), text).fix(fix).run(ping(robot))
}

/// What to start when the robot answers, but not on the port.
fn nothing_waits(connection: Connection) -> &'static str {
    match connection {
        Connection::Ur => {
            "Is the robot switched on, and is Remote Control selected on the pendant?"
        }
        Connection::Json => "Start the adapter program on the robot, and check the port it prints.",
        _ => {
            "Start the Zenoh bridge on the robot, with the command above. It waits on the port \
              after -l, such as tcp/0.0.0.0:7447."
        }
    }
}

/// The firewalls, for when it connects but nothing arrives.
fn firewall(robot: Ipv4Addr) -> Step {
    let text = "If it connects but nothing arrives afterwards, look at the firewalls.";
    let step = Step::new(None, text);
    if cfg!(windows) {
        step.fix(
            "In Windows Security, under Firewall & network protection, allow Robo-Sim through \
             the firewall for private networks, and make the robot's network a private one.",
        )
    } else if cfg!(target_os = "macos") {
        let fix = "In System Settings, under Network, Firewall, let Robo-Sim receive connections.";
        step.fix(fix)
    } else {
        let fix = "With ufw, this command lets everything from the robot through.";
        step.fix(fix).admin(format!("sudo ufw allow from {robot}"))
    }
}

/// The steps of the check, one after the other, until one fails.
fn check_all(plan: &Plan, progress: &Progress) {
    if plan.connection == Connection::Mavlink && !plan.parts.call {
        hear(plan, progress, false);
        return;
    }
    let host = plan.parts.host.trim();
    if host.is_empty() {
        if zenoh(plan.connection) {
            let text = "No robot's IP: connecting searches the local network.";
            progress.push(Step::new(None, text));
            scout(plan, progress);
        } else {
            let text = "Enter the robot's IP address first.";
            progress.push(Step::new(Some(false), text));
        }
        return;
    }
    let Some(robot) = net::resolve(host) else {
        let text = format!("This computer does not know the address {host}.");
        let fix = "Check it for typing errors. An IP address looks like 192.168.1.20.";
        progress.push(Step::new(Some(false), text).fix(fix));
        return;
    };
    if robot.is_loopback() {
        let text = "The robot's side runs on this computer.";
        progress.push(Step::new(Some(true), text));
    } else {
        progress.push(adapter_step(plan, robot));
    }
    if plan.connection == Connection::Mavlink {
        let text = "UDP has no connection to test. Connect: the status tells when the drone \
                    answers.";
        progress.push(Step::new(None, text));
        return;
    }
    if progress.stopped() {
        return;
    }
    let port = plan.port();
    match net::knock(SocketAddr::from((robot, port)), WAIT) {
        Knock::Open => {
            let text = format!("The robot answers on port {port}.");
            progress.push(Step::new(Some(true), text));
        }
        Knock::Refused => {
            progress.push(Step::new(Some(true), "The robot answers."));
            let text = format!("Nothing waits on port {port}.");
            let fix = nothing_waits(plan.connection);
            progress.push(Step::new(Some(false), text).fix(fix));
            return;
        }
        Knock::Silent => {
            progress.push(silent(robot, "No answer in 2 seconds.".into()));
            return;
        }
        Knock::Failed(why) => {
            progress.push(silent(robot, format!("It cannot be reached: {why}.")));
            return;
        }
    }
    if progress.stopped() {
        return;
    }
    match plan.connection {
        Connection::Json => {}
        Connection::Ur => match net::ur_dashboard(robot, WAIT) {
            Some(line) if line.contains("Universal Robots") => {
                let text = format!("It is a Universal Robots controller: {line}");
                progress.push(Step::new(Some(true), text));
            }
            _ => {
                let text = format!(
                    "The dashboard on port {} does not answer as a Universal Robots \
                     controller does.",
                    net::UR_DASHBOARD
                );
                progress.push(Step::new(None, text));
            }
        },
        _ => match net::zenoh_answers(&plan.address, WAIT) {
            Ok(()) => progress.push(Step::new(Some(true), "Zenoh answers: the bridge runs.")),
            Err(e) => {
                let text = format!("Port {port} is open, but Zenoh does not answer there.");
                let fix = format!("Is it the port of the Zenoh bridge? It prints it. {e}");
                progress.push(Step::new(Some(false), text).fix(fix));
                return;
            }
        },
    }
    progress.push(firewall(robot));
}

/// Searches for Zenoh bridges on the local network.
fn scout(plan: &Plan, progress: &Progress) {
    let on = plan.adapter.as_ref().and_then(|a| a.address_for(None));
    match net::scout(on, LISTEN, &progress.stop) {
        Ok(found) if !found.is_empty() => {
            let text = format!("Zenoh answers the search at {}.", found.join(", "));
            progress.push(Step::new(Some(true), text));
        }
        Ok(_) => {
            let text = "Nothing answered the search in 3 seconds.";
            progress.push(Step::new(Some(false), text).fix(SEARCH_FAILS));
        }
        Err(e) => {
            let text = format!("The search could not start: {e}");
            progress.push(Step::new(Some(false), text).fix(SEARCH_FAILS));
        }
    }
}

/// Listens for drones on the port, and lists those found when `find`.
fn hear(plan: &Plan, progress: &Progress, find: bool) {
    let port = plan.port();
    let on = SocketAddr::from((Ipv4Addr::UNSPECIFIED, port));
    let own = (plan.adapter.as_ref())
        .and_then(|a| a.address_for(None))
        .or_else(|| net::route_from(OUTSIDE));
    let own = match own {
        Some(ip) => format!("this computer, {ip}"),
        None => "this computer".into(),
    };
    match net::hear_mavlink(on, LISTEN, &progress.stop) {
        Err(e) if e.kind() == ErrorKind::AddrInUse => {
            let text = format!("Another program already waits on UDP port {port}.");
            progress.push(Step::new(Some(false), text).fix(MAVLINK_BUSY));
        }
        Err(e) => {
            let text = format!("This computer cannot wait on UDP port {port}: {e}");
            progress.push(Step::new(Some(false), text));
        }
        Ok(from) if from.is_empty() => {
            let text = format!("No MAVLink arrived on UDP port {port} in 3 seconds.");
            let fix = format!(
                "PX4 must send to {own}, port {port}. A firewall must let UDP port {port} \
                 through."
            );
            let mut step = Step::new(Some(false), text).fix(fix);
            if !cfg!(windows) && !cfg!(target_os = "macos") {
                step = step.admin(format!("sudo ufw allow {port}/udp"));
            }
            progress.push(step);
        }
        Ok(from) => {
            let list: Vec<String> = from.iter().map(SocketAddr::to_string).collect();
            let text = format!("MAVLink arrives from {}.", list.join(", "));
            progress.push(Step::new(Some(true), text));
            if find {
                let mut results = locked(&progress.results);
                for sender in from {
                    results.found.push(Found {
                        host: sender.ip().to_string(),
                        port: Some(sender.port()),
                        how: "sends MAVLink".into(),
                        usable: false,
                    });
                }
            }
        }
    }
    locked(&progress.results).searched = find;
}

/// Searches the adapter's network for robots that answer on their port,
/// and asks Zenoh bridges to answer too.
fn search(plan: &Plan, progress: &Progress) {
    if plan.connection == Connection::Mavlink {
        hear(plan, progress, true);
        return;
    }
    let robot = plan.robot();
    let base = plan.adapter.as_ref().and_then(|a| a.address_for(robot));
    let Some(base) = base.or_else(|| net::route_from(robot.unwrap_or(OUTSIDE))) else {
        let fix = "Connect the cable or the Wi-Fi, then press Refresh.";
        let text = "This computer is in no network.";
        progress.push(Step::new(Some(false), text).fix(fix));
        return;
    };
    let hosts = net::neighbours(base);
    progress.total.store(hosts.len(), Ordering::Relaxed);
    let port = plan.port();
    let on = plan.adapter.as_ref().map(|_| base);
    let (open, scouted) = std::thread::scope(|s| {
        let wanted = zenoh(plan.connection);
        let scout = wanted.then(|| {
            let stop = &progress.stop;
            s.spawn(move || net::scout(on, LISTEN, stop))
        });
        let open = net::sweep(&hosts, port, KNOCK, &progress.stop, &progress.tried);
        let scouted = scout
            .and_then(|t| t.join().ok())
            .and_then(Result::ok)
            .unwrap_or_default();
        (open, scouted)
    });
    let mut results = locked(&progress.results);
    results.searched = true;
    let usual = plan.connection.port();
    for ip in open {
        results.found.push(Found {
            host: ip.to_string(),
            port: usual.map(|_| port),
            how: format!("answers on port {port}"),
            usable: true,
        });
    }
    for locator in scouted {
        let (parts, exact) = Parts::read(Connection::Ros2, &locator);
        let ip = parts.host.parse::<Ipv4Addr>();
        if !exact || !locator.starts_with("tcp/") || ip.is_err() {
            continue;
        }
        let mut all = results.found.iter_mut();
        match all.find(|f| f.host == parts.host && f.port == parts.port) {
            Some(found) => found.how = "Zenoh answers".into(),
            None => results.found.push(Found {
                host: parts.host,
                port: parts.port,
                how: "Zenoh answers".into(),
                usable: true,
            }),
        }
    }
    if results.found.is_empty() {
        let text = format!("Nothing answered on port {port} in the network of {base}.");
        let fix = "Is the robot on, and in this network? Choose another adapter, or check the \
                   connection with the robot's IP.";
        results.steps.push(Step::new(Some(false), text).fix(fix));
    }
}
