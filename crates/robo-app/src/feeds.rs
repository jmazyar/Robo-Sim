//! Robots that only send, connected as a real robot is: a lidar carried by
//! hand, to map a room without a robot, and a recording of a robot played
//! back. Python helpers read them: `python/helpers/lidar.py` and `bag.py`.

use crate::browse::{self, Browser};
use crate::helper::{self, Helper};
use crate::panel::{Files, MENU_HEIGHT, PANEL_WIDTH};
use crate::session::Session;
use crate::theme::{green, orange};
use crate::{Options, Show, restart};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::RichText;
use robo_brain::GridMap;
use robo_link::{Feed, FeedControl, FeedKind, Source};
use serde_json::{Value, json};
use std::path::{Path, PathBuf};

/// Which window to open.
#[derive(Clone, Copy, PartialEq)]
pub enum Which {
    Lidar,
    Replay,
}

/// Where `open` keeps what it was asked for, until the windows are drawn.
const ASKED: &str = "open a feed window";

const LIDAR_TITLE: &str = "Map with a lidar in your hand";
const REPLAY_TITLE: &str = "Replay a recording";

/// The robot file of a lidar in the hand, at waist height.
const HAND: &str = r#"# A 2D lidar carried by hand, to map a room without a robot.
name = "Lidar in your hand"
connection = "json"

[type.mobile]
drive = "differential"
size = [0.20, 0.20, 0.10]
mass = 1.0
wheel_radius = 0.03
track = 0.16
max_speed = 0.5
max_accel = 0.5
max_turn = 1.0
lidar = { position = [0.0, 0.0, 1.0], rays = 720, min_range = 0.15, range = 12.0, noise = 0.01 }
"#;

/// The lidars that the helper knows, as it names them, and for people.
const MODELS: [(&str, &str); 7] = [
    ("auto", "Find out by itself"),
    ("a1", "RPLIDAR A1"),
    ("a2", "RPLIDAR A2"),
    ("a3", "RPLIDAR A3"),
    ("c1", "RPLIDAR C1"),
    ("s1", "RPLIDAR S1"),
    ("s2", "RPLIDAR S2"),
];

/// The name of the scene made from a lidar's map.
const ROOM: &str = "Mapped room";
const MAKE: &str = "Make a practice scene from this map";
/// What the file browser for recordings shows.
const BAG_FILES: [&str; 3] = ["yaml", "mcap", "db3"];
const SPEEDS: [f64; 4] = [0.5, 1.0, 2.0, 4.0];

const LIDAR_INTRO: &str = "Plug a 2D lidar into this computer by USB, such as an RPLIDAR A1, A2, \
                           A3, C1, S1 or S2. Carry it slowly through the room, and the app draws \
                           the map. Then make a practice scene from it. No robot is needed.";
const LIDAR_SCENE: &str = "The app opens the empty scene for it. The map begins where the lidar \
                           is when you press Start.";
const ADVICE: [&str; 4] = [
    "Hold it still for a moment first, so that the map can begin.",
    "Hold it level, at waist height, and keep your body behind it.",
    "Walk slowly, and turn slowly.",
    "Come back to where you started now and then, so that the map closes up.",
];
const PORT_HELP: &str = "Where the lidar is plugged in, such as /dev/ttyUSB0 on Linux, \
                         /dev/cu.usbserial… on a Mac or COM3 on Windows.";
const MODEL_HELP: &str = "Each model talks at its own speed. Find out by itself tries them all.";
const NO_PORTS: &str = "No serial ports were found. Is the lidar plugged in? On Windows, it may \
                        need the CP210x driver from Silicon Labs.";
const SAVE_HINT: &str = "Saves the map in the maps folder of the data folder";
const MAKE_HINT: &str = "Stops the lidar, and makes a scene with every wall of the map, to try \
                         missions in this room";
const SAVE_FIRST: &str = "Save the map first.";
const INSTALLING: &str = "Wait: Python packages are being installed.";
const LOOKING: &str = "It is looking for them now.";
const NO_MAP: &str = "No map is drawn yet.";
const ENDED: &str = "The recording came to its end.";
const REPLAY_INTRO: &str = "Plays a ROS 2 recording, a bag, as if its robot were connected now: \
                            the map, the Sensors window, the graphs and finding itself on a map \
                            all work on it. Nothing is sent to any robot.";
const BAG_HELP: &str = "A bag is a folder with metadata.yaml and .mcap or .db3 files. Choose the \
                        folder's metadata.yaml or one of its files.";
const ROBOT_HELP: &str = "Its robot file tells where the lidar sits on the robot: choose the \
                          robot that was recorded in Robots > Choose a robot first.";
const IN_SCENE: &str = "Otherwise it plays on the empty floor, where nothing is in the way of \
                        what the robot saw.";

/// Opens one of the windows, and brings it to the front.
pub fn open(ctx: &egui::Context, which: Which) {
    ctx.data_mut(|d| d.insert_temp(egui::Id::new(ASKED), which));
}

/// A serial port, as the helper lists it.
struct Port {
    device: String,
    about: String,
    /// It has the chip of a lidar's USB adapter.
    likely: bool,
}

/// What the windows remember, and the feed that runs.
#[derive(Resource, Default)]
pub struct Feeds {
    lidar: bool,
    replay: bool,
    ports: Vec<Port>,
    /// The helper that lists the ports, while it does.
    listing: Option<Helper>,
    /// The ports were listed once since the window opened.
    listed: bool,
    port: String,
    /// In `MODELS`.
    model: usize,
    /// The feed that is connected now, and its sort.
    running: Option<(FeedKind, FeedControl)>,
    /// The lidar's map was saved since it started.
    saved: bool,
    bag: Option<PathBuf>,
    browser: Option<Browser>,
    looped: bool,
    /// Play in the scene that is open, instead of the empty one.
    in_scene: bool,
    /// The folder that the browser showed last, and whether it is a bag.
    folder: Option<(PathBuf, bool)>,
    /// The file that was selected in the browser last.
    selected: Option<PathBuf>,
    error: Option<String>,
}

/// A helper as the feed's source.
struct Run(Helper);

impl Source for Run {
    fn take(&mut self) -> Vec<(Value, Vec<u8>)> {
        let messages = self.0.take();
        messages.into_iter().map(|m| (m.head, m.data)).collect()
    }

    fn problem(&self) -> Option<String> {
        self.0.problem()
    }

    fn tell(&mut self, order: &Value) {
        self.0.send(order);
    }
}

impl Feeds {
    /// The feed of this sort, while it is connected.
    fn running(&self, kind: FeedKind) -> Option<&FeedControl> {
        let (k, control) = self.running.as_ref()?;
        (*k == kind && control.alive()).then_some(control)
    }

    /// Lists the serial ports, in the background.
    fn list_ports(&mut self, data: &Path) {
        let args = ["--list".to_owned()];
        match Helper::start("lidar", &args, data) {
            Ok(helper) => self.listing = Some(helper),
            Err(e) => self.error = Some(format!("{e:#}")),
        }
        self.listed = true;
    }

    /// Takes the ports that the helper listed, once it did.
    fn collect_ports(&mut self) {
        let Some(listing) = &mut self.listing else {
            return;
        };
        let messages = listing.take();
        let mut done = listing.ended();
        for message in messages {
            if message.head["kind"] != "ports" {
                continue;
            }
            done = true;
            let empty = Vec::new();
            let ports = message.head["ports"].as_array().unwrap_or(&empty);
            self.ports = ports.iter().filter_map(port).collect();
            if self.port.is_empty()
                && let Some(first) = self.ports.first()
            {
                self.port.clone_from(&first.device);
            }
        }
        if done {
            if self.ports.is_empty() {
                self.error = listing.problem();
            }
            self.listing = None;
        }
    }

    /// Starts the lidar, and connects to it in the empty scene.
    fn start_lidar(
        &mut self,
        session: &mut Session,
        options: &mut Options,
        files: &Files,
    ) -> anyhow::Result<()> {
        anyhow::ensure!(
            options.edited.is_none(),
            "save or discard the scene's changes in the scene editor first"
        );
        let library = &files.0;
        let data = library.folder();
        let empty = (library.scenes.iter())
            .find(|f| crate::library::id(f) == "empty")
            .ok_or_else(|| anyhow::anyhow!("the empty scene is missing: File > Reload files"))?;
        let robot = data.join("helpers").join("hand_lidar.toml");
        std::fs::create_dir_all(data.join("helpers"))?;
        crate::files::write_atomic(&robot, HAND)?;
        let model = MODELS[self.model].0;
        let args = [
            "--port".to_owned(),
            self.port.trim().to_owned(),
            "--model".to_owned(),
            model.to_owned(),
        ];
        let helper = Helper::start("lidar", &args, data)?;
        let before = std::mem::replace(&mut options.scene, empty.clone());
        match connect(FeedKind::Carried, helper, &robot, session, options) {
            Ok(control) => {
                self.running = Some((FeedKind::Carried, control));
                self.saved = false;
                Ok(())
            }
            Err(e) => {
                options.scene = before;
                Err(e)
            }
        }
    }

    /// Plays the chosen recording, as the robot that is chosen.
    fn start_replay(
        &mut self,
        session: &mut Session,
        options: &mut Options,
        files: &Files,
    ) -> anyhow::Result<()> {
        let bag = self.bag.clone();
        let bag = bag.ok_or_else(|| anyhow::anyhow!("choose the recording first"))?;
        let library = &files.0;
        let mut args = vec![bag.to_string_lossy().into_owned()];
        if self.looped {
            args.push("--loop".into());
        }
        let empty = (library.scenes.iter()).find(|f| crate::library::id(f) == "empty");
        let empty = empty.filter(|_| !self.in_scene && options.edited.is_none());
        let helper = Helper::start("bag", &args, library.folder())?;
        let robot = options.robot.clone();
        let before = options.scene.clone();
        if let Some(empty) = empty {
            options.scene = empty.clone();
        }
        match connect(FeedKind::Recording, helper, &robot, session, options) {
            Ok(control) => {
                self.running = Some((FeedKind::Recording, control));
                Ok(())
            }
            Err(e) => {
                options.scene = before;
                Err(e)
            }
        }
    }
}

/// A port from the helper's list.
fn port(v: &Value) -> Option<Port> {
    Some(Port {
        device: v["device"].as_str()?.to_owned(),
        about: v["about"].as_str().unwrap_or_default().to_owned(),
        likely: v["likely"].as_bool().unwrap_or(false),
    })
}

/// Connects the app to what `helper` sends as to a real robot, with the
/// robot file `robot`, in the chosen scene.
fn connect(
    kind: FeedKind,
    helper: Helper,
    robot: &Path,
    session: &mut Session,
    options: &mut Options,
) -> anyhow::Result<FeedControl> {
    let (feed, control) = Feed::new(kind, Box::new(Run(helper)));
    let address = robo_link::offer(feed);
    // Only one real robot at a time.
    if session.is_real() {
        restart(session, options);
    }
    let new = options
        .scene()
        .and_then(|s| Session::listen(robot, &s, &address, true));
    match new {
        Ok(new) => {
            crate::real::take_over(session, new, options);
            Ok(control)
        }
        Err(e) => {
            // Also stops the helper.
            robo_link::withdraw(&address);
            Err(e)
        }
    }
}

/// The recording to play, from the file chosen: the bag's folder when the
/// file is in one.
fn bag_of(file: &Path) -> PathBuf {
    let folder = file.parent().filter(|f| f.join("metadata.yaml").is_file());
    let named = file.file_name().is_some_and(|n| n == "metadata.yaml");
    match folder {
        Some(folder) => folder.to_owned(),
        None if named => file.parent().unwrap_or(file).to_owned(),
        None => file.to_owned(),
    }
}

/// Minutes and seconds, such as 1:05.
fn clock(seconds: f64) -> String {
    let all = seconds.max(0.0).round() as u64;
    format!("{}:{:02}", all / 60, all % 60)
}

pub fn window(
    mut contexts: EguiContexts,
    mut this: ResMut<Feeds>,
    mut session: ResMut<Session>,
    options: ResMut<Options>,
    mut files: ResMut<Files>,
    mut show: ResMut<Show>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let id = egui::Id::new(ASKED);
    let asked = ctx.data_mut(|d| {
        let asked = d.get_temp::<Which>(id);
        d.remove::<Which>(id);
        asked
    });
    match asked {
        Some(Which::Lidar) => this.lidar = true,
        Some(Which::Replay) => this.replay = true,
        None => {}
    }
    if this.running.as_ref().is_some_and(|(_, c)| !c.alive()) {
        this.running = None;
    }
    this.collect_ports();
    let this = &mut *this;
    let session = &mut *session;
    // The options count as changed only when a button writes them.
    let options = &mut Mut::from(options);
    if this.lidar {
        let mut open = true;
        let shown = egui::Window::new(LIDAR_TITLE)
            .open(&mut open)
            .resizable(false)
            .default_pos([PANEL_WIDTH + 60.0, MENU_HEIGHT + 90.0])
            .default_width(430.0)
            .show(ctx, |ui| {
                ui.set_width(430.0);
                lidar(ui, this, session, options, &mut files, &mut show);
            });
        if asked == Some(Which::Lidar)
            && let Some(shown) = shown
        {
            ctx.move_to_top(shown.response.layer_id);
        }
        this.lidar = open;
        if !open {
            this.listed = false;
        }
    }
    if this.replay {
        let mut open = true;
        let shown = egui::Window::new(REPLAY_TITLE)
            .open(&mut open)
            .resizable(false)
            .default_pos([PANEL_WIDTH + 80.0, MENU_HEIGHT + 100.0])
            .default_width(430.0)
            .show(ctx, |ui| {
                ui.set_width(430.0);
                replay(ui, this, session, options, &mut files, &mut show);
            });
        if asked == Some(Which::Replay)
            && let Some(shown) = shown
        {
            ctx.move_to_top(shown.response.layer_id);
        }
        this.replay = open;
    }
    Ok(())
}

/// Packages that a helper needs, and a button to install them.
/// Returns whether they are all there.
fn packages(ui: &mut egui::Ui, needed: &[&str], data: &Path) -> bool {
    let Some(missing) = helper::missing(needed, data) else {
        helper::checking(ui);
        return false;
    };
    if missing.is_empty() {
        return true;
    }
    let list = missing.join(" and ");
    let text = format!("Robo-Sim's Python needs {list} for this.");
    ui.colored_label(orange(), text);
    let busy = helper::busy();
    let button = ui.add_enabled(!busy, egui::Button::new(format!("Install {list}")));
    let button = button.on_disabled_hover_text(INSTALLING);
    if button.clicked() {
        helper::install(needed, data);
    }
    if let Some(said) = helper::installing() {
        ui.weak(said);
    }
    false
}

/// Shows the map and the laser, and opens the Navigation window at the map.
fn show_map(ui: &egui::Ui, show: &mut Show) {
    show.map = true;
    show.laser = true;
    show.open_map = true;
    show.navigation = true;
    crate::dock::bring_to_front(ui.ctx(), "Navigation");
}

/// What the robot's connection says is wrong, such as the helper's error.
fn trouble(ui: &mut egui::Ui, session: &Session) {
    let status = session.real_robot().and_then(|r| r.status.as_deref());
    if let Some(status) = status {
        ui.colored_label(orange(), status);
    }
}

fn lidar(
    ui: &mut egui::Ui,
    this: &mut Feeds,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
    files: &mut Files,
    show: &mut Show,
) {
    ui.label(LIDAR_INTRO);
    if let Some(control) = this.running(FeedKind::Carried).cloned() {
        carrying(ui, this, &control, session, options, files, show);
        return;
    }
    ui.add_space(4.0);
    let data = files.0.folder().to_owned();
    if !packages(ui, &["pyserial"], &data) {
        return;
    }
    if !this.listed && this.listing.is_none() {
        this.list_ports(&data);
    }
    egui::Grid::new("lidar port").show(ui, |ui| {
        ui.label("Port").on_hover_text(PORT_HELP);
        ui.horizontal(|ui| {
            let field = egui::TextEdit::singleline(&mut this.port).desired_width(170.0);
            let field = ui.add(field).on_hover_text(PORT_HELP);
            crate::text_menu::menu(&field, true);
            if !this.ports.is_empty() {
                egui::ComboBox::from_id_salt("lidar ports")
                    .selected_text("Found")
                    .show_ui(ui, |ui| {
                        for port in &this.ports {
                            let mut text = format!("{} {}", port.device, port.about);
                            if port.likely {
                                text.push_str(" (likely the lidar)");
                            }
                            let on = this.port == port.device;
                            if ui.selectable_label(on, text).clicked() {
                                this.port.clone_from(&port.device);
                            }
                        }
                    });
            }
            let busy = this.listing.is_some();
            let again = ui.add_enabled(!busy, egui::Button::new("Look again"));
            let again = again.on_disabled_hover_text(LOOKING);
            let again = again.on_hover_text("Lists the serial ports again");
            if again.clicked() {
                this.list_ports(&data);
            }
        });
        ui.end_row();
        ui.label("Model").on_hover_text(MODEL_HELP);
        egui::ComboBox::from_id_salt("lidar model")
            .selected_text(MODELS[this.model].1)
            .width(200.0)
            .show_ui(ui, |ui| {
                for (i, (_, name)) in MODELS.iter().enumerate() {
                    ui.selectable_value(&mut this.model, i, *name);
                }
            });
        ui.end_row();
    });
    if this.listed && this.listing.is_none() && this.ports.is_empty() {
        ui.colored_label(orange(), NO_PORTS);
    }
    ui.weak(LIDAR_SCENE);
    let can = !this.port.trim().is_empty();
    let start = ui.add_enabled(can, egui::Button::new("Start"));
    if start.on_disabled_hover_text(PORT_HELP).clicked() {
        this.error = None;
        if let Err(e) = this.start_lidar(session, options, files) {
            this.error = Some(format!("The lidar did not start: {e:#}"));
        }
    }
    if let Some(error) = &this.error {
        ui.colored_label(orange(), error);
    }
}

/// While the lidar is carried: how it goes, what to do, and the map.
fn carrying(
    ui: &mut egui::Ui,
    this: &mut Feeds,
    control: &FeedControl,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
    files: &mut Files,
    show: &mut Show,
) {
    ui.add_space(4.0);
    let rate = session.real_robot().map_or(0.0, |r| r.rates[1]);
    if rate > 0.0 {
        let text = format!("Measuring: {rate:.1} turns per second.");
        ui.colored_label(green(), text);
    } else {
        ui.colored_label(orange(), "Waiting for the lidar's first turns…");
    }
    if let Some(said) = control.said() {
        ui.weak(said);
    }
    trouble(ui, session);
    ui.add_space(4.0);
    for advice in ADVICE {
        ui.label(format!("• {advice}"));
    }
    ui.add_space(4.0);
    let file = options.map_file_for(session);
    let drawn = !session.view.map.is_empty();
    ui.horizontal(|ui| {
        if ui.button("Show the map").clicked() {
            show_map(ui, show);
        }
        let save = ui.add_enabled(drawn, egui::Button::new("Save the map"));
        let save = save.on_disabled_hover_text(NO_MAP);
        if save.on_hover_text(SAVE_HINT).clicked() {
            session.save_map(file.clone());
            this.saved = true;
        }
    });
    let can = this.saved && file.exists();
    let make = ui.add_enabled(can, egui::Button::new(MAKE));
    if make
        .on_hover_text(MAKE_HINT)
        .on_disabled_hover_text(SAVE_FIRST)
        .clicked()
    {
        restart(session, options);
        let made = GridMap::load(&file).and_then(|map| {
            let start = options.scene()?.start;
            crate::panel::scene_from_map(&map, ROOM, start, session, options, files)
        });
        if let Err(e) = made {
            session.error = Some(format!("No scene was made: {e:#}"));
        }
        this.running = None;
        return;
    }
    let stop = ui.button("Stop").on_hover_text("Stops the lidar");
    if stop.clicked() {
        restart(session, options);
        this.running = None;
    }
}

fn replay(
    ui: &mut egui::Ui,
    this: &mut Feeds,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
    files: &mut Files,
    show: &mut Show,
) {
    ui.label(REPLAY_INTRO);
    if let Some(control) = this.running(FeedKind::Recording).cloned() {
        playing(ui, this, &control, session, options, show);
        return;
    }
    ui.add_space(4.0);
    let data = files.0.folder().to_owned();
    if !packages(ui, &["rosbags"], &data) {
        return;
    }
    let robot = crate::library::label(&options.robot);
    ui.label(format!("It plays as {robot}."));
    ui.weak(ROBOT_HELP);
    ui.add_space(4.0);
    let recent = files.1.recent_folders.clone();
    let browser = this.browser.get_or_insert_with(|| {
        let from = browse::start(None, &recent, &data);
        Browser::new("Choose the recording", &BAG_FILES, from, &data)
    });
    ui.weak(BAG_HELP);
    let picked = browser.show(ui, &recent);
    let folder = browser.folder().to_owned();
    // Looked at again only when another folder is shown.
    let known = this.folder.as_ref().filter(|(f, _)| *f == folder);
    let here = match known {
        Some((_, here)) => *here,
        None => {
            let here = folder.join("metadata.yaml").is_file();
            this.folder = Some((folder.clone(), here));
            here
        }
    };
    let selected = browser.selected().map(Path::to_owned);
    if selected.is_some() && selected != this.selected {
        this.bag = selected.as_deref().map(bag_of);
        this.selected = selected;
    }
    if here && ui.button("Use this folder").clicked() {
        this.bag = Some(folder.clone());
    }
    if let Some(file) = picked {
        this.bag = Some(bag_of(&file));
        browse::remember(&mut files.1.recent_folders, folder);
        files.0.save_settings(&files.1);
    }
    ui.add_space(4.0);
    match &this.bag {
        Some(bag) => ui.label(format!("Recording: {}", bag.display())),
        None => ui.weak("No recording chosen yet."),
    };
    ui.checkbox(&mut this.looped, "Play it again and again");
    ui.checkbox(&mut this.in_scene, "Play it in the scene that is open")
        .on_hover_text(IN_SCENE);
    let start = ui.add_enabled(this.bag.is_some(), egui::Button::new("Play"));
    if start
        .on_disabled_hover_text("Choose the recording first.")
        .clicked()
    {
        this.error = None;
        if let Err(e) = this.start_replay(session, options, files) {
            this.error = Some(format!("The recording did not play: {e:#}"));
        }
    }
    if let Some(error) = &this.error {
        ui.colored_label(orange(), error);
    }
}

/// While a recording plays: where it is, and buttons to pause, speed up,
/// play again and stop.
fn playing(
    ui: &mut egui::Ui,
    this: &mut Feeds,
    control: &FeedControl,
    session: &mut Session,
    options: &mut Mut<'_, Options>,
    show: &mut Show,
) {
    ui.add_space(4.0);
    if let Some(said) = control.said() {
        ui.weak(said);
    }
    trouble(ui, session);
    let now = control.playing().unwrap_or_default();
    let share = if now.length > 0.0 {
        now.at / now.length
    } else {
        0.0
    };
    let text = format!("{} of {}", clock(now.at), clock(now.length));
    ui.add(egui::ProgressBar::new(share as f32).text(text));
    if now.ended {
        ui.colored_label(green(), ENDED);
    }
    ui.horizontal(|ui| {
        let pause = if now.paused { "Play" } else { "Pause" };
        let button = ui.add_enabled(!now.ended, egui::Button::new(pause));
        let button = button.on_disabled_hover_text(ENDED);
        if button.clicked() {
            control.tell(json!({"pause": !now.paused}));
        }
        if ui.button("From the start").clicked() {
            control.tell(json!({"seek": 0.0}));
        }
        ui.label("Speed");
        for speed in SPEEDS {
            let on = (now.speed - speed).abs() < 1e-6;
            let text = RichText::new(format!("{speed}×"));
            if ui.selectable_label(on, text).clicked() {
                control.tell(json!({"speed": speed}));
            }
        }
    });
    if ui
        .checkbox(&mut this.looped, "Play it again and again")
        .changed()
    {
        control.tell(json!({"loop": this.looped}));
    }
    ui.horizontal(|ui| {
        if ui.button("Show the map").clicked() {
            show_map(ui, show);
        }
        let sensors = ui.button("Sensors").on_hover_text("What it senses");
        if sensors.clicked() {
            show.sensors = true;
            crate::dock::bring_to_front(ui.ctx(), "Sensors");
        }
        let stop = ui.button("Stop").on_hover_text("Back to the simulation");
        if stop.clicked() {
            restart(session, options);
            this.running = None;
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_hand_lidar_is_a_robot_with_a_lidar() {
        let cfg = robo_msgs::RobotConfig::parse(HAND).unwrap();
        assert!(cfg.lidar().is_some());
        assert_eq!(cfg.connection, robo_msgs::Connection::Json);
    }

    #[test]
    fn clocks_show_minutes_and_seconds() {
        assert_eq!(clock(65.2), "1:05");
        assert_eq!(clock(0.0), "0:00");
        assert_eq!(clock(-3.0), "0:00");
    }

    #[test]
    fn a_file_in_a_bag_plays_the_whole_bag() {
        let folder = std::env::temp_dir().join("robo-sim-bag-test");
        std::fs::create_dir_all(&folder).unwrap();
        let metadata = folder.join("metadata.yaml");
        std::fs::write(metadata, "rosbag2_bagfile_information: {}").unwrap();
        assert_eq!(bag_of(&folder.join("run_0.mcap")), folder);
        assert_eq!(bag_of(&folder.join("metadata.yaml")), folder);
        let lone = Path::new("/nowhere/run.mcap");
        assert_eq!(bag_of(lone), lone);
        let _ = std::fs::remove_dir_all(&folder);
    }

    #[test]
    fn a_port_needs_its_device() {
        let listed = json!({"device": "/dev/ttyUSB0", "likely": true});
        let found = port(&listed).unwrap();
        assert_eq!(found.device, "/dev/ttyUSB0");
        assert!(found.likely && found.about.is_empty());
        assert!(port(&json!({"about": "no device"})).is_none());
    }
}
