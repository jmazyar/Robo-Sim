//! The window that leads to the real robot, page by page: to see what it
//! senses, or to take a mission from the simulation to it.

mod connect;
mod drive;
mod inspect;
mod network;
mod rehearse;
mod senses;
mod widgets;

pub(crate) use connect::{ZENOH_HINTS, prepare, take_over};
pub(crate) use inspect::topic_of;
pub(crate) use widgets::{PictureView, check, step};

use crate::panel::{Files, MENU_HEIGHT, PANEL_WIDTH, STATUS_HEIGHT};
use crate::session::Session;
use crate::terminal::Terminal;
use crate::theme::{green, red};
use crate::{Options, Show};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::{Color32, RichText};
use robo_msgs::RobotConfig;
use robo_sim::suite::{Expect, Pass, Report, Suite, Vary};
use robo_sim::{Faults, MOST_ROBOTS};
use std::path::{Path, PathBuf};
use std::sync::atomic::AtomicU64;
use std::sync::mpsc::{Receiver, TryRecvError, channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime};

use connect::{choose_another, choose_robot, connect};
use drive::drive;
use inspect::{inspect, ready};
use rehearse::rehearse;
use senses::readings;

const RUNS: u64 = 20;
/// How often a file that the window shows something of is looked at again.
const LOOK_AGAIN: Duration = Duration::from_secs(1);

const STOP_HELP: &str = "Stops the robot at once: driving, the mission and the arm. Space does \
                         the same.";

const STOP_ALL_HELP: &str = "Stops every connected robot at once: driving, the missions and the \
                             arms. Space and the panel's STOP do the same.";

const ANOTHER: &str = "Connects one more robot, beside those connected, through the same \
                       steps. Each gets a brain and a picture of its own in the view, and the \
                       Robot list chooses which one the panel, the drive pad and the windows act \
                       on. Up to 8.";

/// Another robot to connect beside those connected: its robot file, and
/// what the file says, once it is chosen, and its ROS 2 namespace.
#[derive(Default)]
struct Another {
    robot: Option<(PathBuf, RobotConfig)>,
    namespace: String,
}

struct Testing {
    suite: Suite,
    finished: Arc<AtomicU64>,
    done: Mutex<Receiver<anyhow::Result<Report>>>,
}

/// What a mission test was of: the chosen robot's steps, its robot file,
/// and the scene file with when it was last changed. A passed test counts
/// only while these are still what is chosen.
#[derive(Debug, PartialEq)]
struct TestedOf {
    /// The steps, as written out: robo-sim's steps do not compare.
    mission: String,
    robot: PathBuf,
    scene: PathBuf,
    scene_changed: Option<SystemTime>,
}

impl TestedOf {
    /// What is chosen now, with the scene file as last changed at
    /// `scene_changed`.
    fn now(session: &Session, options: &Options, scene_changed: Option<SystemTime>) -> Self {
        let robot = session.real_file_of(session.chosen());
        Self {
            mission: format!("{:?}", session.mission),
            robot: robot.unwrap_or(&options.robot).to_path_buf(),
            scene: options.scene.clone(),
            scene_changed,
        }
    }
}

/// When a file was last changed, if it is there.
fn modified(path: &Path) -> Option<SystemTime> {
    std::fs::metadata(path).and_then(|m| m.modified()).ok()
}

/// When a file was last changed, looked at once a second, not in every
/// frame.
#[derive(Default)]
struct Changed {
    path: PathBuf,
    modified: Option<SystemTime>,
    at: Option<Instant>,
}

impl Changed {
    /// When `path` was last changed, as last looked.
    fn of(&mut self, path: &Path) -> Option<SystemTime> {
        let lately = self.at.is_some_and(|t| t.elapsed() < LOOK_AGAIN);
        if !lately || self.path != path {
            path.clone_into(&mut self.path);
            self.modified = modified(path);
            self.at = Some(Instant::now());
        }
        self.modified
    }
}

/// Where the chosen robot's map of the scene is saved, and whether it is
/// there: looked at again once a second, or when the scene, the chosen
/// robot or the session changes, not in every frame.
#[derive(Default)]
struct MapFile {
    scene: PathBuf,
    chosen: usize,
    generation: u32,
    file: PathBuf,
    exists: bool,
    at: Option<Instant>,
}

impl MapFile {
    /// Whether the map is there, looked at again if need be.
    fn exists(&mut self, session: &Session, options: &Options) -> bool {
        let same = self.scene == options.scene
            && self.chosen == session.chosen()
            && self.generation == session.generation;
        let lately = self.at.is_some_and(|t| t.elapsed() < LOOK_AGAIN);
        if !(same && lately) {
            options.scene.clone_into(&mut self.scene);
            (self.chosen, self.generation) = (session.chosen(), session.generation);
            self.file = options.map_file_for(session);
            self.exists = self.file.exists();
            self.at = Some(Instant::now());
        }
        self.exists
    }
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
    /// What the last test, running or done, was of.
    tested_of: Option<TestedOf>,
    /// Whether the last test passed, and was of what is chosen now, as
    /// checked in this frame: see [`RealWindow::check_passed`].
    passed: bool,
    /// The scene file, as last looked at, to see whether it changed.
    scene_file: Changed,
    /// The chosen robot's map of the scene, for the Drive page.
    map: MapFile,
    /// The movement, and where it began: x, y and heading.
    tried: Option<(Try, [f64; 3])>,
    /// The last try and how far it went: metres or rad in the direction asked.
    result: Option<(Try, f64)>,
    /// The camera's picture as the window shows it.
    camera: PictureView,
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
    /// The Connect page's network adapter, and what its check found.
    net: network::Network,
    /// Run anyway was pressed, for a mission that did not pass its test, and
    /// waits for Run or Cancel.
    ask_run: bool,
    /// While another robot is being connected, beside those connected.
    another: Option<Another>,
}

impl RealWindow {
    pub fn new(open: bool) -> Self {
        Self {
            open,
            purpose: Purpose::Drive,
            page: 0,
            testing: None,
            tested: None,
            tested_of: None,
            passed: false,
            scene_file: Changed::default(),
            map: MapFile::default(),
            tried: None,
            result: None,
            camera: PictureView::default(),
            show_sensors: false,
            group: None,
            map_name: "map".into(),
            shift: false,
            carry: false,
            net: network::Network::default(),
            ask_run: false,
            another: None,
        }
    }

    pub fn busy(&self) -> bool {
        self.testing.is_some() || self.net.busy()
    }

    /// Opens the window at its Connect page, to see what the robot senses.
    pub fn connect_to(&mut self) {
        self.show(Purpose::Watch);
        self.page = 1;
    }

    /// Opens the window at its first page, to connect another robot beside
    /// those connected.
    pub fn connect_another(&mut self) {
        self.show(Purpose::Watch);
        self.page = 0;
        self.another = Some(Another::default());
    }

    /// Opens the window at its Drive page, where the robot is let move.
    pub fn drive_page(&mut self) {
        self.show(Purpose::Drive);
        self.page = 3;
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
                // Degrees.
                heading: if arm { 0.0 } else { 11.5 },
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
                    state: None,
                })
                .collect(),
            others: Vec::new(),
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
        let scene_changed = modified(&options.scene);
        self.tested_of = Some(TestedOf::now(session, options, scene_changed));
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

    /// Whether the last test passed, whatever it was of.
    fn test_passed(&self) -> bool {
        matches!(&self.tested, Some((_, Ok(r))) if r.passed)
    }

    /// Checks whether the last test passed and was of the mission, the
    /// robot and the scene chosen now: a change to any of them, such as
    /// another stop, or changes to the scene not saved yet, asks for a new
    /// test.
    fn check_passed(&mut self, session: &Session, options: &Options) {
        self.passed = false;
        if !self.test_passed() || options.edited.is_some() {
            return;
        }
        let scene_changed = self.scene_file.of(&options.scene);
        let now = TestedOf::now(session, options, scene_changed);
        self.passed = self.tested_of.as_ref() == Some(&now);
    }
}

pub fn window(
    mut contexts: EguiContexts,
    mut this: ResMut<RealWindow>,
    mut session: ResMut<Session>,
    options: ResMut<Options>,
    mut files: ResMut<Files>,
    mut terminal: ResMut<Terminal>,
    mut show: ResMut<Show>,
) -> Result {
    this.collect();
    if let Some(command) = this.net.run.take() {
        terminal.run(command);
        show.terminal = true;
    }
    if (!this.open || this.page != 1) && this.net.listed() {
        // Listed again, and checked again, when the Connect page opens.
        this.net.forget();
    }
    if !this.open {
        return Ok(());
    }
    // The options count as changed only in a frame that writes them.
    let mut options = Mut::from(options);
    this.check_passed(&session, &options);
    let ctx = contexts.ctx_mut()?;
    let real = session.real_robot();
    let live = real.is_some_and(|r| r.silence.is_some_and(|s| s < 1.0));
    let driving = real.is_some_and(|r| r.driving);
    let passed = this.passed;
    // Without a real robot, there is nothing to connect another one beside.
    if !session.is_real() && this.another.is_some() {
        this.another = None;
    }
    let adding = this.another.as_ref().map(|a| a.robot.is_some());
    let (title, pages) = match this.purpose {
        Purpose::Watch if adding.is_some() => (
            "Connect another robot",
            ["The robot", "Connect", "Check", "What it senses"],
        ),
        Purpose::Watch => (
            "Connect to a real robot",
            ["The robot", "Connect", "Check", "What it senses"],
        ),
        Purpose::Drive => (
            "Run on the real robot",
            ["Test", "Connect", "Check", "Drive"],
        ),
    };
    let first = match (this.purpose, adding) {
        (Purpose::Watch, Some(chosen)) => chosen,
        (Purpose::Watch, None) => session.is_real(),
        (Purpose::Drive, _) => passed,
    };
    let last = match this.purpose {
        Purpose::Watch => live,
        Purpose::Drive => driving,
    };
    let connected = session.is_real() && adding.is_none();
    let done = [first, connected, ready(&session), last];
    let mut open = true;
    egui::Window::new(title)
        .id(egui::Id::new("real robot"))
        .open(&mut open)
        .resizable(false)
        .default_pos([PANEL_WIDTH + 20.0, MENU_HEIGHT + 60.0])
        .default_width(430.0)
        .show(ctx, |ui| {
            ui.set_width(430.0);
            if session.is_real() {
                stop(ui, &mut session);
            }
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
                    (Purpose::Watch, 0) if adding.is_some() => {
                        choose_another(ui, &mut this, &mut session, &files);
                    }
                    (Purpose::Watch, 0) => choose_robot(ui, &mut session, &mut options, &files),
                    (Purpose::Drive, 0) => rehearse(ui, &mut this, &mut session, &mut options),
                    (_, 1) => connect(ui, &mut this, &mut session, &mut options, &mut files),
                    (_, 2) => inspect(ui, &mut session, &mut options, &mut files),
                    (Purpose::Watch, _) => readings(ui, &session, &mut this),
                    (Purpose::Drive, _) => {
                        let ready = ready(&session);
                        let arm = &mut show.arm;
                        drive(ui, &mut this, &mut session, &mut options, ready, arm);
                    }
                });
            ui.separator();
            ui.horizontal(|ui| {
                // No reason needed: the first page has none before it.
                let back = ui.add_enabled(this.page > 0, egui::Button::new("Back"));
                if back.clicked() {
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

/// A big red button that stops the real robot, as Space does: its driving,
/// its mission and its arm. With several robots, it stops them all.
fn stop(ui: &mut egui::Ui, session: &mut Session) {
    let all = session.stops_all();
    let (label, help) = match all {
        true => ("STOP ALL", STOP_ALL_HELP),
        false => ("STOP", STOP_HELP),
    };
    let text = RichText::new(label)
        .strong()
        .size(18.0)
        .color(Color32::WHITE);
    let button = egui::Button::new(text)
        .fill(Color32::from_rgb(190, 40, 40))
        .min_size(egui::vec2(ui.available_width(), 34.0));
    if ui.add(button).on_hover_text(help).clicked() {
        session.stop_now();
    }
    ui.add_space(4.0);
}

/// For the panel, while a real robot is connected: the robots that lost
/// their connection, by name, and a button to connect another robot.
pub fn several(ui: &mut egui::Ui, session: &Session, real: &mut RealWindow) {
    for (i, name) in session.names.iter().enumerate() {
        if session.lost_of(i) {
            ui.colored_label(red(), format!("{name} {}", crate::session::LOST));
        }
    }
    if session.names.len() < MOST_ROBOTS {
        let button = ui.button("Connect another robot…").on_hover_text(ANOTHER);
        if button.clicked() {
            real.connect_another();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_file_is_looked_at_again_when_it_is_another() {
        let name = format!("robo-real-changed-{}", std::process::id());
        let folder = std::env::temp_dir().join(name);
        std::fs::create_dir_all(&folder).unwrap();
        let file = folder.join("scene.toml");
        std::fs::write(&file, "name = \"a\"\n").unwrap();
        let mut changed = Changed::default();
        assert!(changed.of(&file).is_some());
        // Another file, which is not there, is looked at at once.
        assert_eq!(changed.of(&folder.join("none.toml")), None);
        assert_eq!(changed.of(&file), modified(&file));
        std::fs::remove_dir_all(&folder).unwrap();
    }
}
