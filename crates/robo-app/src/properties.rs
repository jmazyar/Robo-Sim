//! The window that changes the robot's measures: its size, its speeds and
//! where its sensors sit, and the arm that a wheeled or walking robot
//! carries. It writes them into the robot's file and keeps the notes in it,
//! so nobody has to edit it by hand.

use crate::files::write_atomic;
use crate::fit::on_text;
use crate::library::Angles;
use crate::panel::Files;
use crate::projects::Projects;
use crate::session::Session;
use crate::{Options, Show, restart};
use bevy::prelude::*;
use bevy_egui::egui;
use egui::RichText;
use robo_msgs::{Arm, Camera, Drive, Gripper, Lidar, Lidar3d, RobotConfig, RobotKind, Sensor};
use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant, SystemTime};

const ABOUT: &str = "Change a value, then press Save. The app writes it into the robot's file, \
                     keeps the notes in it, and starts the robot again. Point at a name to see \
                     what it means.";
const BAD: &str = "Values in red cannot be so. Change them, or press Undo changes.";
const SAVE: &str = "Writes the changes into the robot's file and starts the robot again.";
const UNDO: &str = "Puts back the values that the robot's file has.";
const REDO: &str = "Brings back the changes that Undo changes took away.";
const NO_CHANGES: &str = "Nothing is changed yet.";
const FIX_FIRST: &str = "Change the values in red first.";
const STALE: &str = "The changes made here earlier were left out: the robot's file changed since.";
const SENSORS: &str = "To add or take away sensors, use Robots > Choose sensors… instead.";
const OPEN_MOUNT: &str = "Everything on the robot in one tree: sensors, lights, pan-tilt heads, more \
                     arms, and the tools on each arm.";
const SEVERAL: &str = "It has several of these. Move them in Robots > Choose sensors….";
const IN_FILE: &str =
    "This is only in the robot's file. Change it in any text editor, then load the robot again.";
const NAME: &str = "What the app calls this robot.";
const KIND: &str = "What sort of robot it is.";
const MODEL: &str = "The file with the arm's links and joints.";
const TOOL_LINK: &str = "The part of the arm that goals are for.";
const ADD_ARM: &str = "Puts an arm on the robot: on the middle of its back for a walking robot, \
                       at the top of its front for others. One of the arm robots \
                       in the library. Its tools and gripper come along. Move it with Mount \
                       below, then press Save.";
const NO_ARMS: &str = "The library has no arm robots yet. Get one in Robots > Get robots…, or \
                       import an arm's URDF with File > Import…, then add it here.";
const CARRIES: &str = "A wheeled or walking robot can carry an arm, such as a Unitree Go2 with \
                       a D1 arm. Sensors can then sit on the arm's links, in Robots > Choose \
                       sensors….";
const REMOVE_ARM: &str = "Takes the arm off the robot when you press Save. Undo changes brings \
                          it back before that.";
const ARM_IN_USE: &str = "Sensors sit on the arm. Put them on the robot first, in Robots > Choose \
                          sensors….";
const SHARED_MODEL: &str = "The file with the arm's links and joints. The robot's file points to \
                            it where the arm robot keeps it, so both robots share it: keep their \
                            folders where they are.";

/// Units of fields that are angles in the robot's file: degrees, radians,
/// and radians per second. They show in the chosen unit.
const DEG: &str = "°";
const RAD: &str = " rad";
const RAD_S: &str = " rad/s";

/// A number in the robot's file, and how to show it.
struct Field {
    key: &'static str,
    name: &'static str,
    unit: &'static str,
    min: f64,
    max: f64,
    about: &'static str,
}

const DRIVE: Field = Field {
    key: "drive",
    name: "Wheels",
    unit: "",
    min: 0.0,
    max: 0.0,
    about: "Two driven wheels: it turns by driving them at different speeds. Mecanum or swerve \
            wheels: it can also move sideways. Car: it steers its front wheels and cannot turn \
            on the spot. Tracks: as two wheels, but they slip when it turns. Boat: two \
            thrusters on the scene's water.",
};

const SIZE: Field = Field {
    key: "size",
    name: "Size",
    unit: " m",
    min: 0.01,
    max: 50.0,
    about: "Length, width and height of the body, in metres. The robot keeps this far from walls.",
};

const STANDING: Field = Field {
    key: "size",
    name: "Size",
    unit: " m",
    min: 0.01,
    max: 50.0,
    about: "Length, width and height of the space it takes up when standing, in metres.",
};

const MASS: Field = Field {
    key: "mass",
    name: "Mass",
    unit: " kg",
    min: 0.01,
    max: 100000.0,
    about: "How heavy it is, in kilograms.",
};

const WHEEL_RADIUS: Field = Field {
    key: "wheel_radius",
    name: "Wheel radius",
    unit: " m",
    min: 0.005,
    max: 5.0,
    about: "The radius of the driven wheels, in metres: half of how tall a wheel is.",
};

const TRACK: Field = Field {
    key: "track",
    name: "Track",
    unit: " m",
    min: 0.01,
    max: 20.0,
    about: "Track: the distance between the two driven wheels, in metres.",
};

const WHEELBASE: Field = Field {
    key: "wheelbase",
    name: "Wheelbase",
    unit: " m",
    min: 0.0,
    max: 20.0,
    about: "From the front wheels to the back ones, in metres. 0: seven tenths of its length. \
            The longer, the wider it turns.",
};

const MAX_STEER: Field = Field {
    key: "max_steer",
    name: "Steering",
    unit: DEG,
    min: 1.0,
    max: 79.0,
    about: "How far the front wheels steer to each side. The less, the wider it turns.",
};

const MAX_SLOPE: Field = Field {
    key: "max_slope",
    name: "Steepest ground",
    unit: DEG,
    min: 0.0,
    max: 89.0,
    about: "The steepest slope that it goes on, in degrees. Steeper ground of a scene's hills \
            is kept out of, and its laser scanners take gentler ground for no wall.",
};

const KEEP_CLEAR: Field = Field {
    key: "keep_clear",
    name: "Keep clear",
    unit: " m",
    min: 0.0,
    max: 5.0,
    about: "How far it keeps from what is ahead and behind, in metres, whoever drives it: it \
            slows down from twice this and goes no closer, so a goal nearer to a wall stops \
            short. 0: off. It needs a laser scanner on its body, and works the same in the \
            simulation and on the real robot.",
};

const TRACK_SLIP: Field = Field {
    key: "track_slip",
    name: "Track slip",
    unit: "",
    min: 0.0,
    max: 0.95,
    about: "How much of a turn the tracks lose by slipping sideways: 0 for none, 0.2 for most \
            tracks. The more, the slower it turns.",
};

const MAX_SPEED: Field = Field {
    key: "max_speed",
    name: "Top speed",
    unit: " m/s",
    min: 0.01,
    max: 100.0,
    about: "The fastest it goes, in metres per second.",
};

const MAX_ACCEL: Field = Field {
    key: "max_accel",
    name: "Acceleration",
    unit: " m/s²",
    min: 0.01,
    max: 100.0,
    about: "How fast it speeds up and brakes, in metres per second, each second.",
};

const MAX_TURN: Field = Field {
    key: "max_turn",
    name: "Top turn rate",
    unit: RAD_S,
    min: 0.01,
    max: 50.0,
    about: "The fastest it turns, each second. The file has it in radians per second: 1 rad/s is \
            about 57° each second.",
};

const MAX_SIDEWAYS: Field = Field {
    key: "max_sideways",
    name: "Sideways speed",
    unit: " m/s",
    min: 0.0,
    max: 50.0,
    about: "How fast it walks sideways when told to, such as with the keys or by a program, in \
            metres per second. 0: not at all.",
};

const PLAN_SIDEWAYS: Field = Field {
    key: "plan_sideways",
    name: "Walks sideways on its way",
    unit: "",
    min: 0.0,
    max: 0.0,
    about: "Whether it may walk sideways on its way to a goal. Without, it walks ahead and back \
            and turns, as most legged robots do best.",
};

const ARM_LENGTH: Field = Field {
    key: "arm_length",
    name: "Arm length",
    unit: " m",
    min: 0.01,
    max: 10.0,
    about: "The distance from the centre to each of the four rotors, in metres.",
};

const ROTOR_RADIUS: Field = Field {
    key: "rotor_radius",
    name: "Rotor radius",
    unit: " m",
    min: 0.005,
    max: 5.0,
    about: "The radius of each propeller, in metres.",
};

const MAX_THRUST: Field = Field {
    key: "max_thrust",
    name: "Thrust",
    unit: " N",
    min: 0.1,
    max: 1000000.0,
    about: "How hard all rotors together can push, in newtons. It must be at least 1.3 times the \
            weight: mass × 9.81 × 1.3.",
};

const MOTOR_LAG: Field = Field {
    key: "motor_lag",
    name: "Motor delay",
    unit: " s",
    min: 0.001,
    max: 5.0,
    about: "How long the motors take to change speed, in seconds.",
};

const MAX_CLIMB: Field = Field {
    key: "max_climb",
    name: "Climb speed",
    unit: " m/s",
    min: 0.01,
    max: 100.0,
    about: "The fastest it climbs and sinks, in metres per second.",
};

const CRUISE: Field = Field {
    key: "cruise_height",
    name: "Flight height",
    unit: " m",
    min: 0.1,
    max: 1000.0,
    about: "How high it flies to goals that do not give a height, in metres.",
};

const ARM_SPEED: Field = Field {
    key: "speed",
    name: "Speed",
    unit: "",
    min: 0.01,
    max: 1.0,
    about: "How fast its joints move, as a part of the fastest the model allows: 1 is full speed, \
            0.5 half.",
};

const HOME: Field = Field {
    key: "home",
    name: "Start angles",
    unit: "",
    min: -10.0,
    max: 10.0,
    about: "The joint positions at start-up, in the order of the model: angles for joints that \
            turn, which the file has in radians, and metres for joints that slide.",
};

/// The start position of a joint that turns, and of one that slides.
const HOME_TURN: Field = Field {
    key: "home",
    name: "Start angles",
    unit: RAD,
    min: -10.0,
    max: 10.0,
    about: HOME.about,
};

const HOME_SLIDE: Field = Field {
    key: "home",
    name: "Start angles",
    unit: " m",
    min: -10.0,
    max: 10.0,
    about: HOME.about,
};

const MOUNT: Field = Field {
    key: "mount",
    name: "Mount",
    unit: " m",
    min: -50.0,
    max: 50.0,
    about: "Where the arm's base sits on the robot: x ahead, y to the left and z up, in metres, \
            from the floor below the robot's centre, as for sensors.",
};

const MOUNT_YAW: Field = Field {
    key: "mount_yaw",
    name: "Mount turned",
    unit: DEG,
    min: -180.0,
    max: 180.0,
    about: "Which way the arm's base is turned on the robot: 0 as the robot, 90 to the left.",
};

const TOOL_OFFSET: Field = Field {
    key: "tool_offset",
    name: "Tool point",
    unit: " m",
    min: -5.0,
    max: 5.0,
    about: "From the tool link to the point that goals are for, such as between the fingers: x, y \
            and z in metres.",
};

const REACH: Field = Field {
    key: "reach",
    name: "Grasp distance",
    unit: " m",
    min: 0.001,
    max: 1.0,
    about: "How close the tool point must be to an object to take it, in metres.",
};

const POSITION: Field = Field {
    key: "position",
    name: "Position",
    unit: " m",
    min: -50.0,
    max: 50.0,
    about: "Where it sits: x ahead, y to the left and z up, in metres. Robots on the ground: from \
            the floor below the centre. Drones: from the centre. Arms: from the base. On a link \
            of the arm: from that link.",
};

const RANGE: Field = Field {
    key: "range",
    name: "Range",
    unit: " m",
    min: 0.05,
    max: 1000.0,
    about: "The farthest it measures, in metres.",
};

const MIN_RANGE: Field = Field {
    key: "min_range",
    name: "Nearest",
    unit: " m",
    min: 0.0,
    max: 100.0,
    about: "The nearest it measures, in metres. It sees nothing closer. It must be less than the \
            range.",
};

const RAYS: Field = Field {
    key: "rays",
    name: "Rays",
    unit: "",
    min: 8.0,
    max: 100000.0,
    about: "How many distances it measures in each turn. More find smaller things, but take more \
            work.",
};

const SCAN_WIDTH: Field = Field {
    key: "fov",
    name: "Width",
    unit: "°",
    min: 1.0,
    max: 360.0,
    about: "How wide it looks, around straight ahead. 360°: all the way around.",
};

const NOISE: Field = Field {
    key: "noise",
    name: "Noise",
    unit: " m",
    min: 0.0,
    max: 1.0,
    about: "How far off each distance may be, in metres: the standard deviation. Real scanners \
            are off by about 0.01 m.",
};

const TILT: Field = Field {
    key: "tilt",
    name: "Tilt",
    unit: "°",
    min: -90.0,
    max: 90.0,
    about: "How far it looks down. 0 looks straight ahead.",
};

const VIEW_WIDTH: Field = Field {
    key: "fov",
    name: "Width",
    unit: "°",
    min: 1.0,
    max: 179.0,
    about: "How wide it sees.",
};

const DEPTH_RANGE: Field = Field {
    key: "range",
    name: "Range",
    unit: " m",
    min: 0.1,
    max: 1000.0,
    about: "The farthest it measures depth, in metres.",
};

const SIGHT_RANGE: Field = Field {
    key: "range",
    name: "Range",
    unit: " m",
    min: 0.1,
    max: 1000.0,
    about: "The farthest it sees, in metres. Past it, the simulation shows sky.",
};

/// What is wrong with values, by where they are in the robot's file. The
/// empty key is for the whole file.
type Wrong = BTreeMap<String, String>;

/// The robot's file as it was read last.
type Seen = (PathBuf, Option<SystemTime>);

/// The arm robots of the library, by name, and how many robots it had when
/// they were looked for.
pub(crate) type Arms = (usize, Vec<(String, PathBuf)>);

/// Which simulation and robot a file was found for, and the file, or why
/// it was not found.
type FileFor = ((u32, usize), Result<PathBuf, String>);

/// The chosen robot's file, as `crate::crew::file_of` finds it. It is found
/// again only when the simulation or the chosen robot changes, as that may
/// read the scene's file.
#[derive(Default)]
pub(crate) struct ChosenFile(Option<FileFor>);

impl ChosenFile {
    /// The chosen robot's file, or why it is not found.
    pub(crate) fn get(&mut self, session: &Session, options: &Options) -> Result<PathBuf, String> {
        let key = (session.generation, session.chosen());
        if let Some((known, found)) = &self.0
            && *known == key
        {
            return found.clone();
        }
        let found = crate::crew::file_of(session, options);
        let found = found.map_err(|e| format!("{e:#}"));
        self.0 = Some((key, found.clone()));
        found
    }

    /// Finds the file again next time, as after the scene was saved.
    pub(crate) fn forget(&mut self) {
        self.0 = None;
    }
}

/// The window's copy of the robot's values.
#[derive(Default)]
pub struct Working {
    /// The chosen robot's file.
    file: ChosenFile,
    seen: Option<Seen>,
    /// When the file was looked at last, to see whether it changed.
    looked: Option<Instant>,
    values: Option<Values>,
    problem: Option<String>,
    /// Changes not saved yet, by robot file: those to other robots, and to
    /// this one while the window was closed. They come back with the robot.
    kept: HashMap<PathBuf, Values>,
    /// Says that kept changes were left out.
    note: Option<&'static str>,
    /// The arms that can be added, once they were looked for.
    arms: Option<Arms>,
}

/// The values as the robot's file has them, and as they are being changed.
struct Values {
    /// The robot's file, and when it was changed, as read.
    path: PathBuf,
    modified: Option<SystemTime>,
    /// The file's text as read, which `before` comes from: changes are
    /// checked against it without reading the file in every frame of a drag.
    text: String,
    before: RobotConfig,
    now: RobotConfig,
    wrong: Wrong,
    /// Whether `now` differs from `before`, as last checked.
    edited: bool,
    /// The changes that Undo changes took away, to bring them back.
    undone: Option<RobotConfig>,
    /// The table of an arm that was added, as it is written into the robot's
    /// file, `[type.mobile.arm]` and the tables under it.
    adding: Option<String>,
}

impl Working {
    /// Reads the robot's file again when it is another one, or when it has
    /// changed and nothing is being changed here. The same file is looked at
    /// once a second, not in every frame.
    fn load(&mut self, path: &Path) {
        let same = self.seen.as_ref().is_some_and(|(p, _)| p == path);
        let second = Duration::from_secs(1);
        let lately = self.looked.is_some_and(|t| t.elapsed() < second);
        if same && lately {
            return;
        }
        self.looked = Some(Instant::now());
        let modified = std::fs::metadata(path).and_then(|m| m.modified()).ok();
        let seen = Some((path.to_path_buf(), modified));
        let edited = self.values.as_ref().is_some_and(|v| v.edited);
        if self.seen == seen || (edited && same) {
            return;
        }
        self.seen = seen;
        self.problem = None;
        self.note = None;
        // Changes not saved yet are kept for when this robot comes back.
        if let Some(old) = self.values.take()
            && old.edited
        {
            self.kept.insert(old.path.clone(), old);
        }
        if let Some(kept) = self.kept.remove(path) {
            if kept.modified == modified {
                self.values = Some(kept);
                return;
            }
            self.note = Some(STALE);
        }
        match read(path, modified) {
            Ok(values) => self.values = Some(values),
            Err(e) => self.problem = Some(format!("The robot's file cannot be read: {e:#}")),
        }
    }
}

impl Values {
    /// Finds whether values changed, and those that the robot's file cannot
    /// have.
    fn check(&mut self) {
        self.edited = entries(&self.before) != entries(&self.now);
        let adding = self.adding.as_deref();
        let checked = apply(&self.text, &self.before, &self.now, adding);
        self.wrong = checked.err().unwrap_or_default();
    }
}

fn read(path: &Path, modified: Option<SystemTime>) -> anyhow::Result<Values> {
    let text = std::fs::read_to_string(path)?;
    let mut cfg = RobotConfig::parse(&text)?;
    forget_made_lidar(&mut cfg);
    Ok(Values {
        path: path.to_path_buf(),
        modified,
        text,
        before: cfg.clone(),
        now: cfg,
        wrong: Wrong::new(),
        edited: false,
        undone: None,
        adding: None,
    })
}

/// Takes away the laser scanner that a camera or a 3D lidar makes, which is
/// not in the robot's file.
fn forget_made_lidar(cfg: &mut RobotConfig) {
    match &mut cfg.kind {
        RobotKind::Mobile(m) => m.lidars.retain(|l| !l.is_made()),
        RobotKind::Drone(d) => d.lidars.retain(|l| !l.is_made()),
        RobotKind::Legged(l) => l.lidars.retain(|s| !s.is_made()),
        RobotKind::Arm(_) => {}
    }
}

/// The inside of the Robot properties window, which docks.
pub fn tab(
    InMut(ui): InMut<egui::Ui>,
    mut session: ResMut<Session>,
    options: Res<Options>,
    (files, mut projects): (Res<Files>, ResMut<Projects>),
    mut state: Local<Working>,
    mut shown: Local<u64>,
    mut show: ResMut<Show>,
) {
    // Read the file afresh when the window shows again.
    let pass = ui.ctx().cumulative_pass_nr();
    if pass > *shown + 1 {
        state.seen = None;
        state.file.forget();
    }
    *shown = pass;
    let (robots, angles) = (&files.0.robots, files.1.angles);
    let open_mount = contents(ui, &mut session, &options, &mut state, angles, robots);
    // Quitting, or opening another project, asks first while changes wait.
    let edited = state.values.as_ref().is_some_and(|v| v.edited) || !state.kept.is_empty();
    if projects.edits.properties != edited {
        projects.edits.properties = edited;
    }
    if open_mount {
        show.rig = true;
        crate::dock::bring_to_front(ui.ctx(), crate::rig::TITLE);
    }
}

/// Angles show in the chosen unit. `robots`: the library's, to take arms
/// from. Returns whether Open Mount… was pressed.
fn contents(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &Options,
    state: &mut Working,
    angles: Angles,
    robots: &[PathBuf],
) -> bool {
    if session.is_real() {
        ui.label("Disconnect the real robot first: this changes the robot's file.");
        return false;
    }
    let robot = match state.file.get(session, options) {
        Ok(robot) => robot,
        Err(e) => {
            let e = format!("The robot's file is not found: {e}");
            ui.colored_label(ui.visuals().error_fg_color, e);
            return false;
        }
    };
    state.load(&robot);
    // Which of an arm's joints slide, for their start positions.
    let slides = session.sliding();
    let red = ui.visuals().error_fg_color;
    if let Some(note) = state.note {
        ui.colored_label(ui.visuals().warn_fg_color, note);
    }
    others(ui, &state.kept);
    let Some(v) = &mut state.values else {
        let problem = state.problem.as_deref().unwrap_or(IN_FILE);
        ui.colored_label(red, problem);
        return false;
    };
    ui.label(ABOUT);
    let mut changed = fields(ui, &mut v.now, &v.wrong, angles, &slides);
    let arms = &mut state.arms;
    changed |= carried(ui, v, arms, robots, &robot, angles, &slides);
    if changed {
        v.check();
    }
    ui.add_space(4.0);
    ui.weak(SENSORS);
    // More arms, tools, lights and heads: all in one place.
    let mount = ui.button("Open Mount…").on_hover_text(OPEN_MOUNT).clicked();
    ui.separator();
    let edited = v.edited;
    if let Some(wrong) = v.wrong.get("") {
        ui.colored_label(red, wrong.as_str());
    }
    if edited && !v.wrong.is_empty() {
        ui.colored_label(red, BAD);
    }
    let (mut save, mut undo, mut redo) = (false, false, false);
    ui.horizontal(|ui| {
        let good = edited && v.wrong.is_empty();
        let button = ui.add_enabled(good, egui::Button::new("Save"));
        let why_not = match edited {
            true => FIX_FIRST,
            false => NO_CHANGES,
        };
        let button = button.on_disabled_hover_text(why_not);
        save = button.on_hover_text(SAVE).clicked();
        if !edited && v.undone.is_some() {
            let button = ui.button("Bring the changes back");
            redo = button.on_hover_text(REDO).clicked();
        } else {
            let button = ui.add_enabled(edited, egui::Button::new("Undo changes"));
            let button = button.on_disabled_hover_text(NO_CHANGES);
            undo = button.on_hover_text(UNDO).clicked();
        }
    });
    if undo {
        v.undone = Some(std::mem::replace(&mut v.now, v.before.clone()));
        v.wrong.clear();
        v.edited = false;
    }
    if redo && let Some(undone) = v.undone.take() {
        v.now = undone;
        v.check();
    }
    if save {
        // Another robot whose file is shared gets a copy of its own first.
        let file = crate::crew::own_file(session, options);
        match file.and_then(|file| write_file(&file, v)) {
            Ok(()) => {
                restart_keeping_notice(session, options);
                state.file.forget();
                state.seen = None;
                // Saved: nothing to keep for later.
                state.values = None;
            }
            Err(e) => {
                let e = format!("The robot's file was not changed: {e:#}");
                v.wrong.insert(String::new(), e);
            }
        }
    }
    mount
}

/// Starts the simulation again after the chosen robot's file changed. A
/// notice, such as that the robot got a file of its own, stays.
pub(crate) fn restart_keeping_notice(session: &mut Session, options: &Options) {
    let notice = session.notice.take();
    restart(session, options);
    if notice.is_some() {
        session.notice = notice;
    }
}

/// Names the other robots whose changes are not saved yet.
fn others(ui: &mut egui::Ui, kept: &HashMap<PathBuf, Values>) {
    if kept.is_empty() {
        return;
    }
    let mut names: Vec<_> = kept
        .keys()
        .map(|p| crate::library::id(p.as_path()))
        .collect();
    names.sort();
    ui.weak(format!(
        "Changes to {} are not saved yet. Choose that robot again to save them.",
        names.join(", ")
    ));
}

/// Writes the changed values into the robot's file.
fn write_file(path: &Path, v: &Values) -> anyhow::Result<()> {
    let text = std::fs::read_to_string(path)?;
    let text = match apply(&text, &v.before, &v.now, v.adding.as_deref()) {
        Ok(text) => text,
        Err(wrong) => {
            let first = wrong.into_values().next().unwrap_or_default();
            return Err(anyhow::Error::msg(first));
        }
    };
    write_atomic(path, text)?;
    Ok(())
}

/// The rows of one table of the robot's file.
struct Form<'a> {
    table: String,
    wrong: &'a Wrong,
    changed: bool,
    /// How angles show. The file keeps its own units.
    angles: Angles,
    /// Whether each of an arm's joints slides, in the order of its model.
    slides: &'a [bool],
}

impl Form<'_> {
    /// The name of a value, red when it cannot be so. Returns why not.
    fn name(&self, ui: &mut egui::Ui, field: &Field) -> Option<String> {
        let wrong = self.wrong.get(&format!("{}.{}", self.table, field.key));
        let mut text = RichText::new(field.name);
        if wrong.is_some() {
            text = text.color(ui.visuals().error_fg_color);
        }
        ui.label(text).on_hover_text(field.about);
        wrong.cloned()
    }

    /// One value to drag or type. Angles show in the chosen unit.
    fn value(&self, ui: &mut egui::Ui, field: &Field, v: &mut f64) -> egui::Response {
        let radians = matches!(field.unit, RAD | RAD_S);
        if field.unit != DEG && !radians {
            return ui.add(drag(v, field, None));
        }
        let degrees = if radians { v.to_degrees() } else { *v };
        let mut shown = self.angles.show(degrees);
        let response = ui.add(drag(&mut shown, field, Some(self.angles)));
        if response.changed() {
            let degrees = self.angles.take(shown);
            *v = if radians {
                degrees.to_radians()
            } else {
                degrees
            };
        }
        response
    }

    fn number(&mut self, ui: &mut egui::Ui, field: &Field, v: &mut f64) {
        let wrong = self.name(ui, field);
        let shown = self.value(ui, field, v);
        self.changed |= shown.on_hover_text(field.about).changed();
        end(ui, wrong);
    }

    fn numbers(&mut self, ui: &mut egui::Ui, field: &Field, values: &mut [f64]) {
        let wrong = self.name(ui, field);
        ui.horizontal_wrapped(|ui| {
            for v in values.iter_mut() {
                let shown = self.value(ui, field, v);
                self.changed |= shown.on_hover_text(field.about).changed();
            }
        });
        end(ui, wrong);
    }

    /// An arm's joint positions: angles for joints that turn, and metres for
    /// joints that slide. Joints that the model does not have show as the
    /// file has them.
    fn joints(&mut self, ui: &mut egui::Ui, field: &Field, values: &mut [f64]) {
        let wrong = self.name(ui, field);
        ui.horizontal_wrapped(|ui| {
            for (k, v) in values.iter_mut().enumerate() {
                let shown = match self.slides.get(k) {
                    Some(true) => ui.add(drag(v, &HOME_SLIDE, None)),
                    Some(false) => self.value(ui, &HOME_TURN, v),
                    None => ui.add(drag(v, field, None)),
                };
                self.changed |= shown.on_hover_text(field.about).changed();
            }
        });
        end(ui, wrong);
    }

    fn whole(&mut self, ui: &mut egui::Ui, field: &Field, v: &mut usize) {
        let wrong = self.name(ui, field);
        let drag = egui::DragValue::new(v)
            .range(field.min..=field.max)
            .clamp_existing_to_range(false)
            .suffix(field.unit);
        self.changed |= ui.add(drag).on_hover_text(field.about).changed();
        end(ui, wrong);
    }

    fn flag(&mut self, ui: &mut egui::Ui, field: &Field, v: &mut bool) {
        let wrong = self.name(ui, field);
        self.changed |= ui.checkbox(v, "").on_hover_text(field.about).changed();
        end(ui, wrong);
    }

    fn camera(&mut self, ui: &mut egui::Ui, c: &mut Camera) {
        self.numbers(ui, &POSITION, &mut c.position);
        self.number(ui, &TILT, &mut c.tilt);
        self.number(ui, &VIEW_WIDTH, &mut c.fov);
        // A colour camera, such as a webcam, measures no depth.
        let range = if c.depth { &DEPTH_RANGE } else { &SIGHT_RANGE };
        self.number(ui, range, &mut c.range);
    }

    fn drive(&mut self, ui: &mut egui::Ui, drive: &mut Drive) {
        let wrong = self.name(ui, &DRIVE);
        let before = *drive;
        egui::ComboBox::from_id_salt("drive")
            .selected_text(drive_name(before))
            .show_ui(ui, |ui| {
                for d in Drive::ALL {
                    ui.selectable_value(drive, d, drive_name(d));
                }
            })
            .response
            .on_hover_text(DRIVE.about);
        self.changed |= *drive != before;
        end(ui, wrong);
    }
}

/// Ends a row, and shows below it why its value cannot be so.
fn end(ui: &mut egui::Ui, wrong: Option<String>) {
    ui.end_row();
    if let Some(wrong) = wrong {
        let red = ui.visuals().error_fg_color;
        ui.label("");
        ui.colored_label(red, wrong);
        ui.end_row();
    }
}

/// A number to drag or type. A value in the file outside the field's range
/// stays as it is until it is changed, so it does not count as a change.
/// With `angles`, it is an angle shown in that unit.
fn drag<'a>(v: &'a mut f64, field: &Field, angles: Option<Angles>) -> egui::DragValue<'a> {
    // The limits of angles that the file has in radians are in radians.
    let radians = matches!(field.unit, RAD | RAD_S);
    let degrees = |x: f64| if radians { x.to_degrees() } else { x };
    // Angles move by at least a tenth of a degree, so that 0° does not crawl.
    let (least, range, unit) = match angles {
        Some(a) => {
            let unit = match (field.unit, a) {
                (RAD_S, Angles::Degrees) => "°/s",
                (RAD_S, Angles::Radians) => " rad/s",
                _ => a.unit(),
            };
            let range = a.show(degrees(field.min))..=a.show(degrees(field.max));
            (a.show(0.1), range, unit)
        }
        None => (0.001, field.min..=field.max, field.unit),
    };
    let speed = (v.abs() * 0.005).max(least);
    egui::DragValue::new(v)
        .speed(speed)
        .range(range)
        .clamp_existing_to_range(false)
        .max_decimals(4)
        .suffix(unit)
}

fn drive_name(drive: Drive) -> &'static str {
    match drive {
        Drive::Differential => "Two driven wheels",
        Drive::Omni => "Mecanum or swerve",
        Drive::Car => "Car (steers)",
        Drive::Tracks => "Tracks",
        Drive::Boat => "Boat",
    }
}

/// A few rows under a title that folds them away.
fn section(ui: &mut egui::Ui, title: &str, add: impl FnOnce(&mut egui::Ui)) {
    egui::CollapsingHeader::new(RichText::new(title).strong())
        .default_open(true)
        .show(ui, |ui| {
            egui::Grid::new((title, "values"))
                .num_columns(2)
                .striped(true)
                .show(ui, add);
        });
}

/// A row with a value that this window does not change.
fn read_only(ui: &mut egui::Ui, name: &str, value: &str, about: &str) {
    ui.label(name).on_hover_text(about);
    ui.weak(value).on_hover_text(IN_FILE);
    ui.end_row();
}

/// The robot's values, to change. Returns whether one changed.
fn fields(
    ui: &mut egui::Ui,
    cfg: &mut RobotConfig,
    wrong: &Wrong,
    angles: Angles,
    slides: &[bool],
) -> bool {
    let mut form = Form {
        table: String::new(),
        wrong,
        changed: false,
        angles,
        slides,
    };
    let kind = match cfg.kind {
        RobotKind::Mobile(_) => "Wheeled robot",
        RobotKind::Drone(_) => "Drone",
        RobotKind::Legged(_) => "Walking robot",
        RobotKind::Arm(_) => "Arm",
    };
    section(ui, "Robot", |ui| {
        read_only(ui, "Name", &cfg.name, NAME);
        read_only(ui, "Kind", kind, KIND);
    });
    match &mut cfg.kind {
        RobotKind::Mobile(m) => {
            form.table = "type.mobile".into();
            section(ui, "Body", |ui| {
                form.drive(ui, &mut m.drive);
                form.numbers(ui, &SIZE, &mut m.size);
                form.number(ui, &MASS, &mut m.mass);
                form.number(ui, &WHEEL_RADIUS, &mut m.wheel_radius);
                form.number(ui, &TRACK, &mut m.track);
                match m.drive {
                    Drive::Car => {
                        form.number(ui, &WHEELBASE, &mut m.wheelbase);
                        form.number(ui, &MAX_STEER, &mut m.max_steer);
                    }
                    Drive::Tracks => form.number(ui, &TRACK_SLIP, &mut m.track_slip),
                    _ => {}
                }
            });
            section(ui, "Speeds", |ui| {
                form.number(ui, &MAX_SPEED, &mut m.max_speed);
                form.number(ui, &MAX_ACCEL, &mut m.max_accel);
                form.number(ui, &MAX_TURN, &mut m.max_turn);
                form.number(ui, &MAX_SLOPE, &mut m.max_slope);
                form.number(ui, &KEEP_CLEAR, &mut m.keep_clear);
            });
            sensors(
                ui,
                &mut form,
                "type.mobile",
                &mut m.lidars,
                &mut m.cameras,
                &mut m.lidars_3d,
                &mut m.thermals,
            );
        }
        RobotKind::Drone(d) => {
            form.table = "type.drone".into();
            section(ui, "Body", |ui| {
                form.number(ui, &MASS, &mut d.mass);
                form.number(ui, &ARM_LENGTH, &mut d.arm_length);
                form.number(ui, &ROTOR_RADIUS, &mut d.rotor_radius);
                form.number(ui, &MAX_THRUST, &mut d.max_thrust);
                form.number(ui, &MOTOR_LAG, &mut d.motor_lag);
            });
            section(ui, "Speeds", |ui| {
                form.number(ui, &MAX_SPEED, &mut d.max_speed);
                form.number(ui, &MAX_CLIMB, &mut d.max_climb);
                form.number(ui, &MAX_ACCEL, &mut d.max_accel);
                form.number(ui, &CRUISE, &mut d.cruise_height);
            });
            sensors(
                ui,
                &mut form,
                "type.drone",
                &mut d.lidars,
                &mut d.cameras,
                &mut d.lidars_3d,
                &mut d.thermals,
            );
        }
        RobotKind::Legged(l) => {
            form.table = "type.legged".into();
            section(ui, "Body", |ui| {
                form.numbers(ui, &STANDING, &mut l.size);
                form.number(ui, &MASS, &mut l.mass);
            });
            section(ui, "Speeds", |ui| {
                form.number(ui, &MAX_SPEED, &mut l.max_speed);
                form.number(ui, &MAX_ACCEL, &mut l.max_accel);
                form.number(ui, &MAX_TURN, &mut l.max_turn);
                form.number(ui, &MAX_SIDEWAYS, &mut l.max_sideways);
                form.flag(ui, &PLAN_SIDEWAYS, &mut l.plan_sideways);
                form.number(ui, &MAX_SLOPE, &mut l.max_slope);
                form.number(ui, &KEEP_CLEAR, &mut l.keep_clear);
            });
            sensors(
                ui,
                &mut form,
                "type.legged",
                &mut l.lidars,
                &mut l.cameras,
                &mut l.lidars_3d,
                &mut l.thermals,
            );
        }
        RobotKind::Arm(a) => {
            form.table = "type.arm".into();
            section(ui, "Arm", |ui| {
                read_only(ui, "Model", &a.urdf.display().to_string(), MODEL);
                read_only(ui, "Tool link", &a.tool_link, TOOL_LINK);
                form.number(ui, &ARM_SPEED, &mut a.speed);
                form.joints(ui, &HOME, &mut a.home);
                form.numbers(ui, &TOOL_OFFSET, &mut a.tool_offset);
            });
            if let Some(g) = &mut a.gripper {
                form.table = "type.arm.gripper".into();
                section(ui, "Gripper", |ui| form.number(ui, &REACH, &mut g.reach));
            }
            match a.cameras.as_mut_slice() {
                [] => {}
                [c] => {
                    form.table = "type.arm.camera".into();
                    section(ui, "Camera", |ui| form.camera(ui, c));
                }
                many => several(ui, "Cameras", many.iter().map(|c| (&*c.name, c.position))),
            }
        }
    }
    form.changed
}

/// The sensors of a robot that moves, as its file has them. Kinds that it
/// has several of are only shown: their file changes them.
fn sensors(
    ui: &mut egui::Ui,
    form: &mut Form<'_>,
    base: &str,
    lidars: &mut [Lidar],
    cameras: &mut [Camera],
    lidars_3d: &mut [Lidar3d],
    thermals: &mut [Camera],
) {
    match lidars {
        [] => {}
        [l] => {
            form.table = format!("{base}.lidar");
            section(ui, "Laser scanner", |ui| {
                form.numbers(ui, &POSITION, &mut l.position);
                form.number(ui, &RANGE, &mut l.range);
                form.number(ui, &MIN_RANGE, &mut l.min_range);
                form.whole(ui, &RAYS, &mut l.rays);
                form.number(ui, &SCAN_WIDTH, &mut l.fov);
                form.number(ui, &NOISE, &mut l.noise);
            });
        }
        many => several(
            ui,
            "Laser scanners",
            many.iter().map(|l| (&*l.name, l.position)),
        ),
    }
    match cameras {
        [] => {}
        [c] => {
            form.table = format!("{base}.camera");
            section(ui, "Camera", |ui| form.camera(ui, c));
        }
        many => several(ui, "Cameras", many.iter().map(|c| (&*c.name, c.position))),
    }
    match lidars_3d {
        [] => {}
        [l] => {
            form.table = format!("{base}.lidar_3d");
            section(ui, "3D lidar", |ui| {
                form.numbers(ui, &POSITION, &mut l.position);
                form.number(ui, &RANGE, &mut l.range);
                form.number(ui, &MIN_RANGE, &mut l.min_range);
                form.number(ui, &SCAN_WIDTH, &mut l.fov);
                form.number(ui, &NOISE, &mut l.noise);
            });
        }
        many => several(ui, "3D lidars", many.iter().map(|l| (&*l.name, l.position))),
    }
    match thermals {
        [] => {}
        [c] => {
            form.table = format!("{base}.thermal");
            section(ui, "Thermal camera", |ui| {
                form.numbers(ui, &POSITION, &mut c.position);
                form.number(ui, &TILT, &mut c.tilt);
            });
        }
        many => several(
            ui,
            "Thermal cameras",
            many.iter().map(|c| (&*c.name, c.position)),
        ),
    }
}

/// Several sensors of one kind: where each is. Only the robot's file changes
/// them.
fn several<'a>(ui: &mut egui::Ui, title: &str, all: impl Iterator<Item = (&'a str, [f64; 3])>) {
    section(ui, title, |ui| {
        for (name, [x, y, z]) in all {
            read_only(ui, name, &format!("at [{x}, {y}, {z}]"), SEVERAL);
        }
    });
}

/// One value in the robot's file: its table, its key and its text.
#[derive(PartialEq)]
struct Entry {
    table: String,
    key: &'static str,
    value: String,
}

#[derive(Default)]
struct Entries(Vec<Entry>);

impl Entries {
    fn put(&mut self, table: &str, key: &'static str, value: String) {
        self.0.push(Entry {
            table: table.to_owned(),
            key,
            value,
        });
    }

    /// Only kinds that the robot has one of: the window changes no others.
    fn sensors(
        &mut self,
        t: &str,
        lidars: &[Lidar],
        cameras: &[Camera],
        lidars_3d: &[Lidar3d],
        thermals: &[Camera],
    ) {
        if let [l] = lidars {
            let t = format!("{t}.lidar");
            self.put(&t, "position", list(&l.position));
            self.put(&t, "range", num(l.range));
            self.put(&t, "min_range", num(l.min_range));
            self.put(&t, "rays", l.rays.to_string());
            self.put(&t, "fov", num(l.fov));
            self.put(&t, "noise", num(l.noise));
        }
        if let [c] = cameras {
            self.camera(&format!("{t}.camera"), c);
        }
        if let [l] = lidars_3d {
            let t = format!("{t}.lidar_3d");
            self.put(&t, "position", list(&l.position));
            self.put(&t, "range", num(l.range));
            self.put(&t, "min_range", num(l.min_range));
            self.put(&t, "noise", num(l.noise));
        }
        if let [c] = thermals {
            let t = format!("{t}.thermal");
            self.put(&t, "position", list(&c.position));
            self.put(&t, "tilt", num(c.tilt));
        }
    }

    /// The arm that a robot carries, in its table `t`.
    fn carried(&mut self, t: &str, a: &Arm) {
        self.put(t, "mount", list(&a.mount));
        self.put(t, "mount_yaw", num(a.mount_yaw));
        self.put(t, "speed", num(a.speed));
        self.put(t, "home", list(&a.home));
    }

    fn camera(&mut self, t: &str, c: &Camera) {
        self.put(t, "position", list(&c.position));
        self.put(t, "tilt", num(c.tilt));
        self.put(t, "fov", num(c.fov));
        self.put(t, "range", num(c.range));
    }
}

/// Every value that the window changes, as the robot's file would have it.
fn entries(cfg: &RobotConfig) -> Vec<Entry> {
    let mut all = Entries::default();
    match &cfg.kind {
        RobotKind::Mobile(m) => {
            let t = "type.mobile";
            all.put(t, "drive", format!("\"{}\"", m.drive.name()));
            all.put(t, "size", list(&m.size));
            all.put(t, "mass", num(m.mass));
            all.put(t, "wheel_radius", num(m.wheel_radius));
            all.put(t, "track", num(m.track));
            all.put(t, "wheelbase", num(m.wheelbase));
            all.put(t, "max_steer", num(m.max_steer));
            all.put(t, "track_slip", num(m.track_slip));
            all.put(t, "max_speed", num(m.max_speed));
            all.put(t, "max_accel", num(m.max_accel));
            all.put(t, "max_turn", num(m.max_turn));
            all.put(t, "max_slope", num(m.max_slope));
            all.put(t, "keep_clear", num(m.keep_clear));
            all.sensors(t, &m.lidars, &m.cameras, &m.lidars_3d, &m.thermals);
            if let Some(a) = &m.arm {
                all.carried("type.mobile.arm", a);
            }
        }
        RobotKind::Drone(d) => {
            let t = "type.drone";
            all.put(t, "mass", num(d.mass));
            all.put(t, "arm_length", num(d.arm_length));
            all.put(t, "rotor_radius", num(d.rotor_radius));
            all.put(t, "max_thrust", num(d.max_thrust));
            all.put(t, "motor_lag", num(d.motor_lag));
            all.put(t, "max_speed", num(d.max_speed));
            all.put(t, "max_climb", num(d.max_climb));
            all.put(t, "max_accel", num(d.max_accel));
            all.put(t, "cruise_height", num(d.cruise_height));
            all.sensors(t, &d.lidars, &d.cameras, &d.lidars_3d, &d.thermals);
        }
        RobotKind::Legged(l) => {
            let t = "type.legged";
            all.put(t, "size", list(&l.size));
            all.put(t, "mass", num(l.mass));
            all.put(t, "max_speed", num(l.max_speed));
            all.put(t, "max_accel", num(l.max_accel));
            all.put(t, "max_turn", num(l.max_turn));
            all.put(t, "max_sideways", num(l.max_sideways));
            all.put(t, "plan_sideways", l.plan_sideways.to_string());
            all.put(t, "max_slope", num(l.max_slope));
            all.put(t, "keep_clear", num(l.keep_clear));
            all.sensors(t, &l.lidars, &l.cameras, &l.lidars_3d, &l.thermals);
            if let Some(a) = &l.arm {
                all.carried("type.legged.arm", a);
            }
        }
        RobotKind::Arm(a) => {
            let t = "type.arm";
            all.put(t, "speed", num(a.speed));
            all.put(t, "home", list(&a.home));
            all.put(t, "tool_offset", list(&a.tool_offset));
            if let Some(g) = &a.gripper {
                all.put("type.arm.gripper", "reach", num(g.reach));
            }
            if let [c] = a.cameras.as_slice() {
                all.camera("type.arm.camera", c);
            }
        }
    }
    all.0
}

/// A number as the robot's file has it.
fn num(v: f64) -> String {
    let v = (v * 1e6).round() / 1e6;
    format!("{v:?}")
}

fn list(values: &[f64]) -> String {
    let all: Vec<String> = values.iter().copied().map(num).collect();
    format!("[{}]", all.join(", "))
}

/// One change to the robot's file, and the values it is for.
struct Write {
    table: String,
    key: String,
    value: String,
    ids: Vec<String>,
}

/// The robot file's text with the values of `now` where they differ from
/// those of `before`, or what is wrong with those that cannot be so.
/// `adding`: the table of an arm that `now` carries and `before` does not.
fn apply(
    text: &str,
    before: &RobotConfig,
    now: &RobotConfig,
    adding: Option<&str>,
) -> Result<String, Wrong> {
    let whole = |e: anyhow::Error| Wrong::from([(String::new(), format!("{e:#}"))]);
    let text = arm_changed(text, before, now, adding).map_err(whole)?;
    let text = text.as_str();
    let old = entries(before);
    let mut writes: Vec<Write> = Vec::new();
    for new in &entries(now) {
        if old.contains(new) {
            continue;
        }
        let id = format!("{}.{}", new.table, new.key);
        let head = format!("[{}]", new.table);
        let own_table = text.lines().any(|l| l.trim() == head);
        // A sensor written on one line, `lidar = { … }`, is written again
        // whole.
        let sensor = new.table.matches('.').count() >= 2 && !own_table;
        let (table, key, value) = match new.table.rsplit_once('.') {
            Some((table, key)) if sensor => {
                let Some(value) = inline(now, key) else {
                    continue;
                };
                (table.to_owned(), key.to_owned(), value)
            }
            _ => (new.table.clone(), new.key.to_owned(), new.value.clone()),
        };
        let same = |w: &Write| w.table == table && w.key == key;
        match writes.iter().position(same) {
            Some(i) => writes[i].ids.push(id),
            None => writes.push(Write {
                table,
                key,
                value,
                ids: vec![id],
            }),
        }
    }
    // One change may need another first, as more thrust for more mass.
    let mut text = text.to_owned();
    let mut wrong = Wrong::new();
    loop {
        let mut done = false;
        wrong.clear();
        writes.retain(|w| match set(&text, &w.table, &w.key, &w.value) {
            Ok(new) => {
                text = new;
                done = true;
                false
            }
            Err(e) => {
                for id in &w.ids {
                    wrong.insert(id.clone(), format!("{e:#}"));
                }
                true
            }
        });
        if !done || writes.is_empty() {
            break;
        }
    }
    if wrong.is_empty() {
        Ok(text)
    } else {
        Err(wrong)
    }
}

/// The robot file's text with the arm that a robot carries taken off, put
/// on, or changed for another, as `before` and `now` have it. The arm's
/// values are written after this, as the others are.
fn arm_changed(
    text: &str,
    before: &RobotConfig,
    now: &RobotConfig,
    adding: Option<&str>,
) -> anyhow::Result<String> {
    let model = |cfg: &RobotConfig| cfg.carried_arm().map(|a| a.urdf.clone());
    let (old, new) = (model(before), model(now));
    let Some(table) = carrier(now).filter(|_| old != new) else {
        return Ok(text.to_owned());
    };
    let mut text = text.to_owned();
    if old.is_some() {
        text = RobotConfig::remove(&text, table, "arm")?;
    }
    if new.is_some() {
        let unknown = "the arm to add is not known; add it again";
        let block = anyhow::Context::context(adding, unknown)?;
        text = with_arm(&text, block);
        RobotConfig::parse(&text)?;
    }
    Ok(text)
}

/// The table of a robot that can carry an arm: wheeled and walking robots.
pub(crate) fn carrier(cfg: &RobotConfig) -> Option<&'static str> {
    match cfg.kind {
        RobotKind::Mobile(_) => Some("type.mobile"),
        RobotKind::Legged(_) => Some("type.legged"),
        RobotKind::Drone(_) | RobotKind::Arm(_) => None,
    }
}

/// Where the arm that a wheeled or walking robot carries is kept.
fn carried_mut(cfg: &mut RobotConfig) -> Option<&mut Option<Arm>> {
    match &mut cfg.kind {
        RobotKind::Mobile(m) => Some(&mut m.arm),
        RobotKind::Legged(l) => Some(&mut l.arm),
        RobotKind::Drone(_) | RobotKind::Arm(_) => None,
    }
}

/// Whether a sensor of the robot sits on a link of its arm.
fn sensors_on_arm(cfg: &RobotConfig) -> bool {
    any_on(cfg.cameras())
        || any_on(cfg.thermals())
        || any_on(cfg.lidars())
        || any_on(cfg.lidars_3d())
        || any_on(cfg.ranges())
}

fn any_on<T: Sensor>(all: &[T]) -> bool {
    all.iter().any(|s| s.on().is_some())
}

/// A robot file's text with an arm's table at its end.
fn with_arm(text: &str, block: &str) -> String {
    format!("{}\n\n{}\n", text.trim_end(), block.trim())
}

/// The arm section of a wheeled or walking robot: the arm it carries, where
/// it sits and how fast it moves, or a menu to add one from the library.
/// Returns whether a value changed.
fn carried(
    ui: &mut egui::Ui,
    v: &mut Values,
    arms: &mut Option<Arms>,
    robots: &[PathBuf],
    robot: &Path,
    angles: Angles,
    slides: &[bool],
) -> bool {
    let Some(table) = carrier(&v.now) else {
        return false;
    };
    let in_use = sensors_on_arm(&v.now);
    let mut form = Form {
        table: format!("{table}.arm"),
        wrong: &v.wrong,
        changed: false,
        angles,
        slides,
    };
    let (mut remove, mut picked) = (false, None);
    let Some(slot) = carried_mut(&mut v.now) else {
        return false;
    };
    match slot.as_mut() {
        Some(a) => {
            section(ui, "Arm", |ui| {
                let model = a.urdf.display().to_string();
                read_only(ui, "Model", &model, SHARED_MODEL);
                read_only(ui, "Tool link", &a.tool_link, TOOL_LINK);
                form.numbers(ui, &MOUNT, &mut a.mount);
                form.number(ui, &MOUNT_YAW, &mut a.mount_yaw);
                form.number(ui, &ARM_SPEED, &mut a.speed);
                form.joints(ui, &HOME, &mut a.home);
            });
            let button = ui.add_enabled(!in_use, egui::Button::new("Remove the arm"));
            let button = button.on_disabled_hover_text(ARM_IN_USE);
            remove = button.on_hover_text(REMOVE_ARM).clicked();
        }
        None => {
            ui.label(RichText::new("Arm").strong());
            ui.weak(CARRIES);
            ui.menu_button("Add an arm…", |ui| {
                let all = arm_list(arms, robots);
                if all.is_empty() {
                    ui.label(NO_ARMS);
                }
                for (name, file) in all {
                    let pick = ui.button(name.as_str());
                    if pick.on_hover_text(file.display().to_string()).clicked() {
                        picked = Some(file.clone());
                        ui.close();
                    }
                }
            })
            .response
            .on_hover_text(ADD_ARM);
        }
    }
    let mut changed = form.changed;
    if remove {
        *slot = None;
        changed = true;
    }
    if let Some(file) = picked {
        match add_arm(v, &file, robot) {
            Ok(()) => changed = true,
            Err(e) => {
                let e = format!("That arm cannot be added: {e:#}");
                v.wrong.insert(String::new(), e);
            }
        }
    }
    changed
}

/// The arm robots of the library, by name. They are looked for when the
/// list is first shown, and again when robots were added or removed.
pub(crate) fn arm_list<'a>(
    arms: &'a mut Option<Arms>,
    robots: &[PathBuf],
) -> &'a [(String, PathBuf)] {
    let known = arms.as_ref().map(|(count, _)| *count);
    if known != Some(robots.len()) {
        let found = robots.iter().filter_map(|f| arm_robot(f.as_path()));
        *arms = Some((robots.len(), found.collect()));
    }
    match arms {
        Some((_, all)) => all.as_slice(),
        None => &[],
    }
}

/// The name of the robot of `file`, if it is an arm.
fn arm_robot(file: &Path) -> Option<(String, PathBuf)> {
    let cfg = RobotConfig::parse(&std::fs::read_to_string(file).ok()?).ok()?;
    let arm = matches!(cfg.kind, RobotKind::Arm(_));
    arm.then(|| (cfg.name, file.to_owned()))
}

/// Puts the arm of the arm robot of `source` on the robot of the window,
/// whose file is `robot`: at the top of its front, turned as the robot. The
/// arm's table is copied with its notes, and its model is the arm robot's,
/// where it is.
fn add_arm(v: &mut Values, source: &Path, robot: &Path) -> anyhow::Result<()> {
    let only = "only wheeled and walking robots carry an arm";
    let table = anyhow::Context::context(carrier(&v.now), only)?;
    let text = std::fs::read_to_string(source)?;
    let from = source.parent().unwrap_or(Path::new("."));
    let to = robot.parent().unwrap_or(Path::new("."));
    let moved = |old: &str| path_text(&relative(to, &from.join(old)));
    let block = arm_table(&text, table, moved);
    // It must be right in the robot's own file, as it will be written.
    let mine = RobotConfig::remove(&std::fs::read_to_string(robot)?, table, "arm")?;
    let cfg = RobotConfig::parse(&with_arm(&mine, &block))?;
    let arm = cfg.carried_arm().cloned();
    let mut arm = anyhow::Context::context(arm, "the file has no arm")?;
    arm.mount = arm_place(&v.now);
    arm.mount_yaw = 0.0;
    if let Some(slot) = carried_mut(&mut v.now) {
        *slot = Some(arm);
    }
    v.adding = Some(block);
    Ok(())
}

/// Where a new arm sits: on the middle of the back of a robot that walks,
/// as a Unitree Go2 carries its D1, where its weight is between the legs;
/// at the top of the front of others, where it reaches ahead. It stands on
/// the body of the robot's 3D model, where it has one: the height in its
/// file is of the whole robot.
pub(crate) fn arm_place(cfg: &RobotConfig) -> [f64; 3] {
    let walks = matches!(cfg.kind, RobotKind::Legged(_));
    let [x, top] = match crate::fit::body(cfg) {
        Some([_, top, _]) if walks => [0.0, top],
        Some([front, top, _]) => [round(front / 2.0), top],
        None => return [0.0; 3],
    };
    let top = robo_sim::body_top(cfg, [x, 0.0]).unwrap_or(top);
    [x, 0.0, round(top)]
}

/// To the centimetre.
fn round(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

/// The arm's tables in an arm robot's file, `text`, as a robot whose table
/// is `table` carries it: `[type.arm]` becomes `[type.mobile.arm]`, say,
/// and the tables under it come along with their notes. Paths, of the
/// model and of tools, are what `path` makes of the old ones. Cameras stay
/// behind: a robot's cameras sit on the arm with `on`.
pub(crate) fn arm_table(text: &str, table: &str, path: impl Fn(&str) -> String) -> String {
    let mut out: Vec<String> = Vec::new();
    let (mut inside, mut open) = (false, 0);
    for line in text.lines() {
        // The rest of a camera's value that spans lines.
        if open > 0 {
            open += depth(line);
            continue;
        }
        let code = split_note(line).0.trim();
        if code.starts_with('[') {
            let name = code.trim_matches(['[', ']']).trim();
            let arm = name == "type.arm" || name.starts_with("type.arm.");
            let camera = name == "type.arm.camera" || name.starts_with("type.arm.camera.");
            inside = arm && !camera;
            if inside {
                out.push(line.replacen("type.arm", &format!("{table}.arm"), 1));
            }
            continue;
        }
        if !inside {
            continue;
        }
        let key = code.split('=').next().unwrap_or_default().trim();
        if code.contains('=') && key == "camera" {
            open = depth(line);
            continue;
        }
        let file = matches!(key, "urdf" | "model");
        match quoted(code).filter(|_| file) {
            Some(old) => out.push(format!("{key} = {:?}", path(old))),
            None => out.push(line.to_owned()),
        }
    }
    let text = out.join("\n");
    text.trim().to_owned()
}

/// The text in quotes after `=` on a line of TOML.
fn quoted(code: &str) -> Option<&str> {
    let value = code.split_once('=')?.1.trim();
    let quote = value.chars().next().filter(|c| matches!(*c, '"' | '\''))?;
    value[1..].split(quote).next()
}

/// `to` as a path from the folder `from`, with `..` where needed. A path
/// that has nothing in common with `from`, such as on another drive, stays
/// whole.
pub(crate) fn relative(from: &Path, to: &Path) -> PathBuf {
    let a: Vec<_> = from.components().collect();
    let b: Vec<_> = to.components().collect();
    let same = a.iter().zip(&b).take_while(|(x, y)| x == y).count();
    if same == 0 {
        return to.to_owned();
    }
    let mut out = PathBuf::new();
    for _ in same..a.len() {
        out.push("..");
    }
    for part in &b[same..] {
        out.push(part);
    }
    out
}

/// A path as the robot's file has it: with / on every system.
pub(crate) fn path_text(path: &Path) -> String {
    path.to_string_lossy().replace('\\', "/")
}

/// A sensor's whole value, as one line of the robot's file.
fn inline(cfg: &RobotConfig, sensor: &str) -> Option<String> {
    match sensor {
        "lidar" => only(cfg.lidars()).map(lidar_text),
        "camera" => only(cfg.cameras()).map(|c| camera_text(c, "camera")),
        "lidar_3d" => only(cfg.lidars_3d()).map(lidar_3d_text),
        "thermal" => only(cfg.thermals()).map(|c| camera_text(c, "thermal")),
        "gripper" => match &cfg.kind {
            RobotKind::Arm(a) => a.gripper.as_ref().map(gripper_text),
            _ => None,
        },
        _ => None,
    }
}

fn lidar_text(l: &Lidar) -> String {
    let mut parts = vec![
        format!("position = {}", list(&l.position)),
        format!("rays = {}", l.rays),
        format!("min_range = {}", num(l.min_range)),
        format!("range = {}", num(l.range)),
        format!("noise = {}", num(l.noise)),
    ];
    if l.fov != 360.0 {
        parts.push(format!("fov = {}", num(l.fov)));
    }
    if !l.spinning {
        parts.push("spinning = false".to_owned());
    }
    parts.extend(on_text(l.on.as_deref()));
    parts.extend(told_apart(l, "lidar"));
    format!("{{ {} }}", parts.join(", "))
}

/// The only sensor of a kind. The window changes no kind with several.
pub(crate) fn only<T>(all: &[T]) -> Option<&T> {
    match all {
        [one] => Some(one),
        _ => None,
    }
}

/// What tells a sensor from others of its kind, where its file sets it.
/// `usual`: the name of one alone of its kind.
pub(crate) fn told_apart(s: &impl Sensor, usual: &str) -> Vec<String> {
    let mut parts = Vec::new();
    if s.name() != usual {
        parts.push(format!("name = {:?}", s.name()));
    }
    if !s.connected() {
        parts.push("connected = false".to_owned());
    }
    if !s.own_topic().is_empty() {
        parts.push(format!("topic = {:?}", s.own_topic()));
    }
    parts
}

fn camera_text(c: &Camera, usual: &str) -> String {
    let [w, h] = c.size;
    let mut parts = vec![
        format!("position = {}", list(&c.position)),
        format!("tilt = {}", num(c.tilt)),
        format!("fov = {}", num(c.fov)),
        format!("size = [{w}, {h}]"),
        format!("range = {}", num(c.range)),
    ];
    // A colour camera, such as a webcam, measures no depth, so cannot scan.
    if c.depth {
        parts.push(format!("scan = {}", c.scan));
    } else {
        parts.push("depth = false".to_owned());
    }
    if c.yaw != 0.0 {
        parts.push(format!("yaw = {}", num(c.yaw)));
    }
    parts.extend(on_text(c.on.as_deref()));
    parts.extend(told_apart(c, usual));
    format!("{{ {} }}", parts.join(", "))
}

fn lidar_3d_text(l: &Lidar3d) -> String {
    let mut parts = vec![
        format!("position = {}", list(&l.position)),
        format!("channels = {}, rays = {}", l.channels, l.rays),
        format!("spread = {}", list(&l.spread)),
        format!("min_range = {}", num(l.min_range)),
        format!("range = {}", num(l.range)),
        format!("noise = {}", num(l.noise)),
    ];
    if l.fov != 360.0 {
        parts.push(format!("fov = {}", num(l.fov)));
    }
    if l.scan {
        parts.push("scan = true".to_owned());
    }
    parts.extend(on_text(l.on.as_deref()));
    parts.extend(told_apart(l, "lidar_3d"));
    format!("{{ {} }}", parts.join(", "))
}

fn gripper_text(g: &Gripper) -> String {
    let joints: Vec<String> = g.joints.iter().map(|j| format!("{j:?}")).collect();
    let parts = [
        format!("joints = [{}]", joints.join(", ")),
        format!("open = {}", list(&g.open)),
        format!("closed = {}", list(&g.closed)),
        format!("reach = {}", num(g.reach)),
    ];
    format!("{{ {} }}", parts.join(", "))
}

/// Where `key` is in `[table]`: whether its value fits on its line, and the
/// note after it with the column that it starts at.
type Found = (bool, Option<(usize, String)>);

fn find(text: &str, table: &str, key: &str) -> Option<Found> {
    let head = format!("[{table}]");
    let mut inside = false;
    for line in text.lines() {
        let code = split_note(line).0.trim();
        if code.starts_with('[') {
            inside = code == head;
            continue;
        }
        let is_it = line.split('=').next().is_some_and(|k| k.trim() == key);
        if !inside || !line.contains('=') || !is_it {
            continue;
        }
        let (code, note) = split_note(line);
        let note = note.map(|n| (code.len(), n.to_owned()));
        return Some((depth(line) <= 0, note));
    }
    None
}

/// How many more brackets a line opens than it closes, outside of strings
/// and notes.
pub(crate) fn depth(line: &str) -> i32 {
    let mut open = 0;
    for (_, c) in code(line) {
        match c {
            '#' => break,
            '[' | '{' => open += 1,
            ']' | '}' => open -= 1,
            _ => {}
        }
    }
    open
}

/// The characters of a line that are not in a string, with where they are.
/// TOML has "strings" with \" in them, and 'literal strings'.
fn code(line: &str) -> Vec<(usize, char)> {
    let (mut out, mut quote, mut escaped) = (Vec::new(), None, false);
    for (i, c) in line.char_indices() {
        match quote {
            Some('"') if escaped => escaped = false,
            Some('"') if c == '\\' => escaped = true,
            Some(q) if c == q => quote = None,
            Some(_) => {}
            None if c == '"' || c == '\'' => quote = Some(c),
            None => out.push((i, c)),
        }
    }
    out
}

/// Puts `key = value` in place of a value of `[table]` that spans lines. It
/// does not take the key out first, as the robot's file may need it.
fn replace_lines(text: &str, table: &str, key: &str, value: &str) -> anyhow::Result<String> {
    let head = format!("[{table}]");
    let (mut inside, mut open, mut done) = (false, 0, false);
    let mut out: Vec<String> = Vec::new();
    for line in text.lines() {
        if open > 0 {
            open += depth(line);
            continue;
        }
        let code = split_note(line).0.trim();
        if code.starts_with('[') {
            inside = code == head;
        }
        let is_it = line.split('=').next().is_some_and(|k| k.trim() == key);
        if inside && !done && line.contains('=') && is_it {
            open = depth(line);
            done = true;
            out.push(format!("{key} = {value}"));
            continue;
        }
        out.push(line.to_owned());
    }
    let text = out.join("\n") + "\n";
    RobotConfig::parse(&text)?;
    Ok(text)
}

/// A line of the robot's file, and the note after `#` on it.
pub(crate) fn split_note(line: &str) -> (&str, Option<&str>) {
    match code(line).into_iter().find(|(_, c)| *c == '#') {
        Some((i, _)) => (&line[..i], Some(&line[i..])),
        None => (line, None),
    }
}

/// Puts `key = value` into `[table]` of a robot file's text, and keeps the
/// note after the old value where it was.
fn set(text: &str, table: &str, key: &str, value: &str) -> anyhow::Result<String> {
    match find(text, table, key) {
        Some((false, _)) => replace_lines(text, table, key, value),
        Some((true, Some((column, note)))) => {
            let used = key.len() + 3 + value.len();
            let gap = " ".repeat(column.saturating_sub(used).max(1));
            RobotConfig::change(text, table, key, &format!("{value}{gap}{note}"))
        }
        _ => RobotConfig::change(text, table, key, value),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn notes_and_brackets_in_strings_are_text() {
        let line = r#"name = "Bot #1 \"[\"" # the note"#;
        let code = r#"name = "Bot #1 \"[\"" "#;
        assert_eq!(split_note(line), (code, Some("# the note")));
        assert_eq!(split_note("urdf = 'a#b.urdf'"), ("urdf = 'a#b.urdf'", None));
        assert_eq!(depth("home = [  # '"), 1);
        assert_eq!(depth("size = [1, 2] # ]"), 0);
    }

    #[test]
    fn an_arm_is_put_on_a_robot_and_taken_off_again() -> anyhow::Result<()> {
        let amr = include_str!("../../../robots/amr.toml");
        let arm6 = include_str!("../../../robots/arm6.toml");
        let block = arm_table(arm6, "type.mobile", |old| format!("../arms/{old}"));
        assert!(block.starts_with("[type.mobile.arm]"), "{block}");
        assert!(block.contains("urdf = \"../arms/arm6.urdf\""), "{block}");
        assert!(block.contains("[type.mobile.arm.gripper]"), "{block}");
        assert!(block.contains("[[type.mobile.arm.tool]]"), "{block}");
        assert!(!block.contains("[type.arm"), "{block}");
        let before = RobotConfig::parse(amr)?;
        let mut now = before.clone();
        let carrying = RobotConfig::parse(&with_arm(amr, &block))?;
        let mut arm = carrying.carried_arm().cloned().expect("an arm");
        arm.mount = [0.1, 0.0, 0.3];
        *carried_mut(&mut now).expect("it can carry an arm") = Some(arm);
        let text = apply(amr, &before, &now, Some(block.as_str())).expect("written");
        assert!(text.contains("mount = [0.1, 0.0, 0.3]"), "{text}");
        let cfg = RobotConfig::parse(&text)?;
        let a = cfg.carried_arm().expect("the arm");
        assert_eq!((a.mount, a.mount_yaw), ([0.1, 0.0, 0.3], 0.0));
        assert_eq!(a.tool_link, "tool0");
        // Taken off, the robot carries none again.
        let text = apply(&text, &cfg, &before, None).expect("written");
        assert!(!text.contains("type.mobile.arm"), "{text}");
        assert!(RobotConfig::parse(&text)?.carried_arm().is_none());
        Ok(())
    }

    #[test]
    fn the_arms_model_is_found_from_the_robots_folder() {
        let data = Path::new("/data/robots");
        let d1 = relative(&data.join("go2"), &data.join("d1/d1.urdf"));
        assert_eq!(d1, Path::new("../d1/d1.urdf"));
        let arm6 = relative(data, &data.join("arm6.urdf"));
        assert_eq!(arm6, Path::new("arm6.urdf"));
        assert_eq!(path_text(Path::new("../d1/d1.urdf")), "../d1/d1.urdf");
        assert_eq!(quoted("urdf = 'a b.urdf' # note"), Some("a b.urdf"));
    }

    #[test]
    fn changes_not_saved_come_back_with_the_robot() {
        let name = format!("robo-sim-props-{}", std::process::id());
        let folder = std::env::temp_dir().join(name);
        std::fs::create_dir_all(&folder).unwrap();
        let amr = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots/amr.toml");
        let (a, b) = (folder.join("a.toml"), folder.join("b.toml"));
        std::fs::copy(&amr, &a).unwrap();
        std::fs::copy(&amr, &b).unwrap();
        let mut state = Working::default();
        state.load(&a);
        state.values.as_mut().unwrap().edited = true;
        // Another robot, then the window closed and opened again.
        state.load(&b);
        assert!(!state.values.as_ref().unwrap().edited);
        assert!(state.kept.contains_key(&a));
        state.seen = None;
        state.load(&a);
        let back = state.values.as_ref().unwrap().edited;
        assert!(back, "the changes are back");
        assert!(state.kept.is_empty());
        std::fs::remove_dir_all(&folder).unwrap();
    }
}
