//! The window that changes the robot's measures: its size, its speeds and
//! where its sensors sit. It writes them into the robot's file and keeps the
//! notes in it, so nobody has to edit it by hand.

use crate::files::write_atomic;
use crate::library::Angles;
use crate::panel::Files;
use crate::session::Session;
use crate::{Options, restart};
use bevy::prelude::*;
use bevy_egui::egui;
use egui::RichText;
use robo_msgs::{Camera, Drive, Gripper, Lidar, Lidar3d, RobotConfig, RobotKind, Sensor};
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
const STALE: &str = "The changes made here earlier were left out: the robot's file changed since.";
const SENSORS: &str = "To add or take away sensors, use Robot > Choose sensors… instead.";
const SEVERAL: &str = "It has several of these. Edit the robot's file to change them.";
const IN_FILE: &str =
    "This is only in the robot's file. Change it in any text editor, then load the robot again.";
const NAME: &str = "What the app calls this robot.";
const KIND: &str = "What sort of robot it is.";
const MODEL: &str = "The file with the arm's links and joints.";
const TOOL_LINK: &str = "The part of the arm that goals are for.";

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
            wheels: it can also move sideways.",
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
            the floor below the centre. Drones: from the centre. Arms: from the base.",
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

/// What is wrong with values, by where they are in the robot's file. The
/// empty key is for the whole file.
type Wrong = BTreeMap<String, String>;

/// The robot's file as it was read last.
type Seen = (PathBuf, Option<SystemTime>);

/// The window's copy of the robot's values.
#[derive(Default)]
pub struct Working {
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
}

/// The values as the robot's file has them, and as they are being changed.
struct Values {
    /// The robot's file, and when it was changed, as read.
    path: PathBuf,
    modified: Option<SystemTime>,
    before: RobotConfig,
    now: RobotConfig,
    wrong: Wrong,
    /// Whether `now` differs from `before`, as last checked.
    edited: bool,
    /// The changes that Undo changes took away, to bring them back.
    undone: Option<RobotConfig>,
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
    fn check(&mut self, path: &Path) {
        self.edited = entries(&self.before) != entries(&self.now);
        let checked = std::fs::read_to_string(path)
            .map_err(|e| Wrong::from([(String::new(), e.to_string())]))
            .and_then(|text| apply(&text, &self.before, &self.now));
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
        before: cfg.clone(),
        now: cfg,
        wrong: Wrong::new(),
        edited: false,
        undone: None,
    })
}

/// Takes away the laser scanner that a camera makes, which is not in the
/// robot's file.
fn forget_made_lidar(cfg: &mut RobotConfig) {
    let (lidars, cameras) = match &mut cfg.kind {
        RobotKind::Mobile(m) => (&mut m.lidars, &m.cameras),
        RobotKind::Drone(d) => (&mut d.lidars, &d.cameras),
        RobotKind::Legged(l) => (&mut l.lidars, &l.cameras),
        RobotKind::Arm(_) => return,
    };
    // Only one that is just as the camera makes it: a scanner of the file's
    // own at the camera's place stays.
    let made = match (lidars.as_slice(), cameras.iter().find(|c| c.scan)) {
        ([l], Some(c)) if c.scan => {
            let m = Lidar::from_camera(c);
            let numbers = [l.range, l.min_range, l.noise, l.fov];
            l.position == m.position
                && l.rays == m.rays
                && !l.spinning
                && numbers == [m.range, m.min_range, m.noise, m.fov]
        }
        _ => false,
    };
    if made {
        lidars.clear();
    }
}

/// The inside of the Robot properties window, which docks.
pub fn tab(
    InMut(ui): InMut<egui::Ui>,
    mut session: ResMut<Session>,
    options: Res<Options>,
    files: Res<Files>,
    mut state: Local<Working>,
    mut shown: Local<u64>,
) {
    // Read the file afresh when the window shows again.
    let pass = ui.ctx().cumulative_pass_nr();
    if pass > *shown + 1 {
        state.seen = None;
    }
    *shown = pass;
    contents(ui, &mut session, &options, &mut state, files.1.angles);
}

/// Angles show in the chosen unit.
fn contents(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &Options,
    state: &mut Working,
    angles: Angles,
) {
    if session.is_real() {
        ui.label("Disconnect the real robot first: this changes the robot's file.");
        return;
    }
    state.load(&options.robot);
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
        return;
    };
    ui.label(ABOUT);
    if fields(ui, &mut v.now, &v.wrong, angles, &slides) {
        v.check(&options.robot);
    }
    ui.add_space(4.0);
    ui.weak(SENSORS);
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
        save = button.on_hover_text(SAVE).clicked();
        if !edited && v.undone.is_some() {
            let button = ui.button("Bring the changes back");
            redo = button.on_hover_text(REDO).clicked();
        } else {
            let button = ui.add_enabled(edited, egui::Button::new("Undo changes"));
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
        v.check(&options.robot);
    }
    if save {
        match write_file(&options.robot, v) {
            Ok(()) => {
                restart(session, options);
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
    let text = match apply(&text, &v.before, &v.now) {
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
        self.number(ui, &DEPTH_RANGE, &mut c.range);
    }

    fn drive(&mut self, ui: &mut egui::Ui, drive: &mut Drive) {
        let wrong = self.name(ui, &DRIVE);
        let before = *drive;
        egui::ComboBox::from_id_salt("drive")
            .selected_text(drive_name(before))
            .show_ui(ui, |ui| {
                for d in [Drive::Differential, Drive::Omni] {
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
            });
            section(ui, "Speeds", |ui| {
                form.number(ui, &MAX_SPEED, &mut m.max_speed);
                form.number(ui, &MAX_ACCEL, &mut m.max_accel);
                form.number(ui, &MAX_TURN, &mut m.max_turn);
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
            let drive = match m.drive {
                Drive::Differential => "\"differential\"",
                Drive::Omni => "\"omni\"",
            };
            all.put(t, "drive", drive.to_owned());
            all.put(t, "size", list(&m.size));
            all.put(t, "mass", num(m.mass));
            all.put(t, "wheel_radius", num(m.wheel_radius));
            all.put(t, "track", num(m.track));
            all.put(t, "max_speed", num(m.max_speed));
            all.put(t, "max_accel", num(m.max_accel));
            all.put(t, "max_turn", num(m.max_turn));
            all.sensors(t, &m.lidars, &m.cameras, &m.lidars_3d, &m.thermals);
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
            all.sensors(t, &l.lidars, &l.cameras, &l.lidars_3d, &l.thermals);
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
fn apply(text: &str, before: &RobotConfig, now: &RobotConfig) -> Result<String, Wrong> {
    let mut writes: Vec<Write> = Vec::new();
    for (old, new) in entries(before).iter().zip(&entries(now)) {
        if old == new {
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
        format!("scan = {}", c.scan),
    ];
    if c.yaw != 0.0 {
        parts.push(format!("yaw = {}", num(c.yaw)));
    }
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
fn depth(line: &str) -> i32 {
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
fn split_note(line: &str) -> (&str, Option<&str>) {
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
