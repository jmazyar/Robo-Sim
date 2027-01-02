//! The Mount window: everything fitted to the chosen robot, in one tree. The
//! body carries sensors, lights, pan-tilt heads and arms; a head carries what
//! sits on it; an arm carries sensors and lights on its links, and its tools.
//! Each can be added, moved, changed or taken off. The window writes the
//! robot's file as Choose sensors does, with the same Undo, and starts the
//! robot again. While a real robot is connected, it only shows the tree,
//! with a dot on each thing that tells whether its topic arrives.

use crate::fit::{self, Change, Edit, Kept};
use crate::panel::Files;
use crate::projects::Projects;
use crate::properties::{self, Arms, ChosenFile, path_text, relative};
use crate::session::{RealRobot, Session};
use crate::theme::orange;
use crate::{Options, Show};
use anyhow::Context as _;
use bevy::prelude::{InMut, Local, Res, ResMut};
use bevy_egui::egui;
use egui::RichText;
use robo_link::{Offer, Readings, Traffic};
use robo_msgs::{
    Barometer, Battery, Compass, Drive, Encoders, EventCamera, GasSensor, Gps, Light, LightKind,
    Microphone, PanTilt, Radar, RobotConfig, RobotKind, Sensor, SensorInfo, SensorKind, ToolKind,
    Topics, Touch, Wire, wire_messages,
};
use std::path::{Path, PathBuf};

/// The window's title, as menus and the dock name it.
pub(crate) const TITLE: &str = "Mount";

const ABOUT: &str = "Everything fitted to the robot, in one tree. + Add… puts something on the \
                     part it is under: a sensor, a light, a pan-tilt head, an arm or a tool. The \
                     app writes the robot's file and starts the robot again.";
const UNDO: &str = "Takes back the last change, here or in Choose sensors";
const DROPPED: &str = "Your unsaved Mount edit was dropped: the robot changed.";
const FIX_FIRST: &str = "Fix what is wrong above first.";
const ADD: &str = "Puts something on this part of the robot";
const ADD_TOOL: &str = "A ready-made tool or end-effector that the arm can change to";
const CONNECTED: &str = "Not connected, it stays on the robot but sends nothing: the robot is \
                         as without it.";
const EDIT_SENSOR: &str = "Opens it in Choose sensors: its model, where it sits and more";
const EDIT_HERE: &str = "Change where it sits and how it works, here";
const MOVE: &str = "Puts it on another part: the body, a pan-tilt head, a link of an arm or of \
                    the robot's 3D model. It moves with that part.";
const REMOVE: &str = "Takes it off the robot. Undo brings it back.";
const HEAD_BUSY: &str = "Something sits on this head. Move it off first.";
const ARM_BUSY: &str = "Something sits on this arm. Move it off first.";
const REMOVE_ARM: &str = "Takes the arm off the robot, with its tools. Undo brings it back.";
const EDIT_ARM: &str = "Where it sits, how fast it moves and its home pose, in Robot properties";
const FORCE: &str = "Its wrist measures force and torque, as a force-torque sensor between the \
                     last link and the tool does";
const EDIT_FORCE: &str = "Choose the topic and message that the real arm's force-torque sensor \
                          sends its readings on";
const FITTED: &str = "The tool on the arm when the robot starts. Programs change tools by name.";
const REMOVE_TOOL: &str = "Takes this tool away from the ones the arm can change to";
const ADD_ON: &str = "The link that what + Add… puts on this arm sits on";
const SKIN: &str = "Parts of the robot's 3D model, such as a dog's head or legs, that things \
                    can sit on. They move with that part.";
const LOST: &str = "These sit on a part that the robot does not have. Move them elsewhere.";
const NO_ARMS: &str = "The library has no arm robots yet. Get one in Robots > Get robots….";
const AT: &str = "Where it sits, in metres: ahead, to the left and up, from what it is on";
const YAW: &str = "Which way it shines, in degrees: 0 ahead, 90 to the left";
const TILT: &str = "How far it shines down, in degrees";
const LUMENS: &str = "How bright, in lumens. An LED's brightness lights nothing up.";
const CONE: &str = "How wide a spot shines";
const ON_AT_START: &str = "Programs turn it on and off; this is how it starts";
const PAN: &str = "How far it turns, from right (−) to left (+)";
const TILTS: &str = "How far it tilts, from up (−) to down (+)";
const SPEED: &str = "How fast it turns";
const NOISE: &str = "How much its readings wander, as a real one's do";
const RATE: &str = "How often it tells where it is";
const RADIUS: &str = "How far around its place it feels a touch";
const NAMING: &str = "Letters, digits and _. Programs ask for it by this name.";
const BAD_NAME: &str = "Letters, digits and _ only, please.";
const SAVE: &str = "Writes it into the robot's file and starts the robot again";
const GONE: &str = "It is not on the robot any more. Look again.";
const CANNOT: &str = "The robot cannot carry that there.";
const ARM_ROBOT: &str = "An arm robot carries only cameras and touch sensors. Put lights and \
                         heads on a robot that carries the arm.";
const NO_FILE: &str = "The robot's file is not found.";
const ONE_LINE: &str = "Its arms are written on one line in the robot's file. Change them there.";
const TOOLS_ONE_LINE: &str = "Its tools are written on one line in the robot's file. Change \
                              them there.";
const NOTHING: &str = "There is nothing to undo.";
const ONLY_CARRIERS: &str = "Only wheeled and walking robots carry an arm.";
const NO_ARM: &str = "That robot has no arm.";
const HAS_ONE: &str = "It has one already.";
const REAL: &str = "Disconnect to change what is mounted. The dot of each thing: green while its \
                    topic arrives, red when nothing came on it for 2 s, grey when it is \
                    simulated only.";
const NO_TOPICS: &str = "This connection does not tell which topics arrive.";
const COMMAND: &str = "The app may switch the real robot's light, over ROS 2: on <name>/on \
                       (std_msgs/Bool), <name>/colour (std_msgs/ColorRGBA) and \
                       <name>/brightness (std_msgs/Float32, 0 to 1), or the brightness as On \
                       the real robot below says";
const COMMAND_HEAD: &str = "The app may turn the real robot's head, over ROS 2: the joints \
                            <name>_pan and <name>_tilt on <name>/joint_trajectory, read back on \
                            <name>/joint_states. Each move waits for Move first.";
const WIRE_READS: &str = "Where its readings come from while a real robot is connected. Usual: \
                          as [topics] in the robot's file or its name says.";
const WIRE_SENDS: &str = "Where the app sends to it on a real robot, when the tick above lets it.";
const TOPIC: &str = "The ROS 2 topic. The list has the fitting topics of the real robot that was \
                     connected last.";
const NO_OFFERS: &str = "No fitting topic known. Connect to the real robot once, then its topics \
                         show here, or type one below.";
const TYPED: &str = "Any topic. Empty: the usual one.";
const NOT_OFFERED: &str = "The real robot that was connected last has no such topic.";
const MESSAGE: &str = "The kind of message on the topic. Plain numbers (std_msgs) are turned \
                       into its unit with Scale and Offset.";
const BAD_MESSAGE: &str = "This kind of message does not fit it. Choose one from the list.";
const SCALE: &str = "What the robot's number is multiplied by. 1: it is in the right unit.";
const OFFSET: &str = "What is added after Scale. 0: nothing.";
const BAD_SCALE: &str = "Scale cannot be 0.";
const READING: &str = "What the real robot sent last";
/// A thing's topic counts as arriving while something came on it within
/// this many seconds.
const FRESH: f64 = 2.0;

/// What the robot file's `on` calls the tool point of an arm.
const TOOL: &str = "tool";

/// Lights: what each kind does.
const LIGHTS: [(LightKind, &str, &str); 3] = [
    (
        LightKind::Spot,
        "Spot light",
        "Shines in a cone, as a headlight or a torch",
    ),
    (LightKind::Lamp, "Lamp", "Shines all around"),
    (
        LightKind::Led,
        "LED",
        "Only glows in its colour, as a status light",
    ),
];

/// Where new things sit on the body: what share of the way to its front,
/// and of its height.
const LIGHT_AT: [f64; 2] = [1.0, 1.0];
const HEAD_AT: [f64; 2] = [0.5, 1.0];
const TOUCH_AT: [f64; 2] = [1.0, 0.3];
const GPS_AT: [f64; 2] = [0.0, 1.0];
const RADAR_AT: [f64; 2] = [1.0, 0.5];
const GAS_AT: [f64; 2] = [-0.5, 1.0];
const MICROPHONE_AT: [f64; 2] = [0.25, 1.0];
const EVENT_AT: [f64; 2] = [1.0, 0.8];

const LIKE: &str = "A real model, or a usual kind, to take its numbers from. Change any of them \
                    after.";
const GPS_ABOUT: &str = "Where it is on the Earth, outdoors";
const COMPASS_ABOUT: &str = "Which way it faces, from north";
const BAROMETER_ABOUT: &str = "How high it is";
const RADAR_ABOUT: &str = "Finds what stands and moves around, how far and how fast, through \
                           rain, fog and smoke";
const GAS_ABOUT: &str = "How much of one gas is in the air, from the scene's gas sources";
const MICROPHONE_ABOUT: &str = "How loud the scene's sounds are, and from where";
const ENCODERS_ABOUT: &str = "Count how far the wheels or tracks on each side turned";
const BATTERY_ABOUT: &str = "Runs down as time passes and the robot moves, and charges on a \
                             scene's charging dock. Empty, the robot stops.";
const EVENT_ABOUT: &str = "Tells which pixels got brighter or darker, as neuromorphic (DVS) \
                           cameras do: edges that move show up";
const TICKS: &str = "Ticks for one whole turn of a wheel";
const MISCOUNT: &str = "How far off each count is, as a share of how far the wheel turned";
const JOINTS: &str = "The left and the right wheel's joints, as the real robot's joint states \
                      name them";
const CAPACITY: &str = "How much it holds when full";
const IDLE: &str = "What the robot draws while it stands still: its computer, its sensors, and \
                    a drone's hovering";
const PER_SPEED: &str = "What it draws more for each m/s that it moves";
const START: &str = "How full it is at the start";
const VOLTS: &str = "Its voltage when empty, and when full";
const PIXELS: &str = "Pixels across and down";
const THRESHOLD: &str = "How much a pixel's brightness must change before it tells, as the \
                         change of its logarithm: 0.2 is about 20 %";
const LOOKS: &str = "Which way it looks, in degrees: 0 ahead, 90 to the left";
const FOV: &str = "How wide it sees";
const RANGE: &str = "The farthest it sees";
const BEAMS: &str = "Things closer together than this look like one";
const GAS: &str = "The gas that it measures, as the scene's gas sources name it, such as co2";

/// Pan-tilt heads: how far they pan and tilt, in degrees, and how fast they
/// turn, in degrees a second. Usual kinds, no model in particular; the first
/// is what a new head had before.
const HEADS: [(&str, [f64; 2], [f64; 2], f64); 3] = [
    ("Turns all round", [-170.0, 170.0], [-30.0, 90.0], 90.0),
    ("Hobby servos", [-90.0, 90.0], [-45.0, 45.0], 180.0),
    ("PTZ dome camera", [-170.0, 170.0], [0.0, 90.0], 120.0),
];

/// GPS receivers: noise in metres and fixes a second. The first is no model
/// in particular.
const GPS_MODELS: [(&str, f64, f64); 3] = [
    ("Generic GPS", 1.5, 5.0),
    ("u-blox NEO-M8N", 2.5, 5.0),
    ("u-blox ZED-F9P with RTK", 0.02, 10.0),
];

/// Compasses: noise in degrees. The first is no model in particular.
const COMPASSES: [(&str, f64); 2] = [("Generic compass", 2.0), ("Honeywell HMC5883L", 1.5)];

/// Barometers: noise of the height, in metres. The first is no model in
/// particular.
const BAROMETERS: [(&str, f64); 4] = [
    ("Generic barometer", 0.3),
    ("TE MS5611", 0.1),
    ("Bosch BMP388", 0.66),
    ("Bosch BMP280", 1.0),
];

/// Radars: how wide they see, in degrees, how far, in metres, and the
/// degrees between their beams. The first is no model in particular, as a
/// radar of a robot file without these numbers.
const RADARS: [(&str, f64, f64, f64); 2] = [
    ("Generic radar", 120.0, 40.0, 2.0),
    ("TI IWR6843 mmWave, 60 GHz", 120.0, 40.0, 15.0),
];

/// Gas sensors: the gas that each measures, as a scene's gas sources name
/// it. The first is no model in particular.
const GAS_SENSORS: [(&str, &str); 5] = [
    ("Generic CO2 sensor", "co2"),
    ("MQ-4, methane", "methane"),
    ("MQ-7, carbon monoxide", "co"),
    ("Sensirion SGP30, VOC", "voc"),
    ("MQ-2, LPG and smoke", "lpg"),
];

/// Event cameras: pixels across and down, from their makers' data.
const EVENT_CAMERAS: [(&str, [usize; 2]); 3] = [
    ("iniVation DAVIS346", [346, 260]),
    ("iniVation DVXplorer", [640, 480]),
    ("Prophesee EVK4 HD (Sony IMX636)", [1280, 720]),
];

/// Batteries: what they hold, in watt-hours, and their voltage when empty
/// and when full. The first is no model in particular, as a battery of a
/// robot file without these numbers.
const BATTERIES: [(&str, f64, [f64; 2]); 1] = [("Generic 24 V, 100 Wh", 100.0, [21.0, 25.2])];

/// The things whose numbers + Add… and the editor take from a model.
#[derive(Clone, Copy)]
enum Kit {
    Head,
    Gps,
    Compass,
    Barometer,
    Radar,
    Gas,
    EventCamera,
    Battery,
}

impl Kit {
    /// Model `m`'s name, or none past the last.
    fn model(self, m: usize) -> Option<&'static str> {
        match self {
            Self::Head => HEADS.get(m).map(|h| h.0),
            Self::Gps => GPS_MODELS.get(m).map(|g| g.0),
            Self::Compass => COMPASSES.get(m).map(|c| c.0),
            Self::Barometer => BAROMETERS.get(m).map(|b| b.0),
            Self::Radar => RADARS.get(m).map(|r| r.0),
            Self::Gas => GAS_SENSORS.get(m).map(|g| g.0),
            Self::EventCamera => EVENT_CAMERAS.get(m).map(|c| c.0),
            Self::Battery => BATTERIES.get(m).map(|b| b.0),
        }
    }

    /// Its name in + Add…, and what it does.
    fn words(self) -> (&'static str, &'static str) {
        match self {
            Self::Head => ("Pan-tilt head", PAN),
            Self::Gps => ("GPS", GPS_ABOUT),
            Self::Compass => ("Compass", COMPASS_ABOUT),
            Self::Barometer => ("Barometer", BAROMETER_ABOUT),
            Self::Radar => ("Radar", RADAR_ABOUT),
            Self::Gas => ("Gas sensor", GAS_ABOUT),
            Self::EventCamera => ("Event camera", EVENT_ABOUT),
            Self::Battery => ("Battery", BATTERY_ABOUT),
        }
    }

    /// What adding one like model `m` asks for.
    fn what(self, m: usize) -> What {
        match self {
            Self::Head => What::PanTilt(m),
            Self::Gps => What::Gps(m),
            Self::Compass => What::Compass(m),
            Self::Barometer => What::Barometer(m),
            Self::Radar => What::Radar(m),
            Self::Gas => What::Gas(m),
            Self::EventCamera => What::EventCamera(m),
            Self::Battery => What::Battery(m),
        }
    }
}

/// Where a thing sits, as the tree shows it.
#[derive(Clone, Debug, PartialEq)]
enum At {
    Body,
    /// On a pan-tilt head, by its place among them.
    Head(usize),
    /// On a link of an arm, by the arm's place and the link.
    Arm(usize, String),
    /// On a link of the robot's 3D model.
    Skin(String),
    /// On something that the robot does not have.
    Lost(String),
}

/// One thing on the robot: its kind's key in the robot's file and its place
/// among them.
struct Item {
    key: &'static str,
    i: usize,
    name: String,
    /// What it is, as the tree shows it.
    kind: &'static str,
    at: At,
    connected: Option<bool>,
    /// It has an `on`, so it can sit elsewhere.
    moves: bool,
    /// A head that something sits on.
    busy: bool,
    /// What comes from the real robot for it.
    live: Live,
}

/// What a thing has to do with a real robot's topics.
#[derive(Clone, Debug, Default, PartialEq)]
enum Live {
    /// Nothing comes from the real robot for it: it is simulated only.
    #[default]
    Simulated,
    /// The app listens to this topic for it.
    Hears(String),
    /// The app only sends to it, on these topics.
    Commands(String),
}

impl Live {
    /// Listens to `topic`, unless it is empty.
    fn hears(topic: &str) -> Self {
        match topic.trim() {
            "" => Self::Simulated,
            topic => Self::Hears(topic.to_owned()),
        }
    }
}

/// An arm of the robot.
struct ArmNode {
    name: String,
    title: String,
    /// What `on` puts before its links: nothing for the first arm, "left/"
    /// for one of `more_arms` called left.
    prefix: String,
    /// Its model's file name.
    model: String,
    /// Its tools, by name and kind: its own first, the flange or gripper.
    tools: Vec<(String, ToolKind)>,
    /// Which tool is fitted at start.
    fitted: usize,
    force_torque: bool,
    /// Where its force-torque readings come from on a real robot.
    force_live: Live,
    /// The links that things can sit on, the tool point first.
    links: Vec<String>,
    /// The link that goals are for, at its wrist.
    tool_link: String,
    /// The links that something sits on, in the order found.
    groups: Vec<String>,
    /// Something sits on it.
    busy: bool,
    /// It is the robot's first arm, which Robot properties shows.
    first: bool,
    /// Touch sensors that its own table lists.
    touches: String,
    /// Where its joints come from on a real robot.
    live: Live,
}

impl ArmNode {
    /// The link that + Add… puts things on at first: its wrist, the link
    /// that goals are for, if it is among its links, or else its tool point.
    fn first_on(&self) -> &str {
        match self.links.contains(&self.tool_link) {
            true => &self.tool_link,
            false => TOOL,
        }
    }
}

/// The robot's things, as read from its file.
#[derive(Default)]
struct Tree {
    items: Vec<Item>,
    arms: Vec<ArmNode>,
    /// The pan-tilt heads' names.
    heads: Vec<String>,
    /// The links of the robot's 3D model, and those that something sits on.
    skin: Vec<String>,
    skin_groups: Vec<String>,
    /// Something sits on a part that the robot does not have.
    lost: bool,
    arm_robot: bool,
    /// It can carry arms: it drives or walks.
    carrier: bool,
}

/// What can be added from + Add…, besides arms and tools.
enum What {
    /// A sensor of a kind of Choose sensors, like one of its models.
    Sensor(&'static str, usize),
    Light(LightKind),
    /// Each like one of its models, by its place among them.
    PanTilt(usize),
    Gps(usize),
    Compass(usize),
    Barometer(usize),
    Radar(usize),
    Gas(usize),
    EventCamera(usize),
    Battery(usize),
    Microphone,
    Encoders,
    Touch,
}

/// What a click in the window asks for.
enum Ask {
    Add(What, Option<String>),
    /// An arm like the arm robot of this file.
    AddArm(PathBuf),
    AddTool(usize, &'static str),
    Connected(&'static str, usize, bool),
    Remove(&'static str, usize),
    Move(&'static str, usize, Option<String>),
    /// Opens Choose sensors at this sensor.
    Sensor(&'static str, usize),
    /// Opens a light, a head or such to change it here.
    Edit(&'static str, usize),
    Save,
    RemoveArm(usize),
    ForceTorque(usize, bool),
    /// Fits arm `.0` with its tool `.1` at start.
    Fit(usize, usize),
    RemoveTool(usize, usize),
    Properties,
    Undo,
}

/// A light, a head or such while it is changed here.
enum Device {
    Light(Light),
    PanTilt(PanTilt),
    Gps(Gps),
    Compass(Compass),
    Barometer(Barometer),
    Radar(Radar),
    Gas(GasSensor),
    Microphone(Microphone),
    Touch(Touch),
    Encoders(Encoders),
    Battery(Battery),
    EventCamera(EventCamera),
    /// An arm's force-torque sensor: how it talks to a real robot, and the
    /// topic that it uses there when that names none.
    ForceTorque(Wire, String),
}

struct Editing {
    key: &'static str,
    i: usize,
    device: Device,
}

impl Device {
    /// Its key among `wire_messages`, how it talks to a real robot, and the
    /// topic that it uses there when that names none, as `[topics]` `t` or
    /// its name tells, as `RobotConfig::usual_topic` does: `i` is its place
    /// among its kind. None for a touch sensor: only simulated.
    fn wire(&mut self, t: &Topics, i: usize) -> Option<(&'static str, &mut Wire, String)> {
        Some(match self {
            Self::Light(l) => {
                let usual = format!("{}/brightness", l.called());
                ("light", &mut l.real, usual)
            }
            Self::PanTilt(h) => {
                let usual = format!("{}/joint_trajectory", h.name);
                ("pan_tilt", &mut h.real, usual)
            }
            Self::Gps(g) => ("gps", &mut g.real, t.gps.trim().to_owned()),
            Self::Compass(c) => ("compass", &mut c.real, t.compass.trim().to_owned()),
            Self::Barometer(b) => ("barometer", &mut b.real, t.barometer.trim().to_owned()),
            Self::Radar(r) => {
                let usual = format!("{}/points", r.called());
                ("radar", &mut r.real, usual)
            }
            Self::Gas(g) => {
                let usual = format!("gas/{}", g.kind.trim());
                ("gas_sensor", &mut g.real, usual)
            }
            Self::Microphone(m) => {
                let audio = m.real.message_for("microphone").ends_with("AudioData");
                let usual = match i {
                    _ if audio => t.audio.trim().to_owned(),
                    0 => "loudness".to_owned(),
                    _ => format!("loudness_{}", i + 1),
                };
                ("microphone", &mut m.real, usual)
            }
            Self::Encoders(e) => ("encoders", &mut e.real, t.joint_states.trim().to_owned()),
            Self::Battery(b) => ("battery", &mut b.real, "battery_state".to_owned()),
            Self::EventCamera(c) => {
                let usual = format!("{}/count", c.called());
                ("event_camera", &mut c.real, usual)
            }
            Self::ForceTorque(w, usual) => ("force_torque", w, usual.clone()),
            Self::Touch(_) => return None,
        })
    }
}

/// What kind of part things are added to.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Spot {
    Body,
    Head,
    Arm,
    Skin,
}

/// What one change does to an arm's tables.
enum ArmEdit<'a> {
    /// Takes the arm off.
    Off,
    /// Sets a key of its own table, or with none takes it out.
    Key(&'static str, Option<String>),
    /// A ready-made tool, besides the tools of these names.
    AddTool(&'a str, &'a [&'a str]),
    /// Takes away listed tool `.0`; `.1`: it is the one fitted at start.
    RemoveTool(usize, bool),
}

/// What the window keeps between frames.
#[derive(Default)]
pub struct Rig {
    file: ChosenFile,
    tree: Tree,
    /// The robot's file, and the simulation and robot, that `tree` is of.
    robot: PathBuf,
    of: Option<(u32, usize)>,
    /// The arm robots of the library, once looked for.
    arms: Option<Arms>,
    /// The link of each arm, and of the 3D model, that new things go on.
    arm_on: Vec<String>,
    skin_on: String,
    editing: Option<Editing>,
    /// A device being changed was closed, as its robot changed: the window
    /// says so.
    dropped: bool,
    problem: Option<String>,
    /// The topics of the real robot that was connected last, to choose
    /// from in a device's On the real robot.
    offers: Vec<Offer>,
}

impl Rig {
    /// Builds the tree again for another robot file, robot or simulation:
    /// not in every frame.
    fn read(&mut self, session: &Session, robot: &Path) {
        let of = (session.generation, session.chosen());
        if self.of == Some(of) && self.robot == robot {
            return;
        }
        // Started again with the same robot, as after ticking a sensor.
        let same = self.of.is_some_and(|was| was.1 == of.1) && self.robot == robot;
        self.of = Some(of);
        self.robot = robot.to_path_buf();
        let sim = session.sim();
        let mounts = sim.mounts_of(of.1).into_iter().map(str::to_owned).collect();
        let skin = sim.model_links_of(of.1).into_iter();
        let skin = skin.map(str::to_owned).collect();
        self.tree = Tree::build(&session.cfg, robot, mounts, skin);
        let tree = &self.tree;
        // A link chosen before stays chosen while the arm has it.
        self.arm_on.resize(tree.arms.len(), String::new());
        for (on, a) in self.arm_on.iter_mut().zip(&tree.arms) {
            if !a.links.contains(on) {
                a.first_on().clone_into(on);
            }
        }
        if !tree.skin.contains(&self.skin_on) {
            self.skin_on = tree.skin.first().cloned().unwrap_or_default();
        }
        // A device being changed stays open while its robot has it.
        let there = |e: &Editing| editing(&session.cfg, e.key, e.i).is_some();
        let stays = same && self.editing.as_ref().is_some_and(there);
        if !stays && self.editing.take().is_some() {
            self.dropped = true;
        }
    }
}

impl Tree {
    /// The tree of the robot of `cfg`, whose file is `robot`. `mounts`: the
    /// links of its arms, and `skin` those of its 3D model, as the simulation
    /// has them, if it runs.
    fn build(cfg: &RobotConfig, robot: &Path, mounts: Vec<String>, skin: Vec<String>) -> Self {
        let folder = robot.parent().unwrap_or(Path::new("."));
        let arm_robot = matches!(cfg.kind, RobotKind::Arm(_));
        let has_first = cfg.arm().is_some();
        let mut arms = Vec::new();
        for (k, a) in cfg.all_arms().enumerate() {
            let name = arm_name(a).to_owned();
            let own = k == 0 && has_first;
            let prefix = match own {
                true => String::new(),
                false => format!("{name}/"),
            };
            let found = mounts.iter().filter_map(|m| link_of(m, &prefix));
            let mut links: Vec<String> = found.map(str::to_owned).collect();
            // Without the simulation: from the arm's model.
            if links.is_empty() {
                links.push(TOOL.to_owned());
                links.extend(links_in(&folder.join(&a.urdf)));
            }
            let model = a.urdf.file_name().unwrap_or_default();
            let touches: Vec<&str> = a.touches.iter().map(|t| t.name.as_str()).collect();
            let touches = match touches.is_empty() || arm_robot {
                true => String::new(),
                false => format!("Touch sensors in its own table: {}.", touches.join(", ")),
            };
            let live = match own {
                true => Live::hears(&cfg.topics.joint_states),
                false => Live::hears(&format!("{name}/joint_states")),
            };
            let force_live = match a.force_torque {
                true => Live::hears(&cfg.wire_topic("force_torque", k)),
                false => Live::Simulated,
            };
            arms.push(ArmNode {
                title: format!("Arm: {name}"),
                name,
                prefix,
                model: model.to_string_lossy().into_owned(),
                tools: a.tools().into_iter().map(|t| (t.name, t.kind)).collect(),
                fitted: a.start_index(),
                force_torque: a.force_torque,
                force_live,
                links,
                tool_link: a.tool_link.clone(),
                groups: Vec::new(),
                busy: false,
                first: own,
                touches,
                live,
            });
        }
        let skin = match skin_model(cfg) {
            Some(model) if skin.is_empty() => links_in(&folder.join(model)),
            _ => skin,
        };
        let mut tree = Tree {
            items: Vec::new(),
            arms,
            heads: cfg.pan_tilts().iter().map(|h| h.name.clone()).collect(),
            skin,
            skin_groups: Vec::new(),
            lost: false,
            arm_robot,
            carrier: properties::carrier(cfg).is_some(),
        };
        tree.things(cfg);
        tree.listen(cfg);
        tree.find_groups();
        tree
    }

    /// What comes from a real robot for each thing: the topic that the app
    /// listens to for it, or those that it sends to.
    fn listen(&mut self, cfg: &RobotConfig) {
        let sensors = cfg.sensors();
        let t = &cfg.topics;
        for item in &mut self.items {
            item.live = match item.key {
                "imu" => Live::hears(&t.imu),
                "gps" | "compass" | "barometer" | "radar" | "gas_sensor" | "microphone" => {
                    Live::hears(&cfg.wire_topic(item.key, item.i))
                }
                "encoders" | "battery" | "event_camera" => {
                    Live::hears(&cfg.wire_topic(item.key, item.i))
                }
                "light" => match cfg.lights().get(item.i) {
                    Some(l) if l.command => {
                        let name = l.called();
                        let brightness = cfg.wire_topic(item.key, item.i);
                        Live::Commands(format!("{name}/on, {name}/colour and {brightness}"))
                    }
                    _ => Live::Simulated,
                },
                "pan_tilt" => match cfg.pan_tilts().get(item.i) {
                    Some(h) if h.command => Live::hears(&format!("{}/joint_states", h.name)),
                    _ => Live::Simulated,
                },
                key => match sensor_kind(key) {
                    Some(kind) => sensor_live(&sensors, kind, item.i, &item.name),
                    None => Live::Simulated,
                },
            };
        }
    }

    /// Everything on the robot but its arms, kind by kind.
    fn things(&mut self, cfg: &RobotConfig) {
        self.sensors("camera", cfg.cameras());
        // A camera without depth shows as a colour camera.
        for (item, c) in self.items.iter_mut().zip(cfg.cameras()) {
            if !c.depth {
                item.kind = fit::short("colour_camera");
            }
        }
        self.sensors("thermal", cfg.thermals());
        self.sensors("lidar", fit::file_lidars(cfg));
        self.sensors("lidar_3d", cfg.lidars_3d());
        self.sensors("ranges", cfg.ranges());
        if cfg.imu().is_some() {
            let imu = self.item("imu", 0, "imu", None);
            self.items.push(Item {
                kind: "IMU",
                moves: false,
                ..imu
            });
        }
        if matches!(&cfg.kind, RobotKind::Mobile(m) if m.bumper) {
            let bumper = self.item("bumper", 0, "bumper", None);
            self.items.push(Item {
                kind: "Bumper",
                moves: false,
                ..bumper
            });
        }
        for (i, l) in cfg.lights().iter().enumerate() {
            let kind = light_kind(l.kind);
            let light = self.item("light", i, light_name(l), l.on.as_deref());
            self.items.push(Item { kind, ..light });
        }
        for (i, h) in cfg.pan_tilts().iter().enumerate() {
            let head = self.item("pan_tilt", i, &h.name, h.on.as_deref());
            self.items.push(Item {
                kind: "Pan-tilt head",
                ..head
            });
        }
        let gps = cfg.gps().map(|g| g.connected);
        let compass = cfg.compass().map(|c| c.connected);
        let barometer = cfg.barometer().map(|b| b.connected);
        let one = [
            ("gps", "Satellite positioning (GPS)", gps),
            ("compass", "Compass", compass),
            ("barometer", "Barometer", barometer),
        ];
        for (key, kind, connected) in one {
            if connected.is_some() {
                let item = self.item(key, 0, key, None);
                self.items.push(Item {
                    kind,
                    connected,
                    moves: false,
                    ..item
                });
            }
        }
        for (i, t) in cfg.touches().iter().enumerate() {
            let touch = self.item("touch", i, &t.name, t.on.as_deref());
            self.items.push(Item {
                kind: "Touch sensor",
                ..touch
            });
        }
        for (i, r) in cfg.radars().iter().enumerate() {
            let radar = self.item("radar", i, r.called(), r.on.as_deref());
            self.items.push(Item {
                kind: "Radar",
                ..radar
            });
        }
        for (i, g) in cfg.gas_sensors().iter().enumerate() {
            let gas = self.item("gas_sensor", i, g.kind.trim(), g.on.as_deref());
            self.items.push(Item {
                kind: "Gas sensor",
                ..gas
            });
        }
        for (i, m) in cfg.microphones().iter().enumerate() {
            let name = match i {
                0 => "microphone".to_owned(),
                _ => format!("microphone{}", i + 1),
            };
            let microphone = self.item("microphone", i, &name, m.on.as_deref());
            self.items.push(Item {
                kind: "Microphone",
                ..microphone
            });
        }
        for (i, c) in cfg.event_cameras().iter().enumerate() {
            let camera = self.item("event_camera", i, c.called(), c.on.as_deref());
            self.items.push(Item {
                kind: "Event camera",
                ..camera
            });
        }
        if let Some(e) = cfg.encoders() {
            let encoders = self.item("encoders", 0, "encoders", None);
            self.items.push(Item {
                kind: "Wheel encoders",
                connected: Some(e.connected),
                moves: false,
                ..encoders
            });
        }
        if cfg.battery().is_some() {
            let battery = self.item("battery", 0, "battery", None);
            self.items.push(Item {
                kind: "Battery",
                moves: false,
                ..battery
            });
        }
    }

    /// The sensors of one kind of Choose sensors.
    fn sensors<T: Sensor>(&mut self, key: &'static str, all: &[T]) {
        for (i, s) in all.iter().enumerate() {
            let item = self.item(key, i, s.name(), s.on());
            self.items.push(Item {
                kind: fit::short(key),
                connected: Some(s.connected()),
                ..item
            });
        }
    }

    /// A row for thing `i` of `key`, called `name`, that sits on `on`.
    fn item(&self, key: &'static str, i: usize, name: &str, on: Option<&str>) -> Item {
        Item {
            key,
            i,
            name: name.to_owned(),
            kind: "",
            at: self.at(on),
            connected: None,
            moves: true,
            busy: false,
            live: Live::Simulated,
        }
    }

    /// Where a thing sits whose `on` is `on`.
    fn at(&self, on: Option<&str>) -> At {
        let Some(on) = on else {
            return At::Body;
        };
        if let Some(h) = self.heads.iter().position(|h| h == on) {
            return At::Head(h);
        }
        for (k, a) in self.arms.iter().enumerate() {
            let link = on.strip_prefix(a.prefix.as_str());
            if let Some(link) = link.filter(|l| a.links.iter().any(|x| x == l)) {
                return At::Arm(k, link.to_owned());
            }
        }
        if self.skin.iter().any(|l| l == on) {
            return At::Skin(on.to_owned());
        }
        At::Lost(on.to_owned())
    }

    /// Which links of the arms and the 3D model something sits on, and
    /// which heads.
    fn find_groups(&mut self) {
        let mut held = Vec::new();
        for item in &self.items {
            match &item.at {
                At::Arm(k, link) => {
                    let a = &mut self.arms[*k];
                    a.busy = true;
                    if !a.groups.contains(link) {
                        a.groups.push(link.clone());
                    }
                }
                At::Skin(link) => {
                    if !self.skin_groups.contains(link) {
                        self.skin_groups.push(link.clone());
                    }
                }
                At::Head(h) => held.push(*h),
                At::Lost(_) => self.lost = true,
                At::Body => {}
            }
        }
        for item in &mut self.items {
            item.busy = item.key == "pan_tilt" && held.contains(&item.i);
        }
    }
}

/// The kind of sensor of a key of the tree, if it is one.
fn sensor_kind(key: &str) -> Option<SensorKind> {
    Some(match key {
        "camera" => SensorKind::Camera,
        "thermal" => SensorKind::Thermal,
        "lidar" => SensorKind::Lidar,
        "lidar_3d" => SensorKind::Lidar3d,
        "ranges" => SensorKind::Range,
        _ => return None,
    })
}

/// The topic of sensor `i` of `kind`, called `name`, among `sensors`, if it
/// is connected.
fn sensor_live(sensors: &[SensorInfo], kind: SensorKind, i: usize, name: &str) -> Live {
    let mut all = sensors.iter().filter(|s| s.kind == kind);
    let named = all.clone().find(|s| s.name == name);
    match named.or_else(|| all.nth(i)) {
        Some(s) if s.connected => Live::hears(&s.topic),
        _ => Live::Simulated,
    }
}

/// `mount`, as the simulation names it, as a link of the arm whose links
/// `on` calls with `prefix`: "left/Link6" is Link6 of the arm called left.
fn link_of<'m>(mount: &'m str, prefix: &str) -> Option<&'m str> {
    match prefix {
        "" => (!mount.contains('/')).then_some(mount),
        _ => mount.strip_prefix(prefix),
    }
}

/// What the robot file calls an arm: its name, or "arm".
fn arm_name(a: &robo_msgs::Arm) -> &str {
    if a.name.is_empty() { "arm" } else { &a.name }
}

/// The robot's 3D model, if it has one of its own.
fn skin_model(cfg: &RobotConfig) -> Option<&Path> {
    let skin = match &cfg.kind {
        RobotKind::Mobile(m) => &m.skin,
        RobotKind::Drone(d) => &d.skin,
        RobotKind::Legged(l) => &l.skin,
        RobotKind::Arm(_) => return None,
    };
    skin.model.as_deref()
}

/// The links of the URDF file `urdf`, or none when it cannot be read.
fn links_in(urdf: &Path) -> Vec<String> {
    match std::fs::read_to_string(urdf) {
        Ok(text) => link_names(&text),
        Err(_) => Vec::new(),
    }
}

/// The names of the links in a URDF file's text, `<link name="...">`.
fn link_names(urdf: &str) -> Vec<String> {
    let mut out = Vec::new();
    for part in urdf.split("<link").skip(1) {
        // Not another tag that starts so.
        if !part.starts_with(char::is_whitespace) {
            continue;
        }
        let tag = part.split('>').next().unwrap_or_default();
        let Some((_, rest)) = tag.split_once("name") else {
            continue;
        };
        let rest = rest.trim_start().strip_prefix('=').unwrap_or_default();
        let rest = rest.trim_start();
        let Some(quote) = rest.chars().next().filter(|c| matches!(*c, '"' | '\'')) else {
            continue;
        };
        if let Some(name) = rest[1..].split(quote).next().filter(|n| !n.is_empty()) {
            out.push(name.to_owned());
        }
    }
    out
}

/// The inside of the Mount window, which docks.
pub fn tab(
    InMut(ui): InMut<egui::Ui>,
    mut session: ResMut<Session>,
    options: Res<Options>,
    mut kept: ResMut<Kept>,
    (files, mut projects): (Res<Files>, ResMut<Projects>),
    mut show: ResMut<Show>,
    mut rig: Local<Rig>,
) {
    let robots = &files.0.robots;
    let asked = contents(ui, &session, &options, &kept, robots, &mut rig);
    // Quitting, or opening another project, asks first while one is open.
    let editing = rig.editing.is_some();
    if projects.edits.mount != editing {
        projects.edits.mount = editing;
    }
    if std::mem::take(&mut rig.dropped) {
        session.notice = Some(DROPPED.into());
    }
    // Nothing is written, nor marked as changed, until something is asked.
    let Some(ask) = asked else {
        return;
    };
    let ctx = ui.ctx().clone();
    act(
        ask,
        &mut session,
        &options,
        &mut kept,
        &mut show,
        &mut rig,
        &ctx,
    );
}

/// What the parts of the tree share while they are drawn.
struct View<'a> {
    tree: &'a Tree,
    cfg: &'a RobotConfig,
    editing: &'a mut Option<Editing>,
    arms: &'a mut Option<Arms>,
    /// The library's robots, to take arms from.
    robots: &'a [PathBuf],
    ask: Option<Ask>,
    /// The real robot while one is connected: then nothing can be changed,
    /// and each thing shows whether its topic arrives, as `traffic` tells.
    real: Option<&'a RealRobot>,
    /// The topics of the real robot that was connected last.
    offers: &'a [Offer],
}

fn contents(
    ui: &mut egui::Ui,
    session: &Session,
    options: &Options,
    kept: &Kept,
    robots: &[PathBuf],
    rig: &mut Rig,
) -> Option<Ask> {
    let real = session.real_robot();
    let robot = match rig.file.get(session, options) {
        Ok(robot) => robot,
        Err(e) => {
            let e = format!("The robot's file is not found: {e}");
            ui.colored_label(ui.visuals().error_fg_color, e);
            return None;
        }
    };
    rig.read(session, &robot);
    // Kept to choose from once disconnected: only copied when they change.
    if let Some(r) = real
        && !r.offers.is_empty()
        && r.offers != rig.offers
    {
        rig.offers.clone_from(&r.offers);
    }
    let mut undo = false;
    match real {
        Some(r) => {
            ui.label(REAL);
            if r.traffic.is_empty() {
                ui.weak(NO_TOPICS);
            }
        }
        None => {
            ui.label(ABOUT);
        }
    }
    if real.is_none() && kept.can_undo(&robot) {
        undo = ui.button("Undo").on_hover_text(UNDO).clicked();
    }
    if let Some(problem) = &rig.problem {
        ui.colored_label(ui.visuals().error_fg_color, problem.as_str());
    }
    ui.separator();
    // While a real robot is connected, a device being changed waits.
    let mut waits: Option<Editing> = None;
    let Rig {
        tree,
        editing,
        arms,
        arm_on,
        skin_on,
        offers,
        ..
    } = rig;
    let editing = match real {
        Some(_) => &mut waits,
        None => editing,
    };
    let mut v = View {
        tree,
        cfg: &session.cfg,
        editing,
        arms,
        robots,
        ask: None,
        real,
        offers: offers.as_slice(),
    };
    egui::ScrollArea::vertical()
        .id_salt("rig_tree")
        .auto_shrink([false, true])
        .show(ui, |ui| {
            body(ui, &mut v, arm_on);
            skin(ui, &mut v, skin_on);
            lost(ui, &mut v);
        });
    // Nothing changes while a real robot is connected.
    if real.is_some() {
        return None;
    }
    if undo { Some(Ask::Undo) } else { v.ask }
}

/// The dot of a thing on a real robot: green while its topic arrives, with
/// how often, red when the app listens for it and nothing came for 2 s, and
/// grey when it is simulated only. Hovering tells the topic.
fn dot(ui: &mut egui::Ui, live: &Live, traffic: &[Traffic]) {
    let heard = match live {
        Live::Hears(topic) => traffic.iter().find(|t| t.topic == topic.trim_matches('/')),
        _ => None,
    };
    let fresh = heard.filter(|t| t.age.is_some_and(|age| age < FRESH));
    let colour = match (heard, fresh) {
        (_, Some(_)) => egui::Color32::from_rgb(60, 180, 75),
        (Some(_), None) => ui.visuals().error_fg_color,
        (None, _) => ui.visuals().weak_text_color(),
    };
    let size = egui::vec2(10.0, 10.0);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::hover());
    ui.painter().circle_filled(rect.center(), 4.0, colour);
    response.on_hover_ui(|ui| {
        ui.label(match (live, heard, fresh) {
            (Live::Hears(topic), _, Some(t)) => {
                format!("'{topic}' arrives, {:.1} times a second.", t.rate)
            }
            (Live::Hears(topic), Some(_), None) => format!("Nothing came on '{topic}' for 2 s."),
            (Live::Hears(topic), None, _) => {
                format!("Simulated only: the app does not listen to '{topic}' on this connection.")
            }
            (Live::Commands(topics), ..) => {
                format!("The app sends to it on {topics}; nothing comes back.")
            }
            (Live::Simulated, ..) => {
                "Simulated only: nothing comes from the real robot for it.".to_owned()
            }
        });
    });
    if let Some(t) = fresh {
        ui.weak(format!("{:.0} Hz", t.rate));
    }
}

/// A part of the tree that folds, open at first.
fn node(
    ui: &mut egui::Ui,
    title: &str,
    salt: impl std::hash::Hash + std::fmt::Debug,
    add: impl FnOnce(&mut egui::Ui),
) {
    let title = RichText::new(title).strong();
    let header = egui::CollapsingHeader::new(title).id_salt(salt);
    header.default_open(true).show(ui, add);
}

/// The robot's body, or an arm robot's base, with what sits on it.
fn body(ui: &mut egui::Ui, v: &mut View<'_>, arm_on: &mut [String]) {
    let tree = v.tree;
    let title = if tree.arm_robot { "Base" } else { "Body" };
    node(ui, title, "rig_body", |ui| {
        add(ui, v, None, Spot::Body);
        rows(ui, v, &|at: &At| *at == At::Body, 0);
        if !tree.arm_robot {
            for k in 0..tree.arms.len() {
                arm(ui, v, k, arm_on);
            }
        }
    });
    if tree.arm_robot {
        arm(ui, v, 0, arm_on);
    }
}

/// The things that sit `here`, and what sits on the heads among them.
fn rows(ui: &mut egui::Ui, v: &mut View<'_>, here: &dyn Fn(&At) -> bool, depth: usize) {
    let tree = v.tree;
    for (n, item) in tree.items.iter().enumerate() {
        if !here(&item.at) {
            continue;
        }
        row(ui, v, n);
        if item.key != "pan_tilt" || depth > 2 {
            continue;
        }
        let h = item.i;
        ui.indent(("rig_head", h), |ui| {
            rows(ui, v, &|at: &At| *at == At::Head(h), depth + 1);
            add(ui, v, Some(("", tree.heads[h].as_str())), Spot::Head);
        });
    }
}

/// One thing: its name and kind, whether it is connected, and buttons to
/// change it, move it and take it off.
fn row(ui: &mut egui::Ui, v: &mut View<'_>, n: usize) {
    let tree = v.tree;
    let item = &tree.items[n];
    let mut ask = None;
    if let Some(real) = v.real {
        ui.horizontal(|ui| {
            dot(ui, &item.live, &real.traffic);
            ui.label(RichText::new(item.name.as_str()).strong());
            ui.weak(item.kind);
            if item.connected == Some(false) {
                ui.weak("not connected");
            }
            if let Some(now) = reading(&real.readings, item) {
                ui.label(now).on_hover_text(READING);
            }
        });
        return;
    }
    ui.horizontal(|ui| {
        ui.label(RichText::new(item.name.as_str()).strong());
        ui.weak(item.kind);
        if let At::Lost(on) = &item.at {
            ui.weak(format!("on {on}"));
        }
        if let Some(mut on) = item.connected {
            let tick = ui.checkbox(&mut on, "Connected");
            if tick.on_hover_text(CONNECTED).changed() {
                ask = Some(Ask::Connected(item.key, item.i, on));
            }
        }
        let here = is_device(item.key);
        let help = if here { EDIT_HERE } else { EDIT_SENSOR };
        if ui.small_button("Edit").on_hover_text(help).clicked() {
            ask = Some(match here {
                true => Ask::Edit(item.key, item.i),
                false => Ask::Sensor(item.key, item.i),
            });
        }
        let moves = item.moves;
        if moves && let Some(on) = move_menu(ui, tree, item) {
            ask = Some(Ask::Move(item.key, item.i, on));
        }
        let remove = ui.add_enabled(!item.busy, egui::Button::new("Remove"));
        let remove = remove.on_disabled_hover_text(HEAD_BUSY);
        if remove.on_hover_text(REMOVE).clicked() {
            ask = Some(Ask::Remove(item.key, item.i));
        }
    });
    let (cfg, offers) = (v.cfg, v.offers);
    let editing = v.editing.as_mut();
    if let Some(e) = editing.filter(|e| e.key == item.key && e.i == item.i) {
        match editor(ui, e, cfg, offers) {
            Some(true) => ask = Some(Ask::Save),
            Some(false) => *v.editing = None,
            None => {}
        }
    }
    if ask.is_some() {
        v.ask = ask;
    }
}

/// Whether the window changes a thing of `key` itself, rather than Choose
/// sensors.
fn is_device(key: &str) -> bool {
    DEVICES.contains(&key)
}

/// The things that the window changes itself, by their keys.
const DEVICES: [&str; 12] = [
    "light",
    "pan_tilt",
    "touch",
    "gps",
    "compass",
    "barometer",
    "radar",
    "gas_sensor",
    "microphone",
    "encoders",
    "battery",
    "event_camera",
];

/// What a link is called in the window.
fn link_name(link: &str) -> &str {
    if link == TOOL { "tool point" } else { link }
}

/// The places that `item` can move to. Returns its new `on`, none for the
/// body.
fn move_menu(ui: &mut egui::Ui, tree: &Tree, item: &Item) -> Option<Option<String>> {
    let mut to = None;
    let menu = ui.menu_button("Move…", |ui| {
        if item.at != At::Body && ui.button("Onto the body").clicked() {
            to = Some(None);
        }
        for (h, head) in tree.heads.iter().enumerate() {
            // A head does not sit on another head.
            if item.key == "pan_tilt" || item.at == At::Head(h) {
                continue;
            }
            if ui.button(format!("Onto the head {head}")).clicked() {
                to = Some(Some(head.clone()));
            }
        }
        for a in &tree.arms {
            ui.menu_button(format!("Onto {}", a.name), |ui| {
                for link in &a.links {
                    if ui.button(link_name(link)).clicked() {
                        to = Some(Some(format!("{}{link}", a.prefix)));
                    }
                }
            });
        }
        if !tree.skin.is_empty() {
            ui.menu_button("Onto the 3D model", |ui| {
                for link in &tree.skin {
                    if ui.button(link.as_str()).clicked() {
                        to = Some(Some(link.clone()));
                    }
                }
            });
        }
        if to.is_some() {
            ui.close();
        }
    });
    menu.response.on_hover_text(MOVE);
    to
}

/// An arm: its model, its tools and what sits on its links.
fn arm(ui: &mut egui::Ui, v: &mut View<'_>, k: usize, arm_on: &mut [String]) {
    let tree = v.tree;
    let Some(a) = tree.arms.get(k) else {
        return;
    };
    node(ui, &a.title, ("rig_arm", k), |ui| {
        if let Some(real) = v.real {
            arm_now(ui, v, a, k, real);
            return;
        }
        let mut ask = None;
        ui.horizontal(|ui| {
            ui.weak(a.model.as_str());
            if a.first {
                let edit = ui.small_button("Edit");
                if edit.on_hover_text(EDIT_ARM).clicked() {
                    ask = Some(Ask::Properties);
                }
            }
            if tree.carrier {
                let remove = ui.add_enabled(!a.busy, egui::Button::new("Remove"));
                let remove = remove.on_disabled_hover_text(ARM_BUSY);
                if remove.on_hover_text(REMOVE_ARM).clicked() {
                    ask = Some(Ask::RemoveArm(k));
                }
            }
        });
        // As on the body, + Add… comes first: a sensor, a light or such for
        // the link chosen, at first the wrist.
        if let Some(on) = arm_on.get_mut(k) {
            ui.horizontal(|ui| {
                add(ui, v, Some((a.prefix.as_str(), on.as_str())), Spot::Arm);
                ui.label("on").on_hover_text(ADD_ON);
                egui::ComboBox::from_id_salt(("rig_on", k))
                    .selected_text(link_name(on))
                    .show_ui(ui, |ui| {
                        for link in &a.links {
                            ui.selectable_value(on, link.clone(), link_name(link));
                        }
                    });
            });
        }
        let mut force = a.force_torque;
        let tick = ui.checkbox(&mut force, "Force-torque sensor at the wrist");
        if tick.on_hover_text(FORCE).changed() {
            ask = Some(Ask::ForceTorque(k, force));
        }
        if a.force_torque {
            ui.horizontal(|ui| {
                ui.weak("Its readings on the real robot");
                let edit = ui.small_button("Edit");
                if edit.on_hover_text(EDIT_FORCE).clicked() {
                    ask = Some(Ask::Edit("force_torque", k));
                }
            });
            let (cfg, offers) = (v.cfg, v.offers);
            let editing = v.editing.as_mut();
            if let Some(e) = editing.filter(|e| e.key == "force_torque" && e.i == k) {
                match editor(ui, e, cfg, offers) {
                    Some(true) => ask = Some(Ask::Save),
                    Some(false) => *v.editing = None,
                    None => {}
                }
            }
        }
        ui.label(RichText::new("Tools and end-effectors").strong());
        for (t, (name, kind)) in a.tools.iter().enumerate() {
            ui.horizontal(|ui| {
                let fitted = ui.radio(a.fitted == t, name.as_str());
                if fitted.on_hover_text(FITTED).clicked() && a.fitted != t {
                    ask = Some(Ask::Fit(k, t));
                }
                ui.weak(tool_kind(*kind));
                // The first is the arm's own: its flange or its gripper.
                if t > 0 {
                    let remove = ui.small_button("Remove");
                    if remove.on_hover_text(REMOVE_TOOL).clicked() {
                        ask = Some(Ask::RemoveTool(k, t));
                    }
                }
            });
        }
        if let Some(base) = tool_menu(ui) {
            ask = Some(Ask::AddTool(k, base));
        }
        for link in &a.groups {
            ui.label(RichText::new(format!("On {}", link_name(link))).strong());
            ui.indent(("rig_link", k, link.as_str()), |ui| {
                let here = |at: &At| matches!(at, At::Arm(j, l) if *j == k && l == link);
                rows(ui, v, &here, 0);
            });
        }
        if !a.touches.is_empty() {
            ui.weak(a.touches.as_str());
        }
        if ask.is_some() {
            v.ask = ask;
        }
    });
}

/// An arm of a real robot, as it is: its joints' dot, its force-torque
/// sensor's, with the force that it measured last, its tools and what sits
/// on its links.
fn arm_now(ui: &mut egui::Ui, v: &mut View<'_>, a: &ArmNode, k: usize, real: &RealRobot) {
    ui.horizontal(|ui| {
        dot(ui, &a.live, &real.traffic);
        ui.label("Joint angles");
        ui.weak(a.model.as_str());
    });
    if a.force_torque {
        ui.horizontal(|ui| {
            dot(ui, &a.force_live, &real.traffic);
            ui.label("Force-torque sensor at the wrist");
            if let Some([fx, fy, fz, ..]) = real.readings.force.get(k).copied().flatten() {
                let force = (fx * fx + fy * fy + fz * fz).sqrt();
                ui.label(format!("{force:.1} N")).on_hover_text(READING);
            }
        });
    }
    for (t, (name, kind)) in a.tools.iter().enumerate() {
        ui.horizontal(|ui| {
            let fitted = if a.fitted == t { "fitted at start" } else { "" };
            ui.label(name.as_str());
            ui.weak(tool_kind(*kind));
            ui.weak(fitted);
        });
    }
    for link in &a.groups {
        ui.label(RichText::new(format!("On {}", link_name(link))).strong());
        ui.indent(("rig_link", k, link.as_str()), |ui| {
            let here = |at: &At| matches!(at, At::Arm(j, l) if *j == k && l == link);
            rows(ui, v, &here, 0);
        });
    }
}

/// The ready-made tools to add to an arm. Returns the one chosen.
fn tool_menu(ui: &mut egui::Ui) -> Option<&'static str> {
    let mut tool = None;
    let menu = ui.menu_button("+ Add a tool…", |ui| {
        for base in robo_msgs::READY_MADE_TOOLS {
            if ui.button(tool_label(base)).clicked() {
                tool = Some(base);
                ui.close();
            }
        }
    });
    menu.response.on_hover_text(ADD_TOOL);
    tool
}

/// A ready-made tool's name in + Add a tool…: for a real one, its model.
fn tool_label(base: &'static str) -> &'static str {
    match base {
        "robotiq_2f_85" => "Robotiq 2F-85 gripper, opens 85 mm",
        "robotiq_2f_140" => "Robotiq 2F-140 gripper, opens 140 mm",
        "onrobot_rg2" => "OnRobot RG2 gripper, opens 110 mm",
        "franka_hand" => "Franka Hand gripper, opens 80 mm",
        _ => base,
    }
}

/// What a tool does, in a word or two.
fn tool_kind(kind: ToolKind) -> &'static str {
    match kind {
        ToolKind::None => "bare flange",
        ToolKind::Gripper => "gripper",
        ToolKind::Suction => "suction cup",
        ToolKind::Magnet => "magnet",
        ToolKind::Pen => "pen",
        ToolKind::Torch => "welding torch",
        ToolKind::Screwdriver => "screwdriver",
    }
}

/// The links of the robot's 3D model, with what sits on them.
fn skin(ui: &mut egui::Ui, v: &mut View<'_>, skin_on: &mut String) {
    let tree = v.tree;
    if tree.skin.is_empty() {
        return;
    }
    node(ui, "3D model", "rig_skin", |ui| {
        ui.weak(SKIN);
        for link in &tree.skin_groups {
            ui.label(RichText::new(format!("On {link}")).strong());
            ui.indent(("rig_skin", link.as_str()), |ui| {
                let here = |at: &At| matches!(at, At::Skin(l) if l == link);
                rows(ui, v, &here, 0);
            });
        }
        if v.real.is_some() {
            return;
        }
        ui.horizontal(|ui| {
            ui.label("Add on").on_hover_text(ADD_ON);
            egui::ComboBox::from_id_salt("rig_skin_on")
                .selected_text(skin_on.as_str())
                .show_ui(ui, |ui| {
                    for link in &tree.skin {
                        ui.selectable_value(skin_on, link.clone(), link.as_str());
                    }
                });
            add(ui, v, Some(("", skin_on.as_str())), Spot::Skin);
        });
    });
}

/// Things on parts that the robot does not have.
fn lost(ui: &mut egui::Ui, v: &mut View<'_>) {
    if !v.tree.lost {
        return;
    }
    node(ui, "Not found", "rig_lost", |ui| {
        ui.weak(LOST);
        rows(ui, v, &|at: &At| matches!(at, At::Lost(_)), 0);
    });
}

/// The menu + Add…: what can go on this part. `on`: the part, as its arm's
/// prefix and its name, or none for the body.
fn add(ui: &mut egui::Ui, v: &mut View<'_>, on: Option<(&str, &str)>, spot: Spot) {
    // Nothing is added while a real robot is connected.
    if v.real.is_some() {
        return;
    }
    let (cfg, tree) = (v.cfg, v.tree);
    let (mut what, mut arm) = (None, None);
    let menu = ui.menu_button("+ Add…", |ui| {
        ui.menu_button("Sensor", |ui| sensor_menu(ui, cfg, spot, &mut what));
        if !tree.arm_robot {
            ui.menu_button("Light", |ui| {
                for (kind, name, about) in LIGHTS {
                    if pick(ui, name, about) {
                        what = Some(What::Light(kind));
                    }
                }
            });
            // A head does not sit on another head.
            if spot != Spot::Head {
                models(ui, Kit::Head, &mut what);
            }
            models(ui, Kit::Radar, &mut what);
            models(ui, Kit::Gas, &mut what);
            if pick(ui, "Microphone", MICROPHONE_ABOUT) {
                what = Some(What::Microphone);
            }
            models(ui, Kit::EventCamera, &mut what);
        }
        if spot == Spot::Body && !tree.arm_robot {
            if cfg.gps().is_none() {
                models(ui, Kit::Gps, &mut what);
            }
            if cfg.compass().is_none() {
                models(ui, Kit::Compass, &mut what);
            }
            if cfg.barometer().is_none() {
                models(ui, Kit::Barometer, &mut what);
            }
            if cfg.battery().is_none() {
                models(ui, Kit::Battery, &mut what);
            }
            let encoders = can_count_wheels(cfg) && cfg.encoders().is_none();
            if encoders && pick(ui, "Wheel encoders", ENCODERS_ABOUT) {
                what = Some(What::Encoders);
            }
        }
        if pick(ui, "Touch sensor", "Tells when this part touches something") {
            what = Some(What::Touch);
        }
        if spot == Spot::Body && tree.carrier {
            ui.menu_button("Arm", |ui| {
                let all = properties::arm_list(v.arms, v.robots);
                if all.is_empty() {
                    ui.label(NO_ARMS);
                }
                for (name, file) in all {
                    let button = ui.button(name.as_str());
                    if button.on_hover_text(file.display().to_string()).clicked() {
                        arm = Some(file.clone());
                    }
                }
            });
        }
        if what.is_some() || arm.is_some() {
            ui.close();
        }
    });
    menu.response.on_hover_text(ADD);
    if let Some(file) = arm {
        v.ask = Some(Ask::AddArm(file));
    } else if let Some(what) = what {
        let on = on.map(|(prefix, link)| format!("{prefix}{link}"));
        v.ask = Some(Ask::Add(what, on));
    }
}

/// Whether the robot has wheels or tracks for encoders to count: it drives,
/// and is no boat.
fn can_count_wheels(cfg: &RobotConfig) -> bool {
    matches!(&cfg.kind, RobotKind::Mobile(m) if m.drive != Drive::Boat)
}

/// A menu of the models of `kit`, to add one like the model chosen.
fn models(ui: &mut egui::Ui, kit: Kit, what: &mut Option<What>) {
    let (text, about) = kit.words();
    let menu = ui.menu_button(text, |ui| {
        let mut m = 0;
        while let Some(name) = kit.model(m) {
            if ui.button(name).clicked() {
                *what = Some(kit.what(m));
            }
            m += 1;
        }
    });
    menu.response.on_hover_text(about);
}

/// The models of `kit` to take the numbers from; `now`: the one whose
/// numbers it has. Returns the one chosen.
fn like(ui: &mut egui::Ui, kit: Kit, now: Option<usize>) -> Option<usize> {
    let mut chosen = None;
    ui.horizontal(|ui| {
        ui.label("Like").on_hover_text(LIKE);
        let shown = now.and_then(|m| kit.model(m));
        egui::ComboBox::from_id_salt(("rig_like", kit.words().0))
            .width(220.0)
            .selected_text(shown.unwrap_or("its own numbers"))
            .show_ui(ui, |ui| {
                let mut m = 0;
                while let Some(name) = kit.model(m) {
                    let item = ui.selectable_label(now == Some(m), name);
                    if item.clicked() && now != Some(m) {
                        chosen = Some(m);
                    }
                    m += 1;
                }
            });
    });
    chosen
}

/// A button in a menu, with what it does. Returns whether it was clicked.
fn pick(ui: &mut egui::Ui, text: &str, about: &str) -> bool {
    ui.button(text).on_hover_text(about).clicked()
}

/// The sensors that can go on a part, by kind and model.
fn sensor_menu(ui: &mut egui::Ui, cfg: &RobotConfig, spot: Spot, what: &mut Option<What>) {
    for (key, name, about) in fit::kinds() {
        // The IMU and the bumper are the body's own.
        let here = spot == Spot::Body || fit::on_arm_too(key);
        if !here || !fit::can_add(cfg, key) {
            continue;
        }
        if fit::model_name(key, 0).is_none() {
            if pick(ui, name, about) {
                *what = Some(What::Sensor(key, 0));
            }
            continue;
        }
        let menu = ui.menu_button(name, |ui| {
            let mut m = 0;
            while let Some(model) = fit::model_name(key, m) {
                if ui.button(model).clicked() {
                    *what = Some(What::Sensor(key, m));
                }
                m += 1;
            }
        });
        menu.response.on_hover_text(about);
    }
}

/// The fields of a light, a head or such while it is changed, and how it
/// talks to a real robot, with `seen`: the topics of the real robot that was
/// connected last. Returns Some(true) to save it, Some(false) to leave it as
/// it was.
fn editor(ui: &mut egui::Ui, e: &mut Editing, cfg: &RobotConfig, seen: &[Offer]) -> Option<bool> {
    let mut done = None;
    let frame = egui::Frame::group(ui.style());
    frame.show(ui, |ui| {
        let good = match &mut e.device {
            Device::Light(l) => light_fields(ui, l),
            Device::PanTilt(h) => {
                ui.weak(format!("What sits on it has on = {:?}.", h.name));
                let now = HEADS
                    .iter()
                    .position(|m| (m.1, m.2, m.3) == (h.pan, h.tilt, h.speed));
                if let Some(m) = like(ui, Kit::Head, now) {
                    (_, h.pan, h.tilt, h.speed) = HEADS[m];
                }
                metres(ui, "At", &mut h.position);
                degrees(ui, "Pans", &mut h.pan, PAN);
                degrees(ui, "Tilts", &mut h.tilt, TILTS);
                number(ui, "Speed", &mut h.speed, ("°/s", 1.0), SPEED);
                let tick = ui.checkbox(&mut h.command, "Turned on the real robot");
                tick.on_hover_text(COMMAND_HEAD);
                true
            }
            Device::Gps(g) => {
                let now = GPS_MODELS
                    .iter()
                    .position(|m| (m.1, m.2) == (g.noise, g.rate));
                if let Some(m) = like(ui, Kit::Gps, now) {
                    (_, g.noise, g.rate) = GPS_MODELS[m];
                }
                metres(ui, "At", &mut g.position);
                number(ui, "Noise", &mut g.noise, (" m", 0.01), NOISE);
                number(ui, "Fixes a second", &mut g.rate, ("", 0.1), RATE);
                true
            }
            Device::Compass(c) => {
                let now = COMPASSES.iter().position(|m| m.1 == c.noise);
                if let Some(m) = like(ui, Kit::Compass, now) {
                    c.noise = COMPASSES[m].1;
                }
                number(ui, "Noise", &mut c.noise, ("°", 0.1), NOISE);
                true
            }
            Device::Barometer(b) => {
                let now = BAROMETERS.iter().position(|m| m.1 == b.noise);
                if let Some(m) = like(ui, Kit::Barometer, now) {
                    b.noise = BAROMETERS[m].1;
                }
                number(ui, "Noise", &mut b.noise, (" m", 0.01), NOISE);
                true
            }
            Device::Radar(r) => radar_fields(ui, r),
            Device::Gas(g) => {
                let now = GAS_SENSORS.iter().position(|m| m.1 == g.kind);
                if let Some(m) = like(ui, Kit::Gas, now) {
                    g.kind = GAS_SENSORS[m].1.to_owned();
                }
                let good = word_field(ui, ("Gas", GAS), &mut g.kind, false);
                metres(ui, "At", &mut g.position);
                number(ui, "Noise", &mut g.noise, (" mg/m³", 0.05), NOISE);
                good
            }
            Device::Microphone(m) => {
                metres(ui, "At", &mut m.position);
                number(ui, "Noise", &mut m.noise, (" dB", 0.1), NOISE);
                true
            }
            Device::Touch(t) => {
                let good = name_field(ui, &mut t.name, false);
                metres(ui, "At", &mut t.position);
                number(ui, "Feels within", &mut t.radius, (" m", 0.005), RADIUS);
                good
            }
            Device::Encoders(e) => encoder_fields(ui, e),
            Device::Battery(b) => battery_fields(ui, b),
            Device::EventCamera(c) => event_fields(ui, c),
            Device::ForceTorque(..) => {
                ui.weak("The force-torque sensor at the wrist");
                true
            }
        };
        let wired = match e.device.wire(&cfg.topics, e.i) {
            Some((key, w, usual)) => wire_fields(ui, key, w, &usual, seen),
            None => true,
        };
        let good = good && wired;
        ui.horizontal(|ui| {
            let save = ui.add_enabled(good, egui::Button::new("Save"));
            let save = save.on_disabled_hover_text(FIX_FIRST);
            if save.on_hover_text(SAVE).clicked() {
                done = Some(true);
            }
            if ui.button("Cancel").clicked() {
                done = Some(false);
            }
        });
    });
    done
}

/// A light's fields. Returns whether they can be so.
fn light_fields(ui: &mut egui::Ui, l: &mut Light) -> bool {
    let good = name_field(ui, &mut l.name, true);
    ui.horizontal(|ui| {
        ui.label("Kind");
        egui::ComboBox::from_id_salt("rig_light_kind")
            .selected_text(light_kind(l.kind))
            .show_ui(ui, |ui| {
                for (kind, name, about) in LIGHTS {
                    let item = ui.selectable_value(&mut l.kind, kind, name);
                    item.on_hover_text(about);
                }
            });
    });
    metres(ui, "At", &mut l.position);
    ui.horizontal(|ui| {
        ui.label("Turned");
        let yaw = egui::DragValue::new(&mut l.yaw).suffix("°");
        ui.add(yaw.range(-180.0..=180.0)).on_hover_text(YAW);
        ui.label("down");
        let tilt = egui::DragValue::new(&mut l.tilt).suffix("°");
        ui.add(tilt.range(-90.0..=90.0)).on_hover_text(TILT);
    });
    ui.horizontal(|ui| {
        ui.label("Colour");
        ui.color_edit_button_srgb(&mut l.colour);
        ui.label("Brightness");
        let lumens = egui::DragValue::new(&mut l.lumens)
            .speed(10.0)
            .suffix(" lm");
        ui.add(lumens.range(0.0..=100_000.0)).on_hover_text(LUMENS);
    });
    if l.kind == LightKind::Spot {
        number(ui, "Cone", &mut l.cone, ("°", 0.5), CONE);
    }
    let tick = ui.checkbox(&mut l.on_at_start, "On at start");
    tick.on_hover_text(ON_AT_START);
    let tick = ui.checkbox(&mut l.command, "Switched on the real robot");
    tick.on_hover_text(COMMAND);
    good
}

/// A radar's fields. Returns whether they can be so.
fn radar_fields(ui: &mut egui::Ui, r: &mut Radar) -> bool {
    let good = name_field(ui, &mut r.name, true);
    let now = RADARS
        .iter()
        .position(|m| (m.1, m.2, m.3) == (r.fov, r.range, r.resolution));
    if let Some(m) = like(ui, Kit::Radar, now) {
        (_, r.fov, r.range, r.resolution) = RADARS[m];
    }
    metres(ui, "At", &mut r.position);
    ui.horizontal(|ui| {
        ui.label("Turned").on_hover_text(LOOKS);
        let yaw = egui::DragValue::new(&mut r.yaw).suffix("°");
        ui.add(yaw.range(-180.0..=180.0)).on_hover_text(LOOKS);
    });
    number(ui, "Sees across", &mut r.fov, ("°", 1.0), FOV);
    number(ui, "Sees up to", &mut r.range, (" m", 0.5), RANGE);
    number(ui, "Beams apart", &mut r.resolution, ("°", 0.1), BEAMS);
    good
}

/// Wheel encoders' fields. Returns whether they can be so.
fn encoder_fields(ui: &mut egui::Ui, e: &mut Encoders) -> bool {
    ui.horizontal(|ui| {
        ui.label("Ticks a turn").on_hover_text(TICKS);
        let ticks = egui::DragValue::new(&mut e.ticks_per_rev).speed(1.0);
        ui.add(ticks.range(1..=1_000_000)).on_hover_text(TICKS);
    });
    number(ui, "Miscounts", &mut e.noise, ("", 0.001), MISCOUNT);
    e.noise = e.noise.min(0.5);
    ui.horizontal(|ui| {
        ui.label("Wheel joints").on_hover_text(JOINTS);
        for joint in &mut e.joints {
            let field = egui::TextEdit::singleline(joint).desired_width(120.0);
            crate::text_menu::menu(&ui.add(field).on_hover_text(JOINTS), true);
        }
    });
    let named = e.joints.iter().all(|j| !j.trim().is_empty());
    if !named {
        ui.colored_label(ui.visuals().error_fg_color, JOINTS);
    }
    named
}

/// A battery's fields. Returns whether they can be so.
fn battery_fields(ui: &mut egui::Ui, b: &mut Battery) -> bool {
    let now = BATTERIES
        .iter()
        .position(|m| (m.1, m.2) == (b.capacity, b.volts));
    if let Some(m) = like(ui, Kit::Battery, now) {
        (_, b.capacity, b.volts) = BATTERIES[m];
    }
    number(ui, "Holds", &mut b.capacity, (" Wh", 1.0), CAPACITY);
    number(ui, "Draws standing", &mut b.idle, (" W", 0.5), IDLE);
    number(ui, "More per m/s", &mut b.per_speed, (" W", 0.5), PER_SPEED);
    number(ui, "Full at start", &mut b.start, (" %", 1.0), START);
    b.start = b.start.min(100.0);
    ui.horizontal(|ui| {
        ui.label("Volts").on_hover_text(VOLTS);
        for v in &mut b.volts {
            let drag = egui::DragValue::new(v).speed(0.1).suffix(" V");
            ui.add(drag.range(0.0..=1000.0)).on_hover_text(VOLTS);
        }
    });
    let [empty, full] = b.volts;
    b.capacity > 0.0 && empty <= full
}

/// An event camera's fields. Returns whether they can be so.
fn event_fields(ui: &mut egui::Ui, c: &mut EventCamera) -> bool {
    let good = name_field(ui, &mut c.name, true);
    let now = EVENT_CAMERAS.iter().position(|m| m.1 == c.size);
    if let Some(m) = like(ui, Kit::EventCamera, now) {
        c.size = EVENT_CAMERAS[m].1;
    }
    metres(ui, "At", &mut c.position);
    ui.horizontal(|ui| {
        ui.label("Turned").on_hover_text(LOOKS);
        let yaw = egui::DragValue::new(&mut c.yaw).suffix("°");
        ui.add(yaw.range(-180.0..=180.0)).on_hover_text(LOOKS);
        ui.label("down");
        let tilt = egui::DragValue::new(&mut c.tilt).suffix("°");
        ui.add(tilt.range(-90.0..=90.0)).on_hover_text(TILT);
    });
    ui.horizontal(|ui| {
        ui.label("Pixels").on_hover_text(PIXELS);
        for v in &mut c.size {
            let drag = egui::DragValue::new(v).speed(1.0);
            ui.add(drag.range(1..=4096)).on_hover_text(PIXELS);
        }
    });
    number(ui, "Sees across", &mut c.fov, ("°", 1.0), FOV);
    c.fov = c.fov.clamp(1.0, 179.0);
    number(ui, "Sees up to", &mut c.range, (" m", 0.5), RANGE);
    number(ui, "Threshold", &mut c.threshold, ("", 0.01), THRESHOLD);
    c.threshold = c.threshold.clamp(0.01, 2.0);
    good && c.range > 0.0
}

/// How a device talks to a real robot: the topic, the message on it and,
/// for plain numbers, how they turn into its unit. `usual`: the topic that it
/// uses when none is chosen; `seen`: the topics of the real robot that was
/// connected last. Returns whether they can be so.
fn wire_fields(
    ui: &mut egui::Ui,
    key: &'static str,
    w: &mut Wire,
    usual: &str,
    seen: &[Offer],
) -> bool {
    let mut good = true;
    let header = egui::CollapsingHeader::new("On the real robot")
        .id_salt("rig_wire")
        .default_open(!w.is_usual());
    header.show(ui, |ui| {
        // A light or a head listens to the app; the others send readings.
        let commands = matches!(key, "light" | "pan_tilt");
        ui.weak(if commands { WIRE_SENDS } else { WIRE_READS });
        let messages = wire_messages(key);
        ui.horizontal(|ui| {
            ui.label("Topic").on_hover_text(TOPIC);
            let shown = match w.topic.trim() {
                "" => format!("usual: {usual}"),
                topic => topic.to_owned(),
            };
            egui::ComboBox::from_id_salt("rig_wire_topic")
                .width(220.0)
                .selected_text(shown)
                .show_ui(ui, |ui| {
                    let item = ui.selectable_label(w.topic.trim().is_empty(), "usual");
                    if item.on_hover_text(usual).clicked() {
                        w.topic.clear();
                    }
                    let mut none = true;
                    for o in seen.iter().filter(|o| fits(o, messages, commands)) {
                        none = false;
                        let item = ui.selectable_label(w.topic == o.topic, &o.topic);
                        if item.on_hover_text(&o.kind).clicked() {
                            w.topic.clone_from(&o.topic);
                            // Its message too, as the robot has it.
                            let m = messages.iter().position(|m| same_kind(&o.kind, m));
                            w.message = match m {
                                Some(m) if m > 0 => messages[m].to_owned(),
                                _ => String::new(),
                            };
                        }
                    }
                    if none {
                        ui.weak(NO_OFFERS);
                    }
                });
        });
        ui.horizontal(|ui| {
            ui.label("or type it").on_hover_text(TYPED);
            let field = egui::TextEdit::singleline(&mut w.topic)
                .hint_text(usual)
                .desired_width(220.0);
            crate::text_menu::menu(&ui.add(field).on_hover_text(TYPED), true);
        });
        let topic = w.topic.trim().trim_matches('/');
        let offered = |o: &Offer| o.topic.trim_matches('/') == topic;
        if !topic.is_empty() && !seen.is_empty() && !seen.iter().any(offered) {
            ui.colored_label(orange(), NOT_OFFERED);
        }
        let at = match w.message.as_str() {
            "" => Some(0),
            m => messages.iter().position(|x| *x == m),
        };
        let message = at.and_then(|k| messages.get(k).copied());
        let plain = message.is_some_and(plain_number);
        ui.horizontal(|ui| {
            ui.label("Message").on_hover_text(MESSAGE);
            let shown = match at {
                Some(k) => messages.get(k).copied().unwrap_or_default(),
                None => w.message.as_str(),
            };
            egui::ComboBox::from_id_salt("rig_wire_message")
                .width(220.0)
                .selected_text(shown)
                .show_ui(ui, |ui| {
                    for (k, m) in messages.iter().enumerate() {
                        if ui.selectable_label(at == Some(k), *m).clicked() {
                            w.message = match k {
                                0 => String::new(),
                                _ => (*m).to_owned(),
                            };
                        }
                    }
                });
        });
        if at.is_none() {
            ui.colored_label(ui.visuals().error_fg_color, BAD_MESSAGE);
            good = false;
        }
        if !plain {
            return;
        }
        ui.horizontal(|ui| {
            ui.label("Scale").on_hover_text(SCALE);
            let scale = egui::DragValue::new(&mut w.scale).speed(0.01);
            ui.add(scale).on_hover_text(SCALE);
            ui.label("Offset").on_hover_text(OFFSET);
            let offset = egui::DragValue::new(&mut w.offset).speed(0.1);
            ui.add(offset).on_hover_text(OFFSET);
        });
        ui.weak(numbers(key));
        if w.scale == 0.0 || !w.scale.is_finite() || !w.offset.is_finite() {
            ui.colored_label(ui.visuals().error_fg_color, BAD_SCALE);
            good = false;
        }
    });
    good
}

/// Whether the robot has `o` as a device of `messages` needs: a topic that
/// it sends on, or with `commands` one that it listens to.
fn fits(o: &Offer, messages: &[&str], commands: bool) -> bool {
    o.listens == commands && messages.iter().any(|m| same_kind(&o.kind, m))
}

/// Whether a topic's type, such as "std_msgs/msg/Float32", is `message`,
/// such as "std_msgs/Float32".
fn same_kind(kind: &str, message: &str) -> bool {
    match kind.split_once("/msg/") {
        Some((package, name)) => message.split_once('/') == Some((package, name)),
        None => kind == message,
    }
}

/// Whether `message` is a plain number, which Scale and Offset turn.
fn plain_number(message: &str) -> bool {
    let multi = matches!(message, "std_msgs/Bool" | "std_msgs/Float64MultiArray");
    message.starts_with("std_msgs/") && !multi
}

/// What a device's plain numbers mean, after Scale and Offset.
fn numbers(key: &str) -> &'static str {
    match key {
        "compass" => {
            "The robot's number × Scale + Offset: which way it faces, in degrees from \
                      north, clockwise."
        }
        "barometer" => "The robot's number × Scale + Offset: how high it is, in metres.",
        "gas_sensor" => {
            "The robot's number × Scale + Offset: how much gas, in mg/m³, as the \
                         simulation measures it."
        }
        "microphone" => "The robot's number × Scale + Offset: how loud, in dB.",
        "battery" => "The robot's number × Scale + Offset: how full it is, in percent.",
        "event_camera" => "The robot's number × Scale + Offset: how many events it counted.",
        "light" => {
            "The brightness, from 0 to 1, − Offset, ÷ Scale: the number sent. A UInt8 \
                    goes from 0 to 255."
        }
        _ => "The robot's number × Scale + Offset.",
    }
}

/// What a device of a real robot said last, in words: none before it said
/// anything, and for things that only listen.
fn reading(r: &Readings, item: &Item) -> Option<String> {
    let i = item.i;
    let text = match item.key {
        "gps" => {
            let [lat, lon, _] = r.gps?;
            format!("{lat:.6}°, {lon:.6}°")
        }
        "compass" => format!("{:.0}° from north", r.heading?),
        "barometer" => format!("{:.1} m high", r.height?),
        "gas_sensor" => format!("{:.1} mg/m³", (*r.gas.get(i)?)?),
        "radar" => format!("{} points", r.radar.get(i)?.len()),
        "microphone" => format!("{:.0} dB", (*r.loudness.get(i)?)?),
        "battery" => format!("{:.0} %", r.battery.as_ref()?.percent),
        "event_camera" => format!("{:.0} events", (*r.events.get(i)?)?),
        "encoders" => {
            let wheels = r.wheels.as_ref()?;
            let [left, right] = wheels.position.map(|a| a / std::f64::consts::TAU);
            format!("{left:.1} and {right:.1} turns")
        }
        "pan_tilt" => {
            let [pan, tilt] = r.head(&item.name)?;
            format!("pan {pan:.0}°, tilt {tilt:.0}°")
        }
        _ => return None,
    };
    Some(text)
}

/// A name's field. Returns whether the name can be so.
fn name_field(ui: &mut egui::Ui, name: &mut String, may_be_empty: bool) -> bool {
    word_field(ui, ("Name", NAMING), name, may_be_empty)
}

/// A field of letters, digits and _, with its label and what it is for.
/// Returns whether the text can be so.
fn word_field(
    ui: &mut egui::Ui,
    (label, help): (&str, &str),
    name: &mut String,
    may_be_empty: bool,
) -> bool {
    let letters = name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_');
    let good = letters && (may_be_empty || !name.is_empty());
    ui.horizontal(|ui| {
        ui.label(label);
        let field = egui::TextEdit::singleline(name)
            .desired_width(120.0)
            .char_limit(40);
        crate::text_menu::menu(&ui.add(field).on_hover_text(help), true);
        if !good {
            ui.colored_label(ui.visuals().error_fg_color, BAD_NAME);
        }
    });
    good
}

/// Where a thing sits, in metres.
fn metres(ui: &mut egui::Ui, label: &str, at: &mut [f64; 3]) {
    ui.horizontal(|ui| {
        ui.label(label).on_hover_text(AT);
        for v in &mut *at {
            let drag = egui::DragValue::new(v).speed(0.01).suffix(" m");
            ui.add(drag).on_hover_text(AT);
        }
    });
}

/// From how far to how far a head turns, in degrees.
fn degrees(ui: &mut egui::Ui, label: &str, range: &mut [f64; 2], help: &str) {
    ui.horizontal(|ui| {
        ui.label(label).on_hover_text(help);
        for v in &mut *range {
            let drag = egui::DragValue::new(v).suffix("°");
            ui.add(drag.range(-180.0..=180.0)).on_hover_text(help);
        }
    });
}

/// One number, with its unit and how fast a drag changes it.
fn number(ui: &mut egui::Ui, label: &str, v: &mut f64, (unit, speed): (&str, f64), help: &str) {
    ui.horizontal(|ui| {
        ui.label(label).on_hover_text(help);
        let drag = egui::DragValue::new(v).speed(speed).suffix(unit);
        ui.add(drag.range(0.0..=f64::MAX)).on_hover_text(help);
    });
}

/// Does what the click asked for: opens another window, or changes the
/// robot's file and starts the robot again.
fn act(
    ask: Ask,
    session: &mut Session,
    options: &Options,
    kept: &mut Kept,
    show: &mut Show,
    rig: &mut Rig,
    ctx: &egui::Context,
) {
    let made = match ask {
        Ask::Sensor(key, i) => {
            kept.open_sensor(key, i);
            // Its coverage shows, as when Choose sensors opens.
            (show.fit, show.coverage) = (true, true);
            crate::dock::bring_to_front(ctx, "Choose sensors");
            return;
        }
        Ask::Properties => {
            show.properties = true;
            crate::dock::bring_to_front(ctx, "Robot properties");
            return;
        }
        Ask::Edit(key, i) => {
            rig.editing = editing(&session.cfg, key, i);
            return;
        }
        Ask::Undo => kept.undo_change().context(NOTHING),
        Ask::Save => match rig.editing.take() {
            Some(e) => {
                let robot = rig.file.get(session, options).ok();
                saved(&session.cfg, robot.as_deref(), e)
            }
            None => return,
        },
        ask => {
            let robot = rig.file.get(session, options).ok();
            made(&session.cfg, robot.as_deref(), &rig.tree, ask)
        }
    };
    match made {
        Ok(change) => {
            if fit::commit(session, options, kept, change) {
                rig.problem = None;
            }
        }
        Err(e) => rig.problem = Some(format!("{e:#}")),
    }
}

/// The change to the robot's file that `ask` makes.
fn made(cfg: &RobotConfig, robot: Option<&Path>, tree: &Tree, ask: Ask) -> anyhow::Result<Change> {
    let text = || -> anyhow::Result<String> {
        let robot = robot.context(NO_FILE)?;
        Ok(std::fs::read_to_string(robot)?)
    };
    match ask {
        Ask::Add(what, on) => added(cfg, what, on),
        Ask::AddArm(source) => {
            let robot = robot.context(NO_FILE)?;
            let to = robot.parent().unwrap_or(Path::new("."));
            let from = source.parent().unwrap_or(Path::new("."));
            let path = |old: &str| path_text(&relative(to, &from.join(old)));
            let arm = std::fs::read_to_string(&source)?;
            arm_added(cfg, &text()?, &arm, path)
        }
        Ask::AddTool(k, base) => {
            let a = tree.arms.get(k).context(GONE)?;
            let taken: Vec<&str> = a.tools.iter().map(|t| t.0.as_str()).collect();
            arm_edited(cfg, &text()?, k, ArmEdit::AddTool(base, &taken))
        }
        Ask::Connected(key, i, on) => connected(cfg, key, i, on),
        Ask::Remove(key, i) => removed(cfg, key, i),
        Ask::Move(key, i, on) => moved(cfg, key, i, on),
        Ask::RemoveArm(k) => arm_edited(cfg, &text()?, k, ArmEdit::Off),
        Ask::ForceTorque(k, on) => {
            let value = on.then(|| "true".to_owned());
            arm_edited(cfg, &text()?, k, ArmEdit::Key("force_torque", value))
        }
        Ask::Fit(k, t) => {
            let a = tree.arms.get(k).context(GONE)?;
            let name = &a.tools.get(t).context(GONE)?.0;
            // The first is fitted unless the file says another.
            let value = (t > 0).then(|| format!("{name:?}"));
            arm_edited(cfg, &text()?, k, ArmEdit::Key("start_tool", value))
        }
        Ask::RemoveTool(k, t) => {
            let a = tree.arms.get(k).context(GONE)?;
            anyhow::ensure!(t > 0 && t < a.tools.len(), GONE);
            let off = ArmEdit::RemoveTool(t - 1, a.fitted == t);
            arm_edited(cfg, &text()?, k, off)
        }
        Ask::Sensor(..) | Ask::Edit(..) | Ask::Save | Ask::Properties | Ask::Undo => {
            anyhow::bail!(NOTHING)
        }
    }
}

/// The light, head or such that `key` and `i` name, to change it.
fn editing(cfg: &RobotConfig, key: &'static str, i: usize) -> Option<Editing> {
    let device = match key {
        "light" => Device::Light(cfg.lights().get(i)?.clone()),
        "pan_tilt" => Device::PanTilt(cfg.pan_tilts().get(i)?.clone()),
        "touch" => Device::Touch(cfg.touches().get(i)?.clone()),
        "gps" => Device::Gps(cfg.gps()?.clone()),
        "compass" => Device::Compass(cfg.compass()?.clone()),
        "barometer" => Device::Barometer(cfg.barometer()?.clone()),
        "radar" => Device::Radar(cfg.radars().get(i)?.clone()),
        "gas_sensor" => Device::Gas(cfg.gas_sensors().get(i)?.clone()),
        "microphone" => Device::Microphone(cfg.microphones().get(i)?.clone()),
        "encoders" => Device::Encoders(cfg.encoders()?.clone()),
        "battery" => Device::Battery(cfg.battery()?.clone()),
        "event_camera" => Device::EventCamera(cfg.event_cameras().get(i)?.clone()),
        "force_torque" => {
            let a = cfg.all_arms().nth(i).filter(|a| a.force_torque)?;
            let usual = cfg.usual_topic("force_torque", i, "");
            Device::ForceTorque(a.force_torque_real.clone(), usual)
        }
        _ => return None,
    };
    Some(Editing { key, i, device })
}

/// Where a new thing sits: just off what it is `on`, or on the robot's body,
/// `share` of the way to its front and of its height.
fn new_place(cfg: &RobotConfig, on: bool, [ahead, up]: [f64; 2]) -> [f64; 3] {
    match fit::body(cfg) {
        Some([front, top, _]) if !on => [round(ahead * front), 0.0, round(up * top)],
        _ if on => [0.0, 0.0, 0.05],
        _ => [0.0, 0.0, 0.1],
    }
}

/// To the centimetre.
fn round(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

/// `base`, or base2, base3 and so on, whichever is not `taken`.
fn unique(base: &str, taken: &[&str]) -> String {
    if !taken.contains(&base) {
        return base.to_owned();
    }
    (2..)
        .map(|n| format!("{base}{n}"))
        .find(|n| !taken.contains(&n.as_str()))
        .unwrap_or_default()
}

/// The change that adds `what` on `on`, or with none on the robot's body.
fn added(cfg: &RobotConfig, what: What, on: Option<String>) -> anyhow::Result<Change> {
    let arm_robot = matches!(cfg.kind, RobotKind::Arm(_));
    if arm_robot && !matches!(what, What::Sensor(..) | What::Touch) {
        anyhow::bail!(ARM_ROBOT);
    }
    let sits = on.is_some();
    let at = |share| new_place(cfg, sits, share);
    let change = match what {
        What::Sensor(key, model) => {
            return fit::sensor_added(cfg, key, model, on).context(CANNOT);
        }
        What::Light(kind) => {
            let names: Vec<&str> = cfg.lights().iter().map(light_name).collect();
            let led = kind == LightKind::Led;
            let light = Light {
                name: unique(kind_word(kind), &names),
                position: at(LIGHT_AT),
                yaw: 0.0,
                tilt: if kind == LightKind::Spot { 10.0 } else { 0.0 },
                kind,
                colour: if led { [40, 220, 90] } else { [255, 255, 255] },
                lumens: if led { 5.0 } else { 800.0 },
                cone: 40.0,
                on_at_start: true,
                on,
                command: false,
                real: Wire::default(),
            };
            let mut all = cfg.lights().to_vec();
            all.push(light);
            Change::new("light", Some(list(&all, light_text)))
        }
        What::PanTilt(m) => {
            let names: Vec<&str> = cfg.pan_tilts().iter().map(|h| h.name.as_str()).collect();
            let (_, pan, tilt, speed) = *HEADS.get(m).context(GONE)?;
            let head = PanTilt {
                name: unique("head", &names),
                position: at(HEAD_AT),
                pan,
                tilt,
                speed,
                on,
                command: false,
                real: Wire::default(),
            };
            let mut all = cfg.pan_tilts().to_vec();
            all.push(head);
            Change::new("pan_tilt", Some(list(&all, head_text)))
        }
        What::Gps(m) => {
            anyhow::ensure!(cfg.gps().is_none(), HAS_ONE);
            let (_, noise, rate) = *GPS_MODELS.get(m).context(GONE)?;
            let gps = Gps {
                noise,
                rate,
                position: at(GPS_AT),
                ..Gps::default()
            };
            Change::new("gps", Some(gps_text(&gps)))
        }
        What::Compass(m) => {
            anyhow::ensure!(cfg.compass().is_none(), HAS_ONE);
            let (_, noise) = *COMPASSES.get(m).context(GONE)?;
            let compass = Compass {
                noise,
                ..Compass::default()
            };
            Change::new("compass", Some(compass_text(&compass)))
        }
        What::Barometer(m) => {
            anyhow::ensure!(cfg.barometer().is_none(), HAS_ONE);
            let (_, noise) = *BAROMETERS.get(m).context(GONE)?;
            let barometer = Barometer {
                noise,
                ..Barometer::default()
            };
            Change::new("barometer", Some(barometer_text(&barometer)))
        }
        What::Touch => {
            let names: Vec<&str> = cfg.touches().iter().map(|t| t.name.as_str()).collect();
            let touch = Touch {
                name: unique("touch", &names),
                position: at(TOUCH_AT),
                radius: 0.03,
                on,
            };
            let mut all = cfg.touches().to_vec();
            all.push(touch);
            Change::new("touch", Some(list(&all, touch_text)))
        }
        What::Radar(m) => {
            let (_, fov, range, resolution) = *RADARS.get(m).context(GONE)?;
            let names: Vec<&str> = cfg.radars().iter().map(Radar::called).collect();
            let radar = Radar {
                name: unique("radar", &names),
                position: at(RADAR_AT),
                yaw: 0.0,
                fov,
                range,
                resolution,
                on,
                real: Wire::default(),
            };
            let mut all = cfg.radars().to_vec();
            // With two or more, each needs a name.
            for r in &mut all {
                if r.name.trim().is_empty() {
                    r.name = "radar".to_owned();
                }
            }
            all.push(radar);
            Change::new("radar", Some(list(&all, radar_text)))
        }
        What::Gas(m) => {
            let (_, kind) = *GAS_SENSORS.get(m).context(GONE)?;
            let gas = GasSensor {
                position: at(GAS_AT),
                on,
                ..GasSensor::usual(kind)
            };
            let mut all = cfg.gas_sensors().to_vec();
            all.push(gas);
            Change::new("gas_sensor", Some(list(&all, gas_text)))
        }
        What::Microphone => {
            let microphone = Microphone {
                position: at(MICROPHONE_AT),
                on,
                ..Microphone::usual()
            };
            let mut all = cfg.microphones().to_vec();
            all.push(microphone);
            Change::new("microphone", Some(list(&all, microphone_text)))
        }
        What::EventCamera(m) => {
            let (_, size) = *EVENT_CAMERAS.get(m).context(GONE)?;
            let names: Vec<&str> = (cfg.event_cameras().iter())
                .map(EventCamera::called)
                .collect();
            let camera = EventCamera {
                name: unique("event_camera", &names),
                position: at(EVENT_AT),
                size,
                on,
                ..EventCamera::usual()
            };
            let mut all = cfg.event_cameras().to_vec();
            // With two or more, each needs a name.
            for c in &mut all {
                if c.name.trim().is_empty() {
                    c.name = "event_camera".to_owned();
                }
            }
            all.push(camera);
            Change::new("event_camera", Some(list(&all, event_text)))
        }
        What::Battery(m) => {
            anyhow::ensure!(cfg.battery().is_none(), HAS_ONE);
            let (_, capacity, volts) = *BATTERIES.get(m).context(GONE)?;
            let battery = Battery {
                capacity,
                volts,
                ..Battery::default()
            };
            Change::new("battery", Some(battery_text(&battery)))
        }
        What::Encoders => {
            anyhow::ensure!(can_count_wheels(cfg), CANNOT);
            anyhow::ensure!(cfg.encoders().is_none(), HAS_ONE);
            Change::new("encoders", Some(encoders_text(&Encoders::default())))
        }
    };
    Ok(change)
}

/// The change that connects thing `i` of `key`, or takes it off the line.
fn connected(cfg: &RobotConfig, key: &'static str, i: usize, on: bool) -> anyhow::Result<Change> {
    let value = match key {
        "gps" => {
            let mut gps = cfg.gps().context(GONE)?.clone();
            gps.connected = on;
            gps_text(&gps)
        }
        "compass" => {
            let mut compass = cfg.compass().context(GONE)?.clone();
            compass.connected = on;
            compass_text(&compass)
        }
        "barometer" => {
            let mut barometer = cfg.barometer().context(GONE)?.clone();
            barometer.connected = on;
            barometer_text(&barometer)
        }
        "encoders" => {
            let mut encoders = cfg.encoders().context(GONE)?.clone();
            encoders.connected = on;
            encoders_text(&encoders)
        }
        _ => return fit::sensor_change(cfg, key, i, Edit::Connected(on)).context(GONE),
    };
    Ok(Change::new(key, Some(value)))
}

/// The change that takes thing `i` of `key` off the robot.
fn removed(cfg: &RobotConfig, key: &'static str, i: usize) -> anyhow::Result<Change> {
    let value = match key {
        "light" => without(cfg.lights(), i, light_text)?,
        "pan_tilt" => without(cfg.pan_tilts(), i, head_text)?,
        "touch" => without(cfg.touches(), i, touch_text)?,
        "radar" => without(cfg.radars(), i, radar_text)?,
        "gas_sensor" => without(cfg.gas_sensors(), i, gas_text)?,
        "microphone" => without(cfg.microphones(), i, microphone_text)?,
        "event_camera" => without(cfg.event_cameras(), i, event_text)?,
        "gps" | "compass" | "barometer" | "encoders" | "battery" => None,
        _ => return fit::sensor_change(cfg, key, i, Edit::Remove).context(GONE),
    };
    Ok(Change::new(key, value))
}

/// The change that puts thing `i` of `key` on `on`, or with none on the
/// robot's body.
fn moved(
    cfg: &RobotConfig,
    key: &'static str,
    i: usize,
    on: Option<String>,
) -> anyhow::Result<Change> {
    let sits = on.is_some();
    match key {
        "light" => {
            let place = new_place(cfg, sits, LIGHT_AT);
            let put = |l: &mut Light| (l.position, l.on) = (place, on);
            reworked(cfg.lights(), i, key, light_text, put)
        }
        "pan_tilt" => {
            let place = new_place(cfg, sits, HEAD_AT);
            let put = |h: &mut PanTilt| (h.position, h.on) = (place, on);
            reworked(cfg.pan_tilts(), i, key, head_text, put)
        }
        "touch" => {
            let place = new_place(cfg, sits, TOUCH_AT);
            let put = |t: &mut Touch| (t.position, t.on) = (place, on);
            reworked(cfg.touches(), i, key, touch_text, put)
        }
        "radar" => {
            let place = new_place(cfg, sits, RADAR_AT);
            let put = |r: &mut Radar| (r.position, r.on) = (place, on);
            reworked(cfg.radars(), i, key, radar_text, put)
        }
        "gas_sensor" => {
            let place = new_place(cfg, sits, GAS_AT);
            let put = |g: &mut GasSensor| (g.position, g.on) = (place, on);
            reworked(cfg.gas_sensors(), i, key, gas_text, put)
        }
        "microphone" => {
            let place = new_place(cfg, sits, MICROPHONE_AT);
            let put = |m: &mut Microphone| (m.position, m.on) = (place, on);
            reworked(cfg.microphones(), i, key, microphone_text, put)
        }
        "event_camera" => {
            let place = new_place(cfg, sits, EVENT_AT);
            let put = |c: &mut EventCamera| (c.position, c.on) = (place, on);
            reworked(cfg.event_cameras(), i, key, event_text, put)
        }
        _ => fit::sensor_moved(cfg, key, i, on).context(GONE),
    }
}

/// The change that writes a light, a head or such as it was changed.
fn saved(cfg: &RobotConfig, robot: Option<&Path>, e: Editing) -> anyhow::Result<Change> {
    let (key, i) = (e.key, e.i);
    match e.device {
        Device::Light(new) => reworked(cfg.lights(), i, key, light_text, |l| *l = new),
        Device::PanTilt(new) => reworked(cfg.pan_tilts(), i, key, head_text, |h| *h = new),
        Device::Touch(new) => reworked(cfg.touches(), i, key, touch_text, |t| *t = new),
        Device::Gps(g) => Ok(Change::new(key, Some(gps_text(&g)))),
        Device::Compass(c) => Ok(Change::new(key, Some(compass_text(&c)))),
        Device::Barometer(b) => Ok(Change::new(key, Some(barometer_text(&b)))),
        Device::Radar(new) => reworked(cfg.radars(), i, key, radar_text, |r| *r = new),
        Device::Gas(new) => reworked(cfg.gas_sensors(), i, key, gas_text, |g| *g = new),
        Device::Microphone(new) => {
            reworked(cfg.microphones(), i, key, microphone_text, |m| *m = new)
        }
        Device::Encoders(e) => Ok(Change::new(key, Some(encoders_text(&e)))),
        Device::Battery(b) => Ok(Change::new(key, Some(battery_text(&b)))),
        Device::EventCamera(new) => {
            let put = |c: &mut EventCamera| *c = new;
            reworked(cfg.event_cameras(), i, key, event_text, put)
        }
        Device::ForceTorque(w, _) => {
            let text = std::fs::read_to_string(robot.context(NO_FILE)?)?;
            force_saved(cfg, &text, i, &w)
        }
    }
}

/// The change that writes how the force-torque sensor of arm `k`, by its
/// place among all arms, talks to a real robot into the arm's own table of
/// the robot file's text `text`: `force_torque_real = { ... }` with only what
/// is not usual, or none when all is.
fn force_saved(cfg: &RobotConfig, text: &str, k: usize, w: &Wire) -> anyhow::Result<Change> {
    let value = wire_table("force_torque", w);
    arm_edited(cfg, text, k, ArmEdit::Key("force_torque_real", value))
}

/// The change that `edit` makes to thing `i` of a list in the robot's file.
fn reworked<T: Clone>(
    all: &[T],
    i: usize,
    key: &'static str,
    text: fn(&T) -> String,
    edit: impl FnOnce(&mut T),
) -> anyhow::Result<Change> {
    let mut all = all.to_vec();
    edit(all.get_mut(i).context(GONE)?);
    Ok(Change::new(key, Some(list(&all, text))))
}

/// A list without thing `i`, as the robot's file has it: none when empty.
fn without<T: Clone>(
    all: &[T],
    i: usize,
    text: fn(&T) -> String,
) -> anyhow::Result<Option<String>> {
    anyhow::ensure!(i < all.len(), GONE);
    let mut all = all.to_vec();
    all.remove(i);
    Ok((!all.is_empty()).then(|| list(&all, text)))
}

/// The value of `key` in the robot's file, for the things that this window
/// adds, or none when the robot has none: for Undo.
pub(crate) fn now_text(cfg: &RobotConfig, key: &str) -> Option<String> {
    match key {
        "light" => some(cfg.lights(), light_text),
        "pan_tilt" => some(cfg.pan_tilts(), head_text),
        "touch" => some(cfg.touches(), touch_text),
        "gps" => cfg.gps().map(gps_text),
        "compass" => cfg.compass().map(compass_text),
        "barometer" => cfg.barometer().map(barometer_text),
        "radar" => some(cfg.radars(), radar_text),
        "gas_sensor" => some(cfg.gas_sensors(), gas_text),
        "microphone" => some(cfg.microphones(), microphone_text),
        "event_camera" => some(cfg.event_cameras(), event_text),
        "encoders" => cfg.encoders().map(encoders_text),
        "battery" => cfg.battery().map(battery_text),
        _ => None,
    }
}

fn some<T>(all: &[T], text: fn(&T) -> String) -> Option<String> {
    (!all.is_empty()).then(|| list(all, text))
}

/// A list of things as the robot's file has it, one on each line.
fn list<T>(all: &[T], text: fn(&T) -> String) -> String {
    let all: Vec<String> = all.iter().map(text).collect();
    format!("[\n    {},\n]", all.join(",\n    "))
}

fn trio([x, y, z]: [f64; 3]) -> String {
    format!("[{x:?}, {y:?}, {z:?}]")
}

fn pair([a, b]: [f64; 2]) -> String {
    format!("[{a:?}, {b:?}]")
}

/// What the robot file calls a light: its name, or "light".
fn light_name(l: &Light) -> &str {
    if l.name.is_empty() { "light" } else { &l.name }
}

/// A light's kind, as the window shows it.
fn light_kind(kind: LightKind) -> &'static str {
    match kind {
        LightKind::Spot => "Spot light",
        LightKind::Lamp => "Lamp",
        LightKind::Led => "LED",
    }
}

/// A light's kind, as the robot file writes it.
fn kind_word(kind: LightKind) -> &'static str {
    match kind {
        LightKind::Spot => "spot",
        LightKind::Lamp => "lamp",
        LightKind::Led => "led",
    }
}

fn light_text(l: &Light) -> String {
    let at = trio(l.position);
    let [r, g, b] = l.colour;
    let (lumens, cone, lit) = (l.lumens, l.cone, l.on_at_start);
    let mut parts = Vec::new();
    if !l.name.is_empty() {
        parts.push(format!("name = {:?}", l.name));
    }
    let kind = kind_word(l.kind);
    parts.push(format!("kind = \"{kind}\", position = {at}"));
    parts.push(format!("yaw = {:?}, tilt = {:?}", l.yaw, l.tilt));
    parts.push(format!("colour = [{r}, {g}, {b}], lumens = {lumens:?}"));
    parts.push(format!("cone = {cone:?}, on_at_start = {lit}"));
    parts.extend(fit::on_text(l.on.as_deref()));
    if l.command {
        parts.push("command = true".to_owned());
    }
    parts.extend(wire_text("light", &l.real));
    format!("{{ {} }}", parts.join(", "))
}

fn head_text(h: &PanTilt) -> String {
    let at = trio(h.position);
    let (pan, tilt, speed) = (pair(h.pan), pair(h.tilt), h.speed);
    let mut parts = vec![
        format!("name = {:?}, position = {at}", h.name),
        format!("pan = {pan}, tilt = {tilt}, speed = {speed:?}"),
    ];
    parts.extend(fit::on_text(h.on.as_deref()));
    if h.command {
        parts.push("command = true".to_owned());
    }
    parts.extend(wire_text("pan_tilt", &h.real));
    format!("{{ {} }}", parts.join(", "))
}

fn gps_text(g: &Gps) -> String {
    let at = trio(g.position);
    let head = format!("noise = {:?}, rate = {:?}", g.noise, g.rate);
    let tail = format!("position = {at}, connected = {}", g.connected);
    let real = and_wire("gps", &g.real);
    format!("{{ {head}, {tail}{real} }}")
}

fn compass_text(c: &Compass) -> String {
    let (noise, on, real) = (c.noise, c.connected, and_wire("compass", &c.real));
    format!("{{ noise = {noise:?}, connected = {on}{real} }}")
}

fn barometer_text(b: &Barometer) -> String {
    let (noise, on, real) = (b.noise, b.connected, and_wire("barometer", &b.real));
    format!("{{ noise = {noise:?}, connected = {on}{real} }}")
}

fn touch_text(t: &Touch) -> String {
    let at = trio(t.position);
    let mut parts = vec![format!("name = {:?}, position = {at}", t.name)];
    parts.push(format!("radius = {:?}", t.radius));
    parts.extend(fit::on_text(t.on.as_deref()));
    format!("{{ {} }}", parts.join(", "))
}

fn radar_text(r: &Radar) -> String {
    let at = trio(r.position);
    let mut parts = Vec::new();
    if !r.name.is_empty() {
        parts.push(format!("name = {:?}", r.name));
    }
    parts.push(format!("position = {at}, yaw = {:?}", r.yaw));
    let (fov, range, beams) = (r.fov, r.range, r.resolution);
    parts.push(format!(
        "fov = {fov:?}, range = {range:?}, resolution = {beams:?}"
    ));
    parts.extend(fit::on_text(r.on.as_deref()));
    parts.extend(wire_text("radar", &r.real));
    format!("{{ {} }}", parts.join(", "))
}

fn gas_text(g: &GasSensor) -> String {
    let (kind, at, noise) = (g.kind.trim(), trio(g.position), g.noise);
    let mut parts = vec![format!("kind = {kind:?}, position = {at}")];
    parts.push(format!("noise = {noise:?}"));
    parts.extend(fit::on_text(g.on.as_deref()));
    parts.extend(wire_text("gas_sensor", &g.real));
    format!("{{ {} }}", parts.join(", "))
}

fn microphone_text(m: &Microphone) -> String {
    let (at, noise) = (trio(m.position), m.noise);
    let mut parts = vec![format!("position = {at}, noise = {noise:?}")];
    parts.extend(fit::on_text(m.on.as_deref()));
    parts.extend(wire_text("microphone", &m.real));
    format!("{{ {} }}", parts.join(", "))
}

fn event_text(c: &EventCamera) -> String {
    let at = trio(c.position);
    let mut parts = Vec::new();
    if !c.name.is_empty() {
        parts.push(format!("name = {:?}", c.name));
    }
    let (yaw, tilt, [w, h]) = (c.yaw, c.tilt, c.size);
    parts.push(format!("position = {at}, yaw = {yaw:?}"));
    parts.push(format!("tilt = {tilt:?}, size = [{w}, {h}]"));
    let (fov, range, threshold) = (c.fov, c.range, c.threshold);
    parts.push(format!("fov = {fov:?}, range = {range:?}"));
    parts.push(format!("threshold = {threshold:?}"));
    parts.extend(fit::on_text(c.on.as_deref()));
    parts.extend(wire_text("event_camera", &c.real));
    format!("{{ {} }}", parts.join(", "))
}

fn encoders_text(e: &Encoders) -> String {
    let (ticks, noise, on) = (e.ticks_per_rev, e.noise, e.connected);
    let [left, right] = &e.joints;
    let head = format!("ticks_per_rev = {ticks}, noise = {noise:?}");
    let real = and_wire("encoders", &e.real);
    let joints = format!("joints = [{left:?}, {right:?}]");
    format!("{{ {head}, connected = {on}, {joints}{real} }}")
}

fn battery_text(b: &Battery) -> String {
    let (capacity, idle, per_speed) = (b.capacity, b.idle, b.per_speed);
    let head = format!("capacity = {capacity:?}, idle = {idle:?}");
    let (start, volts) = (b.start, pair(b.volts));
    let tail = format!("start = {start:?}, volts = {volts}");
    let real = and_wire("battery", &b.real);
    format!("{{ {head}, per_speed = {per_speed:?}, {tail}{real} }}")
}

/// How device `key` talks to a real robot, as its table in the robot's file
/// has it: `real = { ... }` with only what is not usual, or none when all is.
fn wire_text(key: &str, w: &Wire) -> Option<String> {
    wire_table(key, w).map(|table| format!("real = {table}"))
}

/// As `wire_text`, only the table: `{ ... }`.
fn wire_table(key: &str, w: &Wire) -> Option<String> {
    let mut parts = Vec::new();
    let topic = w.topic.trim();
    if !topic.is_empty() {
        parts.push(format!("topic = {topic:?}"));
    }
    // The first message is the usual one.
    let first = wire_messages(key).first().copied().unwrap_or_default();
    if !w.message.is_empty() && w.message != first {
        parts.push(format!("message = {:?}", w.message));
    }
    if w.scale != 1.0 {
        parts.push(format!("scale = {:?}", w.scale));
    }
    if w.offset != 0.0 {
        parts.push(format!("offset = {:?}", w.offset));
    }
    if parts.is_empty() {
        return None;
    }
    Some(format!("{{ {} }}", parts.join(", ")))
}

/// `wire_text` after a comma, to end a table with: empty when all is usual.
fn and_wire(key: &str, w: &Wire) -> String {
    match wire_text(key, w) {
        Some(real) => format!(", {real}"),
        None => String::new(),
    }
}

/// Whether `key` is an arm's tables, which the robot file has as tables of
/// their own rather than values: `arm` and `more_arms`.
pub(crate) fn is_tables(key: &str) -> bool {
    matches!(key, "arm" | "more_arms")
}

/// A line as a table's header, `[...]` or `[[...]]`: without the note.
fn header(line: &str) -> &str {
    properties::split_note(line).0.trim()
}

/// Which of `lines` start a table: not those inside a value that spans
/// lines.
fn heads(lines: &[&str]) -> Vec<usize> {
    let (mut out, mut open) = (Vec::new(), 0);
    for (i, line) in lines.iter().enumerate() {
        if open > 0 {
            open += properties::depth(line);
        } else if header(line).starts_with('[') {
            out.push(i);
        } else {
            open = properties::depth(line);
        }
    }
    out
}

/// Whether the header `head` is of `own`, such as `[type.legged.arm`:
/// Some(true) for `[type.legged.arm]` or `[[...]]` itself, Some(false) for a
/// table under it, such as `[type.legged.arm.gripper]`.
fn under(head: &str, own: &str) -> Option<bool> {
    let rest = head.strip_prefix(own);
    let rest = rest.or_else(|| head.strip_prefix('[')?.strip_prefix(own))?;
    if rest.starts_with(']') {
        Some(true)
    } else if rest.starts_with('.') {
        Some(false)
    } else {
        None
    }
}

/// The tables of `key` in `[table]` of a robot file's text, each with the
/// tables under it, in the file's order: the arms of `more_arms`, say.
fn blocks(text: &str, table: &str, key: &str) -> Vec<String> {
    let lines: Vec<&str> = text.lines().collect();
    let heads = heads(&lines);
    let own = format!("[{table}.{key}");
    let mut out: Vec<Vec<&str>> = Vec::new();
    for (n, &start) in heads.iter().enumerate() {
        let end = heads.get(n + 1).copied().unwrap_or(lines.len());
        let part = &lines[start..end];
        match under(header(lines[start]), &own) {
            Some(true) => out.push(part.to_vec()),
            Some(false) => {
                if let Some(last) = out.last_mut() {
                    last.extend(part);
                }
            }
            None => {}
        }
    }
    let joined = out.iter().map(|b| b.join("\n").trim_end().to_owned());
    joined.collect()
}

/// Blocks as one value: none when there are none.
fn joined(blocks: &[String]) -> Option<String> {
    (!blocks.is_empty()).then(|| blocks.join("\n\n"))
}

/// A robot file's text with `value`, an arm's tables, in place of the tables
/// of `key` in `[table]`, where the first of them was, or without them.
pub(crate) fn with_tables(
    text: &str,
    table: &str,
    key: &str,
    value: Option<&str>,
) -> anyhow::Result<String> {
    let lines: Vec<&str> = text.lines().collect();
    let heads = heads(&lines);
    let own = format!("[{table}.{key}");
    let top = heads.first().copied().unwrap_or(lines.len());
    let mut rest: Vec<&str> = lines[..top].to_vec();
    let mut at = None;
    for (n, &start) in heads.iter().enumerate() {
        let end = heads.get(n + 1).copied().unwrap_or(lines.len());
        if under(header(lines[start]), &own).is_none() {
            rest.extend(&lines[start..end]);
        } else if at.is_none() {
            at = Some(rest.len());
        }
    }
    let at = at.unwrap_or(rest.len());
    let (before, after) = (rest[..at].join("\n"), rest[at..].join("\n"));
    let parts = [before.trim_end(), value.map_or("", str::trim), after.trim()];
    let parts: Vec<&str> = parts.into_iter().filter(|p| !p.is_empty()).collect();
    let text = parts.join("\n\n") + "\n";
    RobotConfig::parse(&text)?;
    Ok(text)
}

/// `block`, an arm's tables, with `key = value` at the top of its own table,
/// or without `key`.
fn with_key(block: &str, key: &str, value: Option<&str>) -> String {
    let lines: Vec<&str> = block.lines().collect();
    let own = heads(&lines).get(1).copied().unwrap_or(lines.len());
    let mut out: Vec<String> = Vec::new();
    let mut i = 0;
    while i < lines.len() {
        // A value's lines, up to where its brackets close.
        let mut next = i + 1;
        let mut open = properties::depth(lines[i]);
        while open > 0 && next < lines.len() {
            open += properties::depth(lines[next]);
            next += 1;
        }
        let code = properties::split_note(lines[i]).0;
        // `key = ...`, or a dotted `key.part = ...` that sets part of it.
        let named = |k: &str| k.split('.').next().is_some_and(|k| k.trim() == key);
        let set = code.split_once('=').is_some_and(|(k, _)| named(k));
        let old = set && i > 0 && i < own;
        if !old {
            out.extend(lines[i..next].iter().map(|l| (*l).to_owned()));
        }
        if let Some(value) = value.filter(|_| i == 0) {
            out.push(format!("{key} = {value}"));
        }
        i = next;
    }
    out.join("\n")
}

/// `block`, an arm's tables whose own is `prefix`, without the table
/// `[prefix.name]` and those under it: a key written as its own table, which
/// would clash with the same key set in the arm's table.
fn without_table(block: &str, prefix: &str, name: &str) -> String {
    let lines: Vec<&str> = block.lines().collect();
    let heads = heads(&lines);
    let own = format!("[{prefix}.{name}");
    let top = heads.first().copied().unwrap_or(lines.len());
    let mut out: Vec<&str> = lines[..top].to_vec();
    for (n, &start) in heads.iter().enumerate() {
        let end = heads.get(n + 1).copied().unwrap_or(lines.len());
        if under(header(lines[start]), &own).is_none() {
            out.extend(&lines[start..end]);
        }
    }
    out.join("\n").trim_end().to_owned()
}

/// `block`, an arm's tables whose own is `prefix`, without its listed tool
/// `j`, `[[prefix.tool]]`. None when it has no such table.
fn without_tool(block: &str, prefix: &str, j: usize) -> Option<String> {
    let lines: Vec<&str> = block.lines().collect();
    let heads = heads(&lines);
    let own = format!("[{prefix}.tool");
    let (mut n, mut dropping, mut found) = (0, false, false);
    let mut out: Vec<&str> = Vec::new();
    for (k, &start) in heads.iter().enumerate() {
        let end = heads.get(k + 1).copied().unwrap_or(lines.len());
        match under(header(lines[start]), &own) {
            Some(true) => {
                dropping = n == j;
                found |= dropping;
                n += 1;
            }
            Some(false) => {}
            None => dropping = false,
        }
        if !dropping {
            out.extend(&lines[start..end]);
        }
    }
    found.then(|| out.join("\n").trim_end().to_owned())
}

/// `block` with a ready-made tool `base` at its end, named so that none of
/// `taken` has its name.
fn tool_added(block: &str, prefix: &str, base: &str, taken: &[&str]) -> String {
    let mut text = format!("{block}\n\n[[{prefix}.tool]]\nuse = {base:?}");
    let name = unique(base, taken);
    if name != base {
        text += &format!("\nname = {name:?}");
    }
    text
}

/// The first arm's tables, `[table.arm]` and those under it, as one of
/// `more_arms`: `[[table.more_arms]]`.
fn as_more(block: &str, table: &str) -> String {
    let lines: Vec<&str> = block.lines().collect();
    let heads = heads(&lines);
    let first = format!("[{table}.arm]");
    let (inner, more) = (format!("{table}.arm."), format!("{table}.more_arms."));
    let mut out: Vec<String> = Vec::new();
    for (n, line) in lines.iter().enumerate() {
        let line = if !heads.contains(&n) {
            (*line).to_owned()
        } else if header(line) == first {
            format!("[[{table}.more_arms]]")
        } else {
            line.replacen(&inner, &more, 1)
        };
        out.push(line);
    }
    out.join("\n")
}

/// The change that puts the arm of an arm robot's file, `source`, on the
/// robot whose file's text is `text`: as its first arm, or as one more.
/// `path`: a path of `source` as the robot's file needs it.
fn arm_added(
    cfg: &RobotConfig,
    text: &str,
    source: &str,
    path: impl Fn(&str) -> String,
) -> anyhow::Result<Change> {
    let table = properties::carrier(cfg).context(ONLY_CARRIERS)?;
    let block = properties::arm_table(source, table, path);
    anyhow::ensure!(block.starts_with('['), NO_ARM);
    let first = cfg.arm().is_none();
    let key = if first { "arm" } else { "more_arms" };
    let old = blocks(text, table, key);
    let count = if first { 0 } else { cfg.more_arms().len() };
    anyhow::ensure!(old.len() == count, ONE_LINE);
    let [x, y, z] = properties::arm_place(cfg);
    let new = if first {
        with_key(&block, "mount", Some(&trio([x, y, z])))
    } else {
        // Beside the others, to the left and the right in turn.
        let n = count + 1;
        let side = if n % 2 == 1 { 1.0 } else { -1.0 };
        let y = round(y + side * 0.15 * n.div_ceil(2) as f64);
        let taken: Vec<&str> = cfg.all_arms().map(arm_name).collect();
        let name = format!("{:?}", unique("arm", &taken));
        let block = with_key(&as_more(&block, table), "mount", Some(&trio([x, y, z])));
        with_key(&block, "name", Some(&name))
    };
    let new = with_key(&new, "mount_yaw", None);
    let mut all = old.clone();
    all.push(new);
    Ok(tables_change(table, key, &old, &all))
}

/// The change that writes `all` in place of `old`, the tables of `key` in
/// `[table]`.
fn tables_change(table: &'static str, key: &'static str, old: &[String], all: &[String]) -> Change {
    let mut change = Change::new(key, joined(all));
    (change.table, change.was) = (Some(table), Some(joined(old)));
    change
}

/// The change that `edit` makes to the tables of arm `k`, by its place
/// among all of the robot's arms, in the robot file's text `text`.
fn arm_edited(
    cfg: &RobotConfig,
    text: &str,
    k: usize,
    edit: ArmEdit<'_>,
) -> anyhow::Result<Change> {
    let has_first = cfg.arm().is_some();
    let (table, key, j) = match properties::carrier(cfg) {
        _ if matches!(cfg.kind, RobotKind::Arm(_)) => ("type", "arm", k),
        Some(table) if has_first && k == 0 => (table, "arm", 0),
        Some(table) => (table, "more_arms", k - usize::from(has_first)),
        None => anyhow::bail!(GONE),
    };
    let old = blocks(text, table, key);
    let count = match key {
        "arm" => 1,
        _ => cfg.more_arms().len(),
    };
    anyhow::ensure!(old.len() == count, ONE_LINE);
    anyhow::ensure!(j < count, GONE);
    let prefix = format!("{table}.{key}");
    let block = old[j].as_str();
    let new = match edit {
        ArmEdit::Off => None,
        ArmEdit::Key(name, value) => {
            let block = without_table(block, &prefix, name);
            Some(with_key(&block, name, value.as_deref()))
        }
        ArmEdit::AddTool(base, taken) => Some(tool_added(block, &prefix, base, taken)),
        ArmEdit::RemoveTool(t, fitted) => {
            let block = without_tool(block, &prefix, t).context(TOOLS_ONE_LINE)?;
            Some(match fitted {
                true => with_key(&block, "start_tool", None),
                false => block,
            })
        }
    };
    let mut all = old.clone();
    match new {
        Some(new) => all[j] = new,
        None => {
            all.remove(j);
        }
    }
    Ok(tables_change(table, key, &old, &all))
}

#[cfg(test)]
mod tests {
    use super::*;

    const DOG: &str = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.31, 0.4]\nmass = 15.0\n\
                       max_speed = 1.5\nmax_accel = 1.0\nmax_turn = 1.5\n\
                       [type.legged.arm]\nurdf = \"arm6.urdf\"\ntool_link = \"tool0\"\n\
                       home = [0.0, 0.5, 1.4, 0.0, 1.2, 0.0]\nspeed = 0.5\n\
                       mount = [0.0, 0.0, 0.4]\n";
    const ARM6: &str = include_str!("../../../robots/arm6.toml");

    /// The robot's file after `change`.
    fn after(text: &str, change: &Change) -> anyhow::Result<String> {
        let table = change.table.unwrap_or("type.legged");
        fit::written(text, table, change.key, change.value.as_deref())
    }

    /// A light on the body, a camera at the wrist of the arm, and a pan-tilt
    /// head with a camera on it, as on a walking robot with an arm.
    #[test]
    fn lights_cameras_and_heads_are_written_where_they_sit() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(DOG)?;
        let light = added(&cfg, What::Light(LightKind::Spot), None)?;
        let text = after(DOG, &light)?;
        let cfg = RobotConfig::parse(&text)?;
        assert_eq!(cfg.lights().len(), 1);
        assert_eq!(cfg.lights()[0].name, "spot");
        assert_eq!(cfg.lights()[0].on, None);
        let wrist = added(&cfg, What::Sensor("camera", 5), Some("Link6".into()))?;
        let text = after(&text, &wrist)?;
        let cfg = RobotConfig::parse(&text)?;
        assert_eq!(cfg.cameras()[0].on.as_deref(), Some("Link6"));
        let head = added(&cfg, What::PanTilt(0), None)?;
        let text = after(&text, &head)?;
        let cfg = RobotConfig::parse(&text)?;
        assert_eq!(cfg.pan_tilts()[0].name, "head");
        let on_head = added(&cfg, What::Sensor("camera", 0), Some("head".into()))?;
        let text = after(&text, &on_head)?;
        let cfg = RobotConfig::parse(&text)?;
        assert_eq!(cfg.cameras().len(), 2);
        assert_eq!(cfg.cameras()[1].on.as_deref(), Some("head"));
        // The tree finds each where it sits.
        let links = vec![TOOL.to_owned(), "Link6".to_owned()];
        let tree = Tree::build(&cfg, Path::new("dog.toml"), links, Vec::new());
        let at = |name: &str| tree.items.iter().find(|i| i.name == name).map(|i| &i.at);
        assert_eq!(at("gemini"), Some(&At::Arm(0, "Link6".into())));
        assert_eq!(at("camera"), Some(&At::Head(0)));
        assert_eq!(at("spot"), Some(&At::Body));
        assert!(tree.arms[0].busy && tree.items.iter().any(|i| i.busy));
        // Taken off, the light leaves nothing in the file.
        let text = after(&text, &removed(&cfg, "light", 0)?)?;
        assert!(!text.contains("light ="), "{text}");
        let cfg = RobotConfig::parse(&text)?;
        assert!(cfg.lights().is_empty());
        assert_eq!(cfg.cameras().len(), 2);
        Ok(())
    }

    /// A camera added with "+ Add…" on an arm sits on its wrist, the link
    /// that goals are for, and the tree shows it under that arm.
    #[test]
    fn a_camera_added_on_an_arm_sits_at_its_wrist() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(DOG)?;
        let links = vec![TOOL.to_owned(), "Link6".to_owned(), "tool0".to_owned()];
        let tree = Tree::build(&cfg, Path::new("dog.toml"), links, Vec::new());
        let a = &tree.arms[0];
        assert_eq!(a.first_on(), "tool0");
        let on = format!("{}{}", a.prefix, a.first_on());
        let text = after(DOG, &added(&cfg, What::Sensor("camera", 0), Some(on))?)?;
        let cfg = RobotConfig::parse(&text)?;
        assert_eq!(cfg.cameras().len(), 1);
        assert_eq!(cfg.cameras()[0].on.as_deref(), Some("tool0"));
        let tree = Tree::build(&cfg, Path::new("dog.toml"), Vec::new(), Vec::new());
        assert_eq!(tree.arms[0].first_on(), TOOL);
        let links = vec![TOOL.to_owned(), "tool0".to_owned()];
        let tree = Tree::build(&cfg, Path::new("dog.toml"), links, Vec::new());
        assert_eq!(tree.items[0].at, At::Arm(0, "tool0".into()));
        assert!(tree.arms[0].busy);
        Ok(())
    }

    #[test]
    fn a_second_arm_goes_into_more_arms_and_comes_off_again() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(DOG)?;
        let change = arm_added(&cfg, DOG, ARM6, |old| format!("../{old}"))?;
        assert_eq!((change.key, change.was.clone()), ("more_arms", Some(None)));
        let text = after(DOG, &change)?;
        assert!(text.contains("[[type.legged.more_arms]]"), "{text}");
        assert!(text.contains("[[type.legged.more_arms.tool]]"), "{text}");
        let cfg = RobotConfig::parse(&text)?;
        let more = &cfg.more_arms()[0];
        assert_eq!(more.name, "arm2");
        assert!(more.gripper.is_some());
        assert_eq!(more.listed_tools.len(), 5);
        assert_eq!(cfg.arm().map(|a| a.home.len()), Some(6));
        // Its wrist measures force; the first arm's does not.
        let force = ArmEdit::Key("force_torque", Some("true".into()));
        let text = after(&text, &arm_edited(&cfg, &text, 1, force)?)?;
        let cfg = RobotConfig::parse(&text)?;
        assert!(cfg.more_arms()[0].force_torque);
        assert!(!cfg.arm().is_some_and(|a| a.force_torque));
        // Taken off, the first arm stays.
        let text = after(&text, &arm_edited(&cfg, &text, 1, ArmEdit::Off)?)?;
        assert!(!text.contains("more_arms"), "{text}");
        let cfg = RobotConfig::parse(&text)?;
        assert!(cfg.more_arms().is_empty() && cfg.arm().is_some());
        Ok(())
    }

    #[test]
    fn tools_are_added_fitted_and_taken_off() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(ARM6)?;
        let taken = [
            "gripper",
            "suction",
            "magnet",
            "pen",
            "torch",
            "screwdriver",
        ];
        let add = arm_edited(&cfg, ARM6, 0, ArmEdit::AddTool("suction", &taken))?;
        assert_eq!(add.table, Some("type"));
        let text = after(ARM6, &add)?;
        let cfg = RobotConfig::parse(&text)?;
        let arm = cfg.arm().expect("the arm");
        assert_eq!(arm.listed_tools.len(), 6);
        assert_eq!(arm.listed_tools[5].name, "suction2");
        // Fitted at start, then taken off: the first is fitted again.
        let fitted = ArmEdit::Key("start_tool", Some("\"suction2\"".into()));
        let text = after(&text, &arm_edited(&cfg, &text, 0, fitted)?)?;
        let cfg = RobotConfig::parse(&text)?;
        let start = cfg.arm().and_then(|a| a.start_tool.clone());
        assert_eq!(start.as_deref(), Some("suction2"));
        let off = ArmEdit::RemoveTool(5, true);
        let text = after(&text, &arm_edited(&cfg, &text, 0, off)?)?;
        let cfg = RobotConfig::parse(&text)?;
        let arm = cfg.arm().expect("the arm");
        assert_eq!(arm.listed_tools.len(), 5);
        assert_eq!(arm.start_tool, None);
        assert!(text.starts_with("# A generic 6-axis arm"), "{text}");
        Ok(())
    }

    #[test]
    fn every_model_fills_in_its_numbers() -> anyhow::Result<()> {
        // The first of each is what a new one had before.
        let gps = Gps::default();
        assert_eq!((GPS_MODELS[0].1, GPS_MODELS[0].2), (gps.noise, gps.rate));
        assert_eq!(COMPASSES[0].1, Compass::default().noise);
        assert_eq!(BAROMETERS[0].1, Barometer::default().noise);
        let cfg = RobotConfig::parse(DOG)?;
        let kits = [
            Kit::Head,
            Kit::Gps,
            Kit::Compass,
            Kit::Barometer,
            Kit::Radar,
            Kit::Gas,
            Kit::EventCamera,
        ];
        for kit in kits {
            let mut m = 0;
            while kit.model(m).is_some() {
                let text = after(DOG, &added(&cfg, kit.what(m), None)?)?;
                RobotConfig::parse(&text)?;
                m += 1;
            }
            assert!(m > 1, "{}", kit.words().0);
        }
        let rtk = added(&cfg, What::Gps(2), None)?;
        let cfg = RobotConfig::parse(&after(DOG, &rtk)?)?;
        let gps = cfg.gps().expect("the GPS");
        assert_eq!((gps.noise, gps.rate), (0.02, 10.0));
        let servo = added(&cfg, What::PanTilt(1), None)?;
        let cfg = RobotConfig::parse(&after(DOG, &servo)?)?;
        assert_eq!(cfg.pan_tilts()[0].pan, [-90.0, 90.0]);
        let ti = added(&cfg, What::Radar(1), None)?;
        let cfg = RobotConfig::parse(&after(DOG, &ti)?)?;
        let r = &cfg.radars()[0];
        assert_eq!((r.fov, r.range, r.resolution), (120.0, 40.0, 15.0));
        let sgp30 = added(&cfg, What::Gas(3), None)?;
        let cfg = RobotConfig::parse(&after(DOG, &sgp30)?)?;
        assert_eq!(cfg.gas_sensors()[0].kind, "voc");
        Ok(())
    }

    #[test]
    fn encoders_batteries_and_event_cameras_go_on_and_come_off() -> anyhow::Result<()> {
        // The first battery is as one without numbers in the robot file.
        let usual = Battery::default();
        assert_eq!(
            (BATTERIES[0].1, BATTERIES[0].2),
            (usual.capacity, usual.volts)
        );
        assert_eq!(EVENT_CAMERAS[0].1, EventCamera::usual().size);
        let mobile = |text: &str, change: &Change| {
            let table = change.table.unwrap_or("type.mobile");
            fit::written(text, table, change.key, change.value.as_deref())
        };
        let mut text = include_str!("../../../robots/amr.toml").replace("\r\n", "\n");
        for what in [What::Encoders, What::Battery(0), What::EventCamera(2)] {
            let cfg = RobotConfig::parse(&text)?;
            text = mobile(&text, &added(&cfg, what, None)?)?;
        }
        let cfg = RobotConfig::parse(&text)?;
        assert_eq!(cfg.encoders().map(|e| e.ticks_per_rev), Some(1024));
        assert_eq!(cfg.battery().map(|b| b.capacity), Some(100.0));
        assert_eq!(cfg.event_cameras()[0].size, [1280, 720]);
        // One each of encoders and batteries.
        assert!(added(&cfg, What::Encoders, None).is_err());
        assert!(added(&cfg, What::Battery(0), None).is_err());
        let tree = Tree::build(&cfg, Path::new("amr.toml"), Vec::new(), Vec::new());
        let kinds = ["encoders", "battery", "event_camera"];
        let shown = tree.items.iter().filter(|i| kinds.contains(&i.key));
        assert_eq!(shown.count(), 3);
        // Encoders can be taken off the line, and each comes off.
        let off = mobile(&text, &connected(&cfg, "encoders", 0, false)?)?;
        let off = RobotConfig::parse(&off)?;
        assert_eq!(off.encoders().map(|e| e.connected), Some(false));
        for key in kinds {
            let cfg = RobotConfig::parse(&text)?;
            text = mobile(&text, &removed(&cfg, key, 0)?)?;
        }
        let cfg = RobotConfig::parse(&text)?;
        assert!(cfg.encoders().is_none() && cfg.battery().is_none());
        assert!(cfg.event_cameras().is_empty());
        // A walking robot has no wheels to count.
        let dog = RobotConfig::parse(DOG)?;
        assert!(added(&dog, What::Encoders, None).is_err());
        let on_arm = added(&dog, What::EventCamera(0), Some(TOOL.into()))?;
        let dog = RobotConfig::parse(&after(DOG, &on_arm)?)?;
        assert_eq!(dog.event_cameras()[0].on.as_deref(), Some(TOOL));
        Ok(())
    }

    #[test]
    fn radars_gas_sensors_and_microphones_go_on_and_come_off() -> anyhow::Result<()> {
        // The first radar is as one without numbers in the robot file.
        let usual = Radar::usual();
        let first = (RADARS[0].1, RADARS[0].2, RADARS[0].3);
        assert_eq!(first, (usual.fov, usual.range, usual.resolution));
        let mut text = DOG.to_owned();
        let all = [
            What::Radar(0),
            What::Radar(1),
            What::Gas(1),
            What::Microphone,
        ];
        for what in all {
            let cfg = RobotConfig::parse(&text)?;
            text = after(&text, &added(&cfg, what, None)?)?;
        }
        let cfg = RobotConfig::parse(&text)?;
        let names: Vec<&str> = cfg.radars().iter().map(|r| r.name.as_str()).collect();
        assert_eq!(names, ["radar", "radar2"]);
        assert_eq!(cfg.gas_sensors()[0].kind, "methane");
        assert_eq!(cfg.microphones().len(), 1);
        // A microphone goes on the arm too.
        let on_arm = added(&cfg, What::Microphone, Some(TOOL.into()))?;
        let two = RobotConfig::parse(&after(&text, &on_arm)?)?;
        assert_eq!(two.microphones()[1].on.as_deref(), Some(TOOL));
        // The tree shows each; the radar moves onto the arm and back.
        let tree = Tree::build(&cfg, Path::new("dog.toml"), Vec::new(), Vec::new());
        let kinds = ["radar", "gas_sensor", "microphone"];
        let shown = tree.items.iter().filter(|i| kinds.contains(&i.key));
        assert_eq!(shown.count(), 4);
        assert!(tree.items.iter().any(|i| i.name == "methane"));
        text = after(&text, &moved(&cfg, "radar", 1, Some(TOOL.into()))?)?;
        let cfg = RobotConfig::parse(&text)?;
        assert_eq!(cfg.radars()[1].on.as_deref(), Some(TOOL));
        let back = now_text(&cfg, "radar").expect("the radars");
        assert!(back.contains("on = \"tool\""), "{back}");
        // So does the gas sensor, and back onto the body.
        text = after(&text, &moved(&cfg, "gas_sensor", 0, Some(TOOL.into()))?)?;
        let cfg = RobotConfig::parse(&text)?;
        assert_eq!(cfg.gas_sensors()[0].on.as_deref(), Some(TOOL));
        text = after(&text, &moved(&cfg, "gas_sensor", 0, None)?)?;
        assert!(RobotConfig::parse(&text)?.gas_sensors()[0].on.is_none());
        // Taken off one by one, they leave nothing in the file.
        for key in ["radar", "radar", "gas_sensor", "microphone"] {
            let cfg = RobotConfig::parse(&text)?;
            text = after(&text, &removed(&cfg, key, 0)?)?;
        }
        for key in kinds {
            assert!(!text.contains(key), "{text}");
        }
        let cfg = RobotConfig::parse(&text)?;
        assert!(cfg.radars().is_empty() && cfg.gas_sensors().is_empty());
        assert!(cfg.microphones().is_empty());
        Ok(())
    }

    /// A device whose topic, message and scale on a real robot are chosen
    /// keeps them through its text; a usual one writes nothing of them.
    #[test]
    fn a_chosen_topic_and_message_are_written_and_read_back() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(DOG)?;
        let text = after(DOG, &added(&cfg, What::Gas(0), None)?)?;
        let cfg = RobotConfig::parse(&text)?;
        let text = after(&text, &added(&cfg, What::Compass(0), None)?)?;
        assert!(!text.contains("real"), "{text}");
        let cfg = RobotConfig::parse(&text)?;
        assert_eq!(cfg.wire_topic("gas_sensor", 0), "gas/co2");
        let mut e = editing(&cfg, "gas_sensor", 0).expect("the gas sensor");
        let (key, w, _) = e.device.wire(&cfg.topics, 0).expect("its wire");
        assert_eq!(key, "gas_sensor");
        w.topic = "air/co2_ppm".to_owned();
        w.message = "std_msgs/Float64".to_owned();
        w.scale = 1.8;
        let text = after(&text, &saved(&cfg, None, e)?)?;
        let written = "real = { topic = \"air/co2_ppm\", message = \"std_msgs/Float64\", \
                       scale = 1.8 }";
        assert!(text.contains(written), "{text}");
        let cfg = RobotConfig::parse(&text)?;
        let real = &cfg.gas_sensors()[0].real;
        assert_eq!(real.message, "std_msgs/Float64");
        assert_eq!((real.scale, real.offset), (1.8, 0.0));
        assert_eq!(cfg.wire_topic("gas_sensor", 0), "air/co2_ppm");
        // The first message is the usual one, so choosing it writes nothing.
        let mut e = editing(&cfg, "compass", 0).expect("the compass");
        let (_, w, _) = e.device.wire(&cfg.topics, 0).expect("its wire");
        w.message = wire_messages("compass")[0].to_owned();
        let Device::Compass(c) = &e.device else {
            anyhow::bail!("not a compass");
        };
        let compass = compass_text(c);
        assert!(!compass.contains("real"), "{compass}");
        // Back to usual, the gas sensor's text has no real again.
        let mut e = editing(&cfg, "gas_sensor", 0).expect("the gas sensor");
        if let Some((_, w, _)) = e.device.wire(&cfg.topics, 0) {
            *w = Wire::default();
        }
        let text = after(&text, &saved(&cfg, None, e)?)?;
        assert!(!text.contains("real"), "{text}");
        Ok(())
    }

    /// An arm's force-torque sensor whose topic on a real robot is chosen
    /// keeps it in the arm's own table, beside the arm's other keys; a usual
    /// one writes nothing.
    #[test]
    fn a_chosen_force_torque_wire_is_written_and_read_back() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(DOG)?;
        let force = ArmEdit::Key("force_torque", Some("true".into()));
        let text = after(DOG, &arm_edited(&cfg, DOG, 0, force)?)?;
        let cfg = RobotConfig::parse(&text)?;
        assert!(editing(&cfg, "force_torque", 1).is_none());
        let mut e = editing(&cfg, "force_torque", 0).expect("its sensor");
        let (key, w, usual) = e.device.wire(&cfg.topics, 0).expect("its wire");
        assert_eq!((key, usual.as_str()), ("force_torque", "force_torque"));
        // Usual, nothing is written.
        let same = force_saved(&cfg, &text, 0, w)?;
        assert!(!after(&text, &same)?.contains("force_torque_real"));
        w.topic = "ft/wrench".to_owned();
        w.message = "geometry_msgs/Wrench".to_owned();
        let text = after(&text, &force_saved(&cfg, &text, 0, w)?)?;
        let written = "force_torque_real = { topic = \"ft/wrench\", \
                       message = \"geometry_msgs/Wrench\" }";
        assert!(text.contains(written), "{text}");
        let cfg = RobotConfig::parse(&text)?;
        let arm = cfg.arm().expect("the arm");
        assert!(arm.force_torque && arm.home.len() == 6);
        assert_eq!(cfg.wire_topic("force_torque", 0), "ft/wrench");
        let message = cfg.wire_message("force_torque", 0);
        assert_eq!(message, "geometry_msgs/Wrench");
        // Back to usual, the arm's table has no force_torque_real again.
        let text = after(&text, &force_saved(&cfg, &text, 0, &Wire::default())?)?;
        assert!(!text.contains("force_torque_real"), "{text}");
        let cfg = RobotConfig::parse(&text)?;
        assert!(cfg.arm().is_some_and(|a| a.force_torque));
        Ok(())
    }

    /// A force-torque wire written as its own table, by hand, is replaced
    /// when it is chosen in the app, not set twice.
    #[test]
    fn a_force_torque_wire_in_its_own_table_is_replaced() -> anyhow::Result<()> {
        let table = "force_torque = true\n\
                     [type.legged.arm.force_torque_real]\ntopic = \"old/wrench\"\n";
        let text = format!("{DOG}{table}");
        let cfg = RobotConfig::parse(&text)?;
        assert_eq!(cfg.wire_topic("force_torque", 0), "old/wrench");
        let w = Wire {
            topic: "ft/wrench".to_owned(),
            ..Wire::default()
        };
        let text = after(&text, &force_saved(&cfg, &text, 0, &w)?)?;
        assert_eq!(text.matches("force_torque_real").count(), 1, "{text}");
        assert!(!text.contains("old/wrench"), "{text}");
        let cfg = RobotConfig::parse(&text)?;
        assert_eq!(cfg.wire_topic("force_torque", 0), "ft/wrench");
        let arm = cfg.arm().expect("the arm");
        assert!(arm.force_torque && arm.home.len() == 6);
        Ok(())
    }

    #[test]
    fn topics_fit_by_their_message_and_way() {
        assert!(same_kind("std_msgs/msg/Float32", "std_msgs/Float32"));
        assert!(same_kind("std_msgs/Float32", "std_msgs/Float32"));
        assert!(!same_kind("std_msgs/msg/Float64", "std_msgs/Float32"));
        let offer = |topic: &str, kind: &str, listens| Offer {
            topic: topic.to_owned(),
            kind: kind.to_owned(),
            listens,
        };
        // A light's topic is one that the robot listens to.
        let messages = wire_messages("light");
        let listens = offer("lamp", "std_msgs/msg/Bool", true);
        let sends = offer("lamp", "std_msgs/msg/Bool", false);
        assert!(fits(&listens, messages, true));
        assert!(!fits(&sends, messages, true));
        let odom = offer("odom", "nav_msgs/msg/Odometry", false);
        assert!(!fits(&odom, wire_messages("gas_sensor"), false));
        assert!(plain_number("std_msgs/Float32"));
        assert!(!plain_number("std_msgs/Bool"));
        assert!(!plain_number("sensor_msgs/NavSatFix"));
    }

    #[test]
    fn real_grippers_have_their_names_in_the_menu() {
        for &base in &robo_msgs::READY_MADE_TOOLS[6..] {
            assert_ne!(tool_label(base), base);
        }
    }

    #[test]
    fn link_names_are_read_from_a_urdf() {
        let urdf = "<robot name=\"r\"><link name=\"base\"/><link_x/>\n\
                    <link name='Link6'>\n</link><joint name=\"j\"/></robot>";
        assert_eq!(link_names(urdf), ["base", "Link6"]);
    }
}
