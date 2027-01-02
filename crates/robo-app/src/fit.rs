//! The window that mounts sensors on the robot: any number, of any kind and
//! model, each with a name of its own, the place where it sits, on the robot
//! or on a link of its arm, and whether it is connected. It writes the
//! robot's file, so nobody has to edit it by hand.

use crate::files::write_atomic;
use crate::panel::Files;
use crate::properties::{ChosenFile, restart_keeping_notice, told_apart};
use crate::session::Session;
use crate::sources::{self, Choosing, Sources};
use crate::{Options, Show};
use bevy::prelude::*;
use bevy_egui::egui;
use egui::RichText;
use egui::collapsing_header::CollapsingState;
use robo_msgs::{
    Camera, Connection, Inertial, Lidar, Lidar3d, RangeKind, RangeSensor, RobotConfig, RobotKind,
    Sensor,
};
use std::path::{Path, PathBuf};

/// A sensor that a robot can have, by its key in the robot's file.
struct Kind {
    key: &'static str,
    name: &'static str,
    /// What the list of sensors calls it.
    short: &'static str,
    about: &'static str,
    /// Its message and usual topics in ROS 2, and how it comes elsewhere.
    ros: &'static str,
    other: &'static str,
}

/// In the order that the window lists them.
static KINDS: [Kind; 8] = [
    Kind {
        key: "camera",
        name: "Camera with depth (RGB-D or stereo)",
        short: "Camera",
        about: "Sees colours and how far everything is. Python programs find things with it, and its depth can serve as the laser scanner.",
        ros: "ROS 2: sensor_msgs/Image: /camera/camera/color/image_raw and /camera/camera/depth/image_rect_raw (RealSense), /zed/zed_node/depth/depth_registered (ZED), /oak/stereo/image_raw (OAK-D).",
        other: "Elsewhere: Unitree: the front camera through the SDK's VideoClient. MAVLink drones: a video stream.",
    },
    // Not a key of the robot's file: a camera with depth = false.
    Kind {
        key: "colour_camera",
        name: "Camera (colour only)",
        short: "Colour camera",
        about: "Sees colours only, as a webcam does: it measures no depth. Python programs find things in its pictures, by their colours or with an AI model, but not how far away they are, and it cannot serve as the laser scanner.",
        ros: "ROS 2: sensor_msgs/Image or CompressedImage: /image_raw (usb_cam, v4l2_camera), /camera/image_raw (camera_ros on a Raspberry Pi).",
        other: "Elsewhere: Unitree: the front camera through the SDK's VideoClient. MAVLink drones: a video stream.",
    },
    Kind {
        key: "thermal",
        name: "Thermal camera",
        short: "Thermal camera",
        about: "Feels warmth: people stand out, also in the dark. Glass stops it.",
        ros: "ROS 2: sensor_msgs/Image: /thermal/image_raw, /flir_boson/image_raw (FLIR Boson), /lepton/image_raw (FLIR Lepton).",
        other: "Elsewhere: MAVLink drones: a thermal video stream, as on DJI and Skydio drones.",
    },
    Kind {
        key: "lidar",
        name: "Laser scanner (2D lidar)",
        short: "Laser scanner",
        about: "Sees walls and obstacles all around, at one height. The robot avoids obstacles and draws maps with it.",
        ros: "ROS 2: sensor_msgs/LaserScan, usually on /scan.",
        other: "Elsewhere: MAVLink drones: OBSTACLE_DISTANCE. Unitree's L1 lidar sends 3D points: see 3D lidar.",
    },
    Kind {
        key: "lidar_3d",
        name: "3D lidar",
        short: "3D lidar",
        about: "Measures the place in 3D, with laser lines above each other. Without a laser scanner, the robot maps with it too.",
        ros: "ROS 2: sensor_msgs/PointCloud2: /velodyne_points, /ouster/points, /livox/lidar, /utlidar/cloud (Unitree Go2).",
        other: "Elsewhere: Unitree SDK: rt/utlidar/cloud.",
    },
    Kind {
        key: "ranges",
        name: "Range sensor (infrared, ultrasonic, time-of-flight)",
        short: "Range sensor",
        about: "Measures one distance, to the nearest thing in a narrow cone. The robot brakes for what it finds. Sound comes back from glass and dark things; infrared light does not.",
        ros: "ROS 2: sensor_msgs/Range, such as /range/front or /sonar/front. iRobot Create 3: /ir_intensity.",
        other: "Elsewhere: MAVLink drones: DISTANCE_SENSOR.",
    },
    Kind {
        key: "imu",
        name: "IMU",
        short: "IMU",
        about: "Feels turns and accelerations. The robot then takes its turns from the gyro, not its wheels or feet.",
        ros: "ROS 2: sensor_msgs/Imu, usually on /imu or /imu/data.",
        other: "Elsewhere: MAVLink: HIGHRES_IMU and ATTITUDE. Unitree SDK: imu_state in rt/lowstate.",
    },
    Kind {
        key: "bumper",
        name: "Bumper",
        short: "Bumper",
        about: "Finds obstacles by touching them, for robots without a scanner.",
        ros: "ROS 2: no common message. iRobot Create 3: irobot_create_msgs/HazardDetectionVector on /hazard_detection.",
        other: "Elsewhere: usually a switch on the robot's own board.",
    },
];

const ABOUT: &str = "Mount any sensors on the robot, as many of a kind as it has. The app \
                     writes them into the robot's file and starts the robot again.";
const KIND: &str = "What sort of sensor to add";
const ADD: &str = "Puts it on the robot, at a free place, or on the link of its arm chosen \
                   beside, and starts the robot again. Name it and move it in the list below.";
const NONE: &str = "The robot has no sensors yet. Add one above.";
const REAL: &str = "On a real robot, choose where each comes from in Real robot > Run on the real \
                    robot…, on the Check page.";
const RENAME: &str = "Click to rename it. Programs ask for it by this name, such as \
                      robot.camera(\"rear\"): renaming it changes the name they must use. On a \
                      real robot, all but the first of a kind get topics under their name.";
const NAMING: &str = "Letters, digits and _. Enter keeps it; Esc leaves the name as it was.";
const CONNECTED: &str = "Not connected, it stays on the robot but sends nothing: the robot is \
                         as without it.";
const REMOVE: &str = "Takes it off the robot. Undo, or Put back below, brings it back with its \
                      settings.";
const BACK: &str = "Sensors taken off while the app runs. Put back brings one back with its \
                    settings.";
const UNDO: &str = "Takes back the last change, with the settings it had";
const AT: &str = "Where it sits, in metres: ahead, to the left and up, from the floor below \
                  the robot's centre (a drone's or an arm's: from its centre or base).";
const AT_LINK: &str = "Where it sits, in metres, from the link it is on: along the link's x, y \
                       and z, as the arm's model has them. It moves with the link.";
const ON: &str = "What it is fixed to: the robot's body, or a link of the robot's arm, such as \
                  the tool for a camera in the hand. On a link, it moves with the arm, and its \
                  place is from that link.";
const YAW: &str = "Which way it looks, in degrees: 0 ahead, 90 to the left, 180 back.";
const TILT: &str = "How far it looks down, in degrees.";
const IMU_AT: &str = "At the robot's centre; its axes are the robot's.";
const MOVE: &str = "Writes the new place into the robot's file and starts the robot again.";
const CAMERA_SCAN: &str = "Its row that looks level serves as a laser scan as wide as it sees, \
                           as depthimage_to_laserscan makes one in ROS. On a real robot, the \
                           app makes the scans of its depth pictures itself.";
const LIDAR_SCAN: &str = "Without a laser scanner, the robot maps and avoids obstacles with \
                          this one's ring of points at its own height. Without any ticked, the \
                          first 3D lidar serves anyway.";
const LOOKS: &str = "Which way it looks. It moves to the robot's edge on that side.";
const SITS: &str = "Where it sits: in the middle, or on the robot's edge on that side, as high \
                    as it was.";
const FIRST_CAMERA: &str = "The first one is what programs get without a name, and what the \
                            robot scans with.";
const FIRST_SCANNER: &str = "The first one is what the robot avoids obstacles and maps with, \
                             and what programs get without a name.";
const FIRST_OTHER: &str = "The first one is what programs get without a name.";
const MODELS: &str = "Measures from the makers' data sheets. Simulated cameras make smaller \
                      pictures than real ones, to stay light.";
const MOUNT: &str = "Everything on the robot in one tree: sensors, lights, pan-tilt heads, arms \
                     and their tools, and what sits on each.";

/// Which way a sensor looks, in degrees, and what that is called.
const DIRECTIONS: [(f64, &str); 8] = [
    (0.0, "Ahead"),
    (45.0, "Front left"),
    (90.0, "Left"),
    (135.0, "Back left"),
    (180.0, "Back"),
    (-135.0, "Back right"),
    (-90.0, "Right"),
    (-45.0, "Front right"),
];

/// Laser scanners: how wide they see in degrees, rays, nearest and farthest
/// in metres, and noise. The first is no model in particular.
type ScannerModel = (&'static str, f64, usize, f64, f64, f64);

const SCANNERS: [ScannerModel; 15] = [
    ("Generic laser scanner", 360.0, 360, 0.12, 10.0, 0.01),
    ("Slamtec RPLIDAR A1", 360.0, 360, 0.15, 12.0, 0.01),
    ("Slamtec RPLIDAR A2M8", 360.0, 400, 0.15, 12.0, 0.01),
    ("Slamtec RPLIDAR C1", 360.0, 500, 0.05, 12.0, 0.03),
    ("Slamtec RPLIDAR S2", 360.0, 3200, 0.05, 30.0, 0.03),
    ("Slamtec RPLIDAR S3", 360.0, 3200, 0.05, 40.0, 0.03),
    ("LDS-01 (TurtleBot3)", 360.0, 360, 0.12, 3.5, 0.015),
    ("LDRobot LD06/LD19", 360.0, 450, 0.02, 12.0, 0.01),
    ("YDLIDAR X4", 360.0, 720, 0.12, 10.0, 0.02),
    ("Hokuyo URG-04LX", 240.0, 683, 0.06, 4.0, 0.01),
    ("Hokuyo UST-10LX", 270.0, 1081, 0.06, 10.0, 0.02),
    ("Hokuyo UST-20LX", 270.0, 1081, 0.06, 20.0, 0.02),
    ("SICK TiM561", 270.0, 811, 0.05, 10.0, 0.02),
    ("SICK TiM571/TiM781", 270.0, 811, 0.05, 25.0, 0.02),
    ("SICK LMS111", 270.0, 541, 0.5, 20.0, 0.02),
];

type Lidar3dModel = (&'static str, usize, usize, [f64; 2], f64, f64, f64);

/// 3D lidars: lines, rays on each, how far down and up in degrees, nearest
/// and farthest in metres, and how wide in degrees: 360 all the way around.
/// Lines times rays is about how many points one sweep gives. The first is
/// no model in particular. Livox's forward ones fill their view in a pattern
/// that does not repeat; here lines and rays stand in for it.
// One model to a line, as a table.
#[rustfmt::skip]
const LIDARS_3D: [Lidar3dModel; 12] = [
    ("Generic 3D lidar", 16, 720, [15.0, 15.0], 0.3, 20.0, 360.0),
    ("Velodyne VLP-16", 16, 1800, [15.0, 15.0], 0.5, 100.0, 360.0),
    ("Velodyne VLP-32C", 32, 1800, [25.0, 15.0], 0.5, 200.0, 360.0),
    ("Ouster OS1-32", 32, 1024, [22.5, 22.5], 0.5, 90.0, 360.0),
    ("Ouster OS1-64", 64, 1024, [22.5, 22.5], 0.5, 90.0, 360.0),
    ("Ouster OS1-128", 128, 512, [22.5, 22.5], 0.5, 90.0, 360.0),
    ("Hesai PandarXT-16", 16, 1000, [15.0, 15.0], 0.05, 120.0, 360.0),
    ("Hesai PandarXT-32", 32, 1000, [16.0, 15.0], 0.05, 120.0, 360.0),
    ("Livox Mid-360", 20, 1000, [7.0, 52.0], 0.1, 40.0, 360.0),
    ("Unitree L1 (Go2)", 18, 120, [30.0, 60.0], 0.05, 30.0, 360.0),
    ("Livox Avia (forward)", 48, 500, [38.6, 38.6], 1.0, 190.0, 70.4),
    ("Livox HAP (forward)", 32, 1400, [12.5, 12.5], 0.5, 150.0, 120.0),
];

/// Depth cameras: how wide they see, pixels as simulated, and farthest. The
/// first is no model in particular.
// One model to a line, as a table.
#[rustfmt::skip]
const CAMERAS: [(&str, f64, [usize; 2], f64); 15] = [
    ("Generic depth camera", 70.0, [160, 120], 8.0),
    ("Intel RealSense D435", 87.0, [212, 120], 10.0),
    ("Intel RealSense D455/D457", 87.0, [192, 108], 20.0),
    ("Intel RealSense D415", 65.0, [192, 108], 10.0),
    ("Intel RealSense D405 (wrist)", 87.0, [160, 90], 0.5),
    ("Orbbec Gemini 2", 91.0, [160, 100], 10.0),
    ("Orbbec Gemini 335/336", 90.0, [160, 100], 20.0),
    ("Orbbec Gemini 335L/336L", 94.0, [160, 100], 20.0),
    ("Stereolabs ZED 2i", 110.0, [192, 108], 20.0),
    ("Stereolabs ZED X", 110.0, [192, 120], 20.0),
    ("Stereolabs ZED Mini", 90.0, [192, 108], 15.0),
    ("Luxonis OAK-D Pro", 72.0, [160, 100], 12.0),
    ("Luxonis OAK-D Lite", 73.0, [160, 120], 8.0),
    ("Orbbec Astra", 60.0, [160, 120], 8.0),
    ("Azure Kinect, Orbbec Femto Bolt/Mega", 75.0, [160, 144], 5.5),
];

type ColourModel = (&'static str, f64, [usize; 2], bool);

/// Colour cameras, which measure no depth: how wide they see, in degrees
/// across, pixels as simulated, as wide for their height as the real
/// pictures, and whether through a fisheye lens. The first is no model in
/// particular.
// One model to a line, as a table.
#[rustfmt::skip]
const COLOUR_CAMERAS: [ColourModel; 9] = [
    ("Generic USB webcam", 60.0, [160, 120], false),
    ("Logitech C920/C922", 70.4, [192, 108], false),
    ("Logitech C270", 49.0, [160, 90], false),
    ("Raspberry Pi Camera Module 3", 66.0, [192, 108], false),
    ("Raspberry Pi Camera Module 3 Wide", 102.0, [192, 108], false),
    ("Raspberry Pi Camera Module 2", 62.2, [160, 120], false),
    ("Arducam OV5647", 54.0, [160, 120], false),
    ("Generic fisheye camera, 180°", 180.0, [160, 160], true),
    ("Generic fisheye camera, 220°", 220.0, [160, 160], true),
];

/// How far a colour camera sees, in metres: past it, the sky shows.
const COLOUR_RANGE: f64 = 20.0;

/// Thermal cameras: how wide they see, and pixels. The first is no model in
/// particular.
const THERMALS: [(&str, f64, [usize; 2]); 6] = [
    ("Generic thermal camera", 56.0, [160, 120]),
    ("FLIR Lepton 2.5", 51.0, [80, 60]),
    ("FLIR Lepton 3.5", 57.0, [160, 120]),
    ("FLIR Boson 320", 50.0, [320, 256]),
    ("InfiRay P2 Pro, TOPDON TC001", 56.0, [256, 192]),
    ("Seek Mosaic Core", 56.0, [320, 240]),
];

/// Range sensors, in the order of `RangeKind::ALL`.
const RANGE_MODELS: [&str; 3] = [
    "Infrared, as Sharp GP2Y0A21",
    "Ultrasonic, as HC-SR04",
    "Time-of-flight, as VL53L1X",
];

/// Where a sensor sits, in metres, which way it looks and how far down, in
/// degrees.
pub(crate) type Place = [f64; 5];

/// A sensor: its kind's key in the robot's file, and its place among them.
pub(crate) type Grip = (&'static str, usize);

/// What the robot file's `on` calls the tool point of the robot's arm.
const TOOL: &str = "tool";

/// A sensor as the window keeps it when it is taken off, or adds it.
#[derive(Clone)]
enum Part {
    Camera(Camera),
    Thermal(Camera),
    Lidar(Lidar),
    Lidar3d(Lidar3d),
    Range(RangeSensor),
    Imu(Inertial),
    Bumper,
}

impl Part {
    /// Its kind's key in the robot's file.
    fn key(&self) -> &'static str {
        match self {
            Part::Camera(_) => "camera",
            Part::Thermal(_) => "thermal",
            Part::Lidar(_) => "lidar",
            Part::Lidar3d(_) => "lidar_3d",
            Part::Range(_) => "ranges",
            Part::Imu(_) => "imu",
            Part::Bumper => "bumper",
        }
    }

    /// The kind it is shown as: a colour camera apart from depth cameras.
    fn shown_key(&self) -> &'static str {
        match self {
            Part::Camera(c) => c.list_key("camera"),
            _ => self.key(),
        }
    }

    fn name(&self) -> &str {
        match self {
            Part::Camera(c) | Part::Thermal(c) => &c.name,
            Part::Lidar(l) => &l.name,
            Part::Lidar3d(l) => &l.name,
            Part::Range(r) => &r.name,
            Part::Imu(_) => "IMU",
            Part::Bumper => "Bumper",
        }
    }
}

/// A sensor taken off, by the robot's file.
type Gone = (PathBuf, Part);

/// The last change, while it can be undone.
struct Undo {
    robot: PathBuf,
    table: &'static str,
    key: &'static str,
    /// Its value before, or none when it was not in the file.
    before: Option<String>,
    /// The sensors taken off before.
    gone: Vec<Gone>,
}

/// A name that is being changed.
struct Naming {
    key: &'static str,
    i: usize,
    text: String,
    /// It wants the keyboard: it was just opened.
    focus: bool,
}

/// What the window remembers while the app runs. A resource, so that a
/// sensor dragged in the 3D view can be undone here too.
#[derive(Resource, Default)]
pub struct Kept {
    /// Sensors taken off, to put them back.
    gone: Vec<Gone>,
    undo: Option<Undo>,
    /// The robot's file that the rest is about.
    robot: PathBuf,
    /// The chosen robot's file.
    file: ChosenFile,
    /// What to add: the kind, by its place in `KINDS`, and the model.
    kind: usize,
    model: usize,
    naming: Option<Naming>,
    /// A sensor's new place, before it is written.
    moving: Option<(&'static str, usize, Place)>,
    /// A sensor to show open: the one just added.
    open: Option<(&'static str, usize)>,
    /// The sensor whose row is under the mouse, or else open, for the 3D
    /// view to show brighter.
    lit: Option<Grip>,
    /// The links of the robot's arm that sensors can sit on, as the
    /// simulation has them, the tool point left out: its own or the one that
    /// it carries. None for a robot without an arm.
    links: Option<Vec<String>>,
    /// The robot, by its number, and the simulation that `links` are of.
    links_of: Option<(usize, u32)>,
    /// What a new sensor goes on: a link of the arm, or none for the robot.
    add_on: Option<String>,
}

impl Kept {
    /// The sensor whose row is under the mouse, or else open.
    pub fn lit(&self) -> Option<Grip> {
        self.lit
    }

    /// Takes the links of the robot's arm from the simulation, which checks
    /// a sensor's `on` against them: for another robot or simulation only,
    /// not in every frame.
    fn read_links(&mut self, session: &Session) {
        let of = (session.chosen(), session.generation);
        if self.links_of == Some(of) {
            return;
        }
        self.links_of = Some(of);
        let all = session.sim().mounts_of(of.0);
        let links = all.into_iter().filter(|l| *l != TOOL).map(str::to_owned);
        let links: Vec<String> = links.collect();
        let arm = session.cfg.arm().is_some();
        self.links = arm.then_some(links);
        // A link that the arm no longer has is chosen no more.
        if let Some(link) = &self.add_on
            && link != TOOL
            && !self.links.iter().flatten().any(|l| l == link)
        {
            self.add_on = None;
        }
    }

    fn keep(&mut self, robot: &Path, part: Part) {
        if self.gone.len() >= 20 {
            self.gone.remove(0);
        }
        self.gone.push((robot.to_owned(), part));
    }

    /// Shows sensor `i` of `key` open the next time the window shows.
    pub(crate) fn open_sensor(&mut self, key: &'static str, i: usize) {
        self.open = Some((key, i));
    }

    /// Whether the last change, to the robot's file `robot`, can be undone.
    pub(crate) fn can_undo(&self, robot: &Path) -> bool {
        self.undo.as_ref().is_some_and(|u| u.robot == robot)
    }

    /// The change that takes back the last one.
    pub(crate) fn undo_change(&mut self) -> Option<Change> {
        let u = self.undo.take()?;
        Some(Change {
            table: Some(u.table),
            undone: Some(u.gone),
            ..Change::new(u.key, u.before)
        })
    }
}

/// A change to the robot's file: one key of the robot's table and its new
/// value, none to take it out.
pub(crate) struct Change {
    pub(crate) key: &'static str,
    pub(crate) value: Option<String>,
    /// The table that `key` is in, when it is not the robot's own: `type`
    /// for the arm of an arm robot.
    pub(crate) table: Option<&'static str>,
    /// Its value before, when the robot's settings cannot tell it, as for an
    /// arm's tables: Some(None) when it was not in the file.
    pub(crate) was: Option<Option<String>>,
    /// A sensor taken off, to keep.
    gone: Option<Part>,
    /// The kept sensor that it puts back, by its place among them.
    back: Option<usize>,
    /// It undoes the last change: the sensors taken off before that one.
    undone: Option<Vec<Gone>>,
    /// A sensor to show open after it.
    open: Option<(&'static str, usize)>,
}

impl Change {
    pub(crate) fn new(key: &'static str, value: Option<String>) -> Self {
        Self {
            key,
            value,
            table: None,
            was: None,
            gone: None,
            back: None,
            undone: None,
            open: None,
        }
    }
}

/// What one change in the list of sensors does.
pub(crate) enum Edit {
    Name(String),
    Connected(bool),
    Remove,
    /// Makes it the first of its kind.
    First,
    Place(Place),
    /// Gives it the measures of a model, by its place in the kind's list.
    Model(usize),
    Scan(bool),
    /// Fixes it to a link of the robot's arm, or with none to the robot, at
    /// this place.
    On(Option<String>, Place),
}

/// What the parts of the window share while it is drawn.
struct Window<'a> {
    robot: &'a Path,
    body: Option<[f64; 3]>,
    /// The robot has no laser scanner of its own, so another sensor may
    /// serve as one.
    may_scan: bool,
    /// One is ticked to serve as the scanner.
    scanning: bool,
    kept: &'a mut Kept,
    change: Option<Change>,
    /// A sensor renamed by the change: its live source follows it once the
    /// robot's file is written.
    renamed: Option<(sources::Kind, String, String)>,
    /// Where cameras, scanners and the IMU take their measurements from.
    live: Choosing<'a>,
    /// The sensor whose row is under the mouse, and one whose row is open.
    pointed: Option<Grip>,
    opened: Option<Grip>,
}

/// The inside of the Choose sensors window, which docks.
pub fn tab(
    InMut(ui): InMut<egui::Ui>,
    mut session: ResMut<Session>,
    options: Res<Options>,
    mut kept: ResMut<Kept>,
    mut files: ResMut<Files>,
    mut sources: ResMut<Sources>,
    mut show: ResMut<Show>,
) {
    let i = session.chosen();
    let file = kept.file.get(&session, &options);
    let live = Choosing {
        sources: &mut sources,
        files: &mut files,
        robot: sources::robot_key(&options.robot, &options.scene, &session.names, i),
        file: file.map(|f| crate::library::id(&f)).unwrap_or_default(),
        ros: session.cfg_of(i).connection == Connection::Ros2,
        chosen_robot: i,
    };
    if contents(ui, &mut session, &options, &mut kept, live) {
        show.rig = true;
        crate::dock::bring_to_front(ui.ctx(), crate::rig::TITLE);
    }
}

/// Returns whether Open Mount… was pressed.
fn contents(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &Options,
    kept: &mut Kept,
    live: Choosing<'_>,
) -> bool {
    kept.lit = None;
    if session.is_real() {
        ui.label("Disconnect the real robot first: this changes the robot's file.");
        return false;
    }
    let robot = match kept.file.get(session, options) {
        Ok(robot) => robot,
        Err(e) => {
            let e = format!("The robot's file is not found: {e}");
            ui.colored_label(ui.visuals().error_fg_color, e);
            return false;
        }
    };
    if kept.robot != robot {
        kept.robot.clone_from(&robot);
        (kept.naming, kept.moving, kept.open) = (None, None, None);
    }
    kept.read_links(session);
    let cfg = &session.cfg;
    let mut w = Window {
        robot: &robot,
        body: body(cfg),
        may_scan: !matches!(cfg.kind, RobotKind::Arm(_)) && file_lidars(cfg).is_empty(),
        scanning: scanning(cfg),
        kept,
        change: None,
        renamed: None,
        live,
        pointed: None,
        opened: None,
    };
    ui.label(ABOUT);
    let mount = ui.button("Open Mount…").on_hover_text(MOUNT).clicked();
    ui.add_space(4.0);
    adder(ui, cfg, &mut w);
    ui.separator();
    // Only the list scrolls: adding stays in sight.
    egui::ScrollArea::vertical()
        .id_salt("fit_sensors")
        .auto_shrink([false, true])
        .show(ui, |ui| {
            mounted(ui, cfg, &mut w);
            taken_off(ui, cfg, &mut w);
            ui.add_space(6.0);
            ui.weak(REAL);
        });
    w.kept.lit = w.pointed.or(w.opened);
    if let Some(change) = w.change
        && commit(session, options, w.kept, change)
        && let Some((kind, old, new)) = w.renamed
    {
        w.live.renamed(kind, &old, &new);
    }
    mount
}

/// Writes a change into the robot's file and starts the robot again. False
/// when the file could not be written.
pub(crate) fn commit(
    session: &mut Session,
    options: &Options,
    kept: &mut Kept,
    change: Change,
) -> bool {
    let key = change.key;
    let before = match change.was {
        Some(was) => was,
        None => now_text(&session.cfg, key),
    };
    let table = change.table.unwrap_or_else(|| table(&session.cfg));
    let value = change.value.as_deref();
    // Another robot whose file is shared gets a copy of its own first.
    let file = crate::crew::own_file(session, options);
    let written = file.and_then(|robot| write(&robot, table, key, value).map(|()| robot));
    kept.file.forget();
    let robot = match written {
        Ok(robot) => robot,
        Err(e) => {
            session.error = Some(format!("The robot's file was not changed: {e:#}"));
            return false;
        }
    };
    kept.robot.clone_from(&robot);
    let gone = kept.gone.clone();
    if let Some(i) = change.back.filter(|&i| i < kept.gone.len()) {
        kept.gone.remove(i);
    }
    if let Some(part) = change.gone {
        kept.keep(&robot, part);
    }
    match change.undone {
        Some(was) => kept.gone = was,
        None => {
            kept.undo = Some(Undo {
                robot,
                table,
                key,
                before,
                gone,
            });
        }
    }
    (kept.naming, kept.moving, kept.open) = (None, None, change.open);
    restart_keeping_notice(session, options);
    true
}

/// Moves sensor `i` of `key` to `place` in the robot's file and starts the
/// robot again, as Move it does: for a sensor dragged in the 3D view.
pub(crate) fn move_sensor(
    session: &mut Session,
    options: &Options,
    kept: &mut Kept,
    key: &'static str,
    i: usize,
    place: [f64; 5],
) {
    let Some(change) = sensor_change(&session.cfg, key, i, Edit::Place(place)) else {
        return;
    };
    commit(session, options, kept, change);
}

/// The change that `edit` makes to sensor `i` of `key`, if the robot has it.
/// The IMU and the bumper can only be taken off.
pub(crate) fn sensor_change(cfg: &RobotConfig, key: &str, i: usize, edit: Edit) -> Option<Change> {
    let change = match key {
        "camera" if i < cfg.cameras().len() => edited(cfg.cameras(), "camera", i, edit),
        "thermal" if i < cfg.thermals().len() => edited(cfg.thermals(), "thermal", i, edit),
        "lidar" if i < file_lidars(cfg).len() => edited(file_lidars(cfg), "lidar", i, edit),
        "lidar_3d" if i < cfg.lidars_3d().len() => edited(cfg.lidars_3d(), "lidar_3d", i, edit),
        "ranges" if i < cfg.ranges().len() => edited(cfg.ranges(), "ranges", i, edit),
        "imu" | "bumper" if matches!(edit, Edit::Remove) => {
            let part = match cfg.imu() {
                Some(imu) if key == "imu" => Part::Imu(imu),
                _ if key == "bumper" && has_bumper(cfg) => Part::Bumper,
                _ => return None,
            };
            Change {
                gone: Some(part.clone()),
                ..Change::new(part.key(), None)
            }
        }
        _ => return None,
    };
    Some(change)
}

/// The change that puts sensor `i` of `key` on `on`: a link of an arm, a
/// pan-tilt head or a link of the robot's 3D model, or with none back on the
/// robot's body, where a new one of its kind would sit.
pub(crate) fn sensor_moved(
    cfg: &RobotConfig,
    key: &str,
    i: usize,
    on: Option<String>,
) -> Option<Change> {
    let looks = matches!(key, "camera" | "thermal" | "ranges");
    let place = if on.is_some() {
        on_link(on.as_deref(), looks)
    } else {
        on_body(key, body(cfg), looks)
    };
    sensor_change(cfg, key, i, Edit::On(on, place))
}

/// The change that adds a sensor of `key`, like model `model`, on `on` or
/// with none on the robot's body. None for a kind that the robot cannot
/// carry.
pub(crate) fn sensor_added(
    cfg: &RobotConfig,
    key: &'static str,
    model: usize,
    on: Option<String>,
) -> Option<Change> {
    if !can_add(cfg, key) {
        return None;
    }
    let on = on.filter(|_| on_arm_too(key));
    let part = put_on(new_part(cfg, key, model)?, on);
    Some(add_change(cfg, part))
}

/// The kinds of sensors, in the window's order: their keys, names and what
/// they do.
pub(crate) fn kinds() -> impl Iterator<Item = (&'static str, &'static str, &'static str)> {
    KINDS.iter().map(|k| (k.key, k.name, k.about))
}

/// What the list of sensors calls a kind, by its key.
pub(crate) fn short(key: &str) -> &'static str {
    kind(key).short
}

/// The row at the top: which kind of sensor to add and which model, and
/// Undo.
fn adder(ui: &mut egui::Ui, cfg: &RobotConfig, w: &mut Window<'_>) {
    let chosen = KINDS.get(w.kept.kind);
    if !chosen.is_some_and(|k| can_add(cfg, k.key)) {
        let first = KINDS.iter().position(|k| can_add(cfg, k.key));
        (w.kept.kind, w.kept.model) = (first.unwrap_or(0), 0);
    }
    let kind = &KINDS[w.kept.kind];
    let can_undo = w.kept.can_undo(w.robot);
    let (mut add, mut undo) = (false, false);
    ui.label(RichText::new("Add a sensor").strong());
    ui.horizontal_wrapped(|ui| {
        egui::ComboBox::from_id_salt("fit_kind")
            .width(220.0)
            .selected_text(kind.name)
            .show_ui(ui, |ui| {
                for (i, k) in KINDS.iter().enumerate() {
                    if !can_add(cfg, k.key) {
                        continue;
                    }
                    let item = ui.selectable_label(i == w.kept.kind, k.name);
                    if item.on_hover_text(k.about).clicked() {
                        (w.kept.kind, w.kept.model) = (i, 0);
                    }
                }
            })
            .response
            .on_hover_text(KIND);
        if model_name(kind.key, 0).is_some()
            && let Some(m) = like(ui, ("fit_add", kind.key, 0), kind.key, Some(w.kept.model))
        {
            w.kept.model = m;
        }
        // Straight onto the arm, such as a depth camera at its wrist.
        if let Some(links) = w.kept.links.as_ref().filter(|_| on_arm_too(kind.key))
            && let Some(chosen) = on_choice(ui, links, ("add", 0), w.kept.add_on.as_deref())
        {
            w.kept.add_on = chosen;
        }
        add = ui.button("Add").on_hover_text(ADD).clicked();
        if can_undo {
            undo = ui.button("Undo").on_hover_text(UNDO).clicked();
        }
    });
    ui.weak(kind.about);
    if undo && let Some(change) = w.kept.undo_change() {
        w.change = Some(change);
    }
    if add && let Some(part) = new_part(cfg, kind.key, w.kept.model) {
        let on = w.kept.add_on.clone().filter(|_| w.kept.links.is_some());
        w.change = Some(add_change(cfg, put_on(part, on)));
    }
}

/// Whether a sensor of `key` can sit on a link of the robot's arm: not the
/// IMU or the bumper, which are the robot's own.
pub(crate) fn on_arm_too(key: &str) -> bool {
    !matches!(key, "imu" | "bumper")
}

/// `part`, put on `link` of the robot's arm, just off it, or with none left
/// on the robot.
fn put_on(part: Part, link: Option<String>) -> Part {
    let Some(link) = link else {
        return part;
    };
    fn on<T: Fitted>(mut s: T, link: String) -> T {
        s.set_place(on_link(Some(link.as_str()), T::LOOKS));
        s.set_on(Some(link));
        s
    }
    match part {
        Part::Camera(c) => Part::Camera(on(c, link)),
        Part::Thermal(c) => Part::Thermal(on(c, link)),
        Part::Lidar(l) => Part::Lidar(on(l, link)),
        Part::Lidar3d(l) => Part::Lidar3d(on(l, link)),
        Part::Range(r) => Part::Range(on(r, link)),
        part @ (Part::Imu(_) | Part::Bumper) => part,
    }
}

/// The sensors on the robot, kind by kind, each in its file's order.
fn mounted(ui: &mut egui::Ui, cfg: &RobotConfig, w: &mut Window<'_>) {
    if KINDS.iter().all(|k| count(cfg, k.key) == 0) {
        ui.label(NONE);
    }
    rows(ui, w, "camera", cfg.cameras());
    rows(ui, w, "thermal", cfg.thermals());
    rows(ui, w, "lidar", file_lidars(cfg));
    rows(ui, w, "lidar_3d", cfg.lidars_3d());
    rows(ui, w, "ranges", cfg.ranges());
    if let Some(imu) = cfg.imu() {
        single(ui, w, Part::Imu(imu), IMU_AT);
    }
    if has_bumper(cfg) {
        single(ui, w, Part::Bumper, "Around the robot's body.");
    }
}

fn rows<T: Fitted>(ui: &mut egui::Ui, w: &mut Window<'_>, key: &'static str, all: &[T]) {
    for i in 0..all.len() {
        if let Some(edit) = row(ui, w, key, all, i) {
            // A renamed sensor keeps its live source.
            if let (Edit::Name(new), Some(live)) = (&edit, live_kind(key)) {
                w.renamed = Some((live, all[i].name().to_owned(), new.clone()));
            }
            w.change = Some(edited(all, key, i, edit));
        }
    }
}

/// A sensor that the robot has only once, and that has no name or place.
fn single(ui: &mut egui::Ui, w: &mut Window<'_>, part: Part, about: &str) {
    ui.horizontal(|ui| {
        let key = part.key();
        let name = ui.label(RichText::new(part.name()).strong());
        name.on_hover_text(kind(key).about);
        ui.weak(about);
        if ui.small_button("Remove").on_hover_text(REMOVE).clicked() {
            w.change = Some(Change {
                gone: Some(part.clone()),
                ..Change::new(key, None)
            });
        }
    });
    if matches!(part, Part::Imu(_)) {
        sources::choose(ui, &mut w.live, sources::Kind::Imu, "imu", false);
    }
}

/// The kind of live source that a sensor of `key` can take, if any.
fn live_kind(key: &str) -> Option<sources::Kind> {
    match key {
        "camera" => Some(sources::Kind::Camera),
        "lidar" => Some(sources::Kind::Scanner),
        _ => None,
    }
}

/// One sensor: its name, kind and model, whether it is connected, and when
/// open, where it sits and more. Returns what was changed.
fn row<T: Fitted>(
    ui: &mut egui::Ui,
    w: &mut Window<'_>,
    key: &'static str,
    all: &[T],
    i: usize,
) -> Option<Edit> {
    let s = &all[i];
    let id = ui.make_persistent_id(("fit", key, i));
    let mut state = CollapsingState::load_with_default_open(ui.ctx(), id, false);
    if w.kept.open == Some((key, i)) {
        state.set_open(true);
        w.kept.open = None;
    }
    let mut edit = None;
    // A colour camera is shown as a kind of its own, with its own models.
    let list = s.list_key(key);
    let header = state.show_header(ui, |ui| {
        name(ui, w.kept, key, all, i, &mut edit);
        ui.weak(kind(list).short);
        let model = s.model(key).and_then(|m| model_name(list, m));
        ui.weak(model.unwrap_or("own measures"));
        let mut on = s.connected();
        let connected = ui.checkbox(&mut on, "Connected").on_hover_text(CONNECTED);
        if connected.changed() {
            edit = Some(Edit::Connected(on));
        }
        if ui.small_button("Remove").on_hover_text(REMOVE).clicked() {
            edit = Some(Edit::Remove);
        }
        if let Some(live) = live_kind(key) {
            sources::badge(ui, &w.live, live, s.name());
        }
    });
    let open = header.is_open();
    let (_, head, body) = header.body(|ui| details(ui, w, key, all, i, &mut edit));
    let pointed =
        head.response.contains_pointer() || body.is_some_and(|b| b.response.contains_pointer());
    if pointed {
        w.pointed = Some((key, i));
    } else if open && w.opened.is_none() {
        w.opened = Some((key, i));
    }
    edit
}

/// The sensor's name, which a click lets one change.
fn name<T: Sensor>(
    ui: &mut egui::Ui,
    kept: &mut Kept,
    key: &'static str,
    all: &[T],
    i: usize,
    edit: &mut Option<Edit>,
) {
    let now = all[i].name();
    let mine = matches!(&kept.naming, Some(n) if n.key == key && n.i == i);
    if !mine {
        let text = RichText::new(now).strong();
        let label = egui::Label::new(text).sense(egui::Sense::click());
        if ui.add(label).on_hover_text(RENAME).clicked() {
            kept.naming = Some(Naming {
                key,
                i,
                text: now.to_owned(),
                focus: true,
            });
        }
        return;
    }
    let Some(naming) = kept.naming.as_mut() else {
        return;
    };
    let field = egui::TextEdit::singleline(&mut naming.text)
        .desired_width(110.0)
        .char_limit(40);
    let field = ui.add(field).on_hover_text(NAMING);
    crate::text_menu::menu(&field, true);
    if naming.focus {
        field.request_focus();
        naming.focus = false;
    }
    let problem = name_problem(&naming.text, all, i);
    if let Some(problem) = problem {
        let red = ui.visuals().error_fg_color;
        ui.colored_label(red, problem);
    }
    if !field.lost_focus() {
        return;
    }
    let escaped = ui.input(|input| input.key_pressed(egui::Key::Escape));
    let done = escaped || naming.text == now;
    let new = (!done && problem.is_none()).then(|| naming.text.clone());
    if done {
        kept.naming = None;
    }
    if let Some(new) = new {
        *edit = Some(Edit::Name(new));
    }
}

/// What is wrong with a new name of sensor `i`, if anything. The robot's file
/// needs names that ROS topics can have, each once among its kind.
fn name_problem<T: Sensor>(name: &str, all: &[T], i: usize) -> Option<&'static str> {
    let taken = all
        .iter()
        .enumerate()
        .any(|(j, s)| j != i && s.name() == name);
    if name.is_empty() {
        Some("It needs a name.")
    } else if !name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') {
        Some("Only letters, digits and _, please.")
    } else if taken {
        Some("Another of its kind has this name.")
    } else {
        None
    }
}

/// What an open sensor shows: what it is, which model it is like, where it
/// sits, and more.
fn details<T: Fitted>(
    ui: &mut egui::Ui,
    w: &mut Window<'_>,
    key: &'static str,
    all: &[T],
    i: usize,
    edit: &mut Option<Edit>,
) {
    let s = &all[i];
    let list = s.list_key(key);
    let kind = kind(list);
    ui.label(kind.about);
    ui.weak(kind.ros);
    ui.weak(kind.other);
    ui.horizontal(|ui| {
        ui.label("Like");
        if let Some(m) = like(ui, ("fit_like", key, i), list, s.model(key)) {
            *edit = Some(Edit::Model(m));
        }
    });
    let now = s.place();
    let on = s.on();
    // Quick places on the body's edge, for one on the robot.
    if let Some(body) = w.body.filter(|_| on.is_none()) {
        let salt = ("fit_put", key, i);
        if let Some(place) = put(ui, salt, T::LOOKS, now, body) {
            *edit = Some(Edit::Place(place));
        }
    }
    place(ui, w.kept, (key, i), now, T::LOOKS, on, edit);
    if let Some(Edit::On(on, place)) = edit.as_mut()
        && on.is_none()
    {
        // Back on the robot: where a new one of its kind would sit.
        *place = on_body(key, w.body, T::LOOKS);
    }
    if let Some(live) = live_kind(key) {
        let depth = list != "colour_camera";
        sources::choose(ui, &mut w.live, live, s.name(), depth);
    }
    // One on the arm moves with it, so it cannot serve as the scanner.
    let offered = w.may_scan && now[3] == 0.0 && on.is_none();
    if let Some(mut on) = s.scan(key)
        && offered
        && (on || !w.scanning)
    {
        let (words, help) = match key {
            "camera" => ("Use its depth as the laser scanner", CAMERA_SCAN),
            _ => ("Use it as the scanner, to map", LIDAR_SCAN),
        };
        let tick = ui.checkbox(&mut on, words);
        if tick.on_hover_text(help).changed() {
            *edit = Some(Edit::Scan(on));
        }
    }
    // Range sensors' topics go by their place in the list: none comes first.
    if key == "ranges" {
        return;
    }
    let first = match key {
        "camera" => FIRST_CAMERA,
        "lidar" => FIRST_SCANNER,
        _ => FIRST_OTHER,
    };
    if i > 0 {
        let button = ui.small_button("Make it the first");
        if button.on_hover_text(first).clicked() {
            *edit = Some(Edit::First);
        }
    } else if all.len() > 1 {
        ui.weak(first);
    }
}

/// Real sensors of `key` to choose from. Returns the one chosen.
fn like(
    ui: &mut egui::Ui,
    salt: (&str, &str, usize),
    key: &str,
    now: Option<usize>,
) -> Option<usize> {
    let shown = now.and_then(|m| model_name(key, m));
    let mut chosen = None;
    egui::ComboBox::from_id_salt(salt)
        .width(220.0)
        .selected_text(shown.unwrap_or("its own measures"))
        .show_ui(ui, |ui| {
            let mut m = 0;
            while let Some(name) = model_name(key, m) {
                let item = ui.selectable_label(now == Some(m), name);
                if item.clicked() && now != Some(m) {
                    chosen = Some(m);
                }
                m += 1;
            }
        })
        .response
        .on_hover_text(MODELS);
    chosen
}

/// Quick places on the robot's edge: which way it looks, or for a scanner,
/// on which side it sits. Returns the place chosen; the height stays.
fn put(
    ui: &mut egui::Ui,
    salt: (&str, &str, usize),
    looks: bool,
    now: Place,
    body: [f64; 3],
) -> Option<Place> {
    let [x, y, ..] = now;
    let shown = if !looks && x.hypot(y) < 0.05 {
        "Middle"
    } else {
        let way = y.atan2(x).to_degrees();
        let way = if looks { now[3] } else { way };
        (DIRECTIONS.iter())
            .find(|d| same_way(d.0, way))
            .map_or("Elsewhere", |d| d.1)
    };
    let mut chosen = None;
    ui.horizontal(|ui| {
        ui.label(if looks { "Looks" } else { "Sits" });
        egui::ComboBox::from_id_salt(salt)
            .selected_text(shown)
            .show_ui(ui, |ui| {
                if !looks && ui.selectable_label(shown == "Middle", "Middle").clicked() {
                    chosen = Some([0.0, 0.0, now[2], now[3], now[4]]);
                }
                for (yaw, name) in DIRECTIONS {
                    if ui.selectable_label(shown == name, name).clicked() {
                        chosen = Some(aimed(now, body, yaw, looks));
                    }
                }
            })
            .response
            .on_hover_text(if looks { LOOKS } else { SITS });
    });
    chosen
}

/// The numbers of where a sensor sits, which change only when Move it is
/// pressed, and what it is on: the robot, or a link of its arm.
fn place(
    ui: &mut egui::Ui,
    kept: &mut Kept,
    (key, i): Grip,
    now: Place,
    looks: bool,
    on: Option<&str>,
    edit: &mut Option<Edit>,
) {
    let moving = kept.moving.filter(|m| m.0 == key && m.1 == i);
    let mut place = moving.map_or(now, |m| m.2);
    let help = if on.is_some() { AT_LINK } else { AT };
    ui.horizontal_wrapped(|ui| {
        ui.label("At").on_hover_text(help);
        for v in &mut place[..3] {
            let drag = egui::DragValue::new(v).speed(0.01).suffix(" m");
            ui.add(drag).on_hover_text(help);
        }
        if let Some(links) = &kept.links
            && let Some(chosen) = on_choice(ui, links, (key, i), on)
        {
            let place = on_link(chosen.as_deref(), looks);
            *edit = Some(Edit::On(chosen, place));
        }
    });
    if let Some(link) = on {
        ui.weak(format!("From {}, and it moves with it.", link_name(link)));
    }
    if looks {
        ui.horizontal(|ui| {
            ui.label("Turned");
            let yaw = egui::DragValue::new(&mut place[3]).suffix("°");
            ui.add(yaw.range(-180.0..=180.0)).on_hover_text(YAW);
            ui.label("down");
            let tilt = egui::DragValue::new(&mut place[4]).suffix("°");
            ui.add(tilt.range(-90.0..=90.0)).on_hover_text(TILT);
        });
    }
    if place == now {
        if moving.is_some() {
            kept.moving = None;
        }
        return;
    }
    kept.moving = Some((key, i, place));
    ui.horizontal(|ui| {
        if ui.button("Move it").on_hover_text(MOVE).clicked() {
            *edit = Some(Edit::Place(place));
        }
        if ui.button("Cancel").clicked() {
            kept.moving = None;
        }
    });
}

/// What a sensor is on: the robot, or a link of its arm, `links`. Returns
/// the new choice: none for the robot.
fn on_choice(
    ui: &mut egui::Ui,
    links: &[String],
    (key, i): Grip,
    on: Option<&str>,
) -> Option<Option<String>> {
    let mut chosen = None;
    ui.label("on");
    egui::ComboBox::from_id_salt(("fit_on", key, i))
        .selected_text(on.map_or("the robot", link_name))
        .show_ui(ui, |ui| {
            if ui.selectable_label(on.is_none(), "the robot").clicked() && on.is_some() {
                chosen = Some(None);
            }
            let names = links.iter().map(String::as_str);
            for link in std::iter::once(TOOL).chain(names) {
                let this = on == Some(link);
                if ui.selectable_label(this, link_name(link)).clicked() && !this {
                    chosen = Some(Some(link.to_owned()));
                }
            }
        })
        .response
        .on_hover_text(ON);
    chosen
}

/// What the window calls a link of the robot's arm.
fn link_name(link: &str) -> &str {
    if link == TOOL { "the tool" } else { link }
}

/// Where a sensor sits when it is put on `link` of the robot's arm: just off
/// it. On the tool, one that looks one way looks along the tool, beside it.
fn on_link(link: Option<&str>, looks: bool) -> Place {
    match link {
        Some(TOOL) if looks => [0.05, 0.0, -0.05, 0.0, -90.0],
        _ => [0.0, 0.0, 0.05, 0.0, 0.0],
    }
}

/// Where a sensor of `key` sits when it is put back on the robot, `body`:
/// where a new one of its kind would.
fn on_body(key: &str, body: Option<[f64; 3]>, looks: bool) -> Place {
    match (key, body) {
        ("lidar", Some([_, top, _])) => [0.0, 0.0, round(top + 0.08), 0.0, 0.0],
        ("lidar_3d", Some([_, top, _])) => [0.0, 0.0, round(top + 0.1), 0.0, 0.0],
        ("ranges", Some(body)) => {
            let [x, y, z] = edge(body, 0.0);
            [x, y, z, 0.0, 0.0]
        }
        (_, Some([front, top, _])) if looks => [round(front), 0.0, round(top), 0.0, 10.0],
        (_, Some([_, top, _])) => [0.0, 0.0, round(top), 0.0, 0.0],
        // An arm's camera looks at its work from behind it.
        (_, None) => [-0.6, 0.0, 1.0, 0.0, 40.0],
    }
}

/// Sensors taken off while the app runs, to put them back.
fn taken_off(ui: &mut egui::Ui, cfg: &RobotConfig, w: &mut Window<'_>) {
    let (mut back, mut first) = (None, true);
    for (i, (robot, part)) in w.kept.gone.iter().enumerate() {
        if robot != w.robot || !can_add(cfg, part.key()) {
            continue;
        }
        if first {
            ui.add_space(6.0);
            let title = RichText::new("Taken off").strong();
            ui.label(title).on_hover_text(BACK);
            first = false;
        }
        ui.horizontal(|ui| {
            ui.label(part.name());
            ui.weak(kind(part.shown_key()).short);
            if ui.small_button("Put back").on_hover_text(BACK).clicked() {
                back = Some(i);
            }
        });
    }
    if let Some(i) = back {
        let part = w.kept.gone[i].1.clone();
        let mut change = add_change(cfg, part);
        change.back = Some(i);
        w.change = Some(change);
    }
}

/// The kind with this key.
fn kind(key: &str) -> &'static Kind {
    KINDS.iter().find(|k| k.key == key).unwrap_or(&KINDS[0])
}

/// Whether the robot can carry a sensor of this kind and has room for one
/// more: an arm only cameras, and any robot only one IMU and one bumper.
pub(crate) fn can_add(cfg: &RobotConfig, key: &str) -> bool {
    match (&cfg.kind, key) {
        (RobotKind::Arm(_), key) => matches!(key, "camera" | "colour_camera"),
        (_, "imu") => cfg.imu().is_none(),
        (RobotKind::Mobile(m), "bumper") => !m.bumper,
        (_, "bumper") => false,
        _ => true,
    }
}

fn has_bumper(cfg: &RobotConfig) -> bool {
    matches!(&cfg.kind, RobotKind::Mobile(m) if m.bumper)
}

/// How many sensors of this kind the robot's file has.
fn count(cfg: &RobotConfig, key: &str) -> usize {
    match key {
        "camera" => cfg.cameras().len(),
        "thermal" => cfg.thermals().len(),
        "lidar" => file_lidars(cfg).len(),
        "lidar_3d" => cfg.lidars_3d().len(),
        "ranges" => cfg.ranges().len(),
        "imu" => usize::from(cfg.imu().is_some()),
        "bumper" => usize::from(has_bumper(cfg)),
        _ => 0,
    }
}

/// The robot's laser scanners that its file has: not one that a camera or a
/// 3D lidar makes.
pub(crate) fn file_lidars(cfg: &RobotConfig) -> &[Lidar] {
    let all = cfg.lidars();
    if all.iter().any(Lidar::is_made) {
        &[]
    } else {
        all
    }
}

/// Whether a camera or a 3D lidar is ticked to serve as the scanner.
fn scanning(cfg: &RobotConfig) -> bool {
    cfg.cameras().iter().any(|c| c.scan) || cfg.lidars_3d().iter().any(|l| l.scan)
}

/// The name of model `i` of a kind, or none past the last.
pub(crate) fn model_name(key: &str, i: usize) -> Option<&'static str> {
    match key {
        "camera" => CAMERAS.get(i).map(|m| m.0),
        "colour_camera" => COLOUR_CAMERAS.get(i).map(|m| m.0),
        "thermal" => THERMALS.get(i).map(|m| m.0),
        "lidar" => SCANNERS.get(i).map(|m| m.0),
        "lidar_3d" => LIDARS_3D.get(i).map(|m| m.0),
        "ranges" => RANGE_MODELS.get(i).copied(),
        _ => None,
    }
}

/// What a new sensor of this model is called, until one renames it.
fn short_name(model: &str) -> &'static str {
    match model {
        "Generic depth camera" => "camera",
        "Generic USB webcam" => "webcam",
        m if m.starts_with("Logitech C920") => "c920",
        "Logitech C270" => "c270",
        m if m.starts_with("Raspberry Pi Camera") => "picam",
        "Arducam OV5647" => "arducam",
        "Generic thermal camera" => "thermal",
        "Generic laser scanner" => "lidar",
        "Generic 3D lidar" => "lidar_3d",
        m if m.starts_with("Intel RealSense") => "realsense",
        m if m.starts_with("Slamtec") => "rplidar",
        m if m.starts_with("Ouster") => "ouster",
        m if m.starts_with("FLIR") => "flir",
        m if m.starts_with("Orbbec Gemini") => "gemini",
        "Orbbec Astra" => "astra",
        m if m.starts_with("Stereolabs ZED") => "zed",
        m if m.starts_with("Luxonis OAK-D") => "oak",
        m if m.starts_with("Azure Kinect") => "kinect",
        m if m.starts_with("InfiRay") => "infiray",
        "Seek Mosaic Core" => "seek",
        "LDS-01 (TurtleBot3)" => "lds",
        m if m.starts_with("LDRobot") => "ld19",
        "YDLIDAR X4" => "ydlidar",
        m if m.starts_with("Hokuyo") => "hokuyo",
        m if m.starts_with("SICK") => "sick",
        m if m.starts_with("Velodyne") => "velodyne",
        m if m.starts_with("Hesai") => "hesai",
        m if m.starts_with("Livox") => "livox",
        m if m.starts_with("Generic fisheye") => "fisheye",
        "Unitree L1 (Go2)" => "unitree_l1",
        "Infrared, as Sharp GP2Y0A21" => "infrared",
        "Ultrasonic, as HC-SR04" => "sonar",
        "Time-of-flight, as VL53L1X" => "tof",
        _ => "sensor",
    }
}

/// A new sensor of `key`, like model `model`, at a free place on the robot.
/// None for a kind that the robot cannot carry.
fn new_part(cfg: &RobotConfig, key: &'static str, model: usize) -> Option<Part> {
    let taken = positions(cfg);
    let name = model_name(key, model).map_or(key, short_name).to_owned();
    let part = match (key, body(cfg)) {
        ("camera" | "colour_camera" | "thermal", Some([front, top, _])) => {
            let tilt = if key == "thermal" { 0.0 } else { 10.0 };
            let at = free([round(front), 0.0, round(top)], &taken, 0.06);
            camera(key, at, tilt, model, name)
        }
        // An arm's looks at its work from behind it.
        ("camera" | "colour_camera", None) => {
            let at = free([-0.6, 0.0, 1.0], &taken, 0.06);
            camera(key, at, 40.0, model, name)
        }
        ("lidar", Some([_, top, _])) => {
            let mut l = Lidar {
                position: free([0.0, 0.0, round(top + 0.08)], &taken, 0.12),
                rays: 360,
                min_range: 0.12,
                range: 10.0,
                noise: 0.01,
                spinning: true,
                fov: 360.0,
                name,
                connected: true,
                topic: String::new(),
                made_from: None,
                on: None,
            };
            l.take_model(key, model);
            Part::Lidar(l)
        }
        ("lidar_3d", Some([_, top, _])) => {
            let mut l = Lidar3d::at(free([0.0, 0.0, round(top + 0.1)], &taken, 0.12));
            l.take_model(key, model);
            l.name = name;
            Part::Lidar3d(l)
        }
        ("ranges", Some(body)) => Part::Range(RangeSensor {
            kind: RangeKind::ALL[model.min(2)],
            position: free(edge(body, 0.0), &taken, 0.06),
            yaw: 0.0,
            tilt: 0.0,
            fov: None,
            min_range: None,
            range: None,
            name,
            connected: true,
            on: None,
        }),
        ("imu", _) => Part::Imu(Inertial::default()),
        ("bumper", _) => Part::Bumper,
        _ => return None,
    };
    Some(part)
}

/// A new camera of `key`, like model `model`. A colour camera measures no
/// depth.
fn camera(key: &str, at: [f64; 3], tilt: f64, model: usize, name: String) -> Part {
    let mut c = Camera::at(at, tilt);
    c.depth = key != "colour_camera";
    let key = match key {
        "thermal" => "thermal",
        _ => "camera",
    };
    c.take_model(key, model);
    c.name = name;
    c.part(key)
}

/// Where the robot's sensors sit.
fn positions(cfg: &RobotConfig) -> Vec<[f64; 3]> {
    let mut all: Vec<[f64; 3]> = cfg.cameras().iter().map(|c| c.position).collect();
    all.extend(cfg.thermals().iter().map(|c| c.position));
    all.extend(file_lidars(cfg).iter().map(|l| l.position));
    all.extend(cfg.lidars_3d().iter().map(|l| l.position));
    all.extend(cfg.ranges().iter().map(|r| r.position));
    all
}

/// `at`, or a place beside it, `step` metres at a time to the right and the
/// left, where no sensor sits yet: so that a new one does not sit inside
/// another.
fn free(at: [f64; 3], taken: &[[f64; 3]], step: f64) -> [f64; 3] {
    let used = |p: [f64; 3]| taken.iter().any(|&t| close(t, p));
    for n in 0..16_i32 {
        let side = if n % 2 == 0 { 1 } else { -1 };
        let y = round(at[1] + f64::from((n + 1) / 2 * side) * step);
        let p = [at[0], y, at[2]];
        if !used(p) {
            return p;
        }
    }
    at
}

fn close(a: [f64; 3], b: [f64; 3]) -> bool {
    (0..3).all(|i| (a[i] - b[i]).abs() < 0.03)
}

/// To the centimetre.
fn round(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 0.01
}

/// The change that puts `part` on the robot, after the others of its kind,
/// with a name that none of them has.
fn add_change(cfg: &RobotConfig, part: Part) -> Change {
    let key = part.key();
    // One is the robot's scanner at most.
    let busy = scanning(cfg) || !file_lidars(cfg).is_empty();
    let value = match part {
        Part::Camera(c) => grown(cfg.cameras(), c, key, busy),
        Part::Thermal(c) => grown(cfg.thermals(), c, key, busy),
        Part::Lidar(l) => grown(file_lidars(cfg), l, key, busy),
        Part::Lidar3d(l) => grown(cfg.lidars_3d(), l, key, busy),
        Part::Range(r) => grown(cfg.ranges(), r, key, busy),
        Part::Imu(i) => imu_text(i),
        Part::Bumper => "true".to_owned(),
    };
    Change {
        open: Some((key, count(cfg, key))),
        ..Change::new(key, Some(value))
    }
}

/// The robot file's value of a kind with `new` after `all`.
fn grown<T: Fitted>(all: &[T], mut new: T, key: &str, busy: bool) -> String {
    let name = unique(new.name(), all);
    *new.name_mut() = name;
    if busy {
        new.set_scan(false);
    }
    let mut all = all.to_vec();
    all.push(new);
    T::all_text(&all, key)
}

/// `base`, or base2, base3 and so on, whichever none of `all` is called.
fn unique<T: Sensor>(base: &str, all: &[T]) -> String {
    let base = if base.is_empty() { "sensor" } else { base };
    let taken = |name: &str| all.iter().any(|s| s.name() == name);
    if !taken(base) {
        return base.to_owned();
    }
    (2..)
        .map(|n| format!("{base}{n}"))
        .find(|name| !taken(name.as_str()))
        .unwrap_or_default()
}

/// The change that one edit of sensor `i` makes to its kind in the robot's
/// file.
fn edited<T: Fitted>(all: &[T], key: &'static str, i: usize, edit: Edit) -> Change {
    let mut all = all.to_vec();
    let mut gone = None;
    match edit {
        Edit::Name(name) => *all[i].name_mut() = name,
        Edit::Connected(on) => *all[i].connected_mut() = on,
        Edit::Remove => gone = Some(all.remove(i).part(key)),
        Edit::First => {
            let s = all.remove(i);
            all.insert(0, s);
        }
        Edit::Place(place) => all[i].set_place(place),
        Edit::Model(m) => all[i].take_model(key, m),
        Edit::Scan(on) => all[i].set_scan(on),
        Edit::On(on, place) => {
            all[i].set_place(place);
            all[i].set_on(on);
        }
    }
    let value = (!all.is_empty()).then(|| T::all_text(&all, key));
    Change {
        gone,
        ..Change::new(key, value)
    }
}

/// A sensor that a robot can have several of, which the window adds, names,
/// moves and takes off.
trait Fitted: Clone + Sensor {
    /// It looks one way, and down, as cameras do. Scanners see all around.
    const LOOKS: bool;
    fn place(&self) -> Place;
    fn set_place(&mut self, place: Place);
    fn connected_mut(&mut self) -> &mut bool;
    /// Whose models it takes and what the window calls it: its kind's
    /// `key`, or another for a colour camera.
    fn list_key(&self, key: &'static str) -> &'static str {
        key
    }
    /// Which model of its kind it is, by its measures.
    fn model(&self, key: &str) -> Option<usize>;
    /// Takes the measures of model `i` of its kind. Where it sits stays.
    fn take_model(&mut self, key: &str, i: usize);
    /// Whether it serves as the robot's scanner, for one that can.
    fn scan(&self, _key: &str) -> Option<bool> {
        None
    }
    fn set_scan(&mut self, _on: bool) {}
    /// Fixes it to a link of the robot's arm, or with none to the robot.
    /// One on the arm cannot serve as the scanner.
    fn set_on(&mut self, on: Option<String>) {
        if on.is_some() {
            self.set_scan(false);
        }
        *self.on_mut() = on;
    }
    fn on_mut(&mut self) -> &mut Option<String>;
    /// It as kept when it is taken off.
    fn part(self, key: &str) -> Part;
    /// All of a kind, as the robot's file has them.
    fn all_text(all: &[Self], key: &str) -> String;
}

impl Fitted for Camera {
    const LOOKS: bool = true;
    fn place(&self) -> Place {
        let [x, y, z] = self.position;
        [x, y, z, self.yaw, self.tilt]
    }
    fn set_place(&mut self, [x, y, z, yaw, tilt]: Place) {
        (self.position, self.yaw, self.tilt) = ([x, y, z], yaw, tilt);
        // Only one that looks ahead serves as a scanner.
        self.scan &= yaw == 0.0;
    }
    fn connected_mut(&mut self) -> &mut bool {
        &mut self.connected
    }
    fn on_mut(&mut self) -> &mut Option<String> {
        &mut self.on
    }
    fn list_key(&self, key: &'static str) -> &'static str {
        if key == "camera" && !self.depth {
            "colour_camera"
        } else {
            key
        }
    }
    /// A colour camera's among colour cameras, so that it stays one. Depth
    /// camera models have no fisheye lens.
    fn model(&self, key: &str) -> Option<usize> {
        let (fov, size, fisheye) = (self.fov, self.size, self.fisheye);
        if key == "thermal" {
            (THERMALS.iter()).position(|m| near(m.1, fov) && m.2 == size)
        } else if !self.depth {
            let same = |m: &ColourModel| m.3 == fisheye && m.2 == size;
            (COLOUR_CAMERAS.iter()).position(|m| same(m) && near(m.1, fov))
        } else if fisheye {
            None
        } else {
            (CAMERAS.iter()).position(|m| near(m.1, fov) && m.2 == size)
        }
    }
    fn take_model(&mut self, key: &str, i: usize) {
        if key == "thermal" {
            if let Some(&(_, fov, size)) = THERMALS.get(i) {
                (self.fov, self.size, self.range) = (fov, size, 30.0);
            }
        } else if !self.depth {
            if let Some(&(_, fov, size, fisheye)) = COLOUR_CAMERAS.get(i) {
                (self.fov, self.size, self.range) = (fov, size, COLOUR_RANGE);
                self.fisheye = fisheye;
            }
        } else if let Some(&(_, fov, size, range)) = CAMERAS.get(i) {
            (self.fov, self.size, self.range) = (fov, size, range);
            self.fisheye = false;
        }
    }
    /// Only a camera that measures depth can serve as the scanner.
    fn scan(&self, key: &str) -> Option<bool> {
        (key == "camera" && self.depth).then_some(self.scan)
    }
    fn set_scan(&mut self, on: bool) {
        self.scan = on;
    }
    fn part(self, key: &str) -> Part {
        if key == "thermal" {
            Part::Thermal(self)
        } else {
            Part::Camera(self)
        }
    }
    fn all_text(all: &[Self], key: &str) -> String {
        list_text(all, key, camera_text)
    }
}

impl Fitted for Lidar {
    const LOOKS: bool = false;
    fn place(&self) -> Place {
        let [x, y, z] = self.position;
        [x, y, z, 0.0, 0.0]
    }
    fn set_place(&mut self, [x, y, z, ..]: Place) {
        self.position = [x, y, z];
    }
    fn connected_mut(&mut self) -> &mut bool {
        &mut self.connected
    }
    fn on_mut(&mut self) -> &mut Option<String> {
        &mut self.on
    }
    fn model(&self, _key: &str) -> Option<usize> {
        let (fov, rays, range) = (self.fov, self.rays, self.range);
        (SCANNERS.iter()).position(|m| m.2 == rays && near(m.1, fov) && near(m.4, range))
    }
    fn take_model(&mut self, _key: &str, i: usize) {
        if let Some(&(_, fov, rays, nearest, range, noise)) = SCANNERS.get(i) {
            (self.fov, self.rays, self.noise) = (fov, rays, noise);
            (self.min_range, self.range) = (nearest, range);
        }
    }
    fn part(self, _key: &str) -> Part {
        Part::Lidar(self)
    }
    fn all_text(all: &[Self], key: &str) -> String {
        list_text(all, key, lidar_text)
    }
}

impl Fitted for Lidar3d {
    const LOOKS: bool = false;
    fn place(&self) -> Place {
        let [x, y, z] = self.position;
        [x, y, z, 0.0, 0.0]
    }
    fn set_place(&mut self, [x, y, z, ..]: Place) {
        self.position = [x, y, z];
    }
    fn connected_mut(&mut self) -> &mut bool {
        &mut self.connected
    }
    fn on_mut(&mut self) -> &mut Option<String> {
        &mut self.on
    }
    fn model(&self, _key: &str) -> Option<usize> {
        let (channels, rays, range, fov) = (self.channels, self.rays, self.range, self.fov);
        let same = |m: &Lidar3dModel| m.1 == channels && m.2 == rays && near(m.6, fov);
        (LIDARS_3D.iter()).position(|m| same(m) && near(m.5, range))
    }
    fn take_model(&mut self, _key: &str, i: usize) {
        if let Some(&(_, channels, rays, spread, nearest, range, fov)) = LIDARS_3D.get(i) {
            (self.channels, self.rays, self.spread) = (channels, rays, spread);
            (self.min_range, self.range, self.fov) = (nearest, range, fov);
        }
    }
    fn scan(&self, _key: &str) -> Option<bool> {
        Some(self.scan)
    }
    fn set_scan(&mut self, on: bool) {
        self.scan = on;
    }
    fn part(self, _key: &str) -> Part {
        Part::Lidar3d(self)
    }
    fn all_text(all: &[Self], key: &str) -> String {
        list_text(all, key, lidar_3d_text)
    }
}

impl Fitted for RangeSensor {
    const LOOKS: bool = true;
    fn place(&self) -> Place {
        let [x, y, z] = self.position;
        [x, y, z, self.yaw, self.tilt]
    }
    fn set_place(&mut self, [x, y, z, yaw, tilt]: Place) {
        (self.position, self.yaw, self.tilt) = ([x, y, z], yaw, tilt);
    }
    fn connected_mut(&mut self) -> &mut bool {
        &mut self.connected
    }
    fn on_mut(&mut self) -> &mut Option<String> {
        &mut self.on
    }
    fn model(&self, _key: &str) -> Option<usize> {
        RangeKind::ALL.iter().position(|k| *k == self.kind)
    }
    /// Another kind measures as a usual one of its kind.
    fn take_model(&mut self, _key: &str, i: usize) {
        if let Some(&kind) = RangeKind::ALL.get(i) {
            self.kind = kind;
            (self.fov, self.min_range, self.range) = (None, None, None);
        }
    }
    fn part(self, _key: &str) -> Part {
        Part::Range(self)
    }
    fn all_text(all: &[Self], _key: &str) -> String {
        ranges_text(all)
    }
}

/// The value of `key` in the robot's file, as this window writes it, or none
/// when the robot has none.
fn now_text(cfg: &RobotConfig, key: &str) -> Option<String> {
    let text = match key {
        "camera" => some_text(cfg.cameras(), key)?,
        "thermal" => some_text(cfg.thermals(), key)?,
        "lidar" => some_text(file_lidars(cfg), key)?,
        "lidar_3d" => some_text(cfg.lidars_3d(), key)?,
        "ranges" => some_text(cfg.ranges(), key)?,
        "imu" => imu_text(cfg.imu()?),
        "bumper" if has_bumper(cfg) => "true".to_owned(),
        // Lights, heads and more, which the Mount window adds.
        _ => crate::rig::now_text(cfg, key)?,
    };
    Some(text)
}

fn some_text<T: Fitted>(all: &[T], key: &str) -> Option<String> {
    (!all.is_empty()).then(|| T::all_text(all, key))
}

fn imu_text(i: Inertial) -> String {
    let (noise, drift, accel) = (i.noise, i.drift, i.accel_noise);
    format!("{{ noise = {noise:?}, drift = {drift:?}, accel_noise = {accel:?} }}")
}

/// The robot's table in its file.
fn table(cfg: &RobotConfig) -> &'static str {
    match cfg.kind {
        RobotKind::Mobile(_) => "type.mobile",
        RobotKind::Legged(_) => "type.legged",
        RobotKind::Drone(_) => "type.drone",
        RobotKind::Arm(_) => "type.arm",
    }
}

/// How far the robot's front is from its centre, how high its top is, and
/// half its width, in metres, as positions in its file count them. None for
/// an arm.
pub(crate) fn body(cfg: &RobotConfig) -> Option<[f64; 3]> {
    match &cfg.kind {
        RobotKind::Mobile(m) => {
            let top = m.size[2] + 0.4 * m.wheel_radius;
            Some([m.size[0] / 2.0, top, m.size[1] / 2.0])
        }
        RobotKind::Legged(l) => Some([l.size[0] / 2.0, l.size[2], l.size[1] / 2.0]),
        RobotKind::Drone(d) => Some([d.arm_length / 2.0, 0.05, d.arm_length / 2.0]),
        RobotKind::Arm(_) => None,
    }
}

/// `now` moved to the robot's edge `yaw` degrees round, as high as it was.
/// One that looks one way then looks that way.
fn aimed(now: Place, body: [f64; 3], yaw: f64, looks: bool) -> Place {
    let [x, y, _] = edge(body, yaw);
    let turn = if looks { yaw } else { now[3] };
    [x, y, now[2], turn, now[4]]
}

fn same_way(a: f64, b: f64) -> bool {
    let off = (a - b).rem_euclid(360.0);
    off.min(360.0 - off) < 1.0
}

/// A place on the robot's edge `yaw` degrees round, a little below its top.
fn edge([front, top, half]: [f64; 3], yaw: f64) -> [f64; 3] {
    let a = yaw.to_radians();
    [
        round(front * a.cos()),
        round(half * a.sin()),
        round(0.6 * top),
    ]
}

/// Sensors of one kind in the robot's file: one alone as its table, several
/// as a list, each with its name. `usual`: the name of one alone of its kind.
fn list_text<T>(all: &[T], usual: &str, text: fn(&T, &str) -> String) -> String {
    if let [one] = all {
        return text(one, usual);
    }
    let all: Vec<String> = all.iter().map(|s| text(s, "")).collect();
    format!("[\n    {},\n]", all.join(",\n    "))
}

/// `usual`: the name of one alone of its kind.
fn camera_text(c: &Camera, usual: &str) -> String {
    let ([x, y, z], [w, h]) = (c.position, c.size);
    let (tilt, fov, range, scan) = (c.tilt, c.fov, c.range, c.scan);
    let mut parts = vec![
        format!("position = [{x:?}, {y:?}, {z:?}], tilt = {tilt:?}, fov = {fov:?}"),
        format!("size = [{w}, {h}], range = {range:?}"),
    ];
    // A colour camera, such as a webcam, measures no depth, so cannot scan.
    if c.depth {
        parts.push(format!("scan = {scan}"));
    } else {
        parts.push("depth = false".to_owned());
    }
    if c.yaw != 0.0 {
        parts.push(format!("yaw = {:?}", c.yaw));
    }
    if c.fisheye {
        parts.push("fisheye = true".to_owned());
    }
    if c.labels {
        parts.push("labels = true".to_owned());
    }
    parts.extend(on_text(c.on.as_deref()));
    parts.extend(told_apart(c, usual));
    format!("{{ {} }}", parts.join(", "))
}

/// `on = "link"`, for a sensor on a link of the robot's arm.
pub(crate) fn on_text(on: Option<&str>) -> Option<String> {
    on.map(|link| format!("on = {link:?}"))
}

fn lidar_text(l: &Lidar, usual: &str) -> String {
    let [x, y, z] = l.position;
    let (rays, near, far) = (l.rays, l.min_range, l.range);
    let (noise, fov, spinning) = (l.noise, l.fov, l.spinning);
    let mut parts = vec![
        format!("position = [{x:?}, {y:?}, {z:?}]"),
        format!("rays = {rays}, min_range = {near:?}, range = {far:?}"),
        format!("noise = {noise:?}, fov = {fov:?}, spinning = {spinning}"),
    ];
    parts.extend(on_text(l.on.as_deref()));
    parts.extend(told_apart(l, usual));
    format!("{{ {} }}", parts.join(", "))
}

fn lidar_3d_text(l: &Lidar3d, usual: &str) -> String {
    let ([x, y, z], [down, up]) = (l.position, l.spread);
    let (channels, rays) = (l.channels, l.rays);
    let (near, far, noise) = (l.min_range, l.range, l.noise);
    let mut parts = vec![
        format!("position = [{x:?}, {y:?}, {z:?}]"),
        format!("channels = {channels}, rays = {rays}, spread = [{down:?}, {up:?}]"),
        format!("min_range = {near:?}, range = {far:?}, noise = {noise:?}"),
    ];
    if l.fov != 360.0 {
        parts.push(format!("fov = {:?}", l.fov));
    }
    if l.scan {
        parts.push("scan = true".to_owned());
    }
    parts.extend(on_text(l.on.as_deref()));
    parts.extend(told_apart(l, usual));
    format!("{{ {} }}", parts.join(", "))
}

/// The name of a range sensor's kind in the robot's file.
fn kind_name(kind: RangeKind) -> &'static str {
    match kind {
        RangeKind::Infrared => "infrared",
        RangeKind::Ultrasonic => "ultrasonic",
        RangeKind::TimeOfFlight => "time_of_flight",
    }
}

fn ranges_text(all: &[RangeSensor]) -> String {
    let one = |(i, r): (usize, &RangeSensor)| {
        let [x, y, z] = r.position;
        let kind = kind_name(r.kind);
        let mut text = format!("{{ kind = \"{kind}\", position = ");
        text += &format!("[{x:?}, {y:?}, {z:?}]");
        let more = [
            ("yaw", Some(r.yaw)),
            ("tilt", Some(r.tilt)),
            ("fov", r.fov),
            ("min_range", r.min_range),
            ("range", r.range),
        ];
        for (key, value) in more {
            if let Some(v) = value.filter(|v| *v != 0.0 || key == "min_range") {
                text += &format!(", {key} = {v:?}");
            }
        }
        // A name such as range2 for the second is the one its place gives it.
        let number = r.name.strip_prefix("range").map(str::parse::<usize>);
        let by_place = matches!(number, Some(Ok(n)) if n == i + 1);
        if !r.name.is_empty() && !by_place {
            text += &format!(", name = {:?}", r.name);
        }
        if !r.connected {
            text += ", connected = false";
        }
        if let Some(on) = &r.on {
            text += &format!(", on = {on:?}");
        }
        text + " }"
    };
    let all: Vec<String> = all.iter().enumerate().map(one).collect();
    format!("[{}]", all.join(", "))
}

/// Puts `key = value` into the robot's file, or takes it out without a value.
fn write(robot: &Path, table: &str, key: &str, value: Option<&str>) -> anyhow::Result<()> {
    let text = std::fs::read_to_string(robot)?;
    write_atomic(robot, written(&text, table, key, value)?)?;
    Ok(())
}

/// A robot file's text with `key = value` in `[table]`, or without `key`.
/// An arm's tables, `arm` and `more_arms`, are tables of their own, with the
/// tables under them: `value` is all of them.
pub(crate) fn written(
    text: &str,
    table: &str,
    key: &str,
    value: Option<&str>,
) -> anyhow::Result<String> {
    if crate::rig::is_tables(key) {
        return crate::rig::with_tables(text, table, key, value);
    }
    let text = RobotConfig::remove(text, table, key)?;
    match value {
        Some(value) => RobotConfig::change(&text, table, key, value),
        None => Ok(text),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const AMR: &str = include_str!("../../../robots/amr.toml");
    const TWO: &str = include_str!("../../../robots/amr_two_cameras.toml");

    /// The robot's file after `change`.
    fn after(text: &str, change: &Change) -> anyhow::Result<String> {
        let text = RobotConfig::remove(text, "type.mobile", change.key)?;
        match &change.value {
            Some(value) => RobotConfig::change(&text, "type.mobile", change.key, value),
            None => Ok(text),
        }
    }

    #[test]
    fn cameras_of_any_model_are_added_with_names_of_their_own() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(AMR)?;
        let realsense = new_part(&cfg, "camera", 1).expect("a camera");
        let text = after(AMR, &add_change(&cfg, realsense))?;
        let cfg = RobotConfig::parse(&text)?;
        // One alone has a name too, when it is not "camera".
        assert_eq!(cfg.cameras()[0].name, "realsense");
        let another = new_part(&cfg, "camera", 1).expect("a camera");
        let text = after(&text, &add_change(&cfg, another))?;
        let cfg = RobotConfig::parse(&text)?;
        let gemini = new_part(&cfg, "camera", 5).expect("a camera");
        let text = after(&text, &add_change(&cfg, gemini))?;
        let cfg = RobotConfig::parse(&text)?;
        let names: Vec<&str> = cfg.cameras().iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names, ["realsense", "realsense2", "gemini"]);
        assert_eq!(cfg.cameras()[2].model("camera"), Some(5));
        // None sits inside another.
        let at: Vec<[f64; 3]> = cfg.cameras().iter().map(|c| c.position).collect();
        assert!(!close(at[0], at[1]) && !close(at[1], at[2]) && !close(at[0], at[2]));
        Ok(())
    }

    #[test]
    fn a_webcam_is_added_as_a_camera_without_depth() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(AMR)?;
        let webcam = new_part(&cfg, "colour_camera", 0).expect("a webcam");
        let text = after(AMR, &add_change(&cfg, webcam))?;
        assert!(text.contains("depth = false"), "{text}");
        let cfg = RobotConfig::parse(&text)?;
        let c = &cfg.cameras()[0];
        assert_eq!(c.name, "webcam");
        assert!(!c.depth && !c.scan);
        assert_eq!(c.model("camera"), Some(0));
        assert_eq!(c.list_key("camera"), "colour_camera");
        // It cannot serve as the scanner.
        assert_eq!(c.scan("camera"), None);
        // Another model keeps it a colour camera.
        let change = edited(cfg.cameras(), "camera", 0, Edit::Model(1));
        let cfg = RobotConfig::parse(&after(&text, &change)?)?;
        let c = &cfg.cameras()[0];
        assert!(!c.depth);
        assert_eq!((c.fov, c.size), (70.4, [192, 108]));
        assert_eq!(c.model("camera"), Some(1));
        // A depth camera stays one, and an arm carries webcams too.
        let realsense = new_part(&cfg, "camera", 1).expect("a camera");
        assert!(matches!(&realsense, Part::Camera(c) if c.depth));
        let arm = RobotConfig::parse(include_str!("../../../robots/arm6.toml"))?;
        assert!(can_add(&arm, "colour_camera"));
        Ok(())
    }

    #[test]
    fn a_fisheye_model_gives_a_fisheye_lens() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(AMR)?;
        let wide = (COLOUR_CAMERAS.iter()).position(|m| m.3 && m.1 > 200.0);
        let wide = wide.expect("a 220° fisheye");
        let fisheye = new_part(&cfg, "colour_camera", wide).expect("a fisheye");
        let text = after(AMR, &add_change(&cfg, fisheye))?;
        assert!(text.contains("fisheye = true"), "{text}");
        let cfg = RobotConfig::parse(&text)?;
        let c = &cfg.cameras()[0];
        assert!(c.fisheye && !c.depth);
        assert_eq!((c.fov, c.name.as_str()), (220.0, "fisheye"));
        assert_eq!(c.model("camera"), Some(wide));
        // A usual lens again, with a model that has one.
        let change = edited(cfg.cameras(), "camera", 0, Edit::Model(0));
        let cfg = RobotConfig::parse(&after(&text, &change)?)?;
        let c = &cfg.cameras()[0];
        assert!(!c.fisheye);
        assert_eq!(c.model("camera"), Some(0));
        Ok(())
    }

    #[test]
    fn a_forward_3d_lidar_keeps_its_width() -> anyhow::Result<()> {
        let blind = RobotConfig::remove(AMR, "type.mobile", "lidar")?;
        let cfg = RobotConfig::parse(&blind)?;
        let avia = (LIDARS_3D.iter()).position(|m| m.0.starts_with("Livox Avia"));
        let avia = avia.expect("a Livox Avia");
        let part = new_part(&cfg, "lidar_3d", avia).expect("a 3D lidar");
        let text = after(&blind, &add_change(&cfg, part))?;
        let cfg = RobotConfig::parse(&text)?;
        let l = &cfg.lidars_3d()[0];
        assert_eq!((l.fov, l.name.as_str()), (70.4, "livox"));
        assert_eq!(l.model("lidar_3d"), Some(avia));
        // The same lines and rays all the way around are no Avia.
        let round = Lidar3d {
            fov: 360.0,
            ..l.clone()
        };
        assert_eq!(round.model("lidar_3d"), None);
        Ok(())
    }

    #[test]
    fn a_renamed_sensor_keeps_its_name() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(TWO)?;
        let change = edited(cfg.cameras(), "camera", 1, Edit::Name("back_cam".into()));
        let cfg = RobotConfig::parse(&after(TWO, &change)?)?;
        let names: Vec<&str> = cfg.cameras().iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names, ["front", "back_cam"]);
        // The other one comes first now.
        let change = edited(cfg.cameras(), "camera", 1, Edit::First);
        let cfg = RobotConfig::parse(&after(TWO, &change)?)?;
        assert_eq!(cfg.cameras()[0].name, "back_cam");
        Ok(())
    }

    #[test]
    fn names_are_checked_as_the_robot_file_needs() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(TWO)?;
        let all = cfg.cameras();
        assert!(name_problem("rear", all, 0).is_some());
        assert!(name_problem("", all, 0).is_some());
        assert!(name_problem("my camera", all, 0).is_some());
        assert!(name_problem("rear", all, 1).is_none());
        assert!(name_problem("intel_1", all, 0).is_none());
        Ok(())
    }

    #[test]
    fn a_sensor_taken_off_comes_back_with_its_settings() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(TWO)?;
        let change = edited(cfg.lidars(), "lidar", 1, Edit::Remove);
        let Some(Part::Lidar(gone)) = change.gone.clone() else {
            panic!("the scanner is kept");
        };
        let text = after(TWO, &change)?;
        let cfg = RobotConfig::parse(&text)?;
        assert_eq!(cfg.lidars().len(), 1);
        let back = add_change(&cfg, Part::Lidar(gone));
        let cfg = RobotConfig::parse(&after(&text, &back)?)?;
        let back = &cfg.lidars()[1];
        assert_eq!(
            (back.name.as_str(), back.topic.as_str()),
            ("back", "scan_back")
        );
        Ok(())
    }

    #[test]
    fn the_last_one_taken_off_leaves_none_in_the_file() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(AMR)?;
        assert!(now_text(&cfg, "lidar").is_some());
        let change = edited(cfg.lidars(), "lidar", 0, Edit::Remove);
        assert!(change.value.is_none());
        let off = RobotConfig::parse(&after(AMR, &change)?)?;
        assert!(file_lidars(&off).is_empty());
        Ok(())
    }

    #[test]
    fn a_moved_camera_that_turns_stops_scanning() {
        let mut c = Camera::at([0.3, 0.0, 0.3], 10.0);
        c.scan = true;
        c.set_place([0.0, 0.2, 0.3, 90.0, 0.0]);
        assert!(!c.scan);
        assert_eq!((c.position, c.yaw), ([0.0, 0.2, 0.3], 90.0));
    }

    #[test]
    fn every_model_has_a_usable_name() {
        for key in [
            "camera",
            "colour_camera",
            "thermal",
            "lidar",
            "lidar_3d",
            "ranges",
        ] {
            let mut i = 0;
            while let Some(model) = model_name(key, i) {
                let short = short_name(model);
                assert_ne!(short, "sensor", "{model}");
                assert!(short.chars().all(|c| c.is_ascii_alphanumeric() || c == '_'));
                i += 1;
            }
            assert!(i > 1, "{key}");
        }
    }

    /// A sensor's model is found back from its numbers, so no two models of
    /// a kind may share them.
    #[test]
    fn every_model_is_told_apart() {
        for (i, a) in CAMERAS.iter().enumerate() {
            let first = (CAMERAS.iter()).position(|m| near(m.1, a.1) && m.2 == a.2);
            assert_eq!(first, Some(i), "{}", a.0);
        }
        for (i, a) in COLOUR_CAMERAS.iter().enumerate() {
            let same = |m: &ColourModel| m.3 == a.3 && m.2 == a.2;
            let first = (COLOUR_CAMERAS.iter()).position(|m| same(m) && near(m.1, a.1));
            assert_eq!(first, Some(i), "{}", a.0);
        }
        for (i, a) in THERMALS.iter().enumerate() {
            let first = (THERMALS.iter()).position(|m| near(m.1, a.1) && m.2 == a.2);
            assert_eq!(first, Some(i), "{}", a.0);
        }
        for (i, a) in SCANNERS.iter().enumerate() {
            let same = |m: &ScannerModel| m.2 == a.2 && near(m.1, a.1) && near(m.4, a.4);
            assert_eq!(SCANNERS.iter().position(same), Some(i), "{}", a.0);
        }
        for (i, a) in LIDARS_3D.iter().enumerate() {
            let same = |m: &Lidar3dModel| m.1 == a.1 && m.2 == a.2 && near(m.5, a.5);
            let first = LIDARS_3D.iter().position(|m| same(m) && near(m.6, a.6));
            assert_eq!(first, Some(i), "{}", a.0);
        }
    }

    #[test]
    fn range_sensors_keep_names_that_are_not_their_place() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(AMR)?;
        let sonar = new_part(&cfg, "ranges", 1).expect("a range sensor");
        let text = after(AMR, &add_change(&cfg, sonar))?;
        let cfg = RobotConfig::parse(&text)?;
        assert_eq!(cfg.ranges()[0].name, "sonar");
        assert_eq!(cfg.ranges()[0].kind, RangeKind::Ultrasonic);
        Ok(())
    }

    /// The robot's file after `change` to its table `table`.
    fn written(text: &str, table: &str, change: &Change) -> anyhow::Result<String> {
        let text = RobotConfig::remove(text, table, change.key)?;
        match &change.value {
            Some(value) => RobotConfig::change(&text, table, change.key, value),
            None => Ok(text),
        }
    }

    /// A depth camera goes straight onto a link of the arm that a walking
    /// robot carries, as a Gemini at the wrist of a D1 on a Go2.
    #[test]
    fn a_new_camera_goes_onto_a_carried_arm() -> anyhow::Result<()> {
        let text = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.31, 0.4]\nmass = 15.0\n\
                    max_speed = 1.5\nmax_accel = 1.0\nmax_turn = 1.5\n\
                    [type.legged.arm]\nurdf = \"arm6.urdf\"\ntool_link = \"tool0\"\n\
                    home = [0.0, 0.5, 1.4, 0.0, 1.2, 0.0]\nspeed = 0.5\n\
                    mount = [0.0, 0.0, 0.4]\n";
        let cfg = RobotConfig::parse(text)?;
        let model = CAMERAS.iter().position(|m| m.0.contains("335"));
        let part = new_part(&cfg, "camera", model.expect("a Gemini 335"));
        let part = put_on(part.expect("a camera"), Some("flange".into()));
        let text = written(text, "type.legged", &add_change(&cfg, part))?;
        let cfg = RobotConfig::parse(&text)?;
        let c = &cfg.cameras()[0];
        assert_eq!(c.on.as_deref(), Some("flange"));
        assert_eq!(c.model("camera"), model);
        assert!(c.depth && !c.scan);
        Ok(())
    }

    #[test]
    fn a_sensor_on_the_arm_is_written_with_its_link() -> anyhow::Result<()> {
        let text = include_str!("../../../robots/arm6.toml");
        let cfg = RobotConfig::parse(text)?;
        let camera = new_part(&cfg, "camera", 0).expect("a camera");
        let text = written(text, "type.arm", &add_change(&cfg, camera))?;
        let cfg = RobotConfig::parse(&text)?;
        // In the hand: it looks along the tool.
        let place = on_link(Some(TOOL), true);
        let on = Edit::On(Some(TOOL.into()), place);
        let text = written(&text, "type.arm", &edited(cfg.cameras(), "camera", 0, on))?;
        assert!(text.contains("on = \"tool\""), "{text}");
        let cfg = RobotConfig::parse(&text)?;
        let c = &cfg.cameras()[0];
        assert_eq!((c.on.as_deref(), c.place()), (Some("tool"), place));
        assert!(!c.scan);
        // Back on the robot, it is on no link.
        let off = Edit::On(None, on_body("camera", None, true));
        let back = edited(cfg.cameras(), "camera", 0, off);
        let cfg = RobotConfig::parse(&written(&text, "type.arm", &back)?)?;
        assert_eq!(cfg.cameras()[0].on, None);
        Ok(())
    }

    #[test]
    fn range_sensors_on_the_arm_keep_their_link() {
        let mut r = RangeSensor {
            kind: RangeKind::Infrared,
            position: [0.0, 0.0, 0.05],
            yaw: 0.0,
            tilt: 0.0,
            fov: None,
            min_range: None,
            range: None,
            name: "range1".into(),
            connected: true,
            on: None,
        };
        r.set_on(Some("flange".into()));
        let text = ranges_text(&[r]);
        assert!(text.ends_with(", on = \"flange\" }]"), "{text}");
    }

    #[test]
    fn an_arm_carries_only_cameras() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(include_str!("../../../robots/arm6.toml"))?;
        assert!(can_add(&cfg, "camera"));
        assert!(!can_add(&cfg, "lidar") && !can_add(&cfg, "imu"));
        assert!(new_part(&cfg, "lidar", 0).is_none());
        assert!(matches!(new_part(&cfg, "camera", 0), Some(Part::Camera(_))));
        Ok(())
    }
}
