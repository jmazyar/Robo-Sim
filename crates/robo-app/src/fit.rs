//! The window that fits sensors to the robot: which it has, where they sit,
//! and where a real robot sends what they measure. It writes the robot's file,
//! so nobody has to edit it by hand.

use crate::files::write_atomic;
use crate::properties::{only, told_apart};
use crate::session::Session;
use crate::{Options, restart};
use bevy::prelude::*;
use bevy_egui::egui;
use egui::RichText;
use robo_msgs::{Camera, RangeKind, RangeSensor, RobotConfig, RobotKind};

/// A sensor that a robot can have, by its key in the robot's file.
struct Kind {
    key: &'static str,
    name: &'static str,
    about: &'static str,
    /// Its message and usual topics in ROS 2, and how it comes elsewhere.
    ros: &'static str,
    other: &'static str,
}

const KINDS: [Kind; 6] = [
    Kind {
        key: "lidar",
        name: "Laser scanner (2D lidar)",
        about: "Sees walls and obstacles all around, at one height. The robot avoids obstacles and draws maps with it.",
        ros: "sensor_msgs/LaserScan, usually on /scan.",
        other: "MAVLink drones: OBSTACLE_DISTANCE. Unitree's L1 lidar sends 3D points: see 3D lidar.",
    },
    Kind {
        key: "camera",
        name: "Camera with depth (RGB-D or stereo)",
        about: "Sees colours and how far everything is. Python programs find things with it, and its depth can serve as the laser scanner.",
        ros: "sensor_msgs/Image: /camera/camera/color/image_raw and /camera/camera/depth/image_rect_raw (RealSense), /zed/zed_node/depth/depth_registered (ZED), /oak/stereo/image_raw (OAK-D).",
        other: "Unitree: the front camera through the SDK's VideoClient. MAVLink drones: a video stream.",
    },
    Kind {
        key: "lidar_3d",
        name: "3D lidar",
        about: "Measures the place in 3D, with laser lines above each other.",
        ros: "sensor_msgs/PointCloud2: /velodyne_points, /ouster/points, /livox/lidar, /utlidar/cloud (Unitree Go2).",
        other: "Unitree SDK: rt/utlidar/cloud.",
    },
    Kind {
        key: "imu",
        name: "IMU",
        about: "Feels turns and accelerations. The robot then takes its turns from the gyro, not its wheels or feet.",
        ros: "sensor_msgs/Imu, usually on /imu or /imu/data.",
        other: "MAVLink: HIGHRES_IMU and ATTITUDE. Unitree SDK: imu_state in rt/lowstate.",
    },
    Kind {
        key: "bumper",
        name: "Bumper",
        about: "Finds obstacles by touching them, for robots without a scanner.",
        ros: "No common message. iRobot Create 3: irobot_create_msgs/HazardDetectionVector on /hazard_detection.",
        other: "Usually a switch on the robot's own board.",
    },
    Kind {
        key: "thermal",
        name: "Thermal camera",
        about: "Feels warmth: people stand out, also in the dark. Glass stops it.",
        ros: "sensor_msgs/Image: /thermal/image_raw, /flir_boson/image_raw (FLIR Boson), /lepton/image_raw (FLIR Lepton).",
        other: "MAVLink drones: a thermal video stream, as on DJI and Skydio drones.",
    },
];

const TICK: &str =
    "Tick what the robot has. The app writes it into the robot's file and starts again.";
const REAL: &str = "On a real robot, choose where each comes from in Robot > Run on the real \
                    robot…, on the Check page.";
const SCAN: &str = "Its row that looks level serves as a laser scan as wide as it sees, as \
                    depthimage_to_laserscan makes one in ROS. On a real robot, the app makes \
                    the scans of its depth pictures itself.";
const SEVERAL: &str = "It has several of these: edit the robot's file to change them.";
const RANGES: &str = "Each measures one distance, to the nearest thing in a narrow cone. The \
                      robot brakes for what they find. Sound comes back from glass and dark \
                      things; infrared light does not.";
const RANGES_ROS: &str = "ROS 2: sensor_msgs/Range, such as /range/front or /sonar/front. \
                          iRobot Create 3: /ir_intensity. MAVLink drones: DISTANCE_SENSOR.";

/// Which way a range sensor looks, in degrees, and what that is called.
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

const MODELS: &str = "Measures from the makers' data sheets. Simulated cameras make smaller \
                      pictures than real ones, to stay light.";

/// Laser scanners: how wide they see in degrees, rays, nearest and farthest
/// in metres, and noise.
const SCANNERS: [(&str, f64, usize, f64, f64, f64); 7] = [
    ("Slamtec RPLIDAR A1", 360.0, 360, 0.15, 12.0, 0.01),
    ("Slamtec RPLIDAR A2M8", 360.0, 400, 0.15, 12.0, 0.01),
    ("Slamtec RPLIDAR S2", 360.0, 3200, 0.05, 30.0, 0.03),
    ("LDS-01 (TurtleBot3)", 360.0, 360, 0.12, 3.5, 0.015),
    ("LDRobot LD19", 360.0, 450, 0.02, 12.0, 0.01),
    ("Hokuyo UST-10LX", 270.0, 1081, 0.06, 10.0, 0.02),
    ("SICK TiM571", 270.0, 811, 0.05, 25.0, 0.02),
];

type Lidar3d = (&'static str, usize, usize, [f64; 2], f64, f64);

/// 3D lidars: lines, rays on each, how far down and up in degrees, and
/// nearest and farthest in metres. Lines times rays is about how many points
/// one turn gives.
const LIDARS_3D: [Lidar3d; 6] = [
    ("Velodyne VLP-16", 16, 1800, [15.0, 15.0], 0.5, 100.0),
    ("Ouster OS1-32", 32, 1024, [22.5, 22.5], 0.5, 90.0),
    ("Ouster OS1-64", 64, 1024, [22.5, 22.5], 0.5, 90.0),
    ("Hesai PandarXT-32", 32, 1000, [16.0, 15.0], 0.05, 120.0),
    ("Livox Mid-360", 20, 1000, [7.0, 52.0], 0.1, 40.0),
    ("Unitree L1 (Go2)", 18, 120, [30.0, 60.0], 0.05, 30.0),
];

/// Depth cameras: how wide they see, pixels as simulated, and farthest.
const CAMERAS: [(&str, f64, [usize; 2], f64); 6] = [
    ("Intel RealSense D435", 87.0, [212, 120], 10.0),
    ("Intel RealSense D455", 87.0, [192, 108], 20.0),
    ("Stereolabs ZED 2i", 110.0, [192, 108], 20.0),
    ("Luxonis OAK-D Pro", 72.0, [160, 100], 12.0),
    ("Orbbec Astra", 60.0, [160, 120], 8.0),
    ("Azure Kinect", 75.0, [160, 144], 5.5),
];

/// Thermal cameras: how wide they see, and pixels.
const THERMALS: [(&str, f64, [usize; 2]); 4] = [
    ("FLIR Lepton 3.5", 57.0, [160, 120]),
    ("FLIR Boson 320", 50.0, [320, 256]),
    ("InfiRay P2 Pro", 56.0, [256, 192]),
    ("Seek Mosaic Core", 56.0, [320, 240]),
];

/// The inside of the Choose sensors window, which docks.
pub fn tab(InMut(ui): InMut<egui::Ui>, mut session: ResMut<Session>, options: Res<Options>) {
    contents(ui, &mut session, &options);
}

fn contents(ui: &mut egui::Ui, session: &mut Session, options: &Options) {
    let cfg = session.cfg.clone();
    let (Some(body), Some(table)) = (body(&cfg), table(&cfg)) else {
        ui.label("An arm has only a camera. Its place is in the robot's file.");
        return;
    };
    if session.is_real() {
        ui.label("Disconnect the real robot first: this changes the robot's file.");
        return;
    }
    ui.label(TICK);
    ui.add_space(4.0);
    let mut change: Option<(&str, Option<String>)> = None;
    for kind in &KINDS {
        if kind.key == "bumper" && !matches!(cfg.kind, RobotKind::Mobile(_)) {
            continue;
        }
        if several(&cfg, kind.key) {
            ui.label(RichText::new(kind.name).strong());
            ui.indent(kind.key, |ui| ui.weak(SEVERAL));
            ui.add_space(4.0);
            continue;
        }
        let had = has(&cfg, kind.key);
        let mut ticked = had;
        ui.checkbox(&mut ticked, RichText::new(kind.name).strong());
        if ticked != had {
            change = Some((kind.key, ticked.then(|| added(kind.key, body))));
        }
        ui.indent(kind.key, |ui| {
            ui.label(kind.about);
            ui.weak(format!("ROS 2: {}", kind.ros));
            ui.weak(format!("Elsewhere: {}", kind.other));
            if had && let Some(value) = model(ui, &cfg, kind.key) {
                change = Some((kind.key, Some(value)));
            }
            if kind.key == "camera"
                && !has(&cfg, "lidar")
                && let Some(camera) = only(cfg.cameras())
            {
                let mut camera = camera.clone();
                let scan = ui.checkbox(&mut camera.scan, "Use its depth as the laser scanner");
                if scan.on_hover_text(SCAN).changed() {
                    change = Some(("camera", Some(camera_text(&camera, "camera"))));
                }
            }
        });
        ui.add_space(4.0);
    }
    ui.separator();
    ui.label(RichText::new("Range sensors: infrared, ultrasonic, time-of-flight").strong());
    ui.label(RANGES);
    ui.weak(RANGES_ROS);
    let mut ranges = cfg.ranges().to_vec();
    let (mut edited, mut gone) = (false, None);
    for (i, r) in ranges.iter_mut().enumerate() {
        ui.horizontal(|ui| {
            ui.label(kind_names(r.kind).1);
            let now = (DIRECTIONS.iter())
                .find(|d| (d.0 - r.yaw).abs() < 1.0)
                .map_or("Other", |d| d.1);
            egui::ComboBox::from_id_salt(("range", i))
                .selected_text(now)
                .show_ui(ui, |ui| {
                    for (yaw, name) in DIRECTIONS {
                        if ui.selectable_label(now == name, name).clicked() {
                            r.yaw = yaw;
                            r.position = place(body, yaw);
                            edited = true;
                        }
                    }
                })
                .response
                .on_hover_text("Which way it points on the robot");
            if ui.small_button("Remove").clicked() {
                gone = Some(i);
            }
        });
    }
    if let Some(i) = gone {
        ranges.remove(i);
        edited = true;
    }
    ui.horizontal(|ui| {
        ui.label("Add");
        for kind in RangeKind::ALL {
            if ui.button(kind_names(kind).1).clicked() {
                ranges.push(RangeSensor {
                    kind,
                    position: place(body, 0.0),
                    yaw: 0.0,
                    tilt: 0.0,
                    fov: None,
                    min_range: None,
                    range: None,
                    // Its file names it, by its place in the list.
                    name: String::new(),
                    connected: true,
                });
                edited = true;
            }
        }
    });
    if edited {
        let value = (!ranges.is_empty()).then(|| ranges_text(&ranges));
        change = Some(("ranges", value));
    }
    ui.add_space(6.0);
    ui.weak(REAL);
    if let Some((key, value)) = change {
        match write(options, table, key, value.as_deref()) {
            Ok(()) => restart(session, options),
            Err(e) => session.error = Some(format!("The robot's file was not changed: {e:#}")),
        }
    }
}

/// The robot's table in its file.
fn table(cfg: &RobotConfig) -> Option<&'static str> {
    match cfg.kind {
        RobotKind::Mobile(_) => Some("type.mobile"),
        RobotKind::Legged(_) => Some("type.legged"),
        RobotKind::Drone(_) => Some("type.drone"),
        RobotKind::Arm(_) => None,
    }
}

/// How far the robot's front is from its centre, how high its top is, and
/// half its width, in metres, as positions in its file count them.
fn body(cfg: &RobotConfig) -> Option<[f64; 3]> {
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

/// Whether the robot's file has this sensor. A scanner that its camera
/// makes does not count as a laser scanner.
fn has(cfg: &RobotConfig, key: &str) -> bool {
    match key {
        "lidar" => match (cfg.lidars(), cfg.cameras().iter().find(|c| c.scan)) {
            ([l], Some(camera)) => l.position != camera.position,
            (all, _) => !all.is_empty(),
        },
        "camera" => !cfg.cameras().is_empty(),
        "lidar_3d" => !cfg.lidars_3d().is_empty(),
        "imu" => cfg.imu().is_some(),
        "bumper" => matches!(&cfg.kind, RobotKind::Mobile(m) if m.bumper),
        "thermal" => !cfg.thermals().is_empty(),
        _ => false,
    }
}

/// Whether the robot's file has several sensors of this kind, which only
/// the file changes.
fn several(cfg: &RobotConfig, key: &str) -> bool {
    let count = match key {
        "lidar" => cfg.lidars().len(),
        "camera" => cfg.cameras().len(),
        "lidar_3d" => cfg.lidars_3d().len(),
        "thermal" => cfg.thermals().len(),
        _ => 0,
    };
    count > 1
}

/// A usual sensor of this kind, in the robot's file.
fn added(key: &str, [front, top, _]: [f64; 3]) -> String {
    let high = |more: f64| ((top + more) * 100.0).round() / 100.0;
    let (h, scanner, above) = (high(0.0), high(0.08), high(0.1));
    match key {
        "lidar" => format!(
            "{{ position = [0.0, 0.0, {scanner:?}], rays = 360, min_range = 0.12, range = 12.0, noise = 0.01 }}"
        ),
        "camera" => format!("{{ position = [{front:.2}, 0.0, {h:?}], tilt = 10.0 }}"),
        "lidar_3d" => format!("{{ position = [0.0, 0.0, {above:?}] }}"),
        "imu" => "{}".to_owned(),
        "bumper" => "true".to_owned(),
        _ => format!("{{ position = [{front:.2}, 0.0, {h:?}], fov = 56.0 }}"),
    }
}

/// Where a range sensor that looks `yaw` degrees sits: on the robot's edge,
/// a little below its top.
fn place([front, top, half]: [f64; 3], yaw: f64) -> [f64; 3] {
    let a = yaw.to_radians();
    let round = |v: f64| (v * 100.0).round() / 100.0;
    [
        round(front * a.cos()),
        round(half * a.sin()),
        round(0.6 * top),
    ]
}

/// The name of a range sensor's kind in the robot's file, and for people.
fn kind_names(kind: RangeKind) -> (&'static str, &'static str) {
    match kind {
        RangeKind::Infrared => ("infrared", "Infrared"),
        RangeKind::Ultrasonic => ("ultrasonic", "Ultrasonic (sonar)"),
        RangeKind::TimeOfFlight => ("time_of_flight", "Time-of-flight"),
    }
}

/// Real sensors of this kind to choose from. Returns the robot file's new
/// value when one is chosen. The one in the file now is found by its
/// measures; where it sits stays.
fn model(ui: &mut egui::Ui, cfg: &RobotConfig, key: &str) -> Option<String> {
    let near = |a: f64, b: f64| (a - b).abs() < 0.01;
    let (names, now): (Vec<&str>, Option<usize>) = match key {
        "lidar" => {
            let l = only(cfg.lidars())?;
            let now = (SCANNERS.iter())
                .position(|m| m.2 == l.rays && near(m.1, l.fov) && near(m.4, l.range));
            (SCANNERS.iter().map(|m| m.0).collect(), now)
        }
        "lidar_3d" => {
            let l = only(cfg.lidars_3d())?;
            let now = (LIDARS_3D.iter())
                .position(|m| m.1 == l.channels && m.2 == l.rays && near(m.5, l.range));
            (LIDARS_3D.iter().map(|m| m.0).collect(), now)
        }
        "camera" => {
            let c = only(cfg.cameras())?;
            let now = (CAMERAS.iter()).position(|m| near(m.1, c.fov) && m.2 == c.size);
            (CAMERAS.iter().map(|m| m.0).collect(), now)
        }
        "thermal" => {
            let c = only(cfg.thermals())?;
            let now = (THERMALS.iter()).position(|m| near(m.1, c.fov) && m.2 == c.size);
            (THERMALS.iter().map(|m| m.0).collect(), now)
        }
        _ => return None,
    };
    let mut chosen = None;
    ui.horizontal(|ui| {
        ui.label("Like");
        let shown = now.map_or("its own measures", |i| names[i]);
        egui::ComboBox::from_id_salt(("model", key))
            .width(220.0)
            .selected_text(shown)
            .show_ui(ui, |ui| {
                for (i, name) in names.iter().enumerate() {
                    let item = ui.selectable_label(now == Some(i), *name);
                    if item.clicked() && now != Some(i) {
                        chosen = Some(i);
                    }
                }
            })
            .response
            .on_hover_text(MODELS);
    });
    let i = chosen?;
    let text = match key {
        "lidar" => {
            let l = only(cfg.lidars())?;
            let (_, fov, rays, nearest, range, noise) = SCANNERS[i];
            let [x, y, z] = l.position;
            let mut parts = vec![
                format!("position = [{x:?}, {y:?}, {z:?}]"),
                format!("rays = {rays}, min_range = {nearest:?}, range = {range:?}"),
                format!(
                    "noise = {noise:?}, fov = {fov:?}, spinning = {}",
                    l.spinning
                ),
            ];
            parts.extend(told_apart(l, "lidar"));
            format!("{{ {} }}", parts.join(", "))
        }
        "lidar_3d" => {
            let l = only(cfg.lidars_3d())?;
            let (_, channels, rays, [down, up], nearest, range) = LIDARS_3D[i];
            let [x, y, z] = l.position;
            let mut parts = vec![
                format!("position = [{x:?}, {y:?}, {z:?}]"),
                format!("channels = {channels}, rays = {rays}, spread = [{down:?}, {up:?}]"),
                format!("min_range = {nearest:?}, range = {range:?}"),
            ];
            parts.extend(told_apart(l, "lidar_3d"));
            format!("{{ {} }}", parts.join(", "))
        }
        "camera" => {
            let mut c = only(cfg.cameras())?.clone();
            (_, c.fov, c.size, c.range) = CAMERAS[i];
            camera_text(&c, "camera")
        }
        _ => {
            let mut c = only(cfg.thermals())?.clone();
            (_, c.fov, c.size) = THERMALS[i];
            c.range = 30.0;
            camera_text(&c, "thermal")
        }
    };
    Some(text)
}

/// `usual`: the name of one alone of its kind.
fn camera_text(c: &Camera, usual: &str) -> String {
    let ([x, y, z], [w, h]) = (c.position, c.size);
    let (tilt, fov, range, scan) = (c.tilt, c.fov, c.range, c.scan);
    let mut parts = vec![
        format!("position = [{x:?}, {y:?}, {z:?}], tilt = {tilt:?}, fov = {fov:?}"),
        format!("size = [{w}, {h}], range = {range:?}, scan = {scan}"),
    ];
    if c.yaw != 0.0 {
        parts.push(format!("yaw = {:?}", c.yaw));
    }
    parts.extend(told_apart(c, usual));
    format!("{{ {} }}", parts.join(", "))
}

fn ranges_text(all: &[RangeSensor]) -> String {
    let one = |r: &RangeSensor| {
        let [x, y, z] = r.position;
        let kind = kind_names(r.kind).0;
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
        // A name such as range2 is the one its place gives it.
        let by_place = (r.name.strip_prefix("range"))
            .is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()));
        if !r.name.is_empty() && !by_place {
            text += &format!(", name = {:?}", r.name);
        }
        if !r.connected {
            text += ", connected = false";
        }
        text + " }"
    };
    let all: Vec<String> = all.iter().map(one).collect();
    format!("[{}]", all.join(", "))
}

/// Puts `key = value` into the robot's file, or takes it out without a value.
fn write(options: &Options, table: &str, key: &str, value: Option<&str>) -> anyhow::Result<()> {
    let text = std::fs::read_to_string(&options.robot)?;
    let text = RobotConfig::remove(&text, table, key)?;
    let text = match value {
        Some(value) => RobotConfig::change(&text, table, key, value)?,
        None => text,
    };
    write_atomic(&options.robot, text)?;
    Ok(())
}
