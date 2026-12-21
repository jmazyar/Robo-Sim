//! The window that fits sensors to the robot: which it has, where they sit,
//! and where a real robot sends what they measure. It writes the robot's file,
//! so nobody has to edit it by hand.

use crate::panel::{MENU_HEIGHT, PANEL_WIDTH};
use crate::session::Session;
use crate::{Options, Show, restart};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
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
const SCAN: &str = "Its middle row serves as a laser scan as wide as it sees, as \
                    depthimage_to_laserscan makes one in ROS. On a real robot, run \
                    depthimage_to_laserscan there and choose its topic as the scan.";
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

pub fn window(
    mut contexts: EguiContexts,
    mut session: ResMut<Session>,
    options: Res<Options>,
    mut show: ResMut<Show>,
) -> Result {
    if !show.fit {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let mut open = true;
    egui::Window::new("Choose sensors")
        .open(&mut open)
        .default_pos([PANEL_WIDTH + 40.0, MENU_HEIGHT + 40.0])
        .default_width(520.0)
        .show(ctx, |ui| {
            egui::ScrollArea::vertical()
                .max_height(560.0)
                .show(ui, |ui| contents(ui, &mut session, &options));
        });
    show.fit = open;
    Ok(())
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
            if kind.key == "camera" && had && !has(&cfg, "lidar") {
                let (mut camera, _) = cfg.camera();
                let scan = ui.checkbox(&mut camera.scan, "Use its depth as the laser scanner");
                if scan.on_hover_text(SCAN).changed() {
                    change = Some(("camera", Some(camera_text(&camera))));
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
                });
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
    let (camera, own_camera) = cfg.camera();
    match key {
        "lidar" => cfg.lidar().is_some_and(|l| {
            let made = own_camera && camera.scan && l.position == camera.position;
            !made
        }),
        "camera" => own_camera,
        "lidar_3d" => cfg.lidar_3d().is_some_and(|(_, own)| own),
        "imu" => cfg.imu().is_some(),
        "bumper" => matches!(&cfg.kind, RobotKind::Mobile(m) if m.bumper),
        "thermal" => cfg.thermal().is_some(),
        _ => false,
    }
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
    [round(front * a.cos()), round(half * a.sin()), round(0.6 * top)]
}

/// The name of a range sensor's kind in the robot's file, and for people.
fn kind_names(kind: RangeKind) -> (&'static str, &'static str) {
    match kind {
        RangeKind::Infrared => ("infrared", "Infrared"),
        RangeKind::Ultrasonic => ("ultrasonic", "Ultrasonic (sonar)"),
        RangeKind::TimeOfFlight => ("time_of_flight", "Time-of-flight"),
    }
}

fn camera_text(c: &Camera) -> String {
    let ([x, y, z], [w, h]) = (c.position, c.size);
    let (tilt, fov, range, scan) = (c.tilt, c.fov, c.range, c.scan);
    format!(
        "{{ position = [{x:?}, {y:?}, {z:?}], tilt = {tilt:?}, fov = {fov:?}, size = [{w}, {h}], range = {range:?}, scan = {scan} }}"
    )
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
    std::fs::write(&options.robot, text)?;
    Ok(())
}
