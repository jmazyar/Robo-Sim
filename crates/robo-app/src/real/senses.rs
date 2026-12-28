//! What the robot senses: numbers, its topics, the laser seen from above, and
//! the camera.

use super::{RealWindow, check, step};
use crate::session::{RealRobot, Session};
use crate::theme::{green, orange, red};
use bevy_egui::egui;
use egui::{Color32, RichText};
use robo_msgs::LaserScan;

/// Why nothing arrived on a topic.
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

pub(super) fn readings(ui: &mut egui::Ui, session: &Session, this: &mut RealWindow) {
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
    // Angles in the chosen unit.
    let angle = |rad: f64| session.angles.text(rad.to_degrees());
    egui::Grid::new("readings").show(ui, |ui| {
        if let Some(odom) = &session.odom {
            let [x, y, _] = odom.pose.position;
            let heading = angle(odom.pose.yaw());
            ui.label("Position");
            ui.label(format!("x {x:.2} m, y {y:.2} m, facing {heading}"));
            ui.end_row();
            let [ahead, aside, _] = odom.twist.linear;
            let speed = ahead.hypot(aside);
            let turning = angle(odom.twist.angular[2]);
            ui.label("Speed");
            ui.label(format!("{speed:.2} m/s, turning {turning}/s"));
            ui.end_row();
        }
        if let Some(imu) = &session.imu {
            let turning = angle(imu.angular_velocity[2]);
            let [x, y, up] = imu.linear_acceleration;
            let level = x.hypot(y);
            ui.label("IMU");
            ui.label(format!(
                "turning {turning}/s, accelerating {level:.2} m/s², {up:.1} m/s² up"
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
                let a = session.angles;
                let decimals = a.decimals() + 1;
                for (name, angle) in &session.joints {
                    ui.label(name.as_str());
                    // Joints that slide are in metres.
                    if session.slides(name) {
                        ui.label(format!("{angle:.3} m"));
                    } else {
                        let shown = a.show(angle.to_degrees());
                        ui.label(format!("{shown:.decimals$}{}", a.unit()));
                    }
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
            crate::dock::bring_to_front(ui.ctx(), "Sensors");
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
fn camera(ui: &mut egui::Ui, session: &Session, window: &mut RealWindow) {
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
    let texture = window.camera.show(ui.ctx(), "camera", picture);
    let width = ui.available_width().max(160.0);
    let tall = picture.height as f32 / picture.width as f32;
    let size = egui::vec2(width, width * tall);
    ui.add(egui::Image::new(texture).fit_to_exact_size(size));
    let (w, h) = (picture.width, picture.height);
    ui.weak(format!("{w} x {h} pixels, from '{topic}'"));
}
