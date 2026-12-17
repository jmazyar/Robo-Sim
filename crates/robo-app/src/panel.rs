//! The control panel on the left.

use crate::editor::Editor;
use crate::graphs::Graphs;
use crate::library::{Library, Settings, id, label};
use crate::session::Session;
use crate::shop::Shop;
use crate::update::{self, Updater};
use crate::{Options, Show, restart};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::{Color32, RichText};
use robo_brain::State;
use robo_link::Address;
use robo_models::export::Format;
use robo_msgs::{Connection, RobotKind};
use robo_sim::Scene;
use std::path::{Path, PathBuf};

pub const PANEL_WIDTH: f32 = 310.0;

#[derive(Resource)]
pub struct Files(pub Library, pub Settings);

pub fn style(mut contexts: EguiContexts) -> Result {
    let ctx = contexts.ctx_mut()?;
    ctx.set_theme(egui::Theme::Dark);
    ctx.global_style_mut(|s| {
        s.spacing.item_spacing = egui::vec2(8.0, 7.0);
        s.spacing.button_padding = egui::vec2(10.0, 5.0);
        s.spacing.slider_width = 150.0;
    });
    Ok(())
}

#[allow(clippy::too_many_arguments)] // one for each thing the panel changes
pub fn panel(
    mut contexts: EguiContexts,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    mut show: ResMut<Show>,
    mut files: ResMut<Files>,
    mut updater: ResMut<Updater>,
    mut shop: ResMut<Shop>,
    mut editor: ResMut<Editor>,
    mut graphs: ResMut<Graphs>,
    mut exit: MessageWriter<AppExit>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let mut root = egui::Ui::new(
        ctx.clone(),
        "window".into(),
        egui::UiBuilder::new()
            .layer_id(egui::LayerId::background())
            .max_rect(ctx.viewport_rect()),
    );
    egui::Panel::left("panel")
        .exact_size(PANEL_WIDTH)
        .resizable(false)
        .show(&mut root, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.add_space(6.0);
                update_banner(ui, &mut updater, &files.0, &mut exit);
                what(ui, &mut session, &mut options, &mut files);
                ui.horizontal(|ui| {
                    let wide = egui::vec2((ui.available_width() - 16.0) / 3.0, 0.0);
                    let library = egui::Button::new("Get robots").min_size(wide);
                    let hint = "Download robots, or import robots and scenes";
                    if ui.add(library).on_hover_text(hint).clicked() {
                        shop.open = !shop.open;
                    }
                    let edit = egui::Button::new("Edit scene").min_size(wide);
                    let free = !session.is_real() && !editor.open;
                    if ui.add_enabled(free, edit).clicked() {
                        editor.start(&mut session, &mut options);
                    }
                    ui.add_enabled_ui(!shop.busy(), |ui| {
                        let button = egui::Button::new("Export").min_size(wide);
                        egui::containers::menu::MenuButton::from_button(button).ui(ui, |ui| {
                            for format in Format::ALL {
                                if ui.button(format.name()).clicked() {
                                    shop.export(&options, &files, format);
                                    ui.close();
                                }
                            }
                        });
                    })
                    .response
                    .on_hover_text("Open this robot and scene in another simulator");
                });
                ui.separator();
                controls(ui, &mut session, &options, editor.open);
                if !editor.open {
                    goal(ui, &mut session, &mut options);
                }
                ui.separator();
                status(ui, &session);
                ui.separator();
                ui.label(RichText::new("Show").strong());
                ui.horizontal(|ui| {
                    ui.checkbox(&mut show.laser, "Laser");
                    ui.checkbox(&mut show.map, "Map");
                    ui.checkbox(&mut show.path, "Path");
                });
                ui.horizontal(|ui| {
                    if ui.button("Zoom to robot").clicked() {
                        options.look = true;
                    }
                    ui.checkbox(&mut show.follow, "Follow").on_hover_text("F");
                    if ui.button("Graphs").clicked() {
                        graphs.open = !graphs.open;
                    }
                });
                if !session.is_real() {
                    faults(ui, &mut session, &mut options);
                }
                ui.separator();
                real_robot(ui, &mut session, &mut options, &mut files, editor.open);
                ui.separator();
                about(ui, &mut updater, &mut files);
            });
        });
    Ok(())
}

fn what(ui: &mut egui::Ui, session: &mut Session, options: &mut Options, files: &mut Files) {
    let (mut robot, mut scene) = (None, None);
    let choose = |ui: &mut egui::Ui, all: &[PathBuf], chosen: &Path| {
        let mut new = None;
        egui::ComboBox::from_id_salt(all.first())
            .width(200.0)
            .selected_text(label(chosen))
            .show_ui(ui, |ui| {
                for file in all {
                    if ui.selectable_label(file == chosen, label(file)).clicked() {
                        new = Some(file.clone());
                    }
                }
            });
        new
    };
    ui.add_enabled_ui(!session.is_real(), |ui| {
        egui::Grid::new("what").show(ui, |ui| {
            ui.label("Robot");
            robot = choose(ui, &files.0.robots, &options.robot);
            ui.end_row();
            let saved = options.edited.is_none();
            ui.add_enabled_ui(saved, |ui| ui.label("Scene"));
            let hint = "The scene has changes. Save or discard them in the scene editor.";
            ui.add_enabled_ui(saved, |ui| {
                scene = choose(ui, &files.0.scenes, &options.scene);
            })
            .response
            .on_disabled_hover_text(hint);
            ui.end_row();
        });
    });
    if let Some((suite, seed)) = &options.replay {
        ui.weak(format!("Run {seed} of '{}'", suite.name));
    }
    if let Some(robot) = robot {
        use_robot(robot, session, options, &files.0);
    }
    if let Some(scene) = scene {
        options.scene = scene;
        options.replay = None;
        restart(session, options);
    }
}

/// Simulates another robot, in a scene that suits it.
pub fn use_robot(robot: PathBuf, session: &mut Session, options: &mut Options, library: &Library) {
    let empty = Scene::load(library.folder().join("scenes/empty.toml"));
    let new = match empty.and_then(|scene| Session::simulate(&robot, &scene)) {
        Ok(new) => new,
        Err(e) => {
            session.error = Some(format!("{e:#}"));
            return;
        }
    };
    options.robot = robot;
    options.replay = None;
    let scene = match (new.arm, id(&options.scene).as_str()) {
        // Large arms have no room between the tables.
        (Some(arm), "warehouse" | "workcell" | "empty") if arm.reach > 1.7 => Some("empty"),
        (Some(_), "warehouse" | "empty") => Some("workcell"),
        (None, "workcell") => Some("warehouse"),
        _ => None,
    }
    .filter(|_| options.edited.is_none());
    let found = library
        .scenes
        .iter()
        .find(|s| scene.is_some_and(|name| id(s) == name));
    if let Some(scene) = found {
        options.scene = scene.clone();
    }
    if let Some(arm) = new.arm {
        options.tool = arm.tool;
    }
    restart(session, options);
}

fn controls(ui: &mut egui::Ui, session: &mut Session, options: &Options, editing: bool) {
    let stop = egui::Button::new(
        RichText::new("STOP")
            .strong()
            .size(18.0)
            .color(Color32::WHITE),
    )
    .fill(Color32::from_rgb(190, 40, 40))
    .min_size(egui::vec2(ui.available_width(), 38.0));
    if ui.add(stop).on_hover_text("Space").clicked() {
        session.stop();
    }
    if session.can_land() && ui.button("Land").clicked() {
        session.land();
    }
    if editing {
        ui.label("Close the scene editor to let the robot drive.");
    } else if !session.is_real() {
        ui.horizontal(|ui| {
            if ui
                .button(if session.paused { "Continue" } else { "Pause" })
                .clicked()
            {
                session.paused = !session.paused;
            }
            let step = egui::Button::new("Step");
            let hint = "0.05 seconds. Key: .";
            if ui
                .add_enabled(session.paused, step)
                .on_hover_text(hint)
                .clicked()
            {
                session.step();
            }
            if ui.button("Restart").on_hover_text("R").clicked() {
                restart(session, options);
            }
        });
        ui.horizontal(|ui| {
            ui.label("Speed");
            for pace in [0.5, 1.0, 2.0, 5.0] {
                ui.selectable_value(&mut session.pace, pace, format!("{pace}x"));
            }
        });
    }
    if let Some(error) = session.error.clone() {
        ui.colored_label(Color32::from_rgb(255, 120, 110), error);
        if ui.small_button("Dismiss").clicked() {
            session.error = None;
        }
    }
}

fn goal(ui: &mut egui::Ui, session: &mut Session, options: &mut Options) {
    if let Some(arm) = session.arm {
        ui.label(RichText::new("Move the tool to").strong());
        let [x, y, z] = &mut options.tool;
        ui.add(egui::Slider::new(x, -arm.reach..=arm.reach).text("x  m"));
        ui.add(egui::Slider::new(y, -arm.reach..=arm.reach).text("y  m"));
        ui.add(egui::Slider::new(z, 0.02..=arm.reach).text("z  m"));
        if ui.button("Go").clicked() {
            session.go(options.tool);
        }
    } else {
        ui.label("Click on the floor to send the robot there.")
            .on_hover_text("In the simulation, Shift+click adds another stop.");
        if matches!(session.cfg.kind, RobotKind::Drone(_)) {
            ui.add(egui::Slider::new(&mut options.height, 0.3..=5.0).text("height  m"));
        }
    }
}

fn status(ui: &mut egui::Ui, session: &Session) {
    let green = Color32::from_rgb(120, 220, 140);
    let orange = Color32::from_rgb(255, 180, 90);
    let (text, color) = match session.brain().state() {
        State::Idle => ("Ready", green),
        State::Moving => ("Moving", Color32::from_rgb(120, 180, 255)),
        State::Reached => ("Goal reached", green),
        State::Blocked => ("No way to the goal", orange),
        State::NoSensors => ("No sensor data", orange),
    };
    ui.label(RichText::new(text).strong().size(17.0).color(color));
    if let Some(reason) = session.brain().reason() {
        ui.colored_label(orange, reason);
    }
    if let Some(status) = session.robot_status() {
        ui.colored_label(orange, status);
    }
    egui::Grid::new("status")
        .num_columns(2)
        .spacing([24.0, 4.0])
        .show(ui, |ui| {
            let mut row = |name: &str, value: String| {
                ui.label(name);
                ui.add(egui::Label::new(egui::RichText::new(value).monospace()).truncate());
                ui.end_row();
            };
            row("Robot", session.cfg.name.clone());
            row("Scene", session.scene_name.clone());
            if let (Some(odom), Some(pose)) = (&session.odom, session.pose()) {
                let [x, y, z] = pose.position;
                let [vx, vy, vz] = odom.twist.linear;
                row("Position", format!("{x:6.2} {y:6.2} {z:5.2} m"));
                row("Heading", format!("{:6.1} deg", pose.yaw().to_degrees()));
                row(
                    "Speed",
                    format!("{:6.2} m/s", (vx * vx + vy * vy + vz * vz).sqrt()),
                );
            }
            for (name, angle) in session.joints.iter().take(8) {
                row(name, format!("{:7.1} deg", angle.to_degrees()));
            }
            if !session.is_real() {
                row("Time", format!("{:6.1} s", session.sim().time()));
            }
        });
}

/// Shows a share as percent.
fn percent(v: &mut f64, max: f64) -> egui::Slider<'_> {
    egui::Slider::from_get_set(0.0..=max, |new| {
        if let Some(new) = new {
            *v = new / 100.0;
        }
        *v * 100.0
    })
    .max_decimals(1)
}

/// Makes the simulated sensors as bad as real ones, or worse.
fn faults(ui: &mut egui::Ui, session: &mut Session, options: &mut Options) {
    egui::CollapsingHeader::new("Sensor errors").show(ui, |ui| {
        let before = options.faults;
        let f = &mut options.faults;
        ui.add(egui::Slider::new(&mut f.laser_noise, 0.0..=0.1).text("laser noise  m"));
        ui.add(percent(&mut f.lost_rays, 50.0).text("lost rays  %"));
        ui.add(percent(&mut f.lost_messages, 50.0).text("lost data  %"));
        ui.add(egui::Slider::new(&mut f.delay, 0.0..=0.4).text("delay  s"));
        ui.add(percent(&mut f.drift, 5.0).text("drift  %"))
            .on_hover_text("How wrong the wheels or feet measure the way");
        if ui.button("None").clicked() {
            *f = Default::default();
        }
        if *f != before {
            session.set_faults(*f);
        }
    });
}

fn real_robot(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
    editing: bool,
) {
    ui.label(RichText::new("Real robot").strong());
    if session.is_real() {
        match session.silence() {
            None => ui.label("Connected to the network. Waiting for the robot."),
            Some(s) if s > 0.5 => ui.colored_label(
                Color32::from_rgb(255, 120, 110),
                format!("Nothing heard for {s:.0} s"),
            ),
            Some(_) => ui.colored_label(Color32::from_rgb(120, 220, 140), "Receiving data"),
        };
        if ui.button("Disconnect").clicked() {
            restart(session, options);
        }
        return;
    }
    let connection = session.cfg.connection;
    ui.label(match connection {
        Connection::Ros2 => "By ROS 2, through the Zenoh bridge",
        Connection::Mavlink => "By MAVLink, for PX4",
        Connection::Ur => "Directly to the robot's controller",
        Connection::Unitree | Connection::UnitreeG1 | Connection::UnitreeH1 => {
            "By Unitree's messages, through the Zenoh bridge"
        }
        Connection::Json => "Through an adapter program",
    });
    let settings = &mut files.1;
    let address = settings.addresses.entry(id(&options.robot)).or_default();
    let zenoh = !matches!(
        connection,
        Connection::Mavlink | Connection::Ur | Connection::Json
    );
    let mut changed = false;
    egui::Grid::new("real").show(ui, |ui| {
        ui.label("Address");
        changed |= ui
            .add(egui::TextEdit::singleline(address).hint_text(connection.example()))
            .lost_focus();
        ui.end_row();
        if zenoh {
            ui.label("Namespace");
            changed |= ui
                .add(egui::TextEdit::singleline(&mut settings.namespace).hint_text("none"))
                .lost_focus();
            ui.end_row();
        }
        ui.label("Max. speed");
        ui.add(egui::Slider::new(&mut options.real_speed, 5..=100).suffix(" %"));
        ui.end_row();
    });
    let address = address.trim().to_owned();
    if changed {
        settings.addresses.retain(|_, a| !a.trim().is_empty());
        files.0.save_settings(&files.1);
    }
    ui.checkbox(
        &mut options.real_scene,
        format!("The real place looks like '{}'", session.scene_name),
    )
    .on_hover_text("The robot then keeps clear of the obstacles in this scene.");
    if session.cfg.lidar().is_none() {
        let text =
            "This robot has no laser scanner. It only avoids obstacles that are in the scene.";
        ui.colored_label(Color32::from_rgb(255, 180, 90), text);
    }
    ui.checkbox(
        &mut options.real_ok,
        "The area is clear and I can reach the emergency stop",
    );
    if ui
        .add_enabled(options.real_ok && !editing, egui::Button::new("Connect"))
        .clicked()
    {
        options.real_ok = false;
        let address = Address {
            connect: (!address.is_empty()).then_some(address),
            listen: None,
            namespace: files.1.namespace.clone(),
        };
        let scene = if options.real_scene {
            options.scene()
        } else {
            Scene::load(files.0.folder().join("scenes/empty.toml"))
        };
        let speed = options.real_speed as f64 / 100.0;
        match scene.and_then(|s| Session::connect(&options.robot, &s, &address, speed)) {
            Ok(new) => session.replace(new),
            Err(e) => session.error = Some(format!("{e:#}")),
        }
    }
}

fn update_banner(
    ui: &mut egui::Ui,
    updater: &mut Updater,
    library: &Library,
    exit: &mut MessageWriter<AppExit>,
) {
    if let Some(launch) = updater.poll() {
        match update::restart(launch) {
            Ok(()) => {
                exit.write(AppExit::Success);
            }
            Err(message) => updater.status = message,
        }
    }
    let Some(release) = updater.release.clone() else {
        return;
    };
    egui::Frame::group(ui.style())
        .fill(Color32::from_rgb(30, 60, 90))
        .show(ui, |ui| {
            ui.label(RichText::new(format!("Version {} is available", release.version)).strong());
            if updater.busy() {
                ui.label(&updater.status);
                ui.spinner();
            } else {
                ui.horizontal(|ui| {
                    if ui.button("Update").clicked() {
                        updater.install(library.update_dir());
                    }
                    if ui.button("What's new").clicked() {
                        update::open_page(&release.page);
                    }
                    if ui.button("Later").clicked() {
                        updater.release = None;
                    }
                });
            }
        });
}

fn about(ui: &mut egui::Ui, updater: &mut Updater, files: &mut Files) {
    ui.horizontal(|ui| {
        if ui
            .button("Open folder")
            .on_hover_text("Add your own robots and scenes here")
            .clicked()
        {
            update::open_page(&files.0.folder().to_string_lossy());
        }
        if ui.button("Reload files").clicked() {
            files.0.refresh();
        }
    });
    ui.label(if update::enabled() {
        format!("Version {}", env!("CARGO_PKG_VERSION"))
    } else {
        "Development build".into()
    });
    if update::enabled() {
        ui.horizontal(|ui| {
            if ui
                .checkbox(&mut files.1.check_for_updates, "Check for updates")
                .changed()
            {
                files.0.save_settings(&files.1);
            }
            if ui
                .add_enabled(!updater.busy(), egui::Button::new("Check now"))
                .clicked()
            {
                updater.check(false);
            }
        });
        if !updater.status.is_empty() {
            ui.label(&updater.status);
        }
    }
}
