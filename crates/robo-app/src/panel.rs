//! The control panel on the left.

use crate::editor::Editor;
use crate::graphs::Graphs;
use crate::library::{Library, Settings, id, label};
use crate::real::RealWindow;
use crate::session::Session;
use crate::shop::Shop;
use crate::update::{self, Updater};
use crate::{Options, Show, ViewMode, restart};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::{Color32, RichText};
use robo_brain::{GridMap, State};
use robo_models::export::Format;
use robo_msgs::RobotKind;
use robo_sim::Scene;
use robo_sim::suite::{Goal, Hand};
use std::path::{Path, PathBuf};

pub const PANEL_WIDTH: f32 = 310.0;

pub const GREEN: Color32 = Color32::from_rgb(120, 220, 140);
pub const ORANGE: Color32 = Color32::from_rgb(255, 180, 90);
pub const RED: Color32 = Color32::from_rgb(255, 120, 110);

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
    mut real: ResMut<RealWindow>,
    mut mode: ResMut<ViewMode>,
    mut exit: MessageWriter<AppExit>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    mode_bar(
        ctx,
        &mut mode,
        &mut session,
        &mut options,
        &mut editor,
        &mut show,
    );
    // Space stops the robot. It must not also press the button that has the
    // focus, which may be the one that starts it.
    let focused = ctx.memory(|m| m.focused());
    if focused.is_some_and(|id| egui::TextEdit::load_state(ctx, id).is_none()) {
        ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Space));
    }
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
                if *mode == ViewMode::Map {
                    map_tools(ui, &mut session, &mut options, &mut files, &mut mode);
                } else if !editor.open {
                    goal(ui, &mut session, &mut options, *mode);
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
                ui.add_enabled_ui(!editor.open, |ui| {
                    real_robot(ui, &mut session, &options, &mut real);
                });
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
        session.mission.clear();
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
    session.mission.clear();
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
        ui.colored_label(RED, error);
        if ui.small_button("Dismiss").clicked() {
            session.error = None;
        }
    }
    if let Some(notice) = session.notice.clone() {
        ui.colored_label(GREEN, notice);
        if ui.small_button("OK").clicked() {
            session.notice = None;
        }
    }
}

fn goal(ui: &mut egui::Ui, session: &mut Session, options: &mut Options, mode: ViewMode) {
    if !session.can_move() {
        return;
    }
    if let Some(arm) = session.arm {
        ui.label(RichText::new("Move the tool to").strong());
        let [x, y, z] = &mut options.tool;
        ui.add(egui::Slider::new(x, -arm.reach..=arm.reach).text("x  m"));
        ui.add(egui::Slider::new(y, -arm.reach..=arm.reach).text("y  m"));
        ui.add(egui::Slider::new(z, 0.02..=arm.reach).text("z  m"));
        ui.horizontal(|ui| {
            if ui.button("Go").clicked() {
                session.go(options.tool);
            }
            if ui
                .button("Then go")
                .on_hover_text("After what it does now, as the next step of the mission")
                .clicked()
            {
                session.go_later(options.tool);
            }
        });
        let gripper = matches!(&session.cfg.kind, RobotKind::Arm(a) if a.gripper.is_some());
        if gripper {
            ui.horizontal(|ui| {
                ui.label("Gripper");
                if ui.button("Close").clicked() {
                    session.then(Goal::Hand(Hand::Close));
                }
                if ui.button("Open").clicked() {
                    session.then(Goal::Hand(Hand::Open));
                }
            })
            .response
            .on_hover_text("It takes what is at the tool point. After what it does now.");
        }
        mission(ui, session);
    } else if mode == ViewMode::Look {
        ui.label(
            "Clicks do not move the robot now. Choose Drive above the view to send it somewhere.",
        )
        .on_hover_text("The arrow keys still drive it by hand.");
        mission(ui, session);
    } else {
        ui.label("Click on the floor to send the robot there.")
            .on_hover_text("Shift+click adds another stop. The arrow keys drive it by hand.");
        if matches!(session.cfg.kind, RobotKind::Drone(_)) {
            ui.add(egui::Slider::new(&mut options.height, 0.3..=5.0).text("height  m"));
        }
        mission(ui, session);
    }
}

/// What a click in the 3D view does, above the view.
fn mode_bar(
    ctx: &egui::Context,
    mode: &mut ViewMode,
    session: &mut Session,
    options: &mut Options,
    editor: &mut Editor,
    show: &mut Show,
) {
    // The editor also opens and closes by itself.
    if editor.open {
        *mode = ViewMode::Edit;
    } else if *mode == ViewMode::Edit {
        *mode = ViewMode::Drive;
    }
    let maps = !session.is_arm() && session.cfg.lidar().is_some();
    let modes = [
        (
            ViewMode::Look,
            "Look",
            "Clicks do not move the robot. Drag with the left button to turn the view, with Shift to move it.",
            true,
        ),
        (
            ViewMode::Drive,
            "Drive",
            "Click on the floor to send the robot there. Shift+click adds a stop.",
            true,
        ),
        (
            ViewMode::Map,
            "Map",
            "Drive it around to draw a map of the place, save the map, and make a scene from it.",
            maps,
        ),
        (
            ViewMode::Edit,
            "Edit scene",
            "Add, move and change the things in the scene.",
            !session.is_real(),
        ),
    ];
    egui::Area::new("modes".into())
        .fixed_pos(egui::pos2(PANEL_WIDTH + 12.0, 10.0))
        .show(ctx, |ui| {
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                ui.horizontal(|ui| {
                    for (this, name, hint, allowed) in modes {
                        let allowed = allowed && (!editor.open || this == ViewMode::Edit);
                        let button = egui::Button::selectable(*mode == this, name);
                        let response = ui.add_enabled(allowed, button).on_hover_text(hint);
                        let response = if editor.open && this != ViewMode::Edit {
                            response.on_disabled_hover_text("Close the scene editor first.")
                        } else if this == ViewMode::Map {
                            response.on_disabled_hover_text(
                                "Only robots with a laser scanner draw a map.",
                            )
                        } else {
                            response.on_disabled_hover_text("Disconnect the real robot first.")
                        };
                        if response.clicked() && *mode != this {
                            *mode = this;
                            match this {
                                ViewMode::Edit => editor.start(session, options),
                                ViewMode::Map => {
                                    show.map = true;
                                    show.laser = true;
                                }
                                ViewMode::Look | ViewMode::Drive => {}
                            }
                        }
                    }
                });
            });
        });
}

/// Saves the map, and makes a scene of it.
fn map_tools(
    ui: &mut egui::Ui,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
    mode: &mut ViewMode,
) {
    ui.label(RichText::new("Map").strong());
    ui.label("Drive the robot around with clicks or the arrow keys. The map grows from what its laser scanner sees.");
    let file = options.map_file();
    ui.horizontal_wrapped(|ui| {
        let drawn = !session.view.map.is_empty();
        let hint = "In the format of ROS, so that the real robot can start from it and find where it stands";
        if ui
            .add_enabled(drawn, egui::Button::new("Save map"))
            .on_hover_text(hint)
            .clicked()
        {
            session.save_map(file.clone());
        }
        let hint = "A new scene with the walls of the saved map, to practise in the real place";
        let can = drawn || file.exists();
        if ui
            .add_enabled(can, egui::Button::new("Make a scene from it"))
            .on_hover_text(hint)
            .clicked()
        {
            if !session.is_real() && drawn {
                session.save_map(file.clone());
            }
            let result = (|| {
                anyhow::ensure!(file.exists(), "save the map first");
                let map = GridMap::load(&file)?;
                let scene = options.scene()?;
                let name = format!("{} from its map", scene.name.trim_end_matches(" from its map"));
                scene_from_map(&map, &name, scene.start, session, options, files)
            })();
            match result {
                Ok(()) => *mode = ViewMode::Drive,
                Err(e) => session.error = Some(format!("No scene was made: {e:#}")),
            }
        }
        if !session.is_real() && ui.button("Start again").on_hover_text("R").clicked() {
            restart(session, options);
        }
    });
    if file.exists() {
        ui.weak(format!("Saved map: {}", file.display()));
    }
    ui.weak("A map from ROS, such as one from slam_toolbox, can be dropped on the window as its .yaml file.");
}

/// Saves a scene with the walls of `map` in the library, with its own copy of
/// the map, and simulates it.
pub fn scene_from_map(
    map: &GridMap,
    name: &str,
    start: [f32; 3],
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
) -> anyhow::Result<()> {
    let scene = Scene::from_map(map, name, start);
    anyhow::ensure!(!scene.boxes.is_empty(), "the map has no walls yet");
    let id = crate::editor::file_name(name);
    let file = files.0.folder().join("scenes").join(format!("{id}.toml"));
    crate::editor::save(&scene, &file)?;
    map.save(&options.maps.join(format!("{id}.yaml")))?;
    files.0.refresh();
    let walls = scene.boxes.len();
    if session.is_real() {
        session.notice = Some(format!(
            "The scene '{name}' was saved, with {walls} walls. Choose it after disconnecting."
        ));
        return Ok(());
    }
    options.scene = file;
    options.edited = None;
    options.replay = None;
    restart(session, options);
    session.notice = Some(format!(
        "This is the scene '{name}', made from the map, with {walls} walls."
    ));
    Ok(())
}

/// The steps it was told last, to do them again.
fn mission(ui: &mut egui::Ui, session: &mut Session) {
    if session.mission.len() < 2 {
        return;
    }
    let text: Vec<String> = (session.mission.iter())
        .map(|g| match g {
            Goal::At([x, y, z]) if session.is_arm() => format!("{x:.2} {y:.2} {z:.2}"),
            Goal::At([x, y, _]) => format!("{x:.1} {y:.1}"),
            Goal::Hand(Hand::Close) => "close".into(),
            Goal::Hand(Hand::Open) => "open".into(),
        })
        .collect();
    ui.horizontal_wrapped(|ui| {
        ui.label(format!("Mission: {} steps", text.len()))
            .on_hover_text(text.join(" → "));
        if ui.small_button("Run again").clicked() {
            session.run_mission();
        }
        if ui.small_button("Clear").clicked() {
            session.stop();
            session.mission.clear();
        }
    });
}

fn status(ui: &mut egui::Ui, session: &Session) {
    let (text, color) = match session.view.state {
        _ if !session.can_move() => ("Listening", Color32::from_rgb(120, 180, 255)),
        State::Idle => ("Ready", GREEN),
        State::Moving => ("Moving", Color32::from_rgb(120, 180, 255)),
        State::Reached => ("Goal reached", GREEN),
        State::Blocked => ("No way to the goal", ORANGE),
        State::NoSensors => ("No sensor data", ORANGE),
        State::Locating => ("Finding where it stands", Color32::from_rgb(120, 180, 255)),
    };
    ui.label(RichText::new(text).strong().size(17.0).color(color));
    if let Some(reason) = &session.view.reason {
        ui.colored_label(ORANGE, reason);
    } else if session.view.state == State::Blocked {
        ui.weak("Is the goal too close to something, or a gap too narrow for this robot?");
    }
    if let Some(status) = session.real_robot().and_then(|r| r.status.as_ref()) {
        ui.colored_label(ORANGE, status);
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

fn real_robot(ui: &mut egui::Ui, session: &mut Session, options: &Options, real: &mut RealWindow) {
    let Some(about) = session.real_robot() else {
        let text = RichText::new("Run on the real robot").strong();
        let button = egui::Button::new(text).min_size(egui::vec2(ui.available_width(), 30.0));
        let hint = "Step by step, or with a virtual robot to practise";
        if ui.add(button).on_hover_text(hint).clicked() {
            real.open = !real.open;
        }
        return;
    };
    ui.label(
        RichText::new(if session.is_practice() {
            "Virtual robot"
        } else {
            "Real robot"
        })
        .strong(),
    );
    match about.silence {
        None => ui.label("Connected to the network. Waiting for the robot."),
        Some(s) if s > 0.5 => ui.colored_label(RED, format!("Nothing heard for {s:.0} s")),
        Some(_) if about.driving => ui.colored_label(GREEN, "Receiving data. It may move."),
        Some(_) => ui.colored_label(GREEN, "Receiving data. It gets no commands yet."),
    };
    let mut end = false;
    ui.horizontal(|ui| {
        if ui.button("Show the steps").clicked() {
            real.open = true;
        }
        end = ui.button("Disconnect").clicked();
    });
    if end {
        restart(session, options);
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
