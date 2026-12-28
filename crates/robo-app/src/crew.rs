//! Several robots in one scene: the list that chooses which robot the panel,
//! the drive pad and the windows act on, Scene > Add a robot here…, and the
//! names and paths of the robots in the 3D view.

use crate::editor::Editor;
use crate::session::{ONLY_SIMULATED, Session};
use crate::view::{over_view, to_bevy};
use crate::{Options, Show};
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy_egui::input::EguiWantsInput;
use bevy_egui::{EguiContexts, EguiPrimaryContextPass, egui};
use robo_msgs::RobotConfig;
use robo_sim::MOST_ROBOTS;
use robo_sim::scene::{MAIN, Scene, SceneRobot};
use std::f32::consts::FRAC_PI_2;
use std::path::Path;

pub struct CrewPlugin;

impl Plugin for CrewPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(
            Update,
            (
                // The click that places a robot is not also a goal.
                click_to_add.before(crate::view::click_goal),
                close_first_only,
                draw_crew,
            ),
        )
        .add_systems(EguiPrimaryContextPass, name_crew);
    }
}

/// Why a window that changes the robot's file does nothing now.
pub const FIRST_ONLY: &str = "This changes the first robot's file. Choose 'main' in the Robot \
                              list at the top of the panel first.";

/// Said where robots are added.
pub const SLOWER: &str = "More robots make it slower.";

/// What Scene > Add a robot here… does.
pub const ADD_ROBOT: &str = "Another robot in this scene, with a brain of its own: choose one, \
                             then click in the view where it is to stand. It is saved in the \
                             scene. Simulation only.";

/// What the Robot list does.
const CHOOSE: &str = "The robot that the panel, the drive pad and the windows act on. The \
                      others go on with what they were told.";

/// How high above a robot's feet its name is, in metres.
const NAME_ABOVE: f32 = 1.0;

/// The ring around each robot that is not chosen, in metres.
const RING: f32 = 0.45;

/// Each robot's colour, for its name, its ring and its way, by its number.
const COLORS: [[u8; 3]; MOST_ROBOTS] = [
    [120, 240, 160],
    [255, 170, 60],
    [110, 180, 255],
    [240, 110, 200],
    [250, 230, 90],
    [160, 130, 255],
    [90, 230, 230],
    [255, 120, 120],
];

/// "Robot: main", a list to choose the robot that the panel, the drive pad
/// and the windows act on. Nothing while there is only one robot.
pub fn chooser(ui: &mut egui::Ui, session: &mut Session, id: &str) {
    if session.names.len() < 2 {
        return;
    }
    let now = session.chosen();
    let mut pick = now;
    ui.horizontal(|ui| {
        ui.label("Robot:").on_hover_text(CHOOSE);
        egui::ComboBox::from_id_salt(id)
            .selected_text(session.names[now].as_str())
            .show_ui(ui, |ui| {
                for (i, name) in session.names.iter().enumerate() {
                    ui.selectable_value(&mut pick, i, name.as_str());
                }
            });
    });
    if pick != now {
        session.choose(pick);
    }
}

/// Why Scene > Add a robot here… cannot be used now, if it cannot.
pub fn cannot_add(session: &Session, options: &Options, editing: bool) -> Option<&'static str> {
    let why = if session.is_real() {
        ONLY_SIMULATED
    } else if editing {
        "Close the scene editor first"
    } else if options.edited.is_some() {
        "Save or discard the scene's changes in the scene editor first"
    } else if options.replay.is_some() {
        "Not while a run of a test suite is shown"
    } else if session.names.len() >= MOST_ROBOTS {
        "The scene has as many robots as it can take"
    } else {
        return None;
    };
    Some(why)
}

/// While a robot is to be added, a click on the floor in the view puts it
/// there, and saves it in the scene. Esc stops. The view does not see the
/// click.
fn click_to_add(
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    editor: Res<Editor>,
    camera: Single<(&Camera, &GlobalTransform), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
    mut buttons: ResMut<ButtonInput<MouseButton>>,
    (keys, egui): (Res<ButtonInput<KeyCode>>, Res<EguiWantsInput>),
) {
    if options.add_robot.is_none() {
        return;
    }
    let why_not = cannot_add(&session, &options, editor.open);
    if keys.just_pressed(KeyCode::Escape) || why_not.is_some() {
        options.add_robot = None;
        return;
    }
    let (camera, at) = *camera;
    if !buttons.just_pressed(MouseButton::Left) || !over_view(camera, &window, &egui) {
        return;
    }
    buttons.clear_just_pressed(MouseButton::Left);
    let Some(file) = options.add_robot.take() else {
        return;
    };
    let Some(spot) = floor_under(camera, at, &window) else {
        return;
    };
    match add_here(&mut session, &options, &file, spot) {
        Ok(name) => {
            let text = format!("'{name}' was added, and saved in the scene.");
            session.notice = Some(text);
        }
        Err(e) => session.error = Some(format!("The robot was not added: {e:#}")),
    }
}

/// Where the mouse points on the floor, x and y, if it does.
fn floor_under(camera: &Camera, at: &GlobalTransform, window: &Window) -> Option<[f32; 2]> {
    let cursor = window.cursor_position()?;
    let ray = camera.viewport_to_world(at, cursor).ok()?;
    let flat = InfinitePlane3d::new(Vec3::Y);
    let hit = ray.plane_intersection_point(Vec3::ZERO, flat)?;
    let spot = to_bevy().inverse() * hit;
    Some([spot.x, spot.y])
}

/// Adds the robot of `file` to the simulation at `spot`, facing along x, and
/// saves it in the scene's file. Returns the name that it was given.
fn add_here(
    session: &mut Session,
    options: &Options,
    file: &Path,
    spot: [f32; 2],
) -> anyhow::Result<String> {
    let mut scene = Scene::load(&options.scene)?;
    let id = crate::library::id(file);
    let name = free_name(&scene, &id);
    let start = [spot[0], spot[1], 0.0];
    let other = SceneRobot {
        name: name.clone(),
        file: id,
        start,
    };
    scene.robots.push(other);
    scene.check()?;
    let cfg = RobotConfig::load(file)?;
    session.add_robot(&name, cfg, &scene, start)?;
    scene.save(&options.scene)?;
    Ok(name)
}

/// A name for another robot of `id`, such as "amr", or "amr 2" when that is
/// taken.
fn free_name(scene: &Scene, id: &str) -> String {
    let taken = |name: &str| name.eq_ignore_ascii_case(MAIN) || scene.robot(name).is_some();
    let mut name = id.to_owned();
    let mut n = 1;
    while taken(&name) {
        n += 1;
        name = format!("{id} {n}");
    }
    name
}

/// Choose sensors and Robot properties change the first robot's file, so
/// they close while another robot is chosen, and say why.
fn close_first_only(mut session: ResMut<Session>, mut show: ResMut<Show>) {
    if session.chosen() == 0 || !(show.fit || show.properties) {
        return;
    }
    (show.fit, show.properties) = (false, false);
    session.notice = Some(FIRST_ONLY.into());
}

/// A ring around each robot that is not chosen, and the way that it plans,
/// in its own colour. The chosen one has the view's own.
fn draw_crew(session: Res<Session>, show: Res<Show>, mut gizmos: Gizmos) {
    let flat = Quat::from_rotation_x(FRAC_PI_2);
    let floor = |p: &[f64; 3]| to_bevy() * Vec3::new(p[0] as f32, p[1] as f32, 0.02);
    for i in 0..session.names.len() {
        let Some((view, pose)) = session.other(i) else {
            continue;
        };
        let [r, g, b] = COLORS[i % COLORS.len()];
        let color = Color::srgb_u8(r, g, b);
        gizmos.circle(Isometry3d::new(floor(&pose.position), flat), RING, color);
        if show.path {
            gizmos.linestrip(view.path.iter().map(floor), color);
        }
    }
}

/// The name of each robot above it, while there is more than one.
fn name_crew(
    mut contexts: EguiContexts,
    session: Res<Session>,
    camera: Single<(&Camera, &GlobalTransform), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
) -> Result {
    if session.names.len() < 2 {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let (camera, at) = *camera;
    // While another tab hides the view, it draws nothing.
    if !camera.is_active {
        return Ok(());
    }
    let Some(shown) = camera.logical_viewport_rect() else {
        return Ok(());
    };
    // From the window's pixels to egui's points.
    let scale = window.scale_factor() / ctx.pixels_per_point();
    let painter = ctx.layer_painter(egui::LayerId::background());
    let font = egui::FontId::proportional(14.0);
    let bottom = egui::Align2::CENTER_BOTTOM;
    for (i, name) in session.names.iter().enumerate() {
        let pose = match session.other(i) {
            Some((_, pose)) => pose,
            None => session.truth().pose,
        };
        let [x, y, z] = pose.position.map(|v| v as f32);
        let spot = to_bevy() * Vec3::new(x, y, z + NAME_ABOVE);
        let Ok(spot) = camera.world_to_viewport(at, spot) else {
            continue;
        };
        if !shown.contains(spot) {
            continue;
        }
        let spot = egui::pos2(spot.x * scale, spot.y * scale);
        let [r, g, b] = COLORS[i % COLORS.len()];
        let color = egui::Color32::from_rgb(r, g, b);
        let below = spot + egui::vec2(1.0, 1.0);
        painter.text(below, bottom, name, font.clone(), egui::Color32::BLACK);
        painter.text(spot, bottom, name, font.clone(), color);
    }
    Ok(())
}
