//! Several robots in one scene: the list that chooses which robot the panel,
//! the drive pad and the windows act on, Robots > Add a robot here, and the
//! names and paths of the robots in the 3D view.

use crate::editor::Editor;
use crate::panel::Files;
use crate::session::{ONLY_SIMULATED, Session, robot_file};
use crate::sources;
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
use std::path::{Path, PathBuf};

pub struct CrewPlugin;

impl Plugin for CrewPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(
            Update,
            (
                // The click that places a robot is not also a goal.
                click_to_add.before(crate::view::click_goal),
                draw_crew.run_if(crate::view::shown),
            ),
        )
        .add_systems(EguiPrimaryContextPass, name_crew);
    }
}

/// Said where robots are added.
pub const SLOWER: &str = "More robots make it slower.";

/// What Robots > Add a robot here does.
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
pub(crate) const COLORS: [[u8; 3]; MOST_ROBOTS] = [
    [120, 240, 160],
    [255, 170, 60],
    [110, 180, 255],
    [240, 110, 200],
    [250, 230, 90],
    [160, 130, 255],
    [90, 230, 230],
    [255, 120, 120],
    [180, 230, 90],
    [255, 140, 200],
    [140, 210, 255],
    [230, 190, 120],
    [200, 160, 255],
    [120, 255, 210],
    [255, 200, 80],
    [170, 170, 255],
    [255, 150, 100],
    [100, 220, 140],
    [230, 130, 255],
    [150, 240, 255],
    [255, 220, 160],
    [190, 255, 140],
    [255, 110, 160],
    [130, 190, 200],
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

/// Why Robots > Add a robot here cannot be used now, if it cannot.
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
/// there, and saves it in the scene. A click beside the floor waits for
/// another. Esc stops. The view does not see the click.
fn click_to_add(
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    editor: Res<Editor>,
    camera: Single<(&Camera, &GlobalTransform), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
    mut buttons: ResMut<ButtonInput<MouseButton>>,
    (keys, egui, mut files): (
        Res<ButtonInput<KeyCode>>,
        Res<EguiWantsInput>,
        ResMut<Files>,
    ),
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
    let on_floor = |spot: &[f32; 2]| session.sim().on_floor(*spot);
    let Some(spot) = floor_under(camera, at, &window).filter(on_floor) else {
        return;
    };
    let Some(file) = options.add_robot.take() else {
        return;
    };
    match add_here(&mut session, &options, &file, spot) {
        Ok(name) => {
            // Sources kept for a robot that had its name before are not its.
            let scene = crate::library::id(&options.scene);
            let files = &mut *files;
            if sources::forget_robot(&mut files.1.live_sources, &scene, &name) {
                files.0.save_settings(&files.1);
            }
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
    let taken = |name: &str| name.eq_ignore_ascii_case(MAIN) || scene.robot(name).is_some();
    let name = free_name(&id, taken);
    let start = [spot[0], spot[1], 0.0];
    let other = SceneRobot {
        name: name.clone(),
        file: id,
        start,
    };
    scene.robots.push(other);
    scene.check()?;
    let cfg = RobotConfig::load(file)?;
    // Saved first, so that a robot in the simulation is in the file too.
    scene.save(&options.scene)?;
    if let Err(e) = session.add_robot(&name, cfg, &scene, start) {
        // The file is as it was.
        scene.robots.pop();
        let _ = scene.save(&options.scene);
        return Err(e);
    }
    Ok(name)
}

/// A name for another robot of `id`, such as "amr", or "amr 2" when that is
/// `taken`.
pub(crate) fn free_name(id: &str, taken: impl Fn(&str) -> bool) -> String {
    let mut name = id.to_owned();
    let mut n = 1;
    while taken(&name) {
        n += 1;
        name = format!("{id} {n}");
    }
    name
}

/// The robot file of the chosen robot, to read: the first robot's own, or
/// the one in the robots folder that the scene names for another robot.
pub fn file_of(session: &Session, options: &Options) -> anyhow::Result<PathBuf> {
    let i = session.chosen();
    if i == 0 {
        return Ok(options.robot.clone());
    }
    // A real robot connected beside the first: the file it was connected
    // with.
    if let Some(file) = session.real_file_of(i) {
        return Ok(file.to_owned());
    }
    let scene = options.scene()?;
    let name = session.names[i].as_str();
    let other = scene.robot(name);
    let other = anyhow::Context::with_context(other, || no_robot(name))?;
    let file = robot_file(&options.robots, &other.file);
    anyhow::Context::with_context(file, || no_file(&other.file, &options.robots))
}

/// The same, to write into. Another robot whose file the first robot or
/// another one uses too gets a copy of its own first, in the robots folder,
/// which the scene names from then on: the others stay as they are.
pub fn own_file(session: &mut Session, options: &Options) -> anyhow::Result<PathBuf> {
    let i = session.chosen();
    if i == 0 {
        return Ok(options.robot.clone());
    }
    if let Some(file) = session.real_file_of(i) {
        return Ok(file.to_owned());
    }
    anyhow::ensure!(
        options.edited.is_none(),
        "Save or discard the scene's changes in the scene editor first."
    );
    let mut scene = Scene::load(&options.scene)?;
    let name = session.names[i].clone();
    let same = |r: &SceneRobot| r.name.trim().eq_ignore_ascii_case(&name);
    let k = scene.robots.iter().position(same);
    let k = anyhow::Context::with_context(k, || no_robot(&name))?;
    let id = scene.robots[k].file.trim().to_owned();
    let file = robot_file(&options.robots, &id);
    let file = anyhow::Context::with_context(file, || no_file(&id, &options.robots))?;
    let others = scene.robots.iter().enumerate().filter(|(j, _)| *j != k);
    let shared = others.map(|(_, r)| r.file.trim()).any(|f| f == id);
    if !shared && id != crate::library::id(&options.robot) {
        return Ok(file);
    }
    let copy = free_file(&options.robots, &format!("{id} {name}"));
    if file.ends_with("robot.toml") {
        let folder = file.parent().unwrap_or(options.robots.as_path());
        copy_folder(folder, &options.robots.join(&copy))?;
    } else {
        std::fs::copy(&file, options.robots.join(format!("{copy}.toml")))?;
    }
    scene.robots[k].file.clone_from(&copy);
    scene.save(&options.scene)?;
    let text = format!(
        "'{name}' has a robot file of its own now, '{copy}', so that the other robots stay \
         as they are."
    );
    session.notice = Some(text);
    let file = robot_file(&options.robots, &copy);
    anyhow::Context::with_context(file, || no_file(&copy, &options.robots))
}

/// The name of the `i`th robot's file, such as "amr", as the settings keep
/// its address by. It reads the scene for a robot that the scene adds, so
/// not for every frame. Empty when it is not found.
pub fn file_id_of(session: &Session, options: &Options, i: usize) -> String {
    if i == 0 {
        return crate::library::id(&options.robot);
    }
    if let Some(file) = session.real_file_of(i) {
        return crate::library::id(file);
    }
    let Some(name) = session.names.get(i) else {
        return String::new();
    };
    let scene = options.scene().ok();
    let other = scene.as_ref().and_then(|s| s.robot(name));
    other.map(|r| r.file.trim().to_owned()).unwrap_or_default()
}

/// Why the chosen robot is not found in the scene.
fn no_robot(name: &str) -> String {
    format!("the scene has no robot called '{name}'")
}

/// Why a robot's file is not found.
fn no_file(id: &str, robots: &Path) -> String {
    format!("the robot '{id}' is not in {}", robots.display())
}

/// A name for a robot file in `robots` from `wanted`, with only letters,
/// digits, spaces, - and _, and a number added when it is taken.
fn free_file(robots: &Path, wanted: &str) -> String {
    let fits = |c: char| c.is_alphanumeric() || matches!(c, ' ' | '-' | '_');
    let safe = |c: char| if fits(c) { c } else { '_' };
    let base: String = wanted.chars().map(safe).collect();
    let taken = |id: &str| {
        let file = robots.join(format!("{id}.toml"));
        file.exists() || robots.join(id).exists()
    };
    let mut id = base.clone();
    let mut n = 1;
    while taken(&id) {
        n += 1;
        id = format!("{base} {n}");
    }
    id
}

/// Copies the folder `from`, with all that is in it, to `to`.
fn copy_folder(from: &Path, to: &Path) -> std::io::Result<()> {
    std::fs::create_dir_all(to)?;
    for entry in std::fs::read_dir(from)? {
        let entry = entry?;
        let target = to.join(entry.file_name());
        if entry.file_type()?.is_dir() {
            copy_folder(&entry.path(), &target)?;
        } else {
            std::fs::copy(entry.path(), &target)?;
        }
    }
    Ok(())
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

/// The name of each robot above it, while there is more than one, unless
/// the scene editor is open.
fn name_crew(
    mut contexts: EguiContexts,
    session: Res<Session>,
    editor: Res<Editor>,
    camera: Single<(&Camera, &GlobalTransform), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
) -> Result {
    // The scene editor shows the robots' names itself.
    if session.names.len() < 2 || editor.open {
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
            None => session.true_pose(),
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
