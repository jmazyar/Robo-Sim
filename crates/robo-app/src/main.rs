// No console window beside the app on Windows.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod library;
mod panel;
mod session;
mod shop;
mod update;
mod view;

use bevy::prelude::*;
use bevy::render::view::screenshot::{Screenshot, save_to_disk};
use bevy_egui::input::EguiWantsInput;
use bevy_egui::{EguiGlobalSettings, EguiPlugin, EguiPrimaryContextPass};
use clap::Parser;
use library::Library;
use panel::Files;
use session::Session;
use shop::Shop;
use std::path::PathBuf;
use update::Updater;

/// A light robot simulator that also drives real robots.
#[derive(Parser)]
struct Args {
    /// Folder with robots/ and scenes/. Default: "Robo-Sim Data" beside the app
    #[arg(long)]
    data: Option<PathBuf>,
    /// Robot to start with, such as amr
    #[arg(long, default_value = "amr")]
    robot: String,
    /// Scene to start with, such as warehouse
    #[arg(long, default_value = "warehouse")]
    scene: String,
    /// Where to go first: x,y,z in metres
    #[arg(
        long,
        value_delimiter = ',',
        allow_negative_numbers = true,
        num_args = 1
    )]
    goal: Vec<f64>,
    /// Simulate this many seconds before the window shows anything
    #[arg(long, default_value_t = 0.0)]
    skip: f64,
    /// Look at the robot from close by
    #[arg(long)]
    close_up: bool,
    /// Open the robot library
    #[arg(long)]
    library: bool,
    /// Save a picture of the window to this PNG file and quit
    #[arg(long)]
    screenshot: Option<PathBuf>,
}

/// What is chosen in the panel.
#[derive(Resource)]
pub struct Options {
    robot: PathBuf,
    scene: PathBuf,
    /// Flight height for clicked goals.
    height: f64,
    /// Goal of an arm's tool.
    tool: [f64; 3],
    /// Percent of the speed limits to use on a real robot.
    real_speed: u32,
    real_ok: bool,
    /// Tell the brain of a real robot about the obstacles in the scene file.
    real_scene: bool,
    /// Move the camera to the robot.
    look: bool,
}

/// What the 3D view shows on top of the scene.
#[derive(Resource)]
pub struct Show {
    laser: bool,
    map: bool,
    path: bool,
}

#[derive(Resource)]
struct Picture(PathBuf);

fn main() -> anyhow::Result<()> {
    let args = Args::parse();
    let library = Library::open(args.data)?;
    let settings = library.settings();
    update::clean_up(&library.update_dir());
    let find = |files: &[PathBuf], name: &str| {
        let chosen = files.iter().find(|f| library::id(f) == name);
        let found = chosen.or(files.first()).cloned();
        found.ok_or_else(|| anyhow::anyhow!("No robot or scene files found"))
    };
    let mut options = Options {
        robot: find(&library.robots, &args.robot)?,
        scene: find(&library.scenes, &args.scene)?,
        height: 1.2,
        tool: [0.5, 0.2, 0.3],
        real_scene: false,
        look: args.close_up,
        real_speed: 20,
        real_ok: false,
    };
    let mut session = Session::simulate(&options.robot, &options.scene)?;
    if let Some(arm) = session.arm {
        options.tool = arm.tool;
    }
    if let [x, y, z] = args.goal[..] {
        // The robot must have seen something before it can plan.
        (0..10).for_each(|_| session.advance(0.05));
        session.go([x, y, z]);
    }
    while session.sim().time() < args.skip && session.error.is_none() {
        session.advance(0.05);
    }
    let mut updater = Updater::default();
    if settings.check_for_updates && update::enabled() && args.screenshot.is_none() {
        updater.check(true);
    }

    let mut app = App::new();
    app.add_plugins(DefaultPlugins.set(WindowPlugin {
        primary_window: Some(Window {
            title: "Robo-Sim".into(),
            resolution: (1280, 800).into(),
            visible: args.screenshot.is_none(),
            ..default()
        }),
        ..default()
    }))
    .add_plugins(EguiPlugin::default())
    .insert_resource(ClearColor(Color::srgb(0.09, 0.10, 0.12)))
    .insert_resource(GlobalAmbientLight {
        brightness: 450.0,
        ..default()
    })
    .insert_resource(Files(library, settings))
    .insert_resource(Shop::new(args.library)?)
    .insert_resource(options)
    .insert_resource(session)
    .insert_resource(updater)
    .insert_resource(Show {
        laser: true,
        map: true,
        path: true,
    })
    .init_resource::<view::Shapes>()
    .add_systems(PreStartup, |mut egui: ResMut<EguiGlobalSettings>| {
        // The panel gets its own camera in `view::setup`.
        egui.auto_create_primary_context = false;
    })
    .add_systems(Startup, view::setup)
    .add_systems(
        Update,
        (
            keys,
            shop::drop_file,
            view::click_goal,
            advance,
            view::rebuild,
            ApplyDeferred,
            view::move_shapes,
            view::look_at_robot,
            view::move_camera,
            view::draw_overlays,
        )
            .chain(),
    )
    .add_systems(
        EguiPrimaryContextPass,
        (panel::style.run_if(run_once), panel::panel, shop::window).chain(),
    );
    if let Some(path) = args.screenshot {
        app.insert_resource(Picture(path))
            .add_systems(Update, take_picture);
    }
    app.run();
    Ok(())
}

fn advance(mut session: ResMut<Session>, time: Res<Time<Real>>, picture: Option<Res<Picture>>) {
    if picture.is_none() {
        session.advance(time.delta_secs_f64());
    }
}

fn keys(mut session: ResMut<Session>, keys: Res<ButtonInput<KeyCode>>, egui: Res<EguiWantsInput>) {
    // Stopping works even while typing.
    if keys.just_pressed(KeyCode::Space) {
        session.stop();
    }
    if keys.just_pressed(KeyCode::KeyP) && !egui.wants_any_keyboard_input() {
        session.paused = !session.paused;
    }
}

/// Waits for everything to be loaded, takes the picture, and quits.
fn take_picture(
    mut commands: Commands,
    picture: Res<Picture>,
    time: Res<Time<Real>>,
    mut frames: Local<u32>,
    mut taken: Local<bool>,
    mut exit: MessageWriter<AppExit>,
) {
    *frames += 1;
    // Slow computers need the frames, fast ones the time: shaders are compiled
    // in the background.
    if !*taken && *frames >= 15 && time.elapsed_secs() > 8.0 {
        *taken = true;
        *frames = 0;
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk(picture.0.clone()));
    }
    if *taken && *frames > 3 && picture.0.exists() {
        exit.write(AppExit::Success);
    }
}
