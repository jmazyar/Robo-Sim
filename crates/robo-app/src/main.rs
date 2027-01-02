// No console window beside the app on Windows.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

/// A shortcut with Ctrl, as the app writes it: with Cmd on a Mac.
#[cfg(target_os = "macos")]
macro_rules! ctrl {
    ($key:literal) => {
        concat!("Cmd+", $key)
    };
}
#[cfg(not(target_os = "macos"))]
macro_rules! ctrl {
    ($key:literal) => {
        concat!("Ctrl+", $key)
    };
}

mod ai;
mod arm;
mod body;
mod browse;
mod chrome;
mod code;
mod crew;
mod displays;
mod dock;
mod editor;
mod feeds;
mod files;
mod first_move;
mod fit;
mod floorplan;
mod gamepad;
mod graphs;
mod helper;
mod icon;
mod importer;
mod lamps;
mod library;
mod lighter;
mod mapping;
mod missions;
mod mount;
mod navigation;
mod pad;
mod palette;
mod panel;
mod programs;
mod projects;
mod properties;
mod pyenv;
mod reach;
mod real;
mod rig;
mod route;
mod runs;
mod sensors;
mod session;
mod settings;
mod shop;
mod sources;
mod terminal;
mod text_menu;
mod theme;
mod toolbar;
mod tools;
mod update;
mod view;
mod voice;
mod why;

use bevy::app::{TaskPoolOptions, TaskPoolPlugin};
use bevy::prelude::*;
use bevy::render::RenderPlugin;
use bevy::render::settings::{MemoryHints, WgpuSettings};
use bevy::render::view::screenshot::{Screenshot, save_to_disk};
use bevy::window::WindowCloseRequested;
use bevy::winit::{UpdateMode, WinitSettings};
use bevy_egui::input::EguiWantsInput;
use bevy_egui::{EguiContexts, EguiGlobalSettings, EguiPlugin, EguiPrimaryContextPass, egui};
use clap::Parser;
use editor::Editor;
use graphs::Graphs;
use library::Library;
use panel::Files;
use real::RealWindow;
use robo_link::Address;
use robo_msgs::Twist;
use robo_sim::suite::Suite;
use robo_sim::{Faults, Scene};
use session::Session;
use shop::Shop;
use std::path::PathBuf;
use std::time::Duration;
use update::Updater;

/// A light robot simulator that also drives real robots.
#[derive(Parser)]
struct Args {
    /// Folder with robots/ and scenes/. Default: "Robo-Sim Data" beside the app
    #[arg(long)]
    data: Option<PathBuf>,
    /// Robot to start with, such as amr. Default: the one used last
    #[arg(long)]
    robot: Option<String>,
    /// Scene to start with, such as warehouse. Default: the one used last
    #[arg(long)]
    scene: Option<String>,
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
    /// Open the scene editor
    #[arg(long)]
    edit: bool,
    /// Open the graphs
    #[arg(long)]
    graphs: bool,
    /// Open the steps to the real robot
    #[arg(long)]
    real: bool,
    /// Open the window with the camera, depth, and 3D points
    #[arg(long)]
    sensors: bool,
    /// Open the window that makes the robot imperfect
    #[arg(long)]
    faults: bool,
    /// Use the light theme
    #[arg(long)]
    light: bool,
    /// Show one run of this test suite, such as suites/warehouse.toml
    #[arg(long)]
    suite: Option<PathBuf>,
    /// Which run of the suite
    #[arg(long, default_value_t = 1)]
    seed: u64,
    /// Run without a window for another program, such as a Python script
    #[arg(long)]
    serve: bool,
    /// Save a picture of the window to this PNG file and quit
    #[arg(long)]
    screenshot: Option<PathBuf>,
    /// Show the tips for the first start, even if they were seen before
    #[arg(long)]
    welcome: bool,
    /// After Start fresh: the folder that everything was moved into
    #[arg(long, hide = true)]
    fresh_from: Option<PathBuf>,
    /// After Start fresh: what went wrong
    #[arg(long, hide = true)]
    fresh_error: Option<String>,
}

/// What is chosen in the panel.
#[derive(Resource)]
pub struct Options {
    robot: PathBuf,
    scene: PathBuf,
    /// The data folder's robots, for the scene's other robots.
    robots: PathBuf,
    /// The scene with changes that are not saved yet. Set it with
    /// [`Options::set_edited`], so that the scene editor sees the change.
    edited: Option<Scene>,
    /// Counts the changes to `edited`.
    edits: u64,
    /// Show this run of a test suite instead of the robot and scene.
    replay: Option<(Suite, u64)>,
    /// The seed that every start of this scene file changes it with, as its
    /// `[randomize]` says, from Replay this seed: a new one each time without.
    fixed_seed: Option<(PathBuf, u64)>,
    /// What the simulated sensors do wrong.
    faults: Faults,
    /// Flight height for clicked goals.
    height: f64,
    /// Goal of an arm's tool.
    tool: [f64; 3],
    /// Percent of the speed limits to use on a real robot.
    real_speed: u32,
    real_ok: bool,
    /// Tell the brain of a real robot about the obstacles in the scene file.
    real_scene: bool,
    /// The real robot stands where the simulated one starts.
    at_start: bool,
    /// Start the real robot from the map saved for the scene.
    use_map: bool,
    /// Let it find where it stands on that map.
    find: bool,
    /// Where maps are saved.
    maps: PathBuf,
    /// Where the real robot was connected last.
    address: Address,
    /// The other real robots of the project that was opened, which Connect
    /// all connects beside the first one.
    others: Vec<projects::OtherRobot>,
    /// Move the camera to the robot.
    look: bool,
    /// The next click in the view tells the real robot where it stands.
    place_robot: bool,
    /// The next click in the view adds this robot to the scene, there.
    add_robot: Option<PathBuf>,
}

impl Options {
    /// Where the first robot's map for the chosen scene is saved: named after
    /// the scene, as before there were several robots.
    fn map_file(&self) -> PathBuf {
        self.maps.join(format!("{}.yaml", library::id(&self.scene)))
    }

    /// Where the chosen robot's map for the chosen scene is saved: each robot
    /// beside the first has its own, named after the scene and the robot, so
    /// that no robot's map takes the place of another one's.
    fn map_file_for(&self, session: &Session) -> PathBuf {
        let i = session.chosen();
        let Some(robot) = session.names.get(i).filter(|_| i > 0) else {
            return self.map_file();
        };
        let safe = |c: char| match c.is_alphanumeric() || c == '-' {
            true => c,
            false => '_',
        };
        let robot: String = robot.chars().map(safe).collect();
        let scene = library::id(&self.scene);
        self.maps.join(format!("{scene}__{robot}.yaml"))
    }

    /// Sets the scene with changes that are not saved, and counts the change.
    fn set_edited(&mut self, scene: Option<Scene>) {
        self.edited = scene;
        self.edits += 1;
    }

    fn scene(&self) -> anyhow::Result<Scene> {
        match &self.edited {
            Some(scene) => Ok(scene.clone()),
            None => Scene::load(&self.scene),
        }
    }

    /// A new simulation of what is chosen.
    fn simulate(&self) -> anyhow::Result<Session> {
        if let Some((suite, seed)) = &self.replay {
            return Session::replay(suite, *seed);
        }
        let mut scene = self.scene()?;
        if let Some((file, seed)) = &self.fixed_seed
            && *file == self.scene
            && let Some(randomize) = &mut scene.randomize
        {
            randomize.seed = Some(*seed);
        }
        let mut session = Session::simulate(&self.robot, &scene)?;
        // The first robot runs even when another one cannot.
        if let Err(e) = session.add_crew(&scene, &self.robots) {
            session.error = Some(format!("{e:#}"));
        }
        session.set_faults(self.faults);
        Ok(session)
    }
}

/// Starts the chosen simulation from the beginning.
fn restart(session: &mut Session, options: &Options) {
    match options.simulate() {
        Ok(new) => session.replace(new),
        Err(e) => session.error = Some(format!("{e:#}")),
    }
}

/// What the 3D view shows on top of the scene.
#[derive(Resource)]
pub struct Show {
    laser: bool,
    map: bool,
    path: bool,
    /// The camera moves along with the robot.
    follow: bool,
    /// The windows for sensor errors and for the keys.
    faults: bool,
    keys: bool,
    /// The tips for the first start.
    welcome: bool,
    /// The window with the camera, depth and 3D points.
    sensors: bool,
    /// The real robot's frames, from its tf.
    frames: bool,
    /// Nav2's costmaps and planned path.
    costmaps: bool,
    /// Lines every metre on the floor.
    grid: bool,
    /// Who made the app.
    about: bool,
    /// Opens the map's tools in the Navigation window once.
    open_map: bool,
    /// The window with the route, the map and the navigation settings.
    navigation: bool,
    /// The window to choose the robot's sensors.
    fit: bool,
    /// The Mount window: everything fitted to the robot, in one tree.
    rig: bool,
    /// The window that changes the robot's size, speeds and sensor places.
    properties: bool,
    /// The window that lists what the 3D view shows.
    displays: bool,
    /// The window for Python programs, and for writing them with an AI.
    program: bool,
    /// The arrows on the screen that drive the robot.
    pad: bool,
    /// The picture of an arm, to move it with the mouse.
    arm: bool,
    /// The window that turns the robot's joints by hand and saves poses.
    pub body: bool,
    /// The window with all the settings.
    settings: bool,
    /// The window to choose the AI.
    ai: bool,
    /// The window for AI missions.
    missions: bool,
    /// Opens the Navigation window's Map tab once, at the steps to map a real place.
    mapping: bool,
    /// The window that runs commands.
    terminal: bool,
    /// The window that sets up Robo-Sim's own Python.
    python: bool,
    /// The File menu asks to open or save a project.
    project: Option<projects::Ask>,
    /// The window that manages the scenes.
    scenes: bool,
    /// When a plain click on the floor did nothing, to tell how to send the
    /// robot there.
    click_hint: Option<std::time::Instant>,
    /// What the window should do, from its buttons in the menu bar.
    window: Option<chrome::Ask>,
    maximized: bool,
    /// Asks whether to start the run again, from R or F5.
    restart: bool,
    /// Asks to quit: from the menu, the window's close button or the system.
    /// It quits at once unless something is not saved.
    quit: bool,
    /// A text box has the keyboard, so keys type rather than do shortcuts.
    typing: bool,
    /// The buttons over the 3D view, from View > Toolbar.
    toolbar: bool,
    /// A plain click on the floor sends the robot: from the toolbar, or G.
    click_to_send: bool,
    /// What each sensor covers, drawn in the 3D view, from View > Sensor
    /// coverage or the toolbar. Opening Choose sensors turns it on.
    coverage: bool,
    /// Opens the Navigation window's Runs tab once, which records runs and
    /// plays them back, with a ghost.
    runs: bool,
    /// Where the arm's tool can reach, shaded in the 3D view, from View > Arm
    /// reach or Move the arm.
    reach: bool,
}

/// The user guide, for Help > User guide and F1.
const GUIDE: &str = "https://github.com/jmazyar/Robo-Sim/blob/main/docs/guide.md";

/// What is lost when starting the run again.
const RESTART: &str = "The robot goes back to its start, and the map drawn so far is lost.";

/// The keys that make a letter a shortcut for something else, such as Ctrl+S.
const MODIFIERS: [KeyCode; 6] = [
    KeyCode::ControlLeft,
    KeyCode::ControlRight,
    KeyCode::AltLeft,
    KeyCode::AltRight,
    KeyCode::SuperLeft,
    KeyCode::SuperRight,
];

#[derive(Resource)]
struct Picture(PathBuf);

fn main() -> anyhow::Result<()> {
    let args = Args::parse();
    let library = Library::open(args.data)?;
    if args.serve {
        let (input, output) = (std::io::stdin().lock(), std::io::stdout().lock());
        return robo_models::serve::serve(library.folder(), input, output);
    }
    let (mut settings, told) = library.settings();
    pyenv::choose(settings.python);
    if args.screenshot.is_some() {
        // The pictures for the README show everything the app can draw.
        settings.graphics = library::Graphics::Full;
    }
    if args.light {
        settings.theme = library::Theme::Light;
    }
    // Not in pictures for the README.
    let welcome = args.welcome || (!settings.welcomed && args.screenshot.is_none());
    update::clean_up(&library.update_dir());
    // Pictures for the README always show the same, whatever was used last.
    let (last_robot, last_scene) = if args.screenshot.is_some() {
        ("", "")
    } else {
        (settings.last_robot.as_str(), settings.last_scene.as_str())
    };
    let robot = start_with(args.robot, last_robot, &library.robots, "amr");
    let scene = start_with(args.scene, last_scene, &library.scenes, "empty");
    let find = |files: &[PathBuf], name: &str| {
        let chosen = files.iter().find(|f| library::id(f) == name);
        let found = chosen.or(files.first()).cloned();
        found.ok_or_else(|| anyhow::anyhow!("No robot or scene files found"))
    };
    let mut options = Options {
        robot: find(&library.robots, &robot)?,
        scene: find(&library.scenes, &scene)?,
        robots: library.robots_folder(),
        edited: None,
        edits: 0,
        replay: None,
        fixed_seed: None,
        faults: Faults::default(),
        height: 1.2,
        tool: [0.5, 0.2, 0.3],
        real_scene: false,
        at_start: true,
        use_map: false,
        find: false,
        maps: library.maps_folder(),
        address: Address::default(),
        others: Vec::new(),
        look: args.close_up,
        place_robot: false,
        add_robot: None,
        real_speed: 20,
        real_ok: false,
    };
    if let Some(file) = &args.suite {
        let suite = Suite::load(file)?;
        options.robot = suite.robot.clone();
        options.scene = suite.scene.clone();
        options.faults = suite.faults;
        options.replay = Some((suite, args.seed));
    }
    let mut session = options.simulate()?;
    session.error = told;
    if let Some(arm) = session.arm {
        options.tool = arm.tool;
    }
    if let [x, y, z] = args.goal[..] {
        // The robot must have seen something before it can plan.
        (0..10).for_each(|_| session.advance_anyway(0.05));
        session.go([x, y, z]);
    }
    while session.sim().time() < args.skip && session.error.is_none() {
        session.advance_anyway(0.05);
    }
    let mut editor = Editor::default();
    if args.edit {
        editor.start(&mut session, &options);
    }
    let mut updater = Updater::default();
    if settings.check_for_updates && update::enabled() && args.screenshot.is_none() {
        updater.check(true);
    }

    // Start fresh moves the data folder's files once the app has closed.
    let folder = library.folder().to_owned();
    let page = settings::SettingsPage::started_fresh(args.fresh_from, args.fresh_error);
    let mut app = App::new();
    let window = WindowPlugin {
        primary_window: Some(Window {
            title: "Robo-Sim".into(),
            resolution: (1280, 800).into(),
            visible: args.screenshot.is_none(),
            // The menu bar holds the window's buttons, so the window needs
            // no title bar. macOS keeps its own buttons, over the menu bar.
            decorations: !chrome::OWN_BUTTONS,
            titlebar_transparent: true,
            titlebar_show_title: false,
            fullsize_content_view: true,
            ..default()
        }),
        // Closing asks first when something is not saved, in `ask`.
        close_when_requested: false,
        ..default()
    };
    // The scenes are small, so it need not reserve memory for large ones.
    let graphics = RenderPlugin {
        render_creation: WgpuSettings {
            memory_hints: MemoryHints::MemoryUsage,
            ..default()
        }
        .into(),
        ..default()
    };
    // The scenes are small, so a few threads do. More would only take memory.
    let threads = TaskPoolPlugin {
        task_pool_options: TaskPoolOptions {
            max_total_threads: 4,
            ..default()
        },
    };
    app.add_plugins(DefaultPlugins.set(window).set(graphics).set(threads))
        .add_plugins(EguiPlugin::default())
        .add_plugins(tools::ToolsPlugin)
        .add_plugins(runs::RunsPlugin)
        .add_plugins(reach::ReachPlugin)
        .add_plugins(crew::CrewPlugin)
        .insert_resource(ClearColor(Color::srgb(0.09, 0.10, 0.12)))
        .insert_resource(GlobalAmbientLight {
            brightness: 450.0,
            ..default()
        })
        .insert_resource(dock::Dock::new(library.folder(), args.screenshot.is_some()))
        .insert_resource(Files(library, settings))
        .insert_resource(Shop::new(args.library)?)
        .insert_resource(options)
        .insert_resource(session)
        .insert_resource(updater)
        .insert_resource(editor)
        .insert_resource(Graphs::new(args.graphs))
        .insert_resource(RealWindow::new(args.real))
        .insert_resource(Show {
            laser: true,
            map: true,
            path: true,
            follow: false,
            faults: args.faults,
            keys: false,
            welcome,
            sensors: args.sensors,
            frames: false,
            costmaps: true,
            grid: true,
            about: false,
            open_map: false,
            fit: false,
            rig: false,
            properties: false,
            displays: false,
            program: false,
            pad: true,
            arm: true,
            body: false,
            settings: false,
            ai: false,
            missions: false,
            mapping: false,
            terminal: false,
            python: false,
            project: None,
            scenes: false,
            navigation: false,
            click_hint: None,
            window: None,
            maximized: false,
            restart: false,
            quit: false,
            typing: false,
            toolbar: true,
            click_to_send: false,
            coverage: false,
            runs: false,
            reach: false,
        })
        .init_resource::<view::Shapes>()
        .init_resource::<view::Pace>()
        .init_resource::<mount::Mount>()
        .init_resource::<body::Posing>()
        .init_resource::<fit::Kept>()
        .init_resource::<importer::Importer>()
        .init_resource::<sensors::Seen>()
        .init_resource::<displays::Displays>()
        .init_resource::<programs::Programs>()
        .init_resource::<voice::Voice>()
        .init_resource::<ai::Ai>()
        .init_resource::<programs::Chats>()
        .init_resource::<missions::Missions>()
        .init_resource::<feeds::Feeds>()
        .init_resource::<terminal::Terminal>()
        .init_resource::<pyenv::PythonSetup>()
        .init_resource::<navigation::Navigation>()
        .init_resource::<route::Route>()
        .init_resource::<first_move::FirstMove>()
        .insert_resource(page)
        .init_resource::<palette::Palette>()
        .init_resource::<projects::Projects>()
        .init_resource::<sources::Sources>()
        .add_systems(PreStartup, |mut egui: ResMut<EguiGlobalSettings>| {
            // The panel gets its own camera in `view::setup`.
            egui.auto_create_primary_context = false;
        })
        .add_systems(Startup, view::setup)
        .add_systems(
            Update,
            (lamps::lamps, view::scene_lights, view::scene_water),
        )
        .add_systems(
            Update,
            (
                view::graphics,
                view::count_frames,
                icon::window_icon,
                chrome::apply,
                terminal::poll,
                close_requested,
                remember_last,
                sources::update,
                navigation::drop_workings,
            ),
        )
        .add_systems(
            Update,
            (
                keys,
                drive_by_hand,
                shop::drop_file,
                editor::keys,
                editor::mouse,
                // A joint's handle takes the mouse before a click on the
                // floor does.
                (body::drag, view::click_goal).chain(),
                // The route follows what the robot did, and takes its photos.
                (advance, route::follow).chain(),
                (programs::serve, programs::serve_chats, missions::serve).chain(),
                view::rebuild,
                ApplyDeferred,
                view::move_shapes,
                view::look_at_robot,
                view::follow,
                // A sensor's handle takes the mouse before the view does.
                (mount::drag, view::move_camera).chain(),
                sensors::update,
                displays::measure,
                // Not while another tab hides the 3D view.
                view::draw_kept.run_if(view::shown),
                (view::draw_overlays, missions::draw, mount::draw, body::draw).run_if(view::shown),
                (editor::outline, route::mark_finds).run_if(view::shown),
            )
                .chain(),
        )
        .add_systems(
            EguiPrimaryContextPass,
            (
                panel::style.run_if(run_once),
                // What was chosen in a text box's right-click menu, before
                // the boxes are drawn.
                text_menu::apply,
                // Before the windows, so that Ctrl+S and Esc are not also
                // taken by them.
                shortcuts,
                panel::panel,
                (
                    view::name_marks,
                    mount::names,
                    body::names,
                    route::name_finds,
                ),
                shop::finish,
                importer::window,
                real::window,
                sensors::asked,
                voice::window,
                // The windows that dock, and the 3D view's place. Then the
                // buttons over the view, where it now is.
                (dock::dock, toolbar::toolbar).chain(),
                (pad::pad, gamepad::gamepad),
                (arm::window, body::window),
                settings::window,
                ai::window,
                // The lidar and recording windows.
                feeds::window,
                editor::window,
                // The question before something first moves a real robot.
                (projects::window, first_move::window),
                // Last, to see a quit asked anywhere in this frame.
                ask,
            )
                .chain(),
        )
        // Saves the program every few minutes, as the settings ask.
        .add_systems(Update, programs::autosave)
        .add_systems(Last, dock::keep);
    if let Some(path) = args.screenshot {
        app.insert_resource(Picture(path))
            .insert_resource(WinitSettings::continuous())
            .add_systems(Update, take_picture);
    } else {
        app.add_systems(Last, save_power);
    }
    app.run();
    settings::after_quit(&folder);
    Ok(())
}

fn advance(
    mut session: ResMut<Session>,
    programs: Res<programs::Programs>,
    chats: Res<programs::Chats>,
    time: Res<Time<Real>>,
    picture: Option<Res<Picture>>,
) {
    if picture.is_some() {
        return;
    }
    // A program or an AI chat waits for the time it asked for, even when
    // nothing moves.
    if programs.runs() || chats.connected() {
        session.advance_anyway(time.delta_secs_f64());
    } else {
        session.advance(time.delta_secs_f64());
    }
}

/// Why G sends nothing, while the app only watches a real robot.
const G_WATCHES: &str = "Click to send is off: the app only watches the real robot. Choose Let \
                         it drive on the Drive page of the real robot window first.";

fn keys(
    mut session: ResMut<Session>,
    mut show: ResMut<Show>,
    mut route: ResMut<route::Route>,
    editor: Res<Editor>,
    keys: Res<ButtonInput<KeyCode>>,
    egui: Res<EguiWantsInput>,
    mut was_real: Local<bool>,
) {
    // From the simulation to a real robot, or back, a click sends nothing
    // until Click to send is chosen again.
    if session.is_real() != *was_real {
        *was_real = session.is_real();
        show.click_to_send = false;
    }
    // Stopping works even while a button has the keyboard, but in a text box
    // Space is a space. With several real robots, it stops them all.
    if keys.just_pressed(KeyCode::Space) && !show.typing {
        session.stop_now();
    }
    let held = keys.any_pressed(MODIFIERS);
    if egui.wants_any_keyboard_input() || editor.open || held {
        return;
    }
    if keys.just_pressed(KeyCode::KeyF) {
        show.follow = !show.follow;
    }
    // Click to send, as in the toolbar: where the robot can be sent.
    if keys.just_pressed(KeyCode::KeyG) {
        if session.can_move() {
            show.click_to_send = !show.click_to_send;
            route.marking &= !show.click_to_send;
        } else {
            session.notice = Some(G_WATCHES.into());
        }
    }
    if session.is_real() {
        return;
    }
    if keys.just_pressed(KeyCode::KeyP) {
        session.paused = !session.paused;
    }
    if keys.just_pressed(KeyCode::Period) {
        session.step();
    }
    // It asks first, in `ask`, as the map drawn so far is lost.
    if keys.just_pressed(KeyCode::KeyR) {
        show.restart = true;
    }
}

/// The arrow keys, or W A S D, move a robot on the ground as long as they are
/// held. Q and E move it sideways, if it can go that way. Not with Ctrl, Alt
/// or Cmd held, as Ctrl+S saves.
fn drive_by_hand(
    mut session: ResMut<Session>,
    editor: Res<Editor>,
    keys: Res<ButtonInput<KeyCode>>,
    egui: Res<EguiWantsInput>,
    mut driving: Local<bool>,
) {
    let Some(limits) = pad::limits(&session.cfg.kind) else {
        return;
    };
    let held = |codes: [KeyCode; 2]| keys.any_pressed(codes);
    let axis = |plus, minus| f64::from(held(plus)) - f64::from(held(minus));
    let ahead = axis(
        [KeyCode::ArrowUp, KeyCode::KeyW],
        [KeyCode::ArrowDown, KeyCode::KeyS],
    );
    let left = axis(
        [KeyCode::ArrowLeft, KeyCode::KeyA],
        [KeyCode::ArrowRight, KeyCode::KeyD],
    );
    let aside = axis([KeyCode::KeyQ; 2], [KeyCode::KeyE; 2]);
    let wanted = (ahead != 0.0 || left != 0.0 || aside != 0.0)
        && session.can_move()
        && !editor.open
        && !egui.wants_any_keyboard_input()
        && !keys.any_pressed(MODIFIERS);
    if wanted {
        session.manual(Some(Twist {
            linear: [0.6 * limits.ahead * ahead, 0.6 * limits.aside * aside, 0.0],
            angular: [0.0, 0.0, 0.5 * limits.turn * left],
        }));
    } else if *driving {
        session.manual(None);
    }
    *driving = wanted;
}

/// The name of the robot or scene to start with: the one asked for, else the
/// one used last if it is still there, else `default`.
fn start_with(asked: Option<String>, last: &str, files: &[PathBuf], default: &str) -> String {
    asked.unwrap_or_else(|| {
        let there = !last.is_empty() && files.iter().any(|f| library::id(f) == last);
        let name = if there { last } else { default };
        name.to_owned()
    })
}

/// Remembers the robot and the scene whenever they change, to start with them
/// next time. Not a suite's run, nor in pictures for the README.
fn remember_last(
    options: Res<Options>,
    mut files: ResMut<Files>,
    picture: Option<Res<Picture>>,
    mut seen: Local<Option<(PathBuf, PathBuf)>>,
) {
    if !options.is_changed() || options.replay.is_some() || picture.is_some() {
        return;
    }
    let now = (&options.robot, &options.scene);
    if seen.as_ref().is_some_and(|(r, s)| (r, s) == now) {
        return;
    }
    *seen = Some((options.robot.clone(), options.scene.clone()));
    let (robot, scene) = (library::id(&options.robot), library::id(&options.scene));
    if files.1.last_robot != robot || files.1.last_scene != scene {
        files.1.last_robot = robot;
        files.1.last_scene = scene;
        files.0.save_settings(&files.1);
    }
}

/// The window's close button of the system, or the system's own way to close
/// it, asks to quit as the menu does.
fn close_requested(mut asked: MessageReader<WindowCloseRequested>, mut show: ResMut<Show>) {
    if asked.read().count() > 0 {
        show.quit = true;
    }
}

/// The shortcuts with Ctrl (Cmd on a Mac), the function keys and Esc. Ctrl+S,
/// Ctrl+O, Ctrl+K and Ctrl+, work even while typing. The others wait until no
/// text box has the keyboard, as Esc is for the text box then.
fn shortcuts(
    mut contexts: EguiContexts,
    mut show: ResMut<Show>,
    mut options: ResMut<Options>,
    session: Res<Session>,
    editor: Res<Editor>,
    mut palette: ResMut<palette::Palette>,
    mut route: ResMut<route::Route>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let focused = ctx.memory(|m| m.focused());
    let typing = focused.is_some_and(|id| egui::TextEdit::load_state(ctx, id).is_some());
    // Esc in a text box may have left it already: it was for the box.
    let was_typing = show.typing;
    if show.typing != typing {
        show.typing = typing;
    }
    // A question waits for its answer first.
    if show.restart || show.quit {
        return Ok(());
    }
    let command = |key| ctx.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, key));
    if command(egui::Key::S) {
        show.project = Some(projects::Ask::Save);
    }
    if command(egui::Key::O) {
        show.project = Some(projects::Ask::Open);
    }
    // Find an action, and the settings, as in many apps.
    if command(egui::Key::K) {
        palette.toggle();
    }
    if command(egui::Key::Comma) {
        show.settings = true;
        dock::bring_to_front(ctx, "Settings");
    }
    if typing || was_typing {
        return Ok(());
    }
    let pressed = |key| ctx.input(|i| i.key_pressed(key));
    if pressed(egui::Key::F1) {
        update::open_page(GUIDE);
    }
    // As Simulation > Start again…, for the simulation only.
    if pressed(egui::Key::F5) && !session.is_real() && !editor.open {
        show.restart = true;
    }
    // One thing at a time, what the mouse does first.
    if pressed(egui::Key::Escape) {
        if options.place_robot {
            options.place_robot = false;
        } else if options.add_robot.is_some() {
            options.add_robot = None;
        } else if show.click_to_send {
            show.click_to_send = false;
        } else if route.marking {
            route.marking = false;
        } else if show.about {
            show.about = false;
        } else if show.keys {
            show.keys = false;
        }
    }
    Ok(())
}

/// Asks before what cannot be undone: starting the run again, and quitting
/// while something is not saved.
#[allow(clippy::too_many_arguments)] // A system takes what it uses.
fn ask(
    mut contexts: EguiContexts,
    mut show: ResMut<Show>,
    mut session: ResMut<Session>,
    options: Res<Options>,
    mut programs: ResMut<programs::Programs>,
    editor: Res<Editor>,
    files: Res<panel::Files>,
    mut exit: MessageWriter<AppExit>,
    (projects, route): (Res<projects::Projects>, Res<route::Route>),
) -> Result {
    let ctx = contexts.ctx_mut()?;
    if show.restart {
        let answer = question(ctx, "Start again?", RESTART, "Start again", "Keep going");
        if let Some(yes) = answer {
            show.restart = false;
            if yes {
                restart(&mut session, &options);
            }
        }
    }
    if !show.quit {
        return Ok(());
    }
    let unsaved = projects.unsaved(&programs, &editor, &route);
    let Some(lost) = projects::lost(&unsaved) else {
        show.quit = false;
        exit.write(AppExit::Success);
        return Ok(());
    };
    if let Some(yes) = question(ctx, "Quit Robo-Sim?", &lost, "Quit", "Cancel") {
        show.quit = false;
        if yes {
            // The program's changes are kept in a file of their own.
            programs.keep_before_quit(files.0.folder());
            exit.write(AppExit::Success);
        }
    }
    Ok(())
}

/// A small question in the middle of the window, with a button to say yes and
/// one to say no. Enter says yes, and Esc no. Returns the answer, once given.
fn question(ctx: &egui::Context, title: &str, text: &str, yes: &str, no: &str) -> Option<bool> {
    let mut answer = None;
    egui::Window::new(title)
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            ui.set_max_width(320.0);
            ui.label(text);
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                if ui.button(yes).clicked() {
                    answer = Some(true);
                }
                if ui.button(no).clicked() {
                    answer = Some(false);
                }
            });
        });
    if ctx.input(|i| i.key_pressed(egui::Key::Enter)) {
        answer = Some(true);
    } else if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        answer = Some(false);
    }
    answer
}

/// Draws often only while something moves, and never more often than the eye
/// can follow. Otherwise it waits for the mouse, the keyboard, or the next
/// moment when something can have changed. The battery saver of the settings
/// draws fewer frames still.
#[allow(clippy::too_many_arguments)]
fn save_power(
    session: Res<Session>,
    shop: Res<Shop>,
    real: Res<RealWindow>,
    updater: Res<Updater>,
    programs: Res<programs::Programs>,
    ai: Res<ai::Ai>,
    chats: Res<programs::Chats>,
    mut settings: ResMut<WinitSettings>,
    terminal: Res<terminal::Terminal>,
    python: Res<pyenv::PythonSetup>,
    files: Res<Files>,
    mut last: Local<Option<(Duration, Duration)>>,
) {
    let second = |part: f64| Duration::from_secs_f64(1.0 / part);
    // A chat app waits for every answer: it is answered quickly.
    let working = programs.busy() || ai.busy() || chats.listens();
    let working = working || terminal.busy() || python.busy();
    let rates = if session.is_moving() || programs.runs() || chats.connected() {
        (second(60.0), second(30.0))
    } else if session.is_lively() {
        (second(30.0), second(15.0))
    } else if !session.paused && !session.rests() {
        (second(15.0), second(15.0))
    } else if shop.busy() || real.busy() || updater.busy() || working {
        (second(10.0), second(5.0))
    } else {
        (second(1.0), second(1.0))
    };
    // The battery saver: at most so many frames a second, and five while
    // another window is in front.
    let rates = match files.1.frame_limit {
        0 => rates,
        limit => {
            let least = second(f64::from(limit));
            (rates.0.max(least), rates.1.max(least))
        }
    };
    let rates = match files.1.slow_in_background {
        true => (rates.0, rates.1.max(second(5.0))),
        false => rates,
    };
    // Written only when the pace changes, not in every frame.
    if *last != Some(rates) {
        *last = Some(rates);
        settings.focused_mode = UpdateMode::reactive_low_power(rates.0);
        settings.unfocused_mode = UpdateMode::reactive_low_power(rates.1);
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_starts_with_what_was_used_last_if_it_is_there() {
        let robots = [
            PathBuf::from("robots/amr/robot.toml"),
            PathBuf::from("robots/arm6/robot.toml"),
        ];
        assert_eq!(start_with(None, "arm6", &robots, "amr"), "arm6");
        // Asked for on the command line, or gone since.
        assert_eq!(start_with(Some("x".into()), "arm6", &robots, "amr"), "x");
        assert_eq!(start_with(None, "gone", &robots, "amr"), "amr");
        assert_eq!(start_with(None, "", &robots, "amr"), "amr");
    }
}
