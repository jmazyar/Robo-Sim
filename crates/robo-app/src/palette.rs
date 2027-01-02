//! Find an action: Ctrl+K, or Help > Find an action…. A word, such as "map"
//! or "pose", lists every menu entry that has it, with where it is in the
//! menus. Those that cannot be used now are greyed out and say why.
//!
//! The menus are made from the same table, and do what [`run`] does, so
//! the two cannot drift apart. Closed, the search costs nothing; open, it
//! searches again only when the text changes.

use crate::library::{Theme, label};
use crate::panel::{Menus, NOT_EDITING, NOT_PAUSED, NOT_REAL, SCENE_CHANGED};
use crate::projects::Ask;
use crate::real::Purpose;
use bevy::prelude::*;
use bevy_egui::egui;
use robo_models::export::Format;
use std::borrow::Cow;

/// Something a menu entry does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    OpenProject,
    Save,
    SaveAs,
    Import,
    Export(Format),
    DataFolder,
    Reload,
    Settings,
    Quit,
    /// The robot of the scene, by its place in the list, that the windows
    /// and the drive pad act on.
    ActOn(usize),
    /// Another robot in this scene, by its place in the data folder.
    AddRobot(usize),
    /// Another robot model in place of this one, by its place in the data
    /// folder.
    UseRobot(usize),
    GetRobots,
    Put,
    Pad,
    Arm,
    Poses,
    ChooseSensors,
    /// The Mount window: everything fitted to the robot, in one tree.
    Mount,
    Properties,
    Faults,
    /// Another scene, by its place in the data folder.
    UseScene(usize),
    Scenes,
    SceneEditor,
    AddModel,
    FloorPlan,
    Navigation,
    Mark,
    Send,
    MapScene,
    MapReal,
    ByHand,
    Replay,
    Runs,
    Graphs,
    Sensors,
    Program,
    Missions,
    Voice,
    Terminal,
    Python,
    AiSettings,
    Pause,
    Step,
    /// The speed of the time, in tenths.
    Speed(u8),
    StartAgain,
    Stop,
    Connect,
    RunReal,
    ReadRobot,
    Disconnect,
    Displays,
    Laser,
    Map,
    Path,
    Frames,
    Costmaps,
    Grid,
    Coverage,
    Reach,
    ZoomToRobot,
    Follow,
    SidePanel,
    Toolbar,
    Style(Theme),
    /// Shows or hides a window.
    Window(Win),
    ResetLayout,
    Find,
    Guide,
    Welcome,
    Keys,
    About,
    /// A section of the Settings window, by its name there.
    Section(&'static str),
}

/// The windows of View > Windows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Win {
    Program,
    Navigation,
    Missions,
    Graphs,
    Terminal,
    Python,
    Robots,
    Displays,
    Sensors,
    Fit,
    Rig,
    Properties,
    Voice,
    Faults,
    Poses,
    Pad,
    Arm,
    Scenes,
    Settings,
    Ai,
}

impl Win {
    /// The groups of View > Windows, in their order there.
    pub const GROUPS: [&str; 5] = ["Robot", "Tasks", "Scene and data", "Tools", "Settings"];

    /// The group of View > Windows that it is in.
    pub fn group(self) -> &'static str {
        match self {
            Win::Rig => "Robot",
            Win::Fit => "Robot",
            Win::Properties => "Robot",
            Win::Sensors => "Robot",
            Win::Poses => "Robot",
            Win::Arm => "Robot",
            Win::Pad => "Robot",
            Win::Faults => "Robot",
            Win::Navigation => "Tasks",
            Win::Program => "Tasks",
            Win::Missions => "Tasks",
            Win::Voice => "Tasks",
            Win::Scenes => "Scene and data",
            Win::Displays => "Scene and data",
            Win::Graphs => "Scene and data",
            Win::Terminal => "Tools",
            Win::Python => "Tools",
            Win::Robots => "Tools",
            Win::Settings => "Settings",
            Win::Ai => "Settings",
        }
    }

    /// As the window is titled.
    pub fn title(self) -> &'static str {
        match self {
            Win::Program => "Program",
            Win::Navigation => "Navigation",
            Win::Missions => "AI missions",
            Win::Graphs => "Graphs",
            Win::Terminal => "Terminal",
            Win::Python => "Python setup",
            Win::Robots => "Get robots",
            Win::Displays => "Displays",
            Win::Sensors => "Sensors",
            Win::Fit => "Choose sensors",
            Win::Rig => crate::rig::TITLE,
            Win::Properties => "Robot properties",
            Win::Voice => "Voice",
            Win::Faults => "Faults",
            Win::Poses => crate::body::TITLE,
            Win::Pad => "Drive pad",
            Win::Arm => "Move the arm",
            Win::Scenes => "Scenes",
            Win::Settings => "Settings",
            Win::Ai => "AI settings",
        }
    }
}

use Action as A;

/// Every menu entry: what it does, where it is in the menus, and what it
/// tells when the pointer rests on it. The menus show them in their own
/// order; the search lists them in this one.
pub const ACTIONS: &[(Action, &str, &str)] = &[
    (
        A::OpenProject,
        "File › Open project…",
        "Take up a project again: its robot, scene, program and task, and where its real \
         robot is",
    ),
    (
        A::Save,
        "File › Save",
        "Keep the robot, the scene, the program and its task, and where the real robot is, \
         in one .robosim file",
    ),
    (
        A::SaveAs,
        "File › Save as…",
        "Save the project in a new file, under another name",
    ),
    (
        A::Import,
        "File › Import…",
        "Step by step: a robot or scene file, a ROS map, or a robot on the network. A 3D \
         model for the scene: Scene > Add a 3D model…",
    ),
    (
        A::Export(Format::Gazebo),
        "File › Export › Gazebo",
        "The robot and the scene as a world for the Gazebo simulator. It goes into a new \
         folder in exports, in the data folder, with a README.txt that says how to open it.",
    ),
    (
        A::Export(Format::Mujoco),
        "File › Export › MuJoCo",
        "The robot and the scene as a file for the MuJoCo simulator. It goes into a new \
         folder in exports, in the data folder, with a README.txt that says how to open it.",
    ),
    (
        A::Export(Format::Isaac),
        "File › Export › Isaac Sim",
        "The robot and the scene for NVIDIA Isaac Sim, driven over ROS 2. It goes into a new \
         folder in exports, in the data folder, with a README.txt that says how to open it.",
    ),
    (
        A::Export(Format::Urdf),
        "File › Export › URDF",
        "URDF files for PyBullet, RViz, Webots, Isaac Sim and others. They go into a new \
         folder in exports, in the data folder, with a README.txt that says how to open them.",
    ),
    (
        A::DataFolder,
        "File › Open data folder",
        "Where your robots, scenes, maps, programs and exports are kept",
    ),
    (
        A::Reload,
        "File › Reload files",
        "Read the data folder again, after you change files in it",
    ),
    (
        A::Settings,
        "File › Settings…",
        "Style, graphics, updates, data folder and robot addresses, in one place",
    ),
    (
        A::Quit,
        "File › Quit",
        "Close Robo-Sim. It asks first when the program or the scene has changes that are \
         not saved.",
    ),
    (
        A::GetRobots,
        "Robots › Get robots…",
        "Robots from many makers, ready to use. They join the list in Choose a robot.",
    ),
    (
        A::Put,
        "Robots › Put it somewhere…",
        "Click where it is to stand, and drag the way it is to face. Hold Shift as you let go \
         to keep that from it: can it find itself?",
    ),
    (
        A::Pad,
        "Robots › Drive pad",
        "Drive it by hand, with buttons on the screen or the arrow keys",
    ),
    (
        A::Arm,
        "Robots › Move the arm",
        "Drag the arm's tip, or turn its joints, by hand",
    ),
    (A::Poses, "Robots › Poses…", crate::body::MENU_TIP),
    (
        A::ChooseSensors,
        "Robots › Choose sensors…",
        "Add or remove sensors, and drag them to where they sit on the robot",
    ),
    (
        A::Mount,
        "Robots › Mount…",
        "Everything fitted to the robot in one tree: sensors, lights, pan-tilt heads, arms, \
         tools and end-effectors. Add, move or take off any of them.",
    ),
    (
        A::Properties,
        "Robots › Robot properties…",
        "Size, speeds and where its sensors are, without editing its file",
    ),
    (
        A::Faults,
        "Robots › Faults…",
        "Make the simulated robot as imperfect as a real one: noise, drift and failures",
    ),
    (A::Scenes, "Scene › Scenes…", crate::panel::SCENES),
    (
        A::SceneEditor,
        "Scene › Scene editor…",
        "Add walls, things and places, and save the scene",
    ),
    (
        A::AddModel,
        "Scene › Add a 3D model…",
        "Put a part or a machine into the scene: an STL, OBJ or DAE file, or a part from a \
         CAD program saved as STL. You can also drop the file on the window.",
    ),
    (
        A::FloorPlan,
        "Scene › Make a scene from a floor plan…",
        "A picture of a building's plan becomes a scene: dark lines become walls",
    ),
    (
        A::Navigation,
        "Navigate › Navigation…",
        "The Route and Map tabs: a route of spots and places to go to, and the map that it \
         draws",
    ),
    (
        A::Mark,
        "Navigate › Mark spots",
        "While on, a click on the floor adds a spot to the route, in the Route tab of the \
         Navigation window. Drag from it to set the way the robot faces there. Esc stops.",
    ),
    (
        A::Send,
        "Navigate › Click to send",
        "While on, a click on the floor sends the robot there, and in the simulation a drag \
         from there sets the way it faces. Shift+click adds another stop. The right button \
         still turns the view. G or Esc stops.",
    ),
    (
        A::MapScene,
        "Navigate › Map this scene",
        "Drive around so the robot maps the place, then keep the map as a scene",
    ),
    (
        A::MapReal,
        "Navigate › Map a real place…",
        "Step by step: map a real place with the robot, and make a scene of it",
    ),
    (
        A::ByHand,
        "Navigate › Map with a lidar in your hand…",
        "Map a room with a 2D lidar, such as an RPLIDAR, carried by hand and plugged into \
         this computer: no robot needed",
    ),
    (
        A::Replay,
        "Navigate › Replay a recording…",
        "Play a ROS 2 recording of a robot, a bag, as if the robot were connected now",
    ),
    (
        A::Runs,
        "Navigate › Runs and ghost…",
        "Record what the robot does, play it back, and compare it with a ghost: the Runs tab \
         of the Navigation window",
    ),
    (
        A::Graphs,
        "Navigate › Graphs…",
        "Live graphs of what the robot does: its speed, heading and joints",
    ),
    (
        A::Sensors,
        "Navigate › Sensors…",
        "See what its sensors sense now: camera pictures, depth and 3D points",
    ),
    (
        A::Program,
        "Program › Program…",
        "Tell it what to do: in plain words, or write or record a Python program",
    ),
    (
        A::Missions,
        "Program › AI missions…",
        "The robot plans a task in steps and does it, with photos and tests",
    ),
    (
        A::Voice,
        "Program › Voice…",
        "Speak to the robot, and what to install for it",
    ),
    (
        A::Terminal,
        "Program › Terminal…",
        "Run commands, such as pip install, with the chosen Python",
    ),
    (
        A::Python,
        "Program › Python setup…",
        "Robo-Sim's own Python, its extras, or this computer's Python",
    ),
    (
        A::AiSettings,
        "Program › AI settings…",
        "Which AI writes programs, answers about runs and drives: a service on the internet, \
         or a model on this computer",
    ),
    (
        A::Pause,
        "Simulation › Pause or continue",
        "Stop the time, to look closely, or let it run again",
    ),
    (
        A::Step,
        "Simulation › Step 0.05 s",
        "One small step of 0.05 seconds, while paused",
    ),
    (
        A::Speed(5),
        "Simulation › Speed › 0.5x",
        "Half as fast as real time, to watch closely",
    ),
    (
        A::Speed(10),
        "Simulation › Speed › 1x",
        "As fast as real time, as a real robot would go",
    ),
    (
        A::Speed(20),
        "Simulation › Speed › 2x",
        "Twice as fast as real time, to get there sooner",
    ),
    (
        A::Speed(50),
        "Simulation › Speed › 5x",
        "Five times as fast as real time, for long runs",
    ),
    (
        A::StartAgain,
        "Simulation › Start again…",
        "Back to the start: the robot where the scene puts it, and the time at 0",
    ),
    (
        A::Stop,
        "Simulation › Stop the robot",
        "Stops the robot at once: driving, the mission and the arm",
    ),
    (
        A::Connect,
        "Real robot › Connect to a real robot…",
        "Only watch what a real robot senses. It does not drive.",
    ),
    (
        A::RunReal,
        "Real robot › Run on the real robot…",
        "Test the mission in the simulation, then let the real robot drive",
    ),
    (
        A::ReadRobot,
        "Real robot › Read from a real robot…",
        "Make a robot file from what a ROS 2 robot tells about itself",
    ),
    (
        A::Disconnect,
        "Real robot › Disconnect",
        "Back to the simulation, with the same robot and scene",
    ),
    (
        A::Displays,
        "View › Displays…",
        "What the 3D view shows, and how: each sensor's points, the map and the path, as \
         RViz lists them",
    ),
    (
        A::Laser,
        "View › Laser",
        "What the laser scanner measures, drawn around the robot",
    ),
    (
        A::Map,
        "View › Map",
        "The map that the robot makes or uses, on the floor",
    ),
    (
        A::Path,
        "View › Path",
        "The way the robot plans to go, as a line on the floor",
    ),
    (
        A::Frames,
        "View › Frames (tf)",
        "Arrows that show where each part of the robot is",
    ),
    (
        A::Costmaps,
        "View › Costmaps and plan",
        "Areas a real robot's own planner avoids, and the way it plans",
    ),
    (
        A::Grid,
        "View › Floor grid",
        "Lines every metre on the floor, to judge sizes and distances",
    ),
    (
        A::Coverage,
        "View › Sensor coverage",
        "Shows what each sensor sees, around the robot in the 3D view. Off, only the sensor \
         being moved in Choose sensors shows.",
    ),
    (A::Reach, "View › Arm reach", crate::reach::TIP),
    (
        A::ZoomToRobot,
        "View › Zoom to robot",
        "Bring the view close to the robot, wherever it is",
    ),
    (
        A::Follow,
        "View › Follow the robot",
        "The camera moves along with the robot",
    ),
    (
        A::SidePanel,
        "View › Side panel",
        "The panel on the left. Hidden, a strip with » brings it back.",
    ),
    (
        A::Toolbar,
        "View › Toolbar",
        "Buttons over the 3D view to stop, pause, move the view and send the robot",
    ),
    (
        A::Window(Win::Program),
        "View › Windows › Tasks › Program",
        "Show or hide the Program window",
    ),
    (
        A::Window(Win::Navigation),
        "View › Windows › Tasks › Navigation",
        "Show or hide the Navigation window: Route, Map and Runs",
    ),
    (
        A::Window(Win::Missions),
        "View › Windows › Tasks › AI missions",
        "Show or hide the AI missions window",
    ),
    (
        A::Window(Win::Graphs),
        "View › Windows › Scene and data › Graphs",
        "Show or hide the Graphs window",
    ),
    (
        A::Window(Win::Terminal),
        "View › Windows › Tools › Terminal",
        "Show or hide the Terminal window",
    ),
    (
        A::Window(Win::Python),
        "View › Windows › Tools › Python setup",
        "Show or hide the Python setup window",
    ),
    (
        A::Window(Win::Robots),
        "View › Windows › Tools › Get robots",
        "Show or hide the Get robots window",
    ),
    (
        A::Window(Win::Displays),
        "View › Windows › Scene and data › Displays",
        "Show or hide the Displays window",
    ),
    (
        A::Window(Win::Sensors),
        "View › Windows › Robot › Sensors",
        "Show or hide the Sensors window",
    ),
    (
        A::Window(Win::Fit),
        "View › Windows › Robot › Choose sensors",
        "Show or hide the Choose sensors window",
    ),
    (
        A::Window(Win::Rig),
        "View › Windows › Robot › Mount",
        "Show or hide the Mount window",
    ),
    (
        A::Window(Win::Properties),
        "View › Windows › Robot › Robot properties",
        "Show or hide the Robot properties window",
    ),
    (
        A::Window(Win::Voice),
        "View › Windows › Tasks › Voice",
        "Show or hide the Voice window",
    ),
    (
        A::Window(Win::Faults),
        "View › Windows › Robot › Faults",
        "Show or hide the Faults window",
    ),
    (
        A::Window(Win::Poses),
        "View › Windows › Robot › Poses",
        "Show or hide the Poses window",
    ),
    (
        A::Window(Win::Pad),
        "View › Windows › Robot › Drive pad",
        "Show or hide the Drive pad",
    ),
    (
        A::Window(Win::Arm),
        "View › Windows › Robot › Move the arm",
        "Show or hide the Move the arm window",
    ),
    (
        A::Window(Win::Scenes),
        "View › Windows › Scene and data › Scenes",
        "Show or hide the Scenes window",
    ),
    (
        A::Window(Win::Settings),
        "View › Windows › Settings › Settings",
        "Show or hide the Settings window",
    ),
    (
        A::Window(Win::Ai),
        "View › Windows › Settings › AI settings",
        "Show or hide the AI settings window",
    ),
    (
        A::ResetLayout,
        "View › Windows › Reset layout",
        "Programs, navigation, graphs and the terminal go below the 3D view again, and the \
         other windows float",
    ),
    (
        A::Find,
        "Help › Find an action…",
        "Type a word, such as map or pose, to find every menu entry that has it",
    ),
    (
        A::Guide,
        "Help › User guide",
        "How to use everything, on the project's page",
    ),
    (
        A::Welcome,
        "Help › Welcome",
        "The first steps: drive a robot, move an arm, fly a drone, and more",
    ),
    (
        A::Keys,
        "Help › Keyboard shortcuts",
        "Every key and mouse button, and what it does, in one list",
    ),
    (
        A::About,
        "Help › About Robo-Sim",
        "Who made it and with what, its version and updates, and how fast it runs",
    ),
    (
        A::Section("Look"),
        "Settings › Look",
        "The style of the menus and windows, the text size (UI scale), how much the 3D view \
         draws, and the battery saver: a frame-rate limit",
    ),
    (
        A::Section("Camera"),
        "Settings › Camera",
        "How the 3D camera answers the mouse: invert up and down or the zoom wheel, and how \
         fast it turns, moves and zooms",
    ),
    (
        A::Section("Units"),
        "Settings › Units",
        "How the app shows angles, and how its fields take them",
    ),
    (
        A::Section("AI"),
        "Settings › AI",
        "Which AI writes programs, answers about runs and drives, and its key",
    ),
    (
        A::Section("Python"),
        "Settings › Python",
        "Which Python runs programs, the AI and listening",
    ),
    (
        A::Section("Recording"),
        "Settings › Recording",
        "Record every run, the longest recording, and saving programs by themselves (autosave)",
    ),
    (
        A::Section("Real robots"),
        "Settings › Real robots",
        "The address kept for each real robot, and the name its topics begin with",
    ),
    (
        A::Section("Start"),
        "Settings › Start",
        "The welcome window, and the robots and scenes used last",
    ),
    (
        A::Section("Updates"),
        "Settings › Updates",
        "Whether the app asks for a newer version when it starts",
    ),
    (
        A::Section("Data folder"),
        "Settings › Data folder",
        "Where your robots, scenes, maps, programs and these settings are kept",
    ),
    (
        A::Section("Reset"),
        "Settings › Reset",
        "Put the settings back as they were when the app was new, or start fresh: \
         everything moves into a backup folder and the app starts as on its first day.",
    ),
];

/// Where the Settings window finds the section asked for, as a `&'static
/// str` in egui's temporary data, by [`Action::Section`].
pub const SECTION: &str = "settings section";

/// What the robot list of the Robots menu does.
pub const ACT_ON: &str = "The robot that the Drive pad, Move the arm, Poses, Choose sensors, \
                          Mount, Robot properties and Faults act on. Also at the top of the \
                          side panel, and on the toolbar.";
const SWAP: &str = "Another robot model in place of this one, in this scene";
const USE_SCENE: &str = "Another scene, with the same robot";

/// Why an entry cannot be used now.
const NOT_CONNECTED: &str = "No real robot is connected";
const ONLY_WATCHES: &str = "It only watches the real robot, and does not drive it";
const ARM_STAYS: &str = "An arm stays where the scene puts it";
const ARM_ROUTE: &str = "An arm's route has no spots: its stops are where it stands";
const ARM_MAPS: &str = "An arm does not drive around to map";
const NO_LASER: &str = "It needs a laser scanner, a 3D lidar, or a depth camera used as a \
                        scanner to map. Add one in Robots > Choose sensors…";
const NO_ARM: &str = "For robot arms, and robots that carry one, which Robot properties… can \
                      add. Others have the Drive pad.";
const PAD_ARM: &str = "For robots that drive. An arm has Move the arm.";
const SHOP_BUSY: &str = "Wait until Get robots has finished";
const EDITOR_OPEN: &str = "The scene editor is open already";
const ONE_ROBOT: &str = "The scene has one robot. Robots > Add a robot here adds more.";

/// The entry of the table for this action, if it has one. The robots and
/// scenes of the data folder, and the styles, have none: their lists change.
pub fn entry(action: Action) -> Option<&'static (Action, &'static str, &'static str)> {
    ACTIONS.iter().find(|(a, ..)| *a == action)
}

/// What the entry tells when the pointer rests on it.
pub fn hover(action: Action) -> &'static str {
    match action {
        A::ActOn(_) => ACT_ON,
        A::AddRobot(_) => crate::crew::ADD_ROBOT,
        A::UseRobot(_) => SWAP,
        A::UseScene(_) => USE_SCENE,
        A::Style(theme) => theme.hint(),
        _ => entry(action).map_or("", |(_, _, hover)| *hover),
    }
}

/// The key that does the same, as the menus show it.
pub fn key(action: Action) -> &'static str {
    match action {
        A::OpenProject => ctrl!("O"),
        A::Save => ctrl!("S"),
        A::Settings => ctrl!(","),
        A::Pause => "P",
        A::Step => ".",
        A::StartAgain => "R, F5",
        A::Stop => "Space",
        A::Follow => "F",
        A::Send => "G",
        A::Find => ctrl!("K"),
        A::Guide => "F1",
        _ => "",
    }
}

/// The entry's name in its menu: the end of its path, or what it does now.
pub fn text(action: Action, path: &'static str, m: &Menus<'_, '_>) -> &'static str {
    match action {
        A::Pause if m.session.paused => "Continue",
        A::Pause => "Pause",
        A::Put if m.options.place_robot => "Click where, drag the way it faces",
        _ => path.rsplit(" › ").next().unwrap_or(path),
    }
}

/// One of a list, of which one is chosen, rather than something on or off.
pub fn is_choice(action: Action) -> bool {
    matches!(
        action,
        A::Speed(_) | A::Style(_) | A::ActOn(_) | A::UseRobot(_) | A::UseScene(_)
    )
}

/// Why the entry cannot be used now, if it cannot.
pub fn why_not(action: Action, m: &Menus<'_, '_>) -> Option<&'static str> {
    let session = &*m.session;
    let real = session.is_real().then_some(NOT_REAL);
    let editing = m.editor.open.then_some(NOT_EDITING);
    // For what changes the robot, the scene, the project or the time.
    let free = real.or(editing);
    let arm = session.is_arm();
    let watching = (!session.can_move()).then_some(ONLY_WATCHES);
    match action {
        A::OpenProject | A::Save | A::SaveAs | A::UseRobot(_) => free,
        A::Pause | A::Speed(_) | A::StartAgain => free,
        A::Export(_) => m.shop.busy().then_some(SHOP_BUSY),
        A::ActOn(_) => (session.names.len() < 2).then_some(ONE_ROBOT),
        A::AddRobot(_) => crate::crew::cannot_add(session, &*m.options, m.editor.open),
        A::Put => free.or(arm.then_some(ARM_STAYS)),
        A::Pad if arm => Some(PAD_ARM),
        A::Pad | A::Send => editing.or(watching),
        A::Arm | A::Reach => (!session.has_arm()).then_some(NO_ARM),
        A::Poses => crate::body::why_not(&session.cfg),
        A::ChooseSensors | A::Mount | A::Properties | A::Faults => real,
        A::ReadRobot | A::AddModel | A::FloorPlan => real,
        A::UseScene(_) => free.or(m.options.edited.is_some().then_some(SCENE_CHANGED)),
        A::SceneEditor => real.or(m.editor.open.then_some(EDITOR_OPEN)),
        A::Mark => editing.or(arm.then_some(ARM_ROUTE)),
        A::MapScene if arm => Some(ARM_MAPS),
        A::MapScene if session.cfg.lidar().is_none() => Some(NO_LASER),
        A::MapScene | A::MapReal | A::ByHand | A::Replay => editing,
        A::Connect | A::RunReal => editing,
        A::Step => free.or((!session.paused).then_some(NOT_PAUSED)),
        A::Disconnect => real.is_none().then_some(NOT_CONNECTED),
        // An open window can always be closed.
        A::Window(w) if is_open(w, m) => None,
        A::Window(Win::Fit | Win::Rig | Win::Properties | Win::Faults) => real,
        A::Window(Win::Poses) => why_not(A::Poses, m),
        A::Window(Win::Pad) => why_not(A::Pad, m),
        A::Window(Win::Arm) => why_not(A::Arm, m),
        _ => None,
    }
}

/// Whether what the entry shows or does is on now, for entries that are
/// on or off, or chosen from a list.
pub fn state(action: Action, m: &Menus<'_, '_>) -> Option<bool> {
    let show = &*m.show;
    let on = match action {
        A::ActOn(i) => m.session.chosen() == i,
        A::Pad => show.pad,
        A::Arm => show.arm,
        A::Mark => m.route.marking,
        A::Send => show.click_to_send,
        A::Speed(tenths) => m.session.pace == pace(tenths),
        A::Laser => show.laser,
        A::Map => show.map,
        A::Path => show.path,
        A::Frames => show.frames,
        A::Costmaps => show.costmaps,
        A::Grid => show.grid,
        A::Coverage => show.coverage,
        A::Reach => show.reach,
        A::Follow => show.follow,
        A::SidePanel => !m.files.1.panel_hidden,
        A::Toolbar => show.toolbar,
        A::Style(theme) => m.files.1.theme == theme,
        A::Window(w) => is_open(w, m),
        _ => return None,
    };
    Some(on)
}

/// The speed of the time, from tenths.
fn pace(tenths: u8) -> f64 {
    f64::from(tenths) / 10.0
}

/// Whether the window is open.
fn is_open(w: Win, m: &Menus<'_, '_>) -> bool {
    let show = &*m.show;
    match w {
        Win::Program => show.program,
        Win::Navigation => show.navigation,
        Win::Missions => show.missions,
        Win::Graphs => m.graphs.open,
        Win::Terminal => show.terminal,
        Win::Python => show.python,
        Win::Robots => m.shop.open,
        Win::Displays => show.displays,
        Win::Sensors => show.sensors,
        Win::Fit => show.fit,
        Win::Rig => show.rig,
        Win::Properties => show.properties,
        Win::Voice => m.voice.open,
        Win::Faults => show.faults,
        Win::Poses => show.body,
        Win::Pad => show.pad,
        Win::Arm => show.arm,
        Win::Scenes => show.scenes,
        Win::Settings => show.settings,
        Win::Ai => show.ai,
    }
}

/// What shows or hides the window.
fn flag<'m>(w: Win, m: &'m mut Menus<'_, '_>) -> &'m mut bool {
    let show = &mut *m.show;
    match w {
        Win::Program => &mut show.program,
        Win::Navigation => &mut show.navigation,
        Win::Missions => &mut show.missions,
        Win::Graphs => &mut m.graphs.open,
        Win::Terminal => &mut show.terminal,
        Win::Python => &mut show.python,
        Win::Robots => &mut m.shop.open,
        Win::Displays => &mut show.displays,
        Win::Sensors => &mut show.sensors,
        Win::Fit => &mut show.fit,
        Win::Rig => &mut show.rig,
        Win::Properties => &mut show.properties,
        Win::Voice => &mut m.voice.open,
        Win::Faults => &mut show.faults,
        Win::Poses => &mut show.body,
        Win::Pad => &mut show.pad,
        Win::Arm => &mut show.arm,
        Win::Scenes => &mut show.scenes,
        Win::Settings => &mut show.settings,
        Win::Ai => &mut show.ai,
    }
}

/// Brings the window of this title to the front, as it opens.
fn front(ctx: &egui::Context, title: &'static str) {
    crate::dock::bring_to_front(ctx, title);
}

/// Does what the entry does, from a menu or from the search. The options
/// count as changed only when it writes them.
pub fn run(action: Action, m: &mut Menus<'_, '_>, ctx: &egui::Context) {
    match action {
        A::OpenProject => m.show.project = Some(Ask::Open),
        A::Save => m.show.project = Some(Ask::Save),
        A::SaveAs => m.show.project = Some(Ask::SaveAs),
        A::Import => {
            m.importer.open = true;
            front(ctx, "Import");
        }
        A::Export(format) => m.shop.export(m.options, m.files, format),
        A::DataFolder => crate::update::open_page(&m.files.0.folder().to_string_lossy()),
        A::Reload => m.files.0.refresh(),
        A::Settings => {
            m.show.settings = true;
            front(ctx, "Settings");
        }
        // It asks first when something is not saved.
        A::Quit => m.show.quit = true,
        A::ActOn(i) => {
            if i < m.session.names.len() {
                m.session.choose(i);
            }
        }
        A::AddRobot(i) => {
            if let Some(file) = m.files.0.robots.get(i).cloned() {
                m.options.add_robot = Some(file);
                // The next click is for the robot only.
                m.options.place_robot = false;
            }
        }
        A::UseRobot(i) => {
            if let Some(file) = m.files.0.robots.get(i).cloned() {
                crate::panel::use_robot(file, m.session, m.options, &m.files.0);
                crate::panel::remember(m.files, m.options);
            }
        }
        A::GetRobots => open(Win::Robots, m, ctx),
        A::Put => m.options.place_robot = !m.options.place_robot,
        A::Pad => m.show.pad = !m.show.pad,
        A::Arm => m.show.arm = !m.show.arm,
        A::Poses => open(Win::Poses, m, ctx),
        A::ChooseSensors => {
            // Its sensors' coverage shows; the toolbar button hides it.
            m.show.coverage = true;
            open(Win::Fit, m, ctx);
        }
        A::Mount => open(Win::Rig, m, ctx),
        A::Properties => open(Win::Properties, m, ctx),
        A::Faults => open(Win::Faults, m, ctx),
        A::UseScene(i) => {
            if let Some(file) = m.files.0.scenes.get(i).cloned() {
                let robot = m.options.robot.clone();
                let pair = crate::panel::use_pair(robot, file, m.session, m.options, m.files);
                if let Err(e) = pair {
                    m.session.error = Some(format!("{e:#}"));
                }
            }
        }
        A::Scenes => open(Win::Scenes, m, ctx),
        A::SceneEditor => m.editor.start(m.session, m.options),
        A::AddModel => {
            m.editor.add_model(m.session, m.options);
            front(ctx, "Add a 3D model");
        }
        A::FloorPlan => m.importer.floor_plan(),
        A::Navigation => open(Win::Navigation, m, ctx),
        // The Route tab shows the spots as they are added.
        A::Mark => {
            m.route.marking = !m.route.marking;
            if m.route.marking {
                m.show.click_to_send = false;
                if m.options.place_robot {
                    m.options.place_robot = false;
                }
                m.show.navigation = true;
            }
        }
        A::Send => {
            m.show.click_to_send = !m.show.click_to_send;
            if m.show.click_to_send && m.route.marking {
                m.route.marking = false;
            }
        }
        A::MapScene => {
            m.show.map = true;
            m.show.laser = true;
            m.show.open_map = true;
            open(Win::Navigation, m, ctx);
        }
        // The Map tab of the Navigation window, at its steps.
        A::MapReal => {
            m.show.mapping = true;
            open(Win::Navigation, m, ctx);
        }
        A::ByHand => crate::feeds::open(ctx, crate::feeds::Which::Lidar),
        A::Replay => crate::feeds::open(ctx, crate::feeds::Which::Replay),
        // The Runs tab of the Navigation window.
        A::Runs => {
            m.show.runs = true;
            open(Win::Navigation, m, ctx);
        }
        A::Graphs => open(Win::Graphs, m, ctx),
        A::Sensors => open(Win::Sensors, m, ctx),
        A::Program => open(Win::Program, m, ctx),
        A::Missions => open(Win::Missions, m, ctx),
        A::Voice => open(Win::Voice, m, ctx),
        A::Terminal => open(Win::Terminal, m, ctx),
        A::Python => open(Win::Python, m, ctx),
        A::AiSettings => open(Win::Ai, m, ctx),
        A::Pause => m.session.paused = !m.session.paused,
        A::Step => m.session.step(),
        A::Speed(tenths) => m.session.pace = pace(tenths),
        // It asks first, as the keys do.
        A::StartAgain => m.show.restart = true,
        A::Stop => m.session.stop_now(),
        A::Connect => {
            m.real.show(Purpose::Watch);
            front(ctx, "real robot");
        }
        A::RunReal => {
            m.real.show(Purpose::Drive);
            front(ctx, "real robot");
        }
        A::ReadRobot => {
            m.importer.read_robot();
            front(ctx, "Import");
        }
        A::Disconnect => crate::restart(m.session, m.options),
        A::Displays => open(Win::Displays, m, ctx),
        A::Laser => m.show.laser = !m.show.laser,
        A::Map => m.show.map = !m.show.map,
        A::Path => m.show.path = !m.show.path,
        A::Frames => m.show.frames = !m.show.frames,
        A::Costmaps => m.show.costmaps = !m.show.costmaps,
        A::Grid => m.show.grid = !m.show.grid,
        A::Coverage => m.show.coverage = !m.show.coverage,
        A::Reach => m.show.reach = !m.show.reach,
        A::ZoomToRobot => m.options.look = true,
        A::Follow => m.show.follow = !m.show.follow,
        A::SidePanel => {
            m.files.1.panel_hidden = !m.files.1.panel_hidden;
            m.files.0.save_settings(&m.files.1);
        }
        A::Toolbar => m.show.toolbar = !m.show.toolbar,
        A::Style(theme) => {
            m.files.1.theme = theme;
            m.files.0.save_settings(&m.files.1);
            crate::theme::set_theme(ctx, theme);
        }
        A::Window(w) => {
            let shown = flag(w, m);
            *shown = !*shown;
            if *shown {
                front(ctx, w.title());
            }
        }
        A::ResetLayout => crate::dock::reset_layout(),
        A::Find => m.find = true,
        A::Guide => crate::update::open_page(crate::GUIDE),
        A::Welcome => {
            m.show.welcome = true;
            front(ctx, "Welcome to Robo-Sim");
        }
        A::Keys => {
            m.show.keys = true;
            front(ctx, "Keyboard shortcuts");
        }
        A::About => {
            m.show.about = true;
            front(ctx, "About Robo-Sim");
        }
        A::Section(name) => {
            ctx.data_mut(|d| d.insert_temp(egui::Id::new(SECTION), name));
            open(Win::Settings, m, ctx);
        }
    }
}

/// Opens the window, and brings it to the front.
fn open(w: Win, m: &mut Menus<'_, '_>, ctx: &egui::Context) {
    *flag(w, m) = true;
    front(ctx, w.title());
}

/// The search, while it is open: what was typed, and what it found.
#[derive(Resource, Default)]
pub struct Palette {
    open: bool,
    text: String,
    found: Vec<Found>,
    /// The row that Enter runs, which Up and Down move.
    chosen: usize,
    /// The search is to be made again: it has just opened.
    stale: bool,
}

/// A row of the search.
struct Found {
    action: Action,
    path: Cow<'static, str>,
}

/// How wide the search is, how high a row, and how high the list at most.
const WIDTH: f32 = 480.0;
const ROW: f32 = 40.0;
const MOST_HEIGHT: f32 = 400.0;
const HINT: &str = "Type a word, such as map, pose or sensor";
const NOTHING: &str = "Nothing has that. Try a shorter word.";
const HOW: &str = "Up and Down choose, Enter does it, Esc closes.";

impl Palette {
    pub fn is_open(&self) -> bool {
        self.open
    }

    /// Opens it, empty, or closes it when it is open: Ctrl+K.
    pub fn toggle(&mut self) {
        if self.open {
            self.close();
        } else {
            self.open_now();
        }
    }

    /// Opens it, empty: Help > Find an action….
    pub fn open_now(&mut self) {
        self.open = true;
        self.stale = true;
    }

    fn close(&mut self) {
        self.open = false;
        self.text.clear();
        self.found.clear();
        self.chosen = 0;
    }

    /// Finds the entries that have every word typed, in any case: those
    /// whose path has them first, then the robots and scenes of the data
    /// folder and the styles, then those that only tell of them. With
    /// nothing typed, every entry of the table.
    fn find(&mut self, m: &Menus<'_, '_>) {
        self.found.clear();
        self.chosen = 0;
        let words = self.text.to_lowercase();
        let words: Vec<&str> = words.split_whitespace().collect();
        let fits = |text: &str| {
            let text = text.to_lowercase();
            words.iter().all(|word| text.contains(word))
        };
        for &(action, path, _) in ACTIONS {
            if fits(path) {
                let path = Cow::Borrowed(path);
                self.found.push(Found { action, path });
            }
        }
        if words.is_empty() {
            return;
        }
        let mut more = |action: Action, path: String| {
            if fits(&path) {
                let path = Cow::Owned(path);
                self.found.push(Found { action, path });
            }
        };
        let names = &m.session.names;
        if names.len() > 1 {
            for (i, name) in names.iter().enumerate() {
                let path = format!("Robots › Choose robot to act on › {name}");
                more(A::ActOn(i), path);
            }
        }
        for (i, file) in m.files.0.robots.iter().enumerate() {
            let name = label(file);
            let path = format!("Robots › Add a robot here › {name}");
            more(A::AddRobot(i), path);
            let path = format!("Robots › Choose a robot › {name}");
            more(A::UseRobot(i), path);
        }
        for (i, file) in m.files.0.scenes.iter().enumerate() {
            let name = label(file);
            let path = format!("Scene › Choose a scene › {name}");
            more(A::UseScene(i), path);
        }
        for theme in Theme::ALL {
            let path = format!("View › Style › {}", theme.name());
            more(A::Style(theme), path);
        }
        for &(action, path, _) in ACTIONS {
            if !fits(path) && fits(hover(action)) {
                let path = Cow::Borrowed(path);
                self.found.push(Found { action, path });
            }
        }
    }
}

/// The search, in the middle at the top, while it is open. Returns the
/// entry chosen, with a click or Enter, which closes it.
pub fn window(ctx: &egui::Context, palette: &mut Palette, m: &Menus<'_, '_>) -> Option<Action> {
    if palette.stale {
        palette.stale = false;
        palette.find(m);
    }
    // Before the text box, which would take them.
    let key = |key| ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, key));
    if key(egui::Key::Escape) {
        palette.close();
        return None;
    }
    let mut moved = false;
    if key(egui::Key::ArrowDown) && palette.chosen + 1 < palette.found.len() {
        palette.chosen += 1;
        moved = true;
    }
    if key(egui::Key::ArrowUp) && palette.chosen > 0 {
        palette.chosen -= 1;
        moved = true;
    }
    let enter = key(egui::Key::Enter);
    let mut chosen = None;
    let mut open = true;
    egui::Window::new("Find an action")
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_TOP, [0.0, 70.0])
        .default_width(WIDTH)
        .show(ctx, |ui| {
            ui.set_width(WIDTH);
            let field = egui::TextEdit::singleline(&mut palette.text)
                .hint_text(HINT)
                .desired_width(f32::INFINITY);
            let field = ui.add(field);
            crate::text_menu::menu(&field, true);
            field.request_focus();
            if field.changed() {
                palette.find(m);
            }
            ui.weak(HOW);
            if palette.found.is_empty() {
                ui.label(NOTHING);
                return;
            }
            let step = ROW + ui.spacing().item_spacing.y;
            let mut list = egui::ScrollArea::vertical()
                .max_height(MOST_HEIGHT)
                .auto_shrink([false, true]);
            if moved {
                // A few rows above the chosen one stay in sight.
                let above = palette.chosen.saturating_sub(3) as f32;
                list = list.vertical_scroll_offset(above * step);
            }
            let count = palette.found.len();
            list.show_rows(ui, ROW, count, |ui, rows| {
                for i in rows {
                    let found = &palette.found[i];
                    let why = why_not(found.action, m);
                    let on = state(found.action, m);
                    let clicked = row(ui, found, why, on, i == palette.chosen);
                    if clicked && why.is_none() {
                        chosen = Some(found.action);
                    }
                }
            });
        });
    if enter
        && let Some(found) = palette.found.get(palette.chosen)
        && why_not(found.action, m).is_none()
    {
        chosen = Some(found.action);
    }
    if !open || chosen.is_some() {
        palette.close();
    }
    chosen
}

/// One row of the search: where the entry is in the menus and its key, and
/// below what it does, or why it cannot be used now. Returns whether it was
/// clicked.
fn row(
    ui: &mut egui::Ui,
    found: &Found,
    why: Option<&str>,
    on: Option<bool>,
    chosen: bool,
) -> bool {
    let size = egui::vec2(ui.available_width(), ROW);
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
    let visuals = ui.visuals();
    if chosen || response.hovered() {
        let fill = visuals.selection.bg_fill.gamma_multiply(0.5);
        ui.painter()
            .rect_filled(rect, egui::CornerRadius::same(4), fill);
    }
    let weak = visuals.weak_text_color();
    let strong = if why.is_some() {
        weak
    } else {
        visuals.strong_text_color()
    };
    let inside = rect.shrink2(egui::vec2(8.0, 3.0));
    let painter = ui.painter_at(inside);
    let big = egui::FontId::proportional(14.0);
    let small = egui::FontId::proportional(12.0);
    let (top_left, top_right) = (egui::Align2::LEFT_TOP, egui::Align2::RIGHT_TOP);
    let below = inside.left_top() + egui::vec2(0.0, 19.0);
    let tells = why.unwrap_or(hover(found.action));
    painter.text(inside.left_top(), top_left, &found.path, big, strong);
    painter.text(below, top_left, tells, small.clone(), weak);
    let right = match on {
        Some(true) if is_choice(found.action) => "✓",
        Some(true) => "on",
        Some(false) if !is_choice(found.action) => "off",
        _ => key(found.action),
    };
    painter.text(inside.right_top(), top_right, right, small, weak);
    response.on_hover_text(tells).clicked()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_entry_has_one_place_in_the_menus() {
        let menus = [
            "File",
            "Robots",
            "Scene",
            "Navigate",
            "Program",
            "Simulation",
            "Real robot",
            "View",
            "Help",
            "Settings",
        ];
        for (i, (action, path, hover)) in ACTIONS.iter().enumerate() {
            let menu = path.split(" › ").next().unwrap_or_default();
            assert!(menus.contains(&menu), "{path} is in no menu");
            assert!(!hover.is_empty(), "{path} tells nothing");
            let rest = &ACTIONS[i + 1..];
            let twice = rest.iter().any(|(a, p, _)| a == action || p == path);
            assert!(!twice, "{path} is in the table twice");
        }
    }

    /// Every window is in one of the groups of View > Windows, and its entry
    /// says so.
    #[test]
    fn windows_are_in_their_groups() {
        for (action, path, _) in ACTIONS {
            if let A::Window(w) = action {
                assert!(Win::GROUPS.contains(&w.group()), "{path}");
                let group = format!("View › Windows › {} › ", w.group());
                assert!(path.starts_with(&group), "{path}");
            }
        }
    }

    #[test]
    fn windows_and_exports_are_named_as_they_are_titled() {
        for (action, path, _) in ACTIONS {
            let name = path.rsplit(" › ").next().unwrap_or_default();
            match action {
                A::Window(w) => assert_eq!(w.title(), name),
                A::Export(format) => assert_eq!(format.name(), name),
                _ => {}
            }
        }
        for format in Format::ALL {
            assert!(entry(A::Export(format)).is_some(), "{}", format.name());
        }
    }

    #[test]
    fn the_keys_are_on_their_entries() {
        for action in [A::OpenProject, A::Save, A::Settings, A::Find, A::Guide] {
            assert!(entry(action).is_some() && !key(action).is_empty());
        }
        assert_eq!(pace(5), 0.5);
        assert_eq!(pace(50), 5.0);
    }
}
