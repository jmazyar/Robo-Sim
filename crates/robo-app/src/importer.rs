//! The import wizard: robots and scenes from other simulators, maps that ROS
//! robots drew, and a robot made from what a ROS 2 robot tells about itself.

use crate::Options;
use crate::editor::Editor;
use crate::library::{id, label};
use crate::panel::{Files, MENU_HEIGHT, PANEL_WIDTH, green, orange, red};
use crate::real::RealWindow;
use crate::session::Session;
use crate::shop::{Made, Shop, import_map, is_map};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::RichText;
use robo_link::{Address, Offer};
use robo_models::import::world;
use robo_models::library::{self, Kind};
use robo_msgs::{Connection, Topics};
use std::path::{Path, PathBuf};
use std::time::Duration;

/// Where an import comes from.
#[derive(Clone, Copy, PartialEq)]
enum Source {
    Robot,
    Scene,
    Map,
    /// A ROS 2 robot, over the network.
    Network,
    /// A 3D model for the scene, which the scene editor adds.
    Model,
}

#[derive(Resource)]
pub struct Importer {
    pub open: bool,
    /// The page that the window shows, from 0.
    page: usize,
    source: Source,
    kind: Kind,
    /// Files that fit, from the folders where downloads usually land.
    found: Option<Vec<PathBuf>>,
    address: String,
    namespace: String,
    /// It listens to a robot, and goes on when the robot has answered.
    waiting: bool,
}

impl Default for Importer {
    fn default() -> Self {
        Self {
            open: false,
            page: 0,
            source: Source::Robot,
            kind: Kind::Mobile,
            found: None,
            address: String::new(),
            namespace: String::new(),
            waiting: false,
        }
    }
}

impl Importer {
    /// Opens the wizard where it listens to a ROS 2 robot.
    pub fn read_robot(&mut self) {
        self.source = Source::Network;
        self.page = 1;
        self.open = true;
    }
}

const PAGES: [&str; 4] = ["Where from", "Find it", "Check", "Done"];

#[allow(clippy::too_many_arguments)] // one for each thing an import changes
pub fn window(
    mut contexts: EguiContexts,
    mut this: ResMut<Importer>,
    mut shop: ResMut<Shop>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    mut files: ResMut<Files>,
    mut real: ResMut<RealWindow>,
    mut editor: ResMut<Editor>,
) -> Result {
    if !this.open {
        return Ok(());
    }
    if this.waiting && !shop.busy() {
        this.waiting = false;
        if let Some(told) = &shop.told {
            this.kind = guess(&told.offers);
            this.page = 2;
        }
    }
    let ctx = contexts.ctx_mut()?;
    let mut open = true;
    egui::Window::new("Import")
        .open(&mut open)
        .resizable(false)
        .default_pos([PANEL_WIDTH + 40.0, MENU_HEIGHT + 80.0])
        .default_width(460.0)
        .show(ctx, |ui| {
            ui.set_width(460.0);
            // The pages so far. A click goes back to one.
            ui.horizontal(|ui| {
                for (i, name) in PAGES.iter().enumerate() {
                    let text = format!("{} {name}", i + 1);
                    if ui.selectable_label(this.page == i, text).clicked() && i <= this.page {
                        this.page = i;
                    }
                }
            });
            ui.separator();
            let page = this.page;
            match page {
                0 => source(ui, &mut this, &mut editor, &mut session, &mut options),
                1 => find(ui, &mut this, &mut shop),
                2 => check(
                    ui,
                    &mut this,
                    &mut shop,
                    &mut session,
                    &mut options,
                    &mut files,
                ),
                _ => done(ui, &mut this, &shop, &mut files, &mut real),
            }
        });
    // The pages may have closed it too.
    this.open &= open;
    Ok(())
}

// ------------------------------------------------------------ 1: where from

fn source(
    ui: &mut egui::Ui,
    this: &mut Importer,
    editor: &mut Editor,
    session: &mut Session,
    options: &mut Options,
) {
    let choices = [
        (
            Source::Robot,
            "A robot from another simulator",
            "Gazebo and ROS (URDF, xacro or SDF) or MuJoCo (MJCF). From Isaac Sim, Webots, Unity or CoppeliaSim, export the robot as URDF first.",
        ),
        (
            Source::Scene,
            "A place from another simulator",
            "A Gazebo world (SDF) or a MuJoCo scene (MJCF) becomes a scene, with its walls, tables and boxes.",
        ),
        (
            Source::Map,
            "A map that a ROS robot drew",
            "The .yaml file of map_server, slam_toolbox or Cartographer, with its picture beside it. It becomes a scene with walls where the map is occupied.",
        ),
        (
            Source::Network,
            "A real ROS 2 robot",
            "Listens to the robot for a few seconds: its shape and joints (robot_description) and its topics become a robot file, ready to connect.",
        ),
        (
            Source::Model,
            "A 3D model for the scene (CAD part, machine)",
            "An STL, OBJ or DAE file, or a part from a CAD program saved as STL. The scene editor adds it: Scene > Add a 3D model…, or drop the file on the window.",
        ),
    ];
    for (source, title, text) in choices {
        ui.radio_value(&mut this.source, source, RichText::new(title).strong());
        ui.indent(title, |ui| ui.weak(text));
        ui.add_space(4.0);
    }
    ui.separator();
    if this.source == Source::Model {
        let real = session.is_real();
        let button = ui.add_enabled(!real, egui::Button::new("Open the scene editor"));
        let button = button.on_disabled_hover_text("Disconnect the real robot first.");
        if button.clicked() {
            editor.add_model(session, options);
            this.open = false;
        }
        return;
    }
    if ui.button("Next: Find it").clicked() {
        this.found = None;
        this.page = 1;
    }
}

// --------------------------------------------------------------- 2: find it

fn find(ui: &mut egui::Ui, this: &mut Importer, shop: &mut Shop) {
    if this.source == Source::Network {
        return listen(ui, this, shop);
    }
    ui.label("Enter the file's path, or drop the file on this window.");
    egui::CollapsingHeader::new("Where to find it").show(ui, |ui| {
        for tip in tips(this.source) {
            ui.label(format!("• {tip}"));
        }
    });
    ui.add(egui::TextEdit::singleline(&mut shop.file).desired_width(f32::INFINITY));
    let file = shop.file.trim().trim_matches('"').to_owned();
    let exists = Path::new(&file).is_file();
    if !file.is_empty() && !exists {
        ui.colored_label(orange(), "There is no file with this path.");
    }
    let next = egui::Button::new("Next: Check");
    if ui.add_enabled(exists, next).clicked() {
        this.page = 2;
    }
    ui.separator();
    let look = "Look in Downloads, Desktop and Documents";
    if this.found.is_none() && ui.button(look).clicked() {
        this.found = Some(look_around(this.source));
    }
    let mut chosen = None;
    if let Some(found) = &this.found {
        if found.is_empty() {
            ui.weak("Nothing that fits was found there.");
        }
        egui::ScrollArea::vertical()
            .max_height(240.0)
            .show(ui, |ui| {
                for path in found {
                    let name = path.file_name().unwrap_or_default().to_string_lossy();
                    let button = ui.selectable_label(false, &*name);
                    if button.on_hover_text(path.display().to_string()).clicked() {
                        chosen = Some(path.display().to_string());
                    }
                }
            });
    }
    if let Some(file) = chosen {
        shop.file = file;
        this.page = 2;
    }
}

const ROBOT_TIPS: &[&str] = &[
    "In a ROS package, the model is in the robot's description package, such as my_robot_description/urdf/my_robot.urdf.xacro.",
    "Gazebo's models are in ~/.gz/models or ~/.gazebo/models, each with a model.sdf.",
    "MuJoCo Menagerie has a folder for every robot, with its .xml file.",
    "Keep the folders around the file as they are: its 3D files are found from there. The parts whose 3D files are missing become small boxes.",
];

const SCENE_TIPS: &[&str] = &[
    "Gazebo's worlds are .world or .sdf files, often in a worlds folder of a ROS package.",
    "MuJoCo's scenes are .xml files, such as scene.xml in MuJoCo Menagerie.",
];

const MAP_TIPS: &[&str] = &[
    "A ROS robot saves its map with: ros2 run nav2_map_server map_saver_cli -f ~/map",
    "That makes map.yaml and map.pgm. Keep them in the same folder, and choose the .yaml file.",
];

/// Where files of the kind to import usually are.
fn tips(source: Source) -> &'static [&'static str] {
    match source {
        Source::Robot => ROBOT_TIPS,
        Source::Scene => SCENE_TIPS,
        Source::Map => MAP_TIPS,
        Source::Network | Source::Model => &[],
    }
}

/// The second page for a ROS 2 robot: where it is, and listening to it.
fn listen(ui: &mut egui::Ui, this: &mut Importer, shop: &mut Shop) {
    crate::real::prepare(ui, Connection::Ros2);
    let text = "Its shape comes from robot_description, which robot_state_publisher sends: start it on the robot too, as its launch file usually does.";
    ui.weak(text);
    egui::Grid::new("listen").show(ui, |ui| {
        let hint = Connection::Ros2.example();
        ui.label("Address");
        let field = egui::TextEdit::singleline(&mut this.address).hint_text(hint);
        ui.add_sized([300.0, 20.0], field);
        ui.end_row();
        ui.label("Namespace");
        let field = egui::TextEdit::singleline(&mut this.namespace).hint_text("none");
        ui.add_sized([300.0, 20.0], field);
        ui.end_row();
    });
    let button = egui::Button::new("Listen to it");
    if ui.add_enabled(!shop.busy(), button).clicked() {
        let address = this.address.trim().to_owned();
        let address = Address {
            connect: (!address.is_empty()).then_some(address),
            listen: None,
            namespace: this.namespace.trim().to_owned(),
        };
        shop.told = None;
        this.waiting = true;
        shop.start("Listening to the robot for a few seconds", move |_| {
            let told = robo_link::describe(&address, Duration::from_secs(8))?;
            Ok((Made::Told(Box::new(told)), Vec::new()))
        });
    }
    if let Some(text) = shop.progress() {
        ui.horizontal(|ui| {
            ui.spinner();
            ui.label(text);
        });
    } else if shop.failed && !shop.message.is_empty() {
        ui.colored_label(red(), &shop.message);
    }
}

/// Files of the right kind in the folders where downloads usually land.
fn look_around(source: Source) -> Vec<PathBuf> {
    let home = std::env::var_os("HOME");
    let home = home.or_else(|| std::env::var_os("USERPROFILE"));
    let Some(home) = home.map(PathBuf::from) else {
        return Vec::new();
    };
    let folders = ["Downloads", "Desktop", "Documents"];
    let mut todo: Vec<(PathBuf, u32)> = folders.iter().map(|f| (home.join(f), 0)).collect();
    let (mut found, mut seen) = (Vec::new(), 0);
    while let Some((folder, depth)) = todo.pop() {
        let Ok(entries) = std::fs::read_dir(&folder) else {
            continue;
        };
        for entry in entries.flatten() {
            seen += 1;
            let path = entry.path();
            if path.is_dir() {
                let hidden = entry.file_name().to_string_lossy().starts_with('.');
                if depth < 4 && !hidden {
                    todo.push((path, depth + 1));
                }
            } else if fits(source, &path) {
                found.push(path);
            }
        }
        // Enough to choose from, and quick.
        if seen > 20_000 || found.len() >= 200 {
            break;
        }
    }
    found.sort();
    found
}

/// Whether a file can be imported from `source`.
fn fits(source: Source, path: &Path) -> bool {
    let ext = path.extension().map(|e| e.to_string_lossy().to_lowercase());
    let inside = |w: &str| std::fs::read_to_string(path).is_ok_and(|t| t.contains(w));
    match (source, ext.as_deref().unwrap_or_default()) {
        (Source::Robot, "urdf" | "xacro") => true,
        (Source::Robot, "sdf") => !inside("<world"),
        (Source::Robot, "xml") => inside("<robot") || inside("<mujoco"),
        (Source::Scene, "world") => true,
        (Source::Scene, "sdf") => inside("<world"),
        (Source::Scene, "xml") => inside("<mujoco"),
        (Source::Map, _) => is_map(path),
        _ => false,
    }
}

// ----------------------------------------------------------------- 3: check

#[allow(clippy::too_many_arguments)]
fn check(
    ui: &mut egui::Ui,
    this: &mut Importer,
    shop: &mut Shop,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
) {
    let file = PathBuf::from(shop.file.trim().trim_matches('"'));
    let folder = files.0.folder().to_owned();
    let name = file
        .file_name()
        .unwrap_or_default()
        .to_string_lossy()
        .into_owned();
    match this.source {
        Source::Robot => {
            ui.label(format!("The robot in {name}"));
            kinds(ui, &mut this.kind);
            let button = egui::Button::new("Import it");
            if ui.add_enabled(!shop.busy(), button).clicked() {
                let kind = this.kind;
                shop.start("Importing", move |_| {
                    let robots = folder.join("robots");
                    let (robot, warnings) = library::import(&file, kind, &robots)?;
                    Ok((Made::Robot(robot), warnings))
                });
                this.page = 3;
            }
        }
        Source::Scene => {
            ui.label(format!("The place in {name} becomes a scene."));
            let button = egui::Button::new("Import it");
            if ui.add_enabled(!shop.busy(), button).clicked() {
                shop.start("Importing", move |_| {
                    let (scene, warnings) = world::import(&file, &folder.join("scenes"))?;
                    Ok((Made::Scene(scene), warnings))
                });
                this.page = 3;
            }
        }
        Source::Map => {
            ui.label(format!("The map in {name} becomes a scene."));
            let text = "Its walls stand where the map is occupied. The robot starts at the map's origin, where ROS robots usually begin their maps.";
            ui.weak(text);
            if ui.button("Make the scene").clicked() {
                let result = import_map(&file, session, options, files);
                shop.made = None;
                shop.failed = result.is_err();
                shop.message = result.err().map(|e| format!("{e:#}")).unwrap_or_default();
                this.page = 3;
            }
        }
        Source::Network => told(ui, this, shop, &folder),
        // The scene editor adds it, from the first page.
        Source::Model => {
            ui.weak("Scene > Add a 3D model… adds it.");
        }
    }
}

/// The third page for a ROS 2 robot: what it told, and making a robot of it.
fn told(ui: &mut egui::Ui, this: &mut Importer, shop: &mut Shop, folder: &Path) {
    let Some(told) = &shop.told else {
        ui.weak("Listen to the robot first.");
        return;
    };
    let sends = told.offers.iter().filter(|o| !o.listens).count();
    let listens = told.offers.len() - sends;
    let good = sends + listens > 0;
    let text = format!("It sends {sends} topics and listens to {listens}.");
    mark(ui, good, text);
    if !good {
        ui.label("Nothing was heard. Check these, then listen again:");
        for hint in crate::real::ZENOH_HINTS {
            ui.label(format!("• {hint}"));
        }
    }
    let urdf = told.urdf.clone();
    match &urdf {
        Some(urdf) => {
            let links = urdf.matches("<link").count();
            let name = robot_name(urdf);
            let text = format!("Its description: '{name}', with {links} parts.");
            mark(ui, true, text);
        }
        None => {
            mark(ui, false, "It sent no robot_description.");
            let text = "Start robot_state_publisher on the robot and listen again. Or choose a similar robot in File > Get robots…, and connect with Robot > Connect to a real robot….";
            ui.weak(text);
        }
    }
    for (role, topic) in roles(&told.offers) {
        ui.label(format!("{role}: {topic}"));
    }
    kinds(ui, &mut this.kind);
    let ready = urdf.is_some() && !shop.busy();
    let button = egui::Button::new("Make the robot");
    if ui.add_enabled(ready, button).clicked()
        && let Some(urdf) = urdf
    {
        let (offers, kind) = (told.offers.clone(), this.kind);
        let folder = folder.to_owned();
        shop.start("Making the robot", move |_| {
            let imports = folder.join("imports");
            std::fs::create_dir_all(&imports)?;
            let file = imports.join(format!("{}.urdf", robot_name(&urdf)));
            std::fs::write(&file, &urdf)?;
            let robots = folder.join("robots");
            let (robot, warnings) = library::import(&file, kind, &robots)?;
            let text = std::fs::read_to_string(&robot)?;
            std::fs::write(&robot, fit_topics(text, &offers)?)?;
            Ok((Made::Robot(robot), warnings))
        });
        this.page = 3;
    }
}

/// A line with a mark that says whether it is good.
fn mark(ui: &mut egui::Ui, good: bool, text: impl Into<String>) {
    let (sign, color) = if good {
        ("✔", green())
    } else {
        ("✖", red())
    };
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new(sign).color(color).strong());
        ui.label(text.into());
    });
}

fn kinds(ui: &mut egui::Ui, kind: &mut Kind) {
    ui.horizontal_wrapped(|ui| {
        ui.label("It is a");
        for (k, name) in [
            (Kind::Mobile, "robot on wheels"),
            (Kind::Legged, "walking robot"),
            (Kind::Arm, "robot arm"),
            (Kind::Drone, "drone"),
        ] {
            ui.radio_value(kind, k, name);
        }
    });
}

/// What kind of robot it is, from what it listens to.
fn guess(offers: &[Offer]) -> Kind {
    let listens = |k: &str| (offers.iter()).any(|o| o.listens && o.kind.ends_with(k));
    let drives = listens("/Twist") || listens("/TwistStamped");
    if offers.iter().any(|o| o.topic.starts_with("fmu/")) {
        Kind::Drone
    } else if listens("/JointTrajectory") && !drives {
        Kind::Arm
    } else {
        Kind::Mobile
    }
}

/// Of each kind of topic that the app uses, the first that the robot has.
const ROLES: [(&str, &str, &str, bool); 7] = [
    ("Position", "odom", "/Odometry", false),
    ("Laser scanner", "scan", "/LaserScan", false),
    ("Joint angles", "joint_states", "/JointState", false),
    ("Driving commands", "cmd_vel", "/Twist", true),
    ("Arm commands", "joint_trajectory", "/JointTrajectory", true),
    ("Camera", "camera", "/CompressedImage", false),
    ("3D points", "cloud", "/PointCloud2", false),
];

/// The topics that the robot file will use, by what they are for.
fn roles(offers: &[Offer]) -> Vec<(&'static str, String)> {
    let usual = Topics::default();
    let mut all = Vec::new();
    for (role, key, kind, listens) in ROLES {
        let fitting: Vec<&str> = (offers.iter())
            .filter(|o| o.listens == listens && o.kind.ends_with(kind))
            .map(|o| o.topic.as_str())
            .collect();
        let name = crate::real::topic_of(&usual, key);
        if fitting.contains(&name) {
            all.push((role, name.to_owned()));
        } else if let Some(first) = fitting.first() {
            all.push((role, (*first).to_owned()));
        }
    }
    all
}

/// Puts the robot's own topic names into its new robot file.
fn fit_topics(text: String, offers: &[Offer]) -> anyhow::Result<String> {
    let mut text = text;
    let found = roles(offers);
    for (role, key, _, _) in ROLES {
        if let Some((_, topic)) = found.iter().find(|(r, _)| *r == role) {
            text = Topics::change(&text, key, &format!("{topic:?}"))?;
        }
    }
    // Some robots take their speed only with a time stamp.
    let plain = found.iter().any(|(r, _)| *r == "Driving commands");
    let is_stamped = |o: &&Offer| o.listens && o.kind.ends_with("/TwistStamped");
    let stamped = offers.iter().find(is_stamped);
    if !plain && let Some(o) = stamped {
        text = Topics::change(&text, "cmd_vel", &format!("{:?}", o.topic))?;
        text = Topics::change(&text, "cmd_vel_stamped", "true")?;
    }
    Ok(text)
}

/// The name in `<robot name="…">`, fit for a file name.
fn robot_name(urdf: &str) -> String {
    let after = urdf.split_once("<robot").map_or("", |(_, rest)| rest);
    let after = after.split_once("name=").map_or("", |(_, rest)| rest);
    let quoted: String = (after.chars().skip(1))
        .take_while(|c| *c != '"' && *c != '\'')
        .collect();
    let plain: String = (quoted.chars())
        .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
        .collect();
    // "robot" alone would name it after its folder.
    if plain.is_empty() || plain == "robot" {
        "ros2_robot".into()
    } else {
        plain
    }
}

// ------------------------------------------------------------------ 4: done

fn done(
    ui: &mut egui::Ui,
    this: &mut Importer,
    shop: &Shop,
    files: &mut Files,
    real: &mut RealWindow,
) {
    if let Some(text) = shop.progress() {
        ui.horizontal(|ui| {
            ui.spinner();
            ui.label(text);
        });
        return;
    }
    if shop.failed {
        mark(ui, false, "It could not be imported:");
        ui.colored_label(red(), &shop.message);
        if ui.button("Back").clicked() {
            this.page = 2;
        }
        return;
    }
    let made = shop.made.as_deref().map(label);
    let text = match &made {
        Some(name) => format!("Imported as '{name}', and in use now."),
        None => "Done, and in use now.".into(),
    };
    mark(ui, true, text);
    if !shop.message.is_empty() {
        ui.colored_label(orange(), &shop.message);
    }
    ui.horizontal(|ui| {
        if this.source == Source::Network
            && let Some(robot) = &shop.made
            && ui.button("Connect to it now").clicked()
        {
            let settings = &mut files.1;
            let address = this.address.trim().to_owned();
            settings.addresses.insert(id(robot), address);
            settings.namespace = this.namespace.trim().to_owned();
            files.0.save_settings(&files.1);
            real.connect_to();
            this.open = false;
        }
        if ui.button("Import something else").clicked() {
            this.page = 0;
        }
    });
}
