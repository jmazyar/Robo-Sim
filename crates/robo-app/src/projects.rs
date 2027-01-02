//! Projects: the robot, the scene and the program, with the program's task,
//! where the real robot is, and the route, kept together in one
//! .robosim file, so that work is taken up again in one step. Projects go in
//! the data folder's projects folder unless another one is chosen.

use crate::browse::{self, Browser};
use crate::editor::Editor;
use crate::files::write_atomic;
use crate::panel::{Files, use_pair};
use crate::programs::Programs;
use crate::route::{Route, RoutePlan};
use crate::session::Session;
use crate::{Options, Show};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use robo_msgs::{ToolName, Words};
use robo_sim::scene::MAIN;
use robo_sim::suite::{Goal, Hand, Posture};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

/// What the File menu asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ask {
    Open,
    /// Into the project that is open, or as a new one if none is.
    Save,
    SaveAs,
}

/// One project, as its file has it. Paths inside the data folder are kept
/// from there, so that the folder can move with its projects.
#[derive(Debug, Default, PartialEq, Deserialize, Serialize)]
#[serde(default)]
struct Project {
    robot: PathBuf,
    scene: PathBuf,
    /// The program's file. Empty without one.
    program: String,
    /// What the robot is to do, in plain language, for the AI.
    task: String,
    /// Where the real robot answers, and its ROS namespace.
    address: String,
    namespace: String,
    /// A patrol, as older projects kept it: it opens as the route.
    #[serde(skip_serializing)]
    patrol: Option<OldPatrol>,
    /// Steps, as older projects kept them: they open as the route when there
    /// is no patrol.
    #[serde(skip_serializing)]
    steps: Vec<SavedStep>,
    /// The route of the Navigation window: the first robot's. Older
    /// projects have only this one.
    #[serde(skip_serializing_if = "RoutePlan::is_empty")]
    route: RoutePlan,
    /// The routes of the scene's other robots, by their names.
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    routes: BTreeMap<String, RoutePlan>,
    /// The real robots connected beside the first one, which Connect all
    /// connects again. Older projects have none.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    others: Vec<OtherRobot>,
}

/// A real robot connected beside the first one, as a project keeps it.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, Serialize)]
#[serde(default)]
pub struct OtherRobot {
    /// Its robot file, from the data folder if it is inside it.
    pub robot: PathBuf,
    /// Where it answers. Empty: look on the local network.
    pub address: String,
    /// Its ROS 2 namespace.
    pub namespace: String,
    /// Where it stands in the scene when it starts: x and y in metres, and
    /// its heading in degrees.
    pub start: [f32; 3],
    /// It is a virtual one, to practise with.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub practice: bool,
}

/// The real robots connected beside the first one now, to keep in a project,
/// with their files from the data folder. Without real robots connected,
/// those of the project that was opened.
fn others_now(session: &Session, options: &Options, data: &Path) -> Vec<OtherRobot> {
    if !session.is_real() {
        return options.others.clone();
    }
    let others = session.connections().into_iter().skip(1).map(|c| {
        // A virtual one is started anew, with an address of its own.
        let (address, namespace) = match c.practice {
            true => (String::new(), String::new()),
            false => (c.address.connect.unwrap_or_default(), c.address.namespace),
        };
        OtherRobot {
            robot: inside(&c.file, data),
            address,
            namespace,
            start: c.spot.unwrap_or_default(),
            practice: c.practice,
        }
    });
    others.collect()
}

/// A patrol as older projects kept it: the stops by name, in order, those
/// that were not ticked, the wait at each, the rounds, and whether it kept
/// going.
#[derive(Debug, Default, PartialEq, Deserialize, Serialize)]
#[serde(default)]
struct OldPatrol {
    stops: Vec<String>,
    off: Vec<String>,
    wait: f64,
    rounds: u32,
    forever: bool,
}

/// The route that an older project's patrol makes, or else its steps. Also
/// how many steps were left out: an arm's moves.
fn old_route(patrol: Option<&OldPatrol>, steps: &[Goal], arm: bool) -> (RoutePlan, usize) {
    if let Some(p) = patrol {
        let plan = RoutePlan::from_patrol(&p.stops, &p.off, p.wait, p.rounds, p.forever);
        if !plan.is_empty() {
            return (plan, 0);
        }
    }
    RoutePlan::from_goals(steps, arm)
}

/// A step as a project file has it: a place to go to, `at`, with a
/// `heading` to face there if it has one, or one of the others.
#[derive(Debug, Default, PartialEq, Deserialize, Serialize)]
#[serde(default)]
struct SavedStep {
    #[serde(skip_serializing_if = "Option::is_none")]
    at: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    heading: Option<f64>,
    /// An arm's tool along a straight line.
    #[serde(skip_serializing_if = "Option::is_none")]
    line: Option<[f64; 3]>,
    /// "close" or "open".
    #[serde(skip_serializing_if = "Option::is_none")]
    hand: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    tool: Option<String>,
    /// Seconds to stand still.
    #[serde(skip_serializing_if = "Option::is_none")]
    wait: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    say: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    find: Option<String>,
    /// "sit" or "stand".
    #[serde(skip_serializing_if = "Option::is_none")]
    posture: Option<String>,
    /// An arm's pose, by its name.
    #[serde(skip_serializing_if = "Option::is_none")]
    pose: Option<String>,
}

impl SavedStep {
    /// Projects keep a route now: only the tests write steps.
    #[cfg(test)]
    fn of(goal: &Goal) -> Self {
        let none = Self::default();
        match *goal {
            Goal::At(at) => Self {
                at: Some(at),
                ..none
            },
            Goal::Facing { at, heading } => Self {
                at: Some(at),
                heading: Some(heading),
                ..none
            },
            Goal::Line { line, .. } => Self {
                line: Some(line),
                ..none
            },
            Goal::Hand(hand) => {
                let hand = match hand {
                    Hand::Close => "close",
                    Hand::Open => "open",
                };
                Self {
                    hand: Some(hand.to_owned()),
                    ..none
                }
            }
            Goal::Tool { tool } => Self {
                tool: Some(tool.to_string()),
                ..none
            },
            Goal::Wait { wait } => Self {
                wait: Some(wait),
                ..none
            },
            Goal::Say { say } => Self {
                say: Some(say.to_string()),
                ..none
            },
            Goal::Find { find } => Self {
                find: Some(find.to_string()),
                ..none
            },
            Goal::Posture(posture) => {
                let posture = match posture {
                    Posture::Sit => "sit",
                    Posture::Stand => "stand",
                };
                Self {
                    posture: Some(posture.to_owned()),
                    ..none
                }
            }
            Goal::Pose { pose } => Self {
                pose: Some(pose.to_string()),
                ..none
            },
            // Steps of old projects had none of these.
            Goal::Approach { .. } | Goal::Body { .. } => none,
        }
    }

    /// The goal, or why the file's step makes none.
    fn goal(&self) -> anyhow::Result<Goal> {
        let goal = match self {
            Self {
                at: Some(at),
                heading: Some(heading),
                ..
            } => Goal::Facing {
                at: *at,
                heading: *heading,
            },
            Self { at: Some(at), .. } => Goal::At(*at),
            Self { line: Some(l), .. } => Goal::Line {
                line: *l,
                arm: None,
            },
            Self { hand: Some(h), .. } => match h.as_str() {
                "close" | "on" => Goal::Hand(Hand::Close),
                "open" | "off" => Goal::Hand(Hand::Open),
                other => anyhow::bail!("a step's hand is '{other}', not \"close\" or \"open\""),
            },
            Self { tool: Some(t), .. } => Goal::Tool {
                tool: ToolName::new(t)?,
            },
            Self { wait: Some(w), .. } => Goal::Wait { wait: *w },
            Self { say: Some(s), .. } => Goal::Say {
                say: Words::new(s)?,
            },
            Self { find: Some(f), .. } => Goal::Find {
                find: Words::new(f)?,
            },
            Self {
                posture: Some(p), ..
            } => match p.as_str() {
                "sit" => Goal::Posture(Posture::Sit),
                "stand" => Goal::Posture(Posture::Stand),
                other => anyhow::bail!("a step's posture is '{other}', not \"sit\" or \"stand\""),
            },
            Self { pose: Some(p), .. } => Goal::Pose {
                pose: Words::new(p)?,
            },
            _ => anyhow::bail!("a step says nothing to do"),
        };
        Ok(goal)
    }
}

const EXTENSION: &str = "robosim";
const OPEN_ANYWAY: &str = "They are lost when another project opens.";

/// What can have changes that are not saved, by name, and whether it has.
pub type Unsaved = [(bool, &'static str); 5];

/// Changes that windows keep until they are saved: they tell them here.
#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub struct Edits {
    /// In the Robot properties window, to this robot or others.
    pub properties: bool,
    /// A light, a head or such that is open to change in the Mount window.
    pub mount: bool,
}

#[derive(Resource, Default)]
pub struct Projects {
    /// The file browser, while it shows, and whether it saves.
    browser: Option<(Browser, bool)>,
    /// The project open now, if one is.
    file: Option<PathBuf>,
    /// The project to open once the question whether to lose what is not
    /// saved is answered.
    opening: Option<PathBuf>,
    pub edits: Edits,
}

impl Projects {
    /// The name of the project open now.
    pub fn name(&self) -> Option<String> {
        self.file.as_deref().map(crate::library::id)
    }

    /// What has changes that are not saved: they are lost on quitting or on
    /// opening another project. Cheap enough for every frame.
    pub fn unsaved(&self, programs: &Programs, editor: &Editor, route: &Route) -> Unsaved {
        [
            (programs.unsaved(), "the program"),
            (editor.unsaved(), "the scene"),
            (self.edits.properties, "the robot's properties"),
            (route.unsaved(), "the route"),
            (self.edits.mount, "a device in the Mount window"),
        ]
    }
}

/// Says what has changes that are not saved, if anything.
pub fn lost(unsaved: &Unsaved) -> Option<String> {
    let names: Vec<&str> = unsaved.iter().filter(|u| u.0).map(|u| u.1).collect();
    let (last, rest) = names.split_last()?;
    let list = match rest.is_empty() {
        true => (*last).to_owned(),
        false => format!("{} and {last}", rest.join(", ")),
    };
    Some(format!("Changes to {list} are not saved."))
}

/// Opens and saves projects, as the File menu asks, with a file browser.
/// Asks first when opening another one loses changes that are not saved.
#[allow(clippy::too_many_arguments)] // a system, which gets what it needs
pub fn window(
    mut contexts: EguiContexts,
    mut show: ResMut<Show>,
    mut projects: ResMut<Projects>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    mut files: ResMut<Files>,
    mut programs: ResMut<Programs>,
    (mut route, editor): (ResMut<Route>, Res<Editor>),
) -> Result {
    let ctx = contexts.ctx_mut()?;
    // Nothing to do in most frames. Read first, so that the projects count as
    // changed only when they change: the title bar is written again then.
    if show.project.is_none() && projects.browser.is_none() && projects.opening.is_none() {
        return Ok(());
    }
    if let Some(file) = projects.opening.clone() {
        let unsaved = projects.unsaved(&programs, &editor, &route);
        let answer = match lost(&unsaved) {
            Some(text) => confirm(ctx, &text),
            // Saved meanwhile: nothing is lost.
            None => Some(true),
        };
        let Some(yes) = answer else {
            return Ok(());
        };
        projects.opening = None;
        if yes {
            open(
                &file,
                &mut projects,
                &mut session,
                &mut options,
                &mut files,
                &mut programs,
                &mut route,
            );
            files.0.save_settings(&files.1);
        }
        return Ok(());
    }
    let data = files.0.folder().to_owned();
    if let Some(ask) = show.project.take() {
        match (ask, projects.file.clone()) {
            (Ask::Save, Some(file)) => {
                let now = Now {
                    options: &options,
                    session: &session,
                    route: &route,
                };
                let saved = save(&file, &now, &mut files, &mut programs);
                if saved.is_ok() {
                    route.mark_saved();
                }
                report(saved, &file, &mut session, "saved");
            }
            _ => projects.browser = Some(browser(ask, &projects, &data, &files)),
        }
    }
    // What the browser does is not a change to the project.
    let Some((browser, saving)) = &mut projects.bypass_change_detection().browser else {
        return Ok(());
    };
    let saving = *saving;
    let mut open_now = true;
    let (mut picked, mut cancel) = (None, false);
    let title = if saving {
        "Save project"
    } else {
        "Open project"
    };
    egui::Window::new(title)
        .open(&mut open_now)
        .default_size([560.0, 420.0])
        .collapsible(false)
        .show(ctx, |ui| {
            picked = browser.show(ui, &files.1.recent_folders);
            cancel = ui.button("Cancel").clicked();
        });
    let Some(file) = picked else {
        if cancel || !open_now {
            projects.browser = None;
        }
        return Ok(());
    };
    projects.browser = None;
    if let Some(folder) = file.parent() {
        browse::remember(&mut files.1.recent_folders, folder.to_owned());
    }
    let unsaved = projects.unsaved(&programs, &editor, &route);
    if saving {
        let now = Now {
            options: &options,
            session: &session,
            route: &route,
        };
        let saved = save(&file, &now, &mut files, &mut programs);
        if saved.is_ok() {
            projects.file = Some(file.clone());
            route.mark_saved();
        }
        report(saved, &file, &mut session, "saved");
    } else if unsaved.iter().any(|u| u.0) {
        projects.opening = Some(file);
    } else {
        open(
            &file,
            &mut projects,
            &mut session,
            &mut options,
            &mut files,
            &mut programs,
            &mut route,
        );
    }
    files.0.save_settings(&files.1);
    Ok(())
}

/// Opens the project in `file`, and tells how it went.
fn open(
    file: &Path,
    projects: &mut Projects,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
    programs: &mut Programs,
    route: &mut Route,
) {
    let opened = open_project(file, session, options, files, programs, route);
    if opened.is_ok() {
        projects.file = Some(file.to_owned());
    }
    let left_out = opened.as_ref().map_or(0, |n| *n);
    report(opened.map(|_| ()), file, session, "opened");
    if left_out > 0 {
        let text = format!(
            "The project is opened. {left_out} of its old steps moved an arm's tool to a \
             point, which a route does not do: they were left out."
        );
        session.notice = Some(text);
    }
}

/// Asks whether to open another project although `text` tells what is not
/// saved. Returns the answer, once given: Esc says no.
fn confirm(ctx: &egui::Context, text: &str) -> Option<bool> {
    let mut answer = None;
    egui::Window::new("Open another project?")
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
        .show(ctx, |ui| {
            ui.set_max_width(320.0);
            ui.label(text);
            ui.label(OPEN_ANYWAY);
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                if ui.button("Open").clicked() {
                    answer = Some(true);
                }
                if ui.button("Cancel").clicked() {
                    answer = Some(false);
                }
            });
        });
    if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        answer = Some(false);
    }
    answer
}

/// The browser for `ask`: in the open project's folder, or in projects.
fn browser(ask: Ask, projects: &Projects, data: &Path, files: &Files) -> (Browser, bool) {
    let folder = data.join("projects");
    let _ = std::fs::create_dir_all(&folder);
    let here = projects.file.as_deref().and_then(Path::parent);
    let start = here.map_or(folder, Path::to_owned);
    let saving = ask != Ask::Open;
    let title = if saving {
        "Save the robot, scene and program as a project"
    } else {
        "Open a project"
    };
    let mut browser = Browser::new(title, &[EXTENSION], start, data);
    if saving {
        let name = projects.name().unwrap_or_else(|| first_name(files));
        browser = browser.saving(&format!("{name}.{EXTENSION}"));
    } else if let Some(file) = &projects.file {
        browser.select(file);
    }
    (browser, saving)
}

/// A name for a new project: its robot's and scene's.
fn first_name(files: &Files) -> String {
    match files.1.recent.first() {
        Some((robot, scene)) => {
            let (robot, scene) = (crate::library::id(robot), crate::library::id(scene));
            format!("{robot} in {scene}")
        }
        None => "project".to_owned(),
    }
}

/// Tells how it went.
fn report(done: anyhow::Result<()>, file: &Path, session: &mut Session, what: &str) {
    let name = crate::library::id(file);
    match done {
        Ok(()) => session.notice = Some(format!("The project '{name}' is {what}.")),
        Err(e) => session.error = Some(format!("The project '{name}' was not {what}: {e:#}")),
    }
}

/// What a project keeps of what is open now.
struct Now<'a> {
    options: &'a Options,
    session: &'a Session,
    route: &'a Route,
}

/// Writes the project in `file`, with the route and the real robots
/// connected beside the first one. The program is saved first if it changed.
fn save(file: &Path, now: &Now, files: &mut Files, programs: &mut Programs) -> anyhow::Result<()> {
    let Now {
        options,
        session,
        route,
    } = *now;
    anyhow::ensure!(
        options.edited.is_none(),
        "the scene has changes: save or discard them in the scene editor first"
    );
    let data = files.0.folder().to_owned();
    let robot = crate::library::id(&options.robot);
    let (program, task) = programs.for_project(&data, &crate::library::id(file))?;
    let settings = &files.1;
    let project = Project {
        robot: inside(&options.robot, &data),
        scene: inside(&options.scene, &data),
        program,
        task,
        address: settings.addresses.get(&robot).cloned().unwrap_or_default(),
        namespace: settings.namespace.clone(),
        patrol: None,
        steps: Vec::new(),
        route: route.plan_of(MAIN).cloned().unwrap_or_default(),
        routes: route.other_plans(),
        others: others_now(session, options, &data),
    };
    let text = toml::to_string(&project)?;
    if let Some(parent) = file.parent() {
        std::fs::create_dir_all(parent)?;
    }
    write_atomic(file, text)?;
    Ok(())
}

/// Opens the project in `file`: its robot and scene in the simulation, its
/// program in the Program window, its real robot's address, and its route.
/// An older project's patrol or steps become the route. Everything is
/// checked first: when something is wrong, or the simulation does not
/// start, nothing changes. Returns how many old steps were left out.
fn open_project(
    file: &Path,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
    programs: &mut Programs,
    route: &mut Route,
) -> anyhow::Result<usize> {
    anyhow::ensure!(!session.is_real(), "disconnect the real robot first");
    let text = std::fs::read_to_string(file)?;
    let read = toml::from_str::<Project>(&text);
    let project = anyhow::Context::context(read, "it is not a project file")?;
    let data = files.0.folder().to_owned();
    let (robot, scene) = (data.join(&project.robot), data.join(&project.scene));
    anyhow::ensure!(robot.is_file(), "its robot {} is missing", robot.display());
    anyhow::ensure!(scene.is_file(), "its scene {} is missing", scene.display());
    let steps: anyhow::Result<Vec<Goal>> = project.steps.iter().map(SavedStep::goal).collect();
    let steps = anyhow::Context::context(steps, "one of its steps is wrong")?;
    let id = crate::library::id(&robot);
    use_pair(robot, scene, session, options, files)?;
    if !project.address.trim().is_empty() {
        files.1.addresses.insert(id, project.address.clone());
    }
    files.1.namespace = project.namespace.clone();
    // Its other real robots, which Connect all connects.
    options.others = (project.others.iter())
        .map(|other| OtherRobot {
            robot: data.join(&other.robot),
            ..other.clone()
        })
        .collect();
    programs.open_project(&project.program, &project.task, &data);
    let (plan, left_out) = if project.route.is_empty() {
        old_route(project.patrol.as_ref(), &steps, session.is_arm())
    } else {
        (project.route, 0)
    };
    route.set_plans(plan, project.routes);
    session.mission = steps;
    session.put_aside = None;
    Ok(left_out)
}

/// The path from the data folder, for one inside it.
fn inside(path: &Path, data: &Path) -> PathBuf {
    path.strip_prefix(data).unwrap_or(path).to_owned()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quitting_tells_what_is_not_saved() {
        let mut unsaved: Unsaved = [
            (false, "the program"),
            (false, "the scene"),
            (false, "the route"),
            (false, "a device"),
            (false, "the robot"),
        ];
        assert_eq!(lost(&unsaved), None);
        unsaved[0].0 = true;
        assert_eq!(
            lost(&unsaved).as_deref(),
            Some("Changes to the program are not saved.")
        );
        unsaved[2].0 = true;
        unsaved[3].0 = true;
        let all = lost(&unsaved).unwrap_or_default();
        assert!(all.contains("the program, the route and a device are"));
    }

    #[test]
    fn a_project_reads_as_it_was_written() -> anyhow::Result<()> {
        let helper = RoutePlan::from_patrol(&["Door".into()], &[], 1.0, 2, true);
        let project = Project {
            robot: "robots/amr.toml".into(),
            scene: "scenes/home.toml".into(),
            program: "programs/fetch.py".into(),
            task: "Bring the cup to the kitchen".into(),
            address: "tcp/192.168.1.20:7447".into(),
            namespace: String::new(),
            patrol: None,
            steps: Vec::new(),
            route: RoutePlan::from_patrol(&["Kitchen".into()], &[], 2.0, 3, false),
            routes: BTreeMap::from([("helper".into(), helper)]),
            others: Vec::new(),
        };
        let text = toml::to_string(&project)?;
        assert_eq!(toml::from_str::<Project>(&text)?, project);
        // Without other real robots, nothing is written of them.
        assert!(!text.contains("others"), "{text}");
        Ok(())
    }

    #[test]
    fn a_project_keeps_every_real_robot() -> anyhow::Result<()> {
        let project = Project {
            robot: "robots/amr.toml".into(),
            scene: "scenes/home.toml".into(),
            address: "tcp/192.168.1.20:7447".into(),
            namespace: "robot1".into(),
            others: vec![
                OtherRobot {
                    robot: "robots/amr.toml".into(),
                    address: "tcp/192.168.1.21:7447".into(),
                    namespace: "robot2".into(),
                    start: [0.0, 1.0, 90.0],
                    practice: false,
                },
                OtherRobot {
                    robot: "robots/arm6.toml".into(),
                    start: [2.0, 0.0, 0.0],
                    practice: true,
                    ..OtherRobot::default()
                },
            ],
            ..Project::default()
        };
        let text = toml::to_string(&project)?;
        assert_eq!(toml::from_str::<Project>(&text)?, project);
        assert!(text.contains("robot2"), "{text}");
        // Only a virtual one says so.
        assert_eq!(text.matches("practice").count(), 1, "{text}");
        // An older project, without them, opens as before.
        let older = "robot = \"robots/amr.toml\"\naddress = \"tcp/192.168.1.20:7447\"\n";
        let older = toml::from_str::<Project>(older)?;
        assert!(older.others.is_empty());
        assert_eq!(older.address, "tcp/192.168.1.20:7447");
        Ok(())
    }

    #[test]
    fn an_older_project_opens_without_steps_or_patrol() -> anyhow::Result<()> {
        let text = "robot = \"robots/amr.toml\"\nscene = \"scenes/home.toml\"\nprogram = \"\"\n";
        let project = toml::from_str::<Project>(text)?;
        assert_eq!(project.robot, Path::new("robots/amr.toml"));
        assert!(project.steps.is_empty());
        assert_eq!(project.patrol, None);
        assert!(project.route.is_empty());
        Ok(())
    }

    #[test]
    fn an_older_projects_patrol_or_steps_become_its_route() -> anyhow::Result<()> {
        let text = "robot = \"robots/amr.toml\"\nscene = \"scenes/home.toml\"\n\
                    [patrol]\nstops = [\"Kitchen\", \"Door\"]\noff = [\"Door\"]\nwait = 2.0\n\
                    rounds = 3\n[[steps]]\nat = [1.0, 2.0, 0.0]\n[[steps]]\nwait = 1.5\n";
        let project = toml::from_str::<Project>(text)?;
        let steps: Vec<Goal> = project.steps.iter().map(|s| s.goal().unwrap()).collect();
        let (route, left_out) = old_route(project.patrol.as_ref(), &steps, false);
        assert_eq!((route.stops.len(), route.rounds, left_out), (1, 3, 0));
        assert_eq!(route.stops[0].place, "Kitchen");
        // Without a patrol, the steps make it.
        let (route, _) = old_route(None, &steps, false);
        assert_eq!(route.stops.len(), 1);
        assert_eq!(route.stops[0].at, Some([1.0, 2.0, 0.0]));
        assert_eq!(route.stops[0].actions.len(), 1);
        // Neither is written again.
        let again = toml::to_string(&project)?;
        assert!(!again.contains("patrol"), "{again}");
        assert!(!again.contains("[[steps]]"), "{again}");
        Ok(())
    }

    #[test]
    fn an_older_projects_straight_line_stays_in_its_route() -> anyhow::Result<()> {
        let text = "robot = \"robots/amr.toml\"\nscene = \"scenes/home.toml\"\n\
                    [[steps]]\nline = [0.4, 0.0, 0.3]\n";
        let project = toml::from_str::<Project>(text)?;
        let steps: Vec<Goal> = project.steps.iter().map(|s| s.goal().unwrap()).collect();
        let (route, left_out) = old_route(None, &steps, false);
        assert_eq!(left_out, 0);
        let line = crate::route::Action::Line([0.4, 0.0, 0.3], String::new());
        assert_eq!(route.stops[0].actions, [line]);
        // The route keeps it, and reads it back the same.
        let saved = toml::to_string(&route)?;
        assert!(saved.contains("do = \"line\""), "{saved}");
        assert_eq!(toml::from_str::<RoutePlan>(&saved)?, route);
        Ok(())
    }

    #[test]
    fn every_kind_of_step_is_kept() -> anyhow::Result<()> {
        let goals = [
            Goal::At([1.0, 2.0, 0.0]),
            Goal::Facing {
                at: [1.0, 2.0, 0.0],
                heading: 90.0,
            },
            Goal::Line {
                line: [0.4, 0.0, 0.3],
                arm: None,
            },
            Goal::Hand(Hand::Close),
            Goal::Hand(Hand::Open),
            Goal::Tool {
                tool: ToolName::new("suction")?,
            },
            Goal::Wait { wait: 2.0 },
            Goal::Say {
                say: Words::new("hello")?,
            },
            Goal::Find {
                find: Words::new("red crate")?,
            },
            Goal::Posture(Posture::Sit),
            Goal::Posture(Posture::Stand),
            Goal::Pose {
                pose: Words::new("up")?,
            },
        ];
        for goal in &goals {
            let saved = SavedStep::of(goal);
            let text = toml::to_string(&saved)?;
            let read = toml::from_str::<SavedStep>(&text)?;
            assert_eq!(SavedStep::of(&read.goal()?), saved, "{text}");
        }
        assert!(SavedStep::default().goal().is_err());
        let hand = SavedStep {
            hand: Some("wave".into()),
            ..SavedStep::default()
        };
        assert!(hand.goal().is_err());
        Ok(())
    }

    #[test]
    fn paths_in_the_data_folder_are_kept_from_there() {
        let data = Path::new("/data");
        let robot = inside(Path::new("/data/robots/amr.toml"), data);
        assert_eq!(robot, Path::new("robots/amr.toml"));
        let elsewhere = inside(Path::new("/elsewhere/arm.toml"), data);
        assert_eq!(elsewhere, Path::new("/elsewhere/arm.toml"));
    }
}
