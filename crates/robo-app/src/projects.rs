//! Projects: the robot, the scene and the program, with the program's task,
//! where the real robot is, the steps and the patrol, kept together in one
//! .robosim file, so that work is taken up again in one step. Projects go in
//! the data folder's projects folder unless another one is chosen.

use crate::browse::{self, Browser};
use crate::files::write_atomic;
use crate::navigation::{Navigation, PatrolPlan};
use crate::panel::{Files, use_pair};
use crate::programs::Programs;
use crate::session::Session;
use crate::{Options, Show};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use robo_msgs::{ToolName, Words};
use robo_sim::suite::{Goal, Hand};
use serde::{Deserialize, Serialize};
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
    /// The patrol chosen in the Navigation window, if it had stops.
    #[serde(skip_serializing_if = "Option::is_none")]
    patrol: Option<PatrolPlan>,
    /// The steps of the Navigation window, in order.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    steps: Vec<SavedStep>,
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
}

impl SavedStep {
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
            Goal::Line { line } => Self {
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
            Self { line: Some(l), .. } => Goal::Line { line: *l },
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
            _ => anyhow::bail!("a step says nothing to do"),
        };
        Ok(goal)
    }
}

const EXTENSION: &str = "robosim";

#[derive(Resource, Default)]
pub struct Projects {
    /// The file browser, while it shows, and whether it saves.
    browser: Option<(Browser, bool)>,
    /// The project open now, if one is.
    file: Option<PathBuf>,
}

impl Projects {
    /// The name of the project open now.
    pub fn name(&self) -> Option<String> {
        self.file.as_deref().map(crate::library::id)
    }
}

/// Opens and saves projects, as the File menu asks, with a file browser.
#[allow(clippy::too_many_arguments)] // a system, which gets what it needs
pub fn window(
    mut contexts: EguiContexts,
    mut show: ResMut<Show>,
    mut projects: ResMut<Projects>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    mut files: ResMut<Files>,
    mut programs: ResMut<Programs>,
    mut nav: ResMut<Navigation>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let data = files.0.folder().to_owned();
    if let Some(ask) = show.project.take() {
        match (ask, projects.file.clone()) {
            (Ask::Save, Some(file)) => {
                let saved = save(&file, &options, &mut files, &mut programs, &session, &nav);
                report(saved, &file, &mut session, "saved");
            }
            _ => projects.browser = Some(browser(ask, &projects, &data, &files)),
        }
    }
    let Some((browser, saving)) = &mut projects.browser else {
        return Ok(());
    };
    let saving = *saving;
    let mut open = true;
    let (mut picked, mut cancel) = (None, false);
    let title = if saving {
        "Save project"
    } else {
        "Open project"
    };
    egui::Window::new(title)
        .open(&mut open)
        .default_size([560.0, 420.0])
        .collapsible(false)
        .show(ctx, |ui| {
            picked = browser.show(ui, &files.1.recent_folders);
            cancel = ui.button("Cancel").clicked();
        });
    let Some(file) = picked else {
        if cancel || !open {
            projects.browser = None;
        }
        return Ok(());
    };
    projects.browser = None;
    if let Some(folder) = file.parent() {
        browse::remember(&mut files.1.recent_folders, folder.to_owned());
    }
    if saving {
        let saved = save(&file, &options, &mut files, &mut programs, &session, &nav);
        if saved.is_ok() {
            projects.file = Some(file.clone());
        }
        report(saved, &file, &mut session, "saved");
    } else {
        let opened = open_project(
            &file,
            &mut session,
            &mut options,
            &mut files,
            &mut programs,
            &mut nav,
        );
        if opened.is_ok() {
            projects.file = Some(file.clone());
        }
        report(opened, &file, &mut session, "opened");
    }
    files.0.save_settings(&files.1);
    Ok(())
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

/// Writes the project in `file`, with the steps and the patrol. The program
/// is saved first if it changed.
fn save(
    file: &Path,
    options: &Options,
    files: &mut Files,
    programs: &mut Programs,
    session: &Session,
    nav: &Navigation,
) -> anyhow::Result<()> {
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
        patrol: nav.patrol_plan(),
        steps: session.mission.iter().map(SavedStep::of).collect(),
    };
    let text = toml::to_string(&project)?;
    if let Some(parent) = file.parent() {
        std::fs::create_dir_all(parent)?;
    }
    write_atomic(file, text)?;
    Ok(())
}

/// Opens the project in `file`: its robot and scene in the simulation, its
/// program in the Program window, its real robot's address, and its steps
/// and patrol. Everything is checked first: when something is wrong, or the
/// simulation does not start, nothing changes.
fn open_project(
    file: &Path,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
    programs: &mut Programs,
    nav: &mut Navigation,
) -> anyhow::Result<()> {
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
    programs.open_project(&project.program, &project.task, &data);
    session.mission = steps;
    session.put_aside = None;
    nav.set_patrol(project.patrol.as_ref());
    Ok(())
}

/// The path from the data folder, for one inside it.
fn inside(path: &Path, data: &Path) -> PathBuf {
    path.strip_prefix(data).unwrap_or(path).to_owned()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_project_reads_as_it_was_written() -> anyhow::Result<()> {
        let project = Project {
            robot: "robots/amr.toml".into(),
            scene: "scenes/home.toml".into(),
            program: "programs/fetch.py".into(),
            task: "Bring the cup to the kitchen".into(),
            address: "tcp/192.168.1.20:7447".into(),
            namespace: String::new(),
            patrol: Some(PatrolPlan {
                stops: vec!["Kitchen".into(), "Door".into()],
                off: Vec::new(),
                wait: 2.0,
                rounds: 3,
                forever: false,
            }),
            steps: vec![
                SavedStep::of(&Goal::At([1.0, 2.0, 0.0])),
                SavedStep::of(&Goal::Wait { wait: 1.5 }),
            ],
        };
        let text = toml::to_string(&project)?;
        assert_eq!(toml::from_str::<Project>(&text)?, project);
        Ok(())
    }

    #[test]
    fn an_older_project_opens_without_steps_or_patrol() -> anyhow::Result<()> {
        let text = "robot = \"robots/amr.toml\"\nscene = \"scenes/home.toml\"\nprogram = \"\"\n";
        let project = toml::from_str::<Project>(text)?;
        assert_eq!(project.robot, Path::new("robots/amr.toml"));
        assert!(project.steps.is_empty());
        assert_eq!(project.patrol, None);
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
