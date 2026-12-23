//! Projects: the robot, the scene and the program, with the program's task
//! and where the real robot is, kept together in one .robosim file, so that
//! work is taken up again in one step. Projects go in the data folder's
//! projects folder unless another one is chosen.

use crate::browse::{self, Browser};
use crate::files::write_atomic;
use crate::panel::{Files, use_pair};
use crate::programs::Programs;
use crate::session::Session;
use crate::{Options, Show};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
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
pub fn window(
    mut contexts: EguiContexts,
    mut show: ResMut<Show>,
    mut projects: ResMut<Projects>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    mut files: ResMut<Files>,
    mut programs: ResMut<Programs>,
) -> Result {
    let ctx = contexts.ctx_mut()?;
    let data = files.0.folder().to_owned();
    if let Some(ask) = show.project.take() {
        match (ask, projects.file.clone()) {
            (Ask::Save, Some(file)) => {
                let saved = save(&file, &options, &mut files, &mut programs);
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
        let saved = save(&file, &options, &mut files, &mut programs);
        if saved.is_ok() {
            projects.file = Some(file.clone());
        }
        report(saved, &file, &mut session, "saved");
    } else {
        let opened = open_project(&file, &mut session, &mut options, &mut files, &mut programs);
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

/// Writes the project in `file`. The program is saved first if it changed.
fn save(
    file: &Path,
    options: &Options,
    files: &mut Files,
    programs: &mut Programs,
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
    };
    let text = toml::to_string(&project)?;
    if let Some(parent) = file.parent() {
        std::fs::create_dir_all(parent)?;
    }
    write_atomic(file, text)?;
    Ok(())
}

/// Opens the project in `file`: its robot and scene in the simulation, its
/// program in the Program window, and its real robot's address.
fn open_project(
    file: &Path,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
    programs: &mut Programs,
) -> anyhow::Result<()> {
    anyhow::ensure!(!session.is_real(), "disconnect the real robot first");
    let text = std::fs::read_to_string(file)?;
    let read = toml::from_str::<Project>(&text);
    let project = anyhow::Context::context(read, "it is not a project file")?;
    let data = files.0.folder().to_owned();
    let (robot, scene) = (data.join(&project.robot), data.join(&project.scene));
    anyhow::ensure!(robot.is_file(), "its robot {} is missing", robot.display());
    anyhow::ensure!(scene.is_file(), "its scene {} is missing", scene.display());
    let id = crate::library::id(&robot);
    if !project.address.trim().is_empty() {
        files.1.addresses.insert(id, project.address.clone());
    }
    files.1.namespace = project.namespace.clone();
    use_pair(robot, scene, session, options, files);
    programs.from_project(&project.program, &project.task, &data);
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
        };
        let text = toml::to_string(&project)?;
        assert_eq!(toml::from_str::<Project>(&text)?, project);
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
