//! The robots and scenes the app offers, and its settings. Everything lives in
//! one folder beside the app, so it can be carried around and edited.

use anyhow::Context;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

macro_rules! built_in {
    ($($file:literal),* $(,)?) => {
        &[$(($file, include_str!(concat!("../../../", $file)))),*]
    };
}

/// Written to the folder when missing, so that nothing but the app has to be downloaded.
const BUILT_IN: &[(&str, &str)] = built_in![
    "robots/agv_omni.toml",
    "robots/amr.toml",
    "robots/arm6.toml",
    "robots/arm6.urdf",
    "robots/quadcopter.toml",
    "scenes/drone_course.toml",
    "scenes/empty.toml",
    "scenes/factory.toml",
    "scenes/home.toml",
    "scenes/hospital.toml",
    "scenes/office.toml",
    "scenes/warehouse.toml",
    "scenes/workcell.toml",
];

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(default)]
pub struct Settings {
    pub check_for_updates: bool,
    /// Of the real robots, by the names of their files.
    pub addresses: BTreeMap<String, String>,
    pub namespace: String,
    /// The first-start tips were shown and closed.
    pub welcomed: bool,
    pub graphics: Graphics,
    pub theme: Theme,
    /// The robots and scenes used last, the newest first.
    pub recent: Vec<(PathBuf, PathBuf)>,
    /// The folders that files were chosen from lately, the newest first.
    pub recent_folders: Vec<PathBuf>,
    /// The AI that writes programs, answers about runs and drives.
    pub ai: crate::ai::Choice,
}

/// The colours of the panels and menus.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Theme {
    #[default]
    Dark,
    Light,
}

/// How much the 3D view draws.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Graphics {
    /// No shadows or smooth edges, for slow computers and long battery life.
    #[default]
    Light,
    /// Shadows and smooth edges.
    Full,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            check_for_updates: true,
            addresses: BTreeMap::new(),
            namespace: String::new(),
            welcomed: false,
            graphics: Graphics::Light,
            theme: Theme::Dark,
            recent: Vec::new(),
            recent_folders: Vec::new(),
            ai: crate::ai::Choice::default(),
        }
    }
}

pub struct Library {
    folder: PathBuf,
    pub robots: Vec<PathBuf>,
    pub scenes: Vec<PathBuf>,
}

impl Library {
    pub fn open(folder: Option<PathBuf>) -> anyhow::Result<Self> {
        let folder = match folder {
            Some(f) => f,
            None => beside_the_app()?.join("Robo-Sim Data"),
        };
        for (file, content) in BUILT_IN {
            let path = folder.join(file);
            if !path.exists() {
                fs::create_dir_all(path.parent().expect("files are in folders"))
                    .and_then(|()| fs::write(&path, content))
                    .with_context(|| {
                        format!(
                            "Cannot write to {}. Move the app to another folder.",
                            folder.display()
                        )
                    })?;
            }
        }
        let mut library = Self {
            folder,
            robots: Vec::new(),
            scenes: Vec::new(),
        };
        library.refresh();
        Ok(library)
    }

    /// Looks for files that were added or removed.
    pub fn refresh(&mut self) {
        self.robots = toml_files(&self.robots_folder());
        // Robots with a 3D model have a folder of their own.
        let folders = fs::read_dir(self.robots_folder()).into_iter().flatten();
        let packages = folders
            .filter_map(|e| Some(e.ok()?.path().join("robot.toml")))
            .filter(|f| f.is_file() && !id(f).starts_with('.'));
        self.robots.extend(packages);
        self.robots.sort_by_key(|f| id(f));
        self.scenes = toml_files(&self.folder.join("scenes"));
    }

    pub fn folder(&self) -> &Path {
        &self.folder
    }

    pub fn robots_folder(&self) -> PathBuf {
        self.folder.join("robots")
    }

    /// Maps that robots drew, one per scene: `<scene>.yaml` and an image.
    pub fn maps_folder(&self) -> PathBuf {
        self.folder.join("maps")
    }

    pub fn update_dir(&self) -> PathBuf {
        self.folder.join("update")
    }

    pub fn settings(&self) -> Settings {
        fs::read_to_string(self.folder.join("settings.toml"))
            .ok()
            .and_then(|text| toml::from_str(&text).ok())
            .unwrap_or_default()
    }

    pub fn save_settings(&self, settings: &Settings) {
        if let Ok(text) = toml::to_string(settings) {
            let _ = fs::write(self.folder.join("settings.toml"), text);
        }
    }
}

/// The folder of the executable, or of the app bundle on macOS.
fn beside_the_app() -> anyhow::Result<PathBuf> {
    let exe = std::env::current_exe()?;
    let app = exe
        .ancestors()
        .find(|p| p.extension().is_some_and(|e| e == "app"))
        .unwrap_or(&exe);
    Ok(app.parent().context("The app has no folder")?.to_owned())
}

fn toml_files(folder: &Path) -> Vec<PathBuf> {
    let mut files: Vec<PathBuf> = fs::read_dir(folder)
        .into_iter()
        .flatten()
        .filter_map(|e| Some(e.ok()?.path()))
        .filter(|p| p.extension().is_some_and(|e| e == "toml"))
        .collect();
    files.sort();
    files
}

/// The short name of a robot or scene file, as used in the library.
pub fn id(path: &Path) -> String {
    let named = if path.ends_with("robot.toml") {
        path.parent()
    } else {
        None
    };
    let name = named.map_or(path.file_stem(), Path::file_name);
    name.unwrap_or_default().to_string_lossy().into_owned()
}

pub fn label(path: &Path) -> String {
    id(path).replace('_', " ")
}
