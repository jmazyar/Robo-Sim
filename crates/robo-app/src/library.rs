//! The robots and scenes the app offers, and its settings. Everything lives in
//! one folder beside the app, so it can be carried around and edited.

use crate::files::write_atomic;
use anyhow::Context;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::ffi::OsStr;
use std::fs;
use std::io::ErrorKind;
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
    "robots/boat.toml",
    "robots/quadcopter.toml",
    "scenes/drone_course.toml",
    "scenes/empty.toml",
    "scenes/factory.toml",
    "scenes/harbour.toml",
    "scenes/hills.toml",
    "scenes/home.toml",
    "scenes/hospital.toml",
    "scenes/inspection.toml",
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
    /// The addresses that each robot was connected to lately, the newest
    /// first, by the names of their files.
    pub recent_addresses: BTreeMap<String, Vec<String>>,
    pub namespace: String,
    /// The first-start tips were shown and closed.
    pub welcomed: bool,
    pub graphics: Graphics,
    #[serde(deserialize_with = "theme_or_dark")]
    pub theme: Theme,
    /// The robots and scenes used last, the newest first.
    pub recent: Vec<(PathBuf, PathBuf)>,
    /// The folders that files were chosen from lately, the newest first.
    pub recent_folders: Vec<PathBuf>,
    /// The AI that writes programs, answers about runs and drives.
    pub ai: crate::ai::Choice,
    /// How the app shows angles. Files keep their own units.
    pub angles: Angles,
    /// Which Python runs programs, the AI and listening.
    pub python: WhichPython,
    /// The side panel's width, in points, as it was dragged.
    pub panel_width: f32,
    /// The side panel is folded away to the left.
    pub panel_hidden: bool,
    /// The robot used last, by its name, to start with next time.
    pub last_robot: String,
    /// The scene used last, by its name, to start with next time.
    pub last_scene: String,
    /// The toolbar over the 3D view is folded away to one button.
    pub toolbar_folded: bool,
    /// The toolbar over the 3D view is hidden, from View > Toolbar.
    pub toolbar_hidden: bool,
    /// Where simulated sensors take their measurements from, when not from
    /// the simulation: a webcam, say. By robot, sensor kind and name, as
    /// `sources::key` makes them.
    pub live_sources: BTreeMap<String, crate::sources::Source>,
    // Settings added later: files without them get the values of
    // `Settings::default`, by the `serde(default)` of the whole struct.
    /// The size of the text and the controls: 1.0 to 2.0.
    pub ui_scale: f32,
    /// A drag up or down in the 3D view tilts the camera the other way.
    pub invert_drag: bool,
    /// The mouse wheel zooms the other way.
    pub invert_zoom: bool,
    /// How fast the 3D camera turns, moves and zooms: 1.0 as when new.
    pub turn_speed: f32,
    pub move_speed: f32,
    pub zoom_speed: f32,
    /// The most frames a second the app draws: 0 for no limit.
    pub frame_limit: u32,
    /// Draws few frames while another window is in front, to save power.
    pub slow_in_background: bool,
    /// Runs are recorded by themselves when the robot is sent somewhere or a
    /// program starts.
    pub record_every_run: bool,
    /// A recording ends after this many minutes.
    pub longest_recording: u32,
    /// The program shown is saved every this many minutes: 0 for never.
    pub autosave_minutes: u32,
}

/// Which Python the app uses.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum WhichPython {
    /// Robo-Sim's own, once it is set up, and the computer's until then.
    #[default]
    Own,
    Computer,
}

/// How the app shows and takes angles: in degrees or in radians. Files keep
/// their own units: degrees in scene and suite files, and in robot files
/// for all but turn rates and joints, which are in radians.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Angles {
    #[default]
    Degrees,
    Radians,
}

impl Angles {
    /// An angle in degrees, as it is shown.
    pub fn show(self, degrees: f64) -> f64 {
        match self {
            Angles::Degrees => degrees,
            Angles::Radians => degrees.to_radians(),
        }
    }

    /// An angle as it was entered, in degrees.
    pub fn take(self, shown: f64) -> f64 {
        match self {
            Angles::Degrees => shown,
            Angles::Radians => shown.to_degrees(),
        }
    }

    /// What follows the number.
    pub fn unit(self) -> &'static str {
        match self {
            Angles::Degrees => "°",
            Angles::Radians => " rad",
        }
    }

    /// The unit's name in a graph's series, such as "Joint 1 deg".
    pub fn name(self) -> &'static str {
        match self {
            Angles::Degrees => "deg",
            Angles::Radians => "rad",
        }
    }

    /// How many decimals are worth showing.
    pub fn decimals(self) -> usize {
        match self {
            Angles::Degrees => 0,
            Angles::Radians => 2,
        }
    }

    /// An angle in degrees as text, such as "90°" or "1.57 rad".
    pub fn text(self, degrees: f64) -> String {
        let decimals = self.decimals();
        let shown = self.show(degrees);
        // Not "-0°".
        let shown = if shown.abs() < 0.5 * 0.1f64.powi(decimals as i32) {
            0.0
        } else {
            shown
        };
        format!("{shown:.decimals$}{}", self.unit())
    }
}

/// The colours of the panels and menus. Their names, hints and colours are in
/// theme.rs.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Theme {
    /// Also for a style this version does not know: see [`theme_or_dark`].
    #[default]
    Dark,
    Light,
    BlueDark,
    BlueLight,
    GreenDark,
    WarmLight,
    HighContrast,
}

/// The style kept in the settings, or Dark for one that this version does
/// not know, such as one from a newer version, so that the other settings
/// still load.
fn theme_or_dark<'de, D: serde::Deserializer<'de>>(from: D) -> Result<Theme, D::Error> {
    Ok(Theme::deserialize(from).unwrap_or_default())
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
            recent_addresses: BTreeMap::new(),
            namespace: String::new(),
            welcomed: false,
            graphics: Graphics::Light,
            theme: Theme::Dark,
            recent: Vec::new(),
            recent_folders: Vec::new(),
            ai: crate::ai::Choice::default(),
            angles: Angles::Degrees,
            python: WhichPython::Own,
            panel_width: crate::panel::PANEL_WIDTH,
            panel_hidden: false,
            last_robot: String::new(),
            last_scene: String::new(),
            toolbar_folded: false,
            toolbar_hidden: false,
            live_sources: BTreeMap::new(),
            ui_scale: 1.0,
            invert_drag: false,
            invert_zoom: false,
            turn_speed: 1.0,
            move_speed: 1.0,
            zoom_speed: 1.0,
            frame_limit: 0,
            slow_in_background: false,
            record_every_run: true,
            longest_recording: 30,
            autosave_minutes: 0,
        }
    }
}

/// How many recent addresses each robot keeps.
const RECENT_ADDRESSES: usize = 5;

impl Settings {
    /// Keeps `address` as the robot's newest, once.
    pub fn remember_address(&mut self, robot: &str, address: &str) {
        let address = address.trim();
        if address.is_empty() {
            return;
        }
        let list = self.recent_addresses.entry(robot.to_owned()).or_default();
        list.retain(|a| a != address);
        list.insert(0, address.to_owned());
        list.truncate(RECENT_ADDRESSES);
    }
}

/// Files that were put away: where each was, and where it went.
pub type Moved = Vec<(PathBuf, PathBuf)>;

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

    /// Moves a scene to the Deleted folder, and the map drawn in it to
    /// Deleted/maps, and lists the files again.
    /// Returns what moved where, to bring it back.
    pub fn put_away(&mut self, file: &Path) -> anyhow::Result<Moved> {
        let deleted = self.folder.join("Deleted");
        let mut moved = vec![(file.to_owned(), move_into(file, &deleted)?)];
        for ext in ["yaml", "pgm"] {
            let map = self.maps_folder().join(format!("{}.{ext}", id(file)));
            if map.is_file() {
                let to = move_into(&map, &deleted.join("maps"))?;
                moved.push((map, to));
            }
        }
        self.refresh();
        Ok(moved)
    }

    /// Moves files that were put away back where they were, and lists the
    /// files again. A file that is there again is not written over: it says
    /// so, and brings back the others.
    pub fn bring_back(&mut self, moved: &[(PathBuf, PathBuf)]) -> anyhow::Result<()> {
        let mut result = Ok(());
        for (from, to) in moved {
            if let Err(e) = move_back(from, to)
                && result.is_ok()
            {
                result = Err(e);
            }
        }
        self.refresh();
        result
    }

    /// Gives a scene a new name: the name inside it, its file and the map
    /// drawn in it, and lists the files again. Returns the scene's new file.
    /// Nothing is written over: another scene or map of the new name stops it.
    pub fn rename_scene(&mut self, file: &Path, name: &str) -> anyhow::Result<PathBuf> {
        let name = name.trim();
        let new = crate::editor::file_name(name);
        anyhow::ensure!(!new.is_empty(), "the name needs a letter or a digit");
        let old = id(file);
        // Only the name inside changes when the file's name stays.
        let same = new.eq_ignore_ascii_case(&old);
        let to = if same {
            file.to_owned()
        } else {
            file.with_file_name(format!("{new}.toml"))
        };
        let maps = self.maps_folder();
        let map = |id: &str, ext: &str| maps.join(format!("{id}.{ext}"));
        if !same {
            anyhow::ensure!(!to.exists(), "there is a scene called {new} already");
            let taken = map(&new, "yaml").exists() || map(&new, "pgm").exists();
            anyhow::ensure!(!taken, "there is a map called {new} already");
        }
        let text = fs::read_to_string(file)?;
        write_atomic(&to, with_name(&text, name))?;
        if !same {
            fs::remove_file(file)?;
            let image = map(&old, "pgm");
            if image.is_file() {
                fs::rename(&image, map(&new, "pgm"))?;
            }
            let yaml = map(&old, "yaml");
            if yaml.is_file() {
                let text = fs::read_to_string(&yaml)?;
                let from = format!("{old}.pgm");
                let text = with_image(&text, &from, &format!("{new}.pgm"));
                write_atomic(&map(&new, "yaml"), text)?;
                fs::remove_file(&yaml)?;
            }
        }
        self.refresh();
        Ok(to)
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

    /// The settings, and what to tell about them. Settings that cannot be
    /// read are kept aside as settings.toml.bad, and the app starts with the
    /// usual ones, so that the next save does not lose them.
    pub fn settings(&self) -> (Settings, Option<String>) {
        let file = self.folder.join("settings.toml");
        let why = match fs::read_to_string(&file) {
            Ok(text) => match toml::from_str(&text) {
                Ok(settings) => return (settings, None),
                Err(e) => e.to_string(),
            },
            Err(e) if e.kind() == ErrorKind::NotFound => return (Settings::default(), None),
            Err(e) => e.to_string(),
        };
        let bad = self.folder.join("settings.toml.bad");
        let told = match fs::rename(&file, &bad) {
            Ok(()) => format!(
                "The settings could not be read, so the usual ones are used. The old ones \
                 are kept in {}. {why}",
                bad.display()
            ),
            Err(_) => format!(
                "The settings in {} could not be read, so the usual ones are used. {why}",
                file.display()
            ),
        };
        (Settings::default(), Some(told))
    }

    /// Saves the settings whole, or leaves the old ones as they were.
    pub fn save_settings(&self, settings: &Settings) {
        let file = self.folder.join("settings.toml");
        let saved = toml::to_string(settings).map_err(std::io::Error::other);
        if let Err(e) = saved.and_then(|text| write_atomic(&file, text)) {
            eprintln!("The settings were not saved in {}: {e}", file.display());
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

/// Where Start fresh moves everything: a new folder beside the data
/// `folder`, named after it and the time, such as "Robo-Sim Data backup
/// 2026-12-30 14-05". No colons, which Windows does not take in names.
pub fn backup_folder(folder: &Path) -> PathBuf {
    let absolute = std::path::absolute(folder);
    let folder = absolute.unwrap_or_else(|_| folder.to_owned());
    let name = folder.file_name().unwrap_or_default().to_string_lossy();
    let stamp = chrono::Local::now().format("%Y-%m-%d %H-%M").to_string();
    let beside = folder.parent().unwrap_or(folder.as_path());
    let mut backup = beside.join(format!("{name} backup {stamp}"));
    for n in 2.. {
        if !backup.exists() {
            break;
        }
        backup = beside.join(format!("{name} backup {stamp} ({n})"));
    }
    backup
}

/// Moves everything in the data `folder` into the new folder `backup`, but
/// for the entries named in `keep`, so that the app starts as new. Nothing
/// is deleted. When the folder beside cannot be made, such as for want of
/// permission, it is made inside the data folder instead. Returns where
/// everything went, and what stayed because it could not be moved, such as
/// a file that another program has open on Windows.
pub fn move_all(
    folder: &Path,
    backup: &Path,
    keep: &[&OsStr],
) -> anyhow::Result<(PathBuf, Vec<String>)> {
    let name = backup
        .file_name()
        .context("the backup folder has no name")?;
    let backup = match fs::create_dir(backup) {
        Ok(()) => backup.to_owned(),
        Err(_) => {
            let inside = folder.join(name);
            if let Err(e) = fs::create_dir(&inside) {
                anyhow::bail!("{} could not be made: {e}", inside.display());
            }
            inside
        }
    };
    let mut stayed = Vec::new();
    for entry in fs::read_dir(folder)? {
        let from = entry?.path();
        let Some(file) = from.file_name() else {
            continue;
        };
        if from == backup || keep.contains(&file) {
            continue;
        }
        if let Err(e) = fs::rename(&from, backup.join(file)) {
            stayed.push(format!("{} ({e})", file.to_string_lossy()));
        }
    }
    Ok((backup, stayed))
}

/// Moves `file` into `folder`, under a name that no file there has yet.
/// Returns where it went.
fn move_into(file: &Path, folder: &Path) -> anyhow::Result<PathBuf> {
    fs::create_dir_all(folder)?;
    let name = file.file_name().context("not a file")?;
    let ext = file.extension().unwrap_or_default().to_string_lossy();
    let mut to = folder.join(name);
    for n in 2.. {
        if !to.exists() {
            break;
        }
        to = folder.join(format!("{} ({n}).{ext}", id(file)));
    }
    fs::rename(file, &to)?;
    Ok(to)
}

/// Moves `to` back to `from`, unless a file is at `from` again.
fn move_back(from: &Path, to: &Path) -> anyhow::Result<()> {
    let name = from.file_name().unwrap_or_default().to_string_lossy();
    anyhow::ensure!(!from.exists(), "{name} is there again");
    if let Some(folder) = from.parent() {
        fs::create_dir_all(folder)?;
    }
    fs::rename(to, from).with_context(|| format!("{name} was not brought back"))?;
    Ok(())
}

/// A scene file's text with `name` as its name: the `name = ` line above the
/// first table is replaced, or one is added at the top. Comments and the rest
/// stay as they were.
fn with_name(text: &str, name: &str) -> String {
    let mut quoted = String::from("name = \"");
    for c in name.chars().filter(|c| !c.is_control()) {
        if c == '"' || c == '\\' {
            quoted.push('\\');
        }
        quoted.push(c);
    }
    quoted.push('"');
    let mut lines: Vec<&str> = Vec::new();
    let (mut done, mut top) = (false, true);
    for line in text.lines() {
        let plain = line.trim_start();
        top &= !plain.starts_with('[');
        let key = plain.strip_prefix("name").map(str::trim_start);
        if top && !done && key.is_some_and(|rest| rest.starts_with('=')) {
            lines.push(&quoted);
            done = true;
        } else {
            lines.push(line);
        }
    }
    if !done {
        lines.insert(0, &quoted);
    }
    let mut text = lines.join("\n");
    text.push('\n');
    text
}

/// A map's YAML text with its image `from` called `to`.
fn with_image(text: &str, from: &str, to: &str) -> String {
    let mut out = String::new();
    for line in text.lines() {
        let image = line.strip_prefix("image:").unwrap_or_default();
        if image.trim().trim_matches(['"', '\'']) == from {
            out.push_str("image: ");
            out.push_str(to);
        } else {
            out.push_str(line);
        }
        out.push('\n');
    }
    out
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn old_settings_still_load() {
        let old = r#"
check_for_updates = false
namespace = "robot1"

[addresses]
amr = "tcp/192.168.1.20:7447"
"#;
        let settings: Settings = toml::from_str(old).unwrap();
        assert!(!settings.check_for_updates);
        assert_eq!(settings.addresses["amr"], "tcp/192.168.1.20:7447");
        assert!(settings.recent_addresses.is_empty());
        // The toolbar shows, unfolded, until it is folded or hidden.
        assert!(!settings.toolbar_folded && !settings.toolbar_hidden);
        // Settings added later take the values of a new app.
        assert_eq!(settings.ui_scale, 1.0);
        assert!(!settings.invert_drag && !settings.invert_zoom);
        let speeds = [
            settings.turn_speed,
            settings.move_speed,
            settings.zoom_speed,
        ];
        assert_eq!(speeds, [1.0; 3]);
        assert_eq!(settings.frame_limit, 0);
        assert!(!settings.slow_in_background);
        assert!(settings.record_every_run, "on unless turned off");
        assert_eq!(settings.longest_recording, 30);
        assert_eq!(settings.autosave_minutes, 0);
    }

    #[test]
    fn new_settings_are_kept() {
        let settings = Settings {
            ui_scale: 1.5,
            invert_zoom: true,
            zoom_speed: 2.0,
            frame_limit: 30,
            record_every_run: false,
            longest_recording: 5,
            autosave_minutes: 2,
            ..Settings::default()
        };
        let text = toml::to_string(&settings).unwrap();
        let back: Settings = toml::from_str(&text).unwrap();
        assert_eq!(back.ui_scale, 1.5);
        assert!(back.invert_zoom && !back.invert_drag);
        assert_eq!(back.zoom_speed, 2.0);
        assert_eq!(back.frame_limit, 30);
        assert!(!back.record_every_run);
        assert_eq!((back.longest_recording, back.autosave_minutes), (5, 2));
    }

    #[test]
    fn deleted_scenes_come_back() {
        let name = format!("robo-sim-undo-{}", std::process::id());
        let folder = std::env::temp_dir().join(name);
        let _ = fs::remove_dir_all(&folder);
        let mut library = Library::open(Some(folder.clone())).unwrap();
        let scene = folder.join("scenes").join("mine.toml");
        fs::write(&scene, "name = \"Mine\"\n").unwrap();
        fs::create_dir_all(library.maps_folder()).unwrap();
        let map = library.maps_folder().join("mine.yaml");
        fs::write(&map, "image: mine.pgm\n").unwrap();
        library.refresh();
        assert!(library.scenes.contains(&scene));
        let moved = library.put_away(&scene).unwrap();
        assert_eq!(moved.len(), 2, "the scene and its map");
        assert!(!scene.exists() && !map.exists());
        assert!(!library.scenes.contains(&scene));
        let deleted = folder.join("Deleted");
        assert!(moved.iter().all(|(_, to)| to.starts_with(&deleted)));
        library.bring_back(&moved).unwrap();
        assert!(scene.exists() && map.exists());
        assert!(library.scenes.contains(&scene));
        assert!(moved.iter().all(|(_, to)| !to.exists()));
        // A new scene of the same name is not written over.
        let moved = library.put_away(&scene).unwrap();
        fs::write(&scene, "new").unwrap();
        assert!(library.bring_back(&moved).is_err());
        assert_eq!(fs::read_to_string(&scene).unwrap(), "new");
        assert!(map.exists(), "the map still came back");
        let _ = fs::remove_dir_all(&folder);
    }

    #[test]
    fn renamed_scenes_keep_their_maps() {
        let name = format!("robo-sim-rename-{}", std::process::id());
        let folder = std::env::temp_dir().join(name);
        let _ = fs::remove_dir_all(&folder);
        let mut library = Library::open(Some(folder.clone())).unwrap();
        let scenes = folder.join("scenes");
        let scene = scenes.join("mine.toml");
        let text = "# My test\nname = \"Mine\"\nfloor = [4.0, 4.0]\n\n[[boxes]]\nname = \"box\"\n";
        fs::write(&scene, text).unwrap();
        fs::create_dir_all(library.maps_folder()).unwrap();
        let yaml = library.maps_folder().join("mine.yaml");
        fs::write(&yaml, "image: mine.pgm\nresolution: 0.05\n").unwrap();
        fs::write(library.maps_folder().join("mine.pgm"), "P5").unwrap();
        library.refresh();
        let new = library.rename_scene(&scene, " My \"big\" room ").unwrap();
        assert_eq!(new, scenes.join("my__big__room.toml"));
        assert!(!scene.exists() && !yaml.exists());
        assert!(library.scenes.contains(&new) && !library.scenes.contains(&scene));
        let renamed = fs::read_to_string(&new).unwrap();
        let expected = "# My test\nname = \"My \\\"big\\\" room\"\nfloor = [4.0, 4.0]\n\n\
                        [[boxes]]\nname = \"box\"\n";
        assert_eq!(renamed, expected);
        let maps = library.maps_folder();
        let map = fs::read_to_string(maps.join("my__big__room.yaml")).unwrap();
        assert_eq!(map, "image: my__big__room.pgm\nresolution: 0.05\n");
        assert!(maps.join("my__big__room.pgm").is_file());
        // Another scene of that name is not written over.
        let other = scenes.join("other.toml");
        fs::write(&other, "name = \"Other\"\n").unwrap();
        assert!(library.rename_scene(&other, "My  big  room").is_err());
        assert_eq!(fs::read_to_string(&other).unwrap(), "name = \"Other\"\n");
        // Only the name inside changes when the file keeps its name.
        let kept = library.rename_scene(&new, "MY \"BIG\" ROOM").unwrap();
        assert_eq!(kept, new);
        let inside = fs::read_to_string(&new).unwrap();
        assert!(inside.contains("name = \"MY \\\"BIG\\\" ROOM\""));
        assert!(library.rename_scene(&new, " ?! ").is_err(), "no letters");
        let _ = fs::remove_dir_all(&folder);
    }

    #[test]
    fn scenes_without_a_name_get_one() {
        assert_eq!(with_name("floor = 1\n", "A"), "name = \"A\"\nfloor = 1\n");
        let table = "[x]\nname = \"b\"\n";
        assert_eq!(with_name(table, "A"), format!("name = \"A\"\n{table}"));
    }

    #[test]
    fn starting_fresh_moves_everything_but_what_is_kept() {
        let name = format!("robo-sim-fresh-{}", std::process::id());
        let root = std::env::temp_dir().join(name);
        let _ = fs::remove_dir_all(&root);
        let folder = root.join("Robo-Sim Data");
        Library::open(Some(folder.clone())).unwrap();
        fs::create_dir_all(folder.join("python").join("env")).unwrap();
        fs::write(folder.join("settings.toml"), "welcomed = true\n").unwrap();
        let backup = backup_folder(&folder);
        let backup_name = backup.file_name().unwrap().to_string_lossy().into_owned();
        assert!(backup_name.starts_with("Robo-Sim Data backup "));
        assert!(!backup_name.contains(':'), "Windows takes no colons");
        let keep = [OsStr::new("python")];
        let (moved, stayed) = move_all(&folder, &backup, &keep).unwrap();
        assert_eq!(moved, backup);
        assert!(stayed.is_empty());
        assert!(backup.join("settings.toml").is_file() && backup.join("scenes").is_dir());
        let left: Vec<String> = (fs::read_dir(&folder).unwrap())
            .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
            .collect();
        assert_eq!(left, ["python"]);
        // The app starts as new: the sample robots and scenes are back.
        let library = Library::open(Some(folder.clone())).unwrap();
        assert!(!library.robots.is_empty() && !library.scenes.is_empty());
        assert!(!library.settings().0.welcomed);
        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn recent_addresses_are_kept_newest_first() {
        let mut settings = Settings::default();
        assert!(settings.recent_addresses.is_empty());
        for address in ["a:1", "b:2", "a:1", " ", "c:3", "d:4", "e:5", "f:6"] {
            settings.remember_address("amr", address);
        }
        let kept = &settings.recent_addresses["amr"];
        assert_eq!(kept, &["f:6", "e:5", "d:4", "c:3", "a:1"]);
        let text = toml::to_string(&settings).unwrap();
        let back: Settings = toml::from_str(&text).unwrap();
        assert_eq!(back.recent_addresses, settings.recent_addresses);
    }
}
