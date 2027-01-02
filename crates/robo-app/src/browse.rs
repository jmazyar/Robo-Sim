//! A file browser that the app draws itself: places to start from, the
//! folders used lately, and the folders and files of the wanted kinds.

use crate::text_menu;
use crate::theme::red;
use bevy_egui::egui;
use egui::RichText;
use std::path::{Path, PathBuf};

/// How many recent folders the settings keep.
pub const RECENT: usize = 8;

const PATH: &str = "The folder shown. Type or paste a folder or a file here, and press Enter.";
const UP: &str = "Go to the folder that this one is in";
const TOP_FOLDER: &str = "This is the top folder.";
const NAME_FIRST: &str = "Enter a file name first.";
const HIDDEN: &str = "Also show the files and folders whose names start with a dot. They are \
                      usually hidden.";
const FILTER: &str = "Shows only the names that contain this";
const HOW: &str = "A click selects. A double click opens a folder, or chooses a file.";
const NAME: &str = "The name of the file to save. Its folder is the one shown above.";

/// One line of the list: a folder or a file.
#[derive(Clone, Debug, PartialEq)]
pub struct Entry {
    pub path: PathBuf,
    pub name: String,
    pub folder: bool,
    /// In bytes. 0 for folders.
    pub size: u64,
}

pub struct Browser {
    title: String,
    /// In lower case. Empty shows all files.
    extensions: Vec<String>,
    /// Where to start from: home, its usual folders, the data folder, and
    /// on Windows the drives.
    places: Vec<(String, PathBuf)>,
    folder: PathBuf,
    /// The path field, as typed.
    typed: String,
    filter: String,
    hidden: bool,
    /// The folder and the hidden setting that `entries` were read with.
    listed: Option<(PathBuf, bool)>,
    entries: Vec<Entry>,
    /// Why the folder could not be read.
    error: Option<String>,
    /// Why the typed path could not be opened.
    note: Option<String>,
    selected: Option<PathBuf>,
    /// The file name to save as, in a browser that saves. None in one that
    /// opens.
    name: Option<String>,
}

impl Browser {
    /// A browser for files with these extensions, which shows `folder`
    /// first. The data folder is one of the places to start from.
    pub fn new(title: &str, extensions: &[&str], folder: PathBuf, data: &Path) -> Self {
        Self {
            title: title.to_owned(),
            extensions: extensions.iter().map(|e| e.to_lowercase()).collect(),
            places: places(data),
            typed: folder.display().to_string(),
            folder,
            filter: String::new(),
            hidden: false,
            listed: None,
            entries: Vec::new(),
            error: None,
            note: None,
            selected: None,
            name: None,
        }
    }

    /// A browser that saves: it has a field for the file name, `name` at
    /// first, and a Save button.
    pub fn saving(mut self, name: &str) -> Self {
        self.name = Some(name.to_owned());
        self
    }

    /// The folder shown.
    pub fn folder(&self) -> &Path {
        &self.folder
    }

    /// The file that a click selected.
    pub fn selected(&self) -> Option<&Path> {
        self.selected.as_deref()
    }

    /// Shows this folder.
    pub fn open(&mut self, folder: PathBuf) {
        self.typed = folder.display().to_string();
        self.folder = folder;
        self.filter.clear();
        self.note = None;
        self.selected = None;
    }

    /// Shows this file selected, in its folder.
    pub fn select(&mut self, file: &Path) {
        if let Some(parent) = file.parent()
            && !parent.as_os_str().is_empty()
        {
            self.open(parent.to_owned());
        }
        self.selected = Some(file.to_owned());
    }

    /// Reads the folder, only when it or the hidden setting changed.
    fn list(&mut self) {
        let now = (self.folder.clone(), self.hidden);
        if self.listed.as_ref() == Some(&now) {
            return;
        }
        match read(&self.folder, &self.extensions, self.hidden) {
            Ok(entries) => {
                self.entries = entries;
                self.error = None;
            }
            Err(e) => {
                self.entries.clear();
                self.error = Some(e);
            }
        }
        self.listed = Some(now);
    }

    /// Goes to the typed folder, or selects the typed file.
    fn go_typed(&mut self) {
        let typed = PathBuf::from(self.typed.trim().trim_matches('"'));
        if typed.as_os_str().is_empty() || typed == self.folder {
            return;
        }
        if typed.is_dir() {
            self.open(typed);
        } else if typed.is_file() {
            self.select(&typed);
        } else {
            self.note = Some("There is no folder or file with this path.".into());
        }
    }

    /// Draws the browser. Returns the file that a double click chose, or in
    /// a browser that saves, the file to save.
    pub fn show(&mut self, ui: &mut egui::Ui, recent: &[PathBuf]) -> Option<PathBuf> {
        self.list();
        let mut go = None;
        ui.label(RichText::new(&self.title).strong());
        ui.horizontal(|ui| {
            let up = self.folder.parent().map(Path::to_owned);
            let button = ui.add_enabled(up.is_some(), egui::Button::new("Up"));
            let button = button.on_disabled_hover_text(TOP_FOLDER);
            if button.on_hover_text(UP).clicked() {
                go = up;
            }
            let width = ui.available_width();
            let field = egui::TextEdit::singleline(&mut self.typed).desired_width(width);
            let field = ui.add(field).on_hover_text(PATH);
            text_menu::menu(&field, true);
            if field.lost_focus() {
                self.go_typed();
            }
        });
        if let Some(note) = &self.note {
            ui.colored_label(red(), note);
        }
        ui.horizontal_wrapped(|ui| {
            ui.weak("Start in:");
            for (name, folder) in &self.places {
                let button = ui.small_button(name);
                if button.on_hover_text(folder.display().to_string()).clicked() {
                    go = Some(folder.clone());
                }
            }
            if !recent.is_empty() {
                egui::ComboBox::from_id_salt("recent folders")
                    .selected_text("Recent")
                    .show_ui(ui, |ui| {
                        for folder in recent {
                            let text = folder.display().to_string();
                            if ui.selectable_label(false, text).clicked() {
                                go = Some(folder.clone());
                            }
                        }
                    });
            }
        });
        ui.horizontal(|ui| {
            let field = egui::TextEdit::singleline(&mut self.filter)
                .hint_text("Find by name")
                .desired_width(160.0);
            text_menu::menu(&ui.add(field).on_hover_text(FILTER), true);
            ui.checkbox(&mut self.hidden, "Show hidden")
                .on_hover_text(HIDDEN);
        });
        let (mut clicked, mut chosen) = (None, None);
        egui::ScrollArea::vertical()
            .max_height(220.0)
            .auto_shrink(false)
            .show(ui, |ui| {
                if let Some(error) = &self.error {
                    ui.colored_label(red(), error);
                    return;
                }
                let shown = (self.entries.iter()).filter(|e| fits(&e.name, &self.filter));
                let mut any = false;
                for entry in shown {
                    any = true;
                    let on = self.selected.as_deref() == Some(entry.path.as_path());
                    let (name, size) = if entry.folder {
                        (RichText::new(&entry.name).strong(), "folder".to_owned())
                    } else {
                        (RichText::new(&entry.name), size_text(entry.size))
                    };
                    let row = ui.horizontal(|ui| {
                        let row = ui.selectable_label(on, name);
                        ui.weak(size);
                        row
                    });
                    let row = row.inner.on_hover_text(HOW);
                    if row.double_clicked() {
                        chosen = Some(entry.clone());
                    } else if row.clicked() {
                        clicked = Some(entry.clone());
                    }
                }
                if !any {
                    ui.weak("No folders or fitting files here.");
                }
            });
        let mut picked = None;
        if let Some(entry) = clicked {
            if entry.folder {
                self.selected = None;
            } else {
                if let Some(name) = &mut self.name {
                    name.clone_from(&entry.name);
                }
                self.selected = Some(entry.path);
            }
        }
        if let Some(entry) = chosen {
            if entry.folder {
                go = Some(entry.path);
            } else {
                self.selected = Some(entry.path.clone());
                picked = Some(entry.path);
            }
        }
        if let Some(folder) = go {
            self.open(folder);
            self.list();
        }
        if let Some(name) = &mut self.name {
            let mut save = false;
            let file = self.folder.join(named(name, &self.extensions));
            let can = !name.trim().is_empty();
            ui.horizontal(|ui| {
                ui.label("File name").on_hover_text(NAME);
                let field = egui::TextEdit::singleline(name).desired_width(200.0);
                text_menu::menu(&ui.add(field).on_hover_text(NAME), true);
                let button = ui.add_enabled(can, egui::Button::new("Save"));
                save = button.on_disabled_hover_text(NAME_FIRST).clicked();
            });
            if file.is_file() {
                ui.weak("A file with this name is here already. Save replaces it.");
            }
            if save {
                picked = Some(file);
            }
        } else if let Some(file) = &self.selected {
            let name = file.file_name().unwrap_or_default().to_string_lossy();
            ui.label(format!("Chosen: {name}"));
        }
        picked
    }
}

/// Where a browser starts: in `last` if it is a folder, in the newest
/// recent folder that is there, in Downloads, or else in the data folder.
pub fn start(last: Option<&Path>, recent: &[PathBuf], data: &Path) -> PathBuf {
    let last = last.filter(|f| f.is_dir()).map(Path::to_owned);
    let recent = recent.iter().find(|f| f.is_dir()).cloned();
    let downloads = home().map(|h| h.join("Downloads"));
    let downloads = downloads.filter(|f| f.is_dir());
    let found = last.or(recent).or(downloads);
    found.unwrap_or_else(|| data.to_owned())
}

/// The user's home folder.
pub fn home() -> Option<PathBuf> {
    let home = std::env::var_os("HOME").or_else(|| std::env::var_os("USERPROFILE"));
    home.map(PathBuf::from)
}

/// Where to start from: home and its usual folders where they exist, the
/// data folder, and on Windows the drives.
fn places(data: &Path) -> Vec<(String, PathBuf)> {
    let mut all = Vec::new();
    if let Some(home) = home() {
        for name in ["Desktop", "Downloads", "Documents"] {
            let folder = home.join(name);
            if folder.is_dir() {
                all.push((name.to_owned(), folder));
            }
        }
        all.insert(0, ("Home".to_owned(), home));
    }
    all.push(("Data folder".to_owned(), data.to_owned()));
    if cfg!(windows) {
        for drive in drives(Path::is_dir) {
            all.push((drive.display().to_string(), drive));
        }
    }
    all
}

/// The drives A: to Z: for which `exists` holds.
fn drives(exists: impl Fn(&Path) -> bool) -> Vec<PathBuf> {
    (b'A'..=b'Z')
        .map(|letter| PathBuf::from(format!("{}:\\", letter as char)))
        .filter(|drive| exists(drive.as_path()))
        .collect()
}

/// The folders in `folder`, and its files with one of the `extensions`,
/// folders first.
fn read(folder: &Path, extensions: &[String], hidden: bool) -> Result<Vec<Entry>, String> {
    let all = std::fs::read_dir(folder);
    let all = all.map_err(|e| format!("This folder cannot be read: {e}"))?;
    let mut entries = Vec::new();
    for item in all.flatten() {
        let name = item.file_name().to_string_lossy().into_owned();
        if !hidden && name.starts_with('.') {
            continue;
        }
        let path = item.path();
        // It follows links. Broken ones are left out.
        let Ok(about) = std::fs::metadata(&path) else {
            continue;
        };
        let folder = about.is_dir();
        if folder || wanted(&path, extensions) {
            let size = if folder { 0 } else { about.len() };
            entries.push(Entry {
                path,
                name,
                folder,
                size,
            });
        }
    }
    sort(&mut entries);
    Ok(entries)
}

/// Whether the file has one of the extensions, in any case. With none,
/// every file is wanted.
fn wanted(file: &Path, extensions: &[String]) -> bool {
    let ext = file.extension().map(|e| e.to_string_lossy().to_lowercase());
    extensions.is_empty() || ext.is_some_and(|e| extensions.contains(&e))
}

/// The file name typed, without folders, and with the first of the
/// extensions when it has none of them.
fn named(typed: &str, extensions: &[String]) -> String {
    let name = Path::new(typed.trim()).file_name();
    let name = name.map_or_else(String::new, |n| n.to_string_lossy().into_owned());
    match extensions.first() {
        Some(ext) if !name.is_empty() && !wanted(Path::new(&name), extensions) => {
            format!("{name}.{ext}")
        }
        _ => name,
    }
}

/// Folders first, then files, each by name in any case.
fn sort(entries: &mut [Entry]) {
    entries.sort_by_cached_key(|e| (!e.folder, e.name.to_lowercase()));
}

/// Whether a name contains what was typed to find, in any case.
fn fits(name: &str, filter: &str) -> bool {
    let filter = filter.trim().to_lowercase();
    filter.is_empty() || name.to_lowercase().contains(&filter)
}

/// A file's size, for people.
fn size_text(bytes: u64) -> String {
    const KB: f64 = 1024.0;
    let b = bytes as f64;
    if b < KB {
        format!("{bytes} bytes")
    } else if b < KB * KB {
        format!("{:.1} KB", b / KB)
    } else if b < KB * KB * KB {
        format!("{:.1} MB", b / (KB * KB))
    } else {
        format!("{:.1} GB", b / (KB * KB * KB))
    }
}

/// Puts `folder` first in the recent folders, once, and keeps only the
/// newest.
pub fn remember(recent: &mut Vec<PathBuf>, folder: PathBuf) {
    recent.retain(|f| *f != folder);
    recent.insert(0, folder);
    recent.truncate(RECENT);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(name: &str, folder: bool) -> Entry {
        Entry {
            path: PathBuf::from(name),
            name: name.to_owned(),
            folder,
            size: 0,
        }
    }

    #[test]
    fn files_of_the_wanted_kinds_are_found_in_any_case() {
        let wanted_kinds = ["stl".to_owned(), "obj".to_owned()];
        assert!(wanted(Path::new("part.stl"), &wanted_kinds));
        assert!(wanted(Path::new("PART.STL"), &wanted_kinds));
        assert!(wanted(Path::new("a/b/machine.Obj"), &wanted_kinds));
        assert!(!wanted(Path::new("notes.txt"), &wanted_kinds));
        assert!(!wanted(Path::new("stl"), &wanted_kinds));
    }

    #[test]
    fn without_extensions_every_file_is_wanted() {
        assert!(wanted(Path::new("notes.txt"), &[]));
        assert!(wanted(Path::new("README"), &[]));
    }

    #[test]
    fn folders_come_before_files_and_names_sort_in_any_case() {
        let mut entries = vec![
            entry("b.stl", false),
            entry("Zebra", true),
            entry("A.stl", false),
            entry("apples", true),
        ];
        sort(&mut entries);
        let names: Vec<&str> = entries.iter().map(|e| e.name.as_str()).collect();
        assert_eq!(names, ["apples", "Zebra", "A.stl", "b.stl"]);
    }

    #[test]
    fn finding_by_name_ignores_case_and_spaces() {
        assert!(fits("Robot_Arm.STL", " arm "));
        assert!(fits("anything", ""));
        assert!(!fits("table.stl", "chair"));
    }

    #[test]
    fn sizes_read_like_people_say_them() {
        assert_eq!(size_text(500), "500 bytes");
        assert_eq!(size_text(1536), "1.5 KB");
        assert_eq!(size_text(5 * 1024 * 1024), "5.0 MB");
        assert_eq!(size_text(3 * 1024 * 1024 * 1024), "3.0 GB");
    }

    #[test]
    fn drives_are_the_letters_that_exist() {
        let exists = |p: &Path| p == Path::new("C:\\") || p == Path::new("E:\\");
        let want = [PathBuf::from("C:\\"), PathBuf::from("E:\\")];
        assert_eq!(drives(exists), want);
    }

    #[cfg(windows)]
    #[test]
    fn the_system_drive_is_listed_on_windows() {
        let all = drives(Path::is_dir);
        assert!(all.iter().any(|d| d.is_dir()));
    }

    #[test]
    fn a_saved_file_gets_its_extension_and_no_folders() {
        let py = ["py".to_owned()];
        assert_eq!(named(" robot ", &py), "robot.py");
        assert_eq!(named("Robot.PY", &py), "Robot.PY");
        assert_eq!(named("../programs/go.py", &py), "go.py");
        assert_eq!(named("notes", &[]), "notes");
        assert_eq!(named("  ", &py), "");
    }

    #[test]
    fn the_browser_starts_where_it_was_last() {
        let here = std::env::temp_dir();
        let gone = here.join("robo-sim-browse-no-such-folder");
        let data = PathBuf::from("data");
        assert_eq!(start(Some(here.as_path()), &[], &data), here);
        assert_eq!(
            start(Some(gone.as_path()), std::slice::from_ref(&here), &data),
            here
        );
    }

    #[test]
    fn a_recent_folder_moves_to_the_front_once() {
        let mut recent = vec![PathBuf::from("a"), PathBuf::from("b")];
        remember(&mut recent, PathBuf::from("b"));
        assert_eq!(recent, [PathBuf::from("b"), PathBuf::from("a")]);
        for i in 0..20 {
            remember(&mut recent, PathBuf::from(i.to_string()));
        }
        assert_eq!(recent.len(), RECENT);
        assert_eq!(recent[0], PathBuf::from("19"));
    }

    #[test]
    fn a_folder_lists_its_folders_and_fitting_files_only() {
        let at = std::env::temp_dir().join(format!("robo-sim-browse-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&at);
        std::fs::create_dir_all(at.join("parts")).unwrap();
        std::fs::create_dir_all(at.join(".secret")).unwrap();
        std::fs::write(at.join("Machine.STL"), b"solid").unwrap();
        std::fs::write(at.join("notes.txt"), b"hello").unwrap();
        std::fs::write(at.join(".hidden.stl"), b"solid").unwrap();
        let kinds = ["stl".to_owned()];
        let shown = read(&at, &kinds, false);
        let all = read(&at, &kinds, true);
        let _ = std::fs::remove_dir_all(&at);
        let names = |r: Result<Vec<Entry>, String>| -> Vec<String> {
            r.unwrap().into_iter().map(|e| e.name).collect()
        };
        assert_eq!(names(shown), ["parts", "Machine.STL"]);
        let want = [".secret", "parts", ".hidden.stl", "Machine.STL"];
        assert_eq!(names(all), want);
    }

    #[test]
    fn a_folder_that_cannot_be_read_says_so() {
        let missing = std::env::temp_dir().join("robo-sim-browse-no-such-folder");
        let error = read(&missing, &[], false).unwrap_err();
        assert!(error.starts_with("This folder cannot be read"));
    }
}
