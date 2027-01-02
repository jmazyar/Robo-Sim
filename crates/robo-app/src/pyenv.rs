//! Robo-Sim's own Python, so that beginners need not install Python and its
//! packages themselves. uv, downloaded on first use, makes a virtual
//! environment with a Python of its own, all in `Robo-Sim Data/python`.
//! Removing that folder removes everything.

use crate::Show;
use crate::files::locked;
use crate::library::WhichPython;
use crate::panel::Files;
use crate::programs;
use crate::terminal::strip_ansi;
use crate::update::command;
use bevy::ecs::system::InMut;
use bevy::prelude::*;
use bevy_egui::egui;
use egui::RichText;
use sha2::{Digest, Sha256};
use std::collections::{BTreeSet, VecDeque};
use std::fs;
use std::io::{BufRead, BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, LazyLock, Mutex};

/// The uv that is downloaded, the same on every computer.
const UV_VERSION: &str = "0.14.0";
const UV: &str = if cfg!(windows) { "uv.exe" } else { "uv" };
/// The Python that the environment gets.
const PYTHON_VERSION: &str = "3.12";
const WORKING: &str = "Wait until the work on Robo-Sim's Python is done.";
const SET_UP_FIRST: &str = "Set up Robo-Sim's Python first, and wait while it is busy.";
const INSTALL_WHY: &str = "Tick extras that are not installed yet. Robo-Sim's Python must be set \
                           up, and not busy.";
const UPDATE_WHY: &str = "No extra is installed yet, or Robo-Sim's Python is busy.";
const REMOVE_WHY: &str = "Robo-Sim's Python is not set up, or it is busy.";
/// The extras that the Python package offers, in its pyproject.toml.
const PYPROJECT: &str = include_str!("../../../python/pyproject.toml");
/// How many lines of what the setup printed are kept.
const MOST_LINES: usize = 300;

const ABOUT: &str = "Programs, the AI and listening run in Python. Robo-Sim can set up a \
                     Python of its own, in its data folder, so that nothing else has to be \
                     installed.";
const SET_UP: &str = "Downloads uv and Python 3.12, about 60 MB, into the python folder of the \
                      data folder. Nothing is installed elsewhere on this computer.";
const NOT_YET: &str = "Robo-Sim's own Python is not set up yet, so this computer's is used.";
const NO_COMPUTER: &str = "None found. Install Python 3 from python.org, or choose Set up \
                           Robo-Sim's Python below.";
const EXTRAS_ABOUT: &str = "Python packages for more: tick what you need, then Install.";
const INSTALL: &str = "Installs the ticked extras into Robo-Sim's Python.";
const UPDATE: &str = "Updates the installed extras to their newest versions.";
const REMOVE: &str = "Deletes Robo-Sim's Python, its packages and its downloads. Programs then \
                      use this computer's Python.";
const TERMINAL: &str = "Type commands, such as pip install, with this Python.";
const NOT_SET_UP: &str = "Set up Robo-Sim's Python first.";
const FIRST_TIME: &str = "The first time, uv downloads Python. That takes a minute or so.";
/// What to do when Python did not start.
pub const NO_PYTHON: &str = "Install Python 3 from python.org, or choose Program > Python setup… \
                             > Set up Robo-Sim's Python.";

/// The extras, by their names in pyproject.toml: what each is called here,
/// and what it is for.
const NAMES: [(&str, &str, &str); 4] = [
    (
        "ai",
        "AI services",
        "Claude, and every other AI service or model on this computer.",
    ),
    (
        "yolo",
        "YOLO",
        "Finds everyday things in camera pictures: robosim.Yolo.",
    ),
    (
        "hf",
        "Hugging Face models",
        "Models from the Hugging Face Hub that recognize things: robosim.HuggingFace. Large: \
         over 1 GB.",
    ),
    (
        "voice",
        "Voice",
        "Listening offline, for robot.listen and the Voice window.",
    ),
];

/// An extra of the Python package, with its packages.
struct Extra {
    name: String,
    label: &'static str,
    about: &'static str,
    packages: Vec<String>,
}

static EXTRAS: LazyLock<Vec<Extra>> = LazyLock::new(|| extras(PYPROJECT));

/// Whether Robo-Sim's own Python is chosen, from the settings.
static OWN: AtomicBool = AtomicBool::new(true);

/// Uses Robo-Sim's own Python, once it is set up, or the computer's.
pub fn choose(which: WhichPython) {
    OWN.store(which == WhichPython::Own, Ordering::Relaxed);
}

/// The folder with all of Robo-Sim's Python.
fn home(data: &Path) -> PathBuf {
    data.join("python")
}

pub fn env_dir(data: &Path) -> PathBuf {
    home(data).join("env")
}

pub fn uv_file(data: &Path) -> PathBuf {
    home(data).join("uv").join(UV)
}

/// The Python of the environment `env`.
fn env_python(env: &Path, windows: bool) -> PathBuf {
    if windows {
        env.join("Scripts").join("python.exe")
    } else {
        env.join("bin").join("python")
    }
}

/// Robo-Sim's own Python, when it is chosen and set up.
pub fn own_python(data: &Path) -> Option<PathBuf> {
    let python = env_python(&env_dir(data), cfg!(windows));
    (OWN.load(Ordering::Relaxed) && python.is_file()).then_some(python)
}

/// Keeps everything uv downloads and makes in the python folder.
pub fn uv_env(command: &mut Command, data: &Path) {
    let home = home(data);
    command
        .env("UV_PYTHON_INSTALL_DIR", home.join("pythons"))
        .env("UV_CACHE_DIR", home.join("cache"))
        .env("UV_PYTHON_BIN_DIR", home.join("bin"))
        .env("UV_TOOL_DIR", home.join("tools"))
        .env("UV_TOOL_BIN_DIR", home.join("bin"))
        // A Python of its own, not one of the computer's.
        .env("UV_PYTHON_PREFERENCE", "only-managed")
        .env("UV_PYTHON_INSTALL_REGISTRY", "0")
        .env("UV_NO_CONFIG", "1")
        .env("UV_NO_PROGRESS", "1")
        .env("NO_COLOR", "1");
}

/// uv's download for an operating system and processor, as Rust names them.
fn uv_asset(os: &str, arch: &str) -> Option<String> {
    if !matches!(arch, "x86_64" | "aarch64") {
        return None;
    }
    let target = match os {
        "windows" => "pc-windows-msvc.zip",
        "linux" => "unknown-linux-gnu.tar.gz",
        "macos" => "apple-darwin.tar.gz",
        _ => return None,
    };
    Some(format!("uv-{arch}-{target}"))
}

/// The checksum for `asset` in a `.sha256` file: a line with the hash, and
/// the file's name or nothing.
fn expected_sum(text: &str, asset: &str) -> Option<String> {
    text.lines().find_map(|line| {
        let mut words = line.split_whitespace();
        let hash = words.next()?;
        let name = words.next().map(|name| name.trim_start_matches('*'));
        let fits = name.is_none_or(|name| name == asset);
        let hex = hash.len() == 64 && hash.chars().all(|c| c.is_ascii_hexdigit());
        (fits && hex).then(|| hash.to_lowercase())
    })
}

fn sha256_hex(bytes: &[u8]) -> String {
    Sha256::digest(bytes)
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect()
}

/// The extras in pyproject.toml, in the order of [`NAMES`].
fn extras(pyproject: &str) -> Vec<Extra> {
    let project: toml::Table = toml::from_str(pyproject).unwrap_or_default();
    let table = project
        .get("project")
        .and_then(|p| p.get("optional-dependencies"))
        .and_then(toml::Value::as_table);
    let Some(table) = table else {
        return Vec::new();
    };
    let packages = |name: &str| -> Vec<String> {
        let list = table.get(name).and_then(toml::Value::as_array);
        let list = list.into_iter().flatten().filter_map(toml::Value::as_str);
        list.map(str::to_owned).collect()
    };
    let mut all: Vec<Extra> = NAMES
        .iter()
        .filter(|(name, ..)| table.contains_key(*name))
        .map(|&(name, label, about)| Extra {
            name: name.to_owned(),
            label,
            about,
            packages: packages(name),
        })
        .collect();
    // Any other, by its own name.
    for name in table.keys() {
        if !NAMES.iter().any(|(known, ..)| known == name) {
            all.push(Extra {
                name: name.clone(),
                label: "Other",
                about: "",
                packages: packages(name.as_str()),
            });
        }
    }
    all
}

/// A package's name as pip lists it: small letters, with dashes.
fn normal(package: &str) -> String {
    let name: String = (package.chars())
        .take_while(|&c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.'))
        .collect();
    name.to_lowercase().replace(['_', '.'], "-")
}

/// The names of the packages in `uv pip list --format json`.
fn parse_list(json: &[u8]) -> BTreeSet<String> {
    let list: serde_json::Value = serde_json::from_slice(json).unwrap_or_default();
    let list = list.as_array().into_iter().flatten();
    list.filter_map(|p| p["name"].as_str())
        .map(normal)
        .collect()
}

/// Whether all of the extra's packages are installed.
fn has(installed: &BTreeSet<String>, extra: &Extra) -> bool {
    (extra.packages.iter()).all(|p| installed.contains(&normal(p)))
}

// The work, in the background -----------------------------------------------

type Log = Arc<Mutex<VecDeque<String>>>;
type Done = Arc<Mutex<Option<Result<BTreeSet<String>, String>>>>;

enum Work {
    SetUp,
    Install(Vec<String>),
    Update(Vec<String>),
    Remove,
    List,
}

/// Does `work`, and lists the packages then installed.
fn work(work: Work, data: &Path, log: &Log) -> Result<BTreeSet<String>, String> {
    match work {
        Work::SetUp => {
            get_uv(data, log)?;
            make_env(data, log)?;
            tell(log, "Robo-Sim's Python is ready.");
        }
        Work::Install(packages) => add(data, &packages, false, log)?,
        Work::Update(packages) => add(data, &packages, true, log)?,
        Work::Remove => {
            remove(data, log)?;
            return Ok(BTreeSet::new());
        }
        Work::List => {}
    }
    listed(data)
}

fn tell(log: &Log, line: impl Into<String>) {
    let mut log = locked(log);
    log.push_back(line.into());
    while log.len() > MOST_LINES {
        log.pop_front();
    }
}

/// Downloads with the system's curl, to `file` or into memory.
fn download(url: &str, file: Option<&Path>) -> Result<Vec<u8>, String> {
    let mut curl = command("curl");
    curl.args(["--fail", "--silent", "--show-error", "--location"])
        .args(["--max-time", "900", "--user-agent", "robo-sim"]);
    if let Some(file) = file {
        curl.arg("--output").arg(file);
    }
    let output = curl
        .arg(url)
        .stdin(Stdio::null())
        .output()
        .map_err(|_| "curl is not available, so nothing could be downloaded.")?;
    if !output.status.success() {
        return Err(format!(
            "Could not download {url}. Check your internet connection."
        ));
    }
    Ok(output.stdout)
}

/// Unpacks a .tar.gz file into `into`.
#[cfg(not(windows))]
fn unpack(file: &Path, into: &Path) -> bool {
    command("tar")
        .arg("-xzf")
        .arg(file)
        .arg("-C")
        .arg(into)
        .stdin(Stdio::null())
        .status()
        .is_ok_and(|status| status.success())
}

/// Unpacks a .zip file into `into`: with the tar of Windows 10 and newer,
/// which reads .zip files, unlike another tar on the PATH such as Git's. Or
/// else with PowerShell.
#[cfg(windows)]
fn unpack(file: &Path, into: &Path) -> bool {
    let root = std::env::var_os("SystemRoot").unwrap_or_else(|| r"C:\Windows".into());
    let tar = PathBuf::from(root).join("System32").join("tar.exe");
    let unpacked = command(tar)
        .arg("-xf")
        .arg(file)
        .arg("-C")
        .arg(into)
        .stdin(Stdio::null())
        .status()
        .is_ok_and(|status| status.success());
    if unpacked {
        return true;
    }
    let quote = |path: &Path| format!("'{}'", path.display().to_string().replace('\'', "''"));
    let script = format!(
        "Expand-Archive -LiteralPath {} -DestinationPath {} -Force",
        quote(file),
        quote(into)
    );
    command("powershell")
        .args(["-NoProfile", "-NonInteractive", "-Command"])
        .arg(script)
        .stdin(Stdio::null())
        .status()
        .is_ok_and(|status| status.success())
}

/// Downloads uv, checks it against its checksum, and unpacks it.
fn get_uv(data: &Path, log: &Log) -> Result<(), String> {
    let uv = uv_file(data);
    if uv.is_file() {
        return Ok(());
    }
    let (os, arch) = (std::env::consts::OS, std::env::consts::ARCH);
    let Some(asset) = uv_asset(os, arch) else {
        return Err(format!(
            "There is no uv for {os} on {arch}. Install Python 3 from python.org instead."
        ));
    };
    let work = home(data).join("download");
    let _ = fs::remove_dir_all(&work);
    fs::create_dir_all(&work).map_err(|e| format!("Could not write in the data folder: {e}"))?;
    let url = format!("https://github.com/astral-sh/uv/releases/download/{UV_VERSION}/{asset}");
    tell(log, format!("Downloading uv {UV_VERSION}…"));
    let file = work.join(&asset);
    download(&url, Some(&file))?;
    let sums = download(&format!("{url}.sha256"), None)?;
    let expected = expected_sum(&String::from_utf8_lossy(&sums), &asset)
        .ok_or("uv's checksum could not be read, so uv was not used.")?;
    let bytes = fs::read(&file).map_err(|e| format!("Could not read the download: {e}"))?;
    if sha256_hex(&bytes) != expected {
        let _ = fs::remove_dir_all(&work);
        return Err("The download did not match its checksum, so it was not used.".into());
    }
    tell(log, "The download is checked. Unpacking…");
    if !unpack(&file, &work) {
        return Err("Could not unpack uv.".into());
    }
    // In a folder named like the download, or without one on Windows.
    let folder = asset.trim_end_matches(".tar.gz").trim_end_matches(".zip");
    let found = [work.join(UV), work.join(folder).join(UV)]
        .into_iter()
        .find(|f| f.is_file())
        .ok_or("uv was not in its download.")?;
    let bin = uv.parent().unwrap_or(data);
    fs::create_dir_all(bin).map_err(|e| format!("Could not write in the data folder: {e}"))?;
    fs::rename(&found, &uv).map_err(|e| format!("Could not put uv in place: {e}"))?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = fs::set_permissions(&uv, fs::Permissions::from_mode(0o755));
    }
    let _ = fs::remove_dir_all(&work);
    tell(log, format!("uv {UV_VERSION} is ready."));
    Ok(())
}

/// uv, with everything it makes kept in the python folder.
fn uv(data: &Path) -> Command {
    let mut uv = command(uv_file(data));
    uv_env(&mut uv, data);
    uv
}

/// Runs `command`, and tells each line it prints. `what` names it.
fn watch(mut command: Command, log: &Log, what: &str) -> Result<(), String> {
    command
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    let mut child = command
        .spawn()
        .map_err(|e| format!("{what} did not start: {e}"))?;
    let out = child.stdout.take().map(|out| {
        let log = Arc::clone(log);
        std::thread::spawn(move || lines(out, &log))
    });
    if let Some(err) = child.stderr.take() {
        lines(err, log);
    }
    if let Some(out) = out {
        let _ = out.join();
    }
    let status = child.wait().map_err(|e| format!("{what}: {e}"))?;
    if status.success() {
        Ok(())
    } else {
        Err(format!("{what} did not work: see the lines above."))
    }
}

fn lines(stream: impl Read, log: &Log) {
    for line in BufReader::new(stream).lines().map_while(Result::ok) {
        tell(log, strip_ansi(&line));
    }
}

/// Makes the environment, with a Python that uv downloads.
fn make_env(data: &Path, log: &Log) -> Result<(), String> {
    let env = env_dir(data);
    if env_python(&env, cfg!(windows)).is_file() {
        tell(log, "The environment is there already.");
        return Ok(());
    }
    let making = format!("Making the environment with Python {PYTHON_VERSION}…");
    tell(log, making);
    tell(log, FIRST_TIME);
    let mut uv = uv(data);
    // With pip in it, for pip install in the Terminal.
    uv.args(["venv", "--seed", "--clear", "--python", PYTHON_VERSION])
        .arg(env);
    watch(uv, log, "uv venv")
}

/// Installs `packages`, or updates them.
fn add(data: &Path, packages: &[String], upgrade: bool, log: &Log) -> Result<(), String> {
    let python = env_python(&env_dir(data), cfg!(windows));
    if !python.is_file() || !uv_file(data).is_file() {
        return Err(NOT_SET_UP.into());
    }
    let doing = if upgrade { "Updating" } else { "Installing" };
    tell(log, format!("{doing} {}…", packages.join(" ")));
    let mut uv = uv(data);
    uv.args(["pip", "install"]);
    if upgrade {
        uv.arg("--upgrade");
    }
    uv.arg("--python").arg(python).args(packages);
    watch(uv, log, "uv pip install")
}

/// Deletes the python folder, with uv's downloads.
fn remove(data: &Path, log: &Log) -> Result<(), String> {
    tell(log, "Removing Robo-Sim's Python…");
    if uv_file(data).is_file() {
        // uv knows best how to delete what it keeps.
        let mut uv = uv(data);
        uv.args(["cache", "clean"]);
        let _ = watch(uv, log, "uv cache clean");
    }
    match fs::remove_dir_all(home(data)) {
        Ok(()) => {}
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => {
            return Err(format!(
                "It could not all be removed: {e}. Stop programs that use it, and try again."
            ));
        }
    }
    tell(log, "Removed.");
    Ok(())
}

/// The packages in the environment, by their names as pip lists them.
fn listed(data: &Path) -> Result<BTreeSet<String>, String> {
    let python = env_python(&env_dir(data), cfg!(windows));
    if !python.is_file() || !uv_file(data).is_file() {
        return Ok(BTreeSet::new());
    }
    let mut uv = uv(data);
    uv.args(["pip", "list", "--format", "json", "--python"])
        .arg(python)
        .stdin(Stdio::null());
    let output = uv.output().map_err(|e| format!("uv did not start: {e}"))?;
    if !output.status.success() {
        return Err("uv could not list the packages.".into());
    }
    Ok(parse_list(&output.stdout))
}

// In the window ---------------------------------------------------------------

/// The Python setup window, and its work in the background.
#[derive(Resource, Default)]
pub struct PythonSetup {
    /// What the work printed, the newest last.
    log: Log,
    /// The work that runs.
    job: Option<Done>,
    /// The extras that are ticked, by their names.
    ticked: BTreeSet<String>,
    /// The packages in the environment, once listed.
    installed: Option<BTreeSet<String>>,
    /// They were asked for.
    asked: bool,
    /// The computer's own Python, once looked for.
    computer: Arc<Mutex<String>>,
    looked: bool,
    /// Remove was chosen, and waits to be confirmed.
    removing: bool,
    /// How the last work ended.
    said: String,
}

impl PythonSetup {
    /// Whether it works, so that the app draws often enough.
    pub fn busy(&self) -> bool {
        self.job.is_some()
    }

    fn start(&mut self, data: &Path, todo: Work) {
        if self.job.is_some() {
            return;
        }
        let done = Done::default();
        let (log, end) = (Arc::clone(&self.log), Arc::clone(&done));
        let data = data.to_owned();
        std::thread::spawn(move || {
            let result = work(todo, &data, &log);
            *locked(&end) = Some(result);
        });
        self.job = Some(done);
        self.said.clear();
    }

    /// Takes the end of the work.
    fn finish(&mut self) {
        let Some(done) = &self.job else {
            return;
        };
        let Some(result) = locked(done).take() else {
            return;
        };
        self.job = None;
        match result {
            Ok(installed) => {
                for extra in EXTRAS.iter().filter(|e| has(&installed, e)) {
                    self.ticked.insert(extra.name.clone());
                }
                self.installed = Some(installed);
                self.said = "Done.".to_owned();
            }
            Err(e) => self.said = e,
        }
    }

    /// The computer's own Python, looked for in the background.
    fn computer(&mut self) -> String {
        if !self.looked {
            self.looked = true;
            let found = Arc::clone(&self.computer);
            std::thread::spawn(move || {
                let python = programs::computer_python();
                *locked(&found) = python.unwrap_or_else(|| NO_COMPUTER.to_owned());
            });
        }
        let found = locked(&self.computer).clone();
        if found.is_empty() {
            "Looking for it…".to_owned()
        } else {
            found
        }
    }
}

/// The inside of the Python setup window, which docks.
pub fn tab(
    InMut(ui): InMut<egui::Ui>,
    mut setup: ResMut<PythonSetup>,
    mut files: ResMut<Files>,
    mut show: ResMut<Show>,
) {
    body(ui, &mut setup, &mut files, &mut show);
}

fn heading(ui: &mut egui::Ui, text: &str) {
    ui.add_space(6.0);
    ui.label(RichText::new(text).strong());
}

fn body(ui: &mut egui::Ui, setup: &mut PythonSetup, files: &mut Files, show: &mut Show) {
    setup.finish();
    let data = files.0.folder().to_owned();
    let python = env_python(&env_dir(&data), cfg!(windows));
    let ready = python.is_file();
    if ready && !setup.asked && setup.job.is_none() {
        setup.asked = true;
        setup.start(&data, Work::List);
    }
    let busy = setup.busy();
    let mut todo = None;
    ui.weak(ABOUT);

    heading(ui, "Python used now");
    let own = files.1.python == WhichPython::Own;
    if own && ready {
        ui.label("Robo-Sim's own:");
        ui.monospace(python.display().to_string());
    } else {
        ui.label("This computer's:");
        ui.monospace(setup.computer());
        if own {
            ui.weak(NOT_YET);
        }
    }
    let mut which = files.1.python;
    ui.horizontal(|ui| {
        ui.label("Use");
        ui.radio_value(&mut which, WhichPython::Own, "Robo-Sim's Python");
        ui.radio_value(&mut which, WhichPython::Computer, "This computer's Python");
    });
    if which != files.1.python {
        files.1.python = which;
        files.0.save_settings(&files.1);
        choose(which);
    }

    heading(ui, "Robo-Sim's Python");
    if ready {
        ui.weak(format!("Set up in {}.", home(&data).display()));
    } else {
        let button = ui.add_enabled(!busy, egui::Button::new("Set up Robo-Sim's Python"));
        let button = button.on_disabled_hover_text(WORKING);
        if button.on_hover_text(SET_UP).clicked() {
            todo = Some(Work::SetUp);
        }
        ui.weak(SET_UP);
    }

    heading(ui, "Extras");
    ui.weak(EXTRAS_ABOUT);
    let installed = setup.installed.clone().unwrap_or_default();
    for extra in EXTRAS.iter() {
        ui.horizontal(|ui| {
            let mut ticked = setup.ticked.contains(&extra.name);
            let hover = format!("{} Packages: {}.", extra.about, extra.packages.join(", "));
            let check = egui::Checkbox::new(&mut ticked, extra.label);
            let check = ui.add_enabled(ready && !busy, check);
            let check = check.on_disabled_hover_text(SET_UP_FIRST);
            if check.on_hover_text(hover).changed() {
                if ticked {
                    setup.ticked.insert(extra.name.clone());
                } else {
                    setup.ticked.remove(&extra.name);
                }
            }
            if has(&installed, extra) {
                ui.weak("installed");
            }
        });
    }
    let wanted: Vec<String> = (EXTRAS.iter())
        .filter(|e| setup.ticked.contains(&e.name) && !has(&installed, e))
        .flat_map(|e| e.packages.clone())
        .collect();
    let present: Vec<String> = (EXTRAS.iter())
        .filter(|e| has(&installed, e))
        .flat_map(|e| e.packages.clone())
        .collect();
    ui.horizontal(|ui| {
        let can = ready && !busy;
        let install = ui.add_enabled(can && !wanted.is_empty(), egui::Button::new("Install"));
        let install = install.on_disabled_hover_text(INSTALL_WHY);
        if install.on_hover_text(INSTALL).clicked() {
            todo = Some(Work::Install(wanted));
        }
        let update = ui.add_enabled(can && !present.is_empty(), egui::Button::new("Update"));
        let update = update.on_disabled_hover_text(UPDATE_WHY);
        if update.on_hover_text(UPDATE).clicked() {
            todo = Some(Work::Update(present));
        }
        let there = home(&data).exists();
        let remove = ui.add_enabled(there && !busy, egui::Button::new("Remove"));
        let remove = remove.on_disabled_hover_text(REMOVE_WHY);
        if remove.on_hover_text(REMOVE).clicked() {
            setup.removing = true;
        }
    });
    if setup.removing {
        ui.horizontal_wrapped(|ui| {
            ui.label("Remove Robo-Sim's Python and all its packages?");
            if ui.button("Remove it").clicked() {
                todo = Some(Work::Remove);
                setup.removing = false;
            }
            if ui.button("Keep it").clicked() {
                setup.removing = false;
            }
        });
    }

    ui.add_space(4.0);
    if busy {
        ui.horizontal(|ui| {
            ui.spinner();
            ui.weak("Working. This can take a few minutes…");
        });
    }
    {
        let log = locked(&setup.log);
        if !log.is_empty() {
            egui::ScrollArea::vertical()
                .id_salt("python setup")
                .max_height(140.0)
                .stick_to_bottom(true)
                .show(ui, |ui| {
                    for line in log.iter() {
                        ui.monospace(line);
                    }
                });
        }
    }
    if !setup.said.is_empty() {
        ui.label(&setup.said);
    }
    ui.add_space(4.0);
    if ui.button("Terminal…").on_hover_text(TERMINAL).clicked() {
        show.terminal = true;
    }
    if let Some(work) = todo {
        setup.start(&data, work);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uv_is_downloaded_for_each_computer() {
        let assets = [
            ("windows", "x86_64", "uv-x86_64-pc-windows-msvc.zip"),
            ("windows", "aarch64", "uv-aarch64-pc-windows-msvc.zip"),
            ("linux", "x86_64", "uv-x86_64-unknown-linux-gnu.tar.gz"),
            ("linux", "aarch64", "uv-aarch64-unknown-linux-gnu.tar.gz"),
            ("macos", "x86_64", "uv-x86_64-apple-darwin.tar.gz"),
            ("macos", "aarch64", "uv-aarch64-apple-darwin.tar.gz"),
        ];
        for (os, arch, asset) in assets {
            assert_eq!(uv_asset(os, arch).as_deref(), Some(asset));
        }
        assert_eq!(uv_asset("linux", "riscv64"), None);
        assert_eq!(uv_asset("freebsd", "x86_64"), None);
        // This computer has one, if the tests run on one that CI builds for.
        let here = uv_asset(std::env::consts::OS, std::env::consts::ARCH);
        assert!(here.is_some());
    }

    #[test]
    fn the_environment_has_its_python() {
        let env = Path::new("data").join("python").join("env");
        let windows = env.join("Scripts").join("python.exe");
        assert_eq!(env_python(&env, true), windows);
        assert_eq!(env_python(&env, false), env.join("bin").join("python"));
        assert_eq!(env_dir(Path::new("data")), env);
    }

    #[test]
    fn checksums_are_read() {
        let hash = "5ef099434875a9c9178db4c6d058b829f9b0619aaf9258ee38dec848acc216b9";
        let asset = "uv-x86_64-unknown-linux-gnu.tar.gz";
        let text = format!("{hash}  {asset}\n");
        assert_eq!(expected_sum(&text, asset).as_deref(), Some(hash));
        let starred = format!("{} *{asset}", hash.to_uppercase());
        assert_eq!(expected_sum(&starred, asset).as_deref(), Some(hash));
        assert_eq!(expected_sum(hash, asset).as_deref(), Some(hash));
        assert_eq!(expected_sum(&text, "uv-other.zip"), None);
        assert_eq!(expected_sum("not a hash  uv.zip", "uv.zip"), None);
        assert_eq!(expected_sum("", asset), None);
        assert_eq!(sha256_hex(b"").len(), 64);
        assert!(sha256_hex(b"abc").starts_with("ba7816bf"));
    }

    #[test]
    fn extras_match_pyproject() {
        let names: Vec<&str> = EXTRAS.iter().map(|e| e.name.as_str()).collect();
        assert_eq!(names, ["ai", "yolo", "hf", "voice"]);
        let packages = |name: &str| {
            let extra = EXTRAS.iter().find(|e| e.name == name).unwrap();
            extra.packages.join(" ")
        };
        assert_eq!(packages("ai"), "anthropic openai");
        assert_eq!(packages("yolo"), "ultralytics");
        assert_eq!(packages("hf"), "transformers torch pillow");
        assert_eq!(packages("voice"), "sounddevice faster-whisper");
        let text = "[project.optional-dependencies]\nnew = [\"a\"]\nai = [\"b\"]\n";
        let other = extras(text);
        let names: Vec<&str> = other.iter().map(|e| e.name.as_str()).collect();
        assert_eq!(names, ["ai", "new"]);
        assert!(extras("not toml [").is_empty());
    }

    #[test]
    fn installed_packages_are_listed() {
        let json = br#"[{"name":"Faster_Whisper","version":"1.0"},{"name":"pillow"}]"#;
        let listed = parse_list(json);
        assert!(listed.contains("faster-whisper"));
        assert!(listed.contains("pillow"));
        assert_eq!(normal("torch>=2.0"), "torch");
        let voice = EXTRAS.iter().find(|e| e.name == "voice").unwrap();
        assert!(!has(&listed, voice));
        let mut more = listed;
        more.insert("sounddevice".to_owned());
        assert!(has(&more, voice));
        assert!(parse_list(b"oops").is_empty());
    }
}
