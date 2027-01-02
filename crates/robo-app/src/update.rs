//! Finds a newer release on GitHub and installs it in place of the running app.
//!
//! Downloads go through the system's own `curl`, and archives are unpacked with `tar`
//! on Linux and `ditto` on macOS, so the app needs no TLS library of its own. Every
//! download is checked against the release's SHA-256 checksums before it is used.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::{Mutex, mpsc};

use bevy::prelude::Resource;
use sha2::{Digest, Sha256};

const VERSION: &str = env!("CARGO_PKG_VERSION");
const REPOSITORY: &str = env!("CARGO_PKG_REPOSITORY");
#[derive(Clone, Debug)]
pub struct Release {
    pub version: String,
    /// The release page, for its notes.
    pub page: String,
    asset_name: String,
    asset_url: String,
    sums_url: String,
}

/// Development builds have no version to compare, so they never update.
pub fn enabled() -> bool {
    VERSION != "0.0.0"
}

/// The release file built for this computer.
fn asset_name() -> Option<&'static str> {
    if cfg!(all(windows, target_arch = "x86_64")) {
        Some("robo-sim-windows-x64.exe")
    } else if cfg!(all(windows, target_arch = "aarch64")) {
        Some("robo-sim-windows-arm64.exe")
    } else if cfg!(all(target_os = "linux", target_arch = "x86_64")) {
        Some("robo-sim-linux-x64.tar.gz")
    } else if cfg!(all(target_os = "linux", target_arch = "aarch64")) {
        Some("robo-sim-linux-arm64.tar.gz")
    } else if cfg!(target_os = "macos") {
        Some("robo-sim-macos-universal.zip")
    } else {
        None
    }
}

/// A command that shows no console window on Windows.
pub(crate) fn command(program: impl AsRef<std::ffi::OsStr>) -> Command {
    #[cfg_attr(not(windows), allow(unused_mut))]
    let mut command = Command::new(program);
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        command.creation_flags(CREATE_NO_WINDOW);
    }
    command
}

/// Runs the system's `curl` and returns what it downloaded.
fn curl(args: &[&str]) -> Result<Vec<u8>, String> {
    let output = command("curl")
        .args(["--fail", "--silent", "--show-error", "--location"])
        .args(["--user-agent", "robo-sim"])
        .args(args)
        .output()
        .map_err(|_| "Could not check for updates: curl is not available.")?;
    if !output.status.success() {
        return Err("Could not reach GitHub. Check your internet connection.".into());
    }
    Ok(output.stdout)
}

/// Asks GitHub for the latest release. `None` means this version is current.
pub fn check() -> Result<Option<Release>, String> {
    const UNEXPECTED: &str = "GitHub sent an unexpected answer. Try again later.";
    let api = format!(
        "{}/releases/latest",
        REPOSITORY.replacen("https://github.com/", "https://api.github.com/repos/", 1)
    );
    let body = curl(&[
        "--max-time",
        "20",
        "--header",
        "Accept: application/vnd.github+json",
        &api,
    ])?;
    let release: serde_json::Value = serde_json::from_slice(&body).map_err(|_| UNEXPECTED)?;
    let version = release["tag_name"]
        .as_str()
        .ok_or(UNEXPECTED)?
        .trim_start_matches('v')
        .to_owned();
    if !is_newer(&version, VERSION) {
        return Ok(None);
    }
    let asset_name = asset_name().ok_or("There is no download for this computer.")?;
    let url = |name: &str| {
        release["assets"]
            .as_array()?
            .iter()
            .find(|asset| asset["name"] == name)?["browser_download_url"]
            .as_str()
            .map(str::to_owned)
    };
    Ok(Some(Release {
        page: release["html_url"]
            .as_str()
            .unwrap_or(REPOSITORY)
            .to_owned(),
        asset_url: url(asset_name).ok_or("This release has no download for this computer.")?,
        sums_url: url("SHA256SUMS.txt").ok_or(UNEXPECTED)?,
        asset_name: asset_name.to_owned(),
        version,
    }))
}

/// Compares `1.2.3` style versions. Missing numbers count as zero, so a release tagged
/// `v0.1` matches a build of version `0.1.0`. A pre-release such as `1.2.3-beta.1` comes
/// before `1.2.3` itself.
pub fn is_newer(candidate: &str, current: &str) -> bool {
    fn parse(version: &str) -> Option<(u64, u64, u64, bool)> {
        let (numbers, pre) = match version.split_once('-') {
            Some((numbers, _)) => (numbers, true),
            None => (version, false),
        };
        let mut parts = numbers.split('.').map(|p| p.parse::<u64>().ok());
        let mut next = |required: bool| match parts.next() {
            Some(part) => part,
            None if required => None,
            None => Some(0),
        };
        let version = (next(true)?, next(false)?, next(false)?, !pre);
        parts.next().is_none().then_some(version)
    }
    matches!((parse(candidate), parse(current)), (Some(c), Some(v)) if c > v)
}

/// How to start the new version once it is in place.
pub enum Launch {
    /// A program, started as it is. Not on macOS, where the app is a bundle.
    #[cfg_attr(target_os = "macos", allow(dead_code))]
    Program(PathBuf),
    /// A macOS app bundle, started with `open`.
    #[cfg_attr(not(target_os = "macos"), allow(dead_code))]
    Bundle(PathBuf),
}

/// Downloads, checks and installs `release`, keeping the old version beside it until
/// the next start. `work` is an empty folder on the same drive as the app.
pub fn install(release: &Release, work: &Path) -> Result<Launch, String> {
    let _ = fs::remove_dir_all(work);
    fs::create_dir_all(work).map_err(|_| "Could not write next to the app.")?;
    let file = work.join(&release.asset_name);
    let file_text = file.to_string_lossy().into_owned();
    curl(&[
        "--max-time",
        "900",
        "--output",
        &file_text,
        &release.asset_url,
    ])?;

    let sums = curl(&["--max-time", "60", &release.sums_url])?;
    let expected = String::from_utf8_lossy(&sums)
        .lines()
        .find_map(|line| {
            let (hash, name) = line.split_once(char::is_whitespace)?;
            (name.trim().trim_start_matches('*') == release.asset_name).then(|| hash.to_lowercase())
        })
        .ok_or("The release has no checksum for this download.")?;
    let bytes = fs::read(&file).map_err(|_| "Could not read the download.")?;
    let actual: String = Sha256::digest(&bytes)
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect();
    if actual != expected {
        let _ = fs::remove_dir_all(work);
        return Err("The download did not match its checksum, so it was not installed.".into());
    }
    platform::install(&file, work)
}

/// Starts the new version. The caller then quits.
pub fn restart(launch: Launch) -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let started = match launch {
        Launch::Program(path) => Command::new(path).args(&args).spawn(),
        Launch::Bundle(path) => Command::new("/usr/bin/open")
            .arg("-n")
            .arg(path)
            .arg("--args")
            .args(&args)
            .spawn(),
    };
    started
        .map(drop)
        .map_err(|_| "The update was installed. Start the app again to use it.".into())
}

/// Removes what an earlier update left behind.
pub fn clean_up(work: &Path) {
    let _ = fs::remove_dir_all(work);
    if let Some(old) = old_copy() {
        if old.is_dir() {
            let _ = fs::remove_dir_all(old);
        } else {
            let _ = fs::remove_file(old);
        }
    }
}

/// Opens a web page or a folder. Fails when the system has no program for
/// it, such as xdg-open missing on WSL or a small Linux.
pub fn try_open(path: impl AsRef<std::ffi::OsStr>) -> std::io::Result<()> {
    let program = if cfg!(windows) {
        "explorer"
    } else if cfg!(target_os = "macos") {
        "open"
    } else {
        "xdg-open"
    };
    let mut child = command(program).arg(path).spawn()?;
    // Waited for elsewhere, so that it does not linger as a zombie.
    std::thread::spawn(move || {
        let _ = child.wait();
    });
    Ok(())
}

/// Opens a web page or a folder, and only notes on the terminal when that
/// failed. [`try_open`] tells the caller instead.
pub fn open_page(url: &str) {
    if let Err(e) = try_open(url) {
        eprintln!("Could not open {url}: {e}");
    }
}

fn with_suffix(path: &Path, suffix: &str) -> PathBuf {
    let mut name = path.as_os_str().to_owned();
    name.push(suffix);
    PathBuf::from(name)
}

/// The app bundle on macOS, or the executable elsewhere.
fn installed() -> Option<PathBuf> {
    let exe = std::env::current_exe().ok()?;
    if cfg!(target_os = "macos") {
        exe.ancestors()
            .find(|p| p.extension().is_some_and(|e| e == "app"))
            .map(Path::to_owned)
    } else {
        Some(exe)
    }
}

fn old_copy() -> Option<PathBuf> {
    installed().map(|path| with_suffix(&path, ".old"))
}

/// Moves `new` into the app's place, keeping the running version as `.old`.
fn swap(new: &Path) -> Result<PathBuf, String> {
    let current = installed().ok_or("Could not find the app to update.")?;
    let old = with_suffix(&current, ".old");
    let _ = fs::remove_file(&old);
    let _ = fs::remove_dir_all(&old);
    fs::rename(&current, &old).map_err(|_| "Could not replace the app. Is its folder writable?")?;
    if fs::rename(new, &current).is_err() {
        let _ = fs::rename(&old, &current);
        return Err("Could not replace the app. Is its folder writable?".into());
    }
    Ok(current)
}

#[cfg(windows)]
mod platform {
    use std::path::Path;

    use super::{Launch, swap};

    pub fn install(file: &Path, _work: &Path) -> Result<Launch, String> {
        // A running program can be renamed on Windows, but not overwritten.
        swap(file).map(Launch::Program)
    }
}

#[cfg(target_os = "macos")]
mod platform {
    use std::path::Path;

    use super::{Launch, command, swap};

    pub fn install(file: &Path, work: &Path) -> Result<Launch, String> {
        let unpacked = command("/usr/bin/ditto")
            .args(["-x", "-k"])
            .arg(file)
            .arg(work)
            .status()
            .is_ok_and(|status| status.success());
        let app = work.join("Robo-Sim.app");
        if !unpacked || !app.is_dir() {
            return Err("Could not unpack the update.".into());
        }
        swap(&app).map(Launch::Bundle)
    }
}

#[cfg(not(any(windows, target_os = "macos")))]
mod platform {
    use std::os::unix::fs::PermissionsExt;
    use std::path::Path;

    use super::{Launch, command, swap};

    pub fn install(file: &Path, work: &Path) -> Result<Launch, String> {
        let unpacked = command("tar")
            .arg("-xzf")
            .arg(file)
            .arg("-C")
            .arg(work)
            .status()
            .is_ok_and(|status| status.success());
        let program = work.join("robo-sim");
        if !unpacked || !program.is_file() {
            return Err("Could not unpack the update.".into());
        }
        let _ = std::fs::set_permissions(&program, std::fs::Permissions::from_mode(0o755));
        swap(&program).map(Launch::Program)
    }
}

// In the window --------------------------------------------------------------------

enum Done {
    Checked {
        quiet: bool,
        result: Result<Option<Release>, String>,
    },
    Installed(Result<Launch, String>),
}

/// Runs checks and downloads in the background for the window.
#[derive(Resource, Default)]
pub struct Updater {
    pub release: Option<Release>,
    pub status: String,
    running: Option<Mutex<mpsc::Receiver<Done>>>,
}

impl Updater {
    pub fn busy(&self) -> bool {
        self.running.is_some()
    }

    fn start(&mut self, work: impl FnOnce() -> Done + Send + 'static) {
        let (send, receive) = mpsc::channel();
        self.running = Some(Mutex::new(receive));
        std::thread::spawn(move || {
            let _ = send.send(work());
        });
    }

    /// `quiet` reports only a newer version, for the check at startup.
    pub fn check(&mut self, quiet: bool) {
        if !quiet {
            self.status = "Checking for updates…".into();
        }
        self.start(move || Done::Checked {
            quiet,
            result: check(),
        });
    }

    pub fn install(&mut self, work: PathBuf) {
        let Some(release) = self.release.clone() else {
            return;
        };
        self.status = format!("Downloading version {}…", release.version);
        self.start(move || Done::Installed(install(&release, &work)));
    }

    /// Call once per frame. Returns the new version once it is installed.
    pub fn poll(&mut self) -> Option<Launch> {
        let done = match self.running.as_mut()?.get_mut().ok()?.try_recv() {
            Ok(done) => done,
            Err(mpsc::TryRecvError::Empty) => return None,
            Err(mpsc::TryRecvError::Disconnected) => {
                self.running = None;
                return None;
            }
        };
        self.running = None;
        match done {
            Done::Checked {
                result: Ok(Some(release)),
                ..
            } => {
                self.status.clear();
                self.release = Some(release);
            }
            Done::Checked { quiet: true, .. } => {}
            Done::Checked {
                result: Ok(None), ..
            } => {
                self.status = "You have the latest version.".into();
            }
            Done::Checked {
                result: Err(message),
                ..
            }
            | Done::Installed(Err(message)) => {
                // Close the banner, so that the message below it can be seen.
                self.release = None;
                self.status = message;
            }
            Done::Installed(Ok(launch)) => return Some(launch),
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::{asset_name, is_newer};

    /// The release workflow makes the download that the updater looks for
    /// on this computer.
    #[test]
    fn release_makes_this_download() {
        if let Some(name) = asset_name() {
            release_makes(name);
        }
    }

    fn release_makes(name: &str) {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        let file = root.join("../../.github/workflows/release.yml");
        let workflow = std::fs::read_to_string(file)
            .expect("release.yml")
            .replace("\r\n", "\n");
        let (platform, extension) = name
            .strip_prefix("robo-sim-")
            .and_then(|rest| rest.split_once('.'))
            .expect("robo-sim-<platform>.<extension>");
        assert!(
            workflow.contains(&format!("\"name\":\"{platform}\"")),
            "release.yml builds nothing for {platform}"
        );
        let packaged = format!("robo-sim-${{{{ matrix.name }}}}.{extension}");
        assert!(
            workflow.contains(name) || workflow.contains(&packaged),
            "release.yml makes no {name}"
        );
    }

    #[test]
    fn compares_versions() {
        assert!(is_newer("1.0.1", "1.0.0"));
        assert!(is_newer("1.10.0", "1.9.9"));
        assert!(is_newer("2.0.0", "1.99.99"));
        assert!(is_newer("1.1.0", "1.1.0-beta.2"));
        assert!(!is_newer("1.1.0-beta.2", "1.1.0"));
        assert!(!is_newer("1.0.0", "1.0.0"));
        assert!(!is_newer("0.9.0", "1.0.0"));
        assert!(is_newer("1.0", "0.9.0"));
        assert!(is_newer("0.2", "0.1.0"));
        assert!(is_newer("1", "0.9.9"));
        assert!(!is_newer("0.1", "0.1.0"));
        assert!(!is_newer("0.1.0", "0.1"));
        assert!(!is_newer("1.2.3.4", "1.0.0"));
        assert!(!is_newer("1..2", "1.0.0"));
        assert!(!is_newer("garbage", "1.0.0"));
    }
}
