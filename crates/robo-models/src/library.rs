//! The catalog of known robots, and how they get into the user's folder.

use crate::model::suggested_home;
use crate::{Model, Warnings, read};
use anyhow::{Context, bail, ensure};
use robo_msgs::{RobotConfig, Source};
use std::collections::BTreeSet;
use std::fmt::Write as _;
use std::fs;
use std::io::Write as _;
use std::path::{Component, Path, PathBuf};
use std::process::{Command, Stdio};

/// File name and content of every file in `catalog/`.
const CATALOG: &[(&str, &str)] = include!(concat!(env!("OUT_DIR"), "/catalog.rs"));

pub struct Entry {
    /// The name of the robot's folder.
    pub id: &'static str,
    pub robot: RobotConfig,
    text: &'static str,
}

impl Entry {
    /// Whether the robot file of the installed robot differs from the
    /// library's, as when the library has learned more about the robot since,
    /// or the file was changed.
    pub fn changed(&self, robot_file: &Path) -> bool {
        fs::read_to_string(robot_file).is_ok_and(|text| text != self.text)
    }

    /// Writes the library's robot file over the installed robot's. Its 3D
    /// model stays.
    pub fn update(&self, robot_file: &Path) -> anyhow::Result<()> {
        RobotConfig::parse(self.text)?;
        fs::write(robot_file, self.text)?;
        Ok(())
    }
}

pub fn catalog() -> anyhow::Result<Vec<Entry>> {
    CATALOG
        .iter()
        .map(|&(id, text)| {
            let robot =
                RobotConfig::parse(text).with_context(|| format!("in catalog/{id}.toml"))?;
            Ok(Entry { id, robot, text })
        })
        .collect()
}

/// What kind of robot an imported model is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, clap::ValueEnum)]
pub enum Kind {
    Arm,
    Legged,
    Mobile,
    Drone,
}

/// Downloads a robot's model and writes its package into `robots`. Returns the
/// robot file.
pub fn install(
    entry: &Entry,
    robots: &Path,
    progress: impl Fn(&str),
) -> anyhow::Result<(PathBuf, Warnings)> {
    let package = Package::new(robots, entry.id)?;
    fs::write(package.new.join("robot.toml"), entry.text)?;
    let mut warnings = Warnings::new();
    if let Some(source) = &entry.robot.source {
        download(source, &package.download, &progress)?;
        write_packages(&package.download, &source.files)?;
        progress("Converting");
        let file = package.download.join(&source.file);
        let (model, found) = read(&file, &package.download, source.joint_speed)?;
        warnings = found;
        model.write(&package.new)?;
        let mut license = format!(
            "The 3D model in this folder was converted from\nhttps://github.com/{}/blob/{}/{}\nLicense: {}\n",
            source.repository, source.commit, source.file, source.license
        );
        for f in source.files.iter().filter(|f| is_license(f)) {
            let text = fs::read(package.download.join(f))?;
            write!(license, "\n---- {f}\n\n{}", String::from_utf8_lossy(&text))?;
        }
        fs::write(package.new.join("LICENSE"), license)?;
    }
    RobotConfig::load(package.new.join("robot.toml"))?;
    Ok((package.finish()?, warnings))
}

/// Makes a package from a model file on this computer. The robot file gets
/// estimates that the user should check.
pub fn import(file: &Path, kind: Kind, robots: &Path) -> anyhow::Result<(PathBuf, Warnings)> {
    let file = file
        .canonicalize()
        .with_context(|| format!("cannot find {}", file.display()))?;
    let (model, mut warnings) = read(&file, &package_root(&file), None)?;
    let stem = given_name(&file);
    let id = file_id(&stem)?;
    ensure!(
        !robots.join(&id).exists(),
        "there already is a robot called '{id}'"
    );
    let package = Package::new(robots, &id)?;
    model.write(&package.new)?;
    fs::write(package.new.join("robot.toml"), draft(&model, &stem, kind)?)?;
    RobotConfig::load(package.new.join("robot.toml"))?;
    warnings.push("The speeds and sizes in robot.toml are estimates. Please check them.".into());
    Ok((package.finish()?, warnings))
}

/// What a file is called, or its folder if its own name says nothing.
pub(crate) fn given_name(file: &Path) -> String {
    let name = |p: &Path| {
        let name = p.file_name().unwrap_or_default().to_string_lossy();
        name.split('.').next().unwrap_or_default().to_owned()
    };
    let own = name(file);
    match own.as_str() {
        "model" | "robot" | "scene" | "world" => (file.parent().map(name))
            .filter(|n| !n.is_empty())
            .unwrap_or(own),
        _ => own,
    }
}

/// A name for files, in plain letters.
pub(crate) fn file_id(name: &str) -> anyhow::Result<String> {
    let words = name
        .split(|c: char| !c.is_ascii_alphanumeric())
        .filter(|w| !w.is_empty());
    let id = words.collect::<Vec<_>>().join("_").to_ascii_lowercase();
    ensure!(!id.is_empty(), "the file has no usable name");
    Ok(id)
}

/// The folder where the file's package and its neighbours are.
fn package_root(file: &Path) -> PathBuf {
    let folder = file.parent().unwrap_or(Path::new("."));
    let package = file
        .ancestors()
        .skip(1)
        .take(5)
        .find(|d| d.join("package.xml").exists());
    let inside = package.unwrap_or(folder);
    inside.parent().unwrap_or(inside).to_owned()
}

/// The link at the end of the arm. Of several equally long branches, the last
/// is usually the tool. But when they split off from one link, as the fingers
/// of a gripper do, the tool is that link, or a link fixed to it.
fn tool_of(model: &Model) -> Option<&str> {
    let tips = model.tips();
    let longest = tips.iter().map(|t| model.chain(t).len()).max()?;
    let last = *tips.iter().rfind(|t| model.chain(t).len() == longest)?;
    let chain = model.chain(last);
    let Some((finger, arm)) = chain.split_last() else {
        return Some(last);
    };
    let same_arm = |t: &&&str| {
        let c = model.chain(t);
        c.len() == longest
            && c[..c.len() - 1]
                .iter()
                .map(|j| &j.name)
                .eq(arm.iter().map(|j| &j.name))
    };
    // Fingers end in joints of their own. Tips that share the last joint, such as
    // `flange` and `tool0`, are one hand.
    let mut fingers: Vec<&str> = tips
        .iter()
        .filter(same_arm)
        .filter_map(|t| model.chain(t).last().map(|j| j.name.as_str()))
        .collect();
    fingers.sort_unstable();
    fingers.dedup();
    if fingers.len() < 2 {
        return Some(last);
    }
    // A tip fixed to the hand, such as `tool0`, or the hand itself.
    let fixed = tips.iter().find(|t| {
        let c = model.chain(t);
        c.len() == arm.len() && c.iter().map(|j| &j.name).eq(arm.iter().map(|j| &j.name))
    });
    Some(fixed.copied().unwrap_or(finger.parent.as_str()))
}

fn draft(model: &Model, name: &str, kind: Kind) -> anyhow::Result<String> {
    let mut t = format!("name = {name:?}\nnotes = \"Imported. Check the values in this file.\"\n");
    if kind == Kind::Arm {
        let tool = tool_of(model).context("the model has no links")?;
        let chain = model.chain(tool);
        ensure!(
            !chain.is_empty(),
            "the model has no moving joints, so it is not an arm"
        );
        let home = suggested_home(&chain);
        write!(
            t,
            "\n[type.arm]\nurdf = \"model.urdf\"\ntool_link = {tool:?}\nhome = {home:?}\nspeed = 0.5\n"
        )?;
        return Ok(t);
    }
    let (low, high) = model.bounds()?;
    let mass = model.mass().max(0.1);
    let size = [0, 1, 2].map(|i| (high[i] - low[i]).max(0.05));
    let rounded = size.map(|s| (s * 1000.0).round() / 1000.0);
    let center = [0, 1].map(|i| -(high[i] + low[i]) / 2.0);
    match kind {
        Kind::Arm => {}
        Kind::Legged => write!(
            t,
            "\n[type.legged]\nsize = {rounded:?}\nmass = {mass:.2}\nmax_speed = 1.0\nmax_accel = 1.0\nmax_turn = 1.0\n"
        )?,
        Kind::Mobile => write!(
            t,
            "\n[type.mobile]\ndrive = \"differential\"\nsize = {rounded:?}\nmass = {mass:.2}\nwheel_radius = 0.08\ntrack = {:.3}\nmax_speed = 1.0\nmax_accel = 1.0\nmax_turn = 1.0\n",
            0.9 * size[1]
        )?,
        Kind::Drone => {
            let reach = size[0].min(size[1]) / 2.0;
            write!(
                t,
                "\n[type.drone]\nmass = {mass:.3}\narm_length = {:.3}\nrotor_radius = {:.3}\nmax_thrust = {:.1}\nmotor_lag = 0.04\nmax_speed = 3.0\nmax_climb = 1.0\nmax_accel = 2.0\ncruise_height = 1.5\n",
                (0.7 * reach).max(0.03),
                (0.3 * reach).max(0.01),
                2.0 * 9.81 * mass
            )?;
        }
    }
    let up = if kind == Kind::Drone {
        -(low[2] + high[2]) / 2.0
    } else {
        -low[2]
    };
    let table = format!("{kind:?}").to_lowercase();
    write!(
        t,
        "\n[type.{table}.skin]\nmodel = \"model.urdf\"\norigin = [{:.4}, {:.4}, {up:.4}]\n",
        center[0], center[1]
    )?;
    Ok(t)
}

/// A robot's folder while it is being made. Nothing half-finished is left
/// behind when something fails.
struct Package {
    download: PathBuf,
    new: PathBuf,
    /// The robot that was there before, while it is replaced.
    old: PathBuf,
    done: PathBuf,
}

impl Package {
    fn new(robots: &Path, id: &str) -> anyhow::Result<Self> {
        let package = Self {
            download: robots.join(format!(".{id}.download")),
            new: robots.join(format!(".{id}.new")),
            old: robots.join(format!(".{id}.old")),
            done: robots.join(id),
        };
        package.clean();
        // Left from a replacement that stopped halfway: the robot that was
        // there comes back, if it went away.
        if package.old.exists() && !package.done.exists() {
            let _ = fs::rename(&package.old, &package.done);
        }
        let _ = fs::remove_dir_all(&package.old);
        fs::create_dir_all(&package.new)
            .with_context(|| format!("cannot write to {}", robots.display()))?;
        Ok(package)
    }

    fn clean(&self) {
        let _ = fs::remove_dir_all(&self.download);
        let _ = fs::remove_dir_all(&self.new);
    }

    /// Puts the new robot in its place. The one that was there is only
    /// deleted once the new one is in: a file in it that is still open, as
    /// can happen on Windows, cannot leave half a robot.
    fn finish(self) -> anyhow::Result<PathBuf> {
        let replaced = self.done.exists();
        if replaced {
            fs::rename(&self.done, &self.old).with_context(|| {
                let done = self.done.display();
                format!("cannot replace {done}. Is a file in it open in another program?")
            })?;
        }
        if let Err(e) = fs::rename(&self.new, &self.done) {
            if replaced {
                let _ = fs::rename(&self.old, &self.done);
            }
            let done = self.done.display();
            return Err(e).with_context(|| format!("cannot write {done}"));
        }
        // Best effort: what is left is removed next time.
        let _ = fs::remove_dir_all(&self.old);
        Ok(self.done.join("robot.toml"))
    }
}

impl Drop for Package {
    fn drop(&mut self) {
        self.clean();
    }
}

fn is_license(path: &str) -> bool {
    let name = path.rsplit('/').next().unwrap_or(path).to_uppercase();
    name.starts_with("LICENSE") || name.starts_with("LICENCE") || name.starts_with("COPYING")
}

/// Lists the files that a robot needs, from a clone of its source repository.
/// Contributors use this to fill in `files` in a catalog entry.
pub fn needed_files(source: &Source, clone: &Path) -> anyhow::Result<Vec<String>> {
    let clone = clone.canonicalize()?;
    let file = clone.join(&source.file);
    let (model, _) = read(&file, &clone, source.joint_speed)?;
    let mut files = BTreeSet::new();
    for mesh in model.mesh_files() {
        files.insert(mesh.canonicalize()?);
    }

    // The package of the file, and every package it mentions.
    let top = |path: &Path| -> Option<PathBuf> {
        let inside = path.strip_prefix(&clone).ok()?;
        (inside.components().count() > 1)
            .then(|| clone.join(inside.components().next().unwrap_or(Component::CurDir)))
    };
    let mut open: Vec<PathBuf> = vec![top(&file).context("the model file is not in a folder")?];
    open.extend(files.iter().filter_map(|f| top(f)));
    let mut seen = BTreeSet::new();
    while let Some(dir) = open.pop() {
        if !seen.insert(dir.clone()) {
            continue;
        }
        let mut dirs = vec![dir];
        while let Some(dir) = dirs.pop() {
            for entry in fs::read_dir(&dir)? {
                let path = entry?.path();
                if path.is_dir() {
                    dirs.push(path);
                } else if is_license(&path.to_string_lossy().replace('\\', "/")) {
                    files.insert(path);
                } else if is_model_text(&path) {
                    let text = fs::read_to_string(&path).unwrap_or_default();
                    for part in text.split("$(find ").skip(1) {
                        let name = part.split(')').next().unwrap_or_default().trim();
                        open.extend(Some(clone.join(name)).filter(|d| d.is_dir()));
                    }
                    files.insert(path);
                }
            }
        }
    }
    for entry in fs::read_dir(&clone)? {
        let path = entry?.path();
        if path.is_file() && is_license(&path.to_string_lossy().replace('\\', "/")) {
            files.insert(path);
        }
    }
    files
        .iter()
        .map(|f| {
            let inside = f
                .strip_prefix(&clone)
                .context("a file is outside the repository")?;
            Ok(inside.to_string_lossy().replace('\\', "/"))
        })
        .collect()
}

/// Writes the folder of each package into the downloaded model files in place
/// of `$(find name)`. The xacro reader takes only text that starts with `/` for
/// a whole path, which a Windows path with its drive is not.
fn write_packages(download: &Path, files: &[String]) -> anyhow::Result<()> {
    let root = download.canonicalize()?;
    for f in files.iter().filter(|f| is_model_text(Path::new(f))) {
        let path = root.join(f);
        let text = fs::read_to_string(&path)?;
        let mut parts = text.split("$(find ");
        let mut out = parts.next().unwrap_or_default().to_owned();
        for part in parts {
            let found = part
                .split_once(')')
                .filter(|(name, _)| root.join(name.trim()).is_dir());
            match found {
                Some((name, rest)) => {
                    out.push_str(&rooted(&root.join(name.trim())));
                    out.push_str(rest);
                }
                None => {
                    out.push_str("$(find ");
                    out.push_str(part);
                }
            }
        }
        if out != text {
            fs::write(path, out)?;
        }
    }
    Ok(())
}

/// The folder from the root of its drive, with `/` between the names.
fn rooted(dir: &Path) -> String {
    let names = dir.components().filter_map(|c| match c {
        Component::Normal(name) => Some(name.to_string_lossy()),
        _ => None,
    });
    names.map(|n| format!("/{n}")).collect()
}

fn is_model_text(path: &Path) -> bool {
    let extension = path
        .extension()
        .unwrap_or_default()
        .to_string_lossy()
        .to_lowercase();
    ["xml", "mjcf", "urdf", "xacro", "yaml", "yml"].contains(&extension.as_str())
}

/// Downloads a source's files into `to`.
fn download(source: &Source, to: &Path, progress: &impl Fn(&str)) -> anyhow::Result<()> {
    let word = |s: &str, extra: &str| {
        !s.is_empty()
            && s.chars()
                .all(|c| c.is_ascii_alphanumeric() || extra.contains(c))
    };
    ensure!(
        word(&source.repository, "-_./") && word(&source.commit, ""),
        "the robot's source is not a valid repository and commit"
    );
    let files = &source.files;
    ensure!(!files.is_empty(), "the robot's source lists no files");
    progress(&format!("Downloading {} files", files.len()));

    let quoted = |s: &str| format!("\"{}\"", s.replace('\\', "\\\\").replace('"', "\\\""));
    let mut list = String::new();
    for f in files {
        let path = Path::new(f);
        ensure!(
            path.components().all(|c| matches!(c, Component::Normal(_))),
            "'{f}' is not a valid path"
        );
        let target = to.join(path);
        fs::create_dir_all(target.parent().context("has a folder")?)?;
        let url: String = f
            .bytes()
            .map(|b| match b {
                b'a'..=b'z' | b'A'..=b'Z' | b'0'..=b'9' | b'/' | b'.' | b'-' | b'_' => {
                    (b as char).to_string()
                }
                _ => format!("%{b:02X}"),
            })
            .collect();
        let base = format!(
            "https://raw.githubusercontent.com/{}/{}/",
            source.repository, source.commit
        );
        writeln!(list, "url = {}", quoted(&format!("{base}{url}")))?;
        writeln!(list, "output = {}", quoted(&target.display().to_string()))?;
    }
    curl(
        &["--parallel", "--parallel-max", "16", "--config", "-"],
        &list,
    )?;
    if let Some(f) = files.iter().find(|f| !to.join(f).is_file()) {
        bail!("'{f}' was not downloaded");
    }
    Ok(())
}

/// The system's curl, which Windows, macOS and Linux desktops all have.
fn curl(args: &[&str], input: &str) -> anyhow::Result<()> {
    let mut cmd = Command::new("curl");
    cmd.args([
        "--fail",
        "--silent",
        "--show-error",
        "--location",
        "--proto",
        "=https",
    ])
    .args([
        "--retry",
        "3",
        "--max-filesize",
        "100M",
        "--connect-timeout",
        "15",
    ])
    // Gives up on a transfer that stalls, and tries again.
    .args(["--speed-limit", "1000", "--speed-time", "20"])
    .args(args)
    .stdin(Stdio::piped())
    .stdout(Stdio::piped())
    .stderr(Stdio::piped());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        // No console window.
        cmd.creation_flags(0x0800_0000);
    }
    let mut child = cmd.spawn().context("cannot start curl")?;
    let mut stdin = child.stdin.take().context("curl takes no input")?;
    stdin.write_all(input.as_bytes())?;
    drop(stdin);
    let out = child.wait_with_output()?;
    if !out.status.success() {
        let why = String::from_utf8_lossy(&out.stderr);
        bail!(
            "the download failed: {}",
            why.lines().next().unwrap_or("unknown reason")
        );
    }
    Ok(())
}
