//! Starting Python, with the modules that the app carries, and keeping what
//! it prints.

use crate::files::{locked, write_atomic};
use crate::missions;
use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::{Arc, Mutex};

/// The Python module that programs use, and the one that writes programs.
const ROBOSIM: &str = include_str!("../../../../python/robosim.py");
const ROBOSIM_AI: &str = include_str!("../../../../python/robosim_ai.py");
/// The one that listens and speaks.
const ROBOSIM_VOICE: &str = include_str!("../../../../python/robosim_voice.py");
const ROBOSIM_MCP: &str = include_str!("../../../../python/robosim_mcp.py");
/// The one that plans and carries out missions with skills.
const ROBOSIM_MISSIONS: &str = include_str!("../../../../python/robosim_missions.py");

#[cfg(windows)]
const PYTHONS: [&str; 2] = ["python", "py"];
#[cfg(not(windows))]
const PYTHONS: [&str; 2] = ["python3", "python"];

/// How many lines of what Python printed are kept.
const MOST_LINES: usize = 500;

/// Puts the Python modules where programs find them, in the data folder.
pub(crate) fn install(folder: &Path) -> std::io::Result<()> {
    let modules = folder.join("programs").join("modules");
    std::fs::create_dir_all(&modules)?;
    let files = [
        ("robosim.py", ROBOSIM),
        ("robosim_ai.py", ROBOSIM_AI),
        ("robosim_voice.py", ROBOSIM_VOICE),
        ("robosim_mcp.py", ROBOSIM_MCP),
        ("robosim_missions.py", ROBOSIM_MISSIONS),
    ];
    for (name, text) in files {
        let file = modules.join(name);
        if std::fs::read_to_string(&file).ok().as_deref() != Some(text) {
            write_atomic(&file, text)?;
        }
    }
    Ok(())
}

/// The Pythons to try: Robo-Sim's own, when it is chosen and set up, or
/// else the computer's.
fn pythons(folder: &Path) -> Vec<PathBuf> {
    match crate::pyenv::own_python(folder) {
        Some(own) => vec![own],
        None => PYTHONS.into_iter().map(PathBuf::from).collect(),
    }
}

/// The whole path of the Python that programs use, or its plain name if none
/// answers.
pub(crate) fn python_path(folder: &Path) -> String {
    match crate::pyenv::own_python(folder) {
        Some(own) => own.display().to_string(),
        None => computer_python().unwrap_or_else(|| PYTHONS[0].to_owned()),
    }
}

/// The whole path of the computer's own Python, if one answers.
pub(crate) fn computer_python() -> Option<String> {
    for name in PYTHONS {
        let mut command = Command::new(name);
        command
            .args(["-c", "import sys; print(sys.executable)"])
            .stdin(Stdio::null());
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            // No console window.
            command.creation_flags(0x0800_0000);
        }
        if let Ok(out) = command.output()
            && out.status.success()
        {
            let path = String::from_utf8_lossy(&out.stdout).trim().to_owned();
            if !path.is_empty() {
                return Some(path);
            }
        }
    }
    None
}

/// Starts Python with `args`, in `folder`, where it finds `robosim`. With
/// `app`, the program talks to the app on that port.
pub(crate) fn python(folder: &Path, args: &[&str], app: Option<u16>) -> std::io::Result<Child> {
    let mut last = None;
    for name in pythons(folder) {
        let mut command = Command::new(name);
        command
            .args(args)
            .current_dir(folder)
            .env("PYTHONPATH", folder.join("programs").join("modules"))
            .env("PYTHONUNBUFFERED", "1")
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        if let Some(port) = app {
            command.env("ROBO_SIM_APP", format!("127.0.0.1:{port}"));
        }
        // The AI's keys from its settings, but not when it only lists the
        // services, which says whether a key is in the environment.
        let module = args.get(1).copied();
        let ai = matches!(module, Some("robosim_ai" | "robosim_missions"));
        if ai && !args.contains(&"--providers") {
            crate::ai::give_keys(&mut command, folder);
        }
        // Mission tests run their own simulations, with this app.
        if module == Some("robosim_missions")
            && app.is_none()
            && std::env::var_os("ROBO_SIM").is_none()
            && let Ok(exe) = std::env::current_exe()
        {
            command.env("ROBO_SIM", exe);
        }
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            // No console window.
            command.creation_flags(0x0800_0000);
        }
        match command.spawn() {
            Ok(child) => return Ok(child),
            Err(e) => last = Some(e),
        }
    }
    Err(last.unwrap_or_else(|| std::io::Error::other("no Python")))
}

/// Keeps what comes out of `stream` in `output`, line by line. The lines of
/// a `mission` that are events go to `events` instead.
pub(super) fn keep(
    stream: impl Read + Send + 'static,
    output: Arc<Mutex<VecDeque<String>>>,
    events: Arc<Mutex<VecDeque<String>>>,
    mission: bool,
) {
    std::thread::spawn(move || {
        for line in BufReader::new(stream).lines().map_while(Result::ok) {
            if mission && missions::is_event(&line) {
                say(&events, line);
            } else {
                say(&output, line);
            }
        }
    });
}

/// Adds `line` to `output`, and forgets the oldest lines beyond the most
/// that are kept.
pub(super) fn say(output: &Mutex<VecDeque<String>>, line: String) {
    let mut output = locked(output);
    output.push_back(line);
    while output.len() > MOST_LINES {
        output.pop_front();
    }
}
