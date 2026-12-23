//! A terminal inside the app: it runs one command at a time in the data
//! folder, with the chosen Python first on the PATH, and shows what it
//! prints. Buttons elsewhere in the app run the commands they suggest here.

use crate::Show;
use crate::files::locked;
use crate::panel::{Files, MENU_HEIGHT, PANEL_WIDTH};
use crate::update::{command, open_page};
use crate::{programs, pyenv};
use bevy::ecs::system::InMut;
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use std::collections::VecDeque;
use std::ffi::OsString;
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// How many lines of what the commands printed are kept.
const MOST_LINES: usize = 1000;
/// How many commands Up and Down go back through.
const MOST_HISTORY: usize = 100;
/// How long to wait for the last lines of a command that ended.
const LINGER: Duration = Duration::from_secs(2);
/// Python's name in a command.
const PYTHON: &str = if cfg!(windows) { "python" } else { "python3" };
/// How suggested commands begin, to give them a Run button.
const RUNNABLE: [&str; 6] = [
    "pip install ",
    "pip3 install ",
    "python -m ",
    "python3 -m ",
    "ollama pull ",
    "ant auth login",
];

const ABOUT: &str = "Runs a command in the data folder, as a terminal does, with the chosen \
                     Python and Robo-Sim's Python modules. One command runs at a time.";
const STOP: &str = "Ends the command, and what it started.";
const ANSWER: &str = "Sends a line to the command, for questions such as y/n.";
const COPY: &str = "Copies everything shown here.";
const CLEAR: &str = "Clears what is shown. A running command goes on.";
const FOLDER: &str = "Opens the data folder, where commands run.";

/// The Terminal: what it printed, and the command that runs.
#[derive(Resource, Default)]
pub struct Terminal {
    /// The command being typed.
    input: String,
    /// A line to send to the running command.
    answer: String,
    /// The commands typed before, the newest last.
    history: Vec<String>,
    /// Where Up and Down are in the history, or nowhere.
    browsing: Option<usize>,
    screen: Arc<Mutex<Screen>>,
    job: Option<Job>,
    /// A command to start in the next frame.
    queued: Option<String>,
    /// A command that waits for the running one to be stopped.
    waiting: Option<String>,
    /// The computer's own Python, once looked for.
    computer: Option<Option<PathBuf>>,
}

struct Job {
    child: Child,
    stdin: Option<ChildStdin>,
    /// The threads that read what it prints.
    readers: Vec<JoinHandle<()>>,
    /// When it ended, with its exit code.
    ended: Option<(Instant, Option<i32>)>,
}

/// What the commands printed, line by line.
#[derive(Default)]
struct Screen {
    lines: VecDeque<String>,
    /// The stream whose last line has not ended yet, such as a question.
    open: Option<u8>,
}

impl Screen {
    fn push(&mut self, line: String) {
        self.lines.push_back(line);
        while self.lines.len() > MOST_LINES {
            self.lines.pop_front();
        }
    }

    /// A line of the app's own.
    fn say(&mut self, line: String) {
        self.open = None;
        self.push(line);
    }

    /// Adds what `stream` printed: a line goes on until it ends, and a
    /// carriage return starts it again, as progress bars do.
    fn add(&mut self, stream: u8, text: &str) {
        let pieces: Vec<&str> = text.split('\n').collect();
        let last = pieces.len() - 1;
        for (i, piece) in pieces.into_iter().enumerate() {
            let piece = piece.strip_suffix('\r').unwrap_or(piece);
            let (again, piece) = match piece.rsplit_once('\r') {
                Some((_, after)) => (true, after),
                None => (false, piece),
            };
            let piece = strip_ansi(piece);
            let ended = i < last;
            if self.open == Some(stream)
                && let Some(line) = self.lines.back_mut()
            {
                if again {
                    line.clear();
                }
                line.push_str(&piece);
            } else if !piece.is_empty() || ended {
                self.push(piece);
                self.open = Some(stream);
            }
            if ended {
                self.open = None;
            }
        }
    }
}

/// Text without the codes that colour it or move the cursor, and without
/// other control characters but tabs.
pub fn strip_ansi(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut chars = text.chars().peekable();
    while let Some(c) = chars.next() {
        if c != '\u{1b}' {
            if !c.is_control() || c == '\t' {
                out.push(c);
            }
            continue;
        }
        match chars.next() {
            // Numbers, then a letter.
            Some('[') => {
                for c in chars.by_ref() {
                    if ('@'..='~').contains(&c) {
                        break;
                    }
                }
            }
            // A title or a link, up to a bell or ESC \.
            Some(']') => {
                for c in chars.by_ref() {
                    if c == '\u{7}' || c == '\u{1b}' {
                        break;
                    }
                }
                let _ = chars.next_if_eq(&'\\');
            }
            // Others are two characters long.
            _ => {}
        }
    }
    out
}

/// The command that runs in its place with Robo-Sim's Python `python`: uv
/// installs packages into it, where pip would use another Python.
fn pip_to_uv(command: &str, python: &str) -> Option<String> {
    const PIPS: [&str; 5] = [
        "python -m pip ",
        "python3 -m pip ",
        "py -m pip ",
        "pip3 ",
        "pip ",
    ];
    let command = command.trim();
    let rest = PIPS.iter().find_map(|pip| command.strip_prefix(pip))?;
    let rest = rest.trim_start();
    let verb = rest.split(' ').next()?;
    let tail = &rest[verb.len()..];
    let known = matches!(verb, "install" | "uninstall" | "list" | "show" | "freeze");
    known.then(|| format!("uv pip {verb} --python \"{python}\"{tail}"))
}

/// The whole command that `line` suggests, if it has no parts to fill in.
pub fn runnable(line: &str) -> Option<&str> {
    let start = RUNNABLE.iter().filter_map(|r| line.find(r)).min()?;
    let command = line[start..].split(',').next()?;
    let command = command.trim().trim_end_matches(['.', '`']).trim();
    let blanks = ["<", ">", "$", "`", "…", "...", "USER/", "|"];
    let filled = !blanks.iter().any(|b| command.contains(b));
    (filled && !command.is_empty()).then_some(command)
}

/// A small Run button for a suggested command. Returns whether it was
/// clicked.
pub fn run_button(ui: &mut egui::Ui, command: &str) -> bool {
    let hover = format!("Runs {command} in the Terminal");
    ui.small_button("Run").on_hover_text(hover).clicked()
}

/// The platform's shell, with `line` to run.
fn shell(line: &str) -> Command {
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        let mut shell = command("cmd");
        // /S keeps the line as it is, inside the outer quotes.
        shell.raw_arg(format!("/D /S /C \"{line}\""));
        shell
    }
    #[cfg(not(windows))]
    {
        use std::os::unix::process::CommandExt;
        let mut shell = command("sh");
        shell.arg("-c").arg(line);
        // A group of its own, so that Stop also ends what it started.
        shell.process_group(0);
        shell
    }
}

/// `first`, then the folders already in the variable `name`.
fn before(first: Vec<PathBuf>, name: &str) -> Option<OsString> {
    let old = std::env::var_os(name).unwrap_or_default();
    let mut all = first;
    all.extend(std::env::split_paths(&old));
    std::env::join_paths(all).ok()
}

/// What commands find: the chosen Python first on the PATH, Robo-Sim's
/// modules, and the keys entered in AI settings. The keys are never shown.
fn environment(shell: &mut Command, data: &Path, computer: Option<&Path>) {
    let mut first = Vec::new();
    if let Some(own) = pyenv::own_python(data) {
        first.extend(own.parent().map(Path::to_owned));
        first.extend(pyenv::uv_file(data).parent().map(Path::to_owned));
        shell.env("VIRTUAL_ENV", pyenv::env_dir(data));
        pyenv::uv_env(shell, data);
    } else if let Some(python) = computer {
        first.extend(python.parent().map(Path::to_owned));
    }
    if let Some(path) = before(first, "PATH") {
        shell.env("PATH", path);
    }
    let modules = data.join("programs").join("modules");
    if let Some(path) = before(vec![modules], "PYTHONPATH") {
        shell.env("PYTHONPATH", path);
    }
    shell
        .env("PYTHONUNBUFFERED", "1")
        .env("PYTHONIOENCODING", "utf-8");
    crate::ai::give_keys(shell, data);
}

/// Reads what `stream` prints onto the screen, as it comes.
fn read(
    mut stream: impl Read + Send + 'static,
    screen: Arc<Mutex<Screen>>,
    n: u8,
) -> JoinHandle<()> {
    std::thread::spawn(move || {
        let mut buffer = [0u8; 4096];
        let mut rest = Vec::new();
        loop {
            let count = match stream.read(&mut buffer) {
                Ok(0) | Err(_) => break,
                Ok(count) => count,
            };
            rest.extend_from_slice(&buffer[..count]);
            // A letter cut in two waits for its other half.
            let whole = match std::str::from_utf8(&rest) {
                Err(e) if e.error_len().is_none() => e.valid_up_to(),
                _ => rest.len(),
            };
            let text = String::from_utf8_lossy(&rest[..whole]).into_owned();
            rest.drain(..whole);
            locked(&screen).add(n, &text);
        }
        if !rest.is_empty() {
            locked(&screen).add(n, &String::from_utf8_lossy(&rest));
        }
    })
}

impl Terminal {
    /// Runs `command` in the Terminal, or asks to stop the one that runs.
    pub fn run(&mut self, command: impl Into<String>) {
        let command = command.into();
        if self.job.is_some() {
            self.waiting = Some(command);
        } else {
            self.queued = Some(command);
        }
    }

    /// Whether a command runs, so that the app draws often enough.
    pub fn busy(&self) -> bool {
        self.job.is_some()
    }

    fn say(&self, line: impl Into<String>) {
        locked(&self.screen).say(line.into());
    }

    fn start(&mut self, command: String, data: &Path) {
        // The modules that `python -m robosim_ai` and others need.
        let _ = programs::install(data);
        let own = pyenv::own_python(data);
        let command = match &own {
            Some(python) => pip_to_uv(&command, &python.display().to_string()).unwrap_or(command),
            None => command,
        };
        if own.is_none() && self.computer.is_none() {
            self.computer = Some(programs::computer_python().map(PathBuf::from));
        }
        self.say(format!("> {command}"));
        let mut shell = shell(&command);
        shell
            .current_dir(data)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        let computer = self.computer.as_ref().and_then(Option::as_deref);
        environment(&mut shell, data, computer);
        match shell.spawn() {
            Ok(mut child) => {
                let mut readers = Vec::new();
                if let Some(out) = child.stdout.take() {
                    readers.push(read(out, Arc::clone(&self.screen), 0));
                }
                if let Some(err) = child.stderr.take() {
                    readers.push(read(err, Arc::clone(&self.screen), 1));
                }
                let stdin = child.stdin.take();
                self.job = Some(Job {
                    child,
                    stdin,
                    readers,
                    ended: None,
                });
            }
            Err(e) => self.say(format!("It did not start: {e}")),
        }
    }

    /// Ends the command, and what it started.
    fn stop(&mut self) {
        let Some(job) = &mut self.job else {
            return;
        };
        job.stdin = None;
        let pid = job.child.id().to_string();
        let group = format!("-{pid}");
        // cmd does not end what it started, and sh ends only itself.
        let program = if cfg!(windows) { "taskkill" } else { "kill" };
        let mut kill = command(program);
        if cfg!(windows) {
            kill.args(["/T", "/F", "/PID", pid.as_str()]);
        } else {
            kill.args(["-KILL", "--", group.as_str()]);
        }
        let _ = kill
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status();
        let _ = job.child.kill();
        self.say("Stopped.");
    }

    /// Sends the answer to the running command.
    fn send(&mut self) {
        let answer = std::mem::take(&mut self.answer);
        let stdin = self.job.as_mut().and_then(|job| job.stdin.as_mut());
        let sent = stdin.is_some_and(|stdin| {
            let written = writeln!(stdin, "{answer}");
            written.and_then(|()| stdin.flush()).is_ok()
        });
        if sent {
            self.say(answer);
        } else {
            self.say("The command takes no more answers.");
        }
    }

    /// Keeps a typed command for Up and Down.
    fn remember(&mut self, command: &str) {
        if self.history.last().is_none_or(|last| last != command) {
            self.history.push(command.to_owned());
        }
        if self.history.len() > MOST_HISTORY {
            self.history.remove(0);
        }
        self.browsing = None;
    }

    /// Shows the command before or after, in the history.
    fn browse(&mut self, up: bool) {
        let Some(last) = self.history.len().checked_sub(1) else {
            return;
        };
        self.browsing = match (self.browsing, up) {
            (None, true) => Some(last),
            (Some(i), true) => Some(i.saturating_sub(1)),
            (Some(i), false) if i < last => Some(i + 1),
            (_, false) => None,
        };
        self.input = (self.browsing)
            .map(|i| self.history[i].clone())
            .unwrap_or_default();
    }
}

/// Notices when the command ends, and starts the next one.
pub fn poll(mut terminal: ResMut<Terminal>, files: Res<Files>) {
    if terminal.job.is_none() && terminal.queued.is_none() {
        return;
    }
    let terminal = &mut *terminal;
    if let Some(job) = &mut terminal.job {
        if job.ended.is_none() {
            job.ended = match job.child.try_wait() {
                Ok(Some(status)) => Some((Instant::now(), status.code())),
                Ok(None) => None,
                Err(_) => Some((Instant::now(), None)),
            };
        }
        let read = job.readers.iter().all(JoinHandle::is_finished);
        if let Some((when, code)) = job.ended
            && (read || when.elapsed() > LINGER)
        {
            terminal.job = None;
            let said = match code {
                Some(0) => "Done.".to_owned(),
                Some(code) => format!("It ended with code {code}."),
                None => "It ended.".to_owned(),
            };
            terminal.say(said);
        }
    }
    if terminal.job.is_none()
        && let Some(command) = terminal.queued.take()
    {
        terminal.start(command, files.0.folder());
    }
}

/// The Terminal window, while `show.terminal` is set.
pub fn window(
    mut contexts: EguiContexts,
    mut show: ResMut<Show>,
    mut terminal: ResMut<Terminal>,
    files: Res<Files>,
) -> Result {
    if !show.terminal {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let mut open = true;
    egui::Window::new("Terminal")
        .open(&mut open)
        .default_pos([PANEL_WIDTH + 30.0, MENU_HEIGHT + 300.0])
        .default_size([640.0, 360.0])
        .show(ctx, |ui| body(ui, &mut terminal, files.0.folder()));
    show.terminal = open;
    Ok(())
}

/// The inside of the Terminal window, for a dock tab.
#[allow(dead_code)]
pub fn tab(InMut(ui): InMut<egui::Ui>, mut terminal: ResMut<Terminal>, files: Res<Files>) {
    body(ui, &mut terminal, files.0.folder());
}

fn body(ui: &mut egui::Ui, terminal: &mut Terminal, data: &Path) {
    let running = terminal.job.is_some();
    ui.horizontal_wrapped(|ui| {
        ui.weak(ABOUT);
    });
    ui.horizontal_wrapped(|ui| {
        for handy in [
            format!("{PYTHON} --version"),
            format!("{PYTHON} -m pip list"),
        ] {
            if ui.small_button(handy.as_str()).clicked() {
                terminal.run(handy);
            }
        }
        let open = ui.small_button("Open data folder");
        if open.on_hover_text(FOLDER).clicked() {
            open_page(&data.to_string_lossy());
        }
        if ui.small_button("Copy all").on_hover_text(COPY).clicked() {
            let lines = locked(&terminal.screen).lines.clone();
            ui.ctx().copy_text(Vec::from(lines).join("\n"));
        }
        if ui.small_button("Clear").on_hover_text(CLEAR).clicked() {
            *locked(&terminal.screen) = Screen::default();
        }
    });
    if let Some(waiting) = terminal.waiting.clone() {
        ui.horizontal_wrapped(|ui| {
            ui.label(format!("Stop the running command first, to run: {waiting}"));
            if ui.button("Stop it, and run").clicked() {
                terminal.stop();
                terminal.queued = terminal.waiting.take();
            }
            if ui.button("Keep it").clicked() {
                terminal.waiting = None;
            }
        });
    }
    let height = (ui.available_height() - 40.0).max(120.0);
    egui::ScrollArea::vertical()
        .id_salt("terminal")
        .max_height(height)
        .auto_shrink(false)
        .stick_to_bottom(true)
        .show(ui, |ui| {
            for line in locked(&terminal.screen).lines.iter() {
                ui.monospace(line);
            }
        });
    ui.separator();
    if running {
        ui.horizontal(|ui| {
            ui.label("Answer").on_hover_text(ANSWER);
            let field = egui::TextEdit::singleline(&mut terminal.answer)
                .hint_text("such as y, then Enter")
                .desired_width((ui.available_width() - 120.0).max(80.0));
            let typed = ui.add(field).on_hover_text(ANSWER);
            let enter = typed.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
            if ui.button("Send").on_hover_text(ANSWER).clicked() || enter {
                terminal.send();
                typed.request_focus();
            }
            if ui.button("Stop").on_hover_text(STOP).clicked() {
                terminal.stop();
            }
        });
        return;
    }
    let id = egui::Id::new("terminal command");
    if ui.memory(|m| m.has_focus(id)) {
        let (up, down) = ui.input_mut(|i| {
            let mut key = |k| i.consume_key(egui::Modifiers::NONE, k);
            (key(egui::Key::ArrowUp), key(egui::Key::ArrowDown))
        });
        if up || down {
            terminal.browse(up);
        }
    }
    ui.horizontal(|ui| {
        let field = egui::TextEdit::singleline(&mut terminal.input)
            .id(id)
            .hint_text(format!("a command, such as {PYTHON} --version"))
            .font(egui::TextStyle::Monospace)
            .desired_width((ui.available_width() - 60.0).max(80.0));
        let typed = ui.add(field);
        let enter = typed.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
        let run = ui.button("Run").clicked() || enter;
        let command = terminal.input.trim().to_owned();
        if run && !command.is_empty() {
            terminal.input.clear();
            terminal.remember(&command);
            terminal.run(command);
            typed.request_focus();
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn colours_are_left_out() {
        assert_eq!(strip_ansi("\u{1b}[1;32mok\u{1b}[0m done"), "ok done");
        assert_eq!(strip_ansi("\u{1b}]0;title\u{7}text"), "text");
        assert_eq!(strip_ansi("\u{1b}]8;;http://x\u{1b}\\link"), "link");
        assert_eq!(strip_ansi("a\tb\u{8}c"), "a\tbc");
        assert_eq!(strip_ansi("\u{1b}(Bplain"), "Bplain");
        assert_eq!(strip_ansi("no codes"), "no codes");
    }

    #[test]
    fn lines_come_as_they_are_printed() {
        let mut screen = Screen::default();
        screen.add(0, "one\ntw");
        screen.add(0, "o\r\nProceed (y/n)? ");
        assert_eq!(screen.lines, ["one", "two", "Proceed (y/n)? "]);
        screen.add(1, "error\n");
        screen.add(0, "10%\r50%");
        screen.add(0, "\r100%\n\n");
        let lines = ["one", "two", "Proceed (y/n)? ", "error", "100%", ""];
        assert_eq!(screen.lines, lines);
        screen.say("Done.".to_owned());
        assert_eq!(screen.lines.back().map(String::as_str), Some("Done."));
    }

    #[test]
    fn pip_becomes_uv_for_robo_sims_python() {
        let python = "/data/python/env/bin/python";
        let uv = |command| pip_to_uv(command, python);
        let install = "uv pip install --python \"/data/python/env/bin/python\" openai";
        assert_eq!(uv("pip install openai").as_deref(), Some(install));
        assert_eq!(uv("  pip3 install openai ").as_deref(), Some(install));
        assert_eq!(uv("python -m pip install openai").as_deref(), Some(install));
        let list = "uv pip list --python \"/data/python/env/bin/python\"";
        assert_eq!(uv("python3 -m pip list").as_deref(), Some(list));
        assert_eq!(uv("python -m robosim_ai --providers"), None);
        assert_eq!(uv("pipx install black"), None);
        assert_eq!(uv("pip"), None);
        assert_eq!(uv("pip help"), None);
    }

    #[test]
    fn suggested_commands_are_found() {
        let line = "Claude (anthropic): missing: pip install anthropic";
        assert_eq!(runnable(line), Some("pip install anthropic"));
        let line = "Claude sign-in: missing: ant auth login, or set ANTHROPIC_API_KEY";
        assert_eq!(runnable(line), Some("ant auth login"));
        let line = "To listen: pip install sounddevice faster-whisper";
        assert_eq!(runnable(line), Some("pip install sounddevice faster-whisper"));
        assert_eq!(runnable("To speak: sudo apt install espeak-ng"), None);
        assert_eq!(runnable("ollama pull hf.co/USER/REPO"), None);
        assert_eq!(runnable("run `python -m robosim_ai <task>`"), None);
        assert_eq!(runnable("Python 3.12.1: works"), None);
    }
}
