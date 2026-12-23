//! Python programs that drive the robot in the view, and writing one with an
//! AI from a task in plain language. A program talks to the app as it would
//! to `robo-serve`, through `python/robosim.py`, which the app carries.

use crate::ai::Choice;
use crate::browse::{self, Browser};
use crate::code;
use crate::panel::{Files, MENU_HEIGHT, PANEL_WIDTH, red};
use crate::session::Session;
use crate::{Options, Show};
use anyhow::{bail, ensure};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::RichText;
use robo_models::serve::{Answer, Guest};
use robo_sim::scene::Place;
use robo_sim::suite::{Goal, Hand};
use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{Shutdown, TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

/// The Python module that programs use, and the one that writes programs.
const ROBOSIM: &str = include_str!("../../../python/robosim.py");
const ROBOSIM_AI: &str = include_str!("../../../python/robosim_ai.py");
/// The one that listens and speaks.
const ROBOSIM_VOICE: &str = include_str!("../../../python/robosim_voice.py");
const ROBOSIM_MCP: &str = include_str!("../../../python/robosim_mcp.py");
/// Programs to start from.
const EXAMPLES: [Example; 7] = [
    Example {
        file: "wander.py",
        title: "Wander around",
        about: "Drives, and turns away from obstacles with its laser.",
        suits: Suits::Moving,
        text: include_str!("../../../examples/wander.py"),
    },
    Example {
        file: "patrol.py",
        title: "Patrol the places",
        about: "Goes to the scene's places one after the other, a few rounds, and says where \
                it is.",
        suits: Suits::Any,
        text: include_str!("../../../examples/patrol.py"),
    },
    Example {
        file: "fetch.py",
        title: "Find a crate",
        about: "Looks around for a crate, and at the scene's places, and stops in front of it.",
        suits: Suits::Moving,
        text: include_str!("../../../examples/fetch.py"),
    },
    Example {
        file: "follow.py",
        title: "Follow a person",
        about: "Follows the nearest person and keeps a distance. Stops when it has lost them.",
        suits: Suits::Moving,
        text: include_str!("../../../examples/follow.py"),
    },
    Example {
        file: "map_room.py",
        title: "Map a room",
        about: "Drives around for a while, so that its laser draws the map, then goes back \
                to the start.",
        suits: Suits::Moving,
        text: include_str!("../../../examples/map_room.py"),
    },
    Example {
        file: "voice.py",
        title: "Do what it hears",
        about: "Listens, and goes to the place or finds the thing that it heard. \"Stop\" \
                ends it.",
        suits: Suits::Any,
        text: include_str!("../../../examples/voice.py"),
    },
    Example {
        file: "pick_place.py",
        title: "Pick and place",
        about: "An arm picks up the red cube and puts it down in another spot on the table.",
        suits: Suits::Arm,
        text: include_str!("../../../examples/pick_place.py"),
    },
];

/// A program to start from.
struct Example {
    file: &'static str,
    title: &'static str,
    /// What it does, in one line.
    about: &'static str,
    suits: Suits,
    text: &'static str,
}

/// The robots that an example is made for.
#[derive(Clone, Copy)]
enum Suits {
    /// Robots that drive, walk or fly.
    Moving,
    Arm,
    Any,
}

impl Suits {
    fn label(self) -> &'static str {
        match self {
            Suits::Moving => "wheeled or legged",
            Suits::Arm => "arm",
            Suits::Any => "any robot",
        }
    }

    /// Whether it is made for this robot: an arm or not.
    fn fits(self, arm: bool) -> bool {
        match self {
            Suits::Moving => !arm,
            Suits::Arm => arm,
            Suits::Any => true,
        }
    }
}

const OTHER_ROBOT: &str = "It is made for another kind of robot than this one, but you can \
                           try it.";

#[cfg(windows)]
const PYTHONS: [&str; 2] = ["python", "py"];
#[cfg(not(windows))]
const PYTHONS: [&str; 2] = ["python3", "python"];

/// How many lines of what Python printed are kept.
const MOST_LINES: usize = 500;
/// How many of them go to the AI, to fix a program.
const MOST_SENT: usize = 40;

const ABOUT: &str = "A Python program drives the robot here, as it would drive the real \
                     one. Python has to be installed.";
const RUN: &str = "Saves the program and runs it here. To run it on the real robot, run \
                   `python program.py --real` beside robosim.py.";
const REAL: &str = "Programs run in the simulation. Disconnect the real robot first.";
const CHECK_SETUP: &str = "Says what this computer has for programs: Python, the AI, and \
                           listening and speaking. Nothing is installed.";
/// The Python that checks the setup. It prints what is missing, and how to
/// get it.
const CHECK: &str = r#"import importlib.util, os, platform, shutil, subprocess
has = lambda m: importlib.util.find_spec(m) is not None
print("Python " + platform.python_version() + ": works")
ai = "installed" if has("anthropic") else "missing: pip install anthropic"
print("Claude (anthropic): " + ai)
ai = "installed" if has("openai") else "missing: pip install openai"
print("Other AI services and local models (openai): " + ai)
signed = False
if shutil.which("ant"):
    try:
        status = ["ant", "auth", "status"]
        done = subprocess.run(status, capture_output=True, text=True, timeout=20)
        signed = done.returncode == 0 and "(active)" in done.stdout
    except Exception:
        pass
if os.environ.get("ANTHROPIC_API_KEY"):
    print("Claude sign-in: ANTHROPIC_API_KEY is set")
elif signed:
    print("Claude sign-in: signed in with ant")
else:
    print("Claude sign-in: missing: ant auth login, or set ANTHROPIC_API_KEY")
try:
    import robosim_voice
    voice = robosim_voice.check()
    print("Listening: " + ("works" if voice["listen"] else "missing"))
    print("Speaking: " + (voice["speaker"] or "missing"))
    for line in voice["missing"]:
        print("  " + line)
except Exception as e:
    print("Voice: " + str(e))
"#;
const GO_TO_ERROR: &str = "Puts the cursor at the start of that line.";
const COMMANDS: &str = "The robot's commands, with what each does. A click puts one into \
                        the program, where the cursor is.";
const PILOT: &str = "The AI drives the robot itself, live, in the simulation: it looks at what \
                     the robot senses and sends it commands until the task is done. Stop ends \
                     it at once. It asks the AI many times, so it costs more than a program.";
const AI_SETTINGS: &str = "Which AI writes, fixes and drives: a service, or a model on this \
                           computer";
const FILE: &str = "The program's file. A path that is not whole starts in the data folder.";
const OPEN: &str = "Choose a Python program to open. Changes to the one shown that are not \
                    saved are kept in programs/unsaved.py.";
const SAVE: &str = "Saves the program in the file named on the left";
const SAVE_AS: &str = "Choose a folder and a name to save the program under";
const CLEAR: &str = "Clears what the program printed. The program and its error mark stay.";
const RECORD: &str = "Choose Record, then send the robot as usual: clicks in the view, \
                      places, the drive pad, the arm picture and the gripper. Each goal \
                      becomes a line of the program. An arm's tool comes back pointing down.";

/// The Program window: the task, the program, and what runs.
#[derive(Resource, Default)]
pub struct Programs {
    /// What the robot is to do, in plain language.
    task: String,
    /// The program's text.
    code: String,
    /// The text as last opened, saved or written by the AI, to notice edits.
    saved: String,
    /// Its file, in the data folder unless the path is a whole one.
    file: String,
    /// What Python printed, the newest last.
    output: Arc<Mutex<VecDeque<String>>>,
    /// Python, writing a program or running one.
    job: Option<Job>,
    /// Where the cursor is in the program, in characters, and where it goes.
    cursor: Option<usize>,
    jump: Option<usize>,
    /// The program that ran last stopped with an error, in this line if known.
    failed: bool,
    error_line: Option<usize>,
    /// The file browser of Open… or Save as…, while it shows, and whether it
    /// saves.
    browser: Option<(Browser, bool)>,
}

struct Job {
    child: Child,
    /// The file that the AI writes. None for a program that runs.
    writes: Option<PathBuf>,
    link: Option<Link>,
    /// The AI drives, live.
    pilot: bool,
}

/// What the window shows of the session.
struct Now {
    real: bool,
    /// Whether the robot is an arm.
    arm: bool,
    /// How many steps were recorded, while recording.
    recorded: Option<usize>,
    robot: String,
    scene: String,
    /// The AI that is chosen.
    ai: Choice,
    /// The data folder, and the folders that files were chosen in lately.
    data: PathBuf,
    recent: Vec<PathBuf>,
}

/// What was chosen in the window.
enum Todo {
    Write,
    Run,
    Stop,
    /// Opens this file.
    Open(PathBuf),
    Save,
    /// Saves the program in this file.
    SaveAs(PathBuf),
    Example(usize),
    Record,
    Recorded,
    Forget,
    Check,
    Fix,
    Pilot,
    AiSettings,
}

impl Programs {
    /// Whether a program runs, so that the simulation must not rest.
    pub fn runs(&self) -> bool {
        self.job.as_ref().is_some_and(|j| j.link.is_some())
    }

    /// Whether Python writes or runs a program.
    pub fn busy(&self) -> bool {
        self.job.is_some()
    }

    fn writes(&self) -> bool {
        self.job.as_ref().is_some_and(|j| j.writes.is_some())
    }

    fn say(&self, line: impl Into<String>) {
        say(&self.output, line.into());
    }

    /// The program shown and what Python printed, for the AI to read.
    pub fn shown(&self) -> (&str, Vec<String>) {
        (&self.code, locked(&self.output).iter().cloned().collect())
    }

    fn ui(&mut self, ui: &mut egui::Ui, now: &Now) -> Option<Todo> {
        let mut todo = None;
        let busy = self.job.is_some();
        let (real, recorded) = (now.real, now.recorded);
        ui.horizontal(|ui| {
            ui.weak(ABOUT);
            let check = ui.small_button("Check setup").on_hover_text(CHECK_SETUP);
            if check.clicked() {
                todo = Some(Todo::Check);
            }
        });
        let (robot, scene) = (&now.robot, &now.scene);
        ui.label(format!(
            "It drives the {robot} in the {scene} scene, as the view shows."
        ));
        ui.add_space(4.0);
        let ai = ai_text(&now.ai);
        ui.horizontal(|ui| {
            let title = RichText::new("Tell it what to do").strong();
            ui.label(title).on_hover_text(&ai);
            let choose = ui.small_button(format!("AI: {}", now.ai.label()));
            if choose.on_hover_text(AI_SETTINGS).clicked() {
                todo = Some(Todo::AiSettings);
            }
        });
        let task = egui::TextEdit::multiline(&mut self.task)
            .hint_text("find the crate and stop in front of it")
            .desired_rows(2)
            .desired_width(f32::INFINITY);
        ui.add(task);
        ui.horizontal(|ui| {
            let can = !busy && !self.task.trim().is_empty();
            let write = ui.add_enabled(can, egui::Button::new("Write the program"));
            if write.on_hover_text(&ai).clicked() {
                todo = Some(Todo::Write);
            }
            let drive = ui.add_enabled(can && !real, egui::Button::new("Let the AI drive"));
            let hover = if real { REAL } else { PILOT };
            let drive = drive.on_hover_text(hover).on_disabled_hover_text(hover);
            if drive.clicked() {
                todo = Some(Todo::Pilot);
            }
            if self.writes() {
                ui.spinner();
                ui.weak("The AI writes it…");
            }
        });
        ui.horizontal(|ui| {
            let title = RichText::new("Or show it").strong();
            ui.label(title).on_hover_text(RECORD);
            match recorded {
                None => {
                    if ui.button("Record").on_hover_text(RECORD).clicked() {
                        todo = Some(Todo::Record);
                    }
                }
                Some(steps) => {
                    ui.label(format!("Recording: {steps} steps"));
                    let make = egui::Button::new("Make a program of it");
                    if ui.add_enabled(steps > 0, make).clicked() {
                        todo = Some(Todo::Recorded);
                    }
                    if ui.small_button("Cancel").clicked() {
                        todo = Some(Todo::Forget);
                    }
                }
            }
        });
        ui.separator();
        let mut browse = None;
        ui.horizontal(|ui| {
            ui.label("File");
            let field = egui::TextEdit::singleline(&mut self.file)
                .hint_text("programs/name.py")
                .desired_width(180.0);
            ui.add(field).on_hover_text(FILE);
            if ui.button("Open…").on_hover_text(OPEN).clicked() {
                browse = Some(false);
            }
            if ui.button("Save").on_hover_text(SAVE).clicked() {
                todo = Some(Todo::Save);
            }
            if ui.button("Save as…").on_hover_text(SAVE_AS).clicked() {
                browse = Some(true);
            }
        });
        if let Some(saving) = browse {
            self.browse(now, saving);
        }
        let mut close = false;
        if let Some((browser, saving)) = &mut self.browser {
            let picked = browser.show(ui, &now.recent);
            close = ui.button("Cancel").clicked();
            if let Some(file) = picked {
                let chosen = if *saving {
                    Todo::SaveAs(file)
                } else {
                    Todo::Open(file)
                };
                todo = Some(chosen);
                close = true;
            }
        }
        if close {
            self.browser = None;
        }
        ui.menu_button("Start from an example…", |ui| {
            for (i, example) in EXAMPLES.iter().enumerate() {
                let label = format!("{}  ({})", example.title, example.suits.label());
                let hover = if example.suits.fits(now.arm) {
                    example.about.to_owned()
                } else {
                    format!("{}\n\n{OTHER_ROBOT}", example.about)
                };
                if ui.button(label).on_hover_text(hover).clicked() {
                    todo = Some(Todo::Example(i));
                    ui.close();
                }
            }
        });
        let (dark, error_line) = (ui.visuals().dark_mode, self.error_line);
        let mut layouter = |ui: &egui::Ui, text: &dyn egui::TextBuffer, wrap: f32| {
            let mut job = code::layout(text.as_str(), dark, error_line);
            job.wrap.max_width = wrap;
            ui.fonts_mut(|f| f.layout_job(job))
        };
        let id = egui::Id::new("program code");
        // The AI's program replaces it soon.
        let writing = self.writes();
        let jump = self.jump.take();
        if let Some(n) = jump {
            let mut state = egui::TextEdit::load_state(ui.ctx(), id).unwrap_or_default();
            let at = egui::text::CCursor::new(n);
            let cursor = Some(egui::text::CCursorRange::one(at));
            state.cursor.set_char_range(cursor);
            state.store(ui.ctx(), id);
            ui.memory_mut(|m| m.request_focus(id));
        }
        egui::ScrollArea::vertical()
            .id_salt("program")
            .max_height(320.0)
            .show(ui, |ui| {
                let code = egui::TextEdit::multiline(&mut self.code)
                    .id(id)
                    .interactive(!writing)
                    .code_editor()
                    .lock_focus(true)
                    .desired_rows(14)
                    .desired_width(f32::INFINITY)
                    .layouter(&mut layouter);
                let output = code.show(ui);
                if let Some(range) = output.cursor_range {
                    self.cursor = Some(range.primary.index.0);
                }
                if let Some(n) = jump {
                    let at = egui::text::CCursor::new(n);
                    let at = output.galley.pos_from_cursor(at);
                    let rect = at.translate(output.galley_pos.to_vec2());
                    ui.scroll_to_rect(rect, Some(egui::Align::Center));
                }
            });
        let mut insert = None;
        ui.horizontal(|ui| {
            ui.menu_button("Commands", |ui| {
                ui.weak("Click one to put it where the cursor is.");
                for (text, about) in code::COMMANDS {
                    let command = ui.button(RichText::new(text).monospace());
                    if command.on_hover_text(about).clicked() {
                        insert = Some(text);
                    }
                }
            })
            .response
            .on_hover_text(COMMANDS);
            if let Some(n) = self.cursor {
                ui.weak(format!("Line {}", code::line_at(&self.code, n)));
            }
            if let Some(line) = self.error_line {
                let text = RichText::new(format!("The error is in line {line}.")).color(red());
                if ui.link(text).on_hover_text(GO_TO_ERROR).clicked() {
                    self.jump = Some(code::line_start(&self.code, line));
                }
            }
        });
        if let Some(text) = insert {
            let at = code::byte_at(&self.code, self.cursor.unwrap_or(usize::MAX));
            self.code.insert_str(at, text);
            self.cursor = self.cursor.map(|n| n + text.chars().count());
        }
        ui.horizontal(|ui| {
            if busy {
                if ui.button("Stop").clicked() {
                    todo = Some(Todo::Stop);
                }
                if self.runs() {
                    ui.spinner();
                    ui.weak("It runs.");
                }
            } else {
                let can = !real && !self.code.trim().is_empty();
                let run = ui.add_enabled(can, egui::Button::new("Run"));
                if run.on_hover_text(RUN).clicked() {
                    todo = Some(Todo::Run);
                }
                if self.failed {
                    let fix = ui.button("Ask the AI to fix it");
                    if fix.on_hover_text(fix_text(&now.ai)).clicked() {
                        todo = Some(Todo::Fix);
                    }
                }
                if real {
                    ui.weak(REAL);
                }
            }
        });
        let mut output = locked(&self.output);
        if !output.is_empty() {
            ui.separator();
            ui.horizontal(|ui| {
                ui.weak("What Python printed");
                if ui.small_button("Clear").on_hover_text(CLEAR).clicked() {
                    output.clear();
                }
            });
            egui::ScrollArea::vertical()
                .id_salt("printed")
                .max_height(160.0)
                .stick_to_bottom(true)
                .show(ui, |ui| {
                    for line in output.iter() {
                        ui.monospace(line);
                    }
                });
        }
        todo
    }

    fn act(
        &mut self,
        todo: Todo,
        folder: &Path,
        session: &mut Session,
        options: &Options,
        ai: &Choice,
    ) {
        let done = match todo {
            Todo::Write => self.write(folder, options, ai),
            Todo::Run => self.run(folder, session, options),
            Todo::Pilot => self.pilot(folder, session, options, ai),
            // The window opens the AI settings.
            Todo::AiSettings => Ok(()),
            Todo::Stop => {
                self.stop(session);
                Ok(())
            }
            Todo::Open(file) => {
                self.open_file(&file, folder);
                Ok(())
            }
            Todo::Save => self.save(folder).map(|_| ()),
            Todo::SaveAs(file) => {
                self.file = shown_path(&file, folder);
                self.save(folder).map(|_| ())
            }
            Todo::Example(i) => {
                let example = &EXAMPLES[i];
                self.keep_unsaved(folder);
                self.shows(example.text.to_owned());
                self.file = format!("programs/{}", example.file);
                Ok(())
            }
            Todo::Record => {
                session.recording = Some(Vec::new());
                Ok(())
            }
            Todo::Recorded => {
                let goals = session.recording.take().unwrap_or_default();
                self.keep_unsaved(folder);
                self.shows(recorded(&goals, session, options));
                self.file = "programs/recorded.py".to_owned();
                self.say("The program is made, in place of the one shown. Read it, then Run.");
                Ok(())
            }
            Todo::Forget => {
                session.recording = None;
                Ok(())
            }
            Todo::Check => self.check(folder),
            Todo::Fix => self.fix(folder, options, ai),
        };
        if let Err(e) = done {
            self.say(format!("{e:#}"));
        }
    }

    /// Runs a program that looks for `thing` and stops in front of it.
    pub fn find(
        &mut self,
        thing: &str,
        folder: &Path,
        session: &mut Session,
        options: &Options,
    ) -> anyhow::Result<()> {
        ensure!(!self.busy(), "A program runs already: stop it first.");
        let thing: String = (thing.chars())
            .filter(|c| c.is_alphanumeric() || matches!(c, ' ' | '-' | '_'))
            .collect();
        let thing = thing.trim();
        ensure!(!thing.is_empty(), "Say what to find, such as crate.");
        self.keep_unsaved(folder);
        self.code = format!(
            "\"\"\"Finds a {thing} and stops in front of it.\"\"\"\n\nimport robosim\n\n\n\
             def task(sim):\n    return robosim.find(sim, {thing:?}) is not None\n\n\n\
             if __name__ == \"__main__\":\n    \
             raise SystemExit(0 if robosim.main(task) else 1)\n"
        );
        self.file = "programs/find.py".to_owned();
        self.run(folder, session, options)
    }

    /// Has the AI write a program for `task`, in the Program window.
    pub fn ask(
        &mut self,
        task: &str,
        folder: &Path,
        options: &Options,
        ai: &Choice,
    ) -> anyhow::Result<()> {
        ensure!(!self.busy(), "A program runs already: stop it first.");
        self.task = task.trim().to_owned();
        self.write(folder, options, ai)
    }

    /// Says what this computer has for programs, in the window.
    fn check(&mut self, folder: &Path) -> anyhow::Result<()> {
        install(folder)?;
        let mut child = self.start(folder, &["-c", CHECK], None)?;
        self.say("Checks the setup…");
        std::thread::spawn(move || {
            let _ = child.wait();
        });
        Ok(())
    }

    /// Has the AI fix the program, from what Python printed when it stopped.
    fn fix(&mut self, folder: &Path, options: &Options, ai: &Choice) -> anyhow::Result<()> {
        ensure!(!self.busy(), "Stop the program first.");
        let file = self.save(folder)?;
        install(folder)?;
        let error = folder.join("programs").join("error.txt");
        {
            let output = locked(&self.output);
            let skip = output.len().saturating_sub(MOST_SENT);
            let printed: Vec<&str> = output.iter().skip(skip).map(String::as_str).collect();
            std::fs::write(&error, printed.join("\n"))?;
        }
        let task = match self.task.trim() {
            "" => "Fix this program.",
            task => task,
        };
        let robot = options.robot.display().to_string();
        let scene = options.scene.display().to_string();
        let (program, error) = (file.display().to_string(), error.display().to_string());
        let mut args = vec![
            "-m",
            "robosim_ai",
            task,
            "--robot",
            robot.as_str(),
            "--scene",
            scene.as_str(),
            "--fix",
            program.as_str(),
            "--error",
            error.as_str(),
            "-o",
            program.as_str(),
        ];
        let choice = ai.args();
        args.extend(choice.iter().map(String::as_str));
        let child = self.start(folder, &args, None)?;
        self.job = Some(Job {
            child,
            writes: Some(file),
            link: None,
            pilot: false,
        });
        (self.failed, self.error_line) = (false, None);
        let name = ai.label();
        self.say(format!(
            "{name} fixes the program. That takes a minute or so."
        ));
        Ok(())
    }

    /// Has the AI write a program for the task.
    fn write(&mut self, folder: &Path, options: &Options, ai: &Choice) -> anyhow::Result<()> {
        install(folder)?;
        self.keep_unsaved(folder);
        std::fs::create_dir_all(folder.join("programs"))?;
        let name = format!("programs/{}", file_name(&self.task));
        let file = folder.join(&name);
        let robot = options.robot.display().to_string();
        let scene = options.scene.display().to_string();
        let output = file.display().to_string();
        let mut args = vec![
            "-m",
            "robosim_ai",
            self.task.trim(),
            "--robot",
            robot.as_str(),
            "--scene",
            scene.as_str(),
            "-o",
            output.as_str(),
        ];
        let choice = ai.args();
        args.extend(choice.iter().map(String::as_str));
        let child = self.start(folder, &args, None)?;
        self.file = name;
        self.job = Some(Job {
            child,
            writes: Some(file),
            link: None,
            pilot: false,
        });
        (self.failed, self.error_line) = (false, None);
        let name = ai.label();
        self.say(format!(
            "{name} writes the program. That takes a minute or so."
        ));
        Ok(())
    }

    /// Has the AI drive the robot in the view for the task, live, as a
    /// program does.
    fn pilot(
        &mut self,
        folder: &Path,
        session: &mut Session,
        options: &Options,
        ai: &Choice,
    ) -> anyhow::Result<()> {
        let task = self.task.trim().to_owned();
        ensure!(!task.is_empty(), "Say what the robot is to do, above.");
        // Its speed limits come from the robot file.
        let robot = options.robot.display().to_string();
        let scene = options.scene.display().to_string();
        let mut args = vec!["-m", "robosim_ai", "--pilot", task.as_str()];
        args.extend(["--robot", robot.as_str(), "--scene", scene.as_str()]);
        let choice = ai.args();
        args.extend(choice.iter().map(String::as_str));
        self.launch(folder, session, options, &args, true)?;
        let name = ai.label();
        self.say(format!("{name} drives the robot. Stop ends it at once."));
        Ok(())
    }

    /// Saves the program and runs it, with the robot in the view.
    fn run(
        &mut self,
        folder: &Path,
        session: &mut Session,
        options: &Options,
    ) -> anyhow::Result<()> {
        ensure!(!session.is_real(), REAL);
        let file = self.save(folder)?;
        let path = file.display().to_string();
        self.launch(folder, session, options, &[path.as_str()], false)?;
        self.say(format!("Runs {}", self.file));
        Ok(())
    }

    /// Starts Python with `args` as a program that drives the robot in the
    /// view.
    fn launch(
        &mut self,
        folder: &Path,
        session: &mut Session,
        options: &Options,
        args: &[&str],
        pilot: bool,
    ) -> anyhow::Result<()> {
        ensure!(!session.is_real(), REAL);
        install(folder)?;
        let guest = Guest::new(session.cfg.clone(), options.scene()?)?;
        let link = Link::new(guest)?;
        let child = self.start(folder, args, Some(link.port()?))?;
        session.paused = false;
        session.from_program = Default::default();
        self.job = Some(Job {
            child,
            writes: None,
            link: Some(link),
            pilot,
        });
        (self.failed, self.error_line) = (false, None);
        Ok(())
    }

    fn stop(&mut self, session: &mut Session) {
        if let Some(mut job) = self.job.take() {
            let _ = job.child.kill();
            let _ = job.child.wait();
            if job.link.is_some() {
                session.stop();
            }
            self.say("Stopped.");
        }
    }

    /// Shows the file browser that opens a program, or the one that saves
    /// it, in the program's folder or in programs. Hides it if it shows.
    fn browse(&mut self, now: &Now, saving: bool) {
        if self.browser.take().is_some_and(|(_, s)| s == saving) {
            return;
        }
        let file = now.data.join(self.file.trim());
        let named = !self.file.trim().is_empty();
        let programs = now.data.join("programs");
        let here = file.parent().filter(|f| named && f.is_dir());
        let folder = here.map(Path::to_owned);
        let folder = folder.or_else(|| programs.is_dir().then_some(programs));
        let folder = folder.unwrap_or_else(|| now.data.clone());
        let title = if saving {
            "Save the program as"
        } else {
            "Open a Python program"
        };
        let mut browser = Browser::new(title, &["py"], folder, &now.data);
        if saving {
            let name = file.file_name().filter(|_| named);
            let name = name.map_or("program.py".into(), |n| n.to_string_lossy());
            browser = browser.saving(&name);
        } else if file.is_file() {
            browser.select(&file);
        }
        self.browser = Some((browser, saving));
    }

    /// Opens the program in `file`, and keeps changes to the one shown that
    /// are not saved.
    pub fn open_file(&mut self, file: &Path, folder: &Path) {
        self.file = shown_path(file, folder);
        if let Err(e) = self.open(folder) {
            self.say(format!("{e:#}"));
        }
    }

    fn open(&mut self, folder: &Path) -> anyhow::Result<()> {
        let file = folder.join(self.file.trim());
        match std::fs::read_to_string(&file) {
            Ok(code) => {
                self.keep_unsaved(folder);
                self.shows(code);
            }
            Err(e) => bail!("cannot open {}: {e}", file.display()),
        }
        Ok(())
    }

    /// Shows `code` as the program, as it is in its file.
    fn shows(&mut self, code: String) {
        self.saved.clone_from(&code);
        self.code = code;
    }

    /// Keeps changes to the program shown that are not saved, before another
    /// program takes its place.
    fn keep_unsaved(&mut self, folder: &Path) {
        if self.code == self.saved || self.code.trim().is_empty() {
            return;
        }
        let file = folder.join("programs").join("unsaved.py");
        let kept = std::fs::create_dir_all(folder.join("programs"))
            .and_then(|()| std::fs::write(&file, &self.code));
        match kept {
            Ok(()) => self.say(format!(
                "Your changes that were not saved are kept in {}.",
                file.display()
            )),
            Err(e) => self.say(format!("Your changes could not be kept: {e}")),
        }
        self.saved.clone_from(&self.code);
    }

    /// Saves the program, and returns its file.
    fn save(&mut self, folder: &Path) -> anyhow::Result<PathBuf> {
        if self.file.trim().is_empty() {
            self.file = "programs/program.py".to_owned();
        }
        let file = folder.join(self.file.trim());
        if let Some(parent) = file.parent() {
            std::fs::create_dir_all(parent)?;
        }
        if let Err(e) = std::fs::write(&file, &self.code) {
            bail!("cannot save {}: {e}", file.display());
        }
        self.saved.clone_from(&self.code);
        self.say(format!("Saved {}", file.display()));
        Ok(file)
    }

    /// Starts Python, and keeps what it prints.
    fn start(&self, folder: &Path, args: &[&str], app: Option<u16>) -> anyhow::Result<Child> {
        let mut child = match python(folder, args, app) {
            Ok(child) => child,
            Err(e) => bail!("Python did not start ({e}). Install it from python.org."),
        };
        if let Some(out) = child.stdout.take() {
            keep(out, Arc::clone(&self.output));
        }
        if let Some(err) = child.stderr.take() {
            keep(err, Arc::clone(&self.output));
        }
        Ok(child)
    }
}

/// The running program's connection to the app.
struct Link {
    listener: TcpListener,
    stream: Option<TcpStream>,
    /// Lines from the program, not answered yet.
    lines: Arc<Mutex<VecDeque<String>>>,
    guest: Guest,
    /// The simulated time at which to answer the program's step.
    until: Option<f64>,
    /// The program closed its connection.
    closed: Arc<AtomicBool>,
}

impl Link {
    fn new(guest: Guest) -> std::io::Result<Self> {
        Self::at(guest, 0)
    }

    /// Listens on `port`, or on any free one for 0.
    fn at(guest: Guest, port: u16) -> std::io::Result<Self> {
        let listener = TcpListener::bind(("127.0.0.1", port))?;
        listener.set_nonblocking(true)?;
        Ok(Self {
            listener,
            stream: None,
            lines: Arc::default(),
            guest,
            until: None,
            closed: Arc::default(),
        })
    }

    fn port(&self) -> std::io::Result<u16> {
        Ok(self.listener.local_addr()?.port())
    }

    /// Takes the program's connection, once it comes.
    fn accept(&mut self) {
        let Ok((stream, _)) = self.listener.accept() else {
            return;
        };
        let lines = Arc::clone(&self.lines);
        let closed = Arc::clone(&self.closed);
        if let (Ok(()), Ok(reader)) = (stream.set_nonblocking(false), stream.try_clone()) {
            closed.store(false, Ordering::Relaxed);
            std::thread::spawn(move || {
                for line in BufReader::new(reader).lines().map_while(Result::ok) {
                    locked(&lines).push_back(line);
                }
                closed.store(true, Ordering::Relaxed);
            });
            self.stream = Some(stream);
        }
    }

    /// Draws what the program plotted in the Graphs window.
    fn plot(&mut self, session: &mut Session) {
        let Some((runner, _)) = session.for_program() else {
            return;
        };
        let time = runner.sim.time();
        if let Some(values) = self.guest.take_plots() {
            session.from_program.add_more(time, values);
        }
    }

    /// Answers what the program asked, as far as the simulation has come.
    fn serve(&mut self, session: &mut Session) {
        if self.stream.is_none() {
            self.accept();
        }
        let Some(stream) = &mut self.stream else {
            return;
        };
        let Some((runner, seen)) = session.for_program() else {
            return;
        };
        if let Some(until) = self.until {
            if runner.sim.time() < until {
                return;
            }
            self.until = None;
            let _ = writeln!(stream, "{}", self.guest.reply(runner, seen));
        }
        loop {
            let Some(line) = locked(&self.lines).pop_front() else {
                return;
            };
            match self.guest.answer(runner, seen, &line) {
                Answer::Now(reply) => {
                    let _ = writeln!(stream, "{reply}");
                }
                Answer::After(seconds) => {
                    self.until = Some(runner.sim.time() + seconds);
                    return;
                }
            }
        }
    }
}

/// Where AI chat apps reach the app, through `python/robosim_mcp.py`.
pub const CHAT_PORT: u16 = 47447;
/// The answer to a second chat app, while one is connected.
const CHAT_BUSY: &str = "{\"ok\": false, \"error\": \"Another AI chat uses Robo-Sim now. \
                         Disconnect it in AI settings.\"}";
const CHATS_REAL: &str = "A real robot is connected, so AI chats no longer drive here. Run \
                          robosim_mcp.py --real for it: see docs/chat-apps.md.";

/// AI chat apps, such as Cursor, VS Code and Windsurf, that see and drive the
/// robot in the view, one at a time.
#[derive(Resource, Default)]
pub struct Chats {
    link: Option<Link>,
    /// What went wrong, or what was done.
    pub said: String,
}

impl Chats {
    /// Whether chat apps are welcome.
    pub fn listens(&self) -> bool {
        self.link.is_some()
    }

    /// Whether a chat app is connected now.
    pub fn connected(&self) -> bool {
        self.link.as_ref().is_some_and(|link| link.stream.is_some())
    }

    /// Welcomes chat apps on [`CHAT_PORT`].
    pub fn listen(
        &mut self,
        session: &Session,
        options: &Options,
        folder: &Path,
    ) -> anyhow::Result<()> {
        ensure!(!session.is_real(), CHATS_REAL);
        install(folder)?;
        let guest = Guest::new(session.cfg.clone(), options.scene()?)?;
        let Ok(link) = Link::at(guest, CHAT_PORT) else {
            bail!("Port {CHAT_PORT} is in use: is Robo-Sim open twice?");
        };
        self.link = Some(link);
        self.said.clear();
        Ok(())
    }

    /// Turns chat apps away.
    pub fn close(&mut self, session: &mut Session) {
        if self.connected() {
            session.stop();
        }
        self.link = None;
    }

    /// Ends the chat app's connection. It connects again when it next uses a
    /// tool.
    pub fn disconnect(&mut self) {
        let stream = self.link.as_ref().and_then(|link| link.stream.as_ref());
        if let Some(stream) = stream {
            let _ = stream.shutdown(Shutdown::Both);
        }
    }
}

/// Answers the AI chat app, while no program drives the robot.
pub fn serve_chats(
    mut chats: ResMut<Chats>,
    programs: Res<Programs>,
    mut session: ResMut<Session>,
    options: Res<Options>,
) {
    let chats = &mut *chats;
    if chats.link.is_some() && session.is_real() {
        chats.close(&mut session);
        chats.said = CHATS_REAL.to_owned();
        return;
    }
    let Some(link) = &mut chats.link else {
        return;
    };
    // A chat app that left: the robot stops, and the next one is welcome.
    if link.stream.is_some() && link.closed.load(Ordering::Relaxed) {
        link.stream = None;
        link.until = None;
        locked(&link.lines).clear();
        session.stop();
    }
    if link.stream.is_none() {
        link.accept();
        if link.stream.is_none() {
            return;
        }
        // Each chat starts afresh, with the robot and scene shown now.
        let cfg = session.cfg.clone();
        match options.scene().and_then(|scene| Guest::new(cfg, scene)) {
            Ok(guest) => link.guest = guest,
            Err(e) => chats.said = format!("{e:#}"),
        }
        session.paused = false;
    }
    while let Ok((mut other, _)) = link.listener.accept() {
        let _ = other.set_nonblocking(false);
        let _ = writeln!(other, "{CHAT_BUSY}");
    }
    let program = programs.job.as_ref().is_some_and(|job| job.link.is_some());
    if !program {
        link.serve(&mut session);
        link.plot(&mut session);
    }
}

/// Answers the running program, and notices when Python is done.
pub fn serve(mut programs: ResMut<Programs>, mut session: ResMut<Session>) {
    let programs = &mut *programs;
    let Some(job) = &mut programs.job else {
        return;
    };
    if let Some(link) = &mut job.link {
        link.serve(&mut session);
        link.plot(&mut session);
    }
    let Ok(Some(status)) = job.child.try_wait() else {
        return;
    };
    let (writes, pilot) = (job.writes.take(), job.pilot);
    // A program that ended, also with an error, leaves the robot standing.
    if job.link.is_some() {
        session.stop();
    }
    programs.job = None;
    let said = match writes {
        Some(file) if status.success() => match std::fs::read_to_string(&file) {
            Ok(code) => {
                programs.shows(code);
                "The program is written. Read it, then choose Run."
            }
            Err(_) => "The AI wrote no program.",
        },
        Some(_) => "No program was written: see why above.",
        None if pilot && status.success() => "The AI has stopped driving.",
        None if pilot => "The AI stopped driving with an error: see above.",
        None if status.success() => "The program has ended.",
        None => {
            let file = Path::new(&programs.file).file_name().unwrap_or_default();
            let name = file.to_string_lossy();
            programs.error_line = code::error_line(locked(&programs.output).iter(), &name);
            programs.failed = true;
            "The program ended with an error: see above. The AI can fix it: see below the program."
        }
    };
    say(&programs.output, said.to_owned());
}

pub fn window(
    mut contexts: EguiContexts,
    mut programs: ResMut<Programs>,
    mut session: ResMut<Session>,
    mut show: ResMut<Show>,
    options: Res<Options>,
    mut files: ResMut<Files>,
) -> Result {
    if !show.program {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let mut open = true;
    let mut todo = None;
    let now = Now {
        real: session.is_real(),
        arm: session.is_arm(),
        recorded: session.recording.as_ref().map(Vec::len),
        robot: session.cfg.name.clone(),
        scene: session.scene_name.clone(),
        ai: files.1.ai.clone(),
        data: files.0.folder().to_owned(),
        recent: files.1.recent_folders.clone(),
    };
    egui::Window::new("Program")
        .open(&mut open)
        .default_pos([PANEL_WIDTH + 80.0, MENU_HEIGHT + 40.0])
        .default_width(540.0)
        .show(ctx, |ui| {
            todo = programs.ui(ui, &now);
        });
    show.program = open;
    match todo {
        Some(Todo::AiSettings) => show.ai = true,
        Some(todo) => {
            let chosen = match &todo {
                Todo::Open(file) | Todo::SaveAs(file) => file.parent().map(Path::to_owned),
                _ => None,
            };
            let folder = files.0.folder();
            programs.act(todo, folder, &mut session, &options, &files.1.ai);
            if let Some(chosen) = chosen {
                browse::remember(&mut files.1.recent_folders, chosen);
                files.0.save_settings(&files.1);
            }
        }
        None => {}
    }
    Ok(())
}

/// A program that gives the robot these goals, one after the other. Goals at
/// a place of the scene go there by its name.
fn recorded(goals: &[Goal], session: &Session, options: &Options) -> String {
    let robot = crate::library::id(&options.robot);
    let scene = crate::library::id(&options.scene);
    let mut code = format!(
        "\"\"\"Recorded in Robo-Sim: the same program in the simulation and on the real\n\
         robot. Run it from the Program window, or beside robosim.py:\n\n    \
         python recorded.py\n    python recorded.py --real ADDRESS --scene {scene}\n\
         \"\"\"\n\nimport robosim\n\n\ndef task(sim):\n    robot = sim.robot\n"
    );
    for goal in goals {
        code += &format!("    {}\n", line(goal, session));
        code += "    if not sim.run_until_done():\n        return False\n";
    }
    code += &format!(
        "    return True\n\n\nif __name__ == \"__main__\":\n    \
         ok = robosim.main(task, robot={robot:?}, scene={scene:?})\n    \
         raise SystemExit(0 if ok else 1)\n"
    );
    code
}

/// One goal as a line of Python.
fn line(goal: &Goal, session: &Session) -> String {
    let arm = session.is_arm();
    let near = |a: f64, b: f32| (a - f64::from(b)).abs() < 0.01;
    let at_place = |at: [f64; 3], heading: Option<f64>| {
        let same = |p: &&Place| {
            let here = (at.iter().zip(p.at)).all(|(a, b)| near(*a, b));
            let way = match (heading, p.heading) {
                (Some(a), Some(b)) => near(a, b),
                (None, None) => true,
                // An arm's tool points down at any place.
                _ => arm,
            };
            here && way
        };
        session.places.iter().find(same)
    };
    let place = match *goal {
        Goal::At(at) => at_place(at, None),
        Goal::Facing { at, heading } => at_place(at, Some(heading)),
        _ => None,
    };
    if let Some(place) = place {
        return format!("robot.go_to({:?})", place.name);
    }
    let [x, y, z] = goal.point().unwrap_or_default().map(number);
    match *goal {
        Goal::Hand(Hand::Close) => "robot.grip()".to_owned(),
        Goal::Hand(Hand::Open) => "robot.grip(close=False)".to_owned(),
        Goal::Line { .. } => format!("robot.move_tool({x}, {y}, {z}, straight=True)"),
        _ if arm => format!("robot.move_tool({x}, {y}, {z})"),
        Goal::Facing { heading, .. } => {
            let way = number(heading.to_radians());
            format!("robot.navigate_to({x}, {y}, {z}, heading={way})")
        }
        Goal::At(_) => format!("robot.navigate_to({x}, {y}, {z})"),
    }
}

/// A number as short as Python takes it: 1.5, not 1.500000.
fn number(v: f64) -> String {
    let text = format!("{v:.3}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    match text {
        "-0" => "0".to_owned(),
        _ => text.to_owned(),
    }
}

/// What the AI does when it writes, and what it needs.
fn ai_text(ai: &Choice) -> String {
    let setup = ai.setup();
    format!(
        "An AI writes the program from what you tell it: {setup}. Read the program before \
         it drives a real robot."
    )
}

fn fix_text(ai: &Choice) -> String {
    let setup = ai.setup();
    format!(
        "Sends the program and its error to the AI, which writes it again with the mistake \
         fixed: {setup}. Read the changes before it drives a real robot."
    )
}

/// Puts the Python modules where programs find them, in the data folder.
pub(crate) fn install(folder: &Path) -> std::io::Result<()> {
    let modules = folder.join("programs").join("modules");
    std::fs::create_dir_all(&modules)?;
    let files = [
        ("robosim.py", ROBOSIM),
        ("robosim_ai.py", ROBOSIM_AI),
        ("robosim_voice.py", ROBOSIM_VOICE),
        ("robosim_mcp.py", ROBOSIM_MCP),
    ];
    for (name, text) in files {
        let file = modules.join(name);
        if std::fs::read_to_string(&file).ok().as_deref() != Some(text) {
            std::fs::write(file, text)?;
        }
    }
    Ok(())
}

/// The whole path of the Python that works here, or its plain name if none
/// answers.
pub(crate) fn python_path() -> String {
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
                return path;
            }
        }
    }
    PYTHONS[0].to_owned()
}

/// Starts Python with `args`, in `folder`, where it finds `robosim`. With
/// `app`, the program talks to the app on that port.
pub(crate) fn python(folder: &Path, args: &[&str], app: Option<u16>) -> std::io::Result<Child> {
    let mut last = None;
    for name in PYTHONS {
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
        if args.get(1) == Some(&"robosim_ai") && !args.contains(&"--providers") {
            crate::ai::give_keys(&mut command, folder);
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

/// Keeps what comes out of `stream` in `output`, line by line.
fn keep(stream: impl Read + Send + 'static, output: Arc<Mutex<VecDeque<String>>>) {
    std::thread::spawn(move || {
        for line in BufReader::new(stream).lines().map_while(Result::ok) {
            say(&output, line);
        }
    });
}

fn say(output: &Mutex<VecDeque<String>>, line: String) {
    let mut output = locked(output);
    output.push_back(line);
    while output.len() > MOST_LINES {
        output.pop_front();
    }
}

fn locked<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// A file name from the task's first words, such as find_the_crate.py.
/// How the File field shows a file: in the data folder `data`, from there.
fn shown_path(file: &Path, data: &Path) -> String {
    let inside = file.strip_prefix(data).unwrap_or(file);
    inside.display().to_string()
}

fn file_name(task: &str) -> String {
    let name: String = (task.to_lowercase().chars())
        .map(|c| if c.is_ascii_alphanumeric() { c } else { ' ' })
        .collect();
    let words: Vec<&str> = name.split_whitespace().take(4).collect();
    match words.join("_") {
        n if n.is_empty() => "program.py".to_owned(),
        n => format!("{n}.py"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn numbers_are_short() {
        assert_eq!(number(1.5), "1.5");
        assert_eq!(number(10.0), "10");
        assert_eq!(number(-0.0001), "0");
        assert_eq!(number(0.1234), "0.123");
    }

    #[test]
    fn files_in_the_data_folder_show_from_there() {
        let data = PathBuf::from("data");
        let inside = data.join("programs").join("go.py");
        let want = Path::new("programs").join("go.py");
        assert_eq!(shown_path(&inside, &data), want.display().to_string());
        let outside = PathBuf::from("elsewhere").join("go.py");
        assert_eq!(shown_path(&outside, &data), outside.display().to_string());
    }

    #[test]
    fn file_names_come_from_the_task() {
        assert_eq!(
            file_name("Find the red crate, then stop"),
            "find_the_red_crate.py"
        );
        assert_eq!(file_name("!!"), "program.py");
    }
}
