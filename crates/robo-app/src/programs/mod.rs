//! Python programs that drive the robot in the view, and writing one with an
//! AI from a task in plain language. A program talks to the app as it would
//! to `robo-serve`, through `python/robosim.py`, which the app carries.

mod link;
mod python;

pub use link::{CHAT_PORT, Chats, serve_chats};
pub(crate) use link::{add_body_pose, add_pose, stopped};
pub(crate) use python::{computer_python, install, python, python_path};

use self::link::{Link, new_guest};
use self::python::{keep, say};
use crate::ai::{Ai, Choice, RealLeave};
use crate::browse::{self, Browser};
use crate::code;
use crate::files::{locked, write_atomic};
use crate::first_move::FirstMove;
use crate::panel::Files;
use crate::pyenv::NO_PYTHON;
use crate::session::Session;
use crate::terminal::{self, Terminal};
use crate::text_menu;
use crate::theme::red;
use crate::{Options, Show};
use anyhow::{bail, ensure};
use bevy::prelude::*;
use bevy_egui::egui;
use egui::RichText;
use robo_msgs::{RobotKind, Twist};
use robo_sim::scene::Place;
use robo_sim::suite::{Goal, Hand, Posture};
use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::process::Child;
use std::sync::{Arc, Mutex};
use std::time::Instant;

/// Programs to start from.
const EXAMPLES: [Example; 7] = [
    Example {
        file: "wander.py",
        title: "Wander around",
        about: "Drives, and turns away from obstacles with its laser.",
        suits: Suits::Moving,
        text: include_str!("../../../../examples/wander.py"),
    },
    Example {
        file: "patrol.py",
        title: "Patrol the places",
        about: "Goes to the scene's places one after the other, a few rounds, and says where \
                it is.",
        suits: Suits::Any,
        text: include_str!("../../../../examples/patrol.py"),
    },
    Example {
        file: "fetch.py",
        title: "Find a crate",
        about: "Looks around for a crate, and at the scene's places, and stops in front of it.",
        suits: Suits::Moving,
        text: include_str!("../../../../examples/fetch.py"),
    },
    Example {
        file: "follow.py",
        title: "Follow a person",
        about: "Follows the nearest person and keeps a distance. Stops when it has lost them.",
        suits: Suits::Moving,
        text: include_str!("../../../../examples/follow.py"),
    },
    Example {
        file: "map_room.py",
        title: "Map a room",
        about: "Drives around for a while, so that its laser draws the map, then goes back \
                to the start.",
        suits: Suits::Moving,
        text: include_str!("../../../../examples/map_room.py"),
    },
    Example {
        file: "voice.py",
        title: "Do what it hears",
        about: "Listens, and goes to the place or finds the thing that it heard. \"Stop\" \
                ends it.",
        suits: Suits::Any,
        text: include_str!("../../../../examples/voice.py"),
    },
    Example {
        file: "pick_place.py",
        title: "Pick and place",
        about: "An arm picks up the red cube and puts it down in another spot on the table.",
        suits: Suits::Arm,
        text: include_str!("../../../../examples/pick_place.py"),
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

/// How many lines of what Python printed go to the AI, to fix a program.
const MOST_SENT: usize = 40;
/// Why no program is written yet.
const NO_TASK_YET: &str = "Say in the box what the robot is to do, and wait for what runs now.";
/// Why no program is made of a recording yet.
const NOTHING_RECORDED: &str = "Drive or move the robot first: nothing is recorded yet.";
/// The text boxes with a right-click menu.
const CODE_BOX: &str = "program code";

const ABOUT: &str = "A Python program drives the robot here, as it would drive the real \
                     one. It needs Python: this computer's, or Robo-Sim's own (Program > \
                     Python setup…).";
const RUN: &str = "Saves the program and runs it here. To run it on the real robot, run \
                   `python program.py --real` beside robosim.py.";
const REAL: &str = "Real robots are connected: tick \"Let the AI drive the real robot\" above \
                    first.";
const LISTENS: &str = "The AI drives the chosen robot, which only listens: choose Let it drive \
                       for it in the Real robot window first.";
const TAKEN_BACK: &str = "The AI may no longer drive the real robots, so it stopped, and so did \
                          they.";
/// What Run does while real robots are connected.
const REAL_RUN: &str = "Run drives the real robots: each robot that the program names, once it \
                        may drive. Keep the emergency stop at hand.";
/// Why a program that ran was stopped.
const AGAIN: &str = "The simulation started again, so the program was stopped.";
const REAL_NOW: &str = "A real robot was connected, so the program was stopped.";
const CHANGED: &str = "The real robots changed, so the program was stopped, and so were they.";
const BY_HAND: &str = "A robot that the program moved was stopped or taken over, so the program \
                       was stopped, and so were the robots.";
const AI_BY_HAND: &str = "A robot that the AI moved was stopped or taken over, so the AI stopped, \
                          and so did the robots. The AI may no longer drive the real robots: \
                          tick the switch again to let it.";
const LEFT: &str = "The program closed its connection to the app, so the robots stopped.";
const CHECK_SETUP: &str = "Says what this computer has for programs: Python, the AI, and \
                           listening and speaking, below under What Python printed. Nothing is \
                           installed.";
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
const PILOT: &str = "The AI drives the robot itself, live, in the view: it looks at what \
                     the robot senses and sends it commands until the task is done. Stop ends \
                     it at once. It asks the AI many times, so it costs more than a program.";
const AI_SETTINGS: &str = "Which AI writes, fixes and drives: a service, or a model on this \
                           computer";
const FILE: &str = "The program's file. A path that is not whole starts in the data folder.";
const OPEN: &str = "Choose a Python program to open. Changes to the one shown that are not \
                    saved are kept in programs, in a file named unsaved and the time.";
const SAVE: &str = "Saves the program in the file named on the left";
const SAVE_AS: &str = "Choose a folder and a name to save the program under";
const UNDO: &str = "Brings back the program as it was before the AI wrote or fixed it. \
                    It is offered until you change the program.";
const CLEAR: &str = "Clears what the program printed. The program and its error mark stay.";
/// Where a program without a file is kept every few minutes, in programs.
const AUTOSAVE: &str = "autosave.py";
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
    /// The lines of a mission that are events for the AI missions window.
    events: Arc<Mutex<VecDeque<String>>>,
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
    /// The program before the AI wrote or fixed it, while the AI's program
    /// shows unchanged.
    undo: Option<Undo>,
    /// The program in colour, as last laid out: for a dark look or not, with
    /// the error in this line. It is laid out again only when one changes.
    coloured: Option<Coloured>,
    /// Why the app stopped the AI mission that drove real robots, until the
    /// AI missions window took it: true when somebody stopped a robot that
    /// it moved, or took it over, false when the AI's leave was taken back.
    mission_ended: Option<bool>,
    /// The program as it was last saved by itself, every few minutes.
    autosaved: String,
    /// What Python prints is to be scrolled into sight, as after Check
    /// setup, whose answer shows there.
    to_printed: bool,
}

/// See `Programs::coloured`.
type Coloured = (bool, Option<usize>, egui::text::LayoutJob);

/// The program before the AI wrote or fixed it, to go back to.
struct Undo {
    code: String,
    saved: String,
    file: String,
    /// What the AI wrote, which the program shown must still be.
    after: String,
}

struct Job {
    child: Child,
    /// The file that the AI writes, and the program before it. None for a
    /// program that runs.
    writes: Option<(PathBuf, Undo)>,
    link: Option<Link>,
    /// The AI drives, live.
    pilot: bool,
    /// An AI mission, or a test of one, from the AI missions window.
    mission: bool,
}

/// What the window shows of the session.
struct Now {
    real: bool,
    /// The user lets the AI drive the real robots connected now.
    leave: bool,
    /// The chosen robot, which the AI drives, may move: always so in the
    /// simulation.
    chosen_drives: bool,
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
    /// Brings back the program from before the AI's.
    Undo,
    Pilot,
    AiSettings,
    /// Runs this command in the Terminal.
    Terminal(String),
}

impl Programs {
    /// Whether a program runs, so that the simulation must not rest.
    pub fn runs(&self) -> bool {
        self.job.as_ref().is_some_and(|j| j.link.is_some())
    }

    /// How the running program drives the `robot`th robot by hand now, real
    /// or simulated: the speed that it sends, as the robot was limited to.
    /// None when no program drives it so, such as once it went to a goal, or
    /// somebody stopped the robot. For the AI chat app, see [`Chats::driven`].
    pub fn driven_by_program(&self, robot: usize) -> Option<Twist> {
        self.job.as_ref()?.link.as_ref()?.driven(robot)
    }

    /// The last goal that the running program sent the `robot`th robot, real
    /// or simulated, as long as it is connected: see [`Chats::goal`], which
    /// tells the same of the AI chat app.
    pub fn goal_by_program(&self, robot: usize) -> Option<(u32, [f64; 3], [f64; 4])> {
        self.job.as_ref()?.link.as_ref()?.goal(robot)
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

    /// The program's file and its task, as a project keeps them. A program
    /// with changes is saved first, one without a file in programs, named
    /// after the project. The file is empty when there is no program.
    pub fn for_project(&mut self, folder: &Path, name: &str) -> anyhow::Result<(String, String)> {
        let changed = self.code != self.saved || self.file.trim().is_empty();
        if changed && !self.code.trim().is_empty() {
            if self.file.trim().is_empty() {
                let mut file = format!("programs/{name}.py");
                for n in 2.. {
                    if !folder.join(&file).exists() {
                        break;
                    }
                    file = format!("programs/{name} {n}.py");
                }
                self.file = file;
            }
            self.save(folder)?;
        }
        Ok((self.file.trim().to_owned(), self.task.clone()))
    }

    /// Shows the program and the task that a project keeps. A project
    /// without a program shows none; changes to the one shown that are not
    /// saved are kept.
    pub fn open_project(&mut self, file: &str, task: &str, folder: &Path) {
        self.task = task.to_owned();
        if file.trim().is_empty() {
            self.keep_unsaved(folder);
            self.shows(String::new());
            self.file.clear();
            (self.failed, self.error_line, self.undo) = (false, None, None);
        } else {
            self.open_file(&folder.join(file), folder);
        }
    }

    /// Whether the program shown has changes that are not saved.
    pub fn unsaved(&self) -> bool {
        self.code != self.saved && !self.code.trim().is_empty()
    }

    /// Keeps the program shown, if it has changes that are not saved, in
    /// programs, in a file named unsaved and the time, as when another
    /// program takes its place: for quitting without saving.
    pub fn keep_before_quit(&mut self, folder: &Path) {
        self.keep_unsaved(folder);
    }

    /// The program shown and what Python printed, for the AI to read.
    pub fn shown(&self) -> (&str, Vec<String>) {
        (&self.code, locked(&self.output).iter().cloned().collect())
    }

    /// The window. `leave`: whether the AI may drive the real robots of
    /// `session`.
    fn ui(
        &mut self,
        ui: &mut egui::Ui,
        now: &Now,
        leave: &mut RealLeave,
        session: &Session,
    ) -> Option<Todo> {
        let mut todo = None;
        let busy = self.job.is_some();
        let (real, recorded) = (now.real, now.recorded);
        ui.horizontal(|ui| {
            ui.weak(ABOUT);
            let check = ui.small_button("Check setup").on_hover_text(CHECK_SETUP);
            if check.clicked() {
                todo = Some(Todo::Check);
                self.to_printed = true;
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
        let task = ui.add(task);
        text_menu::menu(&task, true);
        // Taken back while the AI drives: it stops.
        let piloting = self.job.as_ref().is_some_and(|j| j.pilot);
        if leave.ui(ui, session) && piloting {
            todo = Some(Todo::Stop);
        }
        ui.horizontal(|ui| {
            let can = !busy && !self.task.trim().is_empty();
            let write = ui.add_enabled(can, egui::Button::new("Write the program"));
            let write = write.on_disabled_hover_text(NO_TASK_YET);
            if write.on_hover_text(&ai).clicked() {
                todo = Some(Todo::Write);
            }
            let hover = match (real, now.leave, now.chosen_drives) {
                (true, false, _) => REAL,
                (true, true, false) => LISTENS,
                _ => PILOT,
            };
            let may = !real || (now.leave && now.chosen_drives);
            let drive = ui.add_enabled(can && may, egui::Button::new("Let the AI drive"));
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
                    let make = ui.add_enabled(steps > 0, make);
                    let make = make.on_disabled_hover_text(NOTHING_RECORDED);
                    if make.clicked() {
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
            text_menu::menu(&ui.add(field).on_hover_text(FILE), true);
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
        let mut coloured = self.coloured.take();
        let mut layouter = |ui: &egui::Ui, text: &dyn egui::TextBuffer, wrap: f32| {
            let text = text.as_str();
            let kept = |c: &Coloured| (c.0, c.1) == (dark, error_line) && c.2.text == text;
            if !coloured.as_ref().is_some_and(kept) {
                coloured = Some((dark, error_line, code::layout(text, dark, error_line)));
            }
            let mut job = coloured.as_ref().map(|c| c.2.clone()).unwrap_or_default();
            job.wrap.max_width = wrap;
            ui.fonts_mut(|f| f.layout_job(job))
        };
        let id = egui::Id::new(CODE_BOX);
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
        if !writing && ui.memory(|m| m.has_focus(id)) {
            editor_keys(ui, id, &mut self.code);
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
                text_menu::menu(&output.response, !writing);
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
        self.coloured = coloured;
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
        // Undo is offered until the AI's program is changed.
        if self.undo.as_ref().is_some_and(|u| u.after != self.code) {
            self.undo = None;
        }
        let undo = self.undo.is_some();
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
                let can = !self.code.trim().is_empty();
                let run = ui.add_enabled(can, egui::Button::new("Run"));
                let run = run.on_disabled_hover_text("Write or open a program first.");
                let hover = if real { REAL_RUN } else { RUN };
                if run.on_hover_text(hover).clicked() {
                    todo = Some(Todo::Run);
                }
                if self.failed {
                    let fix = ui.button("Ask the AI to fix it");
                    if fix.on_hover_text(fix_text(&now.ai)).clicked() {
                        todo = Some(Todo::Fix);
                    }
                }
                if undo {
                    let back = ui.button("Undo the AI's change");
                    if back.on_hover_text(UNDO).clicked() {
                        todo = Some(Todo::Undo);
                    }
                }
                if real {
                    ui.weak(REAL_RUN);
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
                        let Some(command) = terminal::runnable(line) else {
                            ui.monospace(line);
                            continue;
                        };
                        ui.horizontal_wrapped(|ui| {
                            ui.monospace(line);
                            if terminal::run_button(ui, command) {
                                todo = Some(Todo::Terminal(command.to_owned()));
                            }
                        });
                    }
                });
            if std::mem::take(&mut self.to_printed) {
                ui.scroll_to_cursor(Some(egui::Align::BOTTOM));
            }
        }
        todo
    }

    /// Does what was chosen. `leave`: whether the AI may drive the real
    /// robots connected now.
    fn act(
        &mut self,
        todo: Todo,
        folder: &Path,
        session: &mut Session,
        options: &Options,
        ai: &Choice,
        leave: bool,
    ) {
        let done = match todo {
            Todo::Write => self.write(folder, options, ai),
            Todo::Run => self.run(folder, session, options),
            Todo::Pilot => self.pilot(folder, session, options, ai, leave),
            // The window opens the AI settings, and the Terminal.
            Todo::AiSettings | Todo::Terminal(_) => Ok(()),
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
                let file = format!("programs/{}", example.file);
                self.file = free_name(folder, &file, Some(example.text));
                Ok(())
            }
            Todo::Record => {
                session.recording = Some(Vec::new());
                Ok(())
            }
            Todo::Recorded => {
                let goals = session.recording.take().unwrap_or_default();
                self.keep_unsaved(folder);
                let code = recorded(&goals, session, options);
                self.file = free_name(folder, "programs/recorded.py", Some(&code));
                self.shows(code);
                self.say("The program is made, in place of the one shown. Read it, then Run.");
                Ok(())
            }
            Todo::Forget => {
                session.recording = None;
                Ok(())
            }
            Todo::Check => self.check(folder),
            Todo::Fix => self.fix(folder, options, ai),
            Todo::Undo => self.undo(folder),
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
        let file = format!("programs/{}", file_name(&format!("find {thing}")));
        self.file = free_name(folder, &file, Some(&self.code));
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
        let mut child = self.start(folder, &["-c", CHECK], None, false)?;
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
        let before = self.before();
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
        let child = self.start(folder, &args, None, false)?;
        self.undo = None;
        self.job = Some(Job {
            child,
            writes: Some((file, before)),
            link: None,
            pilot: false,
            mission: false,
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
        // A new name, as the AI writes the file over.
        let name = free_name(folder, &name, None);
        let before = self.before();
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
        let child = self.start(folder, &args, None, false)?;
        self.file = name;
        self.undo = None;
        self.job = Some(Job {
            child,
            writes: Some((file, before)),
            link: None,
            pilot: false,
            mission: false,
        });
        (self.failed, self.error_line) = (false, None);
        let name = ai.label();
        self.say(format!(
            "{name} writes the program. That takes a minute or so."
        ));
        Ok(())
    }

    /// Has the AI drive the robot in the view for the task, live, as a
    /// program does: real robots only with the user's `leave`.
    fn pilot(
        &mut self,
        folder: &Path,
        session: &mut Session,
        options: &Options,
        ai: &Choice,
        leave: bool,
    ) -> anyhow::Result<()> {
        let task = self.task.trim().to_owned();
        ensure!(!task.is_empty(), "Say what the robot is to do, above.");
        ensure!(!session.is_real() || leave, REAL);
        // Its speed limits come from the chosen robot's file.
        let robot = chosen_file(session, options);
        let scene = options.scene.display().to_string();
        let mut args = vec!["-m", "robosim_ai", "--pilot", task.as_str()];
        args.extend(["--robot", robot.as_str(), "--scene", scene.as_str()]);
        let choice = ai.args();
        args.extend(choice.iter().map(String::as_str));
        self.launch(folder, session, options, &args, true, false)?;
        self.undo = None;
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
        let file = self.save(folder)?;
        let path = file.display().to_string();
        self.launch(folder, session, options, &[path.as_str()], false, false)?;
        self.say(format!("Runs {}", self.file));
        Ok(())
    }

    /// Starts Python with `args` as a program that drives the robot in the
    /// view: the AI if `pilot`, or an AI mission.
    fn launch(
        &mut self,
        folder: &Path,
        session: &mut Session,
        options: &Options,
        args: &[&str],
        pilot: bool,
        mission: bool,
    ) -> anyhow::Result<()> {
        // The AI drives real robots only with the user's leave: its callers
        // see to that.
        install(folder)?;
        let guest = new_guest(session, options, folder)?;
        let mut link = Link::new(guest, session)?;
        link.who = who(args, pilot, mission);
        let app = (link.port()?, link.token());
        let child = self.start(folder, args, Some(app), mission)?;
        session.paused = false;
        session.from_program = Default::default();
        self.job = Some(Job {
            child,
            writes: None,
            link: Some(link),
            pilot,
            mission,
        });
        (self.failed, self.error_line) = (false, None);
        Ok(())
    }

    pub fn stop(&mut self, session: &mut Session) {
        self.end(Some(session), "Stopped.");
    }

    /// Stops Python, and says `why`. A program leaves the robot in `session`
    /// standing.
    fn end(&mut self, session: Option<&mut Session>, why: &str) {
        let Some(mut job) = self.job.take() else {
            return;
        };
        let _ = job.child.kill();
        let _ = job.child.wait();
        // The AI wrote nothing: the program shown keeps its file.
        if let Some((_, before)) = job.writes.take() {
            self.file = before.file;
        }
        if let (Some(session), Some(_)) = (session, &job.link) {
            // The simulation goes on, as it did before a mission was held.
            if job.mission {
                session.paused = false;
            }
            session.stop_all();
        }
        self.say(why);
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

    /// The program shown, to go back to once the AI changed it.
    fn before(&self) -> Undo {
        Undo {
            code: self.code.clone(),
            saved: self.saved.clone(),
            file: self.file.clone(),
            after: String::new(),
        }
    }

    /// Brings back the program from before the AI wrote or fixed it, in its
    /// file too when the AI wrote over that.
    fn undo(&mut self, folder: &Path) -> anyhow::Result<()> {
        let Some(before) = self.undo.take() else {
            return Ok(());
        };
        let file = folder.join(before.file.trim());
        let written = std::fs::read_to_string(&file).is_ok_and(|t| t == before.after);
        let over = written && !before.file.trim().is_empty();
        (self.code, self.saved, self.file) = (before.code, before.saved, before.file);
        (self.failed, self.error_line) = (false, None);
        if over {
            if let Err(e) = write_atomic(&file, &self.code) {
                bail!("cannot save {}: {e}", file.display());
            }
            self.saved.clone_from(&self.code);
        }
        self.say("The program is back as it was before the AI changed it.");
        Ok(())
    }

    /// Keeps changes to the program shown that are not saved, before another
    /// program takes its place.
    fn keep_unsaved(&mut self, folder: &Path) {
        if !self.unsaved() {
            return;
        }
        let now = stamp(chrono::Local::now().naive_local());
        let name = format!("unsaved-{now}.py");
        let file = folder.join("programs").join(name);
        let kept = std::fs::create_dir_all(folder.join("programs"))
            .and_then(|()| write_atomic(&file, &self.code));
        match kept {
            Ok(()) => self.say(format!(
                "Your changes that were not saved are kept in {}.",
                file.display()
            )),
            Err(e) => self.say(format!("Your changes could not be kept: {e}")),
        }
        self.saved.clone_from(&self.code);
    }

    /// Saves the program shown, if it changed since it was saved: into its
    /// file, or into programs/autosave.py while it has none. Not while the
    /// AI writes it.
    fn autosave(&mut self, folder: &Path) {
        if !self.unsaved() || self.writes() || self.code == self.autosaved {
            return;
        }
        self.autosaved.clone_from(&self.code);
        if !self.file.trim().is_empty() {
            if let Err(e) = self.save(folder) {
                self.say(format!("Saving by itself failed: {e:#}"));
            }
            return;
        }
        let file = folder.join("programs").join(AUTOSAVE);
        let kept = std::fs::create_dir_all(folder.join("programs"))
            .and_then(|()| write_atomic(&file, &self.code));
        match kept {
            Ok(()) => self.say(format!(
                "The program has no file yet: a copy is kept in {}.",
                file.display()
            )),
            Err(e) => self.say(format!("The program could not be kept by itself: {e}")),
        }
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
        if let Err(e) = write_atomic(&file, &self.code) {
            bail!("cannot save {}: {e}", file.display());
        }
        self.saved.clone_from(&self.code);
        self.say(format!("Saved {}", file.display()));
        Ok(file)
    }

    /// Starts Python, and keeps what it prints: the events of a `mission`
    /// apart.
    fn start(
        &self,
        folder: &Path,
        args: &[&str],
        app: Option<(u16, &str)>,
        mission: bool,
    ) -> anyhow::Result<Child> {
        let mut child = match python(folder, args, app) {
            Ok(child) => child,
            Err(e) => bail!("Python did not start ({e}). {NO_PYTHON}"),
        };
        let (output, events) = (&self.output, &self.events);
        if let Some(out) = child.stdout.take() {
            keep(out, Arc::clone(output), Arc::clone(events), mission);
        }
        if let Some(err) = child.stderr.take() {
            keep(err, Arc::clone(output), Arc::clone(events), mission);
        }
        Ok(child)
    }

    /// Whether Python runs an AI mission, or tests one.
    pub fn on_mission(&self) -> bool {
        self.job.as_ref().is_some_and(|j| j.mission)
    }

    /// Why the app stopped the AI mission on real robots, if it did: see
    /// `Programs::mission_ended`.
    pub fn mission_ended(&self) -> Option<bool> {
        self.mission_ended
    }

    /// Takes why the mission was stopped as told.
    pub fn forget_mission_ended(&mut self) {
        self.mission_ended = None;
    }

    /// Runs `python -m robosim_missions` with `args`: with the robot in the
    /// view if `live`, or on its own, as tests do, with its own simulations.
    pub fn mission(
        &mut self,
        folder: &Path,
        session: &mut Session,
        options: &Options,
        args: &[&str],
        live: bool,
    ) -> anyhow::Result<()> {
        ensure!(!self.busy(), "A program runs already: stop it first.");
        let mut all = vec!["-m", "robosim_missions"];
        all.extend_from_slice(args);
        locked(&self.events).clear();
        self.undo = None;
        if live {
            self.launch(folder, session, options, &all, false, true)?;
        } else {
            install(folder)?;
            let child = self.start(folder, &all, None, true)?;
            self.job = Some(Job {
                child,
                writes: None,
                link: None,
                pilot: false,
                mission: true,
            });
        }
        Ok(())
    }

    /// Holds the mission that runs in the view, or lets it go on. It is held
    /// while the simulation is paused, whoever paused it: the answers to its
    /// requests wait.
    pub fn pause(&self, paused: bool, session: &mut Session) {
        if self.runs() && self.on_mission() {
            session.paused = paused;
        }
    }

    /// Whether the mission that runs in the view is held.
    pub fn paused(&self, session: &Session) -> bool {
        self.runs() && self.on_mission() && session.paused
    }

    /// The events of the mission that came since the last call.
    pub fn take_events(&self) -> Vec<String> {
        locked(&self.events).drain(..).collect()
    }
}

/// Answers the running program, and notices when Python is done. The AI
/// stops driving real robots once it may no longer, and a program that
/// drives real robots stops once somebody stopped one that it moved.
/// Saves the program shown every few minutes, as File > Settings >
/// Recording asks, if it has changes. Costs nothing in between.
pub fn autosave(
    mut programs: ResMut<Programs>,
    files: Res<Files>,
    mut since: Local<Option<Instant>>,
) {
    let minutes = files.1.autosave_minutes;
    if minutes == 0 {
        *since = None;
        return;
    }
    let start = *since.get_or_insert_with(Instant::now);
    if start.elapsed().as_secs() < u64::from(minutes) * 60 {
        return;
    }
    *since = Some(Instant::now());
    // Only a program with changes counts as changed.
    if programs.unsaved() {
        programs.autosave(files.0.folder());
    }
}

pub fn serve(
    mut programs: ResMut<Programs>,
    mut session: ResMut<Session>,
    mut ai: ResMut<Ai>,
    mut first: ResMut<FirstMove>,
) {
    let programs = &mut *programs;
    let Some(job) = &mut programs.job else {
        return;
    };
    // A program drives one simulation, or the real robots connected when it
    // started. When that changed, it has nothing left to drive: a simulation
    // is left as it is, and real robots stop.
    let real = session.is_real();
    let gone = |link: &Link| link.generation != session.generation || link.real != real;
    let drove_real = job.link.as_ref().is_some_and(|link| link.real);
    if job.link.as_ref().is_some_and(gone) {
        let why = match (drove_real, real) {
            (true, _) => CHANGED,
            (false, true) => REAL_NOW,
            (false, false) => AGAIN,
        };
        let session: &mut Session = &mut session;
        programs.end(drove_real.then_some(session), why);
        return;
    }
    // The AI drives, or carries out a mission, with the user's leave.
    let ai_drives = job.pilot || job.mission;
    if ai_drives && drove_real && !ai.leave.given(&session) {
        if job.mission {
            programs.mission_ended = Some(false);
        }
        let session: &mut Session = &mut session;
        programs.end(Some(session), TAKEN_BACK);
        return;
    }
    // STOP wins: once somebody stopped a real robot that the program moved,
    // or took it over, the program ends before it may move one again.
    let link = job.link.as_ref();
    if link.is_some_and(|link| link.stopped_by_hand(&session)) {
        let why = match ai_drives {
            true => AI_BY_HAND,
            false => BY_HAND,
        };
        if ai_drives {
            ai.leave.take_back();
        }
        if job.mission {
            programs.mission_ended = Some(true);
        }
        let session: &mut Session = &mut session;
        programs.end(Some(session), why);
        return;
    }
    if let Some(link) = &mut job.link {
        // A program that closed its connection drives nothing any more.
        if link.left(&session) {
            say(&programs.output, LEFT.to_owned());
        }
        // A mission is held while the simulation is paused.
        let held = job.mission && session.paused;
        link.serve(&mut session, held, &mut first);
        link.plot(&mut session);
    }
    let Ok(Some(status)) = job.child.try_wait() else {
        return;
    };
    let (writes, pilot, mission) = (job.writes.take(), job.pilot, job.mission);
    // A program that ended, also with an error, leaves the robots standing.
    if job.link.is_some() {
        if mission {
            session.paused = false;
        }
        session.stop_all();
    }
    programs.job = None;
    let said = match writes {
        Some((file, mut before)) if status.success() => match std::fs::read_to_string(&file) {
            Ok(code) => {
                before.after.clone_from(&code);
                programs.shows(code);
                programs.undo = Some(before);
                "The program is written. Read it, then choose Run."
            }
            Err(_) => {
                programs.file = before.file;
                "The AI wrote no program."
            }
        },
        // The program shown stays, with its file.
        Some((_, before)) => {
            programs.file = before.file;
            "No program was written: see why above."
        }
        None if pilot && status.success() => "The AI has stopped driving.",
        None if pilot => "The AI stopped driving with an error: see above.",
        None if mission && status.success() => "The mission has ended.",
        None if mission => "The mission ended with an error: see above.",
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

/// What the question before the first move of a real robot calls Python
/// started with `args`: the AI if `pilot`, an AI mission, or the program.
fn who(args: &[&str], pilot: bool, mission: bool) -> String {
    if pilot {
        return "The AI, driving live".to_owned();
    }
    if mission {
        return "An AI mission".to_owned();
    }
    let file = args.first().map(Path::new).and_then(Path::file_name);
    let name = file.map(|f| f.to_string_lossy()).unwrap_or_default();
    format!("The program {name}")
}

/// The file of the chosen robot, which a program, the AI and a mission
/// drive unless they name another one: the first robot's if it is not known.
pub(crate) fn chosen_file(session: &Session, options: &Options) -> String {
    let (first, robots) = (&options.robot, &options.robots);
    let file = match options.scene() {
        Ok(scene) => session.file_of(session.chosen(), first, &scene, robots),
        Err(_) => None,
    };
    let file = file.unwrap_or_else(|| first.clone());
    file.display().to_string()
}

/// The inside of the Program window, which docks.
#[allow(clippy::too_many_arguments)]
pub fn tab(
    InMut(ui): InMut<egui::Ui>,
    mut programs: ResMut<Programs>,
    mut session: ResMut<Session>,
    mut show: ResMut<Show>,
    options: Res<Options>,
    mut files: ResMut<Files>,
    mut terminal: ResMut<Terminal>,
    mut assist: ResMut<Ai>,
) {
    let real = session.is_real();
    let now = Now {
        real,
        leave: assist.leave.given(&session),
        chosen_drives: !real || session.real_robot().is_some_and(|r| r.driving),
        arm: session.is_arm(),
        recorded: session.recording.as_ref().map(Vec::len),
        robot: session.cfg.name.clone(),
        scene: session.scene_name.clone(),
        ai: files.1.ai.clone(),
        data: files.0.folder().to_owned(),
        recent: files.1.recent_folders.clone(),
    };
    // Ai counts as changed only when the switch changed.
    let leave = &mut assist.bypass_change_detection().leave;
    let todo = programs.ui(ui, &now, leave, &session);
    let given = assist.leave.given(&session);
    if given != now.leave {
        assist.set_changed();
    }
    match todo {
        Some(Todo::AiSettings) => show.ai = true,
        Some(Todo::Terminal(command)) => {
            terminal.run(command);
            show.terminal = true;
        }
        Some(todo) => {
            let chosen = match &todo {
                Todo::Open(file) | Todo::SaveAs(file) => file.parent().map(Path::to_owned),
                _ => None,
            };
            let folder = files.0.folder();
            let ai = &files.1.ai;
            programs.act(todo, folder, &mut session, &options, ai, given);
            if let Some(chosen) = chosen {
                browse::remember(&mut files.1.recent_folders, chosen);
                files.0.save_settings(&files.1);
            }
        }
        None => {}
    }
}

/// How a recorded program waits for a robot that it names to reach its
/// goal.
const WAIT_FOR_OTHER: &str = "    while sim.step(0.1) and not robot.reached:\n        pass\n    \
                              if not robot.reached:\n        return False\n";

/// A program that gives the robots these goals, one after the other, each
/// for the robot of that number. Goals at a place of the scene go there by
/// its name.
fn recorded(goals: &[(usize, Goal)], session: &Session, options: &Options) -> String {
    let robot = crate::library::id(&options.robot);
    let scene = crate::library::id(&options.scene);
    let mut code = format!(
        "\"\"\"Recorded in Robo-Sim: the same program in the simulation and on the real\n\
         robot. Run it from the Program window, or beside robosim.py:\n\n    \
         python recorded.py\n    python recorded.py --real ADDRESS --scene {scene}\n\
         \"\"\"\n\nimport robosim\n\n\ndef task(sim):\n    robot = sim.robot\n"
    );
    // With several robots, each goes by its name: a program's `sim.robot` is
    // the robot that is chosen when it starts.
    let several = session.names.len() > 1;
    let mut talks_to = if several { usize::MAX } else { 0 };
    for &(i, goal) in goals {
        // A robot that is no longer in the scene is left out.
        let Some(name) = session.names.get(i) else {
            continue;
        };
        if i != talks_to {
            talks_to = i;
            code += &match i {
                0 if !several => "    robot = sim.robot\n".to_owned(),
                _ => format!("    robot = sim.robots[{name:?}]\n"),
            };
        }
        let arm = matches!(session.cfg_of(i).kind, RobotKind::Arm(_));
        code += &format!("    {}\n", line(&goal, arm, &session.places));
        match goal {
            // Done when the line is: sitting and poses wait by themselves.
            Goal::Wait { .. } | Goal::Say { .. } | Goal::Posture(_) | Goal::Pose { .. } => {}
            Goal::Find { .. } => code += "        return False\n",
            _ if i == 0 && !several => {
                code += "    if not sim.run_until_done():\n        return False\n";
            }
            _ => code += WAIT_FOR_OTHER,
        }
    }
    code += &format!(
        "    return True\n\n\nif __name__ == \"__main__\":\n    \
         ok = robosim.main(task, robot={robot:?}, scene={scene:?})\n    \
         raise SystemExit(0 if ok else 1)\n"
    );
    code
}

/// One goal as a line of Python, for an arm robot if `arm`, in a scene with
/// these `places`.
fn line(goal: &Goal, arm: bool, places: &[Place]) -> String {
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
        places.iter().find(same)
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
        Goal::Tool { tool } => format!("robot.use_tool({:?})", tool.as_str()),
        Goal::Wait { wait } => format!("sim.step({})", number(wait)),
        Goal::Say { say } => format!("robot.say({:?})", say.as_str()),
        Goal::Find { find } => format!("if robot.find({:?}) is None:", find.as_str()),
        Goal::Approach { approach, distance } => {
            let distance = number(distance);
            format!(
                "robot.approach({:?}, distance={distance})",
                approach.as_str()
            )
        }
        Goal::Body { body } => format!("robot.body_pose({:?})", body.as_str()),
        Goal::Line { arm: Some(arm), .. } => format!(
            "robot.arms[{:?}].move_tool({x}, {y}, {z}, straight=True)",
            arm.as_str()
        ),
        Goal::Line { .. } => format!("robot.move_tool({x}, {y}, {z}, straight=True)"),
        Goal::Posture(Posture::Sit) => "robot.sit()".to_owned(),
        Goal::Posture(Posture::Stand) => "robot.stand()".to_owned(),
        Goal::Pose { pose } => format!("robot.arm.pose({:?})", pose.as_str()),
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

/// How the File field shows a file: in the data folder `data`, from there.
fn shown_path(file: &Path, data: &Path) -> String {
    let inside = file.strip_prefix(data).unwrap_or(file);
    inside.display().to_string()
}

/// The time `at`, for a file name: 20261223-142500.
fn stamp(at: chrono::NaiveDateTime) -> String {
    at.format("%Y%m%d-%H%M%S").to_string()
}

/// A file name from the task's first words, such as find_the_crate.py.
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

/// A file name in `folder` for a program with `text`, so that no other
/// program is saved over: `file` itself when there is none there yet, or
/// the same program, or else `file` with -2, -3… before its ending. With no
/// `text`, the file must not be there at all.
fn free_name(folder: &Path, file: &str, text: Option<&str>) -> String {
    let taken = |name: &str| {
        let path = folder.join(name);
        let other = |t: &str| std::fs::read_to_string(&path).ok().as_deref() != Some(t);
        path.exists() && text.is_none_or(other)
    };
    if !taken(file) {
        return file.to_owned();
    }
    let (stem, ending) = match file.rsplit_once('.') {
        Some((stem, ending)) if !stem.is_empty() && !ending.contains(['/', '\\']) => {
            (stem, format!(".{ending}"))
        }
        _ => (file, String::new()),
    };
    (2..)
        .map(|n| format!("{stem}-{n}{ending}"))
        .find(|name| !taken(name))
        .unwrap_or_else(|| file.to_owned())
}

/// A change to the program by a key.
type Change = fn(&str, usize, usize) -> code::Edit;

/// Tab, Shift+Tab and Enter in the program, as Python wants them: four
/// spaces, not a tab, and a new line as far in as the one before. The keys
/// are taken before the editor `id` sees them.
fn editor_keys(ui: &egui::Ui, id: egui::Id, text: &mut String) {
    use egui::text::{CCursor, CCursorRange};
    let Some(mut state) = egui::TextEdit::load_state(ui.ctx(), id) else {
        return;
    };
    let Some(range) = state.cursor.char_range() else {
        return;
    };
    let change: Option<Change> = ui.input_mut(|i| {
        use egui::{Key, Modifiers};
        if i.consume_key(Modifiers::SHIFT, Key::Tab) {
            Some(code::outdent as Change)
        } else if i.consume_key(Modifiers::NONE, Key::Tab) {
            Some(code::indent as Change)
        } else if i.consume_key(Modifiers::NONE, Key::Enter) {
            Some(code::new_line as Change)
        } else {
            None
        }
    });
    let Some(change) = change else {
        return;
    };
    let (a, b) = (range.primary.index.0, range.secondary.index.0);
    let edit = change(text.as_str(), a.min(b), a.max(b));
    *text = edit.text;
    let (start, end) = (CCursor::new(edit.start), CCursor::new(edit.end));
    state
        .cursor
        .set_char_range(Some(CCursorRange::two(start, end)));
    state.store(ui.ctx(), id);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn programs_are_not_saved_over() {
        let folder = std::env::temp_dir().join(format!("robo-sim-names-{}", std::process::id()));
        std::fs::create_dir_all(folder.join("programs")).unwrap();
        let name = "programs/wander.py";
        assert_eq!(free_name(&folder, name, Some("a")), name);
        std::fs::write(folder.join(name), "a").unwrap();
        // The same program takes its own file again.
        assert_eq!(free_name(&folder, name, Some("a")), name);
        assert_eq!(free_name(&folder, name, Some("b")), "programs/wander-2.py");
        assert_eq!(free_name(&folder, name, None), "programs/wander-2.py");
        std::fs::write(folder.join("programs/wander-2.py"), "c").unwrap();
        assert_eq!(free_name(&folder, name, Some("b")), "programs/wander-3.py");
        assert_eq!(free_name(&folder, name, Some("c")), "programs/wander-2.py");
        std::fs::write(folder.join("programs/notes"), "a").unwrap();
        assert_eq!(
            free_name(&folder, "programs/notes", None),
            "programs/notes-2"
        );
        std::fs::remove_dir_all(&folder).unwrap();
    }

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
    fn times_are_stamped() {
        let leap = chrono::NaiveDate::from_ymd_opt(2000, 2, 29).unwrap();
        let at = leap.and_hms_opt(0, 0, 0).unwrap();
        assert_eq!(stamp(at), "20000229-000000");
        let day = chrono::NaiveDate::from_ymd_opt(2023, 11, 14).unwrap();
        let at = day.and_hms_opt(22, 13, 20).unwrap();
        assert_eq!(stamp(at), "20231114-221320");
    }

    #[test]
    fn file_names_come_from_the_task() {
        assert_eq!(
            file_name("Find the red crate, then stop"),
            "find_the_red_crate.py"
        );
        assert_eq!(file_name("!!"), "program.py");
    }

    #[test]
    fn the_question_names_what_drives() {
        let file = Path::new("programs").join("patrol.py");
        let path = file.display().to_string();
        let program = who(&[path.as_str()], false, false);
        assert_eq!(program, "The program patrol.py");
        let pilot = who(&["-m", "robosim_ai"], true, false);
        assert_eq!(pilot, "The AI, driving live");
        let mission = who(&["-m", "robosim_missions"], false, true);
        assert_eq!(mission, "An AI mission");
    }
}
