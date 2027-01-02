//! AI missions: a task in plain words becomes a plan of the robot's skills,
//! which `python/robosim_missions.py` carries out step by step, with photos of
//! what it finds and a memory of where things are. The mission runs as a
//! program of the Program window, so only one runs at a time, and its events
//! come in lines that start with `@mission `. Tests of a mission run on their
//! own simulations, without the view.

use crate::ai::{Ai, Choice, RealLeave};
use crate::files::write_atomic;
use crate::panel::Files;
use crate::programs::Programs;
use crate::session::Session;
use crate::text_menu;
use crate::theme::{green, orange, red};
use crate::{Options, Show, library, update, view};
use anyhow::{anyhow, bail, ensure};
use bevy::prelude::*;
use bevy_egui::egui;
use egui::RichText;
use serde::Deserialize;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

/// What starts the lines of a mission that are events, not log.
const PREFIX: &str = "@mission ";
/// Where the mission program keeps what it has seen, in the data folder.
const MEMORY_FILE: &str = "memory.json";
const NOTHING_KEPT: &str = "Nothing is remembered yet, or a mission runs now.";

/// Missions to start from.
const EXAMPLES: [&str; 4] = [
    "Find and photograph the red crate",
    "Go to the charger",
    "Find the pallet",
    "Go back home",
];

const ABOUT: &str = "Say what the robot is to do. It makes a plan of the things it can do, \
                     such as going to a place, looking around and taking a photo, and does \
                     them one by one in the view. Python has to be installed.";
const TASK: &str = "What the robot is to do, in plain words, such as \"find and photograph \
                    the red crate\".";
const EXAMPLE: &str = "Puts this mission in the box above. Then choose Start.";
const AI_SETTINGS: &str = "Which AI makes the plan: a service, or a model on this computer";
const PHOTOS: &str = "How many photos it takes, at most, of what it finds";
const REMEMBER: &str = "It notes where it saw things, so that it looks there first next time. \
                        Off: it forgets what it sees in this mission.";
const START: &str = "Makes the plan and carries it out with the robot in the view";
const REAL: &str = "Real robots are connected: tick \"Let the AI drive the real robot\" above \
                    first.";
const LISTENS: &str = "The mission drives the chosen robot, which only listens: choose Let it \
                       drive for it in the Real robot window first.";
const REAL_MISSIONS: &str = "On a real robot, a mission drives the chosen robot. To find or \
                             photograph things, it needs something that recognizes things in \
                             its camera's pictures: an AI service that sees pictures, or a \
                             model on this computer. Without one, only missions that go to \
                             places and come back work.";
const TAKEN_BACK: &str = "The AI may no longer drive the real robots, so the mission was stopped, \
                          and so were they.";
const STOPPED_BY_HAND: &str = "A robot that the mission moved was stopped or taken over, so the \
                               mission was stopped, and so were the robots. The AI may no longer \
                               drive the real robots: tick the switch again to let it.";
const OTHER: &str = "The Program window runs something now. Stop it there first.";
const RUNNING: &str = "A mission runs now. Stop it first.";
const NO_TASK: &str = "Say what the robot is to do first, in the box above.";
const PAUSE: &str = "Holds the robot and the simulation where they are. Resume goes on.";
const RESUME: &str = "Goes on with the mission from where it was held";
const STOP: &str = "Ends the mission at once, and the robot stops";
const LOG: &str = "What the mission program printed shows in the Program window.";
const RUNS: &str = "How many times to try it, each time in a new simulation of the scene with \
                    things placed a little differently";
const TEST: &str = "Tries the mission many times on its own, without the view, and counts how \
                    often it finds the right thing. It takes a while.";
const PLAN: &str = "The steps of the plan, as the robot does them. Point at a step to see more.";
const OPEN_FOLDER: &str = "Opens the folder with the photos and the report";
const OPEN_PHOTO: &str = "Opens this photo";
const OPEN_FILE: &str = "Opens this file";
const TESTS: &str = "Each run is a new simulation. Found: it found the right thing. Wrong: it \
                     took something else for it. Not found: it was there, but not found. \
                     Rightly not found: it was not there, and the robot said so.";
const MEMORY: &str = "Where the robot saw things in this scene, during missions";
const ON_MAP: &str = "Shows these places in the 3D view, as yellow balls";
const FORGET: &str = "Forgets everything it saw in this scene";
const ENDED_EARLY: &str = "The mission ended before it was done: the mission program stopped, \
                           maybe with an error. Choose Show the log to see why.";
const TEST_ENDED_EARLY: &str = "The test ended before it was done: the mission program stopped, \
                                maybe with an error. Choose Show the log to see why.";

/// One event of the mission program.
#[derive(Debug, PartialEq, Deserialize)]
#[serde(tag = "kind", rename_all = "lowercase")]
enum Event {
    Plan {
        #[serde(default)]
        task: String,
        steps: Vec<PlanStep>,
        #[serde(default)]
        by: String,
    },
    Step {
        index: usize,
        state: State,
        #[serde(default)]
        note: String,
    },
    Photo(Photo),
    Seen {
        name: String,
        x: f64,
        y: f64,
        z: f64,
    },
    Report {
        path: String,
    },
    Refused {
        reason: String,
    },
    Done {
        ok: bool,
        #[serde(default)]
        summary: String,
    },
    Test(TestRun),
    Tested(Tested),
}

/// A step of the plan: one of the robot's skills.
#[derive(Debug, PartialEq, Deserialize)]
struct PlanStep {
    #[serde(default)]
    skill: String,
    #[serde(default)]
    text: String,
}

/// How far a step has come.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(rename_all = "lowercase")]
enum State {
    #[default]
    Waiting,
    Running,
    Done,
    Failed,
    Skipped,
}

impl State {
    fn word(self) -> &'static str {
        match self {
            State::Waiting => "Waits for its turn",
            State::Running => "Doing it now",
            State::Done => "Done",
            State::Failed => "Did not work",
            State::Skipped => "Left out",
        }
    }

    /// Its mark before the step.
    fn mark(self, ui: &mut egui::Ui) -> egui::Response {
        match self {
            State::Waiting => ui.weak("•"),
            State::Running => ui.spinner(),
            State::Done => ui.colored_label(green(), "✔"),
            State::Failed => ui.colored_label(red(), "✖"),
            State::Skipped => ui.weak("–"),
        }
    }
}

#[derive(Debug, PartialEq, Deserialize)]
struct Photo {
    /// In the data folder.
    path: String,
    #[serde(default)]
    thing: String,
    #[serde(default)]
    score: f64,
}

/// One run of a mission test.
#[derive(Debug, PartialEq, Deserialize)]
struct TestRun {
    seed: u64,
    outcome: String,
    #[serde(default)]
    seconds: f64,
    #[serde(default)]
    note: String,
}

/// The counts of a mission test.
#[derive(Debug, Default, PartialEq, Deserialize)]
#[serde(default)]
struct Tested {
    runs: u32,
    found: u32,
    wrong: u32,
    not_found: u32,
    rightly_not_found: u32,
    errors: u32,
    /// The summary, in the data folder.
    path: String,
}

/// Whether a line that the mission program printed is an event.
pub fn is_event(line: &str) -> bool {
    line.starts_with(PREFIX)
}

/// The event in a line, if it is one that the app knows.
fn parse(line: &str) -> Option<Event> {
    serde_json::from_str(line.strip_prefix(PREFIX)?.trim()).ok()
}

/// What the robot remembers: things by scene.
#[derive(Debug, Default, Deserialize)]
#[serde(default)]
struct Memory {
    scenes: BTreeMap<String, Vec<Thing>>,
}

/// A thing that the robot saw, and where, in the scene's coordinates.
#[derive(Clone, Debug, PartialEq, Deserialize)]
struct Thing {
    name: String,
    x: f64,
    y: f64,
    z: f64,
    /// When it was seen last, in seconds since 1970.
    #[serde(default)]
    seen: f64,
    /// How often.
    #[serde(default)]
    count: u32,
}

/// Whether the memory's `key` is for the scene `scene`: its name, or the path
/// of its file.
fn is_scene(key: &str, scene: &str) -> bool {
    key == scene || Path::new(key).file_stem().is_some_and(|s| s == scene)
}

/// The things remembered for `scene` in the text of memory.json.
fn remembered(text: &str, scene: &str) -> Vec<Thing> {
    let memory: Memory = serde_json::from_str(text).unwrap_or_default();
    (memory.scenes.into_iter())
        .filter(|(key, _)| is_scene(key, scene))
        .flat_map(|(_, things)| things)
        .collect()
}

/// The things remembered for `scene`, from the data folder.
fn read_memory(folder: &Path, scene: &str) -> Vec<Thing> {
    match std::fs::read_to_string(folder.join(MEMORY_FILE)) {
        Ok(text) => remembered(&text, scene),
        Err(_) => Vec::new(),
    }
}

/// Forgets what was seen in `scene`, and keeps the rest.
fn forget(folder: &Path, scene: &str) -> anyhow::Result<()> {
    let file = folder.join(MEMORY_FILE);
    let Ok(text) = std::fs::read_to_string(&file) else {
        return Ok(());
    };
    let Ok(mut memory) = serde_json::from_str::<serde_json::Value>(&text) else {
        bail!("{} cannot be read.", file.display());
    };
    let scenes = memory.get_mut("scenes");
    if let Some(scenes) = scenes.and_then(serde_json::Value::as_object_mut) {
        let gone: Vec<String> = (scenes.keys())
            .filter(|key| is_scene(key, scene))
            .cloned()
            .collect();
        for key in gone {
            scenes.remove(&key);
        }
    }
    // Written whole, then put in its place, as the mission program does.
    write_atomic(&file, serde_json::to_string_pretty(&memory)?)?;
    Ok(())
}

/// Notes a thing seen during the mission, as the mission program does.
fn note_seen(things: &mut Vec<Thing>, name: String, [x, y, z]: [f64; 3], now: f64) {
    let same = |t: &Thing| t.name == name && (t.x - x).hypot(t.y - y) < 1.0;
    match things.iter().position(same) {
        Some(i) => {
            let thing = &mut things[i];
            (thing.x, thing.y, thing.z, thing.seen) = (x, y, z, now);
            thing.count += 1;
        }
        None => things.push(Thing {
            name,
            x,
            y,
            z,
            seen: now,
            count: 1,
        }),
    }
}

/// Seconds since 1970.
fn unix_now() -> f64 {
    let since = SystemTime::now().duration_since(UNIX_EPOCH);
    since.map_or(0.0, |d| d.as_secs_f64())
}

/// How long ago `seen` was, in words.
fn ago(seen: f64, now: f64) -> String {
    let minutes = ((now - seen) / 60.0).max(0.0) as u64;
    match minutes {
        0 => "just now".to_owned(),
        1..60 => format!("{minutes} min ago"),
        60..2880 => format!("{} h ago", minutes / 60),
        _ => format!("{} days ago", minutes / 1440),
    }
}

/// The AI missions window: the task, the plan as it goes, photos, tests, and
/// what the robot remembers.
#[derive(Resource)]
pub struct Missions {
    /// What the robot is to do, in plain words.
    task: String,
    /// How many photos to take, at most.
    photos: u32,
    /// Whether it notes where it saw things.
    remember: bool,
    /// How many runs a test has.
    runs: u32,
    /// What it remembers shows in the view.
    on_map: bool,
    mission: Mission,
    test: Test,
    /// What it remembers in the scene, and which scene that is. None to read
    /// it again.
    memory: Vec<Thing>,
    read_for: Option<String>,
    /// A mission or a test was started here and has not ended yet.
    started: bool,
    /// Whether what was started last is a mission in the view, not a test.
    live: bool,
    /// What went wrong.
    said: String,
}

impl Default for Missions {
    fn default() -> Self {
        Self {
            task: String::new(),
            photos: 1,
            remember: true,
            runs: 5,
            on_map: false,
            mission: Mission::default(),
            test: Test::default(),
            memory: Vec::new(),
            read_for: None,
            started: false,
            live: false,
            said: String::new(),
        }
    }
}

/// What the last mission did.
#[derive(Default)]
struct Mission {
    task: String,
    /// "ai" or "built-in".
    by: String,
    steps: Vec<Doing>,
    photos: Vec<Photo>,
    /// The report, in the data folder.
    report: Option<String>,
    refused: Option<String>,
    /// Whether it worked, and how it went.
    done: Option<(bool, String)>,
}

/// A step of the plan, and how far it has come.
struct Doing {
    step: PlanStep,
    state: State,
    note: String,
}

/// What the last test found.
#[derive(Default)]
struct Test {
    runs: Vec<TestRun>,
    tested: Option<Tested>,
}

/// What the window shows of the app.
struct Now {
    real: bool,
    /// The user lets the AI drive the real robots connected now.
    leave: bool,
    /// The chosen robot, which the mission drives, may move: always so in
    /// the simulation.
    chosen_drives: bool,
    /// Python writes or runs a program, maybe a mission.
    busy: bool,
    /// Python runs a mission or a test of one.
    mine: bool,
    /// The mission drives the robot in the view.
    live: bool,
    paused: bool,
    ai: Choice,
    robot: String,
    scene: String,
}

/// What was chosen in the window.
enum Todo {
    Start,
    Test,
    Pause(bool),
    Stop,
    /// Opens this file or folder, in the data folder.
    Open(PathBuf),
    Forget,
    AiSettings,
    ShowLog,
}

impl Missions {
    fn apply(&mut self, event: Event) {
        let mission = &mut self.mission;
        match event {
            Event::Plan { task, steps, by } => {
                mission.task = task;
                mission.by = by;
                mission.steps = (steps.into_iter())
                    .map(|step| Doing {
                        step,
                        state: State::Waiting,
                        note: String::new(),
                    })
                    .collect();
            }
            Event::Step { index, state, note } => {
                if let Some(doing) = mission.steps.get_mut(index) {
                    (doing.state, doing.note) = (state, note);
                }
            }
            Event::Photo(photo) => mission.photos.push(photo),
            Event::Seen { name, x, y, z } => {
                if self.remember {
                    note_seen(&mut self.memory, name, [x, y, z], unix_now());
                }
            }
            Event::Report { path } => mission.report = Some(path),
            Event::Refused { reason } => mission.refused = Some(reason),
            Event::Done { ok, summary } => mission.done = Some((ok, summary)),
            Event::Test(run) => self.test.runs.push(run),
            Event::Tested(tested) => self.test.tested = Some(tested),
        }
    }

    /// Why Start or the test cannot start now, if so.
    fn why_not(&self, now: &Now, live: bool) -> Option<&'static str> {
        if now.busy && !now.mine {
            Some(OTHER)
        } else if live && now.real && !now.leave {
            Some(REAL)
        } else if live && now.real && !now.chosen_drives {
            Some(LISTENS)
        } else if self.task.trim().is_empty() {
            Some(NO_TASK)
        } else {
            None
        }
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
        ui.weak(ABOUT);
        let (robot, scene) = (&now.robot, &now.scene);
        ui.label(format!(
            "The {robot} does it in the {scene} scene, as the view shows."
        ));
        ui.add_space(4.0);
        let hint = ai_hint(&now.ai);
        ui.horizontal(|ui| {
            let title = RichText::new("The mission").strong();
            ui.label(title).on_hover_text(TASK);
            let choose = ui.small_button(format!("AI: {}", now.ai.label()));
            if choose.on_hover_text(AI_SETTINGS).clicked() {
                todo = Some(Todo::AiSettings);
            }
        });
        ui.weak(hint);
        let task = egui::TextEdit::multiline(&mut self.task)
            .hint_text("find and photograph the red crate")
            .desired_rows(2)
            .desired_width(f32::INFINITY);
        let task = ui.add(task).on_hover_text(TASK);
        text_menu::menu(&task, true);
        ui.horizontal_wrapped(|ui| {
            ui.weak("Try:");
            for example in EXAMPLES {
                if ui.small_button(example).on_hover_text(EXAMPLE).clicked() {
                    self.task = example.to_owned();
                }
            }
        });
        ui.horizontal(|ui| {
            ui.label("Photos").on_hover_text(PHOTOS);
            let photos = egui::DragValue::new(&mut self.photos).range(1..=10);
            ui.add(photos).on_hover_text(PHOTOS);
            let remember = egui::Checkbox::new(&mut self.remember, "Remember what it sees");
            ui.add(remember).on_hover_text(REMEMBER);
        });
        if now.real {
            ui.weak(REAL_MISSIONS);
            // Taken back while the mission drives: it stops.
            if leave.ui(ui, session) && now.mine && now.live {
                todo = Some(Todo::Stop);
            }
        }
        ui.horizontal(|ui| {
            if now.mine {
                // A real robot is not held: it stops.
                if now.live && !now.real {
                    let (label, hover) = if now.paused {
                        ("Resume", RESUME)
                    } else {
                        ("Pause", PAUSE)
                    };
                    if ui.button(label).on_hover_text(hover).clicked() {
                        todo = Some(Todo::Pause(!now.paused));
                    }
                }
                if ui.button("Stop").on_hover_text(STOP).clicked() {
                    todo = Some(Todo::Stop);
                }
                if now.paused {
                    ui.weak("Held: the simulation waits.");
                } else {
                    ui.spinner();
                    let doing = if now.live {
                        "It works on the mission…"
                    } else {
                        "It tests the mission…"
                    };
                    ui.weak(doing);
                }
            } else {
                let why = self.why_not(now, true);
                let start = ui.add_enabled(why.is_none(), egui::Button::new("Start"));
                let start = start.on_disabled_hover_text(why.unwrap_or(START));
                if start.on_hover_text(START).clicked() {
                    todo = Some(Todo::Start);
                }
            }
            if ui.small_button("Show the log").on_hover_text(LOG).clicked() {
                todo = Some(Todo::ShowLog);
            }
        });
        ui.horizontal(|ui| {
            let why = if now.mine {
                Some(RUNNING)
            } else {
                self.why_not(now, false)
            };
            let runs = egui::DragValue::new(&mut self.runs).range(1..=50);
            ui.add_enabled(!now.busy, runs).on_hover_text(RUNS);
            let label = format!("Test it {} times", self.runs);
            let test = ui.add_enabled(why.is_none(), egui::Button::new(label));
            let test = test.on_disabled_hover_text(why.unwrap_or(TEST));
            if test.on_hover_text(TEST).clicked() {
                todo = Some(Todo::Test);
            }
        });
        if !self.said.is_empty() {
            ui.colored_label(red(), &self.said);
        }
        if let Some(open) = self.mission_ui(ui) {
            todo = Some(open);
        }
        if let Some(open) = self.test_ui(ui) {
            todo = Some(open);
        }
        ui.separator();
        egui::CollapsingHeader::new("What it remembers here")
            .default_open(true)
            .show(ui, |ui| {
                ui.weak(MEMORY);
                if self.memory.is_empty() {
                    ui.weak("Nothing yet.");
                }
                let time = unix_now();
                for thing in &self.memory {
                    let seen = ago(thing.seen, time);
                    let (x, y, z) = (thing.x, thing.y, thing.z);
                    ui.label(format!(
                        "{} at {x:.1}, {y:.1}, {z:.1} m: seen {} times, {seen}",
                        thing.name, thing.count
                    ));
                }
                ui.horizontal(|ui| {
                    let on_map = egui::Checkbox::new(&mut self.on_map, "Show on the map");
                    ui.add(on_map).on_hover_text(ON_MAP);
                    let can = !now.mine && !self.memory.is_empty();
                    let forget = ui.add_enabled(can, egui::Button::new("Forget"));
                    let forget = forget.on_disabled_hover_text(NOTHING_KEPT);
                    if forget.on_hover_text(FORGET).clicked() {
                        todo = Some(Todo::Forget);
                    }
                });
            });
        todo
    }

    /// The plan as it goes, the photos, the report and how it ended.
    fn mission_ui(&self, ui: &mut egui::Ui) -> Option<Todo> {
        let mut todo = None;
        let mission = &self.mission;
        if !mission.steps.is_empty() {
            ui.separator();
            let total = mission.steps.len();
            let done = (mission.steps.iter())
                .filter(|d| d.state == State::Done)
                .count();
            let by = if mission.by == "ai" {
                "Planned by the AI"
            } else {
                "A built-in plan"
            };
            ui.horizontal(|ui| {
                let title = RichText::new("The plan").strong();
                ui.label(title).on_hover_text(PLAN);
                ui.weak(format!("{by}: {done} of {total} steps done"));
            });
            if !mission.task.is_empty() {
                ui.weak(format!("For: {}", mission.task));
            }
            for (i, doing) in mission.steps.iter().enumerate() {
                ui.horizontal(|ui| {
                    doing.state.mark(ui).on_hover_text(doing.state.word());
                    let skill = format!("Skill: {}", doing.step.skill);
                    let hover = if doing.note.is_empty() {
                        skill
                    } else {
                        format!("{skill}\n{}", doing.note)
                    };
                    let text = format!("{}. {}", i + 1, doing.step.text);
                    ui.label(text).on_hover_text(hover);
                });
                if !doing.note.is_empty() {
                    ui.indent(("mission step", i), |ui| match doing.state {
                        State::Failed => ui.colored_label(red(), &doing.note),
                        _ => ui.weak(&doing.note),
                    });
                }
            }
        }
        if let Some(reason) = &mission.refused {
            ui.colored_label(orange(), format!("It cannot do this: {reason}"));
        }
        if !mission.photos.is_empty() {
            ui.separator();
            ui.horizontal(|ui| {
                let count = format!("Photos: {}", mission.photos.len());
                ui.label(RichText::new(count).strong());
                let folder = Path::new(&mission.photos[0].path).parent();
                let open = ui.small_button("Open folder").on_hover_text(OPEN_FOLDER);
                if open.clicked()
                    && let Some(folder) = folder
                {
                    todo = Some(Todo::Open(folder.to_owned()));
                }
            });
            for photo in &mission.photos {
                let name = Path::new(&photo.path).file_name().unwrap_or_default();
                let name = name.to_string_lossy();
                let text = format!("{name}: {} (score {:.2})", photo.thing, photo.score);
                if ui.link(text).on_hover_text(OPEN_PHOTO).clicked() {
                    todo = Some(Todo::Open(PathBuf::from(&photo.path)));
                }
            }
        }
        if let Some(path) = &mission.report {
            ui.horizontal(|ui| {
                ui.label("Report:");
                ui.monospace(path);
                if ui.small_button("Open").on_hover_text(OPEN_FILE).clicked() {
                    todo = Some(Todo::Open(PathBuf::from(path)));
                }
            });
        }
        if let Some((ok, summary)) = &mission.done {
            let color = if *ok { green() } else { orange() };
            let text = match (summary.trim(), *ok) {
                ("", true) => "The mission is done.",
                ("", false) => "The mission did not work.",
                (summary, _) => summary,
            };
            ui.colored_label(color, text);
        }
        todo
    }

    /// The runs of the last test, and its counts.
    fn test_ui(&self, ui: &mut egui::Ui) -> Option<Todo> {
        let mut todo = None;
        let test = &self.test;
        if test.runs.is_empty() && test.tested.is_none() {
            return None;
        }
        ui.separator();
        let title = RichText::new("Tests").strong();
        ui.label(title).on_hover_text(TESTS);
        egui::ScrollArea::vertical()
            .id_salt("mission tests")
            .max_height(160.0)
            .show(ui, |ui| {
                egui::Grid::new("mission tests")
                    .num_columns(4)
                    .show(ui, |ui| {
                        for title in ["Run", "Result", "Seconds", "Note"] {
                            ui.label(RichText::new(title).strong());
                        }
                        ui.end_row();
                        for run in &test.runs {
                            ui.label(run.seed.to_string());
                            let color = match run.outcome.as_str() {
                                "found" | "rightly not found" => green(),
                                "error" => red(),
                                _ => orange(),
                            };
                            ui.colored_label(color, &run.outcome).on_hover_text(TESTS);
                            ui.label(format!("{:.0}", run.seconds));
                            ui.weak(&run.note);
                            ui.end_row();
                        }
                    });
            });
        if let Some(t) = &test.tested {
            ui.label(format!(
                "{} runs: found {}, wrong {}, not found {}, rightly not found {}, errors {}",
                t.runs, t.found, t.wrong, t.not_found, t.rightly_not_found, t.errors
            ));
            if !t.path.is_empty() {
                ui.horizontal(|ui| {
                    ui.label("Summary:");
                    ui.monospace(&t.path);
                    if ui.small_button("Open").on_hover_text(OPEN_FILE).clicked() {
                        todo = Some(Todo::Open(PathBuf::from(&t.path)));
                    }
                });
            }
        }
        todo
    }

    /// What was started here has ended, `stopped` by the user or by itself.
    /// A step that still ran did not finish, the ones after it were left
    /// out, and a mission or test that ended without its last word says why.
    fn ended(&mut self, stopped: bool) {
        self.started = false;
        let mission = &mut self.mission;
        for doing in &mut mission.steps {
            doing.state = match doing.state {
                State::Running if !stopped => State::Failed,
                State::Running | State::Waiting => State::Skipped,
                other => other,
            };
        }
        if self.live {
            if mission.done.is_none() && mission.refused.is_none() {
                let why = if stopped {
                    "The mission was stopped."
                } else {
                    ENDED_EARLY
                };
                mission.done = Some((false, why.to_owned()));
            }
        } else if self.test.tested.is_none() {
            let why = if stopped {
                "The test was stopped."
            } else {
                TEST_ENDED_EARLY
            };
            self.said = why.to_owned();
        }
    }

    /// Starts the mission with the robot in the view.
    fn start(
        &mut self,
        folder: &Path,
        programs: &mut Programs,
        session: &mut Session,
        options: &Options,
        ai: &Choice,
    ) -> anyhow::Result<()> {
        let task = self.task.trim().to_owned();
        ensure!(!task.is_empty(), NO_TASK);
        let robot = crate::programs::chosen_file(session, options);
        let scene = options.scene.display().to_string();
        let photos = self.photos.to_string();
        let mut args = vec!["--mission", task.as_str(), "--robot", robot.as_str()];
        args.extend(["--scene", scene.as_str(), "--photos", photos.as_str()]);
        if !self.remember {
            args.push("--no-memory");
        }
        let choice = ai.args();
        args.extend(choice.iter().map(String::as_str));
        programs.mission(folder, session, options, &args, true)?;
        self.mission = Mission::default();
        self.started = true;
        self.live = true;
        Ok(())
    }

    /// Tests the mission on runs of its own, without the view.
    fn test(
        &mut self,
        folder: &Path,
        programs: &mut Programs,
        session: &mut Session,
        options: &Options,
        ai: &Choice,
    ) -> anyhow::Result<()> {
        let task = self.task.trim().to_owned();
        ensure!(!task.is_empty(), NO_TASK);
        let robot = crate::programs::chosen_file(session, options);
        let scene = options.scene.display().to_string();
        let runs = self.runs.to_string();
        let mut args = vec!["--test", task.as_str(), "--seeds", runs.as_str()];
        args.extend(["--robot", robot.as_str(), "--scene", scene.as_str()]);
        let choice = ai.args();
        args.extend(choice.iter().map(String::as_str));
        programs.mission(folder, session, options, &args, false)?;
        self.test = Test::default();
        self.started = true;
        self.live = false;
        Ok(())
    }
}

/// Which AI plans, and what happens without one.
fn ai_hint(ai: &Choice) -> String {
    let setup = ai.setup();
    format!(
        "The plan comes from {setup}. Without it, a built-in plan is used for missions such as \
         the ones below."
    )
}

/// Takes the mission's events from Python, notices when it ends, and reads
/// what the robot remembers in the scene. A mission that drives real robots
/// stops once the AI may no longer drive them.
pub fn serve(
    mut missions: ResMut<Missions>,
    mut programs: ResMut<Programs>,
    mut session: ResMut<Session>,
    ai: Res<Ai>,
    options: Res<Options>,
    files: Res<Files>,
    show: Res<Show>,
) {
    let missions = &mut *missions;
    for line in programs.take_events() {
        if let Some(event) = parse(&line) {
            missions.apply(event);
        }
    }
    let real = programs.runs() && programs.on_mission() && session.is_real();
    if real && !ai.leave.given(&session) {
        programs.stop(&mut session);
        if missions.started {
            missions.ended(true);
        }
        missions.said = TAKEN_BACK.to_owned();
    }
    // The Program window stopped the mission on real robots, and why.
    if let Some(by_hand) = programs.mission_ended() {
        programs.forget_mission_ended();
        if missions.started {
            missions.ended(true);
            missions.read_for = None;
        }
        let why = match by_hand {
            true => STOPPED_BY_HAND,
            false => TAKEN_BACK,
        };
        missions.said = why.to_owned();
    }
    if missions.started && !programs.on_mission() {
        missions.ended(false);
        // What it saw is in the file now.
        missions.read_for = None;
    }
    if !show.missions && !missions.on_map {
        return;
    }
    let scene = library::id(&options.scene);
    if missions.read_for.as_ref() != Some(&scene) {
        missions.memory = read_memory(files.0.folder(), &scene);
        missions.read_for = Some(scene);
    }
}

/// Draws what the robot remembers in the view, as yellow balls on a post.
pub fn draw(missions: Res<Missions>, mut gizmos: Gizmos) {
    if !missions.on_map {
        return;
    }
    let color = Color::srgb(1.0, 0.85, 0.2);
    let point = |p: [f64; 3]| view::to_bevy() * Vec3::from(p.map(|v| v as f32));
    for thing in &missions.memory {
        let at = point([thing.x, thing.y, thing.z]);
        gizmos.sphere(at, 0.12, color);
        gizmos.line(point([thing.x, thing.y, 0.02]), at, color);
        for way in [Vec3::X, Vec3::Z] {
            gizmos.line(at - way * 0.25, at + way * 0.25, color);
        }
    }
}

/// The inside of the AI missions window, which docks.
#[allow(clippy::too_many_arguments)]
pub fn tab(
    InMut(ui): InMut<egui::Ui>,
    mut missions: ResMut<Missions>,
    mut programs: ResMut<Programs>,
    mut session: ResMut<Session>,
    mut show: ResMut<Show>,
    mut assist: ResMut<Ai>,
    options: Res<Options>,
    files: Res<Files>,
) {
    let real = session.is_real();
    let now = Now {
        real,
        leave: assist.leave.given(&session),
        chosen_drives: !real || session.real_robot().is_some_and(|r| r.driving),
        busy: programs.busy(),
        mine: programs.on_mission(),
        live: programs.runs(),
        paused: programs.paused(&session),
        ai: files.1.ai.clone(),
        robot: session.cfg.name.clone(),
        scene: session.scene_name.clone(),
    };
    // Ai counts as changed only when the switch changed.
    let leave = &mut assist.bypass_change_detection().leave;
    let todo = missions.ui(ui, &now, leave, &session);
    if assist.leave.given(&session) != now.leave {
        assist.set_changed();
    }
    let Some(todo) = todo else {
        return;
    };
    let folder = files.0.folder();
    let ai = &files.1.ai;
    missions.said.clear();
    let done = match todo {
        Todo::Start => match missions.why_not(&now, true) {
            Some(why) => Err(anyhow!(why)),
            None => missions.start(folder, &mut programs, &mut session, &options, ai),
        },
        Todo::Test => missions.test(folder, &mut programs, &mut session, &options, ai),
        Todo::Pause(paused) => {
            programs.pause(paused, &mut session);
            Ok(())
        }
        Todo::Stop => {
            programs.stop(&mut session);
            if missions.started {
                missions.ended(true);
            }
            Ok(())
        }
        Todo::Open(path) => {
            let path = folder.join(path);
            let opened = update::try_open(&path);
            opened.map_err(|e| anyhow!("{} could not be opened: {e}", path.display()))
        }
        Todo::Forget => {
            let scene = library::id(&options.scene);
            missions.read_for = None;
            forget(folder, &scene)
        }
        Todo::AiSettings => {
            show.ai = true;
            Ok(())
        }
        Todo::ShowLog => {
            show.program = true;
            Ok(())
        }
    };
    if let Err(e) = done {
        missions.said = format!("{e:#}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn events_are_read() {
        let line = concat!(
            r#"@mission {"kind":"plan","task":"find the crate","steps":[{"skill":"look","#,
            r#""args":{"for":"crate"},"text":"Look around for the crate"}],"by":"built-in"}"#
        );
        let Some(Event::Plan { task, steps, by }) = parse(line) else {
            panic!("no plan");
        };
        assert_eq!(task, "find the crate");
        assert_eq!(by, "built-in");
        assert_eq!(steps[0].skill, "look");
        assert_eq!(steps[0].text, "Look around for the crate");
        let line = r#"@mission {"kind":"step","index":0,"state":"done","note":"seen"}"#;
        assert_eq!(
            parse(line),
            Some(Event::Step {
                index: 0,
                state: State::Done,
                note: "seen".to_owned(),
            })
        );
        let line = r#"@mission {"kind":"seen","name":"crate","x":1.5,"y":-2,"z":0.3,"time":4.2}"#;
        assert_eq!(
            parse(line),
            Some(Event::Seen {
                name: "crate".to_owned(),
                x: 1.5,
                y: -2.0,
                z: 0.3,
            })
        );
        let line = r#"@mission {"kind":"done","ok":true,"summary":"Found it."}"#;
        assert_eq!(
            parse(line),
            Some(Event::Done {
                ok: true,
                summary: "Found it.".to_owned(),
            })
        );
    }

    #[test]
    fn unknown_events_and_plain_lines_are_left() {
        assert_eq!(parse(r#"@mission {"kind":"dance","steps":3}"#), None);
        assert_eq!(parse("@mission not json"), None);
        assert_eq!(parse(r#"{"kind":"done","ok":true}"#), None);
        assert!(is_event(r#"@mission {"kind":"done","ok":true}"#));
        assert!(!is_event("Looking around for the crate"));
        assert!(!is_event(" @mission {}"));
    }

    #[test]
    fn a_mission_follows_its_events() {
        let mut missions = Missions::default();
        let lines = [
            concat!(
                r#"@mission {"kind":"plan","task":"t","by":"ai","steps":"#,
                r#"[{"skill":"a","text":"A"},{"skill":"b","text":"B"}]}"#
            ),
            r#"@mission {"kind":"step","index":1,"state":"failed","note":"blocked"}"#,
            r#"@mission {"kind":"step","index":7,"state":"done","note":""}"#,
            r#"@mission {"kind":"photo","path":"missions/x/1.png","thing":"crate","score":0.9}"#,
            r#"@mission {"kind":"seen","name":"crate","x":1,"y":2,"z":0}"#,
            r#"@mission {"kind":"seen","name":"crate","x":1.2,"y":2,"z":0}"#,
            r#"@mission {"kind":"refused","reason":"It cannot fly."}"#,
        ];
        for line in lines {
            missions.apply(parse(line).unwrap());
        }
        let steps = &missions.mission.steps;
        assert_eq!(steps.len(), 2);
        assert_eq!(steps[0].state, State::Waiting);
        assert_eq!(steps[1].state, State::Failed);
        assert_eq!(steps[1].note, "blocked");
        assert_eq!(missions.mission.photos[0].thing, "crate");
        assert_eq!(missions.memory.len(), 1);
        assert_eq!(missions.memory[0].count, 2);
        assert_eq!(missions.memory[0].x, 1.2);
        assert_eq!(missions.mission.refused.as_deref(), Some("It cannot fly."));
    }

    #[test]
    fn a_mission_that_ends_early_says_why() {
        let mut missions = Missions {
            started: true,
            live: true,
            ..Missions::default()
        };
        let lines = [
            concat!(
                r#"@mission {"kind":"plan","task":"t","by":"ai","steps":"#,
                r#"[{"skill":"a","text":"A"},{"skill":"b","text":"B"}]}"#
            ),
            r#"@mission {"kind":"step","index":0,"state":"running","note":""}"#,
        ];
        for line in lines {
            missions.apply(parse(line).unwrap());
        }
        missions.ended(false);
        assert!(!missions.started);
        let states: Vec<State> = missions.mission.steps.iter().map(|d| d.state).collect();
        assert_eq!(
            states,
            [State::Failed, State::Skipped],
            "no spinner is left"
        );
        assert_eq!(missions.mission.done, Some((false, ENDED_EARLY.to_owned())));
        // Its own last word is kept.
        missions.mission.done = Some((true, "Found it.".to_owned()));
        missions.ended(true);
        assert_eq!(missions.mission.done.unwrap().1, "Found it.");
        // A test that stopped says so.
        let mut missions = Missions {
            started: true,
            ..Missions::default()
        };
        missions.ended(true);
        assert_eq!(missions.said, "The test was stopped.");
    }

    #[test]
    fn tests_are_counted() {
        let line = concat!(
            r#"@mission {"kind":"test","seed":3,"outcome":"rightly not found","#,
            r#""seconds":12.5,"note":""}"#
        );
        let Some(Event::Test(run)) = parse(line) else {
            panic!("no test");
        };
        assert_eq!((run.seed, run.outcome.as_str()), (3, "rightly not found"));
        let line = concat!(
            r#"@mission {"kind":"tested","runs":5,"found":3,"wrong":1,"not_found":0,"#,
            r#""rightly_not_found":1,"errors":0,"path":"missions/tests/a.md"}"#
        );
        let want = Tested {
            runs: 5,
            found: 3,
            wrong: 1,
            not_found: 0,
            rightly_not_found: 1,
            errors: 0,
            path: "missions/tests/a.md".to_owned(),
        };
        assert_eq!(parse(line), Some(Event::Tested(want)));
    }

    #[test]
    fn memory_is_read_by_scene() {
        let text = r#"{"version":1,"scenes":{
            "warehouse":[{"name":"crate","x":1,"y":2,"z":0.5,"time":3,"seen":100,"count":2}],
            "/data/scenes/home.toml":[{"name":"cup","x":0,"y":0,"z":1}],
            "real:amr":[{"name":"door","x":5,"y":5,"z":0}]}}"#;
        let things = remembered(text, "warehouse");
        assert_eq!(things.len(), 1);
        assert_eq!((things[0].name.as_str(), things[0].count), ("crate", 2));
        assert_eq!(things[0].seen, 100.0);
        assert_eq!(remembered(text, "home")[0].name, "cup");
        assert!(remembered(text, "office").is_empty());
        assert!(remembered("not json", "warehouse").is_empty());
        assert!(remembered("{}", "warehouse").is_empty());
    }

    #[test]
    fn times_are_short() {
        assert_eq!(ago(100.0, 110.0), "just now");
        assert_eq!(ago(0.0, 600.0), "10 min ago");
        assert_eq!(ago(0.0, 3.0 * 3600.0), "3 h ago");
        assert_eq!(ago(0.0, 3.0 * 86400.0), "3 days ago");
    }
}
