//! Telling the robot what to do: in words typed or spoken. "Go to the
//! kitchen" sends it to a place of the scene, "find the crate" runs a program
//! that looks for one, and anything else becomes a task that the AI writes a
//! program for. Listening and speaking run offline in Python, with
//! `robosim_voice.py`.

use crate::ai::Choice;
use crate::files::locked;
use crate::panel::Files;
use crate::programs::{self, Programs};
use crate::pyenv::NO_PYTHON;
use crate::session::Session;
use crate::terminal::{self, Terminal};
use crate::text_menu;
use crate::{Options, Show};
use bevy::prelude::*;
use bevy_egui::egui;
use egui::RichText;
use robo_sim::scene::Scene;
use std::path::Path;
use std::process::Child;
use std::sync::{Arc, Mutex};
use std::time::Instant;

const FIND: &str = "The robot turns around and looks for it, and goes to the places of the \
                    scene to look there too. Then it stops in front of it. This runs as a \
                    small program, which the Program window shows.";
const NAME_FIRST: &str = "Type the name of a thing first.";
const REAL_FIND: &str = "Finding runs in the simulation. A real robot needs a detector: see the \
                         docs.";
const BUSY: &str = "Wait until the work now is done.";
const SPEAK: &str = "Listens to the computer's microphone for a few seconds, then does what \
                     it heard: \"go to the kitchen\", \"find the crate\", \"stop\", or any \
                     task for the AI. It works offline; the Voice window says what to \
                     install.";
const WORDS: &str = "What you can say:\n\
                     • \"stop\": it stops at once.\n\
                     • \"go to …\" or a place's name: it goes to that place of the scene.\n\
                     • \"find …\", \"look for …\" or \"where is …\": it looks for that \
                     thing and stops in front of it.\n\
                     • anything else, such as \"bring the box to the door\": the AI writes \
                     a program for it, which you read and run in the Program window.";
const MODELS: [(&str, &str); 3] = [
    ("tiny", "The fastest, about 75 MB. It mishears more often."),
    ("base", "Fast, about 150 MB, and good for short orders."),
    (
        "small",
        "Slower, about 500 MB. It understands better, also other languages.",
    ),
];
const NO_SOUND: &str = "The robot's microphone sent nothing: see Topics in the Real robot \
                        window.";
const INTRO: &str = "Tell the robot what to do with your voice. Choose Speak in the panel, \
                     then speak for a few seconds. It runs on this computer, offline.";
const MODEL: &str = "The model that turns speech into words. It is downloaded once, the \
                     first time it listens.";
const ROBOT_MIC: &str = "A real robot can have its own microphone and speaker. On ROS 2 they \
                         come from the standard packages audio_capture (the microphone) and \
                         sound_play (the speaker): name their topics under Topics in the Real \
                         robot window. While it is connected, Speak listens with the robot's \
                         microphone and it answers with its speaker. Programs use them with \
                         robot.listen() and robot.say().";

/// Words that are left out at the start of what was said.
const POLITE: [&str; 9] = [
    "please ",
    "hey robot ",
    "robot ",
    "ok ",
    "okay ",
    "can you ",
    "could you ",
    "would you ",
    "now ",
];
const GO: [&str; 8] = [
    "go to ",
    "go back to ",
    "drive to ",
    "move to ",
    "fly to ",
    "head to ",
    "return to ",
    "go ",
];
const LOOK: [&str; 9] = [
    "go find ",
    "find me ",
    "find ",
    "look for ",
    "search for ",
    "fetch ",
    "where is ",
    "where's ",
    "show me ",
];

/// Typed and spoken orders, and the Voice window.
#[derive(Resource)]
pub struct Voice {
    /// The Voice window is open.
    pub open: bool,
    /// What to find, typed in the panel.
    find: String,
    /// The things of the scene, by name, and the session they are from.
    things: Vec<String>,
    seen: Option<u32>,
    /// What was chosen, to do in the next frame.
    todo: Option<Todo>,
    /// Python, listening or checking.
    job: Option<Job>,
    /// When the real robot's microphone began to listen.
    ear: Option<Instant>,
    /// What it heard, and what it did.
    said: String,
    /// What this computer has for listening and speaking, once checked.
    setup: Option<Setup>,
    /// How long to listen.
    seconds: f32,
    /// The speech model.
    model: usize,
    /// It answers out loud.
    answer: bool,
}

impl Default for Voice {
    fn default() -> Self {
        Self {
            open: false,
            find: String::new(),
            things: Vec::new(),
            seen: None,
            todo: None,
            job: None,
            ear: None,
            said: String::new(),
            setup: None,
            seconds: 4.0,
            model: 1,
            answer: true,
        }
    }
}

enum Todo {
    Find(String),
    Listen,
    Check,
    Say(String),
    /// Runs this command in the Terminal.
    Terminal(String),
}

struct Job {
    kind: Kind,
    started: Instant,
    done: Arc<Mutex<Option<Done>>>,
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Listen,
    Check,
}

/// What Python printed, when it ended.
struct Done {
    ok: bool,
    out: String,
    err: String,
}

struct Setup {
    listen: bool,
    speaker: Option<String>,
    missing: Vec<String>,
}

/// What an order means.
#[derive(Debug, PartialEq)]
enum Heard {
    Nothing,
    Stop,
    /// A place of the scene, by its number.
    Place(usize),
    Find(String),
    Task(String),
}

impl Voice {
    /// The seconds left to listen, below 0 while it understands. None if it
    /// does not listen.
    fn left(&self) -> Option<f32> {
        let since = match (self.ear, &self.job) {
            (Some(ear), _) => ear,
            (None, Some(job)) if job.kind == Kind::Listen => job.started,
            _ => return None,
        };
        Some(self.seconds - since.elapsed().as_secs_f32())
    }

    /// Understands what the real robot's microphone heard.
    fn understand_robot(&mut self, sound: robo_link::Audio, folder: &Path) -> anyhow::Result<()> {
        let file = folder.join("programs").join("heard.wav");
        std::fs::create_dir_all(folder.join("programs"))?;
        std::fs::write(&file, wav(&sound))?;
        let file = file.display().to_string();
        let model = MODELS[self.model].0;
        let args = [
            "-m",
            "robosim_voice",
            "listen",
            "--model",
            model,
            "--file",
            file.as_str(),
        ];
        self.start(Kind::Listen, folder, &args)
    }

    /// Notes the things of the scene, once per session.
    fn look(&mut self, session: &Session, options: &Options) {
        if self.seen == Some(session.generation) {
            return;
        }
        self.seen = Some(session.generation);
        self.things = options.scene().map(|s| things(&s)).unwrap_or_default();
    }

    /// Runs Python with `args`, and keeps what it prints for later.
    fn start(&mut self, kind: Kind, folder: &Path, args: &[&str]) -> anyhow::Result<()> {
        programs::install(folder)?;
        let child = match programs::python(folder, args, None) {
            Ok(child) => child,
            Err(e) => anyhow::bail!("Python did not start ({e}). {NO_PYTHON}"),
        };
        let done = Arc::default();
        wait(child, Arc::clone(&done));
        self.job = Some(Job {
            kind,
            started: Instant::now(),
            done,
        });
        Ok(())
    }

    /// Does what was heard or typed, and says what it does.
    fn obey(
        &mut self,
        text: &str,
        programs: &mut Programs,
        session: &mut Session,
        options: &Options,
        folder: &Path,
        ai: &Choice,
    ) -> String {
        let names: Vec<String> = session.places.iter().map(|p| p.name.clone()).collect();
        match understand(text, &names, &self.things) {
            Heard::Nothing => "I heard nothing. Speak after you choose Speak.".to_owned(),
            Heard::Stop => {
                session.stop_now();
                "Stopping.".to_owned()
            }
            Heard::Place(i) => {
                let place = &session.places[i];
                let (name, goal) = (place.name.clone(), place.goal());
                session.go_to(goal);
                format!("Going to {name}.")
            }
            Heard::Find(thing) => match programs.find(&thing, folder, session, options) {
                Ok(()) => format!("Looking for the {thing}."),
                Err(e) => format!("I cannot look for it: {e:#}"),
            },
            Heard::Task(task) => match programs.ask(&task, folder, options, ai) {
                Ok(()) => "The AI writes a program for it: see the Program window.".to_owned(),
                Err(e) => format!("I cannot do that: {e:#}"),
            },
        }
    }

    /// Answers out loud, if it is to.
    fn reply(&mut self, text: String) {
        if self.answer && self.setup.as_ref().is_none_or(|s| s.speaker.is_some()) {
            self.todo = Some(Todo::Say(text.clone()));
        }
        self.said = text;
    }
}

/// The part of the panel to find things and to speak.
pub fn panel_ui(ui: &mut egui::Ui, voice: &mut Voice, session: &Session) {
    let real = session.is_real();
    ui.add_space(6.0);
    let title = RichText::new("Find or say").strong();
    ui.label(title).on_hover_text(FIND);
    ui.horizontal(|ui| {
        let field = egui::TextEdit::singleline(&mut voice.find)
            .hint_text("crate")
            .desired_width(120.0);
        let hint = "What to look for, such as crate or person.";
        text_menu::menu(&ui.add(field).on_hover_text(hint), true);
        if !voice.things.is_empty() {
            ui.menu_button("▾", |ui| {
                ui.weak("In this scene:");
                for thing in &voice.things {
                    if ui.button(thing).clicked() {
                        voice.find = thing.clone();
                    }
                }
            })
            .response
            .on_hover_text("The things of this scene, by name");
        }
        let can = !real && !voice.find.trim().is_empty();
        let why_not = match real {
            true => REAL_FIND,
            false => NAME_FIRST,
        };
        let find = ui.add_enabled(can, egui::Button::new("Find"));
        let find = find.on_hover_text(FIND).on_disabled_hover_text(why_not);
        if find.clicked() {
            voice.todo = Some(Todo::Find(voice.find.trim().to_owned()));
        }
    });
    ui.horizontal(|ui| {
        if let Some(left) = voice.left() {
            ui.spinner();
            if left > 0.0 {
                ui.label(format!("Listening, {left:.0} s…"));
            } else {
                ui.weak("Understanding…");
            }
        } else if ui.button("Speak").on_hover_text(SPEAK).clicked() {
            voice.todo = Some(Todo::Listen);
        }
        let hint = "What to say, and what to install";
        if ui.small_button("Voice…").on_hover_text(hint).clicked() {
            voice.open = true;
        }
    });
    if !voice.said.is_empty() {
        ui.add(egui::Label::new(RichText::new(&voice.said).weak()).wrap());
    }
}

/// Does what was chosen, and minds Python. The window is [`tab`].
#[allow(clippy::too_many_arguments)]
pub fn window(
    mut voice: ResMut<Voice>,
    mut programs: ResMut<Programs>,
    mut session: ResMut<Session>,
    mut show: ResMut<Show>,
    options: Res<Options>,
    files: Res<Files>,
    mut terminal: ResMut<Terminal>,
) -> Result {
    let voice = &mut *voice;
    let folder = files.0.folder();
    voice.look(&session, &options);
    if let Some(todo) = voice.todo.take() {
        let done = match todo {
            Todo::Find(thing) => {
                show.program = true;
                let found = programs.find(&thing, folder, &mut session, &options);
                found.map(|()| voice.said = format!("Looking for the {thing}."))
            }
            Todo::Listen if robot_ear(&session) => {
                session.take_sound();
                voice.said.clear();
                voice.ear = Some(Instant::now());
                Ok(())
            }
            Todo::Listen => {
                let seconds = voice.seconds.to_string();
                let model = MODELS[voice.model].0;
                let args = [
                    "-m",
                    "robosim_voice",
                    "listen",
                    "--seconds",
                    seconds.as_str(),
                    "--model",
                    model,
                ];
                voice.said.clear();
                voice.start(Kind::Listen, folder, &args)
            }
            Todo::Check => voice.start(Kind::Check, folder, &["-m", "robosim_voice", "check"]),
            Todo::Say(text) if session.real_robot().is_some_and(|r| r.speaker) => {
                session.say(text);
                Ok(())
            }
            Todo::Say(text) => say(&text, folder),
            Todo::Terminal(command) => {
                terminal.run(command);
                show.terminal = true;
                Ok(())
            }
        };
        if let Err(e) = done {
            voice.said = format!("{e:#}");
        }
    }
    // What the mission's steps said.
    for words in session.take_said() {
        let text = words.to_string();
        if session.real_robot().is_some_and(|r| r.speaker) {
            session.say(text);
        } else if let Err(e) = say(&text, folder) {
            voice.said = format!("{e:#}");
        }
    }
    if let Some(ear) = voice.ear
        && ear.elapsed().as_secs_f32() >= voice.seconds
    {
        voice.ear = None;
        let done = match session.take_sound() {
            Some(sound) => voice.understand_robot(sound, folder),
            None => Err(anyhow::anyhow!(NO_SOUND)),
        };
        match done {
            // The countdown goes on from when the robot began to listen.
            Ok(()) => {
                if let Some(job) = &mut voice.job {
                    job.started = ear;
                }
            }
            Err(e) => voice.said = format!("{e:#}"),
        }
    }
    let finished = voice
        .job
        .as_ref()
        .and_then(|job| locked(&job.done).take().map(|done| (job.kind, done)));
    if let Some((kind, done)) = finished {
        voice.job = None;
        match kind {
            Kind::Check => voice.setup = Some(setup(&done)),
            Kind::Listen if !done.ok => voice.said = format!("Listening failed: {}", done.err),
            Kind::Listen => {
                let text = done.out.lines().rfind(|l| !l.trim().is_empty());
                let text = text.unwrap_or_default().trim().to_owned();
                let ai = &files.1.ai;
                let (programs, session) = (&mut programs, &mut session);
                let did = voice.obey(&text, programs, session, &options, folder, ai);
                if programs.busy() {
                    show.program = true;
                }
                voice.reply(did);
                if !text.is_empty() {
                    voice.said = format!("Heard \"{text}\". {}", voice.said);
                }
            }
        }
    }
    Ok(())
}

/// The inside of the Voice window, which docks.
pub fn tab(InMut(ui): InMut<egui::Ui>, mut voice: ResMut<Voice>) {
    voice_ui(ui, &mut voice);
}

fn voice_ui(ui: &mut egui::Ui, voice: &mut Voice) {
    ui.label(INTRO);
    ui.add_space(4.0);
    ui.weak(WORDS);
    ui.separator();
    ui.label(RichText::new("This computer").strong());
    ui.horizontal(|ui| {
        let busy = voice.job.is_some();
        let check = ui.add_enabled(!busy, egui::Button::new("Check what works"));
        let check = check.on_disabled_hover_text(BUSY);
        let hover = "Looks for the microphone's and the voice's Python packages. It installs \
                     nothing.";
        if check.on_hover_text(hover).clicked() {
            voice.todo = Some(Todo::Check);
        }
        if voice.job.as_ref().is_some_and(|j| j.kind == Kind::Check) {
            ui.spinner();
        }
        let test = ui.button("Say something");
        if test
            .on_hover_text("The computer speaks a sentence")
            .clicked()
        {
            voice.todo = Some(Todo::Say("Hello. I am ready.".to_owned()));
        }
    });
    match &voice.setup {
        None => {
            ui.weak("Not checked yet.");
        }
        Some(setup) => {
            let yes = |ok: bool| if ok { "works" } else { "missing" };
            ui.label(format!("Listening: {}", yes(setup.listen)));
            let speaker = setup.speaker.as_deref().unwrap_or("missing");
            ui.label(format!("Speaking: {speaker}"));
            for line in &setup.missing {
                ui.horizontal(|ui| {
                    ui.monospace(line);
                    if ui.small_button("Copy").clicked() {
                        let command = line.split_once(": ").map_or(line.as_str(), |(_, c)| c);
                        ui.ctx().copy_text(command.to_owned());
                    }
                    if let Some(command) = terminal::runnable(line)
                        && terminal::run_button(ui, command)
                    {
                        voice.todo = Some(Todo::Terminal(command.to_owned()));
                    }
                });
            }
            if setup.missing.is_empty() {
                ui.weak("All is there.");
            } else {
                ui.weak("Run these with Run, or in a terminal, then check again.");
            }
        }
    }
    ui.separator();
    ui.label(RichText::new("Settings").strong());
    let grid = egui::Grid::new("voice settings").num_columns(2);
    grid.show(ui, |ui| {
        ui.label("Listen for")
            .on_hover_text("How long it records after Speak");
        ui.add(egui::Slider::new(&mut voice.seconds, 2.0..=10.0).suffix(" s"));
        ui.end_row();
        ui.label("Speech model").on_hover_text(MODEL);
        egui::ComboBox::from_id_salt("speech model")
            .selected_text(MODELS[voice.model].0)
            .show_ui(ui, |ui| {
                for (i, (name, about)) in MODELS.iter().enumerate() {
                    let choice = ui.selectable_value(&mut voice.model, i, *name);
                    choice.on_hover_text(*about);
                }
            });
        ui.end_row();
        ui.label("Answer out loud");
        let hover = "It says what it does, with the computer's voice";
        ui.checkbox(&mut voice.answer, "").on_hover_text(hover);
        ui.end_row();
    });
    ui.separator();
    ui.label(RichText::new("The robot's own microphone").strong());
    ui.weak(ROBOT_MIC);
}

/// What `robosim_voice check` printed.
fn setup(done: &Done) -> Setup {
    let line = done.out.lines().rfind(|l| l.trim_start().starts_with('{'));
    let json: Option<serde_json::Value> = line.and_then(|l| serde_json::from_str(l).ok());
    let Some(json) = json else {
        let why = match done.err.trim() {
            "" => "nothing",
            err => err,
        };
        return Setup {
            listen: false,
            speaker: None,
            missing: vec![format!("The check did not work: {why}")],
        };
    };
    let mut missing = Vec::new();
    for line in json["missing"].as_array().into_iter().flatten() {
        missing.extend(line.as_str().map(str::to_owned));
    }
    Setup {
        listen: json["listen"].as_bool().unwrap_or(false),
        speaker: json["speaker"].as_str().map(str::to_owned),
        missing,
    }
}

/// Whether listening uses the real robot's microphone.
fn robot_ear(session: &Session) -> bool {
    session.real_robot().is_some_and(|r| r.microphone)
}

/// The robot's sound as a WAV file, for the speech model.
fn wav(sound: &robo_link::Audio) -> Vec<u8> {
    let data = (sound.samples.len() * 2) as u32;
    let mut wav = Vec::with_capacity(44 + data as usize);
    wav.extend_from_slice(b"RIFF");
    wav.extend_from_slice(&(36 + data).to_le_bytes());
    wav.extend_from_slice(b"WAVEfmt ");
    // Plain samples, one channel, 2 bytes each.
    wav.extend_from_slice(&16u32.to_le_bytes());
    wav.extend_from_slice(&1u16.to_le_bytes());
    wav.extend_from_slice(&1u16.to_le_bytes());
    wav.extend_from_slice(&sound.rate.to_le_bytes());
    wav.extend_from_slice(&(sound.rate * 2).to_le_bytes());
    wav.extend_from_slice(&2u16.to_le_bytes());
    wav.extend_from_slice(&16u16.to_le_bytes());
    wav.extend_from_slice(b"data");
    wav.extend_from_slice(&data.to_le_bytes());
    for sample in &sound.samples {
        wav.extend_from_slice(&sample.to_le_bytes());
    }
    wav
}

/// Says `text` with the computer's voice, without waiting.
fn say(text: &str, folder: &Path) -> anyhow::Result<()> {
    programs::install(folder)?;
    let child = programs::python(folder, &["-m", "robosim_voice", "say", text], None)?;
    wait(child, Arc::default());
    Ok(())
}

/// Waits for Python in a thread, and keeps what it printed in `done`.
fn wait(child: Child, done: Arc<Mutex<Option<Done>>>) {
    std::thread::spawn(move || {
        let output = child.wait_with_output();
        let done_ = match output {
            Ok(o) => Done {
                ok: o.status.success(),
                out: String::from_utf8_lossy(&o.stdout).into_owned(),
                err: String::from_utf8_lossy(&o.stderr).trim().to_owned(),
            },
            Err(e) => Done {
                ok: false,
                out: String::new(),
                err: e.to_string(),
            },
        };
        *locked(&done) = Some(done_);
    });
}

/// The names of the things in the scene, such as crate and person.
fn things(scene: &Scene) -> Vec<String> {
    let mut things = Vec::new();
    for b in &scene.boxes {
        things.extend(b.name.as_deref().map(str::to_lowercase));
    }
    for c in &scene.cylinders {
        match &c.name {
            Some(name) => things.push(name.to_lowercase()),
            None if c.person => things.push("person".to_owned()),
            None => {}
        }
    }
    things.sort();
    things.dedup();
    things
}

/// Lower case, without punctuation and with single spaces.
fn plain(text: &str) -> String {
    let text: String = (text.to_lowercase().chars())
        .map(|c| match c {
            '\'' | '-' | '_' => c,
            c if c.is_alphanumeric() => c,
            _ => ' ',
        })
        .collect();
    text.split_whitespace().collect::<Vec<_>>().join(" ")
}

/// Without "the", "a" or "my" in front.
fn bare(text: &str) -> &str {
    ["the ", "a ", "an ", "my ", "some "]
        .iter()
        .find_map(|a| text.strip_prefix(a))
        .unwrap_or(text)
}

/// The place that `name` means, if any: the same name, or one that contains it.
fn place(name: &str, places: &[String]) -> Option<usize> {
    let name = bare(name);
    if name.is_empty() {
        return None;
    }
    let places: Vec<String> = places.iter().map(|p| plain(p)).collect();
    if let Some(same) = places.iter().position(|p| bare(p) == name) {
        return Some(same);
    }
    let near = |p: &String| p.contains(name) || name.contains(bare(p));
    places.iter().position(near)
}

/// What `text` asks for. `places` are the scene's places, and `things` the
/// names of its things.
fn understand(text: &str, places: &[String], things: &[String]) -> Heard {
    let mut text = plain(text);
    while let Some(rest) = POLITE.iter().find_map(|p| text.strip_prefix(p)) {
        text = rest.to_owned();
    }
    let text = text.strip_suffix(" please").unwrap_or(&text);
    if text.is_empty() {
        return Heard::Nothing;
    }
    let first = text.split(' ').next().unwrap_or_default();
    if ["stop", "halt", "freeze", "wait"].contains(&first) {
        return Heard::Stop;
    }
    if let Some(thing) = LOOK.iter().find_map(|l| text.strip_prefix(l)) {
        let thing = bare(thing);
        // "find the crate and bring it here" is a task.
        if !thing.is_empty() && thing.split(' ').count() <= 3 {
            let known = things.iter().find(|t| thing.contains(t.as_str()));
            return Heard::Find(known.cloned().unwrap_or_else(|| thing.to_owned()));
        }
    }
    if let Some(name) = GO.iter().find_map(|g| text.strip_prefix(g))
        && let Some(i) = place(name, places)
    {
        return Heard::Place(i);
    }
    let named = places.iter().position(|p| bare(&plain(p)) == bare(text));
    match named {
        Some(i) => Heard::Place(i),
        None => Heard::Task(text.to_owned()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn places() -> Vec<String> {
        let names = ["Kitchen", "Loading station", "Shelf B"];
        names.map(String::from).to_vec()
    }

    #[test]
    fn it_understands_orders() {
        let (places, things) = (places(), vec!["crate".to_owned()]);
        let heard = |text: &str| understand(text, &places, &things);
        assert_eq!(heard("Stop!"), Heard::Stop);
        assert_eq!(heard("please stop now"), Heard::Stop);
        assert_eq!(heard("Go to the kitchen."), Heard::Place(0));
        assert_eq!(heard("drive to loading station please"), Heard::Place(1));
        assert_eq!(heard("Kitchen"), Heard::Place(0));
        assert_eq!(heard("go to shelf b"), Heard::Place(2));
        assert_eq!(heard("Find the red crate"), Heard::Find("crate".to_owned()));
        assert_eq!(heard("where is my phone?"), Heard::Find("phone".to_owned()));
        assert_eq!(heard("  "), Heard::Nothing);
        let task = "find the crate and bring it to the kitchen";
        assert_eq!(heard(task), Heard::Task(task.to_owned()));
        let far = "go to the moon";
        assert_eq!(heard(far), Heard::Task(far.to_owned()));
    }

    #[test]
    fn sound_becomes_a_wav_file() {
        let sound = robo_link::Audio {
            rate: 16_000,
            samples: vec![1, -1],
        };
        let wav = wav(&sound);
        assert_eq!(wav.len(), 48);
        assert_eq!(&wav[..4], b"RIFF");
        assert_eq!(&wav[44..], &[1, 0, 255, 255]);
    }
}
