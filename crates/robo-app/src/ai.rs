//! Which AI the app uses: a service on the internet, or a model on this
//! computer, and its key. Also asking the AI about a run, from the Graphs
//! window. `python/robosim_ai.py` does the work.

use crate::files::locked;
use crate::panel::{Files, MENU_HEIGHT, PANEL_WIDTH};
use crate::programs::{self, CHAT_PORT, Chats, Programs};
use crate::session::Session;
use crate::terminal::{self, Terminal};
use crate::text_menu;
use crate::theme::orange;
use crate::{Options, Show};
use anyhow::{bail, ensure};
use bevy::prelude::*;
use bevy_egui::{EguiContexts, egui};
use egui::RichText;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::io::{BufRead, BufReader, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, Command};
use std::sync::{Arc, Mutex};
use std::time::{SystemTime, UNIX_EPOCH};

/// The keys entered here, in the data folder, by the names of their
/// environment variables.
const KEYS: &str = "ai-keys.toml";
/// Models to download into Ollama, with what each is good for.
const SUGGESTED: [(&str, &str); 2] = [
    (
        "qwen2.5-coder:7b",
        "Writes programs. Ollama uses it unless you choose another.",
    ),
    (
        "qwen2.5vl:7b",
        "Also sees pictures, such as the robot's camera, to find things.",
    ),
];

const ABOUT: &str = "The AI writes and fixes programs, answers questions about a run, and can \
                     drive the robot in the simulation. Choose a service on the internet, or \
                     a model that runs on this computer.";
const NO_PYTHON: &str = "Install Python 3 from python.org (on Linux, from the package \
                         manager), or choose Program > Python setup… > Set up Robo-Sim's \
                         Python. Then open this window again.";
const SERVICE: &str = "Who answers. Services on the internet need a key from their website. \
                       Local ones run on this computer, free and offline, but need a strong \
                       computer.";
const MODEL: &str = "Leave it empty for the service's own choice, shown in grey.";
const LIST: &str = "Asks the service which models it has, to choose one.";
const BUSY: &str = "Wait until the AI is done with what it does now.";
const KEY_FIRST: &str = "Paste a key first.";
const PULL_FIRST: &str = "Enter a model's name first, and wait until the AI is done.";
const BASE_URL: &str = "Where the service answers. Leave it empty for the address shown in \
                        grey.";
const KEY_PLAIN: &str = "A key entered here is saved as plain text in ai-keys.toml in the data \
                         folder, and given only to the AI's Python. Leave it empty to use the \
                         environment variable instead.";
const FORGET: &str = "Removes the key from the data folder.";
const PULL: &str = "Downloads a model into Ollama, which must be running. Large models take a \
                    while.";
const HUGGING_FACE: &str = "A model from Hugging Face: hf.co/USER/REPO, or hf.co/USER/REPO:Q4_K_M \
                            for one size. It must be a GGUF model.";
const CHATS: &str = "AI chats in Cursor, VS Code or Windsurf can then see the robot in the \
                     view and drive it, through robosim_mcp.py. Real robots need a switch of \
                     their own, shown while they are connected. It stays off until you turn it \
                     on, each time the app starts.";
const FULL_CONTROL: &str = "A chat has full control: it drives the robot and runs any Python \
                            code on this computer. Turn this off when you are done.";
/// The switch that lets the AI drive real robots.
const LEAVE: &str = "Let the AI drive the real robot";
const LEAVE_HOVER: &str = "The AI's missions and its own driving then move the real robots, as \
                           a program does: only those that you chose Let it drive for, at the \
                           safe speed chosen for them. It is off again each time real robots \
                           connect.";
const LEAVE_WARNING: &str = "A real robot moves: keep the emergency stop at hand. STOP, Space \
                             and STOP ALL end the AI's driving at once.";
const NONE_MAY_MOVE: &str = "No robot may move yet: choose Let it drive in the Real robot \
                             window first.";
/// The switch that lets chat apps drive the real robots: its label, what it
/// does, and its warning.
const CHAT_LEAVE: [&str; 3] = [
    "Let chat apps drive the real robots",
    "A connected chat then drives the real robots as a program does: only those that you chose \
     Let it drive for, at the safe speed chosen for them. It is off again each time real robots \
     connect, and once a robot that the chat moved is stopped.",
    "While this is on, any program on this computer could use the chat port to move the real \
     robots. Keep the emergency stop at hand: STOP, Space and STOP ALL end the chat's driving.",
];
const DISCONNECT: &str = "Ends the chat's connection, and stops the robot. The chat connects \
                          again when it next uses a tool.";
/// Chat apps, with the file that holds their servers.
const CHAT_APPS: [(&str, &str); 3] = [
    (
        "Cursor",
        "~/.cursor/mcp.json, or .cursor/mcp.json in a project",
    ),
    (
        "VS Code",
        ".vscode/mcp.json in a project, or MCP: Open User Configuration",
    ),
    ("Windsurf", "~/.codeium/windsurf/mcp_config.json"),
];
const ASK_ABOUT: &str = "The AI reads what the graphs measured, the program and what it \
                         printed, and the robot and scene files. Then it says what happened, \
                         and what to change.";

/// The AI that is chosen, kept with the settings.
#[derive(Clone, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
#[serde(default)]
pub struct Choice {
    /// The service, by its name in robosim_ai. Empty for Claude.
    pub provider: String,
    /// Its name for people.
    pub label: String,
    /// It runs on this computer.
    pub local: bool,
    /// Empty for the service's own choice.
    pub model: String,
    /// Where it answers, for custom, local ones. Empty for its own.
    pub base_url: String,
}

impl Choice {
    pub fn provider(&self) -> &str {
        match self.provider.trim() {
            "" => "claude",
            name => name,
        }
    }

    pub fn is_claude(&self) -> bool {
        self.provider() == "claude"
    }

    /// Its name for people.
    pub fn label(&self) -> &str {
        match self.label.trim() {
            "" if self.is_claude() => "Claude",
            "" => self.provider(),
            label => label,
        }
    }

    /// Whether it takes a base URL.
    fn takes_url(&self) -> bool {
        matches!(self.provider(), "custom" | "ollama" | "lmstudio")
    }

    /// `--base-url`, if one is set.
    fn url_args(&self) -> Vec<String> {
        let url = self.base_url.trim();
        if self.takes_url() && !url.is_empty() {
            vec!["--base-url".to_owned(), url.to_owned()]
        } else {
            Vec::new()
        }
    }

    /// The options of robosim_ai for this choice.
    pub fn args(&self) -> Vec<String> {
        let mut args = vec!["--provider".to_owned(), self.provider().to_owned()];
        let model = self.model.trim();
        if !model.is_empty() {
            args.extend(["--model".to_owned(), model.to_owned()]);
        }
        args.extend(self.url_args());
        args
    }

    /// Which AI it is, and what it needs, in a few words.
    pub fn setup(&self) -> String {
        let name = self.label();
        if self.is_claude() {
            "Claude, after `pip install anthropic` and `ant auth login` (or ANTHROPIC_API_KEY)"
                .to_owned()
        } else if self.local {
            format!("{name} on this computer, after `pip install openai`")
        } else {
            format!("{name}, after `pip install openai`, with its key in Program > AI settings")
        }
    }

    /// What sets it up on this computer, to run in the Terminal.
    fn commands(&self) -> &'static [&'static str] {
        if self.is_claude() {
            &["pip install anthropic", "ant auth login"]
        } else {
            &["pip install openai"]
        }
    }
}

/// A service, as robosim_ai describes it.
#[derive(Clone, Default, Deserialize)]
#[serde(default)]
struct Provider {
    name: String,
    label: Option<String>,
    base_url: Option<String>,
    key_env: Option<String>,
    model: Option<String>,
    vision_model: Option<String>,
    local: bool,
    keys_url: Option<String>,
    note: Option<String>,
    has_key: bool,
}

impl Provider {
    fn label(&self) -> String {
        self.label.clone().unwrap_or_else(|| self.name.clone())
    }
}

/// The AI settings window, and asking about a run.
#[derive(Resource, Default)]
pub struct Ai {
    /// The services, once Python said them.
    providers: Option<Vec<Provider>>,
    /// They were asked for, since the window opened or Try again.
    tried: bool,
    /// The environment variables with a key in the data folder.
    saved: BTreeSet<String>,
    /// Python, at work.
    job: Option<Job>,
    /// What the last job in the settings said.
    status: String,
    /// The models that the service listed.
    models: Vec<String>,
    /// The model to download into Ollama.
    pull: String,
    /// A key being entered. It is never shown or logged.
    key: String,
    /// The window to ask about a run is open.
    asking: bool,
    question: String,
    /// What went wrong while asking.
    said: String,
    answer: Option<String>,
    /// The folder with what the AI read.
    asked: Option<PathBuf>,
    /// A command to run in the Terminal, from a Run button.
    run: Option<String>,
    /// Whether the AI may drive the real robots connected now.
    pub leave: RealLeave,
}

/// The user's leave for the AI to drive the real robots that are connected
/// now: its missions and its own driving, which run as programs do. It is
/// off each time real robots connect: it holds only for the robots that were
/// connected when it was given, as [`Session::generation`] counts them.
#[derive(Default)]
pub struct RealLeave {
    given_for: Option<u32>,
}

impl RealLeave {
    /// Whether the AI may drive the real robots connected now. Even then,
    /// it moves only those that may drive, at their safe speed.
    pub fn given(&self, session: &Session) -> bool {
        session.is_real() && self.given_for == Some(session.generation)
    }

    /// Takes the leave back: it is given again only with the switch.
    pub fn take_back(&mut self) {
        self.given_for = None;
    }

    /// The switch, with a short warning, while real robots are connected.
    /// Returns true when the leave was taken back just now.
    pub fn ui(&mut self, ui: &mut egui::Ui, session: &Session) -> bool {
        self.switch(ui, session, [LEAVE, LEAVE_HOVER, LEAVE_WARNING])
    }

    /// The same, with this label, what it does on hover, and warning.
    pub fn switch(&mut self, ui: &mut egui::Ui, session: &Session, texts: [&str; 3]) -> bool {
        if !session.is_real() {
            return false;
        }
        let [label, hover, warning] = texts;
        let mut on = self.given(session);
        let check = ui.checkbox(&mut on, label).on_hover_text(hover);
        let changed = check.changed();
        if changed {
            self.given_for = on.then_some(session.generation);
        }
        ui.colored_label(orange(), warning);
        if on {
            let names = &session.names;
            let free: Vec<&str> = (0..names.len())
                .filter(|&i| session.real_robot_of(i).is_some_and(|r| r.driving))
                .map(|i| names[i].as_str())
                .collect();
            if free.is_empty() {
                ui.weak(NONE_MAY_MOVE);
            } else {
                ui.weak(format!("It may move: {}.", free.join(", ")));
            }
        }
        changed && !on
    }
}

struct Job {
    kind: Kind,
    child: Child,
    printed: Arc<Mutex<Printed>>,
    /// The file with the answer, when asking about a run.
    answer: Option<PathBuf>,
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Providers,
    Models,
    Pull,
    Analyze,
}

impl Kind {
    fn doing(self) -> &'static str {
        match self {
            Kind::Providers => "Asks Python for the services…",
            Kind::Models => "Asks the service for its models…",
            Kind::Pull => "Downloads the model…",
            Kind::Analyze => "The AI reads the run. That takes a minute or so…",
        }
    }

    fn failed(self) -> &'static str {
        match self {
            Kind::Providers => "Python could not list the services",
            Kind::Models => "No models were listed",
            Kind::Pull => "The download failed",
            Kind::Analyze => "The AI did not answer",
        }
    }
}

/// What Python printed, and how many of its two streams have ended.
#[derive(Default)]
struct Printed {
    out: Vec<String>,
    err: Vec<String>,
    ended: u8,
}

impl Ai {
    /// Whether Python works for it, so that the app draws often enough.
    pub fn busy(&self) -> bool {
        self.job.is_some()
    }

    /// Opens the window to ask about the run.
    pub fn ask_about_run(&mut self) {
        self.asking = true;
    }

    /// Runs robosim_ai with `args`, and keeps what it prints.
    fn start(&mut self, kind: Kind, folder: &Path, args: &[String]) -> anyhow::Result<()> {
        ensure!(self.job.is_none(), "Wait for the AI, or stop it.");
        programs::install(folder)?;
        let mut all = vec!["-m", "robosim_ai"];
        all.extend(args.iter().map(String::as_str));
        let mut child = match programs::python(folder, &all, None) {
            Ok(child) => child,
            Err(e) => bail!("Python did not start ({e}). {NO_PYTHON}"),
        };
        let printed = Arc::<Mutex<Printed>>::default();
        if let Some(out) = child.stdout.take() {
            read(out, Arc::clone(&printed), false);
        }
        if let Some(err) = child.stderr.take() {
            read(err, Arc::clone(&printed), true);
        }
        self.job = Some(Job {
            kind,
            child,
            printed,
            answer: None,
        });
        Ok(())
    }

    fn stop(&mut self) {
        if let Some(mut job) = self.job.take() {
            let _ = job.child.kill();
            let _ = job.child.wait();
            self.status = "Stopped.".to_owned();
        }
    }

    /// Asks Python for the services, and notes the keys that are saved.
    fn load(&mut self, folder: &Path) {
        self.tried = true;
        self.saved = keys(folder).into_keys().collect();
        let args = ["--providers".to_owned()];
        if let Err(e) = self.start(Kind::Providers, folder, &args) {
            self.status = format!("{e:#}");
        }
    }

    /// Takes what Python said, once it is done.
    fn finish(&mut self) {
        let Some(job) = &mut self.job else {
            return;
        };
        if locked(&job.printed).ended < 2 {
            return;
        }
        let Ok(Some(status)) = job.child.try_wait() else {
            return;
        };
        let Some(job) = self.job.take() else {
            return;
        };
        let printed = std::mem::take(&mut *locked(&job.printed));
        if !status.success() {
            let why = (printed.err.iter().rev())
                .find(|line| !line.trim().is_empty())
                .map_or("it stopped", String::as_str);
            let said = format!("{}: {why}", job.kind.failed());
            match job.kind {
                Kind::Analyze => self.said = said,
                _ => self.status = said,
            }
            return;
        }
        match job.kind {
            Kind::Providers => {
                let last = filled(&printed.out).last().unwrap_or_default();
                match serde_json::from_str::<Vec<Provider>>(last) {
                    Ok(providers) => {
                        self.providers = Some(providers);
                        self.status.clear();
                    }
                    Err(e) => self.status = format!("{}: {e}", job.kind.failed()),
                }
            }
            Kind::Models => {
                self.models = filled(&printed.out).map(str::to_owned).collect();
                self.status = match self.models.len() {
                    0 => "The service listed no models.".to_owned(),
                    n => format!("{n} models: choose one below."),
                };
            }
            Kind::Pull => {
                let last = filled(&printed.out).last().unwrap_or("Done.");
                self.status = last.to_owned();
                self.models.clear();
            }
            Kind::Analyze => {
                let file = job.answer.as_ref();
                let text = file.and_then(|f| std::fs::read_to_string(f).ok());
                let text = text.unwrap_or_else(|| printed.out.join("\n"));
                self.answer = Some(text);
            }
        }
    }

    /// The AI settings. Returns whether the choice changed.
    fn settings_ui(&mut self, ui: &mut egui::Ui, choice: &mut Choice, folder: &Path) -> bool {
        let mut changed = false;
        ui.weak(ABOUT);
        ui.add_space(4.0);
        let busy = self.job.is_some();
        let Some(providers) = self.providers.clone() else {
            ui.horizontal(|ui| {
                if busy {
                    ui.spinner();
                    ui.weak(Kind::Providers.doing());
                } else if ui.button("Try again").clicked() {
                    self.tried = false;
                }
            });
            if !self.status.is_empty() {
                ui.label(&self.status);
            }
            ui.label(format!("Chosen now: {}", choice.label()));
            return false;
        };
        let mut picked = choice.provider().to_owned();
        ui.horizontal(|ui| {
            ui.label("Service").on_hover_text(SERVICE);
            egui::ComboBox::from_id_salt("ai service")
                .selected_text(choice.label())
                .show_ui(ui, |ui| {
                    for p in &providers {
                        let label = if p.local {
                            format!("{}  (on this computer)", p.label())
                        } else {
                            p.label()
                        };
                        ui.selectable_value(&mut picked, p.name.clone(), label);
                    }
                });
        });
        if picked != choice.provider() {
            let p = providers.iter().find(|p| p.name == picked);
            *choice = Choice {
                label: p.map(Provider::label).unwrap_or_default(),
                local: p.is_some_and(|p| p.local),
                provider: picked,
                model: String::new(),
                base_url: String::new(),
            };
            self.models.clear();
            self.key.clear();
            self.status.clear();
            changed = true;
        }
        let Some(p) = providers.iter().find(|p| p.name == choice.provider()) else {
            ui.label("This service is not known here: choose another.");
            return changed;
        };
        if let Some(note) = &p.note {
            ui.weak(note);
        }
        ui.horizontal_wrapped(|ui| {
            ui.weak("It needs");
            for &command in choice.commands() {
                ui.monospace(command);
                if terminal::run_button(ui, command) {
                    self.run = Some(command.to_owned());
                }
            }
        });
        if p.local {
            ui.horizontal_wrapped(|ui| {
                ui.weak("It runs on this computer: install and start");
                ui.hyperlink_to("Ollama", "https://ollama.com");
                ui.weak("or");
                ui.hyperlink_to("LM Studio", "https://lmstudio.ai");
                ui.weak("first, and download a model.");
            });
        }

        ui.add_space(4.0);
        let mut list = false;
        ui.horizontal(|ui| {
            ui.label("Model").on_hover_text(MODEL);
            let hint = p.model.clone().unwrap_or_default();
            let field = egui::TextEdit::singleline(&mut choice.model)
                .hint_text(hint)
                .desired_width(220.0);
            let field = ui.add(field).on_hover_text(MODEL);
            text_menu::menu(&field, true);
            changed |= field.changed();
            let button = ui.add_enabled(!busy, egui::Button::new("List models"));
            let button = button.on_disabled_hover_text(BUSY);
            list = button.on_hover_text(LIST).clicked();
        });
        if !self.models.is_empty() {
            egui::ComboBox::from_id_salt("ai models")
                .selected_text("Choose a listed model")
                .show_ui(ui, |ui| {
                    for model in &self.models {
                        let text = model.as_str();
                        let item = ui.selectable_value(&mut choice.model, model.clone(), text);
                        changed |= item.changed();
                    }
                });
        }
        let usual = p.model.as_deref().unwrap_or_default();
        if choice.model.trim().is_empty() && !usual.is_empty() {
            let name = p.label();
            ui.weak(format!(
                "Left empty, it uses {usual}, the usual model of {name}."
            ));
        }
        if let Some(vision) = &p.vision_model {
            ui.weak(format!("For pictures it uses {vision}."));
        }
        if choice.takes_url() {
            ui.horizontal(|ui| {
                ui.label("Base URL").on_hover_text(BASE_URL);
                let hint = p.base_url.clone().unwrap_or_default();
                let field = egui::TextEdit::singleline(&mut choice.base_url)
                    .hint_text(hint)
                    .desired_width(260.0);
                let field = ui.add(field).on_hover_text(BASE_URL);
                text_menu::menu(&field, true);
                changed |= field.changed();
            });
        }

        if let Some(env) = p.key_env.as_deref().filter(|e| !e.trim().is_empty()) {
            ui.add_space(4.0);
            let saved = self.saved.contains(env);
            let found = if saved {
                format!("Key: saved in the data folder, given as {env}.")
            } else if p.has_key {
                "Key: found.".to_owned()
            } else {
                format!("Key: none yet. Enter it here, or set {env}.")
            };
            ui.label(found);
            let mut save = None;
            ui.horizontal(|ui| {
                ui.label("Key");
                let field = egui::TextEdit::singleline(&mut self.key)
                    .password(true)
                    .hint_text("paste the key")
                    .desired_width(220.0);
                text_menu::secret(&ui.add(field).on_hover_text(KEY_PLAIN));
                let can = !self.key.trim().is_empty();
                let button = ui.add_enabled(can, egui::Button::new("Save"));
                if button.on_disabled_hover_text(KEY_FIRST).clicked() {
                    save = Some(true);
                }
                if saved && ui.button("Forget").on_hover_text(FORGET).clicked() {
                    save = Some(false);
                }
                if let Some(url) = &p.keys_url {
                    ui.hyperlink_to("Get a key", url);
                }
            });
            ui.weak(KEY_PLAIN);
            if let Some(keep) = save {
                let key = if keep { self.key.trim() } else { "" };
                match save_key(folder, env, key) {
                    Ok(()) if keep => {
                        self.saved.insert(env.to_owned());
                        self.status = "The key is saved.".to_owned();
                    }
                    Ok(()) => {
                        self.saved.remove(env);
                        self.status = "The key is forgotten.".to_owned();
                    }
                    Err(e) => self.status = format!("The key was not saved: {e}"),
                }
                self.key.clear();
            }
        }

        let mut pull = false;
        if choice.provider() == "ollama" {
            ui.add_space(6.0);
            let title = RichText::new("Download a model").strong();
            ui.label(title).on_hover_text(PULL);
            ui.horizontal(|ui| {
                let field = egui::TextEdit::singleline(&mut self.pull)
                    .hint_text(SUGGESTED[0].0)
                    .desired_width(260.0);
                text_menu::menu(&ui.add(field).on_hover_text(HUGGING_FACE), true);
                let can = !busy && !self.pull.trim().is_empty();
                let button = ui.add_enabled(can, egui::Button::new("Download"));
                let button = button.on_disabled_hover_text(PULL_FIRST);
                pull = button.on_hover_text(PULL).clicked();
            });
            ui.horizontal_wrapped(|ui| {
                ui.weak("Suggested:");
                for (name, about) in SUGGESTED {
                    if ui.small_button(name).on_hover_text(about).clicked() {
                        self.pull = name.to_owned();
                    }
                }
            });
            ui.weak(HUGGING_FACE);
        }

        let mut stop = false;
        if let Some(job) = &self.job {
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.spinner();
                ui.weak(job.kind.doing());
                stop = ui.small_button("Stop").clicked();
            });
            let printed = locked(&job.printed);
            let last = printed.out.last().or(printed.err.last());
            if let Some(line) = last {
                ui.monospace(line);
            }
        }
        if !self.status.is_empty() {
            ui.label(&self.status);
        }
        if stop {
            self.stop();
        }
        let mut done = Ok(());
        if list {
            let mut args = vec!["--list-models".to_owned(), "--provider".to_owned()];
            args.push(choice.provider().to_owned());
            args.extend(choice.url_args());
            self.status.clear();
            done = self.start(Kind::Models, folder, &args);
        }
        if pull {
            let mut args = vec!["--pull".to_owned(), self.pull.trim().to_owned()];
            args.extend(choice.url_args());
            self.status.clear();
            done = self.start(Kind::Pull, folder, &args);
        }
        if let Err(e) = done {
            self.status = format!("{e:#}");
        }
        changed
    }

    /// The window to ask about the run. Returns whether to ask now.
    fn ask_ui(&mut self, ui: &mut egui::Ui, choice: &Choice) -> bool {
        let mut ask = false;
        ui.weak(ASK_ABOUT);
        ui.label(format!("It asks {}.", choice.label()));
        let field = egui::TextEdit::multiline(&mut self.question)
            .hint_text("Optional: why does it stop before the crate?")
            .desired_rows(2)
            .desired_width(f32::INFINITY);
        text_menu::menu(&ui.add(field), true);
        let mut stop = false;
        ui.horizontal(|ui| {
            let busy = self.job.is_some();
            let button = ui.add_enabled(!busy, egui::Button::new("Ask"));
            if button.on_disabled_hover_text(BUSY).clicked() {
                ask = true;
            }
            if let Some(job) = &self.job {
                ui.spinner();
                ui.weak(job.kind.doing());
                stop = ui.small_button("Stop").clicked();
            }
        });
        if stop {
            self.stop();
        }
        if !self.said.is_empty() {
            ui.label(&self.said);
        }
        if let Some(answer) = &self.answer {
            ui.separator();
            egui::ScrollArea::vertical()
                .id_salt("ai answer")
                .max_height(420.0)
                .show(ui, |ui| markdown(ui, answer));
            if let Some(folder) = &self.asked {
                ui.weak(format!(
                    "What it read, and its answer: {}",
                    folder.display()
                ));
            }
        }
        ask
    }

    /// Writes what the AI reads about the run in a new folder, and asks.
    fn ask(
        &mut self,
        folder: &Path,
        choice: &Choice,
        session: &Session,
        programs: &Programs,
        options: &Options,
    ) -> anyhow::Result<()> {
        let time = SystemTime::now().duration_since(UNIX_EPOCH);
        let time = time.map_or(0, |d| d.as_secs());
        let run = folder.join("programs").join("analysis");
        let run = run.join(time.to_string());
        std::fs::create_dir_all(&run)?;
        let table = crate::graphs::csv(&[&session.history, &session.from_program]);
        std::fs::write(run.join("run.csv"), table)?;
        let (code, printed) = programs.shown();
        if !code.trim().is_empty() {
            std::fs::write(run.join("program.py"), code)?;
        }
        if !printed.is_empty() {
            std::fs::write(run.join("output.txt"), printed.join("\n"))?;
        }
        // A robot without a file is left out. The scene is the one shown,
        // also with changes that are not saved yet.
        let _ = std::fs::copy(&options.robot, run.join("robot.toml"));
        let scene = run.join("scene.toml");
        match &options.edited {
            Some(edited) => edited.save(&scene)?,
            None => {
                let _ = std::fs::copy(&options.scene, scene);
            }
        }
        let answer = run.join("answer.md");
        let mut args = vec!["--analyze".to_owned(), run.display().to_string()];
        let question = self.question.trim();
        if !question.is_empty() {
            args.extend(["--question".to_owned(), question.to_owned()]);
        }
        args.extend(choice.args());
        args.extend(["-o".to_owned(), answer.display().to_string()]);
        self.said.clear();
        self.start(Kind::Analyze, folder, &args)?;
        if let Some(job) = &mut self.job {
            job.answer = Some(answer);
        }
        self.answer = None;
        self.asked = Some(run);
        Ok(())
    }
}

/// Lets AI chat apps use the app, and gives what to put in their settings.
fn chats_ui(
    ui: &mut egui::Ui,
    chats: &mut Chats,
    session: &mut Session,
    options: &Options,
    folder: &Path,
) {
    ui.add_space(6.0);
    ui.separator();
    let title = RichText::new("Chat apps").strong();
    ui.label(title).on_hover_text(CHATS);
    let mut on = chats.listens();
    let check = ui.checkbox(&mut on, "Let AI chats use Robo-Sim");
    if check.on_hover_text(CHATS).changed() {
        if !on {
            chats.close(session);
        } else if let Err(e) = chats.listen(session, options, folder) {
            chats.said = format!("{e:#}");
        }
    }
    // Real robots move only with a switch of their own: taken back, the
    // chat is disconnected, and the robots stop.
    if chats.listens() && chats.leave.switch(ui, session, CHAT_LEAVE) {
        chats.take_back(session);
    }
    if chats.connected() {
        ui.horizontal(|ui| {
            ui.label("A chat app is connected.");
            let disconnect = ui.small_button("Disconnect");
            if disconnect.on_hover_text(DISCONNECT).clicked() {
                chats.disconnect();
            }
        });
    } else if chats.listens() {
        ui.weak(format!("Waiting for a chat app, on port {CHAT_PORT}."));
    }
    ui.weak(FULL_CONTROL);
    ui.horizontal_wrapped(|ui| {
        ui.weak("Its settings for");
        for (app, file) in CHAT_APPS {
            let hover = format!("Copies what to add to {file}");
            if ui.small_button(app).on_hover_text(hover).clicked() {
                // The Python that works here: chat apps may not find it alone.
                let python = programs::python_path(folder);
                chats.said = match programs::install(folder) {
                    Ok(()) => {
                        ui.ctx().copy_text(chat_setup(app, folder, &python));
                        format!(
                            "Copied: paste it into {file}. If that file has other servers, add \
                             only the \"robo-sim\" part. Then turn on the switch above."
                        )
                    }
                    Err(e) => format!("robosim_mcp.py could not be put in place: {e}"),
                };
            }
        }
    });
    if !chats.said.is_empty() {
        ui.label(&chats.said);
    }
}

/// What a chat app's settings need to start robosim_mcp.py from the data
/// folder.
fn chat_setup(app: &str, folder: &Path, python: &str) -> String {
    let modules = folder.join("programs").join("modules");
    let file = modules.join("robosim_mcp.py");
    let mut server = serde_json::json!({
        "command": python,
        "args": [file.display().to_string()],
    });
    // VS Code calls them servers, and wants to know how to talk to one.
    let key = if app == "VS Code" {
        server["type"] = "stdio".into();
        "servers"
    } else {
        "mcpServers"
    };
    let mut all = serde_json::Map::new();
    all.insert(key.to_owned(), serde_json::json!({ "robo-sim": server }));
    serde_json::to_string_pretty(&all).unwrap_or_default()
}

/// The AI settings window, and the window to ask about a run.
#[allow(clippy::too_many_arguments)]
pub fn window(
    mut contexts: EguiContexts,
    mut ai: ResMut<Ai>,
    mut show: ResMut<Show>,
    mut files: ResMut<Files>,
    mut session: ResMut<Session>,
    programs: Res<Programs>,
    options: Res<Options>,
    mut chats: ResMut<Chats>,
    mut terminal: ResMut<Terminal>,
) -> Result {
    let (ai, files, session) = (&mut *ai, &mut *files, &mut *session);
    ai.finish();
    // Gone with the real robots that it was given for.
    if ai.leave.given_for.is_some() && !session.is_real() {
        ai.leave.given_for = None;
    }
    let folder = files.0.folder().to_owned();
    if show.ai && !ai.tried && ai.providers.is_none() && ai.job.is_none() {
        ai.load(&folder);
    }
    if !show.ai && ai.providers.is_none() {
        ai.tried = false;
    }
    let ctx = contexts.ctx_mut()?;
    if show.ai {
        let mut open = true;
        let mut changed = false;
        egui::Window::new("AI settings")
            .open(&mut open)
            .default_pos([PANEL_WIDTH + 100.0, MENU_HEIGHT + 60.0])
            .default_width(460.0)
            .show(ctx, |ui| {
                changed = ai.settings_ui(ui, &mut files.1.ai, &folder);
                chats_ui(ui, &mut chats, session, &options, &folder);
            });
        show.ai = open;
        if let Some(command) = ai.run.take() {
            terminal.run(command);
            show.terminal = true;
        }
        if changed {
            files.0.save_settings(&files.1);
        }
    }
    if ai.asking {
        let mut open = true;
        let mut ask = false;
        egui::Window::new("Ask the AI about this run")
            .open(&mut open)
            .default_pos([PANEL_WIDTH + 140.0, MENU_HEIGHT + 80.0])
            .default_width(520.0)
            .show(ctx, |ui| {
                ask = ai.ask_ui(ui, &files.1.ai);
            });
        ai.asking = open;
        if ask && let Err(e) = ai.ask(&folder, &files.1.ai, session, &programs, &options) {
            ai.said = format!("{e:#}");
        }
    }
    Ok(())
}

/// Shows Markdown simply: headings stand out, code is monospace.
fn markdown(ui: &mut egui::Ui, text: &str) {
    let mut code = false;
    for line in text.lines() {
        let trimmed = line.trim_start();
        if trimmed.starts_with("```") {
            code = !code;
        } else if code {
            ui.monospace(line);
        } else if let Some(heading) = trimmed.strip_prefix('#') {
            ui.add_space(4.0);
            let heading = heading.trim_start_matches('#').trim();
            ui.label(RichText::new(heading).strong().size(15.0));
        } else if trimmed.is_empty() {
            ui.add_space(4.0);
        } else {
            ui.label(line);
        }
    }
}

/// The keys entered in AI settings, by the names of their environment
/// variables.
pub fn keys(folder: &Path) -> BTreeMap<String, String> {
    std::fs::read_to_string(folder.join(KEYS))
        .ok()
        .and_then(|text| toml::from_str(&text).ok())
        .unwrap_or_default()
}

/// Keeps the key for `env`, or forgets it if `key` is empty.
fn save_key(folder: &Path, env: &str, key: &str) -> std::io::Result<()> {
    let mut keys = keys(folder);
    if key.is_empty() {
        keys.remove(env);
    } else {
        keys.insert(env.to_owned(), key.to_owned());
    }
    let text = toml::to_string(&keys).map_err(std::io::Error::other)?;
    let file = folder.join(KEYS);
    let mut open = std::fs::OpenOptions::new();
    open.write(true).create(true).truncate(true);
    // Only for this user, from the start.
    #[cfg(unix)]
    {
        use std::os::unix::fs::{OpenOptionsExt, PermissionsExt};
        open.mode(0o600);
        // A file from before keeps its own permissions otherwise.
        if file.exists() {
            std::fs::set_permissions(&file, std::fs::Permissions::from_mode(0o600))?;
        }
    }
    open.open(&file)?.write_all(text.as_bytes())
}

/// Gives the keys entered in AI settings to Python, as their environment
/// variables.
pub fn give_keys(command: &mut Command, folder: &Path) {
    for (name, key) in keys(folder) {
        let fine = (name.chars()).all(|c| c.is_ascii_alphanumeric() || c == '_');
        if fine && !name.is_empty() && !key.is_empty() {
            command.env(name, key);
        }
    }
}

/// Keeps the lines of `stream`, and counts when it ends.
fn read(stream: impl Read + Send + 'static, printed: Arc<Mutex<Printed>>, err: bool) {
    std::thread::spawn(move || {
        for line in BufReader::new(stream).lines().map_while(Result::ok) {
            let mut printed = locked(&printed);
            if err {
                printed.err.push(line);
            } else {
                printed.out.push(line);
            }
        }
        locked(&printed).ended += 1;
    });
}

/// The lines that say something.
fn filled(lines: &[String]) -> impl Iterator<Item = &str> {
    lines.iter().map(|l| l.trim()).filter(|l| !l.is_empty())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chat_apps_get_their_settings() {
        let folder = Path::new("data");
        for (app, _) in CHAT_APPS {
            let text = chat_setup(app, folder, "/usr/bin/python3");
            let all: serde_json::Value = serde_json::from_str(&text).unwrap();
            let servers = if app == "VS Code" {
                "servers"
            } else {
                "mcpServers"
            };
            let server = &all[servers]["robo-sim"];
            let file = server["args"][0].as_str().unwrap();
            assert!(file.ends_with("robosim_mcp.py"), "{text}");
            assert_eq!(server["command"], "/usr/bin/python3", "{text}");
        }
    }

    #[test]
    fn the_choice_becomes_options() {
        let claude = Choice::default();
        assert_eq!(claude.args(), ["--provider", "claude"]);
        assert_eq!(claude.label(), "Claude");
        let ollama = Choice {
            provider: "ollama".to_owned(),
            model: "qwen3.5".to_owned(),
            base_url: "http://localhost:11434/v1".to_owned(),
            ..Choice::default()
        };
        let args = [
            "--provider",
            "ollama",
            "--model",
            "qwen3.5",
            "--base-url",
            "http://localhost:11434/v1",
        ];
        assert_eq!(ollama.args(), args);
        let openai = Choice {
            provider: "openai".to_owned(),
            base_url: "http://elsewhere".to_owned(),
            ..Choice::default()
        };
        assert_eq!(openai.args(), ["--provider", "openai"]);
    }
}
