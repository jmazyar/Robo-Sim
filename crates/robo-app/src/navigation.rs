//! The Navigation window, which docks: the scene's places, the steps that the
//! robot carries out, patrols from place to place, and the map that it draws.
//! Each part is a section of [`tab`], so that more can be added there.

use crate::editor::Editor;
use crate::files::write_atomic;
use crate::importer::Importer;
use crate::library::Angles;
use crate::panel::{Files, make_scene};
use crate::session::Session;
use crate::theme::orange;
use crate::voice::Voice;
use crate::{Options, Show, restart};
use bevy::prelude::*;
use bevy_egui::egui;
use egui::{Color32, RichText, Stroke};
use robo_brain::{CELL, State, Workings};
use robo_msgs::{ArmPlanner, DriveMethod, Localization, MapMethod, Planner, RobotConfig, Words};
use robo_sim::scene::Place;
use robo_sim::suite::{Goal, Hand, MAX_WAIT};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

const LISTENS: &str = "The app only listens to the robot now. Let it drive, in the real robot \
                       window, to send it anywhere.";
const EDITING: &str = "Close the scene editor to send the robot.";
const NO_PLACES: &str = "This scene has no places yet. Scene > Scene editor… adds them, with \
                         Marks > Place.";
const LATER: &str = "Go there after what it does now";
const NO_STEPS: &str = "No steps yet. Each goal that the robot is given becomes a step, and \
                        \"then\" adds one after the others.";
const RUN_AGAIN: &str = "Do all the steps again, from the first";
const FORGET: &str = "Stop, and clear the steps. Undo brings them back.";
const UNDO: &str = "Brings these steps back";
const DISMISS: &str = "Forget them for good";
const PATROL: &str = "Goes from place to place, round after round. Tick the stops, and put \
                      them in order.";
const TWO: &str = "Tick two places or more.";
const DONE: &str = "The patrol is done.";
const STOPPED: &str = "The patrol stopped, as the robot was stopped.";
const RESTARTED: &str = "The patrol stopped, as the simulation started again.";
const NO_LASER: &str = "This robot draws no map: it needs a laser scanner, a 3D lidar, or a \
                        depth camera used as a scanner.";
const NO_MAP: &str = "No map yet. It grows from what the laser scanner sees as the robot drives.";
const SAVE_MAP: &str = "In the format of ROS, so that the real robot can start from it and find \
                        where it stands";
const LOAD_MAP: &str = "A map that a ROS robot drew, such as one from slam_toolbox: choose its \
                        .yaml file. It becomes a scene with walls where the map is occupied. Its \
                        .yaml file can also be dropped on the window.";
const MAKE_SCENE: &str = "A new scene whose walls are this map, to practise in the real place. \
                          The simulation then starts in it.";
const CLEAR: &str = "Forget the walls drawn so far. The robot stays where it is, and what its \
                     laser sees now is drawn again at once.";
const METHODS: &str = "How the robot maps, finds where it is and plans its way. A change is \
                       saved in the robot's file, and the simulation starts again.";
const METHODS_REAL: &str = "These come from the robot's file. A known map and a perfect place \
                            work only in the simulation.";
const WORKINGS: &str = "Draws on the map what the methods try: the particle filter's guesses, \
                        the cells a search looked at, the RRT* tree, and the ways DWA imagined. \
                        It costs a little time.";
const START_AGAIN: &str = "The simulation starts again from the beginning, with an empty map. \
                           Key: R";

/// The colours of the map's picture.
const WALL: Color32 = Color32::from_rgb(191, 115, 255);
const PATH: Color32 = Color32::from_rgb(51, 242, 128);
const SPOT: Color32 = Color32::from_rgb(90, 166, 255);
const ROBOT: Color32 = Color32::from_rgb(255, 150, 40);
const TRIED: Color32 = Color32::from_rgba_premultiplied(120, 120, 120, 120);
/// The most cells, branches or guesses drawn of each kind, to stay quick.
const MOST_DRAWN: usize = 2000;

/// The height of the map's picture, in points.
const PICTURE_HEIGHT: f32 = 260.0;
/// How often a growing map is drawn again, at most.
const REDRAW: Duration = Duration::from_millis(500);
/// How often to look whether the map is saved.
const LOOK_AGAIN: Duration = Duration::from_secs(2);
/// How long a patrol waits for the robot to start, in seconds, before it
/// trusts the robot's state.
const SETTLE: f64 = 1.5;

/// What the window remembers between frames.
#[derive(Resource, Default)]
pub struct Navigation {
    patrol: Patrol,
    picture: Option<Picture>,
    saved: Option<Saved>,
    /// The step to add, as chosen in the Steps section.
    new_step: NewStep,
    /// Show what the methods of navigation try.
    workings: bool,
    /// The simulation that was last told about `workings`.
    told: Option<(u32, bool)>,
}

/// A patrol as a project keeps it: the stops by name, in order, those that
/// are not ticked, the wait at each, the rounds, and whether it keeps going.
#[derive(Debug, Default, PartialEq, Deserialize, Serialize)]
#[serde(default)]
pub struct PatrolPlan {
    pub stops: Vec<String>,
    pub off: Vec<String>,
    pub wait: f64,
    pub rounds: u32,
    pub forever: bool,
}

impl Navigation {
    /// The patrol as it is chosen in the window, if it has stops.
    pub fn patrol_plan(&self) -> Option<PatrolPlan> {
        let patrol = &self.patrol;
        if patrol.stops.is_empty() {
            return None;
        }
        let off = (patrol.stops.iter())
            .filter(|(_, on)| !*on)
            .map(|(name, _)| name.clone())
            .collect();
        Some(PatrolPlan {
            stops: patrol.stops.iter().map(|(name, _)| name.clone()).collect(),
            off,
            wait: patrol.wait,
            rounds: patrol.rounds,
            forever: patrol.forever,
        })
    }

    /// Chooses the patrol of a project, or the first one without. A patrol
    /// that runs stops.
    pub fn set_patrol(&mut self, plan: Option<&PatrolPlan>) {
        self.patrol = plan.map(Patrol::of).unwrap_or_default();
    }
}

/// The inside of the Navigation window.
#[allow(clippy::too_many_arguments)] // a system, which gets what it needs
pub fn tab(
    InMut(ui): InMut<egui::Ui>,
    mut nav: ResMut<Navigation>,
    mut session: ResMut<Session>,
    mut options: ResMut<Options>,
    mut show: ResMut<Show>,
    mut files: ResMut<Files>,
    mut importer: ResMut<Importer>,
    editor: Res<Editor>,
    voice: Res<Voice>,
) {
    let nav = &mut *nav;
    let session = &mut *session;
    let angles = files.1.angles;
    if editor.open {
        ui.weak(EDITING);
    } else if !session.can_move() {
        ui.weak(LISTENS);
    }
    ui.add_enabled_ui(!editor.open && session.can_move(), |ui| {
        section(ui, "Places", true, |ui| places(ui, session));
        section(ui, "Steps", true, |ui| {
            steps(ui, session, &mut nav.new_step, voice.things(), angles);
        });
        section(ui, "Patrol", false, |ui| nav.patrol.ui(ui, session));
    });
    if !session.is_arm() {
        let open = std::mem::take(&mut show.open_map).then_some(true);
        egui::CollapsingHeader::new(RichText::new("Map").strong())
            .default_open(true)
            .open(open)
            .show(ui, |ui| {
                map(ui, nav, session, &mut options, &mut files, &mut importer);
            });
    }
    section(ui, "Methods", false, |ui| {
        methods(ui, nav, session, &options);
    });
    tell_workings(nav, session);
}

/// How the robot maps, finds where it is and plans: a choice of each, which
/// is saved in the robot's file.
fn methods(ui: &mut egui::Ui, nav: &mut Navigation, session: &mut Session, options: &Options) {
    let now = session.cfg.navigation;
    let real = session.is_real();
    let arm = session.is_arm();
    ui.weak(if real { METHODS_REAL } else { METHODS });
    let mut chosen = None;
    let free = !real && options.replay.is_none();
    ui.add_enabled_ui(free, |ui| {
        egui::Grid::new("methods").num_columns(2).show(ui, |ui| {
            if arm {
                let new = pick(ui, "Arm planning", now.arm_planner, &ArmPlanner::ALL);
                chosen = new.map(|m| ("arm_planner", m.name()));
                return;
            }
            let new = pick(ui, "Map", now.mapping, &MapMethod::ALL);
            chosen = chosen.or(new.map(|m| ("mapping", m.name())));
            let new = pick(ui, "Finding itself", now.localization, &Localization::ALL);
            chosen = chosen.or(new.map(|m| ("localization", m.name())));
            let new = pick(ui, "Planning", now.planner, &Planner::ALL);
            chosen = chosen.or(new.map(|m| ("planner", m.name())));
            let new = pick(ui, "Driving", now.driving, &DriveMethod::ALL);
            chosen = chosen.or(new.map(|m| ("driving", m.name())));
        });
    });
    if !arm {
        ui.weak(now.mapping.about());
        ui.weak(now.localization.about());
        ui.weak(now.planner.about());
        ui.weak(now.driving.about());
        if !real {
            let show = ui.checkbox(&mut nav.workings, "Show how it works");
            show.on_hover_text(WORKINGS);
        }
    } else {
        ui.weak(now.arm_planner.about());
    }
    if let Some((key, value)) = chosen {
        match set_method(options, key, value) {
            Ok(()) => restart(session, options),
            Err(e) => session.error = Some(format!("{e:#}")),
        }
    }
}

/// A way of doing one part of navigation, as the robot file spells it.
trait Method: Copy + PartialEq {
    fn name(self) -> &'static str;
    fn about(self) -> &'static str;
}

macro_rules! methods {
    ($($kind:ty),*) => {
        $(impl Method for $kind {
            fn name(self) -> &'static str {
                <$kind>::name(self)
            }
            fn about(self) -> &'static str {
                <$kind>::about(self)
            }
        })*
    };
}

methods!(MapMethod, Localization, Planner, DriveMethod, ArmPlanner);

/// One choice of method, in a grid's row. Some when another was chosen.
fn pick<T: Method>(ui: &mut egui::Ui, label: &str, now: T, all: &[T]) -> Option<T> {
    ui.label(label);
    let mut chosen = now;
    egui::ComboBox::from_id_salt(label)
        .selected_text(now.name())
        .show_ui(ui, |ui| {
            for &one in all {
                ui.selectable_value(&mut chosen, one, one.name())
                    .on_hover_text(one.about());
            }
        });
    ui.end_row();
    (chosen != now).then_some(chosen)
}

/// Puts `key = "value"` in the robot file's `[navigation]`.
fn set_method(options: &Options, key: &str, value: &str) -> anyhow::Result<()> {
    let text = std::fs::read_to_string(&options.robot)?;
    let value = format!("{value:?}");
    let text = RobotConfig::change(&text, "navigation", key, &value)?;
    write_atomic(&options.robot, text)?;
    Ok(())
}

/// Tells a new simulation's brain, or the same one after a change, whether
/// to keep what its methods try: only then does it cost time.
fn tell_workings(nav: &mut Navigation, session: &mut Session) {
    let wanted = (session.generation, nav.workings && !session.is_arm());
    if nav.told == Some(wanted) {
        return;
    }
    if let Some((run, _)) = session.for_program() {
        run.brain.show_workings(wanted.1);
    }
    nav.told = Some(wanted);
}

/// One part of the window, which folds away.
fn section(ui: &mut egui::Ui, title: &str, open: bool, add: impl FnOnce(&mut egui::Ui)) {
    egui::CollapsingHeader::new(RichText::new(title).strong())
        .default_open(open)
        .show(ui, add);
}

/// The scene's places. A click sends the robot there; "then" after what it
/// does now.
fn places(ui: &mut egui::Ui, session: &mut Session) {
    if session.places.is_empty() {
        ui.weak(NO_PLACES);
        return;
    }
    let mut chosen = None;
    ui.horizontal_wrapped(|ui| {
        for place in &session.places {
            let go = ui.button(place.name.as_str()).on_hover_text("Go there now");
            if go.clicked() {
                chosen = Some((place.goal(), false));
            }
            let then = ui.small_button("then").on_hover_text(LATER);
            if then.clicked() {
                chosen = Some((place.goal(), true));
            }
            ui.add_space(6.0);
        }
    });
    match chosen {
        Some((goal, true)) => session.then(goal),
        Some((goal, false)) => session.go_to(goal),
        None => {}
    }
}

/// The steps that the robot was given last, to do them again. Each can be
/// removed, and another added: going to a place, waiting, saying words or
/// finding a thing.
fn steps(
    ui: &mut egui::Ui,
    session: &mut Session,
    new: &mut NewStep,
    things: &[String],
    angles: Angles,
) {
    put_aside(ui, session);
    if session.mission.is_empty() {
        ui.weak(NO_STEPS);
    } else {
        let arm = session.is_arm();
        let mut remove = None;
        egui::Grid::new("steps").num_columns(3).show(ui, |ui| {
            for (i, goal) in session.mission.iter().enumerate() {
                ui.label(format!("{}", i + 1));
                ui.label(step_text(goal, arm, angles));
                let button = ui.small_button("✖").on_hover_text("Remove this step");
                if button.clicked() {
                    remove = Some(i);
                }
                ui.end_row();
            }
        });
        if let Some(i) = remove {
            session.remove_step(i);
        }
        ui.horizontal(|ui| {
            if ui.button("Run again").on_hover_text(RUN_AGAIN).clicked() {
                session.run_mission();
            }
            if ui.button("Clear").on_hover_text(FORGET).clicked() {
                session.clear_steps();
            }
        });
    }
    add_step(ui, session, new, things);
}

/// Steps that were cleared, or that a new goal took the place of: why, with
/// Undo to bring them back.
fn put_aside(ui: &mut egui::Ui, session: &mut Session) {
    let Some((old, why)) = &session.put_aside else {
        return;
    };
    let count = match old.len() {
        1 => "1 step was".to_owned(),
        n => format!("{n} steps were"),
    };
    let (mut undo, mut forget) = (false, false);
    ui.horizontal_wrapped(|ui| {
        ui.weak(format!("{count} {why}."));
        undo = ui.small_button("Undo").on_hover_text(UNDO).clicked();
        forget = ui.small_button("✖").on_hover_text(DISMISS).clicked();
    });
    if undo {
        session.bring_back();
    } else if forget {
        session.put_aside = None;
    }
}

/// What the Steps section adds.
#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Place,
    Wait,
    Say,
    Find,
}

impl Kind {
    const ALL: [Kind; 4] = [Kind::Place, Kind::Wait, Kind::Say, Kind::Find];

    fn text(self) -> &'static str {
        match self {
            Kind::Place => "go to",
            Kind::Wait => "wait",
            Kind::Say => "say",
            Kind::Find => "find",
        }
    }
}

/// The step to add, as chosen in the Steps section.
struct NewStep {
    kind: Kind,
    /// The place to go to, in the scene's list.
    place: usize,
    /// How long to wait.
    seconds: f64,
    /// What to say, or the thing to find.
    words: String,
}

impl Default for NewStep {
    fn default() -> Self {
        Self {
            kind: Kind::Place,
            place: 0,
            seconds: 2.0,
            words: String::new(),
        }
    }
}

impl NewStep {
    /// The goal, if what was typed makes one.
    fn goal(&self, places: &[Place]) -> Option<Goal> {
        let words = Words::new(self.words.trim()).ok();
        match self.kind {
            Kind::Place => places.get(self.place).map(Place::goal),
            Kind::Wait => Some(Goal::Wait { wait: self.seconds }),
            Kind::Say => words.map(|say| Goal::Say { say }),
            Kind::Find => words.map(|find| Goal::Find { find }),
        }
    }
}

/// Adds a step after the others: going to a place, waiting, saying words, or
/// turning around until the camera sees a thing. `things`: the scene's.
fn add_step(ui: &mut egui::Ui, session: &mut Session, new: &mut NewStep, things: &[String]) {
    let places = session.places.len();
    if places == 0 && new.kind == Kind::Place {
        new.kind = Kind::Wait;
    }
    new.place = new.place.min(places.saturating_sub(1));
    let mut add = false;
    ui.horizontal_wrapped(|ui| {
        ui.label("Then");
        egui::ComboBox::from_id_salt("step kind")
            .selected_text(new.kind.text())
            .show_ui(ui, |ui| {
                for kind in Kind::ALL {
                    if kind != Kind::Place || places > 0 {
                        ui.selectable_value(&mut new.kind, kind, kind.text());
                    }
                }
            });
        match new.kind {
            Kind::Place => {
                egui::ComboBox::from_id_salt("step place")
                    .selected_text(session.places[new.place].name.as_str())
                    .show_ui(ui, |ui| {
                        for (i, place) in session.places.iter().enumerate() {
                            ui.selectable_value(&mut new.place, i, place.name.as_str());
                        }
                    });
            }
            Kind::Wait => {
                let seconds = egui::DragValue::new(&mut new.seconds)
                    .range(0.1..=MAX_WAIT)
                    .speed(0.1)
                    .suffix(" s");
                ui.add(seconds);
            }
            Kind::Say | Kind::Find => {
                let hint = match new.kind {
                    Kind::Say => "hello",
                    _ => "crate",
                };
                let field = egui::TextEdit::singleline(&mut new.words)
                    .hint_text(hint)
                    .char_limit(Words::MAX)
                    .desired_width(110.0);
                let response = ui.add(field);
                crate::text_menu::menu(&response, true);
                if new.kind == Kind::Find && !things.is_empty() {
                    ui.menu_button("▾", |ui| {
                        for thing in things {
                            if ui.button(thing.as_str()).clicked() {
                                new.words.clone_from(thing);
                                ui.close();
                            }
                        }
                    })
                    .response
                    .on_hover_text("The scene's things");
                }
            }
        }
        let goal = new.goal(&session.places);
        let button = ui.add_enabled(goal.is_some(), egui::Button::new("Add"));
        add = button.on_hover_text(hover(new.kind)).clicked();
    });
    if add && let Some(goal) = new.goal(&session.places) {
        session.then(goal);
    }
}

/// What adding a step of this kind does.
fn hover(kind: Kind) -> &'static str {
    match kind {
        Kind::Place => LATER,
        Kind::Wait => "Stand still this long, after what it does now",
        Kind::Say => "Say the words, after what it does now",
        Kind::Find => {
            "Turn on the spot until the camera sees it, after what it does now. A real robot \
             needs a program to find things."
        }
    }
}

fn step_text(goal: &Goal, arm: bool, angles: Angles) -> String {
    match goal {
        Goal::At([x, y, z]) if arm => format!("Go to {x:.2} {y:.2} {z:.2}"),
        Goal::Line { line: [x, y, z] } => format!("Straight to {x:.2} {y:.2} {z:.2}"),
        Goal::At([x, y, _]) => format!("Go to {x:.1} {y:.1}"),
        Goal::Facing {
            at: [x, y, _],
            heading,
        } => format!("Go to {x:.1} {y:.1}, facing {}", angles.text(*heading)),
        Goal::Hand(Hand::Close) => "Close the gripper".into(),
        Goal::Hand(Hand::Open) => "Open the gripper".into(),
        Goal::Tool { tool } => format!("Use the {tool}"),
        Goal::Wait { wait } => format!("Wait {} s", number(*wait)),
        Goal::Say { say } => format!("Say \"{say}\""),
        Goal::Find { find } => format!("Find {}", with_article(find.as_str())),
    }
}

/// Seconds as short as they go: 2, not 2.0.
fn number(v: f64) -> String {
    let text = format!("{v:.1}");
    text.trim_end_matches(".0").to_owned()
}

/// "a crate" for "crate", and "the crate" as it is.
fn with_article(thing: &str) -> String {
    let words = thing.trim();
    let first = words.split(' ').next().unwrap_or_default();
    if ["a", "an", "the"]
        .iter()
        .any(|a| first.eq_ignore_ascii_case(a))
    {
        return words.to_owned();
    }
    let an = words.starts_with(['a', 'e', 'i', 'o', 'u', 'A', 'E', 'I', 'O', 'U']);
    format!("{} {words}", if an { "an" } else { "a" })
}

/// A patrol's stops and how it goes, as chosen in the window, and the patrol
/// that runs.
struct Patrol {
    /// The scene's places in the order of the patrol, and whether each is a
    /// stop.
    stops: Vec<(String, bool)>,
    /// The session that the places were listed for.
    listed: Option<u32>,
    /// Seconds to wait at each stop.
    wait: f64,
    rounds: u32,
    /// Round after round, until it is stopped.
    forever: bool,
    run: Option<Run>,
    /// Why the last patrol ended.
    ended: Option<String>,
}

impl Default for Patrol {
    fn default() -> Self {
        Self {
            stops: Vec::new(),
            listed: None,
            wait: 0.0,
            rounds: 1,
            forever: false,
            run: None,
            ended: None,
        }
    }
}

impl Patrol {
    /// The patrol that `plan` keeps, with its places listed again when it
    /// shows.
    fn of(plan: &PatrolPlan) -> Self {
        let stops = (plan.stops.iter())
            .map(|name| (name.clone(), !plan.off.contains(name)))
            .collect();
        Self {
            stops,
            wait: plan.wait.clamp(0.0, 600.0),
            rounds: plan.rounds.clamp(1, 1000),
            forever: plan.forever,
            ..Self::default()
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, session: &mut Session) {
        if self.listed != Some(session.generation) {
            self.listed = Some(session.generation);
            list(&mut self.stops, &session.places);
        }
        if self.stops.is_empty() {
            ui.weak(NO_PLACES);
            return;
        }
        ui.weak(PATROL);
        let running = self.run.is_some();
        ui.add_enabled_ui(!running, |ui| self.settings(ui));
        let ticked = self.stops.iter().filter(|(_, on)| *on).count();
        ui.horizontal(|ui| {
            if running {
                if ui.button("Stop").clicked() {
                    session.stop();
                    self.run = None;
                }
            } else {
                let start = ui.add_enabled(ticked >= 2, egui::Button::new("Start"));
                if start.on_disabled_hover_text(TWO).clicked() {
                    self.start(session);
                }
            }
        });
        if let Some(run) = &self.run {
            ui.label(run.status());
        } else if let Some(ended) = &self.ended {
            ui.weak(ended.as_str());
        }
    }

    /// The stops, their order, the wait and the rounds.
    fn settings(&mut self, ui: &mut egui::Ui) {
        let last = self.stops.len() - 1;
        let mut swap = None;
        egui::Grid::new("patrol").num_columns(2).show(ui, |ui| {
            for (i, (name, on)) in self.stops.iter_mut().enumerate() {
                ui.checkbox(on, name.as_str());
                ui.horizontal(|ui| {
                    let up = ui.add_enabled(i > 0, egui::Button::new("⏶").small());
                    if up.on_hover_text("Earlier").clicked() {
                        swap = Some(i - 1);
                    }
                    let down = ui.add_enabled(i < last, egui::Button::new("⏷").small());
                    if down.on_hover_text("Later").clicked() {
                        swap = Some(i);
                    }
                });
                ui.end_row();
            }
        });
        if let Some(i) = swap {
            self.stops.swap(i, i + 1);
        }
        ui.horizontal(|ui| {
            ui.label("Wait at each");
            let wait = egui::DragValue::new(&mut self.wait)
                .range(0.0..=600.0)
                .speed(0.5)
                .suffix(" s");
            ui.add(wait);
        });
        ui.horizontal(|ui| {
            ui.label("Rounds");
            let rounds = egui::DragValue::new(&mut self.rounds).range(1..=1000);
            ui.add_enabled(!self.forever, rounds);
            ui.checkbox(&mut self.forever, "Keep going");
        });
    }

    /// Sends the robot to the first stop, or round all of them.
    fn start(&mut self, session: &mut Session) {
        let stops: Vec<(String, Goal)> = (self.stops.iter())
            .filter(|(_, on)| *on)
            .filter_map(|(name, _)| {
                let place = session.places.iter().find(|p| p.name == *name)?;
                Some((name.clone(), place.goal()))
            })
            .collect();
        let wait = self.wait.max(0.0);
        let Some(leg) = first_leg(stops.len(), wait > 0.0) else {
            return;
        };
        let run = Run {
            stops,
            wait,
            rounds: (!self.forever).then_some(self.rounds),
            leg,
            phase: GOING,
            generation: session.generation,
        };
        run.send(session);
        self.run = Some(run);
        self.ended = None;
    }
}

/// Keeps the order of the places that are still there, and adds new ones as
/// stops at the end.
fn list(stops: &mut Vec<(String, bool)>, places: &[Place]) {
    stops.retain(|(name, _)| places.iter().any(|p| p.name == *name));
    for place in places {
        if !stops.iter().any(|(name, _)| *name == place.name) {
            stops.push((place.name.clone(), true));
        }
    }
}

/// A patrol that runs.
struct Run {
    /// The stops, by name, as they were when it started.
    stops: Vec<(String, Goal)>,
    /// Seconds to wait at each.
    wait: f64,
    /// None to go on until it is stopped.
    rounds: Option<u32>,
    leg: Leg,
    phase: Phase,
    /// The session that it runs in.
    generation: u32,
}

enum Phase {
    /// On the way: whether the robot was seen moving, and for how many
    /// seconds it has not been.
    Going { moved: bool, still: f64 },
    /// At a stop, for this many seconds more.
    Waiting(f64),
}

const GOING: Phase = Phase::Going {
    moved: false,
    still: 0.0,
};

/// What a patrol does next.
enum Next {
    Stay,
    Arrived,
    Leg,
    End(String),
}

impl Run {
    /// Gives the robot the stops of this leg, instead of what it does now.
    /// The steps stay as they are.
    fn send(&self, session: &mut Session) {
        let leg = &self.stops[self.leg.from..self.leg.to];
        let goals: Vec<Goal> = leg.iter().map(|(_, goal)| *goal).collect();
        session.run_goals(&goals);
    }

    /// Follows the robot for `dt` seconds. Returns why the patrol ended, if
    /// it did.
    fn follow(&mut self, session: &mut Session, dt: f64) -> Option<String> {
        if session.generation != self.generation {
            return Some(RESTARTED.into());
        }
        let state = session.view.state;
        let next = match &mut self.phase {
            Phase::Waiting(left) => {
                *left -= dt;
                if *left > 0.0 { Next::Stay } else { Next::Leg }
            }
            Phase::Going { moved, still } => {
                if state == State::Moving {
                    *moved = true;
                    *still = 0.0;
                } else {
                    *still += dt;
                }
                // A goal is not taken at once, and a robot that is there
                // already may never be seen moving.
                let settled = *moved || *still > SETTLE;
                match state {
                    State::Blocked if settled => {
                        let name = &self.stops[self.leg.from].0;
                        Next::End(format!("The patrol stopped: there is no way to {name}."))
                    }
                    State::Idle if settled => Next::End(STOPPED.into()),
                    State::Reached if settled && !session.has_later() => Next::Arrived,
                    _ => Next::Stay,
                }
            }
        };
        match next {
            Next::Stay => None,
            Next::End(why) => Some(why),
            Next::Arrived if self.wait > 0.0 => {
                self.phase = Phase::Waiting(self.wait);
                None
            }
            Next::Arrived | Next::Leg => {
                let stops = self.stops.len();
                let Some(leg) = next_leg(self.leg, stops, self.wait > 0.0, self.rounds) else {
                    return Some(DONE.into());
                };
                self.leg = leg;
                self.phase = GOING;
                self.send(session);
                None
            }
        }
    }

    /// Which round it is in, and where it goes.
    fn status(&self) -> String {
        let round = match self.rounds {
            Some(n) => format!("Round {} of {n}", self.leg.round),
            None => format!("Round {}", self.leg.round),
        };
        let name = &self.stops[self.leg.from].0;
        match self.phase {
            Phase::Waiting(left) => format!("{round}: waiting {left:.0} s at {name}"),
            _ if self.leg.to - self.leg.from == 1 => format!("{round}: going to {name}"),
            _ => format!("{round}: going round"),
        }
    }
}

/// A part of a patrol: the stops from `from` up to `to`, in a round that
/// counts from 1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Leg {
    round: u32,
    from: usize,
    to: usize,
}

/// The first leg of a patrol of `stops` stops. Where it waits, each stop is a
/// leg of its own; otherwise a leg is a whole round.
fn first_leg(stops: usize, wait: bool) -> Option<Leg> {
    (stops > 0).then_some(Leg {
        round: 1,
        from: 0,
        to: if wait { 1 } else { stops },
    })
}

/// The leg after `leg`, or None when the last round is done. `rounds` is
/// None to go round for ever.
fn next_leg(leg: Leg, stops: usize, wait: bool, rounds: Option<u32>) -> Option<Leg> {
    if leg.to < stops {
        return Some(Leg {
            round: leg.round,
            from: leg.to,
            to: if wait { leg.to + 1 } else { stops },
        });
    }
    let more = rounds.is_none_or(|n| leg.round < n);
    let first = first_leg(stops, wait)?;
    more.then_some(Leg {
        round: leg.round + 1,
        ..first
    })
}

/// Leads the robot from stop to stop of a patrol. It does nothing while no
/// patrol runs, or while the simulation is paused.
pub fn patrol(mut nav: ResMut<Navigation>, mut session: ResMut<Session>, time: Res<Time<Real>>) {
    if nav.patrol.run.is_none() || session.paused {
        return;
    }
    let mut dt = time.delta_secs_f64();
    if !session.is_real() {
        dt *= session.pace;
    }
    let patrol = &mut nav.patrol;
    let Some(run) = &mut patrol.run else {
        return;
    };
    if let Some(why) = run.follow(&mut session, dt) {
        patrol.ended = Some(why);
        patrol.run = None;
    }
}

/// Whether the map for the scene is saved, as last looked up.
struct Saved {
    file: PathBuf,
    there: bool,
    at: Instant,
}

/// Whether `file` is there. The disk is asked every few seconds at most.
fn is_saved(saved: &mut Option<Saved>, file: &Path) -> bool {
    let fresh = saved.as_ref();
    let fresh = fresh.filter(|s| s.file == file && s.at.elapsed() < LOOK_AGAIN);
    if let Some(known) = fresh {
        return known.there;
    }
    let there = file.exists();
    *saved = Some(Saved {
        file: file.to_path_buf(),
        there,
        at: Instant::now(),
    });
    there
}

/// Saves, loads and clears the map, makes a scene of it, and shows it from
/// above.
fn map(
    ui: &mut egui::Ui,
    nav: &mut Navigation,
    session: &mut Session,
    options: &mut Options,
    files: &mut Files,
    importer: &mut Importer,
) {
    if session.cfg.lidar().is_none() {
        ui.weak(NO_LASER);
        return;
    }
    if let Some(real) = session.real_robot() {
        let topic = &session.cfg.topics.map;
        match real.robot_map {
            Some(true) => {
                ui.label(format!(
                    "This is the robot's own map, from '{topic}'. It changes when the robot's \
                     map does."
                ));
            }
            Some(false) => {
                let text = "The robot's map has arrived. It is shown once the robot says where \
                            it is on it.";
                ui.colored_label(orange(), text);
            }
            None if !topic.is_empty() => {
                ui.weak(format!("Waiting for the robot's own map, on '{topic}'."));
            }
            None => {}
        }
    }
    let file = options.map_file();
    let there = is_saved(&mut nav.saved, &file);
    let drawn = !session.view.map.is_empty();
    ui.horizontal_wrapped(|ui| {
        let save = ui.add_enabled(drawn, egui::Button::new("Save map"));
        if save
            .on_hover_text(SAVE_MAP)
            .on_disabled_hover_text(NO_MAP)
            .clicked()
        {
            session.save_map(file.clone());
            nav.saved = None;
        }
        let load = ui.button("Load a ROS map…");
        if load.on_hover_text(LOAD_MAP).clicked() {
            importer.find_map();
        }
    });
    let make = egui::Button::new("Make a practice scene from this map");
    let make = ui.add_enabled(drawn || there, make);
    if make
        .on_hover_text(MAKE_SCENE)
        .on_disabled_hover_text(NO_MAP)
        .clicked()
    {
        make_scene(session, options, files);
    }
    if !session.is_real() {
        ui.horizontal_wrapped(|ui| {
            let clear = ui.add_enabled(drawn, egui::Button::new("Clear the map"));
            if clear.on_hover_text(CLEAR).clicked() {
                session.clear_map();
            }
            let again = ui.button("Start again");
            if again.on_hover_text(START_AGAIN).clicked() {
                restart(session, options);
            }
        });
    }
    if there {
        ui.weak(format!("Saved map: {}", file.display()));
    }
    map_picture(ui, &mut nav.picture, session);
}

/// The map seen from above, kept until the map or its room changes.
struct Picture {
    /// The map that it shows.
    map: Arc<Vec<[f64; 2]>>,
    /// Where it is drawn, in points.
    rect: egui::Rect,
    built: Instant,
    /// The middle of the floor that it shows, in metres.
    middle: [f64; 2],
    /// Points per metre.
    scale: f32,
    /// The walls, as one mesh.
    walls: egui::Shape,
}

impl Picture {
    /// Fits `map` into `rect`, with a metre to spare around it.
    fn new(map: Arc<Vec<[f64; 2]>>, rect: egui::Rect, built: Instant) -> Self {
        let (mut low, mut high) = ([f64::MAX; 2], [f64::MIN; 2]);
        for &[x, y] in map.iter() {
            low = [low[0].min(x), low[1].min(y)];
            high = [high[0].max(x), high[1].max(y)];
        }
        if map.is_empty() {
            (low, high) = ([0.0; 2], [0.0; 2]);
        }
        let size = [high[0] - low[0] + 2.0, high[1] - low[1] + 2.0];
        let fit = |room: f32, metres: f64| room / metres as f32;
        let scale = fit(rect.width(), size[0]).min(fit(rect.height(), size[1]));
        let middle = [(low[0] + high[0]) / 2.0, (low[1] + high[1]) / 2.0];
        let mut picture = Self {
            map,
            rect,
            built,
            middle,
            scale,
            walls: egui::Shape::Noop,
        };
        let side = (CELL as f32 * scale).max(1.5);
        let mut mesh = egui::Mesh::default();
        for p in picture.map.iter() {
            let cell = egui::Rect::from_center_size(picture.at(*p), egui::vec2(side, side));
            mesh.add_colored_rect(cell, WALL);
        }
        picture.walls = egui::Shape::mesh(mesh);
        picture
    }

    /// Where the point `[x, y]` of the floor is drawn, with x to the right
    /// and y up.
    fn at(&self, [x, y]: [f64; 2]) -> egui::Pos2 {
        let dx = (x - self.middle[0]) as f32 * self.scale;
        let dy = (y - self.middle[1]) as f32 * self.scale;
        self.rect.center() + egui::vec2(dx, -dy)
    }
}

/// The map that a picture shows, where, and when it was made.
type Shown<'a> = (&'a Arc<Vec<[f64; 2]>>, egui::Rect, Instant);

/// Whether the picture must be made again: the map is another one, or the
/// room for it changed. A map that grows is drawn again twice a second at
/// most, and one that was cleared at once. `kept` is the map that the picture
/// shows, where, and when it was made.
fn stale(
    kept: Option<Shown<'_>>,
    map: &Arc<Vec<[f64; 2]>>,
    rect: egui::Rect,
    now: Instant,
) -> bool {
    let Some((shown, room, built)) = kept else {
        return true;
    };
    if room != rect {
        return true;
    }
    if Arc::ptr_eq(shown, map) {
        return false;
    }
    map.is_empty() || now.saturating_duration_since(built) >= REDRAW
}

/// The map from above, with the robot, the way it plans to go, its goal and
/// the places. Only the robot and its way are drawn anew each frame.
fn map_picture(ui: &mut egui::Ui, kept: &mut Option<Picture>, session: &Session) {
    let map = &session.view.map;
    if map.is_empty() {
        *kept = None;
        ui.weak(NO_MAP);
        return;
    }
    let width = ui.available_width().max(120.0);
    let size = egui::vec2(width, PICTURE_HEIGHT);
    let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
    if !ui.is_rect_visible(rect) {
        return;
    }
    let now = Instant::now();
    let shown = kept.as_ref().map(|p| (&p.map, p.rect, p.built));
    if stale(shown, map, rect, now) {
        *kept = Some(Picture::new(map.clone(), rect, now));
    }
    let Some(picture) = kept.as_ref() else {
        return;
    };
    let painter = ui.painter_at(rect);
    let round = egui::CornerRadius::same(4);
    painter.rect_filled(rect, round, ui.visuals().extreme_bg_color);
    painter.add(picture.walls.clone());
    let flat = |p: &[f64; 3]| picture.at([p[0], p[1]]);
    for pair in session.view.path.windows(2) {
        let line = [flat(&pair[0]), flat(&pair[1])];
        painter.line_segment(line, Stroke::new(2.0, PATH));
    }
    for place in &session.places {
        let at = picture.at([f64::from(place.at[0]), f64::from(place.at[1])]);
        painter.circle_filled(at, 3.5, SPOT);
    }
    if let Some(workings) = &session.view.workings {
        draw_workings(&painter, picture, workings);
    }
    if let Some(goal) = session.goal {
        painter.circle_stroke(flat(&goal.position), 6.0, Stroke::new(1.5, PATH));
    }
    if let Some(pose) = session.pose() {
        let at = flat(&pose.position);
        let (sin, cos) = (pose.yaw() as f32).sin_cos();
        painter.circle_filled(at, 5.0, ROBOT);
        let ahead = at + egui::vec2(cos, -sin) * 12.0;
        painter.line_segment([at, ahead], Stroke::new(2.0, ROBOT));
    }
}

/// What the methods of navigation tried, under the path: at most
/// `MOST_DRAWN` of each kind, spread over all of them.
fn draw_workings(painter: &egui::Painter, picture: &Picture, w: &Workings) {
    let every = |n: usize| n.div_ceil(MOST_DRAWN).max(1);
    for cell in w.expanded.iter().step_by(every(w.expanded.len())) {
        painter.circle_filled(picture.at(*cell), 1.0, TRIED);
    }
    let thin = Stroke::new(1.0, TRIED);
    for [from, to] in w.tree.iter().step_by(every(w.tree.len())) {
        painter.line_segment([picture.at(*from), picture.at(*to)], thin);
    }
    for (i, way) in w.trajectories.iter().enumerate() {
        let picked = w.chosen == Some(i);
        let stroke = if picked {
            Stroke::new(2.0, ROBOT)
        } else {
            thin
        };
        for pair in way.windows(2) {
            painter.line_segment([picture.at(pair[0]), picture.at(pair[1])], stroke);
        }
    }
    for p in w.particles.iter().step_by(every(w.particles.len())) {
        painter.circle_filled(picture.at([p[0], p[1]]), 1.5, SPOT);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn patrols_go_round_in_order() {
        // Without waiting, a leg is a whole round.
        let first = first_leg(3, false).unwrap();
        assert_eq!(first.from..first.to, 0..3);
        let second = next_leg(first, 3, false, Some(2)).unwrap();
        assert_eq!((second.round, second.from, second.to), (2, 0, 3));
        assert_eq!(next_leg(second, 3, false, Some(2)), None);
        assert_eq!(first_leg(0, false), None);
        // Waiting at each stop, one stop at a time, round after round.
        let mut leg = first_leg(3, true).unwrap();
        let mut seen = vec![(leg.round, leg.from, leg.to)];
        for _ in 0..4 {
            leg = next_leg(leg, 3, true, None).unwrap();
            seen.push((leg.round, leg.from, leg.to));
        }
        let expected = [(1, 0, 1), (1, 1, 2), (1, 2, 3), (2, 0, 1), (2, 1, 2)];
        assert_eq!(seen, expected);
        let last = Leg {
            round: 2,
            from: 2,
            to: 3,
        };
        assert_eq!(next_leg(last, 3, true, Some(2)), None);
    }

    #[test]
    fn patrol_stops_follow_the_places() {
        let place = |name: &str| Place {
            name: name.into(),
            at: [0.0; 3],
            heading: None,
        };
        let mut stops = vec![("b".to_owned(), false), ("gone".to_owned(), true)];
        list(&mut stops, &[place("a"), place("b")]);
        assert_eq!(stops, [("b".to_owned(), false), ("a".to_owned(), true)]);
    }

    #[test]
    fn a_patrol_is_kept_as_it_was_chosen() {
        let mut nav = Navigation::default();
        assert_eq!(nav.patrol_plan(), None, "no stops yet");
        let plan = PatrolPlan {
            stops: vec!["b".into(), "a".into(), "c".into()],
            off: vec!["a".into()],
            wait: 5.0,
            rounds: 0,
            forever: true,
        };
        nav.set_patrol(Some(&plan));
        let ticked: Vec<bool> = nav.patrol.stops.iter().map(|(_, on)| *on).collect();
        assert_eq!(ticked, [true, false, true]);
        let kept = nav.patrol_plan().unwrap();
        assert_eq!(kept.rounds, 1, "one round at least");
        assert_eq!((kept.stops, kept.off), (plan.stops, plan.off));
        nav.set_patrol(None);
        assert_eq!(nav.patrol_plan(), None);
    }

    #[test]
    fn the_map_picture_is_made_again_only_when_needed() {
        let map = Arc::new(vec![[1.0, 2.0]]);
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(200.0, 100.0));
        let built = Instant::now();
        let (soon, later) = (built + Duration::from_millis(100), built + REDRAW);
        let kept = Some((&map, rect, built));
        assert!(stale(None, &map, rect, soon));
        assert!(!stale(kept, &map, rect, later), "the same map");
        let grown = Arc::new(vec![[1.0, 2.0], [3.0, 4.0]]);
        assert!(!stale(kept, &grown, rect, soon), "twice a second at most");
        assert!(stale(kept, &grown, rect, later));
        let moved = rect.translate(egui::vec2(0.0, 30.0));
        assert!(stale(kept, &map, moved, soon));
        assert!(stale(kept, &Arc::new(Vec::new()), rect, soon), "cleared");
        let picture = Picture::new(grown.clone(), rect, built);
        assert!(grown.iter().all(|p| rect.contains(picture.at(*p))));
    }
}
