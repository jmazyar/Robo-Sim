//! The route: stops, which are spots marked on the map or the scene's named
//! places, with what the robot does at each, such as finding a thing, moving
//! its arm or taking a photo, round after round. It is the Route tab of the
//! Navigation window; its spots also show in the 3D view, where the toolbar's
//! Mark spots adds them. Photos are saved in captures, one folder per run.

use crate::Options;
use crate::editor::Editor;
use crate::first_move::{self, FirstMove, Gate, Leave};
use crate::library::Angles;
use crate::navigation::Walls;
use crate::panel::Files;
use crate::runs::Runs;
use crate::session::Session;
use crate::theme::{green, orange, red};
use crate::view::to_bevy;
use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use bevy_egui::{EguiContexts, egui};
use egui::{Align2, Color32, FontId, RichText, Stroke};
use robo_brain::{CELL, State};
use robo_msgs::{Camera, Cameras, Pose, RobotConfig, RobotKind, Skin, Step, ToolName, Words};
use robo_sim::scene::{MAIN, Place};
use robo_sim::suite::{Goal, Hand, MAX_WAIT, Posture};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f32::consts::FRAC_PI_2;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const ABOUT: &str = "A route is a list of stops: spots that you mark on the map, or the scene's \
                     places. At each stop the robot can do things, such as find a thing, move \
                     its arm or take a photo. Then it goes on to the next stop.";
const ABOUT_ARM: &str = "A route for an arm: each stop is a list of things to do, such as \
                         moving to a saved pose, gripping or taking a photo.";
const MARK_HINT: &str = "Click on the map to add a spot. Drag from it to set the way the robot \
                         faces there. Drag a spot to move it, right-click it to remove it.";
const NO_STOPS: &str = "No stops yet. Click on the map, choose a place, or use Mark spots in \
                        the 3D view's toolbar.";
const NO_STOPS_ARM: &str = "No stops yet. Add one, then choose what the arm does there.";
const ADD_PLACE: &str = "Add this place as the next stop";
const MARK_PLACE: &str = "Opens the scene editor, where Marks > Place adds a place with a name. \
                          Save the scene there to keep it.";
const SPOT_HERE: &str = "A spot where the robot stands now, facing the way it faces";
const HERE: &str = "A stop where the robot does not move: it only does what you list there";
const KEEP: &str = "Give this spot a name, as a place of the scene. The scene editor opens \
                    with it, to save the scene.";
const START: &str = "The robot goes from stop to stop, and does what is listed at each";
const STOP: &str = "Stops the robot and the route";
const NOTHING: &str = "Add stops first.";
const NAME_FIRST: &str = "Give it a name first.";
const ROUNDS_FIRST: &str = "Choose rounds first.";
const LISTENS: &str = "The app only listens to the robot now. Let it drive, in the real robot \
                       window, to run a route.";
const FOREVER: &str = "Round after round, until you press Stop";
const DONE: &str = "The route is done.";
const STOPPED: &str = "The route was stopped.";
const TAKEN_OVER: &str = "The route stopped, as the robot was stopped or given something else \
                          to do.";
const FAILED: &str = "The route stopped, as a step could not be done.";
const RESTARTED: &str = "The route stopped, as the simulation started again.";
const NOT_SENT: &str = "The robot did not take the route's steps.";
const NOT_ALLOWED: &str = "The route did not start: you chose Don't allow.";
/// What the question before the first move of a real robot calls a route.
const ROUTE_WHO: &str = "The route";
/// What a route does while that question waits.
const WAITING: &str = "Waiting for you to allow the real robot to move";
const CLOSED: &str = "The route stopped, as a project was opened.";
const RUNS: &str = "Stop the route first.";
const OUTSIDE: &str = "That is outside the scene.";
const MARKING: &str = "In the scene editor, Marks > Place adds a place. Save the scene to keep \
                       it.";
const GO_NEAR: &str = "Once it found the thing, the robot goes up to it and stops this far in \
                       front of it, facing it";
const BODY: &str = "The robot's 3D model moves its joints, such as arms and legs, to a pose \
                    that was saved. A real robot is not moved by it.";
const NEW_POSE: &str = "Opens the Poses window: move the robot's joints there, and save the \
                        pose with a name";
const POSES: &str = "The robot moves its joints to a pose that was saved. A pose of the body \
                     moves only the 3D model, not a real robot; an arm's pose moves the arm.";
const IN_SCENE: &str = "In the scene, in metres, as the 3D view's grid has it: z is up";
const LINE: &str = "The arm's tool goes there along a straight line, pointing down. x, y and z \
                    are in the scene, in metres, as the 3D view's grid has them, with z up. \
                    The line starts where the tool is then.";
/// A tool that points straight down: x, y, z and w.
const DOWN: [f64; 4] = [0.0, 1.0, 0.0, 0.0];
const MAKERS: &str = "The command that the robot's maker gives it, sent through its connection";

/// Where photos go, in the data folder.
const CAPTURES: &str = "captures";
/// The height of the map's picture, in points.
const PICTURE_HEIGHT: f32 = 260.0;
/// How often a growing map is drawn again, at most.
const REDRAW: Duration = Duration::from_millis(500);
/// How near the mouse must be to a spot, in points, to take it.
const NEAR: f32 = 10.0;
/// How far the mouse must be dragged, in points, to set a way to face.
const TURN_DRAG: f32 = 8.0;
/// How long, in seconds, the robot must be seen still after it took its last
/// step, before the round counts as done.
const SETTLE: f64 = 1.5;
/// How far in front of a thing that was found the robot stops, in metres:
/// at first, and at least and at most.
const APPROACH: f64 = 2.0;
/// How far behind a thing that it follows the robot stays, in metres, and
/// how often it looks for the thing and goes up to it again.
const FOLLOW_GAP: f64 = 1.5;
const FOLLOW_ROUNDS: usize = 60;
const FOLLOW: &str = "The robot looks for the nearest thing with this name, such as a walking \
                      person, and goes up to it, stopping 1.5 m behind it, again and again: \
                      at least half a minute, until it loses it or you press Stop. In a \
                      simulation; a real robot needs a program with a detector for it.";
const NEAREST: f64 = 0.3;
const FARTHEST: f64 = 10.0;
/// How far the lines of a stop are set in, in points.
const INDENT: f32 = 18.0;

/// The colours of the map's picture.
const PATH: Color32 = Color32::from_rgb(51, 242, 128);
const PLACE: Color32 = Color32::from_rgb(90, 166, 255);
const ROBOT: Color32 = Color32::from_rgb(255, 150, 40);
const SPOT: Color32 = Color32::from_rgb(255, 196, 60);

/// The mark on a thing that a route found, in the 3D view: a ring on the
/// floor around it, this wide in metres, and an arrow down to it from
/// above, with its name over the arrow.
const FOUND_RING: f32 = 0.5;
const ARROW_FROM: f32 = 0.9;
const ARROW_TO: f32 = 0.3;
const FOUND: [u8; 3] = [51, 255, 102];

/// What the robot does at a stop, after it arrives.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(try_from = "SavedAction", into = "SavedAction")]
pub enum Action {
    /// A walking robot sits down, by its maker's command.
    Sit,
    Stand,
    /// The robot's 3D model takes the body pose of this name.
    Body(String),
    /// The arm goes to this pose: "home", or one that was saved.
    Arm(String),
    /// A photo with the cameras of these names. None: every connected one.
    Photo(Vec<String>),
    /// Stands still for this many seconds.
    Wait(f64),
    Say(String),
    /// The tool on, so that a gripper closes, or off, so that it lets go.
    Grip(bool),
    /// Fits the arm with the tool of this name.
    Tool(String),
    /// Turns until the camera sees a thing with this name. Then, with a
    /// distance, it goes up to the thing and stops that many metres in front
    /// of it.
    Find(String, Option<f64>),
    /// Follows the nearest thing with this name, such as a walking person:
    /// finds it and goes up to it, `FOLLOW_GAP` metres behind it, again and
    /// again.
    Follow(String),
    /// The tool of an arm goes to this point along a straight line, pointing
    /// down: x, y and z in the scene, in metres, as the 3D view's grid has
    /// them, z up. The arm by its name: empty for the first.
    Line([f64; 3], String),
}

/// An action as a project file has it: `do`, and what it needs.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, Serialize)]
#[serde(default)]
pub struct SavedAction {
    #[serde(rename = "do")]
    what: String,
    /// The pose, the tool, the words to say, or the thing to find.
    #[serde(skip_serializing_if = "String::is_empty")]
    name: String,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    cameras: Vec<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    seconds: Option<f64>,
    /// For a thing to find: then go up to it, stopping this many metres in
    /// front of it.
    #[serde(skip_serializing_if = "Option::is_none")]
    distance: Option<f64>,
    /// For a straight line of a tool: the point that it goes to, x, y and z
    /// in the scene, in metres.
    #[serde(skip_serializing_if = "Option::is_none")]
    at: Option<[f64; 3]>,
    /// For a straight line of a tool: the arm, by its name. Empty for the
    /// first.
    #[serde(skip_serializing_if = "String::is_empty")]
    arm: String,
}

impl From<Action> for SavedAction {
    fn from(action: Action) -> Self {
        let named = |what: &str, name: String| SavedAction {
            what: what.to_owned(),
            name,
            ..SavedAction::default()
        };
        match action {
            Action::Sit => named("sit", String::new()),
            Action::Stand => named("stand", String::new()),
            Action::Body(pose) => named("body", pose),
            Action::Arm(pose) => named("arm", pose),
            Action::Photo(cameras) => SavedAction {
                cameras,
                ..named("photo", String::new())
            },
            Action::Wait(seconds) => SavedAction {
                seconds: Some(seconds),
                ..named("wait", String::new())
            },
            Action::Say(words) => named("say", words),
            Action::Grip(true) => named("grip", String::new()),
            Action::Grip(false) => named("let go", String::new()),
            Action::Tool(tool) => named("tool", tool),
            Action::Find(thing, distance) => SavedAction {
                distance,
                ..named("find", thing)
            },
            Action::Follow(thing) => named("follow", thing),
            Action::Line(at, arm) => SavedAction {
                at: Some(at),
                arm,
                ..named("line", String::new())
            },
        }
    }
}

impl TryFrom<SavedAction> for Action {
    type Error = String;

    fn try_from(saved: SavedAction) -> Result<Self, String> {
        Ok(match saved.what.as_str() {
            "sit" => Action::Sit,
            "stand" => Action::Stand,
            "body" => Action::Body(saved.name),
            "arm" => Action::Arm(saved.name),
            "photo" => Action::Photo(saved.cameras),
            "wait" => Action::Wait(saved.seconds.unwrap_or(1.0)),
            "say" => Action::Say(saved.name),
            "grip" => Action::Grip(true),
            "let go" => Action::Grip(false),
            "tool" => Action::Tool(saved.name),
            "find" => Action::Find(saved.name, saved.distance),
            "follow" => Action::Follow(saved.name),
            "line" => match saved.at {
                Some(at) => Action::Line(at, saved.arm),
                None => return Err("a route's straight line has no point, `at`".into()),
            },
            other => return Err(format!("a route's action is '{other}', which is unknown")),
        })
    }
}

/// One stop of a route: a spot, with `at`, a place of the scene, with
/// `place`, or neither, where the robot is then. Then what it does there. A
/// spot kept as a place has both: its spot is used while the scene has no
/// place of that name, as until the scene is saved.
#[derive(Clone, Debug, Default, PartialEq, Deserialize, Serialize)]
#[serde(default)]
pub struct Stop {
    /// A spot on the floor: x, y and z.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub at: Option<[f64; 3]>,
    /// For a spot: the way to face there, in degrees. None for any.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub heading: Option<f64>,
    /// A named place of the scene, instead of a spot or before it.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub place: String,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub actions: Vec<Action>,
}

/// Where a stop is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Where<'a> {
    /// x, y and z, and the way to face there in degrees, if any.
    Spot([f64; 3], Option<f64>),
    Place(&'a str),
    /// Where the robot is then: it does not move.
    Here,
}

impl Stop {
    pub fn spot(at: [f64; 3], heading: Option<f64>) -> Self {
        Self {
            at: Some(at),
            heading,
            ..Self::default()
        }
    }

    pub fn place(name: &str) -> Self {
        Self {
            place: name.to_owned(),
            ..Self::default()
        }
    }

    /// Makes this spot a place of the scene with this name, keeping the spot
    /// for while the scene has no such place.
    pub fn keep_as(&mut self, name: &str) {
        self.place = name.to_owned();
    }

    pub fn place_of(&self) -> Where<'_> {
        match self.at {
            _ if !self.place.is_empty() => Where::Place(&self.place),
            Some(at) => Where::Spot(at, self.heading),
            None => Where::Here,
        }
    }
}

/// A route as a project keeps it: how often it runs, and its stops.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(default)]
pub struct RoutePlan {
    /// How many rounds, unless it keeps going.
    pub rounds: u32,
    /// Round after round, until it is stopped.
    pub forever: bool,
    pub stops: Vec<Stop>,
}

impl Default for RoutePlan {
    fn default() -> Self {
        Self {
            rounds: 1,
            forever: false,
            stops: Vec::new(),
        }
    }
}

/// A stop that shows on the map and in the 3D view.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mark {
    /// Its place in the route.
    pub stop: usize,
    /// x, y and z.
    pub at: [f64; 3],
    /// The way to face there, in degrees.
    pub heading: Option<f64>,
    /// For a spot, its number: 1 for "Spot 1".
    pub spot: Option<usize>,
}

impl RoutePlan {
    pub fn is_empty(&self) -> bool {
        self.stops.is_empty()
    }

    /// The route that an old patrol makes: its ticked places in order,
    /// waiting at each.
    pub fn from_patrol(
        stops: &[String],
        off: &[String],
        wait: f64,
        rounds: u32,
        forever: bool,
    ) -> Self {
        let ticked = stops.iter().filter(|name| !off.contains(name));
        let waits = (wait > 0.0).then_some(Action::Wait(wait));
        let stops = ticked
            .map(|name| Stop {
                actions: waits.clone().into_iter().collect(),
                ..Stop::place(name)
            })
            .collect();
        Self {
            rounds: rounds.clamp(1, 1000),
            forever,
            stops,
        }
    }

    /// The route that old steps make: a place to go becomes a spot, and the
    /// steps after it what is done there. A straight line of a tool is done
    /// there too. An arm's moves to a point are left out: their number is
    /// returned too.
    pub fn from_goals(goals: &[Goal], arm: bool) -> (Self, usize) {
        let mut plan = Self::default();
        let mut left_out = 0;
        for goal in goals {
            let action = match *goal {
                Goal::At(at) if !arm => {
                    plan.stops.push(Stop::spot(at, None));
                    continue;
                }
                Goal::Facing { at, heading } if !arm => {
                    plan.stops.push(Stop::spot(at, Some(heading)));
                    continue;
                }
                Goal::At(_) | Goal::Facing { .. } => {
                    left_out += 1;
                    continue;
                }
                Goal::Line { line, arm: which } => {
                    let which = which.map(|a| a.to_string()).unwrap_or_default();
                    Action::Line(line, which)
                }
                Goal::Hand(hand) => Action::Grip(matches!(hand, Hand::Close)),
                Goal::Tool { tool } => Action::Tool(tool.to_string()),
                Goal::Wait { wait } => Action::Wait(wait),
                Goal::Say { say } => Action::Say(say.to_string()),
                Goal::Find { find } => Action::Find(find.to_string(), None),
                Goal::Approach { approach, distance } => {
                    Action::Find(approach.to_string(), Some(distance))
                }
                Goal::Body { body } => Action::Body(body.to_string()),
                Goal::Posture(Posture::Sit) => Action::Sit,
                Goal::Posture(Posture::Stand) => Action::Stand,
                Goal::Pose { pose } => Action::Arm(pose.to_string()),
            };
            if plan.stops.is_empty() {
                plan.stops.push(Stop::default());
            }
            if let Some(last) = plan.stops.last_mut() {
                last.actions.push(action);
            }
        }
        (plan, left_out)
    }

    /// The stops that have a place on the floor, in order: spots, and the
    /// places of the scene that are there.
    pub fn marks<'a>(&'a self, places: &'a [Place]) -> impl Iterator<Item = Mark> + 'a {
        let mut spots = 0;
        let stops = self.stops.iter().enumerate();
        stops.filter_map(move |(stop, s)| match s.place_of() {
            Where::Spot(at, heading) => {
                spots += 1;
                Some(Mark {
                    stop,
                    at,
                    heading,
                    spot: Some(spots),
                })
            }
            Where::Place(name) => {
                let place = places.iter().find(|p| p.name == name);
                let (at, heading) = match place {
                    Some(p) => (p.at.map(f64::from), p.heading.map(f64::from)),
                    None => (s.at?, s.heading),
                };
                Some(Mark {
                    stop,
                    at,
                    heading,
                    spot: None,
                })
            }
            Where::Here => None,
        })
    }
}

/// What each stop is called, in order: "Spot 1", "Spot 2"… by the order of
/// the spots, a place by its name, and a stop where the robot does not move
/// "Stop 3", by its place in the route.
pub fn stop_names(stops: &[Stop]) -> Vec<String> {
    let mut spots = 0;
    let named = stops.iter().enumerate();
    named
        .map(|(i, stop)| match stop.place_of() {
            Where::Spot(..) => {
                spots += 1;
                format!("Spot {spots}")
            }
            Where::Place(name) => name.to_owned(),
            Where::Here => format!("Stop {}", i + 1),
        })
        .collect()
}

/// The steps of a round, each with the stop that it is for.
pub type Planned = Vec<(usize, Step)>;

/// The steps of one round: going to each stop, then what is done there. Or
/// why the route cannot run.
pub fn round_steps(stops: &[Stop], places: &[Place], cfg: &RobotConfig) -> Result<Planned, String> {
    let names = stop_names(stops);
    let mut steps = Vec::new();
    for (i, stop) in stops.iter().enumerate() {
        let name = &names[i];
        match stop.place_of() {
            Where::Spot(at, heading) => steps.push((i, Step::Go(spot_pose(at, heading)))),
            Where::Place(place) => {
                let found = places.iter().find(|p| p.name == place);
                let step = match (found, stop.at) {
                    (Some(found), _) => found.goal().step(),
                    // A spot kept as a place, before the scene is saved.
                    (None, Some(at)) => Step::Go(spot_pose(at, stop.heading)),
                    (None, None) => {
                        return Err(format!("This scene has no place called '{place}'."));
                    }
                };
                steps.push((i, step));
            }
            Where::Here => {}
        }
        for action in &stop.actions {
            let step = action_step(action, cfg);
            let (step, then) = step.map_err(|why| format!("At {name}: {why}"))?;
            // Following is finding and going up to the thing, again and again.
            let rounds = match action {
                Action::Follow(_) => FOLLOW_ROUNDS,
                _ => 1,
            };
            for _ in 0..rounds {
                steps.push((i, step));
                steps.extend(then.map(|then| (i, then)));
            }
        }
    }
    Ok(steps)
}

/// Where to go for a spot: x, y and z, facing `heading` degrees if any.
fn spot_pose(at: [f64; 3], heading: Option<f64>) -> Pose {
    match heading {
        Some(h) => Pose::facing(at, h.to_radians()),
        None => Pose::at(at),
    }
}

/// The step that does `action`, and the one after it when it takes two.
fn action_step(action: &Action, cfg: &RobotConfig) -> Result<(Step, Option<Step>), String> {
    let words = |text: &str, what: &str| {
        let text = text.trim();
        if text.is_empty() {
            return Err(format!("{what} needs words."));
        }
        Words::new(text).map_err(|e| format!("{e:#}"))
    };
    let step = match action {
        Action::Sit => Step::Sit,
        Action::Stand => Step::Stand,
        Action::Body(pose) => {
            // The model's body pose, the arm's pose of that name, or both.
            let name = pose.trim();
            let body = skin_of(cfg).is_some_and(|s| s.poses.contains_key(name));
            let arm = cfg.arm().is_some_and(|a| a.pose(name).is_some());
            if !body && !arm {
                return Err(format!("The robot has no pose called '{name}'."));
            }
            Step::Body(words(pose, "Taking a body pose")?)
        }
        Action::Arm(pose) => Step::Pose(words(pose, "Moving the arm")?),
        Action::Photo(names) => Step::Photo(Cameras::of(names.iter().map(String::as_str), cfg)?),
        Action::Wait(seconds) => Step::Wait(seconds.clamp(0.0, MAX_WAIT)),
        Action::Say(text) => Step::Say(words(text, "Say")?),
        Action::Grip(on) => Step::Grip(*on),
        Action::Tool(tool) => Step::UseTool(ToolName::new(tool).map_err(|e| format!("{e:#}"))?),
        Action::Find(thing, then) => {
            let thing = words(thing, "Find")?;
            let metres = then.map(|m| m.clamp(NEAREST, FARTHEST));
            let near = metres.map(|m| Step::Approach(thing, m));
            return Ok((Step::Find(thing), near));
        }
        Action::Follow(thing) => {
            let thing = words(thing, "Follow")?;
            let near = Step::Approach(thing, FOLLOW_GAP);
            return Ok((Step::Find(thing), Some(near)));
        }
        Action::Line(at, arm) => {
            // In the scene, pointing down, as a click in the 3D view moves it.
            let mut goal = Pose::at(*at);
            goal.orientation = DOWN;
            let name = arm.trim();
            match cfg.arm_index(name) {
                _ if cfg.arm().is_none() => return Err("The robot has no arm.".into()),
                Some(0) => Step::Line(goal),
                None if name.is_empty() => Step::Line(goal),
                Some(_) => Step::LineOf(words(name, "Moving the tool")?, goal),
                None => return Err(format!("The robot has no arm called '{name}'.")),
            }
        }
    };
    Ok((step, None))
}

/// The skin of the robot's 3D model, with its body poses: none for an arm.
fn skin_of(cfg: &RobotConfig) -> Option<&Skin> {
    match &cfg.kind {
        RobotKind::Mobile(m) => Some(&m.skin),
        RobotKind::Drone(d) => Some(&d.skin),
        RobotKind::Legged(l) => Some(&l.skin),
        RobotKind::Arm(_) => None,
    }
}

/// Which stop the `n`-th photo of a round is taken at: that of its `n`-th
/// photo step.
fn photo_stop(steps: &[(usize, Step)], n: usize) -> Option<usize> {
    let photos = steps.iter().filter(|(_, s)| matches!(s, Step::Photo(_)));
    photos.map(|(stop, _)| *stop).nth(n)
}

/// A photo's file name, without its ending: "round 2 - Spot 1 - front".
/// Letters that file names cannot have become "-".
pub fn photo_name(round: Option<u32>, stop: &str, camera: &str) -> String {
    let round = round.map(|r| format!("round {r}"));
    let mut parts: Vec<&str> = round.as_deref().into_iter().collect();
    parts.extend([stop, camera].into_iter().filter(|p| !p.trim().is_empty()));
    let safe = |c: char| match c {
        '\\' | '/' | ':' | '*' | '?' | '"' | '<' | '>' | '|' => '-',
        c => c,
    };
    parts.join(" - ").chars().map(safe).collect()
}

/// The cameras that a photo uses, by name, after `camera` was ticked on or
/// off. None means every one, as `all` are; the last one stays ticked.
fn tick(names: &mut Vec<String>, all: &[String], camera: &str, on: bool) {
    if names.is_empty() {
        *names = all.to_vec();
    }
    if on && !names.iter().any(|n| n == camera) {
        names.push(camera.to_owned());
    } else if !on && names.len() > 1 {
        names.retain(|n| n != camera);
    }
    if all.iter().all(|c| names.contains(c)) {
        names.clear();
    }
}

/// What the Route tab asks of [`follow`], which can open the scene editor.
enum Asked {
    /// Open the scene editor, to mark a place.
    MarkPlace,
    /// Turn the spot at this stop into a place with this name.
    Keep(usize, String),
}

/// What a route's run tells the Runs tab, which records it: [`follow`]
/// tells it, as only that has the Runs tab.
enum Told<'a> {
    /// The route of this robot, by its number, started.
    Started(usize),
    /// The route of this robot ended, or of any robot with None: why.
    Ended(Option<usize>, &'a str),
}

/// What the mouse holds on the map.
#[derive(Clone, Copy)]
enum Grab {
    /// The spot at this stop.
    Move(usize),
    /// A new spot, from where the mouse went down.
    New(egui::Pos2),
}

/// What the robot can do at a stop, as its file says.
#[derive(Default)]
struct Choices {
    /// The session and the robot that it was found for, and how many poses
    /// its arm had: a real robot's arm learns new ones without a new session.
    found: Option<(u32, usize, usize)>,
    /// A walking robot whose maker's command sits it down and stands it up.
    sits: bool,
    /// The body poses of its 3D model, by their names: made in the Poses
    /// window, without a new session.
    body: Vec<String>,
    /// It has a 3D model, whose joints can take poses.
    model: bool,
    /// It has an arm: it is one, or it carries one.
    arm: bool,
    /// It is an arm, which stands where it is bolted.
    is_arm: bool,
    /// The names of its arms, the first first: a chooser shows for several.
    arms: Vec<String>,
    /// The arm's poses: "home" first.
    poses: Vec<String>,
    tools: Vec<String>,
    /// The connected cameras.
    cameras: Vec<String>,
}

impl Choices {
    fn refresh(&mut self, session: &Session) {
        let cfg = &session.cfg;
        let arm = cfg.arm();
        let poses: usize = cfg.all_arms().map(|a| a.poses.len()).sum();
        let found = (session.generation, session.chosen(), poses);
        let skin = skin_of(cfg);
        let names = skin.map(|s| s.poses.keys());
        let same = names.map_or(self.body.is_empty(), |n| n.eq(&self.body));
        if self.found == Some(found) && same {
            return;
        }
        let mut poses = match arm {
            Some(a) => {
                let names = a.pose_names().into_iter().map(str::to_owned);
                let mut names: Vec<String> = names.collect();
                // Every arm can fold in, as its brain works the pose out.
                if a.pose(robo_msgs::STOW_POSE).is_none() {
                    names.push(robo_msgs::STOW_POSE.to_owned());
                }
                names
            }
            None => Vec::new(),
        };
        // Those of the arms beside the first, as "left/up" for the pose "up"
        // of the arm called "left".
        for other in cfg.more_arms() {
            let mut names = other.pose_names();
            if other.pose(robo_msgs::STOW_POSE).is_none() {
                names.push(robo_msgs::STOW_POSE);
            }
            let named = names.into_iter().map(|p| format!("{}/{p}", other.name));
            poses.extend(named);
        }
        let tools = arm.map(|a| a.tools()).unwrap_or_default();
        let body = match skin {
            Some(s) => s.poses.keys().cloned().collect(),
            None => Vec::new(),
        };
        let cameras = cfg.cameras().iter().filter(|c| c.connected);
        *self = Self {
            found: Some(found),
            sits: matches!(cfg.kind, RobotKind::Legged(_)) && cfg.connection.sits(),
            body,
            model: skin.is_some_and(|s| s.model.is_some()),
            arm: arm.is_some(),
            is_arm: session.is_arm(),
            arms: cfg.all_arms().map(|a| a.called().to_owned()).collect(),
            poses,
            tools: tools.into_iter().map(|t| t.name).collect(),
            cameras: cameras.map(|c| c.name.clone()).collect(),
        };
    }
}

/// A picture that a camera took, to save.
struct Shot {
    width: usize,
    height: usize,
    /// Red, green, blue and opacity.
    rgba: Vec<u8>,
}

impl Shot {
    fn save(&self, file: &Path) -> anyhow::Result<()> {
        let (w, h) = (self.width, self.height);
        anyhow::ensure!(self.rgba.len() == w * h * 4, "the picture is incomplete");
        let colours = image::ExtendedColorType::Rgba8;
        image::save_buffer(file, &self.rgba, w as u32, h as u32, colours)?;
        Ok(())
    }
}

/// What the threads that save photos report: a file saved, or why not.
type Reports = Arc<Mutex<Vec<Result<PathBuf, String>>>>;

/// Photos being saved, and where the last ones went.
#[derive(Default)]
struct Photos {
    done: Reports,
    /// How many are still being saved.
    saving: usize,
    /// The folder of the last photos, and how many were saved there.
    saved: Option<(PathBuf, usize)>,
    problem: Option<String>,
}

impl Photos {
    /// Saves `shots` as PNG files in `folder`, on another thread.
    fn save(&mut self, folder: PathBuf, shots: Vec<(String, Shot)>) {
        if shots.is_empty() {
            return;
        }
        self.saving += shots.len();
        let done = Arc::clone(&self.done);
        std::thread::spawn(move || {
            let made = std::fs::create_dir_all(&folder).map_err(|e| format!("{e}"));
            for (name, shot) in shots {
                let saved = made.clone().and_then(|()| {
                    let file = free(&folder, &name);
                    shot.save(&file).map_err(|e| format!("{e:#}"))?;
                    Ok(file)
                });
                if let Ok(mut done) = done.lock() {
                    done.push(saved);
                }
            }
        });
    }

    /// Takes what the threads reported.
    fn collect(&mut self) {
        if self.saving == 0 {
            return;
        }
        let Ok(mut done) = self.done.lock() else {
            return;
        };
        for saved in done.drain(..) {
            self.saving = self.saving.saturating_sub(1);
            let file = match saved {
                Ok(file) => file,
                Err(why) => {
                    self.problem = Some(format!("A photo was not saved: {why}"));
                    continue;
                }
            };
            let folder = file.parent().map(Path::to_path_buf).unwrap_or_default();
            match &mut self.saved {
                Some((known, count)) if *known == folder => *count += 1,
                _ => self.saved = Some((folder, 1)),
            }
        }
    }
}

/// `name`.png in `folder`, or with a number added if that is taken.
fn free(folder: &Path, name: &str) -> PathBuf {
    let with = |extra: String| folder.join(format!("{name}{extra}.png"));
    let mut path = with(String::new());
    let mut n = 2;
    while path.exists() {
        path = with(format!(" ({n})"));
        n += 1;
    }
    path
}

/// A robot's route and the run of it, while another robot is chosen.
#[derive(Default)]
struct Own {
    plan: RoutePlan,
    run: Option<Run>,
    ended: Option<String>,
    last: Option<Board>,
}

/// The routes of the robots, each its own: the chosen robot's is the one
/// that the Route tab shows, and the run of it. Every robot's route runs.
#[derive(Resource, Default)]
pub struct Route {
    /// The chosen robot's route.
    pub plan: RoutePlan,
    /// Whose route `plan` is: empty for the first robot's.
    robot: String,
    /// The other robots' routes, by their names.
    others: BTreeMap<String, Own>,
    /// A click on the floor of the 3D view adds a spot: from the toolbar.
    pub marking: bool,
    /// Counts up when the stops change, to draw them again.
    version: u64,
    run: Option<Run>,
    /// Why the last run ended.
    ended: Option<String>,
    /// The steps of the last run, as it ended: kept until the route changes
    /// or starts again.
    last: Option<Board>,
    /// What the routes' runs tell the Runs tab, until [`follow`] does.
    told: Vec<Told<'static>>,
    /// "Make a new pose…" was chosen: [`follow`] opens the Poses window.
    new_pose: bool,
    photos: Photos,
    picture: Option<Picture>,
    grab: Option<Grab>,
    /// The stop whose spot is being named, to keep it as a place.
    naming: Option<(usize, String)>,
    asked: Option<Asked>,
    choices: Choices,
    /// The stops' names, and the spots' names where they are, made again
    /// when the route or the scene changes.
    names: Vec<String>,
    labels: Vec<(String, [f32; 3])>,
    /// The route's version and the session that they were made for.
    refreshed: Option<(u64, u32)>,
    /// Every robot's route that has stops, by robot, as the project was
    /// saved or opened last: to tell whether they changed since.
    saved: BTreeMap<String, RoutePlan>,
}

impl Route {
    /// Takes the routes of a project: the first robot's, and the others' by
    /// their names. The routes that run stop.
    pub fn set_plans(&mut self, first: RoutePlan, others: BTreeMap<String, RoutePlan>) {
        let ran = self.others.values().any(|own| own.run.is_some());
        if ran || self.run.is_some() {
            self.told.push(Told::Ended(None, CLOSED));
        }
        let own = |plan| Own {
            plan,
            ..Own::default()
        };
        let others = others.into_iter().map(|(name, plan)| (name, own(plan)));
        self.others = others.collect();
        self.others.insert(MAIN.to_owned(), own(first));
        let robot = self.robot().to_owned();
        let mine = self.others.remove(&robot).unwrap_or_default();
        self.plan = mine.plan;
        self.run = None;
        self.ended = None;
        self.last = None;
        self.naming = None;
        self.changed();
        self.mark_saved();
    }

    /// The routes are as the project keeps them now, as after saving it.
    pub fn mark_saved(&mut self) {
        self.saved = self.all_plans();
    }

    /// Whether a robot's route changed since the project was saved or
    /// opened: without a project, whether one has stops. It only compares,
    /// so it is cheap enough for every frame.
    pub fn unsaved(&self) -> bool {
        let others = self.others.iter();
        let now = others.map(|(name, own)| (name.as_str(), &own.plan));
        let now = now.chain([(self.robot(), &self.plan)]);
        let mut now = now.filter(|(_, plan)| !plan.is_empty());
        let counted = now.clone().count();
        counted != self.saved.len() || now.any(|(name, plan)| self.saved.get(name) != Some(plan))
    }

    /// The route of the robot called `name`.
    pub fn plan_of(&self, name: &str) -> Option<&RoutePlan> {
        match name == self.robot() {
            true => Some(&self.plan),
            false => self.others.get(name).map(|own| &own.plan),
        }
    }

    /// The routes of the robots other than the first, by their names, that
    /// have stops: to save.
    pub fn other_plans(&self) -> BTreeMap<String, RoutePlan> {
        let mut plans = self.all_plans();
        plans.remove(MAIN);
        plans
    }

    /// Every robot's route that has stops, by its robot's name.
    fn all_plans(&self) -> BTreeMap<String, RoutePlan> {
        let mut plans: BTreeMap<String, RoutePlan> = (self.others.iter())
            .map(|(name, own)| (name.clone(), own.plan.clone()))
            .collect();
        plans.insert(self.robot().to_owned(), self.plan.clone());
        plans.retain(|_, plan| !plan.is_empty());
        plans
    }

    /// Whose route `plan` is.
    fn robot(&self) -> &str {
        match self.robot.is_empty() {
            true => MAIN,
            false => &self.robot,
        }
    }

    /// Shows the chosen robot's route, once another robot was chosen. The
    /// one shown before keeps running.
    fn sync(&mut self, session: &Session) {
        let name = session.names.get(session.chosen());
        let name = name.map_or(MAIN, String::as_str);
        if name == self.robot() {
            return;
        }
        let own = Own {
            plan: std::mem::take(&mut self.plan),
            run: self.run.take(),
            ended: self.ended.take(),
            last: self.last.take(),
        };
        let was = self.robot().to_owned();
        self.others.insert(was, own);
        let next = self.others.remove(name).unwrap_or_default();
        (self.plan, self.run, self.ended) = (next.plan, next.run, next.ended);
        self.last = next.last;
        name.clone_into(&mut self.robot);
        self.naming = None;
        self.grab = None;
        // Its own map shows at once.
        self.picture = None;
        self.changed();
    }

    /// Counts up when the stops change: the 3D view draws them again then.
    pub fn version(&self) -> u64 {
        self.version
    }

    /// The spots' names, and where they are: x, y and z.
    pub fn labels(&self) -> &[(String, [f32; 3])] {
        &self.labels
    }

    fn changed(&mut self) {
        self.version += 1;
    }

    /// Adds a stop after the others.
    fn add(&mut self, stop: Stop) {
        self.plan.stops.push(stop);
        self.changed();
    }

    /// Adds a spot at x and y, facing `heading` degrees if it has one: from a
    /// click on the map or in the 3D view.
    pub fn add_spot(&mut self, [x, y]: [f64; 2], heading: Option<f64>, session: &mut Session) {
        self.sync(session);
        if self.run.is_some() {
            session.notice = Some(RUNS.into());
            return;
        }
        if !session.is_real() && !session.sim().on_floor([x as f32, y as f32]) {
            session.notice = Some(OUTSIDE.into());
            return;
        }
        let z = spot_height(session);
        self.add(Stop::spot([x, y, z], heading));
    }

    /// Moves the spot of stop `i` to x and y.
    fn move_spot(&mut self, i: usize, [x, y]: [f64; 2]) {
        if let Some(Stop { at: Some(at), .. }) = self.plan.stops.get_mut(i) {
            at[0] = x;
            at[1] = y;
            self.changed();
        }
    }

    /// The spot nearest to `at` on the map, if one is near.
    fn spot_near(&self, picture: &Picture, at: egui::Pos2) -> Option<usize> {
        let mut nearest = None;
        let mut best = NEAR;
        for (i, stop) in self.plan.stops.iter().enumerate() {
            if let Where::Spot([x, y, _], _) = stop.place_of() {
                let far = picture.at([x, y]).distance(at);
                if far < best {
                    best = far;
                    nearest = Some(i);
                }
            }
        }
        nearest
    }

    /// The names of the stops and the spots, made again only when the route
    /// or the scene changed.
    fn refresh(&mut self, session: &Session) {
        self.sync(session);
        self.choices.refresh(session);
        let now = (self.version, session.generation);
        if self.refreshed == Some(now) {
            return;
        }
        self.refreshed = Some(now);
        self.names = stop_names(&self.plan.stops);
        self.labels.clear();
        for mark in self.plan.marks(&session.places) {
            if let Some(n) = mark.spot {
                let at = mark.at.map(|v| v as f32);
                self.labels.push((format!("Spot {n}"), at));
            }
        }
    }

    /// The robots, by their numbers, whose route found a thing in the run
    /// that goes on, or in the last one: the 3D view marks what they found.
    pub fn finders(&self) -> impl Iterator<Item = usize> + '_ {
        let mine = finder(self.run.as_ref(), self.last.as_ref(), &self.plan);
        let others = (self.others.values())
            .map(|own| finder(own.run.as_ref(), own.last.as_ref(), &own.plan));
        std::iter::once(mine).chain(others).flatten()
    }

    /// Starts the route from its first stop.
    fn start(&mut self, session: &mut Session, data: &Path) {
        self.last = None;
        let planned = round_steps(&self.plan.stops, &session.places, &session.cfg);
        let steps = match planned {
            Ok(steps) if steps.is_empty() => {
                self.ended = Some(NOTHING.into());
                return;
            }
            Ok(steps) => steps,
            Err(why) => {
                self.ended = Some(why);
                return;
            }
        };
        let stamp = crate::sensors::stamp_now();
        let names = stop_names(&self.plan.stops);
        let rounds = (!self.plan.forever).then_some(self.plan.rounds.max(1));
        let board = Board::new(&steps, &names, self.plan.stops.clone(), rounds);
        let mut run = Run {
            robot: session.chosen(),
            steps,
            names,
            round: 1,
            rounds,
            generation: session.generation,
            orders: 0,
            failures: 0,
            left: usize::MAX,
            moved: false,
            still: 0.0,
            photos: 0,
            folder: data.join(CAPTURES).join(format!("Route {stamp}")),
            board,
            sent: false,
            leave: Vec::new(),
        };
        self.photos.saved = None;
        self.photos.problem = None;
        // A real robot's first round waits for the user's leave: see
        // [`Run::follow`].
        if first_move::asks(session, run.robot) || run.send(session) {
            self.told.push(Told::Started(run.robot));
            self.run = Some(run);
            self.ended = None;
        } else {
            self.ended = Some(NOT_SENT.into());
        }
    }
}

/// The robot whose route found a thing in the run that goes on, or in the
/// last one while the route is still the one that ran.
fn finder(run: Option<&Run>, last: Option<&Board>, plan: &RoutePlan) -> Option<usize> {
    match (run, last) {
        (Some(run), _) => run.board.found,
        (None, Some(board)) if board.stops == plan.stops => board.found,
        _ => None,
    }
}

/// How high a new spot is: a drone flies at the height it has now.
fn spot_height(session: &Session) -> f64 {
    match session.cfg.kind {
        RobotKind::Drone(_) => session.pose().map_or(1.0, |p| p.position[2].max(0.5)),
        _ => 0.0,
    }
}

/// A route that runs.
struct Run {
    /// The robot that runs it, by its number.
    robot: usize,
    /// The steps of each round, and the stop that each is for.
    steps: Planned,
    /// The stops' names, as they were when it started.
    names: Vec<String>,
    /// From 1.
    round: u32,
    /// None to go on until it is stopped.
    rounds: Option<u32>,
    /// The session that it runs in.
    generation: u32,
    /// The session's orders and failures when the round was sent: when they
    /// change, the robot was given something else, or a step failed.
    orders: u32,
    failures: u32,
    /// How many steps waited when it looked last: the robot took one when
    /// that changed.
    left: usize,
    /// Since the robot took a step: whether it was seen moving, and for how
    /// many seconds it has been still.
    moved: bool,
    still: f64,
    /// How many photos were taken in this round.
    photos: usize,
    /// Where its photos go.
    folder: PathBuf,
    /// How far the steps of this round are, as the Route tab lists them.
    board: Board,
    /// Its first round was sent: a real robot's waits for the user's leave.
    sent: bool,
    /// What the user said when asked whether it may move the real robot,
    /// by the robot's number. Each run is asked anew.
    leave: Vec<Leave>,
}

impl Run {
    /// Gives the robot the steps of a round, instead of what it does now.
    fn send(&mut self, session: &mut Session) -> bool {
        let steps = self.steps.iter().map(|(_, step)| *step).collect();
        if !session.run_scene_steps_of(self.robot, steps) {
            return false;
        }
        self.orders = session.orders_of(self.robot);
        self.failures = session.failures_of(self.robot);
        self.left = usize::MAX;
        self.moved = false;
        self.still = 0.0;
        self.photos = 0;
        self.sent = true;
        true
    }

    /// Which of its steps the robot does now.
    fn now(&self, session: &Session) -> usize {
        let left = session.queued_of(self.robot).min(self.steps.len());
        self.steps.len().saturating_sub(left + 1)
    }

    /// The stop that the robot goes to, or is at, now.
    fn current_stop(&self, session: &Session) -> Option<usize> {
        self.steps.get(self.now(session)).map(|(stop, _)| *stop)
    }

    /// Follows the robot for `dt` seconds, and sends the next round when one
    /// is done. Returns why the route ended, if it did. The first round of
    /// a real robot waits for the user's answer to `first`'s question.
    fn follow(&mut self, session: &mut Session, dt: f64, first: &mut FirstMove) -> Option<String> {
        if session.generation != self.generation {
            self.board.fail("the simulation started again");
            // What it found was in the simulation before.
            self.board.found = None;
            return Some(RESTARTED.into());
        }
        // Its first round on a real robot waits for the user's leave.
        if !self.sent {
            let what = || first_move::route_text(&self.names, self.rounds);
            let leave = &mut self.leave;
            match first_move::ask_once(first, leave, session, self.robot, ROUTE_WHO, what) {
                Gate::Wait => return None,
                Gate::No => {
                    self.board.fail("you did not allow it to move");
                    return Some(NOT_ALLOWED.into());
                }
                Gate::Go if !self.send(session) => return Some(NOT_SENT.into()),
                Gate::Go => {}
            }
        }
        if session.failures_of(self.robot) != self.failures {
            self.board.fail(session.failure_of(self.robot));
            return Some(FAILED.into());
        }
        if session.orders_of(self.robot) != self.orders {
            self.board
                .fail("the robot was stopped or given something else to do");
            return Some(TAKEN_OVER.into());
        }
        let left = session.queued_of(self.robot);
        if left != self.left {
            self.left = left;
            self.moved = false;
            self.still = 0.0;
        }
        let state = session.state_of(self.robot);
        if state == State::Moving {
            self.moved = true;
            self.still = 0.0;
        } else {
            self.still += dt;
        }
        // A step is not taken at once, and a robot that is there already
        // may never be seen moving.
        let settled = self.moved || self.still > SETTLE;
        // A real robot tells a little later how many steps are left.
        if settled || !session.is_real() {
            let now = self.now(session);
            self.pass(now, session);
        }
        if state == State::Blocked && settled {
            let stop = self.current_stop(session).and_then(|s| self.names.get(s));
            let name = stop.map_or("the next stop", String::as_str);
            let why = format!("The route stopped: there is no way to {name}.");
            self.board.fail("there is no way there");
            return Some(why);
        }
        if !settled || left > 0 || session.busy_of(self.robot) || state == State::Moving {
            return None;
        }
        self.pass(self.steps.len(), session);
        if self.rounds.is_some_and(|n| self.round >= n) {
            return Some(DONE.into());
        }
        self.round += 1;
        if !self.send(session) {
            return Some(NOT_SENT.into());
        }
        self.board.restart(self.round, self.rounds);
        None
    }

    /// Marks the steps before the `now`th done, and the `now`th the one
    /// being done. A Find that is done found its thing: that is told.
    fn pass(&mut self, now: usize, session: &mut Session) {
        let now = now.min(self.steps.len());
        if now <= self.board.at {
            return;
        }
        for k in self.board.at..now {
            let found = match self.steps[k].1 {
                Step::Find(thing) => {
                    self.board.found = Some(self.robot);
                    Some(self.found(thing, session))
                }
                _ => None,
            };
            self.board.done(k, found);
        }
        self.board.reach(now);
    }

    /// Tells that the robot found `thing`: "Dog: found the printer". Returns
    /// the step's text then, with where the thing is when it is known.
    fn found(&self, thing: Words, session: &mut Session) -> String {
        let who = match session.names.len() > 1 {
            true => session.names.get(self.robot).map_or(MAIN, String::as_str),
            false => session.cfg_of(self.robot).name.as_str(),
        };
        let text = format!("{who}: found the {thing}");
        session.notice = Some(text);
        match session.sim().found_of(self.robot) {
            Some((_, [x, y, _])) => format!("Found the {thing}, at x {x:.1}  y {y:.1}"),
            None => format!("Found the {thing}"),
        }
    }

    /// Which round it is in, and what the robot does: "Round 2 of 3: going
    /// to Spot 2".
    fn status(&self, session: &Session) -> String {
        if !self.sent {
            return WAITING.to_owned();
        }
        let Some((stop, step)) = self.steps.get(self.now(session)) else {
            return String::new();
        };
        let name = self.names.get(*stop).map_or("", String::as_str);
        let doing = doing(step, name);
        match self.rounds {
            Some(1) => capital(&doing),
            Some(n) => format!("Round {} of {n}: {doing}", self.round),
            None => format!("Round {}: {doing}", self.round),
        }
    }
}

/// What the robot does in `step` at the stop called `stop`: "going to Spot
/// 2", "taking a photo at Spot 1".
fn doing(step: &Step, stop: &str) -> String {
    let what = match step {
        Step::Go(_) => return format!("going to {stop}"),
        Step::Line(_) => "moving the tool",
        Step::LineOf(arm, _) => return format!("moving the {arm} arm's tool at {stop}"),
        Step::Sit => "sitting down",
        Step::Stand => "standing up",
        Step::Pose(_) => "moving the arm",
        Step::Photo(_) => "taking a photo",
        Step::Wait(_) => "waiting",
        Step::Say(_) => "speaking",
        Step::Grip(true) => "gripping",
        Step::Grip(false) => "letting go",
        Step::UseTool(_) => "changing the tool",
        Step::Find(thing) => return format!("looking for the {thing} at {stop}"),
        Step::Approach(thing, _) => return format!("going near the {thing}"),
        Step::Body(pose) => return format!("taking the body pose '{pose}' at {stop}"),
    };
    format!("{what} at {stop}")
}

/// A step as the list of steps has it: "Go to Spot 1", "Take a photo".
fn step_text(step: &Step, stop: &str) -> String {
    match step {
        Step::Go(_) => format!("Go to {stop}"),
        Step::Line(_) => "Move the tool in a straight line".to_owned(),
        Step::LineOf(arm, _) => format!("Move the {arm} arm's tool in a straight line"),
        Step::Sit => "Sit down".to_owned(),
        Step::Stand => "Stand up".to_owned(),
        Step::Pose(pose) => format!("Move the arm to {}", pose_text(pose.as_str())),
        Step::Photo(_) => "Take a photo".to_owned(),
        Step::Wait(seconds) => format!("Wait {seconds:.1} s"),
        Step::Say(words) => format!("Say \"{words}\""),
        Step::Grip(true) => "Grip".to_owned(),
        Step::Grip(false) => "Let go".to_owned(),
        Step::UseTool(tool) => format!("Use the tool {tool}"),
        Step::Find(thing) => format!("Find the {thing}"),
        Step::Approach(thing, metres) => format!("Go {metres:.1} m in front of the {thing}"),
        Step::Body(pose) => format!("Take the body pose '{pose}'"),
    }
}

/// How far a line of the list of steps is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Progress {
    ToCome,
    Now,
    Done,
    Failed,
}

/// One line of a stop in the list of steps: going there, or one thing done
/// there.
struct Line {
    stop: usize,
    /// What is done there, by its place in the stop's list: None for going
    /// to the stop.
    action: Option<usize>,
    /// Its last step in the round: a Find that then goes up to the thing
    /// has two steps.
    last: usize,
    /// "Go to Kitchen", "Find the printer": the Runs tab marks it.
    text: String,
    /// What a Find found: "Found the printer, at x 1.0  y 2.0".
    found: Option<String>,
    /// Why it failed.
    why: String,
    progress: Progress,
}

/// How far the steps of a round are, line by line, as the Route tab marks
/// its stops' lines: done, being done, failed or to come. Made once, when
/// the round starts, and changed when a step changes, not each frame.
struct Board {
    /// The stops that it was made for: once the route changes, it goes.
    stops: Vec<Stop>,
    /// "Steps", or "Round 2 of 3".
    title: String,
    lines: Vec<Line>,
    /// The line of each step of a round.
    of: Vec<usize>,
    /// The first line of each stop: the next stop's when it has none.
    first: Vec<usize>,
    /// The step being done: the number of steps once the round is done.
    at: usize,
    /// The line being done changed: the list scrolls to it.
    scroll: bool,
    /// The lines that began, in order, for the Runs tab to mark.
    told: Vec<usize>,
    /// The robot, by its number, once a Find of this run was done: the 3D
    /// view marks what it found until the route starts again or changes.
    found: Option<usize>,
}

impl Board {
    fn new(steps: &Planned, names: &[String], stops: Vec<Stop>, rounds: Option<u32>) -> Self {
        let mut lines: Vec<Line> = Vec::with_capacity(steps.len());
        let mut of = Vec::with_capacity(steps.len());
        let mut done = 0;
        // The steps still to come of a Follow, which are all on its line.
        let mut more: usize = 0;
        for (k, (stop, step)) in steps.iter().enumerate() {
            let same = lines.last().is_some_and(|line| line.stop == *stop);
            if !same {
                done = 0;
                more = 0;
            }
            // A Find's going up to the thing is on the Find's line.
            let approach = same && matches!(step, Step::Approach(..));
            if (approach || more > 0)
                && let Some(line) = lines.last_mut()
            {
                line.last = k;
                more = more.saturating_sub(1);
            } else {
                let action = match step {
                    // Going to the stop: a straight line of a tool is done
                    // there.
                    Step::Go(_) => None,
                    _ => {
                        done += 1;
                        Some(done - 1)
                    }
                };
                let name = names.get(*stop).map_or("", String::as_str);
                lines.push(Line {
                    stop: *stop,
                    action,
                    last: k,
                    text: step_text(step, name),
                    found: None,
                    why: String::new(),
                    progress: Progress::ToCome,
                });
                let actions = stops.get(*stop).map(|s| s.actions.as_slice());
                let doing = action.and_then(|a| actions?.get(a));
                if let (Some(Action::Follow(thing)), Some(line)) = (doing, lines.last_mut()) {
                    line.text = format!("Follow the {}", thing.trim());
                    more = 2 * FOLLOW_ROUNDS - 1;
                }
            }
            of.push(lines.len().saturating_sub(1));
        }
        let mut first = Vec::with_capacity(stops.len());
        for i in 0..stops.len() {
            let at = lines.iter().position(|l| l.stop >= i);
            first.push(at.unwrap_or(lines.len()));
        }
        let mut board = Self {
            stops,
            title: String::new(),
            lines,
            of,
            first,
            at: 0,
            scroll: true,
            told: Vec::new(),
            found: None,
        };
        board.restart(1, rounds);
        board
    }

    /// The line of the stop `stop` that goes there, with None, or that does
    /// its `action`th thing.
    fn line(&self, stop: usize, action: Option<usize>) -> Option<&Line> {
        let start = *self.first.get(stop)?;
        let goes = matches!(self.lines.get(start), Some(l) if l.stop == stop && l.action.is_none());
        let k = match action {
            None => start,
            Some(k) => start + usize::from(goes) + k,
        };
        let line = self.lines.get(k)?;
        (line.stop == stop && line.action == action).then_some(line)
    }

    /// Every line to come again, for this round.
    fn restart(&mut self, round: u32, rounds: Option<u32>) {
        self.title = match rounds {
            Some(1) => "Steps".to_owned(),
            Some(n) => format!("Round {round} of {n}"),
            None => format!("Round {round}"),
        };
        for line in &mut self.lines {
            line.progress = Progress::ToCome;
            line.found = None;
            line.why.clear();
        }
        self.reach(0);
    }

    /// The `k`th step is done: with the text of what it found, for a Find.
    /// Its line is done with its last step.
    fn done(&mut self, k: usize, found: Option<String>) {
        let Some(&n) = self.of.get(k) else {
            return;
        };
        if let Some(line) = self.lines.get_mut(n) {
            if found.is_some() {
                line.found = found;
            }
            if line.last == k {
                line.progress = Progress::Done;
            }
        }
    }

    /// The `k`th step is the one being done.
    fn reach(&mut self, k: usize) {
        self.at = k;
        let Some(&n) = self.of.get(k) else {
            return;
        };
        if let Some(line) = self.lines.get_mut(n)
            && line.progress != Progress::Now
        {
            line.progress = Progress::Now;
            self.told.push(n);
            self.scroll = true;
        }
    }

    /// The step being done failed, for this reason.
    fn fail(&mut self, why: &str) {
        let Some(&n) = self.of.get(self.at) else {
            return;
        };
        if let Some(line) = self.lines.get_mut(n) {
            line.progress = Progress::Failed;
            why.clone_into(&mut line.why);
        }
        self.scroll = true;
    }
}

/// `text` with its first letter capital.
fn capital(text: &str) -> String {
    let mut letters = text.chars();
    match letters.next() {
        Some(first) => first.to_uppercase().chain(letters).collect(),
        None => String::new(),
    }
}

/// Runs the route, saves the photos that its steps ask for, opens the
/// scene editor or the Poses window when the Route tab asks, and tells the
/// Runs tab, which records a route's run, its steps. It does little
/// while no route runs.
#[allow(clippy::too_many_arguments)] // a system, which gets what it needs
pub fn follow(
    mut route: ResMut<Route>,
    mut session: ResMut<Session>,
    files: Res<Files>,
    time: Res<Time<Real>>,
    mut editor: ResMut<Editor>,
    mut options: ResMut<Options>,
    mut show: ResMut<crate::Show>,
    (mut runs, mut first): (ResMut<Runs>, ResMut<FirstMove>),
) {
    let route = &mut *route;
    let session = &mut *session;
    let first = &mut *first;
    for told in route.told.drain(..) {
        tell(told, session, &mut runs);
    }
    route.refresh(session);
    if let Some(asked) = route.asked.take() {
        ask(asked, route, session, &mut editor, &mut options);
    }
    if route.new_pose {
        route.new_pose = false;
        show.body = true;
    }
    take_photos(route, session, files.0.folder());
    route.photos.collect();
    if session.paused {
        return;
    }
    let mut dt = time.delta_secs_f64();
    if !session.is_real() {
        dt *= session.pace;
    }
    if let Some(run) = &mut route.run {
        let ended = run.follow(session, dt, first);
        tell_steps(run, session, &mut runs);
        if let Some(why) = ended {
            tell(Told::Ended(Some(run.robot), &why), session, &mut runs);
            route.ended = Some(why);
            route.last = route.run.take().map(|run| run.board);
        }
    }
    // The other robots' routes run too, and say when they end.
    for (name, own) in &mut route.others {
        let Some(run) = &mut own.run else {
            continue;
        };
        let ended = run.follow(session, dt, first);
        tell_steps(run, session, &mut runs);
        if let Some(why) = ended {
            tell(Told::Ended(Some(run.robot), &why), session, &mut runs);
            session.notice = Some(format!("{name}: {why}"));
            own.ended = Some(why);
            own.last = own.run.take().map(|run| run.board);
        }
    }
}

/// Tells the Runs tab that a route started or ended: it records each
/// robot's route's run by itself, several at the same time.
fn tell(told: Told<'_>, session: &Session, runs: &mut ResMut<Runs>) {
    match told {
        Told::Started(robot) => runs.route_started(robot_name(session, robot)),
        Told::Ended(robot, why) => {
            let robot = robot.map(|i| robot_name(session, i));
            // Empty when it was simply done.
            runs.route_ended(robot, if why == DONE { "" } else { why });
        }
    }
}

/// Tells the Runs tab each step of `run` that began, for its robot's
/// recording.
fn tell_steps(run: &mut Run, session: &Session, runs: &mut ResMut<Runs>) {
    if run.board.told.is_empty() {
        return;
    }
    let robot = robot_name(session, run.robot);
    let board = &mut run.board;
    for n in board.told.drain(..) {
        if let Some(line) = board.lines.get(n) {
            runs.route_step(robot, &line.text);
        }
    }
}

/// The name of the `i`th robot: "main" for the first.
fn robot_name(session: &Session, i: usize) -> &str {
    session.names.get(i).map_or(MAIN, String::as_str)
}

/// A ring on the floor around each thing that a route found, in the run
/// that goes on or the last one, and an arrow down to it. Only in the
/// simulation: a real robot's finds are not known here.
pub fn mark_finds(route: Res<Route>, session: Res<Session>, mut gizmos: Gizmos) {
    if session.is_real() {
        return;
    }
    let flat = Quat::from_rotation_x(FRAC_PI_2);
    let several = session.names.len() > 1;
    for i in route.finders() {
        let Some((_, [x, y, z])) = session.sim().found_of(i) else {
            continue;
        };
        let [r, g, b] = found_colour(i, several);
        let colour = Color::srgb_u8(r, g, b);
        let [x, y, z] = [x, y, z].map(|v| v as f32);
        let floor = to_bevy() * Vec3::new(x, y, 0.02);
        gizmos.circle(Isometry3d::new(floor, flat), FOUND_RING, colour);
        let from = to_bevy() * Vec3::new(x, y, z + ARROW_FROM);
        let to = to_bevy() * Vec3::new(x, y, z + ARROW_TO);
        gizmos.arrow(from, to, colour).with_tip_length(0.15);
    }
}

/// The colour of a robot's find: its own colour while there are several
/// robots, as its ring and way have, else a bright green.
fn found_colour(i: usize, several: bool) -> [u8; 3] {
    let colours = &crate::crew::COLORS;
    match several {
        true => colours[i % colours.len()],
        false => FOUND,
    }
}

/// The name of each thing that a route found, over its arrow: "printer,
/// found by amr 2" while there are several robots.
pub fn name_finds(
    mut contexts: EguiContexts,
    route: Res<Route>,
    session: Res<Session>,
    camera: Single<(&bevy::prelude::Camera, &GlobalTransform), With<Camera3d>>,
    window: Single<&Window, With<PrimaryWindow>>,
) -> Result {
    if session.is_real() || route.finders().next().is_none() {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let (camera, at) = *camera;
    // While another tab hides the view, it draws nothing.
    if !camera.is_active {
        return Ok(());
    }
    let Some(shown) = camera.logical_viewport_rect() else {
        return Ok(());
    };
    // From the window's pixels to egui's points.
    let scale = window.scale_factor() / ctx.pixels_per_point();
    let painter = ctx.layer_painter(egui::LayerId::background());
    let font = FontId::proportional(13.0);
    let bottom = Align2::CENTER_BOTTOM;
    let several = session.names.len() > 1;
    for i in route.finders() {
        let Some((name, [x, y, z])) = session.sim().found_of(i) else {
            continue;
        };
        let [x, y, z] = [x, y, z].map(|v| v as f32);
        let spot = to_bevy() * Vec3::new(x, y, z + ARROW_FROM + 0.05);
        let Ok(spot) = camera.world_to_viewport(at, spot) else {
            continue;
        };
        if !shown.contains(spot) {
            continue;
        }
        let spot = egui::pos2(spot.x * scale, spot.y * scale);
        let text = match session.names.get(i).filter(|_| several) {
            Some(robot) => format!("{name}, found by {robot}"),
            None => name,
        };
        let below = spot + egui::vec2(1.0, 1.0);
        painter.text(below, bottom, &text, font.clone(), Color32::BLACK);
        let [r, g, b] = found_colour(i, several);
        painter.text(spot, bottom, text, font.clone(), Color32::from_rgb(r, g, b));
    }
    Ok(())
}

/// Opens the scene editor: to mark a place, or with the place that a spot
/// becomes, which is then a stop of the route by its name.
fn ask(
    asked: Asked,
    route: &mut Route,
    session: &mut Session,
    editor: &mut Editor,
    options: &mut Options,
) {
    if !editor.open {
        editor.start(session, options);
    }
    if !editor.open {
        return;
    }
    let Asked::Keep(i, name) = asked else {
        session.notice = Some(MARKING.into());
        return;
    };
    let Some(stop) = route.plan.stops.get_mut(i) else {
        return;
    };
    let Some(at) = stop.at else {
        return;
    };
    let place = Place {
        name: name.clone(),
        at: at.map(|v| v as f32),
        heading: stop.heading.map(|h| h as f32),
    };
    match options.scene() {
        Ok(mut scene) => {
            // A stop finds its place by name: two places of one name would
            // send the robot to the older one.
            let taken = |p: &Place| p.name.trim().eq_ignore_ascii_case(&name);
            if scene.places.iter().any(taken) || session.places.iter().any(taken) {
                let text = format!("There is a place named '{name}' already: choose another name.");
                session.error = Some(text);
                route.naming = Some((i, name));
                return;
            }
            scene.places.push(place);
            // The editor shows it as a change, to save.
            options.set_edited(Some(scene));
            stop.keep_as(&name);
            route.changed();
            let text = format!("'{name}' is a place now. Save the scene in the scene editor.");
            session.notice = Some(text);
        }
        Err(e) => session.error = Some(format!("{e:#}")),
    }
}

/// Takes the pictures that photo steps asked for, and saves them on another
/// thread: in the route's folder, named by the round, the stop and the
/// camera.
fn take_photos(route: &mut Route, session: &mut Session, data: &Path) {
    for i in 0..session.names.len() {
        take_photos_of(route, session, i, data);
    }
}

/// The same for the `i`th robot. While there are several robots, each one's
/// photos have its name before theirs, the first one's too.
fn take_photos_of(route: &mut Route, session: &mut Session, i: usize, data: &Path) {
    let asked = session.take_photos_of(i);
    if asked.is_empty() {
        return;
    }
    let mut shots = Vec::new();
    let mut folder = None;
    let robot = match session.names.len() > 1 {
        // Cleaned as the rest of the name: a file name takes no '/' or ':'.
        true => format!("{} ", photo_name(None, robot_name(session, i), "")),
        false => String::new(),
    };
    let run = match i == session.chosen() {
        true => route.run.as_mut(),
        false => {
            let own = route.others.get_mut(&session.names[i]);
            own.and_then(|own| own.run.as_mut())
        }
    };
    let mut run = run.filter(|run| run.robot == i);
    for cameras in asked {
        let (stop, round) = match &mut run {
            Some(run) => {
                let stop = photo_stop(&run.steps, run.photos);
                run.photos += 1;
                folder = Some(run.folder.clone());
                let name = stop.and_then(|s| run.names.get(s)).cloned();
                (name.unwrap_or_default(), Some(run.round))
            }
            None => (String::new(), None),
        };
        for (camera, shot) in pictures(session, i, cameras, &mut route.photos.problem) {
            let name = photo_name(round, &stop, &camera);
            shots.push((format!("{robot}{name}"), shot));
        }
    }
    let folder = folder.unwrap_or_else(|| {
        let stamp = crate::sensors::stamp_now();
        data.join(CAPTURES).join(format!("Photos {stamp}"))
    });
    route.photos.save(folder, shots);
}

/// What `cameras` see now, by their names. A robot without a camera in its
/// file uses the one that it gets to try out. What cannot be taken is told
/// in `problem`.
fn pictures(
    session: &Session,
    i: usize,
    cameras: Cameras,
    problem: &mut Option<String>,
) -> Vec<(String, Shot)> {
    let cfg = session.cfg_of(i);
    let chosen = cameras.chosen(cfg);
    if chosen.is_empty() {
        let (camera, _) = cfg.camera();
        return shot(session, i, &camera, true, problem)
            .into_iter()
            .collect();
    }
    let all = cfg.cameras();
    let first = robo_msgs::first_connected(all).map(|c| c.name.as_str());
    let mut shots = Vec::new();
    for k in chosen {
        let camera = &all[k];
        let is_first = first == Some(camera.name.as_str());
        shots.extend(shot(session, i, camera, is_first, problem));
    }
    shots
}

/// What `camera`, on the `i`th robot, sees now: in the simulation, or the
/// real robot's latest picture from it. `first`: the robot's first connected
/// camera, whose pictures a real robot sends apart from the others.
fn shot(
    session: &Session,
    i: usize,
    camera: &Camera,
    first: bool,
    problem: &mut Option<String>,
) -> Option<(String, Shot)> {
    let name = camera.name.clone();
    let Some(robot) = session.real_robot_of(i) else {
        let look = session.look_of(i, camera);
        let shot = Shot {
            width: look.width,
            height: look.height,
            rgba: look.rgba,
        };
        return Some((name, shot));
    };
    let arrived = match robot.pictures.get(&camera.name) {
        None if first => robot.picture.as_ref(),
        other => other,
    };
    match arrived {
        Some(Ok(picture)) => {
            let shot = Shot {
                width: picture.width,
                height: picture.height,
                rgba: picture.rgba.clone(),
            };
            Some((name, shot))
        }
        Some(Err(why)) => {
            *problem = Some(format!("No photo from the camera '{name}': {why}"));
            None
        }
        None => {
            *problem = Some(format!(
                "No photo from the camera '{name}': no picture yet."
            ));
            None
        }
    }
}

/// The Route tab: the map with the spots, the places, the steps of the
/// route, stop by stop, with how far a run of it is, the replay of its last
/// run, how often, Start and Stop, and where the photos went.
pub fn ui(
    ui: &mut egui::Ui,
    route: &mut Route,
    session: &mut Session,
    files: &Files,
    runs: &mut ResMut<Runs>,
) {
    route.refresh(session);
    let running = route.run.is_some();
    let is_arm = session.is_arm();
    ui.weak(if is_arm { ABOUT_ARM } else { ABOUT });
    if !is_arm {
        map_picture(ui, route, session);
        ui.add_enabled_ui(!running, |ui| places_row(ui, route, session));
    }
    ui.add_enabled_ui(!running, |ui| add_row(ui, route, session));
    route.refresh(session);
    // Where a new straight line of the tool goes at first: where it is.
    let tool = match route.choices.arm {
        true => session.sim().tool_point_of(session.chosen()),
        false => None,
    };
    stops(ui, route, files.1.angles, running, tool);
    // Only then: it shows in the 3D view while it is open.
    // The chosen robot's own route's last run.
    let robot = route.robot();
    if !running && runs.has_route_run(robot) {
        crate::runs::route_replay(ui, runs, robot);
    }
    ui.add_enabled_ui(!running, |ui| how_often(ui, &mut route.plan));
    ui.separator();
    controls(ui, route, session, files.0.folder());
    photos_note(ui, &mut route.photos);
}

/// The scene's places, each to add as a stop, and a way to mark more.
fn places_row(ui: &mut egui::Ui, route: &mut Route, session: &Session) {
    ui.horizontal_wrapped(|ui| {
        ui.label("Places:");
        for place in &session.places {
            let button = ui.button(place.name.as_str()).on_hover_text(ADD_PLACE);
            if button.clicked() {
                route.add(Stop::place(&place.name));
            }
        }
        let mark = ui.button("+ Mark a place").on_hover_text(MARK_PLACE);
        if mark.clicked() {
            route.asked = Some(Asked::MarkPlace);
        }
    });
}

/// Stops that are not marked on the map: where the robot stands now, or
/// where it is then.
fn add_row(ui: &mut egui::Ui, route: &mut Route, session: &Session) {
    ui.horizontal_wrapped(|ui| {
        if !session.is_arm() {
            let here = ui.button("+ Spot where it stands");
            if here.on_hover_text(SPOT_HERE).clicked()
                && let Some(pose) = session.pose()
            {
                let heading = pose.yaw().to_degrees();
                route.add(Stop::spot(pose.position, Some(heading)));
            }
        }
        let still = ui.button("+ Stop without moving").on_hover_text(HERE);
        if still.clicked() {
            route.add(Stop::default());
        }
    });
}

/// What can change in the list of stops.
enum Change {
    Earlier(usize),
    Remove(usize),
}

/// What the lines of a stop need, besides the stop.
struct List<'a> {
    /// How far the run of the route is, or the last run, line by line.
    board: Option<&'a Board>,
    /// The line being done changed: the list scrolls to it.
    scroll: bool,
    /// While the route runs, it cannot be changed.
    running: bool,
    angles: Angles,
    names: &'a [String],
    choices: &'a Choices,
    /// Where the tool of the first arm is now, in the scene.
    tool: Option<[f64; 3]>,
    new_pose: &'a mut bool,
    naming: &'a mut Option<(usize, String)>,
    asked: &'a mut Option<Asked>,
}

/// The steps of the route in one frame: each stop in a frame of its own,
/// with its lines, going there, then what is done there. While the route
/// runs, and after it ended, each line has a mark at its start: done (✔),
/// being done (▶), failed (✖, with why under it) or to come (•).
fn stops(
    ui: &mut egui::Ui,
    route: &mut Route,
    angles: Angles,
    running: bool,
    tool: Option<[f64; 3]>,
) {
    let planned = &route.plan.stops;
    if route.last.as_ref().is_some_and(|b| b.stops != *planned) {
        route.last = None;
    }
    let mut scroll = false;
    let run = route.run.as_mut().map(|run| &mut run.board);
    if let Some(board) = run.or(route.last.as_mut()) {
        scroll = std::mem::take(&mut board.scroll);
    }
    let board = route.run.as_ref().map(|run| &run.board);
    let board = board.or(route.last.as_ref());
    let title = board.map_or("Steps", |b| b.title.as_str());
    let empty = match route.choices.is_arm {
        true => NO_STOPS_ARM,
        false => NO_STOPS,
    };
    let mut list = List {
        board,
        scroll,
        running,
        angles,
        names: &route.names,
        choices: &route.choices,
        tool,
        new_pose: &mut route.new_pose,
        naming: &mut route.naming,
        asked: &mut route.asked,
    };
    let stops = &mut route.plan.stops;
    let mut change = None;
    ui.group(|ui| {
        ui.set_width(ui.available_width());
        ui.label(RichText::new(title).strong());
        if stops.is_empty() {
            ui.weak(empty);
        }
        for (i, stop) in stops.iter_mut().enumerate() {
            ui.push_id(i, |ui| {
                if let Some(c) = stop_frame(ui, &mut list, i, stop) {
                    change = Some(c);
                }
            });
        }
    });
    match change {
        Some(Change::Earlier(i)) if i > 0 => route.plan.stops.swap(i - 1, i),
        Some(Change::Remove(i)) if i < route.plan.stops.len() => {
            route.plan.stops.remove(i);
            route.naming = None;
        }
        _ => return,
    }
    route.changed();
}

/// One stop, in a frame: its name, where it is, buttons to move it up or
/// remove it, then its lines: going there, unless the robot stays where it
/// is, and what is done there.
fn stop_frame(ui: &mut egui::Ui, list: &mut List, i: usize, stop: &mut Stop) -> Option<Change> {
    let mut change = None;
    let name = list.names.get(i).map_or("", String::as_str);
    let (spot, here) = match stop.place_of() {
        Where::Spot(..) => (true, false),
        Where::Place(_) => (false, false),
        Where::Here => (false, true),
    };
    let at = where_text(stop, list.angles);
    ui.group(|ui| {
        ui.set_width(ui.available_width());
        let mut keep = false;
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(format!("{}. {name}", i + 1)).strong());
            ui.weak("—");
            ui.weak(at);
            if list.running {
                ui.disable();
            }
            // No reason needed: the first stop cannot go earlier.
            let up = ui.add_enabled(i > 0, egui::Button::new("⏶").small());
            if up.on_hover_text("Earlier in the route").clicked() {
                change = Some(Change::Earlier(i));
            }
            let remove = ui.small_button("✖").on_hover_text("Remove this stop");
            if remove.clicked() {
                change = Some(Change::Remove(i));
            }
            if spot {
                let named = ui.small_button("Keep as a place…").on_hover_text(KEEP);
                keep = named.clicked();
            }
        });
        if keep {
            *list.naming = Some((i, String::new()));
        }
        ui.add_enabled_ui(!list.running, |ui| {
            naming_row(ui, list.naming, list.asked, i);
        });
        if !here {
            let line = list.board.and_then(|b| b.line(i, None));
            line_row(ui, line, list.scroll, list.running, |ui| {
                ui.label(format!("Go to {name}"));
            });
        }
        actions(ui, list, i, &mut stop.actions);
    });
    change
}

/// Where a stop is, as text.
fn where_text(stop: &Stop, angles: Angles) -> String {
    match stop.place_of() {
        Where::Spot([x, y, _], Some(heading)) => {
            format!("x {x:.1}  y {y:.1}, facing {}", angles.text(heading))
        }
        Where::Spot([x, y, _], None) => format!("x {x:.1}  y {y:.1}"),
        Where::Place(_) => "a place of the scene".to_owned(),
        Where::Here => "where the robot is then".to_owned(),
    }
}

/// The name for a spot that becomes a place, while it is asked for: for
/// the stop `i`.
fn naming_row(
    ui: &mut egui::Ui,
    naming: &mut Option<(usize, String)>,
    asked: &mut Option<Asked>,
    i: usize,
) {
    let Some((at, name)) = naming else {
        return;
    };
    if *at != i {
        return;
    }
    let (mut keep, mut cancel) = (false, false);
    ui.horizontal_wrapped(|ui| {
        ui.label("Name:");
        let field = egui::TextEdit::singleline(name)
            .hint_text("Kitchen")
            .desired_width(140.0);
        let response = ui.add(field);
        crate::text_menu::menu(&response, true);
        let named = !name.trim().is_empty();
        let button = ui.add_enabled(named, egui::Button::new("Keep"));
        keep = button.on_disabled_hover_text(NAME_FIRST).clicked();
        cancel = ui.button("Cancel").clicked();
    });
    if keep && let Some((i, name)) = naming.take() {
        *asked = Some(Asked::Keep(i, name.trim().to_owned()));
    } else if cancel {
        *naming = None;
    }
}

/// One line of a stop, set in: its mark while there is a run to show, then
/// `body`, which cannot be changed while the route runs. The line being
/// done has a bright background; under a line is why it failed, or what it
/// found.
fn line_row(
    ui: &mut egui::Ui,
    line: Option<&Line>,
    scroll: bool,
    running: bool,
    body: impl FnOnce(&mut egui::Ui),
) {
    let progress = line.map(|l| l.progress);
    let behind = ui.painter().add(egui::Shape::Noop);
    let row = ui.horizontal_wrapped(|ui| {
        ui.add_space(INDENT);
        if let Some(progress) = progress {
            ui.label(mark(progress));
        }
        if running {
            ui.disable();
        }
        body(ui);
    });
    let rect = row.response.rect.expand(2.0);
    if progress == Some(Progress::Now) {
        let fill = ui.visuals().selection.bg_fill;
        let shape = egui::Shape::rect_filled(rect, 3.0, fill);
        ui.painter().set(behind, shape);
    }
    let current = matches!(progress, Some(Progress::Now | Progress::Failed));
    if scroll && current {
        row.response.scroll_to_me(Some(egui::Align::Center));
    }
    let Some(line) = line else {
        return;
    };
    let under = match (&line.found, line.progress) {
        (_, Progress::Failed) if !line.why.is_empty() => Some((red(), line.why.as_str())),
        (Some(found), _) => Some((green(), found.as_str())),
        _ => None,
    };
    if let Some((colour, text)) = under {
        ui.horizontal_wrapped(|ui| {
            ui.add_space(INDENT + 16.0);
            ui.colored_label(colour, text);
        });
    }
}

/// The mark at the start of a line: done, being done, failed or to come.
fn mark(progress: Progress) -> RichText {
    match progress {
        Progress::ToCome => RichText::new("•").weak(),
        Progress::Now => RichText::new("▶").strong(),
        Progress::Done => RichText::new("✔").color(green()),
        Progress::Failed => RichText::new("✖").strong().color(red()),
    }
}

/// What is done at the stop `i`, in order, each to change or remove, with
/// its mark while there is a run to show, and a menu that adds more.
fn actions(ui: &mut egui::Ui, list: &mut List, i: usize, actions: &mut Vec<Action>) {
    let mut remove = None;
    let mut earlier = None;
    for (k, action) in actions.iter_mut().enumerate() {
        let line = list.board.and_then(|b| b.line(i, Some(k)));
        ui.push_id(k, |ui| {
            line_row(ui, line, list.scroll, list.running, |ui| {
                action_editor(ui, action, list.choices);
                // No reason needed: the first thing cannot go earlier.
                let up = ui.add_enabled(k > 0, egui::Button::new("⏶").small());
                if up.on_hover_text("Do it earlier").clicked() {
                    earlier = Some(k);
                }
                let gone = ui.small_button("✖").on_hover_text("Do not do this");
                if gone.clicked() {
                    remove = Some(k);
                }
            });
        });
    }
    if let Some(k) = earlier {
        actions.swap(k - 1, k);
    }
    if let Some(k) = remove {
        actions.remove(k);
    }
    ui.horizontal(|ui| {
        ui.add_space(INDENT);
        if list.running {
            ui.disable();
        }
        ui.menu_button("+ Do…", |ui| {
            let mut new = false;
            let chosen = add_menu(ui, list.choices, list.tool, &mut new);
            if new {
                *list.new_pose = true;
                ui.close();
            }
            if let Some(action) = chosen {
                actions.push(action);
                ui.close();
            }
        })
        .response
        .on_hover_text("Add something for the robot to do here");
    });
}

/// The menu of what the robot can do at a stop. "Make a new pose…" sets
/// `new_pose`, to open the Poses window. A straight line of the tool goes
/// to `tool` at first, where the tool is now.
fn add_menu(
    ui: &mut egui::Ui,
    choices: &Choices,
    tool: Option<[f64; 3]>,
    new_pose: &mut bool,
) -> Option<Action> {
    let mut chosen = None;
    // Every pose in one place: the 3D model's, then the arm's.
    let can_make = choices.model || choices.arm;
    if can_make || !choices.body.is_empty() {
        let poses = ui.menu_button("Take a pose", |ui| {
            // A name that both have is one pose of the body and the arm.
            for pose in &choices.body {
                let both = choices.poses.contains(pose);
                let text = match both {
                    true => format!("{pose} (body and arm)"),
                    false => pose.clone(),
                };
                if ui.button(text).clicked() {
                    chosen = Some(Action::Body(pose.clone()));
                }
            }
            if choices.arm {
                for pose in &choices.poses {
                    // Above, as one pose with the body's.
                    if choices.body.contains(pose) {
                        continue;
                    }
                    let text = format!("Arm: {}", pose_text(pose));
                    if ui.button(text).clicked() {
                        chosen = Some(Action::Arm(pose.clone()));
                    }
                }
            }
            if can_make {
                if !choices.body.is_empty() || choices.arm {
                    ui.separator();
                }
                let new = ui.button("Make a new pose…").on_hover_text(NEW_POSE);
                if new.clicked() {
                    *new_pose = true;
                }
            }
        });
        poses.response.on_hover_text(POSES);
    }
    // Only a maker's own command makes sense for these: a body pose is
    // for the 3D model.
    if choices.sits {
        let sit = ui.button("Sit down (the maker's command)");
        if sit.on_hover_text(MAKERS).clicked() {
            chosen = Some(Action::Sit);
        }
        let stand = ui.button("Stand up (the maker's command)");
        if stand.on_hover_text(MAKERS).clicked() {
            chosen = Some(Action::Stand);
        }
    }
    if choices.arm {
        if ui.button("Grip").clicked() {
            chosen = Some(Action::Grip(true));
        }
        if ui.button("Let go").clicked() {
            chosen = Some(Action::Grip(false));
        }
        let line = ui.button("Move the tool in a straight line");
        if line.on_hover_text(LINE).clicked() {
            // To centimetres, so that the numbers read well.
            let at = tool.unwrap_or([0.0, 0.0, 0.5]);
            let at = at.map(|v| (v * 100.0).round() / 100.0);
            chosen = Some(Action::Line(at, String::new()));
        }
        if choices.tools.len() > 1 {
            ui.menu_button("Use another tool", |ui| {
                for tool in &choices.tools {
                    if ui.button(tool.as_str()).clicked() {
                        chosen = Some(Action::Tool(tool.clone()));
                    }
                }
            });
        }
    }
    if ui.button("Take a photo").clicked() {
        chosen = Some(Action::Photo(Vec::new()));
    }
    if ui.button("Wait").clicked() {
        chosen = Some(Action::Wait(2.0));
    }
    if ui.button("Say something").clicked() {
        chosen = Some(Action::Say(String::new()));
    }
    if !choices.is_arm && ui.button("Find a thing").clicked() {
        chosen = Some(Action::Find(String::new(), None));
    }
    if !choices.is_arm && ui.button("Follow a person").clicked() {
        chosen = Some(Action::Follow("person".into()));
    }
    chosen
}

/// "Home" for the arm's home, and a saved pose by its name.
fn pose_text(pose: &str) -> &str {
    if pose == robo_msgs::HOME_POSE {
        "Home"
    } else {
        pose
    }
}

/// One thing done at a stop, with what can be chosen for it.
fn action_editor(ui: &mut egui::Ui, action: &mut Action, choices: &Choices) {
    match action {
        Action::Sit => {
            ui.label("Sit down");
        }
        Action::Stand => {
            ui.label("Stand up");
        }
        Action::Body(pose) => {
            ui.label("Take the body pose").on_hover_text(BODY);
            egui::ComboBox::from_id_salt("body")
                .selected_text(pose.clone())
                .show_ui(ui, |ui| {
                    for name in &choices.body {
                        ui.selectable_value(pose, name.clone(), name.as_str());
                    }
                });
        }
        Action::Arm(pose) => {
            ui.label("Move the arm to");
            egui::ComboBox::from_id_salt("pose")
                .selected_text(pose_text(pose).to_owned())
                .show_ui(ui, |ui| {
                    for name in &choices.poses {
                        ui.selectable_value(pose, name.clone(), pose_text(name));
                    }
                });
        }
        Action::Photo(names) => {
            ui.label("Take a photo");
            if choices.cameras.len() > 1 {
                for camera in &choices.cameras {
                    let mut on = names.is_empty() || names.contains(camera);
                    if ui.checkbox(&mut on, camera.as_str()).changed() {
                        tick(names, &choices.cameras, camera, on);
                    }
                }
            }
        }
        Action::Wait(seconds) => {
            ui.label("Wait");
            let field = egui::DragValue::new(seconds)
                .range(0.1..=MAX_WAIT)
                .speed(0.1)
                .suffix(" s");
            ui.add(field);
        }
        Action::Say(words) => text(ui, "Say", words, "hello"),
        Action::Find(words, then) => {
            text(ui, "Find", words, "crate");
            let mut go = then.is_some();
            let near = ui.checkbox(&mut go, "then go up to it");
            if near.on_hover_text(GO_NEAR).changed() {
                *then = go.then_some(APPROACH);
            }
            if let Some(metres) = then {
                ui.label("stopping");
                let field = egui::DragValue::new(metres)
                    .range(NEAREST..=FARTHEST)
                    .speed(0.1)
                    .suffix(" m in front of it");
                ui.add(field);
            }
        }
        Action::Follow(words) => {
            text(ui, "Follow", words, "person");
            ui.label("1.5 m behind it").on_hover_text(FOLLOW);
        }
        Action::Grip(true) => {
            ui.label("Grip");
        }
        Action::Grip(false) => {
            ui.label("Let go");
        }
        Action::Tool(tool) => {
            ui.label("Use the tool");
            egui::ComboBox::from_id_salt("tool")
                .selected_text(tool.clone())
                .show_ui(ui, |ui| {
                    for name in &choices.tools {
                        ui.selectable_value(tool, name.clone(), name.as_str());
                    }
                });
        }
        Action::Line(at, arm) => {
            let label = ui.label("Move the tool in a straight line to");
            label.on_hover_text(LINE);
            for (value, axis) in at.iter_mut().zip(["x ", "y ", "z "]) {
                let field = egui::DragValue::new(value)
                    .speed(0.01)
                    .prefix(axis)
                    .suffix(" m");
                ui.add(field).on_hover_text(IN_SCENE);
            }
            if choices.arms.len() > 1 {
                which_arm(ui, arm, &choices.arms);
            }
        }
    }
}

/// The chooser of the arm whose tool moves, for a robot with several:
/// `arm` is its name, empty for the first.
fn which_arm(ui: &mut egui::Ui, arm: &mut String, arms: &[String]) {
    ui.label("Arm:");
    let shown = match arm.as_str() {
        "" => arms.first().map_or("", String::as_str),
        name => name,
    };
    egui::ComboBox::from_id_salt("line arm")
        .selected_text(shown.to_owned())
        .show_ui(ui, |ui| {
            for (k, name) in arms.iter().enumerate() {
                // The first is kept without its name, as the first.
                let value = if k == 0 { String::new() } else { name.clone() };
                ui.selectable_value(arm, value, name.as_str());
            }
        });
}

/// A label and a short text to type.
fn text(ui: &mut egui::Ui, label: &str, words: &mut String, hint: &str) {
    ui.label(label);
    let field = egui::TextEdit::singleline(words)
        .hint_text(hint)
        .char_limit(Words::MAX)
        .desired_width(140.0);
    let response = ui.add(field);
    crate::text_menu::menu(&response, true);
}

/// How often the route runs.
#[derive(Clone, Copy, PartialEq)]
enum How {
    Once,
    Rounds,
    Forever,
}

impl How {
    fn of(plan: &RoutePlan) -> Self {
        match (plan.forever, plan.rounds) {
            (true, _) => How::Forever,
            (false, 0 | 1) => How::Once,
            (false, _) => How::Rounds,
        }
    }
}

/// Once, a number of rounds, or until it is stopped.
fn how_often(ui: &mut egui::Ui, plan: &mut RoutePlan) {
    let mut how = How::of(plan);
    let mut rounds = plan.rounds.max(2);
    ui.horizontal_wrapped(|ui| {
        ui.label("Run it");
        ui.radio_value(&mut how, How::Once, "once");
        ui.radio_value(&mut how, How::Rounds, "rounds:");
        let field = egui::DragValue::new(&mut rounds).range(2..=1000);
        let field = ui.add_enabled(how == How::Rounds, field);
        field.on_disabled_hover_text(ROUNDS_FIRST);
        let forever = ui.radio_value(&mut how, How::Forever, "keep going");
        forever.on_hover_text(FOREVER);
    });
    match how {
        How::Once => (plan.rounds, plan.forever) = (1, false),
        How::Rounds => (plan.rounds, plan.forever) = (rounds, false),
        How::Forever => plan.forever = true,
    }
}

/// Start or Stop, and what the route does now, or why it ended.
fn controls(ui: &mut egui::Ui, route: &mut Route, session: &mut Session, data: &Path) {
    ui.horizontal(|ui| {
        if route.run.is_some() {
            let stop = ui.button(RichText::new("⏹ Stop").color(orange()));
            if stop.on_hover_text(STOP).clicked() {
                session.stop();
                if let Some(mut run) = route.run.take() {
                    route.told.push(Told::Ended(Some(run.robot), STOPPED));
                    run.board.fail("you stopped it");
                    route.last = Some(run.board);
                }
                route.ended = Some(STOPPED.into());
            }
            return;
        }
        let ready = !route.plan.stops.is_empty() && session.can_move();
        let start = egui::Button::new(RichText::new("▶ Start").strong());
        let start = ui.add_enabled(ready, start).on_hover_text(START);
        let why = if session.can_move() { NOTHING } else { LISTENS };
        if start.on_disabled_hover_text(why).clicked() {
            route.start(session, data);
        }
    });
    if let Some(run) = &route.run {
        ui.label(RichText::new(run.status(session)).strong());
    } else if let Some(ended) = &route.ended {
        ui.weak(ended.as_str());
    }
}

/// Where the photos went, with a button that opens their folder, or why one
/// was not saved.
fn photos_note(ui: &mut egui::Ui, photos: &mut Photos) {
    if photos.saving > 0 {
        ui.weak("Saving photos…");
        ui.ctx().request_repaint_after(Duration::from_millis(200));
    }
    let mut open = None;
    if let Some((folder, count)) = &photos.saved {
        ui.horizontal_wrapped(|ui| {
            let name = folder.file_name().unwrap_or_default().to_string_lossy();
            let text = match *count {
                1 => format!("1 photo saved in captures/{name}"),
                n => format!("{n} photos saved in captures/{name}"),
            };
            ui.label(text).on_hover_text(folder.display().to_string());
            if ui.small_button("Open folder").clicked() {
                open = Some(folder.clone());
            }
        });
    }
    if let Some(problem) = &photos.problem {
        ui.colored_label(orange(), problem.as_str());
    }
    if let Some(folder) = open
        && let Err(e) = crate::update::try_open(&folder)
    {
        let place = folder.display();
        photos.problem = Some(format!("The folder cannot be opened ({e}). It is {place}"));
    }
}

/// The floor seen from above, with the map's walls, kept until the map, the
/// floor or the room for it changes.
struct Picture {
    /// The map that it shows.
    map: Arc<Vec<[f64; 2]>>,
    /// The size of the floor, in metres.
    floor: [f32; 2],
    /// Where it is drawn, in points.
    rect: egui::Rect,
    built: Instant,
    /// The middle of what it shows, in metres.
    middle: [f64; 2],
    /// Points per metre.
    scale: f32,
    walls: Walls,
}

impl Picture {
    /// Fits the floor and `map` into `rect`, with half a metre to spare. The
    /// walls of `before` are drawn over.
    fn new(
        map: Arc<Vec<[f64; 2]>>,
        floor: [f32; 2],
        rect: egui::Rect,
        built: Instant,
        before: Option<Picture>,
    ) -> Self {
        let [fx, fy] = floor.map(|v| f64::from(v.max(2.0)) / 2.0);
        let (mut low, mut high) = ([-fx, -fy], [fx, fy]);
        for &[x, y] in map.iter() {
            low = [low[0].min(x), low[1].min(y)];
            high = [high[0].max(x), high[1].max(y)];
        }
        let size = [high[0] - low[0] + 1.0, high[1] - low[1] + 1.0];
        let fit = |room: f32, metres: f64| room / metres as f32;
        let scale = fit(rect.width(), size[0]).min(fit(rect.height(), size[1]));
        let middle = [(low[0] + high[0]) / 2.0, (low[1] + high[1]) / 2.0];
        let mut picture = Self {
            map,
            floor,
            rect,
            built,
            middle,
            scale,
            walls: Walls::default(),
        };
        let side = (CELL as f32 * scale).max(1.5);
        let from_corner = |p: &[f64; 2]| (picture.at(*p) - rect.min).to_pos2();
        let cells = picture.map.iter().map(from_corner).collect();
        let before = before.map(|b| b.walls);
        picture.walls = Walls::new(rect.size(), cells, side, before);
        picture
    }

    /// Where the point `[x, y]` of the floor is drawn, with x to the right
    /// and y up.
    fn at(&self, [x, y]: [f64; 2]) -> egui::Pos2 {
        let dx = (x - self.middle[0]) as f32 * self.scale;
        let dy = (y - self.middle[1]) as f32 * self.scale;
        self.rect.center() + egui::vec2(dx, -dy)
    }

    /// The point of the floor that is drawn at `at`.
    fn floor_at(&self, at: egui::Pos2) -> [f64; 2] {
        let d = (at - self.rect.center()) / self.scale.max(1e-3);
        let (x, y) = (f64::from(d.x), f64::from(d.y));
        [self.middle[0] + x, self.middle[1] - y]
    }
}

/// The map, the floor and the size of the room that a picture shows, and
/// when it was made.
type Shown<'a> = (&'a Arc<Vec<[f64; 2]>>, [f32; 2], egui::Vec2, Instant);

/// Whether the picture must be made again: another map, floor or size of
/// room. A
/// map that grows is drawn again twice a second at most, and one that was
/// cleared at once.
fn stale(
    kept: Option<Shown<'_>>,
    map: &Arc<Vec<[f64; 2]>>,
    floor: [f32; 2],
    rect: egui::Rect,
    now: Instant,
) -> bool {
    let Some((shown, size, room, built)) = kept else {
        return true;
    };
    if room != rect.size() || size != floor {
        return true;
    }
    if Arc::ptr_eq(shown, map) {
        return false;
    }
    map.is_empty() || now.saturating_duration_since(built) >= REDRAW
}

/// The map from above, with the floor, the places, the route and the robot.
/// A click adds a spot, a drag from it sets the way to face, a drag on a
/// spot moves it, and a right-click removes it.
fn map_picture(ui: &mut egui::Ui, route: &mut Route, session: &mut Session) {
    let width = ui.available_width().max(120.0);
    let size = egui::vec2(width, PICTURE_HEIGHT);
    let running = route.run.is_some();
    let sense = if running {
        egui::Sense::hover()
    } else {
        egui::Sense::click_and_drag()
    };
    let (rect, response) = ui.allocate_exact_size(size, sense);
    if ui.is_rect_visible(rect) {
        let floor = session.sim().floor();
        let now = Instant::now();
        let map = &session.view.map;
        let kept = route.picture.as_ref();
        let shown = kept.map(|p| (&p.map, p.floor, p.rect.size(), p.built));
        if stale(shown, map, floor, rect, now) {
            let before = route.picture.take();
            route.picture = Some(Picture::new(map.clone(), floor, rect, now, before));
        }
        if let Some(mut picture) = route.picture.take() {
            // Scrolled: the same picture, somewhere else.
            picture.rect = rect;
            picture.walls.prepare(ui.ctx());
            if !running {
                mouse(ui, &response, &picture, route, session);
            }
            draw(ui, &picture, route, session);
            route.picture = Some(picture);
        }
    }
    if !running {
        ui.weak(MARK_HINT);
    }
}

/// What the mouse does on the map.
fn mouse(
    ui: &egui::Ui,
    response: &egui::Response,
    picture: &Picture,
    route: &mut Route,
    session: &mut Session,
) {
    let pointer = ui.input(|i| i.pointer.latest_pos());
    if response.drag_started()
        && let Some(from) = ui.input(|i| i.pointer.press_origin())
    {
        route.grab = Some(match route.spot_near(picture, from) {
            Some(i) => Grab::Move(i),
            None => Grab::New(from),
        });
    }
    if response.dragged()
        && let (Some(Grab::Move(i)), Some(to)) = (route.grab, pointer)
    {
        route.move_spot(i, picture.floor_at(to));
    }
    if response.drag_stopped()
        && let Some(Grab::New(from)) = route.grab.take()
    {
        let to = pointer.unwrap_or(from);
        let heading = (to.distance(from) > TURN_DRAG).then(|| {
            let ([x0, y0], [x1, y1]) = (picture.floor_at(from), picture.floor_at(to));
            (y1 - y0).atan2(x1 - x0).to_degrees()
        });
        route.add_spot(picture.floor_at(from), heading, session);
    }
    let at = response.interact_pointer_pos().or(pointer);
    if response.clicked()
        && let Some(at) = at
        && route.spot_near(picture, at).is_none()
    {
        route.add_spot(picture.floor_at(at), None, session);
    }
    if response.secondary_clicked()
        && let Some(at) = at
        && let Some(i) = route.spot_near(picture, at)
    {
        route.plan.stops.remove(i);
        route.naming = None;
        route.changed();
    }
}

/// Draws the picture: the floor, the walls, the places, the route's stops
/// joined in order, the spot being added, and the robot with its way.
fn draw(ui: &egui::Ui, picture: &Picture, route: &Route, session: &Session) {
    let painter = ui.painter_at(picture.rect);
    let looks = ui.visuals();
    painter.rect_filled(picture.rect, 4.0, looks.extreme_bg_color);
    let [fx, fy] = picture.floor.map(|v| f64::from(v) / 2.0);
    let floor = egui::Rect::from_two_pos(picture.at([-fx, -fy]), picture.at([fx, fy]));
    painter.rect_filled(floor, 0.0, looks.faint_bg_color);
    picture.walls.show(&painter, picture.rect);
    let flat = |p: &[f64; 3]| picture.at([p[0], p[1]]);
    for pair in session.view.path.windows(2) {
        painter.line_segment([flat(&pair[0]), flat(&pair[1])], Stroke::new(2.0, PATH));
    }
    for place in &session.places {
        let at = picture.at([f64::from(place.at[0]), f64::from(place.at[1])]);
        painter.circle_filled(at, 3.5, PLACE);
    }
    let current = route.run.as_ref().and_then(|r| r.current_stop(session));
    let mut last = None;
    for mark in route.plan.marks(&session.places) {
        let at = flat(&mark.at);
        if let Some(before) = last {
            painter.line_segment([before, at], Stroke::new(1.5, SPOT));
        }
        last = Some(at);
        if let Some(heading) = mark.heading {
            let (sin, cos) = (heading.to_radians() as f32).sin_cos();
            let ahead = at + egui::vec2(cos, -sin) * 14.0;
            painter.line_segment([at, ahead], Stroke::new(2.0, SPOT));
        }
        let colour = if mark.spot.is_some() { SPOT } else { PLACE };
        painter.circle_filled(at, 7.0, colour);
        if current == Some(mark.stop) {
            painter.circle_stroke(at, 10.0, Stroke::new(2.0, ROBOT));
        }
        if let Some(n) = mark.spot {
            let font = FontId::proportional(10.0);
            painter.text(at, Align2::CENTER_CENTER, n, font, Color32::BLACK);
        }
    }
    if let Some(Grab::New(from)) = route.grab
        && let Some(to) = ui.input(|i| i.pointer.latest_pos())
    {
        painter.circle_filled(from, 7.0, SPOT);
        if to.distance(from) > TURN_DRAG {
            painter.arrow(from, to - from, Stroke::new(2.0, SPOT));
        }
    }
    if let Some(pose) = session.pose() {
        let at = flat(&pose.position);
        let (sin, cos) = (pose.yaw() as f32).sin_cos();
        painter.circle_filled(at, 5.0, ROBOT);
        let ahead = at + egui::vec2(cos, -sin) * 12.0;
        painter.line_segment([at, ahead], Stroke::new(2.0, ROBOT));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn place(name: &str, at: [f32; 3], heading: Option<f32>) -> Place {
        Place {
            name: name.into(),
            at,
            heading,
        }
    }

    /// A walking robot with two cameras, front and back.
    fn dog() -> RobotConfig {
        let text = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.3, 0.4]\nmass = 15.0\n\
                    max_speed = 1.5\nmax_accel = 1.0\nmax_turn = 1.5\n\
                    [[type.legged.camera]]\nname = \"front\"\nposition = [0.3, 0.0, 0.3]\n\
                    [[type.legged.camera]]\nname = \"back\"\nposition = [-0.3, 0.0, 0.3]\n";
        RobotConfig::parse(text).unwrap()
    }

    fn route() -> Vec<Stop> {
        vec![
            Stop {
                actions: vec![Action::Sit, Action::Photo(vec!["back".into()])],
                ..Stop::spot([1.0, 2.0, 0.0], Some(90.0))
            },
            Stop::place("Kitchen"),
            Stop {
                actions: vec![Action::Wait(2.0)],
                ..Stop::spot([3.0, 0.0, 0.0], None)
            },
            Stop {
                actions: vec![Action::Stand],
                ..Stop::default()
            },
        ]
    }

    #[test]
    fn each_robot_keeps_a_route_of_its_own() {
        let mut route = Route::default();
        let mine = RoutePlan {
            stops: vec![Stop::place("Door")],
            ..RoutePlan::default()
        };
        let others = BTreeMap::from([("helper".to_owned(), mine.clone())]);
        route.set_plans(RoutePlan::default(), others);
        // The first robot's shows, and the helper's is kept to save.
        assert!(route.plan.is_empty());
        assert_eq!(route.plan_of("helper"), Some(&mine));
        assert_eq!(route.other_plans().len(), 1);
        assert!(route.plan_of(MAIN).is_some_and(RoutePlan::is_empty));
        // As opened: nothing to save. A new stop is, until it is saved.
        assert!(!route.unsaved());
        route.add(Stop::place("Kitchen"));
        assert!(route.unsaved());
        route.mark_saved();
        assert!(!route.unsaved());
        route.plan.stops.clear();
        assert!(route.unsaved());
    }

    #[test]
    fn spots_are_named_by_their_order() {
        let names = stop_names(&route());
        assert_eq!(names, ["Spot 1", "Kitchen", "Spot 2", "Stop 4"]);
        let places = [place("Kitchen", [5.0, 5.0, 0.0], Some(180.0))];
        let plan = RoutePlan {
            stops: route(),
            ..RoutePlan::default()
        };
        let marks: Vec<Mark> = plan.marks(&places).collect();
        let spots: Vec<_> = marks.iter().map(|m| (m.stop, m.spot)).collect();
        assert_eq!(spots, [(0, Some(1)), (1, None), (2, Some(2))]);
        assert_eq!(marks[1].heading, Some(180.0));
        // A place that is not in the scene is not drawn.
        assert_eq!(plan.marks(&[]).count(), 2);
    }

    #[test]
    fn a_round_goes_to_each_stop_then_does_what_is_listed() {
        let places = [place("Kitchen", [5.0, 5.0, 0.0], None)];
        let steps = round_steps(&route(), &places, &dog()).unwrap();
        let stops: Vec<usize> = steps.iter().map(|(stop, _)| *stop).collect();
        assert_eq!(stops, [0, 0, 0, 1, 2, 2, 3]);
        let Step::Go(first) = steps[0].1 else {
            panic!("it goes to the first spot first");
        };
        assert!((first.yaw() - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        assert_eq!(steps[1].1, Step::Sit);
        assert_eq!(steps[2].1, Step::Photo(Cameras(2)));
        let kitchen = steps[3].1.pose().map(|p| p.position);
        assert_eq!(kitchen, Some([5.0, 5.0, 0.0]));
        assert_eq!(steps[5].1, Step::Wait(2.0));
        assert_eq!(steps[6].1, Step::Stand);
        assert_eq!(photo_stop(&steps, 0), Some(0));
        assert_eq!(photo_stop(&steps, 1), None);
        // A place that is gone, or a camera that is not there, is told.
        let missing = round_steps(&route(), &[], &dog()).unwrap_err();
        assert!(missing.contains("Kitchen"), "{missing}");
        let side = [Stop {
            actions: vec![Action::Photo(vec!["side".into()])],
            ..Stop::default()
        }];
        let wrong = round_steps(&side, &[], &dog()).unwrap_err();
        assert!(wrong.starts_with("At Stop 1: "), "{wrong}");
        let silent = [Stop {
            actions: vec![Action::Say("  ".into())],
            ..Stop::default()
        }];
        assert!(round_steps(&silent, &[], &dog()).is_err());
    }

    #[test]
    fn a_spot_kept_as_a_place_works_before_the_scene_is_saved() -> anyhow::Result<()> {
        let mut stop = Stop::spot([1.0, 2.0, 0.0], Some(90.0));
        stop.actions.push(Action::Sit);
        stop.keep_as("Desk");
        let plan = RoutePlan {
            stops: vec![stop],
            ..RoutePlan::default()
        };
        assert_eq!(stop_names(&plan.stops), ["Desk"]);
        // Not in the scene yet: it goes to its spot.
        let steps = round_steps(&plan.stops, &[], &dog()).unwrap();
        let Step::Go(spot) = steps[0].1 else {
            panic!("it goes to the spot first");
        };
        assert_eq!(spot.position, [1.0, 2.0, 0.0]);
        assert_eq!(steps[1].1, Step::Sit);
        let marks: Vec<Mark> = plan.marks(&[]).collect();
        assert_eq!((marks[0].at, marks[0].spot), ([1.0, 2.0, 0.0], None));
        // Once the scene has it, the scene's place counts.
        let places = [place("Desk", [4.0, 0.0, 0.0], None)];
        let steps = round_steps(&plan.stops, &places, &dog()).unwrap();
        let desk = steps[0].1.pose().map(|p| p.position);
        assert_eq!(desk, Some([4.0, 0.0, 0.0]));
        // A project saved in between opens with both.
        let text = toml::to_string(&plan)?;
        assert_eq!(toml::from_str::<RoutePlan>(&text)?, plan, "{text}");
        Ok(())
    }

    #[test]
    fn the_status_tells_what_the_robot_does() {
        let photo = Step::Photo(Cameras::all());
        assert_eq!(doing(&photo, "Spot 1"), "taking a photo at Spot 1");
        let go = Step::Go(Pose::at([1.0, 0.0, 0.0]));
        assert_eq!(doing(&go, "Spot 2"), "going to Spot 2");
        let near = Step::Approach(Words::new("printer").unwrap(), 2.0);
        assert_eq!(doing(&near, "Spot 2"), "going near the printer");
        assert_eq!(capital("going to Spot 2"), "Going to Spot 2");
    }

    #[test]
    fn photos_are_named_by_round_stop_and_camera() {
        let name = photo_name(Some(2), "Spot 1", "front");
        assert_eq!(name, "round 2 - Spot 1 - front");
        assert_eq!(photo_name(None, "", "camera"), "camera");
        let safe = photo_name(Some(1), "Lab: A/B", "cam");
        assert_eq!(safe, "round 1 - Lab- A-B - cam");
    }

    #[test]
    fn cameras_stay_ticked_until_one_is_left() {
        let all = ["front".to_owned(), "back".to_owned()];
        let mut names = Vec::new();
        tick(&mut names, &all, "back", false);
        assert_eq!(names, ["front"]);
        tick(&mut names, &all, "front", false);
        assert_eq!(names, ["front"], "the last one stays");
        tick(&mut names, &all, "back", true);
        assert!(names.is_empty(), "all of them");
    }

    #[test]
    fn an_old_patrol_becomes_a_route() {
        let stops = ["b".to_owned(), "a".to_owned(), "c".to_owned()];
        let plan = RoutePlan::from_patrol(&stops, &["a".to_owned()], 5.0, 0, true);
        let names: Vec<&str> = plan.stops.iter().map(|s| s.place.as_str()).collect();
        assert_eq!(names, ["b", "c"]);
        assert_eq!(plan.stops[0].actions, [Action::Wait(5.0)]);
        assert_eq!((plan.rounds, plan.forever), (1, true));
        let still = RoutePlan::from_patrol(&stops, &[], 0.0, 3, false);
        assert!(still.stops.iter().all(|s| s.actions.is_empty()));
        assert_eq!(still.rounds, 3);
    }

    #[test]
    fn old_steps_become_a_route() -> anyhow::Result<()> {
        let goals = [
            Goal::Say {
                say: Words::new("start")?,
            },
            Goal::At([1.0, 2.0, 0.0]),
            Goal::Wait { wait: 1.5 },
            Goal::Posture(Posture::Sit),
            Goal::Facing {
                at: [3.0, 0.0, 0.0],
                heading: 90.0,
            },
            Goal::Hand(Hand::Close),
            Goal::Pose {
                pose: Words::new("up")?,
            },
            Goal::Line {
                line: [0.4, 0.0, 0.3],
                arm: None,
            },
        ];
        let (plan, left_out) = RoutePlan::from_goals(&goals, false);
        assert_eq!(left_out, 0);
        let wheres: Vec<Where> = plan.stops.iter().map(Stop::place_of).collect();
        let expected = [
            Where::Here,
            Where::Spot([1.0, 2.0, 0.0], None),
            Where::Spot([3.0, 0.0, 0.0], Some(90.0)),
        ];
        assert_eq!(wheres, expected);
        assert_eq!(plan.stops[0].actions, [Action::Say("start".into())]);
        assert_eq!(plan.stops[1].actions, [Action::Wait(1.5), Action::Sit]);
        // A straight line of the tool is kept, with its point.
        let line = Action::Line([0.4, 0.0, 0.3], String::new());
        let mut last = vec![Action::Grip(true), Action::Arm("up".into())];
        last.push(line.clone());
        assert_eq!(plan.stops[2].actions, last);
        let (arm, left_out) = RoutePlan::from_goals(&goals, true);
        assert_eq!((arm.stops.len(), left_out), (1, 2));
        assert_eq!(arm.stops[0].actions.last(), Some(&line));
        // That of another arm keeps the arm's name.
        let left = [Goal::Line {
            line: [0.1, 0.2, 0.3],
            arm: Some(Words::new("left")?),
        }];
        let (plan, _) = RoutePlan::from_goals(&left, false);
        let left = [Action::Line([0.1, 0.2, 0.3], "left".into())];
        assert_eq!(plan.stops[0].actions, left);
        Ok(())
    }

    #[test]
    fn a_route_reads_as_it_was_written() -> anyhow::Result<()> {
        let mut stops = route();
        stops[1].actions = vec![
            Action::Arm("up".into()),
            Action::Grip(false),
            Action::Tool("suction".into()),
            Action::Find("red crate".into(), None),
            Action::Find("printer".into(), Some(1.5)),
            Action::Body("wave".into()),
            Action::Say("hello".into()),
            Action::Photo(Vec::new()),
            Action::Line([0.4, -0.1, 0.25], String::new()),
            Action::Line([1.0, 2.0, 0.5], "left".into()),
        ];
        let plan = RoutePlan {
            rounds: 3,
            forever: false,
            stops,
        };
        let text = toml::to_string(&plan)?;
        assert_eq!(toml::from_str::<RoutePlan>(&text)?, plan, "{text}");
        let wrong = "[[stops]]\n[[stops.actions]]\ndo = \"dance\"\n";
        assert!(toml::from_str::<RoutePlan>(wrong).is_err());
        // A find of an older project, without a distance, only finds.
        let old = "[[stops]]\n[[stops.actions]]\ndo = \"find\"\nname = \"printer\"\n";
        let old = toml::from_str::<RoutePlan>(old)?;
        let printer = [Action::Find("printer".into(), None)];
        assert_eq!(old.stops[0].actions, printer);
        // A straight line needs its point.
        let pointless = "[[stops]]\n[[stops.actions]]\ndo = \"line\"\n";
        assert!(toml::from_str::<RoutePlan>(pointless).is_err());
        Ok(())
    }

    #[test]
    fn a_straight_line_moves_the_tool_of_the_arm_chosen() -> anyhow::Result<()> {
        let one = |cfg: &RobotConfig, arm: &str| {
            let line = Action::Line([1.0, 2.0, 0.5], arm.to_owned());
            let stops = [Stop {
                actions: vec![line],
                ..Stop::default()
            }];
            round_steps(&stops, &[], cfg).map(|steps| steps[0].1)
        };
        let mut cfg = dog();
        let armless = one(&cfg, "").unwrap_err();
        assert!(armless.contains("no arm"), "{armless}");
        // The walking robot with an arm, and another called "left".
        let arm6 = RobotConfig::parse(include_str!("../../../robots/arm6.toml"))?;
        let RobotKind::Arm(arm) = arm6.kind else {
            anyhow::bail!("an arm");
        };
        let RobotKind::Legged(legged) = &mut cfg.kind else {
            anyhow::bail!("a walking robot");
        };
        let mut left = arm.clone();
        left.name = "left".into();
        legged.arm = Some(arm);
        legged.more_arms.push(left);
        let mut down = Pose::at([1.0, 2.0, 0.5]);
        down.orientation = DOWN;
        assert_eq!(one(&cfg, ""), Ok(Step::Line(down)));
        let called = Words::new("left")?;
        assert_eq!(one(&cfg, "left"), Ok(Step::LineOf(called, down)));
        let unknown = one(&cfg, "right").unwrap_err();
        assert!(unknown.contains("'right'"), "{unknown}");
        // As the list of steps has it.
        let text = step_text(&Step::Line(down), "Spot 1");
        assert_eq!(text, "Move the tool in a straight line");
        Ok(())
    }

    #[test]
    fn a_find_can_go_up_to_the_thing_and_a_body_pose_is_a_step() -> anyhow::Result<()> {
        let mut cfg = dog();
        let wave = BTreeMap::from([("hip".to_owned(), 0.5)]);
        if let Some(skin) = cfg.skin_mut() {
            skin.poses.insert("wave".into(), wave);
        }
        let stops = [Stop {
            actions: vec![
                Action::Find("printer".into(), Some(2.0)),
                Action::Find("crate".into(), None),
                Action::Body("wave".into()),
            ],
            ..Stop::default()
        }];
        let steps = round_steps(&stops, &[], &cfg).unwrap();
        let only: Vec<Step> = steps.iter().map(|(_, step)| *step).collect();
        let printer = Words::new("printer")?;
        let expected = [
            Step::Find(printer),
            Step::Approach(printer, 2.0),
            Step::Find(Words::new("crate")?),
            Step::Body(Words::new("wave")?),
        ];
        assert_eq!(only, expected);
        // Too near is made safe, and a pose that the robot lacks is told.
        let mut near = stops.clone();
        near[0].actions[0] = Action::Find("printer".into(), Some(0.0));
        let steps = round_steps(&near, &[], &cfg).unwrap();
        assert_eq!(steps[1].1, Step::Approach(printer, NEAREST));
        let unknown = round_steps(&stops, &[], &dog()).unwrap_err();
        assert!(unknown.contains("'wave'"), "{unknown}");
        Ok(())
    }

    #[test]
    fn each_line_of_a_stop_shows_how_far_the_run_is() {
        let mut stops = route();
        let find = Action::Find("printer".into(), Some(2.0));
        stops[2].actions.insert(0, find);
        let places = [place("Kitchen", [5.0, 5.0, 0.0], None)];
        let steps = round_steps(&stops, &places, &dog()).unwrap();
        let names = stop_names(&stops);
        let mut board = Board::new(&steps, &names, stops, Some(2));
        let lines: Vec<_> = (board.lines.iter())
            .map(|l| (l.stop, l.action, l.text.as_str()))
            .collect();
        let expected = [
            (0, None, "Go to Spot 1"),
            (0, Some(0), "Sit down"),
            (0, Some(1), "Take a photo"),
            (1, None, "Go to Kitchen"),
            (2, None, "Go to Spot 2"),
            (2, Some(0), "Find the printer"),
            (2, Some(1), "Wait 2.0 s"),
            (3, Some(0), "Stand up"),
        ];
        assert_eq!(lines, expected);
        // The Find and the going up to it are one line.
        assert_eq!(board.of, [0, 1, 2, 3, 4, 5, 5, 6, 7]);
        let stand = board.line(3, Some(0)).map(|l| l.text.as_str());
        assert_eq!(stand, Some("Stand up"));
        assert!(board.line(1, Some(0)).is_none(), "Kitchen does nothing");
        assert!(board.line(3, None).is_none(), "the robot stays there");
        assert_eq!(board.title, "Round 1 of 2");
        assert_eq!(board.lines[0].progress, Progress::Now);
        assert_eq!(board.told, [0]);
        board.told.clear();
        for k in 0..5 {
            board.done(k, None);
            board.reach(k + 1);
        }
        let printer = "Found the printer, at x 1.0  y 2.0";
        board.done(5, Some(printer.into()));
        board.reach(6);
        assert_eq!(board.lines[5].progress, Progress::Now, "going up to it");
        assert_eq!(board.told, [1, 2, 3, 4, 5], "each line once");
        board.done(6, None);
        board.reach(7);
        board.fail("no picture yet");
        let progress: Vec<Progress> = board.lines.iter().map(|l| l.progress).collect();
        assert!(progress[..6].iter().all(|p| *p == Progress::Done));
        assert_eq!(progress[6..], [Progress::Failed, Progress::ToCome]);
        assert_eq!(board.lines[5].found.as_deref(), Some(printer));
        assert_eq!(board.lines[6].why, "no picture yet");
        // The next round starts over.
        board.restart(2, Some(2));
        assert_eq!(board.title, "Round 2 of 2");
        assert!(board.lines[5].found.is_none());
        assert_eq!(board.lines[1].progress, Progress::ToCome);
        assert_eq!((board.at, board.lines[0].progress), (0, Progress::Now));
    }

    #[test]
    fn what_a_route_found_is_marked_until_it_starts_again_or_changes() {
        let places = [place("Kitchen", [5.0, 5.0, 0.0], None)];
        let steps = round_steps(&route(), &places, &dog()).unwrap();
        let plan = RoutePlan {
            stops: route(),
            ..RoutePlan::default()
        };
        let mut board = Board::new(&steps, &stop_names(&route()), route(), Some(1));
        assert_eq!(finder(None, Some(&board), &plan), None, "nothing found yet");
        board.found = Some(2);
        assert_eq!(finder(None, Some(&board), &plan), Some(2));
        // A new round keeps it, until the next Find.
        board.restart(2, None);
        assert_eq!(finder(None, Some(&board), &plan), Some(2));
        assert_eq!(finder(None, None, &plan), None, "started again");
        let changed = RoutePlan {
            stops: route()[..2].to_vec(),
            ..RoutePlan::default()
        };
        assert_eq!(finder(None, Some(&board), &changed), None, "another route");
    }

    #[test]
    fn the_map_picture_is_made_again_only_when_needed() {
        let map = Arc::new(vec![[1.0, 2.0]]);
        let rect = egui::Rect::from_min_size(egui::pos2(0.0, 0.0), egui::vec2(200.0, 100.0));
        let built = Instant::now();
        let (soon, later) = (built + Duration::from_millis(100), built + REDRAW);
        let floor = [10.0, 8.0];
        let kept = Some((&map, floor, rect.size(), built));
        assert!(stale(None, &map, floor, rect, soon));
        assert!(!stale(kept, &map, floor, rect, later), "the same map");
        let grown = Arc::new(vec![[1.0, 2.0], [3.0, 4.0]]);
        assert!(
            !stale(kept, &grown, floor, rect, soon),
            "twice a second at most"
        );
        assert!(stale(kept, &grown, floor, rect, later));
        assert!(stale(kept, &map, [12.0, 8.0], rect, soon), "another floor");
        let moved = rect.translate(egui::vec2(0.0, 30.0));
        assert!(!stale(kept, &map, floor, moved, soon), "scrolled");
        let picture = Picture::new(grown, floor, rect, built, None);
        let back = picture.floor_at(picture.at([3.0, -2.0]));
        assert!((back[0] - 3.0).abs() < 1e-4 && (back[1] + 2.0).abs() < 1e-4);
        assert!(rect.contains(picture.at([5.0, 4.0])), "the floor's corner");
    }
}
