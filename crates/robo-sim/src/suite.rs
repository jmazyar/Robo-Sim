//! Test suites (`suites/*.toml`): the same mission many times, each time a
//! little different. Every run follows from its seed, so a failed one can be
//! repeated exactly.

use crate::robots::Robot;
use crate::scene::{BoxItem, Scene, Surface, Zone};
use crate::{Carry, Faults, MOST_ROBOTS, Noise, Runner, STEPS_PER_SECOND, Simulation};
use anyhow::{Context, ensure};
use robo_brain::{Brain, State, kinematics::Chain};
use robo_msgs::{ArmPlanner, DriveMethod, Localization, MapMethod, Navigation, Planner};
use robo_msgs::{Pose, RobotConfig, RobotKind, Step, ToolName, Words};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

/// Its idea of where it is must be this close to where it really is, in
/// metres, or it counts as lost.
const LOST: f64 = 0.5;

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Suite {
    pub name: String,
    /// Relative to the suite file.
    pub robot: PathBuf,
    pub scene: PathBuf,
    #[serde(default = "runs")]
    pub runs: u64,
    /// Where to go, one after the other: x, y, z in metres. For an arm, where
    /// to move the tool, from the arm's base, "close" and "open" for its
    /// gripper, which are "on" and "off" for other tools, or `{ tool =
    /// "suction" }` to fit another tool. Any robot also takes `{ wait = 2.0 }`
    /// and `{ say = "hello" }`, and those that turn `{ find = "crate" }`.
    pub goals: Vec<Goal>,
    #[serde(default)]
    pub vary: Vary,
    #[serde(default)]
    pub faults: Faults,
    #[serde(default)]
    pub pass: Pass,
    /// What must hold too, such as where a box ends up.
    #[serde(default)]
    pub expect: Vec<Expect>,
    /// More robots in every run, written `[[other]]`, each with goals of its
    /// own.
    #[serde(default, rename = "other")]
    pub others: Vec<Other>,
}

/// Another robot in every run, written `[[other]]` with its `name` and its
/// `goals`, which it visits one after the other while the first robot visits
/// its own. It is the scene's `[[robot]]` with that name, made from the robot
/// file of that name beside the suite's robot file, unless `file`, relative
/// to the suite file, and `start` say otherwise. Its start does not vary.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Other {
    pub name: String,
    pub file: Option<PathBuf>,
    /// x and y in metres, and the heading in degrees.
    pub start: Option<[f32; 3]>,
    #[serde(default)]
    pub goals: Vec<Goal>,
}

/// Where `other` starts: as the suite says, or else as the scene does.
fn other_start(other: &Other, scene: &Scene) -> Option<[f32; 3]> {
    (other.start).or_else(|| scene.robot(&other.name).map(|r| r.start))
}

/// The robot file called `name` in the folder `robots`: `name.toml`, or
/// `robot.toml` in a folder of that name.
fn robot_file(robots: &Path, name: &str) -> PathBuf {
    let name = name.trim();
    let inside = robots.join(name).join("robot.toml");
    match inside.is_file() {
        true => inside,
        false => robots.join(format!("{name}.toml")),
    }
}

/// Why a robot's brain has not reached its goal yet, if it knows.
fn slow(brain: &dyn Brain) -> &str {
    brain.reason().unwrap_or(match brain.state() {
        State::Blocked => "no way to the goal",
        State::NoSensors => "no sensor data",
        _ => "too slow",
    })
}

/// Something that a run must do besides reaching its goals, written as
/// `[[expect]]` with `thing = "crate"` and `ends_in = "Zone B"`, or with
/// `never_in = "Aisle"`. The thing is the robot unless it says another: the
/// name of things in the scene, such as "crate". Zones are the scene's.
/// Or, with `state = "door main open"`, how one of the scene's doors,
/// valves, gauges, buttons, conveyors, lifts or docks must be at the end,
/// or with `state = "battery above 20"`, the robot's battery.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Expect {
    #[serde(default = "robot")]
    pub thing: String,
    pub ends_in: Option<String>,
    pub never_in: Option<String>,
    /// Such as "door main open", "valve v1 at 90" in degrees or "lift
    /// platform at 1.2" in metres, or "battery above 20" in percent: see
    /// `Simulation::thing_holds`.
    pub state: Option<String>,
}

fn robot() -> String {
    "robot".into()
}

impl Expect {
    /// Its zone, and whether the thing must never be in it, rather than end
    /// in it.
    fn zone<'a>(&self, scene: &'a Scene) -> anyhow::Result<(&'a Zone, bool)> {
        let (name, never) = match (&self.ends_in, &self.never_in) {
            (Some(name), None) => (name, false),
            (None, Some(name)) => (name, true),
            _ => anyhow::bail!("each [[expect]] needs either ends_in or never_in"),
        };
        let zone = (scene.zone(name)).with_context(|| format!("the scene has no zone '{name}'"))?;
        Ok((zone, never))
    }

    /// Where the thing is on the floor, or all the things with its name.
    fn spots(&self, sim: &Simulation) -> Vec<[f64; 2]> {
        if self.thing.eq_ignore_ascii_case("robot") {
            let [x, y, _] = sim.pose_of(0).position;
            return vec![[x, y]];
        }
        sim.found(&self.thing)
    }
}

/// What went against what was expected, if anything. `end`: the mission is
/// over.
fn broken(expect: &[(&Expect, &Zone, bool)], sim: &Simulation, end: bool) -> Option<String> {
    expect.iter().find_map(|&(e, zone, never)| {
        let inside = e.spots(sim).into_iter().any(|p| zone.contains(p));
        let (what, zone) = (&e.thing, &zone.name);
        match (never, end) {
            (true, _) if inside => Some(format!("the {what} went into {zone}")),
            (false, true) if !inside => Some(format!("the {what} did not end in {zone}")),
            _ => None,
        }
    })
}

/// The first of `states`, such as "door main open", that does not hold for
/// the scene's things at the end, if any.
fn unmet(states: &[&str], sim: &Simulation) -> anyhow::Result<Option<String>> {
    for words in states {
        if !sim.thing_holds(words)? {
            return Ok(Some(format!("'{words}' did not hold at the end")));
        }
    }
    Ok(None)
}

#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(untagged)]
pub enum Goal {
    At([f64; 3]),
    /// An arm's tool along a straight line, written `{ line = [x, y, z] }`.
    /// With `arm = "left"`, the tool of that arm, one of the robot's arms
    /// beside its first.
    Line {
        line: [f64; 3],
        #[serde(default)]
        arm: Option<Words>,
    },
    /// A place to stand, facing `heading` degrees there: 0 along x, 90 along
    /// y. Written `{ at = [x, y, z], heading = 90.0 }`.
    Facing {
        at: [f64; 3],
        heading: f64,
    },
    Hand(Hand),
    /// Fits an arm with another of its tools, written `{ tool = "suction" }`.
    Tool {
        tool: ToolName,
    },
    /// Stands still for this many seconds, written `{ wait = 2.0 }`.
    Wait {
        wait: f64,
    },
    /// Says the words, written `{ say = "hello" }`.
    Say {
        say: Words,
    },
    /// Turns on the spot until the camera sees a thing with this name,
    /// written `{ find = "crate" }`.
    Find {
        find: Words,
    },
    /// Goes to `distance` metres in front of the thing with this name that
    /// the camera sees, facing it, written
    /// `{ approach = "crate", distance = 1.5 }`. 1 m without a distance.
    Approach {
        approach: Words,
        #[serde(default = "one_metre")]
        distance: f64,
    },
    /// The robot's 3D model takes its body pose with this name, written
    /// `{ body = "wave" }`.
    Body {
        body: Words,
    },
    /// A walking robot sits down or stands up, written "sit" or "stand".
    Posture(Posture),
    /// The arm goes to its pose with this name, written `{ pose = "up" }`:
    /// "home", or one of the arm's `poses`.
    Pose {
        pose: Words,
    },
}

/// How a walking robot stands: "sit" or "stand".
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Posture {
    Sit,
    Stand,
}

/// For a gripper, and the same for every other tool: "close" or "on" turns it
/// on, "open" or "off" turns it off.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Hand {
    #[serde(alias = "on")]
    Close,
    #[serde(alias = "off")]
    Open,
}

impl Goal {
    pub fn step(&self) -> Step {
        match self {
            Goal::At(p) => Step::Go(Pose::at(*p)),
            Goal::Line { line, arm: None } => Step::Line(Pose::at(*line)),
            Goal::Line {
                line,
                arm: Some(arm),
            } => Step::LineOf(*arm, Pose::at(*line)),
            Goal::Facing { at, heading } => Step::Go(facing(*at, *heading)),
            Goal::Hand(h) => Step::Grip(matches!(h, Hand::Close)),
            Goal::Tool { tool } => Step::UseTool(*tool),
            Goal::Wait { wait } => Step::Wait(*wait),
            Goal::Say { say } => Step::Say(*say),
            Goal::Find { find } => Step::Find(*find),
            Goal::Approach { approach, distance } => Step::Approach(*approach, *distance),
            Goal::Body { body } => Step::Body(*body),
            Goal::Posture(Posture::Sit) => Step::Sit,
            Goal::Posture(Posture::Stand) => Step::Stand,
            Goal::Pose { pose } => Step::Pose(*pose),
        }
    }

    pub fn point(&self) -> Option<[f64; 3]> {
        match self {
            Goal::At(p) | Goal::Line { line: p, .. } | Goal::Facing { at: p, .. } => Some(*p),
            Goal::Hand(_) | Goal::Tool { .. } => None,
            Goal::Wait { .. } | Goal::Say { .. } | Goal::Find { .. } => None,
            Goal::Approach { .. } | Goal::Body { .. } => None,
            Goal::Posture(_) | Goal::Pose { .. } => None,
        }
    }
}

/// A pose at `at` that faces `heading` degrees.
pub fn facing(at: [f64; 3], heading: f64) -> Pose {
    Pose::facing(at, heading.to_radians())
}

/// The longest a suite's mission may take, in simulated seconds.
const MAX_TIME: f64 = 3600.0;
/// The longest a robot may wait in one step, in seconds.
pub const MAX_WAIT: f64 = 600.0;
/// The most boxes a suite may put in the way.
const MAX_BOXES: u32 = 1000;

fn runs() -> u64 {
    20
}

fn one_metre() -> f64 {
    1.0
}

/// What is different in every run.
#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Vary {
    /// Moves the start up to this far, in metres.
    pub start: f32,
    /// Turns the start up to this far, in degrees.
    pub heading: f32,
    /// Loose boxes that stand in the way. There is always a way around them.
    pub boxes: u32,
    /// People start somewhere else on their way.
    pub people: bool,
    /// Moves loose objects, those with a mass, between half and all of this
    /// far, in metres, away from the start and the goals.
    pub shift: f32,
    /// Once in every run, picks the robot up and puts it down between half and
    /// all of this far, turned, in metres. Its odometry does not notice: the
    /// robot is lost and has to find itself again.
    pub carry: f32,
}

/// What counts as a success.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Pass {
    /// Simulated seconds for the whole mission.
    pub max_time: f64,
    /// Metres between every goal and where the robot really stopped.
    pub tolerance: f64,
    /// How often it may touch something.
    pub max_collisions: u32,
    /// The share of runs that must succeed, from 0 to 1.
    pub rate: f64,
}

impl Default for Pass {
    fn default() -> Self {
        Self {
            max_time: 120.0,
            tolerance: 0.3,
            max_collisions: 0,
            rate: 1.0,
        }
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct Outcome {
    pub seed: u64,
    pub success: bool,
    /// Why it failed.
    pub problem: Option<String>,
    /// In simulated seconds.
    pub time: f64,
    pub goals_reached: usize,
    pub collisions: u32,
    /// How far it moved, in metres. 0 for arms.
    pub distance: f64,
    /// The largest distance between a goal and where the robot really was when
    /// it reported to have arrived, in metres.
    pub error: f64,
    /// How often its idea of where it is went more than `LOST` away from
    /// where it really was.
    pub lost: u32,
}

#[derive(Clone, Debug, Serialize)]
pub struct Report {
    pub name: String,
    pub passed: bool,
    pub success_rate: f64,
    /// Over the successful runs.
    pub average_time: f64,
    pub longest_time: f64,
    pub average_distance: f64,
    pub largest_error: f64,
    /// Over all runs: how often the robot touched something, and how often
    /// it was lost.
    pub bumps: u32,
    pub lost: u32,
    pub runs: Vec<Outcome>,
    /// How the choices of `[compare]` did, if the suite file has one.
    pub compare: Vec<Comparison>,
}

/// How one choice of `[compare]` did.
#[derive(Clone, Debug, Serialize)]
pub struct Comparison {
    /// Such as "planner = theta-star".
    pub choice: String,
    pub report: Report,
}

/// `[compare]` in a suite file: ways of navigation to try one after the
/// other, such as `planner = ["a-star", "theta-star"]`. The suite's runs are
/// repeated for each choice, with the same seeds, and everything else as the
/// robot's file says. Each list is tried on its own, not every combination.
#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Compare {
    pub mapping: Vec<MapMethod>,
    pub localization: Vec<Localization>,
    pub planner: Vec<Planner>,
    pub driving: Vec<DriveMethod>,
    pub arm_planner: Vec<ArmPlanner>,
}

impl Compare {
    /// The `[compare]` table of a suite file, if it has one.
    pub fn load(path: &Path) -> anyhow::Result<Option<Self>> {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("cannot read suite file {}", path.display()))?;
        let (compare, _) =
            Self::split(&text).with_context(|| format!("in suite file {}", path.display()))?;
        Ok(compare)
    }

    /// The `[compare]` table of a suite file's text, if it has one, and the
    /// text without it.
    fn split(text: &str) -> anyhow::Result<(Option<Self>, String)> {
        // A suite that cannot be read says itself what is wrong.
        let Ok(mut table) = toml::from_str::<toml::Table>(text) else {
            return Ok((None, text.to_owned()));
        };
        let Some(compare) = table.remove("compare") else {
            return Ok((None, text.to_owned()));
        };
        let compare: Self = toml::from_str(&toml::to_string(&compare)?).context("in [compare]")?;
        Ok((Some(compare), toml::to_string(&table)?))
    }

    /// Every choice: what it is called, such as "planner = theta-star", and
    /// `base` with it.
    pub fn choices(&self, base: Navigation) -> Vec<(String, Navigation)> {
        let mut out = Vec::new();
        for &m in &self.mapping {
            let mut nav = base;
            nav.mapping = m;
            out.push((format!("mapping = {}", m.name()), nav));
        }
        for &l in &self.localization {
            let mut nav = base;
            nav.localization = l;
            out.push((format!("localization = {}", l.name()), nav));
        }
        for &p in &self.planner {
            let mut nav = base;
            nav.planner = p;
            out.push((format!("planner = {}", p.name()), nav));
        }
        for &d in &self.driving {
            let mut nav = base;
            nav.driving = d;
            out.push((format!("driving = {}", d.name()), nav));
        }
        for &a in &self.arm_planner {
            let mut nav = base;
            nav.arm_planner = a;
            out.push((format!("arm_planner = {}", a.name()), nav));
        }
        out
    }
}

/// One run, ready to start.
pub struct Run {
    pub scene: Scene,
    pub runner: Runner,
}

impl Suite {
    pub fn load(path: &Path) -> anyhow::Result<Self> {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("cannot read suite file {}", path.display()))?;
        // `[compare]` is for `Compare::load`.
        let (_, text) =
            Compare::split(&text).with_context(|| format!("in suite file {}", path.display()))?;
        let mut suite: Self =
            toml::from_str(&text).with_context(|| format!("in suite file {}", path.display()))?;
        let folder = path.parent().unwrap_or(Path::new("."));
        suite.robot = folder.join(&suite.robot);
        suite.scene = folder.join(&suite.scene);
        for other in &mut suite.others {
            if let Some(file) = &mut other.file {
                *file = folder.join(&*file);
            }
        }
        ensure!(suite.runs > 0, "a suite needs at least one run");
        ensure!(!suite.goals.is_empty(), "a suite needs at least one goal");
        ensure!(
            (0.0..=1.0).contains(&suite.pass.rate),
            "rate must be between 0 and 1"
        );
        suite.check()?;
        for e in &suite.expect {
            let [ends, never, state] = [&e.ends_in, &e.never_in, &e.state].map(Option::is_some);
            ensure!(
                usize::from(ends) + usize::from(never) + usize::from(state) == 1,
                "each [[expect]] needs either ends_in, never_in or state"
            );
        }
        suite.faults.check()?;
        Ok(suite)
    }

    /// Whether the numbers of `pass`, `vary` and the goals make sense. Each
    /// message names the key and its value.
    fn check(&self) -> anyhow::Result<()> {
        let (max_time, tolerance) = (self.pass.max_time, self.pass.tolerance);
        ensure!(
            max_time.is_finite() && max_time > 0.0 && max_time <= MAX_TIME,
            "pass.max_time must be more than 0 and at most {MAX_TIME}, not {max_time}"
        );
        ensure!(
            tolerance.is_finite() && tolerance > 0.0,
            "pass.tolerance must be more than 0, not {tolerance}"
        );
        let v = &self.vary;
        for (key, value) in [
            ("start", v.start),
            ("heading", v.heading),
            ("shift", v.shift),
            ("carry", v.carry),
        ] {
            ensure!(
                value.is_finite() && value >= 0.0,
                "vary.{key} must be 0 or more, not {value}"
            );
        }
        ensure!(
            v.boxes <= MAX_BOXES,
            "vary.boxes must be at most {MAX_BOXES}, not {}",
            v.boxes
        );
        check_goals(&self.goals, "")?;
        ensure!(
            self.others.len() < MOST_ROBOTS,
            "a suite takes up to {} other robots",
            MOST_ROBOTS - 1
        );
        for (i, other) in self.others.iter().enumerate() {
            let name = other.name.trim();
            ensure!(!name.is_empty(), "other robot {}: it needs a name", i + 1);
            let same = |o: &Other| o.name.trim().eq_ignore_ascii_case(name);
            ensure!(
                !self.others[..i].iter().any(same),
                "two other robots are called '{name}'"
            );
            let start = other.start.unwrap_or_default();
            ensure!(
                start.iter().all(|v| v.is_finite()),
                "robot '{name}': its start must not hold inf or nan"
            );
            check_goals(&other.goals, &format!("robot '{name}', "))?;
        }
        Ok(())
    }

    /// The robot of `other`, and where it starts: see `Other`.
    pub fn other_robot(
        &self,
        other: &Other,
        scene: &Scene,
    ) -> anyhow::Result<(RobotConfig, [f32; 3])> {
        let name = other.name.trim();
        let file = (other.file.clone()).or_else(|| {
            let robots = self.robot.parent().unwrap_or(Path::new("."));
            scene.robot(name).map(|r| robot_file(robots, &r.file))
        });
        let (Some(file), Some(start)) = (file, other_start(other, scene)) else {
            anyhow::bail!("robot '{name}' is not in the scene, so it needs a file and a start");
        };
        let cfg = RobotConfig::load(&file).with_context(|| format!("robot '{name}'"))?;
        Ok((cfg, start))
    }

    /// Sets up the run with this seed.
    pub fn prepare(&self, robot: &RobotConfig, scene: &Scene, seed: u64) -> anyhow::Result<Run> {
        let mut random = Noise::new(seed);
        let mut scene = scene.clone();
        // A scene with [randomize] differs in each run, the same way for the
        // same seed, so that a run can be repeated exactly.
        if let Some(r) = scene.randomize.as_mut() {
            r.seed = Some(r.seed.unwrap_or(0) ^ seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        }
        let arm = matches!(robot.kind, RobotKind::Arm(_));
        ensure!(
            !arm || self.vary.boxes == 0,
            "boxes in the way only work for robots that drive, walk or fly"
        );
        ensure!(
            !arm || self.vary.carry == 0.0,
            "only robots that drive, walk or fly can be carried away"
        );
        let mut spread = |max: f32| max * (2.0 * random.uniform() - 1.0);
        scene.start[0] += spread(self.vary.start);
        scene.start[1] += spread(self.vary.start);
        scene.start[2] += spread(self.vary.heading);
        let width = 2.0 * radius(robot);
        if self.vary.people {
            let start = [scene.start[0], scene.start[1]];
            let boxes = (scene.boxes.iter_mut()).map(|b| (b.pos, b.walk_to, &mut b.walked));
            let round = (scene.cylinders.iter_mut()).map(|c| (c.pos, c.walk_to, &mut c.walked));
            for (from, to, walked) in boxes.chain(round) {
                let Some(to) = to else { continue };
                let length = (to[0] - from[0]).hypot(to[1] - from[1]);
                for _ in 0..20 {
                    *walked = 2.0 * length * random.uniform();
                    let s = (if *walked > length {
                        2.0 * length - *walked
                    } else {
                        *walked
                    }) / length.max(1e-3);
                    let at = [0, 1].map(|i| from[i] + s * (to[i] - from[i]));
                    if (at[0] - start[0]).hypot(at[1] - start[1]) > width / 2.0 + 1.0 {
                        break;
                    }
                }
            }
        }
        // 3D models are known only to the physics.
        let probe = if self.vary.shift > 0.0 && !scene.meshes.is_empty() {
            Some(Simulation::new(robot, &scene)?)
        } else {
            None
        };
        self.shift_items(&mut scene, width, probe.as_ref(), &mut random);
        self.add_boxes(&mut scene, width, &mut random);
        let mut runner = Runner::new(robot, &scene)?;
        runner.sim.set_seed(seed);
        runner.sim.set_faults(self.faults);
        runner.lead.goals = self.goals.iter().map(Goal::step).collect();
        for other in &self.others {
            let (cfg, start) = self.other_robot(other, &scene)?;
            let i = runner.add_robot(&cfg, &scene, start)?;
            runner.pilot_mut(i).goals = other.goals.iter().map(Goal::step).collect();
        }
        if self.vary.carry > 0.0 {
            let mut random = Noise::new(seed ^ 0xca22);
            // Early in the mission, while there is still a way to go.
            let spare = (self.pass.max_time / 4.0 - 3.0).max(0.0);
            runner.lead.carry = Some(Carry {
                at: 3.0 + spare * f64::from(random.uniform()),
                far: self.vary.carry,
                scene: scene.clone(),
                random,
            });
        }
        Ok(Run { scene, runner })
    }

    /// The starts and the goals, where nothing may be put.
    fn kept(&self, scene: &Scene) -> Vec<[f32; 2]> {
        let starts = (self.others.iter())
            .filter_map(|o| other_start(o, scene))
            .map(|s| [s[0], s[1]]);
        let goals = (self.goals.iter())
            .chain(self.others.iter().flat_map(|o| &o.goals))
            .filter_map(Goal::point)
            .map(|g| [g[0] as f32, g[1] as f32]);
        std::iter::once([scene.start[0], scene.start[1]])
            .chain(starts)
            .chain(goals)
            .collect()
    }

    /// Moves what is loose, and does not walk, somewhere near. Fixed things,
    /// such as the many pieces of a wall drawn from a map, stay.
    fn shift_items(
        &self,
        scene: &mut Scene,
        width: f32,
        probe: Option<&Simulation>,
        random: &mut Noise,
    ) {
        let far = self.vary.shift;
        if far <= 0.0 {
            return;
        }
        let keep = self.kept(scene);
        let gap = width / 2.0 + 0.3;
        let clear = |p: [f32; 2], size: f32| {
            (keep.iter()).all(|k| (k[0] - p[0]).hypot(k[1] - p[1]) > size + gap)
                && probe.is_none_or(|s| s.has_room(p, size, true))
        };
        // Taken out while it moves, so that it is not in its own way.
        for i in 0..scene.boxes.len() {
            let mut item = scene.boxes.remove(i);
            let size = item.size[0].hypot(item.size[1]) / 2.0;
            if item.walk_to.is_none() && item.mass.is_some() {
                let from = [item.pos[0], item.pos[1]];
                let to = scene.nearby(from, size, far, |p| clear(p, size), random);
                item.pos[..2].copy_from_slice(&to);
            }
            scene.boxes.insert(i, item);
        }
        for i in 0..scene.cylinders.len() {
            let mut item = scene.cylinders.remove(i);
            let size = item.radius;
            if item.walk_to.is_none() && item.mass.is_some() {
                let from = [item.pos[0], item.pos[1]];
                let to = scene.nearby(from, size, far, |p| clear(p, size), random);
                item.pos[..2].copy_from_slice(&to);
            }
            scene.cylinders.insert(i, item);
        }
    }

    fn add_boxes(&self, scene: &mut Scene, width: f32, random: &mut Noise) {
        const SIZE: f32 = 0.4;
        let keep = self.kept(scene);
        // Wide enough to pass on every side, even when the map is not exact.
        let gap = width + 0.8;
        let height = (self.goals.iter().filter_map(Goal::point))
            .map(|g| g[2] as f32)
            .fold(SIZE, f32::max)
            + SIZE;
        let mut left = self.vary.boxes;
        let footprints = scene.footprints();
        for _ in 0..self.vary.boxes.saturating_mul(200) {
            if left == 0 {
                break;
            }
            let at = scene.floor.map(|f| (random.uniform() - 0.5) * (f - SIZE));
            let far = |p: &[f32; 2]| (p[0] - at[0]).hypot(p[1] - at[1]) > gap + 0.5;
            let clearance = scene.clearance_among(at, &footprints);
            if keep.iter().all(far) && clearance > gap + SIZE * 0.7 {
                scene.boxes.push(BoxItem {
                    pos: [at[0], at[1], height / 2.0],
                    size: [SIZE, SIZE, height],
                    yaw: random.uniform() * 90.0,
                    pitch: 0.0,
                    surface: Surface::Plain,
                    mass: None,
                    metal: false,
                    color: Some([0.80, 0.66, 0.25]),
                    name: None,
                    walk_to: None,
                    speed: 1.0,
                    walked: 0.0,
                });
                left -= 1;
            }
        }
    }

    pub fn run(&self, robot: &RobotConfig, scene: &Scene, seed: u64) -> anyhow::Result<Outcome> {
        let mut run = self.prepare(robot, scene, seed)?.runner;
        let mut chain = match &robot.kind {
            RobotKind::Arm(a) => Some(Chain::of(a)?),
            _ => None,
        };
        let mut out = Outcome {
            seed,
            success: false,
            problem: None,
            time: 0.0,
            goals_reached: 0,
            collisions: 0,
            distance: 0.0,
            error: 0.0,
            lost: 0,
        };
        let expect = (self.expect.iter())
            .filter(|e| e.state.is_none())
            .map(|e| e.zone(scene).map(|(zone, never)| (e, zone, never)))
            .collect::<anyhow::Result<Vec<_>>>()?;
        for (e, ..) in &expect {
            let thing = &e.thing;
            ensure!(!e.spots(&run.sim).is_empty(), "nothing is called '{thing}'");
        }
        // How the scene's things must be at the end: checked now that they
        // are there.
        let states: Vec<&str> = (self.expect.iter())
            .filter_map(|e| e.state.as_deref())
            .collect();
        for words in &states {
            run.sim.thing_holds(words)?;
        }
        let mut joints = None;
        // Whether each robot touched something, and which one began to last.
        let mut touching = vec![false; run.sim.robots()];
        let mut toucher = 0;
        let mut lost = false;
        let mut at = run.sim.pose_of(0).position;
        // How many goals of each other robot were checked.
        let mut checked = vec![0; self.others.len()];
        'goals: for (i, goal) in self.goals.iter().enumerate() {
            loop {
                if run.sim.time() >= self.pass.max_time {
                    let why = slow(&*run.lead.brain);
                    out.problem = Some(format!("goal {} not reached in time: {why}", i + 1));
                    break 'goals;
                }
                // Takes the next goal by itself.
                let carried = run.lead.carry.is_some();
                joints = run.step()?.and_then(|s| s.joints).or(joints);
                if carried && run.lead.carry.is_none() {
                    // Carried, not driven.
                    at = run.sim.pose_of(0).position;
                }
                if let Some(who) = began_touching(&run.sim, &mut touching) {
                    out.collisions += 1;
                    toucher = who;
                }
                let now = run.sim.pose_of(0).position;
                out.distance += distance(now, at);
                at = now;
                let off = |p: Pose| (p.position[0] - now[0]).hypot(p.position[1] - now[1]);
                let wrong = run.lead.brain.pose().is_some_and(|p| off(p) > LOST);
                out.lost += u32::from(wrong && !lost);
                lost = wrong;
                if out.collisions > self.pass.max_collisions {
                    out.problem = Some(self.touch_problem(toucher));
                    break 'goals;
                }
                if let Some(why) = broken(&expect, &run.sim, false) {
                    out.problem = Some(why);
                    break 'goals;
                }
                if let Some(why) = run.lead.failed.take() {
                    out.problem = Some(format!("goal {}: {why}", i + 1));
                    break 'goals;
                }
                let why = self.check_others(&run, &mut checked, &mut out);
                if why.is_some() {
                    out.problem = why;
                    break 'goals;
                }
                if run.done() {
                    break;
                }
            }
            // Goals are for the tool point of the tool fitted now.
            if let (Some(chain), RobotKind::Arm(a)) = (&mut chain, &robot.kind)
                && let Some(tool) = run.lead.brain.tool().and_then(|f| a.tool(f.name.as_str()))
            {
                chain.set_tool(&tool);
            }
            // The tool of an arm that a robot carries goes to points in the
            // world.
            let tip = match goal {
                Goal::Line { arm: Some(arm), .. } => {
                    let k = robot.arm_index(arm.as_str());
                    k.and_then(|k| run.sim.arm_tool_point_of(0, k))
                }
                Goal::Line { .. } if chain.is_none() => run.sim.tool_point(),
                _ => None,
            };
            let Some(goal) = goal.point() else {
                continue;
            };
            let reached = match (&chain, &joints, tip) {
                (Some(chain), Some(j), _) => {
                    // A joint without a position counts as missing.
                    let names = chain.limits.iter().map(|l| l.name.as_str());
                    let q = j.positions_of(names).context("joints are missing")?;
                    chain.tool(&q).translation.vector.into()
                }
                (Some(_), None, _) => anyhow::bail!("the arm reports no joints"),
                (None, _, Some(tip)) => tip,
                // On the ground, height means nothing.
                _ if !matches!(robot.kind, RobotKind::Drone(_)) => [at[0], at[1], goal[2]],
                _ => at,
            };
            let error = distance(reached, goal);
            out.error = out.error.max(error);
            out.goals_reached += 1;
            if error > self.pass.tolerance {
                out.problem = Some(format!("stopped {error:.2} m from goal {}", i + 1));
                break;
            }
        }
        // The other robots reach their goals too.
        let all_done = |checked: &[usize]| {
            let mut each = checked.iter().zip(&self.others);
            each.all(|(c, o)| *c == o.goals.len())
        };
        while out.problem.is_none() && !all_done(&checked) {
            if run.sim.time() >= self.pass.max_time {
                out.problem = Some(self.late(&run, &checked));
                break;
            }
            run.step()?;
            if let Some(who) = began_touching(&run.sim, &mut touching) {
                out.collisions += 1;
                toucher = who;
            }
            let why = if out.collisions > self.pass.max_collisions {
                Some(self.touch_problem(toucher))
            } else if let Some(why) = broken(&expect, &run.sim, false) {
                Some(why)
            } else {
                self.check_others(&run, &mut checked, &mut out)
            };
            out.problem = why;
        }
        out.time = run.sim.time();
        let checks = !expect.is_empty() || !states.is_empty();
        if out.problem.is_none() && checks {
            // What was let go of comes to rest.
            for _ in 0..STEPS_PER_SECOND {
                run.step()?;
            }
            out.problem = broken(&expect, &run.sim, true);
            if out.problem.is_none() {
                out.problem = unmet(&states, &run.sim)?;
            }
        }
        out.success = out.problem.is_none();
        Ok(out)
    }

    /// Checks the goals that the other robots reached since the last call,
    /// and counts them in `out`. Says what went wrong, if anything.
    /// `checked`: how many goals of each were checked.
    fn check_others(
        &self,
        run: &Runner,
        checked: &mut [usize],
        out: &mut Outcome,
    ) -> Option<String> {
        for (k, other) in self.others.iter().enumerate() {
            let (i, name) = (k + 1, other.name.trim());
            let pilot = run.pilot(i);
            if let Some(why) = &pilot.failed {
                return Some(format!("robot '{name}': {why}"));
            }
            // The goals that it took so far; the last of them is its goal now.
            let taken = other.goals.len() - pilot.goals.len();
            if checked[k] >= taken || !pilot.done() {
                continue;
            }
            checked[k] = taken;
            out.goals_reached += 1;
            let (Goal::At(goal) | Goal::Facing { at: goal, .. }) = other.goals[taken - 1] else {
                continue;
            };
            let at = run.sim.pose_of(i).position;
            // An arm's goals are from its base, which its brain knows best.
            let reached = match run.sim.bodies[i].robot {
                Robot::Arm(_) => continue,
                Robot::Drone(_) => at,
                _ => [at[0], at[1], goal[2]],
            };
            let error = distance(reached, goal);
            out.error = out.error.max(error);
            if error > self.pass.tolerance {
                let far = format!("robot '{name}' stopped {error:.2} m from goal {taken}");
                return Some(far);
            }
        }
        None
    }

    /// The problem when the `i`th robot touched something once too often.
    fn touch_problem(&self, i: usize) -> String {
        match i.checked_sub(1).and_then(|k| self.others.get(k)) {
            Some(other) => format!("robot '{}' touched something", other.name.trim()),
            None => "touched something".into(),
        }
    }

    /// Which other robot did not reach its goals in time, and why.
    fn late(&self, run: &Runner, checked: &[usize]) -> String {
        let mut each = self.others.iter().enumerate();
        let Some((k, other)) = each.find(|(k, o)| checked[*k] < o.goals.len()) else {
            return "too slow".into();
        };
        let why = slow(&*run.pilot(k + 1).brain);
        let (name, goal) = (other.name.trim(), checked[k] + 1);
        format!("robot '{name}': goal {goal} not reached in time: {why}")
    }

    /// Runs the seeds from `first` on, several at once. Counts in `finished`.
    pub fn run_all(
        &self,
        first: u64,
        workers: usize,
        finished: &AtomicU64,
    ) -> anyhow::Result<Report> {
        let robot = RobotConfig::load(&self.robot)?;
        let scene = Scene::load(&self.scene)?;
        self.run_seeds(&robot, &scene, first, workers, finished)
    }

    /// Runs the suite again for every choice of `compare`, with the same
    /// seeds as `run_all`. Counts in `finished`.
    pub fn compare(
        &self,
        compare: &Compare,
        first: u64,
        workers: usize,
        finished: &AtomicU64,
    ) -> anyhow::Result<Vec<Comparison>> {
        let robot = RobotConfig::load(&self.robot)?;
        let scene = Scene::load(&self.scene)?;
        let mut out = Vec::new();
        for (choice, navigation) in compare.choices(robot.navigation) {
            let robot = RobotConfig {
                navigation,
                ..robot.clone()
            };
            let report = self.run_seeds(&robot, &scene, first, workers, finished)?;
            out.push(Comparison { choice, report });
        }
        Ok(out)
    }

    /// Runs the seeds from `first` on, several at once, with this robot and
    /// scene.
    fn run_seeds(
        &self,
        robot: &RobotConfig,
        scene: &Scene,
        first: u64,
        workers: usize,
        finished: &AtomicU64,
    ) -> anyhow::Result<Report> {
        let next = AtomicU64::new(0);
        let work = || {
            let mut done = Vec::new();
            loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                if i >= self.runs {
                    return done;
                }
                done.push(self.run(robot, scene, first + i));
                finished.fetch_add(1, Ordering::Relaxed);
            }
        };
        let results: Vec<_> = std::thread::scope(|s| {
            let threads: Vec<_> = (0..workers.clamp(1, self.runs as usize))
                .map(|_| s.spawn(work))
                .collect();
            (threads.into_iter())
                .flat_map(|t| t.join().expect("a run panicked"))
                .collect()
        });
        let mut runs = results.into_iter().collect::<anyhow::Result<Vec<_>>>()?;
        runs.sort_by_key(|r| r.seed);
        Ok(self.report(runs))
    }

    fn report(&self, runs: Vec<Outcome>) -> Report {
        let good: Vec<_> = runs.iter().filter(|r| r.success).collect();
        let average = |value: fn(&Outcome) -> f64| {
            good.iter().map(|r| value(r)).sum::<f64>() / good.len().max(1) as f64
        };
        let success_rate = good.len() as f64 / runs.len() as f64;
        Report {
            name: self.name.clone(),
            passed: success_rate >= self.pass.rate,
            success_rate,
            average_time: average(|r| r.time),
            longest_time: good.iter().map(|r| r.time).fold(0.0, f64::max),
            average_distance: average(|r| r.distance),
            largest_error: good.iter().map(|r| r.error).fold(0.0, f64::max),
            bumps: runs.iter().map(|r| r.collisions).sum(),
            lost: runs.iter().map(|r| r.lost).sum(),
            runs,
            compare: Vec::new(),
        }
    }
}

/// Whether the numbers of `goals` make sense. `who` comes before each
/// message, such as "robot 'helper', ".
fn check_goals(goals: &[Goal], who: &str) -> anyhow::Result<()> {
    for (i, goal) in goals.iter().enumerate() {
        let heading = match goal {
            Goal::Facing { heading, .. } => *heading,
            _ => 0.0,
        };
        let point = goal.point().unwrap_or_default();
        ensure!(
            point.iter().all(|v| v.is_finite()) && heading.is_finite(),
            "{who}goal {}: its x, y, z and heading must not hold inf or nan",
            i + 1
        );
        if let Goal::Approach { distance, .. } = goal {
            ensure!(
                distance.is_finite() && *distance >= 0.0,
                "{who}goal {}: distance must be 0 or more metres, not {distance}",
                i + 1
            );
        }
        if let Goal::Wait { wait } = goal {
            ensure!(
                wait.is_finite() && *wait > 0.0 && *wait <= MAX_WAIT,
                "{who}goal {}: wait must be more than 0 and at most {MAX_WAIT} seconds, not {wait}",
                i + 1
            );
        }
    }
    Ok(())
}

/// Notes in `touching` whether each robot touches something now, such as
/// another robot, and returns the first robot that began to since the last
/// step, if any. Robots that bump into each other count once.
fn began_touching(sim: &Simulation, touching: &mut [bool]) -> Option<usize> {
    let mut first = None;
    for (i, was) in touching.iter_mut().enumerate() {
        let touches = sim.robot_touches_obstacle_of(i);
        if touches && !*was && first.is_none() {
            first = Some(i);
        }
        *was = touches;
    }
    first
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(a, b)| (a - b).powi(2))
        .sum::<f64>()
        .sqrt()
}

/// Of the circle around a robot.
pub(crate) fn radius(robot: &RobotConfig) -> f32 {
    let r = match &robot.kind {
        RobotKind::Mobile(m) => m.radius(),
        RobotKind::Drone(d) => d.radius(),
        RobotKind::Legged(l) => l.radius(),
        RobotKind::Arm(_) => 0.5,
    };
    r as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compare_lists_each_choice_on_its_own() -> anyhow::Result<()> {
        let text = include_str!("../../../suites/compare-planners.toml");
        let (compare, rest) = Compare::split(text)?;
        let compare = compare.context("no [compare]")?;
        // What is left is a suite as before.
        let suite: Suite = toml::from_str(&rest)?;
        assert_eq!((suite.runs, suite.goals.len()), (1, 1));
        let choices = compare.choices(Navigation::default());
        let names: Vec<_> = choices.iter().map(|(name, _)| name.as_str()).collect();
        assert_eq!(names, ["planner = theta-star", "planner = rrt-star"]);
        assert_eq!(choices[1].1.planner, Planner::RrtStar);
        assert_eq!(choices[1].1.mapping, MapMethod::Build);
        // A suite without one stays as it is, and a wrong name is an error.
        let plain = "name = \"x\"\n";
        assert_eq!(Compare::split(plain)?.1, plain);
        let wrong = format!("{plain}[compare]\nplanner = [\"b-star\"]\n");
        assert!(Compare::split(&wrong).is_err());
        Ok(())
    }

    #[test]
    fn a_line_may_name_the_arm_whose_tool_goes() -> anyhow::Result<()> {
        #[derive(Deserialize)]
        struct Goals {
            goals: Vec<Goal>,
        }
        let text = "goals = [{ line = [0.4, 0.0, 0.3] }, \
                    { line = [0.1, 0.2, 0.3], arm = \"left\" }]";
        let Goals { goals } = toml::from_str(text)?;
        assert_eq!(goals[0].step(), Step::Line(Pose::at([0.4, 0.0, 0.3])));
        let left = Step::LineOf(Words::new("left")?, Pose::at([0.1, 0.2, 0.3]));
        assert_eq!(goals[1].step(), left);
        assert_eq!(goals[1].point(), Some([0.1, 0.2, 0.3]));
        Ok(())
    }
}
