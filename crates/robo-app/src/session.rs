//! What is running: a simulation, or a real robot with its digital twin. Both
//! use the same brain.

use crate::graphs::History;
use crate::library::Angles;
use bevy::prelude::Resource;
use robo_brain::kinematics::Chain;
use robo_brain::{GridMap, State, View};
use robo_link::{
    Address, Cloud, Costmap, Driver, Frames, Offer, Picture, Practice, SlamOrder, Terms, Traffic,
};
use robo_msgs::{
    Arm, Cameras, Imu, LaserScan, Odometry, Pose, RobotConfig, RobotKind, Sensors, Step, Twist,
    Words,
};
use robo_sim::scene::{Place, Zone};
use robo_sim::suite::{Goal, Suite};
use robo_sim::{Faults, LEFT_SCENE, Runner, STEPS_PER_SECOND, Scene, Simulation};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// Why steps were put aside: "3 steps were …".
pub const REPLACED: &str = "put aside for the new goal";

/// Why an arm that a robot carries does not move to a place yet.
const UNPLACED: &str = "The robot does not know where it stands yet, so its arm cannot reach for \
                        a place. Try again in a moment.";

/// The orientation of a tool that points straight down: x, y, z and w.
const DOWN: [f64; 4] = [0.0, 1.0, 0.0, 0.0];

#[allow(clippy::large_enum_variant)] // there is only ever one
enum Mode {
    Simulated {
        run: Runner,
        /// Simulated time that is still owed, in seconds.
        due: f64,
    },
    Real {
        driver: Driver,
        twin: Box<Simulation>,
        start: Instant,
        about: RealRobot,
        /// The robot is a virtual one, which ends with the session.
        practice: Option<Practice>,
    },
}

/// What is known about the real robot.
#[derive(Clone, Default)]
pub struct RealRobot {
    /// False while the app only listens.
    pub driving: bool,
    /// Messages per second: position, laser, joints, and IMU.
    pub rates: [f64; 4],
    /// Seconds since anything was heard. None if never.
    pub silence: Option<f64>,
    pub offers: Vec<Offer>,
    /// How each topic that the app listens to arrives.
    pub traffic: Vec<Traffic>,
    pub status: Option<String>,
    pub can_land: bool,
    pub later: Vec<Pose>,
    /// None if the robot sent no map of its own, true if the brain uses it,
    /// false while it waits to hear where the robot is on it.
    pub robot_map: Option<bool>,
    /// The camera's newest picture, or why it cannot be shown.
    pub picture: Option<Result<Arc<Picture>, String>>,
    /// The same for the depth camera.
    pub depth: Option<Result<Arc<Picture>, String>>,
    /// The same for the thermal camera.
    pub thermal: Option<Result<Arc<Picture>, String>>,
    /// The newest points in 3D, or why they cannot be shown.
    pub cloud: Option<Result<Arc<Cloud>, String>>,
    /// The same for the other cameras, thermal cameras and 3D lidars, by
    /// their names: the first of each kind is above.
    pub pictures: BTreeMap<String, Result<Arc<Picture>, String>>,
    pub thermals: BTreeMap<String, Result<Arc<Picture>, String>>,
    pub clouds: BTreeMap<String, Result<Arc<Cloud>, String>>,
    /// Where the robot's parts are, from ROS's tf.
    pub frames: Option<Arc<Frames>>,
    /// Nav2's global and local costmaps, in the scene.
    pub costmaps: [Option<Arc<Costmap>>; 2],
    /// The path that the robot's own navigation plans, in the scene.
    pub plan: Vec<[f64; 3]>,
    /// What its microphone heard, the last minute at most, until taken.
    pub sound: Option<robo_link::Audio>,
    /// Whether the robot file names topics for a microphone and a speaker.
    pub microphone: bool,
    pub speaker: bool,
    /// How many steps wait after the one that it does now.
    pub steps_left: usize,
    /// It does a step that goes nowhere now, such as waiting.
    pub doing: bool,
}

#[derive(Clone, Copy)]
pub struct ArmInfo {
    /// In metres.
    pub reach: f64,
    /// Where the tool is in the home position.
    pub tool: [f64; 3],
}

#[derive(Resource)]
pub struct Session {
    pub cfg: RobotConfig,
    pub arm: Option<ArmInfo>,
    pub scene_name: String,
    /// The scene's places and zones, to show and to go to.
    pub places: Vec<Place>,
    pub zones: Vec<Zone>,
    mode: Mode,
    pub paused: bool,
    /// How many simulated seconds pass per real second.
    pub pace: f64,
    /// Counts up when the 3D objects must be built again.
    pub generation: u32,
    pub odom: Option<Odometry>,
    pub scan: Option<LaserScan>,
    /// For robots with an IMU in their file.
    pub imu: Option<Imu>,
    pub joints: Vec<(String, f64)>,
    /// Where it is going now, and the way it is to face there if it has one.
    pub goal: Option<Pose>,
    /// What it was told last, one after the other: the steps.
    pub mission: Vec<Goal>,
    /// Steps that were cleared, or that a new goal took the place of, to
    /// bring them back, and why they were put aside.
    pub put_aside: Option<(Vec<Goal>, &'static str)>,
    pub view: View,
    pub error: Option<String>,
    /// Good news, such as where a map was saved.
    pub notice: Option<String>,
    pub history: History,
    /// What the running program plots, or the one that ran last.
    pub from_program: History,
    /// Everything that the sensors measured last, for a program.
    pub seen: Sensors,
    /// The goals it was given since recording started, to make a program of.
    pub recording: Option<Vec<Goal>>,
    /// Whether it is driven by hand.
    by_hand: bool,
    /// How the app shows angles, as the settings say: the panel keeps it so.
    pub angles: Angles,
    /// An arm's joints that move, in the order of its model: their names,
    /// and whether they slide, in metres, instead of turning.
    moving: Vec<(String, bool)>,
    /// What a real robot's mission said, to speak it.
    said: Vec<Words>,
    /// The thing that a Find step of the simulated robot looks for now.
    finding: Option<Words>,
    /// The cameras that Photo steps asked to take pictures with, until
    /// taken.
    photos: Vec<Cameras>,
    /// Counts up each time the robot is given something else to do, or is
    /// stopped: a route sees so that it was taken over.
    pub orders: u32,
    /// Counts up each time a step of the robot fails.
    pub failures: u32,
}

impl Session {
    pub fn simulate(robot: &Path, scene: &Scene) -> anyhow::Result<Self> {
        Self::simulate_as(RobotConfig::load(robot)?, scene)
    }

    /// A simulation of the robot as `cfg` has it, such as with a sensor
    /// that was ticked off for now.
    pub fn simulate_as(cfg: RobotConfig, scene: &Scene) -> anyhow::Result<Self> {
        let run = Runner::new(&cfg, scene)?;
        Self::new(cfg, scene, Mode::Simulated { run, due: 0.0 })
    }

    /// Repeats one run of a test suite exactly.
    pub fn replay(suite: &Suite, seed: u64) -> anyhow::Result<Self> {
        let cfg = RobotConfig::load(&suite.robot)?;
        let scene = Scene::load(&suite.scene)?;
        let run = suite.prepare(&cfg, &scene, seed)?;
        let mode = Mode::Simulated {
            run: run.runner,
            due: 0.0,
        };
        let mut session = Self::new(cfg, &scene, mode)?;
        session.scene_name = format!("{}, seed {seed}", suite.name);
        Ok(session)
    }

    /// Picks the simulated robot up and puts it down at x, y and heading.
    /// With `tell`, its brain is told where it now stands; without, it has
    /// to find itself, as when somebody carries a real robot away.
    pub fn put(&mut self, at: [f64; 3], tell: bool) {
        if self.off_floor(&Goal::At(at)) {
            return;
        }
        if let Mode::Simulated { run, .. } = &mut self.mode {
            let to = [at[0] as f32, at[1] as f32];
            let text = match (run.put(to, at[2] as f32, tell), tell) {
                (false, _) => "There is no room for the robot there.",
                (true, true) => "The robot was put there, and knows it.",
                (true, false) => "The robot was put there, unaware: can it find itself?",
            };
            self.notice = Some(text.into());
        }
        // Its sensors see the new place at once.
        if self.paused {
            self.step();
        }
    }

    pub fn set_faults(&mut self, faults: Faults) {
        if let Mode::Simulated { run, .. } = &mut self.mode {
            run.sim.set_faults(faults);
        }
    }

    /// Connects to a robot and listens. Nothing moves before `drive`. The robot
    /// stands at the start of the scene, if `at_start`.
    pub fn listen(
        robot: &Path,
        scene: &Scene,
        address: &Address,
        at_start: bool,
    ) -> anyhow::Result<Self> {
        let cfg = RobotConfig::load(robot)?;
        // Only the simulation has the scene's true map and position.
        cfg.navigation.check_real()?;
        Self::real(cfg, scene, address, at_start, None)
    }

    /// The same with a virtual robot.
    pub fn practise(robot: &Path, scene: &Scene) -> anyhow::Result<Self> {
        let cfg = RobotConfig::load(robot)?;
        let (practice, cfg, address) = Practice::start(&cfg, scene)?;
        Self::real(cfg, scene, &address, true, Some(practice))
    }

    fn real(
        cfg: RobotConfig,
        scene: &Scene,
        address: &Address,
        at_start: bool,
        practice: Option<Practice>,
    ) -> anyhow::Result<Self> {
        let mode = Mode::Real {
            driver: Driver::listen(&cfg, address, stands_at(&cfg, scene, at_start))?,
            twin: Box::new(Simulation::new(&cfg, scene)?),
            start: Instant::now(),
            about: RealRobot::default(),
            practice,
        };
        Self::new(cfg, scene, mode)
    }

    /// Lets the real robot move, with this share of its speed limits. It keeps
    /// clear of what is in `scene`.
    /// With `map`, positions are on that map; with `find` too, the robot finds
    /// out by itself where on it it stands.
    pub fn drive(
        &mut self,
        scene: &Scene,
        speed: f64,
        at_start: bool,
        map: Option<GridMap>,
        find: bool,
    ) -> anyhow::Result<()> {
        let mut cfg = self.cfg.clone();
        cfg.slow_down(speed);
        let Mode::Real { driver, twin, .. } = &mut self.mode else {
            return Ok(());
        };
        **twin = Simulation::new(&cfg, scene)?;
        driver.drive(Terms {
            obstacles: scene.obstacles(&cfg)?,
            keep_out: scene.keep_out(),
            stands_at: stands_at(&cfg, scene, at_start && !find),
            map,
            find,
            cfg,
        });
        self.places = scene.places.clone();
        self.zones = scene.zones.clone();
        self.generation += 1;
        self.scan = None;
        Ok(())
    }

    fn new(cfg: RobotConfig, scene: &Scene, mode: Mode) -> anyhow::Result<Self> {
        let mut moving = Vec::new();
        // An arm robot, or the arm that a wheeled or legged robot carries.
        let mut info = None;
        if let Some(a) = cfg.arm() {
            let chain = Chain::of(a)?;
            let tool = chain.tool(&a.home).translation.vector.into();
            moving = (chain.limits.iter().zip(chain.moving()))
                .map(|(limit, (_, slides))| (limit.name.clone(), slides))
                .collect();
            info = Some(ArmInfo {
                reach: chain.reach(),
                tool,
            });
        }
        let arm = info.filter(|_| matches!(cfg.kind, RobotKind::Arm(_)));
        Ok(Self {
            arm,
            cfg,
            scene_name: scene.name.clone(),
            places: scene.places.clone(),
            zones: scene.zones.clone(),
            mode,
            paused: false,
            pace: 1.0,
            generation: 0,
            odom: None,
            scan: None,
            imu: None,
            joints: Vec::new(),
            goal: None,
            mission: Vec::new(),
            put_aside: None,
            view: View::default(),
            error: None,
            notice: None,
            history: History::default(),
            from_program: History::default(),
            seen: Sensors::default(),
            recording: None,
            by_hand: false,
            angles: Angles::Degrees,
            moving,
            said: Vec::new(),
            finding: None,
            photos: Vec::new(),
            orders: 0,
            failures: 0,
        })
    }

    /// Takes over from `old` in the window.
    pub fn replace(&mut self, mut new: Session) {
        new.generation = self.generation + 1;
        new.pace = self.pace;
        new.angles = self.angles;
        new.recording = self.recording.take();
        if new.mission.is_empty() && new.is_arm() == self.is_arm() {
            new.mission = std::mem::take(&mut self.mission);
            new.put_aside = self.put_aside.take();
        }
        *self = new;
    }

    pub fn is_real(&self) -> bool {
        matches!(self.mode, Mode::Real { .. })
    }

    /// None in the simulation.
    pub fn real_robot(&self) -> Option<&RealRobot> {
        match &self.mode {
            Mode::Real { about, .. } => Some(about),
            Mode::Simulated { .. } => None,
        }
    }

    pub fn is_practice(&self) -> bool {
        matches!(
            &self.mode,
            Mode::Real {
                practice: Some(_),
                ..
            }
        )
    }

    /// Whether goals have any effect: not while it only listens.
    pub fn can_move(&self) -> bool {
        self.real_robot().is_none_or(|r| r.driving)
    }

    pub fn can_land(&self) -> bool {
        let drone = matches!(self.cfg.kind, RobotKind::Drone(_));
        drone && self.real_robot().is_some_and(|r| r.can_land)
    }

    pub fn land(&mut self) {
        self.goal = None;
        if let Mode::Real { driver, .. } = &self.mode {
            driver.land();
        }
    }

    /// Tells the real robot's own navigation that it stands at x, y and
    /// heading.
    pub fn set_pose(&mut self, at: [f64; 3]) {
        if let Mode::Real { driver, .. } = &self.mode {
            driver.set_pose(at);
            self.notice = Some("The robot was told where it stands.".into());
        }
    }

    /// Says `text` on the real robot's speaker.
    pub fn say(&self, text: String) {
        if let Mode::Real { driver, .. } = &self.mode {
            driver.say(text);
        }
    }

    /// The words that the mission said since this was last asked, to speak
    /// them.
    pub fn take_said(&mut self) -> Vec<Words> {
        if let Mode::Simulated { run, .. } = &mut self.mode {
            self.said.append(&mut run.lead.said);
        }
        std::mem::take(&mut self.said)
    }

    /// The cameras that Photo steps asked to take pictures with since this
    /// was last asked: the app takes the pictures.
    pub fn take_photos(&mut self) -> Vec<Cameras> {
        if let Mode::Simulated { run, .. } = &mut self.mode {
            self.photos.append(&mut run.take_photos());
        }
        std::mem::take(&mut self.photos)
    }

    /// What the real robot's microphone heard since this was last asked.
    pub fn take_sound(&mut self) -> Option<robo_link::Audio> {
        match &mut self.mode {
            Mode::Real { about, .. } => about.sound.take(),
            Mode::Simulated { .. } => None,
        }
    }

    /// Tells the real robot's SLAM something, such as to save its map.
    pub fn slam(&mut self, order: SlamOrder) {
        if let Mode::Real { driver, .. } = &self.mode {
            driver.slam(order);
            self.notice = Some("Sent to the robot. Its answer comes in a moment.".into());
        }
    }

    /// Where `frame` is on the real robot, from its tf: the position and the
    /// rotation (x, y, z, w) from its body.
    pub fn frame(&self, frame: &str) -> Option<([f64; 3], [f64; 4])> {
        let frames = self.real_robot()?.frames.as_ref()?;
        let odom = self.odom.as_ref();
        let base = odom.map_or("", |o| o.child_frame_id.as_str());
        let place = frames.place(frame, frames.base(base))?;
        let t = place.translation.vector;
        let r = place.rotation;
        Some(([t.x, t.y, t.z], [r.i, r.j, r.k, r.w]))
    }

    pub fn sim(&self) -> &Simulation {
        match &self.mode {
            Mode::Simulated { run, .. } => &run.sim,
            Mode::Real { twin, .. } => twin,
        }
    }

    /// The simulation, to be run by a program, with what its sensors
    /// measured last. None for a real robot.
    pub fn for_program(&mut self) -> Option<(&mut Runner, &mut Sensors)> {
        match &mut self.mode {
            Mode::Simulated { run, .. } => Some((run, &mut self.seen)),
            Mode::Real { .. } => None,
        }
    }

    /// Whether the robot is an arm, which stands where it is bolted.
    pub fn is_arm(&self) -> bool {
        self.arm.is_some()
    }

    /// Whether the robot has an arm: it is one, or it carries one.
    pub fn has_arm(&self) -> bool {
        self.cfg.arm().is_some()
    }

    /// Gives the robot's arm the pose `name`, at joint angles `q`, or puts it
    /// in the place of the pose with that name, such as one just saved in the
    /// robot's file. The robot, the Route tab and programs started from now
    /// on know it at once. Says why the simulated arm cannot take it; a real
    /// robot's brain says so in a notice.
    pub fn add_pose(&mut self, name: &str, q: &[f64]) -> Result<(), String> {
        let added = match &mut self.mode {
            Mode::Simulated { run, .. } => run.add_pose(name, q),
            Mode::Real { driver, .. } => {
                driver.add_pose(name, q);
                Ok(())
            }
        };
        if added.is_ok()
            && let Some(arm) = self.cfg.arm_mut()
        {
            arm.poses.insert(name.to_owned(), q.to_vec());
        }
        added
    }

    /// Where a link of the robot's arm is in the world now, z up: its
    /// position and rotation (x, y, z, w). "tool" is the tool point. None
    /// when the arm has no such link.
    pub fn link_place(&self, link: &str) -> Option<([f32; 3], [f32; 4])> {
        self.sim().link_place(link)
    }

    /// The name that a Find step of the simulated robot looks for now, such
    /// as "crate". None for a real robot, or while it looks for nothing.
    pub fn looking_for(&self) -> Option<&str> {
        self.finding.as_ref().map(Words::as_str)
    }

    /// Moves the arm's tool to `at`, pointing down. `at` is from the arm's
    /// base, as the arm's picture has it. An arm robot goes there as with
    /// `go`. An arm that a robot carries goes there along a straight line,
    /// while the robot stands still: from where its brain believes the robot
    /// is. With `later`, it does so after what it does now, as the next
    /// step.
    pub fn move_tool(&mut self, at: [f64; 3], later: bool) {
        let Some(arm) = self.cfg.carried_arm() else {
            if later {
                self.go_later(at);
            } else {
                self.go(at);
            }
            return;
        };
        let Some(robot) = self.pose() else {
            self.notice = Some(UNPLACED.into());
            return;
        };
        let line = on_robot(robot, arm, Pose::at(at)).position;
        if later {
            self.then(Goal::Line { line });
        } else {
            self.go_to(Goal::Line { line });
        }
    }

    /// Moves the arm's tool to `pose`, from the arm's base and turned as the
    /// pose says, as when its joints are moved by hand. An arm that a robot
    /// carries goes there along a straight line.
    pub fn move_tool_to(&mut self, pose: Pose) {
        let Some(arm) = self.cfg.carried_arm() else {
            self.go_pose(pose);
            return;
        };
        let Some(robot) = self.pose() else {
            self.notice = Some(UNPLACED.into());
            return;
        };
        let goal = on_robot(robot, arm, pose);
        if !self.can_move() {
            return;
        }
        self.record(Goal::Line {
            line: goal.position,
        });
        self.start_over(Vec::new());
        self.goal = Some(goal);
        self.send(vec![Step::Line(goal)]);
    }

    /// Whether the joint named `joint` slides, so that its position is in
    /// metres, not an angle in radians.
    pub fn slides(&self, joint: &str) -> bool {
        (self.moving.iter()).any(|(name, slides)| *slides && name == joint)
    }

    /// Whether each of an arm's joints slides, in the order of its model.
    pub fn sliding(&self) -> Vec<bool> {
        self.moving.iter().map(|(_, slides)| *slides).collect()
    }

    /// Whether `goal` is outside the floor of the simulation, where the robot
    /// cannot go, and says so if it is. Arms reach where they can.
    fn off_floor(&mut self, goal: &Goal) -> bool {
        let Some([x, y, _]) = goal.point() else {
            return false;
        };
        let on = self.is_real() || self.is_arm() || self.sim().on_floor([x as f32, y as f32]);
        if !on {
            self.notice = Some("That is outside the scene.".into());
        }
        !on
    }

    fn pose_for(&self, position: [f64; 3]) -> Pose {
        let mut goal = Pose::at(position);
        if self.is_arm() {
            // The tool points straight down.
            goal.orientation = DOWN;
        }
        goal
    }

    /// A goal for the tool of the robot's arm, its own or the one it
    /// carries, which points straight down.
    fn tool_pose(&self, position: [f64; 3]) -> Pose {
        let mut goal = Pose::at(position);
        if self.has_arm() {
            goal.orientation = DOWN;
        }
        goal
    }

    fn step_for(&self, goal: &Goal) -> Step {
        match goal {
            Goal::Line { line } => Step::Line(self.tool_pose(*line)),
            // Only robots that stand on the floor or fly face a way.
            Goal::Facing { .. } if !self.is_arm() => goal.step(),
            _ => match goal.point() {
                Some(p) => Step::Go(self.pose_for(p)),
                None => goal.step(),
            },
        }
    }

    pub fn go(&mut self, position: [f64; 3]) {
        self.go_to(Goal::At(position));
    }

    /// Does this one goal, instead of what it does now. It becomes the only
    /// step, and steps that were built are put aside, to bring them back.
    pub fn go_to(&mut self, goal: Goal) {
        if self.can_move() && !self.off_floor(&goal) {
            self.record(goal);
            self.start_over(vec![goal]);
            self.run_mission();
        }
    }

    /// Makes `steps` the steps. The old ones are put aside, unless they are
    /// a single step, such as a click made, while others are kept already.
    fn start_over(&mut self, steps: Vec<Goal>) {
        let old = std::mem::replace(&mut self.mission, steps);
        if old.len() > 1 || (!old.is_empty() && self.put_aside.is_none()) {
            self.put_aside = Some((old, REPLACED));
        }
    }

    /// Does these steps, one after the other, instead of what it does now,
    /// and leaves the steps of the mission as they are, as a route does.
    /// Returns whether it took them: not while it only listens, nor with a
    /// goal outside the scene.
    pub fn run_steps(&mut self, steps: Vec<Step>) -> bool {
        if !self.can_move() || steps.is_empty() {
            return false;
        }
        for step in &steps {
            if let Some(p) = step.pose()
                && self.off_floor(&Goal::At(p.position))
            {
                return false;
            }
        }
        self.send_steps(steps);
        true
    }

    /// Moves an arm's tool to `pose`, turned as the pose says, as when its
    /// joints are moved by hand. A real arm, too, avoids obstacles on its way.
    pub fn go_pose(&mut self, pose: Pose) {
        if !self.can_move() {
            return;
        }
        self.record(Goal::At(pose.position));
        self.start_over(Vec::new());
        self.goal = Some(pose);
        self.send(vec![Step::Go(pose)]);
    }

    /// Gives the robot these steps, instead of what it does now.
    fn send(&mut self, steps: Vec<Step>) {
        self.orders = self.orders.wrapping_add(1);
        match &mut self.mode {
            Mode::Simulated { run, .. } => {
                run.lead.manual = None;
                run.forget_steps();
                // It takes the first one as soon as it has seen something.
                run.lead.goals = steps.into();
            }
            Mode::Real { driver, .. } => driver.go(steps),
        }
    }

    /// Remembers a goal, while recording.
    pub fn record(&mut self, goal: Goal) {
        if let Some(goals) = &mut self.recording {
            goals.push(goal);
        }
    }

    /// Does all the steps of the mission, one after the other.
    pub fn run_mission(&mut self) {
        let goals = self.mission.iter().map(|g| self.step_for(g)).collect();
        self.send_steps(goals);
    }

    /// Gives the robot these steps, instead of what it does now, and shows
    /// where it goes.
    fn send_steps(&mut self, goals: Vec<Step>) {
        if goals.is_empty() || !self.can_move() {
            return;
        }
        // An arm that only grips stays where it is.
        self.goal = goals.iter().find_map(|g| g.pose().copied()).or(self.goal);
        self.send(goals);
    }

    /// Goes there after the goals it already has.
    pub fn go_later(&mut self, position: [f64; 3]) {
        self.then(Goal::At(position));
    }

    /// Does this after what it does now, if anything. It is added after the
    /// steps: a robot that does nothing does only this one.
    pub fn then(&mut self, next: Goal) {
        if !self.can_move() || self.off_floor(&next) {
            return;
        }
        self.record(next);
        // Steps added after a clear are new ones: the old stay away.
        if self.mission.is_empty() {
            self.put_aside = None;
        }
        self.mission.push(next);
        let goal = self.step_for(&next);
        // Waiting or looking around, it has no goal to show, but is busy.
        let busy = matches!(&self.mode, Mode::Simulated { run, .. } if run.busy());
        if self.goal.is_none() && !busy {
            return self.send_steps(vec![goal]);
        }
        let now = self.goal.map(Step::Go);
        self.orders = self.orders.wrapping_add(1);
        match &mut self.mode {
            Mode::Simulated { run, .. } => {
                run.lead.goal = run.lead.goal.or(now);
                run.lead.goals.push_back(goal);
            }
            Mode::Real { driver, .. } => driver.go_later(goal),
        }
    }

    /// The goals after the current one.
    pub fn later(&self) -> Vec<Pose> {
        match &self.mode {
            Mode::Simulated { run, .. } => (run.lead.goals.iter())
                .filter_map(|g| g.pose().copied())
                .collect(),
            Mode::Real { about, .. } => about.later.clone(),
        }
    }

    /// How many steps wait after the one that it does now.
    pub fn queued(&self) -> usize {
        match &self.mode {
            Mode::Simulated { run, .. } => run.lead.goals.len(),
            Mode::Real { about, .. } => about.steps_left,
        }
    }

    /// Whether it does a step now that goes nowhere, such as waiting, sitting
    /// down or looking around.
    pub fn busy(&self) -> bool {
        match &self.mode {
            Mode::Simulated { run, .. } => run.busy(),
            Mode::Real { about, .. } => about.doing,
        }
    }

    /// Forgets the walls that the simulated robot drew, so that it maps the
    /// place anew from where it stands. It still knows where it is. A real
    /// robot's map is kept on its own thread, and stays.
    pub fn clear_map(&mut self) {
        let Mode::Simulated { run, .. } = &mut self.mode else {
            return;
        };
        let Some(pose) = run.lead.brain.pose() else {
            return;
        };
        let [x, y, _] = pose.position;
        run.lead.brain.set_map(GridMap::around([x, y]));
        self.view.map = View::map_of(&*run.lead.brain);
        self.notice = Some("The map was cleared. It grows again from what the laser sees.".into());
    }

    /// Moves it directly, as long as this is called again and again. `None`
    /// ends it.
    pub fn manual(&mut self, twist: Option<Twist>) {
        // A recording goes where driving by hand ended, facing the same way.
        if twist.is_none()
            && std::mem::take(&mut self.by_hand)
            && let Some(pose) = self.pose()
        {
            let heading = pose.yaw().to_degrees();
            self.record(Goal::Facing {
                at: pose.position,
                heading,
            });
        }
        self.by_hand |= twist.is_some();
        if twist.is_some() {
            self.orders = self.orders.wrapping_add(1);
        }
        match &mut self.mode {
            Mode::Simulated { run, .. } => {
                if twist.is_some() {
                    self.goal = None;
                    run.forget_steps();
                    run.lead.brain.cancel();
                }
                run.lead.manual = twist;
            }
            Mode::Real { driver, .. } => {
                if let Some(twist) = twist {
                    self.goal = None;
                    driver.manual(twist);
                }
            }
        }
    }

    /// Saves the map that the robot drew, as `file` (YAML) and an image.
    /// The map that the simulated robot drew. None for real robots, which
    /// draw on their own thread.
    pub fn drawn_map(&self) -> Option<GridMap> {
        match &self.mode {
            Mode::Simulated { run, .. } => run.lead.brain.map().cloned(),
            Mode::Real { .. } => None,
        }
    }

    pub fn save_map(&mut self, file: PathBuf) {
        match &self.mode {
            Mode::Simulated { run, .. } => {
                let saved = match run.lead.brain.map() {
                    Some(map) => map.save(&file),
                    None => Err(anyhow::anyhow!("this robot draws no map")),
                };
                match saved {
                    Ok(()) => {
                        self.notice = Some(format!("The map was saved as {}", file.display()))
                    }
                    Err(e) => self.error = Some(format!("The map was not saved: {e:#}")),
                }
            }
            Mode::Real { driver, .. } => driver.save_map(file),
        }
    }

    pub fn stop(&mut self) {
        self.orders = self.orders.wrapping_add(1);
        self.goal = None;
        self.finding = None;
        match &mut self.mode {
            Mode::Simulated { run, .. } => {
                run.forget_steps();
                run.lead.manual = None;
                run.lead.brain.cancel();
            }
            Mode::Real { driver, .. } => driver.stop(),
        }
    }

    /// Simulates a little while it is paused.
    pub fn step(&mut self) {
        if !self.is_real() {
            let pace = std::mem::replace(&mut self.pace, 1.0);
            self.paused = false;
            self.advance_anyway(0.05);
            self.paused = true;
            self.pace = pace;
        }
    }

    /// Whether the robot moves, so the picture changes all the time.
    pub fn is_moving(&self) -> bool {
        match &self.mode {
            Mode::Simulated { run, .. } => {
                !self.paused && (self.view.state == State::Moving || run.lead.manual.is_some())
            }
            Mode::Real { .. } => self.view.state == State::Moving,
        }
    }

    /// Whether something else changes the picture all the time, such as people
    /// walking or a real robot sending what it sees.
    pub fn is_lively(&self) -> bool {
        match &self.mode {
            Mode::Simulated { run, .. } => !self.paused && run.sim.is_lively(),
            Mode::Real { .. } => true,
        }
    }

    /// Where the robot is, as far as its brain knows.
    pub fn pose(&self) -> Option<Pose> {
        let measured = self.odom.as_ref().map(|o| o.pose);
        self.view.pose.or(measured)
    }

    /// What the graphs show.
    fn measure(&mut self) {
        let now = match &self.mode {
            Mode::Simulated { run, .. } => run.sim.time(),
            Mode::Real { start, .. } => start.elapsed().as_secs_f64(),
        };
        // Most frames come between two samples.
        if !self.history.due(now) {
            return;
        }
        let mut values = Vec::new();
        // Angles in the chosen unit, and named so; a new unit starts the
        // graphs again. Joints that slide are in metres.
        let unit = self.angles.name();
        let angle = |rad: f64| self.angles.show(rad.to_degrees());
        if self.is_arm() {
            for (name, q) in self.joints.iter().take(8) {
                let value = if self.slides(name) {
                    (format!("{name} m"), *q)
                } else {
                    (format!("{name} {unit}"), angle(*q))
                };
                values.push(value);
            }
        } else if let Some(odom) = &self.odom {
            let [x, y, z] = odom.twist.linear;
            let speed = (x * x + y * y + z * z).sqrt();
            values.push(("Speed m/s".into(), speed));
            let turning = angle(odom.twist.angular[2]);
            values.push((format!("Turning {unit}/s"), turning));
            if let Some(scan) = &self.scan {
                let nearest = scan.hits().map(|[x, y]| x.hypot(y)).reduce(f64::min);
                let nearest = nearest.unwrap_or(f64::NAN);
                values.push(("Nearest obstacle m".into(), nearest));
            }
            if let Some(imu) = &self.imu {
                let [x, y, _] = imu.linear_acceleration;
                let turn = angle(imu.angular_velocity[2]);
                values.push((format!("Gyro, turning {unit}/s"), turn));
                values.push(("IMU, acceleration m/s²".into(), x.hypot(y)));
            }
            if let (false, Some(pose)) = (self.is_real(), self.pose()) {
                let (a, b) = (pose.position, self.sim().truth().pose.position);
                let off = (a[0] - b[0]).hypot(a[1] - b[1]);
                values.push(("Error of its position m".into(), off));
            }
        }
        if !values.is_empty() {
            self.history.add(now, values);
        }
    }

    /// Call once per frame with the time since the last one. While nothing
    /// moves, nothing is simulated, to save power.
    pub fn advance(&mut self, dt: f64) {
        self.run_for(dt, true);
    }

    /// Simulates `dt` seconds even when nothing moves.
    pub fn advance_anyway(&mut self, dt: f64) {
        self.run_for(dt, false);
    }

    /// Whether the simulation rests, because nothing moves.
    pub fn rests(&self) -> bool {
        match &self.mode {
            Mode::Simulated { run, .. } => at_rest(run, &self.view),
            Mode::Real { .. } => false,
        }
    }

    fn run_for(&mut self, dt: f64, may_rest: bool) {
        let result = match &mut self.mode {
            Mode::Simulated { .. } if self.paused => return,
            Mode::Simulated { run, due } if may_rest && at_rest(run, &self.view) => {
                *due = 0.0;
                return;
            }
            Mode::Simulated { run, due } => {
                let mut seen = Sensors::default();
                let step = 1.0 / STEPS_PER_SECOND as f64;
                // A slow computer simulates slower instead of freezing.
                *due = (*due + dt * self.pace).min(0.1 * self.pace.max(1.0));
                let limit = Instant::now() + Duration::from_millis(14);
                let mut result = Ok(());
                while *due >= step && Instant::now() < limit {
                    *due -= step;
                    match run.step() {
                        Ok(Some(s)) => seen.update(s),
                        Ok(None) => {}
                        Err(e) => {
                            result = Err(e);
                            break;
                        }
                    }
                }
                result.map(|()| seen)
            }
            Mode::Real {
                driver,
                twin,
                about,
                ..
            } => {
                let report = driver.poll();
                let mut sound = about.sound.take();
                if let Some(more) = report.sound {
                    robo_link::Audio::gather(&mut sound, more);
                }
                twin.mirror(&report.sensors);
                twin.animate(dt as f32);
                self.view = report.view;
                // A step that goes somewhere is the new goal; another, such
                // as gripping, keeps it.
                self.goal = match &report.goal {
                    Some(step) => step.pose().copied().or(self.goal),
                    None => None,
                };
                self.said.extend(report.said);
                self.photos.extend(report.photos);
                let steps_left = report.later.len();
                let doing = (report.goal.as_ref()).is_some_and(|s| s.pose().is_none());
                if let Some(file) = report.saved {
                    self.notice = Some(format!("The map was saved as {}", file.display()));
                }
                *about = RealRobot {
                    driving: report.driving,
                    rates: report.rates,
                    silence: report.silence,
                    offers: report.offers,
                    traffic: report.traffic,
                    status: report.status,
                    can_land: report.can_land,
                    robot_map: report.robot_map,
                    picture: report.picture,
                    depth: report.depth,
                    thermal: report.thermal,
                    cloud: report.cloud,
                    pictures: report.pictures,
                    thermals: report.thermals,
                    clouds: report.clouds,
                    frames: report.frames,
                    costmaps: report.costmaps,
                    plan: report.plan,
                    later: (report.later.iter())
                        .filter_map(|g| g.pose().copied())
                        .collect(),
                    sound,
                    microphone: report.microphone,
                    speaker: report.speaker,
                    steps_left,
                    doing,
                };
                if report.error.is_some() {
                    self.error = report.error;
                }
                // The driver ends the steps when one fails, and says why
                // once: a route and a running program hear of it.
                if let Some(why) = report.failed {
                    self.failures = self.failures.wrapping_add(1);
                    self.error = Some(crate::programs::stopped(&why));
                }
                if report.notice.is_some() {
                    self.notice = report.notice;
                }
                Ok(report.sensors)
            }
        };
        match result {
            Ok(seen) => {
                self.seen.update(seen.clone());
                if let Mode::Simulated { run, .. } = &self.mode {
                    let map = seen.scan.is_some().then(|| View::map_of(&*run.lead.brain));
                    self.view.update(&*run.lead.brain, map);
                }
                self.odom = seen.odom.or(self.odom.take());
                self.scan = seen.scan.or(self.scan.take());
                self.imu = seen.imu.or(self.imu.take());
                if let Some(j) = seen.joints {
                    self.joints = j.name.into_iter().zip(j.position).collect();
                }
            }
            Err(e) => {
                self.error = Some(format!("{e:#}"));
                self.paused = true;
            }
        }
        self.measure();
        if let Mode::Simulated { run, .. } = &mut self.mode {
            // A running program hears why through the count and the error.
            if let Some(why) = run.lead.failed.take() {
                self.failures = self.failures.wrapping_add(1);
                self.error = Some(crate::programs::stopped(&why));
            }
            if run.sim.take_rescued() {
                self.notice = Some(LEFT_SCENE.into());
            }
            // What a Find step looks for, also once it is the last step and
            // no longer the runner's goal, until it has looked.
            self.finding = match &run.lead.goal {
                Some(Step::Find(words)) => Some(*words),
                Some(_) => None,
                None if run.busy() => self.finding,
                None => None,
            };
            let reached = run.lead.brain.state() == State::Reached;
            let more = !run.lead.goals.is_empty();
            if let Some(p) = run.lead.goal.as_ref().and_then(Step::pose) {
                self.goal = Some(*p);
            }
            if !more {
                // The last one is like a goal that was clicked.
                run.lead.goal = None;
            } else if reached {
                return;
            }
            if reached && self.arm.is_none() {
                self.goal = None;
            }
        }
    }
}

/// `pose`, from the base of the arm that a robot carries, in the world, for
/// the robot at `robot`: turned as the robot is, and from the floor below
/// it, as the arm's mount is.
fn on_robot(robot: Pose, arm: &Arm, pose: Pose) -> Pose {
    let mount = arm.mount_yaw.to_radians();
    let heading = robot.yaw();
    let [x, y, z] = pose.position;
    let [mx, my, mz] = arm.mount;
    let (s, c) = mount.sin_cos();
    let (ax, ay) = (mx + c * x - s * y, my + s * x + c * y);
    let (s, c) = heading.sin_cos();
    let [rx, ry, _] = robot.position;
    let position = [rx + c * ax - s * ay, ry + s * ax + c * ay, mz + z];
    let orientation = if pose.has_orientation() {
        about_z(heading + mount, pose.orientation)
    } else {
        pose.orientation
    };
    Pose {
        position,
        orientation,
    }
}

/// The orientation `q`, x, y, z and w, turned `angle` radians about z.
fn about_z(angle: f64, [x, y, z, w]: [f64; 4]) -> [f64; 4] {
    let (s, c) = (angle / 2.0).sin_cos();
    [c * x - s * y, c * y + s * x, c * z + s * w, c * w - s * z]
}

/// Where the robot stands in the scene when it starts, with its heading in
/// radians. Arms are bolted to it.
fn stands_at(cfg: &RobotConfig, scene: &Scene, at_start: bool) -> Option<[f64; 3]> {
    let moves = !matches!(cfg.kind, RobotKind::Arm(_));
    let start = scene.start_radians().map(f64::from);
    (moves && at_start).then_some(start)
}

/// Nothing moves, and nothing will until it is told to: no goal, no keys
/// held, and every body stands still.
fn at_rest(run: &Runner, view: &View) -> bool {
    let done = matches!(view.state, State::Idle | State::Reached);
    let told = !run.lead.goals.is_empty() || run.lead.manual.is_some() || run.busy();
    done && !told && run.sim.time() > 1.0 && run.sim.at_rest()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The simulated AMR in the empty scene.
    fn session() -> Session {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let scene = Scene::load(root.join("scenes/empty.toml")).unwrap();
        Session::simulate(&root.join("robots/amr.toml"), &scene).unwrap()
    }

    /// Where each step goes, to compare them.
    fn points(steps: &[Goal]) -> Vec<Option<[f64; 3]>> {
        steps.iter().map(Goal::point).collect()
    }

    const A: Goal = Goal::At([1.0, 0.0, 0.0]);
    const B: Goal = Goal::At([2.0, 0.0, 0.0]);
    const C: Goal = Goal::At([3.0, 0.0, 0.0]);

    #[test]
    fn a_step_is_added_after_the_others() {
        let mut session = session();
        session.mission = vec![A, B];
        // The robot does nothing: it does the new step only, and the others
        // stay.
        session.then(C);
        assert_eq!(points(&session.mission), points(&[A, B, C]));
        assert_eq!(session.goal.map(|g| g.position), C.point());
        // Busy, the next one waits for its turn.
        session.then(A);
        assert_eq!(session.mission.len(), 4);
        assert!(session.queued() > 0);
    }

    #[test]
    fn steps_that_were_built_are_put_aside_for_a_new_goal() {
        let mut session = session();
        session.mission = vec![A, B];
        session.go_to(C);
        assert_eq!(points(&session.mission), points(&[C]));
        let (kept, why) = session.put_aside.clone().unwrap();
        assert_eq!((points(&kept), why), (points(&[A, B]), REPLACED));
        // Another click keeps the steps that were built.
        session.go_to(A);
        assert_eq!(session.put_aside.as_ref().unwrap().0.len(), 2);
    }

    #[test]
    fn a_route_leaves_the_steps_alone_and_is_seen_taken_over() {
        let mut session = session();
        session.mission = vec![A, B];
        let steps = [C, A].iter().map(Goal::step).collect();
        assert!(session.run_steps(steps));
        let orders = session.orders;
        assert_eq!(points(&session.mission), points(&[A, B]));
        assert!(session.put_aside.is_none());
        assert_eq!(session.goal.map(|g| g.position), C.point());
        assert_eq!(session.queued(), 2, "none is taken yet");
        assert!(!session.busy());
        // Outside the scene, nothing is taken.
        let far = vec![Goal::At([15.0, 0.0, 0.0]).step()];
        assert!(!session.run_steps(far));
        assert_eq!(session.orders, orders);
        session.stop();
        assert_ne!(session.orders, orders, "stopped");
        assert_eq!(session.queued(), 0);
    }

    #[test]
    fn a_find_step_tells_what_it_looks_for() -> anyhow::Result<()> {
        let mut session = session();
        assert_eq!(session.looking_for(), None);
        let find = Words::new("unicorn")?;
        session.then(Goal::Find { find });
        // It takes the step once it has seen something, after half a
        // second; a slow computer simulates less per call.
        for _ in 0..400 {
            if session.looking_for().is_some() {
                break;
            }
            session.advance_anyway(0.05);
        }
        assert_eq!(session.looking_for(), Some("unicorn"));
        session.stop();
        assert_eq!(session.looking_for(), None);
        Ok(())
    }

    #[test]
    fn goals_for_a_carried_arm_turn_with_the_robot() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(include_str!("../../../robots/arm6.toml"))?;
        let mut arm = cfg.arm().cloned().expect("an arm");
        (arm.mount, arm.mount_yaw) = ([0.2, 0.0, 0.4], 0.0);
        // Facing along y.
        let robot = Pose::facing([1.0, 2.0, 0.0], std::f64::consts::FRAC_PI_2);
        let mut tool = Pose::at([0.1, 0.0, 0.3]);
        tool.orientation = DOWN;
        let goal = on_robot(robot, &arm, tool);
        let [x, y, z] = goal.position;
        let near = |a: f64, b: f64| (a - b).abs() < 1e-9;
        assert!(near(x, 1.0) && near(y, 2.3) && near(z, 0.7));
        // It still points down.
        let [qx, qy, qz, qw] = goal.orientation;
        assert!(qz.abs() < 1e-9 && qw.abs() < 1e-9);
        assert!((qx * qx + qy * qy - 1.0).abs() < 1e-9);
        // A goal without a way to point keeps none.
        let any = on_robot(robot, &arm, Pose::at([0.0; 3]));
        assert!(!any.has_orientation());
        Ok(())
    }

    #[test]
    fn goals_outside_the_scene_are_refused() {
        let mut session = session();
        session.mission = vec![A];
        session.go_to(Goal::At([15.0, 0.0, 0.0]));
        assert_eq!(points(&session.mission), points(&[A]));
        let told = session.notice.as_deref();
        assert_eq!(told, Some("That is outside the scene."));
    }
}
