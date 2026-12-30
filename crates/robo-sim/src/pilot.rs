//! A simulation and the brains that drive its robots, in lockstep: a pilot
//! for each robot, which takes the steps it is told one after the other.

use crate::robots::Robot;
use crate::{Carry, Noise, STEPS_PER_SECOND, Scene, Simulation, give_truth};
use robo_brain::{Brain, NO_ARM, State, make_brain};
use robo_msgs::{
    Camera, Cameras, Command, Pose, RobotConfig, RobotKind, Sensors, Step, Twist, Words,
};
use std::collections::VecDeque;
use std::f32::consts::PI;

/// Drives one robot of a `Runner`: its brain, and the steps it is told to
/// take.
pub struct Pilot {
    /// Which robot of the simulation it drives: 0 for the first.
    robot: usize,
    pub brain: Box<dyn Brain>,
    /// Drives the robot with this velocity, instead of the brain.
    pub manual: Option<Twist>,
    /// What to do next, one after the other.
    pub goals: VecDeque<Step>,
    /// What it is doing, if that came from `goals`.
    pub goal: Option<Step>,
    /// The robot is to be picked up and put down elsewhere, once.
    pub carry: Option<Carry>,
    /// The brain is to be told where the robot was put.
    tell: bool,
    /// The brain is told where the robot really is, with every odometry, for
    /// `Localization::Perfect`.
    truth: bool,
    /// The words of `Step::Say`, for the app to speak. Test suites leave
    /// them.
    pub said: Vec<Words>,
    /// The cameras of each `Step::Photo`, for the app to take the pictures
    /// with. See `take_photos`.
    pub photos: Vec<Cameras>,
    /// Why a step failed, such as a `Step::Find` that found nothing. The
    /// steps after it are dropped.
    pub failed: Option<String>,
    /// What it does by itself now, rather than the brain.
    own: Option<Own>,
    /// The `Step::Body` it takes sent the arm to its pose of the same name
    /// too, and waits for it.
    arm_too: bool,
    /// What `Step::Find` looks with.
    camera: Camera,
    /// Where the robot really was when its sensors measured, for `truth`
    /// while they arrive late: what arrives is told where it was then.
    history: VecDeque<(f64, Pose)>,
    /// Since when it has had nothing to do, in simulated seconds.
    calm_since: Option<f64>,
}

/// A step that the pilot does by itself, rather than the brain.
#[derive(Clone, Copy)]
enum Own {
    /// Until this simulated time.
    Wait(f64),
    /// Until a walking robot has sat down or stood up.
    Posture,
    /// Until the joints of the robot's 3D model are in their body pose.
    Body,
    /// Turns until the camera sees it, or until it has turned `turned`
    /// radians, a full circle, or `until`, a simulated time, has come.
    /// `yaw`: its heading when it looked last.
    Find {
        words: Words,
        turned: f64,
        yaw: f64,
        until: f64,
    },
}

/// How fast a robot turns while it looks for something, in rad/s.
const LOOK_TURN: f64 = 0.4;

/// How much room a robot keeps to a thing that it goes to, at least, in
/// metres: between the thing's edge and the robot's, and between their
/// middles.
const APPROACH_ROOM: f64 = 0.15;
const NEAREST_APPROACH: f64 = 0.3;
/// The farthest from a thing that a robot goes to it, in metres.
const FARTHEST_APPROACH: f64 = 100.0;

/// The brain thinks at 20 Hz.
const THINK_EVERY: u64 = 12;

/// For how long a robot has nothing to do before it may rest, so that its
/// laser scanners scan less, in seconds: see `Simulation::rests`.
const CALM: f64 = 2.0;

/// With several robots, each brain hears where the others are twice a
/// second.
const OTHERS_EVERY: u64 = STEPS_PER_SECOND as u64 / 2;

/// `why` as the pilot's own reasons are: from a small letter, without a
/// full stop.
fn reason(why: &str) -> String {
    let why = why.trim_end_matches('.');
    let mut letters = why.chars();
    let first = letters.next().map(|c| c.to_ascii_lowercase());
    first.into_iter().chain(letters).collect()
}

/// A brain made for `cfg`, which knows what is in the way in `scene`.
fn brain_for(cfg: &RobotConfig, scene: &Scene) -> anyhow::Result<Box<dyn Brain>> {
    let mut brain = make_brain(cfg)?;
    brain.set_obstacles(&scene.obstacles(cfg)?);
    brain.set_keep_out(&scene.zones_kept_out());
    brain.set_steep(&scene.steep_for(cfg));
    // The floor is centred on 0, as the simulation's frame is.
    let [l, w] = scene.floor.map(f64::from);
    brain.set_area([0.0, 0.0, l, w]);
    Ok(brain)
}

impl Pilot {
    /// Drives the `robot`th robot, made from `cfg`, with `brain`.
    fn new(robot: usize, brain: Box<dyn Brain>, truth: bool, cfg: &RobotConfig) -> Self {
        Self {
            robot,
            brain,
            manual: None,
            goals: VecDeque::new(),
            goal: None,
            carry: None,
            tell: false,
            truth,
            said: Vec::new(),
            photos: Vec::new(),
            failed: None,
            own: None,
            arm_too: false,
            camera: cfg.camera().0,
            history: VecDeque::new(),
            calm_since: None,
        }
    }

    /// Which robot of the simulation it drives: 0 for the first.
    pub fn robot(&self) -> usize {
        self.robot
    }

    /// Gives the robot's arm the pose `name`, at joint angles `angles`, or
    /// puts it in the place of the pose with that name, such as one just
    /// saved in the robot's file: `Step::Pose` goes to it at once, without a
    /// new runner. Says why it cannot, such as for a robot without an arm.
    pub fn add_pose(&mut self, name: &str, angles: &[f64]) -> Result<(), String> {
        self.brain.add_pose(name, angles)
    }

    /// Drops the steps it has yet to do, and stops waiting or looking around.
    /// The brain goes on with its own goal.
    pub fn forget_steps(&mut self) {
        self.goals.clear();
        self.goal = None;
        self.own = None;
    }

    /// Whether it waits or looks around now, by itself rather than with the
    /// brain.
    pub fn busy(&self) -> bool {
        self.own.is_some()
    }

    /// Whether the step it took last from `goals` is done.
    pub fn done(&self) -> bool {
        match self.goal {
            None => false,
            Some(Step::Wait(_) | Step::Say(_) | Step::Find(_)) => self.own.is_none(),
            Some(Step::Sit | Step::Stand | Step::Photo(_)) => self.own.is_none(),
            Some(Step::Body(_)) => {
                self.own.is_none() && (!self.arm_too || self.brain.state() == State::Reached)
            }
            Some(_) => self.brain.state() == State::Reached,
        }
    }

    /// The cameras of the `Step::Photo`s since this was last asked, for the
    /// app to take the pictures with.
    pub fn take_photos(&mut self) -> Vec<Cameras> {
        std::mem::take(&mut self.photos)
    }

    /// Begins to sit down or to stand up. Other robots go on at once.
    fn sit(&mut self, sim: &mut Simulation, sit: bool) {
        if sim.set_sitting_of(self.robot, sit) {
            self.own = Some(Own::Posture);
        }
    }

    /// Sends the arm to its pose with this name, or says why it cannot.
    fn pose(&mut self, name: Words) {
        if let Err(why) = self.brain.go_to_pose(name.as_str()) {
            self.fail(reason(&why));
        }
    }

    /// Starts to look around for `words`, or says why it cannot.
    fn find(&mut self, sim: &mut Simulation, words: Words) {
        if matches!(sim.bodies[self.robot].robot, Robot::Arm(_)) {
            self.fail(format!("an arm cannot turn around to look for '{words}'"));
            return;
        }
        // What it found before is forgotten.
        sim.bodies[self.robot].found = None;
        let now = sim.time();
        self.own = Some(Own::Find {
            words,
            turned: 0.0,
            yaw: sim.pose_of(self.robot).yaw(),
            // Three times as long as a full circle takes, for when something
            // holds it.
            until: now + 3.0 * std::f64::consts::TAU / LOOK_TURN,
        });
    }

    /// Starts to go `distance` metres in front of the nearest thing called
    /// `words` that its camera sees now, facing it, as with `Step::Go`, or
    /// says why it cannot.
    fn approach(&mut self, sim: &Simulation, words: Words, distance: f64) {
        let i = self.robot;
        let flies = match sim.bodies[i].robot {
            Robot::Arm(_) => {
                self.fail(format!("an arm cannot go to '{words}'"));
                return;
            }
            Robot::Drone(_) => true,
            _ => false,
        };
        let Some(seen) = sim.seen_of(i, &self.camera, words.as_str()) else {
            self.fail(format!("does not see '{words}'"));
            return;
        };
        // The thing as seen from where the robot is, turned to where the
        // brain thinks it is, whose map the goal is on.
        let truth = sim.pose_of(i);
        let mine = self.brain.pose().unwrap_or(truth);
        let (sin, cos) = (mine.yaw() - truth.yaw()).sin_cos();
        let [dx, dy] = [0, 1].map(|k| seen.at[k] - truth.position[k]);
        let (dx, dy) = (cos * dx - sin * dy, sin * dx + cos * dy);
        let heading = match dx.hypot(dy) > 1e-6 {
            true => dy.atan2(dx),
            false => mine.yaw(),
        };
        // Never so near that it would touch it.
        let room = f64::from(sim.bodies[i].radius + seen.reach) + APPROACH_ROOM;
        let room = room.max(NEAREST_APPROACH);
        let gap = distance.max(room).min(FARTHEST_APPROACH);
        let [x, y, z] = mine.position;
        let (sin, cos) = heading.sin_cos();
        let at = [
            x + dx - cos * gap,
            y + dy - sin * gap,
            if flies { z } else { 0.0 },
        ];
        self.brain.set_goal(Pose::facing(at, heading));
    }

    /// The robot's 3D model takes its body pose `name`, and its arm, its own
    /// or one it carries, goes to its pose of the same name: either or both,
    /// as the robot has them. Says why it cannot, when it has neither.
    fn body(&mut self, sim: &mut Simulation, name: Words) {
        let i = self.robot;
        // An arm's model moves with the arm's own joints.
        let is_arm = matches!(sim.bodies[i].robot, Robot::Arm(_));
        let skin = sim.bodies[i].skin.as_ref().filter(|_| !is_arm);
        let angles = skin.and_then(|s| s.body_pose(name.as_str())).cloned();
        let arm = self.brain.pose_joints(name.as_str()).is_ok();
        if angles.is_none() && !arm {
            let armless = sim.bodies[i].robot.arm().is_none();
            self.fail(match (is_arm, armless, skin.is_some()) {
                (true, _, _) => format!("an arm takes arm poses, and it has none named '{name}'"),
                (_, true, false) => "this robot has no 3D model to pose".into(),
                (_, true, true) => format!("this robot has no body pose named '{name}'"),
                _ => format!("this robot has no body pose or arm pose named '{name}'"),
            });
            return;
        }
        if let Some(angles) = angles {
            sim.hold_body_of(i, Some(angles));
            self.own = Some(Own::Body);
        }
        self.arm_too = arm;
        if arm {
            self.pose(name);
        }
    }

    /// Ends the step it does, and drops the rest.
    fn fail(&mut self, why: String) {
        self.failed = Some(why);
        self.forget_steps();
    }

    /// Carries on with what it does by itself. Returns how to drive, when it
    /// drives rather than the brain.
    fn carry_on(&mut self, sim: &mut Simulation, now: f64) -> Option<Twist> {
        match self.own? {
            Own::Wait(until) => {
                if now >= until {
                    self.own = None;
                }
                None
            }
            Own::Posture => {
                if sim.settled_of(self.robot) {
                    self.own = None;
                }
                None
            }
            Own::Body => {
                if sim.body_arrived_of(self.robot) {
                    self.own = None;
                }
                None
            }
            Own::Find {
                words,
                turned,
                yaw,
                until,
            } => {
                if let Some(seen) = sim.seen_of(self.robot, &self.camera, words.as_str()) {
                    sim.bodies[self.robot].found = Some((seen.name, seen.at));
                    self.own = None;
                    return Some(Twist::default());
                }
                if turned >= std::f64::consts::TAU {
                    self.fail(format!("found no '{words}'"));
                    return Some(Twist::default());
                }
                if now >= until {
                    self.fail(format!("could not turn around to look for '{words}'"));
                    return Some(Twist::default());
                }
                let heading = sim.pose_of(self.robot).yaw();
                let by = heading - yaw;
                self.own = Some(Own::Find {
                    words,
                    turned: turned + by.sin().atan2(by.cos()).abs(),
                    yaw: heading,
                    until,
                });
                Some(Twist {
                    angular: [0.0, 0.0, LOOK_TURN],
                    ..Twist::default()
                })
            }
        }
    }

    /// What it does before a step of the simulation: it takes the next step
    /// from `goals`, when the last one is done.
    fn before(&mut self, sim: &mut Simulation) {
        let i = self.robot;
        // An arm that it carries is lower while it sits.
        self.brain.set_drop(f64::from(sim.sunk_of(i)));
        // The robot must have seen something before it can plan.
        let ready = match self.goal {
            _ if self.own.is_some() => false,
            None => sim.steps >= u64::from(STEPS_PER_SECOND / 2),
            Some(_) => self.done(),
        };
        if ready && let Some(mut step) = self.goals.pop_front() {
            let armless = sim.bodies[i].robot.arm().is_none();
            // A walking robot that sits stands up before it goes anywhere,
            // or turns to look around.
            let drives = match step {
                Step::Go(_) | Step::Find(_) | Step::Approach(..) => true,
                Step::Line(_) => armless,
                _ => false,
            };
            if drives && sim.sitting_of(i) {
                self.goals.push_front(step);
                step = Step::Stand;
            }
            // Before it starts, which may fail at once.
            self.goal = Some(step);
            match step {
                Step::Go(pose) => self.brain.set_goal(pose),
                Step::Line(pose) => self.brain.set_line(pose),
                Step::LineOf(arm, pose) => {
                    // The arms beside the first, by their names.
                    let others = sim.bodies[i].robot.more_arms();
                    match others.iter().position(|a| a.name() == arm.as_str()) {
                        Some(k) => self.brain.set_line_of(k + 1, pose),
                        None => self.fail(format!("the robot has no arm called '{arm}'")),
                    }
                }
                Step::Grip(_) | Step::UseTool(_) if armless => self.fail(reason(NO_ARM)),
                Step::Grip(close) => self.brain.grip(close),
                Step::UseTool(name) => self.brain.use_tool(name),
                Step::Wait(seconds) => self.own = Some(Own::Wait(sim.time() + seconds)),
                Step::Say(words) => self.said.push(words),
                Step::Find(words) => self.find(sim, words),
                Step::Approach(words, distance) => self.approach(sim, words, distance),
                Step::Body(name) => self.body(sim, name),
                Step::Sit => self.sit(sim, true),
                Step::Stand => self.sit(sim, false),
                Step::Pose(name) => self.pose(name),
                Step::Photo(cameras) => self.photos.push(cameras),
            }
        }
        // A robot that has had nothing to do for a while may rest.
        let now = sim.time();
        let calm = self.manual.is_none()
            && self.own.is_none()
            && self.carry.is_none()
            && !self.tell
            && self.goals.is_empty()
            && matches!(self.brain.state(), State::Idle | State::Reached);
        self.calm_since = if calm {
            Some(self.calm_since.unwrap_or(now))
        } else {
            None
        };
        sim.bodies[i].quiet = self.calm_since.is_some_and(|since| now - since >= CALM);
    }

    /// What it does after a step of the simulation, in which its robot
    /// measured `sensors`: the brain senses, and thinks when it is time.
    /// Returns the sensors, with where the robot is when the brain is told.
    fn after(
        &mut self,
        sim: &mut Simulation,
        mut sensors: Option<Sensors>,
    ) -> anyhow::Result<Option<Sensors>> {
        let i = self.robot;
        let now = sim.time();
        if let Some(carry) = self.carry.take_if(|c| now >= c.at) {
            self.carry_away(sim, carry);
        }
        let delay = sim.bodies[i].sensors.faults.delay;
        if self.truth && delay > 0.0 {
            if sensors.is_some() {
                self.history.push_back((now, sim.pose_of(i)));
            }
            // What never arrives, such as in an outage, is forgotten.
            let since = now - delay - 1.0;
            while self.history.front().is_some_and(|(t, _)| *t < since) {
                self.history.pop_front();
            }
        } else {
            self.history.clear();
        }
        if (self.tell || self.truth)
            && let Some(s) = &mut sensors
            && let Some(odom) = &s.odom
        {
            // As RViz's 2D Pose Estimate tells a real robot's navigation. The
            // true position, every time: where it was when the odometry was
            // measured, which may have come late.
            let header = odom.header.clone();
            let since = header.stamp.secs() - 1e-6;
            while self.history.front().is_some_and(|(t, _)| *t < since) {
                self.history.pop_front();
            }
            let pose = match self.history.front() {
                Some((t, pose)) if *t < since + 2e-6 => *pose,
                _ => sim.pose_of(i),
            };
            s.located = Some(robo_msgs::PoseStamped { header, pose });
            self.tell = false;
        }
        if let Some(s) = &mut sensors {
            // Scans sent again while the robot rests need not be taken in
            // again.
            let again = sim.bodies[i].resent;
            let scan = s.scan.take_if(|_| again);
            let scans = if again {
                std::mem::take(&mut s.scans)
            } else {
                Default::default()
            };
            self.brain.sense(s, now);
            if scan.is_some() {
                self.brain.same_scan(now);
                s.scan = scan;
            }
            if again {
                s.scans = scans;
            }
        }
        if sim.steps.is_multiple_of(THINK_EVERY) {
            let own = self.carry_on(sim, now);
            let cmd = match self.manual.or(own) {
                Some(twist) => Some(Command::Velocity(twist)),
                None => self.brain.think(now),
            };
            if let Some(cmd) = cmd {
                // Driven while it sits, such as by hand, it stands up first.
                let walks = matches!(&cmd, Command::Velocity(t) if *t != Twist::default());
                if walks && self.own.is_none() && sim.sitting_of(i) {
                    sim.set_sitting_of(i, false);
                }
                sim.command_to(i, &cmd)?;
            }
        }
        // A step of the arm alone that the brain gave up on ends the steps: an
        // arm that is blocked stays so until it is told something else.
        let arm_only = match self.goal {
            Some(Step::Grip(_) | Step::UseTool(_) | Step::Pose(_)) => true,
            Some(Step::Body(_)) => self.arm_too,
            Some(Step::Line(_)) => sim.bodies[i].robot.arm().is_some(),
            Some(Step::LineOf(..)) => true,
            _ => false,
        };
        if arm_only
            && self.brain.state() == State::Blocked
            && let Some(why) = self.brain.reason().map(reason)
        {
            self.fail(why);
        }
        Ok(sensors)
    }

    /// Picks the robot up and puts it down at `at`, facing `yaw`, if there is
    /// room for it there: see `Runner::put`.
    fn put(&mut self, sim: &mut Simulation, at: [f32; 2], yaw: f32, tell: bool) -> bool {
        let i = self.robot;
        if !sim.has_room_of(i, at, sim.bodies[i].radius + 0.05, false) {
            return false;
        }
        let pose = sim.pose_of(i);
        let from = pose.position.map(|v| v as f32);
        let turn = yaw - pose.yaw() as f32;
        sim.carry_of(i, [at[0] - from[0], at[1] - from[1]], turn);
        self.tell = tell;
        true
    }

    /// Puts the robot down where there is room for it.
    fn carry_away(&self, sim: &mut Simulation, carry: Carry) {
        let i = self.robot;
        let Carry {
            far,
            scene,
            mut random,
            ..
        } = carry;
        let at = sim.pose_of(i).position.map(|v| v as f32);
        let from = [at[0], at[1]];
        let size = sim.bodies[i].radius + 0.1;
        let free = |p| sim.has_room_of(i, p, size, false);
        let to = scene.nearby(from, size, far, free, &mut random);
        let turn = PI * (2.0 * random.uniform() - 1.0);
        sim.carry_of(i, [to[0] - from[0], to[1] - from[1]], turn);
    }
}

/// A simulation and a brain in one program, in lockstep: a pilot for each
/// robot. Its methods are for the first robot, whose pilot is `lead`.
pub struct Runner {
    pub sim: Simulation,
    /// Drives the first robot.
    pub lead: Pilot,
    /// Drive the robots added with `add_robot`, in their order.
    crew: Vec<Pilot>,
}

impl Runner {
    pub fn new(cfg: &RobotConfig, scene: &Scene) -> anyhow::Result<Self> {
        let mut brain = brain_for(cfg, scene)?;
        let mut sim = Simulation::new(cfg, scene)?;
        let truth = give_truth(&mut *brain, cfg, &mut sim)?;
        Ok(Self {
            sim,
            lead: Pilot::new(0, brain, truth, cfg),
            crew: Vec::new(),
        })
    }

    /// Adds a robot made from `cfg` to the simulation, at `start`: x and y in
    /// metres, and its heading in degrees, with a brain of its own that knows
    /// what is in the way in `scene`. Returns its number, for `pilot`.
    pub fn add_robot(
        &mut self,
        cfg: &RobotConfig,
        scene: &Scene,
        start: [f32; 3],
    ) -> anyhow::Result<usize> {
        // An arm's obstacles are from its base, which stands at its own start.
        let own = match cfg.kind {
            RobotKind::Arm(_) => Some(Scene {
                start,
                ..scene.clone()
            }),
            _ => None,
        };
        let mut brain = brain_for(cfg, own.as_ref().unwrap_or(scene))?;
        // Robots are not in the true map, so it is the same without it.
        let truth = give_truth(&mut *brain, cfg, &mut self.sim)?;
        let i = self.sim.add_robot(cfg, start)?;
        self.crew.push(Pilot::new(i, brain, truth, cfg));
        Ok(i)
    }

    /// The pilot of the `i`th robot: `lead` for 0. Panics without that robot.
    pub fn pilot(&self, i: usize) -> &Pilot {
        match i {
            0 => &self.lead,
            _ => &self.crew[i - 1],
        }
    }

    /// The same, to change.
    pub fn pilot_mut(&mut self, i: usize) -> &mut Pilot {
        match i {
            0 => &mut self.lead,
            _ => &mut self.crew[i - 1],
        }
    }

    /// Gives the robot a new brain made for `cfg`, such as after its
    /// `[navigation]` changed. The robot stays where it is, and the new brain
    /// starts without a map.
    pub fn renew_brain(&mut self, cfg: &RobotConfig, scene: &Scene) -> anyhow::Result<()> {
        let mut brain = brain_for(cfg, scene)?;
        let lead = &mut self.lead;
        lead.truth = give_truth(&mut *brain, cfg, &mut self.sim)?;
        lead.brain = brain;
        lead.goal = None;
        lead.camera = cfg.camera().0;
        Ok(())
    }

    /// Gives the robot's arm the pose `name`, at joint angles `angles`: see
    /// `Pilot::add_pose`.
    pub fn add_pose(&mut self, name: &str, angles: &[f64]) -> Result<(), String> {
        self.lead.add_pose(name, angles)
    }

    /// Drops the steps it has yet to do, and stops waiting or looking around.
    /// The brain goes on with its own goal.
    pub fn forget_steps(&mut self) {
        self.lead.forget_steps();
    }

    /// Whether it waits or looks around now, by itself rather than with the
    /// brain.
    pub fn busy(&self) -> bool {
        self.lead.busy()
    }

    /// Whether the step it took last from `goals` is done.
    pub fn done(&self) -> bool {
        self.lead.done()
    }

    /// The cameras of the `Step::Photo`s since this was last asked, for the
    /// app to take the pictures with.
    pub fn take_photos(&mut self) -> Vec<Cameras> {
        self.lead.take_photos()
    }

    /// Advances by one physics step, and returns what the first robot
    /// measured. Every robot's pilot drives it.
    pub fn step(&mut self) -> anyhow::Result<Option<Sensors>> {
        self.step_with(|_| {})
    }

    /// The same, and returns what each robot measured, the first one first.
    pub fn step_all(&mut self) -> anyhow::Result<Vec<Option<Sensors>>> {
        let mut all = Vec::with_capacity(1 + self.crew.len());
        let first = self.step_with(|seen| all.push(seen))?;
        all.insert(0, first);
        Ok(all)
    }

    /// Advances by one physics step. Gives `others` what each of the robots
    /// after the first measured, in their order, and returns the first's.
    fn step_with(
        &mut self,
        mut others: impl FnMut(Option<Sensors>),
    ) -> anyhow::Result<Option<Sensors>> {
        self.lead.before(&mut self.sim);
        for pilot in &mut self.crew {
            pilot.before(&mut self.sim);
        }
        self.sim.step_world();
        // A robot alone has no others to hear of.
        if !self.crew.is_empty() && self.sim.steps.is_multiple_of(OTHERS_EVERY) {
            self.tell_others();
        }
        let sensors = self.sim.measure(0);
        let sensors = self.lead.after(&mut self.sim, sensors)?;
        for pilot in &mut self.crew {
            let seen = self.sim.measure(pilot.robot);
            others(pilot.after(&mut self.sim, seen)?);
        }
        Ok(sensors)
    }

    /// Tells each brain where the other robots really are, and how much room
    /// they take, so that it plans around them. Robots on the ground keep
    /// clear of each other, and drones of other drones. A robot that moves
    /// takes more room, as it goes on until they are told again.
    fn tell_others(&mut self) {
        let sim = &self.sim;
        let ahead = OTHERS_EVERY as f64 / f64::from(STEPS_PER_SECOND);
        let robots: Vec<(bool, [f64; 3])> = (0..sim.robots())
            .map(|i| {
                let truth = sim.truth_of(i);
                let [x, y, _] = truth.pose.position;
                let [vx, vy, _] = truth.twist.linear;
                let room = f64::from(sim.bodies[i].radius) + ahead * vx.hypot(vy);
                let flies = matches!(sim.bodies[i].robot, Robot::Drone(_));
                (flies, [x, y, room])
            })
            .collect();
        for pilot in std::iter::once(&mut self.lead).chain(&mut self.crew) {
            let (flies, _) = robots[pilot.robot];
            let others: Vec<[f64; 3]> = (robots.iter().enumerate())
                .filter(|&(i, (f, _))| i != pilot.robot && *f == flies)
                .map(|(_, (_, at))| *at)
                .collect();
            pilot.brain.set_others(&others);
        }
    }

    /// Picks the robot up now and puts it down up to `far` metres away, where
    /// there is room for it in `scene`. Its odometry does not notice.
    pub fn carry_now(&mut self, scene: &Scene, far: f32) {
        self.carry_now_of(0, scene, far);
    }

    /// The same, for the `i`th robot.
    pub fn carry_now_of(&mut self, i: usize, scene: &Scene, far: f32) {
        let carry = Carry {
            at: self.sim.time(),
            far,
            scene: scene.clone(),
            random: Noise::new(self.sim.steps),
        };
        match i {
            0 => self.lead.carry_away(&mut self.sim, carry),
            _ => self.crew[i - 1].carry_away(&mut self.sim, carry),
        }
    }

    /// Picks the robot up and puts it down at `at`, facing `yaw`, if there is
    /// room for it there. Its odometry does not notice. With `tell`, the brain
    /// is told where it stands; without, it has to find itself. Returns
    /// whether there was room: other robots take room too.
    pub fn put(&mut self, at: [f32; 2], yaw: f32, tell: bool) -> bool {
        self.put_of(0, at, yaw, tell)
    }

    /// The same, for the `i`th robot.
    pub fn put_of(&mut self, i: usize, at: [f32; 2], yaw: f32, tell: bool) -> bool {
        match i {
            0 => self.lead.put(&mut self.sim, at, yaw, tell),
            _ => self.crew[i - 1].put(&mut self.sim, at, yaw, tell),
        }
    }

    /// Runs until the goal is reached or `timeout` simulated seconds have
    /// passed. Returns the brain's final state and whether anything was hit.
    pub fn run_to(&mut self, goal: robo_msgs::Pose, timeout: f64) -> anyhow::Result<(State, bool)> {
        // Let the robot settle and look around first.
        for _ in 0..STEPS_PER_SECOND / 2 {
            self.step()?;
        }
        self.lead.brain.set_goal(goal);
        let end = self.sim.time() + timeout;
        let mut hit = false;
        while self.sim.time() < end {
            self.step()?;
            hit |= self.sim.robot_touches_obstacle();
            if self.lead.brain.state() == State::Reached {
                break;
            }
        }
        Ok((self.lead.brain.state(), hit))
    }
}
