//! What is running: a simulation, or a real robot with its digital twin. Both
//! use the same brain.

use crate::graphs::History;
use crate::library::Angles;
use anyhow::Context;
use bevy::prelude::Resource;
use robo_brain::kinematics::Chain;
use robo_brain::{GridMap, State, View};
use robo_link::{
    Address, Cloud, Costmap, Driver, Frames, Offer, Picture, Practice, Report, SlamOrder, Terms,
    Traffic,
};
use robo_models::serve::Body;
use robo_msgs::limits::{self, Limits};
use robo_msgs::{
    Arm, Camera, Cameras, HAND_POSE, HOME_POSE, Imu, LaserScan, Lidar3d, Odometry, Pose,
    RobotConfig, RobotKind, Sensors, Step, ToolName, Twist, Words,
};
use robo_sim::scene::{MAIN, Place, SceneRobot, Zone};
use robo_sim::suite::{Goal, Suite};
use robo_sim::{
    Faults, Heat, LEFT_SCENE, Look, MOST_ROBOTS, Runner, STEPS_PER_SECOND, Scene, Simulation,
    ToolView,
};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// Why steps were put aside: "3 steps were …".
pub const REPLACED: &str = "put aside for the new goal";

/// Why a real robot has no robots of the scene beside it.
pub const ONLY_SIMULATED: &str = "Not with a real robot: connect another robot instead.";

/// Said of a real robot, one of several, that nothing was heard from for a
/// while: "helper lost its connection".
pub const LOST: &str = "lost its connection";

/// How long a real robot, one of several, may be silent before it counts as
/// lost, in seconds: as long as its driver waits before it ends its steps.
const LOST_AFTER: f64 = 2.0;

/// Why an arm that a robot carries does not move to a place yet.
const UNPLACED: &str = "The robot does not know where it stands yet, so its arm cannot reach for \
                        a place. Try again in a moment.";

/// Why the arm did not move, when its brain does not say more.
const REFUSED: &str = "The arm cannot take this pose.";

/// Why the arms of a real robot beside its first do not move.
pub const SIMULATED_ONLY: &str = "Simulated only: this robot's connection moves only its first \
                                  arm.";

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
        /// Each real robot, by its number: the first one first.
        links: Vec<Link>,
        /// The digital twins of all of them, in one simulation.
        twin: Box<Simulation>,
        start: Instant,
    },
}

/// A real robot of the session: the way to it, and what is known of it.
struct Link {
    driver: Driver,
    about: RealRobot,
    /// The robot is a virtual one, which ends with the session.
    practice: Option<Practice>,
    /// Its robot file, and where it answers.
    file: PathBuf,
    address: Address,
    /// Where it stands in the scene when it starts: x and y in metres, and
    /// its heading in degrees. None for the first one, which stands at the
    /// scene's start.
    spot: Option<[f32; 3]>,
    /// The cameras that its Photo steps asked for while another robot was
    /// chosen.
    photos: Vec<Cameras>,
    /// Nothing was heard from it for a while, which was said.
    lost: bool,
    /// The speed limits that its driver keeps to, slowed as the user chose
    /// when it was let drive. None before that.
    limits: Option<Limits>,
}

impl Link {
    fn new(driver: Driver, file: &Path, address: Address, spot: Option<[f32; 3]>) -> Self {
        Self {
            driver,
            about: RealRobot::default(),
            practice: None,
            file: file.to_owned(),
            address,
            spot,
            photos: Vec::new(),
            lost: false,
            limits: None,
        }
    }
}

/// How a real robot was connected, to connect it again.
pub struct Connected {
    /// Its robot file.
    pub file: PathBuf,
    pub address: Address,
    /// Where it stands in the scene when it starts: x and y in metres, and
    /// its heading in degrees. None for the first one.
    pub spot: Option<[f32; 3]>,
    /// It is a virtual one.
    pub practice: bool,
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
    /// What its satellite positioning, compass and barometer said last, and
    /// where its heads that the app turns are.
    pub readings: robo_link::Readings,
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
    /// The goals that the robots were given since recording started, each
    /// with the number of its robot, to make a program of.
    pub recording: Option<Vec<(usize, Goal)>>,
    /// Whether it is driven by hand.
    by_hand: bool,
    /// The speed that the chosen robot is driven at by hand now, if it is:
    /// each robot's own, as are the fields below up to `failures`.
    hand: Option<Twist>,
    /// How the app shows angles, as the settings say: the panel keeps it so.
    pub angles: Angles,
    /// An arm's joints that move, in the order of its model: their names,
    /// and whether they slide, in metres, instead of turning.
    moving: Vec<(String, bool)>,
    /// What a real robot's mission said, to speak it.
    said: Vec<Words>,
    /// The thing that a Find step of the simulated robot looks for now.
    finding: Option<Words>,
    /// The cameras that Photo steps of the chosen robot asked to take
    /// pictures with, until taken.
    photos: Vec<Cameras>,
    /// Counts up each time the robot is given something else to do, or is
    /// stopped: a route sees so that it was taken over.
    pub orders: u32,
    /// Counts up each time a step of the chosen robot fails: its own count,
    /// which goes with it when another robot is chosen, and counts on while
    /// another one is.
    pub failures: u32,
    /// The same for each robot, by its number, whichever is chosen, and why
    /// its last step that failed did.
    failed: Vec<(u32, String)>,
    /// The names of the robots, the first one first: "main", then those that
    /// the scene adds, or the real robots connected beside the first.
    pub names: Vec<String>,
    /// Which robot the panel, the drive pad and the windows act on: its
    /// fields above are its own.
    chosen: usize,
    /// What is known of each robot, by its number, while another one is
    /// chosen. Empty with only one robot.
    crew: Vec<Member>,
    /// The robot, by its number, and its `orders` just after Poses or Move
    /// the arm last moved its arm: whether nothing else was asked since.
    arm_order: Option<(usize, u32)>,
}

/// What the session knows of a robot while another one is chosen: the
/// session's own fields for it, which they trade on `Session::choose`.
struct Member {
    cfg: RobotConfig,
    arm: Option<ArmInfo>,
    moving: Vec<(String, bool)>,
    odom: Option<Odometry>,
    scan: Option<LaserScan>,
    imu: Option<Imu>,
    joints: Vec<(String, f64)>,
    goal: Option<Pose>,
    mission: Vec<Goal>,
    put_aside: Option<(Vec<Goal>, &'static str)>,
    view: View,
    history: History,
    seen: Sensors,
    by_hand: bool,
    hand: Option<Twist>,
    finding: Option<Words>,
    photos: Vec<Cameras>,
    orders: u32,
    failures: u32,
    /// Its laser scanner measured since its view was last updated.
    fresh: bool,
}

impl Member {
    fn new(cfg: RobotConfig) -> anyhow::Result<Self> {
        let (arm, moving) = arm_of(&cfg)?;
        Ok(Self {
            cfg,
            arm,
            moving,
            odom: None,
            scan: None,
            imu: None,
            joints: Vec::new(),
            goal: None,
            mission: Vec::new(),
            put_aside: None,
            view: View::default(),
            history: History::default(),
            seen: Sensors::default(),
            by_hand: false,
            hand: None,
            finding: None,
            photos: Vec::new(),
            orders: 0,
            failures: 0,
            fresh: false,
        })
    }
}

/// An arm robot's reach and tool, and the joints that move of its arm, or of
/// the arm that the robot carries: their names, and whether they slide.
type ArmOf = (Option<ArmInfo>, Vec<(String, bool)>);

/// The same for the robot made from `cfg`.
fn arm_of(cfg: &RobotConfig) -> anyhow::Result<ArmOf> {
    let mut moving = Vec::new();
    // An arm robot, or the arm that a wheeled or legged robot carries.
    let mut info = None;
    if let Some(a) = cfg.arm() {
        let chain = Chain::of(a)?;
        anyhow::ensure!(
            a.home.len() == chain.limits.len(),
            "'home' has {} values, but the arm has {} joints",
            a.home.len(),
            chain.limits.len()
        );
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
    Ok((arm, moving))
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
        // The suite's other robots, which the run already has.
        for other in &suite.others {
            let (cfg, _) = suite.other_robot(other, &scene)?;
            session.enlist(other.name.trim(), Member::new(cfg)?)?;
        }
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
            let text = match (run.put_of(self.chosen, to, at[2] as f32, tell), tell) {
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
        let driver = Driver::listen(&cfg, address, stands_at(&cfg, scene, at_start))?;
        let link = Link::new(driver, robot, address.clone(), None);
        Self::real(cfg, scene, link)
    }

    /// The same with a virtual robot.
    pub fn practise(robot: &Path, scene: &Scene) -> anyhow::Result<Self> {
        let cfg = RobotConfig::load(robot)?;
        let (practice, cfg, address) = Practice::start(&cfg, scene)?;
        let driver = Driver::listen(&cfg, &address, stands_at(&cfg, scene, true))?;
        let mut link = Link::new(driver, robot, address, None);
        link.practice = Some(practice);
        Self::real(cfg, scene, link)
    }

    fn real(cfg: RobotConfig, scene: &Scene, link: Link) -> anyhow::Result<Self> {
        let mode = Mode::Real {
            links: vec![link],
            twin: Box::new(Simulation::new(&cfg, scene)?),
            start: Instant::now(),
        };
        Self::new(cfg, scene, mode)
    }

    /// Connects to another real robot, made from the file `robot`, beside
    /// those connected already, and chooses it. Without `address`, it is a
    /// virtual one. It stands at `spot`, x and y in metres and its heading in
    /// degrees, if `at_start`; without a spot, where the scene's next robot
    /// starts, or else a metre to the left of the one before. Nothing moves
    /// before `drive`. Returns its name, such as "amr 2".
    pub fn connect_another(
        &mut self,
        robot: &Path,
        scene: &Scene,
        address: Option<&Address>,
        at_start: bool,
        spot: Option<[f32; 3]>,
    ) -> anyhow::Result<String> {
        anyhow::ensure!(self.is_real(), "connect to the first robot first");
        let k = self.names.len();
        anyhow::ensure!(
            k < MOST_ROBOTS,
            "up to {MOST_ROBOTS} robots can be connected"
        );
        let cfg = RobotConfig::load(robot)?;
        let spot = spot.unwrap_or_else(|| spot_for(scene, k));
        let (link, cfg) = match address {
            Some(address) => {
                cfg.navigation.check_real()?;
                anyhow::ensure!(
                    !self.connected_to(address),
                    "that robot is connected already"
                );
                let at = standing(&cfg, spot, at_start);
                let driver = Driver::listen(&cfg, address, at)?;
                (Link::new(driver, robot, address.clone(), Some(spot)), cfg)
            }
            None => {
                // A virtual robot in a scene of its own, where it stands.
                let there = Scene {
                    start: spot,
                    ..scene.clone()
                };
                let namespace = format!("practice{k}");
                let (practice, cfg, address) = Practice::start_as(&cfg, &there, &namespace)?;
                let driver = Driver::listen(&cfg, &address, standing(&cfg, spot, true))?;
                let mut link = Link::new(driver, robot, address, Some(spot));
                link.practice = Some(practice);
                (link, cfg)
            }
        };
        let member = Member::new(cfg)?;
        // The chosen robot's entry, which `enlist` needs, before anything
        // changes.
        if self.crew.is_empty() {
            self.crew.push(Member::new(self.cfg.clone())?);
        }
        let Mode::Real { twin, .. } = &mut self.mode else {
            anyhow::bail!("connect to the first robot first");
        };
        twin.add_robot(&member.cfg, spot)?;
        let taken = |name: &str| self.names.iter().any(|n| n.eq_ignore_ascii_case(name));
        let name = crate::crew::free_name(&crate::library::id(robot), taken);
        self.enlist(&name, member)?;
        if let Mode::Real { links, .. } = &mut self.mode {
            links.push(link);
        }
        // Its shapes are drawn too.
        self.generation += 1;
        self.choose(k);
        Ok(name)
    }

    /// Whether a real robot is connected at `address` already.
    fn connected_to(&self, address: &Address) -> bool {
        let Mode::Real { links, .. } = &self.mode else {
            return false;
        };
        links.iter().any(|link| same_robot(&link.address, address))
    }

    /// The chosen real robot. None in the simulation.
    fn link(&self) -> Option<&Link> {
        match &self.mode {
            Mode::Real { links, .. } => links.get(self.chosen),
            Mode::Simulated { .. } => None,
        }
    }

    /// The robot file of the `i`th real robot. None in the simulation.
    pub fn real_file_of(&self, i: usize) -> Option<&Path> {
        match &self.mode {
            Mode::Real { links, .. } => links.get(i).map(|link| link.file.as_path()),
            Mode::Simulated { .. } => None,
        }
    }

    /// The robot file of the `i`th robot: the real robot's, or in the
    /// simulation `first_file` for the first one, and for each other one the
    /// file in `robots` that `scene` names for it. None if it is not known.
    pub fn file_of(
        &self,
        i: usize,
        first_file: &Path,
        scene: &Scene,
        robots: &Path,
    ) -> Option<PathBuf> {
        if self.is_real() {
            return self.real_file_of(i).map(Path::to_path_buf);
        }
        if i == 0 {
            return Some(first_file.to_path_buf());
        }
        let name = self.names.get(i)?;
        let other = scene.robots.iter().find(|r| r.name.trim() == name)?;
        robot_file(robots, &other.file)
    }

    /// How each real robot was connected, the first one first. Empty in the
    /// simulation.
    pub fn connections(&self) -> Vec<Connected> {
        let Mode::Real { links, .. } = &self.mode else {
            return Vec::new();
        };
        let connected = links.iter().map(|link| Connected {
            file: link.file.clone(),
            address: link.address.clone(),
            spot: link.spot,
            practice: link.practice.is_some(),
        });
        connected.collect()
    }

    /// The `i`th real robot, for a program that drives it: its driver, and
    /// what is known of it. None in the simulation.
    pub fn body_of(&self, i: usize) -> Option<Body<'_>> {
        let Mode::Real { links, start, .. } = &self.mode else {
            return None;
        };
        let link = links.get(i)?;
        let (seen, view, goal) = match i == self.chosen {
            true => (&self.seen, &self.view, self.goal),
            false => {
                let member = self.crew.get(i)?;
                (&member.seen, &member.view, member.goal)
            }
        };
        let about = &link.about;
        let silent = about.silence.is_none_or(|s| s > LOST_AFTER);
        Some(Body {
            driver: &link.driver,
            seen,
            view,
            later: about.steps_left,
            now: goal.is_some() || about.doing,
            driving: about.driving,
            silence: about.silence,
            lost: link.lost || silent,
            speaker: about.speaker,
            time: start.elapsed().as_secs_f64(),
            picture: about.picture.as_ref(),
            depth: about.depth.as_ref(),
            thermal: about.thermal.as_ref(),
            pictures: &about.pictures,
            thermals: &about.thermals,
            microphone: about.microphone,
            sound: about.sound.as_ref(),
            readings: &about.readings,
            limits: link.limits,
        })
    }

    /// Whether nothing was heard from the `i`th real robot for a while, while
    /// there are several.
    pub fn lost_of(&self, i: usize) -> bool {
        match &self.mode {
            Mode::Real { links, .. } => links.get(i).is_some_and(|link| link.lost),
            Mode::Simulated { .. } => false,
        }
    }

    /// Lets the chosen real robot move, with this share of its speed limits.
    /// It keeps clear of what is in `scene`.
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
        if !self.is_real() {
            return Ok(());
        }
        let new_twin = self.twin_with(scene, &cfg)?;
        let chosen = self.chosen;
        let Mode::Real { links, twin, .. } = &mut self.mode else {
            return Ok(());
        };
        let Some(link) = links.get_mut(chosen) else {
            return Ok(());
        };
        **twin = new_twin;
        link.limits = limits::of(&cfg.kind);
        let at_start = at_start && !find;
        let stands = match link.spot {
            Some(spot) => standing(&cfg, spot, at_start),
            None => stands_at(&cfg, scene, at_start),
        };
        link.driver.drive(Terms {
            obstacles: scene.obstacles(&cfg)?,
            keep_out: scene.zones_kept_out(),
            steep: scene.steep_for(&cfg),
            stands_at: stands,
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

    /// The digital twins of the real robots in `scene`, anew, with `cfg` for
    /// the chosen one: each other one stands where it was connected until it
    /// is heard again.
    fn twin_with(&self, scene: &Scene, cfg: &RobotConfig) -> anyhow::Result<Simulation> {
        let first = match self.chosen {
            0 => cfg,
            _ => self.cfg_of(0),
        };
        let mut twin = Simulation::new(first, scene)?;
        if let Mode::Real { links, .. } = &self.mode {
            for (i, link) in links.iter().enumerate().skip(1) {
                let own = match i == self.chosen {
                    true => cfg,
                    false => self.cfg_of(i),
                };
                twin.add_robot(own, link.spot.unwrap_or(scene.start))?;
            }
        }
        Ok(twin)
    }

    fn new(cfg: RobotConfig, scene: &Scene, mode: Mode) -> anyhow::Result<Self> {
        let (arm, moving) = arm_of(&cfg)?;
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
            hand: None,
            angles: Angles::Degrees,
            moving,
            said: Vec::new(),
            finding: None,
            photos: Vec::new(),
            orders: 0,
            failures: 0,
            failed: vec![(0, String::new())],
            names: vec![MAIN.to_owned()],
            chosen: 0,
            crew: Vec::new(),
            arm_order: None,
        })
    }

    /// Adds a robot made from `cfg` to the simulation, called `name`, at
    /// `start`: x and y in metres, and its heading in degrees. Its brain
    /// knows what is in the way in `scene`. Not for a real robot.
    pub fn add_robot(
        &mut self,
        name: &str,
        cfg: RobotConfig,
        scene: &Scene,
        start: [f32; 3],
    ) -> anyhow::Result<()> {
        let member = Member::new(cfg)?;
        let Mode::Simulated { run, .. } = &mut self.mode else {
            anyhow::bail!(ONLY_SIMULATED);
        };
        run.add_robot(&member.cfg, scene, start)?;
        self.enlist(name, member)?;
        // Its shapes are drawn too.
        self.generation += 1;
        Ok(())
    }

    /// Keeps the fields of a robot that the runner has already been given,
    /// called `name`, as the next one.
    fn enlist(&mut self, name: &str, member: Member) -> anyhow::Result<()> {
        // The chosen robot's entry, left over while it is chosen.
        if self.crew.is_empty() {
            self.crew.push(Member::new(self.cfg.clone())?);
        }
        self.crew.push(member);
        self.names.push(name.to_owned());
        self.failed.push((0, String::new()));
        Ok(())
    }

    /// Adds the robots that `scene` has beside the first one, made from the
    /// robot files in `robots`, the data folder's.
    pub fn add_crew(&mut self, scene: &Scene, robots: &Path) -> anyhow::Result<()> {
        for other in &scene.robots {
            let cfg = crew_cfg(robots, other)?;
            let added = self.add_robot(other.name.trim(), cfg, scene, other.start);
            added.with_context(|| format!("the scene's robot '{}'", other.name))?;
        }
        Ok(())
    }

    /// A new simulation of the same robots in `scene`, each as it runs now,
    /// with `cfg` for the chosen one, such as with a sensor ticked off. A
    /// robot of the scene that does not run now comes from its file in
    /// `robots`.
    pub fn again_with(
        &self,
        scene: &Scene,
        robots: &Path,
        cfg: RobotConfig,
    ) -> anyhow::Result<Self> {
        let pick = |i: usize| match i == self.chosen {
            true => cfg.clone(),
            false => self.cfg_of(i).clone(),
        };
        let mut new = Self::simulate_as(pick(0), scene)?;
        for other in &scene.robots {
            let name = other.name.trim();
            let cfg = match self.index_of(name) {
                Some(i) => pick(i),
                None => crew_cfg(robots, other)?,
            };
            let added = new.add_robot(name, cfg, scene, other.start);
            added.with_context(|| format!("the scene's robot '{name}'"))?;
        }
        Ok(new)
    }

    /// Which robot is chosen: 0 for the first.
    pub fn chosen(&self) -> usize {
        self.chosen
    }

    /// The chosen robot's name: "main" for the first.
    pub fn chosen_name(&self) -> &str {
        self.names.get(self.chosen).map_or(MAIN, String::as_str)
    }

    /// Lets the panel, the drive pad and the windows act on the `i`th robot.
    /// The others go on with what they were told, and each keeps what is its
    /// own: its steps, its counts and the photos that it asked for.
    pub fn choose(&mut self, i: usize) {
        if i == self.chosen || i >= self.crew.len() {
            return;
        }
        // The one driven by hand stops, for safety: the drive pad leaves it.
        self.manual(None);
        self.swap_in(i);
        // As it measured while another one was chosen.
        self.odom.clone_from(&self.seen.odom);
        self.scan.clone_from(&self.seen.scan);
        self.imu.clone_from(&self.seen.imu);
        if let Some(j) = &self.seen.joints {
            let names = j.name.iter().cloned();
            self.joints = names.zip(j.position.iter().copied()).collect();
        }
        if let Mode::Simulated { run, .. } = &self.mode {
            let brain = &*run.pilot(i).brain;
            self.view.update(brain, None);
            self.view.update_map(brain);
        }
    }

    /// Does `f` with the `i`th robot's fields in the session's place, as if
    /// it were chosen, and then chooses the one that was again. Only its
    /// fields trade: nothing else changes.
    pub(crate) fn as_robot<T>(&mut self, i: usize, f: impl FnOnce(&mut Self) -> T) -> T {
        let was = self.chosen;
        if i == was || i >= self.crew.len() {
            return f(self);
        }
        self.swap_in(i);
        let out = f(self);
        self.swap_in(was);
        out
    }

    /// Puts the chosen robot's fields back in its crew entry, and the `i`th
    /// robot's in their place: then the `i`th one is chosen.
    fn swap_in(&mut self, i: usize) {
        let mut crew = std::mem::take(&mut self.crew);
        self.trade(&mut crew[self.chosen]);
        self.trade(&mut crew[i]);
        self.crew = crew;
        self.chosen = i;
    }

    /// The number of the robot called `name`, if there is one.
    pub fn index_of(&self, name: &str) -> Option<usize> {
        self.names.iter().position(|n| n == name)
    }

    /// `queued` for the `i`th robot.
    pub fn queued_of(&self, i: usize) -> usize {
        match &self.mode {
            Mode::Simulated { run, .. } if i != self.chosen => run.pilot(i).goals.len(),
            Mode::Real { links, .. } if i != self.chosen => {
                links.get(i).map_or(0, |link| link.about.steps_left)
            }
            _ => self.queued(),
        }
    }

    /// `busy` for the `i`th robot.
    pub fn busy_of(&self, i: usize) -> bool {
        match &self.mode {
            Mode::Simulated { run, .. } if i != self.chosen => run.pilot(i).busy(),
            Mode::Real { links, .. } if i != self.chosen => {
                links.get(i).is_some_and(|link| link.about.doing)
            }
            _ => self.busy(),
        }
    }

    /// What the `i`th robot's brain does now: moving, blocked, there…
    pub fn state_of(&self, i: usize) -> State {
        match &self.mode {
            Mode::Simulated { run, .. } if i != self.chosen => run.pilot(i).brain.state(),
            Mode::Real { .. } if i != self.chosen => {
                self.crew.get(i).map_or(State::Idle, |m| m.view.state)
            }
            _ => self.view.state,
        }
    }

    /// `orders` for the `i`th robot: it counts up each time that robot is
    /// given something else to do, or is stopped.
    pub fn orders_of(&self, i: usize) -> u32 {
        match self.crew.get(i) {
            Some(member) if i != self.chosen => member.orders,
            _ => self.orders,
        }
    }

    /// How many steps of the `i`th robot failed.
    pub fn failures_of(&self, i: usize) -> u32 {
        self.failed.get(i).map_or(0, |(count, _)| *count)
    }

    /// Why the last step of the `i`th robot that failed did: empty if none
    /// did.
    pub fn failure_of(&self, i: usize) -> &str {
        self.failed.get(i).map_or("", |(_, why)| why.as_str())
    }

    /// Trades the chosen robot's fields with `member`'s.
    fn trade(&mut self, member: &mut Member) {
        use std::mem::swap;
        swap(&mut self.cfg, &mut member.cfg);
        swap(&mut self.arm, &mut member.arm);
        swap(&mut self.moving, &mut member.moving);
        swap(&mut self.odom, &mut member.odom);
        swap(&mut self.scan, &mut member.scan);
        swap(&mut self.imu, &mut member.imu);
        swap(&mut self.joints, &mut member.joints);
        swap(&mut self.goal, &mut member.goal);
        swap(&mut self.mission, &mut member.mission);
        swap(&mut self.put_aside, &mut member.put_aside);
        swap(&mut self.view, &mut member.view);
        swap(&mut self.history, &mut member.history);
        swap(&mut self.seen, &mut member.seen);
        swap(&mut self.by_hand, &mut member.by_hand);
        swap(&mut self.hand, &mut member.hand);
        swap(&mut self.finding, &mut member.finding);
        swap(&mut self.photos, &mut member.photos);
        swap(&mut self.orders, &mut member.orders);
        swap(&mut self.failures, &mut member.failures);
    }

    /// The robot file of the `i`th robot, as it runs.
    pub fn cfg_of(&self, i: usize) -> &RobotConfig {
        match i == self.chosen {
            true => &self.cfg,
            false => &self.crew[i].cfg,
        }
    }

    /// Where the `i`th robot is going and the way there, from its brain, and
    /// where it really is: for those not chosen, whose own fields are kept
    /// apart. None for the chosen robot.
    pub fn other(&self, i: usize) -> Option<(&View, Pose)> {
        let member = self.crew.get(i).filter(|_| i != self.chosen)?;
        Some((&member.view, self.sim().pose_of(i)))
    }

    /// Where the chosen robot really is.
    pub fn true_pose(&self) -> Pose {
        self.sim().pose_of(self.chosen)
    }

    /// What `camera`, on the chosen robot, sees now.
    pub fn look(&self, camera: &Camera) -> Look {
        self.sim().look_of(self.chosen, camera)
    }

    /// What `camera`, on the `i`th robot, sees now.
    pub fn look_of(&self, i: usize, camera: &Camera) -> Look {
        self.sim().look_of(i, camera)
    }

    /// What a 3D lidar on the chosen robot measures now.
    pub fn sweep(&self, lidar: &Lidar3d) -> Vec<[f32; 3]> {
        self.sim().sweep_of(self.chosen, lidar)
    }

    /// Where the `i`th robot really is, chosen or not.
    pub fn true_pose_of(&self, i: usize) -> Pose {
        self.sim().pose_of(i)
    }

    /// What a thermal camera on the `i`th robot, chosen or not, feels now.
    pub fn feel_of(&self, i: usize, camera: &Camera) -> Heat {
        self.sim().feel_of(i, camera)
    }

    /// `sweep` for the `i`th robot, chosen or not.
    pub fn sweep_of(&self, i: usize, lidar: &Lidar3d) -> Vec<[f32; 3]> {
        self.sim().sweep_of(i, lidar)
    }

    /// What the `i`th robot's sensors measured last, chosen or not.
    pub fn seen_of(&self, i: usize) -> &Sensors {
        match self.crew.get(i) {
            Some(member) if i != self.chosen => &member.seen,
            _ => &self.seen,
        }
    }

    /// `pose` for the `i`th robot, chosen or not.
    pub fn pose_of(&self, i: usize) -> Option<Pose> {
        match self.crew.get(i) {
            Some(member) if i != self.chosen => {
                let measured = member.seen.odom.as_ref().map(|o| o.pose);
                member.view.pose.or(measured)
            }
            _ => self.pose(),
        }
    }

    /// The tool on the chosen robot's arm, if it has one.
    pub fn tool(&self) -> Option<ToolView> {
        self.sim().tool_of(self.chosen)
    }

    /// Takes over from `old` in the window.
    pub fn replace(&mut self, mut new: Session) {
        let same = new.names == self.names;
        // Other robots: the first one's steps go to the new first one.
        if !same {
            self.choose(0);
        }
        new.generation = self.generation + 1;
        new.pace = self.pace;
        new.angles = self.angles;
        new.recording = self.recording.take();
        // The same robots: the one that was chosen stays so, and the others
        // keep their steps.
        if same {
            new.choose(self.chosen);
            let chosen = self.chosen;
            for (i, (old, now)) in self.crew.iter_mut().zip(&mut new.crew).enumerate() {
                let alike = now.arm.is_some() == old.arm.is_some();
                if i != chosen && alike && now.mission.is_empty() {
                    now.mission = std::mem::take(&mut old.mission);
                    now.put_aside = old.put_aside.take();
                }
            }
        }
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
        self.link().map(|link| &link.about)
    }

    /// What is known of the `i`th real robot. None in the simulation.
    pub fn real_robot_of(&self, i: usize) -> Option<&RealRobot> {
        match &self.mode {
            Mode::Real { links, .. } => links.get(i).map(|link| &link.about),
            Mode::Simulated { .. } => None,
        }
    }

    /// Whether the chosen robot is a virtual one, to practise with.
    pub fn is_practice(&self) -> bool {
        self.link().is_some_and(|link| link.practice.is_some())
    }

    /// The same for the `i`th robot, chosen or not.
    pub fn is_practice_of(&self, i: usize) -> bool {
        match &self.mode {
            Mode::Real { links, .. } => links.get(i).is_some_and(|l| l.practice.is_some()),
            Mode::Simulated { .. } => false,
        }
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
        if let Some(Link { driver, .. }) = self.link() {
            driver.land();
        }
    }

    /// Tells the real robot's own navigation that it stands at x, y and
    /// heading.
    pub fn set_pose(&mut self, at: [f64; 3]) {
        if let Some(Link { driver, .. }) = self.link() {
            driver.set_pose(at);
            self.notice = Some("The robot was told where it stands.".into());
        }
    }

    /// Says `text` on the real robot's speaker.
    pub fn say(&self, text: String) {
        if let Some(Link { driver, .. }) = self.link() {
            driver.say(text);
        }
    }

    /// The words that the mission said since this was last asked, to speak
    /// them.
    pub fn take_said(&mut self) -> Vec<Words> {
        if let Mode::Simulated { run, .. } = &mut self.mode {
            for i in 0..run.sim.robots() {
                self.said.append(&mut run.pilot_mut(i).said);
            }
        }
        std::mem::take(&mut self.said)
    }

    /// The cameras that Photo steps asked to take pictures with since this
    /// was last asked: the app takes the pictures.
    pub fn take_photos(&mut self) -> Vec<Cameras> {
        match &mut self.mode {
            Mode::Simulated { run, .. } => {
                let pilot = run.pilot_mut(self.chosen);
                self.photos.append(&mut pilot.take_photos());
            }
            // Those that it asked for while another robot was chosen.
            Mode::Real { links, .. } => {
                if let Some(link) = links.get_mut(self.chosen) {
                    self.photos.append(&mut link.photos);
                }
            }
        }
        std::mem::take(&mut self.photos)
    }

    /// The same for the `i`th robot, chosen or not.
    pub fn take_photos_of(&mut self, i: usize) -> Vec<Cameras> {
        if i == self.chosen {
            return self.take_photos();
        }
        // Those that it asked for while it was chosen, if not taken then.
        let mut photos = match self.crew.get_mut(i) {
            Some(member) => std::mem::take(&mut member.photos),
            None => Vec::new(),
        };
        match &mut self.mode {
            Mode::Simulated { run, .. } => photos.append(&mut run.pilot_mut(i).take_photos()),
            Mode::Real { links, .. } => {
                if let Some(link) = links.get_mut(i) {
                    photos.append(&mut link.photos);
                }
            }
        }
        photos
    }

    /// What the real robot's microphone heard since this was last asked.
    pub fn take_sound(&mut self) -> Option<robo_link::Audio> {
        match &mut self.mode {
            Mode::Real { links, .. } => links.get_mut(self.chosen)?.about.sound.take(),
            Mode::Simulated { .. } => None,
        }
    }

    /// Tells the real robot's SLAM something, such as to save its map.
    pub fn slam(&mut self, order: SlamOrder) {
        if let Some(Link { driver, .. }) = self.link() {
            driver.slam(order);
            self.notice = Some("Sent to the robot. Its answer comes in a moment.".into());
        }
    }

    /// Where `frame` is on the real robot, from its tf: the position and the
    /// rotation (x, y, z, w) from its body.
    pub fn frame(&self, frame: &str) -> Option<([f64; 3], [f64; 4])> {
        self.frame_of(self.chosen, frame)
    }

    /// `frame` for the `i`th real robot, chosen or not.
    pub fn frame_of(&self, i: usize, frame: &str) -> Option<([f64; 3], [f64; 4])> {
        let frames = self.real_robot_of(i)?.frames.as_ref()?;
        let odom = self.seen_of(i).odom.as_ref();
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
        self.for_program_of(self.chosen)
    }

    /// The same, with what the `i`th robot's sensors measured last.
    pub fn for_program_of(&mut self, i: usize) -> Option<(&mut Runner, &mut Sensors)> {
        let seen = match i == self.chosen {
            true => &mut self.seen,
            false => &mut self.crew.get_mut(i)?.seen,
        };
        match &mut self.mode {
            Mode::Simulated { run, .. } => Some((run, seen)),
            Mode::Real { .. } => None,
        }
    }

    /// Whether the robot is an arm, which stands where it is bolted.
    pub fn is_arm(&self) -> bool {
        self.arm.is_some()
    }

    /// `pose`, a goal in the scene, as the chosen robot takes it: from the
    /// base of an arm in the simulation, which stands at its start, and as
    /// it is for other robots and real arms.
    pub fn arm_goal(&self, pose: Pose) -> Pose {
        match self.is_arm() && !self.is_real() {
            true => from_base(self.true_pose(), pose),
            false => pose,
        }
    }

    /// `pose`, a goal of the chosen robot, in the scene: `arm_goal` the
    /// other way.
    pub fn in_scene(&self, pose: Pose) -> Pose {
        match self.is_arm() && !self.is_real() {
            true => on_base(self.true_pose(), pose),
            false => pose,
        }
    }

    /// `run_steps` for the `i`th robot, chosen or not, with steps whose tool
    /// goals are in the scene, as a route has them.
    pub fn run_scene_steps_of(&mut self, i: usize, steps: Vec<Step>) -> bool {
        self.as_robot(i, |s| {
            let steps = steps.into_iter().map(|step| match step {
                Step::Line(pose) => Step::Line(s.arm_goal(pose)),
                other => other,
            });
            let steps = steps.collect();
            s.run_steps(steps)
        })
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
            Mode::Simulated { run, .. } => run.pilot_mut(self.chosen).add_pose(name, q),
            Mode::Real { links, .. } => {
                links[self.chosen].driver.add_pose(name, q);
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

    /// Gives the robot's arm number `arm` the pose `name`, at joint angles
    /// `q`, as `add_pose` gives the first one its poses: the brain knows
    /// those of the others as "<arm>/<name>", such as "left/up".
    pub fn add_pose_of(&mut self, arm: usize, name: &str, q: &[f64]) -> Result<(), String> {
        if arm == 0 {
            return self.add_pose(name, q);
        }
        let Some(called) = self.cfg.more_arms().get(arm - 1).map(|a| a.name.clone()) else {
            return Err("The robot has no such arm.".into());
        };
        let full = format!("{called}/{name}");
        let added = match &mut self.mode {
            Mode::Simulated { run, .. } => run.pilot_mut(self.chosen).add_pose(&full, q),
            Mode::Real { links, .. } => {
                links[self.chosen].driver.add_pose(&full, q);
                Ok(())
            }
        };
        if added.is_ok()
            && let Some(more) = self.cfg.more_arms_mut()
            && let Some(other) = more.get_mut(arm - 1)
        {
            other.poses.insert(name.to_owned(), q.to_vec());
        }
        added
    }

    /// Where a link of the robot's arm is in the world now, z up: its
    /// position and rotation (x, y, z, w). "tool" is the tool point. None
    /// when the arm has no such link.
    pub fn link_place(&self, link: &str) -> Option<([f32; 3], [f32; 4])> {
        self.sim().link_place_of(self.chosen, link)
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
                self.arm_order = Some((self.chosen, self.orders));
            }
            return;
        };
        let Some(robot) = self.pose() else {
            self.notice = Some(UNPLACED.into());
            return;
        };
        let line = on_robot(robot, arm, Pose::at(at)).position;
        if later {
            self.then(Goal::Line { line, arm: None });
        } else {
            self.go_to(Goal::Line { line, arm: None });
            self.arm_order = Some((self.chosen, self.orders));
        }
    }

    /// Moves the tool of the robot's arm number `arm`, one of those beside
    /// its first, to `at`, pointing down, along a straight line, as
    /// `move_tool` moves the first one's tool, while the robot stands
    /// still: `at` is from that arm's base. Only in the simulation: false
    /// when it was not taken, such as on a real robot, whose other arms go
    /// joint by joint.
    pub fn move_tool_of(&mut self, arm: usize, at: [f64; 3]) -> bool {
        if arm == 0 || self.is_real() || !self.can_move() {
            return false;
        }
        let Some(cfg) = self.cfg.more_arms().get(arm - 1) else {
            return false;
        };
        let Some(robot) = self.pose() else {
            self.notice = Some(UNPLACED.into());
            return true;
        };
        let goal = self.tool_pose(on_robot(robot, cfg, Pose::at(at)).position);
        self.start_over(Vec::new());
        self.orders = self.orders.wrapping_add(1);
        if let Mode::Simulated { run, .. } = &mut self.mode {
            let pilot = run.pilot_mut(self.chosen);
            pilot.manual = None;
            pilot.forget_steps();
            pilot.brain.set_line_of(arm, goal);
        }
        self.goal = Some(goal);
        self.arm_order = Some((self.chosen, self.orders));
        true
    }

    /// As `move_tool_of`, as the next step: the tool of the robot's arm
    /// number `arm`, one of those beside its first, goes to `at` along a
    /// straight line after what the robot does now. Only in the simulation:
    /// false when it was not taken, such as on a real robot.
    pub fn line_of_later(&mut self, arm: usize, at: [f64; 3]) -> bool {
        if arm == 0 || self.is_real() {
            return false;
        }
        let Some(cfg) = self.cfg.more_arms().get(arm - 1) else {
            return false;
        };
        let Ok(name) = Words::new(cfg.called()) else {
            return false;
        };
        let Some(robot) = self.pose() else {
            self.notice = Some(UNPLACED.into());
            return true;
        };
        let line = on_robot(robot, cfg, Pose::at(at)).position;
        self.then(Goal::Line {
            line,
            arm: Some(name),
        });
        true
    }

    /// Moves the arm, the robot's own or the one that it carries, to joint
    /// angles `q`, joint by joint, around what it knows of, as a pose with a
    /// name does: also back over the robot, where a straight line of the
    /// tool could not go. `tool` is where that puts the tool, from the arm's
    /// base, to show and to record. A robot that carries the arm stands
    /// still meanwhile.
    pub fn move_arm_to(&mut self, q: &[f64], tool: Pose) {
        if !self.can_move() {
            return;
        }
        let added = match &mut self.mode {
            Mode::Simulated { run, .. } => run.pilot_mut(self.chosen).add_pose(HAND_POSE, q),
            Mode::Real { links, .. } => {
                links[self.chosen].driver.add_pose(HAND_POSE, q);
                Ok(())
            }
        };
        match added {
            Ok(()) => self.arm_to(HAND_POSE, tool),
            Err(why) => self.notice = Some(why),
        }
    }

    /// Moves the arm to the pose that it starts in, joint by joint, as
    /// `move_arm_to` does. `tool`: where that puts the tool.
    pub fn arm_home(&mut self, tool: Pose) {
        if self.can_move() {
            self.arm_to(HOME_POSE, tool);
        }
    }

    /// Sends the arm to its pose called `name`, which puts the tool at
    /// `tool`, from the arm's base.
    fn arm_to(&mut self, name: &str, tool: Pose) {
        let Ok(words) = Words::new(name) else {
            return;
        };
        // Where the tool goes: in the world, for an arm that a robot carries.
        let carried = self.cfg.carried_arm();
        let goal = match (carried, self.pose()) {
            (Some(arm), Some(robot)) => Some(on_robot(robot, arm, tool)),
            (Some(_), None) => None,
            (None, _) => Some(tool),
        };
        let carried = carried.is_some();
        // Home is the same on every run; other angles go where the tool went.
        let record = match goal {
            _ if name == HOME_POSE => Some(Goal::Pose { pose: words }),
            Some(g) if carried => Some(Goal::Line {
                line: g.position,
                arm: None,
            }),
            Some(g) => Some(Goal::At(g.position)),
            None => None,
        };
        if let Some(record) = record {
            self.record(record);
        }
        self.start_over(Vec::new());
        self.goal = goal.or(self.goal);
        self.send(vec![Step::Pose(words)]);
        self.arm_order = Some((self.chosen, self.orders));
    }

    /// What the robot's arms are called, the first one first: by its
    /// `name`, or "arm", then those of its `more_arms`.
    pub fn arm_names(&self) -> Vec<&str> {
        self.cfg.arm_names()
    }

    /// Whether the robot's arm number `arm` moves only in the simulation:
    /// those beside the first one of a real robot whose connection cannot
    /// move them. Nothing moves them there.
    pub fn simulated_only(&self, arm: usize) -> bool {
        arm > 0 && self.is_real() && !robo_link::moves_other_arms(&self.cfg)
    }

    /// The name of the robot's arm number `arm`, one of those beside its
    /// first, if it has that many; on a real robot, says that it moves only
    /// in the simulation, and gives none.
    fn other_arm(&mut self, arm: usize) -> Option<String> {
        let name = self.cfg.more_arms().get(arm.checked_sub(1)?)?.name.clone();
        if self.simulated_only(arm) {
            self.notice = Some(SIMULATED_ONLY.into());
            return None;
        }
        Some(name)
    }

    /// Moves the robot's arm number `arm`, 0 for the first, to joint angles
    /// `q`, as `move_arm_to` moves the first. `tool` is where that puts the
    /// tool, from the arm's base. On a real robot, the others move when its
    /// connection can move them.
    pub fn move_arm_of(&mut self, arm: usize, q: &[f64], tool: Pose) {
        if arm == 0 {
            return self.move_arm_to(q, tool);
        }
        if !self.can_move() {
            return;
        }
        let Some(name) = self.other_arm(arm) else {
            return;
        };
        let pose = format!("{name}/{HAND_POSE}");
        let added = match &mut self.mode {
            Mode::Simulated { run, .. } => run.pilot_mut(self.chosen).add_pose(&pose, q),
            Mode::Real { links, .. } => {
                links[self.chosen].driver.add_pose(&pose, q);
                Ok(())
            }
        };
        match added {
            Ok(()) => self.other_arm_to(&pose, false),
            Err(why) => self.notice = Some(why),
        }
    }

    /// Moves the robot's arm number `arm` to the pose that it starts in, as
    /// `arm_home` moves the first. `tool`: where that puts the tool.
    pub fn arm_home_of(&mut self, arm: usize, tool: Pose) {
        if arm == 0 {
            return self.arm_home(tool);
        }
        if self.can_move()
            && let Some(name) = self.other_arm(arm)
        {
            self.other_arm_to(&format!("{name}/{HOME_POSE}"), true);
        }
    }

    /// Sends one of the arms beside the first to its pose called `pose`,
    /// "<arm>/<pose>", joint by joint, while the robot stands still. With
    /// `record`, a recording keeps it: home is the same on every run.
    fn other_arm_to(&mut self, pose: &str, record: bool) {
        let Ok(words) = Words::new(pose) else {
            return;
        };
        if record {
            self.record(Goal::Pose { pose: words });
        }
        self.start_over(Vec::new());
        self.send(vec![Step::Pose(words)]);
        self.arm_order = Some((self.chosen, self.orders));
    }

    /// The tool on the robot's arm number `arm` in the simulation, as `tool`
    /// gives the first one's.
    pub fn arm_tool(&self, arm: usize) -> Option<ToolView> {
        self.sim().arm_tool_of(self.chosen, arm)
    }

    /// Turns the tool of the robot's arm number `arm`, one of those beside
    /// its first, on or off at once: on a real robot when its connection
    /// can, and its digital twin with it. The first one's goes as a step:
    /// see `then`.
    pub fn other_arm_tool_on(&mut self, arm: usize, on: bool) {
        if arm == 0 || !self.can_move() {
            return;
        }
        let Some(name) = self.other_arm(arm) else {
            return;
        };
        let done = match &mut self.mode {
            Mode::Simulated { run, .. } => run.sim.arm_tool_on_of(self.chosen, arm, on),
            Mode::Real { links, twin, .. } => {
                let real = &links[self.chosen].driver;
                real.other_arm_tool(&name, robo_msgs::Command::Gripper(on));
                twin.arm_tool_on_of(self.chosen, arm, on)
            }
        };
        if let Err(e) = done {
            self.notice = Some(format!("{e:#}"));
        }
    }

    /// Fits the robot's arm number `arm`, one of those beside its first,
    /// with its tool called `tool`, at once: on a real robot, where somebody
    /// fitted it by hand, too.
    pub fn other_arm_use_tool(&mut self, arm: usize, tool: ToolName) {
        if arm == 0 || !self.can_move() {
            return;
        }
        let Some(name) = self.other_arm(arm) else {
            return;
        };
        let done = match &mut self.mode {
            Mode::Simulated { run, .. } => run.sim.arm_use_tool_of(self.chosen, arm, tool),
            Mode::Real { links, twin, .. } => {
                let real = &links[self.chosen].driver;
                real.other_arm_tool(&name, robo_msgs::Command::UseTool(tool));
                twin.arm_use_tool_of(self.chosen, arm, tool)
            }
        };
        if let Err(e) = done {
            self.notice = Some(format!("{e:#}"));
        }
    }

    /// Turns the chosen real robot's pan-tilt head called `name` to `pan`
    /// and `tilt`, in degrees: a real move, which only a head whose table in
    /// the robot file has `command = true` makes, while the app drives the
    /// robot. STOP stops it.
    pub fn turn_real_head(&mut self, name: &str, pan: f64, tilt: f64) {
        if !self.can_move() {
            return;
        }
        if let Some(Link { driver, .. }) = self.link() {
            driver.turn_head(name, pan, tilt);
        }
    }

    /// Why the arm did not take the move that Poses or Move the arm gave it
    /// last, while the robot was told nothing else since: such as a pose
    /// that something is in the way of. None while it moves, or got there.
    pub fn arm_refused(&self) -> Option<&str> {
        let asked = self.arm_order == Some((self.chosen, self.orders));
        if !asked || self.view.state != State::Blocked {
            return None;
        }
        Some(self.view.reason.as_deref().unwrap_or(REFUSED))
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
            Goal::Line { line, arm: None } => Step::Line(self.tool_pose(*line)),
            Goal::Line {
                line,
                arm: Some(arm),
            } => Step::LineOf(*arm, self.tool_pose(*line)),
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

    /// Gives the robot these steps, instead of what it does now.
    fn send(&mut self, steps: Vec<Step>) {
        self.orders = self.orders.wrapping_add(1);
        self.hand = None;
        match &mut self.mode {
            Mode::Simulated { run, .. } => {
                let pilot = run.pilot_mut(self.chosen);
                pilot.manual = None;
                pilot.forget_steps();
                // It takes the first one as soon as it has seen something.
                pilot.goals = steps.into();
            }
            Mode::Real { links, .. } => links[self.chosen].driver.go(steps),
        }
    }

    /// Remembers a goal, while recording.
    pub fn record(&mut self, goal: Goal) {
        if let Some(goals) = &mut self.recording {
            goals.push((self.chosen, goal));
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
        let busy = match &self.mode {
            Mode::Simulated { run, .. } => run.pilot(self.chosen).busy(),
            Mode::Real { .. } => false,
        };
        if self.goal.is_none() && !busy {
            return self.send_steps(vec![goal]);
        }
        let now = self.goal.map(Step::Go);
        self.orders = self.orders.wrapping_add(1);
        match &mut self.mode {
            Mode::Simulated { run, .. } => {
                let pilot = run.pilot_mut(self.chosen);
                pilot.goal = pilot.goal.or(now);
                pilot.goals.push_back(goal);
            }
            Mode::Real { links, .. } => links[self.chosen].driver.go_later(goal),
        }
    }

    /// The goals after the current one.
    pub fn later(&self) -> impl Iterator<Item = Pose> + '_ {
        let none: &[Pose] = &[];
        let (queued, real) = match &self.mode {
            Mode::Simulated { run, .. } => (Some(&run.pilot(self.chosen).goals), none),
            Mode::Real { links, .. } => (None, links[self.chosen].about.later.as_slice()),
        };
        let queued = queued.into_iter().flatten();
        let queued = queued.filter_map(|g| g.pose().copied());
        queued.chain(real.iter().copied())
    }

    /// How many steps wait after the one that it does now.
    pub fn queued(&self) -> usize {
        match &self.mode {
            Mode::Simulated { run, .. } => run.pilot(self.chosen).goals.len(),
            Mode::Real { links, .. } => links[self.chosen].about.steps_left,
        }
    }

    /// Whether it does a step now that goes nowhere, such as waiting, sitting
    /// down or looking around.
    pub fn busy(&self) -> bool {
        match &self.mode {
            Mode::Simulated { run, .. } => run.pilot(self.chosen).busy(),
            Mode::Real { links, .. } => links[self.chosen].about.doing,
        }
    }

    /// Forgets the walls that the simulated robot drew, so that it maps the
    /// place anew from where it stands. It still knows where it is. A real
    /// robot's map is kept on its own thread, and stays.
    pub fn clear_map(&mut self) {
        let Mode::Simulated { run, .. } = &mut self.mode else {
            return;
        };
        let brain = &mut run.pilot_mut(self.chosen).brain;
        let Some(pose) = brain.pose() else {
            return;
        };
        let [x, y, _] = pose.position;
        brain.set_map(GridMap::around([x, y]));
        self.view.update_map(&**brain);
        self.notice = Some("The map was cleared. It grows again from what the laser sees.".into());
    }

    /// The speed that the chosen robot is driven at by hand now, with the
    /// drive pad, the keys or a button, if it is: what `manual` was told
    /// last. None once it was let go, stopped or given steps.
    pub fn by_hand(&self) -> Option<Twist> {
        self.hand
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
        self.hand = twist;
        if twist.is_some() {
            self.orders = self.orders.wrapping_add(1);
        }
        match &mut self.mode {
            Mode::Simulated { run, .. } => {
                let pilot = run.pilot_mut(self.chosen);
                if twist.is_some() {
                    self.goal = None;
                    pilot.forget_steps();
                    pilot.brain.cancel();
                }
                pilot.manual = twist;
            }
            Mode::Real { links, .. } => {
                if let Some(twist) = twist {
                    self.goal = None;
                    links[self.chosen].driver.manual(twist);
                }
            }
        }
    }

    /// Saves the map that the robot drew, as `file` (YAML) and an image.
    /// The map that the simulated robot drew. None for real robots, which
    /// draw on their own thread.
    pub fn drawn_map(&self) -> Option<GridMap> {
        match &self.mode {
            Mode::Simulated { run, .. } => run.pilot(self.chosen).brain.map().cloned(),
            Mode::Real { .. } => None,
        }
    }

    pub fn save_map(&mut self, file: PathBuf) {
        match &self.mode {
            Mode::Simulated { run, .. } => {
                let saved = match run.pilot(self.chosen).brain.map() {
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
            Mode::Real { links, .. } => links[self.chosen].driver.save_map(file),
        }
    }

    pub fn stop(&mut self) {
        self.orders = self.orders.wrapping_add(1);
        self.goal = None;
        self.hand = None;
        self.finding = None;
        match &mut self.mode {
            Mode::Simulated { run, .. } => {
                let pilot = run.pilot_mut(self.chosen);
                pilot.forget_steps();
                pilot.manual = None;
                pilot.brain.cancel();
            }
            Mode::Real { links, .. } => links[self.chosen].driver.stop(),
        }
    }

    /// Whether Space and the STOP buttons stop every robot: when several
    /// real robots are connected.
    pub fn stops_all(&self) -> bool {
        matches!(&self.mode, Mode::Real { links, .. } if links.len() > 1)
    }

    /// What Space and the STOP buttons do: they stop the chosen robot, or
    /// every robot when several real ones are connected.
    pub fn stop_now(&mut self) {
        if self.stops_all() {
            self.stop_all();
        } else {
            self.stop();
        }
    }

    /// Stops every robot, as `stop` does the chosen one.
    pub fn stop_all(&mut self) {
        self.stop();
        // A route of another robot sees that it was stopped too.
        for member in &mut self.crew {
            member.orders = member.orders.wrapping_add(1);
            member.hand = None;
        }
        match &mut self.mode {
            Mode::Simulated { run, .. } => {
                for i in (0..run.sim.robots()).filter(|&i| i != self.chosen) {
                    let pilot = run.pilot_mut(i);
                    pilot.forget_steps();
                    pilot.manual = None;
                    pilot.brain.cancel();
                }
            }
            Mode::Real { links, .. } => {
                for (i, link) in links.iter().enumerate() {
                    if i != self.chosen {
                        link.driver.stop();
                    }
                }
            }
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
                let manual = run.pilot(self.chosen).manual.is_some();
                !self.paused && (self.view.state == State::Moving || manual)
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
                let (a, b) = (pose.position, self.true_pose().position);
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
            Mode::Simulated { run, .. } => at_rest(run, &self.view, self.chosen),
            Mode::Real { .. } => false,
        }
    }

    fn run_for(&mut self, dt: f64, may_rest: bool) {
        // Whether the simulation took a step: without one, its brains have
        // nothing new to show.
        let mut took_step = false;
        let result = match &mut self.mode {
            Mode::Simulated { .. } if self.paused => return,
            Mode::Simulated { run, due } if may_rest && at_rest(run, &self.view, self.chosen) => {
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
                    took_step = true;
                    let stepped = if self.crew.is_empty() {
                        run.step().map(|s| seen.update(s.unwrap_or_default()))
                    } else {
                        let (crew, chosen) = (&mut self.crew, self.chosen);
                        run.step_all().map(|all| hear(all, &mut seen, crew, chosen))
                    };
                    if let Err(e) = stepped {
                        result = Err(e);
                        break;
                    }
                }
                result.map(|()| seen)
            }
            Mode::Real { links, twin, .. } => {
                let chosen = self.chosen;
                let mut sensors = Sensors::default();
                // The others first, so that what the chosen one says is
                // shown last.
                let order = (0..links.len()).filter(|&i| i != chosen).chain([chosen]);
                for i in order {
                    let link = &mut links[i];
                    let mut report = link.driver.poll();
                    twin.mirror_of(i, &report.sensors);
                    keep(&mut link.about, &mut report);
                    self.said.append(&mut report.said);
                    // A step that goes somewhere is the new goal; another,
                    // such as gripping, keeps it.
                    let step = report.goal.as_ref();
                    let goal = |was: Option<Pose>| step.and_then(|s| s.pose().copied().or(was));
                    // The chosen robot's fields are the session's, each
                    // other one's are its own.
                    let mine = i == chosen;
                    if mine {
                        self.goal = goal(self.goal);
                        self.view = report.view;
                        self.photos.append(&mut report.photos);
                        sensors = report.sensors;
                    } else {
                        link.photos.append(&mut report.photos);
                        if let Some(member) = self.crew.get_mut(i) {
                            member.goal = goal(member.goal);
                            member.view = report.view;
                            member.seen.update(report.sensors);
                        }
                    }
                    let name = self.names.get(i).map_or(MAIN, String::as_str);
                    // What the chosen robot says needs no name.
                    let named = |text: String| match mine {
                        true => text,
                        false => format!("{name}: {text}"),
                    };
                    if let Some(file) = report.saved {
                        let text = format!("The map was saved as {}", file.display());
                        self.notice = Some(named(text));
                    }
                    if let Some(e) = report.error {
                        self.error = Some(named(e));
                    }
                    // The driver ends the steps when one fails, and says why
                    // once. Every robot's failure counts in `failed`, which a
                    // route of its own watches, and in its own `failures`.
                    // Only the chosen one's pops up: another one's is a
                    // notice.
                    if let Some(why) = report.failed {
                        let text = named(crate::programs::stopped(&why));
                        if mine {
                            self.failures = self.failures.wrapping_add(1);
                            self.error = Some(text);
                        } else {
                            self.notice = Some(text);
                            if let Some(member) = self.crew.get_mut(i) {
                                member.failures = member.failures.wrapping_add(1);
                            }
                        }
                        count(&mut self.failed, i, why);
                    }
                    if let Some(notice) = report.notice {
                        self.notice = Some(named(notice));
                    }
                }
                twin.animate(dt as f32);
                // With several, one that falls silent is said by its name,
                // and the others go on.
                if links.len() > 1 {
                    for (i, link) in links.iter_mut().enumerate() {
                        let lost = link.about.silence.is_some_and(|s| s > LOST_AFTER);
                        if lost == link.lost {
                            continue;
                        }
                        link.lost = lost;
                        let name = self.names.get(i).map_or(MAIN, String::as_str);
                        if lost {
                            let text = format!("{name} {LOST}. The other robots go on.");
                            self.error = Some(text);
                        } else {
                            self.notice = Some(format!("{name} is heard again."));
                        }
                    }
                }
                Ok(sensors)
            }
        };
        match result {
            Ok(seen) => {
                if took_step && let Mode::Simulated { run, .. } = &self.mode {
                    let brain = &*run.pilot(self.chosen).brain;
                    self.view.update(brain, None);
                    if seen.scan.is_some() {
                        self.view.update_map(brain);
                    }
                    for (i, member) in self.crew.iter_mut().enumerate() {
                        if std::mem::take(&mut member.fresh) {
                            member.view.update(&*run.pilot(i).brain, None);
                        }
                    }
                }
                // Only what is kept here twice is copied, not all of it.
                if seen.odom.is_some() {
                    self.odom.clone_from(&seen.odom);
                }
                if seen.scan.is_some() {
                    self.scan.clone_from(&seen.scan);
                }
                if seen.imu.is_some() {
                    self.imu.clone_from(&seen.imu);
                }
                if let Some(j) = &seen.joints {
                    let names = j.name.iter().cloned();
                    self.joints = names.zip(j.position.iter().copied()).collect();
                }
                self.seen.update(seen);
            }
            Err(e) => {
                self.error = Some(format!("{e:#}"));
                self.paused = true;
            }
        }
        self.measure();
        if let Mode::Simulated { run, .. } = &mut self.mode {
            // Each robot that left the scene: the chosen one needs no name.
            for i in 0..run.sim.robots() {
                if !run.sim.take_rescued_of(i) {
                    continue;
                }
                self.notice = Some(match i == self.chosen {
                    true => LEFT_SCENE.to_owned(),
                    false => {
                        let name = self.names.get(i).map_or(MAIN, String::as_str);
                        format!("{name}: {LEFT_SCENE}")
                    }
                });
            }
            // The others' failed steps: a route of theirs hears of them.
            for i in (0..run.sim.robots()).filter(|&i| i != self.chosen) {
                if let Some(why) = run.pilot_mut(i).failed.take() {
                    let text = crate::programs::stopped(&why);
                    let name = self.names.get(i).map_or(MAIN, String::as_str);
                    self.notice = Some(format!("{name}: {text}"));
                    count(&mut self.failed, i, why);
                    if let Some(member) = self.crew.get_mut(i) {
                        member.failures = member.failures.wrapping_add(1);
                    }
                }
            }
            let lead = run.pilot_mut(self.chosen);
            // A running program hears why through the count and the error.
            if let Some(why) = lead.failed.take() {
                self.failures = self.failures.wrapping_add(1);
                self.error = Some(crate::programs::stopped(&why));
                count(&mut self.failed, self.chosen, why);
            }
            // What a Find step looks for, also once it is the last step and
            // no longer the runner's goal, until it has looked.
            self.finding = match &lead.goal {
                Some(Step::Find(words)) => Some(*words),
                Some(_) => None,
                None if lead.busy() => self.finding,
                None => None,
            };
            let reached = lead.brain.state() == State::Reached;
            let more = !lead.goals.is_empty();
            if let Some(p) = lead.goal.as_ref().and_then(Step::pose) {
                self.goal = Some(*p);
            }
            if !more {
                // The last one is like a goal that was clicked.
                lead.goal = None;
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
/// `pose`, in the world, from an arm's base at `base`, which stands level on
/// the floor: as `on_robot`, the other way.
fn from_base(base: Pose, pose: Pose) -> Pose {
    let heading = base.yaw();
    let [x, y, z] = pose.position;
    let [bx, by, _] = base.position;
    let (s, c) = heading.sin_cos();
    let (dx, dy) = (x - bx, y - by);
    let position = [c * dx + s * dy, c * dy - s * dx, z];
    let orientation = if pose.has_orientation() {
        about_z(-heading, pose.orientation)
    } else {
        pose.orientation
    };
    Pose {
        position,
        orientation,
    }
}

/// `pose`, from an arm's base at `base`, in the world: `from_base` the
/// other way.
fn on_base(base: Pose, pose: Pose) -> Pose {
    let heading = base.yaw();
    let [x, y, z] = pose.position;
    let [bx, by, _] = base.position;
    let (s, c) = heading.sin_cos();
    let position = [bx + c * x - s * y, by + s * x + c * y, z];
    let orientation = if pose.has_orientation() {
        about_z(heading, pose.orientation)
    } else {
        pose.orientation
    };
    Pose {
        position,
        orientation,
    }
}

fn about_z(angle: f64, [x, y, z, w]: [f64; 4]) -> [f64; 4] {
    let (s, c) = (angle / 2.0).sin_cos();
    [c * x - s * y, c * y + s * x, c * z + s * w, c * w - s * z]
}

/// The file of the robot called `name` in the `robots` folder: `<name>.toml`,
/// or `<name>/robot.toml` for a robot with a 3D model.
pub fn robot_file(robots: &Path, name: &str) -> Option<PathBuf> {
    let name = name.trim();
    let files = [
        robots.join(format!("{name}.toml")),
        robots.join(name).join("robot.toml"),
    ];
    files.into_iter().find(|f| f.is_file())
}

/// The robot file of `other`, one of the scene's robots beside the first,
/// from the `robots` folder.
fn crew_cfg(robots: &Path, other: &SceneRobot) -> anyhow::Result<RobotConfig> {
    let file = robot_file(robots, &other.file).with_context(|| {
        format!(
            "the scene's robot '{}' is '{}', which is not in {}",
            other.name,
            other.file,
            robots.display()
        )
    })?;
    RobotConfig::load(file)
}

/// Where the robot stands in the scene when it starts, with its heading in
/// radians. Arms are bolted to it.
fn stands_at(cfg: &RobotConfig, scene: &Scene, at_start: bool) -> Option<[f64; 3]> {
    let moves = !matches!(cfg.kind, RobotKind::Arm(_));
    let start = scene.start_radians().map(f64::from);
    (moves && at_start).then_some(start)
}

/// The same for a robot that stands at `spot`, x and y in metres and its
/// heading in degrees.
fn standing(cfg: &RobotConfig, spot: [f32; 3], at_start: bool) -> Option<[f64; 3]> {
    let moves = !matches!(cfg.kind, RobotKind::Arm(_));
    let [x, y, heading] = spot;
    let at = [x, y, heading.to_radians()].map(f64::from);
    (moves && at_start).then_some(at)
}

/// Where the `k`th robot, one of several real ones, stands in `scene`: where
/// the scene's robot of that number starts, or else `k` metres to the left of
/// the scene's start. X and y in metres, and the heading in degrees.
fn spot_for(scene: &Scene, k: usize) -> [f32; 3] {
    if let Some(other) = k.checked_sub(1).and_then(|j| scene.robots.get(j)) {
        return other.start;
    }
    let [x, y, heading] = scene.start;
    let (s, c) = heading.to_radians().sin_cos();
    let d = k as f32;
    [x - s * d, y + c * d, heading]
}

/// Keeps what `report` tells about a real robot in `about`, the sound that it
/// heard added to what was not taken yet, and leaves the rest in `report`.
fn keep(about: &mut RealRobot, report: &mut Report) {
    use std::mem::take;
    let mut sound = about.sound.take();
    if let Some(more) = report.sound.take() {
        robo_link::Audio::gather(&mut sound, more);
    }
    let later = report.later.iter().filter_map(|g| g.pose().copied());
    *about = RealRobot {
        driving: report.driving,
        rates: report.rates,
        silence: report.silence,
        offers: take(&mut report.offers),
        traffic: take(&mut report.traffic),
        status: report.status.take(),
        can_land: report.can_land,
        robot_map: report.robot_map,
        picture: report.picture.take(),
        depth: report.depth.take(),
        thermal: report.thermal.take(),
        cloud: report.cloud.take(),
        pictures: take(&mut report.pictures),
        thermals: take(&mut report.thermals),
        clouds: take(&mut report.clouds),
        frames: report.frames.take(),
        costmaps: take(&mut report.costmaps),
        plan: take(&mut report.plan),
        later: later.collect(),
        sound,
        microphone: report.microphone,
        speaker: report.speaker,
        steps_left: report.later.len(),
        doing: (report.goal.as_ref()).is_some_and(|s| s.pose().is_none()),
        readings: take(&mut report.readings),
    };
}

/// Nothing moves, and nothing will until it is told to: no robot has a goal
/// or keys held, and every body stands still. `view` is of the `chosen`
/// robot.
fn at_rest(run: &Runner, view: &View, chosen: usize) -> bool {
    let done = matches!(view.state, State::Idle | State::Reached);
    let others = (0..run.sim.robots())
        .filter(|&i| i != chosen)
        .all(|i| matches!(run.pilot(i).brain.state(), State::Idle | State::Reached));
    let told = (0..run.sim.robots()).any(|i| {
        let pilot = run.pilot(i);
        !pilot.goals.is_empty() || pilot.manual.is_some() || pilot.busy()
    });
    // A 3D model on its way to a body pose, as the Poses window holds it,
    // moves only while the simulation steps.
    let posed = run.sim.bodies_arrived();
    done && others && !told && run.sim.time() > 1.0 && run.sim.at_rest() && posed
}

/// Counts a failed step of the `i`th robot in `failed`, and keeps `why`.
fn count(failed: &mut [(u32, String)], i: usize, why: String) {
    if let Some((count, last)) = failed.get_mut(i) {
        *count = count.wrapping_add(1);
        *last = why;
    }
}

/// Gives what each robot measured, the first one first, to the session's
/// `seen` for the chosen one, and to the others' `crew` entries.
fn hear(all: Vec<Option<Sensors>>, seen: &mut Sensors, crew: &mut [Member], chosen: usize) {
    for (i, (member, new)) in crew.iter_mut().zip(all).enumerate() {
        let Some(new) = new else {
            continue;
        };
        if i == chosen {
            seen.update(new);
        } else {
            member.fresh |= new.scan.is_some();
            member.seen.update(new);
        }
    }
}

/// Whether two addresses reach the same robot: the same place, and the same
/// namespace, with or without slashes and spaces around them, as "robot1"
/// and "/robot1" are the same.
fn same_robot(a: &Address, b: &Address) -> bool {
    let place = |a: &Address| a.connect.as_deref().unwrap_or_default().trim().to_owned();
    let space = |a: &Address| a.namespace.trim().trim_matches('/').trim().to_owned();
    place(a) == place(b) && space(a) == space(b)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn namespaces_are_the_same_with_or_without_slashes() {
        let at = |connect: &str, namespace: &str| Address {
            connect: Some(connect.to_owned()),
            namespace: namespace.to_owned(),
            ..Address::default()
        };
        let first = at("tcp/10.0.0.2:7447", "robot1");
        assert!(same_robot(&first, &at("tcp/10.0.0.2:7447", "/robot1")));
        assert!(same_robot(&first, &at(" tcp/10.0.0.2:7447 ", " /robot1/ ")));
        assert!(!same_robot(&first, &at("tcp/10.0.0.2:7447", "robot2")));
        assert!(!same_robot(&first, &at("tcp/10.0.0.3:7447", "robot1")));
        // Looked for on the network, both.
        let found = Address {
            namespace: "/".to_owned(),
            ..Address::default()
        };
        assert!(same_robot(&found, &at("", "")));
    }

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

    /// A point of the scene, for an arm whose base stands away from the
    /// scene's centre and turned, is from that base.
    #[test]
    fn scene_goals_of_an_arm_are_from_its_base() {
        // Facing along y, at (1, 2).
        let base = Pose::facing([1.0, 2.0, 0.0], std::f64::consts::FRAC_PI_2);
        let mut goal = Pose::at([1.0, 2.5, 0.3]);
        goal.orientation = DOWN;
        let seen = from_base(base, goal);
        let [x, y, z] = seen.position;
        let near = |a: f64, b: f64| (a - b).abs() < 1e-9;
        assert!(near(x, 0.5) && near(y, 0.0) && near(z, 0.3), "{x} {y} {z}");
        // It still points down.
        let [qx, qy, qz, qw] = seen.orientation;
        assert!(qz.abs() < 1e-9 && qw.abs() < 1e-9);
        assert!((qx * qx + qy * qy - 1.0).abs() < 1e-9);
        // And back.
        let back = on_base(base, seen).position;
        assert!((0..3).all(|k| near(back[k], goal.position[k])), "{back:?}");
        // At the scene's centre, facing along x, nothing changes.
        let still = from_base(Pose::at([0.0; 3]), goal);
        assert_eq!(still.position, goal.position);
    }

    /// The same, with a second AMR beside it, called "helper".
    fn two() -> Session {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let scene = Scene::load(root.join("scenes/empty.toml")).unwrap();
        let mut session = Session::simulate(&root.join("robots/amr.toml"), &scene).unwrap();
        let cfg = RobotConfig::load(root.join("robots/amr.toml")).unwrap();
        let added = session.add_robot("helper", cfg, &scene, [0.0, 2.0, 0.0]);
        added.unwrap();
        session
    }

    /// How many steps the `i`th robot has yet to take.
    fn steps_of(session: &Session, i: usize) -> usize {
        match &session.mode {
            Mode::Simulated { run, .. } => run.pilot(i).goals.len(),
            Mode::Real { .. } => 0,
        }
    }

    #[test]
    fn the_chosen_robot_is_told_and_stopped() {
        let mut session = two();
        assert_eq!(session.names, ["main", "helper"]);
        session.go_to(A);
        session.choose(1);
        assert_eq!(session.chosen(), 1);
        // The helper's steps are its own.
        assert!(session.mission.is_empty());
        session.go_to(B);
        assert_eq!(points(&session.mission), points(&[B]));
        assert_eq!((steps_of(&session, 0), steps_of(&session, 1)), (1, 1));
        session.stop();
        assert_eq!(steps_of(&session, 1), 0, "stopped");
        assert_eq!(steps_of(&session, 0), 1, "the first goes on");
        // Back to the first, with its own steps.
        session.choose(0);
        assert_eq!(points(&session.mission), points(&[A]));
        let orders = session.orders_of(1);
        session.stop_all();
        assert_eq!(steps_of(&session, 0), 0);
        assert_ne!(session.orders_of(1), orders, "its route ends too");
    }

    #[test]
    fn a_robot_driven_by_hand_stops_when_another_is_chosen() {
        let mut session = two();
        session.manual(Some(Twist::default()));
        session.choose(1);
        let Mode::Simulated { run, .. } = &session.mode else {
            panic!("simulated");
        };
        assert!(run.pilot(0).manual.is_none());
    }

    #[test]
    fn the_goals_of_each_robot_are_recorded_as_its_own() {
        let mut session = two();
        session.recording = Some(Vec::new());
        session.go_to(A);
        session.choose(1);
        session.go_to(B);
        let goals = session.recording.take().unwrap_or_default();
        let robots: Vec<_> = goals.iter().map(|(i, _)| *i).collect();
        assert_eq!(robots, [0, 1]);
    }

    #[test]
    fn a_suite_run_with_other_robots_is_replayed() -> anyhow::Result<()> {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let amr = root.join("robots/amr.toml");
        let empty = root.join("scenes/empty.toml");
        let text = format!(
            "name = \"two\"\nrobot = {amr:?}\nscene = {empty:?}\ngoals = [[1.0, 0.0, 0.0]]\n\n\
             [[other]]\nname = \"helper\"\nfile = {amr:?}\nstart = [0.0, 2.0, 0.0]\n\
             goals = [[1.0, 2.0, 0.0]]\n"
        );
        let suite: Suite = toml::from_str(&text)?;
        let mut session = Session::replay(&suite, 1)?;
        assert_eq!(session.names, ["main", "helper"]);
        // A step of the other robot fails: it is counted as its own.
        let Mode::Simulated { run, .. } = &mut session.mode else {
            panic!("simulated");
        };
        run.pilot_mut(1).failed = Some("found no 'piano'".into());
        session.advance_anyway(0.001);
        assert_eq!((session.failures_of(0), session.failures_of(1)), (0, 1));
        assert_eq!(session.failure_of(1), "found no 'piano'");
        // Each robot's own count goes with it when it is chosen.
        assert_eq!(session.failures, 0);
        session.choose(1);
        assert_eq!(session.failures, 1);
        let told = session.notice.unwrap_or_default();
        assert!(told.starts_with("helper: "), "{told}");
        Ok(())
    }

    /// Polls the real robots, as each frame does, until `done`.
    fn poll_until(session: &mut Session, mut done: impl FnMut(&Session) -> bool) {
        let start = Instant::now();
        while !done(&*session) {
            assert!(start.elapsed() < Duration::from_secs(90), "too slow");
            std::thread::sleep(Duration::from_millis(20));
            session.advance(0.02);
        }
    }

    /// Whether the twin of the `i`th robot stands within `d` of `to`.
    fn near(session: &Session, i: usize, to: [f64; 2], d: f64) -> bool {
        let [x, y, _] = session.sim().pose_of(i).position;
        (x - to[0]).hypot(y - to[1]) < d
    }

    #[test]
    fn two_virtual_robots_are_driven_apart() -> anyhow::Result<()> {
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let scene = Scene::load(root.join("scenes/empty.toml"))?;
        let amr = root.join("robots/amr.toml");
        let mut session = Session::practise(&amr, &scene)?;
        let name = session.connect_another(&amr, &scene, None, true, None)?;
        assert_eq!(session.names, ["main", "amr"]);
        assert_eq!((name.as_str(), session.chosen()), ("amr", 1));
        assert_eq!(session.sim().robots(), 2);
        // Each is let move, as the Drive page does for the chosen one.
        session.drive(&scene, 0.5, true, None, false)?;
        session.choose(0);
        session.drive(&scene, 0.5, true, None, false)?;
        let driving = |s: &Session, i: usize| match &s.mode {
            Mode::Real { links, .. } => links[i].about.driving,
            Mode::Simulated { .. } => false,
        };
        // The second stands a metre to the left of the start.
        poll_until(&mut session, |s| {
            let both = driving(s, 0) && driving(s, 1);
            both && near(s, 0, [0.0, 0.0], 0.1) && near(s, 1, [0.0, 1.0], 0.1)
        });

        // A goal for the second moves only the second.
        session.choose(1);
        session.go([1.0, 1.0, 0.0]);
        poll_until(&mut session, |s| {
            assert!(near(s, 0, [0.0, 0.0], 0.1), "the first moved");
            near(s, 1, [1.0, 1.0], 0.3) && s.goal.is_none()
        });

        // The second falls silent: it is said, and the first goes on.
        if let Mode::Real { links, .. } = &mut session.mode {
            links[1].practice = None;
        }
        poll_until(&mut session, |s| s.lost_of(1));
        // A program's requests no longer go to it.
        assert!(session.body_of(1).is_some_and(|b| b.lost));
        let told = session.error.clone().unwrap_or_default();
        assert!(told.starts_with("amr lost its connection"), "{told}");
        session.choose(0);
        session.go([1.0, -1.0, 0.0]);
        poll_until(&mut session, |s| near(s, 0, [1.0, -1.0], 0.3));
        assert!(!session.lost_of(0));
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
