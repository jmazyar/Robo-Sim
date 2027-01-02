//! Drives a real robot on a thread of its own, so that nothing else the
//! program does, such as drawing, can delay a command.

use crate::slam::{self, Call, SlamOrder};
use crate::{
    Address, Answer, Audio, Cloud, Frames, Navigation, Offer, Picture, Readings, RobotLink,
    Sinking, Traffic, connect,
};
use nalgebra::{Isometry2, Point2, UnitQuaternion, Vector2};
use robo_brain::{Brain, GridMap, NO_ARM, State, View, make_brain};
use robo_msgs::{
    Cameras, Command, Connection, Driving, Header, JointState, Mapping, Motion, Obstacle,
    OccupancyGrid, Pose, PoseStamped, PoseWithCovarianceStamped, Position, RobotConfig, RobotKind,
    Sensors, Slam, Step, Twist, Words, limits,
};
use std::collections::{BTreeMap, VecDeque};
use std::path::PathBuf;
use std::sync::mpsc::{Receiver, Sender, TryRecvError, channel};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// The robot stops when the program above did not call `poll` for this long:
/// then nobody can press STOP any more.
const UNATTENDED: f64 = 2.0;
/// Said then. The app or a program without a window can be the one asking.
const UNASKED: &str = "No request came for 2 s: the app or the program did not respond, so the \
                       robot was stopped.";
/// After this long without any measurement, the robot must not go on by itself
/// when the connection is back: nobody expects it to move then.
const UNHEARD: f64 = 2.0;
/// Said then.
const UNHEARD_WHY: &str = "Nothing was heard from the robot, so its mission was ended.";
/// Said when an order to move comes then: the robot is not given it, as it
/// might not hear a stop after it either.
const UNHEARD_ORDER: &str = "Nothing is heard from the robot, so it was not given the order. \
                             Check its connection.";
const NO_ANSWER: &str = "no answer came. Check that the chosen SLAM package runs on the robot";
/// How long the robot's SLAM has to answer, such as after saving its map.
const SLAM_ANSWER: Duration = Duration::from_secs(30);
const NO_SPEAKER: &str = "This robot has no speaker: its topic is speech in [topics].";
/// A direct command counts for this long. Hold the button to keep moving.
const MANUAL: f64 = 0.3;
/// How close, in metres, something may come ahead of the robot's front, or
/// behind its back, before it no longer drives that way, whoever drives it.
/// It slows down over as far again before that.
const CLEAR_AHEAD: f64 = 0.35;
/// Said then.
const BLOCKED: &str = "Something is close ahead, so the robot does not drive forward: turn or \
                       back away.";
const BLOCKED_BEHIND: &str = "Something is close behind, so the robot does not back up: turn or \
                              drive forward.";
/// How fast a real robot may speed up, at most, in m/s² and rad/s², each
/// way on its own. Its robot file's `max_accel` counts instead of the first
/// if it is lower. Slowing down and stopping are never held back.
const MAX_ACCEL: f64 = 1.0;
const MAX_TURN_ACCEL: f64 = 2.0;
/// After this long without a velocity sent, in seconds, the robot is taken
/// to stand still: it speeds up from there.
const RAMP_GAP: f64 = 0.5;
/// How often the brain thinks, in seconds: one step of speeding up after
/// such a gap.
const THINK_EVERY: f64 = 0.05;
/// How often Nav2 is told its speed limit again while it drives, in
/// seconds: so that it hears it also when it starts after the app.
const LIMIT_EVERY: f64 = 1.0;
/// The brain's map, which is large, is shown again at most this often.
const MAP_EVERY: f64 = 0.5;
/// How long a walking robot takes to sit down or to stand up, in seconds,
/// when its connection does not tell. It does not walk meanwhile.
const POSTURE_TIME: f64 = 3.0;
/// How long a walking robot whose connection tells its posture may take to
/// sit down or to stand up, in seconds.
const POSTURE_TIMEOUT: f64 = 10.0;
/// Said when a walking robot cannot be told to sit or stand.
const NO_SITTING: &str = "This robot cannot be told to sit or stand through its connection, so \
                          that step was skipped.";
/// Said when a real robot comes to a body pose, which it does not take.
const NO_BODY: &str = "A body pose is shown only in the simulation: Robo-Sim does not move a \
                       real robot's joints.";
/// Said for a straight line of the tool of an arm beside the first.
const NO_LINE_OF: &str = "On a real robot, the arms beside the first go joint by joint: a \
                          straight line of their tool is only in the simulation.";
/// Said when a light, a head or another arm's tool is to be commanded while
/// the robot only listens.
const LISTENS: &str = "The robot only listens for now: choose Let it drive first.";
/// Said when MoveIt is to move one of the arms beside the first.
const MOVEIT_FIRST: &str = "MoveIt moves only the robot's first arm: this app moves the others \
                            itself.";

/// Turns and shifts positions from the robot's own origin, which is often where
/// it was switched on, to the one of the scene.
#[derive(Clone, Copy, Debug)]
pub struct Frame(Isometry2<f64>);

impl Frame {
    pub fn same() -> Self {
        Self(Isometry2::identity())
    }

    /// For a robot that reports `pose` while it stands at x, y and heading.
    pub fn standing_at([x, y, yaw]: [f64; 3], pose: &Pose) -> Self {
        Self(Isometry2::new(Vector2::new(x, y), yaw) * flat(pose).inverse())
    }

    pub fn place(&self, pose: &Pose) -> Pose {
        let at = self.0 * flat(pose);
        let mut out = Pose::at([at.translation.x, at.translation.y, pose.position[2]]);
        if pose.has_orientation() {
            let [x, y, z, w] = pose.orientation;
            let q = UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(w, x, y, z));
            let q = UnitQuaternion::from_euler_angles(0.0, 0.0, self.0.rotation.angle()) * q;
            out.orientation = [q.i, q.j, q.k, q.w];
        }
        out
    }

    /// Where a place in the scene, x, y and heading, is in the robot's own
    /// frame.
    pub fn back(&self, [x, y, yaw]: [f64; 3]) -> Pose {
        let at = self.0.inverse() * Isometry2::new(Vector2::new(x, y), yaw);
        let position = [at.translation.x, at.translation.y, 0.0];
        Pose::facing(position, at.rotation.angle())
    }
}

/// More cells of a costmap are not shown.
const MOST_CELLS: usize = 40_000;

/// The cells of a costmap that cost something, in the scene.
#[derive(Clone, Debug, Default)]
pub struct Costmap {
    /// The middle of each cell, and its cost, from 1 to 100.
    pub cells: Vec<([f64; 2], i8)>,
    /// The size of a cell, in metres.
    pub size: f64,
}

impl Costmap {
    /// `frame` moves the grid into the scene.
    pub fn from_grid(grid: &OccupancyGrid, frame: Frame) -> Self {
        let info = &grid.info;
        let size = f64::from(info.resolution);
        let width = info.width as usize;
        let corner = frame.0 * flat(&info.origin);
        let costly = grid.data.iter().filter(|c| **c > 0).count();
        let every = costly.div_ceil(MOST_CELLS).max(1);
        let mut cells = Vec::new();
        let mut counted = 0_usize;
        let all = (width * info.height as usize).min(grid.data.len());
        for (i, &cost) in grid.data[..all].iter().enumerate() {
            if cost <= 0 {
                continue;
            }
            counted += 1;
            if !counted.is_multiple_of(every) {
                continue;
            }
            let (col, row) = ((i % width) as f64, (i / width) as f64);
            let at = corner * Point2::new((col + 0.5) * size, (row + 0.5) * size);
            cells.push(([at.x, at.y], cost));
        }
        Self { cells, size }
    }
}

fn flat(pose: &Pose) -> Isometry2<f64> {
    let [x, y, _] = pose.position;
    Isometry2::new(Vector2::new(x, y), pose.yaw())
}

/// What the program above needs to know.
#[derive(Clone, Default)]
pub struct Report {
    /// What arrived since the last report.
    pub sensors: Sensors,
    /// Messages per second: position, laser, joints, and IMU.
    pub rates: [f64; 4],
    /// Seconds since anything was heard. None if never.
    pub silence: Option<f64>,
    /// False while it only listens.
    pub driving: bool,
    pub view: View,
    pub goal: Option<Step>,
    pub later: Vec<Step>,
    /// Where the map was saved, once after it was.
    pub saved: Option<PathBuf>,
    /// About the robot's own map: None if it sent none, true if the brain
    /// uses it, false if it waits to hear where the robot is on it.
    pub robot_map: Option<bool>,
    /// The camera's newest picture, or why it cannot be shown.
    pub picture: Option<Result<Arc<Picture>, String>>,
    /// The same for the depth camera.
    pub depth: Option<Result<Arc<Picture>, String>>,
    /// The same for the thermal camera.
    pub thermal: Option<Result<Arc<Picture>, String>>,
    /// The newest points in 3D, or why they cannot be shown.
    pub cloud: Option<Result<Arc<Cloud>, String>>,
    /// The same of the other connected cameras, thermal cameras and 3D
    /// lidars, after the first of their kind, by name.
    pub pictures: BTreeMap<String, Result<Arc<Picture>, String>>,
    pub thermals: BTreeMap<String, Result<Arc<Picture>, String>>,
    pub clouds: BTreeMap<String, Result<Arc<Cloud>, String>>,
    /// Where the robot's parts are, if it sends ROS's tf.
    pub frames: Option<Arc<Frames>>,
    /// Nav2's global and local costmaps, in the scene.
    pub costmaps: [Option<Arc<Costmap>>; 2],
    /// The path that the robot's own navigation plans, in the scene.
    pub plan: Vec<[f64; 3]>,
    pub status: Option<String>,
    pub can_land: bool,
    pub error: Option<String>,
    /// Why a step failed, such as a goal, sitting or standing, a pose, a
    /// tool or a search: the steps after it were dropped then. Reported once
    /// per failure. A step skipped with only a `notice` did not fail.
    pub failed: Option<String>,
    /// What went well, such as an answer of the robot's SLAM.
    pub notice: Option<String>,
    pub offers: Vec<Offer>,
    /// How each topic that the app listens to arrives.
    pub traffic: Vec<Traffic>,
    /// What the robot's microphone heard since the last report.
    pub sound: Option<Audio>,
    /// Whether the robot file names topics for a microphone and a speaker.
    pub microphone: bool,
    pub speaker: bool,
    /// The words of `Step::Say` since the last report, for the app to speak.
    pub said: Vec<Words>,
    /// The cameras of each `Step::Photo` since the last report, for the app
    /// to take the pictures with.
    pub photos: Vec<Cameras>,
    /// What the robot's satellite positioning, compass and barometer said
    /// last, and where its heads that the app turns are.
    pub readings: Readings,
}

/// How to drive.
pub struct Terms {
    /// With the speed limits to keep.
    pub cfg: RobotConfig,
    pub obstacles: Vec<Obstacle>,
    /// Areas to keep out of, as `Brain::set_keep_out` takes them.
    pub keep_out: Vec<[f64; 4]>,
    /// Ground too steep for the robot, as `Brain::set_steep` takes it.
    pub steep: Vec<[f64; 4]>,
    /// Where in the scene the robot stands now: x, y and heading. None if the
    /// positions that it reports are right already.
    pub stands_at: Option<[f64; 3]>,
    /// A map to start from, such as one saved before. Positions are then on it.
    pub map: Option<GridMap>,
    /// Find out on `map` where the robot stands, instead of `stands_at`.
    pub find: bool,
}

enum Order {
    Drive(Box<Terms>),
    Go(Vec<Step>),
    Later(Step),
    SaveMap(PathBuf),
    Manual(Twist),
    Stop,
    Land,
    SetPose([f64; 3]),
    Slam(SlamOrder),
    Say(String),
    AddPose(String, Vec<f64>),
    /// A light, by name: on or off, and its colour.
    Light(String, Option<bool>, Option<[u8; 3]>),
    /// A light, by name: its brightness, from 0 to 1.
    Brightness(String, f64),
    /// A pan-tilt head, by name: its pan and tilt in degrees.
    Head(String, f64, f64),
    /// The tool of one of the arms beside the first, by the arm's name.
    ArmTool(String, Command),
}

struct Shared {
    report: Report,
    polled_at: Instant,
}

/// A connection to a robot, and the brain that drives it.
pub struct Driver {
    orders: Option<Sender<Order>>,
    shared: Arc<Mutex<Shared>>,
    thread: Option<JoinHandle<()>>,
}

impl Driver {
    /// Connects and listens. The robot gets no commands before `drive`.
    pub fn listen(
        cfg: &RobotConfig,
        address: &Address,
        stands_at: Option<[f64; 3]>,
    ) -> anyhow::Result<Self> {
        let robot = connect(cfg, address)?;
        let has = |topic: &str| cfg.connection == Connection::Ros2 && !topic.trim().is_empty();
        let shared = Arc::new(Mutex::new(Shared {
            report: Report {
                microphone: has(&cfg.topics.audio),
                speaker: has(&cfg.topics.speech),
                ..Report::default()
            },
            polled_at: Instant::now(),
        }));
        let (send, orders) = channel();
        let mut work = Work {
            arm: matches!(cfg.kind, RobotKind::Arm(_)),
            brain: make_brain(cfg)?,
            robot,
            orders,
            shared: shared.clone(),
            start: Instant::now(),
            driving: false,
            stands_at,
            frame: None,
            raw: None,
            located_frame: None,
            raw_located: None,
            robot_map: None,
            picture: None,
            depth: None,
            thermal: None,
            cloud: None,
            pictures: BTreeMap::new(),
            thermals: BTreeMap::new(),
            clouds: BTreeMap::new(),
            frames: None,
            costmaps: [None, None],
            plan: Vec::new(),
            goal: None,
            later: VecDeque::new(),
            waits_until: 0.0,
            legged: false,
            sitting: false,
            posture: None,
            sinking: None,
            manual: None,
            limits: None,
            full: limits::of(&cfg.kind),
            share: 1.0,
            limited_at: f64::NEG_INFINITY,
            outline: None,
            room: [f64::INFINITY; 2],
            blocked: false,
            accel: accel_of(&cfg.kind),
            sent: (Twist::default(), f64::NEG_INFINITY),
            moving: false,
            heard_at: None,
            holds: false,
            nav2_drives: false,
            moveit_moves: false,
            changes_tools: false,
            carries_arm: false,
            position: Position::App,
            mapping: Mapping::App,
            navigation: None,
            slam: Slam::Other,
            slam_services: String::new(),
            map_topic: String::new(),
            answers: Vec::new(),
            more_arms: Vec::new(),
        };
        work.take_roles(cfg);
        let thread = std::thread::Builder::new().name("robot".into());
        Ok(Self {
            orders: Some(send),
            shared,
            thread: Some(thread.spawn(move || work.run())?),
        })
    }

    /// From now on, the brain may move the robot.
    pub fn drive(&self, terms: Terms) {
        self.order(Order::Drive(Box::new(terms)));
    }

    /// Does these, one after the other, instead of what it does now.
    pub fn go(&self, steps: Vec<Step>) {
        self.order(Order::Go(steps));
    }

    pub fn go_later(&self, step: Step) {
        self.order(Order::Later(step));
    }

    /// Gives the arm the pose `name`, at joint angles `angles`, or puts it
    /// in the place of the pose with that name, such as one just saved in
    /// the robot file. `Report::notice` says why, if it cannot.
    pub fn add_pose(&self, name: &str, angles: &[f64]) {
        self.order(Order::AddPose(name.to_owned(), angles.to_vec()));
    }

    /// Saves the map that the brain drew, as `path` (YAML) and an image.
    /// `Report::saved` or `Report::error` tells how it went.
    pub fn save_map(&self, path: PathBuf) {
        self.order(Order::SaveMap(path));
    }

    /// Moves the robot directly. Repeat it at least five times per second.
    pub fn manual(&self, twist: Twist) {
        self.order(Order::Manual(twist));
    }

    pub fn stop(&self) {
        self.order(Order::Stop);
    }

    pub fn land(&self) {
        self.order(Order::Land);
    }

    /// Tells the robot's own navigation that it stands at x, y and heading
    /// in the scene, as RViz's 2D Pose Estimate does.
    pub fn set_pose(&self, at: [f64; 3]) {
        self.order(Order::SetPose(at));
    }

    /// Tells the robot's SLAM something, such as to save its map. The answer
    /// comes as `Report::notice` or `Report::error`.
    pub fn slam(&self, order: SlamOrder) {
        self.order(Order::Slam(order));
    }

    /// Says `text` on the robot's speaker. `Report::error` tells why not, if
    /// it cannot.
    pub fn say(&self, text: String) {
        self.order(Order::Say(text));
    }

    /// Switches the robot's light called `name` on or off, and gives it a
    /// colour, if its robot file lets the app command it. Only while the
    /// app drives the robot. `Report::error` tells why not, if it cannot.
    pub fn light(&self, name: &str, on: Option<bool>, colour: Option<[u8; 3]>) {
        self.order(Order::Light(name.to_owned(), on, colour));
    }

    /// Dims the robot's light called `name` to `share` of its full
    /// brightness, 0 to 1, if its robot file lets the app command it. Only
    /// while the app drives the robot. `Report::error` tells why not, if it
    /// cannot.
    pub fn brightness(&self, name: &str, share: f64) {
        self.order(Order::Brightness(name.to_owned(), share));
    }

    /// Turns the robot's pan-tilt head called `name` to `pan` and `tilt`, in
    /// degrees, if its robot file lets the app turn it: a real move, so only
    /// while the app drives the robot, and STOP stops it. `Report::error`
    /// tells why not, if it cannot.
    pub fn turn_head(&self, name: &str, pan: f64, tilt: f64) {
        self.order(Order::Head(name.to_owned(), pan, tilt));
    }

    /// Turns the tool of the arm called `arm`, one of those beside the
    /// first, on or off with `Command::Gripper`, or fits it with another
    /// with `Command::UseTool`. Only while the app drives the robot.
    pub fn other_arm_tool(&self, arm: &str, command: Command) {
        self.order(Order::ArmTool(arm.to_owned(), command));
    }

    fn order(&self, order: Order) {
        if let Some(orders) = &self.orders {
            // The thread only ends when it is told to.
            let _ = orders.send(order);
        }
    }

    /// Call this all the time: without it, the robot stops.
    pub fn poll(&self) -> Report {
        let mut shared = crate::lock(&self.shared);
        shared.polled_at = Instant::now();
        let sensors = std::mem::take(&mut shared.report.sensors);
        let error = shared.report.error.take();
        let notice = shared.report.notice.take();
        let failed = shared.report.failed.take();
        let saved = shared.report.saved.take();
        let sound = shared.report.sound.take();
        let said = std::mem::take(&mut shared.report.said);
        let photos = std::mem::take(&mut shared.report.photos);
        Report {
            sensors,
            error,
            notice,
            failed,
            saved,
            sound,
            said,
            photos,
            ..shared.report.clone()
        }
    }
}

impl Drop for Driver {
    /// Stops the robot and ends the connection.
    fn drop(&mut self) {
        self.orders = None;
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

struct Work {
    arm: bool,
    brain: Box<dyn Brain>,
    robot: Box<dyn RobotLink>,
    orders: Receiver<Order>,
    shared: Arc<Mutex<Shared>>,
    start: Instant,
    driving: bool,
    stands_at: Option<[f64; 3]>,
    /// Known once the robot has reported where it thinks it is.
    frame: Option<Frame>,
    /// The last position in the robot's own frame.
    raw: Option<Pose>,
    /// The same for the position on the robot's own map.
    located_frame: Option<Frame>,
    raw_located: Option<Pose>,
    /// The robot's own map, and whether the brain has it yet.
    robot_map: Option<(OccupancyGrid, bool)>,
    picture: Option<Result<Arc<Picture>, String>>,
    depth: Option<Result<Arc<Picture>, String>>,
    thermal: Option<Result<Arc<Picture>, String>>,
    cloud: Option<Result<Arc<Cloud>, String>>,
    pictures: BTreeMap<String, Result<Arc<Picture>, String>>,
    thermals: BTreeMap<String, Result<Arc<Picture>, String>>,
    clouds: BTreeMap<String, Result<Arc<Cloud>, String>>,
    frames: Option<Arc<Frames>>,
    costmaps: [Option<Arc<Costmap>>; 2],
    plan: Vec<[f64; 3]>,
    goal: Option<Step>,
    later: VecDeque<Step>,
    /// When the `Step::Wait` of now is over, on the clock of `start`.
    waits_until: f64,
    /// A walking robot, whether it sits or sits down, and the posture it
    /// was told to take, sitting if true, with when, on the clock of
    /// `start`, until it has it.
    legged: bool,
    sitting: bool,
    posture: Option<(bool, f64)>,
    /// How far the body of a walking robot that carries an arm went down,
    /// which the brain needs to aim the arm.
    sinking: Option<Sinking>,
    manual: Option<(Twist, f64)>,
    /// The fastest it may go each way, by the brain or directly. None: not
    /// at all.
    limits: Option<limits::Limits>,
    /// The same as its robot file says, before the app slowed it down.
    full: Option<limits::Limits>,
    /// The share of its full speed that it may go, from 0 to 1, which Nav2
    /// is told when it drives, and when it was told last, on the clock of
    /// `start`.
    share: f64,
    limited_at: f64,
    /// The robot's outline around its first lidar, to check the way of a
    /// velocity. None: it has no lidar on its body, or does not drive.
    outline: Option<Outline>,
    /// How much room there was ahead of the robot's front and behind its
    /// back at the newest scan, in metres, and whether a velocity was kept
    /// from going that way then.
    room: [f64; 2],
    blocked: bool,
    /// How fast it may speed up, as `smoothed` takes it.
    accel: [f64; 2],
    /// The last velocity sent, and when, on the clock of `start`.
    sent: (Twist, f64),
    /// Whether the last velocity was not zero.
    moving: bool,
    /// When anything was last heard from the robot, on the clock of
    /// `start`. None if never.
    heard_at: Option<f64>,
    /// Whether the brain was told to stop since it last thought: then its
    /// next thought holds an arm that was moving where it is.
    holds: bool,
    /// Who does what, as the robot file says.
    nav2_drives: bool,
    moveit_moves: bool,
    /// An arm whose tool somebody changes when asked.
    changes_tools: bool,
    /// A wheeled or walking robot that carries an arm.
    carries_arm: bool,
    position: Position,
    mapping: Mapping,
    /// How Nav2 or MoveIt does with the goal, when it drives or moves.
    navigation: Option<Navigation>,
    /// The robot's SLAM, where its services are, and its map's topic.
    slam: Slam,
    slam_services: String,
    map_topic: String,
    /// Services called, whose answers have not come yet.
    answers: Vec<(Call, Answer)>,
    /// The names of the arms that the robot carries beside its first.
    more_arms: Vec<String>,
}

enum Next {
    GoOn,
    /// What was decided before does not count any more.
    Stopped,
    End,
}

impl Work {
    fn run(mut self) {
        let mut next = Instant::now();
        let mut counts = [0u32; 4];
        let mut counted_at = 0.0;
        // Whether scans changed the map since it was shown, and when it was.
        let (mut map_changed, mut map_shown) = (false, f64::NEG_INFINITY);
        for tick in 0u64.. {
            let now = self.start.elapsed().as_secs_f64();
            if matches!(self.take_orders(now), Next::End) {
                return self.halt(None);
            }
            let mut seen = self.robot.sensors();
            let mut error_from_map = None;
            let arrived = [
                seen.odom.is_some(),
                seen.scan.is_some(),
                seen.joints.is_some(),
                seen.imu.is_some(),
            ];
            for (n, a) in counts.iter_mut().zip(arrived) {
                *n += u32::from(a);
            }
            if arrived.contains(&true) {
                self.heard_at = Some(now);
            }
            if let (Some(outline), Some(scan)) = (&self.outline, &seen.scan) {
                self.room = outline.room(scan);
            }
            let new_frames = self.take_frames(tick);
            if self.position == Position::Tf {
                seen.located = new_frames.then(|| self.located_by_tf()).flatten();
            }
            self.align(&mut seen);
            if !matches!(self.position, Position::Robot | Position::Tf) {
                // Then it only tells where the robot's map lies.
                seen.located = None;
            }
            self.hear_answers();
            if let Some(grid) = self.robot.robot_map()
                && self.mapping == Mapping::Robot
            {
                self.robot_map = Some((grid, false));
            }
            if let Some(picture) = self.robot.camera() {
                self.picture = Some(picture.map(Arc::new).map_err(|e| format!("{e:#}")));
            }
            if let Some(picture) = self.robot.depth() {
                self.depth = Some(picture.map(Arc::new).map_err(|e| format!("{e:#}")));
            }
            if let Some(picture) = self.robot.thermal() {
                self.thermal = Some(picture.map(Arc::new).map_err(|e| format!("{e:#}")));
            }
            if let Some(cloud) = self.robot.cloud() {
                self.cloud = Some(cloud.map(Arc::new).map_err(|e| format!("{e:#}")));
            }
            for (name, picture) in self.robot.other_cameras() {
                self.pictures.insert(name, shown(picture));
            }
            for (name, picture) in self.robot.other_thermals() {
                self.thermals.insert(name, shown(picture));
            }
            for (name, cloud) in self.robot.other_clouds() {
                self.clouds.insert(name, shown(cloud));
            }
            if let Some(sound) = self.robot.audio() {
                Audio::gather(&mut crate::lock(&self.shared).report.sound, sound);
            }
            if let Some(readings) = self.robot.readings() {
                crate::lock(&self.shared).report.readings = readings;
            }
            self.nav2();
            let new_map = self.use_robot_map(&mut error_from_map);
            self.brain.sense(&seen, now);
            // With Nav2, such goals go to Nav2 directly.
            if let Some(goal) = self.robot.goal()
                && self.driving
                && !self.nav2_drives
            {
                let frame = self.frame.unwrap_or(Frame::same());
                self.set_goals(vec![Step::Go(frame.place(&goal.pose))]);
            }
            let mut error = error_from_map.take();
            self.follow_posture(now, &mut error);
            if let Some(sinking) = &mut self.sinking {
                let settled = self.posture.is_none();
                let height = self.robot.body_height();
                let drop = sinking.follow(self.sitting, settled, height, now);
                self.brain.set_drop(drop);
            }
            // Sense at 100 Hz, think at 20 Hz.
            if self.driving && tick.is_multiple_of(5) {
                let unattended = {
                    let shared = crate::lock(&self.shared);
                    shared.polled_at.elapsed().as_secs_f64() > UNATTENDED
                };
                if unattended && self.goal.is_some() {
                    self.fail(UNASKED);
                    error = Some(UNASKED.into());
                } else if unattended && self.manual.is_some() {
                    self.stop();
                    error = Some(UNASKED.into());
                }
                if self.unheard(now) && self.goal.is_some() {
                    self.fail(UNHEARD_WHY);
                    error = Some(UNHEARD_WHY.into());
                }
                let mut command = self.brain.think(now);
                // An arm's hold, which must go even if the program ends now.
                let holds = std::mem::take(&mut self.holds) && self.goal.is_none();
                let hold = holds.then(|| command.clone()).flatten();
                if self.nav2_drives {
                    command = with_nav2(command, self.moving, self.carries_arm);
                }
                if let Some((twist, at)) = self.manual {
                    if now - at < MANUAL && self.brain.state() != State::NoSensors {
                        command = Some(Command::Velocity(twist));
                    } else {
                        (self.manual, self.blocked) = (None, false);
                    }
                }
                if self.nav2_drives && now - self.limited_at >= LIMIT_EVERY {
                    self.limited_at = now;
                    if let Err(e) = self.robot.limit_speed(self.share) {
                        error = Some(format!("{e:#}"));
                    }
                }
                // An arm may have been planning for a while.
                match self.take_orders(now) {
                    Next::GoOn => {}
                    Next::Stopped => command = None,
                    Next::End => return self.halt(hold),
                }
                command = self.posture_first(command, now, &mut error);
                // Whoever thought of it, a velocity goes through `safe` last.
                if let Some(command) = command.map(|c| self.safe(c, now)) {
                    if let Command::Velocity(t) = &command {
                        self.moving = *t != Twist::default();
                    }
                    if let Err(e) = self.robot.send(&command) {
                        error = Some(format!("{e:#}"));
                    }
                }
                if let Some(Navigation::Sent | Navigation::Moving) = self.navigation
                    && let Some(state) = self.robot.navigation()
                {
                    self.navigation = Some(state);
                }
                if let Some(Navigation::Failed(why)) = &self.navigation
                    && self.goal.is_some()
                {
                    error = Some(why.clone());
                    crate::lock(&self.shared).report.failed = Some(why.clone());
                    self.goal = None;
                    self.later.clear();
                }
                // A step of the arm alone that the brain gave up on ends the
                // steps: an arm that is blocked stays so until it is told
                // something else.
                if self.arm_gave_up()
                    && let Some(why) = self.brain.reason().map(str::to_owned)
                {
                    self.fail(&why);
                }
                let reached = match self.goal {
                    Some(Step::Wait(_)) => now >= self.waits_until,
                    Some(Step::Say(_) | Step::Photo(_) | Step::Body(_)) => true,
                    Some(Step::Sit | Step::Stand) => self.posture.is_none(),
                    _ if self.elsewhere() => self.navigation == Some(Navigation::Reached),
                    _ => self.brain.state() == State::Reached,
                };
                if self.goal.is_some() && reached {
                    if let Some(step) = self.later.pop_front() {
                        self.begin(step);
                    } else if !self.arm {
                        self.goal = None;
                    }
                }
            }
            let new_rates = (now - counted_at >= 1.0).then(|| {
                let rates = counts.map(|n| f64::from(n) / (now - counted_at));
                (counts, counted_at) = ([0; 4], now);
                rates
            });
            // The other scanners draw on the map too.
            map_changed |= arrived[1] || !seen.scans.is_empty();
            let show_map = new_map || (map_changed && now - map_shown >= MAP_EVERY);
            if show_map {
                (map_changed, map_shown) = (false, now);
            }
            let silence = self.heard_at.map(|t| now - t);
            self.report(seen, error, new_rates, silence, show_map);
            next = (next + Duration::from_millis(10)).max(Instant::now());
            std::thread::sleep(next.saturating_duration_since(Instant::now()));
        }
    }

    fn take_orders(&mut self, now: f64) -> Next {
        let mut result = Next::GoOn;
        loop {
            match self.orders.try_recv() {
                Ok(Order::Drive(terms)) => {
                    let Terms {
                        cfg,
                        obstacles,
                        keep_out,
                        steep,
                        stands_at,
                        map,
                        find,
                    } = *terms;
                    match make_brain(&cfg) {
                        Ok(mut brain) => {
                            brain.set_obstacles(&obstacles);
                            brain.set_keep_out(&keep_out);
                            brain.set_steep(&steep);
                            let has_map = map.is_some();
                            if let Some(map) = map {
                                brain.set_map(map);
                            }
                            if find && has_map && cfg.position() == Position::App {
                                brain.find_position();
                            }
                            self.limits = limits::of(&cfg.kind);
                            self.share = share_of(self.limits, self.full);
                            self.limited_at = f64::NEG_INFINITY;
                            self.outline = Outline::of(&cfg);
                            (self.room, self.blocked) = ([f64::INFINITY; 2], false);
                            self.accel = accel_of(&cfg.kind);
                            self.brain = brain;
                            // The new brain needs the robot's map again.
                            if let Some((_, used)) = &mut self.robot_map {
                                *used = false;
                            }
                            self.stop();
                            self.take_roles(&cfg);
                            if self.position == Position::Odometry {
                                self.brain.trust_odometry();
                            }
                            self.stands_at = stands_at;
                            self.frame = self.raw.map(|raw| self.frame_for(&raw));
                            self.located_frame = self.raw_located.map(|raw| self.frame_for(&raw));
                            self.driving = true;
                        }
                        Err(e) => {
                            crate::lock(&self.shared).report.error = Some(format!("{e:#}"));
                        }
                    }
                }
                Ok(Order::Go(goals)) if self.driving => self.set_goals(goals),
                Ok(Order::Later(goal)) if self.driving => {
                    if self.goal.is_some() {
                        self.later.push_back(goal);
                    } else {
                        self.set_goals(vec![goal]);
                    }
                }
                Ok(Order::Manual(twist)) if self.driving && !self.arm => {
                    // Standing still always goes through.
                    if self.unheard(now) && twist != Twist::default() {
                        crate::lock(&self.shared).report.error = Some(UNHEARD_ORDER.into());
                    } else {
                        if self.goal.is_some() {
                            self.stop();
                        }
                        if let Some(limits) = self.limits {
                            self.manual = Some((limits.clamp(&twist), now));
                        }
                    }
                }
                Ok(Order::Go(_) | Order::Later(_) | Order::Manual(_)) => {}
                Ok(Order::SaveMap(path)) => {
                    let saved = match self.brain.map() {
                        Some(map) => map.save(&path),
                        None => Err(anyhow::anyhow!("this robot draws no map")),
                    };
                    let mut shared = crate::lock(&self.shared);
                    match saved {
                        Ok(()) => shared.report.saved = Some(path),
                        Err(e) => {
                            shared.report.error = Some(format!("The map was not saved: {e:#}"))
                        }
                    }
                }
                Ok(Order::Stop) => {
                    self.stop();
                    self.robot.hold_heads();
                    result = Next::Stopped;
                }
                Ok(Order::Land) => {
                    self.stop();
                    self.robot.hold_heads();
                    result = Next::Stopped;
                    if let Err(e) = self.robot.land() {
                        crate::lock(&self.shared).report.error = Some(format!("{e:#}"));
                    }
                }
                Ok(Order::Slam(order)) => self.order_slam(&order),
                Ok(Order::AddPose(name, angles)) => {
                    if let Err(why) = self.brain.add_pose(&name, &angles) {
                        crate::lock(&self.shared).report.notice = Some(why);
                    }
                }
                Ok(Order::Say(text)) => {
                    let error = match self.robot.say(&text) {
                        Ok(true) => None,
                        Ok(false) => Some(NO_SPEAKER.to_owned()),
                        Err(e) => Some(format!("{e:#}")),
                    };
                    if error.is_some() {
                        crate::lock(&self.shared).report.error = error;
                    }
                }
                Ok(Order::Light(name, on, colour)) => {
                    let why = format!(
                        "The light '{name}' is switched only in the simulation: its table in \
                         the robot file has no command = true."
                    );
                    self.device(now, &why, |robot| robot.light(&name, on, colour));
                }
                Ok(Order::Brightness(name, share)) => {
                    let why = format!(
                        "The light '{name}' is dimmed only in the simulation: its table in the \
                         robot file has no command = true."
                    );
                    self.device(now, &why, |robot| robot.brightness(&name, share));
                }
                Ok(Order::Head(name, pan, tilt)) => {
                    let why = format!(
                        "The head '{name}' turns only in the simulation: its table in the robot \
                         file has no command = true."
                    );
                    self.device(now, &why, |robot| robot.turn_head(&name, pan, tilt));
                }
                Ok(Order::ArmTool(arm, command)) => {
                    self.device(now, "", |robot| {
                        robot.other_arm_tool(&arm, &command).map(|()| true)
                    });
                }
                Ok(Order::SetPose(at)) => {
                    let mut covariance = [[0.0; 6]; 6];
                    // As much doubt as RViz's 2D Pose Estimate leaves.
                    covariance[0][0] = 0.25;
                    covariance[1][1] = 0.25;
                    covariance[5][5] = 0.07;
                    let msg = PoseWithCovarianceStamped {
                        header: Header::new(0.0, "map"),
                        pose: self.frame_of("map").back(at),
                        covariance,
                    };
                    if let Err(e) = self.robot.set_pose(&msg) {
                        crate::lock(&self.shared).report.error = Some(format!("{e:#}"));
                    }
                }
                Err(TryRecvError::Empty) => return result,
                Err(TryRecvError::Disconnected) => return Next::End,
            }
        }
    }

    /// Commands a light, a head or another arm's tool, as `act` does, but
    /// only while the app drives the robot and hears it, as for moves.
    /// `refused`: why, when `act` says that the robot file does not let it.
    fn device(
        &mut self,
        now: f64,
        refused: &str,
        act: impl FnOnce(&mut dyn RobotLink) -> anyhow::Result<bool>,
    ) {
        let error = if !self.driving {
            Some(LISTENS.to_owned())
        } else if self.unheard(now) {
            Some(UNHEARD_ORDER.to_owned())
        } else {
            match act(self.robot.as_mut()) {
                Ok(true) => None,
                Ok(false) => Some(refused.to_owned()),
                Err(e) => Some(format!("{e:#}")),
            }
        };
        if error.is_some() {
            crate::lock(&self.shared).report.error = error;
        }
    }

    fn set_goals(&mut self, steps: Vec<Step>) {
        self.manual = None;
        self.later = steps.into();
        match self.later.pop_front() {
            Some(step) => self.begin(step),
            None => self.stop(),
        }
    }

    fn begin(&mut self, mut step: Step) {
        // A robot that is not heard might not hear a stop either.
        if self.unheard(self.start.elapsed().as_secs_f64()) {
            crate::lock(&self.shared).report.error = Some(UNHEARD_ORDER.into());
            self.fail(UNHEARD_ORDER);
            return;
        }
        // A body pose with the name of one of the arm's poses moves the arm.
        step = for_real(step, |name| self.brain.pose_joints(name).is_ok());
        if self.moveit_moves
            && let Step::Pose(name) = step
            && self.other_arm(name.as_str())
        {
            crate::lock(&self.shared).report.notice = Some(MOVEIT_FIRST.into());
        }
        // A walking robot that sits stands up before it goes anywhere.
        let drives = match step {
            Step::Go(_) => true,
            Step::Line(_) => !self.arm && !self.carries_arm,
            _ => false,
        };
        if drives && self.sitting {
            self.later.push_front(step);
            step = Step::Stand;
        }
        let began = match (step, self.mover(&step)) {
            (Step::Go(pose) | Step::Line(pose), Some(Mover::Nav2)) => {
                self.navigate(&pose);
                true
            }
            (Step::Go(pose) | Step::Line(pose), Some(Mover::MoveIt(straight))) => {
                self.move_arm(&pose, straight);
                true
            }
            (Step::Pose(name), Some(Mover::MoveIt(_))) => {
                let joints = self.brain.pose_joints(name.as_str());
                self.move_joints(joints, false);
                true
            }
            _ => self.begin_here(step),
        };
        if began {
            self.goal = Some(step);
        }
    }

    /// Whether a pose's name is of one of the arms beside the first:
    /// "left/up" of the arm called left.
    fn other_arm(&self, pose: &str) -> bool {
        let arm = pose.split_once('/').map(|(arm, _)| arm);
        arm.is_some_and(|arm| self.more_arms.iter().any(|a| a == arm))
    }

    /// Who moves the robot for `step`, if it is a move.
    fn mover(&self, step: &Step) -> Option<Mover> {
        // MoveIt moves the first arm only.
        if let Step::Pose(name) = step
            && self.other_arm(name.as_str())
        {
            return Some(Mover::App);
        }
        let roles = Roles {
            nav2: self.nav2_drives,
            moveit: self.moveit_moves,
            carries_arm: self.carries_arm,
        };
        roles.mover(step)
    }

    /// Begins a step that the brain in this app does, or that needs nobody.
    /// False if it cannot be done.
    fn begin_here(&mut self, step: Step) -> bool {
        match step {
            Step::Go(pose) => self.brain.set_goal(pose),
            Step::Line(pose) => self.brain.set_line(pose),
            Step::Grip(_) | Step::UseTool(_) if !self.arm && !self.carries_arm => {
                crate::lock(&self.shared).report.error = Some(NO_ARM.into());
                self.fail(NO_ARM);
                return false;
            }
            Step::Grip(close) => self.brain.grip(close),
            Step::UseTool(_) if !self.changes_tools => {
                crate::lock(&self.shared).report.error = Some(robo_msgs::NO_CHANGER.into());
                self.fail(robo_msgs::NO_CHANGER);
                return false;
            }
            Step::UseTool(name) => self.brain.use_tool(name),
            Step::Wait(seconds) => {
                self.waits_until = self.start.elapsed().as_secs_f64() + seconds;
            }
            Step::Say(words) => crate::lock(&self.shared).report.said.push(words),
            Step::Photo(cameras) => crate::lock(&self.shared).report.photos.push(cameras),
            Step::Sit | Step::Stand => return self.posture(step == Step::Sit),
            Step::Pose(name) => {
                if let Err(why) = self.brain.go_to_pose(name.as_str()) {
                    self.fail(&why);
                    crate::lock(&self.shared).report.error = Some(why);
                    return false;
                }
            }
            Step::Find(words) => {
                let why = format!(
                    "A real robot needs a detector to find '{words}'. A program can, such as \
                     robot.find(\"{words}\", robosim.Yolo())."
                );
                self.fail(&why);
                crate::lock(&self.shared).report.error = Some(why);
                return false;
            }
            Step::Approach(words, metres) => {
                let why = format!(
                    "A real robot needs a detector to go to '{words}'. A program can: find it, \
                     such as with robot.find(\"{words}\", robosim.Yolo()), and then go \
                     {metres} m in front of it."
                );
                self.fail(&why);
                crate::lock(&self.shared).report.error = Some(why);
                return false;
            }
            Step::Body(_) => crate::lock(&self.shared).report.notice = Some(NO_BODY.into()),
            Step::LineOf(..) => {
                self.fail(NO_LINE_OF);
                crate::lock(&self.shared).report.error = Some(NO_LINE_OF.into());
                return false;
            }
        }
        true
    }

    /// A walking robot sits down if `sit`, or else stands up, if its
    /// connection can tell it to; one that cannot skips the step and says
    /// so. Other robots go on at once. False if it failed.
    fn posture(&mut self, sit: bool) -> bool {
        if !self.legged {
            return true;
        }
        match self.robot.sit(sit) {
            Ok(true) => {
                self.sitting = sit;
                self.posture = Some((sit, self.start.elapsed().as_secs_f64()));
            }
            Ok(false) => crate::lock(&self.shared).report.notice = Some(NO_SITTING.into()),
            Err(e) => {
                let why = format!("{e:#}");
                self.fail(&why);
                crate::lock(&self.shared).report.error = Some(why);
                return false;
            }
        }
        true
    }

    /// Keeps a walking robot from walking while it sits down or gets up,
    /// and stands it up first when it is to walk while it sits, such as by
    /// hand or to a goal.
    fn posture_first(
        &mut self,
        command: Option<Command>,
        now: f64,
        error: &mut Option<String>,
    ) -> Option<Command> {
        if !matches!(command, Some(Command::Velocity(_))) {
            return command;
        }
        let walks = command != Some(Command::Velocity(Twist::default()));
        if self.sitting && walks {
            self.sitting = false;
            match self.robot.sit(false) {
                Ok(_) => self.posture = Some((false, now)),
                Err(e) => *error = Some(format!("{e:#}")),
            }
        }
        if self.sitting || self.posture.is_some() {
            return None;
        }
        command
    }

    /// Follows a walking robot that sits down or stands up: it has, once its
    /// connection reports so, or else after `POSTURE_TIME`. If it reports
    /// otherwise for `POSTURE_TIMEOUT`, the mission ends and says why.
    fn follow_posture(&mut self, now: f64, error: &mut Option<String>) {
        if !self.legged {
            return;
        }
        let reported = self.robot.sitting();
        let Some((sit, since)) = self.posture else {
            // Such as one that sat before the app connected.
            if let Some(sits) = reported {
                self.sitting = sits;
            }
            return;
        };
        match posture_reached(sit, reported, now - since) {
            Ok(false) => {}
            Ok(true) => self.posture = None,
            Err(why) => {
                // A step failed, unless it stood up only to be driven by hand.
                if self.goal.is_some() || !self.later.is_empty() {
                    self.fail(&why);
                } else {
                    self.stop();
                }
                *error = Some(why);
                self.posture = None;
                self.sitting = reported == Some(true);
            }
        }
    }

    /// Gives a goal in the scene to Nav2: on the robot's map, if it is known
    /// where that lies.
    fn navigate(&mut self, pose: &Pose) {
        let [x, y, _] = pose.position;
        let mut yaw = pose.yaw();
        // Without a heading, it faces the way it went.
        if !pose.has_orientation()
            && let Some(here) = self.brain.pose()
        {
            yaw = (y - here.position[1]).atan2(x - here.position[0]);
        }
        let id = match self.located_frame {
            Some(_) => "map",
            None => "odom",
        };
        let goal = PoseStamped {
            header: Header::new(0.0, id),
            pose: self.frame_of(id).back([x, y, yaw]),
        };
        self.navigation = Some(Navigation::Sent);
        if let Err(e) = self.robot.navigate(&goal) {
            self.navigation = Some(Navigation::Failed(format!("{e:#}")));
        }
    }

    /// Gives an arm's goal to MoveIt, in the joint values that the brain
    /// works out.
    fn move_arm(&mut self, pose: &Pose, straight: bool) {
        let joints = self.brain.joints_for(pose);
        self.move_joints(joints, straight);
    }

    /// Gives joint values to MoveIt, or tells why there are none.
    fn move_joints(&mut self, joints: Result<JointState, String>, straight: bool) {
        let sent = match joints {
            Ok(joints) => (self.robot.move_arm(&joints, straight)).map_err(|e| format!("{e:#}")),
            Err(why) => Err(why),
        };
        self.navigation = Some(match sent {
            Ok(()) => Navigation::Sent,
            Err(why) => Navigation::Failed(why),
        });
    }

    /// Whether Nav2 or MoveIt does the step of now.
    fn elsewhere(&self) -> bool {
        match &self.goal {
            Some(step @ (Step::Go(_) | Step::Line(_) | Step::Pose(_))) => {
                self.mover(step).is_some_and(|m| m != Mover::App)
            }
            // The brain moves the arm that a robot carries.
            _ => self.nav2_drives && !self.carries_arm,
        }
    }

    /// Whether the brain gave up on a step that only the arm does, here
    /// rather than in MoveIt: then it says why in `Brain::reason`.
    fn arm_gave_up(&self) -> bool {
        let arm_only = match self.goal {
            Some(Step::Grip(_) | Step::UseTool(_)) => true,
            Some(Step::Pose(_) | Step::Line(_)) => {
                (self.arm || self.carries_arm) && !self.elsewhere()
            }
            _ => false,
        };
        arm_only && self.brain.state() == State::Blocked
    }

    /// Ends the mission, as a step of it failed: says why once, in
    /// `Report::failed`, and drops the steps after it.
    fn fail(&mut self, why: &str) {
        crate::lock(&self.shared).report.failed = Some(why.to_owned());
        self.stop();
    }

    fn stop(&mut self) {
        self.goal = None;
        self.later.clear();
        self.manual = None;
        self.brain.cancel();
        self.holds = true;
        if self.navigation.take().is_some() {
            self.robot.cancel_navigation();
        }
    }

    fn take_roles(&mut self, cfg: &RobotConfig) {
        self.nav2_drives = cfg.driving() == Driving::Nav2;
        self.moveit_moves = cfg.motion() == Motion::MoveIt;
        self.changes_tools = cfg.arm().is_some_and(|a| a.changer.is_some());
        self.carries_arm = cfg.carried_arm().is_some();
        self.legged = matches!(cfg.kind, RobotKind::Legged(_));
        // Unless the robot reports the height of its body, it goes down
        // evenly for as long as sitting down takes. A robot that sits stays
        // down when the robot file changes.
        self.sinking = match &cfg.kind {
            RobotKind::Legged(l) if self.carries_arm => {
                let mut sinking = self.sinking.take().unwrap_or_default();
                sinking.sit_by(l.sitting_drop(), POSTURE_TIME);
                Some(sinking)
            }
            _ => None,
        };
        self.position = cfg.position();
        self.mapping = cfg.mapping();
        self.slam = cfg.roles.slam;
        self.slam_services.clone_from(&cfg.topics.slam_services);
        self.map_topic.clone_from(&cfg.topics.map);
        self.more_arms = (cfg.more_arms().iter())
            .map(|a| a.name.trim().to_owned())
            .collect();
    }

    /// `command` as it goes to the robot, whoever thought of it: the hand,
    /// the app's own navigation, a program, the chat or a mission. See
    /// `filtered`. Says so once when it keeps the robot from going forward
    /// or backward. Nav2 sends its own velocities: it is told the speed
    /// limit instead.
    fn safe(&mut self, command: Command, now: f64) -> Command {
        let (command, blocked) =
            filtered(command, self.limits, self.room, self.sent, now, self.accel);
        if let Command::Velocity(twist) = &command {
            if let Some(why) = blocked.filter(|_| !self.blocked) {
                crate::lock(&self.shared).report.notice = Some(why.into());
            }
            self.blocked = blocked.is_some();
            self.sent = (*twist, now);
        }
        command
    }

    /// Whether nothing was heard from the robot for a while, or ever.
    fn unheard(&self, now: f64) -> bool {
        self.heard_at.is_none_or(|t| now - t > UNHEARD)
    }

    /// The last thing it does. Robots also stop by themselves, but later.
    /// `hold`: what the brain thought right after it was told to stop, which
    /// was not sent yet.
    fn halt(mut self, hold: Option<Command>) {
        if self.navigation.is_some() {
            self.robot.cancel_navigation();
        }
        // An arm stops where it is rather than finish its motion: the brain
        // holds it at its first thought after it was told to stop. Told
        // twice, it forgets, so not again if no step began since.
        if self.driving {
            let trajectory = |c: &Command| matches!(c, Command::Trajectory(_));
            let mut hold = hold.filter(trajectory);
            if hold.is_none() {
                if !self.holds || self.goal.is_some() {
                    self.brain.cancel();
                }
                let now = self.start.elapsed().as_secs_f64();
                hold = self.brain.think(now).filter(trajectory);
            }
            // Trajectories are sent as ones that must arrive.
            if let Some(hold) = hold {
                let _ = self.robot.send(&hold);
            }
        }
        if self.moving {
            // The connection ends right after, so it must arrive.
            let _ = self.robot.send_stop();
        }
        self.robot.hold_heads();
    }

    /// Gives the robot's own map to the brain, once it is known where on
    /// that map the robot stands: that decides where the map lies in the
    /// scene. True if the brain got it now.
    fn use_robot_map(&mut self, error: &mut Option<String>) -> bool {
        let Some(frame) = self.located_frame else {
            return false;
        };
        let Some((grid, used @ false)) = &mut self.robot_map else {
            return false;
        };
        *used = true;
        match GridMap::from_grid(grid, frame.0) {
            Ok(map) => {
                self.brain.set_map(map);
                true
            }
            Err(e) => {
                *error = Some(format!("{e:#}"));
                false
            }
        }
    }

    /// What moves a message in the robot's frame `id` into the scene: the
    /// odometry's for `odom`, or else the one of the robot's own map.
    fn frame_of(&self, id: &str) -> Frame {
        let map = self.located_frame.or(self.frame);
        let frame = if id.contains("odom") { self.frame } else { map };
        frame.unwrap_or(Frame::same())
    }

    /// The robot's tf, as it arrives. True if it did now.
    fn take_frames(&mut self, tick: u64) -> bool {
        // Large, and they change little.
        if tick.is_multiple_of(10)
            && let Some(frames) = self.robot.frames()
        {
            self.frames = Some(Arc::new(frames));
            return true;
        }
        false
    }

    /// Where the robot's tf says its body is on the map.
    fn located_by_tf(&self) -> Option<PoseStamped> {
        let frames = self.frames.as_ref()?;
        let place = frames.place(frames.base(""), "map")?;
        let (at, turn) = (place.translation.vector, place.rotation);
        Some(PoseStamped {
            header: Header::new(0.0, "map"),
            pose: Pose {
                position: [at.x, at.y, at.z],
                orientation: [turn.i, turn.j, turn.k, turn.w],
            },
        })
    }

    /// Sends `order` to the robot's SLAM. The answers come in later.
    fn order_slam(&mut self, order: &SlamOrder) {
        let place = &self.slam_services;
        let error = match slam::calls(self.slam, place, &self.map_topic, order) {
            Ok(calls) => calls.into_iter().find_map(|call| {
                let request = call.request.clone();
                match self.robot.call(&call.service, request, SLAM_ANSWER) {
                    Ok(answer) => {
                        self.answers.push((call, answer));
                        None
                    }
                    Err(e) => Some(format!("{e:#}")),
                }
            }),
            Err(e) => Some(format!("The robot's SLAM cannot do this: {e:#}.")),
        };
        if error.is_some() {
            crate::lock(&self.shared).report.error = error;
        }
    }

    /// What the robot's SLAM answered, for the user.
    fn hear_answers(&mut self) {
        let mut heard = Vec::new();
        self.answers.retain(|(call, answer)| {
            let result = match answer.try_recv() {
                Err(TryRecvError::Empty) => return true,
                Ok(Ok(bytes)) => slam::worked(call.reply, &bytes),
                Ok(Err(why)) => Err(why),
                Err(TryRecvError::Disconnected) => Err(NO_ANSWER.into()),
            };
            heard.push(match result {
                Ok(()) => Ok(call.done.clone()),
                Err(why) => {
                    let why = why.trim_end_matches('.');
                    Err(format!("The robot's '{}': {why}.", call.service))
                }
            });
            false
        });
        if heard.is_empty() {
            return;
        }
        let mut shared = crate::lock(&self.shared);
        for result in heard {
            match result {
                Ok(done) => shared.report.notice = Some(done),
                Err(why) => shared.report.error = Some(why),
            }
        }
    }

    /// The robot's costmaps and planned path, as they arrive.
    fn nav2(&mut self) {
        let costmaps = self.robot.costmaps().map(|grid| {
            let grid = grid?;
            let frame = self.frame_of(&grid.header.frame_id);
            Some(Arc::new(Costmap::from_grid(&grid, frame)))
        });
        for (slot, new) in self.costmaps.iter_mut().zip(costmaps) {
            if new.is_some() {
                *slot = new;
            }
        }
        if let Some(path) = self.robot.plan() {
            let frame = self.frame_of(&path.header.frame_id);
            let place = |p: &PoseStamped| frame.place(&p.pose).position;
            self.plan = path.poses.iter().map(place).collect();
        }
    }

    fn frame_for(&self, raw: &Pose) -> Frame {
        match self.stands_at {
            Some(at) => Frame::standing_at(at, raw),
            None => Frame::same(),
        }
    }

    /// Moves what the robot measured into the scene.
    fn align(&mut self, seen: &mut Sensors) {
        if let Some(odom) = &mut seen.odom {
            self.raw = Some(odom.pose);
            let frame = match self.frame {
                Some(f) => f,
                None => *self.frame.insert(self.frame_for(&odom.pose)),
            };
            odom.pose = frame.place(&odom.pose);
        }
        // Where the robot's own navigation says it is: on its own map, which
        // need not start where odometry starts, so it has a frame of its own.
        if let Some(located) = &mut seen.located {
            self.raw_located = Some(located.pose);
            let frame = match self.located_frame {
                Some(f) => f,
                None => *self.located_frame.insert(self.frame_for(&located.pose)),
            };
            located.pose = frame.place(&located.pose);
        }
    }

    fn report(
        &self,
        seen: Sensors,
        error: Option<String>,
        rates: Option<[f64; 4]>,
        silence: Option<f64>,
        new_map: bool,
    ) {
        // Outside of the lock, because the map is large.
        let map = new_map.then(|| View::map_of(&*self.brain));
        let (status, can_land) = (self.robot.status(), self.robot.can_land());
        let offers = rates.map(|_| self.robot.offers());
        let traffic = rates.map(|_| self.robot.traffic());
        let mut shared = crate::lock(&self.shared);
        let r = &mut shared.report;
        r.sensors.update(seen);
        r.error = error.or(r.error.take());
        r.rates = rates.unwrap_or(r.rates);
        r.offers = offers.unwrap_or(std::mem::take(&mut r.offers));
        r.traffic = traffic.unwrap_or(std::mem::take(&mut r.traffic));
        r.silence = silence;
        r.driving = self.driving;
        r.view.update(&*self.brain, map);
        if self.elsewhere() {
            let brain = r.view.state;
            (r.view.state, r.view.reason) = match &self.navigation {
                _ if brain == State::NoSensors => (brain, None),
                Some(Navigation::Sent | Navigation::Moving) => (State::Moving, None),
                Some(Navigation::Reached) => (State::Reached, None),
                Some(Navigation::Failed(why)) => (State::Blocked, Some(why.clone())),
                None => (State::Idle, None),
            };
            r.view.path.clone_from(&self.plan);
        }
        r.robot_map = self.robot_map.as_ref().map(|(_, used)| *used);
        r.picture.clone_from(&self.picture);
        r.depth.clone_from(&self.depth);
        r.thermal.clone_from(&self.thermal);
        r.cloud.clone_from(&self.cloud);
        r.pictures.clone_from(&self.pictures);
        r.thermals.clone_from(&self.thermals);
        r.clouds.clone_from(&self.clouds);
        r.frames.clone_from(&self.frames);
        r.costmaps.clone_from(&self.costmaps);
        r.plan.clone_from(&self.plan);
        r.goal = self.goal;
        r.later.clear();
        r.later.extend(&self.later);
        (r.status, r.can_land) = (status, can_land);
    }
}

/// Who moves the robot for a `Go` or `Line` step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mover {
    /// The brain in this app.
    App,
    Nav2,
    /// MoveIt, along a straight line or not.
    MoveIt(bool),
}

/// Who does what, as the robot file says.
#[derive(Clone, Copy, Default)]
struct Roles {
    nav2: bool,
    moveit: bool,
    /// A wheeled or walking robot that carries an arm.
    carries_arm: bool,
}

impl Roles {
    /// Who moves the robot for `step`. None: it is not a move. `Go` drives
    /// the base, and `Line` moves an arm's tool along a straight line: the
    /// arm robot's, or the arm that the robot carries. A robot without an
    /// arm goes along a `Line` as along a `Go`.
    fn mover(self, step: &Step) -> Option<Mover> {
        // Only an arm goes to a pose: its own motion planning moves it, if
        // it has one.
        if let Step::Pose(_) = step {
            return Some(if self.moveit {
                Mover::MoveIt(false)
            } else {
                Mover::App
            });
        }
        let straight = match step {
            Step::Go(_) => false,
            Step::Line(_) => true,
            _ => return None,
        };
        let arm_moves = !self.carries_arm || straight;
        Some(if self.nav2 && !(self.carries_arm && straight) {
            Mover::Nav2
        } else if self.moveit && arm_moves {
            Mover::MoveIt(straight)
        } else {
            Mover::App
        })
    }
}

/// The robot's outline around its first lidar, to check the way ahead of a
/// direct command, in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Outline {
    /// How far its front is ahead of its centre, and its sides to each side.
    front: f64,
    side: f64,
    /// Where the lidar sits: ahead of the centre, and to the left.
    lidar: [f64; 2],
}

impl Outline {
    /// For a robot that drives, with a lidar on its body. None otherwise.
    fn of(cfg: &RobotConfig) -> Option<Self> {
        let [length, width] = match &cfg.kind {
            RobotKind::Mobile(m) => [m.size[0], m.size[1]],
            RobotKind::Legged(l) => [l.size[0], l.size[1]],
            RobotKind::Drone(d) => [2.0 * d.radius(); 2],
            RobotKind::Arm(_) => return None,
        };
        let lidar = cfg.lidar().filter(|l| l.on.is_none())?;
        Some(Self {
            front: length / 2.0,
            side: width / 2.0,
            lidar: [lidar.position[0], lidar.position[1]],
        })
    }

    /// How much room `scan` leaves ahead of the front and behind the back,
    /// within the robot's width. Infinite if nothing is in the way, or if
    /// the scan does not look that way. What it sees within the outline,
    /// such as a part of the robot, does not count.
    fn room(&self, scan: &robo_msgs::LaserScan) -> [f64; 2] {
        let [x0, y0] = self.lidar;
        let mut room = [f64::INFINITY; 2];
        for [x, y] in scan.hits() {
            let [x, y] = [x + x0, y + y0];
            if y.abs() > self.side {
                continue;
            }
            if x > self.front {
                room[0] = room[0].min(x - self.front);
            } else if x < -self.front {
                room[1] = room[1].min(-self.front - x);
            }
        }
        room
    }
}

/// `command` as it may go to the robot, and why, if something close kept it
/// from going forward or backward. A velocity, in this order: keeps to the
/// limits `most`, or stands still if a part of it is not a number
/// (`kept`); slows down for `room` ahead and behind (`ahead`); and speeds
/// up gently after `sent`, the velocity sent before and when (`smoothed`).
/// Each only slows it down. Other commands go as they are.
fn filtered(
    command: Command,
    most: Option<limits::Limits>,
    room: [f64; 2],
    sent: (Twist, f64),
    now: f64,
    accel: [f64; 2],
) -> (Command, Option<&'static str>) {
    let command = kept(command, most);
    let Command::Velocity(twist) = command else {
        return (command, None);
    };
    let (twist, blocked) = ahead(twist, room);
    let twist = smoothed(twist, sent, now, accel);
    (Command::Velocity(twist), blocked)
}

/// `twist` with its part forward slowed down for the room ahead of the
/// robot's front, in metres, and its part backward for the room behind its
/// back: to nothing within `CLEAR_AHEAD`, and not at all from twice that.
/// Why, if that kept it from going that way.
fn ahead(mut twist: Twist, [front, back]: [f64; 2]) -> (Twist, Option<&'static str>) {
    let forward = twist.linear[0] > 0.0;
    let room = if forward { front } else { back };
    let share = ((room - CLEAR_AHEAD) / CLEAR_AHEAD).clamp(0.0, 1.0);
    let stopped = twist.linear[0] != 0.0 && share <= 0.0;
    twist.linear[0] *= share;
    let why = if forward { BLOCKED } else { BLOCKED_BEHIND };
    (twist, stopped.then_some(why))
}

/// `twist` as it may go after `sent`, the velocity sent before and when, at
/// `now`: each of its speeds grows by at most `accel` per second, in m/s²
/// for going and rad/s² for turning. Slowing down and stopping go at once.
/// After a gap longer than `RAMP_GAP`, it starts again from standing still.
fn smoothed(twist: Twist, (last, at): (Twist, f64), now: f64, accel: [f64; 2]) -> Twist {
    let (from, dt) = match now - at {
        gap if (0.0..=RAMP_GAP).contains(&gap) => (last, gap),
        _ => (Twist::default(), THINK_EVERY),
    };
    let [linear, turn] = accel.map(|a| a * dt);
    let mut out = twist;
    for (v, was) in out.linear.iter_mut().zip(from.linear) {
        *v = towards(was, *v, linear);
    }
    for (v, was) in out.angular.iter_mut().zip(from.angular) {
        *v = towards(was, *v, turn);
    }
    out
}

/// `wanted` after `was`, growing by at most `step`. Less goes at once, and
/// so does a change of direction, which stops first.
fn towards(was: f64, wanted: f64, step: f64) -> f64 {
    let from = if was * wanted > 0.0 { was } else { 0.0 };
    let step = step.max(0.0);
    if wanted.abs() <= from.abs() {
        wanted
    } else {
        wanted.clamp(from - step, from + step)
    }
}

/// How fast a robot of `kind` may speed up, as `smoothed` takes it.
fn accel_of(kind: &RobotKind) -> [f64; 2] {
    let file = match kind {
        RobotKind::Mobile(m) => m.max_accel,
        RobotKind::Legged(l) => l.max_accel,
        RobotKind::Drone(d) => d.max_accel,
        RobotKind::Arm(_) => MAX_ACCEL,
    };
    [file.min(MAX_ACCEL), MAX_TURN_ACCEL]
}

/// `command` as it may go to the robot: a velocity within `most`, each way,
/// or standing still if a part of it is not a number, or without limits.
/// Other commands go as they are.
fn kept(command: Command, most: Option<limits::Limits>) -> Command {
    let Command::Velocity(twist) = command else {
        return command;
    };
    let mut parts = twist.linear.iter().chain(&twist.angular);
    let numbers = parts.all(|v| v.is_finite());
    let twist = match most {
        Some(most) if numbers => most.clamp(&twist),
        _ => Twist::default(),
    };
    Command::Velocity(twist)
}

/// The share of its full speed that a robot may go within the limits
/// `slow`, when its full limits are `full`: of its speed ahead, from 0 to 1.
fn share_of(slow: Option<limits::Limits>, full: Option<limits::Limits>) -> f64 {
    match (slow, full) {
        (Some(s), Some(f)) if f.ahead > 0.0 => (s.ahead / f.ahead).min(1.0),
        _ => 1.0,
    }
}

/// What is sent while Nav2 drives: Nav2 sends the velocities, except for
/// those by hand, which come later, and one stop after them. The commands
/// for an arm that the robot carries still go.
fn with_nav2(command: Option<Command>, moving: bool, carries_arm: bool) -> Option<Command> {
    match command {
        Some(arm) if carries_arm && !matches!(arm, Command::Velocity(_)) => Some(arm),
        _ => moving.then_some(Command::Velocity(Twist::default())),
    }
}

/// What arrived, to be shown, or why it cannot be.
fn shown<T>(arrived: anyhow::Result<T>) -> Result<Arc<T>, String> {
    arrived.map(Arc::new).map_err(|e| format!("{e:#}"))
}

/// What a real robot does for `step`: a `Step::Body` with the name of a pose
/// of the arm, its own or one it carries, as `has_pose` tells, is a
/// `Step::Pose` to it. The body itself is never moved: its pose is only
/// shown in the simulation.
fn for_real(step: Step, has_pose: impl Fn(&str) -> bool) -> Step {
    match step {
        Step::Body(name) if has_pose(name.as_str()) => Step::Pose(name),
        _ => step,
    }
}

/// Whether a walking robot told to sit if `sit`, or else to stand, has done
/// so `waited` seconds later. `reported`: whether it says it sits, if its
/// connection tells. Err: why the step failed.
fn posture_reached(sit: bool, reported: Option<bool>, waited: f64) -> Result<bool, String> {
    match reported {
        None => Ok(waited >= POSTURE_TIME),
        Some(sits) if sits == sit => Ok(true),
        Some(_) if waited >= POSTURE_TIMEOUT => Err(format!(
            "The robot did not report that it {} within {POSTURE_TIMEOUT} s, so its mission \
             was ended.",
            if sit { "sat down" } else { "stood up" }
        )),
        Some(_) => Ok(false),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn costmaps_and_poses_move_into_the_scene() {
        // The robot's map frame lies 10 m along the scene's x.
        let frame = Frame::standing_at([10.0, 0.0, 0.0], &Pose::at([0.0; 3]));
        let mut grid = OccupancyGrid::default();
        grid.info.resolution = 0.5;
        (grid.info.width, grid.info.height) = (2, 2);
        grid.info.origin = Pose::at([1.0, 0.0, 0.0]);
        grid.data = vec![0, 100, -1, 50];
        let costmap = Costmap::from_grid(&grid, frame);
        assert_eq!(costmap.cells.len(), 2);
        let ([x, y], cost) = costmap.cells[0];
        assert!(
            (x - 11.75).abs() < 1e-9 && (y - 0.25).abs() < 1e-9,
            "{x} {y}"
        );
        assert_eq!(cost, 100);
        let back = frame.back([12.0, 1.0, 0.5]);
        assert!((back.position[0] - 2.0).abs() < 1e-9 && (back.yaw() - 0.5).abs() < 1e-9);
    }

    #[test]
    fn steps_go_to_whoever_moves_that_part() {
        let pose = Pose::at([1.0, 0.0, 0.5]);
        let (go, line) = (Step::Go(pose), Step::Line(pose));
        let roles = |nav2, moveit, carries_arm| Roles {
            nav2,
            moveit,
            carries_arm,
        };
        // A wheeled robot that carries an arm: Nav2 drives the base, and
        // MoveIt or the app moves the arm.
        let both = roles(true, true, true);
        assert_eq!(both.mover(&go), Some(Mover::Nav2));
        assert_eq!(both.mover(&line), Some(Mover::MoveIt(true)));
        let app = roles(false, false, true);
        assert_eq!(app.mover(&go), Some(Mover::App));
        assert_eq!(app.mover(&line), Some(Mover::App));
        assert_eq!(roles(false, true, true).mover(&go), Some(Mover::App));
        assert_eq!(roles(true, false, true).mover(&line), Some(Mover::App));
        // As before for the others.
        assert_eq!(roles(true, false, false).mover(&line), Some(Mover::Nav2));
        let moveit = roles(false, true, false);
        assert_eq!(moveit.mover(&go), Some(Mover::MoveIt(false)));
        assert_eq!(roles(false, false, false).mover(&Step::Grip(true)), None);
        // Poses go to MoveIt if it moves the arm, and never to Nav2.
        let up = Step::Pose(Words::new("up").unwrap());
        let by_moveit = Some(Mover::MoveIt(false));
        assert_eq!(roles(true, true, true).mover(&up), by_moveit);
        assert_eq!(roles(true, false, true).mover(&up), Some(Mover::App));
        for step in [Step::Sit, Step::Stand, Step::Photo(Cameras::all())] {
            assert_eq!(roles(true, true, true).mover(&step), None);
        }
        // Neither the app nor Nav2 takes a real robot to a thing, nor moves
        // its joints to a body pose.
        let printer = Words::new("printer").unwrap();
        for step in [Step::Approach(printer, 1.0), Step::Body(printer)] {
            assert_eq!(roles(true, true, true).mover(&step), None);
        }
    }

    #[test]
    fn a_body_pose_moves_a_real_arm_with_a_pose_of_its_name() {
        let up = Words::new("up").unwrap();
        let wave = Words::new("wave").unwrap();
        let arm_has = |name: &str| name == "up";
        assert_eq!(for_real(Step::Body(up), arm_has), Step::Pose(up));
        // The body alone is never moved: the step stays, for its notice.
        assert_eq!(for_real(Step::Body(wave), arm_has), Step::Body(wave));
        assert_eq!(for_real(Step::Body(up), |_| false), Step::Body(up));
        assert_eq!(for_real(Step::Sit, arm_has), Step::Sit);
    }

    #[test]
    fn a_robot_that_tells_its_posture_is_waited_for() {
        // Without a word from the robot, it just waits a moment.
        assert_eq!(posture_reached(true, None, 1.0), Ok(false));
        assert_eq!(posture_reached(true, None, POSTURE_TIME), Ok(true));
        // With one, until it says so, also before the moment is over.
        assert_eq!(posture_reached(true, Some(true), 0.1), Ok(true));
        assert_eq!(posture_reached(false, Some(false), 0.1), Ok(true));
        assert_eq!(posture_reached(true, Some(false), POSTURE_TIME), Ok(false));
        // And not for ever.
        let late = posture_reached(false, Some(true), POSTURE_TIMEOUT);
        assert!(late.is_err_and(|why| why.contains("stood up within 10 s")));
    }

    #[test]
    fn a_velocity_does_not_drive_into_what_is_ahead_or_behind() {
        let outline = Outline {
            front: 0.35,
            side: 0.25,
            lidar: [0.1, 0.0],
        };
        // A ray straight ahead, one to the left, and one straight back, from
        // the lidar.
        let scan = |to_front: f32, to_back: f32| robo_msgs::LaserScan {
            angle_increment: std::f32::consts::FRAC_PI_2,
            angle_max: std::f32::consts::PI,
            range_min: 0.05,
            range_max: 10.0,
            ranges: vec![to_front, 0.1, to_back],
            ..Default::default()
        };
        // What is beside the robot, within its outline, does not count.
        let [front, back] = outline.room(&scan(1.0, 1.0));
        assert!((front - 0.75).abs() < 1e-6 && (back - 0.55).abs() < 1e-6);
        let open = outline.room(&scan(f32::INFINITY, f32::INFINITY));
        assert_eq!(open, [f64::INFINITY; 2]);
        let forward = Twist {
            linear: [0.5, 0.0, 0.0],
            angular: [0.0, 0.0, 0.4],
        };
        let far = f64::INFINITY;
        assert_eq!(ahead(forward, [0.75, 0.0]), (forward, None));
        let (slower, blocked) = ahead(forward, [0.525, far]);
        assert!((slower.linear[0] - 0.25).abs() < 1e-9 && blocked.is_none());
        let (stopped, blocked) = ahead(forward, [0.2, far]);
        assert_eq!(stopped.linear[0], 0.0);
        assert_eq!(stopped.angular[2], 0.4);
        assert_eq!(blocked, Some(BLOCKED));
        // It may back away, unless something is close behind too.
        let back = Twist {
            linear: [-0.5, 0.0, 0.0],
            ..forward
        };
        assert_eq!(ahead(back, [0.0, far]), (back, None));
        let (stopped, blocked) = ahead(back, [far, 0.2]);
        assert_eq!((stopped.linear[0], blocked), (0.0, Some(BLOCKED_BEHIND)));
        // Turning on the spot always works.
        let turn = Twist {
            linear: [0.0; 3],
            ..forward
        };
        assert_eq!(ahead(turn, [0.0; 2]), (turn, None));
    }

    #[test]
    fn a_velocity_speeds_up_gently_and_stops_at_once() {
        let accel = [1.0, 2.0];
        let twist = |x: f64, turn: f64| Twist {
            linear: [x, 0.0, 0.0],
            angular: [0.0, 0.0, turn],
        };
        let full = twist(1.0, 1.0);
        // From standing still to full speed: a quarter of a second later, a
        // quarter of a metre per second faster, and twice that turning.
        let first = smoothed(full, (Twist::default(), 0.0), 0.25, accel);
        assert_eq!(first, twist(0.25, 0.5));
        assert_eq!(smoothed(full, (first, 0.25), 0.5, accel), twist(0.5, 1.0));
        // Stopping and slowing down go at once.
        let stop = Twist::default();
        assert_eq!(smoothed(stop, (full, 0.0), 0.05, accel), stop);
        let slow = twist(0.2, 0.0);
        assert_eq!(smoothed(slow, (full, 0.0), 0.05, accel), slow);
        // Going the other way stops first, then speeds up again.
        let back = twist(-1.0, -1.0);
        let turned = smoothed(back, (full, 0.0), 0.25, accel);
        assert_eq!(turned, twist(-0.25, -0.5));
        // After a long gap, it starts again from standing still.
        let later = smoothed(full, (full, 0.0), 2.0, accel);
        let step = accel.map(|a| a * THINK_EVERY);
        assert_eq!(later, twist(step[0], step[1]));
        // The robot file may only make it speed up more slowly.
        let text = include_str!("../../../robots/amr.toml");
        let amr = RobotConfig::parse(text).unwrap();
        assert_eq!(accel_of(&amr.kind), [0.8, MAX_TURN_ACCEL]);
    }

    #[test]
    fn every_velocity_goes_through_the_filter_in_order() {
        let most = limits::Limits {
            ahead: 1.0,
            turn: 1.0,
            aside: 0.0,
            climb: 0.0,
        };
        let forward = |x: f64| Twist {
            linear: [x, 0.0, 0.0],
            angular: [0.0; 3],
        };
        let (velocity, far, accel) = (Command::Velocity, [f64::INFINITY; 2], [1.0, 2.0]);
        // Driving at 0.5 m/s a quarter of a second ago.
        let sent = (forward(0.5), 0.0);
        // Too fast: kept to the limit, then sped up gently towards it.
        let fast = velocity(forward(3.0));
        let (out, why) = filtered(fast.clone(), Some(most), far, sent, 0.25, accel);
        assert_eq!((out, why), (velocity(forward(0.75)), None));
        // What is not a number stops at once.
        let broken = velocity(forward(f64::NAN));
        let (out, why) = filtered(broken, Some(most), far, sent, 0.25, accel);
        assert_eq!((out, why), (velocity(Twist::default()), None));
        // Something close ahead stops it at once, and says why.
        let close = [0.2, f64::INFINITY];
        let (out, why) = filtered(fast, Some(most), close, sent, 0.25, accel);
        assert_eq!((out, why), (velocity(Twist::default()), Some(BLOCKED)));
        // Other commands go as they are.
        let grip = Command::Gripper(true);
        let (out, why) = filtered(grip.clone(), None, close, sent, 0.25, accel);
        assert_eq!((out, why), (grip, None));
    }

    #[test]
    fn every_velocity_keeps_to_the_limits() {
        let most = limits::Limits {
            ahead: 0.5,
            turn: 1.0,
            aside: 0.0,
            climb: 0.0,
        };
        let fast = Twist {
            linear: [2.0, 0.3, 0.0],
            angular: [0.0, 0.0, -3.0],
        };
        let within = Twist {
            linear: [0.5, 0.0, 0.0],
            angular: [0.0, 0.0, -1.0],
        };
        let velocity = Command::Velocity;
        assert_eq!(kept(velocity(fast), Some(most)), velocity(within));
        // What is not a number stops it altogether, as does having no limits.
        let broken = Twist {
            angular: [0.0, 0.0, f64::NAN],
            ..within
        };
        let still = velocity(Twist::default());
        assert_eq!(kept(velocity(broken), Some(most)), still);
        assert_eq!(kept(velocity(within), None), still);
        let grip = Command::Gripper(true);
        assert_eq!(kept(grip.clone(), None), grip);
        // Nav2 is told the share of the full speed that the app allows.
        let slow = limits::Limits {
            ahead: 0.125,
            ..most
        };
        assert_eq!(share_of(Some(slow), Some(most)), 0.25);
        assert_eq!(share_of(Some(most), None), 1.0);
    }

    #[test]
    fn nav2_lets_the_arms_commands_through() {
        let arm = Some(Command::Gripper(true));
        let stop = Some(Command::Velocity(Twist::default()));
        assert_eq!(with_nav2(arm.clone(), false, true), arm);
        assert_eq!(with_nav2(arm.clone(), true, false), stop);
        let drive = Some(Command::Velocity(Twist {
            linear: [0.5, 0.0, 0.0],
            angular: [0.0; 3],
        }));
        assert_eq!(with_nav2(drive.clone(), true, true), stop);
        assert_eq!(with_nav2(drive, false, true), None);
        assert_eq!(with_nav2(None, false, true), None);
    }

    #[test]
    fn the_origin_moves_to_where_the_robot_stands() {
        let turned = |x: f64, y: f64, yaw: f64| Pose::facing([x, y, 0.1], yaw);
        let frame = Frame::standing_at([-10.0, -6.0, 1.0], &turned(3.0, 4.0, 0.5));
        let here = frame.place(&turned(3.0, 4.0, 0.5));
        assert!((here.position[0] + 10.0).abs() < 1e-9 && (here.position[1] + 6.0).abs() < 1e-9);
        assert!((here.yaw() - 1.0).abs() < 1e-9 && here.position[2] == 0.1);
        // One metre ahead stays one metre ahead.
        let ahead = frame.place(&turned(3.0 + 0.5f64.cos(), 4.0 + 0.5f64.sin(), 0.5));
        assert!((ahead.position[0] + 10.0 - 1f64.cos()).abs() < 1e-9);
        assert!((ahead.position[1] + 6.0 - 1f64.sin()).abs() < 1e-9);
    }
}
