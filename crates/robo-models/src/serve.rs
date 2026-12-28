//! Lets another program run the simulator, or a real robot: one JSON object
//! per line in, one per line out. `python/robosim.py` is made for this.

use crate::library;
use anyhow::{Context, bail, ensure};
use robo_brain::State;
use robo_brain::kinematics::Chain;
use robo_link::{Address, Audio, Driver, Report, Terms};
use robo_msgs::limits::{self, Limits};
use robo_msgs::{
    Camera, Command, JointTrajectory, JointTrajectoryPoint, LaserScan, Pose, RobotConfig,
    RobotKind, SensorKind, Sensors, Step, Time, Twist,
};
use robo_sim::scene::Place;
use robo_sim::{Faults, Runner, STEPS_PER_SECOND, Scene};
use serde::Deserialize;
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::io::{BufRead, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

#[derive(Deserialize)]
#[serde(tag = "do", rename_all = "snake_case", deny_unknown_fields)]
enum Request {
    /// Starts a simulation, instead of the one that runs.
    Start {
        /// A file, a name in the data folder, or a name from the library.
        robot: String,
        /// A file, a name in the data folder, or the text of a scene file.
        scene: String,
        #[serde(default = "one")]
        seed: u64,
        #[serde(default)]
        faults: Faults,
    },
    /// Connects to a real robot, instead of a simulation. It moves only when
    /// it is told to, and stops when no request comes for two seconds.
    Connect {
        /// A file, a name in the data folder, or a name from the library.
        robot: String,
        /// Empty: look on the local network, for robots that can be found there.
        #[serde(default)]
        address: String,
        #[serde(default)]
        namespace: String,
        /// The part of the robot's speed limits to use, up to 1.
        #[serde(default = "slow")]
        speed: f64,
        /// A scene, as for `start`, for its places and the zones to keep out of.
        /// Its positions are those on the robot's map. Empty: none.
        #[serde(default)]
        scene: String,
    },
    Step {
        seconds: f64,
    },
    /// Where to go, or where to move an arm's tool.
    Go {
        to: [f64; 3],
        /// The heading, or none for any.
        heading: Option<f64>,
        /// An arm's tool points straight down.
        #[serde(default)]
        down: bool,
        /// An arm's tool goes along a straight line.
        #[serde(default)]
        straight: bool,
    },
    /// Steers the robot without its brain, until `go` or `stop`.
    Drive {
        linear: [f64; 3],
        turn: f64,
    },
    Joints {
        positions: BTreeMap<String, f64>,
        seconds: f64,
    },
    /// Closes an arm's gripper, or opens it.
    Grip {
        close: bool,
    },
    /// Turns an arm's tool on: closes a gripper, sucks, draws, and so on.
    ToolOn,
    /// Turns an arm's tool off.
    ToolOff,
    /// Fits an arm with another of the tools in its robot file.
    UseTool {
        name: String,
        /// For a real arm with `changer = "manual"`: somebody has changed
        /// the tool by hand.
        #[serde(default)]
        fitted: bool,
    },
    Stop,
    Faults {
        faults: Faults,
    },
    /// Picks a simulated robot up and puts it down up to `far` metres away,
    /// turned. Its odometry does not notice.
    Carry {
        #[serde(default = "two")]
        far: f32,
    },
    /// A camera's picture, in the answer's `picture`: of the one called
    /// `name`, or of the first connected one.
    Look {
        name: Option<String>,
    },
    /// A thermal camera's picture, in the answer's `thermal`, as for `look`.
    Feel {
        name: Option<String>,
    },
    /// Says `text` on a real robot's speaker. The answer's `spoken` tells
    /// whether it was sent there: never in a simulation.
    Say {
        text: String,
    },
    /// What a real robot's microphone hears during `seconds`, in the
    /// answer's `audio` and `rate`. Null in a simulation, and without a
    /// microphone.
    Hear {
        seconds: f64,
    },
    /// Numbers to draw over time, by name, in the app's Graphs window. Without
    /// a window they are only checked.
    Plot {
        values: BTreeMap<String, f64>,
    },
}

fn one() -> u64 {
    1
}

fn slow() -> f64 {
    0.2
}

fn two() -> f32 {
    2.0
}

/// A simulation, or a real robot.
enum Run {
    Sim(Box<Running>),
    Real(Box<Real>),
}

struct Running {
    runner: Runner,
    guest: Guest,
    seen: Sensors,
    touched: bool,
}

/// Serves requests until the input ends.
pub fn serve(data: &Path, input: impl BufRead, mut output: impl Write) -> anyhow::Result<()> {
    let mut running = None;
    for line in input.lines() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        let reply = match answer(&line, data, &mut running) {
            Ok(state) => json!({"ok": true, "state": state}),
            Err(e) => json!({"ok": false, "error": format!("{e:#}")}),
        };
        writeln!(output, "{reply}")?;
        output.flush()?;
    }
    Ok(())
}

fn answer(line: &str, data: &Path, running: &mut Option<Run>) -> anyhow::Result<Value> {
    let request = serde_json::from_str(line).context("not a valid request")?;
    let [look, feel] = asked_cameras(&request);
    let (say, hear) = talks(&request);
    match request {
        Request::Start {
            robot,
            scene,
            seed,
            faults,
        } => {
            let run = Running::start(data, &robot, &scene, seed, faults)?;
            *running = Some(Run::Sim(Box::new(run)));
        }
        Request::Connect {
            robot,
            address,
            namespace,
            speed,
            scene,
        } => {
            // A robot that was connected before stops first.
            *running = None;
            let address = Address {
                connect: Some(address).filter(|a| !a.trim().is_empty()),
                listen: None,
                namespace,
            };
            let scene = (!scene.trim().is_empty())
                .then(|| load_scene(data, &scene))
                .transpose()?;
            let run = Real::connect(data, &robot, &address, speed, scene)?;
            *running = Some(Run::Real(Box::new(run)));
        }
        request => match running.as_mut().context("nothing was started")? {
            Run::Sim(run) => run.answer(request)?,
            Run::Real(run) => run.answer(request)?,
        },
    }
    let run = running.as_ref().context("not started")?;
    let mut state = match run {
        Run::Sim(run) => run.state(),
        Run::Real(run) => run.state(),
    };
    if let Some(name) = look {
        state["picture"] = match run {
            Run::Sim(run) => run.guest.picture(&run.runner, name.as_deref())?,
            Run::Real(run) => run.picture(name.as_deref())?,
        };
    }
    if let Some(name) = feel {
        state["thermal"] = match run {
            Run::Sim(run) => run.guest.thermal(&run.runner, name.as_deref())?,
            Run::Real(run) => run.thermal(name.as_deref())?,
        };
    }
    if say {
        let spoken = match run {
            Run::Sim(_) => false,
            Run::Real(run) => run.report.speaker && run.error.is_none(),
        };
        state["spoken"] = json!(spoken);
    }
    if hear {
        let [audio, rate] = match run {
            Run::Sim(_) => sound(None),
            Run::Real(run) => sound(run.heard.as_ref()),
        };
        state["audio"] = audio;
        state["rate"] = rate;
    }
    Ok(state)
}

/// The camera that `look` asks for and the thermal camera that `feel` asks
/// for: None if it asks for neither, and Some(None) for the first.
fn asked_cameras(request: &Request) -> [Option<Option<String>>; 2] {
    match request {
        Request::Look { name } => [Some(name.clone()), None],
        Request::Feel { name } => [None, Some(name.clone())],
        _ => [None, None],
    }
}

/// Whether a request is `say`, and whether it is `hear`.
fn talks(request: &Request) -> (bool, bool) {
    let say = matches!(request, Request::Say { .. });
    (say, matches!(request, Request::Hear { .. }))
}

/// What a program gets of a microphone's sound: 16-bit samples with the low
/// byte first, in base64, and how many come per second. Null if none came.
fn sound(audio: Option<&Audio>) -> [Value; 2] {
    match audio {
        Some(a) => {
            let bytes: Vec<u8> = a.samples.iter().flat_map(|s| s.to_le_bytes()).collect();
            [json!(base64(&bytes)), json!(a.rate)]
        }
        None => [Value::Null, json!(Audio::RATE)],
    }
}

/// The longest that `hear` listens, in seconds.
const MOST_HEARD: f64 = 60.0;

/// How many values a program can plot, and how long their names can be.
const MOST_PLOTTED: usize = 12;
const LONGEST_PLOTTED: usize = 40;

fn check_hearing(seconds: f64) -> anyhow::Result<()> {
    ensure!(
        (0.0..=MOST_HEARD).contains(&seconds),
        "seconds must be between 0 and {MOST_HEARD}"
    );
    Ok(())
}

/// Checks the values that a program plots.
fn check_plot(values: &BTreeMap<String, f64>) -> anyhow::Result<()> {
    ensure!(!values.is_empty(), "no values given");
    for (name, value) in values {
        ensure!(
            !name.trim().is_empty() && name.chars().count() <= LONGEST_PLOTTED,
            "a name must have 1 to {LONGEST_PLOTTED} letters"
        );
        ensure!(value.is_finite(), "{name} is not a number");
    }
    Ok(())
}

/// What a program gets of a camera's picture: the colour of every pixel, and
/// how far it is in millimetres if that is known, both in base64; and the
/// camera, as the robot file puts it.
fn picture(size: [usize; 2], rgba: &[u8], depth: Option<&[f32]>, camera: &Camera) -> Value {
    let [width, height] = size;
    json!({
        "width": width,
        "height": height,
        "rgb": base64(&rgb(rgba)),
        "depth": depth.map(|d| base64(&millimetres(d))),
        "fov": camera.fov,
        "position": camera.position,
        "tilt": camera.tilt,
        "yaw": camera.yaw,
        "name": camera.name,
        "things": [],
    })
}

/// The robot's thermal camera, or one in the place of its camera.
fn thermal_camera(robot: &RobotConfig) -> Camera {
    (robot.thermal().cloned()).unwrap_or_else(|| robot.camera().0)
}

/// The camera of `all` called `name`, or without a name `usual`: the first
/// connected one, or one in its place. And whether it is that one.
fn pick(
    all: &[Camera],
    usual: Camera,
    kind: &str,
    name: Option<&str>,
) -> anyhow::Result<(Camera, bool)> {
    let Some(name) = name else {
        ensure!(
            all.is_empty() || all.iter().any(|c| c.connected),
            "none of the robot's {kind}s is connected"
        );
        return Ok((usual, true));
    };
    let Some(camera) = all.iter().find(|c| c.name == name) else {
        let names: Vec<&str> = all.iter().map(|c| c.name.as_str()).collect();
        let has = match names.is_empty() {
            true => format!("its file has no {kind}"),
            false => format!("its {kind}s are {}", names.join(", ")),
        };
        bail!("the robot has no {kind} called '{name}'; {has}")
    };
    ensure!(camera.connected, "the {kind} '{name}' is not connected");
    Ok((camera.clone(), camera.name == usual.name))
}

const NO_PICTURE: &str = "no picture came from the camera, whose topic is camera in [topics]";

const NO_THERMAL: &str =
    "no picture came from the thermal camera, whose topic is thermal in [topics]";

/// The colours of pixels, without their opacity.
fn rgb(rgba: &[u8]) -> Vec<u8> {
    let (pixels, _) = rgba.as_chunks::<4>();
    pixels
        .iter()
        .flat_map(|[r, g, b, _]| [*r, *g, *b])
        .collect()
}

/// Distances in metres as millimetres, two bytes each with the low one first,
/// as depth cameras send them.
fn millimetres(metres: &[f32]) -> Vec<u8> {
    let mm = |m: f32| (m * 1000.0).round().clamp(0.0, 65535.0) as u16;
    metres.iter().flat_map(|m| mm(*m).to_le_bytes()).collect()
}

/// Bytes as text that JSON can carry.
fn base64(bytes: &[u8]) -> String {
    const ABC: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for three in bytes.chunks(3) {
        let mut n = 0u32;
        for (i, b) in three.iter().enumerate() {
            n |= u32::from(*b) << (16 - 8 * i);
        }
        for i in 0..4 {
            let c = if i <= three.len() {
                ABC[((n >> (18 - 6 * i)) & 63) as usize]
            } else {
                b'='
            };
            out.push(char::from(c));
        }
    }
    out
}

/// What a program's `drive` asks for, within the robot's speed limits, and a
/// note for the answer if it asked for more.
fn drive(
    robot: &RobotConfig,
    linear: [f64; 3],
    turn: f64,
) -> anyhow::Result<(Twist, Option<String>)> {
    let limits = limits::of(&robot.kind).context("arms cannot drive")?;
    ensure!(
        linear.iter().chain([&turn]).all(|v| v.is_finite()),
        "the speed is not a number"
    );
    let asked = Twist {
        linear,
        angular: [0.0, 0.0, turn],
    };
    let given = limits.clamp(&asked);
    Ok((given, (given != asked).then(|| limited(&limits))))
}

/// Tells the robot's speed limits, for a `drive` that asked for more.
fn limited(l: &Limits) -> String {
    let [ahead, aside, climb, turn] = [l.ahead, l.aside, l.climb, l.turn].map(round);
    format!(
        "the speed was limited to the robot's: up to {ahead} m/s ahead, {aside} m/s sideways, \
         {climb} m/s up and down, and {turn} rad/s turning"
    )
}

/// Where to go, as the brain takes it.
fn goal(to: [f64; 3], heading: Option<f64>, down: bool) -> anyhow::Result<Pose> {
    ensure!(to.iter().all(|v| v.is_finite()), "the goal is not a number");
    let mut goal = Pose::at(to);
    if down {
        goal.orientation = [0.0, 1.0, 0.0, 0.0];
    } else if let Some(h) = heading {
        goal.orientation = robo_msgs::yaw_rotation(h);
    }
    Ok(goal)
}

fn status(state: State, manual: bool) -> &'static str {
    match state {
        _ if manual => "driving",
        State::Idle => "idle",
        State::Moving => "moving",
        State::Reached => "reached",
        State::Blocked => "blocked",
        State::NoSensors => "no sensors",
        State::Locating => "locating",
    }
}

fn round(v: f64) -> f64 {
    (v * 1e6).round() / 1e6
}

/// What the sensors measured last: odometry, laser, joints, where an arm's
/// tool is, and the IMU.
/// A laser scan as a program gets it.
fn scan_value(s: &LaserScan) -> Value {
    // JSON knows neither infinity nor NaN.
    let ranges: Vec<Value> = (s.ranges.iter())
        .map(|r| match r {
            r if r.is_nan() => Value::Null,
            r if r.is_infinite() => json!(-1),
            r => json!((f64::from(*r) * 1e4).round() / 1e4),
        })
        .collect();
    json!({
        "time": s.header.stamp.secs(),
        "start": s.angle_min,
        "step": s.angle_increment,
        "ranges": ranges,
    })
}

/// Tells a program the robot's sensors: in `sensors`, each one's kind, name
/// and whether it is connected; in `scans`, the newest scan of each 2D
/// lidar by name; and in `ranges`, each range sensor's name too.
fn add_sensors(robot: &RobotConfig, seen: &Sensors, state: &mut Value) {
    let all = robot.sensors();
    let listed: Vec<Value> = (all.iter())
        .map(|s| json!({"kind": s.kind.key(), "name": s.name, "connected": s.connected}))
        .collect();
    state["sensors"] = json!(listed);
    let mut scans: BTreeMap<String, Value> = (seen.scans.iter())
        .map(|(name, scan)| (name.clone(), scan_value(scan)))
        .collect();
    if let (Some(lidar), Some(scan)) = (robot.lidar(), &seen.scan) {
        scans.insert(lidar.name.clone(), scan_value(scan));
    }
    state["scans"] = json!(scans);
    // The readings are of the connected ones, in the file's order.
    let ranges = (all.iter()).filter(|s| s.kind == SensorKind::Range && s.connected);
    if let Some(readings) = state["ranges"].as_array_mut() {
        for (reading, sensor) in readings.iter_mut().zip(ranges) {
            reading["name"] = json!(sensor.name);
        }
    }
}

fn readings(seen: &Sensors, chain: Option<&Chain>) -> [Value; 6] {
    let odom = seen.odom.as_ref().map(|o| {
        json!({
            "position": o.pose.position.map(round),
            "heading": round(o.pose.yaw()),
            "linear": o.twist.linear.map(round),
            "turn": round(o.twist.angular[2]),
        })
    });
    let scan = seen.scan.as_ref().map(scan_value);
    let joints = seen.joints.as_ref().map(|j| {
        let all = j.name.iter().zip(&j.position);
        all.map(|(n, q)| (n.clone(), round(*q)))
            .collect::<BTreeMap<_, _>>()
    });
    let tool = (chain.zip(seen.joints.as_ref())).and_then(|(chain, j)| {
        let q = j.positions_of(chain.limits.iter().map(|l| l.name.as_str()))?;
        let at: [f64; 3] = chain.tool(&q).translation.vector.into();
        Some(at.map(round))
    });
    let imu = seen.imu.as_ref().map(|i| {
        json!({
            "turn": i.angular_velocity.map(round),
            "accel": i.linear_acceleration.map(round),
        })
    });
    // In the order of the robot file's range sensors.
    let ranges: Vec<Value> = (seen.ranges.iter())
        .map(|r| {
            let range = match r.range {
                d if d.is_nan() => Value::Null,
                d if d.is_infinite() => json!(-1),
                d => json!(round(f64::from(d))),
            };
            json!({
                "range": range,
                "min": round(f64::from(r.min_range)),
                "max": round(f64::from(r.max_range)),
                "fov": round(f64::from(r.field_of_view)),
            })
        })
        .collect();
    let ranges = json!(ranges);
    [
        json!(odom),
        json!(scan),
        json!(joints),
        json!(tool),
        json!(imu),
        ranges,
    ]
}

impl Running {
    fn start(
        data: &Path,
        robot: &str,
        scene: &str,
        seed: u64,
        faults: Faults,
    ) -> anyhow::Result<Self> {
        faults.check()?;
        let robot = RobotConfig::load(find_robot(data, robot)?)?;
        let scene = load_scene(data, scene)?;
        let mut runner = Runner::new(&robot, &scene)?;
        runner.sim.set_seed(seed);
        runner.sim.set_faults(faults);
        let mut run = Self {
            runner,
            guest: Guest::new(robot, scene)?,
            seen: Sensors::default(),
            touched: false,
        };
        // Until every sensor has reported once.
        run.step(0.1 + faults.delay)?;
        Ok(run)
    }

    fn step(&mut self, seconds: f64) -> anyhow::Result<()> {
        self.touched = simulate(&mut self.runner, &mut self.seen, seconds)?;
        Ok(())
    }

    fn answer(&mut self, request: Request) -> anyhow::Result<()> {
        if let Some(seconds) = self.guest.act(&mut self.runner, &mut self.seen, request)? {
            self.step(seconds)?;
        }
        Ok(())
    }

    fn state(&self) -> Value {
        self.guest.state(&self.runner, &self.seen, self.touched)
    }
}

/// A scene file, a name in the data folder, or the text of a scene.
fn load_scene(data: &Path, scene: &str) -> anyhow::Result<Scene> {
    if scene.contains('\n') {
        return Scene::parse(scene).context("in the scene");
    }
    let file = find(&data.join("scenes"), scene)
        .with_context(|| format!("there is no scene '{scene}' in {}", data.display()))?;
    Scene::load(file)
}

/// Simulates `seconds`, and keeps what the sensors measure in `seen`. Returns
/// whether the robot touched an obstacle meanwhile.
fn simulate(runner: &mut Runner, seen: &mut Sensors, seconds: f64) -> anyhow::Result<bool> {
    let steps = (seconds * f64::from(STEPS_PER_SECOND)).round().max(1.0) as u64;
    let mut touched = false;
    for _ in 0..steps {
        if let Some(new) = runner.step()? {
            seen.update(new);
        }
        touched |= runner.sim.robot_touches_obstacle();
    }
    Ok(touched)
}

/// What to do with a line from a program.
pub enum Answer {
    /// Send this line back.
    Now(String),
    /// Let the simulation run this many seconds, then send what
    /// [`Guest::reply`] gives.
    After(f64),
}

fn done(state: Value) -> String {
    json!({"ok": true, "state": state}).to_string()
}

fn failed(error: &anyhow::Error) -> String {
    json!({"ok": false, "error": format!("{error:#}")}).to_string()
}

/// Answers a program, such as one with `python/robosim.py`, with a
/// simulation that the caller owns and runs, as the app does with the one
/// that it shows.
pub struct Guest {
    robot: RobotConfig,
    /// Where there is room to put a carried robot down.
    scene: Scene,
    chain: Option<Chain>,
    /// The newest value of everything that the program plotted.
    plotted: BTreeMap<String, f64>,
    /// Whether it plotted something since [`Guest::take_plots`].
    fresh: bool,
    /// For the answer to the last request, such as that `drive` was limited.
    note: Option<String>,
}

impl Guest {
    pub fn new(robot: RobotConfig, scene: Scene) -> anyhow::Result<Self> {
        let chain = match &robot.kind {
            RobotKind::Arm(a) => Some(Chain::of(a)?),
            _ => None,
        };
        Ok(Self {
            robot,
            scene,
            chain,
            plotted: BTreeMap::new(),
            fresh: false,
            note: None,
        })
    }

    /// Answers one line of the program. `seen` is what the sensors measured
    /// last.
    pub fn answer(&mut self, runner: &mut Runner, seen: &mut Sensors, line: &str) -> Answer {
        (self.respond(runner, seen, line)).unwrap_or_else(|e| Answer::Now(failed(&e)))
    }

    /// The answer once the simulation ran as long as [`Answer::After`] said.
    pub fn reply(&self, runner: &Runner, seen: &Sensors) -> String {
        done(self.state(runner, seen, runner.sim.robot_touches_obstacle()))
    }

    fn respond(
        &mut self,
        runner: &mut Runner,
        seen: &mut Sensors,
        line: &str,
    ) -> anyhow::Result<Answer> {
        let request = serde_json::from_str(line).context("not a valid request")?;
        let [look, feel] = asked_cameras(&request);
        let (say, hear) = talks(&request);
        if let Some(seconds) = self.act(runner, seen, request)? {
            return Ok(Answer::After(seconds));
        }
        let mut state = self.state(runner, seen, runner.sim.robot_touches_obstacle());
        if let Some(name) = look {
            state["picture"] = self.picture(runner, name.as_deref())?;
        }
        if let Some(name) = feel {
            state["thermal"] = self.thermal(runner, name.as_deref())?;
        }
        // A simulated robot has no speaker and hears nothing.
        if say {
            state["spoken"] = json!(false);
        }
        if hear {
            let [audio, rate] = sound(None);
            state["audio"] = audio;
            state["rate"] = rate;
        }
        Ok(Answer::Now(done(state)))
    }

    /// Does what the program asks. Returns how long to simulate before the
    /// answer, if it asked for that.
    fn act(
        &mut self,
        runner: &mut Runner,
        seen: &mut Sensors,
        request: Request,
    ) -> anyhow::Result<Option<f64>> {
        self.note = None;
        match request {
            // The simulation runs already.
            Request::Start { .. } => {}
            Request::Connect { .. } => {
                bail!("this runs in the app's simulation; run the program itself with --real")
            }
            Request::Step { seconds } => {
                ensure!(
                    (0.0..=3600.0).contains(&seconds),
                    "seconds must be between 0 and 3600"
                );
                return Ok(Some(seconds));
            }
            Request::Go {
                to,
                heading,
                down,
                straight,
            } => {
                let goal = goal(to, heading, down)?;
                runner.manual = None;
                if straight {
                    runner.brain.set_line(goal);
                } else {
                    runner.brain.set_goal(goal);
                }
            }
            Request::Drive { linear, turn } => {
                // As a real robot is limited.
                let (twist, note) = drive(&self.robot, linear, turn)?;
                runner.brain.cancel();
                runner.manual = Some(twist);
                self.note = note;
            }
            Request::Joints { positions, seconds } => {
                self.move_joints(runner, seen, positions, seconds)?
            }
            Request::Grip { close } => {
                ensure!(self.chain.is_some(), "only arms have a gripper");
                runner.brain.grip(close);
            }
            Request::ToolOn => {
                ensure!(self.chain.is_some(), "only arms have tools");
                runner.brain.grip(true);
            }
            Request::ToolOff => {
                ensure!(self.chain.is_some(), "only arms have tools");
                runner.brain.grip(false);
            }
            Request::UseTool { name, .. } => {
                let tool = tool_of(&self.robot, &name)?;
                if let Some(chain) = &mut self.chain {
                    chain.set_tool(&tool);
                }
                runner.brain.use_tool(robo_msgs::ToolName::new(&name)?);
            }
            Request::Stop => {
                runner.manual = None;
                runner.brain.cancel();
            }
            Request::Faults { faults } => {
                faults.check()?;
                runner.sim.set_faults(faults);
            }
            Request::Carry { far } => {
                ensure!(self.chain.is_none(), "arms stand where they are fixed");
                ensure!(
                    (0.0..=20.0).contains(&far),
                    "far must be between 0 and 20 m"
                );
                runner.carry_now(&self.scene, far);
            }
            Request::Hear { seconds } => check_hearing(seconds)?,
            Request::Plot { values } => self.plot(values)?,
            Request::Look { .. } | Request::Feel { .. } | Request::Say { .. } => {}
        }
        Ok(None)
    }

    /// Keeps the values that the program plots, for [`Guest::take_plots`].
    fn plot(&mut self, values: BTreeMap<String, f64>) -> anyhow::Result<()> {
        check_plot(&values)?;
        let mut all = self.plotted.clone();
        all.extend(values);
        ensure!(
            all.len() <= MOST_PLOTTED,
            "a program can plot up to {MOST_PLOTTED} values"
        );
        self.plotted = all;
        self.fresh = true;
        Ok(())
    }

    /// The newest value of everything that the program plotted, by name, if
    /// it plotted something since the last call. The app draws them.
    pub fn take_plots(&mut self) -> Option<Vec<(String, f64)>> {
        if !std::mem::take(&mut self.fresh) {
            return None;
        }
        let values = (self.plotted.iter())
            .map(|(name, value)| (name.clone(), *value))
            .collect();
        Some(values)
    }

    /// What the camera called `name`, or the first, sees, with the scene's
    /// named things in it.
    fn picture(&self, runner: &Runner, name: Option<&str>) -> anyhow::Result<Value> {
        let robot = &self.robot;
        let (camera, _) = pick(robot.cameras(), robot.camera().0, "camera", name)?;
        let look = runner.sim.look(&camera);
        let size = [look.width, look.height];
        // A colour camera, such as a webcam, measures no depth.
        let depth = camera.depth.then_some(look.depth.as_slice());
        let mut out = picture(size, &look.rgba, depth, &camera);
        let things: Vec<Value> = (look.things.iter())
            .map(|t| json!({"name": t.name, "area": t.area, "pixels": t.pixels}))
            .collect();
        out["things"] = json!(things);
        // From a webcam or a ROS 2 topic, in the place of the simulated one.
        if runner.sim.is_live(&camera) {
            out["live"] = json!(true);
        }
        Ok(out)
    }

    /// What the thermal camera called `name`, or the first, feels: how warm
    /// each pixel is, in °C, and a picture that is white where it is warm.
    fn thermal(&self, runner: &Runner, name: Option<&str>) -> anyhow::Result<Value> {
        let usual = thermal_camera(&self.robot);
        let (camera, _) = pick(self.robot.thermals(), usual, "thermal camera", name)?;
        let heat = runner.sim.feel(&camera);
        let grey = |c: f32| ((c - 15.0) / 22.0 * 255.0).clamp(0.0, 255.0) as u8;
        let rgba: Vec<u8> = (heat.celsius.iter())
            .flat_map(|c| [grey(*c), grey(*c), grey(*c), 255])
            .collect();
        let mut out = picture([heat.width, heat.height], &rgba, None, &camera);
        let celsius: Vec<f64> = (heat.celsius.iter())
            .map(|c| (f64::from(*c) * 10.0).round() / 10.0)
            .collect();
        out["celsius"] = json!(celsius);
        Ok(out)
    }

    fn move_joints(
        &self,
        runner: &mut Runner,
        seen: &mut Sensors,
        to: BTreeMap<String, f64>,
        seconds: f64,
    ) -> anyhow::Result<()> {
        let chain = self.chain.as_ref().context("this robot is not an arm")?;
        ensure!(!to.is_empty(), "no joints given");
        ensure!(
            (0.01..=3600.0).contains(&seconds),
            "seconds must be between 0.01 and 3600"
        );
        for (name, q) in &to {
            let Some(limit) = chain.limits.iter().find(|l| l.name == *name) else {
                let names: Vec<_> = chain.limits.iter().map(|l| l.name.as_str()).collect();
                bail!("there is no joint '{name}', only {}", names.join(", "));
            };
            ensure!(
                (limit.min..=limit.max).contains(q),
                "{name} must be between {:.3} and {:.3} rad",
                limit.min,
                limit.max
            );
        }
        if runner.brain.state() == State::Moving {
            // Its own command to stop would come after this one.
            runner.brain.cancel();
            simulate(runner, seen, 0.05)?;
        }
        let (joint_names, positions) = to.into_iter().unzip();
        let trajectory = JointTrajectory {
            joint_names,
            points: vec![JointTrajectoryPoint {
                positions,
                time_from_start: Time::from_secs(seconds),
                ..Default::default()
            }],
            ..Default::default()
        };
        runner.sim.command(&Command::Trajectory(trajectory))
    }

    fn state(&self, runner: &Runner, seen: &Sensors, touched: bool) -> Value {
        let truth = runner.sim.truth();
        let [odom, scan, joints, tool, imu, ranges] = readings(seen, self.chain.as_ref());
        let estimate = (runner.brain.pose())
            .map(|p| json!({"position": p.position.map(round), "heading": round(p.yaw())}));
        let mut state = json!({
            "robot": self.robot.name,
            "real": false,
            "time": runner.sim.time(),
            "status": status(runner.brain.state(), runner.manual.is_some()),
            "reason": runner.brain.reason(),
            "position": truth.pose.position.map(round),
            "heading": round(truth.pose.yaw()),
            "estimate": estimate,
            "odom": odom,
            "scan": scan,
            "joints": joints,
            "tool": tool,
            "imu": imu,
            "ranges": ranges,
            "touching": touched,
            "places": self.scene.places,
        });
        add_sensors(&self.robot, seen, &mut state);
        add_tools(&self.robot, runner.brain.tool(), &mut state);
        if let Some(note) = runner.sim.tool().and_then(|t| t.note) {
            state["tool_note"] = json!(note);
        }
        if let Some(note) = &self.note {
            state["note"] = json!(note);
        }
        state
    }
}

/// A real robot, which its brain drives on a thread of its own.
struct Real {
    driver: Driver,
    robot: RobotConfig,
    /// With the speed limits to keep.
    slow: RobotConfig,
    chain: Option<Chain>,
    /// Whether the robot may move: from the first command that moves it.
    driving: bool,
    manual: Option<Twist>,
    seen: Sensors,
    report: Report,
    /// What the microphone heard: since `hear` began, or the last minute.
    heard: Option<Audio>,
    /// The last thing that went wrong, until the next request.
    error: Option<String>,
    /// For the answer to the last request, such as that `drive` was limited.
    note: Option<String>,
    start: Instant,
    /// The scene's, if one was given.
    places: Vec<Place>,
    keep_out: Vec<[f64; 4]>,
}

impl Real {
    fn connect(
        data: &Path,
        robot: &str,
        address: &Address,
        speed: f64,
        scene: Option<Scene>,
    ) -> anyhow::Result<Self> {
        let (keep_out, places) = scene.map(|s| (s.keep_out(), s.places)).unwrap_or_default();
        ensure!(
            speed > 0.0 && speed <= 1.0,
            "speed must be above 0 and at most 1"
        );
        let robot = RobotConfig::load(find_robot(data, robot)?)?;
        let mut slow = robot.clone();
        slow.slow_down(speed);
        let chain = match &robot.kind {
            RobotKind::Arm(a) => Some(Chain::of(a)?),
            _ => None,
        };
        let mut real = Self {
            driver: Driver::listen(&robot, address, None)?,
            robot,
            slow,
            chain,
            driving: false,
            manual: None,
            seen: Sensors::default(),
            report: Report::default(),
            heard: None,
            error: None,
            note: None,
            start: Instant::now(),
            places,
            keep_out,
        };
        // Until the robot has said something.
        for _ in 0..100 {
            real.wait(0.1);
            if real.report.silence.is_some() {
                return Ok(real);
            }
        }
        let place = address.connect.as_deref().unwrap_or("the local network");
        bail!("nothing was heard from the robot at {place} in 10 seconds")
    }

    /// Lets this much time pass, and keeps the robot from stopping by itself.
    fn wait(&mut self, seconds: f64) {
        let end = Instant::now() + Duration::from_secs_f64(seconds);
        loop {
            if let Some(twist) = self.manual {
                self.driver.manual(twist);
            }
            let mut report = self.driver.poll();
            self.seen.update(std::mem::take(&mut report.sensors));
            self.error = report.error.take().or(self.error.take());
            if let Some(sound) = report.sound.take() {
                Audio::gather(&mut self.heard, sound);
            }
            self.report = report;
            let left = end.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return;
            }
            std::thread::sleep(left.min(Duration::from_millis(50)));
        }
    }

    /// The robot gets commands from the first request that moves it on.
    fn allow_moving(&mut self) {
        if !self.driving {
            self.driver.drive(Terms {
                cfg: self.slow.clone(),
                obstacles: Vec::new(),
                keep_out: self.keep_out.clone(),
                stands_at: None,
                map: None,
                find: false,
            });
            self.driving = true;
        }
    }

    fn answer(&mut self, request: Request) -> anyhow::Result<()> {
        self.error = None;
        self.note = None;
        match request {
            Request::Start { .. } | Request::Connect { .. } => unreachable!("handled before"),
            Request::Step { seconds } => {
                ensure!(
                    (0.0..=3600.0).contains(&seconds),
                    "seconds must be between 0 and 3600"
                );
                self.wait(seconds);
            }
            Request::Go {
                to,
                heading,
                down,
                straight,
            } => {
                let goal = goal(to, heading, down)?;
                self.allow_moving();
                self.manual = None;
                let step = if straight {
                    Step::Line(goal)
                } else {
                    Step::Go(goal)
                };
                self.driver.go(vec![step]);
            }
            Request::Drive { linear, turn } => {
                // The driver keeps to the same limits.
                let (twist, note) = drive(&self.slow, linear, turn)?;
                self.allow_moving();
                self.manual = Some(twist);
                self.note = note;
            }
            Request::Joints { .. } => {
                bail!("a real arm moves its tool with go, so that it avoids obstacles")
            }
            Request::Grip { close } => {
                ensure!(self.chain.is_some(), "only arms have a gripper");
                self.allow_moving();
                self.driver.go_later(Step::Grip(close));
            }
            Request::ToolOn => self.turn_tool(true)?,
            Request::ToolOff => self.turn_tool(false)?,
            Request::UseTool { name, fitted } => {
                let tool = tool_of(&self.robot, &name)?;
                let changer = matches!(&self.robot.kind, RobotKind::Arm(a) if a.changer.is_some());
                ensure!(changer, robo_msgs::NO_CHANGER);
                ensure!(
                    fitted,
                    "fit the {name} by hand first, then say so: robot.use_tool asks for it"
                );
                if let Some(chain) = &mut self.chain {
                    chain.set_tool(&tool);
                }
                self.allow_moving();
                let name = robo_msgs::ToolName::new(&name)?;
                self.driver.go_later(Step::UseTool(name));
            }
            Request::Stop => {
                self.manual = None;
                self.driver.stop();
            }
            Request::Faults { .. } => bail!("only simulated sensors can be made worse"),
            Request::Carry { .. } => bail!("only a simulated robot can be carried away"),
            Request::Look { .. } | Request::Feel { .. } => {}
            Request::Say { text } => {
                if self.report.speaker {
                    self.driver.say(text);
                    // Long enough for the driver to send it, or to fail.
                    self.wait(0.05);
                }
            }
            Request::Hear { seconds } => {
                check_hearing(seconds)?;
                self.heard = None;
                if self.report.microphone {
                    self.wait(seconds);
                }
            }
            // Only the app draws them.
            Request::Plot { values } => check_plot(&values)?,
        }
        // Commands go out at once.
        self.wait(0.0);
        Ok(())
    }

    /// Turns the arm's tool on or off.
    fn turn_tool(&mut self, on: bool) -> anyhow::Result<()> {
        ensure!(self.chain.is_some(), "only arms have tools");
        self.allow_moving();
        self.driver.go_later(Step::Grip(on));
        Ok(())
    }

    /// The camera's newest picture, with the depth camera's if it is as large.
    fn picture(&self, name: Option<&str>) -> anyhow::Result<Value> {
        let robot = &self.robot;
        let (camera, first) = pick(robot.cameras(), robot.camera().0, "camera", name)?;
        let shown = match first {
            true => self.report.picture.as_ref(),
            false => self.report.pictures.get(&camera.name),
        };
        let shown = match shown {
            Some(Ok(p)) => p,
            Some(Err(e)) => bail!("{e}"),
            None if first => bail!(NO_PICTURE),
            None => bail!("no picture came from the camera '{}' yet", camera.name),
        };
        let size = [shown.width, shown.height];
        let depth = match &self.report.depth {
            Some(Ok(d)) if [d.width, d.height] == size && !d.metres.is_empty() => Some(&d.metres),
            _ => None,
        };
        // Only for the first camera, if it measures depth.
        let depth = depth.filter(|_| first && camera.depth);
        let depth = depth.map(|d| d.as_slice());
        Ok(picture(size, &shown.rgba, depth, &camera))
    }

    /// The thermal camera's newest picture. Real thermal cameras send
    /// pictures, in which how warm each pixel is is not known.
    fn thermal(&self, name: Option<&str>) -> anyhow::Result<Value> {
        let usual = thermal_camera(&self.robot);
        let (camera, first) = pick(self.robot.thermals(), usual, "thermal camera", name)?;
        let shown = match first {
            true => self.report.thermal.as_ref(),
            false => self.report.thermals.get(&camera.name),
        };
        let shown = match shown {
            Some(Ok(p)) => p,
            Some(Err(e)) => bail!("{e}"),
            None if first => bail!(NO_THERMAL),
            None => bail!(
                "no picture came from the thermal camera '{}' yet",
                camera.name
            ),
        };
        let size = [shown.width, shown.height];
        let mut out = picture(size, &shown.rgba, None, &camera);
        out["celsius"] = Value::Null;
        Ok(out)
    }

    fn state(&self) -> Value {
        let [odom, scan, joints, tool, imu, ranges] = readings(&self.seen, self.chain.as_ref());
        let view = &self.report.view;
        let estimate = (view.pose.as_ref())
            .map(|p| json!({"position": p.position.map(round), "heading": round(p.yaw())}));
        // The best it knows: its estimate, or else its odometry.
        let known = view.pose.or(self.seen.odom.as_ref().map(|o| o.pose));
        let mut state = json!({
            "robot": self.robot.name,
            "real": true,
            "time": self.start.elapsed().as_secs_f64(),
            "status": status(view.state, self.manual.is_some()),
            "reason": view.reason,
            "position": known.map(|p| p.position.map(round)),
            "heading": known.map(|p| round(p.yaw())),
            "estimate": estimate,
            "odom": odom,
            "scan": scan,
            "joints": joints,
            "tool": tool,
            "imu": imu,
            "ranges": ranges,
            "touching": false,
            "silence": self.report.silence,
            "error": self.error,
            "driving": self.driving,
            "places": self.places,
        });
        add_sensors(&self.robot, &self.seen, &mut state);
        add_tools(&self.robot, view.tool, &mut state);
        if let Some(note) = &self.note {
            state["note"] = json!(note);
        }
        state
    }
}

/// An arm's tool, by name.
fn tool_of(robot: &RobotConfig, name: &str) -> anyhow::Result<robo_msgs::Tool> {
    let RobotKind::Arm(arm) = &robot.kind else {
        bail!("only arms have tools");
    };
    let names = arm.tool_names();
    arm.tool(name)
        .with_context(|| format!("this arm has no tool '{name}', only {names}"))
}

/// An arm's tools in the state: all of them, the one fitted, whether it is
/// on, and how a real arm gets another.
fn add_tools(robot: &RobotConfig, fitted: Option<robo_msgs::Fitted>, state: &mut Value) {
    let RobotKind::Arm(arm) = &robot.kind else {
        return;
    };
    let tools: Vec<String> = arm.tools().into_iter().map(|t| t.name).collect();
    state["tools"] = json!(tools);
    state["tool_name"] = json!(fitted.map(|f| f.name.to_string()));
    state["tool_on"] = json!(fitted.is_some_and(|f| f.on));
    state["changer"] = json!(arm.changer.map(|_| "manual"));
}

/// A file, or a name in this folder.
fn find(folder: &Path, name: &str) -> Option<PathBuf> {
    let file = Path::new(name);
    if file.is_file() {
        return Some(file.to_owned());
    }
    [
        folder.join(format!("{name}.toml")),
        folder.join(name).join("robot.toml"),
    ]
    .into_iter()
    .find(|f| f.is_file())
}

/// Downloads the robot if it is in the library and not here yet.
fn find_robot(data: &Path, name: &str) -> anyhow::Result<PathBuf> {
    let folder = data.join("robots");
    if let Some(file) = find(&folder, name) {
        return Ok(file);
    }
    let catalog = library::catalog()?;
    let entry = catalog.iter().find(|e| e.id == name).with_context(|| {
        format!(
            "there is no robot '{name}' in {} or in the library",
            folder.display()
        )
    })?;
    std::fs::create_dir_all(&folder)?;
    eprintln!("Downloading {name}");
    let (file, _) = library::install(entry, &folder, |_| {})?;
    Ok(file)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn talk(requests: &str) -> Vec<Value> {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let mut out = Vec::new();
        serve(Path::new(root), requests.as_bytes(), &mut out).unwrap();
        (String::from_utf8(out).unwrap().lines())
            .map(|l| serde_json::from_str(l).unwrap())
            .collect()
    }

    #[test]
    fn drives_and_navigates() {
        let replies = talk(
            r#"{"do":"start","robot":"amr","scene":"empty"}
            {"do":"drive","linear":[0.5,0,0],"turn":0}
            {"do":"step","seconds":3}
            {"do":"go","to":[0,0,0]}
            {"do":"step","seconds":12}"#,
        );
        assert!(replies.iter().all(|r| r["ok"] == true), "{replies:?}");
        let x = |i: usize| replies[i]["state"]["position"][0].as_f64().unwrap();
        assert!(x(2) > 1.0, "{}", x(2));
        assert!(x(4).abs() < 0.15, "{}", x(4));
        assert_eq!(replies[4]["state"]["status"], "reached");
        let rays = replies[4]["state"]["scan"]["ranges"].as_array().unwrap();
        assert_eq!(rays.len(), 360);
    }

    #[test]
    fn drive_keeps_to_the_speed_limits() {
        let replies = talk(
            r#"{"do":"start","robot":"amr","scene":"empty"}
            {"do":"drive","linear":[5,1,0],"turn":9}
            {"do":"step","seconds":2}
            {"do":"drive","linear":[0.5,0,0],"turn":0}"#,
        );
        assert!(replies.iter().all(|r| r["ok"] == true), "{replies:?}");
        // As on a real robot: 1.2 m/s ahead and never sideways.
        let note = replies[1]["state"]["note"].as_str().unwrap();
        assert!(note.contains("1.2 m/s ahead, 0 m/s sideways"), "{note}");
        let p = &replies[2]["state"]["position"];
        let x = p[0].as_f64().unwrap();
        assert!(x < 2.5, "{x}");
        // Slow enough: nothing to say, and the note is gone.
        assert!(replies[2]["state"].get("note").is_none());
        assert!(replies[3]["state"].get("note").is_none());
    }

    #[test]
    fn joints_without_positions_are_left_out() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let robot = RobotConfig::load(format!("{root}/robots/arm6.toml")).unwrap();
        let RobotKind::Arm(arm) = &robot.kind else {
            panic!("not an arm");
        };
        let chain = Chain::of(arm).unwrap();
        // Some drivers send names without positions.
        let seen = Sensors {
            joints: Some(robo_msgs::JointState {
                name: chain.limits.iter().map(|l| l.name.clone()).collect(),
                ..Default::default()
            }),
            ..Default::default()
        };
        let [_, _, joints, tool, ..] = readings(&seen, Some(&chain));
        assert!(tool.is_null());
        assert_eq!(joints, json!({}));
    }

    #[test]
    fn moves_joints() {
        let replies = talk(
            r#"{"do":"start","robot":"arm6","scene":"name = \"Text\"\nfloor = [5.0, 5.0]\n"}
            {"do":"joints","positions":{"joint_1":0.5},"seconds":1}
            {"do":"step","seconds":1.5}
            {"do":"joints","positions":{"joint_1":50},"seconds":1}
            {"do":"drive","linear":[1,0,0],"turn":0}"#,
        );
        let q = &replies[2]["state"]["joints"]["joint_1"];
        assert!((q.as_f64().unwrap() - 0.5).abs() < 0.01, "{q}");
        assert!(replies[3]["error"].as_str().unwrap().contains("between"));
        assert_eq!(replies[4]["ok"], false);
    }

    #[test]
    fn fits_another_tool() {
        let replies = talk(
            r#"{"do":"start","robot":"arm6","scene":"name = \"Text\"\nfloor = [5.0, 5.0]\n"}
            {"do":"step","seconds":0.5}
            {"do":"use_tool","name":"pen"}
            {"do":"step","seconds":0.5}
            {"do":"tool_on"}
            {"do":"step","seconds":0.5}
            {"do":"use_tool","name":"laser"}"#,
        );
        let state = &replies[1]["state"];
        assert_eq!(state["tool_name"], "gripper");
        assert_eq!(state["tools"].as_array().map(Vec::len), Some(6));
        let state = &replies[5]["state"];
        assert_eq!(state["tool_name"], "pen");
        assert_eq!(state["tool_on"], true);
        let error = replies[6]["error"].as_str().unwrap_or_default();
        assert!(error.contains("no tool 'laser'"), "{error}");
    }

    /// The same requests for a robot behind a network connection: here the
    /// practice robot, which acts like a real one.
    #[test]
    fn drives_a_real_robot() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let (_robot, _, address) = robo_link::Practice::start(&cfg, &scene).unwrap();
        let requests = [
            json!({
                "do": "connect",
                "robot": "amr",
                "address": address.connect,
                "namespace": address.namespace,
                "speed": 1.0,
            }),
            json!({"do": "go", "to": [1, 0, 0]}),
            // Time to spare: on a busy computer its messages come late.
            json!({"do": "step", "seconds": 20}),
            json!({"do": "joints", "positions": {"j": 0}, "seconds": 1}),
        ];
        let lines: Vec<String> = requests.iter().map(Value::to_string).collect();
        let replies = talk(&lines.join("\n"));
        assert!(replies[..3].iter().all(|r| r["ok"] == true), "{replies:?}");
        let state = &replies[2]["state"];
        assert_eq!(state["real"], true);
        assert_eq!(state["status"], "reached", "{state}");
        let x = state["position"][0].as_f64().unwrap();
        assert!((x - 1.0).abs() < 0.2, "{x}");
        assert_eq!(replies[3]["ok"], false);
    }

    #[test]
    fn carries_a_robot_away() {
        let replies = talk(
            r#"{"do":"start","robot":"amr","scene":"empty"}
            {"do":"carry","far":1}"#,
        );
        assert!(replies.iter().all(|r| r["ok"] == true), "{replies:?}");
        let at = |r: &Value| {
            let p = &r["state"]["position"];
            [0, 1].map(|i| p[i].as_f64().unwrap())
        };
        let (a, b) = (at(&replies[0]), at(&replies[1]));
        let moved = (a[0] - b[0]).hypot(a[1] - b[1]);
        assert!((0.4..=1.1).contains(&moved), "carried {moved} m");
    }

    #[test]
    fn looks_and_tells_named_things() {
        let scene = r#"name = "Crate"
floor = [10.0, 10.0]

[[box]]
pos = [2.0, 0.0, 0.25]
size = [0.5, 0.5, 0.5]
name = "crate"
"#;
        let start = json!({"do": "start", "robot": "amr", "scene": scene});
        let replies = talk(&format!("{start}\n{{\"do\":\"look\"}}"));
        assert!(replies.iter().all(|r| r["ok"] == true), "{replies:?}");
        assert!(replies[0]["state"].get("picture").is_none());
        let picture = &replies[1]["state"]["picture"];
        let [w, h] = ["width", "height"].map(|k| picture[k].as_u64().unwrap() as usize);
        assert_eq!(picture["rgb"].as_str().unwrap().len(), w * h * 4);
        let depth = (w * h * 2).div_ceil(3) * 4;
        assert_eq!(picture["depth"].as_str().unwrap().len(), depth);
        assert_eq!(picture["things"][0]["name"], "crate");
        assert_eq!(base64(b"Robot"), "Um9ib3Q=");
    }

    #[test]
    fn looks_with_each_of_several_cameras() {
        let start = json!({"do": "start", "robot": "amr_two_cameras", "scene": "empty"});
        let look = |name: &str| json!({"do": "look", "name": name});
        let requests = [
            start,
            look("front"),
            look("rear"),
            look("side"),
            json!({"do": "feel", "name": "front"}),
        ];
        let lines: Vec<String> = requests.iter().map(Value::to_string).collect();
        let replies = talk(&lines.join("\n"));
        let state = &replies[0]["state"];
        let named = |kind: &str| -> Vec<Value> {
            let all = state["sensors"].as_array().unwrap().iter();
            all.filter(|s| s["kind"] == kind)
                .map(|s| s["name"].clone())
                .collect()
        };
        assert_eq!(named("camera"), [json!("front"), json!("rear")]);
        assert_eq!(named("lidar"), [json!("front"), json!("back")]);
        // Each 2D lidar's scans, by name.
        let scans = &state["scans"];
        assert!(scans["front"]["ranges"].is_array() && scans["back"]["ranges"].is_array());
        // Two cameras, two pictures.
        let [front, rear] = [1, 2].map(|i| &replies[i]["state"]["picture"]);
        let widths = [front, rear].map(|p| p["width"].as_u64());
        assert_eq!(widths, [Some(160), Some(128)]);
        assert_eq!(rear["name"], "rear");
        let error = replies[3]["error"].as_str().unwrap();
        assert!(error.contains("its cameras are front, rear"), "{error}");
        assert_eq!(replies[4]["ok"], true, "{:?}", replies[4]);
    }

    #[test]
    fn feels_warmth_and_tells_ranges() {
        let start = json!({"do": "start", "robot": "amr", "scene": "empty"});
        let replies = talk(&format!("{start}\n{{\"do\":\"feel\"}}"));
        assert!(replies.iter().all(|r| r["ok"] == true), "{replies:?}");
        let state = &replies[1]["state"];
        // The robot file has no range sensors.
        assert_eq!(state["ranges"], json!([]));
        let thermal = &state["thermal"];
        let [w, h] = ["width", "height"].map(|k| thermal[k].as_u64().unwrap() as usize);
        let celsius = thermal["celsius"].as_array().unwrap();
        assert_eq!(celsius.len(), w * h);
        // Nothing in an empty scene is warmer than the room.
        let room = f64::from(robo_sim::ROOM);
        assert!(
            celsius
                .iter()
                .all(|c| (c.as_f64().unwrap() - room).abs() < 0.5)
        );
    }

    #[test]
    fn a_simulation_neither_speaks_nor_hears() {
        let replies = talk(
            r#"{"do":"start","robot":"amr","scene":"empty"}
            {"do":"say","text":"Hello"}
            {"do":"hear","seconds":1}
            {"do":"hear","seconds":-1}"#,
        );
        assert!(replies[..3].iter().all(|r| r["ok"] == true), "{replies:?}");
        assert_eq!(replies[1]["state"]["spoken"], false);
        assert!(replies[2]["state"]["audio"].is_null());
        assert_eq!(replies[2]["state"]["rate"], 16000);
        assert_eq!(replies[3]["ok"], false);
        assert_eq!(sound(None)[0], Value::Null);
        let audio = Audio {
            rate: 8000,
            samples: vec![1, -1],
        };
        assert_eq!(sound(Some(&audio))[0], "AQD//w==");
    }

    #[test]
    fn plots_without_a_window() {
        let many: Vec<_> = (0..=MOST_PLOTTED)
            .map(|i| format!("\"v{i}\":{i}"))
            .collect();
        let replies = talk(&format!(
            r#"{{"do":"start","robot":"amr","scene":"empty"}}
            {{"do":"plot","values":{{"speed":0.5,"turns":2}}}}
            {{"do":"plot","values":{{}}}}
            {{"do":"plot","values":{{" ":1}}}}
            {{"do":"plot","values":{{"speed":"fast"}}}}
            {{"do":"plot","values":{{{}}}}}"#,
            many.join(",")
        ));
        assert_eq!(replies.len(), 6);
        assert_eq!(replies[1]["ok"], true, "{replies:?}");
        assert!(replies[2..].iter().all(|r| r["ok"] == false), "{replies:?}");
    }

    #[test]
    fn mistakes_are_answered() {
        let replies = talk(
            "nonsense\n{\"do\":\"step\",\"seconds\":1}\n{\"do\":\"start\",\"robot\":\"nobody\",\"scene\":\"empty\"}\n",
        );
        assert_eq!(replies.len(), 3);
        assert!(replies.iter().all(|r| r["ok"] == false));
    }

    /// A program in the app, which owns the simulation and runs it.
    #[test]
    fn answers_with_a_simulation_of_another() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let robot = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let mut runner = Runner::new(&robot, &scene).unwrap();
        let mut guest = Guest::new(robot, scene).unwrap();
        let mut seen = Sensors::default();
        // Its robot and scene are the app's.
        let start = r#"{"do":"start","robot":"other","scene":"other"}"#;
        let Answer::Now(reply) = guest.answer(&mut runner, &mut seen, start) else {
            panic!("start waited");
        };
        assert!(reply.contains(r#""ok":true"#), "{reply}");
        let said = r#"{"do":"say","text":"Hi"}"#;
        let Answer::Now(reply) = guest.answer(&mut runner, &mut seen, said) else {
            panic!("say waited");
        };
        assert!(reply.contains(r#""spoken":false"#), "{reply}");
        let heard = r#"{"do":"hear","seconds":0.5}"#;
        let Answer::Now(reply) = guest.answer(&mut runner, &mut seen, heard) else {
            panic!("hear waited");
        };
        assert!(reply.contains(r#""audio":null"#), "{reply}");
        // The app draws what is plotted.
        let plot = r#"{"do":"plot","values":{"speed":0.5,"turns":2}}"#;
        let Answer::Now(reply) = guest.answer(&mut runner, &mut seen, plot) else {
            panic!("plot waited");
        };
        assert!(reply.contains(r#""ok":true"#), "{reply}");
        assert_eq!(
            guest.take_plots().unwrap(),
            [("speed".to_owned(), 0.5), ("turns".to_owned(), 2.0)]
        );
        assert!(guest.take_plots().is_none());
        let drive = r#"{"do":"drive","linear":[0.5,0,0],"turn":0}"#;
        let driven = guest.answer(&mut runner, &mut seen, drive);
        assert!(matches!(driven, Answer::Now(_)));
        let step = r#"{"do":"step","seconds":2}"#;
        let Answer::After(seconds) = guest.answer(&mut runner, &mut seen, step) else {
            panic!("step did not wait");
        };
        assert_eq!(seconds, 2.0);
        simulate(&mut runner, &mut seen, seconds).unwrap();
        let reply = guest.reply(&runner, &seen);
        let state: Value = serde_json::from_str(&reply).unwrap();
        let x = state["state"]["position"][0].as_f64().unwrap();
        assert!(x > 0.4, "{x}");
        let connect = r#"{"do":"connect","robot":"amr"}"#;
        let Answer::Now(reply) = guest.answer(&mut runner, &mut seen, connect) else {
            panic!("connect waited");
        };
        assert!(reply.contains(r#""ok":false"#), "{reply}");
    }

    #[test]
    fn a_live_picture_takes_the_place_of_the_simulated_one() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let mut runner = Runner::new(&cfg, &scene).unwrap();
        let live = robo_sim::Live::default();
        let frame = robo_sim::live::Frame {
            width: 2,
            height: 2,
            rgba: [9, 8, 7, 255].repeat(4),
        };
        live.edit(|f| f.set_picture(&cfg.camera().0.name, Some(frame)));
        runner.sim.set_live(Some(live));
        let mut guest = Guest::new(cfg, scene).unwrap();
        let mut seen = Sensors::default();
        let look = r#"{"do":"look"}"#;
        let Answer::Now(reply) = guest.answer(&mut runner, &mut seen, look) else {
            panic!("look waited");
        };
        let reply: Value = serde_json::from_str(&reply).unwrap();
        let picture = &reply["state"]["picture"];
        assert_eq!(picture["live"], true, "{reply}");
        assert_eq!(picture["things"], json!([]));
        // Every pixel has the live picture's colour: 9, 8, 7 is CQgH.
        let rgb = picture["rgb"].as_str().unwrap_or_default();
        assert!(rgb.starts_with("CQgHCQgH"), "{rgb}");
    }
}
