//! Lets another program run the simulator, or a real robot: one JSON object
//! per line in, one per line out. `python/robosim.py` is made for this.

use crate::library;
use anyhow::{Context, bail, ensure};
use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
use robo_brain::kinematics::{Chain, Skeleton};
use robo_brain::{State, View};
use robo_link::{Address, Audio, Driver, Report, Terms};
use robo_msgs::limits::{self, Limits};
use robo_msgs::{
    Camera, Command, JointTrajectory, JointTrajectoryPoint, LaserScan, Pose, RobotConfig,
    RobotKind, SensorKind, Sensors, Step, Time, Twist,
};
use robo_sim::scene::MAIN;
use robo_sim::{Faults, Runner, STEPS_PER_SECOND, Scene};
use serde::Deserialize;
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::io::{BufRead, Write};
use std::path::{Path, PathBuf};
use std::sync::Arc;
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
    /// Where to go, or where to move an arm's tool. A robot that carries an
    /// arm goes there, or with `straight` moves its arm's tool there.
    Go {
        to: [f64; 3],
        /// The heading, or none for any.
        heading: Option<f64>,
        /// An arm's tool points straight down.
        #[serde(default)]
        down: bool,
        /// An arm's tool goes along a straight line. For a robot that carries
        /// an arm, its arm's tool goes there, and the robot stands still.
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
    /// A walking robot sits down; other robots do nothing. As a step: after
    /// the steps before it. The answer's `steps` counts those still to do.
    Sit,
    /// A walking robot stands up again, as a step.
    Stand,
    /// The arm, its own or the one the robot carries, goes to a pose by its
    /// name, as a step: "home", or one of the arm's `poses`.
    Pose {
        name: String,
    },
    /// One of the arms that the robot carries beside its first, by its
    /// `name` in the robot file: its joints go to `positions`, by name, in
    /// `seconds`; it goes to its pose called `pose`, as a step; its tool is
    /// turned on or off with `tool_on`; `use_tool` fits another; or its
    /// tool goes to `to` along a straight line, pointing down with `down`.
    /// A real robot's moves when its connection moves it: to `positions`
    /// joint by joint, as to a pose, and not to `to`.
    OtherArm {
        arm: String,
        #[serde(default)]
        positions: Option<BTreeMap<String, f64>>,
        #[serde(default)]
        seconds: Option<f64>,
        #[serde(default)]
        pose: Option<String>,
        #[serde(default)]
        tool_on: Option<bool>,
        #[serde(default)]
        use_tool: Option<String>,
        /// With `use_tool` on a real robot: somebody fitted the tool by hand.
        #[serde(default)]
        fitted: bool,
        #[serde(default)]
        to: Option<[f64; 3]>,
        #[serde(default)]
        down: bool,
    },
    /// Goes `distance` metres in front of the thing called `thing` that the
    /// camera sees, such as the one that a `find` found, and faces it, as a
    /// step. Only in a simulation: a real robot needs a detector for it.
    Approach {
        thing: String,
        #[serde(default = "metre")]
        distance: f64,
    },
    /// The robot's 3D model takes its body pose called `name`, one of its
    /// skin's `poses`, and its arm goes to its pose of that name, either or
    /// both, as a step. A real robot's body is not moved by it, but its arm
    /// is, as with `Pose`.
    Body {
        name: String,
    },
    /// Pictures of these cameras, by name, now, in the answer's `photos`; of
    /// every connected camera without names. The answer's `captures` is the
    /// folder to save them in, or null if that is not known.
    Photo {
        #[serde(default)]
        cameras: Vec<String>,
    },
    /// Switches a light on or off, colours or dims it. Only in a simulation:
    /// a real robot's lights are not commanded. `name`: the light's, or ""
    /// for the first.
    Light {
        #[serde(default)]
        name: String,
        on: Option<bool>,
        colour: Option<[u8; 3]>,
        brightness: Option<f64>,
    },
    /// Turns a pan-tilt head to `pan` and `tilt` degrees, as far as it goes.
    /// Only in a simulation. `name`: the head's, or "" for the first.
    PanTilt {
        #[serde(default)]
        name: String,
        pan: f64,
        tilt: f64,
    },
    /// Turns a pan-tilt head so that it, or the camera on it called `name`,
    /// looks at `at`: x, y and z in the world. A real robot's, on its body,
    /// turns as with `PanTilt`, from where the robot is thought to be.
    LookAt {
        #[serde(default)]
        name: String,
        at: [f64; 3],
    },
    /// Does something with one of the scene's doors, drawers, valves,
    /// gauges, buttons, conveyors or lifts, by its kind and name: `act` as
    /// `Simulation::use_thing` takes it, or nothing to only check the name.
    /// Every answer tells how they all are, in `things`. Only in a
    /// simulation.
    Thing {
        kind: String,
        name: String,
        #[serde(default)]
        act: String,
        value: Option<f64>,
    },
    /// Nothing but the answer: the state of the robot that it is for.
    State,
    /// A camera's labelled picture, in the answer's `labels`: of the one
    /// called `name`, or of the first connected one. Only in a simulation.
    Labels {
        name: Option<String>,
    },
    /// What a radar sees, in the answer's `radar`: of the one called `name`,
    /// or of the first. Only in a simulation.
    Radar {
        name: Option<String>,
    },
    /// What the robot's gas sensor for `kind` reads, in the answer's `gas`.
    /// Only in a simulation.
    Gas {
        kind: String,
    },
    /// What the robot's microphone hears of the scene's sounds, in the
    /// answer's `sound`. Only in a simulation.
    Sound,
    /// What the robot's wheel encoders count, in the answer's `encoders`.
    Encoders,
    /// How full the robot's battery is, in the answer's `battery`.
    Battery,
    /// What the event camera called `name`, or the first, saw change since
    /// it was last asked, in the answer's `events`.
    Events {
        name: Option<String>,
    },
    /// Writes a recorded run, by its name in the Runs tab, or the newest
    /// without one, as a dataset to learn from: into `folder`, or the data
    /// folder's datasets, with a picture every `every` frames. Only in the
    /// app, which answers it itself, once the dataset is written: the
    /// answer's `dataset` is its folder. See [`export_asked`].
    ExportRun(ExportAsked),
}

/// Said when a program asks to export a run outside the app.
const APP_ONLY: &str = "export_run works only in the Robo-Sim app, which keeps the recorded runs";

/// What a program asks with `export_run`, which the app answers itself.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExportAsked {
    /// The run's name, as the Runs tab shows it: empty for the newest.
    #[serde(default)]
    pub name: String,
    /// Where to write the dataset; None for the data folder's datasets.
    pub folder: Option<PathBuf>,
    /// A picture every so many frames; None for the usual.
    pub every: Option<usize>,
}

/// The `export_run` that a program's `line` asks for, if it is one: the
/// app answers it itself, as only the app keeps the recorded runs. None for
/// any other line, and for one that is no valid request, which
/// [`Guest::answer`] answers.
pub fn export_asked(line: &str) -> Option<ExportAsked> {
    match addressed(line).ok()?.0 {
        Request::ExportRun(asked) => Some(asked),
        _ => None,
    }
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

fn metre() -> f64 {
    1.0
}

/// Said when a program gives a real robot a body pose, which it does not take.
const NO_BODY: &str = "A body pose is shown only in the simulation: Robo-Sim does not move a \
                       real robot's joints.";

/// Said when a program gives a real robot's lights or head a command that
/// its robot file does not let the app give.
const SIMULATED_ONLY: &str = "Simulated only: the app commands a real robot's light or pan-tilt \
                              head only when its table in the robot file has command = true.";

/// Switches, colours or dims the `i`th robot's light called `name`, or its
/// first with "".
fn set_light(
    sim: &mut robo_sim::Simulation,
    i: usize,
    name: &str,
    on: Option<bool>,
    colour: Option<[u8; 3]>,
    brightness: Option<f64>,
) -> anyhow::Result<()> {
    let first = sim.lights_of(i).first().map(|l| l.name.clone());
    let name = match name.trim() {
        "" => first.context("the robot has no lights")?,
        name => name.to_owned(),
    };
    if let Some(on) = on {
        sim.switch_light_of(i, &name, on)?;
    }
    if let Some(colour) = colour {
        sim.colour_light_of(i, &name, colour)?;
    }
    if let Some(brightness) = brightness {
        sim.dim_light_of(i, &name, brightness)?;
    }
    Ok(())
}

/// What the `i`th robot's lights, pan-tilt heads, satellite positioning,
/// compass, barometer, touch sensors and force-torque sensor tell now, for
/// a program. None without any of them.
fn devices_value(sim: &robo_sim::Simulation, i: usize) -> Option<Value> {
    let (lights, heads) = (sim.lights_of(i), sim.heads_of(i));
    let touches = sim.touches_of(i);
    let gps = sim.gps_of(i).map(|g| g.map(round));
    let compass = sim.compass_of(i).map(round);
    let barometer = sim.barometer_of(i).map(round);
    let force = sim.force_torque_of(i).map(|f| f.map(round));
    let none = lights.is_empty() && heads.is_empty() && touches.is_empty();
    if none && gps.is_none() && compass.is_none() && barometer.is_none() && force.is_none() {
        return None;
    }
    let lights: serde_json::Map<String, Value> = (lights.iter())
        .map(|l| {
            let light = json!({"on": l.on, "colour": l.colour, "brightness": l.brightness});
            (l.name.clone(), light)
        })
        .collect();
    let heads: serde_json::Map<String, Value> = (heads.iter())
        .map(|h| {
            let head = json!({"pan": round(h.pan), "tilt": round(h.tilt), "goal": h.goal});
            (h.name.clone(), head)
        })
        .collect();
    let touches: serde_json::Map<String, Value> = (touches.into_iter())
        .map(|(name, on)| (name, json!(on)))
        .collect();
    Some(json!({
        "lights": lights,
        "heads": heads,
        "gps": gps,
        "compass": compass,
        "barometer": barometer,
        "touches": touches,
        "force": force,
    }))
}

/// What a real robot's lights, pan-tilt heads, satellite positioning,
/// compass, barometer and first arm's force-torque sensor tell, for a
/// program, as far as it reports them: a light's state is not known, and
/// `commanded` says whether the app may switch it, or turn a head. None
/// without any of them.
fn real_devices(robot: &RobotConfig, readings: &robo_link::Readings) -> Option<Value> {
    let (lights, heads) = (robot.lights(), robot.pan_tilts());
    let none = lights.is_empty() && heads.is_empty();
    let positioning = robot.gps().is_some() || robot.compass().is_some();
    let wrist = robot.arm().is_some_and(|a| a.force_torque);
    if none && !positioning && !wrist && robot.barometer().is_none() {
        return None;
    }
    let lights: serde_json::Map<String, Value> = (lights.iter())
        .map(|l| {
            let light = json!({
                "on": null,
                "colour": null,
                "brightness": null,
                "commanded": l.command,
            });
            (l.called().to_owned(), light)
        })
        .collect();
    let heads: serde_json::Map<String, Value> = (heads.iter())
        .map(|h| {
            let at = readings.head(&h.name).map(|a| a.map(round));
            let (pan, tilt) = (at.map(|a| a[0]), at.map(|a| a[1]));
            let head = json!({"pan": pan, "tilt": tilt, "goal": null, "commanded": h.command});
            (h.name.clone(), head)
        })
        .collect();
    let force = readings.force.first().copied().flatten();
    Some(json!({
        "lights": lights,
        "heads": heads,
        "gps": readings.gps.map(|g| g.map(round)),
        "compass": readings.heading.map(round),
        "barometer": readings.height.map(round),
        "touches": {},
        "force": force.map(|f| f.map(round)),
    }))
}

/// Said when a program asks a real robot for what only the simulation has.
const SIMULATED_SENSING: &str =
    "Simulated only: labelled pictures come from the simulation, not from a real robot.";

/// What a real robot's radar, gas sensor or microphone in `robot`'s file
/// said last, in the shape that a simulated one's has, as far as the robot
/// tells: a radar's echoes have no closing speed, and a microphone's
/// loudness has no bearing and no kind. A reading not heard yet is null.
fn real_sensing(
    ask: &Sensing,
    robot: &RobotConfig,
    readings: &robo_link::Readings,
) -> anyhow::Result<(&'static str, Value)> {
    Ok(match ask {
        Sensing::Labels(_) => bail!(SIMULATED_SENSING),
        Sensing::Radar(name) => {
            let k = radar_index(robot, name.as_deref())?;
            let points = readings.radar.get(k).map_or(&[][..], Vec::as_slice);
            let echoes = real_echoes(points);
            let radar = json!({"name": robot.radars()[k].called(), "echoes": echoes});
            ("radar", radar)
        }
        Sensing::Gas(kind) => {
            let sensors = robot.gas_sensors();
            let same = |g: &robo_msgs::GasSensor| g.kind.trim().eq_ignore_ascii_case(kind.trim());
            let found = sensors.iter().position(same);
            let k = found.with_context(|| {
                let all: Vec<&str> = sensors.iter().map(|g| g.kind.trim()).collect();
                format!("the robot has no '{kind}' gas sensor; its gas sensors: {all:?}")
            })?;
            let value = readings.gas.get(k).copied().flatten().map(round);
            ("gas", json!({"kind": sensors[k].kind, "value": value}))
        }
        Sensing::Sound => {
            ensure!(
                !robot.microphones().is_empty(),
                "the robot has no microphone in its file"
            );
            let loudness = readings.loudness.first().copied().flatten().map(round);
            let sound = json!({"loudness": loudness, "bearing": null, "kind": null});
            ("sound", sound)
        }
        Sensing::Encoders => ("encoders", real_encoders(robot, readings)?),
        Sensing::Battery => {
            ensure!(robot.battery().is_some(), NO_BATTERY);
            let value = match readings.battery {
                Some(b) => json!({
                    "percent": round(b.percent),
                    "volts": b.volts.map(round),
                    "watts": null,
                    "charging": b.charging,
                    "dock": null,
                    "empty": b.percent <= 0.0,
                }),
                None => json!({
                    "percent": null,
                    "volts": null,
                    "watts": null,
                    "charging": null,
                    "dock": null,
                    "empty": null,
                }),
            };
            ("battery", value)
        }
        Sensing::Events(name) => {
            let cameras = robot.event_cameras();
            ensure!(
                !cameras.is_empty(),
                "the robot has no event camera in its file"
            );
            let k = match name.as_deref() {
                None => 0,
                Some(name) => (cameras.iter().position(|c| c.called() == name))
                    .with_context(|| no_event_camera(cameras, name))?,
            };
            let count = readings.events.get(k).copied().flatten();
            let events = json!({
                "name": cameras[k].called(),
                "count": count,
                "width": null,
                "height": null,
                "brighter": null,
                "darker": null,
                "seconds": null,
                "events": null,
            });
            ("events", events)
        }
    })
}

/// Said when a program asks for the battery of a robot without one.
const NO_BATTERY: &str = "the robot has no battery in its file";
/// Said when a program asks for the wheel encoders of a robot without them.
const NO_ENCODERS: &str = "the robot has no wheel encoders in its file";
/// The most events that an answer lists; it counts them all.
const MOST_EVENTS: usize = 1000;

/// What a real robot's wheel encoders said last: the ticks that its
/// wheels' positions make, and how fast each side rolls when it tells.
/// Null before it said.
fn real_encoders(robot: &RobotConfig, readings: &robo_link::Readings) -> anyhow::Result<Value> {
    let encoders = robot.encoders().context(NO_ENCODERS)?;
    let radius = match &robot.kind {
        robo_msgs::RobotKind::Mobile(m) => m.wheel_radius,
        _ => 0.0,
    };
    let Some(wheels) = readings.wheels else {
        let empty = json!({"ticks": null, "speed": null, "ticks_per_rev": encoders.ticks_per_rev});
        return Ok(empty);
    };
    let speed = wheels.speed(radius).map(|s| s.map(round));
    Ok(json!({
        "ticks": wheels.ticks(encoders.ticks_per_rev),
        "speed": speed,
        "ticks_per_rev": encoders.ticks_per_rev,
    }))
}

/// What is said when the robot has no event camera called `name`.
fn no_event_camera(cameras: &[robo_msgs::EventCamera], name: &str) -> String {
    let all: Vec<&str> = cameras.iter().map(|c| c.called()).collect();
    format!("the robot has no event camera called '{name}'; its event cameras: {all:?}")
}

/// What each event camera of a simulated robot saw last, by its name: kept
/// between a program's questions, as the camera compares with what it saw
/// before.
type EventMemories = Vec<(String, robo_sim::EventMemory)>;

/// What `camera` on the `i`th robot saw change since it was last asked,
/// for a program: how many pixels got brighter and darker, and the first
/// of them, each as x, y and 1 for brighter or -1 for darker.
fn events_value(
    sim: &robo_sim::Simulation,
    i: usize,
    camera: &robo_msgs::EventCamera,
    memories: &mut EventMemories,
) -> Value {
    let name = camera.called();
    let k = match memories.iter().position(|(n, _)| n == name) {
        Some(k) => k,
        None => {
            memories.push((name.to_owned(), robo_sim::EventMemory::default()));
            memories.len() - 1
        }
    };
    let events = sim.events_of(i, camera, &mut memories[k].1);
    let brighter = events.brighter.iter().map(|&[x, y]| json!([x, y, 1]));
    let darker = events.darker.iter().map(|&[x, y]| json!([x, y, -1]));
    let listed: Vec<Value> = brighter.chain(darker).take(MOST_EVENTS).collect();
    json!({
        "name": name,
        "count": events.count(),
        "width": events.width,
        "height": events.height,
        "brighter": events.brighter.len(),
        "darker": events.darker.len(),
        "seconds": round(events.seconds),
        "events": listed,
    })
}

/// Which radar in `robot`'s file is called `name`, or its first.
fn radar_index(robot: &RobotConfig, name: Option<&str>) -> anyhow::Result<usize> {
    let radars = robot.radars();
    ensure!(!radars.is_empty(), "the robot has no radar in its file");
    let Some(name) = name else {
        return Ok(0);
    };
    let found = radars.iter().position(|r| r.called() == name);
    found.with_context(|| {
        let all: Vec<&str> = radars.iter().map(|r| r.called()).collect();
        format!("the robot has no radar called '{name}'; its radars: {all:?}")
    })
}

/// The echoes of a real radar's points, x, y and z in its frame: each one's
/// range in metres and bearing in degrees, + to the left, the nearest
/// first. A point cloud tells no speed, so the closing speed is null.
fn real_echoes(points: &[[f32; 3]]) -> Vec<Value> {
    let mut echoes: Vec<[f64; 2]> = (points.iter())
        .map(|&p| {
            let [x, y, z] = p.map(f64::from);
            [(x * x + y * y + z * z).sqrt(), y.atan2(x).to_degrees()]
        })
        .collect();
    echoes.sort_by(|a, b| a[0].total_cmp(&b[0]));
    (echoes.iter())
        .map(|&[range, bearing]| {
            let (range, bearing) = (round(range), round(bearing));
            json!({"range": range, "bearing": bearing, "closing": null})
        })
        .collect()
}

/// What `labels`, `radar`, `gas`, `sound`, `encoders`, `battery` and
/// `events` ask for.
enum Sensing {
    Labels(Option<String>),
    Radar(Option<String>),
    Gas(String),
    Sound,
    Encoders,
    Battery,
    Events(Option<String>),
}

impl Sensing {
    fn of(request: &Request) -> Option<Self> {
        Some(match request {
            Request::Labels { name } => Self::Labels(name.clone()),
            Request::Radar { name } => Self::Radar(name.clone()),
            Request::Gas { kind } => Self::Gas(kind.clone()),
            Request::Sound => Self::Sound,
            Request::Encoders => Self::Encoders,
            Request::Battery => Self::Battery,
            Request::Events { name } => Self::Events(name.clone()),
            _ => return None,
        })
    }

    /// The answer's key for it, and what the `i`th robot, made from `robot`,
    /// measures. A robot without a radar, a gas sensor, a microphone or an
    /// event camera in its file gets one, to try out. `memories`: what its
    /// event cameras saw last.
    fn value(
        &self,
        sim: &robo_sim::Simulation,
        i: usize,
        robot: &RobotConfig,
        memories: &mut EventMemories,
    ) -> anyhow::Result<(&'static str, Value)> {
        Ok(match self {
            Self::Labels(name) => ("labels", labels_value(sim, i, robot, name.as_deref())?),
            Self::Radar(name) => ("radar", radar_value(sim, i, robot, name.as_deref())?),
            Self::Gas(kind) => {
                let own = (robot.gas_sensors().iter())
                    .find(|g| g.kind.trim().eq_ignore_ascii_case(kind.trim()));
                let usual = || robo_msgs::GasSensor::usual(kind);
                let sensor = own.cloned().unwrap_or_else(usual);
                let value = sim.gas_of(i, &sensor).context("no such robot")?;
                ("gas", json!({"kind": sensor.kind, "value": round(value)}))
            }
            Self::Sound => {
                let own = robot.microphones().first().cloned();
                let microphone = own.unwrap_or_else(robo_msgs::Microphone::usual);
                let heard = sim.hear_of(i, &microphone).context("no such robot")?;
                let sound = json!({
                    "loudness": round(heard.loudness),
                    "bearing": heard.bearing.map(round),
                    "kind": heard.kind,
                });
                ("sound", sound)
            }
            Self::Encoders => {
                let wheels = sim.encoders_of(i).context(NO_ENCODERS)?;
                let encoders = json!({
                    "ticks": wheels.ticks,
                    "speed": wheels.speed.map(round),
                    "ticks_per_rev": wheels.ticks_per_rev,
                });
                ("encoders", encoders)
            }
            Self::Battery => {
                let b = sim.battery_of(i).context(NO_BATTERY)?;
                let battery = json!({
                    "percent": round(b.percent),
                    "volts": round(b.volts),
                    "watts": round(b.watts),
                    "charging": b.charging,
                    "dock": b.dock,
                    "empty": b.empty,
                });
                ("battery", battery)
            }
            Self::Events(name) => {
                let cameras = robot.event_cameras();
                let usual = robo_msgs::EventCamera::usual();
                let camera = match name.as_deref() {
                    None => cameras.first().unwrap_or(&usual),
                    Some(name) => (cameras.iter().find(|c| c.called() == name))
                        .with_context(|| no_event_camera(cameras, name))?,
                };
                ("events", events_value(sim, i, camera, memories))
            }
        })
    }
}

/// The labelled picture of the `i`th robot's camera called `name`, or of
/// its first: the number of the thing that each pixel shows, as 4 bytes
/// each, the lowest first, and the kind and the name of each.
fn labels_value(
    sim: &robo_sim::Simulation,
    i: usize,
    robot: &RobotConfig,
    name: Option<&str>,
) -> anyhow::Result<Value> {
    let (camera, _) = pick(robot.cameras(), robot.camera().0, "camera", name)?;
    ensure!(
        camera.labels || robot.cameras().is_empty(),
        "the camera '{}' gives no labelled pictures: write labels = true in its table in the \
         robot's file",
        camera.name
    );
    let labels = sim.labels_of(i, &camera);
    let ids: Vec<u8> = labels.ids.iter().flat_map(|id| id.to_le_bytes()).collect();
    let things: Vec<Value> = (labels.things.iter())
        .map(|t| json!({"id": t.id, "kind": t.kind, "name": t.name, "pixels": t.pixels}))
        .collect();
    Ok(json!({
        "name": camera.name,
        "width": labels.width,
        "height": labels.height,
        "ids": base64(&ids),
        "rgb": base64(&rgb(&labels.rgba())),
        "things": things,
    }))
}

/// What the `i`th robot's radar called `name`, or its first, sees: each
/// echo's range in metres, bearing in degrees and closing speed in m/s.
fn radar_value(
    sim: &robo_sim::Simulation,
    i: usize,
    robot: &RobotConfig,
    name: Option<&str>,
) -> anyhow::Result<Value> {
    let radars = robot.radars();
    let usual = robo_msgs::Radar::usual();
    let radar = match name {
        None => radars.first().unwrap_or(&usual),
        Some(name) => {
            let found = radars.iter().find(|r| r.called() == name);
            found.with_context(|| {
                let all: Vec<&str> = radars.iter().map(|r| r.called()).collect();
                format!("the robot has no radar called '{name}'; its radars: {all:?}")
            })?
        }
    };
    let echo = |e: &robo_sim::Echo| json!({"range": round(e.range), "bearing": round(e.bearing), "closing": round(e.closing)});
    let echoes: Vec<Value> = sim.radar_of(i, radar).iter().map(echo).collect();
    Ok(json!({"name": radar.called(), "echoes": echoes}))
}

/// A simulation, or a real robot.
enum Run {
    Sim(Box<Running>),
    Real(Box<Real>),
}

struct Running {
    runner: Runner,
    guest: Guest,
    /// What each robot's sensors measured last, the first robot first.
    seen: Vec<Sensors>,
    /// Whether each robot touched an obstacle during the last step.
    touched: Vec<bool>,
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
    let (request, robot) = addressed(line)?;
    let [look, feel] = asked_cameras(&request);
    let photo = asked_photos(&request);
    let (say, hear) = talks(&request);
    let sensing = Sensing::of(&request);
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
            Run::Sim(run) => run.answer(request, robot.as_deref())?,
            Run::Real(run) => {
                robot_index(&[MAIN.to_owned()], robot.as_deref(), 0)?;
                run.answer(request)?;
            }
        },
    }
    let run = running.as_mut().context("not started")?;
    let mut state = match run {
        Run::Sim(run) => run.state(),
        Run::Real(run) => run.state(),
    };
    if let Some(name) = look {
        state["picture"] = match run {
            Run::Sim(run) => run.picture(name.as_deref())?,
            Run::Real(run) => run.seat.real_picture(&run.body(), name.as_deref())?,
        };
    }
    if let Some(name) = feel {
        state["thermal"] = match run {
            Run::Sim(run) => run.thermal(name.as_deref())?,
            Run::Real(run) => run.seat.real_thermal(&run.body(), name.as_deref())?,
        };
    }
    if let Some(names) = photo {
        state["photos"] = match run {
            Run::Sim(run) => run.photos(&names)?,
            Run::Real(run) => run.seat.real_photos(&run.body(), &names)?,
        };
        let captures = data.join("captures");
        state["captures"] = json!(captures.to_string_lossy());
    }
    if let Some(ask) = sensing {
        let (key, value) = match run {
            Run::Sim(run) => run.sensing(&ask)?,
            Run::Real(run) => real_sensing(&ask, &run.seat.robot, run.body().readings)?,
        };
        state[key] = value;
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

/// The cameras that `photo` asks for, if it is `photo`.
fn asked_photos(request: &Request) -> Option<Vec<String>> {
    match request {
        Request::Photo { cameras } => Some(cameras.clone()),
        _ => None,
    }
}

/// The cameras to take photos with: these, by name, or every connected one.
/// None for a robot whose file has no camera: the one in its place.
fn photo_cameras(robot: &RobotConfig, names: &[String]) -> anyhow::Result<Vec<Option<String>>> {
    if !names.is_empty() {
        return Ok(names.iter().cloned().map(Some).collect());
    }
    let all = robot.cameras();
    if all.is_empty() {
        return Ok(vec![None]);
    }
    let connected: Vec<Option<String>> = (all.iter())
        .filter(|c| c.connected)
        .map(|c| Some(c.name.clone()))
        .collect();
    ensure!(
        !connected.is_empty(),
        "none of the robot's cameras is connected"
    );
    Ok(connected)
}

/// Why a real robot's arms beside its first do not move.
const OTHER_ARMS_SIMULATED: &str =
    "this robot's connection moves only its first arm: its other arms move only in a simulation";

/// What a program asks of one of the arms beside the first: see
/// `Request::OtherArm`.
struct OtherOrder {
    positions: Option<BTreeMap<String, f64>>,
    seconds: Option<f64>,
    pose: Option<String>,
    tool_on: Option<bool>,
    use_tool: Option<String>,
    fitted: bool,
    to: Option<[f64; 3]>,
    down: bool,
}

/// The step that moves the arm to the pose called `name`, or why it cannot.
fn pose_step(robot: &RobotConfig, name: &str) -> anyhow::Result<Step> {
    let arm = robot.arm().context("this robot has no arm")?;
    let name = name.trim();
    // Every arm has "stow" too, worked out from its joints.
    if arm.pose(name).is_none() && name != robo_msgs::STOW_POSE {
        let names = arm.pose_names().join(", ");
        bail!("the arm has no pose '{name}'; its poses are {names}");
    }
    Ok(Step::Pose(robo_msgs::Words::new(name)?))
}

/// The step that goes `distance` metres in front of the thing called
/// `thing`, or why it cannot.
fn approach_step(thing: &str, distance: f64) -> anyhow::Result<Step> {
    ensure!(
        (0.1..=20.0).contains(&distance),
        "distance must be between 0.1 and 20 m"
    );
    let words = robo_msgs::Words::new(thing.trim())
        .context("thing must name what to go to, such as \"printer\"")?;
    Ok(Step::Approach(words, distance))
}

/// The 3D model of a wheeled, flying or walking robot: none for an arm.
fn skin_of(robot: &RobotConfig) -> Option<&robo_msgs::Skin> {
    match &robot.kind {
        RobotKind::Mobile(m) => Some(&m.skin),
        RobotKind::Drone(d) => Some(&d.skin),
        RobotKind::Legged(l) => Some(&l.skin),
        RobotKind::Arm(_) => None,
    }
}

/// The step that turns the robot's 3D model to its body pose called `name`
/// and moves its arm, its own or one it carries, to its pose of that name:
/// either or both, as the robot has them. Or why it cannot: it has neither.
fn body_step(robot: &RobotConfig, name: &str) -> anyhow::Result<Step> {
    let name = name.trim();
    let body: Vec<&str> = match skin_of(robot) {
        Some(skin) => skin.poses.keys().map(String::as_str).collect(),
        None => Vec::new(),
    };
    let arm = robot.arm().map(|a| a.pose_names()).unwrap_or_default();
    if body.contains(&name) || arm.contains(&name) {
        return Ok(Step::Body(robo_msgs::Words::new(name)?));
    }
    let (body, arm) = (body.join(", "), arm.join(", "));
    let why = match (body.is_empty(), arm.is_empty()) {
        (true, true) => "this robot has no body poses yet".to_owned(),
        (false, true) => format!("this robot has no body pose '{name}'; its body poses are {body}"),
        (true, false) => format!("this robot has no pose '{name}'; its arm's poses are {arm}"),
        (false, false) => format!(
            "this robot has no pose '{name}'; its body poses are {body}, and its arm's poses \
             are {arm}"
        ),
    };
    bail!(why)
}

/// How many steps the `i`th robot has yet to do, with the one it does now.
/// The app forgets the last step once it began, so sitting down, or an arm
/// on its way to a pose, counts as one too.
fn steps_left(runner: &Runner, i: usize) -> usize {
    let pilot = runner.pilot(i);
    let doing = pilot.goal.is_some() && !pilot.done();
    let busy = pilot.busy() || pilot.brain.state() == State::Moving;
    pilot.goals.len() + usize::from(doing || busy)
}

/// A line from a program: the request, and the name of the robot that it is
/// for, if it names one. `start` and `connect` name a robot file instead.
fn addressed(line: &str) -> anyhow::Result<(Request, Option<String>)> {
    let mut value: Value = serde_json::from_str(line).context("not a valid request")?;
    let what = value.get("do").and_then(Value::as_str);
    let names_file = matches!(what, Some("start" | "connect"));
    let robot = match value.as_object_mut() {
        Some(fields) if !names_file => fields.remove("robot"),
        _ => None,
    };
    let name = match robot {
        Some(Value::String(name)) => Some(name),
        Some(_) => bail!("robot must be a robot's name, such as \"{MAIN}\""),
        None => None,
    };
    let request = serde_json::from_value(value).context("not a valid request")?;
    Ok((request, name))
}

/// Whether a program's `line` gives a real robot something to do: moves it,
/// its arms, its head or its tool, or switches its lights, as robo-serve
/// lets a robot move first for it. What is no valid request does nothing.
/// The app watches which robots a chat app moved with it.
pub fn gives_work(line: &str) -> bool {
    addressed(line).is_ok_and(|(request, _)| moves(&request))
}

/// The number of the robot called `name` among `names`, the first one first:
/// `lead` without a name.
fn robot_index(names: &[String], name: Option<&str>, lead: usize) -> anyhow::Result<usize> {
    let Some(name) = name else {
        return Ok(lead);
    };
    let same = |n: &String| n.eq_ignore_ascii_case(name.trim());
    match names.iter().position(same) {
        Some(i) => Ok(i),
        None => bail!(
            "There is no robot called '{name}' in this scene. Robots: {}.",
            names.join(", ")
        ),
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
        Some(a) => samples(&a.samples, a.rate),
        None => [Value::Null, json!(Audio::RATE)],
    }
}

/// The same for these samples, `rate` per second.
fn samples(samples: &[i16], rate: u32) -> [Value; 2] {
    let bytes: Vec<u8> = samples.iter().flat_map(|s| s.to_le_bytes()).collect();
    [json!(base64(&bytes)), json!(rate)]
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
        "fisheye": camera.fisheye,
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

/// The speed that a `drive` asking for `linear` and `turn` is given, within
/// `limits`, and a note if that is less than asked. No limits: an arm, which
/// cannot drive.
fn drive(
    limits: Option<Limits>,
    linear: [f64; 3],
    turn: f64,
) -> anyhow::Result<(Twist, Option<String>)> {
    let limits = limits.context("arms cannot drive")?;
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

/// Tells the speed limits kept to, for a `drive` that asked for more: on a
/// real robot, as slowed for it.
fn limited(l: &Limits) -> String {
    let [ahead, aside, climb, turn] = [l.ahead, l.aside, l.climb, l.turn].map(round);
    format!(
        "the speed was limited to what the robot may go now: up to {ahead} m/s ahead, {aside} \
         m/s sideways, {climb} m/s up and down, and {turn} rad/s turning"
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

/// Tells a program how the scene's doors, valves and other things are, in
/// `things`: by kind, then by name, each with its `value` (an angle in rad,
/// a height or a distance in metres, a gauge's value, a speed in m/s, or how
/// often a button was pressed) and whether it is `on`. Nothing for a scene
/// without them.
fn add_things(sim: &robo_sim::Simulation, state: &mut Value) {
    let readings = sim.thing_readings();
    if readings.is_empty() {
        return;
    }
    let mut things = serde_json::Map::new();
    for r in readings {
        let kind = things.entry(r.kind.name()).or_insert_with(|| json!({}));
        kind[r.name] = json!({"value": round(r.value), "on": r.on});
    }
    state["things"] = Value::Object(things);
}

/// What a program can use in a scene.
const THINGS: &str = "door, drawer, valve, gauge, button, conveyor, lift, trigger or dock";

/// A kind of thing in a scene, by its name, such as "door".
fn thing_kind(word: &str) -> anyhow::Result<robo_sim::scene::ThingKind> {
    let wrong = || format!("'{word}' is not a kind of thing that a program can use: {THINGS}");
    let kind = robo_sim::scene::ThingKind::parse(word);
    kind.filter(|k| k.named()).with_context(wrong)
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

/// `base` is where the arm's base is, in the frame of the goals of `go`.
fn readings(seen: &Sensors, chain: Option<&Chain>, base: Option<Isometry3<f64>>) -> [Value; 6] {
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
        let at = base? * chain.tool(&q);
        let at: [f64; 3] = at.translation.vector.into();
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

/// Whether the robot is an arm, carries one, or has none.
fn arm_kind(robot: &RobotConfig) -> Value {
    if robot.carried_arm().is_some() {
        json!("carried")
    } else if robot.arm().is_some() {
        json!("fixed")
    } else {
        Value::Null
    }
}

/// A camera as a program takes it: see [`Links::place`].
fn place(links: Option<&Links>, chain: Option<&Chain>, camera: &Camera, seen: &Sensors) -> Camera {
    match links.zip(chain) {
        Some((links, chain)) => links.place(camera, chain, seen),
        None => camera.clone(),
    }
}

/// Where the arm's base sits on the robot: at `mount` for an arm that it
/// carries. An arm robot's base is the robot's.
fn mount(robot: &RobotConfig) -> Isometry3<f64> {
    let Some(arm) = robot.carried_arm() else {
        return Isometry3::identity();
    };
    let turn = Vector3::z() * arm.mount_yaw.to_radians();
    Isometry3::new(Vector3::from(arm.mount), turn)
}

/// Where the arm's base is, in the frame of the goals of `go`: an arm robot's
/// own base, or for an arm that a robot carries, its mount on the robot,
/// where the robot believes that it is. None if that is not known.
fn arm_base(robot: &RobotConfig, at: Option<Pose>) -> Option<Isometry3<f64>> {
    if robot.carried_arm().is_none() {
        return Some(Isometry3::identity());
    }
    let at = at?;
    let [x, y, _] = at.position;
    let body = Isometry3::new(Vector3::new(x, y, 0.0), Vector3::z() * at.yaw());
    Some(body * mount(robot))
}

/// The links of the robot's arm, its own or the one it carries, for the
/// cameras on them.
struct Links {
    skeleton: Skeleton,
    names: Vec<String>,
    /// Where the arm's base sits on the robot.
    mount: Isometry3<f64>,
}

impl Links {
    /// None for a robot without an arm.
    fn of(robot: &RobotConfig) -> anyhow::Result<Option<Self>> {
        let Some(arm) = robot.arm() else {
            return Ok(None);
        };
        let urdf = urdf_rs::read_file(&arm.urdf)
            .with_context(|| format!("cannot read URDF file {}", arm.urdf.display()))?;
        Ok(Some(Self {
            skeleton: Skeleton::new(&urdf)?,
            names: urdf.links.iter().map(|l| l.name.clone()).collect(),
            mount: mount(robot),
        }))
    }

    /// A camera on a link of the arm (`on`) as if it were fixed on the robot
    /// where it is now, as a program takes it to tell where the things in its
    /// picture are. Without the joints' positions, as they are at 0. A camera
    /// on the body stays as it is. How it is turned around the way it looks
    /// is left out.
    fn place(&self, camera: &Camera, chain: &Chain, seen: &Sensors) -> Camera {
        let Some(link) = &camera.on else {
            return camera.clone();
        };
        let joints = seen.joints.as_ref();
        let value = |name: &str| {
            let q = joints.and_then(|j| j.positions_of([name]));
            q.map_or(0.0, |q| q[0])
        };
        let at = if link == "tool" {
            let q: Vec<f64> = chain.limits.iter().map(|l| value(&l.name)).collect();
            chain.tool(&q)
        } else {
            let Some(i) = self.names.iter().position(|n| n == link) else {
                return camera.clone();
            };
            self.skeleton.poses(value)[i]
        };
        let turn = UnitQuaternion::from_euler_angles(0.0, camera.tilt.to_radians(), 0.0);
        let turn = UnitQuaternion::from_euler_angles(0.0, 0.0, camera.yaw.to_radians()) * turn;
        let local = Isometry3::from_parts(Translation3::from(camera.position), turn);
        let at = self.mount * at * local;
        let ahead = at.rotation * Vector3::x();
        let mut placed = camera.clone();
        placed.position = at.translation.vector.into();
        placed.yaw = ahead.y.atan2(ahead.x).to_degrees();
        placed.tilt = (-ahead.z).atan2(ahead.x.hypot(ahead.y)).to_degrees();
        placed.on = None;
        placed
    }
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
        let mut guest = Guest::new(robot, scene.clone())?;
        // The scene's other robots, each with a brain of its own.
        for other in &scene.robots {
            let name = other.name.trim();
            let file = find_robot(data, &other.file)
                .with_context(|| format!("the scene's robot '{name}'"))?;
            let cfg = RobotConfig::load(file)?;
            runner.add_robot(&cfg, &scene, other.start)?;
            guest.add_robot(name, cfg)?;
        }
        runner.sim.set_seed(seed);
        runner.sim.set_faults(faults);
        let robots = runner.sim.robots();
        let mut run = Self {
            runner,
            guest,
            seen: vec![Sensors::default(); robots],
            touched: vec![false; robots],
        };
        // Until every sensor has reported once.
        run.step(0.1 + faults.delay)?;
        Ok(run)
    }

    /// Simulates `seconds`, and keeps what each robot's sensors measure.
    fn step(&mut self, seconds: f64) -> anyhow::Result<()> {
        let steps = (seconds * f64::from(STEPS_PER_SECOND)).round().max(1.0) as u64;
        self.touched.fill(false);
        for _ in 0..steps {
            let all = self.runner.step_all()?;
            for (i, new) in all.into_iter().enumerate() {
                if let Some(new) = new {
                    self.seen[i].update(new);
                }
                self.touched[i] |= self.runner.sim.robot_touches_obstacle_of(i);
            }
        }
        Ok(())
    }

    /// Does what the program asks of the robot called `robot`, or of the
    /// first one.
    fn answer(&mut self, request: Request, robot: Option<&str>) -> anyhow::Result<()> {
        let i = self.guest.ask_for(robot)?;
        let seat = &mut self.guest.seats[i];
        if let Some(seconds) = seat.act(&mut self.runner, &mut self.seen[i], request)? {
            self.step(seconds)?;
        }
        Ok(())
    }

    fn state(&self) -> Value {
        let i = self.guest.asked;
        let (seen, touched) = (&self.seen[i], self.touched[i]);
        self.guest.state(&self.runner, seen, touched)
    }

    fn picture(&self, name: Option<&str>) -> anyhow::Result<Value> {
        let i = self.guest.asked;
        self.guest.seats[i].picture(&self.runner, &self.seen[i], name)
    }

    fn thermal(&self, name: Option<&str>) -> anyhow::Result<Value> {
        let i = self.guest.asked;
        self.guest.seats[i].thermal(&self.runner, &self.seen[i], name)
    }

    fn photos(&self, names: &[String]) -> anyhow::Result<Value> {
        let i = self.guest.asked;
        self.guest.seats[i].photos(&self.runner, &self.seen[i], names)
    }

    fn sensing(&mut self, ask: &Sensing) -> anyhow::Result<(&'static str, Value)> {
        let seat = &mut self.guest.seats[self.guest.asked];
        ask.value(&self.runner.sim, seat.index, &seat.robot, &mut seat.events)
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

/// Simulates `seconds`, and keeps what the `i`th robot's sensors measure in
/// `seen`. Returns whether it touched an obstacle meanwhile.
fn simulate(
    runner: &mut Runner,
    seen: &mut Sensors,
    i: usize,
    seconds: f64,
) -> anyhow::Result<bool> {
    let steps = (seconds * f64::from(STEPS_PER_SECOND)).round().max(1.0) as u64;
    let mut touched = false;
    for _ in 0..steps {
        let new = match i {
            0 => runner.step()?,
            _ => runner.step_all()?.swap_remove(i),
        };
        if let Some(new) = new {
            seen.update(new);
        }
        touched |= runner.sim.robot_touches_obstacle_of(i);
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

/// A real robot that the caller connected and keeps up to date, as the app
/// does with each one that it shows: what a [`Guest`] needs to answer a
/// program for it.
pub struct Body<'a> {
    pub driver: &'a Driver,
    /// What its sensors measured last.
    pub seen: &'a Sensors,
    /// What its brain does now.
    pub view: &'a View,
    /// How many steps wait after the one that it does now.
    pub later: usize,
    /// Whether it does a step now.
    pub now: bool,
    /// Whether it may move: false while it only listens.
    pub driving: bool,
    /// Seconds since anything was heard from it. None if never.
    pub silence: Option<f64>,
    /// Nothing was heard from it for a while, or never: nothing is sent to
    /// it but `stop`.
    pub lost: bool,
    /// Whether its robot file names a speaker.
    pub speaker: bool,
    /// Seconds since the robots were connected.
    pub time: f64,
    /// Its cameras' newest pictures, as the driver reports them: of the
    /// first camera, depth camera and thermal camera, and of the others by
    /// their names. Borrowed, not copied.
    pub picture: Option<&'a Shot>,
    pub depth: Option<&'a Shot>,
    pub thermal: Option<&'a Shot>,
    pub pictures: &'a BTreeMap<String, Shot>,
    pub thermals: &'a BTreeMap<String, Shot>,
    /// Whether its robot file names a microphone, and what that heard
    /// lately, the newest last.
    pub microphone: bool,
    pub sound: Option<&'a Audio>,
    /// What its satellite positioning, compass and barometer said last,
    /// and where its heads that the app turns are.
    pub readings: &'a robo_link::Readings,
    /// The speed limits that its driver keeps to, slowed as chosen when it
    /// was let drive. None if not known: then the robot file's.
    pub limits: Option<Limits>,
}

/// A camera's newest picture, or why it cannot be shown, as the driver
/// reports it.
pub type Shot = Result<Arc<robo_link::Picture>, String>;

/// Why a request does not go to a real robot that is not heard.
const NOT_HEARD: &str = "is not heard, so nothing but stop is sent to it until it is heard again";

/// A real robot that a program in the app drives by hand stops when the
/// program asked nothing for this long, in seconds, and waits for no step:
/// as one that robo-serve drives does.
const UNASKED: f64 = 2.0;

/// The scene of a real robot without one: no places, no zones.
const NO_SCENE: &str = "name = \"none\"\nfloor = [1.0, 1.0]\n";

fn done(state: Value) -> String {
    json!({"ok": true, "state": state}).to_string()
}

fn failed(error: &anyhow::Error) -> String {
    json!({"ok": false, "error": format!("{error:#}")}).to_string()
}

/// Answers a program, such as one with `python/robosim.py`, with a
/// simulation that the caller owns and runs, as the app does with the one
/// that it shows. A request may name the robot that it is for, as
/// `"robot": "helper"`; without, it is for the lead robot: the first one,
/// unless [`Guest::lead_by`] chose another.
pub struct Guest {
    /// What it knows of each robot, the first one first.
    seats: Vec<Seat>,
    /// Their names: "main", then the scene's other robots.
    names: Vec<String>,
    /// The robot that the last request was for.
    asked: usize,
    /// The robot that a request without a name is for.
    lead: usize,
    /// When the program last asked something of a real robot, or its step
    /// ended.
    asked_at: Instant,
    /// Whether the program waits for a step of a real robot to end.
    waiting: bool,
}

impl Guest {
    pub fn new(robot: RobotConfig, scene: Scene) -> anyhow::Result<Self> {
        Ok(Self {
            seats: vec![Seat::new(0, robot, scene)?],
            names: vec![MAIN.to_owned()],
            asked: 0,
            lead: 0,
            asked_at: Instant::now(),
            waiting: false,
        })
    }

    /// Answers for the next robot of the simulation too, called `name`,
    /// made from `robot`.
    pub fn add_robot(&mut self, name: &str, robot: RobotConfig) -> anyhow::Result<()> {
        let first = &self.seats[0];
        let mut seat = Seat::new(self.seats.len(), robot, first.scene.clone())?;
        seat.captures.clone_from(&first.captures);
        self.seats.push(seat);
        self.names.push(name.to_owned());
        Ok(())
    }

    /// Makes the `i`th robot the one that a request without a name is for,
    /// such as the robot chosen in the app. Nothing if there is no such
    /// robot.
    pub fn lead_by(&mut self, i: usize) {
        if i < self.seats.len() {
            self.lead = i;
            self.asked = i;
        }
    }

    /// Tells the program why a step of the `robot`th robot failed, when the
    /// app took that from the runner to show it: so the program sees it, as
    /// it would without the app.
    pub fn step_failed(&mut self, robot: usize, why: String) {
        if let Some(seat) = self.seats.get_mut(robot) {
            seat.failed = Some(why);
        }
    }

    /// Adds a pose to the arm of the `robot`th robot, such as one that the
    /// app just saved, so that the program can move the arm to it by its
    /// name.
    pub fn add_pose(&mut self, robot: usize, name: &str, angles: &[f64]) {
        let Some(seat) = self.seats.get_mut(robot) else {
            return;
        };
        // "left/up" is the pose "up" of the arm called "left".
        if let Some((arm, pose)) = name.split_once('/')
            && let Some(more) = seat.robot.more_arms_mut()
            && let Some(other) = more.iter_mut().find(|a| a.name == arm)
        {
            other.poses.insert(pose.to_owned(), angles.to_vec());
            return;
        }
        if let Some(arm) = seat.robot.arm_mut() {
            arm.poses.insert(name.to_owned(), angles.to_vec());
        }
    }

    /// Adds a body pose to the 3D model of the `robot`th robot, such as one
    /// that the app just saved, so that the program can use it by its name.
    pub fn add_body_pose(&mut self, robot: usize, name: &str, angles: BTreeMap<String, f64>) {
        let seat = self.seats.get_mut(robot);
        if let Some(skin) = seat.and_then(|s| s.robot.skin_mut()) {
            skin.poses.insert(name.to_owned(), angles);
        }
    }

    /// The scene that it answers for, as its file has it.
    pub fn scene(&self) -> &Scene {
        &self.seats[0].scene
    }

    /// The data folder that its photos go in, if it was told one: see
    /// [`Guest::save_photos_in`].
    pub fn data_folder(&self) -> Option<&Path> {
        self.seats[0].captures.as_deref().and_then(Path::parent)
    }

    /// Tells the program to save its photos in the `captures` folder of
    /// this data folder.
    pub fn save_photos_in(&mut self, data: &Path) {
        for seat in &mut self.seats {
            seat.captures = Some(data.join("captures"));
        }
    }

    /// Which robot a line of the program is for: its number, the first one
    /// 0. Or the answer to send back, such as that there is no robot of the
    /// name it gives.
    pub fn robot_for(&self, line: &str) -> Result<usize, String> {
        let (_, name) = addressed(line).map_err(|e| failed(&e))?;
        let asked = robot_index(&self.names, name.as_deref(), self.lead);
        asked.map_err(|e| failed(&e))
    }

    /// The robot that the last line of the program was for.
    pub fn asked(&self) -> usize {
        self.asked
    }

    /// Takes the robot called `name` for what the program asks now, or the
    /// first without a name. Returns its number.
    fn ask_for(&mut self, name: Option<&str>) -> anyhow::Result<usize> {
        self.asked = robot_index(&self.names, name, self.lead)?;
        Ok(self.asked)
    }

    /// Answers one line of the program. `seen` is what the sensors of the
    /// robot that it is for measured last: see [`Guest::robot_for`].
    pub fn answer(&mut self, runner: &mut Runner, seen: &mut Sensors, line: &str) -> Answer {
        (self.respond(runner, seen, line)).unwrap_or_else(|e| Answer::Now(failed(&e)))
    }

    /// The answer once the simulation ran as long as [`Answer::After`] said,
    /// with what the sensors of [`Guest::asked`] measured.
    pub fn reply(&self, runner: &Runner, seen: &Sensors) -> String {
        let touched = runner.sim.robot_touches_obstacle_of(self.asked);
        done(self.state(runner, seen, touched))
    }

    /// The newest value of everything that the program plotted, by name, if
    /// it plotted something since the last call. The app draws them.
    pub fn take_plots(&mut self) -> Option<Vec<(String, f64)>> {
        let mut all: Option<Vec<(String, f64)>> = None;
        for seat in &mut self.seats {
            if let Some(values) = seat.take_plots() {
                all.get_or_insert_default().extend(values);
            }
        }
        all
    }

    /// Answers one line of the program for a real robot, which the caller
    /// drives and keeps up to date: `body` is the one that the line is for,
    /// see [`Guest::robot_for`], or None if it is not connected. An
    /// [`Answer::After`] waits that long in real time.
    pub fn answer_real(&mut self, body: Option<&Body<'_>>, line: &str) -> Answer {
        self.asked_at = Instant::now();
        let answer = self.respond_real(body, line);
        let answer = answer.unwrap_or_else(|e| Answer::Now(failed(&e)));
        self.waiting = matches!(answer, Answer::After(_));
        answer
    }

    /// The answer once the time that [`Answer::After`] said has passed, for
    /// the real robot of [`Guest::asked`].
    pub fn reply_real(&mut self, body: Option<&Body<'_>>) -> String {
        (self.asked_at, self.waiting) = (Instant::now(), false);
        let name = &self.names[self.asked];
        let seat = &mut self.seats[self.asked];
        let hearing = seat.hearing.take();
        let state = match body {
            Some(body) if body.lost => Err(anyhow::anyhow!("'{name}' {NOT_HEARD}")),
            Some(body) => Ok(seat.real_state(body, &self.names)),
            None => Err(anyhow::anyhow!("'{name}' is not connected")),
        };
        let mut state = match state {
            Ok(state) => state,
            Err(e) => return failed(&e),
        };
        // What the microphone heard while the program waited: the end of
        // what came lately.
        if let (Some(seconds), Some(body)) = (hearing, body) {
            let [audio, rate] = match body.sound {
                Some(a) => {
                    let wanted = (seconds * f64::from(a.rate)).ceil() as usize;
                    let from = a.samples.len().saturating_sub(wanted);
                    samples(&a.samples[from..], a.rate)
                }
                None => sound(None),
            };
            state["audio"] = audio;
            state["rate"] = rate;
        }
        done(state)
    }

    /// How the program drives the `robot`th real robot by hand, if it does:
    /// the caller sends it again and again, as a real robot needs, while
    /// the robot is heard. None once the program asked nothing for 2 s
    /// without a step to wait for: see [`Guest::neglects`].
    pub fn manual_of(&self, robot: usize) -> Option<Twist> {
        self.seats.get(robot)?.manual.filter(|_| self.attended())
    }

    /// The last goal that the program gave the `robot`th robot, real or
    /// simulated, once it was taken: how many it gave that robot so far, the
    /// position in metres, in the frame of the robot's goals (the scene's,
    /// or a real robot's map), and the orientation as x, y, z, w. That is
    /// all zero for a goal of any heading, and points straight down for an
    /// arm's tool with `down`. None before the first.
    pub fn goal_of(&self, robot: usize) -> Option<(u32, [f64; 3], [f64; 4])> {
        self.seats.get(robot)?.goal
    }

    /// Whether the program drives the `robot`th real robot by hand, but
    /// asked nothing for 2 s and waits for no step, as when it hangs: the
    /// caller stops the robot then, and forgets the twist.
    pub fn neglects(&self, robot: usize) -> bool {
        let manual = self.seats.get(robot).is_some_and(|s| s.manual.is_some());
        manual && !self.attended()
    }

    /// Forgets how the program drove the `robot`th real robot by hand, such
    /// as when somebody stopped it, or it was not heard: it does not go on
    /// until the program drives it again.
    pub fn forget_manual(&mut self, robot: usize) {
        if let Some(seat) = self.seats.get_mut(robot) {
            seat.manual = None;
        }
    }

    /// Whether the program asked something lately, or waits for a step.
    fn attended(&self) -> bool {
        self.waiting || self.asked_at.elapsed().as_secs_f64() < UNASKED
    }

    fn respond_real(&mut self, body: Option<&Body<'_>>, line: &str) -> anyhow::Result<Answer> {
        let (request, robot) = addressed(line)?;
        let i = self.ask_for(robot.as_deref())?;
        let name = &self.names[i];
        let body = body.with_context(|| format!("'{name}' is not connected"))?;
        self.seats[i].respond_real(body, request, &self.names)
    }

    fn respond(
        &mut self,
        runner: &mut Runner,
        seen: &mut Sensors,
        line: &str,
    ) -> anyhow::Result<Answer> {
        let (request, robot) = addressed(line)?;
        let i = self.ask_for(robot.as_deref())?;
        self.seats[i].respond(runner, seen, request, &self.names)
    }

    /// The state of the robot that the last request was for.
    fn state(&self, runner: &Runner, seen: &Sensors, touched: bool) -> Value {
        self.seats[self.asked].state(runner, seen, touched, &self.names)
    }
}

/// What a guest knows of one robot of the simulation.
struct Seat {
    /// Its number in the simulation: 0 for the first.
    index: usize,
    robot: RobotConfig,
    /// Where there is room to put a carried robot down.
    scene: Scene,
    /// Of its arm: its own, or the one it carries.
    chain: Option<Chain>,
    links: Option<Links>,
    /// The newest value of everything that the program plotted.
    plotted: BTreeMap<String, f64>,
    /// Whether it plotted something since [`Seat::take_plots`].
    fresh: bool,
    /// For the answer to the last request, such as that `drive` was limited.
    note: Option<String>,
    /// Where the program saves photos, if that is known.
    captures: Option<PathBuf>,
    /// Why a step failed, once the app took that from the runner to show
    /// it, until the program gives the next step.
    failed: Option<String>,
    /// How a real robot is driven by hand, which the caller repeats.
    manual: Option<Twist>,
    /// How long a real robot's microphone listens for the program's `hear`,
    /// in seconds, until the answer.
    hearing: Option<f64>,
    /// The last goal that the program gave it: see [`Guest::goal_of`].
    goal: Option<(u32, [f64; 3], [f64; 4])>,
    /// What its event cameras saw last, for a program's `events`.
    events: EventMemories,
}

impl Seat {
    fn new(index: usize, robot: RobotConfig, scene: Scene) -> anyhow::Result<Self> {
        let chain = robot.arm().map(Chain::of).transpose()?;
        let links = Links::of(&robot)?;
        Ok(Self {
            index,
            robot,
            scene,
            chain,
            links,
            plotted: BTreeMap::new(),
            fresh: false,
            note: None,
            captures: None,
            failed: None,
            manual: None,
            hearing: None,
            goal: None,
            events: Vec::new(),
        })
    }

    /// Keeps `goal` as the last one given, counted.
    fn sent(&mut self, goal: &Pose) {
        let count = self.goal.map_or(0, |(c, ..)| c).wrapping_add(1);
        self.goal = Some((count, goal.position, goal.orientation));
    }

    /// Gives the runner a step to do after those it has, such as sitting
    /// down. A step that failed before is forgotten.
    fn queue(&mut self, runner: &mut Runner, step: Step) {
        let pilot = runner.pilot_mut(self.index);
        pilot.manual = None;
        (pilot.failed, self.failed) = (None, None);
        pilot.goals.push_back(step);
    }

    /// Answers a request of the program. `names`: of every robot.
    fn respond(
        &mut self,
        runner: &mut Runner,
        seen: &mut Sensors,
        request: Request,
        names: &[String],
    ) -> anyhow::Result<Answer> {
        let [look, feel] = asked_cameras(&request);
        let photo = asked_photos(&request);
        let (say, hear) = talks(&request);
        let sensing = Sensing::of(&request);
        if let Some(seconds) = self.act(runner, seen, request)? {
            return Ok(Answer::After(seconds));
        }
        let touched = runner.sim.robot_touches_obstacle_of(self.index);
        let mut state = self.state(runner, seen, touched, names);
        if let Some(name) = look {
            state["picture"] = self.picture(runner, seen, name.as_deref())?;
        }
        if let Some(name) = feel {
            state["thermal"] = self.thermal(runner, seen, name.as_deref())?;
        }
        if let Some(names) = photo {
            state["photos"] = self.photos(runner, seen, &names)?;
            let captures = self.captures.as_ref().map(|c| c.to_string_lossy());
            state["captures"] = json!(captures);
        }
        if let Some(ask) = sensing {
            let robot = &self.robot;
            let (key, value) = ask.value(&runner.sim, self.index, robot, &mut self.events)?;
            state[key] = value;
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
                let pilot = runner.pilot_mut(self.index);
                pilot.manual = None;
                if straight {
                    pilot.brain.set_line(goal);
                } else {
                    pilot.brain.set_goal(goal);
                }
                self.sent(&goal);
            }
            Request::Drive { linear, turn } => {
                // As a real robot is limited.
                let (twist, note) = drive(limits::of(&self.robot.kind), linear, turn)?;
                let pilot = runner.pilot_mut(self.index);
                pilot.brain.cancel();
                pilot.manual = Some(twist);
                self.note = note;
            }
            Request::Joints { positions, seconds } => {
                self.move_joints(runner, seen, positions, seconds)?
            }
            Request::Grip { close } => {
                ensure!(self.chain.is_some(), "this robot has no arm");
                runner.pilot_mut(self.index).brain.grip(close);
            }
            Request::ToolOn => {
                ensure!(self.chain.is_some(), "this robot has no arm");
                runner.pilot_mut(self.index).brain.grip(true);
            }
            Request::ToolOff => {
                ensure!(self.chain.is_some(), "this robot has no arm");
                runner.pilot_mut(self.index).brain.grip(false);
            }
            Request::UseTool { name, .. } => {
                let tool = tool_of(&self.robot, &name)?;
                if let Some(chain) = &mut self.chain {
                    chain.set_tool(&tool);
                }
                let tool = robo_msgs::ToolName::new(&name)?;
                runner.pilot_mut(self.index).brain.use_tool(tool);
            }
            Request::Stop => {
                let pilot = runner.pilot_mut(self.index);
                pilot.manual = None;
                pilot.forget_steps();
                pilot.brain.cancel();
            }
            Request::Faults { faults } => {
                faults.check()?;
                runner.sim.set_faults(faults);
            }
            Request::Carry { far } => {
                let fixed = matches!(self.robot.kind, RobotKind::Arm(_));
                ensure!(!fixed, "arms stand where they are fixed");
                ensure!(
                    (0.0..=20.0).contains(&far),
                    "far must be between 0 and 20 m"
                );
                runner.carry_now_of(self.index, &self.scene, far);
            }
            Request::Hear { seconds } => check_hearing(seconds)?,
            Request::Plot { values } => self.plot(values)?,
            Request::Sit => self.queue(runner, Step::Sit),
            Request::Stand => self.queue(runner, Step::Stand),
            Request::Pose { name } => {
                let step = pose_step(&self.robot, &name)?;
                self.queue(runner, step);
            }
            Request::OtherArm {
                arm,
                positions,
                seconds,
                pose,
                tool_on,
                use_tool,
                fitted,
                to,
                down,
            } => {
                let order = OtherOrder {
                    positions,
                    seconds,
                    pose,
                    tool_on,
                    use_tool,
                    fitted,
                    to,
                    down,
                };
                self.other_arm(runner, seen, &arm, order)?;
            }
            Request::Approach { thing, distance } => {
                let step = approach_step(&thing, distance)?;
                self.queue(runner, step);
            }
            Request::Body { name } => {
                let step = body_step(&self.robot, &name)?;
                self.queue(runner, step);
            }
            Request::Thing {
                kind,
                name,
                act,
                value,
            } => {
                let kind = thing_kind(&kind)?;
                runner.sim.use_thing(kind, &name, &act, value)?;
            }
            Request::Look { .. } | Request::Feel { .. } | Request::Say { .. } => {}
            Request::Photo { .. } | Request::State => {}
            Request::Labels { .. } | Request::Radar { .. } | Request::Gas { .. } => {}
            Request::Sound | Request::Encoders | Request::Battery | Request::Events { .. } => {}
            Request::Light {
                name,
                on,
                colour,
                brightness,
            } => set_light(&mut runner.sim, self.index, &name, on, colour, brightness)?,
            Request::PanTilt { name, pan, tilt } => {
                runner.sim.aim_head_of(self.index, &name, pan, tilt)?;
            }
            Request::LookAt { name, at } => {
                runner.sim.look_at_of(self.index, &name, at)?;
            }
            Request::ExportRun(_) => bail!(APP_ONLY),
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
    fn take_plots(&mut self) -> Option<Vec<(String, f64)>> {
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
    fn picture(
        &self,
        runner: &Runner,
        seen: &Sensors,
        name: Option<&str>,
    ) -> anyhow::Result<Value> {
        let robot = &self.robot;
        let (camera, _) = pick(robot.cameras(), robot.camera().0, "camera", name)?;
        let look = runner.sim.look_of(self.index, &camera);
        let size = [look.width, look.height];
        // A colour camera, such as a webcam, measures no depth.
        let depth = camera.depth.then_some(look.depth.as_slice());
        let placed = place(self.links.as_ref(), self.chain.as_ref(), &camera, seen);
        let mut out = picture(size, &look.rgba, depth, &placed);
        let things: Vec<Value> = (look.things.iter())
            .map(|t| json!({"name": t.name, "area": t.area, "pixels": t.pixels}))
            .collect();
        out["things"] = json!(things);
        // From a webcam or a ROS 2 topic, in the place of the simulated one.
        if runner.sim.is_live_of(self.index, &camera) {
            out["live"] = json!(true);
        }
        Ok(out)
    }

    /// What the thermal camera called `name`, or the first, feels: how warm
    /// each pixel is, in °C, and a picture that is white where it is warm.
    fn thermal(
        &self,
        runner: &Runner,
        seen: &Sensors,
        name: Option<&str>,
    ) -> anyhow::Result<Value> {
        let usual = thermal_camera(&self.robot);
        let (camera, _) = pick(self.robot.thermals(), usual, "thermal camera", name)?;
        let heat = runner.sim.feel_of(self.index, &camera);
        let grey = |c: f32| ((c - 15.0) / 22.0 * 255.0).clamp(0.0, 255.0) as u8;
        let rgba: Vec<u8> = (heat.celsius.iter())
            .flat_map(|c| [grey(*c), grey(*c), grey(*c), 255])
            .collect();
        let placed = place(self.links.as_ref(), self.chain.as_ref(), &camera, seen);
        let mut out = picture([heat.width, heat.height], &rgba, None, &placed);
        let celsius: Vec<f64> = (heat.celsius.iter())
            .map(|c| (f64::from(*c) * 10.0).round() / 10.0)
            .collect();
        out["celsius"] = json!(celsius);
        Ok(out)
    }

    /// A picture of each camera that `photo` asks for, without depth.
    fn photos(&self, runner: &Runner, seen: &Sensors, names: &[String]) -> anyhow::Result<Value> {
        let mut photos = Vec::new();
        for name in photo_cameras(&self.robot, names)? {
            let mut photo = self.picture(runner, seen, name.as_deref())?;
            photo["depth"] = Value::Null;
            photos.push(photo);
        }
        Ok(json!(photos))
    }

    fn move_joints(
        &self,
        runner: &mut Runner,
        seen: &mut Sensors,
        to: BTreeMap<String, f64>,
        seconds: f64,
    ) -> anyhow::Result<()> {
        let chain = self.chain.as_ref().context("this robot has no arm")?;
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
        let brain = &mut runner.pilot_mut(self.index).brain;
        if brain.state() == State::Moving {
            // Its own command to stop would come after this one.
            brain.cancel();
            simulate(runner, seen, self.index, 0.05)?;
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
        let command = Command::Trajectory(trajectory);
        runner.sim.command_to(self.index, &command)
    }

    /// Does what the program asks of one of the arms that the robot carries
    /// beside its first, called `arm`: see `Request::OtherArm`.
    fn other_arm(
        &mut self,
        runner: &mut Runner,
        seen: &mut Sensors,
        arm: &str,
        order: OtherOrder,
    ) -> anyhow::Result<()> {
        let more = self.robot.more_arms();
        let Some(k) = more.iter().position(|a| a.name == arm) else {
            let names: Vec<&str> = more.iter().map(|a| a.name.as_str()).collect();
            bail!(
                "the robot has no other arm called '{arm}'; its other arms: {}",
                names.join(", ")
            );
        };
        let cfg = &more[k];
        let (i, k) = (self.index, k + 1);
        if let Some(to) = order.positions {
            let chain = Chain::of(cfg)?;
            let seconds = order.seconds.unwrap_or(2.0);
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
            let brain = &mut runner.pilot_mut(i).brain;
            if brain.state() == State::Moving {
                // Its own command to stop would come after this one.
                brain.cancel();
                simulate(runner, seen, i, 0.05)?;
            }
            // Its joints go by "<arm>/<joint>".
            let (joint_names, positions) = (to.into_iter())
                .map(|(name, q)| (format!("{arm}/{name}"), q))
                .unzip();
            let trajectory = JointTrajectory {
                joint_names,
                points: vec![JointTrajectoryPoint {
                    positions,
                    time_from_start: Time::from_secs(seconds),
                    ..Default::default()
                }],
                ..Default::default()
            };
            runner.sim.command_to(i, &Command::Trajectory(trajectory))?;
        }
        if let Some(tool) = order.use_tool {
            ensure!(
                cfg.tool(&tool).is_some(),
                "the arm '{arm}' has no tool '{tool}'"
            );
            let tool = robo_msgs::ToolName::new(&tool)?;
            runner.sim.arm_use_tool_of(i, k, tool)?;
        }
        if let Some(on) = order.tool_on {
            runner.sim.arm_tool_on_of(i, k, on)?;
        }
        if let Some(pose) = order.pose {
            let pose = pose.trim();
            if cfg.pose(pose).is_none() && pose != robo_msgs::STOW_POSE {
                let names = cfg.pose_names().join(", ");
                bail!("the arm '{arm}' has no pose '{pose}'; its poses are {names}");
            }
            let step = Step::Pose(robo_msgs::Words::new(&format!("{arm}/{pose}"))?);
            self.queue(runner, step);
        }
        if let Some(to) = order.to {
            let goal = goal(to, None, order.down)?;
            let pilot = runner.pilot_mut(i);
            pilot.manual = None;
            pilot.brain.set_line_of(k, goal);
            self.sent(&goal);
        }
        Ok(())
    }

    /// What the program is told of the robot. `names`: of every robot.
    fn state(&self, runner: &Runner, seen: &Sensors, touched: bool, names: &[String]) -> Value {
        let truth = runner.sim.truth_of(self.index);
        let pilot = runner.pilot(self.index);
        // As the brain takes goals.
        let brain = &pilot.brain;
        let believed = brain.pose().or(seen.odom.as_ref().map(|o| o.pose));
        let base = arm_base(&self.robot, believed);
        let [odom, scan, joints, tool, imu, ranges] = readings(seen, self.chain.as_ref(), base);
        let estimate = (brain.pose())
            .map(|p| json!({"position": p.position.map(round), "heading": round(p.yaw())}));
        let mut state = json!({
            "robot": self.robot.name,
            "robots": names,
            "arm": arm_kind(&self.robot),
            "real": false,
            "time": runner.sim.time(),
            "status": status(brain.state(), pilot.manual.is_some()),
            "reason": brain.reason(),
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
            "steps": steps_left(runner, self.index),
            "failed": pilot.failed.as_ref().or(self.failed.as_ref()),
        });
        add_sensors(&self.robot, seen, &mut state);
        add_tools(&self.robot, brain.tool(), &mut state);
        add_more_arms(&self.robot, Some((&runner.sim, self.index)), &mut state);
        add_more_tools(&self.robot, &runner.sim, self.index, believed, &mut state);
        if let Some(devices) = devices_value(&runner.sim, self.index) {
            state["devices"] = devices;
        }
        add_things(&runner.sim, &mut state);
        if let Some(note) = runner.sim.tool_of(self.index).and_then(|t| t.note) {
            state["tool_note"] = json!(note);
        }
        if let Some(note) = &self.note {
            state["note"] = json!(note);
        }
        state
    }

    /// Answers a request of the program for a real robot, which the caller
    /// drives. `names`: of every robot.
    fn respond_real(
        &mut self,
        body: &Body<'_>,
        request: Request,
        names: &[String],
    ) -> anyhow::Result<Answer> {
        let name = &names[self.index];
        let stop = matches!(request, Request::Stop);
        ensure!(stop || !body.lost, "'{name}' {NOT_HEARD}");
        let [look, feel] = asked_cameras(&request);
        let photo = asked_photos(&request);
        let (say, hear) = talks(&request);
        let sensing = Sensing::of(&request);
        if let Some(seconds) = self.act_real(body, request, name)? {
            return Ok(Answer::After(seconds));
        }
        let mut state = self.real_state(body, names);
        if let Some(ask) = sensing {
            let (key, value) = real_sensing(&ask, &self.robot, body.readings)?;
            state[key] = value;
        }
        if let Some(camera) = look {
            state["picture"] = self.real_picture(body, camera.as_deref())?;
        }
        if let Some(camera) = feel {
            state["thermal"] = self.real_thermal(body, camera.as_deref())?;
        }
        if let Some(cameras) = photo {
            state["photos"] = self.real_photos(body, &cameras)?;
            let captures = self.captures.as_ref().map(|c| c.to_string_lossy());
            state["captures"] = json!(captures);
        }
        if say {
            state["spoken"] = json!(body.speaker);
        }
        // Without a microphone, nothing was heard.
        if hear {
            let [audio, rate] = sound(None);
            state["audio"] = audio;
            state["rate"] = rate;
        }
        Ok(Answer::Now(done(state)))
    }

    /// Checks what the program asks of a real robot before it is let move
    /// for that: a request that is refused does not let it move.
    fn check_real(&self, request: &Request) -> anyhow::Result<()> {
        match request {
            Request::Go {
                to, heading, down, ..
            } => {
                goal(*to, *heading, *down)?;
            }
            Request::Grip { .. } | Request::ToolOn | Request::ToolOff => {
                ensure!(self.chain.is_some(), "this robot has no arm");
            }
            Request::UseTool { name: tool, fitted } => {
                tool_of(&self.robot, tool)?;
                let changer = self.robot.arm().is_some_and(|a| a.changer.is_some());
                ensure!(changer, robo_msgs::NO_CHANGER);
                ensure!(
                    *fitted,
                    "fit the {tool} by hand first, then say so: robot.use_tool asks for it"
                );
            }
            Request::Pose { name } => {
                pose_step(&self.robot, name)?;
            }
            _ => {}
        }
        Ok(())
    }

    /// Does what the program asks of a real robot, called `name`. Returns
    /// how long to wait before the answer, if it asked for that.
    fn act_real(
        &mut self,
        body: &Body<'_>,
        request: Request,
        name: &str,
    ) -> anyhow::Result<Option<f64>> {
        self.note = None;
        self.hearing = None;
        self.check_real(&request)?;
        let driver = body.driver;
        match request {
            // The app's own robots, connected already.
            Request::Start { .. } | Request::Connect { .. } => {}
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
                allowed(body, name)?;
                let step = if straight {
                    Step::Line(goal)
                } else {
                    Step::Go(goal)
                };
                (self.manual, self.failed) = (None, None);
                driver.go(vec![step]);
                self.sent(&goal);
            }
            Request::Drive { linear, turn } => {
                // The driver keeps to the speed that the app chose: so does
                // the twist, and the note tells that speed.
                let kept = body.limits.or_else(|| limits::of(&self.robot.kind));
                let (twist, note) = drive(kept, linear, turn)?;
                allowed(body, name)?;
                driver.manual(twist);
                self.manual = Some(twist);
                self.note = note;
            }
            Request::Joints { .. } => {
                bail!("a real arm moves its tool with go, so that it avoids obstacles")
            }
            Request::Grip { close } => self.real_tool(body, name, close)?,
            Request::ToolOn => self.real_tool(body, name, true)?,
            Request::ToolOff => self.real_tool(body, name, false)?,
            Request::UseTool { name: tool, .. } => {
                // Checked above.
                let fit = tool_of(&self.robot, &tool)?;
                allowed(body, name)?;
                if let Some(chain) = &mut self.chain {
                    chain.set_tool(&fit);
                }
                let tool = robo_msgs::ToolName::new(&tool)?;
                driver.go_later(Step::UseTool(tool));
            }
            Request::Stop => {
                self.manual = None;
                driver.stop();
            }
            Request::Faults { .. } => bail!("only simulated sensors can be made worse"),
            Request::Carry { .. } => bail!("only a simulated robot can be carried away"),
            // Answered with the state.
            Request::Look { .. } | Request::Feel { .. } | Request::Photo { .. } => {}
            // The caller keeps what the microphone heard: the answer takes
            // the end of that once the time has passed.
            Request::Hear { seconds } => {
                check_hearing(seconds)?;
                if body.microphone {
                    self.hearing = Some(seconds);
                    return Ok(Some(seconds));
                }
            }
            Request::Say { text } => {
                if body.speaker {
                    driver.say(text);
                }
            }
            // The app draws them.
            Request::Plot { values } => self.plot(values)?,
            Request::Sit => self.real_later(body, name, Step::Sit)?,
            Request::Stand => self.real_later(body, name, Step::Stand)?,
            Request::Pose { name: pose } => {
                let step = pose_step(&self.robot, &pose)?;
                self.real_later(body, name, step)?;
            }
            Request::OtherArm {
                arm,
                positions,
                seconds,
                pose,
                tool_on,
                use_tool,
                fitted,
                to,
                down,
            } => {
                let order = OtherOrder {
                    positions,
                    seconds,
                    pose,
                    tool_on,
                    use_tool,
                    fitted,
                    to,
                    down,
                };
                self.real_other_arm(body, name, &arm, order)?;
            }
            Request::Approach { thing, distance } => {
                approach_step(&thing, distance)?;
                let why = format!(
                    "a real robot needs a detector to go to '{thing}': find it first, such as \
                     with robot.find(\"{thing}\", robosim.Yolo()), and then go there"
                );
                bail!(why);
            }
            // The body never moves: the program hears so. An arm with a pose
            // of that name goes to it, as with `Pose`.
            Request::Body { name: pose } => {
                let step = body_step(&self.robot, &pose)?;
                let arm = self.robot.arm();
                if arm.is_some_and(|a| a.pose(pose.trim()).is_some()) {
                    self.real_later(body, name, step)?;
                } else {
                    self.note = Some(NO_BODY.to_owned());
                }
            }
            Request::State => {}
            Request::Thing { .. } => {
                bail!("a scene's doors, valves, buttons and lifts are only in a simulation")
            }
            Request::Labels { .. } => bail!(SIMULATED_SENSING),
            // Answered with the state, from what the robot said last.
            Request::Radar { .. } | Request::Gas { .. } | Request::Sound => {}
            Request::Encoders | Request::Battery | Request::Events { .. } => {}
            Request::ExportRun(_) => bail!(APP_ONLY),
            // Only those that the robot file lets the app command.
            Request::Light {
                name: light,
                on,
                colour,
                brightness,
            } => {
                let lights = self.robot.lights();
                let found = match light.trim() {
                    "" => lights.first(),
                    light => lights.iter().find(|l| l.called() == light),
                };
                let found = found.with_context(|| format!("the robot has no light '{light}'"))?;
                ensure!(
                    brightness.is_none_or(|b| (0.0..=1.0).contains(&b)),
                    "brightness must be from 0 to 1"
                );
                if found.command {
                    allowed(body, name)?;
                    body.driver.light(found.called(), on, colour);
                    // On `<name>/brightness`, as a std_msgs/Float32.
                    if let Some(share) = brightness {
                        body.driver.brightness(found.called(), share);
                    }
                } else {
                    self.note = Some(SIMULATED_ONLY.to_owned());
                }
            }
            Request::PanTilt {
                name: head,
                pan,
                tilt,
            } => {
                let heads = self.robot.pan_tilts();
                let found = match head.trim() {
                    "" => heads.first(),
                    head => heads.iter().find(|h| h.name == head),
                };
                let found = found.with_context(|| format!("the robot has no head '{head}'"))?;
                if found.command {
                    allowed(body, name)?;
                    body.driver.turn_head(&found.name, pan, tilt);
                } else {
                    self.note = Some(SIMULATED_ONLY.to_owned());
                }
            }
            // From where the robot is thought to be, as pan_tilt turns it.
            Request::LookAt { name: look, at } => {
                let robot = body.view.pose.or(body.seen.odom.as_ref().map(|o| o.pose));
                let robot = robot.context("where the robot is, is not known yet")?;
                let (head, [pan, tilt]) = aim_head(&self.robot, &look, at, &robot)?;
                let heads = self.robot.pan_tilts();
                if heads.iter().any(|h| h.name == head && h.command) {
                    allowed(body, name)?;
                    body.driver.turn_head(&head, pan, tilt);
                } else {
                    self.note = Some(SIMULATED_ONLY.to_owned());
                }
            }
        }
        Ok(None)
    }

    /// Does what the program asks of one of the arms beside the first of a
    /// real robot, called `arm`, when its connection moves it: to one of its
    /// poses, after the steps that the robot has, as the first arm goes, and
    /// its tool on or off. As for the first arm, a real arm moves to poses,
    /// so that it avoids obstacles, and somebody fits its tools by hand.
    fn real_other_arm(
        &mut self,
        body: &Body<'_>,
        name: &str,
        arm: &str,
        order: OtherOrder,
    ) -> anyhow::Result<()> {
        ensure!(
            robo_link::moves_other_arms(&self.robot),
            OTHER_ARMS_SIMULATED
        );
        let more = self.robot.more_arms();
        let Some(cfg) = more.iter().find(|a| a.name == arm) else {
            let names: Vec<&str> = more.iter().map(|a| a.name.as_str()).collect();
            bail!(
                "the robot has no other arm called '{arm}'; its other arms: {}",
                names.join(", ")
            );
        };
        ensure!(
            order.to.is_none(),
            "a real arm beside the first moves with move_joints or pose, so that it avoids \
             obstacles"
        );
        // As for the first arm: somebody fits a real arm's tools by hand.
        let tool = match order.use_tool.as_deref() {
            Some(tool) => {
                ensure!(
                    cfg.tool(tool).is_some(),
                    "the arm '{arm}' has no tool '{tool}'"
                );
                ensure!(cfg.changer.is_some(), robo_msgs::NO_CHANGER);
                ensure!(
                    order.fitted,
                    "fit the {tool} by hand first, then say so: arm.use_tool asks for it"
                );
                Some(robo_msgs::ToolName::new(tool)?)
            }
            None => None,
        };
        // Joint by joint, as to a pose, so that it avoids obstacles.
        let joints = match &order.positions {
            Some(to) => Some(other_joints(cfg, arm, to, body.seen)?),
            None => None,
        };
        let step = match order.pose.as_deref().map(str::trim) {
            Some(pose) if cfg.pose(pose).is_none() && pose != robo_msgs::STOW_POSE => {
                let names = cfg.pose_names().join(", ");
                bail!("the arm '{arm}' has no pose '{pose}'; its poses are {names}");
            }
            Some(pose) => Some(Step::Pose(robo_msgs::Words::new(&format!("{arm}/{pose}"))?)),
            None => None,
        };
        allowed(body, name)?;
        if let Some(q) = joints {
            let pose = format!("{arm}/{}", robo_msgs::HAND_POSE);
            body.driver.add_pose(&pose, &q);
            let step = Step::Pose(robo_msgs::Words::new(&pose)?);
            self.real_later(body, name, step)?;
        }
        if let Some(step) = step {
            self.real_later(body, name, step)?;
        }
        if let Some(tool) = tool {
            body.driver.other_arm_tool(arm, Command::UseTool(tool));
        }
        if let Some(on) = order.tool_on {
            body.driver.other_arm_tool(arm, Command::Gripper(on));
        }
        Ok(())
    }

    /// Gives a real robot a step to do after those it has.
    fn real_later(&mut self, body: &Body<'_>, name: &str, step: Step) -> anyhow::Result<()> {
        allowed(body, name)?;
        (self.manual, self.failed) = (None, None);
        body.driver.go_later(step);
        Ok(())
    }

    /// Turns a real arm's tool on or off, after the steps that it has.
    fn real_tool(&mut self, body: &Body<'_>, name: &str, on: bool) -> anyhow::Result<()> {
        // Whether it has an arm was checked before.
        allowed(body, name)?;
        body.driver.go_later(Step::Grip(on));
        Ok(())
    }

    /// The camera's newest picture, with the depth camera's if it is as large.
    fn real_picture(&self, body: &Body<'_>, name: Option<&str>) -> anyhow::Result<Value> {
        let robot = &self.robot;
        let (camera, first) = pick(robot.cameras(), robot.camera().0, "camera", name)?;
        let shown = match first {
            true => body.picture,
            false => body.pictures.get(&camera.name),
        };
        let shown = match shown {
            Some(Ok(p)) => p,
            Some(Err(e)) => bail!("{e}"),
            None if first => bail!(NO_PICTURE),
            None => bail!("no picture came from the camera '{}' yet", camera.name),
        };
        let size = [shown.width, shown.height];
        let depth = match body.depth {
            Some(Ok(d)) if [d.width, d.height] == size && !d.metres.is_empty() => Some(&d.metres),
            _ => None,
        };
        // Only for the first camera, if it measures depth.
        let depth = depth.filter(|_| first && camera.depth);
        let depth = depth.map(|d| d.as_slice());
        let (links, chain) = (self.links.as_ref(), self.chain.as_ref());
        let placed = place(links, chain, &camera, body.seen);
        Ok(picture(size, &shown.rgba, depth, &placed))
    }

    /// The thermal camera's newest picture. Real thermal cameras send
    /// pictures, in which how warm each pixel is is not known.
    fn real_thermal(&self, body: &Body<'_>, name: Option<&str>) -> anyhow::Result<Value> {
        let robot = &self.robot;
        let usual = thermal_camera(robot);
        let (camera, first) = pick(robot.thermals(), usual, "thermal camera", name)?;
        let shown = match first {
            true => body.thermal,
            false => body.thermals.get(&camera.name),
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
        let (links, chain) = (self.links.as_ref(), self.chain.as_ref());
        let placed = place(links, chain, &camera, body.seen);
        let mut out = picture(size, &shown.rgba, None, &placed);
        out["celsius"] = Value::Null;
        Ok(out)
    }

    /// The newest picture of each camera that `photo` asks for, without
    /// depth. Of every camera, those that sent none yet are left out.
    fn real_photos(&self, body: &Body<'_>, names: &[String]) -> anyhow::Result<Value> {
        let every = names.is_empty();
        let mut photos = Vec::new();
        let mut missing = None;
        for name in photo_cameras(&self.robot, names)? {
            match self.real_picture(body, name.as_deref()) {
                Ok(mut photo) => {
                    photo["depth"] = Value::Null;
                    photos.push(photo);
                }
                Err(e) if every => missing = Some(e),
                Err(e) => return Err(e),
            }
        }
        if let Some(e) = missing.filter(|_| photos.is_empty()) {
            return Err(e);
        }
        Ok(json!(photos))
    }

    /// What the program is told of a real robot. `names`: of every robot.
    fn real_state(&self, body: &Body<'_>, names: &[String]) -> Value {
        let view = body.view;
        let estimate = (view.pose.as_ref())
            .map(|p| json!({"position": p.position.map(round), "heading": round(p.yaw())}));
        // The best it knows: its estimate, or else its odometry.
        let known = view.pose.or(body.seen.odom.as_ref().map(|o| o.pose));
        let base = arm_base(&self.robot, known);
        let [odom, scan, joints, tool, imu, ranges] =
            readings(body.seen, self.chain.as_ref(), base);
        // Those still to do, with the one it does now. An arm robot keeps
        // its last step as its goal once it is done.
        let fixed = matches!(self.robot.kind, RobotKind::Arm(_));
        let kept = fixed && body.later == 0 && view.state != State::Moving;
        let steps = body.later + usize::from(body.now && !kept);
        let mut state = json!({
            "robot": self.robot.name,
            "robots": names,
            "arm": arm_kind(&self.robot),
            "real": true,
            "time": body.time,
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
            "silence": body.silence,
            "error": Value::Null,
            "driving": body.driving,
            "places": self.scene.places,
            "steps": steps,
            "failed": self.failed,
        });
        add_sensors(&self.robot, body.seen, &mut state);
        add_tools(&self.robot, view.tool, &mut state);
        add_more_arms(&self.robot, None, &mut state);
        if let Some(devices) = real_devices(&self.robot, body.readings) {
            state["devices"] = devices;
        }
        if let Some(note) = &self.note {
            state["note"] = json!(note);
        }
        state
    }
}

/// Whether a real robot, called `name`, may move: not while it only
/// listens.
fn allowed(body: &Body<'_>, name: &str) -> anyhow::Result<()> {
    ensure!(
        body.driving,
        "'{name}' only listens for now: choose Let it drive in the Real robot window first"
    );
    Ok(())
}

/// A real robot, which its brain drives on a thread of its own.
struct Real {
    /// What a program is told of it, and how it drives it by hand: as for a
    /// program in the app.
    seat: Seat,
    driver: Driver,
    /// With the speed limits to keep.
    slow: RobotConfig,
    /// Whether the robot may move: from the first command that moves it.
    driving: bool,
    seen: Sensors,
    report: Report,
    /// What the microphone heard: since `hear` began, or the last minute.
    heard: Option<Audio>,
    /// The last thing that went wrong, until the next request.
    error: Option<String>,
    start: Instant,
    /// When the program last asked something, or a step that it waited for
    /// ended: a speed it drives with is not sent again after [`UNASKED`].
    asked_at: Instant,
    /// The scene's zones to keep out of, if one was given.
    keep_out: Vec<[f64; 4]>,
    /// The scene's ground too steep for the robot.
    steep: Vec<[f64; 4]>,
}

impl Real {
    fn connect(
        data: &Path,
        robot: &str,
        address: &Address,
        speed: f64,
        scene: Option<Scene>,
    ) -> anyhow::Result<Self> {
        let scene = match scene {
            Some(scene) => scene,
            None => Scene::parse(NO_SCENE)?,
        };
        ensure!(
            speed > 0.0 && speed <= 1.0,
            "speed must be above 0 and at most 1"
        );
        let robot = RobotConfig::load(find_robot(data, robot)?)?;
        let keep_out = scene.zones_kept_out();
        let steep = scene.steep_for(&robot);
        let mut slow = robot.clone();
        slow.slow_down(speed);
        let seat = Seat::new(0, robot, scene)?;
        let mut real = Self {
            driver: Driver::listen(&seat.robot, address, None)?,
            seat,
            slow,
            driving: false,
            seen: Sensors::default(),
            report: Report::default(),
            heard: None,
            error: None,
            start: Instant::now(),
            asked_at: Instant::now(),
            keep_out,
            steep,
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
            if let Some(twist) = self.seat.manual {
                self.driver.manual(twist);
            }
            let mut report = self.driver.poll();
            self.seen.update(std::mem::take(&mut report.sensors));
            self.error = report.error.take().or(self.error.take());
            // Told until a request gives the robot new steps.
            if let Some(why) = report.failed.take() {
                self.seat.failed = Some(why);
            }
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
                steep: self.steep.clone(),
                stands_at: None,
                map: None,
                find: false,
            });
            self.driving = true;
        }
    }

    fn answer(&mut self, request: Request) -> anyhow::Result<()> {
        self.error = None;
        self.seat.note = None;
        // A speed that the program stopped asking for, as when it slept or
        // hung, is not sent again: the driver stopped the robot meanwhile.
        if self.asked_at.elapsed().as_secs_f64() >= UNASKED {
            self.seat.manual = None;
        }
        self.asked_at = Instant::now();
        match request {
            Request::Start { .. } | Request::Connect { .. } => unreachable!("handled before"),
            Request::Drive { linear, turn } => {
                // The driver keeps to the same limits.
                let (twist, note) = drive(limits::of(&self.slow.kind), linear, turn)?;
                self.allow_moving();
                self.seat.manual = Some(twist);
                self.seat.note = note;
            }
            // Answered with the state.
            Request::Look { .. } | Request::Feel { .. } | Request::Photo { .. } => {}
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
            // The rest as for a program in the app.
            request => {
                // A request that is refused does not let it move.
                if moves(&request) {
                    self.seat.check_real(&request)?;
                    self.allow_moving();
                }
                let (driver, seen, report) = (&self.driver, &self.seen, &self.report);
                let kept = limits::of(&self.slow.kind);
                let body = real_body(driver, seen, report, self.driving, self.start, kept);
                let wait = self.seat.act_real(&body, request, MAIN)?;
                if let Some(seconds) = wait {
                    self.wait(seconds);
                }
            }
        }
        // A step or `hear` that it waited for counts as asking until its end.
        self.asked_at = Instant::now();
        // Commands go out at once.
        self.wait(0.0);
        Ok(())
    }

    /// What its seat needs to know of it.
    fn body(&self) -> Body<'_> {
        let (driver, seen, report) = (&self.driver, &self.seen, &self.report);
        let kept = limits::of(&self.slow.kind);
        real_body(driver, seen, report, self.driving, self.start, kept)
    }

    /// As for a program in the app, with what went wrong last.
    fn state(&self) -> Value {
        let mut state = self.seat.real_state(&self.body(), &[MAIN.to_owned()]);
        state["error"] = json!(self.error);
        state
    }
}

/// What a [`Seat`] needs to know of a real robot that robo-serve drives
/// itself, as the app tells it of its own, with the speed limits `kept`
/// that its driver keeps to.
fn real_body<'a>(
    driver: &'a Driver,
    seen: &'a Sensors,
    report: &'a Report,
    driving: bool,
    start: Instant,
    kept: Option<Limits>,
) -> Body<'a> {
    Body {
        driver,
        seen,
        view: &report.view,
        later: report.later.len(),
        now: report.goal.is_some(),
        driving,
        silence: report.silence,
        // Every request goes to it, heard or not.
        lost: false,
        speaker: report.speaker,
        time: start.elapsed().as_secs_f64(),
        picture: report.picture.as_ref(),
        depth: report.depth.as_ref(),
        thermal: report.thermal.as_ref(),
        pictures: &report.pictures,
        thermals: &report.thermals,
        microphone: report.microphone,
        // `hear` keeps its own.
        sound: None,
        readings: &report.readings,
        limits: kept,
    }
}

/// Whether a request gives a real robot something to do: robo-serve lets
/// it move first.
fn moves(request: &Request) -> bool {
    matches!(
        request,
        Request::Go { .. }
            | Request::Drive { .. }
            | Request::Grip { .. }
            | Request::ToolOn
            | Request::ToolOff
            | Request::UseTool { .. }
            | Request::Sit
            | Request::Stand
            | Request::Pose { .. }
            | Request::OtherArm { .. }
            | Request::Body { .. }
            | Request::Light { .. }
            | Request::PanTilt { .. }
            | Request::LookAt { .. }
    )
}

/// The head of `robot` called `name`, or the one that its camera called
/// `name` sits on, and the pan and tilt in degrees that turn it to look at
/// `at` in the world, for the robot at `robot_at`: a camera then looks
/// there, from about the head's middle. Only a head on the robot's body.
fn aim_head(
    robot: &RobotConfig,
    name: &str,
    at: [f64; 3],
    robot_at: &Pose,
) -> anyhow::Result<(String, [f64; 2])> {
    ensure!(
        at.iter().all(|v| v.is_finite()),
        "the point is not a number"
    );
    let heads = robot.pan_tilts();
    let is_head = |on: Option<&str>| heads.iter().any(|h| Some(h.name.as_str()) == on);
    let camera = robot.cameras().iter().find(|c| c.name == name);
    let camera = camera.filter(|c| is_head(c.on.as_deref()));
    let wanted = camera.and_then(|c| c.on.as_deref()).unwrap_or(name.trim());
    let head = match wanted {
        "" => heads.first(),
        wanted => heads.iter().find(|h| h.name == wanted),
    };
    let head = head.with_context(|| format!("the robot has no head '{name}'"))?;
    ensure!(
        head.on.is_none(),
        "the head '{}' sits on another part of the robot: turn it with pan_tilt",
        head.name
    );
    let [px, py, pz] = head.position;
    let [x, y, _] = robot_at.position;
    let (s, c) = robot_at.yaw().sin_cos();
    let from = [x + c * px - s * py, y + s * px + c * py, pz];
    let [dx, dy, dz] = [0, 1, 2].map(|k| at[k] - from[k]);
    let (ahead, left) = (c * dx + s * dy, c * dy - s * dx);
    let mut pan = left.atan2(ahead).to_degrees();
    let mut tilt = (-dz).atan2(ahead.hypot(left)).to_degrees();
    if let Some(camera) = camera {
        pan -= camera.yaw;
        tilt -= camera.tilt;
    }
    Ok((head.name.clone(), [pan, tilt]))
}

/// An arm's tool, by name.
fn tool_of(robot: &RobotConfig, name: &str) -> anyhow::Result<robo_msgs::Tool> {
    let Some(arm) = robot.arm() else {
        bail!("this robot has no arm");
    };
    let names = arm.tool_names();
    arm.tool(name)
        .with_context(|| format!("this arm has no tool '{name}', only {names}"))
}

/// What the robot's arms are called, in the state, the first one first; and
/// for each of those beside the first, by its name: its tools, the one
/// fitted and whether it is on, as `sim`, the simulation and the robot's
/// number in it, has them. Without `sim`, for a real robot, whose other arms
/// never move, `simulated` is false.
fn add_more_arms(
    robot: &RobotConfig,
    sim: Option<(&robo_sim::Simulation, usize)>,
    state: &mut Value,
) {
    state["arm_names"] = json!(robot.arm_names());
    let more = robot.more_arms().iter().enumerate();
    let arms = more.map(|(j, arm)| {
        let view = sim.and_then(|(sim, i)| sim.arm_tool_of(i, j + 1));
        let tools: Vec<String> = arm.tools().into_iter().map(|t| t.name).collect();
        let value = json!({
            "tools": tools,
            "tool_name": view.as_ref().map(|v| v.tool.name.clone()),
            "tool_on": view.is_some_and(|v| v.on),
            "simulated": sim.is_some(),
            "changer": arm.changer.map(|_| "manual"),
        });
        (arm.name.clone(), value)
    });
    state["more_arms"] = Value::Object(arms.collect());
}

/// Where the tools of the arms beside the first are, `tool` in each one's
/// entry of `more_arms` in the state: where the robot, `believed` to be
/// there, thinks they are, as `tool` is for the first arm that a robot
/// carries. None while it does not know where it is.
fn add_more_tools(
    robot: &RobotConfig,
    sim: &robo_sim::Simulation,
    i: usize,
    believed: Option<Pose>,
    state: &mut Value,
) {
    let truth = sim.truth_of(i).pose;
    for (j, arm) in robot.more_arms().iter().enumerate() {
        let tool = sim.arm_tool_point_of(i, j + 1).zip(believed);
        let tool = tool.map(|(p, b)| as_believed(p, &truth, &b).map(round));
        state["more_arms"][arm.name.as_str()]["tool"] = json!(tool);
    }
}

/// `p`, a point in the world, as the robot thinks it is: as far from the
/// robot, and the same way, but from the robot at `believed` rather than at
/// `truth`, where it is.
fn as_believed(p: [f64; 3], truth: &Pose, believed: &Pose) -> [f64; 3] {
    let (t, b) = (truth.position, believed.position);
    let (s, c) = (-truth.yaw()).sin_cos();
    let (dx, dy) = (p[0] - t[0], p[1] - t[1]);
    let (x, y) = (c * dx - s * dy, s * dx + c * dy);
    let (s, c) = believed.yaw().sin_cos();
    [b[0] + c * x - s * y, b[1] + s * x + c * y, p[2]]
}

/// The joint angles that bring the joints of `cfg`, the arm called `arm`
/// beside the first, named in `to` by the names of its URDF, there, and
/// keep the others where `seen` measured them, else at home: in the order
/// of its chain, as a pose has them. Or why not.
fn other_joints(
    cfg: &robo_msgs::Arm,
    arm: &str,
    to: &BTreeMap<String, f64>,
    seen: &Sensors,
) -> anyhow::Result<Vec<f64>> {
    let chain = Chain::of(cfg)?;
    ensure!(!to.is_empty(), "no joints given");
    for (name, q) in to {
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
    let now = seen.joints.as_ref();
    let mut q = Vec::with_capacity(chain.limits.len());
    for (k, limit) in chain.limits.iter().enumerate() {
        let full = format!("{arm}/{}", limit.name);
        let measured = now.and_then(|j| j.positions_of([full.as_str()]));
        let here = measured.map(|m| m[0]).or_else(|| cfg.home.get(k).copied());
        q.push(to.get(&limit.name).copied().or(here).unwrap_or(0.0));
    }
    Ok(q)
}

/// An arm's tools in the state: all of them, the one fitted, whether it is
/// on, and how a real arm gets another.
fn add_tools(robot: &RobotConfig, fitted: Option<robo_msgs::Fitted>, state: &mut Value) {
    let Some(arm) = robot.arm() else {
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
    fn only_the_app_exports_runs() {
        let line = r#"{"do":"export_run","name":"Yard","every":3}"#;
        let asked = export_asked(line).unwrap();
        assert_eq!((asked.name.as_str(), asked.every), ("Yard", Some(3)));
        assert!(asked.folder.is_none());
        assert!(export_asked(r#"{"do":"state"}"#).is_none());
        assert!(export_asked(r#"{"do":"export_run","nmae":"Yard"}"#).is_none());
        let replies = talk(
            r#"{"do":"start","robot":"amr","scene":"empty"}
            {"do":"export_run"}"#,
        );
        assert_eq!(replies[1]["ok"], false, "{replies:?}");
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
        let base = Some(Isometry3::identity());
        let [_, _, joints, tool, ..] = readings(&seen, Some(&chain), base);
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
        simulate(&mut runner, &mut seen, 0, seconds).unwrap();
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

    /// A wheeled robot that carries the 6-axis arm, with a camera on its
    /// tool, in a file of its own.
    fn carrier(name: &str) -> String {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let urdf = Path::new(root).join("robots/arm6.urdf");
        let folder = std::env::temp_dir().join(format!("robo-serve-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let file = folder.join(format!("{name}.toml"));
        let text = format!(
            "name = \"Carrier\"\n\
             [type.mobile]\n\
             drive = \"differential\"\n\
             size = [0.70, 0.50, 0.25]\n\
             mass = 60.0\n\
             wheel_radius = 0.09\n\
             track = 0.44\n\
             max_speed = 1.0\n\
             max_accel = 0.6\n\
             max_turn = 1.2\n\
             [type.mobile.arm]\n\
             urdf = {:?}\n\
             tool_link = \"tool0\"\n\
             home = [0.0, -0.3, 2.4, 0.0, 1.0, 0.0]\n\
             speed = 0.5\n\
             mount = [0.15, 0.0, 0.29]\n\
             [type.mobile.arm.gripper]\n\
             joints = [\"finger_left_joint\", \"finger_right_joint\"]\n\
             open = [0.05, 0.05]\n\
             closed = [0.036, 0.036]\n\
             [type.mobile.arm.poses]\n\
             up = [0.0, -1.2, 1.0, 0.0, 1.0, 0.0]\n\
             [[type.mobile.camera]]\n\
             name = \"hand\"\n\
             on = \"tool\"\n\
             position = [0.0, 0.0, 0.0]\n",
            urdf.to_string_lossy()
        );
        std::fs::write(&file, text).unwrap();
        file.to_string_lossy().into_owned()
    }

    fn point(v: &Value) -> [f64; 3] {
        [0, 1, 2].map(|i| v[i].as_f64().unwrap_or(f64::NAN))
    }

    #[test]
    fn drives_and_moves_the_arm_it_carries() {
        let robot = carrier("drives");
        let scene = "name = \"Text\"\nfloor = [10.0, 10.0]\n";
        let requests = [
            json!({"do": "start", "robot": robot, "scene": scene}),
            json!({"do": "joints", "positions": {"joint_1": 0.3}, "seconds": 1}),
            json!({"do": "step", "seconds": 1.5}),
            json!({"do": "grip", "close": true}),
            json!({"do": "step", "seconds": 1}),
            json!({"do": "drive", "linear": [0.5, 0, 0], "turn": 0}),
            json!({"do": "step", "seconds": 2}),
            json!({"do": "stop"}),
            json!({"do": "step", "seconds": 1}),
            json!({"do": "look", "name": "hand"}),
            json!({"do": "carry", "far": 1}),
        ];
        let lines: Vec<String> = requests.iter().map(Value::to_string).collect();
        let replies = talk(&lines.join("\n"));
        assert!(replies.iter().all(|r| r["ok"] == true), "{replies:?}");
        let state = |i: usize| &replies[i]["state"];
        assert_eq!(state(0)["arm"], "carried");
        let q = state(2)["joints"]["joint_1"].as_f64().unwrap();
        assert!((q - 0.3).abs() < 0.01, "{q}");
        assert_eq!(state(4)["tool_on"], true);
        // The tool is on the robot, and goes along with it.
        let [x0, ..] = point(&state(4)["position"]);
        let [x1, ..] = point(&state(8)["position"]);
        let [t0, ..] = point(&state(4)["tool"]);
        let [t1, ..] = point(&state(8)["tool"]);
        assert!(x1 - x0 > 0.5, "{x0} {x1}");
        assert!((t0 - x0).abs() < 1.0, "{t0} {x0}");
        assert!(((t1 - t0) - (x1 - x0)).abs() < 0.1, "{t0} {t1} {x0} {x1}");
        // The camera on the tool is where the tool is, not at the robot's centre.
        let picture = &state(9)["picture"];
        let [_, _, z] = point(&picture["position"]);
        assert!(z > 0.1, "{picture}");
    }

    #[test]
    fn the_arm_that_a_robot_carries_moves_its_tool_along_a_line() {
        let robot = carrier("line");
        let scene = "name = \"Text\"\nfloor = [10.0, 10.0]\n";
        let start = json!({"do": "start", "robot": robot, "scene": scene});
        let replies = talk(&start.to_string());
        let state = &replies[0]["state"];
        let [x, y, z] = point(&state["tool"]);
        let to = [x - 0.05, y + 0.05, z - 0.05];
        let requests = [
            start,
            json!({"do": "go", "to": to, "down": true, "straight": true}),
            json!({"do": "step", "seconds": 4}),
        ];
        let lines: Vec<String> = requests.iter().map(Value::to_string).collect();
        let replies = talk(&lines.join("\n"));
        assert!(replies.iter().all(|r| r["ok"] == true), "{replies:?}");
        let state = &replies[2]["state"];
        assert_eq!(state["status"], "reached", "{state}");
        let at = point(&state["tool"]);
        let off = (0..3).map(|i| (at[i] - to[i]).abs()).fold(0.0, f64::max);
        assert!(off < 0.01, "{at:?} is not {to:?}");
        // The robot stood still.
        let [px, py, _] = point(&state["position"]);
        assert!(px.hypot(py) < 0.02, "{px} {py}");
    }

    /// A robot dog, in a file of its own.
    fn dog() -> String {
        let folder = std::env::temp_dir().join(format!("robo-serve-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let file = folder.join("dog.toml");
        let text = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.31, 0.4]\nmass = 15.0\n\
                    max_speed = 1.0\nmax_accel = 1.0\nmax_turn = 1.5\n\
                    [type.legged.lidar]\nposition = [0.2, 0.0, 0.3]\nrays = 360\n\
                    min_range = 0.1\nrange = 12.0\n";
        std::fs::write(&file, text).unwrap();
        file.to_string_lossy().into_owned()
    }

    #[test]
    fn sits_and_stands() {
        for robot in [dog(), "amr".to_owned()] {
            let requests = [
                json!({"do": "start", "robot": robot, "scene": "empty"}),
                json!({"do": "sit"}),
                json!({"do": "step", "seconds": 4}),
                json!({"do": "stand"}),
                json!({"do": "step", "seconds": 4}),
                json!({"do": "go", "to": [1, 0, 0]}),
                json!({"do": "step", "seconds": 10}),
            ];
            let lines: Vec<String> = requests.iter().map(Value::to_string).collect();
            let replies = talk(&lines.join("\n"));
            assert!(replies.iter().all(|r| r["ok"] == true), "{replies:?}");
            let state = |i: usize| &replies[i]["state"];
            assert_eq!(state(0)["steps"], 0);
            // Until it starts.
            assert_eq!(state(1)["steps"], 1);
            for i in [2, 4] {
                assert_eq!(state(i)["steps"], 0, "{}", state(i));
                assert!(state(i)["failed"].is_null(), "{}", state(i));
            }
            // It stood up again, and walks.
            assert_eq!(state(6)["status"], "reached", "{}", state(6));
        }
    }

    #[test]
    fn moves_the_arm_to_named_poses() {
        let requests = [
            json!({"do": "start", "robot": carrier("poses"), "scene": "empty"}),
            json!({"do": "pose", "name": "up"}),
            json!({"do": "step", "seconds": 8}),
            json!({"do": "pose", "name": "home"}),
            json!({"do": "step", "seconds": 8}),
            json!({"do": "pose", "name": "wave"}),
        ];
        let lines: Vec<String> = requests.iter().map(Value::to_string).collect();
        let replies = talk(&lines.join("\n"));
        assert!(replies[..5].iter().all(|r| r["ok"] == true), "{replies:?}");
        let joint = |i: usize| replies[i]["state"]["joints"]["joint_2"].as_f64();
        let up = joint(2).unwrap_or_default();
        assert!((up + 1.2).abs() < 0.02, "{up}");
        let home = joint(4).unwrap_or_default();
        let why = &replies[4]["state"]["reason"];
        assert!((home + 0.3).abs() < 0.02, "{home}: {why}");
        assert_eq!(replies[4]["state"]["steps"], 0);
        let error = replies[5]["error"].as_str().unwrap_or_default();
        assert!(error.contains("its poses are home, up"), "{error}");
        // An arm robot without poses has its home; a robot without an arm none.
        let replies = talk(
            r#"{"do":"start","robot":"arm6","scene":"name = \"Text\"\nfloor = [5.0, 5.0]\n"}
            {"do":"pose","name":"home"}
            {"do":"pose","name":"up"}
            {"do":"start","robot":"amr","scene":"empty"}
            {"do":"pose","name":"home"}"#,
        );
        assert_eq!(replies[1]["ok"], true, "{replies:?}");
        let error = replies[2]["error"].as_str().unwrap_or_default();
        assert!(error.contains("pose 'up'; its poses are home"), "{error}");
        let error = replies[4]["error"].as_str().unwrap_or_default();
        assert!(error.contains("has no arm"), "{error}");
    }

    #[test]
    fn takes_photos_with_its_cameras() {
        let photo = |cameras: &[&str]| json!({"do": "photo", "cameras": cameras});
        let requests = [
            json!({"do": "start", "robot": "amr_two_cameras", "scene": "empty"}),
            json!({"do": "photo"}),
            photo(&["rear"]),
            photo(&["side"]),
            json!({"do": "start", "robot": "amr_arm", "scene": "empty"}),
            photo(&[]),
        ];
        let lines: Vec<String> = requests.iter().map(Value::to_string).collect();
        let replies = talk(&lines.join("\n"));
        let names = |i: usize| -> Vec<Value> {
            let photos = replies[i]["state"]["photos"].as_array().cloned();
            let photos = photos.unwrap_or_default();
            photos.iter().map(|p| p["name"].clone()).collect()
        };
        assert!(replies[0]["state"].get("photos").is_none());
        // Every connected camera, or those named.
        assert_eq!(names(1), [json!("front"), json!("rear")]);
        assert_eq!(names(2), [json!("rear")]);
        let error = replies[3]["error"].as_str().unwrap_or_default();
        assert!(error.contains("its cameras are front, rear"), "{error}");
        assert_eq!(names(5), [json!("front"), json!("hand")]);
        // The pixels, without depth, and where to save them.
        let first = &replies[1]["state"]["photos"][0];
        let [w, h] = ["width", "height"].map(|k| first[k].as_u64().unwrap() as usize);
        assert_eq!(first["rgb"].as_str().unwrap().len(), w * h * 4);
        assert!(first["depth"].is_null());
        let captures = replies[1]["state"]["captures"].as_str().unwrap();
        assert!(captures.ends_with("captures"), "{captures}");
    }

    /// The same, in the app.
    #[test]
    fn a_program_in_the_app_sits_and_takes_photos() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let robot = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let mut runner = Runner::new(&robot, &scene).unwrap();
        let mut guest = Guest::new(robot, scene).unwrap();
        let mut seen = Sensors::default();
        let mut ask = |line: &str| match guest.answer(&mut runner, &mut seen, line) {
            Answer::Now(reply) => serde_json::from_str::<Value>(&reply).unwrap(),
            Answer::After(_) => panic!("{line} waited"),
        };
        let sit = ask(r#"{"do":"sit"}"#);
        assert_eq!(sit["state"]["steps"], 1, "{sit}");
        let photo = ask(r#"{"do":"photo"}"#);
        assert_eq!(photo["state"]["photos"].as_array().map(Vec::len), Some(1));
        // Unless the app tells it, the program saves them where it is.
        assert!(photo["state"]["captures"].is_null());
        let stop = ask(r#"{"do":"stop"}"#);
        assert_eq!(stop["state"]["steps"], 0, "{stop}");
        guest.save_photos_in(Path::new("data"));
        let photo = r#"{"do":"photo"}"#;
        let Answer::Now(reply) = guest.answer(&mut runner, &mut seen, photo) else {
            panic!("photo waited");
        };
        let reply: Value = serde_json::from_str(&reply).unwrap();
        let captures = reply["state"]["captures"].as_str().unwrap_or_default();
        assert!(captures.ends_with("captures"), "{reply}");
    }

    /// The app takes a failed step from the runner to show it, and tells
    /// the program, which sees it until its next step.
    #[test]
    fn a_program_in_the_app_hears_why_a_step_failed() {
        fn failed(g: &mut Guest, r: &mut Runner, s: &mut Sensors, line: &str) -> Value {
            let Answer::Now(reply) = g.answer(r, s, line) else {
                panic!("{line} waited");
            };
            let reply: Value = serde_json::from_str(&reply).unwrap();
            reply["state"]["failed"].clone()
        }
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let robot = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let mut runner = Runner::new(&robot, &scene).unwrap();
        let mut guest = Guest::new(robot, scene).unwrap();
        let mut seen = Sensors::default();
        let sit = r#"{"do":"sit"}"#;
        assert!(failed(&mut guest, &mut runner, &mut seen, sit).is_null());
        guest.step_failed(0, "found no 'piano'".to_owned());
        let stop = r#"{"do":"stop"}"#;
        let why = failed(&mut guest, &mut runner, &mut seen, stop);
        assert_eq!(why, "found no 'piano'");
        // The next step starts afresh.
        assert!(failed(&mut guest, &mut runner, &mut seen, sit).is_null());
    }

    /// A pose that the app saved while the program runs.
    #[test]
    fn a_program_in_the_app_uses_poses_saved_meanwhile() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let robot = RobotConfig::load(format!("{root}/robots/amr_arm.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let home = robot.arm().and_then(|a| a.pose("home")).unwrap().to_vec();
        let mut runner = Runner::new(&robot, &scene).unwrap();
        let mut guest = Guest::new(robot, scene).unwrap();
        let mut seen = Sensors::default();
        let wave = r#"{"do":"pose","name":"wave"}"#;
        let Answer::Now(reply) = guest.answer(&mut runner, &mut seen, wave) else {
            panic!("pose waited");
        };
        assert!(reply.contains("has no pose 'wave'"), "{reply}");
        guest.add_pose(0, "wave", &home);
        let Answer::Now(reply) = guest.answer(&mut runner, &mut seen, wave) else {
            panic!("pose waited");
        };
        assert!(reply.contains(r#""ok":true"#), "{reply}");
    }

    /// A program has a robot go in front of a thing, and its 3D model take a
    /// body pose, such as one that the app saved meanwhile: both as steps.
    #[test]
    fn a_program_in_the_app_approaches_things_and_takes_body_poses() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let robot = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let mut runner = Runner::new(&robot, &scene).unwrap();
        let mut guest = Guest::new(robot, scene).unwrap();
        let mut seen = Sensors::default();
        let mut ask = |g: &mut Guest, line: &str| match g.answer(&mut runner, &mut seen, line) {
            Answer::Now(reply) => serde_json::from_str::<Value>(&reply).unwrap(),
            Answer::After(_) => panic!("{line} waited"),
        };
        let go = ask(&mut guest, r#"{"do":"approach","thing":"printer"}"#);
        assert_eq!(go["state"]["steps"], 1, "{go}");
        let far = r#"{"do":"approach","thing":"printer","distance":50}"#;
        let far = ask(&mut guest, far);
        let error = far["error"].as_str().unwrap_or_default();
        assert!(error.contains("between 0.1 and 20 m"), "{far}");
        let wave = r#"{"do":"body","name":"wave"}"#;
        let reply = ask(&mut guest, wave);
        let error = reply["error"].as_str().unwrap_or_default();
        assert!(error.contains("no body poses yet"), "{reply}");
        let angles = BTreeMap::from([("joint_1".to_owned(), 0.5)]);
        guest.add_body_pose(0, "wave", angles);
        let reply = ask(&mut guest, wave);
        assert_eq!(reply["state"]["steps"], 2, "{reply}");
        let reply = ask(&mut guest, r#"{"do":"body","name":"bow"}"#);
        let error = reply["error"].as_str().unwrap_or_default();
        assert!(error.contains("its body poses are wave"), "{reply}");
    }

    /// A body pose with the name of a pose of the arm that the robot carries
    /// is a step too: the arm goes to its pose.
    #[test]
    fn a_body_pose_can_name_a_pose_of_the_arm() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let robot = RobotConfig::load(format!("{root}/robots/amr_arm.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let mut runner = Runner::new(&robot, &scene).unwrap();
        let mut guest = Guest::new(robot, scene).unwrap();
        let mut seen = Sensors::default();
        let mut ask = |g: &mut Guest, line: &str| match g.answer(&mut runner, &mut seen, line) {
            Answer::Now(reply) => serde_json::from_str::<Value>(&reply).unwrap(),
            Answer::After(_) => panic!("{line} waited"),
        };
        let reply = ask(&mut guest, r#"{"do":"body","name":"home"}"#);
        assert_eq!(reply["state"]["steps"], 1, "{reply}");
        let reply = ask(&mut guest, r#"{"do":"body","name":"bow"}"#);
        let error = reply["error"].as_str().unwrap_or_default();
        assert!(error.contains("its arm's poses are home"), "{reply}");
    }

    #[test]
    fn a_robot_without_an_arm_says_so() {
        let replies = talk(
            r#"{"do":"start","robot":"amr","scene":"empty"}
            {"do":"grip","close":true}
            {"do":"joints","positions":{"joint_1":0.5},"seconds":1}"#,
        );
        assert_eq!(replies[0]["state"]["arm"], Value::Null);
        for reply in &replies[1..] {
            let error = reply["error"].as_str().unwrap_or_default();
            assert!(error.contains("has no arm"), "{reply}");
        }
    }
    #[test]
    fn drives_the_robot_that_a_request_names() {
        let scene = "name = \"Two\"\nfloor = [10.0, 10.0]\n\n[[robot]]\nname = \"helper\"\n\
                     file = \"amr\"\nstart = [0.0, 2.0, 0.0]\n";
        let requests = [
            json!({"do": "start", "robot": "amr", "scene": scene}),
            json!({"do": "drive", "robot": "helper", "linear": [0.5, 0, 0], "turn": 0}),
            json!({"do": "step", "seconds": 2}),
            json!({"do": "state", "robot": "helper"}),
            json!({"do": "stop", "robot": "nobody"}),
        ];
        let lines: Vec<String> = requests.iter().map(Value::to_string).collect();
        let replies = talk(&lines.join("\n"));
        assert!(replies[..4].iter().all(|r| r["ok"] == true), "{replies:?}");
        assert_eq!(replies[0]["state"]["robots"], json!(["main", "helper"]));
        // The first robot stays where it is, and the helper drives.
        let x = |i: usize| replies[i]["state"]["position"][0].as_f64().unwrap();
        assert!(x(2).abs() < 0.1, "{}", x(2));
        assert!(x(3) > 0.4, "{}", x(3));
        let error = replies[4]["error"].as_str().unwrap_or_default();
        assert_eq!(
            error,
            "There is no robot called 'nobody' in this scene. Robots: main, helper."
        );
    }

    /// The same, in the app.
    #[test]
    fn a_program_in_the_app_names_its_robot() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let robot = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let mut runner = Runner::new(&robot, &scene).unwrap();
        runner.add_robot(&robot, &scene, [0.0, 2.0, 0.0]).unwrap();
        let mut guest = Guest::new(robot.clone(), scene).unwrap();
        guest.add_robot("helper", robot).unwrap();
        let drive = r#"{"do":"drive","robot":"helper","linear":[0.5,0,0],"turn":0}"#;
        assert_eq!(guest.robot_for(drive), Ok(1));
        let mut seen = Sensors::default();
        let Answer::Now(reply) = guest.answer(&mut runner, &mut seen, drive) else {
            panic!("drive waited");
        };
        assert!(reply.contains(r#""ok":true"#), "{reply}");
        assert_eq!(guest.asked(), 1);
        assert!(runner.pilot(1).manual.is_some());
        assert!(runner.pilot(0).manual.is_none());
        let unknown = r#"{"do":"stop","robot":"nobody"}"#;
        let why = guest.robot_for(unknown).unwrap_err();
        assert!(why.contains("Robots: main, helper."), "{why}");
    }

    /// The app knows the last goal that a program gave each robot, and how
    /// many it gave: one that is refused does not count.
    #[test]
    fn a_program_in_the_app_tells_its_goals() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let robot = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let mut runner = Runner::new(&robot, &scene).unwrap();
        runner.add_robot(&robot, &scene, [0.0, 2.0, 0.0]).unwrap();
        let mut guest = Guest::new(robot.clone(), scene).unwrap();
        guest.add_robot("amr", robot).unwrap();
        let mut seen = Sensors::default();
        let mut ok = |guest: &mut Guest, line: &str| {
            let Answer::Now(reply) = guest.answer(&mut runner, &mut seen, line) else {
                panic!("go waited");
            };
            reply.contains(r#""ok":true"#)
        };
        assert_eq!(guest.goal_of(1), None);
        let first = r#"{"do":"go","robot":"amr","to":[1.0,2.0,0.0]}"#;
        assert!(ok(&mut guest, first));
        assert_eq!(guest.goal_of(1), Some((1, [1.0, 2.0, 0.0], [0.0; 4])));
        let second = r#"{"do":"go","robot":"amr","to":[3.0,-1.0,0.0],"heading":1.0}"#;
        assert!(ok(&mut guest, second));
        let turned = robo_msgs::yaw_rotation(1.0);
        assert_eq!(guest.goal_of(1), Some((2, [3.0, -1.0, 0.0], turned)));
        // Without where to: refused, and the last goal stays.
        let refused = r#"{"do":"go","robot":"amr","heading":0.5}"#;
        assert!(!ok(&mut guest, refused));
        assert_eq!(guest.goal_of(1), Some((2, [3.0, -1.0, 0.0], turned)));
        // The first robot was given none.
        assert_eq!(guest.goal_of(0), None);
        assert_eq!(guest.goal_of(5), None);
    }

    /// A program in the app that drives a real robot by hand, then asks
    /// nothing, as when it hangs: the app stops the robot after 2 s, but
    /// not while the program waits for a step.
    #[test]
    fn driving_by_hand_ends_when_the_program_asks_nothing() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let robot = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let mut guest = Guest::new(robot, scene).unwrap();
        guest.seats[0].manual = Some(Twist::default());
        assert!(guest.manual_of(0).is_some());
        assert!(!guest.neglects(0));
        let long_ago = Instant::now().checked_sub(Duration::from_secs(3));
        guest.asked_at = long_ago.unwrap();
        guest.waiting = true;
        assert!(guest.manual_of(0).is_some(), "a step goes on");
        guest.waiting = false;
        assert!(guest.manual_of(0).is_none());
        assert!(guest.neglects(0));
        guest.forget_manual(0);
        assert!(!guest.neglects(0));
    }

    /// robo-serve tells why a real robot's step failed, until it gives the
    /// next step.
    #[test]
    fn a_real_robot_tells_why_a_step_failed() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let (_robot, _, address) = robo_link::Practice::start(&cfg, &scene).unwrap();
        let address = Address {
            connect: address.connect,
            listen: None,
            namespace: address.namespace,
        };
        let connected = Real::connect(Path::new(root), "amr", &address, 1.0, None);
        let mut real = connected.unwrap();
        let state = real.state();
        assert!(state["failed"].is_null(), "{state}");
        assert_eq!(state["robots"], json!(["main"]));
        // A request that is refused does not let it move.
        let pose = Request::Pose {
            name: "up".to_owned(),
        };
        assert!(real.answer(pose).is_err());
        assert_eq!(real.state()["driving"], false);
        real.seat.failed = Some("found no 'piano'".to_owned());
        assert_eq!(real.state()["failed"], "found no 'piano'");
        real.answer(Request::Sit).unwrap();
        let state = real.state();
        assert!(state["failed"].is_null(), "{state}");
        assert_eq!(state["driving"], true);
    }

    /// robo-serve sends a real robot's speed again only while the program
    /// keeps asking: not after it asked nothing for 2 s, as when it slept.
    #[test]
    fn a_real_robot_forgets_a_speed_that_is_not_asked_for() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        let cfg = RobotConfig::load(format!("{root}/robots/amr.toml")).unwrap();
        let scene = Scene::load(format!("{root}/scenes/empty.toml")).unwrap();
        let (_robot, _, address) = robo_link::Practice::start(&cfg, &scene).unwrap();
        let address = Address {
            connect: address.connect,
            listen: None,
            namespace: address.namespace,
        };
        let connected = Real::connect(Path::new(root), "amr", &address, 1.0, None);
        let mut real = connected.unwrap();
        let ahead = Request::Drive {
            linear: [0.1, 0.0, 0.0],
            turn: 0.0,
        };
        real.answer(ahead).unwrap();
        real.answer(Request::State).unwrap();
        assert!(real.seat.manual.is_some(), "asked lately");
        let long_ago = Instant::now().checked_sub(Duration::from_secs(3));
        real.asked_at = long_ago.unwrap();
        real.answer(Request::State).unwrap();
        assert!(real.seat.manual.is_none());
    }

    /// A real robot's head on its body is aimed from where the robot is
    /// thought to be: here at (1, 2), facing +y.
    #[test]
    fn a_head_is_aimed_from_where_the_robot_is() {
        let amr = include_str!("../../../robots/amr.toml");
        let text = format!(
            "{amr}\n[[type.mobile.pan_tilt]]\nname = \"head\"\nposition = [0.2, 0.0, 0.5]\n"
        );
        let robot = RobotConfig::parse(&text).unwrap();
        let at = Pose::facing([1.0, 2.0, 0.0], std::f64::consts::FRAC_PI_2);
        // The head is at (1, 2.2, 0.5): 1 m to the robot's left, level.
        let (head, [pan, tilt]) = aim_head(&robot, "", [0.0, 2.2, 0.5], &at).unwrap();
        assert_eq!(head, "head");
        assert!(
            (pan - 90.0).abs() < 1e-6 && tilt.abs() < 1e-6,
            "{pan} {tilt}"
        );
        // 1 m ahead of it and 1 m lower: 45° down.
        let (_, [pan, tilt]) = aim_head(&robot, "head", [1.0, 3.2, -0.5], &at).unwrap();
        assert!(
            pan.abs() < 1e-6 && (tilt - 45.0).abs() < 1e-6,
            "{pan} {tilt}"
        );
        assert!(aim_head(&robot, "tail", [0.0; 3], &at).is_err());
    }

    /// A real robot's radar, gas sensor, microphone and wrist answer as a
    /// simulated one's do, with what the robot does not tell left null.
    #[test]
    fn a_real_robots_sensing_is_told_as_far_as_it_is_known() {
        let arm = include_str!("../../../robots/amr_arm.toml");
        let wrist = "[type.mobile.arm]\nforce_torque = true\n";
        // Git may check the file out with Windows line ends.
        let arm = arm.replace("\r\n", "\n");
        let arm = arm.replace("[type.mobile.arm]\n", wrist);
        let more = "\n[[type.mobile.radar]]\nname = \"front\"\nposition = [0.3, 0.0, 0.2]\n\
                    \n[[type.mobile.gas_sensor]]\nkind = \"co2\"\n\
                    \n[[type.mobile.microphone]]\nposition = [0.0, 0.0, 0.3]\n";
        let robot = RobotConfig::parse(&format!("{arm}{more}")).unwrap();
        let readings = robo_link::Readings {
            gas: vec![None],
            radar: vec![vec![[4.0, 0.0, 0.0], [1.0, 1.0, 0.0]]],
            loudness: vec![Some(55.5)],
            force: vec![Some([1.0, 0.0, -9.8, 0.0, 0.1, 0.0])],
            ..Default::default()
        };
        let devices = real_devices(&robot, &readings).unwrap();
        assert_eq!(devices["force"], json!([1.0, 0.0, -9.8, 0.0, 0.1, 0.0]));
        let ask = |s: Sensing| real_sensing(&s, &robot, &readings);
        let (key, radar) = ask(Sensing::Radar(None)).unwrap();
        assert_eq!((key, &radar["name"]), ("radar", &json!("front")));
        // The nearest first: 1.41 m at 45° to the left, without a speed.
        let near = &radar["echoes"][0];
        assert!((near["range"].as_f64().unwrap() - 2f64.sqrt()).abs() < 1e-6);
        assert!((near["bearing"].as_f64().unwrap() - 45.0).abs() < 1e-6);
        assert!(near["closing"].is_null());
        assert_eq!(radar["echoes"][1]["range"], json!(4.0));
        let (_, gas) = ask(Sensing::Gas("CO2".into())).unwrap();
        assert_eq!(gas, json!({"kind": "co2", "value": null}));
        assert!(ask(Sensing::Gas("methane".into())).is_err());
        let (_, sound) = ask(Sensing::Sound).unwrap();
        assert_eq!(
            sound,
            json!({"loudness": 55.5, "bearing": null, "kind": null})
        );
        assert!(ask(Sensing::Labels(None)).is_err());
        assert!(ask(Sensing::Radar(Some("rear".into()))).is_err());
    }

    /// A real robot's wheel encoders, battery and event camera answer from
    /// what it said last; a robot without them in its file is told so.
    #[test]
    fn a_real_robots_wheels_battery_and_events_are_told() {
        let amr = include_str!("../../../robots/amr.toml");
        let more = "\n[type.mobile.encoders]\nticks_per_rev = 1000\n\
                    \n[type.mobile.battery]\n\
                    \n[[type.mobile.event_camera]]\nname = \"front\"\nposition = [0.3, 0.0, 0.4]\n";
        let robot = RobotConfig::parse(&format!("{amr}{more}")).unwrap();
        let readings = robo_link::Readings {
            wheels: Some(robo_link::RealWheels {
                position: [std::f64::consts::PI, -std::f64::consts::TAU],
                velocity: None,
            }),
            battery: Some(robo_link::RealBattery {
                percent: 42.0,
                volts: Some(23.5),
                charging: Some(false),
            }),
            events: vec![Some(1200.0)],
            ..Default::default()
        };
        let ask = |s: Sensing| real_sensing(&s, &robot, &readings);
        let (key, encoders) = ask(Sensing::Encoders).unwrap();
        assert_eq!(key, "encoders");
        assert_eq!(encoders["ticks"], json!([500, -1000]));
        assert!(encoders["speed"].is_null());
        let (_, battery) = ask(Sensing::Battery).unwrap();
        assert_eq!(battery["percent"], json!(42.0));
        assert_eq!(battery["charging"], json!(false));
        assert_eq!(battery["empty"], json!(false));
        let (_, events) = ask(Sensing::Events(None)).unwrap();
        assert_eq!(
            (&events["name"], &events["count"]),
            (&json!("front"), &json!(1200.0))
        );
        assert!(ask(Sensing::Events(Some("rear".into()))).is_err());
        let plain = RobotConfig::parse(amr).unwrap();
        let none = robo_link::Readings::default();
        for s in [Sensing::Encoders, Sensing::Battery, Sensing::Events(None)] {
            assert!(real_sensing(&s, &plain, &none).is_err());
        }
    }

    #[test]
    fn what_gives_a_real_robot_work_is_known() {
        let work = [
            r#"{"do": "drive", "linear": [0.1, 0, 0], "turn": 0}"#,
            r#"{"do": "go", "to": [1, 1, 0], "robot": "amr"}"#,
            r#"{"do": "tool_on"}"#,
            r#"{"do": "sit"}"#,
            r#"{"do": "body", "name": "wave"}"#,
            r#"{"do": "pan_tilt", "pan": 10, "tilt": 0}"#,
            r#"{"do": "look_at", "at": [1, 0, 0]}"#,
            r#"{"do": "light", "on": true}"#,
            r#"{"do": "other_arm", "arm": "left", "pose": "home"}"#,
        ];
        for line in work {
            assert!(gives_work(line), "{line}");
        }
        let none = [
            r#"{"do": "state"}"#,
            r#"{"do": "stop"}"#,
            r#"{"do": "step", "seconds": 1}"#,
            r#"{"do": "say", "text": "hi"}"#,
            // Not a valid request: it does nothing.
            r#"{"do": "body"}"#,
            "POST / HTTP/1.1",
            "not json",
        ];
        for line in none {
            assert!(!gives_work(line), "{line}");
        }
    }
}
