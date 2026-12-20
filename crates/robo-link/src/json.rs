//! The simplest way to connect a robot that nothing else fits: a small program
//! next to the robot, in any language, that speaks JSON over TCP. One message
//! per line. `examples/adapter.py` explains the messages and is a start.

use crate::{Address, RobotLink, lock};
use anyhow::{Context, bail};
use robo_msgs::{
    Command, Header, Imu, JointState, LaserScan, Odometry, Pose, PoseStamped, Sensors, Twist,
};
use serde::Deserialize;
use serde_json::json;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{Shutdown, TcpStream, ToSocketAddrs};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Longer lines are not from an adapter.
const MAX_LINE: u64 = 1_000_000;

#[derive(Deserialize)]
struct Message {
    odom: Option<Odom>,
    scan: Option<Scan>,
    joints: Option<Joints>,
    /// Whether the bumper is pressed.
    bumper: Option<bool>,
    /// Where the robot's own navigation says it is on its map.
    located: Option<Located>,
    imu: Option<Inertia>,
    status: Option<String>,
}

/// An IMU's reading, in the robot's frame: x ahead, y left, z up.
#[derive(Deserialize)]
struct Inertia {
    /// rad/s
    turn: [f64; 3],
    /// m/s², with gravity.
    #[serde(default)]
    accel: [f64; 3],
}

#[derive(Deserialize)]
struct Located {
    position: [f64; 3],
    #[serde(default)]
    yaw: f64,
}

#[derive(Deserialize)]
struct Odom {
    position: [f64; 3],
    #[serde(default)]
    yaw: f64,
    orientation: Option<[f64; 4]>,
    /// In the robot's own frame, for display only.
    #[serde(default)]
    velocity: [f64; 3],
}

#[derive(Deserialize)]
struct Scan {
    angle_min: f32,
    angle_increment: f32,
    range_min: f32,
    range_max: f32,
    /// `null` where the laser hit nothing.
    ranges: Vec<Option<f32>>,
}

#[derive(Deserialize)]
struct Joints {
    names: Vec<String>,
    positions: Vec<f64>,
}

#[derive(Default)]
struct Shared {
    sensors: Sensors,
    status: Option<String>,
    closed: bool,
}

pub struct Json {
    stream: TcpStream,
    shared: Arc<Mutex<Shared>>,
}

impl Json {
    pub fn connect(address: &Address) -> anyhow::Result<Self> {
        let to = address
            .connect
            .as_deref()
            .context("enter the adapter's address, such as 192.168.1.20:9000")?;
        let stream = dial(to)?;
        stream.set_write_timeout(Some(Duration::from_millis(200)))?;
        let shared = Arc::new(Mutex::new(Shared::default()));
        let (read, write) = (stream.try_clone()?, shared.clone());
        std::thread::spawn(move || {
            listen(read, &write);
            let mut shared = lock(&write);
            shared.closed = true;
            shared
                .status
                .get_or_insert("The adapter closed the connection.".into());
        });
        Ok(Self { stream, shared })
    }

    fn write(&mut self, message: serde_json::Value) -> anyhow::Result<()> {
        if lock(&self.shared).closed {
            bail!("the adapter closed the connection");
        }
        writeln!(self.stream, "{message}").context("cannot send to the adapter")
    }
}

/// Connects without waiting for minutes.
pub(crate) fn dial(to: &str) -> anyhow::Result<TcpStream> {
    let all = to
        .to_socket_addrs()
        .with_context(|| format!("'{to}' is not a valid address"))?;
    let mut last = None;
    for a in all {
        match TcpStream::connect_timeout(&a, Duration::from_secs(3)) {
            Ok(s) => {
                s.set_nodelay(true)?;
                return Ok(s);
            }
            Err(e) => last = Some(e),
        }
    }
    Err(last.map_or_else(|| anyhow::anyhow!("no such host"), Into::into))
        .with_context(|| format!("cannot connect to {to}"))
}

fn listen(stream: TcpStream, shared: &Mutex<Shared>) {
    let start = Instant::now();
    let mut reader = BufReader::new(stream);
    let mut line = String::new();
    loop {
        line.clear();
        match reader.by_ref().take(MAX_LINE).read_line(&mut line) {
            Ok(n) if n > 0 && line.ends_with('\n') => {}
            _ => return,
        }
        // A message that does not parse counts as not received, so the brain's
        // sensor timeout stops the robot.
        match serde_json::from_str::<Message>(&line) {
            Ok(m) => store(m, start.elapsed().as_secs_f64(), &mut lock(shared)),
            Err(e) => {
                lock(shared).status = Some(format!("The adapter sent an invalid message: {e}"))
            }
        }
    }
}

fn store(m: Message, now: f64, shared: &mut Shared) {
    if let Some(o) = m.odom {
        let (sin, cos) = (o.yaw / 2.0).sin_cos();
        shared.sensors.odom = Some(Odometry {
            header: Header::new(now, "odom"),
            child_frame_id: "base_link".into(),
            pose: Pose {
                position: o.position,
                orientation: o.orientation.unwrap_or([0.0, 0.0, sin, cos]),
            },
            twist: Twist {
                linear: o.velocity,
                angular: [0.0; 3],
            },
            ..Default::default()
        });
    }
    if let Some(s) = m.scan {
        shared.sensors.scan = Some(LaserScan {
            header: Header::new(now, "laser"),
            angle_min: s.angle_min,
            angle_max: s.angle_min + s.angle_increment * s.ranges.len().saturating_sub(1) as f32,
            angle_increment: s.angle_increment,
            range_min: s.range_min,
            range_max: s.range_max,
            ranges: s
                .ranges
                .into_iter()
                .map(|r| r.unwrap_or(f32::INFINITY))
                .collect(),
            ..Default::default()
        });
    }
    if let Some(j) = m.joints {
        shared.sensors.joints = Some(JointState {
            header: Header::new(now, ""),
            name: j.names,
            position: j.positions,
            ..Default::default()
        });
    }
    if let Some(b) = m.bumper {
        shared.sensors.bumper = Some(b);
    }
    if let Some(i) = m.imu {
        shared.sensors.imu = Some(Imu {
            header: Header::new(now, "imu"),
            angular_velocity: i.turn,
            linear_acceleration: i.accel,
            ..Default::default()
        });
    }
    if let Some(l) = m.located {
        let (sin, cos) = (l.yaw / 2.0).sin_cos();
        shared.sensors.located = Some(PoseStamped {
            header: Header::new(now, "map"),
            pose: Pose {
                position: l.position,
                orientation: [0.0, 0.0, sin, cos],
            },
        });
    }
    if m.status.is_some() {
        shared.status = m.status.filter(|s| !s.is_empty());
    }
}

impl RobotLink for Json {
    fn sensors(&mut self) -> Sensors {
        std::mem::take(&mut lock(&self.shared).sensors)
    }

    fn send(&mut self, cmd: &Command) -> anyhow::Result<()> {
        self.write(match cmd {
            Command::Velocity(t) => {
                let [x, y, z] = t.linear;
                json!({"velocity": {"x": x, "y": y, "z": z, "turn": t.angular[2]}})
            }
            Command::Trajectory(t) => {
                let points: Vec<_> = (t.points.iter())
                    .map(|p| json!({"time": p.time_from_start.secs(), "positions": p.positions}))
                    .collect();
                json!({"trajectory": {"joints": t.joint_names, "points": points}})
            }
            Command::Gripper(close) => json!({"gripper": {"close": close}}),
        })
    }

    fn status(&self) -> Option<String> {
        lock(&self.shared).status.clone()
    }

    fn can_land(&self) -> bool {
        true
    }

    fn land(&mut self) -> anyhow::Result<()> {
        self.write(json!({"land": true}))
    }
}

impl Drop for Json {
    fn drop(&mut self) {
        // Also ends the thread.
        let _ = self.stream.shutdown(Shutdown::Both);
    }
}
