//! The simplest way to connect a robot that nothing else fits: a small program
//! next to the robot, in any language, that speaks JSON over TCP. One message
//! per line. `examples/adapter.py` explains the messages and is a start.

use crate::{Address, CONNECT_AGAIN, RobotLink, dial, lock};
use anyhow::{Context, bail};
use robo_msgs::{
    Command, Header, Imu, JointState, LaserScan, Odometry, Pose, PoseStamped, Sensors, Twist,
};
use serde::Deserialize;
use serde_json::json;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{Shutdown, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Longer lines are not from an adapter.
const MAX_LINE: u64 = 1_000_000;
/// A message that did not parse is told until this many good ones came.
const FORGIVEN_AFTER: u32 = 20;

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
    /// What the adapter itself says, such as its battery.
    status: Option<String>,
    /// Why the last message that did not parse did not, and how many good
    /// ones came since.
    invalid: Option<(String, u32)>,
    /// Why the connection ended, once it did.
    closed: Option<String>,
}

impl Shared {
    /// What the user should know first: that the connection ended, then that
    /// messages do not parse, then what the adapter says.
    fn status(&self) -> Option<String> {
        let invalid = self.invalid.as_ref().map(|(why, _)| why.clone());
        let first = self.closed.clone().or(invalid);
        first.or_else(|| self.status.clone())
    }

    /// Notes how the connection ended, unless it ended before.
    fn close(&mut self, why: String) {
        self.closed.get_or_insert(why);
    }
}

pub struct Json {
    stream: TcpStream,
    shared: Arc<Mutex<Shared>>,
    /// Whether `send` has said once that the connection ended. The status
    /// keeps saying it.
    told: bool,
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
            lock(&write).close(format!(
                "The adapter closed the connection. {CONNECT_AGAIN}"
            ));
        });
        Ok(Self {
            stream,
            shared,
            told: false,
        })
    }

    /// Sends one whole line, or ends the connection: part of a line followed
    /// by the next message would be nonsense to the adapter.
    fn write(&mut self, message: serde_json::Value) -> anyhow::Result<()> {
        let closed = lock(&self.shared).closed.clone();
        if let Some(why) = closed {
            // Once: the status keeps saying it.
            if std::mem::replace(&mut self.told, true) {
                return Ok(());
            }
            bail!(why);
        }
        let line = format!("{message}\n");
        if let Err(e) = self.stream.write_all(line.as_bytes()) {
            let _ = self.stream.shutdown(Shutdown::Both);
            let why = format!(
                "Sending to the adapter failed ({e}), so the connection was ended. \
                 {CONNECT_AGAIN}"
            );
            lock(&self.shared).close(why.clone());
            self.told = true;
            bail!(why);
        }
        Ok(())
    }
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
        let parsed = serde_json::from_str::<Message>(&line);
        let mut guard = lock(shared);
        match parsed {
            Ok(m) => store(m, start.elapsed().as_secs_f64(), &mut guard),
            Err(e) => {
                let why = format!("The adapter sent an invalid message: {e}");
                guard.invalid = Some((why, 0));
            }
        }
    }
}

fn store(m: Message, now: f64, shared: &mut Shared) {
    let forgiven = shared.invalid.as_mut().is_some_and(|(_, good)| {
        *good += 1;
        *good >= FORGIVEN_AFTER
    });
    if forgiven {
        shared.invalid = None;
    }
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
        // Each joint's name needs its position.
        let (names, positions) = (j.names.len(), j.positions.len());
        if names == positions {
            shared.sensors.joints = Some(JointState {
                header: Header::new(now, ""),
                name: j.names,
                position: j.positions,
                ..Default::default()
            });
        } else {
            let why = format!(
                "The adapter sent {names} joint names and {positions} positions: they must be \
                 as many."
            );
            shared.invalid = Some((why, 0));
        }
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
        lock(&self.shared).status()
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

#[cfg(test)]
mod tests {
    use super::*;

    fn message(text: &str) -> Message {
        serde_json::from_str(text).unwrap()
    }

    #[test]
    fn joints_without_their_positions_are_not_used() {
        let mut shared = Shared::default();
        let odd = r#"{"joints": {"names": ["a", "b"], "positions": [0.1]}, "bumper": true}"#;
        store(message(odd), 1.0, &mut shared);
        assert!(shared.sensors.joints.is_none());
        // The rest of the message counts.
        assert_eq!(shared.sensors.bumper, Some(true));
        let status = shared.status().unwrap();
        assert!(status.contains("2 joint names and 1 positions"), "{status}");
        let even = r#"{"joints": {"names": ["a"], "positions": [0.1]}}"#;
        store(message(even), 1.1, &mut shared);
        assert_eq!(shared.sensors.joints.unwrap().position, [0.1]);
    }

    #[test]
    fn the_status_tells_what_matters_most() {
        let mut shared = Shared::default();
        store(message(r#"{"status": "battery 80%"}"#), 0.0, &mut shared);
        assert_eq!(shared.status().as_deref(), Some("battery 80%"));
        shared.invalid = Some(("The adapter sent an invalid message".into(), 0));
        assert!(shared.status().unwrap().contains("invalid"));
        // Good messages make it forgotten.
        for _ in 0..FORGIVEN_AFTER {
            store(message("{}"), 0.0, &mut shared);
        }
        assert_eq!(shared.status().as_deref(), Some("battery 80%"));
        // An ended connection comes first, and the first reason stays.
        shared.close(format!(
            "The adapter closed the connection. {CONNECT_AGAIN}"
        ));
        shared.close("Later".into());
        assert!(shared.status().unwrap().ends_with(CONNECT_AGAIN));
    }
}
