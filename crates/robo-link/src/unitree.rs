//! Unitree's walking robots. They run ROS 2 compatible messages of their own:
//! commands are JSON inside `unitree_api/Request`, and the robot reports its
//! position as `unitree_go/SportModeState`. Both pass through the Zenoh bridge.
//! An arm that the robot carries, such as a Unitree D1, is moved through the
//! same bridge with ROS 2's usual messages, as the topics in the robot file
//! say.

use crate::arm::ArmPart;
use crate::devices::{Devices, Readings};
use crate::ros::{Latest, Link};
use crate::{Address, RobotLink, Traffic};
use robo_msgs::{
    Command, Header, LaserScan, Odometry, Pose, PoseStamped, RobotConfig, Sensors, Time, Twist,
};
use serde::{Deserialize, Serialize};
use serde_json::json;

#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Model {
    /// And B2.
    Go2,
    G1,
    H1,
}

impl Model {
    fn requests(self) -> &'static str {
        match self {
            Model::Go2 | Model::G1 => "api/sport/request",
            Model::H1 => "api/loco/request",
        }
    }

    fn state(self) -> &'static str {
        match self {
            Model::Go2 => "sportmodestate",
            Model::G1 | Model::H1 => "odommodestate",
        }
    }
}

/// `unitree_api/Request`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
struct Request {
    id: i64,
    api_id: i64,
    lease_id: i64,
    priority: i32,
    noreply: bool,
    parameter: String,
    binary: Vec<u8>,
}

/// `unitree_go/SportModeState`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
struct SportModeState {
    stamp: Time,
    error_code: u32,
    /// w, x, y, z
    quaternion: [f32; 4],
    gyroscope: [f32; 3],
    accelerometer: [f32; 3],
    rpy: [f32; 3],
    temperature: i8,
    mode: u8,
    progress: f32,
    gait_type: u8,
    foot_raise_height: f32,
    position: [f32; 3],
    body_height: f32,
    velocity: [f32; 3],
    yaw_speed: f32,
    range_obstacle: [f32; 4],
    foot_force: [i16; 4],
    foot_position_body: [f32; 12],
    foot_speed_body: [f32; 12],
}

/// The `mode` of a `SportModeState` while the robot sits, after the sport
/// API's Sit: "10. sit" in the list of modes of unitree_ros2's README.
const SIT_MODE: u8 = 10;

pub(crate) struct Unitree {
    link: Link,
    model: Model,
    state: Latest<SportModeState>,
    /// The `mode` of the last `SportModeState`.
    mode: Option<u8>,
    /// Its `body_height`, if it gave one.
    height: Option<f64>,
    scan: Latest<LaserScan>,
    goal: Latest<PoseStamped>,
    sent: i64,
    /// The arm that it carries, if any.
    arm: Option<ArmPart>,
    /// Satellite positioning, compass and barometer, and the lights and
    /// heads that the app may command, over the same bridge.
    devices: Devices,
}

impl Unitree {
    pub fn connect(cfg: &RobotConfig, address: &Address, model: Model) -> anyhow::Result<Self> {
        let link = Link::open(address)?;
        let arm = match cfg.carried_arm() {
            Some(_) => Some(ArmPart::listen(&link, cfg)?),
            None => None,
        };
        Ok(Self {
            state: link.latest(model.state())?,
            mode: None,
            height: None,
            scan: link.latest(&cfg.topics.scan)?,
            goal: link.latest(&cfg.topics.goal)?,
            arm,
            devices: Devices::listen(&link, cfg)?,
            link,
            model,
            sent: 0,
        })
    }
}

fn odometry(s: &SportModeState) -> Odometry {
    let [w, x, y, z] = s.quaternion.map(f64::from);
    let [px, py, pz] = s.position.map(f64::from);
    Odometry {
        header: Header {
            stamp: s.stamp,
            frame_id: "odom".into(),
        },
        child_frame_id: "base_link".into(),
        pose: Pose {
            // It reports its body, and the brain wants the floor below.
            position: [px, py, pz - f64::from(s.body_height)],
            orientation: [x, y, z, w],
        },
        twist: Twist {
            linear: s.velocity.map(f64::from),
            angular: [0.0, 0.0, f64::from(s.yaw_speed)],
        },
        ..Default::default()
    }
}

/// The robot's own names for a velocity.
fn request(model: Model, id: i64, t: &Twist) -> Request {
    let [x, y, _] = t.linear;
    let turn = t.angular[2];
    let still = x == 0.0 && y == 0.0 && turn == 0.0;
    let (api_id, parameter) = match model {
        // Standing still by a walking command would step on the spot.
        Model::Go2 if still => (1003, String::new()),
        Model::Go2 => (1008, json!({"x": x, "y": y, "z": turn}).to_string()),
        // The robot stops by itself when the duration is over.
        Model::G1 | Model::H1 => (
            if model == Model::G1 { 7105 } else { 8105 },
            json!({"velocity": [x, y, turn], "duration": 0.5}).to_string(),
        ),
    };
    Request {
        id,
        api_id,
        parameter,
        ..Default::default()
    }
}

/// Sitting down, or standing up from sitting, in the sport API: only the
/// robot dogs have it. None for the humanoids.
fn posture(model: Model, id: i64, sit: bool) -> Option<Request> {
    // Sit and RiseSit.
    let api_id = match model {
        Model::Go2 if sit => 1009,
        Model::Go2 => 1010,
        Model::G1 | Model::H1 => return None,
    };
    Some(Request {
        id,
        api_id,
        ..Default::default()
    })
}

/// Whether a robot dog sits, by the `mode` it reported last. None for the
/// humanoids, which do not sit, and whose modes mean other things.
fn sits(model: Model, mode: Option<u8>) -> Option<bool> {
    match model {
        Model::Go2 => mode.map(|m| m == SIT_MODE),
        Model::G1 | Model::H1 => None,
    }
}

/// The height of the robot's body above the floor, as it reports it. None
/// if it leaves it at 0, as for a field that it does not fill.
fn height(s: &SportModeState) -> Option<f64> {
    let h = f64::from(s.body_height);
    (h.is_finite() && h > 0.0).then_some(h)
}

impl Unitree {
    /// Sends a velocity request. `must_arrive` waits for a busy network
    /// instead of dropping it.
    fn velocity(&mut self, t: &Twist, must_arrive: bool) -> anyhow::Result<()> {
        self.sent += 1;
        let msg = request(self.model, self.sent, t);
        self.link.publish(self.model.requests(), &msg, must_arrive)
    }
}

impl RobotLink for Unitree {
    fn sensors(&mut self) -> Sensors {
        let state = self.state.take();
        if let Some(s) = &state {
            self.mode = Some(s.mode);
            self.height = height(s);
        }
        Sensors {
            odom: state.map(|s| odometry(&s)),
            scan: self.scan.take(),
            joints: self.arm.as_mut().and_then(ArmPart::joints),
            ..Default::default()
        }
    }

    fn send(&mut self, cmd: &Command) -> anyhow::Result<()> {
        let Command::Velocity(t) = cmd else {
            return match &mut self.arm {
                Some(arm) => arm.send(&self.link, cmd),
                None => anyhow::bail!("a walking robot without an arm only understands velocities"),
            };
        };
        self.velocity(t, false)
    }

    fn send_stop(&mut self) -> anyhow::Result<()> {
        // Nothing replaces the last one.
        self.velocity(&Twist::default(), true)
    }

    fn sit(&mut self, sit: bool) -> anyhow::Result<bool> {
        let Some(msg) = posture(self.model, self.sent + 1, sit) else {
            return Ok(false);
        };
        self.sent += 1;
        // Sent once, unlike velocities: it must arrive.
        self.link.publish(self.model.requests(), &msg, true)?;
        Ok(true)
    }

    fn sitting(&self) -> Option<bool> {
        sits(self.model, self.mode)
    }

    fn body_height(&self) -> Option<f64> {
        self.height
    }

    fn goal(&mut self) -> Option<PoseStamped> {
        self.goal.take()
    }

    fn status(&self) -> Option<String> {
        self.arm.as_ref()?.status()
    }

    fn traffic(&self) -> Vec<Traffic> {
        self.link.traffic()
    }

    fn readings(&mut self) -> Option<Readings> {
        self.devices.readings()
    }

    fn light(
        &mut self,
        name: &str,
        on: Option<bool>,
        colour: Option<[u8; 3]>,
    ) -> anyhow::Result<bool> {
        self.devices.light(&self.link, name, on, colour)
    }

    fn brightness(&mut self, name: &str, share: f64) -> anyhow::Result<bool> {
        self.devices.brightness(&self.link, name, share)
    }

    fn turn_head(&mut self, name: &str, pan: f64, tilt: f64) -> anyhow::Result<bool> {
        self.devices.turn_head(&self.link, name, pan, tilt)
    }

    fn hold_heads(&mut self) {
        self.devices.hold_heads(&self.link);
    }

    fn other_arm_tool(&mut self, arm: &str, cmd: &Command) -> anyhow::Result<()> {
        match &mut self.arm {
            Some(part) => part.send_to(&self.link, arm, cmd),
            None => anyhow::bail!("this robot carries no arm"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robo_msgs::{decode, encode};

    #[test]
    fn requests_have_unitrees_layout() {
        let t = Twist {
            linear: [0.5, 0.0, 0.0],
            angular: [0.0, 0.0, -0.25],
        };
        let r = request(Model::Go2, 7, &t);
        assert_eq!(r.api_id, 1008);
        let bytes = encode(&r).unwrap();
        // After the CDR header: three int64, one int32, one bool, padding, and
        // the length of the string.
        assert_eq!(bytes[4..12], 7i64.to_le_bytes());
        assert_eq!(bytes[12..20], 1008i64.to_le_bytes());
        let length = u32::from_le_bytes(bytes[36..40].try_into().unwrap()) as usize;
        let text = std::str::from_utf8(&bytes[40..40 + length - 1]).unwrap();
        let v: serde_json::Value = serde_json::from_str(text).unwrap();
        assert_eq!(v, json!({"x": 0.5, "y": 0.0, "z": -0.25}));
        assert_eq!(request(Model::Go2, 8, &Twist::default()).api_id, 1003);
        assert_eq!(decode::<Request>(&bytes).unwrap(), r);
    }

    #[test]
    fn robot_dogs_sit_and_stand_up() {
        let sit = posture(Model::Go2, 3, true).map(|r| (r.id, r.api_id));
        assert_eq!(sit, Some((3, 1009)));
        assert_eq!(posture(Model::Go2, 4, false).map(|r| r.api_id), Some(1010));
        assert!(posture(Model::G1, 5, true).is_none() && posture(Model::H1, 5, false).is_none());
    }

    #[test]
    fn robots_report_the_height_of_their_body() {
        let at = |body_height| SportModeState {
            body_height,
            ..Default::default()
        };
        assert_eq!(height(&at(0.25)), Some(f64::from(0.25f32)));
        assert_eq!(height(&at(0.0)), None);
        assert_eq!(height(&at(f32::NAN)), None);
    }

    #[test]
    fn robot_dogs_say_whether_they_sit() {
        assert_eq!(sits(Model::Go2, Some(10)), Some(true));
        // Balance stand, and walking.
        assert_eq!(sits(Model::Go2, Some(1)), Some(false));
        assert_eq!(sits(Model::Go2, Some(3)), Some(false));
        // Nothing came yet.
        assert_eq!(sits(Model::Go2, None), None);
        assert_eq!(sits(Model::G1, Some(10)), None);
        assert_eq!(sits(Model::H1, Some(10)), None);
    }
}
