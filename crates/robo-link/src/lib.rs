//! Carries messages between a robot and its brain over Zenoh. The other end
//! can be the simulator, a driver, or a ROS 2 robot behind the Zenoh bridge.

use anyhow::{Context, anyhow};
use robo_msgs::{
    Command, Header, PoseStamped, RobotConfig, RobotKind, Sensors, Topics, TwistStamped, decode,
    encode,
};
use serde::{Serialize, de::DeserializeOwned};
use std::sync::{Arc, Mutex};
use std::time::{SystemTime, UNIX_EPOCH};
use zenoh::qos::{CongestionControl, Priority};
use zenoh::{Session, Wait};

/// Where to find the other side.
#[derive(Clone, Debug, Default)]
pub struct Address {
    /// For example `tcp/192.168.1.20:7447`. Empty: look on the local network.
    pub connect: Option<String>,
    /// For example `tcp/0.0.0.0:7447`, to wait for the other side.
    pub listen: Option<String>,
    /// Put before every topic, to tell several robots apart.
    pub namespace: String,
}

struct Link {
    session: Session,
    namespace: String,
}

/// Keeps the newest message only: old measurements are worth nothing.
struct Latest<T>(Arc<Mutex<Option<T>>>);

impl<T> Latest<T> {
    fn take(&self) -> Option<T> {
        self.0.lock().ok()?.take()
    }
}

impl Link {
    fn open(address: &Address) -> anyhow::Result<Self> {
        let mut config = zenoh::Config::default();
        let mut set = |key: &str, value: String| {
            config
                .insert_json5(key, &value)
                .map_err(|e| anyhow!("invalid address: {e}"))
        };
        if let Some(to) = &address.connect {
            set("connect/endpoints", format!("[{to:?}]"))?;
        }
        if let Some(on) = &address.listen {
            set("listen/endpoints", format!("[{on:?}]"))?;
        }
        let session = zenoh::open(config)
            .wait()
            .map_err(|e| anyhow!("{e}"))
            .context("cannot open the connection")?;
        Ok(Self {
            session,
            namespace: address.namespace.trim_matches('/').to_owned(),
        })
    }

    fn key(&self, topic: &str) -> String {
        let topic = topic.trim_matches('/');
        if self.namespace.is_empty() {
            topic.into()
        } else {
            format!("{}/{topic}", self.namespace)
        }
    }

    /// `must_arrive` waits for a busy network instead of dropping the message.
    fn publish<T: Serialize>(&self, topic: &str, msg: &T, must_arrive: bool) -> anyhow::Result<()> {
        let control = if must_arrive {
            CongestionControl::Block
        } else {
            CongestionControl::Drop
        };
        self.session
            .put(self.key(topic), encode(msg)?)
            .congestion_control(control)
            .priority(Priority::RealTime)
            .wait()
            .map_err(|e| anyhow!("cannot send '{topic}': {e}"))
    }

    fn latest<T: DeserializeOwned + Send + 'static>(
        &self,
        topic: &str,
    ) -> anyhow::Result<Latest<T>> {
        let slot = Arc::new(Mutex::new(None));
        let write = slot.clone();
        self.session
            .declare_subscriber(self.key(topic))
            .callback(move |sample| {
                // A message that does not parse counts as not received, so the
                // brain's sensor timeout stops the robot.
                if let Ok(msg) = decode::<T>(&sample.payload().to_bytes())
                    && let Ok(mut slot) = write.lock()
                {
                    *slot = Some(msg);
                }
            })
            .background()
            .wait()
            .map_err(|e| anyhow!("cannot listen to '{topic}': {e}"))?;
        Ok(Latest(slot))
    }
}

/// The brain's end of the connection.
pub struct ToRobot {
    link: Link,
    topics: Topics,
    sensors: (
        Latest<robo_msgs::Odometry>,
        Latest<robo_msgs::LaserScan>,
        Latest<robo_msgs::JointState>,
    ),
    goal: Latest<PoseStamped>,
}

impl ToRobot {
    pub fn connect(cfg: &RobotConfig, address: &Address) -> anyhow::Result<Self> {
        let link = Link::open(address)?;
        let topics = cfg.topics.clone();
        Ok(Self {
            sensors: (
                link.latest(&topics.odom)?,
                link.latest(&topics.scan)?,
                link.latest(&topics.joint_states)?,
            ),
            goal: link.latest(&topics.goal)?,
            link,
            topics,
        })
    }

    /// What arrived since the last call.
    pub fn sensors(&self) -> Sensors {
        let (odom, scan, joints) = &self.sensors;
        Sensors {
            odom: odom.take(),
            scan: scan.take(),
            joints: joints.take(),
        }
    }

    /// A goal sent by another program, such as RViz.
    pub fn goal(&self) -> Option<PoseStamped> {
        self.goal.take()
    }

    pub fn send(&self, cmd: &Command) -> anyhow::Result<()> {
        match cmd {
            // A lost velocity is replaced 50 ms later; a late one is harmful.
            Command::Velocity(t) if self.topics.cmd_vel_stamped => {
                let now = SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .unwrap_or_default();
                let header = Header::new(now.as_secs_f64(), "base_link");
                let msg = TwistStamped { header, twist: *t };
                self.link.publish(&self.topics.cmd_vel, &msg, false)
            }
            Command::Velocity(t) => self.link.publish(&self.topics.cmd_vel, t, false),
            Command::Trajectory(t) => self.link.publish(&self.topics.joint_trajectory, t, true),
        }
    }
}

/// The robot's end of the connection: for the simulator and for drivers.
pub struct ToBrain {
    link: Link,
    topics: Topics,
    is_arm: bool,
    velocity: Latest<robo_msgs::Twist>,
    stamped: Latest<TwistStamped>,
    trajectory: Latest<robo_msgs::JointTrajectory>,
}

impl ToBrain {
    pub fn connect(cfg: &RobotConfig, address: &Address) -> anyhow::Result<Self> {
        let link = Link::open(address)?;
        let topics = cfg.topics.clone();
        Ok(Self {
            is_arm: matches!(cfg.kind, RobotKind::Arm(_)),
            velocity: link.latest(&topics.cmd_vel)?,
            stamped: link.latest(&topics.cmd_vel)?,
            trajectory: link.latest(&topics.joint_trajectory)?,
            link,
            topics,
        })
    }

    pub fn send(&self, sensors: &Sensors) -> anyhow::Result<()> {
        if let Some(m) = &sensors.odom {
            self.link.publish(&self.topics.odom, m, false)?;
        }
        if let Some(m) = &sensors.scan {
            self.link.publish(&self.topics.scan, m, false)?;
        }
        if let Some(m) = &sensors.joints {
            self.link.publish(&self.topics.joint_states, m, false)?;
        }
        Ok(())
    }

    pub fn command(&self) -> Option<Command> {
        if self.is_arm {
            self.trajectory.take().map(Command::Trajectory)
        } else if self.topics.cmd_vel_stamped {
            self.stamped.take().map(|m| Command::Velocity(m.twist))
        } else {
            self.velocity.take().map(Command::Velocity)
        }
    }
}
