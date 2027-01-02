//! Connects the brain to robots. Each kind of robot speaks its own language;
//! an adapter translates it to and from the messages that the brain knows.

mod arm;
mod audio;
mod camera;
mod devices;
mod driver;
mod feed;
mod frames;
mod json;
mod mav;
pub mod net;
mod practice;
mod ros;
mod sinking;
mod slam;
mod topics;
mod unitree;
mod ur;

pub use audio::Audio;
pub use camera::{Cloud, Picture};
pub use devices::{Readings, RealBattery, RealWheels};
pub use driver::{Costmap, Driver, Frame, Report, Terms};
pub use feed::{Feed, FeedControl, Kind as FeedKind, Playing, Source, offer, withdraw};
pub use frames::Frames;
pub use practice::{Practice, act_as_robot};
pub use ros::{Description, ToBrain, ToRobot, describe};
pub use sinking::Sinking;
pub use slam::SlamOrder;
pub use topics::{Listened, Measured, SensorTopic, sensor_topics};

use anyhow::Context;
use robo_msgs::{
    Command, Connection, JointState, NavPath, OccupancyGrid, PoseStamped,
    PoseWithCovarianceStamped, RobotConfig, Sensors, Twist,
};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::mpsc::Receiver;
use std::sync::{Mutex, MutexGuard, PoisonError};
use std::time::Duration;

/// Where to find the other side.
#[derive(Clone, Debug, Default)]
pub struct Address {
    /// What it looks like depends on the robot; see `Connection::example`.
    /// Empty: look on the local network, for robots that can be found there.
    pub connect: Option<String>,
    /// Zenoh only: wait for the other side, for example on `tcp/0.0.0.0:7447`.
    pub listen: Option<String>,
    /// Zenoh only: put before every topic, to tell several robots apart.
    pub namespace: String,
}

/// A ROS 2 topic that a robot uses.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Offer {
    pub topic: String,
    /// Such as `nav_msgs/msg/Odometry`
    pub kind: String,
    /// The robot listens to it, instead of sending it.
    pub listens: bool,
}

/// How a topic that the app listens to arrives.
#[derive(Clone, Debug, PartialEq)]
pub struct Traffic {
    pub topic: String,
    /// Messages per second, lately.
    pub rate: f64,
    /// Seconds since the last one. None if none came.
    pub age: Option<f64>,
}

/// How the robot's own navigation, such as Nav2, or its own motion
/// planning, such as MoveIt, does with a goal.
#[derive(Clone, Debug, PartialEq)]
pub enum Navigation {
    /// Sent, and not answered yet.
    Sent,
    Moving,
    Reached,
    /// Refused, given up, or cancelled, and why.
    Failed(String),
}

/// The answer of a service, once it comes, or why none came.
pub type Answer = Receiver<Result<Vec<u8>, String>>;

/// The brain's end of a connection to a robot.
///
/// Implementations must make the robot stop by itself when commands stop
/// coming, or rely on a robot that does.
pub trait RobotLink: Send + Sync {
    /// What arrived since the last call. Never waits.
    fn sensors(&mut self) -> Sensors;
    /// Called about 20 times per second for velocities, and once for each
    /// trajectory. Never waits long.
    fn send(&mut self, cmd: &Command) -> anyhow::Result<()>;
    /// Stops the robot, as the last thing before the connection ends. Unlike
    /// a velocity of 0 by `send`, which is dropped on a busy network because
    /// the next one follows soon, no other follows this one: it must arrive.
    fn send_stop(&mut self) -> anyhow::Result<()> {
        self.send(&Command::Velocity(Twist::default()))
    }
    /// The robot's own map, when a new one has arrived. Large: only sent
    /// when it changes.
    fn robot_map(&mut self) -> Option<robo_msgs::OccupancyGrid> {
        None
    }
    /// The camera's newest picture, if one arrived since the last call.
    fn camera(&mut self) -> Option<anyhow::Result<Picture>> {
        None
    }
    /// The depth camera's newest picture, if one arrived since the last call.
    fn depth(&mut self) -> Option<anyhow::Result<Picture>> {
        None
    }
    /// The thermal camera's newest picture, if one arrived since the last call.
    fn thermal(&mut self) -> Option<anyhow::Result<Picture>> {
        None
    }
    /// The newest points of a 3D lidar or depth camera, if some arrived since
    /// the last call.
    fn cloud(&mut self) -> Option<anyhow::Result<Cloud>> {
        None
    }
    /// The newest pictures of the connected cameras after the first, by
    /// name: of those that sent one since the last call.
    fn other_cameras(&mut self) -> Vec<(String, anyhow::Result<Picture>)> {
        Vec::new()
    }
    /// The same for thermal cameras.
    fn other_thermals(&mut self) -> Vec<(String, anyhow::Result<Picture>)> {
        Vec::new()
    }
    /// The same for the points of 3D lidars.
    fn other_clouds(&mut self) -> Vec<(String, anyhow::Result<Cloud>)> {
        Vec::new()
    }
    /// What the robot's microphone heard since the last call. None if
    /// nothing came, or the robot has no microphone.
    fn audio(&mut self) -> Option<Audio> {
        None
    }
    /// Says `text` on the robot's speaker, without waiting for it. False if
    /// the robot has no speaker.
    fn say(&mut self, _text: &str) -> anyhow::Result<bool> {
        Ok(false)
    }
    /// A walking robot sits down if `sit`, or else stands up again, without
    /// waiting. False if it cannot be told so through this connection.
    fn sit(&mut self, _sit: bool) -> anyhow::Result<bool> {
        Ok(false)
    }
    /// Whether a walking robot sits now, as it last reported. None if its
    /// connection does not tell, or nothing came yet: then a sit or stand
    /// step just waits a moment.
    fn sitting(&self) -> Option<bool> {
        None
    }
    /// How high a walking robot's body is above the floor, in metres, as it
    /// last reported. None if its connection does not tell: then an arm
    /// that it carries goes down by its robot file's `sit_drop` while it
    /// sits.
    fn body_height(&self) -> Option<f64> {
        None
    }
    /// Where the robot's parts are, from ROS's tf, if it sends them.
    fn frames(&self) -> Option<Frames> {
        None
    }
    /// Nav2's global and local costmaps, when new ones have arrived.
    fn costmaps(&mut self) -> [Option<OccupancyGrid>; 2] {
        [None, None]
    }
    /// The path that the robot's own navigation plans, when a new one has
    /// arrived.
    fn plan(&mut self) -> Option<NavPath> {
        None
    }
    /// Tells the robot's own navigation, such as AMCL, where it stands.
    fn set_pose(&mut self, _pose: &PoseWithCovarianceStamped) -> anyhow::Result<()> {
        anyhow::bail!("this robot cannot be told where it stands")
    }
    /// Gives a goal to the robot's own navigation, such as Nav2, instead of
    /// driving it there. `navigation` tells how it goes.
    fn navigate(&mut self, _goal: &PoseStamped) -> anyhow::Result<()> {
        anyhow::bail!("this robot has no navigation of its own")
    }
    /// How the robot's own navigation does with the last goal.
    fn navigation(&mut self) -> Option<Navigation> {
        None
    }
    /// Gives an arm's goal in joint values to the robot's own motion
    /// planning, such as MoveIt, which finds a way there and moves the arm.
    /// `straight` moves the tool along a straight line. `navigation` tells
    /// how it goes.
    fn move_arm(&mut self, _joints: &JointState, _straight: bool) -> anyhow::Result<()> {
        anyhow::bail!("this robot has no motion planning of its own")
    }
    /// Tells the robot's own navigation or motion planning to give up its
    /// goal. Never waits.
    fn cancel_navigation(&mut self) {}
    /// Tells the robot's own navigation, such as Nav2, to drive at most at
    /// `share` of its own speed limits, from 0 to 1. Never waits long.
    fn limit_speed(&mut self, _share: f64) -> anyhow::Result<()> {
        Ok(())
    }
    /// A goal sent by another program, such as RViz.
    fn goal(&mut self) -> Option<PoseStamped> {
        None
    }
    /// What the user should know: why the robot does not move, for example.
    fn status(&self) -> Option<String> {
        None
    }
    /// The topics of a ROS 2 robot, to find the right names.
    fn offers(&self) -> Vec<Offer> {
        Vec::new()
    }
    /// How the topics that the app listens to arrive, since the last call.
    fn traffic(&self) -> Vec<Traffic> {
        Vec::new()
    }
    fn can_land(&self) -> bool {
        false
    }
    /// Lands a drone where it is.
    fn land(&mut self) -> anyhow::Result<()> {
        anyhow::bail!("this robot cannot land by itself")
    }
    /// What the robot's satellite positioning, compass and barometer said
    /// last, and where its heads that the app turns are, if anything new
    /// came since the last call.
    fn readings(&mut self) -> Option<Readings> {
        None
    }
    /// Switches the light called `name` on or off, and gives it a colour,
    /// without waiting. False if the robot file does not let the app command
    /// it, with `command = true`: then nothing is sent.
    fn light(
        &mut self,
        _name: &str,
        _on: Option<bool>,
        _colour: Option<[u8; 3]>,
    ) -> anyhow::Result<bool> {
        Ok(false)
    }
    /// Dims the light called `name` to `share` of its full brightness, 0 to
    /// 1, without waiting. False if the robot file does not let the app
    /// command it, with `command = true`: then nothing is sent.
    fn brightness(&mut self, _name: &str, _share: f64) -> anyhow::Result<bool> {
        Ok(false)
    }
    /// Turns the pan-tilt head called `name` to `pan` and `tilt`, in
    /// degrees, as far as it goes. False if the robot file does not let the
    /// app turn it, with `command = true`: then nothing is sent.
    fn turn_head(&mut self, _name: &str, _pan: f64, _tilt: f64) -> anyhow::Result<bool> {
        Ok(false)
    }
    /// Stops the heads that were turned where they are, as STOP does.
    fn hold_heads(&mut self) {}
    /// Sends a command for the tool of the arm called `arm`, one of those
    /// beside the robot's first: `Command::Gripper` or `Command::UseTool`.
    fn other_arm_tool(&mut self, _arm: &str, _cmd: &Command) -> anyhow::Result<()> {
        anyhow::bail!("this connection moves only the robot's first arm")
    }
    /// Calls a ROS 2 service of the robot, such as one of its SLAM, without
    /// waiting for the answer. None comes after `wait`.
    fn call(
        &mut self,
        _service: &str,
        _request: Vec<u8>,
        _wait: Duration,
    ) -> anyhow::Result<Answer> {
        anyhow::bail!("this robot has no services")
    }
}

/// Connects in the way that the robot file asks for.
pub fn connect(cfg: &RobotConfig, address: &Address) -> anyhow::Result<Box<dyn RobotLink>> {
    // A lidar carried by hand or a recording, whatever the robot file says.
    if let Some(feed) = feed::claim(address) {
        return Ok(Box::new(feed));
    }
    let unitree = |model| anyhow::Ok(Box::new(unitree::Unitree::connect(cfg, address, model)?));
    if let Some(why) = arm_needs_ros(cfg) {
        anyhow::bail!(why);
    }
    Ok(match cfg.connection {
        Connection::Ros2 => Box::new(ToRobot::connect(cfg, address)?),
        Connection::Unitree => unitree(unitree::Model::Go2)?,
        Connection::UnitreeG1 => unitree(unitree::Model::G1)?,
        Connection::UnitreeH1 => unitree(unitree::Model::H1)?,
        Connection::Mavlink => Box::new(mav::Px4::connect(address)?),
        Connection::Ur => Box::new(ur::Ur::connect(cfg, address)?),
        Connection::Json => Box::new(json::Json::connect(address)?),
    })
}

/// Whether the arms that a robot carries beside its first, its file's
/// `more_arms`, move on the real robot too: through ROS 2, also with
/// Unitree's connection, each on its own topics under its name, or through a
/// JSON adapter.
pub fn moves_other_arms(cfg: &RobotConfig) -> bool {
    let through = match cfg.connection {
        Connection::Ros2 | Connection::Json => true,
        Connection::Unitree | Connection::UnitreeG1 | Connection::UnitreeH1 => true,
        Connection::Ur | Connection::Mavlink => false,
    };
    through && !cfg.more_arms().is_empty()
}

/// Why the arm that a wheeled or walking robot carries cannot be reached on
/// the connection of its robot file, if it cannot. The arm then needs ROS 2,
/// or Unitree's connection, whose bridge also carries ROS 2 topics, or a JSON
/// adapter.
pub fn arm_needs_ros(cfg: &RobotConfig) -> Option<&'static str> {
    cfg.carried_arm()?;
    match cfg.connection {
        Connection::Ros2 | Connection::Json => None,
        Connection::Unitree | Connection::UnitreeG1 | Connection::UnitreeH1 => None,
        Connection::Ur => Some(UR_ON_A_BASE),
        Connection::Mavlink => Some(NO_ARM_HERE),
    }
}

const UR_ON_A_BASE: &str = "This robot carries a Universal Robots arm. For now, connect such a \
                            robot through ROS 2: start ur_robot_driver for the arm and the \
                            base's own driver on the robot, and choose \"ros2\" as the \
                            connection in the robot file. Then one connection drives the base \
                            and moves the arm.";
const NO_ARM_HERE: &str = "MAVLink cannot move an arm. Connect a robot that carries an arm \
                           through ROS 2.";

/// The end of a message about a connection that ended. Nothing more is sent
/// on it.
const CONNECT_AGAIN: &str = "Connect again to continue.";

/// Why a real robot cannot turn a tool on or off.
fn cannot_switch(tool: &robo_msgs::Tool) -> anyhow::Error {
    if tool.kind == robo_msgs::ToolKind::None {
        return anyhow::anyhow!("this arm has no gripper in its robot file");
    }
    let name = &tool.name;
    anyhow::anyhow!(
        "the tool '{name}' cannot be turned on or off on this robot: give it an output that \
         this connection can use in the robot file"
    )
}

/// Connects by TCP without waiting for minutes.
fn dial(to: &str) -> anyhow::Result<TcpStream> {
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

/// A thread that failed must not take the connection down with it.
fn lock<T>(shared: &Mutex<T>) -> MutexGuard<'_, T> {
    shared.lock().unwrap_or_else(PoisonError::into_inner)
}
