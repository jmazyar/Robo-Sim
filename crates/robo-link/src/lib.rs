//! Connects the brain to robots. Each kind of robot speaks its own language;
//! an adapter translates it to and from the messages that the brain knows.

mod json;
mod mav;
mod ros;
mod unitree;
mod ur;

pub use ros::{ToBrain, ToRobot};

use robo_msgs::{Command, Connection, PoseStamped, RobotConfig, Sensors};
use std::sync::{Mutex, MutexGuard, PoisonError};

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
    /// A goal sent by another program, such as RViz.
    fn goal(&mut self) -> Option<PoseStamped> {
        None
    }
    /// What the user should know: why the robot does not move, for example.
    fn status(&self) -> Option<String> {
        None
    }
    fn can_land(&self) -> bool {
        false
    }
    /// Lands a drone where it is.
    fn land(&mut self) -> anyhow::Result<()> {
        anyhow::bail!("this robot cannot land by itself")
    }
}

/// Connects in the way that the robot file asks for.
pub fn connect(cfg: &RobotConfig, address: &Address) -> anyhow::Result<Box<dyn RobotLink>> {
    let unitree = |model| anyhow::Ok(Box::new(unitree::Unitree::connect(cfg, address, model)?));
    Ok(match cfg.connection {
        Connection::Ros2 => Box::new(ToRobot::connect(cfg, address)?),
        Connection::Unitree => unitree(unitree::Model::Go2)?,
        Connection::UnitreeG1 => unitree(unitree::Model::G1)?,
        Connection::UnitreeH1 => unitree(unitree::Model::H1)?,
        Connection::Mavlink => Box::new(mav::Px4::connect(address)?),
        Connection::Ur => Box::new(ur::Ur::connect(address)?),
        Connection::Json => Box::new(json::Json::connect(address)?),
    })
}

/// A thread that failed must not take the connection down with it.
fn lock<T>(shared: &Mutex<T>) -> MutexGuard<'_, T> {
    shared.lock().unwrap_or_else(PoisonError::into_inner)
}
