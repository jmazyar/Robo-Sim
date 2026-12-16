//! Decides what the robot does. This crate knows nothing about the simulator:
//! it gets sensor messages and returns commands, so the same code runs against
//! the simulation and on the real robot.

mod arm;
mod grid;
pub mod kinematics;
mod navigator;

pub use grid::GridMap;

use robo_msgs::{Command, Pose, RobotConfig, RobotKind, Sensors};

/// Without fresh sensor data for this long, the robot is told to stop.
pub const SENSOR_TIMEOUT: f64 = 0.5;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Idle,
    Moving,
    Reached,
    /// There is no safe way to the goal at the moment.
    Blocked,
    /// No fresh sensor data.
    NoSensors,
}

pub trait Brain: Send + Sync {
    /// `now` is the brain's own clock; it is never compared to message stamps.
    fn sense(&mut self, sensors: &Sensors, now: f64);
    /// For wheeled robots and drones a point on the map, for arms a tool pose.
    fn set_goal(&mut self, goal: Pose);
    fn cancel(&mut self);
    /// Call this about 20 times per second and send the result to the robot.
    fn think(&mut self, now: f64) -> Option<Command>;
    fn state(&self) -> State;
    /// The planned path, for display.
    fn path(&self) -> Vec<[f64; 3]>;
    fn map(&self) -> Option<&GridMap> {
        None
    }
}

pub fn make_brain(cfg: &RobotConfig) -> anyhow::Result<Box<dyn Brain>> {
    Ok(match &cfg.kind {
        RobotKind::Mobile(m) => Box::new(navigator::Navigator::for_mobile(m)),
        RobotKind::Drone(d) => Box::new(navigator::Navigator::for_drone(d)),
        RobotKind::Arm(a) => Box::new(arm::ArmBrain::new(a)?),
    })
}
