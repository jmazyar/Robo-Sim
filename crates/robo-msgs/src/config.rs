//! The robot description file (`robots/*.toml`). The brain and the simulator
//! read the same file, so they cannot disagree about the robot.

use anyhow::Context;
use serde::Deserialize;
use std::path::{Path, PathBuf};

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotConfig {
    pub name: String,
    #[serde(default)]
    pub topics: Topics,
    #[serde(rename = "type")]
    pub kind: RobotKind,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum RobotKind {
    /// Wheeled robots: AGV and AMR.
    Mobile(Mobile),
    Drone(Drone),
    Arm(Arm),
}

/// Topic names. Change them to match the real robot's.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Topics {
    pub odom: String,
    pub scan: String,
    pub joint_states: String,
    pub cmd_vel: String,
    /// Send velocities as TwistStamped instead of Twist. ros2_control expects
    /// this by default since ROS 2 Jazzy.
    pub cmd_vel_stamped: bool,
    pub joint_trajectory: String,
    pub goal: String,
}

impl Default for Topics {
    fn default() -> Self {
        Self {
            odom: "odom".into(),
            scan: "scan".into(),
            joint_states: "joint_states".into(),
            cmd_vel: "cmd_vel".into(),
            cmd_vel_stamped: false,
            joint_trajectory: "joint_trajectory_controller/joint_trajectory".into(),
            goal: "goal_pose".into(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Drive {
    /// Two driven wheels; turns by driving them at different speeds.
    Differential,
    /// Mecanum or swerve wheels; can also move sideways.
    Omni,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Mobile {
    pub drive: Drive,
    /// Length, width and height of the body, in metres.
    pub size: [f64; 3],
    pub mass: f64,
    pub wheel_radius: f64,
    /// Distance between the left and right wheels.
    pub track: f64,
    pub max_speed: f64,
    pub max_accel: f64,
    /// rad/s
    pub max_turn: f64,
    pub lidar: Lidar,
}

impl Mobile {
    /// Radius of the circle around the robot's footprint.
    pub fn radius(&self) -> f64 {
        self.size[0].hypot(self.size[1]) / 2.0
    }
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Drone {
    pub mass: f64,
    /// Distance from the centre to each of the four rotors.
    pub arm_length: f64,
    pub rotor_radius: f64,
    /// All rotors together, in newtons.
    pub max_thrust: f64,
    /// Time constant of the motors, in seconds.
    pub motor_lag: f64,
    pub max_speed: f64,
    pub max_climb: f64,
    pub max_accel: f64,
    /// Flight height for goals that do not give one.
    pub cruise_height: f64,
    pub lidar: Lidar,
}

impl Drone {
    pub fn radius(&self) -> f64 {
        self.arm_length + self.rotor_radius
    }
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Arm {
    /// Relative to the robot file.
    pub urdf: PathBuf,
    /// The URDF link that goals are for.
    pub tool_link: String,
    /// Joint angles at start-up, in the order of the URDF.
    pub home: Vec<f64>,
    /// Fraction of the URDF's joint speed limits to use.
    pub speed: f64,
}

/// A 2D laser scanner that looks all the way around.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Lidar {
    /// Where it sits on the robot. Mobile: from the floor below the centre.
    /// Drone: from the centre.
    pub position: [f64; 3],
    pub rays: usize,
    pub min_range: f64,
    pub range: f64,
    /// Standard deviation of the distance, in metres.
    #[serde(default)]
    pub noise: f64,
}

impl RobotConfig {
    pub fn load(path: impl AsRef<Path>) -> anyhow::Result<Self> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("cannot read robot file {}", path.display()))?;
        let mut cfg: Self =
            toml::from_str(&text).with_context(|| format!("in robot file {}", path.display()))?;
        if let RobotKind::Arm(arm) = &mut cfg.kind {
            arm.urdf = path.parent().unwrap_or(Path::new(".")).join(&arm.urdf);
        }
        cfg.validate()
            .with_context(|| format!("in robot file {}", path.display()))?;
        Ok(cfg)
    }

    fn validate(&self) -> anyhow::Result<()> {
        let positive = |what: &str, v: f64| {
            anyhow::ensure!(v.is_finite() && v > 0.0, "{what} must be greater than 0");
            Ok(())
        };
        let lidar = |l: &Lidar| {
            anyhow::ensure!(l.rays >= 8, "lidar.rays must be at least 8");
            anyhow::ensure!(l.noise >= 0.0, "lidar.noise must not be negative");
            positive("lidar.range", l.range - l.min_range.max(0.0))
        };
        match &self.kind {
            RobotKind::Mobile(m) => {
                for s in m.size {
                    positive("size", s)?;
                }
                positive("mass", m.mass)?;
                positive("wheel_radius", m.wheel_radius)?;
                positive("track", m.track)?;
                positive("max_speed", m.max_speed)?;
                positive("max_accel", m.max_accel)?;
                positive("max_turn", m.max_turn)?;
                lidar(&m.lidar)
            }
            RobotKind::Drone(d) => {
                positive("mass", d.mass)?;
                positive("arm_length", d.arm_length)?;
                positive("rotor_radius", d.rotor_radius)?;
                positive("motor_lag", d.motor_lag)?;
                positive("max_speed", d.max_speed)?;
                positive("max_climb", d.max_climb)?;
                positive("max_accel", d.max_accel)?;
                anyhow::ensure!(
                    d.max_thrust > 1.3 * d.mass * 9.81,
                    "max_thrust must be at least 1.3 times the weight, or it cannot fly safely"
                );
                lidar(&d.lidar)
            }
            RobotKind::Arm(a) => {
                anyhow::ensure!(a.speed > 0.0 && a.speed <= 1.0, "speed must be in (0, 1]");
                Ok(())
            }
        }
    }

    /// Lowers every speed limit, for careful first runs on real hardware.
    pub fn slow_down(&mut self, factor: f64) {
        let f = factor.clamp(0.01, 1.0);
        match &mut self.kind {
            RobotKind::Mobile(m) => {
                m.max_speed *= f;
                m.max_turn *= f;
            }
            RobotKind::Drone(d) => {
                d.max_speed *= f;
                d.max_climb *= f;
            }
            RobotKind::Arm(a) => a.speed *= f,
        }
    }
}
