//! The robot description file (`robots/*.toml`). The brain and the simulator
//! read the same file, so they cannot disagree about the robot.

use crate::{Changer, Tool};
use anyhow::Context;
use serde::Deserialize;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

mod devices;

pub use devices::*;

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotConfig {
    pub name: String,
    #[serde(default)]
    pub maker: String,
    /// What a user should know before choosing this robot.
    #[serde(default)]
    pub notes: String,
    #[serde(default)]
    pub support: Support,
    /// Where the 3D model comes from, for robots of the library.
    pub source: Option<Source>,
    #[serde(default)]
    pub connection: Connection,
    #[serde(default)]
    pub topics: Topics,
    #[serde(default)]
    pub roles: Roles,
    /// How the brain maps, finds itself, plans and drives: `[navigation]`.
    #[serde(default)]
    pub navigation: Navigation,
    /// How the real robot's motors answer, so that the simulation answers
    /// the same: `[motors]`, which the Runs window can measure.
    #[serde(default)]
    pub motors: Motors,
    #[serde(rename = "type")]
    pub kind: RobotKind,
}

/// How a robot's motors answer what it is told to drive, as measured on the
/// real robot. What is not given is what the simulation always did.
#[derive(Clone, Copy, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Motors {
    /// Seconds from a command until the motors carry it out.
    pub response_delay: f64,
    /// How fast a robot that drives, walks or flies speeds up, in m/s per
    /// second. 0 for the usual of its kind: 3 for the wheels of a robot on
    /// two driven wheels, else as fast as its grip, or a drone's rotors,
    /// allow. On two driven wheels each wheel speeds up so, which also slows
    /// how fast it starts to turn; other robots turn as they always did.
    /// Arms do not use it.
    pub speed_up: f64,
    /// How far it goes for each metre it is told: 1.1 goes 10 % farther.
    pub speed_scale: f64,
    /// The same for turning.
    pub turn_scale: f64,
}

impl Default for Motors {
    fn default() -> Self {
        Self {
            response_delay: 0.0,
            speed_up: 0.0,
            speed_scale: 1.0,
            turn_scale: 1.0,
        }
    }
}

/// How far a robot has been tested.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Support {
    /// Only in this simulator.
    #[default]
    Simulated,
    /// The connection works with the maker's own simulator.
    Protocol,
    /// Someone has run it on the real machine.
    Hardware,
}

/// A file in a public GitHub repository, pinned to one commit.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Source {
    /// Such as `unitreerobotics/unitree_ros`
    pub repository: String,
    pub commit: String,
    /// The URDF, xacro or MJCF file.
    pub file: String,
    /// Everything that `file` needs, and the license. `robo-check pin` writes
    /// this list.
    #[serde(default)]
    pub files: Vec<String>,
    pub license: String,
    /// For models that do not give joint speeds, in rad/s or m/s.
    #[serde(default)]
    pub joint_speed: Option<f64>,
}

/// How the app talks to the real robot.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Connection {
    /// ROS 2 messages through the Zenoh bridge.
    #[default]
    Ros2,
    /// MAVLink, for drones with PX4.
    Mavlink,
    /// Universal Robots controllers.
    Ur,
    /// Unitree's walking commands, for Go2 and B2.
    Unitree,
    /// The same for the humanoid G1, which numbers them differently.
    #[serde(rename = "unitree_g1")]
    UnitreeG1,
    /// The same for the humanoid H1.
    #[serde(rename = "unitree_h1")]
    UnitreeH1,
    /// JSON lines over TCP, for a small adapter program in any language.
    Json,
}

impl Connection {
    /// An example address for this kind of connection.
    pub fn example(self) -> &'static str {
        match self {
            Connection::Ros2
            | Connection::Unitree
            | Connection::UnitreeG1
            | Connection::UnitreeH1 => "tcp/192.168.1.20:7447",
            Connection::Mavlink => "udpin:0.0.0.0:14540",
            Connection::Ur => "192.168.1.20",
            Connection::Json => "192.168.1.20:9000",
        }
    }

    /// Whether the maker's own commands can make the robot sit down and
    /// stand up through this connection.
    pub fn sits(self) -> bool {
        matches!(self, Connection::Unitree)
    }

    /// The port of `example`, where the robot's side usually waits. None
    /// for Universal Robots, whose ports are fixed.
    pub fn port(self) -> Option<u16> {
        match self {
            Connection::Ros2
            | Connection::Unitree
            | Connection::UnitreeG1
            | Connection::UnitreeH1 => Some(7447),
            Connection::Mavlink => Some(14540),
            Connection::Ur => None,
            Connection::Json => Some(9000),
        }
    }
}

#[derive(Clone, Debug, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum RobotKind {
    /// Wheeled robots: AGV and AMR.
    Mobile(Mobile),
    Drone(Drone),
    Arm(Arm),
    /// Robot dogs and humanoids, steered like a wheeled robot. Their own
    /// controller does the walking.
    Legged(Legged),
}

/// Topic names. Change them to match the real robot's.
///
/// `scan`, `camera`, `thermal` and `cloud` are those of the first sensor of
/// their kind. Each other one of the kind is on the same name in its own
/// namespace, as ROS names the topics of a driver started there: the camera
/// called "rear" on "rear/camera/image_raw" if `camera` is
/// "camera/image_raw". A sensor whose `topic` is given is on that instead.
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
    /// Where the robot's own navigation says it is on its map, such as
    /// "amcl_pose" (geometry_msgs/PoseWithCovarianceStamped). Empty: not used.
    pub pose: String,
    /// The robot's own map, such as "map" from slam_toolbox or Nav2
    /// (nav_msgs/OccupancyGrid). Used together with `pose`. Empty: not used.
    pub map: String,
    /// A camera, to watch in the app: sensor_msgs/Image, or CompressedImage
    /// if the name ends in "compressed". Empty: not used.
    pub camera: String,
    /// A depth camera's picture (sensor_msgs/Image, such as 16UC1 in
    /// millimetres), to watch in the app. Empty: not used.
    pub depth: String,
    /// The points of a 3D lidar or a depth camera (sensor_msgs/PointCloud2),
    /// to watch in the app. Empty: not used.
    pub cloud: String,
    /// For the gripper's joints, as for the arm's.
    pub gripper: String,
    /// Nav2's costmaps, to watch in the app (nav_msgs/OccupancyGrid), such as
    /// "global_costmap/costmap" and "local_costmap/costmap". Empty: not used.
    pub costmap: String,
    pub local_costmap: String,
    /// The path that the robot's own navigation plans (nav_msgs/Path), such
    /// as Nav2's "plan", to watch in the app. Empty: not used.
    pub plan: String,
    /// Nav2's action that takes goals, for `driving = "nav2"`.
    pub navigate: String,
    /// MoveIt's action that takes goals, for `motion = "moveit"`.
    pub move_group: String,
    /// Where the services of the robot's SLAM are, such as "slam_toolbox".
    /// Empty: where the package chosen as `slam` keeps them.
    pub slam_services: String,
    /// The IMU's readings (sensor_msgs/Imu), for robots with `imu`.
    pub imu: String,
    /// A thermal camera (sensor_msgs/Image, or CompressedImage if the name
    /// ends in "compressed"), to watch in the app. Empty: not used.
    pub thermal: String,
    /// The robot's microphone (audio_common_msgs/AudioData), as audio_capture
    /// sends it with `format:=wave`: 16-bit sound. Its settings come on
    /// "audio_info" next to it. Empty: the robot has no microphone.
    pub audio: String,
    /// The robot's speaker (sound_play_msgs/SoundRequest), such as
    /// "robotsound" of sound_play, which speaks the text sent to it. Empty:
    /// the robot has no speaker.
    pub speech: String,
    /// One for each of the robot's `ranges`, in their order
    /// (sensor_msgs/Range). Empty: not used.
    pub ranges: Vec<String>,
    /// Satellite positioning (sensor_msgs/NavSatFix), for robots with `gps`.
    pub gps: String,
    /// The compass, for robots with `compass`: a magnetometer's
    /// sensor_msgs/MagneticField, or a std_msgs/Float64 heading in degrees
    /// from north, clockwise, when the name ends in "heading".
    pub compass: String,
    /// The barometer (sensor_msgs/FluidPressure), for robots with
    /// `barometer`.
    pub barometer: String,
}

impl Topics {
    /// Changes one topic in the text of a robot file, and nothing else in it.
    /// `value` is TOML: names need quotes.
    pub fn change(text: &str, key: &str, value: &str) -> anyhow::Result<String> {
        RobotConfig::change(text, "topics", key, value)
    }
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
            pose: String::new(),
            map: String::new(),
            camera: String::new(),
            depth: String::new(),
            cloud: String::new(),
            gripper: "gripper_controller/joint_trajectory".into(),
            costmap: String::new(),
            local_costmap: String::new(),
            plan: String::new(),
            navigate: "navigate_to_pose".into(),
            move_group: "move_action".into(),
            slam_services: String::new(),
            imu: "imu".into(),
            thermal: String::new(),
            audio: String::new(),
            speech: String::new(),
            ranges: Vec::new(),
            gps: "gps/fix".into(),
            compass: "imu/mag".into(),
            barometer: "pressure".into(),
        }
    }
}

/// Who does what on a real robot: this app, or the robot's own software.
/// Those not given follow from the topics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Roles {
    pub driving: Driving,
    pub position: Option<Position>,
    pub map: Option<Mapping>,
    pub motion: Motion,
    pub slam: Slam,
}

/// Who drives the robot to its goals.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Driving {
    /// This app plans the way and sends velocities.
    #[default]
    App,
    /// The robot's own Nav2 gets the goals, through its `navigate_to_pose`
    /// action, and drives.
    Nav2,
}

/// Who finds out where the robot is.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Position {
    /// This app, from odometry corrected with the laser scanner.
    #[default]
    App,
    /// The robot's own localization, such as AMCL, on the `pose` topic.
    Robot,
    /// Where the robot's tf says its body is in the `map` frame, as AMCL and
    /// every SLAM package tell it.
    Tf,
    /// Odometry alone, for robots whose odometry is good, or that see little.
    Odometry,
}

/// Who draws the map.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Mapping {
    /// This app, from the laser scanner.
    #[default]
    App,
    /// The robot's own, such as slam_toolbox's or Nav2's map server, on the
    /// `map` topic. Needs the robot's own position.
    Robot,
}

/// Which SLAM package draws the robot's own map, for what the app can tell
/// it, such as to save the map.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Slam {
    /// Another, or not known: its map is saved with Nav2's map_saver.
    #[default]
    Other,
    #[serde(rename = "slam_toolbox")]
    SlamToolbox,
    Cartographer,
    Rtabmap,
}

impl Slam {
    pub fn name(self) -> &'static str {
        match self {
            Slam::Other => "other",
            Slam::SlamToolbox => "slam_toolbox",
            Slam::Cartographer => "cartographer",
            Slam::Rtabmap => "rtabmap",
        }
    }
}

/// Who plans an arm's motion.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Motion {
    /// This app plans around what it knows and sends joint trajectories.
    #[default]
    App,
    /// The robot's own MoveIt plans and moves the arm, through its
    /// `move_action`. This app works out the joint values of each goal.
    MoveIt,
}

/// How the brain maps, finds itself, plans and drives: `[navigation]` in a
/// robot file, such as `planner = "theta-star"`. What is not given is what
/// the brain always did.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Navigation {
    pub mapping: MapMethod,
    pub localization: Localization,
    pub planner: Planner,
    pub driving: DriveMethod,
    pub arm_planner: ArmPlanner,
}

impl Navigation {
    /// Refuses what only the simulation can do: the scene's true map, and
    /// the robot's true position.
    pub fn check_real(&self) -> anyhow::Result<()> {
        anyhow::ensure!(
            self.mapping != MapMethod::Known,
            "navigation.mapping is \"known\", the scene's true map, which only the simulation \
             has. For a real robot, choose \"build\" or \"saved\"."
        );
        anyhow::ensure!(
            self.localization != Localization::Perfect,
            "navigation.localization is \"perfect\", the true position, which only the \
             simulation knows. For a real robot, choose \"scan-matching\" or \"particles\"."
        );
        Ok(())
    }
}

/// Where the robot's map comes from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum MapMethod {
    /// It draws its own map with the laser scanner while it drives.
    #[default]
    Build,
    /// A map it was given, such as one saved before. It never changes it,
    /// and only finds itself on it.
    Saved,
    /// The scene's true map. Only in the simulation.
    Known,
    /// No map: only what it sees now.
    #[serde(rename = "none")]
    NoMap,
}

impl MapMethod {
    pub const ALL: [Self; 4] = [Self::Build, Self::Saved, Self::Known, Self::NoMap];

    /// As it is written in a robot file.
    pub fn name(self) -> &'static str {
        match self {
            Self::Build => "build",
            Self::Saved => "saved",
            Self::Known => "known",
            Self::NoMap => "none",
        }
    }

    /// What it does, for people.
    pub fn about(self) -> &'static str {
        match self {
            Self::Build => "Draws its own map with the laser scanner while it drives.",
            Self::Saved => "Uses a map it was given and never changes it.",
            Self::Known => "Knows the scene's true map. Only in the simulation.",
            Self::NoMap => "Keeps no map: only what it sees now.",
        }
    }

    /// Whether it works only in the simulation.
    pub fn simulation_only(self) -> bool {
        self == Self::Known
    }
}

/// How the robot finds out where it is on its map.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Localization {
    /// Odometry, corrected by laying every scan over the map.
    #[default]
    ScanMatching,
    /// Odometry alone, which drifts more and more.
    Odometry,
    /// Many guesses at once, as AMCL does: a particle filter.
    Particles,
    /// The true position. Only in the simulation.
    Perfect,
}

impl Localization {
    pub const ALL: [Self; 4] = [
        Self::ScanMatching,
        Self::Odometry,
        Self::Particles,
        Self::Perfect,
    ];

    /// As it is written in a robot file.
    pub fn name(self) -> &'static str {
        match self {
            Self::ScanMatching => "scan-matching",
            Self::Odometry => "odometry",
            Self::Particles => "particles",
            Self::Perfect => "perfect",
        }
    }

    /// What it does, for people.
    pub fn about(self) -> &'static str {
        match self {
            Self::ScanMatching => "Corrects odometry by laying every scan over the map.",
            Self::Odometry => "Trusts odometry alone, which drifts more and more.",
            Self::Particles => "Keeps many guesses and drops those the scans contradict, as AMCL.",
            Self::Perfect => "Knows its true position. Only in the simulation.",
        }
    }

    /// Whether it works only in the simulation.
    pub fn simulation_only(self) -> bool {
        self == Self::Perfect
    }
}

/// How the way to a goal is found on the map.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Planner {
    /// The shortest way from cell to cell, searching towards the goal first.
    #[default]
    AStar,
    /// The same way as A*, searching evenly in every direction.
    Dijkstra,
    /// Like A*, but in straight lines wherever nothing is in between.
    ThetaStar,
    /// Random points in free space, joined into a tree that keeps improving.
    RrtStar,
}

impl Planner {
    pub const ALL: [Self; 4] = [Self::AStar, Self::Dijkstra, Self::ThetaStar, Self::RrtStar];

    /// As it is written in a robot file.
    pub fn name(self) -> &'static str {
        match self {
            Self::AStar => "a-star",
            Self::Dijkstra => "dijkstra",
            Self::ThetaStar => "theta-star",
            Self::RrtStar => "rrt-star",
        }
    }

    /// What it does, for people.
    pub fn about(self) -> &'static str {
        match self {
            Self::AStar => "The shortest way from cell to cell, searching towards the goal.",
            Self::Dijkstra => "The same way as A*, but searches evenly in every direction.",
            Self::ThetaStar => "Like A*, in straight lines where nothing is in between.",
            Self::RrtStar => "Grows a tree of random points in free space, and improves it.",
        }
    }
}

/// How the robot follows its path.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum DriveMethod {
    /// Aims at a point a little ahead on the path, and brakes for what it sees.
    #[default]
    Follow,
    /// The dynamic window approach: tries the speeds it can reach in a moment
    /// and picks the best.
    Dwa,
}

impl DriveMethod {
    pub const ALL: [Self; 2] = [Self::Follow, Self::Dwa];

    /// As it is written in a robot file.
    pub fn name(self) -> &'static str {
        match self {
            Self::Follow => "follow",
            Self::Dwa => "dwa",
        }
    }

    /// What it does, for people.
    pub fn about(self) -> &'static str {
        match self {
            Self::Follow => "Aims at a point a little ahead on the path.",
            Self::Dwa => "Tries the speeds it can reach now, and picks the best way ahead.",
        }
    }
}

/// How an arm finds a way for its joints.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum ArmPlanner {
    /// Two random trees, from the start and from the goal, grow until they
    /// meet.
    #[default]
    RrtConnect,
    /// Every joint straight to its goal at once, if nothing is in the way.
    Straight,
    /// One random tree that keeps improving its ways.
    RrtStar,
}

impl ArmPlanner {
    pub const ALL: [Self; 3] = [Self::RrtConnect, Self::Straight, Self::RrtStar];

    /// As it is written in a robot file.
    pub fn name(self) -> &'static str {
        match self {
            Self::RrtConnect => "rrt-connect",
            Self::Straight => "straight",
            Self::RrtStar => "rrt-star",
        }
    }

    /// What it does, for people.
    pub fn about(self) -> &'static str {
        match self {
            Self::RrtConnect => "Random trees grow from the start and the goal until they meet.",
            Self::Straight => "Moves every joint straight to its goal, if nothing is in the way.",
            Self::RrtStar => "One random tree that keeps improving its ways.",
        }
    }
}

impl Driving {
    pub fn name(self) -> &'static str {
        match self {
            Driving::App => "app",
            Driving::Nav2 => "nav2",
        }
    }
}

impl Position {
    pub fn name(self) -> &'static str {
        match self {
            Position::App => "app",
            Position::Robot => "robot",
            Position::Odometry => "odometry",
            Position::Tf => "tf",
        }
    }
}

impl Mapping {
    pub fn name(self) -> &'static str {
        match self {
            Mapping::App => "app",
            Mapping::Robot => "robot",
        }
    }
}

impl Motion {
    pub fn name(self) -> &'static str {
        match self {
            Motion::App => "app",
            Motion::MoveIt => "moveit",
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
    /// Steers its front wheels as a car does: it cannot turn on the spot, and
    /// turns no tighter than `wheelbase` and `max_steer` allow.
    Car,
    /// Tracks on both sides, which slip sideways when it turns: see
    /// `track_slip`.
    Tracks,
    /// A boat with two thrusters, left and right, on the scene's water.
    Boat,
}

impl Drive {
    /// Every kind, in the order that the app offers them.
    pub const ALL: [Drive; 5] = [
        Drive::Differential,
        Drive::Omni,
        Drive::Car,
        Drive::Tracks,
        Drive::Boat,
    ];

    /// As robot files write it.
    pub fn name(self) -> &'static str {
        match self {
            Drive::Differential => "differential",
            Drive::Omni => "omni",
            Drive::Car => "car",
            Drive::Tracks => "tracks",
            Drive::Boat => "boat",
        }
    }

    /// Whether it turns by driving its two sides at different speeds, as two
    /// driven wheels, tracks and two thrusters do.
    pub fn two_sides(self) -> bool {
        matches!(self, Drive::Differential | Drive::Tracks | Drive::Boat)
    }
}

fn default_max_steer() -> f64 {
    30.0
}

fn default_track_slip() -> f64 {
    0.2
}

/// The steepest ground that robots drive or walk on unless their file says
/// `max_slope`, in degrees.
pub const DEFAULT_MAX_SLOPE: f64 = 20.0;

fn default_max_slope() -> f64 {
    DEFAULT_MAX_SLOPE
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
    /// For `drive = "car"`: from the front wheels to the back ones, in
    /// metres. 0: seven tenths of its length.
    #[serde(default)]
    pub wheelbase: f64,
    /// For `drive = "car"`: how far its front wheels steer, in degrees.
    #[serde(default = "default_max_steer")]
    pub max_steer: f64,
    /// For `drive = "tracks"`: how much of a turn its tracks lose by slipping
    /// sideways, from 0 to below 1.
    #[serde(default = "default_track_slip")]
    pub track_slip: f64,
    /// The steepest ground that it drives on, in degrees: steeper ground is
    /// kept out of. Its 2D laser scanners do not take gentler hillsides for
    /// walls.
    #[serde(default = "default_max_slope")]
    pub max_slope: f64,
    /// How far it keeps from what the lidar on its body sees ahead and
    /// behind, in metres: it slows down from twice this and goes no closer.
    /// 0, the default: it does not.
    #[serde(default)]
    pub keep_clear: f64,
    /// Laser scanners. Without one, only obstacles from the scene file are
    /// avoided. Each sensor kind takes one table, or a list of them with a
    /// `name` each, such as `[[type.mobile.lidar]]`.
    #[serde(rename = "lidar", default, deserialize_with = "one_or_many")]
    pub lidars: Vec<Lidar>,
    /// Cameras, which also measure depth unless `depth = false`. Without one,
    /// the app shows what a camera at the front would see.
    #[serde(rename = "camera", default, deserialize_with = "one_or_many")]
    pub cameras: Vec<Camera>,
    /// Lidars that measure in 3D. Without one, the app shows what one on top
    /// would see.
    #[serde(rename = "lidar_3d", default, deserialize_with = "one_or_many")]
    pub lidars_3d: Vec<Lidar3d>,
    /// Infrared, ultrasonic and time-of-flight sensors, which each measure
    /// one distance in a narrow cone.
    #[serde(default)]
    pub ranges: Vec<RangeSensor>,
    /// Thermal cameras: people are warm, the rest is as warm as the room.
    #[serde(rename = "thermal", default, deserialize_with = "one_or_many")]
    pub thermals: Vec<Camera>,
    /// Turn rates and accelerations, from an IMU whose axes are the robot's.
    /// The brain then takes the robot's turns from its gyro, not its wheels.
    #[serde(default)]
    pub imu: Option<Inertial>,
    /// Whether it has a bumper. It then finds obstacles by touching them.
    #[serde(default)]
    pub bumper: bool,
    #[serde(default)]
    pub skin: Skin,
    /// An arm that it carries, `[type.mobile.arm]`: the same table as an arm
    /// robot's, with `mount` and `mount_yaw` to say where on the robot it
    /// sits.
    #[serde(default)]
    pub arm: Option<Arm>,
    /// More arms that it carries, `[[...more_arms]]`, each with a `name`.
    #[serde(default)]
    pub more_arms: Vec<Arm>,
    /// Lights and LEDs: one table, or several with a `name` each.
    #[serde(rename = "light", default, deserialize_with = "one_or_many")]
    pub lights: Vec<Light>,
    /// Heads that pan and tilt what sits on them: `[[...pan_tilt]]`.
    #[serde(rename = "pan_tilt", default, deserialize_with = "one_or_many")]
    pub pan_tilts: Vec<PanTilt>,
    /// Satellite positioning, `[...gps]`.
    #[serde(default)]
    pub gps: Option<Gps>,
    /// A compass, `[...compass]`.
    #[serde(default)]
    pub compass: Option<Compass>,
    /// A barometer, `[...barometer]`.
    #[serde(default)]
    pub barometer: Option<Barometer>,
    /// Touch sensors, `[[...touch]]`.
    #[serde(rename = "touch", default)]
    pub touches: Vec<Touch>,
    /// Radars, `[[...radar]]`: what moves and stands around, through rain,
    /// fog and smoke.
    #[serde(rename = "radar", default)]
    pub radars: Vec<Radar>,
    /// Gas sensors, `[[...gas_sensor]]`: how much of a gas is in the air.
    #[serde(rename = "gas_sensor", default)]
    pub gas_sensors: Vec<GasSensor>,
    /// Microphones, `[[...microphone]]`: how loud it is, and from where.
    #[serde(rename = "microphone", default)]
    pub microphones: Vec<Microphone>,
    /// Wheel encoders, `[...encoders]`: how far each side's wheels turned.
    #[serde(default)]
    pub encoders: Option<Encoders>,
    /// A battery, `[...battery]`, which runs down and charges on a dock.
    #[serde(default)]
    pub battery: Option<Battery>,
    /// Event cameras, `[[...event_camera]]`: which pixels got brighter or
    /// darker.
    #[serde(rename = "event_camera", default)]
    pub event_cameras: Vec<EventCamera>,
}

impl Mobile {
    /// Radius of the circle around the robot's footprint.
    pub fn radius(&self) -> f64 {
        self.size[0].hypot(self.size[1]) / 2.0
    }

    /// For a car: from its front wheels to its back ones, in metres.
    pub fn wheelbase(&self) -> f64 {
        match self.wheelbase > 0.0 {
            true => self.wheelbase,
            false => 0.7 * self.size[0],
        }
    }

    /// The tightest turn that it can make, as the radius of the circle that
    /// its middle drives on, in metres: 0 for robots that turn on the spot.
    pub fn min_turn_radius(&self) -> f64 {
        match self.drive {
            Drive::Car => self.wheelbase() / self.max_steer.to_radians().tan(),
            _ => 0.0,
        }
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
    /// As for wheeled robots.
    #[serde(rename = "lidar", default, deserialize_with = "one_or_many")]
    pub lidars: Vec<Lidar>,
    #[serde(rename = "camera", default, deserialize_with = "one_or_many")]
    pub cameras: Vec<Camera>,
    #[serde(rename = "lidar_3d", default, deserialize_with = "one_or_many")]
    pub lidars_3d: Vec<Lidar3d>,
    /// Infrared, ultrasonic and time-of-flight sensors, which each measure
    /// one distance in a narrow cone.
    #[serde(default)]
    pub ranges: Vec<RangeSensor>,
    #[serde(rename = "thermal", default, deserialize_with = "one_or_many")]
    pub thermals: Vec<Camera>,
    /// Turn rates and accelerations, from an IMU whose axes are the robot's.
    /// The brain then takes the robot's turns from its gyro, not its wheels.
    #[serde(default)]
    pub imu: Option<Inertial>,
    #[serde(default)]
    pub skin: Skin,
    /// Lights and LEDs: one table, or several with a `name` each.
    #[serde(rename = "light", default, deserialize_with = "one_or_many")]
    pub lights: Vec<Light>,
    /// Heads that pan and tilt what sits on them: `[[...pan_tilt]]`.
    #[serde(rename = "pan_tilt", default, deserialize_with = "one_or_many")]
    pub pan_tilts: Vec<PanTilt>,
    /// Satellite positioning, `[...gps]`.
    #[serde(default)]
    pub gps: Option<Gps>,
    /// A compass, `[...compass]`.
    #[serde(default)]
    pub compass: Option<Compass>,
    /// A barometer, `[...barometer]`.
    #[serde(default)]
    pub barometer: Option<Barometer>,
    /// Touch sensors, `[[...touch]]`.
    #[serde(rename = "touch", default)]
    pub touches: Vec<Touch>,
    /// Radars, `[[...radar]]`: what moves and stands around, through rain,
    /// fog and smoke.
    #[serde(rename = "radar", default)]
    pub radars: Vec<Radar>,
    /// Gas sensors, `[[...gas_sensor]]`: how much of a gas is in the air.
    #[serde(rename = "gas_sensor", default)]
    pub gas_sensors: Vec<GasSensor>,
    /// Microphones, `[[...microphone]]`: how loud it is, and from where.
    #[serde(rename = "microphone", default)]
    pub microphones: Vec<Microphone>,
    /// A battery, `[...battery]`, which runs down and charges on a dock.
    #[serde(default)]
    pub battery: Option<Battery>,
    /// Event cameras, `[[...event_camera]]`: which pixels got brighter or
    /// darker.
    #[serde(rename = "event_camera", default)]
    pub event_cameras: Vec<EventCamera>,
}

impl Drone {
    pub fn radius(&self) -> f64 {
        self.arm_length + self.rotor_radius
    }
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Legged {
    /// Length, width and height of the space it takes up when standing.
    pub size: [f64; 3],
    pub mass: f64,
    pub max_speed: f64,
    pub max_accel: f64,
    pub max_turn: f64,
    /// How fast it can walk sideways when told to, in m/s, such as with the
    /// keys or by a program. 0: not at all.
    #[serde(default)]
    pub max_sideways: f64,
    /// Whether the brain lets it walk sideways on its way. Without, it walks
    /// ahead and back and turns, as most legged robots do best in their usual
    /// mode.
    #[serde(default)]
    pub plan_sideways: bool,
    /// How far its body goes down when it sits, in metres. None: 40% of its
    /// height, as in the simulation. A real robot that does not report the
    /// height of its body uses it to aim an arm that it carries while it
    /// sits.
    #[serde(default)]
    pub sit_drop: Option<f64>,
    /// The steepest ground that it walks on, in degrees, as for wheeled
    /// robots.
    #[serde(default = "default_max_slope")]
    pub max_slope: f64,
    /// How far it keeps from what the lidar on its body sees ahead and
    /// behind, in metres: it slows down from twice this and goes no closer.
    /// 0, the default: it does not.
    #[serde(default)]
    pub keep_clear: f64,
    /// As for wheeled robots.
    #[serde(rename = "lidar", default, deserialize_with = "one_or_many")]
    pub lidars: Vec<Lidar>,
    #[serde(rename = "camera", default, deserialize_with = "one_or_many")]
    pub cameras: Vec<Camera>,
    #[serde(rename = "lidar_3d", default, deserialize_with = "one_or_many")]
    pub lidars_3d: Vec<Lidar3d>,
    /// Infrared, ultrasonic and time-of-flight sensors, which each measure
    /// one distance in a narrow cone.
    #[serde(default)]
    pub ranges: Vec<RangeSensor>,
    #[serde(rename = "thermal", default, deserialize_with = "one_or_many")]
    pub thermals: Vec<Camera>,
    /// Turn rates and accelerations, from an IMU whose axes are the robot's.
    /// The brain then takes the robot's turns from its gyro, not its wheels.
    #[serde(default)]
    pub imu: Option<Inertial>,
    #[serde(default)]
    pub skin: Skin,
    #[serde(default)]
    pub gait: Gait,
    /// An arm that it carries, `[type.legged.arm]`, as for wheeled robots.
    #[serde(default)]
    pub arm: Option<Arm>,
    /// More arms that it carries, `[[...more_arms]]`, each with a `name`.
    #[serde(default)]
    pub more_arms: Vec<Arm>,
    /// Lights and LEDs: one table, or several with a `name` each.
    #[serde(rename = "light", default, deserialize_with = "one_or_many")]
    pub lights: Vec<Light>,
    /// Heads that pan and tilt what sits on them: `[[...pan_tilt]]`.
    #[serde(rename = "pan_tilt", default, deserialize_with = "one_or_many")]
    pub pan_tilts: Vec<PanTilt>,
    /// Satellite positioning, `[...gps]`.
    #[serde(default)]
    pub gps: Option<Gps>,
    /// A compass, `[...compass]`.
    #[serde(default)]
    pub compass: Option<Compass>,
    /// A barometer, `[...barometer]`.
    #[serde(default)]
    pub barometer: Option<Barometer>,
    /// Touch sensors, `[[...touch]]`.
    #[serde(rename = "touch", default)]
    pub touches: Vec<Touch>,
    /// Radars, `[[...radar]]`: what moves and stands around, through rain,
    /// fog and smoke.
    #[serde(rename = "radar", default)]
    pub radars: Vec<Radar>,
    /// Gas sensors, `[[...gas_sensor]]`: how much of a gas is in the air.
    #[serde(rename = "gas_sensor", default)]
    pub gas_sensors: Vec<GasSensor>,
    /// Microphones, `[[...microphone]]`: how loud it is, and from where.
    #[serde(rename = "microphone", default)]
    pub microphones: Vec<Microphone>,
    /// A battery, `[...battery]`, which runs down and charges on a dock.
    #[serde(default)]
    pub battery: Option<Battery>,
    /// Event cameras, `[[...event_camera]]`: which pixels got brighter or
    /// darker.
    #[serde(rename = "event_camera", default)]
    pub event_cameras: Vec<EventCamera>,
}

/// How much of its height a walking robot loses when it sits, unless its
/// file says `sit_drop`. The simulation's own sitting uses the same share.
pub const SIT_SHARE: f64 = 0.4;

impl Legged {
    pub fn radius(&self) -> f64 {
        self.size[0].hypot(self.size[1]) / 2.0
    }

    /// How far its body goes down when it sits, in metres: `sit_drop`, or
    /// else `SIT_SHARE` of its height.
    pub fn sitting_drop(&self) -> f64 {
        self.sit_drop.unwrap_or(SIT_SHARE * self.size[2])
    }
}

/// The 3D model of a robot whose physics is a simple shape.
#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Skin {
    /// A URDF file, relative to the robot file.
    pub model: Option<PathBuf>,
    /// Where the model's origin is: above the floor for robots on the ground,
    /// from the centre for drones.
    pub origin: [f64; 3],
    /// Joint angles, by name. All others are 0.
    pub pose: BTreeMap<String, f64>,
    /// Body poses by their names, `[...skin.poses.wave]`: each the angles of
    /// some joints, by name, which a `Body` step turns them to. Joints that
    /// a pose leaves out keep their angles of `pose`.
    pub poses: BTreeMap<String, BTreeMap<String, f64>>,
}

/// How the legs swing in the 3D view. It has no effect on the motion.
#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Gait {
    /// Seconds per step cycle.
    pub period: f64,
    pub joints: Vec<GaitJoint>,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GaitJoint {
    pub name: String,
    /// Back and forth, in rad at full speed.
    #[serde(default)]
    pub swing: f64,
    /// Bend while the leg moves forward, in rad at full speed.
    #[serde(default)]
    pub lift: f64,
    /// 0 to 1: when in the cycle this leg moves.
    #[serde(default)]
    pub phase: f64,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Arm {
    /// Relative to the robot file.
    pub urdf: PathBuf,
    /// The URDF link that goals are for.
    pub tool_link: String,
    /// From that link to the point that goals are for, such as the tip of a
    /// gripper: x, y, z in metres in the link's frame.
    #[serde(default)]
    pub tool_offset: [f64; 3],
    /// Turns the tool's frame so that its z axis points out of the tool: roll,
    /// pitch and yaw in rad. Most makers' frames already do.
    #[serde(default)]
    pub tool_rotation: [f64; 3],
    /// Joint angles at start-up, in the order of the URDF.
    pub home: Vec<f64>,
    /// Joint angles with a name, which `Step::Pose` moves the arm to:
    /// `[type.arm.poses]` with `up = [0, -1.2, 1.0, 0, 1.0, 0]`, one angle
    /// per joint as for `home`. "home" itself is always there.
    #[serde(default)]
    pub poses: BTreeMap<String, Vec<f64>>,
    /// Fraction of the URDF's joint speed limits to use.
    pub speed: f64,
    /// Makes the first tool "gripper", instead of the bare flange.
    pub gripper: Option<Gripper>,
    /// More tools, `[[type.arm.tool]]`. Read all tools with `tools()`.
    #[serde(default, rename = "tool")]
    pub listed_tools: Vec<Tool>,
    /// The tool fitted at start-up, by name. None: the first.
    #[serde(default)]
    pub start_tool: Option<String>,
    /// How a real arm gets another tool. None: it cannot.
    #[serde(default)]
    pub changer: Option<Changer>,
    /// The arm's planning group in MoveIt, for `motion = "moveit"`.
    #[serde(default = "moveit_group")]
    pub moveit_group: String,
    /// Cameras that look at the work, which also measure depth unless
    /// `depth = false`: one table, or several with a `name` each. Without
    /// one, the app shows what a camera behind the arm would see.
    #[serde(rename = "camera", default, deserialize_with = "one_or_many")]
    pub cameras: Vec<Camera>,
    /// For an arm that a wheeled or walking robot carries: where its base
    /// sits on the robot, x ahead, y left and z up in metres, as for
    /// sensors. An arm robot's base is the robot, so it has none.
    #[serde(default)]
    pub mount: [f64; 3],
    /// And which way the carried arm's base is turned, in degrees: + turns
    /// it to the left.
    #[serde(default)]
    pub mount_yaw: f64,
    /// What programs and the app call it, such as "left". Needed for each of
    /// `more_arms`; the first arm without one is called "arm".
    #[serde(default)]
    pub name: String,
    /// Whether its wrist measures force and torque, as a force-torque sensor
    /// between the last link and the tool does.
    #[serde(default)]
    pub force_torque: bool,
    /// How a real arm's force-torque sensor talks: `force_torque_real =
    /// { topic = "ft/wrench", message = "geometry_msgs/Wrench" }`. Empty:
    /// geometry_msgs/WrenchStamped on "force_torque" for the first arm, or
    /// "<name>/force_torque" for one of `more_arms`.
    #[serde(default)]
    pub force_torque_real: Wire,
    /// Touch sensors on its links, `[[type.arm.touch]]`.
    #[serde(rename = "touch", default)]
    pub touches: Vec<Touch>,
    /// The most that it lifts, in kg: its tools take nothing heavier. None:
    /// as much as each tool takes.
    #[serde(default)]
    pub payload: Option<f64>,
    /// For an arm that a robot carries: it folds into its pose "stow" before
    /// the robot drives off.
    #[serde(default)]
    pub stow_to_drive: bool,
    /// For one of `more_arms` on a real robot over ROS 2: its own topics,
    /// `[type.mobile.more_arms.topics]`, when they are not under its name.
    /// Each one left out is "<name>/joint_states", "<name>/joint_trajectory"
    /// or "<name>/gripper". The first arm's are in `[topics]`.
    #[serde(default)]
    pub topics: Option<ArmTopics>,
}

/// The topics of one of the arms beside a robot's first: see `Arm::topics`.
#[derive(Clone, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct ArmTopics {
    /// Where its joints come, sensor_msgs/JointState.
    pub joint_states: Option<String>,
    /// Where its moves go, trajectory_msgs/JointTrajectory.
    pub joint_trajectory: Option<String>,
    /// Where its gripper's moves go, as a joint trajectory of its fingers.
    pub gripper: Option<String>,
}

/// The pose that every arm has besides "home": folded in, small, to drive
/// with. From the arm's `poses` if they have one called so, or else worked
/// out from its joints' limits.
pub const STOW_POSE: &str = "stow";

/// A gripper whose fingers are joints in the URDF.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Gripper {
    pub joints: Vec<String>,
    /// One position per joint.
    pub open: Vec<f64>,
    pub closed: Vec<f64>,
    /// How close the tool point must be to an object to take it, in metres.
    #[serde(default = "grasp_distance")]
    pub reach: f64,
}

fn moveit_group() -> String {
    "manipulator".into()
}

fn grasp_distance() -> f64 {
    0.03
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
    /// It turns, as most laser scanners do, and measures one ray after the
    /// other while the robot moves. Without it, all rays are measured at once.
    #[serde(default = "Lidar::spins")]
    pub spinning: bool,
    /// How wide it looks, in degrees, around straight ahead. 360: all the way
    /// around.
    #[serde(default = "Lidar::all_around")]
    pub fov: f64,
    /// To tell several apart, such as "front". One alone may go without: it
    /// is then called "lidar".
    #[serde(default)]
    pub name: String,
    /// Whether it sends anything. Not connected, the robot is as without it.
    #[serde(default = "connected")]
    pub connected: bool,
    /// Its topic on a real robot, instead of the one that [topics] gives it.
    #[serde(default)]
    pub topic: String,
    /// The link of the robot's arm that it sits on, such as "Link6", or
    /// "tool" for the tool point. Its position is then in that link's frame,
    /// and it moves with the arm. None: on the robot's body.
    #[serde(default)]
    pub on: Option<String>,
    /// For a scanner that is not in the robot's file: the kind of sensor it
    /// is made of, a depth camera or a 3D lidar, which has its name. Such a
    /// scanner is never written back into the file.
    #[serde(skip)]
    pub made_from: Option<SensorKind>,
}

/// The most rays a 2D laser scanner may have.
const MAX_RAYS: usize = 8192;

impl Lidar {
    fn spins() -> bool {
        true
    }

    fn all_around() -> f64 {
        360.0
    }

    /// The scanner that a depth camera makes of its middle row, as
    /// depthimage_to_laserscan does in ROS.
    pub fn from_camera(camera: &Camera) -> Self {
        Self {
            position: camera.position,
            rays: camera.size[0].max(8),
            min_range: 0.2,
            range: camera.range,
            noise: 0.01,
            spinning: false,
            fov: camera.fov,
            name: camera.name.clone(),
            connected: camera.connected,
            topic: String::new(),
            on: camera.on.clone(),
            made_from: Some(SensorKind::Camera),
        }
    }

    /// The scanner that a 3D lidar makes of what it measures around its own
    /// height, as pointcloud_to_laserscan does in ROS: as wide as it looks,
    /// with as many rays as it has on each line.
    pub fn from_lidar_3d(lidar: &Lidar3d) -> Self {
        Self {
            position: lidar.position,
            rays: lidar.rays.clamp(8, MAX_RAYS),
            min_range: lidar.min_range,
            range: lidar.range,
            noise: lidar.noise,
            spinning: true,
            fov: lidar.fov,
            name: lidar.name.clone(),
            connected: lidar.connected,
            topic: String::new(),
            on: lidar.on.clone(),
            made_from: Some(SensorKind::Lidar3d),
        }
    }

    /// Whether it is made of another sensor, and is not in the robot's file.
    pub fn is_made(&self) -> bool {
        self.made_from.is_some()
    }
}

/// A sensor that measures one distance, to the nearest thing in a narrow cone,
/// as sensor_msgs/Range tells it.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RangeSensor {
    pub kind: RangeKind,
    /// Where it sits on the robot, as for the lidar.
    pub position: [f64; 3],
    /// Which way it looks, in degrees: 0 ahead, 90 to the left, 180 back.
    #[serde(default)]
    pub yaw: f64,
    /// How far it looks down, in degrees.
    #[serde(default)]
    pub tilt: f64,
    /// How wide its cone is, in degrees, and the nearest and farthest it
    /// measures, in metres. Without them, those of a usual sensor of its kind.
    pub fov: Option<f64>,
    pub min_range: Option<f64>,
    pub range: Option<f64>,
    /// To tell them apart. Without: "range1", "range2" and so on, in the
    /// file's order. Each one's topic is in `ranges` of [topics].
    #[serde(default)]
    pub name: String,
    /// Whether it sends anything. Not connected, the robot is as without it.
    #[serde(default = "connected")]
    pub connected: bool,
    /// The link of the robot's arm that it sits on, as for the lidar.
    #[serde(default)]
    pub on: Option<String>,
}

impl RangeSensor {
    /// Its cone in degrees, and its nearest and farthest distance.
    pub fn reach(&self) -> (f64, f64, f64) {
        let (fov, near, far) = self.kind.usual();
        (
            self.fov.unwrap_or(fov),
            self.min_range.unwrap_or(near),
            self.range.unwrap_or(far),
        )
    }
}

/// How a range sensor measures.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RangeKind {
    /// Infrared light, as Sharp's sensors. It gets nothing back from dark
    /// things and sees through glass.
    Infrared,
    /// Sound, as sonar. Glass and dark things echo it too, so it finds them.
    Ultrasonic,
    /// An infrared laser that times its light, such as the VL53L1X. As
    /// infrared, but farther.
    TimeOfFlight,
}

impl RangeKind {
    pub const ALL: [RangeKind; 3] = [Self::Infrared, Self::Ultrasonic, Self::TimeOfFlight];

    /// Cone in degrees, nearest and farthest distance in metres: of the
    /// Sharp GP2Y0A21, the HC-SR04 and the VL53L1X.
    pub fn usual(self) -> (f64, f64, f64) {
        match self {
            Self::Infrared => (5.0, 0.1, 0.8),
            Self::Ultrasonic => (30.0, 0.02, 4.0),
            Self::TimeOfFlight => (27.0, 0.04, 4.0),
        }
    }

    /// Whether it works with light, which glass lets through.
    pub fn is_light(self) -> bool {
        self != Self::Ultrasonic
    }
}

/// An inertial measurement unit at the robot's centre.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Inertial {
    /// Standard deviation of the turn rate, in rad/s.
    pub noise: f64,
    /// How fast the turn rate's error wanders, in rad/s per √s. The heading's
    /// error grows with it.
    pub drift: f64,
    /// Standard deviation of the acceleration, in m/s².
    pub accel_noise: f64,
}

impl Default for Inertial {
    /// About a common MEMS IMU.
    fn default() -> Self {
        Self {
            noise: 0.002,
            drift: 0.0002,
            accel_noise: 0.02,
        }
    }
}

/// A camera on the robot. It sees colours and, as depth and stereo cameras
/// do, how far away everything is; with `depth = false`, as a webcam, only
/// colours.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Camera {
    /// Where it sits on the robot, as for the lidar. Arm: from its base.
    pub position: [f64; 3],
    /// How far it looks down, in degrees.
    #[serde(default)]
    pub tilt: f64,
    /// Which way it looks, in degrees: 0 ahead, 90 to the left, 180 back.
    #[serde(default)]
    pub yaw: f64,
    /// How wide it sees, in degrees.
    #[serde(default = "Camera::default_fov")]
    pub fov: f64,
    /// Pixels across and down.
    #[serde(default = "Camera::default_size")]
    pub size: [usize; 2],
    /// The farthest it measures, or for a colour camera sees, in metres.
    #[serde(default = "Camera::default_range")]
    pub range: f64,
    /// Whether it measures how far away everything is, as depth and stereo
    /// cameras do. A plain colour camera, such as a USB webcam, does not.
    #[serde(default = "Camera::default_depth")]
    pub depth: bool,
    /// Its depth also serves as a laser scanner, from its middle row, for a
    /// robot without one: as depthimage_to_laserscan makes one in ROS. The
    /// robot then avoids obstacles and draws maps with it.
    #[serde(default)]
    pub scan: bool,
    /// To tell several apart, such as "front". One alone may go without: it
    /// is then called "camera", or "thermal" for a thermal camera.
    #[serde(default)]
    pub name: String,
    /// Whether it sends anything. Not connected, the robot is as without it.
    #[serde(default = "connected")]
    pub connected: bool,
    /// The topic of its pictures on a real robot, instead of the one that
    /// [topics] gives it.
    #[serde(default)]
    pub topic: String,
    /// The link of the robot's arm that it sits on, such as "Link6", or
    /// "tool" for the tool point: a camera on the wrist. Its position, tilt
    /// and yaw are then in that link's frame, and it moves with the arm.
    /// None: on the robot's body.
    #[serde(default)]
    pub on: Option<String>,
    /// A fisheye lens: it sees up to 220° wide, bent as fisheye lenses bend
    /// it (equidistant), instead of the straight lines of a usual lens.
    #[serde(default)]
    pub fisheye: bool,
    /// Besides its colours, it gives a labelled picture, as segmentation
    /// cameras in other simulators do: each kind of thing in its own colour,
    /// and a number for each thing. Only in a simulation.
    #[serde(default)]
    pub labels: bool,
}

impl Camera {
    fn default_fov() -> f64 {
        70.0
    }

    fn default_size() -> [usize; 2] {
        [160, 120]
    }

    fn default_range() -> f64 {
        8.0
    }

    fn default_depth() -> bool {
        true
    }

    /// One at `position` that looks `tilt` degrees down, and is usual
    /// otherwise.
    pub fn at(position: [f64; 3], tilt: f64) -> Self {
        Self {
            position,
            tilt,
            yaw: 0.0,
            fov: Self::default_fov(),
            size: Self::default_size(),
            range: Self::default_range(),
            depth: true,
            scan: false,
            name: "camera".into(),
            connected: true,
            topic: String::new(),
            on: None,
            fisheye: false,
            labels: false,
        }
    }
}

/// A lidar that measures in 3D: laser lines above each other, each all the
/// way around, or as wide as its `fov`.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Lidar3d {
    /// Where it sits on the robot, as for the lidar.
    pub position: [f64; 3],
    /// Laser lines.
    #[serde(default = "Lidar3d::default_channels")]
    pub channels: usize,
    /// Measurements on each line.
    #[serde(default = "Lidar3d::default_rays")]
    pub rays: usize,
    /// How far down and up the lowest and highest lines look, in degrees.
    #[serde(default = "Lidar3d::default_spread")]
    pub spread: [f64; 2],
    /// How wide it looks, in degrees, around straight ahead: less than 360
    /// for one that looks only forward, such as a Livox Avia. 360: all the
    /// way around.
    #[serde(default = "Lidar3d::all_around")]
    pub fov: f64,
    /// The farthest it measures, in metres.
    #[serde(default = "Lidar3d::default_range")]
    pub range: f64,
    /// How far off a distance may be, in metres: the standard deviation.
    #[serde(default = "Lidar3d::default_noise")]
    pub noise: f64,
    /// The nearest it measures, in metres: nearer, its light comes back too
    /// soon.
    #[serde(default = "Lidar3d::default_min_range")]
    pub min_range: f64,
    /// To tell several apart, such as "top". One alone may go without: it is
    /// then called "lidar_3d".
    #[serde(default)]
    pub name: String,
    /// Whether it sends anything. Not connected, the robot is as without it.
    #[serde(default = "connected")]
    pub connected: bool,
    /// The topic of its points on a real robot, instead of the one that
    /// [topics] gives it.
    #[serde(default)]
    pub topic: String,
    /// What it measures around its own height also serves as the laser
    /// scanner, for a robot without one, as pointcloud_to_laserscan makes one
    /// in ROS. The robot then avoids obstacles and draws maps with it. Without
    /// a scanner or a depth camera that scans, the first connected 3D lidar
    /// serves anyway; this picks it, and puts it before such a camera.
    #[serde(default)]
    pub scan: bool,
    /// The link of the robot's arm that it sits on, as for the lidar.
    #[serde(default)]
    pub on: Option<String>,
}

impl Lidar3d {
    fn default_channels() -> usize {
        16
    }

    fn default_rays() -> usize {
        720
    }

    fn default_spread() -> [f64; 2] {
        [15.0, 15.0]
    }

    fn all_around() -> f64 {
        360.0
    }

    fn default_range() -> f64 {
        20.0
    }

    /// As a Velodyne VLP-16's ±3 cm.
    fn default_noise() -> f64 {
        0.015
    }

    fn default_min_range() -> f64 {
        0.3
    }

    /// One at `position`, and usual otherwise.
    pub fn at(position: [f64; 3]) -> Self {
        Self {
            position,
            channels: Self::default_channels(),
            rays: Self::default_rays(),
            spread: Self::default_spread(),
            fov: Self::all_around(),
            range: Self::default_range(),
            noise: Self::default_noise(),
            min_range: Self::default_min_range(),
            name: "lidar_3d".into(),
            connected: true,
            topic: String::new(),
            scan: false,
            on: None,
        }
    }
}

fn connected() -> bool {
    true
}

/// The scanner that a 3D lidar makes, unless its values could not make one:
/// then the robot is as without a scanner, rather than its file wrong.
fn made_scanner(lidar: &Lidar3d) -> Option<Lidar> {
    let made = Lidar::from_lidar_3d(lidar);
    let fits = made.noise >= 0.0
        && made.min_range.is_finite()
        && made.range.is_finite()
        && made.range > made.min_range.max(0.0)
        && made.fov >= 1.0
        && made.fov <= 360.0;
    fits.then_some(made)
}

/// Reads one table, or a list of them, as a list: so that robot files can
/// have one sensor of a kind, as they always could, or several.
fn one_or_many<'de, D, T>(from: D) -> Result<Vec<T>, D::Error>
where
    D: serde::Deserializer<'de>,
    T: Deserialize<'de>,
{
    use serde::de::value::{MapAccessDeserializer, SeqAccessDeserializer};
    use serde::de::{MapAccess, SeqAccess, Visitor};

    struct Many<T>(std::marker::PhantomData<T>);

    impl<'de, T: Deserialize<'de>> Visitor<'de> for Many<T> {
        type Value = Vec<T>;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.write_str("a table, or a list of tables")
        }

        fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<Vec<T>, A::Error> {
            Ok(vec![T::deserialize(MapAccessDeserializer::new(map))?])
        }

        fn visit_seq<A: SeqAccess<'de>>(self, seq: A) -> Result<Vec<T>, A::Error> {
            Vec::deserialize(SeqAccessDeserializer::new(seq))
        }
    }

    from.deserialize_any(Many(std::marker::PhantomData))
}

/// What every sensor of a robot file has.
pub trait Sensor {
    /// Unique among the robot's sensors of its kind.
    fn name(&self) -> &str;
    /// Whether it sends anything.
    fn connected(&self) -> bool;
    /// Its topic on a real robot, if its table gives one.
    fn own_topic(&self) -> &str;
    fn name_mut(&mut self) -> &mut String;
    /// The link of the robot's arm that it sits on, or "tool". None: on the
    /// robot's body.
    fn on(&self) -> Option<&str>;
}

macro_rules! sensor {
    ($($kind:ty),*) => {$(
        impl Sensor for $kind {
            fn name(&self) -> &str {
                &self.name
            }

            fn connected(&self) -> bool {
                self.connected
            }

            fn own_topic(&self) -> &str {
                &self.topic
            }

            fn name_mut(&mut self) -> &mut String {
                &mut self.name
            }

            fn on(&self) -> Option<&str> {
                self.on.as_deref()
            }
        }
    )*};
}

sensor!(Lidar, Camera, Lidar3d);

impl Sensor for RangeSensor {
    fn name(&self) -> &str {
        &self.name
    }

    fn connected(&self) -> bool {
        self.connected
    }

    fn own_topic(&self) -> &str {
        ""
    }

    fn name_mut(&mut self) -> &mut String {
        &mut self.name
    }

    fn on(&self) -> Option<&str> {
        self.on.as_deref()
    }
}

/// The first of `all` that is connected: the one that a robot with only one
/// of the kind would have.
pub fn first_connected<T: Sensor>(all: &[T]) -> Option<&T> {
    all.iter().find(|s| s.connected())
}

/// The kinds of sensors that a robot can have several of.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SensorKind {
    Camera,
    Thermal,
    Lidar,
    Lidar3d,
    Range,
}

impl SensorKind {
    pub const ALL: [SensorKind; 5] = [
        Self::Camera,
        Self::Thermal,
        Self::Lidar,
        Self::Lidar3d,
        Self::Range,
    ];

    /// As robot files and programs call it, and the name of one alone of
    /// its kind.
    pub fn key(self) -> &'static str {
        match self {
            Self::Camera => "camera",
            Self::Thermal => "thermal",
            Self::Lidar => "lidar",
            Self::Lidar3d => "lidar_3d",
            Self::Range => "range",
        }
    }
}

/// One sensor of a robot, as a list of all of them tells it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SensorInfo {
    pub kind: SensorKind,
    pub name: String,
    pub connected: bool,
    /// Where a real robot sends what it measures. Empty: not used.
    pub topic: String,
}

/// The topic of the sensor called `name`: its own if its table gives one,
/// `usual` for the first of its kind, and `usual` in a namespace of its name
/// for the others, as ROS names the topics of a driver started there.
fn topic_of(usual: &str, first: bool, name: &str, own: &str) -> String {
    let usual = usual.trim().trim_start_matches('/');
    match own.trim() {
        "" if usual.is_empty() => String::new(),
        "" if first => usual.into(),
        "" => format!("{name}/{usual}"),
        own => own.into(),
    }
}

/// Lists sensors of one kind, with their topics.
fn listed<T: Sensor>(kind: SensorKind, all: &[T], usual: &str, out: &mut Vec<SensorInfo>) {
    for (i, s) in all.iter().enumerate() {
        out.push(SensorInfo {
            kind,
            name: s.name().into(),
            connected: s.connected(),
            topic: topic_of(usual, i == 0, s.name(), s.own_topic()),
        });
    }
}

/// One sensor alone of its kind is called after the kind, unless its file
/// names it. Range sensors are numbered.
fn name_sensors<T: Sensor>(all: &mut [T], kind: SensorKind) {
    let alone = all.len() == 1;
    for (i, s) in all.iter_mut().enumerate() {
        let name = s.name_mut();
        if !name.trim().is_empty() {
            continue;
        }
        if kind == SensorKind::Range {
            *name = format!("range{}", i + 1);
        } else if alone {
            *name = kind.key().into();
        }
    }
}

/// With several sensors of a kind, each needs a name of its own, which can
/// also be part of a ROS topic.
fn check_names<T: Sensor>(at: &str, all: &[T]) -> anyhow::Result<()> {
    for (i, s) in all.iter().enumerate() {
        let name = s.name();
        anyhow::ensure!(
            !name.trim().is_empty(),
            "{at}: sensor {} has no name; with several of a kind, each needs one, such as \
             name = \"front\"",
            i + 1
        );
        anyhow::ensure!(
            name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_'),
            "{at}: the name \"{name}\" may only have letters, digits and _"
        );
        anyhow::ensure!(
            !all[..i].iter().any(|other| other.name() == name),
            "{at}: two are called \"{name}\"; each needs a name of its own"
        );
    }
    Ok(())
}

/// A sensor may sit on a link of the robot's arm only if the robot has an
/// arm. Which links there are, the simulation checks when it reads the arm's
/// URDF.
fn check_on<T: Sensor>(table: &str, all: &[T], arm: bool) -> anyhow::Result<()> {
    for s in all {
        let Some(link) = s.on() else { continue };
        let at = sensor_at(table, all, s);
        anyhow::ensure!(
            !link.trim().is_empty(),
            "{at}.on is empty; give a link of the robot's arm, or \"tool\", or leave it out"
        );
        anyhow::ensure!(
            arm,
            "{at}.on is \"{link}\", but the robot has nothing to put it on: no arm, no \
             pan-tilt head and no 3D model; leave out `on`, or give the robot one"
        );
    }
    Ok(())
}

/// Where a sensor's values are in its file: `type.mobile.lidar`, and with
/// several, also which one: `type.mobile.lidar["front"]`.
fn sensor_at<T: Sensor>(table: &str, all: &[T], s: &T) -> String {
    match all.len() {
        1 => table.into(),
        _ => format!("{table}[{:?}]", s.name()),
    }
}

/// The paths in an arm's table are relative to the robot file in `folder`.
fn arm_paths(arm: &mut Arm, folder: &Path) {
    arm.urdf = folder.join(&arm.urdf);
    for tool in &mut arm.listed_tools {
        if let Some(model) = &mut tool.model {
            *model = folder.join(&*model);
        }
    }
}

/// Each sensor of `all` that sits on a link of one of the arms that the
/// robot carries beside its first, "<arm name>/<link>", names one of those
/// arms. Which links there are, the simulation checks.
fn check_arm_names<T: Sensor>(table: &str, all: &[T], more: &[Arm]) -> anyhow::Result<()> {
    if more.is_empty() {
        return Ok(());
    }
    for s in all {
        let Some((arm, _)) = s.on().and_then(|on| on.split_once('/')) else {
            continue;
        };
        if !more.iter().any(|a| a.name == arm) {
            let names: Vec<&str> = more.iter().map(|a| a.name.as_str()).collect();
            anyhow::bail!(
                "{}.on names the arm \"{arm}\", but the robot has no arm of that name; its \
                 other arms are {}",
                sensor_at(table, all, s),
                names.join(", ")
            );
        }
    }
    Ok(())
}

impl Arm {
    /// What programs and the app call it: its `name`, or "arm".
    pub fn called(&self) -> &str {
        if self.name.is_empty() {
            "arm"
        } else {
            &self.name
        }
    }

    /// The topic of one of `more_arms` on a real robot for `what`:
    /// "joint_states", "joint_trajectory" or "gripper". Its `topics` give
    /// it, or else it is under its name, such as "left/joint_states".
    pub fn topic_of(&self, what: &str) -> String {
        let given = self.topics.as_ref().and_then(|t| match what {
            "joint_states" => t.joint_states.as_deref(),
            "joint_trajectory" => t.joint_trajectory.as_deref(),
            "gripper" => t.gripper.as_deref(),
            _ => None,
        });
        match given.map(str::trim).filter(|t| !t.is_empty()) {
            Some(topic) => topic.to_owned(),
            None => format!("{}/{what}", self.name.trim()),
        }
    }
}

impl RobotConfig {
    /// An arm robot's arm, or the arm that a wheeled or walking robot
    /// carries.
    pub fn arm(&self) -> Option<&Arm> {
        match &self.kind {
            RobotKind::Arm(a) => Some(a),
            _ => self.carried_arm(),
        }
    }

    pub fn arm_mut(&mut self) -> Option<&mut Arm> {
        match &mut self.kind {
            RobotKind::Arm(a) => Some(a),
            RobotKind::Mobile(m) => m.arm.as_mut(),
            RobotKind::Legged(l) => l.arm.as_mut(),
            RobotKind::Drone(_) => None,
        }
    }

    /// Only the arm that a wheeled or walking robot carries.
    pub fn carried_arm(&self) -> Option<&Arm> {
        match &self.kind {
            RobotKind::Mobile(m) => m.arm.as_ref(),
            RobotKind::Legged(l) => l.arm.as_ref(),
            RobotKind::Drone(_) | RobotKind::Arm(_) => None,
        }
    }

    /// What each arm of the robot is called, in the order of `all_arms`:
    /// the first by its `name`, or "arm".
    pub fn arm_names(&self) -> Vec<&str> {
        self.all_arms().map(Arm::called).collect()
    }

    /// Which of `all_arms` is called `name`: 0 for the first.
    pub fn arm_index(&self, name: &str) -> Option<usize> {
        self.all_arms().position(|a| a.called() == name)
    }

    /// How far a wheeled or walking robot keeps from what the lidar on its
    /// body sees ahead and behind, in metres: its `keep_clear`. 0, as for
    /// drones and arms: it does not.
    pub fn keep_clear(&self) -> f64 {
        match &self.kind {
            RobotKind::Mobile(m) => m.keep_clear,
            RobotKind::Legged(l) => l.keep_clear,
            RobotKind::Drone(_) | RobotKind::Arm(_) => 0.0,
        }
    }

    /// The steepest ground that a wheeled or walking robot goes on, in
    /// degrees: its `max_slope`. None for drones and arms.
    pub fn max_slope(&self) -> Option<f64> {
        match &self.kind {
            RobotKind::Mobile(m) => Some(m.max_slope),
            RobotKind::Legged(l) => Some(l.max_slope),
            RobotKind::Drone(_) | RobotKind::Arm(_) => None,
        }
    }

    /// The arms that a wheeled or walking robot carries beside its first.
    pub fn more_arms_mut(&mut self) -> Option<&mut Vec<Arm>> {
        match &mut self.kind {
            RobotKind::Mobile(m) => Some(&mut m.more_arms),
            RobotKind::Legged(l) => Some(&mut l.more_arms),
            RobotKind::Drone(_) | RobotKind::Arm(_) => None,
        }
    }

    pub fn skin_mut(&mut self) -> Option<&mut Skin> {
        match &mut self.kind {
            RobotKind::Mobile(m) => Some(&mut m.skin),
            RobotKind::Drone(d) => Some(&mut d.skin),
            RobotKind::Legged(l) => Some(&mut l.skin),
            RobotKind::Arm(_) => None,
        }
    }

    pub fn imu(&self) -> Option<Inertial> {
        match &self.kind {
            RobotKind::Mobile(m) => m.imu,
            RobotKind::Drone(d) => d.imu,
            RobotKind::Legged(l) => l.imu,
            RobotKind::Arm(_) => None,
        }
    }

    /// The robot's range sensors.
    pub fn ranges(&self) -> &[RangeSensor] {
        match &self.kind {
            RobotKind::Mobile(m) => &m.ranges,
            RobotKind::Drone(d) => &d.ranges,
            RobotKind::Legged(l) => &l.ranges,
            RobotKind::Arm(_) => &[],
        }
    }

    /// The robot's thermal cameras, in the file's order, connected or not.
    pub fn thermals(&self) -> &[Camera] {
        match &self.kind {
            RobotKind::Mobile(m) => &m.thermals,
            RobotKind::Drone(d) => &d.thermals,
            RobotKind::Legged(l) => &l.thermals,
            RobotKind::Arm(_) => &[],
        }
    }

    /// The robot's first connected thermal camera, if it has one.
    pub fn thermal(&self) -> Option<&Camera> {
        first_connected(self.thermals())
    }

    /// The robot's 2D laser scanners, in the file's order, connected or not.
    pub fn lidars(&self) -> &[Lidar] {
        match &self.kind {
            RobotKind::Mobile(m) => &m.lidars,
            RobotKind::Drone(d) => &d.lidars,
            RobotKind::Legged(l) => &l.lidars,
            RobotKind::Arm(_) => &[],
        }
    }

    /// The robot's first connected 2D laser scanner, if it has one: the one
    /// that the brain maps, finds itself and avoids obstacles with.
    pub fn lidar(&self) -> Option<&Lidar> {
        first_connected(self.lidars())
    }

    /// The robot's cameras, in the file's order, connected or not.
    pub fn cameras(&self) -> &[Camera] {
        match &self.kind {
            RobotKind::Mobile(m) => &m.cameras,
            RobotKind::Drone(d) => &d.cameras,
            RobotKind::Legged(l) => &l.cameras,
            RobotKind::Arm(a) => &a.cameras,
        }
    }

    /// The robot's first connected camera, and whether its file has one.
    /// Without one, it is at the front and looks a little down.
    pub fn camera(&self) -> (Camera, bool) {
        let (at, tilt) = match &self.kind {
            RobotKind::Mobile(m) => ([m.size[0] / 2.0, 0.0, m.size[2]], 10.0),
            RobotKind::Drone(d) => ([d.arm_length / 2.0, 0.0, -0.05], 20.0),
            RobotKind::Legged(l) => ([l.size[0] / 2.0, 0.0, l.size[2]], 10.0),
            RobotKind::Arm(_) => ([-0.6, 0.0, 1.0], 40.0),
        };
        match first_connected(self.cameras()) {
            Some(camera) => (camera.clone(), true),
            None => (Camera::at(at, tilt), false),
        }
    }

    /// The robot's 3D lidars, in the file's order, connected or not.
    pub fn lidars_3d(&self) -> &[Lidar3d] {
        match &self.kind {
            RobotKind::Mobile(m) => &m.lidars_3d,
            RobotKind::Drone(d) => &d.lidars_3d,
            RobotKind::Legged(l) => &l.lidars_3d,
            RobotKind::Arm(_) => &[],
        }
    }

    /// The robot's first connected 3D lidar, and whether its file has one.
    /// Without one, it is on top. Arms have none.
    pub fn lidar_3d(&self) -> Option<(Lidar3d, bool)> {
        let top = match &self.kind {
            RobotKind::Mobile(m) => m.size[2] + 0.1,
            RobotKind::Drone(_) => 0.1,
            RobotKind::Legged(l) => l.size[2] + 0.05,
            RobotKind::Arm(_) => return None,
        };
        Some(match first_connected(self.lidars_3d()) {
            Some(lidar) => (lidar.clone(), true),
            None => (Lidar3d::at([0.0, 0.0, top]), false),
        })
    }

    /// Every sensor of the robot file that it can have several of: cameras,
    /// thermal cameras, 2D lidars, 3D lidars and range sensors, kind by kind,
    /// each kind in the file's order, with its topic on a real robot.
    pub fn sensors(&self) -> Vec<SensorInfo> {
        let t = &self.topics;
        let mut all = Vec::new();
        listed(SensorKind::Camera, self.cameras(), &t.camera, &mut all);
        listed(SensorKind::Thermal, self.thermals(), &t.thermal, &mut all);
        listed(SensorKind::Lidar, self.lidars(), &t.scan, &mut all);
        listed(SensorKind::Lidar3d, self.lidars_3d(), &t.cloud, &mut all);
        for (i, r) in self.ranges().iter().enumerate() {
            all.push(SensorInfo {
                kind: SensorKind::Range,
                name: r.name.clone(),
                connected: r.connected,
                topic: t.ranges.get(i).map_or("", String::as_str).trim().into(),
            });
        }
        all
    }

    /// The names and topics of the connected sensors of a kind, in the file's
    /// order: the first is the one that a robot with only one would have. A
    /// file without any of the kind has the topic of [topics], such as
    /// `camera`, for a sensor that only the real robot has.
    pub fn sensor_topics(&self, kind: SensorKind) -> Vec<(String, String)> {
        let all = self.sensors();
        let usual: &str = match kind {
            SensorKind::Camera => &self.topics.camera,
            SensorKind::Thermal => &self.topics.thermal,
            SensorKind::Lidar => &self.topics.scan,
            SensorKind::Lidar3d => &self.topics.cloud,
            SensorKind::Range => "",
        };
        if kind != SensorKind::Range && !all.iter().any(|s| s.kind == kind) {
            return vec![(kind.key().into(), usual.trim().into())];
        }
        (all.into_iter())
            .filter(|s| s.kind == kind && s.connected)
            .map(|s| (s.name, s.topic))
            .collect()
    }

    /// Who finds out where the robot is. Unless the file says, the robot
    /// does if it has a `pose` topic.
    pub fn position(&self) -> Position {
        let guess = match self.topics.pose.trim() {
            "" => Position::App,
            _ => Position::Robot,
        };
        self.roles.position.unwrap_or(guess)
    }

    /// Who draws the map. Unless the file says, the robot does if it has a
    /// `map` topic. Only with the robot's own position.
    pub fn mapping(&self) -> Mapping {
        let guess = match self.topics.map.trim() {
            "" => Mapping::App,
            _ => Mapping::Robot,
        };
        match self.position() {
            Position::Robot | Position::Tf => self.roles.map.unwrap_or(guess),
            Position::App | Position::Odometry => Mapping::App,
        }
    }

    /// Who drives. Only wheeled and walking robots can have Nav2.
    pub fn driving(&self) -> Driving {
        match self.kind {
            RobotKind::Mobile(_) | RobotKind::Legged(_) => self.roles.driving,
            RobotKind::Drone(_) | RobotKind::Arm(_) => Driving::App,
        }
    }

    /// Who plans an arm's motion. Other robots have none to plan.
    pub fn motion(&self) -> Motion {
        match self.kind {
            RobotKind::Arm(_) => self.roles.motion,
            _ => Motion::App,
        }
    }

    /// Changes one value of `table` in the text of a robot file, and nothing
    /// else in it, also when the old value spans lines or is a table of its
    /// own, `[table.key]`. `value` is TOML: names need quotes.
    pub fn change(text: &str, table: &str, key: &str, value: &str) -> anyhow::Result<String> {
        let text = cut(text, table, key, false);
        let mut lines: Vec<String> = text.lines().map(str::to_owned).collect();
        let line = format!("{key} = {value}");
        let head = format!("[{table}]");
        match lines.iter().position(|l| header(l) == head) {
            Some(head) => {
                // The value's lines, if it is there: up to where its brackets
                // close.
                let mut found = None;
                let mut i = head + 1;
                while i < lines.len() && !lines[i].trim_start().starts_with('[') {
                    let next = span(&lines, i);
                    if found.is_none() && is_key(&lines[i], key) {
                        found = Some(i..next);
                    }
                    i = next;
                }
                match found {
                    Some(old) => {
                        lines[old.start] = line;
                        lines.drain(old.start + 1..old.end);
                    }
                    None => lines.insert(head + 1, line),
                }
            }
            None => lines.extend([String::new(), head, line]),
        }
        let text = lines.join("\n") + "\n";
        RobotConfig::parse(&text)?;
        Ok(text)
    }

    /// Takes `key` out of `[table]` in the text of a robot file, also when its
    /// value spans lines or is a table of its own, `[table.key]`. Nothing else
    /// changes.
    pub fn remove(text: &str, table: &str, key: &str) -> anyhow::Result<String> {
        let text = cut(text, table, key, true);
        RobotConfig::parse(&text)?;
        Ok(text)
    }

    pub fn load(path: impl AsRef<Path>) -> anyhow::Result<Self> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("cannot read robot file {}", path.display()))?;
        let mut cfg =
            Self::parse(&text).with_context(|| format!("in robot file {}", path.display()))?;
        let folder = path.parent().unwrap_or(Path::new("."));
        for arm in cfg.more_arms_mut().into_iter().flatten() {
            arm_paths(arm, folder);
        }
        if let Some(arm) = cfg.arm_mut() {
            arm_paths(arm, folder);
        }
        if let Some(model) = cfg.skin_mut().and_then(|s| s.model.as_mut()) {
            *model = folder.join(&*model);
        }
        Ok(cfg)
    }

    /// Reads a robot file's text. Paths in it stay as they are.
    pub fn parse(text: &str) -> anyhow::Result<Self> {
        let mut cfg: Self = toml::from_str(text)?;
        let sensors = match &mut cfg.kind {
            RobotKind::Mobile(m) => Some((
                &mut m.lidars,
                &mut m.cameras,
                &mut m.thermals,
                &mut m.lidars_3d,
                &mut m.ranges,
            )),
            RobotKind::Drone(d) => Some((
                &mut d.lidars,
                &mut d.cameras,
                &mut d.thermals,
                &mut d.lidars_3d,
                &mut d.ranges,
            )),
            RobotKind::Legged(l) => Some((
                &mut l.lidars,
                &mut l.cameras,
                &mut l.thermals,
                &mut l.lidars_3d,
                &mut l.ranges,
            )),
            RobotKind::Arm(a) => {
                name_sensors(&mut a.cameras, SensorKind::Camera);
                None
            }
        };
        if let Some((lidars, cameras, thermals, lidars_3d, ranges)) = sensors {
            name_sensors(cameras, SensorKind::Camera);
            name_sensors(thermals, SensorKind::Thermal);
            name_sensors(lidars, SensorKind::Lidar);
            name_sensors(lidars_3d, SensorKind::Lidar3d);
            name_sensors(ranges, SensorKind::Range);
            // Without a scanner of its own, a 3D lidar or a depth camera that
            // is told to scan serves as the robot's scanner, else the first
            // connected 3D lidar. One on an arm moves with it, so it cannot
            // serve.
            if lidars.is_empty() {
                let lidar_3d = lidars_3d.iter().find(|l| l.scan && l.on.is_none());
                let fixed = |l: &&Lidar3d| l.connected && l.on.is_none();
                let first = lidars_3d.iter().find(fixed);
                let scanning = |c: &&Camera| c.scan && c.depth && c.on.is_none();
                let scans = cameras.iter().find(scanning);
                let made = match (lidar_3d, scans) {
                    (Some(l), _) => made_scanner(l),
                    (None, Some(camera)) => Some(Lidar::from_camera(camera)),
                    (None, None) => first.and_then(made_scanner),
                };
                lidars.extend(made);
            }
        }
        // After that, so that the scanner it makes is checked too.
        cfg.validate()?;
        Ok(cfg)
    }

    /// Every message names the value as it is written in the file, such as
    /// `type.mobile.max_speed`, and says what it is and what it must be.
    fn validate(&self) -> anyhow::Result<()> {
        use anyhow::ensure;
        let section = match &self.kind {
            RobotKind::Mobile(_) => "type.mobile",
            RobotKind::Drone(_) => "type.drone",
            RobotKind::Legged(_) => "type.legged",
            RobotKind::Arm(_) => "type.arm",
        };
        let positive = |key: &str, v: f64| {
            ensure!(
                v.is_finite() && v > 0.0,
                "{section}.{key} is {v}; it must be more than 0"
            );
            Ok(())
        };
        let keep_clear = |v: f64| {
            ensure!(
                v.is_finite() && (0.0..=5.0).contains(&v),
                "{section}.keep_clear is {v}; it must be from 0 to 5 m"
            );
            Ok(())
        };
        let m = &self.motors;
        for (key, v, range) in [
            ("response_delay", m.response_delay, 0.0..=5.0),
            ("speed_up", m.speed_up, 0.0..=50.0),
            ("speed_scale", m.speed_scale, 0.1..=2.0),
            ("turn_scale", m.turn_scale, 0.1..=2.0),
        ] {
            ensure!(
                range.contains(&v),
                "motors.{key} is {v}; it must be from {} to {}",
                range.start(),
                range.end()
            );
        }
        let size = |v: [f64; 3]| {
            ensure!(
                v.iter().all(|s| s.is_finite() && *s > 0.0),
                "{section}.size is {v:?}; each of its numbers must be more than 0"
            );
            Ok(())
        };
        let lidar = |at: &str, l: &Lidar| -> anyhow::Result<()> {
            ensure!(
                l.rays >= 8,
                "{at}.rays is {}; it must be at least 8",
                l.rays
            );
            ensure!(
                l.rays <= MAX_RAYS,
                "{at}.rays is {}; it must be at most {MAX_RAYS}",
                l.rays
            );
            ensure!(
                l.noise.is_finite() && l.noise >= 0.0,
                "{at}.noise is {}; it must not be below 0",
                l.noise
            );
            ensure!(
                l.min_range.is_finite() && l.min_range >= 0.0,
                "{at}.min_range is {}; it must not be below 0",
                l.min_range
            );
            ensure!(
                l.fov > 0.0 && l.fov <= 360.0,
                "{at}.fov is {}; it must be more than 0 and at most 360",
                l.fov
            );
            let nearest = l.min_range.max(0.0);
            ensure!(
                l.range.is_finite() && l.range > nearest,
                "{at}.range is {}; it must be more than min_range ({nearest})",
                l.range
            );
            Ok(())
        };
        let camera = |at: &str, c: &Camera| -> anyhow::Result<()> {
            if c.fisheye {
                ensure!(
                    c.fov > 0.0 && c.fov <= 220.0,
                    "{at}.fov is {}; with fisheye = true it must be more than 0 and at most 220",
                    c.fov
                );
                ensure!(
                    !c.scan,
                    "{at}.scan is true, but it has a fisheye lens: only a camera with a usual \
                     lens can serve as a laser scanner"
                );
            } else {
                ensure!(
                    c.fov > 0.0 && c.fov < 180.0,
                    "{at}.fov is {}; it must be more than 0 and less than 180",
                    c.fov
                );
            }
            ensure!(
                c.size[0] >= 1 && c.size[1] >= 1,
                "{at}.size is {:?}; each of its numbers must be at least 1",
                c.size
            );
            ensure!(
                c.range.is_finite() && c.range > 0.0,
                "{at}.range is {}; it must be more than 0",
                c.range
            );
            ensure!(
                c.depth || !c.scan,
                "{at}.scan is true, but it has depth = false: only a camera that measures \
                 depth can serve as a laser scanner"
            );
            // As a scanner, it measures from 0.2 m on, straight ahead.
            ensure!(
                !c.scan || c.range > 0.2,
                "{at}.range is {}; with scan = true it must be more than 0.2",
                c.range
            );
            ensure!(
                !c.scan || c.yaw == 0.0,
                "{at}.yaw is {}; with scan = true it must be 0",
                c.yaw
            );
            ensure!(
                !c.scan || c.on.is_none(),
                "{at}.scan is true, but it is on the arm, which moves it: only a camera on the \
                 robot's body can serve as a laser scanner"
            );
            Ok(())
        };
        let lidars = |all: &[Lidar]| -> anyhow::Result<()> {
            let table = format!("{section}.lidar");
            check_names(&table, all)?;
            for l in all {
                lidar(&sensor_at(&table, all, l), l)?;
            }
            Ok(())
        };
        let lidars_3d = |all: &[Lidar3d]| -> anyhow::Result<()> {
            let table = format!("{section}.lidar_3d");
            check_names(&table, all)?;
            for l in all {
                ensure!(
                    l.fov >= 1.0 && l.fov <= 360.0,
                    "{}.fov is {}; it must be from 1 to 360",
                    sensor_at(&table, all, l),
                    l.fov
                );
            }
            if let Some(l) = all.iter().find(|l| l.scan && l.on.is_some()) {
                let at = sensor_at(&table, all, l);
                anyhow::bail!(
                    "{at}.scan is true, but it is on the arm, which moves it: only a 3D lidar \
                     on the robot's body can serve as a laser scanner"
                );
            }
            Ok(())
        };
        // An arm that a wheeled or walking robot carries, whose table is `at`.
        let carried_at = |at: &str, a: &Arm| -> anyhow::Result<()> {
            ensure!(
                a.speed > 0.0 && a.speed <= 1.0,
                "{at}.speed is {}; it must be more than 0 and at most 1",
                a.speed
            );
            ensure!(
                a.mount.iter().all(|v| v.is_finite()),
                "{at}.mount is {:?}; each of its numbers must be a plain number",
                a.mount
            );
            ensure!(
                a.mount_yaw.is_finite(),
                "{at}.mount_yaw is {}; it must be a plain number",
                a.mount_yaw
            );
            ensure!(
                a.cameras.is_empty(),
                "{at}.camera: the cameras of an arm that the robot carries go with the \
                 robot's own, as [[{section}.camera]] with on = \"tool\" or the name of a link"
            );
            a.check_tools(at)
        };
        let carried = |arm: Option<&Arm>| -> anyhow::Result<()> {
            arm.map_or(Ok(()), |a| carried_at(&format!("{section}.arm"), a))
        };
        // The arms that it carries beside its first, each with a name of its
        // own, which sensors on their links go by.
        let more_arms = |first: Option<&Arm>, more: &[Arm]| -> anyhow::Result<()> {
            let table = format!("{section}.more_arms");
            ensure!(
                more.is_empty() || first.is_some(),
                "{table}: a robot with more arms needs its first one too, [{section}.arm]"
            );
            for (i, a) in more.iter().enumerate() {
                let name = a.name.as_str();
                ensure!(
                    !name.trim().is_empty(),
                    "{table}: arm {} has no name; each needs one, such as name = \"left\"",
                    i + 1
                );
                ensure!(
                    name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_'),
                    "{table}: the name \"{name}\" may only have letters, digits and _"
                );
                ensure!(
                    name != "arm" && first.is_none_or(|f| f.called() != name),
                    "{table}: the name \"{name}\" is the first arm's; give this arm another"
                );
                ensure!(
                    !more[..i].iter().any(|other| other.name == name),
                    "{table}: two are called \"{name}\"; each needs a name of its own"
                );
                carried_at(&format!("{table}[{name:?}]"), a)?;
            }
            Ok(())
        };
        // An arm, a pan-tilt head or a 3D model to put sensors on.
        let arm = self.can_mount();
        self.check_devices(section)?;
        check_on(&format!("{section}.camera"), self.cameras(), arm)?;
        check_on(&format!("{section}.thermal"), self.thermals(), arm)?;
        check_on(&format!("{section}.lidar"), self.lidars(), arm)?;
        check_on(&format!("{section}.lidar_3d"), self.lidars_3d(), arm)?;
        check_on(&format!("{section}.ranges"), self.ranges(), arm)?;
        let more = self.more_arms();
        check_arm_names(&format!("{section}.camera"), self.cameras(), more)?;
        check_arm_names(&format!("{section}.thermal"), self.thermals(), more)?;
        check_arm_names(&format!("{section}.lidar"), self.lidars(), more)?;
        check_arm_names(&format!("{section}.lidar_3d"), self.lidars_3d(), more)?;
        check_arm_names(&format!("{section}.ranges"), self.ranges(), more)?;
        let cameras = |key: &str, all: &[Camera]| -> anyhow::Result<()> {
            let table = format!("{section}.{key}");
            check_names(&table, all)?;
            for c in all {
                camera(&sensor_at(&table, all, c), c)?;
            }
            Ok(())
        };
        let ranges = |all: &[RangeSensor]| -> anyhow::Result<()> {
            check_names(&format!("{section}.ranges"), all)?;
            for (i, r) in all.iter().enumerate() {
                let at = format!("{section}.ranges, sensor {}", i + 1);
                let (fov, near, far) = r.reach();
                ensure!(
                    fov > 0.0 && fov < 180.0,
                    "{at}: fov is {fov}; it must be more than 0 and less than 180"
                );
                ensure!(
                    near >= 0.0,
                    "{at}: min_range is {near}; it must not be below 0"
                );
                ensure!(
                    far.is_finite() && far > near,
                    "{at}: range is {far}; it must be more than min_range ({near})"
                );
            }
            Ok(())
        };
        match &self.kind {
            RobotKind::Mobile(m) => {
                size(m.size)?;
                positive("mass", m.mass)?;
                positive("wheel_radius", m.wheel_radius)?;
                positive("track", m.track)?;
                positive("max_speed", m.max_speed)?;
                positive("max_accel", m.max_accel)?;
                positive("max_turn", m.max_turn)?;
                ensure!(
                    m.wheelbase.is_finite() && m.wheelbase >= 0.0,
                    "{section}.wheelbase is {}; it must not be below 0",
                    m.wheelbase
                );
                ensure!(
                    m.max_steer > 0.0 && m.max_steer < 80.0,
                    "{section}.max_steer is {}; it must be more than 0 and less than 80",
                    m.max_steer
                );
                ensure!(
                    (0.0..1.0).contains(&m.track_slip),
                    "{section}.track_slip is {}; it must be from 0 to below 1",
                    m.track_slip
                );
                ensure!(
                    m.max_slope > 0.0 && m.max_slope < 90.0,
                    "{section}.max_slope is {}; it must be more than 0 and less than 90",
                    m.max_slope
                );
                keep_clear(m.keep_clear)?;
                cameras("camera", &m.cameras)?;
                cameras("thermal", &m.thermals)?;
                ranges(&m.ranges)?;
                lidars_3d(&m.lidars_3d)?;
                carried(m.arm.as_ref())?;
                more_arms(m.arm.as_ref(), &m.more_arms)?;
                lidars(&m.lidars)
            }
            RobotKind::Drone(d) => {
                positive("mass", d.mass)?;
                positive("arm_length", d.arm_length)?;
                positive("rotor_radius", d.rotor_radius)?;
                positive("motor_lag", d.motor_lag)?;
                positive("max_speed", d.max_speed)?;
                positive("max_climb", d.max_climb)?;
                positive("max_accel", d.max_accel)?;
                positive("cruise_height", d.cruise_height)?;
                let weight = d.mass * 9.81;
                ensure!(
                    d.max_thrust > 1.3 * weight,
                    "{section}.max_thrust is {}; it must be more than 1.3 times the weight \
                     ({:.1} N), or the drone cannot fly safely",
                    d.max_thrust,
                    1.3 * weight
                );
                cameras("camera", &d.cameras)?;
                cameras("thermal", &d.thermals)?;
                ranges(&d.ranges)?;
                lidars_3d(&d.lidars_3d)?;
                lidars(&d.lidars)
            }
            RobotKind::Legged(l) => {
                size(l.size)?;
                positive("mass", l.mass)?;
                positive("max_speed", l.max_speed)?;
                positive("max_accel", l.max_accel)?;
                positive("max_turn", l.max_turn)?;
                ensure!(
                    l.max_sideways.is_finite() && l.max_sideways >= 0.0,
                    "{section}.max_sideways is {}; it must not be below 0",
                    l.max_sideways
                );
                if let Some(drop) = l.sit_drop {
                    ensure!(
                        drop.is_finite() && (0.0..l.size[2]).contains(&drop),
                        "{section}.sit_drop is {drop}; it must be at least 0 and less than the \
                         robot's height, {} m",
                        l.size[2]
                    );
                }
                ensure!(
                    l.max_slope > 0.0 && l.max_slope < 90.0,
                    "{section}.max_slope is {}; it must be more than 0 and less than 90",
                    l.max_slope
                );
                keep_clear(l.keep_clear)?;
                cameras("camera", &l.cameras)?;
                cameras("thermal", &l.thermals)?;
                ranges(&l.ranges)?;
                lidars_3d(&l.lidars_3d)?;
                carried(l.arm.as_ref())?;
                more_arms(l.arm.as_ref(), &l.more_arms)?;
                lidars(&l.lidars)
            }
            RobotKind::Arm(a) => {
                ensure!(
                    a.speed > 0.0 && a.speed <= 1.0,
                    "{section}.speed is {}; it must be more than 0 and at most 1",
                    a.speed
                );
                a.check_tools(section)?;
                cameras("camera", &a.cameras)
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
            RobotKind::Legged(l) => {
                l.max_speed *= f;
                l.max_turn *= f;
                l.max_sideways *= f;
            }
            RobotKind::Drone(d) => {
                d.max_speed *= f;
                d.max_climb *= f;
            }
            RobotKind::Arm(_) => {}
        }
        if let Some(a) = self.arm_mut() {
            a.speed *= f;
        }
        for a in self.more_arms_mut().into_iter().flatten() {
            a.speed *= f;
        }
    }
}

/// Something solid that the brain should know about before it sees it.
#[derive(Clone, Debug)]
pub struct Obstacle {
    /// The centre.
    pub position: [f64; 3],
    pub yaw: f64,
    pub shape: ObstacleShape,
    /// It can be picked up: an arm does not keep clear of it, but once its
    /// gripper takes it, of what it carries.
    pub loose: bool,
}

#[derive(Clone, Debug)]
pub enum ObstacleShape {
    /// Length, width and height.
    Box([f64; 3]),
    Cylinder {
        radius: f64,
        height: f64,
    },
    /// Points relative to `position`, already turned.
    Mesh {
        vertices: Vec<[f32; 3]>,
        triangles: Vec<[u32; 3]>,
    },
}

/// Takes the table `[table.key]` out of a robot file's text, with the tables
/// inside it, and if `value`, also `key = ...` in `[table]`. Nothing else
/// changes.
fn cut(text: &str, table: &str, key: &str, value: bool) -> String {
    let mut out: Vec<&str> = Vec::new();
    let (head, own) = (format!("[{table}]"), format!("[{table}.{key}"));
    let (mut inside, mut skipping) = (false, false);
    // Brackets still open from a value that spans lines, and whether that
    // value goes.
    let (mut open, mut dropping) = (0i32, false);
    for line in text.lines() {
        if open > 0 {
            open += depth(line);
            if !dropping {
                out.push(line);
            }
            continue;
        }
        if line.trim().starts_with('[') {
            inside = header(line) == head;
            // `[table.key]`, `[[table.key]]` of a list of them, and
            // `[table.key.more]`, but not `[table.keys]`.
            let found = header(line);
            let rest =
                (found.strip_prefix(&own)).or_else(|| found.strip_prefix('[')?.strip_prefix(&own));
            skipping = rest.is_some_and(|r| r.starts_with(']') || r.starts_with('.'));
        }
        open = depth(line);
        dropping = skipping || (value && inside && is_key(line, key));
        if !dropping {
            out.push(line);
        }
    }
    out.join("\n") + "\n"
}

/// Whether a line sets `key`.
fn is_key(line: &str, key: &str) -> bool {
    line.contains('=') && line.split('=').next().is_some_and(|k| k.trim() == key)
}

/// Where the value that starts on line `i` ends: after the line where its
/// brackets close.
fn span(lines: &[String], i: usize) -> usize {
    let mut open = depth(&lines[i]);
    let mut next = i + 1;
    while open > 0 && next < lines.len() {
        open += depth(&lines[next]);
        next += 1;
    }
    next
}

/// A line as a table's header, such as `[type.mobile]`: without the note
/// after it.
fn header(line: &str) -> &str {
    let line = line.trim();
    match line.split_once('#') {
        Some((head, _)) if line.starts_with('[') => head.trim_end(),
        _ => line,
    }
}

/// How many more brackets a line opens than it closes, outside of strings.
fn depth(line: &str) -> i32 {
    let mut quoted = false;
    let mut open = 0;
    for c in line.chars() {
        match c {
            '"' => quoted = !quoted,
            '#' if !quoted => break,
            '[' | '{' if !quoted => open += 1,
            ']' | '}' if !quoted => open -= 1,
            _ => {}
        }
    }
    open
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn motors_are_measured_or_as_always() -> anyhow::Result<()> {
        let text = include_str!("../../../robots/amr.toml");
        // Files from before have none: the motors answer as they always did.
        let old = RobotConfig::parse(text)?;
        assert_eq!(old.motors, Motors::default());
        let m = old.motors;
        assert_eq!((m.speed_scale, m.response_delay), (1.0, 0.0));
        let text = RobotConfig::change(text, "motors", "response_delay", "0.25")?;
        let text = RobotConfig::change(&text, "motors", "speed_scale", "1.1")?;
        let new = RobotConfig::parse(&text)?.motors;
        assert_eq!((new.response_delay, new.speed_scale), (0.25, 1.1));
        assert_eq!((new.speed_up, new.turn_scale), (0.0, 1.0));
        let too_far = RobotConfig::change(&text, "motors", "speed_scale", "5.0");
        assert!(too_far.is_err());
        let nonsense = RobotConfig::change(&text, "motors", "nonsense", "1.0");
        assert!(nonsense.is_err());
        Ok(())
    }

    #[test]
    fn changes_topics_in_the_file() {
        let text = include_str!("../../../robots/amr.toml");
        let once = Topics::change(text, "scan", "\"front/scan\"").unwrap();
        let twice = Topics::change(&once, "scan", "\"scan_2\"").unwrap();
        let both = Topics::change(&twice, "cmd_vel_stamped", "true").unwrap();
        assert_eq!(RobotConfig::parse(&once).unwrap().topics.scan, "front/scan");
        let topics = RobotConfig::parse(&both).unwrap().topics;
        assert_eq!(
            (topics.scan.as_str(), topics.cmd_vel_stamped),
            ("scan_2", true)
        );
        assert!(both.contains(text.lines().next().unwrap()));
        assert!(Topics::change(text, "nonsense", "1").is_err());
        // No microphone or speaker unless the file names them.
        assert!(topics.audio.is_empty() && topics.speech.is_empty());
        let talks = Topics::change(text, "speech", "\"robotsound\"").unwrap();
        let hears = Topics::change(&talks, "audio", "\"audio\"").unwrap();
        let topics = RobotConfig::parse(&hears).unwrap().topics;
        assert_eq!(
            (topics.audio.as_str(), topics.speech.as_str()),
            ("audio", "robotsound")
        );
    }

    #[test]
    fn sensors_come_out_of_the_file_whole() -> anyhow::Result<()> {
        let amr = include_str!("../../../robots/amr.toml");
        let blind = RobotConfig::remove(amr, "type.mobile", "lidar")?;
        assert!(RobotConfig::parse(&blind)?.lidar().is_none());
        assert_eq!(blind.lines().count() + 1, amr.lines().count());
        let ranges = "ranges = [\n  { kind = \"infrared\", position = [0.3, 0.0, 0.2] },\n]";
        let thermal = "{ position = [0.3, 0.0, 0.3] }";
        let with = RobotConfig::change(&blind, "type.mobile", "thermal", thermal)?;
        let with = with.replace("[type.mobile]", &format!("[type.mobile]\n{ranges}"));
        let cfg = RobotConfig::parse(&with)?;
        assert_eq!((cfg.ranges().len(), cfg.thermal().is_some()), (1, true));
        let without = RobotConfig::remove(&with, "type.mobile", "ranges")?;
        let without = RobotConfig::remove(&without, "type.mobile", "thermal")?;
        assert_eq!(without, blind);
        let table = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.3, 0.4]\nmass = 15.0\n\
                     max_speed = 1.0\nmax_accel = 1.0\nmax_turn = 1.0\n\
                     [type.legged.lidar]\nposition = [0.0, 0.0, 0.4]\nrays = 360\n\
                     min_range = 0.1\nrange = 8.0\n";
        let blind = RobotConfig::remove(table, "type.legged", "lidar")?;
        assert!(!blind.contains("rays") && RobotConfig::parse(&blind)?.lidar().is_none());
        Ok(())
    }

    /// A name and a topic, as `sensor_topics` gives them.
    fn named(name: &str, topic: &str) -> (String, String) {
        (name.into(), topic.into())
    }

    #[test]
    fn a_kind_of_sensor_takes_one_table_or_a_list() -> anyhow::Result<()> {
        // One table, without a name: called after its kind.
        let amr = include_str!("../../../robots/amr.toml");
        let one = RobotConfig::parse(amr)?;
        assert_eq!(one.lidars().len(), 1);
        assert_eq!(one.lidar().map(|l| l.name.as_str()), Some("lidar"));
        assert!(one.cameras().is_empty() && !one.camera().1);
        // A list of tables, each with a name.
        let two = include_str!("../../../robots/amr_two_cameras.toml");
        let cfg = RobotConfig::parse(two)?;
        let cameras: Vec<&str> = cfg.cameras().iter().map(|c| c.name.as_str()).collect();
        let lidars: Vec<&str> = cfg.lidars().iter().map(|l| l.name.as_str()).collect();
        assert_eq!(
            (cameras, lidars),
            (vec!["front", "rear"], vec!["front", "back"])
        );
        assert_eq!(cfg.thermal().map(|t| t.name.as_str()), Some("front"));
        // The first is the one that a robot with only one would have.
        assert_eq!(cfg.camera().0.name, "front");
        assert_eq!(cfg.lidar().map(|l| l.name.as_str()), Some("front"));
        // It keeps the topic of [topics]; the others are in a namespace of
        // their name, or on their own.
        assert_eq!(
            cfg.sensor_topics(SensorKind::Camera),
            [
                named("front", "camera/image_raw"),
                named("rear", "rear/camera/image_raw"),
            ]
        );
        let lidars = cfg.sensor_topics(SensorKind::Lidar);
        let both = [named("front", "scan"), named("back", "scan_back")];
        assert_eq!(lidars, both);
        let all = cfg.sensors();
        let thermals = all.iter().filter(|s| s.kind == SensorKind::Thermal);
        assert_eq!(thermals.count(), 1);
        // A list of tables comes out of the file whole.
        let blind = RobotConfig::remove(two, "type.mobile", "camera")?;
        let cfg = RobotConfig::parse(&blind)?;
        assert!(cfg.cameras().is_empty());
        assert_eq!((cfg.lidars().len(), cfg.thermals().len()), (2, 1));
        Ok(())
    }

    #[test]
    fn several_of_a_kind_need_names_of_their_own() {
        let two = include_str!("../../../robots/amr_two_cameras.toml");
        let error = |text: &str| RobotConfig::parse(text).unwrap_err().to_string();
        let same = error(&two.replace("name = \"rear\"", "name = \"front\""));
        assert!(same.contains("two are called \"front\""), "{same}");
        let unnamed = error(&two.replace("name = \"rear\"", ""));
        assert!(unnamed.contains("type.mobile.camera: sensor 2 has no name"));
        let spaced = error(&two.replace("name = \"rear\"", "name = \"the rear\""));
        assert!(spaced.contains("may only have letters"), "{spaced}");
        // Each one's values are checked, and the message says which one.
        let flat = error(&two.replace("fov = 90.0", "fov = 0.0"));
        assert!(flat.contains("type.mobile.camera[\"rear\"].fov"), "{flat}");
    }

    #[test]
    fn a_sensor_that_is_not_connected_is_left_out() -> anyhow::Result<()> {
        let amr = include_str!("../../../robots/amr.toml");
        let off = amr.replace("noise = 0.01 }", "noise = 0.01, connected = false }");
        let cfg = RobotConfig::parse(&off)?;
        assert_eq!(cfg.lidars().len(), 1);
        assert!(cfg.lidar().is_none());
        assert!(cfg.sensor_topics(SensorKind::Lidar).is_empty());
        let listed = &cfg.sensors()[0];
        assert_eq!((listed.name.as_str(), listed.connected), ("lidar", false));
        // The next one that is connected takes its place.
        let two = include_str!("../../../robots/amr_two_cameras.toml");
        let front = "position = [0.36, 0.0, 0.30]";
        assert_eq!(two.matches(front).count(), 1);
        let off = two.replace(front, &format!("{front}\nconnected = false"));
        let cfg = RobotConfig::parse(&off)?;
        assert_eq!(cfg.camera().0.name, "rear");
        let cameras = cfg.sensor_topics(SensorKind::Camera);
        assert_eq!(cameras, [named("rear", "rear/camera/image_raw")]);
        Ok(())
    }

    #[test]
    fn values_that_span_lines_or_tables_can_be_changed() -> anyhow::Result<()> {
        let amr = include_str!("../../../robots/amr.toml");
        let ranges = "ranges = [\n  { kind = \"infrared\", position = [0.3, 0.0, 0.2] },\n  \
                      { kind = \"ultrasonic\", position = [-0.3, 0.0, 0.2], yaw = 180.0 },\n]";
        let two = amr.replace("[type.mobile]", &format!("[type.mobile]\n{ranges}"));
        assert_eq!(RobotConfig::parse(&two)?.ranges().len(), 2);
        let one = "[{ kind = \"infrared\", position = [0.3, 0.0, 0.2] }]";
        let changed = RobotConfig::change(&two, "type.mobile", "ranges", one)?;
        assert_eq!(RobotConfig::parse(&changed)?.ranges().len(), 1);
        assert!(!changed.contains("ultrasonic"));
        // The scanner as a table of its own.
        let table = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.3, 0.4]\nmass = 15.0\n\
                     max_speed = 1.0\nmax_accel = 1.0\nmax_turn = 1.0\n\
                     [type.legged.lidar]\nposition = [0.0, 0.0, 0.4]\nrays = 360\n\
                     min_range = 0.1\nrange = 8.0\n";
        let lidar = "{ position = [0.0, 0.0, 0.5], rays = 180, min_range = 0.1, range = 9.0 }";
        let changed = RobotConfig::change(table, "type.legged", "lidar", lidar)?;
        let cfg = RobotConfig::parse(&changed)?;
        assert_eq!(cfg.lidar().map(|l| l.rays), Some(180));
        Ok(())
    }

    #[test]
    fn wrong_values_are_named_with_their_section() {
        let amr = include_str!("../../../robots/amr.toml");
        let error = |key: &str, value: &str| {
            let text = RobotConfig::change(amr, "type.mobile", key, value);
            text.err().map(|e| e.to_string()).unwrap_or_default()
        };
        assert_eq!(
            error("max_speed", "-1.0"),
            "type.mobile.max_speed is -1; it must be more than 0"
        );
        let flat = "{ position = [0.3, 0.0, 0.3], fov = 0.0 }";
        assert!(error("camera", flat).contains("camera.fov"));
        let wide = "[{ kind = \"infrared\", position = [0.3, 0.0, 0.2], fov = 200.0 }]";
        assert!(error("ranges", wide).contains("sensor 1: fov is 200"));
        // A camera that scans becomes the scanner, which must reach past 0.2 m.
        let blind = RobotConfig::remove(amr, "type.mobile", "lidar").unwrap();
        let near = "{ position = [0.3, 0.0, 0.3], range = 0.1, scan = true }";
        let scans = RobotConfig::change(&blind, "type.mobile", "camera", near);
        assert!(scans.is_err());
    }

    #[test]
    fn a_camera_measures_depth_unless_told_not_to() -> anyhow::Result<()> {
        let amr = include_str!("../../../robots/amr.toml");
        let usual = "{ position = [0.3, 0.0, 0.3] }";
        let with = RobotConfig::change(amr, "type.mobile", "camera", usual)?;
        assert!(RobotConfig::parse(&with)?.camera().0.depth);
        let webcam = "{ position = [0.3, 0.0, 0.3], depth = false }";
        let with = RobotConfig::change(amr, "type.mobile", "camera", webcam)?;
        assert!(!RobotConfig::parse(&with)?.camera().0.depth);
        // Without depth it cannot serve as a scanner.
        let blind = RobotConfig::remove(amr, "type.mobile", "lidar")?;
        let scans = "{ position = [0.3, 0.0, 0.3], depth = false, scan = true }";
        let error = RobotConfig::change(&blind, "type.mobile", "camera", scans).unwrap_err();
        let error = format!("{error:#}");
        assert!(error.contains("camera.scan is true"), "{error}");
        Ok(())
    }

    #[test]
    fn a_3d_lidar_serves_as_the_scanner() -> anyhow::Result<()> {
        let amr = include_str!("../../../robots/amr.toml");
        let blind = RobotConfig::remove(amr, "type.mobile", "lidar")?;
        let top = "{ position = [0.0, 0.0, 0.4], rays = 900, range = 15.0 }";
        let with = RobotConfig::change(&blind, "type.mobile", "lidar_3d", top)?;
        let cfg = RobotConfig::parse(&with)?;
        let lidar = cfg.lidar().expect("the 3D lidar's scanner");
        assert_eq!(lidar.made_from, Some(SensorKind::Lidar3d));
        assert!(lidar.is_made() && lidar.spinning && lidar.fov == 360.0);
        assert_eq!((lidar.rays, lidar.range), (900, 15.0));
        assert_eq!(lidar.name, "lidar_3d");
        assert_eq!(lidar.position, [0.0, 0.0, 0.4]);
        // A depth camera told to scan goes before it, unless it is told too.
        let made = |text: &str| RobotConfig::parse(text).ok()?.lidar()?.made_from;
        let camera = "{ position = [0.3, 0.0, 0.3], scan = true }";
        let both = RobotConfig::change(&with, "type.mobile", "camera", camera)?;
        assert_eq!(made(&both), Some(SensorKind::Camera));
        let told = "{ position = [0.0, 0.0, 0.4], scan = true }";
        let both = RobotConfig::change(&both, "type.mobile", "lidar_3d", told)?;
        assert_eq!(made(&both), Some(SensorKind::Lidar3d));
        // Not connected, it does not serve; a scanner of the file's own does.
        let off = "{ position = [0.0, 0.0, 0.4], connected = false }";
        let off = RobotConfig::change(&blind, "type.mobile", "lidar_3d", off)?;
        assert!(RobotConfig::parse(&off)?.lidar().is_none());
        let own = RobotConfig::change(amr, "type.mobile", "lidar_3d", top)?;
        let own = RobotConfig::parse(&own)?;
        assert_eq!(own.lidars().len(), 1);
        assert!(own.lidar().is_some_and(|l| !l.is_made()));
        Ok(())
    }

    #[test]
    fn a_3d_lidar_may_look_only_forward() -> anyhow::Result<()> {
        let amr = include_str!("../../../robots/amr.toml");
        let blind = RobotConfig::remove(amr, "type.mobile", "lidar")?;
        // Without fov, all the way around, as before.
        let round = "{ position = [0.0, 0.0, 0.4] }";
        let round = RobotConfig::change(&blind, "type.mobile", "lidar_3d", round)?;
        let cfg = RobotConfig::parse(&round)?;
        assert_eq!(cfg.lidars_3d()[0].fov, 360.0);
        let ahead = "{ position = [0.0, 0.0, 0.4], fov = 70.4 }";
        let ahead = RobotConfig::change(&blind, "type.mobile", "lidar_3d", ahead)?;
        let cfg = RobotConfig::parse(&ahead)?;
        assert_eq!(cfg.lidars_3d()[0].fov, 70.4);
        // Its scanner looks as wide.
        assert!(cfg.lidar().is_some_and(|l| l.fov == 70.4));
        for wrong in ["0.5", "361.0", "nan"] {
            let bad = format!("{{ position = [0.0, 0.0, 0.4], fov = {wrong} }}");
            let bad = RobotConfig::change(&blind, "type.mobile", "lidar_3d", &bad);
            assert!(bad.is_err(), "fov = {wrong}");
        }
        Ok(())
    }

    #[test]
    fn a_drone_needs_a_cruise_height() {
        let drone = include_str!("../../../robots/quadcopter.toml");
        assert!(RobotConfig::parse(drone).is_ok());
        let low = RobotConfig::change(drone, "type.drone", "cruise_height", "0.0");
        assert!(low.is_err());
    }

    #[test]
    fn slowing_down_also_slows_walking_sideways() -> anyhow::Result<()> {
        let text = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.3, 0.4]\nmass = 15.0\n\
                    max_speed = 1.0\nmax_accel = 1.0\nmax_turn = 1.0\nmax_sideways = 0.6\n";
        let mut cfg = RobotConfig::parse(text)?;
        cfg.slow_down(0.5);
        let RobotKind::Legged(l) = &cfg.kind else {
            anyhow::bail!("not legged");
        };
        assert_eq!((l.max_speed, l.max_sideways), (0.5, 0.3));
        Ok(())
    }

    #[test]
    fn a_walking_robot_sits_down_by_its_own_drop() -> anyhow::Result<()> {
        let text = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.3, 0.4]\nmass = 15.0\n\
                    max_speed = 1.0\nmax_accel = 1.0\nmax_turn = 1.0\n";
        let drop = |text: &str| -> anyhow::Result<f64> {
            match RobotConfig::parse(text)?.kind {
                RobotKind::Legged(l) => Ok(l.sitting_drop()),
                _ => anyhow::bail!("not legged"),
            }
        };
        // 40% of its height, as in the simulation, unless its file says.
        assert!((drop(text)? - 0.16).abs() < 1e-9);
        assert_eq!(drop(&format!("{text}sit_drop = 0.1\n"))?, 0.1);
        assert!(drop(&format!("{text}sit_drop = 0.5\n")).is_err());
        assert!(drop(&format!("{text}sit_drop = -0.1\n")).is_err());
        Ok(())
    }

    #[test]
    fn table_headers_may_have_notes() -> anyhow::Result<()> {
        let amr = include_str!("../../../robots/amr.toml");
        let noted = amr.replace("[type.mobile]", "[type.mobile]   # the base");
        let faster = RobotConfig::change(&noted, "type.mobile", "max_speed", "1.5")?;
        assert_eq!(faster.matches("[type.mobile]").count(), 1);
        let blind = RobotConfig::remove(&noted, "type.mobile", "lidar")?;
        assert!(RobotConfig::parse(&blind)?.lidar().is_none());
        Ok(())
    }

    #[test]
    fn roles_follow_the_topics_unless_given() -> anyhow::Result<()> {
        let text = include_str!("../../../robots/amr.toml");
        let cfg = RobotConfig::parse(text)?;
        assert_eq!(cfg.position(), Position::App);
        assert_eq!(cfg.mapping(), Mapping::App);
        assert_eq!(cfg.driving(), Driving::App);
        let with_pose = Topics::change(text, "pose", "\"amcl_pose\"")?;
        let with_map = Topics::change(&with_pose, "map", "\"map\"")?;
        let cfg = RobotConfig::parse(&with_map)?;
        assert_eq!(cfg.position(), Position::Robot);
        assert_eq!(cfg.mapping(), Mapping::Robot);
        let nav2 = RobotConfig::change(&with_map, "roles", "driving", "\"nav2\"")?;
        let own = RobotConfig::change(&nav2, "roles", "position", "\"odometry\"")?;
        let cfg = RobotConfig::parse(&own)?;
        assert_eq!(cfg.driving(), Driving::Nav2);
        assert_eq!(cfg.position(), Position::Odometry);
        // The robot's map needs the robot's position.
        assert_eq!(cfg.mapping(), Mapping::App);
        // Any SLAM tells where the robot is in its tf.
        let tf = RobotConfig::change(&with_map, "roles", "position", "\"tf\"")?;
        let slam = RobotConfig::change(&tf, "roles", "slam", "\"slam_toolbox\"")?;
        let cfg = RobotConfig::parse(&slam)?;
        assert_eq!(cfg.mapping(), Mapping::Robot);
        assert_eq!(cfg.roles.slam, Slam::SlamToolbox);
        let walk = RobotConfig::change(&own, "roles", "driving", "\"walk\"");
        assert!(walk.is_err());
        Ok(())
    }

    /// The example of the robot file's documentation: a robot dog that
    /// carries an arm, with a camera on the arm's last link.
    const CARRIER: &str = r#"
name = "Dog with an arm"

[type.legged]
size = [0.70, 0.31, 0.40]
mass = 15.0
max_speed = 1.0
max_accel = 1.0
max_turn = 1.5

[type.legged.arm]
urdf = "d1.urdf"
tool_link = "Link6"
home = [0, 0, 0, 0, 0, 0]
speed = 0.5
mount = [0.15, 0.0, 0.40]
mount_yaw = 0.0

[[type.legged.camera]]
name = "gemini"
on = "Link6"
position = [0.05, 0.0, 0.03]
"#;

    #[test]
    fn a_robot_can_carry_an_arm_with_a_camera_on_it() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(CARRIER)?;
        let arm = cfg.carried_arm().context("no carried arm")?;
        assert_eq!((arm.tool_link.as_str(), arm.speed), ("Link6", 0.5));
        assert_eq!((arm.mount, arm.mount_yaw), ([0.15, 0.0, 0.40], 0.0));
        assert_eq!(arm.urdf, Path::new("d1.urdf"));
        assert!(cfg.arm().is_some());
        let camera = &cfg.cameras()[0];
        assert_eq!(camera.name, "gemini");
        assert_eq!(camera.on(), Some("Link6"));
        // An arm robot's arm is its own, not a carried one.
        let arm6 = RobotConfig::parse(include_str!("../../../robots/arm6.toml"))?;
        assert!(arm6.arm().is_some() && arm6.carried_arm().is_none());
        // Without `mount`, the arm sits at the middle of the floor below the
        // robot, unturned.
        let plain = CARRIER.replace("mount = [0.15, 0.0, 0.40]\nmount_yaw = 0.0\n", "");
        let arm = RobotConfig::parse(&plain)?.carried_arm().cloned();
        assert_eq!(arm.map(|a| (a.mount, a.mount_yaw)), Some(([0.0; 3], 0.0)));
        Ok(())
    }

    #[test]
    fn sensors_on_an_arm_need_one() {
        let error = |text: &str| match RobotConfig::parse(text) {
            Ok(_) => String::new(),
            Err(e) => format!("{e:#}"),
        };
        // The cameras of a carried arm go with the robot's own.
        let own = format!("{CARRIER}\n[type.legged.arm.camera]\nposition = [0.0, 0.0, 0.1]\n");
        let own = error(&own);
        assert!(own.contains("type.legged.arm.camera"), "{own}");
        let amr = include_str!("../../../robots/amr.toml");
        let camera = "[type.mobile.camera]\nposition = [0.3, 0.0, 0.3]\non = \"tool\"\n";
        let on = format!("{amr}\n{camera}");
        assert!(error(&on).contains("no arm"), "{}", error(&on));
        let empty = CARRIER.replace("on = \"Link6\"", "on = \"\"");
        assert!(error(&empty).contains("on is empty"), "{}", error(&empty));
        // A camera on the arm moves, so it cannot be the laser scanner.
        let scans = CARRIER.replace("on = \"Link6\"", "on = \"Link6\"\nscan = true");
        assert!(error(&scans).contains("scan is true"), "{}", error(&scans));
    }

    /// A second arm that the dog carries, as `more_arms`.
    fn with_left_arm(name: &str) -> String {
        format!(
            "{CARRIER}\n[[type.legged.more_arms]]\nname = \"{name}\"\nurdf = \"d1.urdf\"\n\
             tool_link = \"Link6\"\nhome = [0, 0, 0, 0, 0, 0]\nspeed = 0.5\n\
             mount = [0.0, 0.1, 0.40]\nmount_yaw = 90.0\n"
        )
    }

    #[test]
    fn a_robot_can_carry_more_arms_by_name() -> anyhow::Result<()> {
        let cfg = RobotConfig::parse(&with_left_arm("left"))?;
        assert_eq!(cfg.arm_names(), ["arm", "left"]);
        assert_eq!(cfg.arm_index("left"), Some(1));
        assert_eq!(cfg.more_arms()[0].mount_yaw, 90.0);
        let error = |text: &str| match RobotConfig::parse(text) {
            Ok(_) => String::new(),
            Err(e) => format!("{e:#}"),
        };
        for bad in ["", "arm", "le ft"] {
            let e = error(&with_left_arm(bad));
            assert!(e.contains("type.legged.more_arms"), "{bad:?}: {e}");
        }
        let left = with_left_arm("left");
        let twice = format!("{left}{}", &left[CARRIER.len()..]);
        assert!(
            error(&twice).contains("two are called"),
            "{}",
            error(&twice)
        );
        // A sensor on one of its links names it.
        let on = left.replace("on = \"Link6\"", "on = \"right/Link6\"");
        assert!(error(&on).contains("\"right\""), "{}", error(&on));
        let on = left.replace("on = \"Link6\"", "on = \"left/Link6\"");
        assert_eq!(error(&on), "");
        Ok(())
    }

    #[test]
    fn another_arms_topics_are_under_its_name_unless_given() -> anyhow::Result<()> {
        let left = with_left_arm("left");
        let cfg = RobotConfig::parse(&left)?;
        let arm = &cfg.more_arms()[0];
        assert_eq!(arm.topic_of("joint_states"), "left/joint_states");
        assert_eq!(arm.topic_of("gripper"), "left/gripper");
        let given = format!(
            "{left}\n[type.legged.more_arms.topics]\n\
             joint_trajectory = \"left_arm_controller/joint_trajectory\"\n"
        );
        let cfg = RobotConfig::parse(&given)?;
        let arm = &cfg.more_arms()[0];
        let moves = arm.topic_of("joint_trajectory");
        assert_eq!(moves, "left_arm_controller/joint_trajectory");
        assert_eq!(arm.topic_of("joint_states"), "left/joint_states");
        Ok(())
    }

    #[test]
    fn an_arm_can_be_moved_by_moveit() -> anyhow::Result<()> {
        let text = include_str!("../../../robots/arm6.toml");
        assert_eq!(RobotConfig::parse(text)?.motion(), Motion::App);
        let moveit = RobotConfig::change(text, "roles", "motion", "\"moveit\"")?;
        let group = RobotConfig::change(&moveit, "type.arm", "moveit_group", "\"arm\"")?;
        let cfg = RobotConfig::parse(&group)?;
        assert_eq!(cfg.motion(), Motion::MoveIt);
        let RobotKind::Arm(arm) = &cfg.kind else {
            anyhow::bail!("not an arm");
        };
        assert_eq!(arm.moveit_group, "arm");
        // Only arms have it.
        let amr = include_str!("../../../robots/amr.toml");
        let amr = RobotConfig::change(amr, "roles", "motion", "\"moveit\"")?;
        assert_eq!(RobotConfig::parse(&amr)?.motion(), Motion::App);
        Ok(())
    }

    #[test]
    fn navigation_methods_come_from_the_file() -> anyhow::Result<()> {
        let amr = include_str!("../../../robots/amr.toml");
        // Without the table, what the brain always did.
        let nav = RobotConfig::parse(amr)?.navigation;
        assert_eq!(nav, Navigation::default());
        assert_eq!(
            (nav.mapping, nav.localization, nav.planner),
            (MapMethod::Build, Localization::ScanMatching, Planner::AStar)
        );
        assert_eq!(
            (nav.driving, nav.arm_planner),
            (DriveMethod::Follow, ArmPlanner::RrtConnect)
        );
        assert!(nav.check_real().is_ok());
        let theta = RobotConfig::change(amr, "navigation", "planner", "\"theta-star\"")?;
        let both = RobotConfig::change(&theta, "navigation", "mapping", "\"none\"")?;
        let nav = RobotConfig::parse(&both)?.navigation;
        assert_eq!(
            (nav.planner, nav.mapping),
            (Planner::ThetaStar, MapMethod::NoMap)
        );
        assert_eq!(nav.localization, Localization::ScanMatching);
        // Every name reads back as itself.
        for m in Localization::ALL {
            let text = format!("\"{}\"", m.name());
            let file = RobotConfig::change(amr, "navigation", "localization", &text)?;
            assert_eq!(RobotConfig::parse(&file)?.navigation.localization, m);
        }
        for p in ArmPlanner::ALL {
            let text = format!("\"{}\"", p.name());
            let file = RobotConfig::change(amr, "navigation", "arm_planner", &text)?;
            assert_eq!(RobotConfig::parse(&file)?.navigation.arm_planner, p);
        }
        // Unknown names and keys are errors.
        let wrong = RobotConfig::change(amr, "navigation", "planner", "\"a_star\"");
        assert!(wrong.is_err());
        let typo = RobotConfig::change(amr, "navigation", "planer", "\"a-star\"");
        assert!(typo.is_err());
        // Only the simulation knows the true map and position.
        let known = RobotConfig::change(amr, "navigation", "mapping", "\"known\"")?;
        let known = RobotConfig::parse(&known)?.navigation;
        let error = known.check_real().unwrap_err();
        assert!(error.to_string().contains("only the simulation"));
        let perfect = RobotConfig::change(amr, "navigation", "localization", "\"perfect\"")?;
        let perfect = RobotConfig::parse(&perfect)?.navigation;
        assert!(perfect.check_real().is_err());
        Ok(())
    }
}
