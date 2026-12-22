//! The robot description file (`robots/*.toml`). The brain and the simulator
//! read the same file, so they cannot disagree about the robot.

use anyhow::Context;
use serde::Deserialize;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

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
    #[serde(rename = "type")]
    pub kind: RobotKind,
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
    /// Without one, only obstacles from the scene file are avoided.
    pub lidar: Option<Lidar>,
    /// A camera, which also measures depth. Without one, the app shows what a
    /// camera at the front would see.
    pub camera: Option<Camera>,
    /// A lidar that measures in 3D. Without one, the app shows what one on
    /// top would see.
    pub lidar_3d: Option<Lidar3d>,
    /// Infrared, ultrasonic and time-of-flight sensors, which each measure
    /// one distance in a narrow cone.
    #[serde(default)]
    pub ranges: Vec<RangeSensor>,
    /// A thermal camera: people are warm, the rest is as warm as the room.
    #[serde(default)]
    pub thermal: Option<Camera>,
    /// Turn rates and accelerations, from an IMU whose axes are the robot's.
    /// The brain then takes the robot's turns from its gyro, not its wheels.
    #[serde(default)]
    pub imu: Option<Inertial>,
    /// Whether it has a bumper. It then finds obstacles by touching them.
    #[serde(default)]
    pub bumper: bool,
    #[serde(default)]
    pub skin: Skin,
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
    /// Without one, only obstacles from the scene file are avoided.
    pub lidar: Option<Lidar>,
    /// A camera, which also measures depth. Without one, the app shows what a
    /// camera at the front would see.
    pub camera: Option<Camera>,
    /// A lidar that measures in 3D. Without one, the app shows what one on
    /// top would see.
    pub lidar_3d: Option<Lidar3d>,
    /// Infrared, ultrasonic and time-of-flight sensors, which each measure
    /// one distance in a narrow cone.
    #[serde(default)]
    pub ranges: Vec<RangeSensor>,
    /// A thermal camera: people are warm, the rest is as warm as the room.
    #[serde(default)]
    pub thermal: Option<Camera>,
    /// Turn rates and accelerations, from an IMU whose axes are the robot's.
    /// The brain then takes the robot's turns from its gyro, not its wheels.
    #[serde(default)]
    pub imu: Option<Inertial>,
    #[serde(default)]
    pub skin: Skin,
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
    pub lidar: Option<Lidar>,
    /// A camera, which also measures depth. Without one, the app shows what a
    /// camera at the front would see.
    pub camera: Option<Camera>,
    /// A lidar that measures in 3D. Without one, the app shows what one on
    /// top would see.
    pub lidar_3d: Option<Lidar3d>,
    /// Infrared, ultrasonic and time-of-flight sensors, which each measure
    /// one distance in a narrow cone.
    #[serde(default)]
    pub ranges: Vec<RangeSensor>,
    /// A thermal camera: people are warm, the rest is as warm as the room.
    #[serde(default)]
    pub thermal: Option<Camera>,
    /// Turn rates and accelerations, from an IMU whose axes are the robot's.
    /// The brain then takes the robot's turns from its gyro, not its wheels.
    #[serde(default)]
    pub imu: Option<Inertial>,
    #[serde(default)]
    pub skin: Skin,
    #[serde(default)]
    pub gait: Gait,
}

impl Legged {
    pub fn radius(&self) -> f64 {
        self.size[0].hypot(self.size[1]) / 2.0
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
    /// Fraction of the URDF's joint speed limits to use.
    pub speed: f64,
    pub gripper: Option<Gripper>,
    /// The arm's planning group in MoveIt, for `motion = "moveit"`.
    #[serde(default = "moveit_group")]
    pub moveit_group: String,
    /// A camera that looks at the work, which also measures depth. Without
    /// one, the app shows what a camera behind the arm would see.
    pub camera: Option<Camera>,
}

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
}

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
        }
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
/// do, how far away everything is.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Camera {
    /// Where it sits on the robot, as for the lidar. Arm: from its base.
    pub position: [f64; 3],
    /// How far it looks down, in degrees.
    #[serde(default)]
    pub tilt: f64,
    /// How wide it sees, in degrees.
    #[serde(default = "Camera::default_fov")]
    pub fov: f64,
    /// Pixels across and down.
    #[serde(default = "Camera::default_size")]
    pub size: [usize; 2],
    /// The farthest it measures, in metres.
    #[serde(default = "Camera::default_range")]
    pub range: f64,
    /// Its depth also serves as a laser scanner, from its middle row, for a
    /// robot without one: as depthimage_to_laserscan makes one in ROS. The
    /// robot then avoids obstacles and draws maps with it.
    #[serde(default)]
    pub scan: bool,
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

    /// One at `position` that looks `tilt` degrees down, and is usual
    /// otherwise.
    pub fn at(position: [f64; 3], tilt: f64) -> Self {
        Self {
            position,
            tilt,
            fov: Self::default_fov(),
            size: Self::default_size(),
            range: Self::default_range(),
            scan: false,
        }
    }
}

/// A lidar that measures in 3D: laser lines above each other, each all the
/// way around.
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
            range: Self::default_range(),
            noise: Self::default_noise(),
            min_range: Self::default_min_range(),
        }
    }
}

impl RobotConfig {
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

    /// The robot's thermal camera, if it has one.
    pub fn thermal(&self) -> Option<&Camera> {
        match &self.kind {
            RobotKind::Mobile(m) => m.thermal.as_ref(),
            RobotKind::Drone(d) => d.thermal.as_ref(),
            RobotKind::Legged(l) => l.thermal.as_ref(),
            RobotKind::Arm(_) => None,
        }
    }

    pub fn lidar(&self) -> Option<&Lidar> {
        match &self.kind {
            RobotKind::Mobile(m) => m.lidar.as_ref(),
            RobotKind::Drone(d) => d.lidar.as_ref(),
            RobotKind::Legged(l) => l.lidar.as_ref(),
            RobotKind::Arm(_) => None,
        }
    }

    /// The robot's camera, and whether its file has one. Without one, it is
    /// at the front and looks a little down.
    pub fn camera(&self) -> (Camera, bool) {
        let (own, at, tilt) = match &self.kind {
            RobotKind::Mobile(m) => (&m.camera, [m.size[0] / 2.0, 0.0, m.size[2]], 10.0),
            RobotKind::Drone(d) => (&d.camera, [d.arm_length / 2.0, 0.0, -0.05], 20.0),
            RobotKind::Legged(l) => (&l.camera, [l.size[0] / 2.0, 0.0, l.size[2]], 10.0),
            RobotKind::Arm(a) => (&a.camera, [-0.6, 0.0, 1.0], 40.0),
        };
        match own {
            Some(camera) => (camera.clone(), true),
            None => (Camera::at(at, tilt), false),
        }
    }

    /// The robot's 3D lidar, and whether its file has one. Without one, it is
    /// on top. Arms have none.
    pub fn lidar_3d(&self) -> Option<(Lidar3d, bool)> {
        let (own, top) = match &self.kind {
            RobotKind::Mobile(m) => (&m.lidar_3d, m.size[2] + 0.1),
            RobotKind::Drone(d) => (&d.lidar_3d, 0.1),
            RobotKind::Legged(l) => (&l.lidar_3d, l.size[2] + 0.05),
            RobotKind::Arm(_) => return None,
        };
        Some(match own {
            Some(lidar) => (lidar.clone(), true),
            None => (Lidar3d::at([0.0, 0.0, top]), false),
        })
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
    /// else in it. `value` is TOML: names need quotes.
    pub fn change(text: &str, table: &str, key: &str, value: &str) -> anyhow::Result<String> {
        let mut lines: Vec<String> = text.lines().map(str::to_owned).collect();
        let line = format!("{key} = {value}");
        let head = format!("[{table}]");
        match lines.iter().position(|l| header(l) == head) {
            Some(head) => {
                let rest = &lines[head + 1..];
                let end = rest.iter().position(|l| l.trim_start().starts_with('['));
                let end = head + 1 + end.unwrap_or(rest.len());
                let is_it = |l: &String| l.split('=').next().is_some_and(|k| k.trim() == key);
                match (head + 1..end).find(|i| is_it(&lines[*i])) {
                    Some(i) => lines[i] = line,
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
        let mut out: Vec<&str> = Vec::new();
        let (head, own) = (format!("[{table}]"), format!("[{table}.{key}"));
        let (mut inside, mut skipping, mut open) = (false, false, 0i32);
        for line in text.lines() {
            let trimmed = line.trim();
            if open > 0 {
                open += depth(line);
                continue;
            }
            if trimmed.starts_with('[') {
                inside = header(line) == head;
                // `[table.key]` and `[table.key.more]`, but not `[table.keys]`.
                let rest = header(line).strip_prefix(&own);
                skipping = rest.is_some_and(|r| r.starts_with(']') || r.starts_with('.'));
            }
            if skipping {
                continue;
            }
            let is_it = line.split('=').next().is_some_and(|k| k.trim() == key);
            if inside && line.contains('=') && is_it {
                open = depth(line);
                continue;
            }
            out.push(line);
        }
        let text = out.join("\n") + "\n";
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
        if let RobotKind::Arm(arm) = &mut cfg.kind {
            arm.urdf = folder.join(&arm.urdf);
        }
        if let Some(model) = cfg.skin_mut().and_then(|s| s.model.as_mut()) {
            *model = folder.join(&*model);
        }
        Ok(cfg)
    }

    /// Reads a robot file's text. Paths in it stay as they are.
    pub fn parse(text: &str) -> anyhow::Result<Self> {
        let mut cfg: Self = toml::from_str(text)?;
        cfg.validate()?;
        // A depth camera that serves as a scanner is the robot's scanner.
        let (lidar, camera) = match &mut cfg.kind {
            RobotKind::Mobile(m) => (&mut m.lidar, &m.camera),
            RobotKind::Drone(d) => (&mut d.lidar, &d.camera),
            RobotKind::Legged(l) => (&mut l.lidar, &l.camera),
            RobotKind::Arm(_) => return Ok(cfg),
        };
        if lidar.is_none()
            && let Some(camera) = camera.as_ref().filter(|c| c.scan)
        {
            *lidar = Some(Lidar::from_camera(camera));
        }
        Ok(cfg)
    }

    fn validate(&self) -> anyhow::Result<()> {
        let positive = |what: &str, v: f64| {
            anyhow::ensure!(v.is_finite() && v > 0.0, "{what} must be greater than 0");
            Ok(())
        };
        let lidar = |l: &Option<Lidar>| {
            let Some(l) = l else { return Ok(()) };
            anyhow::ensure!(l.rays >= 8, "lidar.rays must be at least 8");
            anyhow::ensure!(l.noise >= 0.0, "lidar.noise must not be negative");
            let fov = l.fov > 0.0 && l.fov <= 360.0;
            anyhow::ensure!(fov, "lidar.fov must be greater than 0 and at most 360");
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
            RobotKind::Legged(l) => {
                for s in l.size {
                    positive("size", s)?;
                }
                positive("mass", l.mass)?;
                positive("max_speed", l.max_speed)?;
                positive("max_accel", l.max_accel)?;
                positive("max_turn", l.max_turn)?;
                lidar(&l.lidar)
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
            RobotKind::Legged(l) => {
                l.max_speed *= f;
                l.max_turn *= f;
            }
            RobotKind::Drone(d) => {
                d.max_speed *= f;
                d.max_climb *= f;
            }
            RobotKind::Arm(a) => a.speed *= f,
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
}
