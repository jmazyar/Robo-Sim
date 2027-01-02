//! The contract between a robot and its brain.
//!
//! Every message has the exact field layout of the ROS 2 message it is named
//! after and is encoded as CDR, the ROS 2 wire format. A robot that runs ROS 2
//! can therefore be driven through the standard Zenoh bridge, with no adapter.

pub mod clear;
mod config;
pub mod limits;
pub mod moveit;
mod tools;

pub use config::*;
pub use tools::*;

use byteorder::LittleEndian;
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Time {
    pub sec: i32,
    pub nanosec: u32,
}

impl Time {
    pub fn from_secs(t: f64) -> Self {
        let nanos = (t * 1e9).round() as i64;
        Self {
            sec: nanos.div_euclid(1_000_000_000) as i32,
            nanosec: nanos.rem_euclid(1_000_000_000) as u32,
        }
    }

    pub fn secs(self) -> f64 {
        self.sec as f64 + self.nanosec as f64 * 1e-9
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Header {
    pub stamp: Time,
    pub frame_id: String,
}

impl Header {
    pub fn new(t: f64, frame_id: &str) -> Self {
        Self {
            stamp: Time::from_secs(t),
            frame_id: frame_id.into(),
        }
    }
}

/// `geometry_msgs/Pose`. The orientation is a quaternion in x, y, z, w order.
/// In a goal, an all-zero orientation means "any orientation".
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Pose {
    pub position: [f64; 3],
    pub orientation: [f64; 4],
}

/// The orientation, x, y, z and w, of a turn by `yaw` radians about z.
pub fn yaw_rotation(yaw: f64) -> [f64; 4] {
    let half = yaw / 2.0;
    [0.0, 0.0, half.sin(), half.cos()]
}

impl Pose {
    pub fn at(position: [f64; 3]) -> Self {
        Self {
            position,
            orientation: [0.0; 4],
        }
    }

    /// At `position`, turned `yaw` radians about z.
    pub fn facing(position: [f64; 3], yaw: f64) -> Self {
        Self {
            position,
            orientation: yaw_rotation(yaw),
        }
    }

    pub fn has_orientation(&self) -> bool {
        self.orientation.iter().map(|c| c * c).sum::<f64>() > 0.5
    }

    pub fn yaw(&self) -> f64 {
        let [x, y, z, w] = self.orientation;
        (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
    }
}

/// `geometry_msgs/PoseStamped`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PoseStamped {
    pub header: Header,
    pub pose: Pose,
}

/// `geometry_msgs/PoseWithCovarianceStamped`: where a robot's own navigation
/// says it is on its map, such as `amcl_pose`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PoseWithCovarianceStamped {
    pub header: Header,
    pub pose: Pose,
    pub covariance: Covariance,
}

/// `geometry_msgs/Transform`: where a frame is in its parent. The rotation
/// is x, y, z, w.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Transform {
    pub translation: [f64; 3],
    pub rotation: [f64; 4],
}

/// `geometry_msgs/TransformStamped`: the header names the parent frame.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TransformStamped {
    pub header: Header,
    pub child_frame_id: String,
    pub transform: Transform,
}

/// `tf2_msgs/TFMessage`, as sent on `tf` and `tf_static`: where the robot's
/// parts are.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TfMessage {
    pub transforms: Vec<TransformStamped>,
}

/// `nav_msgs/Path`, such as the path that Nav2 plans.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct NavPath {
    pub header: Header,
    pub poses: Vec<PoseStamped>,
}

/// `action_msgs/GoalInfo`: one goal of an action, and when it was accepted.
/// Also what `_action/cancel_goal` takes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct GoalInfo {
    /// `unique_identifier_msgs/UUID`
    pub goal_id: [u8; 16],
    pub stamp: Time,
}

/// `action_msgs/GoalStatus`
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct GoalStatus {
    pub goal_info: GoalInfo,
    pub status: i8,
}

impl GoalStatus {
    pub const ACCEPTED: i8 = 1;
    pub const EXECUTING: i8 = 2;
    pub const CANCELING: i8 = 3;
    pub const SUCCEEDED: i8 = 4;
    pub const CANCELED: i8 = 5;
    pub const ABORTED: i8 = 6;
}

/// `action_msgs/GoalStatusArray`, which an action sends on `_action/status`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct GoalStatusArray {
    pub status_list: Vec<GoalStatus>,
}

/// A goal for Nav2's `NavigateToPose` action, as `_action/send_goal` takes
/// it: with its id in front.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct NavigateToPose {
    pub goal_id: [u8; 16],
    pub pose: PoseStamped,
    /// Empty: Nav2's own.
    pub behavior_tree: String,
}

/// What `_action/send_goal` answers.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct GoalAnswer {
    pub accepted: bool,
    pub stamp: Time,
}

/// `nav_msgs/MapMetaData`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MapMetaData {
    pub map_load_time: Time,
    /// The size of a cell, in metres.
    pub resolution: f32,
    pub width: u32,
    pub height: u32,
    /// Where the corner of cell (0, 0) is.
    pub origin: Pose,
}

/// `std_msgs/String`, such as the robot's description in URDF.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Text {
    pub data: String,
}

/// `audio_common_msgs/AudioData`: a piece of what a microphone hears, as
/// audio_capture sends it on `audio`. With `format:=wave`, 16-bit samples,
/// little endian, as `AudioInfo` tells.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct AudioData {
    pub data: Vec<u8>,
}

/// `audio_common_msgs/AudioInfo`: how audio_capture's sound is stored, on
/// `audio_info`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct AudioInfo {
    pub channels: u8,
    pub sample_rate: u32,
    /// Such as "S16LE".
    pub sample_format: String,
    pub bitrate: u32,
    /// "wave" or "mp3".
    pub coding_format: String,
}

/// `sound_play_msgs/SoundRequest`: what sound_play should play or say, on
/// `robotsound`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SoundRequest {
    pub sound: i8,
    pub command: i8,
    pub volume: f32,
    /// The text to say, or the file to play.
    pub arg: String,
    /// The voice, for text. Empty: the usual one.
    pub arg2: String,
}

impl SoundRequest {
    pub const SAY: i8 = -3;
    pub const PLAY_ONCE: i8 = 1;

    /// Says `text` once, at full volume, in the usual voice.
    pub fn say(text: &str) -> Self {
        Self {
            sound: Self::SAY,
            command: Self::PLAY_ONCE,
            volume: 1.0,
            arg: text.into(),
            arg2: String::new(),
        }
    }
}

/// `nav_msgs/OccupancyGrid`: a robot's own map, such as `map` from
/// slam_toolbox or Nav2's map_server. The cells go row by row from the
/// origin; -1 is unknown, 0 free and 100 certainly occupied.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct OccupancyGrid {
    pub header: Header,
    pub info: MapMetaData,
    pub data: Vec<i8>,
}

/// `sensor_msgs/Image`: a camera's picture, uncompressed.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Image {
    pub header: Header,
    pub height: u32,
    pub width: u32,
    /// How the pixels are stored, such as "rgb8", "bgr8" or "mono8".
    pub encoding: String,
    pub is_bigendian: u8,
    /// Bytes per row.
    pub step: u32,
    pub data: Vec<u8>,
}

/// `sensor_msgs/CompressedImage`: a camera's picture as image_transport
/// sends it on `.../compressed`, mostly as JPEG.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CompressedImage {
    pub header: Header,
    /// Such as "jpeg" or "bgr8; jpeg compressed bgr8".
    pub format: String,
    pub data: Vec<u8>,
}

/// `sensor_msgs/PointField`: where one value of every point is stored.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PointField {
    pub name: String,
    /// Bytes from the start of the point.
    pub offset: u32,
    /// 7 is a 32-bit float, 8 a 64-bit one.
    pub datatype: u8,
    pub count: u32,
}

/// `sensor_msgs/PointCloud2`: points measured in 3D, as 3D lidars and depth
/// cameras send them.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PointCloud2 {
    pub header: Header,
    pub height: u32,
    pub width: u32,
    pub fields: Vec<PointField>,
    pub is_bigendian: bool,
    /// Bytes per point.
    pub point_step: u32,
    /// Bytes per row.
    pub row_step: u32,
    pub data: Vec<u8>,
    pub is_dense: bool,
}

impl PointCloud2 {
    /// Points as x, y and z in 32-bit floats, in one row.
    pub fn from_points(header: Header, points: &[[f32; 3]]) -> Self {
        let field = |name: &str, offset| PointField {
            name: name.into(),
            offset,
            datatype: 7,
            count: 1,
        };
        let data = points.iter().flatten().flat_map(|v| v.to_le_bytes());
        Self {
            header,
            height: 1,
            width: points.len() as u32,
            fields: vec![field("x", 0), field("y", 4), field("z", 8)],
            is_bigendian: false,
            point_step: 12,
            row_step: 12 * points.len() as u32,
            data: data.collect(),
            is_dense: true,
        }
    }

    /// The x, y and z of every point that was measured, in the header's frame.
    pub fn points(&self) -> anyhow::Result<Vec<[f32; 3]>> {
        let mut at = [(0, 0); 3];
        for (slot, name) in at.iter_mut().zip(["x", "y", "z"]) {
            let field = self.fields.iter().find(|f| f.name == name);
            let field = field.ok_or_else(|| anyhow::anyhow!("the points have no {name}"))?;
            let size = match field.datatype {
                7 => 4,
                8 => 8,
                other => anyhow::bail!("points of type {other} cannot be read yet"),
            };
            *slot = (field.offset as usize, size);
        }
        let (width, height) = (self.width as usize, self.height as usize);
        let step = self.point_step as usize;
        let row = (self.row_step as usize).max(width * step);
        let end = at.iter().map(|(offset, size)| offset + size).max();
        anyhow::ensure!(
            step >= end.unwrap_or(0) && self.data.len() >= row * height,
            "the points are incomplete"
        );
        let big = self.is_bigendian;
        let read = |p: &[u8], (offset, size): (usize, usize)| {
            let b = &p[offset..offset + size];
            let eight = || b.try_into().unwrap_or([0; 8]);
            match (size, big) {
                (4, false) => f32::from_le_bytes([b[0], b[1], b[2], b[3]]),
                (4, true) => f32::from_be_bytes([b[0], b[1], b[2], b[3]]),
                (_, false) => f64::from_le_bytes(eight()) as f32,
                (_, true) => f64::from_be_bytes(eight()) as f32,
            }
        };
        let mut out = Vec::with_capacity(width * height);
        if step == 0 || row == 0 {
            return Ok(out);
        }
        for line in self.data.chunks(row).take(height) {
            for p in line[..width * step].chunks_exact(step) {
                let point = at.map(|field| read(p, field));
                // Where nothing was measured, robots send NaN or zero.
                if point.iter().all(|v| v.is_finite()) && point != [0.0; 3] {
                    out.push(point);
                }
            }
        }
        Ok(out)
    }
}

/// `geometry_msgs/Twist`, in the robot's own frame: x forward, y left, z up.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Twist {
    pub linear: [f64; 3],
    pub angular: [f64; 3],
}

/// `geometry_msgs/TwistStamped`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TwistStamped {
    pub header: Header,
    pub twist: Twist,
}

/// `geometry_msgs/Wrench`: a force in newtons and a torque in newton
/// metres, such as a wrist's force-torque sensor measures.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Wrench {
    pub force: [f64; 3],
    pub torque: [f64; 3],
}

/// `geometry_msgs/WrenchStamped`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct WrenchStamped {
    pub header: Header,
    pub wrench: Wrench,
}

impl Wrench {
    /// fx, fy, fz, tx, ty and tz.
    pub fn values(&self) -> [f64; 6] {
        let ([fx, fy, fz], [tx, ty, tz]) = (self.force, self.torque);
        [fx, fy, fz, tx, ty, tz]
    }
}

type Covariance = [[f64; 6]; 6];

/// `nav_msgs/Odometry`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Odometry {
    pub header: Header,
    pub child_frame_id: String,
    pub pose: Pose,
    pub pose_covariance: Covariance,
    pub twist: Twist,
    pub twist_covariance: Covariance,
}

/// `sensor_msgs/Imu`: how fast the robot turns and how it accelerates, in its
/// own frame. The acceleration includes gravity: 9.81 m/s² up while it stands
/// still. A first covariance of -1 means that the value is not measured.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Imu {
    pub header: Header,
    pub orientation: [f64; 4],
    pub orientation_covariance: [f64; 9],
    pub angular_velocity: [f64; 3],
    pub angular_velocity_covariance: [f64; 9],
    pub linear_acceleration: [f64; 3],
    pub linear_acceleration_covariance: [f64; 9],
}

/// `sensor_msgs/LaserScan`. A ray that hits nothing reads infinity.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LaserScan {
    pub header: Header,
    pub angle_min: f32,
    pub angle_max: f32,
    pub angle_increment: f32,
    pub time_increment: f32,
    pub scan_time: f32,
    pub range_min: f32,
    pub range_max: f32,
    pub ranges: Vec<f32>,
    pub intensities: Vec<f32>,
}

impl LaserScan {
    /// The points that were hit, in the frame of the sensor.
    pub fn hits(&self) -> impl Iterator<Item = [f64; 2]> + '_ {
        self.rays()
            .filter(|r| r.2)
            .map(|(a, r, _)| [r * a.cos(), r * a.sin()])
    }

    /// Angle, distance, and whether something was hit, for every valid ray.
    pub fn rays(&self) -> impl Iterator<Item = (f64, f64, bool)> + '_ {
        self.timed_rays()
            .map(|(_, angle, range, hit)| (angle, range, hit))
    }

    /// As `rays`, with when each ray was measured, in seconds after the stamp.
    /// A scanner that turns measures one ray after the other.
    pub fn timed_rays(&self) -> impl Iterator<Item = (f64, f64, f64, bool)> + '_ {
        self.ranges.iter().enumerate().filter_map(|(i, &r)| {
            let angle = (self.angle_min + i as f32 * self.angle_increment) as f64;
            let after = f64::from(self.time_increment) * i as f64;
            if r.is_nan() || r < self.range_min {
                None
            } else if r <= self.range_max {
                Some((after, angle, r as f64, true))
            } else {
                Some((after, angle, self.range_max as f64, false))
            }
        })
    }
}

/// `sensor_msgs/Range`: one distance, to the nearest thing in a cone. Nothing
/// within reach reads infinity.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Range {
    pub header: Header,
    /// 0 for ultrasound, 1 for infrared light.
    pub radiation_type: u8,
    pub field_of_view: f32,
    pub min_range: f32,
    pub max_range: f32,
    pub range: f32,
}

impl Range {
    pub const ULTRASOUND: u8 = 0;
    pub const INFRARED: u8 = 1;
}

/// `sensor_msgs/NavSatStatus`: whether satellite positioning has a fix, and
/// with which satellites.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct NavSatStatus {
    /// -1 without a fix, 0 with one, 1 and 2 with corrections.
    pub status: i8,
    /// Which systems: 1 GPS, 2 GLONASS, 4 BeiDou, 8 Galileo, added up.
    pub service: u16,
}

impl NavSatStatus {
    pub const NO_FIX: i8 = -1;
}

/// `sensor_msgs/NavSatFix`: where satellite positioning puts the robot, in
/// degrees, and its height in metres.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct NavSatFix {
    pub header: Header,
    pub status: NavSatStatus,
    pub latitude: f64,
    pub longitude: f64,
    pub altitude: f64,
    pub position_covariance: [f64; 9],
    pub position_covariance_type: u8,
}

/// `sensor_msgs/MagneticField`: the magnetic field in the sensor's frame, in
/// tesla: x ahead, y to the left, z up.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MagneticField {
    pub header: Header,
    pub magnetic_field: [f64; 3],
    pub magnetic_field_covariance: [f64; 9],
}

/// `sensor_msgs/FluidPressure`: the air's pressure, in pascals.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct FluidPressure {
    pub header: Header,
    pub fluid_pressure: f64,
    pub variance: f64,
}

/// `sensor_msgs/BatteryState`: how full a battery is, its voltage, and
/// whether it charges. Numbers that it does not measure are not a number.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct BatteryState {
    pub header: Header,
    pub voltage: f32,
    pub temperature: f32,
    pub current: f32,
    pub charge: f32,
    pub capacity: f32,
    pub design_capacity: f32,
    /// From 0 to 1.
    pub percentage: f32,
    pub power_supply_status: u8,
    pub power_supply_health: u8,
    pub power_supply_technology: u8,
    pub present: bool,
    pub cell_voltage: Vec<f32>,
    pub cell_temperature: Vec<f32>,
    pub location: String,
    pub serial_number: String,
}

impl BatteryState {
    pub const POWER_SUPPLY_STATUS_UNKNOWN: u8 = 0;
    pub const POWER_SUPPLY_STATUS_CHARGING: u8 = 1;
    pub const POWER_SUPPLY_STATUS_DISCHARGING: u8 = 2;
    pub const POWER_SUPPLY_STATUS_NOT_CHARGING: u8 = 3;
    pub const POWER_SUPPLY_STATUS_FULL: u8 = 4;
}

/// `std_msgs/Float64`, such as a heading in degrees.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Float64 {
    pub data: f64,
}

/// `std_msgs/Float32`, such as a light's brightness from 0 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Float32 {
    pub data: f32,
}

/// `std_msgs/Int32`, such as a gas sensor's reading as a whole number.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Int32 {
    pub data: i32,
}

/// `std_msgs/UInt8`, such as a light's brightness from 0 to 255.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct UInt8 {
    pub data: u8,
}

/// `std_msgs/MultiArrayDimension`: one dimension of a `MultiArrayLayout`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MultiArrayDimension {
    pub label: String,
    pub size: u32,
    pub stride: u32,
}

/// `std_msgs/MultiArrayLayout`: how the numbers of a multi-array are laid
/// out. Empty for a plain list.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MultiArrayLayout {
    pub dim: Vec<MultiArrayDimension>,
    pub data_offset: u32,
}

/// `std_msgs/Float64MultiArray`, such as a head's pan and tilt in radians
/// for a forward command controller.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Float64MultiArray {
    pub layout: MultiArrayLayout,
    pub data: Vec<f64>,
}

/// `std_msgs/Bool`, such as to switch a light on or off.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Bool {
    pub data: bool,
}

/// `std_msgs/ColorRGBA`: a colour, each part from 0 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ColorRgba {
    pub r: f32,
    pub g: f32,
    pub b: f32,
    pub a: f32,
}

/// `sensor_msgs/JointState`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct JointState {
    pub header: Header,
    pub name: Vec<String>,
    pub position: Vec<f64>,
    pub velocity: Vec<f64>,
    pub effort: Vec<f64>,
}

impl JointState {
    /// The positions of the joints called `names`, in that order. None if one
    /// is missing, or has no position. Robots may report their joints in any
    /// order, and more of them.
    pub fn positions_of<'a>(&self, names: impl IntoIterator<Item = &'a str>) -> Option<Vec<f64>> {
        let at = |name: &str| {
            let i = self.name.iter().position(|n| n == name)?;
            self.position.get(i).copied()
        };
        names.into_iter().map(at).collect()
    }
}

/// `trajectory_msgs/JointTrajectoryPoint`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct JointTrajectoryPoint {
    pub positions: Vec<f64>,
    pub velocities: Vec<f64>,
    pub accelerations: Vec<f64>,
    pub effort: Vec<f64>,
    pub time_from_start: Time,
}

/// `trajectory_msgs/JointTrajectory`
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct JointTrajectory {
    pub header: Header,
    pub joint_names: Vec<String>,
    pub points: Vec<JointTrajectoryPoint>,
}

/// Whatever the robot measured since the last time.
#[derive(Clone, Debug, Default)]
pub struct Sensors {
    pub odom: Option<Odometry>,
    /// Of the first connected 2D lidar, which the brain uses.
    pub scan: Option<LaserScan>,
    /// The other connected 2D lidars' newest scans, by name.
    pub scans: BTreeMap<String, LaserScan>,
    pub joints: Option<JointState>,
    /// Where the robot itself says it is on the map, if it knows. Better than
    /// `odom`, which drifts.
    pub located: Option<PoseStamped>,
    /// Whether the bumper is pressed, for robots that have one.
    pub bumper: Option<bool>,
    /// Turn rates and accelerations, for robots that have an IMU.
    pub imu: Option<Imu>,
    /// The connected range sensors' newest distances, in the order of the
    /// robot's file.
    pub ranges: Vec<Range>,
}

impl Sensors {
    /// Takes over everything that is in `new`.
    pub fn update(&mut self, new: Sensors) {
        self.odom = new.odom.or(self.odom.take());
        self.scan = new.scan.or(self.scan.take());
        self.scans.extend(new.scans);
        self.joints = new.joints.or(self.joints.take());
        self.located = new.located.or(self.located.take());
        self.bumper = new.bumper.or(self.bumper.take());
        self.imu = new.imu.or(self.imu.take());
        if !new.ranges.is_empty() {
            self.ranges = new.ranges;
        }
    }
}

/// What a robot can be told to do. The fast inner loops (motor current, wheel
/// speed, attitude) belong to the robot: on real hardware the vendor's
/// controller runs them, in simulation the simulator does.
#[derive(Clone, Debug, PartialEq)]
pub enum Command {
    Velocity(Twist),
    Trajectory(JointTrajectory),
    /// Turns an arm's tool on if true, off if false: closes a gripper or
    /// opens it, sucks or lets go, and so on.
    Gripper(bool),
    /// Fits an arm with another of the tools in its robot file.
    UseTool(ToolName),
}

/// One step of a mission.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Step {
    Go(Pose),
    /// An arm's tool goes there along a straight line. Other robots go there
    /// as with `Go`.
    Line(Pose),
    /// The tool of the arm with this name, one of a robot's arms beside its
    /// first, goes there along a straight line, while the robot stands
    /// still.
    LineOf(Words, Pose),
    /// Turns an arm's tool on if true, off if false: closes a gripper or
    /// opens it.
    Grip(bool),
    /// Fits an arm with another of its tools.
    UseTool(ToolName),
    /// Stands still for this many seconds.
    Wait(f64),
    /// Says these words through the app's speaker.
    Say(Words),
    /// Turns on the spot until its camera sees a thing with this name, such
    /// as "crate", or until it has turned a full circle.
    Find(Words),
    /// Goes to this many metres in front of the thing with this name that
    /// its camera sees, such as the one that a `Find` just found, and faces
    /// it.
    Approach(Words, f64),
    /// The robot's 3D model takes the body pose of this name, one of its
    /// skin's `poses`: its joints, such as a humanoid's arms and legs, go to
    /// the angles saved for it. Only the model moves: the robot's physics
    /// keeps its shape. A real robot is not moved by it.
    Body(Words),
    /// A walking robot sits down, and stays still until it stands up again.
    /// Other robots go on at once.
    Sit,
    /// A walking robot stands up again. A `Go` while it sits stands it up
    /// by itself first.
    Stand,
    /// The arm, the robot's own or the one that it carries, goes to the pose
    /// with this name: "home", or one of the arm's `poses`.
    Pose(Words),
    /// Takes a picture with these cameras now. The runner or the driver only
    /// reports it; the app takes and saves the pictures.
    Photo(Cameras),
}

impl Step {
    pub fn pose(&self) -> Option<&Pose> {
        match self {
            Step::Go(p) | Step::Line(p) | Step::LineOf(_, p) => Some(p),
            Step::Grip(_) | Step::UseTool(_) => None,
            Step::Wait(_) | Step::Say(_) | Step::Find(_) => None,
            Step::Approach(..) | Step::Body(_) => None,
            Step::Sit | Step::Stand | Step::Pose(_) | Step::Photo(_) => None,
        }
    }
}

/// Some of the robot's cameras: bit i is the i-th camera of
/// `RobotConfig::cameras()`. None at all means every connected camera.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Cameras(pub u32);

impl Cameras {
    /// The most cameras that can be told apart.
    pub const MAX: usize = 32;

    /// Every connected camera.
    pub fn all() -> Self {
        Self(0)
    }

    /// Whether it means every connected camera.
    pub fn is_all(self) -> bool {
        self.0 == 0
    }

    /// The cameras of `cfg` with these names. No names: every connected
    /// camera. An unknown name gives a reason that lists the cameras there
    /// are.
    pub fn of<'a>(
        names: impl IntoIterator<Item = &'a str>,
        cfg: &RobotConfig,
    ) -> Result<Self, String> {
        let all = cfg.cameras();
        let mut chosen = Self::all();
        for name in names {
            let Some(i) = all.iter().position(|c| c.name() == name) else {
                let known: Vec<&str> = all.iter().map(|c| c.name()).collect();
                if known.is_empty() {
                    return Err("This robot has no camera.".into());
                }
                let known = known.join(", ");
                return Err(format!("There is no camera '{name}', only {known}."));
            };
            chosen = chosen.with(i);
        }
        Ok(chosen)
    }

    /// These and the i-th camera too, if i is below `MAX`.
    pub fn with(self, i: usize) -> Self {
        if i < Self::MAX {
            Self(self.0 | (1 << i))
        } else {
            self
        }
    }

    /// Whether the i-th camera is one of them. Every camera is, for `all`.
    pub fn contains(self, i: usize) -> bool {
        self.is_all() || (i < Self::MAX && self.0 & (1 << i) != 0)
    }

    /// Where in `cfg.cameras()` the cameras are that take a picture: for
    /// `all`, every connected one.
    pub fn chosen(self, cfg: &RobotConfig) -> Vec<usize> {
        let mut taken = Vec::new();
        for (i, c) in cfg.cameras().iter().enumerate() {
            if self.contains(i) && (!self.is_all() || c.connected()) {
                taken.push(i);
            }
        }
        taken
    }
}

/// The CDR header for "plain CDR, little endian".
const CDR_LE: [u8; 4] = [0, 1, 0, 0];

pub fn encode<T: Serialize>(msg: &T) -> anyhow::Result<Vec<u8>> {
    let mut out = CDR_LE.to_vec();
    out.extend(cdr_encoding::to_vec::<T, LittleEndian>(msg)?);
    Ok(out)
}

pub fn decode<T: DeserializeOwned>(bytes: &[u8]) -> anyhow::Result<T> {
    anyhow::ensure!(
        bytes.len() > 4 && bytes[..2] == CDR_LE[..2],
        "not a little-endian CDR message"
    );
    Ok(cdr_encoding::from_bytes::<T, LittleEndian>(&bytes[4..])?.0)
}

/// Like `println!`, but goes on when nobody reads the output any more. A
/// program that drives a robot must not end because its log was closed.
#[macro_export]
macro_rules! say {
    ($($text:tt)*) => {{
        use std::io::Write;
        let _ = writeln!(std::io::stdout(), $($text)*);
    }};
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cameras_are_chosen_by_name() {
        let text = "name = \"Dog\"\n[type.legged]\nsize = [0.7, 0.3, 0.4]\nmass = 15.0\n\
                    max_speed = 1.5\nmax_accel = 1.0\nmax_turn = 1.5\n\
                    [[type.legged.camera]]\nname = \"front\"\nposition = [0.3, 0.0, 0.3]\n\
                    [[type.legged.camera]]\nname = \"back\"\nposition = [-0.3, 0.0, 0.3]\n";
        let cfg = RobotConfig::parse(text).unwrap();
        let back = Cameras::of(["back"], &cfg).unwrap();
        assert_eq!(back, Cameras(2));
        assert!(back.contains(1) && !back.contains(0));
        assert_eq!(back.chosen(&cfg), [1]);
        assert_eq!(Cameras::of([], &cfg), Ok(Cameras::all()));
        assert_eq!(Cameras::all().chosen(&cfg), [0, 1]);
        let wrong = Cameras::of(["side"], &cfg).unwrap_err();
        assert_eq!(wrong, "There is no camera 'side', only front, back.");
    }

    #[test]
    fn twist_is_byte_identical_to_ros() {
        let t = Twist {
            linear: [1.0, 0.0, 0.0],
            angular: [0.0, 0.0, -0.5],
        };
        let bytes = encode(&t).unwrap();
        assert_eq!(bytes.len(), 4 + 6 * 8);
        assert_eq!(bytes[4..12], 1.0f64.to_le_bytes());
        assert_eq!(bytes[44..52], (-0.5f64).to_le_bytes());
    }

    #[test]
    fn messages_survive_a_round_trip() {
        let odom = Odometry {
            header: Header::new(12.5, "odom"),
            child_frame_id: "base_link".into(),
            pose: Pose {
                position: [1.0, 2.0, 3.0],
                orientation: [0.0, 0.0, 0.0, 1.0],
            },
            ..Default::default()
        };
        assert_eq!(decode::<Odometry>(&encode(&odom).unwrap()).unwrap(), odom);
        let traj = JointTrajectory {
            joint_names: vec!["a".into(), "bcd".into()],
            points: vec![JointTrajectoryPoint {
                positions: vec![0.1, 0.2],
                time_from_start: Time::from_secs(1.25),
                ..Default::default()
            }],
            ..Default::default()
        };
        assert_eq!(
            decode::<JointTrajectory>(&encode(&traj).unwrap()).unwrap(),
            traj
        );
    }

    #[test]
    fn points_are_read_back() {
        let points = [[1.0, 2.0, 3.0], [-0.5, 0.0, 0.25], [0.0; 3]];
        let cloud = PointCloud2::from_points(Header::new(1.0, "lidar"), &points);
        let cloud = decode::<PointCloud2>(&encode(&cloud).unwrap()).unwrap();
        // The point at zero was not measured.
        assert_eq!(cloud.points().unwrap(), points[..2]);
        let mut doubles = cloud.clone();
        doubles.fields[2].datatype = 8;
        assert!(doubles.points().is_err());
        let mut short = cloud;
        short.data.pop();
        assert!(short.points().is_err());
    }

    #[test]
    fn a_sound_request_has_ros_layout() {
        let bytes = encode(&SoundRequest::say("hi")).unwrap();
        // sound, command, padding to 4, volume, then the text with its length
        // and the ending zero.
        assert_eq!(bytes[4..6], [-3i8 as u8, 1]);
        assert_eq!(bytes[8..12], 1.0f32.to_le_bytes());
        assert_eq!(bytes[12..16], 3u32.to_le_bytes());
        assert_eq!(&bytes[16..19], b"hi\0");
        let back = decode::<SoundRequest>(&bytes).unwrap();
        assert_eq!(back, SoundRequest::say("hi"));
    }

    #[test]
    fn plain_numbers_have_ros_layout() {
        let bytes = encode(&Float32 { data: 0.5 }).unwrap();
        assert_eq!(bytes[4..], 0.5f32.to_le_bytes());
        let bytes = encode(&Int32 { data: -7 }).unwrap();
        assert_eq!(bytes[4..], (-7i32).to_le_bytes());
        assert_eq!(encode(&UInt8 { data: 200 }).unwrap()[4..], [200]);
        let array = Float64MultiArray {
            data: vec![0.25, -1.0],
            ..Default::default()
        };
        let bytes = encode(&array).unwrap();
        // No dimensions, the offset, then the numbers' count and, at the
        // next multiple of 8, the numbers.
        assert_eq!(bytes[4..12], [0; 8]);
        assert_eq!(bytes[12..16], 2u32.to_le_bytes());
        assert_eq!(bytes[4 + 16..4 + 24], 0.25f64.to_le_bytes());
        assert_eq!(decode::<Float64MultiArray>(&bytes).unwrap(), array);
    }

    #[test]
    fn a_battery_state_survives_a_round_trip() {
        let battery = BatteryState {
            header: Header::new(1.0, "base_link"),
            voltage: 24.1,
            percentage: 0.8,
            power_supply_status: BatteryState::POWER_SUPPLY_STATUS_CHARGING,
            present: true,
            cell_voltage: vec![4.0; 6],
            location: "slot".into(),
            ..Default::default()
        };
        let bytes = encode(&battery).unwrap();
        assert_eq!(decode::<BatteryState>(&bytes).unwrap(), battery);
    }

    #[test]
    fn garbage_is_an_error_not_a_panic() {
        assert!(decode::<Odometry>(&[]).is_err());
        assert!(decode::<Odometry>(&[0, 1, 0, 0, 1, 2, 3]).is_err());
    }
}
