//! Robots that only send: a lidar carried by hand, or a recording played
//! back. A program that the app runs, such as a Python helper, sends their
//! messages, and this turns them into what a real robot sends. They take no
//! commands: nothing moves, and STOP does no harm.

use crate::{Address, Frames, Picture, RobotLink, lock};
use nalgebra::{Isometry2, Matrix3, Point2, UnitComplex, Vector2, Vector3};
use robo_brain::GridMap;
use robo_msgs::{
    Command, CompressedImage, Header, Image, Imu, LaserScan, Odometry, Pose, Sensors, TfMessage,
    Transform, TransformStamped, Twist,
};
use serde::Deserialize;
use serde_json::Value;
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};

/// Where the messages come from: a program that the app runs.
pub trait Source: Send {
    /// The messages that came since the last call: each one's head, which
    /// has a `kind`, and the bytes after it. Never waits.
    fn take(&mut self) -> Vec<(Value, Vec<u8>)>;
    /// What went wrong, or that it stopped, if it did.
    fn problem(&self) -> Option<String>;
    /// Tells it something, such as to pause.
    fn tell(&mut self, order: &Value);
}

/// What sends.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// A 2D lidar that somebody carries: where it is comes from its scans
    /// alone.
    Carried,
    /// A recording of a robot, such as a ROS 2 bag.
    Recording,
}

/// How a recording plays.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Playing {
    /// Seconds from its start.
    pub at: f64,
    /// Its length in seconds.
    pub length: f64,
    pub paused: bool,
    /// 1 plays as fast as it was recorded.
    pub speed: f64,
    /// It came to its end and stopped there.
    pub ended: bool,
}

#[derive(Default)]
struct Control {
    orders: Vec<Value>,
    playing: Option<Playing>,
    /// What the program said last about itself, such as which lidar it found.
    said: Option<String>,
}

/// The app's side of a feed, while the robot's thread has the feed itself:
/// to tell it something, and to see how it goes.
#[derive(Clone, Default)]
pub struct FeedControl(Arc<Mutex<Control>>);

impl FeedControl {
    /// Passes `order` on to the program, such as `{"pause": true}`.
    pub fn tell(&self, order: Value) {
        lock(&self.0).orders.push(order);
    }

    pub fn playing(&self) -> Option<Playing> {
        lock(&self.0).playing
    }

    /// What the program said last about itself.
    pub fn said(&self) -> Option<String> {
        lock(&self.0).said.clone()
    }

    /// False once the connection that had the feed ended.
    pub fn alive(&self) -> bool {
        Arc::strong_count(&self.0) > 1
    }
}

/// How many points of a scan are laid over the map, at most.
const MATCHED: usize = 240;
/// Points farther than this from a wall of the map are something new.
const NEAR: f64 = 0.3;
/// Fewer points on walls than this say too little.
const FEWEST: usize = 25;
/// How exact one point is against the map, in metres.
const POINT_ERROR: f64 = 0.05;
/// How far a carried lidar may go and turn between two scans, beyond the
/// guess. It only decides where the scan says nothing.
const WALK: f64 = 0.15;
const TURN: f64 = 0.15;
/// A larger correction than this is more likely a mistake.
const JUMP: f64 = 0.4;
const SAID_LOST: &str = "The map lost track of the lidar. Go back slowly to where you were, and \
                         hold it still and level for a moment.";

/// Where a lidar that somebody carries is, from its scans alone: each scan
/// is laid over a map of the ones before.
struct Carried {
    map: GridMap,
    pose: Isometry2<f64>,
    /// How it moved from the scan before the last to the last, to guess the
    /// next.
    step: Isometry2<f64>,
    /// A scan was laid over the map once: from then on, one that does not
    /// fit is not drawn.
    found: bool,
    lost: bool,
}

impl Carried {
    fn new() -> Self {
        Self {
            map: GridMap::around([0.0, 0.0]),
            pose: Isometry2::identity(),
            step: Isometry2::identity(),
            found: false,
            lost: false,
        }
    }

    /// Where the lidar was when it measured `scan`, from where it started.
    fn locate(&mut self, scan: &LaserScan) -> Isometry2<f64> {
        let hits: Vec<Vector2<f64>> = (scan.timed_rays())
            .filter(|ray| ray.3)
            .map(|(_, a, r, _)| Vector2::new(r * a.cos(), r * a.sin()))
            .collect();
        let few: Vec<_> = (hits.iter())
            .step_by(hits.len() / MATCHED + 1)
            .copied()
            .collect();
        let guess = self.pose * self.step;
        match fit(&self.map, &few, guess) {
            Some(mut at) => {
                // Rounding makes rotations a little longer or shorter than 1,
                // and inverting one, which assumes that it is 1, makes that
                // worse with every scan, until points are drawn too far out.
                at.rotation.renormalize();
                self.step = self.pose.inverse() * at;
                self.step.rotation.renormalize();
                self.pose = at;
                self.found = true;
                self.lost = false;
            }
            None => {
                // It stands still until it fits again.
                self.step = Isometry2::identity();
                if self.found {
                    self.lost = true;
                    return self.pose;
                }
            }
        }
        let at = self.pose;
        self.map.begin_scan(f64::from(scan.angle_increment).abs());
        let from = at.translation.vector;
        for p in &hits {
            let end = at * Point2::from(*p);
            self.map.add_ray([from.x, from.y], [end.x, end.y], true);
        }
        at
    }
}

/// Lays `points`, in the lidar's frame, over the walls of `map`, starting
/// at `guess`. None if too few of them are on walls.
fn fit(map: &GridMap, points: &[Vector2<f64>], guess: Isometry2<f64>) -> Option<Isometry2<f64>> {
    let (walk, turn) = (1.0 / (WALK * WALK), 1.0 / (TURN * TURN));
    let prior = Vector3::new(walk, walk, turn);
    let mut at = guess;
    for _ in 0..10 {
        let off = guess.translation.vector - at.translation.vector;
        let turn = (at.rotation.inverse() * guess.rotation).angle();
        let mut a = Matrix3::from_diagonal(&prior);
        let mut b = prior.component_mul(&Vector3::new(off.x, off.y, turn));
        let mut used = 0;
        for p in points {
            let arm = at.rotation * p;
            let on_map = at.translation.vector + arm;
            let Some((wall, normal)) = map.surface(on_map) else {
                continue;
            };
            if (wall - on_map).norm() > NEAR {
                continue;
            }
            used += 1;
            let mut add = |n: Vector2<f64>, share: f64| {
                let error = n.dot(&(wall - on_map));
                // A few wrong matches must not pull it away.
                let doubt = 1.0 + (error / POINT_ERROR).powi(2);
                let weight = share / (POINT_ERROR * POINT_ERROR * doubt);
                let j = Vector3::new(n.x, n.y, n.y * arm.x - n.x * arm.y);
                a += weight * j * j.transpose();
                b += weight * error * j;
            };
            match normal {
                Some(n) => add(n, 1.0),
                // A pole or a corner holds in both directions, but less well.
                None => {
                    add(Vector2::x(), 0.3);
                    add(Vector2::y(), 0.3);
                }
            }
        }
        if used < FEWEST {
            return None;
        }
        let step = a.cholesky()?.solve(&b);
        at.translation.vector += step.xy();
        at.rotation *= UnitComplex::new(step.z);
        if step.norm() < 1e-4 {
            break;
        }
    }
    let moved = (at.translation.vector - guess.translation.vector).norm();
    let turned = (guess.rotation.inverse() * at.rotation).angle().abs();
    (moved < JUMP && turned < JUMP).then_some(at)
}

/// `scan`: one turn of a 2D lidar. In `ranges`, `null` is a ray that was not
/// measured, and a negative number one that hit nothing.
#[derive(Deserialize)]
struct ScanHead {
    #[serde(default)]
    t: f64,
    angle_min: f32,
    angle_increment: f32,
    #[serde(default)]
    time_increment: f32,
    #[serde(default)]
    scan_time: f32,
    #[serde(default)]
    range_min: f32,
    range_max: f32,
    ranges: Vec<Option<f32>>,
}

/// `odom`: where the robot thinks it is, and how fast it goes.
#[derive(Deserialize)]
struct OdomHead {
    #[serde(default)]
    t: f64,
    position: [f64; 3],
    orientation: [f64; 4],
    #[serde(default)]
    linear: [f64; 3],
    #[serde(default)]
    angular: [f64; 3],
    #[serde(default)]
    child: String,
}

/// `imu`: turn rates in rad/s, and accelerations in m/s² with gravity.
#[derive(Deserialize)]
struct ImuHead {
    #[serde(default)]
    t: f64,
    #[serde(default)]
    orientation: Option<[f64; 4]>,
    turn: [f64; 3],
    #[serde(default)]
    accel: [f64; 3],
}

/// One frame of `tf`: where `child` is in `parent`.
#[derive(Deserialize)]
struct Link {
    parent: String,
    child: String,
    translation: [f64; 3],
    rotation: [f64; 4],
}

#[derive(Deserialize)]
struct TfHead {
    #[serde(default)]
    t: f64,
    transforms: Vec<Link>,
}

/// `image` and `compressed`: a camera's picture, whose bytes follow.
#[derive(Deserialize)]
struct PictureHead {
    #[serde(default)]
    topic: String,
    #[serde(default)]
    width: u32,
    #[serde(default)]
    height: u32,
    #[serde(default)]
    encoding: String,
    #[serde(default)]
    step: u32,
    #[serde(default)]
    bigendian: bool,
    /// Of compressed pictures, such as "jpeg".
    #[serde(default)]
    format: String,
}

#[derive(Deserialize)]
struct ProgressHead {
    at: f64,
    length: f64,
    #[serde(default)]
    paused: bool,
    #[serde(default = "one")]
    speed: f64,
}

fn one() -> f64 {
    1.0
}

/// A picture that came, not decoded yet: only the newest of each camera is.
enum Raw {
    Image(Image),
    Compressed(CompressedImage),
}

impl Raw {
    fn decode(&self) -> anyhow::Result<Picture> {
        match self {
            Raw::Image(image) => Picture::from_image(image),
            Raw::Compressed(image) => Picture::from_compressed(image),
        }
    }

    fn is_depth(&self) -> bool {
        let Raw::Image(image) = self else {
            return false;
        };
        matches!(image.encoding.as_str(), "16UC1" | "32FC1")
    }
}

/// A robot that only sends, from what a `Source` gives.
pub struct Feed {
    kind: Kind,
    source: Mutex<Box<dyn Source>>,
    control: FeedControl,
    carried: Option<Carried>,
    frames: Frames,
    /// An odometry message came: then `tf` does not tell where it is.
    odom_heard: bool,
    /// The cameras by topic, in the order they first sent, and whether each
    /// measures depth; and the newest picture of each that was not shown yet.
    cameras: Vec<(String, bool)>,
    pictures: BTreeMap<String, Raw>,
    status: Option<String>,
}

impl Feed {
    pub fn new(kind: Kind, source: Box<dyn Source>) -> (Self, FeedControl) {
        let control = FeedControl::default();
        let feed = Self {
            kind,
            source: Mutex::new(source),
            control: control.clone(),
            carried: (kind == Kind::Carried).then(Carried::new),
            frames: Frames::default(),
            odom_heard: false,
            cameras: Vec::new(),
            pictures: BTreeMap::new(),
            status: None,
        };
        (feed, control)
    }

    /// Turns one message into sensor readings, added to `seen`.
    fn take_in(&mut self, head: &Value, data: Vec<u8>, seen: &mut Sensors) {
        let kind = head["kind"].as_str().unwrap_or_default();
        match kind {
            "scan" => {
                if let Ok(s) = ScanHead::deserialize(head) {
                    self.scan(s, seen);
                }
            }
            "odom" => {
                if let Ok(o) = OdomHead::deserialize(head) {
                    self.odom_heard = true;
                    seen.odom = Some(Odometry {
                        header: Header::new(o.t, "odom"),
                        child_frame_id: o.child,
                        pose: Pose {
                            position: o.position,
                            orientation: o.orientation,
                        },
                        twist: Twist {
                            linear: o.linear,
                            angular: o.angular,
                        },
                        ..Default::default()
                    });
                }
            }
            "imu" => {
                if let Ok(i) = ImuHead::deserialize(head) {
                    let mut imu = Imu {
                        header: Header::new(i.t, "imu"),
                        angular_velocity: i.turn,
                        linear_acceleration: i.accel,
                        ..Default::default()
                    };
                    match i.orientation {
                        Some(o) => imu.orientation = o,
                        None => imu.orientation_covariance[0] = -1.0,
                    }
                    seen.imu = Some(imu);
                }
            }
            "tf" => {
                if let Ok(tf) = TfHead::deserialize(head) {
                    self.tf(tf, seen);
                }
            }
            "image" | "compressed" => {
                if let Ok(p) = PictureHead::deserialize(head) {
                    self.picture(kind, p, data);
                }
            }
            "progress" => {
                if let Ok(p) = ProgressHead::deserialize(head) {
                    lock(&self.control.0).playing = Some(Playing {
                        at: p.at,
                        length: p.length,
                        paused: p.paused,
                        speed: p.speed,
                        ended: false,
                    });
                }
            }
            "ended" => {
                if let Some(playing) = &mut lock(&self.control.0).playing {
                    playing.ended = true;
                    playing.at = playing.length;
                }
            }
            "info" => {
                let text = head.get("text").and_then(Value::as_str);
                lock(&self.control.0).said = text.map(str::to_owned);
            }
            _ => {}
        }
    }

    fn scan(&mut self, s: ScanHead, seen: &mut Sensors) {
        let n = s.ranges.len().saturating_sub(1) as f32;
        let ranges = (s.ranges.into_iter())
            .map(|r| match r {
                None => f32::NAN,
                Some(r) if r < 0.0 => f32::INFINITY,
                Some(r) => r,
            })
            .collect();
        let scan = LaserScan {
            header: Header::new(s.t, "laser"),
            angle_min: s.angle_min,
            angle_max: s.angle_min + s.angle_increment * n,
            angle_increment: s.angle_increment,
            time_increment: s.time_increment,
            scan_time: s.scan_time,
            range_min: s.range_min,
            range_max: s.range_max,
            ranges,
            ..Default::default()
        };
        if let Some(carried) = &mut self.carried {
            // Where it is comes from the scan alone, at the scan's time.
            let at = carried.locate(&scan);
            let [x, y] = [at.translation.x, at.translation.y];
            seen.odom = Some(Odometry {
                header: Header::new(s.t, "odom"),
                child_frame_id: "base_link".into(),
                pose: Pose::facing([x, y, 0.0], at.rotation.angle()),
                ..Default::default()
            });
            self.status = carried.lost.then(|| SAID_LOST.to_owned());
        }
        seen.scan = Some(scan);
    }

    /// Takes the frames over, and without odometry, tells where the robot
    /// is from `odom` to its body.
    fn tf(&mut self, tf: TfHead, seen: &mut Sensors) {
        let transforms = (tf.transforms.into_iter())
            .map(|l| TransformStamped {
                header: Header::new(tf.t, &l.parent),
                child_frame_id: l.child,
                transform: Transform {
                    translation: l.translation,
                    rotation: l.rotation,
                },
            })
            .collect();
        self.frames.add(&TfMessage { transforms });
        if self.odom_heard || self.kind != Kind::Recording {
            return;
        }
        let base = self.frames.base("");
        let Some(place) = self.frames.place(base, "odom") else {
            return;
        };
        let [i, j, k, w] = [
            place.rotation.i,
            place.rotation.j,
            place.rotation.k,
            place.rotation.w,
        ];
        let p = place.translation.vector;
        seen.odom = Some(Odometry {
            header: Header::new(tf.t, "odom"),
            child_frame_id: base.to_owned(),
            pose: Pose {
                position: [p.x, p.y, p.z],
                orientation: [i, j, k, w],
            },
            ..Default::default()
        });
    }

    fn picture(&mut self, kind: &str, p: PictureHead, data: Vec<u8>) {
        let raw = if kind == "image" {
            Raw::Image(Image {
                height: p.height,
                width: p.width,
                encoding: p.encoding,
                is_bigendian: u8::from(p.bigendian),
                step: p.step,
                data,
                ..Default::default()
            })
        } else {
            Raw::Compressed(CompressedImage {
                format: p.format,
                data,
                ..Default::default()
            })
        };
        if !self.cameras.iter().any(|(t, _)| *t == p.topic) {
            self.cameras.push((p.topic.clone(), raw.is_depth()));
        }
        self.pictures.insert(p.topic, raw);
    }

    /// The first camera of this sort.
    fn first_topic(&self, depth: bool) -> Option<String> {
        let first = self.cameras.iter().find(|(_, d)| *d == depth);
        first.map(|(t, _)| t.clone())
    }

    /// The newest picture of the first camera of this sort, decoded.
    fn first(&mut self, depth: bool) -> Option<anyhow::Result<Picture>> {
        let topic = self.first_topic(depth)?;
        let raw = self.pictures.remove(&topic)?;
        Some(raw.decode())
    }
}

impl RobotLink for Feed {
    fn sensors(&mut self) -> Sensors {
        let orders = std::mem::take(&mut lock(&self.control.0).orders);
        let messages = {
            let mut source = lock(&self.source);
            for order in &orders {
                source.tell(order);
            }
            source.take()
        };
        let mut seen = Sensors::default();
        for (head, data) in messages {
            self.take_in(&head, data, &mut seen);
        }
        seen
    }

    /// Nothing moves: the commands are dropped.
    fn send(&mut self, _cmd: &Command) -> anyhow::Result<()> {
        Ok(())
    }

    fn camera(&mut self) -> Option<anyhow::Result<Picture>> {
        self.first(false)
    }

    fn depth(&mut self) -> Option<anyhow::Result<Picture>> {
        self.first(true)
    }

    fn other_cameras(&mut self) -> Vec<(String, anyhow::Result<Picture>)> {
        let first = self.first_topic(false);
        let others: Vec<String> = (self.cameras.iter())
            .filter(|(t, depth)| !depth && Some(t) != first.as_ref())
            .map(|(t, _)| t.clone())
            .collect();
        let mut out = Vec::new();
        for topic in others {
            if let Some(raw) = self.pictures.remove(&topic) {
                out.push((topic, raw.decode()));
            }
        }
        out
    }

    fn frames(&self) -> Option<Frames> {
        (!self.frames.is_empty()).then(|| self.frames.clone())
    }

    fn status(&self) -> Option<String> {
        let problem = lock(&self.source).problem();
        problem.or_else(|| self.status.clone())
    }
}

/// Feeds that wait for `connect`, by their addresses.
static WAITING: Mutex<Vec<(String, Feed)>> = Mutex::new(Vec::new());
static COUNT: AtomicU64 = AtomicU64::new(0);
/// How the addresses of waiting feeds begin.
const FEED: &str = "feed:";

/// Keeps `feed` until `connect` is called with the address returned, which
/// then connects to it whatever the robot file says.
pub fn offer(feed: Feed) -> Address {
    let name = format!("{FEED}{}", COUNT.fetch_add(1, Ordering::Relaxed));
    lock(&WAITING).push((name.clone(), feed));
    Address {
        connect: Some(name),
        ..Address::default()
    }
}

/// Drops the feed offered with `address`, if nothing connected to it.
pub fn withdraw(address: &Address) {
    drop(claim(address));
}

/// The feed offered with `address`, if there is one.
pub(crate) fn claim(address: &Address) -> Option<Feed> {
    let name = address.connect.as_deref()?;
    if !name.starts_with(FEED) {
        return None;
    }
    let mut waiting = lock(&WAITING);
    let i = waiting.iter().position(|(n, _)| n == name)?;
    Some(waiting.swap_remove(i).1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    use std::f64::consts::PI;

    /// Gives what the test put in, once.
    #[derive(Default)]
    struct Given(Vec<(Value, Vec<u8>)>, Vec<Value>);

    impl Source for Given {
        fn take(&mut self) -> Vec<(Value, Vec<u8>)> {
            std::mem::take(&mut self.0)
        }

        fn problem(&self) -> Option<String> {
            None
        }

        fn tell(&mut self, order: &Value) {
            self.1.push(order.clone());
        }
    }

    fn fed(kind: Kind, heads: Vec<Value>) -> (Feed, FeedControl) {
        let given = heads.into_iter().map(|h| (h, Vec::new())).collect();
        Feed::new(kind, Box::new(Given(given, Vec::new())))
    }

    /// How far a ray from `from`, heading `angle`, goes inside a room 6 m
    /// long and 4 m wide around 0, with a pillar at (1.5, 1).
    fn cast(from: [f64; 2], angle: f64) -> f64 {
        let (dx, dy) = (angle.cos(), angle.sin());
        let mut nearest = f64::INFINITY;
        for (wall, d, p) in [(3.0, dx, from[0]), (-3.0, dx, from[0])] {
            if d.abs() > 1e-9 && (wall - p) / d > 0.0 {
                nearest = nearest.min((wall - p) / d);
            }
        }
        for (wall, d, p) in [(2.0, dy, from[1]), (-2.0, dy, from[1])] {
            if d.abs() > 1e-9 && (wall - p) / d > 0.0 {
                nearest = nearest.min((wall - p) / d);
            }
        }
        // The pillar, a circle 0.2 m across.
        let (cx, cy) = (from[0] - 1.5, from[1] - 1.0);
        let b = cx * dx + cy * dy;
        let c = cx * cx + cy * cy - 0.01;
        let root = b * b - c;
        if root >= 0.0 && -b - root.sqrt() > 0.0 {
            nearest = nearest.min(-b - root.sqrt());
        }
        nearest
    }

    /// The message of one turn of a lidar at x, y and heading.
    fn turn(at: [f64; 3], t: f64) -> Value {
        let rays = 720;
        let step = 2.0 * PI / f64::from(rays);
        let ranges: Vec<f64> = (0..rays)
            .map(|i| {
                let angle = -PI + f64::from(i) * step;
                cast([at[0], at[1]], at[2] + angle)
            })
            .collect();
        json!({
            "kind": "scan",
            "t": t,
            "angle_min": -PI,
            "angle_increment": step,
            "range_min": 0.15,
            "range_max": 12.0,
            "ranges": ranges,
        })
    }

    #[test]
    fn a_carried_lidar_finds_its_way_from_its_scans() {
        let mut carried = Carried::new();
        let mut at: [f64; 3] = [-1.0, -0.5, 0.0];
        let mut found = Isometry2::identity();
        for i in 0..60 {
            if i >= 3 {
                // Walks slowly, and turns a little.
                at[0] += 0.03 * at[2].cos();
                at[1] += 0.03 * at[2].sin();
                at[2] += 0.015;
            }
            let head = turn(at, f64::from(i) * 0.1);
            let s = ScanHead::deserialize(&head).unwrap();
            let scan = LaserScan {
                angle_min: s.angle_min,
                angle_increment: s.angle_increment,
                range_min: s.range_min,
                range_max: s.range_max,
                ranges: s.ranges.iter().map(|r| r.unwrap_or(f32::NAN)).collect(),
                ..Default::default()
            };
            found = carried.locate(&scan);
        }
        // It counts from where it started.
        let start = Isometry2::new(Vector2::new(-1.0, -0.5), 0.0);
        let truth = Isometry2::new(Vector2::new(at[0], at[1]), at[2]);
        let off = start.inverse() * truth;
        let error = (found.translation.vector - off.translation.vector).norm();
        let turned = (found.rotation.inverse() * off.rotation).angle().abs();
        assert!(error < 0.1, "{error} m off: {found:?}, not {off:?}");
        assert!(turned < 0.05, "{turned} rad off");
        assert!(!carried.lost);
    }

    #[test]
    fn a_carried_lidar_sends_where_it_is_with_each_scan() {
        let heads = vec![turn([0.0, 0.0, 0.0], 1.5)];
        let (mut feed, _) = fed(Kind::Carried, heads);
        let seen = feed.sensors();
        let scan = seen.scan.unwrap();
        let odom = seen.odom.unwrap();
        // At the scan's time, so that the brain draws it from there.
        assert_eq!(odom.header.stamp, scan.header.stamp);
        assert_eq!(odom.pose.position, [0.0; 3]);
        assert_eq!(scan.ranges.len(), 720);
        // Nothing moves, and that is fine.
        assert!(feed.send(&Command::Velocity(Twist::default())).is_ok());
    }

    #[test]
    fn scans_tell_what_was_not_measured_and_what_hit_nothing() {
        let head = json!({
            "kind": "scan", "t": 2.0, "angle_min": -1.0, "angle_increment": 0.5,
            "range_min": 0.1, "range_max": 10.0, "ranges": [1.5, null, -1, 3.0, 4.0],
        });
        let (mut feed, _) = fed(Kind::Recording, vec![head]);
        let seen = feed.sensors();
        let scan = seen.scan.unwrap();
        assert_eq!(scan.ranges[0], 1.5);
        assert!(scan.ranges[1].is_nan());
        assert_eq!(scan.ranges[2], f32::INFINITY);
        assert_eq!(scan.angle_max, 1.0);
        assert_eq!(scan.header.stamp.secs(), 2.0);
        // A recording has no position of its own in its scans.
        assert!(seen.odom.is_none());
    }

    #[test]
    fn a_recording_sends_odometry_and_the_imu() {
        let heads = vec![
            json!({
                "kind": "odom", "t": 3.0, "position": [1.0, 2.0, 0.0],
                "orientation": [0.0, 0.0, 0.0, 1.0], "linear": [0.5, 0.0, 0.0],
                "child": "base_footprint",
            }),
            json!({"kind": "imu", "t": 3.0, "turn": [0.0, 0.0, 0.2]}),
            json!({"kind": "something new"}),
        ];
        let (mut feed, _) = fed(Kind::Recording, heads);
        let seen = feed.sensors();
        let odom = seen.odom.unwrap();
        assert_eq!(odom.pose.position, [1.0, 2.0, 0.0]);
        assert_eq!(odom.twist.linear[0], 0.5);
        assert_eq!(odom.child_frame_id, "base_footprint");
        let imu = seen.imu.unwrap();
        assert_eq!(imu.angular_velocity[2], 0.2);
        // Without an orientation, it says that it has none.
        assert_eq!(imu.orientation_covariance[0], -1.0);
    }

    #[test]
    fn without_odometry_tf_tells_where_the_robot_is() {
        let tf = json!({
            "kind": "tf", "t": 4.0, "transforms": [
                {"parent": "odom", "child": "base_link", "translation": [2.0, 1.0, 0.0],
                 "rotation": [0.0, 0.0, 0.0, 1.0]},
                {"parent": "base_link", "child": "laser", "translation": [0.1, 0.0, 0.2],
                 "rotation": [0.0, 0.0, 0.0, 1.0]},
            ],
        });
        let (mut feed, _) = fed(Kind::Recording, vec![tf.clone()]);
        let odom = feed.sensors().odom.unwrap();
        assert_eq!(odom.pose.position, [2.0, 1.0, 0.0]);
        assert!(feed.frames().is_some());
        // Once odometry came, it is what counts.
        let odom_head = json!({
            "kind": "odom", "t": 5.0, "position": [0.0, 0.0, 0.0],
            "orientation": [0.0, 0.0, 0.0, 1.0],
        });
        let (mut feed, _) = fed(Kind::Recording, vec![odom_head, tf]);
        let seen = feed.sensors();
        assert_eq!(seen.odom.unwrap().pose.position, [0.0; 3]);
    }

    #[test]
    fn the_app_sees_how_a_recording_plays_and_tells_it() {
        let heads = vec![
            json!({"kind": "info", "text": "Playing /scan and /odom."}),
            json!({"kind": "progress", "at": 5.0, "length": 60.0, "speed": 2.0}),
        ];
        let (mut feed, control) = fed(Kind::Recording, heads);
        control.tell(json!({"pause": true}));
        feed.sensors();
        let playing = control.playing().unwrap();
        assert_eq!(playing.at, 5.0);
        assert_eq!((playing.length, playing.speed), (60.0, 2.0));
        assert!(!playing.paused && !playing.ended);
        assert_eq!(control.said().as_deref(), Some("Playing /scan and /odom."));
        assert!(control.alive());
        drop(feed);
        assert!(!control.alive());
    }

    #[test]
    fn a_picture_waits_until_it_is_shown() {
        let head = json!({
            "kind": "image", "topic": "/camera", "width": 2, "height": 1,
            "encoding": "rgb8", "step": 6, "len": 6,
        });
        let pixels = vec![255, 0, 0, 0, 255, 0];
        let (mut feed, _) = Feed::new(
            Kind::Recording,
            Box::new(Given(vec![(head, pixels)], Vec::new())),
        );
        feed.sensors();
        let picture = feed.camera().unwrap().unwrap();
        assert_eq!((picture.width, picture.height), (2, 1));
        assert_eq!(&picture.rgba[..4], [255, 0, 0, 255]);
        assert!(feed.camera().is_none());
        assert!(feed.depth().is_none());
    }

    #[test]
    fn connect_finds_an_offered_feed_once() {
        let (feed, _) = fed(Kind::Carried, Vec::new());
        let address = offer(feed);
        assert!(claim(&address).is_some());
        assert!(claim(&address).is_none());
        let (feed, control) = fed(Kind::Carried, Vec::new());
        let address = offer(feed);
        withdraw(&address);
        assert!(!control.alive());
        assert!(claim(&Address::default()).is_none());
    }
}
