//! ROS 2 messages over Zenoh. The other end can be the simulator, a driver, or
//! a ROS 2 robot behind the Zenoh bridge.

use crate::arm::ArmPart;
use crate::devices::{Devices, Readings};
use crate::{
    Address, Answer, Audio, Cloud, Frames, Navigation, Offer, Picture, RobotLink, Traffic,
};
use anyhow::{Context, anyhow};
use robo_msgs::moveit::{MoveGroupGoal, MoveGroupResult, error_text};
use robo_msgs::{
    AudioData, AudioInfo, Command, CompressedImage, GoalAnswer, GoalInfo, GoalStatus,
    GoalStatusArray, Gripper, Header, Image, JointState, JointTrajectory, JointTrajectoryPoint,
    NavPath, OccupancyGrid, PointCloud2, PoseStamped, PoseWithCovarianceStamped, RobotConfig,
    RobotKind, SensorKind, Sensors, SoundRequest, Text, TfMessage, Time, Topics, TwistStamped,
    decode, encode,
};
use serde::{Deserialize, Serialize, de::DeserializeOwned};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use zenoh::qos::{CongestionControl, Priority};
use zenoh::query::{ConsolidationMode, ReplyKeyExpr};
use zenoh::sample::SampleKind;
use zenoh::{Session, Wait};

/// For each topic listened to: messages since `counted_at`, and when the last
/// one came.
type Heard = Arc<Mutex<BTreeMap<String, (u32, Option<Instant>)>>>;

pub(crate) struct Link {
    session: Session,
    namespace: String,
    heard: Heard,
    counted_at: Mutex<Instant>,
}

impl Drop for Link {
    /// Ends the connection explicitly, after what was sent last, such as the
    /// final stop: as `zenoh_answers` closes its session too.
    fn drop(&mut self) {
        let _ = self.session.close().wait();
    }
}

/// Keeps the newest message only: old measurements are worth nothing.
pub(crate) struct Latest<T>(Arc<Mutex<Option<T>>>);

impl<T> Latest<T> {
    pub fn take(&self) -> Option<T> {
        self.0.lock().ok()?.take()
    }

    /// One that nothing comes to.
    #[cfg(test)]
    pub fn empty() -> Self {
        Self(Arc::new(Mutex::new(None)))
    }
}

impl Link {
    /// With an address, it talks only to that robot, or to whoever connects
    /// where it listens: it does not look for others on the local network,
    /// so that with several robots, or another Zenoh router in the lab, one
    /// robot's commands and measurements cannot reach another. Without an
    /// address, it finds robots on the local network, and talks to every
    /// one it finds: then only the namespace tells them apart.
    pub fn open(address: &Address) -> anyhow::Result<Self> {
        let mut config = zenoh::Config::default();
        for (key, value) in settings(address) {
            config
                .insert_json5(key, &value)
                .map_err(|e| anyhow!("invalid address: {e}"))?;
        }
        let session = zenoh::open(config)
            .wait()
            .map_err(|e| anyhow!("{e}"))
            .context("cannot open the connection")?;
        Ok(Self {
            session,
            namespace: address.namespace.trim_matches('/').to_owned(),
            heard: Arc::new(Mutex::new(BTreeMap::new())),
            counted_at: Mutex::new(Instant::now()),
        })
    }

    /// Counts the messages of `topic` from now on: call what this returns
    /// for each. Parts of actions, and `tf_static`, which comes once, are
    /// not counted.
    fn count(&self, topic: &str) -> impl Fn() + Clone + Send + Sync + 'static {
        let topic = topic.trim_matches('/').to_owned();
        let heard = self.heard.clone();
        if !topic.contains("/_action/") && topic != "tf_static" {
            crate::lock(&heard).entry(topic.clone()).or_default();
        }
        move || {
            if let Some((count, last)) = crate::lock(&heard).get_mut(&topic) {
                *count += 1;
                *last = Some(Instant::now());
            }
        }
    }

    /// How the topics listened to arrive, since the last time.
    pub fn traffic(&self) -> Vec<Traffic> {
        let mut counted_at = crate::lock(&self.counted_at);
        let seconds = counted_at.elapsed().as_secs_f64().max(1e-3);
        *counted_at = Instant::now();
        let mut heard = crate::lock(&self.heard);
        let traffic = heard.iter_mut().map(|(topic, (count, last))| Traffic {
            topic: topic.clone(),
            rate: f64::from(std::mem::take(count)) / seconds,
            age: last.map(|at| at.elapsed().as_secs_f64()),
        });
        traffic.collect()
    }

    fn key(&self, topic: &str) -> String {
        let topic = topic.trim_matches('/');
        if self.namespace.is_empty() {
            topic.into()
        } else {
            format!("{}/{topic}", self.namespace)
        }
    }

    /// The key of a part of a ROS 2 action, such as its `send_goal`, as the
    /// Zenoh bridge names it.
    fn action(&self, action: &str, part: &str) -> String {
        let action = action.trim_matches('/');
        self.key(&format!("{action}/_action/{part}"))
    }

    /// `must_arrive` waits for a busy network instead of dropping the message.
    pub fn publish<T: Serialize>(
        &self,
        topic: &str,
        msg: &T,
        must_arrive: bool,
    ) -> anyhow::Result<()> {
        self.publish_bytes(topic, encode(msg)?, must_arrive)
    }

    /// Like `publish`, for a message that is encoded already.
    pub fn publish_bytes(
        &self,
        topic: &str,
        bytes: Vec<u8>,
        must_arrive: bool,
    ) -> anyhow::Result<()> {
        let control = if must_arrive {
            CongestionControl::Block
        } else {
            CongestionControl::Drop
        };
        self.session
            .put(self.key(topic), bytes)
            .congestion_control(control)
            .priority(Priority::RealTime)
            .wait()
            .map_err(|e| anyhow!("cannot send '{topic}': {e}"))
    }

    pub fn latest<T: DeserializeOwned + Send + 'static>(
        &self,
        topic: &str,
    ) -> anyhow::Result<Latest<T>> {
        self.latest_with(topic, |msg: T| msg)
    }

    /// Like `latest`, but keeps what `turn` makes of each message. It runs as
    /// the message arrives, on Zenoh's thread, so that slow work such as
    /// unpacking a picture does not hold up whoever takes it.
    pub fn latest_with<T: DeserializeOwned, U: Send + 'static>(
        &self,
        topic: &str,
        turn: impl Fn(T) -> U + Send + Sync + 'static,
    ) -> anyhow::Result<Latest<U>> {
        let slot = Arc::new(Mutex::new(None));
        let write = slot.clone();
        let arrived = self.count(topic);
        self.session
            .declare_subscriber(self.key(topic))
            .callback(move |sample| {
                // A message that does not parse counts as not received, so the
                // brain's sensor timeout stops the robot.
                if let Ok(msg) = decode::<T>(&sample.payload().to_bytes()) {
                    let msg = turn(msg);
                    if let Ok(mut slot) = write.lock() {
                        *slot = Some(msg);
                        arrived();
                    }
                }
            })
            .background()
            .wait()
            .map_err(|e| anyhow!("cannot listen to '{topic}': {e}"))?;
        Ok(Latest(slot))
    }

    /// Like `latest`, and also asks for the last message sent before, which
    /// ROS keeps for latecomers on topics such as `map`. The Zenoh bridge
    /// keeps it in a cache under `<topic>/@adv/`, and answers with the
    /// topic's own name, so replies on other names must be accepted.
    pub fn latest_kept<T: DeserializeOwned + Send + 'static>(
        &self,
        topic: &str,
    ) -> anyhow::Result<Latest<T>> {
        let latest = self.latest::<T>(topic)?;
        let write = latest.0.clone();
        let arrived = self.count(topic);
        self.session
            .get(format!("{}/@adv/**?_max=1", self.key(topic)))
            .consolidation(ConsolidationMode::None)
            .accept_replies(ReplyKeyExpr::Any)
            .callback(move |reply| {
                // A message that arrived by itself is as new or newer.
                if let Ok(sample) = reply.result()
                    && let Ok(msg) = decode::<T>(&sample.payload().to_bytes())
                    && let Ok(mut slot) = write.lock()
                    && slot.is_none()
                {
                    *slot = Some(msg);
                    arrived();
                }
            })
            .wait()
            .map_err(|e| anyhow!("cannot ask for '{topic}': {e}"))?;
        Ok(latest)
    }

    /// Calls `use_it` with every message, and with those that ROS keeps for
    /// latecomers, as on `tf_static`.
    pub fn each<T: DeserializeOwned + Send + 'static>(
        &self,
        topic: &str,
        use_it: impl Fn(T) + Clone + Send + Sync + 'static,
    ) -> anyhow::Result<()> {
        let first = use_it.clone();
        let arrived = self.count(topic);
        self.session
            .declare_subscriber(self.key(topic))
            .callback(move |sample| {
                if let Ok(msg) = decode::<T>(&sample.payload().to_bytes()) {
                    first(msg);
                    arrived();
                }
            })
            .background()
            .wait()
            .map_err(|e| anyhow!("cannot listen to '{topic}': {e}"))?;
        self.session
            .get(format!("{}/@adv/**", self.key(topic)))
            .consolidation(ConsolidationMode::None)
            .accept_replies(ReplyKeyExpr::Any)
            .callback(move |reply| {
                if let Ok(sample) = reply.result()
                    && let Ok(msg) = decode::<T>(&sample.payload().to_bytes())
                {
                    use_it(msg);
                }
            })
            .wait()
            .map_err(|e| anyhow!("cannot ask for '{topic}': {e}"))?;
        Ok(())
    }
}

/// Zenoh's settings for `address`, as keys and JSON5 values. Connecting only,
/// it is a client of the robot's bridge or router, and hears only what that
/// passes on. Listening, it stays a peer, as a client cannot listen. Either
/// way it does not look for others on the local network. Without an
/// address, it keeps Zenoh's own settings, which do.
fn settings(address: &Address) -> Vec<(&'static str, String)> {
    let mut settings = Vec::new();
    if let Some(to) = &address.connect {
        settings.push(("connect/endpoints", format!("[{to:?}]")));
    }
    if let Some(on) = &address.listen {
        settings.push(("listen/endpoints", format!("[{on:?}]")));
    }
    if address.connect.is_some() && address.listen.is_none() {
        settings.push(("mode", "\"client\"".to_owned()));
        // A robot that is not up yet is waited for, as a peer does.
        settings.push(("connect/exit_on_failure", "false".to_owned()));
    }
    if address.connect.is_some() || address.listen.is_some() {
        settings.push(("scouting/multicast/enabled", "false".to_owned()));
    }
    settings
}

/// `nav2_msgs/msg/SpeedLimit`: how fast Nav2 may drive, in m/s, or in
/// percent of its own limits.
#[derive(Serialize)]
struct SpeedLimit {
    header: Header,
    percentage: bool,
    speed_limit: f64,
}

/// Nav2's speed limit for `share` of its own limits, from 0 to 1, in
/// percent. At least 1 %, as 0 means no limit to Nav2.
fn speed_limit(share: f64) -> SpeedLimit {
    let share = if share.is_finite() { share } else { 0.0 };
    SpeedLimit {
        header: Header::new(now(), ""),
        percentage: true,
        speed_limit: (share * 100.0).clamp(1.0, 100.0),
    }
}

/// Listens to `topic` unless it is empty. With `kept`, also asks for the
/// message that ROS keeps for latecomers.
fn maybe<T: DeserializeOwned + Send + 'static>(
    link: &Link,
    topic: &str,
    kept: bool,
) -> anyhow::Result<Option<Latest<T>>> {
    Ok(match topic.trim() {
        "" => None,
        topic if kept => Some(link.latest_kept(topic)?),
        topic => Some(link.latest(topic)?),
    })
}

/// What the Zenoh bridge on the robot says about its topics.
struct Offers(Arc<Mutex<BTreeSet<Offer>>>);

impl Offers {
    fn listen(link: &Link) -> anyhow::Result<Self> {
        let all = Arc::new(Mutex::new(BTreeSet::new()));
        let write = all.clone();
        let space = match link.namespace.as_str() {
            "" => String::new(),
            name => format!("{name}/"),
        };
        link.session
            .liveliness()
            .declare_subscriber("@/*/@ros2_lv/**")
            .history(true)
            .callback(move |sample| {
                if let Some(mut offer) = offer(sample.key_expr().as_str())
                    && let Some(topic) = offer.topic.strip_prefix(&space)
                {
                    offer.topic = topic.to_owned();
                    let mut all = crate::lock(&write);
                    match sample.kind() {
                        SampleKind::Put => all.insert(offer),
                        SampleKind::Delete => all.remove(&offer),
                    };
                }
            })
            .background()
            .wait()
            .map_err(|e| anyhow!("cannot look for topics: {e}"))?;
        Ok(Self(all))
    }
}

/// What a ROS 2 robot tells about itself.
pub struct Description {
    /// Its shape and joints in URDF, from `robot_description`, if it sends it.
    pub urdf: Option<String>,
    /// Its topics.
    pub offers: Vec<Offer>,
}

impl Description {
    /// Whether the robot both drives and moves an arm, as a wheeled or
    /// walking robot that carries an arm does: it takes velocities and joint
    /// trajectories.
    pub fn carries_arm(&self) -> bool {
        let has = |kind| takes(&self.offers, kind);
        let drives = has("/Twist") || has("/TwistStamped");
        drives && has("/JointTrajectory")
    }
}

/// Whether the robot listens to messages of a kind, such as `/Twist`.
fn takes(offers: &[Offer], kind: &str) -> bool {
    offers.iter().any(|o| o.listens && o.kind.ends_with(kind))
}

/// Listens to a ROS 2 robot behind the Zenoh bridge for at most `wait`: for
/// its description, which robot_state_publisher sends once and ROS keeps for
/// latecomers, and for its topics.
pub fn describe(address: &Address, wait: Duration) -> anyhow::Result<Description> {
    let link = Link::open(address)?;
    let offers = Offers::listen(&link)?;
    let description = link.latest_kept::<Text>("robot_description")?;
    let start = Instant::now();
    let mut urdf = None;
    // The topics come in a moment after the connection is made.
    while start.elapsed() < wait && (urdf.is_none() || start.elapsed().as_secs_f64() < 2.0) {
        std::thread::sleep(Duration::from_millis(100));
        urdf = urdf.or_else(|| description.take().map(|t| t.data));
    }
    let offers = crate::lock(&offers.0).iter().cloned().collect();
    Ok(Description { urdf, offers })
}

/// Reads the bridge's `@/<id>/@ros2_lv/MP/<topic>/<type>/<settings>`, where
/// slashes inside a part are written as §. MP is sent by the robot, MS is
/// received.
fn offer(key: &str) -> Option<Offer> {
    let mut parts = key.split('/').skip(3);
    let listens = match parts.next()? {
        "MP" => false,
        "MS" => true,
        _ => return None,
    };
    let mut part = || Some(parts.next()?.replace('§', "/"));
    Some(Offer {
        topic: part()?,
        kind: part()?,
        listens,
    })
}

/// How long Nav2 or MoveIt has to take a goal, or to say why it gave up.
const ANSWER: Duration = Duration::from_secs(5);
/// Nav2 reports on a goal many times per second while it drives. After this
/// long without a word, it is not driving any more.
const NAV2_QUIET: Duration = Duration::from_secs(10);
const NAV2_STOPPED: &str = "Nav2 stopped reporting on the goal. Is it still running?";
const NO_NAV2: &str =
    "Nav2 did not take the goal. Is it running, and is the action's name right in the robot file?";
const NO_MOVEIT: &str = "MoveIt did not take the goal. Is move_group running, and is the action's name right in the robot file?";

/// Who takes the goals.
#[derive(Clone, Copy, PartialEq)]
enum Planner {
    Nav2,
    MoveIt,
}

impl Planner {
    fn name(self) -> &'static str {
        match self {
            Planner::Nav2 => "Nav2",
            Planner::MoveIt => "MoveIt",
        }
    }

    /// Why a goal was not taken.
    fn silent(self) -> &'static str {
        match self {
            Planner::Nav2 => NO_NAV2,
            Planner::MoveIt => NO_MOVEIT,
        }
    }
}

/// The goal sent to Nav2 or MoveIt last, and how it goes.
struct ActionGoal {
    planner: Planner,
    id: [u8; 16],
    sent_at: Instant,
    state: Navigation,
    /// When MoveIt was asked why it gave up.
    asked_at: Option<Instant>,
    /// When Nav2 last reported on the goal, if it did.
    reported_at: Option<Instant>,
}

/// The start of every action's feedback: which goal it is about.
#[derive(Deserialize)]
struct Feedback {
    goal_id: [u8; 16],
}

/// A new id for a goal: from the time, and a count for goals sent at once.
fn goal_id() -> [u8; 16] {
    static COUNT: AtomicU64 = AtomicU64::new(0);
    let since = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    let count = COUNT.fetch_add(1, Ordering::Relaxed);
    let mut id = [0; 16];
    id[..8].copy_from_slice(&(since.as_nanos() as u64).to_le_bytes());
    id[8..].copy_from_slice(&count.to_le_bytes());
    id
}

/// What an action's status means for the goal.
fn navigation_of(status: i8, planner: Planner) -> Option<Navigation> {
    let name = planner.name();
    Some(match status {
        GoalStatus::ACCEPTED | GoalStatus::EXECUTING | GoalStatus::CANCELING => Navigation::Moving,
        GoalStatus::SUCCEEDED => Navigation::Reached,
        GoalStatus::CANCELED => Navigation::Failed("The goal was cancelled.".into()),
        GoalStatus::ABORTED => Navigation::Failed(format!("{name} gave up on the goal.")),
        _ => return None,
    })
}

/// A camera's pictures, unpacked as they arrive.
struct Camera(Latest<anyhow::Result<Picture>>);

impl Camera {
    /// Listens to `topic` unless it is empty.
    fn listen(link: &Link, topic: &str) -> anyhow::Result<Option<Self>> {
        let unpack = |p: CompressedImage| Picture::from_compressed(&p);
        Ok(match topic.trim() {
            "" => None,
            // image_transport's name for compressed pictures.
            topic if topic.ends_with("compressed") => Some(Self(link.latest_with(topic, unpack)?)),
            topic => Some(Self(
                link.latest_with(topic, |p: Image| Picture::from_image(&p))?,
            )),
        })
    }

    /// The newest picture, if one arrived since the last call.
    fn take(&self) -> Option<anyhow::Result<Picture>> {
        self.0.take()
    }
}

/// A depth picture as it arrives: its header, and the picture unpacked.
type Depth = (Header, anyhow::Result<Picture>);

/// For each of several sensors of a kind, by name.
type Named<T> = Vec<(String, T)>;

/// The topic of the first of several sensors, which a robot with only one
/// of their kind has. Empty: none.
fn main_topic(named: &[(String, String)]) -> &str {
    named.first().map_or("", |(_, topic)| topic.as_str())
}

/// Listens to the topic of each sensor after the first, unless it is empty.
fn others<T>(
    named: &[(String, String)],
    listen: impl Fn(&str) -> anyhow::Result<Option<T>>,
) -> anyhow::Result<Named<T>> {
    let mut all = Vec::new();
    for (name, topic) in named.iter().skip(1) {
        if let Some(found) = listen(topic)? {
            all.push((name.clone(), found));
        }
    }
    Ok(all)
}

/// What is new of each sensor since the last time, by name.
fn taken<T, U>(all: &[(String, T)], take: impl Fn(&T) -> Option<U>) -> Vec<(String, U)> {
    let new = (all.iter()).filter_map(|(name, t)| Some((name.clone(), take(t)?)));
    new.collect()
}

/// A 3D lidar's scanner, as the robot file makes it, and the scans that the
/// app makes of the lidar's points.
type Scanner = (robo_msgs::Lidar, Latest<robo_msgs::LaserScan>);

/// Listens to the points of a 3D lidar or a depth camera on `topic`, unless
/// it is empty. With a scanner, it also makes a scan of each cloud for it,
/// as it arrives, as pointcloud_to_laserscan does.
fn points(
    link: &Link,
    topic: &str,
    scanner: Option<&Scanner>,
) -> anyhow::Result<Option<Latest<anyhow::Result<Cloud>>>> {
    let topic = topic.trim();
    if topic.is_empty() {
        return Ok(None);
    }
    let made = scanner.map(|(lidar, scans)| {
        let band = crate::camera::scan_band(lidar.position[2]);
        (lidar.clone(), band, scans.0.clone())
    });
    let turn = move |p: PointCloud2| {
        let cloud = Cloud::from_msg(&p);
        if let (Some((lidar, band, scans)), Ok(cloud)) = (&made, &cloud) {
            let scan = cloud.scan(lidar, *band, p.header.clone());
            *crate::lock(scans) = Some(scan);
        }
        cloud
    };
    Ok(Some(link.latest_with(topic, turn)?))
}

/// The time now, as ROS stamps messages.
fn now() -> f64 {
    let since = SystemTime::now().duration_since(UNIX_EPOCH);
    since.unwrap_or_default().as_secs_f64()
}

/// Where the robot's sound comes from (audio_common_msgs/AudioData): its
/// first microphone's `real` topic if that sends sound, or else `[topics]`
/// audio. Empty: no sound.
fn sound_topic(cfg: &RobotConfig) -> String {
    match cfg.wire_message("microphone", 0) {
        "audio_common_msgs/AudioData" => cfg.wire_topic("microphone", 0),
        _ => cfg.topics.audio.trim().to_owned(),
    }
}

/// Sound that is not taken after this many bytes is thrown away: about two
/// minutes at 16000 samples per second.
const MOST_HEARD: usize = 4_000_000;

/// The robot's microphone: what it sent and was not taken yet, and how its
/// sound is stored.
struct Microphone {
    heard: Arc<Mutex<Vec<u8>>>,
    info: Latest<AudioInfo>,
    rate: u32,
    channels: u8,
}

impl Microphone {
    /// Listens to audio_capture's sound on `topic`, and to its settings on
    /// `audio_info` next to it.
    fn listen(link: &Link, topic: &str) -> anyhow::Result<Self> {
        let heard = Arc::new(Mutex::new(Vec::new()));
        let write = heard.clone();
        link.each(topic, move |msg: AudioData| {
            let mut heard = crate::lock(&write);
            // Nobody takes it: old sound is worth nothing.
            if heard.len() > MOST_HEARD {
                heard.clear();
            }
            heard.extend_from_slice(crate::audio::wave_data(&msg.data));
        })?;
        let info = match topic.rsplit_once('/') {
            Some((space, _)) => format!("{space}/audio_info"),
            None => "audio_info".into(),
        };
        Ok(Self {
            heard,
            info: link.latest_kept(&info)?,
            rate: Audio::RATE,
            channels: 1,
        })
    }

    /// The whole samples that came since the last time.
    fn take(&mut self) -> Option<Audio> {
        if let Some(info) = self.info.take()
            && info.sample_rate > 0
        {
            (self.rate, self.channels) = (info.sample_rate, info.channels.max(1));
        }
        let frame = 2 * usize::from(self.channels);
        let mut heard = crate::lock(&self.heard);
        let whole = heard.len() / frame * frame;
        if whole == 0 {
            return None;
        }
        let bytes: Vec<u8> = heard.drain(..whole).collect();
        Some(Audio::from_s16le(&bytes, self.rate, self.channels))
    }
}

/// The brain's end of the connection.
pub struct ToRobot {
    link: Link,
    topics: Topics,
    odom: Latest<robo_msgs::Odometry>,
    /// The first connected 2D lidar's.
    scan: Option<Latest<robo_msgs::LaserScan>>,
    /// The arm's joints, moves and tools: an arm robot's, or the arm that a
    /// wheeled or walking robot carries. Without an arm, it only passes on
    /// the joints.
    arm: ArmPart,
    /// The other connected 2D lidars, by name.
    scans: Named<Latest<robo_msgs::LaserScan>>,
    /// Where the robot's own navigation says it is, if it says so.
    located: Option<Latest<PoseWithCovarianceStamped>>,
    /// For robots with an IMU in their file.
    imu: Option<Latest<robo_msgs::Imu>>,
    /// The robot's own map, if it has one and it is used.
    map: Option<Latest<OccupancyGrid>>,
    camera: Option<Camera>,
    depth: Option<Latest<Depth>>,
    /// For a depth camera that serves as the robot's scanner: the camera,
    /// and its scanner. The app makes the scans of the depth pictures until
    /// the robot sends scans itself.
    depth_scan: Option<(robo_msgs::Camera, robo_msgs::Lidar)>,
    scan_heard: bool,
    /// The depth picture that the last scan was made of, to be shown too.
    depth_taken: Option<anyhow::Result<Picture>>,
    thermal: Option<Camera>,
    cloud: Option<Latest<anyhow::Result<Cloud>>>,
    /// For a 3D lidar that serves as the robot's scanner: the scans that the
    /// app makes of its points, until the robot sends scans of its own.
    cloud_scan: Option<Latest<robo_msgs::LaserScan>>,
    /// The other connected cameras, thermal cameras and 3D lidars, by name.
    cameras: Named<Camera>,
    thermals: Named<Camera>,
    clouds: Named<Latest<anyhow::Result<Cloud>>>,
    microphone: Option<Microphone>,
    /// The range sensors' topics, and their newest readings.
    ranges: Vec<Option<Latest<robo_msgs::Range>>>,
    ranges_heard: Vec<robo_msgs::Range>,
    frames: Arc<Mutex<Frames>>,
    /// Nav2's global and local costmaps.
    costmaps: [Option<Latest<OccupancyGrid>>; 2],
    plan: Option<Latest<NavPath>>,
    action: Arc<Mutex<Option<ActionGoal>>>,
    nav2_status: Latest<GoalStatusArray>,
    nav2_feedback: Latest<Feedback>,
    /// For arms: MoveIt's, its planning group, and the speed to move at.
    moveit: Option<(Latest<GoalStatusArray>, String, f64)>,
    goal: Latest<PoseStamped>,
    offers: Offers,
    /// Satellite positioning, compass and barometer, and the lights and
    /// heads that the app may command.
    devices: Devices,
}

impl ToRobot {
    pub fn connect(cfg: &RobotConfig, address: &Address) -> anyhow::Result<Self> {
        let link = Link::open(address)?;
        let topics = cfg.topics.clone();
        let frames = Arc::new(Mutex::new(Frames::default()));
        // Of the connected sensors of each kind, by name: the first's topic
        // is the usual one of [topics].
        let scans = cfg.sensor_topics(SensorKind::Lidar);
        let cameras = cfg.sensor_topics(SensorKind::Camera);
        let thermals = cfg.sensor_topics(SensorKind::Thermal);
        let clouds = cfg.sensor_topics(SensorKind::Lidar3d);
        let ranges = cfg.sensor_topics(SensorKind::Range);
        // A 3D lidar that serves as the robot's scanner, and the topic of
        // its points.
        let lidar = cfg.lidar();
        let from_cloud = lidar.filter(|l| l.made_from == Some(SensorKind::Lidar3d));
        let cloud_scan: Option<Scanner> = from_cloud.map(|l| {
            let scans = Latest(Arc::new(Mutex::new(None)));
            (l.clone(), scans)
        });
        let scanned = from_cloud.and_then(|l| clouds.iter().find(|(name, _)| *name == l.name));
        let scanned = scanned.map_or("", |(_, topic)| topic.as_str());
        // A colour camera, such as a webcam, sends no depth.
        let depth_topic = match cfg.camera() {
            (camera, _) if camera.depth => topics.depth.trim().to_owned(),
            _ => String::new(),
        };
        // Otherwise, a depth camera may serve.
        let depth_scans = from_cloud.is_none() && !depth_topic.is_empty();
        let depth_scan = match cfg.camera() {
            (camera, true) if camera.scan && camera.depth && depth_scans => {
                let lidar = robo_msgs::Lidar::from_camera(&camera);
                Some((camera, lidar))
            }
            _ => None,
        };
        for topic in ["tf", "tf_static"] {
            let write = frames.clone();
            link.each(topic, move |msg: TfMessage| crate::lock(&write).add(&msg))?;
        }
        Ok(Self {
            odom: link.latest(&topics.odom)?,
            scan: maybe(&link, main_topic(&scans), false)?,
            arm: ArmPart::listen(&link, cfg)?,
            scans: others(&scans, |t| maybe(&link, t, false))?,
            located: maybe(&link, &topics.pose, false)?,
            imu: match cfg.imu() {
                Some(_) => maybe(&link, &topics.imu, false)?,
                None => None,
            },
            map: maybe(&link, &topics.map, true)?,
            camera: Camera::listen(&link, main_topic(&cameras))?,
            cameras: others(&cameras, |t| Camera::listen(&link, t))?,
            depth: match depth_topic.as_str() {
                "" => None,
                topic => {
                    let unpack = |p: Image| {
                        let picture = Picture::from_image(&p);
                        (p.header, picture)
                    };
                    Some(link.latest_with(topic, unpack)?)
                }
            },
            depth_scan,
            scan_heard: false,
            depth_taken: None,
            thermal: Camera::listen(&link, main_topic(&thermals))?,
            thermals: others(&thermals, |t| Camera::listen(&link, t))?,
            ranges: (ranges.iter())
                .map(|(_, topic)| maybe(&link, topic, false))
                .collect::<anyhow::Result<_>>()?,
            // Nothing is known until something is heard.
            ranges_heard: vec![robo_msgs::Range::default(); ranges.len()],
            cloud: {
                let main = main_topic(&clouds);
                let scanner = cloud_scan.as_ref().filter(|_| main == scanned);
                points(&link, main, scanner)?
            },
            clouds: others(&clouds, |t| {
                let scanner = cloud_scan.as_ref().filter(|_| t == scanned);
                points(&link, t, scanner)
            })?,
            cloud_scan: cloud_scan.map(|(_, scans)| scans),
            microphone: match sound_topic(cfg).as_str() {
                "" => None,
                topic => Some(Microphone::listen(&link, topic)?),
            },
            frames,
            costmaps: [
                maybe(&link, &topics.costmap, true)?,
                maybe(&link, &topics.local_costmap, true)?,
            ],
            plan: maybe(&link, &topics.plan, false)?,
            action: Arc::new(Mutex::new(None)),
            nav2_status: link.latest(&format!("{}/_action/status", topics.navigate))?,
            nav2_feedback: link.latest(&format!("{}/_action/feedback", topics.navigate))?,
            // Also for the arm that a wheeled or walking robot carries.
            moveit: match cfg.arm() {
                Some(a) => {
                    let status = link.latest(&format!("{}/_action/status", topics.move_group))?;
                    Some((status, a.moveit_group.clone(), a.speed))
                }
                None => None,
            },
            goal: link.latest(&topics.goal)?,
            offers: Offers::listen(&link)?,
            devices: Devices::listen(&link, cfg)?,
            link,
            topics,
        })
    }
}

impl ToRobot {
    fn action_name(&self, planner: Planner) -> &str {
        match planner {
            Planner::Nav2 => &self.topics.navigate,
            Planner::MoveIt => &self.topics.move_group,
        }
    }

    /// Sends a goal to an action, without waiting for the answer.
    fn send_goal(
        &self,
        planner: Planner,
        id: [u8; 16],
        msg: &impl Serialize,
    ) -> anyhow::Result<()> {
        *crate::lock(&self.action) = Some(ActionGoal {
            planner,
            id,
            sent_at: Instant::now(),
            state: Navigation::Sent,
            asked_at: None,
            reported_at: None,
        });
        let write = self.action.clone();
        let key = self.link.action(self.action_name(planner), "send_goal");
        self.link
            .session
            .get(key)
            .payload(encode(msg)?)
            .timeout(ANSWER)
            .callback(move |reply| {
                let bytes = reply.result().map(|s| s.payload().to_bytes());
                let answer = bytes.ok().and_then(|b| decode::<GoalAnswer>(&b).ok());
                let mut goal = crate::lock(&write);
                if let Some(goal) = goal.as_mut()
                    && goal.id == id
                    && goal.state == Navigation::Sent
                {
                    let name = planner.name();
                    goal.state = match answer {
                        Some(a) if a.accepted => Navigation::Moving,
                        Some(_) => Navigation::Failed(format!("{name} refused the goal.")),
                        None => Navigation::Failed(planner.silent().into()),
                    };
                }
            })
            .wait()
            .map_err(|e| anyhow!("cannot send the goal to {}: {e}", planner.name()))
    }

    /// Asks MoveIt why it gave up on goal `id`. The answer ends the goal.
    fn ask_why(&self, id: [u8; 16]) {
        let write = self.action.clone();
        let key = self.link.action(&self.topics.move_group, "get_result");
        if let Ok(payload) = encode(&id) {
            let _ = (self.link.session.get(key))
                .payload(payload)
                .timeout(ANSWER)
                .callback(move |reply| {
                    let mut goal = crate::lock(&write);
                    if let Ok(sample) = reply.result()
                        && let Ok(result) = decode::<MoveGroupResult>(&sample.payload().to_bytes())
                        && let Some(goal) = goal.as_mut()
                        && goal.id == id
                        && matches!(goal.state, Navigation::Sent | Navigation::Moving)
                    {
                        goal.state = Navigation::Failed(error_text(result.error_code));
                    }
                })
                .wait();
        }
    }
}

impl ToRobot {
    /// A laser scan of the newest depth picture, for a robot whose depth
    /// camera serves as its scanner, as depthimage_to_laserscan makes one.
    fn scan_from_depth(&mut self) -> Option<robo_msgs::LaserScan> {
        let (camera, lidar) = self.depth_scan.as_ref()?;
        let (at, picture) = self.depth.as_ref()?.take()?;
        let scan = picture.as_ref().ok().map(|p| p.scan(camera, lidar, at));
        self.depth_taken = Some(picture);
        scan
    }
}

impl RobotLink for ToRobot {
    fn sensors(&mut self) -> Sensors {
        let mut heard = false;
        for (latest, last) in self.ranges.iter().zip(&mut self.ranges_heard) {
            if let Some(new) = latest.as_ref().and_then(Latest::take) {
                *last = new;
                heard = true;
            }
        }
        let ranges = if heard {
            self.ranges_heard.clone()
        } else {
            Vec::new()
        };
        let mut scan = self.scan.as_ref().and_then(Latest::take);
        self.scan_heard |= scan.is_some();
        if scan.is_none() && !self.scan_heard {
            let made = self.cloud_scan.as_ref().and_then(Latest::take);
            scan = self.scan_from_depth().or(made);
        }
        Sensors {
            odom: self.odom.take(),
            scan,
            scans: taken(&self.scans, Latest::take).into_iter().collect(),
            joints: self.arm.joints(),
            located: (self.located.as_ref())
                .and_then(Latest::take)
                .map(|m| PoseStamped {
                    header: m.header,
                    pose: m.pose,
                }),
            // ROS has no common message for bumpers.
            bumper: None,
            imu: self.imu.as_ref().and_then(Latest::take),
            ranges,
        }
    }

    fn robot_map(&mut self) -> Option<OccupancyGrid> {
        self.map.as_ref().and_then(Latest::take)
    }

    fn camera(&mut self) -> Option<anyhow::Result<Picture>> {
        self.camera.as_ref()?.take()
    }

    fn depth(&mut self) -> Option<anyhow::Result<Picture>> {
        if self.depth_scan.is_some() && !self.scan_heard {
            return self.depth_taken.take();
        }
        let (_, picture) = self.depth.as_ref()?.take()?;
        Some(picture)
    }

    fn thermal(&mut self) -> Option<anyhow::Result<Picture>> {
        self.thermal.as_ref()?.take()
    }

    fn cloud(&mut self) -> Option<anyhow::Result<Cloud>> {
        self.cloud.as_ref()?.take()
    }

    fn other_cameras(&mut self) -> Vec<(String, anyhow::Result<Picture>)> {
        taken(&self.cameras, Camera::take)
    }

    fn other_thermals(&mut self) -> Vec<(String, anyhow::Result<Picture>)> {
        taken(&self.thermals, Camera::take)
    }

    fn other_clouds(&mut self) -> Vec<(String, anyhow::Result<Cloud>)> {
        taken(&self.clouds, Latest::take)
    }

    fn audio(&mut self) -> Option<Audio> {
        self.microphone.as_mut()?.take()
    }

    fn say(&mut self, text: &str) -> anyhow::Result<bool> {
        let topic = self.topics.speech.trim();
        if topic.is_empty() {
            return Ok(false);
        }
        self.link.publish(topic, &SoundRequest::say(text), true)?;
        Ok(true)
    }

    fn frames(&self) -> Option<Frames> {
        let frames = crate::lock(&self.frames);
        (!frames.is_empty()).then(|| frames.clone())
    }

    fn costmaps(&mut self) -> [Option<OccupancyGrid>; 2] {
        let [global, local] = &self.costmaps;
        [global, local].map(|c| c.as_ref().and_then(Latest::take))
    }

    fn plan(&mut self) -> Option<NavPath> {
        self.plan.as_ref().and_then(Latest::take)
    }

    fn set_pose(&mut self, pose: &PoseWithCovarianceStamped) -> anyhow::Result<()> {
        let mut pose = pose.clone();
        pose.header.stamp = Time::from_secs(now());
        self.link.publish("initialpose", &pose, true)
    }

    fn navigate(&mut self, goal: &PoseStamped) -> anyhow::Result<()> {
        let id = goal_id();
        let msg = robo_msgs::NavigateToPose {
            goal_id: id,
            pose: goal.clone(),
            behavior_tree: String::new(),
        };
        self.send_goal(Planner::Nav2, id, &msg)
    }

    fn move_arm(&mut self, joints: &JointState, straight: bool) -> anyhow::Result<()> {
        let (_, group, speed) = (self.moveit.as_ref()).context("only an arm can be moved")?;
        let id = goal_id();
        let msg = MoveGroupGoal::to_joints(id, group, joints, *speed, straight);
        self.send_goal(Planner::MoveIt, id, &msg)
    }

    fn navigation(&mut self) -> Option<Navigation> {
        let mut guard = crate::lock(&self.action);
        let goal = guard.as_mut()?;
        let statuses = match (goal.planner, &self.moveit) {
            (Planner::MoveIt, Some((status, ..))) => status.take(),
            _ => self.nav2_status.take(),
        };
        let found = (statuses.iter())
            .flat_map(|s| &s.status_list)
            .find(|s| s.goal_info.goal_id == goal.id);
        // Its status changes seldom; its feedback comes all the time.
        let fed = self.nav2_feedback.take();
        if goal.planner == Planner::Nav2 && fed.is_some_and(|f| f.goal_id == goal.id) {
            goal.reported_at = Some(Instant::now());
        }
        let mut ask = None;
        match found.map(|s| s.status) {
            // MoveIt tells why in the result.
            Some(GoalStatus::ABORTED) if goal.planner == Planner::MoveIt => {
                if goal.asked_at.is_none() {
                    goal.asked_at = Some(Instant::now());
                    ask = Some(goal.id);
                }
            }
            Some(status) => {
                if let Some(state) = navigation_of(status, goal.planner) {
                    goal.state = state;
                }
            }
            None => {}
        }
        let unanswered = match goal.state {
            Navigation::Sent => Some(goal.sent_at),
            Navigation::Moving => goal.asked_at,
            Navigation::Reached | Navigation::Failed(_) => None,
        };
        if unanswered.is_some_and(|at| at.elapsed() > ANSWER) {
            goal.state = match goal.asked_at {
                Some(_) => navigation_of(GoalStatus::ABORTED, goal.planner)?,
                None => Navigation::Failed(goal.planner.silent().into()),
            };
        }
        // Only once its feedback came: a bridge may not pass it on.
        if goal.state == Navigation::Moving
            && goal.reported_at.is_some_and(|at| at.elapsed() > NAV2_QUIET)
        {
            goal.state = Navigation::Failed(NAV2_STOPPED.into());
        }
        let state = goal.state.clone();
        // Its answer takes the lock.
        drop(guard);
        if let Some(id) = ask {
            self.ask_why(id);
        }
        Some(state)
    }

    fn limit_speed(&mut self, share: f64) -> anyhow::Result<()> {
        self.link.publish("speed_limit", &speed_limit(share), true)
    }

    fn cancel_navigation(&mut self) {
        let Some(goal) = crate::lock(&self.action).take() else {
            return;
        };
        if !matches!(goal.state, Navigation::Sent | Navigation::Moving) {
            return;
        }
        let info = GoalInfo {
            goal_id: goal.id,
            stamp: Time::default(),
        };
        let key = self
            .link
            .action(self.action_name(goal.planner), "cancel_goal");
        if let Ok(payload) = encode(&info) {
            // Nobody waits for the answer: the status tells.
            let _ = (self.link.session.get(key))
                .payload(payload)
                .timeout(ANSWER)
                .callback(|_| {})
                .wait();
        }
    }

    fn goal(&mut self) -> Option<PoseStamped> {
        self.goal.take()
    }

    fn status(&self) -> Option<String> {
        self.arm.status()
    }

    fn offers(&self) -> Vec<Offer> {
        crate::lock(&self.offers.0).iter().cloned().collect()
    }

    fn traffic(&self) -> Vec<Traffic> {
        self.link.traffic()
    }

    fn call(&mut self, service: &str, request: Vec<u8>, wait: Duration) -> anyhow::Result<Answer> {
        let (answer, answered) = std::sync::mpsc::channel();
        self.link
            .session
            .get(self.link.key(service))
            .payload(request)
            .timeout(wait)
            .callback(move |reply| {
                let bytes = match reply.result() {
                    Ok(sample) => Ok(sample.payload().to_bytes().to_vec()),
                    Err(_) => Err("the robot answered with an error".to_owned()),
                };
                // Only the first answer counts.
                let _ = answer.send(bytes);
            })
            .wait()
            .map_err(|e| anyhow!("cannot call '{service}': {e}"))?;
        Ok(answered)
    }

    fn send(&mut self, cmd: &Command) -> anyhow::Result<()> {
        match cmd {
            // A lost velocity is replaced 50 ms later; a late one is harmful.
            Command::Velocity(t) => self.velocity(t, false),
            // The arm's, also of the arm that a wheeled or walking robot
            // carries, on the same connection.
            _ => self.arm.send(&self.link, cmd),
        }
    }

    fn send_stop(&mut self) -> anyhow::Result<()> {
        // Nothing replaces the last one.
        self.velocity(&robo_msgs::Twist::default(), true)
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
        self.arm.send_to(&self.link, arm, cmd)
    }
}

impl ToRobot {
    /// Sends a velocity. `must_arrive` waits for a busy network instead of
    /// dropping it.
    fn velocity(&self, t: &robo_msgs::Twist, must_arrive: bool) -> anyhow::Result<()> {
        let topic = &self.topics.cmd_vel;
        if self.topics.cmd_vel_stamped {
            let header = Header::new(now(), "base_link");
            let msg = TwistStamped { header, twist: *t };
            self.link.publish(topic, &msg, must_arrive)
        } else {
            self.link.publish(topic, t, must_arrive)
        }
    }
}

/// A goal of control_msgs/action/GripperCommand, as `_action/send_goal`
/// takes it: with its id in front.
#[derive(Serialize)]
struct GripperGoal {
    goal_id: [u8; 16],
    /// control_msgs/GripperCommand
    position: f64,
    max_effort: f64,
}

/// Turns a tool on or off with a GripperCommand action, without waiting for
/// the answer.
pub(crate) fn grip_action(
    link: &Link,
    action: &str,
    tool: &robo_msgs::Tool,
    on: bool,
) -> anyhow::Result<()> {
    let Some(robo_msgs::ToolOutput::RosGripper {
        open,
        closed,
        effort,
        ..
    }) = &tool.output
    else {
        return Err(crate::cannot_switch(tool));
    };
    let msg = GripperGoal {
        goal_id: goal_id(),
        position: if on { *closed } else { *open },
        max_effort: *effort,
    };
    let key = link.action(action, "send_goal");
    link.session
        .get(key)
        .payload(encode(&msg)?)
        .timeout(ANSWER)
        .callback(|_| {})
        .wait()
        .map_err(|e| anyhow!("cannot send the goal to {action}: {e}"))
}

/// How a gripper is told to open or close in ROS: as a trajectory of its
/// finger joints, the way ros2_control's controllers take it.
pub(crate) fn grip_trajectory(g: &Gripper, close: bool) -> JointTrajectory {
    JointTrajectory {
        joint_names: g.joints.clone(),
        points: vec![JointTrajectoryPoint {
            positions: if close {
                g.closed.clone()
            } else {
                g.open.clone()
            },
            time_from_start: Time::from_secs(0.5),
            ..Default::default()
        }],
        ..Default::default()
    }
}

/// Whether a gripper trajectory closes it: its last point is nearer to closed.
fn closes(g: &Gripper, t: &JointTrajectory) -> Option<bool> {
    let last = t.points.last()?;
    let off = |to: &[f64]| -> f64 {
        (g.joints.iter().zip(to))
            .filter_map(|(name, v)| {
                let i = t.joint_names.iter().position(|n| n == name)?;
                Some((last.positions.get(i)? - v).abs())
            })
            .sum()
    };
    Some(off(&g.closed) < off(&g.open))
}

/// Velocities as they arrive: plain or stamped, as the robot file says.
enum Velocity {
    Plain(Latest<robo_msgs::Twist>),
    Stamped(Latest<TwistStamped>),
}

/// The robot's end of the connection: for the simulator and for drivers.
pub struct ToBrain {
    link: Link,
    topics: Topics,
    is_arm: bool,
    /// An arm robot, or one that carries an arm: it takes joint trajectories.
    has_arm: bool,
    velocity: Velocity,
    trajectory: Latest<robo_msgs::JointTrajectory>,
    gripper: Option<(Gripper, Latest<robo_msgs::JointTrajectory>)>,
    /// The topics of the connected 2D lidars and range sensors, by name.
    scans: Named<String>,
    ranges: Named<String>,
    /// The arms beside the first.
    more: Vec<MoreArm>,
}

/// One of the arms beside the first, at the robot's end of the connection.
struct MoreArm {
    /// "<name>/", before its joints' names.
    prefix: String,
    /// Where its joints go.
    joint_states: String,
    moves: Latest<JointTrajectory>,
    /// Its gripper, and the moves of its fingers.
    gripper: Option<(Gripper, Latest<JointTrajectory>)>,
}

impl MoreArm {
    /// Listens to its topics: under its name, unless its `topics` give
    /// others.
    fn listen(link: &Link, arm: &robo_msgs::Arm) -> anyhow::Result<Self> {
        let gripper = match &arm.gripper {
            Some(g) => Some((g.clone(), link.latest(&arm.topic_of("gripper"))?)),
            None => None,
        };
        Ok(Self {
            prefix: format!("{}/", arm.name.trim()),
            joint_states: arm.topic_of("joint_states"),
            moves: link.latest(&arm.topic_of("joint_trajectory"))?,
            gripper,
        })
    }
}

impl ToBrain {
    pub fn connect(cfg: &RobotConfig, address: &Address) -> anyhow::Result<Self> {
        let link = Link::open(address)?;
        let topics = cfg.topics.clone();
        Ok(Self {
            is_arm: matches!(cfg.kind, RobotKind::Arm(_)),
            has_arm: cfg.arm().is_some(),
            // Each command is read once, as the type that it is.
            velocity: if topics.cmd_vel_stamped {
                Velocity::Stamped(link.latest(&topics.cmd_vel)?)
            } else {
                Velocity::Plain(link.latest(&topics.cmd_vel)?)
            },
            trajectory: link.latest(&topics.joint_trajectory)?,
            gripper: match cfg.arm().and_then(|a| a.gripper.as_ref()) {
                Some(g) => Some((g.clone(), link.latest(&topics.gripper)?)),
                None => None,
            },
            scans: cfg.sensor_topics(SensorKind::Lidar),
            ranges: cfg.sensor_topics(SensorKind::Range),
            more: (cfg.more_arms().iter())
                .map(|a| MoreArm::listen(&link, a))
                .collect::<anyhow::Result<_>>()?,
            link,
            topics,
        })
    }

    pub fn send(&self, sensors: &Sensors) -> anyhow::Result<()> {
        if let Some(m) = &sensors.odom {
            self.link.publish(&self.topics.odom, m, false)?;
        }
        if let Some(m) = &sensors.scan {
            self.link.publish(main_topic(&self.scans), m, false)?;
        }
        for (name, m) in &sensors.scans {
            let named = self.scans.iter().find(|(n, _)| n == name);
            if let Some((_, topic)) = named.filter(|(_, topic)| !topic.is_empty()) {
                self.link.publish(topic, m, false)?;
            }
        }
        if let Some(m) = &sensors.joints {
            self.joints(m)?;
        }
        if let Some(m) = &sensors.imu
            && !self.topics.imu.trim().is_empty()
        {
            self.link.publish(self.topics.imu.trim(), m, false)?;
        }
        for (m, (_, topic)) in sensors.ranges.iter().zip(&self.ranges) {
            if !topic.is_empty() {
                self.link.publish(topic, m, false)?;
            }
        }
        Ok(())
    }

    pub fn command(&self) -> Option<Command> {
        if let Some((g, grip)) = &self.gripper
            && let Some(close) = grip.take().and_then(|t| closes(g, &t))
        {
            return Some(Command::Gripper(close));
        }
        // One command at a time: a robot that carries an arm gets its
        // velocity at the next call.
        if self.has_arm
            && let Some(t) = self.trajectory.take()
        {
            return Some(Command::Trajectory(t));
        }
        // The other arms' joints go by their names.
        for arm in &self.more {
            if let Some(mut t) = arm.moves.take() {
                for name in &mut t.joint_names {
                    name.insert_str(0, &arm.prefix);
                }
                return Some(Command::Trajectory(t));
            }
        }
        if self.is_arm {
            return None;
        }
        match &self.velocity {
            Velocity::Plain(plain) => plain.take().map(Command::Velocity),
            Velocity::Stamped(stamped) => stamped.take().map(|m| Command::Velocity(m.twist)),
        }
    }

    /// A command for the gripper of one of the arms beside the first, which
    /// came on that arm's gripper topic: the arm's number among the robot's
    /// arms, the first being 0, and whether it is to close. `command` gives
    /// the first arm's.
    pub fn other_arm_tool(&self) -> Option<(usize, bool)> {
        self.more.iter().enumerate().find_map(|(k, arm)| {
            let (g, grip) = arm.gripper.as_ref()?;
            let close = grip.take().and_then(|t| closes(g, &t))?;
            Some((k + 1, close))
        })
    }
}

impl ToBrain {
    /// Sends the arms' joints: each arm's on its own topic, those beside
    /// the first under their names, with the names that their drivers give
    /// them.
    fn joints(&self, m: &JointState) -> anyhow::Result<()> {
        if self.more.is_empty() {
            return self.link.publish(&self.topics.joint_states, m, false);
        }
        let others = |n: &str| self.more.iter().any(|a| n.starts_with(a.prefix.as_str()));
        let first = part_of(m, |n| (!others(n)).then_some(n));
        self.link
            .publish(&self.topics.joint_states, &first, false)?;
        for arm in &self.more {
            let own = part_of(m, |n| n.strip_prefix(arm.prefix.as_str()));
            if !own.name.is_empty() {
                self.link.publish(&arm.joint_states, &own, false)?;
            }
        }
        Ok(())
    }
}

/// The joints of `m` that `keep` gives a name, by that name, with their
/// values.
fn part_of<'a>(m: &'a JointState, keep: impl Fn(&'a str) -> Option<&'a str>) -> JointState {
    let count = m.name.len();
    let mut part = JointState {
        header: m.header.clone(),
        ..Default::default()
    };
    for (i, name) in m.name.iter().enumerate() {
        let Some(own) = keep(name) else {
            continue;
        };
        part.name.push(own.to_owned());
        // ROS leaves out the values that a robot does not measure.
        if m.position.len() == count {
            part.position.push(m.position[i]);
        }
        if m.velocity.len() == count {
            part.velocity.push(m.velocity[i]);
        }
        if m.effort.len() == count {
            part.effort.push(m.effort[i]);
        }
    }
    part
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_address_keeps_to_its_robot() {
        let connect = Address {
            connect: Some("tcp/10.0.0.5:7447".into()),
            ..Default::default()
        };
        let found = settings(&connect);
        assert!(found.contains(&("mode", "\"client\"".into())));
        assert!(found.contains(&("connect/exit_on_failure", "false".into())));
        assert!(found.contains(&("scouting/multicast/enabled", "false".into())));
        let listen = Address {
            listen: Some("tcp/0.0.0.0:7447".into()),
            ..Default::default()
        };
        let found = settings(&listen);
        assert!(found.iter().all(|(key, _)| *key != "mode"));
        assert!(found.contains(&("scouting/multicast/enabled", "false".into())));
        // Without an address, it looks for robots.
        assert!(settings(&Address::default()).is_empty());
    }

    #[test]
    fn a_speed_limit_is_a_share_in_percent() {
        let bytes = encode(&speed_limit(0.25)).unwrap();
        // After the header and a bool, the limit is on an 8 byte boundary,
        // at the end.
        let limit = &bytes[bytes.len() - 8..];
        assert_eq!(f64::from_le_bytes(limit.try_into().unwrap()), 25.0);
        assert_eq!(speed_limit(0.0).speed_limit, 1.0);
        assert_eq!(speed_limit(f64::NAN).speed_limit, 1.0);
        assert_eq!(speed_limit(3.0).speed_limit, 100.0);
        assert!(speed_limit(0.5).percentage);
    }

    #[test]
    fn reads_what_the_bridge_announces() {
        let key = "@/ab12/@ros2_lv/MP/front§scan/sensor_msgs§msg§LaserScan/:::";
        let found = offer(key).unwrap();
        assert_eq!(found.topic, "front/scan");
        assert_eq!(found.kind, "sensor_msgs/msg/LaserScan");
        assert!(!found.listens);
        assert!(offer("@/ab12/@ros2_lv/SS/a/b").is_none());
    }

    #[test]
    fn a_robot_that_drives_and_moves_an_arm_carries_one() {
        let offer = |kind: &str| Offer {
            topic: "t".into(),
            kind: kind.into(),
            listens: true,
        };
        let mut told = Description {
            urdf: None,
            offers: vec![offer("msg/TwistStamped")],
        };
        assert!(!told.carries_arm());
        told.offers.push(offer("msg/JointTrajectory"));
        assert!(told.carries_arm());
        // An arm alone does not drive.
        told.offers.remove(0);
        assert!(!told.carries_arm());
    }

    #[test]
    fn a_gripper_command_has_ros_layout() {
        let msg = GripperGoal {
            goal_id: [7; 16],
            position: 0.8,
            max_effort: 20.0,
        };
        let bytes = encode(&msg).unwrap();
        assert_eq!(bytes.len(), 4 + 16 + 8 + 8);
        assert_eq!(bytes[20..28], 0.8f64.to_le_bytes());
        assert_eq!(bytes[28..36], 20.0f64.to_le_bytes());
    }

    #[test]
    fn a_gripper_order_comes_back_the_same() {
        let g = Gripper {
            joints: vec!["a".into(), "b".into()],
            open: vec![0.05, 0.05],
            closed: vec![0.0, 0.0],
            reach: 0.03,
        };
        for close in [true, false] {
            assert_eq!(closes(&g, &grip_trajectory(&g, close)), Some(close));
        }
    }
}
