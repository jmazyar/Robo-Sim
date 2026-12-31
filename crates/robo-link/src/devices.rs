//! What else a real robot has besides its sensors and its arms, over ROS 2:
//! satellite positioning, a compass, a barometer, radars, gas sensors,
//! microphones, the arms' force-torque sensors, wheel encoders, a battery and
//! event cameras, which the app reads, and
//! the lights and pan-tilt heads that
//! its robot file lets the app command, with `command = true`. Nothing else
//! is ever sent to them. A light is switched on `<name>/on` (std_msgs/Bool),
//! coloured on `<name>/colour` (std_msgs/ColorRGBA) and dimmed on
//! `<name>/brightness` (std_msgs/Float32, 0 to 1). Each device's `real`
//! table may choose another topic and message: see `robo_msgs::Wire`.

use crate::ros::{Latest, Link};
use robo_msgs::{
    BatteryState, Bool, ColorRgba, Float32, Float64, Float64MultiArray, FluidPressure, Imu, Int32,
    JointState, JointTrajectory, JointTrajectoryPoint, MagneticField, NavSatFix, NavSatStatus,
    PanTilt, PointCloud2, RobotConfig, Time, UInt8, Wire, Wrench, WrenchStamped, encode,
};
use serde::de::DeserializeOwned;
use std::f64::consts::TAU;

/// The air's pressure at the sea in the standard atmosphere, in pascals.
const SEA_LEVEL: f64 = 101_325.0;
/// A head's move takes at least this long, in seconds.
const QUICKEST: f64 = 0.2;
/// How long a head takes to stop where it is, in seconds.
const HOLD: f64 = 0.1;

/// The message types that `robo_msgs::wire_messages` offers, as handled here.
const FLOAT32: &str = "std_msgs/Float32";
const FLOAT64: &str = "std_msgs/Float64";
const INT32: &str = "std_msgs/Int32";
const BOOL: &str = "std_msgs/Bool";
const UINT8: &str = "std_msgs/UInt8";
const IMU: &str = "sensor_msgs/Imu";
const PRESSURE: &str = "sensor_msgs/FluidPressure";
const MULTI_ARRAY: &str = "std_msgs/Float64MultiArray";
const JOINT_STATE: &str = "sensor_msgs/JointState";
const WRENCH: &str = "geometry_msgs/Wrench";

/// What a real robot's satellite positioning, compass, barometer, radars,
/// gas sensors, microphones, wheel encoders, battery and event cameras said
/// last, and where its pan-tilt heads that the app turns are.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Readings {
    /// Latitude and longitude in degrees, and the height in metres, which is
    /// not a number when the receiver does not know it. None without a fix.
    pub gps: Option<[f64; 3]>,
    /// Which way the robot faces: degrees from north, clockwise, 0 to 360.
    pub heading: Option<f64>,
    /// How high it is above the sea, in metres, from the air's pressure or
    /// as the barometer tells it.
    pub height: Option<f64>,
    /// Pan and tilt of each head in degrees, by its name, once known.
    pub heads: Vec<(String, [f64; 2])>,
    /// Each gas sensor's reading, in the robot file's order, once known.
    pub gas: Vec<Option<f64>>,
    /// Each radar's points, x, y and z in metres in the radar's frame, in
    /// order.
    pub radar: Vec<Vec<[f32; 3]>>,
    /// Each microphone's loudness in dB, in order, once known: only from one
    /// that sends it as a number. Sound (AudioData) goes to the app's audio.
    pub loudness: Vec<Option<f64>>,
    /// What each arm's force-torque sensor measures, in the order of
    /// `RobotConfig::all_arms`, once known: fx, fy, fz in newtons and tx,
    /// ty, tz in newton metres, in the sensor's frame. None for an arm
    /// without one.
    pub force: Vec<Option<[f64; 6]>>,
    /// Where its left and right wheels are turned, once known.
    pub wheels: Option<RealWheels>,
    /// How full its battery is, once known.
    pub battery: Option<RealBattery>,
    /// Each event camera's last count of events, in order, once known.
    pub events: Vec<Option<f64>>,
}

/// Where a real robot's left and right wheels are turned, as its joint
/// states tell.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RealWheels {
    /// Left and right, in radians: + as the wheel rolls ahead.
    pub position: [f64; 2],
    /// How fast each turns, in rad/s, when the robot tells it.
    pub velocity: Option<[f64; 2]>,
}

impl RealWheels {
    /// The positions as an encoder of `ticks_per_rev` counts them.
    pub fn ticks(&self, ticks_per_rev: u32) -> [i64; 2] {
        let per = f64::from(ticks_per_rev) / TAU;
        self.position.map(|q| (q * per).round() as i64)
    }

    /// How fast each side rolls, in m/s, on wheels of `wheel_radius`
    /// metres: None when the robot does not tell how fast they turn.
    pub fn speed(&self, wheel_radius: f64) -> Option<[f64; 2]> {
        self.velocity.map(|v| v.map(|w| w * wheel_radius))
    }
}

/// How full a real robot's battery is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RealBattery {
    /// From 0 to 100.
    pub percent: f64,
    /// Its voltage, when it tells.
    pub volts: Option<f64>,
    /// Whether it charges, when it tells.
    pub charging: Option<bool>,
}

impl Readings {
    /// Pan and tilt of the head called `name`, in degrees, once known.
    pub fn head(&self, name: &str) -> Option<[f64; 2]> {
        let found = self.heads.iter().find(|(n, _)| n == name);
        found.map(|(_, at)| *at)
    }
}

/// Where a fix puts the robot: latitude, longitude and height. None without
/// a fix.
pub fn fix_of(msg: &NavSatFix) -> Option<[f64; 3]> {
    let known = msg.latitude.is_finite() && msg.longitude.is_finite();
    let fixed = msg.status.status > NavSatStatus::NO_FIX;
    (known && fixed).then_some([msg.latitude, msg.longitude, msg.altitude])
}

/// Which way the robot faces by the magnetic field that it measures, in
/// degrees from (magnetic) north, clockwise, for a robot that stands about
/// level. North lies along the field, which is ahead (x) when it faces
/// north and to its left (y) when it faces east.
pub fn heading_of(msg: &MagneticField) -> Option<f64> {
    let [x, y, _] = msg.magnetic_field;
    let known = x.is_finite() && y.is_finite() && (x != 0.0 || y != 0.0);
    known.then(|| y.atan2(x).to_degrees().rem_euclid(360.0))
}

/// A heading that a robot sends as a number, in degrees from north.
fn heading_in_degrees(degrees: f64) -> Option<f64> {
    degrees.is_finite().then(|| degrees.rem_euclid(360.0))
}

/// Which way the robot faces by an IMU's orientation, in degrees from
/// north, clockwise, for one whose yaw is 0 facing east and grows to the
/// left, as ROS has it. None when it does not measure its orientation.
pub fn heading_of_imu(msg: &Imu) -> Option<f64> {
    let [x, y, z, w] = msg.orientation;
    let measured = msg.orientation_covariance[0] != -1.0;
    let known = measured && x * x + y * y + z * z + w * w > 0.5;
    let (sin, cos) = (2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    let heading = (90.0 - sin.atan2(cos).to_degrees()).rem_euclid(360.0);
    (known && heading.is_finite()).then_some(heading)
}

/// What a force-torque sensor measures: fx, fy, fz, tx, ty and tz. None
/// unless they are all plain numbers.
pub fn force_of(msg: &Wrench) -> Option<[f64; 6]> {
    let values = msg.values();
    values.iter().all(|v| v.is_finite()).then_some(values)
}

/// Where the wheels called `joints`, left then right, are turned, and how
/// fast, when the message has both. None without them.
pub fn wheels_of(msg: &JointState, joints: &[String; 2]) -> Option<RealWheels> {
    let index = |name: &String| msg.name.iter().position(|n| n == name.trim());
    let [left, right] = [index(&joints[0])?, index(&joints[1])?];
    let position = [*msg.position.get(left)?, *msg.position.get(right)?];
    let known = position.iter().all(|q| q.is_finite());
    let velocity = match (msg.velocity.get(left), msg.velocity.get(right)) {
        (Some(&l), Some(&r)) if l.is_finite() && r.is_finite() => Some([l, r]),
        _ => None,
    };
    known.then_some(RealWheels { position, velocity })
}

/// How full a battery is, from its state. None when it does not tell its
/// percentage.
pub fn battery_of(msg: &BatteryState) -> Option<RealBattery> {
    let share = f64::from(msg.percentage);
    let known = share.is_finite() && (0.0..=1.0).contains(&share);
    let volts = f64::from(msg.voltage);
    let charging = match msg.power_supply_status {
        BatteryState::POWER_SUPPLY_STATUS_UNKNOWN => None,
        status => Some(status == BatteryState::POWER_SUPPLY_STATUS_CHARGING),
    };
    known.then(|| RealBattery {
        percent: 100.0 * share,
        volts: volts.is_finite().then_some(volts),
        charging,
    })
}

/// A battery's percent sent as a plain number, as `wire` turns it.
fn battery_in_percent(wire: &Wire, raw: f64) -> Option<RealBattery> {
    let percent = number_of(wire, raw)?;
    Some(RealBattery {
        percent: percent.clamp(0.0, 100.0),
        volts: None,
        charging: None,
    })
}

/// What a plain number `raw` from the robot means, as `wire` turns it. None
/// if it is not a plain number.
fn number_of(wire: &Wire, raw: f64) -> Option<f64> {
    let value = wire.reading(raw);
    value.is_finite().then_some(value)
}

/// How high the air's pressure puts the robot above the sea, in metres, in
/// the standard atmosphere.
pub fn height_of(msg: &FluidPressure) -> Option<f64> {
    let pa = msg.fluid_pressure;
    let known = pa.is_finite() && pa > 0.0;
    known.then(|| 44_330.77 * (1.0 - (pa / SEA_LEVEL).powf(0.190_263)))
}

/// Listens to `topic`, unless it is empty, and keeps what `turn` makes of
/// each message.
fn listen<T: DeserializeOwned, U: Send + 'static>(
    link: &Link,
    topic: &str,
    turn: impl Fn(T) -> U + Send + Sync + 'static,
) -> anyhow::Result<Option<Latest<U>>> {
    Ok(match topic.trim() {
        "" => None,
        topic => Some(link.latest_with(topic, turn)?),
    })
}

/// Listens to plain numbers in `message` on `topic`, unless it is empty or
/// `message` is not one of them, and keeps what `wire` makes of each.
fn numbers(
    link: &Link,
    topic: &str,
    message: &str,
    wire: &Wire,
) -> anyhow::Result<Option<Latest<Option<f64>>>> {
    let wire = wire.clone();
    let turn = move |raw: f64| number_of(&wire, raw);
    match message {
        FLOAT32 => listen(link, topic, move |m: Float32| turn(f64::from(m.data))),
        FLOAT64 => listen(link, topic, move |m: Float64| turn(m.data)),
        INT32 => listen(link, topic, move |m: Int32| turn(f64::from(m.data))),
        _ => Ok(None),
    }
}

/// A light that the app may switch and dim.
struct Lamp {
    name: String,
    /// Where its brightness goes, in which message, and how it is turned.
    topic: String,
    message: String,
    wire: Wire,
}

impl Lamp {
    /// `share` of its full brightness, 0 to 1, in its message.
    fn dimmed(&self, share: f64) -> anyhow::Result<Vec<u8>> {
        let value = self.wire.command(share);
        match self.message.as_str() {
            FLOAT64 => encode(&Float64 { data: value }),
            BOOL => encode(&Bool { data: value > 0.0 }),
            UINT8 => {
                let data = value.round().clamp(0.0, 255.0) as u8;
                encode(&UInt8 { data })
            }
            _ => {
                let data = value as f32;
                encode(&Float32 { data })
            }
        }
    }
}

/// A pan-tilt head that the app may turn.
struct Head {
    name: String,
    /// Its joints: `<name>_pan` and `<name>_tilt`.
    joints: [String; 2],
    /// From right to left, and from up to down, in degrees.
    pan: [f64; 2],
    tilt: [f64; 2],
    /// Degrees a second.
    speed: f64,
    states: Latest<JointState>,
    /// It was sent a move since it was last held, so STOP holds it.
    moved: bool,
    /// Where its moves go, in which message, and how a number is turned.
    topic: String,
    message: String,
    wire: Wire,
}

impl Head {
    /// The `index`th head of `cfg`, which is `head`.
    fn listen(
        link: &Link,
        cfg: &RobotConfig,
        index: usize,
        head: &PanTilt,
    ) -> anyhow::Result<Self> {
        let name = head.name.trim().to_owned();
        Ok(Self {
            joints: [format!("{name}_pan"), format!("{name}_tilt")],
            pan: head.pan,
            tilt: head.tilt,
            speed: head.speed.max(1.0),
            states: link.latest(&format!("{name}/joint_states"))?,
            moved: false,
            topic: cfg.wire_topic("pan_tilt", index),
            message: cfg.wire_message("pan_tilt", index).to_owned(),
            wire: head.real.clone(),
            name,
        })
    }

    /// `msg` in the head's message: as it is, as the positions alone in
    /// radians (Float64MultiArray, turned by its `real`), or as joint
    /// states. None for a trajectory without a point, which stops a
    /// controller: only a trajectory can say that.
    fn encoded(&self, msg: &JointTrajectory) -> anyhow::Result<Option<Vec<u8>>> {
        let q = msg.points.first().map(|p| p.positions.as_slice());
        let bytes = match (self.message.as_str(), q) {
            (MULTI_ARRAY | JOINT_STATE, None) => return Ok(None),
            (MULTI_ARRAY, Some(q)) => {
                let array = Float64MultiArray {
                    data: q.iter().map(|&v| self.wire.command(v)).collect(),
                    ..Default::default()
                };
                encode(&array)?
            }
            (JOINT_STATE, Some(q)) => {
                let state = JointState {
                    name: self.joints.to_vec(),
                    position: q.to_vec(),
                    ..Default::default()
                };
                encode(&state)?
            }
            _ => encode(msg)?,
        };
        Ok(Some(bytes))
    }

    /// Sends `msg` on the head's topic, in its message.
    fn send(&self, link: &Link, msg: &JointTrajectory) -> anyhow::Result<()> {
        match self.encoded(msg)? {
            Some(bytes) => link.publish_bytes(&self.topic, bytes, true),
            None => Ok(()),
        }
    }

    /// The trajectory to `pan` and `tilt` in degrees, from `from` if that is
    /// known, at the head's speed. Pan is to the left and tilt down, in
    /// radians on the robot.
    fn to(&self, [pan, tilt]: [f64; 2], from: Option<[f64; 2]>) -> JointTrajectory {
        let pan = pan.clamp(self.pan[0], self.pan[1]);
        let tilt = tilt.clamp(self.tilt[0], self.tilt[1]);
        // From where it is, or else from as far as it could be.
        let far = |goal: f64, range: [f64; 2], now: Option<f64>| match now {
            Some(now) => (goal - now).abs(),
            None => (goal - range[0]).abs().max((goal - range[1]).abs()),
        };
        let way = far(pan, self.pan, from.map(|f| f[0]));
        let way = way.max(far(tilt, self.tilt, from.map(|f| f[1])));
        let seconds = (way / self.speed).max(QUICKEST);
        self.trajectory([pan, tilt], seconds)
    }

    fn trajectory(&self, [pan, tilt]: [f64; 2], seconds: f64) -> JointTrajectory {
        JointTrajectory {
            joint_names: self.joints.to_vec(),
            points: vec![JointTrajectoryPoint {
                positions: vec![pan.to_radians(), tilt.to_radians()],
                time_from_start: Time::from_secs(seconds),
                ..Default::default()
            }],
            ..Default::default()
        }
    }
}

/// A radar's points: x, y and z in metres, in the radar's frame.
type Points = Vec<[f32; 3]>;

/// The robot's positioning, compass, barometer, radars, gas sensors and
/// microphones, and the lights and heads that the app may command.
pub(crate) struct Devices {
    gps: Option<Latest<Option<[f64; 3]>>>,
    compass: Option<Latest<Option<f64>>>,
    barometer: Option<Latest<Option<f64>>>,
    /// In the robot file's order, each kind.
    gas: Vec<Option<Latest<Option<f64>>>>,
    radar: Vec<Option<Latest<Option<Points>>>>,
    loudness: Vec<Option<Latest<Option<f64>>>>,
    /// In the order of `RobotConfig::all_arms`.
    force: Vec<Option<Latest<Option<[f64; 6]>>>>,
    wheels: Option<Latest<Option<RealWheels>>>,
    battery: Option<Latest<Option<RealBattery>>>,
    events: Vec<Option<Latest<Option<f64>>>>,
    /// The lights that the app may switch.
    lights: Vec<Lamp>,
    heads: Vec<Head>,
    /// What they said last.
    now: Readings,
}

impl Devices {
    /// Listens to the robot's positioning, compass and barometer, as far as
    /// its file has them and they are connected, to its radars, gas sensors
    /// and microphones that send numbers, to its wheel encoders, battery and
    /// event cameras, and to its heads that the app may turn. Each on the
    /// topic and in the message that its `real` chooses. Nothing is sent to
    /// them.
    pub fn listen(link: &Link, cfg: &RobotConfig) -> anyhow::Result<Self> {
        let gps = match cfg.gps().filter(|g| g.connected) {
            Some(_) => {
                let topic = cfg.wire_topic("gps", 0);
                listen(link, &topic, |m: NavSatFix| fix_of(&m))?
            }
            None => None,
        };
        let compass = match cfg.compass().filter(|c| c.connected) {
            Some(c) => {
                let topic = cfg.wire_topic("compass", 0);
                let wire = c.real.clone();
                let degrees = move |m: Float64| heading_in_degrees(wire.reading(m.data));
                match cfg.wire_message("compass", 0) {
                    FLOAT64 => listen(link, &topic, degrees)?,
                    IMU => listen(link, &topic, |m: Imu| heading_of_imu(&m))?,
                    _ => listen(link, &topic, |m: MagneticField| heading_of(&m))?,
                }
            }
            None => None,
        };
        let barometer = match cfg.barometer().filter(|b| b.connected) {
            Some(b) => {
                let topic = cfg.wire_topic("barometer", 0);
                match cfg.wire_message("barometer", 0) {
                    PRESSURE => listen(link, &topic, |m: FluidPressure| height_of(&m))?,
                    message => numbers(link, &topic, message, &b.real)?,
                }
            }
            None => None,
        };
        let gas = (cfg.gas_sensors().iter().enumerate())
            .map(|(k, g)| {
                let topic = cfg.wire_topic("gas_sensor", k);
                let message = cfg.wire_message("gas_sensor", k);
                numbers(link, &topic, message, &g.real)
            })
            .collect::<anyhow::Result<Vec<_>>>()?;
        let radar = (0..cfg.radars().len())
            .map(|k| {
                let topic = cfg.wire_topic("radar", k);
                listen(link, &topic, |m: PointCloud2| m.points().ok())
            })
            .collect::<anyhow::Result<Vec<_>>>()?;
        let loudness = (cfg.microphones().iter().enumerate())
            .map(|(k, m)| {
                let topic = cfg.wire_topic("microphone", k);
                let message = cfg.wire_message("microphone", k);
                numbers(link, &topic, message, &m.real)
            })
            .collect::<anyhow::Result<Vec<_>>>()?;
        let force = (cfg.all_arms().enumerate())
            .map(|(k, a)| {
                if !a.force_torque {
                    return Ok(None);
                }
                let topic = cfg.wire_topic("force_torque", k);
                match cfg.wire_message("force_torque", k) {
                    WRENCH => listen(link, &topic, |m: Wrench| force_of(&m)),
                    _ => listen(link, &topic, |m: WrenchStamped| force_of(&m.wrench)),
                }
            })
            .collect::<anyhow::Result<Vec<_>>>()?;
        let wheels = match cfg.encoders().filter(|e| e.connected) {
            Some(e) => {
                let topic = cfg.wire_topic("encoders", 0);
                let joints = e.joints.clone();
                listen(link, &topic, move |m: JointState| wheels_of(&m, &joints))?
            }
            None => None,
        };
        let battery = match cfg.battery() {
            Some(b) => {
                let topic = cfg.wire_topic("battery", 0);
                let wire = b.real.clone();
                let turn = move |raw: f64| battery_in_percent(&wire, raw);
                match cfg.wire_message("battery", 0) {
                    FLOAT32 => listen(link, &topic, move |m: Float32| turn(f64::from(m.data)))?,
                    FLOAT64 => listen(link, &topic, move |m: Float64| turn(m.data))?,
                    _ => listen(link, &topic, |m: BatteryState| battery_of(&m))?,
                }
            }
            None => None,
        };
        let events = (cfg.event_cameras().iter().enumerate())
            .map(|(k, c)| {
                let topic = cfg.wire_topic("event_camera", k);
                let message = cfg.wire_message("event_camera", k);
                numbers(link, &topic, message, &c.real)
            })
            .collect::<anyhow::Result<Vec<_>>>()?;
        let lights = (cfg.lights().iter().enumerate())
            .filter(|(_, l)| l.command)
            .map(|(k, l)| Lamp {
                name: l.called().to_owned(),
                topic: cfg.wire_topic("light", k),
                message: cfg.wire_message("light", k).to_owned(),
                wire: l.real.clone(),
            })
            .collect();
        let heads = (cfg.pan_tilts().iter().enumerate())
            .filter(|(_, h)| h.command)
            .map(|(k, h)| Head::listen(link, cfg, k, h))
            .collect::<anyhow::Result<_>>()?;
        let now = Readings {
            gas: vec![None; gas.len()],
            radar: vec![Vec::new(); radar.len()],
            loudness: vec![None; loudness.len()],
            force: vec![None; force.len()],
            events: vec![None; events.len()],
            ..Readings::default()
        };
        Ok(Self {
            gps,
            compass,
            barometer,
            gas,
            radar,
            loudness,
            force,
            wheels,
            battery,
            events,
            lights,
            heads,
            now,
        })
    }

    /// What they all said last, if anything new came since the last call.
    pub fn readings(&mut self) -> Option<Readings> {
        let mut new = false;
        if let Some(fix) = self.gps.as_ref().and_then(Latest::take) {
            (self.now.gps, new) = (fix, true);
        }
        if let Some(heading) = self.compass.as_ref().and_then(Latest::take) {
            (self.now.heading, new) = (heading, true);
        }
        if let Some(height) = self.barometer.as_ref().and_then(Latest::take) {
            (self.now.height, new) = (height, true);
        }
        for (was, gas) in self.now.gas.iter_mut().zip(&self.gas) {
            if let Some(value) = gas.as_ref().and_then(Latest::take) {
                (*was, new) = (value, true);
            }
        }
        for (was, radar) in self.now.radar.iter_mut().zip(&self.radar) {
            if let Some(Some(points)) = radar.as_ref().and_then(Latest::take) {
                (*was, new) = (points, true);
            }
        }
        for (was, loud) in self.now.loudness.iter_mut().zip(&self.loudness) {
            if let Some(value) = loud.as_ref().and_then(Latest::take) {
                (*was, new) = (value, true);
            }
        }
        for (was, force) in self.now.force.iter_mut().zip(&self.force) {
            if let Some(value) = force.as_ref().and_then(Latest::take) {
                (*was, new) = (value, true);
            }
        }
        if let Some(wheels) = self.wheels.as_ref().and_then(Latest::take) {
            (self.now.wheels, new) = (wheels, true);
        }
        if let Some(battery) = self.battery.as_ref().and_then(Latest::take) {
            (self.now.battery, new) = (battery, true);
        }
        for (was, count) in self.now.events.iter_mut().zip(&self.events) {
            if let Some(value) = count.as_ref().and_then(Latest::take) {
                (*was, new) = (value, true);
            }
        }
        for head in &self.heads {
            let Some(msg) = head.states.take() else {
                continue;
            };
            let names = head.joints.iter().map(String::as_str);
            let Some(q) = msg.positions_of(names) else {
                continue;
            };
            let at = [q[0].to_degrees(), q[1].to_degrees()];
            match self.now.heads.iter_mut().find(|(n, _)| *n == head.name) {
                Some((_, was)) => *was = at,
                None => self.now.heads.push((head.name.clone(), at)),
            }
            new = true;
        }
        new.then(|| self.now.clone())
    }

    /// Switches the light called `name` on or off, and gives it a colour.
    /// False if the robot file does not let the app command it: then
    /// nothing is sent.
    pub fn light(
        &self,
        link: &Link,
        name: &str,
        on: Option<bool>,
        colour: Option<[u8; 3]>,
    ) -> anyhow::Result<bool> {
        let name = name.trim();
        if !self.lights.iter().any(|l| l.name == name) {
            return Ok(false);
        }
        if let Some(on) = on {
            link.publish(&format!("{name}/on"), &Bool { data: on }, true)?;
        }
        if let Some([r, g, b]) = colour {
            let part = |v: u8| f32::from(v) / 255.0;
            let msg = ColorRgba {
                r: part(r),
                g: part(g),
                b: part(b),
                a: 1.0,
            };
            link.publish(&format!("{name}/colour"), &msg, true)?;
        }
        Ok(true)
    }

    /// Dims the light called `name` to `share` of its full brightness, 0 to
    /// 1, on `<name>/brightness`, or on the topic and in the message that its
    /// `real` chooses. False if the robot file does not let the app command
    /// it: then nothing is sent.
    pub fn brightness(&self, link: &Link, name: &str, share: f64) -> anyhow::Result<bool> {
        let name = name.trim();
        let Some(lamp) = self.lights.iter().find(|l| l.name == name) else {
            return Ok(false);
        };
        anyhow::ensure!(
            (0.0..=1.0).contains(&share),
            "brightness must be from 0 to 1"
        );
        link.publish_bytes(&lamp.topic, lamp.dimmed(share)?, true)?;
        Ok(true)
    }

    /// Turns the head called `name` to `pan` and `tilt` in degrees, as far
    /// as it goes, at its speed. False if the robot file does not let the
    /// app turn it: then nothing is sent.
    pub fn turn_head(
        &mut self,
        link: &Link,
        name: &str,
        pan: f64,
        tilt: f64,
    ) -> anyhow::Result<bool> {
        let name = name.trim();
        let Some(k) = self.heads.iter().position(|h| h.name == name) else {
            return Ok(false);
        };
        anyhow::ensure!(
            pan.is_finite() && tilt.is_finite(),
            "pan and tilt must be plain numbers"
        );
        let from = self.now.head(name);
        let head = &mut self.heads[k];
        let msg = head.to([pan, tilt], from);
        head.send(link, &msg)?;
        head.moved = true;
        Ok(true)
    }

    /// Stops the heads that were turned where they are now, as STOP does:
    /// at the place they told last, or else with an empty trajectory, which
    /// ros2_control's controllers take as one to stop.
    pub fn hold_heads(&mut self, link: &Link) {
        for head in &mut self.heads {
            if !std::mem::take(&mut head.moved) {
                continue;
            }
            let msg = match self.now.head(&head.name) {
                Some(at) => head.trajectory(at, HOLD),
                None => JointTrajectory {
                    joint_names: head.joints.to_vec(),
                    ..Default::default()
                },
            };
            // The connection may end right after: it must arrive.
            let _ = head.send(link, &msg);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use robo_msgs::{Header, decode};

    #[test]
    fn a_fix_comes_back_the_same_and_gives_where_the_robot_is() {
        let fix = NavSatFix {
            header: Header::new(3.5, "gps"),
            status: NavSatStatus {
                status: 0,
                service: 1,
            },
            latitude: 48.137,
            longitude: 11.575,
            altitude: 519.5,
            position_covariance: [2.25; 9],
            position_covariance_type: 2,
        };
        let back: NavSatFix = decode(&encode(&fix).unwrap()).unwrap();
        assert_eq!(back, fix);
        assert_eq!(fix_of(&back), Some([48.137, 11.575, 519.5]));
        // Without a fix it says nothing.
        let lost = NavSatFix {
            status: NavSatStatus {
                status: NavSatStatus::NO_FIX,
                service: 1,
            },
            ..fix
        };
        assert_eq!(fix_of(&lost), None);
    }

    #[test]
    fn a_fix_has_ros_layout() {
        let fix = NavSatFix {
            header: Header::new(0.0, ""),
            status: NavSatStatus {
                status: -1,
                service: 3,
            },
            latitude: 1.5,
            ..Default::default()
        };
        let bytes = encode(&fix).unwrap();
        // The stamp, then the empty frame with its length and ending zero,
        // which ends at 13; the status, then the service at 14.
        assert_eq!(bytes[4 + 13], -1i8 as u8);
        assert_eq!(bytes[4 + 14..4 + 16], 3u16.to_le_bytes());
        // The latitude at the next multiple of 8.
        assert_eq!(bytes[4 + 16..4 + 24], 1.5f64.to_le_bytes());
        // Nine variances and their kind.
        assert_eq!(bytes.len(), 4 + 16 + 3 * 8 + 9 * 8 + 1);
    }

    #[test]
    fn the_magnetic_field_gives_the_heading() {
        let field = |x: f64, y: f64| MagneticField {
            header: Header::new(1.0, "imu"),
            magnetic_field: [x, y, -4e-5],
            magnetic_field_covariance: [0.0; 9],
        };
        let north = field(2e-5, 0.0);
        let back: MagneticField = decode(&encode(&north).unwrap()).unwrap();
        assert_eq!(back, north);
        let near = |a: Option<f64>, b: f64| a.is_some_and(|a| (a - b).abs() < 1e-9);
        assert!(near(heading_of(&back), 0.0));
        // Facing east, north is to its left; facing west, to its right.
        assert!(near(heading_of(&field(0.0, 2e-5)), 90.0));
        assert!(near(heading_of(&field(0.0, -2e-5)), 270.0));
        assert!(near(heading_of(&field(-2e-5, 0.0)), 180.0));
        assert_eq!(heading_of(&field(0.0, 0.0)), None);
        // Or as a number, in degrees.
        let told = decode::<Float64>(&encode(&Float64 { data: -90.0 }).unwrap()).unwrap();
        assert!(near(heading_in_degrees(told.data), 270.0));
    }

    #[test]
    fn an_imu_gives_the_heading() {
        let turned = |yaw: f64| Imu {
            orientation: [0.0, 0.0, (yaw / 2.0).sin(), (yaw / 2.0).cos()],
            ..Default::default()
        };
        // Round the circle: 359.999… is as near to 0 as 0.000… is.
        let apart = |a: f64, b: f64| ((a - b + 180.0).rem_euclid(360.0) - 180.0).abs();
        let near = |a: Option<f64>, b: f64| a.is_some_and(|a| apart(a, b) < 1e-6);
        let east: Imu = decode(&encode(&turned(0.0)).unwrap()).unwrap();
        // Yaw 0 faces east; a quarter turn to the left faces north.
        assert!(near(heading_of_imu(&east), 90.0));
        assert!(near(heading_of_imu(&turned(90f64.to_radians())), 0.0));
        assert!(near(heading_of_imu(&turned(180f64.to_radians())), 270.0));
        // Without an orientation it says nothing.
        let mut blind = turned(0.0);
        blind.orientation_covariance[0] = -1.0;
        assert_eq!(heading_of_imu(&blind), None);
        assert_eq!(heading_of_imu(&Imu::default()), None);
    }

    #[test]
    fn plain_numbers_are_turned_by_the_wire() {
        let wire = Wire {
            scale: 2.0,
            offset: -1.0,
            ..Wire::default()
        };
        let float: Float32 = decode(&encode(&Float32 { data: 1.5 }).unwrap()).unwrap();
        assert_eq!(number_of(&wire, f64::from(float.data)), Some(2.0));
        let whole: Int32 = decode(&encode(&Int32 { data: 4 }).unwrap()).unwrap();
        assert_eq!(number_of(&wire, f64::from(whole.data)), Some(7.0));
        // Usual: as it comes.
        assert_eq!(number_of(&Wire::default(), 12.25), Some(12.25));
        assert_eq!(number_of(&wire, f64::NAN), None);
    }

    #[test]
    fn wheels_come_from_their_joints() {
        let joints = [
            "left_wheel_joint".to_owned(),
            "right_wheel_joint".to_owned(),
        ];
        let state = JointState {
            name: vec![
                "arm".into(),
                "right_wheel_joint".into(),
                "left_wheel_joint".into(),
            ],
            position: vec![0.5, TAU, -TAU / 2.0],
            velocity: vec![0.0, 2.0, 1.0],
            ..Default::default()
        };
        let back: JointState = decode(&encode(&state).unwrap()).unwrap();
        let wheels = wheels_of(&back, &joints).unwrap();
        assert_eq!(wheels.position, [-TAU / 2.0, TAU]);
        assert_eq!(wheels.ticks(1000), [-500, 1000]);
        assert_eq!(wheels.speed(0.1), Some([0.1, 0.2]));
        // Without speeds, or without a wheel, it tells less or nothing.
        let still = JointState {
            velocity: Vec::new(),
            ..back.clone()
        };
        assert_eq!(wheels_of(&still, &joints).unwrap().speed(0.1), None);
        let other = ["left".to_owned(), "right".to_owned()];
        assert_eq!(wheels_of(&back, &other), None);
    }

    #[test]
    fn a_battery_tells_how_full_it_is() {
        let state = BatteryState {
            voltage: 24.5,
            percentage: 0.75,
            power_supply_status: BatteryState::POWER_SUPPLY_STATUS_CHARGING,
            ..Default::default()
        };
        let back: BatteryState = decode(&encode(&state).unwrap()).unwrap();
        let battery = battery_of(&back).unwrap();
        assert_eq!(battery.percent, 75.0);
        assert_eq!(battery.volts, Some(24.5));
        assert_eq!(battery.charging, Some(true));
        let unknown = BatteryState {
            percentage: f32::NAN,
            ..state
        };
        assert_eq!(battery_of(&unknown), None);
        // Or the percent as a number, as its wire turns it.
        let wire = Wire {
            scale: 100.0,
            ..Wire::default()
        };
        assert_eq!(
            battery_in_percent(&wire, 0.5).map(|b| b.percent),
            Some(50.0)
        );
    }

    #[test]
    fn a_radar_sends_its_points() {
        let points = [[4.0, 0.5, 0.0], [10.0, -2.0, 0.25]];
        let cloud = PointCloud2::from_points(Header::new(1.0, "radar"), &points);
        let back: PointCloud2 = decode(&encode(&cloud).unwrap()).unwrap();
        assert_eq!(back.points().unwrap(), points);
    }

    #[test]
    fn a_wrist_sends_its_force_and_torque() {
        let wrench = Wrench {
            force: [1.0, -2.0, 9.81],
            torque: [0.1, 0.0, -0.25],
        };
        let stamped = WrenchStamped {
            header: Header::new(2.5, "tool0"),
            wrench,
        };
        let back: WrenchStamped = decode(&encode(&stamped).unwrap()).unwrap();
        assert_eq!(back, stamped);
        let values = [1.0, -2.0, 9.81, 0.1, 0.0, -0.25];
        assert_eq!(force_of(&back.wrench), Some(values));
        let bare: Wrench = decode(&encode(&wrench).unwrap()).unwrap();
        assert_eq!(force_of(&bare), Some(values));
        // Six numbers, 8 bytes each, after the 4 bytes that start a message.
        assert_eq!(encode(&wrench).unwrap().len(), 4 + 6 * 8);
        let lost = Wrench {
            force: [f64::NAN, 0.0, 0.0],
            ..wrench
        };
        assert_eq!(force_of(&lost), None);
    }

    #[test]
    fn a_light_is_dimmed_in_its_message() {
        let lamp = |message: &str, wire: Wire| Lamp {
            name: "front".into(),
            topic: "front/brightness".into(),
            message: message.into(),
            wire,
        };
        let usual = lamp("std_msgs/Float32", Wire::default());
        let bytes = usual.dimmed(0.25).unwrap();
        assert_eq!(decode::<Float32>(&bytes).unwrap().data, 0.25);
        // 0 to 255: a reading of 255 is full brightness.
        let byte = Wire {
            scale: 1.0 / 255.0,
            ..Wire::default()
        };
        let bytes = lamp("std_msgs/UInt8", byte.clone()).dimmed(0.2).unwrap();
        assert_eq!(decode::<UInt8>(&bytes).unwrap().data, 51);
        let bytes = lamp("std_msgs/UInt8", byte).dimmed(1.0).unwrap();
        assert_eq!(decode::<UInt8>(&bytes).unwrap().data, 255);
        let switch = lamp("std_msgs/Bool", Wire::default());
        assert!(decode::<Bool>(&switch.dimmed(0.1).unwrap()).unwrap().data);
        assert!(!decode::<Bool>(&switch.dimmed(0.0).unwrap()).unwrap().data);
        let percent = Wire {
            scale: 0.01,
            ..Wire::default()
        };
        let bytes = lamp("std_msgs/Float64", percent).dimmed(0.5).unwrap();
        assert!((decode::<Float64>(&bytes).unwrap().data - 50.0).abs() < 1e-9);
    }

    #[test]
    fn the_air_pressure_gives_the_height() {
        let air = |pa: f64| FluidPressure {
            header: Header::new(2.0, "baro"),
            fluid_pressure: pa,
            variance: 4.0,
        };
        let sea = air(SEA_LEVEL);
        let back: FluidPressure = decode(&encode(&sea).unwrap()).unwrap();
        assert_eq!(back, sea);
        assert!(height_of(&back).is_some_and(|h| h.abs() < 1e-6));
        // In the standard atmosphere, 89 875 Pa is at 1000 m.
        let high = height_of(&air(89_874.6)).unwrap();
        assert!((high - 1000.0).abs() < 1.0, "{high} m");
        assert_eq!(height_of(&air(0.0)), None);
    }

    #[test]
    fn a_head_turns_within_its_range_at_its_speed() {
        let head = |name: &str| Head {
            name: name.into(),
            joints: [format!("{name}_pan"), format!("{name}_tilt")],
            pan: [-90.0, 90.0],
            tilt: [-30.0, 60.0],
            speed: 45.0,
            states: Latest::empty(),
            moved: false,
            topic: format!("{name}/joint_trajectory"),
            message: "trajectory_msgs/JointTrajectory".into(),
            wire: Wire::default(),
        };
        let h = head("head");
        let t = h.to([120.0, 10.0], Some([0.0, 10.0]));
        assert_eq!(t.joint_names, ["head_pan", "head_tilt"]);
        let point = &t.points[0];
        // As far as it goes: 90° to the left, in 2 s.
        assert!((point.positions[0] - 90f64.to_radians()).abs() < 1e-9);
        assert!((point.positions[1] - 10f64.to_radians()).abs() < 1e-9);
        assert!((point.time_from_start.secs() - 2.0).abs() < 1e-6);
    }

    #[test]
    fn a_head_is_turned_in_its_message() {
        let head = |message: &str| Head {
            name: "head".into(),
            joints: ["head_pan".into(), "head_tilt".into()],
            pan: [-90.0, 90.0],
            tilt: [-30.0, 60.0],
            speed: 45.0,
            states: Latest::empty(),
            moved: false,
            topic: "head/command".into(),
            message: message.into(),
            wire: Wire::default(),
        };
        let usual = head("trajectory_msgs/JointTrajectory");
        let goal = usual.to([30.0, -10.0], None);
        let bytes = usual.encoded(&goal).unwrap().unwrap();
        assert_eq!(decode::<JointTrajectory>(&bytes).unwrap(), goal);
        // Pan and tilt alone, in radians, as forward command controllers
        // take them.
        let array = head("std_msgs/Float64MultiArray");
        let bytes = array.encoded(&goal).unwrap().unwrap();
        let sent = decode::<Float64MultiArray>(&bytes).unwrap();
        assert_eq!(sent.data, goal.points[0].positions);
        let state = head("sensor_msgs/JointState");
        let bytes = state.encoded(&goal).unwrap().unwrap();
        let sent = decode::<JointState>(&bytes).unwrap();
        assert_eq!(sent.name, ["head_pan", "head_tilt"]);
        assert_eq!(sent.position, goal.points[0].positions);
        // A stop without a point goes only as a trajectory.
        let stop = JointTrajectory::default();
        assert!(array.encoded(&stop).unwrap().is_none());
        assert!(usual.encoded(&stop).unwrap().is_some());
    }
}
