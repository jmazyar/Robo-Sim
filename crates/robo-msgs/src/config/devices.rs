//! What else can be fitted to a robot besides its sensors and its arm: lights,
//! pan-tilt heads, satellite positioning, a compass, a barometer, touch
//! sensors and more arms. Each sits where its table says, on the robot's body,
//! on a link of an arm or of the robot's 3D model, or on a pan-tilt head.

use super::{Arm, Drive, RobotConfig, RobotKind};
use serde::Deserialize;

/// A light on the robot: a lamp that lights up the scene, or a small LED that
/// only shows a colour, such as a status light.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Light {
    /// To tell several apart, such as "front". One alone may go without: it
    /// is then called "light".
    #[serde(default)]
    pub name: String,
    /// Where it sits, as for sensors: x ahead, y left, z up, in metres.
    pub position: [f64; 3],
    /// Which way it shines, in degrees: 0 ahead, 90 to the left.
    #[serde(default)]
    pub yaw: f64,
    /// How far it shines down, in degrees.
    #[serde(default)]
    pub tilt: f64,
    /// "spot" shines in a cone, "lamp" all around, "led" only glows.
    #[serde(default)]
    pub kind: LightKind,
    /// Red, green and blue, 0 to 255.
    #[serde(default = "Light::white")]
    pub colour: [u8; 3],
    /// How bright, in lumens. An LED's brightness does not light the scene.
    #[serde(default = "Light::default_lumens")]
    pub lumens: f64,
    /// How wide a spot shines, in degrees.
    #[serde(default = "Light::default_cone")]
    pub cone: f64,
    /// Whether it is on at start-up.
    #[serde(default)]
    pub on_at_start: bool,
    /// What it sits on, as a sensor's `on`: a link of the arm, "tool", a link
    /// of the robot's 3D model or a pan-tilt head's name. None: the body.
    #[serde(default)]
    pub on: Option<String>,
    /// Whether the app may switch the real robot's light, over ROS 2:
    /// std_msgs/Bool on `<name>/on`, std_msgs/ColorRGBA on `<name>/colour`
    /// and std_msgs/Float32 from 0 to 1 on `<name>/brightness`. Without it,
    /// it is switched only in a simulation.
    #[serde(default)]
    pub command: bool,
    /// Where its brightness goes on a real robot, and in which message:
    /// such as `real = { topic = "lamp/percent", message =
    /// "std_msgs/Float64", scale = 0.01 }` for one that takes 0 to 100.
    /// Empty: as above.
    #[serde(default)]
    pub real: Wire,
}

/// What a light does.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum LightKind {
    #[default]
    Spot,
    Lamp,
    Led,
}

impl Light {
    fn white() -> [u8; 3] {
        [255, 255, 255]
    }

    fn default_lumens() -> f64 {
        800.0
    }

    fn default_cone() -> f64 {
        40.0
    }
}

/// A head that turns what sits on it: left and right (pan), and up and down
/// (tilt). Sensors and lights whose `on` is its name sit on it.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PanTilt {
    /// What sensors and lights call it in their `on`, such as "head".
    pub name: String,
    /// Where it sits, as for sensors.
    pub position: [f64; 3],
    /// How far it pans, in degrees: from right (−) to left (+).
    #[serde(default = "PanTilt::default_pan")]
    pub pan: [f64; 2],
    /// How far it tilts, in degrees: from up (−) to down (+).
    #[serde(default = "PanTilt::default_tilt")]
    pub tilt: [f64; 2],
    /// How fast it turns, in degrees a second.
    #[serde(default = "PanTilt::default_speed")]
    pub speed: f64,
    /// What it sits on, as a sensor's `on`. None: the body.
    #[serde(default)]
    pub on: Option<String>,
    /// Whether the app may turn the real robot's head, over ROS 2: a
    /// trajectory_msgs/JointTrajectory of the joints `<name>_pan` and
    /// `<name>_tilt` on `<name>/joint_trajectory`, read back on
    /// `<name>/joint_states`. Without it, it turns only in a simulation.
    #[serde(default)]
    pub command: bool,
    /// Where its moves go on a real robot, and in which message. Empty: as
    /// above.
    #[serde(default)]
    pub real: Wire,
}

impl PanTilt {
    fn default_pan() -> [f64; 2] {
        [-170.0, 170.0]
    }

    fn default_tilt() -> [f64; 2] {
        [-30.0, 90.0]
    }

    fn default_speed() -> f64 {
        90.0
    }
}

/// Satellite positioning (GPS, GNSS): where the robot is on the Earth, as the
/// scene's `geo` origin puts the scene. It sees nothing indoors.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Gps {
    /// Standard deviation of the position, in metres.
    pub noise: f64,
    /// Fixes a second.
    pub rate: f64,
    /// Where it sits, as for sensors.
    pub position: [f64; 3],
    /// Whether it sends anything.
    pub connected: bool,
    /// Where its fixes come from on a real robot. Empty: `[topics]` gps.
    pub real: Wire,
}

impl Default for Gps {
    /// About a common GPS receiver without corrections.
    fn default() -> Self {
        Self {
            noise: 1.5,
            rate: 5.0,
            position: [0.0, 0.0, 0.3],
            connected: true,
            real: Wire::default(),
        }
    }
}

/// A compass (magnetometer): which way the robot faces, from north.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Compass {
    /// Standard deviation of the heading, in degrees.
    pub noise: f64,
    /// Whether it sends anything.
    pub connected: bool,
    /// Where its heading comes from on a real robot, and in which message.
    /// Empty: `[topics]` compass.
    pub real: Wire,
}

impl Default for Compass {
    fn default() -> Self {
        Self {
            noise: 2.0,
            connected: true,
            real: Wire::default(),
        }
    }
}

/// A barometer: how high the robot is, from the air's pressure.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Barometer {
    /// Standard deviation of the height, in metres.
    pub noise: f64,
    /// Whether it sends anything.
    pub connected: bool,
    /// Where its pressure, or its height as a number, comes from on a real
    /// robot. Empty: `[topics]` barometer.
    pub real: Wire,
}

impl Default for Barometer {
    fn default() -> Self {
        Self {
            noise: 0.3,
            connected: true,
            real: Wire::default(),
        }
    }
}

/// A touch sensor: it tells when the part it sits on touches something, such
/// as a foot on the floor, a bumper or a gripper's finger.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Touch {
    /// To tell several apart, such as "front_left_foot".
    pub name: String,
    /// Where it sits, as for sensors.
    #[serde(default)]
    pub position: [f64; 3],
    /// How far around that point it feels, in metres.
    #[serde(default = "Touch::default_radius")]
    pub radius: f64,
    /// What it sits on, as a sensor's `on`. None: the body.
    #[serde(default)]
    pub on: Option<String>,
}

impl Touch {
    fn default_radius() -> f64 {
        0.03
    }
}

/// An arm that a robot carries beside its first one, `[[type.legged.more_arms]]`:
/// the same table as `arm`, with a `name` of its own.
pub type MoreArm = Arm;

impl RobotConfig {
    /// The robot's lights. An arm robot has none of its own.
    pub fn lights(&self) -> &[Light] {
        match &self.kind {
            RobotKind::Mobile(m) => &m.lights,
            RobotKind::Drone(d) => &d.lights,
            RobotKind::Legged(l) => &l.lights,
            RobotKind::Arm(_) => &[],
        }
    }

    /// The robot's pan-tilt heads.
    pub fn pan_tilts(&self) -> &[PanTilt] {
        match &self.kind {
            RobotKind::Mobile(m) => &m.pan_tilts,
            RobotKind::Drone(d) => &d.pan_tilts,
            RobotKind::Legged(l) => &l.pan_tilts,
            RobotKind::Arm(_) => &[],
        }
    }

    /// The robot's satellite positioning, if it has one.
    pub fn gps(&self) -> Option<&Gps> {
        match &self.kind {
            RobotKind::Mobile(m) => m.gps.as_ref(),
            RobotKind::Drone(d) => d.gps.as_ref(),
            RobotKind::Legged(l) => l.gps.as_ref(),
            RobotKind::Arm(_) => None,
        }
    }

    /// The robot's compass, if it has one.
    pub fn compass(&self) -> Option<&Compass> {
        match &self.kind {
            RobotKind::Mobile(m) => m.compass.as_ref(),
            RobotKind::Drone(d) => d.compass.as_ref(),
            RobotKind::Legged(l) => l.compass.as_ref(),
            RobotKind::Arm(_) => None,
        }
    }

    /// The robot's barometer, if it has one.
    pub fn barometer(&self) -> Option<&Barometer> {
        match &self.kind {
            RobotKind::Mobile(m) => m.barometer.as_ref(),
            RobotKind::Drone(d) => d.barometer.as_ref(),
            RobotKind::Legged(l) => l.barometer.as_ref(),
            RobotKind::Arm(_) => None,
        }
    }

    /// The robot's touch sensors.
    pub fn touches(&self) -> &[Touch] {
        match &self.kind {
            RobotKind::Mobile(m) => &m.touches,
            RobotKind::Drone(d) => &d.touches,
            RobotKind::Legged(l) => &l.touches,
            RobotKind::Arm(a) => &a.touches,
        }
    }

    /// The arms that a wheeled or walking robot carries beside its first.
    pub fn more_arms(&self) -> &[MoreArm] {
        match &self.kind {
            RobotKind::Mobile(m) => &m.more_arms,
            RobotKind::Legged(l) => &l.more_arms,
            RobotKind::Drone(_) | RobotKind::Arm(_) => &[],
        }
    }

    /// Every arm of the robot: its first arm, then the others, in order. The
    /// first is called by its `name`, or "arm".
    pub fn all_arms(&self) -> impl Iterator<Item = &Arm> {
        self.arm().into_iter().chain(self.more_arms())
    }
}

impl Light {
    /// Its name: "light" for one alone without a name.
    pub fn called(&self) -> &str {
        match self.name.trim() {
            "" => "light",
            name => name,
        }
    }
}

impl RobotConfig {
    /// Whether sensors, lights and heads can sit on something besides the
    /// robot's body: an arm, a pan-tilt head or a link of its 3D model.
    pub fn can_mount(&self) -> bool {
        let model = match &self.kind {
            RobotKind::Mobile(m) => m.skin.model.is_some(),
            RobotKind::Drone(d) => d.skin.model.is_some(),
            RobotKind::Legged(l) => l.skin.model.is_some(),
            RobotKind::Arm(_) => false,
        };
        model || self.arm().is_some() || !self.pan_tilts().is_empty()
    }

    /// Every touch sensor of the robot: its own, then those on its first
    /// arm, which sit on the arm's tool point unless their `on` says
    /// otherwise, then those on the arms of `more_arms`. Theirs sit on
    /// "<arm>/tool", or on "<arm>/<link>" for an `on` of "<link>".
    pub fn all_touches(&self) -> Vec<Touch> {
        let own: &[Touch] = match &self.kind {
            RobotKind::Arm(_) => &[],
            _ => self.touches(),
        };
        let on_arm: &[Touch] = match self.arm() {
            Some(a) => &a.touches,
            None => &[],
        };
        let tool = |t: &Touch| Touch {
            on: t.on.clone().or_else(|| Some("tool".into())),
            ..t.clone()
        };
        let mut all = own.to_vec();
        all.extend(on_arm.iter().map(tool));
        for arm in self.more_arms() {
            let prefix = format!("{}/", arm.name.trim());
            let link = |t: &Touch| match t.on.as_deref().map(str::trim) {
                Some(on) if on.starts_with(&prefix) => on.to_owned(),
                Some(on) => format!("{prefix}{on}"),
                None => format!("{prefix}tool"),
            };
            let placed = |t: &Touch| Touch {
                on: Some(link(t)),
                ..t.clone()
            };
            all.extend(arm.touches.iter().map(placed));
        }
        all
    }

    /// Checks the lights, heads, positioning, compass, barometer and touch
    /// sensors. `section`: such as `type.mobile`.
    pub(super) fn check_devices(&self, section: &str) -> anyhow::Result<()> {
        use anyhow::ensure;
        let mount = self.can_mount();
        let heads = self.pan_tilts();
        let lights = self.lights();
        let mut names = Vec::new();
        for l in lights {
            let table = format!("{section}.light");
            check_name(&table, &l.name, lights.len() > 1, &names)?;
            names.push(l.name.as_str());
            let at = thing_at(&table, lights.len(), l.called());
            check_place(&at, l.position, l.on.as_deref(), mount)?;
            check_wire(&at, "light", &l.real)?;
            ensure!(
                l.lumens.is_finite() && l.lumens >= 0.0,
                "{at}.lumens is {}; it must not be below 0",
                l.lumens
            );
            ensure!(
                l.cone > 0.0 && l.cone < 180.0,
                "{at}.cone is {}; it must be more than 0 and less than 180",
                l.cone
            );
            ensure!(
                l.yaw.is_finite() && l.tilt.is_finite(),
                "{at}: yaw and tilt must be plain numbers"
            );
        }
        let mut names = Vec::new();
        for h in heads {
            let table = format!("{section}.pan_tilt");
            check_name(&table, &h.name, true, &names)?;
            names.push(h.name.as_str());
            let at = thing_at(&table, heads.len(), &h.name);
            ensure!(
                h.name != "tool",
                "{at}: \"tool\" is the arm's tool point; give the head another name"
            );
            check_place(&at, h.position, h.on.as_deref(), mount)?;
            check_wire(&at, "pan_tilt", &h.real)?;
            let named = |o: &PanTilt| h.on.as_deref() == Some(o.name.as_str());
            let on_head = heads.iter().any(named);
            ensure!(
                !on_head,
                "{at}.on names a pan-tilt head: a head cannot sit on another head"
            );
            let [left, right] = h.pan;
            ensure!(
                left.is_finite() && right.is_finite() && left <= right && right - left <= 360.0,
                "{at}.pan is {:?}; it must be from right to left, at most 360° apart",
                h.pan
            );
            let [up, down] = h.tilt;
            ensure!(
                up >= -90.0 && down <= 90.0 && up <= down,
                "{at}.tilt is {:?}; it must be from up to down, each from -90 to 90",
                h.tilt
            );
            ensure!(
                h.speed.is_finite() && h.speed > 0.0,
                "{at}.speed is {}; it must be more than 0",
                h.speed
            );
        }
        if let Some(g) = self.gps() {
            let at = format!("{section}.gps");
            ensure!(
                g.noise.is_finite() && g.noise >= 0.0,
                "{at}.noise is {}; it must not be below 0",
                g.noise
            );
            ensure!(
                g.rate > 0.0 && g.rate <= 100.0,
                "{at}.rate is {}; it must be more than 0 and at most 100",
                g.rate
            );
            check_place(&at, g.position, None, mount)?;
            check_wire(&at, "gps", &g.real)?;
        }
        if let Some(c) = self.compass() {
            ensure!(
                c.noise.is_finite() && c.noise >= 0.0,
                "{section}.compass.noise is {}; it must not be below 0",
                c.noise
            );
            check_wire(&format!("{section}.compass"), "compass", &c.real)?;
        }
        if let Some(b) = self.barometer() {
            ensure!(
                b.noise.is_finite() && b.noise >= 0.0,
                "{section}.barometer.noise is {}; it must not be below 0",
                b.noise
            );
            check_wire(&format!("{section}.barometer"), "barometer", &b.real)?;
        }
        let touches = self.all_touches();
        let mut names = Vec::new();
        for t in &touches {
            let table = format!("{section}.touch");
            check_name(&table, &t.name, true, &names)?;
            names.push(t.name.as_str());
            let at = thing_at(&table, touches.len(), &t.name);
            check_place(&at, t.position, t.on.as_deref(), mount)?;
            ensure!(
                t.radius.is_finite() && t.radius > 0.0 && t.radius <= 1.0,
                "{at}.radius is {}; it must be more than 0 and at most 1",
                t.radius
            );
        }
        for (k, a) in self.all_arms().enumerate() {
            let table = match (k, &self.kind) {
                (0, RobotKind::Arm(_)) => section.to_owned(),
                (0, _) => format!("{section}.arm"),
                _ => format!("{section}.more_arms[{:?}]", a.name),
            };
            let at = format!("{table}.force_torque_real");
            check_wire_at(&at, "force_torque", &a.force_torque_real)?;
        }
        self.check_sensing(section)
    }
}

/// Where one of `count` things called `name` is in its file: `table`, and
/// with several, also which one, as `type.mobile.light["front"]`.
fn thing_at(table: &str, count: usize, name: &str) -> String {
    match count {
        1 => table.into(),
        _ => format!("{table}[{name:?}]"),
    }
}

/// Checks the name of one of the things in `table`: needed or not, made of
/// letters, digits and _, and not one of `before`.
fn check_name(table: &str, name: &str, needed: bool, before: &[&str]) -> anyhow::Result<()> {
    if name.trim().is_empty() {
        anyhow::ensure!(
            !needed,
            "{table}: one has no name; each needs one, such as name = \"front\""
        );
        return Ok(());
    }
    anyhow::ensure!(
        name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_'),
        "{table}: the name \"{name}\" may only have letters, digits and _"
    );
    anyhow::ensure!(
        !before.contains(&name),
        "{table}: two are called \"{name}\"; each needs a name of its own"
    );
    Ok(())
}

/// Checks where a thing sits: plain numbers, and something to sit on if its
/// `on` names something. Which links there are, the simulation checks when
/// it reads the models.
fn check_place(at: &str, position: [f64; 3], on: Option<&str>, mount: bool) -> anyhow::Result<()> {
    anyhow::ensure!(
        position.iter().all(|v| v.is_finite()),
        "{at}.position is {position:?}; each of its numbers must be a plain number"
    );
    let Some(on) = on else {
        return Ok(());
    };
    anyhow::ensure!(
        !on.trim().is_empty(),
        "{at}.on is empty; give a link of the robot's arm or 3D model, \"tool\" or a pan-tilt \
         head's name, or leave it out"
    );
    anyhow::ensure!(
        mount,
        "{at}.on is \"{on}\", but the robot has nothing to put it on: no arm, no pan-tilt head \
         and no 3D model; leave out `on`, or give the robot one"
    );
    Ok(())
}

/// A radar, `[[type.mobile.radar]]`: it finds what stands and moves around
/// the robot, how far each is, which way, and how fast it comes nearer.
/// Rain, fog and smoke do not blind it, and it sees glass.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Radar {
    /// To tell several apart, such as "front". One alone may go without: it
    /// is then called "radar".
    #[serde(default)]
    pub name: String,
    /// Where it sits, as for sensors: x ahead, y left, z up, in metres.
    pub position: [f64; 3],
    /// Which way it looks, in degrees: 0 ahead, 90 to the left.
    #[serde(default)]
    pub yaw: f64,
    /// How wide it sees, in degrees.
    #[serde(default = "Radar::default_fov")]
    pub fov: f64,
    /// The farthest it sees, in metres.
    #[serde(default = "Radar::default_range")]
    pub range: f64,
    /// Degrees between its beams: things closer together than that are one.
    #[serde(default = "Radar::default_resolution")]
    pub resolution: f64,
    /// What it sits on, as a sensor's `on`. None: the body.
    #[serde(default)]
    pub on: Option<String>,
    /// Where its points come from on a real robot. Empty: `<name>/points`.
    #[serde(default)]
    pub real: Wire,
}

impl Radar {
    fn default_fov() -> f64 {
        120.0
    }

    fn default_range() -> f64 {
        40.0
    }

    fn default_resolution() -> f64 {
        2.0
    }

    /// Its name: "radar" for one alone without a name.
    pub fn called(&self) -> &str {
        match self.name.trim() {
            "" => "radar",
            name => name,
        }
    }

    /// One in the middle of the robot that looks ahead: what a simulated
    /// robot without one in its file gets, to try it out.
    pub fn usual() -> Self {
        Self {
            name: "radar".into(),
            position: [0.0, 0.0, 0.3],
            yaw: 0.0,
            fov: Self::default_fov(),
            range: Self::default_range(),
            resolution: Self::default_resolution(),
            on: None,
            real: Wire::default(),
        }
    }
}

/// A gas sensor, `[[type.mobile.gas_sensor]]`: how much of one gas is in the
/// air where it is, from the scene's `[[gas]]` sources, in mg/m³ above what
/// the air has anyway.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GasSensor {
    /// The gas that it measures, as the scene's sources name it, such as
    /// "co2" or "methane".
    pub kind: String,
    /// Where it sits, as for sensors.
    #[serde(default = "GasSensor::default_position")]
    pub position: [f64; 3],
    /// Standard deviation of what it reads, in mg/m³.
    #[serde(default = "GasSensor::default_noise")]
    pub noise: f64,
    /// What it sits on, as a sensor's `on`. None: the body.
    #[serde(default)]
    pub on: Option<String>,
    /// Where its reading comes from on a real robot, and how it turns into
    /// mg/m³. Empty: `gas/<kind>`, a std_msgs/Float32.
    #[serde(default)]
    pub real: Wire,
}

impl GasSensor {
    fn default_position() -> [f64; 3] {
        [0.0, 0.0, 0.3]
    }

    /// One for `kind` in the middle of the robot: what a simulated robot
    /// without one in its file gets, to try it out.
    pub fn usual(kind: &str) -> Self {
        Self {
            kind: kind.trim().to_owned(),
            position: Self::default_position(),
            noise: Self::default_noise(),
            on: None,
            real: Wire::default(),
        }
    }

    fn default_noise() -> f64 {
        0.5
    }
}

/// A microphone, `[[type.mobile.microphone]]`: how loud the scene's
/// `[[sound]]` sources are where it is, and which way the loudest is.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Microphone {
    /// Where it sits, as for sensors.
    #[serde(default = "Microphone::default_position")]
    pub position: [f64; 3],
    /// Standard deviation of the loudness, in decibels.
    #[serde(default = "Microphone::default_noise")]
    pub noise: f64,
    /// What it sits on, as a sensor's `on`. None: the body.
    #[serde(default)]
    pub on: Option<String>,
    /// Where its sound, or its loudness in dB as a number, comes from on a
    /// real robot. Empty: `[topics]` audio.
    #[serde(default)]
    pub real: Wire,
}

impl Microphone {
    fn default_position() -> [f64; 3] {
        [0.0, 0.0, 0.4]
    }

    /// One on top of the robot: what a simulated robot without one in its
    /// file gets, to try it out.
    pub fn usual() -> Self {
        Self {
            position: Self::default_position(),
            noise: Self::default_noise(),
            on: None,
            real: Wire::default(),
        }
    }

    fn default_noise() -> f64 {
        1.0
    }
}

/// Wheel encoders, `[type.mobile.encoders]`: how far the wheels or tracks
/// on each side turned, counted in ticks, and how fast each side rolls.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Encoders {
    /// Ticks for one whole turn of a wheel.
    pub ticks_per_rev: u32,
    /// How far off each count is, as a share of how far the wheel turned:
    /// 0.01 for 1 %. Wheels that slip on the floor count their slip too.
    pub noise: f64,
    /// Whether it sends anything.
    pub connected: bool,
    /// The joints of the left and the right wheel on a real robot, as its
    /// sensor_msgs/JointState names them.
    pub joints: [String; 2],
    /// Where the wheels' positions, in radians, come from on a real robot.
    /// Empty: `[topics]` joint_states.
    pub real: Wire,
}

impl Default for Encoders {
    fn default() -> Self {
        Self {
            ticks_per_rev: 1024,
            noise: 0.005,
            connected: true,
            joints: ["left_wheel_joint".into(), "right_wheel_joint".into()],
            real: Wire::default(),
        }
    }
}

/// A battery, `[type.mobile.battery]`: it runs down as time passes and as
/// the robot moves, and charges while the robot stands on one of the
/// scene's `[[dock]]`. Empty, the robot stops until it is charged.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Battery {
    /// How much it holds when full, in watt-hours.
    pub capacity: f64,
    /// What the robot draws while it stands still, in watts: its computer,
    /// its sensors, and a drone's hovering.
    pub idle: f64,
    /// What it draws more for each m/s that it moves, in watts.
    pub per_speed: f64,
    /// How full it is at the start, in percent.
    pub start: f64,
    /// Its voltage when empty and when full, in volts.
    pub volts: [f64; 2],
    /// Where its state comes from on a real robot. Empty: "battery_state",
    /// a sensor_msgs/BatteryState. As a plain number: the percent.
    pub real: Wire,
}

impl Default for Battery {
    /// About a small wheeled robot's: 24 V, 100 Wh.
    fn default() -> Self {
        Self {
            capacity: 100.0,
            idle: 10.0,
            per_speed: 40.0,
            start: 100.0,
            volts: [21.0, 25.2],
            real: Wire::default(),
        }
    }
}

/// An event camera, `[[type.mobile.event_camera]]`: instead of whole
/// pictures, it tells which pixels got brighter or darker since it last
/// looked, as neuromorphic (DVS) cameras do. Still things show nothing;
/// edges that move show up.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EventCamera {
    /// To tell several apart, such as "front". One alone may go without: it
    /// is then called "event_camera".
    #[serde(default)]
    pub name: String,
    /// Where it sits, as for sensors.
    pub position: [f64; 3],
    /// Which way it looks, in degrees: 0 ahead, 90 to the left.
    #[serde(default)]
    pub yaw: f64,
    /// How far it looks down, in degrees.
    #[serde(default)]
    pub tilt: f64,
    /// How wide it sees, in degrees.
    #[serde(default = "EventCamera::default_fov")]
    pub fov: f64,
    /// Pixels across and down.
    #[serde(default = "EventCamera::default_size")]
    pub size: [usize; 2],
    /// How much a pixel's brightness must change before it tells, as the
    /// change of its logarithm: 0.2 is about 20 %.
    #[serde(default = "EventCamera::default_threshold")]
    pub threshold: f64,
    /// The farthest it sees, in metres.
    #[serde(default = "EventCamera::default_range")]
    pub range: f64,
    /// What it sits on, as a sensor's `on`. None: the body.
    #[serde(default)]
    pub on: Option<String>,
    /// Where the number of its events comes from on a real robot. Empty:
    /// `<name>/count`, a std_msgs/Int32.
    #[serde(default)]
    pub real: Wire,
}

impl EventCamera {
    fn default_fov() -> f64 {
        70.0
    }

    fn default_size() -> [usize; 2] {
        [346, 260]
    }

    fn default_threshold() -> f64 {
        0.2
    }

    fn default_range() -> f64 {
        20.0
    }

    /// Its name: "event_camera" for one alone without a name.
    pub fn called(&self) -> &str {
        match self.name.trim() {
            "" => "event_camera",
            name => name,
        }
    }

    /// One at the front of the robot that looks ahead: what a simulated
    /// robot without one in its file gets, to try it out.
    pub fn usual() -> Self {
        Self {
            name: "event_camera".into(),
            position: [0.2, 0.0, 0.4],
            yaw: 0.0,
            tilt: 0.0,
            fov: Self::default_fov(),
            size: Self::default_size(),
            threshold: Self::default_threshold(),
            range: Self::default_range(),
            on: None,
            real: Wire::default(),
        }
    }
}

impl RobotConfig {
    /// The wheel encoders of a robot on wheels or tracks, if it has them.
    pub fn encoders(&self) -> Option<&Encoders> {
        match &self.kind {
            RobotKind::Mobile(m) => m.encoders.as_ref(),
            _ => None,
        }
    }

    /// The robot's battery, if its file gives it one. An arm has none.
    pub fn battery(&self) -> Option<&Battery> {
        match &self.kind {
            RobotKind::Mobile(m) => m.battery.as_ref(),
            RobotKind::Drone(d) => d.battery.as_ref(),
            RobotKind::Legged(l) => l.battery.as_ref(),
            RobotKind::Arm(_) => None,
        }
    }

    /// The robot's event cameras. An arm has none.
    pub fn event_cameras(&self) -> &[EventCamera] {
        match &self.kind {
            RobotKind::Mobile(m) => &m.event_cameras,
            RobotKind::Drone(d) => &d.event_cameras,
            RobotKind::Legged(l) => &l.event_cameras,
            RobotKind::Arm(_) => &[],
        }
    }

    /// Checks the wheel encoders, the battery and the event cameras.
    /// `section`: such as `type.mobile`.
    fn check_power(&self, section: &str) -> anyhow::Result<()> {
        use anyhow::ensure;
        if let Some(e) = self.encoders() {
            let at = format!("{section}.encoders");
            let boat = matches!(&self.kind, RobotKind::Mobile(m) if m.drive == Drive::Boat);
            ensure!(!boat, "{at}: a boat has no wheels to count; leave it out");
            ensure!(
                (1..=1_000_000).contains(&e.ticks_per_rev),
                "{at}.ticks_per_rev is {}; it must be from 1 to 1000000",
                e.ticks_per_rev
            );
            ensure!(
                e.noise.is_finite() && (0.0..=0.5).contains(&e.noise),
                "{at}.noise is {}; it must be from 0 to 0.5",
                e.noise
            );
            let named = e.joints.iter().all(|j| !j.trim().is_empty());
            ensure!(
                named,
                "{at}.joints: give the left and the right wheel's joint"
            );
            check_wire(&at, "encoders", &e.real)?;
        }
        if let Some(b) = self.battery() {
            let at = format!("{section}.battery");
            ensure!(
                b.capacity.is_finite() && b.capacity > 0.0,
                "{at}.capacity is {}; it must be more than 0",
                b.capacity
            );
            let draws = [b.idle, b.per_speed];
            ensure!(
                draws.iter().all(|w| w.is_finite() && *w >= 0.0),
                "{at}: idle and per_speed must not be below 0"
            );
            ensure!(
                (0.0..=100.0).contains(&b.start),
                "{at}.start is {}; it must be from 0 to 100",
                b.start
            );
            let [empty, full] = b.volts;
            ensure!(
                empty.is_finite() && full.is_finite() && 0.0 <= empty && empty <= full,
                "{at}.volts is {:?}; give the voltage when empty, then when full",
                b.volts
            );
            check_wire(&at, "battery", &b.real)?;
        }
        let mount = self.can_mount();
        let cameras = self.event_cameras();
        let mut names = Vec::new();
        for c in cameras {
            let table = format!("{section}.event_camera");
            check_name(&table, &c.name, cameras.len() > 1, &names)?;
            names.push(c.name.as_str());
            let at = thing_at(&table, cameras.len(), c.called());
            check_place(&at, c.position, c.on.as_deref(), mount)?;
            ensure!(
                c.fov > 0.0 && c.fov < 180.0,
                "{at}.fov is {}; it must be more than 0 and less than 180",
                c.fov
            );
            let [w, h] = c.size;
            ensure!(
                (1..=4096).contains(&w) && (1..=4096).contains(&h),
                "{at}.size is {:?}; each must be from 1 to 4096 pixels",
                c.size
            );
            ensure!(
                c.threshold > 0.0 && c.threshold <= 2.0,
                "{at}.threshold is {}; it must be more than 0 and at most 2",
                c.threshold
            );
            ensure!(
                c.range.is_finite() && c.range > 0.0,
                "{at}.range is {}; it must be more than 0",
                c.range
            );
            ensure!(
                c.yaw.is_finite() && c.tilt.is_finite(),
                "{at}: yaw and tilt must be plain numbers"
            );
            check_wire(&at, "event_camera", &c.real)?;
        }
        Ok(())
    }
}

impl RobotConfig {
    /// The robot's radars. An arm has none.
    pub fn radars(&self) -> &[Radar] {
        match &self.kind {
            RobotKind::Mobile(m) => &m.radars,
            RobotKind::Drone(d) => &d.radars,
            RobotKind::Legged(l) => &l.radars,
            RobotKind::Arm(_) => &[],
        }
    }

    /// The robot's gas sensors. An arm has none.
    pub fn gas_sensors(&self) -> &[GasSensor] {
        match &self.kind {
            RobotKind::Mobile(m) => &m.gas_sensors,
            RobotKind::Drone(d) => &d.gas_sensors,
            RobotKind::Legged(l) => &l.gas_sensors,
            RobotKind::Arm(_) => &[],
        }
    }

    /// The robot's microphones, which hear the scene's sounds. An arm has
    /// none.
    pub fn microphones(&self) -> &[Microphone] {
        match &self.kind {
            RobotKind::Mobile(m) => &m.microphones,
            RobotKind::Drone(d) => &d.microphones,
            RobotKind::Legged(l) => &l.microphones,
            RobotKind::Arm(_) => &[],
        }
    }

    /// Checks the radars, gas sensors and microphones, then the encoders,
    /// battery and event cameras. `section`: such as `type.mobile`.
    fn check_sensing(&self, section: &str) -> anyhow::Result<()> {
        use anyhow::ensure;
        let mount = self.can_mount();
        let radars = self.radars();
        let mut names = Vec::new();
        for r in radars {
            let table = format!("{section}.radar");
            check_name(&table, &r.name, radars.len() > 1, &names)?;
            names.push(r.name.as_str());
            let at = thing_at(&table, radars.len(), r.called());
            check_place(&at, r.position, r.on.as_deref(), mount)?;
            ensure!(
                r.fov > 0.0 && r.fov <= 360.0,
                "{at}.fov is {}; it must be more than 0 and at most 360",
                r.fov
            );
            ensure!(
                r.range.is_finite() && r.range > 0.0 && r.range <= 500.0,
                "{at}.range is {}; it must be more than 0 and at most 500",
                r.range
            );
            ensure!(
                r.resolution >= 0.1 && r.resolution <= r.fov,
                "{at}.resolution is {}; it must be at least 0.1 and at most its fov",
                r.resolution
            );
            ensure!(r.yaw.is_finite(), "{at}.yaw must be a plain number");
            check_wire(&at, "radar", &r.real)?;
        }
        for g in self.gas_sensors() {
            let at = format!("{section}.gas_sensor");
            let kind = g.kind.trim();
            ensure!(
                !kind.is_empty(),
                "{at}: kind is empty; give the gas that it measures, such as kind = \"co2\""
            );
            ensure!(
                kind.chars().all(|c| c.is_ascii_alphanumeric() || c == '_'),
                "{at}: the kind \"{kind}\" may only have letters, digits and _"
            );
            check_place(&at, g.position, g.on.as_deref(), mount)?;
            ensure!(
                g.noise.is_finite() && g.noise >= 0.0,
                "{at}.noise is {}; it must not be below 0",
                g.noise
            );
            check_wire(&at, "gas_sensor", &g.real)?;
        }
        for m in self.microphones() {
            let at = format!("{section}.microphone");
            check_place(&at, m.position, m.on.as_deref(), mount)?;
            ensure!(
                m.noise.is_finite() && m.noise >= 0.0,
                "{at}.noise is {}; it must not be below 0",
                m.noise
            );
            check_wire(&at, "microphone", &m.real)?;
        }
        self.check_power(section)
    }
}

/// How a device's readings come from a real robot, or its commands go to
/// one: the topic, the message type on it, and for plain numbers how they
/// turn into the device's unit. Empty: the device's usual topic and message.
/// In a robot file: `real = { topic = "gas/ppm", message = "std_msgs/Float32",
/// scale = 1.8 }`.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Wire {
    /// The ROS 2 topic. Empty: the device's usual topic.
    pub topic: String,
    /// The message type, such as "std_msgs/Float32": one of `wire_messages`
    /// for the device. Empty: the first of them.
    pub message: String,
    /// A plain number from the robot is multiplied by this, then `offset` is
    /// added; a command is turned back the same way.
    pub scale: f64,
    pub offset: f64,
}

impl Default for Wire {
    fn default() -> Self {
        Self {
            topic: String::new(),
            message: String::new(),
            scale: 1.0,
            offset: 0.0,
        }
    }
}

impl Wire {
    /// Whether nothing is chosen: the device's usual topic and message.
    pub fn is_usual(&self) -> bool {
        *self == Self::default()
    }

    /// What a plain number `raw` from the robot means in the device's unit.
    pub fn reading(&self, raw: f64) -> f64 {
        raw * self.scale + self.offset
    }

    /// The plain number to send the robot for `value` in the device's unit:
    /// `reading` turned back.
    pub fn command(&self, value: f64) -> f64 {
        if self.scale == 0.0 {
            value
        } else {
            (value - self.offset) / self.scale
        }
    }

    /// The message type to use for device `key`: `message`, or the first of
    /// `wire_messages(key)`.
    pub fn message_for(&self, key: &str) -> &str {
        match self.message.trim() {
            "" => wire_messages(key).first().copied().unwrap_or(""),
            message => message,
        }
    }
}

/// The message types that device `key` can use on a real robot, the usual
/// one first. Keys are the robot file's: "gps", "compass", "barometer",
/// "radar", "gas_sensor", "microphone", "light", "pan_tilt", "encoders",
/// "battery", "event_camera", and "force_torque" for an arm's force-torque
/// sensor.
pub fn wire_messages(key: &str) -> &'static [&'static str] {
    match key {
        "gps" => &["sensor_msgs/NavSatFix"],
        "compass" => &[
            "sensor_msgs/MagneticField",
            "std_msgs/Float64",
            "sensor_msgs/Imu",
        ],
        "barometer" => &[
            "sensor_msgs/FluidPressure",
            "std_msgs/Float64",
            "std_msgs/Float32",
        ],
        "radar" => &["sensor_msgs/PointCloud2"],
        "gas_sensor" => &["std_msgs/Float32", "std_msgs/Float64", "std_msgs/Int32"],
        "microphone" => &[
            "audio_common_msgs/AudioData",
            "std_msgs/Float32",
            "std_msgs/Float64",
        ],
        "light" => &[
            "std_msgs/Float32",
            "std_msgs/Float64",
            "std_msgs/Bool",
            "std_msgs/UInt8",
        ],
        "pan_tilt" => &[
            "trajectory_msgs/JointTrajectory",
            "std_msgs/Float64MultiArray",
            "sensor_msgs/JointState",
        ],
        "force_torque" => &["geometry_msgs/WrenchStamped", "geometry_msgs/Wrench"],
        "encoders" => &["sensor_msgs/JointState"],
        "battery" => &[
            "sensor_msgs/BatteryState",
            "std_msgs/Float32",
            "std_msgs/Float64",
        ],
        "event_camera" => &["std_msgs/Int32", "std_msgs/Float32", "std_msgs/Float64"],
        _ => &[],
    }
}

/// Whether `message` carries plain numbers, which `Wire::scale` and
/// `Wire::offset` turn: one of std_msgs.
pub fn wire_is_number(message: &str) -> bool {
    message.trim().starts_with("std_msgs/")
}

impl RobotConfig {
    /// How the device of kind `key` (as `wire_messages` takes it) talks to
    /// a real robot: the `index`th of its kind in the robot file. GPS,
    /// compass, barometer, encoders and battery are one each: their `index`
    /// does not count.
    /// A force-torque sensor's `index` is its arm's in `all_arms`.
    pub fn wire(&self, key: &str, index: usize) -> Option<&Wire> {
        match key {
            "gps" => self.gps().map(|g| &g.real),
            "compass" => self.compass().map(|c| &c.real),
            "barometer" => self.barometer().map(|b| &b.real),
            "radar" => self.radars().get(index).map(|r| &r.real),
            "gas_sensor" => self.gas_sensors().get(index).map(|g| &g.real),
            "microphone" => self.microphones().get(index).map(|m| &m.real),
            "light" => self.lights().get(index).map(|l| &l.real),
            "pan_tilt" => self.pan_tilts().get(index).map(|h| &h.real),
            "force_torque" => self.all_arms().nth(index).map(|a| &a.force_torque_real),
            "encoders" => self.encoders().map(|e| &e.real),
            "battery" => self.battery().map(|b| &b.real),
            "event_camera" => self.event_cameras().get(index).map(|c| &c.real),
            _ => None,
        }
    }

    /// The topic that the `index`th device of kind `key` uses on a real
    /// robot when its `real.topic` is empty, for `message`: `[topics]` gps,
    /// compass and barometer; `<name>/points` for a radar, `gas/<kind>` for
    /// a gas sensor, `<name>/brightness` for a light, and
    /// `<name>/joint_trajectory` for a head, "force_torque" for the first
    /// arm's force-torque sensor and `<arm name>/force_torque` for those of
    /// `more_arms`. A microphone's sound comes on
    /// `[topics]` audio, its loudness as a number on "loudness" (the second
    /// one's on "loudness_2", and so on). Wheel encoders are on `[topics]`
    /// joint_states, a battery on "battery_state" and an event camera's
    /// count on `<name>/count`. Empty without such a device.
    pub fn usual_topic(&self, key: &str, index: usize, message: &str) -> String {
        let topics = &self.topics;
        let sound = message.trim() == "audio_common_msgs/AudioData";
        match key {
            "gps" => topics.gps.trim().to_owned(),
            "compass" => topics.compass.trim().to_owned(),
            "barometer" => topics.barometer.trim().to_owned(),
            "radar" => (self.radars().get(index))
                .map(|r| format!("{}/points", r.called()))
                .unwrap_or_default(),
            "gas_sensor" => (self.gas_sensors().get(index))
                .map(|g| format!("gas/{}", g.kind.trim()))
                .unwrap_or_default(),
            "microphone" if self.microphones().len() <= index => String::new(),
            "microphone" if sound => topics.audio.trim().to_owned(),
            "microphone" => match index {
                0 => "loudness".to_owned(),
                _ => format!("loudness_{}", index + 1),
            },
            "light" => (self.lights().get(index))
                .map(|l| format!("{}/brightness", l.called()))
                .unwrap_or_default(),
            "pan_tilt" => (self.pan_tilts().get(index))
                .map(|h| format!("{}/joint_trajectory", h.name.trim()))
                .unwrap_or_default(),
            "force_torque" => match (index, self.arm()) {
                (0, Some(_)) => "force_torque".to_owned(),
                _ => (index.checked_sub(1))
                    .and_then(|k| self.more_arms().get(k))
                    .map(|a| format!("{}/force_torque", a.name.trim()))
                    .unwrap_or_default(),
            },
            "encoders" if self.encoders().is_some() => topics.joint_states.trim().to_owned(),
            "battery" if self.battery().is_some() => "battery_state".to_owned(),
            "event_camera" => (self.event_cameras().get(index))
                .map(|c| format!("{}/count", c.called()))
                .unwrap_or_default(),
            _ => String::new(),
        }
    }

    /// The message type that the `index`th device of kind `key` uses on a
    /// real robot: its `real.message`, or else the usual one. A compass on
    /// the `[topics]` topic, when it ends in "heading", sends
    /// std_msgs/Float64, as before.
    /// Empty without such a device.
    pub fn wire_message(&self, key: &str, index: usize) -> &str {
        let Some(wire) = self.wire(key, index) else {
            return "";
        };
        // As before `real`: a compass on `[topics]` "…heading" sends a number.
        // A topic chosen in `real` has its message chosen there too.
        let usual = key == "compass" && wire.message.trim().is_empty();
        let older = wire.topic.trim().is_empty() && self.topics.compass.ends_with("heading");
        if usual && older {
            "std_msgs/Float64"
        } else {
            wire.message_for(key)
        }
    }

    /// The topic that the `index`th device of kind `key` uses on a real
    /// robot: its `real.topic`, or else the usual one. Empty without such
    /// a device.
    pub fn wire_topic(&self, key: &str, index: usize) -> String {
        let Some(wire) = self.wire(key, index) else {
            return String::new();
        };
        match wire.topic.trim() {
            "" => self.usual_topic(key, index, self.wire_message(key, index)),
            topic => topic.to_owned(),
        }
    }
}

/// Checks how a device of kind `key` talks to a real robot: a message that
/// it can use, and plain numbers to turn its readings.
fn check_wire(at: &str, key: &str, wire: &Wire) -> anyhow::Result<()> {
    check_wire_at(&format!("{at}.real"), key, wire)
}

/// As `check_wire`, for the table at `at`, such as `type.arm.force_torque_real`.
fn check_wire_at(at: &str, key: &str, wire: &Wire) -> anyhow::Result<()> {
    let messages = wire_messages(key);
    let message = wire.message.trim();
    anyhow::ensure!(
        message.is_empty() || messages.contains(&message),
        "{at}.message is \"{message}\"; it must be one of {}",
        messages.join(", ")
    );
    anyhow::ensure!(
        wire.scale.is_finite() && wire.scale != 0.0,
        "{at}.scale is {}; it must be a plain number other than 0",
        wire.scale
    );
    anyhow::ensure!(
        wire.offset.is_finite(),
        "{at}.offset is {}; it must be a plain number",
        wire.offset
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::RobotConfig;

    #[test]
    fn gas_sensors_and_microphones_sit_where_on_says() -> anyhow::Result<()> {
        let sensing = "\n[[type.mobile.gas_sensor]]\nkind = \"co2\"\non = \"tool\"\n\
                       \n[[type.mobile.microphone]]\nposition = [0.0, 0.0, 0.1]\n";
        let arm = include_str!("../../../../robots/amr_arm.toml");
        let cfg = RobotConfig::parse(&format!("{arm}{sensing}"))?;
        assert_eq!(cfg.gas_sensors()[0].on.as_deref(), Some("tool"));
        assert!(cfg.microphones()[0].on.is_none());
        // A robot without an arm, head or 3D model has nothing to put it on.
        let amr = include_str!("../../../../robots/amr.toml");
        let error = match RobotConfig::parse(&format!("{amr}{sensing}")) {
            Ok(_) => String::new(),
            Err(e) => format!("{e:#}"),
        };
        assert!(error.contains("nothing to put it on"), "{error}");
        Ok(())
    }

    #[test]
    fn a_device_may_say_how_it_talks_to_a_real_robot() -> anyhow::Result<()> {
        let amr = include_str!("../../../../robots/amr.toml");
        let gas = "\n[[type.mobile.gas_sensor]]\nkind = \"co2\"\n";
        let cfg = RobotConfig::parse(&format!("{amr}{gas}"))?;
        assert!(cfg.gas_sensors()[0].real.is_usual());
        assert_eq!(cfg.wire_topic("gas_sensor", 0), "gas/co2");
        assert_eq!(cfg.wire_message("gas_sensor", 0), "std_msgs/Float32");
        let chosen = "real = { topic = \"air/co2\", message = \"std_msgs/Int32\", scale = 2.0 }\n";
        let cfg = RobotConfig::parse(&format!("{amr}{gas}{chosen}"))?;
        assert_eq!(cfg.wire_topic("gas_sensor", 0), "air/co2");
        assert_eq!(cfg.wire_message("gas_sensor", 0), "std_msgs/Int32");
        let wire = &cfg.gas_sensors()[0].real;
        assert!(!wire.is_usual());
        assert_eq!(wire.reading(10.0), 20.0);
        assert_eq!(wire.command(20.0), 10.0);
        // A message that the device cannot use, or a scale of 0, is wrong.
        for wrong in ["message = \"sensor_msgs/Imu\"", "scale = 0.0"] {
            let text = format!("{amr}{gas}real = {{ {wrong} }}\n");
            assert!(RobotConfig::parse(&text).is_err(), "{wrong}");
        }
        Ok(())
    }

    #[test]
    fn a_wrist_force_torque_sensor_may_say_how_it_talks() -> anyhow::Result<()> {
        let arm = include_str!("../../../../robots/amr_arm.toml");
        let cfg = RobotConfig::parse(arm)?;
        assert_eq!(cfg.wire_topic("force_torque", 0), "force_torque");
        let usual = cfg.wire_message("force_torque", 0);
        assert_eq!(usual, "geometry_msgs/WrenchStamped");
        let real = "\n[type.mobile.arm.force_torque_real]\ntopic = \"ft/wrench\"\n\
                    message = \"geometry_msgs/Wrench\"\n";
        let cfg = RobotConfig::parse(&format!("{arm}{real}"))?;
        assert_eq!(cfg.wire_topic("force_torque", 0), "ft/wrench");
        assert_eq!(cfg.wire_message("force_torque", 0), "geometry_msgs/Wrench");
        let wrong = "\n[type.mobile.arm.force_torque_real]\nmessage = \"std_msgs/Float32\"\n";
        let error = match RobotConfig::parse(&format!("{arm}{wrong}")) {
            Ok(_) => String::new(),
            Err(e) => format!("{e:#}"),
        };
        assert!(error.contains("force_torque_real.message"), "{error}");
        Ok(())
    }

    #[test]
    fn encoders_battery_and_event_cameras_are_read_and_checked() -> anyhow::Result<()> {
        let amr = include_str!("../../../../robots/amr.toml");
        let more = "\n[type.mobile.encoders]\nticks_per_rev = 2048\n\
                    \n[type.mobile.battery]\ncapacity = 50.0\nstart = 80.0\n\
                    \n[[type.mobile.event_camera]]\nposition = [0.3, 0.0, 0.4]\n";
        let cfg = RobotConfig::parse(&format!("{amr}{more}"))?;
        assert_eq!(cfg.encoders().map(|e| e.ticks_per_rev), Some(2048));
        assert_eq!(cfg.battery().map(|b| b.start), Some(80.0));
        assert_eq!(cfg.event_cameras()[0].size, [346, 260]);
        assert_eq!(cfg.event_cameras()[0].called(), "event_camera");
        assert_eq!(cfg.wire_topic("encoders", 0), "joint_states");
        assert_eq!(cfg.wire_message("encoders", 0), "sensor_msgs/JointState");
        assert_eq!(cfg.wire_topic("battery", 0), "battery_state");
        assert_eq!(cfg.wire_message("battery", 0), "sensor_msgs/BatteryState");
        assert_eq!(cfg.wire_topic("event_camera", 0), "event_camera/count");
        assert_eq!(cfg.wire_message("event_camera", 0), "std_msgs/Int32");
        // Without them, nothing.
        let plain = RobotConfig::parse(amr)?;
        assert!(plain.encoders().is_none() && plain.battery().is_none());
        assert_eq!(plain.wire_topic("battery", 0), "");
        let wrong = [
            "\n[type.mobile.encoders]\nticks_per_rev = 0\n",
            "\n[type.mobile.battery]\nstart = 120.0\n",
            "\n[type.mobile.battery]\nvolts = [25.0, 20.0]\n",
            "\n[[type.mobile.event_camera]]\nposition = [0.0, 0.0, 0.3]\nthreshold = 0.0\n",
        ];
        for wrong in wrong {
            assert!(
                RobotConfig::parse(&format!("{amr}{wrong}")).is_err(),
                "{wrong}"
            );
        }
        Ok(())
    }
}
