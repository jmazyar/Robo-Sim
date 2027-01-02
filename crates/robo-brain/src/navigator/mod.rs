//! Drives wheeled robots and drones to a goal: maps with the laser scanner,
//! plans with A*, follows the path, and brakes for anything in the way.

mod drive;
mod dwa;
mod locate;

use crate::particles::Particles;
use crate::{Brain, GridMap, NoWay, SENSOR_TIMEOUT, State, Workings};
use nalgebra::{Isometry2, Quaternion, UnitQuaternion, Vector2};
use robo_msgs::{
    Command, Drive, Drone, Legged, Lidar, Mobile, Obstacle, ObstacleShape, Odometry, Pose,
    RangeSensor, Sensors,
};
use robo_msgs::{Localization, MapMethod, Navigation};
use std::collections::VecDeque;
use std::f64::consts::PI;

const REPLAN_EVERY: f64 = 0.3;
/// Why it does not move, when it is to use a map that it was not given.
const NO_SAVED_MAP: &str = "It is to use a saved map, but was given none. Load a map first.";
const NO_TRUE_MAP: &str = "It is to use the scene's true map, which only the simulation has.";
/// While there is no way, it plans again less often, up to this: the search
/// may cover the whole map.
const BLOCKED_REPLAN: f64 = 1.0;
/// Range sensors that look further down than this, in degrees, see the floor.
const LEVEL: f64 = 5.0;
const GOAL_TOLERANCE: f64 = 0.08;
const YAW_TOLERANCE: f64 = 0.04;
/// Distance kept to obstacles beyond the robot's own radius when braking.
const BRAKE_MARGIN: f64 = 0.08;
/// Seconds from a change in front of the robot until it brakes: a laser scan
/// takes 0.1 s, and the network and the motors need some time as well.
const REACTION: f64 = 0.2;
/// Added to the robot's radius when planning, because neither the map nor the
/// driving is exact.
const PLAN_MARGIN: f64 = 0.05;
/// How fast it backs out of a place that is too tight to turn.
const BACK_OFF: f64 = 0.15;
/// How far along the path the robot aims. Small robots aim closer, because they
/// also pass closer to corners.
const LOOKAHEAD: [f64; 2] = [0.2, 0.6];
/// How long the robot backs off after its bumper was pressed.
const BUMPED: f64 = 1.0;
/// For this long after the robot said where it is, its scans need not.
const TOLD: f64 = 2.0;
/// Scans between two searches for its position, which take a while.
const SEARCH_EVERY: u32 = 20;
/// Scans in a row that do not fit the map at all, before it searches.
const DOUBTS: u32 = 5;
/// How fast a robot that cannot tell where it stands turns on the spot, for
/// another view, in rad/s.
const LOOK_AROUND: f64 = 0.3;

#[derive(Clone, Copy, PartialEq)]
enum Motion {
    /// Must point where it drives.
    Differential,
    Omni,
    Flying,
}

pub struct Navigator {
    motion: Motion,
    radius: f64,
    /// Half the length and width, for robots that are not round.
    half: Option<[f64; 2]>,
    max_speed: f64,
    /// For robots that walk sideways more slowly than ahead.
    max_sideways: f64,
    max_accel: f64,
    max_turn: f64,
    /// The tightest turn that it can make, as a radius in metres: 0 for
    /// robots that turn on the spot. Cars turn only while they move.
    min_radius: f64,
    /// A car backs up, steering the other way, to turn towards a point too
    /// close beside it.
    reversing: bool,
    max_climb: f64,
    cruise_height: f64,
    /// The laser scanners that it maps, finds itself and avoids obstacles
    /// with. Empty: it has none.
    scanners: Vec<Scanner>,
    /// How tall the robot is, to know what it can hit.
    height: f64,
    /// Only used without a laser scanner.
    obstacles: Vec<Obstacle>,
    /// Areas that the path keeps out of, as `Brain::set_keep_out` gives them.
    keep_out: Vec<[f64; 4]>,
    /// Ground too steep to go on, as `Brain::set_steep` gives it.
    steep: Vec<[f64; 4]>,
    /// Other robots, as `Brain::set_others` gives them.
    others: Vec<[f64; 3]>,
    /// Where the robot can go, as `Brain::set_area` gives it.
    area: Option<[f64; 4]>,
    /// The range sensors, and where their newest readings found something,
    /// in the robot's frame.
    range_sensors: Vec<RangeSensor>,
    near: Vec<Vector2<f64>>,

    /// Recent poses, to know where the robot was when a scan was taken.
    odoms: VecDeque<Odometry>,
    /// For robots with an IMU: its turns since the last odometry.
    gyro: Option<Gyro>,
    /// The last odometry as it came, and with the turns from the gyro.
    fused: Option<(Isometry2<f64>, Isometry2<f64>)>,
    /// Kept between scans, so that taking them in allocates nothing.
    buffers: locate::Buffers,
    odom_at: f64,
    scan_at: f64,
    map: Option<GridMap>,
    /// From where the robot says it is to where it is on the map.
    correction: Isometry2<f64>,
    /// Where the robot said it was at the last correction.
    corrected_at: Option<Isometry2<f64>>,
    /// A map it was given, to start from.
    known: Option<GridMap>,
    /// It does not know yet where on the map it is.
    finding: bool,
    /// Scans since the last search for its position.
    since_search: u32,
    /// Scans in a row that did not fit the map.
    doubts: u32,
    /// When the robot last said itself where it is on its map.
    told_at: f64,
    /// Odometry is not corrected.
    odometry_only: bool,
    /// Where it bumped into something.
    bumps: Vec<[f64; 2]>,
    pressed: bool,
    /// Backs off until then, in this direction in its own frame.
    backing: Option<(f64, Vector2<f64>)>,
    reason: Option<String>,
    /// Why the last plan found no way.
    no_way: Option<NoWay>,

    goal: Option<Pose>,
    path: Vec<[f64; 2]>,
    planned_at: f64,
    /// Seconds between plans.
    replan_every: f64,
    state: State,
    /// Last commanded velocity in the robot's frame, to limit acceleration.
    velocity: Vector2<f64>,
    thought_at: f64,

    /// How it maps, finds itself, plans and drives.
    nav: Navigation,
    /// The guesses of the particle filter, for `Localization::Particles`.
    particles: Option<Particles>,
    /// What the methods tried, while it is asked for.
    workings: Option<Workings>,
}

impl Navigator {
    pub fn for_mobile(m: &Mobile) -> Self {
        // Cars, tracks and boats, too, must point where they drive.
        let motion = match m.drive {
            Drive::Omni => Motion::Omni,
            _ => Motion::Differential,
        };
        Self {
            min_radius: m.min_turn_radius(),
            height: m.size[2] + 0.4 * m.wheel_radius,
            range_sensors: connected(&m.ranges),
            half: Some([m.size[0] / 2.0, m.size[1] / 2.0]),
            gyro: m.imu.map(|_| Gyro::default()),
            ..Self::new(
                motion,
                m.radius(),
                m.max_speed,
                m.max_accel,
                m.max_turn,
                &m.lidars,
            )
        }
    }

    pub fn for_legged(l: &Legged) -> Self {
        // Most walk best forward and back in their usual mode, and turn.
        let sideways = if l.plan_sideways { l.max_sideways } else { 0.0 };
        let motion = if sideways > 0.0 {
            Motion::Omni
        } else {
            Motion::Differential
        };
        Self {
            max_sideways: sideways,
            height: l.size[2],
            range_sensors: connected(&l.ranges),
            half: Some([l.size[0] / 2.0, l.size[1] / 2.0]),
            gyro: l.imu.map(|_| Gyro::default()),
            ..Self::new(
                motion,
                l.radius(),
                l.max_speed,
                l.max_accel,
                l.max_turn,
                &l.lidars,
            )
        }
    }

    pub fn for_drone(d: &Drone) -> Self {
        Self {
            max_climb: d.max_climb,
            cruise_height: d.cruise_height,
            range_sensors: connected(&d.ranges),
            ..Self::new(
                Motion::Flying,
                d.radius(),
                d.max_speed,
                d.max_accel,
                1.0,
                &d.lidars,
            )
        }
    }

    fn new(
        motion: Motion,
        radius: f64,
        speed: f64,
        accel: f64,
        turn: f64,
        lidars: &[Lidar],
    ) -> Self {
        Self {
            motion,
            radius,
            half: None,
            max_speed: speed,
            max_sideways: f64::INFINITY,
            max_accel: accel,
            max_turn: turn,
            min_radius: 0.0,
            reversing: false,
            max_climb: 0.0,
            cruise_height: 0.0,
            scanners: scanners(lidars),
            height: 0.3,
            obstacles: Vec::new(),
            keep_out: Vec::new(),
            steep: Vec::new(),
            others: Vec::new(),
            area: None,
            range_sensors: Vec::new(),
            near: Vec::new(),
            odoms: VecDeque::new(),
            gyro: None,
            fused: None,
            buffers: locate::Buffers::default(),
            odom_at: f64::NEG_INFINITY,
            scan_at: f64::NEG_INFINITY,
            map: None,
            correction: Isometry2::identity(),
            corrected_at: None,
            known: None,
            finding: false,
            since_search: 0,
            doubts: 0,
            told_at: f64::NEG_INFINITY,
            odometry_only: false,
            bumps: Vec::new(),
            pressed: false,
            backing: None,
            reason: None,
            no_way: None,
            goal: None,
            path: Vec::new(),
            planned_at: f64::NEG_INFINITY,
            replan_every: REPLAN_EVERY,
            state: State::NoSensors,
            velocity: Vector2::zeros(),
            thought_at: f64::NEG_INFINITY,
            nav: Navigation::default(),
            particles: None,
            workings: None,
        }
    }

    /// Maps, finds itself, plans and drives as `nav` says.
    pub fn with(mut self, nav: Navigation) -> Self {
        // Only scan matching corrects odometry the usual way. Particles do it
        // their own way, and the true position comes as if the robot said it.
        self.odometry_only = nav.localization != Localization::ScanMatching;
        self.nav = nav;
        self
    }

    /// A map that it must be given is missing.
    fn map_missing(&self) -> bool {
        matches!(self.nav.mapping, MapMethod::Saved | MapMethod::Known) && self.known.is_none()
    }

    /// Without a laser scanner, the map starts from the one it was given, and
    /// holds the obstacles that were given.
    fn draw_known_map(&mut self, at: [f64; 2], height: f64) {
        let area = self.area;
        let mut map = self.known.clone().unwrap_or_else(|| new_map(at, area));
        for p in &self.bumps {
            map.block(*p);
        }
        let (low, high) = match self.motion {
            Motion::Flying => (height - 0.4, height + 0.4),
            _ => (0.05, self.height),
        };
        for o in &self.obstacles {
            let [x, y, z] = o.position;
            let ([l, w], h) = match &o.shape {
                ObstacleShape::Box([l, w, h]) => ([*l, *w], *h),
                ObstacleShape::Cylinder { radius, height } => ([2.0 * radius; 2], *height),
                // Too detailed to flatten; needs a laser scanner.
                ObstacleShape::Mesh { .. } => continue,
            };
            if z + h / 2.0 < low || z - h / 2.0 > high {
                continue;
            }
            block_area(&mut map, [x, y], [l, w], o.yaw);
        }
        self.map = Some(map);
    }

    fn lookahead(&self) -> f64 {
        // A car aims farther, beyond the circle that it turns on.
        (1.7 * self.radius)
            .clamp(LOOKAHEAD[0], LOOKAHEAD[1])
            .max(self.min_radius)
    }
}

impl Brain for Navigator {
    fn sense(&mut self, sensors: &Sensors, now: f64) {
        if let (Some(gyro), Some(imu)) = (&mut self.gyro, &sensors.imu) {
            let t = imu.header.stamp.secs();
            if let Some(was) = gyro.at {
                gyro.turned += imu.angular_velocity[2] * (t - was).clamp(0.0, 0.2);
            }
            gyro.at = Some(t);
            gyro.heard = now;
        }
        if let Some(odom) = &sensors.odom {
            self.odom_at = now;
            let odom = self.fuse(odom.clone(), now);
            self.odoms.push_back(odom);
            if self.odoms.len() > 50 {
                self.odoms.pop_front();
            }
        }
        if let Some(located) = &sensors.located {
            let t = located.header.stamp.secs();
            let off = |o: &&Odometry| (o.header.stamp.secs() - t).abs();
            if let Some(odom) = self.odoms.iter().min_by(|a, b| off(a).total_cmp(&off(b))) {
                let odom = flat(&odom.pose);
                self.correction = flat(&located.pose) * odom.inverse();
                self.corrected_at = Some(odom);
                self.told_at = now;
                self.finding = false;
                self.reason = None;
                // The particles start again around where it was told it is.
                self.particles = None;
            }
        }
        if self.scanners.iter().any(|s| s.scan_in(sensors).is_some()) {
            self.scan_at = now;
            self.add_scans_to_map(sensors, now);
            for s in &mut self.scanners {
                if let Some(scan) = s.scan_in(sensors) {
                    s.hits.clear();
                    s.hits.extend(scan.hits());
                    s.heard = now;
                }
            }
        }
        // What a scanner that went silent saw is not in the way any more.
        for s in &mut self.scanners {
            s.fresh = now - s.heard < SENSOR_TIMEOUT;
        }
        if !sensors.ranges.is_empty() {
            // Only what is within reach counts. A sensor not heard from yet
            // has no reach.
            let within = |r: &robo_msgs::Range| {
                r.max_range > 0.0 && (r.min_range..=r.max_range).contains(&r.range)
            };
            // Those that look down see the floor, which is not in the way.
            self.near = (sensors.ranges.iter().zip(&self.range_sensors))
                .filter(|(r, s)| within(r) && s.tilt.abs() <= LEVEL)
                .map(|(r, s)| {
                    let a = s.yaw.to_radians();
                    let at = Vector2::new(s.position[0], s.position[1]);
                    at + Vector2::new(a.cos(), a.sin()) * f64::from(r.range)
                })
                .collect();
            self.add_ranges_to_map(&sensors.ranges);
        }
        if let Some(pressed) = sensors.bumper {
            if pressed && !self.pressed {
                self.bumped(now);
            }
            self.pressed = pressed;
        }
    }

    fn reason(&self) -> Option<&str> {
        let blocked = self.no_way.filter(|_| self.state == State::Blocked);
        let missing = match self.nav.mapping {
            _ if self.state != State::Blocked || !self.map_missing() => None,
            MapMethod::Known => Some(NO_TRUE_MAP),
            _ => Some(NO_SAVED_MAP),
        };
        (self.reason.as_deref())
            .or(missing)
            .or_else(|| blocked.and_then(NoWay::says))
    }

    fn set_map(&mut self, map: GridMap) {
        self.known = Some(map.clone());
        self.map = Some(map);
    }

    fn find_position(&mut self) {
        if self.scanners.is_empty() {
            return;
        }
        match (self.nav.localization, &self.map) {
            (Localization::ScanMatching, Some(_)) => {
                self.finding = true;
                self.since_search = 0;
                self.reason = None;
            }
            (Localization::Particles, Some(map)) => {
                // Guesses everywhere, until they agree.
                let here = self.correction * self.corrected_at.unwrap_or(Isometry2::identity());
                self.particles = Some(Particles::everywhere(map, here));
                self.finding = true;
                self.reason = None;
            }
            // Odometry alone cannot search, and the true position needs none.
            _ => {}
        }
    }

    fn trust_odometry(&mut self) {
        self.odometry_only = true;
        self.finding = false;
        self.nav.localization = Localization::Odometry;
    }

    fn show_workings(&mut self, on: bool) {
        self.workings = on.then(Workings::default);
    }

    fn workings(&self) -> Option<&Workings> {
        self.workings.as_ref()
    }

    fn set_goal(&mut self, goal: Pose) {
        self.goal = Some(goal);
        self.path.clear();
        if self.scanners.is_empty() {
            self.map = None;
        }
        self.planned_at = f64::NEG_INFINITY;
        self.replan_every = REPLAN_EVERY;
        self.no_way = None;
        self.state = State::Moving;
    }

    fn set_obstacles(&mut self, obstacles: &[Obstacle]) {
        self.obstacles = obstacles.to_vec();
    }

    fn set_keep_out(&mut self, areas: &[[f64; 4]]) {
        self.keep_out = areas.to_vec();
        self.path.clear();
        self.planned_at = f64::NEG_INFINITY;
    }

    fn set_steep(&mut self, areas: &[[f64; 4]]) {
        self.steep = areas.to_vec();
        self.path.clear();
        self.planned_at = f64::NEG_INFINITY;
    }

    /// Plans take them in at the next plan, which comes soon.
    fn set_others(&mut self, others: &[[f64; 3]]) {
        self.others.clear();
        self.others.extend_from_slice(others);
    }

    /// Maps made from now on cover it.
    fn set_area(&mut self, area: [f64; 4]) {
        self.area = Some(area);
    }

    fn same_scan(&mut self, now: f64) {
        if !self.scanners.is_empty() {
            self.scan_at = now;
        }
        // Their last scans still hold.
        for s in self.scanners.iter_mut().filter(|s| s.fresh) {
            s.heard = now;
        }
    }

    fn cancel(&mut self) {
        self.goal = None;
        self.path.clear();
        // Also when it backs off after a bump.
        self.backing = None;
        self.velocity = Vector2::zeros();
        self.state = State::Idle;
    }

    fn think(&mut self, now: f64) -> Option<Command> {
        let dt = (now - self.thought_at).clamp(0.0, 0.1);
        self.thought_at = now;
        Some(Command::Velocity(self.decide(now, dt)))
    }

    fn state(&self) -> State {
        self.state
    }

    fn path(&self) -> Vec<[f64; 3]> {
        let z = match (self.motion, self.odoms.back()) {
            (Motion::Flying, Some(o)) => o.pose.position[2],
            _ => 0.03,
        };
        self.path.iter().map(|p| [p[0], p[1], z]).collect()
    }

    fn map(&self) -> Option<&GridMap> {
        self.map.as_ref()
    }

    fn pose(&self) -> Option<Pose> {
        self.odoms.back().map(|o| self.corrected(&o.pose))
    }
}

/// A new map of the robot's own around `at`, its start, which covers
/// `area`, where it can go, if it was told one.
fn new_map(at: [f64; 2], area: Option<[f64; 4]>) -> GridMap {
    match area {
        Some(area) => GridMap::covering(at, area),
        None => GridMap::around(at),
    }
}

/// A laser scanner on the robot's body, and what it saw last.
struct Scanner {
    /// Where it sits on the robot.
    mount: [f64; 3],
    /// Its name among `Sensors::scans`. None: the first connected scanner,
    /// whose scans come as `Sensors::scan`.
    name: Option<String>,
    /// Where its last scan hit something, in its own frame, as
    /// `LaserScan::hits` gives them.
    hits: Vec<[f64; 2]>,
    /// When its last scan came, by the brain's clock.
    heard: f64,
    /// Whether that was lately.
    fresh: bool,
}

impl Scanner {
    /// Its new scan among `sensors`, if one came.
    fn scan_in<'a>(&self, sensors: &'a Sensors) -> Option<&'a robo_msgs::LaserScan> {
        match &self.name {
            None => sensors.scan.as_ref(),
            Some(name) => sensors.scans.get(name),
        }
    }
}

/// The connected laser scanners on the robot's body, each at its own place.
/// One on an arm moves with it, so it is left out.
fn scanners(all: &[Lidar]) -> Vec<Scanner> {
    (all.iter().filter(|l| l.connected).enumerate())
        .filter(|(_, l)| l.on.is_none())
        .map(|(k, l)| Scanner {
            mount: l.position,
            name: (k > 0).then(|| l.name.clone()),
            hits: Vec::new(),
            heard: f64::NEG_INFINITY,
            fresh: false,
        })
        .collect()
}

/// What the gyro measured since the last odometry.
#[derive(Default)]
struct Gyro {
    /// When its last reading was taken.
    at: Option<f64>,
    /// How far it turned, in rad.
    turned: f64,
    /// When its last reading arrived, by the brain's clock.
    heard: f64,
}

fn rotation(pose: &Pose) -> UnitQuaternion<f64> {
    let [x, y, z, w] = pose.orientation;
    UnitQuaternion::try_new(Quaternion::new(w, x, y, z), 1e-6).unwrap_or_default()
}

fn flat(pose: &Pose) -> Isometry2<f64> {
    Isometry2::new(Vector2::new(pose.position[0], pose.position[1]), pose.yaw())
}

fn wrap(angle: f64) -> f64 {
    (angle + PI).rem_euclid(2.0 * PI) - PI
}

/// Blocks a rectangle on the map: its centre, length and width, and turn.
fn block_area(map: &mut GridMap, [x, y]: [f64; 2], [l, w]: [f64; 2], yaw: f64) {
    let (sin, cos) = yaw.sin_cos();
    // Every half cell, so that none is missed.
    let steps = |size: f64| (size / 0.05).ceil().max(1.0) as i32;
    for i in 0..=steps(l) {
        for j in 0..=steps(w) {
            let u = l * (f64::from(i) / f64::from(steps(l)) - 0.5);
            let v = w * (f64::from(j) / f64::from(steps(w)) - 0.5);
            map.block([x + u * cos - v * sin, y + u * sin + v * cos]);
        }
    }
}

/// The range sensors that send anything, in the file's order, as their
/// readings come.
fn connected(all: &[RangeSensor]) -> Vec<RangeSensor> {
    all.iter().filter(|r| r.connected).cloned().collect()
}

#[cfg(test)]
mod tests {
    use super::drive::free_way;
    use super::*;
    use robo_msgs::{Header, LaserScan};

    fn brain() -> Navigator {
        Navigator::for_mobile(&mobile())
    }

    fn mobile() -> Mobile {
        Mobile {
            drive: Drive::Differential,
            size: [0.6, 0.4, 0.3],
            mass: 40.0,
            wheel_radius: 0.08,
            track: 0.36,
            max_speed: 1.0,
            max_accel: 1.0,
            max_turn: 1.5,
            wheelbase: 0.0,
            max_steer: 30.0,
            track_slip: 0.2,
            max_slope: 20.0,
            keep_clear: 0.0,
            skin: Default::default(),
            bumper: false,
            cameras: Vec::new(),
            lidars_3d: Vec::new(),
            ranges: Vec::new(),
            thermals: Vec::new(),
            imu: None,
            lidars: vec![Lidar {
                position: [0.0, 0.0, 0.2],
                rays: 360,
                min_range: 0.1,
                range: 8.0,
                noise: 0.0,
                spinning: false,
                fov: 360.0,
                name: "lidar".into(),
                connected: true,
                topic: String::new(),
                on: None,
                made_from: None,
            }],
            arm: None,
            more_arms: Vec::new(),
            lights: Vec::new(),
            pan_tilts: Vec::new(),
            gps: None,
            compass: None,
            barometer: None,
            touches: Vec::new(),
            radars: Vec::new(),
            gas_sensors: Vec::new(),
            microphones: Vec::new(),
            encoders: None,
            battery: None,
            event_cameras: Vec::new(),
        }
    }

    fn sensors(t: f64, range: f32) -> Sensors {
        Sensors {
            odom: Some(Odometry {
                header: Header::new(t, "odom"),
                pose: Pose {
                    position: [0.0; 3],
                    orientation: [0.0, 0.0, 0.0, 1.0],
                },
                ..Default::default()
            }),
            scan: Some(LaserScan {
                header: Header::new(t, "laser"),
                angle_min: -std::f32::consts::PI,
                angle_increment: std::f32::consts::TAU / 360.0,
                range_min: 0.1,
                range_max: 8.0,
                ranges: vec![range; 360],
                ..Default::default()
            }),
            ..Default::default()
        }
    }

    /// A scan of a scanner that looks `fov` degrees wide, a ray a degree.
    /// `range` gives each ray's distance.
    fn scan_of(t: f64, fov: usize, range: impl Fn(usize) -> f32) -> LaserScan {
        let rays = if fov == 360 { 360 } else { fov + 1 };
        LaserScan {
            header: Header::new(t, "laser"),
            angle_min: -(fov as f32).to_radians() / 2.0,
            angle_increment: 1f32.to_radians(),
            range_min: 0.1,
            range_max: 8.0,
            ranges: (0..rays).map(range).collect(),
            ..Default::default()
        }
    }

    /// A robot with a scanner at the front, which looks ahead, and another
    /// at the back, which looks all around.
    fn front_and_back() -> Navigator {
        let mut m = mobile();
        let one = m.lidars[0].clone();
        m.lidars = vec![
            Lidar {
                position: [0.25, 0.0, 0.2],
                fov: 180.0,
                rays: 181,
                name: "front".into(),
                ..one.clone()
            },
            Lidar {
                position: [-0.25, 0.0, 0.2],
                name: "back".into(),
                ..one
            },
        ];
        Navigator::for_mobile(&m)
    }

    #[test]
    fn a_scanner_at_the_back_maps_and_avoids_what_is_behind() {
        let mut b = front_and_back();
        // Something 0.5 m behind the scanner at the back, which the one at
        // the front cannot see.
        let behind = |k: usize| match k {
            5..=355 => f32::INFINITY,
            _ => 0.5,
        };
        for i in 0..5 {
            let t = i as f64 * 0.1;
            let mut seen = sensors(t, f32::INFINITY);
            seen.scan = Some(scan_of(t, 180, |_| f32::INFINITY));
            seen.scans.insert("back".into(), scan_of(t, 360, behind));
            b.sense(&seen, t);
        }
        // Where it is, from where that scanner sits.
        let map = b.map().expect("a map");
        let there = |[x, y]: [f64; 2]| (x + 0.75).abs() < 0.15 && y.abs() < 0.15;
        assert!(map.occupied().any(there));
        assert!(map.occupied().all(|[x, _]| x < -0.5));
        let seen = b.seen(&UnitQuaternion::identity()).unwrap();
        let back = b.speed_limit(Some(&seen[..]), Vector2::new(-1.0, 0.0));
        let ahead = b.speed_limit(Some(&seen[..]), Vector2::new(1.0, 0.0));
        // It may back up only slowly, and drive ahead as fast as it likes.
        assert!(
            back < 0.7 && ahead.is_infinite(),
            "back {back}, ahead {ahead}"
        );
    }

    #[test]
    fn a_scanner_that_goes_silent_is_not_in_the_way() {
        let mut b = front_and_back();
        let mut seen = sensors(0.0, f32::INFINITY);
        seen.scans.insert("back".into(), scan_of(0.0, 360, |_| 0.5));
        b.sense(&seen, 0.0);
        assert!(!b.seen(&UnitQuaternion::identity()).unwrap().is_empty());
        // Only the front one goes on.
        for i in 1..10 {
            let t = i as f64 * 0.1;
            let mut seen = sensors(t, f32::INFINITY);
            seen.scan = Some(scan_of(t, 180, |_| f32::INFINITY));
            b.sense(&seen, t);
        }
        assert!(b.seen(&UnitQuaternion::identity()).unwrap().is_empty());
    }

    fn speed(c: Option<Command>) -> f64 {
        match c {
            Some(Command::Velocity(t)) => t.linear[0],
            c => panic!("unexpected {c:?}"),
        }
    }

    #[test]
    fn a_long_robot_fits_where_its_outline_fits() {
        let half = [0.4, 0.2];
        let way = |p: [f64; 2], d: [f64; 2]| free_way(p.into(), Vector2::from(d).normalize(), half);
        assert!((way([1.0, 0.0], [1.0, 0.0]) - 0.6).abs() < 1e-9);
        assert!((way([0.0, 1.0], [0.0, 1.0]) - 0.8).abs() < 1e-9);
        assert_eq!(way([1.0, 0.3], [1.0, 0.0]), f64::INFINITY);
        assert_eq!(way([-1.0, 0.0], [1.0, 0.0]), f64::INFINITY);
        // Its corner meets this one.
        assert!((way([0.7, 0.5], [1.0, 1.0]) - 0.3 * 2f64.sqrt()).abs() < 1e-9);
        // Already too close: away is fine, closer is not.
        assert_eq!(way([0.39, 0.0], [1.0, 0.0]), 0.0);
        assert_eq!(way([0.39, 0.0], [-1.0, 0.0]), f64::INFINITY);
    }

    #[test]
    fn stops_when_the_sensors_go_silent() {
        let mut b = brain();
        b.set_goal(Pose::at([5.0, 0.0, 0.0]));
        for i in 0..20 {
            let t = i as f64 * 0.05;
            b.sense(&sensors(t, f32::INFINITY), t);
            b.think(t);
        }
        assert!(speed(b.think(1.0)) > 0.3);
        assert_eq!(speed(b.think(1.6)), 0.0);
        assert_eq!(b.state(), State::NoSensors);
    }

    #[test]
    fn does_not_move_without_a_goal_or_into_an_obstacle() {
        let mut b = brain();
        b.sense(&sensors(0.0, f32::INFINITY), 0.0);
        assert_eq!(speed(b.think(0.0)), 0.0);
        b.set_goal(Pose::at([5.0, 0.0, 0.0]));
        b.sense(&sensors(0.1, 0.4), 0.1);
        assert_eq!(speed(b.think(0.1)), 0.0);
    }

    fn sonar() -> RangeSensor {
        RangeSensor {
            kind: robo_msgs::RangeKind::Ultrasonic,
            position: [0.3, 0.0, 0.2],
            yaw: 0.0,
            tilt: 0.0,
            fov: None,
            min_range: None,
            range: None,
            name: "sonar".into(),
            connected: true,
            on: None,
        }
    }

    #[test]
    fn range_sensors_draw_a_map_without_a_scanner() {
        let mut b = brain();
        b.scanners.clear();
        b.range_sensors = vec![sonar()];
        let seen = Sensors {
            scan: None,
            ranges: vec![robo_msgs::Range {
                header: Header::new(0.0, "range_0"),
                field_of_view: 0.5,
                max_range: 4.0,
                range: 2.0,
                ..Default::default()
            }],
            ..sensors(0.0, f32::INFINITY)
        };
        b.sense(&seen, 0.0);
        let map = b.map.as_ref().expect("a map from the sonar");
        // Something 2 m ahead of the sonar, and nothing before it.
        assert!(
            map.occupied()
                .any(|[x, y]| (x - 2.3).abs() < 0.2 && y.abs() < 0.2)
        );
        assert!(map.occupied().all(|[x, _]| x > 2.0));
    }

    #[test]
    fn range_sensors_stop_it_without_a_scanner() {
        let mut b = brain();
        b.scanners.clear();
        b.range_sensors = vec![sonar()];
        let reading = |t: f64, range: f32| Sensors {
            scan: None,
            ranges: vec![robo_msgs::Range {
                header: Header::new(t, "range_0"),
                max_range: 4.0,
                range,
                ..Default::default()
            }],
            ..sensors(t, f32::INFINITY)
        };
        b.set_goal(Pose::at([5.0, 0.0, 0.0]));
        b.sense(&reading(0.0, f32::INFINITY), 0.0);
        b.think(0.0);
        b.sense(&reading(0.1, f32::INFINITY), 0.1);
        assert!(speed(b.think(0.1)) > 0.0);
        // Something right in front of it: it stops, or backs off. A little
        // farther, it would still have room to brake.
        b.sense(&reading(0.2, 0.05), 0.2);
        assert!(speed(b.think(0.2)) <= 0.0);
    }

    /// What a range sensor in front of the robot without a scanner reads.
    fn reading(t: f64, range: f32) -> Sensors {
        Sensors {
            scan: None,
            ranges: vec![robo_msgs::Range {
                header: Header::new(t, "range_0"),
                max_range: 4.0,
                range,
                ..Default::default()
            }],
            ..sensors(t, f32::INFINITY)
        }
    }

    #[test]
    fn a_range_sensor_that_looks_at_the_floor_does_not_stop_it() {
        let mut b = brain();
        b.scanners.clear();
        // It looks down at the floor 10 cm ahead of it.
        b.range_sensors = vec![RangeSensor {
            position: [0.3, 0.0, 0.07],
            tilt: 45.0,
            ..sonar()
        }];
        b.set_goal(Pose::at([5.0, 0.0, 0.0]));
        let mut last = 0.0;
        for i in 0..4 {
            let t = i as f64 * 0.1;
            b.sense(&reading(t, 0.1), t);
            last = speed(b.think(t));
        }
        assert!(last > 0.0, "{last}");
    }

    #[test]
    fn range_sensors_keep_the_obstacles_that_were_given() {
        let mut b = brain();
        b.scanners.clear();
        b.range_sensors = vec![sonar()];
        b.set_obstacles(&[Obstacle {
            position: [3.0, 2.0, 0.2],
            yaw: 0.0,
            shape: ObstacleShape::Box([0.4, 0.4, 0.4]),
            loose: false,
        }]);
        b.set_goal(Pose::at([5.0, 0.0, 0.0]));
        // A reading comes before the brain thinks.
        b.sense(&reading(0.0, 2.0), 0.0);
        let map = b.map.as_ref().expect("a map");
        let near = |[x, y]: [f64; 2]| (x - 3.0).abs() < 0.3 && (y - 2.0).abs() < 0.3;
        assert!(map.occupied().any(near));
    }

    #[test]
    fn stop_also_ends_backing_off_after_a_bump() {
        let mut b = brain();
        b.set_goal(Pose::at([5.0, 0.0, 0.0]));
        b.sense(&sensors(0.0, f32::INFINITY), 0.0);
        b.think(0.0);
        let bump = Sensors {
            bumper: Some(true),
            ..sensors(0.1, f32::INFINITY)
        };
        b.sense(&bump, 0.1);
        assert!(speed(b.think(0.1)) < 0.0);
        b.cancel();
        assert_eq!(speed(b.think(0.15)), 0.0);
        assert_eq!(b.state(), State::Idle);
    }

    #[test]
    fn a_blocked_robot_plans_again_only_now_and_then_and_says_why() {
        let mut b = brain();
        b.set_keep_out(&[[3.0, 0.0, 1.0, 1.0]]);
        b.set_goal(Pose::at([3.0, 0.0, 0.0]));
        let mut plans = 0;
        for i in 0..40 {
            let t = i as f64 * 0.05;
            b.sense(&sensors(t, f32::INFINITY), t);
            let before = b.planned_at;
            b.think(t);
            plans += usize::from(b.planned_at != before);
        }
        assert_eq!(b.state(), State::Blocked);
        // At 0, 0.65 and 1.7 s, instead of 40 times.
        assert!(plans <= 4, "{plans}");
        assert_eq!(b.reason(), NoWay::KeptOut.says());
    }

    #[test]
    fn a_goal_on_steep_ground_is_refused_as_too_steep() {
        let mut b = brain();
        b.set_steep(&[[3.0, 0.0, 1.0, 1.0]]);
        b.set_goal(Pose::at([3.0, 0.0, 0.0]));
        for i in 0..20 {
            let t = i as f64 * 0.05;
            b.sense(&sensors(t, f32::INFINITY), t);
            b.think(t);
        }
        assert_eq!(b.state(), State::Blocked);
        assert_eq!(b.reason(), NoWay::TooSteep.says());
    }

    #[test]
    fn odometry_alone_is_not_corrected() {
        let mut b = brain();
        b.trust_odometry();
        for i in 0..20 {
            let t = i as f64 * 0.1;
            let mut seen = sensors(t, 3.0);
            // The walls stay where they were, but odometry says it moved.
            if let Some(odom) = &mut seen.odom {
                odom.pose.position[0] = i as f64 * 0.05;
            }
            b.sense(&seen, t);
        }
        let x = b.pose().unwrap().position[0];
        assert!((x - 0.95).abs() < 1e-9, "{x}");
    }

    fn with(nav: Navigation) -> Navigator {
        brain().with(nav)
    }

    #[test]
    fn dwa_stops_before_an_obstacle() {
        let mut b = with(Navigation {
            driving: robo_msgs::DriveMethod::Dwa,
            ..Navigation::default()
        });
        b.show_workings(true);
        b.set_goal(Pose::at([5.0, 0.0, 0.0]));
        // Nothing around: it speeds up gently.
        let mut last = 0.0;
        for i in 0..20 {
            let t = i as f64 * 0.05;
            b.sense(&sensors(t, f32::INFINITY), t);
            let now = speed(b.think(t));
            assert!(now <= last + 0.1 + 1e-9, "{now} after {last}");
            last = now;
        }
        assert!(last > 0.3, "{last}");
        let workings = b.workings().unwrap();
        assert!(workings.chosen.is_some() && !workings.trajectories.is_empty());
        // Something close all around: it stops at once.
        b.sense(&sensors(1.0, 0.4), 1.0);
        assert_eq!(speed(b.think(1.0)), 0.0);
    }

    #[test]
    fn a_saved_map_must_be_given_and_stays_as_it_was() {
        let mut b = with(Navigation {
            mapping: MapMethod::Saved,
            ..Navigation::default()
        });
        b.set_goal(Pose::at([2.0, 0.0, 0.0]));
        b.sense(&sensors(0.0, 3.0), 0.0);
        assert_eq!(speed(b.think(0.0)), 0.0);
        assert_eq!(b.state(), State::Blocked);
        assert_eq!(b.reason(), Some(NO_SAVED_MAP));
        b.set_map(GridMap::around([0.0, 0.0]));
        for i in 1..10 {
            let t = i as f64 * 0.1;
            b.sense(&sensors(t, 3.0), t);
            b.think(t);
        }
        // The walls it sees are not drawn on the map it was given.
        assert_eq!(b.map().map(|m| m.occupied().count()), Some(0));
        assert_eq!(b.state(), State::Moving);
    }

    #[test]
    fn without_a_map_it_keeps_only_what_it_sees_now() {
        let walls = |nav: Navigation| {
            let mut b = with(nav);
            for i in 0..5 {
                let t = i as f64 * 0.1;
                b.sense(&sensors(t, 3.0), t);
            }
            // The walls are gone.
            b.sense(&sensors(0.5, f32::INFINITY), 0.5);
            b.map().map_or(0, |m| m.occupied().count())
        };
        assert!(walls(Navigation::default()) > 0);
        let none = Navigation {
            mapping: MapMethod::NoMap,
            ..Navigation::default()
        };
        assert_eq!(walls(none), 0);
    }

    #[test]
    fn particles_stay_where_a_robot_stands_still() {
        let mut b = with(Navigation {
            localization: Localization::Particles,
            ..Navigation::default()
        });
        b.show_workings(true);
        for i in 0..20 {
            let t = i as f64 * 0.1;
            b.sense(&sensors(t, 3.0), t);
        }
        let at = b.pose().unwrap().position;
        assert!(at[0].hypot(at[1]) < 0.1, "{at:?}");
        let particles = &b.workings().unwrap().particles;
        assert!(!particles.is_empty());
        let weight: f64 = particles.iter().map(|p| p[3]).sum();
        assert!((weight - 1.0).abs() < 1e-9);
    }

    #[test]
    fn the_true_position_is_taken_as_it_is_told() {
        let mut b = with(Navigation {
            localization: Localization::Perfect,
            ..Navigation::default()
        });
        for i in 0..10 {
            let t = i as f64 * 0.1;
            let mut seen = sensors(t, 3.0);
            // Odometry says it stands still, but it is told it moved.
            let header = Header::new(t, "map");
            let pose = Pose::at([i as f64 * 0.1, 0.5, 0.0]);
            seen.located = Some(robo_msgs::PoseStamped { header, pose });
            b.sense(&seen, t);
        }
        let at = b.pose().unwrap().position;
        assert!((at[0] - 0.9).abs() < 1e-9 && (at[1] - 0.5).abs() < 1e-9);
    }
}
