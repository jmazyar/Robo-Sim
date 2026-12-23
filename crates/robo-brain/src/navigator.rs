//! Drives wheeled robots and drones to a goal: maps with the laser scanner,
//! plans with A*, follows the path, and brakes for anything in the way.

use crate::localize::{align, contradicts};
use crate::{Brain, Found, GridMap, NoWay, SENSOR_TIMEOUT, State};
use nalgebra::{Isometry2, Point2, Quaternion, Rotation2, UnitQuaternion, Vector2, Vector3};
use robo_msgs::{
    Command, Drive, Drone, LaserScan, Legged, Lidar, Mobile, Obstacle, ObstacleShape, Odometry,
    Pose, RangeSensor, Sensors, Twist,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

const REPLAN_EVERY: f64 = 0.3;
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
    max_climb: f64,
    cruise_height: f64,
    lidar: Option<Lidar>,
    /// How tall the robot is, to know what it can hit.
    height: f64,
    /// Only used without a laser scanner.
    obstacles: Vec<Obstacle>,
    /// Areas that the path keeps out of, as `Brain::set_keep_out` gives them.
    keep_out: Vec<[f64; 4]>,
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
    scan: Option<LaserScan>,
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
}

impl Navigator {
    pub fn for_mobile(m: &Mobile) -> Self {
        let motion = match m.drive {
            Drive::Differential => Motion::Differential,
            Drive::Omni => Motion::Omni,
        };
        Self {
            height: m.size[2] + 0.4 * m.wheel_radius,
            range_sensors: m.ranges.clone(),
            half: Some([m.size[0] / 2.0, m.size[1] / 2.0]),
            gyro: m.imu.map(|_| Gyro::default()),
            ..Self::new(
                motion,
                m.radius(),
                m.max_speed,
                m.max_accel,
                m.max_turn,
                &m.lidar,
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
            range_sensors: l.ranges.clone(),
            half: Some([l.size[0] / 2.0, l.size[1] / 2.0]),
            gyro: l.imu.map(|_| Gyro::default()),
            ..Self::new(
                motion,
                l.radius(),
                l.max_speed,
                l.max_accel,
                l.max_turn,
                &l.lidar,
            )
        }
    }

    pub fn for_drone(d: &Drone) -> Self {
        Self {
            max_climb: d.max_climb,
            cruise_height: d.cruise_height,
            range_sensors: d.ranges.clone(),
            ..Self::new(
                Motion::Flying,
                d.radius(),
                d.max_speed,
                d.max_accel,
                1.0,
                &d.lidar,
            )
        }
    }

    fn new(
        motion: Motion,
        radius: f64,
        speed: f64,
        accel: f64,
        turn: f64,
        lidar: &Option<Lidar>,
    ) -> Self {
        Self {
            motion,
            radius,
            half: None,
            max_speed: speed,
            max_sideways: f64::INFINITY,
            max_accel: accel,
            max_turn: turn,
            max_climb: 0.0,
            cruise_height: 0.0,
            lidar: lidar.clone(),
            height: 0.3,
            obstacles: Vec::new(),
            keep_out: Vec::new(),
            range_sensors: Vec::new(),
            near: Vec::new(),
            odoms: VecDeque::new(),
            gyro: None,
            fused: None,
            scan: None,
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
        }
    }

    fn add_scan_to_map(&mut self, scan: &LaserScan, now: f64) {
        let Some(lidar) = self.lidar.clone() else {
            return;
        };
        // A scanner that turns measures each ray at another time, from where
        // the robot was then.
        let t = scan.header.stamp.secs();
        let odoms = &self.odoms;
        let at = |when: f64| {
            let off = |o: &Odometry| (o.header.stamp.secs() - when).abs();
            odoms.iter().min_by(|a, b| off(a).total_cmp(&off(b)))
        };
        let Some(odom) = at(t) else {
            return;
        };
        let measured = odom.pose;
        if self.motion != Motion::Flying
            && let Some(map) = &self.map
        {
            // Drones have satellites or cameras for this.
            let tilt = rotation(&measured);
            let level = UnitQuaternion::from_euler_angles(0.0, 0.0, measured.yaw());
            let start = flat(&measured);
            let points: Vec<_> = (scan.timed_rays())
                .filter(|ray| ray.3)
                .map(|(after, a, r, _)| {
                    let p = Vector3::new(r * a.cos(), r * a.sin(), 0.0);
                    let p = (level.inverse() * (tilt * (p + Vector3::from(lidar.position)))).xy();
                    let moved = at(t + after).map_or(start, |o| flat(&o.pose));
                    (start.inverse() * moved * Point2::from(p)).coords
                })
                .collect();
            let few: Vec<_> = (points.iter())
                .step_by(points.len() / 180 + 1)
                .copied()
                .collect();
            let odom = flat(&measured);
            if self.finding {
                // Nothing goes on the map before the robot knows where it is.
                self.since_search += 1;
                if self.since_search < SEARCH_EVERY && self.reason.is_some() {
                    return;
                }
                self.since_search = 0;
                match map.find(&points) {
                    Found::At(at) => {
                        self.correction = at * odom.inverse();
                        self.corrected_at = Some(odom);
                        self.finding = false;
                        self.reason = None;
                    }
                    Found::Unsure => {
                        self.reason = Some(
                            "It cannot tell where it stands on the map yet. Turn it a little, or put it at the start of the scene.".into(),
                        );
                        return;
                    }
                }
            }
            let guess = self.correction * odom;
            if now - self.told_at > TOLD && !self.odometry_only && contradicts(map, &few, guess) {
                self.doubts += 1;
                if self.doubts >= DOUBTS {
                    // It stops and looks for where it stands.
                    self.finding = true;
                    self.since_search = 0;
                    self.doubts = 0;
                    self.reason = None;
                }
                // What it sees now would spoil the map.
                return;
            }
            self.doubts = 0;
            let last = self.corrected_at.unwrap_or(odom);
            let moved = last.inverse() * odom;
            if now - self.told_at > TOLD
                && !self.odometry_only
                && let Some(at) = align(map, &few, guess, moved)
            {
                self.correction = at * odom.inverse();
                self.corrected_at = Some(odom);
            }
            self.corrected_at.get_or_insert(odom);
        }
        let pose = self.corrected(&measured);
        let rays: Vec<_> = (scan.timed_rays())
            .map(|(after, angle, range, hit)| {
                let then = at(t + after).map_or(pose, |o| self.corrected(&o.pose));
                let rot = rotation(&then);
                let sensor = Vector3::from(then.position) + rot * Vector3::from(lidar.position);
                let end = sensor + rot * Vector3::new(angle.cos(), angle.sin(), 0.0) * range;
                (sensor, end, hit)
            })
            .collect();
        let map = self
            .map
            .get_or_insert_with(|| GridMap::around([pose.position[0], pose.position[1]]));
        map.begin_scan(f64::from(scan.angle_increment).abs());
        for (sensor, end, hit) in rays {
            // A tilted drone sees the floor or looks over obstacles. Those rays
            // say nothing about its own flight level.
            if (end.z - sensor.z).abs() < 0.4 {
                map.add_ray([sensor.x, sensor.y], [end.x, end.y], hit);
            }
        }
    }

    /// Draws what the range sensors measure on the map, for a robot without a
    /// laser scanner. Nothing is nearer than the reading anywhere in a
    /// sensor's cone, so the whole cone is free up to there. Where in the cone
    /// the thing is, is not known: it is drawn in the middle. Such maps are
    /// coarse, and the robot cannot find itself on them.
    fn add_ranges_to_map(&mut self, ranges: &[robo_msgs::Range]) {
        if self.lidar.is_some() || self.motion == Motion::Flying {
            return;
        }
        let Some(odom) = self.odoms.back() else {
            return;
        };
        let pose = self.corrected(&odom.pose);
        let robot = flat(&pose);
        if self.map.is_none() {
            // The same map as for planning, with what it was told of.
            self.draw_known_map([pose.position[0], pose.position[1]], self.cruise_height);
        }
        let Some(map) = &mut self.map else {
            return;
        };
        map.begin_scan(0.2);
        for (r, s) in ranges.iter().zip(&self.range_sensors) {
            // Sensors that look down see the floor, and readings too near
            // say nothing.
            let unknown = r.range.is_nan() || r.range < r.min_range;
            if r.max_range <= 0.0 || unknown || s.tilt.abs() > LEVEL {
                continue;
            }
            let hit = r.range <= r.max_range;
            let reach = f64::from(r.range.min(r.max_range));
            let half = f64::from(r.field_of_view) / 2.0;
            let at = Point2::new(s.position[0], s.position[1]);
            for k in -2..=2 {
                let a = s.yaw.to_radians() + f64::from(k) * half / 2.0;
                let end = at + Vector2::new(a.cos(), a.sin()) * reach;
                let (from, to) = (robot * at, robot * end);
                map.add_ray([from.x, from.y], [to.x, to.y], hit && k == 0);
            }
        }
    }

    /// Takes the way from the wheels and the turns from the gyro, as
    /// robot_localization does. Without a gyro, or while it is silent, all
    /// comes from the wheels.
    fn fuse(&mut self, mut odom: Odometry, now: f64) -> Odometry {
        let Some(gyro) = &mut self.gyro else {
            return odom;
        };
        let raw = flat(&odom.pose);
        let fused = match self.fused {
            Some((was, fused)) => {
                let step = was.inverse() * raw;
                let turn = if now - gyro.heard < SENSOR_TIMEOUT {
                    gyro.turned
                } else {
                    step.rotation.angle()
                };
                fused * Isometry2::new(step.translation.vector, turn)
            }
            None => raw,
        };
        gyro.turned = 0.0;
        self.fused = Some((raw, fused));
        let fix = fused.rotation.angle() - raw.rotation.angle();
        let q = UnitQuaternion::from_euler_angles(0.0, 0.0, fix) * rotation(&odom.pose);
        odom.pose.position[0] = fused.translation.x;
        odom.pose.position[1] = fused.translation.y;
        odom.pose.orientation = [q.i, q.j, q.k, q.w];
        odom
    }

    fn corrected(&self, pose: &Pose) -> Pose {
        let at = self.correction * flat(pose);
        let turn = UnitQuaternion::from_euler_angles(0.0, 0.0, self.correction.rotation.angle());
        let q = turn * rotation(pose);
        Pose {
            position: [at.translation.x, at.translation.y, pose.position[2]],
            orientation: [q.i, q.j, q.k, q.w],
        }
    }

    /// Whether the corners stay clear of everything when it turns a little.
    fn can_turn(&self, turn: f64) -> bool {
        let (Some([l, w]), Some(scan), Some(lidar)) = (self.half, &self.scan, &self.lidar) else {
            return true;
        };
        let inside = |x: f64, y: f64, margin: f64| x.abs() < l + margin && y.abs() < w + margin;
        !scan.hits().any(|[x, y]| {
            let (x, y) = (x + lidar.position[0], y + lidar.position[1]);
            // Nothing outside the circle of its corners can be in the way.
            x.hypot(y) < self.radius + 0.02
                && (1..=3).any(|i| {
                    let (sin, cos) = (-turn.signum() * 0.1 * i as f64).sin_cos();
                    let (tx, ty) = (x * cos - y * sin, x * sin + y * cos);
                    // Turning away from something close is fine.
                    let margin = 0.04;
                    inside(tx, ty, margin) && {
                        let depth = |x: f64, y: f64| (x.abs() - l).max(y.abs() - w);
                        depth(tx, ty) < depth(x, y)
                    }
                })
        })
    }

    /// What the scanner and the range sensors see around the robot, in its
    /// frame. None while a robot with a scanner has no scan yet.
    fn seen(&self, tilt: &UnitQuaternion<f64>) -> Option<Vec<Vector2<f64>>> {
        let mut seen = self.near.clone();
        if let Some(lidar) = &self.lidar {
            let scan = self.scan.as_ref()?;
            for [x, y] in scan.hits() {
                let p = tilt * (Vector3::new(x, y, 0.0) + Vector3::from(lidar.position));
                if self.motion == Motion::Flying && (p.z - lidar.position[2]).abs() > 0.4 {
                    continue;
                }
                seen.push(p.xy());
            }
        }
        Some(seen)
    }

    /// The fastest safe speed in direction `dir` (robot frame), judged from
    /// what the sensors see now alone, as `seen` gives it. Works even if the
    /// map or the plan is wrong.
    fn speed_limit(&self, seen: Option<&[Vector2<f64>]>, dir: Vector2<f64>) -> f64 {
        let Some(seen) = seen else { return 0.0 };
        if seen.is_empty() {
            return f64::INFINITY;
        }
        let (shrink, margin) = match self.motion {
            // It stops less exactly.
            Motion::Flying => (0.0, 2.0 * BRAKE_MARGIN),
            _ => ((0.1 * self.radius).min(0.03), BRAKE_MARGIN),
        };
        let mut free = f64::INFINITY;
        for &p in seen {
            if let (Motion::Omni, Some(half)) = (self.motion, self.half) {
                free = free.min(free_way(p, dir, half.map(|h| h + 0.03)));
                continue;
            }
            let ahead = p.dot(&dir);
            let side = p.perp(&dir).abs();
            let r = self.radius - shrink;
            if ahead > 0.0 && side < r {
                free = free.min(ahead - (r * r - side * side).sqrt());
            }
        }
        let free = (free - margin).max(0.0);
        // It drives on until it reacts, and only then starts to brake.
        let lost = self.max_accel * REACTION;
        (lost * lost + 2.0 * self.max_accel * free).sqrt() - lost
    }

    /// Something is where the bumper is: it goes on the map, and the robot
    /// backs off.
    fn bumped(&mut self, now: f64) {
        let Some(odom) = self.odoms.back() else {
            return;
        };
        let pose = flat(&self.corrected(&odom.pose));
        let dir = self.velocity.try_normalize(0.01).unwrap_or(Vector2::x());
        let side = Vector2::new(-dir.y, dir.x);
        let (ahead, wide) = match self.half {
            Some([l, w]) => (
                dir.x.abs() * l + dir.y.abs() * w,
                dir.y.abs() * l + dir.x.abs() * w,
            ),
            None => (self.radius, self.radius),
        };
        let steps = (2.0 * wide / 0.05).ceil() as i32;
        for i in 0..=steps {
            let across = -wide + f64::from(i) * 2.0 * wide / f64::from(steps);
            let p = pose * nalgebra::Point2::from(dir * (ahead + 0.05) + side * across);
            self.bumps.push([p.x, p.y]);
            if let Some(map) = &mut self.map {
                map.block([p.x, p.y]);
            }
        }
        self.backing = Some((now + BUMPED, -dir));
        self.velocity = Vector2::zeros();
        self.path.clear();
    }

    /// Without a laser scanner, the map starts from the one it was given, and
    /// holds the obstacles that were given.
    fn draw_known_map(&mut self, at: [f64; 2], height: f64) {
        let mut map = self.known.clone().unwrap_or_else(|| GridMap::around(at));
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
        (1.7 * self.radius).clamp(LOOKAHEAD[0], LOOKAHEAD[1])
    }

    /// The point on the path to steer for.
    fn aim(&mut self, at: Vector2<f64>) -> Vector2<f64> {
        let dist = |p: &[f64; 2]| (Vector2::from(*p) - at).norm();
        let nearest = (0..self.path.len())
            .min_by(|&a, &b| dist(&self.path[a]).total_cmp(&dist(&self.path[b])))
            .unwrap_or(0);
        self.path.drain(..nearest);
        let lookahead = self.lookahead();
        let ahead = self
            .path
            .iter()
            .find(|p| dist(p) > lookahead)
            .or(self.path.last());
        ahead.map_or(at, |p| Vector2::from(*p))
    }

    /// How fast it can go now and still slow down for the next bend.
    fn corner_speed(&self, at: Vector2<f64>) -> f64 {
        // Speed at which a bend of about the lookahead's size is safe.
        let in_bend = (0.5 * self.max_accel * self.lookahead()).sqrt();
        let mut last = at;
        let mut first: Option<Vector2<f64>> = None;
        let mut straight = 0.0;
        for p in &self.path {
            let p = Vector2::from(*p);
            // Paths follow the map's cells. Over a shorter distance, every step
            // sideways would look like a bend.
            let Some(dir) = (p - last).try_normalize(0.4) else {
                continue;
            };
            if first.is_some_and(|f| f.dot(&dir) < 0.94) {
                return (in_bend * in_bend + self.max_accel * straight).sqrt();
            }
            first.get_or_insert(dir);
            straight += (p - last).norm();
            last = p;
        }
        f64::INFINITY
    }

    fn decide(&mut self, now: f64, dt: f64) -> Twist {
        let blind = self.lidar.is_some() && now - self.scan_at >= SENSOR_TIMEOUT;
        let lost = blind || now - self.odom_at >= SENSOR_TIMEOUT;
        let Some(odom) = self.odoms.back().filter(|_| !lost) else {
            self.state = State::NoSensors;
            self.velocity = Vector2::zeros();
            return Twist::default();
        };
        if self.finding {
            self.state = State::Locating;
            self.velocity = Vector2::zeros();
            // One view was not enough: it turns on the spot for another, as a
            // person would turn it. Drones find themselves otherwise.
            let mut out = Twist::default();
            let unsure = self.reason.is_some() && self.motion != Motion::Flying;
            if unsure && self.can_turn(1.0) {
                out.angular[2] = LOOK_AROUND.min(self.max_turn);
            }
            return out;
        }
        let pose = self.corrected(&odom.pose);
        if let Some((until, dir)) = self.backing {
            if now < until {
                let tilt = UnitQuaternion::from_euler_angles(0.0, 0.0, pose.yaw()).inverse()
                    * rotation(&pose);
                let seen = self.seen(&tilt);
                let speed = self.speed_limit(seen.as_deref(), dir).min(BACK_OFF);
                self.velocity = dir * speed;
                self.state = State::Moving;
                return Twist {
                    linear: [self.velocity.x, self.velocity.y, 0.0],
                    ..Twist::default()
                };
            }
            self.backing = None;
            self.path.clear();
            self.planned_at = f64::NEG_INFINITY;
        }
        let Some(goal) = self.goal else {
            if self.state != State::Reached {
                self.state = State::Idle;
            }
            self.velocity = Vector2::zeros();
            return Twist::default();
        };

        let at = Vector2::new(pose.position[0], pose.position[1]);
        let target = Vector2::new(goal.position[0], goal.position[1]);
        let yaw = pose.yaw();
        let heading = UnitQuaternion::from_euler_angles(0.0, 0.0, yaw);
        let tilt = heading.inverse() * rotation(&pose);
        let moving = (tilt * Vector3::from(odom.twist.linear)).xy();
        let mut out = Twist::default();

        // Flying: hold the height, and climb before flying anywhere.
        let mut level = true;
        let height = if goal.position[2] > 0.05 {
            goal.position[2]
        } else {
            self.cruise_height
        };
        if self.lidar.is_none() && self.map.is_none() {
            self.draw_known_map(at.into(), height);
        }
        if self.motion == Motion::Flying {
            let dz = height - pose.position[2];
            out.linear[2] = (1.5 * dz).clamp(-self.max_climb, self.max_climb);
            level = dz.abs() < 0.3;
        }

        let remaining = (target - at).norm();
        let yaw_error = if goal.has_orientation() {
            wrap(goal.yaw() - yaw)
        } else {
            0.0
        };
        // Once there, small drifts must not start the whole approach again.
        let close = match self.motion {
            // Wind never lets a drone stand quite still.
            Motion::Flying => 2.0 * GOAL_TOLERANCE,
            _ => GOAL_TOLERANCE,
        };
        let tolerance = if self.path.is_empty() { 2.0 } else { 1.0 } * close;
        if level && remaining < tolerance {
            self.path.clear();
            self.velocity = Vector2::zeros();
            if yaw_error.abs() > YAW_TOLERANCE {
                self.state = State::Moving;
                if self.can_turn(yaw_error) {
                    out.angular[2] = (1.5 * yaw_error).clamp(-self.max_turn, self.max_turn);
                }
            } else {
                self.state = State::Reached;
                // Keep correcting the height, but a wheeled robot is done.
                if self.motion != Motion::Flying {
                    self.goal = None;
                }
            }
            return out;
        }

        // Without a path, it plans at once, unless it just found no way.
        let lost_way = self.path.is_empty() && self.state != State::Blocked;
        if now - self.planned_at > self.replan_every || lost_way {
            self.planned_at = now;
            let margin = match self.motion {
                Motion::Flying => 3.0 * PLAN_MARGIN,
                _ => PLAN_MARGIN,
            };
            let plan = self.map.as_ref().map(|m| {
                m.plan(
                    at.into(),
                    target.into(),
                    self.radius + margin,
                    &self.path,
                    &self.keep_out,
                )
            });
            match plan {
                Some(Ok(path)) => {
                    self.state = State::Moving;
                    self.path = path;
                    self.no_way = None;
                    self.replan_every = REPLAN_EVERY;
                }
                failed => {
                    self.state = State::Blocked;
                    self.path.clear();
                    self.no_way = failed.and_then(Result::err);
                    self.replan_every = (2.0 * self.replan_every).min(BLOCKED_REPLAN);
                }
            }
        }
        if self.path.is_empty() || !level {
            self.velocity = Vector2::zeros();
            return out;
        }
        // What the sensors see now, for every speed limit below.
        let seen = self.seen(&tilt);
        let seen = seen.as_deref();

        // Where to go, in the robot's frame.
        let to_aim = (heading.inverse() * (self.aim(at) - at).push(0.0)).xy();
        let dir = to_aim.try_normalize(1e-6).unwrap_or(Vector2::x());
        let arrive = (2.0 * 0.5 * self.max_accel * remaining)
            .sqrt()
            .min(1.5 * remaining + 0.02);
        let mut speed = self.max_speed.min(arrive).min(self.corner_speed(at));

        let want = if self.motion == Motion::Differential {
            let turn = dir.y.atan2(dir.x);
            out.angular[2] = (2.5 * turn).clamp(-self.max_turn, self.max_turn);
            // Slow down in curves, and turn on the spot for sharp ones.
            speed *= ((0.9 - turn.abs()) / 0.9).max(0.0);
            if turn.abs() > 0.1 && !self.can_turn(turn) {
                // Too tight to turn here.
                out.angular[2] = 0.0;
                let back = self.speed_limit(seen, -Vector2::x());
                let ahead = self.speed_limit(seen, Vector2::x());
                if back > 0.02 || ahead <= 0.02 {
                    -Vector2::x() * back.min(BACK_OFF)
                } else {
                    Vector2::x() * ahead.min(BACK_OFF)
                }
            } else {
                let limit = self.speed_limit(seen, Vector2::x());
                if limit < 0.02 && turn.abs() < 0.1 {
                    // The path passes too close to something. From a little
                    // farther back, there is room to turn.
                    let back = self.speed_limit(seen, -Vector2::x());
                    -Vector2::x() * back.min(BACK_OFF)
                } else {
                    Vector2::x() * speed.min(limit)
                }
            }
        } else {
            // Turn to the final heading on the way. A robot that walks
            // sideways slowly faces where it goes until it is near, and so
            // does a drone, whose camera and obstacle sensors look ahead.
            let ahead = self.max_sideways < self.max_speed || self.motion == Motion::Flying;
            let facing = if ahead && remaining > 1.0 {
                dir.y.atan2(dir.x)
            } else {
                yaw_error
            };
            out.angular[2] = (1.5 * facing).clamp(-self.max_turn, self.max_turn);
            if facing.abs() > YAW_TOLERANCE && !self.can_turn(facing) {
                out.angular[2] = 0.0;
            }
            // It may still slide in another direction than it wants to go.
            if let Some(slide) = moving.try_normalize(0.2) {
                speed = speed.min(self.speed_limit(seen, slide));
            }
            let limit = self.speed_limit(seen, dir);
            // Too close to something to go straight for the path: step aside,
            // as little as possible.
            let aside = (limit < 0.02)
                .then(|| {
                    [0.5, -0.5, 1.0, -1.0, 1.5, -1.5, 2.0, -2.0]
                        .map(|a| Rotation2::new(a) * dir)
                        .into_iter()
                        .find(|d| self.speed_limit(seen, *d) > BACK_OFF)
                })
                .flatten();
            let want = match aside {
                Some(aside) => aside * BACK_OFF,
                None => dir * speed.min(limit),
            };
            // Slower when that is sideways.
            want * (self.max_sideways / want.y.abs()).min(1.0)
        };

        // Speed up gently; braking is always allowed at once. The robot never
        // keeps speed in another direction than the one that was checked.
        self.velocity = match want.try_normalize(1e-6) {
            Some(dir) => {
                let now = self.velocity.dot(&dir).max(0.0);
                dir * want.norm().min(now + self.max_accel * dt)
            }
            None => Vector2::zeros(),
        };
        out.linear[0] = self.velocity.x;
        out.linear[1] = self.velocity.y;
        out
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
            }
        }
        if let Some(scan) = &sensors.scan {
            self.scan_at = now;
            self.add_scan_to_map(scan, now);
            self.scan = Some(scan.clone());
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
        (self.reason.as_deref()).or_else(|| blocked.and_then(NoWay::says))
    }

    fn set_map(&mut self, map: GridMap) {
        self.known = Some(map.clone());
        self.map = Some(map);
    }

    fn find_position(&mut self) {
        if self.lidar.is_some() && self.map.is_some() {
            self.finding = true;
            self.since_search = 0;
            self.reason = None;
        }
    }

    fn trust_odometry(&mut self) {
        self.odometry_only = true;
        self.finding = false;
    }

    fn set_goal(&mut self, goal: Pose) {
        self.goal = Some(goal);
        self.path.clear();
        if self.lidar.is_none() {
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

/// How far a box around the origin can move along `dir` until it meets `p`.
fn free_way(p: Vector2<f64>, dir: Vector2<f64>, half: [f64; 2]) -> f64 {
    let [x, y] = [p.x.abs() - half[0], p.y.abs() - half[1]];
    if x < 0.0 && y < 0.0 {
        // Too close already: it may only move away.
        let closer = if x > y { p.x * dir.x } else { p.y * dir.y };
        return if closer > 0.0 { 0.0 } else { f64::INFINITY };
    }
    let (mut enter, mut leave) = (f64::NEG_INFINITY, f64::INFINITY);
    for i in 0..2 {
        if dir[i].abs() < 1e-9 {
            if p[i].abs() >= half[i] {
                return f64::INFINITY;
            }
            continue;
        }
        let a = (p[i] - half[i]) / dir[i];
        let b = (p[i] + half[i]) / dir[i];
        enter = enter.max(a.min(b));
        leave = leave.min(a.max(b));
    }
    if enter <= leave && leave > 0.0 {
        enter.max(0.0)
    } else {
        f64::INFINITY
    }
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

#[cfg(test)]
mod tests {
    use super::*;
    use robo_msgs::Header;

    fn brain() -> Navigator {
        Navigator::for_mobile(&Mobile {
            drive: Drive::Differential,
            size: [0.6, 0.4, 0.3],
            mass: 40.0,
            wheel_radius: 0.08,
            track: 0.36,
            max_speed: 1.0,
            max_accel: 1.0,
            max_turn: 1.5,
            skin: Default::default(),
            bumper: false,
            camera: None,
            lidar_3d: None,
            ranges: Vec::new(),
            thermal: None,
            imu: None,
            lidar: Some(Lidar {
                position: [0.0, 0.0, 0.2],
                rays: 360,
                min_range: 0.1,
                range: 8.0,
                noise: 0.0,
                spinning: false,
                fov: 360.0,
            }),
        })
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
        }
    }

    #[test]
    fn range_sensors_draw_a_map_without_a_scanner() {
        let mut b = brain();
        b.lidar = None;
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
        b.lidar = None;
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
        b.lidar = None;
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
        b.lidar = None;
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
}
