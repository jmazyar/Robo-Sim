//! Drives wheeled robots and drones to a goal: maps with the laser scanner,
//! plans with A*, follows the path, and brakes for anything in the way.

use crate::{Brain, GridMap, SENSOR_TIMEOUT, State};
use nalgebra::{Quaternion, UnitQuaternion, Vector2, Vector3};
use robo_msgs::{
    Command, Drive, Drone, LaserScan, Legged, Lidar, Mobile, Obstacle, ObstacleShape, Odometry,
    Pose, Sensors, Twist,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

const REPLAN_EVERY: f64 = 0.3;
const GOAL_TOLERANCE: f64 = 0.08;
const YAW_TOLERANCE: f64 = 0.04;
/// Distance kept to obstacles beyond the robot's own radius when braking.
const BRAKE_MARGIN: f64 = 0.08;
/// How far along the path the robot aims.
const LOOKAHEAD: f64 = 0.6;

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
    max_speed: f64,
    max_accel: f64,
    max_turn: f64,
    max_climb: f64,
    cruise_height: f64,
    lidar: Option<Lidar>,
    /// How tall the robot is, to know what it can hit.
    height: f64,
    /// Only used without a laser scanner.
    obstacles: Vec<Obstacle>,

    /// Recent poses, to know where the robot was when a scan was taken.
    odoms: VecDeque<Odometry>,
    scan: Option<LaserScan>,
    odom_at: f64,
    scan_at: f64,
    map: Option<GridMap>,

    goal: Option<Pose>,
    path: Vec<[f64; 2]>,
    planned_at: f64,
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
        Self {
            height: l.size[2],
            ..Self::new(
                Motion::Omni,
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
            max_speed: speed,
            max_accel: accel,
            max_turn: turn,
            max_climb: 0.0,
            cruise_height: 0.0,
            lidar: lidar.clone(),
            height: 0.3,
            obstacles: Vec::new(),
            odoms: VecDeque::new(),
            scan: None,
            odom_at: f64::NEG_INFINITY,
            scan_at: f64::NEG_INFINITY,
            map: None,
            goal: None,
            path: Vec::new(),
            planned_at: f64::NEG_INFINITY,
            state: State::NoSensors,
            velocity: Vector2::zeros(),
            thought_at: f64::NEG_INFINITY,
        }
    }

    fn add_scan_to_map(&mut self, scan: &LaserScan) {
        let Some(lidar) = self.lidar.clone() else {
            return;
        };
        let t = scan.header.stamp.secs();
        let off = |o: &Odometry| (o.header.stamp.secs() - t).abs();
        let Some(odom) = self.odoms.iter().min_by(|a, b| off(a).total_cmp(&off(b))) else {
            return;
        };
        let rot = rotation(&odom.pose);
        let sensor = Vector3::from(odom.pose.position) + rot * Vector3::from(lidar.position);
        let map = self
            .map
            .get_or_insert_with(|| GridMap::around([odom.pose.position[0], odom.pose.position[1]]));
        map.begin_scan();
        for (angle, range, hit) in scan.rays() {
            let end = sensor + rot * Vector3::new(angle.cos(), angle.sin(), 0.0) * range;
            // A tilted drone sees the floor or looks over obstacles. Those rays
            // say nothing about its own flight level.
            if (end.z - sensor.z).abs() < 0.4 {
                map.add_ray([sensor.x, sensor.y], [end.x, end.y], hit);
            }
        }
    }

    /// The fastest safe speed in direction `dir` (robot frame), judged from the
    /// latest scan alone. Works even if the map or the plan is wrong.
    fn speed_limit(&self, dir: Vector2<f64>, tilt: &UnitQuaternion<f64>) -> f64 {
        let Some(lidar) = &self.lidar else {
            return f64::INFINITY;
        };
        let Some(scan) = &self.scan else { return 0.0 };
        let mut free = f64::INFINITY;
        for [x, y] in scan.hits() {
            let p = tilt * (Vector3::new(x, y, 0.0) + Vector3::from(lidar.position));
            if self.motion == Motion::Flying && (p.z - lidar.position[2]).abs() > 0.4 {
                continue;
            }
            let p = p.xy();
            let ahead = p.dot(&dir);
            let side = p.perp(&dir).abs();
            let r = self.radius - 0.03;
            if ahead > 0.0 && side < r {
                free = free.min(ahead - (r * r - side * side).sqrt());
            }
        }
        (2.0 * self.max_accel * (free - BRAKE_MARGIN).max(0.0)).sqrt()
    }

    /// Without a laser scanner, the map holds the obstacles that were given.
    fn draw_known_map(&mut self, at: [f64; 2], height: f64) {
        let mut map = GridMap::around(at);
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
            let (sin, cos) = o.yaw.sin_cos();
            let steps = |size: f64| (size / 0.05).ceil().max(1.0) as i32;
            for i in 0..=steps(l) {
                for j in 0..=steps(w) {
                    let u = l * (i as f64 / steps(l) as f64 - 0.5);
                    let v = w * (j as f64 / steps(w) as f64 - 0.5);
                    map.block([x + u * cos - v * sin, y + u * sin + v * cos]);
                }
            }
        }
        self.map = Some(map);
    }

    /// The point on the path to steer for.
    fn aim(&mut self, at: Vector2<f64>) -> Vector2<f64> {
        let dist = |p: &[f64; 2]| (Vector2::from(*p) - at).norm();
        let nearest = (0..self.path.len())
            .min_by(|&a, &b| dist(&self.path[a]).total_cmp(&dist(&self.path[b])))
            .unwrap_or(0);
        self.path.drain(..nearest);
        let ahead = self
            .path
            .iter()
            .find(|p| dist(p) > LOOKAHEAD)
            .or(self.path.last());
        ahead.map_or(at, |p| Vector2::from(*p))
    }

    /// How fast it can go now and still slow down for the next bend.
    fn corner_speed(&self, at: Vector2<f64>) -> f64 {
        // Speed at which a bend of about the lookahead's size is safe.
        let in_bend = (0.5 * self.max_accel * LOOKAHEAD).sqrt();
        let mut last = at;
        let mut first: Option<Vector2<f64>> = None;
        let mut straight = 0.0;
        for p in &self.path {
            let p = Vector2::from(*p);
            let Some(dir) = (p - last).try_normalize(0.02) else {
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
        let pose = odom.pose;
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
                out.angular[2] = (1.5 * yaw_error).clamp(-self.max_turn, self.max_turn);
            } else {
                self.state = State::Reached;
                // Keep correcting the height, but a wheeled robot is done.
                if self.motion != Motion::Flying {
                    self.goal = None;
                }
            }
            return out;
        }

        if now - self.planned_at > REPLAN_EVERY || self.path.is_empty() {
            self.planned_at = now;
            let plan = self
                .map
                .as_ref()
                .and_then(|m| m.plan(at.into(), target.into(), self.radius));
            self.state = if plan.is_some() {
                State::Moving
            } else {
                State::Blocked
            };
            self.path = plan.unwrap_or_default();
        }
        if self.path.is_empty() || !level {
            self.velocity = Vector2::zeros();
            return out;
        }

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
            Vector2::x() * speed.min(self.speed_limit(Vector2::x(), &tilt))
        } else {
            // Turn to the final heading on the way.
            out.angular[2] = (1.5 * yaw_error).clamp(-self.max_turn, self.max_turn);
            dir * speed.min(self.speed_limit(dir, &tilt))
        };

        // Speed up gently; braking is always allowed at once.
        let change = want - self.velocity;
        let limit = self.max_accel * dt;
        self.velocity = if want.norm() > self.velocity.norm() && change.norm() > limit {
            self.velocity + change.normalize() * limit
        } else {
            want
        };
        out.linear[0] = self.velocity.x;
        out.linear[1] = self.velocity.y;
        out
    }
}

impl Brain for Navigator {
    fn sense(&mut self, sensors: &Sensors, now: f64) {
        if let Some(odom) = &sensors.odom {
            self.odom_at = now;
            self.odoms.push_back(odom.clone());
            if self.odoms.len() > 50 {
                self.odoms.pop_front();
            }
        }
        if let Some(scan) = &sensors.scan {
            self.scan_at = now;
            self.add_scan_to_map(scan);
            self.scan = Some(scan.clone());
        }
    }

    fn set_goal(&mut self, goal: Pose) {
        self.goal = Some(goal);
        self.path.clear();
        if self.lidar.is_none() {
            self.map = None;
        }
        self.planned_at = f64::NEG_INFINITY;
        self.state = State::Moving;
    }

    fn set_obstacles(&mut self, obstacles: &[Obstacle]) {
        self.obstacles = obstacles.to_vec();
    }

    fn cancel(&mut self) {
        self.goal = None;
        self.path.clear();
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
}

fn rotation(pose: &Pose) -> UnitQuaternion<f64> {
    let [x, y, z, w] = pose.orientation;
    UnitQuaternion::try_new(Quaternion::new(w, x, y, z), 1e-6).unwrap_or_default()
}

fn wrap(angle: f64) -> f64 {
    (angle + PI).rem_euclid(2.0 * PI) - PI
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
            lidar: Some(Lidar {
                position: [0.0, 0.0, 0.2],
                rays: 360,
                min_range: 0.1,
                range: 8.0,
                noise: 0.0,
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
            joints: None,
        }
    }

    fn speed(c: Option<Command>) -> f64 {
        match c {
            Some(Command::Velocity(t)) => t.linear[0],
            c => panic!("unexpected {c:?}"),
        }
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
}
