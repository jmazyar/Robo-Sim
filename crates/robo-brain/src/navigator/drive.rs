//! How the robot drives: along the path, as fast as it safely can, around
//! what it sees, and back off from what it bumped into.

use super::{
    BACK_OFF, BLOCKED_REPLAN, BRAKE_MARGIN, BUMPED, GOAL_TOLERANCE, LOOK_AROUND, Motion, Navigator,
    PLAN_MARGIN, REACTION, REPLAN_EVERY, YAW_TOLERANCE, flat, rotation, wrap,
};
use crate::grid::Way;
use crate::{NoWay, SENSOR_TIMEOUT, State, paths};
use nalgebra::{Isometry2, Rotation2, UnitQuaternion, Vector2, Vector3};
use robo_msgs::{DriveMethod, Twist};

/// How fast a car backs up to turn towards a point close beside it, in m/s.
const REVERSE: f64 = 0.3;

impl Navigator {
    /// Whether the corners stay clear of everything when it turns a little.
    /// Only the sign of `turn` counts.
    pub(super) fn can_turn(&self, turn: f64) -> bool {
        let Some([l, w]) = self.half else {
            return true;
        };
        let inside = |x: f64, y: f64, margin: f64| x.abs() < l + margin && y.abs() < w + margin;
        // What every scanner saw lately, from where it sits.
        let fresh = self.scanners.iter().filter(|s| s.fresh);
        let mut hits = fresh.flat_map(|s| {
            let [x0, y0, _] = s.mount;
            s.hits.iter().map(move |&[x, y]| (x + x0, y + y0))
        });
        !hits.any(|(x, y)| {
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

    /// What the scanners and the range sensors see around the robot, in its
    /// frame. None while a robot with scanners has no scan lately.
    pub(super) fn seen(&self, tilt: &UnitQuaternion<f64>) -> Option<Vec<Vector2<f64>>> {
        if !self.scanners.is_empty() && !self.scanners.iter().any(|s| s.fresh) {
            return None;
        }
        let mut seen = self.near.clone();
        for s in self.scanners.iter().filter(|s| s.fresh) {
            let mount = Vector3::from(s.mount);
            for &[x, y] in &s.hits {
                let p = tilt * (Vector3::new(x, y, 0.0) + mount);
                if self.motion == Motion::Flying && (p.z - mount.z).abs() > 0.4 {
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
    pub(super) fn speed_limit(&self, seen: Option<&[Vector2<f64>]>, dir: Vector2<f64>) -> f64 {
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
    pub(super) fn bumped(&mut self, now: f64) {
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

    /// The point on the path to steer for.
    pub(super) fn aim(&mut self, at: Vector2<f64>) -> Vector2<f64> {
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
    pub(super) fn corner_speed(&self, at: Vector2<f64>) -> f64 {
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

    /// A path with the chosen planner, or why there is none. None without a
    /// map, or without the map that it must be given.
    fn plan_way(
        &mut self,
        from: [f64; 2],
        to: [f64; 2],
        radius: f64,
    ) -> Option<Result<Vec<[f64; 2]>, NoWay>> {
        if self.map_missing() {
            return None;
        }
        let map = self.map.as_ref()?;
        let way = Way {
            from,
            to,
            radius,
            current: &self.path,
            keep_out: &self.keep_out,
            steep: &self.steep,
            others: &self.others,
        };
        Some(paths::plan(
            map,
            self.nav.planner,
            &way,
            self.workings.as_mut(),
        ))
    }

    pub(super) fn decide(&mut self, now: f64, dt: f64) -> Twist {
        let blind = !self.scanners.is_empty() && now - self.scan_at >= SENSOR_TIMEOUT;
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
            // A car cannot turn on the spot.
            let unsure = self.reason.is_some() && self.motion != Motion::Flying;
            if unsure && self.min_radius == 0.0 && self.can_turn(1.0) {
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
        if self.scanners.is_empty() && self.map.is_none() {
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
            // A car cannot shift sideways onto the very spot.
            _ if self.min_radius > 0.0 => 2.5 * GOAL_TOLERANCE,
            _ => GOAL_TOLERANCE,
        };
        let tolerance = if self.path.is_empty() { 2.0 } else { 1.0 } * close;
        if level && remaining < tolerance {
            self.path.clear();
            self.velocity = Vector2::zeros();
            self.reversing = false;
            // A car cannot turn on the spot to the goal's heading.
            if yaw_error.abs() > YAW_TOLERANCE && self.min_radius == 0.0 {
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
            let plan = self.plan_way(at.into(), target.into(), self.radius + margin);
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
        if self.nav.driving == DriveMethod::Dwa {
            let here = Isometry2::new(at, yaw);
            return self.dwa(seen, to_aim, speed, dt, here, out);
        }

        // How tightly a car steers, 1/m: it turns only as it moves.
        let mut bend = None;
        let want = if self.min_radius > 0.0 {
            let (want, steer) = self.steer(seen, to_aim, speed);
            bend = Some(steer);
            want
        } else if self.motion == Motion::Differential {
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
        if let Some(bend) = bend {
            let turn = self.velocity.x * bend;
            out.angular[2] = turn.clamp(-self.max_turn, self.max_turn);
        }
        out
    }

    /// How a car follows the path to `aim`, in its frame, at up to `speed`:
    /// its velocity, ahead or back, and how tightly it steers, in 1/m, + to
    /// the left. It turns no tighter than `min_radius`. A point inside its
    /// tightest circle it cannot reach ahead: it backs up first, steering
    /// the other way, which turns its front towards the point.
    fn steer(
        &mut self,
        seen: Option<&[Vector2<f64>]>,
        aim: Vector2<f64>,
        speed: f64,
    ) -> (Vector2<f64>, f64) {
        let tightest = 1.0 / self.min_radius;
        // The circle that leads from here, as it heads now, through the point.
        let bend = 2.0 * aim.y / aim.norm_squared().max(1e-9);
        let side = if aim.y < 0.0 { -1.0 } else { 1.0 };
        if self.reversing {
            self.reversing = aim.x <= 0.0 || bend.abs() > 0.7 * tightest;
        } else {
            self.reversing = bend.abs() > tightest;
        }
        let back = self.speed_limit(seen, -Vector2::x());
        let ahead = self.speed_limit(seen, Vector2::x());
        if self.reversing && back > 0.02 {
            let speed = speed.min(REVERSE).min(back);
            return (-Vector2::x() * speed, -side * tightest);
        }
        if ahead <= 0.02 && back > 0.02 {
            // Something is just ahead: back up straight.
            return (-Vector2::x() * back.min(BACK_OFF), 0.0);
        }
        // A point behind: around the tightest circle, until it is ahead.
        let bend = match aim.x > 0.0 {
            true => bend.clamp(-tightest, tightest),
            false => side * tightest,
        };
        // Slower in tight bends.
        let slow = 1.0 - 0.5 * bend.abs() / tightest;
        (Vector2::x() * (speed * slow).min(ahead), bend)
    }
}

/// How far a box around the origin can move along `dir` until it meets `p`.
pub(super) fn free_way(p: Vector2<f64>, dir: Vector2<f64>, half: [f64; 2]) -> f64 {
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
