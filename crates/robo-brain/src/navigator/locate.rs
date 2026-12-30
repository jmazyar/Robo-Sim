//! Where the robot is: its map, drawn from what it senses, and its odometry,
//! corrected by the map.

use super::{DOUBTS, LEVEL, Motion, Navigator, SEARCH_EVERY, TOLD, flat, new_map, rotation};
use crate::localize::{align, contradicts};
use crate::particles::Particles;
use crate::{Found, SENSOR_TIMEOUT};
use nalgebra::{Isometry2, Point2, UnitQuaternion, Vector2, Vector3};
use robo_msgs::{LaserScan, Localization, MapMethod, Odometry, Pose};

/// What it says while it cannot tell where it stands.
const UNSURE: &str = "It cannot tell where it stands on the map yet. Turn it a little, or put \
                      it at the start of the scene.";
/// How far a reading of nothing at all within an endless reach shows free
/// space on the map, in metres.
const FREE_REACH: f64 = 20.0;

impl Navigator {
    pub(super) fn add_scan_to_map(&mut self, scan: &LaserScan, now: f64) {
        let Some(mount) = self.lidar.as_ref().map(|l| Vector3::from(l.position)) else {
            return;
        };
        // A scanner that turns measures each ray at another time, from where
        // the robot was then.
        let t = scan.header.stamp.secs();
        let odoms = &self.odoms;
        // The nearest in time: they come in the order of time, so it is the
        // last before `when` or the first after.
        let at = |when: f64| {
            let after = odoms.partition_point(|o| o.header.stamp.secs() < when);
            let off = |i: usize| (odoms[i].header.stamp.secs() - when).abs();
            let i = match after {
                0 => 0,
                a if a == odoms.len() => a - 1,
                a if off(a) < off(a - 1) => a,
                a => a - 1,
            };
            odoms.get(i)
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
                .filter(|ray| ray.3 && ray.2.is_finite())
                .map(|(after, a, r, _)| {
                    let p = Vector3::new(r * a.cos(), r * a.sin(), 0.0);
                    let p = (level.inverse() * (tilt * (p + mount))).xy();
                    let moved = at(t + after).map_or(start, |o| flat(&o.pose));
                    (start.inverse() * moved * Point2::from(p)).coords
                })
                .collect();
            let few: Vec<_> = (points.iter())
                .step_by(points.len() / 180 + 1)
                .copied()
                .collect();
            let odom = flat(&measured);
            if self.nav.localization == Localization::Particles {
                let last = self.corrected_at.unwrap_or(odom);
                let here = self.correction * last;
                let cloud = (self.particles).get_or_insert_with(|| Particles::around(here));
                cloud.update(map, &points, last.inverse() * odom);
                self.correction = cloud.estimate() * odom.inverse();
                self.corrected_at = Some(odom);
                if let Some(workings) = &mut self.workings {
                    workings.particles = cloud.all().to_vec();
                }
                if self.finding && cloud.settled() {
                    self.finding = false;
                    self.reason = None;
                }
                if self.finding {
                    // Nothing goes on the map before the guesses agree.
                    self.reason = Some(UNSURE.into());
                    return;
                }
            }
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
                        self.reason = Some(UNSURE.into());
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
        match self.nav.mapping {
            MapMethod::Build => {}
            // On a map that it was given, it only finds itself.
            MapMethod::Saved | MapMethod::Known => return,
            // It forgets what it saw before.
            MapMethod::NoMap => self.map = None,
        }
        let pose = self.corrected(&measured);
        let rays: Vec<_> = (scan.timed_rays())
            .map(|(after, angle, range, hit)| {
                // Nothing within an endless reach.
                let (range, hit) = if range.is_finite() {
                    (range, hit)
                } else {
                    (FREE_REACH, false)
                };
                let then = at(t + after).map_or(pose, |o| self.corrected(&o.pose));
                let rot = rotation(&then);
                let sensor = Vector3::from(then.position) + rot * mount;
                let end = sensor + rot * Vector3::new(angle.cos(), angle.sin(), 0.0) * range;
                (sensor, end, hit)
            })
            .collect();
        let area = self.area;
        let start = [pose.position[0], pose.position[1]];
        let map = self.map.get_or_insert_with(|| new_map(start, area));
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
    pub(super) fn add_ranges_to_map(&mut self, ranges: &[robo_msgs::Range]) {
        if self.lidar.is_some() || self.motion == Motion::Flying {
            return;
        }
        let Some(odom) = self.odoms.back() else {
            return;
        };
        let pose = self.corrected(&odom.pose);
        let robot = flat(&pose);
        match self.nav.mapping {
            MapMethod::Build => {}
            // The map that it was given, with what it was told of, stays.
            MapMethod::Saved | MapMethod::Known => return,
            // It forgets what it measured before.
            MapMethod::NoMap => self.map = None,
        }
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
            // An endless reading within an endless reach saw nothing.
            let hit = r.range.is_finite() && r.range <= r.max_range;
            let reach = match f64::from(r.range.min(r.max_range)) {
                v if v.is_finite() => v,
                _ => FREE_REACH,
            };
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
    pub(super) fn fuse(&mut self, mut odom: Odometry, now: f64) -> Odometry {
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

    pub(super) fn corrected(&self, pose: &Pose) -> Pose {
        let at = self.correction * flat(pose);
        let turn = UnitQuaternion::from_euler_angles(0.0, 0.0, self.correction.rotation.angle());
        let q = turn * rotation(pose);
        Pose {
            position: [at.translation.x, at.translation.y, pose.position[2]],
            orientation: [q.i, q.j, q.k, q.w],
        }
    }
}
