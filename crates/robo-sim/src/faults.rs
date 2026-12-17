//! What goes wrong with sensors on real robots.

use crate::Noise;
use rapier3d::prelude::*;
use robo_msgs::{LaserScan, Odometry, Sensors};
use serde::Deserialize;
use std::collections::VecDeque;

/// All zero means: only the noise that the robot file gives its scanner.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Faults {
    /// More noise on every laser distance: its standard deviation in metres.
    pub laser_noise: f64,
    /// The share of laser rays that return nothing, from 0 to 1.
    pub lost_rays: f64,
    /// The share of sensor messages that get lost, from 0 to 1.
    pub lost_messages: f64,
    /// Seconds until a measurement arrives.
    pub delay: f64,
    /// How wrong the wheels or feet measure: 0.01 is typically off by 1 cm and
    /// 0.6 degrees for every metre. Has no effect on arms.
    pub drift: f64,
}

impl Faults {
    pub fn check(&self) -> anyhow::Result<()> {
        let share = 0.0..=1.0;
        anyhow::ensure!(
            share.contains(&self.lost_rays) && share.contains(&self.lost_messages),
            "lost_rays and lost_messages must be between 0 and 1"
        );
        for (name, v, max) in [
            ("laser_noise", self.laser_noise, 10.0),
            ("delay", self.delay, 10.0),
            ("drift", self.drift, 1.0),
        ] {
            anyhow::ensure!(
                (0.0..=max).contains(&v),
                "{name} must be between 0 and {max}"
            );
        }
        Ok(())
    }
}

pub(crate) struct FaultySensors {
    pub faults: Faults,
    noise: Noise,
    /// This robot's own error in distance and in direction, before `drift`.
    character: [f32; 2],
    /// Where the robot really was, and where it thinks it was.
    last: Option<(Pose, Pose)>,
    late: VecDeque<(f64, Sensors)>,
}

impl FaultySensors {
    pub fn new(seed: u64) -> Self {
        let mut noise = Noise::new(seed ^ 0x5eed);
        let character = [noise.gauss(), noise.gauss()];
        Self {
            faults: Faults::default(),
            noise,
            character,
            last: None,
            late: VecDeque::new(),
        }
    }

    pub fn disturb_scan(&mut self, scan: &mut LaserScan) {
        for r in &mut scan.ranges {
            if self.faults.lost_rays > 0.0 && self.noise.chance(self.faults.lost_rays) {
                // Not infinity, which means that the way is free.
                *r = f32::NAN;
            } else if self.faults.laser_noise > 0.0 && r.is_finite() {
                *r = (*r + self.noise.gauss() * self.faults.laser_noise as f32).max(0.0);
            }
        }
    }

    /// Adds up small errors, as wheel odometry does.
    pub fn disturb_odom(&mut self, odom: &mut Odometry) {
        let now = Pose::from_parts(
            Vector::from(odom.pose.position.map(|v| v as f32)),
            Rotation::from_array(odom.pose.orientation.map(|v| v as f32)),
        );
        let Some((was, believed)) = self.last else {
            self.last = Some((now, now));
            return;
        };
        let mut moved = was.inverse() * now;
        let drift = self.faults.drift as f32;
        let length = moved.translation.with_z(0.0).length();
        moved.translation *= 1.0 + drift * self.character[0];
        let mut guess = believed * moved;
        // Only the heading gets lost. Gravity shows every robot what is level.
        let turn = Rotation::from_rotation_z(drift * self.character[1] * length);
        guess.rotation = (turn * guess.rotation).normalize();
        if drift == 0.0 {
            // Keeps the error it has, without adding rounding errors.
            let shift = believed * was.inverse();
            guess = shift * now;
        }
        // Height comes from other sensors.
        guess.translation.z = now.translation.z;
        self.last = Some((now, guess));
        odom.pose.position = guess.translation.to_array().map(f64::from);
        odom.pose.orientation = guess.rotation.to_array().map(f64::from);
    }

    /// Takes what was measured now and returns what arrives now.
    pub fn deliver(&mut self, mut new: Sensors, now: f64) -> Sensors {
        let lost = self.faults.lost_messages;
        if lost > 0.0 {
            if self.noise.chance(lost) {
                new.odom = None;
                new.joints = None;
            }
            if self.noise.chance(lost) {
                new.scan = None;
            }
        }
        if self.faults.delay <= 0.0 && self.late.is_empty() {
            return new;
        }
        self.late.push_back((now + self.faults.delay, new));
        let mut out = Sensors::default();
        while self.late.front().is_some_and(|(due, _)| *due <= now + 1e-9)
            && let Some((_, s)) = self.late.pop_front()
        {
            out.update(s);
        }
        out
    }
}
