//! What goes wrong on real robots: with sensors, motors, and the connection.

use crate::Noise;
use rapier3d::prelude::*;
use robo_msgs::{Command, Inertial, LaserScan, Odometry, Sensors};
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
    /// Seconds until a command reaches the motors.
    pub command_delay: f64,
    /// The slowest speed the motors manage, in m/s, and rad/s for turning.
    /// Slower commands do not move the robot.
    pub deadband: f64,
    /// The share of their grip that wheels lose on a smooth floor, from 0 to 1.
    pub slip: f64,
    /// The connection breaks this often, in seconds: nothing is measured and
    /// no command arrives while it is broken.
    pub outage_every: f64,
    /// How long it stays broken, in seconds.
    pub outage_for: f64,
}

impl Faults {
    pub fn check(&self) -> anyhow::Result<()> {
        let share = 0.0..=1.0;
        anyhow::ensure!(
            [self.lost_rays, self.lost_messages, self.slip]
                .iter()
                .all(|v| share.contains(v)),
            "lost_rays, lost_messages and slip must be between 0 and 1"
        );
        anyhow::ensure!(
            self.outage_for <= self.outage_every,
            "outage_for must not be longer than outage_every"
        );
        for (name, v, max) in [
            ("laser_noise", self.laser_noise, 10.0),
            ("delay", self.delay, 10.0),
            ("drift", self.drift, 1.0),
            ("command_delay", self.command_delay, 5.0),
            ("deadband", self.deadband, 1.0),
            ("outage_every", self.outage_every, 3600.0),
            ("outage_for", self.outage_for, 600.0),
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
    /// The robot's IMU, if it has one.
    pub imu: Option<Inertial>,
    /// The gyro's error around z now, in rad/s.
    bias: f32,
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
            imu: None,
            bias: 0.0,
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

    /// What the IMU reads, from how the robot really turns and accelerates in
    /// its own frame. None without an IMU. `dt`: seconds since the last time.
    pub fn imu(&mut self, turning: Vector, accel: Vector, dt: f32) -> Option<(Vector, Vector)> {
        let imu = self.imu?;
        // The gyro's error wanders, as real ones do.
        self.bias += imu.drift as f32 * dt.sqrt() * self.noise.gauss();
        let mut noise = |sd: f64| {
            let n = &mut self.noise;
            Vector::new(n.gauss(), n.gauss(), n.gauss()) * sd as f32
        };
        let turning = turning + Vector::Z * self.bias + noise(imu.noise);
        let accel = accel + noise(imu.accel_noise);
        Some((turning, accel))
    }

    /// The robot was moved by hand. Wheels do not notice that.
    pub fn carried(&mut self, moved: Pose) {
        if let Some((was, _)) = &mut self.last {
            *was = moved * *was;
        }
    }

    /// Whether the connection is broken now.
    pub fn cut_off(&self, now: f64) -> bool {
        let (every, length) = (self.faults.outage_every, self.faults.outage_for);
        every > 0.0 && length > 0.0 && now % every >= every - length
    }

    /// A command as the motors carry it out: not slower than they manage.
    pub fn sloppy(&self, command: &Command) -> Command {
        let least = self.faults.deadband;
        match command {
            Command::Velocity(t) if least > 0.0 => {
                let mut t = *t;
                for v in t.linear.iter_mut().chain(&mut t.angular) {
                    if v.abs() < least {
                        *v = 0.0;
                    }
                }
                Command::Velocity(t)
            }
            other => other.clone(),
        }
    }

    /// Takes what was measured now and returns what arrives now.
    pub fn deliver(&mut self, mut new: Sensors, now: f64) -> Sensors {
        if self.cut_off(now) {
            return Sensors::default();
        }
        let lost = self.faults.lost_messages;
        if lost > 0.0 {
            if self.noise.chance(lost) {
                new.odom = None;
                new.joints = None;
            }
            if self.noise.chance(lost) {
                new.scan = None;
                new.scans.clear();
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
