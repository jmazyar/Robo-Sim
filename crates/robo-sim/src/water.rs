//! Water and wind: boats float on a scene's water and drift with its
//! current, and the wind pushes drones and boats.

use crate::robots::Robot;
use anyhow::ensure;
use rapier3d::prelude::*;
use robo_msgs::Drive;
use serde::{Deserialize, Serialize};

/// Water over the whole floor, `[water]` in a scene file. Boats float on it;
/// walls and other things still stop them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Water {
    /// How high its surface is above the floor, in metres.
    pub level: f32,
    /// How fast it flows, along x and y, in m/s: boats drift with it.
    #[serde(default, skip_serializing_if = "is_still")]
    pub current: [f32; 2],
}

/// Wind over the scene, `[wind]` in a scene file. It pushes drones and
/// boats; drones lean against it, and drift a little.
#[derive(Clone, Copy, Debug, Default, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Wind {
    /// How fast it blows, in m/s.
    pub speed: f32,
    /// Which way it blows, in degrees as headings are: 0 along x, 90 along y.
    #[serde(default)]
    pub direction: f32,
    /// How gusty it is, from 0 for steady to 1 for gusts from nothing up to
    /// twice its speed.
    #[serde(default)]
    pub gusts: f32,
}

impl Wind {
    /// How it blows at `time`, in seconds: along x and y, in m/s. Its gusts
    /// come and go smoothly, the same in every run.
    pub fn at(&self, time: f64) -> [f32; 2] {
        let t = time as f32;
        let swell = 0.6 * (0.7 * t).sin() + 0.4 * (1.9 * t + 1.3).sin();
        let speed = self.speed * (1.0 + self.gusts * swell).max(0.0);
        let (sin, cos) = self.direction.to_radians().sin_cos();
        [speed * cos, speed * sin]
    }
}

fn is_still(v: &[f32; 2]) -> bool {
    *v == [0.0; 2]
}

/// Whether the scene's water and wind make sense.
pub(crate) fn check(water: Option<&Water>, wind: Option<&Wind>) -> anyhow::Result<()> {
    if let Some(w) = water {
        ensure!(
            w.level.is_finite() && w.level >= 0.0,
            "water: level must not be below 0, not {}",
            w.level
        );
        ensure!(
            w.current.iter().all(|v| v.is_finite() && v.abs() <= 10.0),
            "water: current must be from -10 to 10 m/s, not {:?}",
            w.current
        );
    }
    if let Some(w) = wind {
        ensure!(
            (0.0..=50.0).contains(&w.speed),
            "wind: speed must be from 0 to 50 m/s, not {}",
            w.speed
        );
        ensure!(
            w.direction.is_finite(),
            "wind: direction must be a plain number, not {}",
            w.direction
        );
        ensure!(
            (0.0..=1.0).contains(&w.gusts),
            "wind: gusts must be from 0 to 1, not {}",
            w.gusts
        );
    }
    Ok(())
}

/// The water and the wind of a simulation's scene.
#[derive(Default)]
pub(crate) struct Weather {
    /// Without `[water]`, boats float on the floor, as on a pond.
    water: Water,
    wind: Option<Wind>,
    /// Whether the scene has `[water]`, which the app then draws.
    given: bool,
}

impl Weather {
    pub fn new(water: Option<Water>, wind: Option<Wind>) -> Self {
        Self {
            water: water.unwrap_or_default(),
            wind: wind.filter(|w| w.speed > 0.0),
            given: water.is_some(),
        }
    }

    /// The scene's `[water]`, if it has one.
    pub fn water(&self) -> Option<Water> {
        self.given.then_some(self.water)
    }

    /// Holds boats up, slows them, carries them with the current, and pushes
    /// drones and boats with the wind. Runs after the robots' motors, which
    /// clear the forces of before, in every step.
    pub fn act<'a>(
        &self,
        world: &mut PhysicsWorld,
        robots: impl Iterator<Item = &'a mut Robot>,
        now: f64,
    ) {
        let wind = self.wind.map_or([0.0; 2], |w| w.at(now));
        for robot in robots {
            match robot {
                Robot::Mobile(m) if m.cfg.drive == Drive::Boat => m.float(world, self.water, wind),
                Robot::Drone(d) if self.wind.is_some() => d.blow(world, wind),
                _ => {}
            }
        }
    }
}
