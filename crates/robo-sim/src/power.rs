//! A robot's battery, which runs down as time passes and as the robot moves
//! and charges on the scene's docks, and its wheel encoders, which count how
//! far its wheels turned. Only robots whose file has them pay for them.

use crate::robots::Robot;
use crate::{Noise, Simulation};
use rapier3d::prelude::*;
use robo_msgs::{Battery, Encoders, RobotConfig};
use std::f64::consts::TAU;

/// What the user is told when a robot's battery is empty.
pub const BATTERY_EMPTY: &str = "The battery is empty, so the robot stopped. It drives again once \
                                 it has charged on a dock: carry it onto one, or start again.";

/// An empty battery lets the robot drive again only once it has charged
/// back to this, in percent.
const AWAKE: f64 = 2.0;

/// What a robot's wheel encoders count now.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wheels {
    /// Ticks counted since the start, left and right: + as the wheel rolls
    /// ahead.
    pub ticks: [i64; 2],
    /// How fast each side rolls, in m/s: + ahead.
    pub speed: [f64; 2],
    /// Ticks for one whole turn of a wheel.
    pub ticks_per_rev: u32,
}

/// How a robot's battery is now.
#[derive(Clone, Debug, PartialEq)]
pub struct BatteryState {
    /// How full it is, from 0 to 100.
    pub percent: f64,
    pub volts: f64,
    /// What the robot draws now, in watts: below 0 while it charges faster.
    pub watts: f64,
    pub charging: bool,
    /// The dock that it charges on, by its name.
    pub dock: Option<String>,
    /// It is empty: the robot stopped until it charges.
    pub empty: bool,
}

/// A robot's battery as it runs.
pub(crate) struct Charge {
    cfg: Battery,
    /// What it holds now, in watt-hours.
    stored: f64,
    watts: f64,
    dock: Option<String>,
    /// It ran empty and has not charged back to `AWAKE` yet.
    flat: bool,
}

/// A robot's wheel encoders as they count.
pub(crate) struct Counter {
    cfg: Encoders,
    /// Ticks counted so far, with their fractions.
    counted: [f64; 2],
    /// How fast the wheels turn now, in rad/s.
    spin: [f64; 2],
    radius: f64,
    /// How far off each side counts for this run: 1 is exact.
    scale: [f64; 2],
}

impl Charge {
    pub fn of(cfg: &RobotConfig) -> Option<Self> {
        let b = cfg.battery()?;
        Some(Self {
            cfg: b.clone(),
            stored: b.capacity * b.start / 100.0,
            watts: 0.0,
            dock: None,
            flat: b.start <= 0.0,
        })
    }

    /// Whether the robot must stand still: it ran empty.
    pub fn flat(&self) -> bool {
        self.flat
    }

    fn percent(&self) -> f64 {
        (100.0 * self.stored / self.cfg.capacity).clamp(0.0, 100.0)
    }
}

impl Counter {
    pub fn of(cfg: &RobotConfig, seed: u64) -> Option<Self> {
        let e = cfg.encoders().filter(|e| e.connected)?;
        let robo_msgs::RobotKind::Mobile(m) = &cfg.kind else {
            return None;
        };
        Some(Self {
            cfg: e.clone(),
            counted: [0.0; 2],
            spin: [0.0; 2],
            radius: m.wheel_radius,
            scale: scale_of(e.noise, seed),
        })
    }

    /// Its noise from now on comes from `seed`.
    pub fn reseed(&mut self, seed: u64) {
        self.scale = scale_of(self.cfg.noise, seed);
    }

    /// The wheels turned at `spin` rad/s, left and right, for `dt` seconds.
    fn count(&mut self, spin: [f32; 2], dt: f64) {
        let per_rad = f64::from(self.cfg.ticks_per_rev) / TAU;
        for (k, s) in spin.into_iter().enumerate() {
            let turned = f64::from(s) * dt;
            self.counted[k] += turned * per_rad * self.scale[k];
            self.spin[k] = f64::from(s);
        }
    }
}

impl Simulation {
    /// After a physics step of `dt` seconds: the robots' encoders count, and
    /// their batteries run down, or charge on a dock.
    pub(crate) fn run_power(&mut self, dt: f32) {
        let docks = self.things.has_docks();
        if docks {
            self.things.docks_idle();
        }
        for body in &mut self.bodies {
            if let Some(counter) = &mut body.counter {
                counter.count(wheel_spins(&body.robot, &self.world), f64::from(dt));
            }
            let Some(charge) = &mut body.charge else {
                continue;
            };
            let base = &self.world.bodies[body.robot.base().0];
            let speed = f64::from(base.linvel().length());
            let b = &charge.cfg;
            let draw = b.idle + b.per_speed * speed;
            let full = charge.stored >= b.capacity;
            let dock = match docks {
                true => self.things.dock_under(base.translation()),
                false => None,
            };
            // Full, it takes from the dock only what the robot draws.
            let given = match (dock, full) {
                (Some((_, power)), false) => f64::from(power),
                (Some((_, power)), true) => draw.min(f64::from(power)),
                (None, _) => 0.0,
            };
            charge.dock = None;
            if let Some((k, _)) = dock {
                charge.dock = self.things.dock_gives(k, given as f32).map(str::to_owned);
            }
            let hours = f64::from(dt) / 3600.0;
            charge.stored = (charge.stored + (given - draw) * hours).clamp(0.0, b.capacity);
            charge.watts = draw - given;
            if charge.stored <= 0.0 {
                charge.flat = true;
            } else if charge.percent() >= AWAKE {
                charge.flat = false;
            }
        }
    }

    /// What the `i`th robot's wheel encoders count now. None without them,
    /// or when they are not connected.
    pub fn encoders_of(&self, i: usize) -> Option<Wheels> {
        let c = self.bodies.get(i)?.counter.as_ref()?;
        Some(Wheels {
            ticks: c.counted.map(|t| t.round() as i64),
            speed: c.spin.map(|s| s * c.radius),
            ticks_per_rev: c.cfg.ticks_per_rev,
        })
    }

    /// How the `i`th robot's battery is now. None without one.
    pub fn battery_of(&self, i: usize) -> Option<BatteryState> {
        let c = self.bodies.get(i)?.charge.as_ref()?;
        let percent = c.percent();
        let [empty, full] = c.cfg.volts;
        Some(BatteryState {
            percent,
            volts: empty + (full - empty) * percent / 100.0,
            watts: c.watts,
            charging: c.dock.is_some() && c.watts < 0.0,
            dock: c.dock.clone(),
            empty: c.flat,
        })
    }

    /// Fills the `i`th robot's battery to `percent`, from 0 to 100, as if it
    /// had been changed. Nothing without one.
    pub fn set_battery_of(&mut self, i: usize, percent: f64) {
        let Some(c) = self.bodies.get_mut(i).and_then(|b| b.charge.as_mut()) else {
            return;
        };
        let share = match percent.is_finite() {
            true => percent.clamp(0.0, 100.0) / 100.0,
            false => 0.0,
        };
        c.stored = c.cfg.capacity * share;
        c.flat = c.stored <= 0.0;
    }
}

/// How far off each side's count is for a whole run: one error per wheel,
/// `noise` of the distance on average, from `seed`. An error drawn afresh
/// each step would average out.
fn scale_of(noise: f64, seed: u64) -> [f64; 2] {
    let mut draw = Noise::new(seed ^ 0xE4C0);
    [(); 2].map(|_| 1.0 + noise * f64::from(draw.gauss()))
}

/// How fast `robot`'s left and right wheels turn now, in rad/s, + as they
/// roll ahead: those of its two driven wheels or tracks, or else as wheels
/// `track` apart under its middle would turn as it moves. None turn on a
/// robot without wheels.
fn wheel_spins(robot: &Robot, world: &PhysicsWorld) -> [f32; 2] {
    match robot {
        Robot::Mobile(m) => m.wheel_spins(world),
        _ => [0.0; 2],
    }
}
